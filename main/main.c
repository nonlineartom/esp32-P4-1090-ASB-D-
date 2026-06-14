/*
 * ESP32-P4 ADS-B Receiver RTL-SDR transport and live ADS-B test.
 *
 * Copyright (C) 2026 ESP32-P4 ADS-B Receiver contributors
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "aircraft_table.h"
#include "compat_json.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "libusb.h"
#include "modes_decode.h"
#include "modes_demod.h"
#include "rtl-sdr.h"
#include "receiver_wifi.h"

#define SAMPLE_RATE_HZ 2000000U
#define CENTRE_FREQUENCY_HZ 1090000000U
#define BYTES_PER_SAMPLE 2U
#define ASYNC_BUFFER_COUNT 4U
#define ASYNC_BUFFER_LENGTH 16384U
#define REPORT_INTERVAL_MS 5000U
#define FRAME_QUEUE_LENGTH 64U
#define AIRCRAFT_JSON_BUFFER_SIZE 65536U
#define STATUS_JSON_BUFFER_SIZE 2048U
#define IQ_WORK_BUFFER_COUNT 6U
#define RECEIVER_VERSION "ESP32-P4 ADS-B Receiver"

static const char *TAG = "p4_adsb";
static portMUX_TYPE s_stats_lock = portMUX_INITIALIZER_UNLOCKED;

typedef struct {
    uint64_t bytes;
    uint64_t transfers;
    uint64_t short_transfers;
    uint64_t discontinuities;
    uint64_t lost_bytes;
    uint64_t queue_drops;
    uint64_t iq_queue_drops;
    uint64_t reconnects;
    uint32_t max_callback_gap_us;
    uint32_t max_processing_us;
    uint32_t max_demod_us;
    uint32_t max_iq_queue_depth;
} stream_stats_t;

static stream_stats_t s_stats;
static int64_t s_last_callback_us;

#if CONFIG_P4_ADSB_SDR_COUNTER_TEST
static bool s_counter_initialised;
static uint8_t s_expected_counter;
#else
static modes_demod_t *s_demod;
static QueueHandle_t s_frame_queue;
static QueueHandle_t s_iq_free_queue;
static QueueHandle_t s_iq_ready_queue;
static uint8_t *s_iq_work_buffers;
static aircraft_table_t *s_aircraft;
static aircraft_entry_t *s_aircraft_snapshot;
static char *s_aircraft_json;
static size_t s_aircraft_json_length;
static SemaphoreHandle_t s_aircraft_json_lock;
static char s_receiver_json[256];
static size_t s_receiver_json_length;
static char s_stats_json[STATUS_JSON_BUFFER_SIZE];
static size_t s_stats_json_length;
static SemaphoreHandle_t s_stats_json_lock;
static httpd_handle_t s_http_server;
static portMUX_TYPE s_aircraft_lock = portMUX_INITIALIZER_UNLOCKED;
#endif

static const char *tuner_name(enum rtlsdr_tuner tuner)
{
    switch (tuner) {
    case RTLSDR_TUNER_E4000:
        return "E4000";
    case RTLSDR_TUNER_FC0012:
        return "FC0012";
    case RTLSDR_TUNER_FC0013:
        return "FC0013";
    case RTLSDR_TUNER_FC2580:
        return "FC2580";
    case RTLSDR_TUNER_R820T:
        return "R820T/R820T2";
    case RTLSDR_TUNER_R828D:
        return "R828D";
    case RTLSDR_TUNER_UNKNOWN:
    default:
        return "unknown";
    }
}

#if CONFIG_P4_ADSB_SDR_LIVE_ADSB
static void frame_callback(const modes_frame_t *frame, void *context)
{
    QueueHandle_t queue = (QueueHandle_t)context;
    if (xQueueSend(queue, frame, 0) != pdPASS) {
        portENTER_CRITICAL(&s_stats_lock);
        ++s_stats.queue_drops;
        portEXIT_CRITICAL(&s_stats_lock);
    }
}

static void frame_logger_task(void *context)
{
    QueueHandle_t queue = (QueueHandle_t)context;
    modes_frame_t frame;

    while (true) {
        if (xQueueReceive(queue, &frame, portMAX_DELAY) != pdPASS) {
            continue;
        }

        char raw[(sizeof(frame.msg) * 2U) + 1U];
        size_t message_bytes = frame.bits / 8U;
        for (size_t i = 0; i < message_bytes; ++i) {
            snprintf(raw + (i * 2U), sizeof(raw) - (i * 2U), "%02x", frame.msg[i]);
        }
        raw[message_bytes * 2U] = '\0';

        modes_decoded_t decoded;
        bool decoded_ok = modes_decode_with_icao(
            frame.msg,
            message_bytes,
            frame.address_parity ? frame.icao : 0U,
            &decoded
        );
        ESP_LOGI(
            "modes",
            "*%s; DF=%u ICAO=%06" PRIx32 " TC=%u signal=%u%s%s%s",
            raw,
            frame.df,
            frame.icao,
            frame.type_code,
            frame.signal,
            frame.address_parity ? " AP" : "",
            frame.one_bit_corrected ? " fixed=1" : "",
            frame.phase_corrected ? " phase" : ""
        );
        if (!decoded_ok) {
            continue;
        }
        uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000);
        aircraft_entry_t aircraft_snapshot;
        portENTER_CRITICAL(&s_aircraft_lock);
        aircraft_entry_t *aircraft = aircraft_table_update(
            s_aircraft,
            &decoded,
            now_ms
        );
        if (aircraft != NULL) {
            aircraft_snapshot = *aircraft;
        }
        portEXIT_CRITICAL(&s_aircraft_lock);
        if (aircraft == NULL) {
            ESP_LOGW("adsb", "failed to update aircraft table");
            continue;
        }
        if (decoded.cpr_valid && aircraft_snapshot.position_valid &&
            aircraft_snapshot.position_updated_ms == now_ms) {
            ESP_LOGI(
                "adsb",
                "ICAO=%06" PRIx32 " position=%.6f,%.6f altitude=%" PRId32
                " ft source=%u",
                aircraft_snapshot.icao,
                aircraft_snapshot.latitude_deg,
                aircraft_snapshot.longitude_deg,
                aircraft_snapshot.altitude_baro_ft,
                (unsigned)aircraft_snapshot.position_source
            );
        }
        if (decoded.callsign_valid) {
            ESP_LOGI(
                "adsb",
                "ICAO=%06" PRIx32 " callsign=%s category=%s",
                decoded.icao,
                decoded.callsign,
                decoded.category_valid ? decoded.category : "unknown"
            );
        } else if (decoded.altitude_baro_valid && decoded.cpr_valid) {
            ESP_LOGI(
                "adsb",
                "ICAO=%06" PRIx32 " altitude=%" PRId32
                " ft CPR=%s lat=%" PRIu32 " lon=%" PRIu32,
                decoded.icao,
                decoded.altitude_baro_ft,
                decoded.cpr_odd ? "odd" : "even",
                decoded.cpr_latitude,
                decoded.cpr_longitude
            );
        } else if (decoded.velocity_valid) {
            ESP_LOGI(
                "adsb",
                "ICAO=%06" PRIx32 " speed=%.1f kt track=%.1f deg"
                " vertical_rate=%" PRId32 " fpm source=%s",
                decoded.icao,
                decoded.ground_speed_kt,
                decoded.track_deg,
                decoded.vertical_rate_fpm,
                decoded.vertical_rate_source == MODES_VERTICAL_RATE_BAROMETRIC
                    ? "barometric"
                    : "geometric"
            );
        }
    }
}

static void demodulator_task(void *context)
{
    (void)context;
    uint8_t *buffer;

    while (true) {
        if (xQueueReceive(s_iq_ready_queue, &buffer, portMAX_DELAY) != pdPASS) {
            continue;
        }

        int64_t start_us = esp_timer_get_time();
        if (!modes_demod_process(s_demod, buffer, ASYNC_BUFFER_LENGTH)) {
            ESP_LOGE(TAG, "Mode S demodulator rejected a work buffer");
        }
        int64_t elapsed_us_64 = esp_timer_get_time() - start_us;
        uint32_t elapsed_us =
            elapsed_us_64 > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed_us_64;

        portENTER_CRITICAL(&s_stats_lock);
        if (elapsed_us > s_stats.max_demod_us) {
            s_stats.max_demod_us = elapsed_us;
        }
        portEXIT_CRITICAL(&s_stats_lock);

        if (xQueueSend(s_iq_free_queue, &buffer, portMAX_DELAY) != pdPASS) {
            ESP_LOGE(TAG, "failed to return IQ work buffer");
        }
    }
}
#endif

static void stream_callback(unsigned char *buffer, uint32_t length, void *context)
{
    (void)context;

    const int64_t callback_start_us = esp_timer_get_time();
    uint32_t callback_gap_us = 0;
    if (s_last_callback_us != 0) {
        int64_t gap_us = callback_start_us - s_last_callback_us;
        if (gap_us > UINT32_MAX) {
            callback_gap_us = UINT32_MAX;
        } else if (gap_us > 0) {
            callback_gap_us = (uint32_t)gap_us;
        }
    }
    s_last_callback_us = callback_start_us;

    uint64_t discontinuities = 0;
    uint64_t lost_bytes = 0;
#if CONFIG_P4_ADSB_SDR_COUNTER_TEST
    if (length > 0U && !s_counter_initialised) {
        s_expected_counter = buffer[0];
        s_counter_initialised = true;
    }
    for (uint32_t i = 0; i < length; ++i) {
        if (buffer[i] != s_expected_counter) {
            ++discontinuities;
            lost_bytes += (uint8_t)(buffer[i] - s_expected_counter);
            s_expected_counter = buffer[i];
        }
        ++s_expected_counter;
    }
#else
    uint8_t *work_buffer = NULL;
    uint32_t ready_depth = 0U;
    bool queued = false;
    if (length == ASYNC_BUFFER_LENGTH &&
        xQueueReceive(s_iq_free_queue, &work_buffer, 0) == pdPASS) {
        memcpy(work_buffer, buffer, length);
        if (xQueueSend(s_iq_ready_queue, &work_buffer, 0) == pdPASS) {
            queued = true;
            ready_depth = (uint32_t)uxQueueMessagesWaiting(s_iq_ready_queue);
        } else {
            (void)xQueueSend(s_iq_free_queue, &work_buffer, 0);
        }
    }
#endif

    int64_t processing_us_64 = esp_timer_get_time() - callback_start_us;
    uint32_t processing_us =
        processing_us_64 > UINT32_MAX ? UINT32_MAX : (uint32_t)processing_us_64;

    portENTER_CRITICAL(&s_stats_lock);
    s_stats.bytes += length;
    ++s_stats.transfers;
    if (length != ASYNC_BUFFER_LENGTH) {
        ++s_stats.short_transfers;
    }
    s_stats.discontinuities += discontinuities;
    s_stats.lost_bytes += lost_bytes;
#if CONFIG_P4_ADSB_SDR_LIVE_ADSB
    if (!queued) {
        ++s_stats.iq_queue_drops;
    }
    if (ready_depth > s_stats.max_iq_queue_depth) {
        s_stats.max_iq_queue_depth = ready_depth;
    }
#endif
    if (callback_gap_us > s_stats.max_callback_gap_us) {
        s_stats.max_callback_gap_us = callback_gap_us;
    }
    if (processing_us > s_stats.max_processing_us) {
        s_stats.max_processing_us = processing_us;
    }
    portEXIT_CRITICAL(&s_stats_lock);
}

static esp_err_t aircraft_json_handler(httpd_req_t *request)
{
    if (xSemaphoreTake(s_aircraft_json_lock, pdMS_TO_TICKS(1000)) != pdTRUE) {
        httpd_resp_set_status(request, "503 Service Unavailable");
        httpd_resp_send(request, "snapshot busy", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }
    httpd_resp_set_type(request, "application/json");
    esp_err_t result = httpd_resp_send(
        request,
        s_aircraft_json,
        s_aircraft_json_length
    );
    xSemaphoreGive(s_aircraft_json_lock);
    return result;
}

static esp_err_t receiver_json_handler(httpd_req_t *request)
{
    httpd_resp_set_type(request, "application/json");
    return httpd_resp_send(request, s_receiver_json, s_receiver_json_length);
}

static esp_err_t stats_json_handler(httpd_req_t *request)
{
    if (xSemaphoreTake(s_stats_json_lock, pdMS_TO_TICKS(1000)) != pdTRUE) {
        httpd_resp_set_status(request, "503 Service Unavailable");
        httpd_resp_send(request, "snapshot busy", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }
    httpd_resp_set_type(request, "application/json");
    esp_err_t result = httpd_resp_send(request, s_stats_json, s_stats_json_length);
    xSemaphoreGive(s_stats_json_lock);
    return result;
}

static bool start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 8080;
    config.stack_size = 4096;
    if (httpd_start(&s_http_server, &config) != ESP_OK) {
        return false;
    }

    const httpd_uri_t aircraft_uri = {
        .uri = "/data/aircraft.json",
        .method = HTTP_GET,
        .handler = aircraft_json_handler,
    };
    const httpd_uri_t receiver_uri = {
        .uri = "/data/receiver.json",
        .method = HTTP_GET,
        .handler = receiver_json_handler,
    };
    const httpd_uri_t stats_uri = {
        .uri = "/data/stats.json",
        .method = HTTP_GET,
        .handler = stats_json_handler,
    };
    if (httpd_register_uri_handler(s_http_server, &aircraft_uri) != ESP_OK ||
        httpd_register_uri_handler(s_http_server, &receiver_uri) != ESP_OK ||
        httpd_register_uri_handler(s_http_server, &stats_uri) != ESP_OK) {
        httpd_stop(s_http_server);
        s_http_server = NULL;
        return false;
    }
    return true;
}

static void reporter_task(void *context)
{
    (void)context;

    uint64_t previous_bytes = 0;
    uint64_t previous_frames = 0;
    int64_t previous_time_us = esp_timer_get_time();

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(REPORT_INTERVAL_MS));

        stream_stats_t snapshot;
        portENTER_CRITICAL(&s_stats_lock);
        snapshot = s_stats;
        portEXIT_CRITICAL(&s_stats_lock);

        const int64_t now_us = esp_timer_get_time();
        const int64_t elapsed_us = now_us - previous_time_us;
        const uint64_t interval_bytes = snapshot.bytes - previous_bytes;
        const double bytes_per_second =
            elapsed_us > 0 ? ((double)interval_bytes * 1000000.0) / (double)elapsed_us : 0.0;
        const double mib_per_second = bytes_per_second / (1024.0 * 1024.0);

#if CONFIG_P4_ADSB_SDR_COUNTER_TEST
        ESP_LOGI(
            TAG,
            "stream %.3f MiB/s, total %.1f MiB, transfers=%" PRIu64
            ", short=%" PRIu64 ", discontinuities=%" PRIu64 ", lost=%" PRIu64
            ", max_gap=%" PRIu32 " us, max_work=%" PRIu32
            " us, DMA free=%u largest=%u",
            mib_per_second,
            (double)snapshot.bytes / (1024.0 * 1024.0),
            snapshot.transfers,
            snapshot.short_transfers,
            snapshot.discontinuities,
            snapshot.lost_bytes,
            snapshot.max_callback_gap_us,
            snapshot.max_processing_us,
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)
        );
#else
        modes_demod_stats_t demod_stats = {0};
        modes_demod_get_stats(s_demod, &demod_stats);
        portENTER_CRITICAL(&s_aircraft_lock);
        size_t expired_aircraft = aircraft_table_expire(
            s_aircraft,
            (uint64_t)(now_us / 1000)
        );
        size_t aircraft_count = aircraft_table_snapshot(
            s_aircraft,
            s_aircraft_snapshot,
            AIRCRAFT_TABLE_CAPACITY
        );
        portEXIT_CRITICAL(&s_aircraft_lock);
        size_t json_length = 0U;
        if (xSemaphoreTake(s_aircraft_json_lock, pdMS_TO_TICKS(1000)) == pdTRUE) {
            json_length = compat_json_serialize_aircraft(
                s_aircraft_snapshot,
                aircraft_count,
                (uint64_t)(now_us / 1000),
                demod_stats.good_crc,
                s_aircraft_json,
                AIRCRAFT_JSON_BUFFER_SIZE
            );
            s_aircraft_json_length = json_length;
            xSemaphoreGive(s_aircraft_json_lock);
        }
        if (json_length == 0U) {
            ESP_LOGE(TAG, "aircraft JSON snapshot overflow");
        }
        compat_receiver_stats_t receiver_stats = {
            .start_seconds = 0U,
            .end_seconds = (uint64_t)(now_us / 1000000),
            .samples_processed = demod_stats.iq_bytes / BYTES_PER_SAMPLE,
            .modes = demod_stats.candidates,
            .accepted = demod_stats.good_crc,
            .iq_bytes = snapshot.bytes,
            .usb_transfers = snapshot.transfers,
            .short_transfers = snapshot.short_transfers,
            .frame_queue_drops = snapshot.queue_drops,
            .iq_queue_drops = snapshot.iq_queue_drops,
            .reconnects = snapshot.reconnects,
            .preambles = demod_stats.preambles,
            .df11 = demod_stats.df11,
            .df17 = demod_stats.df17,
            .df18 = demod_stats.df18,
            .address_parity = demod_stats.address_parity,
            .one_bit_corrected = demod_stats.one_bit_corrected,
            .phase_corrected = demod_stats.phase_corrected,
            .max_callback_us = snapshot.max_processing_us,
            .max_demod_us = snapshot.max_demod_us,
            .max_iq_queue_depth = snapshot.max_iq_queue_depth,
            .aircraft_count = aircraft_count,
        };
        if (xSemaphoreTake(s_stats_json_lock, pdMS_TO_TICKS(1000)) == pdTRUE) {
            s_stats_json_length = compat_json_serialize_stats(
                &receiver_stats,
                s_stats_json,
                sizeof(s_stats_json)
            );
            xSemaphoreGive(s_stats_json_lock);
        }
        if (s_stats_json_length == 0U) {
            ESP_LOGE(TAG, "stats JSON snapshot overflow");
        }
        if (expired_aircraft > 0U) {
            ESP_LOGI(TAG, "expired %u stale aircraft", (unsigned)expired_aircraft);
        }
        const uint64_t interval_frames = demod_stats.good_crc - previous_frames;
        const double frames_per_second =
            elapsed_us > 0 ? ((double)interval_frames * 1000000.0) / (double)elapsed_us : 0.0;

        ESP_LOGI(
            TAG,
            "stream %.3f MiB/s, frames=%.1f/s total=%" PRIu64
            " (DF11=%" PRIu64 " DF17=%" PRIu64 " DF18=%" PRIu64
            " AP=%" PRIu64 " fixed=%" PRIu64 " phase=%" PRIu64
            "), aircraft=%u, json=%u bytes, preambles=%" PRIu64 " candidates=%" PRIu64
            ", frame_drops=%" PRIu64 ", iq_drops=%" PRIu64 ", short=%" PRIu64
            ", max_gap=%" PRIu32 " us, max_cb=%" PRIu32
            " us, max_demod=%" PRIu32 " us, iq_depth=%" PRIu32
            ", peak=%u, DMA free=%u largest=%u",
            mib_per_second,
            frames_per_second,
            demod_stats.good_crc,
            demod_stats.df11,
            demod_stats.df17,
            demod_stats.df18,
            demod_stats.address_parity,
            demod_stats.one_bit_corrected,
            demod_stats.phase_corrected,
            (unsigned)aircraft_count,
            (unsigned)json_length,
            demod_stats.preambles,
            demod_stats.candidates,
            snapshot.queue_drops,
            snapshot.iq_queue_drops,
            snapshot.short_transfers,
            snapshot.max_callback_gap_us,
            snapshot.max_processing_us,
            snapshot.max_demod_us,
            snapshot.max_iq_queue_depth,
            demod_stats.peak_magnitude,
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)
        );
        previous_frames = demod_stats.good_crc;
#endif

        previous_bytes = snapshot.bytes;
        previous_time_us = now_us;
    }
}

static bool configure_live_adsb(rtlsdr_dev_t *device)
{
#if CONFIG_P4_ADSB_SDR_COUNTER_TEST
    int result = rtlsdr_set_sample_rate(device, SAMPLE_RATE_HZ);
    if (result == 0) {
        result = rtlsdr_set_testmode(device, 1);
    }
    return result == 0;
#else
    int result = rtlsdr_set_tuner_gain_mode(device, 1);
    if (result != 0) {
        ESP_LOGE(TAG, "rtlsdr_set_tuner_gain_mode failed: %d", result);
        return false;
    }

    int gain_count = rtlsdr_get_tuner_gains(device, NULL);
    if (gain_count <= 0 || gain_count > 64) {
        ESP_LOGE(TAG, "invalid tuner gain count: %d", gain_count);
        return false;
    }
    int gains[64];
    gain_count = rtlsdr_get_tuner_gains(device, gains);
    int gain = gains[gain_count - 1];
    result = rtlsdr_set_tuner_gain(device, gain);
    if (result != 0) {
        ESP_LOGE(TAG, "rtlsdr_set_tuner_gain %.1f dB failed: %d", gain / 10.0, result);
        return false;
    }

    result = rtlsdr_set_agc_mode(device, 0);
    if (result == 0) {
        result = rtlsdr_set_center_freq(device, CENTRE_FREQUENCY_HZ);
    }
    if (result == 0) {
        result = rtlsdr_set_sample_rate(device, SAMPLE_RATE_HZ);
    }
    if (result == 0) {
        result = rtlsdr_set_testmode(device, 0);
    }
    if (result != 0) {
        ESP_LOGE(TAG, "RTL-SDR RF configuration failed: %d", result);
        return false;
    }

    ESP_LOGI(
        TAG,
        "RF configured: %.3f MHz, %.1f dB gain, %u samples/s",
        CENTRE_FREQUENCY_HZ / 1000000.0,
        rtlsdr_get_tuner_gain(device) / 10.0,
        SAMPLE_RATE_HZ
    );
    return true;
#endif
}

static rtlsdr_dev_t *wait_for_configured_device(void)
{
    while (true) {
        uint32_t device_count = rtlsdr_get_device_count();
        if (device_count == 0U) {
            ESP_LOGI(TAG, "waiting for a supported RTL2832U dongle on the USB host port");
            vTaskDelay(pdMS_TO_TICKS(CONFIG_P4_ADSB_SDR_RECONNECT_DELAY_S * 1000U));
            continue;
        }

        ESP_LOGI(TAG, "found %" PRIu32 " supported RTL-SDR device(s)", device_count);
        for (uint32_t i = 0; i < device_count; ++i) {
            char manufacturer[256] = {0};
            char product[256] = {0};
            char serial[256] = {0};
            (void)rtlsdr_get_device_usb_strings(i, manufacturer, product, serial);
            ESP_LOGI(
                TAG,
                "device %" PRIu32 ": %s; manufacturer='%s' product='%s' serial='%s'",
                i,
                rtlsdr_get_device_name(i),
                manufacturer,
                product,
                serial
            );
        }

        rtlsdr_dev_t *device = NULL;
        int result = rtlsdr_open(&device, 0);
        if (result != 0 || device == NULL) {
            ESP_LOGW(TAG, "rtlsdr_open failed: %d; retrying", result);
            vTaskDelay(pdMS_TO_TICKS(CONFIG_P4_ADSB_SDR_RECONNECT_DELAY_S * 1000U));
            continue;
        }

        ESP_LOGI(
            TAG,
            "opened device 0 with %s tuner",
            tuner_name(rtlsdr_get_tuner_type(device))
        );
        if (!configure_live_adsb(device)) {
            ESP_LOGW(TAG, "RTL-SDR configuration failed; retrying");
            rtlsdr_close(device);
            vTaskDelay(pdMS_TO_TICKS(CONFIG_P4_ADSB_SDR_RECONNECT_DELAY_S * 1000U));
            continue;
        }

        result = rtlsdr_reset_buffer(device);
        if (result != 0) {
            ESP_LOGW(TAG, "rtlsdr_reset_buffer failed: %d; retrying", result);
            rtlsdr_close(device);
            vTaskDelay(pdMS_TO_TICKS(CONFIG_P4_ADSB_SDR_RECONNECT_DELAY_S * 1000U));
            continue;
        }
        return device;
    }
}

void app_main(void)
{
#if CONFIG_P4_ADSB_SDR_COUNTER_TEST
    ESP_LOGI(TAG, "ESP32-P4 ADS-B Receiver RTL-SDR counter-stream test");
#else
    ESP_LOGI(TAG, "ESP32-P4 ADS-B Receiver live 1090 MHz ADS-B test");
#endif
    ESP_LOGI(
        TAG,
        "target=%u samples/s, expected=%u bytes/s, buffers=%u x %u bytes",
        SAMPLE_RATE_HZ,
        SAMPLE_RATE_HZ * BYTES_PER_SAMPLE,
        ASYNC_BUFFER_COUNT,
        ASYNC_BUFFER_LENGTH
    );

    usbhost_begin();

#if CONFIG_P4_ADSB_SDR_LIVE_ADSB
    s_frame_queue = xQueueCreate(FRAME_QUEUE_LENGTH, sizeof(modes_frame_t));
    if (s_frame_queue == NULL) {
        ESP_LOGE(TAG, "failed to create Mode S frame queue");
        return;
    }
    s_demod = modes_demod_create(ASYNC_BUFFER_LENGTH, frame_callback, s_frame_queue);
    if (s_demod == NULL) {
        ESP_LOGE(TAG, "failed to allocate Mode S demodulator");
        return;
    }
    s_iq_free_queue = xQueueCreate(IQ_WORK_BUFFER_COUNT, sizeof(uint8_t *));
    s_iq_ready_queue = xQueueCreate(IQ_WORK_BUFFER_COUNT, sizeof(uint8_t *));
    s_iq_work_buffers = heap_caps_malloc(
        IQ_WORK_BUFFER_COUNT * ASYNC_BUFFER_LENGTH,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );
    if (s_iq_free_queue == NULL || s_iq_ready_queue == NULL || s_iq_work_buffers == NULL) {
        ESP_LOGE(TAG, "failed to allocate IQ worker queues");
        return;
    }
    for (size_t i = 0; i < IQ_WORK_BUFFER_COUNT; ++i) {
        uint8_t *work_buffer = s_iq_work_buffers + (i * ASYNC_BUFFER_LENGTH);
        if (xQueueSend(s_iq_free_queue, &work_buffer, 0) != pdPASS) {
            ESP_LOGE(TAG, "failed to initialise IQ work queue");
            return;
        }
    }
    s_aircraft = aircraft_table_create();
    if (s_aircraft == NULL) {
        ESP_LOGE(TAG, "failed to allocate aircraft table");
        return;
    }
    s_aircraft_snapshot = heap_caps_calloc(
        AIRCRAFT_TABLE_CAPACITY,
        sizeof(*s_aircraft_snapshot),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );
    s_aircraft_json = heap_caps_malloc(
        AIRCRAFT_JSON_BUFFER_SIZE,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );
    if (s_aircraft_snapshot == NULL || s_aircraft_json == NULL) {
        ESP_LOGE(TAG, "failed to allocate aircraft JSON snapshot buffers");
        return;
    }
    s_aircraft_json_lock = xSemaphoreCreateMutex();
    s_stats_json_lock = xSemaphoreCreateMutex();
    if (s_aircraft_json_lock == NULL || s_stats_json_lock == NULL) {
        ESP_LOGE(TAG, "failed to create JSON mutex");
        return;
    }
    s_aircraft_json_length = compat_json_serialize_aircraft(
        NULL,
        0U,
        (uint64_t)(esp_timer_get_time() / 1000),
        0U,
        s_aircraft_json,
        AIRCRAFT_JSON_BUFFER_SIZE
    );
    s_receiver_json_length = compat_json_serialize_receiver(
        strtod(CONFIG_P4_ADSB_RECEIVER_LATITUDE, NULL),
        strtod(CONFIG_P4_ADSB_RECEIVER_LONGITUDE, NULL),
        RECEIVER_VERSION,
        s_receiver_json,
        sizeof(s_receiver_json)
    );
    compat_receiver_stats_t initial_stats = {0};
    s_stats_json_length = compat_json_serialize_stats(
        &initial_stats,
        s_stats_json,
        sizeof(s_stats_json)
    );
    if (s_aircraft_json_length == 0U ||
        s_receiver_json_length == 0U ||
        s_stats_json_length == 0U ||
        esp_netif_init() != ESP_OK ||
        esp_event_loop_create_default() != ESP_OK) {
        ESP_LOGE(TAG, "failed to initialise aircraft JSON networking");
        return;
    }
    (void)receiver_wifi_start();
    if (!start_http_server()) {
        ESP_LOGE(TAG, "failed to start aircraft JSON HTTP server");
        return;
    }
    ESP_LOGI(
        TAG,
        "HTTP endpoints ready on port 8080: aircraft.json, receiver.json, stats.json"
    );
    if (!aircraft_table_set_receiver_reference(
            s_aircraft,
            strtod(CONFIG_P4_ADSB_RECEIVER_LATITUDE, NULL),
            strtod(CONFIG_P4_ADSB_RECEIVER_LONGITUDE, NULL),
            CONFIG_P4_ADSB_RECEIVER_CPR_MAX_RANGE_NM)) {
        ESP_LOGE(TAG, "invalid receiver reference position");
        return;
    }
    if (!aircraft_table_set_position_limits(
            s_aircraft,
            CONFIG_P4_ADSB_CPR_MAX_AIRCRAFT_SPEED_KT,
            CONFIG_P4_ADSB_CPR_MOVEMENT_MARGIN_NM)) {
        ESP_LOGE(TAG, "invalid CPR movement limits");
        return;
    }
    ESP_LOGI(
        TAG,
        "CPR receiver reference: %s, %s, max range=%d NM, speed=%d kt + %d NM",
        CONFIG_P4_ADSB_RECEIVER_LATITUDE,
        CONFIG_P4_ADSB_RECEIVER_LONGITUDE,
        CONFIG_P4_ADSB_RECEIVER_CPR_MAX_RANGE_NM,
        CONFIG_P4_ADSB_CPR_MAX_AIRCRAFT_SPEED_KT,
        CONFIG_P4_ADSB_CPR_MOVEMENT_MARGIN_NM);
    if (xTaskCreate(frame_logger_task, "modes_logger", 4096, s_frame_queue, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create Mode S logger task");
        return;
    }
    if (xTaskCreatePinnedToCore(
            demodulator_task,
            "modes_demod",
            4096,
            NULL,
            6,
            NULL,
            1) != pdPASS) {
        ESP_LOGE(TAG, "failed to create Mode S demodulator task");
        return;
    }
#endif

    if (xTaskCreate(reporter_task, "sdr_reporter", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create reporter task");
        return;
    }

#if CONFIG_P4_ADSB_SDR_COUNTER_TEST
    ESP_LOGI(TAG, "starting RTL2832 counter stream");
#else
    ESP_LOGI(TAG, "starting live IQ stream and Mode S demodulator");
#endif
    bool first_stream = true;
    while (true) {
        rtlsdr_dev_t *device = wait_for_configured_device();
        if (!first_stream) {
            portENTER_CRITICAL(&s_stats_lock);
            ++s_stats.reconnects;
            portEXIT_CRITICAL(&s_stats_lock);
            ESP_LOGI(TAG, "RTL-SDR reconnected; resuming stream");
        }
        first_stream = false;
        s_last_callback_us = 0;
#if CONFIG_P4_ADSB_SDR_COUNTER_TEST
        s_counter_initialised = false;
#endif
        int result = rtlsdr_read_async(
            device,
            stream_callback,
            NULL,
            ASYNC_BUFFER_COUNT,
            ASYNC_BUFFER_LENGTH
        );
        ESP_LOGW(
            TAG,
            "stream stopped: %d; reconnecting in %d seconds",
            result,
            CONFIG_P4_ADSB_SDR_RECONNECT_DELAY_S
        );
        rtlsdr_close(device);
        vTaskDelay(pdMS_TO_TICKS(CONFIG_P4_ADSB_SDR_RECONNECT_DELAY_S * 1000U));
    }
}
