#include "receiver_wifi.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "nvs_flash.h"

static const char *TAG = "receiver_wifi";

#if CONFIG_P4_ADSB_WIFI_ENABLED

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAILED_BIT BIT1
#define WIFI_SSID_MAX_LENGTH 32U
#define WIFI_PASSPHRASE_MAX_LENGTH 63U

#if CONFIG_P4_ADSB_WIFI_STATION || CONFIG_P4_ADSB_WIFI_AUTOMATIC

static EventGroupHandle_t s_wifi_events;
static esp_netif_t *s_station_netif;
static unsigned int s_retry_count;

static void wifi_event_handler(
    void *context,
    esp_event_base_t event_base,
    int32_t event_id,
    void *event_data)
{
    (void)context;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        (void)esp_wifi_connect();
        return;
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_count < CONFIG_P4_ADSB_WIFI_MAX_RETRIES) {
            ++s_retry_count;
            ESP_LOGW(
                TAG,
                "station disconnected; retry %u/%u",
                s_retry_count,
                CONFIG_P4_ADSB_WIFI_MAX_RETRIES);
            (void)esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_wifi_events, WIFI_FAILED_BIT);
        }
        return;
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = event_data;
        ESP_LOGI(TAG, "station address " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_count = 0;
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
    }
}

#endif

static bool initialise_wifi(void)
{
    esp_err_t result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        result = nvs_flash_erase();
        if (result == ESP_OK) {
            result = nvs_flash_init();
        }
    }
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "failed to initialise NVS: %s", esp_err_to_name(result));
        return false;
    }

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    result = esp_wifi_init(&init_config);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "ESP-Hosted Wi-Fi init failed: %s", esp_err_to_name(result));
        return false;
    }

    return true;
}

#if CONFIG_P4_ADSB_WIFI_STATION || CONFIG_P4_ADSB_WIFI_AUTOMATIC

static bool start_station(void)
{
    size_t ssid_length = strlen(CONFIG_P4_ADSB_WIFI_SSID);
    size_t password_length = strlen(CONFIG_P4_ADSB_WIFI_PASSWORD);
    if (ssid_length == 0U || ssid_length > WIFI_SSID_MAX_LENGTH) {
        ESP_LOGE(TAG, "station SSID must contain 1-%u bytes", WIFI_SSID_MAX_LENGTH);
        return false;
    }
    if (password_length > WIFI_PASSPHRASE_MAX_LENGTH) {
        ESP_LOGE(TAG, "station password exceeds %u bytes", WIFI_PASSPHRASE_MAX_LENGTH);
        return false;
    }
    s_wifi_events = xEventGroupCreate();
    if (s_wifi_events == NULL) {
        ESP_LOGE(TAG, "failed to create Wi-Fi event group");
        return false;
    }
    s_station_netif = esp_netif_create_default_wifi_sta();
    if (s_station_netif == NULL) {
        ESP_LOGE(TAG, "failed to create station network interface");
        return false;
    }
    esp_err_t result =
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL);
    if (result == ESP_OK) {
        result = esp_event_handler_register(
            IP_EVENT,
            IP_EVENT_STA_GOT_IP,
            wifi_event_handler,
            NULL);
    }
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "failed to register Wi-Fi event handlers: %s", esp_err_to_name(result));
        return false;
    }
    wifi_config_t station_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    strlcpy(
        (char *)station_config.sta.ssid,
        CONFIG_P4_ADSB_WIFI_SSID,
        sizeof(station_config.sta.ssid));
    strlcpy(
        (char *)station_config.sta.password,
        CONFIG_P4_ADSB_WIFI_PASSWORD,
        sizeof(station_config.sta.password));
    if (CONFIG_P4_ADSB_WIFI_PASSWORD[0] == '\0') {
        station_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }

    result = esp_wifi_set_mode(WIFI_MODE_STA);
    if (result == ESP_OK) {
        result = esp_wifi_set_config(WIFI_IF_STA, &station_config);
    }
    if (result == ESP_OK) {
        result = esp_wifi_set_ps(WIFI_PS_NONE);
    }
    if (result == ESP_OK) {
        result = esp_wifi_start();
    }
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "failed to start Wi-Fi station: %s", esp_err_to_name(result));
        return false;
    }

    ESP_LOGI(TAG, "connecting to '%s' through the onboard ESP32-C6", CONFIG_P4_ADSB_WIFI_SSID);
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_events,
        WIFI_CONNECTED_BIT | WIFI_FAILED_BIT,
        pdFALSE,
        pdFALSE,
        pdMS_TO_TICKS(CONFIG_P4_ADSB_WIFI_CONNECT_TIMEOUT_S * 1000U));
    if ((bits & WIFI_CONNECTED_BIT) != 0U) {
        return true;
    }

    ESP_LOGE(
        TAG,
        "no station address after %u seconds; receiver will continue offline",
        CONFIG_P4_ADSB_WIFI_CONNECT_TIMEOUT_S);
    return false;
}

static void stop_station(void)
{
    (void)esp_wifi_stop();
    (void)esp_event_handler_unregister(
        IP_EVENT,
        IP_EVENT_STA_GOT_IP,
        wifi_event_handler);
    (void)esp_event_handler_unregister(
        WIFI_EVENT,
        ESP_EVENT_ANY_ID,
        wifi_event_handler);
    if (s_station_netif != NULL) {
        esp_netif_destroy_default_wifi(s_station_netif);
        s_station_netif = NULL;
    }
    if (s_wifi_events != NULL) {
        vEventGroupDelete(s_wifi_events);
        s_wifi_events = NULL;
    }
    s_retry_count = 0U;
}

#endif

#if CONFIG_P4_ADSB_WIFI_SOFTAP || CONFIG_P4_ADSB_WIFI_AUTOMATIC
static bool start_softap(void)
{
    size_t ssid_length = strlen(CONFIG_P4_ADSB_WIFI_AP_SSID);
    size_t password_length = strlen(CONFIG_P4_ADSB_WIFI_AP_PASSWORD);
    if (ssid_length == 0U || ssid_length > WIFI_SSID_MAX_LENGTH) {
        ESP_LOGE(TAG, "access-point SSID must contain 1-%u bytes", WIFI_SSID_MAX_LENGTH);
        return false;
    }
    if (password_length > WIFI_PASSPHRASE_MAX_LENGTH ||
        (password_length > 0U && password_length < 8U)) {
        ESP_LOGE(
            TAG,
            "access-point password must be empty or contain 8-%u bytes",
            WIFI_PASSPHRASE_MAX_LENGTH);
        return false;
    }
    if (esp_netif_create_default_wifi_ap() == NULL) {
        ESP_LOGE(TAG, "failed to create access-point network interface");
        return false;
    }

    wifi_config_t access_point_config = {
        .ap = {
            .channel = CONFIG_P4_ADSB_WIFI_AP_CHANNEL,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    strlcpy(
        (char *)access_point_config.ap.ssid,
        CONFIG_P4_ADSB_WIFI_AP_SSID,
        sizeof(access_point_config.ap.ssid));
    access_point_config.ap.ssid_len = strlen(CONFIG_P4_ADSB_WIFI_AP_SSID);
    strlcpy(
        (char *)access_point_config.ap.password,
        CONFIG_P4_ADSB_WIFI_AP_PASSWORD,
        sizeof(access_point_config.ap.password));
    if (password_length == 0U) {
        access_point_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    esp_err_t result = esp_wifi_set_mode(WIFI_MODE_AP);
    if (result == ESP_OK) {
        result = esp_wifi_set_config(WIFI_IF_AP, &access_point_config);
    }
    if (result == ESP_OK) {
        result = esp_wifi_start();
    }
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "failed to start Wi-Fi access point: %s", esp_err_to_name(result));
        return false;
    }

    ESP_LOGI(
        TAG,
        "access point '%s' ready on channel %u; HTTP address 192.168.4.1",
        CONFIG_P4_ADSB_WIFI_AP_SSID,
        CONFIG_P4_ADSB_WIFI_AP_CHANNEL);
    return true;
}

#endif

bool receiver_wifi_start(void)
{
    if (!initialise_wifi()) {
        return false;
    }
#if CONFIG_P4_ADSB_WIFI_AUTOMATIC
    if (start_station()) {
        return true;
    }
    ESP_LOGW(TAG, "station unavailable; starting fallback access point");
    stop_station();
    return start_softap();
#elif CONFIG_P4_ADSB_WIFI_STATION
    return start_station();
#else
    return start_softap();
#endif
}

#else

bool receiver_wifi_start(void)
{
    ESP_LOGI(TAG, "Wi-Fi disabled in project configuration");
    return false;
}

#endif
