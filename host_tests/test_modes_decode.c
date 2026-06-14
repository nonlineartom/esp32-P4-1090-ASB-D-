#include "aircraft_table.h"
#include "compat_json.h"
#include "modes_cpr.h"
#include "modes_decode.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_identification(void)
{
    const uint8_t msg[] = {
        0x8d, 0x40, 0x60, 0x14, 0x23, 0x15, 0xa6,
        0x74, 0xcd, 0x90, 0xa0, 0x20, 0x7e, 0x8a,
    };
    modes_decoded_t decoded;

    assert(modes_decode(msg, sizeof(msg), &decoded));
    assert(decoded.df == 17U);
    assert(decoded.icao == 0x406014U);
    assert(decoded.type_code == 4U);
    assert(decoded.subtype == 3U);
    assert(decoded.callsign_valid);
    assert(strcmp(decoded.callsign, "EZY43YB") == 0);
    assert(decoded.category_valid);
    assert(strcmp(decoded.category, "A3") == 0);
}

static void test_airborne_position(void)
{
    const uint8_t msg[] = {
        0x8f, 0x40, 0x60, 0x14, 0x58, 0xc3, 0x77,
        0x4b, 0x6d, 0xe4, 0x50, 0x02, 0x81, 0x61,
    };
    modes_decoded_t decoded;

    assert(modes_decode(msg, sizeof(msg), &decoded));
    assert(decoded.type_code == 11U);
    assert(decoded.altitude_baro_valid);
    assert(decoded.altitude_baro_ft == 37975);
    assert(decoded.cpr_valid);
    assert(decoded.cpr_odd);
    assert(!decoded.cpr_time_sync);
    assert(decoded.cpr_latitude == 107958U);
    assert(decoded.cpr_longitude == 123984U);
}

static void test_surface_position(void)
{
    const uint8_t msg[] = {
        0x8c, 0x48, 0x41, 0x75, 0x3a, 0x9a, 0x15,
        0x32, 0x37, 0xae, 0xf0, 0xf2, 0x75, 0xbe,
    };
    modes_decoded_t decoded;

    assert(modes_decode(msg, sizeof(msg), &decoded));
    assert(decoded.type_code == 7U);
    assert(decoded.cpr_valid);
    assert(decoded.cpr_surface);
    assert(decoded.cpr_odd);
    assert(decoded.cpr_latitude == 39195U);
    assert(decoded.cpr_longitude == 110320U);
    assert(decoded.velocity_valid);
    assert(fabsf(decoded.ground_speed_kt - 17.0f) < 0.01f);
    assert(fabsf(decoded.track_deg - 92.8125f) < 0.01f);
}

static void test_airborne_velocity(void)
{
    const uint8_t msg[] = {
        0x8d, 0x40, 0x60, 0x14, 0x99, 0x0c, 0xd0,
        0x2a, 0xf8, 0x08, 0x08, 0xb1, 0xe5, 0xe5,
    };
    modes_decoded_t decoded;

    assert(modes_decode(msg, sizeof(msg), &decoded));
    assert(decoded.type_code == 19U);
    assert(decoded.subtype == 1U);
    assert(decoded.velocity_valid);
    assert(fabsf(decoded.ground_speed_kt - 399.7f) < 0.2f);
    assert(fabsf(decoded.track_deg - 328.8f) < 0.2f);
    assert(decoded.vertical_rate_valid);
    assert(decoded.vertical_rate_fpm == -64);
    assert(decoded.vertical_rate_source == MODES_VERTICAL_RATE_BAROMETRIC);
}

static void test_geometric_altitude(void)
{
    uint8_t msg[] = {
        0x8d, 0x40, 0x60, 0x14, 0xa0, 0xc3, 0x77,
        0x4b, 0x6d, 0xe4, 0x50, 0x00, 0x00, 0x00,
    };
    modes_decoded_t decoded;

    assert(modes_decode(msg, sizeof(msg), &decoded));
    assert(decoded.type_code == 20U);
    assert(decoded.altitude_geom_valid);
    assert(decoded.altitude_geom_ft == 37975);
    assert(!decoded.altitude_baro_valid);
    assert(decoded.cpr_valid);
}

static void test_squawk(void)
{
    const uint8_t synthetic_7000[] = {
        0x8d, 0x40, 0x60, 0x14, 0xe1, 0x0a, 0x80,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    const uint8_t live_4420[] = {
        0x8d, 0x4d, 0x22, 0x11, 0xe1, 0x04, 0x82,
        0x00, 0x00, 0x00, 0x00, 0x25, 0x70, 0xfd,
    };
    modes_decoded_t decoded;

    assert(modes_decode(synthetic_7000, sizeof(synthetic_7000), &decoded));
    assert(decoded.type_code == 28U);
    assert(decoded.subtype == 1U);
    assert(decoded.squawk_valid);
    assert(strcmp(decoded.squawk, "7000") == 0);

    assert(modes_decode(live_4420, sizeof(live_4420), &decoded));
    assert(decoded.icao == 0x4d2211U);
    assert(decoded.squawk_valid);
    assert(strcmp(decoded.squawk, "4420") == 0);
}

static void test_df11_and_invalid_lengths(void)
{
    const uint8_t df11[] = {0x5d, 0x40, 0x60, 0x14, 0xac, 0x0b, 0xb5};
    modes_decoded_t decoded;

    assert(modes_decode(df11, sizeof(df11), &decoded));
    assert(decoded.df == 11U);
    assert(decoded.icao == 0x406014U);
    assert(!modes_decode(df11, 6U, &decoded));
}

static void test_address_parity_reply_fields(void)
{
    const uint8_t df4_altitude[] = {
        0x20, 0x00, 0x06, 0xb8, 0x00, 0x00, 0x00,
    };
    const uint8_t df5_identity[] = {
        0x28, 0x00, 0x0a, 0x80, 0x00, 0x00, 0x00,
    };
    modes_decoded_t decoded;

    assert(!modes_decode(df4_altitude, sizeof(df4_altitude), &decoded));
    assert(modes_decode_with_icao(
        df4_altitude, sizeof(df4_altitude), 0x406014U, &decoded
    ));
    assert(decoded.df == 4U);
    assert(decoded.icao == 0x406014U);
    assert(decoded.altitude_baro_valid);
    assert(decoded.altitude_baro_ft == 10000);

    assert(modes_decode_with_icao(
        df5_identity, sizeof(df5_identity), 0x406014U, &decoded
    ));
    assert(decoded.df == 5U);
    assert(decoded.icao == 0x406014U);
    assert(decoded.squawk_valid);
    assert(strcmp(decoded.squawk, "7000") == 0);
}

static void test_aircraft_table_merges_fields(void)
{
    const uint8_t identification[] = {
        0x8d, 0x40, 0x60, 0x14, 0x23, 0x15, 0xa6,
        0x74, 0xcd, 0x90, 0xa0, 0x20, 0x7e, 0x8a,
    };
    const uint8_t position[] = {
        0x8f, 0x40, 0x60, 0x14, 0x58, 0xc3, 0x77,
        0x4b, 0x6d, 0xe4, 0x50, 0x02, 0x81, 0x61,
    };
    const uint8_t velocity[] = {
        0x8d, 0x40, 0x60, 0x14, 0x99, 0x0c, 0xd0,
        0x2a, 0xf8, 0x08, 0x08, 0xb1, 0xe5, 0xe5,
    };
    modes_decoded_t decoded;
    aircraft_table_t *table = aircraft_table_create();
    assert(table != NULL);

    assert(modes_decode(identification, sizeof(identification), &decoded));
    assert(aircraft_table_update(table, &decoded, 1000U) != NULL);
    assert(modes_decode(position, sizeof(position), &decoded));
    assert(aircraft_table_update(table, &decoded, 2000U) != NULL);
    assert(modes_decode(velocity, sizeof(velocity), &decoded));
    assert(aircraft_table_update(table, &decoded, 3000U) != NULL);

    aircraft_entry_t snapshot[2];
    assert(aircraft_table_count(table) == 1U);
    assert(aircraft_table_snapshot(table, snapshot, 2U) == 1U);
    assert(snapshot[0].icao == 0x406014U);
    assert(snapshot[0].messages == 3U);
    assert(strcmp(snapshot[0].callsign, "EZY43YB") == 0);
    assert(snapshot[0].altitude_baro_ft == 37975);
    assert(snapshot[0].cpr_odd.valid);
    assert(snapshot[0].velocity_valid);
    assert(snapshot[0].last_seen_ms == 3000U);

    aircraft_table_destroy(table);
}

static void test_global_airborne_cpr_reference_pair(void)
{
    modes_position_t position;

    assert(modes_cpr_decode_airborne_global(
        93000U,
        51372U,
        74158U,
        50194U,
        false,
        &position
    ));
    assert(fabs(position.latitude_deg - 52.2572021484) < 0.000001);
    assert(fabs(position.longitude_deg - 3.9193725586) < 0.000001);

    assert(modes_cpr_decode_airborne_global(
        93000U,
        51372U,
        74158U,
        50194U,
        true,
        &position
    ));
    assert(fabs(position.latitude_deg - 52.2657801741) < 0.000001);
    assert(fabs(position.longitude_deg - 3.9389125279) < 0.000001);
}

static void test_receiver_relative_airborne_cpr(void)
{
    modes_position_t position;

    assert(modes_cpr_decode_airborne_local(
        93000U,
        51372U,
        false,
        52.25,
        3.90,
        &position
    ));
    assert(fabs(position.latitude_deg - 52.2572021484) < 0.000001);
    assert(fabs(position.longitude_deg - 3.9193725586) < 0.000001);
    assert(modes_cpr_distance_nm(52.25, 3.90, position.latitude_deg, position.longitude_deg) < 1.0);
}

static void test_surface_cpr_reference_pair(void)
{
    modes_position_t position;

    assert(modes_cpr_decode_surface_global(
        115609U, 116941U, 39199U, 110269U, true,
        51.990, 4.375, &position
    ));
    assert(fabs(position.latitude_deg - 52.320607) < 0.000001);
    assert(fabs(position.longitude_deg - 4.734735) < 0.000001);

    assert(modes_cpr_decode_surface_local(
        39195U, 110320U, true, 51.990, 4.375, &position
    ));
    assert(fabs(position.latitude_deg - 52.320561) < 0.000001);
    assert(fabs(position.longitude_deg - 4.735735) < 0.000001);
}

static void test_aircraft_table_receiver_relative_position(void)
{
    modes_decoded_t decoded = {
        .df = 17U,
        .type_code = 11U,
        .icao = 0x40621dU,
        .cpr_valid = true,
        .cpr_latitude = 93000U,
        .cpr_longitude = 51372U,
    };
    aircraft_table_t *table = aircraft_table_create();
    assert(table != NULL);
    assert(aircraft_table_set_receiver_reference(table, 52.25, 3.90, 180.0));

    aircraft_entry_t *entry = aircraft_table_update(table, &decoded, 1000U);
    assert(entry != NULL);
    assert(entry->position_valid);
    assert(entry->position_source == AIRCRAFT_POSITION_RECEIVER_RELATIVE_CPR);
    assert(fabs(entry->latitude_deg - 52.2572021484) < 0.000001);
    assert(fabs(entry->longitude_deg - 3.9193725586) < 0.000001);

    aircraft_table_destroy(table);
}

static void test_aircraft_table_aircraft_relative_position(void)
{
    modes_decoded_t decoded = {
        .df = 17U,
        .type_code = 11U,
        .icao = 0x40621dU,
        .cpr_valid = true,
        .cpr_latitude = 93000U,
        .cpr_longitude = 51372U,
    };
    aircraft_table_t *table = aircraft_table_create();
    assert(table != NULL);
    assert(aircraft_table_set_receiver_reference(table, 52.25, 3.90, 180.0));

    aircraft_entry_t *entry = aircraft_table_update(table, &decoded, 1000U);
    assert(entry != NULL);
    assert(entry->position_source == AIRCRAFT_POSITION_RECEIVER_RELATIVE_CPR);

    entry = aircraft_table_update(table, &decoded, 2000U);
    assert(entry != NULL);
    assert(entry->position_valid);
    assert(entry->position_source == AIRCRAFT_POSITION_AIRCRAFT_RELATIVE_CPR);
    assert(entry->position_updated_ms == 2000U);
    assert(fabs(entry->latitude_deg - 52.2572021484) < 0.000001);
    assert(fabs(entry->longitude_deg - 3.9193725586) < 0.000001);

    aircraft_table_destroy(table);
}

static void test_aircraft_table_expiry(void)
{
    modes_decoded_t decoded = {
        .df = 17U,
        .type_code = 11U,
        .icao = 0x40621dU,
        .callsign_valid = true,
        .callsign = "TEST123",
        .category_valid = true,
        .category = "A1",
        .altitude_baro_valid = true,
        .altitude_baro_ft = 5000,
        .cpr_valid = true,
        .cpr_latitude = 93000U,
        .cpr_longitude = 51372U,
        .velocity_valid = true,
        .ground_speed_kt = 100.0f,
        .track_deg = 90.0f,
        .vertical_rate_valid = true,
        .vertical_rate_fpm = 64,
    };
    aircraft_table_t *table = aircraft_table_create();
    assert(table != NULL);
    assert(aircraft_table_set_receiver_reference(table, 52.25, 3.90, 180.0));
    assert(aircraft_table_update(table, &decoded, 1000U) != NULL);

    assert(aircraft_table_expire(table, 16001U) == 0U);
    aircraft_entry_t snapshot[1];
    assert(aircraft_table_snapshot(table, snapshot, 1U) == 1U);
    assert(snapshot[0].callsign_valid);
    assert(snapshot[0].category_valid);
    assert(!snapshot[0].altitude_baro_valid);
    assert(!snapshot[0].position_valid);
    assert(!snapshot[0].velocity_valid);
    assert(!snapshot[0].vertical_rate_valid);
    assert(!snapshot[0].cpr_even.valid);

    assert(aircraft_table_expire(table, 31001U) == 1U);
    assert(aircraft_table_count(table) == 0U);
    aircraft_table_destroy(table);
}

static void test_dump1090_json(void)
{
    aircraft_entry_t entries[2] = {
        {
            .icao = 0x406014U,
            .last_seen_ms = 9500U,
            .messages = 7U,
            .callsign_valid = true,
            .callsign = "EZY43YB",
            .category_valid = true,
            .category = "A3",
            .altitude_baro_valid = true,
            .altitude_baro_ft = 37975,
            .altitude_geom_valid = true,
            .altitude_geom_ft = 38100,
            .squawk_valid = true,
            .squawk = "7000",
            .position_valid = true,
            .latitude_deg = 53.786269,
            .longitude_deg = -1.199610,
            .velocity_valid = true,
            .ground_speed_kt = 399.7f,
            .track_deg = 328.8f,
            .vertical_rate_valid = true,
            .vertical_rate_fpm = -64,
            .vertical_rate_source = MODES_VERTICAL_RATE_BAROMETRIC,
        },
        {
            .icao = 0x405b64U,
            .last_seen_ms = 9000U,
            .messages = 2U,
            .vertical_rate_valid = true,
            .vertical_rate_fpm = 128,
            .vertical_rate_source = MODES_VERTICAL_RATE_GEOMETRIC,
        },
    };
    char json[1024];
    size_t length = compat_json_serialize_aircraft(
        entries,
        2U,
        10000U,
        9U,
        json,
        sizeof(json)
    );
    assert(length > 0U);
    assert(strstr(json, "\"now\":10.000") != NULL);
    assert(strstr(json, "\"messages\":9") != NULL);
    assert(strstr(json, "\"hex\":\"406014\"") != NULL);
    assert(strstr(json, "\"flight\":\"EZY43YB\"") != NULL);
    assert(strstr(json, "\"lat\":53.786269") != NULL);
    assert(strstr(json, "\"lon\":-1.199610") != NULL);
    assert(strstr(json, "\"alt_baro\":37975") != NULL);
    assert(strstr(json, "\"alt_geom\":38100") != NULL);
    assert(strstr(json, "\"squawk\":\"7000\"") != NULL);
    assert(strstr(json, "\"baro_rate\":-64") != NULL);
    assert(strstr(json, "\"geom_rate\":128") != NULL);
    assert(strstr(json, "\"seen\":0.5") != NULL);
    assert(strstr(json, "\"hex\":\"405b64\",\"messages\":2,\"geom_rate\":128,\"seen\":1.0") != NULL);

    char small[16] = "not-empty";
    assert(compat_json_serialize_aircraft(
        entries,
        2U,
        10000U,
        9U,
        small,
        sizeof(small)
    ) == 0U);
    assert(small[0] == '\0');
}

static void test_receiver_json(void)
{
    char json[256];
    size_t length = compat_json_serialize_receiver(
        51.50740,
        -0.12780,
        "ESP32-P4 ADS-B Receiver",
        json,
        sizeof(json)
    );
    assert(length > 0U);
    assert(strstr(json, "\"version\":\"ESP32-P4 ADS-B Receiver\"") != NULL);
    assert(strstr(json, "\"refresh\":1000") != NULL);
    assert(strstr(json, "\"lat\":51.507400") != NULL);
    assert(strstr(json, "\"lon\":-0.127800") != NULL);
}

static void test_stats_json(void)
{
    compat_receiver_stats_t stats = {
        .start_seconds = 100U,
        .end_seconds = 110U,
        .samples_processed = 20000000U,
        .modes = 75U,
        .accepted = 12U,
        .iq_bytes = 40000000U,
        .usb_transfers = 2442U,
        .short_transfers = 0U,
        .frame_queue_drops = 1U,
        .iq_queue_drops = 2U,
        .reconnects = 4U,
        .preambles = 80U,
        .df11 = 3U,
        .df17 = 8U,
        .df18 = 1U,
        .address_parity = 9U,
        .one_bit_corrected = 3U,
        .phase_corrected = 2U,
        .max_callback_us = 119U,
        .max_demod_us = 1228U,
        .max_iq_queue_depth = 1U,
        .aircraft_count = 4U,
    };
    char json[1024];
    size_t length = compat_json_serialize_stats(&stats, json, sizeof(json));
    assert(length > 0U);
    assert(strstr(json, "\"samples_processed\":20000000") != NULL);
    assert(strstr(json, "\"modes\":75") != NULL);
    assert(strstr(json, "\"accepted\":[12]") != NULL);
    assert(strstr(json, "\"receiver\":{") != NULL);
    assert(strstr(json, "\"iq_queue_drops\":2") != NULL);
    assert(strstr(json, "\"reconnects\":4") != NULL);
    assert(strstr(json, "\"address_parity\":9") != NULL);
    assert(strstr(json, "\"one_bit_corrected\":3") != NULL);
    assert(strstr(json, "\"phase_corrected\":2") != NULL);
    assert(strstr(json, "\"aircraft\":4") != NULL);

    char small[16] = "not-empty";
    assert(compat_json_serialize_stats(&stats, small, sizeof(small)) == 0U);
    assert(small[0] == '\0');
}

static void test_aircraft_table_decodes_fresh_cpr_pair(void)
{
    const uint8_t even_frame[] = {
        0x8d, 0x40, 0x62, 0x1d, 0x58, 0xc3, 0x82,
        0xd6, 0x90, 0xc8, 0xac, 0x28, 0x63, 0xa7,
    };
    const uint8_t odd_frame[] = {
        0x8d, 0x40, 0x62, 0x1d, 0x58, 0xc3, 0x86,
        0x43, 0x5c, 0xc4, 0x12, 0x69, 0x2a, 0xd6,
    };
    modes_decoded_t decoded;
    aircraft_table_t *table = aircraft_table_create();
    assert(table != NULL);

    assert(modes_decode(even_frame, sizeof(even_frame), &decoded));
    assert(!decoded.cpr_odd);
    aircraft_entry_t *entry = aircraft_table_update(table, &decoded, 1000U);
    assert(entry != NULL);
    assert(!entry->position_valid);

    assert(modes_decode(odd_frame, sizeof(odd_frame), &decoded));
    assert(decoded.cpr_odd);
    entry = aircraft_table_update(table, &decoded, 2000U);
    assert(entry != NULL);
    assert(entry->position_valid);
    assert(fabs(entry->latitude_deg - 52.2657801741) < 0.000001);
    assert(fabs(entry->longitude_deg - 3.9389125279) < 0.000001);
    assert(entry->position_updated_ms == 2000U);

    aircraft_table_destroy(table);
}

static void test_aircraft_table_rejects_stale_cpr_pair(void)
{
    modes_decoded_t decoded = {
        .df = 17U,
        .type_code = 11U,
        .icao = 0x40621dU,
        .cpr_valid = true,
        .cpr_latitude = 93000U,
        .cpr_longitude = 51372U,
    };
    aircraft_table_t *table = aircraft_table_create();
    assert(table != NULL);

    aircraft_entry_t *entry = aircraft_table_update(table, &decoded, 1000U);
    assert(entry != NULL);
    decoded.cpr_odd = true;
    decoded.cpr_latitude = 74158U;
    decoded.cpr_longitude = 50194U;
    entry = aircraft_table_update(table, &decoded, 12001U);
    assert(entry != NULL);
    assert(!entry->position_valid);

    aircraft_table_destroy(table);
}

int main(void)
{
    test_identification();
    test_airborne_position();
    test_surface_position();
    test_airborne_velocity();
    test_geometric_altitude();
    test_squawk();
    test_df11_and_invalid_lengths();
    test_address_parity_reply_fields();
    test_aircraft_table_merges_fields();
    test_global_airborne_cpr_reference_pair();
    test_receiver_relative_airborne_cpr();
    test_surface_cpr_reference_pair();
    test_aircraft_table_receiver_relative_position();
    test_aircraft_table_aircraft_relative_position();
    test_aircraft_table_expiry();
    test_dump1090_json();
    test_receiver_json();
    test_stats_json();
    test_aircraft_table_decodes_fresh_cpr_pair();
    test_aircraft_table_rejects_stale_cpr_pair();
    puts("Mode S decoder, CPR and aircraft table host tests passed");
    return 0;
}
