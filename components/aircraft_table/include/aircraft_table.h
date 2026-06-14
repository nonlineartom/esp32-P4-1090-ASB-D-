#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "modes_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AIRCRAFT_TABLE_CAPACITY 128U
#define AIRCRAFT_CPR_PAIR_MAX_AGE_MS 10000U
#define AIRCRAFT_DYNAMIC_FIELD_EXPIRY_MS 15000U
#define AIRCRAFT_IDENTITY_FIELD_EXPIRY_MS 300000U
#define AIRCRAFT_EXPIRY_MS 30000U

typedef struct {
    bool valid;
    bool surface;
    uint64_t updated_ms;
    uint32_t latitude;
    uint32_t longitude;
} aircraft_cpr_sample_t;

typedef enum {
    AIRCRAFT_POSITION_NONE = 0,
    AIRCRAFT_POSITION_GLOBAL_CPR,
    AIRCRAFT_POSITION_RECEIVER_RELATIVE_CPR,
    AIRCRAFT_POSITION_AIRCRAFT_RELATIVE_CPR,
} aircraft_position_source_t;

typedef struct {
    uint32_t icao;
    uint64_t last_seen_ms;
    uint32_t messages;

    bool callsign_valid;
    char callsign[9];
    uint64_t callsign_updated_ms;
    bool category_valid;
    char category[3];
    uint64_t category_updated_ms;

    bool altitude_baro_valid;
    int32_t altitude_baro_ft;
    uint64_t altitude_baro_updated_ms;

    bool altitude_geom_valid;
    int32_t altitude_geom_ft;
    uint64_t altitude_geom_updated_ms;

    bool squawk_valid;
    char squawk[5];
    uint64_t squawk_updated_ms;

    aircraft_cpr_sample_t cpr_even;
    aircraft_cpr_sample_t cpr_odd;

    bool position_valid;
    double latitude_deg;
    double longitude_deg;
    uint64_t position_updated_ms;
    aircraft_position_source_t position_source;

    bool velocity_valid;
    float ground_speed_kt;
    float track_deg;
    uint64_t velocity_updated_ms;

    bool vertical_rate_valid;
    int32_t vertical_rate_fpm;
    modes_vertical_rate_source_t vertical_rate_source;
    uint64_t vertical_rate_updated_ms;
} aircraft_entry_t;

typedef struct aircraft_table aircraft_table_t;

aircraft_table_t *aircraft_table_create(void);
void aircraft_table_destroy(aircraft_table_t *table);

bool aircraft_table_set_receiver_reference(
    aircraft_table_t *table,
    double latitude_deg,
    double longitude_deg,
    double max_range_nm
);

bool aircraft_table_set_position_limits(
    aircraft_table_t *table,
    double max_speed_kt,
    double movement_margin_nm
);

aircraft_entry_t *aircraft_table_update(
    aircraft_table_t *table,
    const modes_decoded_t *decoded,
    uint64_t now_ms
);

size_t aircraft_table_expire(aircraft_table_t *table, uint64_t now_ms);

size_t aircraft_table_count(const aircraft_table_t *table);

size_t aircraft_table_snapshot(
    const aircraft_table_t *table,
    aircraft_entry_t *entries,
    size_t capacity
);

#ifdef __cplusplus
}
#endif
