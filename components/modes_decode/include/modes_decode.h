#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MODES_VERTICAL_RATE_UNKNOWN = 0,
    MODES_VERTICAL_RATE_GEOMETRIC,
    MODES_VERTICAL_RATE_BAROMETRIC,
} modes_vertical_rate_source_t;

typedef struct {
    uint8_t df;
    uint8_t type_code;
    uint8_t subtype;
    uint32_t icao;

    bool callsign_valid;
    char callsign[9];

    bool category_valid;
    char category[3];

    bool altitude_baro_valid;
    int32_t altitude_baro_ft;

    bool altitude_geom_valid;
    int32_t altitude_geom_ft;

    bool squawk_valid;
    char squawk[5];

    bool cpr_valid;
    bool cpr_surface;
    bool cpr_odd;
    bool cpr_time_sync;
    uint32_t cpr_latitude;
    uint32_t cpr_longitude;

    bool velocity_valid;
    float ground_speed_kt;
    float track_deg;

    bool vertical_rate_valid;
    int32_t vertical_rate_fpm;
    modes_vertical_rate_source_t vertical_rate_source;
} modes_decoded_t;

bool modes_decode(const uint8_t *msg, size_t message_bytes, modes_decoded_t *decoded);
bool modes_decode_with_icao(
    const uint8_t *msg,
    size_t message_bytes,
    uint32_t recovered_icao,
    modes_decoded_t *decoded
);

#ifdef __cplusplus
}
#endif
