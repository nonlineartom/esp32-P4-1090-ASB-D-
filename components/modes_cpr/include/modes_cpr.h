#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double latitude_deg;
    double longitude_deg;
} modes_position_t;

bool modes_cpr_decode_airborne_global(
    uint32_t even_latitude,
    uint32_t even_longitude,
    uint32_t odd_latitude,
    uint32_t odd_longitude,
    bool use_odd,
    modes_position_t *position
);

bool modes_cpr_decode_airborne_local(
    uint32_t encoded_latitude,
    uint32_t encoded_longitude,
    bool odd,
    double reference_latitude_deg,
    double reference_longitude_deg,
    modes_position_t *position
);

bool modes_cpr_decode_surface_global(
    uint32_t even_latitude,
    uint32_t even_longitude,
    uint32_t odd_latitude,
    uint32_t odd_longitude,
    bool use_odd,
    double reference_latitude_deg,
    double reference_longitude_deg,
    modes_position_t *position
);

bool modes_cpr_decode_surface_local(
    uint32_t encoded_latitude,
    uint32_t encoded_longitude,
    bool odd,
    double reference_latitude_deg,
    double reference_longitude_deg,
    modes_position_t *position
);

double modes_cpr_distance_nm(
    double first_latitude_deg,
    double first_longitude_deg,
    double second_latitude_deg,
    double second_longitude_deg
);

#ifdef __cplusplus
}
#endif
