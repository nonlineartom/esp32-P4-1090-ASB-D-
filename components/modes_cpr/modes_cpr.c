/*
 * Portable global airborne Compact Position Reporting decoder.
 *
 * The latitude-zone table and decoding equations follow ICAO 1090-WP-9-14
 * and the BSD-licensed antirez dump1090 implementation.
 */

#include "modes_cpr.h"

#include <math.h>
#include <stddef.h>

#define CPR_SCALE 131072.0
#define DEG_TO_RAD 0.01745329251994329577
#define EARTH_RADIUS_NM 3440.065

static int positive_mod(int value, int modulus)
{
    int result = value % modulus;
    return result < 0 ? result + modulus : result;
}

static int longitude_zones(double latitude)
{
    latitude = fabs(latitude);
    static const double thresholds[] = {
        10.47047130, 14.82817437, 18.18626357, 21.02939493, 23.54504487,
        25.82924707, 27.93898710, 29.91135686, 31.77209708, 33.53993436,
        35.22899598, 36.85025108, 38.41241892, 39.92256684, 41.38651832,
        42.80914012, 44.19454951, 45.54626723, 46.86733252, 48.16039128,
        49.42776439, 50.67150166, 51.89342469, 53.09516153, 54.27817472,
        55.44378444, 56.59318756, 57.72747354, 58.84763776, 59.95459277,
        61.04917774, 62.13216659, 63.20427479, 64.26616523, 65.31845310,
        66.36171008, 67.39646774, 68.42322022, 69.44242631, 70.45451075,
        71.45986473, 72.45884545, 73.45177442, 74.43893416, 75.42056257,
        76.39684391, 77.36789461, 78.33374083, 79.29428225, 80.24923213,
        81.19801349, 82.13956981, 83.07199445, 83.99173563, 84.89166191,
        85.75541621, 86.53536998, 87.00000000,
    };

    for (size_t i = 0; i < sizeof(thresholds) / sizeof(thresholds[0]); ++i) {
        if (latitude < thresholds[i]) {
            return 59 - (int)i;
        }
    }
    return 1;
}

bool modes_cpr_decode_airborne_global(
    uint32_t even_latitude,
    uint32_t even_longitude,
    uint32_t odd_latitude,
    uint32_t odd_longitude,
    bool use_odd,
    modes_position_t *position
)
{
    if (position == NULL ||
        even_latitude >= 131072U ||
        even_longitude >= 131072U ||
        odd_latitude >= 131072U ||
        odd_longitude >= 131072U) {
        return false;
    }

    const double even_dlat = 360.0 / 60.0;
    const double odd_dlat = 360.0 / 59.0;
    int latitude_index = (int)floor(
        (((59.0 * even_latitude) - (60.0 * odd_latitude)) / CPR_SCALE) + 0.5
    );
    double even_lat = even_dlat *
        (positive_mod(latitude_index, 60) + ((double)even_latitude / CPR_SCALE));
    double odd_lat = odd_dlat *
        (positive_mod(latitude_index, 59) + ((double)odd_latitude / CPR_SCALE));

    if (even_lat >= 270.0) {
        even_lat -= 360.0;
    }
    if (odd_lat >= 270.0) {
        odd_lat -= 360.0;
    }
    if (even_lat < -90.0 || even_lat > 90.0 ||
        odd_lat < -90.0 || odd_lat > 90.0 ||
        longitude_zones(even_lat) != longitude_zones(odd_lat)) {
        return false;
    }

    double latitude = use_odd ? odd_lat : even_lat;
    int zones = longitude_zones(latitude);
    int longitude_index = (int)floor(
        ((((double)even_longitude * (zones - 1)) -
          ((double)odd_longitude * zones)) / CPR_SCALE) + 0.5
    );
    int longitude_divisions = zones - (use_odd ? 1 : 0);
    if (longitude_divisions < 1) {
        longitude_divisions = 1;
    }
    uint32_t encoded_longitude = use_odd ? odd_longitude : even_longitude;
    double longitude =
        (360.0 / longitude_divisions) *
        (positive_mod(longitude_index, longitude_divisions) +
         ((double)encoded_longitude / CPR_SCALE));
    if (longitude > 180.0) {
        longitude -= 360.0;
    }

    if (!isfinite(latitude) || !isfinite(longitude) ||
        longitude < -180.0 || longitude > 180.0) {
        return false;
    }

    position->latitude_deg = latitude;
    position->longitude_deg = longitude;
    return true;
}

static double positive_fmod(double value, double modulus)
{
    double result = fmod(value, modulus);
    return result < 0.0 ? result + modulus : result;
}

static double longitude_distance(double first, double second)
{
    double difference = fabs(first - second);
    return difference > 180.0 ? 360.0 - difference : difference;
}

bool modes_cpr_decode_surface_global(
    uint32_t even_latitude,
    uint32_t even_longitude,
    uint32_t odd_latitude,
    uint32_t odd_longitude,
    bool use_odd,
    double reference_latitude_deg,
    double reference_longitude_deg,
    modes_position_t *position
)
{
    if (position == NULL ||
        even_latitude >= 131072U ||
        even_longitude >= 131072U ||
        odd_latitude >= 131072U ||
        odd_longitude >= 131072U ||
        reference_latitude_deg < -90.0 ||
        reference_latitude_deg > 90.0 ||
        reference_longitude_deg < -180.0 ||
        reference_longitude_deg > 180.0) {
        return false;
    }

    const double even_dlat = 90.0 / 60.0;
    const double odd_dlat = 90.0 / 59.0;
    int latitude_index = (int)floor(
        (((59.0 * even_latitude) - (60.0 * odd_latitude)) / CPR_SCALE) + 0.5
    );
    double north_even = even_dlat *
        (positive_mod(latitude_index, 60) + ((double)even_latitude / CPR_SCALE));
    double north_odd = odd_dlat *
        (positive_mod(latitude_index, 59) + ((double)odd_latitude / CPR_SCALE));
    double latitude = use_odd ? north_odd : north_even;
    double south_latitude = latitude - 90.0;
    if (fabs(south_latitude - reference_latitude_deg) <
        fabs(latitude - reference_latitude_deg)) {
        latitude = south_latitude;
    }

    if (longitude_zones(north_even) != longitude_zones(north_odd)) {
        return false;
    }
    int zones = longitude_zones(latitude);
    int longitude_index = (int)floor(
        ((((double)even_longitude * (zones - 1)) -
          ((double)odd_longitude * zones)) / CPR_SCALE) + 0.5
    );
    int longitude_divisions = zones - (use_odd ? 1 : 0);
    if (longitude_divisions < 1) {
        longitude_divisions = 1;
    }
    uint32_t encoded_longitude = use_odd ? odd_longitude : even_longitude;
    double first_quadrant =
        (90.0 / longitude_divisions) *
        (positive_mod(longitude_index, longitude_divisions) +
         ((double)encoded_longitude / CPR_SCALE));
    double longitude = first_quadrant;
    double best_distance = longitude_distance(longitude, reference_longitude_deg);
    for (int quadrant = 1; quadrant < 4; ++quadrant) {
        double candidate = first_quadrant + (90.0 * quadrant);
        if (candidate > 180.0) {
            candidate -= 360.0;
        }
        double distance = longitude_distance(candidate, reference_longitude_deg);
        if (distance < best_distance) {
            longitude = candidate;
            best_distance = distance;
        }
    }

    if (!isfinite(latitude) || !isfinite(longitude)) {
        return false;
    }
    position->latitude_deg = latitude;
    position->longitude_deg = longitude;
    return true;
}

bool modes_cpr_decode_surface_local(
    uint32_t encoded_latitude,
    uint32_t encoded_longitude,
    bool odd,
    double reference_latitude_deg,
    double reference_longitude_deg,
    modes_position_t *position
)
{
    if (position == NULL ||
        encoded_latitude >= 131072U ||
        encoded_longitude >= 131072U ||
        reference_latitude_deg < -90.0 ||
        reference_latitude_deg > 90.0 ||
        reference_longitude_deg < -180.0 ||
        reference_longitude_deg > 180.0) {
        return false;
    }

    double latitude_spacing = 90.0 / (odd ? 59.0 : 60.0);
    int latitude_index =
        (int)floor(reference_latitude_deg / latitude_spacing) +
        (int)floor(
            0.5 +
            (positive_fmod(reference_latitude_deg, latitude_spacing) / latitude_spacing) -
            ((double)encoded_latitude / CPR_SCALE)
        );
    double latitude = latitude_spacing *
        (latitude_index + ((double)encoded_latitude / CPR_SCALE));
    int longitude_divisions = longitude_zones(latitude) - (odd ? 1 : 0);
    if (longitude_divisions < 1) {
        longitude_divisions = 1;
    }
    double longitude_spacing = 90.0 / longitude_divisions;
    int longitude_index =
        (int)floor(reference_longitude_deg / longitude_spacing) +
        (int)floor(
            0.5 +
            (positive_fmod(reference_longitude_deg, longitude_spacing) / longitude_spacing) -
            ((double)encoded_longitude / CPR_SCALE)
        );
    double longitude = longitude_spacing *
        (longitude_index + ((double)encoded_longitude / CPR_SCALE));
    if (longitude > 180.0) {
        longitude -= 360.0;
    } else if (longitude < -180.0) {
        longitude += 360.0;
    }

    if (!isfinite(latitude) || !isfinite(longitude) ||
        latitude < -90.0 || latitude > 90.0) {
        return false;
    }
    position->latitude_deg = latitude;
    position->longitude_deg = longitude;
    return true;
}

bool modes_cpr_decode_airborne_local(
    uint32_t encoded_latitude,
    uint32_t encoded_longitude,
    bool odd,
    double reference_latitude_deg,
    double reference_longitude_deg,
    modes_position_t *position
)
{
    if (position == NULL ||
        encoded_latitude >= 131072U ||
        encoded_longitude >= 131072U ||
        reference_latitude_deg < -90.0 ||
        reference_latitude_deg > 90.0 ||
        reference_longitude_deg < -180.0 ||
        reference_longitude_deg > 180.0) {
        return false;
    }

    double latitude_spacing = 360.0 / (odd ? 59.0 : 60.0);
    int latitude_index =
        (int)floor(reference_latitude_deg / latitude_spacing) +
        (int)floor(
            0.5 +
            (positive_fmod(reference_latitude_deg, latitude_spacing) / latitude_spacing) -
            ((double)encoded_latitude / CPR_SCALE)
        );
    double latitude = latitude_spacing *
        (latitude_index + ((double)encoded_latitude / CPR_SCALE));
    if (latitude >= 270.0) {
        latitude -= 360.0;
    }
    if (latitude < -90.0 || latitude > 90.0) {
        return false;
    }

    int longitude_divisions = longitude_zones(latitude) - (odd ? 1 : 0);
    if (longitude_divisions < 1) {
        longitude_divisions = 1;
    }
    double longitude_spacing = 360.0 / longitude_divisions;
    int longitude_index =
        (int)floor(reference_longitude_deg / longitude_spacing) +
        (int)floor(
            0.5 +
            (positive_fmod(reference_longitude_deg, longitude_spacing) / longitude_spacing) -
            ((double)encoded_longitude / CPR_SCALE)
        );
    double longitude = longitude_spacing *
        (longitude_index + ((double)encoded_longitude / CPR_SCALE));
    if (longitude > 180.0) {
        longitude -= 360.0;
    } else if (longitude < -180.0) {
        longitude += 360.0;
    }

    if (!isfinite(latitude) || !isfinite(longitude)) {
        return false;
    }
    position->latitude_deg = latitude;
    position->longitude_deg = longitude;
    return true;
}

double modes_cpr_distance_nm(
    double first_latitude_deg,
    double first_longitude_deg,
    double second_latitude_deg,
    double second_longitude_deg
)
{
    double first_latitude = first_latitude_deg * DEG_TO_RAD;
    double second_latitude = second_latitude_deg * DEG_TO_RAD;
    double latitude_delta = (second_latitude_deg - first_latitude_deg) * DEG_TO_RAD;
    double longitude_delta = (second_longitude_deg - first_longitude_deg) * DEG_TO_RAD;
    double sin_latitude = sin(latitude_delta / 2.0);
    double sin_longitude = sin(longitude_delta / 2.0);
    double haversine =
        (sin_latitude * sin_latitude) +
        (cos(first_latitude) * cos(second_latitude) * sin_longitude * sin_longitude);
    if (haversine < 0.0) {
        haversine = 0.0;
    } else if (haversine > 1.0) {
        haversine = 1.0;
    }
    double central_angle = 2.0 * atan2(sqrt(haversine), sqrt(1.0 - haversine));
    return EARTH_RADIUS_NM * central_angle;
}
