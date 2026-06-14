/*
 * Portable Mode S extended-squitter field decoder for ESP32-P4 ADS-B Receiver.
 *
 * Field extraction follows ICAO 1090ES conventions and the BSD-licensed
 * antirez dump1090 decoder used as the bring-up reference.
 */

#include "modes_decode.h"

#include <math.h>
#include <string.h>

#define MODES_PI 3.14159265358979323846

static const char s_callsign_charset[] =
    "?ABCDEFGHIJKLMNOPQRSTUVWXYZ????? ???????????????0123456789??????";

static void decode_identification(const uint8_t *msg, modes_decoded_t *decoded)
{
    const uint8_t character_codes[8] = {
        msg[5] >> 2U,
        (uint8_t)(((msg[5] & 0x03U) << 4U) | (msg[6] >> 4U)),
        (uint8_t)(((msg[6] & 0x0fU) << 2U) | (msg[7] >> 6U)),
        msg[7] & 0x3fU,
        msg[8] >> 2U,
        (uint8_t)(((msg[8] & 0x03U) << 4U) | (msg[9] >> 4U)),
        (uint8_t)(((msg[9] & 0x0fU) << 2U) | (msg[10] >> 6U)),
        msg[10] & 0x3fU,
    };

    for (size_t i = 0; i < 8U; ++i) {
        char character = s_callsign_charset[character_codes[i]];
        decoded->callsign[i] = character == '?' ? ' ' : character;
    }
    decoded->callsign[8] = '\0';

    for (size_t length = 8U; length > 0U && decoded->callsign[length - 1U] == ' '; --length) {
        decoded->callsign[length - 1U] = '\0';
    }
    decoded->callsign_valid = decoded->callsign[0] != '\0';

    decoded->category[0] = (char)('A' + (4U - decoded->type_code));
    decoded->category[1] = (char)('0' + decoded->subtype);
    decoded->category[2] = '\0';
    decoded->category_valid = decoded->subtype != 0U;
}

static bool decode_ac12_altitude(const uint8_t *msg, int32_t *altitude_ft)
{
    bool q_bit = (msg[5] & 0x01U) != 0U;
    if (!q_bit) {
        return false;
    }
    uint32_t altitude_code = ((uint32_t)(msg[5] >> 1U) << 4U) |
                             ((uint32_t)(msg[6] & 0xf0U) >> 4U);
    *altitude_ft = (int32_t)(altitude_code * 25U) - 1000;
    return true;
}

static void decode_airborne_position(const uint8_t *msg, modes_decoded_t *decoded)
{
    int32_t altitude_ft;
    if (decode_ac12_altitude(msg, &altitude_ft)) {
        if (decoded->type_code >= 20U) {
            decoded->altitude_geom_ft = altitude_ft;
            decoded->altitude_geom_valid = true;
        } else {
            decoded->altitude_baro_ft = altitude_ft;
            decoded->altitude_baro_valid = true;
        }
    }

    decoded->cpr_odd = (msg[6] & 0x04U) != 0U;
    decoded->cpr_time_sync = (msg[6] & 0x08U) != 0U;
    decoded->cpr_latitude =
        ((uint32_t)(msg[6] & 0x03U) << 15U) |
        ((uint32_t)msg[7] << 7U) |
        ((uint32_t)msg[8] >> 1U);
    decoded->cpr_longitude =
        ((uint32_t)(msg[8] & 0x01U) << 16U) |
        ((uint32_t)msg[9] << 8U) |
        (uint32_t)msg[10];
    decoded->cpr_valid = true;
}

static bool decode_surface_movement(uint8_t movement, float *speed_kt)
{
    if (movement == 0U || movement >= 125U) {
        return false;
    }
    if (movement == 1U) {
        *speed_kt = 0.0f;
    } else if (movement <= 8U) {
        *speed_kt = (float)(movement - 1U) * 0.125f;
    } else if (movement <= 12U) {
        *speed_kt = 1.0f + (float)(movement - 9U) * 0.25f;
    } else if (movement <= 38U) {
        *speed_kt = 2.0f + (float)(movement - 13U) * 0.5f;
    } else if (movement <= 93U) {
        *speed_kt = 15.0f + (float)(movement - 39U);
    } else if (movement <= 108U) {
        *speed_kt = 70.0f + (float)(movement - 94U) * 2.0f;
    } else if (movement <= 123U) {
        *speed_kt = 100.0f + (float)(movement - 109U) * 5.0f;
    } else {
        *speed_kt = 175.0f;
    }
    return true;
}

static void decode_surface_position(const uint8_t *msg, modes_decoded_t *decoded)
{
    uint8_t movement = (uint8_t)(((msg[4] & 0x07U) << 4U) | (msg[5] >> 4U));
    bool track_valid = (msg[5] & 0x08U) != 0U;
    if (track_valid && decode_surface_movement(movement, &decoded->ground_speed_kt)) {
        uint8_t track = (uint8_t)(((msg[5] & 0x07U) << 4U) | (msg[6] >> 4U));
        decoded->track_deg = (float)track * (360.0f / 128.0f);
        decoded->velocity_valid = true;
    }

    decoded->cpr_surface = true;
    decoded->cpr_odd = (msg[6] & 0x04U) != 0U;
    decoded->cpr_time_sync = (msg[6] & 0x08U) != 0U;
    decoded->cpr_latitude =
        ((uint32_t)(msg[6] & 0x03U) << 15U) |
        ((uint32_t)msg[7] << 7U) |
        ((uint32_t)msg[8] >> 1U);
    decoded->cpr_longitude =
        ((uint32_t)(msg[8] & 0x01U) << 16U) |
        ((uint32_t)msg[9] << 8U) |
        (uint32_t)msg[10];
    decoded->cpr_valid = true;
}

static void decode_airborne_velocity(const uint8_t *msg, modes_decoded_t *decoded)
{
    if (decoded->subtype != 1U && decoded->subtype != 2U) {
        return;
    }

    uint32_t east_west_raw = ((uint32_t)(msg[5] & 0x03U) << 8U) | msg[6];
    uint32_t north_south_raw =
        ((uint32_t)(msg[7] & 0x7fU) << 3U) |
        ((uint32_t)(msg[8] & 0xe0U) >> 5U);
    if (east_west_raw == 0U || north_south_raw == 0U) {
        return;
    }

    float scale = decoded->subtype == 2U ? 4.0f : 1.0f;
    float east_velocity = (float)(east_west_raw - 1U) * scale;
    float north_velocity = (float)(north_south_raw - 1U) * scale;
    if ((msg[5] & 0x04U) != 0U) {
        east_velocity = -east_velocity;
    }
    if ((msg[7] & 0x80U) != 0U) {
        north_velocity = -north_velocity;
    }

    decoded->ground_speed_kt = hypotf(east_velocity, north_velocity);
    decoded->track_deg =
        atan2f(east_velocity, north_velocity) * (float)(180.0 / MODES_PI);
    if (decoded->track_deg < 0.0f) {
        decoded->track_deg += 360.0f;
    }
    decoded->velocity_valid = true;

    uint32_t vertical_rate_raw =
        ((uint32_t)(msg[8] & 0x07U) << 6U) |
        ((uint32_t)(msg[9] & 0xfcU) >> 2U);
    if (vertical_rate_raw != 0U) {
        int32_t vertical_rate = (int32_t)(vertical_rate_raw - 1U) * 64;
        if ((msg[8] & 0x08U) != 0U) {
            vertical_rate = -vertical_rate;
        }
        decoded->vertical_rate_fpm = vertical_rate;
        decoded->vertical_rate_source =
            (msg[8] & 0x10U) != 0U
                ? MODES_VERTICAL_RATE_BAROMETRIC
                : MODES_VERTICAL_RATE_GEOMETRIC;
        decoded->vertical_rate_valid = true;
    }
}

static uint16_t decode_identity_code(uint16_t identity)
{
    uint16_t mode_a = 0U;
    if ((identity & 0x1000U) != 0U) mode_a |= 0x0010U;
    if ((identity & 0x0800U) != 0U) mode_a |= 0x1000U;
    if ((identity & 0x0400U) != 0U) mode_a |= 0x0020U;
    if ((identity & 0x0200U) != 0U) mode_a |= 0x2000U;
    if ((identity & 0x0100U) != 0U) mode_a |= 0x0040U;
    if ((identity & 0x0080U) != 0U) mode_a |= 0x4000U;
    if ((identity & 0x0020U) != 0U) mode_a |= 0x0100U;
    if ((identity & 0x0010U) != 0U) mode_a |= 0x0001U;
    if ((identity & 0x0008U) != 0U) mode_a |= 0x0200U;
    if ((identity & 0x0004U) != 0U) mode_a |= 0x0002U;
    if ((identity & 0x0002U) != 0U) mode_a |= 0x0400U;
    if ((identity & 0x0001U) != 0U) mode_a |= 0x0004U;
    return mode_a;
}

static void format_identity(uint16_t identity, modes_decoded_t *decoded)
{
    uint16_t mode_a = decode_identity_code(identity);
    decoded->squawk[0] = (char)('0' + ((mode_a >> 12U) & 0x07U));
    decoded->squawk[1] = (char)('0' + ((mode_a >> 8U) & 0x07U));
    decoded->squawk[2] = (char)('0' + ((mode_a >> 4U) & 0x07U));
    decoded->squawk[3] = (char)('0' + (mode_a & 0x07U));
    decoded->squawk[4] = '\0';
    decoded->squawk_valid = true;
}

static void decode_aircraft_status(const uint8_t *msg, modes_decoded_t *decoded)
{
    if (decoded->subtype != 1U) {
        return;
    }
    uint16_t identity =
        ((uint16_t)(msg[5] & 0x1fU) << 8U) |
        (uint16_t)msg[6];
    format_identity(identity, decoded);
}

static void decode_surveillance_altitude(const uint8_t *msg, modes_decoded_t *decoded)
{
    if ((msg[3] & 0x40U) != 0U || (msg[3] & 0x10U) == 0U) {
        return;
    }
    uint32_t altitude_code =
        ((uint32_t)(msg[2] & 0x1fU) << 6U) |
        ((uint32_t)(msg[3] & 0x80U) >> 2U) |
        ((uint32_t)(msg[3] & 0x20U) >> 1U) |
        (uint32_t)(msg[3] & 0x0fU);
    decoded->altitude_baro_ft = (int32_t)(altitude_code * 25U) - 1000;
    decoded->altitude_baro_valid = true;
}

static void decode_surveillance_identity(const uint8_t *msg, modes_decoded_t *decoded)
{
    uint16_t identity =
        ((uint16_t)(msg[2] & 0x1fU) << 8U) |
        (uint16_t)msg[3];
    format_identity(identity, decoded);
}

bool modes_decode_with_icao(
    const uint8_t *msg,
    size_t message_bytes,
    uint32_t recovered_icao,
    modes_decoded_t *decoded
)
{
    if (msg == NULL || decoded == NULL || (message_bytes != 7U && message_bytes != 14U)) {
        return false;
    }

    memset(decoded, 0, sizeof(*decoded));
    decoded->df = msg[0] >> 3U;
    decoded->icao = recovered_icao != 0U
        ? recovered_icao
        : ((uint32_t)msg[1] << 16U) | ((uint32_t)msg[2] << 8U) | msg[3];

    if (decoded->df == 11U) {
        return message_bytes == 7U;
    }
    if ((decoded->df == 4U || decoded->df == 20U) &&
        recovered_icao != 0U &&
        message_bytes == (decoded->df == 4U ? 7U : 14U)) {
        decode_surveillance_altitude(msg, decoded);
        return true;
    }
    if ((decoded->df == 5U || decoded->df == 21U) &&
        recovered_icao != 0U &&
        message_bytes == (decoded->df == 5U ? 7U : 14U)) {
        decode_surveillance_identity(msg, decoded);
        return true;
    }
    if ((decoded->df != 17U && decoded->df != 18U) || message_bytes != 14U) {
        return false;
    }

    decoded->type_code = msg[4] >> 3U;
    decoded->subtype = msg[4] & 0x07U;

    if (decoded->type_code >= 1U && decoded->type_code <= 4U) {
        decode_identification(msg, decoded);
    } else if (decoded->type_code >= 5U && decoded->type_code <= 8U) {
        decode_surface_position(msg, decoded);
    } else if ((decoded->type_code >= 9U && decoded->type_code <= 18U) ||
               (decoded->type_code >= 20U && decoded->type_code <= 22U)) {
        decode_airborne_position(msg, decoded);
    } else if (decoded->type_code == 19U) {
        decode_airborne_velocity(msg, decoded);
    } else if (decoded->type_code == 28U) {
        decode_aircraft_status(msg, decoded);
    }

    return true;
}

bool modes_decode(const uint8_t *msg, size_t message_bytes, modes_decoded_t *decoded)
{
    return modes_decode_with_icao(msg, message_bytes, 0U, decoded);
}
