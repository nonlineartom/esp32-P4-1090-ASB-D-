#include "aircraft_table.h"
#include "modes_cpr.h"

#include <stdlib.h>
#include <string.h>

struct aircraft_table {
    aircraft_entry_t entries[AIRCRAFT_TABLE_CAPACITY];
    size_t count;
    bool receiver_reference_valid;
    double receiver_latitude_deg;
    double receiver_longitude_deg;
    double receiver_max_range_nm;
    double max_speed_kt;
    double movement_margin_nm;
};

static size_t initial_index(uint32_t icao)
{
    uint32_t value = icao;
    value = ((value >> 16U) ^ value) * 0x45d9f3bU;
    value = ((value >> 16U) ^ value) * 0x45d9f3bU;
    value = (value >> 16U) ^ value;
    return value & (AIRCRAFT_TABLE_CAPACITY - 1U);
}

static aircraft_entry_t *find_or_allocate(aircraft_table_t *table, uint32_t icao)
{
    size_t start = initial_index(icao);
    aircraft_entry_t *oldest = NULL;

    for (size_t offset = 0; offset < AIRCRAFT_TABLE_CAPACITY; ++offset) {
        aircraft_entry_t *entry =
            &table->entries[(start + offset) & (AIRCRAFT_TABLE_CAPACITY - 1U)];
        if (entry->icao == icao) {
            return entry;
        }
        if (entry->icao == 0U) {
            entry->icao = icao;
            ++table->count;
            return entry;
        }
        if (oldest == NULL || entry->last_seen_ms < oldest->last_seen_ms) {
            oldest = entry;
        }
    }

    memset(oldest, 0, sizeof(*oldest));
    oldest->icao = icao;
    return oldest;
}

aircraft_table_t *aircraft_table_create(void)
{
    aircraft_table_t *table = calloc(1, sizeof(aircraft_table_t));
    if (table != NULL) {
        table->max_speed_kt = 1200.0;
        table->movement_margin_nm = 1.0;
    }
    return table;
}

void aircraft_table_destroy(aircraft_table_t *table)
{
    free(table);
}

bool aircraft_table_set_receiver_reference(
    aircraft_table_t *table,
    double latitude_deg,
    double longitude_deg,
    double max_range_nm
)
{
    if (table == NULL ||
        latitude_deg < -90.0 || latitude_deg > 90.0 ||
        longitude_deg < -180.0 || longitude_deg > 180.0 ||
        max_range_nm <= 0.0 || max_range_nm > 180.0) {
        return false;
    }
    table->receiver_latitude_deg = latitude_deg;
    table->receiver_longitude_deg = longitude_deg;
    table->receiver_max_range_nm = max_range_nm;
    table->receiver_reference_valid = true;
    return true;
}

bool aircraft_table_set_position_limits(
    aircraft_table_t *table,
    double max_speed_kt,
    double movement_margin_nm
)
{
    if (table == NULL || max_speed_kt <= 0.0 || max_speed_kt > 3000.0 ||
        movement_margin_nm < 0.0 || movement_margin_nm > 20.0) {
        return false;
    }
    table->max_speed_kt = max_speed_kt;
    table->movement_margin_nm = movement_margin_nm;
    return true;
}

static bool position_is_plausible(
    const aircraft_table_t *table,
    const aircraft_entry_t *entry,
    const modes_position_t *position,
    uint64_t now_ms
)
{
    if (table->receiver_reference_valid &&
        modes_cpr_distance_nm(
            table->receiver_latitude_deg,
            table->receiver_longitude_deg,
            position->latitude_deg,
            position->longitude_deg
        ) > table->receiver_max_range_nm) {
        return false;
    }
    if (!entry->position_valid || now_ms < entry->position_updated_ms) {
        return true;
    }

    double elapsed_hours =
        (double)(now_ms - entry->position_updated_ms) / (1000.0 * 60.0 * 60.0);
    double maximum_distance_nm =
        table->movement_margin_nm + (table->max_speed_kt * elapsed_hours);
    return modes_cpr_distance_nm(
        entry->latitude_deg,
        entry->longitude_deg,
        position->latitude_deg,
        position->longitude_deg
    ) <= maximum_distance_nm;
}

static void accept_position(
    aircraft_entry_t *entry,
    const modes_position_t *position,
    uint64_t now_ms,
    aircraft_position_source_t source
)
{
    entry->position_valid = true;
    entry->latitude_deg = position->latitude_deg;
    entry->longitude_deg = position->longitude_deg;
    entry->position_updated_ms = now_ms;
    entry->position_source = source;
}

aircraft_entry_t *aircraft_table_update(
    aircraft_table_t *table,
    const modes_decoded_t *decoded,
    uint64_t now_ms
)
{
    if (table == NULL || decoded == NULL || decoded->icao == 0U) {
        return NULL;
    }

    aircraft_entry_t *entry = find_or_allocate(table, decoded->icao);
    entry->last_seen_ms = now_ms;
    ++entry->messages;

    if (decoded->callsign_valid) {
        memcpy(entry->callsign, decoded->callsign, sizeof(entry->callsign));
        entry->callsign_valid = true;
        entry->callsign_updated_ms = now_ms;
    }
    if (decoded->category_valid) {
        memcpy(entry->category, decoded->category, sizeof(entry->category));
        entry->category_valid = true;
        entry->category_updated_ms = now_ms;
    }
    if (decoded->altitude_baro_valid) {
        entry->altitude_baro_ft = decoded->altitude_baro_ft;
        entry->altitude_baro_valid = true;
        entry->altitude_baro_updated_ms = now_ms;
    }
    if (decoded->altitude_geom_valid) {
        entry->altitude_geom_ft = decoded->altitude_geom_ft;
        entry->altitude_geom_valid = true;
        entry->altitude_geom_updated_ms = now_ms;
    }
    if (decoded->squawk_valid) {
        memcpy(entry->squawk, decoded->squawk, sizeof(entry->squawk));
        entry->squawk_valid = true;
        entry->squawk_updated_ms = now_ms;
    }
    if (decoded->cpr_valid) {
        aircraft_cpr_sample_t *sample =
            decoded->cpr_odd ? &entry->cpr_odd : &entry->cpr_even;
        sample->valid = true;
        sample->surface = decoded->cpr_surface;
        sample->updated_ms = now_ms;
        sample->latitude = decoded->cpr_latitude;
        sample->longitude = decoded->cpr_longitude;

        bool global_position_updated = false;
        if (entry->cpr_even.valid && entry->cpr_odd.valid &&
            entry->cpr_even.surface == entry->cpr_odd.surface) {
            uint64_t pair_age_ms =
                entry->cpr_even.updated_ms > entry->cpr_odd.updated_ms
                    ? entry->cpr_even.updated_ms - entry->cpr_odd.updated_ms
                    : entry->cpr_odd.updated_ms - entry->cpr_even.updated_ms;
            if (pair_age_ms <= AIRCRAFT_CPR_PAIR_MAX_AGE_MS) {
                modes_position_t position;
                bool use_odd = entry->cpr_odd.updated_ms > entry->cpr_even.updated_ms;
                bool decoded_global = decoded->cpr_surface
                    ? table->receiver_reference_valid &&
                        modes_cpr_decode_surface_global(
                            entry->cpr_even.latitude,
                            entry->cpr_even.longitude,
                            entry->cpr_odd.latitude,
                            entry->cpr_odd.longitude,
                            use_odd,
                            table->receiver_latitude_deg,
                            table->receiver_longitude_deg,
                            &position)
                    : modes_cpr_decode_airborne_global(
                            entry->cpr_even.latitude,
                            entry->cpr_even.longitude,
                            entry->cpr_odd.latitude,
                            entry->cpr_odd.longitude,
                            use_odd,
                            &position);
                if (decoded_global &&
                    position_is_plausible(table, entry, &position, now_ms)) {
                    accept_position(
                        entry,
                        &position,
                        use_odd ? entry->cpr_odd.updated_ms : entry->cpr_even.updated_ms,
                        AIRCRAFT_POSITION_GLOBAL_CPR
                    );
                    global_position_updated = true;
                }
            }
        }
        bool aircraft_relative_updated = false;
        if (!global_position_updated && entry->position_valid) {
            modes_position_t position;
            bool decoded_local = decoded->cpr_surface
                ? modes_cpr_decode_surface_local(
                        decoded->cpr_latitude,
                        decoded->cpr_longitude,
                        decoded->cpr_odd,
                        entry->latitude_deg,
                        entry->longitude_deg,
                        &position)
                : modes_cpr_decode_airborne_local(
                        decoded->cpr_latitude,
                        decoded->cpr_longitude,
                        decoded->cpr_odd,
                        entry->latitude_deg,
                        entry->longitude_deg,
                        &position);
            if (decoded_local &&
                position_is_plausible(table, entry, &position, now_ms)) {
                accept_position(
                    entry,
                    &position,
                    now_ms,
                    AIRCRAFT_POSITION_AIRCRAFT_RELATIVE_CPR
                );
                aircraft_relative_updated = true;
            }
        }
        if (!global_position_updated && !aircraft_relative_updated &&
            !entry->position_valid && table->receiver_reference_valid) {
            modes_position_t position;
            bool decoded_local = decoded->cpr_surface
                ? modes_cpr_decode_surface_local(
                        decoded->cpr_latitude,
                        decoded->cpr_longitude,
                        decoded->cpr_odd,
                        table->receiver_latitude_deg,
                        table->receiver_longitude_deg,
                        &position)
                : modes_cpr_decode_airborne_local(
                        decoded->cpr_latitude,
                        decoded->cpr_longitude,
                        decoded->cpr_odd,
                        table->receiver_latitude_deg,
                        table->receiver_longitude_deg,
                        &position);
            if (decoded_local &&
                position_is_plausible(table, entry, &position, now_ms)) {
                accept_position(
                    entry,
                    &position,
                    now_ms,
                    AIRCRAFT_POSITION_RECEIVER_RELATIVE_CPR
                );
            }
        }
    }
    if (decoded->velocity_valid) {
        entry->ground_speed_kt = decoded->ground_speed_kt;
        entry->track_deg = decoded->track_deg;
        entry->velocity_valid = true;
        entry->velocity_updated_ms = now_ms;
    }
    if (decoded->vertical_rate_valid) {
        entry->vertical_rate_fpm = decoded->vertical_rate_fpm;
        entry->vertical_rate_source = decoded->vertical_rate_source;
        entry->vertical_rate_valid = true;
        entry->vertical_rate_updated_ms = now_ms;
    }

    return entry;
}

static bool field_expired(uint64_t now_ms, uint64_t updated_ms, uint64_t expiry_ms)
{
    return now_ms >= updated_ms && now_ms - updated_ms > expiry_ms;
}

size_t aircraft_table_expire(aircraft_table_t *table, uint64_t now_ms)
{
    if (table == NULL) {
        return 0U;
    }

    size_t removed = 0U;
    for (size_t i = 0; i < AIRCRAFT_TABLE_CAPACITY; ++i) {
        aircraft_entry_t *entry = &table->entries[i];
        if (entry->icao == 0U) {
            continue;
        }
        if (field_expired(now_ms, entry->last_seen_ms, AIRCRAFT_EXPIRY_MS)) {
            memset(entry, 0, sizeof(*entry));
            --table->count;
            ++removed;
            continue;
        }
        if (entry->callsign_valid && field_expired(
                now_ms, entry->callsign_updated_ms, AIRCRAFT_IDENTITY_FIELD_EXPIRY_MS)) {
            entry->callsign_valid = false;
        }
        if (entry->category_valid && field_expired(
                now_ms, entry->category_updated_ms, AIRCRAFT_IDENTITY_FIELD_EXPIRY_MS)) {
            entry->category_valid = false;
        }
        if (entry->altitude_baro_valid && field_expired(
                now_ms, entry->altitude_baro_updated_ms, AIRCRAFT_DYNAMIC_FIELD_EXPIRY_MS)) {
            entry->altitude_baro_valid = false;
        }
        if (entry->altitude_geom_valid && field_expired(
                now_ms, entry->altitude_geom_updated_ms, AIRCRAFT_DYNAMIC_FIELD_EXPIRY_MS)) {
            entry->altitude_geom_valid = false;
        }
        if (entry->squawk_valid && field_expired(
                now_ms, entry->squawk_updated_ms, AIRCRAFT_DYNAMIC_FIELD_EXPIRY_MS)) {
            entry->squawk_valid = false;
        }
        if (entry->position_valid && field_expired(
                now_ms, entry->position_updated_ms, AIRCRAFT_DYNAMIC_FIELD_EXPIRY_MS)) {
            entry->position_valid = false;
            entry->position_source = AIRCRAFT_POSITION_NONE;
        }
        if (entry->velocity_valid && field_expired(
                now_ms, entry->velocity_updated_ms, AIRCRAFT_DYNAMIC_FIELD_EXPIRY_MS)) {
            entry->velocity_valid = false;
        }
        if (entry->vertical_rate_valid && field_expired(
                now_ms, entry->vertical_rate_updated_ms, AIRCRAFT_DYNAMIC_FIELD_EXPIRY_MS)) {
            entry->vertical_rate_valid = false;
        }
        if (entry->cpr_even.valid && field_expired(
                now_ms, entry->cpr_even.updated_ms, AIRCRAFT_CPR_PAIR_MAX_AGE_MS)) {
            entry->cpr_even.valid = false;
        }
        if (entry->cpr_odd.valid && field_expired(
                now_ms, entry->cpr_odd.updated_ms, AIRCRAFT_CPR_PAIR_MAX_AGE_MS)) {
            entry->cpr_odd.valid = false;
        }
    }
    return removed;
}

size_t aircraft_table_count(const aircraft_table_t *table)
{
    return table == NULL ? 0U : table->count;
}

size_t aircraft_table_snapshot(
    const aircraft_table_t *table,
    aircraft_entry_t *entries,
    size_t capacity
)
{
    if (table == NULL || entries == NULL || capacity == 0U) {
        return 0U;
    }

    size_t copied = 0;
    for (size_t i = 0; i < AIRCRAFT_TABLE_CAPACITY && copied < capacity; ++i) {
        if (table->entries[i].icao != 0U) {
            entries[copied++] = table->entries[i];
        }
    }
    return copied;
}
