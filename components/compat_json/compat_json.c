#include "compat_json.h"

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>

typedef struct {
    char *output;
    size_t size;
    size_t length;
    bool failed;
} json_writer_t;

static void append_format(json_writer_t *writer, const char *format, ...)
{
    if (writer->failed || writer->length >= writer->size) {
        writer->failed = true;
        return;
    }

    va_list arguments;
    va_start(arguments, format);
    int written = vsnprintf(
        writer->output + writer->length,
        writer->size - writer->length,
        format,
        arguments
    );
    va_end(arguments);
    if (written < 0 || (size_t)written >= writer->size - writer->length) {
        writer->failed = true;
        return;
    }
    writer->length += (size_t)written;
}

static void append_json_string(json_writer_t *writer, const char *value)
{
    append_format(writer, "\"");
    for (const unsigned char *character = (const unsigned char *)value;
         !writer->failed && *character != '\0';
         ++character) {
        if (*character == '"' || *character == '\\') {
            append_format(writer, "\\%c", *character);
        } else if (*character >= 0x20U && *character <= 0x7eU) {
            append_format(writer, "%c", *character);
        } else {
            append_format(writer, "\\u%04x", *character);
        }
    }
    append_format(writer, "\"");
}

static void append_field_prefix(json_writer_t *writer, bool *first, const char *name)
{
    append_format(writer, "%s\"%s\":", *first ? "" : ",", name);
    *first = false;
}

size_t compat_json_serialize_aircraft(
    const aircraft_entry_t *entries,
    size_t entry_count,
    uint64_t now_ms,
    uint64_t total_messages,
    char *output,
    size_t output_size
)
{
    if ((entries == NULL && entry_count != 0U) || output == NULL || output_size == 0U) {
        return 0U;
    }

    json_writer_t writer = {
        .output = output,
        .size = output_size,
    };
    append_format(
        &writer,
        "{\"now\":%.3f,\"messages\":%llu,\"aircraft\":[",
        (double)now_ms / 1000.0,
        (unsigned long long)total_messages
    );

    bool first_aircraft = true;
    for (size_t i = 0; i < entry_count && !writer.failed; ++i) {
        const aircraft_entry_t *entry = &entries[i];
        if (entry->icao == 0U) {
            continue;
        }

        append_format(&writer, "%s{", first_aircraft ? "" : ",");
        first_aircraft = false;
        bool first = true;
        append_field_prefix(&writer, &first, "hex");
        append_format(&writer, "\"%06x\"", (unsigned)entry->icao);
        append_field_prefix(&writer, &first, "messages");
        append_format(&writer, "%u", (unsigned)entry->messages);

        if (entry->callsign_valid) {
            append_field_prefix(&writer, &first, "flight");
            append_json_string(&writer, entry->callsign);
        }
        if (entry->category_valid) {
            append_field_prefix(&writer, &first, "category");
            append_json_string(&writer, entry->category);
        }
        if (entry->position_valid &&
            isfinite(entry->latitude_deg) && isfinite(entry->longitude_deg)) {
            append_field_prefix(&writer, &first, "lat");
            append_format(&writer, "%.6f", entry->latitude_deg);
            append_field_prefix(&writer, &first, "lon");
            append_format(&writer, "%.6f", entry->longitude_deg);
        }
        if (entry->altitude_baro_valid) {
            append_field_prefix(&writer, &first, "alt_baro");
            append_format(&writer, "%ld", (long)entry->altitude_baro_ft);
        }
        if (entry->altitude_geom_valid) {
            append_field_prefix(&writer, &first, "alt_geom");
            append_format(&writer, "%ld", (long)entry->altitude_geom_ft);
        }
        if (entry->squawk_valid) {
            append_field_prefix(&writer, &first, "squawk");
            append_json_string(&writer, entry->squawk);
        }
        if (entry->velocity_valid &&
            isfinite(entry->ground_speed_kt) && isfinite(entry->track_deg)) {
            append_field_prefix(&writer, &first, "gs");
            append_format(&writer, "%.1f", (double)entry->ground_speed_kt);
            append_field_prefix(&writer, &first, "track");
            append_format(&writer, "%.1f", (double)entry->track_deg);
        }
        if (entry->vertical_rate_valid) {
            append_field_prefix(
                &writer,
                &first,
                entry->vertical_rate_source == MODES_VERTICAL_RATE_GEOMETRIC
                    ? "geom_rate"
                    : "baro_rate"
            );
            append_format(&writer, "%ld", (long)entry->vertical_rate_fpm);
        }

        append_field_prefix(&writer, &first, "seen");
        double seen_seconds =
            now_ms >= entry->last_seen_ms
                ? (double)(now_ms - entry->last_seen_ms) / 1000.0
                : 0.0;
        append_format(&writer, "%.1f}", seen_seconds);
    }
    append_format(&writer, "]}\n");

    if (writer.failed) {
        output[0] = '\0';
        return 0U;
    }
    return writer.length;
}

size_t compat_json_serialize_receiver(
    double latitude,
    double longitude,
    const char *version,
    char *output,
    size_t output_size
)
{
    if (!isfinite(latitude) || !isfinite(longitude) || version == NULL ||
        output == NULL || output_size == 0U) {
        return 0U;
    }

    json_writer_t writer = {
        .output = output,
        .size = output_size,
    };
    append_format(&writer, "{\"version\":");
    append_json_string(&writer, version);
    append_format(
        &writer,
        ",\"refresh\":1000,\"history\":0,\"lat\":%.6f,\"lon\":%.6f}\n",
        latitude,
        longitude
    );
    if (writer.failed) {
        output[0] = '\0';
        return 0U;
    }
    return writer.length;
}

size_t compat_json_serialize_stats(
    const compat_receiver_stats_t *stats,
    char *output,
    size_t output_size
)
{
    if (stats == NULL || output == NULL || output_size == 0U) {
        return 0U;
    }

    json_writer_t writer = {
        .output = output,
        .size = output_size,
    };
    append_format(
        &writer,
        "{\"latest\":%.3f,\"last1min\":{\"start\":%llu,\"end\":%llu,"
        "\"local\":{\"samples_processed\":%llu,\"modes\":%llu,"
        "\"accepted\":[%llu]}},\"total\":{\"start\":%llu,\"end\":%llu,"
        "\"local\":{\"samples_processed\":%llu,\"modes\":%llu,"
        "\"accepted\":[%llu]}},\"receiver\":{\"iq_bytes\":%llu,"
        "\"usb_transfers\":%llu,\"short_transfers\":%llu,"
        "\"frame_queue_drops\":%llu,\"iq_queue_drops\":%llu,"
        "\"reconnects\":%llu,"
        "\"preambles\":%llu,\"df11\":%llu,\"df17\":%llu,\"df18\":%llu,"
        "\"address_parity\":%llu,\"one_bit_corrected\":%llu,"
        "\"phase_corrected\":%llu,"
        "\"max_callback_us\":%u,\"max_demod_us\":%u,"
        "\"max_iq_queue_depth\":%u,\"aircraft\":%u}}\n",
        (double)stats->end_seconds,
        (unsigned long long)stats->start_seconds,
        (unsigned long long)stats->end_seconds,
        (unsigned long long)stats->samples_processed,
        (unsigned long long)stats->modes,
        (unsigned long long)stats->accepted,
        (unsigned long long)stats->start_seconds,
        (unsigned long long)stats->end_seconds,
        (unsigned long long)stats->samples_processed,
        (unsigned long long)stats->modes,
        (unsigned long long)stats->accepted,
        (unsigned long long)stats->iq_bytes,
        (unsigned long long)stats->usb_transfers,
        (unsigned long long)stats->short_transfers,
        (unsigned long long)stats->frame_queue_drops,
        (unsigned long long)stats->iq_queue_drops,
        (unsigned long long)stats->reconnects,
        (unsigned long long)stats->preambles,
        (unsigned long long)stats->df11,
        (unsigned long long)stats->df17,
        (unsigned long long)stats->df18,
        (unsigned long long)stats->address_parity,
        (unsigned long long)stats->one_bit_corrected,
        (unsigned long long)stats->phase_corrected,
        (unsigned)stats->max_callback_us,
        (unsigned)stats->max_demod_us,
        (unsigned)stats->max_iq_queue_depth,
        (unsigned)stats->aircraft_count
    );
    if (writer.failed) {
        output[0] = '\0';
        return 0U;
    }
    return writer.length;
}
