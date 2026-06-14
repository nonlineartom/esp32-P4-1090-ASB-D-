#pragma once

#include <stddef.h>
#include <stdint.h>

#include "aircraft_table.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t start_seconds;
    uint64_t end_seconds;
    uint64_t samples_processed;
    uint64_t modes;
    uint64_t accepted;
    uint64_t iq_bytes;
    uint64_t usb_transfers;
    uint64_t short_transfers;
    uint64_t frame_queue_drops;
    uint64_t iq_queue_drops;
    uint64_t reconnects;
    uint64_t preambles;
    uint64_t df11;
    uint64_t df17;
    uint64_t df18;
    uint64_t address_parity;
    uint64_t one_bit_corrected;
    uint64_t phase_corrected;
    uint32_t max_callback_us;
    uint32_t max_demod_us;
    uint32_t max_iq_queue_depth;
    size_t aircraft_count;
} compat_receiver_stats_t;

size_t compat_json_serialize_aircraft(
    const aircraft_entry_t *entries,
    size_t entry_count,
    uint64_t now_ms,
    uint64_t total_messages,
    char *output,
    size_t output_size
);

size_t compat_json_serialize_receiver(
    double latitude,
    double longitude,
    const char *version,
    char *output,
    size_t output_size
);

size_t compat_json_serialize_stats(
    const compat_receiver_stats_t *stats,
    char *output,
    size_t output_size
);

#ifdef __cplusplus
}
#endif
