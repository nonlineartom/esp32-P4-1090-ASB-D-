#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct modes_demod modes_demod_t;

typedef struct {
    uint8_t msg[14];
    uint8_t bits;
    uint8_t df;
    uint8_t type_code;
    uint32_t icao;
    uint16_t signal;
    bool address_parity;
    bool one_bit_corrected;
    bool phase_corrected;
} modes_frame_t;

typedef struct {
    uint64_t iq_bytes;
    uint64_t blocks;
    uint64_t preambles;
    uint64_t candidates;
    uint64_t good_crc;
    uint64_t df11;
    uint64_t df17;
    uint64_t df18;
    uint64_t address_parity;
    uint64_t one_bit_corrected;
    uint64_t phase_corrected;
    uint16_t peak_magnitude;
} modes_demod_stats_t;

typedef void (*modes_frame_callback_t)(const modes_frame_t *frame, void *context);

modes_demod_t *modes_demod_create(
    size_t max_iq_bytes,
    modes_frame_callback_t frame_callback,
    void *callback_context
);

void modes_demod_destroy(modes_demod_t *demod);

bool modes_demod_process(modes_demod_t *demod, const uint8_t *iq, size_t length);

void modes_demod_get_stats(const modes_demod_t *demod, modes_demod_stats_t *stats);

uint32_t modes_crc_syndrome(const uint8_t *msg, unsigned int bits);
bool modes_correct_single_bit(uint8_t *msg, unsigned int bits, uint32_t syndrome);
void modes_apply_phase_correction(uint16_t *samples, uint16_t previous_sample);

#ifdef __cplusplus
}
#endif
