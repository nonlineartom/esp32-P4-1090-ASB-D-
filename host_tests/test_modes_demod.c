#include "modes_demod.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define IQ_SAMPLES 512U
#define PREAMBLE_SAMPLES 16U

typedef struct {
    modes_frame_t last;
    unsigned int count;
} capture_t;

static void capture_frame(const modes_frame_t *frame, void *context)
{
    capture_t *capture = context;
    capture->last = *frame;
    ++capture->count;
}

static void set_sample(uint8_t *iq, size_t sample, bool high)
{
    iq[sample * 2U] = high ? 255U : 127U;
    iq[(sample * 2U) + 1U] = 127U;
}

static void encode_frame(
    const uint8_t *message,
    unsigned int bits,
    uint8_t *iq,
    size_t start_sample
)
{
    memset(iq, 127, IQ_SAMPLES * 2U);
    const unsigned int pulses[] = {0U, 2U, 7U, 9U};
    for (size_t i = 0; i < sizeof(pulses) / sizeof(pulses[0]); ++i) {
        set_sample(iq, start_sample + pulses[i], true);
    }
    for (unsigned int bit = 0; bit < bits; ++bit) {
        bool one =
            (message[bit / 8U] & (uint8_t)(1U << (7U - (bit % 8U)))) != 0U;
        size_t sample = start_sample + PREAMBLE_SAMPLES + (bit * 2U);
        set_sample(iq, sample, one);
        set_sample(iq, sample + 1U, !one);
    }
}

static void test_crc_and_single_bit_repair(void)
{
    const uint8_t original[] = {
        0x8d, 0x40, 0x60, 0x14, 0x23, 0x15, 0xa6,
        0x74, 0xcd, 0x90, 0xa0, 0x20, 0x7e, 0x8a,
    };
    uint8_t damaged[sizeof(original)];
    memcpy(damaged, original, sizeof(damaged));
    damaged[5] ^= 0x04U;

    assert(modes_crc_syndrome(original, 112U) == 0U);
    uint32_t syndrome = modes_crc_syndrome(damaged, 112U);
    assert(syndrome != 0U);
    assert(modes_correct_single_bit(damaged, 112U, syndrome));
    assert(memcmp(damaged, original, sizeof(original)) == 0);
}

static void test_demod_address_parity(void)
{
    const uint8_t identification[] = {
        0x8d, 0x40, 0x60, 0x14, 0x23, 0x15, 0xa6,
        0x74, 0xcd, 0x90, 0xa0, 0x20, 0x7e, 0x8a,
    };
    uint8_t df4[] = {0x20, 0x00, 0x06, 0xb8, 0x00, 0x00, 0x00};
    uint32_t parity = modes_crc_syndrome(df4, 56U) ^ 0x406014U;
    df4[4] = (uint8_t)(parity >> 16U);
    df4[5] = (uint8_t)(parity >> 8U);
    df4[6] = (uint8_t)parity;
    assert(modes_crc_syndrome(df4, 56U) == 0x406014U);

    capture_t capture = {0};
    modes_demod_t *demod = modes_demod_create(
        IQ_SAMPLES * 2U,
        capture_frame,
        &capture
    );
    assert(demod != NULL);

    uint8_t iq[IQ_SAMPLES * 2U];
    encode_frame(identification, 112U, iq, 2U);
    assert(modes_demod_process(demod, iq, sizeof(iq)));
    assert(capture.count == 1U);
    assert(capture.last.icao == 0x406014U);
    assert(!capture.last.address_parity);

    capture.count = 0U;
    encode_frame(df4, 56U, iq, 2U);
    assert(modes_demod_process(demod, iq, sizeof(iq)));
    assert(capture.count >= 1U);
    assert(capture.last.df == 4U);
    assert(capture.last.icao == 0x406014U);
    assert(capture.last.address_parity);

    modes_demod_destroy(demod);
}

static void test_phase_correction_changes_samples(void)
{
    uint16_t samples[240] = {0};
    samples[0] = 1000U;
    samples[2] = 1000U;
    samples[7] = 1000U;
    samples[9] = 1000U;
    samples[3] = 400U;
    samples[10] = 400U;
    samples[16] = 500U;
    uint16_t before = samples[16];
    modes_apply_phase_correction(samples, 0U);
    assert(samples[16] != before);
}

int main(void)
{
    test_crc_and_single_bit_repair();
    test_demod_address_parity();
    test_phase_correction_changes_samples();
    puts("Mode S demodulator integrity tests passed");
    return 0;
}
