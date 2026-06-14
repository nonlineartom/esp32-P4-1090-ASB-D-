/*
 * Streaming 2 Msps Mode S demodulator for ESP32-P4 ADS-B Receiver.
 *
 * The preamble detector, magnitude scaling, bit slicer and CRC table are
 * adapted from antirez dump1090, commit
 * efe64db3c6ba1520291331628a33c1e208e851a6 (BSD-3-Clause).
 */

#include "modes_demod.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define MODES_PREAMBLE_SAMPLES 16U
#define MODES_LONG_BITS 112U
#define MODES_SHORT_BITS 56U
#define MODES_FULL_SAMPLES (MODES_PREAMBLE_SAMPLES + (MODES_LONG_BITS * 2U))
#define MODES_OVERLAP_IQ_BYTES (MODES_FULL_SAMPLES * 2U)
#define MODES_MAG_LUT_WIDTH 129U
#define MODES_MAG_LUT_ENTRIES (MODES_MAG_LUT_WIDTH * MODES_MAG_LUT_WIDTH)
#define MODES_ICAO_CACHE_LEN 128U
#define MODES_ICAO_CACHE_TTL_US 60000000LL

typedef struct {
    uint32_t address;
    int64_t seen_us;
} modes_icao_cache_entry_t;

struct modes_demod {
    uint16_t *magnitude;
    uint16_t *mag_lut;
    uint8_t overlap[MODES_OVERLAP_IQ_BYTES];
    size_t magnitude_capacity;
    size_t overlap_length;
    modes_frame_callback_t frame_callback;
    void *callback_context;
    modes_demod_stats_t stats;
    modes_icao_cache_entry_t icao_cache[MODES_ICAO_CACHE_LEN];
    portMUX_TYPE stats_lock;
};

static const uint32_t s_checksum_table[MODES_LONG_BITS] = {
    0x3935ea, 0x1c9af5, 0xf1b77e, 0x78dbbf, 0xc397db, 0x9e31e9, 0xb0e2f0, 0x587178,
    0x2c38bc, 0x161c5e, 0x0b0e2f, 0xfa7d13, 0x82c48d, 0xbe9842, 0x5f4c21, 0xd05c14,
    0x682e0a, 0x341705, 0xe5f186, 0x72f8c3, 0xc68665, 0x9cb936, 0x4e5c9b, 0xd8d449,
    0x939020, 0x49c810, 0x24e408, 0x127204, 0x093902, 0x049c81, 0xfdb444, 0x7eda22,
    0x3f6d11, 0xe04c8c, 0x702646, 0x381323, 0xe3f395, 0x8e03ce, 0x4701e7, 0xdc7af7,
    0x91c77f, 0xb719bb, 0xa476d9, 0xadc168, 0x56e0b4, 0x2b705a, 0x15b82d, 0xf52612,
    0x7a9309, 0xc2b380, 0x6159c0, 0x30ace0, 0x185670, 0x0c2b38, 0x06159c, 0x030ace,
    0x018567, 0xff38b7, 0x80665f, 0xbfc92b, 0xa01e91, 0xaff54c, 0x57faa6, 0x2bfd53,
    0xea04ad, 0x8af852, 0x457c29, 0xdd4410, 0x6ea208, 0x375104, 0x1ba882, 0x0dd441,
    0xf91024, 0x7c8812, 0x3e4409, 0xe0d800, 0x706c00, 0x383600, 0x1c1b00, 0x0e0d80,
    0x0706c0, 0x038360, 0x01c1b0, 0x00e0d8, 0x00706c, 0x003836, 0x001c1b, 0xfff409,
    0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000,
    0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000,
    0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000,
};

static uint16_t magnitude_for_iq(const modes_demod_t *demod, uint8_t i, uint8_t q)
{
    unsigned int abs_i = i >= 127U ? i - 127U : 127U - i;
    unsigned int abs_q = q >= 127U ? q - 127U : 127U - q;
    return demod->mag_lut[(abs_i * MODES_MAG_LUT_WIDTH) + abs_q];
}

uint32_t modes_crc_syndrome(const uint8_t *msg, unsigned int bits)
{
    uint32_t crc = 0;
    unsigned int offset = bits == MODES_LONG_BITS ? 0U : MODES_LONG_BITS - MODES_SHORT_BITS;

    for (unsigned int bit_index = 0; bit_index < bits - 24U; ++bit_index) {
        unsigned int byte_index = bit_index / 8U;
        uint8_t mask = (uint8_t)(1U << (7U - (bit_index % 8U)));
        if ((msg[byte_index] & mask) != 0U) {
            crc ^= s_checksum_table[bit_index + offset];
        }
    }

    unsigned int final_byte = bits / 8U;
    uint32_t received =
        ((uint32_t)msg[final_byte - 3U] << 16U) |
        ((uint32_t)msg[final_byte - 2U] << 8U) |
        (uint32_t)msg[final_byte - 1U];
    return (crc ^ received) & 0x00ffffffU;
}

static size_t icao_cache_index(uint32_t address)
{
    address = ((address >> 16U) ^ address) * 0x45d9f3bU;
    address = ((address >> 16U) ^ address) * 0x45d9f3bU;
    address = (address >> 16U) ^ address;
    return address & (MODES_ICAO_CACHE_LEN - 1U);
}

static void remember_icao(modes_demod_t *demod, uint32_t address, int64_t now_us)
{
    modes_icao_cache_entry_t *entry = &demod->icao_cache[icao_cache_index(address)];
    entry->address = address;
    entry->seen_us = now_us;
}

static bool icao_recently_seen(
    const modes_demod_t *demod,
    uint32_t address,
    int64_t now_us
)
{
    const modes_icao_cache_entry_t *entry =
        &demod->icao_cache[icao_cache_index(address)];
    return address != 0U &&
        entry->address == address &&
        now_us >= entry->seen_us &&
        now_us - entry->seen_us <= MODES_ICAO_CACHE_TTL_US;
}

bool modes_correct_single_bit(uint8_t *msg, unsigned int bits, uint32_t syndrome)
{
    unsigned int offset = bits == MODES_LONG_BITS ? 0U : MODES_LONG_BITS - MODES_SHORT_BITS;
    for (unsigned int bit_index = 5U; bit_index < bits; ++bit_index) {
        uint32_t bit_syndrome;
        if (bit_index < bits - 24U) {
            bit_syndrome = s_checksum_table[bit_index + offset];
        } else {
            bit_syndrome = 1U << (bits - 1U - bit_index);
        }
        if (bit_syndrome == syndrome) {
            msg[bit_index / 8U] ^= (uint8_t)(1U << (7U - (bit_index % 8U)));
            return modes_crc_syndrome(msg, bits) == 0U;
        }
    }
    return false;
}

static uint16_t scale_sample(uint16_t value, uint16_t scale)
{
    uint32_t result = (uint32_t)value * scale / 16384U;
    return result > UINT16_MAX ? UINT16_MAX : (uint16_t)result;
}

void modes_apply_phase_correction(uint16_t *m, uint16_t previous_sample)
{
    uint32_t on_time = m[0] + m[2] + m[7] + m[9];
    uint32_t early = ((uint32_t)previous_sample + m[6]) * 2U;
    uint32_t late = ((uint32_t)m[3] + m[10]) * 2U;
    uint32_t offset = early > late ? early : late;
    uint32_t denominator = offset + on_time;
    if (denominator == 0U) {
        return;
    }
    uint16_t adjustment = (uint16_t)(16384U * offset / denominator);
    uint16_t scale_up = (uint16_t)(16384U + adjustment);
    uint16_t scale_down = (uint16_t)(16384U - adjustment);
    unsigned int first_data = MODES_PREAMBLE_SAMPLES;
    unsigned int final_sample = first_data + (MODES_LONG_BITS * 2U) - 1U;

    if (early > late) {
        m[final_sample] = scale_sample(m[final_sample], scale_up);
        for (int sample = (int)final_sample - 1; sample > (int)first_data; sample -= 2) {
            m[sample - 1] = scale_sample(
                m[sample - 1],
                m[sample] > m[sample + 1] ? scale_down : scale_up
            );
        }
    } else {
        m[first_data] = scale_sample(m[first_data], scale_up);
        for (unsigned int sample = first_data;
             sample < final_sample - 1U;
             sample += 2U) {
            m[sample + 2U] = scale_sample(
                m[sample + 2U],
                m[sample] > m[sample + 1U] ? scale_up : scale_down
            );
        }
    }
}

static void update_overlap(modes_demod_t *demod, const uint8_t *iq, size_t length)
{
    if (length >= MODES_OVERLAP_IQ_BYTES) {
        memcpy(
            demod->overlap,
            iq + length - MODES_OVERLAP_IQ_BYTES,
            MODES_OVERLAP_IQ_BYTES
        );
        demod->overlap_length = MODES_OVERLAP_IQ_BYTES;
        return;
    }

    size_t retained = demod->overlap_length;
    if (retained + length > MODES_OVERLAP_IQ_BYTES) {
        size_t discard = retained + length - MODES_OVERLAP_IQ_BYTES;
        memmove(demod->overlap, demod->overlap + discard, retained - discard);
        retained -= discard;
    }
    memcpy(demod->overlap + retained, iq, length);
    demod->overlap_length = retained + length;
}

static void add_stats(
    modes_demod_t *demod,
    uint64_t iq_bytes,
    uint64_t preambles,
    uint64_t candidates,
    uint64_t good_crc,
    uint64_t df11,
    uint64_t df17,
    uint64_t df18,
    uint16_t peak_magnitude
)
{
    portENTER_CRITICAL(&demod->stats_lock);
    demod->stats.iq_bytes += iq_bytes;
    ++demod->stats.blocks;
    demod->stats.preambles += preambles;
    demod->stats.candidates += candidates;
    demod->stats.good_crc += good_crc;
    demod->stats.df11 += df11;
    demod->stats.df17 += df17;
    demod->stats.df18 += df18;
    if (peak_magnitude > demod->stats.peak_magnitude) {
        demod->stats.peak_magnitude = peak_magnitude;
    }
    portEXIT_CRITICAL(&demod->stats_lock);
}

modes_demod_t *modes_demod_create(
    size_t max_iq_bytes,
    modes_frame_callback_t frame_callback,
    void *callback_context
)
{
    if (max_iq_bytes == 0U || (max_iq_bytes & 1U) != 0U) {
        return NULL;
    }

    modes_demod_t *demod = heap_caps_calloc(
        1,
        sizeof(*demod),
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
    );
    if (demod == NULL) {
        return NULL;
    }

    demod->magnitude_capacity = (max_iq_bytes + MODES_OVERLAP_IQ_BYTES) / 2U;
    demod->magnitude = heap_caps_malloc(
        demod->magnitude_capacity * sizeof(*demod->magnitude),
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
    );
    demod->mag_lut = heap_caps_malloc(
        MODES_MAG_LUT_ENTRIES * sizeof(*demod->mag_lut),
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
    );
    if (demod->magnitude == NULL || demod->mag_lut == NULL) {
        modes_demod_destroy(demod);
        return NULL;
    }

    for (unsigned int i = 0; i < MODES_MAG_LUT_WIDTH; ++i) {
        for (unsigned int q = 0; q < MODES_MAG_LUT_WIDTH; ++q) {
            demod->mag_lut[(i * MODES_MAG_LUT_WIDTH) + q] =
                (uint16_t)lroundf(sqrtf((float)((i * i) + (q * q))) * 360.0f);
        }
    }

    demod->frame_callback = frame_callback;
    demod->callback_context = callback_context;
    demod->stats_lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    return demod;
}

void modes_demod_destroy(modes_demod_t *demod)
{
    if (demod == NULL) {
        return;
    }
    heap_caps_free(demod->mag_lut);
    heap_caps_free(demod->magnitude);
    heap_caps_free(demod);
}

bool modes_demod_process(modes_demod_t *demod, const uint8_t *iq, size_t length)
{
    if (demod == NULL || iq == NULL || length == 0U || (length & 1U) != 0U) {
        return false;
    }

    size_t previous_overlap = demod->overlap_length;
    size_t sample_count = (previous_overlap + length) / 2U;
    if (sample_count > demod->magnitude_capacity) {
        return false;
    }

    uint16_t peak_magnitude = 0;
    size_t magnitude_index = 0;
    for (size_t byte_index = 0; byte_index < previous_overlap; byte_index += 2U) {
        uint16_t magnitude = magnitude_for_iq(
            demod,
            demod->overlap[byte_index],
            demod->overlap[byte_index + 1U]
        );
        demod->magnitude[magnitude_index++] = magnitude;
        if (magnitude > peak_magnitude) {
            peak_magnitude = magnitude;
        }
    }
    for (size_t byte_index = 0; byte_index < length; byte_index += 2U) {
        uint16_t magnitude = magnitude_for_iq(demod, iq[byte_index], iq[byte_index + 1U]);
        demod->magnitude[magnitude_index++] = magnitude;
        if (magnitude > peak_magnitude) {
            peak_magnitude = magnitude;
        }
    }

    uint64_t preambles = 0;
    uint64_t candidates = 0;
    uint64_t good_crc = 0;
    uint64_t df11 = 0;
    uint64_t df17 = 0;
    uint64_t df18 = 0;
    uint64_t address_parity = 0;
    uint64_t one_bit_corrected = 0;
    uint64_t phase_corrected = 0;
    size_t first_sample = previous_overlap == MODES_OVERLAP_IQ_BYTES ? 1U : 0U;

    for (size_t j = first_sample; j + MODES_FULL_SAMPLES <= sample_count; ++j) {
        uint16_t *m = demod->magnitude + j;

        if (!(m[0] > m[1] &&
              m[1] < m[2] &&
              m[2] > m[3] &&
              m[3] < m[0] &&
              m[4] < m[0] &&
              m[5] < m[0] &&
              m[6] < m[0] &&
              m[7] > m[8] &&
              m[8] < m[9] &&
              m[9] > m[6])) {
            continue;
        }

        uint32_t preamble_threshold = (m[0] + m[2] + m[7] + m[9]) / 6U;
        if (m[4] >= preamble_threshold ||
            m[5] >= preamble_threshold ||
            m[11] >= preamble_threshold ||
            m[12] >= preamble_threshold ||
            m[13] >= preamble_threshold ||
            m[14] >= preamble_threshold) {
            continue;
        }
        ++preambles;

        modes_frame_t frame = {0};
        bool accepted = false;
        bool candidate_counted = false;
        uint16_t corrected_samples[MODES_FULL_SAMPLES];
        for (unsigned int attempt = 0U; attempt < 2U && !accepted; ++attempt) {
            uint16_t *samples = m;
            if (attempt == 1U) {
                memcpy(corrected_samples, m, sizeof(corrected_samples));
                modes_apply_phase_correction(
                    corrected_samples,
                    j > 0U ? demod->magnitude[j - 1U] : 0U
                );
                samples = corrected_samples;
            }

            uint8_t bits[MODES_LONG_BITS];
            uint8_t msg[MODES_LONG_BITS / 8U] = {0};
            for (unsigned int bit_index = 0; bit_index < MODES_LONG_BITS; ++bit_index) {
                uint16_t first =
                    samples[MODES_PREAMBLE_SAMPLES + (bit_index * 2U)];
                uint16_t second =
                    samples[MODES_PREAMBLE_SAMPLES + (bit_index * 2U) + 1U];
                uint16_t delta = first > second ? first - second : second - first;

                if (bit_index > 0U && delta < 256U) {
                    bits[bit_index] = bits[bit_index - 1U];
                } else if (first == second) {
                    bits[bit_index] = 2U;
                } else {
                    bits[bit_index] = first > second ? 1U : 0U;
                }
                if (bits[bit_index] == 1U) {
                    msg[bit_index / 8U] |=
                        (uint8_t)(1U << (7U - (bit_index % 8U)));
                }
            }

            uint8_t downlink_format = msg[0] >> 3U;
            unsigned int message_bits;
            if (downlink_format == 4U ||
                downlink_format == 5U ||
                downlink_format == 11U) {
                message_bits = MODES_SHORT_BITS;
            } else if (downlink_format == 17U ||
                       downlink_format == 18U ||
                       downlink_format == 20U ||
                       downlink_format == 21U) {
                message_bits = MODES_LONG_BITS;
            } else {
                continue;
            }
            if (!candidate_counted) {
                ++candidates;
                candidate_counted = true;
            }

            bool demod_error = false;
            uint32_t signal_sum = 0U;
            for (unsigned int bit_index = 0; bit_index < message_bits; ++bit_index) {
                if (bits[bit_index] == 2U) {
                    demod_error = true;
                    break;
                }
                uint16_t first =
                    samples[MODES_PREAMBLE_SAMPLES + (bit_index * 2U)];
                uint16_t second =
                    samples[MODES_PREAMBLE_SAMPLES + (bit_index * 2U) + 1U];
                signal_sum += first > second ? first - second : second - first;
            }
            if (demod_error) {
                continue;
            }

            uint32_t average_signal = signal_sum / message_bits;
            if (average_signal < 1275U) {
                continue;
            }

            uint32_t syndrome = modes_crc_syndrome(msg, message_bits);
            bool uses_address_parity =
                downlink_format == 4U ||
                downlink_format == 5U ||
                downlink_format == 20U ||
                downlink_format == 21U;
            bool bit_corrected = false;
            uint32_t address;
            int64_t now_us = esp_timer_get_time();
            if (uses_address_parity) {
                address = syndrome;
                if (!icao_recently_seen(demod, address, now_us)) {
                    continue;
                }
            } else {
                if (syndrome != 0U) {
                    bit_corrected =
                        modes_correct_single_bit(msg, message_bits, syndrome);
                    if (!bit_corrected) {
                        continue;
                    }
                }
                address =
                    ((uint32_t)msg[1] << 16U) |
                    ((uint32_t)msg[2] << 8U) |
                    msg[3];
                if (!bit_corrected) {
                    remember_icao(demod, address, now_us);
                }
            }

            frame.bits = (uint8_t)message_bits;
            frame.df = downlink_format;
            frame.type_code =
                (downlink_format == 17U || downlink_format == 18U)
                    ? msg[4] >> 3U
                    : 0U;
            frame.icao = address;
            frame.signal =
                average_signal > UINT16_MAX ? UINT16_MAX : (uint16_t)average_signal;
            frame.address_parity = uses_address_parity;
            frame.one_bit_corrected = bit_corrected;
            frame.phase_corrected = attempt == 1U;
            memcpy(frame.msg, msg, message_bits / 8U);
            accepted = true;
        }
        if (!accepted) {
            continue;
        }

        ++good_crc;
        if (frame.address_parity) {
            ++address_parity;
        }
        if (frame.one_bit_corrected) {
            ++one_bit_corrected;
        }
        if (frame.phase_corrected) {
            ++phase_corrected;
        }
        if (frame.df == 11U) {
            ++df11;
        } else if (frame.df == 17U) {
            ++df17;
        } else if (frame.df == 18U) {
            ++df18;
        }
        if (demod->frame_callback != NULL) {
            demod->frame_callback(&frame, demod->callback_context);
        }

        j += MODES_PREAMBLE_SAMPLES + (frame.bits * 2U) - 1U;
    }

    update_overlap(demod, iq, length);
    add_stats(
        demod,
        length,
        preambles,
        candidates,
        good_crc,
        df11,
        df17,
        df18,
        peak_magnitude
    );
    portENTER_CRITICAL(&demod->stats_lock);
    demod->stats.address_parity += address_parity;
    demod->stats.one_bit_corrected += one_bit_corrected;
    demod->stats.phase_corrected += phase_corrected;
    portEXIT_CRITICAL(&demod->stats_lock);
    return true;
}

void modes_demod_get_stats(const modes_demod_t *demod, modes_demod_stats_t *stats)
{
    if (demod == NULL || stats == NULL) {
        return;
    }

    modes_demod_t *mutable_demod = (modes_demod_t *)demod;
    portENTER_CRITICAL(&mutable_demod->stats_lock);
    *stats = demod->stats;
    portEXIT_CRITICAL(&mutable_demod->stats_lock);
}
