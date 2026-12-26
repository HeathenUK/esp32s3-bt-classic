/* SPDX-License-Identifier: MIT */
/* The output volume, folded into the SBC analysis (sbc_filter.c) instead of
 * scaling every PCM sample: the analysis is linear, so scaling its
 * coefficients scales its output.
 *
 * The fast analysis's int16 rows are rebuilt from rows 16 bits finer
 * (sbc_fast_taps.inc), each the rounding of fine * the volume's gain, times
 * 2^k with k the largest that keeps every row within int16; the filter then
 * shifts its sums down k bits more. So at any volume the rows carry as many
 * significant bits as at full volume, rounded once, and the PCM is never
 * requantised: closer to the ideal than scaling the samples (test/sbc_host
 * measures both). At 100 % the rows are the generated ones exactly.
 * Runs on the encoder's task when the volume changes: about 2000
 * instructions, from flash. */
#include <stdint.h>
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "s3bt_mem.h"
#else
#define S3BT_AUDIO_CODE
#endif
#define FAST_TAPS_FINE
#include "sbc_fast_taps.inc"

extern int16_t s3bt_sbc_fast_coeff[2][4][40];
extern unsigned s3bt_sbc_fast_shift;
extern uint32_t s3bt_sbc_exact_gain;
static unsigned current = 100;

/* Q16 amplitude gains in approximately 0.5 dB steps. Index zero mutes the stream. */
static const uint32_t gain_q16[101] = {
    0,     207,   220,   233,   247,   262,   277,   294,   311,   330,   350,   371,   393,   416,   441,
    468,   496,   525,   557,   590,   626,   663,   703,   745,   789,   837,   887,   940,   996,   1056,
    1119,  1186,  1257,  1332,  1412,  1496,  1586,  1681,  1782,  1888,  2001,  2121,  2248,  2383,  2525,
    2677,  2837,  3007,  3187,  3378,  3580,  3794,  4021,  4262,  4517,  4788,  5074,  5378,  5700,  6041,
    6403,  6786,  7193,  7623,  8080,  8563,  9076,  9619,  10195, 10806, 11453, 12138, 12865, 13635, 14452,
    15317, 16234, 17206, 18236, 19328, 20485, 21711, 23011, 24389, 25849, 27396, 29037, 30775, 32617, 34570,
    36640, 38834, 41159, 43623, 46234, 49002, 51936, 55046, 58341, 61834, 65536,
};
/* Map 100 percent to the configured ceiling. Keep the first nonzero step fixed. */
#ifdef CONFIG_S3BT_VOLUME_TOP
#define VOLUME_TOP CONFIG_S3BT_VOLUME_TOP
#elif !defined(VOLUME_TOP)
#define VOLUME_TOP 100 /* (the host tests: whole at 100) */
#endif
uint32_t s3bt_volume_q16_top(unsigned percent, unsigned top) {
    if (!percent)
        return 0;
    if (percent > 100)
        percent = 100;
    const unsigned x = 99 + (percent - 1) * (top - 1), i = x / 99, f = x % 99; /* (99ths of a step) */
    return i >= 100 ? gain_q16[100] : gain_q16[i] + (gain_q16[i + 1] - gain_q16[i]) * f / 99;
}
uint32_t s3bt_volume_q16(unsigned percent) {
    return s3bt_volume_q16_top(percent, VOLUME_TOP);
}

static void rescale(uint32_t gain) { /* (65536: whole) */
    const int64_t denominator = 65536ll * 65536;
    unsigned k = 0;
    if (gain)
        while (k < 15 &&
               (((int64_t)FAST_FINE_PEAK * gain << (k + 1)) + denominator / 2) / denominator <= 32767)
            k++;
    const int32_t *fine = fast_taps_fine[0][0];
    int16_t *row = s3bt_sbc_fast_coeff[0][0];
    for (unsigned n = 0; n < 2 * 4 * 40; n++) {
        int64_t v = (int64_t)fine[n] * gain << k;
        row[n] =
            (int16_t)(v >= 0 ? (v + denominator / 2) / denominator : -((-v + denominator / 2) / denominator));
    }
    s3bt_sbc_fast_shift = FAST_SHIFT + k;
    s3bt_sbc_exact_gain = gain << 15;
}

S3BT_AUDIO_CODE void s3bt_sbc_set_volume(unsigned percent) {
    if (percent > 100)
        percent = 100;
    if (percent == current)
        return;
    current = percent;
    rescale(s3bt_volume_q16(percent));
}
