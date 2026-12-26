/* SPDX-License-Identifier: MIT */
/* Fixed-point PCM rate conversion to interleaved stereo int16, one stream at
 * a time. Plain C with no ESP-IDF dependency, so it is host-tested
 * (test/resample_test.c).
 *
 * The two rates are reduced by their gcd to I (input) and O (output) units:
 * each input frame then spans O units of time and each output frame I units.
 *  - O < I (downsampling): every output is the area average of the input it
 *    covers (a box filter, each input weighted by its overlap), divided with
 *    a Q32 reciprocal. Same approach as the 44.1 -> 16 kHz block averaging it
 *    replaces. 1-3 multiplies per channel per input frame.
 *  - O > I (upsampling): linear interpolation between neighbouring frames
 *    with an exact integer phase; the Q15 weight comes from a Q32 reciprocal.
 *  - O == I: a copy.
 * Both rates must lie in S3_RS_MIN_HZ..S3_RS_MAX_HZ, which keeps every sum in
 * 32 bits. Mono input is duplicated to both output channels. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { S3_RS_MIN_HZ = 4000, S3_RS_MAX_HZ = 65535 };

typedef struct {
    uint32_t in_hz, out_hz;
    uint32_t in_units, out_units; /* I and O */
    uint32_t recip;               /* Q32: 2^32 / I (down) or 2^32 / O (up) */
    uint32_t phase;               /* down: units filled; up: position past x0 */
    int32_t acc[2];               /* down: weighted sums */
    int16_t x0[2], x1[2];         /* up: the frames either side of the phase */
    uint8_t channels;             /* input channels, 1 or 2 */
    bool primed;                  /* up: x1 holds the first input frame */
} s3bt_resampler_t;

/* False (and the converter left unusable) for rates or channels out of range. */
bool s3bt_rs_init(s3bt_resampler_t *rs, uint32_t in_hz, unsigned channels, uint32_t out_hz);

/* Converts from `in` (*in_frames frames of `channels` samples each) into `out`
 * (at most out_cap stereo frames). Stops when either runs out; sets
 * *in_frames to the frames consumed and returns the frames written. State
 * carries over, so the stream may be fed in pieces of any size. */
unsigned s3bt_rs_run(s3bt_resampler_t *rs, const int16_t *in, unsigned *in_frames, int16_t *out,
                     unsigned out_cap);

/* Input frames that produce at least `out_frames` more output frames (an
 * upper bound, used to size a pull). */
unsigned s3bt_rs_input_for(const s3bt_resampler_t *rs, unsigned out_frames);

#ifdef __cplusplus
}
#endif
