/* SPDX-License-Identifier: MIT */
#include "resample.h"
#include <string.h>

static uint32_t gcd(uint32_t a, uint32_t b) {
    while (b) {
        uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

bool s3bt_rs_init(s3bt_resampler_t *rs, uint32_t in_hz, unsigned channels, uint32_t out_hz) {
    memset(rs, 0, sizeof(*rs));
    if (in_hz < S3_RS_MIN_HZ || in_hz > S3_RS_MAX_HZ || out_hz < S3_RS_MIN_HZ || out_hz > S3_RS_MAX_HZ ||
        (channels != 1 && channels != 2))
        return false;
    uint32_t g = gcd(in_hz, out_hz);
    rs->in_hz = in_hz;
    rs->out_hz = out_hz;
    rs->in_units = in_hz / g;
    rs->out_units = out_hz / g;
    rs->channels = (uint8_t)channels;
    if (rs->out_units < rs->in_units) /* rounded, for a nearest-integer average */
        rs->recip = (uint32_t)(((1ull << 32) + rs->in_units / 2) / rs->in_units);
    else if (rs->out_units > rs->in_units) { /* floored, so phase * recip < 2^32 */
        rs->recip = (uint32_t)((1ull << 32) / rs->out_units);
        rs->phase = rs->out_units; /* the next step reads an input frame */
    }
    return true;
}

unsigned s3bt_rs_input_for(const s3bt_resampler_t *rs, unsigned out_frames) {
    if (!rs->in_units)
        return 0;
    return (unsigned)(((uint64_t)out_frames * rs->in_units + rs->out_units - 1) / rs->out_units) + 2;
}

static inline int16_t average(int32_t sum, uint32_t recip) {
    return (int16_t)(((int64_t)sum * recip + (1ll << 31)) >> 32);
}

/* The same rounding as average() for recip < 2^31: the high word of the
 * signed product plus the carry that adding 2^31 to the low word makes
 * (MULSH, MULL, a shift and an add instead of a 64-bit multiply-add). */
static inline __attribute__((always_inline)) int16_t average31(int32_t sum, int32_t recip) {
    int32_t high = (int32_t)(((int64_t)sum * recip) >> 32);
    uint32_t low = (uint32_t)sum * (uint32_t)recip;
    return (int16_t)(high + (int32_t)(low >> 31));
}

/* Downsampling with the channel count fixed at compile time. An input frame
 * either fills the current output further (take > O) or completes it and
 * starts the next with its remaining units (rest = O - take, zero when it
 * ends exactly on the boundary). */
static inline __attribute__((always_inline)) unsigned down_run(s3bt_resampler_t *rs, const int16_t *in,
                                                               unsigned avail, int16_t *out, unsigned out_cap,
                                                               unsigned *in_used, const unsigned ch) {
    const uint32_t I = rs->in_units, O = rs->out_units;
    const int32_t recip = (int32_t)rs->recip;
    uint32_t filled = rs->phase;
    int32_t l = rs->acc[0], r = rs->acc[1];
    const int16_t *src = in, *end = in + avail * ch;
    int16_t *dst = out, *dst_end = out + 2 * out_cap;
    while (src != end && dst != dst_end) {
        int32_t xl = src[0], xr = src[ch - 1];
        src += ch;
        uint32_t take = I - filled;
        if (take > O) {
            l += xl * (int32_t)O;
            r += xr * (int32_t)O;
            filled += O;
            continue;
        }
        dst[0] = average31(l + xl * (int32_t)take, recip);
        dst[1] = average31(r + xr * (int32_t)take, recip);
        dst += 2;
        filled = O - take;
        l = xl * (int32_t)filled;
        r = xr * (int32_t)filled;
    }
    rs->phase = filled;
    rs->acc[0] = l;
    rs->acc[1] = r;
    *in_used = (unsigned)(src - in) / ch;
    return (unsigned)(dst - out) / 2;
}

/* Upsampling with the channel count fixed at compile time and the frames
 * either side of the phase kept in registers. At an output p < O, and
 * recip = floor(2^32 / O), so p * recip < 2^32: the Q15 weight needs only
 * the low word of the product. */
static inline __attribute__((always_inline)) unsigned up_run(s3bt_resampler_t *rs, const int16_t *in,
                                                             unsigned avail, int16_t *out, unsigned out_cap,
                                                             unsigned *in_used, const unsigned ch) {
    const uint32_t I = rs->in_units, O = rs->out_units, recip = rs->recip;
    uint32_t p = rs->phase;
    int32_t l0 = rs->x0[0], r0 = rs->x0[1], l1 = rs->x1[0], r1 = rs->x1[1];
    const int16_t *src = in, *end = in + avail * ch;
    int16_t *dst = out, *dst_end = out + 2 * out_cap;
    while (dst != dst_end) {
        if (p >= O) {
            if (src == end)
                break;
            int32_t xl = src[0], xr = src[ch - 1];
            src += ch;
            if (!rs->primed) {
                l1 = xl;
                r1 = xr;
                rs->primed = true;
            }
            l0 = l1;
            r0 = r1;
            l1 = xl;
            r1 = xr;
            p -= O;
            continue;
        }
        int32_t w = (int32_t)((p * recip) >> 17); /* Q15, below 1 */
        dst[0] = (int16_t)(l0 + (((l1 - l0) * w + 16384) >> 15));
        dst[1] = (int16_t)(r0 + (((r1 - r0) * w + 16384) >> 15));
        dst += 2;
        p += I;
    }
    rs->phase = p;
    rs->x0[0] = (int16_t)l0;
    rs->x0[1] = (int16_t)r0;
    rs->x1[0] = (int16_t)l1;
    rs->x1[1] = (int16_t)r1;
    *in_used = (unsigned)(src - in) / ch;
    return (unsigned)(dst - out) / 2;
}

unsigned s3bt_rs_run(s3bt_resampler_t *rs, const int16_t *in, unsigned *in_frames, int16_t *out,
                     unsigned out_cap) {
    const unsigned ch = rs->channels, avail = *in_frames;
    const uint32_t I = rs->in_units, O = rs->out_units;
    unsigned used = 0, made = 0;
    if (O == I) {
        unsigned n = avail < out_cap ? avail : out_cap;
        if (ch == 2)
            memcpy(out, in, n * 2 * sizeof(*out));
        else
            for (unsigned i = 0; i < n; i++)
                out[2 * i] = out[2 * i + 1] = in[i];
        used = made = n;
    } else if (O < I && rs->recip < 0x80000000u) {
        /* One output at most per input frame, since an input spans fewer units. */
        made = ch == 2 ? down_run(rs, in, avail, out, out_cap, &used, 2)
                       : down_run(rs, in, avail, out, out_cap, &used, 1);
    } else if (O < I) {
        /* The same for I = 2 (recip = 2^31), with the 64-bit rounding. */
        uint32_t filled = rs->phase;
        int32_t l = rs->acc[0], r = rs->acc[1];
        const uint32_t recip = rs->recip;
        while (used < avail && made < out_cap) {
            int xl = in[used * ch], xr = in[used * ch + ch - 1];
            used++;
            uint32_t take = I - filled;
            if (take >= O) {
                l += xl * (int32_t)O;
                r += xr * (int32_t)O;
                filled += O;
                if (take > O)
                    continue;
                out[2 * made] = average(l, recip);
                out[2 * made + 1] = average(r, recip);
                made++;
                l = r = 0;
                filled = 0;
                continue;
            }
            uint32_t rest = O - take;
            out[2 * made] = average(l + xl * (int32_t)take, recip);
            out[2 * made + 1] = average(r + xr * (int32_t)take, recip);
            made++;
            l = xl * (int32_t)rest;
            r = xr * (int32_t)rest;
            filled = rest;
        }
        rs->phase = filled;
        rs->acc[0] = l;
        rs->acc[1] = r;
    } else {
        made = ch == 2 ? up_run(rs, in, avail, out, out_cap, &used, 2)
                       : up_run(rs, in, avail, out, out_cap, &used, 1);
    }
    *in_frames = used;
    return made;
}
