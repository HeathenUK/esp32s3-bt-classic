/* SPDX-License-Identifier: Apache-2.0 */
/* Derived in part from the Bluedroid SBC encoder (ESP-IDF
 * components/bt/host/bluedroid/external/sbc/encoder; carried in
 * sbc/encoder/): Copyright (C) 1999-2012 Broadcom Corporation, licensed
 * under the Apache License, Version 2.0 (LICENSES/Apache-2.0.txt).
 * Changed for s3_bt_classic (2026): eight-subband joint stereo, quantisation and bit allocation
 * (sbc_enc_bit_alloc_ste) rewritten for one frame at a time, same results. */
/* Single-frame, eight-subband joint stereo used by the S3 player. The
 * scale cutoffs and strict join decision match the Bluedroid SBC encoder. */
#include "common/bt_target.h"
#include "sbc_encoder.h"
#include "sbc_enc_func_declare.h"
#include <stdint.h>
#include <string.h>
#include "s3bt_mem.h"

static inline int scale(int32_t peak) {
    if (peak <= 32768)
        return 0;
    int bits = 17 - __builtin_clz((uint32_t)peak - 1);
    return bits < 15 ? bits : 15;
}

extern const SINT16 sbc_enc_as16Offset8[4][8];

/* At 44.1 and 48 kHz the loudness offsets are identical. A band
 * lookup includes the special zero-scale code and avoids a data-dependent
 * branch for every active band. */
#define NEED(v) ((v) > 0 ? (v) / 2 : (v))
#define BAND(d)                                                                                              \
    {-5,           NEED(1 - d),  NEED(2 - d),  NEED(3 - d), NEED(4 - d),  NEED(5 - d),                       \
     NEED(6 - d),  NEED(7 - d),  NEED(8 - d),  NEED(9 - d), NEED(10 - d), NEED(11 - d),                      \
     NEED(12 - d), NEED(13 - d), NEED(14 - d), NEED(15 - d)}
static const int8_t loud_need[8][16] = {BAND(-4), BAND(0), BAND(0), BAND(0),
                                        BAND(0),  BAND(0), BAND(1), BAND(2)};
#undef BAND
#undef NEED

/* Bluedroid's sbc_enc_bit_alloc_ste for eight subbands, the same result:
 * the slice search counts bands per bitneed value once (a histogram) and
 * moves a window over it, instead of scanning all 16 bands per slice. */
S3BT_ENC_HOT void s3bt_sbc_bit_alloc_ste8(SBC_ENC_PARAMS *enc) {
    enum { BIAS = 24, RANGE = 56 };
    int16_t *need = enc->s16ScratchMemForBitAlloc;
    const int16_t *scale = enc->as16ScaleFactor;
    int32_t max_need;
    uint8_t count[RANGE] = {0};
    if (enc->s16AllocationMethod == SBC_SNR) {
        need = enc->as16ScaleFactor;
        max_need = enc->s16MaxBitNeed;
        for (unsigned i = 0; i < 16; i++)
            count[need[i] + BIAS]++;
    } else if (enc->s16SamplingFreq >= SBC_sf44100) {
        max_need = 0;
        for (unsigned i = 0; i < 8; i++) {
            int l = loud_need[i][scale[i]], r = loud_need[i][scale[i + 8]];
            need[i] = l;
            need[i + 8] = r;
            if (l > max_need)
                max_need = l;
            if (r > max_need)
                max_need = r;
            count[l + BIAS]++;
            count[r + BIAS]++;
        }
    } else {
        const int16_t *offset = sbc_enc_as16Offset8[enc->s16SamplingFreq];
        max_need = 0;
        for (unsigned i = 0; i < 16; i++) {
            int32_t v;
            if (!scale[i]) {
                v = -5;
            } else {
                int32_t loudness = scale[i] - offset[i & 7];
                v = loudness > 0 ? loudness >> 1 : loudness;
            }
            need[i] = (int16_t)v;
            count[v + BIAS]++;
            if (v > max_need)
                max_need = v;
        }
    }
    /* window = bands with slice + 1 <= need < slice + 16; those at exactly
     * slice + 1 count twice. */
    int32_t slice = max_need + 1, bits = enc->s16BitPool, slices = 0, window = 0;
    do {
        slice--;
        bits -= slices;
        if (slice + 1 + BIAS < 0)
            break; /* Bluedroid would loop forever */
        window += count[slice + 1 + BIAS];
        if (slice + 16 + BIAS < RANGE)
            window -= count[slice + 16 + BIAS];
        slices = window + count[slice + 1 + BIAS];
    } while (bits - slices > 0);
    if (bits - slices == 0) {
        bits -= slices;
        slice--;
    }
    int16_t *out = enc->as16Bits;
    for (unsigned i = 0; i < 16; ++i) {
        int v = need[i] - slice;
        out[i] = v < 2 ? 0 : v < 16 ? v : 16;
    }
    /* The remaining bits from subband 0, left then right. */
    for (unsigned j = 0; bits > 0 && j < 16; j++) {
        unsigned i = (j >> 1) | ((j & 1) << 3);
        if (out[i] >= 2 && out[i] < 16) {
            out[i]++;
            bits--;
        } else if (need[i] == slice + 1 && bits > 1) {
            out[i] = 2;
            bits -= 2;
        }
    }
    for (unsigned j = 0; bits > 0 && j < 16; j++) {
        unsigned i = (j >> 1) | ((j & 1) << 3);
        if (out[i] < 16) {
            out[i]++;
            bits--;
        }
    }
}

/* The largest and smallest value of each subband over the frame's 16
 * blocks for left, right, mid and side ((l + r) >> 1, (l - r) >> 1):
 * ext[k][0] maxima, ext[k][1] minima, k = L, R, M, S. */
typedef int32_t extremes_t[4][2][8];

#ifdef __XTENSA__
/* One 16-block pass over two 4-band vectors a frame apart from `p` (64-byte
 * block stride), keeping their maxima and minima in q0..q3. */
static inline void pie_extremes(const SINT32 *p, int32_t *out) {
    unsigned n = 16;
    __asm__ volatile("ee.zero.q q0\n"
                     "ee.zero.q q1\n"
                     "ee.zero.q q2\n"
                     "ee.zero.q q3\n"
                     "1:\n"
                     "ee.vld.128.ip q4, %[p], 16\n"
                     "ee.vld.128.ip q5, %[p], 48\n"
                     "ee.vmax.s32 q0, q0, q4\n"
                     "ee.vmin.s32 q1, q1, q4\n"
                     "ee.vmax.s32 q2, q2, q5\n"
                     "ee.vmin.s32 q3, q3, q5\n"
                     "addi %[n], %[n], -1\n"
                     "bnez %[n], 1b\n"
                     "ee.vst.128.ip q0, %[o], 16\n"
                     "ee.vst.128.ip q2, %[o], 16\n"
                     "ee.vst.128.ip q1, %[o], 16\n"
                     "ee.vst.128.ip q3, %[o], 0\n"
                     : [p] "+&r"(p), [o] "+&r"(out), [n] "+&r"(n)
                     :
                     : "memory");
}
/* Mid and side of four bands (left at l, right at r): saturating sum and
 * difference, halved, then their extremes. Equal to the wrapping 32-bit
 * form of the scalar code while |l| + |r| < 2^31, which 16-bit PCM keeps. */
static inline void pie_mid_side(const SINT32 *l, const SINT32 *r, int32_t *mid, int32_t *side) {
    unsigned n = 16;
    __asm__ volatile("ssai 1\n"
                     "ee.zero.q q0\n"
                     "ee.zero.q q1\n"
                     "ee.zero.q q2\n"
                     "ee.zero.q q3\n"
                     "1:\n"
                     "ee.vld.128.ip q4, %[l], 64\n"
                     "ee.vld.128.ip q5, %[r], 64\n"
                     "ee.vadds.s32 q6, q4, q5\n"
                     "ee.vsubs.s32 q7, q4, q5\n"
                     "ee.vsr.32 q6, q6\n"
                     "ee.vsr.32 q7, q7\n"
                     "ee.vmax.s32 q0, q0, q6\n"
                     "ee.vmin.s32 q1, q1, q6\n"
                     "ee.vmax.s32 q2, q2, q7\n"
                     "ee.vmin.s32 q3, q3, q7\n"
                     "addi %[n], %[n], -1\n"
                     "bnez %[n], 1b\n"
                     "ee.vst.128.ip q0, %[m], 32\n"
                     "ee.vst.128.ip q1, %[m], 0\n"
                     "ee.vst.128.ip q2, %[s], 32\n"
                     "ee.vst.128.ip q3, %[s], 0\n"
                     : [l] "+&r"(l), [r] "+&r"(r), [m] "+&r"(mid), [s] "+&r"(side), [n] "+&r"(n)
                     :
                     : "memory");
}
#endif

static void frame_extremes(const SINT32 *sb, extremes_t ext) {
#ifdef __XTENSA__
    if (!((uintptr_t)sb & 15u)) {
        /* ext[k] is [max 0..7][min 0..7]: pie_extremes stores max 0..3, max
         * 4..7, min 0..3, min 4..7 in that order; pie_mid_side four bands of
         * each of its two rows. */
        int32_t buf[8][8] __attribute__((aligned(16)));
        pie_extremes(sb, buf[0]);
        pie_extremes(sb + 8, buf[2]);
        pie_mid_side(sb, sb + 8, buf[4], buf[6]);
        pie_mid_side(sb + 4, sb + 12, buf[4] + 4, buf[6] + 4);
        memcpy(ext, buf, sizeof(buf));
        return;
    }
#endif
    for (unsigned k = 0; k < 4; k++)
        for (unsigned band = 0; band < 8; band++)
            ext[k][0][band] = ext[k][1][band] = 0;
    for (unsigned block = 0; block < 16; block++) {
        const SINT32 *b = sb + 16 * block;
        for (unsigned band = 0; band < 8; band++) {
            int32_t l = b[band], r = b[band + 8];
            int32_t v[4] = {l, r, (int32_t)((uint32_t)l + r) >> 1, (int32_t)((uint32_t)l - r) >> 1};
            for (unsigned k = 0; k < 4; k++) {
                if (v[k] > ext[k][0][band])
                    ext[k][0][band] = v[k];
                if (v[k] < ext[k][1][band])
                    ext[k][1][band] = v[k];
            }
        }
    }
}

/* The largest magnitude from a maximum and a minimum, as peak_of() makes it
 * (the magnitude of INT32_MIN wraps negative and never wins). */
static inline int32_t magnitude_peak(int32_t max, int32_t min) {
    int32_t negated = (int32_t)(0u - (uint32_t)min);
    return negated > max ? negated : max;
}

void s3bt_sbc_joint_frame(SBC_ENC_PARAMS *enc) {
    enc->pu8NextPacket = enc->pu8Packet;
    enc->ps16NextPcmBuffer = enc->ps16PcmBuffer;
    SbcAnalysisFilter8(enc);
    enc->ps16NextPcmBuffer += 256;
    extremes_t ext;
    frame_extremes(enc->s32SbBuffer, ext);
    int max_scale = 0;
    for (int band = 0; band < 8; band++) {
        int ls = scale(magnitude_peak(ext[0][0][band], ext[0][1][band]));
        int rs = scale(magnitude_peak(ext[1][0][band], ext[1][1][band]));
        if (ls > max_scale)
            max_scale = ls;
        if (rs > max_scale)
            max_scale = rs;
        int join = 0;
        if (band != 7) {
            int ms = scale(magnitude_peak(ext[2][0][band], ext[2][1][band]));
            int ss = scale(magnitude_peak(ext[3][0][band], ext[3][1][band]));
            join = ms + ss < ls + rs;
            if (join) {
                for (int block = 0; block < 16; block++) {
                    SINT32 *sb = enc->s32SbBuffer + 16 * block + band;
                    uint32_t l = sb[0], r = sb[8];
                    sb[0] = (int32_t)(l + r) >> 1;
                    sb[8] = (int32_t)(l - r) >> 1;
                }
                ls = ms;
                rs = ss;
                if (ls > max_scale)
                    max_scale = ls;
                if (rs > max_scale)
                    max_scale = rs;
            }
        }
        enc->as16Join[band] = join;
        enc->as16ScaleFactor[band] = ls;
        enc->as16ScaleFactor[band + 8] = rs;
    }
    enc->s16MaxBitNeed = max_scale;
    s3bt_sbc_bit_alloc_ste8(enc);
    EncPacking(enc);
}
