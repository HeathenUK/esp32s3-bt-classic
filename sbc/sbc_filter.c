/* SPDX-License-Identifier: Apache-2.0 */
/* Derived in part from the Bluedroid SBC encoder (ESP-IDF
 * components/bt/host/bluedroid/external/sbc/encoder; carried in
 * sbc/encoder/): Copyright (C) 1999-2012 Broadcom Corporation, licensed
 * under the Apache License, Version 2.0 (LICENSES/Apache-2.0.txt).
 * Changed for s3_bt_classic (2026): the eight-subband analysis rewritten for the S3's PIE SIMD unit (exact
 * and fast forms), from Bluedroid's WIND_8_SUBBANDS taps and SBC_FastIDCT8. */
/* Eight-subband fixed-point analysis for the S3 player and its host tests:
 *  - exact: Bluedroid's 16-bit WIND_8_SUBBANDS taps, expanded by their
 *    symmetry, on PIE, then Bluedroid's SBC_FastIDCT8: bit for bit
 *    Bluedroid's output.
 *  - fast (default): window and matrixing as one 80-tap dot product per
 *    subband on PIE (gen_fast_filter.py), half of them by the matrix's
 *    symmetry. Its coefficients are the exact window times the exact
 *    matrix in 16 bits, so it is at least as close to the ideal analysis
 *    (test/sbc_host measures both against a double reference).
 * The volume is folded into the coefficients (sbc_volume.c), so the PCM
 * reaches the filter at full scale. */
#include "common/bt_target.h"
#include "sbc_encoder.h"
#ifdef ESP_PLATFORM
#include "s3bt_mem.h"
#else
#define S3BT_BSS_SCRATCH
#endif
#include "sbc_enc_func_declare.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

static const int16_t taps[5][16] __attribute__((aligned(16))) = {
    {0, 5, 11, 18, 27, 37, 48, 58, 66, 69, 65, 53, 30, -6, -54, -115},
    {185, 263, 343, 418, 480, 521, 532, 502, 424, 290, 96, -161, -480, -856, -1280, -1743},
    {2228, 2719, 3197, 3644, 4039, 4367, 4612, 4764, 4815, 4764, 4612, 4367, 4039, 3644, 3197, 2719},
    {-2228, -1743, -1280, -856, -480, -161, 96, 290, 424, 502, 532, 521, 480, 418, 343, 263},
    {-185, -115, -54, -6, 30, 53, 65, 69, 66, 58, 48, 37, 27, 18, 11, 5}};
/* Mirrored histories keep every 80-sample window contiguous and aligned.
 * Encoder initialisation resets history before changing pipelines. */
typedef union {
    struct {
        int16_t exact[2][160], fast[2][160];
    } plain;
#ifdef __XTENSA__
    struct {
        int16_t pairs[2][20][16]; /* mirrored, even vector followed by odd */
        int16_t last[2][8];
    } split;
#endif
} __attribute__((aligned(16))) windows_t;
static S3BT_BSS_SCRATCH windows_t windows_home;
/* The windows in use: their home, or a block lent by s3bt_sbc_scratch_set. */
static windows_t *windows_at = &windows_home;
#define windows (*windows_at)
unsigned s3bt_sbc_windows_size(void) {
    return sizeof(windows_t);
}
void s3bt_sbc_windows_at(void *p) {
    windows_at = p ? (windows_t *)p : &windows_home;
}
static unsigned head;
/* Ten groups of eight samples cover the entire analysis window. */
static unsigned equal_groups;

#include "sbc_fast_taps.inc"
/* The fast analysis rows (by parity, then subband pair) with the volume
 * folded in: at full volume the generated rows; otherwise rescaled from
 * 16-bit finer ones by sbc_volume.c and renormalised by a power of two that
 * s3bt_sbc_fast_shift takes back out, so no precision is lost to the volume.
 * In internal RAM, read by 128-bit loads. */
int16_t s3bt_sbc_fast_coeff[2][4][40] __attribute__((aligned(16))) = FAST_TAPS_INIT;
unsigned s3bt_sbc_fast_shift = FAST_SHIFT;
/* The exact analysis applies the volume to its subband samples: Q31
 * (2^31 at full volume, which it skips). */
uint32_t s3bt_sbc_exact_gain = 1u << 31;
/* The fast path's history per channel: a ring of 80 doubled so any window
 * is contiguous, each block's eight samples in arrival order at its start
 * (16-byte aligned, one vector store), and odd-index samples of a window
 * staged by EE.VUNZIP. */
static unsigned fast_head, fast_equal;

void s3bt_sbc_filter_reset(void) {
    memset(&windows, 0, sizeof(windows));
    head = 0;
    equal_groups = 10;
    fast_head = 0;
    fast_equal = 10;
}

#ifndef __XTENSA__
/* Host model of the SIMD window below (test/sbc_host): lane j sums
 * x[16k + j] * coeff[16k + j] over five groups, kept to its low 32 bits. */
static inline void filter_window(const int16_t *x, const int16_t *coeff, int32_t *y) {
    for (unsigned j = 0; j < 8; j++) {
        int64_t sum = 0;
        for (unsigned k = 0; k < 5; k++)
            sum += (int32_t)x[16 * k + j] * coeff[16 * k + j];
        y[j] = (int32_t)(uint32_t)sum;
    }
}
#else
static inline void filter_window(const int16_t *x, const int16_t *coeff, int32_t *y) {
    uint32_t packed[10] __attribute__((aligned(16)));
    uint32_t *low = packed, *high = packed + 8;
    __asm__ volatile("ee.zero.qacc\n"
                     ".rept 5\n"
                     "ee.vld.128.ip q0, %[x], 32\n"
                     "ee.vld.128.ip q1, %[c], 32\n"
                     "ee.vmulas.s16.qacc q0, q1\n"
                     ".endr\n"
                     "ee.st.qacc_l.l.128.ip %[lo], 16\n"
                     "ee.st.qacc_h.l.128.ip %[lo], 16\n"
                     "ee.st.qacc_l.h.32.ip %[hi], 4\n"
                     "ee.st.qacc_h.h.32.ip %[hi], 4\n"
                     : [x] "+&r"(x), [c] "+&r"(coeff), [lo] "+&r"(low), [hi] "+&r"(high)
                     :
                     : "memory");
    /* Each 160-bit accumulator holds four packed 40-bit lanes. */
    for (unsigned g = 0; g < 2; g++) {
        const uint32_t *v = packed + 4 * g;
        *y++ = v[0];
        *y++ = (v[1] >> 8) | (v[2] << 24);
        *y++ = (v[2] >> 16) | (v[3] << 16);
        *y++ = (v[3] >> 24) | (packed[8 + g] << 8);
    }
}
#endif

void s3bt_sbc_analysis_exact(SBC_ENC_PARAMS *enc) {
    SINT16 *pcm = enc->ps16NextPcmBuffer;
    SINT32 *sb = enc->s32SbBuffer;
    SINT32 *const first = sb;
    const unsigned channels = enc->s16NumOfChannels;
    for (int b = 0; b < enc->s16NumOfBlocks; b++) {
        head = head ? head - 8 : 72;
        int16_t *left = windows.plain.exact[0] + head;
        if (channels == 2) {
            int16_t *right = windows.plain.exact[1] + head;
            unsigned difference = 0;
            for (unsigned i = 0; i < 8; i++) {
                int16_t l = pcm[2 * i], r = pcm[2 * i + 1];
                left[7 - i] = left[87 - i] = l;
                right[7 - i] = right[87 - i] = r;
                difference |= (unsigned)(l ^ r);
            }
            if (difference)
                equal_groups = 0;
            else if (equal_groups < 10)
                equal_groups++;
        } else {
            for (unsigned i = 0; i < 8; i++)
                left[7 - i] = left[87 - i] = pcm[i];
        }
        for (unsigned ch = 0; ch < channels; ch++) {
            if (ch && equal_groups == 10) {
                memcpy(sb, sb - 8, 8 * sizeof(*sb));
                sb += 8;
                break;
            }
            int16_t *x = windows.plain.exact[ch] + head;
            int32_t y[16] __attribute__((aligned(16)));
            filter_window(x, taps[0], y);
            filter_window(x + 8, &taps[0][8], y + 8);
            SBC_FastIDCT8((SINT32 *)y, sb);
            sb += 8;
        }
        pcm += 8 * channels;
    }
    if (s3bt_sbc_exact_gain != 1u << 31)
        for (SINT32 *s = first; s < sb; s++)
            *s = (SINT32)(((int64_t)*s * s3bt_sbc_exact_gain + (1 << 30)) >> 31);
}

#ifndef __XTENSA__
/* Host model of the PIE code below (test/sbc_host): ACCX holds the exact
 * sum and EE.SRS.ACCX shifts it down arithmetically (as Espressif's QEMU
 * models it). */
static inline void fast_window(const int16_t *x, int32_t even[4], int32_t odd[4]) {
    for (unsigned i = 0; i < 4; i++) {
        int64_t se = 0, so = 0;
        for (unsigned t = 0; t < 40; t++) {
            se += (int32_t)x[2 * t] * s3bt_sbc_fast_coeff[0][i][t];
            so += (int32_t)x[2 * t + 1] * s3bt_sbc_fast_coeff[1][i][t];
        }
        even[i] = (int32_t)(se >> s3bt_sbc_fast_shift);
        odd[i] = (int32_t)(so >> s3bt_sbc_fast_shift);
    }
}
static inline uint32_t fast_enter(int16_t *a, int16_t *b, const int16_t *pcm) {
    uint32_t difference = 0;
    for (unsigned i = 0; i < 8; i++) {
        a[i] = a[i + 80] = pcm[2 * i];
        b[i] = b[i + 80] = pcm[2 * i + 1];
        difference |= (uint16_t)(pcm[2 * i] ^ pcm[2 * i + 1]);
    }
    return difference;
}
static inline void fast_enter_mono(int16_t *a, const int16_t *pcm) {
    for (unsigned i = 0; i < 8; i++)
        a[i] = a[i + 80] = pcm[i];
}
#define fast_enter_unaligned fast_enter
/* One channel's block: subband i of the window at x to out[i * stride]. */
static inline void fast_block(const int16_t *x, int32_t *out, unsigned stride) {
    int32_t q[4], p[4];
    fast_window(x, q, p);
    for (unsigned i = 0; i < 4; i++) {
        out[i * stride] = p[i] + q[i];
        out[(7 - i) * stride] = p[i] - q[i];
    }
}
#define fast_block_rows(x, out) fast_block((x), (out), 16)
#define fast_block_sb(x, out) fast_block((x), (out), 1)
#else
/* One 40-tap dot product of the window half in q0..q4 with the next
 * coefficient row. Keep two coefficient vectors in flight, rotating
 * q5..q7 between rows to leave one MAC between load and use. End
 * each group of four without looking past its last coefficient. */
#define FAST_PRIME                                                                                           \
    "ee.vld.128.ip q5, %[c], 16\n"                                                                           \
    "ee.vld.128.ip q6, %[c], 16\n"
#define FAST_SUM(a, b, d)                                                                                    \
    "ee.zero.accx\n"                                                                                         \
    "ee.vmulas.s16.accx.ld.ip " #d ", %[c], 16, q0, " #a "\n"                                                \
    "ee.vmulas.s16.accx.ld.ip " #a ", %[c], 16, q1, " #b "\n"                                                \
    "ee.vmulas.s16.accx.ld.ip " #b ", %[c], 16, q2, " #d "\n"
#define FAST_NEXT(r, a, b, d)                                                                                \
    FAST_SUM(a, b, d)                                                                                        \
    "ee.vmulas.s16.accx.ld.ip " #d ", %[c], 16, q3, " #a "\n"                                                \
    "ee.vmulas.s16.accx.ld.ip " #a ", %[c], 16, q4, " #b "\n"                                                \
    "ee.srs.accx %[" #r "], %[shift], 0\n"
#define FAST_LAST(r)                                                                                         \
    FAST_SUM(q5, q6, q7)                                                                                     \
    "ee.vmulas.s16.accx q3, q5\n"                                                                            \
    "ee.vmulas.s16.accx q4, q6\n"                                                                            \
    "ee.srs.accx %[" #r "], %[shift], 0\n"
#define FAST_FOUR(p)                                                                                         \
    FAST_PRIME                                                                                               \
    FAST_NEXT(p##0, q5, q6, q7) FAST_NEXT(p##1, q7, q5, q6) FAST_NEXT(p##2, q6, q7, q5) FAST_LAST(p##3)
#define FAST_SPLIT(q)                                                                                        \
    "ee.vld.128.ip " #q ", %[x], 16\n"                                                                       \
    "ee.vld.128.ip q7, %[x], 16\n"                                                                           \
    "ee.vunzip.16 " #q ", q7\n"                                                                              \
    "ee.vst.128.ip q7, %[t], 16\n"
/* The window's 80 samples split by EE.VUNZIP into even indices (kept in
 * q0..q4) and odd ones (staged), then four rows on each half. */
static inline void fast_window(const int16_t *x, int32_t even[4], int32_t odd[4]) {
    int16_t staged[40] __attribute__((aligned(16)));
    int16_t *t = staged;
    const int16_t *c = s3bt_sbc_fast_coeff[0][0];
    const unsigned shift = s3bt_sbc_fast_shift;
    __asm__ volatile(FAST_SPLIT(q0) FAST_SPLIT(q1) FAST_SPLIT(q2) FAST_SPLIT(q3) FAST_SPLIT(q4) FAST_FOUR(o)
                     : [x] "+&r"(x), [t] "+&r"(t), [c] "+&r"(c), [o0] "=&r"(even[0]), [o1] "=&r"(even[1]),
                       [o2] "=&r"(even[2]), [o3] "=&r"(even[3])
                     : [shift] "r"(shift)
                     : "memory");
    t = staged;
    __asm__ volatile("ee.vld.128.ip q0, %[t], 16\n"
                     "ee.vld.128.ip q1, %[t], 16\n"
                     "ee.vld.128.ip q2, %[t], 16\n"
                     "ee.vld.128.ip q3, %[t], 16\n"
                     "ee.vld.128.ip q4, %[t], 16\n" FAST_FOUR(o)
                     : [t] "+&r"(t), [c] "+&r"(c), [o0] "=&r"(odd[0]), [o1] "=&r"(odd[1]), [o2] "=&r"(odd[2]),
                       [o3] "=&r"(odd[3])
                     : [shift] "r"(shift)
                     : "memory");
}
/* One channel's whole block in one asm body: the window split, eight dot
 * products, and the butterflies (row i = P + Q, row 7 - i = P - Q) stored
 * straight to out[i * stride] (stride in int32). The even-index results
 * stay in registers; no call, no staging of results. */
#define FAST_PAIR(e, i, stride)                                                                              \
    "add %[v], %[o], %[" #e "]\n"                                                                            \
    "s32i %[v], %[out], " #i "*4*" #stride "\n"                                                              \
    "sub %[v], %[o], %[" #e "]\n"                                                                            \
    "s32i %[v], %[out], (7-" #i ")*4*" #stride "\n"
#define FAST_LOAD5(ptr, step)                                                                                \
    "ee.vld.128.ip q0, %[" #ptr "], " #step "\n"                                                             \
    "ee.vld.128.ip q1, %[" #ptr "], " #step "\n"                                                             \
    "ee.vld.128.ip q2, %[" #ptr "], " #step "\n"                                                             \
    "ee.vld.128.ip q3, %[" #ptr "], " #step "\n"                                                             \
    "ee.vld.128.ip q4, %[" #ptr "], " #step "\n"
#define FAST_BLOCK(name, stride, load_even, load_odd)                                                        \
    static inline __attribute__((always_inline)) void name(const int16_t *x, int32_t *out) {                 \
        int16_t staged[40] __attribute__((aligned(16)));                                                     \
        const int16_t *t = (stride == 16) ? x + 8 : staged;                                                  \
        const int16_t *c = s3bt_sbc_fast_coeff[0][0];                                                        \
        const unsigned shift = s3bt_sbc_fast_shift;                                                          \
        int32_t e0, e1, e2, e3, o, v;                                                                        \
        __asm__ volatile(load_even FAST_FOUR(e) load_odd FAST_PRIME FAST_NEXT(o, q5, q6, q7)                 \
                             FAST_PAIR(e0, 0, stride) FAST_NEXT(o, q7, q5, q6) FAST_PAIR(e1, 1, stride)      \
                                 FAST_NEXT(o, q6, q7, q5) FAST_PAIR(e2, 2, stride) FAST_LAST(o)              \
                                     FAST_PAIR(e3, 3, stride)                                                \
                         : [x] "+&r"(x), [t] "+&r"(t), [c] "+&r"(c), [e0] "=&r"(e0), [e1] "=&r"(e1),         \
                           [e2] "=&r"(e2), [e3] "=&r"(e3), [o] "=&r"(o), [v] "=&r"(v)                        \
                         : [out] "r"(out), [shift] "r"(shift)                                                \
                         : "memory");                                                                        \
    }
/* Every second pair spans a disjoint 16 samples of the window. */
FAST_BLOCK(fast_block_rows, 16, FAST_LOAD5(x, 64), FAST_LOAD5(t, 64))
FAST_BLOCK(fast_block_sb, 1, FAST_SPLIT(q0) FAST_SPLIT(q1) FAST_SPLIT(q2) FAST_SPLIT(q3) FAST_SPLIT(q4),
           "addi %[t], %[t], -80\n" FAST_LOAD5(t, 16))

/* A stereo block's 16 interleaved samples (16-byte aligned) into both rings
 * and their mirrors: two loads, one unzip, four stores. Returns nonzero
 * when left and right differ (left ^ right folded to a word). */
#define FAST_DIFFERENCE                                                                                      \
    "ee.xorq q2, q0, q1\n"                                                                                   \
    "ee.movi.32.a q2, %[d], 0\n"                                                                             \
    "ee.movi.32.a q2, %[e], 1\n"                                                                             \
    "or %[d], %[d], %[e]\n"                                                                                  \
    "ee.movi.32.a q2, %[e], 2\n"                                                                             \
    "or %[d], %[d], %[e]\n"                                                                                  \
    "ee.movi.32.a q2, %[e], 3\n"                                                                             \
    "or %[d], %[d], %[e]\n"
/* A window advances by eight samples. Split only its newest pair,
 * keeping the preceding eight samples in arrival order for the next
 * iteration. Each pair then serves five windows without stack staging. */
#define STORE_PAIR(even, odd, dest)                                                                          \
    "ee.vunzip.16 " #even ", " #odd "\n"                                                                     \
    "ee.vst.128.ip " #even ", %[" #dest "], 16\n"                                                            \
    "ee.vst.128.ip " #odd ", %[" #dest "], 304\n"                                                            \
    "ee.vst.128.ip " #even ", %[" #dest "], 16\n"                                                            \
    "ee.vst.128.ip " #odd ", %[" #dest "], 0\n"
#define ENTER_PAIR(load)                                                                                     \
    __asm__ volatile(                                                                                        \
        load "ee.vunzip.16 q0, q1\n" FAST_DIFFERENCE "ee.vld.128.ip q2, %[last], 16\n"                       \
             "ee.vld.128.ip q3, %[last], -16\n"                                                              \
             "ee.vst.128.ip q0, %[last], 16\n"                                                               \
             "ee.vst.128.ip q1, %[last], 0\n" STORE_PAIR(q0, q2, a) STORE_PAIR(q1, q3, b)                    \
        : [p] "+&r"(pcm), [a] "+&r"(a), [b] "+&r"(b), [last] "+&r"(last), [d] "=&r"(d), [e] "=&r"(e)         \
        :                                                                                                    \
        : "memory")
static inline uint32_t enter_pair(int16_t *a, int16_t *b, const int16_t *pcm, bool aligned) {
    uint32_t d, e;
    int16_t *last = windows.split.last[0];
    if (aligned) {
        ENTER_PAIR("ee.vld.128.ip q0, %[p], 16\n"
                   "ee.vld.128.ip q1, %[p], 16\n");
    } else {
        ENTER_PAIR("ee.ld.128.usar.ip q0, %[p], 16\n"
                   "ee.ld.128.usar.ip q1, %[p], 16\n"
                   "ee.ld.128.usar.ip q2, %[p], 0\n"
                   "ee.src.q q0, q0, q1\n"
                   "ee.src.q q1, q1, q2\n");
    }
    return d;
}
static inline uint32_t fast_enter(int16_t *a, int16_t *b, const int16_t *pcm) {
    uint32_t d, e;
    __asm__ volatile("ee.vld.128.ip q0, %[p], 16\n"
                     "ee.vld.128.ip q1, %[p], 16\n"
                     "ee.vunzip.16 q0, q1\n"
                     "ee.vst.128.ip q0, %[a], 160\n"
                     "ee.vst.128.ip q0, %[a], 0\n"
                     "ee.vst.128.ip q1, %[b], 160\n"
                     "ee.vst.128.ip q1, %[b], 0\n" FAST_DIFFERENCE
                     : [p] "+&r"(pcm), [a] "+&r"(a), [b] "+&r"(b), [d] "=&r"(d), [e] "=&r"(e)
                     :
                     : "memory");
    return d;
}
/* The same from PCM at any 2-byte aligned address (the producer's own
 * memory): three aligned loads, EE.SRC.Q funnels them by the address's low
 * bits (EE.LD.128.USAR sets the shift). The third load's line holds the
 * block's last byte, so nothing past the block is read. */
static inline uint32_t fast_enter_unaligned(int16_t *a, int16_t *b, const int16_t *pcm) {
    uint32_t d, e;
    __asm__ volatile("ee.ld.128.usar.ip q0, %[p], 16\n"
                     "ee.ld.128.usar.ip q1, %[p], 16\n"
                     "ee.ld.128.usar.ip q2, %[p], 0\n"
                     "ee.src.q q0, q0, q1\n"
                     "ee.src.q q1, q1, q2\n"
                     "ee.vunzip.16 q0, q1\n"
                     "ee.vst.128.ip q0, %[a], 160\n"
                     "ee.vst.128.ip q0, %[a], 0\n"
                     "ee.vst.128.ip q1, %[b], 160\n"
                     "ee.vst.128.ip q1, %[b], 0\n" FAST_DIFFERENCE
                     : [p] "+&r"(pcm), [a] "+&r"(a), [b] "+&r"(b), [d] "=&r"(d), [e] "=&r"(e)
                     :
                     : "memory");
    return d;
}
static inline void fast_enter_mono(int16_t *a, const int16_t *pcm) {
    __asm__ volatile("ee.vld.128.ip q0, %[p], 16\n"
                     "ee.vst.128.ip q0, %[a], 160\n"
                     "ee.vst.128.ip q0, %[a], 0\n"
                     : [p] "+&r"(pcm), [a] "+&r"(a)
                     :
                     : "memory");
}
#endif

void s3bt_sbc_analysis_fast(SBC_ENC_PARAMS *enc) {
    const SINT16 *pcm = enc->ps16NextPcmBuffer;
    SINT32 *sb = enc->s32SbBuffer;
    const unsigned channels = enc->s16NumOfChannels;
    /* Aligned PCM takes two vector loads a block, any other three. */
    const bool aligned = !((uintptr_t)pcm & 15u);
    for (int b = 0; b < enc->s16NumOfBlocks; b++) {
        fast_head = fast_head ? fast_head - 8 : 72;
        int16_t *left = windows.plain.fast[0] + fast_head, *right = windows.plain.fast[1] + fast_head;
        if (channels == 2) {
            uint32_t difference =
                aligned ? fast_enter(left, right, pcm) : fast_enter_unaligned(left, right, pcm);
            if (difference)
                fast_equal = 0;
            else if (fast_equal < 10)
                fast_equal++;
        } else if (aligned) {
            fast_enter_mono(left, pcm);
        } else {
            for (unsigned i = 0; i < 8; i++)
                left[i] = left[i + 80] = pcm[i];
        }
        for (unsigned ch = 0; ch < channels; ch++) {
            if (ch && fast_equal == 10) {
                memcpy(sb, sb - 8, 8 * sizeof(*sb));
                sb += 8;
                break;
            }
            /* Stored even indices are the window's odd ones (P), and back. */
            fast_block_sb(windows.plain.fast[ch] + fast_head, sb);
            sb += 8;
        }
        pcm += 8 * channels;
    }
}

/* The same analysis for the subband-major pipeline (sbc_bandmajor.c): row
 * 8 * channel + subband holds that subband's 16 blocks. Stereo, 16 blocks,
 * PCM from enc->ps16NextPcmBuffer. */
S3BT_ENC_HOTTEST void s3bt_sbc_analysis_fast_rows(SBC_ENC_PARAMS *enc, int32_t (*rows)[16]) {
    const SINT16 *pcm = enc->ps16NextPcmBuffer;
    const bool aligned = !((uintptr_t)pcm & 15u);
    unsigned head = fast_head, equal = fast_equal;
    for (unsigned b = 0; b < 16; b++) {
        head = head ? head - 8 : 72;
#ifdef __XTENSA__
        int16_t *left = windows.split.pairs[0][head / 8], *right = windows.split.pairs[1][head / 8];
        uint32_t difference = enter_pair(left, right, pcm, aligned);
#else
        int16_t *left = windows.plain.fast[0] + head, *right = windows.plain.fast[1] + head;
        uint32_t difference = aligned ? fast_enter(left, right, pcm) : fast_enter_unaligned(left, right, pcm);
#endif
        if (difference)
            equal = 0;
        else if (equal < 10)
            equal++;
        fast_block_rows(left, &rows[0][b]);
        if (equal == 10) {
            for (unsigned i = 0; i < 8; i++)
                rows[8 + i][b] = rows[i][b];
        } else {
            fast_block_rows(right, &rows[8][b]);
        }
        pcm += 16;
    }
    fast_head = head;
    fast_equal = equal;
}

/* s3bt_SbcAnalysisFilter8 (s3bt_sbc_names.h): called by the encoder core. */
void SbcAnalysisFilter8(SBC_ENC_PARAMS *enc) {
#ifdef S3BT_REFERENCE_FILTER
    s3bt_sbc_analysis_exact(enc);
#else
    s3bt_sbc_analysis_fast(enc);
#endif
}
