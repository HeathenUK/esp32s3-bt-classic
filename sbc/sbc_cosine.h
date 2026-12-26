/* SPDX-License-Identifier: Apache-2.0 */
/* Derived in part from the Bluedroid SBC encoder (ESP-IDF
 * components/bt/host/bluedroid/external/sbc/encoder; carried in
 * sbc/encoder/): Copyright (C) 1999-2012 Broadcom Corporation, licensed
 * under the Apache License, Version 2.0 (LICENSES/Apache-2.0.txt).
 * Changed for s3_bt_classic (2026): Bluedroid's SBC_MULT_32_16_SIMPLIFIED replaced by an exact
 * single-multiply form for sbc_dct.c. */
#pragma once
#include "common/bt_target.h"
#include "sbc_encoder.h"
#include "sbc_dct.h"
#include <stdint.h>

/* For a Q15 cosine c, the high word of x * (c << 17) gives floor(x*c/32768).
 * If that factor has its sign bit set, use its signed residual and add x.
 * Both the residual and the choice of correction are constant at each call. */
static inline int32_t s3bt_sbc_cosine(int32_t x, int32_t c) {
    if ((uint32_t)c >= 32768u)
        return (int32_t)(((int64_t)x * c) >> 15);
    int32_t residual = c >= 16384 ? c - 32768 : c;
    int32_t high = (int32_t)(((int64_t)x * (residual * 131072)) >> 32);
    return c >= 16384 ? high + x : high;
}
#undef SBC_MULT_32_16_SIMPLIFIED
#define SBC_MULT_32_16_SIMPLIFIED(c, x, out) ((out) = s3bt_sbc_cosine((x), (c)))
