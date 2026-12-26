/* SPDX-License-Identifier: MIT */
/* Originally from Ernest Domaradzki's Soft-BR Classic code (esp32-p4-c6-le-audio),
 * MIT License: see host/LICENSE and host/NOTICE. Substantially modified for the
 * ESP32-S3 in s3_bt_classic. */
/*
 * Bluetooth Classic 79-Hop Selection Kernel (Core Spec v5.4 Vol 2 Part B §2.6).
 */
#include "br_hop.h"
#include "br_air.h"
#include <string.h>
/* (For an application's instruction-cache lock) What a streaming exchange runs, when not placed in IRAM: one
 * section, one range (_s3bt_pkt_start/_end) an application may lock in the instruction cache while it
 * streams. */
#if defined(__XTENSA__) || defined(__riscv)
#include "sdkconfig.h"
#endif
#if (defined(__XTENSA__) || defined(__riscv)) && !CONFIG_S3BT_IRAM_HOP
#define BR_PKT_HOT __attribute__((section(".s3btpkt.text")))
/* (what every streaming exchange runs, as against retries, signalling and E0: with the radio's hot handlers)
 */
#define BR_XCHG_HOT __attribute__((section(".s3bthot.text")))
#else
#define BR_PKT_HOT
#define BR_XCHG_HOT
#endif

static uint8_t addr_c5(uint32_t ulap) {
    return (uint8_t)(((ulap >> 0) & 1u) | (((ulap >> 2) & 1u) << 1) | (((ulap >> 4) & 1u) << 2) |
                     (((ulap >> 6) & 1u) << 3) | (((ulap >> 8) & 1u) << 4));
}

BR_XCHG_HOT static uint8_t addr_e7(uint32_t ulap) {
    return (uint8_t)(((ulap >> 1) & 1u) | (((ulap >> 3) & 1u) << 1) | (((ulap >> 5) & 1u) << 2) |
                     (((ulap >> 7) & 1u) << 3) | (((ulap >> 9) & 1u) << 4) | (((ulap >> 11) & 1u) << 5) |
                     (((ulap >> 13) & 1u) << 6));
}

/* Core Vol 2 Part B, Table 2.3. Rows are indexed by consecutive
 * switch control bits, columns by the five-bit input. Within each
 * row apply switches in descending order, from P13 toward P0. */
static const uint8_t perm_12[128] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
    26, 27, 28, 29, 30, 31, 0,  8,  2,  10, 4,  12, 6,  14, 1,  9,  3,  11, 5,  13, 7,  15, 16, 24, 18, 26,
    20, 28, 22, 30, 17, 25, 19, 27, 21, 29, 23, 31, 0,  1,  4,  5,  2,  3,  6,  7,  8,  9,  12, 13, 10, 11,
    14, 15, 16, 17, 20, 21, 18, 19, 22, 23, 24, 25, 28, 29, 26, 27, 30, 31, 0,  8,  4,  12, 2,  10, 6,  14,
    1,  9,  5,  13, 3,  11, 7,  15, 16, 24, 20, 28, 18, 26, 22, 30, 17, 25, 21, 29, 19, 27, 23, 31,
};
static const uint8_t perm_8[512] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
    26, 27, 28, 29, 30, 31, 0,  1,  16, 17, 4,  5,  20, 21, 8,  9,  24, 25, 12, 13, 28, 29, 2,  3,  18, 19,
    6,  7,  22, 23, 10, 11, 26, 27, 14, 15, 30, 31, 0,  8,  2,  10, 4,  12, 6,  14, 1,  9,  3,  11, 5,  13,
    7,  15, 16, 24, 18, 26, 20, 28, 22, 30, 17, 25, 19, 27, 21, 29, 23, 31, 0,  8,  16, 24, 4,  12, 20, 28,
    1,  9,  17, 25, 5,  13, 21, 29, 2,  10, 18, 26, 6,  14, 22, 30, 3,  11, 19, 27, 7,  15, 23, 31, 0,  1,
    2,  3,  16, 17, 18, 19, 8,  9,  10, 11, 24, 25, 26, 27, 4,  5,  6,  7,  20, 21, 22, 23, 12, 13, 14, 15,
    28, 29, 30, 31, 0,  1,  16, 17, 2,  3,  18, 19, 8,  9,  24, 25, 10, 11, 26, 27, 4,  5,  20, 21, 6,  7,
    22, 23, 12, 13, 28, 29, 14, 15, 30, 31, 0,  8,  2,  10, 16, 24, 18, 26, 1,  9,  3,  11, 17, 25, 19, 27,
    4,  12, 6,  14, 20, 28, 22, 30, 5,  13, 7,  15, 21, 29, 23, 31, 0,  8,  16, 24, 2,  10, 18, 26, 1,  9,
    17, 25, 3,  11, 19, 27, 4,  12, 20, 28, 6,  14, 22, 30, 5,  13, 21, 29, 7,  15, 23, 31, 0,  1,  8,  9,
    4,  5,  12, 13, 2,  3,  10, 11, 6,  7,  14, 15, 16, 17, 24, 25, 20, 21, 28, 29, 18, 19, 26, 27, 22, 23,
    30, 31, 0,  1,  8,  9,  4,  5,  12, 13, 16, 17, 24, 25, 20, 21, 28, 29, 2,  3,  10, 11, 6,  7,  14, 15,
    18, 19, 26, 27, 22, 23, 30, 31, 0,  8,  1,  9,  4,  12, 5,  13, 2,  10, 3,  11, 6,  14, 7,  15, 16, 24,
    17, 25, 20, 28, 21, 29, 18, 26, 19, 27, 22, 30, 23, 31, 0,  8,  1,  9,  4,  12, 5,  13, 16, 24, 17, 25,
    20, 28, 21, 29, 2,  10, 3,  11, 6,  14, 7,  15, 18, 26, 19, 27, 22, 30, 23, 31, 0,  1,  8,  9,  16, 17,
    24, 25, 2,  3,  10, 11, 18, 19, 26, 27, 4,  5,  12, 13, 20, 21, 28, 29, 6,  7,  14, 15, 22, 23, 30, 31,
    0,  1,  8,  9,  2,  3,  10, 11, 16, 17, 24, 25, 18, 19, 26, 27, 4,  5,  12, 13, 6,  7,  14, 15, 20, 21,
    28, 29, 22, 23, 30, 31, 0,  8,  1,  9,  16, 24, 17, 25, 2,  10, 3,  11, 18, 26, 19, 27, 4,  12, 5,  13,
    20, 28, 21, 29, 6,  14, 7,  15, 22, 30, 23, 31, 0,  8,  1,  9,  2,  10, 3,  11, 16, 24, 17, 25, 18, 26,
    19, 27, 4,  12, 5,  13, 6,  14, 7,  15, 20, 28, 21, 29, 22, 30, 23, 31,
};
static const uint8_t perm_4[512] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
    26, 27, 28, 29, 30, 31, 0,  16, 2,  18, 4,  20, 6,  22, 8,  24, 10, 26, 12, 28, 14, 30, 1,  17, 3,  19,
    5,  21, 7,  23, 9,  25, 11, 27, 13, 29, 15, 31, 0,  1,  8,  9,  4,  5,  12, 13, 2,  3,  10, 11, 6,  7,
    14, 15, 16, 17, 24, 25, 20, 21, 28, 29, 18, 19, 26, 27, 22, 23, 30, 31, 0,  16, 8,  24, 4,  20, 12, 28,
    2,  18, 10, 26, 6,  22, 14, 30, 1,  17, 9,  25, 5,  21, 13, 29, 3,  19, 11, 27, 7,  23, 15, 31, 0,  4,
    2,  6,  1,  5,  3,  7,  8,  12, 10, 14, 9,  13, 11, 15, 16, 20, 18, 22, 17, 21, 19, 23, 24, 28, 26, 30,
    25, 29, 27, 31, 0,  4,  2,  6,  16, 20, 18, 22, 8,  12, 10, 14, 24, 28, 26, 30, 1,  5,  3,  7,  17, 21,
    19, 23, 9,  13, 11, 15, 25, 29, 27, 31, 0,  4,  8,  12, 1,  5,  9,  13, 2,  6,  10, 14, 3,  7,  11, 15,
    16, 20, 24, 28, 17, 21, 25, 29, 18, 22, 26, 30, 19, 23, 27, 31, 0,  4,  8,  12, 16, 20, 24, 28, 2,  6,
    10, 14, 18, 22, 26, 30, 1,  5,  9,  13, 17, 21, 25, 29, 3,  7,  11, 15, 19, 23, 27, 31, 0,  1,  2,  3,
    4,  5,  6,  7,  16, 17, 18, 19, 20, 21, 22, 23, 8,  9,  10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29,
    30, 31, 0,  16, 2,  18, 4,  20, 6,  22, 1,  17, 3,  19, 5,  21, 7,  23, 8,  24, 10, 26, 12, 28, 14, 30,
    9,  25, 11, 27, 13, 29, 15, 31, 0,  1,  8,  9,  4,  5,  12, 13, 16, 17, 24, 25, 20, 21, 28, 29, 2,  3,
    10, 11, 6,  7,  14, 15, 18, 19, 26, 27, 22, 23, 30, 31, 0,  16, 8,  24, 4,  20, 12, 28, 1,  17, 9,  25,
    5,  21, 13, 29, 2,  18, 10, 26, 6,  22, 14, 30, 3,  19, 11, 27, 7,  23, 15, 31, 0,  4,  2,  6,  1,  5,
    3,  7,  16, 20, 18, 22, 17, 21, 19, 23, 8,  12, 10, 14, 9,  13, 11, 15, 24, 28, 26, 30, 25, 29, 27, 31,
    0,  4,  2,  6,  16, 20, 18, 22, 1,  5,  3,  7,  17, 21, 19, 23, 8,  12, 10, 14, 24, 28, 26, 30, 9,  13,
    11, 15, 25, 29, 27, 31, 0,  4,  8,  12, 1,  5,  9,  13, 16, 20, 24, 28, 17, 21, 25, 29, 2,  6,  10, 14,
    3,  7,  11, 15, 18, 22, 26, 30, 19, 23, 27, 31, 0,  4,  8,  12, 16, 20, 24, 28, 1,  5,  9,  13, 17, 21,
    25, 29, 2,  6,  10, 14, 18, 22, 26, 30, 3,  7,  11, 15, 19, 23, 27, 31,
};
static const uint8_t perm_0[512] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
    26, 27, 28, 29, 30, 31, 0,  2,  1,  3,  4,  6,  5,  7,  8,  10, 9,  11, 12, 14, 13, 15, 16, 18, 17, 19,
    20, 22, 21, 23, 24, 26, 25, 27, 28, 30, 29, 31, 0,  1,  2,  3,  8,  9,  10, 11, 4,  5,  6,  7,  12, 13,
    14, 15, 16, 17, 18, 19, 24, 25, 26, 27, 20, 21, 22, 23, 28, 29, 30, 31, 0,  2,  1,  3,  8,  10, 9,  11,
    4,  6,  5,  7,  12, 14, 13, 15, 16, 18, 17, 19, 24, 26, 25, 27, 20, 22, 21, 23, 28, 30, 29, 31, 0,  1,
    4,  5,  2,  3,  6,  7,  8,  9,  12, 13, 10, 11, 14, 15, 16, 17, 20, 21, 18, 19, 22, 23, 24, 25, 28, 29,
    26, 27, 30, 31, 0,  2,  4,  6,  1,  3,  5,  7,  8,  10, 12, 14, 9,  11, 13, 15, 16, 18, 20, 22, 17, 19,
    21, 23, 24, 26, 28, 30, 25, 27, 29, 31, 0,  1,  8,  9,  2,  3,  10, 11, 4,  5,  12, 13, 6,  7,  14, 15,
    16, 17, 24, 25, 18, 19, 26, 27, 20, 21, 28, 29, 22, 23, 30, 31, 0,  2,  8,  10, 1,  3,  9,  11, 4,  6,
    12, 14, 5,  7,  13, 15, 16, 18, 24, 26, 17, 19, 25, 27, 20, 22, 28, 30, 21, 23, 29, 31, 0,  1,  2,  3,
    4,  5,  6,  7,  16, 17, 18, 19, 20, 21, 22, 23, 8,  9,  10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29,
    30, 31, 0,  2,  1,  3,  4,  6,  5,  7,  16, 18, 17, 19, 20, 22, 21, 23, 8,  10, 9,  11, 12, 14, 13, 15,
    24, 26, 25, 27, 28, 30, 29, 31, 0,  1,  2,  3,  8,  9,  10, 11, 16, 17, 18, 19, 24, 25, 26, 27, 4,  5,
    6,  7,  12, 13, 14, 15, 20, 21, 22, 23, 28, 29, 30, 31, 0,  2,  1,  3,  8,  10, 9,  11, 16, 18, 17, 19,
    24, 26, 25, 27, 4,  6,  5,  7,  12, 14, 13, 15, 20, 22, 21, 23, 28, 30, 29, 31, 0,  1,  4,  5,  2,  3,
    6,  7,  16, 17, 20, 21, 18, 19, 22, 23, 8,  9,  12, 13, 10, 11, 14, 15, 24, 25, 28, 29, 26, 27, 30, 31,
    0,  2,  4,  6,  1,  3,  5,  7,  16, 18, 20, 22, 17, 19, 21, 23, 8,  10, 12, 14, 9,  11, 13, 15, 24, 26,
    28, 30, 25, 27, 29, 31, 0,  1,  8,  9,  2,  3,  10, 11, 16, 17, 24, 25, 18, 19, 26, 27, 4,  5,  12, 13,
    6,  7,  14, 15, 20, 21, 28, 29, 22, 23, 30, 31, 0,  2,  8,  10, 1,  3,  9,  11, 16, 18, 24, 26, 17, 19,
    25, 27, 4,  6,  12, 14, 5,  7,  13, 15, 20, 22, 28, 30, 21, 23, 29, 31,
};

BR_XCHG_HOT uint8_t br_hop_perm5(uint8_t z5, uint16_t p14) {
    unsigned z = perm_12[((p14 >> 7) & 96u) | (z5 & 31u)];
    z = perm_8[((p14 >> 3) & 480u) | z];
    z = perm_4[((p14 << 1) & 480u) | z];
    return perm_0[((p14 << 5) & 480u) | z];
}

static uint8_t compute_z5(uint8_t x, uint8_t y1, uint8_t a, uint8_t b, uint8_t c, uint16_t d) {
    /* Step 1: ADD mod 32 */
    uint8_t z1 = (uint8_t)((x + a) & 0x1Fu);
    /* Step 2: XOR low 4 bits with B[3:0] */
    uint8_t z2 = (uint8_t)(z1 ^ (b & 0x0Fu));
    /* Step 3: PERM5 with P[13:9] = C ^ (5x Y1), P[8:0] = D[8:0] */
    uint8_t c_xor = (uint8_t)((c & 0x1Fu) ^ (y1 ? 0x1Fu : 0x00u));
    uint16_t p14 = (uint16_t)(((uint16_t)c_xor << 9) | (d & 0x01FFu));
    return br_hop_perm5(z2, p14);
}

static uint8_t reg_bank_79(uint8_t idx79) {
    /* [0, 2, 4, ..., 78, 1, 3, 5, ..., 77] */
    if (idx79 < 40u) {
        return (uint8_t)(idx79 * 2u);
    }
    return (uint8_t)((idx79 - 40u) * 2u + 1u);
}

uint8_t br_hop_kernel_79(uint8_t x, uint8_t y1, uint8_t y2, uint8_t a, uint8_t b, uint8_t c, uint16_t d,
                         uint8_t e, uint8_t f) {
    uint8_t z = compute_z5(x, y1, a, b, c, d);
    uint8_t idx = (uint8_t)(((uint16_t)z + (uint16_t)(e & 0x7Fu) + (uint16_t)f + (uint16_t)y2) % 79u);
    return reg_bank_79(idx);
}

BR_XCHG_HOT static void static_addr_abcde(uint32_t ulap, uint8_t *a, uint8_t *b, uint8_t *c, uint16_t *d,
                                          uint8_t *e) {
    *a = (uint8_t)((ulap >> 23) & 0x1Fu);
    *b = (uint8_t)((ulap >> 19) & 0x0Fu);
    *c = addr_c5(ulap);
    *d = (uint16_t)((ulap >> 10) & 0x01FFu);
    *e = addr_e7(ulap);
}

uint8_t br_hop_page_scan(uint32_t ulap, uint32_t clkn) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(ulap, &a, &b, &c, &d, &e);
    uint8_t x = (uint8_t)((clkn >> 12) & 0x1Fu);
    return br_hop_kernel_79(x, 0u, 0u, a, b, c, d, e, 0u);
}

uint8_t br_hop_inquiry_scan(uint32_t giac_ulap, uint32_t clkn, uint8_t n_inq) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(giac_ulap, &a, &b, &c, &d, &e);
    uint8_t x = (uint8_t)(((clkn >> 12) + n_inq) & 0x1Fu);
    return br_hop_kernel_79(x, 0u, 0u, a, b, c, d, e, 0u);
}

uint8_t br_hop_page_master_tx(uint32_t paged_ulap, uint32_t clke, br_train_t train, uint8_t *out_xp) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(paged_ulap, &a, &b, &c, &d, &e);
    uint8_t clke16_12 = (uint8_t)((clke >> 12) & 0x1Fu);
    uint8_t clke4_2_0 = (uint8_t)((((clke >> 2) & 0x07u) << 1) | (clke & 0x01u));
    uint8_t k_off = (train == BR_TRAIN_A) ? 24u : 8u;
    uint8_t inner = (uint8_t)((clke4_2_0 + 32u - (clke16_12 & 0x0Fu)) & 0x0Fu);
    uint8_t xp = (uint8_t)((clke16_12 + k_off + inner) & 0x1Fu);
    if (out_xp) {
        *out_xp = xp;
    }
    return br_hop_kernel_79(xp, 0u, 0u, a, b, c, d, e, 0u);
}

uint8_t br_hop_page_master_rx_from_xp(uint32_t paged_ulap, uint8_t xp_tx) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(paged_ulap, &a, &b, &c, &d, &e);
    return br_hop_kernel_79((uint8_t)(xp_tx & 0x1Fu), 1u, 32u, a, b, c, d, e, 0u);
}

uint8_t br_hop_train_chan_tx(uint32_t ulap, uint32_t clk_est, br_train_t train, uint8_t idx16,
                             uint8_t *out_x) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(ulap, &a, &b, &c, &d, &e);
    uint8_t clk16_12 = (uint8_t)((clk_est >> 12) & 0x1Fu);
    uint8_t k_off = (train == BR_TRAIN_A) ? 24u : 8u;
    uint8_t x = (uint8_t)((clk16_12 + k_off + (idx16 & 0x0Fu)) & 0x1Fu);
    if (out_x) {
        *out_x = x;
    }
    return br_hop_kernel_79(x, 0u, 0u, a, b, c, d, e, 0u);
}

uint8_t br_hop_train_chan_rx(uint32_t ulap, uint8_t x_tx) {
    return br_hop_page_master_rx_from_xp(ulap, x_tx);
}

uint8_t br_hop_master_page_rsp_tx(uint32_t paged_ulap, uint32_t clke_frozen, uint8_t n_prm,
                                  uint8_t *out_xprm) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(paged_ulap, &a, &b, &c, &d, &e);
    /* Core Spec Table 2.2: X_prm = (CLKE*_16-12 + k_offset + (CLKE*_4-2,0 - CLKE*_16-12) mod 16 + N_prm)
     * mod 32. Wait: let's double check X_prm vs X_prs! In Slave Page Response, Slave uses X_prs =
     * (CLKN*_16-12 + N_prs) mod 32! And Master Page Response MUST land on the SAME frequency as Slave Page
     * Response! Look: when Slave received Master's ID on X_p = CLKN*_16-12, Master froze CLKE* such that
     * X_prm(N_prm=0) == X_p(of the matched ID) + 1 (since N increments by 1 before FHS)!
     * Specifically, if Master stores `xp_matched` (which equals Slave's `CLKN*_16-12`), then
     * `X_prm = (xp_matched + n_prm) & 0x1Fu` matches `X_prs = (CLKN*_16-12 + n_prs) & 0x1Fu` identically! */
    uint8_t xprm = (uint8_t)(((clke_frozen & 0x1Fu) + n_prm) & 0x1Fu);
    if (out_xprm) {
        *out_xprm = xprm;
    }
    return br_hop_kernel_79(xprm, 0u, 0u, a, b, c, d, e, 0u);
}

uint8_t br_hop_master_page_rsp_rx(uint32_t paged_ulap, uint32_t clke_frozen, uint8_t n_prm) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(paged_ulap, &a, &b, &c, &d, &e);
    uint8_t xprm = (uint8_t)(((clke_frozen & 0x1Fu) + n_prm) & 0x1Fu);
    return br_hop_kernel_79(xprm, 1u, 32u, a, b, c, d, e, 0u);
}

uint8_t br_hop_slave_page_rsp(uint32_t slave_ulap, uint32_t clkn_frozen, uint8_t n_prs) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(slave_ulap, &a, &b, &c, &d, &e);
    uint8_t y1 = (uint8_t)((clkn_frozen >> 1) & 1u);
    uint8_t xprs = (uint8_t)((((clkn_frozen >> 12) & 0x1Fu) + n_prs) & 0x1Fu);
    return br_hop_kernel_79(xprs, y1, (uint8_t)(32u * y1), a, b, c, d, e, 0u);
}

uint8_t br_hop_inquiry_rsp(uint32_t giac_ulap, uint32_t clkn_frozen, uint8_t n_ir, uint8_t *out_xir) {
    uint8_t a, b, c, e;
    uint16_t d;
    static_addr_abcde(giac_ulap, &a, &b, &c, &d, &e);
    uint8_t xir = (uint8_t)((((clkn_frozen >> 12) & 0x1Fu) + n_ir) & 0x1Fu);
    if (out_xir) {
        *out_xir = xir;
    }
    return br_hop_kernel_79(xir, 1u, 32u, a, b, c, d, e, 0u);
}

static void conn_params_from_clk(uint32_t master_ulap, uint32_t clk, uint8_t *x, uint8_t *y1, uint8_t *y2,
                                 uint8_t *a, uint8_t *b, uint8_t *c, uint16_t *d, uint8_t *e) {
    *x = (uint8_t)((clk >> 2) & 0x1Fu);
    *y1 = (uint8_t)((clk >> 1) & 0x01u);
    *y2 = (uint8_t)(32u * (*y1));
    *a = (uint8_t)(((master_ulap >> 23) & 0x1Fu) ^ ((clk >> 21) & 0x1Fu));
    *b = (uint8_t)((master_ulap >> 19) & 0x0Fu);
    *c = (uint8_t)(addr_c5(master_ulap) ^ ((clk >> 16) & 0x1Fu));
    *d = (uint16_t)(((master_ulap >> 10) & 0x01FFu) ^ ((clk >> 7) & 0x01FFu));
    *e = addr_e7(master_ulap);
}

/* Both hop banks reduce the same permutation plus clock and address
 * contribution, modulo the number of frequencies in that bank. */
BR_XCHG_HOT static uint32_t connection_index(uint32_t master_ulap, uint32_t clk) {
    uint8_t x, y1, y2, a, b, c, e;
    uint16_t d;
    conn_params_from_clk(master_ulap, clk, &x, &y1, &y2, &a, &b, &c, &d, &e);
    return compute_z5(x, y1, a, b, c, d) + e + y2 + 16u * ((clk >> 7) & 0x1fffffu);
}

uint8_t br_hop_connection_79(uint32_t master_ulap, uint32_t clk) {
    return reg_bank_79(connection_index(master_ulap, clk) % 79u);
}

bool br_afh_init(br_afh_state_t *afh, const uint8_t chan_map[10]) {
    memset(afh, 0, sizeof(*afh));
    memcpy(afh->map, chan_map, 10);
    afh->map[9] &= 0x7Fu; /* Only 79 channels (0..78) exist in BR */

    uint8_t n = 0;
    for (uint8_t ch = 0; ch < 79u; ch += 2u) {
        if ((afh->map[ch >> 3] >> (ch & 7u)) & 1u) {
            afh->bank[n++] = ch;
        }
    }
    for (uint8_t ch = 1; ch < 79u; ch += 2u) {
        if ((afh->map[ch >> 3] >> (ch & 7u)) & 1u) {
            afh->bank[n++] = ch;
        }
    }
    if (n < 20u) {
        afh->enabled = false;
        return false;
    }
    afh->num_used = n;
    afh->enabled = true;
    return true;
}

BR_XCHG_HOT uint8_t br_hop_connection(uint32_t master_ulap, uint32_t clk, br_afh_state_t *afh) {
    if (!afh || !afh->enabled)
        return br_hop_connection_79(master_ulap, clk);

    /* The peripheral replies on its central's channel. Only a central
     * transmission updates the diagnostic state. */
    bool reply = (clk & 2u) != 0;
    uint32_t index = connection_index(master_ulap, reply ? clk & ~3u : clk);
    uint8_t channel = reg_bank_79(index % 79u);
    bool remap = !(afh->map[channel >> 3] & (1u << (channel & 7u)));
    if (remap)
        channel = afh->bank[index % afh->num_used];
    if (!reply) {
        afh->last_master_ch = channel;
        afh->last_was_remapped = remap;
    }
    return channel;
}

void br_derive_c6_bdaddr(const uint8_t seed_mac[6], uint8_t rxd_len_target, uint8_t out_bdaddr[6]) {
    uint8_t rxd = (rxd_len_target >= 40u && rxd_len_target <= 60u) ? rxd_len_target : 46u;
    uint32_t base_lap = (uint32_t)seed_mac[0] | ((uint32_t)seed_mac[1] << 8) | ((uint32_t)seed_mac[2] << 16);
    /* Avoid reserved Inquiry LAP range 0x9E8B00..0x9E8B3F */
    uint8_t uap = (uint8_t)(seed_mac[3] ^ 0x5Au);
    /* Locally-administered non-multicast NAP */
    uint16_t nap = (uint16_t)(((uint16_t)seed_mac[4] | ((uint16_t)seed_mac[5] << 8) | 0x0200u) & 0xFEFFu);

    for (uint32_t salt = 0; salt < 64u; salt++) {
        uint32_t lap = (base_lap ^ (salt * 0x040001u)) & 0xFFC03Fu;
        lap |= ((uint32_t)rxd << 6);
        if ((lap & 0xFFFFC0u) == 0x9E8B00u) {
            lap ^= 0x100000u;
        }
        uint64_t sw = br_syncword_from_lap(lap);
        uint32_t aa = (uint32_t)(sw & 0xFFFFFFFFULL);
        if (br_access_addr_quality_ok(aa)) {
            br_parts_to_bdaddr(lap, uap, nap, out_bdaddr);
            return;
        }
    }
    /* Guaranteed fallback LAP=0x954B80 (rxd=46, AA=0x51ED565C) */
    uint32_t fallback_lap = (0x954B80u & 0xFFC03Fu) | ((uint32_t)rxd << 6);
    br_parts_to_bdaddr(fallback_lap, uap, nap, out_bdaddr);
}
