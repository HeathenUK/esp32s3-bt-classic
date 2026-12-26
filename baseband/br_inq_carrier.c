/* SPDX-License-Identifier: MIT */
#include "br_inq_carrier.h"

#include <string.h>

#define POLY 0x00065Bu /* x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1 */

/* One LE CRC step: data bit in, register as the modem keeps it (sent from bit 23). */
static uint32_t step(uint32_t reg, unsigned bit) {
    const unsigned top = (reg >> 23) & 1u;
    reg = (reg << 1) & 0x00FFFFFFu;
    return top != bit ? reg ^ POLY : reg;
}

/* The inverse of step: the register before a step that left reg after taking bit. */
static uint32_t unstep(uint32_t reg, unsigned bit) {
    const unsigned applied = reg & 1u; /* the shift clears bit 0, the polynomial sets it */
    if (applied)
        reg ^= POLY;
    return (reg >> 1) | ((uint32_t)(bit ^ applied) << 23);
}

static uint32_t forward(uint32_t reg, const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; i++)
        for (unsigned b = 0; b < 8u; b++)
            reg = step(reg, (p[i] >> b) & 1u);
    return reg;
}

static uint32_t backward(uint32_t reg, const uint8_t *p, size_t n) {
    for (size_t i = n; i-- > 0u;)
        for (unsigned b = 8u; b-- > 0u;)
            reg = unstep(reg, p[i] >> b & 1u);
    return reg;
}

int br_inq_carrier_solve(uint64_t sw_air, const uint8_t adv_addr[6], uint8_t *data, size_t len) {
    if (len < BR_INQ_SOLVED_BYTES || len > 31u)
        return -1;
    uint8_t *id = data + len - 6u, *free3 = id - 3u;

    /* Six ID bytes: four more preamble bits (the alternation goes on), the preamble, sync bits 0..39. */
    const uint8_t pre = (sw_air & 1u) ? 0x05u : 0x0Au;
    id[0] = (uint8_t)(pre | pre << 4);
    for (unsigned i = 0; i < 5u; i++)
        id[1u + i] = (uint8_t)(sw_air >> (8u * i));

    /* The CRC is sent register bit 23 first: that bit must be sync bit 40. */
    uint32_t wanted = 0;
    for (unsigned i = 0; i < 24u; i++)
        wanted |= (uint32_t)((sw_air >> (40u + i)) & 1u) << (23u - i);

    /* a: the register before the three free bytes; b: the register they must leave. */
    const uint8_t head[2] = {(uint8_t)BR_INQ_ADV_HEADER, (uint8_t)(6u + len)};
    uint32_t a = forward(BR_INQ_CRC_PRESET, head, 2);
    a = forward(a, adv_addr, 6);
    a = forward(a, data, (size_t)(free3 - data));
    const uint32_t b = backward(wanted, id, 6);

    /* A data bit enters by flipping the register's top bit before a zero-data step, so 24 data bits d after
     * register a end as 24 zero steps after a ^ D, D holding data bit i at register bit 23 - i. The 24 zero
     * steps are invertible: D = a ^ (b taken back over three zero bytes). */
    static const uint8_t zero[3];
    const uint32_t d = a ^ backward(b, zero, 3);
    for (unsigned i = 0; i < 3u; i++) {
        uint8_t v = 0;
        for (unsigned k = 0; k < 8u; k++)
            v |= (uint8_t)(((d >> (23u - (8u * i + k))) & 1u) << k);
        free3[i] = v;
    }
    return 0;
}

size_t br_inq_carrier_build(uint64_t sw_air, const uint8_t adv_addr[6], const char *name,
                            uint8_t out[BR_INQ_ADV_DATA_LEN]) {
    const size_t room =
        BR_INQ_ADV_DATA_LEN - 2u - (2u + BR_INQ_SOLVED_BYTES); /* name AD header + manufacturer AD */
    size_t n = name ? strlen(name) : 0u, pos = 0;
    if (n > room)
        n = room;
    if (n) {
        out[pos++] = (uint8_t)(n + 1u);
        out[pos++] = 0x09; /* complete local name */
        memcpy(out + pos, name, n);
        pos += n;
    }
    out[pos] = (uint8_t)(BR_INQ_ADV_DATA_LEN - pos - 1u);
    out[pos + 1u] = 0xff; /* manufacturer specific: padding, then the solved bytes */
    memset(out + pos + 2u, 0xff, BR_INQ_ADV_DATA_LEN - pos - 2u);
    br_inq_carrier_solve(sw_air, adv_addr, out, BR_INQ_ADV_DATA_LEN);
    return BR_INQ_ADV_DATA_LEN;
}
