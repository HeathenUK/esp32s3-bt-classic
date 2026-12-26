/* SPDX-License-Identifier: MIT */
/* Compare the exchange RAM writer against the normal descriptor builder. */
#include "br_air.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t rnd = 23475;
static uint32_t next(void) {
    return rnd = rnd * 1664525u + 1013904223u;
}

int main(void) {
    _Alignas(4) uint8_t body[188], stream[188], memory[208];
    uint8_t head[8];
    br_pkt_hdr_t h = {.lt_addr = 1, .type = BR_PKT_DH3, .flow = 1};
    /* Independent reflected bit-at-a-time reference, including odd tails. */
    for (unsigned i = 0; i < sizeof body; ++i)
        body[i] = next() >> 24;
    for (unsigned off = 0; off < 4; ++off) {
        uint8_t uap = next() >> 24;
        uint16_t check = 0;
        for (unsigned b = 0; b < 8; ++b)
            check |= ((uap >> b) & 1u) << (15 - b);
        for (unsigned n = 0; n <= sizeof body - off; ++n) {
            assert(br_crc16_compute(body + off, n, uap) == check);
            if (n + off == sizeof body)
                break;
            check ^= body[off + n];
            for (unsigned b = 0; b < 8; ++b)
                check = (check >> 1) ^ ((check & 1u) ? 0x8408u : 0);
        }
    }
    unsigned tests = 0;
    for (unsigned len = 2; len <= 185; ++len) {
        for (unsigned i = 0; i < len; ++i)
            body[i] = next() >> 24;
        uint8_t uap = next() >> 24;
        uint64_t sw = (uint64_t)next() << 32;
        sw |= next();
        uint16_t crc = br_crc16_compute(body, len, uap);
        for (unsigned seed = 64; seed < 128; ++seed) {
            for (unsigned i = 0; i < len + 2; ++i)
                stream[i] = next() >> 24;
            for (unsigned flags = 0; flags < 4; ++flags) {
                h.arqn = flags & 1u;
                h.seqn = flags >> 1;
                br_radio_tx_req_t ref;
                assert(br_air_build_packet_tx(sw, uap, seed, &h, body, len, br_cipher_prewhitened, stream, 0,
                                              0, BR_TX_MODE_IN_PAYLOAD, &ref));
                memset(head, 0xa5, sizeof head);
                memset(memory, 0xa5, sizeof memory);
                unsigned bytes =
                    br_air_write_media(sw, uap, seed, &h, body, len, crc, stream, head, memory + 4);
                assert(bytes == ref.tx_len && !memcmp(head, ref.tx_payload, 6));
                assert(!memcmp(memory + 4, ref.tx_payload + 6, bytes - 6));
                assert(head[6] == 0xa5 && head[7] == 0xa5 && memory[3] == 0xa5);
                for (unsigned i = bytes - 2; i < sizeof memory; ++i)
                    assert(memory[i] == 0xa5);
                ++tests;
            }
        }
    }
    memset(head, 0, sizeof head);
    memset(memory, 0, sizeof memory);
    for (unsigned i = 0; i < 6; ++i) {
        h.type = i == 5 ? BR_PKT_DH1 : BR_PKT_DH3;
        assert(!br_air_write_media(1, 2, 75, &h, body + (i == 0),
                                   i == 1   ? 186
                                   : i == 2 ? 1
                                            : 90,
                                   0, stream + (i == 3), head, memory + (i == 4)));
    }
    assert(!head[0] && !memory[0] && !memory[1]);
    printf("Media writer matched %u reference packets\n", tests);
}
