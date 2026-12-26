/* SPDX-License-Identifier: MIT */
/* Every shortcut acceptance must agree with the normal zero-slip path,
 * including damaged headers. Other packets require a full decode. */
#include "br_air.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned accepted;
static void compare(uint64_t sw, uint8_t uap, uint8_t seed, uint16_t words[4], bool required) {
    br_pkt_hdr_t fast;
    bool ok = br_air_empty_reply(uap, seed, words, &fast);
    assert(ok || !required);
    if (!ok)
        return;
    uint8_t capture[39] = {0};
    for (unsigned i = 0; i < 4; ++i)
        capture[i] = sw >> (32 + 8 * i);
    for (unsigned i = 0; i < 8; ++i)
        capture[4 + i] = words[i / 2] >> (8 * (i % 2));
    br_rx_decoded_t ref;
    assert(br_air_decode_capture(sw, uap, seed, false, NULL, NULL, capture, sizeof capture, &ref));
    assert(ref.hec_ok && ref.crc_ok && ref.bit_slip == 0 && !ref.body_len);
    assert(br_pkt_hdr_pack10(&ref.hdr) == br_pkt_hdr_pack10(&fast));
    assert(fast.type == BR_PKT_NULL || fast.type == BR_PKT_POLL);
    ++accepted;
}

int main(void) {
    for (unsigned seed = 64; seed < 128; ++seed) {
        uint64_t sw = br_syncword_from_lap(345678u * seed & 0xffffffu);
        uint8_t uap = seed * 31;
        for (unsigned bits = 0; bits < 1024; ++bits) {
            br_pkt_hdr_t hdr;
            br_pkt_hdr_unpack10(bits, &hdr);
            uint8_t raw[8];
            uint16_t words[4];
            br_air_tx_prefix(sw, uap, seed, &hdr, raw);
            for (unsigned i = 0; i < 4; ++i)
                words[i] = raw[i * 2] | raw[i * 2 + 1] << 8;
            bool empty = hdr.type == BR_PKT_NULL || hdr.type == BR_PKT_POLL;
            compare(sw, uap, seed, words, empty);
            if (!empty)
                continue;
            for (unsigned b = 4; b < 58; ++b) {
                words[b / 16] ^= 1u << (b % 16);
                compare(sw, uap, seed, words, true);
                words[b / 16] ^= 1u << (b % 16);
            }
            compare(sw, uap ^ 1u, seed, words, false);
            for (unsigned b = 4; b < 58; b += 3) {
                words[b / 16] ^= 1u << (b % 16);
                unsigned old = accepted;
                compare(sw, uap, seed, words, b < 40);
                if (b >= 40)
                    assert(old == accepted);
            }
        }
    }
    printf("Empty replies matched %u reference decodes\n", accepted);
}
