/* SPDX-License-Identifier: MIT */
/* The slot arithmetic of a media exchange: how wide the central's packet is, what the controller is asked to
 * reserve for it, where the peripheral's reply falls and how long the media cadence must be, for 1-, 3- and
 * (Kconfig S3BT_MEDIA_DH5) 5-slot packets. Plain functions so the host test checks the numbers radio.c uses.
 *
 * Units: the controller's clock counts half-slots of 312.5 us (CLK); a slot is two. A central packet starts
 * on an even slot (CLK[1:0] = 0) and may span 1, 3 or 5 slots; the reply starts on the slot after it (CLK[1]
 * = 1). Reservation lengths are in the controller's half-microseconds. */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "br_proto.h"

enum {
    MS_ONE_SLOT = 2,    /* half-slots a 1-slot packet takes */
    MS_THREE_SLOTS = 6, /* ... a DH3 */
    MS_FIVE_SLOTS = 10, /* ... a DH5 */
};

/* The TX reservation of a 3-slot exchange (half-us): the longest DH3 request (204 raw bytes, 1712 us from the
 * BLE preamble to its CRC) plus 63 us. A DH5 adds the 51 more raw bytes of the longest DH5 request (255) at
 * 16 half-us a byte, keeping the same 63 us. */
#define MS_TX_RESERVE_ONE 1000u
#define MS_TX_RESERVE_DH3 3550u
#define MS_TX_RESERVE_DH5 (MS_TX_RESERVE_DH3 + 16u * (BR_RAW_DH5_BYTES - BR_MAX_DH3_BYTES))
/* A granted TX event longer than this was booked for a DH5 (between the DH3 and DH5 reservations). */
#define MS_DH5_GRANT_ABOVE 4000u
/* The shortest media cadence with 5-slot packets (half-slots). Twelve would leave none of the reply window
 * (1700 half-us from the reply slot) before the next exchange's TX event: the DH5 and its reply fill the six
 * slots. Sixteen (5 ms, a cadence already in use with DH3) keeps the window whole; at the stream rates of
 * interest DH5 at 16 is as loaded as DH3 at 12 (see the host test) with a quarter fewer exchanges. */
#define MS_DH5_MIN_INTERVAL 16u

static inline unsigned ms_tx_reserve(unsigned width) {
    return width == MS_FIVE_SLOTS    ? MS_TX_RESERVE_DH5
           : width == MS_THREE_SLOTS ? MS_TX_RESERVE_DH3
                                     : MS_TX_RESERVE_ONE;
}

/* The width the controller granted a TX event (its reservation length): what prog may send in it. */
static inline unsigned ms_grant_width(uint32_t granted_half_us, bool dh5) {
    if (dh5 && granted_half_us > MS_DH5_GRANT_ABOVE)
        return MS_FIVE_SLOTS;
    return granted_half_us > 3000u ? MS_THREE_SLOTS : MS_ONE_SLOT;
}

/* A short packet (POLL, control) in a wide grant starts in the grant's last central slot, so the reply slot
 * stays where the wide packet's would be. */
static inline unsigned ms_short_shift(unsigned grant_width, bool wide) {
    return grant_width > MS_ONE_SLOT && !wide ? grant_width - MS_ONE_SLOT : 0u;
}

/* The clock of the reply to a central packet sent at tx_clk in an exchange of this width. */
static inline uint32_t ms_reply_clock(uint32_t tx_clk, unsigned width) {
    return (tx_clk + width) & 0x0fffffffu;
}

/* The media cadence for an exchange width, given the tuned one. */
static inline unsigned ms_media_interval(unsigned width, unsigned tuned) {
    return width == MS_FIVE_SLOTS && tuned < MS_DH5_MIN_INTERVAL ? MS_DH5_MIN_INTERVAL : tuned;
}

/* The media payload a packet of this width carries, given the DH3 one. */
static inline unsigned ms_media_cap(unsigned width, unsigned dh3_cap) {
    return width == MS_FIVE_SLOTS ? BR_RAW_DH5_BYTES : width == MS_THREE_SLOTS ? dh3_cap : BR_MAX_DH1_BYTES;
}

/* Air timing of an in-payload request of tx_len raw bytes (br_air_build_packet_tx_crc, br_air_write_media):
 * the BLE packet starts 60 us before the Classic packet (its preamble then the sync word's first bit at +4
 * us) and ends after 56 us of BLE preamble, access address and header, the raw bytes, and the 24-bit BLE CRC.
 * Returned: the end, in us after the Classic packet's start (its slot boundary). */
static inline unsigned ms_request_end_us(unsigned tx_len) {
    return 8u * tx_len + 20u;
}
/* The Classic packet alone: 72-bit access code, 54-bit header, then payload header, payload and CRC. */
static inline unsigned ms_classic_end_us(unsigned payload_header, unsigned payload) {
    return 72u + 54u + 8u * (payload_header + payload + 2u);
}
/* The raw bytes of an in-payload request carrying a DH3/DH5 with this payload. */
static inline unsigned ms_request_bytes(unsigned payload) {
    return 9u + (58u + 8u * (2u + payload + 2u) + 7u) / 8u;
}
