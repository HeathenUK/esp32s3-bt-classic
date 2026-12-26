/* SPDX-License-Identifier: MIT */
#include "s3bt_identity.h"
#include "br_air.h"

/* Changing the v1 mapping invalidates existing bonds. */
#define IDENTITY_NAMESPACE 0x3a82d699u

bool s3bt_identity(const uint8_t mac[6], uint8_t out[6]) {
    // After reserving the local/unicast flags and 16 sync bits we have 30
    // bits. Carry ALL 24 device bits, even when two boards are neighbours
    // in the same manufacturer's range. The odd multiplier permutes the
    // 30-bit space before we combine the manufacturer and device portions.
    uint32_t oui = (uint32_t)mac[0] << 16 | (uint32_t)mac[1] << 8 | mac[2];
    uint32_t unit = (uint32_t)mac[4] << 16 | (uint32_t)mac[5] << 8 | mac[3];
    uint32_t id = (oui * 0x9e3779b1u ^ unit ^ IDENTITY_NAMESPACE) & 0x3fffffffu;

    // The ROM consumes sync[47:32] as an LE header. Prefer ADV_IND with
    // length 37. sync[47:34] = LAP[13:0]. Only two parity bits remain to
    // solve. Try the four values of LAP[15:14] using the sync word encoder.
    const uint16_t header = 0x2500;
    for (unsigned i = 0; i < 4; ++i) {
        uint32_t lap = (id & 255u) << 16 | i << 14 | (header >> 2);
        if ((uint16_t)(br_syncword_from_lap(lap) >> 32) != header)
            continue;
        out[0] = (uint8_t)((id >> 24) << 2) | 2;
        out[1] = (uint8_t)(id >> 16);
        out[2] = (uint8_t)(id >> 8);
        out[3] = (uint8_t)(lap >> 16);
        out[4] = (uint8_t)(lap >> 8);
        out[5] = (uint8_t)lap;
        return true;
    }
    return false;
}
