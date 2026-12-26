/* SPDX-License-Identifier: MIT */
/* Host test for the initiator's start (host/br_l2cap_avdtp.cpp, br_upper_start_initiator): the SDP query and
 * the AVDTP signalling channel are asked for together, so a reconnect's AVDTP DISCOVER .. START does not wait
 * for the SDP round first; a second start asks for neither again. */
#include "br_l2cap_avdtp.h"
#include <stdio.h>
#include <string.h>

static unsigned conn_sdp, conn_avdtp, other;
static bool send_pdu(void *ctx, const uint8_t *d, uint16_t n) {
    (void)ctx;
    /* basic L2CAP header (length, channel), then on the signalling channel: code, identifier, length, data */
    if (n >= 12 && d[2] == 0x01 && d[3] == 0x00 && d[4] == 0x02) {
        const unsigned psm = d[8] | d[9] << 8;
        if (psm == BR_L2CAP_PSM_SDP)
            conn_sdp++;
        else if (psm == BR_L2CAP_PSM_AVDTP)
            conn_avdtp++;
        else
            other++;
    } else
        other++;
    return true;
}

int main(void) {
    static br_upper_t u;
    br_upper_ops_t ops;
    memset(&ops, 0, sizeof ops);
    ops.send_l2cap_pdu = send_pdu;
    br_upper_init(&u, &ops, 35, true);
    br_upper_start_initiator(&u);
    int fails = 0;
    if (conn_sdp != 1 || conn_avdtp != 1 || other) {
        printf("FAIL: first start asked SDP %u, AVDTP %u, other %u (want 1, 1, 0)\n", conn_sdp, conn_avdtp,
               other);
        fails++;
    }
    br_upper_start_initiator(&u);
    if (conn_sdp != 1 || conn_avdtp != 1 || other) {
        printf("FAIL: a second start asked again: SDP %u, AVDTP %u, other %u\n", conn_sdp, conn_avdtp, other);
        fails++;
    }
    printf(fails ? "initiator_test: FAILED\n"
                 : "initiator_test: SDP and AVDTP signalling asked together, once\n");
    return fails != 0;
}
