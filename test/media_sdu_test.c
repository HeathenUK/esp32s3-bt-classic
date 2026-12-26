/* SPDX-License-Identifier: MIT */
/* The peer MTU can exceed the local receive MTU. Check that filled outgoing SDUs still fit the negotiated
 * limit. */
#include "br_l2cap_avdtp.h"
#include "br_rate.h"
#include <stdio.h>
#include <string.h>

static uint16_t joint_bytes(unsigned bp) {
    return (uint16_t)(4u + 8u + (8u + 16u * bp + 7u) / 8u);
}
static unsigned sent, last_size;
static bool send_pdu(void *ctx, const uint8_t *d, uint16_t n) {
    (void)ctx;
    (void)d;
    sent++;
    last_size = n;
    return true;
}

int main(void) {
    static br_upper_t u;
    br_upper_ops_t ops;
    memset(&ops, 0, sizeof ops);
    ops.send_l2cap_pdu = send_pdu;
    br_upper_init(&u, &ops, 35, true);
    br_l2cap_chan_t *c = &u.chans[0];
    memset(c, 0, sizeof *c);
    c->state = BR_CHAN_OPEN;
    c->role = BR_CHAN_ROLE_AVDTP_MEDIA;
    c->local_cid = c->remote_cid = 0x0041;
    u.avdtp_streaming = true;
    static uint8_t sdu[736]; /* the media SDU capacity of the sdufill build (S3BT_MEDIA_SDU_BYTES 736) */
    int fails = 0;
    static const uint16_t mtus[] = {335, 672, 679, 895};
    for (unsigned i = 0; i < 4; i++)
        for (unsigned bp = 2; bp <= 53; bp++) {
            c->remote_mtu = mtus[i];
            uint16_t mtu =
                mtus[i] < sizeof sdu - 4u ? mtus[i] : (uint16_t)(sizeof sdu - 4u); /* as ready_media */
            uint8_t k, m;
            if (!br_rate_packing_pref(joint_bytes(bp), 183, mtu, 5, 15, true, &k, &m))
                continue;
            unsigned before = sent;
            bool ok = br_upper_send_media_inplace(&u, sdu, (uint16_t)(k * joint_bytes(bp)), k, 128);
            if (!ok || sent != before + 1 || last_size != 4u + 13u + k * joint_bytes(bp)) {
                printf("FAIL mtu %u bp %u: %u frames (%u B) refused\n", mtus[i], bp, k,
                       13u + k * joint_bytes(bp));
                fails++;
            }
        }
    /* Larger than the peer's MTU is still refused. */
    c->remote_mtu = 679;
    if (br_upper_send_media_inplace(&u, sdu, 9 * joint_bytes(35), 9, 128)) {
        printf("FAIL: 760 B over MTU 679 sent\n");
        fails++;
    }
    printf("%s\n", fails ? "FAILED" : "all passed");
    return fails != 0;
}
