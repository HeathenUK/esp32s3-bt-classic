/* SPDX-License-Identifier: MIT */
/* Host regression test for fast AFH classification. */
#include "media_map.h"
#include <assert.h>
#include <stdio.h>

static int used(const afh_report_t *r) {
    int n = 0;
    for (int i = 0; i < 79; ++i)
        n += (r->map[i / 8] >> (i % 8)) & 1;
    return n;
}
static void fill(afh_report_t *r, unsigned n, unsigned samples) {
    memset(r, 0, sizeof(*r));
    for (unsigned ch = 0; ch < n; ch++) {
        r->map[ch / 8] |= 1u << (ch % 8);
        r->channels[ch] = (channel_sample_t){samples, samples * 3 / 4};
    }
}
int main(void) {
    unsigned probe = 0;
    afh_report_t r;
    fill(&r, 64, 16);
    assert(!refine_media_map(&r, &probe));
    r.channels[21].heard = 0;
    assert(!refine_media_map(&r, &probe)); /* a single noisy observation */
    for (unsigned i = 19; i <= 23; ++i)
        r.channels[i].heard = 2;
    assert(refine_media_map(&r, &probe));
    assert(used(&r) == 59 && probe == 0);
    fill(&r, 64, 64);
    r.channels[21].heard = 0;
    assert(refine_media_map(&r, &probe));
    assert(!(r.map[2] & 32) && used(&r) == 64 && probe != 0);
    fill(&r, 20, 52);
    for (unsigned i = 1; i < 8; ++i)
        r.channels[i].heard = 0;
    assert(refine_media_map(&r, &probe) && used(&r) == 20);
    assert((r.map[2] & 48) == 48); /* extend the good edge to channels 20, 21 */
    fill(&r, 20, 52);
    r.channels[11].heard = 1;
    assert(refine_media_map(&r, &probe) && used(&r) == 20);
    assert(!(r.map[1] & 8) && (r.map[2] & 16));
    fill(&r, 20, 52);
    r.channels[11].heard = 1;
    r.channels[18].heard = r.channels[19].heard = 22;
    assert(!refine_media_map(&r, &probe) && used(&r) == 20); /* no useful neighbour */
    fill(&r, 79, 14);
    for (int i = 0; i < 79; ++i)
        r.channels[i].heard = 5;
    assert(!refine_media_map(&r, &probe)); /* evenly poor */
    fill(&r, 79, 14);
    for (int i = 0; i < 79; ++i)
        r.channels[i].heard = 0;
    assert(!refine_media_map(&r, &probe));
    fill(&r, 24, 180);
    r.channels[5].heard = 90;                   /* 50% versus nearly 75% */
    r.channels[6].heard = 114;                  /* 63%, within 15 points */
    r.channels[7] = (channel_sample_t){60, 30}; /* too few */
    probe = 0;
    assert(refine_media_map(&r, &probe));
    assert(!(r.map[0] & 32) && (r.map[0] & 192) == 192 && used(&r) == 24);
    fill(&r, 20, 220);
    r.channels[9].heard = 110;
    probe = 0;
    assert(refine_media_map(&r, &probe) && used(&r) == 20);
    assert(!(r.map[1] & 2) && (r.map[4] & 32));
    /* Reversing the band exercises extension towards channel zero. */
    memset(&r, 0, sizeof(r));
    for (unsigned ch = 59; ch < 79; ch++) {
        r.map[ch / 8] |= 1u << (ch % 8);
        r.channels[ch] = (channel_sample_t){52, ch >= 72 ? 0 : 41};
    }
    assert(refine_media_map(&r, &probe) && used(&r) == 20);
    assert((r.map[7] & 6) == 6 && !(r.map[9] & 128));
    /* A sloping spectrum and the same spectrum reversed. The preferred
     * channels must follow the receiver, independent of board position. */
    for (unsigned reverse = 0; reverse < 2; reverse++) {
        fill(&r, 79, 100);
        for (unsigned i = 0; i < 79; i++)
            r.channels[i].heard = reverse ? i : 78 - i;
        assert(afh_setup_channels(r.channels, r.map) == 24 && used(&r) == 24);
        assert((r.map[0] & 1u) == !reverse);
        assert(((r.map[9] >> 6) & 1u) == reverse);
    }
    fill(&r, 79, 20);
    assert(afh_setup_channels(r.channels, r.map) == 79 && used(&r) == 79);
    fill(&r, 79, 3);
    for (unsigned i = 0; i < 38; i++)
        r.channels[i].heard = 0;
    assert(afh_setup_channels(r.channels, r.map) == 79 && used(&r) == 79);
    fill(&r, 79, 100);
    for (unsigned i = 40; i < 79; i++)
        r.channels[i].heard = 5;
    unsigned n = afh_setup_channels(r.channels, r.map);
    assert(n >= 38 && n <= 42 && used(&r) == (int)n);
    uint8_t good[10], empty[10] = {0};
    fill(&r, 20, 52);
    assert(!afh_learn_window(&r, good));
    fill(&r, 20, 210);
    r.channels[8].heard = 15;
    assert(afh_learn_window(&r, good) && afh_changes(good, empty) == 19 && !(good[1] & 1u));
    fill(&r, 79, 100);
    for (unsigned i = 0; i < 79; ++i)
        r.channels[i].heard = i;
    assert(afh_rank_setup(r.channels, r.map, good) == 24 && used(&r) == 24);
    assert(r.map[0] == 0 && (r.map[9] & 64u)); /* stale prior cannot revive weak channels */
    /* Channel 54 just missed the best 24. A good history should displace
     * channel 55 without disturbing the strongest channels. */
    assert(!(r.map[6] & 64u) && (r.map[6] & 128u));
    good[6] |= 64u;
    assert(afh_rank_setup(r.channels, r.map, good) == 24 && used(&r) == 24);
    assert((r.map[6] & 64u) && !(r.map[6] & 128u) && (r.map[9] & 64u));
    fill(&r, 79, 100);
    assert(afh_rank_setup(r.channels, r.map, good) == 79 && used(&r) == 79);
    for (unsigned i = 0; i < 79; ++i)
        r.channels[i].heard = 30;
    assert(afh_learn_window(&r, good) && !afh_changes(good, empty));
    puts("Media AFH classification passed");
}
