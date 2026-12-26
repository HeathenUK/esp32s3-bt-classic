/* SPDX-License-Identifier: MIT */
/* PCM regression across queue depth changes, dropouts and backlog resets. */
#define main player_unbuffered_tests
#include "player_test.c"
#undef main

static uint32_t play(unsigned hz, unsigned rate, unsigned ch, int pointer) {
    static int16_t pcm[256] __attribute__((aligned(16)));
    clip = clip_space;
    channels = ch;
    for (unsigned i = 0; i < CLIP_FRAMES * ch; ++i)
        clip_space[i] = (int16_t)((i * 7919u) ^ (i >> 3) * 31u);
    pos = 0;
    dry = false;
    s3bt_set_lead_ms(30);
    s3bt_player_sample_rate(hz);
    if (pointer)
        s3bt_set_pcm_source_ptr(pull_ptr, NULL, rate, ch);
    else
        s3bt_set_pcm_source(pull_copy, NULL, rate, ch);
    s3bt_player_route(true);
    uint32_t hash = 2166136261u;
    for (unsigned f = 0; f < 1600; ++f) {
        unsigned phase = f % 193;
        dry = (phase >= 37 && phase < 58) || (phase >= 122 && phase < 126);
        if (phase == 72)
            s3bt_set_lead_ms(7);
        if (phase == 90)
            s3bt_set_lead_ms(30);
        if (phase == 115 || phase == 46)
            s3bt_player_discard_backlog();
        if (phase == 146)
            s3bt_set_lead_ms(0);
        if (phase == 175)
            s3bt_set_lead_ms(30);
        const int16_t *frame = s3bt_player_pcm(pcm);
        for (unsigned i = 0; i < 256; ++i)
            hash = (hash ^ (uint16_t)frame[i]) * 16777619u;
    }
    s3bt_player_route(false);
    s3bt_set_pcm_source(NULL, NULL, 0, 0);
    return hash;
}

int main(void) {
    s3bt_start();
    s3bt_set_lead_ms(30);
    if (!s3bt_player_start_radio())
        return 1;
    for (int pointer = 0; pointer <= 1; ++pointer) {
        unsigned a = play(44100, 44100, 2, pointer);
        unsigned b = play(48000, 48000, 2, pointer);
        unsigned c = play(44100, 32000, 1, pointer);
        if (a != 0x065ef17bu || b != 0x4704fd78u || c != (pointer ? 0xe6b3fef9u : 0x3c38b173u))
            return 1;
        printf("Lead history %d %08x %08x %08x\n", pointer, a, b, c);
    }
}
