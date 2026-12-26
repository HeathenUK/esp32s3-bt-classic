/* SPDX-License-Identifier: MIT */
/* Host test of the player's PCM path (radio/player.c): a pointer pull source
 * must give the encoder exactly the samples a copying pull source of the
 * same content gives, through loop points, dry spells (fades) and every
 * conversion, and stereo at the sink's rate must reach the encoder in place. */
#include "player.h"
#include "s3bt.h"
#include "s3bt_tasks.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* the application's memory manager (log.c's ask of it): room for everything here */
bool s3bt_internal_may_take(size_t n) {
    (void)n;
    return true;
}

/* What player.c calls outside itself. */
void s3bt_emit(const s3bt_event_t *event) {
    (void)event;
}
int s3bt_link_state(void) {
    return 0;
}
unsigned s3bt_max_lag_ms(void) {
    return 600;
}
void s3bt_radio_pcm_ready(void) {
}
bool s3bt_radio_init(void) {
    return true;
}
bool s3bt_radio_shutdown(void) {
    return true;
}
void s3bt_device_manager(void *arg) {
    (void)arg;
}
void s3bt_diag_start(void) {
}
void s3bt_tasks_configure(const s3bt_tasks_cfg_t *cfg) {
    (void)cfg;
}
int s3bt_controller_core(void) {
    return 0;
}
bool s3bt_radio_room(int phase) {
    (void)phase;
    return true;
}
const s3bt_place_t *s3bt_task_place(int task) {
    static const s3bt_place_t at = {0, 3, 4096};
    (void)task;
    return &at;
}

enum { CLIP_FRAMES = 1007 };
static int16_t clip_space[2 * CLIP_FRAMES + 8] __attribute__((aligned(16)));
static const int16_t *clip;
static unsigned channels, pos;
static bool dry;

static size_t pull_copy(void *ctx, int16_t *pcm, size_t frames) {
    (void)ctx;
    if (dry)
        return 0;
    for (size_t done = 0; done < frames;) {
        if (pos == CLIP_FRAMES)
            pos = 0;
        size_t n = CLIP_FRAMES - pos < frames - done ? CLIP_FRAMES - pos : frames - done;
        memcpy(pcm + done * channels, clip + pos * channels, n * channels * sizeof(int16_t));
        pos += n;
        done += n;
    }
    return frames;
}

static const int16_t *pull_ptr(void *ctx, size_t frames, size_t *got) {
    (void)ctx;
    if (dry)
        return NULL;
    if (pos == CLIP_FRAMES)
        pos = 0;
    size_t n = CLIP_FRAMES - pos < frames ? CLIP_FRAMES - pos : frames;
    const int16_t *at = clip + pos * channels;
    pos += n;
    *got = n;
    return at;
}

enum { FRAMES = 200 };
static bool long_pause; /* one 120-frame (348 ms) dry spell instead of the short ones */
static int16_t out[2][FRAMES][256];

/* Runs FRAMES SBC frames from one source kind; returns the frames encoded
 * in place (from the clip's own memory). */
static unsigned run(bool by_pointer, uint32_t rate, unsigned ch, unsigned misalign, int16_t (*dst)[256]) {
    clip = clip_space + misalign;
    channels = ch;
    for (unsigned i = 0; i < CLIP_FRAMES * ch; i++)
        clip_space[misalign + i] = (int16_t)((i * 7919u) ^ (i >> 3) * 31u);
    pos = 0;
    s3bt_player_sample_rate(44100);
    if (by_pointer)
        s3bt_set_pcm_source_ptr(pull_ptr, NULL, rate, ch);
    else
        s3bt_set_pcm_source(pull_copy, NULL, rate, ch);
    s3bt_player_route(true);
    unsigned in_place = 0;
    for (unsigned f = 0; f < FRAMES; f++) {
        dry = long_pause ? (f >= 40 && f < 160) : (f >= 60 && f < 63) || f == 120;
        static int16_t buffer[256] __attribute__((aligned(16)));
        const int16_t *frame = s3bt_player_pcm(buffer);
        if (frame != buffer) {
            /* A copying pull's frames are in place in the player's pull buffer. */
            if (by_pointer && (frame < clip || frame + 256 > clip + CLIP_FRAMES * ch)) {
                printf("in-place frame outside the clip\n");
                exit(1);
            }
            in_place++;
        }
        memcpy(dst[f], frame, sizeof(dst[f]));
    }
    s3bt_player_route(false);
    s3bt_set_pcm_source(NULL, NULL, 0, 0);
    return in_place;
}

int main(void) {
    static const struct {
        uint32_t rate;
        unsigned ch;
    } cases[] = {{44100, 2}, {44100, 1}, {48000, 2}, {32000, 1}, {22050, 2}};
    bool ok = true;
    for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++)
        for (unsigned misalign = 0; misalign < 8; misalign += 3) {
            unsigned copy_in_place = run(false, cases[c].rate, cases[c].ch, misalign, out[0]);
            unsigned ptr_in_place = run(true, cases[c].rate, cases[c].ch, misalign, out[1]);
            bool same = !memcmp(out[0], out[1], sizeof(out[0]));
            printf("%5lu Hz %u ch, clip +%u samples: %s, in place %u (copying pull %u) of %u\n",
                   (unsigned long)cases[c].rate, cases[c].ch, misalign, same ? "same" : "DIFFERENT",
                   ptr_in_place, copy_in_place, FRAMES);
            if (!same)
                ok = false;
            /* At the sink's rate in stereo, every frame is in place but those in a
             * fade (3 after each of 3 starts: 8 ms of fade-in, CONFIG_S3BT_FADE_IN_MS;
             * the 4 frames of the dry spells) and those across one of the 25 loop
             * points of this short clip: 164. */
            if (cases[c].rate == 44100 && cases[c].ch == 2 && ptr_in_place < 164)
                ok = false;
            if (cases[c].ch == 1 && ptr_in_place)
                ok = false;
        }
    /* Dropouts (br_starve.h): each run's two short dry spells count, its
     * start does not, and a pause longer than 300 ms does not. */
    unsigned d0 = s3bt_player_dropouts();
    run(true, 44100, 2, 0, out[0]);
    unsigned short_spells = s3bt_player_dropouts() - d0;
    long_pause = true;
    d0 = s3bt_player_dropouts();
    run(true, 44100, 2, 0, out[0]);
    unsigned paused = s3bt_player_dropouts() - d0;
    long_pause = false;
    printf("dropouts: %u for two short dry spells (2), %u for a 348 ms pause (0)\n", short_spells, paused);
    if (short_spells != 2 || paused)
        ok = false;
    puts(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
