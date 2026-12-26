/* SPDX-License-Identifier: MIT */
/* Run a stereo tone through both pull interfaces. After stalls of 5 to 150 ms,
 * bound the sample steps and second differences through the fades, then check
 * that the tone resumes bit for bit. A 100 ms lead must absorb an 80 ms stall
 * without a dropout. A 150 ms stall must exercise gap concealment. */
#include "player.h"
#include "s3bt.h"
#include "s3bt_tasks.h"
#include <math.h>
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

enum { RATE = 44100, BATCH = 441, TONE_FRAMES = 4 * RATE, MAX_SBC = 1100 };
static int16_t tone[2 * TONE_FRAMES];
static int16_t out[MAX_SBC * 128 * 2];
static int natural[2], natural_bend[2];

/* The source: `pos` frames handed so far. */
static unsigned pos, now;        /* now: the encoder's time, frames */
static unsigned gap_at, gap_len; /* test 1: dry over [gap_at, gap_at + gap_len) */
static bool realtime;            /* test 2: a producer two batches ahead, stalling */
static unsigned stall_at, stall_len;

/* Frames the producer can hand over now. */
static unsigned available(void) {
    if (realtime) {
        unsigned stalled = now <= stall_at ? 0 : now - stall_at < stall_len ? now - stall_at : stall_len;
        unsigned made = now + 2 * BATCH - stalled;
        made = made / BATCH * BATCH;
        return made > pos ? made - pos : 0;
    }
    /* The source keeps up but for the gap, which may begin mid SBC frame: the
     * frames before it are there, none during it. */
    if (now >= gap_at && now < gap_at + gap_len)
        return 0;
    if (now < gap_at)
        return pos < gap_at ? gap_at - pos : 0;
    return 1u << 20;
}

static size_t pull_copy(void *ctx, int16_t *pcm, size_t frames) {
    (void)ctx;
    unsigned n = available();
    if (n > frames)
        n = (unsigned)frames;
    if (pos + n > TONE_FRAMES)
        n = TONE_FRAMES - pos;
    memcpy(pcm, tone + 2 * pos, n * 2 * sizeof(int16_t));
    pos += n;
    return n;
}

static const int16_t *pull_ptr(void *ctx, size_t frames, size_t *got) {
    (void)ctx;
    unsigned n = available();
    if (n > frames)
        n = (unsigned)frames;
    unsigned batch_left = BATCH - pos % BATCH; /* memory ends at each 10 ms batch */
    if (n > batch_left)
        n = batch_left;
    if (pos + n > TONE_FRAMES)
        n = TONE_FRAMES - pos;
    *got = n;
    if (!n)
        return NULL;
    const int16_t *at = tone + 2 * pos;
    pos += n;
    return at;
}

/* Runs `frames` SBC frames into out[]. */
static void run(bool by_pointer, unsigned frames) {
    pos = 0;
    s3bt_player_sample_rate(RATE);
    if (by_pointer)
        s3bt_set_pcm_source_ptr(pull_ptr, NULL, RATE, 2);
    else
        s3bt_set_pcm_source(pull_copy, NULL, RATE, 2);
    s3bt_player_route(true);
    for (unsigned f = 0; f < frames; f++) {
        now = f * 128;
        static int16_t buffer[256] __attribute__((aligned(16)));
        memcpy(out + 256 * f, s3bt_player_pcm(buffer), sizeof(buffer));
    }
    s3bt_player_route(false);
    s3bt_set_pcm_source(NULL, NULL, 0, 0);
}

static int max_step(const int16_t *pcm, unsigned frames, unsigned c, unsigned *at) {
    int m = 0;
    for (unsigned i = 1; i < frames; i++) {
        int d = abs(pcm[2 * i + c] - pcm[2 * i - 2 + c]);
        if (d > m)
            m = d, *at = i;
    }
    return m;
}

static int max_bend(const int16_t *pcm, unsigned frames, unsigned c) {
    int m = 0;
    for (unsigned i = 2; i < frames; i++) {
        int d = abs(pcm[2 * i + c] - 2 * pcm[2 * i - 2 + c] + pcm[2 * i - 4 + c]);
        if (d > m)
            m = d;
    }
    return m;
}

/* The output from frame `from` on is the tone at one delay: returns it, or -1. */
static long tone_from(unsigned from, unsigned frames) {
    for (long d = 0; d <= (long)from && d < 20000; d++) {
        if (memcmp(out + 2 * from, tone + 2 * (from - d), 64 * 2 * sizeof(int16_t)))
            continue;
        return memcmp(out + 2 * from, tone + 2 * (from - d), (frames - from) * 2 * sizeof(int16_t)) ? -1 : d;
    }
    return -1;
}

/* No step anywhere bigger than the tone's own; printed: the largest within
 * [from, to) (the gap and the fades around it). */
static bool steps_ok(const char *what, unsigned frames, unsigned from, unsigned to) {
    bool ok = true;
    for (unsigned c = 0; c < 2; c++) {
        unsigned at = 0;
        int m = max_step(out, frames, c, &at);
        int b = max_bend(out, frames, c);
        /* (2 LSB: the fades' Q15 rounding) */
        bool click = m > natural[c] + 2 || b * 2 > natural_bend[c] * 3;
        if (click)
            ok = false;
        if (to > frames)
            to = frames;
        int g = max_step(out + 2 * from, to - from, c, &at), gb = max_bend(out + 2 * from, to - from, c);
        printf(
            "  %s ch%u: gap and fades: step %d bend %d; overall step %d bend %d (the tone's own %d, %d)%s\n",
            what, c, g, gb, m, b, natural[c], natural_bend[c], click ? "  CLICK" : "");
    }
    return ok;
}

int main(void) {
    s3bt_start();
    for (unsigned i = 0; i < TONE_FRAMES; i++) {
        /* 997 and 1499 Hz: a period of 1 s, so a delay is found unambiguously. */
        tone[2 * i] = (int16_t)lrint(20000 * sin(2 * M_PI * 997.0 * i / RATE));
        tone[2 * i + 1] = (int16_t)lrint(16000 * sin(2 * M_PI * 1499.0 * i / RATE + 1.0));
    }
    for (unsigned c = 0; c < 2; c++) {
        unsigned at;
        natural[c] = max_step(tone, TONE_FRAMES, c, &at);
        natural_bend[c] = max_bend(tone, TONE_FRAMES, c);
    }
    printf("tone: largest steps %d, %d, bends %d, %d; a hard cut steps by up to 20000, 16000\n", natural[0],
           natural[1], natural_bend[0], natural_bend[1]);
    bool ok = true;

    /* 1) Concealment, no lead. */
    static const unsigned gaps_ms[] = {5, 20, 60, 150};
    for (unsigned k = 0; k < 2; k++)
        for (unsigned g = 0; g < sizeof(gaps_ms) / sizeof(gaps_ms[0]); g++) {
            gap_at = RATE / 2 + 37; /* mid SBC frame */
            gap_len = gaps_ms[g] * RATE / 1000;
            unsigned frames = (gap_at + gap_len) / 128 + 60, d0 = s3bt_player_dropouts();
            run(k, frames);
            char what[64];
            snprintf(what, sizeof what, "%s pull, %3u ms gap", k ? "pointer" : "copying", gaps_ms[g]);
            if (!steps_ok(what, frames * 128, gap_at - 441, gap_at + gap_len + 1323))
                ok = false;
            /* After the gap and the fade-in (8 ms), the tone again, at the gap's delay. */
            unsigned back = (gap_at + gap_len) / 128 * 128 + 128 + 512;
            long d = tone_from(back, frames * 128);
            unsigned dropped = s3bt_player_dropouts() - d0;
            printf("  %s: tone again %s (delay %.1f ms), dropouts %u (1)\n", what, d < 0 ? "NO" : "yes",
                   d < 0 ? 0.0 : d * 1000.0 / RATE, dropped);
            if (d < 0 || dropped != 1)
                ok = false;
        }
    gap_len = 0;

    /* 2) The lead. */
    s3bt_set_lead_ms(100); /* before the first power-on: allocates for 100 ms */
    if (!s3bt_player_start_radio()) {
        puts("start_radio failed");
        return 1;
    }
    printf("lead %u ms (100)\n", s3bt_lead_ms());
    if (s3bt_lead_ms() != 100)
        ok = false;
    realtime = true;
    stall_at = RATE; /* 1 s in */
    for (unsigned k = 0; k < 2; k++) {
        const char *kind = k ? "pointer" : "copying";
        unsigned frames = 2 * RATE / 128 + 100;
        /* 100 ms lead, 80 ms stall: not heard. */
        s3bt_set_lead_ms(100);
        stall_len = 80 * RATE / 1000;
        unsigned d0 = s3bt_player_dropouts();
        run(k, frames);
        long d = tone_from(150 * RATE / 1000, frames * 128);
        unsigned dropped = s3bt_player_dropouts() - d0;
        printf("%s pull, 100 ms lead, 80 ms stall: %s from 150 ms on (delay %.1f ms), dropouts %u (0)\n",
               kind, d < 0 ? "NOT the tone" : "the tone, unbroken,", d < 0 ? 0.0 : d * 1000.0 / RATE,
               dropped);
        if (d < 0 || dropped)
            ok = false;
        if (!steps_ok("100 ms lead, 80 ms stall", frames * 128, 0, 150 * RATE / 1000))
            ok = false;
        /* No lead: the same stall reaches the encoder. */
        s3bt_set_lead_ms(0);
        d0 = s3bt_player_dropouts();
        run(k, frames);
        dropped = s3bt_player_dropouts() - d0;
        /* (More than one: with no catch-up the producer's two batches of head
         * start are gone, and each batch then comes just too late.) */
        printf("%s pull, no lead, 80 ms stall: dropouts %u (at least 1)\n", kind, dropped);
        if (!dropped)
            ok = false;
        if (!steps_ok("no lead, 80 ms stall", frames * 128, stall_at, stall_at + RATE / 2))
            ok = false;
        /* Lead shorter than the stall: concealed, then the tone again. */
        s3bt_set_lead_ms(100);
        stall_len = 150 * RATE / 1000;
        run(k, frames);
        d = tone_from(stall_at + stall_len + 200 * RATE / 1000, frames * 128);
        printf("%s pull, 100 ms lead, 150 ms stall: tone again %s (delay %.1f ms)\n", kind,
               d < 0 ? "NO" : "yes", d < 0 ? 0.0 : d * 1000.0 / RATE);
        if (d < 0)
            ok = false;
        if (!steps_ok("100 ms lead, 150 ms stall", frames * 128, stall_at, stall_at + RATE / 2))
            ok = false;
    }
    puts(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
