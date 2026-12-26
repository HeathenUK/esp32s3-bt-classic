/* SPDX-License-Identifier: MIT */
#include "player.h"
#include "devices.h"
#include "events.h"
#include "resample.h"
#include "s3bt.h"
#include "esp_heap_caps.h"
#include "s3bt_mem.h"
#include "s3bt_diag.h"
#include "s3bt_tasks.h"
#include "br_starve.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
#include "esp_coexist.h"
#endif

/* PCM in. Three sources, all read by the SBC encoder on the "lmp" task:
 *  - push: s3bt_exchange_pcm() swaps the producer's finished batch for a
 *    spare (no copy). Each queued slot keeps the format it came with.
 *  - pull: the encoder calls the app's s3bt_pcm_pull_t for the frames it
 *    needs, into a small internal buffer.
 *  - pointer pull: the app's s3bt_pcm_pull_ptr_t returns a pointer to its
 *    own frames (no copy at all when they go to the encoder in place).
 * Either is converted to the sink's rate and to stereo by pcm/resample.c,
 * at full scale: the encoder applies the volume in its analysis
 * (sbc/sbc_volume.c). Gaps and skips are concealed (below: never a step
 * in the waveform). With a lead (s3bt_set_lead_ms) the converted PCM waits
 * in a queue that far ahead of the encoder, so short source stalls are not
 * heard. Stereo at the sink's rate outside a fade goes to the encoder in
 * place (the source's memory, or the lead queue): nothing runs between. */
#define BLOCKS 8
#define PULL_FRAMES 256 /* the pull buffer: 1 KB of stereo */
typedef struct {
    int16_t *pcm;
    uint32_t rate;
    uint16_t frames;
    uint8_t channels;
} slot_t;
static int16_t *pool;
static slot_t slots[BLOCKS], consumer;
static portMUX_TYPE pcm_lock = portMUX_INITIALIZER_UNLOCKED;
/* Under pcm_lock: */
static unsigned written, overwritten_blocks, read_at, route_epoch;
static bool skipped_block;
static uint32_t push_rate = 44100;
static uint16_t push_frames = 441;
static uint8_t push_channels = 2;
static s3bt_pcm_pull_t pull_fn;
static s3bt_pcm_pull_ptr_t pull_ptr_fn;
static void *pull_ctx;
static uint32_t pull_rate;
static uint8_t pull_channels;
static unsigned pull_generation;
/* Input supplied, in 10 ms units plus a remainder in frames * 100. */
static unsigned supplied_units;
static uint32_t supplied_rest;

/* The encoder's own state ("lmp" task only). */
static s3bt_pcm_pull_t source_pull;
static s3bt_pcm_pull_ptr_t source_ptr;
static void *source_ctx;
static uint32_t source_rate;
static uint8_t source_channels;
static unsigned source_generation;
static const int16_t *cur;
static unsigned cur_left;
static uint32_t cur_rate;
static uint8_t cur_channels;
static uint32_t out_rate = 44100;
static s3bt_resampler_t rs;
static bool rs_valid;
static S3BT_BSS_PCM int16_t pull_buffer[2 * PULL_FRAMES] __attribute__((aligned(16)));

static int volume = CONFIG_S3BT_VOLUME;

/* Gap concealment (Kconfig S3BT_FADE_OUT_MS, S3BT_FADE_IN_MS). Every output
 * frame is retained as history (stereo at the sink's rate). When the source
 * runs short, or skips, the output goes on as a repeat of its own last
 * period: the lag (16 frames up to what hist holds) whose earlier 48 frames
 * best match the last 48, so the repeat carries on with the value and slope
 * the output had; what is left of a mismatch at the join is added as an
 * offset that dies away over 64 frames. The repeat fades to silence on a
 * smoothstep curve (`conceal_pos`, 1..fade_out). Real PCM that follows
 * fades in on the same curve (`fade_in_pos`) as a crossfade over whatever
 * is left of the repeat: out = a * real + (1 - a) * repeat * w. Steps and
 * curvature then stay within the signals' own plus the curves' few
 * percent: never a click. (A hard cut of a full-scale tone steps by up to
 * the whole amplitude; holding the last value and ramping, as before,
 * bends the waveform 7 times as sharply as the tone itself.) */
#define FADE_OUT_MAX (CONFIG_S3BT_FADE_OUT_MS * 48) /* frames, at 48 kHz */
/* The repeat reads up to a period back while the output is written forward:
 * a period and the fade, a power of 2 (2 KB up to 5 ms, 4 KB to 10 ms). */
#define HIST (2 * FADE_OUT_MAX <= 512 ? 512 : 1024)
enum { PERIOD_MIN = 16, MATCH = 48, JOIN = 64 };
static S3BT_BSS_PCM int16_t hist[2 * HIST] __attribute__((aligned(16)));
static unsigned hist_at;                   /* the next frame written (free-running) */
static unsigned conceal_from;              /* the last frame output before the gap */
static unsigned conceal_pos;               /* 0: none; 1..fade_out: the repeat's next step */
static unsigned period;                    /* the repeat's lag */
static int32_t join[2];                    /* the join's offset, per channel */
static unsigned fade_in_pos;               /* at fade_in: full scale */
static unsigned fade_out = 1, fade_in = 1; /* frames at the sink's rate */
static bool padding;                       /* no real PCM now: concealing, then silence */

/* Dropouts (br_starve.h): the source ran dry mid-stream (`dry`, not a start
 * or a skip) and came back after `pad_frames` of silence, under 300 ms. */
static bool dry;
static uint32_t pad_frames;
static unsigned dropouts;
unsigned s3bt_player_dropouts(void) {
    return __atomic_load_n(&dropouts, __ATOMIC_RELAXED);
}

static void set_fades(void) {
    fade_out = CONFIG_S3BT_FADE_OUT_MS * out_rate / 1000u;
    fade_in = CONFIG_S3BT_FADE_IN_MS * out_rate / 1000u;
    if (fade_out > FADE_OUT_MAX)
        fade_out = FADE_OUT_MAX;
    if (!fade_out)
        fade_out = 1;
    if (!fade_in)
        fade_in = 1;
}

/* 0..32768 along 3t^2 - 2t^3 (flat at both ends), t = pos / len. */
static S3BT_AUDIO_CODE inline uint32_t smooth_q15(unsigned pos, unsigned len) {
    uint32_t x = (uint32_t)((pos << 15) / len);
    return ((x * x) >> 15) * (98304u - 2u * x) >> 15;
}

static S3BT_AUDIO_CODE void hist_put(const int16_t *p, unsigned n) {
    while (n) {
        unsigned at = hist_at & (HIST - 1), k = HIST - at < n ? HIST - at : n;
        memcpy(hist + 2 * at, p, k * 2 * sizeof(*p));
        hist_at += k;
        p += 2 * k;
        n -= k;
    }
}

/* The lag whose earlier MATCH frames best match the last MATCH output. */
static inline unsigned max_period(void) {
    unsigned most = HIST - fade_out - 1u;
    if (most > HIST - MATCH)
        most = HIST - MATCH;
    return most;
}
static S3BT_AUDIO_CODE unsigned best_period(unsigned last) {
    unsigned most = max_period();
    uint32_t best = UINT32_MAX;
    unsigned best_lag = PERIOD_MIN;
    for (unsigned lag = PERIOD_MIN; lag <= most; lag++) {
        uint32_t err = 0;
        for (unsigned i = 0; i < MATCH && err < best; i++) {
            const int16_t *a = hist + 2 * ((last - i) & (HIST - 1)),
                          *b = hist + 2 * ((last - lag - i) & (HIST - 1));
            int32_t d0 = (a[0] - b[0]) >> 4, d1 = (a[1] - b[1]) >> 4;
            err += (uint32_t)(d0 * d0 + d1 * d1);
        }
        if (err < best)
            best = err, best_lag = lag;
    }
    return best_lag;
}

/* The repeat starts after the last frame output; real PCM fades in anew. */
static S3BT_AUDIO_CODE void begin_conceal(void) {
    conceal_from = hist_at - 1u;
    period = best_period(conceal_from);
    const int16_t *now = hist + 2 * (conceal_from & (HIST - 1)),
                  *then = hist + 2 * ((conceal_from - period) & (HIST - 1));
    join[0] = now[0] - then[0];
    join[1] = now[1] - then[1];
    conceal_pos = 1;
    fade_in_pos = 0;
}

/* The source came up short: conceal (once), and count the time if it ran
 * dry mid-stream (not at a start or after a skip: `padding` already). */
static S3BT_AUDIO_CODE void stop_real(void) {
    if (padding)
        return;
    begin_conceal();
    padding = true;
    dry = true;
    pad_frames = 0;
    S3BT_DIAG_EVENT(S3BT_E_PCM_UNDERRUN);
}

static S3BT_AUDIO_CODE void resume_real(void) {
    if (!padding)
        return;
    if (dry && br_starve_is_dropout(pad_frames, out_rate))
        __atomic_store_n(&dropouts, dropouts + 1u, __ATOMIC_RELAXED);
    dry = false;
    pad_frames = 0;
    padding = false;
}

/* n frames at p: real PCM (`real`) or nothing, through the fades; into hist. */
static S3BT_AUDIO_CODE void mix(int16_t *p, unsigned n, bool real) {
    for (unsigned j = 0; j < n; j++, p += 2) {
        int32_t a = 0, w = 0;
        if (real) {
            if (fade_in_pos < fade_in)
                a = (int32_t)smooth_q15(++fade_in_pos, fade_in);
            else
                a = 32768, conceal_pos = 0;
        }
        int32_t rep[2] = {0, 0};
        if (conceal_pos) {
            if (conceal_pos <= fade_out) {
                w = 32768 - (int32_t)smooth_q15(conceal_pos, fade_out);
                unsigned k = (conceal_pos - 1u) % period + 1u;
                const int16_t *m = hist + 2 * ((conceal_from - period + k) & (HIST - 1));
                int32_t d = conceal_pos < JOIN ? 32768 - (int32_t)smooth_q15(conceal_pos, JOIN) : 0;
                for (unsigned c = 0; c < 2; c++) {
                    int32_t v = m[c] + ((join[c] * d) >> 15);
                    v = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
                    rep[c] = (v * w + 16384) >> 15;
                }
                conceal_pos++;
            } else {
                conceal_pos = 0;
            }
        }
        int16_t *h = hist + 2 * (hist_at++ & (HIST - 1));
        for (unsigned c = 0; c < 2; c++) {
            int32_t r = real ? p[c] : 0;
            h[c] = p[c] = (int16_t)((r * a + rep[c] * (32768 - a) + 16384) >> 15);
        }
    }
}

/* The lead (s3bt_set_lead_ms): converted PCM (stereo at the sink's rate)
 * queued ahead of the encoder, in the PCM memory class, allocated at the
 * first radio power-on for lead_alloc_ms at 48 kHz. Kept at the lead plus
 * one SBC frame while the source gives; after the queue runs empty it
 * fills to the lead again before playing on (`lead_filling`: silence
 * meanwhile; no sound is lost, the stall just moves). Source skips met while
 * filling are kept as queue positions and crossfaded when played. All on
 * the "lmp" task but the requested lead. */
static int lead_alloc_ms = CONFIG_S3BT_LEAD_MS;
static unsigned lead_ms_set = CONFIG_S3BT_LEAD_MS;
static bool lead_trim;
static int16_t *lead_q;
static unsigned lead_cap, lead_rd, lead_n; /* frames */
static uint32_t lead_taken;                /* frames played from the queue (free-running) */
static uint32_t lead_edges[4];             /* skips, as lead_taken when played */
static unsigned lead_edge_n;
static bool lead_filling;

/* Played frames behind lead_rd stay valid until the next fill wraps over
 * them. Borrow this space only when it holds the deepest sample read by
 * best_period (lag + MATCH), including during the next refill. Before
 * changing the read position discontinuously, mixing a partial frame or
 * growing the queue, commit the borrowed suffix in chronological order.
 * No pointers to application memory survive the pull. */
static unsigned borrowed;
static S3BT_AUDIO_CODE void commit_history(void) {
    if (!borrowed)
        return;
    unsigned at = lead_rd >= borrowed ? lead_rd - borrowed : lead_cap - (borrowed - lead_rd);
    unsigned first = lead_cap - at;
    if (first > borrowed)
        first = borrowed;
    hist_at -= borrowed;
    hist_put(lead_q + 2 * at, first);
    hist_put(lead_q, borrowed - first);
    borrowed = 0;
}

static S3BT_AUDIO_CODE unsigned lead_frames(void) {
    if (!lead_q)
        return 0;
    unsigned ms = __atomic_load_n(&lead_ms_set, __ATOMIC_RELAXED), lag = s3bt_max_lag_ms();
    if (ms + 20u > lag)
        ms = lag > 20u ? lag - 20u : 0;
    unsigned frames = (unsigned)((uint64_t)ms * out_rate / 1000u);
    return frames > lead_cap - 256u ? lead_cap - 256u : frames;
}

unsigned s3bt_player_lead(void) {
    return lead_frames();
}

void s3bt_set_lead_ms(unsigned ms) {
    if (ms > 2000u)
        ms = 2000u;
    if (!lead_q && (int)ms > lead_alloc_ms)
        lead_alloc_ms = (int)ms; /* before the first power-on */
    __atomic_store_n(&lead_ms_set, ms, __ATOMIC_RELAXED);
    __atomic_store_n(&lead_trim, true, __ATOMIC_RELEASE);
}

unsigned s3bt_lead_ms(void) {
    uint32_t hz = out_rate;
    return hz ? (unsigned)((uint64_t)lead_frames() * 1000u / hz) : 0;
}

static S3BT_AUDIO_CODE void lead_drop(unsigned frames) {
    lead_rd = (lead_rd + frames) % lead_cap;
    lead_n -= frames;
    lead_taken += frames;
    while (lead_edge_n && (int32_t)(lead_edges[0] - lead_taken) < 0) {
        memmove(lead_edges, lead_edges + 1, --lead_edge_n * sizeof(lead_edges[0]));
    }
}

volatile bool s3bt_streaming;

static S3BT_AUDIO_CODE void count_supplied(unsigned frames, uint32_t rate) {
    supplied_rest += frames * 100u;
    while (supplied_rest >= rate) {
        supplied_rest -= rate;
        supplied_units++;
    }
}

int16_t *s3bt_exchange_pcm(int16_t *pcm) {
    portENTER_CRITICAL(&pcm_lock);
    if (!(__atomic_load_n(&route_epoch, __ATOMIC_RELAXED) & 1) || pull_fn || pull_ptr_fn) {
        portEXIT_CRITICAL(&pcm_lock);
        return NULL;
    }
    if (written - read_at == BLOCKS) {
        read_at++;
        skipped_block = true;
        overwritten_blocks++;
        S3BT_DIAG_EVENT(S3BT_E_PCM_OVERRUN);
    }
    slot_t *slot = &slots[written++ % BLOCKS];
    int16_t *spare = slot->pcm;
    *slot = (slot_t){pcm, push_rate, push_frames, push_channels};
    count_supplied(push_frames, push_rate);
    portEXIT_CRITICAL(&pcm_lock);
    s3bt_radio_pcm_ready();
    return spare;
}

static bool format_ok(uint32_t rate_hz, unsigned channels) {
    return rate_hz >= S3_RS_MIN_HZ && rate_hz <= 48000 && (channels == 1 || channels == 2);
}

bool s3bt_set_pcm_format(uint32_t rate_hz, unsigned channels, unsigned frames) {
    if (!format_ok(rate_hz, channels) || !frames || frames * channels > S3BT_PCM_BATCH_MAX_SAMPLES)
        return false;
    portENTER_CRITICAL(&pcm_lock);
    push_rate = rate_hz;
    push_channels = channels;
    push_frames = frames;
    portEXIT_CRITICAL(&pcm_lock);
    return true;
}

static bool set_source(s3bt_pcm_pull_t pull, s3bt_pcm_pull_ptr_t pull_ptr, void *ctx, uint32_t rate_hz,
                       unsigned channels) {
    if ((pull || pull_ptr) && !format_ok(rate_hz, channels))
        return false;
    portENTER_CRITICAL(&pcm_lock);
    pull_fn = pull;
    pull_ptr_fn = pull_ptr;
    pull_ctx = ctx;
    pull_rate = rate_hz;
    pull_channels = channels;
    pull_generation++;
    portEXIT_CRITICAL(&pcm_lock);
    return true;
}

uint32_t s3bt_player_source_hz(void) {
    portENTER_CRITICAL(&pcm_lock);
    uint32_t hz = (pull_fn || pull_ptr_fn) ? pull_rate : push_rate;
    portEXIT_CRITICAL(&pcm_lock);
    return hz;
}

bool s3bt_set_pcm_source(s3bt_pcm_pull_t pull, void *ctx, uint32_t rate_hz, unsigned channels) {
    return set_source(pull, NULL, ctx, rate_hz, channels);
}

bool s3bt_set_pcm_source_ptr(s3bt_pcm_pull_ptr_t pull, void *ctx, uint32_t rate_hz, unsigned channels) {
    return set_source(NULL, pull, ctx, rate_hz, channels);
}

/* Takes up a source change made by the app. */
static S3BT_AUDIO_CODE void sync_source(void) {
    if (__atomic_load_n(&pull_generation, __ATOMIC_RELAXED) == source_generation)
        return;
    portENTER_CRITICAL(&pcm_lock);
    source_generation = pull_generation;
    bool was_pulling = source_pull || source_ptr;
    source_pull = pull_fn;
    source_ptr = pull_ptr_fn;
    source_ctx = pull_ctx;
    source_rate = pull_rate;
    source_channels = pull_channels;
    if (source_pull || source_ptr || was_pulling)
        read_at = written; /* the other source starts afresh */
    portEXIT_CRITICAL(&pcm_lock);
    cur_left = 0; /* also: a pointer source's frames are valid only until its next call */
}

S3BT_AUDIO_CODE int s3bt_volume(void) {
    return __atomic_load_n(&volume, __ATOMIC_RELAXED);
}
void s3bt_set_volume(int percent) {
    percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
    __atomic_store_n(&volume, percent, __ATOMIC_RELAXED);
}

__attribute__((weak)) void s3bt_route_changed(bool on) {
    (void)on;
}

void s3bt_player_route(bool on) {
    s3bt_streaming = false;
    portENTER_CRITICAL(&pcm_lock);
    unsigned epoch = __atomic_load_n(&route_epoch, __ATOMIC_RELAXED);
    __atomic_store_n(&route_epoch, (epoch | 1u) + 1u + on, __ATOMIC_RELEASE);
    read_at = written;
    skipped_block = false;
    if (on)
        overwritten_blocks = 0;
    portEXIT_CRITICAL(&pcm_lock);
    cur_left = 0;
    rs_valid = false;
    /* Silence before: the first PCM fades in from it. */
    memset(hist, 0, sizeof(hist));
    hist_at = conceal_pos = fade_in_pos = 0;
    padding = true;
    dry = false;
    pad_frames = 0;
    set_fades();
    borrowed = 0;
    lead_rd = lead_n = lead_edge_n = 0;
    lead_filling = true;
    s3bt_route_changed(on);
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
    /* WiFi coexistence: while a stream runs the software scheduler uses its A2DP scheme. With the
     * default one, any WiFi traffic (0.5 Mb/s UDP on an S3 softAP) left a third of the media fragments
     * acknowledged and PCM lost every 2 s; with this one, 0 lost PCM up to WiFi flat out. */
    if (on)
        esp_coex_status_bit_set(ESP_COEX_ST_TYPE_BT, ESP_COEX_BT_ST_A2DP_STREAMING);
    else
        esp_coex_status_bit_clear(ESP_COEX_ST_TYPE_BT, ESP_COEX_BT_ST_A2DP_STREAMING);
#endif
    s3bt_event_t e = {.type = S3BT_EVT_STREAM,
                      .stream = on                       ? S3BT_STREAM_STARTED
                                : s3bt_link_state() >= 2 ? S3BT_STREAM_SUSPENDED
                                                         : S3BT_STREAM_STOPPED};
    s3bt_emit(&e);
    s3bt_streaming = on;
}

void s3bt_player_sample_rate(unsigned hz) {
    commit_history();
    out_rate = hz;
    rs_valid = false;
    set_fades();
}

unsigned s3bt_player_blocks_written(unsigned *overwritten) {
    portENTER_CRITICAL(&pcm_lock);
    unsigned units = supplied_units;
    *overwritten = overwritten_blocks;
    portEXIT_CRITICAL(&pcm_lock);
    return units;
}

unsigned s3bt_player_samples_ready(void) {
    sync_source();
    if (source_pull || source_ptr) /* the producer is asked as the encoder goes */
        return 1u << 20;
    unsigned ready =
        lead_n + (cur_left && cur_rate ? (unsigned)((uint64_t)cur_left * out_rate / cur_rate) : 0);
    portENTER_CRITICAL(&pcm_lock);
    for (unsigned i = read_at; i != written; i++) {
        const slot_t *slot = &slots[i % BLOCKS];
        ready += (unsigned)((uint64_t)slot->frames * out_rate / slot->rate);
    }
    portEXIT_CRITICAL(&pcm_lock);
    return ready;
}

void s3bt_player_discard_backlog(void) {
    /* Preserve the newest batch after a deadline miss. */
    portENTER_CRITICAL(&pcm_lock);
    if (read_at != written)
        read_at = written - 1;
    skipped_block = false;
    portEXIT_CRITICAL(&pcm_lock);
    cur_left = 0;
    /* The lead queue keeps the lead, no more. A skip, not a dropout: the
     * last output fades out and what follows fades in. */
    unsigned lead = lead_frames();
    commit_history();
    if (lead_n > lead)
        lead_drop(lead_n - lead);
    if (!padding)
        begin_conceal();
    padding = true;
    dry = false;
}

static S3BT_AUDIO_CODE bool next_pcm_block(bool *skip) {
    portENTER_CRITICAL(&pcm_lock);
    if (read_at == written) {
        portEXIT_CRITICAL(&pcm_lock);
        return false;
    }
    slot_t *slot = &slots[read_at++ % BLOCKS];
    slot_t next = *slot;
    slot->pcm = consumer.pcm;
    consumer = next;
    bool discontinuity = skipped_block;
    skipped_block = false;
    portEXIT_CRITICAL(&pcm_lock);
    if (discontinuity)
        *skip = true;
    cur = consumer.pcm;
    cur_left = consumer.frames;
    cur_rate = consumer.rate;
    cur_channels = consumer.channels;
    return true;
}

static S3BT_AUDIO_CODE void ensure_resampler(uint32_t rate, uint8_t channels) {
    if (rs_valid && rs.in_hz == rate && rs.channels == channels && rs.out_hz == out_rate)
        return;
    rs_valid = s3bt_rs_init(&rs, rate, channels, out_rate);
}

/* Asks the pull source for what 'frames' more output frames need. False:
 * it had nothing. Sets asked_short when it gave less than asked (a pointer
 * source: when it gave nothing; fewer is only where its memory ends): it is
 * not asked again until the next SBC frame. */
static bool asked_short;
#if CONFIG_S3BT_DIAG
extern uint32_t s3bt_pull_cycles, s3bt_pull_calls;
#endif
static S3BT_AUDIO_CODE bool pull_more(unsigned frames) {
    ensure_resampler(source_rate, source_channels);
    if (!rs_valid)
        return false;
    /* At equal rates the conversion is a copy: ask for exactly a frame's
     * worth, so frames stay whole for the in-place hand-over. */
    unsigned want = source_rate == out_rate ? frames : s3bt_rs_input_for(&rs, frames);
    const int16_t *from = pull_buffer;
    size_t got = 0;
#if CONFIG_S3BT_DIAG
    uint32_t t_pull = (uint32_t)esp_cpu_get_cycle_count();
#endif
    if (source_ptr) {
        from = source_ptr(source_ctx, want, &got);
        if (!from)
            got = 0;
    } else {
        unsigned room = sizeof(pull_buffer) / sizeof(pull_buffer[0]) / source_channels;
        if (want > room)
            want = room;
        got = source_pull(source_ctx, pull_buffer, want);
        if (got < want)
            asked_short = true;
    }
#if CONFIG_S3BT_DIAG
    s3bt_pull_cycles += (uint32_t)esp_cpu_get_cycle_count() - t_pull;
    s3bt_pull_calls++;
#endif
    if (got > want)
        got = want;
    if (!got) {
        asked_short = true;
        return false;
    }
    portENTER_CRITICAL(&pcm_lock);
    count_supplied(got, source_rate);
    portEXIT_CRITICAL(&pcm_lock);
    cur = from;
    cur_left = got;
    cur_rate = source_rate;
    cur_channels = source_channels;
    return true;
}

/* A source read in place from flash or PSRAM (s3bt_set_pcm_source_ptr) misses
 * the data cache on every line the encoder's analysis reads: on the board a
 * flash clip cost the analysis 5.9k cycles a frame (13.2k against 7.35k from
 * internal RAM). So the next frame's lines are handed to the cache's manual
 * preload as this one is returned; it fetches them in the background during
 * the 2.9 ms until the next frame is read. */
#if CONFIG_IDF_TARGET_ESP32S3
#include "soc/soc.h"
#include "esp32s3/rom/cache.h"
static bool preloading;
static uint32_t preload_autoload;
#if CONFIG_S3BT_DIAG
uint32_t s3bt_preload_cycles[3]; /* finish (wait + end), start, calls */
#endif
static S3BT_AUDIO_CODE void preload_finish(void) {
    if (!preloading)
        return;
#if CONFIG_S3BT_DIAG
    uint32_t t0 = (uint32_t)esp_cpu_get_cycle_count();
#endif
    while (!Cache_DCache_Preload_Done()) {
    }
    Cache_End_DCache_Preload(preload_autoload);
    preloading = false;
#if CONFIG_S3BT_DIAG
    s3bt_preload_cycles[0] += (uint32_t)esp_cpu_get_cycle_count() - t0;
#endif
}
static S3BT_AUDIO_CODE void preload(const void *p, size_t bytes) {
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)63, end = (uintptr_t)p + bytes;
    if (a < SOC_EXTRAM_DATA_LOW || end > SOC_EXTRAM_DATA_HIGH)
        return;
    preload_finish();
#if CONFIG_S3BT_DIAG
    uint32_t t0 = (uint32_t)esp_cpu_get_cycle_count();
#endif
    preload_autoload = Cache_Start_DCache_Preload(a, end - a, 0);
    preloading = true;
#if CONFIG_S3BT_DIAG
    s3bt_preload_cycles[1] += (uint32_t)esp_cpu_get_cycle_count() - t0;
    s3bt_preload_cycles[2]++;
#endif
}
#else
static void preload_finish(void) {
}
static void preload(const void *p, size_t bytes) {
    (void)p;
    (void)bytes;
}
#endif

/* Up to `want` frames of stereo at the sink's rate from the source, into
 * dst; fewer when it runs short, or at a skip (*skip: the frames after it
 * follow at the next call). */
static S3BT_AUDIO_CODE unsigned produce(int16_t *dst, unsigned want, bool pulling, bool *skip) {
    unsigned i = 0;
    while (i < want) {
        if (!cur_left) {
            if (pulling ? asked_short || !pull_more(want - i) : !next_pcm_block(skip))
                break;
            if (*skip)
                break;
        }
        ensure_resampler(cur_rate, cur_channels);
        if (!rs_valid) {
            cur_left = 0;
            break;
        }
        unsigned used = cur_left;
        unsigned n = s3bt_rs_run(&rs, cur, &used, dst + 2 * i, want - i);
        cur += used * cur_channels;
        cur_left -= used;
        i += n;
    }
    return i;
}

/* The source's next frame where it lies, when it is whole stereo at the
 * sink's rate; else NULL (and the slow path takes what there is). */
static S3BT_AUDIO_CODE const int16_t *direct_frame(bool pulling) {
    if (!cur_left) {
        bool skip = false;
        if (pulling ? !pull_more(128) : !next_pcm_block(&skip))
            return NULL;
        if (skip) {
            begin_conceal();
            return NULL;
        }
    }
    if (cur_left < 128 || cur_channels != 2 || cur_rate != out_rate)
        return NULL;
    const int16_t *frame = cur;
    cur += 256;
    cur_left -= 128;
    /* The next frame: from here if the source has it already, else where a
     * contiguous source (a clip, a ring) will hand it over, but only inside
     * the 64 KB MMU page this frame ends in, which is surely mapped. */
    if (cur_left >= 128 || (((uintptr_t)(frame + 256) + 511) >> 16) == (((uintptr_t)(frame + 256) - 1) >> 16))
        preload(frame + 256, 512);
    return frame;
}

/* Tops the lead queue up to `target` frames from the source. */
static S3BT_AUDIO_CODE void lead_fill(unsigned target, bool pulling) {
    while (lead_n < target) {
        unsigned at = (lead_rd + lead_n) % lead_cap, space = target - lead_n;
        if (space > lead_cap - at)
            space = lead_cap - at;
        bool skip = false;
        unsigned n = produce(lead_q + 2 * at, space, pulling, &skip);
        lead_n += n;
        if (skip) {
            if (lead_edge_n < sizeof(lead_edges) / sizeof(lead_edges[0]))
                lead_edges[lead_edge_n++] = lead_taken + lead_n;
            continue;
        }
        if (n < space)
            break;
    }
}

/* Up to `want` frames from the lead queue into dst; none while it fills to
 * `lead`; fewer at a skip (*skip, as the skip is reached). */
static S3BT_AUDIO_CODE unsigned lead_take(int16_t *dst, unsigned want, unsigned lead, bool *skip) {
    if (lead_filling) {
        if (lead_n < lead || !lead_n)
            return 0;
        lead_filling = false;
    }
    if (lead_edge_n && lead_edges[0] == lead_taken) {
        memmove(lead_edges, lead_edges + 1, --lead_edge_n * sizeof(lead_edges[0]));
        *skip = true;
        return 0;
    }
    unsigned n = want < lead_n ? want : lead_n;
    if (lead_edge_n && lead_edges[0] - lead_taken < n)
        n = lead_edges[0] - lead_taken;
    unsigned first = lead_cap - lead_rd < n ? lead_cap - lead_rd : n;
    memcpy(dst, lead_q + 2 * lead_rd, first * 2 * sizeof(*dst));
    memcpy(dst + 2 * first, lead_q, (n - first) * 2 * sizeof(*dst));
    lead_drop(n);
    return n;
}

/* The lead queue's next frame where it lies, when whole and before any skip. */
static S3BT_AUDIO_CODE const int16_t *lead_frame(void) {
    if (lead_filling || lead_n < 128 || lead_cap - lead_rd < 128)
        return NULL;
    if (lead_edge_n && lead_edges[0] - lead_taken < 128)
        return NULL;
    const int16_t *frame = lead_q + 2 * lead_rd;
    lead_drop(128);
    if (lead_n >= 128 && lead_cap - lead_rd >= 128)
        preload(lead_q + 2 * lead_rd, 512);
    return frame;
}

/* One SBC frame's 128 stereo frames at the sink's rate. */
#if CONFIG_S3BT_DIAG
uint32_t s3bt_pull_cycles, s3bt_pull_calls, s3bt_player_cycles, s3bt_player_calls;
static const int16_t *player_pcm_body(int16_t pcm[256]);
/* The source pull and the whole of s3bt_player_pcm, for 'stats'. */
S3BT_AUDIO_CODE const int16_t *s3bt_player_pcm(int16_t pcm[256]) {
    uint32_t t0 = (uint32_t)esp_cpu_get_cycle_count();
    const int16_t *frame = player_pcm_body(pcm);
    s3bt_player_cycles += (uint32_t)esp_cpu_get_cycle_count() - t0;
    s3bt_player_calls++;
    return frame;
}
static S3BT_AUDIO_CODE const int16_t *player_pcm_body(int16_t pcm[256]) {
#else
S3BT_AUDIO_CODE const int16_t *s3bt_player_pcm(int16_t pcm[256]) {
#endif
    preload_finish();
    sync_source();
    asked_short = false;
    const bool pulling = source_pull || source_ptr;
    const unsigned lead = lead_frames();
    const bool queued = lead || lead_n; /* a lead set to 0 plays out what is queued */
    const unsigned history = max_period() + MATCH;
    const bool borrow = queued && lead_cap >= lead + 128u + history;
    if (!borrow)
        commit_history();
    if (queued) {
        if (__atomic_exchange_n(&lead_trim, false, __ATOMIC_ACQUIRE) && lead_n > lead + 128u) {
            commit_history();
            lead_drop(lead_n - lead - 128u); /* a lower lead: skip what is past it */
            begin_conceal();
        }
        if (lead)
            lead_fill(lead + 128u, pulling);
    }
    /* In place: a whole frame of stereo at the sink's rate, outside a fade
     * (the encoder's vector loads take any address). */
    if (!padding && !conceal_pos && fade_in_pos >= fade_in) {
        const int16_t *frame = queued ? lead_frame() : direct_frame(pulling);
        if (frame) {
            if (borrow) {
                hist_at += 128;
                borrowed += 128;
                if (borrowed > history)
                    borrowed = history;
            } else {
                hist_put(frame, 128);
            }
            return frame;
        }
    }
    commit_history();
    unsigned i = 0;
    while (i < 128) {
        bool skip = false;
        unsigned want = 128 - i;
        unsigned n =
            queued ? lead_take(pcm + 2 * i, want, lead, &skip) : produce(pcm + 2 * i, want, pulling, &skip);
        if (n) {
            resume_real();
            mix(pcm + 2 * i, n, true);
            i += n;
        }
        if (skip) {
            begin_conceal();
            continue;
        }
        if (n < want)
            break;
    }
    if (i < 128) {
        /* The source (or the lead queue) ran short: conceal; a queue fills to
         * the lead again before it plays on. */
        stop_real();
        if (queued)
            lead_filling = true;
        if (dry && pad_frames < UINT32_MAX - 128u)
            pad_frames += 128u - i;
        mix(pcm + 2 * i, 128 - i, false);
    }
    return pcm;
}

/* ESP-IDF controller startup and shutdown need an internal stack: they run
 * with the cache disabled (PHY calibration data and the controller's flash
 * work), so this stack can never be in PSRAM. The device manager has a PSRAM
 * stack and hands radio on/off to this task. It is created once, in
 * s3bt_start_ex, on a static stack in internal .bss (the configured stack, or
 * one internal allocation at start when s3bt_tasks_cfg_t asks for more than
 * Kconfig's CONFIG_S3BT_RADIO_STACK), and then waits: turning the radio on or
 * off allocates nothing. The store's internal-stack calls (bt_store.c) run on
 * it too (s3bt_run_internal), so they allocate nothing either. */
typedef struct {
    void (*fn)(void *);
    void *arg;
} radio_work_t;

static TaskHandle_t radio_worker;
static radio_work_t radio_request;
static StaticTask_t radio_tcb;
static StackType_t radio_stack[(CONFIG_S3BT_RADIO_STACK + sizeof(StackType_t) - 1) / sizeof(StackType_t)];
/* Completion is a semaphore, not the caller's task notification: the lmp
 * task's notification is given from the radio interrupt at any time. */
static StaticSemaphore_t radio_lock_storage, radio_done_storage;
static SemaphoreHandle_t radio_lock, radio_done;

static void radio_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        radio_work_t work = radio_request;
        work.fn(work.arg);
        xSemaphoreGive(radio_done);
    }
}

static StackType_t *radio_stack_at; /* radio_stack, or the one larger allocation (made once) */
static uint32_t radio_stack_bytes;
static int radio_core; /* the core the worker was made on */

/* The worker's lock, made once and kept: a park deletes the worker, never the lock. (Made anew with each
 * worker, and a park's own take of it never given back, the parking task -- an application's, any -- was
 * counted as holding a mutex for good, and FreeRTOS gives a lent priority back only to a task that holds
 * none: it kept the first one lent to it for ever.) */
static void radio_lock_make(void) {
    static portMUX_TYPE once = portMUX_INITIALIZER_UNLOCKED;
    if (radio_lock)
        return;
    portENTER_CRITICAL(&once);
    if (!radio_lock) {
        radio_done = xSemaphoreCreateBinaryStatic(&radio_done_storage);
        radio_lock = xSemaphoreCreateMutexStatic(&radio_lock_storage);
    }
    portEXIT_CRITICAL(&once);
}

/* (radio_lock held) */
static bool radio_worker_make(void) {
    if (radio_worker)
        return true;
    const s3bt_place_t *at = s3bt_task_place(S3BT_TASK_RADIO);
    if (!radio_stack_at) {
        radio_stack_at = radio_stack;
        radio_stack_bytes = sizeof radio_stack;
        if (at->stack > sizeof radio_stack &&
            s3bt_internal_may_take(at->stack)) { /* (the manager's lend: no floor) */
            StackType_t *big = heap_caps_malloc(at->stack, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            if (big) { /* (none: the Kconfig size rather than no radio) */
                radio_stack_at = big;
                radio_stack_bytes = at->stack;
            }
        }
    }
    radio_core = at->core;
    radio_worker = xTaskCreateStaticPinnedToCore(radio_task, "s3-classic", radio_stack_bytes, NULL, at->prio,
                                                 radio_stack_at, &radio_tcb, at->core);
    return radio_worker != NULL;
}

static bool radio_worker_start(void) {
    radio_lock_make();
    xSemaphoreTake(radio_lock, portMAX_DELAY);
    const bool ok = radio_worker_make();
    xSemaphoreGive(radio_lock);
    return ok;
}

/* Before a radio on: the worker made again on the controller's core when it is chosen another
 * (s3bt_controller_core). Its lock held, it is idle: suspended, off both cores, then deleted (at once: it is
 * running nowhere, so its static TCB and stack are free) and made again on the same TCB and stack. */
static void radio_worker_follow(void) {
    const int core = s3bt_controller_core();
    if (!radio_worker || radio_core == core)
        return;
    xSemaphoreTake(radio_lock, portMAX_DELAY);
    TaskHandle_t t = radio_worker;
    if (!t) { /* (parked meanwhile: made on the core chosen at its next use) */
        xSemaphoreGive(radio_lock);
        return;
    }
    vTaskSuspend(t);
    for (int c = 0; c < portNUM_PROCESSORS; c++)
        while (xTaskGetCurrentTaskHandleForCore(c) == t)
            taskYIELD();
    vTaskDelete(t);
    radio_core = core;
    radio_worker = xTaskCreateStaticPinnedToCore(radio_task, "s3-classic", radio_stack_bytes, NULL,
                                                 s3bt_task_place(S3BT_TASK_RADIO)->prio, radio_stack_at,
                                                 &radio_tcb, core);
    xSemaphoreGive(radio_lock);
}

#if CONFIG_S3BT_PARK
/* The radio off and the library idle (its device manager parked): the radio
 * worker, whose task lives in the library's statics, is deleted (made again
 * at the next use). True: nothing of the library runs or is linked into its
 * statics until the app calls it again. */
extern volatile bool s3bt_manager_parked;
extern bool s3bt_lmp_parked(void);
extern bool s3bt_events_idle(void); /* (events.c: "power off" itself may still be on its way to the app) */
bool s3bt_park(void) {
    if (!s3bt_manager_parked || !s3bt_lmp_parked() || !s3bt_events_idle())
        return false;
    if (radio_worker) {
        if (xSemaphoreTake(radio_lock, 0) != pdTRUE)
            return false;
        TaskHandle_t t = radio_worker;
        radio_worker = NULL;
        vTaskDelete(t);
        xSemaphoreGive(radio_lock); /* (whoever waited for it makes the worker again) */
    }
    return s3bt_manager_parked && s3bt_events_idle();
}
#endif

bool s3bt_run_internal(void (*fn)(void *), void *arg) {
    if (radio_worker && xTaskGetCurrentTaskHandle() == radio_worker) {
        fn(arg);
        return true;
    }
    radio_lock_make();
    xSemaphoreTake(radio_lock, portMAX_DELAY);
    if (!radio_worker_make()) {
        xSemaphoreGive(radio_lock);
        return false;
    }
    radio_request = (radio_work_t){fn, arg};
    xTaskNotifyGive(radio_worker);
    xSemaphoreTake(radio_done, portMAX_DELAY);
    xSemaphoreGive(radio_lock);
    return true;
}

typedef struct {
    bool enable, ok;
} radio_change_t;

static void radio_change(void *arg) {
    radio_change_t *c = arg;
    c->ok = c->enable ? s3bt_radio_init() : s3bt_radio_shutdown();
}

static bool change_radio(bool enable) {
    radio_change_t c = {enable, false};
    return s3bt_run_internal(radio_change, &c) && c.ok;
}

/* The app's room for the controller (weak; none: always room): phase 1 before
 * a radio on (false: no room, the radio stays off and nothing is started),
 * 2 after it came on, 0 after a failed on or an off (what phase 1 took is
 * given back). */
extern bool s3bt_radio_room(int phase) __attribute__((weak));
static bool room(int phase) {
    return !s3bt_radio_room || s3bt_radio_room(phase);
}

static bool radio_on(void) {
    radio_worker_follow();
    if (change_radio(true)) {
        room(2);
        return true;
    }
    room(0);
    return false;
}

bool s3bt_player_stop_radio(void) {
    bool ok = change_radio(false);
    if (ok)
        room(0);
    return ok;
}

bool s3bt_player_start_radio(void) {
    if (!room(1)) {
        printf("[s3bt] radio on refused: no room for the controller (the radio stays off)\n");
        return false;
    }
    /* After a route change the mixer may still own blocks from this pool. */
    if (pool)
        return radio_on();
    /* 16-byte aligned (as every batch then is) for the in-place frames. */
    pool = heap_caps_aligned_calloc(16, (BLOCKS + 1) * S3BT_PCM_BATCH_MAX_SAMPLES, sizeof(int16_t),
                                    S3BT_CAPS_PCM);
    if (!pool) {
        room(0);
        return false;
    }
    if (lead_alloc_ms > 0) {
        /* For 48 kHz: the lead, one SBC frame over it and one of room. */
        unsigned cap = ((unsigned)lead_alloc_ms * 48u + 255u) / 128u * 128u + 128u;
        lead_q = heap_caps_aligned_calloc(16, cap * 2u, sizeof(int16_t), S3BT_CAPS_PCM);
        if (!lead_q) {
            heap_caps_free(pool);
            pool = NULL;
            room(0);
            return false;
        }
        lead_cap = cap;
    }
    for (unsigned i = 0; i < BLOCKS; i++)
        slots[i].pcm = pool + i * S3BT_PCM_BATCH_MAX_SAMPLES;
    consumer.pcm = pool + BLOCKS * S3BT_PCM_BATCH_MAX_SAMPLES;
    if (radio_on())
        return true;
    heap_caps_free(pool);
    pool = NULL;
    heap_caps_free(lead_q);
    lead_q = NULL;
    lead_cap = 0;
    memset(&consumer, 0, sizeof(consumer));
    memset(slots, 0, sizeof(slots));
    return false;
}

void s3bt_start(void) {
    s3bt_start_ex(NULL);
}

void s3bt_start_ex(const s3bt_start_cfg_t *cfg) {
    if (cfg && cfg->volume >= 0)
        s3bt_set_volume(cfg->volume);
    if (cfg && cfg->lead_ms) {
        lead_alloc_ms = cfg->lead_ms < 0 ? 0 : cfg->lead_ms;
        lead_ms_set = (unsigned)lead_alloc_ms;
    }
    bool enabled = !cfg || cfg->powered;
    s3bt_tasks_configure(cfg ? &cfg->tasks : NULL);
    radio_worker_start();
    s3bt_diag_start();
    const s3bt_place_t *at = s3bt_task_place(S3BT_TASK_DEVICES);
    xTaskCreatePinnedToCoreWithCaps(s3bt_device_manager, "br-devices", at->stack, (void *)(uintptr_t)enabled,
                                    at->prio, NULL, at->core, S3BT_CAPS_STACK);
}
