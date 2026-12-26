/* SPDX-License-Identifier: MIT */
#include "br_air.h"
#include "s3bt_identity.h"
#include "page_plan.h"
#include "br_crypto.h"
#include "br_hop.h"
#include "br_inq_carrier.h"
#include "br_l2cap_avdtp.h"
#include "br_lmp.h"
#include "esp_bt.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "s3bt_requirements.h"
static uint64_t peer_code;
static uint8_t peer_address[6];
static unsigned peer_ulap;
static uint8_t trains[32], response_hops[32];
#include "soc/soc.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "player.h"
#include "devices.h"
#include "events.h"
#include "s3bt.h"
#include "fixed_sbc.h"
#include "br_rate.h"
#include "media_slots.h"
#include "br_starve.h"
#include "br_budget.h"
#include "br_quality.h"
#include "s3bt_tasks.h"
#include "move_gate.h"
#include "esp_intr_alloc.h"
#include "soc/interrupts.h"

/* The ROM controller normally registers a cache-off ISR. Our callbacks
 * execute flash code and use PSRAM, so IDF must mask this radio interrupt
 * during flash operations just as it masks the flash-only controller. */
#if CONFIG_S3BT_ISR_OWN_STACK
/* (isr_stack.S) the hop onto the radio interrupt's own stack: {fn, arg, top} */
typedef struct {
    intr_handler_t fn;
    void *arg;
    void *top;
} s3bt_isr_hop_t;
#define S3BT_ISR_HOPS 6
static s3bt_isr_hop_t s3bt_isr_hops[S3BT_ISR_HOPS];
static uint32_t s3bt_isr_stack[(CONFIG_S3BT_ISR_STACK + 15) / 16 * 4] __attribute__((aligned(16)));
void s3bt_isr_hop(void *hop);
#endif
/* The linker wraps the whole application, including NimBLE's controller.
 * Only change interrupt flags while Classic brings up its own controller. */
static _Atomic bool starting_classic;
extern esp_err_t __real_esp_intr_alloc(int, int, intr_handler_t, void *, intr_handle_t *);
esp_err_t __wrap_esp_intr_alloc(int source, int flags, intr_handler_t fn, void *arg, intr_handle_t *handle) {
    if (starting_classic && source >= ETS_BT_MAC_INTR_SOURCE && source <= ETS_RWBLE_NMI_SOURCE) {
        flags &= ~ESP_INTR_FLAG_IRAM;
#if CONFIG_S3BT_ISR_OWN_STACK
        /* The handler runs on the library's own stack (isr_stack.S): the radio's
         * interrupts are all of one level, so they never nest in each other and
         * share one stack; what nests above them runs on it too. */
        for (int i = 0; i < S3BT_ISR_HOPS; i++) {
            s3bt_isr_hop_t *h = &s3bt_isr_hops[i];
            if (h->fn == NULL || (h->fn == fn && h->arg == arg)) {
                h->fn = fn;
                h->arg = arg;
                h->top = (uint8_t *)s3bt_isr_stack + sizeof s3bt_isr_stack;
                return __real_esp_intr_alloc(source, flags, s3bt_isr_hop, h, handle);
            }
        }
#endif
    }
    return __real_esp_intr_alloc(source, flags, fn, arg, handle);
}
#include "s3bt_mem.h"
#include "esp_memory_utils.h"
#include "s3bt_diag.h"
#include "s3bt_log.h"
#include "esp_rom_sys.h"
/* Radio-side trace lines: off by default, since several are printed from
 * controller callbacks where console output disturbs slot timing. */
#if CONFIG_S3BT_DIAG && CONFIG_S3BT_RADIO_TRACE
#define RF_PRINT printf
#define RF_LINE puts
#else
#define RF_PRINT(...)                                                                                        \
    do {                                                                                                     \
        if (0)                                                                                               \
            printf(__VA_ARGS__);                                                                             \
    } while (0)
#define RF_LINE(s)                                                                                           \
    do {                                                                                                     \
        if (0)                                                                                               \
            puts(s);                                                                                         \
    } while (0)
#endif
/* The S3 controller's platform log is independent of ESP_LOG. Its scheduler
 * calls ets_printf in the slot callback at level 1 and above. */
/* Compile observation-only writes out of the player ISR. AFH measurements,
 * queue flow control and adaptive SBC delivery counters remain live. */
#if CONFIG_S3BT_DIAG
#define RF_STAT(expr)                                                                                        \
    do {                                                                                                     \
        expr;                                                                                                \
    } while (0)
#define RF_LOG printf
#else
#define RF_STAT(expr)                                                                                        \
    do {                                                                                                     \
        if (0) {                                                                                             \
            expr;                                                                                            \
        }                                                                                                    \
    } while (0)
#define RF_LOG(...)                                                                                          \
    do {                                                                                                     \
        if (0)                                                                                               \
            printf(__VA_ARGS__);                                                                             \
    } while (0)
#endif
extern void bt_plf_set_log_level(int level);
extern uintptr_t *r_plf_funcs_p;
static QueueHandle_t responses;
typedef struct {
    uint16_t opcode;
    uint8_t status, len, result[24];
} reply_t;
static void ready(void) {
}
static int receive(uint8_t *p, uint16_t n) {
    reply_t r = {0};
    if (n < 7 || p[0] != 4 || p[1] != 14)
        return 0;
    r.opcode = p[4] | p[5] << 8;
    r.status = p[6];
    r.len = n - 7 > sizeof r.result ? sizeof r.result : n - 7;
    memcpy(r.result, p + 7, r.len);
    xQueueSend(responses, &r, 0);
    return 0;
}
static esp_vhci_host_callback_t cb = {ready, receive};
static int cmd(unsigned op, const uint8_t *args, int len) {
    if (len < 0 || len > 255)
        return -3;
    uint8_t p[259] = {1, op, op >> 8, len};
    if (len)
        memcpy(p + 4, args, len);
    for (int i = 0; !esp_vhci_host_check_send_available(); i++) {
        if (i >= 100)
            return -1;
        vTaskDelay(1);
    }
    esp_vhci_host_send_packet(p, len + 4);
    reply_t r;
    TickType_t remaining = pdMS_TO_TICKS(1000);
    TimeOut_t deadline;
    vTaskSetTimeOutState(&deadline);
    do {
        if (!xQueueReceive(responses, &r, remaining))
            return -2;
        if (r.opcode == op)
            break;
        if (xTaskCheckForTimeOut(&deadline, &remaining))
            return -2;
    } while (true);
    if (r.status)
        s3bt_logf("[s3bt] HCI %04x refused: status %02x\n", op, r.status);
    RF_PRINT("RF HCI %04x status %02x result", op, r.status);
    for (int i = 0; i < r.len; i++)
        RF_PRINT(" %02x", r.result[i]);
    RF_LINE("");
    return r.status;
}
extern uintptr_t *r_ip_funcs_p;
extern int r_sch_arb_insert(void *);
extern void r_sch_prog_push(void *);
static struct row {
    uint32_t t, len, cb;
    uint16_t fine;
    uint8_t idx, type;
} rows[96];
static volatile unsigned nr;
static void log_evt(void *p, unsigned type) {
    return;
    unsigned i = nr;
    if (i >= 96)
        return;
    uint32_t *w = p;
    unsigned char *b = p;
    rows[i] = (struct row){
        w[1], w[type ? 4 : 3], type ? w[6] : w[0], ((uint16_t *)p)[4], type ? b[22] : b[24], type};
    nr = i + 1;
}
static bool adv_known, scan_known;
static uint32_t adv_t, scan_t;
static volatile bool media_active;
static volatile bool live;
static volatile bool inquiry, changing_peer;
/* The controller task and its ISR are pinned to the same core. */
enum { DETACH_IDLE, DETACH_REQUESTED, DETACH_SENT, DETACH_ACKED };
static volatile unsigned detach_state;
static int64_t reuse_after_us; /* LT_ADDR 1 following an unacknowledged detach */
/* Half-slots are 312.5 us, ROM reservation lengths are half-us. */
enum { reply_fine_after_dh3 = 120, media_period_hs = 12, inquiry_period_hs = 6 };
#if CONFIG_S3BT_MEDIA_DH5
/* 5-slot media packets (media_slots.h): the cadence is at least MS_DH5_MIN_INTERVAL while the peer allows
 * them. After a DH5 the reply window opens at the reply slot itself: the longest DH5 request ends 1065 us
 * before it (media_slots.h, test/dh5_test.c), more room than the 168-byte DH3 that needed no fine offset (343
 * us); the A full DH5 needs no extra offset. */
static unsigned media_interval(void);
#define media_event_interval media_interval()
#else
#define media_event_interval media_period_hs
#endif
#define inquiry_interval inquiry_period_hs
enum {
    inquiry_rx_window = 1500 /* half-us */,
    idle_media_interval = 48,
    one_slot = MS_ONE_SLOT,
    three_slots = MS_THREE_SLOTS,
    five_slots = MS_FIVE_SLOTS
};
/* r_rwble_isr on the ERROR interrupt (INTSTAT bit 8) reads ERRORTYPESTAT (0x60031060) and calls
 * r_ip_funcs_p[0x744/4] with it; only when that slot is empty does it assert ("rwble.c 513"). The
 * handler must be installed in every build. Diagnostic builds also record the error. */
#if CONFIG_S3BT_DIAG
static volatile unsigned controller_errors;
static volatile uint32_t controller_error_bits, controller_fsm_error;
#endif
static uintptr_t previous_error_hook;
static S3BT_ISR_COLD void controller_error(uint32_t type) {
#if CONFIG_S3BT_DIAG
    controller_errors++;
    controller_error_bits |= type;
    controller_fsm_error = *(volatile uint32_t *)0x600312dc;
#else
    (void)type;
#endif
}
static volatile bool peer_wide;
#if CONFIG_S3BT_MEDIA_DH5
static volatile bool peer_five; /* the peer allows our packets 5 slots (LMP_max_slot 5) */
static unsigned exchange_width(void) {
    return live && media_active && peer_wide ? (peer_five ? five_slots : three_slots) : one_slot;
}
static unsigned media_interval(void) {
    return ms_media_interval(peer_wide && peer_five ? five_slots : three_slots, media_period_hs);
}
#else
static unsigned exchange_width(void) {
    return live && media_active && peer_wide ? three_slots : one_slot;
}
#endif
static bool exchange_has_work(void);

/* s3bt_set_identity: what the link manager announces and pairs with. */
static char s3bt_local_name[32] = CONFIG_S3BT_DEVICE_NAME, s3bt_local_pin[17] = CONFIG_S3BT_PIN;
bool s3bt_set_identity(const char *name, const char *pin) {
    if (name && (!name[0] || strlen(name) >= sizeof s3bt_local_name))
        return false;
    if (pin && (!pin[0] || strlen(pin) >= sizeof s3bt_local_pin))
        return false;
    if (name)
        snprintf(s3bt_local_name, sizeof s3bt_local_name, "%s", name);
    if (pin)
        snprintf(s3bt_local_pin, sizeof s3bt_local_pin, "%s", pin);
    return true;
}

/* The quality level (s3bt_set_quality) and the power user's overrides
 * (s3bt_set_codec_prefs), resolved field by field by br_quality_resolve; the
 * profile order follows the rate rule (host/br_quality.h). */
static s3bt_codec_prefs_t prefs = {.allow_mono = true};
static int quality_level = BR_QUALITY_DEFAULT;
uint32_t s3bt_cpu_cycles[S3BT_CPU_COUNT];
uint32_t s3bt_isr_depth;
/* Stream-task cycles per SBC frame (PCM in, conversion, SBC) by mode, stereo
 * then mono: modelled from instruction counts until a stream measures it. */
static uint32_t frame_cycles[2] = {24000, 13500};
static uint8_t profile_list[9];
static uint32_t profile_hz(uint8_t p) {
    return p & 0x80 ? 16000 : p & 0x40 ? 32000 : p & 0x20 ? 44100 : 48000;
}
/* Thousandths of a core the stream task spends on a profile's PCM and SBC
 * (the advanced budget's model): SBC frames at the measured cycles a frame,
 * plus the resampler from the source's rate, priced by the cost table
 * against the SBC frame it was measured beside. */
static uint32_t profile_permille(uint8_t p, uint32_t source_hz) {
    uint32_t fc = frame_cycles[(p & 0x08) ? 1 : 0], hz = profile_hz(p);
    uint64_t cycles = (uint64_t)fc * hz / 128u;
    if (source_hz)
        cycles += (uint64_t)br_quality_rs_insn128(source_hz, hz) * fc / BR_QUALITY_SBC_REF_INSN * hz / 128u;
    return (uint32_t)(cycles * 1000u / ((uint64_t)esp_rom_get_cpu_ticks_per_us() * 1000000u));
}
/* The rest of the library's cost (radio hooks, E0, packets) at the quality
 * floor, learned when a stream's floor cost more than the advanced budget
 * (S3BT_EVT_BUDGET): the next stream's profiles must fit their own cost plus
 * this. 0 until then; cleared when the budget changes. */
static uint32_t budget_overhead;
static unsigned build_profiles(int level, const s3bt_codec_prefs_t *c, uint8_t *out) {
    br_quality_eff_t q = br_quality_resolve(level, c);
    uint32_t source_hz = s3bt_player_source_hz();
    uint8_t all[9];
    unsigned total = br_quality_profiles(&q, source_hz, all), n = 0;
    if (!q.cpu_budget_permille) {
        memcpy(out, all, sizeof all);
        return total;
    }
    uint8_t cheapest = 0;
    for (unsigned i = 0; i < total; i++) {
        uint32_t cost = profile_permille(all[i], source_hz);
        if (!cheapest || cost < profile_permille(cheapest, source_hz))
            cheapest = all[i];
        if (cost + budget_overhead <= q.cpu_budget_permille)
            out[n++] = all[i];
    }
    if (!n && cheapest)
        out[n++] = cheapest;
    out[n] = 0;
    return n;
}
static const uint8_t *codec_profiles(void) {
    build_profiles(quality_level, &prefs, profile_list);
    return profile_list;
}
bool s3bt_set_codec_prefs(const s3bt_codec_prefs_t *c) {
    uint8_t list[9];
    if (!c || !build_profiles(quality_level, c, list))
        return false;
    if (c->bitpool_min && c->bitpool_max && c->bitpool_min > c->bitpool_max)
        return false;
    if (c->quality_floor_bitpool > 250)
        return false;
    if (c->cpu_budget_permille != prefs.cpu_budget_permille)
        budget_overhead = 0;
    prefs = *c;
    return true;
}
bool s3bt_set_quality(int level) {
    if (level < BR_QUALITY_MIN || level > BR_QUALITY_MAX)
        return false;
    quality_level = level;
    return true;
}
int s3bt_quality(void) {
    return quality_level;
}
void s3bt_get_codec_prefs(s3bt_codec_prefs_t *c) {
    *c = prefs;
}

/* Link power saving (Kconfig "Link power saving"). The Classic CLK is the
 * ROM's half-slot counter, so every time below is in half-slots and keeps
 * running across slow polling and sniff: hopping, AFH instants and the E0
 * clock input need nothing special. */
enum {
    clock_mask = 0x0fffffffu,
    idle_exchange = 20,
    activity_hold = 3200 /* 1 s: stay at the full rate after traffic */
};
#ifndef CONFIG_S3BT_IDLE_POLL_SLOTS
#define CONFIG_S3BT_IDLE_POLL_SLOTS 10
#endif
#ifndef CONFIG_S3BT_LINK_LOSS_MS
#define CONFIG_S3BT_LINK_LOSS_MS 4000
#endif
static uint32_t heard_clk; /* the last exchange whose reply was decoded */
/* Why a link was given up for its silence, kept by the radio's interrupt for the manager to say (link_lost).
 * Clocks of 312.5 us. */
static struct {
    uint32_t quiet, up; /* since the last reply decoded; since the link came up */
    uint16_t polls_left;
    bool slow, told;
} given_up = {.told = true};
static uint32_t link_up_clk;
static uint32_t activity_clk; /* the last payload either way */
static bool slow_polling;     /* the booked interval is slower than the full rate */
/* Sniff, written by the manager task under sniff_lock and by the radio
 * callbacks, which run on the same core. */
static volatile bool sniff_on;
static br_sniff_params_t sniff_cfg, sniff_staged;
static bool sniff_staged_ok;
static uint32_t sniff_anchor; /* the anchor of the latest booked anchor exchange */
#if CONFIG_S3BT_SNIFF
static portMUX_TYPE sniff_lock = portMUX_INITIALIZER_UNLOCKED;
#endif

/* Part B 8.7.1: anchors where CLK27-1 mod Tsniff = Dsniff, or with CLK27
 * inverted under initialization 2. Tsniff and Dsniff are even, so every
 * anchor is a central transmit slot (CLK1-0 = 00). */
static uint32_t sniff_slot(uint32_t clock) {
    return ((clock >> 1) ^ (sniff_cfg.init2 ? 1u << 26 : 0u)) & 0x07ffffffu;
}
static bool is_sniff_anchor(uint32_t clock) {
    return !(clock & 3u) && sniff_slot(clock) % sniff_cfg.t == sniff_cfg.d;
}
static uint32_t sniff_next_anchor(uint32_t after) {
    uint32_t s = (sniff_slot(after) + 1u) & 0x07ffffffu;
    s = (s + (sniff_cfg.d + sniff_cfg.t - s % sniff_cfg.t) % sniff_cfg.t) & 0x07ffffffu;
    return ((s ^ (sniff_cfg.init2 ? 1u << 26 : 0u)) << 1) & clock_mask;
}
/* One exchange per anchor; a second inside the attempt window (attempt
 * receive slots = 4 half-slots each) only when a packet waits. */
static S3BT_ISR_CODE unsigned sniff_interval(uint32_t clock) {
    uint32_t into = (clock - sniff_anchor) & clock_mask;
    if (exchange_has_work() && into + idle_exchange < 4u * sniff_cfg.attempt)
        return idle_exchange;
    uint32_t next = sniff_next_anchor((clock + 16u) & clock_mask);
    return (next - (clock & ~3u)) & clock_mask;
}
static unsigned idle_interval(uint32_t clock) {
    const unsigned slow = (2u * CONFIG_S3BT_IDLE_POLL_SLOTS) & ~3u;
    if (slow > idle_exchange && !exchange_has_work() && ((clock - activity_clk) & clock_mask) > activity_hold)
        return slow;
    return idle_exchange;
}
#include "page_backoff.h" /* (the sweep's halves: with or without the trains' gaps) */
#if CONFIG_S3BT_PAGE_BACKOFF
#endif
/* Told when the radio starts or stops a page train or an exchange stream: an application may hold
 * hot code close (cache lock) only while the radio's interrupt is busy */
void s3bt_radio_busy(bool paging) __attribute__((weak));
static bool focused_page;
static page_first_t first_plan;
static bool first_pair;
static unsigned first_sent, first_acks, first_missed;
static bool first_enabled(void) {
#if CONFIG_S3BT_FIRST_SLOT_PAGE
    return true;
#else
    return false;
#endif
}
static unsigned page_retries, page_late, last_late_hs;
static unsigned hinted_ids, predicted_ids, blind_ids;
static uint32_t observed_phases;
static S3BT_ISR_CODE unsigned central_interval(uint32_t clock) {
    if (inquiry)
        return inquiry_interval;
    if (live && sniff_on)
        return sniff_interval(clock);
    if (live && media_active)
        return exchange_has_work() ? media_event_interval : idle_media_interval;
    if (live)
        return idle_interval(clock);
    if (first_plan.active || first_pair)
        return PAGE_FIRST_PERIOD_HS;
    /* An 8 half-slot request can be delayed by the ROM arbiter:
     * that misses the next valid page-response boundary. Keep the
     * established 12/16 cadence even when using a clock estimate. */
    unsigned base = 12u;
    return (clock & 16) ? base + 4u : base;
}
/* With slow polling or sniff, supervision is by time since the last
 * decoded reply (S3BT_LINK_LOSS_MS, at least six sniff intervals). */
static void poll_left_refill(void);
static bool link_lost(uint32_t clock, unsigned polls_left) {
    if (!slow_polling)
        return !polls_left;
    uint32_t limit = CONFIG_S3BT_LINK_LOSS_MS * 16u / 5u;
    if (sniff_on && 12u * sniff_cfg.t > limit)
        limit = 12u * sniff_cfg.t;
    return ((clock - heard_clk) & clock_mask) > limit;
}

static bool native_tx;
static unsigned media_naks; /* a reply heard to a media fragment, ARQN=NAK */
static unsigned engine_tx[2], engine_ack[2], engine_freq;
static volatile uint16_t *engine_cs;
static uint16_t cs_saved[4], desc_saved[3];

/* The ROM submits the TX and RX activities independently. Its arbiter can
 * move a late request. Book RX from the previous *requested* exchange,
 * even when the next TX has not yet been submitted. */
/* ESP32-S3 r_rwip_time_get returns the half-slot counter and fractional
 * half-us in its two result registers. r_sch_arb_insert clamps requests
 * earlier than controller time + rwip_prog_delay + 1000 half-us. */
typedef struct {
    uint32_t hs, fine;
} rom_clock_t;
extern rom_clock_t r_rwip_time_get(void);
extern uint8_t rwip_prog_delay;
/* Central TX bookings asked of the ROM arbiter while the link is set up, and
 * those it granted (the share of exchanges that can happen at all). */
static unsigned setup_books, setup_granted;
static bool rx_booked;
static uint32_t booked_rx_slot;
static uint32_t next_reply_slot(void) {
    const uint32_t mask = 0x0fffffffu;
    uint32_t rx = (adv_t + exchange_width()) & mask;
    const unsigned period = inquiry ? inquiry_interval : media_event_interval;
    uint32_t next = (rx + period) & mask;
    if (rx_booked) {
        next = (booked_rx_slot + period) & mask;
        if (((next - rx) & mask) >= 0x08000000u)
            next = rx;
    }
    rom_clock_t now = r_rwip_time_get();
    uint32_t earliest = (now.hs + rwip_prog_delay + (now.fine + 1000) / 625 + 1) & mask;
    uint32_t late_by = (earliest - next) & mask;
    if (late_by && late_by < 0x08000000u) {
        unsigned intervals = (late_by + period - 1) / period;
        S3BT_DIAG_EVENT(S3BT_E_SLOT_LATE);
        next = (next + intervals * period) & mask;
    }
    return next;
}

static S3BT_ISR_CODE int arb(void *p) {
    uint32_t *w = p;
    bool adv = w[6] == 0x40004038;
    if (!media_active && !inquiry)
        rx_booked = false;
    uint32_t request = 0;
    unsigned interval = 0;
    if (adv) {
        if (adv_known) {
            interval = central_interval(adv_t);
            w[1] = (adv_t + interval) & 0x0fffffffu;
        }
#if CONFIG_S3BT_MEDIA_DH5
        w[4] = ms_tx_reserve(exchange_width());
#else
        w[4] = exchange_width() == three_slots ? 3550 : 1000;
#endif
    } else if (adv_known) {
        request = (media_active || inquiry) ? next_reply_slot() : (adv_t + exchange_width()) & 0x0fffffffu;
        w[1] = request;
        /* Allow the embedded Classic prefix, remote turnaround and the
         * emulated advertising payload to finish inside the receive window. */
        /* The inquiry RX-test window never ends by itself: a short reservation lets the ROM book the next one
         * an ID later (at 5000 only every third ID had a window). The FHS ends 634 us after the anchor. */
        w[4] = media_active                      ? 1700
               : inquiry                         ? inquiry_rx_window
               : first_plan.active || first_pair ? 2100
                                                 : 5000;
        /* A full DH3 requires a 60 us offset to capture the reply. */
        ((uint16_t *)p)[4] = exchange_width() == three_slots ? reply_fine_after_dh3 : 0;
    }
    int r = r_sch_arb_insert(p);
    if (r)
        S3BT_DIAG_EVENT(S3BT_E_SLOT_REFUSED);
    if (adv && live && !media_active) {
        setup_books++;
        setup_granted += !r;
    }
    if (r == 0) {
        log_evt(p, 1);
        if (adv) {
            adv_t = w[1];
            adv_known = true;
            bool slow = live && (sniff_on || (!media_active && interval > idle_exchange));
            if (slow_polling && !slow)
                poll_left_refill();
            slow_polling = slow;
            if (sniff_on && is_sniff_anchor(adv_t & ~3u))
                sniff_anchor = adv_t & ~3u;
        } else {
            if (media_active || inquiry) {
                booked_rx_slot = request;
                rx_booked = true;
            }
            scan_t = w[1];
            scan_known = true;
        }
    }
    return r;
}
static volatile uint16_t *(*map)(unsigned);
/* The exchange memory's base when map() is base + offset (checked at radio
 * start), so the per-event descriptor scan needs no ROM call per buffer. */
static volatile uint8_t *em_base, *em_low, *em_cs;
static unsigned pairs, last_rx_t;
static S3BT_BSS_LINK page_hint_t page_hints[PAGE_HINT_COUNT]; /* (paging only: PSRAM with the link class) */
static uint32_t focus_offset, focus_duration;
static unsigned fhs_gaps[5]; /* 1.25 ms units, from the ID to the first FHS */
extern uint8_t *p_lld_env;
static int (*prev_check)(unsigned);
static uint16_t ptr[10];
static uint32_t rx_prefix[10];
static unsigned changed, headers, buffers;
static volatile unsigned stage;
static unsigned page_shift = 6, page_ble_channel;
static unsigned response_shift(unsigned window) {
    (void)window;
    return page_shift;
}
static uint64_t local_sync;
static bool last_poll, probing_without_id;
static unsigned unobserved_probes, confirmed_without_id;
static unsigned poll_count, poll_left, poll_hits, hec_hits, hec_types;
static S3BT_ISR_CODE void poll_left_refill(void) {
    if (poll_left < 400)
        poll_left = 400;
}
static unsigned fhs_count, ack_count;
/* RF_STAT discards these counters when diagnostics are disabled. */
static S3BT_BSS_LINK struct { /* (diagnostics, inquiry/paging only: the link class) */
    unsigned prog_tx, prog_rx, muted, rx_end[4], timer, ready, buffered, sync_hi, sync_lo, queued, reports,
        extract_fail, crc_fail, not_fhs;
    uint16_t sample[4][10];
    unsigned samples;
} inq_diag;
/* Paging and link evidence, same rules as inq_diag. */
static S3BT_BSS_LINK struct { /* (diagnostics, inquiry/paging only: the link class) */
    unsigned tx, rx, changed, ids, fhs, fhs_acked, polls, poll_sync, hec_ok, crc_ok, live;
    uint16_t sample[6][2];
    unsigned samples;
    uint32_t types;
} pg_diag;
#if CONFIG_S3BT_DIAG
/* Connected-link polls and decoded replies by link mode (0 full rate, 1 slow polling, 2 sniff), and how
 * many polls listened through a shifted ("late") window. */
static struct {
    unsigned polls[3], replies[3], crc_ok[3], late_polls, late_replies;
    bool last_late;
} link_diag;
static unsigned link_mode(void);
#endif
static uint32_t poll_rx_clk;
/* The radio task owns sequence numbers. The protocol task owns the LMP state.
 */
typedef struct {
    unsigned generation;
    uint8_t n, llid, d[27];
    bool more;
} lmp_msg_t;
static QueueHandle_t lmp_tx, lmp_rx;
static TaskHandle_t manager_handle;
/* The lmp task parked while the radio is off (s3bt_radio_shutdown -> s3bt_radio_init): blocked with no
 * time-out, it wakes nothing and reads none of the library's statics, which an app may lend out while the
 * radio is off (s3bt_park). Its gate is outside them (.noinit): before, it polled every 40 ms with the radio
 * off, and an app's lent statics (pcm_lock overwritten) hung it in a critical section. */
#define LMP_PARK 0x504B4C4Du
static __NOINIT_ATTR volatile uint32_t lmp_gate, lmp_parked;
bool s3bt_lmp_parked(void) {
    return !manager_handle || lmp_parked == LMP_PARK;
}
/* Task-context notifiers of a movable task (lmp, br-streams) inside their read-and-notify: a moved task's old
 * handle is freed only with none (move_gate.h). Interrupts are covered by the tick the freeing waits. */
static uint32_t handle_users;
static void notify_task(TaskHandle_t *h) {
    __atomic_add_fetch(&handle_users, 1, __ATOMIC_SEQ_CST);
    TaskHandle_t t = __atomic_load_n(h, __ATOMIC_SEQ_CST);
    if (t)
        xTaskNotifyGive(t);
    __atomic_sub_fetch(&handle_users, 1, __ATOMIC_SEQ_CST);
}
static bool waiting_for_pcm, waiting_for_space;
static int64_t fill_deadline_us;
static bool priming_pcm;

void s3bt_radio_pcm_ready(void) {
    if (__atomic_load_n(&waiting_for_pcm, __ATOMIC_ACQUIRE))
        notify_task(&manager_handle);
}

static S3BT_ISR_CODE void wake_manager_from_isr(void) {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(manager_handle, &woken);
    if (woken)
        portYIELD_FROM_ISR();
}

/* Round up so an early tick cannot spin the manager before its deadline. */
static TickType_t wait_until(int64_t deadline, int64_t now, TickType_t limit) {
    if (!deadline)
        return limit;
    int64_t us = deadline - now;
    if (us <= 0)
        return 0;
    TickType_t ticks = (us * configTICK_RATE_HZ + 999999) / 1000000;
    return ticks < limit ? ticks : limit;
}

static S3BT_BSS_LINK br_lmp_t link_manager;
/* Extend discovery only while no new audio device has replied. */
enum { inquiry_ms = 10240, inquiry_max_ms = 30720 };
static int64_t inquiry_started_us;
static unsigned inquiry_elapsed_ms;
static bool inquiry_new_audio;
static volatile unsigned generation, manager_generation;
static bool last_data, tx_seq, rx_seq, seen_seq, rx_ack;
static lmp_msg_t pending_data;
static bool afh_scheduled, afh_enabled;
static uint32_t afh_instant;
static br_afh_state_t afh_map, afh_next;
static bool afh_pending, afh_acknowledged, afh_update, auto_afh, observed_media;
static uint8_t requested_map[10] = {255, 255, 255, 255, 255, 255, 255, 255, 255, 127};
static portMUX_TYPE map_lock = portMUX_INITIALIZER_UNLOCKED;
static bool map_override;
#include "media_map.h"
static uint8_t last_good[10];
#if CONFIG_S3BT_SAVE_AFH
#include "bt_store.h"
static bool history_loaded;
static uint8_t stored_good[10];
static void load_afh_history(void) {
    if (history_loaded || !s3bt_store_available())
        return;
    history_loaded = true;
    uint8_t data[10];
    size_t n = 0;
    if (!s3bt_store_ckv_get(NULL, "s3afh1", data, sizeof(data), &n) && n == sizeof(data) &&
        !(data[9] & 128u)) {
        memcpy(stored_good, data, sizeof(data));
        portENTER_CRITICAL(&map_lock);
        memcpy(last_good, data, sizeof(data));
        portEXIT_CRITICAL(&map_lock);
    }
}
static void save_afh_history(void) {
    if (!history_loaded)
        return;
    uint8_t data[10];
    portENTER_CRITICAL(&map_lock);
    memcpy(data, last_good, sizeof(data));
    portEXIT_CRITICAL(&map_lock);
    if (afh_changes(data, stored_good) >= 6 && !s3bt_store_ckv_set(NULL, "s3afh1", data, sizeof(data)))
        memcpy(stored_good, data, sizeof(data));
}
#endif
static S3BT_BSS_TABLES channel_sample_t setup_samples[79];
static bool setup_sample_open, setup_sample_heard;
static uint8_t setup_tx, setup_rx;

/* The radio owns the live counters. Publish only one completed window under
 * the lock so classification never blocks an individual media exchange. */
static S3BT_BSS_TABLES afh_report_t observations, completed_report;
static unsigned observed_attempts, media_channel;
static bool report_ready;

/* Core Vol 2 Part B 8.6.7. A late ACK during initial enable uses the
 * proposed map immediately. During an update, all 79 channels form a
 * recovery superset. In either case the reply stays on the TX channel. */
static br_afh_state_t *active_afh_map(uint32_t clock) {
    if (afh_pending && ((clock - afh_instant) & 0x0fffffffu) < 0x08000000u) {
        afh_enabled = true;
        if (!afh_acknowledged)
            return afh_update ? NULL : &afh_next;
        afh_map = afh_next;
        afh_pending = false;
    }
    return afh_enabled ? &afh_map : NULL;
}

static void observe_media_attempt(unsigned channel) {
    if (observed_attempts == afh_early_attempts || observed_attempts == afh_window_attempts) {
        memcpy(observations.map, afh_map.map, sizeof(observations.map));
        observations.generation = generation;
        portENTER_CRITICAL_ISR(&map_lock);
        completed_report = observations;
        report_ready = true;
        portEXIT_CRITICAL_ISR(&map_lock);
        if (observed_attempts == afh_window_attempts) {
            memset(&observations, 0, sizeof(observations));
            observed_attempts = 0;
        }
    }
    media_channel = channel;
    observations.channels[channel].attempts++;
    observed_attempts++;
}

/* Before AFH the peer may reply on a different frequency. A missed pair
 * cannot distinguish the two ends, so give both the same observation. */
static S3BT_ISR_COLD void finish_setup_sample(void) {
    portENTER_CRITICAL_ISR(&map_lock);
    for (unsigned i = 0; i < (setup_tx == setup_rx ? 1u : 2u); i++) {
        channel_sample_t *c = &setup_samples[i ? setup_rx : setup_tx];
        if (c->attempts < UINT16_MAX) {
            c->attempts++;
            c->heard += setup_sample_heard;
        }
    }
    portEXIT_CRITICAL_ISR(&map_lock);
    setup_sample_open = false;
}

static unsigned select_setup_map(uint8_t map[10]) {
    channel_sample_t samples[79];
    portENTER_CRITICAL(&map_lock);
    memcpy(samples, setup_samples, sizeof(samples));
    uint8_t previous[10];
    memcpy(previous, last_good, sizeof(previous));
    memcpy(map, requested_map, 10);
    bool manual = map_override;
    portEXIT_CRITICAL(&map_lock);
    if (manual)
        return 0;
    return afh_rank_setup(samples, map, previous);
}
static bool control_sdu_open;
static unsigned duplicate_payloads, other_payloads, malformed_payloads, packet_types[16];
static unsigned lmp_good, lmp_dropped, sent_data, lmp_tx_acks, data_crc_bad;
static void queue_pdu(void *ctx, const uint8_t *pdu, uint8_t len) {
    if (!len || len > 17)
        return;
    RF_PRINT("LMP host PDU %u bytes %u\n", pdu[0] >> 1, len);
    lmp_msg_t m = {.generation = manager_generation, .n = len, .llid = 3};
    memcpy(m.d, pdu, len);
    if (!xQueueSend(lmp_tx, &m, 0))
        RF_STAT(lmp_dropped++);
}
static void update_media_map(void) {
    static unsigned probe;
    afh_report_t report;
    portENTER_CRITICAL(&map_lock);
    bool ready = report_ready && !map_override;
    if (ready)
        report = completed_report;
    report_ready = false;
    portEXIT_CRITICAL(&map_lock);
    if (!ready || report.generation != manager_generation)
        return;
    uint8_t learned[10];
    if (afh_learn_window(&report, learned)) {
        portENTER_CRITICAL(&map_lock);
        memcpy(last_good, learned, sizeof(learned));
        portEXIT_CRITICAL(&map_lock);
    }
    if (!refine_media_map(&report, &probe))
        return;
    uint8_t set_afh[16] = {60u << 1, 0, 0, 0, 0, 1};
    memcpy(set_afh + 6, report.map, sizeof(report.map));
    queue_pdu(NULL, set_afh, sizeof(set_afh));
}
static void entropy(void *ctx, uint8_t *dst, size_t len) {
    esp_fill_random(dst, len);
}
/* Controller identity in little-endian address order. */
static uint8_t local_key_addr[6];
#define LOCAL_LAP ((uint32_t)local_key_addr[0] | local_key_addr[1] << 8 | (uint32_t)local_key_addr[2] << 16)
#define LOCAL_UAP (local_key_addr[3])
static uint8_t session_key[16], pending_key[16], stored_key[16];
static bool has_stored_key;
static portMUX_TYPE bond_lock = portMUX_INITIALIZER_UNLOCKED;
static bool commit_pending;
static uint8_t authenticated_key[16], authenticated_address[6];
/* The link manager may retry pairing after the peer rejects a saved key.
 * Report only the source of a successful key, never its value. */
static bool started_with_key, derived_on_link;
static bool have_pending_key, encrypted_tx, encrypted_rx, enc_wait, stop_wait;
static unsigned encrypted_good;
/* Prepare both directions while the radio is between events. Each result is
 * bound to the exact key and clock. */
#ifndef S3BT_MEDIA_PAYLOAD
#define S3BT_MEDIA_PAYLOAD 183 /* the full DH3 payload; needs reply_fine_after_dh3 */
#endif
/* longest_media_payload: the largest media fragment any packet carries (the DH5 one with S3BT_MEDIA_DH5). */
#if CONFIG_S3BT_MEDIA_DH5
enum { wide_media_payload = S3BT_MEDIA_PAYLOAD, longest_media_payload = BR_RAW_DH5_BYTES };
_Static_assert(BR_RAW_DH5_BYTES > S3BT_MEDIA_PAYLOAD, "DH5 media payload");
#else
enum { wide_media_payload = S3BT_MEDIA_PAYLOAD, longest_media_payload = wide_media_payload };
#endif
enum {
    tx_cipher_bytes = (longest_media_payload > 27 ? longest_media_payload : 27) + 4,
    rx_cipher_bytes = 1 + BR_MAX_DH1_BYTES + 2
};
_Static_assert(tx_cipher_bytes <= 255, "stream_request_t.tx_bytes");
typedef struct {
    uint32_t clock, gap;
    uint32_t step; /* the media cadence in half-slots, 0 outside media */
    uint8_t tx_bytes;
    bool prepare_rx;
    uint8_t key[16];
} stream_request_t;
/* TX key streams of the next 32 media exchanges, made at once (bit-sliced
 * E0) when a request's clock is not among them: base, base + step, ...,
 * each with its clock's payload whitening folded in, for prog's one-pass
 * uncoded payload (br_cipher_prewhitened). Any other packet at such a clock
 * (a coded one, or off the cadence) takes the per-request path or E0 in
 * the interrupt (cipher_frame). */
enum { batch_streams = 32, batch_stride = (tx_cipher_bytes + 3) & ~3 };
static struct {
    uint8_t key[16];
    uint32_t base, step;
    bool valid;
} batch;
/* Ahead-of-time producers fill a second buffer while the ISR reads the first. */
#if CONFIG_S3BT_E0_INTERLEAVE
enum { batch_buffers = 2 };
#else
enum { batch_buffers = 1 };
#endif
static S3BT_BSS_LINK uint8_t batch_bytes[batch_buffers][batch_streams][batch_stride]
    __attribute__((aligned(4)));
static unsigned batch_cur;
static unsigned batch_builds, batch_covered, batch_unstepped, requests_skipped;
static S3BT_ISR_CODE const uint8_t *batch_stream(uint32_t clock, size_t size, const uint8_t *key) {
    if (!batch.valid || size > tx_cipher_bytes || memcmp(batch.key, key, 16))
        return NULL;
    unsigned delta = (clock - batch.base) & 0xfffffff;
    if (delta % batch.step || delta / batch.step >= batch_streams)
        return NULL;
    return batch_bytes[batch_cur][delta / batch.step];
}
typedef struct {
    stream_request_t request;
    uint8_t tx[tx_cipher_bytes], rx[rx_cipher_bytes];
    bool valid;
} prepared_stream_t;
static S3BT_BSS_LINK prepared_stream_t prepared[2];
static unsigned published, stream_hits, stream_misses;
static QueueHandle_t stream_work;
static portMUX_TYPE stream_lock = portMUX_INITIALIZER_UNLOCKED;
#if CONFIG_S3BT_E0_INTERLEAVE
/* The preparer owns this job. No pointer to a partial batch reaches the
 * controller. One setup pass, then up to 64 bytes per row at a time. */
typedef struct {
    uint8_t key[16], addr[6];
    uint32_t base, step, carry[4];
    const uint32_t *mask[batch_streams];
    unsigned at, buf;
    bool working, ready;
} ahead_t;

static void ahead_start(ahead_t *a) {
    a->ready = false;
    a->working = batch_stride <= 47u * 4u;
    a->at = 0;
    a->buf = batch_cur ^ 1u;
    memcpy(a->key, batch.key, sizeof a->key);
    memcpy(a->addr, local_key_addr, sizeof a->addr);
    a->step = batch.step;
    a->base = (batch.base + batch_streams * a->step) & 0x0fffffffu;
}

static void ahead_part(ahead_t *a) {
    if (!a->at) {
        uint32_t clocks[batch_streams];
        for (unsigned k = 0; k < batch_streams; ++k) {
            clocks[k] = (a->base + k * a->step) & 0x0fffffffu;
            a->mask[k] = br_air_payload_whitening_words(br_whiten_seed_clk(clocks[k]));
        }
        br_crypto_e0_sliced_begin(a->key, a->addr, clocks, batch_streams, a->carry);
        a->at = 1;
        return;
    }
    unsigned from = a->at - 1, end = from + 64;
    if (end > batch_stride)
        end = batch_stride;
    br_crypto_e0_sliced_emit(a->carry, batch_streams, batch_bytes[a->buf][0], batch_stride, from, end,
                             a->mask);
    a->at = end + 1;
    if (end == batch_stride) {
        a->ready = true;
        a->working = false;
    }
}

/* stream_lock held. A skipped clock is fine only on the same cadence. */
static bool ahead_take(const ahead_t *a, const stream_request_t *req) {
    if (!a->ready || req->step != a->step || memcmp(a->key, req->key, 16) ||
        memcmp(a->addr, local_key_addr, 6))
        return false;
    unsigned delta = (req->clock - a->base) & 0x0fffffffu;
    if (delta % a->step || delta / a->step >= batch_streams)
        return false;
    batch_cur = a->buf;
    batch.base = a->base;
    batch.step = a->step;
    memcpy(batch.key, a->key, sizeof batch.key);
    batch.valid = true;
    return true;
}
#endif

/* Task moves (s3bt_move_task, move_gate.h): lmp and br-streams, by S3BT_TASK_LMP/STREAMS. on: the core the
 * running task was made on (0, 1, S3BT_MG_ANY); want: where it is asked to go; retired: the task it replaced,
 * suspended until freed at a gate of the new one. */
typedef struct {
    volatile int want;
    int on;
    bool follow; /* the move follows the controller's core (the placement stays AUTO) */
    TaskHandle_t retired;
    TickType_t swapped_at;
} mover_t;
static mover_t movers[2] = {{.want = S3BT_MG_NONE}, {.want = S3BT_MG_NONE}};
#define MOVE_POKE 0xffffffffu /* a stream request's clock that only wakes br-streams for its gate */

/* At a movable task's gate (between packets: nothing held). False: go on. Moving, the task makes its
 * replacement on the wanted core (it publishes its own handle and makes a full pass before it first waits)
 * and suspends itself here, never to return: the replacement frees it at one of its own gates. */
static bool move_gate(int task, TaskFunction_t fn, const char *name) {
    mover_t *m = &movers[task];
    const unsigned g = s3bt_mg_gate(m->want, m->on, m->retired != NULL, xTaskGetTickCount() - m->swapped_at,
                                    __atomic_load_n(&handle_users, __ATOMIC_SEQ_CST));
    if (g & S3BT_MG_FREE) {
        vTaskDeleteWithCaps(m->retired);
        m->retired = NULL;
    }
    if (g & S3BT_MG_DROP)
        m->want = S3BT_MG_NONE;
    if (!(g & S3BT_MG_MOVE))
        return false;
    const int want = m->want, was = m->on;
    m->want = S3BT_MG_NONE;
    const s3bt_place_t *at = s3bt_task_place(task);
    const BaseType_t core = want == S3BT_MG_ANY ? tskNO_AFFINITY : want;
    /* All recorded before the new task can run (it may start on the other core at once). */
    m->retired = xTaskGetCurrentTaskHandle();
    m->swapped_at = xTaskGetTickCount();
    m->on = want;
    s3bt_task_moved(task, (int)core, m->follow);
    if (xTaskCreatePinnedToCoreWithCaps(fn, name, at->stack, (void *)1, at->prio, NULL, core,
                                        S3BT_CAPS_STACK) != pdPASS) {
        m->retired = NULL;
        m->on = was;
        s3bt_task_moved(task, was == S3BT_MG_ANY ? (int)tskNO_AFFINITY : was, false);
        s3bt_logf("[s3bt] %s: no memory to make it on core %d: it stays\n", name, want);
        return false;
    }
    RF_LOG("[s3bt] %s moved to core %d\n", name, want == S3BT_MG_ANY ? -1 : want);
    for (;;)
        vTaskSuspend(NULL);
}

static void prepare_streams(void *arg) {
    stream_request_t req;
#if CONFIG_S3BT_E0_INTERLEAVE
    static ahead_t ahead;
    if (!arg)
        memset(&ahead, 0, sizeof ahead); /* (made again by a move: the batch ahead goes on) */
#endif
    for (;;) {
        if (move_gate(S3BT_TASK_STREAMS, prepare_streams, "br-streams"))
            continue;
#if CONFIG_S3BT_E0_INTERLEAVE
        /* A real request always wakes the worker immediately. Idle timeouts
         * let lower-priority work run between slices, outside CPU timers. */
        if (!xQueueReceive(stream_work, &req, ahead.working ? 1 : portMAX_DELAY)) {
            if (!ahead.working)
                continue;
            S3BT_CPU_TASK_START(part);
            ahead_part(&ahead);
            S3BT_CPU_TASK_STOP(S3BT_CPU_E0, part);
            continue;
        }
#else
        if (!xQueueReceive(stream_work, &req, portMAX_DELAY))
            continue;
#endif
        if (req.clock == MOVE_POKE)
            continue; /* s3bt_move_task's wake: to the gate */
        {
            unsigned slot = published ^ 1u;
            prepared_stream_t *next = &prepared[slot];
            portENTER_CRITICAL(&stream_lock);
            next->valid = false;
            bool covered = batch_stream(req.clock, req.tx_bytes, req.key) != NULL;
#if CONFIG_S3BT_E0_INTERLEAVE
            bool replenish = !covered && req.step;
            if (replenish && req.tx_bytes <= tx_cipher_bytes)
                covered = ahead_take(&ahead, &req);
#endif
            if (!covered && req.step)
                batch.valid = false;
            RF_STAT(batch_covered += covered);
            RF_STAT(batch_unstepped += !req.step);
            portEXIT_CRITICAL(&stream_lock);
            S3BT_DIAG_TASK_START(t0);
            S3BT_CPU_TASK_START(c0);
            if (!covered && req.step) {
                uint32_t clocks[batch_streams];
                for (unsigned k = 0; k < batch_streams; k++)
                    clocks[k] = (req.clock + k * req.step) & 0xfffffff;
                /* Whiten as each row is written. A clock seed is always nonzero.
                 * Larger payloads use the byte path beyond the word table. */
                const uint32_t *masks[batch_streams];
                if (batch_stride <= 47u * 4u) {
                    for (unsigned k = 0; k < batch_streams; k++)
                        masks[k] = br_air_payload_whitening_words(br_whiten_seed_clk(clocks[k]));
                    br_crypto_e0_keystream_sliced_masked(req.key, local_key_addr, clocks, batch_streams,
                                                         batch_bytes[batch_cur][0], batch_stride,
                                                         batch_stride, masks);
                } else {
                    br_crypto_e0_keystream_sliced(req.key, local_key_addr, clocks, batch_streams,
                                                  batch_bytes[batch_cur][0], batch_stride, batch_stride);
                    for (unsigned k = 0; k < batch_streams; k++)
                        br_air_payload_whitening(br_whiten_seed_clk(clocks[k]), batch_bytes[batch_cur][k],
                                                 tx_cipher_bytes);
                }
                portENTER_CRITICAL(&stream_lock);
                memcpy(batch.key, req.key, 16);
                batch.base = req.clock;
                batch.step = req.step;
                batch.valid = true;
                portEXIT_CRITICAL(&stream_lock);
                RF_STAT(batch_builds++);
                covered = true;
            }
#if CONFIG_S3BT_E0_INTERLEAVE
            /* A miss rebuilt the batch synchronously and replaced the sliced
             * scratch state. In either case predict from the new base. */
            if (replenish)
                ahead_start(&ahead);
#endif
            if (covered)
                req.tx_bytes = 0; /* the batch holds it */
            else
                br_crypto_e0_keystream(req.key, local_key_addr, req.clock, next->tx, req.tx_bytes);
            if (req.prepare_rx)
                br_crypto_e0_keystream(req.key, local_key_addr, (req.clock + req.gap) & 0xfffffff, next->rx,
                                       rx_cipher_bytes);
            S3BT_CPU_TASK_STOP(S3BT_CPU_E0, c0);
            S3BT_DIAG_TASK_STOP(S3BT_T_E0_PREP, t0);
            portENTER_CRITICAL(&stream_lock);
            next->request = req;
            next->valid = true;
            published = slot;
            portEXIT_CRITICAL(&stream_lock);
        }
    }
}
static void xor_payload(uint8_t *dst, const uint8_t *key, size_t size) {
    if (!(((uintptr_t)dst ^ (uintptr_t)key) & 3u)) {
        while (size && ((uintptr_t)dst & 3u)) {
            *dst++ ^= *key++;
            --size;
        }
        while (size >= 4) {
            uint32_t data, mask;
            __builtin_memcpy(&data, __builtin_assume_aligned(dst, 4), 4);
            __builtin_memcpy(&mask, __builtin_assume_aligned(key, 4), 4);
            data ^= mask;
            __builtin_memcpy(__builtin_assume_aligned(dst, 4), &data, 4);
            dst += 4;
            key += 4;
            size -= 4;
        }
    }
    while (size--)
        *dst++ ^= *key++;
}

static S3BT_ISR_CODE void cipher_frame(void *arg, uint8_t *bytes, size_t size) {
    uint32_t clock = *(uint32_t *)arg;
    portENTER_CRITICAL_ISR(&stream_lock);
    for (unsigned i = 0; i < 2; i++) {
        const prepared_stream_t *p = &prepared[i];
        unsigned delta = (clock - p->request.clock) & 0xfffffff;
        if (p->valid &&
            ((delta == 0 && size <= p->request.tx_bytes) ||
             (p->request.prepare_rx && delta == p->request.gap && size <= rx_cipher_bytes)) &&
            !memcmp(p->request.key, session_key, 16)) {
            xor_payload(bytes, delta ? p->rx : p->tx, size);
            portEXIT_CRITICAL_ISR(&stream_lock);
            RF_STAT(stream_hits++);
            return;
        }
    }
    portEXIT_CRITICAL_ISR(&stream_lock);
    RF_STAT(stream_misses++);
    S3BT_DIAG_START(t0);
    br_crypto_e0_xor(session_key, local_key_addr, clock, bytes, size);
    S3BT_DIAG_STOP(S3BT_T_E0_ISR, t0);
}
static S3BT_BSS_LINK br_upper_t upper;
static QueueHandle_t upper_tx;
/* Signaling queues hold infrequent control traffic. Keep their FreeRTOS
 * control blocks internal and leave internal DMA memory to other users. */
static StaticQueue_t upper_queue, lmp_tx_queue, lmp_rx_queue;
static S3BT_BSS_LINK lmp_msg_t upper_storage[80], lmp_tx_storage[24], lmp_rx_storage[24];
static unsigned sdus_in, sdus_out, upper_used, upper_need;
static S3BT_BSS_LINK uint8_t upper_sdu[BR_L2CAP_LOCAL_MTU + 4];
/* Media SDUs may span several baseband fragments. Bound the queue copy
 * and latency separately from the controller's single-packet TX limit. */
#ifndef CONFIG_S3BT_MEDIA_SDU_BYTES
#define CONFIG_S3BT_MEDIA_SDU_BYTES 736
#endif
#ifndef CONFIG_S3BT_MEDIA_SDU_FILL_DEFAULT
#define CONFIG_S3BT_MEDIA_SDU_FILL_DEFAULT 0
#endif
enum { media_sdu_capacity = CONFIG_S3BT_MEDIA_SDU_BYTES };
static unsigned frames_per_sdu;
static unsigned batch_limit, batch_target;
bool s3bt_set_batch_frames(unsigned frames) {
    if (frames > BR_RATE_MAX_FRAMES)
        return false;
    __atomic_store_n(&batch_limit, frames, __ATOMIC_RELAXED);
    return true;
}
enum { media_crc_max = (media_sdu_capacity + 170) / 171 };
typedef struct {
    uint16_t n;
    /* The 3-slot fragments' payload CRCs (header and all), made by the encoder's task as the packet is
     * queued, so the radio interrupt reads none of the packet for its CRC: crc_n of them, at crc_off; 0 when
     * the link is 1-slot. */
    uint8_t crc_n;
    uint16_t crc_off[media_crc_max], crc[media_crc_max];
    uint8_t data[media_sdu_capacity];
} media_sdu_t;
/* One packet belongs to the encoder, one to the radio until its last
 * fragment is acknowledged, and two to the FIFO. Transfer ownership by
 * swapping pointers so neither core copies a whole SDU under a queue lock. */
static S3BT_BSS_AUDIO media_sdu_t media_storage[4];
static media_sdu_t *staging_media = &media_storage[0], *outgoing_media = &media_storage[1];
static media_sdu_t *media_fifo[2] = {&media_storage[2], &media_storage[3]};
static portMUX_TYPE media_lock = portMUX_INITIALIZER_UNLOCKED;
static unsigned media_head, media_count;

static unsigned media_queued(void) {
    return __atomic_load_n(&media_count, __ATOMIC_RELAXED);
}

/* The media fragment size of the peer's grant (the DH3 one, or the DH5 one when it allows 5 slots). */
#if CONFIG_S3BT_MEDIA_DH5
static unsigned media_payload_cap(void) {
    return __atomic_load_n(&peer_five, __ATOMIC_RELAXED) ? BR_RAW_DH5_BYTES : wide_media_payload;
}
#else
#define media_payload_cap() ((unsigned)wide_media_payload)
#endif
static void media_crcs(media_sdu_t *m) {
    m->crc_n = 0;
    if (!__atomic_load_n(&peer_wide, __ATOMIC_RELAXED))
        return;
    for (unsigned off = 0, k = 0; off < m->n && k < media_crc_max; k++) {
        const unsigned frag = br_media_fragment_bytes(m->n - off, media_payload_cap());
        uint8_t h[2];
        const unsigned hb = br_acl_hdr_pack(true, off ? 1 : BR_LLID_L2CAP_START, 1, frag, h);
        m->crc_off[k] = (uint16_t)off;
        m->crc[k] = br_crc16_update(br_crc16_compute(h, hb, LOCAL_UAP), m->data + off, frag);
        m->crc_n = (uint8_t)(k + 1);
        off += frag;
    }
}
static bool enqueue_media(void) {
    media_crcs(staging_media);
    portENTER_CRITICAL(&media_lock);
    unsigned count = media_queued();
    if (count < 2) {
        unsigned tail = (media_head + count) & 1;
        media_sdu_t *spare = media_fifo[tail];
        media_fifo[tail] = staging_media;
        staging_media = spare;
        __atomic_store_n(&media_count, count + 1, __ATOMIC_RELAXED);
    }
    portEXIT_CRITICAL(&media_lock);
    return count < 2;
}

static bool dequeue_media_from_isr(void) {
    portENTER_CRITICAL_ISR(&media_lock);
    unsigned count = media_queued();
    if (count) {
        media_sdu_t *next = media_fifo[media_head];
        media_fifo[media_head] = outgoing_media;
        outgoing_media = next;
        media_head ^= 1;
        __atomic_store_n(&media_count, count - 1, __ATOMIC_RELAXED);
    }
    portEXIT_CRITICAL_ISR(&media_lock);
    return count != 0;
}

static void reset_media_queue(void) {
    portENTER_CRITICAL(&media_lock);
    media_head = 0;
    __atomic_store_n(&media_count, 0, __ATOMIC_RELAXED);
    portEXIT_CRITICAL(&media_lock);
}
static S3BT_BSS_LINK uint8_t echo_sdu[161];
static bool last_media, encoding;
static unsigned media_hz;
static unsigned media_acked, media_packets, media_offset, media_fragment;
static sbc_params_t negotiated;

/* Rebase once a second to keep the sample counter bounded. */
static int64_t pacing_start;
static int64_t stream_started_at;
static unsigned encoded_count;
static bool peer_flow = true, media_awaiting_ack;
static unsigned stops;
static S3BT_ISR_CODE bool exchange_has_work(void) {
    return pending_data.n || media_awaiting_ack || uxQueueMessagesWaitingFromISR(lmp_tx) ||
           uxQueueMessagesWaitingFromISR(upper_tx) ||
           (peer_flow && !control_sdu_open && (outgoing_media->n || media_queued()));
}
static unsigned pacing_samples;

static bool send_sdu(void *ctx, const uint8_t *data, uint16_t size) {
    if (data == staging_media->data) {
        if (size >= 17 && !media_packets)
            RF_PRINT("Media SDU CID %04x RTP %02x/%02x frames %u\n", data[2] | data[3] << 8, data[4], data[5],
                     data[16]);
        if (size > sizeof(outgoing_media->data))
            return false;
        staging_media->n = size;
        if (!enqueue_media())
            return false;
        media_active = true;
        RF_STAT(media_packets++);
        return true;
    }
    if (!size || size > sizeof(upper_sdu) || uxQueueSpacesAvailable(upper_tx) < (size + 16u) / 17u)
        return false;
    for (unsigned k = 0; k < size; k += 17) {
        lmp_msg_t m = {.generation = manager_generation,
                       .n = size - k > 17 ? 17 : size - k,
                       .llid = k ? 1 : 2,
                       .more = k + 17u < size};
        memcpy(m.d, data + k, m.n);
        if (xQueueSend(upper_tx, &m, 0) != pdTRUE)
            return false;
    }
    RF_STAT(sdus_out++);
    return true;
}
static void receive_fragment(const lmp_msg_t *m) {
    if (m->llid == 2) {
        upper_used = upper_need = 0;
        if (m->n < 4)
            return;
        upper_need = 4u + m->d[0] + ((unsigned)m->d[1] << 8);
    }
    if (!upper_need || upper_need > sizeof(upper_sdu) || upper_used + m->n > upper_need) {
        upper_used = upper_need = 0;
        return;
    }
    memcpy(upper_sdu + upper_used, m->d, m->n);
    upper_used += m->n;
    if (upper_used == upper_need) {
        RF_PRINT("L2CAP verified CID %04x size %u\n", upper_sdu[2] | (upper_sdu[3] << 8), upper_need);
        if (upper_need >= 6 && upper_sdu[2] >= 0x40 && upper_sdu[5] == 4 && (upper_sdu[4] & 15) == 2) {
            RF_PRINT("Peer AVDTP configuration");
            for (unsigned i = 6; i < upper_need; i++)
                RF_PRINT(" %02x", upper_sdu[i]);
            RF_LINE("");
        }
        if (upper_need >= 8 && upper_sdu[2] == 1 && upper_sdu[3] == 0 && upper_sdu[4] == 9 &&
            upper_sdu[5] == 0xf1) {
            RF_PRINT("Peer Echo returned %u challenge bytes; exact match %u\n", upper_need - 8,
                     upper_need == sizeof(echo_sdu) &&
                         !memcmp(upper_sdu + 8, echo_sdu + 8, sizeof(echo_sdu) - 8));
        }
        if (upper_need >= 8 && upper_sdu[2] == 1 && upper_sdu[3] == 0)
            RF_PRINT("Signaling RX code %02x ident %02x first %02x %02x\n", upper_sdu[4], upper_sdu[5],
                     upper_need > 8 ? upper_sdu[8] : 0, upper_need > 9 ? upper_sdu[9] : 0);
        RF_STAT(sdus_in++);
        br_upper_on_l2cap_pdu(&upper, upper_sdu, upper_need);
        upper_used = upper_need = 0;
    }
}
/* The sink's battery (AVRCP): kept for "stats"; -1 none reported. */
static int peer_battery_status = -1;
static void query_volume(void *ctx, bool connected) {
    s3bt_event_t e = {.type = S3BT_EVT_AVRCP, .avrcp = connected};
    s3bt_emit(&e);
    if (!connected) {
        peer_battery_status = -1;
        return;
    }
    for (unsigned i = 0; i < BR_L2CAP_MAX_CHANS; i++) {
        const br_l2cap_chan_t *ch = &upper.chans[i];
        if (ch->role != BR_CHAN_ROLE_AVCTP || ch->state != BR_CHAN_OPEN)
            continue;
        uint8_t msg[] = {18,
                         0,
                         ch->remote_cid,
                         ch->remote_cid >> 8,
                         (upper.avctp_tx_label++ & 15) << 4,
                         0x11,
                         0x0e,
                         3,
                         0x48,
                         0,
                         0,
                         0x19,
                         0x58,
                         0x31,
                         0,
                         0,
                         5,
                         0x0d,
                         0,
                         0,
                         0,
                         0};
        (void)send_sdu(NULL, msg, sizeof(msg));
        /* The same registration for EVENT_BATT_STATUS_CHANGED (0x06): a sink
         * that supports it answers INTERIM with its battery now (peer_battery). */
        msg[4] = (uint8_t)((upper.avctp_tx_label++ & 15) << 4);
        msg[17] = 0x06;
        (void)send_sdu(NULL, msg, sizeof(msg));
        break;
    }
}
/* The sink's battery (AVRCP): kept for "stats" and S3BT_EVT_PEER_BATTERY. */
static void peer_battery(void *ctx, uint8_t status, bool notification) {
    peer_battery_status = status;
    s3bt_event_t e = {.type = S3BT_EVT_PEER_BATTERY};
    e.battery.status = status;
    e.battery.notification = notification;
    s3bt_emit(&e);
}
static void peer_volume(void *ctx, uint8_t vol) {
    RF_PRINT("Earbud AVRCP volume report %u/255\n", vol);
    uint8_t v7 = (uint8_t)((vol * 127u + 127u) / 255u);
    s3bt_event_t e = {.type = S3BT_EVT_VOLUME, .volume = {v7, (uint8_t)((v7 * 100u + 63u) / 127u)}};
    s3bt_emit(&e);
}
static void passthrough(void *ctx, uint8_t op_id, bool pressed) {
    s3bt_event_t e = {.type = S3BT_EVT_BUTTON, .button = {op_id, pressed}};
    s3bt_emit(&e);
}
static bool start_media;
/* Encoder starvation (br_starve.h): media exchanges that found nothing to
 * send (always counted, by the radio interrupt), the stream's starvation
 * state, and starved rate windows since boot (console "stats", S3BT_DIAG). */
static uint32_t media_empty_total;
static br_starve_t starve;
static unsigned dropouts_at_window;
uint32_t s3bt_starved_windows;
static br_rate_t load_rate;
static br_budget_t budget;    /* the advanced CPU budget's soft target and quality floor (br_budget.h) */
static br_cost_t cost_report; /* S3BT_EVT_COST (br_quality.h) */
static s3bt_cost_t last_cost;
static portMUX_TYPE cost_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t e0_at_window, isr_at_window;
void s3bt_get_cost(s3bt_cost_t *c) {
    portENTER_CRITICAL(&cost_lock);
    *c = last_cost;
    portEXIT_CRITICAL(&cost_lock);
}
static unsigned media_attempts, attempts_at_window, skipped_windows, skipped_samples;
static unsigned fragment_acks, fragment_retries, start_acks, start_retries, ceiling_frames;
static uint32_t last_cpu_permille;
static unsigned ack_samples, ack_at_window, source_at_window, submitted_samples, stream_ack_start;
static int64_t delivery_debt, rate_window_start;
static unsigned overruns_at_window;
static uint32_t cpu_at_window, stream_cpu_at_window, frames_at_window, frames_encoded;
static uint32_t cpu_total(void) {
    uint32_t sum = 0;
    for (unsigned i = 0; i < S3BT_CPU_COUNT; i++)
        sum += __atomic_load_n(&s3bt_cpu_cycles[i], __ATOMIC_RELAXED);
    return sum;
}

/* (s3bt.h) the counters are cycles, and wrap in 18 s at 240 MHz: added up here as microseconds */
uint32_t s3bt_busy_us(s3bt_busy_t which) {
    static uint32_t last[S3BT_CPU_COUNT], us[S3BT_CPU_COUNT], part[S3BT_CPU_COUNT];
    const unsigned i = which == S3BT_BUSY_STREAM ? S3BT_CPU_STREAM
                       : which == S3BT_BUSY_KEYS ? S3BT_CPU_E0
                                                 : S3BT_CPU_ISR;
    const uint32_t now = __atomic_load_n(&s3bt_cpu_cycles[i], __ATOMIC_RELAXED),
                   mhz = esp_rom_get_cpu_ticks_per_us();
    const uint32_t d = now - last[i] + part[i];
    last[i] = now, us[i] += d / mhz, part[i] = d % mhz;
    return us[i];
}
static uint16_t rate_frame_bytes(void *ctx, uint8_t pool) {
    sbc_params_t params = *(const sbc_params_t *)ctx;
    params.bitpool = pool;
    return s3bt_sbc_frame_length(&params);
}
/* The application's ceiling (s3bt_set_bitpool_ceiling, 0: none): the bitpool in use is the rate control's,
 * at most this, and never below the codec's minimum. */
static volatile uint8_t app_ceiling;
static volatile bool app_ceiling_moved;
static uint8_t ceiled_bitpool(void) {
    uint8_t bp = load_rate.bitpool, c = app_ceiling;
    if (c && bp > c)
        bp = c < load_rate.min_bitpool ? load_rate.min_bitpool : c;
    return bp;
}
void s3bt_set_bitpool_ceiling(unsigned bitpool) {
    uint8_t c = bitpool > 250u ? 250u : (uint8_t)bitpool;
    if (c != app_ceiling) {
        app_ceiling = c;
        __atomic_store_n(&app_ceiling_moved, true, __ATOMIC_RELEASE);
    }
}
unsigned s3bt_bitpool_ceiling(void) {
    return app_ceiling;
}
static void apply_load_rate(void) {
    uint8_t frames, fragments;
    const uint8_t bp = ceiled_bitpool();
    if (br_rate_packing_target(rate_frame_bytes(&negotiated, bp), load_rate.dh3_cap, load_rate.mtu,
                               load_rate.max_fragments, load_rate.max_frames, load_rate.prefer_large,
                               batch_target, &frames, &fragments)) {
        bool moved = negotiated.bitpool != bp;
        negotiated.bitpool = bp;
        frames_per_sdu = frames;
        s3bt_sbc_set_bitpool(&negotiated);
        if (moved) {
            s3bt_event_t e = {.type = S3BT_EVT_BITPOOL};
            e.codec.bitpool = negotiated.bitpool;
            e.codec.frame_bytes = s3bt_sbc_frame_length(&negotiated);
            s3bt_emit(&e);
        }
    }
}
static int64_t probe_start;
static unsigned probe_ack, probe_attempts;
static void update_load_rate(int64_t now) {
    int64_t elapsed = now - rate_window_start;
    if (encoded_count)
        return;
    if (elapsed < 2000000) {
        int64_t dt = now - probe_start;
        if (dt < 500000)
            return;
        unsigned sent = __atomic_load_n(&media_attempts, __ATOMIC_RELAXED);
        unsigned acked = __atomic_load_n(&ack_samples, __ATOMIC_RELAXED);
        unsigned load = (sent - probe_attempts) * (31250ULL * media_event_interval) / dt;
        uint8_t bp = br_rate_backlog(&load_rate, load, dt * media_hz / 1000000, acked - probe_ack,
                                     frames_per_sdu * 128u);
        probe_start = now;
        probe_attempts = sent;
        probe_ack = acked;
        if (bp != load_rate.bitpool) {
            br_rate_cut(&load_rate, bp);
            delivery_debt = 0;
            apply_load_rate();
        }
        return;
    }
    unsigned attempts = __atomic_load_n(&media_attempts, __ATOMIC_RELAXED);
    /* Each reserved exchange spans media_event_interval half-slots of 312.5 us.
     * Multiplying by 100 converts occupied time to percent of the window. */
    unsigned busy = (unsigned)((attempts - attempts_at_window) * (31250ULL * media_event_interval) / elapsed);
    unsigned ack = __atomic_load_n(&ack_samples, __ATOMIC_RELAXED);
    unsigned overruns;
    unsigned source = s3bt_player_blocks_written(&overruns);
    bool lost_pcm = skipped_windows || overruns != overruns_at_window;
    unsigned delivered = ack - ack_at_window;
    /* A delayed ACK from a suspended stream can precede this stream's first SDU. */
    int32_t pending = (int32_t)(submitted_samples - (ack - stream_ack_start));
    unsigned packet_samples = frames_per_sdu * 128u;
    /* A source block spans 10 ms. Allow two blocks of scheduling jitter.
     * Packet ACKs arrive in whole SDUs, so carry small deficits across windows. */
    bool supplied = (uint64_t)(source - source_at_window) * 10000 + 20000 >= (uint64_t)elapsed;
    bool behind = false;
    /* At an SDU boundary even an idle link can have one whole packet
     * outstanding. Require a second packet or a complete absence of ACKs. */
    /* Pull producers are backpressured by a full queue. Low source counts
     * on a saturated link must not suppress a real delivery deficit. */
    if ((supplied || busy >= 94) && pending > 0 && ((unsigned)pending > packet_samples || !delivered)) {
        delivery_debt += elapsed * media_hz / 1000000 - delivered;
        if (delivery_debt < 0)
            delivery_debt = 0;
        /* ACKs land in whole SDUs and the queue holds two SDUs behind the one
         * in flight, so a window boundary moves the count by up to two packets
         * while the link keeps up (measured: 2 s windows of 87040..88960
         * samples against 88200 due, at a steady queue). Behind is a deficit
         * beyond that whole depth, and at least 40 ms (at bitpool 35 an SDU is
         * two frames, 5.8 ms); the PCM pool's 80 ms still covers it. */
        int64_t limit = 3 * (int64_t)packet_samples;
        if (limit < media_hz / 25)
            limit = media_hz / 25;
        behind = delivery_debt > limit;
    } else {
        delivery_debt = 0;
    }
    /* The library's own cost in the window, thousandths of a core; and the
     * stream task's cycles per frame, for choosing the next stream's codec. */
    uint32_t cpu = cpu_total(), stream_cpu = s3bt_cpu_cycles[S3BT_CPU_STREAM];
    uint32_t permille = (uint32_t)((uint64_t)(cpu - cpu_at_window) * 1000u /
                                   ((uint64_t)elapsed * esp_rom_get_cpu_ticks_per_us()));
    uint16_t stream_cost;
    if (frames_encoded - frames_at_window >= 64)
        frame_cycles[negotiated.mode == SBC_MODE_MONO] =
            (stream_cpu - stream_cpu_at_window) / (frames_encoded - frames_at_window);
    {
        /* The cost report: always measured, an event at the stream's first
         * window, on a change and every ~30 s (br_cost_window). */
        uint64_t per_window = (uint64_t)elapsed * esp_rom_get_cpu_ticks_per_us();
        uint32_t e0 = s3bt_cpu_cycles[S3BT_CPU_E0], isr = s3bt_cpu_cycles[S3BT_CPU_ISR];
        s3bt_cost_t c = {0};
        uint16_t avg;
        bool report = br_cost_window(&cost_report, permille, &avg);
        c.permille = permille > UINT16_MAX ? UINT16_MAX : (uint16_t)permille;
        c.avg_permille = avg;
        c.stream_permille = (uint16_t)((uint64_t)(stream_cpu - stream_cpu_at_window) * 1000u / per_window);
        stream_cost = c.stream_permille;
        c.e0_permille = (uint16_t)((uint64_t)(e0 - e0_at_window) * 1000u / per_window);
        c.isr_permille = (uint16_t)((uint64_t)(isr - isr_at_window) * 1000u / per_window);
        c.frame_cycles = frame_cycles[negotiated.mode == SBC_MODE_MONO];
        c.sample_rate = media_hz;
        c.bitpool = negotiated.bitpool;
        c.channels = negotiated.mode == SBC_MODE_MONO ? 1 : 2;
        c.dropouts = s3bt_player_dropouts();
        c.frames_per_sdu = frames_per_sdu;
        c.window_us = elapsed;
        c.delivered_samples = delivered;
        c.media_attempts = attempts - attempts_at_window;
        unsigned acks = __atomic_load_n(&fragment_acks, __ATOMIC_RELAXED);
        unsigned retries = __atomic_load_n(&fragment_retries, __ATOMIC_RELAXED);
        c.media_acks = acks - start_acks;
        c.media_retries = retries - start_retries;
        c.encoded_frames = frames_encoded - frames_at_window;
        c.ceiling_frames = ceiling_frames;
        start_acks = acks;
        start_retries = retries;
        ceiling_frames = 0;
        c.behind = behind;
        c.lost_pcm = lost_pcm;
        portENTER_CRITICAL(&cost_lock);
        last_cost = c;
        portEXIT_CRITICAL(&cost_lock);
        e0_at_window = e0;
        isr_at_window = isr;
        if (report) {
            s3bt_event_t e = {.type = S3BT_EVT_COST};
            e.cost = c;
            s3bt_emit(&e);
        }
    }
    cpu_at_window = cpu;
    stream_cpu_at_window = stream_cpu;
    frames_at_window = frames_encoded;
    br_budget_set(&budget, prefs.cpu_budget_permille, 0);
    uint16_t avg_permille = br_budget_note_sections(&budget, permille, stream_cost);
    bool over_budget = br_budget_over(&budget, avg_permille, permille);
    last_cpu_permille = permille;
    /* The encoder not keeping up (CPU): the link can be fine while the
     * sink's buffer drains and the sound crackles. Never crackle, whatever it
     * costs: a hard step down, below the floor if need be. The source's
     * dropouts are reported with it but never step (br_starve.h). */
    unsigned dropouts_now = s3bt_player_dropouts();
    unsigned overdue_empties = starve.overdue_empties, dropouts = dropouts_now - dropouts_at_window;
    dropouts_at_window = dropouts_now;
    bool starved = br_starve_window(&starve, dropouts);
    if (starved) {
        s3bt_starved_windows++;
        s3bt_event_t e = {.type = S3BT_EVT_STARVED};
        e.starved.overdue_empties = overdue_empties > UINT16_MAX ? UINT16_MAX : (uint16_t)overdue_empties;
        e.starved.dropouts = dropouts > UINT16_MAX ? UINT16_MAX : (uint16_t)dropouts;
        e.starved.windows = starve.starved_windows;
        e.starved.from_bitpool = negotiated.bitpool;
        s3bt_emit(&e);
    }
    if (!supplied && !behind && !lost_pcm && !over_budget && !starved) {
        load_rate.up_windows = load_rate.candidate_windows = load_rate.recent_count = 0;
    } else {
        /* A busy radio that delivers on time can hold its current quality. */
        if (busy > load_rate.down_pct)
            busy = load_rate.down_pct;
#if CONFIG_S3BT_DIAG
        unsigned before = load_rate.bitpool;
#endif
        /* Link delivery (behind, lost PCM) may go below the quality floor; the
         * budget, a soft target over a rolling average, never does. */
        br_budget_window_t w = br_budget_decide_starved(&budget, &load_rate, busy, behind || lost_pcm,
                                                        starved, permille, avg_permille);
        if (w.bitpool != negotiated.bitpool)
            apply_load_rate();
        if (w.floor_over) {
            /* The floor costs more than the budget: the stream keeps the floor,
             * and the next stream's profile must fit its own cost plus the rest
             * measured here. */
            uint32_t own = 0;
            own = profile_permille(
                (uint8_t)(br_quality_rate_bit(media_hz) | (negotiated.mode == SBC_MODE_MONO ? 0x08 : 0x07)),
                s3bt_player_source_hz());
            budget_overhead = w.floor_cost > own ? w.floor_cost - own : 0;
            s3bt_event_t e = {.type = S3BT_EVT_BUDGET};
            e.budget.cost_permille = w.avg;
            e.budget.floor_cost_permille = w.floor_cost;
            e.budget.budget_permille = budget.budget;
            e.budget.bitpool = negotiated.bitpool;
            e.budget.floor_bitpool = budget.floor;
            s3bt_emit(&e);
        }
#if CONFIG_S3BT_DIAG
        /* One line per rate window (S3BT_DIAG): why the bitpool moved. */
        RF_LOG("[rate] bp %u->%u level %u floor %u busy %u%% delivered %u pending %ld debt %lld behind %d "
               "lostpcm %d (skip %u over %u) starved %d (overdue-empty %u dropout %u, %lu windows) cpu %lu "
               "avg %u%s\n",
               before, load_rate.bitpool, load_rate.level, budget.floor, busy, delivered, (long)pending,
               (long long)delivery_debt, behind, lost_pcm, skipped_windows, overruns - overruns_at_window,
               starved, overdue_empties, dropouts, (unsigned long)starve.starved_windows,
               (unsigned long)permille, w.avg,
               w.stepped      ? " (budget step)"
               : w.floor_over ? " (floor over budget)"
                              : "");
#endif
        /* Rebase after a missed deadline even at minimum quality. Otherwise a
         * recovered link with a steady queue could stay at the floor forever. */
        if (behind || lost_pcm)
            delivery_debt = 0;
    }
    unsigned target = __atomic_load_n(&batch_limit, __ATOMIC_RELAXED);
    if (target != batch_target) {
        batch_target = target;
        apply_load_rate();
    }
    ack_at_window = ack;
    source_at_window = source;
    overruns_at_window = overruns;
    attempts_at_window = attempts;
    probe_start = rate_window_start = now;
    probe_ack = ack;
    probe_attempts = attempts;
    skipped_windows = 0;
}
/* Quality starts from the link measured during setup. Of the polls sent on
 * the channels the stream will hop on (setup_samples), the share the peer
 * answered, times the share of central bookings the arbiter granted, is the
 * share of media exchanges expected to deliver a 3-slot packet. The start is
 * the highest bitpool whose 3-slot packets per second fit in up_pct of what
 * that share of exchanges at the media cadence carries: the rule br_rate
 * steps up by, applied to the measured link. Too little evidence (fewer
 * than 64 polls or no bookings): `no_evidence` (the level's quality floor),
 * and the link's delivery steps it down if it cannot carry it. */
static uint8_t measured_start_bitpool(const uint8_t map[10], unsigned samples_per_frame,
                                      uint8_t no_evidence) {
    channel_sample_t samples[79];
    portENTER_CRITICAL(&map_lock);
    memcpy(samples, setup_samples, sizeof(samples));
    portEXIT_CRITICAL(&map_lock);
    unsigned attempts = 0, heard = 0;
    for (unsigned ch = 0; ch < 79; ch++)
        if (map[ch / 8] & (1u << (ch % 8))) {
            attempts += samples[ch].attempts;
            heard += samples[ch].heard;
        }
    unsigned books = __atomic_load_n(&setup_books, __ATOMIC_RELAXED);
    unsigned granted = __atomic_load_n(&setup_granted, __ATOMIC_RELAXED);
    uint8_t start = no_evidence;
    if (attempts >= 64 && books && granted <= books) {
        start = load_rate.min_bitpool;
        /* Q16 delivery share; 3-slot packets per 1000 s the cadence carries
         * (3200 half-slots a second) within up_pct. */
        uint64_t share = ((uint64_t)heard << 16) / attempts * granted / books;
        uint64_t capacity = (share * 3200u * 1000u * load_rate.up_pct / (100u * media_event_interval)) >> 16;
        for (unsigned b = load_rate.max_bitpool; b > load_rate.min_bitpool; b--) {
            uint32_t load = br_rate_load(&load_rate, (uint8_t)b);
            /* Per 1000 frames, times frames per second: 3-slot packets per 1000 s. */
            if (load != UINT32_MAX && (uint64_t)load * media_hz / samples_per_frame <= capacity) {
                start = (uint8_t)b;
                break;
            }
        }
    }
    RF_PRINT("bitpool start %u: answered %u/%u polls, granted %u/%u bookings\n", start, heard, attempts,
             granted, books);
    return start;
}

static void ready_media(void *ctx, const sbc_params_t *params, uint16_t mtu) {
    uint8_t stream_map[10] = {255, 255, 255, 255, 255, 255, 255, 255, 255, 127};
    if (link_manager.peer_afh_slave) {
        uint8_t set_afh[16] = {60u << 1, 0, 0, 0, 0, 1};
        unsigned channels = select_setup_map(set_afh + 6);
        memcpy(stream_map, set_afh + 6, sizeof(stream_map));
        RF_PRINT("AFH setup %s map ", channels ? "automatic" : "manual");
        for (unsigned i = 6; i < 16; i++)
            RF_PRINT("%02x", set_afh[i]);
        RF_LINE("");
        queue_pdu(NULL, set_afh, sizeof(set_afh));
    }
    negotiated = *params;
    media_hz = s3bt_sbc_sample_rate_hz(params->freq);
    s3bt_player_sample_rate(media_hz);
    uint8_t min_pool, max_pool;
    br_upper_bitpool_range(&upper, &min_pool, &max_pool);
    br_quality_eff_t q = br_quality_resolve(quality_level, &prefs);
    if (q.bitpool_min > min_pool && q.bitpool_min <= max_pool)
        min_pool = q.bitpool_min;
    if (q.bitpool_max && q.bitpool_max < max_pool && q.bitpool_max >= min_pool)
        max_pool = q.bitpool_max;
    if (media_hz == 16000 && !q.lift_16k && min_pool <= 30 && max_pool > 30)
        max_pool = 30;
    negotiated.bitpool = min_pool;
    params = &negotiated;
    unsigned max_frames = 72 * media_hz / (1000 * s3bt_sbc_pcm_samples_per_frame(params));
    if (max_frames > BR_RATE_MAX_FRAMES)
        max_frames = BR_RATE_MAX_FRAMES;
    batch_target = __atomic_load_n(&batch_limit, __ATOMIC_RELAXED);
    unsigned local_mtu = media_sdu_capacity - 4;
    const unsigned media_cap = media_payload_cap();
    br_rate_init_limited(&load_rate, negotiated.bitpool, min_pool, max_pool, media_cap,
                         mtu < local_mtu ? mtu : local_mtu, (media_sdu_capacity + media_cap - 1) / media_cap,
                         max_frames, rate_frame_bytes, &negotiated);
    load_rate.prefer_large = CONFIG_S3BT_MEDIA_SDU_FILL_DEFAULT;
    br_budget_init(&budget, q.cpu_budget_permille, 0,
                   br_budget_floor(q.floor, media_hz, negotiated.mode, min_pool, max_pool));
    br_cost_reset(&cost_report);
    load_rate.bitpool = br_rate_top_of_step(
        &load_rate, measured_start_bitpool(stream_map, s3bt_sbc_pcm_samples_per_frame(params), budget.floor));
    apply_load_rate();
    s3bt_sbc_init(params);
    s3bt_event_t codec = {.type = S3BT_EVT_CODEC};
    codec.codec.sample_rate = media_hz;
    codec.codec.channels = params->mode == SBC_MODE_MONO ? 1 : 2;
    codec.codec.bitpool = params->bitpool;
    codec.codec.bitpool_min = min_pool;
    codec.codec.bitpool_max = max_pool;
    codec.codec.blocks = params->blocks;
    codec.codec.subbands = params->subbands;
    codec.codec.frame_bytes = s3bt_sbc_frame_length(params);
    codec.codec.mtu = mtu;
    s3bt_emit(&codec);

    RF_PRINT("AVDTP negotiated SBC; media MTU %u, %lu Hz, %u bytes per %u samples\n", mtu,
             (unsigned long)s3bt_sbc_sample_rate_hz(params->freq), s3bt_sbc_frame_length(params),
             s3bt_sbc_pcm_samples_per_frame(params));
    start_media = true;
}
#if CONFIG_S3BT_DIAG
/* The first 3 s of a stream (S3BT_DIAG): fill_media's outcome each time it
 * changes, with the SDUs sent and acknowledged; printed after a skip. */
static struct {
    uint16_t ms, count;
    char what;
    uint8_t queued;
    int16_t lag_ms;
    uint16_t sent, acked, attempts, control;
} start_log[48];
static unsigned start_n;
static bool start_dump;
static int64_t start_last, start_gap, start_gap_at;
static typeof(start_log[0]) gap_log[12];
static unsigned gap_now[4]; /* the longest pause between fill_media calls in the first 3 s */
static int64_t start_max_lag, start_peak_ms, start_drain_ms = -1; /* drain: from the peak back under 20 ms */
static void start_note(int64_t now, char what, int64_t lag_us) {
    /* A ring of the last 48 outcome changes over the first 10 s. */
    int64_t ms = (now - stream_started_at) / 1000;
    if (ms > 10000)
        return;
    if (lag_us > start_max_lag)
        start_max_lag = lag_us, start_peak_ms = ms, start_drain_ms = -1;
    else if (start_drain_ms < 0 && start_max_lag >= 50000 && lag_us < 20000)
        start_drain_ms = ms - start_peak_ms;
    if (start_n && start_log[(start_n - 1) % 48].what == what) {
        start_log[(start_n - 1) % 48].count++;
        return;
    }
    start_log[start_n++ % 48] = (typeof(start_log[0])){(uint16_t)ms,
                                                       1,
                                                       what,
                                                       (uint8_t)media_queued(),
                                                       (int16_t)(lag_us / 1000),
                                                       (uint16_t)media_packets,
                                                       (uint16_t)media_acked,
                                                       (uint16_t)media_attempts,
                                                       (uint16_t)sent_data};
}
static void start_print(void) {
    if (!start_dump)
        return;
    start_dump = false;
    RF_LOG("[start] most behind %lld ms at %lld ms, back under 20 ms %lld ms later; longest fill pause %lld "
           "ms at %lld ms; %u entries (ms what x count queued lag_ms sent acked attempts control):",
           start_max_lag / 1000, start_peak_ms, start_drain_ms, start_gap / 1000, start_gap_at / 1000,
           start_n);
    for (unsigned k = start_n > 48 ? start_n - 48 : 0; k < start_n; k++) {
        unsigned i = k % 48;
        printf(" %u%c%u/%u/%d/%u/%u/%u/%u", start_log[i].ms, start_log[i].what, start_log[i].count,
               start_log[i].queued, start_log[i].lag_ms, start_log[i].sent, start_log[i].acked,
               start_log[i].attempts, start_log[i].control);
    }
    printf("\n[start] before the longest pause:");
    for (unsigned i = 0; i < 12; i++)
        printf(" %u%c%u/%u/%d/%u/%u/%u/%u", gap_log[i].ms, gap_log[i].what, gap_log[i].count,
               gap_log[i].queued, gap_log[i].lag_ms, gap_log[i].sent, gap_log[i].acked, gap_log[i].attempts,
               gap_log[i].control);
    printf("; at its end attempts %u acked %u control %u queued %u\n", gap_now[0], gap_now[1], gap_now[2],
           gap_now[3]);
}
#define START_NOTE(w, lag) start_note(now, (w), (lag))
#else
#define START_NOTE(w, lag) ((void)0)
#endif
static void streaming(void *ctx, bool on) {
    RF_PRINT("AVDTP peer stream state %u\n", on);
    fill_deadline_us = 0;
    __atomic_store_n(&waiting_for_pcm, false, __ATOMIC_RELEASE);
    __atomic_store_n(&waiting_for_space, false, __ATOMIC_RELEASE);
    s3bt_player_route(on);
    priming_pcm = on;
    encoding = on;
    pacing_start = esp_timer_get_time();
    pacing_samples = 0;
    stream_started_at = pacing_start;
#if CONFIG_S3BT_DIAG
    start_n = 0;
    start_dump = on; /* printed 3 s in */
    start_last = start_gap = start_gap_at = start_max_lag = start_peak_ms = 0;
    start_drain_ms = -1;
#endif
    encoded_count = 0;
    rate_window_start = pacing_start;
    stream_ack_start = ack_at_window = __atomic_load_n(&ack_samples, __ATOMIC_RELAXED);
    source_at_window = s3bt_player_blocks_written(&overruns_at_window);
    submitted_samples = 0;
    delivery_debt = 0;
    attempts_at_window = __atomic_load_n(&media_attempts, __ATOMIC_RELAXED);
    start_acks = __atomic_load_n(&fragment_acks, __ATOMIC_RELAXED);
    start_retries = __atomic_load_n(&fragment_retries, __ATOMIC_RELAXED);
    ceiling_frames = 0;
    probe_start = rate_window_start;
    probe_ack = ack_at_window;
    probe_attempts = attempts_at_window;
    skipped_windows = skipped_samples = 0;
    br_starve_init(&starve, __atomic_load_n(&media_empty_total, __ATOMIC_RELAXED));
    dropouts_at_window = s3bt_player_dropouts();
    e0_at_window = s3bt_cpu_cycles[S3BT_CPU_E0];
    isr_at_window = s3bt_cpu_cycles[S3BT_CPU_ISR];
    cpu_at_window = cpu_total();
    stream_cpu_at_window = s3bt_cpu_cycles[S3BT_CPU_STREAM];
    frames_at_window = frames_encoded;
}
#if CONFIG_S3BT_DIAG
/* The level the sink will hear: each scale factor is log2 of a subband's peak, so a volume of 50 %
 * lowers their mean by 1.00 and 25 % by 2.00 against 100 % on the same programme (console "stats"). */
static uint64_t sf_sum, sf_count;
static uint32_t sf_frames;
static void scale_factor_tally(const uint8_t *f) {
    if (f[0] != 0x9c)
        return;
    const unsigned mode = (f[1] >> 2) & 3u, subbands = f[1] & 1u ? 8u : 4u;
    const unsigned nibbles = (mode ? 2u : 1u) * subbands;
    const uint8_t *p = f + 4 + (mode == 3 ? subbands / 8u + (subbands == 4u) : 0u);
    unsigned sum = 0;
    for (unsigned k = 0; k < nibbles; ++k)
        sum += (p[k >> 1] >> (k & 1u ? 0 : 4)) & 15u;
    sf_sum += sum;
    sf_count += nibbles;
    sf_frames++;
}
#endif
static unsigned max_lag_ms = CONFIG_S3BT_MAX_LAG_MS;
void s3bt_set_max_lag_ms(unsigned ms) {
    __atomic_store_n(&max_lag_ms, ms < 20 ? 20 : ms, __ATOMIC_RELAXED);
}
unsigned s3bt_max_lag_ms(void) {
    return __atomic_load_n(&max_lag_ms, __ATOMIC_RELAXED);
}
static bool ahead_pass; /* fill_media's second packet of a wake */
#ifndef CONFIG_S3BT_ENCODE_AHEAD
#define CONFIG_S3BT_ENCODE_AHEAD 0
#endif
static volatile bool encode_ahead = CONFIG_S3BT_ENCODE_AHEAD;
void s3bt_set_encode_ahead(bool on) {
    encode_ahead = on;
}
static bool sent_one; /* fill_media_pass sent a packet */
static void fill_media_pass(void);
/* With S3BT_ENCODE_AHEAD a wake that sent a packet also encodes the next
 * one, one packet ahead of its time: a wake's cold start (code and state
 * fetched again after the application ran) is paid once for two packets. */
static void fill_media(void) {
    sent_one = false;
    fill_media_pass();
    /* Only while two packets, and a 10 ms margin, fit in the lead: the wakes
     * come two packets apart, and the source is buffered only about the lead
     * ahead. With small frames a packet is up to 15 frames (43 ms at 44.1 kHz):
     * two of them, 86 ms between wakes, outran an 80 ms lead and ran dry. */
    if (sent_one && encoding && encode_ahead &&
        2u * frames_per_sdu * s3bt_sbc_pcm_samples_per_frame(&negotiated) + media_hz / 100u <=
            s3bt_player_lead()) {
        ahead_pass = true;
        fill_media_pass();
        ahead_pass = false;
    }
}
static __attribute__((noinline)) void fill_media_pass(void) {
    fill_deadline_us = 0;
    __atomic_store_n(&waiting_for_pcm, false, __ATOMIC_RELEASE);
    int64_t now = esp_timer_get_time();
    if (!encoding || !br_upper_can_send_media(&upper)) {
        if (encoding)
            START_NOTE('C', 0);
        return;
    }
    if (priming_pcm) {
        /* Start the media clock with enough real PCM for two feeder intervals
         * of jitter. Keep producing silence if the source itself stays paused. */
        unsigned reserve = media_hz * 3 / 100;
        int64_t timeout = stream_started_at + 50000;
        __atomic_store_n(&waiting_for_pcm, true, __ATOMIC_RELEASE);
        if (now < timeout && s3bt_player_samples_ready() < reserve) {
            fill_deadline_us = timeout;
            START_NOTE('P', 0);
            return;
        }
        __atomic_store_n(&waiting_for_pcm, false, __ATOMIC_RELEASE);
        priming_pcm = false;
        pacing_start = now;
    }
#if CONFIG_S3BT_DIAG
    if (now - stream_started_at > 10000000)
        start_print();
    if (now - stream_started_at <= 10000000) {
        if (start_last && now - start_last > start_gap) {
            start_gap = now - start_last, start_gap_at = now - stream_started_at;
            /* The outcomes just before the longest pause so far, and the radio's counts now. */
            for (unsigned k = 0; k < 12; k++)
                gap_log[k] = start_n > 11 - k ? start_log[(start_n - 12 + k) % 48] : (typeof(gap_log[0])){0};
            gap_now[0] = media_attempts, gap_now[1] = media_acked, gap_now[2] = sent_data,
            gap_now[3] = media_queued();
        }
        start_last = now;
    }
#endif
    update_load_rate(now);
    /* The application's ceiling moved: taken up between packets, at once. */
    if (!encoded_count && __atomic_exchange_n(&app_ceiling_moved, false, __ATOMIC_ACQUIRE))
        apply_load_rate();
    /* Arm before reading the queue so a concurrent dequeue cannot be missed. */
    __atomic_store_n(&waiting_for_space, true, __ATOMIC_RELEASE);
    if (media_queued() >= 2) {
        START_NOTE('Q', now - pacing_start - (int64_t)pacing_samples * 1000000 / (media_hz ? media_hz : 1));
        return;
    }
    __atomic_store_n(&waiting_for_space, false, __ATOMIC_RELEASE);
    /* 16-byte aligned for the analysis filter's vector loads. */
    static S3BT_BSS_PCM int16_t pcm[256] __attribute__((aligned(16)));
    unsigned used = 0, count = 0, fps = s3bt_sbc_sample_rate_hz(negotiated.freq),
             n = s3bt_sbc_pcm_samples_per_frame(&negotiated);
    if (!fps)
        return;
    int64_t elapsed = now - pacing_start;
    int64_t lag = elapsed * fps - (int64_t)pacing_samples * 1000000;

    if (n != 128 || (media_hz != 16000 && media_hz != 32000 && media_hz != 44100 && media_hz != 48000))
        return;
    unsigned size = s3bt_sbc_frame_length(&negotiated);
    unsigned packet_frames = frames_per_sdu;
    unsigned packet_samples = packet_frames * n;
    if (!packet_samples)
        return;
    /* How far past the next packet's due time this pass runs, with nothing
     * queued for the radio: the empty exchanges meanwhile were the encoder's. */
    br_starve_pass(&starve, __atomic_load_n(&media_empty_total, __ATOMIC_RELAXED),
                   !media_queued() && !outgoing_media->n, (lag - (int64_t)packet_samples * 1000000) / fps);
    if (lag < 0 && !(ahead_pass && -lag <= (int64_t)packet_samples * 1000000)) {
        fill_deadline_us = now + (-lag + fps - 1) / fps;
        START_NOTE('W', lag / fps);
        return;
    }
    /* Skip whole frames only when the queue is empty and the stream exceeds the configured lag limit. Short
     * stalls can drain without losing PCM. */
    const int64_t skip_after_us = (int64_t)__atomic_load_n(&max_lag_ms, __ATOMIC_RELAXED) * 1000;
    if (lag > (int64_t)fps * skip_after_us && !encoded_count) {
        unsigned skip = (unsigned)(lag / (1000000LL * n)) * n;
        START_NOTE('S', lag / fps);
#if CONFIG_S3BT_DIAG
        start_dump = true;
        start_print(); /* the ring up to this skip */
#endif
        skipped_windows++;
        RF_STAT(skipped_samples += skip);
        /* The stream stays continuous: the late PCM is dropped at the input (never sent), the media
         * timestamps and sequence numbers go on as if nothing was missed, and the encoder's clock is moved to
         * now -- no catch-up burst, no timestamp gap. */
        pacing_start += (int64_t)skip * 1000000 / (int64_t)media_hz;
        s3bt_player_discard_backlog();
        fill_deadline_us = now;
        return;
    }
    /* PCM arrives in 10 ms blocks. Even a perfectly punctual producer has
     * no block at the first 8 ms codec deadline. Give a missing frame two
     * feeder periods of slack. Available audio is still encoded immediately. */
    const int64_t padding_slack = (int64_t)fps * 20000;
    unsigned available = s3bt_player_samples_ready();
    uint8_t *encoded = staging_media->data + BR_SBC_MEDIA_HEADER_BYTES;
    const size_t capacity = sizeof(staging_media->data) - BR_SBC_MEDIA_HEADER_BYTES;
    count = encoded_count;
    used = count * size;
    while (count < packet_frames) {
        if (available < n) {
            int64_t remaining = (int64_t)(count + 1) * n * 1000000 + padding_slack - lag;
            if (remaining > 0) {
                __atomic_store_n(&waiting_for_pcm, true, __ATOMIC_RELEASE);
                available = s3bt_player_samples_ready();
                if (available < n) {
                    fill_deadline_us = now + (remaining + fps - 1) / fps;
                    break;
                }
                __atomic_store_n(&waiting_for_pcm, false, __ATOMIC_RELEASE);
            }
        }
        S3BT_CPU_TASK_START(c0);
        const int16_t *frame = s3bt_player_pcm(pcm);
        available = available > n ? available - n : 0;
        size_t bytes = s3bt_sbc_encode_media(frame, (unsigned)s3bt_volume(), encoded + used, capacity - used);
        S3BT_CPU_TASK_STOP(S3BT_CPU_STREAM, c0);
        frames_encoded++;
        ceiling_frames += negotiated.bitpool == load_rate.max_bitpool;
        if (bytes != size)
            return;
#if CONFIG_S3BT_DIAG
        scale_factor_tally(encoded + used);
#endif
        used += size;
        count++;
    }
    encoded_count = count;
    if (count < packet_frames)
        return;
    if (encoded_count) {
        if (br_upper_send_media_inplace(&upper, staging_media->data, encoded_count * size, encoded_count,
                                        n)) {
            submitted_samples += encoded_count * n;
            pacing_samples += encoded_count * n;
            encoded_count = 0;
            START_NOTE('E', lag / fps);
            fill_deadline_us = pacing_start + ((int64_t)pacing_samples * 1000000 + fps - 1) / fps;
            sent_one = true;
        } else {
            START_NOTE('F', lag / fps);
        }
    }
    if (pacing_samples >= fps) {
        pacing_samples -= fps;
        pacing_start += 1000000;
    }
}
static void slot_grant(void *arg, uint8_t n, uint8_t why, uint8_t err) {
    peer_wide = n >= 3;
#if CONFIG_S3BT_MEDIA_DH5
    peer_five = n >= 5;
#endif
    RF_LOG("[s3bt] peer max slots %u (its features: 3-slot %u, 5-slot %u)\n", n, link_manager.peer_feat0 & 1u,
           (link_manager.peer_feat0 >> 1) & 1u); /* (the media packets' width follows it) */
}
static bool persist_bond(void) {
    uint8_t key[16], address[6];
    portENTER_CRITICAL(&bond_lock);
    bool pending = commit_pending;
    if (pending) {
        memcpy(key, authenticated_key, sizeof(key));
        memcpy(address, authenticated_address, 6);
    }
    portEXIT_CRITICAL(&bond_lock);
    if (!pending)
        return false;
    s3bt_peer_t peer = {0};
    memcpy(peer.address, address, 6);
    memcpy(peer.key, key, sizeof(key));
    esp_err_t err = s3bt_devices_save(&peer);
    if (err != ESP_OK) {
        RF_PRINT("Bond persistence failed: %s\n", esp_err_to_name(err));
        return false;
    }
    portENTER_CRITICAL(&bond_lock);
    if (!memcmp(key, authenticated_key, sizeof(key)) && !memcmp(address, authenticated_address, 6))
        commit_pending = false;
    portEXIT_CRITICAL(&bond_lock);
    return true;
}
static void save_authenticated_key(void) {
    if (!have_pending_key || !link_manager.authenticated)
        return;
    have_pending_key = false;
    memcpy(stored_key, pending_key, sizeof(stored_key));
    has_stored_key = true;
    portENTER_CRITICAL(&bond_lock);
    memcpy(authenticated_key, pending_key, sizeof(authenticated_key));
    memcpy(authenticated_address, link_manager.peer_bdaddr, sizeof(authenticated_address));
    commit_pending = true;
    portEXIT_CRITICAL(&bond_lock);
}
static uint8_t disconnect_reason; /* 0: none known yet */
/* Remote name requests (Core Vol 2 Part C 4.3.5) after a scan, for found devices without a name: the
 * device manager pages each in turn while idle, the link manager asks its features and then its name
 * (BR_LMP_GOAL_NAME_ONLY: no host connection, authentication, encryption or L2CAP on that link), and the link
 * is detached with LMP_detach. Any command stops them; the application sees no connection events for these
 * links, only S3BT_EVT_FOUND_NAME. */
/* Allow two blind 5.12 s cycles after the optional clock-guided phase.
 * A user command can interrupt the background lookup at any time. */
enum { name_page_ms = 10240, name_link_ms = 2500 };
static volatile bool name_probe, name_probe_done;
static void setup_done(void *ctx, bool ok, uint8_t reason) {
    if (link_manager.goal == BR_LMP_GOAL_NAME_ONLY) {
        /* A remote name request ends here, with or without its name: no profiles, no pairing event. */
        name_probe_done = true;
        if (!ok && !disconnect_reason)
            disconnect_reason = reason;
        return;
    }
    if (ok)
        br_upper_start_initiator(&upper);
    else if (!disconnect_reason)
        disconnect_reason = reason;
    if (ok && !link_manager.encrypted) {
        /* Deferred pairing: the link is up without a key; no pairing event. */
        RF_LOG("[bt] link set up unauthenticated (pairing deferred to the peer)\n");
        return;
    }
    if (ok)
        RF_LOG("[bt] authentication source %s\n", derived_on_link ? (started_with_key ? "replacement" : "new")
                                                  : started_with_key ? "saved"
                                                                     : "unknown");
    s3bt_event_t e = {.type = S3BT_EVT_PAIRING, .pairing = {ok, ok ? 0 : reason}};
    s3bt_emit(&e);
    RF_PRINT("LMP setup completion ok %u reason %02x\n", ok, reason);
}
static void mark_key(void *ctx, const uint8_t peer[6], const uint8_t key[16]) {
    memcpy(pending_key, key, 16);
    derived_on_link = true;
    have_pending_key = true;
    RF_LINE("LMP link key derived");
}
static void mark_encryption(void *ctx, const uint8_t en_rand[16], const uint8_t key[16]) {
    uint8_t req[17] = {17 << 1};
    memcpy(req + 1, en_rand, 16);
    memcpy(session_key, key, 16);
    enc_wait = true;
    __atomic_store_n(&encrypted_rx, true, __ATOMIC_RELEASE);
    queue_pdu(NULL, req, 17);
    RF_LINE("LMP requested encryption transition");
}
static void remote_name(void *ctx, const char *name) {
    if (link_manager.goal == BR_LMP_GOAL_NAME_ONLY) {
        RF_LOG("[bt] remote name %02x:%02x:%02x:%02x:%02x:%02x \"%s\"\n", peer_address[5], peer_address[4],
               peer_address[3], peer_address[2], peer_address[1], peer_address[0], name);
        s3bt_devices_found_name(peer_address, name, true);
        name_probe_done = true;
    } else {
        s3bt_devices_named(name);
    }
}
/* The peer stops encryption (to restart it with a fresh key). Until its LMP_accepted arrives a reply may come
 * either way: decode_poll tries the cipher, then plain. */
static void stop_encryption(void *ctx, int stage) {
    if (stage == 0) {
        stop_wait = true;
    } else {
        __atomic_store_n(&encrypted_rx, false, __ATOMIC_RELEASE);
        encrypted_tx = false;
        stop_wait = false;
    }
    RF_LOG("[bt] encryption stop stage %d\n", stage);
}
int s3bt_link_power(void) {
    return !live ? 0 : sniff_on ? 2 : slow_polling ? 1 : 0;
}
#if CONFIG_S3BT_DIAG
static unsigned link_mode(void) {
    return sniff_on ? 2 : slow_polling ? 1 : 0;
}
#endif
#if CONFIG_S3BT_SNIFF
/* Sniff policy, in the manager task. */
static int64_t sniff_idle_since, sniff_retry_at;
static unsigned sniff_counters;
#if CONFIG_S3BT_SNIFF_MODEM_SLEEP
static bool modem_sleeping;
#endif
static bool wants_active(void) {
    return encoding || s3bt_streaming || start_media || media_active || media_queued() || outgoing_media->n ||
           uxQueueMessagesWaiting(upper_tx);
}
/* Request eight receive slots for both sniff attempt and timeout.
 * Accept even peer intervals from 20 ms to 1.28 s. */
static br_sniff_params_t local_sniff_params(void) {
    return (br_sniff_params_t){.init2 = (adv_t >> 27) & 1u,
                               .d = 0,
                               .t = CONFIG_S3BT_SNIFF_INTERVAL_SLOTS & ~1u,
                               .attempt = 8,
                               .timeout = 8};
}
static int judge_sniff(void *ctx, br_sniff_params_t *p) {
    if (wants_active() || detach_state != DETACH_IDLE || sniff_counters >= 2)
        return -1;
    if (!(p->t & 1u) && !(p->d & 1u) && p->t >= 32 && p->t <= 2048 && p->d < p->t && p->attempt >= 1 &&
        p->attempt <= p->t / 2)
        return 1;
    sniff_counters++;
    *p = local_sniff_params();
    return 0;
}
static void sniff_event(void *ctx, br_sniff_event_t ev, const br_sniff_params_t *p) {
    sniff_counters = 0;
    if (ev == BR_SNIFF_EV_REFUSED) {
        sniff_retry_at = esp_timer_get_time() + 30000000;
        return;
    }
    portENTER_CRITICAL(&sniff_lock);
    if (ev == BR_SNIFF_EV_STAGE) {
        sniff_staged = *p;
        sniff_staged_ok = true;
    } else if (live) {
        sniff_cfg = *p;
        sniff_anchor = (adv_t - 4u * sniff_cfg.attempt - 64u) & clock_mask;
        sniff_on = true;
    }
    portEXIT_CRITICAL(&sniff_lock);
}
/* Leave sniff before a stream or signalling; ask for it after an idle
 * spell. traffic: a PDU or L2CAP fragment arrived in this pass. */
static void sniff_step(bool traffic) {
    int64_t now = esp_timer_get_time();
#if CONFIG_S3BT_SNIFF_MODEM_SLEEP
    if (modem_sleeping != (live && sniff_on)) {
        modem_sleeping = live && sniff_on;
        if (modem_sleeping)
            esp_bt_sleep_enable();
        else
            esp_bt_sleep_disable();
    }
#endif
    bool busy = !live || traffic || wants_active();
    if (busy)
        sniff_idle_since = now;
    if (!live)
        return;
    if (link_manager.sniff_state == BR_SNIFF_ON) {
        if (busy)
            br_lmp_request_unsniff(&link_manager);
        return;
    }
    if (busy || sniff_on || link_manager.sniff_state != BR_SNIFF_OFF || detach_state != DETACH_IDLE ||
        afh_pending || uxQueueMessagesWaiting(lmp_tx) || now < sniff_retry_at ||
        now - sniff_idle_since < CONFIG_S3BT_SNIFF_IDLE_MS * 1000LL)
        return;
    br_sniff_params_t p = local_sniff_params();
    if (!br_lmp_request_sniff(&link_manager, &p))
        sniff_retry_at = now + 30000000; /* the peer lacks sniff, or setup is not finished */
}
#endif
static void manager_task(void *ctx) {
    const uint8_t *local = local_key_addr;
    br_lmp_ops_t ops = {
        .send_lmp = queue_pdu,
        .random_bytes = entropy,
        .on_setup_done = setup_done,
        .on_remote_name = remote_name,
        .on_peer_max_slots = slot_grant,
        .on_link_key = mark_key,
        .start_encryption = mark_encryption,
        .stop_encryption = stop_encryption,
#if CONFIG_S3BT_SNIFF
        .sniff_policy = judge_sniff,
        .on_sniff = sniff_event,
#endif
    };
    /* Static: a move (s3bt_move_task) makes this task again on another core, and the new one goes on from
     * here. */
    static uint32_t tick;
    static bool link_up, link_probe;
    manager_handle = xTaskGetCurrentTaskHandle(); /* (a move's new task: its notifications from now on) */
    for (;;) {
        if (lmp_gate == LMP_PARK) {
            lmp_parked = LMP_PARK;
            while (lmp_gate == LMP_PARK)
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            lmp_parked = 0;
            tick = xTaskGetTickCount();
            continue;
        }
        move_gate(S3BT_TASK_LMP, manager_task, "lmp");
        if (link_up && (!live || (generation && manager_generation != generation))) {
            /* LMP_detach from the peer, our own detach, a failed setup, or silence. */
            link_up = false;
            s3bt_event_t e = {.type = S3BT_EVT_DISCONNECTED};
            e.disconnected.reason = disconnect_reason ? disconnect_reason : 0x08;
            if (!given_up.told) {
                given_up.told = true;
                RF_LOG("[s3bt] link given up: nothing heard for %lu ms, up for %lu ms (%s, %u polls left of "
                       "400)\n",
                       (unsigned long)(given_up.quiet * 5u / 16u), (unsigned long)(given_up.up * 5u / 16u),
                       given_up.slow ? "slow polling: by the time since the last reply"
                                     : "by unanswered polls",
                       given_up.polls_left);
            }
            if (!link_probe)
                s3bt_emit(&e); /* a remote name request's link is not the application's */
        }
        if (generation && manager_generation != generation) {
            manager_generation = generation;
            link_up = true;
            link_probe = name_probe;
            disconnect_reason = 0;
            s3bt_event_t e = {.type = S3BT_EVT_CONNECTED};
            s3bt_addr_from_wire(&e.peer.addr, peer_address);
            if (!link_probe)
                s3bt_emit(&e);
            peer_wide = false;
#if CONFIG_S3BT_MEDIA_DH5
            peer_five = false;
#endif
            encoding = false;
            media_active = false;
            reset_media_queue();
            br_upper_ops_t up_ops = {.send_l2cap_pdu = send_sdu,
                                     .on_avdtp_ready = ready_media,
                                     .on_stream_state = streaming,
                                     .on_avrcp_state = query_volume,
                                     .on_peer_volume = peer_volume,
                                     .on_passthrough = passthrough,
                                     .on_peer_battery = peer_battery};
            br_upper_init(&upper, &up_ops, 18, true);
            upper.sbc_profiles = codec_profiles();
            upper_used = upper_need = 0;
            start_media = false;
#if CONFIG_S3BT_SNIFF
            sniff_counters = 0;
            sniff_retry_at = 0;
            sniff_idle_since = esp_timer_get_time();
#endif
            br_lmp_init(&link_manager, &ops, local, s3bt_local_name, s3bt_local_pin);
            link_manager.defer_pairing = false;
#if CONFIG_S3BT_MEDIA_DH5
            link_manager.tx_slots_max = 5; /* DH5 media when the peer has and grants 5 slots */
#endif
            started_with_key = has_stored_key;
            derived_on_link = false;
            have_pending_key = false;
            enc_wait = false;
            if (has_stored_key) {
                br_lmp_set_link_key(&link_manager, stored_key);
                RF_LINE("Loaded previously authenticated link key");
            }
            /* A remote name request (name_probe): LMP_name_req from offset 0 until the name is whole
             * (br_lmp.cpp), then the device manager detaches. */
            br_lmp_start(&link_manager, peer_address,
                         link_probe ? BR_LMP_GOAL_NAME_ONLY : BR_LMP_GOAL_CONNECT);
            tick = xTaskGetTickCount();
        }
        lmp_msg_t m;
        TickType_t wait = 0; /* Notifications below cover both PCM and signaling. */
        bool traffic = false;
        if (xQueueReceive(lmp_rx, &m, wait) && m.generation == manager_generation && m.n) {
            traffic = true;
            if (m.llid != 3) {
                if (!link_probe)
                    receive_fragment(&m); /* a remote name request's link carries no L2CAP */
            } else {
                RF_PRINT("LMP verified peer PDU opcode %u bytes %u\n", m.d[0] >> 1, m.n);
                if (enc_wait && m.n >= 2 && (m.d[0] >> 1) == 3 && m.d[1] == 17) {
                    enc_wait = false;
                    br_lmp_on_encryption_state(&link_manager, 0, true);
                }
                if ((m.d[0] >> 1) == 7 && m.n >= 2 && !disconnect_reason) /* LMP_detach */
                    disconnect_reason = m.d[1];
                br_lmp_on_pdu(&link_manager, m.d, m.n);
                /* SRES proves possession of this key even when later profile setup fails. */
                if (have_pending_key)
                    save_authenticated_key();
            }
        }
        if (!live && encoding)
            streaming(NULL, false);
        if (live)
            fill_media();
        if (start_media) {
            start_media = false;
            br_upper_request_start(&upper);
        }
#if CONFIG_S3BT_SNIFF
        if (manager_generation)
            sniff_step(traffic);
#else
        (void)traffic;
#endif
        if (manager_generation && xTaskGetTickCount() - tick >= pdMS_TO_TICKS(500)) {
            if (live && media_active)
                update_media_map();
            br_lmp_on_tick(&link_manager);
            br_upper_on_tick(&upper);
            tick = xTaskGetTickCount();
        }
        if (!uxQueueMessagesWaiting(lmp_rx)) {
            /* In sniff nothing needs a 40 ms pass: wake for the 500 ms tick. */
            TickType_t idle = pdMS_TO_TICKS(sniff_on ? 250 : 40);
            if (encoding && manager_generation) {
                TickType_t age = xTaskGetTickCount() - tick;
                idle = age < pdMS_TO_TICKS(500) ? pdMS_TO_TICKS(500) - age : 0;
            }
            int64_t now = esp_timer_get_time();
            TickType_t timeout = wait_until(fill_deadline_us, now, idle);
            ulTaskNotifyTake(pdTRUE, timeout);
        }
    }
}
typedef struct {
    uint32_t code;
    uint8_t shift, length, channel, prefix[12];
} window_t;
static S3BT_BSS_TABLES window_t late_windows[64][8];
static const window_t *late;
static unsigned late_trials, late_valid, late_available, peer_flags;
/* BLE whitening for capture channels 38 and 39, seeded with channel | 64,
 * LSB first with polynomial feedback 0x88. */
static const uint8_t masks[2][40] = {
    {
        0xd6, 0xc5, 0x44, 0x20, 0x59, 0xde, 0xe1, 0x8f, 0x1b, 0xa5, 0xaf, 0x42, 0x7b, 0x4e,
        0xcd, 0x60, 0xeb, 0x62, 0x22, 0x90, 0x2c, 0xef, 0xf0, 0xc7, 0x8d, 0xd2, 0x57, 0xa1,
        0x3d, 0xa7, 0x66, 0xb0, 0x75, 0x31, 0x11, 0x48, 0x96, 0x77, 0xf8, 0xe3,
    },
    {
        0x1f, 0x37, 0x4a, 0x5f, 0x85, 0xf6, 0x9c, 0x9a, 0xc1, 0xd6, 0xc5, 0x44, 0x20, 0x59,
        0xde, 0xe1, 0x8f, 0x1b, 0xa5, 0xaf, 0x42, 0x7b, 0x4e, 0xcd, 0x60, 0xeb, 0x62, 0x22,
        0x90, 0x2c, 0xef, 0xf0, 0xc7, 0x8d, 0xd2, 0x57, 0xa1, 0x3d, 0xa7, 0x66,
    },
};
static void choose_window(const br_radio_tx_req_t *packet, window_t *w, unsigned needed) {
    const uint8_t *air = packet->tx_payload + 1;
    for (unsigned sh = 18; sh <= 72; sh++) {
        uint64_t bits = 0;
        for (unsigned k = 0; k < 48; k++)
            bits |= (uint64_t)((air[(sh + k) / 8] >> ((sh + k) % 8)) & 1) << k;
        for (unsigned ci = 0; ci < 3; ci++) {
            uint16_t hdr = (bits >> 32) ^ (ci ? masks[ci - 1][0] | (masks[ci - 1][1] << 8) : 0);
            unsigned type = hdr & 15, len = hdr >> 8;
            if (!(type == 0 || type == 2 || type == 4 || type == 6) || len > 37 || sh + 8 * len < needed)
                continue;
            w->shift = sh;
            w->length = len;
            w->channel = ci ? ci + 37 : 0;
            w->code = bits;
            memcpy(w->prefix, air + 6, sizeof(w->prefix));

            break;
        }
        if (w->shift)
            break;
    }
}
static void prepare_windows(void) {
    /* The local Classic address and header templates are fixed for the
     * lifetime of the firmware. Every controller restart uses the same table. */
    static bool ready;
    if (ready)
        return;
    for (unsigned seed = 0; seed < 64; seed++)
        for (unsigned flags = 0; flags < 8; flags++) {
            br_pkt_hdr_t h = {.lt_addr = 1,
                              .flow = 1,
                              .arqn = (flags >> 1) & 1,
                              .seqn = flags & 1,
                              .type = (flags & 4) ? BR_PKT_DH1 : BR_PKT_DM1};
            uint8_t body[1] = {0};
            br_radio_tx_req_t frame;
            if (!br_air_build_packet_tx(local_sync, LOCAL_UAP, 64 | seed, &h, body, 1, NULL, NULL, 0, 0,
                                        BR_TX_MODE_IN_PAYLOAD, &frame))
                continue;
            window_t *w = &late_windows[seed][flags];
            choose_window(&frame, w, 314);
            RF_STAT(if (w->shift) late_available++);
        }
    ready = true;
    RF_PRINT("Late windows available %u of 512\n", late_available);
}
static unsigned rx_ble_channel(void) {
    if (inquiry || last_poll)
        return late ? late->channel : 0;
    return page_ble_channel;
}
static bool need_payload_retry, reply_decoded;
#if CONFIG_S3BT_DIAG
static unsigned decode_tally[2]; /* Attempts and decoded replies. */
#endif
static S3BT_ISR_COLD unsigned unpack_window(const window_t *window, const volatile uint16_t *buffer,
                                            uint8_t raw[44]) {
    unsigned sh = window->shift;
    unsigned raw_length = (sh + 8 * window->length + 7) / 8;
    if (raw_length > 44)
        raw_length = 44;
    unsigned prefix_bytes = sh / 8;
    unsigned shift = sh % 8;
    memcpy(raw, window->prefix, prefix_bytes);
    unsigned carry = window->prefix[prefix_bytes] & ((1u << shift) - 1u);
    const volatile uint8_t *source = (const volatile uint8_t *)buffer;
    const uint8_t *mask = window->channel ? masks[window->channel - 38] + 2 : NULL;
    unsigned dst = prefix_bytes;
    for (unsigned j = 0; j < window->length && dst < raw_length; j++) {
        unsigned byte = source[j];
        if (mask)
            byte ^= mask[j];
        unsigned joined = carry | (byte << shift);
        raw[dst++] = (uint8_t)joined;
        carry = joined >> 8;
    }
    if (dst < raw_length)
        raw[dst] = (uint8_t)carry;
    return raw_length;
}
/* Part C 4.5.3: the central enters sniff at the baseband ACK of its
 * LMP_accepted for the peer's LMP_sniff_req (parameters staged by the link
 * manager), and leaves it at the ACK of LMP_unsniff_req or of LMP_accepted
 * for the peer's. Radio context. */
static S3BT_ISR_COLD void sniff_pdu_acked(const uint8_t *d, unsigned n) {
    unsigned op = d[0] >> 1;
    if (op == 3 && n >= 2 && d[1] == 23 && sniff_staged_ok) {
        sniff_cfg = sniff_staged;
        sniff_staged_ok = false;
        /* No extra exchange before the first real anchor. */
        sniff_anchor = (adv_t - 4u * sniff_cfg.attempt - 64u) & clock_mask;
        sniff_on = true;
    } else if (op == 24 || (op == 3 && n >= 2 && d[1] == 24)) {
        sniff_on = false;
        sniff_staged_ok = false;
        poll_left_refill();
        activity_clk = adv_t;
    }
}
/* Where prog's cycles go (S3BT_DIAG): reply decode, media copy and CRC,
 * packet build (with the E0 XOR), exchange-memory copy. */
#if CONFIG_S3BT_DIAG
static uint32_t prog_part_cycles[11], prog_part_count[11];
#define PROG_PART(i, stmt)                                                                                   \
    do {                                                                                                     \
        uint32_t t0_ = (uint32_t)esp_cpu_get_cycle_count();                                                  \
        stmt;                                                                                                \
        prog_part_cycles[i] += (uint32_t)esp_cpu_get_cycle_count() - t0_;                                    \
        prog_part_count[i]++;                                                                                \
    } while (0)
#else
#define PROG_PART(i, stmt)                                                                                   \
    do {                                                                                                     \
        stmt;                                                                                                \
    } while (0)
#endif
/* The first decoded reply after a page: the link is up (once a link). */
static S3BT_ISR_COLD void link_up(void) {
    if (probing_without_id) {
        RF_STAT(confirmed_without_id++);
        probing_without_id = false;
    }
    encrypted_tx = false;
    encrypted_rx = false;
    /* A new link owes no detach (one left from s3bt_detach_now on a link that then ended; otherwise already
     * idle). */
    detach_state = DETACH_IDLE;
    activity_clk = heard_clk = link_up_clk = poll_rx_clk; /* setup traffic follows at the full rate */
    focused_page = false;
    first_plan.active = false;
    live = true;
    RF_STAT(pg_diag.live++);
    tx_seq = false;
    rx_ack = false;
    seen_seq = false;
    pending_data.n = 0;
    control_sdu_open = false;
    afh_scheduled = afh_enabled = afh_pending = observed_media = false;
    observed_attempts = 0;
    memset(&observations, 0, sizeof(observations));
    portENTER_CRITICAL_ISR(&map_lock);
    memset(setup_samples, 0, sizeof(setup_samples));
    portEXIT_CRITICAL_ISR(&map_lock);
    setup_books = setup_granted = 0;
    generation++;
    /* Wake an idle link manager before the first peer PDU arrives. */
    lmp_msg_t wake = {.generation = generation};
    xQueueSendFromISR(lmp_rx, &wake, NULL);
    wake_manager_from_isr();
}
/* The peer acknowledged an LMP or L2CAP signalling packet. */
static S3BT_ISR_COLD void data_acked(void) {
    if (detach_state == DETACH_SENT && pending_data.llid == 3 && pending_data.n == 2 &&
        pending_data.d[0] == (7u << 1))
        detach_state = DETACH_ACKED;
    if (pending_data.llid == 3 && pending_data.d[0] == (60u << 1))
        afh_acknowledged = true;
    if (pending_data.llid == 3)
        sniff_pdu_acked(pending_data.d, pending_data.n);
    if (pending_data.llid != 3)
        control_sdu_open = pending_data.more;
    pending_data.n = 0;
    tx_seq = !tx_seq;
    RF_STAT(lmp_tx_acks++);
}
/* A DM1/DH1 from the peer (LMP or L2CAP signalling): acknowledged, checked
 * for a repeat and queued for the link manager. Streaming replies are NULLs. */
static S3BT_ISR_COLD void peer_payload(const br_rx_decoded_t *received, bool crypt) {
    const br_rx_decoded_t out = *received;
    rx_ack = out.crc_ok;
    need_payload_retry = !rx_ack;
    if (!rx_ack) {
        RF_STAT(data_crc_bad++);
        return;
    }
    if (seen_seq && rx_seq == out.hdr.seqn) {
        RF_STAT(duplicate_payloads++);
        return;
    }
    uint8_t llid, flow, hb;
    uint16_t len;
    if (br_acl_hdr_unpack(false, out.body, out.body_len, &llid, &flow, &len, &hb) && llid >= 1 && llid <= 3 &&
        len && len <= sizeof(pending_data.d) && (llid != 3 || len <= 17) && len + hb <= out.body_len) {
        if (crypt && llid == 3)
            RF_STAT(encrypted_good++);
        if (llid == 3 && enc_wait && len >= 2 && (out.body[hb] >> 1) == 3 && out.body[hb + 1] == 17)
            encrypted_tx = true;
        lmp_msg_t m = {.generation = generation, .n = len, .llid = llid};
        memcpy(m.d, out.body + hb, len);
        if (xQueueSendFromISR(lmp_rx, &m, NULL) != pdTRUE) {
            rx_ack = false;
            return;
        }
        wake_manager_from_isr();
        RF_STAT(lmp_good++);
    } else if (out.body_len) {
        RF_STAT(other_payloads++);
    } else
        RF_STAT(malformed_payloads++);
    rx_seq = out.hdr.seqn;
    seen_seq = true;
    activity_clk = poll_rx_clk;
}
static S3BT_ISR_CODE void decode_poll(volatile uint16_t *buffer) {
    br_rx_decoded_t out;
    bool crypt = __atomic_load_n(&encrypted_rx, __ATOMIC_ACQUIRE);
    bool ok = false;
    if (!late) {
        if (buffer[0] != (uint16_t)(local_sync >> 48))
            return;
        RF_STAT(poll_hits++);
        RF_STAT(pg_diag.poll_sync++);
        PROG_PART(6,
                  ok = br_air_empty_reply(LOCAL_UAP, br_whiten_seed_clk(poll_rx_clk), buffer + 1, &out.hdr));
    }
    if (ok) {
        out.hec_ok = out.crc_ok = true;
        out.body_len = 0;
    } else {
        uint8_t capture[46] = {0};
        uint8_t *raw = capture + 2;
        unsigned raw_length = 37;
        if (late) {
            raw_length = unpack_window(late, buffer, raw);
        } else {
            PROG_PART(5, for (unsigned k = 0; k < raw_length; k++) raw[k] = ((volatile uint8_t *)buffer)[k]);
        }
        capture[0] = (uint8_t)(local_sync >> 32);
        capture[1] = (uint8_t)(local_sync >> 40);
        PROG_PART(6, ok = br_air_decode_capture(local_sync, LOCAL_UAP, br_whiten_seed_clk(poll_rx_clk), false,
                                                crypt ? cipher_frame : NULL, &poll_rx_clk, capture,
                                                raw_length + 2, &out));
        if (crypt && (enc_wait || stop_wait) && !(ok && out.hec_ok && out.crc_ok)) {
            crypt = false;
            ok = br_air_decode_capture(local_sync, LOCAL_UAP, br_whiten_seed_clk(poll_rx_clk), false, NULL,
                                       NULL, capture, raw_length + 2, &out);
        }
    }
    if (ok && out.hec_ok && out.hdr.lt_addr == 1) {
        if (late &&
            (!out.crc_ok || (out.hdr.type != BR_PKT_DM1 && out.hdr.type != BR_PKT_DH1) || !out.body_len)) {
            return;
        }
        if (setup_sample_open)
            setup_sample_heard = true;
        if (late)
            RF_STAT(late_valid++);
        if (out.hdr.type == BR_PKT_DM1 || out.hdr.type == BR_PKT_DH1)
            peer_flags = (out.hdr.arqn << 1) | out.hdr.seqn | (out.hdr.type == BR_PKT_DH1 ? 4 : 0);
        peer_flow = out.hdr.flow;
        RF_STAT(stops += !peer_flow);
        if (out.hdr.type == BR_PKT_NULL || out.hdr.type == BR_PKT_POLL)
            need_payload_retry = false;
        if (out.hdr.type == BR_PKT_POLL)
            rx_ack = true;
        reply_decoded = out.crc_ok || out.hdr.type == BR_PKT_NULL || out.hdr.type == BR_PKT_POLL;
        RF_STAT(hec_hits++);
#if CONFIG_S3BT_DIAG
        RF_STAT(pg_diag.hec_ok++);
        if (live) {
            unsigned m = link_mode();
            link_diag.replies[m]++;
            link_diag.crc_ok[m] += out.crc_ok;
            link_diag.late_replies += link_diag.last_late;
        }
        RF_STAT(pg_diag.crc_ok += out.crc_ok);
        RF_STAT(pg_diag.types |= 1u << out.hdr.type);
#endif
        RF_STAT(packet_types[out.hdr.type]++);
        RF_STAT(hec_types |= 1u << out.hdr.type);
        if (!live) {
            if (changing_peer)
                return;
            link_up();
        }
        poll_left = 400;
        heard_clk = poll_rx_clk;
        if (last_media && out.hdr.arqn && outgoing_media->n) {
            if (observed_media)
                observations.channels[media_channel].heard++;
            RF_STAT(engine_ack[native_tx]++);
            __atomic_store_n(&fragment_acks, fragment_acks + 1u, __ATOMIC_RELAXED);
            media_awaiting_ack = false;
            last_media = false;
            media_offset += media_fragment;
            tx_seq = !tx_seq;
            if (media_offset == outgoing_media->n) {
                outgoing_media->n = 0;
                media_offset = 0;
                RF_STAT(media_acked++);
                __atomic_fetch_add(&ack_samples, (outgoing_media->data[16] & 15u) * 128u, __ATOMIC_RELAXED);
            }
        } else if (last_media && outgoing_media->n)
            RF_STAT(media_naks++);
        if (last_data && out.hdr.arqn && pending_data.n)
            data_acked();
        if (out.hdr.type == BR_PKT_DM1 || out.hdr.type == BR_PKT_DH1)
            peer_payload(&out, crypt);
    }
}
enum { report_bytes = 80 };
typedef struct {
    uint32_t tag;
    uint8_t len;
    uint8_t data[report_bytes];
} inquiry_report_t;

static QueueHandle_t inquiry_rx;
static StaticQueue_t inquiry_queue;
static S3BT_BSS_LINK inquiry_report_t scan_storage[8];

/* ESP32-S3 ROM RX-test format accepts the Classic access code even when
 * the following bits do not describe an advertising PDU. A test event has
 * no natural receive deadline, so bound it before the next TX reservation. */
static S3BT_BSS_TABLES uint16_t inquiry_format[45], saved_scan_format[45];
static volatile uint16_t *volatile inquiry_cs;
static uint32_t saved_test_ctrl, inquiry_anchor;
static uint8_t saved_scan_freq[40];
static esp_timer_handle_t inquiry_timer;

static S3BT_ISR_COLD void stop_inquiry_event(void *arg) {
    RF_STAT(inq_diag.timer++);
    if (inquiry_cs)
        *(volatile uint32_t *)0x60031000 |= 1u << 26;
}
static S3BT_ISR_COLD void end_inquiry_window(void) {
    for (unsigned j = 0; j < 45; ++j)
        inquiry_cs[j] = saved_scan_format[j];
    *(volatile uint32_t *)0x600310d0 = saved_test_ctrl;
    inquiry_cs = NULL;
}

static int inquiry_descriptor(unsigned id);

static esp_err_t start_inquiry(void) {
    if (inquiry_format[0] != 0x001d)
        return ESP_ERR_NOT_SUPPORTED;
    const esp_timer_create_args_t timer = {.callback = stop_inquiry_event, .name = "br-inquiry"};
    esp_err_t err = esp_timer_create(&timer, &inquiry_timer);
    if (err != ESP_OK)
        return err;

    for (unsigned j = 0; j < sizeof(saved_scan_freq); ++j)
        saved_scan_freq[j] = ((volatile uint8_t *)map(0x100))[j];
    xQueueReset(inquiry_rx);
    RF_STAT(memset(&inq_diag, 0, sizeof inq_diag));
    inquiry_started_us = esp_timer_get_time();
    inquiry_new_audio = false;
    r_ip_funcs_p[0x2a4 / 4] = (uintptr_t)inquiry_descriptor;
    return ESP_OK;
}

static uint32_t previous_adv_timing; /* (below: the adv event timing a paging event holds) */
static void finish_inquiry(void) {
    if (!inquiry_timer)
        return;
    /* The last inquiry RX may still be programmed (its rx_end restores the scan's control structure and the
     * test bit): give it the timer's forced end, up to 50 ms, and restore it here if it never came. */
    for (unsigned i = 0; inquiry_cs && i < 50; i++)
        vTaskDelay(pdMS_TO_TICKS(1));
    if (inquiry_cs)
        end_inquiry_window();
    inquiry_elapsed_ms = (unsigned)((esp_timer_get_time() - inquiry_started_us) / 1000);
    r_ip_funcs_p[0x2a4 / 4] = (uintptr_t)prev_check;
    for (unsigned j = 0; j < sizeof(saved_scan_freq); ++j)
        ((volatile uint8_t *)map(0x100))[j] = saved_scan_freq[j];
    esp_timer_stop(inquiry_timer);
    esp_timer_delete(inquiry_timer);
    inquiry_timer = NULL;
}

static S3BT_ISR_COLD void program_inquiry_rx(volatile uint16_t *cs, uint32_t anchor) {
    for (unsigned j = 0; j < 45; ++j) {
        saved_scan_format[j] = cs[j];
        cs[j] = inquiry_format[j];
    }
    cs[6] = (uint16_t)peer_code;
    cs[7] = (uint16_t)(peer_code >> 16);
    cs[11] = 0;
    saved_test_ctrl = *(volatile uint32_t *)0x600310d0;
    *(volatile uint32_t *)0x600310d0 = saved_test_ctrl | (1u << 27);
    inquiry_anchor = anchor;
    inquiry_cs = cs;
    rom_clock_t now = r_rwip_time_get();
    int32_t ahead = (int32_t)((anchor - now.hs + 0x08000000) & 0x0fffffffu) - 0x08000000;
    /* The FHS ends near +634 us, EIR starts near +1518 us. Allow
     * the second 44-byte capture, then stop before the next TX (+2500 us). */
    int delay_us = (ahead * 625 - (int)now.fine) / 2 + 950;
    unsigned timeout = delay_us > 50 ? (unsigned)delay_us : 50;
    if (esp_timer_start_once(inquiry_timer, timeout) != ESP_OK &&
        esp_timer_restart(inquiry_timer, timeout) != ESP_OK)
        stop_inquiry_event(NULL);
}

static S3BT_ISR_COLD int inquiry_descriptor(unsigned id) {
    int ready = prev_check(id);
    if (ready) {
        RF_STAT(inq_diag.ready++);
        volatile uint16_t *d = map(0x1000) + 10 * p_lld_env[216];
        if (d[9]) {
            volatile uint16_t *buf = map(d[9]);
            RF_STAT(inq_diag.buffered++);
#if CONFIG_S3BT_DIAG
            if (inq_diag.samples < 4) {
                uint16_t *o = inq_diag.sample[inq_diag.samples++];
                for (unsigned j = 0; j < 9; ++j)
                    o[j] = d[j];
                o[9] = buf[0];
            }
#endif
            const bool plain = buf[0] == (uint16_t)(peer_code >> 48);
            if (plain) {
                RF_STAT(inq_diag.sync_hi += plain);
                unsigned j = 0;
                for (; j < 9; ++j) {
                    if (d[j] == (uint16_t)(peer_code >> 32))
                        break;
                }
                if (j < 9) {
                    RF_STAT(inq_diag.sync_lo++);
                    inquiry_report_t report;
                    report.tag = inquiry_anchor;
                    unsigned len = (uint8_t)(peer_code >> 40);
                    report.len = (uint8_t)(len < sizeof report.data ? len : sizeof report.data);
                    for (unsigned k = 0; k < report.len; ++k)
                        report.data[k] = ((volatile uint8_t *)buf)[k];
                    if (xQueueSendFromISR(inquiry_rx, &report, NULL)) {
                        RF_STAT(inq_diag.queued++);
                    }
                }
            }
        }
    }
    return ready;
}

static void scan_results(void) {
    inquiry_report_t report;
    while (xQueueReceive(inquiry_rx, &report, 0)) {
        RF_STAT(inq_diag.reports++);
        br_radio_rx_ind_t ind = {.sync_matched = true,
                                 .rx_hdr = peer_code >> 32,
                                 .rx_len = peer_code >> 40,
                                 .raw_len = report.len,
                                 .raw_payload = report.data};
        br_rx_decoded_t out;
        if (!br_air_extract_rx(peer_code, BR_DCI_UAP, br_whiten_seed_x(0), true, NULL, NULL, &ind, &out)) {
            RF_STAT(inq_diag.extract_fail++);
            continue;
        }
        if (!out.crc_ok) {
            RF_STAT(inq_diag.crc_fail++);
            continue;
        }
        if (out.hdr.type != BR_PKT_FHS || out.body_len != 18) {
            RF_STAT(inq_diag.not_fhs++);
            continue;
        }
        br_fhs_t f;
        br_fhs_unpack(out.body, &f);
        s3bt_peer_t peer = {.address = {f.lap, f.lap >> 8, f.lap >> 16, f.uap, f.nap, f.nap >> 8},
                            .device_class = f.class_of_device};
        page_observe(page_hints, peer.address, f.sr, f.clk27_2, report.tag, esp_timer_get_time());
        RF_LOG("[inq] %u ms fhs %02x:%02x:%02x:%02x:%02x:%02x class %06lx%s\n",
               (unsigned)((esp_timer_get_time() - inquiry_started_us) / 1000), peer.address[5],
               peer.address[4], peer.address[3], peer.address[2], peer.address[1], peer.address[0],
               (unsigned long)(f.class_of_device & 0xffffff), f.eir ? " eir" : "");

        if (s3bt_devices_found(&peer))
            inquiry_new_audio = true;
    }
}
/* Paging: does a captured word hold the peer's ID (sample_buffers)? */
static S3BT_ISR_COLD void page_id_check(uint16_t a) {
    unsigned shift = response_shift(stage);
    unsigned mask = (1u << (16 - shift)) - 1;
    unsigned ch = page_ble_channel;
    unsigned whitening = ch ? masks[ch - 38][2] | masks[ch - 38][3] << 8 : 0;
    if (!((a ^ whitening ^ (peer_code >> (48 + shift))) & mask)) {
        headers++;
        RF_STAT(pg_diag.ids++);
    }
}
static S3BT_ISR_CODE void sample_buffers(void) {
    if (inquiry)
        return; /* The raw RX interrupt owns these descriptors. */
    volatile uint16_t *d = map(0x1000);
    for (int i = 0; i < 10; i++, d += 10) {
        const uint16_t at = d[9];
        if (!at)
            continue;
        volatile uint16_t *b = em_base ? (volatile uint16_t *)(em_base + at) : map(at);
        uint32_t word;
        if (!((uintptr_t)b & 3u)) {
            word = *(volatile uint32_t *)b;
        } else {
            word = b[0];
            word |= (uint32_t)b[1] << 16;
        }
        RF_STAT(buffers++);
        if (ptr[i] == at) {
            /* Most descriptors are unchanged. Compare both halfwords once and
             * leave the snapshot untouched on that path. */
            if (rx_prefix[i] == word)
                continue;
            const uint16_t a = (uint16_t)word;
            RF_STAT(changed++);
#if CONFIG_S3BT_DIAG
            const uint16_t c = (uint16_t)(word >> 16);
            pg_diag.changed++;
            if (pg_diag.samples < 6 && a != 0xdead) {
                RF_STAT(pg_diag.sample[pg_diag.samples][0] = a);
                RF_STAT(pg_diag.sample[pg_diag.samples++][1] = c);
            }
#endif
            if (last_poll)
                PROG_PART(4, decode_poll(b));
            else if (stage >= 5)
                page_id_check(a);
            if (stage >= 5) {
                /* Only clear a consumed payload word, never a descriptor. */
                b[0] = 0xdead;
                word = (word & 0xffff0000u) | 0xdeadu;
            }
        } else {
            ptr[i] = at;
        }
        rx_prefix[i] = word;
    }
}
static unsigned ix;
static unsigned inquiry_hop, mute_channel;
static bool inquiry_quiet;
static uint32_t page_start;
static volatile unsigned page_half; /* (page_backoff.h: the half of the hops this page train starts with) */
static unsigned subtrain_last = 4, next_frequency;
extern void r_lld_adv_frm_cbk(uint32_t, unsigned, unsigned), r_lld_scan_frm_cbk(uint32_t, unsigned, unsigned);
extern uint16_t r_ble_util_buf_adv_tx_alloc(unsigned);
extern void r_ble_util_buf_adv_tx_free(uint16_t);
/* A paging ID carries the preamble byte and the eight-byte sync word. */
static struct {
    uint32_t access_addr, crc_preset;
    uint8_t tx_hdr, tx_payload[9];
} id;
static S3BT_BSS_LINK br_radio_tx_req_t reply;
static uint16_t extra_buf, previous_buf;
static volatile uint16_t *reply_desc;
static uint32_t previous_clk;

static bool last_fhs;

static S3BT_ISR_COLD bool prepare_fhs(uint32_t clk, unsigned xp, unsigned elapsed, unsigned *tx_hop,
                                      unsigned *rx_hop) {
    if (reuse_after_us) {
        if (esp_timer_get_time() < reuse_after_us)
            return false;
        reuse_after_us = 0;
    }
    uint8_t x;
    uint32_t u = peer_ulap;
    *tx_hop = br_hop_master_page_rsp_tx(u, xp, elapsed, &x);
    *rx_hop = br_hop_master_page_rsp_rx(u, xp, elapsed);
    br_fhs_t f = {.parity34 = local_sync & 0x3ffffffffULL,
                  .lap = LOCAL_LAP,
                  .sr = 1,
                  .sp = 2,
                  .uap = LOCAL_UAP,
                  .nap = local_key_addr[4] | local_key_addr[5] << 8,
                  .class_of_device = 0x2c041c,
                  .lt_addr = 1,
                  .clk27_2 = (clk >> 2) & 0x03ffffff};
    uint8_t body[18];
    br_fhs_pack(&f, body);
    br_pkt_hdr_t h = {.type = BR_PKT_FHS, .flow = 1};
    return br_air_build_packet_tx(peer_code, peer_address[3], br_whiten_seed_x(x), &h, body, sizeof(body),
                                  NULL, NULL, *tx_hop, 0, BR_TX_MODE_IN_PAYLOAD, &reply) &&
           reply.tx_len > 6 && reply.tx_len <= 96;
}
static uint32_t presets[2];
static const uint8_t air_headers[] = {0x42, 0x55};
static unsigned format;

/* r_lld_core_init sets ADVTIM to 0xffff02d9. Its normal interval covers
 * a 45-byte Classic DH3 payload inside our 1-Mbit/s carrier. Each extra
 * octet takes another eight microseconds. The upper fields time AUX pointers. */
static volatile uint32_t *const adv_timing = (volatile uint32_t *)0x60031120;
static uint32_t previous_adv_timing;
static void allow_long_transmit(unsigned bytes) {
    if (bytes <= 45)
        return;
    unsigned minimum = 729u + 8u * (bytes - 45u);
    uint32_t previous = *adv_timing;
    if ((previous & 0x3fffu) < minimum) {
        previous_adv_timing = previous;
        *adv_timing = (previous & ~0x3fffu) | minimum;
    }
}

#if CONFIG_S3BT_LEAN_PROG_PUSH || CONFIG_S3BT_LEAN_FRAME_CBK
/* Handle common events directly and delegate other cases to the ROM. */
extern uintptr_t *r_modules_funcs_p;
#define IP_FN(off) ((void *)r_ip_funcs_p[(off) / 4])
/* The linker places libbtdm's variables. Use the exported names and
 * accessors. The private scan_skip_count address comes from the first
 * l32r in r_lld_scan_frm_eof_isr_eco and must be inside libbtdm's BSS. */
extern void ble_evt_kick_delay_update(uint8_t);
extern uint8_t adv_adv_data_need_to_set[], adv_scan_rsp_data_need_to_set[];
extern void r_lld_scan_frm_eof_isr_eco(void);
extern uint8_t _bt_controller_bss_start[], _bt_controller_bss_end[];
static volatile uint8_t *scan_skip_count;
static uint32_t code_word(uintptr_t a) {
    return *(volatile uint32_t *)(a & ~3u);
}
static uint8_t code_byte(uintptr_t a) {
    return (uint8_t)(code_word(a) >> (8 * (a & 3u)));
}
static void find_scan_skip_count(void) {
    const uintptr_t pc = (uintptr_t)r_lld_scan_frm_eof_isr_eco + 3; /* after "entry a1, 32" */
    scan_skip_count = NULL;
    if (code_byte(pc - 3) != 0x36 || (code_byte(pc) & 0x0f) != 1)
        return; /* entry; l32r */
    const int32_t imm = (int32_t)(0xffff0000u | code_byte(pc + 1) | (uint32_t)code_byte(pc + 2) << 8);
    const uintptr_t literal = ((pc + 3) & ~(uintptr_t)3) + (uintptr_t)(imm * 4);
    const uintptr_t v = code_word(literal);
    if (v >= (uintptr_t)_bt_controller_bss_start && v + 2 <= (uintptr_t)_bt_controller_bss_end)
        scan_skip_count = (volatile uint8_t *)v;
}
#endif

#if CONFIG_S3BT_LEAN_PROG_PUSH
/* r_sch_prog_push + r_sch_prog_ble_push_hack without the assertions and
 * without the 8-9 calls to r_emi_get_mem_addr_by_offset: the same stores in
 * the same order. sch_prog_env (0x3fcefa8c): 16 slots {clock, cb, arg, busy},
 * +0x100 rd, +0x101 wr, +0x102 count. Exchange table: 16 entries of 16
 * bytes at EM offset 0, written field by field, control word last, then the
 * kick (0x60031100) unless the start is under ~175 us away (status 6 and
 * kick_delay, matching the controller timing). */
static unsigned lean_push_used, lean_push_rom;
static S3BT_ISR_CODE void lean_prog_push(uint32_t *p) {
    const uint8_t *b = (const uint8_t *)p;
    volatile uint8_t *env = (volatile uint8_t *)0x3fcefa8c;
    const unsigned wr = env[0x101], rd = env[0x100];
    volatile uint16_t *et = (volatile uint16_t *)(em_low + 16u * wr);
    const unsigned status = em_low ? (et[0] >> 3) & 7u : 0;
    /* Anything unusual (a busy entry, an out-of-range field, a non-LE
     * record) takes the ROM path with its checks. */
    if (!em_low || b[25] || status == 1 || status == 2 || p[2] > 624 || b[23] >= 32 ||
        (b[28] && b[29] >= 4) || b[26] > 1 || b[27] > 1 || b[28] > 1 || b[30] > 1) {
        RF_STAT(lean_push_rom++);
        r_sch_prog_push(p);
        return;
    }
    RF_STAT(lean_push_used++);
    const bool nearly_full = ((wr - rd) & 15u) > 13u;
    volatile uint32_t *slot = (volatile uint32_t *)(env + 16u * wr);
    slot[0] = p[1];
    slot[1] = p[0];
    slot[2] = p[4];
    env[16u * wr + 12] = 1;
    et[1] = (uint16_t)p[1];
    et[2] = (p[1] >> 16) & 0xfffu;
    et[3] = (uint16_t)(624u - p[2]);
    et[5] = p[3] <= 0x7fffu ? (uint16_t)((p[3] + 1u) >> 1) : (uint16_t)(((p[3] + 625u) / 625u) | 0x8000u);
    et[6] = (b[21] < 31 ? b[21] : 31) | (b[22] < 31 ? b[22] : 31) << 8;
    et[7] = (uint16_t)(b[23] << 8 | (b[28] ? b[29] : 0));
    et[4] = (uint16_t)(0x200u + 45u * b[24]);
    et[0] = (uint16_t)((b[20] < 31 ? b[20] : 31) << 11 | nearly_full << 10 | b[26] << 8 |
                       (b[28] ? (b[30] << 9 | b[27] << 7 | 0x42) : 2));
    uint64_t now = ((uint64_t(*)(void))r_modules_funcs_p[0x2c4 / 4])();
    uint32_t hs = (uint32_t)now, limit = (uint32_t)(now >> 32) + 350u;
    while (limit > 624) {
        hs = (hs + 1) & 0x0fffffffu;
        limit -= 625;
    }
    if (((p[1] - hs) & 0x0fffffffu) > 0x7fffffeu || (p[1] == hs && p[2] < limit)) {
        ble_evt_kick_delay_update(1);
        et[0] = (et[0] & ~0x38u) | 0x30u;
    } else {
        ble_evt_kick_delay_update(0);
        *(volatile uint32_t *)0x60031100 = 0x80000000u | wr;
    }
    env[0x101] = (wr + 1) & 15u;
    env[0x102] = env[0x102] + 1;
    ((void (*)(uint32_t))r_modules_funcs_p[0x2b4 / 4])(0x200);
}
#endif

#if CONFIG_S3BT_LEAN_FRAME_CBK
/* The end of a Classic TX ("advertising") event without the LE-only work
 * of r_lld_adv_frm_isr_eco / r_lld_adv_frm_isr: no QA statistics, data or
 * DID updates, aux channel, random advDelay (arb() sets the next time
 * anyway). Kept: unlinking from the arbiter, the event count, the RX
 * descriptor parse (r_lld_adv_pkt_rx), the priority and the re-insertion
 * through the arbiter hook. lld_adv_env (0x3fcefcb0) fields as the ROM uses
 * them. Returns false when the ROM must handle it. */
static unsigned lean_adv_ends, lean_scan_ends;
static S3BT_ISR_CODE bool lean_adv_end(uint32_t t, unsigned id, unsigned kind) {
    if (kind > 1 || id >= 2)
        return false;
    uint8_t *e = ((uint8_t **)0x3fcefcb0)[id];
    if (!e)
        return false;
    const uint16_t h116 = *(uint16_t *)(e + 116);
    if (e[137] == 2 || e[149] || (h116 & 8) || *(uint16_t *)(e + 120) || *(uint16_t *)(e + 36) ||
        *(uint16_t *)(e + 38) || (!(h116 & 19) && e[148]) || *(int32_t *)(e + 88) != -1 ||
        adv_adv_data_need_to_set[id] || adv_scan_rsp_data_need_to_set[id])
        return false;
    ((int (*)(void *, int))IP_FN(0x6b8))(e, 1); /* r_sch_arb_remove */
    e[134]++;
    if (((int (*)(unsigned))IP_FN(0x1c4))(e[135])) { /* r_lld_adv_pkt_rx: a connect ends it */
        ((void (*)(unsigned, unsigned, unsigned))IP_FN(0x1a0))(id, 0, 0);
        return true;
    }
    const uint8_t *priority = (const uint8_t *)0x3ff1eea8; /* rwip_priority */
    const uint32_t interval = *(uint32_t *)(e + 100);
    if (!kind)
        e[22] = priority[12];
    else if (((t - *(uint32_t *)(e + 92)) & 0x0fffffffu) >= 2 * interval)
        e[22] += priority[13];
    *(uint32_t *)(e + 92) = t;
    *(uint16_t *)(e + 20) = (priority[13] & 15) | 0x6000;
    *(uint32_t *)(e + 4) = (t + 2 * interval) & 0x0fffffffu;
    if (((int (*)(void *))IP_FN(0x6b0))(e) == 0) {
        e[137] = 0;
        RF_STAT(lean_adv_ends++);
        return true;
    }
    /* A refused booking: the ROM's own path (it retries, then asserts as before). */
    return false;
}

/* The end of a Classic RX ("scan") window without r_lld_scan_frm_eof_isr_eco's
 * coexistence PTI reset and without building LE advertising reports: the
 * window's RX descriptors are checked and freed (the stopping path's
 * loop), then r_lld_scan_sched books the next window as before. lld_scan_env
 * (0x3fceff88) fields as the ROM uses them. */
#if CONFIG_S3BT_DIAG
static uint32_t lean_scan_parts[5]; /* cycles: arb remove, descriptor release, scan sched; releases; calls */
#endif
static S3BT_ISR_CODE bool lean_scan_end(uint32_t t, unsigned id, unsigned kind) {
    if (kind > 1 || id >= 2 || !em_cs || !scan_skip_count)
        return false;
    uint8_t **base = *(uint8_t ***)0x3fceff88;
    uint8_t *s = base ? base[id] : NULL;
    if (!s || s[60] == 2 || s[61] || s[62])
        return false;
    const unsigned cs = s[56];
    if (cs >= 16)
        return false;
    volatile uint16_t *w = (volatile uint16_t *)(em_cs + 0x400 + 90 * cs + 24);
    if (*w & 0x400)
        return false;
    scan_skip_count[id] = 0;
    s[60] = 0;
#if CONFIG_S3BT_DIAG
    uint32_t q0 = (uint32_t)esp_cpu_get_cycle_count();
#endif
    ((int (*)(void *, int))IP_FN(0x6b8))(s, 1); /* r_sch_arb_remove */
#if CONFIG_S3BT_DIAG
    uint32_t q1 = (uint32_t)esp_cpu_get_cycle_count();
    lean_scan_parts[0] += q1 - q0;
#endif
    while (((int (*)(unsigned))IP_FN(0x2a4))(cs)) {
        ((void (*)(void))IP_FN(0x2a8))();
#if CONFIG_S3BT_DIAG
        lean_scan_parts[3]++;
#endif
    }
#if CONFIG_S3BT_DIAG
    uint32_t q2 = (uint32_t)esp_cpu_get_cycle_count();
    lean_scan_parts[1] += q2 - q1;
#endif
    ((void (*)(unsigned, uint32_t, unsigned))IP_FN(0x430))(id, t, kind); /* r_lld_scan_sched */
#if CONFIG_S3BT_DIAG
    lean_scan_parts[2] += (uint32_t)esp_cpu_get_cycle_count() - q2;
    lean_scan_parts[4]++;
#endif
    RF_STAT(lean_scan_ends++);
    return true;
}
#endif
/* rx_end during inquiry: true when the raw RX interrupt's descriptors were
 * taken here and the ROM's frame callback must not run. */
static S3BT_ISR_COLD bool inquiry_rx_end(unsigned id, unsigned kind) {
    if (inquiry)
        RF_STAT(inq_diag.rx_end[kind & 3]++);
    if (inquiry_cs) {
        if (kind == 2) {
            void (*release)(void) = (void *)r_ip_funcs_p[0x2a8 / 4];
            while (inquiry_descriptor(id))
                release();
            return true;
        }
        end_inquiry_window();
    }
    return false;
}
/* Only the final event in a pair completes the ROM advertising activity.
 * The first callback swaps its ID image for the FHS prepared by prog().
 * Both use the same controller descriptor. tx_end restores its buffer. */
static volatile uint16_t *first_cs;
static unsigned first_tx_hop, first_rx_hop;
static void IRAM_ATTR first_id_end(uint32_t t, unsigned arg, unsigned kind) {
    (void)t;
    (void)arg;
    if (kind > 1)
        return;
    if (kind)
        RF_STAT(++first_missed);
    volatile uint16_t *cs = first_cs;
    volatile uint8_t *freq = (void *)map(0x100);
    volatile uint16_t *tx = map(cs[14]);
    volatile uint8_t *payload = (void *)map(extra_buf);
    freq[0] = first_tx_hop;
    freq[rx_ble_channel() == 39 ? 39 : 12] = first_rx_hop;
    for (unsigned j = 0; j < 3; j++)
        cs[3 + j] = reply.tx_payload[2 * j] | (reply.tx_payload[2 * j + 1] << 8);
    for (unsigned j = 6; j < reply.tx_len; j++)
        payload[j - 6] = reply.tx_payload[j];
    previous_buf = tx[2];
    reply_desc = tx;
    tx[2] = extra_buf;
    tx[1] = (reply.tx_len << 8) | air_headers[format & 1];
}
static void IRAM_ATTR tx_end(uint32_t t, unsigned id, unsigned kind) {
    if (first_pair && kind == 1)
        RF_STAT(++first_missed);
    S3BT_DIAG_START(d0);
    S3BT_ISR_START(c0);
    if (previous_adv_timing) {
        *adv_timing = previous_adv_timing;
        previous_adv_timing = 0;
    }
    if (engine_cs) {
        engine_cs[0] = cs_saved[0];
        engine_cs[1] = cs_saved[1];
        engine_cs[2] = cs_saved[2];
        engine_cs[11] = cs_saved[3];
        reply_desc[0] = desc_saved[0];
        reply_desc[1] = desc_saved[1];
        reply_desc[3] = desc_saved[2];
        engine_cs = NULL;
    }
    if (reply_desc) {
        reply_desc[2] = previous_buf;
        reply_desc = NULL;
    }
    if (stage < 5 || rx_ble_channel())
        *(volatile uint32_t *)0x60031000 &= ~(1u << 14);
#if CONFIG_S3BT_LEAN_FRAME_CBK
    if (!lean_adv_end(t, id, kind))
#endif
        r_lld_adv_frm_cbk(t, id, kind);
    S3BT_ISR_STOP(c0);
    S3BT_DIAG_STOP(S3BT_T_TX_END, d0);
}
static void IRAM_ATTR rx_end(uint32_t t, unsigned id, unsigned kind) {
    S3BT_DIAG_START(d0);
    S3BT_ISR_START(c0);
    if ((inquiry || inquiry_cs) && inquiry_rx_end(id, kind)) {
        S3BT_ISR_STOP(c0);
        return;
    }
    if (stage >= 5)
        *(volatile uint32_t *)0x60031000 |= 1u << 14;
    /* The ROM and the fast path both schedule the next scan. Run exactly one. */
    bool ended = false;
#if CONFIG_S3BT_LEAN_FRAME_CBK
    /* Only on a live link outside inquiry: page and inquiry scans keep the ROM. */
    ended = live && !inquiry && lean_scan_end(t, id, kind);
#endif
    if (!ended)
        r_lld_scan_frm_cbk(t, id, kind);
    S3BT_ISR_STOP(c0);
    S3BT_DIAG_STOP(S3BT_T_RX_END, d0);
}
/* The ROM allocator returns controller exchange RAM. Issue whole-word
 * stores when both pointers permit them, then finish the exact byte count. */
static void write_radio_payload(volatile uint8_t *dst, const uint8_t *src, unsigned len) {
    if (!(((uintptr_t)dst | (uintptr_t)src) & 3u)) {
        while (len >= 4) {
            uint32_t word;
            __builtin_memcpy(&word, __builtin_assume_aligned(src, 4), 4);
            *(volatile uint32_t *)dst = word;
            dst += 4;
            src += 4;
            len -= 4;
        }
    }
    while (len--)
        *dst++ = *src++;
}

/* The first POLL after a page uses basic hopping, including a different
 * channel for the reply. Clear the previous ACL's map and retry state
 * before paging, while no descriptor can consume its media fragment. */
static S3BT_ISR_COLD void end_acl(void) {
    live = false;
    sniff_on = false;
    sniff_staged_ok = false;
    slow_polling = false;
    afh_scheduled = afh_enabled = afh_pending = observed_media = false;
    encrypted_tx = encrypted_rx = false;
    pending_data.n = 0;
    media_awaiting_ack = false;
    media_active = false;
    outgoing_media->n = 0;
    media_offset = 0;
    need_payload_retry = false;
    control_sdu_open = false;
}

/* An LMP_set_AFH about to go out: its instant and the map it brings. */
static S3BT_ISR_COLD void afh_schedule(uint32_t brclk) {
    /* In sniff the instant lies at least six intervals ahead. */
    unsigned lead = sniff_on && 12u * sniff_cfg.t > 960u ? 12u * sniff_cfg.t : 960u;
    afh_instant = (brclk + lead) & 0xffffffcu;
    uint32_t instant = afh_instant >> 1;
    for (unsigned i = 0; i < 4; i++)
        pending_data.d[1 + i] = instant >> (8 * i);
    afh_pending = br_afh_init(&afh_next, pending_data.d + 6);
    afh_scheduled |= afh_pending;
    afh_acknowledged = false;
    afh_update = afh_enabled;
    portENTER_CRITICAL_ISR(&map_lock);
    auto_afh = !map_override;
    portEXIT_CRITICAL_ISR(&map_lock);
    observed_attempts = 0;
    memset(&observations, 0, sizeof(observations));
}
/* Inquiry: the next ID's hop in the train (prog). */
static S3BT_ISR_COLD unsigned inquiry_index(uint32_t clk) {
    /* Only an ID with a reply window booked right after it (2 half-slots on) counts. Each steps to the next
     * of the 16 hops of the train (X = CLK16-12 + k_offset + n), the train changing every 2.56 s. A scanner
     * listens about 11.25 ms on one hop every 1.28 s, seeing two or three of these IDs. When 1.28 s holds a
     * whole number of 16-hop cycles (it did at the old cadence) its window meets the same hops all scan
     * long; the skew of 3 hops per 1.28 s moves it on. */
    inquiry_quiet = !rx_booked || ((clk + one_slot - booked_rx_slot) & 0x0fffffffu) != 0;
    if (!inquiry_quiet)
        inquiry_hop++;
    return (16 * ((clk >> 13) & 1u) + ((inquiry_hop + 3 * (clk >> 12)) & 15u) + (clk >> 12)) & 31u;
}
/* Inquiry with the GIAC carrier: the raw ID's descriptor (prog). */
static S3BT_ISR_COLD void inquiry_tx_program(volatile uint16_t *cs, volatile uint8_t *freq) {
    for (unsigned j = 1; j < 40; ++j)
        freq[j] = response_hops[ix];
    /* A raw (unwhitened) PDU ends in GIAC including all 24 native CRC bits. */
    cs[6] = 0xbed6;
    cs[7] = 0x8e89;
    cs[8] = 0x5555;
    cs[9] = (cs[9] & 0xff00) | 0x55;
    *(volatile uint32_t *)0x60031000 |= 1u << 14;
}
/* Paging and inquiry (prog): the next ID's hop in the train, and an FHS
 * when the peer answered the previous ID. */
static S3BT_ISR_COLD bool page_hops(uint32_t clk, bool got_id, unsigned *ft, unsigned *fr) {
    unsigned xp = (ix + 24) & 31;
    /* A previous detach can inhibit LT_ADDR reuse for 20 s. Start the
     * focused page budget only once the FHS can actually be transmitted.
     * Keep the normal sweep running while the inhibit is in effect. */
    static bool waiting;
    if (!pairs || waiting) {
        waiting = !inquiry && reuse_after_us && esp_timer_get_time() < reuse_after_us;
        if (!pairs || !waiting)
            page_start = clk;
        if (!waiting && !inquiry && focus_duration && first_enabled())
            first_plan = (page_first_t){.active = true, .anchor = clk, .phase = focus_offset};
    }
    unsigned age = (clk - page_start) & clock_mask;
    /* Start with the clock estimate and keep blind coverage on expiry. */
    focused_page = !inquiry && !waiting && age < focus_duration;
    unsigned subtrain = s3bt_page_subtrain(age < focus_duration ? 0u : age - focus_duration, page_half);
    if (subtrain != subtrain_last) {
        next_frequency = 0;
        subtrain_last = subtrain;
    }
    unsigned step = next_frequency++ & 7u;
    unsigned index = (subtrain & 1u) ? (step < 4 ? step : step + 8) : step + 4;
    /* Table entry i corresponds to hop-kernel X=(i+24) modulo 32 at clock zero.
     */
    ix = (((subtrain >> 1) * 16) + index + (clk >> 12)) & 31u;
    if (inquiry)
        ix = inquiry_index(clk);
    else if (focused_page)
        ix = page_focus_index(clk, focus_offset, step);
    pairs++;
    /* Freeze X at the ID, update both the response frequency and FHS
     * clock on each retransmission. An ACK ends the sequence immediately.
     * Keep the speculative POLL path for an ACK the LE receiver missed. */
    static unsigned response_x, response_anchor;
    if (waiting || inquiry || stage < 5 || first_pair)
        return false;
    if (!last_fhs) {
        if (!got_id || last_poll)
            return false;
#if CONFIG_S3BT_DIAG
        if (focused_page)
            ++hinted_ids;
        else
            ++blind_ids;
        if (focus_duration) {
            unsigned delta = (xp - ((previous_clk + focus_offset) >> 12)) & 31u;
            observed_phases |= 1u << delta;
            if (!(delta & 15u))
                ++predicted_ids;
        }
#endif
        /* The ordinary FHS and its POLLs still get the first chance.
         * If they fail, this reply narrows the next train to two phases. */
        if (first_enabled())
            first_plan = (page_first_t){.active = true, .from_id = true, .anchor = previous_clk, .phase = xp};
        response_x = xp;
        response_anchor = previous_clk;
    } else if (got_id)
        return false;
    unsigned elapsed = page_response_step(response_anchor, clk);
    if (!elapsed) {
        if (!last_fhs) {
            RF_STAT(++page_late);
            RF_STAT(last_late_hs = (clk - response_anchor) & clock_mask);
        }
        return false;
    }
    if (!prepare_fhs(clk, response_x, elapsed, ft, fr))
        return false;
    if (last_fhs)
        RF_STAT(++page_retries);
    else
        RF_STAT(++fhs_gaps[elapsed]);
    return true;
}
/* A detach, LMP PDU or L2CAP signalling packet to send next (prog). */
static S3BT_ISR_COLD void take_signalling(void) {
    if (detach_state == DETACH_REQUESTED && !media_awaiting_ack && !pending_data.n) {
        /* Finish an outstanding retransmission under its original SEQN. */
        pending_data = (lmp_msg_t){.generation = generation,
                                   .llid = 3,
                                   .n = 2,
                                   .d = {7u << 1, 0x13}}; /* central, remote user terminated */
        detach_state = DETACH_SENT;
    }
    if (live && !detach_state && !media_awaiting_ack && !pending_data.n &&
        uxQueueMessagesWaitingFromISR(lmp_tx) && /* a plain read: no lock when empty */
        xQueueReceiveFromISR(lmp_tx, &pending_data, NULL) == pdTRUE &&
        (pending_data.generation != generation ||
         (afh_pending && pending_data.n == 16 && pending_data.d[0] == (60u << 1))))
        pending_data.n = 0;
    if (live && !detach_state && !media_awaiting_ack && !media_offset && !pending_data.n &&
        uxQueueMessagesWaitingFromISR(upper_tx) &&
        xQueueReceiveFromISR(upper_tx, &pending_data, NULL) == pdTRUE &&
        pending_data.generation != generation)
        pending_data.n = 0;
}
/* The DM1 carrying pending_data (prog). */
static S3BT_ISR_COLD unsigned build_signalling(br_pkt_hdr_t *h, uint8_t *body, uint32_t brclk) {
    if (pending_data.llid == 3 && pending_data.n == 16 && pending_data.d[0] == (60u << 1) && !afh_pending)
        afh_schedule(brclk);
    h->type = BR_PKT_DM1;
    h->seqn = tx_seq;
    unsigned length = br_acl_hdr_pack(false, pending_data.llid, 1, pending_data.n, body);
    memcpy(body + length, pending_data.d, pending_data.n);
    length += pending_data.n;
    last_data = true;
    RF_STAT(sent_data++);
    return length;
}
/* Inquiry (prog): count the ID, and mute one that no reply window follows. */
static S3BT_ISR_COLD void inquiry_mute(volatile uint8_t *freq) {
    RF_STAT(inq_diag.prog_tx++);
    if (inquiry_quiet) {
        /* No reply window follows: a scanner that heard this ID would answer into nothing and then back off
         * for up to 1023 slots. Send it on a channel no inquiry hop uses. */
        freq[0] = mute_channel;
        RF_STAT(inq_diag.muted++);
    }
}
/* The access code a receive window listens for while paging or inquiring. */
static S3BT_ISR_COLD uint32_t setup_rx_code(void) {
    uint32_t code = stage == 3 ? 0xab938124 : stage >= 5 ? (uint32_t)(peer_code >> 2) : 0x8e89bed6;
    if (stage >= 5) {

        code = last_poll ? (late ? late->code : (uint32_t)local_sync)
                         : (uint32_t)(peer_code >> response_shift(stage));
    }
    if (inquiry)
        code = late ? late->code : (uint32_t)peer_code;
    return code;
}
static S3BT_ISR_CODE void prog(void *p) {
    unsigned n = ((uint8_t *)p)[24];
    volatile uint16_t *cs = map(0x400) + 45 * n;
    volatile uint8_t *freq = (void *)map(0x100);
    uint32_t *record = p;
#if CONFIG_S3BT_DIAG
    const uint32_t branch_t0 = (uint32_t)esp_cpu_get_cycle_count();
    const bool tx_branch = record[0] == (uintptr_t)r_lld_adv_frm_cbk;
#endif
    if (record[0] == (uintptr_t)r_lld_adv_frm_cbk) {
        uint8_t media_head[6];
        unsigned direct_len = 0;
        unsigned previous_headers = headers;
#if CONFIG_S3BT_DIAG
        if (live && !reply_decoded) {
            decode_tally[0]++;
            sample_buffers();
            decode_tally[1] += reply_decoded;
        } else
#endif
            if (!live || !reply_decoded)
            PROG_PART(0, sample_buffers());
        reply_decoded = false;
        if (setup_sample_open)
            finish_setup_sample(); /* link setup only */
        bool got_id = headers != previous_headers;
        if (live && link_lost(((uint32_t *)p)[1], poll_left)) {
            const uint32_t at = ((uint32_t *)p)[1];
            given_up.quiet = (at - heard_clk) & clock_mask, given_up.up = (at - link_up_clk) & clock_mask;
            given_up.polls_left = (uint16_t)poll_left, given_up.slow = slow_polling, given_up.told = false;
            end_acl();
            wake_manager_from_isr();
        }
        native_tx = false;
        last_data = false;
        last_media = false;
        if (last_fhs) {
            if (got_id)
                RF_STAT(pg_diag.fhs_acked++);
            if (got_id)
                RF_STAT(ack_count++);
            else
                RF_STAT(unobserved_probes++);
            probing_without_id = !got_id;
            if (first_pair && got_id)
                RF_STAT(++first_acks);
            /* An unconfirmed pair gets one POLL before trying the other
             * candidate. A verified second ID gets the full POLL budget. */
            poll_left = got_id ? 24 : first_pair ? 1 : 12;
        }
        volatile uint16_t *tx = map(cs[14]);
        tx[1] &= ~0x20u;
        uint32_t clk = ((uint32_t *)p)[1];
#if CONFIG_S3BT_MEDIA_DH5
        unsigned grant_width = ms_grant_width(((uint32_t *)p)[3], true);
#else
        unsigned grant_width = ((uint32_t *)p)[3] > 3000 ? three_slots : one_slot;
#endif
        unsigned ft = 0, fr = 0;
        /* A live link polls every exchange (link_lost ends it otherwise), so it
         * needs no page train and never sends an FHS. */
        bool send_fhs = (!live || inquiry) && page_hops(clk, got_id, &ft, &fr);
        if (send_fhs)
            poll_left = 0;
        bool send_poll = poll_left > 0;
        if (send_poll) {
            /* Plain reads: no lock when both queues are empty. */
            if (detach_state == DETACH_REQUESTED ||
                (live && !detach_state && !media_awaiting_ack && !pending_data.n &&
                 (uxQueueMessagesWaitingFromISR(lmp_tx) || uxQueueMessagesWaitingFromISR(upper_tx))))
                take_signalling();
            bool can_send_media = live && media_active && (!detach_state || media_awaiting_ack) &&
                                  !pending_data.n && !control_sdu_open && (peer_flow || media_awaiting_ack);
            if (can_send_media && !outgoing_media->n && dequeue_media_from_isr()) {
                if (__atomic_load_n(&waiting_for_space, __ATOMIC_ACQUIRE))
                    wake_manager_from_isr();
            }
            bool has_media = can_send_media && outgoing_media->n;
            if (can_send_media && !has_media) {
                __atomic_store_n(&media_empty_total, media_empty_total + 1u,
                                 __ATOMIC_RELAXED); /* one writer */
                S3BT_DIAG_EVENT(S3BT_E_MEDIA_EMPTY);
            }
#if CONFIG_S3BT_MEDIA_DH5
            bool wide = has_media && grant_width >= three_slots && peer_wide;
            /* five: the grant was booked for a DH5 and the peer still allows 5 slots. */
            const bool five = wide && grant_width == five_slots && peer_five;
            /* The fragment's packet: a retry keeps its length, so one cut for a DH5 waits for a 5-slot grant.
             */
            const unsigned media_cap = five ? BR_RAW_DH5_BYTES : wide ? wide_media_payload : 27;
            unsigned shift = ms_short_shift(grant_width, wide);
#else
            bool wide = has_media && grant_width == three_slots && peer_wide;
            /* A short POLL or control packet ends the reserved exchange at the
             * same instant as a DH3 by starting in the final central slot. Derive
             * hopping and whitening from its actual start. */
            unsigned shift = grant_width == three_slots && !wide ? 4 : 0;
#endif
            if (shift) {
                ((uint32_t *)p)[1] = (clk + shift) & 0x0fffffffu;
                ((uint32_t *)p)[3] = 1000;
            }
            uint32_t brclk = clk & 0x0ffffffc;
            /* Empty polls and their NULL replies have no encrypted payload. If PCM
             * arrives after the idle reservation, cipher_frame still uses its exact clock. */
            if (live && encrypted_tx &&
                (!media_active || need_payload_retry || control_sdu_open || exchange_has_work())) {
                /* Either a retry or the next fragment can occupy the predicted slot.
                 * Cover queued media at full width. Signaling alone needs at most
                 * a DH1 payload with its header and CRC. A newly arrived SDU can
                 * still generate longer E0 on demand for the exact transmit clock. */
                unsigned bytes = outgoing_media->n - media_offset;
#if CONFIG_S3BT_MEDIA_DH5
                const unsigned next_cap = media_payload_cap();
                if (bytes > next_cap || (media_active && media_queued()))
                    bytes = next_cap;
#else
                if (bytes > wide_media_payload || (media_active && media_queued()))
                    bytes = wide_media_payload;
#endif
                if (bytes < 27)
                    bytes = 27;
                stream_request_t next = {.tx_bytes = bytes + 4,
                                         .clock = (brclk + central_interval(clk)) & 0x0fffffffu,
                                         .gap = exchange_width(),
                                         .step = media_active ? media_event_interval : 0,
                                         /* A NULL acknowledgement has no encrypted body. Prepare RX
                                          * during signaling or when the peer has payload to retry. An
                                          * unsolicited body is decrypted for its exact clock on demand. */
                                         .prepare_rx = !media_active || need_payload_retry ||
                                                       pending_data.n || control_sdu_open};
                memcpy(next.key, session_key, 16);
                /* A TX stream the batch already holds needs no request: no queue
                 * operation here and no wake-up of the E0 task. */
                bool held = false;
                if (!next.prepare_rx) {
                    portENTER_CRITICAL_ISR(&stream_lock);
                    held = batch_stream(next.clock, next.tx_bytes, next.key) != NULL;
                    portEXIT_CRITICAL_ISR(&stream_lock);
                }
                RF_STAT(requests_skipped += held);
                if (!held) {
                    xQueueOverwriteFromISR(stream_work, &next, NULL);
                }
            }
            poll_rx_clk = (brclk + grant_width) & 0x0fffffffu;
            brclk = (brclk + shift) & 0x0fffffffu;
            late = NULL;
            /* A periodic poll-count gate aliases with the eight whitening seeds
             * visited at the 5 ms media cadence. Use the actual seed whenever
             * the last peer data packet needs a longer capture for its CRC. */
            if (live && need_payload_retry && (media_active || poll_count % 5 != 0)) {
                unsigned seed = (poll_rx_clk >> 1) & 63;
                const window_t *w = &late_windows[seed][peer_flags];
                if (w->shift) {
                    late = w;
                    RF_STAT(late_trials++);
                }
            }
            ft = br_hop_connection(br_ulap(LOCAL_LAP, LOCAL_UAP), brclk, active_afh_map(brclk));
            /* With AFH enabled the peripheral replies on the
             * central packet's channel even when that packet spans three slots. */
            fr = afh_enabled ? ft : br_hop_connection_79(br_ulap(LOCAL_LAP, LOCAL_UAP), poll_rx_clk);
            static uint8_t control_body[sizeof(pending_data.d) + 1];
            static uint8_t media_body[(longest_media_payload > 27 ? longest_media_payload : 27) + 2]
                __attribute__((aligned(4)));
            static uint8_t cached_wide = 2; /* 2: media_body holds no fragment */
            static uint16_t media_crc;
            uint8_t *body = control_body;
            const uint16_t *prepared_crc = NULL;
            unsigned length = 0;
            br_pkt_hdr_t h = {
                .lt_addr = 1, .type = BR_PKT_POLL, .flow = 1, .seqn = live ? !tx_seq : 1, .arqn = rx_ack};
            if (live && pending_data.n) {
                length = build_signalling(&h, body, brclk);
#if CONFIG_S3BT_MEDIA_DH5
            } else if (has_media && (!media_awaiting_ack || media_fragment <= media_cap)) {
                h.type = five ? BR_PKT_DH5 : wide ? BR_PKT_DH3 : BR_PKT_DH1;
                h.seqn = tx_seq;
                /* Keep the same payload and SEQN until the peer acknowledges it. */
                if (!media_awaiting_ack)
                    media_fragment = br_media_fragment_bytes(outgoing_media->n - media_offset, media_cap);
#else
            } else if (has_media && (wide || !media_awaiting_ack || media_fragment <= 27)) {
                h.type = wide ? BR_PKT_DH3 : BR_PKT_DH1;
                h.seqn = tx_seq;
                /* Keep the same payload and SEQN until the peer acknowledges it. */
                if (!media_awaiting_ack) {
                    unsigned cap = wide ? wide_media_payload : 27;
                    media_fragment = br_media_fragment_bytes(outgoing_media->n - media_offset, cap);
                }
#endif
                body = media_body;
                length = media_fragment + (wide ? 2 : 1);
                if (!media_awaiting_ack || cached_wide != wide) {
                    unsigned header = br_acl_hdr_pack(wide, media_offset ? 1 : BR_LLID_L2CAP_START, 1,
                                                      media_fragment, body);
                    unsigned k = 0;
                    if (wide)
                        while (k < outgoing_media->crc_n && outgoing_media->crc_off[k] != media_offset)
                            k++;
                    const bool known =
                        wide && k < outgoing_media->crc_n &&
                        (k + 1u < outgoing_media->crc_n ? outgoing_media->crc_off[k + 1] - media_offset
                                                        : outgoing_media->n - media_offset) == media_fragment;
                    PROG_PART(1, memcpy(body + header, outgoing_media->data + media_offset, media_fragment);
                              media_crc =
                                  known ? outgoing_media->crc[k] : br_crc16_compute(body, length, LOCAL_UAP));
                    cached_wide = wide;
                }
                prepared_crc = &media_crc;
                last_media = true;
            }
            const bool encrypt = encrypted_tx && length &&
                                 !(last_data && pending_data.llid == 3 && (pending_data.d[0] >> 1) == 17);
            /* An uncoded payload at a batch clock: encryption, whitening and the
             * shift in one word-wide pass, the batch held meanwhile. */
            const uint8_t *keystream = NULL;
#if CONFIG_S3BT_MEDIA_DH5
            if (encrypt && (h.type == BR_PKT_DH3 || h.type == BR_PKT_DH1 || h.type == BR_PKT_DH5)) {
#else
            if (encrypt && (h.type == BR_PKT_DH3 || h.type == BR_PKT_DH1)) {
#endif
                portENTER_CRITICAL_ISR(&stream_lock);
                keystream = batch_stream(brclk, length + 2u, session_key);
                if (!keystream)
                    portEXIT_CRITICAL_ISR(&stream_lock);
            }
            if (keystream && last_media && wide && stage >= 5 && !inquiry) {
                PROG_PART(2, direct_len = br_air_write_media(local_sync, LOCAL_UAP, br_whiten_seed_clk(brclk),
                                                             &h, body, length, media_crc, keystream,
                                                             media_head, (volatile uint8_t *)map(extra_buf)));
                if (direct_len)
                    send_poll = true;
            }
            if (!direct_len)
                PROG_PART(2, send_poll =
                                 br_air_build_packet_tx_crc(local_sync, LOCAL_UAP, br_whiten_seed_clk(brclk),
                                                            &h, body, length, prepared_crc,
                                                            !encrypt    ? NULL
                                                            : keystream ? br_cipher_prewhitened
                                                                        : cipher_frame,
                                                            keystream ? (void *)keystream : (void *)&brclk,
                                                            ft, 0, BR_TX_MODE_IN_PAYLOAD, &reply));
            if (keystream) {
                portEXIT_CRITICAL_ISR(&stream_lock);
                RF_STAT(stream_hits++);
            }

            if (live && send_poll && !afh_scheduled) {
                setup_sample_open = true;
                setup_sample_heard = false;
                setup_tx = ft;
                setup_rx = fr;
            }
            if (last_media && send_poll) {
                observed_media = auto_afh && afh_enabled && !afh_pending;
                if (observed_media)
                    observe_media_attempt(ft);
                __atomic_fetch_add(&media_attempts, 1, __ATOMIC_RELAXED);
                if (media_awaiting_ack)
                    __atomic_store_n(&fragment_retries, fragment_retries + 1u, __ATOMIC_RELAXED);
                media_awaiting_ack = true;
            }
            if (!slow_polling || poll_left > 1)
                poll_left--;
            if (last_data)
                activity_clk = clk;
            poll_count += send_poll;
#if CONFIG_S3BT_DIAG
            RF_STAT(pg_diag.polls += send_poll);
            if (live && send_poll) {
                link_diag.polls[link_mode()]++;
                link_diag.last_late = late != NULL;
                link_diag.late_polls += link_diag.last_late;
            }
#endif
        }
        if (live)
            rx_ack = false; /* The next response sets the ACK for the following TX. */
        last_poll = send_poll;
        previous_clk = clk;
        last_fhs = send_fhs;
        RF_STAT(pg_diag.tx++);
        RF_STAT(pg_diag.fhs += send_fhs);
        if (stage >= 5) {
            freq[0] = (send_fhs || send_poll) ? ft : trains[ix];
            freq[rx_ble_channel() == 39 ? 39 : 12] = (send_fhs || send_poll) ? fr : response_hops[ix];
        }
        first_pair = false;
        unsigned first_x;
        if (!live && !inquiry && stage >= 5 && !changing_peer && !send_poll && !send_fhs &&
            page_first_next(&first_plan, clk, &first_x) &&
            prepare_fhs((clk + 4) & clock_mask, first_x, 1, &first_tx_hop, &first_rx_hop)) {
            ix = (first_x + 8) & 31;
            freq[0] = trains[ix];
            first_pair = last_fhs = true;
            first_cs = cs;
            RF_STAT(++first_sent);
            RF_STAT(++pg_diag.fhs);
        }
        if (inquiry)
            inquiry_mute(freq);
        if (inquiry) {
            inquiry_tx_program(cs, freq);
        } else

            if (stage >= 5) {
            unsigned v = format & 1;
            cs[6] = id.access_addr;
            cs[7] = id.access_addr >> 16;
            uint32_t preset = inquiry ? id.crc_preset : presets[v];
            cs[8] = preset;
            cs[9] = (cs[9] & 0xff00) | (preset >> 16);
            const bool replying = send_fhs || send_poll;
            const uint8_t *bytes = direct_len ? media_head : replying ? reply.tx_payload : id.tx_payload;
            unsigned len = direct_len ? direct_len : replying ? reply.tx_len : sizeof id.tx_payload;
            for (unsigned j = 0; j < 3; j++)
                cs[3 + j] = bytes[2 * j] | (bytes[2 * j + 1] << 8);
            if (send_fhs || send_poll) {
                volatile uint8_t *payload = (void *)map(extra_buf);
                if (!direct_len && len > 6)
                    PROG_PART(3, write_radio_payload(payload, bytes + 6, len - 6));
                previous_buf = tx[2];
                reply_desc = tx;
                tx[2] = extra_buf;
                RF_STAT(fhs_count += send_fhs);
            }
            tx[1] = ((unsigned)len << 8) | (inquiry ? id.tx_hdr : last_media ? 0x42 : air_headers[v]);
            if (last_media && send_poll) {
                allow_long_transmit(media_fragment);
                native_tx = false;
                RF_STAT(engine_tx[native_tx]++);
                engine_freq = ft;
                if (native_tx) {
                    engine_cs = cs;
                    cs_saved[0] = cs[0];
                    cs_saved[1] = cs[1];
                    cs_saved[2] = cs[2];
                    cs_saved[3] = cs[11];
                    desc_saved[0] = tx[0];
                    desc_saved[1] = tx[1];
                    desc_saved[2] = tx[3];
                    /* Extended PDU with an empty extended header on the advertising
                     * event. */
                    volatile uint8_t *d = (void *)map(extra_buf);
                    write_radio_payload(d, bytes, len);
                    tx[0] = 0;
                    tx[3] = 0;
                    tx[1] = ((len + 1u) << 8) | 7;
                }
            }
            *(volatile uint32_t *)0x60031000 |= 1u << 14;
        }
    }
    if (record[0] == (uintptr_t)r_lld_scan_frm_cbk) {
        /* A live link listens for the reply to its poll. */
        uint32_t code =
            live && !inquiry && last_poll ? (late ? late->code : (uint32_t)local_sync) : setup_rx_code();
        cs[6] = code;
        cs[7] = code >> 16;
        cs[8] = stage == 2 ? 0xdead : 0x5555;
        cs[9] = (cs[9] & 0xff00) | 0x55;
        if (stage >= 5) {
            cs[11] = (cs[11] & ~63u) | (rx_ble_channel() == 39 ? 38 : 37);
            /* RX whitening is restored by the TX completion callback. */
        }
        /* Listen for the FHS acknowledgement, 625 us after the FHS.
         * Keep an already later grant intact. The short window ends well
         * before the next 16-half-slot exchange. */
        if (first_pair && ((record[1] - previous_clk) & clock_mask) < 6)
            record[1] = (previous_clk + 6) & clock_mask;
        RF_STAT(pg_diag.rx++);
        /* Limit reply scans so late packets cannot overrun the next transmission.
         * Restore the ROM window for paging and inquiry after a disconnect. */
        static uint16_t rom_cs16;
        static bool rom_cs16_known;
        if (!rom_cs16_known && !live) {
            rom_cs16 = cs[16];
            rom_cs16_known = true;
        }
        if (live || first_pair || first_plan.active)
            cs[16] = 2;
        else if (rom_cs16_known)
            cs[16] = rom_cs16;
        if (inquiry) {
            RF_STAT(inq_diag.prog_rx++);
            program_inquiry_rx(cs, record[1]);
        }
        last_rx_t = ((uint32_t *)p)[1];
    }
#if CONFIG_S3BT_DIAG
    prog_part_cycles[tx_branch ? 9 : 10] += (uint32_t)esp_cpu_get_cycle_count() - branch_t0;
    prog_part_count[tx_branch ? 9 : 10]++;
#endif
    if (record[0] == (uintptr_t)r_lld_adv_frm_cbk)
        record[0] = (uintptr_t)tx_end;
    if (record[0] == (uintptr_t)r_lld_scan_frm_cbk)
        record[0] = (uintptr_t)rx_end;
    if (first_pair && record[0] == (uintptr_t)tx_end) {
        /* The scheduler normally queues a single event several slots in
         * advance. Queue both now. The second uses the original callback. */
        uint32_t first[8];
        memcpy(first, record, sizeof first);
        first[0] = (uintptr_t)first_id_end;
        r_sch_prog_push(first);
        record[1] = (previous_clk + 4) & clock_mask;
    }
    PROG_PART(7, log_evt(p, 0));
#if CONFIG_S3BT_LEAN_PROG_PUSH
    PROG_PART(8, lean_prog_push(p));
#else
    PROG_PART(8, r_sch_prog_push(p));
#endif
}
/* A native scan descriptor must accept the two bytes immediately after
 * its correlator. Select the earliest usable alignment of this peer's
 * access code, preserving as much of the ID tail as possible. */
static void select_page_filter(void) {
    page_shift = 6;
    page_ble_channel = 0;
    for (unsigned ci = 0; ci < 3; ++ci) {
        unsigned mask = ci ? masks[ci - 1][0] | masks[ci - 1][1] << 8 : 0;
        for (unsigned shift = 0; shift < 13; ++shift) {
            unsigned h = (uint16_t)(peer_code >> (32 + shift)) ^ mask;
            unsigned type = h & 15, bytes = h >> 8;
            /* These undirected advertising types have no target address. Reject a
             * candidate with RxAdd set before choosing its access-code alignment. */
            if (!(h & 0x80) && (type == 0 || type == 2 || type == 4 || type == 6) && bytes && bytes <= 37) {
                page_shift = shift;
                page_ble_channel = ci ? ci + 37 : 0;
                return;
            }
        }
    }
}

static void set_access_code(unsigned lap, unsigned uap) {
    peer_ulap = br_ulap(lap, uap);
    peer_code = br_syncword_from_lap(lap);
    for (unsigned i = 0; i < 32; ++i) {
        uint8_t x;
        trains[i] = br_hop_train_chan_tx(peer_ulap, 0, i / 16, i % 16, &x);
        response_hops[i] = br_hop_train_chan_rx(peer_ulap, x);
    }
    for (mute_channel = 0; mute_channel < 79; ++mute_channel) {
        unsigned i = 0;
        while (i < 32 && trains[i] != mute_channel && response_hops[i] != mute_channel)
            ++i;
        if (i == 32)
            break;
    }
    br_radio_tx_req_t packet;
    br_air_build_id_tx(peer_code, 0, 0, BR_TX_MODE_IN_PAYLOAD, false, &packet);
    configASSERT(packet.tx_len == sizeof id.tx_payload);
    id.access_addr = packet.access_addr;
    id.crc_preset = packet.crc_preset;
    id.tx_hdr = packet.tx_hdr;
    memcpy(id.tx_payload, packet.tx_payload, sizeof id.tx_payload);
}

static bool cleanup_pending; /* Our controller still needs disable or deinit. */
/* The device manager is blocked waiting for the next power-on. */
volatile bool s3bt_manager_parked;

/* Recreate the device manager on the selected controller core before power-on.
 * Resume at the same call site using static state. Keep the original core if
 * task allocation fails. Only the manager owns its task handle. */
#define DEVICES_RESUME ((uintptr_t)0x5e5u)
static int devices_site;
static TaskHandle_t devices_retired;
static void devices_follow(int site) {
    const int here = esp_cpu_get_core_id(), core = s3bt_controller_core_choose();
    if (core == here)
        return;
    const s3bt_place_t *at = s3bt_task_place(S3BT_TASK_DEVICES);
    devices_site = site;
    devices_retired = xTaskGetCurrentTaskHandle();
    if (xTaskCreatePinnedToCoreWithCaps(s3bt_device_manager, "br-devices", at->stack, (void *)DEVICES_RESUME,
                                        at->prio, NULL, core, S3BT_CAPS_STACK) != pdPASS) {
        devices_retired = NULL;
        RF_LOG("[s3bt] br-devices: no memory to make it on core %d: the controller stays on %d\n", core,
               here);
        s3bt_controller_core_set(here);
        return;
    }
    for (;;)
        vTaskSuspend(NULL);
}

void s3bt_device_manager(void *arg) {
    /* Static: a radio on on another core goes on in a new task (devices_follow). The larger ones in the link
     * class (PSRAM with S3BT_MEM_LINK_PSRAM, as this task's stack was), each set before use. */
    static S3BT_BSS_LINK uint8_t params[15], sc[7], scan[2];
    static uint8_t en;
    static S3BT_BSS_LINK s3bt_peer_t target, probe;
    static bool paging, advertising, receiving, probing, skip_done, probe_link, fsm_restarted;
    static unsigned probe_cursor;
    static int64_t probe_end, scan_end;
    static S3BT_BSS_LINK s3bt_action_t request;
    static int err;
    static bool scan_ended, probe_ended;
#if CONFIG_S3BT_PAGE_BACKOFF
    static S3BT_BSS_LINK s3bt_page_backoff_t trains;
#endif
    if ((uintptr_t)arg == DEVICES_RESUME) {
        vTaskDeleteWithCaps(devices_retired); /* suspended in devices_follow */
        devices_retired = NULL;
        if (devices_site == 1)
            goto radio_on_1;
        goto radio_on_2;
    }
    s3bt_devices_init(arg != NULL);
    if (arg)
        goto start;
parked:
    do {
        s3bt_manager_parked = true;
        s3bt_devices_take(&request, UINT32_MAX);
        s3bt_manager_parked = false;
    } while (request.op != '+');
start:
    devices_follow(1);
radio_on_1:
    if (!s3bt_player_start_radio()) {
        if (cleanup_pending)
            goto stop_failed;
        err = ESP_FAIL;
        goto stopped;
    }
    s3bt_devices_power(true);
    static const uint8_t params0[15] = {0x30, 0, 0x30, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0};
    static const uint8_t sc0[7] = {0, 0x30, 0, 4, 0, 0, 0}, scan0[2] = {1, 0};
    memcpy(params, params0, sizeof params);
    memcpy(sc, sc0, sizeof sc);
    memcpy(scan, scan0, sizeof scan);
    en = 1;
    params[5] = 1; /* own address type: random */
    inquiry_rx = xQueueCreateStatic(8, sizeof(inquiry_report_t), (uint8_t *)scan_storage, &inquiry_queue);
    configASSERT(inquiry_rx);
    target = (s3bt_peer_t){0};
    inquiry = false;
    paging = s3bt_devices_first(&target);
    advertising = false, receiving = false;
    /* probing: a remote name request (name_probe) is paging probe; probe_cursor walks the found list. */
    probing = false, skip_done = false;
    probe = (s3bt_peer_t){0};
    probe_cursor = 0;
    probe_end = 0;
    probe_link = false; /* the remote name request's link came up: probe_end is the exchange's */
    scan_end = 0;
    request = (s3bt_action_t){0};
    err = 0;
    fsm_restarted = false; /* (one controller restart a start) */
#if CONFIG_S3BT_PAGE_BACKOFF
    /* Page trains (S3BT_PAGE_BACKOFF): paging an absent peer stops for growing gaps between trains. */
    trains = (s3bt_page_backoff_t){0};
#endif
    for (;;) {
        if (paging || inquiry || probing) {
            if (paging || probing) {
                const s3bt_peer_t *dest = probing ? &probe : &target;
                memcpy(peer_address, dest->address, 6);
                memcpy(stored_key, dest->key, 16);
                has_stored_key = !probing && request.op != 'C' && s3bt_devices_has_key(&target);
                unsigned lap = dest->address[0] | dest->address[1] << 8 | dest->address[2] << 16;
                set_access_code(lap, dest->address[3]);
                select_page_filter();
                page_hint_t hint = page_lookup(page_hints, dest->address, esp_timer_get_time());
                focus_offset = hint.offset;
                focus_duration = page_focus_hs(hint);
                RF_LOG("[page] %s clock %s sr %u focus %u ms\n", probing ? "name" : "connect",
                       hint.valid ? "fresh" : "unknown", hint.sr, (unsigned)focus_duration * 5 / 16);
                name_probe = probing;
                name_probe_done = false;
                if (probing) {
                    int64_t now = esp_timer_get_time();
                    /* An unacknowledged detach prevents LT_ADDR reuse. Do not spend
                     * the name request's budget while the transmitter is inhibited. */
                    probe_end = (now > reuse_after_us ? now : reuse_after_us) +
                                (name_page_ms + focus_duration * 5 / 16) * 1000LL;
                    probe_link = false;
                    RF_LOG("[bt] name request %02x:%02x:%02x:%02x:%02x:%02x\n", probe.address[5],
                           probe.address[4], probe.address[3], probe.address[2], probe.address[1],
                           probe.address[0]);
                } else {
                    s3bt_devices_target(&target);
#if CONFIG_S3BT_PAGE_BACKOFF
                    s3bt_page_backoff_begin(&trains, esp_timer_get_time(), CONFIG_S3BT_PAGE_TRAIN_MS);
                    trains.train_ms +=
                        focus_duration * 5 / 16; /* (the clock estimate's own time, before the sweep) */
                    page_half = 0;
#endif
                    if (s3bt_radio_busy)
                        s3bt_radio_busy(true);
                }
            } else {
                focus_duration = 0;
                set_access_code(0x9e8b33, BR_DCI_UAP);
                err = start_inquiry();
                scan_end = esp_timer_get_time() + (int64_t)inquiry_ms * 1000;
            }
            uint8_t prefix[6], tail[32] = {3};
            memcpy(prefix, id.tx_payload, 6);
            prefix[5] |= 0xc0;
            tail[0] = sizeof id.tx_payload - 6;
            memcpy(tail + 1, id.tx_payload + 6, tail[0]);
            if (inquiry) {
                /* This fixed advertising prefix carries the inquiry access code. It is independent of both
                 * the peer and the local pairing identity. */
                const uint8_t address[] = {0x40, 0x89, 0x47, 0x33, 0xe8, 0xe6};
                memcpy(prefix, address, sizeof(address));
                memset(tail, 0, sizeof(tail));
                tail[0] = (uint8_t)br_inq_carrier_build(peer_code, address, "S3BT-RF-GIAC", tail + 1);
            }
            changing_peer = false;
            stage = 5;
            format = 0;
            rx_booked = adv_known = scan_known = false;
            pairs = next_frequency = 0;
            subtrain_last = 4;
            focused_page = false;
            first_pair = false;
            first_plan = (page_first_t){0};
            RF_STAT(first_sent = first_acks = first_missed = 0);
            RF_STAT(page_retries = page_late = last_late_hs = 0);
            RF_STAT(hinted_ids = predicted_ids = blind_ids = observed_phases = 0);
            RF_STAT(memset(&pg_diag, 0, sizeof pg_diag));
            RF_STAT(memset(fhs_gaps, 0, sizeof fhs_gaps));
            late = NULL;
            last_fhs = last_poll = false;
            poll_left = 0;
            RF_LINE(inquiry ? "Classic inquiry started" : "Classic paging started");
            RF_LOG("[s3bt] %s start: adv %d rx %d stage %u live %d inquiry rx %d adv timing %d\n",
                   inquiry ? "inquiry" : "paging", advertising, receiving, stage, (int)live,
                   inquiry_cs != NULL, previous_adv_timing != 0);
            {
                /* The controller refuses a new random address (0x0C) while it holds any advertising or
                 * scanning enabled, whatever this task's flags say (after a controller FSM error the ROM's
                 * own state can stay on): both disabled first, their completions the barrier. */
                uint8_t off[2] = {0, 0};
                int a = cmd(0x200a, off, 1), c = cmd(0x200c, off, 2);
                if (a || c)
                    RF_LOG("[s3bt] quiet before start: adv off %d scan off %d\n", a, c);
            }
            if (!err)
                err = cmd(0x2005, prefix, 6);
            if (err == 0x0c && !fsm_restarted) {
                /* Still refused with advertising and scanning disabled: the controller holds an LE activity
                 * of its own (seen after a controller FSM error, bits 0x400020, an event it could not end). A
                 * full controller restart clears it; the start is then made again from the top, once. */
                s3bt_logf(
                    "[s3bt] controller stuck (0x2005 refused after disabling adv/scan): restarting it\n");
                fsm_restarted = true;
                finish_inquiry();
                if (!s3bt_player_stop_radio())
                    goto stop_failed;
                devices_follow(2);
            radio_on_2:
                if (!s3bt_player_start_radio()) {
                    if (cleanup_pending)
                        goto stop_failed;
                    err = ESP_FAIL;
                    goto stopped;
                }
                err = 0;
                continue;
            }
            fsm_restarted = false;
            if (!err)
                err = cmd(0x2006, params, 15);
            if (!err)
                err = cmd(0x2008, tail, sizeof(tail));
            if (!err) {
                err = cmd(0x200a, &en, 1);
                advertising = !err;
            }
            if (!err)
                err = cmd(0x200b, sc, 7);
            if (!err) {
                err = cmd(0x200c, scan, 2);
                receiving = !err;
            }
        }
        /* A name request is no command: nothing to report done, not even its failure to start. */
        if ((!inquiry && !probing && !skip_done) || (err && !probing))
            s3bt_devices_done(err);
        skip_done = false;
        bool start_failed = err != 0;
        err = 0;
        for (;;) {
            if (start_failed) {
                request.op = 0;
                break;
            }
            unsigned wait_ms = inquiry ? 80 : probing ? 100 : paging ? 500 : UINT32_MAX;
#if CONFIG_S3BT_PAGE_BACKOFF
            if (paging && trains.resting) {
                const int64_t left = (trains.rest_until_us - esp_timer_get_time()) / 1000;
                wait_ms = left < 1 ? 1 : left > 30000 ? 30000 : (unsigned)left;
            }
#endif
            bool received = s3bt_devices_take(&request, wait_ms);
            if (paging && s3bt_streaming)
                s3bt_devices_prefer_audio(&target);
#if CONFIG_S3BT_PAGE_BACKOFF
            if (received && request.op == 'P') {
                /* s3bt_page_soon: the next train now, the gaps from the shortest (not a command: no
                 * teardown). */
                if (paging && !live) {
                    if (trains.resting)
                        trains.rest_until_us = 0;
                    else
                        trains.train_start_us = esp_timer_get_time();
                    trains.step = 0;
                    trains.train_ms = CONFIG_S3BT_PAGE_TRAIN_MS;
                    RF_LOG("[s3bt] page soon\n");
                }
                received = false;
            }
#endif
            if (received) {
                /* A link can complete between the menu's click and this task running. */
                changing_peer = true; /* controller ISR and this task run on the same core */
                if ((request.op == 's' || request.op == 'K' || request.op == 'C') && live && !name_probe) {
                    changing_peer = false;
                    s3bt_devices_done(ESP_ERR_INVALID_STATE);
                    continue;
                }
                if (request.op == 'G' && (!paging || memcmp(target.address, request.peer.address, 6))) {
                    changing_peer = false;
                    s3bt_devices_done(s3bt_devices_forget(&request.peer));
                    continue;
                }
                break;
            }
            if (inquiry) {
                scan_results();
                int64_t now = esp_timer_get_time();
                if (now >= scan_end &&
                    (inquiry_new_audio || now >= inquiry_started_us + (int64_t)inquiry_max_ms * 1000)) {
                    request.op = 0;
                    break;
                }
            } else if (probing) {
                const int64_t now = esp_timer_get_time();
                if (live && !probe_link) {
                    probe_link = true;
                    probe_end = now + (int64_t)name_link_ms * 1000;
                }
                if (name_probe_done || now >= probe_end) {
                    request.op = 0;
                    break;
                }
            } else {
                persist_bond();
#if CONFIG_S3BT_PAGE_BACKOFF
                if (paging) {
                    const int64_t now = esp_timer_get_time();
                    if (live && s3bt_streaming)
                        s3bt_page_backoff_played(&trains);
                    const int act = s3bt_page_backoff_step(
                        &trains, now, live, true, CONFIG_S3BT_PAGE_TRAIN_MS, CONFIG_S3BT_PAGE_RELINK_MS);
                    if (act == S3BT_PAGE_STOP) {
                        changing_peer = true; /* no link comes up from here (rx_end) */
                        if (!live) {
                            uint8_t off[2] = {0, 0};
                            if (receiving && !cmd(0x200c, off, 2))
                                receiving = false;
                            if (advertising && !cmd(0x200a, off, 1))
                                advertising = false;
                        }
                        const unsigned gap = s3bt_page_backoff_stopped(
                            &trains, now, !live && !receiving && !advertising, CONFIG_S3BT_PAGE_GAP_MAX_S);
                        if (gap) {
                            if (trains.refused)
                                RF_LOG("[s3bt] a link and no stream, %u in a row: next in %u s\n",
                                       trains.refused, gap);
                            else
                                RF_LOG("[s3bt] page train %u ms without an answer: next in %u s\n",
                                       trains.train_ms, gap);
                            s3bt_event_t missed = {.type = S3BT_EVT_PAGE_MISSED};
                            s3bt_emit(&missed);
                            if (s3bt_radio_busy)
                                s3bt_radio_busy(false);
                        } else
                            changing_peer = false;
                    } else if (act == S3BT_PAGE_START) {
                        stage = 5;
                        format = 0;
                        rx_booked = adv_known = scan_known = false;
                        pairs = next_frequency = 0;
                        subtrain_last = 4;
                        focused_page = false;
                        first_pair = false;
                        first_plan = (page_first_t){0};
                        late = NULL;
                        last_fhs = last_poll = false;
                        poll_left = 0;
                        changing_peer = false;
                        if (!advertising && !cmd(0x200a, &en, 1))
                            advertising = true;
                        if (advertising && !receiving && !cmd(0x200c, scan, 2))
                            receiving = true;
                        const bool ok = advertising && receiving;
                        s3bt_page_backoff_started(&trains, now, ok, CONFIG_S3BT_PAGE_TRAIN_MS);
                        if (ok) {
                            page_half = trains.half;
                            /* (the clock estimate had its train: it took a short one whole -- none of the
                             * sweep was left) */
                            if (CONFIG_S3BT_PAGE_TRAIN_MS < S3BT_PAGE_SWEEP_MS + focus_duration * 5 / 16)
                                focus_duration = 0;
                        }
                        if (ok) {
                            RF_LOG("[s3bt] page train again\n");
                            if (s3bt_radio_busy)
                                s3bt_radio_busy(true);
                        } else {
                            changing_peer = true;
                        }
                    }
                }
#endif
#if CONFIG_S3BT_DIAG
                static unsigned beat;
                if (paging && ++beat % 10 == 0) {
                    RF_LOG("[diag] page tx %u rx %u changed %u ids %u fhs %u fhs_acked %u polls %u "
                           "poll_sync %u hec %u crc %u types %04lx live %u stage %u\n",
                           pg_diag.tx, pg_diag.rx, pg_diag.changed, pg_diag.ids, pg_diag.fhs,
                           pg_diag.fhs_acked, pg_diag.polls, pg_diag.poll_sync, pg_diag.hec_ok,
                           pg_diag.crc_ok, (unsigned long)pg_diag.types, pg_diag.live, stage);
                    if (first_sent)
                        RF_LOG("[page] first-slot pairs %u ack %u missed events %u\n", first_sent, first_acks,
                               first_missed);
                    for (unsigned k = 0; k < pg_diag.samples; ++k)
                        RF_LOG("[diag] rx word %04x %04x\n", pg_diag.sample[k][0], pg_diag.sample[k][1]);
                    RF_LOG("[diag] want id %04x shift %u ch %u\n",
                           (unsigned)(uint16_t)(peer_code >> (48 + page_shift)), page_shift,
                           page_ble_channel);
                    RF_STAT(memset(&pg_diag, 0, sizeof pg_diag));
                }
#endif
            }
        }
        if (live) {
            /* BR/EDR Core Vol 2 Part C 4.1.2. This central uses the default
             * 40-slot poll interval and 20-second link supervision timeout. */
            const int poll_us = (CONFIG_S3BT_IDLE_POLL_SLOTS > 40 ? CONFIG_S3BT_IDLE_POLL_SLOTS : 40) * 625;
            if (!disconnect_reason)
                disconnect_reason = 0x16; /* terminated by this side */
            detach_state = DETACH_REQUESTED;
            int64_t until = esp_timer_get_time() + 6 * poll_us;
            /* In sniff the LMP_detach goes out at the next anchor. */
            if (sniff_on)
                until += 2LL * sniff_cfg.t * 625;
            while (live && detach_state != DETACH_ACKED && esp_timer_get_time() < until)
                vTaskDelay(1);
            if (detach_state == DETACH_ACKED) {
                until = esp_timer_get_time() + 3 * poll_us;
                while (esp_timer_get_time() < until)
                    vTaskDelay(1);
            } else {
                reuse_after_us = esp_timer_get_time() + 20000000;
            }
        }
        if (receiving || advertising) {
            uint8_t stop[2] = {0};
            /* Controller completion is the barrier before reusing address and RF tables. */
            while (receiving || advertising) {
                if (receiving && !cmd(0x200c, stop, 2))
                    receiving = false;
                if (advertising && !cmd(0x200a, stop, 1))
                    advertising = false;
                if (receiving || advertising)
                    vTaskDelay(pdMS_TO_TICKS(500));
            }
        }
        if (inquiry) {
            scan_results();
            finish_inquiry();
#if CONFIG_S3BT_DIAG
            RF_LOG("[diag] inquiry tx %u muted %u rx %u rx_end %u/%u/%u/%u timer %u ready %u buffered %u "
                   "sync %u/%u queued %u reports %u extract_fail %u crc_fail %u not_fhs %u\n",
                   inq_diag.prog_tx, inq_diag.muted, inq_diag.prog_rx, inq_diag.rx_end[0], inq_diag.rx_end[1],
                   inq_diag.rx_end[2], inq_diag.rx_end[3], inq_diag.timer, inq_diag.ready, inq_diag.buffered,
                   inq_diag.sync_hi, inq_diag.sync_lo, inq_diag.queued, inq_diag.reports,
                   inq_diag.extract_fail, inq_diag.crc_fail, inq_diag.not_fhs);
            for (unsigned k = 0; k < inq_diag.samples; ++k) {
                RF_LOG("[diag] desc");
                for (unsigned j = 0; j < 10; ++j)
                    printf(" %04x", inq_diag.sample[k][j]);
                printf("\n");
            }
            RF_LOG("[diag] inquiry %u ms iv %u: windows %u (%u/s) fhs %u controller errors %u bits %08lx fsm "
                   "%08lx\n",
                   (unsigned)inquiry_elapsed_ms, inquiry_interval, inq_diag.prog_tx - inq_diag.muted,
                   inquiry_elapsed_ms
                       ? (unsigned)((inq_diag.prog_tx - inq_diag.muted) * 1000ull / inquiry_elapsed_ms)
                       : 0,
                   inq_diag.reports - inq_diag.extract_fail - inq_diag.crc_fail - inq_diag.not_fhs,
                   controller_errors, (unsigned long)controller_error_bits,
                   (unsigned long)controller_fsm_error);
            RF_LOG("[diag] want buf0 %04x d %04x\n", (unsigned)(uint16_t)(peer_code >> 48),
                   (unsigned)(uint16_t)(peer_code >> 32));
            RF_STAT(memset(&inq_diag, 0, sizeof inq_diag));
#endif
        }
        end_acl();
        detach_state = DETACH_IDLE;
        notify_task(&manager_handle);
        while (s3bt_streaming)
            vTaskDelay(1);
        persist_bond();
        s3bt_devices_target(NULL);
        scan_ended = inquiry && !request.op, probe_ended = probing && !request.op;
        focused_page = false;
#if CONFIG_S3BT_DIAG
        if (probing || paging)
            RF_LOG("[page] focused %u blind %u predicted %u offsets %08lx\n", hinted_ids, blind_ids,
                   predicted_ids, (unsigned long)observed_phases);
        if ((probing || paging) && first_sent)
            RF_LOG("[page] first-slot pairs %u ack %u missed events %u\n", first_sent, first_acks,
                   first_missed);
        if (probing || paging)
            RF_LOG("[page] retries %u late %u last gap %u hs\n", page_retries, page_late, last_late_hs);
        if (probing || paging)
            RF_LOG("[page] FHS gaps 1/2/3/4 %u/%u/%u/%u%s\n", fhs_gaps[1], fhs_gaps[2], fhs_gaps[3],
                   fhs_gaps[4], probing && request.op ? " (name interrupted)" : "");
        if (probing && !name_probe_done && !request.op) {
            RF_LOG("[bt] name request: no name (page tx %u rx %u ids %u fhs %u fhs_acked %u polls %u crc %u "
                   "live %u)\n",
                   pg_diag.tx, pg_diag.rx, pg_diag.ids, pg_diag.fhs, pg_diag.fhs_acked, pg_diag.polls,
                   pg_diag.crc_ok, pg_diag.live);
        }
        if (probing)
            RF_STAT(memset(&pg_diag, 0, sizeof pg_diag));
#endif
        if (paging && s3bt_radio_busy)
            s3bt_radio_busy(false);
        inquiry = false;
        paging = false;
        probing = false;
        name_probe = false;
        if (request.op == 'G')
            err = s3bt_devices_forget(&request.peer);
        else if (request.op == 'K' || request.op == 'C') {
            target = request.peer;
            if (request.op == 'C')
                err = s3bt_devices_remember(&target);
            paging = !err;
        } else if (request.op == 's')
            inquiry = true;
        else if (request.op == '-')
            goto stop;
        if (err) {
            s3bt_devices_done(err);
            err = 0;
            skip_done = true;
        }
        if (scan_ended || probe_ended) {
            /* The scan is reported done before any name request: those only fill in names, while idle. */
            if (scan_ended) {
                s3bt_devices_done(0);
                probe_cursor = 0;
            }
            skip_done = true;
            probing = !s3bt_streaming && s3bt_devices_unnamed(&probe_cursor, &probe);
        }
    }

    /* Only an explicit off retry can finish a failed disable or deinit.
     * Sending another HCI command after detaching the ROM hooks is unsafe. */
stop_failed:
    s3bt_devices_target(NULL);
    s3bt_devices_stop_failed();
    do {
        s3bt_devices_take(&request, UINT32_MAX);
    } while (request.op != '-');
stop:
    if (!s3bt_player_stop_radio())
        goto stop_failed;
    err = 0;
stopped:
    s3bt_devices_target(NULL);
    s3bt_devices_power(false);
    s3bt_devices_done(err);
    goto parked;
}

/* A remote name request's link is not a connection: commands stay accepted and stop it. */
bool s3bt_resolving_name(void) {
    return name_probe && !name_probe_done;
}
int s3bt_link_state(void) {
    return s3bt_streaming ? 3 : live && !name_probe ? 2 : 1;
}

/* Before a restart this side controls (s3bt.h): LMP_detach now, from the caller's task, and its baseband ACK
 * awaited for about 100 ms (and one sniff interval in sniff, where it goes out at the next anchor). The radio
 * interrupt sends it after the packet in flight (take_signalling), as the manager's own teardown does; media
 * stops at once. True: no link, or the peer acknowledged the detach. */
bool s3bt_detach_now(void) {
    if (!live || name_probe)
        return true;
    if (!disconnect_reason)
        disconnect_reason = 0x16; /* terminated by this side */
    if (detach_state == DETACH_IDLE)
        detach_state = DETACH_REQUESTED;
    const int64_t t0 = esp_timer_get_time();
    int64_t until = t0 + 100000;
    if (sniff_on)
        until += 2LL * sniff_cfg.t * 625;
    while (live && detach_state != DETACH_ACKED && esp_timer_get_time() < until)
        vTaskDelay(1);
    const bool acked = detach_state == DETACH_ACKED;
    RF_LOG("[s3bt] detach now: %s in %u ms\n",
           acked  ? "acknowledged"
           : live ? "no acknowledgement"
                  : "link ended first",
           (unsigned)((esp_timer_get_time() - t0) / 1000));
    return acked || !live;
}

static uint32_t original_whitening_bit;

/* The controller hooks, counted for the CPU budget (and S3BT_DIAG). */
static S3BT_ISR_CODE int arb_timed(void *p) {
    S3BT_DIAG_START(t0);
    S3BT_ISR_START(c0);
    int r = arb(p);
    S3BT_ISR_STOP(c0);
    S3BT_DIAG_STOP(S3BT_T_ISR_ARB, t0);
    return r;
}
static S3BT_ISR_CODE void prog_timed(void *p) {
    S3BT_DIAG_START(t0);
    S3BT_ISR_START(c0);
    prog(p);
    S3BT_ISR_STOP(c0);
    S3BT_DIAG_STOP(S3BT_T_ISR_PROG, t0);
}
#define ARB_HOOK arb_timed
#define PROG_HOOK prog_timed
static bool release_controller(void) {
    cleanup_pending = true;
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED &&
        esp_bt_controller_disable() != ESP_OK)
        return false;
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED &&
        esp_bt_controller_deinit() != ESP_OK)
        return false;
    cleanup_pending = esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE;
    return !cleanup_pending;
}

/* Called on the controller core after both HCI stop completions and the
 * audio route handoff. A pending ROM callback still owns its descriptor. */
bool s3bt_radio_shutdown(void) {
    if (cleanup_pending)
        return release_controller();
    uintptr_t *a = &r_ip_funcs_p[0x6b0 / 4], *g = &r_ip_funcs_p[0x6c8 / 4];
    RF_LOG("[s3bt] radio off: live %d reply %d engine %d inquiry rx %d adv timing %d timer %d\n", (int)live,
           reply_desc != NULL, engine_cs != NULL, inquiry_cs != NULL, previous_adv_timing != 0,
           inquiry_timer != NULL);
    if (live || reply_desc || engine_cs || inquiry_cs || previous_adv_timing || inquiry_timer ||
        *a != (uintptr_t)ARB_HOOK || *g != (uintptr_t)PROG_HOOK ||
        r_ip_funcs_p[0x2a4 / 4] != (uintptr_t)prev_check ||
        esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_ENABLED)
        return false;
    if (manager_handle) {
        lmp_gate = LMP_PARK;
        notify_task(&manager_handle);
        for (int i = 0; i < 100 && lmp_parked != LMP_PARK; i++)
            vTaskDelay(pdMS_TO_TICKS(2));
        if (!s3bt_lmp_parked())
            return false;
    }
    *a = (uintptr_t)r_sch_arb_insert;
    *g = (uintptr_t)r_sch_prog_push;
    r_ip_funcs_p[0x744 / 4] = previous_error_hook;
    volatile uint32_t *ctrl = (void *)0x60031000;
    *ctrl = (*ctrl & ~(1u << 14)) | original_whitening_bit;
    r_ble_util_buf_adv_tx_free(extra_buf);
    extra_buf = 0;
    s3bt_sbc_scratch_release(); /* (the encoder's internal scratch back to the heap) */
    if (!release_controller())
        return false;
#if CONFIG_S3BT_SAVE_AFH
    save_afh_history();
#endif
    return true;
}

/* Asks lmp or br-streams to move (move_gate.h); radio_on: whether a move can be made now. */
static bool ask_move(int task, int want, bool follow, bool radio_on) {
    mover_t *m = &movers[task];
    switch (s3bt_mg_accept(radio_on, m->on, m->want, want)) {
        case S3BT_MG_CANCEL:
            m->want = S3BT_MG_NONE;
            s3bt_task_moved(task, want == S3BT_MG_ANY ? (int)tskNO_AFFINITY : want, follow);
            return true;
        case S3BT_MG_ASK:
            break;
        default:
            return false;
    }
    m->follow = follow;
    m->want = want;
    if (task == S3BT_TASK_LMP) {
        notify_task(&manager_handle);
    } else {
        const stream_request_t poke = {.clock = MOVE_POKE};
        xQueueSend(stream_work, &poke, 0); /* full: a request is waiting, the gate comes after it */
    }
    return true;
}

bool s3bt_move_task(int task, int core) {
    if (task != S3BT_TASK_LMP && task != S3BT_TASK_STREAMS)
        return false;
    return ask_move(task, s3bt_mg_core(core), false, manager_handle && lmp_gate != LMP_PARK);
}

bool s3bt_radio_init(void) {
    if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE)
        return false;
#if CONFIG_S3BT_SAVE_AFH
    load_afh_history();
#endif
    set_access_code(0x9e8b33, BR_DCI_UAP);
    presets[0] = presets[1] = 0x555555;
    /* Static, made once and emptied at each power-on: radio on allocates nothing. */
    static StaticQueue_t responses_queue;
    static uint8_t responses_storage[3 * sizeof(reply_t)];
    if (!responses)
        responses = xQueueCreateStatic(3, sizeof(reply_t), responses_storage, &responses_queue);
    else
        xQueueReset(responses);
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    cfg.controller_task_run_cpu =
        (uint8_t)s3bt_controller_core(); /* chosen for this radio on (devices_follow) */
    starting_classic = true;
    esp_err_t init_err = esp_bt_controller_init(&cfg);
    if (init_err == ESP_OK) {
        init_err = esp_bt_controller_enable(ESP_BT_MODE_BLE);
        if (init_err != ESP_OK)
            release_controller();
    }
    starting_classic = false;
    if (init_err != ESP_OK) {
        RF_PRINT("Classic controller initialization failed %d\n", init_err);
        return false;
    }
    bt_plf_set_log_level(0);
#if CONFIG_S3BT_SNIFF_MODEM_SLEEP
    /* Modem sleep only between sniff anchors (see sniff_step). */
    esp_bt_sleep_disable();
#endif
    if (esp_vhci_host_register_callback(&cb) != ESP_OK)
        goto disable_controller;
    vTaskDelay(pdMS_TO_TICKS(1200));
    if (cmd(0xc03, NULL, 0))
        goto disable_controller;
    if (!r_plf_funcs_p || !r_plf_funcs_p[47]) {
        RF_LINE("Classic controller ROM scheduler unavailable");
        goto disable_controller;
    }
    uintptr_t *a = &r_ip_funcs_p[0x6b0 / 4], *g = &r_ip_funcs_p[0x6c8 / 4];
    if (*a != (uintptr_t)r_sch_arb_insert || *g != (uintptr_t)r_sch_prog_push) {
        RF_LINE("Unexpected Classic scheduler entry");
        goto disable_controller;
    }
    map = (void *)r_plf_funcs_p[47];
    em_base = (volatile uint8_t *)map(0);
    /* r_emi_get_mem_addr_by_offset is piecewise on the S3: offsets 0..0x3ff (the exchange table at 0) are
     * linear from map(0), 0x400 on (the control structures, 90 bytes each) from map(0x400) - 0x400, which
     * is map(0) + 0x154 - 0x400; the descriptors at 0x1000 elsewhere again. The lean scheduling paths use
     * em_low and em_cs, each checked over its range; the descriptor sampler keeps em_base. */
    em_low = (volatile uint8_t *)map(0);
    em_cs = (volatile uint8_t *)map(0x400) - 0x400;
    for (unsigned off = 2; off < 0xa00; off += 2)
        if ((volatile uint8_t *)map(off) != (off < 0x400 ? em_low : em_cs) + off) {
            if (off < 0x400)
                em_low = NULL;
            else
                em_cs = NULL;
        }
    if ((volatile uint8_t *)map(0x1000) != em_base + 0x1000 ||
        (volatile uint8_t *)map(0x2a4) != em_base + 0x2a4)
        em_base = NULL;
    RF_LOG("[s3bt] exchange RAM %p, table %s, control structures %s\n", map(0),
           em_low ? "linear" : "not linear", em_cs ? "linear" : "not linear");
#if CONFIG_S3BT_LEAN_FRAME_CBK
    find_scan_skip_count();
    RF_LOG("[s3bt] scan_skip_count %p\n", scan_skip_count);
#endif
    /* LE Receiver Test owns a continuous RX event until Test End completes.
     * In particular, never book advertising or scanning after a lost completion. */
    inquiry_format[0] = 0;
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        uint8_t test_channel = 12;
        int start = cmd(0x201d, &test_channel, 1);
        if (!start) {
            vTaskDelay(pdMS_TO_TICKS(20) + 1);
            volatile uint16_t *cs = map(0x400);
            for (unsigned j = 0; j < 45; ++j)
                inquiry_format[j] = cs[j];
            int end = cmd(0x201f, NULL, 0);
            if (!end)
                break;
            RF_PRINT("Receiver test end failed %d\n", end);
        } else {
            RF_PRINT("Receiver test start failed %d\n", start);
        }
        inquiry_format[0] = 0;
        if (cmd(0xc03, NULL, 0))
            goto disable_controller;
    }
    /* Every Classic packet goes out as an advertising or scan event (Kconfig S3BT_TX_POWER_LEVEL); after the
     * HCI resets above, which put the controller's default back. */
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, (esp_power_level_t)CONFIG_S3BT_TX_POWER_LEVEL);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_SCAN, (esp_power_level_t)CONFIG_S3BT_TX_POWER_LEVEL);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, (esp_power_level_t)CONFIG_S3BT_TX_POWER_LEVEL);
    extra_buf = r_ble_util_buf_adv_tx_alloc(256);
    if (!extra_buf)
        goto disable_controller;
    {
        uint8_t mac[6]; /* esp_read_mac: most significant byte first */
        if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK)
            goto release_fhs;
        if (s3bt_devices_stable_identity()) {
            uint8_t identity[6];
            if (!s3bt_identity(mac, identity))
                goto release_fhs;
            for (unsigned i = 0; i < 6; ++i)
                local_key_addr[i] = identity[5 - i];
        } else {
            for (unsigned i = 0; i < 6; ++i)
                local_key_addr[i] = mac[5 - i];
            /* Replies to our POLLs are caught on LE channel 0 with the low 32 bits
             * of our sync word as the access address, so the next 16 bits must read
             * as a 37-byte undirected advertising header. 1024 of the 2^24 LAPs give
             * that (0x478940 was one): take the first at or above the MAC's. */
            uint32_t lap = LOCAL_LAP;
            for (uint32_t n = 0; n < 0x1000000u; ++n, lap = (lap + 1) & 0xffffffu) {
                if (lap >= 0x9e8b00 && lap <= 0x9e8b3f)
                    continue; /* inquiry access codes */
                unsigned h = (uint16_t)(br_syncword_from_lap(lap) >> 32), t = h & 15;
                if (!(h & 0xf0) && (t == 0 || t == 2 || t == 4 || t == 6) && (h >> 8) == 37)
                    break;
            }
            local_key_addr[0] = lap;
            local_key_addr[1] = lap >> 8;
            local_key_addr[2] = lap >> 16;
        }
        RF_LOG("[bt] local address %02X:%02X:%02X:%02X:%02X:%02X\n", local_key_addr[5], local_key_addr[4],
               local_key_addr[3], local_key_addr[2], local_key_addr[1], local_key_addr[0]);
    }
    local_sync = br_syncword_from_lap(LOCAL_LAP);
    memset(page_hints, 0, sizeof page_hints); /* controller clock can restart */
    prepare_windows();
    /* Their queues and PSRAM stacks persist. No controller memory is used
     * while these workers wait for the next connection. */
    if (!manager_handle) {
        stream_work = xQueueCreateWithCaps(1, sizeof(stream_request_t), S3BT_CAPS_INTERNAL_);
        if (!stream_work)
            goto release_fhs;
        TaskHandle_t preparer;
        const s3bt_place_t *streams_at = s3bt_task_place(S3BT_TASK_STREAMS);
        if (xTaskCreatePinnedToCoreWithCaps(prepare_streams, "br-streams", streams_at->stack, NULL,
                                            streams_at->prio, &preparer, streams_at->core,
                                            S3BT_CAPS_STACK) != pdPASS)
            goto drop_stream_work;
        movers[S3BT_TASK_STREAMS].on = streams_at->core == tskNO_AFFINITY ? S3BT_MG_ANY : streams_at->core;
        upper_tx = xQueueCreateStatic(80, sizeof(lmp_msg_t), (uint8_t *)upper_storage, &upper_queue);
        lmp_tx = xQueueCreateStatic(24, sizeof(lmp_msg_t), (uint8_t *)lmp_tx_storage, &lmp_tx_queue);
        lmp_rx = xQueueCreateStatic(24, sizeof(lmp_msg_t), (uint8_t *)lmp_rx_storage, &lmp_rx_queue);
        /* Control blocks and the locks the interrupt shares stay internal (s3bt_mem.h). */
        configASSERT(esp_ptr_internal(&upper_queue) && esp_ptr_internal(&lmp_rx_queue) &&
                     esp_ptr_internal(&media_lock) && esp_ptr_internal(&stream_lock));
        const s3bt_place_t *lmp_at = s3bt_task_place(S3BT_TASK_LMP);
        lmp_gate = lmp_parked = 0;
        if (xTaskCreatePinnedToCoreWithCaps(manager_task, "lmp", lmp_at->stack, NULL, lmp_at->prio,
                                            &manager_handle, lmp_at->core, S3BT_CAPS_STACK) != pdPASS) {
            vTaskDeleteWithCaps(preparer);
            goto drop_stream_work;
        }
        movers[S3BT_TASK_LMP].on = lmp_at->core == tskNO_AFFINITY ? S3BT_MG_ANY : lmp_at->core;
    } else if (lmp_gate == LMP_PARK) {
        /* Those that follow the controller's core (AUTO) go to this radio on's at their first gate. */
        for (int t = S3BT_TASK_LMP; t <= S3BT_TASK_STREAMS; t++)
            if (s3bt_task_follows(t)) {
                const int core = s3bt_task_place(t)->core;
                ask_move(t, core == tskNO_AFFINITY ? S3BT_MG_ANY : core, true, true);
            }
        lmp_gate = 0;
        notify_task(&manager_handle);
    }
    uintptr_t *c = &r_ip_funcs_p[0x2a4 / 4];
    prev_check = (void *)*c;
    volatile uint32_t *ctrl = (void *)0x60031000;
    uint32_t old = *ctrl;
    original_whitening_bit = old & (1u << 14);
    *ctrl = old & ~(1u << 14);
    *a = (uintptr_t)ARB_HOOK;
    *g = (uintptr_t)PROG_HOOK;
    previous_error_hook = r_ip_funcs_p[0x744 / 4];
    r_ip_funcs_p[0x744 / 4] = (uintptr_t)controller_error;
    return true;
drop_stream_work:
    vQueueDeleteWithCaps(stream_work);
    stream_work = NULL;
release_fhs:
    r_ble_util_buf_adv_tx_free(extra_buf);
    extra_buf = 0;
disable_controller:
    release_controller();
    return false;
}
#if CONFIG_S3BT_DIAG
/* Console "stats": the radio's packet counters since boot (RF_STAT). */
void s3bt_radio_stats_print(void) {
    RF_LOG("[stats] starved rate windows %lu (encoder or source behind: bitpool stepped down)\n",
           (unsigned long)s3bt_starved_windows);
#if CONFIG_S3BT_DIAG
    RF_LOG("[stats] volume %d%%: mean scale factor %u.%02u over %lu frames (since the last stats)\n",
           s3bt_volume(), (unsigned)(sf_frames ? sf_sum * 100 / sf_count / 100 : 0),
           (unsigned)(sf_frames ? sf_sum * 100 / sf_count % 100 : 0), (unsigned long)sf_frames);
    sf_sum = sf_count = sf_frames = 0;
#if CONFIG_S3BT_LEAN_PROG_PUSH
    RF_LOG("[stats] lean prog push used %u, to the ROM %u\n", lean_push_used, lean_push_rom);
#endif
#if CONFIG_S3BT_LEAN_FRAME_CBK
    RF_LOG("[stats] lean event ends: TX %u, RX %u\n", lean_adv_ends, lean_scan_ends);
#if CONFIG_S3BT_DIAG
    if (lean_scan_parts[4])
        RF_LOG("[stats] lean rx end a call: arb remove %lu, release %lu (%lu descriptors), scan sched %lu "
               "cycles\n",
               (unsigned long)(lean_scan_parts[0] / lean_scan_parts[4]),
               (unsigned long)(lean_scan_parts[1] / lean_scan_parts[4]),
               (unsigned long)(lean_scan_parts[3] / lean_scan_parts[4]),
               (unsigned long)(lean_scan_parts[2] / lean_scan_parts[4]));
#endif
#endif
    {
        /* Media fragments: acknowledged, refused (the peer missed it) and unanswered (no reply decoded),
         * and the last AFH window's per-channel share acknowledged. */
        unsigned attempts = __atomic_load_n(&media_attempts, __ATOMIC_RELAXED),
                 acks = engine_ack[0] + engine_ack[1];
        RF_LOG("[stats] media fragments %u acked %u nak %u unanswered %u\n", attempts, acks, media_naks,
               attempts - acks - media_naks);
        static afh_report_t r;
        portENTER_CRITICAL(&map_lock);
        r = completed_report;
        portEXIT_CRITICAL(&map_lock);
        RF_LOG("[stats] afh window (ch:acked%%/attempts, '-' off the map):");
        for (unsigned ch = 0; ch < 79; ch++) {
            if (!(ch % 16))
                printf("\n[stats]  ");
            if (!(r.map[ch / 8] & (1u << (ch % 8))))
                printf(" %2u:-", ch);
            else
                printf(" %2u:%u/%u", ch,
                       r.channels[ch].attempts ? 100u * r.channels[ch].heard / r.channels[ch].attempts : 0,
                       r.channels[ch].attempts);
        }
        printf("\n");
    }
#endif
#if CONFIG_S3BT_DIAG
    extern uint32_t s3bt_pull_cycles, s3bt_pull_calls, s3bt_player_cycles, s3bt_player_calls;
    extern uint32_t s3bt_sbc_stage_ticks[6], s3bt_sbc_stage_frames;
    RF_LOG("[stats] sbc stages: %lu frames, cycles analysis %lu scale/join %lu bit alloc %lu quantize %lu "
           "pack %lu header %lu\n",
           (unsigned long)s3bt_sbc_stage_frames, (unsigned long)s3bt_sbc_stage_ticks[0],
           (unsigned long)s3bt_sbc_stage_ticks[1], (unsigned long)s3bt_sbc_stage_ticks[2],
           (unsigned long)s3bt_sbc_stage_ticks[3], (unsigned long)s3bt_sbc_stage_ticks[4],
           (unsigned long)s3bt_sbc_stage_ticks[5]);
    extern uint32_t s3bt_preload_cycles[3];
    if (s3bt_preload_cycles[2])
        RF_LOG("[stats] pcm preload: %lu, finish %lu start %lu cycles each\n",
               (unsigned long)s3bt_preload_cycles[2],
               (unsigned long)(s3bt_preload_cycles[0] / s3bt_preload_cycles[2]),
               (unsigned long)(s3bt_preload_cycles[1] / s3bt_preload_cycles[2]));
    RF_LOG("[stats] player: %lu frames at %lu cycles; source pull %lu calls at %lu cycles\n",
           (unsigned long)s3bt_player_calls,
           (unsigned long)(s3bt_player_calls ? s3bt_player_cycles / s3bt_player_calls : 0),
           (unsigned long)s3bt_pull_calls,
           (unsigned long)(s3bt_pull_calls ? s3bt_pull_cycles / s3bt_pull_calls : 0));
    static const char *const names[11] = {"decode",        "media copy+crc", "build",          "em copy",
                                          "decode_poll",   "capture copy",   "decode_capture", "log_evt",
                                          "rom prog push", "tx branch",      "rx branch"};
    for (unsigned i = 0; i < 11; i++)
        RF_LOG("[stats] prog %s: %lu calls, %lu cycles each\n", names[i], (unsigned long)prog_part_count[i],
               (unsigned long)(prog_part_count[i] ? prog_part_cycles[i] / prog_part_count[i] : 0));
#endif
#if CONFIG_S3BT_DIAG
    RF_LOG("[stats] reply decode: %u attempts, %u decoded\n", decode_tally[0], decode_tally[1]);
#endif
    RF_LOG("[stats] e0 batch builds %u covered %u unstepped %u skipped %u base %lu step %lu valid %d\n",
           batch_builds, batch_covered, batch_unstepped, requests_skipped, (unsigned long)batch.base,
           (unsigned long)batch.step, batch.valid);
    RF_LOG("[stats] peer battery %d (-1 none reported; 0 normal 1 warning 2 critical 3 external 4 full)\n",
           peer_battery_status);
    RF_LOG("[stats] quality %d; cost %u permille of a core (avg %u; stream %u e0 %u isr %u) at %lu Hz %u ch "
           "bitpool %u\n",
           quality_level, last_cost.permille, last_cost.avg_permille, last_cost.stream_permille,
           last_cost.e0_permille, last_cost.isr_permille, (unsigned long)last_cost.sample_rate,
           last_cost.channels, last_cost.bitpool);
    RF_LOG("[stats] cpu %lu permille of a core in the last window (advanced budget %u; 0 none; floor %u, "
           "overhead %lu), stream task %lu cycles/frame stereo, %lu mono; cycles stream %lu e0 %lu isr %lu\n",
           (unsigned long)last_cpu_permille, prefs.cpu_budget_permille, budget.floor,
           (unsigned long)budget_overhead, (unsigned long)frame_cycles[0], (unsigned long)frame_cycles[1],
           (unsigned long)s3bt_cpu_cycles[S3BT_CPU_STREAM], (unsigned long)s3bt_cpu_cycles[S3BT_CPU_E0],
           (unsigned long)s3bt_cpu_cycles[S3BT_CPU_ISR]);
    RF_LOG(
        "[stats] polls %u poll_sync %u hec %u crc_bad %u dup %u lmp_good %u lmp_drop %u enc_good %u other %u "
        "malformed %u sent_data %u lmp_acks %u sdus_in %u sdus_out %u media %u media_acked %u late %u/%u "
        "stream %u/%u stops %u\n",
        poll_count, poll_hits, hec_hits, data_crc_bad, duplicate_payloads, lmp_good, lmp_dropped,
        encrypted_good, other_payloads, malformed_payloads, sent_data, lmp_tx_acks, sdus_in, sdus_out,
        media_packets, media_acked, late_valid, late_trials, stream_hits, stream_misses, stops);
    for (unsigned m = 0; m < 3; ++m)
        RF_LOG("[stats] link %s polls %u replies %u crc_ok %u\n",
               m == 0   ? "full"
               : m == 1 ? "slow"
                        : "sniff",
               link_diag.polls[m], link_diag.replies[m], link_diag.crc_ok[m]);
    RF_LOG("[stats] late-window polls %u replies %u\n", link_diag.late_polls, link_diag.late_replies);
    RF_LOG("[stats] types");
    for (unsigned t = 0; t < 16; ++t)
        if (packet_types[t])
            printf(" %u:%u", t, packet_types[t]);
    printf("\n");
}
#endif
