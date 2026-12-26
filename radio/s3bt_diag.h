/* SPDX-License-Identifier: MIT */
/* Optional run-time diagnostics (Kconfig S3BT_DIAG, off by default). With it
 * off every macro below is empty and nothing is linked. With it on, each
 * timed stage adds two cycle-counter reads; a task on the other core prints
 * one line every S3BT_DIAG_PERIOD_MS. Counters are per-context and lock-free:
 * figures are approximate, never used for control. */
#pragma once
#include "sdkconfig.h"

enum {
    S3BT_T_SBC,      /* one SBC frame (s3bt_sbc_encode), manager task */
    S3BT_T_E0_PREP,  /* E0 keystream prepared ahead, br-streams task */
    S3BT_T_E0_ISR,   /* E0 applied in the interrupt (prepared stream missed) */
    S3BT_T_ISR_PROG, /* controller program-push hook: packet build, hop, decode */
    S3BT_T_ISR_ARB,  /* controller arbiter-insert hook: slot booking */
    S3BT_T_TX_END,   /* end-of-TX frame callback (with the ROM's or the lean one) */
    S3BT_T_RX_END,   /* end-of-RX frame callback */
    S3BT_T_COUNT
};
enum {
    S3BT_E_SLOT_LATE,    /* reply slot moved on: booked past its interval */
    S3BT_E_SLOT_REFUSED, /* the ROM arbiter refused a booking */
    S3BT_E_MEDIA_EMPTY,  /* a media exchange found no encoded SDU queued */
    S3BT_E_PCM_UNDERRUN, /* the encoder padded with silence: no PCM ready */
    S3BT_E_PCM_OVERRUN,  /* the feeder overwrote a PCM block not yet encoded */
    S3BT_E_COUNT
};

/* Always on, for the CPU budget (s3bt_codec_prefs_t.cpu_budget_permille):
 * cycles the library spends while connected, one counter per context and
 * each written only from it, so no lock: the stream task (PCM in, resampling,
 * volume, SBC), the E0 task, and the radio interrupt hooks (slot booking,
 * packet build, hop, E0 on demand, reply decoding, and the ROM frame
 * callbacks they wrap). Two cycle-counter reads and an add per section. */
#include "esp_cpu.h"
#include <stdint.h>
enum { S3BT_CPU_STREAM, S3BT_CPU_E0, S3BT_CPU_ISR, S3BT_CPU_COUNT };
extern uint32_t s3bt_cpu_cycles[S3BT_CPU_COUNT];
#define S3BT_CPU_START(v) uint32_t v = (uint32_t)esp_cpu_get_cycle_count()
#define S3BT_CPU_STOP(i, v) (s3bt_cpu_cycles[(i)] += (uint32_t)esp_cpu_get_cycle_count() - (v))
/* The radio hooks (S3BT_CPU_ISR) call into the ROM, which can call another
 * hook (a frame callback's re-booking goes through the arbiter hook): only
 * the outermost section counts, so nested hook cycles are not counted
 * twice. All hooks run in the controller interrupt on one core. */
extern uint32_t s3bt_isr_depth;
#define S3BT_ISR_START(v) uint32_t v = s3bt_isr_depth++ ? 0u : (uint32_t)esp_cpu_get_cycle_count()
#define S3BT_ISR_STOP(v)                                                                                     \
    do {                                                                                                     \
        if (!--s3bt_isr_depth) {                                                                             \
            const uint32_t c_ = (uint32_t)esp_cpu_get_cycle_count() - (v);                                   \
            s3bt_cpu_cycles[S3BT_CPU_ISR] += c_;                                                             \
        }                                                                                                    \
    } while (0)
/* A task section on the controller's core: the radio hooks that interrupt it
 * are already counted in S3BT_CPU_ISR, so their cycles are taken out (each
 * section's clock runs as cycles minus hook cycles). Without this a hook
 * landing inside an SBC frame or an E0 batch was counted twice. */
#if defined(ESP_PLATFORM) && defined(CONFIG_BT_CTRL_PINNED_TO_CORE)
extern volatile int8_t s3bt_ctrl_core; /* the controller's core (tasks.c, s3bt_controller_core) */
#endif
static inline uint32_t s3bt_task_now(void) {
    uint32_t cycles = (uint32_t)esp_cpu_get_cycle_count();
#if defined(ESP_PLATFORM) && defined(CONFIG_BT_CTRL_PINNED_TO_CORE)
    /* Interrupt work on a different core did not interrupt this task. */
    if (esp_cpu_get_core_id() != s3bt_ctrl_core)
        return cycles;
#endif
    return cycles - __atomic_load_n(&s3bt_cpu_cycles[S3BT_CPU_ISR], __ATOMIC_RELAXED);
}
#define S3BT_TASK_NOW() s3bt_task_now()
#define S3BT_CPU_TASK_START(v) uint32_t v = S3BT_TASK_NOW()
#define S3BT_CPU_TASK_STOP(i, v) (s3bt_cpu_cycles[(i)] += S3BT_TASK_NOW() - (v))

#if CONFIG_S3BT_DIAG
#include <stdint.h>
typedef struct {
    uint32_t cycles, count, max, min; /* min: 0 = none yet */
} s3bt_diag_timer_t;
extern s3bt_diag_timer_t s3bt_diag_timers[S3BT_T_COUNT];
extern uint32_t s3bt_diag_events[S3BT_E_COUNT];
static inline void s3bt_diag_time(unsigned i, uint32_t start) {
    uint32_t d = (uint32_t)esp_cpu_get_cycle_count() - start;
    s3bt_diag_timer_t *t = &s3bt_diag_timers[i];
    t->cycles += d;
    t->count++;
    if (d > t->max)
        t->max = d;
    if (!t->min || d < t->min)
        t->min = d;
}
#define S3BT_DIAG_START(v) uint32_t v = (uint32_t)esp_cpu_get_cycle_count()
#define S3BT_DIAG_STOP(i, v) s3bt_diag_time((i), (v))
static inline void s3bt_diag_time_task(unsigned i, uint32_t start) {
    uint32_t d = S3BT_TASK_NOW() - start;
    s3bt_diag_timer_t *t = &s3bt_diag_timers[i];
    t->cycles += d;
    t->count++;
    if (d > t->max)
        t->max = d;
    if (!t->min || d < t->min)
        t->min = d;
}
#define S3BT_DIAG_TASK_START(v) uint32_t v = S3BT_TASK_NOW()
#define S3BT_DIAG_TASK_STOP(i, v) s3bt_diag_time_task((i), (v))
#define S3BT_DIAG_EVENT(i) ((void)s3bt_diag_events[(i)]++)
void s3bt_diag_start(void);
void s3bt_radio_stats_print(void);
#else
#define S3BT_DIAG_START(v) ((void)0)
#define S3BT_DIAG_STOP(i, v) ((void)0)
#define S3BT_DIAG_TASK_START(v) ((void)0)
#define S3BT_DIAG_TASK_STOP(i, v) ((void)0)
#define S3BT_DIAG_EVENT(i) ((void)0)
#define s3bt_diag_start() ((void)0)
#endif
