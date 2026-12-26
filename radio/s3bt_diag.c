/* SPDX-License-Identifier: MIT */
/* The diagnostics printer (Kconfig S3BT_DIAG). One line a period:
 *   [s3bt] 5.0 s sbc 862x 4.1k/9.0k 1.5% | e0 431x ... | isr ... | late 0 ...
 * Each timed stage: calls in the period, minimum/average/maximum cycles a call and
 * share of one core (cycles over period x CPU clock). Task stages include any
 * interrupt that preempted them. */
#include "sdkconfig.h"
#if CONFIG_S3BT_DIAG
#include "s3bt_diag.h"
#include "s3bt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

s3bt_diag_timer_t s3bt_diag_timers[S3BT_T_COUNT];
uint32_t s3bt_diag_events[S3BT_E_COUNT];

static const char *const timer_names[S3BT_T_COUNT] = {"sbc",     "e0 prep", "e0 isr", "isr prog",
                                                      "isr arb", "tx end",  "rx end"};
static const char *const event_names[S3BT_E_COUNT] = {"late", "refused", "media-empty", "pcm-under",
                                                      "pcm-over"};

static void diag_task(void *arg) {
    (void)arg;
    s3bt_diag_timer_t last[S3BT_T_COUNT] = {0};
    uint32_t last_events[S3BT_E_COUNT] = {0};
    const uint64_t budget = (uint64_t)CONFIG_S3BT_DIAG_PERIOD_MS * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000u;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CONFIG_S3BT_DIAG_PERIOD_MS));
        char line[560];
        int n = snprintf(line, sizeof line, "[s3bt] %u ms", (unsigned)CONFIG_S3BT_DIAG_PERIOD_MS);
        for (unsigned i = 0; i < S3BT_T_COUNT && n < (int)sizeof line; i++) {
            s3bt_diag_timer_t now = s3bt_diag_timers[i];
            s3bt_diag_timers[i].max = 0;
            s3bt_diag_timers[i].min = 0;
            uint32_t calls = now.count - last[i].count, cycles = now.cycles - last[i].cycles;
            last[i] = now;
            if (!calls)
                continue;
            unsigned tenths = (unsigned)((uint64_t)cycles * 1000u / budget);
            n += snprintf(line + n, sizeof line - n, " | %s %lux %lu/%lu/%lu cyc %u.%u%%", timer_names[i],
                          (unsigned long)calls, (unsigned long)now.min, (unsigned long)(cycles / calls),
                          (unsigned long)now.max, tenths / 10, tenths % 10);
        }
        for (unsigned i = 0; i < S3BT_E_COUNT && n < (int)sizeof line; i++) {
            uint32_t now = s3bt_diag_events[i];
            n += snprintf(line + n, sizeof line - n, "%s%s %lu", i ? " " : " | ", event_names[i],
                          (unsigned long)(now - last_events[i]));
            last_events[i] = now;
        }
        extern uint32_t s3bt_starved_windows;
        static uint32_t last_starved;
        uint32_t starved = s3bt_starved_windows;
        if (n < (int)sizeof line)
            snprintf(line + n, sizeof line - n, " starved %lu", (unsigned long)(starved - last_starved));
        last_starved = starved;
        puts(line);
    }
}

void s3bt_diag_start(void) {
    static bool started;
    if (started)
        return;
    started = true;
    /* Print from the core the radio does not use, at low priority. */
    xTaskCreatePinnedToCore(diag_task, "s3bt-diag", 3072, NULL, 1, NULL, s3bt_controller_core() ? 0 : 1);
}
#endif
