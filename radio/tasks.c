/* SPDX-License-Identifier: MIT */
/* Task placement: the Kconfig values ("Task placement") with s3bt_start_ex's
 * overrides, checked against each task's constraints (include/s3bt.h). */
#include "s3bt_tasks.h"
#include "s3bt.h"
#include "s3bt_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <stddef.h>

/* S3BT_TASK_STORE is reserved for source compatibility. Store callbacks run
 * on the caller's stack or on the radio task. */
enum { worker_count = S3BT_TASK_DEVICES + 1 };

static const struct {
    const char *name;
    int core, prio, stack, min_stack;
    bool controller_core; /* must run on the controller's core (s3bt_controller_core) */
} kconfig[worker_count] = {
    [S3BT_TASK_LMP] = {"lmp", CONFIG_S3BT_LMP_CORE, CONFIG_S3BT_LMP_PRIO, CONFIG_S3BT_LMP_STACK, 4096, false},
    [S3BT_TASK_STREAMS] = {"br-streams", CONFIG_S3BT_STREAMS_CORE, CONFIG_S3BT_STREAMS_PRIO,
                           CONFIG_S3BT_STREAMS_STACK, 2048, false},
    [S3BT_TASK_RADIO] = {"s3-classic", -1, CONFIG_S3BT_RADIO_PRIO, CONFIG_S3BT_RADIO_STACK, 3072, true},
    [S3BT_TASK_DEVICES] = {"br-devices", -1, CONFIG_S3BT_DEVICES_PRIO, CONFIG_S3BT_DEVICES_STACK, 4096, true},
};

static s3bt_place_t places[worker_count];
static bool follows[worker_count]; /* AUTO: the controller's core, at each radio on */
static bool resolved;

/* The controller's core (s3bt_diag.h reads it in the task clocks). */
volatile int8_t s3bt_ctrl_core = CONFIG_BT_CTRL_PINNED_TO_CORE;
int s3bt_controller_core(void) {
    return s3bt_ctrl_core;
}

__attribute__((weak)) int s3bt_app_controller_core(void) {
    return CONFIG_BT_CTRL_PINNED_TO_CORE;
}

void s3bt_tasks_configure(const s3bt_tasks_cfg_t *cfg) {
    const s3bt_task_cfg_t *over[worker_count] = {cfg ? &cfg->lmp : NULL, cfg ? &cfg->streams : NULL,
                                                 cfg ? &cfg->radio : NULL, cfg ? &cfg->devices : NULL};
    for (int t = 0; t < worker_count; t++) {
        const s3bt_task_cfg_t *c = over[t];
        int core = kconfig[t].core;
        unsigned prio = (unsigned)kconfig[t].prio;
        uint32_t stack = (uint32_t)kconfig[t].stack;
        if (c && c->core) {
            if (c->core == S3BT_CORE_AUTO)
                core = -1;
            else if (c->core == S3BT_CORE(0) || c->core == S3BT_CORE(1))
                core = c->core - 1;
            else if (c->core == S3BT_CORE_ANY)
                core = 2;
            else
                s3bt_logf("[bt] task %s: core value %d ignored\n", kconfig[t].name, c->core);
        }
        follows[t] = core < 0;
        if (core < 0)
            core = s3bt_ctrl_core;
        /* 2: no affinity (lmp, br-streams only): the scheduler's choice at each wake */
        if (core == 2)
            core = kconfig[t].controller_core ? s3bt_ctrl_core : (int)tskNO_AFFINITY;
        if (kconfig[t].controller_core && core != s3bt_ctrl_core) {
            s3bt_logf("[bt] task %s must run on the controller's core %d, not %d\n", kconfig[t].name,
                      (int)s3bt_ctrl_core, core);
            core = s3bt_ctrl_core;
        }
        if (c && c->prio) {
            if (c->prio <= 24)
                prio = c->prio;
            else
                s3bt_logf("[bt] task %s: priority %u ignored (1..24)\n", kconfig[t].name, c->prio);
        }
        if (c && c->stack) {
            if (c->stack >= kconfig[t].min_stack)
                stack = c->stack;
            else
                s3bt_logf("[bt] task %s: stack %u ignored (at least %d)\n", kconfig[t].name, c->stack,
                          kconfig[t].min_stack);
        }
        places[t] = (s3bt_place_t){.core = core, .prio = prio, .stack = stack};
    }
    resolved = true;
}

const s3bt_place_t *s3bt_task_place(int task) {
    if (!resolved)
        s3bt_tasks_configure(NULL);
    return &places[task];
}

void s3bt_controller_core_set(int core) {
    if (!resolved)
        s3bt_tasks_configure(NULL);
    if (core != s3bt_ctrl_core)
        s3bt_logf("[bt] controller on core %d (was %d)\n", core, (int)s3bt_ctrl_core);
    s3bt_ctrl_core = (int8_t)core;
    for (int t = 0; t < worker_count; t++)
        if (kconfig[t].controller_core || follows[t])
            places[t].core = core;
}

int s3bt_controller_core_choose(void) {
    int core = s3bt_app_controller_core();
    if (core != 0 && core != 1) {
        s3bt_logf("[bt] controller core %d ignored (0 or 1)\n", core);
        core = CONFIG_BT_CTRL_PINNED_TO_CORE;
    }
    s3bt_controller_core_set(core);
    return core;
}

void s3bt_task_moved(int task, int core, bool follow) {
    places[task].core = core;
    follows[task] = follow;
}

bool s3bt_task_follows(int task) {
    if (!resolved)
        s3bt_tasks_configure(NULL);
    return follows[task];
}
