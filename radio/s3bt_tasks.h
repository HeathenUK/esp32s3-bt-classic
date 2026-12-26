/* SPDX-License-Identifier: MIT */
/* Where the library's tasks run (Kconfig "Task placement", overridden by
 * s3bt_start_ex's s3bt_tasks_cfg_t; include/s3bt.h lists the constraints).
 * Resolved once, at start. */
#pragma once
#include "sdkconfig.h"
#include "s3bt.h"
#include <stdbool.h>
#include <stdint.h>

#ifndef CONFIG_S3BT_LMP_CORE
#define CONFIG_S3BT_LMP_CORE -1
#define CONFIG_S3BT_LMP_PRIO 6
#define CONFIG_S3BT_LMP_STACK 8192
#define CONFIG_S3BT_STREAMS_CORE 1
#define CONFIG_S3BT_STREAMS_PRIO 5
#define CONFIG_S3BT_STREAMS_STACK 4096
#define CONFIG_S3BT_RADIO_PRIO 3
#define CONFIG_S3BT_RADIO_STACK 4608
#define CONFIG_S3BT_DEVICES_PRIO 3
#define CONFIG_S3BT_DEVICES_STACK 8192
#endif

/* The controller start task allocates the interrupt hooks, and the device
 * manager hands link changes to that interrupt without a lock: both on the
 * controller's core, chosen at each power-on. */
typedef struct {
    int core; /* Core index or tskNO_AFFINITY. */
    unsigned prio;
    uint32_t stack; /* bytes */
} s3bt_place_t;

/* Resolves the placement: the Kconfig values with cfg's overrides (NULL: none). */
void s3bt_tasks_configure(const s3bt_tasks_cfg_t *cfg);

/* Runs fn(arg) on the "s3-classic" task (static internal stack, radio/player.c)
 * and waits for it: for work that must not run on a PSRAM stack. Calls are
 * serialised; from that task itself fn runs at once. False: no task. */
bool s3bt_run_internal(void (*fn)(void *), void *arg);

/* The resolved placement of a task (S3BT_TASK_*). */
const s3bt_place_t *s3bt_task_place(int task);

/* At a radio on, before the controller starts: asks s3bt_app_controller_core,
 * records the core (s3bt_controller_core) and places the controller's tasks
 * and those that follow it (AUTO) there. Returns the core. */
int s3bt_controller_core_choose(void);

/* The controller's core set (0 or 1), its tasks and those that follow it placed there. */
void s3bt_controller_core_set(int core);

/* A task made again on core (0, 1 or tskNO_AFFINITY) by s3bt_move_task (pinned: it
 * no longer follows the controller) or by following it (follows true). */
void s3bt_task_moved(int task, int core, bool follows);

/* Whether a task's core is AUTO: the controller's, followed at each radio on. */
bool s3bt_task_follows(int task);
