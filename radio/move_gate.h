/* SPDX-License-Identifier: MIT */
/* Task moves (s3bt_move_task): the decisions, apart from FreeRTOS so the host
 * can test them (test/move_gate_test.c).
 *
 * A movable task (lmp, br-streams) has a gate where it waits between packets.
 * s3bt_move_task records the wanted core and wakes the task; at its gate the
 * task makes its replacement on that core (the replacement's handle is
 * published as the task's own), then suspends itself. The replacement frees
 * the old one at one of its own gates, once no notifier can still hold the
 * old handle: a tick or more after the swap (an interrupt that read the old
 * handle has long finished) and with no task-context notifier inside its
 * read-and-notify (a count). Until then no further move is made. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum {
    S3BT_MG_NONE = -2, /* no move asked */
    S3BT_MG_ANY = 2,   /* either core (no affinity) */
};

/* s3bt_move_task's core argument (0, 1, -1 for either) as a placement
 * (0, 1, S3BT_MG_ANY); S3BT_MG_NONE for another value. */
static inline int s3bt_mg_core(int arg) {
    return arg == 0 || arg == 1 ? arg : arg == -1 ? S3BT_MG_ANY : S3BT_MG_NONE;
}

/* What s3bt_move_task does: REFUSE (it returns false: the radio off, a
 * wrong core, the task there with no move pending, or already asked to go
 * there), ASK (want recorded, the task woken) or CANCEL (a pending move
 * dropped: the task is where it is asked to be). on: the core it runs on. */
enum { S3BT_MG_REFUSE, S3BT_MG_ASK, S3BT_MG_CANCEL };
static inline int s3bt_mg_accept(bool radio_on, int on, int pending, int want) {
    if (!radio_on || want == S3BT_MG_NONE || want == pending)
        return S3BT_MG_REFUSE;
    if (want == on)
        return pending == S3BT_MG_NONE ? S3BT_MG_REFUSE : S3BT_MG_CANCEL;
    return S3BT_MG_ASK;
}

enum { S3BT_MG_FREE = 1, S3BT_MG_MOVE = 2, S3BT_MG_DROP = 4 };

/* At a gate: whether to free the task this one replaced (FREE), to move now
 * (MOVE), or to drop a want for the core it is on (DROP). retired: an old
 * task not yet freed; ticks: since the swap; users: task-context notifiers
 * inside their read-and-notify. A move waits while an old task is held. */
static inline unsigned s3bt_mg_gate(int want, int on, bool retired, uint32_t ticks, uint32_t users) {
    unsigned r = 0;
    if (retired && ticks >= 2 && !users) {
        r |= S3BT_MG_FREE;
        retired = false;
    }
    if (want == S3BT_MG_NONE)
        return r;
    if (want == on)
        return r | S3BT_MG_DROP;
    if (!retired)
        r |= S3BT_MG_MOVE;
    return r;
}
