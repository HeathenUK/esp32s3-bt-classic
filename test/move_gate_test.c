/* SPDX-License-Identifier: MIT */
/* Task moves (radio/move_gate.h): s3bt_move_task's answer and the gate's
 * decisions, including a simulated move sequence of lmp. */
#include "move_gate.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    /* core arguments */
    assert(s3bt_mg_core(0) == 0 && s3bt_mg_core(1) == 1 && s3bt_mg_core(-1) == S3BT_MG_ANY);
    assert(s3bt_mg_core(2) == S3BT_MG_NONE && s3bt_mg_core(-2) == S3BT_MG_NONE);
    /* s3bt_move_task: radio off, invalid, already there, already asked, cancel, ask */
    assert(s3bt_mg_accept(false, 1, S3BT_MG_NONE, 0) == S3BT_MG_REFUSE);
    assert(s3bt_mg_accept(true, 1, S3BT_MG_NONE, S3BT_MG_NONE) == S3BT_MG_REFUSE);
    assert(s3bt_mg_accept(true, 1, S3BT_MG_NONE, 1) == S3BT_MG_REFUSE);
    assert(s3bt_mg_accept(true, 1, 0, 0) == S3BT_MG_REFUSE);
    assert(s3bt_mg_accept(true, 1, 0, 1) == S3BT_MG_CANCEL);
    assert(s3bt_mg_accept(true, 1, S3BT_MG_NONE, 0) == S3BT_MG_ASK);
    assert(s3bt_mg_accept(true, 1, 0, S3BT_MG_ANY) == S3BT_MG_ASK);
    assert(s3bt_mg_accept(true, S3BT_MG_ANY, S3BT_MG_NONE, 1) == S3BT_MG_ASK);
    /* the gate: nothing, move, drop */
    assert(s3bt_mg_gate(S3BT_MG_NONE, 1, false, 0, 0) == 0);
    assert(s3bt_mg_gate(0, 1, false, 0, 0) == S3BT_MG_MOVE);
    assert(s3bt_mg_gate(1, 1, false, 0, 0) == S3BT_MG_DROP);
    /* an old task held: freed only a tick or more after the swap and with no notifier inside */
    assert(s3bt_mg_gate(S3BT_MG_NONE, 0, true, 0, 0) == 0);
    assert(s3bt_mg_gate(S3BT_MG_NONE, 0, true, 1, 0) == 0);
    assert(s3bt_mg_gate(S3BT_MG_NONE, 0, true, 2, 1) == 0);
    assert(s3bt_mg_gate(S3BT_MG_NONE, 0, true, 2, 0) == S3BT_MG_FREE);
    /* a further move waits while the old task is held, and goes with its freeing */
    assert(s3bt_mg_gate(1, 0, true, 1, 0) == 0);
    assert(s3bt_mg_gate(1, 0, true, 5, 0) == (S3BT_MG_FREE | S3BT_MG_MOVE));
    assert(s3bt_mg_gate(0, 0, true, 5, 0) == (S3BT_MG_FREE | S3BT_MG_DROP));

    /* A sequence: lmp on 1, asked to 0 then back to 1 before the first move is freed. Gates every tick. */
    int on = 1, want = S3BT_MG_NONE, moves = 0, frees = 0;
    int retired = 0;
    unsigned swapped = 0;
    assert(s3bt_mg_accept(true, on, want, 0) == S3BT_MG_ASK);
    want = 0;
    for (unsigned tick = 0; tick < 10; tick++) {
        if (tick == 1) {
            assert(s3bt_mg_accept(true, on, want, 1) == S3BT_MG_ASK); /* on is 0 now */
            want = 1;
        }
        unsigned g = s3bt_mg_gate(want, on, retired, tick - swapped, 0);
        if (g & S3BT_MG_FREE)
            retired = 0, frees++;
        if (g & S3BT_MG_DROP)
            want = S3BT_MG_NONE;
        if (g & S3BT_MG_MOVE)
            on = want, want = S3BT_MG_NONE, retired = 1, swapped = tick, moves++;
    }
    assert(on == 1 && moves == 2 && frees == 2 && want == S3BT_MG_NONE && !retired);
    printf("Task move gate passed\n");
    return 0;
}
