/* SPDX-License-Identifier: MIT */
/* isr_stack.S: the radio interrupt's handlers on the library's own stack (CONFIG_S3BT_ISR_OWN_STACK).
 *
 * void s3bt_isr_hop(s3bt_isr_hop_t *hop): hop = {fn, arg, top}. Called by the interrupt dispatcher as the
 * registered handler; it points its own a1 at hop->top and calls fn(arg) with call4, so fn and all it calls
 * (and any higher-level interrupt nesting meanwhile) use the library's stack. Windowed ABI: with a1 changed,
 * a spill of the dispatcher's frame goes to the 16 bytes under hop->top (reserved by fn's frame for its
 * caller's caller) and the underflow at this function's retw reads it back from the same place, so a1 is
 * left pointing there until retw; this frame's own registers live only in a0-a3. */
#include "sdkconfig.h"
#if CONFIG_S3BT_ISR_OWN_STACK && defined(__XTENSA__)
    .section .iram1.s3bt_isr_hop, "ax"
    .global s3bt_isr_hop
    .type   s3bt_isr_hop, @function
    .align  4
s3bt_isr_hop:
    entry   a1, 16
    l32i    a3, a2, 0               /* fn */
    l32i    a6, a2, 4               /* arg: the callee's a2 */
    l32i    a1, a2, 8               /* the library's stack */
    callx4  a3
    retw
    .size   s3bt_isr_hop, . - s3bt_isr_hop
#endif
