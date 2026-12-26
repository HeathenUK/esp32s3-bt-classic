/* SPDX-License-Identifier: MIT */
#pragma once
#include "s3bt.h"
/* Creates the event queue and the "s3bt-events" task (once). */
void s3bt_events_start(void);
/* Queues an event for the app's callback, without blocking. Task context. */
void s3bt_emit(const s3bt_event_t *event);
/* Wire-order (LAP first) address to display order. */
void s3bt_addr_from_wire(s3bt_addr_t *out, const uint8_t wire[6]);
