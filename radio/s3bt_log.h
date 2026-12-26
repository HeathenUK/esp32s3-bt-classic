/* SPDX-License-Identifier: MIT */
/* The library log (log.c): to the application's sink, or stdout. */
#pragma once
void s3bt_logf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
