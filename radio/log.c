/* SPDX-License-Identifier: MIT */
/* Library log lines go to the application's sink (s3bt_set_log), or to
 * stdout without one. Task context only, never from the radio interrupt. */
#include "s3bt.h"
#include <stdarg.h>
#include <stdio.h>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif

static void (*sink)(const char *line, void *ctx);
static void *sink_ctx;

static bool (*internal_ask)(size_t n);
void s3bt_set_internal_ask(bool (*fn)(size_t n)) {
    internal_ask = fn;
}
bool s3bt_internal_may_take(size_t n) {
    if (internal_ask)
        return internal_ask(n);
#ifdef ESP_PLATFORM
    return heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) >= n;
#else
    return true;
#endif
}

void s3bt_set_log(void (*fn)(const char *line, void *ctx), void *ctx) {
    sink_ctx = ctx;
    sink = fn;
}

void s3bt_logf(const char *fmt, ...) {
    char line[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    void (*fn)(const char *, void *) = sink;
    if (fn)
        fn(line, sink_ctx);
    else
        fputs(line, stdout);
}
