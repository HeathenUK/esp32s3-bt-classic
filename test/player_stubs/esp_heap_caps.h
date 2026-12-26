/* SPDX-License-Identifier: MIT */
#pragma once
#include <stdlib.h>
#include <string.h>
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define MALLOC_CAP_INTERNAL 4
static inline void *heap_caps_calloc(size_t n, size_t size, unsigned caps) {
    (void)caps;
    return calloc(n, size);
}
static inline void *heap_caps_aligned_calloc(size_t align, size_t n, size_t size, unsigned caps) {
    (void)caps;
    void *p = aligned_alloc(align, (n * size + align - 1) / align * align);
    if (p)
        memset(p, 0, n * size);
    return p;
}
static inline void heap_caps_free(void *p) {
    free(p);
}
static inline void *heap_caps_malloc(size_t size, unsigned caps) {
    (void)caps;
    return malloc(size);
}
