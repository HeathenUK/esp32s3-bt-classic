/* SPDX-License-Identifier: MIT */
/* Remembered devices and link keys go through the application's storage
 * (s3bt_set_store): the library has no opinion on where they live (NVS, a
 * file on SD, a host's own settings). Link keys are secrets: never logged.
 *
 * A store flagged internal_stack (e.g. NVS, which freezes the flash cache:
 * IDF asserts if the calling task's stack is in PSRAM) is called on the
 * "s3-classic" task (static internal stack, created at start) whenever the
 * caller's stack is in PSRAM: nothing is allocated at run time. */
#include "s3bt_tasks.h"
#include "bt_store.h"
#include "s3bt_log.h"
#include "s3bt.h"
#include "esp_cpu.h"
#include "esp_memory_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include <stdbool.h>
#include <stdio.h>

static s3bt_store_t store;
static bool have_store;

bool s3bt_store_available(void) {
    return have_store;
}

void s3bt_set_store(const s3bt_store_t *s) {
    have_store = s && s->load && s->save;
    if (have_store)
        store = *s;
}

void s3bt_store_init(void) {
    if (!have_store)
        s3bt_logf("[bt] no storage given (s3bt_set_store): devices are remembered until reset only\n");
}

typedef struct {
    const char *key;
    uint8_t *buf;
    size_t cap, *len;
    bool write;
    int result;
} job_t;

static void run(job_t *job) {
    job->result = job->write ? store.save(store.ctx, job->key, job->buf, job->cap)
                             : store.load(store.ctx, job->key, job->buf, job->cap, job->len);
}

static void run_job(void *arg) {
    run(arg);
}

static int call_store(job_t *job) {
    if (!have_store)
        return -1;
    if (!store.internal_stack || !esp_ptr_external_ram((const void *)esp_cpu_get_sp())) {
        run(job);
        return job->result;
    }
    job->result = -1;
    if (!s3bt_run_internal(run_job, job))
        return -1;
    return job->result;
}

int s3bt_store_ckv_get(void *ctx, const char *key, uint8_t *buf, size_t cap, size_t *len) {
    (void)ctx;
    job_t job = {.key = key, .buf = buf, .cap = cap, .len = len};
    return call_store(&job);
}

int s3bt_store_ckv_set(void *ctx, const char *key, const uint8_t *buf, size_t len) {
    (void)ctx;
    job_t job = {.key = key, .buf = (uint8_t *)buf, .cap = len, .write = true};
    int r = call_store(&job);
    if (have_store)
        s3bt_logf("[bt] %s %s\n", key, r == 0 ? "saved" : "NOT saved");
    return r;
}
