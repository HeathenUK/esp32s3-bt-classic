/* SPDX-License-Identifier: MIT */
#include "s3bt_mem.h"
#include "devices.h"
#if CONFIG_S3BT_DIAG
#include "s3bt_diag.h"
#endif
#include "events.h"
#include "bt_store.h"
#include "identity_policy.h"
#include "s3bt_log.h"
#include "peer_codec.h"
#include <stddef.h>
#include "esp_attr.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "s3bt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { max_saved = 8, max_found = 16 };
static S3BT_BSS_LINK s3bt_peer_t saved[max_saved], found[max_found], target;
static unsigned ns, nf;
static int preferred = -1;
static bool enabled, targeting, searched, stop_failed;
static int last_error;
static char busy;
static S3BT_BSS_LINK char saved_names[max_saved][32], target_name[32];
/* Names returned by remote name requests. */
static S3BT_BSS_LINK char found_names[max_found][32];
static bool found_name_complete[max_found];
static StaticSemaphore_t lock_storage;
static SemaphoreHandle_t lock;
static QueueHandle_t requests;
static S3BT_BSS_LINK uint8_t request_storage[sizeof(s3bt_action_t)];
static StaticQueue_t request_queue;
/* The top CoD byte is outside the 24-bit class and records a selected
 * address whose authentication has not completed yet. Older rows are bonds. */
#define UNPAIRED (1u << 24)
bool s3bt_devices_has_key(const s3bt_peer_t *peer) {
    return !(peer->device_class & UNPAIRED);
}

static bool audio_class(const s3bt_peer_t *p) {
    return ((p->device_class >> 8) & 31) == 4 || (p->device_class & (1u << 18));
}

static int index_of(const s3bt_peer_t *list, unsigned count, const s3bt_peer_t *p) {
    for (unsigned i = 0; i < count; ++i)
        if (!memcmp(list[i].address, p->address, 6))
            return i;
    return -1;
}

static void label(const s3bt_peer_t *p, char *out, int cap) {
    if (!out || cap <= 0)
        return;
    const uint8_t *a = p->address;
    int slot = index_of(saved, ns, p);
    if (slot >= 0 && saved_names[slot][0])
        snprintf(out, cap, "%s", saved_names[slot]);
    else if (targeting && !memcmp(a, target.address, 6) && target_name[0])
        snprintf(out, cap, "%s", target_name);
    else
        snprintf(out, cap, "%02X:%02X:%02X:%02X:%02X:%02X", a[5], a[4], a[3], a[2], a[1], a[0]);
}

/* The saved list persists as format 2 (peer_codec.h: portable, checksummed,
 * validated on read) under "s3peers2". The old format 1 (the raw struct
 * below, key "s3peers") is still read, and with S3BT_STORE_LEGACY_COPY also
 * written, so firmware that knows only format 1 keeps its devices. */
#define STORE_KEY "s3peers2"
#define LEGACY_KEY "s3peers"
/* Format 1 is frozen: it is the raw struct below, as older firmware wrote it.
 * Never change s3bt_peer_t's layout or this struct; extend format 2 instead
 * (peer_codec.c: a new version number, still reading the old ones). */
_Static_assert(sizeof(s3bt_peer_t) == 28 && offsetof(s3bt_peer_t, device_class) == 24, "format 1 row layout");
_Static_assert(UNPAIRED == PEER_UNPAIRED, "unpaired flag");
static S3BT_BSS_LINK peer_row_t rows[max_saved];
static S3BT_BSS_LINK uint8_t
    blob[PEER_ENCODED_MAX > 4 + max_saved * 60 ? PEER_ENCODED_MAX : 4 + max_saved * 60];
#if CONFIG_S3BT_STORE_LEGACY_COPY
static size_t encode_v1(unsigned count, int pref) {
    struct {
        uint8_t version, count, preferred_row, reserved;
        struct {
            s3bt_peer_t peer;
            char name[32];
        } rows[max_saved];
    } *v1 = (void *)blob;
    memset(blob, 0, sizeof blob);
    v1->version = 1;
    v1->count = count;
    v1->preferred_row = pref + 1;
    for (unsigned j = 0; j < count; ++j) {
        memcpy(v1->rows[j].peer.address, rows[j].address, 6);
        memcpy(v1->rows[j].peer.key, rows[j].key, 16);
        v1->rows[j].peer.device_class = rows[j].device_class;
        memcpy(v1->rows[j].name, rows[j].name, sizeof rows[j].name);
    }
    return 4 + count * sizeof(v1->rows[0]);
}
#endif
bool s3bt_devices_found_name(const uint8_t address[6], const char *name, bool complete) {
    if (!lock || !name || !name[0])
        return false;
    s3bt_peer_t p = {0};
    memcpy(p.address, address, 6);
    xSemaphoreTake(lock, portMAX_DELAY);
    int i = index_of(found, nf, &p);
    bool changed = i >= 0 && (!found_names[i][0] || complete) &&
                   strncmp(found_names[i], name, sizeof found_names[i] - 1);
    if (i >= 0 && (changed || complete)) {
        snprintf(found_names[i], sizeof found_names[i], "%s", name);
        found_name_complete[i] |= complete;
        p = found[i];
    }
    xSemaphoreGive(lock);
    if (changed) {
        s3bt_event_t e = {.type = S3BT_EVT_FOUND_NAME};
        e.found.index = i;
        s3bt_addr_from_wire(&e.found.addr, p.address);
        e.found.device_class = p.device_class & 0xffffff;
        e.found.audio = audio_class(&p);
        s3bt_emit(&e);
    }
    return changed;
}
bool s3bt_devices_unnamed(unsigned *cursor, s3bt_peer_t *peer) {
    bool got = false;
    xSemaphoreTake(lock, portMAX_DELAY);
    /* Visit audio first without changing the scan indices the app holds.
     * A shortened EIR label is useful while the full name is pending. */
    while (*cursor < 2 * nf) {
        unsigned pos = (*cursor)++;
        unsigned i = pos < nf ? pos : pos - nf;
        if (audio_class(found + i) != (pos < nf) || found_name_complete[i])
            continue;
        int slot = index_of(saved, ns, found + i);
        if (slot >= 0 && saved_names[slot][0])
            continue;
        *peer = found[i];
        got = true;
        break;
    }
    xSemaphoreGive(lock);
    return got;
}
void s3bt_devices_named(const char *name) {
    xSemaphoreTake(lock, portMAX_DELAY);
    if (targeting)
        snprintf(target_name, sizeof(target_name), "%.31s", name);
    xSemaphoreGive(lock);
}

/* Only the device manager writes the saved list. */
static int replace(const s3bt_peer_t *list, unsigned count, const s3bt_peer_t *audio_peer) {
    int next_preferred = audio_peer ? index_of(list, count, audio_peer) : -1;
    xSemaphoreTake(lock, portMAX_DELAY);
    for (unsigned j = 0; j < count; ++j) {
        memset(&rows[j], 0, sizeof rows[j]);
        memcpy(rows[j].address, list[j].address, 6);
        memcpy(rows[j].key, list[j].key, 16);
        rows[j].device_class = list[j].device_class;
        int i = index_of(saved, ns, list + j);
        const char *name = i >= 0 ? saved_names[i] : "";
        if (targeting && target_name[0] && !memcmp(list[j].address, target.address, 6))
            name = target_name;
        else if (i < 0) {
            int scan = index_of(found, nf, list + j);
            if (scan >= 0 && found_name_complete[scan])
                name = found_names[scan];
        }
        snprintf(rows[j].name, sizeof(rows[j].name), "%s", name);
    }
    xSemaphoreGive(lock);
    /* In RAM-only mode there is no commit step. A configured store that
     * fails must report the error and keep the previous list. */
    if (s3bt_store_available()) {
        size_t bytes = s3bt_peer_encode(rows, count, next_preferred, blob, sizeof blob);
        if (!bytes || s3bt_store_ckv_set(NULL, STORE_KEY, blob, bytes)) {
            memset(blob, 0, sizeof blob);
            memset(rows, 0, sizeof rows);
            return ESP_FAIL;
        }
#if CONFIG_S3BT_STORE_LEGACY_COPY
        s3bt_store_ckv_set(NULL, LEGACY_KEY, blob, encode_v1(count, next_preferred));
#endif
        memset(blob, 0, sizeof blob); /* it held link keys */
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    for (unsigned j = 0; j < count; ++j) {
        saved[j] = list[j];
        memcpy(saved_names[j], rows[j].name, sizeof(saved_names[j]));
    }
    memset(rows, 0, sizeof rows);
    preferred = next_preferred;
    ns = count;
    xSemaphoreGive(lock);
    return ESP_OK;
}

int s3bt_devices_save(const s3bt_peer_t *peer) {
    s3bt_peer_t next[max_saved];
    int i = index_of(saved, ns, peer);
    if (i < 0 && ns == max_saved)
        return ESP_ERR_NO_MEM;
    next[0] = *peer;
    unsigned n = 1;
    for (unsigned j = 0; j < ns; ++j)
        if ((int)j != i)
            next[n++] = saved[j];
    return replace(next, n, preferred >= 0 ? &saved[preferred] : NULL);
}

void s3bt_devices_prefer_audio(const s3bt_peer_t *peer) {
    int row = index_of(saved, ns, peer);
    if (row >= 0 && row != preferred)
        replace(saved, ns, peer);
}

int s3bt_devices_remember(const s3bt_peer_t *peer) {
    if (index_of(saved, ns, peer) >= 0)
        return 0;
    s3bt_peer_t recent = *peer;
    recent.device_class |= UNPAIRED;
    memset(recent.key, 0, sizeof(recent.key));
    return s3bt_devices_save(&recent);
}

int s3bt_devices_forget(const s3bt_peer_t *peer) {
    s3bt_peer_t next[max_saved];
    unsigned n = 0;
    for (unsigned i = 0; i < ns; ++i)
        if (memcmp(saved[i].address, peer->address, 6))
            next[n++] = saved[i];
    return replace(next, n, preferred >= 0 ? &saved[preferred] : NULL);
}

/* Select once while the radio is off. No device addresses or keys in this
 * marker. Old, unmarked bonds were made under the nearest-LAP policy. */
static bool stable_identity;
static volatile bool saved_loaded;
bool s3bt_devices_stable_identity(void) {
    return stable_identity;
}
void s3bt_devices_init(bool on) {
    /* An off request queued during startup could otherwise be reported
     * complete by the startup path before the controller was stopped. */
    busy = on ? '+' : 0;
    requests = xQueueCreateStatic(1, sizeof(s3bt_action_t), request_storage, &request_queue);
    lock = xSemaphoreCreateMutexStatic(&lock_storage);
    configASSERT(requests && lock);
    s3bt_store_init();
    size_t bytes = 0;
    int count = -1, pref = -1, format = 0;
    const char *keys[] = {STORE_KEY, LEGACY_KEY};
    for (unsigned k = 0; s3bt_store_available() && k < 2 && count < 0; k++) {
        if (s3bt_store_ckv_get(NULL, keys[k], blob, sizeof blob, &bytes))
            continue;
        count = s3bt_peer_decode(blob, bytes, rows, max_saved, &pref, &format);
        if (count < 0)
            s3bt_logf("[bt] stored device list \"%s\" is invalid: ignored\n", keys[k]);
    }
    for (int j = 0; j < count; ++j) {
        memcpy(saved[j].address, rows[j].address, 6);
        memcpy(saved[j].key, rows[j].key, 16);
        saved[j].device_class = rows[j].device_class;
        memcpy(saved_names[j], rows[j].name, sizeof(saved_names[j]));
    }
    if (count > 0) {
        ns = count;
        preferred = pref;
    }
    memset(blob, 0, sizeof blob);
    memset(rows, 0, sizeof rows);
    bool bonded = false;
    for (unsigned i = 0; i < ns; ++i)
        bonded |= s3bt_devices_has_key(&saved[i]);
    stable_identity = s3bt_select_identity(bonded);
    __atomic_store_n(&saved_loaded, true, __ATOMIC_RELEASE);
}

/* Suppress automatic paging without changing the saved device list. */
static volatile bool no_autoconnect;
bool s3bt_devices_first(s3bt_peer_t *peer) {
    if (!ns || no_autoconnect)
        return false;
    *peer = saved[preferred >= 0 ? preferred : 0];
    return true;
}

bool s3bt_devices_found(const s3bt_peer_t *p) {
    xSemaphoreTake(lock, portMAX_DELAY);
    int index = -1;
    if (nf < max_found && index_of(found, nf, p) < 0) {
        index = nf;
        found_names[nf][0] = 0;
        found_name_complete[nf] = false;
        found[nf++] = *p;
    }
    xSemaphoreGive(lock);
    if (index >= 0) {
        s3bt_event_t e = {.type = S3BT_EVT_SCAN_RESULT};
        e.found.index = index;
        s3bt_addr_from_wire(&e.found.addr, p->address);
        e.found.device_class = p->device_class & 0xffffff;
        e.found.audio = audio_class(p);
        s3bt_emit(&e);
        return e.found.audio;
    }
    return false;
}

void s3bt_devices_target(const s3bt_peer_t *p) {
    xSemaphoreTake(lock, portMAX_DELAY);
    targeting = p != NULL;
    target_name[0] = 0;
    if (p)
        target = *p;
    xSemaphoreGive(lock);
    if (p) {
        s3bt_event_t e = {.type = S3BT_EVT_CONNECTING};
        s3bt_addr_from_wire(&e.peer.addr, p->address);
        s3bt_emit(&e);
    }
}

void s3bt_devices_stop_failed(void) {
    xSemaphoreTake(lock, portMAX_DELAY);
    enabled = true;
    stop_failed = true;
    xSemaphoreGive(lock);
    s3bt_devices_done(ESP_FAIL);
}

void s3bt_devices_power(bool on) {
    xSemaphoreTake(lock, portMAX_DELAY);
    enabled = on;
    stop_failed = false;
    xSemaphoreGive(lock);
    s3bt_event_t e = {.type = S3BT_EVT_POWER, .power = on};
    s3bt_emit(&e);
}

static bool enqueue(char op, int arg, const s3bt_peer_t *address) {
    if (!lock)
        return false;
    s3bt_action_t request = {.op = op};
    xSemaphoreTake(lock, portMAX_DELAY);
    if (stop_failed && op != '-') {
        xSemaphoreGive(lock);
        return false;
    }
    /* Repeated power requests succeed even while the transition is in progress. */
    if ((op == '+' || op == '-') && (busy ? busy == op : (op == '+') == enabled)) {
        xSemaphoreGive(lock);
        return true;
    }
    bool ok = !busy && ((op == '+') != enabled);
    /* Both entry points must reuse an existing row (including its link
     * key), even when there is no room for another device. */
    if (op == 'C' && !address && (unsigned)arg < nf)
        address = found + arg;
    if (address) {
        request.peer = *address;
        int i = index_of(saved, ns, address);
        if (i >= 0) {
            request.op = 'K';
            request.peer = saved[i];
        } else
            ok &= ns < max_saved;
    } else if (op == 'K' || op == 'G') {
        ok &= (unsigned)arg < ns;
        if (ok)
            request.peer = saved[arg];
    } else if (op != 's' && op != 'X' && op != '+' && op != '-')
        ok = false;
    if ((op == 's' || op == 'C' || op == 'K') && s3bt_link_state() >= 2)
        ok = false;
    if (ok) {
        if (op == 's') {
            nf = 0;
            searched = true;
        }
        busy = op;
        ok = xQueueSend(requests, &request, 0) == pdTRUE;
        if (!ok)
            busy = 0;
    }
    xSemaphoreGive(lock);
    return ok;
}

bool s3bt_scan(void) {
    return enqueue('s', 0, NULL);
}
bool s3bt_connect_found(int index) {
    return enqueue('C', index, NULL);
}
bool s3bt_connect_saved(int index) {
    return enqueue('K', index, NULL);
}
bool s3bt_forget(int index) {
    return enqueue('G', index, NULL);
}
bool s3bt_disconnect(void) {
    return enqueue('X', 0, NULL);
}
bool s3bt_power(bool on) {
    return enqueue(on ? '+' : '-', 0, NULL);
}
bool s3bt_page_soon(void) {
#if !CONFIG_S3BT_PAGE_BACKOFF
    return false;
#endif
    if (!requests || s3bt_link_state() >= 2)
        return false;
    s3bt_action_t request = {.op = 'P'};
    return xQueueSend(requests, &request, 0) == pdTRUE;
}
bool s3bt_connect_addr(const s3bt_addr_t *addr) {
    s3bt_peer_t device = {0};
    for (int i = 0; i < 6; i++)
        device.address[i] = addr->b[5 - i];
    return enqueue('C', -1, &device);
}

bool s3bt_devices_searched(void) {
    if (!lock)
        return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    bool result = searched;
    xSemaphoreGive(lock);
    return result;
}

bool s3bt_devices_take(s3bt_action_t *r, unsigned ms) {
    return xQueueReceive(requests, r, ms == UINT32_MAX ? portMAX_DELAY : pdMS_TO_TICKS(ms)) == pdTRUE;
}

void s3bt_devices_done(int err) {
    xSemaphoreTake(lock, portMAX_DELAY);
    char op = busy;
    busy = 0;
    last_error = err;
    int count = nf;
    xSemaphoreGive(lock);
    if (op == 's') {
        s3bt_event_t e = {.type = S3BT_EVT_SCAN_DONE, .scan.count = count};
        s3bt_emit(&e);
    }
    /* Paging a remembered device also reports here, with no command behind it:
     * only its failures are worth an event. */
    if (op || err) {
        s3bt_event_t e = {.type = S3BT_EVT_OP_DONE, .op = {.op = (s3bt_op_t)op, .err = err}};
        s3bt_emit(&e);
    }
}

s3bt_state_t s3bt_state(char *name, int cap, s3bt_op_t *op, int *err) {
    if (!lock)
        return S3BT_STATE_OFF;
    xSemaphoreTake(lock, portMAX_DELAY);
    if (name && cap)
        name[0] = 0;
    if (targeting)
        label(&target, name, cap);
    if (op)
        *op = (s3bt_op_t)busy;
    if (err)
        *err = last_error;
    int state = !enabled ? -1 : targeting ? s3bt_link_state() : 0;
    xSemaphoreGive(lock);
    return (s3bt_state_t)state;
}
int s3bt_saved(int i, char *name, int cap, int *state) {
    if (!lock)
        return 0;
    xSemaphoreTake(lock, portMAX_DELAY);
    int count = ns;
    if ((unsigned)i < ns) {
        label(saved + i, name, cap);
        if (state)
            *state = targeting && !memcmp(saved[i].address, target.address, 6) ? s3bt_link_state() : 0;
    }
    xSemaphoreGive(lock);
    return count;
}
bool s3bt_saved_loaded(void) {
    return __atomic_load_n(&saved_loaded, __ATOMIC_ACQUIRE);
}
bool s3bt_saved_paired(int i) {
    if (!lock)
        return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    bool paired = (unsigned)i < ns && s3bt_devices_has_key(&saved[i]);
    xSemaphoreGive(lock);
    return paired;
}
static bool list_addr(const s3bt_peer_t *list, const unsigned *count, int i, s3bt_addr_t *out) {
    if (!lock || !out)
        return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    bool in = (unsigned)i < *count;
    if (in)
        s3bt_addr_from_wire(out, list[i].address);
    xSemaphoreGive(lock);
    return in;
}
bool s3bt_saved_addr(int i, s3bt_addr_t *out) {
    return list_addr(saved, &ns, i, out);
}
bool s3bt_found_addr(int i, s3bt_addr_t *out) {
    return list_addr(found, &nf, i, out);
}
bool s3bt_searched(void) {
    return s3bt_devices_searched();
}
uint32_t s3bt_found_class(int i) {
    if (!lock)
        return 0;
    xSemaphoreTake(lock, portMAX_DELAY);
    uint32_t cod = (unsigned)i < nf ? found[i].device_class : 0;
    xSemaphoreGive(lock);
    return cod;
}

int s3bt_found(int i, char *name, int cap, bool *audio) {
    if (!lock)
        return 0;
    xSemaphoreTake(lock, portMAX_DELAY);
    int count = nf;
    if ((unsigned)i < nf) {
        int slot = index_of(saved, ns, found + i);
        bool known = slot >= 0 && saved_names[slot][0];
        if (found_names[i][0] && (found_name_complete[i] || !known) && name && cap > 0)
            snprintf(name, cap, "%s", found_names[i]);
        else
            label(found + i, name, cap);
        if (audio)
            *audio = audio_class(found + i);
    }
    xSemaphoreGive(lock);
    return count;
}
void s3bt_command(const char *args) {
    char word[16], value[24], extra;
    if (!args)
        return;
    int fields = sscanf(args, "%15s %23s %c", word, value, &extra);
    if (fields < 1)
        return;
    if (!strcmp(word, "pair")) {
        s3bt_addr_t addr;
        if (fields != 2 || strlen(value) != 17)
            goto invalid;
        for (int i = 0; i < 6; i++) {
            const char *octet = value + 3 * i;
            if (strspn(octet, "0123456789abcdefABCDEF") != 2 || (i < 5 && octet[2] != ':'))
                goto invalid;
            addr.b[i] = (uint8_t)strtoul(octet, NULL, 16);
        }
        s3bt_logf("[bt] pair %s\n", s3bt_connect_addr(&addr) ? "accepted" : "unavailable");
        return;
    }
    bool indexed = !strcmp(word, "connect") || !strcmp(word, "saved") || !strcmp(word, "forget");
    bool quality = !strcmp(word, "quality");
    int index = 0;
    if (indexed || quality || !strcmp(word, "autoconnect")) {
        if (fields != 2)
            goto invalid;
        char *end;
        long number = strtol(value, &end, 10);
        long upper = quality ? 2 : 1;
        if (indexed)
            upper = !strcmp(word, "connect") ? max_found - 1 : max_saved - 1;
        if (*end || number < (quality ? -2 : 0) || number > upper)
            goto invalid;
        index = (int)number;
    } else if (fields != 1) {
        goto invalid;
    }
#if CONFIG_S3BT_PAGE_BACKOFF
    if (!strcmp(word, "pagesoon")) { /* pagesoon: s3bt_page_soon, as a menu opening or a game start */
        s3bt_logf("[bt] pagesoon %d\n", (int)s3bt_page_soon());
        return;
    }
#endif
    if (!strcmp(word,
                "detachnow")) { /* detachnow: s3bt_detach_now, as an application does before a restart */
        s3bt_logf("[bt] detachnow %d\n", (int)s3bt_detach_now());
        return;
    }
    if (!strcmp(word, "autoconnect")) {
        no_autoconnect = !index;
        s3bt_logf("[bt] autoconnect %d\n", !no_autoconnect);
        return;
    }
    if (quality) {
        bool ok = s3bt_set_quality(index);
        s3bt_logf("[bt] quality %d %s (from the next connection)\n", s3bt_quality(),
                  ok ? "set" : "refused: -2..2");
        return;
    }
#if CONFIG_S3BT_DIAG
    if (!strcmp(word, "stats")) {
        s3bt_radio_stats_print();
        return;
    }
#endif
    const char *names[] = {"scan", "connect", "saved", "forget", "disconnect", "on", "off"};
    const char ops[] = "sCKGX+-";
    for (unsigned i = 0; i < sizeof(ops) - 1; ++i) {
        if (!strcmp(word, names[i])) {
            s3bt_logf("[bt] %s %s\n", word, enqueue(ops[i], index, NULL) ? "accepted" : "unavailable");
            return;
        }
    }
    if (strcmp(word, "status"))
        goto invalid;
    char peer[40] = "";
    s3bt_op_t busy = S3BT_OP_NONE;
    int err = 0;
    int state = s3bt_state(peer, sizeof(peer), &busy, &err);

    s3bt_logf("[bt] state=%d peer=%s busy=%c result=%d saved=%d found=%d\n", state, peer,
              busy ? (char)busy : '-', err, s3bt_saved(-1, NULL, 0, NULL), s3bt_found(-1, NULL, 0, NULL));
    for (int i = 0; i < s3bt_found(-1, NULL, 0, NULL); ++i) {
        bool audio = false;
        s3bt_found(i, peer, sizeof(peer), &audio);
        s3bt_logf("[bt] found %d %s audio=%d\n", i, peer, audio);
    }
    return;
invalid:
    s3bt_logf("[bt] invalid command or arguments for %s\n", word);
}
