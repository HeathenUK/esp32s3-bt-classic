/* SPDX-License-Identifier: MIT */
/* Stream a 440 Hz tone to a Bluetooth Classic headset. */
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "store_nvs.h"
#include "s3bt.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef CONFIG_A2DP_DEMO_AUTO_CONNECT
#define AUTO_CONNECT 1
#else
#define AUTO_CONNECT 0 /* a bool set to n leaves the macro undefined */
#endif

static TaskHandle_t supervisor_handle;
static volatile bool scan_finished;

static const char *key_name(unsigned key) {
    switch (key) {
        case S3BT_KEY_PLAY:
            return "play";
        case S3BT_KEY_PAUSE:
            return "pause";
        case S3BT_KEY_STOP:
            return "stop";
        case S3BT_KEY_FORWARD:
            return "next";
        case S3BT_KEY_BACKWARD:
            return "previous";
        case S3BT_KEY_VOL_UP:
            return "volume up";
        case S3BT_KEY_VOL_DOWN:
            return "volume down";
        case S3BT_KEY_MUTE:
            return "mute";
        case S3BT_KEY_FAST_FORWARD:
            return "fast forward";
        case S3BT_KEY_REWIND:
            return "rewind";
        case S3BT_KEY_POWER:
            return "power";
        default:
            return NULL;
    }
}

static void print_addr(const s3bt_addr_t *a) {
    printf("%02X:%02X:%02X:%02X:%02X:%02X", a->b[0], a->b[1], a->b[2], a->b[3], a->b[4], a->b[5]);
}

/* Runs on the library's "s3bt-events" task. */
static void on_event(const s3bt_event_t *e, void *ctx) {
    (void)ctx;
    if (e->lost)
        printf("[a2dp] (%u events lost)\n", e->lost);
    switch (e->type) {
        case S3BT_EVT_PAGE_MISSED:
            printf("[a2dp] no answer from saved device, retry pending\n");
            break;
        case S3BT_EVT_POWER:
            printf("[a2dp] radio %s\n", e->power ? "on" : "off");
            break;
        case S3BT_EVT_SCAN_RESULT:
            printf("[a2dp] found %d: ", e->found.index);
            print_addr(&e->found.addr);
            printf(" class %06lX%s\n", (unsigned long)e->found.device_class,
                   e->found.audio ? " (audio)" : "");
            break;
        case S3BT_EVT_FOUND_NAME: {
            char name[32];
            s3bt_found(e->found.index, name, sizeof name, NULL);
            printf("[a2dp] found %d is \"%s\"\n", e->found.index, name);
            break;
        }
        case S3BT_EVT_SCAN_DONE:
            printf("[a2dp] scan done, %d device(s)\n", e->scan.count);
            scan_finished = true;
            xTaskNotifyGive(supervisor_handle);
            break;
        case S3BT_EVT_CONNECTING:
        case S3BT_EVT_CONNECTED:
            printf("[a2dp] %s ", e->type == S3BT_EVT_CONNECTING ? "connecting to" : "connected to");
            print_addr(&e->peer.addr);
            printf("\n");
            break;
        case S3BT_EVT_PAIRING:
            if (e->pairing.ok)
                printf("[a2dp] paired and encrypted\n");
            else
                printf("[a2dp] pairing failed, reason 0x%02x\n", e->pairing.reason);
            break;
        case S3BT_EVT_DISCONNECTED:
            printf("[a2dp] disconnected, reason 0x%02x\n", e->disconnected.reason);
            xTaskNotifyGive(supervisor_handle);
            break;
        case S3BT_EVT_CODEC:
            printf("[a2dp] SBC %lu Hz %s, bitpool %u (%u..%u), %u-byte frames, MTU %u\n",
                   (unsigned long)e->codec.sample_rate, e->codec.channels == 1 ? "mono" : "stereo",
                   e->codec.bitpool, e->codec.bitpool_min, e->codec.bitpool_max, e->codec.frame_bytes,
                   e->codec.mtu);
            break;
        case S3BT_EVT_BITPOOL:
            printf("[a2dp] bitpool %u\n", e->codec.bitpool);
            break;
        case S3BT_EVT_STREAM:
            printf("[a2dp] stream %s\n", e->stream == S3BT_STREAM_STARTED     ? "started"
                                         : e->stream == S3BT_STREAM_SUSPENDED ? "suspended"
                                                                              : "stopped");
            break;
        case S3BT_EVT_AVRCP:
            printf("[avrcp] %s\n", e->avrcp ? "connected" : "disconnected");
            break;
        case S3BT_EVT_BUTTON: {
            const char *name = key_name(e->button.key);
            if (name)
                printf("[avrcp] %s %s\n", name, e->button.pressed ? "pressed" : "released");
            else
                printf("[avrcp] key 0x%02x %s\n", e->button.key, e->button.pressed ? "pressed" : "released");
            if (e->button.pressed &&
                (e->button.key == S3BT_KEY_VOL_UP || e->button.key == S3BT_KEY_VOL_DOWN)) {
                s3bt_set_volume(s3bt_volume() + (e->button.key == S3BT_KEY_VOL_UP ? 5 : -5));
                printf("[a2dp] volume %d%%\n", s3bt_volume());
            }
            break;
        }
        case S3BT_EVT_VOLUME:
            printf("[avrcp] volume changed: %u/127 (%u%%)\n", e->volume.absolute, e->volume.percent);
            break;
        case S3BT_EVT_OP_DONE:
            printf("[a2dp] '%c' finished, result %d\n", e->op.op ? (char)e->op.op : '-', e->op.err);
            xTaskNotifyGive(supervisor_handle);
            break;
        case S3BT_EVT_PEER_BATTERY: {
            static const char *const names[] = {"normal", "warning", "critical", "external power", "full"};
            printf("[a2dp] headset battery: %s (%s)\n",
                   e->battery.status < 5 ? names[e->battery.status] : "unknown",
                   e->battery.notification ? "notification" : "InformBatteryStatusOfCT");
            break;
        }
        case S3BT_EVT_COST:
            printf("[a2dp] cost %u permille of a core (avg %u: stream %u, e0 %u, isr %u) at %lu Hz, %u ch, "
                   "bitpool %u\n",
                   e->cost.permille, e->cost.avg_permille, e->cost.stream_permille, e->cost.e0_permille,
                   e->cost.isr_permille, (unsigned long)e->cost.sample_rate, e->cost.channels,
                   e->cost.bitpool);
            break;
        case S3BT_EVT_BUDGET:
            printf("[a2dp] CPU budget %u permille: %u measured, the floor (bitpool %u) costs %u; "
                   "a cheaper codec from the next stream\n",
                   e->budget.budget_permille, e->budget.cost_permille, e->budget.floor_bitpool,
                   e->budget.floor_cost_permille);
            break;
        case S3BT_EVT_STARVED:
            printf(
                "[a2dp] encoder starved (%u late empties, %u dropouts; %lu windows): bitpool down from %u\n",
                e->starved.overdue_empties, e->starved.dropouts, (unsigned long)e->starved.windows,
                e->starved.from_bitpool);
            break;
    }
}

/* With nothing remembered, finds a headset: connects to the configured
 * address, or searches and connects to the first audio device. Woken by the
 * events above, and every 20 s for another search. */
static void supervisor_task(void *arg) {
    bool auto_started = false;
    int64_t retry_at = 0;
    int last_power = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
        s3bt_op_t busy = S3BT_OP_NONE;
        s3bt_state_t state = s3bt_state(NULL, 0, &busy, NULL);
        int power = s3bt_link_power();
        if (power != last_power) {
            static const char *modes[] = {"full rate", "slow polling", "sniff"};
            printf("[a2dp] link power: %s\n", modes[power]);
            last_power = power;
        }
        if (state == S3BT_STATE_OFF || busy)
            continue;
        if (AUTO_CONNECT && scan_finished) {
            scan_finished = false;
            int n = s3bt_found(-1, NULL, 0, NULL);
            for (int i = 0; i < n; i++) {
                bool audio = false;
                s3bt_found(i, NULL, 0, &audio);
                if (audio) {
                    printf("[a2dp] connecting to found device %d\n", i);
                    s3bt_connect_found(i);
                    break;
                }
            }
            retry_at = esp_timer_get_time() + 20000000;
            continue;
        }
        if (state != S3BT_STATE_IDLE || s3bt_saved(-1, NULL, 0, NULL))
            continue;
        const char *addr = CONFIG_A2DP_DEMO_PEER_ADDR;
        if (!auto_started && addr[0]) {
            char line[40];
            snprintf(line, sizeof line, "pair %s", addr);
            s3bt_command(line);
            auto_started = true;
        } else if (AUTO_CONNECT && !addr[0] && esp_timer_get_time() >= retry_at) {
            if (s3bt_scan())
                printf("[a2dp] searching for an audio device (put the headset in pairing mode)\n");
            retry_at = esp_timer_get_time() + 20000000;
        }
    }
}

static void console_task(void *arg) {
    char line[64];
    size_t n = 0;
    bool overflow = false;
    for (;;) {
        int c = getchar();
        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (overflow) {
                n = 0;
                overflow = false;
                puts("\n[a2dp] command too long or invalid");
                continue;
            }
            if (!n)
                continue;
            line[n] = 0;
            n = 0;
            printf("\n");
#if CONFIG_BT_NIMBLE_ENABLED
            if (!strcmp(line, "ble")) {
                extern void test_nimble(void);
                test_nimble();
                continue;
            }
#endif
            if (!strcmp(line, "help")) {
                printf(
                    "commands: scan | connect <n> | saved <n> | forget <n> | disconnect |\n"
                    "          pair AA:BB:CC:DD:EE:FF | on | off | vol <0-100> | quality <-2..2> | status\n");
#if CONFIG_BT_NIMBLE_ENABLED
                puts("          ble (test a NimBLE scan with Classic off)");
#endif
            } else if (!strncmp(line, "vol ", 4)) {
                int v;
                char extra;
                if (sscanf(line + 4, "%3d %c", &v, &extra) != 1 || v < 0 || v > 100) {
                    puts("[a2dp] expected vol <0-100>");
                    continue;
                }
                s3bt_set_volume(v);
                printf("[a2dp] volume %d%%\n", s3bt_volume());
            } else {
                s3bt_command(line);
                int saved = s3bt_saved(-1, NULL, 0, NULL);
                for (int i = 0; i < saved; i++) {
                    char name[40];
                    s3bt_saved(i, name, sizeof name, NULL);
                    printf("[bt] saved %d %s\n", i, name);
                }
            }
        } else if (c && n < sizeof line - 1) {
            line[n++] = (char)c;
            putchar(c);
        } else {
            overflow = true;
        }
    }
}

/* The encoder pulls signed mono samples at 44.1 kHz. Keep the phase
 * across calls so each buffer continues where the last one ended. */
static int16_t sine[256];
static size_t tone(void *ctx, int16_t *pcm, size_t frames) {
    static uint32_t phase;
    const uint32_t step = (uint32_t)(440.0 * 4294967296.0 / 44100.0);
    for (size_t i = 0; i < frames; i++) {
        pcm[i] = sine[phase >> 24];
        phase += step;
    }
    return frames;
}

void app_main(void) {
#if CONFIG_A2DP_DEMO_STORE_NVS
    esp_err_t err = nvs_flash_init();
    if (err == ESP_OK)
        s3bt_set_store(&store_nvs);
    else
        printf("[a2dp] NVS unavailable (%s), keeping pairings in RAM\n", esp_err_to_name(err));
#endif
    if (!s3bt_set_quality(CONFIG_A2DP_DEMO_QUALITY_LEVEL))
        printf("[a2dp] quality level %d not accepted\n", CONFIG_A2DP_DEMO_QUALITY_LEVEL);
    if (CONFIG_A2DP_DEMO_PREFERRED_HZ) {
        s3bt_codec_prefs_t prefs;
        s3bt_get_codec_prefs(&prefs);
        prefs.preferred_hz = CONFIG_A2DP_DEMO_PREFERRED_HZ;
        if (!s3bt_set_codec_prefs(&prefs))
            printf("[a2dp] preferred rate %d Hz not accepted\n", CONFIG_A2DP_DEMO_PREFERRED_HZ);
    }
    printf("[a2dp] ESP32-S3 Bluetooth Classic A2DP source. Type 'help'.\n");
    for (int i = 0; i < 256; i++)
        sine[i] = (int16_t)(12000.0f * sinf(i * (2.0f * (float)M_PI / 256.0f)));
    s3bt_set_pcm_source(tone, NULL, 44100, 1);
    xTaskCreatePinnedToCore(supervisor_task, "a2dp", 4096, NULL, 2, &supervisor_handle, 0);
    s3bt_set_event_cb(on_event, NULL);
    s3bt_start();
#if CONFIG_BT_NIMBLE_ENABLED
    const unsigned console_stack = 6144; /* also runs NimBLE init and deinit */
#else
    const unsigned console_stack = 4096;
#endif
    xTaskCreatePinnedToCore(console_task, "console", console_stack, NULL, 1, NULL, 0);
}
