/* SPDX-License-Identifier: MIT */
/* Bluetooth Classic (BR) A2DP source on a plain ESP32-S3, driven through the
 * S3 ROM LE controller. The library's interface.
 *
 * Threading: the functions below may be called from any task (not from an
 * interrupt). Events are delivered on the library's own "s3bt-events" task;
 * the PCM pull callback runs on the link manager task ("lmp").
 *
 * Put the component in components/s3_bt_classic and add s3_bt_classic
 * to REQUIRES. If you use another directory name, use that name in
 * REQUIRES. Configure the application as follows.
 *
 * Required sdkconfig (the build stops with the setting's name otherwise;
 * radio/s3bt_requirements.h):
 *   CONFIG_IDF_TARGET="esp32s3"
 *   CONFIG_BT_ENABLED=y
 *   CONFIG_BT_CONTROLLER_ENABLED=y
 *   CONFIG_BT_CONTROLLER_ONLY=y or CONFIG_BT_NIMBLE_ENABLED=y (see s3bt_power)
 *   CONFIG_BT_CTRL_RUN_IN_FLASH_ONLY=n  the controller runs from ROM
 *   CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE=n
 *   CONFIG_BT_CTRL_BLE_ADV_REPORT_FLOW_CTRL_SUPP=n
 *   CONFIG_BT_CTRL_BLE_SCAN_DUPL=n
 *   CONFIG_FREERTOS_ISR_STACKSIZE=2560  (at least)
 *   CONFIG_FREERTOS_HZ=1000
 * Recommended (what it is proven with; not checked):
 *   CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
 *   CONFIG_COMPILER_OPTIMIZATION_PERF=y
 *   CONFIG_BT_CTRL_PINNED_TO_CORE_1=y   the radio's tasks follow this core
 *     (Kconfig "Task placement" and s3bt_start_ex place each task; an app's
 *     s3bt_app_controller_core can choose another at each radio on)
 * Controller-only builds can save RAM with these settings. Omit all three
 * when using NimBLE so BLE retains connections and security.
 *   CONFIG_BT_CTRL_BLE_MAX_ACT=2, CONFIG_BT_CTRL_BLE_MASTER=n,
 *   CONFIG_BT_CTRL_BLE_SECURITY_ENABLE=n
 * PSRAM is optional. With CONFIG_SPIRAM=n all buffers and task stacks
 *   use internal RAM. This is the default for the demo.
 *   With PSRAM enabled, select buffer and stack placement in Component
 *   config > S3 Bluetooth Classic A2DP source > Memory allocation strategy. This
 *   setting is independent of s3bt_set_store() and the audio format.
 *
 * WiFi at the same time: with CONFIG_ESP_COEX_SW_COEXIST_ENABLE (the default
 *   when WiFi and Bluetooth are both enabled) the library sets the coexistence
 *   status ESP_COEX_BT_ST_A2DP_STREAMING while a stream runs and clears it when
 *   the stream is suspended or stops, so the software scheduler uses its A2DP
 *   scheme. Measured on a softAP: without it any WiFi traffic broke the audio;
 *   with it, no PCM was lost up to WiFi flat out, but WiFi got only 0.3-2 Mb/s.
 *   The app should not set or clear that bit itself.
 *
 * Link: the component wraps esp_intr_alloc for the whole application (see
 * CMakeLists.txt); calls for other interrupt sources pass through as they
 * are. The SBC encoder core inside is the Bluedroid one under s3bt_ names, so
 * it does not clash with ESP-IDF's own Bluedroid encoder.
 *
 * Regulatory and qualification (read before putting this in a product):
 * - Not Bluetooth SIG qualified. This is an independent implementation of
 *   the BR baseband, LMP, L2CAP, AVDTP and A2DP; it has not been through the
 *   Bluetooth Qualification Process, so a product using it may not be
 *   described or marketed as "Bluetooth" (word mark or logos) without its
 *   own qualification and listing.
 * - The modulation is the LE radio's: GFSK with the LE modulation index
 *   (about 0.5), not the 0.28-0.35 that BR specifies (Core Vol 2 Part A
 *   3.1). Peers decode it, but it is outside the BR transmitter
 *   specification.
 * - AFH must stay enabled. At the airtime of an A2DP stream the radio is
 *   adaptive frequency-hopping equipment under EN 300 328 (EU/UK), and its
 *   adaptivity rests on AFH: the library sets the channel map from what it
 *   measures (LMP_set_AFH once the stream is set up). Do not disable it or
 *   force a fixed full map for products.
 * - The ESP32-S3 module's FCC/CE (and other) grants were tested in its WiFi
 *   and BLE modes, not with this BR transmission (other modulation, hopping
 *   and duty cycle). A commercial product needs its own radio testing and
 *   certification for this use.
 * - Transmit power: CONFIG_S3BT_TX_POWER_LEVEL, default +9 dBm (Espressif's
 *   BLE default). Up to +20 dBm conducted is an opt-in; with antenna gain it
 *   can exceed a region's limit (EU/UK: 100 mW EIRP at 2.4 GHz), and the
 *   integrator is responsible for the region and the antenna. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Start ---- */

/* Starts the device manager task: it brings the controller up and, when a
 * device is remembered (see s3bt_set_store), pages it at once.
 * Register the event callback first to see the first events. */
void s3bt_start(void);

/* Where one of the library's tasks runs. Zero fields keep the Kconfig value
 * (menu "Task placement": CONFIG_S3BT_<TASK>_CORE, _PRIO, _STACK).
 * core: 0 = Kconfig, S3BT_CORE(0) or S3BT_CORE(1) = pinned to that core,
 * S3BT_CORE_AUTO = the task's own rule (below), S3BT_CORE_ANY = no affinity
 * (lmp and br-streams only: whichever core is free when the task wakes). prio: 1..24. stack: bytes,
 * at least the Kconfig range's minimum (a smaller value keeps the Kconfig
 * one). A value against a constraint below is replaced, with a log line. */
typedef struct {
    int8_t core;
    uint8_t prio;
    uint16_t stack;
} s3bt_task_cfg_t;
#define S3BT_CORE(n) ((int8_t)((n) + 1))
#define S3BT_CORE_AUTO ((int8_t) - 1)
#define S3BT_CORE_ANY ((int8_t)3)

/* The tasks and their constraints (defaults = Kconfig defaults):
 *   lmp      link manager, AVDTP, the PCM pull callback and the SBC encoder
 *            (one frame per media exchange, every 3.75 ms or so). Prio 6,
 *            8 KB, core AUTO = the controller's (s3bt_controller_core).
 *            Keep it above any app task that may run for more than a
 *            millisecond on its core, or the stream falls behind. Any core
 *            (state shared with the interrupt is under spinlocks); proven on
 *            the controller's. The encoder runs inside this task: putting it
 *            on another task or core needs a design change.
 *   streams  "br-streams": E0 key-stream batches for the coming exchanges,
 *            requested from the radio interrupt. Prio 5, 4 KB, core 1 (any
 *            core; proven on 1 with the controller on 1).
 *   radio    "s3-classic": brings the controller up or down. Prio 3, 4608 B,
 *            always internal RAM: controller start and stop run with the
 *            cache disabled, so the stack can never be in PSRAM. Created
 *            once by s3bt_start/s3bt_start_ex on a static stack (internal
 *            .bss, CONFIG_S3BT_RADIO_STACK; a larger stack here is one
 *            internal allocation at start) and kept across radio power cycles. Its core must
 *            be the controller's (s3bt_controller_core): the library's
 *            interrupt hooks are allocated there. AUTO = that core; another
 *            value is overridden with a log line.
 *   devices  "br-devices": the device manager (commands, scan, paging, the
 *            store). Prio 3, 8 KB. Same core rule as radio: it hands link
 *            changes to the controller's interrupt without a lock.
 *   store    uses no separate task: the app's store callbacks, when
 *            the caller's stack is in PSRAM and the store asks for
 *            internal_stack, run on "s3-classic" (radio, above), so they
 *            allocate nothing. These settings are accepted and unused.
 * The events task keeps its own settings (CONFIG_S3BT_EVENT_*).
 *
 * Internal RAM budget for the component in a2dp_demo (ESP-IDF v6.0.2,
 * diagnostics off, 30 ms lead). These are approximate, per build.
 *   With balanced PSRAM use, allow 34 KiB of static data and 32 KiB
 *   of code in internal RAM. The radio task stack is included.
 *   Without PSRAM, allow another 33 KiB for link state and radio tables
 *   and 20 KiB for the lmp, devices and streams task stacks combined.
 *   Internal and balanced builds allocate a 16.9 KiB PCM pool and a 7 KiB lead queue on
 *   first power-on, plus a 4 KiB event task stack at startup. Allow for
 *   the event queue (in the link class), FreeRTOS objects, heap overhead
 *   and the controller's own allocations at each power-on. Check the minimum
 *   free internal heap and largest free block with the application running.
 *   Prefer PSRAM moves the PCM and encoder buffers out as well. The event
 *   task stack stays internal unless explicitly enabled for a callback
 *   that never writes flash. See the example sdkconfig.psram-small overlay. */
typedef struct {
    s3bt_task_cfg_t lmp, streams, radio, devices, store;
} s3bt_tasks_cfg_t;

/* s3bt_start with options: powered false starts with the radio off (turn it on
 * later with s3bt_power); volume 0..100 as it is heard (half a dB a step, -50 dB at 1), or -1 to keep the
 * current one (a s3bt_set_volume before start is kept; the default is CONFIG_S3BT_VOLUME). tasks: placement
 * for the library's tasks (all zero = Kconfig); read once, at this call. */
typedef struct {
    bool powered;
    int volume;
    s3bt_tasks_cfg_t tasks;
    /* PCM kept queued ahead of the encoder (s3bt_set_lead_ms): ms, 0 for
     * CONFIG_S3BT_LEAD_MS (30), -1 for none. Sets what is allocated (in the
     * PCM memory class, at the first radio power-on: 192 bytes a ms plus
     * 1 KB). */
    int lead_ms;
} s3bt_start_cfg_t;

/* The library's tasks, by number (s3bt_move_task takes LMP or STREAMS). */
enum {
    S3BT_TASK_LMP,
    S3BT_TASK_STREAMS,
    S3BT_TASK_RADIO,
    S3BT_TASK_DEVICES,
    S3BT_TASK_STORE,
    S3BT_TASK_COUNT
};

/* Moves lmp or br-streams to core 0 or 1, or to either (-1: no affinity),
 * with the radio on. The task is made again on that core where it waits
 * between packets (lmp: the top of its pass, as at its radio-off park;
 * br-streams: between stream requests), so nothing is lost: what came in
 * meanwhile waits in the task's queue, and the new task makes one full pass
 * before it first waits. Asked during a pass, the move is made at the next
 * one (the task is woken for it). The old task's memory is freed by the
 * new one a tick or more later. False: the radio is off, the task is
 * already there (or already asked to go there), or task is another one.
 * The placement then stays until another move: a task that followed the
 * controller's core (AUTO) no longer does. */
bool s3bt_move_task(int task, int core);

/* The controller's core for this radio on (weak; the app may define it):
 * asked once at each radio on, before the controller starts. 0 or 1 (any
 * other value: CONFIG_BT_CTRL_PINNED_TO_CORE). The default returns
 * CONFIG_BT_CTRL_PINNED_TO_CORE. The radio worker ("s3-classic") and the
 * device manager ("br-devices") always run on the controller's core: when it
 * changes they are made again there (each at a point where it waits) before
 * the controller starts, and lmp and br-streams follow it when their core is
 * AUTO. */
int s3bt_app_controller_core(void);

/* The controller's core: the one chosen at the last radio on (before the
 * first, CONFIG_BT_CTRL_PINNED_TO_CORE). */
int s3bt_controller_core(void);
void s3bt_start_ex(const s3bt_start_cfg_t *cfg);

/* Where the library's own log lines go (whole lines ending in a newline,
 * from task context, never from the radio interrupt). NULL restores stdout. */
void s3bt_set_log(void (*fn)(const char *line, void *ctx), void *ctx);

/* Register a policy for optional internal RAM allocations before startup.
 * The default checks the largest available internal block. The application
 * remains responsible for reserving memory for mandatory allocations. */
void s3bt_set_internal_ask(bool (*fn)(size_t n));
bool s3bt_internal_may_take(size_t n);

/* The name this device reports (up to 31 bytes of UTF-8) and the PIN for
 * legacy pairing with pre-2.1 devices that lack Secure Simple Pairing (1 to
 * 16 characters). Defaults: CONFIG_S3BT_DEVICE_NAME and CONFIG_S3BT_PIN.
 * Either may be NULL to keep the current value. Takes effect at the next
 * radio power-on; false when a value is out of range. */
bool s3bt_set_identity(const char *name, const char *pin);

/* Where remembered devices and link keys persist: the application decides
 * (NVS, a file on an SD card, its own settings store). The library uses "s3addr1" for the address policy
 * marker and "s3peers2" (legacy "s3peers") for remembered devices (a few hundred bytes; it holds link keys,
 * so treat it as secret). CONFIG_S3BT_SAVE_AFH (default off) also enables
 * "s3afh1", a 10-byte channel mask saved after radio shutdown. Without
 * callbacks the list and mask live in RAM until reset. An error writing
 * s3peers2 keeps the previous list and fails the update.
 * Both functions return 0 on success. The load callback fills
 * *len, returns nonzero when the key does not exist; save with len 0 erases.
 * Set internal_stack when the store must not run on a PSRAM stack (NVS and
 * anything else that writes the SPI flash): such calls then run on a
 * task with an internal stack. Call before s3bt_start(). Storage callbacks
 * run in task context. */
typedef struct {
    int (*load)(void *ctx, const char *key, void *buf, size_t cap, size_t *len);
    int (*save)(void *ctx, const char *key, const void *buf, size_t len);
    void *ctx;
    bool internal_stack;
} s3bt_store_t;
void s3bt_set_store(const s3bt_store_t *store);

/* ---- Events ---- */

typedef enum {
    S3BT_EVT_POWER,        /* power: the radio went on or off */
    S3BT_EVT_SCAN_RESULT,  /* found: a new device answered the inquiry */
    S3BT_EVT_SCAN_DONE,    /* scan: the inquiry ended */
    S3BT_EVT_CONNECTING,   /* peer: paging this device */
    S3BT_EVT_CONNECTED,    /* peer: the baseband link is up */
    S3BT_EVT_PAIRING,      /* pairing: authentication/pairing and encryption finished */
    S3BT_EVT_DISCONNECTED, /* disconnected: the link is gone */
    S3BT_EVT_CODEC,        /* codec: the SBC configuration agreed with the sink */
    S3BT_EVT_BITPOOL,      /* codec.bitpool: the adaptive bitpool moved */
    S3BT_EVT_STREAM,       /* stream: the A2DP stream started, was suspended or stopped */
    S3BT_EVT_AVRCP,        /* avrcp: the remote-control channel opened or closed */
    S3BT_EVT_BUTTON,       /* button: an AVRCP PASS THROUGH command from the peer */
    S3BT_EVT_VOLUME,       /* volume: the peer reported or set its absolute volume */
    S3BT_EVT_OP_DONE,      /* op: a command (s3bt_scan, s3bt_connect_* ...) finished */
    S3BT_EVT_BUDGET,       /* budget: even the quality floor costs more than the advanced CPU budget */
    S3BT_EVT_STARVED,      /* starved: the encoder or its PCM source fell behind (CPU) */
    S3BT_EVT_COST,         /* cost: the library's own measured CPU cost (s3bt_cost_t) */
    S3BT_EVT_PEER_BATTERY, /* battery: the sink reported its battery (AVRCP) */
    S3BT_EVT_FOUND_NAME,   /* found: a found device's name became known (s3bt_found now returns it) */
    S3BT_EVT_PAGE_MISSED,  /* a page train for the remembered device ended without an answer (paging goes on
                              later) */
} s3bt_event_type_t;

/* AVRCP battery status (InformBatteryStatusOfCT and EVENT_BATT_STATUS_CHANGED
 * share these values). */
typedef enum {
    S3BT_BATTERY_NORMAL = 0,
    S3BT_BATTERY_WARNING = 1,
    S3BT_BATTERY_CRITICAL = 2,
    S3BT_BATTERY_EXTERNAL = 3, /* on external power */
    S3BT_BATTERY_FULL = 4,     /* fully charged */
} s3bt_battery_t;

/* The commands the device manager runs one at a time (s3bt_state's busy). */
typedef enum {
    S3BT_OP_NONE = 0,
    S3BT_OP_SCAN = 's',
    S3BT_OP_CONNECT = 'C',       /* a found device or an address: pairs */
    S3BT_OP_CONNECT_SAVED = 'K', /* a remembered device */
    S3BT_OP_FORGET = 'G',
    S3BT_OP_DISCONNECT = 'X',
    S3BT_OP_POWER_ON = '+',
    S3BT_OP_POWER_OFF = '-',
} s3bt_op_t;

typedef enum {
    S3BT_STREAM_STARTED,   /* AVDTP START: PCM is being encoded */
    S3BT_STREAM_SUSPENDED, /* AVDTP SUSPEND by either side; the link stays */
    S3BT_STREAM_STOPPED,   /* the link went away while streaming */
} s3bt_stream_t;

/* AVRCP PASS THROUGH operation ids (AV/C Panel Subunit), as the peer sends
 * them. Any other id is delivered too, with its raw value. */
typedef enum {
    S3BT_KEY_POWER = 0x40,
    S3BT_KEY_VOL_UP = 0x41,
    S3BT_KEY_VOL_DOWN = 0x42,
    S3BT_KEY_MUTE = 0x43,
    S3BT_KEY_PLAY = 0x44,
    S3BT_KEY_STOP = 0x45,
    S3BT_KEY_PAUSE = 0x46,
    S3BT_KEY_REWIND = 0x48,
    S3BT_KEY_FAST_FORWARD = 0x49,
    S3BT_KEY_FORWARD = 0x4B,  /* next track */
    S3BT_KEY_BACKWARD = 0x4C, /* previous track */
} s3bt_key_t;

/* A Bluetooth address in display order: "AA:BB:CC:DD:EE:FF" is {0xAA, ... 0xFF}. */
typedef struct {
    uint8_t b[6];
} s3bt_addr_t;

/* The library's own CPU cost while streaming, measured in every rate window
 * (about 2 s) at two cycle-counter reads per section, always: thousandths of
 * one core. stream = PCM conversion and SBC on the lmp task; e0 = the
 * br-streams key-stream batches; isr = the radio interrupt hooks with the ROM
 * callbacks they wrap. */
typedef struct {
    uint16_t permille;                                   /* the last window, all sections */
    uint16_t avg_permille;                               /* the average of the last 4 windows (about 8 s) */
    uint16_t stream_permille, e0_permille, isr_permille; /* the last window */
    uint32_t frame_cycles;                               /* stream-task cycles per SBC frame (last window) */
    uint32_t sample_rate;                                /* the stream's rate, 0 when not streaming */
    uint8_t bitpool;
    uint8_t channels;
    uint32_t
        dropouts; /* the PCM source's dropouts (dry < 300 ms) since start: reported, never a bitpool step */
    /* Last measurement window. Delivered samples are per channel, counted
     * when a complete media packet is acknowledged. */
    uint32_t window_us, delivered_samples, media_attempts;
    uint8_t frames_per_sdu;
    bool behind, lost_pcm;
    /* Radio fragment events in this window. Retries are included in attempts.
     * ACKs can cross a window boundary. Counts of encoder frames allow a
     * time-at-quality measurement even across mid-window rate changes. */
    uint32_t media_acks, media_retries, encoded_frames, ceiling_frames;
} s3bt_cost_t;

/* The CPU time the library's own work has taken, in microseconds, counted up for ever (32 bits, wrapping):
 * read twice and take the difference. For an application that places its tasks or weighs their work. Read at
 * least every 15 s: each read adds what was counted since the last. Any task, one reader at a time. */
typedef enum {
    S3BT_BUSY_STREAM, /* the encoder and its packets (S3BT_TASK_LMP's) */
    S3BT_BUSY_KEYS,   /* the encryption's key stream (S3BT_TASK_STREAMS') */
    S3BT_BUSY_RADIO,  /* the radio's interrupt, on the controller's core */
} s3bt_busy_t;
uint32_t s3bt_busy_us(s3bt_busy_t which);

typedef struct {
    s3bt_event_type_t type;
    uint16_t lost; /* events dropped (queue full) just before this one */
    union {
        bool power; /* POWER: on */
        struct {
            int index; /* for s3bt_found() and s3bt_connect_found() */
            s3bt_addr_t addr;
            uint32_t device_class;
            bool audio;
        } found; /* SCAN_RESULT, FOUND_NAME */
        struct {
            int count;
        } scan; /* SCAN_DONE */
        struct {
            s3bt_addr_t addr;
        } peer; /* CONNECTING, CONNECTED */
        struct {
            bool ok;
            uint8_t reason; /* HCI/LMP error code when !ok (0x05 authentication failure ...) */
        } pairing;          /* PAIRING */
        struct {
            /* HCI error code: 0x08 link supervision timeout, 0x13 remote user
             * terminated, 0x16 terminated by this side, others from the peer's
             * LMP_detach or a failed setup. */
            uint8_t reason;
        } disconnected; /* DISCONNECTED */
        struct {
            uint32_t sample_rate; /* 16000, 32000, 44100 or 48000 */
            uint8_t channels;     /* 1 (mono sink) or 2 */
            uint8_t bitpool, bitpool_min, bitpool_max;
            uint8_t blocks, subbands;
            uint16_t frame_bytes; /* one SBC frame at the current bitpool */
            uint16_t mtu;
        } codec;              /* CODEC; BITPOOL fills only bitpool and frame_bytes */
        s3bt_stream_t stream; /* STREAM */
        bool avrcp;           /* AVRCP: connected */
        struct {
            uint8_t key;  /* s3bt_key_t */
            bool pressed; /* false: released */
        } button;         /* BUTTON */
        struct {
            uint8_t absolute; /* AVRCP absolute volume, 0..127 */
            uint8_t percent;  /* the same, 0..100 */
        } volume;             /* VOLUME */
        struct {
            s3bt_op_t op;
            int err; /* esp_err_t, ESP_OK on success */
        } op;        /* OP_DONE */
        struct {
            /* With the advanced budget only. Thousandths of a core: the measured
             * average (several rate windows), the quality floor's estimated cost,
             * and the budget. Once a stream;
             * the stream stays at the floor and the next stream start picks a
             * cheaper configuration (s3bt_codec_prefs_t). */
            uint16_t cost_permille, floor_cost_permille, budget_permille;
            uint8_t bitpool, floor_bitpool; /* now, and the floor in use */
        } budget;                           /* BUDGET */
        struct {
            /* A rate window (about 2 s) in which the stream task (SBC encoder and
             * the PCM source) did not keep up: media exchanges that found nothing
             * to send while the encoder was over 40 ms late, at least 3. The
             * source running dry and coming back within 300 ms (dropouts, also
             * reported here and in s3bt_cost_t) is not starvation: a dry source
             * is the application not feeding sound (loading), not the encoder
             * short of CPU. Ordinary idle and a paused source never count. Sound must never crackle:
             * the bitpool steps down at once (below the quality floor if need
             * be), holds about 20 s and climbs back the slow way. Give the lmp
             * task more CPU (priority, core) if this repeats. */
            uint16_t overdue_empties, dropouts;
            uint32_t windows;     /* starved windows this stream */
            uint8_t from_bitpool; /* the bitpool before the step */
        } starved;                /* STARVED */
        /* COST: at a stream's first window, when the average moves by 3
         * thousandths of a core or more since the last report, and otherwise
         * every 15 windows (about 30 s) while streaming. */
        s3bt_cost_t cost;
        struct {
            uint8_t status;    /* s3bt_battery_t (other values as sent) */
            bool notification; /* true: EVENT_BATT_STATUS_CHANGED (the
                                * library registers for it when AVRCP opens);
                                * false: InformBatteryStatusOfCT (PDU 0x18) */
        } battery;             /* PEER_BATTERY */
    };
} s3bt_event_t;

/* Called on the "s3bt-events" task (FreeRTOS, CONFIG_S3BT_EVENT_STACK bytes
 * of internal RAM, or PSRAM with CONFIG_S3BT_EVENT_STACK_PSRAM when the
 * callback never touches flash; priority CONFIG_S3BT_EVENT_PRIO), in order,
 * one event at a time. It may call any s3bt_ function and may block briefly;
 * events queue (CONFIG_S3BT_EVENT_QUEUE deep) while it runs, and overflow is
 * counted in the next event's `lost`. NULL unregisters. */
typedef void (*s3bt_event_cb_t)(const s3bt_event_t *event, void *ctx);
void s3bt_set_event_cb(s3bt_event_cb_t cb, void *ctx);

/* ---- Commands (queued to the device manager; the result arrives as
 * S3BT_EVT_OP_DONE). False: the radio is off or busy, the index is out of
 * range, or the command does not apply now (scan/connect while linked). ---- */

bool s3bt_scan(void);               /* inquiry of about 10 s */
bool s3bt_connect_found(int index); /* reuse a saved pairing if present, else pair and stream */
bool s3bt_connect_saved(int index); /* remembered device */
bool s3bt_connect_addr(const s3bt_addr_t *addr);
bool s3bt_forget(int index); /* remembered device: drops its link key */
bool s3bt_disconnect(void);
/* Not a command: call it just before a restart this side controls (esp_restart). It sends LMP_detach on the
 * link up now and waits for the peer's acknowledgement, about 100 ms at most (plus one sniff interval in
 * sniff), so that the device knows the link ended instead of losing it (a device that loses a link often
 * pages to get it back and is not connectable meanwhile). True: no link is up, or the detach was
 * acknowledged. Without a restart after it the link ends and is paged again as after a loss: use
 * s3bt_disconnect for that. */
bool s3bt_detach_now(void);
/* Call s3bt_start_ex once, with powered=false if BLE goes first. Serialize
 * all changes of controller ownership in the application.
 *
 * To use NimBLE after Classic, queue s3bt_power(false). Wait for a successful
 * S3BT_OP_POWER_OFF completion before nimble_port_init(). Already off is a
 * no-op with no completion. Check s3bt_state for OFF and S3BT_OP_NONE if an
 * event was missed. On shutdown failure retry off. A true return means the
 * request was accepted, not that the controller has been released.
 *
 * To return to Classic, stop the NimBLE host, let nimble_port_run return,
 * then call nimble_port_deinit(). Only after success queue s3bt_power(true).
 * Do not release BLE controller memory. Both modes need it. Classic retains
 * its sleeping tasks, audio buffers and remembered devices across switches. */
bool s3bt_power(bool on);
/* Paging a remembered device that has not answered goes in trains with growing
 * gaps (Kconfig S3BT_PAGE_BACKOFF). This starts a train now and the gaps again
 * from the shortest: call it when the device may have just come on (a Bluetooth
 * menu opening, a game starting). Not a command: no S3BT_EVT_OP_DONE; false
 * when nothing is being paged or the request could not be queued. */
bool s3bt_page_soon(void);

/* Text commands, as typed on a console (the demo uses this):
 *   scan | connect <n> | saved <n> | forget <n> | disconnect |
 *   pair AA:BB:CC:DD:EE:FF | on | off | quality <-2..2> |
 *   autoconnect 0|1 | pagesoon | detachnow | status
 *   stats is available with CONFIG_S3BT_DIAG. */
void s3bt_command(const char *line);

/* ---- Queries ---- */

typedef enum {
    S3BT_STATE_OFF = -1,
    S3BT_STATE_IDLE = 0,
    S3BT_STATE_CONNECTING = 1,
    S3BT_STATE_CONNECTED = 2,
    S3BT_STATE_STREAMING = 3,
} s3bt_state_t;

/* Fills the target's name or address, the command in progress
 * (S3BT_OP_NONE when none) and the last command's result (esp_err_t). Any
 * pointer may be NULL. */
s3bt_state_t s3bt_state(char *peer, int cap, s3bt_op_t *busy, int *last_err);

/* Link power mode: 0 full-rate polling (or no link), 1 slow idle polling
 * (S3BT_IDLE_POLL_SLOTS), 2 sniff (S3BT_SNIFF). */
int s3bt_link_power(void);

/* Devices found by the last scan: returns the count; for 0 <= i < count fills
 * the label and whether the class of device is audio. The label is the
 * device's name when one is known, else its address ("AA:BB:CC:DD:EE:FF").
 * A complete inquiry name takes precedence over a saved name, then a
 * shortened inquiry name. After scanning, the idle radio requests missing
 * full names, audio devices first. Scan indices stay fixed. Any command
 * interrupts this work and it never runs while a link is up.
 * S3BT_EVT_FOUND_NAME tells when a row's name arrives. UTF-8, up to 31 bytes. */
int s3bt_found(int i, char *name, int cap, bool *audio);
/* Scan complete, background remote-name page still pending. Any command interrupts it. */
bool s3bt_resolving_name(void);
/* The found device i's class of device (its FHS's 24 bits), 0 when i is out of range. */
uint32_t s3bt_found_class(int i);

/* Remembered devices: returns the count; for 0 <= i < count fills the label
 * and its link state (an s3bt_state_t; 0 when it is not the current target). */
int s3bt_saved(int i, char *name, int cap, int *state);
/* True once the remembered devices have been read from the store (the device
 * manager reads them as it starts, after s3bt_start): until then
 * s3bt_saved counts none. */
bool s3bt_saved_loaded(void);
/* True when remembered device i holds a link key (bonded); false for one that
 * was selected but never completed pairing, or for i out of range. */
bool s3bt_saved_paired(int i);
/* The address of remembered device i, of found device i: false for i out of
 * range (*out untouched). Two devices of one model carry one name: a list
 * that must tell them apart, or match a row to an event's peer, uses this. */
bool s3bt_saved_addr(int i, s3bt_addr_t *out);
bool s3bt_found_addr(int i, s3bt_addr_t *out);
/* True once a scan has completed since start (to tell "no devices found"
 * from "not searched yet"). */
bool s3bt_searched(void);

/* True while an A2DP stream is open and taking PCM. */
extern volatile bool s3bt_streaming;

/* Output volume, 0..100 percent, applied inside the SBC encoder's analysis
 * (its coefficients are rescaled when it changes; the PCM is not touched).
 * The library does not change it on AVRCP events: the app decides. */
int s3bt_volume(void);
void s3bt_set_volume(int percent);

/* Set the maximum lag in milliseconds. A shorter limit reduces latency at the cost of
 * skipping more PCM during stalls. A longer limit allows the link to catch up.
 * CONFIG_S3BT_MAX_LAG_MS defaults to 600. This setting can change during playback. */
void s3bt_set_max_lag_ms(unsigned ms);
unsigned s3bt_max_lag_ms(void);

/* ---- PCM in ----
 *
 * The producer gives 16-bit PCM, mono or stereo (interleaved), at any rate
 * from 4 kHz to 48 kHz. The library converts it to the rate the sink chose
 * (16, 32, 44.1 or 48 kHz; fixed point: box average down, linear up) and to
 * stereo and encodes it with the volume applied. Two ways to feed it:
 *
 * Pull (no extra task or timer): the encoder asks for PCM exactly when it
 * encodes, either into the library's buffer or, with a pointer pull, by
 * reading the producer's own memory (no copy at all). Push: whole batches
 * handed over by buffer exchange (no copy either), for producers that run
 * on their own clock (for example, an I2S input). While a pull source of
 * either kind is set, s3bt_exchange_pcm() is refused.
 *
 * Stereo at the sink's rate reaches the encoder in place, without a pass
 * over the samples, whenever an SBC frame's 128 frames lie contiguous: in
 * a pointer pull's memory, the library's pull buffer or a pushed batch.
 * Anything else (another rate, mono, a fade at a gap, a frame split across
 * two pieces) goes through one conversion pass into the library's buffer.
 * 16-byte aligned frames save the encoder one load in 32 bytes. */

/* Fade a repeated segment of the last audio period out during underflow. Crossfade
 * when PCM resumes or the stream skips ahead. The fade durations are set by
 * CONFIG_S3BT_FADE_IN_MS and CONFIG_S3BT_FADE_OUT_MS.
 *
 * A lead buffer absorbs producer jitter at the cost of an equal delay.
 * Size it for at least two batches, or use zero for just-in-time pulls.
 * The first power-on fixes the capacity. Later changes are capped by that
 * capacity and by the maximum lag minus 20 ms. s3bt_lead_ms returns the
 * effective duration. */
void s3bt_set_lead_ms(unsigned ms);
/* Encode the next media packet in the same wake, one packet ahead of its
 * time (CONFIG_S3BT_ENCODE_AHEAD at start): halves the encoder's wakes and
 * their cold starts when the application shares the core and its caches. */
void s3bt_set_encode_ahead(bool on);
unsigned s3bt_lead_ms(void);

/* Writes up to `frames` frames (frames * channels int16) into `pcm` and
 * returns how many it wrote; fewer means the producer has no more now (the
 * library conceals the gap, fading out, and asks again at the next SBC
 * frame). Called on
 * the "lmp" task, with the radio's timing at stake: must not block or print;
 * the task's stack is in PSRAM. */
typedef size_t (*s3bt_pcm_pull_t)(void *ctx, int16_t *pcm, size_t frames);

/* Pointer pull: returns a pointer to the producer's next frames (interleaved,
 * `channels` int16 each) and sets *got to how many lie there, 1 to `frames`;
 * or NULL (or *got 0) when it has none now (the library conceals the gap,
 * fading out, and asks again at the next SBC frame). Fewer than asked only means the memory
 * ends there (a loop point, a buffer's end): the library asks again at once
 * for the rest. The frames are consumed: the next call returns the ones that
 * follow. The memory must stay readable and unchanged until the next call or
 * until the source is changed or cleared. It may be flash (memory-mapped),
 * PSRAM or internal RAM. For no pass at all give stereo at the sink's rate
 * and the whole request when possible (the library asks for one SBC frame's
 * 128 frames at a time at equal rates).
 * Same context rules as s3bt_pcm_pull_t. */
typedef const int16_t *(*s3bt_pcm_pull_ptr_t)(void *ctx, size_t frames, size_t *got);

/* ---- Quality ----
 *
 * One knob, -2..+2 (0 = "good", the default). Each level is a preset over
 * the codec settings below (the rate: see "Rate"):
 *
 *   level  name     channels       bitpool ceiling      floor (*)
 *   -2     speech   mono first     20, 16 kHz (Rate)    12
 *   -1     lighter  joint stereo   30                   20
 *    0     good     joint stereo   35, adaptive         auto (30 at 44.1/48)
 *   +1     high     joint stereo   the sink's maximum   auto
 *   +2     max      joint stereo   53, also at 16 kHz   35
 *
 * The bitpool always adapts below the ceiling to the link (br_rate.h) and
 * steps down at once when the encoder starves (S3BT_EVT_STARVED): the
 * starvation guard and the link limits are automatic at every level. (*) The
 * floor matters only with the advanced CPU budget (below). "mono first": a
 * mono stream when the sink offers mono (every A2DP sink must), less SBC
 * work and air time; stereo PCM is mixed down. At 16 kHz the ceiling is at
 * most 30 except at +2.
 *
 * Rate: A2DP sinks must take 44.1 and 48 kHz; 16 and 32 kHz are optional.
 * Never above the source: the stream takes the highest rate the sink offers
 * at or below the source's (its own when offered: no conversion pass), and
 * 44.1 kHz only when the sink offers none at or below. A downsample is taken
 * only where it is a net CPU gain (the resampler's pass against the SBC
 * frames saved; measured table in host/br_quality.h): that is 44.1 or
 * 48 kHz to 16 kHz, which level -2 does when the sink offers 16 kHz; at the
 * other levels every downsample of a source at a sink rate is a net loss
 * (48 -> 44.1, 48 or 44.1 -> 32, 32 -> 16), so they keep the source's rate.
 * Only the rates this rule can choose are advertised in the stream
 * endpoint's capabilities (up to the first of 44.1/48 kHz, which every sink
 * takes), so a sink that configures the stream itself cannot pick another.
 * The source is the one set when the codec is configured
 * (s3bt_set_pcm_source[_ptr], or the push format); none set counts as
 * 44.1 kHz.
 *
 * Takes effect at the next codec configuration (the next connection; the
 * bitpool settings at the next stream start). False for a level out of
 * range. */
bool s3bt_set_quality(int level);

/* A ceiling on the bitpool from the application, taken up between media
 * packets at once (0: none). The rate control's own choice still applies
 * below it, and the codec's minimum is never crossed. For an application
 * that must give the radio's CPU back for a while (a film, a heavy scene):
 * a lower bitpool is less encoder work and less air time; step it down as
 * the pressure rises and back up as it goes, never off and on. */
void s3bt_set_bitpool_ceiling(unsigned bitpool);
unsigned s3bt_bitpool_ceiling(void);
int s3bt_quality(void);

/* The library's cost now (all zero before the first stream window). */
void s3bt_get_cost(s3bt_cost_t *cost);

/* Target at most 1..15 SBC frames per media packet (0 restores automatic packing).
 * Applies on stream open or at the next rate window, after any partial
 * packet is complete. Exceeded when needed to preserve airtime. The effective count
 * is in s3bt_cost_t.frames_per_sdu. Returns false above 15. */
bool s3bt_set_batch_frames(unsigned frames);

/* Power-user overrides of the level's preset, field by field: a zero field
 * keeps what the level gives, a nonzero one replaces it. Sample rates are
 * among 16000, 32000, 44100 and 48000 Hz.
 *   min_hz/max_hz   hard bounds on the rate (0 = none). The rate rule above
 *                   picks within them.
 *   preferred_hz    tried first when the sink offers it, before the rate
 *                   rule's order, even above the source's rate (0 = the
 *                   rule).
 *   allow_mono      (default true) false: never mono, also at level -2;
 *                   true: mono first at level -2, otherwise only when the
 *                   sink offers no stereo mode at an allowed rate.
 *   bitpool_min     raises the adaptive bitpool's lower bound (0 = the
 *                   sink's).
 *   bitpool_max     replaces the level's ceiling (0 = the level's); the
 *                   sink's maximum still bounds it; a bitpool_min above the
 *                   level's ceiling raises the ceiling to it.
 *   quality_floor_bitpool  replaces the level's floor (0 = the level's).
 *   cpu_budget_permille    ADVANCED, off by default (0): a soft target for
 *                   the library's own cost, in thousandths of one core. The
 *                   cost is measured always (s3bt_cost_t); with a budget, an
 *                   average of the last 4 windows above it, or one window
 *                   above 1.5x it, steps the bitpool down one step, never
 *                   below the floor (only link delivery and starvation go
 *                   below it); a step up is held while it would pass the
 *                   budget. When even the floor costs more, the stream stays
 *                   at the floor, S3BT_EVT_BUDGET reports it once, and from
 *                   the next codec configuration only rates and modes whose
 *                   modelled cost (SBC and resampler, plus that measured
 *                   rest) fits are offered; the cheapest always stays.
 * Settings the levels never touch keep their own controls at every level:
 * s3bt_set_max_lag_ms, task placement (s3bt_start_ex), memory placement
 * (Kconfig) and volume. Takes effect as s3bt_set_quality does. False when no
 * rate is left, bitpool_min > bitpool_max (both set) or the floor is above
 * 250. */
typedef struct {
    uint32_t min_hz, max_hz, preferred_hz;
    bool allow_mono;
    uint8_t bitpool_min, bitpool_max;
    uint16_t cpu_budget_permille;  /* advanced; 0 = no budget (the default) */
    uint8_t quality_floor_bitpool; /* 0 = the level's */
} s3bt_codec_prefs_t;
bool s3bt_set_codec_prefs(const s3bt_codec_prefs_t *prefs);
void s3bt_get_codec_prefs(s3bt_codec_prefs_t *prefs);

/* Sets (or with pull == NULL clears) the pull source and its format. False
 * for a rate or channel count out of range. May be called at any time, also
 * while streaming: it takes effect at the next SBC frame. */
bool s3bt_set_pcm_source(s3bt_pcm_pull_t pull, void *ctx, uint32_t rate_hz, unsigned channels);

/* The same for a pointer pull source (it replaces any source set by either
 * function; NULL clears). */
bool s3bt_set_pcm_source_ptr(s3bt_pcm_pull_ptr_t pull, void *ctx, uint32_t rate_hz, unsigned channels);

/* The largest push batch: frames * channels must not exceed this. */
#define S3BT_PCM_BATCH_MAX_SAMPLES 960

/* The push batch format: `frames` frames at rate_hz with `channels`
 * channels (frames * channels <= S3BT_PCM_BATCH_MAX_SAMPLES). The default is
 * 441 stereo frames at 44.1 kHz (10 ms). Batches already queued keep the
 * format they were handed over with. */
bool s3bt_set_pcm_format(uint32_t rate_hz, unsigned channels, unsigned frames);

/* Push: hand over one full batch in the current format. While a stream is
 * routed the player keeps it and returns a spare buffer for the next batch
 * (one holding S3BT_PCM_BATCH_MAX_SAMPLES samples, or one of the caller's own
 * earlier buffers: so every buffer handed in must hold a batch of every
 * format used). NULL: no stream is routed, or a pull source is set; the
 * caller still owns its batch. With 8 batches queued the oldest is dropped. */
int16_t *s3bt_exchange_pcm(int16_t *batch);

/* Called synchronously on the "lmp" task when the stream route opens or
 * closes (S3BT_EVT_STREAM follows on the events task). Weak; the default does
 * nothing. Must not block. */
void s3bt_route_changed(bool on);

#ifdef __cplusplus
}
#endif
