/* SPDX-License-Identifier: MIT */
/*
 * Bluetooth Classic Link Manager Protocol (LMP) & Security Engine (Core Spec v5.4 Vol 2 Part C & H).
 *
 * Implements:
 *  - Link setup (version, features/ext-features, remote name, host connection, supervision timeout)
 *  - Strict Soft-BR radio guards: role-switch disabled (0x21), EDR 2M/3M disabled, Slave->Master 1-slot
 * (LMP_max_slot=1), Master->Slave 3-slot DH3 (LMP_max_slot_req=3)
 *  - Saved Link Key authentication (SAFER+ E1) with automatic fallback to pairing on 0x06 (Key Missing)
 *  - Secure Simple Pairing (SSP) P-192 ECDH "Just Works" / Numeric Comparison (Initiator & Responder)
 *  - Legacy PIN ("0000" / "1234") pairing (SAFER+ E22 + E21 Combination Key)
 *  - E0 Encryption negotiation & key derivation (SAFER+ E3 using latest E1 ACO + Kc' reduction)
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BR_LMP_GOAL_CONNECT = 0,
    BR_LMP_GOAL_NAME_ONLY = 1,
} br_lmp_goal_t;

/* A remote name request's outstanding request (br_lmp_t.name_step). */
typedef enum {
    BR_LMP_NAME_IDLE = 0,
    BR_LMP_NAME_FEATURES,     /* LMP_features_req */
    BR_LMP_NAME_EXT_FEATURES, /* LMP_features_req_ext, page 1 (the peer's host features, as a phone asks) */
    BR_LMP_NAME_NAME,         /* LMP_name_req at name_offset */
} br_lmp_name_step_t;

/* Ticks (br_lmp_on_tick, about 500 ms) a remote name request's step waits for its answer before the one
 * retry, and again before giving up: with the page this keeps a device to about 3 s. */
#define BR_LMP_NAME_WAIT_TICKS 2u

/* Sniff mode (Core Vol 2 Part B 8.7, Part C 4.5.3). Intervals in slots (625 us); Tsniff and Dsniff even.
 * init2: timing control flag "initialization 2" (the central's CLK27 was 1 when the anchors were fixed). */
typedef struct {
    bool init2;
    uint16_t d, t, attempt, timeout;
} br_sniff_params_t;

typedef enum {
    BR_SNIFF_OFF = 0,
    BR_SNIFF_REQUESTED, /* our LMP_sniff_req is out */
    BR_SNIFF_ON,        /* agreed (the radio enters at once or at the baseband ACK of our LMP_accepted) */
} br_sniff_state_t;

typedef enum {
    BR_SNIFF_EV_STAGE,   /* our LMP_accepted for these parameters is queued: enter at its baseband ACK */
    BR_SNIFF_EV_ENTER,   /* the peer accepted these parameters: enter now */
    BR_SNIFF_EV_REFUSED, /* the peer refused our request (params NULL) */
} br_sniff_event_t;

typedef struct {
    void *ctx;
    void (*send_lmp)(void *ctx, const uint8_t *pdu, uint8_t len);
    void (*start_encryption)(void *ctx, const uint8_t en_rand[16], const uint8_t kc_prime[16]);
    void (*random_bytes)(void *ctx, uint8_t *out, size_t len);
    void (*on_remote_name)(void *ctx, const char *name_utf8);
    void (*on_link_key)(void *ctx, const uint8_t peer_bdaddr[6], const uint8_t link_key[16]);
    void (*on_setup_done)(void *ctx, bool ok, uint8_t err_reason);
    /* How many slots the peer lets our ACL packets take (Core Spec Vol 2 Part C 4.1.10: 1 after a new
     * connection). why: 0 the peer sent LMP_max_slot, 1 it accepted our LMP_max_slot_req, 2 it refused it
     * (slots unchanged, err = its reason). */
    void (*on_peer_max_slots)(void *ctx, uint8_t slots, uint8_t why, uint8_t err);
    /* Sniff support. NULL: the sniff feature bit stays clear and every LMP_sniff_req is refused. Otherwise it
     * judges the peer's LMP_sniff_req: return 1 to accept *p as is, 0 to answer with *p as modified (our own
     * LMP_sniff_req, same transaction), -1 to refuse. */
    int (*sniff_policy)(void *ctx, br_sniff_params_t *p);
    /* The sniff state changes (see br_sniff_event_t). Called before the PDU that causes it is queued. Leaving
     * sniff needs no call: the radio leaves at the baseband ACK of LMP_unsniff_req or of LMP_accepted for it.
     */
    void (*on_sniff)(void *ctx, br_sniff_event_t ev, const br_sniff_params_t *p);
    /* Encryption stops (the peer asked: LMP_encryption_mode_req 0). stage 0: our LMP_stop_encryption_req is
     * about to be queued (it goes out encrypted; the reply may come plain); stage 1: the peer accepted it,
     * both directions are plain. NULL: such a request is refused. */
    void (*stop_encryption)(void *ctx, int stage);
} br_lmp_ops_t;

typedef struct br_lmp {
    br_lmp_ops_t ops;
    br_lmp_goal_t goal;
    bool is_slave_sim; /* True for a simulated peripheral in protocol tests. */

    uint8_t local_bdaddr[6];
    uint8_t peer_bdaddr[6];
    char local_name[64];
    char pin_code[16];
    uint8_t pin_len;

    bool has_link_key;
    uint8_t link_key[16];
    bool has_aco;
    uint8_t latest_aco[12];

    /* Peer capabilities */
    bool peer_feat_rcvd;
    bool peer_ext_feat_rcvd;
    bool peer_ssp_ctrl;
    bool peer_ssp_host;
    bool peer_afh_slave;
    bool peer_sniff;                /* features page 0 byte 0 bit 7 */
    uint8_t peer_feat0;             /* features page 0 byte 0 (bit 0 3-slot, bit 1 5-slot packets) */
    uint8_t sniff_state;            /* br_sniff_state_t */
    br_sniff_params_t sniff;        /* the parameters requested or agreed */
    uint8_t peer_max_slots_allowed; /* 1, 3, or 5 when tx_slots_max is 5 */
    /* The peer's LMP_max_slot_req for more than one slot waits for br_lmp_on_tick (see there). */
    bool peer_slot_req_waiting;
    uint8_t peer_slot_req_tid;

    /* Remote name assembly */
    char remote_name[64];
    uint8_t remote_name_total;
    bool remote_name_done;
    /* A remote name request (BR_LMP_GOAL_NAME_ONLY) goes as a phone's controller does it for
     * HCI_Remote_Name_Request: LMP_features_req, LMP_features_req_ext page 1 when the peer has extended
     * features, then LMP_name_req from offset 0 until the name is whole. name_step is the outstanding request
     * (br_lmp_name_step_t); one that stays unanswered for BR_LMP_NAME_WAIT_TICKS is sent once more (one retry
     * for the whole exchange), and a second silence ends the setup (0x22, LMP response timeout). */
    uint8_t name_step;
    uint8_t name_offset; /* offset of the outstanding LMP_name_req */
    uint8_t name_wait;   /* ticks since the outstanding request went */
    bool name_retried;

    /* Connection & Auth state */
    bool host_conn_sent;
    bool host_conn_accepted;
    bool host_conn_rejected_auth;
    bool auth_started;
    bool authenticated;
    bool defer_pairing; /* no key: send setup_complete and wait for the peer's own pairing (its host may only
                         * accept pairing it started, as macOS does: 0x18 to ours) */
    bool enc_started;
    bool encrypted;
    bool setup_finished;
    uint8_t enc_key_size;
    uint8_t pending_au_rand[16];
    uint8_t expected_sres[4];
    uint8_t pending_aco[12];
    bool waiting_sres;
    uint8_t sres_wait_ticks; /* Local change: ticks (500 ms) an LMP_au_rand has gone unanswered */
    bool peer_setup_done;    /* Local change: the peer's LMP_setup_complete came */
    bool we_setup_done;      /* Local change: ours went */
    bool auth_deferred;      /* Local change: the stored key's challenge waits for both setup_completes */
    bool tried_fallback_pin;

    /* Legacy PIN pairing state */
    bool legacy_active;
    bool legacy_we_initiated;
    uint8_t k_init[16];
    uint8_t lk_rand_local[16];
    uint8_t comb_ka_local[16];
    bool comb_sent;

    /* SSP P-192 ECDH state */
    bool ssp_active;
    bool ssp_we_initiated;
    uint8_t local_iocap[3]; /* [io_cap, oob, auth_req] in LMP wire order (LSO..MSO) */
    uint8_t peer_iocap[3];
    uint8_t priv_d_le[24];
    uint8_t local_pk_le[48]; /* X[24] || Y[24] in LMP little-endian */
    uint8_t peer_pk_le[48];
    uint8_t dhkey_le[24];
    bool dhkey_ready;
    uint8_t tx_encap_idx; /* 0..3 */
    bool tx_encap_hdr_sent;
    bool local_pk_sent;
    uint8_t rx_encap_bytes;
    bool peer_pk_rcvd;

    uint8_t local_nonce_le[16];
    uint8_t peer_nonce_le[16];
    /* Our LMP_io_capability_req was refused with "LMP PDU not allowed": it goes out again when this reaches
     * zero (br_lmp_on_tick), BR_LMP_IOCAP_RETRIES times at most. */
    uint8_t iocap_retry_in;
    uint8_t iocap_retries;

    uint8_t peer_confirm_le[16];
    bool peer_confirm_rcvd;
    bool local_nonce_sent;
    bool peer_nonce_rcvd;
    bool dhkey_check_sent;

    /* Last derived Kc' for inspection/verification */
    uint8_t last_kc_prime[16];

    /* The longest packet we send, set after br_lmp_init (kept by br_lmp_start): 0 or 3, 3-slot packets (DH3);
     * 5, also 5-slot packets (DH5): the 5-slot feature bit is announced, and LMP_max_slot_req asks for 5
     * slots when the peer's features have 5-slot packets, then for 3 if it refuses. */
    uint8_t tx_slots_max;
    uint8_t slot_req; /* the slots our last LMP_max_slot_req asked for (0: none sent) */
} br_lmp_t;

void br_lmp_init(br_lmp_t *lmp, const br_lmp_ops_t *ops, const uint8_t local_bdaddr[6],
                 const char *local_name, const char *pin_code);

void br_lmp_set_link_key(br_lmp_t *lmp, const uint8_t link_key[16]);
void br_lmp_clear_link_key(br_lmp_t *lmp);

/* Starts LMP setup on a newly established ACL link (`0x0B00`). */
void br_lmp_start(br_lmp_t *lmp, const uint8_t peer_bdaddr[6], br_lmp_goal_t goal);

/* Processes an incoming LMP PDU. */
void br_lmp_on_pdu(br_lmp_t *lmp, const uint8_t *pdu, uint8_t len);

/* Notifies LMP engine of controller atomic E0 encryption completion. */
void br_lmp_on_encryption_state(br_lmp_t *lmp, uint8_t status, bool enc_on);

/* Called about twice a second while the link is up, from the context that calls br_lmp_on_pdu: answers what
 * was left waiting so that it does not run as fast as the link allows. */
void br_lmp_on_tick(br_lmp_t *lmp);

/* Central: asks the peer for sniff mode with these parameters. False when sniff is not possible now (setup
 * not finished, the peer lacks the feature, or a sniff transaction or sniff mode is already in progress). */
bool br_lmp_request_sniff(br_lmp_t *lmp, const br_sniff_params_t *p);

/* Leaves sniff mode: sends LMP_unsniff_req. False when the link is not in (or entering) sniff mode. */
bool br_lmp_request_unsniff(br_lmp_t *lmp);

/* Portable NIST P-192 (secp192r1) ECDH primitives (exposed for deterministic vector tests).
 * Coordinates `pk_x_le`, `pk_y_le`, `priv_d_le`, `out_dhkey_x_le` are 24-byte Bluetooth little-endian. */
void br_p192_gen_keypair(const uint8_t rand24_le[24], uint8_t out_priv_d_le[24], uint8_t out_pub_xy_le[48]);
bool br_p192_compute_dhkey(const uint8_t priv_d_le[24], const uint8_t peer_pub_xy_le[48],
                           uint8_t out_dhkey_x_le[24]);

#ifdef __cplusplus
}
#endif
