// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "pi_rx_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * VRRP-style soft-state Aggregator Election + Warm Vice-Head ("DVHB" v2) for 2..8 RX LAN.
 *
 * Design:
 * - Zero quorum requirement: works cleanly from N=8 down to N=2 and N=1.
 * - Priority tiers (configured via --agg-prio; default 100 in elect mode, 0 in forward):
 *   recommended X390=200 > Radxa Zero 3W=150 > Pi 3A+=100 > Pi Zero 2 W=50;
 *   0 = forward-only node (never becomes MASTER or VICE). Tie-break: lowest node_id.
 * - MASTER emits 100 ms DIV_HB multicast heartbeats and designates the highest-priority
 *   backup as warm VICE plus one TX-capable node as rf_leader_id (LBP-style).
 * - Non-preemptive (sticky) by default: a higher-priority node booting/rejoining enters
 *   as VICE rather than disrupting live FPV output.
 * - Fast deterministic failover: VICE promotes after 300 ms (3 missed heartbeats);
 *   other BACKUPs use strictly monotonic skew (350 ms + (255 - prio)*8 + node_id) so
 *   higher priority strictly beats lower priority for every custom priority 1..255.
 * - 32-bit non-zero per-process boot token (`instance_id`) in every 28-byte DIV_HB v2
 *   packet solves both self-loopback / duplicate node_id detection and reboot recovery
 *   even when the first post-reboot heartbeat (seq=1) is lost, while blocking replayed
 *   heartbeats from a previously handed-off instance.
 * - Note: DIV_HB is unauthenticated and intended for a trusted local LAN segment.
 */

#define PI_RX_HB_MAGIC             0x44564842U /* "DVHB" */
#define PI_RX_HB_VERSION           2U
#define PI_RX_MCAST_GROUP_DEF      "239.255.57.1"
#define PI_RX_HB_DEFAULT_PORT      5701
#define PI_RX_NODE_NONE            0xFFU

/* Recommended hardware priority tiers (configured explicitly via --agg-prio) */
#define PI_RX_PRIO_FORWARD_ONLY    0U
#define PI_RX_PRIO_PI_ZERO2W       50U
#define PI_RX_PRIO_PI_3APLUS       100U
#define PI_RX_PRIO_RADXA_ZERO3W    150U
#define PI_RX_PRIO_X390            200U

/* Flags carried in pi_rx_div_hb_t.flags */
#define PI_RX_HB_FLAG_RF_TX_CAP    (1U << 0) /* Node can send unicast VID_MSG_FEEDBACK to TX */
#define PI_RX_HB_FLAG_NON_PREEMPT  (1U << 1) /* Sticky non-preemptive election mode */
#define PI_RX_HB_FLAG_HANDOFF      (1U << 2) /* Graceful master step-down / immediate handoff */

/* Timing defaults (milliseconds) */
#define PI_RX_HB_MASTER_INTV_MS    100U  /* Active MASTER heartbeat interval */
#define PI_RX_HB_PEER_INTV_MS      1000U /* Non-master presence + RF health heartbeat */
#define PI_RX_HB_VICE_TIMEOUT_MS   300U  /* 3 missed MASTER heartbeats -> VICE promotes */
#define PI_RX_HB_BACKUP_GUARD_MS   50U   /* Extra guard so BACKUP never beats live VICE */
#define PI_RX_HB_PEER_EXPIRE_MS    3000U /* Expire peer after 3 missed 1 Hz presence HBs */
#define PI_RX_RF_LEADER_HYST_X10   20U   /* +2.0% loss hysteresis before switching rf_leader */

typedef enum {
    PI_RX_ROLE_FORWARD = 0, /* agg_prio == 0: forward-only */
    PI_RX_ROLE_BACKUP  = 1, /* Eligible standby; DIV1 unsubscribed */
    PI_RX_ROLE_VICE    = 2, /* Warm standby: DIV1 subscribed & decoded muted */
    PI_RX_ROLE_MASTER  = 3, /* Active aggregator: DIV1 subscribed & output enabled */
} pi_rx_elect_role_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;         /* PI_RX_HB_MAGIC ("DVHB") */
    uint8_t  version;       /* PI_RX_HB_VERSION (2) */
    uint8_t  node_id;       /* Sender node ID (0..PI_RX_MAX_NODES-1) */
    uint8_t  agg_prio;      /* 0=forward-only, 1..255=aggregator priority */
    uint8_t  role;          /* pi_rx_elect_role_t */
    uint8_t  flags;         /* PI_RX_HB_FLAG_* */
    int8_t   rx_rssi_dbm;   /* Latest/EMA RF RSSI (dBm; 0 if unavailable) */
    uint16_t rx_loss_x10;   /* Recent chunk loss % * 10 (0..1000) */
    uint8_t  master_id;     /* Known MASTER node_id (PI_RX_NODE_NONE if none) */
    uint8_t  vice_id;       /* MASTER-designated VICE node_id (PI_RX_NODE_NONE if none) */
    uint8_t  rf_leader_id;  /* MASTER-designated RF feedback leader (PI_RX_NODE_NONE if none) */
    uint8_t  reserved;      /* 0 */
    uint32_t epoch;         /* Monotonic master election epoch */
    uint32_t seq;           /* Per-sender monotonic sequence number */
    uint32_t instance_id;   /* Non-zero 32-bit per-process boot token (dup-ID & reboot tracking) */
} pi_rx_div_hb_t;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(pi_rx_div_hb_t) == 28U, "pi_rx_div_hb_t must be 28B");
#endif

typedef struct {
    bool     alive;
    bool     has_seq;
    bool     has_instance;
    bool     handoff_active;
    uint8_t  node_id;
    uint8_t  agg_prio;
    uint8_t  role;
    uint8_t  flags;
    int8_t   rx_rssi_dbm;
    uint16_t rx_loss_x10;
    uint32_t last_seen_ms;
    uint32_t last_epoch;
    uint32_t last_seq;
    uint32_t instance_id;
    uint32_t handoff_instance_id;
    uint32_t handoff_epoch;
} pi_rx_elect_peer_t;

typedef struct {
    uint8_t            node_id;
    uint8_t            agg_prio;
    bool               rf_tx_cap;
    bool               non_preemptive;
    uint32_t           instance_id;

    pi_rx_elect_role_t role;
    uint8_t            master_id;
    uint8_t            vice_id;
    uint8_t            rf_leader_id;
    uint32_t           epoch;
    uint32_t           tx_seq;

    uint32_t           last_master_hb_ms;
    uint32_t           last_tx_hb_ms;
    bool               has_sent_hb;
    bool               dup_node_id_conflict;

    int8_t             local_rssi_dbm;
    uint16_t           local_loss_x10;

    uint32_t           promotions;
    uint32_t           demotions;
    uint32_t           split_brain_resolved;
    uint32_t           handoffs;
    uint32_t           stale_hb_dropped;
    uint32_t           dup_node_id_detected;
    uint32_t           dup_peer_detected;

    pi_rx_elect_peer_t peers[PI_RX_MAX_NODES];
} pi_rx_elect_state_t;

/* Wire encode / decode for 28-byte DIV_HB v2 datagrams (with semantic role/prio validation). */
size_t pi_rx_div_hb_encode(uint8_t *out, size_t out_cap, const pi_rx_div_hb_t *hb);
bool   pi_rx_div_hb_decode(const uint8_t *pkt, size_t pkt_len, pi_rx_div_hb_t *hb_out);

/* Human-readable role string ("FORWARD", "BACKUP", "VICE", "MASTER"). */
const char *pi_rx_elect_role_name(pi_rx_elect_role_t role);

/* Compute strictly monotonic deterministic failover timeout (ms) for a given role/priority/node_id. */
uint32_t pi_rx_elect_failover_timeout_ms(pi_rx_elect_role_t role, uint8_t agg_prio, uint8_t node_id);

/* Initialize election state machine for local node (auto-assigns a non-zero 32-bit instance_id). */
void pi_rx_elect_init(pi_rx_elect_state_t *st,
                      uint8_t node_id,
                      uint8_t agg_prio,
                      bool rf_tx_cap,
                      bool non_preemptive,
                      uint32_t now_ms);

/* Override local non-zero 32-bit per-process instance_id (0 is mapped to 1). */
void pi_rx_elect_set_instance_id(pi_rx_elect_state_t *st, uint32_t instance_id);

/* Update local RF telemetry reported in outgoing DIV_HB packets. */
void pi_rx_elect_set_local_rf(pi_rx_elect_state_t *st, int8_t rssi_dbm, uint16_t loss_x10);

/*
 * Process an incoming DIV_HB heartbeat from another node.
 * Returns true if local role, master_id, vice_id, rf_leader_id, or dup-ID conflict changed.
 */
bool pi_rx_elect_on_hb(pi_rx_elect_state_t *st, const pi_rx_div_hb_t *hb, uint32_t now_ms);

/*
 * Advance timers (peer expiry, failover promotion, periodic HB cadence).
 * Returns true and populates `hb_out` whenever a DIV_HB packet should be multicast now.
 */
bool pi_rx_elect_tick(pi_rx_elect_state_t *st, uint32_t now_ms, pi_rx_div_hb_t *hb_out);

/*
 * Build a graceful handoff DIV_HB (PI_RX_HB_FLAG_HANDOFF) when MASTER is shutting down
 * so VICE promotes immediately without waiting for the 300 ms timeout.
 * Returns true if local node was MASTER and `hb_out` was populated.
 */
bool pi_rx_elect_build_handoff(pi_rx_elect_state_t *st, pi_rx_div_hb_t *hb_out);

/* True when node should subscribe to DIV1 multicast and run pi_rx_feed_fvi2_from_node() (MASTER or warm VICE). */
bool pi_rx_elect_should_subscribe_div1(const pi_rx_elect_state_t *st);

/* True when node should emit decoded MJPEG frames to stdout/UDP sink (MASTER only). */
bool pi_rx_elect_should_emit_output(const pi_rx_elect_state_t *st);

/* True when node is the elected single RF feedback leader for the broadcast group. */
bool pi_rx_elect_is_rf_leader(const pi_rx_elect_state_t *st);

#ifdef __cplusplus
}
#endif
