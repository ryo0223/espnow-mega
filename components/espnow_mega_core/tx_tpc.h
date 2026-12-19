// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#ifdef CONFIG_ESPNOW_MEGA_TPC
#define TX_TPC_DEFAULT_ENABLED true
#else
#define TX_TPC_DEFAULT_ENABLED false
#endif
#else
#define TX_TPC_DEFAULT_ENABLED true
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Quarter-dBm (0.25 dBm/step) power constants */
#define TX_TPC_ABS_MIN_QDBM       40 /* 10.0 dBm absolute floor */
#define TX_TPC_NEAR_MIN_QDBM      52 /* 13.0 dBm near-range floor */
#define TX_TPC_NEAR_MID_QDBM      56 /* 14.0 dBm near-range nominal */
#define TX_TPC_NEAR_MAX_QDBM      60 /* 15.0 dBm near-range ceiling */
#define TX_TPC_DEFAULT_MAX_QDBM   78 /* 19.5 dBm TELEC ceiling */

/*
 * Hysteretic RSSI thresholds (calibrated on peer-reported data-frame RSSI):
 * - 1 m ceramic-antenna links at 19.5 dBm typically measure -44..-51 dBm.
 * - Entry (> -52 dBm) reduces both ends into 13-15 dBm (max 6.5 dB step).
 * - Restore (<= -64 dBm for 2 consecutive updates, or <= -70 dBm immediately)
 *   gives 12 dB hysteresis (> 6.5 dB max step) so neither post-reduction RSSI
 *   nor single-packet multipath fades cause oscillation.
 */
#define TX_TPC_REDUCE_RSSI_DBM       (-52)
#define TX_TPC_RESTORE_RSSI_DBM      (-64)
#define TX_TPC_FAST_RESTORE_RSSI_DBM (-70)
#define TX_TPC_RESTORE_HOLD_COUNT    2U

typedef struct {
    int8_t  max_pwr_qdbm;
    int8_t  cur_pwr_qdbm;
    int8_t  last_rssi_dbm;
    int16_t rssi_ewma_q4;   /* Smoothed peer RSSI in 1/16 dBm (alpha = 1/4) */
    uint8_t weak_count;     /* Consecutive weak-RSSI updates while reduced */
    bool    rssi_valid;
    bool    enabled;
    bool    reduced;
    bool    hw_applied;
} tx_tpc_state_t;

/* Initialize TPC state. `max_pwr_qdbm` is clamped to [40, 78] (10.0..19.5 dBm). */
void   tx_tpc_init(tx_tpc_state_t *st, int8_t max_pwr_qdbm, bool enabled);

/*
 * Coordinator update (RX side measuring TX data-frame RSSI):
 * - Smooths `peer_rssi_dbm` with EWMA (alpha = 1/4) to reject single-packet fades.
 * - If disabled: holds `max_pwr_qdbm` and sets `reduced = false`.
 * - If smoothed RSSI > -52 dBm: enters/holds reduced state in 13-15 dBm (52..60 qdBm),
 *   clamped to `max_pwr_qdbm`.
 * - If reduced and smoothed RSSI <= -64 dBm for 2 consecutive updates (or <= -70 dBm
 *   immediately): restores `max_pwr_qdbm`.
 * - Otherwise (deadband -64..-52 dBm): holds current power without oscillation.
 * Returns the new TX power in quarter-dBm; sets `*changed = true` if power changed.
 */
int8_t tx_tpc_update(tx_tpc_state_t *st, int8_t peer_rssi_dbm, bool *changed);

/*
 * Follower sync (TX side adopting peer-coordinated `target_pwr_qdbm` from RX):
 * - Guarantees TX and RX stay synchronized even if control frames are lost or
 *   ACK RSSI differs from data-frame RSSI.
 * - If `target_pwr_qdbm` is within [40, 78], adopts it clamped to `max_pwr_qdbm`
 *   (when enabled). If `target_pwr_qdbm <= 0` (legacy peer), falls back to
 *   `tx_tpc_update(st, peer_rssi_dbm, changed)`.
 * - If disabled: holds `max_pwr_qdbm`.
 */
int8_t tx_tpc_sync_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                          int8_t peer_rssi_dbm, bool *changed);

/* Reset state back to `max_pwr_qdbm` (e.g. on link drop / rendezvous return). */
int8_t tx_tpc_reset(tx_tpc_state_t *st, bool *changed);

/* Accessors */
int8_t tx_tpc_current(const tx_tpc_state_t *st);
int8_t tx_tpc_smoothed_rssi(const tx_tpc_state_t *st);
bool   tx_tpc_is_reduced(const tx_tpc_state_t *st);

#ifdef ESP_PLATFORM
/*
 * Coordinator apply (RX side): update TPC from `peer_rssi_dbm`, apply
 * `esp_wifi_set_max_tx_power()` when changed or not yet applied, and log.
 */
bool   tx_tpc_apply(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                    const char *log_tag, const char *role);

/*
 * Follower apply (TX side): adopt RX-coordinated `target_pwr_qdbm`, apply
 * `esp_wifi_set_max_tx_power()` when changed or not yet applied, and log.
 */
bool   tx_tpc_apply_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                           int8_t peer_rssi_dbm, const char *log_tag, const char *role);

/* Restore max TX power on link reset and apply to Wi-Fi hardware. */
bool   tx_tpc_apply_reset(tx_tpc_state_t *st, const char *log_tag, const char *role);
#endif

#ifdef __cplusplus
}
#endif
