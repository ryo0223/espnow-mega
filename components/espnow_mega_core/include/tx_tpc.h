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
#define TX_TPC_ABS_MIN_QDBM          40 /* 10.0 dBm absolute floor */
#define TX_TPC_NEAR_MIN_QDBM         52 /* 13.0 dBm near-range floor */
#define TX_TPC_NEAR_MID_QDBM         56 /* 14.0 dBm near-range nominal */
#define TX_TPC_NEAR_MAX_QDBM         60 /* 15.0 dBm near-range ceiling */
#define TX_TPC_DEFAULT_MAX_QDBM      78 /* 19.5 dBm TELEC ceiling */

/*
 * Two-tier RSSI + goodput-gated reversible TPC thresholds:
 * - Desk saturation (> -25 dBm): unambiguously near-field RX overload on any
 *   2.4 GHz radio (side-by-side boards); reduces immediately without waiting for
 *   a goodput probe.
 * - Ambiguous strong-RSSI zone (-52 < RSSI <= -25 dBm): includes -35..-25 dBm
 *   (where 1 m mid-band rendezvous HELLO can land) as well as 1 m ceramic
 *   overpower (-44..-51 dBm) and 5 m high-gain u.FL (-42..-52 dBm).
 *   In this zone, TPC measures a stable baseline at max power, launches a brief
 *   2-epoch reversible probe into 15.0 dBm, and keeps reduced power ONLY if
 *   goodput improves by >= 5%; otherwise reverts to max power with exponential
 *   backoff (30 -> 60 -> 120 epochs) and early unlock on +6 dB RSSI rise.
 * - Restore: <= -64 dBm for 2 updates (or <= -70 dBm immediately), goodput
 *   regression (< 0.80x baseline) inside the -56..-63 dBm deadband, or severe
 *   sustained goodput collapse (< 0.70x baseline for 6 epochs / ~3 s) anywhere
 *   outside unambiguous desk saturation (> -25 dBm).
 */
#define TX_TPC_SAT_RSSI_DBM          (-25)
#define TX_TPC_CROSS_CH_SAT_MARGIN_DB 4    /* Inter-channel variance margin for cross-hop HELLO overload seed */
#define TX_TPC_REDUCE_RSSI_DBM       (-52)
#define TX_TPC_DEADBAND_CHECK_DBM    (-56)
#define TX_TPC_RESTORE_RSSI_DBM      (-64)
#define TX_TPC_FAST_RESTORE_RSSI_DBM (-70)
#define TX_TPC_RESTORE_HOLD_COUNT    2U
#define TX_TPC_BASE_EPOCHS_REQ       4U    /* 2.0 s stable baseline so startup/MCS changes don't confound probe */
#define TX_TPC_BASE_STABLE_LOW       0.70f /* Restart baseline if goodput swings > -30% / +35% */
#define TX_TPC_BASE_STABLE_HIGH      1.35f
#define TX_TPC_PROBE_EPOCHS_REQ      2U
#define TX_TPC_PROBE_GAIN_RATIO      1.05f
#define TX_TPC_REDUCED_REGRESS_RATIO 0.80f
#define TX_TPC_REDUCED_SEVERE_RATIO  0.70f /* Severe collapse (< 0.70x base) reverts outside desk_sat */
#define TX_TPC_REDUCED_SEVERE_COUNT  6U    /* 6 consecutive epochs (~3.0 s at 500 ms) avoids transient flapping */
#define TX_TPC_STEP_FURTHER_RSSI_DBM (-44) /* Only step below 15 dBm if post-reduction RSSI stays >= -44 dBm */
#define TX_TPC_PROBE_BASE_COOLDOWN   30U /* 15s -> 30s (60) -> 60s (120) at 500 ms epoch */
#define TX_TPC_PROBE_MAX_STAGE       2U
#define TX_TPC_PROBE_UNLOCK_DB       6

/*
 * Coupled 64-QAM rate+power PA-EVM backoff probe (hardware- and placement-agnostic):
 * - Clean-PA boards run 64-QAM at full max_pwr with zero backoff.
 * - Only when a 64-QAM rung regresses at low PER (< 10%) despite >= 8 dB thermal
 *   SNR margin above its min_snr_db does TX arm a relative -4.0 dB (16 qdBm) backoff
 *   probe scoped to `rung >= prev_rung` (healthy lower 64-QAM rungs keep max_pwr).
 * - If the target 64-QAM rung holds at backed-off power, lock Stage 1 for
 *   `rung >= qam64_stage1_rung` (releasing on lower rungs, MCS0..4, or thermal dip).
 * - If 64-QAM still fails at backed-off power, abort and back off 30 -> 60 -> 120 ep.
 */
#define TX_TPC_64QAM_BACKOFF_QDBM        16    /* Stage 1: relative -4.0 dB PA backoff from max_pwr */
#define TX_TPC_64QAM_BACKOFF2_QDBM       26    /* Stage 2: relative -6.5 dB near-range PA/RX backoff */
#define TX_TPC_64QAM_TRIGGER_MARGIN_DB   8     /* Stage 1: eff_snr >= min_snr + 8 dB -> EVM-limited */
#define TX_TPC_64QAM_TRIGGER2_MARGIN_DB  12    /* Stage 2: eff_snr >= min_snr + 12 dB -> near-range compression */
#define TX_TPC_64QAM_ARM_MARGIN_DB       4     /* Pre-backoff eff_snr >= min_snr + 4 dB -> safe to cut 4 dB */
#define TX_TPC_64QAM_RELEASE_MARGIN_DB   0     /* Post-backoff eff_snr < min_snr -> thermal-limited (4 dB hyst) */
#define TX_TPC_64QAM_RELEASE_EPOCHS      2U    /* Debounce 2 consecutive low-SNR epochs before releasing LOCKED */
#define TX_TPC_64QAM_MAX_PER_PCT         10.0f /* Low-PER hidden HW-retry signature */
#define TX_TPC_64QAM_BASE_COOLDOWN       30U   /* 30 -> 60 -> 120 epochs on failed probe */
#define TX_TPC_64QAM_MAX_STAGE           2U

typedef enum {
    TX_TPC_64QAM_IDLE    = 0,
    TX_TPC_64QAM_ARMED   = 1,
    TX_TPC_64QAM_PROBING = 2,
    TX_TPC_64QAM_LOCKED  = 3,
} tx_tpc_64qam_state_t;

typedef enum {
    TX_TPC_MODE_MAX     = 0,
    TX_TPC_MODE_PROBING = 1,
    TX_TPC_MODE_REDUCED = 2,
} tx_tpc_mode_t;

typedef struct {
    int8_t        max_pwr_qdbm;
    int8_t        peer_pwr_qdbm;  /* Latest RX-coordinated target power (follower) */
    int8_t        cur_pwr_qdbm;
    int8_t        last_rssi_dbm;
    int16_t       rssi_ewma_q4;   /* Smoothed peer RSSI in 1/16 dBm (alpha = 1/4) */
    uint8_t       weak_count;     /* Consecutive weak-RSSI updates while reduced */
    uint8_t       degrade_count;  /* Consecutive goodput-degraded epochs while reduced */
    uint8_t       base_epochs;    /* Consecutive baseline epochs at max power in probe zone */
    uint8_t       probe_epochs;   /* Epochs elapsed in current reversible probe */
    uint8_t       probe_stage;    /* Exponential backoff stage (0..2) after failed probes */
    uint16_t      probe_cooldown; /* Remaining epochs before next reversible probe */
    int8_t        fail_rssi_dbm;  /* Smoothed RSSI when last probe reverted */
    float         base_mbps;      /* Baseline goodput (Mbps) measured at max power */
    tx_tpc_mode_t mode;
    bool          rssi_valid;
    bool          enabled;
    tx_tpc_64qam_state_t qam64_state;    /* Coupled 64-QAM PA-backoff probe state */
    uint16_t             qam64_cooldown; /* Backoff epochs after failed 64-QAM power probe */
    uint8_t              qam64_stage;    /* Exponential backoff stage (0..2) */
    uint8_t              qam64_low_snr_cnt; /* Consecutive thermal-limited epochs in LOCKED */
    uint8_t              qam64_level;            /* 0=none, 1=-4.0 dB, 2=-6.5 dB */
    uint8_t              qam64_prev_level;       /* Previous confirmed level to restore on failed probe */
    int8_t               qam64_stage1_rung;      /* Min rung where Stage 1 (-4.0 dB) applies */
    int8_t               qam64_prev_stage1_rung; /* Previous confirmed Stage 1 min rung */
    int8_t               qam64_stage2_rung;      /* Min rung where Stage 2 (-6.5 dB) applies */
    int8_t               cur_rung;          /* Latest active TX rate rung */
    bool                 is_64qam;       /* Active TX modulation is 64-QAM (MCS5..7) */
    bool                 reduced;        /* True when cur_pwr_qdbm < max_pwr_qdbm */
    bool                 cca_regime_hint; /* One-shot LINK_OBS_CCA hint for next tx_tpc_on_rate_step */
    bool          hw_applied;
} tx_tpc_state_t;

/* Initialize TPC state. `max_pwr_qdbm` is clamped to [40, 78] (10.0..19.5 dBm). */
void   tx_tpc_init(tx_tpc_state_t *st, int8_t max_pwr_qdbm, bool enabled);

/*
 * Coordinator update with RX goodput telemetry (Mbps; pass 0.0f when idle/handshake).
 * Returns the new TX power in quarter-dBm; sets `*changed = true` if power changed.
 */
int8_t tx_tpc_update_ex(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                        float goodput_mbps, bool *changed);

/* Backward-compatible RSSI-only wrapper (equivalent to goodput_mbps == 0.0f). */
int8_t tx_tpc_update(tx_tpc_state_t *st, int8_t peer_rssi_dbm, bool *changed);

/*
 * Seed TPC from handshake (HELLO) RSSI without overfitting to ambiguous strong-RSSI links:
 * - If `same_channel` is true: delegates directly to `tx_tpc_update()`.
 * - If `same_channel` is false (rendezvous -> data channel hop): reduces immediately
 *   ONLY for unambiguous cross-channel near-field overload
 *   (`peer_rssi_dbm > TX_TPC_SAT_RSSI_DBM + TX_TPC_CROSS_CH_SAT_MARGIN_DB`), and
 *   otherwise keeps `max_pwr_qdbm` without polluting the data-channel RSSI EWMA.
 */
int8_t tx_tpc_seed_from_handshake(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                                  bool same_channel, bool *changed);

/*
 * Follower sync (TX side adopting peer-coordinated `target_pwr_qdbm` from RX):
 * - If `target_pwr_qdbm` is within [40, 78], adopts it clamped to `max_pwr_qdbm`
 *   (when enabled). If `target_pwr_qdbm <= 0` (legacy peer), falls back to
 *   `tx_tpc_update(st, peer_rssi_dbm, changed)`.
 * - If disabled: holds `max_pwr_qdbm`.
 */
int8_t tx_tpc_sync_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                          int8_t peer_rssi_dbm, bool *changed);

/*
 * Coupled 64-QAM rate+power probe step (TX follower, called every rate_ctrl epoch):
 * Observes (prev_rung -> new_rung, eff_snr_db, per_pct) and probes/locks a relative
 * -4.0 dB PA backoff only when 64-QAM regresses despite ample thermal SNR margin.
 */
/*
 * Optional one-shot hint from link_obs: set true when the current epoch was classified
 * as LINK_OBS_CCA so external medium-sharing step-downs do not falsely arm 64-QAM
 * PA-EVM power-backoff probes. Consumed by the next tx_tpc_on_rate_step().
 */
void   tx_tpc_note_cca_regime(tx_tpc_state_t *st, bool cca_regime);

int8_t tx_tpc_on_rate_step(tx_tpc_state_t *st, int prev_rung, int new_rung,
                           int eff_snr_db, float per_pct, bool *changed);

/* Reset state back to `max_pwr_qdbm` (e.g. on link drop / rendezvous return). */
int8_t tx_tpc_reset(tx_tpc_state_t *st, bool *changed);

/* Accessors */
int8_t tx_tpc_current(const tx_tpc_state_t *st);
int8_t tx_tpc_smoothed_rssi(const tx_tpc_state_t *st);
bool   tx_tpc_is_reduced(const tx_tpc_state_t *st);
bool   tx_tpc_is_probing(const tx_tpc_state_t *st);

#ifdef ESP_PLATFORM
/* Coordinator apply with RX goodput telemetry (Mbps; 0.0f if idle/handshake). */
bool   tx_tpc_apply_ex(tx_tpc_state_t *st, int8_t peer_rssi_dbm, float goodput_mbps,
                       const char *log_tag, const char *role);

/* RSSI-only coordinator apply wrapper (for handshake / idle). */
bool   tx_tpc_apply(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                    const char *log_tag, const char *role);

/* Apply handshake (HELLO) TPC seed to Wi-Fi hardware (safe across channel hops). */
bool   tx_tpc_apply_handshake(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                              bool same_channel, const char *log_tag, const char *role);

/* Follower apply (TX side): adopt RX-coordinated `target_pwr_qdbm`. */
bool   tx_tpc_apply_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                           int8_t peer_rssi_dbm, const char *log_tag, const char *role);

/* Apply coupled 64-QAM rate+power probe step on TX every rate_ctrl epoch. */
bool   tx_tpc_apply_rate_step(tx_tpc_state_t *st, int prev_rung, int new_rung,
                              int eff_snr_db, float per_pct,
                              const char *log_tag, const char *role);

/* Restore max TX power on link reset and apply to Wi-Fi hardware. */
bool   tx_tpc_apply_reset(tx_tpc_state_t *st, const char *log_tag, const char *role);
#endif

#ifdef __cplusplus
}
#endif
