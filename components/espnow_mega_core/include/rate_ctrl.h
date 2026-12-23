// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RATE_CTRL_LADDER_LEN      13
#define RATE_CTRL_MAX_HT20_RUNG   7
#define RATE_CTRL_FIRST_HT40_RUNG 8
#define RATE_CTRL_MIN_RTT_SAMPLES 20
#define RATE_CTRL_FAST_RAMP_EPOCHS 6U

typedef struct {
    const char *name;
    bool        is_ht40;
    uint32_t    pkt_us;
    int         min_snr_db;
} rate_ctrl_rung_meta_t;

typedef enum {
    RATE_ACT_HOLD      = 0,
    RATE_ACT_FAST_DOWN = 1,
    RATE_ACT_SLOW_UP   = 2,
    RATE_ACT_BW_DOWN   = 3, /* HT40 -> HT20 transition */
    RATE_ACT_BW_UP     = 4, /* HT20 -> HT40 transition */
} rate_ctrl_action_t;

typedef struct {
    int      rung;
    int      max_rung;
    int      soft_cap_rung;                         /* Learned adaptive ceiling (<= max_rung) */
    bool     allow_ht40;
    int      clean_epochs;
    int      holdoff_epochs;
    uint8_t  fast_ramp_epochs;                      /* Remaining startup/post-hop fast-ramp epochs */
    bool     just_stepped_up;                       /* True for the 1 epoch immediately after SLOW_UP/BW_UP */
    bool     just_probed_down;                      /* True for the 1 epoch immediately after a goodput down-probe */
    bool     last_was_probe_revert;                 /* True when last step reverted a failed up/down probe */
    int      pre_probe_rung;                        /* Known-good rung recorded before up/down probe */
    float    pre_probe_mbps;                        /* Known-good goodput (Mbps) recorded before up/down probe */
    float    probe_tax_debt_mbps;                   /* Unamortized goodput loss (Mbps) from recent failed probes */
    uint8_t  probe_fail_cnt[RATE_CTRL_LADDER_LEN];  /* Consecutive probe failures per rung */
    uint8_t  probe_cooldown[RATE_CTRL_LADDER_LEN];  /* Remaining epochs before re-probing rung */
    uint8_t  down_probe_fail_cnt[RATE_CTRL_LADDER_LEN]; /* Consecutive failed down-probes from rung */
    uint8_t  down_probe_cooldown[RATE_CTRL_LADDER_LEN]; /* Remaining epochs before down-probing from rung */
    uint8_t  down_probe_epochs;                     /* Consecutive under-efficient epochs before down-probe */
    float    rung_ewma_mbps[RATE_CTRL_LADDER_LEN];  /* Per-rung EWMA goodput (Mbps, alpha=0.25) */
    uint16_t rung_ewma_age[RATE_CTRL_LADDER_LEN];   /* Epochs since rung EWMA was last updated */
    uint8_t  gp_rev_epochs;                         /* Consecutive goodput-reversal epochs at current rung */
    uint8_t  cap_fail_cnt[RATE_CTRL_LADDER_LEN];    /* Consecutive probe/goodput-reversal failures per rung */
    uint16_t cap_probe_timer;                       /* Epochs remaining before re-probing soft_cap_rung + 1 */
    uint8_t  cap_backoff_stage;                     /* 0: 30 ep (15s), 1: 60 ep (30s), 2: 120 ep (60s) */
    int      cap_snr_db;                            /* Max-power-equivalent SNR (dB) when soft cap was lowered/re-failed */
    float    cap_gp_mbps;                           /* Base rung EWMA goodput when soft cap was lowered/re-failed */
    uint8_t  cap_snr_improve_epochs;                /* Consecutive clean epochs with SNR >= cap_snr_db + 6 dB */
    uint8_t  cap_gp_recover_epochs;                 /* Consecutive clean epochs with goodput >= cap_gp_mbps * 1.25 */
    bool     cap_probe_active;                      /* True while evaluating rung > soft_cap_rung */
    uint8_t  cap_probe_good_epochs;                 /* Consecutive qualifying epochs during cap re-probe */
    uint8_t  cap_probe_bad_epochs;                  /* Consecutive non-qualifying epochs during cap re-probe */
    bool     retry_regime_hint;                     /* One-shot link_obs LINK_OBS_RETRY hint for next step */
    bool     cca_regime_hint;                       /* One-shot link_obs LINK_OBS_CCA hint for next step */
    bool     tpc_probing_hint;                      /* One-shot tx_tpc_is_probing hint for next step */
    /* Counterfactual snapshot of the last low-PER soft-cap strike for 1-epoch external-burst rollback */
    bool     cap_undo_valid;
    uint8_t  cap_undo_rung;
    uint8_t  cap_undo_fail_cnt;
    uint8_t  cap_undo_probe_fail_cnt;
    uint8_t  cap_undo_probe_cooldown;
    uint8_t  cap_undo_backoff_stage;
    int8_t   cap_undo_soft_cap_rung;
    uint16_t cap_undo_probe_timer;
    int      cap_undo_snr_db;
    float    cap_undo_gp_mbps;
    float    cap_undo_failed_gp_mbps;
} rate_ctrl_state_t;

extern const rate_ctrl_rung_meta_t g_rate_ladder_meta[RATE_CTRL_LADDER_LEN];

int      rate_ctrl_choose_initial_rung(int snr_db, bool allow_ht40);
bool     rate_ctrl_rung_is_ht40(int rung);
bool     rate_ctrl_rung_is_64qam(int rung);

/*
 * Rung-scaled TX inflight watermarks (~4-6 ms MAC HW queue floor across all rungs
 * to absorb single-core task preemption without starving the radio, while bounding
 * FIFO latency and staying well within TX_BUFFER_NUM >= 32 across bench/video/still):
 * - rung >= 8 (HT40 MCS4L..MCS7S): 20 / 12 (~3.8-5.5 ms floor, 8-pkt refill burst)
 * - rung 3..7 (HT20 MCS3L..MCS7L): 16 /  8 (~4.1-6.8 ms floor)
 * - rung 1..2 (HT20 MCS1L..MCS2L):  8 /  4 (~4.2-5.4 ms floor)
 * - rung 0    (HT20 MCS0L):         4 /  2 (avoids 25-40 ms FIFO bloat at 6.5 Mbps)
 */
void     rate_ctrl_watermarks(int rung, int *high_wm, int *low_wm);

/* Queue-aware nominal Control RTT baseline: high_wm * pkt_us + 2000 us. */
uint32_t rate_ctrl_ctrl_rtt_ref_us(int rung);
/* Theoretical saturated single-stream goodput ceiling (Mbps) for 1458 B payload from pkt_us. */
float    rate_ctrl_nominal_mbps(int rung);
void     rate_ctrl_init(rate_ctrl_state_t *st, int init_rung, bool allow_ht40);

/* Set hard upper rung cap (clamped to [0, allow_ht40 ? 12 : 7]) and clamp active/soft-cap rungs. */
void     rate_ctrl_set_max_rung(rate_ctrl_state_t *st, int max_rung);

/* Re-arm fast ramp and reset adaptive cap state (e.g. after runtime channel retreat). */
void     rate_ctrl_trigger_fast_ramp(rate_ctrl_state_t *st);

/* Normalize observed SNR to max-power equivalent so TPC power changes do not trigger false cap SNR unlocks. */
int      rate_ctrl_equiv_max_pwr_snr(int snr_db, int8_t tx_pwr_qdbm, int8_t max_pwr_qdbm);

/*
 * Optional one-shot hint from link_obs: set true when the current epoch was classified
 * as LINK_OBS_RETRY (airtime inflation >= 1.5x with low RTT or high HW retry ratio,
 * excluding external CCA). Consumed by the next rate_ctrl_step/step_ex call to allow
 * a reversible 1-epoch down-probe subject to down_probe_cooldown and probe_tax budget.
 */
void     rate_ctrl_note_retry_regime(rate_ctrl_state_t *st, bool retry_regime);

/*
 * Optional one-shot hint from link_obs: set true when the current epoch was classified
 * as LINK_OBS_CCA (external CSMA/CA medium sharing: inflated airtime + elevated RTT p50).
 * Suppresses goodput-reversal/down-probe/soft-cap strikes on any rung while PER < 2%.
 */
void     rate_ctrl_note_cca_regime(rate_ctrl_state_t *st, bool cca_regime);

/*
 * Optional one-shot hint from tx_tpc: set true when the epoch just completed ran under
 * an experimental TX power-backoff probe (`tx_tpc_is_probing`). Prevents a confounded
 * power-cut regression during an up-probe from burning a soft-cap strike or cooldown.
 */
void     rate_ctrl_note_tpc_probing(rate_ctrl_state_t *st, bool tpc_probing);

/*
 * Evaluate one 500 ms epoch with LGI-first ladder, fast startup ramp, fast-down /
 * slow-up hysteresis, exponential probe backoff, and learned adaptive upper-rung cap.
 * - Startup fast ramp (first 6 epochs / 3 s): 1 clean epoch (PER < 2% + SNR margin)
 *   steps up +1 rung (or +2 rungs within the same BW when PER < 1% and SNR allows).
 *   Immediately exits fast ramp on any step-down or probe revert.
 * - Probe revert: if the epoch immediately after SLOW_UP/BW_UP fails (or regresses
 *   < 0.85x pre-probe EWMA), revert directly back to `pre_probe_rung`, set exponential
 *   cooldown (8 -> 16 -> 32 epochs) on the failed target rung, and flag
 *   `last_was_probe_revert` so callers restore pre-probe OLLA instead of poisoning SNR.
 * - Continuous goodput-reversal down-step (requires saturated `goodput_mbps > 0`):
 *   if `goodput_mbps` drops below the best fresh lower rung's EWMA (< 0.80x, or
 *   < 0.90x when RTT p95 > 3 * ref and PER >= 0.5%) for 2 consecutive epochs,
 *   step down to escape hidden MAC HW-retry stalls even when PER < 10%.
 * - Learned soft cap: 2 consecutive probe/goodput-reversal failures on rung `r`
 *   lower `soft_cap_rung` to `r - 1` with exponential re-probe backoff
 *   (30 -> 60 -> 120 epochs = 15s -> 30s -> 60s). When HT40 is allowed, `soft_cap_rung`
 *   never drops below `RATE_CTRL_MAX_HT20_RUNG` (7) so HT20 64-QAM (rungs 5..7)
 *   failures never block the HT20 MCS4L (4) -> HT40 MCS4L (8) shortcut on re-probe.
 *   Re-probe promotes `soft_cap_rung` after 3 clean epochs (PER < 2%) maintaining
 *   >= 0.92x the base rung's EWMA, and unlocks early on either 4 clean epochs with
 *   SNR >= `cap_snr_db + 6 dB` or 6 clean epochs (PER < 1%) with goodput >= `cap_gp_mbps * 1.25`.
 * - `FAST_DOWN`: PER >= 10% (-1 rung), PER >= 35% (-2 rungs), eff_snr < min_snr_db,
 *   or corroborated severe RTT bloat (PER >= 6% AND p95 > 5 * ctrl_rtt_ref_us AND n >= 20).
 * - Steady-state `SLOW_UP`: 4 consecutive clean epochs (PER < 2% AND eff_snr >= next.min_snr_db + 3 dB)
 *   when `probe_cooldown[next] == 0`. Never gated on ctrl_rtt_p95_us.
 */
rate_ctrl_action_t rate_ctrl_step_ex(rate_ctrl_state_t *st,
                                     int eff_snr_db,
                                     float per_pct,
                                     float goodput_mbps,
                                     uint32_t ctrl_rtt_p95_us,
                                     uint32_t ctrl_rtt_samples,
                                     uint32_t ctrl_rtt_ref_us,
                                     int cap_snr_db);

rate_ctrl_action_t rate_ctrl_step(rate_ctrl_state_t *st,
                                  int eff_snr_db,
                                  float per_pct,
                                  float goodput_mbps,
                                  uint32_t ctrl_rtt_p95_us,
                                  uint32_t ctrl_rtt_samples,
                                  uint32_t ctrl_rtt_ref_us);

const char *rate_ctrl_action_name(rate_ctrl_action_t act);

#ifdef __cplusplus
}
#endif
