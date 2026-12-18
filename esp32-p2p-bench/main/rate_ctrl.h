// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RATE_CTRL_LADDER_LEN      9
#define RATE_CTRL_MAX_HT20_RUNG   6
#define RATE_CTRL_FIRST_HT40_RUNG 7
#define RATE_CTRL_MIN_RTT_SAMPLES 20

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
    int     rung;
    int     max_rung;
    bool    allow_ht40;
    int     clean_epochs;
    int     holdoff_epochs;
    bool    just_stepped_up;       /* True for the 1 epoch immediately after SLOW_UP/BW_UP */
    bool    last_was_probe_revert; /* True when last step reverted a failed step-up probe */
    float   pre_probe_mbps;        /* Known-good goodput (Mbps) recorded before step-up probe */
    uint8_t probe_fail_cnt[RATE_CTRL_LADDER_LEN]; /* Consecutive probe failures per rung */
    uint8_t probe_cooldown[RATE_CTRL_LADDER_LEN]; /* Remaining epochs before re-probing rung */
} rate_ctrl_state_t;

extern const rate_ctrl_rung_meta_t g_rate_ladder_meta[RATE_CTRL_LADDER_LEN];

int      rate_ctrl_choose_initial_rung(int snr_db, bool allow_ht40);
bool     rate_ctrl_rung_is_ht40(int rung);

/*
 * Rung-scaled TX inflight watermarks:
 * - rung >= 3 (HT20 MCS3..HT40 MCS7S): 16 / 6 (full pipelining for 14-35+ Mbps)
 * - rung 1..2 (HT20 MCS1..MCS2):        8 / 3 (avoids TX starvation while bounding FIFO)
 * - rung 0    (HT20 MCS0):              4 / 2 (avoids 25-40 ms FIFO bloat at 6.5 Mbps)
 */
void     rate_ctrl_watermarks(int rung, int *high_wm, int *low_wm);

/* Queue-aware nominal Control RTT baseline: high_wm * pkt_us + 2000 us. */
uint32_t rate_ctrl_ctrl_rtt_ref_us(int rung);
void     rate_ctrl_init(rate_ctrl_state_t *st, int init_rung, bool allow_ht40);

/*
 * Evaluate one 500 ms epoch with fast-down / slow-up hysteresis and probe backoff.
 * - Probe revert: if the epoch immediately after SLOW_UP/BW_UP fails, revert ONLY
 *   1 rung back to the known-good rung (never -2 overshoot), set exponential cooldown
 *   (8 -> 16 -> 32 epochs) on the failed target rung, and flag `last_was_probe_revert`
 *   so callers restore pre-probe OLLA instead of poisoning SNR.
 * - `FAST_DOWN`: PER >= 15% (-1 rung), PER >= 35% (-2 rungs), eff_snr < min_snr_db,
 *   or corroborated severe RTT bloat (PER >= 10% AND p95 > 5 * ctrl_rtt_ref_us AND n >= 20).
 * - `SLOW_UP`: 4 consecutive clean epochs (PER < 2% AND eff_snr >= next.min_snr_db + 3 dB)
 *   when `probe_cooldown[next] == 0`. Never gated on ctrl_rtt_p95_us.
 */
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
