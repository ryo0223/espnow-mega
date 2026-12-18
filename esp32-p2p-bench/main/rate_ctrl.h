// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RATE_CTRL_LADDER_LEN      8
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
    int  rung;
    int  max_rung;
    bool allow_ht40;
    int  clean_epochs;
    int  holdoff_epochs;
} rate_ctrl_state_t;

extern const rate_ctrl_rung_meta_t g_rate_ladder_meta[RATE_CTRL_LADDER_LEN];

int      rate_ctrl_choose_initial_rung(int snr_db, bool allow_ht40);
bool     rate_ctrl_rung_is_ht40(int rung);
uint32_t rate_ctrl_ctrl_rtt_ref_us(int rung);
void     rate_ctrl_init(rate_ctrl_state_t *st, int init_rung, bool allow_ht40);

/*
 * Evaluate one 500 ms epoch with fast-down / slow-up hysteresis.
 * - `ctrl_rtt_p95_us`: rolling 2.0 s control PING/PONG RTT p95 (us)
 * - `ctrl_rtt_samples`: number of valid samples in the rolling 2.0 s window
 * - `ctrl_rtt_ref_us`: reference control RTT baseline (0 disables RTT gating, e.g. legacy RX)
 *   When `ctrl_rtt_ref_us > 0` and `ctrl_rtt_samples < RATE_CTRL_MIN_RTT_SAMPLES` (20):
 *     - RTT bloat fast-down is suppressed
 *     - Slow-up is held pending sufficient samples
 */
rate_ctrl_action_t rate_ctrl_step(rate_ctrl_state_t *st,
                                  int eff_snr_db,
                                  float per_pct,
                                  uint32_t ctrl_rtt_p95_us,
                                  uint32_t ctrl_rtt_samples,
                                  uint32_t ctrl_rtt_ref_us);

const char *rate_ctrl_action_name(rate_ctrl_action_t act);

#ifdef __cplusplus
}
#endif
