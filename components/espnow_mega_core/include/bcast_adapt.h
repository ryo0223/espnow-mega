// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Adaptive broadcast FEC/pace controller (leader-feedback driven, weakest-RX aware).
 * Pure-C core module (host-testable, zero heap allocation).
 *
 * Actuation order (cheapest first):
 *   1. FEC M: 2 -> 3 -> 4 when expected losses/block >= 70% of M (or residual drops > 0).
 *      Step down when < 30% of M with 0 residual drops sustained (hysteresis + min dwell).
 *   2. Pace: widen 220 -> 400 -> 700 us only when losses are bursty (max_loss_run >= 2),
 *      capped so total frame spread stays within the 33 ms 30 FPS budget.
 *   3. MCS downshift signal: only when M == 4 and pace is at max and residual drops persist.
 *   4. Leaderless fallback: after N windows without feedback, decay back to RS(8,2)D2 / 220 us.
 */

#define BCAST_ADAPT_FEC_K_DEFAULT        8U
#define BCAST_ADAPT_FEC_M_MIN            2U
#define BCAST_ADAPT_FEC_M_MAX            4U
#define BCAST_ADAPT_PACE_LEVELS          3U
#define BCAST_ADAPT_PACE_US_0            220U
#define BCAST_ADAPT_PACE_US_1            400U
#define BCAST_ADAPT_PACE_US_2            700U
#define BCAST_ADAPT_MAX_SPREAD_US        30000U /* Leave margin inside 33.3 ms (30 FPS) */
#define BCAST_ADAPT_STEP_UP_RATIO        0.70f  /* >= 70% of M expected losses/block */
#define BCAST_ADAPT_STEP_DOWN_RATIO      0.30f  /* < 30% of M expected losses/block */
#define BCAST_ADAPT_BURST_RUN_THRESH     2U     /* Consecutive missing chunks considered bursty */
#define BCAST_ADAPT_MIN_DWELL_WIN        3U     /* Minimum ~1s windows between steps */
#define BCAST_ADAPT_DOWN_HYST_WIN        3U     /* Sustained clean windows before step-down */
#define BCAST_ADAPT_LEADER_DECAY_WIN     4U     /* Windows without feedback before decay */

typedef struct {
    float    pre_fec_loss_pct; /* Pre-FEC chunk loss rate (%) over ~1s window */
    uint32_t fec_recovered;    /* Chunks recovered by FEC in window */
    uint32_t residual_drops;   /* Incomplete frames dropped in window */
    int8_t   rssi_dbm;         /* Leader RSSI (dBm) */
    uint8_t  max_loss_run;     /* Max consecutive missing chunks observed in window */
    uint16_t est_chunks;       /* Estimated packets/frame (data + parity) for spread cap */
    bool     has_feedback;     /* True if leader feedback received within timeout */
} bcast_adapt_input_t;

typedef struct {
    uint8_t  fec_k;
    uint8_t  fec_m;
    uint8_t  pace_level;       /* 0=220us, 1=400us, 2=700us */
    uint32_t pace_us;          /* Effective inter-packet pace after frame-spread cap */
    uint8_t  dwell_win;        /* Windows since last FEC M step */
    uint8_t  pace_dwell_win;   /* Windows since last pace step */
    uint8_t  clean_win;        /* Consecutive clean windows for M step-down */
    uint8_t  unburst_win;      /* Consecutive non-bursty windows for pace step-down */
    uint8_t  no_fb_win;        /* Consecutive windows without leader feedback */
    bool     leader_active;
    bool     want_mcs_down;    /* True only when M=4 + max pace still sees residual drops */
    uint32_t steps_up;
    uint32_t steps_down;
} bcast_adapt_state_t;

void bcast_adapt_init(bcast_adapt_state_t *st, uint8_t fec_k);
bool bcast_adapt_update(bcast_adapt_state_t *st, const bcast_adapt_input_t *in);
uint32_t bcast_adapt_pace_for_level(uint8_t level, uint16_t est_chunks);

#ifdef __cplusplus
}
#endif
