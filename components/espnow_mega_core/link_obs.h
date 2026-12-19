// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Zero-hot-path-cost epoch-level link observability (TX airtime inflation +
 * optional HW retry ratio + bottleneck regime classification).
 *
 * Runs once per 500 ms epoch using counters already maintained by the TX loop
 * and 10 Hz RTT probe — zero per-packet callbacks, zero promiscuous mode,
 * zero per-packet logging.
 */

#define LINK_OBS_INFL_THRESH          1.50f /* actual_pkt_us / ideal_pkt_us >= 1.5x => inflated */
#define LINK_OBS_LOSS_PER_PCT         5.0f  /* Visible post-retry loss regime */
#define LINK_OBS_HW_RETRY_PCT_THRESH  15.0f /* Optional C6 HW retry % threshold */
#define LINK_OBS_MIN_RTT_SAMPLES      3U    /* Min 10 Hz RTT samples to disambiguate CCA vs retry */

typedef enum {
    LINK_OBS_IDLE     = 0, /* No packets completed in epoch (unsaturated/idle) */
    LINK_OBS_CLEAN    = 1, /* Airtime within expected envelope (< 1.5x ideal) */
    LINK_OBS_RETRY    = 2, /* Inflated airtime with low RTT p50 (or high HW retry) -> hidden MAC retries / PA EVM */
    LINK_OBS_CCA      = 3, /* Inflated airtime + elevated RTT p50 -> external CSMA/CA medium sharing */
    LINK_OBS_INFLATED = 4, /* Inflated airtime without RTT/HW-retry disambiguation */
    LINK_OBS_LOSS     = 5, /* Visible post-retry packet loss (PER >= 5%) */
} link_obs_regime_t;

typedef struct {
    uint32_t          actual_pkt_us; /* Mean measured inter-completion time per frame (us) */
    uint32_t          ideal_pkt_us;  /* Ideal single-frame airtime for rung (us) */
    float             air_infl;      /* actual_pkt_us / ideal_pkt_us (0.0f if idle) */
    float             hw_retry_pct;  /* Optional HW TX retry % (-1.0f if unavailable) */
    bool              has_hw_retry;  /* True when hw_tx_cnt > 0 */
    link_obs_regime_t regime;        /* Classified epoch bottleneck */
} link_obs_t;

/*
 * Compute epoch-level airtime inflation and bottleneck regime.
 * - `rung`: active rate ladder index (0..RATE_CTRL_LADDER_LEN-1)
 * - `tx_ok`, `tx_fail`: completed data frames in the epoch
 * - `dt_us`: epoch duration in microseconds
 * - `per_pct`: epoch packet error rate (%)
 * - `ctrl_rtt_p50_us`, `ctrl_rtt_samples`, `ctrl_rtt_ref_us`: 10 Hz control RTT stats (0 if disabled)
 * - `hw_tx_retry`, `hw_tx_cnt`: optional C6 HW TX retry & total counters (0, 0 if disabled)
 */
link_obs_t link_obs_compute(int rung,
                            uint32_t tx_ok,
                            uint32_t tx_fail,
                            uint64_t dt_us,
                            float per_pct,
                            uint32_t ctrl_rtt_p50_us,
                            uint32_t ctrl_rtt_samples,
                            uint32_t ctrl_rtt_ref_us,
                            uint32_t hw_tx_retry,
                            uint32_t hw_tx_cnt);

const char *link_obs_regime_name(link_obs_regime_t r);

#ifdef __cplusplus
}
#endif
