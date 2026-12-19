// SPDX-License-Identifier: Apache-2.0
#include "link_obs.h"
#include "rate_ctrl.h"

#include <string.h>

link_obs_t link_obs_compute(int rung,
                            uint32_t tx_ok,
                            uint32_t tx_fail,
                            uint64_t dt_us,
                            float per_pct,
                            uint32_t ctrl_rtt_p50_us,
                            uint32_t ctrl_rtt_samples,
                            uint32_t ctrl_rtt_ref_us,
                            uint32_t hw_tx_retry,
                            uint32_t hw_tx_cnt) {
    link_obs_t out;
    memset(&out, 0, sizeof(out));
    out.hw_retry_pct = -1.0f;

    if (rung < 0) rung = 0;
    if (rung >= RATE_CTRL_LADDER_LEN) rung = RATE_CTRL_LADDER_LEN - 1;
    out.ideal_pkt_us = g_rate_ladder_meta[rung].pkt_us;

    if (hw_tx_cnt > 0U) {
        out.has_hw_retry = true;
        out.hw_retry_pct = (100.0f * (float)hw_tx_retry) / (float)hw_tx_cnt;
    }

    uint64_t tx_total = (uint64_t)tx_ok + (uint64_t)tx_fail;
    if (tx_total == 0ULL || dt_us == 0ULL || out.ideal_pkt_us == 0U) {
        out.regime = LINK_OBS_IDLE;
        return out;
    }

    uint64_t actual_us = dt_us / tx_total;
    out.actual_pkt_us = (actual_us > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)actual_us;
    out.air_infl = (float)dt_us / ((float)tx_total * (float)out.ideal_pkt_us);

    if (per_pct >= LINK_OBS_LOSS_PER_PCT) {
        out.regime = LINK_OBS_LOSS;
        return out;
    }

    if (out.air_infl >= LINK_OBS_INFL_THRESH) {
        bool rtt_valid = (ctrl_rtt_samples >= LINK_OBS_MIN_RTT_SAMPLES) && (ctrl_rtt_ref_us > 0U);
        if (rtt_valid && ctrl_rtt_p50_us > ctrl_rtt_ref_us) {
            out.regime = LINK_OBS_CCA;
        } else if ((out.has_hw_retry && out.hw_retry_pct >= LINK_OBS_HW_RETRY_PCT_THRESH) ||
                   (rtt_valid && ctrl_rtt_p50_us <= ctrl_rtt_ref_us)) {
            out.regime = LINK_OBS_RETRY;
        } else {
            out.regime = LINK_OBS_INFLATED;
        }
        return out;
    }

    out.regime = LINK_OBS_CLEAN;
    return out;
}

const char *link_obs_regime_name(link_obs_regime_t r) {
    switch (r) {
        case LINK_OBS_IDLE:     return "IDLE";
        case LINK_OBS_CLEAN:    return "CLEAN";
        case LINK_OBS_RETRY:    return "RETRY";
        case LINK_OBS_CCA:      return "CCA";
        case LINK_OBS_INFLATED: return "INFL";
        case LINK_OBS_LOSS:     return "LOSS";
        default:                return "UNK";
    }
}
