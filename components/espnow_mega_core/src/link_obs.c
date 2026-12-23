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
        } else if (out.has_hw_retry && out.hw_retry_pct < LINK_OBS_HW_RETRY_PCT_THRESH) {
            /* Airtime inflated >=1.5x with verified low HW TX retry % -> external CSMA/CA CCA deferral */
            out.regime = LINK_OBS_CCA;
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

void rtt_probe_ctrl_init(rtt_probe_ctrl_t *st) {
    if (!st) return;
    st->mode = RTT_PROBE_MODE_ACTIVE;
    st->warmup_epochs = RTT_PROBE_WARMUP_EPOCHS;
    st->clean_epochs = 0U;
}

void rtt_probe_ctrl_reset(rtt_probe_ctrl_t *st) {
    rtt_probe_ctrl_init(st);
}

uint32_t rtt_probe_ctrl_interval_us(const rtt_probe_ctrl_t *st) {
    if (!st) return RTT_PROBE_ACTIVE_US;
    switch (st->mode) {
        case RTT_PROBE_MODE_QUIET:   return RTT_PROBE_QUIET_US;
        case RTT_PROBE_MODE_RELAXED: return RTT_PROBE_RELAXED_US;
        case RTT_PROBE_MODE_ACTIVE:
        default:                     return RTT_PROBE_ACTIVE_US;
    }
}

uint32_t rtt_probe_ctrl_update(rtt_probe_ctrl_t *st,
                               link_obs_regime_t regime,
                               float per_pct,
                               bool rate_changed,
                               uint32_t ctrl_rtt_p95_us,
                               uint32_t ctrl_rtt_ref_us) {
    if (!st) return RTT_PROBE_ACTIVE_US;

    bool rtt_elevated = (ctrl_rtt_ref_us > 0U) && (ctrl_rtt_p95_us > ctrl_rtt_ref_us * 2U);
    bool anomaly = rate_changed ||
                   (per_pct >= RTT_PROBE_CLEAN_PER_PCT) ||
                   (regime != LINK_OBS_CLEAN) ||
                   rtt_elevated;

    if (anomaly) {
        st->mode = RTT_PROBE_MODE_ACTIVE;
        st->clean_epochs = 0U;
        if (st->warmup_epochs > 0U) {
            st->warmup_epochs--;
        }
        return rtt_probe_ctrl_interval_us(st);
    }

    if (st->warmup_epochs > 0U) {
        st->warmup_epochs--;
        st->mode = RTT_PROBE_MODE_ACTIVE;
        return rtt_probe_ctrl_interval_us(st);
    }

    if (st->clean_epochs < 255U) {
        st->clean_epochs++;
    }
    if (st->clean_epochs >= RTT_PROBE_QUIET_EPOCHS) {
        st->mode = RTT_PROBE_MODE_QUIET;
    } else if (st->clean_epochs >= RTT_PROBE_RELAXED_EPOCHS) {
        st->mode = RTT_PROBE_MODE_RELAXED;
    } else {
        st->mode = RTT_PROBE_MODE_ACTIVE;
    }
    return rtt_probe_ctrl_interval_us(st);
}

const char *rtt_probe_mode_name(rtt_probe_mode_t m) {
    switch (m) {
        case RTT_PROBE_MODE_ACTIVE:  return "10Hz";
        case RTT_PROBE_MODE_RELAXED: return "4Hz";
        case RTT_PROBE_MODE_QUIET:   return "2Hz";
        default:                     return "10Hz";
    }
}
