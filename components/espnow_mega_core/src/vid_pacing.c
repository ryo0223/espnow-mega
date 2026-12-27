// SPDX-License-Identifier: Apache-2.0
#include "vid_pacing.h"

#define VID_PACING_MID_RUNG   4
#define VID_PACING_HT40_RUNG  8

uint32_t vid_pacing_compute_us(int rung, float per_pct, bool adaptive, uint32_t base_pkt_us) {
    if (!adaptive) {
        return base_pkt_us;
    }

    if (per_pct < 2.0f) {
        if (rung >= VID_PACING_MID_RUNG) {
            return 0U;
        }
        return base_pkt_us / 2U;
    }

    if (per_pct < 8.0f) {
        if (rung >= VID_PACING_HT40_RUNG) {
            return 150U;
        }
        if (rung >= VID_PACING_MID_RUNG) {
            uint32_t half = base_pkt_us / 2U;
            return (half < 400U) ? half : 400U;
        }
        return (base_pkt_us * 3U) / 4U;
    }

    /* PER >= 8.0% */
    if (rung >= VID_PACING_HT40_RUNG) {
        return 300U;
    }
    if (rung >= VID_PACING_MID_RUNG) {
        uint32_t p = (base_pkt_us * 3U) / 4U;
        return (p < 600U) ? p : 600U;
    }
    return base_pkt_us;
}

uint32_t vid_pacing_compute_bcast_us(int rung, float per_pct, uint32_t base_pace_us, uint32_t base_pkt_us) {
    if (base_pace_us == 0U) {
        return 0U;
    }

    uint32_t p = base_pace_us;
    if (per_pct >= 8.0f) {
        p = base_pace_us + (base_pace_us / 2U);
    } else if (per_pct >= 2.0f) {
        p = base_pace_us + (base_pace_us / 4U);
    }

    if (rung < VID_PACING_MID_RUNG) {
        uint32_t low_p = vid_pacing_compute_us(rung, per_pct, true, base_pkt_us);
        if (low_p > p) {
            p = low_p;
        }
    }
    return p;
}

void vid_pacing_bcast_watermarks(int rung, int bcast_high_wm, int *high_wm, int *low_wm) {
    int cap = (bcast_high_wm < 2) ? 2 : bcast_high_wm;
    int hi;
    if (rung >= 3) {
        hi = 64;
    } else if (rung >= 1) {
        hi = 8;
    } else {
        hi = 4;
    }
    if (hi > cap) {
        hi = cap;
    }
    int lo = hi / 2;
    if (lo < 1) {
        lo = 1;
    }
    if (high_wm) *high_wm = hi;
    if (low_wm)  *low_wm  = lo;
}

vid_bcast_metrics_t vid_bcast_compute_metrics(uint32_t tx_total_pkts,
                                              uint32_t rx_unrecov_drops,
                                              uint32_t rx_fec_recov,
                                              uint8_t fec_k,
                                              uint8_t fec_m,
                                              double tx_net_mbps) {
    vid_bcast_metrics_t out = { 0.0f, 0.0f, 0.0 };
    if (tx_total_pkts == 0U) {
        return out;
    }

    double tx_net_data = (double)tx_total_pkts;
    uint32_t denom = (uint32_t)fec_k + (uint32_t)fec_m;
    if (fec_k > 0U && denom > 0U) {
        tx_net_data = ((double)tx_total_pkts * (double)fec_k) / (double)denom;
    }
    if (tx_net_data <= 0.0) {
        return out;
    }

    double unrecov = (double)rx_unrecov_drops;
    if (unrecov > tx_net_data) {
        unrecov = tx_net_data;
    }
    double raw_lost = (double)rx_unrecov_drops + (double)rx_fec_recov;
    if (raw_lost > tx_net_data) {
        raw_lost = tx_net_data;
    }

    double unrecov_frac = unrecov / tx_net_data;
    double raw_frac = raw_lost / tx_net_data;

    out.unrecov_drop_pct = (float)(100.0 * unrecov_frac);
    out.raw_drop_pct     = (float)(100.0 * raw_frac);
    out.rx_goodput_mbps  = (tx_net_mbps > 0.0) ? (tx_net_mbps * (1.0 - unrecov_frac)) : 0.0;
    return out;
}

vid_bcast_metrics_t vid_bcast_compute_rx_metrics(uint32_t rx_pkts_delivered,
                                                 uint32_t rx_unrecov_drops,
                                                 uint32_t rx_fec_recov,
                                                 double rx_goodput_mbps) {
    vid_bcast_metrics_t out = { 0.0f, 0.0f, (rx_goodput_mbps > 0.0) ? rx_goodput_mbps : 0.0 };
    uint64_t total = (uint64_t)rx_pkts_delivered + (uint64_t)rx_unrecov_drops;
    if (total == 0ULL) {
        return out;
    }

    double unrecov = (double)rx_unrecov_drops;
    double raw_lost = (double)rx_unrecov_drops + (double)rx_fec_recov;
    double total_d = (double)total;
    if (raw_lost > total_d) {
        raw_lost = total_d;
    }

    out.unrecov_drop_pct = (float)(100.0 * (unrecov / total_d));
    out.raw_drop_pct     = (float)(100.0 * (raw_lost / total_d));
    return out;
}

void vid_bcast_pace_init(vid_bcast_pace_ctrl_t *st, uint32_t base_pace_us, uint32_t max_pace_us) {
    if (!st) {
        return;
    }
    st->min_pace_us = base_pace_us;
    if (base_pace_us == 0U) {
        st->max_pace_us = 0U;
        st->pace_us = 0U;
        st->clean_epochs = 0U;
        return;
    }
    st->max_pace_us = (max_pace_us >= base_pace_us) ? max_pace_us : base_pace_us;
    st->pace_us = base_pace_us;
    st->clean_epochs = 0U;
}

void vid_bcast_pace_reset(vid_bcast_pace_ctrl_t *st) {
    if (!st) {
        return;
    }
    st->pace_us = st->min_pace_us;
    st->clean_epochs = 0U;
}

uint32_t vid_bcast_pace_update(vid_bcast_pace_ctrl_t *st, int rung,
                               float unrecov_drop_pct, uint32_t max_burst_drop,
                               uint32_t base_pkt_us) {
    if (!st || st->min_pace_us == 0U) {
        return 0U;
    }

    if (unrecov_drop_pct >= 5.0f || max_burst_drop >= 10U) {
        /* Multiplicative backoff (+20%) on sustained loss or severe bursts */
        uint32_t inc = st->pace_us / 5U;
        if (inc < 15U) inc = 15U;
        uint32_t next = st->pace_us + inc;
        st->pace_us = (next > st->max_pace_us) ? st->max_pace_us : next;
        st->clean_epochs = 0U;
    } else if (unrecov_drop_pct >= 2.0f) {
        /* Gentle step up on moderate sustained loss */
        uint32_t next = st->pace_us + 10U;
        st->pace_us = (next > st->max_pace_us) ? st->max_pace_us : next;
        st->clean_epochs = 0U;
    } else if (unrecov_drop_pct < 1.0f) {
        /* Symmetric additive decrease back to base airtime floor after 1 clean epoch */
        if (st->clean_epochs < 255U) {
            st->clean_epochs++;
        }
        if (st->clean_epochs >= 1U && st->pace_us > st->min_pace_us) {
            uint32_t dec = 20U;
            st->pace_us = (st->pace_us > st->min_pace_us + dec)
                              ? (st->pace_us - dec) : st->min_pace_us;
        }
    } else {
        st->clean_epochs = 0U;
    }

    uint32_t eff = st->pace_us;
    if (rung < VID_PACING_MID_RUNG) {
        uint32_t low_p = vid_pacing_compute_us(rung, unrecov_drop_pct, true, base_pkt_us);
        if (low_p > eff) {
            eff = low_p;
        }
    }
    return eff;
}
