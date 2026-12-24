// SPDX-License-Identifier: Apache-2.0
#include "chan_select.h"

#include <string.h>

#define CHAN_RETREAT_EWMA_ALPHA 0.25f

const chan_cand_t g_chan_cands[CHAN_SELECT_NUM_CANDS] = {
    {  1, CHAN_SEC_ABOVE,  5 }, /* 0: Ch 1 + Ch 5  */
    {  6, CHAN_SEC_ABOVE, 10 }, /* 1: Ch 6 + Ch 10 */
    {  6, CHAN_SEC_BELOW,  2 }, /* 2: Ch 6 + Ch 2  */
    { 11, CHAN_SEC_BELOW,  7 }, /* 3: Ch 11 + Ch 7 */
    { 12, CHAN_SEC_BELOW,  8 }, /* 4: Ch 12 + Ch 8 (JP TELEC) */
    { 13, CHAN_SEC_BELOW,  9 }, /* 5: Ch 13 + Ch 9 (JP TELEC) */
};

/*
 * No artificial Ch 12/13 band-edge penalty:
 * Field data showed Ch 13 is the highest-throughput channel at 5 m (31.72 Mbps
 * cap9 / 24.79 Mbps fixed MCS5L vs Ch 6 14.03 Mbps), and the earlier near-range
 * Ch 13 HT40 degradation was caused by overpower saturation (now fixed by tx_tpc),
 * not band-edge backoff. Letting measured airtime + BSS Load + RSSI tiebreaker
 * rank all JP channels 1..13 avoids forcing links onto congested Ch 11/6.
 */
static uint32_t chan_cand_penalty(uint8_t ch, bool use_ht40) {
    (void)ch;
    (void)use_ht40;
    return 0U;
}

bool chan_select_is_valid_jp(uint8_t ch) {
    return (ch >= CHAN_SELECT_MIN_CH) && (ch <= CHAN_SELECT_MAX_CH);
}

chan_sec_t chan_select_ht40_secondary(uint8_t primary_ch, bool use_ht40) {
    if (!use_ht40 || !chan_select_is_valid_jp(primary_ch)) {
        return CHAN_SEC_NONE;
    }
    return (primary_ch <= 7U) ? CHAN_SEC_ABOVE : CHAN_SEC_BELOW;
}

chan_sec_t chan_select_rx_listen_sec(uint8_t primary_ch, bool agreed_ht40, chan_sec_t agreed_sec) {
    if (!chan_select_is_valid_jp(primary_ch)) {
        return CHAN_SEC_NONE;
    }
    if (agreed_ht40 && (agreed_sec == CHAN_SEC_ABOVE || agreed_sec == CHAN_SEC_BELOW)) {
        return agreed_sec;
    }
    return chan_select_ht40_secondary(primary_ch, true);
}

chan_select_result_t chan_select_resolve(uint8_t rx_fixed_ch,
                                         uint8_t tx_fixed_ch,
                                         const uint16_t tx_scores[CHAN_SELECT_NUM_CANDS],
                                         const uint16_t rx_scores[CHAN_SELECT_NUM_CANDS],
                                         bool use_ht40) {
    chan_select_result_t res = {0};
    bool rx_valid = chan_select_is_valid_jp(rx_fixed_ch);
    bool tx_valid = chan_select_is_valid_jp(tx_fixed_ch);

    if (rx_valid) {
        res.primary_ch     = rx_fixed_ch;
        res.second_ch      = chan_select_ht40_secondary(rx_fixed_ch, use_ht40);
        res.source         = CHAN_SRC_RX_FIXED;
        res.fixed_mismatch = tx_valid && (tx_fixed_ch != rx_fixed_ch);
        return res;
    }

    if (tx_valid) {
        res.primary_ch     = tx_fixed_ch;
        res.second_ch      = chan_select_ht40_secondary(tx_fixed_ch, use_ht40);
        res.source         = CHAN_SRC_TX_FIXED;
        res.fixed_mismatch = false;
        return res;
    }

    size_t best = 0;
    uint32_t best_sum = (tx_scores ? (uint32_t)tx_scores[0] : 0U) +
                        (rx_scores ? (uint32_t)rx_scores[0] : 0U) +
                        chan_cand_penalty(g_chan_cands[0].ch, use_ht40);
    for (size_t c = 1; c < CHAN_SELECT_NUM_CANDS; c++) {
        uint32_t sum = (tx_scores ? (uint32_t)tx_scores[c] : 0U) +
                       (rx_scores ? (uint32_t)rx_scores[c] : 0U) +
                       chan_cand_penalty(g_chan_cands[c].ch, use_ht40);
        if (sum < best_sum) {
            best_sum = sum;
            best = c;
        }
    }

    res.primary_ch     = g_chan_cands[best].ch;
    res.second_ch      = use_ht40 ? g_chan_cands[best].sec : CHAN_SEC_NONE;
    res.source         = CHAN_SRC_AUTO_SCAN;
    res.fixed_mismatch = false;
    return res;
}

const char *chan_select_src_name(chan_select_src_t src) {
    switch (src) {
        case CHAN_SRC_RX_FIXED:  return "rx-fixed";
        case CHAN_SRC_TX_FIXED:  return "tx-fixed";
        case CHAN_SRC_AUTO_SCAN:
        default:                 return "auto";
    }
}

const char *chan_retreat_reason_name(chan_retreat_reason_t reason) {
    switch (reason) {
        case CHAN_RETREAT_REASON_PER:     return "PER";
        case CHAN_RETREAT_REASON_RTT_CCA: return "RTT_CCA";
        case CHAN_RETREAT_REASON_GOODPUT: return "GOODPUT";
        case CHAN_RETREAT_REASON_LOW_OK:  return "LOW_OK";
        case CHAN_RETREAT_REASON_NONE:
        default:                          return "NONE";
    }
}

void chan_retreat_init(chan_retreat_state_t *st,
                       const uint16_t tx_scores[CHAN_SELECT_NUM_CANDS],
                       const uint16_t rx_scores[CHAN_SELECT_NUM_CANDS],
                       uint8_t active_ch,
                       chan_sec_t active_sec,
                       bool use_ht40,
                       bool enabled,
                       uint8_t trigger_epochs,
                       uint8_t cooldown_epochs) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->enabled         = enabled;
    st->use_ht40        = use_ht40;
    st->active_ch       = active_ch;
    st->active_sec      = use_ht40 ? active_sec : CHAN_SEC_NONE;
    st->trigger_epochs  = (trigger_epochs > 0U) ? trigger_epochs : CHAN_RETREAT_DEFAULT_TRIGGER_EPOCHS;
    st->cooldown_cfg    = (cooldown_epochs > 0U) ? cooldown_epochs : CHAN_RETREAT_DEFAULT_COOLDOWN_EPOCHS;
    st->cooldown_epochs = 0U;
    st->last_reason     = CHAN_RETREAT_REASON_NONE;

    uint32_t sums[CHAN_SELECT_NUM_CANDS];
    for (uint8_t i = 0; i < CHAN_SELECT_NUM_CANDS; i++) {
        st->ranked_idx[i] = i;
        sums[i] = (tx_scores ? (uint32_t)tx_scores[i] : 0U) +
                  (rx_scores ? (uint32_t)rx_scores[i] : 0U) +
                  chan_cand_penalty(g_chan_cands[i].ch, use_ht40);
    }
    /* Insertion sort candidate indices by ascending joint score (stable) */
    for (uint8_t i = 1; i < CHAN_SELECT_NUM_CANDS; i++) {
        uint8_t idx = st->ranked_idx[i];
        uint32_t key = sums[idx];
        int j = (int)i - 1;
        while (j >= 0 && sums[st->ranked_idx[j]] > key) {
            st->ranked_idx[j + 1] = st->ranked_idx[j];
            j--;
        }
        st->ranked_idx[j + 1] = idx;
    }

    st->cur_rank_pos = 0U;
    for (uint8_t pos = 0; pos < CHAN_SELECT_NUM_CANDS; pos++) {
        if (g_chan_cands[st->ranked_idx[pos]].ch == active_ch) {
            st->cur_rank_pos = pos;
            break;
        }
    }
}

static chan_retreat_reason_t classify_retreat_epoch(const chan_retreat_state_t *st,
                                                    const chan_retreat_metrics_t *m) {
    /* 1. Classic packet-loss / interference trigger */
    if ((m->per_pct >= 18.0f) || (m->unrecovered_drops >= 3U && m->per_pct >= 10.0f)) {
        return CHAN_RETREAT_REASON_PER;
    }

    /* 2. Control RTT p50 inflation (CCA medium-access deferral even at 0% PER) */
    bool rtt_valid = (m->ctrl_rtt_samples >= CHAN_RETREAT_MIN_RTT_SAMPLES) && (m->ctrl_rtt_p50_us > 0U);
    if (rtt_valid) {
        uint32_t rtt_thresh = CHAN_RETREAT_RTT_P50_MIN_US;
        uint32_t ref_thresh = m->ctrl_rtt_ref_us * CHAN_RETREAT_RTT_P50_MULT;
        if (ref_thresh > rtt_thresh) {
            rtt_thresh = ref_thresh;
        }
        if (m->ctrl_rtt_p50_us >= rtt_thresh) {
            return CHAN_RETREAT_REASON_RTT_CCA;
        }
    }

    bool rtt_elevated = rtt_valid && (m->ctrl_rtt_p50_us >= CHAN_RETREAT_RTT_CORROB_US);

    /* 3. Sustained goodput collapse while TX is saturated */
    if (m->saturated) {
        bool rel_gp_drop = (st->gp_baseline_mbps >= CHAN_RETREAT_GP_BASE_MIN_MBPS) &&
                           (m->goodput_mbps < st->gp_baseline_mbps * CHAN_RETREAT_GP_COLLAPSE_RATIO);
        bool abs_gp_starve = (m->goodput_mbps < CHAN_RETREAT_GP_ABS_FLOOR_MBPS) &&
                             (rtt_elevated || (m->tx_ok_pkts > 0U && m->tx_ok_pkts < CHAN_RETREAT_OK_ABS_FLOOR_PKTS));
        if (rel_gp_drop || abs_gp_starve) {
            return CHAN_RETREAT_REASON_GOODPUT;
        }

        /* 4. Sustained low TX ok-rate while saturated */
        bool rel_ok_drop = (st->ok_baseline_pkts >= CHAN_RETREAT_OK_BASE_MIN_PKTS) &&
                           ((float)m->tx_ok_pkts < st->ok_baseline_pkts * CHAN_RETREAT_OK_COLLAPSE_RATIO);
        bool abs_ok_starve = (m->tx_ok_pkts > 0U && m->tx_ok_pkts < CHAN_RETREAT_OK_STARVE_PKTS) &&
                             rtt_elevated;
        if (rel_ok_drop || abs_ok_starve) {
            return CHAN_RETREAT_REASON_LOW_OK;
        }
    }

    return CHAN_RETREAT_REASON_NONE;
}

bool chan_retreat_update_metrics(chan_retreat_state_t *st,
                                 const chan_retreat_metrics_t *m,
                                 uint8_t *out_ch,
                                 chan_sec_t *out_sec) {
    if (!st || !st->enabled || !m) {
        return false;
    }
    if (st->cooldown_epochs > 0U) {
        st->cooldown_epochs--;
        st->bad_epochs = 0U;
        return false;
    }

    chan_retreat_reason_t reason = classify_retreat_epoch(st, m);
    if (reason == CHAN_RETREAT_REASON_NONE) {
        if (st->bad_epochs > 0U) {
            st->bad_epochs--;
        }
        /* Update healthy baselines on non-severe saturated epochs */
        if (m->saturated && m->goodput_mbps > 0.0f) {
            if (st->gp_baseline_mbps <= 0.0f) {
                st->gp_baseline_mbps = m->goodput_mbps;
            } else {
                st->gp_baseline_mbps = (1.0f - CHAN_RETREAT_EWMA_ALPHA) * st->gp_baseline_mbps +
                                       CHAN_RETREAT_EWMA_ALPHA * m->goodput_mbps;
            }
        }
        if (m->saturated && m->tx_ok_pkts > 0U) {
            float ok_f = (float)m->tx_ok_pkts;
            if (st->ok_baseline_pkts <= 0.0f) {
                st->ok_baseline_pkts = ok_f;
            } else {
                st->ok_baseline_pkts = (1.0f - CHAN_RETREAT_EWMA_ALPHA) * st->ok_baseline_pkts +
                                       CHAN_RETREAT_EWMA_ALPHA * ok_f;
            }
        }
        return false;
    }

    st->last_reason = reason;
    st->bad_epochs++;
    if (st->bad_epochs < st->trigger_epochs) {
        return false;
    }

    /* Pick next ranked candidate with a distinct primary channel */
    for (uint8_t step = 1U; step < CHAN_SELECT_NUM_CANDS; step++) {
        uint8_t pos = (uint8_t)((st->cur_rank_pos + step) % CHAN_SELECT_NUM_CANDS);
        uint8_t cand_i = st->ranked_idx[pos];
        if (g_chan_cands[cand_i].ch != st->active_ch) {
            st->cur_rank_pos     = pos;
            st->active_ch        = g_chan_cands[cand_i].ch;
            st->active_sec       = st->use_ht40 ? g_chan_cands[cand_i].sec : CHAN_SEC_NONE;
            st->bad_epochs       = 0U;
            st->cooldown_epochs  = st->cooldown_cfg;
            st->gp_baseline_mbps = 0.0f;
            st->ok_baseline_pkts = 0.0f;
            st->switch_count++;
            if (out_ch)  *out_ch  = st->active_ch;
            if (out_sec) *out_sec = st->active_sec;
            return true;
        }
    }
    return false;
}

bool chan_retreat_update(chan_retreat_state_t *st,
                         float per_pct,
                         uint16_t unrecovered_drops,
                         uint8_t *out_ch,
                         chan_sec_t *out_sec) {
    chan_retreat_metrics_t m = {
        .per_pct           = per_pct,
        .unrecovered_drops = unrecovered_drops,
        .goodput_mbps      = 0.0f,
        .tx_ok_pkts        = 0U,
        .ctrl_rtt_p50_us   = 0U,
        .ctrl_rtt_ref_us   = 0U,
        .ctrl_rtt_samples  = 0U,
        .saturated         = false,
    };
    return chan_retreat_update_metrics(st, &m, out_ch, out_sec);
}

void chan_airtime_init(chan_airtime_acc_t *acc, int64_t window_start_us) {
    memset(acc, 0, sizeof(*acc));
    acc->window_start_us = window_start_us;
    acc->busy_until_us   = window_start_us;
}

uint32_t chan_airtime_rate_kbps(uint8_t legacy_rate, bool is_ht, uint8_t mcs, bool is_40mhz, bool *out_is_11b) {
    static const uint32_t ht20_lgi_kbps[8] = {
        6500, 13000, 19500, 26000, 39000, 52000, 58500, 65000
    };
    static const uint32_t ht40_lgi_kbps[8] = {
        13500, 27000, 40500, 54000, 81000, 108000, 121500, 135000
    };

    if (out_is_11b) *out_is_11b = false;

    if (is_ht) {
        uint8_t idx = (mcs < 8U) ? mcs : 7U;
        return is_40mhz ? ht40_lgi_kbps[idx] : ht20_lgi_kbps[idx];
    }

    /* ESP-IDF wifi_phy_rate_t legacy codes */
    switch (legacy_rate) {
        case 0x00: if (out_is_11b) *out_is_11b = true; return 1000;
        case 0x01: if (out_is_11b) *out_is_11b = true; return 2000;
        case 0x02: if (out_is_11b) *out_is_11b = true; return 5500;
        case 0x03: if (out_is_11b) *out_is_11b = true; return 11000;
        case 0x0B: return 6000;
        case 0x0F: return 9000;
        case 0x0A: return 12000;
        case 0x0E: return 18000;
        case 0x09: return 24000;
        case 0x0D: return 36000;
        case 0x08: return 48000;
        case 0x0C: return 54000;
        default:   return 24000; /* Conservative OFDM/HE fallback */
    }
}

uint32_t chan_airtime_frame_us(uint16_t sig_len, uint32_t rate_kbps, bool is_11b) {
    if (rate_kbps == 0U) {
        rate_kbps = 6000U;
    }
    uint32_t preamble_us = is_11b ? 192U : 36U;
    uint64_t data_us = ((uint64_t)sig_len * 8000ULL + (uint64_t)rate_kbps - 1ULL) / (uint64_t)rate_kbps;
    uint64_t total_us = (uint64_t)preamble_us + data_us;
    if (total_us < 24ULL) total_us = 24ULL;
    if (total_us > 5484ULL) total_us = 5484ULL; /* 802.11 max PPDU air time */
    return (uint32_t)total_us;
}

uint32_t chan_airtime_parse_nav_us(const uint8_t *payload, size_t payload_len) {
    if (!payload || payload_len < 4U) {
        return 0U;
    }
    uint16_t dur_id = (uint16_t)payload[2] | ((uint16_t)payload[3] << 8);
    if ((dur_id & 0x8000U) != 0U) {
        return 0U; /* PS-Poll AID or CFP indicator, not a NAV duration */
    }
    if (dur_id > CHAN_AIRTIME_MAX_NAV_US) {
        return CHAN_AIRTIME_MAX_NAV_US;
    }
    return (uint32_t)dur_id;
}

bool chan_airtime_parse_bss_load(const uint8_t *payload, size_t payload_len, uint8_t *out_chan_util) {
    if (!payload || payload_len < 38U || !out_chan_util) {
        return false;
    }
    /* Beacon (0x80) or Probe Response (0x50) management frame */
    uint8_t fc0 = payload[0] & 0xFCU;
    if (fc0 != 0x80U && fc0 != 0x50U) {
        return false;
    }
    /* 24-byte MAC header + 12-byte fixed parameters = offset 36 */
    size_t pos = 36U;
    while (pos + 2U <= payload_len) {
        uint8_t ie_id  = payload[pos];
        uint8_t ie_len = payload[pos + 1U];
        if (pos + 2U + (size_t)ie_len > payload_len) {
            break;
        }
        if (ie_id == 11U && ie_len == 5U) {
            *out_chan_util = payload[pos + 4U];
            return true;
        }
        pos += 2U + (size_t)ie_len;
    }
    return false;
}

uint16_t chan_airtime_weight_bss_load_pm(uint8_t chan_util, int8_t rssi_dbm) {
    if (rssi_dbm <= -85) {
        return 0U;
    }
    uint32_t raw_pm = ((uint32_t)chan_util * 1000U + 127U) / 255U;
    if (raw_pm > 1000U) raw_pm = 1000U;
    if (rssi_dbm >= -70) {
        return (uint16_t)raw_pm;
    }
    uint32_t weight = (uint32_t)((int)rssi_dbm + 85);
    return (uint16_t)((raw_pm * weight) / 15U);
}

void chan_airtime_on_frame(chan_airtime_acc_t *acc,
                           int64_t now_us,
                           uint32_t frame_us,
                           uint32_t nav_us,
                           int8_t rssi_dbm,
                           const uint8_t *payload,
                           size_t payload_len) {
    if (!acc) return;

    acc->frame_count++;

    int64_t seg_start = now_us - (int64_t)frame_us;
    if (seg_start < acc->window_start_us) {
        seg_start = acc->window_start_us;
    }
    int64_t seg_end = now_us + (int64_t)nav_us;
    if (seg_start < acc->busy_until_us) {
        seg_start = acc->busy_until_us;
    }
    if (seg_end > seg_start) {
        acc->busy_us += (uint64_t)(seg_end - seg_start);
        acc->busy_until_us = seg_end;
    }

    if (payload && payload_len >= 1U) {
        uint8_t fc0 = payload[0] & 0xFCU;
        if (fc0 == 0x80U || fc0 == 0x50U) {
            acc->beacon_count++;
            if (rssi_dbm > -95) {
                acc->rssi_tiebreak_sum += (uint32_t)((int)rssi_dbm + 95) / 4U;
            }
            uint8_t util = 0;
            if (chan_airtime_parse_bss_load(payload, payload_len, &util)) {
                acc->has_bss_load = true;
                uint16_t w_pm = chan_airtime_weight_bss_load_pm(util, rssi_dbm);
                if (w_pm > acc->max_bss_load_pm) {
                    acc->max_bss_load_pm = w_pm;
                }
            }
        }
    }
}

chan_airtime_summary_t chan_airtime_finalize(const chan_airtime_acc_t *acc, uint64_t dwell_us) {
    chan_airtime_summary_t out = {0};
    if (!acc || dwell_us == 0ULL) {
        return out;
    }

    uint64_t promisc_pm = (acc->busy_us * 1000ULL) / dwell_us;
    if (promisc_pm > 1000ULL) promisc_pm = 1000ULL;

    uint16_t bss_pm = acc->has_bss_load ? acc->max_bss_load_pm : 0U;
    uint16_t combined_pm = ((uint16_t)promisc_pm >= bss_pm) ? (uint16_t)promisc_pm : bss_pm;

    uint32_t tiebreak = acc->rssi_tiebreak_sum;
    if (tiebreak > CHAN_AIRTIME_TIEBREAK_CAP) {
        tiebreak = CHAN_AIRTIME_TIEBREAK_CAP;
    }

    uint32_t score = (uint32_t)combined_pm * 10U + tiebreak;
    if (score > 65535U) score = 65535U;

    out.score            = (uint16_t)score;
    out.promisc_busy_pm  = (uint16_t)promisc_pm;
    out.bss_load_pm      = bss_pm;
    out.combined_load_pm = combined_pm;
    out.frame_count      = acc->frame_count;
    out.beacon_count     = acc->beacon_count;
    return out;
}

chan_airtime_summary_t chan_airtime_combine_passes(const chan_airtime_summary_t *passes, size_t n_passes) {
    chan_airtime_summary_t out = {0};
    if (!passes || n_passes == 0U) {
        return out;
    }
    if (n_passes == 1U) {
        return passes[0];
    }

    uint32_t promisc_sum = 0U;
    uint16_t promisc_max = 0U;
    uint16_t bss_max = 0U;
    uint32_t tiebreak_sum = 0U;
    uint32_t frames = 0U;
    uint32_t beacons = 0U;

    for (size_t i = 0; i < n_passes; i++) {
        uint16_t p = passes[i].promisc_busy_pm;
        promisc_sum += p;
        if (p > promisc_max) promisc_max = p;
        if (passes[i].bss_load_pm > bss_max) bss_max = passes[i].bss_load_pm;
        frames  += passes[i].frame_count;
        beacons += passes[i].beacon_count;

        uint32_t base = (uint32_t)passes[i].combined_load_pm * 10U;
        uint32_t tb = (passes[i].score > base) ? ((uint32_t)passes[i].score - base) : 0U;
        if (tb > CHAN_AIRTIME_TIEBREAK_CAP) tb = CHAN_AIRTIME_TIEBREAK_CAP;
        tiebreak_sum += tb;
    }

    /* Peak-biased blend: (avg + peak) / 2 penalizes bursty CCA congestion seen in any pass */
    uint32_t promisc_avg = promisc_sum / (uint32_t)n_passes;
    uint16_t promisc_blended = (uint16_t)((promisc_avg + (uint32_t)promisc_max) / 2U);
    if (promisc_blended > 1000U) promisc_blended = 1000U;

    uint16_t combined_pm = (promisc_blended >= bss_max) ? promisc_blended : bss_max;
    uint32_t tiebreak = tiebreak_sum / (uint32_t)n_passes;
    if (tiebreak > CHAN_AIRTIME_TIEBREAK_CAP) tiebreak = CHAN_AIRTIME_TIEBREAK_CAP;

    uint32_t score = (uint32_t)combined_pm * 10U + tiebreak;
    if (score > 65535U) score = 65535U;

    out.score            = (uint16_t)score;
    out.promisc_busy_pm  = promisc_blended;
    out.bss_load_pm      = bss_max;
    out.combined_load_pm = combined_pm;
    out.frame_count      = frames;
    out.beacon_count     = beacons;
    return out;
}
