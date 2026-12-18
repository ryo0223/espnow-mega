// SPDX-License-Identifier: Apache-2.0
#include "chan_select.h"

#include <string.h>

typedef struct {
    uint8_t    ch;
    chan_sec_t sec;
} auto_ch_cand_t;

static const auto_ch_cand_t s_auto_cands[4] = {
    {  1, CHAN_SEC_ABOVE },
    {  6, CHAN_SEC_ABOVE },
    {  6, CHAN_SEC_BELOW },
    { 11, CHAN_SEC_BELOW },
};

bool chan_select_is_valid_jp(uint8_t ch) {
    return (ch >= CHAN_SELECT_MIN_CH) && (ch <= CHAN_SELECT_MAX_CH);
}

chan_sec_t chan_select_ht40_secondary(uint8_t primary_ch, bool use_ht40) {
    if (!use_ht40 || !chan_select_is_valid_jp(primary_ch)) {
        return CHAN_SEC_NONE;
    }
    return (primary_ch <= 7U) ? CHAN_SEC_ABOVE : CHAN_SEC_BELOW;
}

chan_select_result_t chan_select_resolve(uint8_t rx_fixed_ch,
                                         uint8_t tx_fixed_ch,
                                         const uint16_t tx_scores[4],
                                         const uint16_t rx_scores[4],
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
                        (rx_scores ? (uint32_t)rx_scores[0] : 0U);
    for (size_t c = 1; c < 4; c++) {
        uint32_t sum = (tx_scores ? (uint32_t)tx_scores[c] : 0U) +
                       (rx_scores ? (uint32_t)rx_scores[c] : 0U);
        if (sum < best_sum) {
            best_sum = sum;
            best = c;
        }
    }

    res.primary_ch     = s_auto_cands[best].ch;
    res.second_ch      = use_ht40 ? s_auto_cands[best].sec : CHAN_SEC_NONE;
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
        /* 802.11e/k BSS Load IE: Element ID 11 (0x0B), length 5:
         * [0..1]=station_count, [2]=channel_utilization (0..255), [3..4]=avail_adm_cap */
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
    /* Linear taper from -70 dBm (100%) down to -85 dBm (0%) */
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
