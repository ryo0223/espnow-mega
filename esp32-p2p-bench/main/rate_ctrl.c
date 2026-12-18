// SPDX-License-Identifier: Apache-2.0
#include "rate_ctrl.h"

#include <string.h>

#define RATE_HYST_SNR_MARGIN_DB    3
#define RATE_UP_CLEAN_EPOCHS       4
#define RATE_DOWN_HOLDOFF_EPOCHS   2
#define RATE_PROBE_REVERT_HOLDOFF  1
#define RATE_PROBE_BASE_COOLDOWN   8U
#define RATE_PROBE_MAX_FAIL_CNT    3U
#define RATE_FAST_DOWN_PER_PCT     15.0f
#define RATE_SEVERE_DOWN_PER_PCT   35.0f
#define RATE_RTT_BLOAT_MIN_PER_PCT 10.0f
#define RATE_RTT_BLOAT_MULT        5U
#define RATE_UP_MAX_PER_PCT        2.0f
#define RATE_CTRL_RTT_BASE_OH_US   2000U

/*
 * 9-rung monotonic 802.11n ladder (pure HT20 rungs 0..6, HT40 rungs 7..8):
 * - Adds HT20 MCS2 (19.5 Mbps QPSK 3/4) to bridge the 13->26 Mbps cliff between MCS1 and MCS3.
 * - Replaces 11G 36M with HT20 MCS4 (39 Mbps 16-QAM 3/4) to keep all HT20 rungs in one phymode.
 * - Raises HT40 entry thresholds (35/38 dB) so 5m links (~24-30 dB HELLO SNR) negotiate narrow
 *   20 MHz RX bandwidth (+3 dB sensitivity + adjacent-channel rejection), while near-range
 *   (45-80 dB SNR) still starts directly at HT40 MCS7S (30+ Mbps).
 */
const rate_ctrl_rung_meta_t g_rate_ladder_meta[RATE_CTRL_LADDER_LEN] = {
    { "HT20 MCS0 ", false, 2300,  0 }, /* 0:  6.5 Mbps (BPSK 1/2)   */
    { "HT20 MCS1 ", false, 1350,  8 }, /* 1: 13.0 Mbps (QPSK 1/2)   */
    { "HT20 MCS2 ", false, 1050, 12 }, /* 2: 19.5 Mbps (QPSK 3/4)   */
    { "HT20 MCS3 ", false,  850, 16 }, /* 3: 26.0 Mbps (16-QAM 1/2) */
    { "HT20 MCS4 ", false,  700, 21 }, /* 4: 39.0 Mbps (16-QAM 3/4) */
    { "HT20 MCS5 ", false,  600, 26 }, /* 5: 52.0 Mbps (64-QAM 2/3) */
    { "HT20 MCS7S", false,  520, 31 }, /* 6: 72.2 Mbps (64-QAM 5/6) */
    { "HT40 MCS5 ", true,   460, 35 }, /* 7: 108  Mbps (64-QAM 2/3) */
    { "HT40 MCS7S", true,   420, 38 }, /* 8: 150  Mbps (64-QAM 5/6) */
};

int rate_ctrl_choose_initial_rung(int snr_db, bool allow_ht40) {
    /*
     * Near-range links (SNR >= 44 dB, e.g. 50-80 dB) start immediately at HT40
     * MCS7S (>=50 dB) or HT40 MCS5 (44-49 dB) for instant 30+ Mbps throughput.
     * Below 44 dB (typical 5m indoor links where 34B 6 Mbps HELLO thermal SNR
     * vastly overestimates 1470B data SINR under multipath/interference), cap
     * startup at HT20 MCS2 (QPSK 3/4, 19.5 Mbps) to guarantee zero startup
     * collapse and zero re-handshake loops, then let goodput-verified SLOW_UP
     * climb to MCS3..MCS7S whenever the channel supports higher throughput.
     */
    if (snr_db >= 44) {
        if (!allow_ht40) {
            return RATE_CTRL_MAX_HT20_RUNG;
        }
        return (snr_db >= 50) ? (RATE_CTRL_LADDER_LEN - 1) : RATE_CTRL_FIRST_HT40_RUNG;
    }
    if (snr_db >= 18) return 2; /* HT20 MCS2 (QPSK 3/4, 19.5 Mbps) */
    if (snr_db >= 12) return 1; /* HT20 MCS1 (QPSK 1/2, 13.0 Mbps) */
    return 0;                   /* HT20 MCS0 (BPSK 1/2,  6.5 Mbps) */
}

bool rate_ctrl_rung_is_ht40(int rung) {
    if (rung < 0 || rung >= RATE_CTRL_LADDER_LEN) {
        return false;
    }
    return g_rate_ladder_meta[rung].is_ht40;
}

void rate_ctrl_watermarks(int rung, int *high_wm, int *low_wm) {
    int hi, lo;
    if (rung >= 3) {
        hi = 16;
        lo = 6;
    } else if (rung >= 1) {
        hi = 8;
        lo = 3;
    } else {
        hi = 4;
        lo = 2;
    }
    if (high_wm) *high_wm = hi;
    if (low_wm)  *low_wm  = lo;
}

uint32_t rate_ctrl_ctrl_rtt_ref_us(int rung) {
    if (rung < 0) rung = 0;
    if (rung >= RATE_CTRL_LADDER_LEN) rung = RATE_CTRL_LADDER_LEN - 1;
    int high_wm = 16;
    rate_ctrl_watermarks(rung, &high_wm, 0);
    /* Expected TX AC_BE FIFO queue time (high_wm * pkt_us) + RX ctrl wakeup/SIFS overhead */
    return ((uint32_t)high_wm * g_rate_ladder_meta[rung].pkt_us) + RATE_CTRL_RTT_BASE_OH_US;
}

void rate_ctrl_init(rate_ctrl_state_t *st, int init_rung, bool allow_ht40) {
    /*
     * Sessions negotiated as HT20 (allow_ht40 == false, e.g. initial SNR < 35 dB)
     * intentionally cap max_rung = RATE_CTRL_MAX_HT20_RUNG (HT20 MCS7S) so
     * RATE_ACT_BW_UP is unreachable without a re-handshake, matching the RX
     * radio's 20 MHz channel configuration.
     */
    memset(st, 0, sizeof(*st));
    st->allow_ht40 = allow_ht40;
    st->max_rung = allow_ht40 ? (RATE_CTRL_LADDER_LEN - 1) : RATE_CTRL_MAX_HT20_RUNG;
    if (init_rung < 0) init_rung = 0;
    if (init_rung > st->max_rung) init_rung = st->max_rung;
    st->rung = init_rung;
}

rate_ctrl_action_t rate_ctrl_step(rate_ctrl_state_t *st,
                                  int eff_snr_db,
                                  float per_pct,
                                  float goodput_mbps,
                                  uint32_t ctrl_rtt_p95_us,
                                  uint32_t ctrl_rtt_samples,
                                  uint32_t ctrl_rtt_ref_us) {
    int prev = st->rung;
    bool prev_ht40 = g_rate_ladder_meta[prev].is_ht40;
    bool was_probe = st->just_stepped_up;
    st->just_stepped_up = false;
    st->last_was_probe_revert = false;

    for (int r = 0; r < RATE_CTRL_LADDER_LEN; r++) {
        if (st->probe_cooldown[r] > 0) {
            st->probe_cooldown[r]--;
        }
    }

    bool rtt_enabled = (ctrl_rtt_ref_us > 0);
    bool rtt_valid   = rtt_enabled && (ctrl_rtt_samples >= RATE_CTRL_MIN_RTT_SAMPLES);
    /*
     * Control RTT shares the TX AC_BE queue with data packets, so slow MCS rungs
     * naturally exhibit longer FIFO queueing latency. Require substantial packet
     * loss (PER >= 10%) AND severe RTT bloat (> 5x queue-aware ref) before RTT
     * can trigger fast-down.
     */
    bool rtt_bloat   = rtt_valid && (per_pct >= RATE_RTT_BLOAT_MIN_PER_PCT) &&
                       (ctrl_rtt_p95_us > ctrl_rtt_ref_us * RATE_RTT_BLOAT_MULT);
    bool snr_below   = eff_snr_db < g_rate_ladder_meta[prev].min_snr_db;
    bool any_down    = (per_pct >= RATE_FAST_DOWN_PER_PCT) || rtt_bloat || snr_below;

    /*
     * Probe-failure fast revert: if the epoch immediately after SLOW_UP/BW_UP fails,
     * step down ONLY 1 rung back to the known-good rung (avoiding -2 overshoot to MCS0)
     * and apply exponential backoff (8 -> 16 -> 32 epochs) to the failed target rung.
     */
    if (was_probe) {
        /*
         * Minstrel-HT goodput guard: 802.11 MAC HW retries (up to ~7-12 tries)
         * can mask 70-80% per-attempt FER as PER=0% while cutting actual goodput
         * in half (e.g. MCS2 10.5 Mbps -> MCS3 5.5 Mbps with PER 0%). Revert
         * immediately if probe goodput drops below 90% of pre-probe goodput.
         */
        bool gp_regress = (st->pre_probe_mbps > 0.5f) && (goodput_mbps > 0.0f) &&
                          (goodput_mbps < st->pre_probe_mbps * 0.90f);
        st->pre_probe_mbps = 0.0f;
        if ((any_down || gp_regress) && prev > 0) {
            int next = prev - 1;
            if (st->probe_fail_cnt[prev] < RATE_PROBE_MAX_FAIL_CNT) {
                st->probe_fail_cnt[prev]++;
            }
            st->probe_cooldown[prev] = (uint8_t)(RATE_PROBE_BASE_COOLDOWN << (st->probe_fail_cnt[prev] - 1U));
            st->rung = next;
            st->clean_epochs = 0;
            st->holdoff_epochs = RATE_PROBE_REVERT_HOLDOFF;
            st->last_was_probe_revert = true;
            return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                       ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
        }
        /* Probe succeeded on its first epoch -> clear prior backoff for this rung */
        st->probe_fail_cnt[prev] = 0;
        st->probe_cooldown[prev] = 0;
    }

    /* Fast-Down: 2-rung severe drop ONLY from high 64-QAM rungs (prev >= 5: MCS5..HT40 MCS7S).
     * At lower rungs (prev <= 4: MCS1..MCS4), step down strictly 1 rung at a time so
     * MCS2 never skips MCS1 (13 Mbps) to land on MCS0 (6.5 Mbps). Also apply a brief
     * 6-epoch (3 s) cooldown on the failed rung to prevent immediate startup ping-pong. */
    if (per_pct >= RATE_SEVERE_DOWN_PER_PCT && prev >= 5) {
        int next = prev - 2;
        st->rung = next;
        st->clean_epochs = 0;
        st->holdoff_epochs = RATE_DOWN_HOLDOFF_EPOCHS;
        return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                   ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
    }

    if (any_down && prev > 0) {
        int next = prev - 1;
        st->rung = next;
        st->clean_epochs = 0;
        st->holdoff_epochs = RATE_DOWN_HOLDOFF_EPOCHS;
        return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                   ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
    }

    /* Holdoff countdown after a step-down */
    if (st->holdoff_epochs > 0) {
        st->holdoff_epochs--;
        st->clean_epochs = 0;
        return RATE_ACT_HOLD;
    }

    /*
     * Slow-Up: driven strictly by sustained clean PER (< 2%) + SNR margin (+3 dB)
     * when the target rung is not in probe cooldown. Never gated on ctrl_rtt_p95_us
     * so low-MCS links cannot deadlock on FIFO queue delay.
     */
    if (prev < st->max_rung) {
        int next = prev + 1;
        bool snr_ok = eff_snr_db >= (g_rate_ladder_meta[next].min_snr_db + RATE_HYST_SNR_MARGIN_DB);
        if (st->probe_cooldown[next] == 0 && per_pct < RATE_UP_MAX_PER_PCT && snr_ok) {
            st->clean_epochs++;
            if (st->clean_epochs >= RATE_UP_CLEAN_EPOCHS) {
                st->rung = next;
                st->clean_epochs = 0;
                st->just_stepped_up = true;
                st->pre_probe_mbps = goodput_mbps;
                return (!prev_ht40 && g_rate_ladder_meta[next].is_ht40)
                           ? RATE_ACT_BW_UP : RATE_ACT_SLOW_UP;
            }
        } else {
            st->clean_epochs = 0;
        }
    }

    return RATE_ACT_HOLD;
}

const char *rate_ctrl_action_name(rate_ctrl_action_t act) {
    switch (act) {
        case RATE_ACT_FAST_DOWN: return "FAST_DOWN";
        case RATE_ACT_SLOW_UP:   return "SLOW_UP";
        case RATE_ACT_BW_DOWN:   return "BW_HT20_DOWN";
        case RATE_ACT_BW_UP:     return "BW_HT40_UP";
        case RATE_ACT_HOLD:
        default:                 return "HOLD";
    }
}
