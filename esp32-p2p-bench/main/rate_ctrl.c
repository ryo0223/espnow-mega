// SPDX-License-Identifier: Apache-2.0
#include "rate_ctrl.h"

#define RATE_HYST_SNR_MARGIN_DB   3
#define RATE_UP_CLEAN_EPOCHS      4
#define RATE_DOWN_HOLDOFF_EPOCHS  2
#define RATE_FAST_DOWN_PER_PCT    15.0f
#define RATE_SEVERE_DOWN_PER_PCT  35.0f
#define RATE_UP_MAX_PER_PCT       2.0f
#define RATE_CTRL_RTT_BASE_OH_US  2000U

const rate_ctrl_rung_meta_t g_rate_ladder_meta[RATE_CTRL_LADDER_LEN] = {
    { "HT20 MCS0 ", false, 2300,  0 },
    { "HT20 MCS1 ", false, 1350,  8 },
    { "HT20 MCS3 ", false,  850, 14 },
    { "11G  36M  ", false,  750, 17 },
    { "HT20 MCS5 ", false,  650, 20 },
    { "HT20 MCS7S", false,  550, 24 },
    { "HT40 MCS5 ", true,   480, 27 },
    { "HT40 MCS7S", true,   420, 30 },
};

int rate_ctrl_choose_initial_rung(int snr_db, bool allow_ht40) {
    int max_r = allow_ht40 ? (RATE_CTRL_LADDER_LEN - 1) : 5;
    for (int r = max_r; r >= 0; r--) {
        if (snr_db >= g_rate_ladder_meta[r].min_snr_db) {
            return r;
        }
    }
    return 0;
}

bool rate_ctrl_rung_is_ht40(int rung) {
    if (rung < 0 || rung >= RATE_CTRL_LADDER_LEN) {
        return false;
    }
    return g_rate_ladder_meta[rung].is_ht40;
}

uint32_t rate_ctrl_ctrl_rtt_ref_us(int rung) {
    if (rung < 0) rung = 0;
    if (rung >= RATE_CTRL_LADDER_LEN) rung = RATE_CTRL_LADDER_LEN - 1;
    /* Nominal 2-way control PING+PONG air time + RX ctrl wakeup/SIFS overhead */
    return (g_rate_ladder_meta[rung].pkt_us * 2U) + RATE_CTRL_RTT_BASE_OH_US;
}

void rate_ctrl_init(rate_ctrl_state_t *st, int init_rung, bool allow_ht40) {
    /*
     * Sessions negotiated as HT20 (allow_ht40 == false, e.g. initial SNR < 27 dB)
     * intentionally cap max_rung = 5 (HT20 MCS7S) so RATE_ACT_BW_UP is unreachable
     * without a re-handshake, matching the RX radio's 20 MHz channel configuration.
     */
    st->allow_ht40 = allow_ht40;
    st->max_rung = allow_ht40 ? (RATE_CTRL_LADDER_LEN - 1) : 5;
    if (init_rung < 0) init_rung = 0;
    if (init_rung > st->max_rung) init_rung = st->max_rung;
    st->rung = init_rung;
    st->clean_epochs = 0;
    st->holdoff_epochs = 0;
}

rate_ctrl_action_t rate_ctrl_step(rate_ctrl_state_t *st,
                                  int eff_snr_db,
                                  float per_pct,
                                  uint32_t ctrl_rtt_p95_us,
                                  uint32_t ctrl_rtt_samples,
                                  uint32_t ctrl_rtt_ref_us) {
    int prev = st->rung;
    bool prev_ht40 = g_rate_ladder_meta[prev].is_ht40;

    bool rtt_enabled = (ctrl_rtt_ref_us > 0);
    bool rtt_valid   = rtt_enabled && (ctrl_rtt_samples >= RATE_CTRL_MIN_RTT_SAMPLES);
    bool rtt_bloat   = rtt_valid && (ctrl_rtt_p95_us > ctrl_rtt_ref_us * 3U);
    bool snr_below   = eff_snr_db < g_rate_ladder_meta[prev].min_snr_db;

    /* Fast-Down: immediate 1- or 2-rung reduction */
    if (per_pct >= RATE_SEVERE_DOWN_PER_PCT && prev > 0) {
        int next = prev - 2;
        if (next < 0) next = 0;
        st->rung = next;
        st->clean_epochs = 0;
        st->holdoff_epochs = RATE_DOWN_HOLDOFF_EPOCHS;
        return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                   ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
    }

    if ((per_pct >= RATE_FAST_DOWN_PER_PCT || rtt_bloat || snr_below) && prev > 0) {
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

    /* Slow-Up: require sustained clean epochs + SNR margin + valid Control RTT p95 <= 2x ref */
    if (prev < st->max_rung) {
        int next = prev + 1;
        bool rtt_ok = !rtt_enabled || (rtt_valid && (ctrl_rtt_p95_us <= ctrl_rtt_ref_us * 2U));
        bool snr_ok = eff_snr_db >= (g_rate_ladder_meta[next].min_snr_db + RATE_HYST_SNR_MARGIN_DB);
        if (per_pct < RATE_UP_MAX_PER_PCT && rtt_ok && snr_ok) {
            st->clean_epochs++;
            if (st->clean_epochs >= RATE_UP_CLEAN_EPOCHS) {
                st->rung = next;
                st->clean_epochs = 0;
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
