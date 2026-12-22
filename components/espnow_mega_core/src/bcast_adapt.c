// SPDX-License-Identifier: Apache-2.0
#include "bcast_adapt.h"

#include <string.h>

static const uint32_t s_pace_table[BCAST_ADAPT_PACE_LEVELS] = {
    BCAST_ADAPT_PACE_US_0,
    BCAST_ADAPT_PACE_US_1,
    BCAST_ADAPT_PACE_US_2,
};

uint32_t bcast_adapt_pace_for_level(uint8_t level, uint16_t est_chunks) {
    if (level >= BCAST_ADAPT_PACE_LEVELS) {
        level = BCAST_ADAPT_PACE_LEVELS - 1U;
    }
    uint32_t pace = s_pace_table[level];
    if (est_chunks > 1U) {
        uint32_t max_pace = BCAST_ADAPT_MAX_SPREAD_US / (uint32_t)est_chunks;
        if (max_pace < BCAST_ADAPT_PACE_US_0) {
            max_pace = BCAST_ADAPT_PACE_US_0;
        }
        if (pace > max_pace) {
            pace = max_pace;
        }
    }
    return pace;
}

void bcast_adapt_init(bcast_adapt_state_t *st, uint8_t fec_k) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->fec_k = (fec_k >= 4U && fec_k <= 12U) ? fec_k : BCAST_ADAPT_FEC_K_DEFAULT;
    st->fec_m = BCAST_ADAPT_FEC_M_MIN;
    st->pace_level = 0U;
    st->pace_us = BCAST_ADAPT_PACE_US_0;
    st->dwell_win = BCAST_ADAPT_MIN_DWELL_WIN;
    st->pace_dwell_win = BCAST_ADAPT_MIN_DWELL_WIN;
}

bool bcast_adapt_update(bcast_adapt_state_t *st, const bcast_adapt_input_t *in) {
    if (!st || !in) return false;

    uint8_t prev_m = st->fec_m;
    uint8_t prev_lvl = st->pace_level;
    uint32_t prev_pace = st->pace_us;
    st->want_mcs_down = false;

    if (st->dwell_win < 255U) {
        st->dwell_win++;
    }
    if (st->pace_dwell_win < 255U) {
        st->pace_dwell_win++;
    }

    if (!in->has_feedback) {
        st->leader_active = false;
        st->clean_win = 0U;
        st->unburst_win = 0U;
        if (st->no_fb_win < 255U) {
            st->no_fb_win++;
        }
        /* Leaderless fallback: decay back toward RS(8,2)D2 / pace220 */
        if (st->no_fb_win >= BCAST_ADAPT_LEADER_DECAY_WIN) {
            if (st->pace_level > 0U && st->pace_dwell_win >= BCAST_ADAPT_MIN_DWELL_WIN) {
                st->pace_level--;
                st->pace_dwell_win = 0U;
                st->steps_down++;
            } else if (st->fec_m > BCAST_ADAPT_FEC_M_MIN && st->dwell_win >= BCAST_ADAPT_MIN_DWELL_WIN) {
                st->fec_m--;
                st->dwell_win = 0U;
                st->steps_down++;
            }
        }
        st->pace_us = bcast_adapt_pace_for_level(st->pace_level, in->est_chunks);
        return (st->fec_m != prev_m) || (st->pace_level != prev_lvl) || (st->pace_us != prev_pace);
    }

    st->leader_active = true;
    st->no_fb_win = 0U;

    float exp_loss_per_blk = (in->pre_fec_loss_pct / 100.0f) * (float)st->fec_k;
    float up_thresh = BCAST_ADAPT_STEP_UP_RATIO * (float)st->fec_m;
    float down_thresh = BCAST_ADAPT_STEP_DOWN_RATIO * (float)st->fec_m;

    bool need_more_fec = (exp_loss_per_blk >= up_thresh) || (in->residual_drops > 0U);
    bool fec_clean = (exp_loss_per_blk < down_thresh) && (in->residual_drops == 0U);
    bool bursty = (in->max_loss_run >= BCAST_ADAPT_BURST_RUN_THRESH);

    if (fec_clean) {
        if (st->clean_win < 255U) st->clean_win++;
    } else {
        st->clean_win = 0U;
    }

    if (!bursty && in->residual_drops == 0U) {
        if (st->unburst_win < 255U) st->unburst_win++;
    } else {
        st->unburst_win = 0U;
    }

    /* 1. FEC M actuator (independent dwell from pace so bursts are never suppressed) */
    if (st->dwell_win >= BCAST_ADAPT_MIN_DWELL_WIN) {
        if (need_more_fec && st->fec_m < BCAST_ADAPT_FEC_M_MAX) {
            st->fec_m++;
            st->dwell_win = 0U;
            st->clean_win = 0U;
            st->steps_up++;
        } else if (st->clean_win >= BCAST_ADAPT_DOWN_HYST_WIN && st->fec_m > BCAST_ADAPT_FEC_M_MIN) {
            st->fec_m--;
            st->dwell_win = 0U;
            st->clean_win = 0U;
            st->steps_down++;
        }
    }

    /* 2. Pace actuator (widen on bursty runs >= 2 even while M is stepping) */
    if (st->pace_dwell_win >= BCAST_ADAPT_MIN_DWELL_WIN) {
        if (bursty && st->pace_level < (BCAST_ADAPT_PACE_LEVELS - 1U)) {
            st->pace_level++;
            st->pace_dwell_win = 0U;
            st->unburst_win = 0U;
            st->steps_up++;
        } else if (st->unburst_win >= BCAST_ADAPT_DOWN_HYST_WIN && st->pace_level > 0U) {
            st->pace_level--;
            st->pace_dwell_win = 0U;
            st->unburst_win = 0U;
            st->steps_down++;
        }
    }

    /* 3. MCS downshift signal only if already saturated at M=4 + max pace after dwell */
    if (in->residual_drops > 0U &&
        prev_m == BCAST_ADAPT_FEC_M_MAX &&
        prev_lvl == (BCAST_ADAPT_PACE_LEVELS - 1U) &&
        st->fec_m == BCAST_ADAPT_FEC_M_MAX &&
        st->pace_level == (BCAST_ADAPT_PACE_LEVELS - 1U) &&
        st->dwell_win >= BCAST_ADAPT_MIN_DWELL_WIN &&
        st->pace_dwell_win >= BCAST_ADAPT_MIN_DWELL_WIN) {
        st->want_mcs_down = true;
    }

    st->pace_us = bcast_adapt_pace_for_level(st->pace_level, in->est_chunks);
    return (st->fec_m != prev_m) || (st->pace_level != prev_lvl) ||
           (st->pace_us != prev_pace) || st->want_mcs_down;
}
