// SPDX-License-Identifier: Apache-2.0
#include "rate_ctrl.h"

#include <string.h>

#define RATE_HYST_SNR_MARGIN_DB       3
#define RATE_UP_CLEAN_EPOCHS          4
#define RATE_FAST_RAMP_CLEAN_EPOCHS   1
#define RATE_DOWN_HOLDOFF_EPOCHS      2
#define RATE_PROBE_REVERT_HOLDOFF     1
#define RATE_PROBE_BASE_COOLDOWN      8U
#define RATE_PROBE_MAX_FAIL_CNT       3U
#define RATE_FAST_DOWN_PER_PCT        10.0f
#define RATE_SEVERE_DOWN_PER_PCT      35.0f
#define RATE_RTT_BLOAT_MIN_PER_PCT    6.0f
#define RATE_RTT_BLOAT_MULT           5U
#define RATE_UP_MAX_PER_PCT           2.0f
#define RATE_FAST_JUMP_MAX_PER_PCT    1.0f
#define RATE_CTRL_RTT_BASE_OH_US      2000U

/* Goodput-based rung selection & probe-tax accounting constants (physics-derived, rung-agnostic) */
#define RATE_NOMINAL_PAYLOAD_BITS     (1458.0f * 8.0f) /* ESP-NOW v2.0 full-MTU payload */
#define RATE_EWMA_ALPHA               0.25f
#define RATE_EWMA_MAX_AGE_EPOCHS      120U  /* Matches max cap backoff horizon (30 << 2 = 120 ep = 60 s) */
#define RATE_GP_MIN_REF_MBPS          0.5f
#define RATE_PROBE_GP_REGRESS_RATIO   0.85f /* vs pre-probe EWMA to avoid reverting on 1-epoch peak jitter */
#define RATE_GP_REV_RATIO             0.80f
#define RATE_GP_REV_RTT_RATIO         0.90f
#define RATE_GP_REV_RTT_MIN_PER_PCT   0.5f
#define RATE_GP_REV_RTT_MULT          3U
#define RATE_GP_REV_EPOCHS_REQ        2U
#define RATE_DOWN_PROBE_EFF_RATIO     0.50f /* ~0.80 FEC/MAC eff * 0.65 retry eff: down-probe if gp < 0.50 * nominal(down_r) */
#define RATE_DOWN_PROBE_WIN_RATIO     0.95f /* Keep lower rung if it matches (>=95%) or beats higher rung */
#define RATE_DOWN_PROBE_EPOCHS_REQ    2U    /* Require 2 consecutive under-efficient epochs to ignore 1-ep jitter */
#define RATE_PROBE_TAX_BUDGET_FRAC    0.10f /* Cap amortized goodput lost to failed probes at <= 10% (cf. Minstrel) */
#define RATE_CAP_FAILS_TO_LOWER       2U
#define RATE_CAP_BASE_BACKOFF_EPOCHS  30U   /* 15s -> 30s (60) -> 60s (120) */
#define RATE_CAP_MAX_BACKOFF_STAGE    2U
#define RATE_CAP_SNR_UNLOCK_DB        6
#define RATE_CAP_SNR_UNLOCK_EPOCHS    4U
#define RATE_CAP_GP_UNLOCK_RATIO      1.25f
#define RATE_CAP_GP_UNLOCK_PER_PCT    1.0f
#define RATE_CAP_GP_UNLOCK_EPOCHS     6U
#define RATE_CAP_PROMOTE_PER_PCT      2.0f
#define RATE_CAP_PROMOTE_RATIO        0.92f
#define RATE_CAP_PROMOTE_GOOD_EPOCHS  3U
#define RATE_CAP_PROBE_MAX_BAD_EPOCHS 3U
#define RATE_CAP_UNDO_MAX_RATIO       1.05f /* If stepping down gains <= 5% and lower rung is also depressed, undo false strike */
#define RATE_CAP_UNDO_BREATHER_EPOCHS 4U    /* 2 s breather after counterfactual strike rollback */
#define RATE_HT20_ROBUST_BASE_RUNG    4     /* HT20 MCS4L (16-QAM 3/4): base rung below HT40 MCS4L (8) */

/*
 * 13-rung monotonic 802.11n LGI-first ladder (HT20 rungs 0..7, HT40 rungs 8..12):
 * - All rungs 0..11 use LGI (800 ns guard interval) for indoor multipath immunity
 *   (delay spreads >100-300 ns cause severe ISI under 400 ns SGI).
 * - Replaces brittle HT20 MCS7_SGI with HT20 MCS6_LGI (58.5M) and HT20 MCS7_LGI (65M).
 * - Adds intermediate HT40 rungs: MCS4_LGI (81M, 16-QAM 3/4), MCS5_LGI (108M),
 *   MCS6_LGI (121.5M), MCS7_LGI (135M), reserving MCS7_SGI (150M) for clean near-range.
 */
const rate_ctrl_rung_meta_t g_rate_ladder_meta[RATE_CTRL_LADDER_LEN] = {
    { "HT20 MCS0L", false, 2300,  0 }, /*  0:   6.5 Mbps (BPSK   1/2, LGI) */
    { "HT20 MCS1L", false, 1350,  8 }, /*  1:  13.0 Mbps (QPSK   1/2, LGI) */
    { "HT20 MCS2L", false, 1050, 12 }, /*  2:  19.5 Mbps (QPSK   3/4, LGI) */
    { "HT20 MCS3L", false,  850, 16 }, /*  3:  26.0 Mbps (16-QAM 1/2, LGI) */
    { "HT20 MCS4L", false,  700, 20 }, /*  4:  39.0 Mbps (16-QAM 3/4, LGI) */
    { "HT20 MCS5L", false,  600, 24 }, /*  5:  52.0 Mbps (64-QAM 2/3, LGI) */
    { "HT20 MCS6L", false,  550, 26 }, /*  6:  58.5 Mbps (64-QAM 3/4, LGI) */
    { "HT20 MCS7L", false,  510, 28 }, /*  7:  65.0 Mbps (64-QAM 5/6, LGI) */
    { "HT40 MCS4L", true,   460, 29 }, /*  8:  81.0 Mbps (16-QAM 3/4, LGI) */
    { "HT40 MCS5L", true,   410, 33 }, /*  9: 108.0 Mbps (64-QAM 2/3, LGI) */
    { "HT40 MCS6L", true,   380, 38 }, /* 10: 121.5 Mbps (64-QAM 3/4, LGI) */
    { "HT40 MCS7L", true,   350, 42 }, /* 11: 135.0 Mbps (64-QAM 5/6, LGI) */
    { "HT40 MCS7S", true,   320, 46 }, /* 12: 150.0 Mbps (64-QAM 5/6, SGI) */
};

int rate_ctrl_choose_initial_rung(int snr_db, bool allow_ht40) {
    if (allow_ht40) {
        if (snr_db >= 52) return 10; /* HT40 MCS6L (near-range; fast-ramp probes MCS7L/7S) */
        if (snr_db >= 46) return  9; /* HT40 MCS5L */
        if (snr_db >= 32) return  8; /* HT40 MCS4L (robust 16-QAM 3/4; fast-ramp probes MCS5L in 500ms) */
    }
    if (snr_db >= 31) return 7; /* HT20 MCS7L */
    if (snr_db >= 27) return 5; /* HT20 MCS5L */
    if (snr_db >= 23) return 4; /* HT20 MCS4L */
    if (snr_db >= 19) return 3; /* HT20 MCS3L */
    if (snr_db >= 15) return 2; /* HT20 MCS2L */
    if (snr_db >= 11) return 1; /* HT20 MCS1L */
    return 0;
}

bool rate_ctrl_rung_is_ht40(int rung) {
    if (rung < 0 || rung >= RATE_CTRL_LADDER_LEN) {
        return false;
    }
    return g_rate_ladder_meta[rung].is_ht40;
}

bool rate_ctrl_rung_is_64qam(int rung) {
    /* 64-QAM rungs: HT20 MCS5L..7L (5..7) and HT40 MCS5L..7S (9..12) */
    return (rung >= 5 && rung <= 7) || (rung >= 9 && rung < RATE_CTRL_LADDER_LEN);
}

void rate_ctrl_watermarks(int rung, int *high_wm, int *low_wm) {
    int hi, lo;
    if (rung >= RATE_CTRL_FIRST_HT40_RUNG) {
        hi = 20;
        lo = 12;
    } else if (rung >= 3) {
        hi = 16;
        lo = 8;
    } else if (rung >= 1) {
        hi = 8;
        lo = 4;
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

float rate_ctrl_nominal_mbps(int rung) {
    if (rung < 0) rung = 0;
    if (rung >= RATE_CTRL_LADDER_LEN) rung = RATE_CTRL_LADDER_LEN - 1;
    return RATE_NOMINAL_PAYLOAD_BITS / (float)g_rate_ladder_meta[rung].pkt_us;
}

void rate_ctrl_init(rate_ctrl_state_t *st, int init_rung, bool allow_ht40) {
    memset(st, 0, sizeof(*st));
    st->allow_ht40 = allow_ht40;
    st->max_rung = allow_ht40 ? (RATE_CTRL_LADDER_LEN - 1) : RATE_CTRL_MAX_HT20_RUNG;
    st->soft_cap_rung = st->max_rung;
    if (init_rung < 0) init_rung = 0;
    if (init_rung > st->max_rung) init_rung = st->max_rung;
    st->rung = init_rung;
    st->pre_probe_rung = init_rung;
    st->fast_ramp_epochs = RATE_CTRL_FAST_RAMP_EPOCHS;
}

void rate_ctrl_set_max_rung(rate_ctrl_state_t *st, int max_rung) {
    if (!st) return;
    int hw_max = st->allow_ht40 ? (RATE_CTRL_LADDER_LEN - 1) : RATE_CTRL_MAX_HT20_RUNG;
    if (max_rung < 0) max_rung = 0;
    if (max_rung > hw_max) max_rung = hw_max;
    st->max_rung = max_rung;
    if (st->soft_cap_rung > st->max_rung) {
        st->soft_cap_rung = st->max_rung;
    }
    if (st->rung > st->max_rung) {
        st->rung = st->max_rung;
    }
    if (st->pre_probe_rung > st->max_rung) {
        st->pre_probe_rung = st->max_rung;
    }
}

void rate_ctrl_trigger_fast_ramp(rate_ctrl_state_t *st) {
    if (!st) return;
    st->fast_ramp_epochs = RATE_CTRL_FAST_RAMP_EPOCHS;
    st->holdoff_epochs = 0;
    st->clean_epochs = 0;
    st->gp_rev_epochs = 0;
    st->down_probe_epochs = 0;
    st->just_stepped_up = false;
    st->just_probed_down = false;
    st->probe_tax_debt_mbps = 0.0f;
    st->soft_cap_rung = st->max_rung;
    st->cap_probe_timer = 0;
    st->cap_backoff_stage = 0;
    st->cap_snr_db = 0;
    st->cap_gp_mbps = 0.0f;
    st->cap_snr_improve_epochs = 0;
    st->cap_gp_recover_epochs = 0;
    st->cap_probe_active = false;
    st->cap_probe_good_epochs = 0;
    st->cap_probe_bad_epochs = 0;
    st->retry_regime_hint = false;
    st->cca_regime_hint = false;
    st->tpc_probing_hint = false;
    st->cap_undo_valid = false;
    memset(st->probe_cooldown, 0, sizeof(st->probe_cooldown));
    memset(st->probe_fail_cnt, 0, sizeof(st->probe_fail_cnt));
    memset(st->down_probe_cooldown, 0, sizeof(st->down_probe_cooldown));
    memset(st->down_probe_fail_cnt, 0, sizeof(st->down_probe_fail_cnt));
    memset(st->cap_fail_cnt, 0, sizeof(st->cap_fail_cnt));
    memset(st->rung_ewma_mbps, 0, sizeof(st->rung_ewma_mbps));
    memset(st->rung_ewma_age, 0, sizeof(st->rung_ewma_age));
}

/*
 * Resting rung associated with `soft_cap_rung`:
 * When HT40 is allowed and `soft_cap_rung == RATE_CTRL_MAX_HT20_RUNG` (7, meaning HT40 MCS4L
 * is temporarily capped), the robust resting rung is HT20 MCS4L (4, 16-QAM 3/4) rather than
 * fragile 64-QAM HT20 MCS7L (7).
 */
static int cap_base_rung(const rate_ctrl_state_t *st) {
    if (st->allow_ht40 && st->soft_cap_rung == RATE_CTRL_MAX_HT20_RUNG) {
        return RATE_HT20_ROBUST_BASE_RUNG;
    }
    return st->soft_cap_rung;
}

void rate_ctrl_note_retry_regime(rate_ctrl_state_t *st, bool retry_regime) {
    if (!st) return;
    st->retry_regime_hint = retry_regime;
}

void rate_ctrl_note_cca_regime(rate_ctrl_state_t *st, bool cca_regime) {
    if (!st) return;
    st->cca_regime_hint = cca_regime;
}

void rate_ctrl_note_tpc_probing(rate_ctrl_state_t *st, bool tpc_probing) {
    if (!st) return;
    st->tpc_probing_hint = tpc_probing;
}

static void save_cap_undo(rate_ctrl_state_t *st, int failed_rung, float failed_gp_mbps) {
    if (failed_rung <= 0 || failed_rung >= RATE_CTRL_LADDER_LEN ||
        failed_gp_mbps <= RATE_GP_MIN_REF_MBPS) {
        st->cap_undo_valid = false;
        return;
    }
    if (st->allow_ht40 && failed_rung < RATE_CTRL_FIRST_HT40_RUNG) {
        st->cap_undo_valid = false;
        return;
    }
    st->cap_undo_valid          = true;
    st->cap_undo_rung           = (uint8_t)failed_rung;
    st->cap_undo_fail_cnt       = st->cap_fail_cnt[failed_rung];
    st->cap_undo_probe_fail_cnt = st->probe_fail_cnt[failed_rung];
    st->cap_undo_probe_cooldown = st->probe_cooldown[failed_rung];
    st->cap_undo_backoff_stage  = st->cap_backoff_stage;
    st->cap_undo_soft_cap_rung  = (int8_t)st->soft_cap_rung;
    st->cap_undo_probe_timer    = st->cap_probe_timer;
    st->cap_undo_snr_db         = st->cap_snr_db;
    st->cap_undo_gp_mbps        = st->cap_gp_mbps;
    st->cap_undo_failed_gp_mbps = failed_gp_mbps;
}

int rate_ctrl_equiv_max_pwr_snr(int snr_db, int8_t tx_pwr_qdbm, int8_t max_pwr_qdbm) {
    if (tx_pwr_qdbm <= 0 || max_pwr_qdbm <= 0) {
        return snr_db;
    }
    int delta_qdbm = (int)max_pwr_qdbm - (int)tx_pwr_qdbm;
    int delta_db = (delta_qdbm >= 0) ? ((delta_qdbm + 2) / 4) : ((delta_qdbm - 2) / 4);
    return snr_db + delta_db;
}

static void record_rung_cap_failure(rate_ctrl_state_t *st, int failed_rung, int cap_snr_db) {
    if (failed_rung <= 0 || failed_rung >= RATE_CTRL_LADDER_LEN) {
        return;
    }
    /*
     * When HT40 is allowed, HT20 64-QAM rungs (5..7) are bypassed by the
     * HT20 MCS4L (4) -> HT40 MCS4L (8) shortcut and already protected by per-rung
     * `probe_cooldown`. Never let HT20 5..7 failures lower `soft_cap_rung` below 7
     * or corrupt HT40's re-probe timer, which would permanently trap the link in HT20.
     */
    if (st->allow_ht40 && failed_rung < RATE_CTRL_FIRST_HT40_RUNG) {
        return;
    }
    int new_cap = failed_rung - 1;
    if (st->cap_probe_active) {
        if (new_cap < st->soft_cap_rung) {
            st->soft_cap_rung = new_cap;
        }
        if (st->cap_backoff_stage < RATE_CAP_MAX_BACKOFF_STAGE) {
            st->cap_backoff_stage++;
        }
        st->cap_probe_timer = (uint16_t)(RATE_CAP_BASE_BACKOFF_EPOCHS << st->cap_backoff_stage);
        st->cap_snr_db = cap_snr_db;
        st->cap_gp_mbps = st->rung_ewma_mbps[cap_base_rung(st)];
        st->cap_snr_improve_epochs = 0U;
        st->cap_gp_recover_epochs = 0U;
        st->cap_probe_active = false;
        st->cap_probe_good_epochs = 0U;
        st->cap_probe_bad_epochs = 0U;
        return;
    }

    if (st->cap_fail_cnt[failed_rung] < 255U) {
        st->cap_fail_cnt[failed_rung]++;
    }
    if (st->cap_fail_cnt[failed_rung] >= RATE_CAP_FAILS_TO_LOWER) {
        if (new_cap < st->soft_cap_rung) {
            st->soft_cap_rung = new_cap;
            st->cap_backoff_stage = 0U;
            st->cap_probe_timer = (uint16_t)RATE_CAP_BASE_BACKOFF_EPOCHS;
            st->cap_snr_db = cap_snr_db;
            st->cap_gp_mbps = st->rung_ewma_mbps[cap_base_rung(st)];
            st->cap_snr_improve_epochs = 0U;
            st->cap_gp_recover_epochs = 0U;
        } else if (new_cap == st->soft_cap_rung) {
            if (st->cap_backoff_stage < RATE_CAP_MAX_BACKOFF_STAGE) {
                st->cap_backoff_stage++;
            }
            st->cap_probe_timer = (uint16_t)(RATE_CAP_BASE_BACKOFF_EPOCHS << st->cap_backoff_stage);
            st->cap_snr_db = cap_snr_db;
            st->cap_gp_mbps = st->rung_ewma_mbps[cap_base_rung(st)];
            st->cap_snr_improve_epochs = 0U;
            st->cap_gp_recover_epochs = 0U;
        }
    }
}

static int step_down_target(int rung) {
    return (rung == RATE_CTRL_FIRST_HT40_RUNG) ? RATE_HT20_ROBUST_BASE_RUNG : (rung - 1);
}

static void debit_probe_tax(rate_ctrl_state_t *st, float base_mbps, float probe_mbps) {
    if (base_mbps <= RATE_GP_MIN_REF_MBPS || probe_mbps < 0.0f) {
        return;
    }
    float loss = base_mbps - probe_mbps;
    if (loss > 0.0f) {
        st->probe_tax_debt_mbps += loss;
        /* Cap accumulated debt at 1.0 full epoch of base goodput (<= 10 ep payoff at 10% tax) */
        float max_debt = base_mbps;
        if (st->probe_tax_debt_mbps > max_debt) {
            st->probe_tax_debt_mbps = max_debt;
        }
    }
}

static void update_rung_ewma(rate_ctrl_state_t *st, int rung, float goodput_mbps) {
    if (rung < 0 || rung >= RATE_CTRL_LADDER_LEN || goodput_mbps <= 0.0f) {
        return;
    }
    if (st->rung_ewma_mbps[rung] <= 0.0f || st->rung_ewma_age[rung] > RATE_EWMA_MAX_AGE_EPOCHS) {
        st->rung_ewma_mbps[rung] = goodput_mbps;
    } else {
        st->rung_ewma_mbps[rung] = (1.0f - RATE_EWMA_ALPHA) * st->rung_ewma_mbps[rung] +
                                   RATE_EWMA_ALPHA * goodput_mbps;
    }
    st->rung_ewma_age[rung] = 0U;
}

rate_ctrl_action_t rate_ctrl_step_ex(rate_ctrl_state_t *st,
                                     int eff_snr_db,
                                     float per_pct,
                                     float goodput_mbps,
                                     uint32_t ctrl_rtt_p95_us,
                                     uint32_t ctrl_rtt_samples,
                                     uint32_t ctrl_rtt_ref_us,
                                     int cap_snr_db) {
    int prev = st->rung;
    bool prev_ht40 = g_rate_ladder_meta[prev].is_ht40;
    bool was_probe = st->just_stepped_up;
    bool was_down_probe = st->just_probed_down;
    bool in_fast_ramp = (st->fast_ramp_epochs > 0U);
    if (st->fast_ramp_epochs > 0U) {
        st->fast_ramp_epochs--;
    }
    bool retry_hint = st->retry_regime_hint;
    bool cca_hint = st->cca_regime_hint;
    bool tpc_probing = st->tpc_probing_hint;
    st->retry_regime_hint = false;
    st->cca_regime_hint = false;
    st->tpc_probing_hint = false;
    st->just_stepped_up = false;
    st->just_probed_down = false;
    st->last_was_probe_revert = false;

    for (int r = 0; r < RATE_CTRL_LADDER_LEN; r++) {
        if (st->probe_cooldown[r] > 0) {
            st->probe_cooldown[r]--;
        }
        if (st->down_probe_cooldown[r] > 0) {
            st->down_probe_cooldown[r]--;
        }
        if (st->rung_ewma_mbps[r] > 0.0f && st->rung_ewma_age[r] < 65535U) {
            st->rung_ewma_age[r]++;
        }
    }

    if (st->soft_cap_rung < st->max_rung && st->cap_probe_timer > 0U && !st->cap_probe_active) {
        st->cap_probe_timer--;
        bool unlock_now = (st->cap_probe_timer == 0U);
        if (per_pct < RATE_UP_MAX_PER_PCT && cap_snr_db >= (st->cap_snr_db + RATE_CAP_SNR_UNLOCK_DB)) {
            st->cap_snr_improve_epochs++;
            if (st->cap_snr_improve_epochs >= RATE_CAP_SNR_UNLOCK_EPOCHS) {
                unlock_now = true;
            }
        } else {
            st->cap_snr_improve_epochs = 0U;
        }
        /* Interference-clearance unlock: sustained +25% goodput recovery on base_r..soft_cap_rung with PER < 1%
         * (covers HT20 MCS5L..7L when soft_cap_rung == 7 so climbing in HT20 doesn't block HT40 recovery) */
        int base_r = cap_base_rung(st);
        if (prev >= base_r && prev <= st->soft_cap_rung && st->cap_gp_mbps > RATE_GP_MIN_REF_MBPS &&
            goodput_mbps > 0.0f && per_pct < RATE_CAP_GP_UNLOCK_PER_PCT &&
            goodput_mbps >= (st->cap_gp_mbps * RATE_CAP_GP_UNLOCK_RATIO)) {
            st->cap_gp_recover_epochs++;
            if (st->cap_gp_recover_epochs >= RATE_CAP_GP_UNLOCK_EPOCHS) {
                unlock_now = true;
            }
        } else {
            st->cap_gp_recover_epochs = 0U;
        }
        if (unlock_now) {
            st->cap_probe_timer = 0U;
            st->cap_snr_improve_epochs = 0U;
            st->cap_gp_recover_epochs = 0U;
            st->probe_tax_debt_mbps = 0.0f;
            int unlock_rung = st->soft_cap_rung + 1;
            if (unlock_rung < RATE_CTRL_LADDER_LEN) {
                st->probe_cooldown[unlock_rung] = 0U;
            }
        }
    } else if (st->cap_probe_timer == 0U) {
        st->cap_snr_improve_epochs = 0U;
        st->cap_gp_recover_epochs = 0U;
    }

    bool rtt_enabled = (ctrl_rtt_ref_us > 0);
    bool rtt_valid   = rtt_enabled && (ctrl_rtt_samples >= RATE_CTRL_MIN_RTT_SAMPLES);
    bool rtt_bloat   = rtt_valid && (per_pct >= RATE_RTT_BLOAT_MIN_PER_PCT) &&
                       (ctrl_rtt_p95_us > ctrl_rtt_ref_us * RATE_RTT_BLOAT_MULT);
    bool snr_below   = eff_snr_db < g_rate_ladder_meta[prev].min_snr_db;
    bool any_down    = (per_pct >= RATE_FAST_DOWN_PER_PCT) || rtt_bloat || snr_below;

    /*
     * Robust HT20 CCA-contention guard:
     * On robust non-64-QAM HT20 rungs (BPSK/QPSK/16-QAM: HT20 MCS0L..4L) with
     * near-zero PER (< 0.5%) and ample SNR margin (>= min_snr + 6 dB), mild goodput
     * dips reflect external CCA medium sharing, not a PHY/EVM failure.
     */
    bool robust_ht20_cca = (!prev_ht40) && (!rate_ctrl_rung_is_64qam(prev)) &&
                           (per_pct < RATE_GP_REV_RTT_MIN_PER_PCT) &&
                           (eff_snr_db >= (g_rate_ladder_meta[prev].min_snr_db + 6));
    bool cca_contention  = cca_hint && (per_pct < RATE_UP_MAX_PER_PCT) && !any_down;

    /*
     * Counterfactual 1-epoch verification of the last low-PER soft-cap strike:
     * If stepping down hi -> lo failed to improve goodput (> +5%) and lo itself is
     * depressed under low PER (external CCA/interference burst hitting the channel),
     * roll back the false cap strike and backoff escalation while keeping a short breather.
     */
    bool rolled_back_cap_strike = false;
    if (st->cap_undo_valid) {
        st->cap_undo_valid = false;
        if (!any_down && per_pct < RATE_UP_MAX_PER_PCT && goodput_mbps > RATE_GP_MIN_REF_MBPS) {
            bool lo_fresh = (st->rung_ewma_mbps[prev] > RATE_GP_MIN_REF_MBPS) &&
                            (st->rung_ewma_age[prev] <= RATE_EWMA_MAX_AGE_EPOCHS);
            bool lo_depressed = cca_contention ||
                                (lo_fresh ? (goodput_mbps < st->rung_ewma_mbps[prev] * RATE_GP_REV_RATIO)
                                          : (goodput_mbps < rate_ctrl_nominal_mbps(prev) * RATE_DOWN_PROBE_EFF_RATIO));
            if (lo_depressed && goodput_mbps <= st->cap_undo_failed_gp_mbps * RATE_CAP_UNDO_MAX_RATIO) {
                int fr = (int)st->cap_undo_rung;
                st->soft_cap_rung          = (int)st->cap_undo_soft_cap_rung;
                st->cap_backoff_stage      = st->cap_undo_backoff_stage;
                st->cap_probe_timer        = st->cap_undo_probe_timer;
                st->cap_snr_db             = st->cap_undo_snr_db;
                st->cap_gp_mbps            = st->cap_undo_gp_mbps;
                st->cap_snr_improve_epochs = 0U;
                st->cap_gp_recover_epochs  = 0U;
                if (fr > 0 && fr < RATE_CTRL_LADDER_LEN) {
                    st->cap_fail_cnt[fr]   = st->cap_undo_fail_cnt;
                    st->probe_fail_cnt[fr] = st->cap_undo_probe_fail_cnt;
                    st->probe_cooldown[fr] = (st->cap_undo_probe_cooldown > RATE_CAP_UNDO_BREATHER_EPOCHS)
                                                 ? st->cap_undo_probe_cooldown
                                                 : (uint8_t)RATE_CAP_UNDO_BREATHER_EPOCHS;
                }
                st->probe_tax_debt_mbps = 0.0f;
                rolled_back_cap_strike = true;
            }
        }
    }

    /* Best fresh EWMA goodput among lower rungs (0 if none recently measured) */
    float lower_ref = 0.0f;
    for (int r = 0; r < prev; r++) {
        if (st->rung_ewma_age[r] <= RATE_EWMA_MAX_AGE_EPOCHS &&
            st->rung_ewma_mbps[r] > lower_ref) {
            lower_ref = st->rung_ewma_mbps[r];
        }
    }

    /*
     * Probe-failure fast revert: revert straight to pre_probe_rung and apply
     * exponential backoff (8 -> 16 -> 32 epochs) to the failed target rung.
     * Compare against pre_probe_rung's smoothed EWMA (when available) so a single
     * high-jitter epoch before step-up does not falsely revert a healthy probe.
     */
    if (was_probe) {
        float probe_ref = st->pre_probe_mbps;
        if (st->pre_probe_rung >= 0 && st->pre_probe_rung < RATE_CTRL_LADDER_LEN &&
            st->rung_ewma_mbps[st->pre_probe_rung] > RATE_GP_MIN_REF_MBPS) {
            probe_ref = st->rung_ewma_mbps[st->pre_probe_rung];
        }
        /* On robust HT20 at <0.5% PER + high SNR, ignore mild CCA jitter (require >35% drop) */
        float probe_ratio = robust_ht20_cca ? 0.65f : RATE_PROBE_GP_REGRESS_RATIO;
        bool gp_regress = (probe_ref > RATE_GP_MIN_REF_MBPS) && (goodput_mbps > 0.0f) &&
                          (goodput_mbps < probe_ref * probe_ratio);
        st->pre_probe_mbps = 0.0f;
        if ((any_down || gp_regress) && prev > 0) {
            int next = (st->pre_probe_rung >= 0 && st->pre_probe_rung < prev)
                           ? st->pre_probe_rung : (prev - 1);
            if (!any_down && (cca_contention || tpc_probing)) {
                /*
                 * External CCA burst or experimental TX power-backoff probe confounded
                 * this up-probe: revert cleanly (allowing tx_tpc to abort its power probe)
                 * without burning a soft-cap strike, cooldown escalation, or probe tax.
                 */
                st->cap_probe_active = false;
                st->cap_probe_good_epochs = 0U;
                st->cap_probe_bad_epochs = 0U;
                if (cca_contention && st->probe_cooldown[prev] < RATE_CAP_UNDO_BREATHER_EPOCHS) {
                    st->probe_cooldown[prev] = (uint8_t)RATE_CAP_UNDO_BREATHER_EPOCHS;
                }
                st->rung = next;
                st->clean_epochs = 0;
                st->gp_rev_epochs = 0;
                st->down_probe_epochs = 0;
                st->holdoff_epochs = RATE_PROBE_REVERT_HOLDOFF;
                st->fast_ramp_epochs = 0U;
                st->last_was_probe_revert = true;
                return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                           ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
            }
            if (!any_down && goodput_mbps > RATE_GP_MIN_REF_MBPS) {
                save_cap_undo(st, prev, goodput_mbps);
            }
            if (goodput_mbps > 0.0f) {
                debit_probe_tax(st, probe_ref, goodput_mbps);
            }
            if (st->probe_fail_cnt[prev] < RATE_PROBE_MAX_FAIL_CNT) {
                st->probe_fail_cnt[prev]++;
            }
            st->probe_cooldown[prev] = (uint8_t)(RATE_PROBE_BASE_COOLDOWN << (st->probe_fail_cnt[prev] - 1U));
            record_rung_cap_failure(st, prev, cap_snr_db);
            st->rung = next;
            st->clean_epochs = 0;
            st->gp_rev_epochs = 0;
            st->down_probe_epochs = 0;
            st->holdoff_epochs = RATE_PROBE_REVERT_HOLDOFF;
            st->fast_ramp_epochs = 0U; /* Exit fast ramp upon first ceiling hit */
            st->last_was_probe_revert = true;
            return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                       ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
        }
        /* Probe succeeded on its first epoch -> clear prior per-rung probe backoff */
        st->probe_fail_cnt[prev] = 0;
        st->probe_cooldown[prev] = 0;
        if (!st->cap_probe_active) {
            st->cap_fail_cnt[prev] = 0;
        }
    }

    /*
     * Down-probe evaluation (goodput-based rung selection):
     * We stepped down 1 rung to measure an unmeasured/stale lower rung while the
     * higher rung was underperforming its physical capacity.
     * - If the lower rung matches (>= 95%) or beats the higher rung: keep the
     *   lower rung, record its fresh EWMA, and penalize the higher rung.
     * - If the lower rung is worse (e.g. external CCA contention affecting all
     *   rungs equally): revert immediately back up, debit probe tax, and apply
     *   exponential backoff to down-probing from that rung.
     */
    if (was_down_probe) {
        int hi = st->pre_probe_rung;
        float probe_ref = st->pre_probe_mbps;
        st->pre_probe_mbps = 0.0f;
        /* If the lower rung itself hit a hard PER/SNR/RTT collapse (`any_down`),
         * do NOT revert UP to `hi` — fall through to normal FAST_DOWN/SEVERE_DOWN. */
        if (!any_down) {
            update_rung_ewma(st, prev, goodput_mbps);
            bool lower_won = (goodput_mbps > RATE_GP_MIN_REF_MBPS) &&
                             (probe_ref <= RATE_GP_MIN_REF_MBPS ||
                              goodput_mbps >= probe_ref * RATE_DOWN_PROBE_WIN_RATIO);
            if (lower_won) {
                if (hi > prev && hi < RATE_CTRL_LADDER_LEN) {
                    st->down_probe_fail_cnt[hi] = 0U;
                    st->down_probe_cooldown[hi] = 0U;
                    if (st->probe_fail_cnt[hi] < RATE_PROBE_MAX_FAIL_CNT) {
                        st->probe_fail_cnt[hi]++;
                    }
                    /* Back off re-probing `hi`, but do NOT count an exploratory down-probe as a hard soft-cap strike */
                    st->probe_cooldown[hi] = (uint8_t)(RATE_PROBE_BASE_COOLDOWN << (st->probe_fail_cnt[hi] - 1U));
                }
                /* Prevent cascading down-probe overshoot: let newly adopted `prev` settle before probing lower */
                st->down_probe_cooldown[prev] = RATE_PROBE_BASE_COOLDOWN;
                st->clean_epochs = 0;
                st->gp_rev_epochs = 0;
                st->down_probe_epochs = 0;
                st->holdoff_epochs = RATE_PROBE_REVERT_HOLDOFF;
                st->fast_ramp_epochs = 0U;
                return RATE_ACT_HOLD;
            }
            if (hi > prev && hi <= st->max_rung) {
            if (goodput_mbps > 0.0f) {
                debit_probe_tax(st, probe_ref, goodput_mbps);
            }
            if (st->down_probe_fail_cnt[hi] < RATE_PROBE_MAX_FAIL_CNT) {
                st->down_probe_fail_cnt[hi]++;
            }
            st->down_probe_cooldown[hi] = (uint8_t)(RATE_PROBE_BASE_COOLDOWN << (st->down_probe_fail_cnt[hi] - 1U));
            st->rung = hi;
            st->clean_epochs = 0;
            st->gp_rev_epochs = 0;
            st->down_probe_epochs = 0;
            st->holdoff_epochs = RATE_PROBE_REVERT_HOLDOFF;
            st->fast_ramp_epochs = 0U;
            st->last_was_probe_revert = true;
                return (!prev_ht40 && g_rate_ladder_meta[hi].is_ht40)
                           ? RATE_ACT_BW_UP : RATE_ACT_SLOW_UP;
            }
        }
    }

    if (per_pct >= RATE_SEVERE_DOWN_PER_PCT && prev >= 5) {
        /*
         * When crossing HT40 -> HT20, never land on fragile 64-QAM 5/6 (HT20 MCS7L):
         * - From HT40 MCS4L (8, 16-QAM 3/4) -> HT20 MCS3L (3, 16-QAM 1/2)
         * - From HT40 MCS5L (9, 64-QAM 2/3) -> HT20 MCS4L (4, 16-QAM 3/4)
         */
        int next = prev - 2;
        if (prev == RATE_CTRL_FIRST_HT40_RUNG) {
            next = 3; /* HT20 MCS3L */
        } else if (prev == RATE_CTRL_FIRST_HT40_RUNG + 1) {
            next = 4; /* HT20 MCS4L */
        }
        if (st->cap_probe_active) {
            record_rung_cap_failure(st, prev, cap_snr_db);
        }
        st->rung = next;
        st->clean_epochs = 0;
        st->gp_rev_epochs = 0;
        st->holdoff_epochs = RATE_DOWN_HOLDOFF_EPOCHS;
        st->fast_ramp_epochs = 0U;
        return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                   ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
    }

    if (any_down && prev > 0) {
        /*
         * Crossing HT40 MCS4L (8, 16-QAM 3/4) -> HT20 must land on HT20 MCS4L (4, same 16-QAM 3/4,
         * +3 dB SNR gain from half BW), NOT HT20 MCS7L (7, 64-QAM 5/6 which is much more fragile).
         */
        int next = (prev == RATE_CTRL_FIRST_HT40_RUNG) ? 4 : (prev - 1);
        if (st->cap_probe_active) {
            record_rung_cap_failure(st, prev, cap_snr_db);
        }
        st->rung = next;
        st->clean_epochs = 0;
        st->gp_rev_epochs = 0;
        st->holdoff_epochs = RATE_DOWN_HOLDOFF_EPOCHS;
        st->fast_ramp_epochs = 0U;
        return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                   ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
    }

    /* Pay down probe-tax debt on healthy resident epochs (at most 5% amortized probe tax) */
    if (goodput_mbps > 0.0f && st->probe_tax_debt_mbps > 0.0f) {
        st->probe_tax_debt_mbps -= goodput_mbps * RATE_PROBE_TAX_BUDGET_FRAC;
        if (st->probe_tax_debt_mbps < 0.0f) {
            st->probe_tax_debt_mbps = 0.0f;
        }
    }

    /*
     * Continuous goodput-reversal down-step: catches hidden MAC HW-retry stalls
     * whenever a fresh lower rung EWMA exceeds current goodput.
     * EWMA is NOT updated on reversing epochs so stalls do not contaminate the baseline.
     */
    bool rtt_elevated = rtt_valid && (per_pct >= RATE_GP_REV_RTT_MIN_PER_PCT) &&
                        (ctrl_rtt_p95_us > ctrl_rtt_ref_us * RATE_GP_REV_RTT_MULT);
    if (cca_contention || rolled_back_cap_strike) {
        /* External CCA burst: do not fire goodput-reversal and do not contaminate EWMA */
        st->gp_rev_epochs = 0U;
    } else if (prev > 0 && !robust_ht20_cca && goodput_mbps > 0.0f && lower_ref > RATE_GP_MIN_REF_MBPS) {
        bool gp_rev = (goodput_mbps < lower_ref * RATE_GP_REV_RATIO) ||
                      (rtt_elevated && (goodput_mbps < lower_ref * RATE_GP_REV_RTT_RATIO));
        if (gp_rev) {
            st->gp_rev_epochs++;
            if (st->gp_rev_epochs >= RATE_GP_REV_EPOCHS_REQ) {
                int next = step_down_target(prev);
                save_cap_undo(st, prev, goodput_mbps);
                if (st->probe_fail_cnt[prev] < RATE_PROBE_MAX_FAIL_CNT) {
                    st->probe_fail_cnt[prev]++;
                }
                st->probe_cooldown[prev] = (uint8_t)(RATE_PROBE_BASE_COOLDOWN << (st->probe_fail_cnt[prev] - 1U));
                record_rung_cap_failure(st, prev, cap_snr_db);
                st->rung = next;
                st->clean_epochs = 0;
                st->gp_rev_epochs = 0;
                st->down_probe_epochs = 0;
                st->holdoff_epochs = RATE_DOWN_HOLDOFF_EPOCHS;
                st->fast_ramp_epochs = 0U;
                return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                           ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
            }
        } else {
            st->gp_rev_epochs = 0U;
            update_rung_ewma(st, prev, goodput_mbps);
        }
    } else {
        st->gp_rev_epochs = 0U;
        update_rung_ewma(st, prev, goodput_mbps);
    }

    /*
     * Evaluate active soft-cap re-probe: promote `soft_cap_rung` once 3 consecutive
     * clean epochs (PER < 2%) maintain >= 0.92x the base rung's EWMA goodput
     * (tolerating normal +-8% epoch jitter while rejecting real HW-retry stalls).
     */
    if (st->cap_probe_active) {
        if (cca_contention) {
            /* Pause soft-cap re-probe evaluation during external CCA medium sharing */
            return RATE_ACT_HOLD;
        }
        int base_r = cap_base_rung(st);
        float cap_ref = (base_r >= 0 && base_r < RATE_CTRL_LADDER_LEN)
                            ? st->rung_ewma_mbps[base_r] : 0.0f;
        bool gp_ok = (goodput_mbps <= 0.0f || cap_ref <= RATE_GP_MIN_REF_MBPS) ||
                     (goodput_mbps >= cap_ref * RATE_CAP_PROMOTE_RATIO);
        if (per_pct < RATE_CAP_PROMOTE_PER_PCT && gp_ok) {
            st->cap_probe_good_epochs++;
            st->cap_probe_bad_epochs = 0U;
            if (st->cap_probe_good_epochs >= RATE_CAP_PROMOTE_GOOD_EPOCHS) {
                st->soft_cap_rung = prev;
                st->cap_probe_active = false;
                st->cap_probe_good_epochs = 0U;
                st->cap_probe_bad_epochs = 0U;
                st->cap_backoff_stage = 0U;
                st->cap_fail_cnt[prev] = 0U;
                st->probe_fail_cnt[prev] = 0U;
                st->probe_cooldown[prev] = 0U;
            }
        } else {
            st->cap_probe_good_epochs = 0U;
            st->cap_probe_bad_epochs++;
            if (st->cap_probe_bad_epochs >= RATE_CAP_PROBE_MAX_BAD_EPOCHS && prev > 0) {
                int next = (base_r >= 0 && base_r < prev) ? base_r : (prev - 1);
                if (goodput_mbps > RATE_GP_MIN_REF_MBPS) {
                    save_cap_undo(st, prev, goodput_mbps);
                }
                record_rung_cap_failure(st, prev, cap_snr_db);
                st->rung = next;
                st->clean_epochs = 0;
                st->gp_rev_epochs = 0;
                st->holdoff_epochs = RATE_DOWN_HOLDOFF_EPOCHS;
                st->fast_ramp_epochs = 0U;
                return (prev_ht40 && !g_rate_ladder_meta[next].is_ht40)
                           ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
            }
        }
        /* Do not step up further until the active cap re-probe resolves */
        if (st->cap_probe_active) {
            return RATE_ACT_HOLD;
        }
    }

    /* Holdoff countdown after a step-down */
    if (st->holdoff_epochs > 0) {
        st->holdoff_epochs--;
        st->clean_epochs = 0;
        st->down_probe_epochs = 0;
        return RATE_ACT_HOLD;
    }

    /*
     * Bidirectional goodput exploration (rung-agnostic down-probe):
     * If saturated goodput falls below 65% of the next-lower rung's theoretical
     * physical ceiling (`nominal_mbps(down_r)`) for 2 consecutive epochs AND that
     * lower rung has no fresh EWMA measurement, probe it for 1 epoch.
     * This works on any rung/BW without hardcoded Mbps floors; if the lower rung
     * is actually worse (e.g. external CCA contention), the next epoch reverts up
     * and applies exponential backoff + probe tax accounting.
     */
    if (prev > 0 && !robust_ht20_cca && !cca_contention && !tpc_probing &&
        goodput_mbps > 0.0f && st->down_probe_cooldown[prev] == 0U) {
        int dr = step_down_target(prev);
        bool dr_fresh = (st->rung_ewma_mbps[dr] > RATE_GP_MIN_REF_MBPS) &&
                        (st->rung_ewma_age[dr] <= RATE_EWMA_MAX_AGE_EPOCHS);
        bool eff_under = !dr_fresh && (goodput_mbps < rate_ctrl_nominal_mbps(dr) * RATE_DOWN_PROBE_EFF_RATIO);
        bool retry_under = retry_hint && (st->probe_tax_debt_mbps <= 0.0f);
        if (eff_under || retry_under) {
            st->down_probe_epochs++;
            if (st->down_probe_epochs >= RATE_DOWN_PROBE_EPOCHS_REQ) {
                st->pre_probe_rung = prev;
                st->pre_probe_mbps = goodput_mbps;
                st->rung = dr;
                st->clean_epochs = 0;
                st->gp_rev_epochs = 0;
                st->down_probe_epochs = 0;
                st->just_probed_down = true;
                return (prev_ht40 && !g_rate_ladder_meta[dr].is_ht40)
                           ? RATE_ACT_BW_DOWN : RATE_ACT_FAST_DOWN;
            }
        } else {
            st->down_probe_epochs = 0;
        }
    } else {
        st->down_probe_epochs = 0;
    }

    /* Effective ceiling: soft_cap_rung, or soft_cap_rung + 1 when cap re-probe timer expired */
    int eff_max_rung = st->soft_cap_rung;
    if (st->soft_cap_rung < st->max_rung && st->cap_probe_timer == 0U) {
        eff_max_rung = st->soft_cap_rung + 1;
    }
    if (eff_max_rung > st->max_rung) {
        eff_max_rung = st->max_rung;
    }

    /*
     * Step-Up:
     * - Startup/post-hop fast ramp: 1 clean epoch steps up +1 (or +2 within same BW
     *   if PER < 1% and SNR has full margin for prev+2).
     * - Steady state: 4 consecutive clean epochs (PER < 2% + SNR margin) steps up +1.
     */
    if (prev < eff_max_rung) {
        int next = prev + 1;
        bool is_ht40_shortcut = false;
        /*
         * When HT40 is allowed, SNR meets HT40 MCS4L's threshold (+hysteresis), and we
         * are at HT20 MCS4L..MCS7L (rungs 4..7), shortcut directly to HT40 MCS4L
         * (rung 8, 81M 16-QAM 3/4) without being blocked by per-rung probe cooldown or tax.
         * Below rung 8's SNR threshold, stay on normal HT20 step-up so low-SNR links do not
         * jump straight into HT40 MCS4L.
         */
        const int ht40_min_snr = g_rate_ladder_meta[RATE_CTRL_FIRST_HT40_RUNG].min_snr_db +
                                 RATE_HYST_SNR_MARGIN_DB;
        if (st->allow_ht40 &&
            prev >= RATE_HT20_ROBUST_BASE_RUNG &&
            prev <= RATE_CTRL_MAX_HT20_RUNG &&
            RATE_CTRL_FIRST_HT40_RUNG <= eff_max_rung &&
            eff_snr_db >= ht40_min_snr) {
            next = RATE_CTRL_FIRST_HT40_RUNG;
            is_ht40_shortcut = true;
        }
        bool snr_ok = (eff_snr_db >= (g_rate_ladder_meta[next].min_snr_db + RATE_HYST_SNR_MARGIN_DB));
        bool cooldown_ok = is_ht40_shortcut || (st->probe_cooldown[next] == 0);
        bool tax_ok = is_ht40_shortcut || in_fast_ramp || (st->probe_tax_debt_mbps <= 0.0f);
        /* Defer up-probe launch if current rung is itself dipping (< 85% of own EWMA) */
        bool up_stable = is_ht40_shortcut || in_fast_ramp ||
                         (goodput_mbps <= 0.0f) ||
                         (st->rung_ewma_mbps[prev] <= RATE_GP_MIN_REF_MBPS) ||
                         (goodput_mbps >= st->rung_ewma_mbps[prev] * RATE_PROBE_GP_REGRESS_RATIO);
        int req_clean = in_fast_ramp ? RATE_FAST_RAMP_CLEAN_EPOCHS : RATE_UP_CLEAN_EPOCHS;
        if (cooldown_ok && per_pct < RATE_UP_MAX_PER_PCT && snr_ok && !retry_hint && !cca_hint) {
            if (st->clean_epochs < req_clean) {
                st->clean_epochs++;
            }
            if (st->clean_epochs >= req_clean && tax_ok && up_stable) {
                /* Optional +2 jump during fast ramp within same BW when very clean AND not CCA-starved
                 * (>= 50% of current rung's nominal ceiling when saturated goodput is measured). */
                bool jump_gp_ok = (goodput_mbps <= 0.0f) ||
                                  (goodput_mbps >= rate_ctrl_nominal_mbps(prev) * 0.50f);
                if (!is_ht40_shortcut && in_fast_ramp && jump_gp_ok &&
                    per_pct < RATE_FAST_JUMP_MAX_PER_PCT && (prev + 2) <= eff_max_rung) {
                    int jump = prev + 2;
                    bool same_bw = (g_rate_ladder_meta[jump].is_ht40 == prev_ht40);
                    bool jump_snr_ok = eff_snr_db >= (g_rate_ladder_meta[jump].min_snr_db + RATE_HYST_SNR_MARGIN_DB);
                    if (same_bw && jump_snr_ok && st->probe_cooldown[jump] == 0) {
                        next = jump;
                    }
                }
                st->pre_probe_rung = prev;
                st->rung = next;
                st->clean_epochs = 0;
                st->gp_rev_epochs = 0;
                st->just_stepped_up = true;
                st->pre_probe_mbps = goodput_mbps;
                if (next > st->soft_cap_rung) {
                    st->cap_probe_active = true;
                    st->cap_probe_good_epochs = 0U;
                    st->cap_probe_bad_epochs = 0U;
                }
                return (!prev_ht40 && g_rate_ladder_meta[next].is_ht40)
                           ? RATE_ACT_BW_UP : RATE_ACT_SLOW_UP;
            }
        } else {
            st->clean_epochs = 0;
        }
    }

    return RATE_ACT_HOLD;
}

rate_ctrl_action_t rate_ctrl_step(rate_ctrl_state_t *st,
                                  int eff_snr_db,
                                  float per_pct,
                                  float goodput_mbps,
                                  uint32_t ctrl_rtt_p95_us,
                                  uint32_t ctrl_rtt_samples,
                                  uint32_t ctrl_rtt_ref_us) {
    return rate_ctrl_step_ex(st, eff_snr_db, per_pct, goodput_mbps,
                             ctrl_rtt_p95_us, ctrl_rtt_samples, ctrl_rtt_ref_us,
                             eff_snr_db);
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
