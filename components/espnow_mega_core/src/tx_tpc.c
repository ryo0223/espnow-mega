// SPDX-License-Identifier: Apache-2.0
#include "tx_tpc.h"
#include "rate_ctrl.h"

#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_err.h"
#include "esp_log.h"
#include "esp_wifi.h"
#endif

static int8_t clamp_qdbm(int8_t pwr, int8_t lo, int8_t hi) {
    if (pwr < lo) return lo;
    if (pwr > hi) return hi;
    return pwr;
}

static void update_rssi_ewma(tx_tpc_state_t *st, int8_t peer_rssi_dbm) {
    int32_t sample_q4 = (int32_t)peer_rssi_dbm * 16;
    if (!st->rssi_valid) {
        st->rssi_ewma_q4 = (int16_t)sample_q4;
        st->rssi_valid = true;
    } else {
        /* EWMA alpha = 1/4: smooths single-packet multipath fades while converging in ~3-4 epochs */
        int32_t prev_q4 = (int32_t)st->rssi_ewma_q4;
        int32_t next_q4 = prev_q4 + ((sample_q4 - prev_q4) / 4);
        st->rssi_ewma_q4 = (int16_t)next_q4;
    }
    st->last_rssi_dbm = peer_rssi_dbm;
}

/* Map strong near-range smoothed peer RSSI (> -52 dBm) into the 13-15 dBm (52-60 qdBm) band. */
static int8_t near_range_target_qdbm(int16_t rssi_q4, int8_t max_pwr_qdbm) {
    int8_t target;
    if (rssi_q4 >= (-44 * 16)) {
        target = TX_TPC_NEAR_MIN_QDBM; /* 13.0 dBm */
    } else if (rssi_q4 >= (-48 * 16)) {
        target = TX_TPC_NEAR_MID_QDBM; /* 14.0 dBm */
    } else {
        target = TX_TPC_NEAR_MAX_QDBM; /* 15.0 dBm */
    }
    if (target > max_pwr_qdbm) {
        target = max_pwr_qdbm;
    }
    return target;
}

static void enter_max_mode(tx_tpc_state_t *st) {
    st->mode = TX_TPC_MODE_MAX;
    st->reduced = false;
    st->cur_pwr_qdbm = st->max_pwr_qdbm;
    st->weak_count = 0U;
    st->degrade_count = 0U;
    st->base_epochs = 0U;
    st->probe_epochs = 0U;
}

void tx_tpc_init(tx_tpc_state_t *st, int8_t max_pwr_qdbm, bool enabled) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->max_pwr_qdbm  = clamp_qdbm(max_pwr_qdbm, TX_TPC_ABS_MIN_QDBM, TX_TPC_DEFAULT_MAX_QDBM);
    st->peer_pwr_qdbm = st->max_pwr_qdbm;
    st->cur_pwr_qdbm  = st->max_pwr_qdbm;
    st->last_rssi_dbm = -127;
    st->rssi_ewma_q4  = (int16_t)(-127 * 16);
    st->fail_rssi_dbm = -127;
    st->mode          = TX_TPC_MODE_MAX;
    st->rssi_valid    = false;
    st->enabled       = enabled;
    st->reduced       = false;
    st->hw_applied    = false;
}

int8_t tx_tpc_update_ex(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                        float goodput_mbps, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;

    update_rssi_ewma(st, peer_rssi_dbm);
    int8_t prev_pwr = st->cur_pwr_qdbm;
    int8_t smoothed = tx_tpc_smoothed_rssi(st);

    if (!st->enabled) {
        enter_max_mode(st);
        st->probe_cooldown = 0U;
        st->probe_stage = 0U;
        if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
        return st->cur_pwr_qdbm;
    }

    bool desk_sat = (st->rssi_ewma_q4 > (TX_TPC_SAT_RSSI_DBM * 16));

    if (st->mode == TX_TPC_MODE_MAX) {
        if (desk_sat) {
            /* Unambiguous near-field RX overload (> -25 dBm): reduce immediately */
            int8_t target = near_range_target_qdbm(st->rssi_ewma_q4, st->max_pwr_qdbm);
            st->mode = TX_TPC_MODE_REDUCED;
            st->reduced = true;
            st->cur_pwr_qdbm = target;
            st->probe_cooldown = 0U;
            st->probe_stage = 0U;
            st->base_epochs = 0U;
            st->weak_count = 0U;
            st->degrade_count = 0U;
        } else if (st->rssi_ewma_q4 > (TX_TPC_REDUCE_RSSI_DBM * 16)) {
            /* Ambiguous strong-RSSI zone (-52..-25 dBm): require goodput-verified reversible probe */
            if (st->probe_cooldown > 0U) {
                if (st->fail_rssi_dbm > -120 && smoothed >= (st->fail_rssi_dbm + TX_TPC_PROBE_UNLOCK_DB)) {
                    st->probe_cooldown = 0U;
                    st->probe_stage = 0U;
                } else {
                    st->probe_cooldown--;
                }
            }
            if (st->probe_cooldown == 0U && goodput_mbps > 0.5f) {
                if (st->base_epochs == 0U) {
                    st->base_mbps = goodput_mbps;
                    st->base_epochs = 1U;
                } else if (goodput_mbps < st->base_mbps * TX_TPC_BASE_STABLE_LOW ||
                           goodput_mbps > st->base_mbps * TX_TPC_BASE_STABLE_HIGH) {
                    /* Active startup / MCS transition: reset baseline instead of confounding probe */
                    st->base_mbps = goodput_mbps;
                    st->base_epochs = 1U;
                } else {
                    st->base_mbps = 0.5f * st->base_mbps + 0.5f * goodput_mbps;
                    st->base_epochs++;
                }
                if (st->base_epochs >= TX_TPC_BASE_EPOCHS_REQ) {
                    /* Start ambiguous-zone probe gently at 15.0 dBm (never jump straight to 14/13 dBm) */
                    int8_t target = (TX_TPC_NEAR_MAX_QDBM < st->max_pwr_qdbm)
                                        ? TX_TPC_NEAR_MAX_QDBM : st->max_pwr_qdbm;
                    st->base_epochs = 0U;
                    if (target < st->max_pwr_qdbm) {
                        st->mode = TX_TPC_MODE_PROBING;
                        st->reduced = true;
                        st->cur_pwr_qdbm = target;
                        st->probe_epochs = 0U;
                    }
                }
            } else if (goodput_mbps <= 0.5f) {
                st->base_epochs = 0U;
            }
        } else {
            st->base_epochs = 0U;
            if (st->probe_cooldown > 0U) {
                st->probe_cooldown--;
            }
        }
    } else if (st->mode == TX_TPC_MODE_PROBING) {
        if (desk_sat) {
            st->mode = TX_TPC_MODE_REDUCED;
            st->reduced = true;
            st->cur_pwr_qdbm = near_range_target_qdbm(st->rssi_ewma_q4, st->max_pwr_qdbm);
            st->probe_stage = 0U;
            st->probe_cooldown = 0U;
            st->weak_count = 0U;
            st->degrade_count = 0U;
        } else {
            st->probe_epochs++;
            if (st->probe_epochs >= TX_TPC_PROBE_EPOCHS_REQ) {
                bool probe_won = (goodput_mbps > 0.5f) && (st->base_mbps > 0.5f) &&
                                 (goodput_mbps >= st->base_mbps * TX_TPC_PROBE_GAIN_RATIO);
                if (probe_won) {
                    st->mode = TX_TPC_MODE_REDUCED;
                    st->reduced = true;
                    if (goodput_mbps * 0.85f > st->base_mbps) {
                        st->base_mbps = goodput_mbps * 0.85f;
                    }
                    st->probe_stage = 0U;
                    st->probe_cooldown = 0U;
                    st->weak_count = 0U;
                    st->degrade_count = 0U;
                } else {
                    enter_max_mode(st);
                    st->fail_rssi_dbm = smoothed;
                    st->probe_cooldown = (uint16_t)(TX_TPC_PROBE_BASE_COOLDOWN << st->probe_stage);
                    if (st->probe_stage < TX_TPC_PROBE_MAX_STAGE) {
                        st->probe_stage++;
                    }
                }
            }
        }
    } else { /* TX_TPC_MODE_REDUCED */
        bool severe_regress = !desk_sat &&
                              (goodput_mbps > 0.5f) && (st->base_mbps > 0.5f) &&
                              (goodput_mbps < st->base_mbps * TX_TPC_REDUCED_SEVERE_RATIO);
        if (st->rssi_ewma_q4 > (TX_TPC_REDUCE_RSSI_DBM * 16)) {
            /* Strong non-deadband zone: revert on sustained collapse outside desk_sat */
            st->weak_count = 0U;
            if (severe_regress) {
                if (st->degrade_count < 255U) {
                    st->degrade_count++;
                }
                if (st->degrade_count >= TX_TPC_REDUCED_SEVERE_COUNT) {
                    enter_max_mode(st);
                    st->fail_rssi_dbm = smoothed;
                    st->probe_cooldown = (uint16_t)(TX_TPC_PROBE_BASE_COOLDOWN << st->probe_stage);
                    if (st->probe_stage < TX_TPC_PROBE_MAX_STAGE) {
                        st->probe_stage++;
                    }
                }
            } else {
                st->degrade_count = 0U;
                if (st->rssi_ewma_q4 >= (TX_TPC_STEP_FURTHER_RSSI_DBM * 16)) {
                    /* Only step further down (< 15 dBm) if post-reduction RSSI stays >= -44 dBm */
                    int8_t target = near_range_target_qdbm(st->rssi_ewma_q4, st->max_pwr_qdbm);
                    if (target < st->cur_pwr_qdbm) {
                        st->cur_pwr_qdbm = target;
                    }
                }
            }
        } else if (st->rssi_ewma_q4 <= (TX_TPC_RESTORE_RSSI_DBM * 16)) {
            if (st->weak_count < 255U) {
                st->weak_count++;
            }
            bool fast_restore = (st->rssi_ewma_q4 <= (TX_TPC_FAST_RESTORE_RSSI_DBM * 16));
            if (fast_restore || st->weak_count >= TX_TPC_RESTORE_HOLD_COUNT) {
                enter_max_mode(st);
            }
        } else {
            /* Deadband (-64..-52 dBm): revert fast (2 ep, <0.80x) at <= -56 dBm, or on sustained severe collapse (<0.70x, 6 ep) */
            st->weak_count = 0U;
            bool deadband_regress = (st->rssi_ewma_q4 <= (TX_TPC_DEADBAND_CHECK_DBM * 16)) &&
                                    goodput_mbps > 0.5f && st->base_mbps > 0.5f &&
                                    goodput_mbps < st->base_mbps * TX_TPC_REDUCED_REGRESS_RATIO;
            if (deadband_regress || severe_regress) {
                if (st->degrade_count < 255U) {
                    st->degrade_count++;
                }
                uint8_t need = deadband_regress ? TX_TPC_RESTORE_HOLD_COUNT : TX_TPC_REDUCED_SEVERE_COUNT;
                if (st->degrade_count >= need) {
                    enter_max_mode(st);
                    st->fail_rssi_dbm = smoothed;
                    st->probe_cooldown = (uint16_t)(TX_TPC_PROBE_BASE_COOLDOWN << st->probe_stage);
                    if (st->probe_stage < TX_TPC_PROBE_MAX_STAGE) {
                        st->probe_stage++;
                    }
                }
            } else {
                st->degrade_count = 0U;
            }
        }
    }

    if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
    return st->cur_pwr_qdbm;
}

int8_t tx_tpc_update(tx_tpc_state_t *st, int8_t peer_rssi_dbm, bool *changed) {
    return tx_tpc_update_ex(st, peer_rssi_dbm, 0.0f, changed);
}

int8_t tx_tpc_seed_from_handshake(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                                  bool same_channel, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;
    if (same_channel) {
        return tx_tpc_update(st, peer_rssi_dbm, changed);
    }
    if (!st->enabled) {
        int8_t prev_pwr = st->cur_pwr_qdbm;
        enter_max_mode(st);
        if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
        return st->cur_pwr_qdbm;
    }
    /* Across a channel hop, only reduce immediately on unambiguous near-field overload. */
    if (peer_rssi_dbm > (TX_TPC_SAT_RSSI_DBM + TX_TPC_CROSS_CH_SAT_MARGIN_DB)) {
        return tx_tpc_update(st, peer_rssi_dbm, changed);
    }
    return st->cur_pwr_qdbm;
}

static int8_t qam64_backoff_target_for_level(const tx_tpc_state_t *st, uint8_t level) {
    int32_t backoff = 0;
    if (level >= 2U) {
        backoff = TX_TPC_64QAM_BACKOFF2_QDBM;
    } else if (level == 1U) {
        backoff = TX_TPC_64QAM_BACKOFF_QDBM;
    }
    int32_t target = (int32_t)st->max_pwr_qdbm - backoff;
    if (target < TX_TPC_ABS_MIN_QDBM) target = TX_TPC_ABS_MIN_QDBM;
    if (target > st->max_pwr_qdbm) target = st->max_pwr_qdbm;
    return (int8_t)target;
}

static int8_t recompute_follower_pwr(tx_tpc_state_t *st, bool *changed) {
    int8_t prev_pwr = st->cur_pwr_qdbm;
    if (!st->enabled) {
        st->qam64_state = TX_TPC_64QAM_IDLE;
        st->qam64_cooldown = 0U;
        st->qam64_stage = 0U;
        st->qam64_low_snr_cnt = 0U;
        st->qam64_level = 0U;
        st->qam64_prev_level = 0U;
        st->qam64_stage1_rung = 0;
        st->qam64_prev_stage1_rung = 0;
        st->qam64_stage2_rung = 0;
        enter_max_mode(st);
        if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
        return st->cur_pwr_qdbm;
    }

    int8_t eff = clamp_qdbm(st->peer_pwr_qdbm, TX_TPC_ABS_MIN_QDBM, st->max_pwr_qdbm);
    uint8_t eff_level = 0U;
    if (st->is_64qam) {
        uint8_t active_lvl = 0U;
        int8_t stage1_min = st->qam64_stage1_rung;
        if (st->qam64_state == TX_TPC_64QAM_PROBING || st->qam64_state == TX_TPC_64QAM_LOCKED) {
            active_lvl = st->qam64_level;
        } else if (st->qam64_state == TX_TPC_64QAM_ARMED) {
            /* While armed for a probe, preserve only previously confirmed backoff & scope */
            active_lvl = st->qam64_prev_level;
            if (st->qam64_level == 1U) {
                stage1_min = st->qam64_prev_stage1_rung;
            }
        }
        if (active_lvl >= 2U && st->cur_rung >= st->qam64_stage2_rung) {
            eff_level = 2U;
        } else if (active_lvl >= 1U && st->cur_rung >= stage1_min) {
            eff_level = 1U;
        }
    }
    bool apply_64qam = (eff_level > 0U);
    if (apply_64qam) {
        int8_t cap = qam64_backoff_target_for_level(st, eff_level);
        if (eff > cap) {
            eff = cap;
        }
    }
    st->cur_pwr_qdbm = eff;
    st->reduced = (eff < st->max_pwr_qdbm);
    if (apply_64qam && st->qam64_state == TX_TPC_64QAM_PROBING && st->reduced) {
        st->mode = TX_TPC_MODE_PROBING;
    } else {
        st->mode = st->reduced ? TX_TPC_MODE_REDUCED : TX_TPC_MODE_MAX;
    }
    st->weak_count = 0U;
    st->degrade_count = 0U;
    if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
    return st->cur_pwr_qdbm;
}

int8_t tx_tpc_sync_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                          int8_t peer_rssi_dbm, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;

    if (!st->enabled) {
        update_rssi_ewma(st, peer_rssi_dbm);
        return recompute_follower_pwr(st, changed);
    }

    if (target_pwr_qdbm < TX_TPC_ABS_MIN_QDBM || target_pwr_qdbm > TX_TPC_DEFAULT_MAX_QDBM) {
        /* Legacy or uninitialized peer target: fall back to RSSI-only TPC */
        int8_t prev_pwr = st->cur_pwr_qdbm;
        int8_t r = tx_tpc_update(st, peer_rssi_dbm, NULL);
        st->peer_pwr_qdbm = r;
        int8_t eff = recompute_follower_pwr(st, NULL);
        if (changed) *changed = (eff != prev_pwr);
        return eff;
    }

    update_rssi_ewma(st, peer_rssi_dbm);
    st->peer_pwr_qdbm = clamp_qdbm(target_pwr_qdbm, TX_TPC_ABS_MIN_QDBM, st->max_pwr_qdbm);
    return recompute_follower_pwr(st, changed);
}

void tx_tpc_note_cca_regime(tx_tpc_state_t *st, bool cca_regime) {
    if (!st) return;
    st->cca_regime_hint = cca_regime;
}

int8_t tx_tpc_on_rate_step(tx_tpc_state_t *st, int prev_rung, int new_rung,
                           int eff_snr_db, float per_pct, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;

    bool cca_hint = st->cca_regime_hint;
    st->cca_regime_hint = false;

    bool prev_64 = rate_ctrl_rung_is_64qam(prev_rung);
    bool new_64  = rate_ctrl_rung_is_64qam(new_rung);
    st->is_64qam = new_64;
    st->cur_rung = (int8_t)new_rung;

    if (!st->enabled) {
        return recompute_follower_pwr(st, changed);
    }

    int prev_min_snr = (prev_rung >= 0 && prev_rung < RATE_CTRL_LADDER_LEN)
                           ? g_rate_ladder_meta[prev_rung].min_snr_db : 0;
    int new_min_snr  = (new_rung >= 0 && new_rung < RATE_CTRL_LADDER_LEN)
                           ? g_rate_ladder_meta[new_rung].min_snr_db : 0;

    if ((st->qam64_state == TX_TPC_64QAM_IDLE || st->qam64_state == TX_TPC_64QAM_LOCKED) &&
        st->qam64_cooldown > 0U) {
        st->qam64_cooldown--;
    }

    bool stepped_down = (new_rung < prev_rung);
    int8_t lvl1_pwr = qam64_backoff_target_for_level(st, 1U);
    int8_t lvl2_pwr = qam64_backoff_target_for_level(st, 2U);

    if (st->qam64_state == TX_TPC_64QAM_PROBING) {
        int8_t target_rung = (st->qam64_level >= 2U) ? st->qam64_stage2_rung : st->qam64_stage1_rung;
        if (prev_64 && stepped_down) {
            /* Coupled backoff probe still regressed -> restore previous confirmed level/scope + backoff */
            if (st->qam64_level == 1U) {
                st->qam64_stage1_rung = st->qam64_prev_stage1_rung;
            } else {
                st->qam64_stage2_rung = 0;
            }
            st->qam64_level = st->qam64_prev_level;
            st->qam64_state = (st->qam64_level > 0U) ? TX_TPC_64QAM_LOCKED : TX_TPC_64QAM_IDLE;
            st->qam64_cooldown = (uint16_t)(TX_TPC_64QAM_BASE_COOLDOWN << st->qam64_stage);
            if (st->qam64_stage < TX_TPC_64QAM_MAX_STAGE) {
                st->qam64_stage++;
            }
        } else if (new_64 && new_rung >= target_rung) {
            /* Target 64-QAM rung held cleanly at backed-off power -> lock backoff level & scope */
            st->qam64_state = TX_TPC_64QAM_LOCKED;
            if (st->qam64_level < 2U) {
                st->qam64_prev_level = st->qam64_level;
                st->qam64_prev_stage1_rung = st->qam64_stage1_rung;
            }
            st->qam64_stage = 0U;
            st->qam64_cooldown = 0U;
            st->qam64_low_snr_cnt = 0U;
        } else {
            st->qam64_state = TX_TPC_64QAM_ARMED;
        }
    } else if (st->qam64_state == TX_TPC_64QAM_IDLE) {
        if (prev_64 && stepped_down && !cca_hint &&
            st->qam64_cooldown == 0U &&
            st->cur_pwr_qdbm > lvl1_pwr &&
            per_pct < TX_TPC_64QAM_MAX_PER_PCT &&
            eff_snr_db >= (prev_min_snr + TX_TPC_64QAM_TRIGGER_MARGIN_DB)) {
            /*
             * Rung-scoped Stage 1 (-4.0 dB): always ARM for `prev_rung` (do NOT cut power
             * on healthy lower 64-QAM rungs like MCS5L when a higher rung like MCS7L fails);
             * probe Stage 1 only when rate_ctrl re-attempts >= prev_rung.
             */
            st->qam64_prev_level = 0U;
            st->qam64_prev_stage1_rung = 0;
            st->qam64_level = 1U;
            st->qam64_stage1_rung = (int8_t)prev_rung;
            st->qam64_stage2_rung = 0;
            st->qam64_state = TX_TPC_64QAM_ARMED;
        }
    } else if (st->qam64_state == TX_TPC_64QAM_ARMED) {
        int8_t target_rung = (st->qam64_level >= 2U) ? st->qam64_stage2_rung : st->qam64_stage1_rung;
        bool ready_to_probe = new_64 && (new_rung >= target_rung);
        if (ready_to_probe) {
            if (eff_snr_db >= (new_min_snr + TX_TPC_64QAM_ARM_MARGIN_DB)) {
                st->qam64_state = TX_TPC_64QAM_PROBING;
            } else {
                if (st->qam64_level == 1U) {
                    st->qam64_stage1_rung = st->qam64_prev_stage1_rung;
                } else {
                    st->qam64_stage2_rung = 0;
                }
                st->qam64_level = st->qam64_prev_level;
                st->qam64_state = (st->qam64_level > 0U) ? TX_TPC_64QAM_LOCKED : TX_TPC_64QAM_IDLE;
            }
        } else if (st->qam64_level == 1U &&
                   prev_64 && stepped_down && !cca_hint &&
                   prev_rung < st->qam64_stage1_rung &&
                   st->cur_pwr_qdbm > lvl1_pwr &&
                   per_pct < TX_TPC_64QAM_MAX_PER_PCT &&
                   eff_snr_db >= (prev_min_snr + TX_TPC_64QAM_TRIGGER_MARGIN_DB)) {
            /* Lower 64-QAM rung also failed at full power while armed for a higher rung -> widen scope */
            st->qam64_stage1_rung = (int8_t)prev_rung;
        }
    } else { /* TX_TPC_64QAM_LOCKED */
        bool thermal_down = prev_64 && stepped_down &&
                            (eff_snr_db < (prev_min_snr + TX_TPC_64QAM_RELEASE_MARGIN_DB));
        bool thermal_hold = new_64 &&
                            (eff_snr_db < (new_min_snr + TX_TPC_64QAM_RELEASE_MARGIN_DB));
        if (thermal_down || thermal_hold) {
            if (st->qam64_low_snr_cnt < 255U) {
                st->qam64_low_snr_cnt++;
            }
            if (thermal_down || st->qam64_low_snr_cnt >= TX_TPC_64QAM_RELEASE_EPOCHS) {
                if (st->qam64_level > 1U) {
                    st->qam64_level = 1U;
                    st->qam64_prev_level = 1U;
                    st->qam64_stage2_rung = 0;
                } else {
                    st->qam64_level = 0U;
                    st->qam64_prev_level = 0U;
                    st->qam64_stage1_rung = 0;
                    st->qam64_prev_stage1_rung = 0;
                    st->qam64_state = TX_TPC_64QAM_IDLE;
                }
                st->qam64_low_snr_cnt = 0U;
            }
        } else {
            st->qam64_low_snr_cnt = 0U;
            if (st->qam64_level == 1U &&
                prev_64 && stepped_down && !cca_hint &&
                st->qam64_cooldown == 0U &&
                per_pct < TX_TPC_64QAM_MAX_PER_PCT) {
                if (prev_rung < st->qam64_stage1_rung &&
                    st->cur_pwr_qdbm > lvl1_pwr &&
                    eff_snr_db >= (prev_min_snr + TX_TPC_64QAM_TRIGGER_MARGIN_DB)) {
                    /* Lower unreduced 64-QAM rung failed EVM-limited -> arm wider Stage 1 scope */
                    st->qam64_prev_level = 1U;
                    st->qam64_prev_stage1_rung = st->qam64_stage1_rung;
                    st->qam64_stage1_rung = (int8_t)prev_rung;
                    st->qam64_state = TX_TPC_64QAM_ARMED;
                } else if (prev_rung >= st->qam64_stage1_rung &&
                           st->cur_pwr_qdbm > lvl2_pwr &&
                           eff_snr_db >= (prev_min_snr + TX_TPC_64QAM_TRIGGER2_MARGIN_DB)) {
                    /*
                     * Stage 2 near-range escalation (-4.0 dB -> -6.5 dB):
                     * Only when a rung already at Stage 1 still regresses despite >= +12 dB
                     * thermal SNR headroom above its min_snr_db.
                     */
                    st->qam64_prev_level = 1U;
                    st->qam64_level = 2U;
                    st->qam64_stage2_rung = (int8_t)prev_rung;
                    st->qam64_state = TX_TPC_64QAM_ARMED;
                }
            }
        }
    }

    return recompute_follower_pwr(st, changed);
}

int8_t tx_tpc_reset(tx_tpc_state_t *st, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;

    int8_t prev_pwr = st->cur_pwr_qdbm;
    enter_max_mode(st);
    st->peer_pwr_qdbm = st->max_pwr_qdbm;
    st->is_64qam = false;
    st->qam64_state = TX_TPC_64QAM_IDLE;
    st->qam64_cooldown = 0U;
    st->qam64_stage = 0U;
    st->qam64_low_snr_cnt = 0U;
    st->qam64_level = 0U;
    st->qam64_prev_level = 0U;
    st->qam64_stage1_rung = 0;
    st->qam64_prev_stage1_rung = 0;
    st->qam64_stage2_rung = 0;
    st->cur_rung = 0;
    st->probe_cooldown = 0U;
    st->probe_stage = 0U;
    st->fail_rssi_dbm = -127;
    st->base_mbps = 0.0f;
    st->rssi_valid = false;
    st->cca_regime_hint = false;
    if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
    return st->cur_pwr_qdbm;
}

int8_t tx_tpc_current(const tx_tpc_state_t *st) {
    return st ? st->cur_pwr_qdbm : TX_TPC_DEFAULT_MAX_QDBM;
}

int8_t tx_tpc_smoothed_rssi(const tx_tpc_state_t *st) {
    if (!st || !st->rssi_valid) return -127;
    int32_t v = (int32_t)st->rssi_ewma_q4;
    return (int8_t)((v >= 0) ? ((v + 8) / 16) : ((v - 8) / 16));
}

bool tx_tpc_is_reduced(const tx_tpc_state_t *st) {
    return st ? st->reduced : false;
}

bool tx_tpc_is_probing(const tx_tpc_state_t *st) {
    return st ? (st->mode == TX_TPC_MODE_PROBING) : false;
}

#ifdef ESP_PLATFORM
static const char *mode_name(const tx_tpc_state_t *st) {
    if (!st) return "MAX";
    switch (st->mode) {
        case TX_TPC_MODE_PROBING: return "PROBE_REDUCED";
        case TX_TPC_MODE_REDUCED: return "NEAR_REDUCED";
        case TX_TPC_MODE_MAX:
        default:                  return "MAX";
    }
}

static bool apply_hw_and_log(tx_tpc_state_t *st, int8_t prev_pwr, bool changed,
                             int8_t peer_rssi_dbm, float goodput_mbps,
                             const char *log_tag, const char *role) {
    const char *tag = log_tag ? log_tag : "tx_tpc";
    const char *who = role ? role : "NODE";
    int8_t new_pwr = st->cur_pwr_qdbm;

    if (!st->hw_applied || changed) {
        esp_err_t err = esp_wifi_set_max_tx_power(new_pwr);
        st->hw_applied = (err == ESP_OK);
        if (err != ESP_OK) {
            ESP_LOGW(tag, "TPC [%s]: esp_wifi_set_max_tx_power(%d) failed: %s",
                     who, (int)new_pwr, esp_err_to_name(err));
        } else if (!st->enabled) {
            ESP_LOGI(tag, "TPC [%s]: disabled (Kconfig), tx_pwr=%.2f dBm (raw=%d)",
                     who, new_pwr / 4.0f, (int)new_pwr);
        } else if (changed) {
            ESP_LOGI(tag, "TPC [%s]: rssi=%d dBm (ewma=%d) gp=%.2fM -> tx_pwr %.2f -> %.2f dBm (raw=%d, %s)",
                     who, (int)peer_rssi_dbm, (int)tx_tpc_smoothed_rssi(st), goodput_mbps,
                     prev_pwr / 4.0f, new_pwr / 4.0f, (int)new_pwr, mode_name(st));
        } else {
            ESP_LOGI(tag, "TPC [%s]: init rssi=%d dBm (ewma=%d) -> tx_pwr=%.2f dBm (raw=%d, %s)",
                     who, (int)peer_rssi_dbm, (int)tx_tpc_smoothed_rssi(st),
                     new_pwr / 4.0f, (int)new_pwr, mode_name(st));
        }
        return true;
    }
    return false;
}

bool tx_tpc_apply_ex(tx_tpc_state_t *st, int8_t peer_rssi_dbm, float goodput_mbps,
                     const char *log_tag, const char *role) {
    if (!st) return false;
    int8_t prev_pwr = st->cur_pwr_qdbm;
    bool changed = false;
    tx_tpc_update_ex(st, peer_rssi_dbm, goodput_mbps, &changed);
    return apply_hw_and_log(st, prev_pwr, changed, peer_rssi_dbm, goodput_mbps, log_tag, role);
}

bool tx_tpc_apply(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                  const char *log_tag, const char *role) {
    return tx_tpc_apply_ex(st, peer_rssi_dbm, 0.0f, log_tag, role);
}

bool tx_tpc_apply_handshake(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                            bool same_channel, const char *log_tag, const char *role) {
    if (!st) return false;
    int8_t prev_pwr = st->cur_pwr_qdbm;
    bool changed = false;
    tx_tpc_seed_from_handshake(st, peer_rssi_dbm, same_channel, &changed);
    return apply_hw_and_log(st, prev_pwr, changed, peer_rssi_dbm, 0.0f, log_tag, role);
}

bool tx_tpc_apply_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                         int8_t peer_rssi_dbm, const char *log_tag, const char *role) {
    if (!st) return false;
    int8_t prev_pwr = st->cur_pwr_qdbm;
    bool changed = false;
    tx_tpc_sync_target(st, target_pwr_qdbm, peer_rssi_dbm, &changed);
    return apply_hw_and_log(st, prev_pwr, changed, peer_rssi_dbm, 0.0f, log_tag, role);
}

bool tx_tpc_apply_rate_step(tx_tpc_state_t *st, int prev_rung, int new_rung,
                            int eff_snr_db, float per_pct,
                            const char *log_tag, const char *role) {
    if (!st) return false;
    int8_t prev_pwr = st->cur_pwr_qdbm;
    bool changed = false;
    tx_tpc_on_rate_step(st, prev_rung, new_rung, eff_snr_db, per_pct, &changed);
    return apply_hw_and_log(st, prev_pwr, changed, st->last_rssi_dbm, 0.0f, log_tag, role);
}

bool tx_tpc_apply_reset(tx_tpc_state_t *st, const char *log_tag, const char *role) {
    if (!st) return false;
    const char *tag = log_tag ? log_tag : "tx_tpc";
    const char *who = role ? role : "NODE";
    int8_t prev_pwr = st->cur_pwr_qdbm;
    bool changed = false;
    int8_t new_pwr = tx_tpc_reset(st, &changed);

    if (!st->hw_applied || changed) {
        esp_err_t err = esp_wifi_set_max_tx_power(new_pwr);
        st->hw_applied = (err == ESP_OK);
        if (err == ESP_OK && changed) {
            ESP_LOGI(tag, "TPC [%s]: reset tx_pwr %.2f -> %.2f dBm (raw=%d, MAX)",
                     who, prev_pwr / 4.0f, new_pwr / 4.0f, (int)new_pwr);
        }
        return true;
    }
    return false;
}
#endif
