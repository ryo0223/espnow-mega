// SPDX-License-Identifier: Apache-2.0
#include "tx_tpc.h"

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

void tx_tpc_init(tx_tpc_state_t *st, int8_t max_pwr_qdbm, bool enabled) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->max_pwr_qdbm  = clamp_qdbm(max_pwr_qdbm, TX_TPC_ABS_MIN_QDBM, TX_TPC_DEFAULT_MAX_QDBM);
    st->cur_pwr_qdbm  = st->max_pwr_qdbm;
    st->last_rssi_dbm = -127;
    st->rssi_ewma_q4  = (int16_t)(-127 * 16);
    st->weak_count    = 0U;
    st->rssi_valid    = false;
    st->enabled       = enabled;
    st->reduced       = false;
    st->hw_applied    = false;
}

int8_t tx_tpc_update(tx_tpc_state_t *st, int8_t peer_rssi_dbm, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;

    update_rssi_ewma(st, peer_rssi_dbm);
    int8_t prev_pwr = st->cur_pwr_qdbm;

    if (!st->enabled) {
        st->reduced = false;
        st->weak_count = 0U;
        st->cur_pwr_qdbm = st->max_pwr_qdbm;
        if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
        return st->cur_pwr_qdbm;
    }

    if (st->rssi_ewma_q4 > (TX_TPC_REDUCE_RSSI_DBM * 16)) {
        int8_t target = near_range_target_qdbm(st->rssi_ewma_q4, st->max_pwr_qdbm);
        st->weak_count = 0U;
        if (!st->reduced) {
            st->reduced = true;
            st->cur_pwr_qdbm = target;
        } else if (target < st->cur_pwr_qdbm) {
            /* Step further down within 13-15 dBm if peer moved even closer */
            st->cur_pwr_qdbm = target;
        }
    } else if (st->reduced && st->rssi_ewma_q4 <= (TX_TPC_RESTORE_RSSI_DBM * 16)) {
        if (st->weak_count < 255U) {
            st->weak_count++;
        }
        bool fast_restore = (st->rssi_ewma_q4 <= (TX_TPC_FAST_RESTORE_RSSI_DBM * 16));
        if (fast_restore || st->weak_count >= TX_TPC_RESTORE_HOLD_COUNT) {
            st->reduced = false;
            st->weak_count = 0U;
            st->cur_pwr_qdbm = st->max_pwr_qdbm;
        }
    } else {
        /* Inside hysteresis deadband (-64..-52 dBm) or already at max power */
        st->weak_count = 0U;
    }

    if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
    return st->cur_pwr_qdbm;
}

int8_t tx_tpc_sync_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                          int8_t peer_rssi_dbm, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;

    if (!st->enabled) {
        update_rssi_ewma(st, peer_rssi_dbm);
        int8_t prev_pwr = st->cur_pwr_qdbm;
        st->reduced = false;
        st->weak_count = 0U;
        st->cur_pwr_qdbm = st->max_pwr_qdbm;
        if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
        return st->cur_pwr_qdbm;
    }

    if (target_pwr_qdbm < TX_TPC_ABS_MIN_QDBM || target_pwr_qdbm > TX_TPC_DEFAULT_MAX_QDBM) {
        /* Legacy or uninitialized peer target: fall back to local RSSI-based TPC */
        return tx_tpc_update(st, peer_rssi_dbm, changed);
    }

    update_rssi_ewma(st, peer_rssi_dbm);
    int8_t prev_pwr = st->cur_pwr_qdbm;
    int8_t clamped = clamp_qdbm(target_pwr_qdbm, TX_TPC_ABS_MIN_QDBM, st->max_pwr_qdbm);
    st->cur_pwr_qdbm = clamped;
    st->reduced = (clamped < st->max_pwr_qdbm);
    st->weak_count = 0U;
    if (changed) *changed = (st->cur_pwr_qdbm != prev_pwr);
    return st->cur_pwr_qdbm;
}

int8_t tx_tpc_reset(tx_tpc_state_t *st, bool *changed) {
    if (changed) *changed = false;
    if (!st) return TX_TPC_DEFAULT_MAX_QDBM;

    int8_t prev_pwr = st->cur_pwr_qdbm;
    st->reduced = false;
    st->weak_count = 0U;
    st->rssi_valid = false;
    st->cur_pwr_qdbm = st->max_pwr_qdbm;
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

#ifdef ESP_PLATFORM
static bool apply_hw_and_log(tx_tpc_state_t *st, int8_t prev_pwr, bool changed,
                             int8_t peer_rssi_dbm, const char *log_tag, const char *role) {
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
            ESP_LOGI(tag, "TPC [%s]: rssi=%d dBm (ewma=%d) -> tx_pwr %.2f -> %.2f dBm (raw=%d, %s)",
                     who, (int)peer_rssi_dbm, (int)tx_tpc_smoothed_rssi(st),
                     prev_pwr / 4.0f, new_pwr / 4.0f,
                     (int)new_pwr, st->reduced ? "NEAR_REDUCED" : "MAX_RESTORED");
        } else {
            ESP_LOGI(tag, "TPC [%s]: init rssi=%d dBm (ewma=%d) -> tx_pwr=%.2f dBm (raw=%d, %s)",
                     who, (int)peer_rssi_dbm, (int)tx_tpc_smoothed_rssi(st),
                     new_pwr / 4.0f, (int)new_pwr, st->reduced ? "NEAR_REDUCED" : "MAX");
        }
        return true;
    }
    return false;
}

bool tx_tpc_apply(tx_tpc_state_t *st, int8_t peer_rssi_dbm,
                  const char *log_tag, const char *role) {
    if (!st) return false;
    int8_t prev_pwr = st->cur_pwr_qdbm;
    bool changed = false;
    tx_tpc_update(st, peer_rssi_dbm, &changed);
    return apply_hw_and_log(st, prev_pwr, changed, peer_rssi_dbm, log_tag, role);
}

bool tx_tpc_apply_target(tx_tpc_state_t *st, int8_t target_pwr_qdbm,
                         int8_t peer_rssi_dbm, const char *log_tag, const char *role) {
    if (!st) return false;
    int8_t prev_pwr = st->cur_pwr_qdbm;
    bool changed = false;
    tx_tpc_sync_target(st, target_pwr_qdbm, peer_rssi_dbm, &changed);
    return apply_hw_and_log(st, prev_pwr, changed, peer_rssi_dbm, log_tag, role);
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
