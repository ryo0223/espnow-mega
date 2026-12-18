// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Japan (TELEC) 2.4 GHz channel range */
#define CHAN_SELECT_MIN_CH     1U
#define CHAN_SELECT_MAX_CH     13U

/* Promiscuous airtime sensing budget: 4 candidates * 150 ms = 600 ms per node */
#define CHAN_AIRTIME_DWELL_MS  150U
#define CHAN_AIRTIME_MAX_NAV_US 6000U
#define CHAN_AIRTIME_TIEBREAK_CAP 200U

/* Values match ESP-IDF wifi_second_chan_t (0=NONE, 1=ABOVE, 2=BELOW) */
typedef enum {
    CHAN_SEC_NONE  = 0,
    CHAN_SEC_ABOVE = 1,
    CHAN_SEC_BELOW = 2,
} chan_sec_t;

typedef enum {
    CHAN_SRC_AUTO_SCAN = 0, /* Joint TX+RX airtime/channel-load scores */
    CHAN_SRC_RX_FIXED  = 1, /* Enforced by RX CONFIG_FIXED_CHANNEL */
    CHAN_SRC_TX_FIXED  = 2, /* Requested by TX CONFIG_FIXED_CHANNEL (RX auto) */
} chan_select_src_t;

typedef struct {
    uint8_t           primary_ch;
    chan_sec_t        second_ch;
    chan_select_src_t source;
    bool              fixed_mismatch; /* true if both sides fixed to different valid channels */
} chan_select_result_t;

/* Per-candidate promiscuous airtime + 802.11e/k BSS Load accumulator */
typedef struct {
    int64_t  window_start_us;
    int64_t  busy_until_us;    /* Interval-union watermark (prevents NAV double-counting) */
    uint64_t busy_us;          /* Accumulated busy air time in window (us) */
    uint32_t frame_count;      /* Valid frames observed */
    uint32_t beacon_count;     /* Beacons / Probe Responses observed */
    uint16_t max_bss_load_pm;  /* Max RSSI-weighted BSS Load utilization (0..1000 permille) */
    bool     has_bss_load;     /* True if >= 1 valid BSS Load IE was parsed */
    uint32_t rssi_tiebreak_sum;/* Bounded RSSI tie-breaker (capped at CHAN_AIRTIME_TIEBREAK_CAP) */
} chan_airtime_acc_t;

typedef struct {
    uint16_t score;            /* Compatible with HELLO.ch_scores[4] (0..10200, lower=cleaner) */
    uint16_t promisc_busy_pm;  /* Promiscuous busy ratio in permille (0..1000 = 0.0..100.0%) */
    uint16_t bss_load_pm;      /* Max RSSI-weighted BSS Load in permille (0..1000) */
    uint16_t combined_load_pm; /* max(promisc_busy_pm, bss_load_pm) */
    uint32_t frame_count;
    uint32_t beacon_count;
} chan_airtime_summary_t;

/* Returns true iff ch is within Japan 2.4 GHz regulatory range (1..13). */
bool chan_select_is_valid_jp(uint8_t ch);

/*
 * Deterministic HT40 secondary channel for Japan 2.4 GHz (Ch 1..13):
 * - use_ht40 == false or invalid ch -> CHAN_SEC_NONE
 * - ch in 1..7                      -> CHAN_SEC_ABOVE (+4 -> secondary 5..11)
 * - ch in 8..13                     -> CHAN_SEC_BELOW (-4 -> secondary 4..9)
 */
chan_sec_t chan_select_ht40_secondary(uint8_t primary_ch, bool use_ht40);

/*
 * Resolve agreed operating channel on the RX negotiator.
 * Precedence:
 *   1. rx_fixed_ch (if 1..13): RX is negotiation authority; sets fixed_mismatch
 *      when tx_fixed_ch is also 1..13 and differs.
 *   2. tx_fixed_ch (if 1..13 and rx_fixed_ch == 0/invalid): honors TX fixed request.
 *   3. Joint scores tx_scores[4] + rx_scores[4] across [Ch1+, Ch6+, Ch6-, Ch11-].
 */
chan_select_result_t chan_select_resolve(uint8_t rx_fixed_ch,
                                         uint8_t tx_fixed_ch,
                                         const uint16_t tx_scores[4],
                                         const uint16_t rx_scores[4],
                                         bool use_ht40);

const char *chan_select_src_name(chan_select_src_t src);

/* --- Promiscuous Airtime & 802.11e/k BSS Load helpers (S3 + C6 portable) --- */

void     chan_airtime_init(chan_airtime_acc_t *acc, int64_t window_start_us);

/* Estimate PPDU air time (us) from MPDU length (bytes), PHY rate (kbps), and 11b flag. */
uint32_t chan_airtime_frame_us(uint16_t sig_len, uint32_t rate_kbps, bool is_11b);

/* Map ESP-IDF rx_ctrl rate/HT fields to nominal PHY rate (kbps) and is_11b flag. */
uint32_t chan_airtime_rate_kbps(uint8_t legacy_rate, bool is_ht, uint8_t mcs, bool is_40mhz, bool *out_is_11b);

/* Extract bounded NAV duration (us) from 802.11 MAC header bytes [2..3] (0 if bit15 set). */
uint32_t chan_airtime_parse_nav_us(const uint8_t *payload, size_t payload_len);

/* Parse 802.11e/k BSS Load IE (Element ID 11, len 5) channel_utilization (0..255) from Beacon/ProbeResp. */
bool     chan_airtime_parse_bss_load(const uint8_t *payload, size_t payload_len, uint8_t *out_chan_util);

/* Scale BSS Load channel_utilization (0..255) to permille (0..1000) weighted by AP RSSI. */
uint16_t chan_airtime_weight_bss_load_pm(uint8_t chan_util, int8_t rssi_dbm);

/* Record one observed 802.11 frame using interval-union virtual carrier sense. */
void     chan_airtime_on_frame(chan_airtime_acc_t *acc,
                               int64_t now_us,
                               uint32_t frame_us,
                               uint32_t nav_us,
                               int8_t rssi_dbm,
                               const uint8_t *payload,
                               size_t payload_len);

/* Finalize dwell window into a ch_scores[4]-compatible interference score (0..10200, lower=cleaner). */
chan_airtime_summary_t chan_airtime_finalize(const chan_airtime_acc_t *acc, uint64_t dwell_us);

#ifdef __cplusplus
}
#endif
