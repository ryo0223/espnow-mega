// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Japan (TELEC) 2.4 GHz channel range */
#define CHAN_SELECT_MIN_CH        1U
#define CHAN_SELECT_MAX_CH        13U

/* 6 JP auto-scan candidates: [Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-] */
#define CHAN_SELECT_NUM_CANDS     6U

/*
 * Promiscuous airtime sensing budget:
 * 2 interleaved passes * 6 candidates * 120 ms = 1440 ms per node (240 ms/ch).
 * Two passes separated by ~720 ms catch bursty CCA congestion and multiple
 * 102.4 ms beacon intervals without breaking rendezvous (TX retries HELLO/READY
 * every 150-200 ms indefinitely until RX replies).
 */
#define CHAN_AIRTIME_DWELL_MS     120U
#define CHAN_AIRTIME_SCAN_PASSES  2U
#define CHAN_AIRTIME_MAX_NAV_US   6000U
#define CHAN_AIRTIME_TIEBREAK_CAP 200U

/* Runtime channel retreat defaults */
#define CHAN_RETREAT_DEFAULT_TRIGGER_EPOCHS  6U  /* 3.0 s sustained interference at 500 ms epoch */
#define CHAN_RETREAT_DEFAULT_COOLDOWN_EPOCHS 20U /* 10.0 s minimum dwell after switching */

/* CCA-starvation retreat thresholds */
#define CHAN_RETREAT_MIN_RTT_SAMPLES    10U
#define CHAN_RETREAT_RTT_P50_MIN_US     35000U /* >= 35 ms median RTT indicates CCA starvation */
#define CHAN_RETREAT_RTT_P50_MULT       3U     /* or >= 3x nominal queue-aware RTT ref */
#define CHAN_RETREAT_RTT_CORROB_US      25000U /* >= 25 ms corroborates absolute low gp/ok */
#define CHAN_RETREAT_GP_BASE_MIN_MBPS   6.0f   /* Baseline needed for relative goodput collapse */
#define CHAN_RETREAT_GP_COLLAPSE_RATIO  0.35f  /* < 35% of healthy baseline goodput */
#define CHAN_RETREAT_GP_ABS_FLOOR_MBPS  3.0f   /* Absolute floor when corroborated */
#define CHAN_RETREAT_OK_BASE_MIN_PKTS   250.0f /* Baseline needed for relative ok-rate collapse */
#define CHAN_RETREAT_OK_COLLAPSE_RATIO  0.35f  /* < 35% of healthy baseline ok-rate */
#define CHAN_RETREAT_OK_ABS_FLOOR_PKTS  150U   /* Low ok-rate floor under goodput collapse */
#define CHAN_RETREAT_OK_STARVE_PKTS     120U   /* Severe low ok-rate with elevated RTT */

/* Values match ESP-IDF wifi_second_chan_t (0=NONE, 1=ABOVE, 2=BELOW) */
typedef enum {
    CHAN_SEC_NONE  = 0,
    CHAN_SEC_ABOVE = 1,
    CHAN_SEC_BELOW = 2,
} chan_sec_t;

typedef struct {
    uint8_t    ch;
    chan_sec_t sec;
    uint8_t    sec_ch_num;
} chan_cand_t;

extern const chan_cand_t g_chan_cands[CHAN_SELECT_NUM_CANDS];

typedef enum {
    CHAN_SRC_AUTO_SCAN = 0, /* Joint TX+RX airtime/channel-load scores */
    CHAN_SRC_RX_FIXED  = 1, /* Enforced by RX fixed channel */
    CHAN_SRC_TX_FIXED  = 2, /* Requested by TX fixed channel (RX auto) */
} chan_select_src_t;

typedef struct {
    uint8_t           primary_ch;
    chan_sec_t        second_ch;
    chan_select_src_t source;
    bool              fixed_mismatch; /* true if both sides fixed to different valid channels */
} chan_select_result_t;

typedef enum {
    CHAN_RETREAT_REASON_NONE    = 0,
    CHAN_RETREAT_REASON_PER     = 1, /* Sustained high PER / unrecovered drops */
    CHAN_RETREAT_REASON_RTT_CCA = 2, /* Sustained Control RTT p50 inflation (CCA starvation) */
    CHAN_RETREAT_REASON_GOODPUT = 3, /* Sustained goodput collapse while saturated */
    CHAN_RETREAT_REASON_LOW_OK  = 4, /* Sustained low TX ok-rate while saturated */
} chan_retreat_reason_t;

typedef struct {
    float    per_pct;           /* Epoch PER (0..100%) */
    uint16_t unrecovered_drops; /* Unrecovered packet/frame drops in epoch */
    float    goodput_mbps;      /* Measured goodput in Mbps (0 if unavailable/idle) */
    uint32_t tx_ok_pkts;        /* TX ACKed data packets in epoch (0 if N/A) */
    uint32_t ctrl_rtt_p50_us;   /* Control RTT p50 in us (0 if unavailable) */
    uint32_t ctrl_rtt_ref_us;   /* Nominal queue-aware RTT ref in us (0 if unavailable) */
    uint32_t ctrl_rtt_samples;  /* Number of RTT samples in window */
    bool     saturated;         /* True when TX had active backlog during the epoch */
} chan_retreat_metrics_t;

/*
 * Runtime channel retreat controller:
 * Tracks ranked backup channels from the dual-end scan and triggers a synchronized
 * TX->RX channel switch when sustained interference OR CCA starvation occurs
 * (high PER, RTT inflation, goodput collapse, or low ok-rate).
 * Disabled automatically when operating on a user-fixed channel.
 */
typedef struct {
    bool                  enabled;
    bool                  use_ht40;
    uint8_t               ranked_idx[CHAN_SELECT_NUM_CANDS]; /* Candidate indices sorted cleanest -> dirtiest */
    uint8_t               cur_rank_pos;
    uint8_t               active_ch;
    chan_sec_t            active_sec;
    uint8_t               bad_epochs;
    uint8_t               trigger_epochs;
    uint8_t               cooldown_epochs;
    uint8_t               cooldown_cfg;
    uint32_t              switch_count;
    float                 gp_baseline_mbps; /* Healthy saturated goodput EWMA on active_ch */
    float                 ok_baseline_pkts; /* Healthy saturated ok-packet EWMA on active_ch */
    chan_retreat_reason_t last_reason;      /* Trigger reason for most recent severe epoch / switch */
} chan_retreat_state_t;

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
    uint16_t score;            /* Compatible with HELLO.ch_scores[6] (0..10200, lower=cleaner) */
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
 * Resolve RX hardware HT40 listening secondary channel so RX can decode both HT20
 * and runtime-upgraded HT40 frames across initial handshake and VID_MSG_CH_SWITCH:
 * - If agreed_ht40 is true and agreed_sec is ABOVE/BELOW, preserve agreed_sec.
 * - Otherwise derive the deterministic JP HT40 secondary for primary_ch.
 */
chan_sec_t chan_select_rx_listen_sec(uint8_t primary_ch, bool agreed_ht40, chan_sec_t agreed_sec);

/*
 * Resolve agreed operating channel on the RX negotiator.
 * Precedence:
 *   1. rx_fixed_ch (if 1..13): RX is negotiation authority; sets fixed_mismatch
 *      when tx_fixed_ch is also 1..13 and differs.
 *   2. tx_fixed_ch (if 1..13 and rx_fixed_ch == 0/invalid): honors TX fixed request.
 *   3. Joint scores tx_scores[6] + rx_scores[6] across [Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-].
 */
chan_select_result_t chan_select_resolve(uint8_t rx_fixed_ch,
                                         uint8_t tx_fixed_ch,
                                         const uint16_t tx_scores[CHAN_SELECT_NUM_CANDS],
                                         const uint16_t rx_scores[CHAN_SELECT_NUM_CANDS],
                                         bool use_ht40);

const char *chan_select_src_name(chan_select_src_t src);
const char *chan_retreat_reason_name(chan_retreat_reason_t reason);

/* Initialize runtime channel retreat state from handshake scan scores. */
void chan_retreat_init(chan_retreat_state_t *st,
                       const uint16_t tx_scores[CHAN_SELECT_NUM_CANDS],
                       const uint16_t rx_scores[CHAN_SELECT_NUM_CANDS],
                       uint8_t active_ch,
                       chan_sec_t active_sec,
                       bool use_ht40,
                       bool enabled,
                       uint8_t trigger_epochs,
                       uint8_t cooldown_epochs);

/*
 * Evaluate one epoch (or photo transfer) with full interference + CCA-starvation metrics.
 * Returns true when a channel switch should be issued, writing the new primary/secondary
 * channel into out_ch / out_sec and recording the trigger in st->last_reason.
 */
bool chan_retreat_update_metrics(chan_retreat_state_t *st,
                                 const chan_retreat_metrics_t *m,
                                 uint8_t *out_ch,
                                 chan_sec_t *out_sec);

/* Backward-compatible PER/drops-only wrapper around chan_retreat_update_metrics(). */
bool chan_retreat_update(chan_retreat_state_t *st,
                         float per_pct,
                         uint16_t unrecovered_drops,
                         uint8_t *out_ch,
                         chan_sec_t *out_sec);

/* --- Promiscuous Airtime & 802.11e/k BSS Load helpers (S3 + C6 portable) --- */

void     chan_airtime_init(chan_airtime_acc_t *acc, int64_t window_start_us);
uint32_t chan_airtime_frame_us(uint16_t sig_len, uint32_t rate_kbps, bool is_11b);
uint32_t chan_airtime_rate_kbps(uint8_t legacy_rate, bool is_ht, uint8_t mcs, bool is_40mhz, bool *out_is_11b);
uint32_t chan_airtime_parse_nav_us(const uint8_t *payload, size_t payload_len);
bool     chan_airtime_parse_bss_load(const uint8_t *payload, size_t payload_len, uint8_t *out_chan_util);
uint16_t chan_airtime_weight_bss_load_pm(uint8_t chan_util, int8_t rssi_dbm);
void     chan_airtime_on_frame(chan_airtime_acc_t *acc,
                               int64_t now_us,
                               uint32_t frame_us,
                               uint32_t nav_us,
                               int8_t rssi_dbm,
                               const uint8_t *payload,
                               size_t payload_len);
chan_airtime_summary_t chan_airtime_finalize(const chan_airtime_acc_t *acc, uint64_t dwell_us);

/*
 * Combine multiple interleaved scan passes for the same channel candidate using a
 * peak-biased airtime blend ((avg + peak) / 2) and max BSS Load across passes so
 * bursty CCA interference in any pass penalizes the channel.
 */
chan_airtime_summary_t chan_airtime_combine_passes(const chan_airtime_summary_t *passes, size_t n_passes);

#ifdef __cplusplus
}
#endif
