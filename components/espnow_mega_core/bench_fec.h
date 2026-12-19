// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "fec_rs2.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BENCH_FEC_MAGIC            0x46464543U /* "FFEC" */
#define BENCH_FEC_MAX_D            2U
#define BENCH_FEC_RX_SLOTS         4U
#define BENCH_FEC_MAX_PAYLOAD      1456U
#define BENCH_FEC_FLAG_INTERLEAVED 0x01U

typedef struct __attribute__((packed)) {
    uint32_t magic;    /* BENCH_FEC_MAGIC ("FFEC") */
    uint32_t seq;      /* Data pkt seq (pkt_idx < k) or block base seq (pkt_idx >= k) */
    uint32_t block_id; /* Monotonic FEC block ID */
    uint8_t  k;        /* Data packets per block (1..FEC_RS_MAX_K) */
    uint8_t  m;        /* Parity packets per block (1..FEC_RS_MAX_M) */
    uint8_t  pkt_idx;  /* 0..k-1: data, k..k+m-1: parity */
    uint8_t  flags;    /* BENCH_FEC_FLAG_* */
} bench_fec_hdr_t;

typedef struct {
    uint32_t next_block_id;
    uint32_t next_seq;
    size_t   payload_len;
    uint8_t  cur_k;
    uint8_t  cur_m;
    uint8_t  cur_d;
    uint16_t emit_idx;
    uint16_t emit_total;
    uint32_t grp_block_id[BENCH_FEC_MAX_D];
    uint32_t grp_base_seq[BENCH_FEC_MAX_D];
    uint8_t  data[BENCH_FEC_MAX_D][FEC_RS_MAX_K][BENCH_FEC_MAX_PAYLOAD];
    uint8_t  parity[BENCH_FEC_MAX_D][FEC_RS_MAX_M][BENCH_FEC_MAX_PAYLOAD];
} bench_fec_tx_t;

typedef struct {
    bool     active;
    bool     completed;
    uint32_t block_id;
    uint8_t  k;
    uint8_t  m;
    uint16_t payload_len;
    uint8_t  rx_data_cnt;
    uint8_t  rx_parity_cnt;
    bool     present[FEC_RS_MAX_K];
    bool     parity_present[FEC_RS_MAX_M];
    uint8_t  data[FEC_RS_MAX_K][BENCH_FEC_MAX_PAYLOAD];
    uint8_t  parity[FEC_RS_MAX_M][BENCH_FEC_MAX_PAYLOAD];
} bench_fec_rx_slot_t;

typedef struct {
    bool                has_started;
    uint32_t            highest_block_id;
    uint8_t             last_k;
    bench_fec_rx_slot_t slots[BENCH_FEC_RX_SLOTS];
} bench_fec_rx_t;

typedef struct {
    uint32_t data_pkts_delivered; /* Direct data pkts + FEC recovered data pkts */
    uint64_t data_bytes_delivered;
    uint32_t fec_recovered;       /* Data pkts recovered via RS decode */
    uint32_t unrecovered_drops;   /* Missing data pkts that could not be recovered */
    uint8_t  max_burst_drop;      /* Max consecutive unrecovered drops in flushed block(s) */
} bench_fec_rx_ev_t;

/* Initialize TX FEC group builder. `payload_len` is clamped to BENCH_FEC_MAX_PAYLOAD. */
void bench_fec_tx_init(bench_fec_tx_t *tx, size_t payload_len);

/*
 * Build a group of `interleave` (1 or 2) interleaved Cauchy RS(k, m) blocks.
 * Returns false on invalid parameters.
 */
bool bench_fec_tx_prepare_group(bench_fec_tx_t *tx, uint8_t k, uint8_t m, uint8_t interleave);

/*
 * Emit next interleaved packet from the prepared group into `out_buf`.
 * Returns false when the group is exhausted (caller should call prepare_group).
 */
bool bench_fec_tx_next_pkt(bench_fec_tx_t *tx,
                           uint8_t *out_buf, size_t out_cap,
                           size_t *out_len, bool *out_is_parity);

/*
 * Rewind the last emitted packet index by one (e.g., when esp_now_send() fails)
 * so the next bench_fec_tx_next_pkt() call re-emits the exact same packet.
 * Returns false if tx is NULL or no packet has been emitted in the current group.
 */
bool bench_fec_tx_rewind_pkt(bench_fec_tx_t *tx);

/* Reset RX FEC reassembly/recovery state. */
void bench_fec_rx_reset(bench_fec_rx_t *rx);

/*
 * Process one received `BENCH_FEC_MAGIC` packet.
 * Populates `ev` with newly delivered data bytes, FEC recoveries, and any unrecovered drops
 * from completed/evicted blocks. Returns false if packet header is malformed.
 */
bool bench_fec_rx_on_pkt(bench_fec_rx_t *rx,
                         const uint8_t *pkt, size_t len,
                         bench_fec_rx_ev_t *ev);

/* Flush all active RX slots (e.g., on watchdog timeout or end-of-test). */
void bench_fec_rx_flush_all(bench_fec_rx_t *rx, bench_fec_rx_ev_t *ev);

#ifdef __cplusplus
}
#endif
