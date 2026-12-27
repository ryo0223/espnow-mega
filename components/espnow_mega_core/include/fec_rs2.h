// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FEC_RS2_MAX_K 16
#define FEC_RS2_MAX_M 2

/* General Cauchy RS(K, M) limits (M up to 4 parity packets per block) */
#define FEC_RS_MAX_K  16
#define FEC_RS_MAX_M  4

/*
 * Legacy Systematic GF(2^8) Reed-Solomon (K, 2) block FEC.
 * Primitive polynomial: x^8 + x^4 + x^3 + x^2 + 1 (0x11D), generator alpha = 2.
 *
 * Parity 0 (P0): XOR of all data packets D[0..k-1].
 * Parity 1 (P1): Weighted XOR of alpha^i * D[i] in GF(2^8).
 *
 * Recovers:
 *  - Any 1 missing data packet if either P0 or P1 is present.
 *  - Any 2 missing data packets if both P0 and P1 are present.
 */

/* Generate P0 and P1 parity buffers (each `len` bytes) from `k` data pointers. */
void fec_rs2_encode(const uint8_t *const *data, size_t k, size_t len,
                    uint8_t *p0_out, uint8_t *p1_out);

/*
 * Attempt in-place recovery of missing data packets in a block of `k` packets.
 * - `data[i]` must point to a writable buffer of `len` bytes for all i in [0, k).
 * - `present[i]` indicates whether data[i] was received; recovered slots are set to true.
 * - `p0` / `p1` may be NULL if that parity packet was not received.
 * Returns:
 *  >= 0: number of missing data packets recovered (0 if none were missing).
 *  -1  : unrecoverable (too many missing packets for available parities, or invalid args).
 */
int fec_rs2_decode(uint8_t *const *data, bool *present, size_t k, size_t len,
                   const uint8_t *p0, const uint8_t *p1);

/*
 * General Systematic MDS Cauchy RS(K, M) in GF(2^8) (1 <= K <= 16, 1 <= M <= 4).
 * Uses a column-scaled Cauchy matrix with x_r = 0x80 + r, y_j = j:
 *   C[0][j] = 1                                (pure XOR for fast 1-loss recovery)
 *   C[r][j] = (x_0 ^ y_j) / (x_r ^ y_j)        for r = 1..3
 *
 * Every e x e submatrix (1 <= e <= M) is guaranteed invertible, so ANY e lost
 * data packets can be recovered from ANY e surviving parity packets out of M.
 */

/* Generate M parity buffers `parity_out[0..m-1]` (each `len` bytes; NULL entries skipped). */
void fec_rs_encode(const uint8_t *const *data, size_t k, size_t m, size_t len,
                   uint8_t *const *parity_out);

/*
 * Attempt in-place recovery of up to `m` missing data packets in a block of `k` packets.
 * - `data[i]` must point to a writable buffer of `len` bytes for all i in [0, k).
 * - `present[i]` indicates whether data[i] was received; recovered slots are set to true.
 * - `parity[0..m-1]` holds pointers to received parity buffers (NULL if that parity was lost).
 * Returns:
 *  >= 0: number of missing data packets recovered (0 if none were missing).
 *  -1  : unrecoverable (too many missing packets for available parities, or invalid args).
 */
int fec_rs_decode(uint8_t *const *data, bool *present, size_t k, size_t m, size_t len,
                  const uint8_t *const *parity);

/*
 * Adaptive FEC + inter-block interleaving controller.
 *
 * 4 protection levels (clamped to configured max_m and max_interleave):
 *   Level 0 (Clean)   : RS(12, 1), D=1  (8.3% overhead)
 *   Level 1 (Mild)    : RS(10, 2), D=2  (20.0% overhead, up to 4-pkt burst)
 *   Level 2 (Moderate): RS(8, 3),  D=2  (37.5% overhead, up to 6-pkt burst)
 *   Level 3 (Heavy)   : RS(8, 4),  D=2  (50.0% overhead, up to 8-pkt burst)
 */
typedef struct {
    uint8_t level;           /* Active protection level (0..3) */
    uint8_t max_m;           /* Configured ceiling M (0..FEC_RS_MAX_M) */
    uint8_t max_interleave;  /* Configured max interleave depth (1..2) */
    uint8_t clean_epochs;    /* Consecutive clean epochs for slow step-down */
    uint8_t holdoff_epochs;  /* Holdoff epochs after step-up before stepping down */
    uint8_t fec_k;           /* Active data chunks per FEC block */
    uint8_t fec_m;           /* Active parity chunks per FEC block (0 when bypass active) */
    uint8_t interleave;      /* Active interleave depth (1 or 2) */
    bool    allow_zero_m;    /* Allow M=0 bypass on clean links (unicast streaming; false for video/still/bcast) */
    bool    packet_stream;   /* True for packet-granular streams (unicast or broadcast bench) */
    bool    bypass;          /* True when M=0 bypass is currently active */
    bool    fast_return;     /* One-shot post-FAST_DOWN fast step-down (1 clean ep/level, packet streams) */
    bool    has_pre_probe;   /* Snapshot valid for speculative rate probe revert */
    uint8_t pre_probe_level; /* Base-rung FEC level saved before SLOW_UP/BW_UP */
    bool    pre_probe_bypass;/* Base-rung M=0 bypass state saved before SLOW_UP/BW_UP */
} fec_adapt_state_t;

void fec_adapt_init(fec_adapt_state_t *st, uint8_t init_k, uint8_t max_m,
                    uint8_t max_interleave, bool adaptive);
/* Enable/disable M=0 bypass mode (for unicast streaming; video/still/broadcast keep min_m=1). */
void fec_adapt_set_allow_zero_m(fec_adapt_state_t *st, bool allow_zero_m);
/* Mark stream as packet-granular (e.g. broadcast bench) so 1-2 isolated pkt drops don't trigger RS(10,2)/RS(8,4). */
void fec_adapt_set_packet_stream(fec_adapt_state_t *st, bool packet_stream);
void fec_adapt_set_level(fec_adapt_state_t *st, uint8_t level);

/*
 * Cross-layer rate/FEC coordination (active for packet streams: allow_zero_m || packet_stream;
 * no-op for frame/photo-granular video/still):
 * - fec_adapt_save_pre_probe(): snapshot base-rung FEC state before a speculative SLOW_UP/BW_UP.
 * - fec_adapt_on_rate_down():
 *     * is_probe_revert == true: loss belonged to the failed probe rung -> restore base-rung FEC
 *       immediately without carrying parity tax back onto the known-good rung.
 *     * is_probe_revert == false (FAST_DOWN/BW_DOWN): clear stale holdoff from the failed higher
 *       rung and arm one-shot fast step-down (1 clean epoch per level if the lower rung proves clean;
 *       aborted immediately if the lower rung also sees loss).
 */
void fec_adapt_save_pre_probe(fec_adapt_state_t *st);
bool fec_adapt_on_rate_down(fec_adapt_state_t *st, bool is_probe_revert, bool adaptive);
bool fec_adapt_update_ex(fec_adapt_state_t *st, float per_pct,
                         uint32_t rx_drops, uint32_t fec_recovered,
                         uint32_t ok_pkts, bool adaptive);
bool fec_adapt_update(fec_adapt_state_t *st, float per_pct,
                      uint32_t rx_drops, uint32_t fec_recovered,
                      bool adaptive);

#ifdef __cplusplus
}
#endif
