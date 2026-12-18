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

/*
 * Systematic GF(2^8) Reed-Solomon (K, 2) block FEC.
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

#ifdef __cplusplus
}
#endif
