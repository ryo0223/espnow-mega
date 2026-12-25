// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Portable buffer-oriented vector kernel abstraction for espnow_mega_core.
 *
 * Designed for clean backend dispatch across:
 *   - Portable optimized C (all targets, ESP32-C6, host unit tests, FORCE_C)
 *   - ESP32-S3 Xtensa PIE (ee.* assembly, Phase 2)
 *   - ESP32-P4 RISC-V PIE (esp.* assembly, Phase 4)
 *
 * Contract:
 *   - Arbitrary pointer alignment and arbitrary byte length are always supported.
 *   - Non-aliasing: `dst` and `src` must not overlap; in `*_multi`, each
 *     non-NULL `dsts[r]` must not overlap `src` or any other `dsts[r']`.
 *   - Call from task context only (never from ISR, because PIE uses lazy CP save).
 */

typedef enum {
    MEGA_VEC_BACKEND_C           = 0,
    MEGA_VEC_BACKEND_ESP32S3_PIE = 1,
    MEGA_VEC_BACKEND_ESP32P4_PIE = 2,
} mega_vec_backend_t;

/* Query active kernel backend (for diagnostics, logging, and A/B benchmarks). */
mega_vec_backend_t mega_vec_active_backend(void);
const char *mega_vec_backend_name(void);

/* dst[i] ^= src[i] for i in [0, len). */
void mega_vec_xor_acc(uint8_t *dst, const uint8_t *src, size_t len);

/* dst[i] ^= gf256_mul(coeff, src[i]) in GF(2^8) (poly 0x11D) for i in [0, len). */
void mega_vec_gf256_mul_acc(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len);

/*
 * Multi-parity accumulation:
 *   For r in [0, m): if (dsts[r] && coeffs[r] != 0)
 *       dsts[r][i] ^= gf256_mul(coeffs[r], src[i])  for i in [0, len).
 * Uses fast word-wide XOR for coeff == 1 and register-friendly paired GF passes
 * for coeff > 1 to avoid register spilling on 16-GPR targets (Xtensa).
 */
void mega_vec_gf256_mul_acc_multi(uint8_t *const *dsts, const uint8_t *coeffs,
                                  size_t m, const uint8_t *src, size_t len);

/*
 * Output-stationary GF(2^8) linear combination:
 *   dsts[r][i] = XOR_{j=0..nsrcs-1} gf256_mul(coeffs[j*m + r], srcs[j][i])
 * for r in [0, m), i in [0, len).
 *
 * Unlike calling mega_vec_gf256_mul_acc_multi per source, each non-NULL dst is
 * written once (no dst read-modify-write) and each source is read once, which
 * lets backends keep the m accumulators in SIMD registers across all sources.
 * `coeffs` is row-major source-major: coeffs[j * m + r]. NULL dst entries are
 * skipped; NULL srcs[j] or zero coefficients contribute nothing.
 */
void mega_vec_gf256_lincomb(uint8_t *const *dsts,
                            const uint8_t *const *srcs,
                            const uint8_t *coeffs,
                            size_t nsrcs, size_t m, size_t len);

/*
 * Always-compiled portable C reference implementations for differential
 * self-tests (on-device SIMD vs C bit-exact verification) and host tests.
 */
void mega_vec_xor_acc_ref(uint8_t *dst, const uint8_t *src, size_t len);
void mega_vec_gf256_mul_acc_ref(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len);
void mega_vec_gf256_mul_acc_multi_ref(uint8_t *const *dsts, const uint8_t *coeffs,
                                      size_t m, const uint8_t *src, size_t len);
void mega_vec_gf256_lincomb_ref(uint8_t *const *dsts,
                                const uint8_t *const *srcs,
                                const uint8_t *coeffs,
                                size_t nsrcs, size_t m, size_t len);

#ifdef __cplusplus
}
#endif
