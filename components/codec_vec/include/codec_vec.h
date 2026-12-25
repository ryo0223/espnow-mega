#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Codec-oriented fixed-point vector kernels for ESP32 targets.
 *
 * C reference implementations exist on every target; ESP32-S3 adds Xtensa PIE
 * (128-bit, 8 x int16 lanes) kernels for the operations below. All APIs use
 * signed 16-bit fixed-point arithmetic with a 64-bit C reference intermediate
 * and saturating 16-bit output.
 *
 * Contracts:
 *   - `dst` must not overlap `src` (and `mat` in matmul8).
 *   - Arbitrary pointer alignment and arbitrary element counts are accepted;
 *     backends fall back to scalar C for unaligned buffers or tails.
 *   - `shift` must be in [0, 31].
 *   - `clamp_min <= clamp_max`.
 *   - Call from task context only (not ISR); PIE uses lazy CP save on S3.
 */

/*
 * Uniform signed 16-bit scale/shift (quantization and dequantization):
 *
 *   dst[i] = clamp((int64_t)src[i] * mul + bias >> shift,
 *                  clamp_min, clamp_max)
 *
 * `>>` is an arithmetic right shift on the signed intermediate. `bias` is
 * typically the rounding term (e.g. 1 << (shift - 1)), and `mul` is the
 * quantizer or dequantizer scale. `src` and `dst` are arrays of `count`
 * int16 elements.
 */
void codec_vec_scale_shift_s16(int16_t *dst, const int16_t *src, size_t count,
                               int16_t mul, int16_t bias, int shift,
                               int16_t clamp_min, int16_t clamp_max);

/*
 * 8x8 signed 16-bit matrix multiply over a batch of row-major 8x8 blocks:
 *
 *   dst[b][r][c] = clamp((int64_t)bias +
 *                        sum_{k=0..7} mat[r][k] * src[b][k][c] >> shift,
 *                        clamp_min, clamp_max)
 *
 * `src` and `dst` each contain `nblocks` contiguous 8x8 int16 blocks (64
 * elements / 128 bytes per block, rows of 8 int16 / 16 bytes). `mat` is a
 * single 8x8 row-major int16 matrix applied to every block. This is the
 * vectorizable 1-D transform pass (e.g. DCT/IDCT matrix multiply across 8
 * columns in parallel); callers can transpose/blocks between passes.
 */
void codec_vec_matmul8_s16(int16_t *dst, const int16_t *src, const int16_t *mat,
                           size_t nblocks, int shift, int16_t bias,
                           int16_t clamp_min, int16_t clamp_max);

#ifdef __cplusplus
}
#endif
