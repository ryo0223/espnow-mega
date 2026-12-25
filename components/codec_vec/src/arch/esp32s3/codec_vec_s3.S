// SPDX-License-Identifier: Apache-2.0
// ESP32-S3 Xtensa PIE kernels for codec_vec.
//
// PIE vector registers are 128-bit: 8 x int16 lanes. The s16 QACC path
// accumulates 8 lanes of (vector * scalar) into 40-bit signed accumulators.
//
// Contract: pointers are 16-byte aligned where vector accesses occur, and
// counts are in complete 8-lane vectors / blocks (the C wrapper handles tails,
// unaligned buffers, and non-PIE targets).

.text

// void codec_vec_s3_scale_shift_s16(int16_t *dst, const int16_t *src,
//                                   size_t n8, const void *params, int shift)
//
// params layout (16-byte aligned):
//   +0  int16_t mul[8]   (lane 0 used as scalar factor)
//   +16 int16_t bias[8]
//   +32 int16_t max[8]
//   +48 int16_t min[8]
//
// For each 8 x int16 vector:
//   acc = bias + src * mul; out = sat16(acc >> shift);
//   out = min(out, max); out = max(out, min);
.align 4
.global codec_vec_s3_scale_shift_s16
.type codec_vec_s3_scale_shift_s16, @function
codec_vec_s3_scale_shift_s16:
    entry   a1, 32
    ee.vld.128.ip   q0, a5, 16          // mul
    ee.vld.128.ip   q1, a5, 16          // bias
    ee.vld.128.ip   q2, a5, 16          // max
    ee.vld.128.ip   q3, a5, 0           // min
    loopgtz a4, 1f
    ee.vld.128.ip   q4, a3, 16
    ee.mov.s16.qacc q1
    ee.vsmulas.s16.qacc q4, q0, 0
    ee.srcmb.s16.qacc q4, a6, 0
    ee.vmin.s16     q4, q4, q2
    ee.vmax.s16     q4, q4, q3
    ee.vst.128.ip   q4, a2, 16
1:
    retw.n
.size codec_vec_s3_scale_shift_s16, .-codec_vec_s3_scale_shift_s16

// void codec_vec_s3_matmul8_s16(int16_t *dst, const int16_t *src,
//                               const int16_t *mat, const void *consts, int shift)
//
// One row-major 8x8 int16 block at dst (128 B) and src (128 B); mat is 8x8
// row-major int16 (128 B). consts layout (16-byte aligned):
//   +0  int16_t bias[8]
//   +16 int16_t min[8]
//   +32 int16_t max[8]
//
//   dst[r][c] = clamp((bias + sum_k mat[r][k] * src[k][c]) >> shift)
//
// The 8 columns are the 8 PIE int16 lanes; each output row r uses one loop
// iteration (mat row r in q2) and 8 scalar-from-lane multiply-accumulates.
.align 4
.global codec_vec_s3_matmul8_s16
.type codec_vec_s3_matmul8_s16, @function
codec_vec_s3_matmul8_s16:
    entry   a1, 32
    ee.vld.128.ip   q5, a5, 16          // bias
    ee.vld.128.ip   q6, a5, 16          // min
    ee.vld.128.ip   q7, a5, 0           // max
    mov.n           a9, a4
    movi.n          a11, 8
    loopgtz a11, 1f
    ee.vld.128.ip   q2, a9, 16          // mat row r
    ee.mov.s16.qacc q5                  // acc = bias
    mov.n           a10, a3             // src block row 0
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 0
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 1
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 2
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 3
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 4
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 5
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 6
    ee.vld.128.ip   q0, a10, 16
    ee.vsmulas.s16.qacc q0, q2, 7
    ee.srcmb.s16.qacc q0, a6, 0
    ee.vmin.s16     q0, q0, q7
    ee.vmax.s16     q0, q0, q6
    ee.vst.128.ip   q0, a2, 16
1:
    retw.n
.size codec_vec_s3_matmul8_s16, .-codec_vec_s3_matmul8_s16
