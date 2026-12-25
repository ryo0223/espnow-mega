/* SPDX-License-Identifier: Apache-2.0 */
/*
 * ESP32-S3 (Xtensa LX7 PIE) 128-bit SIMD vector kernels for espnow_mega_core.
 *
 * Phase 2C optimizations:
 *   - 2x loop unrolling (32 B/iter) on xor_acc_{aligned,unaligned} (ping-pong
 *     q0/q1 removes mv.qr and eliminates load-use stalls) and gf256_mul_acc_aligned
 *     (halves scalar bit-loop control overhead).
 *   - 2-way simultaneous scan gf256_mul_acc2_{aligned,unaligned}: computes two
 *     parity/recovery outputs in a single src pass, sharing one Anvin parallel
 *     xtime chain across both outputs (~2x fewer xtime ops, zero Q-reg spills).
 *
 * Preconditions enforced by mega_vec_s3.c wrapper:
 *   - dst / dst0 / dst1 are 16-byte aligned and n16 >= 1.
 *   - For *_aligned: src is 16-byte aligned; reads [src, src + 16*n16).
 *   - For *_unaligned: src has offset s = src[3:0] in 1..15; caller guarantees
 *     (src & ~15) >= orig_src and (src & ~15) + 16*(n16 + 1) <= orig_src_end
 *     so ee.ld.128.usar.ip + n16 * ee.vld.128.ip never under-read or over-read.
 *   - Must be called from task context only (PIE uses lazy coprocessor save).
 */

    .section .text

/* -------------------------------------------------------------------------
 * void mega_vec_s3_xor_acc_aligned(uint8_t *dst, const uint8_t *src, size_t n16)
 *   2x unrolled (32 B/iter) + optional odd 16 B tail.
 *   a2 = dst (16B aligned), a3 = src (16B aligned), a4 = n16 (>= 1)
 * ------------------------------------------------------------------------- */
    .global mega_vec_s3_xor_acc_aligned
    .type   mega_vec_s3_xor_acc_aligned, @function
    .align  4
mega_vec_s3_xor_acc_aligned:
    entry   a1, 32
    mov     a5, a2                      /* store ptr = dst */
    srli    a6, a4, 1                   /* n32 = n16 >> 1 */
    loopgtz a6, .Lxor_al_2x_end
    ee.vld.128.ip   q0, a3, 16
    ee.vld.128.ip   q1, a2, 16
    ee.vld.128.ip   q2, a3, 16
    ee.vld.128.ip   q3, a2, 16
    ee.xorq         q1, q1, q0
    ee.xorq         q3, q3, q2
    ee.vst.128.ip   q1, a5, 16
    ee.vst.128.ip   q3, a5, 16
.Lxor_al_2x_end:
    bbci    a4, 0, .Lxor_al_done
    ee.vld.128.ip   q0, a3, 16
    ee.vld.128.ip   q1, a2, 0
    ee.xorq         q1, q1, q0
    ee.vst.128.ip   q1, a5, 16
.Lxor_al_done:
    retw.n
    .size   mega_vec_s3_xor_acc_aligned, . - mega_vec_s3_xor_acc_aligned

/* -------------------------------------------------------------------------
 * void mega_vec_s3_xor_acc_unaligned(uint8_t *dst, const uint8_t *src, size_t n16)
 *   2x unrolled (32 B/iter) with q0/q1 ping-pong (zero mv.qr) + odd 16 B tail.
 *   a2 = dst (16B aligned), a3 = src (unaligned, bounds-checked), a4 = n16 (>= 1)
 * ------------------------------------------------------------------------- */
    .global mega_vec_s3_xor_acc_unaligned
    .type   mega_vec_s3_xor_acc_unaligned, @function
    .align  4
mega_vec_s3_xor_acc_unaligned:
    entry   a1, 32
    ee.ld.128.usar.ip q0, a3, 16        /* SAR_BYTE = a3[3:0]; q0 = low aligned 16B */
    mov     a5, a2                      /* store ptr = dst */
    srli    a6, a4, 1                   /* n32 = n16 >> 1 */
    loopgtz a6, .Lxor_un_2x_end
    ee.vld.128.ip   q1, a3, 16
    ee.vld.128.ip   q3, a2, 16
    ee.src.q        q2, q0, q1
    ee.vld.128.ip   q0, a3, 16          /* ping-pong into q0 (no mv.qr) */
    ee.vld.128.ip   q5, a2, 16
    ee.src.q        q4, q1, q0
    ee.xorq         q3, q3, q2
    ee.xorq         q5, q5, q4
    ee.vst.128.ip   q3, a5, 16
    ee.vst.128.ip   q5, a5, 16
.Lxor_un_2x_end:
    bbci    a4, 0, .Lxor_un_done
    ee.vld.128.ip   q1, a3, 16
    ee.src.q        q2, q0, q1
    ee.vld.128.ip   q3, a2, 0
    ee.xorq         q3, q3, q2
    ee.vst.128.ip   q3, a5, 16
.Lxor_un_done:
    retw.n
    .size   mega_vec_s3_xor_acc_unaligned, . - mega_vec_s3_xor_acc_unaligned

/* -------------------------------------------------------------------------
 * void mega_vec_s3_gf256_mul_acc_aligned(uint8_t *dst, const uint8_t *src,
 *                                        uint32_t coeff, uint32_t msb_pos,
 *                                        size_t n16, const uint8_t *consts)
 *   2x block-unrolled (32 B/iter) + optional odd 16 B tail.
 *   a2=dst, a3=src, a4=coeff(2..255), a5=msb_pos(1..7), a6=n16(>=1), a7=consts
 * ------------------------------------------------------------------------- */
    .global mega_vec_s3_gf256_mul_acc_aligned
    .type   mega_vec_s3_gf256_mul_acc_aligned, @function
    .align  4
mega_vec_s3_gf256_mul_acc_aligned:
    entry   a1, 32
    ee.zero.q       q7                  /* q7 = 0x00 broadcast */
    ee.vld.128.ip   q6, a7, 16          /* q6 = 0xFE broadcast */
    ee.vld.128.ip   q5, a7, 0           /* q5 = 0x1D broadcast */
    movi            a9, 1
    wsr.sar         a9                  /* SAR = 1 for ee.vsl.32 */
    rsync

    mov             a10, a2             /* store ptr = dst */
    srli            a11, a6, 1          /* n32 = n16 >> 1 */
    beqz            a11, .Lgf_al_odd

.Lgf_al_2x_block:
    ee.vld.128.ip   q2, a3, 16          /* vA = src[0..15] */
    ee.vld.128.ip   q0, a3, 16          /* vB = src[16..31] */
    ee.vld.128.ip   q4, a2, 16          /* accA = dst[0..15] */
    ee.vld.128.ip   q3, a2, 16          /* accB = dst[16..31] */
    mov             a8, a4              /* a8 = coeff */

    loopgtz         a5, .Lgf_al_2x_bits_end
    bbci            a8, 0, .Lgf_al_2x_skip
    ee.xorq         q4, q4, q2
    ee.xorq         q3, q3, q0
.Lgf_al_2x_skip:
    ee.vcmp.lt.s8   q1, q2, q7
    ee.vsl.32       q2, q2
    ee.andq         q1, q1, q5
    ee.andq         q2, q2, q6
    ee.xorq         q2, q2, q1
    ee.vcmp.lt.s8   q1, q0, q7
    ee.vsl.32       q0, q0
    ee.andq         q1, q1, q5
    ee.andq         q0, q0, q6
    ee.xorq         q0, q0, q1
    srli            a8, a8, 1
.Lgf_al_2x_bits_end:
    ee.xorq         q4, q4, q2          /* MSB of coeff is always 1 */
    ee.xorq         q3, q3, q0
    ee.vst.128.ip   q4, a10, 16
    ee.vst.128.ip   q3, a10, 16
    addi            a11, a11, -1
    bnez            a11, .Lgf_al_2x_block

.Lgf_al_odd:
    bbci            a6, 0, .Lgf_al_done
    ee.vld.128.ip   q2, a3, 16
    ee.vld.128.ip   q4, a2, 0
    mov             a8, a4

    loopgtz         a5, .Lgf_al_odd_bits_end
    bbci            a8, 0, .Lgf_al_odd_skip
    ee.xorq         q4, q4, q2
.Lgf_al_odd_skip:
    ee.vcmp.lt.s8   q1, q2, q7
    ee.vsl.32       q2, q2
    ee.andq         q1, q1, q5
    ee.andq         q2, q2, q6
    ee.xorq         q2, q2, q1
    srli            a8, a8, 1
.Lgf_al_odd_bits_end:
    ee.xorq         q4, q4, q2
    ee.vst.128.ip   q4, a10, 16

.Lgf_al_done:
    retw.n
    .size   mega_vec_s3_gf256_mul_acc_aligned, . - mega_vec_s3_gf256_mul_acc_aligned

/* -------------------------------------------------------------------------
 * void mega_vec_s3_gf256_mul_acc_unaligned(uint8_t *dst, const uint8_t *src,
 *                                          uint32_t coeff, uint32_t msb_pos,
 *                                          size_t n16, const uint8_t *consts)
 *   a2=dst, a3=src(unaligned), a4=coeff(2..255), a5=msb_pos(1..7), a6=n16, a7=consts
 * ------------------------------------------------------------------------- */
    .global mega_vec_s3_gf256_mul_acc_unaligned
    .type   mega_vec_s3_gf256_mul_acc_unaligned, @function
    .align  4
mega_vec_s3_gf256_mul_acc_unaligned:
    entry   a1, 32
    ee.zero.q       q7
    ee.vld.128.ip   q6, a7, 16
    ee.vld.128.ip   q5, a7, 0
    movi            a9, 1
    wsr.sar         a9
    rsync
    ee.ld.128.usar.ip q0, a3, 16

.Lgf_un_block:
    ee.vld.128.ip   q1, a3, 16
    ee.src.q        q2, q0, q1
    mv.qr           q0, q1
    ee.vld.128.ip   q4, a2, 0
    mov             a8, a4

    loopgtz         a5, .Lgf_un_bits_end
    bbci            a8, 0, .Lgf_un_skip
    ee.xorq         q4, q4, q2
.Lgf_un_skip:
    ee.vcmp.lt.s8   q3, q2, q7
    ee.vsl.32       q2, q2
    ee.andq         q3, q3, q5
    ee.andq         q2, q2, q6
    ee.xorq         q2, q2, q3
    srli            a8, a8, 1
.Lgf_un_bits_end:
    ee.xorq         q4, q4, q2
    ee.vst.128.ip   q4, a2, 16
    addi            a6, a6, -1
    bnez            a6, .Lgf_un_block

    retw.n
    .size   mega_vec_s3_gf256_mul_acc_unaligned, . - mega_vec_s3_gf256_mul_acc_unaligned

/* -------------------------------------------------------------------------
 * void mega_vec_s3_gf256_mul_acc2_aligned(uint8_t *dst0, uint8_t *dst1,
 *                                         const uint8_t *src, uint32_t packed,
 *                                         size_t n16, const uint8_t *consts)
 *   2-way simultaneous scan: dst0 ^= c0*src, dst1 ^= c1*src sharing 1 xtime chain.
 *   a2=dst0(16B), a3=dst1(16B), a4=src(16B),
 *   a5=c0 | (c1<<8) | (msb_max<<16), a6=n16(>=1), a7=consts
 * ------------------------------------------------------------------------- */
    .global mega_vec_s3_gf256_mul_acc2_aligned
    .type   mega_vec_s3_gf256_mul_acc2_aligned, @function
    .align  4
mega_vec_s3_gf256_mul_acc2_aligned:
    entry   a1, 32
    extui           a8,  a5,  0, 8      /* a8  = c0 (2..255) */
    extui           a9,  a5,  8, 8      /* a9  = c1 (2..255) */
    extui           a10, a5, 16, 8      /* a10 = msb_max (1..7) */
    ee.zero.q       q7
    ee.vld.128.ip   q6, a7, 16          /* 0xFE */
    ee.vld.128.ip   q5, a7, 0           /* 0x1D */
    movi            a11, 1
    wsr.sar         a11
    rsync

.Lgf2_al_block:
    ee.vld.128.ip   q2, a4, 16          /* v = src[0..15] */
    ee.vld.128.ip   q4, a2, 0           /* acc0 = dst0[0..15] */
    ee.vld.128.ip   q3, a3, 0           /* acc1 = dst1[0..15] */
    mov             a11, a8             /* t0 = c0 */
    mov             a12, a9             /* t1 = c1 */

    loopgtz         a10, .Lgf2_al_bits_end
    bbci            a11, 0, .Lgf2_al_skip0
    ee.xorq         q4, q4, q2
.Lgf2_al_skip0:
    bbci            a12, 0, .Lgf2_al_skip1
    ee.xorq         q3, q3, q2
.Lgf2_al_skip1:
    ee.vcmp.lt.s8   q1, q2, q7
    ee.vsl.32       q2, q2
    ee.andq         q1, q1, q5
    ee.andq         q2, q2, q6
    ee.xorq         q2, q2, q1
    srli            a11, a11, 1
    srli            a12, a12, 1
.Lgf2_al_bits_end:
    bbci            a11, 0, .Lgf2_al_last0
    ee.xorq         q4, q4, q2
.Lgf2_al_last0:
    bbci            a12, 0, .Lgf2_al_last1
    ee.xorq         q3, q3, q2
.Lgf2_al_last1:
    ee.vst.128.ip   q4, a2, 16
    ee.vst.128.ip   q3, a3, 16
    addi            a6, a6, -1
    bnez            a6, .Lgf2_al_block

    retw.n
    .size   mega_vec_s3_gf256_mul_acc2_aligned, . - mega_vec_s3_gf256_mul_acc2_aligned

/* -------------------------------------------------------------------------
 * void mega_vec_s3_gf256_mul_acc2_unaligned(uint8_t *dst0, uint8_t *dst1,
 *                                           const uint8_t *src, uint32_t packed,
 *                                           size_t n16, const uint8_t *consts)
 *   2-way simultaneous scan with unaligned src (all 8 Q regs q0..q7, zero spills).
 *   a2=dst0(16B), a3=dst1(16B), a4=src(unaligned, bounds-checked),
 *   a5=c0 | (c1<<8) | (msb_max<<16), a6=n16(>=1), a7=consts
 * ------------------------------------------------------------------------- */
    .global mega_vec_s3_gf256_mul_acc2_unaligned
    .type   mega_vec_s3_gf256_mul_acc2_unaligned, @function
    .align  4
mega_vec_s3_gf256_mul_acc2_unaligned:
    entry   a1, 32
    extui           a8,  a5,  0, 8      /* a8  = c0 (2..255) */
    extui           a9,  a5,  8, 8      /* a9  = c1 (2..255) */
    extui           a10, a5, 16, 8      /* a10 = msb_max (1..7) */
    ee.zero.q       q7
    ee.vld.128.ip   q6, a7, 16          /* 0xFE */
    ee.vld.128.ip   q5, a7, 0           /* 0x1D */
    movi            a11, 1
    wsr.sar         a11
    rsync
    ee.ld.128.usar.ip q0, a4, 16        /* SAR_BYTE = a4[3:0]; q0 = low aligned 16B */

.Lgf2_un_block:
    ee.vld.128.ip   q1, a4, 16          /* q1 = next aligned 16B */
    ee.src.q        q2, q0, q1          /* v = unaligned src[0..15] */
    mv.qr           q0, q1              /* slide window; q1 is now free for mask */
    ee.vld.128.ip   q4, a2, 0           /* acc0 = dst0[0..15] */
    ee.vld.128.ip   q3, a3, 0           /* acc1 = dst1[0..15] */
    mov             a11, a8             /* t0 = c0 */
    mov             a12, a9             /* t1 = c1 */

    loopgtz         a10, .Lgf2_un_bits_end
    bbci            a11, 0, .Lgf2_un_skip0
    ee.xorq         q4, q4, q2
.Lgf2_un_skip0:
    bbci            a12, 0, .Lgf2_un_skip1
    ee.xorq         q3, q3, q2
.Lgf2_un_skip1:
    ee.vcmp.lt.s8   q1, q2, q7
    ee.vsl.32       q2, q2
    ee.andq         q1, q1, q5
    ee.andq         q2, q2, q6
    ee.xorq         q2, q2, q1
    srli            a11, a11, 1
    srli            a12, a12, 1
.Lgf2_un_bits_end:
    bbci            a11, 0, .Lgf2_un_last0
    ee.xorq         q4, q4, q2
.Lgf2_un_last0:
    bbci            a12, 0, .Lgf2_un_last1
    ee.xorq         q3, q3, q2
.Lgf2_un_last1:
    ee.vst.128.ip   q4, a2, 16
    ee.vst.128.ip   q3, a3, 16
    addi            a6, a6, -1
    bnez            a6, .Lgf2_un_block

    retw.n
    .size   mega_vec_s3_gf256_mul_acc2_unaligned, . - mega_vec_s3_gf256_mul_acc2_unaligned

/* -------------------------------------------------------------------------
 * void mega_vec_s3_gf256_lincomb2_aligned(
 *      uint8_t *dst0, uint8_t *dst1,
 *      const mega_vec_s3_lc2_desc_t *descs, size_t nsrcs,
 *      size_t n16, const uint8_t *consts)
 *
 * Output-stationary 2-output GF(256) linear combination over nsrcs:
 *   dst0[0..16*n16) = XOR_j c0[j] * src[j]
 *   dst1[0..16*n16) = XOR_j c1[j] * src[j]
 *
 * descs points to 8-byte descriptors: { const uint8_t *src; uint32_t packed; }
 * where packed = c0 | (c1 << 8) | (msb_max << 16), msb_max = max(msb(c0),msb(c1)).
 * The src pointers and dst0/dst1 are assumed 16-byte-aligned here; callers peel
 * unaligned destinations and guarantee src bounds for unaligned 16-byte loads.
 * Accumulators q4/q3 stay in PIE registers across all sources, so each dst is
 * stored once and each source is read once (shared xtime chain for both coeffs).
 * a2=dst0, a3=dst1, a4=descs, a5=nsrcs, a6=n16, a7=consts.
 * ------------------------------------------------------------------------- */
    .global mega_vec_s3_gf256_lincomb2_aligned
    .type   mega_vec_s3_gf256_lincomb2_aligned, @function
    .align  4
mega_vec_s3_gf256_lincomb2_aligned:
    entry   a1, 32
    ee.zero.q       q7
    ee.vld.128.ip   q6, a7, 16          /* 0xFE */
    ee.vld.128.ip   q5, a7, 0           /* 0x1D */
    movi            a8, 1
    wsr.sar         a8
    rsync
    movi            a8, 16              /* C wrapper owns [0,16) head; start block offset=16 */
.Llc2_block:
    ee.zero.q       q4                  /* acc0 = 0 */
    ee.zero.q       q3                  /* acc1 = 0 */
    mov             a9, a4              /* desc cursor */
    mov             a15, a5             /* inner source count */
.Llc2_src:
    l32i            a10, a9, 0          /* source base pointer */
    l32i            a11, a9, 4          /* packed coeffs */
    addi            a9, a9, 8
    add             a10, a10, a8        /* + current block byte offset */
    extui           a12, a10, 0, 4      /* alignment test */
    beqz            a12, .Llc2_al
    ee.ld.128.usar.ip q0, a10, 16       /* unaligned source window */
    ee.vld.128.ip   q1, a10, 16
    ee.src.q        q2, q0, q1
    j               .Llc2_loaded
.Llc2_al:
    ee.vld.128.ip   q2, a10, 0
.Llc2_loaded:
    extui           a12, a11, 0, 8      /* c0 */
    extui           a13, a11, 8, 8      /* c1 */
    extui           a14, a11, 16, 8     /* msb_max */
    loopgtz         a14, .Llc2_bits_end
    bbci            a12, 0, .Llc2_skip0
    ee.xorq         q4, q4, q2
.Llc2_skip0:
    bbci            a13, 0, .Llc2_skip1
    ee.xorq         q3, q3, q2
.Llc2_skip1:
    ee.vcmp.lt.s8   q1, q2, q7
    ee.vsl.32       q2, q2
    ee.andq         q1, q1, q5
    ee.andq         q2, q2, q6
    ee.xorq         q2, q2, q1
    srli            a12, a12, 1
    srli            a13, a13, 1
.Llc2_bits_end:
    bbci            a12, 0, .Llc2_last0
    ee.xorq         q4, q4, q2
.Llc2_last0:
    bbci            a13, 0, .Llc2_last1
    ee.xorq         q3, q3, q2
.Llc2_last1:
    addi            a15, a15, -1
    bnez            a15, .Llc2_src
    ee.vst.128.ip   q4, a2, 16
    ee.vst.128.ip   q3, a3, 16
    addi            a8, a8, 16
    addi            a6, a6, -1
    bnez            a6, .Llc2_block
    retw.n
    .size   mega_vec_s3_gf256_lincomb2_aligned, . - mega_vec_s3_gf256_lincomb2_aligned
