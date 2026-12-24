// SPDX-License-Identifier: Apache-2.0
#include "mega_vec.h"
#include "../../mega_vec_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define MEGA_S3_NOINLINE __attribute__((noinline))
#else
#define MEGA_S3_NOINLINE
#endif

/* Assembly kernels in mega_vec_s3.S */
extern void mega_vec_s3_xor_acc_aligned(uint8_t *dst, const uint8_t *src, size_t n16);
extern void mega_vec_s3_xor_acc_unaligned(uint8_t *dst, const uint8_t *src, size_t n16);
extern void mega_vec_s3_gf256_mul_acc_aligned(uint8_t *dst, const uint8_t *src,
                                              uint32_t coeff, uint32_t msb_pos,
                                              size_t n16, const uint8_t *consts);
extern void mega_vec_s3_gf256_mul_acc_unaligned(uint8_t *dst, const uint8_t *src,
                                                uint32_t coeff, uint32_t msb_pos,
                                                size_t n16, const uint8_t *consts);
extern void mega_vec_s3_gf256_mul_acc2_aligned(uint8_t *dst0, uint8_t *dst1,
                                               const uint8_t *src, uint32_t packed,
                                               size_t n16, const uint8_t *consts);
extern void mega_vec_s3_gf256_mul_acc2_unaligned(uint8_t *dst0, uint8_t *dst1,
                                                 const uint8_t *src, uint32_t packed,
                                                 size_t n16, const uint8_t *consts);

/* 16-byte aligned PIE constants: [0..15] = 0xFE (shift mask), [16..31] = 0x1D (GF poly) */
static const uint8_t s_pie_gf_consts[32] __attribute__((aligned(16))) = {
    0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU,
    0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU, 0xFEU,
    0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU,
    0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU, 0x1DU,
};

mega_vec_backend_t mega_vec_active_backend(void) {
    return MEGA_VEC_BACKEND_ESP32S3_PIE;
}

const char *mega_vec_backend_name(void) {
    return "ESP32-S3-PIE";
}

void mega_vec_xor_acc(uint8_t *dst, const uint8_t *src, size_t len) {
    if (!dst || !src || len == 0U) {
        return;
    }
    if (len < 32U) {
        mega_vec_xor_acc_c(dst, src, len);
        return;
    }

    /* Peel 0..15 leading bytes so dst is 16-byte aligned. */
    size_t head = (16U - ((uintptr_t)dst & 15U)) & 15U;
    if (head > 0U) {
        mega_vec_xor_acc_c(dst, src, head);
        dst += head;
        src += head;
        len -= head;
    }

    size_t src_off = (size_t)((uintptr_t)src & 15U);
    if (src_off == 0U) {
        size_t n16 = len >> 4;
        if (n16 > 0U) {
            mega_vec_s3_xor_acc_aligned(dst, src, n16);
            size_t done = n16 << 4;
            dst += done;
            src += done;
            len -= done;
        }
    } else {
        if (head < src_off) {
            mega_vec_xor_acc_c(dst, src, 16U);
            dst += 16U;
            src += 16U;
            len -= 16U;
        }
        size_t guard = 16U - src_off;
        if (len >= 16U + guard) {
            size_t n16 = (len - guard) >> 4;
            mega_vec_s3_xor_acc_unaligned(dst, src, n16);
            size_t done = n16 << 4;
            dst += done;
            src += done;
            len -= done;
        }
    }

    if (len > 0U) {
        mega_vec_xor_acc_c(dst, src, len);
    }
}

void mega_vec_gf256_mul_acc(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len) {
    if (!dst || !src || len == 0U || coeff == 0U) {
        return;
    }
    if (coeff == 1U) {
        mega_vec_xor_acc(dst, src, len);
        return;
    }
    if (len < 32U) {
        mega_vec_gf256_mul_acc_c(dst, src, coeff, len);
        return;
    }

    /* Peel 0..15 leading bytes so dst is 16-byte aligned. */
    size_t head = (16U - ((uintptr_t)dst & 15U)) & 15U;
    if (head > 0U) {
        mega_vec_gf256_mul_acc_c(dst, src, coeff, head);
        dst += head;
        src += head;
        len -= head;
    }

    uint32_t msb_pos = 31U - (uint32_t)__builtin_clz((unsigned)coeff);
    size_t src_off = (size_t)((uintptr_t)src & 15U);

    if (src_off == 0U) {
        size_t n16 = len >> 4;
        if (n16 > 0U) {
            mega_vec_s3_gf256_mul_acc_aligned(dst, src, (uint32_t)coeff, msb_pos,
                                              n16, s_pie_gf_consts);
            size_t done = n16 << 4;
            dst += done;
            src += done;
            len -= done;
        }
    } else {
        if (head < src_off) {
            mega_vec_gf256_mul_acc_c(dst, src, coeff, 16U);
            dst += 16U;
            src += 16U;
            len -= 16U;
        }
        size_t guard = 16U - src_off;
        if (len >= 16U + guard) {
            size_t n16 = (len - guard) >> 4;
            mega_vec_s3_gf256_mul_acc_unaligned(dst, src, (uint32_t)coeff, msb_pos,
                                                n16, s_pie_gf_consts);
            size_t done = n16 << 4;
            dst += done;
            src += done;
            len -= done;
        }
    }

    if (len > 0U) {
        mega_vec_gf256_mul_acc_c(dst, src, coeff, len);
    }
}

/*
 * Out-of-line 256 B tiled helper for 2-way PIE when d0 is 16B aligned but d1
 * has a different alignment modulo 16 (common for contiguous 1446 B buffers).
 * Kept `noinline` and called ONLY on the 16*n16 PIE body (never calling
 * mega_vec_gf256_mul_acc_c), so its 256 B stack tile never overlaps the 256 B
 * C fallback table on the call stack.
 */
static MEGA_S3_NOINLINE void mega_vec_s3_gf256_mul_acc2_tiled(uint8_t *d0, uint8_t *d1,
                                                              const uint8_t *src,
                                                              uint32_t packed,
                                                              size_t n16,
                                                              bool src_aligned) {
    uint8_t tmp1[256] __attribute__((aligned(16)));
    size_t rem_blk = n16;
    while (rem_blk > 0U) {
        size_t blk = (rem_blk > 16U) ? 16U : rem_blk;
        size_t bytes = blk << 4;
        memset(tmp1, 0, bytes);
        if (src_aligned) {
            mega_vec_s3_gf256_mul_acc2_aligned(d0, tmp1, src, packed, blk, s_pie_gf_consts);
        } else {
            mega_vec_s3_gf256_mul_acc2_unaligned(d0, tmp1, src, packed, blk, s_pie_gf_consts);
        }
        mega_vec_xor_acc(d1, tmp1, bytes);
        d0 += bytes;
        d1 += bytes;
        src += bytes;
        rem_blk -= blk;
    }
}

/* 2-way simultaneous GF(2^8) mul-acc for two coeffs > 1. */
static void mega_vec_s3_gf256_mul_acc2(uint8_t *d0, uint8_t *d1,
                                       uint8_t c0, uint8_t c1,
                                       const uint8_t *src, size_t len) {
    if (len < 32U) {
        mega_vec_gf256_mul_acc_c(d0, src, c0, len);
        mega_vec_gf256_mul_acc_c(d1, src, c1, len);
        return;
    }

    /* Peel 0..15 leading bytes so d0 is 16-byte aligned. */
    size_t head = (16U - ((uintptr_t)d0 & 15U)) & 15U;
    if (head > 0U) {
        mega_vec_gf256_mul_acc_c(d0, src, c0, head);
        mega_vec_gf256_mul_acc_c(d1, src, c1, head);
        d0 += head;
        d1 += head;
        src += head;
        len -= head;
    }

    size_t src_off = (size_t)((uintptr_t)src & 15U);
    if (src_off != 0U && head < src_off) {
        mega_vec_gf256_mul_acc_c(d0, src, c0, 16U);
        mega_vec_gf256_mul_acc_c(d1, src, c1, 16U);
        d0 += 16U;
        d1 += 16U;
        src += 16U;
        len -= 16U;
    }

    size_t n16 = 0U;
    if (src_off == 0U) {
        n16 = len >> 4;
    } else {
        size_t guard = 16U - src_off;
        if (len >= 16U + guard) {
            n16 = (len - guard) >> 4;
        }
    }

    if (n16 > 0U) {
        uint32_t m0 = 31U - (uint32_t)__builtin_clz((unsigned)c0);
        uint32_t m1 = 31U - (uint32_t)__builtin_clz((unsigned)c1);
        uint32_t msb_max = (m0 > m1) ? m0 : m1;
        uint32_t packed = (uint32_t)c0 | ((uint32_t)c1 << 8) | (msb_max << 16);

        if (((uintptr_t)d1 & 15U) == 0U) {
            if (src_off == 0U) {
                mega_vec_s3_gf256_mul_acc2_aligned(d0, d1, src, packed, n16, s_pie_gf_consts);
            } else {
                mega_vec_s3_gf256_mul_acc2_unaligned(d0, d1, src, packed, n16, s_pie_gf_consts);
            }
        } else {
            mega_vec_s3_gf256_mul_acc2_tiled(d0, d1, src, packed, n16, src_off == 0U);
        }

        size_t done = n16 << 4;
        d0 += done;
        d1 += done;
        src += done;
        len -= done;
    }

    if (len > 0U) {
        mega_vec_gf256_mul_acc_c(d0, src, c0, len);
        mega_vec_gf256_mul_acc_c(d1, src, c1, len);
    }
}

void mega_vec_gf256_mul_acc_multi(uint8_t *const *dsts, const uint8_t *coeffs,
                                  size_t m, const uint8_t *src, size_t len) {
    if (!dsts || !coeffs || !src || m == 0U || len == 0U) {
        return;
    }

    /*
     * Dispatch strategy on ESP32-S3 PIE:
     * - coeff == 1: run 2x-unrolled 128-bit ee.xorq immediately.
     * - coeff > 1: pair into 2-way simultaneous scan (shares 1 Anvin xtime chain
     *   and 1 src memory pass across 2 outputs), finishing any odd remainder
     *   with 1-way PIE.
     */
    uint8_t *pair_dst[2];
    uint8_t  pair_c[2];
    size_t   n_pair = 0U;

    for (size_t r = 0; r < m; r++) {
        uint8_t *d = dsts[r];
        uint8_t  c = coeffs[r];
        if (!d || c == 0U) {
            continue;
        }
        if (c == 1U) {
            mega_vec_xor_acc(d, src, len);
            continue;
        }
        pair_dst[n_pair] = d;
        pair_c[n_pair] = c;
        n_pair++;
        if (n_pair == 2U) {
            mega_vec_s3_gf256_mul_acc2(pair_dst[0], pair_dst[1],
                                       pair_c[0], pair_c[1], src, len);
            n_pair = 0U;
        }
    }

    if (n_pair == 1U) {
        mega_vec_gf256_mul_acc(pair_dst[0], src, pair_c[0], len);
    }
}
