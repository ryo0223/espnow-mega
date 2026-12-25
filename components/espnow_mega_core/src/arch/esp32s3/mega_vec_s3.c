// SPDX-License-Identifier: Apache-2.0
#include "mega_vec.h"
#include "../../mega_vec_internal.h"

#include "sdkconfig.h"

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

#if CONFIG_ESPNOW_MEGA_SIMD_STATIONARY
typedef struct __attribute__((aligned(4))) {
    const uint8_t *src;
    uint32_t packed;
} mega_vec_s3_lc2_desc_t;
_Static_assert(sizeof(mega_vec_s3_lc2_desc_t) == 8U,
               "mega_vec_s3_gf256_lincomb2_aligned expects 8-byte descriptors");

extern void mega_vec_s3_gf256_lincomb2_aligned(uint8_t *dst0, uint8_t *dst1,
                                               const mega_vec_s3_lc2_desc_t *descs,
                                               size_t nsrcs, size_t n16,
                                               const uint8_t *consts);

#define MEGA_S3_LC2_MAX_SRCS 16U

static inline uint32_t mega_s3_gf_msb(uint8_t c) {
    return (c >= 2U) ? (31U - (uint32_t)__builtin_clz((unsigned)c)) : 0U;
}

/* Scalar/S3 PIE helper for the head (16 B) and unaligned tail of lincomb2. */
static void mega_vec_s3_lincomb2_range(uint8_t *d0, uint8_t *d1,
                                       const uint8_t *const *srcs,
                                       const uint8_t *coeffs,
                                       size_t nsrcs, size_t m,
                                       size_t r0, size_t r1,
                                       size_t start, size_t n) {
    if (n == 0U) {
        return;
    }
    memset(d0 + start, 0, n);
    memset(d1 + start, 0, n);
    for (size_t j = 0; j < nsrcs; j++) {
        const uint8_t *src = srcs[j];
        if (!src) {
            continue;
        }
        uint8_t c0 = coeffs[j * m + r0];
        uint8_t c1 = coeffs[j * m + r1];
        if (c0 != 0U) {
            mega_vec_gf256_mul_acc(d0 + start, src + start, c0, n);
        }
        if (c1 != 0U) {
            mega_vec_gf256_mul_acc(d1 + start, src + start, c1, n);
        }
    }
}

/*
 * Output-stationary 2-output fast path.  Returns false without writing if the
 * run is too short, exceeds the descriptor limit, or any destination is not
 * 16-byte aligned; callers then use the legacy per-source sequence.
 */
static bool mega_vec_s3_lincomb2_fast(uint8_t *d0, uint8_t *d1,
                                      const uint8_t *const *srcs,
                                      const uint8_t *coeffs,
                                      size_t nsrcs, size_t m,
                                      size_t r0, size_t r1, size_t len) {
    if (!d0 || !d1 || (((uintptr_t)d0 | (uintptr_t)d1) & 15U) != 0U ||
        len < 64U || !srcs || !coeffs || nsrcs == 0U ||
        nsrcs > MEGA_S3_LC2_MAX_SRCS) {
        return false;
    }

    mega_vec_s3_lc2_desc_t desc[MEGA_S3_LC2_MAX_SRCS];
    size_t nd = 0U;
    size_t avail = len - 16U;
    size_t n16 = avail >> 4;
    for (size_t j = 0; j < nsrcs; j++) {
        const uint8_t *src = srcs[j];
        uint8_t c0 = coeffs[j * m + r0];
        uint8_t c1 = coeffs[j * m + r1];
        if (!src || (c0 == 0U && c1 == 0U)) {
            continue;
        }
        size_t off = (size_t)((uintptr_t)(src + 16U) & 15U);
        if (off != 0U) {
            size_t guard = 16U - off;
            if (avail < 16U + guard) {
                return false;
            }
            size_t safe = (avail - guard) >> 4;
            if (safe < n16) {
                n16 = safe;
            }
        }
        uint32_t m0 = mega_s3_gf_msb(c0);
        uint32_t m1 = mega_s3_gf_msb(c1);
        uint32_t mm = (m0 > m1) ? m0 : m1;
        desc[nd].src = src;
        desc[nd].packed = (uint32_t)c0 | ((uint32_t)c1 << 8) | (mm << 16);
        nd++;
    }
    if (n16 == 0U) {
        return false;
    }

    if (nd == 0U) {
        memset(d0, 0, len);
        memset(d1, 0, len);
        return true;
    }

    /* Head [0,16): avoids any unaligned-load under-read before src. */
    mega_vec_s3_lincomb2_range(d0, d1, srcs, coeffs, nsrcs, m, r0, r1, 0U, 16U);

    mega_vec_s3_gf256_lincomb2_aligned(d0 + 16U, d1 + 16U, desc, nd, n16,
                                       s_pie_gf_consts);

    size_t tail_start = 16U + (n16 << 4);
    if (tail_start < len) {
        mega_vec_s3_lincomb2_range(d0, d1, srcs, coeffs, nsrcs, m, r0, r1,
                                   tail_start, len - tail_start);
    }
    return true;
}
#endif /* CONFIG_ESPNOW_MEGA_SIMD_STATIONARY */

void mega_vec_gf256_lincomb(uint8_t *const *dsts,
                            const uint8_t *const *srcs,
                            const uint8_t *coeffs,
                            size_t nsrcs, size_t m, size_t len) {
    if (!dsts || m == 0U || len == 0U) {
        return;
    }
#if CONFIG_ESPNOW_MEGA_SIMD_STATIONARY
    if (srcs && coeffs && nsrcs > 0U) {
        if (m == 2U && dsts[0] && dsts[1]) {
            if (mega_vec_s3_lincomb2_fast(dsts[0], dsts[1], srcs, coeffs,
                                          nsrcs, m, 0U, 1U, len)) {
                return;
            }
        } else if (m == 4U && dsts[0] && dsts[1] && dsts[2] && dsts[3]) {
            if (mega_vec_s3_lincomb2_fast(dsts[0], dsts[1], srcs, coeffs,
                                          nsrcs, m, 0U, 1U, len) &&
                mega_vec_s3_lincomb2_fast(dsts[2], dsts[3], srcs, coeffs,
                                          nsrcs, m, 2U, 3U, len)) {
                return;
            }
        }
    }
#endif
    for (size_t r = 0; r < m; r++) {
        if (dsts[r]) {
            memset(dsts[r], 0, len);
        }
    }
    if (!srcs || !coeffs || nsrcs == 0U) {
        return;
    }
    for (size_t j = 0; j < nsrcs; j++) {
        if (srcs[j]) {
            mega_vec_gf256_mul_acc_multi(dsts, coeffs + j * m, m, srcs[j], len);
        }
    }
}
