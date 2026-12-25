// SPDX-License-Identifier: Apache-2.0
#include "mega_vec.h"
#include "mega_vec_internal.h"
#define MEGA_VEC_GF_TABLES_IMPL
#include "mega_vec_gf_tables.h"

#include <stdbool.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define MEGA_VEC_NOINLINE __attribute__((noinline))
#define MEGA_VEC_RESTRICT __restrict__
typedef uint32_t __attribute__((may_alias, aligned(4))) mega_u32_alias_t;
#else
#define MEGA_VEC_NOINLINE
#define MEGA_VEC_RESTRICT
#endif

/* ---- GF(2^8) (poly 0x11D) scalar fallback table builder (rare non-precomp coeffs) ---- */

static uint8_t s_mv_gf_exp[512];
static uint8_t s_mv_gf_log[256];
static bool    s_mv_gf_init = false;

static void mv_gf_init(void) {
    if (s_mv_gf_init) {
        return;
    }
    uint16_t x = 1U;
    for (int i = 0; i < 255; i++) {
        s_mv_gf_exp[i] = (uint8_t)x;
        s_mv_gf_log[x] = (uint8_t)i;
        x <<= 1;
        if (x & 0x100U) {
            x ^= 0x11DU;
        }
    }
    for (int i = 255; i < 512; i++) {
        s_mv_gf_exp[i] = s_mv_gf_exp[i - 255];
    }
    s_mv_gf_log[0] = 0U;
    s_mv_gf_init = true;
}

static void mv_gf_build_mul_table(uint8_t coeff, uint8_t tbl[256]) {
    mv_gf_init();
    tbl[0] = 0U;
    if (coeff == 0U) {
        memset(tbl, 0, 256U);
        return;
    }
    int log_c = (int)s_mv_gf_log[coeff];
    for (int v = 1; v < 256; v++) {
        tbl[v] = s_mv_gf_exp[log_c + (int)s_mv_gf_log[v]];
    }
}

/*
 * Strict-aliasing & UBSan safe aligned 32-bit load/store helpers.
 * Uses `may_alias` + `aligned(4)` instead of `memcpy(..., 4)` because ESP-IDF
 * compiles ESP32-S3 (Xtensa) with `-fno-builtin-memcpy`, which would otherwise
 * emit full `callx8 memcpy` calls on every 32-bit word.
 * Callers MUST guarantee 4-byte alignment of `p`.
 */
static inline uint32_t load_u32_aligned(const uint8_t *p) {
#if defined(__GNUC__) || defined(__clang__)
    return *(const mega_u32_alias_t *)__builtin_assume_aligned(p, 4);
#else
    uint32_t v;
    memcpy(&v, p, 4U);
    return v;
#endif
}

static inline void store_u32_aligned(uint8_t *p, uint32_t v) {
#if defined(__GNUC__) || defined(__clang__)
    *(mega_u32_alias_t *)__builtin_assume_aligned(p, 4) = v;
#else
    memcpy(p, &v, 4U);
#endif
}

/* ---- Portable C reference implementations (always compiled) ---- */

void mega_vec_xor_acc_ref(uint8_t *dst, const uint8_t *src, size_t len) {
    if (!dst || !src || len == 0U) {
        return;
    }
    for (size_t i = 0; i < len; i++) {
        dst[i] ^= src[i];
    }
}

void mega_vec_gf256_mul_acc_ref(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len) {
    if (!dst || !src || len == 0U || coeff == 0U) {
        return;
    }
    if (coeff == 1U) {
        mega_vec_xor_acc_ref(dst, src, len);
        return;
    }
    uint8_t tbl[256];
    mv_gf_build_mul_table(coeff, tbl);
    for (size_t i = 0; i < len; i++) {
        dst[i] ^= tbl[src[i]];
    }
}

void mega_vec_gf256_mul_acc_multi_ref(uint8_t *const *dsts, const uint8_t *coeffs,
                                      size_t m, const uint8_t *src, size_t len) {
    if (!dsts || !coeffs || !src || m == 0U || len == 0U) {
        return;
    }
    for (size_t r = 0; r < m; r++) {
        if (dsts[r] && coeffs[r] != 0U) {
            mega_vec_gf256_mul_acc_ref(dsts[r], src, coeffs[r], len);
        }
    }
}

void mega_vec_gf256_lincomb_ref(uint8_t *const *dsts,
                                const uint8_t *const *srcs,
                                const uint8_t *coeffs,
                                size_t nsrcs, size_t m, size_t len) {
    if (!dsts || m == 0U || len == 0U) {
        return;
    }
    for (size_t r = 0; r < m; r++) {
        if (dsts[r]) {
            memset(dsts[r], 0, len);
        }
    }
    if (!srcs || !coeffs || nsrcs == 0U) {
        return;
    }
    for (size_t j = 0; j < nsrcs; j++) {
        if (!srcs[j]) {
            continue;
        }
        for (size_t r = 0; r < m; r++) {
            if (dsts[r] && coeffs[j * m + r] != 0U) {
                mega_vec_gf256_mul_acc_ref(dsts[r], srcs[j], coeffs[j * m + r], len);
            }
        }
    }
}

/* ---- Optimized portable C kernels ---- */

void mega_vec_xor_acc_c(uint8_t *MEGA_VEC_RESTRICT dst,
                               const uint8_t *MEGA_VEC_RESTRICT src,
                               size_t len) {
    if (!dst || !src || len == 0U) {
        return;
    }

    if (len < 8U) {
        for (size_t i = 0; i < len; i++) {
            dst[i] ^= src[i];
        }
        return;
    }

    /* Peel 0..3 leading bytes so dst becomes 4-byte aligned. */
    size_t head = (4U - ((uintptr_t)dst & 3U)) & 3U;
    for (size_t i = 0; i < head; i++) {
        dst[i] ^= src[i];
    }
    dst += head;
    src += head;
    len -= head;

    unsigned src_off = (unsigned)((uintptr_t)src & 3U);

    if (src_off == 0U) {
        /* Both dst and src are 4-byte aligned: 4x unrolled aligned 32-bit XOR. */
        size_t b = 0;
        for (; b + 16U <= len; b += 16U) {
            store_u32_aligned(dst + b,       load_u32_aligned(dst + b)       ^ load_u32_aligned(src + b));
            store_u32_aligned(dst + b + 4U,  load_u32_aligned(dst + b + 4U)  ^ load_u32_aligned(src + b + 4U));
            store_u32_aligned(dst + b + 8U,  load_u32_aligned(dst + b + 8U)  ^ load_u32_aligned(src + b + 8U));
            store_u32_aligned(dst + b + 12U, load_u32_aligned(dst + b + 12U) ^ load_u32_aligned(src + b + 12U));
        }
        for (; b + 4U <= len; b += 4U) {
            store_u32_aligned(dst + b, load_u32_aligned(dst + b) ^ load_u32_aligned(src + b));
        }
        for (; b < len; b++) {
            dst[b] ^= src[b];
        }
        return;
    }

#if !defined(__BYTE_ORDER__) || (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    /*
     * dst is 4-byte aligned, src is misaligned by src_off (1..3).
     * Shift-combine aligned 32-bit loads strictly within [src, src + len)
     * so Xtensa (ESP32-S3) executes native l32i/s32i without unaligned faults
     * or memcpy calls, while remaining 100% ASan/UBSan clean.
     */
    const uint8_t *src_end = src + len;
    unsigned lead = 4U - src_off;
    unsigned shift_l = lead * 8U;
    unsigned shift_r = src_off * 8U;

    uint32_t prev = 0U;
    for (unsigned k = 0; k < lead; k++) {
        prev |= ((uint32_t)src[k]) << (k * 8U);
    }
    const uint8_t *s_al = src + lead; /* 4-byte aligned, strictly >= src */

    while ((size_t)(src_end - s_al) >= 16U) {
        uint32_t c0 = load_u32_aligned(s_al);
        uint32_t c1 = load_u32_aligned(s_al + 4U);
        uint32_t c2 = load_u32_aligned(s_al + 8U);
        uint32_t c3 = load_u32_aligned(s_al + 12U);

        store_u32_aligned(dst,       load_u32_aligned(dst)       ^ (prev | (c0 << shift_l)));
        store_u32_aligned(dst + 4U,  load_u32_aligned(dst + 4U)  ^ ((c0 >> shift_r) | (c1 << shift_l)));
        store_u32_aligned(dst + 8U,  load_u32_aligned(dst + 8U)  ^ ((c1 >> shift_r) | (c2 << shift_l)));
        store_u32_aligned(dst + 12U, load_u32_aligned(dst + 12U) ^ ((c2 >> shift_r) | (c3 << shift_l)));

        prev = c3 >> shift_r;
        s_al += 16U;
        dst  += 16U;
    }
    while ((size_t)(src_end - s_al) >= 4U) {
        uint32_t cur = load_u32_aligned(s_al);
        store_u32_aligned(dst, load_u32_aligned(dst) ^ (prev | (cur << shift_l)));
        prev = cur >> shift_r;
        s_al += 4U;
        dst  += 4U;
    }

    const uint8_t *s_rem = s_al - lead;
    size_t rem = (size_t)(src_end - s_rem);
    for (size_t i = 0; i < rem; i++) {
        dst[i] ^= s_rem[i];
    }
#else
    for (size_t i = 0; i < len; i++) {
        dst[i] ^= src[i];
    }
#endif
}

/* Single-target GF(2^8) mul-acc with precomputed table (3 live ptrs: zero spills on Xtensa). */
static void gf_mul_acc_1_c(uint8_t *MEGA_VEC_RESTRICT dst,
                           const uint8_t *MEGA_VEC_RESTRICT tbl,
                           const uint8_t *MEGA_VEC_RESTRICT src,
                           size_t len) {
    size_t b = 0;
    for (; b + 4U <= len; b += 4U) {
        dst[b]      ^= tbl[src[b]];
        dst[b + 1U] ^= tbl[src[b + 1U]];
        dst[b + 2U] ^= tbl[src[b + 2U]];
        dst[b + 3U] ^= tbl[src[b + 3U]];
    }
    for (; b < len; b++) {
        dst[b] ^= tbl[src[b]];
    }
}

#if !defined(MEGA_VEC_USE_ESP32S3_PIE) && !defined(MEGA_VEC_USE_ESP32P4_PIE)
/* Two-target single-read GF(2^8) mul-acc (5 live ptrs, 2x unroll: fits in Xtensa 14 GPRs). */
static void gf_mul_acc_2_c(uint8_t *MEGA_VEC_RESTRICT d0,
                           uint8_t *MEGA_VEC_RESTRICT d1,
                           const uint8_t *MEGA_VEC_RESTRICT t0,
                           const uint8_t *MEGA_VEC_RESTRICT t1,
                           const uint8_t *MEGA_VEC_RESTRICT src,
                           size_t len) {
    size_t b = 0;
    for (; b + 2U <= len; b += 2U) {
        uint8_t s0 = src[b];
        uint8_t s1 = src[b + 1U];
        d0[b]      ^= t0[s0];
        d1[b]      ^= t1[s0];
        d0[b + 1U] ^= t0[s1];
        d1[b + 1U] ^= t1[s1];
    }
    if (b < len) {
        uint8_t s = src[b];
        d0[b] ^= t0[s];
        d1[b] ^= t1[s];
    }
}

#endif /* !MEGA_VEC_USE_ESP32S3_PIE && !MEGA_VEC_USE_ESP32P4_PIE */

/*
 * Out-of-line fallback for rare non-precomputed coefficients.
 * Kept `noinline` so the 256 B stack table is NOT allocated on the hot
 * RX-callback / FEC-encode fast path (where all 53 Cauchy/Vandermonde
 * non-1 coefficients hit s_gf_precomp_tbl).
 */
static MEGA_VEC_NOINLINE void mega_vec_gf256_mul_acc_fallback_c(uint8_t *dst,
                                                                const uint8_t *src,
                                                                uint8_t coeff,
                                                                size_t len) {
    uint8_t stack_tbl[256];
    mv_gf_build_mul_table(coeff, stack_tbl);
    gf_mul_acc_1_c(dst, stack_tbl, src, len);
}

void mega_vec_gf256_mul_acc_c(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len) {
    if (!dst || !src || len == 0U || coeff == 0U) {
        return;
    }
    if (coeff == 1U) {
        mega_vec_xor_acc_c(dst, src, len);
        return;
    }
    uint8_t slot = s_gf_coeff_to_slot[coeff];
    if (slot < MEGA_VEC_GF_PRECOMP_COUNT) {
        gf_mul_acc_1_c(dst, s_gf_precomp_tbl[slot], src, len);
        return;
    }
    mega_vec_gf256_mul_acc_fallback_c(dst, src, coeff, len);
}

#if !defined(MEGA_VEC_USE_ESP32S3_PIE) && !defined(MEGA_VEC_USE_ESP32P4_PIE)
static void mega_vec_gf256_mul_acc_multi_c(uint8_t *const *dsts, const uint8_t *coeffs,
                                           size_t m, const uint8_t *src, size_t len) {
    if (!dsts || !coeffs || !src || m == 0U || len == 0U) {
        return;
    }

    /*
     * Dispatch strategy:
     * - coeff == 1: run word-wide 32-bit XOR immediately (~2 cyc/B vs ~14 cyc/B byte-wise).
     * - precomputed coeff > 1: batch in pairs of 2 into gf_mul_acc_2_c (5 live ptrs,
     *   zero register spills on Xtensa), finishing any odd remainder with gf_mul_acc_1_c.
     * - non-precomputed coeff > 1: delegate to `noinline` fallback (zero stack tax on hot path).
     */
    uint8_t *pair_dst[2];
    const uint8_t *pair_tbl[2];
    size_t n_pair = 0U;

    for (size_t r = 0; r < m; r++) {
        uint8_t *d = dsts[r];
        uint8_t  c = coeffs[r];
        if (!d || c == 0U) {
            continue;
        }
        if (c == 1U) {
            mega_vec_xor_acc_c(d, src, len);
            continue;
        }
        uint8_t slot = s_gf_coeff_to_slot[c];
        if (slot < MEGA_VEC_GF_PRECOMP_COUNT) {
            pair_dst[n_pair] = d;
            pair_tbl[n_pair] = s_gf_precomp_tbl[slot];
            n_pair++;
            if (n_pair == 2U) {
                gf_mul_acc_2_c(pair_dst[0], pair_dst[1], pair_tbl[0], pair_tbl[1], src, len);
                n_pair = 0U;
            }
        } else {
            mega_vec_gf256_mul_acc_fallback_c(d, src, c, len);
        }
    }

    if (n_pair == 1U) {
        gf_mul_acc_1_c(pair_dst[0], pair_tbl[0], src, len);
    }
}

/* ---- Backend dispatch (active when no arch-specific PIE backend is selected) ---- */

mega_vec_backend_t mega_vec_active_backend(void) {
    return MEGA_VEC_BACKEND_C;
}

const char *mega_vec_backend_name(void) {
    return "C-opt";
}

void mega_vec_xor_acc(uint8_t *dst, const uint8_t *src, size_t len) {
    mega_vec_xor_acc_c(dst, src, len);
}

void mega_vec_gf256_mul_acc(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len) {
    mega_vec_gf256_mul_acc_c(dst, src, coeff, len);
}

void mega_vec_gf256_mul_acc_multi(uint8_t *const *dsts, const uint8_t *coeffs,
                                  size_t m, const uint8_t *src, size_t len) {
    mega_vec_gf256_mul_acc_multi_c(dsts, coeffs, m, src, len);
}

/*
 * Portable C fallback for the stationary API.  Unlike a SIMD backend (where
 * accumulators live in vector registers), scalar C-opt is table-lookup bound
 * and its existing paired source-major kernels are measurably faster than a
 * stack-accumulator loop, so keep the proven per-source sequence here.
 */
void mega_vec_gf256_lincomb(uint8_t *const *dsts,
                            const uint8_t *const *srcs,
                            const uint8_t *coeffs,
                            size_t nsrcs, size_t m, size_t len) {
    if (!dsts || m == 0U || len == 0U) {
        return;
    }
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
            mega_vec_gf256_mul_acc_multi_c(dsts, coeffs + j * m, m, srcs[j], len);
        }
    }
}

#endif
