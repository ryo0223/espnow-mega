// SPDX-License-Identifier: Apache-2.0
#include "fec_rs2.h"
#include "mega_vec.h"
#include "simd_ab_metrics.h"

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#if defined(CONFIG_ESPNOW_MEGA_AB_METRICS)
#include "esp_cpu.h"
#endif
#endif

#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define FEC_NOINLINE __attribute__((noinline))
#define FEC_RESTRICT __restrict__
#else
#define FEC_NOINLINE
#define FEC_RESTRICT
#endif

/* GF(2^8) tables with primitive polynomial 0x11D, generator alpha = 2 */
static uint8_t s_gf_exp[512];
static uint8_t s_gf_log[256];
static bool    s_gf_init = false;

static void gf_init_tables(void) {
    if (s_gf_init) {
        return;
    }
    uint16_t x = 1;
    for (int i = 0; i < 255; i++) {
        s_gf_exp[i] = (uint8_t)x;
        s_gf_log[x] = (uint8_t)i;
        x <<= 1;
        if (x & 0x100U) {
            x ^= 0x11DU;
        }
    }
    for (int i = 255; i < 512; i++) {
        s_gf_exp[i] = s_gf_exp[i - 255];
    }
    s_gf_log[0] = 0;
    s_gf_init = true;
}

static inline uint8_t gf_mul(uint8_t a, uint8_t b) {
    if (a == 0 || b == 0) {
        return 0;
    }
    return s_gf_exp[(int)s_gf_log[a] + (int)s_gf_log[b]];
}

static inline uint8_t gf_inv(uint8_t a) {
    if (a == 0) {
        return 0;
    }
    return s_gf_exp[255 - (int)s_gf_log[a]];
}

static inline uint8_t gf_alpha_pow(size_t i) {
    return s_gf_exp[i % 255];
}

/*
 * Precomputed column-scaled Cauchy matrix in GF(2^8) (poly 0x11D):
 *   x_r = 0x80 + r (r = 0..3), y_j = j (j = 0..15)
 *   C[0][j] = 1
 *   C[r][j] = (x_0 ^ y_j) / (x_r ^ y_j)
 */
static const uint8_t s_cauchy_coeff[FEC_RS_MAX_M][FEC_RS_MAX_K] = {
    { 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U },
    { 0x55U, 0x1AU, 0x1CU, 0xA0U, 0xCDU, 0x7DU, 0xB1U, 0xE5U, 0x30U, 0x48U, 0x2CU, 0x26U, 0x68U, 0x52U, 0xF4U, 0x03U },
    { 0x5EU, 0x3BU, 0x37U, 0xA9U, 0xD4U, 0x7CU, 0xF9U, 0x84U, 0x4FU, 0x5BU, 0x93U, 0x63U, 0x05U, 0xF6U, 0xA7U, 0xD3U },
    { 0x26U, 0xFFU, 0xFDU, 0x2CU, 0xCCU, 0x30U, 0x48U, 0x85U, 0x76U, 0x68U, 0x52U, 0xDAU, 0x03U, 0x07U, 0xBAU, 0xF4U },
};

static inline uint8_t cauchy_coeff(size_t r, size_t j) {
    return s_cauchy_coeff[r][j];
}

static void fec_rs2_encode_impl(const uint8_t *const *data, size_t k, size_t len,
                                uint8_t *p0_out, uint8_t *p1_out) {
    gf_init_tables();
    if (!data || k == 0 || k > FEC_RS2_MAX_K || len == 0) {
        return;
    }

    if (p0_out && p1_out) {
        const uint8_t *srcs[FEC_RS2_MAX_K];
        uint8_t coeffs[FEC_RS2_MAX_K * 2U];
        uint8_t *dsts[2] = { p0_out, p1_out };
        for (size_t i = 0; i < k; i++) {
            srcs[i] = data[i];
            coeffs[i * 2U + 0U] = 1U;
            coeffs[i * 2U + 1U] = gf_alpha_pow(i);
        }
        mega_vec_gf256_lincomb(dsts, srcs, coeffs, k, 2U, len);
        return;
    }

    if (p0_out) {
        const uint8_t *srcs[FEC_RS2_MAX_K];
        uint8_t coeffs[FEC_RS2_MAX_K];
        uint8_t *dsts[1] = { p0_out };
        for (size_t i = 0; i < k; i++) {
            srcs[i] = data[i];
            coeffs[i] = 1U;
        }
        mega_vec_gf256_lincomb(dsts, srcs, coeffs, k, 1U, len);
        return;
    }

    if (p1_out) {
        const uint8_t *srcs[FEC_RS2_MAX_K];
        uint8_t coeffs[FEC_RS2_MAX_K];
        uint8_t *dsts[1] = { p1_out };
        for (size_t i = 0; i < k; i++) {
            srcs[i] = data[i];
            coeffs[i] = gf_alpha_pow(i);
        }
        mega_vec_gf256_lincomb(dsts, srcs, coeffs, k, 1U, len);
    }
}

static int fec_rs2_decode_impl(uint8_t *const *data, bool *present, size_t k, size_t len,
                               const uint8_t *p0, const uint8_t *p1) {
    gf_init_tables();
    if (!data || !present || k == 0 || k > FEC_RS2_MAX_K || len == 0) {
        return -1;
    }

    size_t missing[2];
    size_t miss_cnt = 0;
    for (size_t i = 0; i < k; i++) {
        if (!present[i]) {
            if (miss_cnt < 2) {
                missing[miss_cnt] = i;
            }
            miss_cnt++;
        }
    }

    if (miss_cnt == 0) {
        return 0;
    }
    if (miss_cnt > 2) {
        return -1;
    }

    if (miss_cnt == 1) {
        size_t a = missing[0];
        uint8_t *dsts[1] = { data[a] };
        const uint8_t *srcs[FEC_RS2_MAX_K];
        uint8_t coeffs[FEC_RS2_MAX_K];
        size_t n = 0U;
        if (p0) {
            srcs[n] = p0;
            coeffs[n++] = 1U;
            for (size_t i = 0; i < k; i++) {
                if (i == a) continue;
                srcs[n] = data[i];
                coeffs[n++] = 1U;
            }
        } else if (p1) {
            uint8_t inv_a = gf_inv(gf_alpha_pow(a));
            srcs[n] = p1;
            coeffs[n++] = inv_a;
            for (size_t i = 0; i < k; i++) {
                if (i == a) continue;
                srcs[n] = data[i];
                coeffs[n++] = gf_mul(inv_a, gf_alpha_pow(i));
            }
        } else {
            return -1;
        }
        mega_vec_gf256_lincomb(dsts, srcs, coeffs, n, 1U, len);
        present[a] = true;
        return 1;
    }

    /* miss_cnt == 2: requires both P0 and P1 */
    if (!p0 || !p1) {
        return -1;
    }

    size_t a = missing[0];
    size_t b_idx = missing[1];
    uint8_t ca = gf_alpha_pow(a);
    uint8_t cb = gf_alpha_pow(b_idx);
    uint8_t inv_diff = gf_inv((uint8_t)(ca ^ cb));
    uint8_t inv_ca = gf_mul(inv_diff, ca);

    const uint8_t *srcs[FEC_RS2_MAX_K];
    uint8_t coeffs[FEC_RS2_MAX_K * 2U];
    uint8_t *dsts[2] = { data[a], data[b_idx] };
    size_t n = 0U;

    /* P0 contributes (1 ^ inv_diff*ca) to Da and (inv_diff*ca) to Db. */
    srcs[n] = p0;
    coeffs[n * 2U + 0U] = (uint8_t)(1U ^ inv_ca);
    coeffs[n * 2U + 1U] = inv_ca;
    n++;

    /* P1 contributes inv_diff to both Da and Db. */
    srcs[n] = p1;
    coeffs[n * 2U + 0U] = inv_diff;
    coeffs[n * 2U + 1U] = inv_diff;
    n++;

    /* Present data i: Da ^= ((1 ^ inv_ca) ^ inv_diff*alpha^i); Db ^= inv_diff*(ca ^ alpha^i). */
    for (size_t i = 0; i < k; i++) {
        if (i == a || i == b_idx) continue;
        uint8_t alpha_i = gf_alpha_pow(i);
        uint8_t inv_alpha = gf_mul(inv_diff, alpha_i);
        srcs[n] = data[i];
        coeffs[n * 2U + 0U] = (uint8_t)((1U ^ inv_ca) ^ inv_alpha);
        coeffs[n * 2U + 1U] = inv_alpha ^ inv_ca;
        n++;
    }

    mega_vec_gf256_lincomb(dsts, srcs, coeffs, n, 2U, len);
    present[a] = true;
    present[b_idx] = true;
    return 2;
}

static void fec_rs_encode_impl(const uint8_t *const *data, size_t k, size_t m, size_t len,
                               uint8_t *const *parity_out) {
    if (!data || !parity_out || k == 0 || k > FEC_RS_MAX_K ||
        m == 0 || m > FEC_RS_MAX_M || len == 0) {
        return;
    }

    /* Fast path: RS(K,1) pure XOR parity via stationary lincomb */
    if (m == 1U) {
        if (!parity_out[0]) {
            return;
        }
        uint8_t *dsts[1] = { parity_out[0] };
        uint8_t coeffs[FEC_RS_MAX_K];
        for (size_t j = 0; j < k; j++) {
            coeffs[j] = 1U;
        }
        mega_vec_gf256_lincomb(dsts, data, coeffs, k, 1U, len);
        return;
    }

    uint8_t coeffs[FEC_RS_MAX_K * FEC_RS_MAX_M];
    for (size_t j = 0; j < k; j++) {
        for (size_t r = 0; r < m; r++) {
            coeffs[j * m + r] = cauchy_coeff(r, j);
        }
    }
    mega_vec_gf256_lincomb(parity_out, data, coeffs, k, m, len);
}

static bool gf_invert_matrix(uint8_t mat[FEC_RS_MAX_M][FEC_RS_MAX_M],
                             uint8_t inv[FEC_RS_MAX_M][FEC_RS_MAX_M],
                             size_t n) {
    for (size_t i = 0; i < n; i++) {
        for (size_t j = 0; j < n; j++) {
            inv[i][j] = (i == j) ? 1U : 0U;
        }
    }
    for (size_t col = 0; col < n; col++) {
        size_t pivot = col;
        while (pivot < n && mat[pivot][col] == 0) {
            pivot++;
        }
        if (pivot == n) {
            return false;
        }
        if (pivot != col) {
            for (size_t j = 0; j < n; j++) {
                uint8_t tmp = mat[col][j];
                mat[col][j] = mat[pivot][j];
                mat[pivot][j] = tmp;

                tmp = inv[col][j];
                inv[col][j] = inv[pivot][j];
                inv[pivot][j] = tmp;
            }
        }
        uint8_t scale = gf_inv(mat[col][col]);
        for (size_t j = 0; j < n; j++) {
            mat[col][j] = gf_mul(mat[col][j], scale);
            inv[col][j] = gf_mul(inv[col][j], scale);
        }
        for (size_t row = 0; row < n; row++) {
            if (row == col || mat[row][col] == 0) {
                continue;
            }
            uint8_t factor = mat[row][col];
            for (size_t j = 0; j < n; j++) {
                mat[row][j] ^= gf_mul(factor, mat[col][j]);
                inv[row][j] ^= gf_mul(factor, inv[col][j]);
            }
        }
    }
    return true;
}

static int fec_rs_decode_impl(uint8_t *const *data, bool *present, size_t k, size_t m, size_t len,
                              const uint8_t *const *parity) {
    if (!data || !present || !parity || k == 0 || k > FEC_RS_MAX_K ||
        m == 0 || m > FEC_RS_MAX_M || len == 0) {
        return -1;
    }

    size_t miss[FEC_RS_MAX_M];
    size_t e = 0;
    for (size_t j = 0; j < k; j++) {
        if (!present[j]) {
            if (e < FEC_RS_MAX_M) {
                miss[e] = j;
            }
            e++;
        }
    }

    if (e == 0) {
        return 0;
    }
    if (e > m) {
        return -1;
    }

    size_t prow[FEC_RS_MAX_M];
    size_t p_avail = 0;
    for (size_t r = 0; r < m && p_avail < e; r++) {
        if (parity[r]) {
            prow[p_avail++] = r;
        }
    }
    if (p_avail < e) {
        return -1;
    }

    /* Fast path: 1 missing chunk with P0 (pure XOR, no GF multiplication) */
    if (e == 1 && prow[0] == 0) {
        const uint8_t *srcs[FEC_RS_MAX_K];
        uint8_t coeffs[FEC_RS_MAX_K];
        uint8_t *dsts[1] = { data[miss[0]] };
        size_t n = 0U;
        srcs[n] = parity[0];
        coeffs[n++] = 1U;
        for (size_t j = 0; j < k; j++) {
            if (!present[j]) {
                continue;
            }
            srcs[n] = data[j];
            coeffs[n++] = 1U;
        }
        mega_vec_gf256_lincomb(dsts, srcs, coeffs, n, 1U, len);
        present[miss[0]] = true;
        return 1;
    }

    gf_init_tables();

    /* Build e x e Cauchy submatrix for (prow[0..e-1], miss[0..e-1]) and invert */
    uint8_t mat[FEC_RS_MAX_M][FEC_RS_MAX_M];
    uint8_t inv[FEC_RS_MAX_M][FEC_RS_MAX_M];
    for (size_t row = 0; row < e; row++) {
        for (size_t col = 0; col < e; col++) {
            mat[row][col] = cauchy_coeff(prow[row], miss[col]);
        }
    }
    if (!gf_invert_matrix(mat, inv, e)) {
        return -1;
    }

    /*
     * Direct linear recovery via one stationary mega_vec lincomb:
     *   D[miss[col]] = sum_row inv[col][row] * P[prow[row]]
     *                ^ sum_{j present} (sum_row inv[col][row] * C[prow[row]][j]) * D[j]
     * All present data chunks and e parity rows become sources; each missing
     * destination is written exactly once by mega_vec_gf256_lincomb.
     */
    const uint8_t *srcs[FEC_RS_MAX_K];
    uint8_t coeffs[FEC_RS_MAX_K * FEC_RS_MAX_M];
    uint8_t *miss_dsts[FEC_RS_MAX_M];
    size_t n = 0U;

    for (size_t row = 0; row < e; row++) {
        srcs[n] = parity[prow[row]];
        for (size_t col = 0; col < e; col++) {
            coeffs[n * e + col] = inv[col][row];
        }
        n++;
    }

    for (size_t j = 0; j < k; j++) {
        if (!present[j]) {
            continue;
        }
        srcs[n] = data[j];
        for (size_t col = 0; col < e; col++) {
            uint8_t acc = 0U;
            for (size_t row = 0; row < e; row++) {
                acc ^= gf_mul(inv[col][row], cauchy_coeff(prow[row], j));
            }
            coeffs[n * e + col] = acc;
        }
        n++;
    }
    for (size_t col = 0; col < e; col++) {
        miss_dsts[col] = data[miss[col]];
    }
    mega_vec_gf256_lincomb(miss_dsts, srcs, coeffs, n, e, len);

    for (size_t col = 0; col < e; col++) {
        present[miss[col]] = true;
    }
    return (int)e;
}

typedef struct {
    uint8_t k;
    uint8_t m;
    uint8_t interleave;
} fec_level_cfg_t;

static const fec_level_cfg_t s_fec_levels[4] = {
    { 12, 1, 1 }, /* Level 0: Clean    (8.3% overhead) */
    { 10, 2, 2 }, /* Level 1: Mild     (20.0% overhead, 4-pkt burst) */
    {  8, 3, 2 }, /* Level 2: Moderate (37.5% overhead, 6-pkt burst) */
    {  8, 4, 2 }, /* Level 3: Heavy    (50.0% overhead, 8-pkt burst) */
};

static uint8_t fec_max_level_for_m(uint8_t max_m) {
    if (max_m >= 4) return 3;
    if (max_m == 3) return 2;
    if (max_m == 2) return 1;
    return 0;
}

static void fec_adapt_apply_level(fec_adapt_state_t *st) {
    if (st->max_m == 0 || (st->allow_zero_m && st->bypass)) {
        st->level = 0;
        st->fec_k = s_fec_levels[0].k;
        st->fec_m = 0;
        st->interleave = 1;
        return;
    }
    uint8_t max_lvl = fec_max_level_for_m(st->max_m);
    if (st->level > max_lvl) {
        st->level = max_lvl;
    }
    const fec_level_cfg_t *cfg = &s_fec_levels[st->level];
    st->fec_k = cfg->k;
    st->fec_m = (cfg->m <= st->max_m) ? cfg->m : st->max_m;
    st->interleave = (cfg->interleave <= st->max_interleave) ? cfg->interleave : st->max_interleave;
    if (st->interleave < 1) {
        st->interleave = 1;
    }
}

void fec_adapt_init(fec_adapt_state_t *st, uint8_t init_k, uint8_t max_m,
                    uint8_t max_interleave, bool adaptive) {
    memset(st, 0, sizeof(*st));
    if (init_k < 4) init_k = 4;
    if (init_k > FEC_RS_MAX_K) init_k = FEC_RS_MAX_K;
    if (max_m > FEC_RS_MAX_M) max_m = FEC_RS_MAX_M;
    if (max_interleave < 1) max_interleave = 1;
    if (max_interleave > 2) max_interleave = 2;

    st->max_m = max_m;
    st->max_interleave = max_interleave;
    st->fec_k = init_k;
    st->fec_m = max_m;
    st->interleave = (max_m > 0) ? max_interleave : 1;

    if (adaptive && max_m > 0) {
        /* Start lean at Level 0: RS(12,1) D=1 (8.3% overhead) and scale up on demand */
        st->level = 0;
        fec_adapt_apply_level(st);
    } else {
        st->level = fec_max_level_for_m(max_m);
    }
}

void fec_adapt_set_allow_zero_m(fec_adapt_state_t *st, bool allow_zero_m) {
    if (!st) {
        return;
    }
    st->allow_zero_m = allow_zero_m;
    if (allow_zero_m && st->max_m > 0U && st->level == 0U) {
        st->bypass = true;
    } else if (!allow_zero_m) {
        st->bypass = false;
    }
    st->clean_epochs = 0;
    st->fast_return = false;
    st->has_pre_probe = false;
    fec_adapt_apply_level(st);
}

void fec_adapt_set_packet_stream(fec_adapt_state_t *st, bool packet_stream) {
    if (!st) {
        return;
    }
    st->packet_stream = packet_stream;
}

void fec_adapt_set_level(fec_adapt_state_t *st, uint8_t level) {
    if (!st) {
        return;
    }
    st->bypass = false;
    st->level = level;
    st->clean_epochs = 0;
    st->fast_return = false;
    st->has_pre_probe = false;
    fec_adapt_apply_level(st);
}

void fec_adapt_save_pre_probe(fec_adapt_state_t *st) {
    if (!st || (!st->allow_zero_m && !st->packet_stream)) {
        return;
    }
    st->pre_probe_level = st->level;
    st->pre_probe_bypass = st->bypass;
    st->has_pre_probe = true;
}

bool fec_adapt_on_rate_down(fec_adapt_state_t *st, bool is_probe_revert, bool adaptive) {
    if (!st || !adaptive || (!st->allow_zero_m && !st->packet_stream) || st->max_m == 0U) {
        return false;
    }
    uint8_t prev_k = st->fec_k;
    uint8_t prev_m = st->fec_m;
    uint8_t prev_d = st->interleave;

    if (is_probe_revert && st->has_pre_probe) {
        st->has_pre_probe = false;
        if (st->allow_zero_m && st->pre_probe_bypass) {
            st->bypass = true;
            st->level = 0U;
            st->holdoff_epochs = 0U;
            st->clean_epochs = 0U;
            st->fast_return = false;
        } else if (!st->bypass && st->level > st->pre_probe_level) {
            st->level = st->pre_probe_level;
            st->holdoff_epochs = 0U;
            st->clean_epochs = 0U;
            st->fast_return = false;
        }
        fec_adapt_apply_level(st);
        return (st->fec_k != prev_k) || (st->fec_m != prev_m) || (st->interleave != prev_d);
    }

    st->has_pre_probe = false;
    if (!st->bypass) {
        /* Clear higher-rung holdoff; let the lower rung step down in 1 clean ep/level if truly clean */
        st->holdoff_epochs = 0U;
        st->clean_epochs = 0U;
        st->fast_return = true;
    }
    return false;
}

bool fec_adapt_update_ex(fec_adapt_state_t *st, float per_pct,
                         uint32_t rx_drops, uint32_t fec_recovered,
                         uint32_t ok_pkts, bool adaptive) {
    if (!st || !adaptive || st->max_m == 0) {
        return false;
    }

    uint8_t prev_k = st->fec_k;
    uint8_t prev_m = st->fec_m;
    uint8_t prev_d = st->interleave;
    uint8_t max_lvl = fec_max_level_for_m(st->max_m);

    /*
     * Drop thresholds differ by loss granularity:
     * - frame/photo streams (allow_zero_m == false && packet_stream == false, i.e. video/still):
     *   rx_drops counts whole frame/photo drops, so even 1 drop warrants immediate FEC step-up.
     * - packet-granular streams (allow_zero_m == true || packet_stream == true, i.e. unicast or
     *   broadcast bench): rx_drops counts individual packets out of ~1000+/epoch; escalating on
     *   1-3 isolated drops (~0.1-0.3% PER) is net-negative on goodput, so engage/escalate FEC on
     *   burst or elevated-PER loss (>= 8 drops or >= 5%/10% PER; severe >= 16 drops or >= 25% PER).
     */
    const bool pkt_stream = st->allow_zero_m || st->packet_stream;
    uint32_t mod_drops = pkt_stream ? 8U : 1U;
    uint32_t sev_drops = pkt_stream ? 16U : 4U;

    if (st->allow_zero_m && st->bypass) {
        if (rx_drops >= sev_drops || per_pct >= 25.0f) {
            st->bypass = false;
            st->level = (max_lvl >= 1U) ? 1U : 0U;
            st->clean_epochs = 0;
            st->holdoff_epochs = 2;
            st->fast_return = false;
        } else if (rx_drops >= mod_drops || per_pct >= 5.0f) {
            st->bypass = false;
            st->level = 0U;
            st->clean_epochs = 0;
            st->holdoff_epochs = 2;
            st->fast_return = false;
        }
    } else if (rx_drops >= sev_drops || per_pct >= 25.0f) {
        /* Severe burst loss: step up aggressively (+2 up to ceiling) */
        st->level = (uint8_t)((st->level + 2U <= max_lvl) ? (st->level + 2U) : max_lvl);
        st->clean_epochs = 0;
        st->holdoff_epochs = 2;
        st->fast_return = false;
    } else if (rx_drops >= mod_drops || per_pct >= 10.0f) {
        /* Moderate loss or burst drops: step up +1 (avoid jumping straight to 50% overhead) */
        if (st->level < max_lvl) {
            st->level++;
        }
        st->clean_epochs = 0;
        st->holdoff_epochs = 2;
        st->fast_return = false;
    } else {
        /*
         * Non-escalating epoch (rx_drops < mod_drops and per_pct < 10%):
         * - Level >= 2 (RS(8,3)/RS(8,4), 37.5..50% overhead): step down when PER < 5% and rec <= 4.
         * - Level 1 (RS(10,2), 20% overhead): step down to RS(12,1) when PER < 2% and rec <= 2
         *   (isolated 1-2 recoveries per epoch are already covered by RS(12,1) pure-XOR parity).
         * - Level 0 (RS(12,1), 8.3% overhead): step down to M=0 bypass when allow_zero_m is
         *   enabled and rx_drops == 0, PER < 1.5%, and recovery rate < 1.0% of ok_pkts
         *   (fec_recovered * 100 < ok_pkts; falls back to <= 4 when ok_pkts == 0), where
         *   paying 8.3% FEC parity is strictly net-negative on unicast goodput.
         */
        bool can_step_down = false;
        if (st->level >= 2U) {
            can_step_down = (rx_drops == 0U && per_pct < 5.0f && fec_recovered <= 4U);
        } else if (st->level == 1U) {
            /* Packet streams (~1000-1600 pkts/ep) tolerate < 2% single-pkt recoveries,
             * which RS(12,1) handles at half the parity tax; frame-atomic modes keep rec <= 2. */
            if (pkt_stream) {
                bool rec_low = (ok_pkts > 0U)
                                   ? ((uint64_t)fec_recovered * 100ULL < (uint64_t)ok_pkts * 2ULL)
                                   : (fec_recovered <= 6U);
                can_step_down = (rx_drops == 0U && per_pct < 2.0f && rec_low);
            } else {
                can_step_down = (rx_drops == 0U && per_pct < 2.0f && fec_recovered <= 2U);
            }
        } else if (st->allow_zero_m) {
            bool rec_low = (ok_pkts > 0U)
                               ? ((uint64_t)fec_recovered * 100ULL < (uint64_t)ok_pkts)
                               : (fec_recovered <= 4U);
            can_step_down = (rx_drops == 0U && per_pct < 1.5f && rec_low);
        }

        if (can_step_down) {
            if (st->holdoff_epochs > 0) {
                st->holdoff_epochs--;
            } else {
                st->clean_epochs++;
                uint8_t req_clean = (pkt_stream && st->fast_return) ? 1U : 3U;
                if (st->clean_epochs >= req_clean) {
                    if (st->level > 0U) {
                        st->level--;
                    } else if (st->allow_zero_m) {
                        st->bypass = true;
                        st->fast_return = false;
                    }
                    st->clean_epochs = 0;
                }
            }
        } else {
            st->clean_epochs = 0;
            st->fast_return = false;
        }
    }

    fec_adapt_apply_level(st);
    return (st->fec_k != prev_k) || (st->fec_m != prev_m) || (st->interleave != prev_d);
}

bool fec_adapt_update(fec_adapt_state_t *st, float per_pct,
                      uint32_t rx_drops, uint32_t fec_recovered,
                      bool adaptive) {
    return fec_adapt_update_ex(st, per_pct, rx_drops, fec_recovered, 0U, adaptive);
}

/* --- Public timed wrappers for SIMD A/B telemetry (zero overhead when disabled) --- */
void fec_rs2_encode(const uint8_t *const *data, size_t k, size_t len,
                    uint8_t *p0_out, uint8_t *p1_out) {
#if defined(ESP_PLATFORM) && defined(CONFIG_ESPNOW_MEGA_AB_METRICS)
    if (!data || k == 0 || k > FEC_RS2_MAX_K || len == 0 || (!p0_out && !p1_out)) {
        fec_rs2_encode_impl(data, k, len, p0_out, p1_out);
        return;
    }
    uint32_t t0 = esp_cpu_get_cycle_count();
    fec_rs2_encode_impl(data, k, len, p0_out, p1_out);
    simd_ab_fec_record_encode_cycles((uint32_t)(esp_cpu_get_cycle_count() - t0));
#else
    fec_rs2_encode_impl(data, k, len, p0_out, p1_out);
#endif
}

int fec_rs2_decode(uint8_t *const *data, bool *present, size_t k, size_t len,
                   const uint8_t *p0, const uint8_t *p1) {
#if defined(ESP_PLATFORM) && defined(CONFIG_ESPNOW_MEGA_AB_METRICS)
    uint32_t t0 = esp_cpu_get_cycle_count();
    int ret = fec_rs2_decode_impl(data, present, k, len, p0, p1);
    if (ret > 0) {
        simd_ab_fec_record_decode_cycles((uint32_t)(esp_cpu_get_cycle_count() - t0));
    }
    return ret;
#else
    return fec_rs2_decode_impl(data, present, k, len, p0, p1);
#endif
}

void fec_rs_encode(const uint8_t *const *data, size_t k, size_t m, size_t len,
                   uint8_t *const *parity_out) {
#if defined(ESP_PLATFORM) && defined(CONFIG_ESPNOW_MEGA_AB_METRICS)
    if (!data || !parity_out || k == 0 || k > FEC_RS_MAX_K ||
        m == 0 || m > FEC_RS_MAX_M || len == 0) {
        fec_rs_encode_impl(data, k, m, len, parity_out);
        return;
    }
    uint32_t t0 = esp_cpu_get_cycle_count();
    fec_rs_encode_impl(data, k, m, len, parity_out);
    simd_ab_fec_record_encode_cycles((uint32_t)(esp_cpu_get_cycle_count() - t0));
#else
    fec_rs_encode_impl(data, k, m, len, parity_out);
#endif
}

int fec_rs_decode(uint8_t *const *data, bool *present, size_t k, size_t m, size_t len,
                  const uint8_t *const *parity) {
#if defined(ESP_PLATFORM) && defined(CONFIG_ESPNOW_MEGA_AB_METRICS)
    uint32_t t0 = esp_cpu_get_cycle_count();
    int ret = fec_rs_decode_impl(data, present, k, m, len, parity);
    if (ret > 0) {
        simd_ab_fec_record_decode_cycles((uint32_t)(esp_cpu_get_cycle_count() - t0));
    }
    return ret;
#else
    return fec_rs_decode_impl(data, present, k, m, len, parity);
#endif
}
