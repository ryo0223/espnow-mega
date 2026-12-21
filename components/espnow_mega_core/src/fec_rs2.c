// SPDX-License-Identifier: Apache-2.0
#include "fec_rs2.h"

#include <string.h>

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

/* Word-wide (32-bit) XOR safe under strict aliasing and unaligned access (UBSan clean). */
static inline void xor_buf(uint8_t *dst, const uint8_t *src, size_t len) {
    size_t b = 0;
    for (; b + 4U <= len; b += 4U) {
        uint32_t d, s;
        memcpy(&d, dst + b, 4U);
        memcpy(&s, src + b, 4U);
        d ^= s;
        memcpy(dst + b, &d, 4U);
    }
    for (; b < len; b++) {
        dst[b] ^= src[b];
    }
}

/* Build 256-entry branchless GF(2^8) multiply table for a single scalar coefficient. */
static void gf_build_mul_table(uint8_t coeff, uint8_t tbl[256]) {
    tbl[0] = 0U;
    if (coeff == 0U) {
        memset(tbl, 0, 256U);
        return;
    }
    int log_c = (int)s_gf_log[coeff];
    for (int v = 1; v < 256; v++) {
        tbl[v] = s_gf_exp[log_c + (int)s_gf_log[v]];
    }
}

static void xor_mul_buf(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len) {
    if (coeff == 0U) {
        return;
    }
    if (coeff == 1U) {
        xor_buf(dst, src, len);
        return;
    }
    uint8_t tbl[256];
    gf_build_mul_table(coeff, tbl);
    for (size_t b = 0; b < len; b++) {
        dst[b] ^= tbl[src[b]];
    }
}

/* Column-scaled Cauchy matrix in GF(2^8):
 *   x_r = 0x80 + r (r = 0..3), y_j = j (j = 0..15)
 *   C[0][j] = 1
 *   C[r][j] = (x_0 ^ y_j) / (x_r ^ y_j)
 */
static inline uint8_t cauchy_coeff(size_t r, size_t j) {
    if (r == 0) {
        return 1U;
    }
    uint8_t num = (uint8_t)(0x80U ^ (uint8_t)j);
    uint8_t den = (uint8_t)((0x80U + (uint8_t)r) ^ (uint8_t)j);
    return gf_mul(num, gf_inv(den));
}

void fec_rs2_encode(const uint8_t *const *data, size_t k, size_t len,
                    uint8_t *p0_out, uint8_t *p1_out) {
    gf_init_tables();
    if (k == 0 || k > FEC_RS2_MAX_K || len == 0) {
        return;
    }
    if (p0_out) {
        memset(p0_out, 0, len);
    }
    if (p1_out) {
        memset(p1_out, 0, len);
    }

    for (size_t i = 0; i < k; i++) {
        const uint8_t *src = data[i];
        if (p0_out) {
            xor_buf(p0_out, src, len);
        }
        if (p1_out) {
            xor_mul_buf(p1_out, src, gf_alpha_pow(i), len);
        }
    }
}

int fec_rs2_decode(uint8_t *const *data, bool *present, size_t k, size_t len,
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
        uint8_t *dst = data[a];
        if (p0) {
            memcpy(dst, p0, len);
            for (size_t i = 0; i < k; i++) {
                if (i == a) continue;
                const uint8_t *src = data[i];
                for (size_t b = 0; b < len; b++) {
                    dst[b] ^= src[b];
                }
            }
            present[a] = true;
            return 1;
        }
        if (p1) {
            uint8_t inv_a = gf_inv(gf_alpha_pow(a));
            memcpy(dst, p1, len);
            for (size_t i = 0; i < k; i++) {
                if (i == a) continue;
                const uint8_t *src = data[i];
                uint8_t c = gf_alpha_pow(i);
                for (size_t b = 0; b < len; b++) {
                    dst[b] ^= gf_mul(c, src[b]);
                }
            }
            for (size_t b = 0; b < len; b++) {
                dst[b] = gf_mul(inv_a, dst[b]);
            }
            present[a] = true;
            return 1;
        }
        return -1;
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

    uint8_t *da = data[a];
    uint8_t *db = data[b_idx];

    /* Compute syndromes S0 in da and S1 in db */
    memcpy(da, p0, len);
    memcpy(db, p1, len);
    for (size_t i = 0; i < k; i++) {
        if (i == a || i == b_idx) continue;
        const uint8_t *src = data[i];
        uint8_t ci = gf_alpha_pow(i);
        for (size_t j = 0; j < len; j++) {
            da[j] ^= src[j];
            db[j] ^= gf_mul(ci, src[j]);
        }
    }

    /* Solve: Db = (ca ^ cb)^-1 * (S1 ^ ca*S0), Da = S0 ^ Db */
    for (size_t j = 0; j < len; j++) {
        uint8_t s0 = da[j];
        uint8_t s1 = db[j];
        uint8_t val_b = gf_mul(inv_diff, (uint8_t)(s1 ^ gf_mul(ca, s0)));
        uint8_t val_a = (uint8_t)(s0 ^ val_b);
        da[j] = val_a;
        db[j] = val_b;
    }

    present[a] = true;
    present[b_idx] = true;
    return 2;
}

void fec_rs_encode(const uint8_t *const *data, size_t k, size_t m, size_t len,
                   uint8_t *const *parity_out) {
    gf_init_tables();
    if (!data || !parity_out || k == 0 || k > FEC_RS_MAX_K ||
        m == 0 || m > FEC_RS_MAX_M || len == 0) {
        return;
    }

    for (size_t r = 0; r < m; r++) {
        if (parity_out[r]) {
            memset(parity_out[r], 0, len);
        }
    }

    for (size_t j = 0; j < k; j++) {
        const uint8_t *src = data[j];
        if (parity_out[0]) {
            xor_buf(parity_out[0], src, len);
        }
        for (size_t r = 1; r < m; r++) {
            uint8_t *pr = parity_out[r];
            if (!pr) {
                continue;
            }
            xor_mul_buf(pr, src, cauchy_coeff(r, j), len);
        }
    }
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

int fec_rs_decode(uint8_t *const *data, bool *present, size_t k, size_t m, size_t len,
                  const uint8_t *const *parity) {
    gf_init_tables();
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
        size_t a = miss[0];
        uint8_t *dst = data[a];
        memcpy(dst, parity[0], len);
        for (size_t j = 0; j < k; j++) {
            if (!present[j]) {
                continue;
            }
            xor_buf(dst, data[j], len);
        }
        present[a] = true;
        return 1;
    }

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

    /* Compute syndromes S[row] in-place inside data[miss[row]] */
    for (size_t row = 0; row < e; row++) {
        memcpy(data[miss[row]], parity[prow[row]], len);
    }
    for (size_t j = 0; j < k; j++) {
        if (!present[j]) {
            continue;
        }
        const uint8_t *src = data[j];
        for (size_t row = 0; row < e; row++) {
            uint8_t *dst = data[miss[row]];
            size_t pr = prow[row];
            if (pr == 0) {
                xor_buf(dst, src, len);
            } else {
                xor_mul_buf(dst, src, cauchy_coeff(pr, j), len);
            }
        }
    }

    /* Recover missing packets in-place: D[miss[col]] = sum_row inv[col][row] * S[row] */
    for (size_t b = 0; b < len; b++) {
        uint8_t s[FEC_RS_MAX_M];
        for (size_t row = 0; row < e; row++) {
            s[row] = data[miss[row]][b];
        }
        for (size_t col = 0; col < e; col++) {
            uint8_t acc = 0;
            for (size_t row = 0; row < e; row++) {
                acc ^= gf_mul(inv[col][row], s[row]);
            }
            data[miss[col]][b] = acc;
        }
    }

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
    if (!st || !st->allow_zero_m) {
        return;
    }
    st->pre_probe_level = st->level;
    st->pre_probe_bypass = st->bypass;
    st->has_pre_probe = true;
}

bool fec_adapt_on_rate_down(fec_adapt_state_t *st, bool is_probe_revert, bool adaptive) {
    if (!st || !adaptive || !st->allow_zero_m || st->max_m == 0U) {
        return false;
    }
    uint8_t prev_k = st->fec_k;
    uint8_t prev_m = st->fec_m;
    uint8_t prev_d = st->interleave;

    if (is_probe_revert && st->has_pre_probe) {
        st->has_pre_probe = false;
        if (st->pre_probe_bypass) {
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
     * - allow_zero_m == false (video/still/broadcast): rx_drops counts frame/photo drops
     *   (or un-ACKed broadcast packets), so even 1 drop warrants immediate FEC step-up.
     * - allow_zero_m == true (unicast packet streaming with 802.11 MAC ARQ): rx_drops counts
     *   individual packets out of ~1000/epoch; paying 8.3-20% parity for 1-3 isolated drops
     *   (~0.1-0.3% PER) is net-negative on goodput, so engage/escalate FEC only on burst or
     *   elevated-PER loss (>= 8 drops or >= 5%/10% PER; severe >= 16 drops or >= 25% PER).
     */
    uint32_t mod_drops = st->allow_zero_m ? 8U : 1U;
    uint32_t sev_drops = st->allow_zero_m ? 16U : 4U;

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
            /* Unicast packet streams (~1000 pkts/ep) see 3-6 isolated single-pkt recoveries at 0.3-0.6% PER,
             * which RS(12,1) already covers; frame-atomic modes (allow_zero_m=false) keep tight rec <= 2. */
            uint32_t max_rec = st->allow_zero_m ? 6U : 2U;
            can_step_down = (rx_drops == 0U && per_pct < 2.0f && fec_recovered <= max_rec);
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
                uint8_t req_clean = (st->allow_zero_m && st->fast_return) ? 1U : 3U;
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
