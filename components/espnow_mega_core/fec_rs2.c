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
        uint8_t coeff = gf_alpha_pow(i);
        if (p0_out) {
            for (size_t b = 0; b < len; b++) {
                p0_out[b] ^= src[b];
            }
        }
        if (p1_out) {
            for (size_t b = 0; b < len; b++) {
                p1_out[b] ^= gf_mul(coeff, src[b]);
            }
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
            uint8_t *p0 = parity_out[0];
            for (size_t b = 0; b < len; b++) {
                p0[b] ^= src[b];
            }
        }
        for (size_t r = 1; r < m; r++) {
            uint8_t *pr = parity_out[r];
            if (!pr) {
                continue;
            }
            uint8_t c = cauchy_coeff(r, j);
            for (size_t b = 0; b < len; b++) {
                pr[b] ^= gf_mul(c, src[b]);
            }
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
            const uint8_t *src = data[j];
            for (size_t b = 0; b < len; b++) {
                dst[b] ^= src[b];
            }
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
                for (size_t b = 0; b < len; b++) {
                    dst[b] ^= src[b];
                }
            } else {
                uint8_t c = cauchy_coeff(pr, j);
                for (size_t b = 0; b < len; b++) {
                    dst[b] ^= gf_mul(c, src[b]);
                }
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
    if (st->max_m == 0) {
        st->level = 0;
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

void fec_adapt_set_level(fec_adapt_state_t *st, uint8_t level) {
    if (!st) {
        return;
    }
    st->level = level;
    st->clean_epochs = 0;
    fec_adapt_apply_level(st);
}

bool fec_adapt_update(fec_adapt_state_t *st, float per_pct,
                      uint32_t rx_drops, uint32_t fec_recovered,
                      bool adaptive) {
    if (!st || !adaptive || st->max_m == 0) {
        return false;
    }

    uint8_t prev_k = st->fec_k;
    uint8_t prev_m = st->fec_m;
    uint8_t prev_d = st->interleave;
    uint8_t max_lvl = fec_max_level_for_m(st->max_m);

    if (rx_drops >= 4U || per_pct >= 25.0f) {
        /* Severe burst loss: step up aggressively (+2 up to ceiling) */
        st->level = (uint8_t)((st->level + 2U <= max_lvl) ? (st->level + 2U) : max_lvl);
        st->clean_epochs = 0;
        st->holdoff_epochs = 2;
    } else if (rx_drops >= 1U || per_pct >= 10.0f) {
        /* Moderate loss or unrecovered drop: step up +1 (avoid jumping straight to 50% overhead) */
        if (st->level < max_lvl) {
            st->level++;
        }
        st->clean_epochs = 0;
        st->holdoff_epochs = 2;
    } else {
        /*
         * rx_drops == 0 and per_pct < 10%:
         * - At heavy levels (>= 2, RS(8,3)/RS(8,4), 37.5..50% overhead), step down if
         *   few packets needed recovery (<= 4) and PER < 5%, avoiding permanent lock-in.
         * - At light/mild levels (<= 1), step down to RS(12,1) when PER < 2% and rec == 0.
         */
        bool can_step_down = (st->level >= 2U)
            ? (per_pct < 5.0f && fec_recovered <= 4U)
            : (per_pct < 2.0f && fec_recovered == 0U);
        if (can_step_down) {
            if (st->holdoff_epochs > 0) {
                st->holdoff_epochs--;
            } else {
                st->clean_epochs++;
                if (st->clean_epochs >= 3) {
                    if (st->level > 0) {
                        st->level--;
                    }
                    st->clean_epochs = 0;
                }
            }
        } else {
            st->clean_epochs = 0;
        }
    }

    fec_adapt_apply_level(st);
    return (st->fec_k != prev_k) || (st->fec_m != prev_m) || (st->interleave != prev_d);
}
