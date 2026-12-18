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
