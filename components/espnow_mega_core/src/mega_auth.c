// SPDX-License-Identifier: Apache-2.0
#include "mega_auth.h"

#include <string.h>

/* ---- FIPS 180-4 SHA-256 ---- */

static const uint32_t s_sha256_k[64] = {
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
    0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
    0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
    0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
    0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
    0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
    0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
    0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U
};

static inline uint32_t rotr32(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32U - n));
}

typedef struct {
    uint32_t state[8];
    uint64_t bit_len;
    uint8_t  buf[64];
    size_t   buf_len;
} sha256_ctx_t;

static void sha256_transform(sha256_ctx_t *ctx, const uint8_t block[64]) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)block[i * 4] << 24) |
               ((uint32_t)block[i * 4 + 1] << 16) |
               ((uint32_t)block[i * 4 + 2] << 8) |
               ((uint32_t)block[i * 4 + 3]);
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = rotr32(w[i - 15], 7U) ^ rotr32(w[i - 15], 18U) ^ (w[i - 15] >> 3);
        uint32_t s1 = rotr32(w[i - 2], 17U) ^ rotr32(w[i - 2], 19U) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    uint32_t a = ctx->state[0], b = ctx->state[1], c = ctx->state[2], d = ctx->state[3];
    uint32_t e = ctx->state[4], f = ctx->state[5], g = ctx->state[6], h = ctx->state[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = rotr32(e, 6U) ^ rotr32(e, 11U) ^ rotr32(e, 25U);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + S1 + ch + s_sha256_k[i] + w[i];
        uint32_t S0 = rotr32(a, 2U) ^ rotr32(a, 13U) ^ rotr32(a, 22U);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;
        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    ctx->state[0] += a;
    ctx->state[1] += b;
    ctx->state[2] += c;
    ctx->state[3] += d;
    ctx->state[4] += e;
    ctx->state[5] += f;
    ctx->state[6] += g;
    ctx->state[7] += h;
}

static void sha256_init(sha256_ctx_t *ctx) {
    ctx->state[0] = 0x6a09e667U;
    ctx->state[1] = 0xbb67ae85U;
    ctx->state[2] = 0x3c6ef372U;
    ctx->state[3] = 0xa54ff53aU;
    ctx->state[4] = 0x510e527fU;
    ctx->state[5] = 0x9b05688cU;
    ctx->state[6] = 0x1f83d9abU;
    ctx->state[7] = 0x5be0cd19U;
    ctx->bit_len = 0U;
    ctx->buf_len = 0U;
}

static void sha256_update(sha256_ctx_t *ctx, const uint8_t *data, size_t len) {
    if (!data || len == 0U) return;
    ctx->bit_len += (uint64_t)len * 8U;
    while (len > 0U) {
        size_t take = 64U - ctx->buf_len;
        if (take > len) take = len;
        memcpy(ctx->buf + ctx->buf_len, data, take);
        ctx->buf_len += take;
        data += take;
        len -= take;
        if (ctx->buf_len == 64U) {
            sha256_transform(ctx, ctx->buf);
            ctx->buf_len = 0U;
        }
    }
}

static void sha256_final(sha256_ctx_t *ctx, uint8_t out[MEGA_AUTH_SHA256_LEN]) {
    ctx->buf[ctx->buf_len++] = 0x80U;
    if (ctx->buf_len > 56U) {
        while (ctx->buf_len < 64U) ctx->buf[ctx->buf_len++] = 0U;
        sha256_transform(ctx, ctx->buf);
        ctx->buf_len = 0U;
    }
    while (ctx->buf_len < 56U) ctx->buf[ctx->buf_len++] = 0U;
    for (int i = 7; i >= 0; i--) {
        ctx->buf[ctx->buf_len++] = (uint8_t)((ctx->bit_len >> (i * 8)) & 0xFFU);
    }
    sha256_transform(ctx, ctx->buf);
    for (int i = 0; i < 8; i++) {
        out[i * 4]     = (uint8_t)((ctx->state[i] >> 24) & 0xFFU);
        out[i * 4 + 1] = (uint8_t)((ctx->state[i] >> 16) & 0xFFU);
        out[i * 4 + 2] = (uint8_t)((ctx->state[i] >> 8) & 0xFFU);
        out[i * 4 + 3] = (uint8_t)(ctx->state[i] & 0xFFU);
    }
}

void mega_sha256(const uint8_t *data, size_t len, uint8_t out[MEGA_AUTH_SHA256_LEN]) {
    sha256_ctx_t ctx;
    sha256_init(&ctx);
    sha256_update(&ctx, data, len);
    sha256_final(&ctx, out);
}

/* ---- RFC 2104 HMAC-SHA256 ---- */

static void hmac_prepare_pads(const uint8_t *key, size_t key_len,
                              uint8_t ipad[64], uint8_t opad[64]) {
    uint8_t kblock[64];
    memset(kblock, 0, sizeof(kblock));
    if (key_len > 64U) {
        mega_sha256(key, key_len, kblock);
    } else if (key && key_len > 0U) {
        memcpy(kblock, key, key_len);
    }
    for (int i = 0; i < 64; i++) {
        ipad[i] = (uint8_t)(kblock[i] ^ 0x36U);
        opad[i] = (uint8_t)(kblock[i] ^ 0x5cU);
    }
}

void mega_hmac_sha256(const uint8_t *key, size_t key_len,
                      const uint8_t *data, size_t data_len,
                      uint8_t out[MEGA_AUTH_SHA256_LEN]) {
    uint8_t ipad[64], opad[64], inner[MEGA_AUTH_SHA256_LEN];
    hmac_prepare_pads(key, key_len, ipad, opad);

    sha256_ctx_t ctx;
    sha256_init(&ctx);
    sha256_update(&ctx, ipad, 64U);
    sha256_update(&ctx, data, data_len);
    sha256_final(&ctx, inner);

    sha256_init(&ctx);
    sha256_update(&ctx, opad, 64U);
    sha256_update(&ctx, inner, MEGA_AUTH_SHA256_LEN);
    sha256_final(&ctx, out);
}

void mega_auth_compute_tag(const uint8_t psk[MEGA_AUTH_PSK_LEN],
                           const char *domain,
                           const uint8_t *part1, size_t len1,
                           const uint8_t *part2, size_t len2,
                           uint8_t out_tag[MEGA_AUTH_TAG_LEN]) {
    uint8_t ipad[64], opad[64], inner[MEGA_AUTH_SHA256_LEN], full[MEGA_AUTH_SHA256_LEN];
    hmac_prepare_pads(psk, MEGA_AUTH_PSK_LEN, ipad, opad);

    sha256_ctx_t ctx;
    sha256_init(&ctx);
    sha256_update(&ctx, ipad, 64U);
    if (domain) {
        size_t dlen = strlen(domain) + 1U; /* include NUL separator */
        sha256_update(&ctx, (const uint8_t *)domain, dlen);
    }
    if (part1 && len1 > 0U) {
        sha256_update(&ctx, part1, len1);
    }
    if (part2 && len2 > 0U) {
        sha256_update(&ctx, part2, len2);
    }
    sha256_final(&ctx, inner);

    sha256_init(&ctx);
    sha256_update(&ctx, opad, 64U);
    sha256_update(&ctx, inner, MEGA_AUTH_SHA256_LEN);
    sha256_final(&ctx, full);

    memcpy(out_tag, full, MEGA_AUTH_TAG_LEN);
}

bool mega_auth_ct_equal(const uint8_t *a, const uint8_t *b, size_t len) {
    if (!a || !b) return false;
    uint8_t diff = 0U;
    for (size_t i = 0; i < len; i++) {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return diff == 0U;
}

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool mega_auth_parse_psk_hex(const char *hex, uint8_t out_psk[MEGA_AUTH_PSK_LEN]) {
    if (!hex || !out_psk) return false;
    size_t len = strlen(hex);
    if (len != MEGA_AUTH_PSK_LEN * 2U) return false;
    for (size_t i = 0; i < MEGA_AUTH_PSK_LEN; i++) {
        int hi = hex_nibble(hex[i * 2U]);
        int lo = hex_nibble(hex[i * 2U + 1U]);
        if (hi < 0 || lo < 0) return false;
        out_psk[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

/* ---- 64-entry sliding anti-replay window ---- */

void mega_replay_win_reset(mega_replay_win_t *w) {
    if (!w) return;
    memset(w, 0, sizeof(*w));
}

bool mega_replay_win_check_only(const mega_replay_win_t *w, uint64_t nonce) {
    if (!w || nonce == 0U) return false;
    if (!w->initialized) return true;
    if (nonce > w->max_nonce) return true;
    uint64_t delta = w->max_nonce - nonce;
    if (delta >= 64U) return false;
    return ((w->seen_mask & (1ULL << delta)) == 0ULL);
}

bool mega_replay_win_check_and_update(mega_replay_win_t *w, uint64_t nonce) {
    if (!w || nonce == 0U) return false;
    if (!w->initialized) {
        w->initialized = true;
        w->max_nonce = nonce;
        w->seen_mask = 1ULL;
        return true;
    }
    if (nonce > w->max_nonce) {
        uint64_t shift = nonce - w->max_nonce;
        w->seen_mask = (shift >= 64U) ? 1ULL : ((w->seen_mask << shift) | 1ULL);
        w->max_nonce = nonce;
        return true;
    }
    uint64_t delta = w->max_nonce - nonce;
    if (delta >= 64U) return false;
    uint64_t bit = 1ULL << delta;
    if ((w->seen_mask & bit) != 0ULL) return false;
    w->seen_mask |= bit;
    return true;
}

/* ---- Auth state helpers ---- */

void mega_auth_init(mega_auth_state_t *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
}

bool mega_auth_set_psk(mega_auth_state_t *st, const uint8_t psk[MEGA_AUTH_PSK_LEN], bool required) {
    if (!st || !psk) return false;
    memcpy(st->psk, psk, MEGA_AUTH_PSK_LEN);
    st->enabled = true;
    st->required = required;
    return true;
}

bool mega_auth_set_psk_hex(mega_auth_state_t *st, const char *hex, bool required) {
    if (!st || !hex || hex[0] == '\0') {
        if (st) {
            st->enabled = false;
            st->required = false;
            memset(st->psk, 0, sizeof(st->psk));
        }
        return false;
    }
    uint8_t psk[MEGA_AUTH_PSK_LEN];
    if (!mega_auth_parse_psk_hex(hex, psk)) {
        return false;
    }
    return mega_auth_set_psk(st, psk, required);
}

uint64_t mega_auth_next_nonce(mega_auth_state_t *st) {
    if (!st) return 1U;
    st->tx_nonce++;
    if (st->tx_nonce == 0U) st->tx_nonce = 1U;
    return st->tx_nonce;
}
