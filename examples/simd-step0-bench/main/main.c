// SPDX-License-Identifier: Apache-2.0
/*
 * espnow-mega Step 0 Microbenchmark (ESP32-S3 240 MHz & ESP32-C6 160 MHz)
 *
 * Measures CPU cycles (via esp_cpu_get_cycle_count()) and microseconds for:
 *   1. fec_rs_encode: RS(12,1), RS(10,2), RS(8,4) on 1446 B chunks (SRAM & PSRAM)
 *   2. fec_rs_decode: RS(12,1) 1-loss, RS(10,2) 1/2-loss, RS(8,4) 1/2/4-loss (1446 B SRAM)
 *   3. Crypto (1446 B):
 *      - HW AES-128-CTR (reused ctx & per-pkt init)
 *      - HW HMAC-SHA256 (reused ctx & per-pkt init)
 *      - HW AES-128-CTR + HMAC-SHA256 Encrypt-then-MAC (reused & per-pkt)
 *      - AES-128-GCM (HW AES + SW GHASH, reused & per-pkt)
 *      - SW mega_hmac_sha256 (pure-C baseline from espnow_mega_core)
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_system.h"

#include "psa/crypto.h"

#include "fec_rs2.h"
#include "mega_vec.h"
#include "mega_auth.h"

#define BENCH_CHUNK_LEN   1446U  /* VID_CHUNK_PAYLOAD_MAX */
#define BENCH_AAD_LEN     16U    /* Representative packet header AAD */
#define BENCH_WARMUP      10U
#define BENCH_ITERS       100U

static volatile uint8_t s_sink = 0;

typedef struct {
    uint32_t min_cyc;
    uint32_t med_cyc;
    uint32_t p95_cyc;
    double   min_us;
    double   med_us;
    double   p95_us;
} bench_stat_t;

static int cmp_u32(const void *a, const void *b) {
    uint32_t va = *(const uint32_t *)a;
    uint32_t vb = *(const uint32_t *)b;
    return (va > vb) - (va < vb);
}

static bench_stat_t summarize_samples(uint32_t *samples, size_t n, uint32_t cpu_mhz) {
    qsort(samples, n, sizeof(uint32_t), cmp_u32);
    bench_stat_t st;
    st.min_cyc = samples[0];
    if ((n & 1U) == 0U && n >= 2U) {
        st.med_cyc = (uint32_t)(((uint64_t)samples[n / 2U - 1U] + (uint64_t)samples[n / 2U]) / 2ULL);
    } else {
        st.med_cyc = samples[n / 2U];
    }
    size_t p95_idx = (n * 95U) / 100U;
    if (p95_idx >= n) p95_idx = n - 1U;
    st.p95_cyc = samples[p95_idx];

    double inv_mhz = (cpu_mhz > 0U) ? (1.0 / (double)cpu_mhz) : 0.0;
    st.min_us = (double)st.min_cyc * inv_mhz;
    st.med_us = (double)st.med_cyc * inv_mhz;
    st.p95_us = (double)st.p95_cyc * inv_mhz;
    return st;
}

static void print_row(const char *name, const char *mem, size_t bytes_metric,
                      const bench_stat_t *st, const char *status) {
    double mbps = (st->med_us > 0.0) ? (((double)bytes_metric * 8.0) / st->med_us) : 0.0;
    printf("| %-34s | %-5s | %9" PRIu32 " | %7.2f | %9" PRIu32 " | %7.2f | %7.2f | %6.1f | %-4s |\n",
           name, mem,
           st->min_cyc, st->min_us,
           st->med_cyc, st->med_us,
           st->p95_us, mbps, status);
}

static const char *chip_model_name(esp_chip_model_t model) {
    switch (model) {
        case CHIP_ESP32S3: return "ESP32-S3";
        case CHIP_ESP32C6: return "ESP32-C6";
        case CHIP_ESP32C3: return "ESP32-C3";
        case CHIP_ESP32P4: return "ESP32-P4";
        default:           return "ESP32-OTHER";
    }
}

static void fill_deterministic(uint8_t *buf, size_t len, uint32_t seed) {
    uint32_t x = seed ? seed : 0x12345678U;
    for (size_t i = 0; i < len; i++) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        buf[i] = (uint8_t)(x & 0xFFU);
    }
}

static void bench_fec_encode_case(const char *label, const char *mem_label,
                                  const uint8_t *frame_buf, uint8_t *parity_pool,
                                  size_t k, size_t m, uint32_t cpu_mhz,
                                  uint32_t *samples) {
    const uint8_t *data_ptrs[FEC_RS_MAX_K];
    uint8_t *parity_ptrs[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };

    for (size_t i = 0; i < k; i++) {
        /* Mirrors espnow-live-video: fb->buf + ci * 1446 (non-16B-aligned chunks) */
        data_ptrs[i] = frame_buf + i * BENCH_CHUNK_LEN;
    }
    for (size_t r = 0; r < m; r++) {
        parity_ptrs[r] = parity_pool + r * BENCH_CHUNK_LEN;
    }

    for (uint32_t w = 0; w < BENCH_WARMUP; w++) {
        fec_rs_encode(data_ptrs, k, m, BENCH_CHUNK_LEN, parity_ptrs);
        s_sink ^= parity_ptrs[m - 1U][w % BENCH_CHUNK_LEN];
    }

    for (uint32_t it = 0; it < BENCH_ITERS; it++) {
        uint32_t c0 = esp_cpu_get_cycle_count();
        fec_rs_encode(data_ptrs, k, m, BENCH_CHUNK_LEN, parity_ptrs);
        uint32_t c1 = esp_cpu_get_cycle_count();
        samples[it] = c1 - c0;
        s_sink ^= parity_ptrs[m - 1U][it % BENCH_CHUNK_LEN];
    }

    bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
    print_row(label, mem_label, k * BENCH_CHUNK_LEN, &st, "OK");
    vTaskDelay(1);
}

static void bench_fec_decode_case(const char *label,
                                  const uint8_t *orig_frame,
                                  uint8_t *work_frame,
                                  uint8_t *parity_pool,
                                  size_t k, size_t m,
                                  const size_t *lost_idx, size_t n_lost,
                                  uint32_t cpu_mhz, uint32_t *samples) {
    const uint8_t *orig_ptrs[FEC_RS_MAX_K];
    uint8_t *work_ptrs[FEC_RS_MAX_K];
    uint8_t *parity_out[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
    const uint8_t *parity_in[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };

    for (size_t i = 0; i < k; i++) {
        orig_ptrs[i] = orig_frame + i * BENCH_CHUNK_LEN;
        work_ptrs[i] = work_frame + i * BENCH_CHUNK_LEN;
    }
    for (size_t r = 0; r < m; r++) {
        parity_out[r] = parity_pool + r * BENCH_CHUNK_LEN;
        parity_in[r]  = parity_out[r];
    }

    fec_rs_encode(orig_ptrs, k, m, BENCH_CHUNK_LEN, parity_out);
    memcpy(work_frame, orig_frame, k * BENCH_CHUNK_LEN);

    bool ok = true;
    for (uint32_t w = 0; w < BENCH_WARMUP; w++) {
        bool present[FEC_RS_MAX_K];
        for (size_t i = 0; i < k; i++) present[i] = true;
        for (size_t l = 0; l < n_lost; l++) {
            size_t idx = lost_idx[l];
            present[idx] = false;
            memset(work_ptrs[idx], 0, BENCH_CHUNK_LEN);
        }
        int rec = fec_rs_decode(work_ptrs, present, k, m, BENCH_CHUNK_LEN, parity_in);
        if (rec != (int)n_lost) {
            ok = false;
        } else if (w == 0U) {
            for (size_t l = 0; l < n_lost; l++) {
                size_t idx = lost_idx[l];
                if (memcmp(work_ptrs[idx], orig_ptrs[idx], BENCH_CHUNK_LEN) != 0) {
                    ok = false;
                }
            }
        }
    }

    for (uint32_t it = 0; it < BENCH_ITERS; it++) {
        bool present[FEC_RS_MAX_K];
        for (size_t i = 0; i < k; i++) present[i] = true;
        for (size_t l = 0; l < n_lost; l++) {
            size_t idx = lost_idx[l];
            present[idx] = false;
            memset(work_ptrs[idx], 0, BENCH_CHUNK_LEN);
        }
        uint32_t c0 = esp_cpu_get_cycle_count();
        int rec = fec_rs_decode(work_ptrs, present, k, m, BENCH_CHUNK_LEN, parity_in);
        uint32_t c1 = esp_cpu_get_cycle_count();
        samples[it] = c1 - c0;
        if (rec != (int)n_lost) ok = false;
        s_sink ^= work_ptrs[lost_idx[0]][it % BENCH_CHUNK_LEN];
    }

    bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
    print_row(label, "SRAM", k * BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
    vTaskDelay(1);
}

static psa_status_t psa_bench_import_key(psa_key_type_t type, size_t bits,
                                        psa_key_usage_t usage, psa_algorithm_t alg,
                                        const uint8_t *key, size_t key_len,
                                        psa_key_id_t *out_key) {
    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, type);
    psa_set_key_bits(&attr, bits);
    psa_set_key_usage_flags(&attr, usage);
    psa_set_key_algorithm(&attr, alg);
    psa_status_t st = psa_import_key(&attr, key, key_len, out_key);
    psa_reset_key_attributes(&attr);
    return st;
}

static bool psa_bench_ctr(psa_key_id_t key, const uint8_t *in, size_t len,
                          uint8_t iv_seed, uint8_t *out) {
    uint8_t iv[16] = { 0 };
    iv[15] = iv_seed;
    psa_cipher_operation_t op = PSA_CIPHER_OPERATION_INIT;
    psa_status_t st = psa_cipher_encrypt_setup(&op, key, PSA_ALG_CTR);
    if (st == PSA_SUCCESS) st = psa_cipher_set_iv(&op, iv, sizeof(iv));
    size_t out_len = 0, fin_len = 0;
    if (st == PSA_SUCCESS) st = psa_cipher_update(&op, in, len, out, len, &out_len);
    if (st == PSA_SUCCESS) st = psa_cipher_finish(&op, out + out_len, len - out_len, &fin_len);
    if (st != PSA_SUCCESS) {
        psa_cipher_abort(&op);
        return false;
    }
    return (out_len + fin_len) == len;
}

static bool psa_bench_hmac(psa_key_id_t key, const uint8_t *aad, size_t aad_len,
                           const uint8_t *msg, size_t msg_len, uint8_t *tag) {
    psa_mac_operation_t op = PSA_MAC_OPERATION_INIT;
    psa_status_t st = psa_mac_sign_setup(&op, key, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    if (st == PSA_SUCCESS) st = psa_mac_update(&op, aad, aad_len);
    if (st == PSA_SUCCESS) st = psa_mac_update(&op, msg, msg_len);
    size_t tag_len = 0;
    if (st == PSA_SUCCESS) st = psa_mac_sign_finish(&op, tag, 32, &tag_len);
    if (st != PSA_SUCCESS) {
        psa_mac_abort(&op);
        return false;
    }
    return tag_len == 32U;
}

static bool psa_bench_gcm(psa_key_id_t key, uint8_t iv_seed,
                          const uint8_t *aad, size_t aad_len,
                          const uint8_t *pt, size_t pt_len,
                          uint8_t *out, size_t out_cap, size_t *out_len) {
    uint8_t iv[12] = { 0 };
    iv[11] = iv_seed;
    psa_status_t st = psa_aead_encrypt(key, PSA_ALG_GCM, iv, sizeof(iv),
                                       aad, aad_len, pt, pt_len,
                                       out, out_cap, out_len);
    return st == PSA_SUCCESS && *out_len == pt_len + 16U;
}

static void bench_crypto_suite(uint32_t cpu_mhz, uint32_t *samples) {
    static uint8_t pt[BENCH_CHUNK_LEN];
    static uint8_t ct[BENCH_CHUNK_LEN + 16U];
    static uint8_t aad[BENCH_AAD_LEN];
    static uint8_t key16[16];
    static uint8_t hmac_key[32];
    uint8_t tag[32];

    fill_deterministic(pt, sizeof(pt), 0xA1B2C3D4U);
    fill_deterministic(aad, sizeof(aad), 0x55667788U);
    fill_deterministic(key16, sizeof(key16), 0x11223344U);
    fill_deterministic(hmac_key, sizeof(hmac_key), 0x99AABBCCU);

    bool base_ok = (psa_crypto_init() == PSA_SUCCESS);
    const psa_algorithm_t hmac_alg = PSA_ALG_HMAC(PSA_ALG_SHA_256);

    /* 1. AES-128-CTR (key imported once, operation per packet) */
    {
        psa_key_id_t key_ctr = PSA_KEY_ID_NULL;
        bool ok = base_ok &&
                  (psa_bench_import_key(PSA_KEY_TYPE_AES, 128, PSA_KEY_USAGE_ENCRYPT,
                                        PSA_ALG_CTR, key16, sizeof(key16), &key_ctr) == PSA_SUCCESS);
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            uint32_t c0 = esp_cpu_get_cycle_count();
            bool r = psa_bench_ctr(key_ctr, pt, BENCH_CHUNK_LEN, (uint8_t)i, ct);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (!r) ok = false;
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= ct[i % BENCH_CHUNK_LEN];
        }
        if (key_ctr != PSA_KEY_ID_NULL) psa_destroy_key(key_ctr);
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("AES-128-CTR 1446B (PSA reuse)", "SRAM", BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
        vTaskDelay(1);
    }

    /* 2. AES-128-CTR (per-packet key import + destroy) */
    {
        bool ok = base_ok;
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            psa_key_id_t key_ctr = PSA_KEY_ID_NULL;
            uint32_t c0 = esp_cpu_get_cycle_count();
            bool r = (psa_bench_import_key(PSA_KEY_TYPE_AES, 128, PSA_KEY_USAGE_ENCRYPT,
                                           PSA_ALG_CTR, key16, sizeof(key16), &key_ctr) == PSA_SUCCESS) &&
                     psa_bench_ctr(key_ctr, pt, BENCH_CHUNK_LEN, (uint8_t)i, ct);
            if (key_ctr != PSA_KEY_ID_NULL) psa_destroy_key(key_ctr);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (!r) ok = false;
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= ct[i % BENCH_CHUNK_LEN];
        }
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("AES-128-CTR 1446B (PSA per-pkt)", "SRAM", BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
        vTaskDelay(1);
    }

    /* 3. HMAC-SHA256 (key imported once, operation per packet) */
    {
        psa_key_id_t key_hmac = PSA_KEY_ID_NULL;
        bool ok = base_ok &&
                  (psa_bench_import_key(PSA_KEY_TYPE_HMAC, 256, PSA_KEY_USAGE_SIGN_MESSAGE,
                                        hmac_alg, hmac_key, sizeof(hmac_key), &key_hmac) == PSA_SUCCESS);
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            uint32_t c0 = esp_cpu_get_cycle_count();
            bool r = psa_bench_hmac(key_hmac, aad, sizeof(aad), ct, BENCH_CHUNK_LEN, tag);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (!r) ok = false;
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= tag[i & 31U];
        }
        if (key_hmac != PSA_KEY_ID_NULL) psa_destroy_key(key_hmac);
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("HMAC-SHA256 1446B (PSA reuse)", "SRAM", BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
        vTaskDelay(1);
    }

    /* 4. AES-128-CTR + HMAC-SHA256 Encrypt-then-MAC (reused keys) */
    {
        psa_key_id_t key_ctr = PSA_KEY_ID_NULL, key_hmac = PSA_KEY_ID_NULL;
        bool ok = base_ok &&
                  (psa_bench_import_key(PSA_KEY_TYPE_AES, 128, PSA_KEY_USAGE_ENCRYPT,
                                        PSA_ALG_CTR, key16, sizeof(key16), &key_ctr) == PSA_SUCCESS) &&
                  (psa_bench_import_key(PSA_KEY_TYPE_HMAC, 256, PSA_KEY_USAGE_SIGN_MESSAGE,
                                        hmac_alg, hmac_key, sizeof(hmac_key), &key_hmac) == PSA_SUCCESS);
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            uint32_t c0 = esp_cpu_get_cycle_count();
            bool r = psa_bench_ctr(key_ctr, pt, BENCH_CHUNK_LEN, (uint8_t)i, ct) &&
                     psa_bench_hmac(key_hmac, aad, sizeof(aad), ct, BENCH_CHUNK_LEN, tag);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (!r) ok = false;
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= tag[i & 31U];
        }
        if (key_ctr != PSA_KEY_ID_NULL) psa_destroy_key(key_ctr);
        if (key_hmac != PSA_KEY_ID_NULL) psa_destroy_key(key_hmac);
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("AES-CTR+HMAC-SHA256 1446B (reuse)", "SRAM", BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
        vTaskDelay(1);
    }

    /* 5. AES-128-CTR + HMAC-SHA256 Encrypt-then-MAC (per-packet keys) */
    {
        bool ok = base_ok;
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            psa_key_id_t key_ctr = PSA_KEY_ID_NULL, key_hmac = PSA_KEY_ID_NULL;
            uint32_t c0 = esp_cpu_get_cycle_count();
            bool r = (psa_bench_import_key(PSA_KEY_TYPE_AES, 128, PSA_KEY_USAGE_ENCRYPT,
                                           PSA_ALG_CTR, key16, sizeof(key16), &key_ctr) == PSA_SUCCESS) &&
                     (psa_bench_import_key(PSA_KEY_TYPE_HMAC, 256, PSA_KEY_USAGE_SIGN_MESSAGE,
                                           hmac_alg, hmac_key, sizeof(hmac_key), &key_hmac) == PSA_SUCCESS) &&
                     psa_bench_ctr(key_ctr, pt, BENCH_CHUNK_LEN, (uint8_t)i, ct) &&
                     psa_bench_hmac(key_hmac, aad, sizeof(aad), ct, BENCH_CHUNK_LEN, tag);
            if (key_ctr != PSA_KEY_ID_NULL) psa_destroy_key(key_ctr);
            if (key_hmac != PSA_KEY_ID_NULL) psa_destroy_key(key_hmac);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (!r) ok = false;
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= tag[i & 31U];
        }
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("AES-CTR+HMAC-SHA256 1446B (pkt)", "SRAM", BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
        vTaskDelay(1);
    }

    /* 6. AES-128-GCM (key imported once, one-shot AEAD per packet) */
    {
        psa_key_id_t key_gcm = PSA_KEY_ID_NULL;
        bool ok = base_ok &&
                  (psa_bench_import_key(PSA_KEY_TYPE_AES, 128, PSA_KEY_USAGE_ENCRYPT,
                                        PSA_ALG_GCM, key16, sizeof(key16), &key_gcm) == PSA_SUCCESS);
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            size_t out_len = 0;
            uint32_t c0 = esp_cpu_get_cycle_count();
            bool r = psa_bench_gcm(key_gcm, (uint8_t)i, aad, sizeof(aad),
                                   pt, BENCH_CHUNK_LEN, ct, sizeof(ct), &out_len);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (!r) ok = false;
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= ct[BENCH_CHUNK_LEN + (i & 15U)];
        }
        if (key_gcm != PSA_KEY_ID_NULL) psa_destroy_key(key_gcm);
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("AES-128-GCM 1446B (PSA reuse)", "SRAM", BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
        vTaskDelay(1);
    }

    /* 7. AES-128-GCM (per-packet key import + destroy) */
    {
        bool ok = base_ok;
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            psa_key_id_t key_gcm = PSA_KEY_ID_NULL;
            size_t out_len = 0;
            uint32_t c0 = esp_cpu_get_cycle_count();
            bool r = (psa_bench_import_key(PSA_KEY_TYPE_AES, 128, PSA_KEY_USAGE_ENCRYPT,
                                           PSA_ALG_GCM, key16, sizeof(key16), &key_gcm) == PSA_SUCCESS) &&
                     psa_bench_gcm(key_gcm, (uint8_t)i, aad, sizeof(aad),
                                   pt, BENCH_CHUNK_LEN, ct, sizeof(ct), &out_len);
            if (key_gcm != PSA_KEY_ID_NULL) psa_destroy_key(key_gcm);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (!r) ok = false;
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= ct[BENCH_CHUNK_LEN + (i & 15U)];
        }
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("AES-128-GCM 1446B (PSA per-pkt)", "SRAM", BENCH_CHUNK_LEN, &st, ok ? "OK" : "FAIL");
        vTaskDelay(1);
    }

    /* 8. Pure-C mega_hmac_sha256 baseline (mega_auth.c) */
    {
        for (uint32_t i = 0; i < BENCH_WARMUP + BENCH_ITERS; i++) {
            uint32_t c0 = esp_cpu_get_cycle_count();
            mega_hmac_sha256(hmac_key, sizeof(hmac_key), ct, BENCH_CHUNK_LEN, tag);
            uint32_t c1 = esp_cpu_get_cycle_count();
            if (i >= BENCH_WARMUP) samples[i - BENCH_WARMUP] = c1 - c0;
            s_sink ^= tag[i & 31U];
        }
        bench_stat_t st = summarize_samples(samples, BENCH_ITERS, cpu_mhz);
        print_row("SW mega_hmac_sha256 1446B (C)", "SRAM", BENCH_CHUNK_LEN, &st, "OK");
        vTaskDelay(1);
    }
}

#define ST_CANARY_LEN  16U
#define ST_CANARY_PRE  0xA5U
#define ST_CANARY_POST 0x5AU
#define ST_MAX_LEN     1456U

static bool st_check_canaries(const uint8_t *base, size_t len) {
    for (size_t i = 0; i < ST_CANARY_LEN; i++) {
        if (base[i] != ST_CANARY_PRE) return false;
        if (base[ST_CANARY_LEN + len + i] != ST_CANARY_POST) return false;
    }
    return true;
}

static bool run_vec_self_test(uint32_t cpu_mhz) {
    const size_t buf_cap = 32U + ST_CANARY_LEN * 2U + ST_MAX_LEN;
    uint8_t *dst_raw = heap_caps_malloc(buf_cap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *ref_raw = heap_caps_malloc(buf_cap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *src_raw = heap_caps_malloc(buf_cap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!dst_raw || !ref_raw || !src_raw) {
        printf("  SelfTest: FAIL (alloc)\n");
        free(dst_raw);
        free(ref_raw);
        free(src_raw);
        return false;
    }

    uint32_t c0 = esp_cpu_get_cycle_count();
    uint32_t cases = 0;
    bool ok = true;

    /* 1. Exhaustive 0..255 coeff check at unaligned dst_off=3, src_off=6, len=65 */
    for (unsigned c = 0; c < 256U && ok; c++) {
        const size_t len = 65U;
        uint8_t *d_base = dst_raw + 3U;
        uint8_t *d      = d_base + ST_CANARY_LEN;
        uint8_t *r      = ref_raw + 3U + ST_CANARY_LEN;
        uint8_t *s      = src_raw + 6U + ST_CANARY_LEN;

        memset(d_base, ST_CANARY_PRE, ST_CANARY_LEN);
        memset(d + len, ST_CANARY_POST, ST_CANARY_LEN);
        fill_deterministic(d, len, 0x1000U + c);
        memcpy(r, d, len);
        fill_deterministic(s, len, 0x2000U + c);

        mega_vec_gf256_mul_acc(d, s, (uint8_t)c, len);
        mega_vec_gf256_mul_acc_ref(r, s, (uint8_t)c, len);
        if (!st_check_canaries(d_base, len) || memcmp(d, r, len) != 0) {
            printf("  SelfTest: FAIL (gf256 all-coeff c=0x%02x)\n", c);
            ok = false;
        }
        cases++;
    }

    /* 2. Boundary lengths x unaligned offsets for xor_acc and gf256_mul_acc */
    const size_t lens[] = { 0U, 1U, 2U, 3U, 15U, 16U, 17U, 31U, 32U, 33U,
                            47U, 48U, 49U, 63U, 64U, 65U, 1446U, 1456U };
    const size_t offs[] = { 0U, 1U, 6U, 15U };
    const uint8_t test_coeffs[] = { 0x01U, 0x02U, 0x03U, 0x80U, 0x8EU, 0xFFU };

    for (size_t li = 0; li < sizeof(lens) / sizeof(lens[0]) && ok; li++) {
        size_t len = lens[li];
        for (size_t di = 0; di < sizeof(offs) / sizeof(offs[0]) && ok; di++) {
            for (size_t si = 0; si < sizeof(offs) / sizeof(offs[0]) && ok; si++) {
                size_t doff = offs[di];
                size_t soff = offs[si];
                uint8_t *d_base = dst_raw + doff;
                uint8_t *d      = d_base + ST_CANARY_LEN;
                uint8_t *r      = ref_raw + doff + ST_CANARY_LEN;
                uint8_t *s      = src_raw + soff + ST_CANARY_LEN;

                /* xor_acc */
                memset(d_base, ST_CANARY_PRE, ST_CANARY_LEN);
                memset(d + len, ST_CANARY_POST, ST_CANARY_LEN);
                fill_deterministic(d, len, (uint32_t)(0x3000U + li * 31U + di * 7U + si));
                memcpy(r, d, len);
                fill_deterministic(s, len, (uint32_t)(0x4000U + li * 19U + di * 5U + si));

                mega_vec_xor_acc(d, s, len);
                mega_vec_xor_acc_ref(r, s, len);
                if (!st_check_canaries(d_base, len) || (len > 0U && memcmp(d, r, len) != 0)) {
                    printf("  SelfTest: FAIL (xor len=%u doff=%u soff=%u)\n",
                           (unsigned)len, (unsigned)doff, (unsigned)soff);
                    ok = false;
                    break;
                }
                cases++;

                /* gf256_mul_acc */
                uint8_t coeff = test_coeffs[(li + di + si) % (sizeof(test_coeffs) / sizeof(test_coeffs[0]))];
                memset(d_base, ST_CANARY_PRE, ST_CANARY_LEN);
                memset(d + len, ST_CANARY_POST, ST_CANARY_LEN);
                fill_deterministic(d, len, (uint32_t)(0x5000U + li * 23U + di * 11U + si));
                memcpy(r, d, len);
                fill_deterministic(s, len, (uint32_t)(0x6000U + li * 17U + di * 13U + si));

                mega_vec_gf256_mul_acc(d, s, coeff, len);
                mega_vec_gf256_mul_acc_ref(r, s, coeff, len);
                if (!st_check_canaries(d_base, len) || (len > 0U && memcmp(d, r, len) != 0)) {
                    printf("  SelfTest: FAIL (gf256 len=%u doff=%u soff=%u c=0x%02x)\n",
                           (unsigned)len, (unsigned)doff, (unsigned)soff, (unsigned)coeff);
                    ok = false;
                    break;
                }
                cases++;
            }
        }
    }

    /* 3. Multi-parity accumulation (mixed coeff=1, 0, NULL dst, >1) */
    if (ok) {
        const size_t mlens[] = { 0U, 17U, 65U, 1446U };
        const size_t mcap = 32U + ST_CANARY_LEN * 2U + 1446U;
        uint8_t *m_dst[3] = {
            heap_caps_malloc(mcap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
            heap_caps_malloc(mcap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
            heap_caps_malloc(mcap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        };
        uint8_t *m_ref[3] = {
            heap_caps_malloc(mcap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
            heap_caps_malloc(mcap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
            heap_caps_malloc(mcap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        };
        if (m_dst[0] && m_dst[1] && m_dst[2] && m_ref[0] && m_ref[1] && m_ref[2]) {
            const uint8_t coeffs[4] = { 0x01U, 0x00U, 0x8EU, 0xFFU };
            for (size_t li = 0; li < sizeof(mlens) / sizeof(mlens[0]) && ok; li++) {
                size_t len = mlens[li];
                uint8_t *s = src_raw + 6U + ST_CANARY_LEN;
                fill_deterministic(s, len, 0x7000U + (uint32_t)li);
                uint8_t *dsts[4];
                uint8_t *refs[4];
                uint8_t *bases[3];
                const size_t doffs[3] = { 0U, 5U, 13U };
                for (int k = 0; k < 3; k++) {
                    bases[k] = m_dst[k] + doffs[k];
                    uint8_t *dp = bases[k] + ST_CANARY_LEN;
                    uint8_t *rp = m_ref[k] + doffs[k] + ST_CANARY_LEN;
                    memset(bases[k], ST_CANARY_PRE, ST_CANARY_LEN);
                    memset(dp + len, ST_CANARY_POST, ST_CANARY_LEN);
                    fill_deterministic(dp, len, 0x8000U + (uint32_t)(li * 10U + (size_t)k));
                    memcpy(rp, dp, len);
                }
                dsts[0] = bases[0] + ST_CANARY_LEN;
                dsts[1] = NULL;
                dsts[2] = bases[1] + ST_CANARY_LEN;
                dsts[3] = bases[2] + ST_CANARY_LEN;
                refs[0] = m_ref[0] + doffs[0] + ST_CANARY_LEN;
                refs[1] = NULL;
                refs[2] = m_ref[1] + doffs[1] + ST_CANARY_LEN;
                refs[3] = m_ref[2] + doffs[2] + ST_CANARY_LEN;

                mega_vec_gf256_mul_acc_multi(dsts, coeffs, 4U, s, len);
                mega_vec_gf256_mul_acc_multi_ref(refs, coeffs, 4U, s, len);

                for (int k = 0; k < 3; k++) {
                    uint8_t *dp = bases[k] + ST_CANARY_LEN;
                    uint8_t *rp = m_ref[k] + doffs[k] + ST_CANARY_LEN;
                    if (!st_check_canaries(bases[k], len) || (len > 0U && memcmp(dp, rp, len) != 0)) {
                        printf("  SelfTest: FAIL (multi len=%u lane=%d)\n", (unsigned)len, k);
                        ok = false;
                        break;
                    }
                }
                cases++;
            }
        } else {
            printf("  SelfTest: FAIL (multi alloc)\n");
            ok = false;
        }

            /* Also test same-alignment 2-way (direct aligned/unaligned src) with differing MSB (0x02 vs 0x80) */
            const uint8_t coeffs_same[2] = { 0x02U, 0x80U };
            const size_t  soffs_same[2]  = { 0U, 6U };
            const size_t  lens_same[3]   = { 48U, 64U, 304U }; /* exercises even/odd n16 and >256B */
            for (int si = 0; si < 2 && ok; si++) {
                for (int li = 0; li < 3 && ok; li++) {
                    size_t len = lens_same[li];
                    uint8_t *s_ptr = src_raw + soffs_same[si] + ST_CANARY_LEN;
                    fill_deterministic(s_ptr, len, 0x7700U + (uint32_t)(si * 10 + li));
                    uint8_t *b0 = m_dst[0] + 6U, *b1 = m_dst[1] + 6U;
                    uint8_t *d0 = b0 + ST_CANARY_LEN, *d1 = b1 + ST_CANARY_LEN;
                    uint8_t *r0 = m_ref[0] + 6U + ST_CANARY_LEN, *r1 = m_ref[1] + 6U + ST_CANARY_LEN;
                    memset(b0, ST_CANARY_PRE, ST_CANARY_LEN); memset(d0 + len, ST_CANARY_POST, ST_CANARY_LEN);
                    memset(b1, ST_CANARY_PRE, ST_CANARY_LEN); memset(d1 + len, ST_CANARY_POST, ST_CANARY_LEN);
                    fill_deterministic(d0, len, 0x8800U + (uint32_t)li); memcpy(r0, d0, len);
                    fill_deterministic(d1, len, 0x8900U + (uint32_t)li); memcpy(r1, d1, len);
                    uint8_t *ds[2] = { d0, d1 };
                    uint8_t *rs[2] = { r0, r1 };
                    mega_vec_gf256_mul_acc_multi(ds, coeffs_same, 2U, s_ptr, len);
                    mega_vec_gf256_mul_acc_multi_ref(rs, coeffs_same, 2U, s_ptr, len);
                    if (!st_check_canaries(b0, len) || !st_check_canaries(b1, len) ||
                        memcmp(d0, r0, len) != 0 || memcmp(d1, r1, len) != 0) {
                        printf("  SelfTest: FAIL (multi same-align si=%d len=%u)\n", si, (unsigned)len);
                        ok = false;
                    }
                    cases++;
                }
            }

        for (int k = 0; k < 3; k++) {
            free(m_dst[k]);
            free(m_ref[k]);
        }
    }


    /* 4. Exhaustive RS(8,4) multi-loss decode self-test (all e=2,3,4 patterns: 28+56+70=154 + non-P0) */
    if (ok) {
        const size_t fk = 8U, fm = 4U, flen = 65U;
        uint8_t *forig_raw = heap_caps_malloc(fk * flen + 32U, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        uint8_t *fwork_raw = heap_caps_malloc(fk * flen + 32U, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        uint8_t *fpar_raw  = heap_caps_malloc(fm * flen + 32U, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (forig_raw && fwork_raw && fpar_raw) {
            uint8_t *forig = forig_raw + 3U;
            uint8_t *fwork = fwork_raw + 5U;
            uint8_t *fpar  = fpar_raw + 7U;
            fill_deterministic(forig, fk * flen, 0x9001U);

            const uint8_t *enc_ptrs[FEC_RS_MAX_K];
            uint8_t *dec_ptrs[FEC_RS_MAX_K];
            uint8_t *par_out[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
            const uint8_t *par_in[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
            for (size_t j = 0; j < fk; j++) {
                enc_ptrs[j] = forig + j * flen;
                dec_ptrs[j] = fwork + j * flen;
            }
            for (size_t r = 0; r < fm; r++) {
                par_out[r] = fpar + r * flen;
                par_in[r]  = par_out[r];
            }
            fec_rs_encode(enc_ptrs, fk, fm, flen, par_out);

            bool present[FEC_RS_MAX_K];
            const uint8_t *par_no_p0[FEC_RS_MAX_M] = { NULL, par_in[1], par_in[2], par_in[3] };

            /* e = 2: all C(8,2) = 28 patterns (with P0-lost when a == 0) */
            for (size_t a = 0; a < fk && ok; a++) {
                for (size_t b = a + 1U; b < fk && ok; b++) {
                    memcpy(fwork, forig, fk * flen);
                    for (size_t j = 0; j < fk; j++) present[j] = true;
                    present[a] = present[b] = false;
                    memset(dec_ptrs[a], 0x11, flen);
                    memset(dec_ptrs[b], 0x22, flen);
                    int rec = fec_rs_decode(dec_ptrs, present, fk, fm, flen, (a == 0U) ? par_no_p0 : par_in);
                    if (rec != 2 || !present[a] || !present[b] || memcmp(fwork, forig, fk * flen) != 0) {
                        printf("  SelfTest: FAIL (RS(8,4) e=2 %u,%u)\n", (unsigned)a, (unsigned)b);
                        ok = false;
                    }
                    cases++;
                }
            }
            /* e = 3: all C(8,3) = 56 patterns (with P0-lost when a == 0) */
            for (size_t a = 0; a < fk && ok; a++) {
                for (size_t b = a + 1U; b < fk && ok; b++) {
                    for (size_t c = b + 1U; c < fk && ok; c++) {
                        memcpy(fwork, forig, fk * flen);
                        for (size_t j = 0; j < fk; j++) present[j] = true;
                        present[a] = present[b] = present[c] = false;
                        memset(dec_ptrs[a], 0x33, flen);
                        memset(dec_ptrs[b], 0x44, flen);
                        memset(dec_ptrs[c], 0x55, flen);
                        int rec = fec_rs_decode(dec_ptrs, present, fk, fm, flen, (a == 0U) ? par_no_p0 : par_in);
                        if (rec != 3 || !present[a] || !present[b] || !present[c] ||
                            memcmp(fwork, forig, fk * flen) != 0) {
                            printf("  SelfTest: FAIL (RS(8,4) e=3 %u,%u,%u)\n",
                                   (unsigned)a, (unsigned)b, (unsigned)c);
                            ok = false;
                        }
                        cases++;
                    }
                }
            }
            /* e = 4: all C(8,4) = 70 patterns */
            for (size_t a = 0; a < fk && ok; a++) {
                for (size_t b = a + 1U; b < fk && ok; b++) {
                    for (size_t c = b + 1U; c < fk && ok; c++) {
                        for (size_t d = c + 1U; d < fk && ok; d++) {
                            memcpy(fwork, forig, fk * flen);
                            for (size_t j = 0; j < fk; j++) present[j] = true;
                            present[a] = present[b] = present[c] = present[d] = false;
                            memset(dec_ptrs[a], 0x66, flen);
                            memset(dec_ptrs[b], 0x77, flen);
                            memset(dec_ptrs[c], 0x88, flen);
                            memset(dec_ptrs[d], 0x99, flen);
                            int rec = fec_rs_decode(dec_ptrs, present, fk, fm, flen, par_in);
                            if (rec != 4 || !present[a] || !present[b] || !present[c] || !present[d] ||
                                memcmp(fwork, forig, fk * flen) != 0) {
                                printf("  SelfTest: FAIL (RS(8,4) e=4 %u,%u,%u,%u)\n",
                                       (unsigned)a, (unsigned)b, (unsigned)c, (unsigned)d);
                                ok = false;
                            }
                            cases++;
                        }
                    }
                }
            }
        } else {
            printf("  SelfTest: FAIL (RS(8,4) alloc)\n");
            ok = false;
        }
        free(forig_raw);
        free(fwork_raw);
        free(fpar_raw);
    }

    uint32_t cyc = esp_cpu_get_cycle_count() - c0;
    double ms = (cpu_mhz > 0U) ? ((double)cyc / ((double)cpu_mhz * 1000.0)) : 0.0;
    if (ok) {
        printf("  SelfTest: PASS (backend=%s, cases=%" PRIu32 ", %.2f ms)\n",
               mega_vec_backend_name(), cases, ms);
    }

    free(dst_raw);
    free(ref_raw);
    free(src_raw);
    return ok;
}

static void run_all_benchmarks(void) {
    esp_chip_info_t ci;
    esp_chip_info(&ci);
    uint32_t cpu_mhz = esp_rom_get_cpu_ticks_per_us();
    size_t psram_bytes = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);

    printf("\n==============================================================================================================\n");
    printf("espnow-mega Step 0 Microbenchmark\n");
    printf("  Chip=%s rev=%d cores=%d | CPU=%" PRIu32 " MHz | PSRAM=%u KB | Chunk=%u B | Warmup=%u Iters=%u\n",
           chip_model_name(ci.model), ci.revision, ci.cores,
           cpu_mhz, (unsigned)(psram_bytes / 1024U),
           (unsigned)BENCH_CHUNK_LEN, (unsigned)BENCH_WARMUP, (unsigned)BENCH_ITERS);
    printf("  Config: Vec=%s HW_AES=%d HW_SHA=%d GCM_C=%d OPT_PERF=%d SPIRAM=%d\n",
           mega_vec_backend_name(),
#ifdef CONFIG_MBEDTLS_HARDWARE_AES
           1,
#else
           0,
#endif
#ifdef CONFIG_MBEDTLS_HARDWARE_SHA
           1,
#else
           0,
#endif
#ifdef CONFIG_MBEDTLS_GCM_C
           1,
#else
           0,
#endif
#ifdef CONFIG_COMPILER_OPTIMIZATION_PERF
           1,
#else
           0,
#endif
#ifdef CONFIG_SPIRAM
           1
#else
           0
#endif
    );
    if (!run_vec_self_test(cpu_mhz)) {
        printf("ABORT: mega_vec differential self-test FAILED; skipping benchmark.\n");
        fflush(stdout);
        return;
    }
    printf("==============================================================================================================\n");
    printf("| %-34s | %-5s | %9s | %7s | %9s | %7s | %7s | %6s | %-4s |\n",
           "Benchmark", "Mem", "Min cyc", "Min us", "Med cyc", "Med us", "p95 us", "Mbps", "Stat");
    printf("|------------------------------------|-------|-----------|---------|-----------|---------|---------|--------|------|\n");

    size_t frame_bytes  = 12U * BENCH_CHUNK_LEN;
    size_t parity_bytes = FEC_RS_MAX_M * BENCH_CHUNK_LEN;

    uint8_t *sram_frame  = heap_caps_malloc(frame_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *sram_work   = heap_caps_malloc(frame_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *sram_parity = heap_caps_malloc(parity_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t *samples    = heap_caps_malloc(BENCH_ITERS * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

    if (!sram_frame || !sram_work || !sram_parity || !samples) {
        printf("ERROR: SRAM allocation failed\n");
        free(sram_frame);
        free(sram_work);
        free(sram_parity);
        free(samples);
        return;
    }

    fill_deterministic(sram_frame, frame_bytes, 0xCAFEBABEU);

    /* FEC Encode (SRAM) */
    bench_fec_encode_case("fec_rs_encode RS(12,1) 1446B", "SRAM", sram_frame, sram_parity, 12U, 1U, cpu_mhz, samples);
    bench_fec_encode_case("fec_rs_encode RS(10,2) 1446B", "SRAM", sram_frame, sram_parity, 10U, 2U, cpu_mhz, samples);
    bench_fec_encode_case("fec_rs_encode RS(8,4)  1446B", "SRAM", sram_frame, sram_parity,  8U, 4U, cpu_mhz, samples);

    /* FEC Encode (PSRAM input -> SRAM parity, matching espnow-live-video S3 TX) */
    if (psram_bytes >= frame_bytes) {
        uint8_t *psram_frame = heap_caps_malloc(frame_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (psram_frame) {
            memcpy(psram_frame, sram_frame, frame_bytes);
            bench_fec_encode_case("fec_rs_encode RS(12,1) 1446B", "PSRAM", psram_frame, sram_parity, 12U, 1U, cpu_mhz, samples);
            bench_fec_encode_case("fec_rs_encode RS(10,2) 1446B", "PSRAM", psram_frame, sram_parity, 10U, 2U, cpu_mhz, samples);
            bench_fec_encode_case("fec_rs_encode RS(8,4)  1446B", "PSRAM", psram_frame, sram_parity,  8U, 4U, cpu_mhz, samples);
            free(psram_frame);
        } else {
            printf("| %-34s | %-5s | %9s | %7s | %9s | %7s | %7s | %6s | %-4s |\n",
                   "fec_rs_encode (PSRAM alloc fail)", "PSRAM", "-", "-", "-", "-", "-", "-", "SKIP");
        }
    } else {
        printf("| %-34s | %-5s | %9s | %7s | %9s | %7s | %7s | %6s | %-4s |\n",
               "fec_rs_encode RS(*,*) PSRAM", "PSRAM", "-", "-", "-", "-", "-", "-", "N/A");
    }

    /* FEC Decode (SRAM) */
    const size_t loss1[1] = { 3U };
    const size_t loss2[2] = { 2U, 7U };
    const size_t loss4[4] = { 0U, 2U, 4U, 7U };
    bench_fec_decode_case("fec_rs_decode RS(12,1) 1-loss", sram_frame, sram_work, sram_parity, 12U, 1U, loss1, 1U, cpu_mhz, samples);
    bench_fec_decode_case("fec_rs_decode RS(10,2) 1-loss", sram_frame, sram_work, sram_parity, 10U, 2U, loss1, 1U, cpu_mhz, samples);
    bench_fec_decode_case("fec_rs_decode RS(10,2) 2-loss", sram_frame, sram_work, sram_parity, 10U, 2U, loss2, 2U, cpu_mhz, samples);
    bench_fec_decode_case("fec_rs_decode RS(8,4)  1-loss", sram_frame, sram_work, sram_parity,  8U, 4U, loss1, 1U, cpu_mhz, samples);
    bench_fec_decode_case("fec_rs_decode RS(8,4)  2-loss", sram_frame, sram_work, sram_parity,  8U, 4U, loss2, 2U, cpu_mhz, samples);
    bench_fec_decode_case("fec_rs_decode RS(8,4)  4-loss", sram_frame, sram_work, sram_parity,  8U, 4U, loss4, 4U, cpu_mhz, samples);

    /* Crypto (1446 B) */
    bench_crypto_suite(cpu_mhz, samples);

    printf("==============================================================================================================\n");
    printf("BENCH_DONE sink=0x%02x (send 'r' + Enter to re-run)\n\n", (unsigned)s_sink);
    fflush(stdout);

    free(sram_frame);
    free(sram_work);
    free(sram_parity);
    free(samples);
}

void app_main(void) {
    /* Allow USB-Serial/JTAG host capture to attach cleanly after reset */
    vTaskDelay(pdMS_TO_TICKS(2500));
    run_all_benchmarks();

    for (;;) {
        int ch = getchar();
        if (ch == 'r' || ch == 'R') {
            run_all_benchmarks();
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
