// SPDX-License-Identifier: Apache-2.0
#include "ota_mgr.h"

#ifdef ESP_PLATFORM

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_idf_version.h"
#if ESP_IDF_VERSION_MAJOR >= 6
#include "esp_efuse.h"
#define OTA_FLASH_ENCRYPTION_ENABLED() esp_efuse_is_flash_encryption_enabled()
#else
#include "esp_flash_encrypt.h"
#define OTA_FLASH_ENCRYPTION_ENABLED() esp_flash_encryption_enabled()
#endif
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_app_format.h"
#include "esp_wifi.h"
#include "espnow_mega_send.h"
#include "psa/crypto.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define OTA_TX_RTO_US         250000LL /* 250 ms per-chunk RTO (covers 4 KB flash erase + RF RTT) */
#define OTA_TX_NACK_GAP_US    15000LL  /* 15 ms min gap between NACK-triggered retransmits */
#define OTA_TX_MAX_RETRIES    12U      /* Max retries per chunk before aborting */
#define OTA_ERASE_BLOCK_SZ    65536U   /* 64 KB SPI NOR block erase (0xD8) */
#define OTA_POST_OTA_PREERASE (1024U * 1024U) /* Pre-erase first 1 MB of inactive slot once after OTA confirm */

static const char *TAG = "ota_mgr";
static bool s_boot_confirmed = false;
static bool s_preerase_enabled = true;
static mega_auth_state_t s_ota_auth = {0};
static espnow_ota_data_pkt_t s_tx_pkt;
static uint8_t __attribute__((aligned(4))) s_rx_wbuf[ESPNOW_OTA_WRITE_BUF_SZ];
static uint8_t __attribute__((aligned(4))) s_sha_buf[4096];
static portMUX_TYPE s_tx_ack_mux = portMUX_INITIALIZER_UNLOCKED;

void ota_mgr_set_auth(const mega_auth_state_t *auth) {
    if (auth && auth->enabled) {
        s_ota_auth = *auth;
    } else {
        mega_auth_init(&s_ota_auth);
    }
}

bool ota_mgr_auth_enabled(void) {
    return s_ota_auth.enabled;
}

static uint64_t ota_next_session_nonce(void) {
    uint64_t n = 0U;
    uint32_t r0 = esp_random();
    uint32_t r1 = esp_random();
    n = ((uint64_t)r1 << 32) | (uint64_t)r0;
    if (n == 0U) n = mega_auth_next_nonce(&s_ota_auth);
    return n;
}

size_t ota_mgr_sign_ack_nonce(uint64_t nonce, const espnow_ota_ack_pkt_t *ack,
                              uint8_t *out_buf, size_t out_cap) {
    if (!ack || !out_buf || out_cap < sizeof(*ack)) return 0U;
    memcpy(out_buf, ack, sizeof(*ack));
    if (s_ota_auth.enabled && nonce != 0U) {
        size_t signed_len = espnow_ota_auth_append(
            s_ota_auth.psk, "OTA1-ACK", out_buf, sizeof(*ack), out_cap, nonce);
        if (signed_len > 0U) return signed_len;
    }
    return sizeof(*ack);
}

static uint16_t detect_local_chip_id(void) {
#ifdef CONFIG_IDF_FIRMWARE_CHIP_ID
    /* Matches esp_image_header_t.chip_id (bytes 12..13): e.g. 0x0009=S3, 0x000D=C6 */
    return (uint16_t)CONFIG_IDF_FIRMWARE_CHIP_ID;
#else
    return 0U;
#endif
}

void ota_mgr_init_boot_health(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK) {
        ESP_LOGI(TAG, "Running partition '%s' (0x%lx, %lu KB), ota_state=%d",
                 running->label, (unsigned long)running->address,
                 (unsigned long)(running->size / 1024U), (int)state);
        if (state == ESP_OTA_IMG_PENDING_VERIFY) {
            ESP_LOGW(TAG, "OTA image pending health verification; will confirm after link check");
        }
    }
}

static bool ota_part_range_is_erased(const esp_partition_t *part, uint32_t off, uint32_t len) {
    uint32_t rem = len;
    uint32_t cur = off;
    while (rem > 0U) {
        size_t n = (rem > sizeof(s_sha_buf)) ? sizeof(s_sha_buf) : (size_t)rem;
        if (esp_partition_read(part, cur, s_sha_buf, n) != ESP_OK) {
            return false;
        }
        const uint32_t *w = (const uint32_t *)s_sha_buf;
        size_t nw = n / sizeof(uint32_t);
        for (size_t i = 0U; i < nw; i++) {
            if (w[i] != 0xFFFFFFFFU) {
                return false;
            }
        }
        for (size_t i = nw * sizeof(uint32_t); i < n; i++) {
            if (s_sha_buf[i] != 0xFFU) {
                return false;
            }
        }
        cur += (uint32_t)n;
        rem -= (uint32_t)n;
    }
    return true;
}

static esp_err_t ota_smart_erase_range(const esp_partition_t *part, uint32_t size,
                                       uint32_t *erased_blocks_out, uint32_t *skipped_blocks_out) {
    if (erased_blocks_out) *erased_blocks_out = 0U;
    if (skipped_blocks_out) *skipped_blocks_out = 0U;
    if (!part || size == 0U || size > part->size) {
        return ESP_ERR_INVALID_ARG;
    }
    uint32_t total = (size + OTA_ERASE_BLOCK_SZ - 1U) & ~(OTA_ERASE_BLOCK_SZ - 1U);
    if (total > part->size) {
        total = (size + part->erase_size - 1U) & ~(part->erase_size - 1U);
    }
    if (total > part->size) {
        return ESP_ERR_INVALID_SIZE;
    }
    uint32_t erased = 0U, skipped = 0U;
    for (uint32_t off = 0U; off < total; off += OTA_ERASE_BLOCK_SZ) {
        uint32_t blk = ((off + OTA_ERASE_BLOCK_SZ) <= total) ? OTA_ERASE_BLOCK_SZ : (total - off);
        if (ota_part_range_is_erased(part, off, blk)) {
            skipped++;
            continue;
        }
        esp_err_t err = esp_partition_erase_range(part, off, blk);
        if (err != ESP_OK) {
            return err;
        }
        erased++;
    }
    if (erased_blocks_out) *erased_blocks_out = erased;
    if (skipped_blocks_out) *skipped_blocks_out = skipped;
    return ESP_OK;
}

esp_err_t ota_mgr_preerase_inactive(uint32_t max_bytes, uint32_t *erased_blocks_out, uint32_t *skipped_blocks_out) {
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    if (!next) return ESP_ERR_NOT_FOUND;
    uint32_t sz = (max_bytes == 0U || max_bytes > next->size) ? next->size : max_bytes;
    int64_t t0 = esp_timer_get_time();
    uint32_t erased = 0U, skipped = 0U;
    esp_err_t err = ota_smart_erase_range(next, sz, &erased, &skipped);
    int64_t ms = (esp_timer_get_time() - t0) / 1000LL;
    if (erased_blocks_out) *erased_blocks_out = erased;
    if (skipped_blocks_out) *skipped_blocks_out = skipped;
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Inactive slot '%s' pre-erased (%lu KB): erased=%lu skipped=%lu blocks (%lldms)",
                 next->label, (unsigned long)(sz / 1024U),
                 (unsigned long)erased, (unsigned long)skipped, (long long)ms);
    }
    return err;
}

void ota_mgr_set_preerase_enabled(bool enabled) {
    s_preerase_enabled = enabled;
}

esp_err_t ota_mgr_confirm_boot_health(void) {
    if (s_boot_confirmed) return ESP_OK;
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        if (err == ESP_OK) {
            s_boot_confirmed = true;
            ESP_LOGI(TAG, "OTA boot health verified -> marked '%s' VALID (rollback cancelled)", running->label);
            if (s_preerase_enabled && !OTA_FLASH_ENCRYPTION_ENABLED()) {
                /* One-time post-OTA pre-erase of superseded inactive slot so next OTA skips ~2.4s erase */
                (void)ota_mgr_preerase_inactive(OTA_POST_OTA_PREERASE, NULL, NULL);
            }
        } else {
            ESP_LOGE(TAG, "Failed to mark OTA valid: %s", esp_err_to_name(err));
        }
        return err;
    }
    s_boot_confirmed = true;
    return ESP_OK;
}

esp_err_t ota_mgr_rollback_now(void) {
    esp_err_t err = esp_ota_mark_app_invalid_rollback_and_reboot();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Rollback failed (no valid fallback slot?): %s", esp_err_to_name(err));
    }
    return err;
}

void ota_mgr_format_partition_status(char *out, size_t out_len) {
    if (!out || out_len == 0U) return;
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    if (running) esp_ota_get_state_partition(running, &st);
    snprintf(out, out_len, "OTA slots: running=%s (%lu KB, state=%d) | next_target=%s (%lu KB)",
             running ? running->label : "none",
             running ? (unsigned long)(running->size / 1024U) : 0U, (int)st,
             next ? next->label : "none",
             next ? (unsigned long)(next->size / 1024U) : 0U);
}

void ota_mgr_log_partition_status(const char *tag) {
    char buf[160];
    ota_mgr_format_partition_status(buf, sizeof(buf));
    ESP_LOGI(tag ? tag : TAG, "%s", buf);
}

void ota_mgr_rx_abort(ota_mgr_rx_state_t *st) {
    if (!st) return;
    if (st->active && !st->direct_write) {
        esp_ota_abort(st->handle);
    }
    memset(st, 0, sizeof(*st));
}

static void abort_rx(ota_mgr_rx_state_t *st, espnow_ota_ack_pkt_t *ack, espnow_ota_err_t err, uint32_t seq) {
    if (st->active && !st->direct_write) {
        esp_ota_abort(st->handle);
    }
    memset(st, 0, sizeof(*st));
    ack->magic = ESPNOW_OTA_MAGIC;
    ack->msg_type = (uint8_t)ESPNOW_OTA_MSG_ACK;
    ack->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
    ack->err_code = (uint8_t)err;
    ack->seq = seq;
}

static esp_err_t ota_rx_write_buf(ota_mgr_rx_state_t *st, const void *buf, size_t len) {
    if (st->direct_write) {
        esp_err_t err = esp_partition_write(st->target_part, st->part_write_off, buf, len);
        if (err == ESP_OK) {
            st->part_write_off += (uint32_t)len;
        }
        return err;
    }
    return esp_ota_write(st->handle, buf, len);
}

static esp_err_t verify_partition_sha256(const esp_partition_t *part, uint32_t size,
                                         uint8_t out_hash[ESPNOW_OTA_SHA256_LEN]) {
    psa_status_t init_ps = psa_crypto_init();
    if (init_ps != PSA_SUCCESS) {
        ESP_LOGE(TAG, "PSA crypto init failed (%d)", (int)init_ps);
        return ESP_FAIL;
    }
    psa_hash_operation_t op = PSA_HASH_OPERATION_INIT;
    psa_status_t ps = psa_hash_setup(&op, PSA_ALG_SHA_256);
    if (ps != PSA_SUCCESS) {
        return ESP_FAIL;
    }

    uint32_t rem = size;
    uint32_t off = 0U;
    while (rem > 0U) {
        size_t n = (rem > sizeof(s_sha_buf)) ? sizeof(s_sha_buf) : (size_t)rem;
        esp_err_t err = esp_partition_read(part, off, s_sha_buf, n);
        if (err != ESP_OK) {
            psa_hash_abort(&op);
            return err;
        }
        ps = psa_hash_update(&op, s_sha_buf, n);
        if (ps != PSA_SUCCESS) {
            psa_hash_abort(&op);
            return ESP_FAIL;
        }
        off += (uint32_t)n;
        rem -= (uint32_t)n;
    }

    size_t hash_len = 0U;
    ps = psa_hash_finish(&op, out_hash, ESPNOW_OTA_SHA256_LEN, &hash_len);
    if (ps != PSA_SUCCESS || hash_len != ESPNOW_OTA_SHA256_LEN) {
        psa_hash_abort(&op);
        return ESP_FAIL;
    }
    return ESP_OK;
}

void ota_mgr_rx_on_packet(ota_mgr_rx_state_t *st,
                          const uint8_t *peer_mac,
                          const uint8_t *data,
                          int len,
                          espnow_ota_ack_pkt_t *ack_out,
                          bool *send_ack_out,
                          bool *reboot_requested_out,
                          bool *coalesce_ok_out) {
    if (send_ack_out) *send_ack_out = false;
    if (reboot_requested_out) *reboot_requested_out = false;
    if (coalesce_ok_out) *coalesce_ok_out = false;
    if (!st || !data || len < 8 || !ack_out) return;

    memset(ack_out, 0, sizeof(*ack_out));
    ack_out->magic = ESPNOW_OTA_MAGIC;
    ack_out->msg_type = (uint8_t)ESPNOW_OTA_MSG_ACK;

    uint32_t magic = 0U;
    memcpy(&magic, data, sizeof(magic));
    if (magic != ESPNOW_OTA_MAGIC) return;
    uint8_t msg_type = data[4];

    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_BEGIN && len >= (int)sizeof(espnow_ota_begin_pkt_t)) {
        const espnow_ota_begin_pkt_t *b = (const espnow_ota_begin_pkt_t *)data;
        uint64_t begin_nonce = 0U;
        bool has_auth = espnow_ota_pkt_has_auth(data, (size_t)len, sizeof(espnow_ota_begin_pkt_t));
        if (s_ota_auth.enabled) {
            if (has_auth) {
                if (!espnow_ota_auth_verify(s_ota_auth.psk, "OTA1-BEGIN",
                                            data, (size_t)len, sizeof(espnow_ota_begin_pkt_t),
                                            &begin_nonce)) {
                    ESP_LOGW(TAG, "OTA BEGIN rejected: HMAC-SHA256 verification failed");
                    ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
                    ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_STATE;
                    if (send_ack_out) *send_ack_out = true;
                    return;
                }
                bool is_same_dup = (st->active && st->written_bytes == 0U &&
                                    st->auth_nonce == begin_nonce &&
                                    st->expected_size == b->image_size &&
                                    st->total_chunks == b->total_chunks &&
                                    espnow_ota_sha256_equal(st->expected_sha256, b->sha256));
                if (!is_same_dup && !mega_replay_win_check_and_update(&s_ota_auth.rx_win, begin_nonce)) {
                    ESP_LOGW(TAG, "OTA BEGIN rejected: replayed nonce");
                    ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
                    ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_STATE;
                    if (send_ack_out) *send_ack_out = true;
                    return;
                }
            } else if (s_ota_auth.required) {
                ESP_LOGW(TAG, "OTA BEGIN rejected: missing auth trailer");
                ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
                ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_STATE;
                if (send_ack_out) *send_ack_out = true;
                return;
            }
        }
        /* Idempotent duplicate BEGIN: if already pre-erased for the exact same image, re-ACK without re-erasing */
        if (st->active && st->written_bytes == 0U && st->expected_size == b->image_size &&
            st->total_chunks == b->total_chunks &&
            espnow_ota_sha256_equal(st->expected_sha256, b->sha256)) {
            ESP_LOGW(TAG, "OTA BEGIN duplicate ignored (already pre-erased) -> re-ACK");
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
            ack_out->seq = 0U;
            ack_out->next_offset = 0U;
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        if (st->active) {
            if (!st->direct_write) esp_ota_abort(st->handle);
            memset(st, 0, sizeof(*st));
        }
        uint16_t local_chip = detect_local_chip_id();
        const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
        if (!target) {
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_FLASH, 0U);
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        espnow_ota_err_t verr = espnow_ota_validate_begin(b, target->size, local_chip);
        if (verr != ESPNOW_OTA_ERR_NONE) {
            ESP_LOGE(TAG, "OTA BEGIN rejected: %s (size=%lu, chip=%u vs local=%u)",
                     espnow_ota_err_name(verr), (unsigned long)b->image_size,
                     (unsigned)b->chip_id, (unsigned)local_chip);
            abort_rx(st, ack_out, verr, 0U);
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        /*
         * Immediately notify TX that BEGIN was received and flash pre-erase is starting
         * (STATUS_RETRY + ERR_NONE, seq=0), preventing TX retry spam and false 6 Mbps
         * rate downgrades during a 2-3 s dirty-slot erase.
         */
        if (peer_mac && esp_now_is_peer_exist(peer_mac)) {
            espnow_ota_ack_pkt_t prog = {
                .magic       = ESPNOW_OTA_MAGIC,
                .msg_type    = (uint8_t)ESPNOW_OTA_MSG_ACK,
                .status      = (uint8_t)ESPNOW_OTA_STATUS_RETRY,
                .err_code    = (uint8_t)ESPNOW_OTA_ERR_NONE,
                .seq         = 0U,
                .next_offset = 0U,
                .rx_free     = ESPNOW_OTA_RX_RING_DEPTH,
            };
            uint8_t pwire[sizeof(prog) + ESPNOW_OTA_AUTH_TRAILER_LEN];
            size_t plen = ota_mgr_sign_ack_nonce(begin_nonce, &prog, pwire, sizeof(pwire));
            if (plen > 0U) {
                (void)espnow_mega_send(peer_mac, pwire, plen);
            }
        }
        /*
         * Smart 64 KB block pre-erase: skips blocks already erased (0xFF) so post-OTA
         * updates start in ~40 ms instead of blocking ~2.4 s on full SPI flash erase.
         * Falls back to standard esp_ota_begin/write/end when flash encryption is enabled.
         */
        int64_t t_erase0 = esp_timer_get_time();
        uint32_t erased_blks = 0U, skipped_blks = 0U;
        bool use_direct = !OTA_FLASH_ENCRYPTION_ENABLED();
        esp_err_t ferr;
        if (use_direct) {
            ferr = ota_smart_erase_range(target, b->image_size, &erased_blks, &skipped_blks);
        } else {
            ferr = esp_ota_begin(target, b->image_size, &st->handle);
        }
        int64_t erase_ms = (esp_timer_get_time() - t_erase0) / 1000LL;
        if (ferr != ESP_OK) {
            ESP_LOGE(TAG, "OTA erase/begin failed: %s", esp_err_to_name(ferr));
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_FLASH, 0U);
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        st->active = true;
        st->first_chunk_checked = false;
        st->direct_write = use_direct;
        st->target_part = target;
        st->local_chip_id = local_chip;
        st->peer_win_size = (b->window_size == 0U) ? 1U : espnow_ota_clamp_window(b->window_size);
        st->expected_size = b->image_size;
        st->written_bytes = 0U;
        st->part_write_off = 0U;
        st->expected_seq = 0U;
        st->total_chunks = b->total_chunks;
        st->wbuf_len = 0U;
        st->auth_nonce = begin_nonce;
        memcpy(st->expected_sha256, b->sha256, ESPNOW_OTA_SHA256_LEN);

        ESP_LOGI(TAG, "OTA BEGIN accepted: ver='%s' size=%lu chunks=%lu chunk=%u win=%u -> slot '%s' (pre-erase=%lldms, erased=%lu skipped=%lu)",
                 b->version, (unsigned long)b->image_size,
                 (unsigned long)b->total_chunks, (unsigned)b->chunk_size,
                 (unsigned)st->peer_win_size, target->label, (long long)erase_ms,
                 (unsigned long)erased_blks, (unsigned long)skipped_blks);
        ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
        ack_out->seq = 0U;
        ack_out->next_offset = 0U;
        if (send_ack_out) *send_ack_out = true;
        return;
    }

    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_DATA &&
        len >= (int)offsetof(espnow_ota_data_pkt_t, payload)) {
        const espnow_ota_data_pkt_t *d = (const espnow_ota_data_pkt_t *)data;
        if (!st->active) {
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_STATE, d->seq);
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        if (d->payload_len == 0U || d->payload_len > ESPNOW_OTA_CHUNK_MAX ||
            (size_t)len < (offsetof(espnow_ota_data_pkt_t, payload) + d->payload_len)) {
            return;
        }
        if (espnow_ota_crc32(d->payload, d->payload_len) != d->crc32) {
            ESP_LOGW(TAG, "OTA RX chunk %" PRIu32 " CRC mismatch -> RETRY (exp=%" PRIu32 ")",
                     d->seq, st->expected_seq);
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_RETRY;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_HASH;
            ack_out->seq = st->expected_seq;
            ack_out->next_offset = st->written_bytes;
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        if (d->seq < st->expected_seq) {
            /* Duplicate already-written chunk: re-ack current cumulative progress */
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
            ack_out->seq = (st->expected_seq > 0U) ? (st->expected_seq - 1U) : 0U;
            ack_out->next_offset = st->written_bytes;
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        if (d->seq > st->expected_seq || d->offset != st->written_bytes) {
            ESP_LOGW(TAG, "OTA RX out-of-order chunk %" PRIu32 " off=%" PRIu32 " (exp=%" PRIu32 " off=%" PRIu32 ") -> NACK",
                     d->seq, d->offset, st->expected_seq, st->written_bytes);
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_RETRY;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_OFFSET;
            ack_out->seq = st->expected_seq;
            ack_out->next_offset = st->written_bytes;
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        if (!st->first_chunk_checked && d->offset == 0U) {
            espnow_ota_err_t herr = espnow_ota_validate_first_chunk(d->payload, d->payload_len, st->local_chip_id);
            if (herr != ESPNOW_OTA_ERR_NONE) {
                ESP_LOGE(TAG, "OTA image header rejected: %s", espnow_ota_err_name(herr));
                abort_rx(st, ack_out, herr, d->seq);
                if (send_ack_out) *send_ack_out = true;
                return;
            }
            st->first_chunk_checked = true;
        }
        /* Stage into 4 KB aligned DRAM buffer to cut SPI flash write & cache-disable cycles ~3x */
        const uint8_t *src_p = d->payload;
        uint16_t rem_p = d->payload_len;
        while (rem_p > 0U) {
            uint16_t space = (uint16_t)(sizeof(s_rx_wbuf) - st->wbuf_len);
            uint16_t take = (rem_p < space) ? rem_p : space;
            memcpy(s_rx_wbuf + st->wbuf_len, src_p, take);
            st->wbuf_len = (uint16_t)(st->wbuf_len + take);
            src_p += take;
            rem_p = (uint16_t)(rem_p - take);
            if (st->wbuf_len == sizeof(s_rx_wbuf)) {
                esp_err_t werr = ota_rx_write_buf(st, s_rx_wbuf, st->wbuf_len);
                if (werr != ESP_OK) {
                    ESP_LOGE(TAG, "OTA flash write failed at %lu: %s", (unsigned long)d->offset, esp_err_to_name(werr));
                    abort_rx(st, ack_out, ESPNOW_OTA_ERR_FLASH, d->seq);
                    if (send_ack_out) *send_ack_out = true;
                    return;
                }
                st->wbuf_len = 0U;
            }
        }
        st->written_bytes += d->payload_len;
        st->expected_seq++;
        if (st->written_bytes == st->expected_size && st->wbuf_len > 0U) {
            esp_err_t werr = ota_rx_write_buf(st, s_rx_wbuf, st->wbuf_len);
            if (werr != ESP_OK) {
                ESP_LOGE(TAG, "OTA flash final flush failed: %s", esp_err_to_name(werr));
                abort_rx(st, ack_out, ESPNOW_OTA_ERR_FLASH, d->seq);
                if (send_ack_out) *send_ack_out = true;
                return;
            }
            st->wbuf_len = 0U;
        }
        if ((st->expected_seq & 0x3FU) == 0U || st->written_bytes == st->expected_size) {
            ESP_LOGI(TAG, "OTA RX progress: %" PRIu32 "/%" PRIu32 " KB (chunk %" PRIu32 "/%" PRIu32 ")",
                     st->written_bytes / 1024U, st->expected_size / 1024U,
                     st->expected_seq, st->total_chunks);
        }
        ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
        ack_out->seq = d->seq;
        ack_out->next_offset = st->written_bytes;
        if (send_ack_out) *send_ack_out = true;
        if (coalesce_ok_out) {
            *coalesce_ok_out = (st->peer_win_size > 1U) && (st->written_bytes < st->expected_size);
        }
        return;
    }

    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_COMMIT && len >= (int)sizeof(espnow_ota_commit_pkt_t)) {
        const espnow_ota_commit_pkt_t *c = (const espnow_ota_commit_pkt_t *)data;
        if (s_ota_auth.enabled) {
            uint64_t commit_nonce = 0U;
            bool has_auth = espnow_ota_pkt_has_auth(data, (size_t)len, sizeof(espnow_ota_commit_pkt_t));
            if (has_auth) {
                if (!espnow_ota_auth_verify(s_ota_auth.psk, "OTA1-COMMIT",
                                            data, (size_t)len, sizeof(espnow_ota_commit_pkt_t),
                                            &commit_nonce) ||
                    (st->active && st->auth_nonce != 0U && commit_nonce != st->auth_nonce)) {
                    ESP_LOGW(TAG, "OTA COMMIT rejected: HMAC-SHA256 / session nonce mismatch");
                    ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
                    ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_STATE;
                    if (send_ack_out) *send_ack_out = true;
                    return;
                }
            } else if (s_ota_auth.required || st->auth_nonce != 0U) {
                ESP_LOGW(TAG, "OTA COMMIT rejected: missing auth trailer");
                ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
                ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_STATE;
                if (send_ack_out) *send_ack_out = true;
                return;
            }
        }
        if (!st->active || st->written_bytes != st->expected_size || c->image_size != st->expected_size) {
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_SIZE, st->expected_seq);
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        esp_err_t eerr = st->direct_write ? ESP_OK : esp_ota_end(st->handle);
        st->active = false;
        if (eerr != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(eerr));
            memset(st, 0, sizeof(*st));
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_FLASH;
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        int64_t t_sha0 = esp_timer_get_time();
        uint8_t actual_sha[ESPNOW_OTA_SHA256_LEN];
        esp_err_t sha_err = verify_partition_sha256(st->target_part, st->expected_size, actual_sha);
        int64_t sha_ms = (esp_timer_get_time() - t_sha0) / 1000LL;
        if (sha_err != ESP_OK ||
            !espnow_ota_sha256_equal(actual_sha, st->expected_sha256) ||
            !espnow_ota_sha256_equal(c->sha256, st->expected_sha256)) {
            ESP_LOGE(TAG, "OTA SHA-256 verification failed -> keeping active boot slot");
            memset(st, 0, sizeof(*st));
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_HASH;
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        esp_err_t serr = esp_ota_set_boot_partition(st->target_part);
        if (serr != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(serr));
            memset(st, 0, sizeof(*st));
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_FLASH;
            if (send_ack_out) *send_ack_out = true;
            return;
        }
        uint32_t final_seq = st->expected_seq;
        ESP_LOGI(TAG, "OTA COMMIT verified OK (sha256=%lldms) -> boot partition switched to '%s' (rebooting)", (long long)sha_ms, st->target_part->label);
        memset(st, 0, sizeof(*st));
        ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
        ack_out->seq = final_seq;
        ack_out->next_offset = c->image_size;
        if (send_ack_out) *send_ack_out = true;
        if (reboot_requested_out) *reboot_requested_out = true;
        return;
    }

    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_ABORT) {
        if (s_ota_auth.enabled) {
            uint64_t abort_nonce = 0U;
            bool has_auth = espnow_ota_pkt_has_auth(data, (size_t)len, sizeof(espnow_ota_ack_pkt_t));
            if (has_auth) {
                if (!espnow_ota_auth_verify(s_ota_auth.psk, "OTA1-ABORT",
                                            data, (size_t)len, sizeof(espnow_ota_ack_pkt_t),
                                            &abort_nonce) ||
                    (st->active && st->auth_nonce != 0U && abort_nonce != st->auth_nonce)) {
                    ESP_LOGW(TAG, "OTA ABORT ignored: HMAC-SHA256 / session nonce mismatch");
                    return;
                }
            } else if (s_ota_auth.required || (st->active && st->auth_nonce != 0U)) {
                ESP_LOGW(TAG, "OTA ABORT ignored: missing auth trailer");
                return;
            }
        }
        abort_rx(st, ack_out, ESPNOW_OTA_ERR_STATE, st->expected_seq);
        if (send_ack_out) *send_ack_out = true;
    }
}

void ota_mgr_tx_on_ack(ota_mgr_tx_state_t *st, const uint8_t *data, int len) {
    if (!st || !data || len < (int)offsetof(espnow_ota_ack_pkt_t, sack_mask)) return;
    espnow_ota_ack_pkt_t ack = {0};
    size_t copy_len = ((size_t)len < sizeof(ack)) ? (size_t)len : sizeof(ack);
    memcpy(&ack, data, copy_len);
    if (ack.magic != ESPNOW_OTA_MAGIC || ack.msg_type != (uint8_t)ESPNOW_OTA_MSG_ACK) return;

    if (s_ota_auth.enabled && st->active && st->auth_nonce != 0U) {
        uint64_t ack_nonce = 0U;
        if (espnow_ota_pkt_has_auth(data, (size_t)len, sizeof(espnow_ota_ack_pkt_t))) {
            if (!espnow_ota_auth_verify(s_ota_auth.psk, "OTA1-ACK",
                                        data, (size_t)len, sizeof(espnow_ota_ack_pkt_t),
                                        &ack_nonce) ||
                ack_nonce != st->auth_nonce) {
                return;
            }
        } else if (s_ota_auth.required) {
            return;
        }
    }

    portENTER_CRITICAL(&s_tx_ack_mux);
    /* Preserve REJECT or RETRY or any advancing next_offset without losing newer progress */
    bool stale_begin_prog = st->got_ack &&
                            st->last_ack.status == (uint8_t)ESPNOW_OTA_STATUS_OK &&
                            st->last_ack.next_offset == 0U &&
                            ack.status == (uint8_t)ESPNOW_OTA_STATUS_RETRY &&
                            ack.err_code == (uint8_t)ESPNOW_OTA_ERR_NONE &&
                            ack.next_offset == 0U;
    bool replace = !stale_begin_prog &&
                   (!st->got_ack ||
                    ack.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT ||
                    (st->last_ack.status != (uint8_t)ESPNOW_OTA_STATUS_REJECT &&
                     (ack.next_offset >= st->last_ack.next_offset ||
                      ack.status == (uint8_t)ESPNOW_OTA_STATUS_RETRY)));
    if (replace) {
        st->last_ack = ack;
        st->got_ack = true;
    }
    portEXIT_CRITICAL(&s_tx_ack_mux);
}

static bool pop_pending_ack(ota_mgr_tx_state_t *st, espnow_ota_ack_pkt_t *out) {
    bool got = false;
    portENTER_CRITICAL(&s_tx_ack_mux);
    if (st->got_ack) {
        *out = st->last_ack;
        st->got_ack = false;
        got = true;
    }
    portEXIT_CRITICAL(&s_tx_ack_mux);
    return got;
}

void ota_mgr_tx_request_abort(ota_mgr_tx_state_t *st) {
    if (!st) return;
    st->abort_requested = true;
}

static void tx_cleanup_window(ota_mgr_tx_state_t *st) {
    if (st && st->win) {
        free(st->win);
        st->win = NULL;
    }
}

static esp_err_t wait_for_ota_ack(ota_mgr_tx_state_t *st, uint32_t expected_seq,
                                  uint32_t timeout_ms, espnow_ota_ack_pkt_t *out) {
    int64_t deadline_us = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);
    TickType_t poll_ticks = pdMS_TO_TICKS(2);
    if (poll_ticks == 0) poll_ticks = 1;
    while (1) {
        if (st->abort_requested) return ESP_ERR_INVALID_STATE;
        espnow_ota_ack_pkt_t a;
        if (pop_pending_ack(st, &a)) {
            if (a.seq == expected_seq ||
                a.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT ||
                a.status == (uint8_t)ESPNOW_OTA_STATUS_RETRY) {
                if (out) *out = a;
                return ESP_OK;
            }
        }
        if (esp_timer_get_time() >= deadline_us) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(poll_ticks);
    }
}

static esp_err_t send_slot_wire(ota_mgr_tx_state_t *st, espnow_ota_tx_slot_t *slot) {
    s_tx_pkt.magic = ESPNOW_OTA_MAGIC;
    s_tx_pkt.msg_type = (uint8_t)ESPNOW_OTA_MSG_DATA;
    s_tx_pkt.reserved = 0U;
    s_tx_pkt.payload_len = slot->payload_len;
    s_tx_pkt.seq = slot->seq;
    s_tx_pkt.offset = slot->offset;
    s_tx_pkt.crc32 = slot->crc32;
    memcpy(s_tx_pkt.payload, slot->payload, slot->payload_len);
    size_t wire_len = offsetof(espnow_ota_data_pkt_t, payload) + slot->payload_len;

    for (int tries = 0; tries < 10; tries++) {
        esp_err_t serr = espnow_mega_send(st->peer_mac, (const uint8_t *)&s_tx_pkt, wire_len);
        if (serr == ESP_OK) {
            slot->last_tx_us = esp_timer_get_time();
            return ESP_OK;
        }
        if (serr == ESP_ERR_ESPNOW_NO_MEM) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        ESP_LOGW(TAG, "OTA TX chunk %" PRIu32 " esp_now_send err=%s", slot->seq, esp_err_to_name(serr));
        return serr;
    }
    return ESP_ERR_ESPNOW_NO_MEM;
}

esp_err_t ota_mgr_tx_begin_ex(ota_mgr_tx_state_t *st,
                              const uint8_t peer_mac[6],
                              uint16_t target_chip_id,
                              uint32_t image_size,
                              uint16_t chunk_size,
                              uint8_t window_size,
                              const uint8_t sha256[ESPNOW_OTA_SHA256_LEN],
                              const char *version_label) {
    if (!st || !peer_mac || !sha256 || image_size == 0U ||
        chunk_size == 0U || chunk_size > ESPNOW_OTA_CHUNK_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    tx_cleanup_window(st);
    memset(st, 0, sizeof(*st));

    uint8_t eff_win = espnow_ota_clamp_window(window_size);
    st->win = (espnow_ota_tx_win_t *)calloc(1, sizeof(espnow_ota_tx_win_t));
    if (!st->win) {
        ESP_LOGE(TAG, "OTA TX window alloc failed (%u B)", (unsigned)sizeof(espnow_ota_tx_win_t));
        return ESP_ERR_NO_MEM;
    }
    espnow_ota_tx_win_init(st->win, chunk_size, eff_win);

    st->active = true;
    memcpy(st->peer_mac, peer_mac, 6);
    st->chip_id = target_chip_id;
    st->chunk_size = chunk_size;
    st->window_size = eff_win;
    st->rx_free = ESPNOW_OTA_RX_RING_DEPTH;
    st->image_size = image_size;
    st->total_chunks = (image_size + (uint32_t)chunk_size - 1U) / (uint32_t)chunk_size;
    memcpy(st->sha256, sha256, ESPNOW_OTA_SHA256_LEN);
    snprintf(st->version, sizeof(st->version), "%s", version_label ? version_label : "espnow-ota");

    espnow_ota_begin_pkt_t begin = {
        .magic = ESPNOW_OTA_MAGIC,
        .msg_type = (uint8_t)ESPNOW_OTA_MSG_BEGIN,
        .window_size = eff_win,
        .chip_id = st->chip_id,
        .chunk_size = st->chunk_size,
        .image_size = st->image_size,
        .total_chunks = st->total_chunks,
    };
    memcpy(begin.sha256, st->sha256, ESPNOW_OTA_SHA256_LEN);
    snprintf(begin.version, sizeof(begin.version), "%s", st->version);

    uint8_t begin_wire[sizeof(espnow_ota_begin_pkt_t) + ESPNOW_OTA_AUTH_TRAILER_LEN];
    memcpy(begin_wire, &begin, sizeof(begin));
    size_t begin_len = sizeof(begin);
    if (s_ota_auth.enabled) {
        st->auth_nonce = ota_next_session_nonce();
        size_t slen = espnow_ota_auth_append(s_ota_auth.psk, "OTA1-BEGIN",
                                             begin_wire, sizeof(begin), sizeof(begin_wire),
                                             st->auth_nonce);
        if (slen > 0U) begin_len = slen;
    }

    espnow_ota_ack_pkt_t ack = {0};
    /* Clear stale ACK once before retry loop so a late erase-completion ACK is never discarded */
    portENTER_CRITICAL(&s_tx_ack_mux);
    st->got_ack = false;
    portEXIT_CRITICAL(&s_tx_ack_mux);

    /*
     * Retransmit BEGIN every 600 ms across a 15 s total wall-clock budget:
     * - Delivers >=6 retries inside the 4 s RX link watchdog if attempt #1 drops.
     * - After 2 unanswered sends (1.2 s), falls back to robust 6 Mbps 11g control rate
     *   so near-field MCS7S distortion or interference cannot starve BEGIN.
     */
    espnow_ota_ctrl_retry_t retry;
    int64_t t_begin0 = esp_timer_get_time();
    int64_t t_nomem_log = 0;
    espnow_ota_ctrl_retry_init(&retry, t_begin0, ESPNOW_OTA_BEGIN_RETRY_US, ESPNOW_OTA_BEGIN_TIMEOUT_US);
    bool ctrl_rate_fallback = false;

    while (!st->abort_requested) {
        int64_t now_us = esp_timer_get_time();
        if (espnow_ota_ctrl_retry_expired(&retry, now_us)) {
            break;
        }
        if (espnow_ota_ctrl_retry_should_tx(&retry, now_us)) {
            if (!ctrl_rate_fallback &&
                espnow_ota_ctrl_retry_should_fallback(&retry, ESPNOW_OTA_BEGIN_FALLBACK_AT)) {
                esp_now_rate_config_t rc_ctrl = {
                    .phymode = WIFI_PHY_MODE_11G,
                    .rate = WIFI_PHY_RATE_6M,
                    .ersu = false,
                    .dcm = false,
                };
                esp_err_t rerr = esp_now_set_peer_rate_config(peer_mac, &rc_ctrl);
                ctrl_rate_fallback = true;
                st->used_ctrl_fallback = true;
                ESP_LOGW(TAG, "OTA BEGIN: no ACK after %" PRIu32 " attempts -> 6 Mbps ctrl fallback (%s)",
                         retry.attempts, esp_err_to_name(rerr));
            }
            esp_err_t serr = espnow_mega_send(peer_mac, begin_wire, begin_len);
            if (serr == ESP_ERR_ESPNOW_NO_MEM) {
                int64_t nomem_now = esp_timer_get_time();
                if (t_nomem_log == 0 || nomem_now - t_nomem_log >= 1000000) {
                    ESP_LOGW(TAG, "OTA BEGIN esp_now_send NO_MEM (elapsed=%lldms attempts=%" PRIu32 ")",
                             (long long)((nomem_now - t_begin0) / 1000), retry.attempts);
                    t_nomem_log = nomem_now;
                }
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            if (serr != ESP_OK) {
                ESP_LOGE(TAG, "OTA BEGIN esp_now_send failed (attempt %" PRIu32 "): %s",
                         retry.attempts + 1U, esp_err_to_name(serr));
                st->active = false;
                tx_cleanup_window(st);
                return serr;
            }
            espnow_ota_ctrl_retry_mark_tx(&retry, esp_timer_get_time());
        }
        uint32_t wait_ms = espnow_ota_ctrl_retry_wait_ms(&retry, esp_timer_get_time());
        if (wait_ms == 0U) wait_ms = 1U;
        if (wait_for_ota_ack(st, 0U, wait_ms, &ack) == ESP_OK) {
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT) {
                ESP_LOGE(TAG, "OTA BEGIN rejected by peer: err=%s",
                         espnow_ota_err_name((espnow_ota_err_t)ack.err_code));
                st->active = false;
                tx_cleanup_window(st);
                return ESP_ERR_INVALID_STATE;
            }
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_RETRY &&
                ack.err_code == (uint8_t)ESPNOW_OTA_ERR_NONE) {
                /* Peer acknowledged BEGIN and is erasing flash -> hold retries & keep high data rate */
                espnow_ota_ctrl_retry_defer(&retry, esp_timer_get_time(), ESPNOW_OTA_BEGIN_ERASE_DEFER_US);
                ESP_LOGI(TAG, "OTA BEGIN: peer pre-erasing flash -> deferring retries (att=%" PRIu32 ")",
                         retry.attempts);
            } else if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_OK) {
                if (ack.rx_free > 0U) {
                    st->rx_free = ack.rx_free;
                    espnow_ota_tx_win_set_rx_free(st->win, ack.rx_free);
                }
                int64_t elapsed_ms = (esp_timer_get_time() - t_begin0) / 1000LL;
                ESP_LOGI(TAG, "OTA TX BEGIN ok: size=%" PRIu32 " chunk=%u max_win=%u cwnd=%u rx_free=%u (att=%" PRIu32 " %lldms ctrl_fb=%d)",
                         st->image_size, (unsigned)st->chunk_size, (unsigned)st->window_size,
                         (unsigned)st->win->cwnd, (unsigned)st->rx_free,
                         retry.attempts, (long long)elapsed_ms, (int)ctrl_rate_fallback);
                return ESP_OK;
            }
        }
    }
    int64_t elapsed_ms = (esp_timer_get_time() - t_begin0) / 1000LL;
    ESP_LOGE(TAG, "OTA BEGIN timed out (attempts=%" PRIu32 ", %lldms, ctrl_fb=%d)",
             retry.attempts, (long long)elapsed_ms, (int)ctrl_rate_fallback);
    bool was_aborted = st->abort_requested;
    if (!was_aborted && st->active) {
        ota_mgr_tx_abort(st); /* also sends OTA ABORT to release a peer left in OTA RX */
    } else {
        st->active = false;
        tx_cleanup_window(st);
    }
    return was_aborted ? ESP_ERR_INVALID_STATE : ESP_ERR_TIMEOUT;
}

esp_err_t ota_mgr_tx_begin(ota_mgr_tx_state_t *st,
                           const uint8_t peer_mac[6],
                           uint16_t target_chip_id,
                           uint32_t image_size,
                           uint16_t chunk_size,
                           const uint8_t sha256[ESPNOW_OTA_SHA256_LEN],
                           const char *version_label) {
    return ota_mgr_tx_begin_ex(st, peer_mac, target_chip_id, image_size,
                               chunk_size, 1U, sha256, version_label);
}

esp_err_t ota_mgr_tx_poll(ota_mgr_tx_state_t *st,
                          uint32_t *acked_seq_out,
                          uint32_t *acked_off_out,
                          bool *advanced_out) {
    if (advanced_out) *advanced_out = false;
    if (!st || !st->active || !st->win) return ESP_ERR_INVALID_STATE;
    if (st->abort_requested) return ESP_ERR_INVALID_STATE;

    bool got_nack = false;
    espnow_ota_ack_pkt_t ack;
    if (pop_pending_ack(st, &ack)) {
        if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT) {
            ESP_LOGE(TAG, "OTA TX rejected by peer: err=%s seq=%" PRIu32,
                     espnow_ota_err_name((espnow_ota_err_t)ack.err_code), ack.seq);
            st->active = false;
            tx_cleanup_window(st);
            return ESP_ERR_INVALID_STATE;
        }
        if (ack.rx_free > 0U || ack.status == (uint8_t)ESPNOW_OTA_STATUS_RETRY) {
            st->rx_free = ack.rx_free;
            espnow_ota_tx_win_set_rx_free(st->win, ack.rx_free);
        }
        uint32_t retired = espnow_ota_tx_win_on_ack(st->win, ack.next_offset, ack.sack_mask);
        if (retired > 0U) {
            uint32_t prev_ack_seq = st->acked_seq;
            st->acked_seq = st->win->base_seq;
            st->acked_bytes = st->win->acked_bytes;
            if (advanced_out) *advanced_out = true;
            if (((prev_ack_seq >> 6) != (st->acked_seq >> 6)) || st->acked_bytes == st->image_size) {
                ESP_LOGI(TAG, "OTA TX progress: %" PRIu32 "/%" PRIu32 " KB (chunk %" PRIu32 "/%" PRIu32 ", cwnd=%u, rtx=%" PRIu32 ")",
                         st->acked_bytes / 1024U, st->image_size / 1024U,
                         st->acked_seq, st->total_chunks, (unsigned)st->win->cwnd, st->retransmits);
            }
        }
        if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_RETRY) {
            got_nack = true;
            ESP_LOGW(TAG, "OTA TX NACK err=%s rx_seq=%" PRIu32 " rx_off=%" PRIu32 " (in_flight=%" PRIu32 ")",
                     espnow_ota_err_name((espnow_ota_err_t)ack.err_code),
                     ack.seq, ack.next_offset, espnow_ota_tx_win_in_flight(st->win));
        }
    }

    int64_t now_us = esp_timer_get_time();
    if (got_nack) {
        espnow_ota_tx_win_on_loss(st->win, now_us);
    }
    espnow_ota_tx_slot_t *retry_slot = espnow_ota_tx_win_next_retry(
        st->win, now_us, OTA_TX_RTO_US, got_nack, OTA_TX_NACK_GAP_US);
    if (retry_slot) {
        if (!got_nack && (now_us - retry_slot->last_tx_us) >= OTA_TX_RTO_US) {
            espnow_ota_tx_win_on_loss(st->win, now_us);
        }
        if (retry_slot->retries >= OTA_TX_MAX_RETRIES) {
            ESP_LOGE(TAG, "OTA chunk %" PRIu32 " exceeded %u retries -> aborting",
                     retry_slot->seq, (unsigned)OTA_TX_MAX_RETRIES);
            ota_mgr_tx_abort(st);
            return ESP_ERR_TIMEOUT;
        }
        retry_slot->retries++;
        st->retransmits++;
        if (!got_nack && !st->data_rate_fallback && retry_slot->retries >= 3U) {
            esp_now_rate_config_t rc_ctrl = {
                .phymode = WIFI_PHY_MODE_11G,
                .rate = WIFI_PHY_RATE_6M,
                .ersu = false,
                .dcm = false,
            };
            (void)esp_now_set_peer_rate_config(st->peer_mac, &rc_ctrl);
            st->data_rate_fallback = true;
            ESP_LOGW(TAG, "OTA DATA chunk %" PRIu32 " hit %u RTOs -> 6 Mbps fallback",
                     retry_slot->seq, (unsigned)retry_slot->retries);
        }
        ESP_LOGW(TAG, "OTA TX retransmit chunk %" PRIu32 " (%s, cwnd=%u, retry %u/%u)",
                 retry_slot->seq, got_nack ? "NACK" : "RTO",
                 (unsigned)st->win->cwnd, (unsigned)retry_slot->retries, (unsigned)OTA_TX_MAX_RETRIES);
        (void)send_slot_wire(st, retry_slot);
    }

    if (acked_seq_out) *acked_seq_out = st->acked_seq;
    if (acked_off_out) *acked_off_out = st->acked_bytes;
    return ESP_OK;
}

esp_err_t ota_mgr_tx_send_pipelined(ota_mgr_tx_state_t *st,
                                    uint32_t seq,
                                    const uint8_t *payload,
                                    uint16_t payload_len,
                                    uint32_t crc32,
                                    uint32_t *acked_seq_out,
                                    uint32_t *acked_off_out,
                                    bool *advanced_out) {
    if (advanced_out) *advanced_out = false;
    if (!st || !st->active || !st->win || !payload || payload_len == 0U || payload_len > st->chunk_size) {
        return ESP_ERR_INVALID_ARG;
    }
    if (seq != st->win->next_seq) {
        return ESP_ERR_INVALID_STATE;
    }

    bool any_adv = false;
    while (!espnow_ota_tx_win_can_push(st->win)) {
        bool adv = false;
        esp_err_t perr = ota_mgr_tx_poll(st, acked_seq_out, acked_off_out, &adv);
        if (perr != ESP_OK) return perr;
        if (adv) any_adv = true;
        if (!espnow_ota_tx_win_can_push(st->win)) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    int64_t now_us = esp_timer_get_time();
    espnow_ota_tx_slot_t *slot = espnow_ota_tx_win_push(
        st->win, seq, payload, payload_len, crc32, now_us);
    if (!slot) {
        return ESP_ERR_INVALID_STATE;
    }
    st->sent_bytes = st->win->pushed_bytes;
    st->next_seq = st->win->next_seq;

    esp_err_t serr = send_slot_wire(st, slot);
    if (serr != ESP_OK && serr != ESP_ERR_ESPNOW_NO_MEM) {
        return serr;
    }

    /* Quick non-blocking poll to harvest any already-arrived ACK */
    bool adv2 = false;
    esp_err_t perr = ota_mgr_tx_poll(st, acked_seq_out, acked_off_out, &adv2);
    if (perr != ESP_OK) return perr;
    if (advanced_out) *advanced_out = any_adv || adv2;
    return ESP_OK;
}

esp_err_t ota_mgr_tx_flush(ota_mgr_tx_state_t *st,
                           uint32_t *acked_seq_out,
                           uint32_t *acked_off_out) {
    if (!st || !st->active || !st->win) return ESP_ERR_INVALID_STATE;
    while (espnow_ota_tx_win_in_flight(st->win) > 0U) {
        esp_err_t perr = ota_mgr_tx_poll(st, acked_seq_out, acked_off_out, NULL);
        if (perr != ESP_OK) return perr;
        if (espnow_ota_tx_win_in_flight(st->win) > 0U) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    return ESP_OK;
}

esp_err_t ota_mgr_tx_send_chunk(ota_mgr_tx_state_t *st,
                                uint32_t seq,
                                const uint8_t *payload,
                                uint16_t payload_len,
                                uint32_t *next_offset_out) {
    if (!st || !st->active || !st->win || !payload || payload_len == 0U || payload_len > st->chunk_size) {
        return ESP_ERR_INVALID_ARG;
    }
    uint32_t crc = espnow_ota_crc32(payload, payload_len);
    esp_err_t err = ota_mgr_tx_send_pipelined(st, seq, payload, payload_len, crc, NULL, NULL, NULL);
    if (err != ESP_OK) return err;
    err = ota_mgr_tx_flush(st, NULL, next_offset_out);
    return err;
}

esp_err_t ota_mgr_tx_commit(ota_mgr_tx_state_t *st) {
    if (!st || !st->active || !st->win) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ferr = ota_mgr_tx_flush(st, NULL, NULL);
    if (ferr != ESP_OK) {
        ota_mgr_tx_abort(st);
        return ferr;
    }
    if (st->acked_bytes != st->image_size) {
        ESP_LOGE(TAG, "OTA COMMIT size mismatch: acked=%" PRIu32 " expected=%" PRIu32,
                 st->acked_bytes, st->image_size);
        ota_mgr_tx_abort(st);
        return ESP_ERR_INVALID_STATE;
    }

    espnow_ota_commit_pkt_t commit = {
        .magic = ESPNOW_OTA_MAGIC,
        .msg_type = (uint8_t)ESPNOW_OTA_MSG_COMMIT,
        .image_size = st->image_size,
    };
    memcpy(commit.sha256, st->sha256, ESPNOW_OTA_SHA256_LEN);

    uint8_t commit_wire[sizeof(espnow_ota_commit_pkt_t) + ESPNOW_OTA_AUTH_TRAILER_LEN];
    memcpy(commit_wire, &commit, sizeof(commit));
    size_t commit_len = sizeof(commit);
    if (s_ota_auth.enabled && st->auth_nonce != 0U) {
        size_t slen = espnow_ota_auth_append(s_ota_auth.psk, "OTA1-COMMIT",
                                             commit_wire, sizeof(commit), sizeof(commit_wire),
                                             st->auth_nonce);
        if (slen > 0U) commit_len = slen;
    }

    espnow_ota_ack_pkt_t ack = {0};
    uint32_t final_seq = st->next_seq;
    portENTER_CRITICAL(&s_tx_ack_mux);
    st->got_ack = false;
    portEXIT_CRITICAL(&s_tx_ack_mux);

    espnow_ota_ctrl_retry_t retry;
    espnow_ota_ctrl_retry_init(&retry, esp_timer_get_time(),
                               ESPNOW_OTA_COMMIT_RETRY_US, ESPNOW_OTA_COMMIT_TIMEOUT_US);
    while (!st->abort_requested) {
        int64_t now_us = esp_timer_get_time();
        if (espnow_ota_ctrl_retry_expired(&retry, now_us)) {
            break;
        }
        if (espnow_ota_ctrl_retry_should_tx(&retry, now_us)) {
            esp_err_t serr = espnow_mega_send(st->peer_mac, commit_wire, commit_len);
            if (serr == ESP_ERR_ESPNOW_NO_MEM) {
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            if (serr != ESP_OK) {
                ESP_LOGE(TAG, "OTA COMMIT esp_now_send failed: %s", esp_err_to_name(serr));
                st->active = false;
                tx_cleanup_window(st);
                return serr;
            }
            espnow_ota_ctrl_retry_mark_tx(&retry, esp_timer_get_time());
        }
        uint32_t wait_ms = espnow_ota_ctrl_retry_wait_ms(&retry, esp_timer_get_time());
        if (wait_ms == 0U) wait_ms = 1U;
        if (wait_for_ota_ack(st, final_seq, wait_ms, &ack) == ESP_OK) {
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_OK) {
                st->active = false;
                tx_cleanup_window(st);
                ESP_LOGI(TAG, "OTA COMMIT verified by peer (rtx=%" PRIu32 ", att=%" PRIu32 ")",
                         st->retransmits, retry.attempts);
                return ESP_OK;
            }
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT) {
                st->active = false;
                tx_cleanup_window(st);
                ESP_LOGE(TAG, "OTA COMMIT rejected by peer: %s",
                         espnow_ota_err_name((espnow_ota_err_t)ack.err_code));
                return ESP_ERR_INVALID_STATE;
            }
        }
    }
    st->active = false;
    tx_cleanup_window(st);
    return st->abort_requested ? ESP_ERR_INVALID_STATE : ESP_ERR_TIMEOUT;
}

void ota_mgr_tx_abort(ota_mgr_tx_state_t *st) {
    if (!st) return;
    st->abort_requested = true;
    if (st->active) {
        espnow_ota_ack_pkt_t abort_pkt = {
            .magic = ESPNOW_OTA_MAGIC,
            .msg_type = (uint8_t)ESPNOW_OTA_MSG_ABORT,
        };
        uint8_t abort_wire[sizeof(abort_pkt) + ESPNOW_OTA_AUTH_TRAILER_LEN];
        memcpy(abort_wire, &abort_pkt, sizeof(abort_pkt));
        size_t abort_len = sizeof(abort_pkt);
        if (s_ota_auth.enabled && st->auth_nonce != 0U) {
            size_t slen = espnow_ota_auth_append(s_ota_auth.psk, "OTA1-ABORT",
                                                 abort_wire, sizeof(abort_pkt), sizeof(abort_wire),
                                                 st->auth_nonce);
            if (slen > 0U) abort_len = slen;
        }
        espnow_mega_send(st->peer_mac, abort_wire, abort_len);
        st->active = false;
    }
    tx_cleanup_window(st);
}

esp_err_t ota_mgr_tx_send_running_image(ota_mgr_tx_state_t *st,
                                        const uint8_t peer_mac[6],
                                        const char *version_label) {
    if (!st || !peer_mac) return ESP_ERR_INVALID_ARG;
    const esp_partition_t *src_part = esp_ota_get_running_partition();
    if (!src_part) return ESP_ERR_NOT_FOUND;

    uint32_t img_size = src_part->size;
    uint8_t sha[ESPNOW_OTA_SHA256_LEN];
    if (verify_partition_sha256(src_part, img_size, sha) != ESP_OK) {
        return ESP_FAIL;
    }

    esp_err_t err = ota_mgr_tx_begin_ex(st, peer_mac, detect_local_chip_id(),
                                        img_size, (uint16_t)ESPNOW_OTA_CHUNK_MAX,
                                        (uint8_t)ESPNOW_OTA_WIN_DEFAULT,
                                        sha, version_label ? version_label : "running");
    if (err != ESP_OK) return err;

    static uint8_t chunk[ESPNOW_OTA_CHUNK_MAX];
    while (st->sent_bytes < img_size && !st->abort_requested) {
        uint16_t n = (img_size - st->sent_bytes > st->chunk_size)
                         ? st->chunk_size
                         : (uint16_t)(img_size - st->sent_bytes);
        if (esp_partition_read(src_part, st->sent_bytes, chunk, n) != ESP_OK) {
            ota_mgr_tx_abort(st);
            return ESP_FAIL;
        }
        uint32_t crc = espnow_ota_crc32(chunk, n);
        err = ota_mgr_tx_send_pipelined(st, st->next_seq, chunk, n, crc, NULL, NULL, NULL);
        if (err != ESP_OK) {
            ota_mgr_tx_abort(st);
            return err;
        }
    }

    if (st->abort_requested) {
        ota_mgr_tx_abort(st);
        return ESP_ERR_INVALID_STATE;
    }
    return ota_mgr_tx_commit(st);
}

#endif /* ESP_PLATFORM */
