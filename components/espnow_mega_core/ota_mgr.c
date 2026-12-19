// SPDX-License-Identifier: Apache-2.0
#include "ota_mgr.h"

#ifdef ESP_PLATFORM

#include <string.h>
#include "esp_log.h"
#include <inttypes.h>
#include <stdio.h>
#include "sdkconfig.h"
#include "esp_app_format.h"
#include "mbedtls/sha256.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ota_mgr";
static bool s_boot_confirmed = false;
static espnow_ota_data_pkt_t s_tx_pkt;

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

void ota_mgr_log_partition_status(const char *tag) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    if (running) esp_ota_get_state_partition(running, &st);
    ESP_LOGI(tag ? tag : TAG, "OTA slots: running=%s (%lu KB, state=%d) | next_target=%s (%lu KB)",
             running ? running->label : "none",
             running ? (unsigned long)(running->size / 1024U) : 0U, (int)st,
             next ? next->label : "none",
             next ? (unsigned long)(next->size / 1024U) : 0U);
}

void ota_mgr_rx_abort(ota_mgr_rx_state_t *st) {
    if (!st) return;
    if (st->active) {
        esp_ota_abort(st->handle);
    }
    memset(st, 0, sizeof(*st));
}

static void abort_rx(ota_mgr_rx_state_t *st, espnow_ota_ack_pkt_t *ack, espnow_ota_err_t err, uint32_t seq) {
    if (st->active) {
        esp_ota_abort(st->handle);
    }
    memset(st, 0, sizeof(*st));
    ack->magic = ESPNOW_OTA_MAGIC;
    ack->msg_type = (uint8_t)ESPNOW_OTA_MSG_ACK;
    ack->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
    ack->err_code = (uint8_t)err;
    ack->seq = seq;
}

static esp_err_t verify_partition_sha256(const esp_partition_t *part, uint32_t size,
                                         uint8_t out_hash[ESPNOW_OTA_SHA256_LEN]) {
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts(&ctx, 0);

    uint8_t buf[1024];
    uint32_t rem = size;
    uint32_t off = 0U;
    while (rem > 0U) {
        size_t n = (rem > sizeof(buf)) ? sizeof(buf) : (size_t)rem;
        esp_err_t err = esp_partition_read(part, off, buf, n);
        if (err != ESP_OK) {
            mbedtls_sha256_free(&ctx);
            return err;
        }
        mbedtls_sha256_update(&ctx, buf, n);
        off += (uint32_t)n;
        rem -= (uint32_t)n;
    }
    mbedtls_sha256_finish(&ctx, out_hash);
    mbedtls_sha256_free(&ctx);
    return ESP_OK;
}

void ota_mgr_rx_on_packet(ota_mgr_rx_state_t *st,
                          const uint8_t *peer_mac,
                          const uint8_t *data,
                          int len,
                          espnow_ota_ack_pkt_t *ack_out,
                          bool *send_ack_out,
                          bool *reboot_requested_out) {
    (void)peer_mac;
    if (send_ack_out) *send_ack_out = false;
    if (reboot_requested_out) *reboot_requested_out = false;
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
        if (st->active) {
            esp_ota_abort(st->handle);
            memset(st, 0, sizeof(*st));
        }
        uint16_t local_chip = detect_local_chip_id();
        const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
        if (!target) {
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_FLASH, 0U);
            *send_ack_out = true;
            return;
        }
        espnow_ota_err_t verr = espnow_ota_validate_begin(b, target->size, local_chip);
        if (verr != ESPNOW_OTA_ERR_NONE) {
            ESP_LOGE(TAG, "OTA BEGIN rejected: %s (size=%lu, chip=%u vs local=%u)",
                     espnow_ota_err_name(verr), (unsigned long)b->image_size,
                     (unsigned)b->chip_id, (unsigned)local_chip);
            abort_rx(st, ack_out, verr, 0U);
            *send_ack_out = true;
            return;
        }
        /* Sequential erase avoids multi-second flash stall inside BEGIN ACK window */
        esp_err_t ferr = esp_ota_begin(target, OTA_WITH_SEQUENTIAL_WRITES, &st->handle);
        if (ferr != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(ferr));
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_FLASH, 0U);
            *send_ack_out = true;
            return;
        }
        st->active = true;
        st->first_chunk_checked = false;
        st->target_part = target;
        st->local_chip_id = local_chip;
        st->expected_size = b->image_size;
        st->written_bytes = 0U;
        st->expected_seq = 0U;
        st->total_chunks = b->total_chunks;
        memcpy(st->expected_sha256, b->sha256, ESPNOW_OTA_SHA256_LEN);

        ESP_LOGI(TAG, "OTA BEGIN accepted: ver='%s' size=%lu chunks=%lu -> slot '%s'",
                 b->version, (unsigned long)b->image_size,
                 (unsigned long)b->total_chunks, target->label);
        ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
        ack_out->seq = 0U;
        ack_out->next_offset = 0U;
        *send_ack_out = true;
        return;
    }

    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_DATA && len >= (int)(sizeof(espnow_ota_data_pkt_t) - ESPNOW_OTA_CHUNK_MAX)) {
        const espnow_ota_data_pkt_t *d = (const espnow_ota_data_pkt_t *)data;
        if (!st->active) {
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_STATE, d->seq);
            *send_ack_out = true;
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
            *send_ack_out = true;
            return;
        }
        if (d->seq < st->expected_seq) {
            /* Duplicate already-written chunk: re-ack current progress */
            ESP_LOGW(TAG, "OTA RX dup chunk %" PRIu32 " (exp=%" PRIu32 ", off=%" PRIu32 ") -> re-ACK",
                     d->seq, st->expected_seq, st->written_bytes);
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
            ack_out->seq = d->seq;
            ack_out->next_offset = st->written_bytes;
            *send_ack_out = true;
            return;
        }
        if (d->seq > st->expected_seq || d->offset != st->written_bytes) {
            ESP_LOGW(TAG, "OTA RX out-of-order chunk %" PRIu32 " off=%" PRIu32 " (exp=%" PRIu32 " off=%" PRIu32 ") -> NACK",
                     d->seq, d->offset, st->expected_seq, st->written_bytes);
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_RETRY;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_OFFSET;
            ack_out->seq = st->expected_seq;
            ack_out->next_offset = st->written_bytes;
            *send_ack_out = true;
            return;
        }
        if (!st->first_chunk_checked && d->offset == 0U) {
            espnow_ota_err_t herr = espnow_ota_validate_first_chunk(d->payload, d->payload_len, st->local_chip_id);
            if (herr != ESPNOW_OTA_ERR_NONE) {
                ESP_LOGE(TAG, "OTA image header rejected: %s", espnow_ota_err_name(herr));
                abort_rx(st, ack_out, herr, d->seq);
                *send_ack_out = true;
                return;
            }
            st->first_chunk_checked = true;
        }
        esp_err_t werr = esp_ota_write(st->handle, d->payload, d->payload_len);
        if (werr != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write failed at %lu: %s", (unsigned long)d->offset, esp_err_to_name(werr));
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_FLASH, d->seq);
            *send_ack_out = true;
            return;
        }
        st->written_bytes += d->payload_len;
        st->expected_seq++;
        if ((st->expected_seq & 0x3FU) == 0U || st->written_bytes == st->expected_size) {
            ESP_LOGI(TAG, "OTA RX progress: %" PRIu32 "/%" PRIu32 " KB (chunk %" PRIu32 "/%" PRIu32 ")",
                     st->written_bytes / 1024U, st->expected_size / 1024U,
                     st->expected_seq, st->total_chunks);
        }
        ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
        ack_out->seq = d->seq;
        ack_out->next_offset = st->written_bytes;
        *send_ack_out = true;
        return;
    }

    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_COMMIT && len >= (int)sizeof(espnow_ota_commit_pkt_t)) {
        const espnow_ota_commit_pkt_t *c = (const espnow_ota_commit_pkt_t *)data;
        if (!st->active || st->written_bytes != st->expected_size || c->image_size != st->expected_size) {
            abort_rx(st, ack_out, ESPNOW_OTA_ERR_SIZE, st->expected_seq);
            *send_ack_out = true;
            return;
        }
        esp_err_t eerr = esp_ota_end(st->handle);
        st->active = false;
        if (eerr != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(eerr));
            memset(st, 0, sizeof(*st));
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_FLASH;
            *send_ack_out = true;
            return;
        }
        uint8_t actual_sha[ESPNOW_OTA_SHA256_LEN];
        if (verify_partition_sha256(st->target_part, st->expected_size, actual_sha) != ESP_OK ||
            !espnow_ota_sha256_equal(actual_sha, st->expected_sha256) ||
            !espnow_ota_sha256_equal(c->sha256, st->expected_sha256)) {
            ESP_LOGE(TAG, "OTA SHA-256 verification failed -> keeping active boot slot");
            memset(st, 0, sizeof(*st));
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_HASH;
            *send_ack_out = true;
            return;
        }
        esp_err_t serr = esp_ota_set_boot_partition(st->target_part);
        if (serr != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(serr));
            memset(st, 0, sizeof(*st));
            ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_REJECT;
            ack_out->err_code = (uint8_t)ESPNOW_OTA_ERR_FLASH;
            *send_ack_out = true;
            return;
        }
        uint32_t final_seq = st->expected_seq;
        ESP_LOGI(TAG, "OTA COMMIT verified OK -> boot partition switched to '%s' (rebooting)", st->target_part->label);
        memset(st, 0, sizeof(*st));
        ack_out->status = (uint8_t)ESPNOW_OTA_STATUS_OK;
        ack_out->seq = final_seq;
        ack_out->next_offset = c->image_size;
        *send_ack_out = true;
        *reboot_requested_out = true;
        return;
    }

    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_ABORT) {
        abort_rx(st, ack_out, ESPNOW_OTA_ERR_STATE, st->expected_seq);
        *send_ack_out = true;
    }
}


void ota_mgr_tx_on_ack(ota_mgr_tx_state_t *st, const uint8_t *data, int len) {
    if (!st || !data || len < (int)sizeof(espnow_ota_ack_pkt_t)) return;
    const espnow_ota_ack_pkt_t *ack = (const espnow_ota_ack_pkt_t *)data;
    if (ack->magic != ESPNOW_OTA_MAGIC || ack->msg_type != (uint8_t)ESPNOW_OTA_MSG_ACK) return;
    st->last_ack = *ack;
    st->got_ack = true;
}

void ota_mgr_tx_request_abort(ota_mgr_tx_state_t *st) {
    if (!st) return;
    st->abort_requested = true;
}

static esp_err_t wait_for_ota_ack(ota_mgr_tx_state_t *st, uint32_t expected_seq,
                                   uint32_t timeout_ms, espnow_ota_ack_pkt_t *out) {
    uint32_t waited = 0U;
    while (waited < timeout_ms) {
        if (st->abort_requested) return ESP_ERR_INVALID_STATE;
        if (st->got_ack) {
            espnow_ota_ack_pkt_t a = st->last_ack;
            st->got_ack = false;
            if (a.seq == expected_seq ||
                a.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT ||
                a.status == (uint8_t)ESPNOW_OTA_STATUS_RETRY) {
                if (out) *out = a;
                return ESP_OK;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
        waited += 1U;
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t ota_mgr_tx_begin(ota_mgr_tx_state_t *st,
                           const uint8_t peer_mac[6],
                           uint16_t target_chip_id,
                           uint32_t image_size,
                           uint16_t chunk_size,
                           const uint8_t sha256[ESPNOW_OTA_SHA256_LEN],
                           const char *version_label) {
    if (!st || !peer_mac || !sha256 || image_size == 0U ||
        chunk_size == 0U || chunk_size > ESPNOW_OTA_CHUNK_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(st, 0, sizeof(*st));
    st->active = true;
    memcpy(st->peer_mac, peer_mac, 6);
    st->chip_id = target_chip_id;
    st->chunk_size = chunk_size;
    st->image_size = image_size;
    st->total_chunks = (image_size + (uint32_t)chunk_size - 1U) / (uint32_t)chunk_size;
    st->sent_bytes = 0U;
    st->next_seq = 0U;
    memcpy(st->sha256, sha256, ESPNOW_OTA_SHA256_LEN);
    snprintf(st->version, sizeof(st->version), "%s", version_label ? version_label : "espnow-ota");

    espnow_ota_begin_pkt_t begin = {
        .magic = ESPNOW_OTA_MAGIC,
        .msg_type = (uint8_t)ESPNOW_OTA_MSG_BEGIN,
        .chip_id = st->chip_id,
        .chunk_size = st->chunk_size,
        .image_size = st->image_size,
        .total_chunks = st->total_chunks,
    };
    memcpy(begin.sha256, st->sha256, ESPNOW_OTA_SHA256_LEN);
    snprintf(begin.version, sizeof(begin.version), "%s", st->version);

    espnow_ota_ack_pkt_t ack = {0};
    for (int attempt = 0; attempt < 5 && !st->abort_requested; attempt++) {
        st->got_ack = false;
        esp_now_send(peer_mac, (const uint8_t *)&begin, sizeof(begin));
        if (wait_for_ota_ack(st, 0U, 500U, &ack) == ESP_OK) {
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT) {
                ESP_LOGE(TAG, "OTA BEGIN rejected by peer: err=%s",
                         espnow_ota_err_name((espnow_ota_err_t)ack.err_code));
                st->active = false;
                return ESP_ERR_INVALID_STATE;
            }
            return ESP_OK;
        }
    }
    ESP_LOGE(TAG, "OTA BEGIN timed out");
    st->active = false;
    return ESP_ERR_TIMEOUT;
}

esp_err_t ota_mgr_tx_send_chunk(ota_mgr_tx_state_t *st,
                                uint32_t seq,
                                const uint8_t *payload,
                                uint16_t payload_len,
                                uint32_t *next_offset_out) {
    if (!st || !st->active || !payload || payload_len == 0U || payload_len > st->chunk_size) {
        return ESP_ERR_INVALID_ARG;
    }
    if (seq != st->next_seq) {
        return ESP_ERR_INVALID_STATE;
    }

    s_tx_pkt.magic = ESPNOW_OTA_MAGIC;
    s_tx_pkt.msg_type = (uint8_t)ESPNOW_OTA_MSG_DATA;
    s_tx_pkt.reserved = 0U;
    s_tx_pkt.payload_len = payload_len;
    s_tx_pkt.seq = seq;
    s_tx_pkt.offset = st->sent_bytes;
    s_tx_pkt.crc32 = espnow_ota_crc32(payload, payload_len);
    memcpy(s_tx_pkt.payload, payload, payload_len);
    size_t wire_len = offsetof(espnow_ota_data_pkt_t, payload) + payload_len;

    espnow_ota_ack_pkt_t ack = {0};
    for (int retry = 0; retry < 8 && !st->abort_requested; retry++) {
        st->got_ack = false;
        esp_err_t serr = esp_now_send(st->peer_mac, (const uint8_t *)&s_tx_pkt, wire_len);
        if (serr != ESP_OK) {
            ESP_LOGW(TAG, "OTA TX chunk %" PRIu32 " esp_now_send err=%s (retry %d/8)",
                     seq, esp_err_to_name(serr), retry + 1);
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }
        esp_err_t werr = wait_for_ota_ack(st, seq, 350U, &ack);
        if (werr == ESP_OK) {
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_REJECT) {
                ESP_LOGE(TAG, "OTA chunk %" PRIu32 " rejected: %s",
                         seq, espnow_ota_err_name((espnow_ota_err_t)ack.err_code));
                st->active = false;
                return ESP_ERR_INVALID_STATE;
            }
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_OK &&
                ack.next_offset >= st->sent_bytes + payload_len) {
                st->sent_bytes += payload_len;
                st->next_seq++;
                if ((st->next_seq & 0x3FU) == 0U || st->sent_bytes == st->image_size) {
                    ESP_LOGI(TAG, "OTA TX progress: %" PRIu32 "/%" PRIu32 " KB (chunk %" PRIu32 "/%" PRIu32 ")",
                             st->sent_bytes / 1024U, st->image_size / 1024U,
                             st->next_seq, st->total_chunks);
                }
                if (next_offset_out) *next_offset_out = st->sent_bytes;
                return ESP_OK;
            }
            ESP_LOGW(TAG, "OTA TX chunk %" PRIu32 " NACK status=%u err=%s rx_seq=%" PRIu32 " rx_off=%" PRIu32 " (retry %d/8)",
                     seq, (unsigned)ack.status, espnow_ota_err_name((espnow_ota_err_t)ack.err_code),
                     ack.seq, ack.next_offset, retry + 1);
        } else {
            ESP_LOGW(TAG, "OTA TX chunk %" PRIu32 " ACK timeout (retry %d/8)", seq, retry + 1);
        }
    }
    ESP_LOGE(TAG, "OTA chunk %" PRIu32 " failed after 8 retries", seq);
    return ESP_ERR_TIMEOUT;
}

esp_err_t ota_mgr_tx_commit(ota_mgr_tx_state_t *st) {
    if (!st || !st->active || st->sent_bytes != st->image_size) {
        return ESP_ERR_INVALID_STATE;
    }
    espnow_ota_commit_pkt_t commit = {
        .magic = ESPNOW_OTA_MAGIC,
        .msg_type = (uint8_t)ESPNOW_OTA_MSG_COMMIT,
        .image_size = st->image_size,
    };
    memcpy(commit.sha256, st->sha256, ESPNOW_OTA_SHA256_LEN);

    espnow_ota_ack_pkt_t ack = {0};
    for (int attempt = 0; attempt < 5; attempt++) {
        st->got_ack = false;
        esp_now_send(st->peer_mac, (const uint8_t *)&commit, sizeof(commit));
        if (wait_for_ota_ack(st, st->next_seq, 2500U, &ack) == ESP_OK) {
            st->active = false;
            if (ack.status == (uint8_t)ESPNOW_OTA_STATUS_OK) {
                ESP_LOGI(TAG, "OTA COMMIT verified by peer");
                return ESP_OK;
            }
            ESP_LOGE(TAG, "OTA COMMIT rejected by peer: %s",
                     espnow_ota_err_name((espnow_ota_err_t)ack.err_code));
            return ESP_ERR_INVALID_STATE;
        }
    }
    st->active = false;
    return ESP_ERR_TIMEOUT;
}

void ota_mgr_tx_abort(ota_mgr_tx_state_t *st) {
    if (!st) return;
    st->abort_requested = true;
    if (st->active) {
        espnow_ota_ack_pkt_t abort_pkt = {
            .magic = ESPNOW_OTA_MAGIC,
            .msg_type = (uint8_t)ESPNOW_OTA_MSG_ABORT,
        };
        esp_now_send(st->peer_mac, (const uint8_t *)&abort_pkt, sizeof(abort_pkt));
        st->active = false;
    }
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

    esp_err_t err = ota_mgr_tx_begin(st, peer_mac, detect_local_chip_id(),
                                     img_size, (uint16_t)ESPNOW_OTA_CHUNK_MAX,
                                     sha, version_label ? version_label : "running");
    if (err != ESP_OK) return err;

    uint8_t chunk[ESPNOW_OTA_CHUNK_MAX];
    while (st->sent_bytes < img_size && !st->abort_requested) {
        uint16_t n = (img_size - st->sent_bytes > st->chunk_size)
                         ? st->chunk_size
                         : (uint16_t)(img_size - st->sent_bytes);
        if (esp_partition_read(src_part, st->sent_bytes, chunk, n) != ESP_OK) {
            ota_mgr_tx_abort(st);
            return ESP_FAIL;
        }
        err = ota_mgr_tx_send_chunk(st, st->next_seq, chunk, n, NULL);
        if (err != ESP_OK) {
            ota_mgr_tx_abort(st);
            return err;
        }
        if ((st->next_seq & 0x3FU) == 0U || st->sent_bytes == img_size) {
            ESP_LOGI(TAG, "OTA TX progress: %" PRIu32 "/%" PRIu32 " KB",
                     st->sent_bytes / 1024U, img_size / 1024U);
        }
    }

    if (st->abort_requested) {
        ota_mgr_tx_abort(st);
        return ESP_ERR_INVALID_STATE;
    }
    return ota_mgr_tx_commit(st);
}

#endif /* ESP_PLATFORM */
