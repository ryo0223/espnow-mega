// SPDX-License-Identifier: Apache-2.0
#include "ota_proto.h"

#include <string.h>

uint32_t espnow_ota_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    if (!data) return 0U;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

espnow_ota_err_t espnow_ota_validate_begin(const espnow_ota_begin_pkt_t *pkt,
                                           uint32_t partition_size,
                                           uint16_t local_chip_id) {
    if (!pkt) return ESPNOW_OTA_ERR_STATE;
    if (pkt->magic != ESPNOW_OTA_MAGIC || pkt->msg_type != (uint8_t)ESPNOW_OTA_MSG_BEGIN) {
        return ESPNOW_OTA_ERR_MAGIC;
    }
    if (pkt->image_size == 0U || partition_size == 0U || pkt->image_size > partition_size) {
        return ESPNOW_OTA_ERR_SIZE;
    }
    if (pkt->chunk_size == 0U || pkt->chunk_size > ESPNOW_OTA_CHUNK_MAX) {
        return ESPNOW_OTA_ERR_SIZE;
    }
    if (local_chip_id != 0U && pkt->chip_id != 0U && pkt->chip_id != local_chip_id) {
        return ESPNOW_OTA_ERR_CHIP;
    }
    uint32_t expected_chunks = (pkt->image_size + (uint32_t)pkt->chunk_size - 1U) / (uint32_t)pkt->chunk_size;
    if (pkt->total_chunks != expected_chunks) {
        return ESPNOW_OTA_ERR_SIZE;
    }
    return ESPNOW_OTA_ERR_NONE;
}

espnow_ota_err_t espnow_ota_validate_first_chunk(const uint8_t *data,
                                                 size_t len,
                                                 uint16_t expected_chip_id) {
    if (!data || len < 4U) {
        return ESPNOW_OTA_ERR_SIZE;
    }
    if (data[0] != ESPNOW_OTA_APP_MAGIC) {
        return ESPNOW_OTA_ERR_APP_MAGIC;
    }
    /* ESP-IDF esp_image_header_t: byte 0 = 0xE9 magic, bytes 12..13 = chip_id (LE uint16_t,
     * e.g. 0x0009 = ESP32-S3, 0x000D = ESP32-C6, matching CONFIG_IDF_FIRMWARE_CHIP_ID). */
    if (len >= 14U && expected_chip_id != 0U) {
        uint16_t hdr_chip = (uint16_t)data[12] | ((uint16_t)data[13] << 8);
        if (hdr_chip != expected_chip_id) {
            return ESPNOW_OTA_ERR_CHIP;
        }
    }
    return ESPNOW_OTA_ERR_NONE;
}

bool espnow_ota_sha256_equal(const uint8_t a[ESPNOW_OTA_SHA256_LEN],
                             const uint8_t b[ESPNOW_OTA_SHA256_LEN]) {
    if (!a || !b) return false;
    uint8_t diff = 0U;
    for (size_t i = 0; i < ESPNOW_OTA_SHA256_LEN; i++) {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return (diff == 0U);
}

static int b64_val(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return 26 + (c - 'a');
    if (c >= '0' && c <= '9') return 52 + (c - '0');
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

int espnow_ota_b64_decode(const char *in, uint8_t *out, size_t out_max) {
    if (!in || !out) return -1;
    size_t len = strlen(in);
    if (len == 0U || (len & 3U) != 0U) return -1;
    size_t pos = 0U;
    for (size_t i = 0; i < len; i += 4U) {
        int v0 = b64_val(in[i]);
        int v1 = b64_val(in[i + 1U]);
        int v2 = (in[i + 2U] == '=') ? -2 : b64_val(in[i + 2U]);
        int v3 = (in[i + 3U] == '=') ? -2 : b64_val(in[i + 3U]);
        if (v0 < 0 || v1 < 0 || v2 == -1 || v3 == -1) return -1;
        if (v2 == -2 && v3 != -2) return -1;
        if ((v2 == -2 || v3 == -2) && (i + 4U != len)) return -1;

        uint32_t tri = ((uint32_t)v0 << 18) | ((uint32_t)v1 << 12) |
                       ((v2 >= 0 ? (uint32_t)v2 : 0U) << 6) |
                       (v3 >= 0 ? (uint32_t)v3 : 0U);
        if (pos >= out_max) return -1;
        out[pos++] = (uint8_t)((tri >> 16) & 0xFFU);
        if (v2 >= 0) {
            if (pos >= out_max) return -1;
            out[pos++] = (uint8_t)((tri >> 8) & 0xFFU);
        }
        if (v3 >= 0) {
            if (pos >= out_max) return -1;
            out[pos++] = (uint8_t)(tri & 0xFFU);
        }
    }
    return (int)pos;
}

static int ota_hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool espnow_ota_parse_sha256_hex(const char *hex, uint8_t out[ESPNOW_OTA_SHA256_LEN]) {
    if (!hex || !out) return false;
    for (size_t i = 0; i < ESPNOW_OTA_SHA256_LEN; i++) {
        int hi = ota_hex_val(hex[i * 2U]);
        int lo = ota_hex_val(hex[i * 2U + 1U]);
        if (hi < 0 || lo < 0) return false;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return hex[ESPNOW_OTA_SHA256_LEN * 2U] == '\0';
}

const char *espnow_ota_err_name(espnow_ota_err_t err) {
    switch (err) {
        case ESPNOW_OTA_ERR_NONE:      return "OK";
        case ESPNOW_OTA_ERR_MAGIC:     return "BAD_MAGIC";
        case ESPNOW_OTA_ERR_SIZE:      return "BAD_SIZE";
        case ESPNOW_OTA_ERR_CHIP:      return "CHIP_MISMATCH";
        case ESPNOW_OTA_ERR_APP_MAGIC: return "BAD_APP_MAGIC";
        case ESPNOW_OTA_ERR_HASH:      return "SHA256_MISMATCH";
        case ESPNOW_OTA_ERR_FLASH:     return "FLASH_ERR";
        case ESPNOW_OTA_ERR_OFFSET:    return "BAD_OFFSET";
        case ESPNOW_OTA_ERR_STATE:     return "BAD_STATE";
        default:                       return "UNKNOWN";
    }
}

void espnow_ota_rx_ring_init(espnow_ota_rx_ring_t *r) {
    if (!r) return;
    memset(r, 0, sizeof(*r));
}

bool espnow_ota_rx_ring_push(espnow_ota_rx_ring_t *r, const uint8_t src_mac[6],
                             const uint8_t *data, size_t len) {
    if (!r || !src_mac || !data || len == 0U || len > sizeof(espnow_ota_data_pkt_t)) {
        return false;
    }
    if (r->count >= ESPNOW_OTA_RX_RING_DEPTH) {
        r->dropped++;
        return false;
    }
    espnow_ota_rx_item_t *slot = &r->items[r->tail];
    memcpy(slot->src_mac, src_mac, 6);
    memcpy(slot->data, data, len);
    slot->len = (uint16_t)len;
    r->tail = (uint8_t)((r->tail + 1U) % ESPNOW_OTA_RX_RING_DEPTH);
    r->count++;
    return true;
}

bool espnow_ota_rx_ring_pop(espnow_ota_rx_ring_t *r, espnow_ota_rx_item_t *out) {
    if (!r || !out || r->count == 0U) {
        return false;
    }
    *out = r->items[r->head];
    r->head = (uint8_t)((r->head + 1U) % ESPNOW_OTA_RX_RING_DEPTH);
    r->count--;
    return true;
}
