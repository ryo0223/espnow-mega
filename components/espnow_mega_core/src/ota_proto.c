// SPDX-License-Identifier: Apache-2.0
#include "ota_proto.h"

#include <string.h>

/* 256-entry IEEE 802.3 CRC-32 lookup table (~8x faster than bit-by-bit on ESP32-C6/S3). */
static uint32_t s_crc32_tab[256];
static bool     s_crc32_tab_init = false;

static void ota_crc32_init_tab(void) {
    if (s_crc32_tab_init) return;
    for (uint32_t i = 0U; i < 256U; i++) {
        uint32_t c = i;
        for (int b = 0; b < 8; b++) {
            c = (c & 1U) ? ((c >> 1) ^ 0xEDB88320U) : (c >> 1);
        }
        s_crc32_tab[i] = c;
    }
    s_crc32_tab_init = true;
}

uint32_t espnow_ota_crc32(const uint8_t *data, size_t len) {
    if (!data) return 0U;
    if (!s_crc32_tab_init) ota_crc32_init_tab();
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc = s_crc32_tab[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8);
    }
    return ~crc;
}

uint32_t espnow_ota_aligned_erase_size(uint32_t image_size) {
    if (image_size == 0U || image_size > (UINT32_MAX - (ESPNOW_OTA_FLASH_SEC_SZ - 1U))) {
        return 0U;
    }
    return (image_size + (ESPNOW_OTA_FLASH_SEC_SZ - 1U)) & ~(ESPNOW_OTA_FLASH_SEC_SZ - 1U);
}

espnow_ota_err_t espnow_ota_validate_begin(const espnow_ota_begin_pkt_t *pkt,
                                           uint32_t partition_size,
                                           uint16_t local_chip_id) {
    if (!pkt) return ESPNOW_OTA_ERR_STATE;
    if (pkt->magic != ESPNOW_OTA_MAGIC || pkt->msg_type != (uint8_t)ESPNOW_OTA_MSG_BEGIN) {
        return ESPNOW_OTA_ERR_MAGIC;
    }
    uint32_t erase_sz = espnow_ota_aligned_erase_size(pkt->image_size);
    if (erase_sz == 0U || partition_size == 0U || erase_sz > partition_size) {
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

uint8_t espnow_ota_clamp_window(uint32_t requested) {
    if (requested == 0U) return (uint8_t)ESPNOW_OTA_WIN_DEFAULT;
    if (requested > ESPNOW_OTA_WIN_MAX) return (uint8_t)ESPNOW_OTA_WIN_MAX;
    return (uint8_t)requested;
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

uint16_t espnow_ota_rx_ring_free(const espnow_ota_rx_ring_t *r) {
    if (!r || r->count >= ESPNOW_OTA_RX_RING_DEPTH) return 0U;
    return (uint16_t)(ESPNOW_OTA_RX_RING_DEPTH - r->count);
}

void espnow_ota_tx_win_init(espnow_ota_tx_win_t *w, uint16_t chunk_size, uint8_t win_size) {
    if (!w) return;
    memset(w, 0, sizeof(*w));
    w->chunk_size = (chunk_size == 0U || chunk_size > ESPNOW_OTA_CHUNK_MAX)
                        ? (uint16_t)ESPNOW_OTA_CHUNK_MAX
                        : chunk_size;
    w->win_size = espnow_ota_clamp_window(win_size);
    /* Start conservatively at min(ESPNOW_OTA_WIN_DEFAULT, win_size); AIMD grows on clean ACKs */
    w->cwnd = (w->win_size < ESPNOW_OTA_WIN_DEFAULT) ? w->win_size : (uint8_t)ESPNOW_OTA_WIN_DEFAULT;
    w->ssthresh = w->win_size;
    w->rx_free = (uint16_t)ESPNOW_OTA_RX_RING_DEPTH;
}

void espnow_ota_tx_win_set_rx_free(espnow_ota_tx_win_t *w, uint16_t rx_free) {
    if (!w) return;
    w->rx_free = rx_free;
}

uint32_t espnow_ota_tx_win_eff_window(const espnow_ota_tx_win_t *w) {
    if (!w) return 0U;
    uint32_t lim = (w->cwnd < w->win_size) ? (uint32_t)w->cwnd : (uint32_t)w->win_size;
    if (lim == 0U) lim = 1U;
    /* Respect peer RX ring free slots while keeping >=1 probe slot to avoid deadlock */
    uint32_t peer_lim = (w->rx_free > 0U) ? (uint32_t)w->rx_free : 1U;
    return (peer_lim < lim) ? peer_lim : lim;
}

void espnow_ota_tx_win_on_loss(espnow_ota_tx_win_t *w, int64_t now_us) {
    if (!w) return;
    w->last_loss_us = now_us;
    w->clean_acks = 0U;
    /* At most one multiplicative decrease per loss recovery epoch */
    if (w->base_seq >= w->loss_recover_seq) {
        uint8_t half = (uint8_t)(w->cwnd / 2U);
        if (half < 1U) half = 1U;
        w->ssthresh = half;
        w->cwnd = half;
        w->loss_recover_seq = w->next_seq;
    }
}

uint32_t espnow_ota_tx_win_in_flight(const espnow_ota_tx_win_t *w) {
    if (!w || w->next_seq < w->base_seq) return 0U;
    return w->next_seq - w->base_seq;
}

bool espnow_ota_tx_win_can_push(const espnow_ota_tx_win_t *w) {
    if (!w) return false;
    return espnow_ota_tx_win_in_flight(w) < espnow_ota_tx_win_eff_window(w);
}

espnow_ota_tx_slot_t *espnow_ota_tx_win_push(espnow_ota_tx_win_t *w,
                                             uint32_t seq,
                                             const uint8_t *payload,
                                             uint16_t payload_len,
                                             uint32_t crc32,
                                             int64_t now_us) {
    if (!w || !payload || payload_len == 0U || payload_len > w->chunk_size) {
        return NULL;
    }
    if (seq != w->next_seq || !espnow_ota_tx_win_can_push(w)) {
        return NULL;
    }
    espnow_ota_tx_slot_t *slot = &w->slots[seq % ESPNOW_OTA_WIN_MAX];
    slot->occupied = true;
    slot->acked = false;
    slot->retries = 0U;
    slot->payload_len = payload_len;
    slot->seq = seq;
    slot->offset = w->pushed_bytes;
    slot->crc32 = crc32;
    slot->last_tx_us = now_us;
    memcpy(slot->payload, payload, payload_len);
    w->pushed_bytes += (uint32_t)payload_len;
    w->next_seq++;
    return slot;
}

uint32_t espnow_ota_tx_win_on_ack(espnow_ota_tx_win_t *w,
                                  uint32_t next_offset,
                                  uint16_t sack_mask) {
    if (!w) return 0U;
    uint32_t retired = 0U;
    while (w->base_seq < w->next_seq) {
        espnow_ota_tx_slot_t *slot = &w->slots[w->base_seq % ESPNOW_OTA_WIN_MAX];
        if (!slot->occupied) break;
        if ((slot->offset + (uint32_t)slot->payload_len) <= next_offset) {
            slot->occupied = false;
            slot->acked = true;
            w->base_seq++;
            retired++;
        } else {
            break;
        }
    }
    if (next_offset > w->acked_bytes) {
        w->acked_bytes = next_offset;
    }
    /* AIMD growth: slow-start (+1 per cwnd) below ssthresh, additive (+1 per 2*cwnd) at/above ssthresh */
    if (retired > 0U && w->base_seq >= w->loss_recover_seq && w->cwnd < w->win_size) {
        uint32_t acc = (uint32_t)w->clean_acks + retired;
        uint32_t mult = (w->cwnd < w->ssthresh) ? 1U : 2U;
        uint32_t thresh = (uint32_t)w->cwnd * mult;
        if (thresh < 2U) thresh = 2U;
        if (acc >= thresh) {
            w->cwnd++;
            w->clean_acks = 0U;
        } else {
            w->clean_acks = (uint16_t)acc;
        }
    }
    /* Apply optional SACK bitmap for slots strictly beyond base_seq */
    if (sack_mask != 0U) {
        for (uint32_t i = 0U; i < 16U; i++) {
            if ((sack_mask & (uint16_t)(1U << i)) == 0U) continue;
            uint32_t s = w->base_seq + 1U + i;
            if (s >= w->next_seq) break;
            espnow_ota_tx_slot_t *slot = &w->slots[s % ESPNOW_OTA_WIN_MAX];
            if (slot->occupied && slot->seq == s) {
                slot->acked = true;
            }
        }
    }
    return retired;
}

espnow_ota_tx_slot_t *espnow_ota_tx_win_next_retry(espnow_ota_tx_win_t *w,
                                                   int64_t now_us,
                                                   int64_t rto_us,
                                                   bool force_immediate,
                                                   int64_t min_gap_us) {
    if (!w) return NULL;
    for (uint32_t s = w->base_seq; s < w->next_seq; s++) {
        espnow_ota_tx_slot_t *slot = &w->slots[s % ESPNOW_OTA_WIN_MAX];
        if (!slot->occupied || slot->acked) continue;
        int64_t age = now_us - slot->last_tx_us;
        /* Slots sent before a loss event were discarded by in-order RX: fast-retransmit after min_gap_us */
        bool stale_post_loss = (w->last_loss_us > 0LL) && (slot->last_tx_us < w->last_loss_us);
        if (force_immediate || stale_post_loss) {
            if (age >= min_gap_us) return slot;
        } else {
            if (age >= rto_us) return slot;
        }
    }
    return NULL;
}

static size_t ota_auth_flag_offset(uint8_t msg_type) {
    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_BEGIN) {
        return offsetof(espnow_ota_begin_pkt_t, reserved);
    }
    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_COMMIT) {
        return offsetof(espnow_ota_commit_pkt_t, reserved);
    }
    return offsetof(espnow_ota_ack_pkt_t, reserved);
}

size_t espnow_ota_auth_append(const uint8_t psk[MEGA_AUTH_PSK_LEN],
                              const char *domain,
                              uint8_t *buf, size_t base_len, size_t buf_cap,
                              uint64_t nonce) {
    if (!psk || !domain || !buf || base_len < 8U || (base_len + ESPNOW_OTA_AUTH_TRAILER_LEN) > buf_cap) {
        return 0U;
    }
    size_t foff = ota_auth_flag_offset(buf[4]);
    if (foff >= base_len) return 0U;
    buf[foff] |= ESPNOW_OTA_FLAG_AUTH;

    uint8_t nonce_le[MEGA_AUTH_NONCE_LEN];
    for (size_t i = 0U; i < MEGA_AUTH_NONCE_LEN; i++) {
        nonce_le[i] = (uint8_t)((nonce >> (i * 8U)) & 0xFFU);
    }
    memcpy(buf + base_len, nonce_le, MEGA_AUTH_NONCE_LEN);
    uint8_t tag[MEGA_AUTH_TAG_LEN];
    mega_auth_compute_tag(psk, domain, buf, base_len, nonce_le, MEGA_AUTH_NONCE_LEN, tag);
    memcpy(buf + base_len + MEGA_AUTH_NONCE_LEN, tag, MEGA_AUTH_TAG_LEN);
    return base_len + ESPNOW_OTA_AUTH_TRAILER_LEN;
}

bool espnow_ota_auth_verify(const uint8_t psk[MEGA_AUTH_PSK_LEN],
                            const char *domain,
                            const uint8_t *buf, size_t total_len, size_t base_len,
                            uint64_t *nonce_out) {
    if (!psk || !domain || !buf || base_len < 8U ||
        total_len < (base_len + ESPNOW_OTA_AUTH_TRAILER_LEN)) {
        return false;
    }
    size_t foff = ota_auth_flag_offset(buf[4]);
    if (foff >= base_len || (buf[foff] & ESPNOW_OTA_FLAG_AUTH) == 0U) {
        return false;
    }
    const uint8_t *nonce_le = buf + base_len;
    const uint8_t *rx_tag   = buf + base_len + MEGA_AUTH_NONCE_LEN;
    uint8_t expect_tag[MEGA_AUTH_TAG_LEN];
    mega_auth_compute_tag(psk, domain, buf, base_len, nonce_le, MEGA_AUTH_NONCE_LEN, expect_tag);
    if (!mega_auth_ct_equal(rx_tag, expect_tag, MEGA_AUTH_TAG_LEN)) {
        return false;
    }
    if (nonce_out) {
        uint64_t n = 0U;
        for (size_t i = 0U; i < MEGA_AUTH_NONCE_LEN; i++) {
            n |= ((uint64_t)nonce_le[i]) << (i * 8U);
        }
        *nonce_out = n;
    }
    return true;
}

void espnow_ota_ctrl_retry_init(espnow_ota_ctrl_retry_t *r,
                                int64_t now_us,
                                int64_t retry_interval_us,
                                int64_t timeout_us) {
    if (!r) return;
    r->start_us            = now_us;
    r->last_tx_us          = now_us;
    r->next_tx_us          = now_us;
    r->retry_interval_us   = (retry_interval_us > 0LL) ? retry_interval_us : 100000LL;
    r->timeout_us          = (timeout_us > 0LL) ? timeout_us : r->retry_interval_us;
    r->attempts            = 0U;
    r->fallback_suppressed = false;
}

bool espnow_ota_ctrl_retry_expired(const espnow_ota_ctrl_retry_t *r, int64_t now_us) {
    if (!r) return true;
    return (now_us - r->start_us) >= r->timeout_us;
}

bool espnow_ota_ctrl_retry_should_tx(const espnow_ota_ctrl_retry_t *r, int64_t now_us) {
    if (!r || espnow_ota_ctrl_retry_expired(r, now_us)) return false;
    if (r->attempts == 0U) return true;
    return now_us >= r->next_tx_us;
}

bool espnow_ota_ctrl_retry_should_fallback(const espnow_ota_ctrl_retry_t *r, uint32_t fallback_at) {
    if (!r || r->fallback_suppressed || fallback_at == 0U) return false;
    return r->attempts >= fallback_at;
}

void espnow_ota_ctrl_retry_mark_tx(espnow_ota_ctrl_retry_t *r, int64_t now_us) {
    if (!r) return;
    r->last_tx_us = now_us;
    r->next_tx_us = now_us + r->retry_interval_us;
    r->attempts++;
}

void espnow_ota_ctrl_retry_defer(espnow_ota_ctrl_retry_t *r, int64_t now_us, int64_t defer_us) {
    if (!r) return;
    int64_t step = (defer_us > r->retry_interval_us) ? defer_us : r->retry_interval_us;
    int64_t target = now_us + step;
    if (target > r->next_tx_us) {
        r->next_tx_us = target;
    }
    r->fallback_suppressed = true;
}

uint32_t espnow_ota_ctrl_retry_wait_ms(const espnow_ota_ctrl_retry_t *r, int64_t now_us) {
    if (!r) return 0U;
    int64_t rem_total = r->timeout_us - (now_us - r->start_us);
    if (rem_total <= 0LL) return 0U;
    if (r->attempts == 0U) return 0U;
    int64_t rem_next = r->next_tx_us - now_us;
    if (rem_next <= 0LL) return 0U;
    int64_t wait_us = (rem_next < rem_total) ? rem_next : rem_total;
    uint32_t ms = (uint32_t)((wait_us + 999LL) / 1000LL);
    return (ms == 0U) ? 1U : ms;
}
