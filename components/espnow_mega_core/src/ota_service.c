// SPDX-License-Identifier: Apache-2.0
#include "ota_service.h"
#include "ota_proto.h"

#include <string.h>

bool ota_service_is_ota_frame(const uint8_t *data, int len, uint8_t *msg_type_out) {
    if (!data || len < 8) {
        return false;
    }
    uint32_t magic = 0U;
    memcpy(&magic, data, sizeof(magic));
    if (magic != ESPNOW_OTA_MAGIC) {
        return false;
    }
    if (msg_type_out) {
        *msg_type_out = data[4];
    }
    return true;
}

#ifdef ESP_PLATFORM

#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "soc/soc_caps.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "driver/usb_serial_jtag.h"
#endif

#include "ota_mgr.h"
#include "espnow_mega_send.h"
#include "rt_cfg.h"

static const char *OTA_SVC_TAG = "ota_svc";
#define OTA_RX_STALE_TIMEOUT_US (20000000LL)

static ota_service_cfg_t    s_cfg = {0};
static ota_mgr_rx_state_t   s_ota_rx = {0};
static ota_mgr_tx_state_t   s_ota_tx = {0};
static espnow_ota_rx_ring_t s_ota_rx_ring;
static portMUX_TYPE         s_ota_rx_mux = portMUX_INITIALIZER_UNLOCKED;
static atomic_bool          s_ota_rx_overflow = false;
static atomic_bool          s_ota_rx_busy = false;
static atomic_bool          s_ota_tx_starting = false;
static uint8_t              s_ota_rx_ovf_mac[6];
static int64_t              s_ota_rx_last_rx_us = 0;
static TaskHandle_t         s_ota_rx_task = NULL;
static bool                 s_started = false;

static uint8_t ota_svc_active_channel(void) {
    if (s_cfg.get_channel) {
        uint8_t ch = s_cfg.get_channel();
        if (ch >= 1U && ch <= 13U) {
            return ch;
        }
    }
    uint8_t ch = 0U;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&ch, &sec) == ESP_OK && ch >= 1U && ch <= 13U) {
        return ch;
    }
    return 11U;
}

static void ota_svc_ensure_peer(const uint8_t mac[6], uint8_t ch) {
    if (!mac) return;
    esp_now_peer_info_t peer = {0};
    if (esp_now_is_peer_exist(mac)) {
        if (ch >= 1U && ch <= 13U && esp_now_get_peer(mac, &peer) == ESP_OK && peer.channel != ch) {
            uint8_t old_ch = peer.channel;
            peer.channel = ch;
            esp_err_t merr = esp_now_mod_peer(&peer);
            ESP_LOGW(OTA_SVC_TAG, "OTA synced peer channel %u -> %u (%s)",
                     (unsigned)old_ch, (unsigned)ch, esp_err_to_name(merr));
        }
        return;
    }
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = ch;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) {
        esp_now_rate_config_t rc = {
            .phymode = WIFI_PHY_MODE_11G,
            .rate = WIFI_PHY_RATE_6M,
            .ersu = false,
            .dcm = false,
        };
        (void)esp_now_set_peer_rate_config(mac, &rc);
    }
}

static void ota_svc_rx_send_ack(const uint8_t src_mac[6], const espnow_ota_ack_pkt_t *ack, uint64_t ack_nonce) {
    ota_svc_ensure_peer(src_mac, ota_svc_active_channel());
    uint8_t wire[sizeof(espnow_ota_ack_pkt_t) + ESPNOW_OTA_AUTH_TRAILER_LEN];
    size_t wlen = ota_mgr_sign_ack_nonce(ack_nonce, ack, wire, sizeof(wire));
    if (wlen > 0U) {
        esp_err_t err = ESP_OK;
        for (int tries = 0; tries < 3; tries++) {
            err = espnow_mega_send(src_mac, wire, wlen);
            if (err == ESP_OK) return;
            if (err != ESP_ERR_ESPNOW_NO_MEM) break;
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        ESP_LOGW(OTA_SVC_TAG, "OTA RX ACK send failed: %s (status=%u seq=%lu)",
                 esp_err_to_name(err), (unsigned)ack->status, (unsigned long)ack->seq);
    }
}

static void ota_svc_rx_worker_task(void *arg) {
    (void)arg;
    static espnow_ota_rx_item_t item;
    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));

        portENTER_CRITICAL(&s_ota_rx_mux);
        int64_t stale_last_us = s_ota_rx_last_rx_us;
        portEXIT_CRITICAL(&s_ota_rx_mux);
        if (s_ota_rx.active && stale_last_us != 0 &&
            (esp_timer_get_time() - stale_last_us) > OTA_RX_STALE_TIMEOUT_US) {
            ESP_LOGW(OTA_SVC_TAG, "OTA RX stale timeout (20s) -> aborting and resuming link");
            ota_mgr_rx_abort(&s_ota_rx);
            portENTER_CRITICAL(&s_ota_rx_mux);
            s_ota_rx_last_rx_us = 0;
            portEXIT_CRITICAL(&s_ota_rx_mux);
            (void)atomic_exchange_explicit(&s_ota_rx_overflow, false, memory_order_acq_rel);
            continue;
        }

        bool has_deferred_ack = false;
        uint32_t coalesced_cnt = 0U;
        uint64_t deferred_nonce = 0U;
        espnow_ota_ack_pkt_t deferred_ack = {0};
        uint8_t deferred_mac[6] = {0};

        while (1) {
            bool got = false;
            uint16_t rx_free = 0U;
            portENTER_CRITICAL(&s_ota_rx_mux);
            got = espnow_ota_rx_ring_pop(&s_ota_rx_ring, &item);
            rx_free = espnow_ota_rx_ring_free(&s_ota_rx_ring);
            portEXIT_CRITICAL(&s_ota_rx_mux);
            if (!got) break;

            espnow_ota_ack_pkt_t ack = {0};
            bool send_ack = false;
            bool reboot_req = false;
            bool coalesce_ok = false;
            uint64_t prev_nonce = s_ota_rx.auth_nonce;
            atomic_store_explicit(&s_ota_rx_busy, true, memory_order_release);
            if (s_cfg.on_activity) s_cfg.on_activity();
            bool is_begin = (item.len >= 5U && item.data[4] == (uint8_t)ESPNOW_OTA_MSG_BEGIN);
            if (is_begin) {
                ota_svc_ensure_peer(item.src_mac, ota_svc_active_channel());
            }
            ota_mgr_rx_on_packet(&s_ota_rx, item.src_mac, item.data, (int)item.len,
                                 &ack, &send_ack, &reboot_req, &coalesce_ok);
            if (is_begin && send_ack && ack.status == (uint8_t)ESPNOW_OTA_STATUS_OK) {
                /* Bond peer MAC across post-OTA reboot so cross-mode remote_cfg works immediately */
                (void)rt_cfg_save_last_peer_mac(item.src_mac);
            }
            if (s_cfg.on_activity) s_cfg.on_activity();
            atomic_store_explicit(&s_ota_rx_busy, false, memory_order_release);
            uint64_t ack_nonce = (s_ota_rx.auth_nonce != 0U) ? s_ota_rx.auth_nonce : prev_nonce;

            if (send_ack) {
                bool ring_empty = false;
                portENTER_CRITICAL(&s_ota_rx_mux);
                rx_free = espnow_ota_rx_ring_free(&s_ota_rx_ring);
                ring_empty = (s_ota_rx_ring.count == 0U);
                portEXIT_CRITICAL(&s_ota_rx_mux);
                ack.rx_free = rx_free;

                /* Coalesce up to 4 chunks per ACK while RX ring has >25% headroom (cuts RF ACK overhead 2x) */
                if (coalesce_ok && !ring_empty && coalesced_cnt < 3U &&
                    rx_free > (ESPNOW_OTA_RX_RING_DEPTH / 4U)) {
                    deferred_ack = ack;
                    deferred_nonce = ack_nonce;
                    memcpy(deferred_mac, item.src_mac, 6);
                    has_deferred_ack = true;
                    coalesced_cnt++;
                } else {
                    has_deferred_ack = false;
                    coalesced_cnt = 0U;
                    ota_svc_rx_send_ack(item.src_mac, &ack, ack_nonce);
                }
            }
            if (reboot_req) {
                ESP_LOGI(OTA_SVC_TAG, "OTA verified -> rebooting into new partition...");
                vTaskDelay(pdMS_TO_TICKS(250));
                esp_restart();
            }
        }
        if (has_deferred_ack) {
            portENTER_CRITICAL(&s_ota_rx_mux);
            deferred_ack.rx_free = espnow_ota_rx_ring_free(&s_ota_rx_ring);
            portEXIT_CRITICAL(&s_ota_rx_mux);
            ota_svc_rx_send_ack(deferred_mac, &deferred_ack, deferred_nonce);
        }
        /* If ring overflowed during flash erase, send explicit RETRY NACK so TX resends immediately */
        if (atomic_exchange_explicit(&s_ota_rx_overflow, false, memory_order_acq_rel)) {
            uint8_t ovf_mac[6];
            uint16_t rx_free = 0U;
            portENTER_CRITICAL(&s_ota_rx_mux);
            memcpy(ovf_mac, s_ota_rx_ovf_mac, 6);
            rx_free = espnow_ota_rx_ring_free(&s_ota_rx_ring);
            portEXIT_CRITICAL(&s_ota_rx_mux);
            espnow_ota_ack_pkt_t nack = {
                .magic       = ESPNOW_OTA_MAGIC,
                .msg_type    = (uint8_t)ESPNOW_OTA_MSG_ACK,
                .status      = (uint8_t)ESPNOW_OTA_STATUS_RETRY,
                .err_code    = (uint8_t)ESPNOW_OTA_ERR_STATE,
                .seq         = s_ota_rx.expected_seq,
                .next_offset = s_ota_rx.written_bytes,
                .rx_free     = rx_free,
            };
            ESP_LOGW(OTA_SVC_TAG, "OTA RX ring full -> NACK RETRY exp_seq=%lu off=%lu",
                     (unsigned long)nack.seq, (unsigned long)nack.next_offset);
            ota_svc_rx_send_ack(ovf_mac, &nack, s_ota_rx.auth_nonce);
        }
    }
}

static bool ota_svc_resolve_peer(uint8_t out_mac[6]) {
    if (!s_cfg.get_peer_mac || !s_cfg.get_peer_mac(out_mac)) {
        return false;
    }
    ota_svc_ensure_peer(out_mac, ota_svc_active_channel());
    return true;
}

static void ota_svc_drain_tx_pipeline(void) {
    /*
     * Wait for high-priority data/video TX loops and binary USB bridges to observe
     * ota_service_is_busy() == true and drain in-flight Wi-Fi TX FIFO frames before
     * transmitting OTA_BEGIN.
     */
    vTaskDelay(pdMS_TO_TICKS(30));
}

static void ota_svc_tx_task(void *arg) {
    (void)arg;
    uint8_t peer_mac[6];
    if (!ota_svc_resolve_peer(peer_mac)) {
        ESP_LOGW(OTA_SVC_TAG, "OTA TX aborted: peer MAC not configured/linked");
        vTaskDelete(NULL);
        return;
    }
    atomic_store_explicit(&s_ota_tx_starting, true, memory_order_release);
    ota_svc_drain_tx_pipeline();
    if (s_cfg.before_tx_alloc) s_cfg.before_tx_alloc();
    esp_err_t err = ota_mgr_tx_send_running_image(&s_ota_tx, peer_mac, "espnow-ota");
    atomic_store_explicit(&s_ota_tx_starting, false, memory_order_release);
    if (s_cfg.after_tx_done) s_cfg.after_tx_done();
    ESP_LOGI(OTA_SVC_TAG, "OTA TX finished: %s", esp_err_to_name(err));
    vTaskDelete(NULL);
}

static void ota_svc_trigger_send(void) {
    if (ota_service_tx_active()) {
        ESP_LOGW(OTA_SVC_TAG, "OTA TX already in progress");
        return;
    }
    BaseType_t rc_tx = xTaskCreate(ota_svc_tx_task, "ota_tx", 8192, NULL, 5, NULL);
    if (rc_tx != pdPASS) {
        ESP_LOGE(OTA_SVC_TAG, "FATAL: ota_tx task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc_tx, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
}

static void ota_svc_abort_tx(void) {
    atomic_store_explicit(&s_ota_tx_starting, false, memory_order_release);
    ota_mgr_tx_abort(&s_ota_tx);
    if (s_cfg.after_tx_done) s_cfg.after_tx_done();
}

static esp_err_t ota_svc_push_begin(uint32_t image_size, uint16_t chip_id,
                                    const uint8_t sha256[32], uint16_t *chunk_size_out) {
    if (ota_service_tx_active()) return ESP_ERR_INVALID_STATE;
    uint8_t peer_mac[6];
    if (!ota_svc_resolve_peer(peer_mac)) return ESP_ERR_NOT_FOUND;
    uint16_t csz = ESPNOW_OTA_B64_CHUNK;
    if (chunk_size_out) *chunk_size_out = csz;
    atomic_store_explicit(&s_ota_tx_starting, true, memory_order_release);
    ota_svc_drain_tx_pipeline();
    if (s_cfg.before_tx_alloc) s_cfg.before_tx_alloc();
    esp_err_t err = ota_mgr_tx_begin(&s_ota_tx, peer_mac, chip_id, image_size, csz, sha256, "host-push");
    if (err == ESP_OK && s_ota_tx.used_ctrl_fallback && s_cfg.restore_peer_rate) {
        s_cfg.restore_peer_rate();
    } else if (err != ESP_OK && s_cfg.after_tx_done) {
        s_cfg.after_tx_done();
    }
    atomic_store_explicit(&s_ota_tx_starting, false, memory_order_release);
    return err;
}

static esp_err_t ota_svc_push_chunk(uint32_t seq, const uint8_t *payload,
                                    uint16_t len, uint32_t *next_off_out) {
    if (s_cfg.on_activity) s_cfg.on_activity();
    return ota_mgr_tx_send_chunk(&s_ota_tx, seq, payload, len, next_off_out);
}

static esp_err_t ota_svc_push_commit(void) {
    if (s_cfg.on_activity) s_cfg.on_activity();
    esp_err_t err = ota_mgr_tx_commit(&s_ota_tx);
    if (s_cfg.after_tx_done) s_cfg.after_tx_done();
    return err;
}

typedef struct {
    uint8_t  peer_mac[6];
    uint16_t chip_id;
    uint16_t chunk_size;
    uint8_t  win;
    uint32_t image_size;
    uint8_t  sha256[32];
} ota_bpush_begin_args_t;

static ota_bpush_begin_args_t s_bpush_args;

static void ota_svc_bpush_begin_task(void *arg) {
    (void)arg;
    ota_svc_drain_tx_pipeline();
    if (s_cfg.before_tx_alloc) s_cfg.before_tx_alloc();
    esp_err_t err = ota_mgr_tx_begin_ex(&s_ota_tx, s_bpush_args.peer_mac,
                                        s_bpush_args.chip_id, s_bpush_args.image_size,
                                        s_bpush_args.chunk_size, s_bpush_args.win,
                                        s_bpush_args.sha256, "host-bpush");
    if (err == ESP_OK && s_ota_tx.used_ctrl_fallback && s_cfg.restore_peer_rate) {
        s_cfg.restore_peer_rate();
    } else if (err != ESP_OK && s_cfg.after_tx_done) {
        s_cfg.after_tx_done();
    }
    atomic_store_explicit(&s_ota_tx_starting, false, memory_order_release);
    rt_cfg_console_notify_bpush_begin_done(err, s_bpush_args.chunk_size, s_bpush_args.win);
    vTaskDelete(NULL);
}

static esp_err_t ota_svc_bpush_begin(uint32_t image_size, uint16_t chip_id,
                                     const uint8_t sha256[32], uint8_t req_win,
                                     uint16_t *chunk_size_out, uint8_t *eff_win_out) {
    if (ota_service_tx_active()) return ESP_ERR_INVALID_STATE;
    uint8_t peer_mac[6];
    if (!ota_svc_resolve_peer(peer_mac)) return ESP_ERR_NOT_FOUND;
    uint16_t csz = ESPNOW_OTA_HOST_CHUNK;
    uint8_t win = espnow_ota_clamp_window(req_win);
    if (chunk_size_out) *chunk_size_out = csz;
    if (eff_win_out) *eff_win_out = win;
    memcpy(s_bpush_args.peer_mac, peer_mac, 6);
    s_bpush_args.chip_id    = chip_id;
    s_bpush_args.chunk_size = csz;
    s_bpush_args.win        = win;
    s_bpush_args.image_size = image_size;
    memcpy(s_bpush_args.sha256, sha256, 32);
    atomic_store_explicit(&s_ota_tx_starting, true, memory_order_release);
    BaseType_t rc = xTaskCreate(ota_svc_bpush_begin_task, "ota_bpush", 8192, NULL, 5, NULL);
    if (rc != pdPASS) {
        atomic_store_explicit(&s_ota_tx_starting, false, memory_order_release);
        ESP_LOGE(OTA_SVC_TAG, "FATAL: ota_bpush task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

static esp_err_t ota_svc_bpush_chunk(uint32_t seq, const uint8_t *payload,
                                     uint16_t len, uint32_t crc32,
                                     uint32_t *acked_seq_out, uint32_t *acked_off_out,
                                     bool *advanced_out) {
    if (s_cfg.on_activity) s_cfg.on_activity();
    return ota_mgr_tx_send_pipelined(&s_ota_tx, seq, payload, len, crc32,
                                     acked_seq_out, acked_off_out, advanced_out);
}

static esp_err_t ota_svc_bpush_poll(uint32_t *acked_seq_out, uint32_t *acked_off_out,
                                    bool *advanced_out) {
    return ota_mgr_tx_poll(&s_ota_tx, acked_seq_out, acked_off_out, advanced_out);
}

static esp_err_t ota_svc_bpush_commit(void) {
    if (s_cfg.on_activity) s_cfg.on_activity();
    esp_err_t err = ota_mgr_tx_commit(&s_ota_tx);
    if (s_cfg.after_tx_done) s_cfg.after_tx_done();
    return err;
}

void ota_service_start(const ota_service_cfg_t *cfg) {
    if (cfg) {
        s_cfg = *cfg;
    }
    if (!s_started) {
        espnow_ota_rx_ring_init(&s_ota_rx_ring);
#ifdef CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX
        if (CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX[0] != '\0') {
            mega_auth_state_t auth;
            mega_auth_init(&auth);
#ifdef CONFIG_ESPNOW_MEGA_AUTH_REQUIRED
            bool req = (CONFIG_ESPNOW_MEGA_AUTH_REQUIRED != 0);
#else
            bool req = true;
#endif
            if (mega_auth_set_psk_hex(&auth, CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX, req)) {
                ota_mgr_set_auth(&auth);
                ESP_LOGI(OTA_SVC_TAG, "OTA control HMAC-SHA256 auth ENABLED (required=%s)", req ? "yes" : "no");
            } else {
                ESP_LOGE(OTA_SVC_TAG, "Invalid CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX (expected 64 hex chars)");
            }
        }
#endif
        s_started = true;
    }
    if (s_cfg.enable_rx && !s_ota_rx_task) {
        BaseType_t rc_rx = xTaskCreate(ota_svc_rx_worker_task, "ota_rx", 6144, NULL, 5, &s_ota_rx_task);
        if (rc_rx != pdPASS) {
            s_ota_rx_task = NULL;
            ESP_LOGE(OTA_SVC_TAG, "FATAL: ota_rx task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                     (int)rc_rx, (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        }
    }
    if (s_cfg.enable_tx) {
        rt_cfg_console_set_ota_hooks(ota_svc_trigger_send, ota_svc_abort_tx);
        rt_cfg_console_set_ota_push_hooks(ota_svc_push_begin,
                                          ota_svc_push_chunk,
                                          ota_svc_push_commit);
        rt_cfg_console_set_ota_bpush_hooks(ota_svc_bpush_begin,
                                           ota_svc_bpush_chunk,
                                           ota_svc_bpush_poll,
                                           ota_svc_bpush_commit);
    }
}

bool ota_service_on_rx_frame(const uint8_t *src_mac, const uint8_t *data, int len) {
    uint8_t msg_type = 0U;
    if (!ota_service_is_ota_frame(data, len, &msg_type)) {
        return false;
    }
    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_ACK) {
        if (len >= (int)offsetof(espnow_ota_ack_pkt_t, sack_mask)) {
            ota_mgr_tx_on_ack(&s_ota_tx, data, len);
        }
        return true;
    }
    if (s_cfg.enable_rx && src_mac && (size_t)len <= sizeof(espnow_ota_data_pkt_t)) {
        bool pushed = false;
        portENTER_CRITICAL(&s_ota_rx_mux);
        pushed = espnow_ota_rx_ring_push(&s_ota_rx_ring, src_mac, data, (size_t)len);
        if (pushed) {
            s_ota_rx_last_rx_us = esp_timer_get_time();
        } else {
            memcpy(s_ota_rx_ovf_mac, src_mac, 6);
        }
        portEXIT_CRITICAL(&s_ota_rx_mux);
        if (!pushed) {
            atomic_store_explicit(&s_ota_rx_overflow, true, memory_order_release);
        }
        if (s_ota_rx_task) {
            xTaskNotifyGive(s_ota_rx_task);
        }
    }
    return true;
}

bool ota_service_tx_active(void) {
    return s_ota_tx.active || atomic_load_explicit(&s_ota_tx_starting, memory_order_acquire);
}

bool ota_service_rx_active(void) {
    return s_ota_rx.active || atomic_load_explicit(&s_ota_rx_busy, memory_order_acquire);
}

bool ota_service_is_busy(void) {
    return ota_service_tx_active() || ota_service_rx_active();
}

void ota_service_rx_abort(void) {
    if (s_ota_rx.active) {
        ota_mgr_rx_abort(&s_ota_rx);
    }
}

#endif /* ESP_PLATFORM */
