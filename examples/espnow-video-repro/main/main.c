// SPDX-License-Identifier: Apache-2.0
/*
 * Minimal ESP-IDF 5.4.x / 6.x ESP-NOW stall reproducer for the video path.
 *
 * TX: sends bursts of 1470-byte unicast packets (video-like packets/frame and
 *     pacing) with the same high-watermark and send-callback accounting as
 *     espnow-live-video TX, without a camera or FEC.
 * RX: optional heavy receive callback that copies each packet into a 16-slot
 *     deferred ring, matching espnow-live-video RX deferred-FEC enqueueing.
 */
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#if CONFIG_REPRO_WIFI_JP_CAL
#include "esp_wifi_default.h"
#endif
#if CONFIG_REPRO_ROLE_TX
#define REPRO_FEC_CHUNK_LEN 1446U
#endif
#if CONFIG_REPRO_ROLE_TX && CONFIG_REPRO_TX_FEC_2BLOCK
#include "fec_rs2.h"
#include "mega_vec.h"
#define REPRO_FEC_PARITY_STRIDE ((REPRO_FEC_CHUNK_LEN + 15U) & ~15U)
#endif
#if CONFIG_REPRO_ROLE_TX && (CONFIG_REPRO_TX_FEC_2BLOCK || CONFIG_REPRO_TX_PSRAM_STRESS)
#include "esp_memory_utils.h"
#endif
#if CONFIG_REPRO_ROLE_TX && CONFIG_REPRO_TX_CAMERA
#include "esp_camera.h"
#include "driver/ledc.h"
#endif

static const char *TAG = "repro";
static uint8_t s_peer_mac[6];

#if CONFIG_REPRO_TX_GLOBAL_LOCK_WA && (ESP_IDF_VERSION_MAJOR >= 6)
extern void *g_wifi_global_lock;
#endif

#ifdef CONFIG_REPRO_HT40
#define REPRO_HT40_ON 1
#else
#define REPRO_HT40_ON 0
#endif
#if CONFIG_REPRO_MCS6L
#define REPRO_RATE_NAME "MCS6L"
#else
#define REPRO_RATE_NAME "MCS7S"
#endif
#if defined(CONFIG_REPRO_RX_HEAVY)
#define REPRO_RX_HEAVY_ON 1
#else
#define REPRO_RX_HEAVY_ON 0
#endif
#if REPRO_RX_HEAVY_ON && defined(CONFIG_REPRO_RX_CRITICAL)
#define REPRO_RX_CRITICAL_ON 1
#else
#define REPRO_RX_CRITICAL_ON 0
#endif

#define PAYLOAD_LEN       ESP_NOW_MAX_DATA_LEN_V2
#define REPRO_RING_DEPTH  16U
#define HIGH_WM           CONFIG_REPRO_HIGH_WM
#define LOW_WM            (CONFIG_REPRO_HIGH_WM / 2)
#define FRAME_PERIOD_US   (1000000LL / CONFIG_REPRO_FPS)
#define FRAME_DEADLINE_US ((int64_t)CONFIG_REPRO_FRAME_DEADLINE_MS * 1000LL)

static bool parse_mac(const char *text, uint8_t out[6]) {
    unsigned b[6] = {0};
    if (!text) return false;
    int n = sscanf(text, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]);
    if (n != 6) return false;
    for (int i = 0; i < 6; i++) {
        if (b[i] > 0xFFU) return false;
        out[i] = (uint8_t)b[i];
    }
    return true;
}

static void init_nvs(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

static wifi_second_chan_t channel_sec(uint8_t ch) {
    return (ch <= 7U) ? WIFI_SECOND_CHAN_ABOVE : WIFI_SECOND_CHAN_BELOW;
}

static void init_wifi_and_espnow(void) {
    init_nvs();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
#if CONFIG_REPRO_WIFI_JP_CAL
    esp_netif_create_default_wifi_sta();
#endif
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA,
                                          WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    ESP_ERROR_CHECK(esp_wifi_start());

#if CONFIG_REPRO_WIFI_JP_CAL
    wifi_country_t jp_country = {
        .cc = "JP",
        .schan = 1,
        .nchan = 13,
        .max_tx_power = 20,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&jp_country));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(78));
    int8_t actual_pwr = 0;
    if (esp_wifi_get_max_tx_power(&actual_pwr) == ESP_OK) {
        ESP_LOGI(TAG, "Country JP (ch 1..13, max=%d dBm) | Wi-Fi TX power=%.2f dBm (raw=%d)",
                 (int)jp_country.max_tx_power, actual_pwr / 4.0f, (int)actual_pwr);
    }
#endif
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    uint8_t ch = (uint8_t)CONFIG_REPRO_CHANNEL;
    esp_err_t berr = esp_wifi_set_bandwidth(WIFI_IF_STA, REPRO_HT40_ON ? WIFI_BW40 : WIFI_BW20);
    esp_err_t cerr = esp_wifi_set_channel(ch, REPRO_HT40_ON ? channel_sec(ch) : WIFI_SECOND_CHAN_NONE);
    ESP_LOGI(TAG, "channel=%u bw=%s set_bandwidth=%s set_channel=%s",
             (unsigned)ch, REPRO_HT40_ON ? "HT40" : "HT20",
             esp_err_to_name(berr), esp_err_to_name(cerr));

    ESP_ERROR_CHECK(esp_now_init());
    if (!parse_mac(CONFIG_REPRO_PEER_MAC, s_peer_mac)) {
        ESP_LOGE(TAG, "Invalid CONFIG_REPRO_PEER_MAC '%s'", CONFIG_REPRO_PEER_MAC);
        abort();
    }
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_peer_mac, 6);
    peer.channel = ch;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_err_t aerr = esp_now_add_peer(&peer);
    ESP_LOGI(TAG, "peer added: %s", esp_err_to_name(aerr));

#if CONFIG_REPRO_MCS6L || CONFIG_REPRO_MCS7S
    esp_now_rate_config_t rc = {
        .phymode = REPRO_HT40_ON ? WIFI_PHY_MODE_HT40 : WIFI_PHY_MODE_HT20,
#if CONFIG_REPRO_MCS6L
        .rate = WIFI_PHY_RATE_MCS6_LGI,
#else
        .rate = WIFI_PHY_RATE_MCS7_SGI,
#endif
        .ersu = false,
        .dcm = false,
    };
    esp_err_t rerr = esp_now_set_peer_rate_config(s_peer_mac, &rc);
    ESP_LOGI(TAG, "peer rate %s: %s", REPRO_RATE_NAME, esp_err_to_name(rerr));
#endif
}

/* ------------------------------------------------------------------------- */
#if CONFIG_REPRO_ROLE_TX

static atomic_int  s_inflight = 0;
static atomic_bool s_waiting = false;
static TaskHandle_t s_tx_task = NULL;
static volatile uint32_t s_cb_ok = 0, s_cb_fail = 0;
static volatile uint32_t s_sent = 0, s_nomem = 0, s_senderr = 0;
static volatile uint32_t s_frames_ok = 0, s_stale_frames = 0, s_resets = 0;
static volatile uint32_t s_cam_frames = 0;
static volatile int64_t s_last_cb_us = 0;
static atomic_uint s_inflight_max = 0;
static atomic_uint s_cb_gap_max_us = 0;
static atomic_uint s_enq_sum_us = 0;
static atomic_uint s_enq_max_us = 0;
static atomic_uint s_enq_cnt = 0;
static int s_prev_inflight_after_cb = 0;

static void update_u32_max(atomic_uint *var, uint32_t val) {
    uint32_t prev = atomic_load_explicit(var, memory_order_relaxed);
    while (val > prev &&
           !atomic_compare_exchange_weak_explicit(var, &prev, val,
                                                  memory_order_relaxed,
                                                  memory_order_relaxed)) {
    }
}
#if CONFIG_REPRO_TX_FEC_2BLOCK
static volatile uint32_t s_fec_calls = 0;
static volatile int64_t s_fec_cum_us = 0;
#endif
#if CONFIG_REPRO_TX_PSRAM_STRESS
static volatile uint32_t s_psram_sum = 0;
#endif

#if ESP_IDF_VERSION_MAJOR >= 6
static void repro_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
#else
static void repro_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
#endif
    int64_t now = esp_timer_get_time();
    int cur = atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_seq_cst) - 1;
    if (s_last_cb_us > 0 && s_prev_inflight_after_cb > 0) {
        int64_t gap_us = now - s_last_cb_us;
        if (gap_us > 0) {
            uint32_t gap_u32 = (gap_us > (int64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)gap_us;
            update_u32_max(&s_cb_gap_max_us, gap_u32);
        }
    }
    s_last_cb_us = now;
    s_prev_inflight_after_cb = cur;
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_cb_ok++;
    } else {
        s_cb_fail++;
    }
#if CONFIG_REPRO_TX_CB_NOTIFY
    if (cur <= LOW_WM && atomic_exchange_explicit(&s_waiting, false, memory_order_seq_cst)) {
        xTaskNotifyGive(s_tx_task);
    }
#else
    (void)cur;
#endif
}

static bool send_paced(const uint8_t *buf, size_t len, int64_t deadline_us,
                       int64_t *next_pace_us) {
#if CONFIG_REPRO_TX_PACE_US > 0
    int64_t pace_now = esp_timer_get_time();
    if (pace_now < *next_pace_us) {
        int64_t wait_us = *next_pace_us - pace_now;
        if (wait_us > 1500) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait_us / 1000)));
        } else if (wait_us > 20) {
            esp_rom_delay_us((uint32_t)wait_us);
        }
        if (esp_timer_get_time() > deadline_us) return false;
    }
#else
    (void)next_pace_us;
#endif
#if CONFIG_REPRO_TX_INFLIGHT_RESET
    int64_t wait_begin = esp_timer_get_time();
#endif
    while (atomic_load_explicit(&s_inflight, memory_order_seq_cst) >= HIGH_WM) {
        int64_t now = esp_timer_get_time();
        if (now > deadline_us) return false;
#if CONFIG_REPRO_TX_INFLIGHT_RESET
        if (now - wait_begin >= 20000LL) {
            int64_t last_cb = s_last_cb_us;
            if (last_cb > 0 && now - last_cb >= 20000LL) {
                atomic_exchange_explicit(&s_inflight, 0, memory_order_seq_cst);
                s_resets++;
            }
            wait_begin = now;
        }
#endif
#if CONFIG_REPRO_TX_CB_NOTIFY
        atomic_store_explicit(&s_waiting, true, memory_order_seq_cst);
        if (atomic_load_explicit(&s_inflight, memory_order_seq_cst) > LOW_WM) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        }
        atomic_store_explicit(&s_waiting, false, memory_order_seq_cst);
#else
        if (atomic_load_explicit(&s_inflight, memory_order_seq_cst) > LOW_WM) {
            vTaskDelay(1);
        } else {
            taskYIELD();
        }
#endif
    }

    for (;;) {
        if (esp_timer_get_time() > deadline_us) return false;
        int cur = atomic_fetch_add_explicit(&s_inflight, 1, memory_order_seq_cst) + 1;
        update_u32_max(&s_inflight_max, (uint32_t)cur);
#if CONFIG_REPRO_TX_GLOBAL_LOCK_WA && (ESP_IDF_VERSION_MAJOR >= 6)
        SemaphoreHandle_t lock = (SemaphoreHandle_t)g_wifi_global_lock;
        if (lock != NULL) {
            xSemaphoreTakeRecursive(lock, portMAX_DELAY);
        }
        esp_err_t err = esp_now_send(s_peer_mac, buf, len);
        if (lock != NULL) {
            xSemaphoreGiveRecursive(lock);
        }
#else
        esp_err_t err = esp_now_send(s_peer_mac, buf, len);
#endif
        if (err == ESP_OK) {
            s_sent++;
#if CONFIG_REPRO_TX_PACE_US > 0
            int64_t sent_at = esp_timer_get_time();
            *next_pace_us += (int64_t)CONFIG_REPRO_TX_PACE_US;
            if (*next_pace_us < sent_at - (int64_t)(CONFIG_REPRO_TX_PACE_US * 2U)) {
                *next_pace_us = sent_at;
            }
#endif
            return true;
        }
        atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_seq_cst);
        if (err == ESP_ERR_ESPNOW_NO_MEM) {
            s_nomem++;
            vTaskDelay(1);
        } else {
            s_senderr++;
            vTaskDelay(1);
        }
    }
}

#if CONFIG_REPRO_TX_CAMERA
#define REPRO_CAM_XCLK_HZ   20000000
#define REPRO_CAM_JPEG_Q    45
#define REPRO_CAM_FB_COUNT  6

static QueueHandle_t s_cam_cap_q = NULL;

static uint16_t repro_ov3660_vts(uint32_t sysclk_hz, uint16_t hts, uint16_t min_vts, uint8_t target_fps) {
    if (target_fps == 0U) return min_vts;
    uint32_t denom = (uint32_t)hts * (uint32_t)target_fps;
    if (denom == 0U) return min_vts;
    uint32_t vts = (sysclk_hz + (denom / 2U)) / denom;
    if (vts < min_vts) vts = min_vts;
    if (vts > 16380U) vts = 16380U;
    return (uint16_t)vts;
}

static void repro_tune_ov3660_hd(sensor_t *s) {
    if (!s || s->id.PID != OV3660_PID) return;
    uint16_t hts = 1880U;
    uint32_t sysclk_hz = (s->xclk_freq_hz == REPRO_CAM_XCLK_HZ) ? 60000000U : 50000000U;
    uint16_t target_vts = repro_ov3660_vts(sysclk_hz, hts, 960U, 0U);
    if (s->set_res_raw &&
        s->set_res_raw(s, 224, 318, 1855, 1229, 16, 6, hts, target_vts, 1280, 720, true, false) == 0) {
        if (s->xclk_freq_hz == REPRO_CAM_XCLK_HZ && s->set_pll) {
            (void)s->set_pll(s, 0, 24, 1, 0, 2, 0, 1, 10);
        }
    }
    if (s->set_aec2)          s->set_aec2(s, 0);
    if (s->set_exposure_ctrl) s->set_exposure_ctrl(s, 1);
    if (s->set_gain_ctrl)     s->set_gain_ctrl(s, 1);
    uint16_t max_exp = (target_vts > 4U) ? (uint16_t)(target_vts - 4U) : target_vts;
    if (s->set_reg) {
        s->set_reg(s, 0x3a02, 0xFFFF, max_exp);
        s->set_reg(s, 0x3a14, 0xFFFF, max_exp);
    }
    float est_fps = (float)sysclk_hz / ((float)hts * (float)target_vts);
    ESP_LOGI(TAG, "OV3660 HD tuned: HTS=%u VTS=%u est=%.1ffps AE=on AGC=on night=off max_exp=%u",
             (unsigned)hts, (unsigned)target_vts, est_fps, (unsigned)max_exp);
}

static esp_err_t repro_cam_init_once(int xclk_hz, framesize_t fs, int q, size_t fb_count) {
    camera_config_t config = {
        .pin_pwdn     = -1,
        .pin_reset    = -1,
        .pin_xclk     = 10,
        .pin_sccb_sda = 40,
        .pin_sccb_scl = 39,
        .pin_d7       = 48,
        .pin_d6       = 11,
        .pin_d5       = 12,
        .pin_d4       = 14,
        .pin_d3       = 16,
        .pin_d2       = 18,
        .pin_d1       = 17,
        .pin_d0       = 15,
        .pin_vsync    = 38,
        .pin_href     = 47,
        .pin_pclk     = 13,
        .xclk_freq_hz = xclk_hz,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size   = fs,
        .jpeg_quality = q,
        .fb_count     = fb_count,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_LATEST,
    };
    return esp_camera_init(&config);
}

static esp_err_t repro_camera_init(void) {
    struct {
        int        xclk;
        framesize_t fs;
        int        q;
        size_t     fb;
        const char *label;
    } profs[] = {
        { REPRO_CAM_XCLK_HZ, FRAMESIZE_HD,  REPRO_CAM_JPEG_Q, REPRO_CAM_FB_COUNT, "720p@20MHz fb=6 q45" },
        { REPRO_CAM_XCLK_HZ, FRAMESIZE_HD,  20,               2,                  "fallback 720p@20MHz fb=2 q20" },
        { 10000000,          FRAMESIZE_VGA, 24,               1,                  "fallback VGA@10MHz fb=1 q24" },
    };
    esp_err_t last_err = ESP_FAIL;
    for (size_t pi = 0; pi < sizeof(profs) / sizeof(profs[0]); pi++) {
        for (int attempt = 1; attempt <= 3; attempt++) {
            esp_err_t err = repro_cam_init_once(profs[pi].xclk, profs[pi].fs, profs[pi].q, profs[pi].fb);
            if (err == ESP_OK) {
                sensor_t *s = esp_camera_sensor_get();
                if (s) {
                    s->set_vflip(s, 0);
                    s->set_hmirror(s, 0);
                    repro_tune_ov3660_hd(s);
                }
                ESP_LOGI(TAG, "CAMERA init OK (%s, attempt=%d/3)", profs[pi].label, attempt);
                return ESP_OK;
            }
            last_err = err;
            ESP_LOGW(TAG, "CAMERA init failed (%s, attempt %d/3): %s (0x%x)",
                     profs[pi].label, attempt, esp_err_to_name(err), (unsigned)err);
            (void)esp_camera_deinit();
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
    ESP_LOGE(TAG, "CAMERA init exhausted retries/fallbacks (last_err=0x%x)", (unsigned)last_err);
    return last_err;
}

static void cam_cap_producer_task(void *arg) {
    (void)arg;
    while (1) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        if (xQueueSend(s_cam_cap_q, &fb, pdMS_TO_TICKS(5)) != pdPASS) {
            esp_camera_fb_return(fb);
        }
    }
}
#endif /* CONFIG_REPRO_TX_CAMERA */

static void tx_task(void *arg) {
    (void)arg;
    s_tx_task = xTaskGetCurrentTaskHandle();
    uint8_t *buf = heap_caps_malloc(PAYLOAD_LEN, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!buf) {
        ESP_LOGE(TAG, "TX buffer malloc failed");
        vTaskDelete(NULL);
        return;
    }
    for (size_t i = 0; i < PAYLOAD_LEN; i++) {
        buf[i] = (uint8_t)(i * 31U + 7U);
    }
#if CONFIG_REPRO_TX_FEC_2BLOCK
    uint8_t *fec_data = malloc(16U * REPRO_FEC_CHUNK_LEN);
    uint8_t *fec_par = malloc(8U * REPRO_FEC_PARITY_STRIDE);
    if (!fec_data || !fec_par) {
        ESP_LOGE(TAG, "FEC buffers malloc failed");
        free(fec_data);
        free(fec_par);
        free(buf);
        vTaskDelete(NULL);
        return;
    }
    memset(fec_data, 0x5A, 16U * REPRO_FEC_CHUNK_LEN);
    ESP_LOGI(TAG, "FEC 2-block backend=%s data=%p external=%d par=%p external=%d",
             mega_vec_backend_name(), (void *)fec_data, (int)esp_ptr_external_ram(fec_data),
             (void *)fec_par, (int)esp_ptr_external_ram(fec_par));
    const uint8_t *fec_src[2][8];
    uint8_t *fec_dst[2][4];
    for (int g = 0; g < 2; g++) {
        for (int i = 0; i < 8; i++) {
            fec_src[g][i] = fec_data + (size_t)(g * 8 + i) * REPRO_FEC_CHUNK_LEN;
        }
        for (int i = 0; i < 4; i++) {
            fec_dst[g][i] = fec_par + (size_t)(g * 4 + i) * REPRO_FEC_PARITY_STRIDE;
        }
    }
#endif
#if CONFIG_REPRO_TX_PSRAM_STRESS
    uint8_t *psram_buf = malloc(16U * REPRO_FEC_CHUNK_LEN);
    if (!psram_buf) {
        ESP_LOGE(TAG, "PSRAM stress buffer malloc failed");
        free(buf);
        vTaskDelete(NULL);
        return;
    }
    memset(psram_buf, 0xA5, 16U * REPRO_FEC_CHUNK_LEN);
    ESP_LOGI(TAG, "PSRAM stress: buf=%p external=%d bytes=%u passes=8",
             (void *)psram_buf, (int)esp_ptr_external_ram(psram_buf),
             (unsigned)(16U * REPRO_FEC_CHUNK_LEN));
#endif
    uint32_t frame_id = 0;
#if !CONFIG_REPRO_TX_CAMERA
    int64_t next_frame = esp_timer_get_time();
#endif
    int64_t next_pace_us = esp_timer_get_time();
    while (1) {
        int64_t now = esp_timer_get_time();
        int64_t deadline;
#if CONFIG_REPRO_TX_CAMERA
        camera_fb_t *fb = NULL;
        if (xQueueReceive(s_cam_cap_q, &fb, pdMS_TO_TICKS(100)) != pdPASS || fb == NULL) {
            vTaskDelay(1);
            continue;
        }
        s_cam_frames++;
        now = esp_timer_get_time();
        deadline = now + FRAME_DEADLINE_US;
#else
        if (now < next_frame) {
            int64_t wait_us = next_frame - now;
            if (wait_us > 1000) vTaskDelay(pdMS_TO_TICKS(wait_us / 1000));
            else esp_rom_delay_us((uint32_t)wait_us);
        }
        next_frame += FRAME_PERIOD_US;
        now = esp_timer_get_time();
        if (next_frame < now) next_frame = now;
        deadline = now + FRAME_DEADLINE_US;
#endif

        const uint8_t *send_chunks[24];
        size_t send_chunks_n = 0;
        bool use_chunks = false;
#if CONFIG_REPRO_TX_CAMERA
        size_t fb_len = fb->len;
        const uint8_t *fb_buf = fb->buf;
        bool fb_short = (fb_len < REPRO_FEC_CHUNK_LEN);
#if CONFIG_REPRO_TX_FEC_2BLOCK
        for (int g = 0; g < 2; g++) {
            for (int i = 0; i < 8; i++) {
                size_t slot = (size_t)(g * 8 + i);
                if (!fb_short) {
                    size_t off = (slot * REPRO_FEC_CHUNK_LEN) % (fb_len - REPRO_FEC_CHUNK_LEN + 1U);
                    fec_src[g][i] = fb_buf + off;
                } else {
                    uint8_t *dst = fec_data + slot * REPRO_FEC_CHUNK_LEN;
                    memcpy(dst, fb_buf, fb_len);
                    memset(dst + fb_len, 0, REPRO_FEC_CHUNK_LEN - fb_len);
                    fec_src[g][i] = dst;
                }
                send_chunks[slot] = fec_src[g][i];
            }
        }
        for (int g = 0; g < 2; g++) {
            int64_t t0 = esp_timer_get_time();
            fec_rs_encode(fec_src[g], 8U, 4U, REPRO_FEC_CHUNK_LEN, fec_dst[g]);
            s_fec_cum_us += (esp_timer_get_time() - t0);
            s_fec_calls++;
            for (int i = 0; i < 4; i++) {
                send_chunks[16 + g * 4 + i] = fec_dst[g][i];
            }
        }
        send_chunks_n = 24;
        use_chunks = true;
#else
        if (!fb_short) {
            for (size_t i = 0; i < 16; i++) {
                size_t off = (i * REPRO_FEC_CHUNK_LEN) % (fb_len - REPRO_FEC_CHUNK_LEN + 1U);
                send_chunks[i] = fb_buf + off;
            }
            send_chunks_n = 16;
            use_chunks = true;
        }
#endif
#else /* !CONFIG_REPRO_TX_CAMERA */
#if CONFIG_REPRO_TX_FEC_2BLOCK
        for (int g = 0; g < 2; g++) {
            int64_t t0 = esp_timer_get_time();
            fec_rs_encode(fec_src[g], 8U, 4U, REPRO_FEC_CHUNK_LEN, fec_dst[g]);
            s_fec_cum_us += (esp_timer_get_time() - t0);
            s_fec_calls++;
        }
#endif
#if CONFIG_REPRO_TX_PSRAM_STRESS
        {
            uint32_t sum = 0;
            const volatile uint8_t *vp = psram_buf;
            for (int pass = 0; pass < 8; pass++) {
                for (size_t i = 0; i < 16U * REPRO_FEC_CHUNK_LEN; i++) {
                    sum = ((sum << 1) | (sum >> 31)) ^ vp[i];
                }
            }
            s_psram_sum = sum;
        }
#endif
#endif

        int64_t enq_start_us = esp_timer_get_time();
        bool aborted = false;
        for (int i = 0; i < CONFIG_REPRO_PKTS_PER_FRAME; i++) {
            const uint8_t *payload = buf;
            size_t plen = PAYLOAD_LEN;
            if (use_chunks) {
                memcpy(buf, send_chunks[(size_t)i % send_chunks_n], REPRO_FEC_CHUNK_LEN);
                payload = buf;
                plen = REPRO_FEC_CHUNK_LEN;
            } else {
                memcpy(buf, &frame_id, sizeof(frame_id));
                uint16_t idx = (uint16_t)i;
                memcpy(buf + 4, &idx, sizeof(idx));
            }
            if (!send_paced(payload, plen, deadline, &next_pace_us)) {
                aborted = true;
                break;
            }
        }
        int64_t enq_us = esp_timer_get_time() - enq_start_us;
        if (enq_us < 0) enq_us = 0;
        uint32_t enq_u32 = (enq_us > (int64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)enq_us;
        atomic_fetch_add_explicit(&s_enq_sum_us, enq_u32, memory_order_relaxed);
        atomic_fetch_add_explicit(&s_enq_cnt, 1U, memory_order_relaxed);
        update_u32_max(&s_enq_max_us, enq_u32);
        if (aborted) s_stale_frames++;
        else s_frames_ok++;
#if CONFIG_REPRO_TX_CAMERA
        esp_camera_fb_return(fb);
#endif
        frame_id++;
    }
}

void app_main(void) {
    init_wifi_and_espnow();
#if CONFIG_REPRO_TX_GLOBAL_LOCK_WA && (ESP_IDF_VERSION_MAJOR >= 6)
    ESP_LOGI(TAG, "TX g_wifi_global_lock WA: enabled (lock=%p)", g_wifi_global_lock);
#elif CONFIG_REPRO_TX_GLOBAL_LOCK_WA
    ESP_LOGI(TAG, "TX g_wifi_global_lock WA: configured but inactive on IDF %d.%d (requires IDF >= 6)",
             ESP_IDF_VERSION_MAJOR, ESP_IDF_VERSION_MINOR);
#else
    ESP_LOGI(TAG, "TX g_wifi_global_lock WA: disabled");
#endif
    ESP_ERROR_CHECK(esp_now_register_send_cb(repro_send_cb));
#if CONFIG_REPRO_TX_CAMERA
    s_cam_cap_q = xQueueCreate(1, sizeof(camera_fb_t *));
    if (!s_cam_cap_q) {
        ESP_LOGE(TAG, "cam_cap queue create failed");
        return;
    }
    if (repro_camera_init() != ESP_OK) {
        ESP_LOGE(TAG, "FATAL: camera init failed");
        return;
    }
    BaseType_t crc = xTaskCreatePinnedToCore(cam_cap_producer_task, "cam_cap", 4096, NULL, 18, NULL, 0);
    if (crc != pdPASS) {
        ESP_LOGE(TAG, "cam_cap task create failed");
        return;
    }
    ESP_LOGI(TAG, "CAMERA capture pipeline: cam_cap Core0 prio18 -> q depth 1 -> tx_task");
#endif
#if CONFIG_REPRO_TX_PIN_CORE1
    BaseType_t rc = xTaskCreatePinnedToCore(tx_task, "repro_tx", 8192, NULL, 10, NULL, 1);
#else
    BaseType_t rc = xTaskCreate(tx_task, "repro_tx", 8192, NULL, 5, NULL);
#endif
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "TX task create failed");
        return;
    }
    int64_t last_log = esp_timer_get_time();
    uint32_t prev_nomem = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(500));
        int64_t now = esp_timer_get_time();
        if (now - last_log < 1000000LL) continue;
        last_log = now;
        int inflight = atomic_load_explicit(&s_inflight, memory_order_seq_cst);
        int64_t last_cb = s_last_cb_us;
        long long age_ms = (last_cb > 0) ? (long long)((now - last_cb) / 1000LL) : -1;
        int stall = (inflight >= HIGH_WM && age_ms >= 50) ? 1 : 0;
        int freeze = (age_ms >= 500) ? 1 : 0;
        uint32_t nomem = s_nomem;
        uint32_t nomem_delta = nomem - prev_nomem;
        prev_nomem = nomem;
        uint32_t free_heap = (uint32_t)esp_get_free_heap_size();
        uint32_t min_internal_heap = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
        uint32_t inflight_max = atomic_load_explicit(&s_inflight_max, memory_order_relaxed);
        uint32_t cb_gap_us = atomic_load_explicit(&s_cb_gap_max_us, memory_order_relaxed);
        uint32_t cb_gap_max_ms = (cb_gap_us + 500U) / 1000U;
        uint32_t enq_sum = atomic_load_explicit(&s_enq_sum_us, memory_order_relaxed);
        uint32_t enq_cnt = atomic_load_explicit(&s_enq_cnt, memory_order_relaxed);
        uint32_t enq_max = atomic_load_explicit(&s_enq_max_us, memory_order_relaxed);
        uint32_t enq_avg = (enq_cnt > 0U) ? (enq_sum / enq_cnt) : 0U;
        atomic_store_explicit(&s_inflight_max, (uint32_t)(inflight > 0 ? inflight : 0),
                              memory_order_relaxed);
        atomic_store_explicit(&s_cb_gap_max_us, 0U, memory_order_relaxed);
        atomic_store_explicit(&s_enq_sum_us, 0U, memory_order_relaxed);
        atomic_store_explicit(&s_enq_cnt, 0U, memory_order_relaxed);
        atomic_store_explicit(&s_enq_max_us, 0U, memory_order_relaxed);
        ESP_LOGI(TAG,
                 "REPRO TX: sent=%lu ok=%lu fail=%lu nomem=%lu(+%lu) serr=%lu inflight=%d hw=%d "
                 "inflight_max=%lu cb_gap_max=%lums enq_avg=%luus enq_max=%luus "
                 "frames=%lu cam_frames=%lu stale_frames=%lu resets=%lu last_cb_age=%lldms "
                 "stall=%d freeze=%d free_heap=%lu min_internal_heap=%lu "
                 "fec_n=%lu fec_avg=%lldus",
                 (unsigned long)s_sent, (unsigned long)s_cb_ok, (unsigned long)s_cb_fail,
                 (unsigned long)nomem, (unsigned long)nomem_delta,
                 (unsigned long)s_senderr, inflight, HIGH_WM,
                 (unsigned long)inflight_max, (unsigned long)cb_gap_max_ms,
                 (unsigned long)enq_avg, (unsigned long)enq_max,
                 (unsigned long)s_frames_ok, (unsigned long)s_cam_frames,
                 (unsigned long)s_stale_frames,
                 (unsigned long)s_resets, age_ms, stall, freeze,
                 (unsigned long)free_heap, (unsigned long)min_internal_heap,
#if CONFIG_REPRO_TX_FEC_2BLOCK
                 (unsigned long)s_fec_calls,
                 (long long)(s_fec_calls ? (s_fec_cum_us / (int64_t)s_fec_calls) : 0LL));
#else
                 0UL, 0LL);
#endif
        if (nomem_delta > 0U) {
            ESP_LOGW(TAG, "ESP_ERR_ESPNOW_NO_MEM: +%lu this interval (total=%lu) inflight=%d free_heap=%lu",
                     (unsigned long)nomem_delta, (unsigned long)nomem, inflight,
                     (unsigned long)free_heap);
        }
        if (freeze) {
            ESP_LOGW(TAG, "TX CALLBACK FREEZE: last_cb_age=%lldms ok=%lu inflight=%d nomem=%lu",
                     age_ms, (unsigned long)s_cb_ok, inflight, (unsigned long)nomem);
        }
    }
}

/* ------------------------------------------------------------------------- */
#else /* CONFIG_REPRO_ROLE_RX */

typedef struct {
    uint16_t len;
    uint8_t  data[PAYLOAD_LEN];
} repro_rx_item_t;

static repro_rx_item_t *s_ring = NULL;
static volatile uint32_t s_head = 0, s_tail = 0;
static portMUX_TYPE s_ring_mux = portMUX_INITIALIZER_UNLOCKED;
#if REPRO_RX_CRITICAL_ON
static volatile uint32_t s_count = 0;
#endif
static TaskHandle_t s_worker = NULL;
static volatile uint32_t s_rx_cb = 0, s_rx_ok = 0, s_rx_drop = 0, s_rx_processed = 0;
static volatile int64_t s_rx_last_cb_us = 0;

#if REPRO_RX_HEAVY_ON
static void rx_worker_task(void *arg) {
    (void)arg;
    static repro_rx_item_t item;
    while (1) {
        bool got_any = false;
        for (;;) {
#if REPRO_RX_CRITICAL_ON
            bool got = false;
            portENTER_CRITICAL(&s_ring_mux);
            if (s_count > 0U) {
                item = s_ring[s_tail % REPRO_RING_DEPTH];
                s_tail = (s_tail + 1U) % REPRO_RING_DEPTH;
                s_count--;
                got = true;
            }
            portEXIT_CRITICAL(&s_ring_mux);
            if (!got) break;
#else
            uint32_t head = __atomic_load_n(&s_head, __ATOMIC_ACQUIRE);
            uint32_t tail = s_tail;
            if (tail == head) break;
            item = s_ring[tail % REPRO_RING_DEPTH];
            __atomic_store_n(&s_tail, tail + 1U, __ATOMIC_RELEASE);
#endif
            got_any = true;
            if (item.len > 0U) s_rx_processed++;
        }
        if (!got_any) {
#if REPRO_RX_CRITICAL_ON
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
#else
            vTaskDelay(1);
#endif
        }
    }
}
#endif

static void repro_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    int64_t now = esp_timer_get_time();
    s_rx_cb++;
    s_rx_last_cb_us = now;
    if (len <= 0 || len > PAYLOAD_LEN) return;

#if REPRO_RX_HEAVY_ON
#if REPRO_RX_CRITICAL_ON
    bool pushed = false;
    portENTER_CRITICAL(&s_ring_mux);
    if (s_count < REPRO_RING_DEPTH) {
        repro_rx_item_t *it = &s_ring[s_head];
        it->len = (uint16_t)len;
        memcpy(it->data, data, (size_t)len);
        s_head = (s_head + 1U) % REPRO_RING_DEPTH;
        s_count++;
        pushed = true;
    } else {
        s_rx_drop++;
    }
    portEXIT_CRITICAL(&s_ring_mux);
    if (pushed) {
        s_rx_ok++;
        xTaskNotifyGive(s_worker);
    }
#else
    uint32_t head = s_head;
    uint32_t tail = __atomic_load_n(&s_tail, __ATOMIC_ACQUIRE);
    if ((head - tail) < REPRO_RING_DEPTH) {
        repro_rx_item_t *it = &s_ring[head % REPRO_RING_DEPTH];
        it->len = (uint16_t)len;
        memcpy(it->data, data, (size_t)len);
        __atomic_store_n(&s_head, head + 1U, __ATOMIC_RELEASE);
        s_rx_ok++;
    } else {
        s_rx_drop++;
    }
#endif
#else
    s_rx_ok++;
#endif
}

void app_main(void) {
    init_wifi_and_espnow();
#if REPRO_RX_HEAVY_ON
    s_ring = calloc(REPRO_RING_DEPTH, sizeof(repro_rx_item_t));
    if (!s_ring) {
        ESP_LOGE(TAG, "RX ring calloc failed");
        return;
    }
    BaseType_t rc = xTaskCreate(rx_worker_task, "rx_worker", 4096, NULL, 7, &s_worker);
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "RX worker task create failed");
        return;
    }
#endif
    ESP_ERROR_CHECK(esp_now_register_recv_cb(repro_recv_cb));
    ESP_LOGI(TAG, "REPRO RX ready: heavy=%d critical=%d ring_depth=%u",
             REPRO_RX_HEAVY_ON, REPRO_RX_CRITICAL_ON, (unsigned)REPRO_RING_DEPTH);

    int64_t last_log = esp_timer_get_time();
    uint32_t last_cb = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(500));
        int64_t now = esp_timer_get_time();
        if (now - last_log < 1000000LL) continue;
        last_log = now;
        uint32_t cb = s_rx_cb;
        int64_t last_us = s_rx_last_cb_us;
        long long age_ms = (last_us > 0) ? (long long)((now - last_us) / 1000LL) : -1;
        ESP_LOGI(TAG,
                 "REPRO RX: cb=%lu (+%lu/s) ok=%lu drop=%lu processed=%lu last_cb_age=%lldms",
                 (unsigned long)cb, (unsigned long)(cb - last_cb),
                 (unsigned long)s_rx_ok, (unsigned long)s_rx_drop,
                 (unsigned long)s_rx_processed, age_ms);
        last_cb = cb;
    }
}

#endif /* CONFIG_REPRO_ROLE_TX */
