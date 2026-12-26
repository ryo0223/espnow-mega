// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "mega_auth.h"

#ifdef ESP_PLATFORM
#include "esp_err.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Runtime channel configuration (NVS-backed, Kconfig fallback) + lightweight
 * serial console command parser ("chan 13", "chan auto", "chan reset", "chan",
 * "reboot", "help").
 *
 * Design:
 * - Pure-C parser and resolver compile and test on host without ESP-IDF.
 * - NVS namespace "mega_cfg", key "fixed_ch" (uint8_t: 0 = auto scan, 1..13 = JP fixed).
 * - Caller-supplied default channel (e.g. from app Kconfig) is used whenever NVS has no valid override.
 * - Changes are persisted to NVS and applied on reboot ("reboot" or reset) so
 *   channel scan, chan_retreat, and rendezvous handshake start cleanly.
 * - Console task runs at priority 1 (50 ms poll) with zero hot-path TX/RX cost;
 *   do NOT start it on binary-USB RX roles (video RX, still RX).
 */

#define RT_CFG_NVS_NAMESPACE   "mega_cfg"
#define RT_CFG_NVS_KEY_CHAN    "fixed_ch"
#define RT_CFG_NVS_KEY_ROLE    "bench_role"
#define RT_CFG_NVS_KEY_PEER      "peer_mac"
#define RT_CFG_NVS_KEY_LAST_PEER "last_peer"
#define RT_CFG_NVS_KEY_SLEEP     "idle_slp"
#define RT_CFG_NVS_KEY_SLEEP_USB "slp_usb"
#define RT_CFG_NVS_KEY_VID_RES   "vid_res"
#define RT_CFG_NVS_KEY_VID_Q     "vid_q"
#define RT_CFG_NVS_KEY_VID_FB    "vid_fb"
#define RT_CFG_NVS_KEY_VID_FPS   "vid_fps"
#define RT_CFG_NVS_KEY_APP_MODE  "app_mode"

typedef enum {
    RT_CFG_APP_MODE_BENCH = 0, /* P2P throughput benchmark (fast_espnow) */
    RT_CFG_APP_MODE_VIDEO = 1, /* Live MJPEG video streaming (espnow-live-video) */
    RT_CFG_APP_MODE_STILL = 2, /* Periodic high-res still photo transfer (still-photo-test) */
} rt_cfg_app_mode_t;

#define RT_CFG_APP_MODE_RESET 0xFFU

typedef enum {
    RT_CFG_VID_RES_VGA   = 0, /* 640x480 */
    RT_CFG_VID_RES_720P  = 1, /* 1280x720 */
    RT_CFG_VID_RES_1080P = 2, /* 1920x1080 */
} rt_cfg_vid_res_t;

#define RT_CFG_VID_RES_RESET 0xFFU
#define RT_CFG_VID_Q_MIN     4U
#define RT_CFG_VID_Q_MAX     63U
#define RT_CFG_VID_FB_MIN    1U
#define RT_CFG_VID_FB_MAX    6U
#define RT_CFG_VID_FPS_MIN   5U
#define RT_CFG_VID_FPS_MAX   60U
#define RT_CFG_VID_FPS_RESET 0xFFU

typedef enum {
    RT_CFG_ROLE_RX = 0,
    RT_CFG_ROLE_TX = 1,
} rt_cfg_role_t;

typedef enum {
    RT_CFG_CMD_NONE    = 0, /* Empty / whitespace-only line */
    RT_CFG_CMD_SHOW    = 1, /* "chan", "chan show", "chan ?" */
    RT_CFG_CMD_SET     = 2, /* "chan auto", "chan 0", "chan 1..13" */
    RT_CFG_CMD_CLEAR   = 3, /* "chan reset", "chan default" */
    RT_CFG_CMD_REBOOT  = 4, /* "reboot" */
    RT_CFG_CMD_HELP    = 5, /* "help", "?" */
    RT_CFG_CMD_INVALID   = 6, /* Unknown command or out-of-range channel */
    RT_CFG_CMD_ROLE_SHOW = 7, /* "role", "role show", "role ?" */
    RT_CFG_CMD_ROLE_SET  = 8, /* "role tx", "role rx" */
    RT_CFG_CMD_ROLE_CLR  = 9, /* "role reset", "role default" */
    RT_CFG_CMD_PEER_SHOW = 10, /* "peer", "peer show", "peer ?" */
    RT_CFG_CMD_PEER_SET  = 11, /* "peer AA:BB:CC:DD:EE:FF" */
    RT_CFG_CMD_PEER_CLR  = 12, /* "peer reset", "peer default" */
    RT_CFG_CMD_OTA_STATUS = 13, /* "ota status" */
    RT_CFG_CMD_OTA_ROLLBACK = 14, /* "ota rollback" */
    RT_CFG_CMD_OTA_ABORT = 15, /* "ota abort" */
    RT_CFG_CMD_OTA_SEND   = 16, /* "ota send" (same-chip running image) */
    RT_CFG_CMD_OTA_PUSH   = 17, /* "ota push <size> <chip_id> <sha256_hex>" */
    RT_CFG_CMD_OTA_CHUNK  = 18, /* "ota chunk <seq> <base64>" */
    RT_CFG_CMD_OTA_COMMIT = 19, /* "ota commit" */
    RT_CFG_CMD_OTA_BPUSH     = 20, /* "ota bpush <size> <chip_id> <sha256_hex> [win]" */
    RT_CFG_CMD_REMOTE_SHOW   = 21, /* "remote show" */
    RT_CFG_CMD_REMOTE_CHAN   = 22, /* "remote chan <1..13|auto>" */
    RT_CFG_CMD_REMOTE_ROLE   = 23, /* "remote role <tx|rx>" */
    RT_CFG_CMD_REMOTE_REBOOT = 24, /* "remote reboot" */
    RT_CFG_CMD_SLEEP_SHOW    = 25, /* "sleep", "sleep show", "sleep ?" */
    RT_CFG_CMD_SLEEP_SET     = 26, /* "sleep off", "sleep 0", "sleep <10..3600>" */
    RT_CFG_CMD_SLEEP_CLR     = 27, /* "sleep reset", "sleep default" */
    RT_CFG_CMD_SLEEP_USB     = 28, /* "sleep usb on", "sleep usb off" */
    RT_CFG_CMD_REMOTE_SLEEP   = 29, /* "remote sleep <10..3600|off>" */
    RT_CFG_CMD_VID_SHOW       = 30, /* "vid", "res", "q", "fb" (show) */
    RT_CFG_CMD_VID_RES_SET    = 31, /* "res <1080p|720p|vga>" */
    RT_CFG_CMD_VID_RES_CLR    = 32, /* "res reset", "res default" */
    RT_CFG_CMD_VID_Q_SET      = 33, /* "q <4..63>", "quality <4..63>" */
    RT_CFG_CMD_VID_Q_CLR      = 34, /* "q reset", "q default" */
    RT_CFG_CMD_VID_FB_SET     = 35, /* "fb <1..6>", "fb_count <1..6>" */
    RT_CFG_CMD_VID_FB_CLR     = 36, /* "fb reset", "fb default" */
    RT_CFG_CMD_VID_CLR_ALL    = 37, /* "vid reset", "vid default" */
    RT_CFG_CMD_REMOTE_VID_RES = 38, /* "remote res <1080p|720p|vga|reset|default>" */
    RT_CFG_CMD_REMOTE_VID_Q   = 39, /* "remote q <4..63|reset|default>" */
    RT_CFG_CMD_REMOTE_VID_FB  = 40, /* "remote fb <1..6|reset|default>" */
    RT_CFG_CMD_VID_FPS_SET    = 41, /* "fps <5..60|auto|0>" */
    RT_CFG_CMD_VID_FPS_CLR    = 42, /* "fps reset", "fps default" */
    RT_CFG_CMD_REMOTE_VID_FPS  = 43, /* "remote fps <5..60|auto|0|reset|default>" */
    RT_CFG_CMD_REMOTE_TX_STOP  = 44, /* "remote stop", "remote pause", "remote tx stop" */
    RT_CFG_CMD_REMOTE_TX_START = 45, /* "remote start", "remote resume", "remote tx start" */
    RT_CFG_CMD_APP_MODE_SHOW   = 46, /* "mode", "mode show", "mode ?" */
    RT_CFG_CMD_APP_MODE_SET    = 47, /* "mode bench", "mode video", "mode still" */
    RT_CFG_CMD_APP_MODE_CLR    = 48, /* "mode reset", "mode default" */
    RT_CFG_CMD_REMOTE_APP_MODE = 49, /* "remote mode <bench|video|still|reset|default>" */
    RT_CFG_CMD_OTA_PING        = 50, /* "ota ping" -> "OTA_HOST_PONG" */
    RT_CFG_CMD_SLEEP_NOW       = 51, /* "sleep now [10..3600]" */
    RT_CFG_CMD_REMOTE_SLEEP_NOW = 52, /* "remote sleep now [10..3600]" */
    RT_CFG_CMD_REMOTE_VID_MOQ  = 53, /* "remote moq <on|off|reset|default>" */
} rt_cfg_cmd_type_t;

typedef struct {
    rt_cfg_cmd_type_t type;
    uint8_t           channel;     /* Valid when type == RT_CFG_CMD_SET (0=auto, 1..13=JP) */
    rt_cfg_role_t     role;        /* Valid when type == RT_CFG_CMD_ROLE_SET */
    uint8_t           mac[6];      /* Valid when type == RT_CFG_CMD_PEER_SET */
    char              mac_str[18]; /* Normalized lowercase "aa:bb:cc:dd:ee:ff" */
    uint32_t          ota_size;    /* Valid when type == RT_CFG_CMD_OTA_PUSH */
    uint16_t          ota_chip_id; /* Valid when type == RT_CFG_CMD_OTA_PUSH / BPUSH */
    uint8_t           ota_window;  /* Valid when type == RT_CFG_CMD_OTA_BPUSH (0=default) */
    uint32_t          ota_seq;     /* Valid when type == RT_CFG_CMD_OTA_CHUNK */
    uint8_t           ota_sha256[32]; /* Valid when type == RT_CFG_CMD_OTA_PUSH */
    const char       *ota_b64;     /* Pointer into input line for RT_CFG_CMD_OTA_CHUNK */
    uint16_t          sleep_sec;         /* Valid when type == RT_CFG_CMD_SLEEP_SET (0=off, 10..3600) */
    bool              sleep_usb_inhibit; /* Valid when type == RT_CFG_CMD_SLEEP_USB */
    uint8_t           vid_res;           /* Valid for VID_RES_SET / REMOTE_VID_RES (0..2, 0xFF=reset) */
    uint8_t           vid_q;             /* Valid for VID_Q_SET / REMOTE_VID_Q (4..63, 0=reset) */
    uint8_t           vid_fb;            /* Valid for VID_FB_SET / REMOTE_VID_FB (1..6, 0=reset) */
    uint8_t           vid_fps;           /* Valid for VID_FPS_SET / REMOTE_VID_FPS (0=auto, 5..60, 0xFF=reset) */
    uint8_t           app_mode;          /* Valid for APP_MODE_SET / REMOTE_APP_MODE (0..2, 0xFF=reset) */
    uint8_t           vid_moq;           /* Valid for REMOTE_VID_MOQ (0=off, 1=on, 0xFF=reset) */
} rt_cfg_cmd_t;

/* Pure-C resolver: prefers valid NVS value (0 or JP 1..13), else valid Kconfig default, else 0 (auto). */
uint8_t rt_cfg_resolve_fixed_ch(uint8_t kconfig_default, bool has_nvs_val, uint8_t nvs_val);

/* Pure-C case-insensitive line parser for serial console commands. */
rt_cfg_cmd_t rt_cfg_parse_line(const char *line);

/* Format channel value into `buf` ("auto" for 0, "1".."13" for JP fixed). Returns `buf`. */
const char *rt_cfg_format_ch(uint8_t ch, char *buf, size_t buf_len);
const char *rt_cfg_role_name(rt_cfg_role_t role);
bool rt_cfg_parse_mac(const char *str, uint8_t out_mac[6], char out_str[18]);
void rt_cfg_format_mac(const uint8_t mac[6], char out_str[18]);
rt_cfg_role_t rt_cfg_resolve_role(bool kconfig_is_tx, bool has_nvs_val, uint8_t nvs_val);

/* Pure-C video TX config helpers (host-testable). */
const char *rt_cfg_vid_res_name(uint8_t res);
bool rt_cfg_parse_vid_res(const char *str, uint8_t *out_res);
bool rt_cfg_vid_q_valid(uint32_t q);
bool rt_cfg_vid_fb_valid(uint32_t fb);
uint8_t rt_cfg_resolve_vid_res(uint8_t default_res, bool has_nvs, uint8_t nvs_val);
uint8_t rt_cfg_resolve_vid_q(uint8_t default_q, bool has_nvs, uint8_t nvs_val);
uint8_t rt_cfg_resolve_vid_fb(uint8_t default_fb, bool has_nvs, uint8_t nvs_val);
bool rt_cfg_vid_fps_valid(uint32_t fps);
uint8_t rt_cfg_resolve_vid_fps(uint8_t default_fps, bool has_nvs, uint8_t nvs_val);
const char *rt_cfg_format_vid_fps(uint8_t fps, char *buf, size_t buf_len);

/* Pure-C unified firmware app-mode helpers (host-testable). */
const char *rt_cfg_app_mode_name(uint8_t mode);
bool rt_cfg_parse_app_mode(const char *str, uint8_t *out_mode);
uint8_t rt_cfg_resolve_app_mode(uint8_t default_mode, bool has_nvs, uint8_t nvs_val);
bool rt_cfg_app_mode_needs_reboot(uint8_t active_mode, uint8_t target_mode);
/* Return true if an invalid command line looks like a host OTA protocol command (bpush/push/chunk/commit). */
bool rt_cfg_line_looks_like_ota_host(const char *line);

#ifdef ESP_PLATFORM
/* Load active fixed channel from NVS ("mega_cfg"/"fixed_ch"), falling back to kconfig_default. */
uint8_t rt_cfg_load_fixed_ch(uint8_t kconfig_default, bool *from_nvs_out);
rt_cfg_role_t rt_cfg_load_bench_role(bool kconfig_is_tx, bool *from_nvs_out);
esp_err_t rt_cfg_save_bench_role(rt_cfg_role_t role);
esp_err_t rt_cfg_clear_bench_role(void);
bool rt_cfg_load_peer_mac(const char *kconfig_mac, uint8_t out_mac[6], char out_str[18], bool *from_nvs_out);
esp_err_t rt_cfg_save_peer_mac(const uint8_t mac[6]);
esp_err_t rt_cfg_clear_peer_mac(void);
bool rt_cfg_load_last_peer_mac(uint8_t out_mac[6], char out_str[18]);
esp_err_t rt_cfg_save_last_peer_mac(const uint8_t mac[6]);
uint16_t rt_cfg_load_idle_sleep(uint16_t kconfig_default, bool *from_nvs_out);
esp_err_t rt_cfg_save_idle_sleep(uint16_t timeout_s);
esp_err_t rt_cfg_clear_idle_sleep(void);
bool rt_cfg_load_sleep_usb_inhibit(bool *from_nvs_out);
esp_err_t rt_cfg_save_sleep_usb_inhibit(bool inhibit);
esp_err_t rt_cfg_clear_sleep_usb_inhibit(void);
int64_t rt_cfg_last_activity_us(void);
bool rt_cfg_console_has_pending_rx(void);

/* Persist fixed channel (0 = auto, 1..13 = JP fixed) to NVS. Returns ESP_ERR_INVALID_ARG if invalid. */
esp_err_t rt_cfg_save_fixed_ch(uint8_t ch);

/* Erase NVS override so Kconfig default takes effect on next boot. */
esp_err_t rt_cfg_clear_fixed_ch(void);

/*
 * Start low-priority serial console task (reads UART0 / USB-Serial-JTAG RX without
 * conflicting with ESP_LOG/printf output). Safe to call once per boot; no-op if already started.
 * Do NOT call on roles that own USB-Serial/JTAG for binary framing (video RX, still RX).
 */
void rt_cfg_console_configure_bench(bool is_tx, bool kconfig_is_tx, const char *kconfig_peer_mac, const char *active_peer_mac);
typedef void (*rt_cfg_ota_send_cb_t)(void);
typedef esp_err_t (*rt_cfg_ota_push_begin_cb_t)(uint32_t image_size, uint16_t chip_id, const uint8_t sha256[32], uint16_t *chunk_size_out);
typedef esp_err_t (*rt_cfg_ota_push_chunk_cb_t)(uint32_t seq, const uint8_t *payload, uint16_t len, uint32_t *next_off_out);
typedef esp_err_t (*rt_cfg_ota_push_commit_cb_t)(void);
void rt_cfg_console_set_ota_hooks(rt_cfg_ota_send_cb_t send_cb, void (*abort_cb)(void));
void rt_cfg_console_set_ota_push_hooks(rt_cfg_ota_push_begin_cb_t begin_cb,
                                       rt_cfg_ota_push_chunk_cb_t chunk_cb,
                                       rt_cfg_ota_push_commit_cb_t commit_cb);

/* Pipelined binary host-push hooks (`ota bpush` + "OTB1" frames). */
typedef esp_err_t (*rt_cfg_ota_bpush_begin_cb_t)(uint32_t image_size, uint16_t chip_id,
                                                  const uint8_t sha256[32], uint8_t req_win,
                                                  uint16_t *chunk_size_out, uint8_t *eff_win_out);
typedef esp_err_t (*rt_cfg_ota_bpush_chunk_cb_t)(uint32_t seq, const uint8_t *payload,
                                                  uint16_t len, uint32_t crc32,
                                                  uint32_t *acked_seq_out, uint32_t *acked_off_out,
                                                  bool *advanced_out);
typedef esp_err_t (*rt_cfg_ota_bpush_poll_cb_t)(uint32_t *acked_seq_out, uint32_t *acked_off_out,
                                                 bool *advanced_out);
typedef esp_err_t (*rt_cfg_ota_bpush_commit_cb_t)(void);
void rt_cfg_console_set_ota_bpush_hooks(rt_cfg_ota_bpush_begin_cb_t begin_cb,
                                        rt_cfg_ota_bpush_chunk_cb_t chunk_cb,
                                        rt_cfg_ota_bpush_poll_cb_t poll_cb,
                                        rt_cfg_ota_bpush_commit_cb_t commit_cb);

/* Remote config over ESP-NOW hook (bench TX/RX). */
typedef esp_err_t (*rt_cfg_remote_cb_t)(uint8_t op, uint16_t arg0);
void rt_cfg_console_set_remote_hook(rt_cfg_remote_cb_t cb);
typedef void (*rt_cfg_sleep_cb_t)(uint16_t timeout_s);
void rt_cfg_console_set_sleep_hook(rt_cfg_sleep_cb_t cb);
typedef void (*rt_cfg_sleep_usb_cb_t)(bool inhibit);
void rt_cfg_console_set_sleep_usb_hook(rt_cfg_sleep_usb_cb_t cb);
typedef void (*rt_cfg_sleep_now_cb_t)(uint32_t sleep_sec);
void rt_cfg_console_set_sleep_now_hook(rt_cfg_sleep_now_cb_t cb);
/* Video TX NVS persistence (resolution, JPEG quality, fb_count). */
uint8_t   rt_cfg_load_vid_res(uint8_t default_res, bool *from_nvs_out);
esp_err_t rt_cfg_save_vid_res(uint8_t res);
esp_err_t rt_cfg_clear_vid_res(void);
uint8_t   rt_cfg_load_vid_q(uint8_t default_q, bool *from_nvs_out);
esp_err_t rt_cfg_save_vid_q(uint8_t q);
esp_err_t rt_cfg_clear_vid_q(void);
uint8_t   rt_cfg_load_vid_fb(uint8_t default_fb, bool *from_nvs_out);
esp_err_t rt_cfg_save_vid_fb(uint8_t fb);
esp_err_t rt_cfg_clear_vid_fb(void);
uint8_t   rt_cfg_load_vid_fps(uint8_t default_fps, bool *from_nvs_out);
esp_err_t rt_cfg_save_vid_fps(uint8_t fps);
esp_err_t rt_cfg_clear_vid_fps(void);
esp_err_t rt_cfg_clear_vid_all(void);

void rt_cfg_console_configure_video(bool is_tx, uint8_t default_res, uint8_t default_q, uint8_t default_fb,
                                    uint8_t active_res, uint8_t active_q, uint8_t active_fb);
void rt_cfg_console_set_vid_fps_state(uint8_t default_fps, uint8_t active_fps);
typedef void (*rt_cfg_vid_q_cb_t)(uint8_t new_q);
void rt_cfg_console_set_vid_q_hook(rt_cfg_vid_q_cb_t cb);
typedef void (*rt_cfg_vid_fps_cb_t)(uint8_t new_fps);
void rt_cfg_console_set_vid_fps_hook(rt_cfg_vid_fps_cb_t cb);
void rt_cfg_console_reply_ext(char level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

typedef bool (*rt_cfg_custom_cmd_cb_t)(const char *line);
void rt_cfg_console_set_custom_cmd_hook(rt_cfg_custom_cmd_cb_t cb);
/* Load optional control-plane HMAC-SHA256 PSK from Kconfig and bump monotonic NVS boot epoch once per boot. */
bool rt_cfg_init_auth_from_kconfig(mega_auth_state_t *out);
/* Unified firmware runtime app-mode persistence ("mega_cfg"/"app_mode"). */
uint8_t   rt_cfg_load_app_mode(uint8_t default_mode, bool *from_nvs_out);
esp_err_t rt_cfg_save_app_mode(uint8_t mode);
esp_err_t rt_cfg_clear_app_mode(void);
void      rt_cfg_console_configure_app_mode(uint8_t default_mode, uint8_t active_mode);

void rt_cfg_console_start(uint8_t kconfig_default, uint8_t active_fixed_ch);
bool rt_cfg_console_is_running(void);
/* Notify console of async OTA_BEGIN completion (emits OTA_HOST_BREADY or OTA_HOST_ERR). */
void rt_cfg_console_notify_bpush_begin_done(esp_err_t err, uint16_t chunk_sz, uint8_t eff_win);
#endif

#ifdef __cplusplus
}
#endif
