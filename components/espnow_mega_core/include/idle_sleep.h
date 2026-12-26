// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Idle deep-sleep state machine (pure C, host-testable) + ESP-IDF sleep helper.
 *
 * Design (wake-window approach):
 * - Default is OFF (timeout_s = 0) so existing bench/CI/flashing flows never
 *   unexpectedly sleep until explicitly enabled via console `sleep <sec>`.
 * - Zero hot-path cost: callers only evaluate idle_sleep_step() when unlinked
 *   (once per ~1 s in RX wait log or TX HELLO loop). Never called during active
 *   bench streaming.
 * - Normal boot / GPIO wake waits the full `timeout_s` before deep sleep.
 * - Periodic timer wake uses a `listen_s` window (default 12 s RF / 20 s USB) to catch
 *   HELLO / remote cfg / OTA / console input. Any activity promotes out of the
 *   listen window to full `timeout_s`; otherwise returns to deep sleep for
 *   `sleep_s` (default 15 s).
 * - Never enters deep sleep while link is active, OTA is active, remote config
 *   is active, or console was used within `console_grace_s`.
 * - USB host enumeration alone does NOT inhibit sleep by default (`inhibit_on_usb`
 *   defaults to false) so USB-connected boards also duty-cycle and cool down;
 *   optional `sleep usb on` enables USB-host inhibition.
 */

#define IDLE_SLEEP_TIMEOUT_DEFAULT_S  0U    /* 0 = OFF by default */
#define IDLE_SLEEP_TIMEOUT_MIN_S      10U   /* Minimum enabled idle timeout */
#define IDLE_SLEEP_TIMEOUT_MAX_S      3600U /* Maximum enabled idle timeout (1 h) */
#define IDLE_SLEEP_LISTEN_WINDOW_S    12U   /* Wake-window listen time on timer wake (RF-only) */
#define IDLE_SLEEP_USB_LISTEN_WINDOW_S 20U  /* Extended wake window when USB host is enumerated */
#define IDLE_SLEEP_WAKE_PERIOD_S      15U   /* Deep-sleep duration between timer wakes */
#define IDLE_SLEEP_CONSOLE_GRACE_S    60U   /* Inhibit sleep for 60 s after console input */
#define IDLE_SLEEP_USB_INHIBIT_DEFAULT false /* USB enumeration alone does not inhibit sleep */
/* Camera-TX unlinked idle policy (used when VIDEO_IDLE_SLEEP_TIMEOUT_S > 0). */
#define IDLE_RF_WAKE_WINDOW_MS         100U /* ESP-NOW RF wake window per interval (HELLO+listen) */
#define IDLE_RF_WAKE_INTERVAL_MS       600U /* Connectionless wake interval (500 ms RF sleep + 100 ms window) */
#define IDLE_RF_TO_DEEP_AFTER_S        1800U /* Default connectionless idle duration (30 min) before deep-sleep fallback */
#define IDLE_DEEP_WAKE_WINDOW_MS       2000U /* Awake HELLO window after deep-sleep timer wake */

typedef enum {
    IDLE_SLEEP_STAY_AWAKE       = 0,
    IDLE_SLEEP_ENTER_DEEP_SLEEP = 1,
} idle_sleep_decision_t;

typedef enum {
    IDLE_SLEEP_REASON_DISABLED              = 0,
    IDLE_SLEEP_REASON_LINK_ACTIVE           = 1,
    IDLE_SLEEP_REASON_OTA_ACTIVE            = 2,
    IDLE_SLEEP_REASON_REMOTE_ACTIVE         = 3,
    IDLE_SLEEP_REASON_USB_CONNECTED         = 4,
    IDLE_SLEEP_REASON_CONSOLE_RECENT        = 5,
    IDLE_SLEEP_REASON_WAITING_TIMEOUT       = 6,
    IDLE_SLEEP_REASON_WAITING_LISTEN_WINDOW = 7,
    IDLE_SLEEP_REASON_IDLE_EXPIRED          = 8,
} idle_sleep_reason_t;

typedef struct {
    uint16_t timeout_s;       /* 0 = disabled, or IDLE_SLEEP_TIMEOUT_MIN_S..MAX_S */
    uint16_t listen_s;        /* Listen window after timer wake (0 -> default 12 s) */
    uint16_t usb_listen_s;    /* Extended listen window when USB host connected (0 -> default 20 s) */
    uint16_t sleep_s;         /* Deep-sleep timer duration (0 -> default 15 s) */
    uint16_t console_grace_s; /* Console activity grace window (0 -> default 60 s) */
    bool     inhibit_on_usb;  /* If true, do not sleep while USB host is enumerated */
} idle_sleep_cfg_t;

typedef struct {
    int64_t now_us;
    bool    link_active;
    bool    ota_active;
    bool    remote_active;
    bool    usb_connected;
    int64_t last_console_us; /* < 0 if no console input since boot */
} idle_sleep_inputs_t;

typedef struct {
    idle_sleep_decision_t decision;
    idle_sleep_reason_t   reason;
    uint32_t              remaining_s; /* Seconds until sleep (when waiting) */
    uint32_t              sleep_s;     /* Sleep duration to program (when entering sleep) */
} idle_sleep_eval_t;

typedef struct {
    idle_sleep_cfg_t cfg;
    bool             woke_by_timer;
    bool             in_listen_window;
    bool             usb_seen_in_window; /* Latch USB presence during current timer wake window */
    int64_t          idle_since_us;
} idle_sleep_state_t;

/* Pure-C helpers (host-testable) */
bool     idle_sleep_timeout_valid(uint32_t sec);
uint16_t idle_sleep_resolve_timeout(uint16_t kconfig_default, bool has_nvs_val, uint16_t nvs_val);
/* Resolve duration (s) for immediate `sleep now`: explicit > saved NVS > IDLE_SLEEP_WAKE_PERIOD_S (15s). */
uint32_t idle_sleep_resolve_now_sec(uint16_t explicit_sec, uint16_t saved_timeout_s);
void     idle_sleep_init(idle_sleep_state_t *st, const idle_sleep_cfg_t *cfg,
                         bool woke_by_timer, int64_t now_us);
void     idle_sleep_set_timeout(idle_sleep_state_t *st, uint16_t timeout_s, int64_t now_us);
void     idle_sleep_set_usb_inhibit(idle_sleep_state_t *st, bool inhibit_on_usb);
void     idle_sleep_note_activity(idle_sleep_state_t *st, int64_t now_us);
/* Restart the current wait/listen timer (e.g. after channel scan finishes) without leaving listen_window. */
void     idle_sleep_reset_window(idle_sleep_state_t *st, int64_t now_us);
void     idle_sleep_step(idle_sleep_state_t *st, const idle_sleep_inputs_t *in,
                         idle_sleep_eval_t *out);
const char *idle_sleep_reason_name(idle_sleep_reason_t reason);

#ifdef ESP_PLATFORM
/* Returns true if an enumerated USB host is sending SOF frames on USB-Serial-JTAG. */
bool idle_sleep_is_usb_host_connected(void);

/* Returns true if this boot was caused by deep-sleep timer wakeup. */
bool idle_sleep_woke_from_timer(void);

/* Configure timer (+ optional valid RTC wake GPIO), stop Wi-Fi/ESP-NOW, and enter deep sleep. */
void idle_sleep_enter_deep_sleep(uint32_t sleep_sec, int wake_gpio);
#endif

#ifdef __cplusplus
}
#endif
