// SPDX-License-Identifier: Apache-2.0
#include "idle_sleep.h"

#include <string.h>

bool idle_sleep_timeout_valid(uint32_t sec) {
    return (sec == 0U) ||
           (sec >= IDLE_SLEEP_TIMEOUT_MIN_S && sec <= IDLE_SLEEP_TIMEOUT_MAX_S);
}

uint16_t idle_sleep_resolve_timeout(uint16_t kconfig_default, bool has_nvs_val, uint16_t nvs_val) {
    if (has_nvs_val && idle_sleep_timeout_valid(nvs_val)) {
        return nvs_val;
    }
    if (idle_sleep_timeout_valid(kconfig_default)) {
        return kconfig_default;
    }
    return IDLE_SLEEP_TIMEOUT_DEFAULT_S;
}

uint32_t idle_sleep_resolve_now_sec(uint16_t explicit_sec, uint16_t saved_timeout_s) {
    if (explicit_sec >= IDLE_SLEEP_TIMEOUT_MIN_S && explicit_sec <= IDLE_SLEEP_TIMEOUT_MAX_S) {
        return (uint32_t)explicit_sec;
    }
    if (saved_timeout_s >= IDLE_SLEEP_TIMEOUT_MIN_S && saved_timeout_s <= IDLE_SLEEP_TIMEOUT_MAX_S) {
        return (uint32_t)saved_timeout_s;
    }
    return (uint32_t)IDLE_SLEEP_WAKE_PERIOD_S;
}

void idle_sleep_init(idle_sleep_state_t *st, const idle_sleep_cfg_t *cfg,
                     bool woke_by_timer, int64_t now_us) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    if (cfg) {
        st->cfg = *cfg;
    }
    if (!idle_sleep_timeout_valid(st->cfg.timeout_s)) {
        st->cfg.timeout_s = IDLE_SLEEP_TIMEOUT_DEFAULT_S;
    }
    if (st->cfg.listen_s == 0U) {
        st->cfg.listen_s = IDLE_SLEEP_LISTEN_WINDOW_S;
    }
    if (st->cfg.usb_listen_s == 0U) {
        st->cfg.usb_listen_s = IDLE_SLEEP_USB_LISTEN_WINDOW_S;
    }
    if (st->cfg.sleep_s == 0U) {
        st->cfg.sleep_s = IDLE_SLEEP_WAKE_PERIOD_S;
    }
    if (st->cfg.console_grace_s == 0U) {
        st->cfg.console_grace_s = IDLE_SLEEP_CONSOLE_GRACE_S;
    }
    st->woke_by_timer      = woke_by_timer;
    st->in_listen_window   = woke_by_timer && (st->cfg.timeout_s > 0U);
    st->usb_seen_in_window = false;
    st->idle_since_us      = now_us;
}

void idle_sleep_set_timeout(idle_sleep_state_t *st, uint16_t timeout_s, int64_t now_us) {
    if (!st || !idle_sleep_timeout_valid(timeout_s)) return;
    st->cfg.timeout_s    = timeout_s;
    st->in_listen_window = false;
    st->idle_since_us    = now_us;
}

void idle_sleep_set_usb_inhibit(idle_sleep_state_t *st, bool inhibit_on_usb) {
    if (!st) return;
    st->cfg.inhibit_on_usb = inhibit_on_usb;
}

void idle_sleep_note_activity(idle_sleep_state_t *st, int64_t now_us) {
    if (!st) return;
    st->in_listen_window = false;
    st->idle_since_us    = now_us;
}

void idle_sleep_reset_window(idle_sleep_state_t *st, int64_t now_us) {
    if (!st) return;
    st->idle_since_us = now_us;
}

void idle_sleep_step(idle_sleep_state_t *st, const idle_sleep_inputs_t *in,
                     idle_sleep_eval_t *out) {
    if (!st || !in || !out) return;
    memset(out, 0, sizeof(*out));
    out->decision = IDLE_SLEEP_STAY_AWAKE;

    if (st->cfg.timeout_s == 0U) {
        out->reason = IDLE_SLEEP_REASON_DISABLED;
        return;
    }

    if (in->link_active) {
        st->in_listen_window = false;
        st->idle_since_us    = in->now_us;
        out->reason          = IDLE_SLEEP_REASON_LINK_ACTIVE;
        return;
    }

    if (in->ota_active) {
        st->in_listen_window = false;
        st->idle_since_us    = in->now_us;
        out->reason          = IDLE_SLEEP_REASON_OTA_ACTIVE;
        return;
    }

    if (in->remote_active) {
        st->in_listen_window = false;
        st->idle_since_us    = in->now_us;
        out->reason          = IDLE_SLEEP_REASON_REMOTE_ACTIVE;
        return;
    }

    if (st->cfg.inhibit_on_usb && in->usb_connected) {
        st->in_listen_window = false;
        st->idle_since_us    = in->now_us;
        out->reason          = IDLE_SLEEP_REASON_USB_CONNECTED;
        return;
    }

    if (in->last_console_us >= 0) {
        int64_t since_console_us = in->now_us - in->last_console_us;
        int64_t grace_us         = (int64_t)st->cfg.console_grace_s * 1000000LL;
        if (since_console_us < grace_us) {
            st->in_listen_window = false;
            st->idle_since_us    = in->now_us;
            int64_t rem_us       = grace_us - since_console_us;
            out->remaining_s     = (rem_us > 0) ? (uint32_t)((rem_us + 999999LL) / 1000000LL) : 0U;
            out->reason          = IDLE_SLEEP_REASON_CONSOLE_RECENT;
            return;
        }
    }

    uint32_t limit_s = st->cfg.timeout_s;
    if (st->in_listen_window) {
        if (in->usb_connected) {
            st->usb_seen_in_window = true;
        }
        uint32_t win_s = st->cfg.listen_s;
        if ((in->usb_connected || st->usb_seen_in_window) && st->cfg.usb_listen_s > win_s) {
            win_s = st->cfg.usb_listen_s;
        }
        if (win_s < limit_s) {
            limit_s = win_s;
        }
    }

    int64_t elapsed_us = in->now_us - st->idle_since_us;
    if (elapsed_us < 0) {
        st->idle_since_us = in->now_us;
        elapsed_us = 0;
    }
    int64_t limit_us = (int64_t)limit_s * 1000000LL;

    if (elapsed_us < limit_us) {
        int64_t rem_us   = limit_us - elapsed_us;
        out->remaining_s = (uint32_t)((rem_us + 999999LL) / 1000000LL);
        out->reason      = st->in_listen_window
                               ? IDLE_SLEEP_REASON_WAITING_LISTEN_WINDOW
                               : IDLE_SLEEP_REASON_WAITING_TIMEOUT;
        return;
    }

    out->decision = IDLE_SLEEP_ENTER_DEEP_SLEEP;
    out->reason   = IDLE_SLEEP_REASON_IDLE_EXPIRED;
    out->sleep_s  = st->cfg.sleep_s;
}

const char *idle_sleep_reason_name(idle_sleep_reason_t reason) {
    switch (reason) {
        case IDLE_SLEEP_REASON_DISABLED:              return "disabled";
        case IDLE_SLEEP_REASON_LINK_ACTIVE:           return "link_active";
        case IDLE_SLEEP_REASON_OTA_ACTIVE:            return "ota_active";
        case IDLE_SLEEP_REASON_REMOTE_ACTIVE:         return "remote_active";
        case IDLE_SLEEP_REASON_USB_CONNECTED:         return "usb_connected";
        case IDLE_SLEEP_REASON_CONSOLE_RECENT:        return "console_recent";
        case IDLE_SLEEP_REASON_WAITING_TIMEOUT:       return "waiting_timeout";
        case IDLE_SLEEP_REASON_WAITING_LISTEN_WINDOW: return "listen_window";
        case IDLE_SLEEP_REASON_IDLE_EXPIRED:          return "idle_expired";
        default:                                      return "unknown";
    }
}

#ifdef ESP_PLATFORM

#include <stdio.h>
#include "esp_log.h"
#include "esp_now.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "driver/usb_serial_jtag.h"
#endif

static const char *IDLE_TAG = "idle_sleep";

bool idle_sleep_is_usb_host_connected(void) {
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    return usb_serial_jtag_is_connected();
#else
    return false;
#endif
}

bool idle_sleep_woke_from_timer(void) {
    return (esp_sleep_get_wakeup_causes() & (1U << ESP_SLEEP_WAKEUP_TIMER)) != 0U;
}

void idle_sleep_enter_deep_sleep(uint32_t sleep_sec, int wake_gpio) {
    if (sleep_sec == 0U) {
        sleep_sec = IDLE_SLEEP_WAKE_PERIOD_S;
    }

    esp_sleep_enable_timer_wakeup((uint64_t)sleep_sec * 1000000ULL);

    bool gpio_armed = false;
#if SOC_PM_SUPPORT_EXT1_WAKEUP
    if (wake_gpio >= 0 && esp_sleep_is_valid_wakeup_gpio((gpio_num_t)wake_gpio)) {
        gpio_set_direction((gpio_num_t)wake_gpio, GPIO_MODE_INPUT);
        gpio_pullup_en((gpio_num_t)wake_gpio);
        if (esp_sleep_enable_ext1_wakeup_io(1ULL << (unsigned)wake_gpio, ESP_EXT1_WAKEUP_ANY_LOW) == ESP_OK) {
            gpio_armed = true;
        }
    }
#else
    (void)wake_gpio;
#endif

    if (gpio_armed) {
        ESP_LOGI(IDLE_TAG, "Entering deep sleep for %lus (wake: timer + GPIO%d low; RST/BOOT to recover)",
                 (unsigned long)sleep_sec, wake_gpio);
    } else {
        ESP_LOGI(IDLE_TAG, "Entering deep sleep for %lus (wake: timer; RST/BOOT to recover)",
                 (unsigned long)sleep_sec);
    }

    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(100));
    (void)esp_now_deinit();
    (void)esp_wifi_stop();
    esp_deep_sleep_start();
}

#endif /* ESP_PLATFORM */
