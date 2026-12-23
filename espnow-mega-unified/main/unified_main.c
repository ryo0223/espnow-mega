// SPDX-License-Identifier: Apache-2.0
#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "rt_cfg.h"

extern void bench_app_main(void);
extern void video_app_main(void);
extern void still_app_main(void);

static const char *TAG = "mega_unified";

static uint8_t unified_default_mode(void) {
#if defined(CONFIG_UNIFIED_DEFAULT_MODE_VIDEO)
    return (uint8_t)RT_CFG_APP_MODE_VIDEO;
#elif defined(CONFIG_UNIFIED_DEFAULT_MODE_STILL)
    return (uint8_t)RT_CFG_APP_MODE_STILL;
#else
    return (uint8_t)RT_CFG_APP_MODE_BENCH;
#endif
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    uint8_t def_mode = unified_default_mode();
    bool from_nvs = false;
    uint8_t mode = rt_cfg_load_app_mode(def_mode, &from_nvs);
    rt_cfg_console_configure_app_mode(def_mode, mode);

    ESP_LOGI(TAG,
             "Unified firmware boot: mode=%s (src=%s, default=%s; console: 'mode <bench|video|still|reset>')",
             rt_cfg_app_mode_name(mode),
             from_nvs ? "nvs" : "kconfig",
             rt_cfg_app_mode_name(def_mode));

    switch ((rt_cfg_app_mode_t)mode) {
        case RT_CFG_APP_MODE_VIDEO:
            video_app_main();
            break;
        case RT_CFG_APP_MODE_STILL:
            still_app_main();
            break;
        case RT_CFG_APP_MODE_BENCH:
        default:
            bench_app_main();
            break;
    }
}
