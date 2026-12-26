// SPDX-License-Identifier: Apache-2.0
#include "simd_ab_metrics.h"
#include "mega_vec.h"

#include <stdio.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "async_log.h"
#include "driver/usb_serial_jtag.h"
#if defined(CONFIG_SOC_TEMP_SENSOR_SUPPORTED)
#include "driver/temperature_sensor.h"
#endif
#endif /* ESP_PLATFORM */

/* --- FEC cycle counters (shared across TX/RX tasks) --- */
static simd_ab_fec_snap_t s_fec_totals = {0};
#ifdef ESP_PLATFORM
static portMUX_TYPE s_fec_mux = portMUX_INITIALIZER_UNLOCKED;
#endif

void simd_ab_fec_record_encode_cycles(uint32_t cycles) {
#if !defined(ESP_PLATFORM) || defined(CONFIG_ESPNOW_MEGA_AB_METRICS)
#ifdef ESP_PLATFORM
    portENTER_CRITICAL(&s_fec_mux);
#endif
    s_fec_totals.enc_calls++;
    s_fec_totals.enc_cycles += (uint64_t)cycles;
#ifdef ESP_PLATFORM
    portEXIT_CRITICAL(&s_fec_mux);
#endif
#else
    (void)cycles;
#endif
}

void simd_ab_fec_record_decode_cycles(uint32_t cycles) {
#if !defined(ESP_PLATFORM) || defined(CONFIG_ESPNOW_MEGA_AB_METRICS)
#ifdef ESP_PLATFORM
    portENTER_CRITICAL(&s_fec_mux);
#endif
    s_fec_totals.dec_calls++;
    s_fec_totals.dec_cycles += (uint64_t)cycles;
#ifdef ESP_PLATFORM
    portEXIT_CRITICAL(&s_fec_mux);
#endif
#else
    (void)cycles;
#endif
}

void simd_ab_fec_snapshot(simd_ab_fec_snap_t *out) {
    if (!out) return;
#ifdef ESP_PLATFORM
    portENTER_CRITICAL(&s_fec_mux);
#endif
    *out = s_fec_totals;
#ifdef ESP_PLATFORM
    portEXIT_CRITICAL(&s_fec_mux);
#endif
}

void simd_ab_fec_reset(void) {
#ifdef ESP_PLATFORM
    portENTER_CRITICAL(&s_fec_mux);
#endif
    memset(&s_fec_totals, 0, sizeof(s_fec_totals));
#ifdef ESP_PLATFORM
    portEXIT_CRITICAL(&s_fec_mux);
#endif
}

/* --- Pure-C CPU delta calculation --- */
static float clamp_pct(float v) {
    if (v < 0.0f) return 0.0f;
    if (v > 100.0f) return 100.0f;
    return v;
}

bool simd_ab_compute_cpu_delta(uint32_t prev_total,
                               uint32_t cur_total,
                               const uint32_t *prev_idle,
                               const uint32_t *cur_idle,
                               uint8_t num_cores,
                               simd_ab_cpu_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (!prev_idle || !cur_idle || num_cores == 0U || num_cores > 2U) {
        return false;
    }

    uint32_t d_total = cur_total - prev_total; /* wrap-safe unsigned delta */
    if (d_total == 0U) {
        return false;
    }

    float sum = 0.0f;
    for (uint8_t c = 0; c < num_cores; c++) {
        uint32_t d_idle = cur_idle[c] - prev_idle[c];
        float idle_pct = (100.0f * (float)d_idle) / (float)d_total;
        float busy_pct = clamp_pct(100.0f - idle_pct);
        out->core_pct[c] = busy_pct;
        sum += busy_pct;
    }

    out->valid     = true;
    out->num_cores = num_cores;
    out->total_pct = clamp_pct(sum / (float)num_cores);
    return true;
}

/* --- Pure-C formatter --- */
int simd_ab_format_line(char *buf,
                        size_t buf_len,
                        const char *role,
                        const char *backend,
                        double throughput_mbps,
                        const simd_ab_cpu_t *cpu,
                        const simd_ab_temp_t *temp,
                        const simd_ab_fec_snap_t *cum_fec,
                        const simd_ab_fec_snap_t *win_fec,
                        uint32_t cpu_mhz) {
    if (!buf || buf_len == 0U) return -1;
    const char *r = role ? role : "UNK";
    const char *b = backend ? backend : "unknown";
    double mhz = (cpu_mhz > 0U) ? (double)cpu_mhz : 1.0;

    char cpu_str[48];
    if (cpu && cpu->valid) {
        if (cpu->num_cores == 2U) {
            snprintf(cpu_str, sizeof(cpu_str), "%.1f%%(c0=%.1f%%,c1=%.1f%%)",
                     cpu->total_pct, cpu->core_pct[0], cpu->core_pct[1]);
        } else {
            snprintf(cpu_str, sizeof(cpu_str), "%.1f%%", cpu->total_pct);
        }
    } else {
        snprintf(cpu_str, sizeof(cpu_str), "n/a");
    }

    char temp_str[20];
    if (temp && temp->valid) {
        snprintf(temp_str, sizeof(temp_str), "%.1fC", temp->celsius);
    } else {
        snprintf(temp_str, sizeof(temp_str), "n/a");
    }

    uint64_t enc_n   = cum_fec ? cum_fec->enc_calls : 0ULL;
    uint64_t enc_cyc = cum_fec ? cum_fec->enc_cycles : 0ULL;
    uint64_t dec_n   = cum_fec ? cum_fec->dec_calls : 0ULL;
    uint64_t dec_cyc = cum_fec ? cum_fec->dec_cycles : 0ULL;

    double enc_cum_us = (double)enc_cyc / mhz;
    double enc_avg_us = enc_n ? (enc_cum_us / (double)enc_n) : 0.0;
    double dec_cum_us = (double)dec_cyc / mhz;
    double dec_avg_us = dec_n ? (dec_cum_us / (double)dec_n) : 0.0;

    char enc_win_str[48] = "";
    char dec_win_str[48] = "";
    if (win_fec && win_fec->enc_calls > 0ULL) {
        double w_avg = ((double)win_fec->enc_cycles / mhz) / (double)win_fec->enc_calls;
        snprintf(enc_win_str, sizeof(enc_win_str), " (win: n=%llu avg=%.2fus)",
                 (unsigned long long)win_fec->enc_calls, w_avg);
    }
    if (win_fec && win_fec->dec_calls > 0ULL) {
        double w_avg = ((double)win_fec->dec_cycles / mhz) / (double)win_fec->dec_calls;
        snprintf(dec_win_str, sizeof(dec_win_str), " (win: n=%llu avg=%.2fus)",
                 (unsigned long long)win_fec->dec_calls, w_avg);
    }

    return snprintf(buf, buf_len,
                    "SIMD_AB[%s backend=%s] tp=%.2fMbps | cpu=%s | temp=%s | "
                    "fec_enc: n=%llu cum=%.0fus avg=%.2fus%s | "
                    "fec_dec: n=%llu cum=%.0fus avg=%.2fus%s",
                    r, b, throughput_mbps, cpu_str, temp_str,
                    (unsigned long long)enc_n, enc_cum_us, enc_avg_us, enc_win_str,
                    (unsigned long long)dec_n, dec_cum_us, dec_avg_us, dec_win_str);
}

#ifdef ESP_PLATFORM

#if defined(CONFIG_ESPNOW_MEGA_AB_METRICS)

static bool s_ab_inited = false;
static simd_ab_fec_snap_t s_prev_fec = {0};

#if defined(CONFIG_SOC_TEMP_SENSOR_SUPPORTED)
static temperature_sensor_handle_t s_tsens = NULL;
#endif

#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
#define SIMD_AB_MAX_TASKS       32U
#define SIMD_AB_TASK_NAME_LEN   16U
#define SIMD_AB_TOP_TASKS       4U
#define SIMD_AB_TASK_MIN_PCT    0.05f
#define SIMD_AB_TASK_LOG_EVERY  5U  /* emit SIMD_TASK every 5 SIMD_AB samples (~10 s) */

typedef struct {
    UBaseType_t number;
    uint32_t    rt;
} simd_ab_prev_task_t;

typedef struct {
    char  name[SIMD_AB_TASK_NAME_LEN];
    float pct;
} simd_ab_top_task_t;

typedef struct {
    bool    valid;
    bool    idle_valid;
    float   idle_pct;
    bool    stk_valid;
    char    stk_name[SIMD_AB_TASK_NAME_LEN];
    uint32_t stk_bytes;
    bool    wifi_valid;
    float   wifi_pct;
    uint32_t wifi_stk_bytes;
    uint8_t ntop;
    simd_ab_top_task_t top[SIMD_AB_TOP_TASKS];
} simd_ab_task_snap_t;

static TaskStatus_t        s_task_buf[SIMD_AB_MAX_TASKS];
static simd_ab_prev_task_t s_prev_tasks[SIMD_AB_MAX_TASKS];
static UBaseType_t         s_prev_task_count = 0U;
static UBaseType_t         s_task_got = 0U;
static bool                s_tasks_have_prev = false;
static simd_ab_task_snap_t s_task_snap;
static uint32_t            s_task_log_seq = 0U;
static bool         s_cpu_have_prev = false;
static uint32_t     s_prev_total_rt = 0U;
static uint32_t     s_prev_idle_rt[2] = {0U, 0U};

static bool sample_idle_counters(uint32_t *out_total, uint32_t out_idle[2], uint8_t *out_ncores) {
    s_task_got = 0U;
    UBaseType_t n = uxTaskGetNumberOfTasks();
    if (n == 0U || n > SIMD_AB_MAX_TASKS) {
        return false;
    }
    configRUN_TIME_COUNTER_TYPE total_rt = 0;
    UBaseType_t got = uxTaskGetSystemState(s_task_buf, SIMD_AB_MAX_TASKS, &total_rt);
    if (got == 0U) {
        return false;
    }
    s_task_got = got;

    bool found0 = false, found1 = false;
    uint32_t idle0 = 0U, idle1 = 0U;
    for (UBaseType_t i = 0; i < got; i++) {
        const char *name = s_task_buf[i].pcTaskName;
        if (!name) continue;
        if (strcmp(name, "IDLE0") == 0 || strcmp(name, "IDLE") == 0) {
            idle0 = (uint32_t)s_task_buf[i].ulRunTimeCounter;
            found0 = true;
        } else if (strcmp(name, "IDLE1") == 0) {
            idle1 = (uint32_t)s_task_buf[i].ulRunTimeCounter;
            found1 = true;
        }
    }

    if (!found0) {
        return false;
    }
    *out_total = (uint32_t)total_rt;
    out_idle[0] = idle0;
    out_idle[1] = idle1;
#if CONFIG_FREERTOS_NUMBER_OF_CORES >= 2
    *out_ncores = found1 ? 2U : 1U;
#else
    (void)found1;
    *out_ncores = 1U;
#endif
    return true;
}

static bool task_is_idle(const char *name) {
    return name && (strcmp(name, "IDLE") == 0 || strcmp(name, "IDLE0") == 0 ||
                    strcmp(name, "IDLE1") == 0);
}

static void task_store_baseline(UBaseType_t got) {
    UBaseType_t count = (got < SIMD_AB_MAX_TASKS) ? got : SIMD_AB_MAX_TASKS;
    s_prev_task_count = count;
    for (UBaseType_t i = 0; i < count; i++) {
        s_prev_tasks[i].number = s_task_buf[i].xTaskNumber;
        s_prev_tasks[i].rt = (uint32_t)s_task_buf[i].ulRunTimeCounter;
    }
    s_tasks_have_prev = true;
}

static void task_insert_top(const char *name, float pct) {
    if (!name || s_task_snap.ntop >= SIMD_AB_TOP_TASKS) {
        if (!name) return;
        if (pct <= s_task_snap.top[SIMD_AB_TOP_TASKS - 1U].pct) return;
    }
    uint8_t pos = s_task_snap.ntop;
    if (pos >= SIMD_AB_TOP_TASKS) pos = SIMD_AB_TOP_TASKS - 1U;
    while (pos > 0U && s_task_snap.top[pos - 1U].pct < pct) {
        if (pos < SIMD_AB_TOP_TASKS) {
            s_task_snap.top[pos] = s_task_snap.top[pos - 1U];
        }
        pos--;
    }
    if (pos < SIMD_AB_TOP_TASKS) {
        snprintf(s_task_snap.top[pos].name, sizeof(s_task_snap.top[pos].name), "%s", name);
        s_task_snap.top[pos].pct = pct;
        if (s_task_snap.ntop < SIMD_AB_TOP_TASKS) s_task_snap.ntop++;
    }
}

static void sample_task_deltas(uint32_t d_total) {
    memset(&s_task_snap, 0, sizeof(s_task_snap));
    if (s_task_got == 0U) {
        return;
    }
    if (!s_tasks_have_prev) {
        task_store_baseline(s_task_got);
        return;
    }
    if (d_total == 0U) {
        task_store_baseline(s_task_got);
        return;
    }

    s_task_snap.valid = true;
    for (UBaseType_t i = 0; i < s_task_got; i++) {
        const char *name = s_task_buf[i].pcTaskName;
        if (!name) continue;
        bool found = false;
        uint32_t delta = 0U;
        UBaseType_t number = s_task_buf[i].xTaskNumber;
        for (UBaseType_t j = 0; j < s_prev_task_count; j++) {
            if (s_prev_tasks[j].number == number) {
                uint32_t cur = (uint32_t)s_task_buf[i].ulRunTimeCounter;
                delta = cur - s_prev_tasks[j].rt;
                found = true;
                break;
            }
        }
        if (!found || task_is_idle(name)) {
            continue;
        }
        float pct = clamp_pct((100.0f * (float)delta) / (float)d_total);
        if (strncmp(name, "wifi", 4) == 0) {
            s_task_snap.wifi_valid = true;
            s_task_snap.wifi_pct = pct;
            s_task_snap.wifi_stk_bytes = (uint32_t)s_task_buf[i].usStackHighWaterMark;
        }
        if (pct >= SIMD_AB_TASK_MIN_PCT) {
            task_insert_top(name, pct);
        }
        uint32_t hwm = (uint32_t)s_task_buf[i].usStackHighWaterMark;
        if (!s_task_snap.stk_valid || hwm < s_task_snap.stk_bytes) {
            s_task_snap.stk_valid = true;
            s_task_snap.stk_bytes = hwm;
            snprintf(s_task_snap.stk_name, sizeof(s_task_snap.stk_name), "%s", name);
        }
    }
    task_store_baseline(s_task_got);
}

static int simd_ab_format_task_line(char *buf, size_t buf_len, const char *role) {
    if (!buf || buf_len == 0U || !s_task_snap.valid) {
        return -1;
    }
    char top[192];
    size_t pos = 0U;
    top[0] = '\0';
    for (uint8_t i = 0U; i < s_task_snap.ntop; i++) {
        int wrote = snprintf(top + pos, sizeof(top) - pos, "%s%.15s:%.1f%%",
                             (i == 0U) ? "" : ",", s_task_snap.top[i].name,
                             (double)s_task_snap.top[i].pct);
        if (wrote < 0 || (size_t)wrote >= sizeof(top) - pos) {
            break;
        }
        pos += (size_t)wrote;
    }
    char stk[80];
    stk[0] = '\0';
    if (s_task_snap.stk_valid) {
        snprintf(stk, sizeof(stk), " | stk=%.15s:%luB",
                 s_task_snap.stk_name, (unsigned long)s_task_snap.stk_bytes);
    }
    if (s_task_snap.wifi_valid) {
        size_t sl = strlen(stk);
        snprintf(stk + sl, sizeof(stk) - sl, " | wifi=%.1f%%/%luB",
                 (double)s_task_snap.wifi_pct, (unsigned long)s_task_snap.wifi_stk_bytes);
    }
    uint32_t free_k = (uint32_t)(esp_get_free_heap_size() / 1024U);
    uint32_t min_k  = (uint32_t)(esp_get_minimum_free_heap_size() / 1024U);
    uint32_t max_k  = (uint32_t)(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) / 1024U);
    const char *r = role ? role : "UNK";
    if (s_task_snap.idle_valid) {
        return snprintf(buf, buf_len,
                        "SIMD_TASK[%s] idle=%.1f%% top=%s%s | heap=free=%luK/min=%luK/largest=%luK",
                        r, (double)s_task_snap.idle_pct, (pos > 0U) ? top : "none",
                        stk, (unsigned long)free_k, (unsigned long)min_k,
                        (unsigned long)max_k);
    }
    return snprintf(buf, buf_len,
                    "SIMD_TASK[%s] top=%s%s | heap=free=%luK/min=%luK/largest=%luK",
                    r, (pos > 0U) ? top : "none", stk,
                    (unsigned long)free_k, (unsigned long)min_k, (unsigned long)max_k);
}
#endif /* CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_USE_TRACE_FACILITY */

static void sample_cpu(simd_ab_cpu_t *out) {
    memset(out, 0, sizeof(*out));
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
    memset(&s_task_snap, 0, sizeof(s_task_snap));
    uint32_t cur_total = 0U;
    uint32_t cur_idle[2] = {0U, 0U};
    uint8_t ncores = 1U;
    if (!sample_idle_counters(&cur_total, cur_idle, &ncores)) {
        return;
    }
    if (s_cpu_have_prev) {
        (void)simd_ab_compute_cpu_delta(s_prev_total_rt, cur_total,
                                        s_prev_idle_rt, cur_idle, ncores, out);
    }
    uint32_t d_total = cur_total - s_prev_total_rt;
    sample_task_deltas(d_total);
    if (s_task_snap.valid && out->valid) {
        s_task_snap.idle_valid = true;
        s_task_snap.idle_pct = clamp_pct(100.0f - out->total_pct);
    }
    s_prev_total_rt   = cur_total;
    s_prev_idle_rt[0] = cur_idle[0];
    s_prev_idle_rt[1] = cur_idle[1];
    s_cpu_have_prev   = true;
#endif
}

static void sample_temp(simd_ab_temp_t *out) {
    memset(out, 0, sizeof(*out));
#if defined(CONFIG_SOC_TEMP_SENSOR_SUPPORTED)
    if (s_tsens) {
        float c = 0.0f;
        if (temperature_sensor_get_celsius(s_tsens, &c) == ESP_OK) {
            out->valid   = true;
            out->celsius = c;
        }
    }
#endif
}

void simd_ab_metrics_init(void) {
    if (s_ab_inited) {
        return;
    }
    s_ab_inited = true;

#if defined(CONFIG_SOC_TEMP_SENSOR_SUPPORTED)
    temperature_sensor_config_t tcfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&tcfg, &s_tsens) == ESP_OK) {
        if (temperature_sensor_enable(s_tsens) != ESP_OK) {
            (void)temperature_sensor_uninstall(s_tsens);
            s_tsens = NULL;
        }
    } else {
        s_tsens = NULL;
    }
#endif

    simd_ab_metrics_reset_session();
}

void simd_ab_metrics_reset_session(void) {
    simd_ab_fec_reset();
    memset(&s_prev_fec, 0, sizeof(s_prev_fec));
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
    uint32_t cur_total = 0U;
    uint32_t cur_idle[2] = {0U, 0U};
    uint8_t ncores = 1U;
    s_tasks_have_prev = false;
    s_prev_task_count = 0U;
    s_task_log_seq = 0U;
    memset(&s_task_snap, 0, sizeof(s_task_snap));
    if (sample_idle_counters(&cur_total, cur_idle, &ncores)) {
        s_prev_total_rt   = cur_total;
        s_prev_idle_rt[0] = cur_idle[0];
        s_prev_idle_rt[1] = cur_idle[1];
        s_cpu_have_prev   = true;
        if (s_task_got > 0U) {
            task_store_baseline(s_task_got);
            s_tasks_have_prev = true;
        }
    } else {
        s_cpu_have_prev = false;
    }
#endif
}

int simd_ab_metrics_sample_and_format(char *buf,
                                      size_t buf_len,
                                      const char *role,
                                      double throughput_mbps) {
    if (!s_ab_inited) {
        simd_ab_metrics_init();
    }

    simd_ab_cpu_t cpu;
    simd_ab_temp_t temp;
    simd_ab_fec_snap_t cum;
    simd_ab_fec_snap_t win;

    sample_cpu(&cpu);
    sample_temp(&temp);
    simd_ab_fec_snapshot(&cum);

    win.enc_calls  = (cum.enc_calls  >= s_prev_fec.enc_calls)  ? (cum.enc_calls  - s_prev_fec.enc_calls)  : cum.enc_calls;
    win.enc_cycles = (cum.enc_cycles >= s_prev_fec.enc_cycles) ? (cum.enc_cycles - s_prev_fec.enc_cycles) : cum.enc_cycles;
    win.dec_calls  = (cum.dec_calls  >= s_prev_fec.dec_calls)  ? (cum.dec_calls  - s_prev_fec.dec_calls)  : cum.dec_calls;
    win.dec_cycles = (cum.dec_cycles >= s_prev_fec.dec_cycles) ? (cum.dec_cycles - s_prev_fec.dec_cycles) : cum.dec_cycles;
    s_prev_fec = cum;

    uint32_t cpu_mhz = esp_rom_get_cpu_ticks_per_us();
    return simd_ab_format_line(buf, buf_len, role, mega_vec_backend_name(),
                               throughput_mbps, &cpu, &temp, &cum, &win, cpu_mhz);
}

static void simd_ab_maybe_log_tasks_async(const char *tag, const char *role) {
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
    if ((++s_task_log_seq % SIMD_AB_TASK_LOG_EVERY) == 0U) {
        char tline[260];
        int tn = simd_ab_format_task_line(tline, sizeof(tline), role);
        if (tn > 0) {
            async_log_info(tag, "%s", tline);
        }
    }
#else
    (void)tag; (void)role;
#endif
}

static void simd_ab_maybe_log_tasks_esp(const char *tag, const char *role) {
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
    if ((++s_task_log_seq % SIMD_AB_TASK_LOG_EVERY) == 0U) {
        char tline[260];
        int tn = simd_ab_format_task_line(tline, sizeof(tline), role);
        if (tn > 0) {
            ESP_LOGI(tag, "%s", tline);
        }
    }
#else
    (void)tag; (void)role;
#endif
}

void simd_ab_metrics_log_async(const char *tag, const char *role, double throughput_mbps) {
    char line[280];
    int n = simd_ab_metrics_sample_and_format(line, sizeof(line), role, throughput_mbps);
    if (n > 0) {
        async_log_info(tag, "%s", line);
        simd_ab_maybe_log_tasks_async(tag, role);
    }
}

void simd_ab_metrics_log_esp(const char *tag, const char *role, double throughput_mbps) {
    char line[280];
    int n = simd_ab_metrics_sample_and_format(line, sizeof(line), role, throughput_mbps);
    if (n > 0) {
        ESP_LOGI(tag, "%s", line);
        simd_ab_maybe_log_tasks_esp(tag, role);
    }
}

void simd_ab_metrics_write_usb(const char *role, double throughput_mbps) {
    char line[284];
    int n = simd_ab_metrics_sample_and_format(line, sizeof(line) - 2U, role, throughput_mbps);
    if (n > 0) {
        size_t len = ((size_t)n < (sizeof(line) - 2U)) ? (size_t)n : (sizeof(line) - 2U);
        line[len++] = '\n';
        line[len]   = '\0';
        usb_serial_jtag_write_bytes(line, len, pdMS_TO_TICKS(50));
    }
}

#else /* !CONFIG_ESPNOW_MEGA_AB_METRICS */

void simd_ab_metrics_init(void) {}
void simd_ab_metrics_reset_session(void) {}
int simd_ab_metrics_sample_and_format(char *buf, size_t buf_len, const char *role, double throughput_mbps) {
    (void)buf; (void)buf_len; (void)role; (void)throughput_mbps;
    return 0;
}
void simd_ab_metrics_log_async(const char *tag, const char *role, double throughput_mbps) {
    (void)tag; (void)role; (void)throughput_mbps;
}
void simd_ab_metrics_log_esp(const char *tag, const char *role, double throughput_mbps) {
    (void)tag; (void)role; (void)throughput_mbps;
}
void simd_ab_metrics_write_usb(const char *role, double throughput_mbps) {
    (void)role; (void)throughput_mbps;
}

#endif /* CONFIG_ESPNOW_MEGA_AB_METRICS */

#endif /* ESP_PLATFORM */
