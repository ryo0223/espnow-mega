// SPDX-License-Identifier: Apache-2.0
#include "simd_ab_metrics.h"
#include "mega_vec.h"

#include <stdio.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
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
#define SIMD_AB_MAX_TASKS 32U
static TaskStatus_t s_task_buf[SIMD_AB_MAX_TASKS];
static bool         s_cpu_have_prev = false;
static uint32_t     s_prev_total_rt = 0U;
static uint32_t     s_prev_idle_rt[2] = {0U, 0U};

static bool sample_idle_counters(uint32_t *out_total, uint32_t out_idle[2], uint8_t *out_ncores) {
    UBaseType_t n = uxTaskGetNumberOfTasks();
    if (n == 0U || n > SIMD_AB_MAX_TASKS) {
        return false;
    }
    configRUN_TIME_COUNTER_TYPE total_rt = 0;
    UBaseType_t got = uxTaskGetSystemState(s_task_buf, SIMD_AB_MAX_TASKS, &total_rt);
    if (got == 0U) {
        return false;
    }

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
#endif /* CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_USE_TRACE_FACILITY */

static void sample_cpu(simd_ab_cpu_t *out) {
    memset(out, 0, sizeof(*out));
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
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
    if (sample_idle_counters(&cur_total, cur_idle, &ncores)) {
        s_prev_total_rt   = cur_total;
        s_prev_idle_rt[0] = cur_idle[0];
        s_prev_idle_rt[1] = cur_idle[1];
        s_cpu_have_prev   = true;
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

void simd_ab_metrics_log_async(const char *tag, const char *role, double throughput_mbps) {
    char line[280];
    int n = simd_ab_metrics_sample_and_format(line, sizeof(line), role, throughput_mbps);
    if (n > 0) {
        async_log_info(tag, "%s", line);
    }
}

void simd_ab_metrics_log_esp(const char *tag, const char *role, double throughput_mbps) {
    char line[280];
    int n = simd_ab_metrics_sample_and_format(line, sizeof(line), role, throughput_mbps);
    if (n > 0) {
        ESP_LOGI(tag, "%s", line);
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
