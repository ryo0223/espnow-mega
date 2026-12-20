// SPDX-License-Identifier: Apache-2.0
#include "vid_flash_rec.h"
#include "ota_proto.h"

#include <stddef.h>
#include <string.h>

void vid_flash_rec_hdr_init(vid_rec_hdr_t *hdr, uint32_t data_bytes,
                            uint32_t frame_count, uint32_t duration_ms) {
    if (!hdr) return;
    memset(hdr, 0, sizeof(*hdr));
    hdr->magic = VID_REC_HDR_MAGIC;
    hdr->version = VID_REC_HDR_VERSION;
    hdr->data_bytes = data_bytes;
    hdr->frame_count = frame_count;
    hdr->duration_ms = duration_ms;
    hdr->crc32 = espnow_ota_crc32((const uint8_t *)hdr, offsetof(vid_rec_hdr_t, crc32));
}

bool vid_flash_rec_hdr_valid(const vid_rec_hdr_t *hdr, uint32_t part_size) {
    if (!hdr || part_size <= VID_REC_DATA_OFFSET) return false;
    if (hdr->magic != VID_REC_HDR_MAGIC || hdr->version != VID_REC_HDR_VERSION) {
        return false;
    }
    uint32_t max_data = part_size - VID_REC_DATA_OFFSET;
    if (hdr->data_bytes == 0U || hdr->data_bytes > max_data || hdr->frame_count == 0U) {
        return false;
    }
    uint32_t calc = espnow_ota_crc32((const uint8_t *)hdr, offsetof(vid_rec_hdr_t, crc32));
    return calc == hdr->crc32;
}

#if defined(ESP_PLATFORM) && defined(CONFIG_VIDEO_FLASH_REC) && !CONFIG_VIDEO_ROLE_TX

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdatomic.h>
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "driver/usb_serial_jtag.h"
#include "ota_service.h"
#include "rt_cfg.h"

#define VID_REC_ERASE_BLK_SZ 65536U /* 64 KB erase blocks with yield between blocks */
#define VID_REC_IO_CHUNK_SZ  4096U  /* 4 KB write/read chunks to keep cache-off windows ~1-2 ms */

typedef enum {
    VID_REC_MODE_IDLE      = 0,
    VID_REC_MODE_ERASING   = 1,
    VID_REC_MODE_PREPARE   = 2,
    VID_REC_MODE_RECORDING = 3,
    VID_REC_MODE_DUMPING   = 4,
} vid_rec_mode_t;

static const esp_partition_t *s_rec_part = NULL;
static bool                   s_rec_part_is_ota_fallback = false;
static TaskHandle_t           s_usb_task_h = NULL;
static TaskHandle_t           s_rx_ctrl_task_h = NULL;

static atomic_int             s_mode = VID_REC_MODE_IDLE;
static atomic_bool            s_want_high_budget = false;
static atomic_bool            s_fb_notify = false;
static atomic_uint            s_req_dur_ms = VID_REC_DEFAULT_SEC * 1000U;

static bool                   s_pre_erased = false;
static int64_t                s_rec_start_us = 0;
static int64_t                s_rec_end_us = 0;
static uint32_t               s_rec_write_off = 0;
static uint32_t               s_rec_frames = 0;
static bool                   s_rec_full = false;

static void rec_usb_write_all(const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    int zero_retries = 0;
    while (sent < len) {
        size_t chunk = len - sent;
        if (chunk > VID_REC_IO_CHUNK_SZ) chunk = VID_REC_IO_CHUNK_SZ;
        int w = usb_serial_jtag_write_bytes((const char *)(p + sent), chunk, pdMS_TO_TICKS(100));
        if (w > 0) {
            sent += (size_t)w;
            zero_retries = 0;
        } else {
            if (++zero_retries >= 50) { /* 5 s stall guard */
                break;
            }
        }
    }
}

static void rec_usb_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void rec_usb_printf(const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    size_t len = ((size_t)n < sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1U);
    rec_usb_write_all(buf, len);
}

static void rec_set_high_budget(bool en) {
    bool prev = atomic_exchange_explicit(&s_want_high_budget, en, memory_order_acq_rel);
    if (prev != en) {
        atomic_store_explicit(&s_fb_notify, true, memory_order_release);
        if (s_rx_ctrl_task_h) {
            xTaskNotifyGive(s_rx_ctrl_task_h);
        }
    }
}

static const esp_partition_t *rec_resolve_partition(bool *is_ota_fallback_out) {
    if (is_ota_fallback_out) *is_ota_fallback_out = false;
    const esp_partition_t *p = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "vid_rec");
    if (p && p->size > VID_REC_DATA_OFFSET) {
        return p;
    }
    /* Fallback to inactive OTA slot only if running image is already confirmed valid */
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running) {
        esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
        if (esp_ota_get_state_partition(running, &st) == ESP_OK &&
            st == ESP_OTA_IMG_PENDING_VERIFY) {
            return NULL;
        }
    }
    p = esp_ota_get_next_update_partition(NULL);
    if (p && p->size > VID_REC_DATA_OFFSET) {
        if (is_ota_fallback_out) *is_ota_fallback_out = true;
        return p;
    }
    return NULL;
}

static bool rec_erase_partition(void) {
    if (!s_rec_part) return false;
    uint32_t total = s_rec_part->size;
    for (uint32_t off = 0; off < total; off += VID_REC_ERASE_BLK_SZ) {
        uint32_t blk = total - off;
        if (blk > VID_REC_ERASE_BLK_SZ) blk = VID_REC_ERASE_BLK_SZ;
        esp_err_t err = esp_partition_erase_range(s_rec_part, off, blk);
        if (err != ESP_OK) {
            rec_usb_printf("\nVID_REC_ERR ERASE_0x%x off=%lu\n",
                           (unsigned)err, (unsigned long)off);
            s_pre_erased = false;
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    s_pre_erased = true;
    return true;
}

static bool rec_write_flash_chunked(uint32_t offset, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    size_t pos = 0;
    while (pos < len) {
        size_t chunk = len - pos;
        if (chunk > VID_REC_IO_CHUNK_SZ) chunk = VID_REC_IO_CHUNK_SZ;
        esp_err_t err = esp_partition_write(s_rec_part, offset + pos, p + pos, chunk);
        if (err != ESP_OK) {
            return false;
        }
        pos += chunk;
        if (pos < len) {
            taskYIELD();
        }
    }
    return true;
}

static void rec_finish_recording(void) {
    int64_t now = esp_timer_get_time();
    uint32_t dur_ms = (now > s_rec_start_us) ? (uint32_t)((now - s_rec_start_us) / 1000LL) : 1U;
    if (dur_ms == 0U) dur_ms = 1U;

    bool hdr_ok = false;
    if (s_rec_frames > 0U && s_rec_write_off > 0U) {
        vid_rec_hdr_t hdr;
        vid_flash_rec_hdr_init(&hdr, s_rec_write_off, s_rec_frames, dur_ms);
        hdr_ok = (esp_partition_write(s_rec_part, 0, &hdr, sizeof(hdr)) == ESP_OK);
    }

    float fps = ((float)s_rec_frames * 1000.0f) / (float)dur_ms;
    float mbps = ((float)s_rec_write_off * 8.0f) / ((float)dur_ms * 1000.0f);
    rec_set_high_budget(false);
    atomic_store_explicit(&s_mode, VID_REC_MODE_IDLE, memory_order_release);

    if (s_rec_frames == 0U) {
        rec_usb_printf("\nVID_REC_DONE frames=0 bytes=0 duration_ms=%lu fps=0.0 mbps=0.00 part=%s%s\n",
                       (unsigned long)dur_ms, s_rec_part->label,
                       s_rec_full ? " full=1" : "");
    } else if (!hdr_ok) {
        rec_usb_printf("\nVID_REC_ERR HDR_WRITE\n");
    } else {
        rec_usb_printf("\nVID_REC_DONE frames=%lu bytes=%lu duration_ms=%lu fps=%.1f mbps=%.2f part=%s%s\n",
                       (unsigned long)s_rec_frames, (unsigned long)s_rec_write_off,
                       (unsigned long)dur_ms, fps, mbps, s_rec_part->label,
                       s_rec_full ? " full=1" : "");
    }
}

void vid_flash_rec_set_rx_ctrl_task(TaskHandle_t rx_ctrl_task) {
    s_rx_ctrl_task_h = rx_ctrl_task;
}

static bool vid_flash_rec_handle_cmd(const char *line);

void vid_flash_rec_init(TaskHandle_t usb_task, TaskHandle_t rx_ctrl_task) {
    s_usb_task_h = usb_task;
    if (rx_ctrl_task) s_rx_ctrl_task_h = rx_ctrl_task;
    s_rec_part = rec_resolve_partition(&s_rec_part_is_ota_fallback);
    s_pre_erased = false;
    atomic_store_explicit(&s_mode, VID_REC_MODE_IDLE, memory_order_release);
    atomic_store_explicit(&s_want_high_budget, false, memory_order_release);
    atomic_store_explicit(&s_fb_notify, false, memory_order_release);
    rt_cfg_console_set_custom_cmd_hook(vid_flash_rec_handle_cmd);
}

static bool ascii_ieq(const char *a, const char *b) {
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

static bool vid_flash_rec_handle_cmd(const char *line) {
    if (!line) return false;
    char tmp[64];
    size_t len = strnlen(line, sizeof(tmp) - 1U);
    memcpy(tmp, line, len);
    tmp[len] = '\0';

    char *tok[3] = { NULL, NULL, NULL };
    int ntok = 0;
    char *p = tmp;
    while (*p && ntok < 3) {
        while (*p && isspace((unsigned char)*p)) p++;
        if (!*p) break;
        tok[ntok++] = p;
        while (*p && !isspace((unsigned char)*p)) p++;
        if (*p) *p++ = '\0';
    }
    if (ntok == 0) return false;

    bool is_rec   = ascii_ieq(tok[0], "record");
    bool is_dump  = ascii_ieq(tok[0], "dump");
    bool is_erase = ascii_ieq(tok[0], "erase");
    bool is_stat  = ascii_ieq(tok[0], "rec");
    if (!is_rec && !is_dump && !is_erase && !is_stat) {
        return false;
    }

    if (!s_rec_part) {
        s_rec_part = rec_resolve_partition(&s_rec_part_is_ota_fallback);
    }
    if (!s_rec_part) {
        rec_usb_printf("\nVID_REC_ERR NO_PARTITION\n");
        return true;
    }

    if (is_stat) {
        vid_rec_hdr_t hdr;
        bool valid = (esp_partition_read(s_rec_part, 0, &hdr, sizeof(hdr)) == ESP_OK) &&
                     vid_flash_rec_hdr_valid(&hdr, s_rec_part->size);
        rec_usb_printf("\nVID_REC_STATUS part=%s(%luKB,%s) mode=%d pre_erased=%d saved=%s frames=%lu bytes=%lu dur_ms=%lu\n",
                       s_rec_part->label, (unsigned long)(s_rec_part->size / 1024U),
                       s_rec_part_is_ota_fallback ? "ota_inactive" : "vid_rec",
                       atomic_load_explicit(&s_mode, memory_order_acquire),
                       s_pre_erased ? 1 : 0,
                       valid ? "yes" : "no",
                       valid ? (unsigned long)hdr.frame_count : 0UL,
                       valid ? (unsigned long)hdr.data_bytes : 0UL,
                       valid ? (unsigned long)hdr.duration_ms : 0UL);
        return true;
    }

    if (ota_service_is_busy()) {
        rec_usb_printf("\nVID_REC_ERR OTA_BUSY\n");
        return true;
    }
    if (atomic_load_explicit(&s_mode, memory_order_acquire) != VID_REC_MODE_IDLE) {
        rec_usb_printf("\nVID_REC_ERR BUSY\n");
        return true;
    }

    if (is_rec) {
        uint32_t sec = VID_REC_DEFAULT_SEC;
        if (ntok >= 2) {
            unsigned v = 0;
            bool ok = true;
            for (const char *s = tok[1]; *s; s++) {
                if (!isdigit((unsigned char)*s)) { ok = false; break; }
                v = v * 10U + (unsigned)(*s - '0');
            }
            if (!ok || v < VID_REC_MIN_SEC || v > VID_REC_MAX_SEC) {
                rec_usb_printf("\nVID_REC_ERR BAD_SEC (1..%u)\n", (unsigned)VID_REC_MAX_SEC);
                return true;
            }
            sec = v;
        }
        atomic_store_explicit(&s_req_dur_ms, sec * 1000U, memory_order_release);
        rec_set_high_budget(true);
        atomic_store_explicit(&s_mode, VID_REC_MODE_PREPARE, memory_order_release);
        if (s_usb_task_h) xTaskNotifyGive(s_usb_task_h);
        return true;
    }

    if (is_erase) {
        atomic_store_explicit(&s_mode, VID_REC_MODE_ERASING, memory_order_release);
        if (s_usb_task_h) xTaskNotifyGive(s_usb_task_h);
        return true;
    }

    /* is_dump */
    vid_rec_hdr_t hdr;
    if (esp_partition_read(s_rec_part, 0, &hdr, sizeof(hdr)) != ESP_OK ||
        !vid_flash_rec_hdr_valid(&hdr, s_rec_part->size)) {
        rec_usb_printf("\nVID_DUMP_ERR EMPTY\n");
        return true;
    }
    atomic_store_explicit(&s_mode, VID_REC_MODE_DUMPING, memory_order_release);
    if (s_usb_task_h) xTaskNotifyGive(s_usb_task_h);
    return true;
}

bool vid_flash_rec_owns_usb(void) {
    return atomic_load_explicit(&s_mode, memory_order_acquire) != VID_REC_MODE_IDLE;
}

bool vid_flash_rec_want_high_budget(void) {
    return atomic_load_explicit(&s_want_high_budget, memory_order_acquire);
}

bool vid_flash_rec_is_recording(void) {
    return atomic_load_explicit(&s_mode, memory_order_acquire) == VID_REC_MODE_RECORDING;
}

bool vid_flash_rec_is_busy(void) {
    return atomic_load_explicit(&s_mode, memory_order_acquire) != VID_REC_MODE_IDLE;
}

bool vid_flash_rec_consume_fb_notify(void) {
    return atomic_exchange_explicit(&s_fb_notify, false, memory_order_acq_rel);
}

void vid_flash_rec_service(void) {
    int mode = atomic_load_explicit(&s_mode, memory_order_acquire);
    if (mode == VID_REC_MODE_IDLE) {
        return;
    }

    if (mode == VID_REC_MODE_ERASING) {
        rec_usb_printf("\nVID_ERASE_START part=%s size=%lu\n",
                       s_rec_part->label, (unsigned long)s_rec_part->size);
        if (rec_erase_partition()) {
            rec_usb_printf("VID_ERASE_OK part=%s size=%lu\n",
                           s_rec_part->label, (unsigned long)s_rec_part->size);
        }
        atomic_store_explicit(&s_mode, VID_REC_MODE_IDLE, memory_order_release);
        return;
    }

    if (mode == VID_REC_MODE_PREPARE) {
        uint32_t dur_ms = atomic_load_explicit(&s_req_dur_ms, memory_order_acquire);
        if (!s_pre_erased) {
            rec_usb_printf("\nVID_REC_ERASING part=%s size=%lu\n",
                           s_rec_part->label, (unsigned long)s_rec_part->size);
            if (!rec_erase_partition()) {
                rec_set_high_budget(false);
                atomic_store_explicit(&s_mode, VID_REC_MODE_IDLE, memory_order_release);
                return;
            }
        }
        /* Brief grace so S3 TX receives VID_FB_FLAG_RECORDING before capture window opens */
        vTaskDelay(pdMS_TO_TICKS(50));
        s_pre_erased = false;
        s_rec_write_off = 0;
        s_rec_frames = 0;
        s_rec_full = false;
        s_rec_start_us = esp_timer_get_time();
        s_rec_end_us = s_rec_start_us + ((int64_t)dur_ms * 1000LL);
        atomic_store_explicit(&s_mode, VID_REC_MODE_RECORDING, memory_order_release);
        rec_usb_printf("\nVID_REC_START duration_ms=%lu max_bytes=%lu part=%s\n",
                       (unsigned long)dur_ms,
                       (unsigned long)(s_rec_part->size - VID_REC_DATA_OFFSET),
                       s_rec_part->label);
        return;
    }

    if (mode == VID_REC_MODE_RECORDING) {
        if (esp_timer_get_time() >= s_rec_end_us) {
            rec_finish_recording();
        }
        return;
    }

    if (mode == VID_REC_MODE_DUMPING) {
        vid_rec_hdr_t hdr;
        if (esp_partition_read(s_rec_part, 0, &hdr, sizeof(hdr)) != ESP_OK ||
            !vid_flash_rec_hdr_valid(&hdr, s_rec_part->size)) {
            rec_usb_printf("\nVID_DUMP_ERR EMPTY\n");
            atomic_store_explicit(&s_mode, VID_REC_MODE_IDLE, memory_order_release);
            return;
        }
        rec_usb_printf("\nVID_DUMP_BEGIN %lu %lu %lu\n",
                       (unsigned long)hdr.data_bytes,
                       (unsigned long)hdr.frame_count,
                       (unsigned long)hdr.duration_ms);
        static uint8_t dump_buf[VID_REC_IO_CHUNK_SZ];
        uint32_t rem = hdr.data_bytes;
        uint32_t off = VID_REC_DATA_OFFSET;
        while (rem > 0U && !ota_service_tx_active()) {
            uint32_t n = (rem > sizeof(dump_buf)) ? (uint32_t)sizeof(dump_buf) : rem;
            if (esp_partition_read(s_rec_part, off, dump_buf, n) != ESP_OK) {
                rec_usb_printf("\nVID_DUMP_ERR READ\n");
                atomic_store_explicit(&s_mode, VID_REC_MODE_IDLE, memory_order_release);
                return;
            }
            rec_usb_write_all(dump_buf, n);
            off += n;
            rem -= n;
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        rec_usb_printf("\nVID_DUMP_END\n");
        atomic_store_explicit(&s_mode, VID_REC_MODE_IDLE, memory_order_release);
        return;
    }
}

void vid_flash_rec_append_frame(const void *hdr, size_t hdr_len,
                                const uint8_t *jpeg, size_t jpeg_len) {
    if (atomic_load_explicit(&s_mode, memory_order_acquire) != VID_REC_MODE_RECORDING) {
        return;
    }
    if (!s_rec_part || !hdr || !jpeg || jpeg_len == 0U) {
        return;
    }
    if (esp_timer_get_time() >= s_rec_end_us) {
        rec_finish_recording();
        return;
    }
    uint32_t need = (uint32_t)(hdr_len + jpeg_len);
    uint32_t cap = s_rec_part->size - VID_REC_DATA_OFFSET;
    if (s_rec_write_off + need > cap) {
        s_rec_full = true;
        rec_finish_recording();
        return;
    }
    uint32_t base = VID_REC_DATA_OFFSET + s_rec_write_off;
    if (!rec_write_flash_chunked(base, hdr, hdr_len) ||
        !rec_write_flash_chunked(base + (uint32_t)hdr_len, jpeg, jpeg_len)) {
        rec_finish_recording();
        return;
    }
    s_rec_write_off += need;
    s_rec_frames++;
    if (esp_timer_get_time() >= s_rec_end_us) {
        rec_finish_recording();
    }
}

#endif /* ESP_PLATFORM && CONFIG_VIDEO_FLASH_REC && !CONFIG_VIDEO_ROLE_TX */
