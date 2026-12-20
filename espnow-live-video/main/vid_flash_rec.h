// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Flash-backed high-rate video burst recorder for ESP32-C6 Video RX (optional, Kconfig default n).
 * Removal: delete vid_flash_rec.{c,h}, tools/video_flash_dump.py, tests/test_video_flash_dump.py, CONFIG_VIDEO_FLASH_REC, and vid_flash_rec_* hooks in main.c/CMakeLists.txt/Makefile/test_core.c.
 *
 * Bypasses the ~5.7 Mbps USB-Serial-JTAG CDC bottleneck by writing received
 * V2 framed JPEGs (24B vid_usb_hdr_t + JPEG payload) sequentially to flash
 * during a short recording window (default 3 s), then streaming them out over
 * USB on demand via `dump`.
 *
 * Partition selection (zero-impact on existing OTA layout):
 * 1. Dedicated data partition named "vid_rec" if present in the partition table.
 * 2. Otherwise falls back to the inactive OTA slot (`esp_ota_get_next_update_partition`)
 *    ONLY when the running image is already confirmed valid (not PENDING_VERIFY)
 *    and no OTA transfer is active. Never modifies `otadata`.
 */

#define VID_REC_HDR_MAGIC       0x52454331U /* "REC1" */
#define VID_REC_HDR_VERSION     1U
#define VID_REC_DATA_OFFSET     4096U       /* 4 KB sector 0 holds vid_rec_hdr_t; frames start at 4 KB */
#define VID_REC_DEFAULT_SEC     3U
#define VID_REC_MIN_SEC         1U
#define VID_REC_MAX_SEC         10U

typedef struct __attribute__((packed)) {
    uint32_t magic;       /* VID_REC_HDR_MAGIC */
    uint32_t version;     /* VID_REC_HDR_VERSION */
    uint32_t data_bytes;  /* Total bytes of sequential (vid_usb_hdr_t + JPEG) at VID_REC_DATA_OFFSET */
    uint32_t frame_count; /* Number of recorded frames */
    uint32_t duration_ms; /* Actual recording duration in ms */
    uint32_t crc32;       /* IEEE 802.3 CRC-32 over header fields [magic..duration_ms] */
} vid_rec_hdr_t;

/* Pure-C header helpers (host-testable). */
void vid_flash_rec_hdr_init(vid_rec_hdr_t *hdr, uint32_t data_bytes,
                            uint32_t frame_count, uint32_t duration_ms);
bool vid_flash_rec_hdr_valid(const vid_rec_hdr_t *hdr, uint32_t part_size);

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if defined(CONFIG_VIDEO_FLASH_REC) && !CONFIG_VIDEO_ROLE_TX

/* Initialize recorder state and register console commands (record/dump/erase/rec). */
void vid_flash_rec_init(TaskHandle_t usb_task, TaskHandle_t rx_ctrl_task);
void vid_flash_rec_set_rx_ctrl_task(TaskHandle_t rx_ctrl_task);

/* True whenever live USB JPEG output & WAIT heartbeat must pause (erasing, recording, or dumping). */
bool vid_flash_rec_owns_usb(void);

/* True when S3 TX should lift USB-throttled dynamic-Q limits (VID_FB_FLAG_RECORDING). */
bool vid_flash_rec_want_high_budget(void);

/* True when currently capturing incoming frames to flash (instead of streaming to USB). */
bool vid_flash_rec_is_recording(void);

/* True when a flash erase/record/dump is active (extends RX link watchdog). */
bool vid_flash_rec_is_busy(void);

/* Returns true once whenever `want_high_budget` transitions so rx_ctrl_task sends immediate feedback. */
bool vid_flash_rec_consume_fb_notify(void);

/* Service pending erase / record start / record stop / dump inside usb_video_tx_task. */
void vid_flash_rec_service(void);

/* Append one complete V2 frame (hdr + jpeg) to flash while recording. */
void vid_flash_rec_append_frame(const void *hdr, size_t hdr_len,
                                const uint8_t *jpeg, size_t jpeg_len);

#else /* CONFIG_VIDEO_FLASH_REC disabled (default): zero-cost inline stubs */

static inline void vid_flash_rec_init(TaskHandle_t usb_task, TaskHandle_t rx_ctrl_task) {
    (void)usb_task; (void)rx_ctrl_task;
}
static inline void vid_flash_rec_set_rx_ctrl_task(TaskHandle_t rx_ctrl_task) { (void)rx_ctrl_task; }
static inline bool vid_flash_rec_owns_usb(void) { return false; }
static inline bool vid_flash_rec_want_high_budget(void) { return false; }
static inline bool vid_flash_rec_is_recording(void) { return false; }
static inline bool vid_flash_rec_is_busy(void) { return false; }
static inline bool vid_flash_rec_consume_fb_notify(void) { return false; }
static inline void vid_flash_rec_service(void) {}
static inline void vid_flash_rec_append_frame(const void *hdr, size_t hdr_len,
                                              const uint8_t *jpeg, size_t jpeg_len) {
    (void)hdr; (void)hdr_len; (void)jpeg; (void)jpeg_len;
}

#endif /* CONFIG_VIDEO_FLASH_REC && !CONFIG_VIDEO_ROLE_TX */
#endif /* ESP_PLATFORM */

#ifdef __cplusplus
}
#endif
