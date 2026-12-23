# SPDX-License-Identifier: Apache-2.0
# ESP-NOW Mega Unified Firmware (Bench + Video + Still)

Single firmware image combining `esp32-p2p-bench`, `espnow-live-video`, and `examples/still-photo-test` as isolated modules with NVS-persisted runtime mode switching (`bench`, `video`, `still`). All three standalone app projects remain unchanged and independently buildable.

## Runtime Mode Switching (Console / NVS / Remote ESP-NOW)

- `mode` / `mode show` — print active mode, next-boot NVS mode, and compile default.
- `mode bench` | `mode video` | `mode still` — save mode to NVS (`mega_cfg/app_mode`) and reboot automatically when switching from the active mode.
- `mode reset` — clear NVS override and reboot to the compile-time default if different from the active mode.
- `remote mode <bench|video|still|reset>` — switch the linked peer's mode over ESP-NOW and reboot it automatically (Bench and Video modes).
- `peer <AA:BB:CC:DD:EE:FF>` and `chan <1..13|auto|reset>` persist in the shared `mega_cfg` NVS namespace and carry across all three modes.

## Build Examples (ESP-IDF v5.4.5)

```bash
cd espnow-mega-unified

# ESP32-S3 Sense (TX: Bench TX + Video TX + Still TX, Octal PSRAM, 240 MHz)
idf.py -B build-unified-s3 -D SDKCONFIG=sdkconfig-unified-s3 set-target esp32s3
idf.py -B build-unified-s3 -D SDKCONFIG=sdkconfig-unified-s3 build

# ESP32-C6 (RX: Bench RX + Video RX + Still RX, 160 MHz)
idf.py -B build-unified-c6 -D SDKCONFIG=sdkconfig-unified-c6 set-target esp32c6
idf.py -B build-unified-c6 -D SDKCONFIG=sdkconfig-unified-c6 build
```

Fits comfortably inside the shared `1.92 MB` (`0x1E0000`) dual-OTA slot (`../partitions_ota.csv`) with full wireless OTA support (`tools/ota_push.py`).
