# SPDX-License-Identifier: Apache-2.0
# ESP-NOW Mega Unified Firmware (Bench + Video + Still)

Single firmware image combining `esp32-p2p-bench`, `espnow-live-video`, and `examples/still-photo-test` as isolated modules with NVS-persisted runtime mode switching (`bench`, `video`, `still`). The three standalone app projects remain independently buildable; the unified app compiles their sources through thin module translation units with `ESPNOW_UNIFIED_BUILD=1` and adds the mode-switch glue (`main/unified_main.c`).

## Runtime Mode Switching (Console / NVS / Remote ESP-NOW)

- `mode` / `mode show` — print active mode, next-boot NVS mode, and compile default.
- `mode bench` | `mode video` | `mode still` — save mode to NVS (`mega_cfg/app_mode`) and reboot automatically when switching from the active mode (no reboot when the target is already active).
- `mode reset` — clear NVS override and reboot to the compile-time default if different from the active mode.
- `remote mode <bench|video|still|reset>` — switch the linked peer's mode over ESP-NOW (`RCFG` op `SET_APP_MODE`) and reboot it automatically. Available in all three unified modes when the peer also runs the unified firmware; standalone peers reply `ERR_UNSUP`.
- `peer <AA:BB:CC:DD:EE:FF>` (Bench-mode console command) and `chan <1..13|auto|reset>` (all modes) persist in the shared `mega_cfg` NVS namespace and carry across all three modes.
- Default mode is the `UNIFIED_DEFAULT_MODE_*` Kconfig choice (`CONFIG_UNIFIED_DEFAULT_MODE_BENCH=y` in `sdkconfig.defaults`); `CONFIG_PEER_MAC` defaults to the placeholder `02:00:00:00:00:01`, and `CONFIG_FIXED_CHANNEL` defaults to `0` (auto scan).

## Build Examples (ESP-IDF v5.4.5)

```bash
cd espnow-mega-unified

# ESP32-S3 Sense (TX: Bench TX + Video TX + Still TX, Octal PSRAM, 240 MHz)
idf.py -B build-unified-s3 set-target esp32s3   # applies sdkconfig.defaults + sdkconfig.defaults.esp32s3
idf.py -B build-unified-s3 build
idf.py -B build-unified-s3 -p /dev/ttyACM0 flash monitor

# ESP32-C6 (RX: Bench RX + Video RX + Still RX, 160 MHz)
idf.py -B build-unified-c6 set-target esp32c6   # applies sdkconfig.defaults + sdkconfig.defaults.esp32c6
idf.py -B build-unified-c6 build
idf.py -B build-unified-c6 -p /dev/ttyACM0 flash monitor
```

The tracked `sdkconfig.defaults` + target-specific defaults configure the role defaults (`TX` on S3, `RX` on C6), 4 MB flash, shared `../partitions_ota.csv` dual-OTA table, automatic rollback, and the ESP32-C6 RX Wi-Fi TX-buffer trim (`DYNAMIC_TX_BUFFER_NUM=16`, `TX_BA_WIN=16`) matching `espnow-live-video` so video mode fits 2×62 KB RX frame buffers alongside viewer USB output.

Measured image size (`2026-12-26`, ESP-IDF v6.1.1 + `espnow_mega_send()` WA): `1,044,336 B` (ESP32-C6) / `1,015,152 B` (ESP32-S3), ~`1.00 MB` (~`52–53%` of the `1.92 MB` / `0x1E0000` dual-OTA slot) with full wireless OTA support (`tools/ota_push.py`). Unified C6 video mode verified at `30.0 FPS` (`293` frames in `10 s`, `~29.3 FPS`, `rx_reasm_ms` p50 `6 ms` / max `14 ms`, Ch 13, RSSI `-60 dBm`) after allocating the two `62,178 B` RX buffers (`free=102,660 B / largest_8bit=86,016 B`).
