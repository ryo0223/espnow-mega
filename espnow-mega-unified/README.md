# SPDX-License-Identifier: Apache-2.0
# ESP-NOW Mega Unified Firmware (Bench + Video + Still)

Single firmware image combining `esp32-p2p-bench`, `espnow-live-video`, and `examples/still-photo-test` as isolated modules with NVS-persisted runtime mode switching (`bench`, `video`, `still`). The three standalone app projects remain independently buildable; the unified app compiles their sources through thin module translation units with `ESPNOW_UNIFIED_BUILD=1` and adds the mode-switch glue (`main/unified_main.c`).

## Runtime Mode Switching (Console / NVS / Remote ESP-NOW)

- `mode` / `mode show` — print active mode, next-boot NVS mode, and compile default.
- `mode bench` | `mode video` | `mode still` — save mode to NVS (`mega_cfg/app_mode`) and reboot automatically when switching from the active mode (no reboot when the target is already active).
- `mode reset` — clear NVS override and reboot to the compile-time default if different from the active mode.
- `remote mode <bench|video|still|reset>` — switch the linked peer's mode over ESP-NOW (`RCFG` op `SET_APP_MODE`) and reboot it automatically. Available in all three unified modes when the peer also runs the unified firmware; standalone peers reply `ERR_UNSUP`.
- `peer <AA:BB:CC:DD:EE:FF>` (Bench-mode console command) and `chan <1..13|auto|reset>` (all modes) persist in the shared `mega_cfg` NVS namespace and carry across all three modes.
- `sleep <10..3600|off|0|usb on|off|reset>` (Bench / Video TX) and `sleep now [<10..3600>]` (all modes) are available from the console; `remote sleep` / `remote sleep now` / `remote chan` / `remote role` / `remote reboot` work over `RCFG`.
- Default mode is the `UNIFIED_DEFAULT_MODE_*` Kconfig choice (`CONFIG_UNIFIED_DEFAULT_MODE_BENCH=y` in `sdkconfig.defaults`); `CONFIG_PEER_MAC` defaults to the placeholder `02:00:00:00:00:01`, and `CONFIG_FIXED_CHANNEL` defaults to `0` (auto scan). S3 defaults to Bench TX / Video TX / Still TX; C6 defaults to Bench RX / Video RX / Still RX.

## Bench Mode (`esp32-p2p-bench`)

High-rate P2P ESP-NOW v2.0 throughput / latency benchmark (no SoftAP by default):

- **Transport (build-time `CONFIG_BENCH_MODE_*`)**: high-rate ESP-NOW (default), UDP over SoftAP + lwIP, or Raw L2 802.11 data frames. `CONFIG_BENCH_ROLE_AP` / `STA` selects RX / TX, and `role tx|rx|reset` + `peer <MAC|reset>` can override role/peer in NVS.
- **Adaptive link**: 13-rung HT20/HT40 MCS rate control with PER feedback, near-range TPC, airtime/BSS-Load channel selection, fixed channel (`chan`), fixed/max rung limits, and runtime channel retreat under CCA/interference.
- **FEC**: Cauchy `RS(K,M)` with adaptive `M`, `D=2` interleave, and `mega_vec` SIMD on ESP32-S3 PIE.
- **A/B options**: ESP-NOW broadcast no-ACK mode (`CONFIG_BENCH_TX_BROADCAST`, watermark, base pacing), MTU, fixed rung, MAC retry-counter-zero, out-of-band RTT probe, PHY probe, C6 Wi-Fi HW stats debug, USB DTR/RTS reset ignore.
- **Control/telemetry**: live throughput/FPS/PER/RSSI/TPC/FEC stats over USB-Serial/JTAG; local `role`, `peer`, `chan`, `sleep`, `sleep now`, `ota`, `reboot`, `help`; remote `remote show`, `remote sleep`, `remote sleep now`, `remote chan`, `remote role`, `remote reboot`, `remote mode`.

## Video Mode (`espnow-live-video`)

Zero-AP OV3660 MJPEG camera stream from S3 Sense TX to C6 USB-Serial/JTAG RX bridge:

- **USB viewers**: Linux [`viewer.py`](../espnow-live-video/viewer.py) and standalone Android APK ([`android/README.md`](../android/README.md), Release [`android-v0.1.0`](https://github.com/ryo0223/espnow-mega/releases/tag/android-v0.1.0)) read the same 24-byte header + JPEG stream on USB IN `0x81`.
- **Viewer-aware C6 gating**: C6 console supports `viewer on|off|ping|show`. It starts active; when the app sends `viewer off` or its 1 s `viewer on` heartbeat is missing for 3 s, C6 stops `HELLO_ACK`/`FEEDBACK` and USB JPEG output, releases the link, and clears the selected TX MAC. While active, only the selected TX MAC is ACKed/accepted; non-selected camera HELLO/data are ignored. The Android app sends `viewer on` on foreground, repeats it every 1 s, and sends `viewer off` on `onStop`.
- **S3 camera TX idle policy**: no RX feedback for 1.5 s stops video TX immediately; the camera is parked (`OV3660 standby + esp_camera_deinit`) and the radio enters supported connectionless RF idle (100 ms wake window / 600 ms interval, HELLO only during wake windows) so reopening the app resumes in ~1–2 s. If no ACK returns for `CONFIG_VIDEO_IDLE_SLEEP_TIMEOUT_S` (default `1800` s / 30 min; `sleep <10..3600>` or `sleep off` overrides), it disables RF idle and enters periodic deep sleep (15 s deep, 2 s wake probe), then re-initializes the camera on ACK. `sleep usb on|off` controls whether USB enumeration inhibits sleep; console input grants a 60 s grace.
- **USB Full-Speed profile**: default 720p auto `20 fps`, JPEG `Q63` (max compression; ~29–30 KB/frame, ~4.8 Mbps), HD USB budget 36 KB (`VID_TX_DEFAULT_Q=63`). This fits the ~5.7 Mbps USB-Serial/JTAG CDC ceiling; 720p30 over Full-Speed USB saturates and drops frames, while 480p30 remains available and 720p60 / 1080p30 can be used over-air with null-sink/high-budget (`VIDEO_RX_NULL_SINK`/recording).
- **Telemetry**: C6 `rx_fps_x10` is a fixed 1 Hz statistics window; Android OSD shows the app-measured 1 s decoded-frame FPS plus RSSI/CH/FEC/REASM/LAT/DROP.
- **Data plane and tools**: legacy FVI2 chunks or runtime `moq <on|off|show|reset>` MoQ-Now Lite; optional open-loop broadcast (`CONFIG_VIDEO_BCAST_MULTI_RX`, `bcast`, `BSTS`/`bstats`), adaptive FEC/pacing, dynamic resolution/quality, remote `res/q/fps/fb/stop/start/sleep/sleep now/reboot/mode/chan`, signed wireless OTA (`tools/ota_push.py`), and `mega_auth` HMAC control-plane protection.
- **Linux `viewer.py` note**: it does not send viewer heartbeats. After using the Android app and closing it (C6 stays in viewer-inactive RAM state), reboot/reset the C6 before starting `viewer.py`; the Android app is the intended viewer for viewer-aware power gating. A C6 powered by the phone stays USB enumerated while the phone continues supplying power even when the app is closed.

## Still Mode (`examples/still-photo-test`)

Periodic QXGA (`2048×1536`) still JPEG transfer between S3 TX and C6 RX with ACK handshake, retry, and Linux capture via `examples/still-photo-test/receiver.py`; remote `mode`/`sleep now`/OTA commands are available from the still console.

## Build Examples (ESP-IDF v5.4.5 / v6.1.1)

Both ESP-IDF v5.4.5 and v6.1.1 are supported (v6.1.1 includes the `espnow_mega_send()` `g_wifi_global_lock` serialization workaround enabled by default).

```bash
source ~/esp/esp-idf-v6.1.1/export.sh   # or ~/esp/esp-idf-v5.4.5/export.sh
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

Measured image size (`2026-12-26`, ESP-IDF v6.1.1 + `espnow_mega_send()` WA): `1,044,336 B` (ESP32-C6) / `1,015,152 B` (ESP32-S3), ~`1.00 MB` (~`52–53%` of the `1.92 MB` / `0x1E0000` dual-OTA slot) with full wireless OTA support (`tools/ota_push.py`). Unified C6 video mode hardware verification (`2026-12-26`, after viewer gate + Q63/20 fps profile): stable `1280×720` at `20.0 FPS`, `~29 KB/frame`, `4.7–4.9 Mbps`, `PER 0%`, C6 RX `19–20 FPS`, Android decoded display `~20 FPS`; wireless OTA and mode switching verified on both ESP32-S3 and ESP32-C6.
