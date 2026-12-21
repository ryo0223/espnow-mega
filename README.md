# Zero-AP High-Throughput ESP-NOW v2.0 & Live Video (`fast_espnow` v0.0.4)

Connectionless, **100% stock-firmware** Wi-Fi P2P transport & zero-router live video streaming on **ESP32-C6 / ESP32-S3** (ESP-IDF v5.4.5).

## Key Highlights
- **No router, no SoftAP, no Wi-Fi firmware patches:** Runs on unmodified stock Espressif `esp_wifi` / `esp_now` v2.0 libraries.
- **`33.16 Mbps` avg / `45.48 Mbps` max at 1 m** and **`30.11 Mbps` avg / `36.23 Mbps` max at 5 m** (`v0.0.4` Ch 13 fixed, uncapped adaptive, `60 s`, `HW_STATS=n` — **46×–51× avg** vs default ESP-NOW v2.0's `0.65 Mbps`), plus **`224.8 KB/s` ESP-NOW OTA** (`813,472 B` in `3.53 s`, AIMD pipelined binary transfer).
- **Self-negotiating PHY & MAC layer:**
  - **Shared Core (`components/espnow_mega_core/`)** unified across `esp32-p2p-bench`, `espnow-live-video`, and `examples/still-photo-test`
  - **Multi-Pass Airtime & 802.11e/k BSS Load Channel Selection** (`2 × 120 ms/ch` across JP Ch 1/6/11/12/13, zero Ch 12/13 band-edge penalty) + **CCA-starvation-aware runtime channel retreat** (triggers on PER, RTT p50 inflation, goodput collapse, or low ok-rate)
  - **Adaptive Cauchy `RS(K, M)` FEC** (`M <= 4`, inter-block interleave depth `D = 2`) recovering up to `2*M` consecutive burst drops
  - **13-Rung LGI-First Adaptive Rate Control** (`HT20 MCS0L..7L` + `HT40 MCS4L..7S`) with learned soft cap, bidirectional goodput down-probe, 10% probe-tax accounting, dip-guard, and `HT20 MCS4L..7L -> HT40 MCS4L` shortcut
  - **Coordinated Near-Range TPC (`tx_tpc`, `CONFIG_ESPNOW_MEGA_TPC=y`)** reducing both TX and RX into `13–15 dBm` with EWMA smoothing and 12 dB hysteresis to prevent near-range saturation
  - **Gilbert-Elliott** burst-loss telemetry
- **Shared OTA, feedback & console (v0.0.4):** shared `ota_service` across bench/video/still, unlinked WAIT heartbeats, candidate 3 RETRY-regime reversible down-probe, candidate 4 RX immediate feedback on burst loss, and direct-write console replies (visible under `ESP_LOG_NONE`).
- **Zero-AP Live HD Video:** Demonstrated `1080p` MJPEG at **`23 FPS / 12.47 Mbps` over the air (`0` drops)** at desk range, and 5 m live streaming (`3.4 FPS` avg / `8.2 FPS` peak).

## Benchmark Summary

Full details, logs, and recorded artifacts are compiled in [`BENCHMARKS.md`](BENCHMARKS.md).

> **Release `v0.0.4` Benchmarks (2026-12-20):** Verified `v0.0.4` and `v0.0.3` measurements below use `CONFIG_BENCH_HW_STATS_DEBUG=n` (keep HW debug stats OFF during benchmarking as enabling them drops 5 m throughput to `1.4–1.8 Mbps`). Live video recordings are from `v0.0.1` (FEC-off).

| Test | Throughput | Speedup vs Default v2.0 |
| :--- | :--- | :--- |
| Default ESP-NOW v1.0 (`1M`, `250 B`, `q=1`) | `0.47 Mbps` | `0.7×` |
| Default ESP-NOW v2.0 (`1M`, `1,470 B`, `q=1`) | `0.65 Mbps` | `1.0×` *(baseline)* |
| SoftAP + UDP (lwIP, `HT40`) | `14.43 – 16.77 Mbps` | `22× – 26×` |
| **`fast_espnow` `v0.0.4` Unicast (1 m, Ch 13 fixed, uncapped adaptive, 60 s)** | **`33.16 Mbps` avg / `45.48 Mbps` max** *(after 15 s: `31.75 Mbps`)* | **`51.0×` avg** |
| **`fast_espnow` `v0.0.4` Unicast (5 m, Ch 13 fixed, uncapped adaptive, 60 s)** | **`30.11 Mbps` avg / `36.23 Mbps` max** *(after 15 s: `31.49 Mbps`)* | **`46.3×` avg** |
| **`fast_espnow` `v0.0.4` ESP-NOW OTA (C6 USB → S3 RX, AIMD binary)** | **`224.8 KB/s`** *(`813,472 B` in `3.53 s`)* | — |
| **`fast_espnow` `v0.0.4` Unicast (1 m, auto channel, 5 min)** | **`33.16 Mbps` avg** *(auto-selected Ch 13)* | **`51.0×` avg** |
| **`fast_espnow` `v0.0.4` Unicast (1 m, FEC early recovery, 5 min)** | **`33.00 Mbps` avg** | **`50.8×` avg** |
| **`fast_espnow` `v0.0.4` Unicast (1 m, pipeline watermarks, 5 min)** | **`32.31 Mbps` avg** *(mid-run environmental collapse; same-condition `MCS7S` `+1.33 Mbps`)* | **`49.7×` avg** |
| **`fast_espnow` `v0.0.4` Unicast (1 m, Ch 13, candidates 3+4 + chan fix, 60 s)** | **`28.42 Mbps` avg / `31.79 Mbps` max** *(after 15 s: `29.03 Mbps`, `MCS5L`, `CLEAN`; candidate 3 not triggered in clean regime)* | **`43.7×` avg** |
| **`fast_espnow` `v0.0.3` Unicast (5 m, Ch 13, capped `HT40 MCS5L`)** | **`31.72 Mbps` avg / `35.68 Mbps` max** | **`48.8×` avg / `54.9×` peak** |
| **`fast_espnow` `v0.0.3` Unicast (5 m, Ch 13, learned-cap 5 min)** | **`21.39 Mbps` avg** | **`32.9×` avg** |
| **`fast_espnow` `v0.0.3` Unicast (1 m, Ch 13, coordinated TPC)** | **`17.07 – 17.56 Mbps` avg** | **`26.3× – 27.0×` avg** |
| **`fast_espnow` `v0.0.2` Unicast (Desk, Ch 6 fixed / auto)** | **`31.05 Mbps` avg** (fixed) / **`30.91 Mbps` avg** (auto) | **`~47.6× – 47.8×` avg** |
| **`fast_espnow` `v0.0.2` Unicast (5 m Ceramic, `-66 dBm` A/B)** | **`8.27 Mbps` avg / `9.70 Mbps` peak** *(vs `v0.0.1` `1.98 / 3.03 Mbps` same-time)* | **`12.7×` avg (`4.2×` vs `v0.0.1`)** |
| **`fast_espnow` Broadcast (Desk, `HT40 MCS7 SGI`, `~5.7%` unpaced loss)** | **`39.06 – 42.64 Mbps`** *(41.85 Mbps S3 RX)* | **`60.1× – 65.6×` peak** |

### Live Video Tests (`espnow-live-video`)
- **VGA (`640×480` MJPEG, desk):** `28–30 FPS` S3 TX → `23.4 FPS` avg / `27.6 FPS` (`3.95 Mbps`) recorded locally
- **1080p (`1920×1080` MJPEG, desk):** **`23 FPS / 12.47 Mbps`** over the air (`0` drops) → `7.1 FPS` avg / `5.76 Mbps` recorded over C6 USB-Serial/JTAG
- **Dynamic-Q retest (`640×480` MJPEG, ~1 m, Ch 13):** `749 frames` in `30.2 s` (**`24.8 FPS`**, ~`3.3 Mbps`); frame-size feedback (18–28 KB target, USB budget) stabilised FPS by stepping resolution down to VGA.
- **Still photos (QXGA JPEG, ~1 m, Ch 13):** 3 photos, ~`79.6 KB` each, `51–60 ms` per photo (**`10.9–12.8 Mbps`**).
- **Flash burst recording (`CONFIG_VIDEO_FLASH_REC`, default off, removable):** `3 s` clip recorded to C6 flash — `46 frames`, **`15.1 FPS` / `2.70 Mbps`**, `640×480`. Recording reuses the inactive OTA slot, so the rollback image is overwritten (rollback lost until next OTA/USB flash); erase after dump (`tools/video_flash_dump.py`).
- **1080p (`1920×1080` MJPEG, 5 m):** `3.4 FPS` avg (`8.2 FPS / 4.84 Mbps` peak, `RSSI -41` to `-62 dBm`, wireless-link-bound)

## Project Layout
- [`components/espnow_mega_core/`](components/espnow_mega_core/) — Shared ESP-IDF component (`rate_ctrl`, `chan_select`, `fec_rs2`, `bench_fec`, `vid_pacing`, `tx_tpc`, `link_obs`, `rt_cfg`, `remote_cfg`, `idle_sleep`, `ota_proto`, `ota_mgr`, `ota_service`, `rx_fb_trig`, `hw_debug_stats`) used by bench, video, and still-photo modes.
- [`BENCHMARKS.md`](BENCHMARKS.md) — Complete compiled benchmark tables, 5 m tests, video recordings, and verification results.
- [`esp32-p2p-bench/`](esp32-p2p-bench/) — Benchmark firmware & [`fast_espnow.h`](esp32-p2p-bench/main/fast_espnow.h) / [`fast_espnow.c`](esp32-p2p-bench/main/fast_espnow.c) transport module.
- [`espnow-live-video/`](espnow-live-video/) — Zero-AP live camera TX (XIAO ESP32S3 Sense) + USB RX Bridge (XIAO ESP32C6) + [`viewer.py`](espnow-live-video/viewer.py) (web viewer & MP4 recorder).
- [`examples/still-photo-test/`](examples/still-photo-test/) — Periodic `2048×1536` (QXGA) still-photo transfer test (C6 RX sends start/stop over 5 min; S3 OV3660 TX captures every 30 s with `RS(K,2)` FEC, adaptive pacing, and rate control; [`receiver.py`](examples/still-photo-test/receiver.py) saves JPEGs & logs transfer metrics over USB-Serial/JTAG).
- [`legacy/`](legacy/) — Legacy Linux raw `AF_PACKET` C library ([`legacy/include/espnow.h`](legacy/include/espnow.h), [`legacy/src/espnow.c`](legacy/src/espnow.c), [`legacy/examples/`](legacy/examples/)), built via `make` into `libespnow.a`.
- [`partitions_ota.csv`](partitions_ota.csv) — Single canonical dual-OTA partition table shared by `esp32-p2p-bench`, `espnow-live-video`, and `examples/still-photo-test`.

## Quick Start

### 1. ESP32 Benchmark (`esp32-p2p-bench`)
```bash
source ~/esp/esp-idf-v5.4/export.sh
cd esp32-p2p-bench
idf.py set-target esp32c6   # or esp32s3
idf.py menuconfig
```
In `P2P Benchmark Configuration`:
- **Node Role:** `SoftAP (Receiver)` for RX, `STA (Transmitter)` for TX
- **Transport Mode:** `High-Rate ESP-NOW (No SoftAP)`
- **Peer RX MAC address (`CONFIG_PEER_MAC`):** Replace the placeholder (`02:00:00:00:00:01`) with your receiver board's Wi-Fi MAC address (printed on RX boot).
- **Fixed operating channel (`CONFIG_FIXED_CHANNEL`, `0..13`, default `0`):** Leave at `0` for dual-end promiscuous airtime + BSS Load IE automatic channel selection (`600 ms/node` budget), or set `1..13` (Japan TELEC 2.4 GHz, country code `JP` (`schan=1, nchan=13, max_tx_power=20 dBm`) and `19.5 dBm` TX/ACK ceiling are configured on boot) to pin the channel for reproducible A/B testing. For HT40, the secondary channel is deterministic (`Ch 1..7` -> `ABOVE (+4)`, `Ch 8..13` -> `BELOW (-4)`). Both sides still rendezvous on Ch 11 first, so mixed fixed/auto pairs negotiate cleanly (the fixed side wins; if both sides are fixed to different channels, RX wins with a warning).
- **Seeed XIAO ESP32-C6 RF switch (`CONFIG_XIAO_C6_RF_SWITCH`):** Default is **disabled (`n`)** so non-XIAO ESP32-C6 boards do not drive `GPIO3`/`GPIO14`. Enable only on Seeed XIAO ESP32-C6 when using an approved external u.FL antenna.

Then flash & monitor:
```bash
idf.py -p /dev/ttyACM0 flash monitor
```

### 2. Live Video (`espnow-live-video`)
Install host prerequisites on Linux:
```bash
pip install pyserial
# Optional (required only for --record-seconds MP4 recording):
sudo apt install ffmpeg
```
Flash **RX Bridge** onto ESP32-C6 first and note its MAC address from serial monitor:
```bash
cd espnow-live-video
idf.py set-target esp32c6
idf.py menuconfig   # ESP-NOW Live Video Config -> Device Role: RX (optional: CONFIG_FIXED_CHANNEL 1..13; enable CONFIG_XIAO_C6_RF_SWITCH only on XIAO C6 + u.FL)
idf.py -p /dev/ttyACM0 flash monitor
```
Flash **Camera TX** onto XIAO ESP32-S3 Sense:
```bash
idf.py set-target esp32s3
idf.py menuconfig   # ESP-NOW Live Video Config -> Device Role: TX, set CONFIG_PEER_MAC to C6 RX MAC
idf.py -p /dev/ttyACM1 flash monitor
```
Run the viewer on Linux:
```bash
# Default binds to loopback (http://127.0.0.1:8080):
python3 espnow-live-video/viewer.py --port /dev/ttyACM0
# Expose on LAN / Tailscale (bind all interfaces or a specific IP):
python3 espnow-live-video/viewer.py --port /dev/ttyACM0 --http-host 0.0.0.0 --http-port 8080
# Optional 10s MP4 recording (requires ffmpeg):
python3 espnow-live-video/viewer.py --port /dev/ttyACM0 --record-seconds 10 --output out.mp4
```
Key `viewer.py` flags:
- `-p` / `--port` (default `/dev/ttyACM0`): C6 RX USB-Serial/JTAG device.
- `--http-host` (default `127.0.0.1`): HTTP bind address (`0.0.0.0` for LAN access).
- `--http-port` (default `8080`): HTTP server port.
- `--snapshot <path>`: Save a single JPEG snapshot.
- `--record-seconds <sec>` / `--output <mp4>` / `--csv <path>`: Record MP4 (requires `ffmpeg`) and optional per-frame latency/FEC CSV.

#### Video TX Camera Boot Safety, OV3660 Tuning & Test Diagnostics
- **Boot-safe camera init & OTA rollback (`espnow-live-video` TX):** `rt_cfg_console`, `idle_sleep`, and `ota_service` start on Rendezvous Ch 11 **before** `esp_camera_init()`, and `ota_mgr_confirm_boot_health()` is deferred until camera init succeeds. On failure, TX retries `primary (NVS/default @20MHz)` -> `720p@20MHz fb=2` -> `VGA@10MHz fb=1`; if all fail, it triggers `ota_mgr_rollback_now()` (when pending verify) or stays in safe recovery mode on Ch 11 with serial console + OTA active.
- **OV3660 framerate & AE tuning (`XCLK = 20 MHz`, `60 MHz SYSCLK / 12 MHz PCLK`):**
  - Defaults: `res=720p`, `q=45`, `fb=6`, `fps=auto` (all NVS-overridable via local or `remote` commands).
  - `720p` (`VID_TIER_HD`): centered `1600×900` crop + ISP `1.25×` downscale -> exact `1280×720` (`HTS=1880`, `min VTS=960`, up to ~`33.2 FPS`).
  - `1080p` (`VID_TIER_FHD`): full `1920×1080` (`HTS=2172`, `min VTS=1322`, up to ~`20.9 FPS`).
  - `VGA` (`VID_TIER_VGA`): `2×2` binned `640×480` (`HTS=2300`, `min VTS=783`, up to ~`33.3 FPS`).
  - AE/AGC stay enabled, night-mode frame-rate drop is disabled (`set_aec2(0)`), and 50/60 Hz max exposure lines (`0x3A02`/`0x3A14`) are clamped to `VTS - 4`.
- **Optional test diagnostics (Kconfig, default `n`, removable):**
  - `CONFIG_VIDEO_TX_TIMING_DIAG`: measures per-frame camera capture (`cap`) and wireless TX (`tx`) times and sends `VID_MSG_DIAG` telemetry.
  - `CONFIG_VIDEO_RX_NULL_SINK`: skips USB JPEG writes on C6 RX (removing the ~5.7 Mbps USB CDC bottleneck) and emits 1-second ASCII throughput/FPS/timing summaries.


### 3. Periodic Still-Photo Transfer Test (`examples/still-photo-test`)
C6 RX sends a start signal (`STILL_MSG_START`), S3 TX (OV3660) captures and sends a `2048×1536` (QXGA) JPEG every 30 seconds using `RS(K,2)` FEC, adaptive pacing, and 9-rung rate control, and C6 RX forwards each photo over USB-Serial/JTAG and sends a stop signal (`STILL_MSG_STOP`) after 5 minutes.

Flash **RX Bridge** onto ESP32-C6 first and note its MAC address from serial monitor:
```bash
cd examples/still-photo-test
idf.py set-target esp32c6
idf.py menuconfig   # Still Photo Test Config -> Device Role: RX (enable CONFIG_XIAO_C6_RF_SWITCH only on XIAO C6 + u.FL)
idf.py -p /dev/ttyACM0 flash monitor
```
Flash **Camera TX** onto XIAO ESP32-S3 Sense:
```bash
idf.py set-target esp32s3
idf.py menuconfig   # Still Photo Test Config -> Device Role: TX, set CONFIG_PEER_MAC to C6 RX MAC
idf.py -p /dev/ttyACM1 flash monitor
```
Run the host receiver on Linux (saves `photo_000.jpg`.. and logs transfer time, size, and OK/FAIL):
```bash
python3 examples/still-photo-test/receiver.py --port /dev/ttyACM0 --out-dir ./still_out --csv ./still_log.csv
```

### 4. Linux Raw `AF_PACKET` Library
```bash
make clean && make
```
*(Note: raw `AF_PACKET` injection/capture on Linux requires root or `CAP_NET_RAW` and a Wi-Fi interface/driver supporting monitor mode.)*

### Hardware Debug Statistics (ESP32-C6 Only)

To A/B test whether 16-QAM/64-QAM PA EVM compression on small ceramic antennas limits `MCS3+` at mid-range, adjust `CONFIG_BENCH_MAX_TX_POWER_QDBM` (default `78` = `19.5 dBm`, e.g. `64` = `16.0 dBm`). For A/B isolation of the 10 Hz broadcast Control RTT probe, set `CONFIG_BENCH_RTT_PROBE=n` in `esp32-p2p-bench` (default `y`). For diagnosing 5m drop causes (collisions, EDCA retries, ACK timeouts, FCS/CRC errors, PHY aborts, RX buffer overflows), enable `CONFIG_BENCH_HW_STATS_DEBUG` or `CONFIG_VIDEO_HW_STATS_DEBUG` in `idf.py menuconfig` (**disabled by default**, debug only — disable during throughput benchmarking because per-frame Wi-Fi MAC ISR statistics hooks + 2 s blocking dumps degrade 5 m throughput to `1.4 – 1.8 Mbps` on ESP32-C6). Uses `esp_wifi_he_private.h` (`esp_wifi_get_tx_statistics`, `esp_wifi_get_rx_statistics`, `esp_test_get_rx_error_occurs`, `esp_test_get_hw_rx_statistics`) and is supported on **ESP32-C6 only** (unavailable on ESP32-S3). See [docs/PROTOCOL.md](docs/PROTOCOL.md) for wire protocol, FEC, and adaptive pacing details.

### Runtime Serial Console & Remote Config over ESP-NOW (`esp32-p2p-bench` & `espnow-live-video`)

Both `esp32-p2p-bench` and `espnow-live-video` expose a non-blocking USB-Serial-JTAG / UART console (`rt_cfg`) for NVS-backed runtime configuration and peer control over ESP-NOW (`RCFG` v1, ctrl-rate 6 Mbps unicast). Replies are written directly to USB-Serial/JTAG so they remain visible even under `ESP_LOG_NONE` on Video RX.

#### Local Console Commands
| Command | Scope | Effect | Persistence / Reboot |
| :--- | :--- | :--- | :--- |
| `chan [show\|<1..13>\|auto\|reset]` | Bench & Video | Show or pin JP channel `1..13`, enable `auto` scan, or clear override | NVS (`reboot` to apply) |
| `role [show\|tx\|rx\|reset]` | Bench only | Show or switch bench TX/RX role | NVS (`reboot` to apply) |
| `peer [show\|<MAC>\|reset]` | Bench only | Show or set peer MAC (`AA:BB:CC:DD:EE:FF`) | NVS (`reboot` to apply) |
| `vid [show\|reset]` | Video TX | Show active/next `(res, q, fb, fps)` or clear all video NVS overrides | NVS (`reboot` for res/fb) |
| `res <1080p\|720p\|vga\|reset>` | Video TX | Set camera resolution tier (`fhd`/`hd`/`480p` aliases accepted) | NVS (`reboot` to apply) |
| `q <4..63\|reset>` (`quality`) | Video TX | Set OV3660 JPEG quality (lower = higher quality) | NVS, **applied immediately** |
| `fb <1..6\|reset>` (`fb_count`) | Video TX | Set PSRAM frame buffer count (`1..6`) | NVS (`reboot` to apply) |
| `fps <5..60\|auto\|0\|reset>` | Video TX | Set OV3660 target FPS (`auto`/`0` = max for tier; clamped to tier max) | NVS, **applied immediately** |
| `sleep [show\|<10..3600>\|off\|0\|usb on\|off\|reset]` | Bench & Video TX | Configure idle deep sleep timeout & optional USB inhibit | NVS, **applied immediately** |
| `ota [status\|send\|rollback\|abort]` | Bench & Video | Inspect OTA slots, push firmware, roll back, or abort | Immediate |
| `reboot` / `help` | All | Restart MCU or print available commands | Immediate |

#### Remote Peer Commands (`remote ...`)
- **Bench (symmetric TX ↔ RX) & Video (C6 RX → S3 TX):**
  - `remote show` — query peer active/next channel, role, idle-sleep state, uptime, and (on Video TX) `res`, `q`, `fb`, `fps`, `sleep=on|off`.
  - `remote chan <1..13|auto>` — save peer channel to NVS, ACK, then reboot peer.
  - `remote role <tx|rx>` *(bench only)* — save peer bench role to NVS, ACK, then reboot peer.
  - `remote sleep <10..3600|off>` — save peer idle-sleep timeout (`0` = off) to NVS, **apply immediately**, and ACK (no reboot).
  - `remote reboot` — ACK, then reboot peer.
- **Video TX remote camera controls (C6 RX → S3 TX):**
  - `remote stop` *(aliases: `remote pause`, `remote tx stop` / `off`)* — pause S3 camera capture/TX immediately (no reboot), report `tx=stopped`, and allow `idle_sleep` to enter deep sleep after `timeout_s` if enabled while keeping `remote` / `ota` responsive.
  - `remote start` *(aliases: `remote resume`, `remote tx start` / `on`)* — resume S3 camera capture/TX immediately (no reboot), report `tx=on`.
  - `remote res <1080p|720p|vga|reset>` — save S3 resolution to NVS, ACK, then **auto-reboot** S3 to re-init camera.
  - `remote q <4..63|reset>` *(or `remote quality ...`)* — save S3 JPEG quality to NVS and **apply on next frame** (no reboot).
  - `remote fb <1..6|reset>` *(or `remote fb_count ...`)* — save S3 `fb_count` to NVS, ACK, then **auto-reboot** S3.
  - `remote fps <5..60|auto|0|reset>` — save S3 target FPS to NVS and **apply on next frame** via OV3660 VTS + AE max-exposure update (no reboot).

Example C6 RX -> S3 TX workflow (via `tools/serial_safe.py` or serial console):
```text
remote show
remote stop          # pause S3 camera capture/TX (reports tx=stopped; lets idle_sleep trigger)
remote start         # resume S3 camera capture/TX (reports tx=on)
remote res 720p      # saves to NVS & reboots S3 (~2s reconnect)
remote q 45          # immediate, no reboot
remote fps 30        # immediate VTS update, no reboot
remote sleep 60      # S3 sleeps after 60s unlinked (camera deinit before sleep)
remote sleep off     # disable S3 idle sleep during wake window or while linked
```

#### Idle Deep Sleep (`sleep <sec|off>`)

To prevent idle boards from heating up between tests, `esp32-p2p-bench` (TX & RX) and `espnow-live-video` (**TX only**; Video RX keeps sleep disabled) support NVS-persisted idle deep sleep (default **OFF**):

- `sleep <10..3600>` — enable idle deep sleep after `<sec>` seconds without a peer link (applied immediately and persisted to NVS).
- `sleep off` (or `sleep 0`) — disable idle deep sleep immediately (escape hatch).
- `sleep usb on` / `sleep usb off` — optional USB-host sleep inhibit (default **off**, so USB-connected boards such as C6 TX also duty-cycle and stay cool).
- `sleep show` / `sleep reset` — inspect current state/USB status or clear NVS overrides.
- **Wake-window duty cycle:** After initial `timeout_s` expires, the board enters deep sleep for `15 s` (on Video TX, `esp_camera_deinit()` stops the sensor and XCLK first), wakes on timer, finishes channel scan, resets the listen window (`idle_sleep_reset_window()`), and listens on Rendezvous Ch 11 for a full **`12 s` RF listen window** (**`20 s`** when a USB host is enumerated so Linux `/dev/ttyACM*` re-enumeration + host open has margin; accepting `HELLO`, `remote`, `ota`, or console input). A final `100 ms` pre-sleep check also aborts sleep if a late `HELLO`, OTA, remote-cfg, or console byte arrived. Because linked boards never sleep, the typical remote workflow is `remote sleep 60` (and optionally `sleep 60` locally), then let the link drop or sender sleep; during any subsequent wake window (`12 s` RF / `20 s` USB), `remote sleep off` disables it again without USB.
- **Safety & zero hot-path overhead:** Idle sleep is evaluated only at ~1 Hz while unlinked (never during active streaming), and is automatically inhibited while linked, during OTA/remote config, or within `60 s` of console input (`usb_inhibit` is off by default; USB enumeration alone does not prevent sleep).
- **`/dev/ttyACM*` disconnect/reappear & flashing recovery:** On USB-connected boards, entering deep sleep drops USB-Serial-JTAG (`/dev/ttyACM*` disconnects from the host for `15 s`) and re-enumerates on each timer wake (`20 s` USB listen window, emitting a 1 Hz `TX [WAIT]` / `RX [WAIT]` heartbeat). Open the port using **`tools/serial_safe.py` (`open_serial_safe`)** — which clears `termios.HUPCL` and atomically clears `TIOCM_DTR | TIOCM_RTS` in a single `ioctl(TIOCMSET)` (note: setting `ser.dtr = False; ser.rts = False` via pyserial still emits two separate USB transfers passing through `(DTR=0, RTS=1)` reset or `(DTR=1, RTS=0)` ROM download mode, leaving `/dev/ttyACM*` present with 0 bytes output). Wait for a `TX [WAIT]` / `RX [WAIT]` line, then send `sleep off\n` (or any console input to extend awake by `60 s`). For unattended USB bench hosts, optional Kconfig `CONFIG_BENCH_USB_IGNORE_DTR_RTS_RESET=y` sets the volatile `USB_SERIAL_JTAG.chip_rst.usb_uart_chip_rst_dis` register on boot to block DTR/RTS resets completely (use BOOT+RST when flashing over USB). To wake immediately or re-flash a sleeping board, press **RST** (or **BOOT** on ESP32-S3 where `GPIO0` is armed via `CONFIG_BENCH_SLEEP_WAKE_GPIO=0`), or hold **BOOT** + tap **RST** to enter ROM download mode for `idf.py flash`.

> **Security Note:** Remote config over ESP-NOW is **unauthenticated** and enforces a **source-MAC check against the receiver's configured peer MAC only** (which is spoofable at L2). It assumes a trusted bench / lab RF environment and must not be deployed on untrusted networks without cryptographic authentication.

## Regulatory Notice
This project uses only unmodified stock Espressif ESP-IDF Wi-Fi / ESP-NOW APIs and does not patch radio firmware. However, external u.FL antennas (`CONFIG_XIAO_C6_RF_SWITCH`), TX power (`esp_wifi_set_max_tx_power`), channel selection, and HT40 bandwidth must comply with your local RF regulations. In Japan (TELEC / 技適), use only certified module + antenna combinations and configure the appropriate country code via `esp_wifi_set_country()`.

## Design Notes & References
- **Wi-Fi NAN (Wi-Fi Aware):** Camps-Mur et al., *Enabling Always-On Service Discovery: Wi-Fi Neighbor Awareness Networking (NAN)*, IEEE Wireless Communications, 2015 (`DOI: 10.1109/MWC.2015.7096294`).
- **Rate Control & Telemetry Concepts:** Outer Loop Link Adaptation (OLLA), contextual-bandit rate selection (ContRA), RSSI-feedback damped TPC (802.11k-inspired), and Gilbert-Elliott two-state burst-loss telemetry.

## Changelog

### Unreleased / Private `main` (2026-12-21)
- **Remote TX Stop/Start (`remote_cfg`, `rt_cfg`, `espnow-live-video`):** Added `REMOTE_CFG_OP_SET_TX_RUN = 10` (`remote stop`/`pause`/`tx stop`, `remote start`/`resume`/`tx start`) using `bit12` (`0x1000`) of `vid_cfg_packed` (zero wire-size change); stopped TX pauses capture/RF, reports `tx=stopped`, and allows `idle_sleep` to trigger after `timeout_s`. Verified live on C6 RX → S3 TX.
- **Video RX OTA TX Memory Hooks (`ota_service`, `espnow-live-video`):** Added optional `before_tx_alloc` / `after_tx_done` hooks so C6 RX releases `s_rx_buf[1]` (`104.5 KB`) during OTA TX, fixing `BEGIN_0x101` (`ESP_ERR_NO_MEM`) and enabling wireless C6 RX → S3 TX video OTA (`893,104 B` in `5.95 s` = `146.6 KB/s`).
- **Live 720p30 Video Capture (`espnow-live-video`):** Verified `1280×720` MJPEG at **`29.5 FPS` avg / `30.3 FPS` peak**, **`4.66 Mbps`**, `4 ms` median reassembly latency, active FEC (`+0..+3`) on Ch 13 (`RSSI -51` to `-53 dBm`).
- **Video TX Boot-Safe Camera Init & Rollback (`espnow-live-video`):** Starts `rt_cfg_console`, `idle_sleep`, and `ota_service` before camera init, defers `ota_mgr_confirm_boot_health()` until camera init succeeds, adds 3-tier retry/fallback (`20 MHz` -> `720p fb=2` -> `VGA@10MHz fb=1`), and falls back to `ota_mgr_rollback_now()` or safe recovery mode on Ch 11 instead of boot-looping.
- **OV3660 Framerate & AE Tuning:** Adds `tune_ov3660_framerate()` (`XCLK=20 MHz`, `60 MHz SYSCLK`): `720p` (`1600×900` crop + ISP `1.25×` scale -> `1280×720`, ~`33.2 FPS` max), `1080p` (~`20.9 FPS` max), `VGA` (~`33.3 FPS` max), with night-mode off (`set_aec2(0)`) and 50/60 Hz max exposure clamped to `VTS - 4`.
- **Video TX Local/Remote Config & Idle Sleep (`rt_cfg`, `remote_cfg`, `espnow-live-video`):** Adds NVS-persisted `res`, `q`, `fb`, `fps`, and `sleep` commands locally on S3 TX and remotely from C6 RX (`remote <show|res|q|fb|fps|sleep|chan|reboot>`), with immediate live apply for `q`, `fps`, and `sleep`.
- **Idle Sleep Wake-Window & HELLO Race Fix (`idle_sleep`, `fast_espnow`):** Extends timer wake listen windows to `12 s` RF / `20 s` USB, resets listen window after channel scan, immediately notifies `rx_ctrl_task` on `HELLO`, and re-checks late `HELLO`/OTA/remote-cfg before entering deep sleep.
- **Test-Only Video Diagnostics (`CONFIG_VIDEO_TX_TIMING_DIAG`, `CONFIG_VIDEO_RX_NULL_SINK`, default off):** Adds Kconfig-gated `cap`/`tx` timing telemetry (`VID_MSG_DIAG`) and C6 RX Null-Sink mode to isolate USB CDC (~5.7 Mbps) from camera/RF bottlenecks.
- **Viewer `--http-host` Option (`espnow-live-video/viewer.py`):** Adds `--http-host` (default `127.0.0.1` loopback; pass `--http-host 0.0.0.0` for LAN/Tailscale access).

### v0.0.4 (2026-12-20)
- **Shared OTA Service & WAIT Heartbeats (`ota_service`):** Unified ESP-NOW OTA send/receive across bench, video, and still (OTA partitions, 4 MB flash, rollback confirmation in all three apps); unlinked video/still RX emit periodic WAIT heartbeats that stop on link-up or during OTA, preserving binary framing.
- **Video Dynamic-Q (`vid_adapt`):** Frame-size feedback with an 18–28 KB target deadband matched to the C6 USB-Serial/JTAG CDC budget; sustained excess raises JPEG Q and steps resolution down, sustained small clean frames lower Q and may step back up. Retest: `24.8 FPS` at `640×480` (~`3.3 Mbps`, 30.2 s).
- **Candidate 3 — RETRY-Regime Down-Probe (`rate_ctrl`):** After 2 consecutive `RETRY`-regime epochs, a reversible 1-rung down-probe is tried and adopted only if measured goodput holds (≥95%); otherwise it reverts with exponential cooldown charged to the probe-tax budget. Not triggered in the clean-regime bench run (`28.42 Mbps` avg, `CLEAN`).
- **Candidate 4 — RX Immediate Feedback (`rx_fb_trig`):** Burst loss above the app threshold (bench: 8 packets; video: 1 frame) wakes an immediate FEEDBACK (100 ms minimum interval) instead of waiting for the steady 500 ms epoch; bench TX escalates FEC mid-epoch.
- **Console Reply Fix (`rt_cfg`, `ota_mgr`):** Console replies (`chan`, `ota status`, `help`, …) are written directly to USB-Serial/JTAG, so they remain visible under `ESP_LOG_NONE` in video RX; normal no-command output stays silent.
- **Flash Burst Recording (`vid_flash_rec`, `CONFIG_VIDEO_FLASH_REC` default off):** Optional, removable 3 s recording to C6 flash (inactive OTA slot fallback — rollback image overwritten, erase after dump via `tools/video_flash_dump.py`). Measured: `46 frames`, `15.1 FPS`, `2.70 Mbps`, `640×480`.
- **Capfix, FEC Early Recovery & Pipeline:** TX-power-corrected soft-cap SNR comparison plus DTR/RTS-safe serial open (`tools/serial_safe.py`); bench-unicast FEC early recovery after rate downshift (`33.00 Mbps` avg, 5 min, 1 m); larger TX watermarks, async logging, and dynamic RTT-probe rate (`32.31 Mbps` avg with a mid-run environmental collapse; same-condition `MCS7S` `+1.33 Mbps`). Auto channel selection picked Ch 13 at `33.16 Mbps` avg (5 min, 1 m).
- **Fast Pipelined ESP-NOW OTA (`ota_proto`, `ota_mgr`, `tools/ota_push.py`):** Added binary serial framing (`OTB1`), `1,440 B` chunks, AIMD sliding-window pipelining (default `W=4`, ceiling `16`), 64 KB flash block pre-erase, 4 KB aligned write staging, and full-partition SHA-256 verification with dual-slot rollback (`813,472 B` in `3.53 s` = `224.8 KB/s`).
- **Runtime & Remote Config over ESP-NOW (`rt_cfg`, `remote_cfg`):** Added NVS-backed serial console commands (`chan`, `role`, `peer`, `sleep`, `ota`, `reboot`) and symmetric TX ↔ RX `remote <show|chan|role|sleep|reboot>` control packets at 6 Mbps ctrl-rate.
- **Idle Deep Sleep (`idle_sleep`):** Added NVS-persisted idle deep sleep (`sleep <10..3600|off>`) with `15 s` sleep / `6 s` RF (`15 s` USB) wake-window duty cycle, console grace window (`60 s`), and zero hot-path overhead.
- **Rung-Scoped TPC Stage 1 & Ratio-Based FEC Bypass Return (`tx_tpc`, `fec_rs2`):** Scoped Stage 1 64-QAM PA backoff to `rung >= prev_rung` (preserving full power on healthy lower 64-QAM rungs) and generalized unicast `RS(12,1) -> M=0` bypass return to `< 1%` recovery rate (`fec_recovered * 100 < ok_pkts`, `rx_drops == 0`), lifting uncapped adaptive Ch 13 throughput to `33.16 Mbps` (1 m) and `30.11 Mbps` (5 m).
- **Link Airtime Regime Telemetry (`link_obs`):** Added per-epoch airtime inflation (`air=...x`) and regime classification (`CLEAN`/`RETRY`/`CCA`/`LOSS`) to TX logs and CSV output.

### v0.0.3 (2026-12-19)
- **Shared Core Component (`components/espnow_mega_core/`):** Unified rate control, channel selection/retreat, FEC, pacing, TPC, and HW debug stats across `esp32-p2p-bench`, `espnow-live-video`, and `examples/still-photo-test`.
- **Adaptive Cauchy FEC (`M <= 4`, `D = 2`):** Extended GF(256) Cauchy `RS(K, M)` up to 4 parity packets per block with 2-block inter-block interleaving (`bench_fec`, `fec_rs2`, `still_session`) and automatic scaling between `RS(12,1) D=1` and `RS(8,4) D=2`.
- **13-Rung LGI-First Rate Ladder:** Expanded ladder to `HT20 MCS0L..MCS7L` + `HT40 MCS4L..MCS7S` with LGI indoor multipath resilience and direct `HT20 MCS4L..MCS7L -> HT40 MCS4L` recovery shortcut.
- **Learned Soft Cap, Bidirectional Down-Probe & Probe-Tax Accounting:** Added adaptive upper-rung soft cap with exponential backoff and SNR/goodput unlock, rung-agnostic bidirectional down-probing (bounded by `0.50 × nominal(down_r)` with settling cooldown), 10% amortized probe-tax budget, and steady-state `SLOW_UP` dip-guard.
- **JP Ch 12/13, Multi-Pass Scan & CCA-Starvation Retreat:** Removed artificial Ch 12/13 band-edge penalties, upgraded promiscuous airtime scan to 2 interleaved passes (`2 × 120 ms/ch`) with peak-biased blending, and extended runtime channel retreat to detect CCA starvation (RTT p50 inflation, goodput collapse, and low ok-rate) even at ~0% PER.
- **Coordinated Near-Range TPC (`tx_tpc`):** Unified TX/RX power control gated by `CONFIG_ESPNOW_MEGA_TPC` (default `y`); RX coordinates target power from EWMA-smoothed data-frame RSSI and TX adopts it in lockstep, reducing both ends into `13–15 dBm` with 12 dB hysteresis and restoring `19.5 dBm` at longer range.
- **Full RF Calibration:** Enabled full PHY RF calibration on boot across bench, video, and still `sdkconfig.defaults`.
- **Bench A/B Kconfig Controls:** Added `CONFIG_BENCH_MAX_RUNG`, `CONFIG_BENCH_FIXED_RUNG`, `CONFIG_BENCH_TX_BROADCAST`, `CONFIG_BENCH_BCAST_HIGH_WM`, `CONFIG_BENCH_BCAST_PACE_US`, `CONFIG_BENCH_RETRY_COUNTER_ZERO`, `CONFIG_BENCH_TX_MTU`, `CONFIG_BENCH_FEC_*`, `CONFIG_BENCH_CHAN_RETREAT`, and `CONFIG_BENCH_MAX_TX_POWER_QDBM`.

## License
Licensed under the Apache License 2.0. See [LICENSE](LICENSE).
