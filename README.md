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
- **VGA (`640×480` MJPEG, desk):** `28–30 FPS` S3 TX → `23.4 FPS` avg / `27.6 FPS` (`3.95 Mbps`) recorded ([`live_test.mp4`](espnow-live-video/live_test.mp4))
- **1080p (`1920×1080` MJPEG, desk):** **`23 FPS / 12.47 Mbps`** over the air (`0` drops) → `7.1 FPS` avg / `5.76 Mbps` recorded over C6 USB-Serial/JTAG ([`live_1080p.mp4`](espnow-live-video/live_1080p.mp4))
- **Dynamic-Q retest (`640×480` MJPEG, ~1 m, Ch 13):** `749 frames` in `30.2 s` (**`24.8 FPS`**, ~`3.3 Mbps`); frame-size feedback (18–28 KB target, USB budget) stabilised FPS by stepping resolution down to VGA.
- **Still photos (QXGA JPEG, ~1 m, Ch 13):** 3 photos, ~`79.6 KB` each, `51–60 ms` per photo (**`10.9–12.8 Mbps`**).
- **Flash burst recording (`CONFIG_VIDEO_FLASH_REC`, default off, removable):** `3 s` clip recorded to C6 flash — `46 frames`, **`15.1 FPS` / `2.70 Mbps`**, `640×480`. Recording reuses the inactive OTA slot, so the rollback image is overwritten (rollback lost until next OTA/USB flash); erase after dump (`tools/video_flash_dump.py`).
- **1080p (`1920×1080` MJPEG, 5 m):** `3.4 FPS` avg (`8.2 FPS / 4.84 Mbps` peak, `RSSI -41` to `-62 dBm`, wireless-link-bound) ([`live_5m.mp4`](espnow-live-video/live_5m.mp4), [`live_5m.jpg`](espnow-live-video/live_5m.jpg))

## Project Layout
- [`components/espnow_mega_core/`](components/espnow_mega_core/) — Shared ESP-IDF component (`rate_ctrl`, `chan_select`, `fec_rs2`, `bench_fec`, `vid_pacing`, `tx_tpc`, `link_obs`, `rt_cfg`, `remote_cfg`, `idle_sleep`, `ota_proto`, `ota_mgr`, `ota_service`, `rx_fb_trig`, `hw_debug_stats`) used by bench, video, and still-photo modes.
- [`BENCHMARKS.md`](BENCHMARKS.md) — Complete compiled benchmark tables, 5 m tests, video recordings, and verification results.
- [`esp32-p2p-bench/`](esp32-p2p-bench/) — Benchmark firmware & [`fast_espnow.h`](esp32-p2p-bench/main/fast_espnow.h) / [`fast_espnow.c`](esp32-p2p-bench/main/fast_espnow.c) transport module.
- [`espnow-live-video/`](espnow-live-video/) — Zero-AP live camera TX (XIAO ESP32S3 Sense) + USB RX Bridge (XIAO ESP32C6) + [`viewer.py`](espnow-live-video/viewer.py) (web viewer & MP4 recorder).
- [`examples/still-photo-test/`](examples/still-photo-test/) — Periodic `2048×1536` (QXGA) still-photo transfer test (C6 RX sends start/stop over 5 min; S3 OV3660 TX captures every 30 s with `RS(K,2)` FEC, adaptive pacing, and rate control; [`receiver.py`](examples/still-photo-test/receiver.py) saves JPEGs & logs transfer metrics over USB-Serial/JTAG).
- [`include/espnow.h`](include/espnow.h) & [`src/espnow.c`](src/espnow.c) — Linux raw `AF_PACKET` C library supporting ESP-NOW v1.0 (`250 B`) and v2.0 (`1,470 B` multi-IE) frames (built via `make` into `libespnow.a`).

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
python3 espnow-live-video/viewer.py --port /dev/ttyACM0
# Optional 10s MP4 recording (requires ffmpeg):
python3 espnow-live-video/viewer.py --port /dev/ttyACM0 --record-seconds 10 --output out.mp4
```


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

### Runtime Serial Console & Remote Config over ESP-NOW (`esp32-p2p-bench`)

Both bench TX and RX nodes expose a non-blocking USB-Serial-JTAG / UART console (`rt_cfg`) for NVS-backed runtime configuration and peer control over ESP-NOW (`RCFG` v1, ctrl-rate 6 Mbps unicast):

- **Local commands:** `chan <1..13|auto|reset>`, `role <tx|rx|reset>`, `peer <AA:BB:CC:DD:EE:FF|reset>`, `sleep <10..3600|off|usb on|off|reset|show>`, `ota [status|send|rollback|abort]`, `reboot`, `help`
- **Remote peer commands (TX -> RX and RX -> TX):**
  - `remote show` — query peer active/next channel, role, idle-sleep timeout, configured peer MAC, and uptime
  - `remote chan <1..13|auto>` — save peer channel to NVS, ACK, then reboot peer
  - `remote role <tx|rx>` — save peer bench role to NVS, ACK, then reboot peer
  - `remote sleep <10..3600|off>` — save peer idle-sleep timeout (`0` = off) to NVS, apply immediately, and ACK (no reboot needed)
  - `remote reboot` — ACK, then reboot peer

#### Idle Deep Sleep (`sleep <sec|off>`)

To prevent idle boards from heating up between tests, `esp32-p2p-bench` supports NVS-persisted idle deep sleep (default **OFF**):

- `sleep <10..3600>` — enable idle deep sleep after `<sec>` seconds without a peer link (applied immediately and persisted to NVS).
- `sleep off` (or `sleep 0`) — disable idle deep sleep immediately (escape hatch).
- `sleep usb on` / `sleep usb off` — optional USB-host sleep inhibit (default **off**, so USB-connected boards such as C6 TX also duty-cycle and stay cool).
- `sleep show` / `sleep reset` — inspect current state/USB status or clear NVS overrides.
- **Wake-window duty cycle:** After initial `timeout_s` expires, the board enters deep sleep for `15 s`, wakes on timer for a `6 s` listen window (`15 s` when a USB host is enumerated so Linux `/dev/ttyACM*` re-enumeration + host open has margin; accepting `HELLO`, `remote`, `ota`, or console input), stays awake if any activity occurs, or sleeps again. Because linked boards never sleep, the typical remote workflow is `remote sleep 60` (and optionally `sleep 60` locally), then let the link drop or sender sleep; during any subsequent wake window (`6 s` RF / `15 s` USB), `remote sleep off` disables it again without USB.
- **Safety & zero hot-path overhead:** Idle sleep is evaluated only at ~1 Hz while unlinked (never during active streaming), and is automatically inhibited while linked, during OTA/remote config, or within `60 s` of console input (`usb_inhibit` is off by default; USB enumeration alone does not prevent sleep).
- **`/dev/ttyACM*` disconnect/reappear & flashing recovery:** On USB-connected boards, entering deep sleep drops USB-Serial-JTAG (`/dev/ttyACM*` disconnects from the host for `15 s`) and re-enumerates on each timer wake (`15 s` USB listen window, emitting a 1 Hz `TX [WAIT]` / `RX [WAIT]` heartbeat). Open the port using **`tools/serial_safe.py` (`open_serial_safe`)** — which clears `termios.HUPCL` and atomically clears `TIOCM_DTR | TIOCM_RTS` in a single `ioctl(TIOCMSET)` (note: setting `ser.dtr = False; ser.rts = False` via pyserial still emits two separate USB transfers passing through `(DTR=0, RTS=1)` reset or `(DTR=1, RTS=0)` ROM download mode, leaving `/dev/ttyACM*` present with 0 bytes output). Wait for a `TX [WAIT]` / `RX [WAIT]` line, then send `sleep off\n` (or any console input to extend awake by `60 s`). For unattended USB bench hosts, optional Kconfig `CONFIG_BENCH_USB_IGNORE_DTR_RTS_RESET=y` sets the volatile `USB_SERIAL_JTAG.chip_rst.usb_uart_chip_rst_dis` register on boot to block DTR/RTS resets completely (use BOOT+RST when flashing over USB). To wake immediately or re-flash a sleeping board, press **RST** (or **BOOT** on ESP32-S3 where `GPIO0` is armed via `CONFIG_BENCH_SLEEP_WAKE_GPIO=0`), or hold **BOOT** + tap **RST** to enter ROM download mode for `idf.py flash`.

> **Security Note:** Remote config over ESP-NOW is **unauthenticated** and enforces a **source-MAC check against the receiver's configured peer MAC only** (which is spoofable at L2). It assumes a trusted bench / lab RF environment and must not be deployed on untrusted networks without cryptographic authentication.

## Regulatory Notice
This project uses only unmodified stock Espressif ESP-IDF Wi-Fi / ESP-NOW APIs and does not patch radio firmware. However, external u.FL antennas (`CONFIG_XIAO_C6_RF_SWITCH`), TX power (`esp_wifi_set_max_tx_power`), channel selection, and HT40 bandwidth must comply with your local RF regulations. In Japan (TELEC / 技適), use only certified module + antenna combinations and configure the appropriate country code via `esp_wifi_set_country()`.

## Design Notes & References
- **Wi-Fi NAN (Wi-Fi Aware):** Camps-Mur et al., *Enabling Always-On Service Discovery: Wi-Fi Neighbor Awareness Networking (NAN)*, IEEE Wireless Communications, 2015 (`DOI: 10.1109/MWC.2015.7096294`).
- **Rate Control & Telemetry Concepts:** Outer Loop Link Adaptation (OLLA), contextual-bandit rate selection (ContRA), RSSI-feedback damped TPC (802.11k-inspired), and Gilbert-Elliott two-state burst-loss telemetry.

## Changelog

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
