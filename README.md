# espnow-mega

High-throughput, connectionless **ESP-NOW v2.0** transport and **zero-AP live HD video** on unmodified stock **ESP-IDF v5.4** firmware (**ESP32-C6 / ESP32-S3**).

No Wi-Fi router. No SoftAP. No lwIP overhead. No patched radio blobs.

![Zero-AP 720p30 ESP-NOW Livestream](assets/livestream-zero-ap.jpg)
*Live `1280×720` MJPEG stream from XIAO ESP32-S3 Sense → XIAO ESP32-C6 over direct ESP-NOW v2.0 with no router or AP: **`29.9 FPS | 5.12 Mbps | Ch 13 | RSSI -43 dBm | FEC +0 | reasm p95 16 ms | rel_lat p50/95/99 18/28/33 ms`**.*

---

## Why espnow-mega?

Default ESP-NOW is convenient, but slow (`~0.65 Mbps` even on v2.0) and fragile in crowded 2.4 GHz rooms. Standard SoftAP + UDP gets faster (`14–17 Mbps`), but adds AP association, DHCP, lwIP, and higher latency.

**espnow-mega** bridges that gap on **100% stock `esp_wifi` / `esp_now` v2.0**:

- **`74.2×` faster than default ESP-NOW v2.0** — **`48.23 Mbps` avg / `49.90 Mbps` max** at 1 m (`60 s`, `Ch 13` Unicast, `C6 TX → S3 RX`, ESP-IDF v5.4.5 and v6.1.1), **`33.24 Mbps` 5-min avg** (`S3 TX → C6 RX`, `mega_auth` + TPC; up to `45.48 Mbps` peak in 60 s runs, `39.06–42.64 Mbps` broadcast) and **`30.11 Mbps` avg / `36.23 Mbps` peak** at 5 m (`60 s`).
- **True zero-AP live HD video** — `1280×720` MJPEG at **`29.9 FPS / 5.12 Mbps`** directly to a USB-C receiver (`1080p` demonstrated at **`23 FPS / 12.47 Mbps` over the air with `0` drops** at desk range).
- **Self-tuning wireless link** — automatic airtime + BSS Load channel selection, runtime channel retreat on interference/CCA starvation, 13-rung `HT20`/`HT40` rate adaptation, coordinated near-range transmit power control (TPC), and SIMD-accelerated Cauchy `RS(K, M)` FEC with 2-block burst interleaving.
- **SIMD-accelerated `GF(2^8)` FEC (`mega_vec`)** — ESP32-S3 PIE 128-bit SIMD assembly backend (`ee.xorq` + parallel `xtime` bit-slice + 2-way simultaneous scan) and portable nibble-LUT `c_opt` backend for ESP32-C6/host, delivering up to **49.0×** (`RS(12,1)`) / **9.1×** (`RS(10,2)`) / **5.2×** (`RS(8,4)`) FEC speedup on ESP32-S3 and up to **5.0×** on ESP32-C6, with built-in `SIMD_AB` CPU/temperature/FEC telemetry.
- **MoQ-Now Lite (`moq_now`)** — IP-less, Media-over-QUIC-inspired Track/Group/Object/Priority/TTL transport core over 1,470 B ESP-NOW broadcast frames with a Track 0 Catalog carousel, 0-RTT late join (`KEY_OBJ` sync), per-packet priority preemption, and `fec_rs2` + `vid_pacing` reuse.
- **Open-loop multi-receiver broadcast** — one camera TX feeds N passive RX over broadcast `FVI2` chunks + a 1 Hz `BCST` beacon (group/stream filtering, optional HMAC-signed v2, ESP32-C3 HT20 RX support, zero RF TX on passive receivers), with an optional single leader RX closing the feedback loop for adaptive FEC/pacing (`bcast_adapt`).
- **Linux macro-diversity RX ([`tools/pi-rx/`](tools/pi-rx/))** — fragment-level aggregator merges chunks from 2–8 RX nodes before RS decode, with VRRP-style warm-`VICE` election (`DIV1` / `DIV_HB` v2) and zero extra RF airtime.
- **Fast, signed wireless OTA** — update remote battery/headless nodes over ESP-NOW at **`285–306 KB/s`** (`~2.7 s` for an `832 KB` image) with dual-slot rollback, SHA-256 verification, and 64 KB block-skip pre-erase.
- **Authenticated control plane** — optional pure-C **HMAC-SHA256 + 64-entry anti-replay window** (`mega_auth`) protects `remote_cfg` and `ota_proto` control frames with near-zero overhead.
- **Reusable ESP-IDF component** — the core algorithms live in [`components/espnow_mega_core`](components/espnow_mega_core/), published on the **ESP-IDF Component Registry** as [`ryo0223/espnow_mega_core`](https://components.espressif.com/components/ryo0223/espnow_mega_core/versions/0.2.0), and host-unit-tested with ASan/UBSan.

```text
Zero-AP Live Video
┌──────────────────────┐   ESP-NOW v2.0 (no AP)    ┌──────────────────────┐   USB-Serial/JTAG   ┌──────────────────────┐
│  XIAO ESP32-S3 Sense │ ────────────────────────► │   XIAO ESP32-C6 RX   │ ──────────────────► │  Linux / viewer.py   │
│  OV3660 720p30 MJPEG │ ◄──────────────────────── │  Bridge + Console    │                     │  Web UI / MP4 record │
└──────────────────────┘   Feedback / Remote / OTA └──────────────────────┘                     └──────────────────────┘
```

## ESP-IDF Version Support

- **ESP-IDF v6.1.1 S3 TX → C6 RX (verified at full 720p30):** with the `g_wifi_global_lock` workaround (`espnow_mega_send()`, `CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA`, default `y`, which serializes every `esp_now_send()` call with the recursive `g_wifi_global_lock` mutex), full `high_wm=20`, Dynamic TX 64: **787 s** continuous TX uptime (**22,970 frames / 380,441 chunks**, 0 disconnects, 0 stalls), including a **125 s** end-to-end captured soak (**3,711 / 3,711** valid 1280×720 JPEGs, **29.74 FPS** steady, **5.90 Mbps** steady, max `tx_ts_ms` gap 67 ms).
- **ESP-IDF v6.1.1 both ends (`S3 TX → C6 RX`, `2026-12-26`, `espnow_mega_send()` ON):** **65 s** capture at **`29.84 FPS`** steady (min `28` / max `30`), **`5.40 Mbps`** steady, **`1,936 / 1,936`** valid `1280×720` JPEGs (`Ch 12`, `RSSI -40.9 dBm`), `rx_reasm_ms` **p50 `4.0 ms` / p95 `7.0 ms`**, `10/10` lost chunks recovered by FEC, **0** disconnects / **0** stalls >1 s, automatic USB recovery in `0.124 s` after `72 s` closed-port streaming.
- **ESP-IDF v5.4.5 S3 TX → v5.4.5 C6 RX:** **62.0 s** continuous 1280×720 soak (**1,549** valid JPEGs, **24.8 FPS / 5.46 Mbps** steady, max 5.76 Mbps, 0 stalls).
- **Root cause:** `libnet80211.a`'s `ieee80211_post_hmac_tx()` inserts into `s_tx_cacheq` without holding `g_wifi_global_lock` (confirmed via `objdump -dr` in both ESP-IDF v5.4.5 and v6.1.1), producing the dual-core ESP32-S3 permanent TX callback freeze with Octal 80 MHz PSRAM on v6.1.1 (Wi-Fi firmware `5bb751d`). See [`espressif/esp-idf#19783`](https://github.com/espressif/esp-idf/issues/19783) and [`#19405`](https://github.com/espressif/esp-idf/issues/19405), plus [`examples/espnow-video-repro/README.md`](examples/espnow-video-repro/README.md) for the minimal reproducer and Stage A/B/C matrix, and [`docs/espressif-idf611-s3-espnow-tx-freeze-issue.md`](docs/espressif-idf611-s3-espnow-tx-freeze-issue.md) for the drafted upstream Espressif bug report.

---

## Performance Snapshot

Full methodology, historical baselines, SIMD FEC microbenchmarks, and 5-minute runs are in [`BENCHMARKS.md`](BENCHMARKS.md).

| Test | Throughput | Speedup vs Default v2.0 |
| :--- | :--- | :--- |
| Default ESP-NOW v1.0 (`1M`, `250 B`, `q=1`) | `0.47 Mbps` | `0.7×` |
| Default ESP-NOW v2.0 (`1M`, `1,470 B`, `q=1`) | `0.65 Mbps` | `1.0×` *(baseline)* |
| SoftAP + UDP (lwIP, `HT40`) | `14.43 – 16.77 Mbps` | `22× – 26×` |
| **espnow-mega Unicast (1 m, 60 s, `Ch 13`, `C6 TX → S3 RX`, ESP-IDF v5.4.5 & v6.1.1, `2026-12-25`)** | **`48.23 Mbps` avg / `49.90 Mbps` max** *(`PER 0.0004%`)* | **`74.2×` avg** |
| **espnow-mega Unicast (1 m, 65 s, `Ch 13`, `S3 TX → C6 RX`, ESP-IDF v6.1.1 + `espnow_mega_send()`, `2026-12-26`)** | **`43.18 Mbps` avg / `44.51 Mbps` max** *(`3,702 pkt/s`, `drops=0`, `fec_recov=0`)* | **`66.4×` avg** |
| **espnow-mega Unicast (1 m, 5 min, `S3 TX → C6 RX`, `mega_auth` + TPC, `2026-12-21`)** | **`33.24 Mbps` avg / `37.24 Mbps` max** *(`0` `fec_recov`)* | **`51.1×` avg** |
| **espnow-mega Unicast (1 m, 60 s, `C6 TX → S3 RX`, `v0.0.4`)** | **`33.16 Mbps` avg / `45.48 Mbps` max** | **`51.0×` avg / `70.0×` peak** |
| **espnow-mega Unicast (5 m, 60 s, `C6 TX → S3 RX`, `v0.0.4`)** | **`30.11 Mbps` avg / `36.23 Mbps` max** | **`46.3×` avg** |
| **espnow-mega Unicast (5 m, 5 min, `S3 TX → C6 RX`, `mega_auth`, `2026-12-21`)** | **`25.48 Mbps` avg / `29.56 Mbps` max** | **`39.2×` avg** |
| **espnow-mega Broadcast (Desk, `HT40 MCS7 SGI`)** | **`39.06 – 42.64 Mbps`** *(~5.7% unpaced loss)* | **`60.1× – 65.6×` peak** |
| **Wireless OTA (C6 → S3, warm slot, `win=12`, `2026-12-21`)** | **`306.2 KB/s` e2e** (`2.65 s`, `364.9 KB/s` data, `rtx=0`) | — |
| **Wireless OTA (signed `mega_auth`, `required=yes`, `2026-12-21`)** | **`285.4 – 298.8 KB/s`** (`2.72–2.85 s`, `rtx=0`) | — |
| **Unified `v0.1.0` Still Photo (`187.9 KB`, `HT40 MCS7L`, PER `0%`)** | **`19.00 Mbps`** (`81 ms`/photo) | — |
| **SIMD FEC Encode `RS(12,1)` / `RS(10,2)` / `RS(8,4)` (ESP32-S3 PIE, `1,446 B`)** | **`2,791.9` / `364.7` / `131.0 Mbps`** | **`49.0×` / `9.1×` / `5.2×`** *(vs pre-SIMD)* |
| **SIMD FEC Encode `RS(12,1)` / `RS(10,2)` / `RS(8,4)` (ESP32-C6 `c_opt`, `1,446 B`)** | **`769.9` / `108.5` / `53.1 Mbps`** | **`5.0×` / `1.7×` / `1.8×`** *(vs pre-SIMD)* |

*Throughput rows above are historical `v0.0.4` / `2026-12-21` measurements plus the `2026-12-25` Ch 13 Unicast ESP-IDF v5.4.5 vs v6.1.1 A/B (`C6 TX → S3 RX`) and the `2026-12-26` both-direction Ch 13 Unicast runs with ESP-IDF v6.1.1 + `espnow_mega_send()` (`S3 TX → C6 RX` **`43.18 Mbps` avg / `44.51 Mbps` max**, `drops=0`; `C6 TX → S3 RX` **`40.84 Mbps` avg / `43.77 Mbps` max**, `PER 0.002%`); `v0.0.5` changed rate-control/TPC/OTA behavior and `v0.1.0` added the unified firmware. Unified `v0.1.0` hardware verification (`2026-12-23`) covered wireless OTA, all local/remote mode switches, 720p video at ~`30 FPS`, and the still-photo row above (`19.00 Mbps`, PER `0%`, RSSI `-61 dBm`, `HT40 MCS7L`). SIMD FEC rows are `2026-12-24` microbenchmarks (`examples/simd-step0-bench`, `1,446 B` chunks, SRAM).*

### Live Video & Still Photo
- **Both-ends ESP-IDF v6.1.1 720p30 (`1280×720` MJPEG, `2026-12-26`, `S3 TX → C6 RX`, `espnow_mega_send()` ON, 65 s):** **`29.84 FPS`** steady (min `28` / max `30`), **`5.40 Mbps`** steady, **`1,936 / 1,936`** valid JPEGs, `Ch 12`, `RSSI -40.9 dBm`, `rx_reasm_ms` **p50 `4.0 ms` / p95 `7.0 ms`**, `10/10` lost chunks recovered by FEC, 0 disconnects / 0 stalls >1 s, automatic USB recovery in `0.124 s` after 72 s closed-port streaming.
- **720p30 Live Stream (`1280×720` MJPEG, Ch 13):** **`29.9 FPS / 5.12 Mbps`**, `FEC +0`, `reasm p95 = 16 ms` (photo above).
- **1080p Desk (`1920×1080` MJPEG):** **`30.0 FPS / ~12–13.5 Mbps`** over the air (`0` drops, null-sink high-rate; `RSSI -60 dBm`), **`720p60`** **`59.8–60.0 FPS / 20–22 Mbps`** (`0` drops); host recording via C6 USB-Serial/JTAG remains bounded by the ~`5.7 Mbps` CDC ceiling.
- **Unified `v0.1.0` mode switching (`2026-12-23`):** one ~`941 KB` image; all `mode bench|video|still|reset` and `remote mode ...` switches verified, 720p video at ~`30 FPS`, wireless OTA verified.
- **Still Photo (`2048×1536` QXGA JPEG):** `v0.0.4` baseline (`~1 m`) `~79.6 KB` per photo in `51–60 ms` (`10.9–12.8 Mbps`); **unified `v0.1.0` hardware-verified (`2026-12-23`):** **`187.9 KB` in `81 ms` (`19.00 Mbps`, PER `0%`, RSSI `-61 dBm`, `HT40 MCS7L`)**.

---

## Use `espnow_mega_core` in Your Own Project

Published on the ESP-IDF Component Registry (`ESP-IDF >= 5.4`, hardware-verified on `esp32s3` and `esp32c6`):

```sh
idf.py add-dependency "ryo0223/espnow_mega_core^0.2.0"
```

See [`components/espnow_mega_core/README.md`](components/espnow_mega_core/README.md) for the module list, Kconfig options, and integration notes.

---

## Repository Layout

| Path | Description |
| :--- | :--- |
| [`components/espnow_mega_core/`](components/espnow_mega_core/) | Reusable ESP-IDF component (`include/` + `src/`): rate control, channel selection, SIMD-accelerated Cauchy RS FEC (`mega_vec`, `fec_rs2`), `moq_now` (MoQ-Now Lite), `simd_ab_metrics`, TPC, `mega_auth`, OTA, runtime console, idle sleep |
| [`esp32-p2p-bench/`](esp32-p2p-bench/) | P2P throughput, latency, and OTA benchmark firmware |
| [`espnow-live-video/`](espnow-live-video/) | Zero-AP camera TX (XIAO ESP32-S3 Sense) + USB RX bridge (XIAO ESP32-C6) + [`viewer.py`](espnow-live-video/viewer.py); open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX`, ESP32-C3 HT20 RX via `sdkconfig.defaults.esp32c3`) |
| [`tools/pi-rx/`](tools/pi-rx/) | Linux fragment-level macro-diversity RX aggregator (`DIV1` UDP) + VRRP/Warm-`VICE` election (`DIV_HB` v2), UDP forwarder, C/Python host tests ([README](tools/pi-rx/README.md)) |
| [`examples/still-photo-test/`](examples/still-photo-test/) | Periodic `2048×1536` (QXGA) still-photo transfer demo + [`receiver.py`](examples/still-photo-test/receiver.py) |
| [`examples/simd-step0-bench/`](examples/simd-step0-bench/) | Standalone FEC `RS(K, M)` & crypto microbenchmark firmware for ESP32-S3 PIE vs `c_opt` A/B profiling |
| [`examples/espnow-video-repro/`](examples/espnow-video-repro/) | Minimal zero-camera ESP-NOW TX completion stall reproducer + ESP-IDF v5.4.5 vs v6.1.1 Stage A/B/C A/B evidence |
| [`espnow-mega-unified/`](espnow-mega-unified/) | Bench + live-video + still-photo in one firmware, NVS-persisted mode switching (`mode bench\|video\|still`, `remote mode ...`) |
| [`android/`](android/) | Standalone Android USB-OTG viewer app for the ESP32-C6 video bridge (no ESP firmware; see [android/README.md](android/README.md)) |
| [`docs/PROTOCOL.md`](docs/PROTOCOL.md) | Wire formats (`FNOW`, `FDAT`, `FVI2`, `RCFG`, `OTA1`, `MQ`/`MCAT`), FEC, rate control, remote config, and telemetry specification |
| [`docs/espressif-idf611-s3-espnow-tx-freeze-issue.md`](docs/espressif-idf611-s3-espnow-tx-freeze-issue.md) | Upstream bug-report draft for the ESP-IDF v6.1.1 ESP32-S3 ESP-NOW TX completion deadlock |
| [`BENCHMARKS.md`](BENCHMARKS.md) | Full verified benchmark tables, SIMD FEC microbenchmarks, and historical progression |
| [`CHANGELOG.md`](CHANGELOG.md) | Detailed release and unreleased change history |
| [`tools/`](tools/) | `ota_push.py` (pipelined binary wireless OTA), `serial_safe.py` (DTR/RTS-safe open), `video_flash_dump.py` |
| [`tests/`](tests/) | Pure-C host unit tests (`make test && make test-san`, including `test_moq_now.c`) and Python tests |
| [`legacy/`](legacy/) | Legacy Linux raw `AF_PACKET` C library (`libespnow.a`) |
| [`partitions_ota.csv`](partitions_ota.csv) | Shared 4 MB dual-OTA partition table |

---

## Quick Start

### 1. Throughput & OTA Benchmark (`esp32-p2p-bench`)
```sh
source ~/esp/esp-idf-v5.4/export.sh
cd esp32-p2p-bench
idf.py set-target esp32c6   # or esp32s3
idf.py menuconfig           # Set role, peer MAC, optional FIXED_CHANNEL (0=auto, 1..13), XIAO_C6_RF_SWITCH
idf.py -p /dev/ttyACM0 flash monitor
```

### 2. Zero-AP Live Video (`espnow-live-video`)
```sh
pip install pyserial        # ffmpeg optional (only for --record-seconds MP4 recording)
```
1. Flash **RX Bridge** (`esp32c6`, `Device Role: RX`) and note its MAC address on boot.
2. Flash **Camera TX** (`esp32s3`, `Device Role: TX`, set `CONFIG_PEER_MAC` to the C6 RX MAC).
3. Start the viewer:
```sh
# Localhost only (http://127.0.0.1:8080):
python3 espnow-live-video/viewer.py --port /dev/ttyACM0

# Accessible from LAN / Tailscale:
python3 espnow-live-video/viewer.py --port /dev/ttyACM0 --http-host 0.0.0.0 --http-port 8080
```

**Android USB viewer (optional, separate APK):** connect the C6 receiver to an Android phone with USB OTG and install the standalone app (`android/README.md`). It displays the same C6 USB JPEG stream in portrait and sends `viewer on/off` heartbeats over USB bulk OUT so the C6 only ACKs/FEEDBACKs the selected camera while the app is foreground. The APK is independent of the ESP32 unified firmware.

**Open-loop multi-receiver broadcast (1 TX → N passive RX):** build TX/RX with `CONFIG_VIDEO_BCAST_MULTI_RX=y` (TX `CONFIG_VIDEO_BCAST_GROUP_ID` / `STREAM_ID`, optional `CONFIG_VIDEO_BCAST_ADAPT_LEADER=y`; at most one RX with `CONFIG_VIDEO_BCAST_LEADER_FB=y`; `CONFIG_VIDEO_BCAST_FORCE_HT20=y` when an HT20-only ESP32-C3 RX joins). That build also compiles the unicast 1:1 path: `bcast show` reports active/next/default mode, and `bcast off` / `bcast on` / `bcast reset` persist to NVS (`mega_cfg/vid_bcast`) and auto-reboot to switch without reflashing. Wireless OTA and RX `remote ...` commands stay unicast ESP-NOW in both modes (RX resolves the TX MAC from `BCST`/`FVI2` learning or bonded `last_peer` and uses the active broadcast channel; TX remote-config worker starts unconditionally and validates/learns the RX peer); the selected `vid_bcast` mode survives OTA/remote reboots. Switch both TX and RX to the same mode before remote OTA. Passive receivers transmit zero RF and can run headless with `CONFIG_VIDEO_RX_NULL_SINK=y`; dump stats via the `bstats [show|hist|nvs|clear]` console command. For 2–8 RX macro-diversity aggregation + election, see [`tools/pi-rx/README.md`](tools/pi-rx/README.md).

### 3. Wireless OTA Procedure (`tools/ota_push.py` & `ota send`)

**Prerequisites:**
- Both nodes must be flashed with the shared 4 MB dual-OTA table (`partitions_ota.csv`, configured by default in `sdkconfig.defaults`).
- Both nodes must be linked on the active data channel, or both listening on Rendezvous Ch 11.
- Close `viewer.py`, `receiver.py`, or any serial monitor holding `/dev/ttyACM*` before running `ota_push.py`.
- If `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` is set with `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED=y` (default), both nodes must share the exact same 64-hex-char PSK.

**Cross-chip / cross-app push (host USB → local board → remote peer via `tools/ota_push.py`):**
```sh
# Example: push an ESP32-S3 video TX image via a USB-connected ESP32-C6 bridge
python3 tools/ota_push.py /dev/ttyACM0 espnow-live-video/build/espnow-live-video.bin
```
`tools/ota_push.py` flags:
- `--baud <rate>` (default `115200`): serial baud rate.
- `--window <1..16>` (default `12`, max `16`): max pipelined chunks in flight over binary `OTB1` framing (`ota bpush`; AIMD starts at `min(8, window)` in `ota_proto` and grows/shrinks dynamically).
- `--chip-id <int>`: override target chip ID (default: auto-read from `.bin` header bytes `12..13`, e.g. `0x0009` ESP32-S3, `0x000D` ESP32-C6).
- `--legacy-b64`: fall back to legacy stop-and-wait base64 text-console framing (`ota push` / `chunk` / `commit`, 1,024 B chunks).
- `-v` / `--verbose`: print device logs during transfer.

**Same-chip push (`ota send`):** Typing `ota send` on the local serial console streams the local node's own running partition directly to a same-chip peer (no host `.bin` needed); use `tools/ota_push.py` whenever updating a different chip or app (e.g. C6 → S3, or bench → video).

**Boot-health confirmation, rollback & cold vs. warm pre-erase:**
- On reboot into a newly written OTA slot (`ESP_OTA_IMG_PENDING_VERIFY`), each app calls `ota_mgr_confirm_boot_health()` only after initialization passes (`esp_camera_init()` on Video TX; Wi-Fi/ESP-NOW init on Bench/Still/Video RX). If initialization fails or crashes before confirmation, the bootloader rolls back automatically (or manually via `ota rollback` / `ota_mgr_rollback_now()`).
- Once confirmed, `ota_mgr_confirm_boot_health()` runs a one-time smart 64 KB block-skip pre-erase of the first 1 MB of the superseded inactive slot (skipped automatically if flash encryption is enabled or if `ota_mgr_set_preerase_enabled(false)` is called, as when `CONFIG_VIDEO_FLASH_REC=y` is enabled).
- **Cold vs. warm timing:** The first push to an un-erased slot spends ~`2.4 s` erasing during `OTA_BEGIN` (`~160–170 KB/s` e2e); subsequent pushes to a pre-erased slot skip `0xFF` blocks (`OTA_BEGIN ~0.16 s`), reaching **`285–306 KB/s` e2e**.
- **Saturated-queue handshake (`v0.0.5`):** `OTA_BEGIN` retries every `600 ms` within a `15 s` wall-clock budget with a pre-erase progress ACK and `6 Mbps` fallback only after `5` unanswered attempts; `OTA_COMMIT` retries every `1 s` within `12.5 s`, and the negotiated peer data rate is restored afterwards. Wire details in [`docs/PROTOCOL.md` §9.3](docs/PROTOCOL.md).

### 4. Unified Bench + Video + Still Firmware (`espnow-mega-unified`)
One image carries all three apps (`bench`, `video`, `still`) with NVS-persisted mode switching — no reflash per mode:
```sh
source ~/esp/esp-idf-v5.4/export.sh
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
The compile default is `bench` (`CONFIG_UNIFIED_DEFAULT_MODE_BENCH=y` in `sdkconfig.defaults`). Switch modes at runtime from the console (state lives in NVS `mega_cfg/app_mode`):
```sh
mode show              # active mode | next-boot NVS mode | compile default
mode video             # save to NVS and auto-reboot when switching from the active mode
remote mode still      # switch the linked peer over ESP-NOW and reboot it (unified peer required)
mode reset             # clear NVS override; reboot if the compile default differs
```
The unified image is ~`1.00 MB` (measured `2026-12-26`, ESP-IDF v6.1.1 + `espnow_mega_send()` WA: `1,044,336 B` ESP32-C6 / `1,015,152 B` ESP32-S3, ~`52–53%` of the `1.92 MB` / `0x1E0000` OTA slot) and keeps full wireless OTA support (`tools/ota_push.py`).

### 5. Periodic Still-Photo Transfer (`examples/still-photo-test`)
1. Flash **RX Bridge** (`esp32c6`, `Device Role: RX` in `idf.py menuconfig`) and note its MAC address.
2. Flash **Camera TX** (`esp32s3`, `Device Role: TX`, set `CONFIG_PEER_MAC` to the C6 RX MAC).
3. Capture `2048×1536` (QXGA) JPEGs on Linux:
```sh
python3 examples/still-photo-test/receiver.py --port /dev/ttyACM0 --out-dir captured_photos --csv still_log.csv
```
*(Flags: `--port`, `--baud`, `--out-dir`, `--csv`, `--timeout` default `360` s, `--read-file` for offline replay.)*

### 6. Host Unit Tests
```sh
make test && make test-san && make clean
```

---

## Runtime Console, Remote Control, Idle Sleep & Auth

`esp32-p2p-bench`, `espnow-live-video`, `examples/still-photo-test`, and `espnow-mega-unified` expose a non-blocking USB-Serial/JTAG console (`rt_cfg`, direct-write replies visible even under `ESP_LOG_NONE` on Video RX) and ESP-NOW remote control (`RCFG` v1/v2 over 6 Mbps 11g unicast). Runtime `mode` switching is available only in the unified firmware.

| Command | Scope | Arguments | Apply Mode |
| :--- | :--- | :--- | :--- |
| `chan` | Local (all) | `[show\|<1..13>\|auto\|reset]` | NVS (`reboot` to apply) |
| `mode` | Local (unified only) | `[show\|bench\|video\|still\|reset]` | NVS + **auto-reboot** (no reboot if target is already active) |
| `role` / `peer` | Local (bench) | `tx\|rx\|reset` / `<MAC>\|reset` | NVS (`reboot` to apply) |
| `vid` | Local (video TX) | `[show\|reset]` | NVS (`reboot` for `res`/`fb`) |
| `res` / `fb` (`fb_count`) | Local (video TX) | `<1080p\|720p\|vga\|reset>` / `<1..6\|reset>` | NVS (`reboot` to apply) |
| `q` (`quality`) / `fps` | Local (video TX) | `<4..63\|reset>` / `<5..60\|auto\|0\|reset>` | NVS, **live** (next frame) |
| `sleep` | Local (bench, video TX) | `[show\|<10..3600>\|off\|0\|usb on\|off\|reset]` | NVS, **live** |
| `sleep now` | Local (bench, video, still) | `[<10..3600>]` | **Immediate deep sleep** (does not overwrite NVS `sleep`) |
| `ota` / `reboot` / `help` | Local (all) | `ota [status\|send\|rollback\|abort\|ping]` | Immediate |
| `remote show` | Remote (bench, video RX→TX) | — | Read-only ACK |
| `remote mode` | Remote (unified; bench/video/still) | `<bench\|video\|still\|reset>` | NVS on peer + **auto-reboot** (`ERR_UNSUP` on standalone peer) |
| `remote stop` / `remote start` | Remote (video RX→TX) | aliases: `pause`/`resume`, `remote tx stop\|start\|off\|on` | **Live** (no reboot) |
| `remote q` / `remote fps` | Remote (video RX→TX) | `<4..63\|reset>` / `<5..60\|auto\|0\|reset>` | NVS, **live** (no reboot) |
| `remote sleep` | Remote (bench, video RX→TX) | `<10..3600\|off>` | NVS, **live** (no reboot) |
| `remote sleep now` | Remote (bench, video, still) | `[<10..3600>]` | ACK + **immediate deep sleep** (150 ms after ACK; no NVS write) |
| `remote res` / `remote fb` | Remote (video RX→TX) | `<1080p\|720p\|vga\|reset>` / `<1..6\|reset>` | NVS + **auto-reboot** |
| `remote chan` / `remote role` | Remote (all / bench only) | `<1..13\|auto>` / `<tx\|rx>` | NVS + **auto-reboot** |
| `remote reboot` | Remote (bench, video RX→TX) | — | ACK + **reboot** |
| `bstats` | Local (video RX broadcast / null-sink) | `[show\|hist\|nvs\|clear]` | Immediate (RAM counters, 1 s history ring, NVS snapshot) |
| `bcast` | Local (video TX/RX) | `[show\|on\|off\|reset]` | NVS (`mega_cfg/vid_bcast`) + **auto-reboot** when switching (requires `CONFIG_VIDEO_BCAST_MULTI_RX=y`) |

- **Console robustness (`v0.0.5`):** `ota ping` replies `OTA_HOST_PONG`; malformed host OTA commands (`bpush`/`push`/`chunk`/`commit`) fail fast with `OTA_HOST_ERR BAD_CMD`; stale partial console lines expire. Remote-config/OTA RX peer resolution follows explicit NVS/Kconfig → linked peer → bonded `last_peer`, treating the placeholder `02:00:00:00:00:01` as unset. Host `ota bpush` runs `OTA_BEGIN` (including flash pre-erase) in a dedicated task so long erases no longer block the console, emitting `OTA_HOST_BREADY` / `OTA_HOST_ERR` when done and rejecting concurrent pushes with `OTA_HOST_ERR BUSY`.
- **Idle deep sleep (`idle_sleep`, default OFF) & immediate `sleep now`:** Idle auto-sleep is supported on `esp32-p2p-bench` (TX & RX) and `espnow-live-video` (**TX only**; Video RX never auto-sleeps). When unlinked for `timeout_s`, the board enters deep sleep for `15 s` (Video TX calls `esp_camera_deinit()` first), then wakes on timer, finishes channel scan, resets the listen window, and listens on Ch 11 for **`12 s` RF** or **`20 s` when USB is enumerated** (with `60 s` console grace and `usb_inhibit` off by default so USB boards also cool down). In addition, **`sleep now [<10..3600>]`** (local) and **`remote sleep now [<10..3600>]`** (`REMOTE_CFG_OP_SLEEP_NOW = 12`, v1 and `mega_auth` v2) trigger immediate deep sleep across all modes (`bench`, `video`, `still`, TX & RX) without modifying the NVS `sleep` setting; duration resolves as explicit arg (`10..3600 s`) → NVS `sleep` timeout → default `15 s`.
- **Linux USB-Serial/JTAG DTR/RTS warning (`tools/serial_safe.py`):** Plain `pyserial` (`ser.dtr=False; ser.rts=False`) emits two separate `ioctl`s that can toggle ESP32-C6/S3 into chip reset or ROM download mode (`/dev/ttyACM*` stays present with 0 bytes output). Open serial ports via `tools/serial_safe.py` (`open_serial_safe`, which clears `termios.HUPCL` and atomically clears `DTR|RTS` in one `TIOCMSET` call; `ota_push.py` and `viewer.py` already use it).
- **Control-plane authentication (`mega_auth`):** Under `Component config -> ESP-NOW Mega Core`, set `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` to a 64-hex-char (256-bit) key generated with `python3 -c "import secrets; print(secrets.token_hex(32))"` and keep `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED=y` (default) to reject unauthenticated `remote_cfg` v1 and unsigned OTA control frames. Leave `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` empty for open bench compatibility.

---

## OV3660 Live Video Notes

`espnow-live-video` runs the OV3660 at `XCLK = 20 MHz` / `60 MHz SYSCLK`:
- `720p`: centered `1600×900` crop + ISP `1.25×` downscale → `1280×720` (up to ~`33.2 FPS`)
- `1080p`: full `1920×1080` (up to ~`20.9 FPS`)
- `VGA`: `2×2` binned `640×480` (up to ~`33.3 FPS`)
- Colour/noise tuning: Office WB (`wb_mode=3`), `saturation=4`, `contrast=1`, `sharpness=0`, `denoise=5`, SDE chroma boost (`SATU=0x58`, `SATV=0x48`), and direct `0x3A18/0x3A19=0x0080` (`8.0×`) to work around `esp32-camera`'s `ov3660.c` `set_gainceiling()` enum-value bug while keeping `set_aec2(0)` for steady 30 FPS.

---

## Regulatory Notice

Uses only unmodified stock Espressif ESP-IDF Wi-Fi / ESP-NOW APIs. External u.FL antennas (`CONFIG_XIAO_C6_RF_SWITCH`), TX power, channel selection, and HT40 bandwidth must comply with your local RF regulations (e.g., Japan TELEC / 技適 with certified module + antenna combinations and `esp_wifi_set_country()`).

## References & Design Inspirations

Standards implemented directly and concepts that inspired parts of `espnow-mega` (adapted for stock ESP-IDF APIs):

- **IEEE 802.11e/k:** BSS Load IE channel occupancy scoring (`chan_select`) and RSSI-feedback damped TPC (`tx_tpc`).
- **FIPS 180-4 (SHA-256) & RFC 2104 (HMAC):** Pure-C control-plane authentication and anti-replay (`mega_auth`).
- **Wi-Fi NAN (Neighbor Awareness Networking):** Camps-Mur et al., *Enabling Always-On Service Discovery: Wi-Fi Neighbor Awareness Networking (NAN)*, IEEE Wireless Communications, 2015 (`DOI: 10.1109/MWC.2015.7096294`) — rendezvous and wake-window discovery inspiration.
- **Outer Loop Link Adaptation (OLLA):** ACK/PER-driven link-adaptation concepts (`rate_ctrl`).
- **Gilbert-Elliott model** (Gilbert 1960 / Elliott 1963): Two-state burst-loss telemetry.
- **Cauchy Reed-Solomon erasure coding over `GF(2^8)`:** Systematic `RS(K, M)` block FEC (`fec_rs2`, `bench_fec`, `mega_vec`).
- **Media over QUIC (MoQ) Transport concepts:** Track / Group / Object / Priority / TTL / Catalog abstractions adapted for IP-less ESP-NOW broadcast (`moq_now`).

## Changelog

Full release history is maintained in [`CHANGELOG.md`](CHANGELOG.md).

### Unreleased (`main`, 2026-12-24)
- **SIMD FEC speedup (`mega_vec` + `simd_ab_metrics`)**: ESP32-S3 PIE 128-bit SIMD assembly backend (`ee.xorq`, parallel `xtime` bit-slice, 2-way simultaneous scan) and portable nibble-LUT `c_opt` backend for ESP32-C6/host (`CONFIG_ESPNOW_MEGA_SIMD_FORCE_C`), delivering up to `49.0×` (`RS(12,1)`) / `9.1×` (`RS(10,2)`) / `5.2×` (`RS(8,4)`) encode speedup on S3 and up to `5.0×` on C6; added `examples/simd-step0-bench/` and `SIMD_AB` CPU/temperature/FEC timing telemetry (`CONFIG_ESPNOW_MEGA_AB_METRICS`).
- **MoQ-Now Lite (`moq_now`)**: Added pure-C, zero-heap Track/Group/Object/Priority/TTL/Catalog broadcast transport core (`moq_now.h` / `moq_now.c`, `tests/test_moq_now.c`) with 28 B `"MQ"` wire header, `"MCAT"` catalog carousel, 0-RTT late join (`KEY_OBJ` sync), per-packet priority preemption, and `fec_rs2` + `vid_pacing` reuse.
- **Open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX` + `bcast_beacon`/`bcast_adapt`)**: 1 TX → N passive RX over broadcast `FVI2` chunks + 1 Hz `BCST` beacon (28 B / 52 B signed, group/stream filtering via `FVI2.reserved`, optional leader RX feedback, `BSTS` stats / `bstats` console, ESP32-C3 HT20 RX via `VIDEO_BCAST_FORCE_HT20` + `sdkconfig.defaults.esp32c3`), with adaptive broadcast FEC/pace controller (FEC `M` `2→4`, bursty-bound pace `220/400/700 µs`, leaderless decay). The same broadcast-capable build now also compiles the unicast 1:1 handshake path and switches at runtime via `bcast [show|on|off|reset]` (NVS `mega_cfg/vid_bcast` + auto-reboot).
- **Linux macro-diversity RX (`tools/pi-rx/`)**: fragment-level `DIV1` UDP aggregator (2-frame window, merged Cauchy RS decode across 2–8 nodes, TX-reboot resync) + VRRP/Warm-`VICE` election (`DVHB` v2, `--agg-prio`, 300 ms failover, sticky non-preemptive, dynamic multicast membership, RF feedback leader), UDP forwarder, C/Python tests.
- **Immediate sleep (`sleep now` / `remote sleep now`)**: Added local and remote immediate deep-sleep trigger (`REMOTE_CFG_OP_SLEEP_NOW = 12`, v1 & `mega_auth` v2) across `bench`, `video`, and `still` modes without overwriting NVS `sleep` settings.
- **Video & FEC fixes**: Fixed CAM TX 500 ms epoch FPS display (`%.1f FPS` via `vid_adapt_compute_tx_fps`), suppressed non-saturated `down-probe` false triggers (`vid_adapt_rate_ctrl_goodput_mbps`), aligned Video TX/RX HT40 promotion (`allow_ht40=true` + C6 RX HT40 channel-hop config), and switched `bench_fec` to metadata-only reset. Host `ota bpush` begin now runs in a dedicated task (`OTA_HOST_BREADY` deferred, `OTA_HOST_ERR BUSY` guard), 480p fallback recovers directly to 720p after 6 clean epochs, and `tools/pi-rx/Makefile` links `mega_vec_c.c`.

### v0.1.0 (2026-12-23)
- **Unified firmware** (`espnow-mega-unified/`): bench, live-video, and still-photo in one image (~941 KB, about 48% of the 1.92 MB OTA slot), switchable at runtime with `mode bench|video|still` or `remote mode ...`, persisted in NVS — no reflash per mode. Hardware-verified: wireless OTA, all mode switches, 720p video at ~30 fps, still photo 187.9 KB in 81 ms (19.00 Mbps, PER 0%).

### v0.0.5 (2026-12-23)
- **Rate control**: CCA-regime-aware soft-cap handling — interference bursts no longer lock the link below MCS7 for tens of seconds; TPC decoupled from CCA.
- **OTA**: BEGIN/COMMIT handshake survives a saturated TX queue (600 ms BEGIN retry, pre-erase progress ACK, wall-clock deadlines, lost-ACK recovery, peer-rate restore).
- **Remote/console**: app-mode switching op, peer resolution (explicit → linked → last bonded, placeholder MAC treated as unset), `last_peer` bonding across reboots, robust console (`ota ping`, fast `BAD_CMD`).
- **Still photo**: ACK timing race fixed (cached/resent ACKs by `photo_id`), post-OTA/dead-link re-handshake with rendezvous fallback.

## License

Apache License 2.0 — see [LICENSE](LICENSE).
