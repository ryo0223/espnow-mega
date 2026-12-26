# `espnow-mega` Verified Test & Benchmark Results

> **Release Scope:** Verified results include the **`2026-12-26` ESP-IDF v6.1.1 + `espnow_mega_send()` both-direction Ch 13 Unicast benchmark (`S3 TX → C6 RX` `43.18 Mbps` avg / `44.51 Mbps` max, `drops=0`; `C6 TX → S3 RX` `40.84 Mbps` avg / `43.77 Mbps` max)** and **both-ends ESP-IDF v6.1.1 720p30 live video (`29.84 FPS / 5.40 Mbps`)**, the **`2026-12-25` Ch 13 Unicast ESP-IDF v5.4.5 vs v6.1.1 A/B (`C6 TX → S3 RX`, `48.23 Mbps`)**, the **`2026-12-24` SIMD `mega_vec` FEC microbenchmarks**, the **`2026-12-23` `v0.1.0` unified firmware**, the **`2026-12-21` 5-minute runs**, and the **`v0.0.4` (`2026-12-20`)** 5 m / desk results. Earlier development-iteration tables (`v0.0.1`–`v0.0.4` intermediate tuning runs) are preserved in git history. **Measurement Note:** Keep `CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG=n` (default) during throughput benchmarks; enabling ESP32-C6 HW debug statistics adds per-frame Wi-Fi MAC ISR overhead that degrades 5 m throughput to `1.4 – 1.8 Mbps`. Open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX`) and `tools/pi-rx` macro-diversity RX were merged on `2026-12-24`; they are covered by host unit tests, with no dedicated on-air throughput/latency benchmark table recorded yet.

All tests below were run on **100% stock ESP-IDF v5.4.5** firmware (no modified Wi-Fi binary blobs or kernel patches) unless noted otherwise — the `2026-12-25` Ch 13 Unicast A/B and the `2026-12-26` both-direction / both-ends video runs additionally use **ESP-IDF v6.1.1** — using:
- **Seeed XIAO ESP32-C6** (`BASE MAC 10:bd:a3:xx:xx:xx`, `GPIO3=0` RF switch enable, `GPIO14=1` external u.FL antenna unless noted)
- **Seeed XIAO ESP32-S3 Sense** (`MAC 90:70:69:xx:xx:xx`, OV3660 camera, 8 MB Octal PSRAM, external u.FL antenna)
- **Host:** ThinkPad X390 (Debian Linux, `ffmpeg 7.1.5`)

---

## 1. Baselines & Peak Unicast / Broadcast Throughput

`esp32-p2p-bench` — C6 TX → S3 RX, 2.4 GHz Channel 11, `1,470 B` payload (ESP-NOW v2.0) unless noted:

| Stage / Transport | Throughput | Packets/s | Loss | RTT | Speedup vs Default v2.0 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Default ESP-NOW v1.0 (`1M`, `250 B`, `q=1`) | `0.47 Mbps` | 236 | 0% | — | `0.7×` |
| Default ESP-NOW v2.0 (`1M`, `1,470 B`, `q=1`) | `0.65 Mbps` | 55 | 0% | — | `1.0×` *(baseline)* |
| SoftAP + UDP (lwIP, `HT40`, `1,440 B`) | `14.43 – 16.77 Mbps` | 1,253–1,456 | 0% | — | `22× – 26×` |
| **`fast_espnow` Unicast** (Desk, `HT40 MCS7 SGI`, Watermark `q=6..16`) | **`30.21 – 31.65 Mbps`** | **2,581+** | **0%** | **`4.49 – 4.68 ms`** | **`46.5× – 48.7×`** |
| **`fast_espnow` Broadcast** (Desk, `HT40 MCS7 SGI`, Watermark `q=8..24`) | **`39.06 – 42.64 Mbps`** *(41.85 Mbps S3 RX)* | **3,321–3,559** | ~5.7% unpaced | — | **`60.1× – 65.6×`** |

### `2026-12-25` ESP-IDF v5.4.5 vs v6.1.1 Unicast A/B (`C6 TX → S3 RX`, Ch 13)

`esp32-p2p-bench` **Unicast** (`1:1`, ACK/retry enabled, `CONFIG_BENCH_TX_BROADCAST=n`), **XIAO ESP32-C6 TX → XIAO ESP32-S3 RX** (both external u.FL), `Ch 13` fixed (`HT40 MCS7S`, rung 12, SGI), `1,470 B` MTU (`1,458 B` net payload), `HT40` watermarks `high_wm=20 / low_wm=12`, `15.00 dBm` TPC settled, `RSSI -52..-51 dBm`, `NF -98..-99 dBm`, `SNR 50–52 dB`, `air=0.75–0.76x (CLEAN)`, `FEC RS(12,0)` M=0 bypass (`rec=0`), `120 × 0.5 s` windows (`60 s`), `120/120` windows `HOLD` at `HT40 MCS7S`.

| ESP-IDF | Direction / Channel | Average | Min | Max | Packets/s | PER | Loss |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **ESP-IDF v5.4.5** | C6 TX → S3 RX, `Ch 13` Unicast, `60 s` | **`48.23 Mbps`** (`48.233`) | `44.01 Mbps` | **`49.90 Mbps`** | `4,140` | `0.0004%` | `1` fail / `248,409` pkts |
| **ESP-IDF v6.1.1** | C6 TX → S3 RX, `Ch 13` Unicast, `60 s` | **`48.23 Mbps`** (`48.228`) | `46.24 Mbps` | **`49.47 Mbps`** | `4,140` | `0.0008%` | `2` fail / `248,424` pkts |

- **Result:** ESP-IDF v6.1.1 matches v5.4.5 within **`0.01%`** (`48.228` vs `48.233 Mbps` avg) on the same `C6 TX → S3 RX` unicast link.

### `2026-12-26` Both-Direction Ch 13 Unicast (ESP-IDF v6.1.1 + `espnow_mega_send()`)

`esp32-p2p-bench` **Unicast** (`1:1`, ACK/retry enabled, `CONFIG_BENCH_TX_BROADCAST=n`), both ends **ESP-IDF v6.1.1** with `espnow_mega_send()` (`g_wifi_global_lock` WA ON), `Ch 13` fixed (`HT40 MCS6L`), `1,470 B` MTU (`1,458 B` net payload), `65 s` runs, zero freezes / zero disconnects:

| Direction | Average | Min / Post-Ramp | Max | Packets/s | Loss | RSSI / NF / SNR | TPC | FEC / Airtime |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **S3 TX → C6 RX** (`64 × 1 s` RX windows) | **`43.18 Mbps`** | `41.65 Mbps` | **`44.51 Mbps`** | `3,702` | **`drops = 0`** | `-41 dBm` / `-97 dBm` / `56 dB` | `13.0 dBm` | `fec_recov = 0` |
| **C6 TX → S3 RX** (`129 × 0.5 s` TX windows) | **`40.84 Mbps`** | `41.48 Mbps` post-ramp, min `21.25` | **`43.77 Mbps`** | `3,555` | `PER 0.002%` (`4` fails / `227,905` pkts) | `-50 dBm` / `-92 dBm` / `46 dB` | `15.0 dBm` | `fec=12/0`, `air=0.72–0.73x (CLEAN)` |

- **S3 TX → C6 RX:** continuous **>3 min** with **0 freezes**; `drops = 0`, `fec_recov = 0`.
- **C6 TX → S3 RX:** `NF -92 dBm` is **+6 dB higher** than `2026-12-25`'s `-98 dBm`, settling on `HT40 MCS6L` instead of `MCS7S`.
- **Wireless OTA during the same session** (`tools/ota_push.py`, IDF 6.1.1, signed `mega_auth`): **`306.0 KB/s`** (`911,712 B` in `2.91 s`) and **`293.1 KB/s`** (`3.04 s`).
- **Direction / ceiling note:** On `2026-12-25`, `48.23 Mbps` was **C6 TX → S3 RX** (dual-core S3 receiver path, `high_wm=20/12`, clean Ch 13, ~`90%` of the theoretical ~`50–55 Mbps` non-aggregated 802.11n HT40 MCS7S Action-frame ceiling), while the `2026-12-21` 5-min `33.24 Mbps` headline was **S3 TX → C6 RX**. On `2026-12-26` with IDF 6.1.1 + `espnow_mega_send()`, the **S3 TX → C6 RX** path reaches **`43.18 Mbps` avg** (`44.51 Mbps` max, `drops=0`) and **C6 TX → S3 RX** reaches **`40.84 Mbps` avg** (`43.77 Mbps` max).

---

## 2. 5-Meter Distance Benchmarks

`esp32-p2p-bench` — best verified 5 m runs (`Ch 13` fixed, external u.FL `GPIO14=1`, `1,470 B` ESP-NOW v2.0, `CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG=n`):

| Scenario | Firmware / Date | Direction / Config | Average | Peak / Max | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **5 m Unicast (Adaptive, `60 s`)** | `v0.0.4` (`2026-12-20`) | C6 TX → S3 RX, uncapped adaptive | **`30.11 Mbps`** | **`36.23 Mbps`** | After 15 s `31.49 Mbps`; uncapped adaptive (no manual `MAX_RUNG` cap) |
| **5 m Unicast (`5 min`, `mega_auth`)** | `2026-12-21` | S3 TX → C6 RX, `mega_auth` `required=yes` | **`25.48 Mbps`** | **`29.56 Mbps`** | After 15 s `25.39 Mbps`; min `18.24 Mbps`, `2,623` drops, `459` `fec_recov`, `RSSI -54..-46 dBm`, `NF -98..-97 dBm`; TPC stepped `19.50 → 15.00 dBm` at `122.2 s` |

---

## 3. Wireless OTA

`tools/ota_push.py` — signed `mega_auth` control frames unless noted; warm pushes target a pre-erased slot:

| Date / Firmware | Target / App | Image | End-to-End | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `2026-12-21` (`v0.0.4` + smart 64 KB pre-erase) | C6 USB → S3 RX, `esp32-p2p-bench` (unsigned) | `831,872 B` | **`306.2 KB/s`** (`2.65 s`) | `364.9 KB/s` pure data; `OTA_BEGIN ~0.16 s`; `rtx=0` |
| `2026-12-21` | C6 USB → S3 RX, signed `mega_auth` `required=yes` | `832,736–832,912 B` | **`285.4 – 298.8 KB/s`** (`2.72–2.85 s`) | `rtx=0`; cross-app `bench → video` warm **`300.6 KB/s`** (`2.90 s`) |
| `2026-12-26` (ESP-IDF v6.1.1) | `esp32-p2p-bench`, signed `mega_auth` | `911,712 B` | **`306.0 KB/s`** (`2.91 s`) / **`293.1 KB/s`** (`3.04 s`) | Same session as the Ch 13 Unicast bench |
| `2026-12-26` (ESP-IDF v6.1.1) | `espnow-live-video`, signed `mega_auth` | — | **`294.6 KB/s`** | Live-video image |

*A cold push to an un-erased slot spends ~`2.4 s` erasing during `OTA_BEGIN` (`~160–170 KB/s` e2e); a warm push skips `0xFF` blocks via the smart 64 KB pre-erase (`OTA_BEGIN ~0.16 s`).*

---

## 4. Live Video, Still Photo & Unified Firmware

S3 Sense Camera TX (`GPIO14=1` u.FL) → C6 USB-Serial/JTAG RX Bridge → ThinkPad X390 (`viewer.py`):

| Test | Firmware / Date | Config / Signal | Result | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **720p30 Live Stream (both ends IDF v6.1.1)** | `2026-12-26`, S3 TX v6.1.1 → C6 RX v6.1.1 | `1280×720` MJPEG, `espnow_mega_send()` ON, `65 s` capture, `Ch 12`, `RSSI -40.9 dBm` | **`29.84 FPS`** steady (min `28` / max `30`), **`5.40 Mbps`** steady | **`1,936 / 1,936`** valid JPEGs; `rx_reasm_ms` p50 **`4.0 ms`** / p95 **`7.0 ms`**; `10/10` lost chunks recovered by FEC; `0` disconnects / `0` stalls >`1 s`; automatic USB recovery in `0.124 s` after `72 s` closed-port streaming |
| **720p30 Live Stream (S3 TX IDF v6.1.1)** | `2026-12-26`, S3 TX v6.1.1 → C6 RX | `1280×720` MJPEG, `espnow_mega_send()` ON, `high_wm=20`, Dynamic TX 64 | **`787 s`** continuous TX uptime (`22,970` frames / `380,441` chunks), **`29.74 FPS` / `5.90 Mbps`** on `125 s` soak | `3,711 / 3,711` valid JPEGs; max `tx_ts_ms` gap `67 ms`; `0` disconnects / `0` stalls |
| **720p30 Live Stream (IDF v5.4.5)** | ESP-IDF v5.4.5, S3 TX → C6 RX | `1280×720` MJPEG, `62.0 s` soak | **`24.8 FPS` / `5.46 Mbps`** steady (max `5.76 Mbps`) | `1,549` valid JPEGs; `0` stalls |
| **720p30 OV3660 Tuned** | `mega_auth`, `Ch 13` | `1280×720` MJPEG, office WB, `RSSI -43 dBm` | **`29.9 FPS / 5.12 Mbps`** | `FEC +0`, `reasm p95 16 ms`, `rel_lat p50/95/99 18/28/33 ms`; screenshot [`assets/livestream-zero-ap.jpg`](assets/livestream-zero-ap.jpg) |
| **1080p OV3660 Tuned Null-Sink** | `2026-12-21` | `1920×1080` Q45, `~1 m`, `Ch 13`, `RSSI -48 dBm`, `@60 MHz` | **`20.8 FPS / 7.21 Mbps`** | `725` ok, `3` drop over `34 s`, `avg=42.3 KB`, `cap=37.9 ms`, `tx=9.8 ms`, `reasm_p95=23.0 ms`; `CONFIG_VIDEO_RX_NULL_SINK=y` + `CONFIG_VIDEO_TX_TIMING_DIAG=y` |
| **1080p30 OV3660 High-Rate (FVI2)** | `2026-12-26`, S3 TX → C6 RX null-sink | `res=1920×1080`, VCO 300 MHz / SYSCLK 75 MHz / VTS 1151, `RSSI -60 dBm` | **`30.0 FPS / 11.7 Mbps`** | `avg 46–48 KB`, `max 47.7 KB`, `0` drop, `reasm p95 19–20 ms`, `CONFIG_VIDEO_RX_NULL_SINK=y` high-rate band |
| **720p60 OV3660 High-Rate (FVI2)** | `2026-12-26`, S3 TX → C6 RX null-sink | `res=1280×720` (1:1 crop), VCO 300 MHz / SYSCLK 75 MHz / VTS 845, `RSSI -62 dBm` | **`59.8–60.0 FPS / 20–22 Mbps`** | `avg 43–44 KB`, `max 44.7 KB`, `0` drop, `reasm p95 13–16 ms` |
| **1080p30 OV3660 High-Rate (MoQ-Now Lite)** | `2026-12-26`, S3 TX → C6 RX null-sink | `res=1920×1080`, MoQ-Now Lite, `RSSI -62 dBm` | **`30.0 FPS / ~13 Mbps`** | `avg 53–54 KB`, `max 54.4 KB`, `0` drop steady state, `reasm p95 17–23 ms` (periodic link-rate dip observed) |
| **720p60 OV3660 High-Rate (MoQ-Now Lite)** | `2026-12-26`, S3 TX → C6 RX null-sink | `res=1280×720`, MoQ-Now Lite, `RSSI -62 dBm` | **`59.8–60.0 FPS / 20–22 Mbps`** | `avg 41–44 KB`, `max 44.6 KB`, `0` drop, `reasm p95 13–15 ms` |
| **Still Photo (QXGA JPEG)** | `v0.1.0` unified, `2026-12-23` | `2048×1536`, `RSSI -61 dBm`, `HT40 MCS7L`, `PER 0%` | **`187.9 KB` in `81 ms`** (**`19.00 Mbps`**) | Hardware-verified |
| **Unified image size** | `v0.1.0`, `2026-12-23` | `espnow-mega-unified` (`build-unified-c6`, `build-unified-s3`) | **`940,848 B`** C6 RX / **`941,776 B`** S3 TX (~`941 KB`, ~`48%` of the `1,966,080 B` `0x1E0000` OTA slot) | Measured binary size; `bench`, `video`, `still` switchable at runtime via NVS |

*Open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX` with `bcast_beacon`/`bcast_adapt`) and `tools/pi-rx` macro-diversity RX (see [`tools/pi-rx/README.md`](tools/pi-rx/README.md)) were merged on `2026-12-24`. They are verified by host unit tests (`make test`, `make -C tools/pi-rx test`), with no dedicated on-air throughput/latency benchmark table recorded yet.*

---

## 5. SIMD `mega_vec` FEC & `mega_hmac_sha256` Microbenchmarks (`2026-12-24`)

Measured with `examples/simd-step0-bench` (`OPT_PERF=1`, chunk size `1,446 B`, `warmup=10`, `iters=100`, SRAM buffers) before and after introducing `mega_vec` (`components/espnow_mega_core/src/arch/esp32s3/mega_vec_s3.S` + `mega_vec_c.c`).

- **ESP32-S3 (`esp32s3_pie`):** 128-bit PIE SIMD assembly (`ee.xorq` 2× unrolled, Anvin parallel `xtime` GF(256) bit-slice, 2-way simultaneous scan `mega_vec_s3_gf256_mul_acc2_{aligned,unaligned}`). Force portable C-opt via `CONFIG_ESPNOW_MEGA_SIMD_FORCE_C=y` for runtime A/B tests.
- **ESP32-C6 / host (`c_opt`):** Portable 4-bit nibble LUT + word-wide XOR kernel.
- **Runtime A/B telemetry (`simd_ab_metrics`, `CONFIG_ESPNOW_MEGA_AB_METRICS=y`):** Emits non-breaking `SIMD_AB[<role> backend=<esp32s3_pie|c_opt>] tp=...Mbps | cpu=...% | temp=...C | fec_enc: ... | fec_dec: ...` every 2 s (suppressed during Video RX binary MJPEG output; active under `CONFIG_VIDEO_RX_NULL_SINK=y`).

### 5.1 ESP32-S3 (rev2, 240 MHz, 8 MB PSRAM) — Pre-SIMD vs. ESP32-S3 PIE SIMD

| Operation (`1,446 B` chunks, SRAM) | Pre-SIMD Baseline | ESP32-S3 PIE (Phase 2) | Speedup |
| :--- | :--- | :--- | :---: |
| `fec_rs_encode RS(12,1)` | `2,435.8 µs` (`57.0 Mbps`) | **`49.72 µs`** (**`2,791.9 Mbps`**)* | **`49.0×`** |
| `fec_rs_encode RS(10,2)` | `2,884.0 µs` (`40.0 Mbps`) | **`317.16 µs`** med (**`364.7 Mbps`**) | **`9.1×`** |
| `fec_rs_encode RS(8,4)` | `3,679.2 µs` (`25.1 Mbps`) | **`706.66 µs`** med (**`131.0 Mbps`**) | **`5.2×`** |
| `fec_rs_decode RS(12,1)` (1-loss) | `2,463.4 µs` (`56.3 Mbps`) | **`52.70 µs`** (**`2,634.3 Mbps`**) | **`46.7×`** |
| `fec_rs_decode RS(10,2)` (1-loss) | `2,017.5 µs` (`57.3 Mbps`) | **`45.35 µs`** (**`2,550.8 Mbps`**) | **`44.5×`** |
| `fec_rs_decode RS(10,2)` (2-loss) | `3,487.0 µs` (`33.2 Mbps`) | **`451.67 µs`** med (**`256.1 Mbps`**) | **`7.7×`** |
| `fec_rs_decode RS(8,4)` (1-loss) | `1,566.1 µs` (`58.9 Mbps`) | **`36.56 µs`** (**`2,531.4 Mbps`**) | **`42.8×`** |
| `fec_rs_decode RS(8,4)` (2-loss) | `2,901.4 µs` (`31.8 Mbps`) | **`389.14 µs`** med (**`237.8 Mbps`**) | **`7.5×`** |
| `fec_rs_decode RS(8,4)` (4-loss) | `5,208.0 µs` (`17.8 Mbps`) | **`3,395.09 µs`** med (**`27.3 Mbps`**) | **`1.5×`** |

*\*PSRAM buffer measurement for `RS(12,1)` encode on ESP32-S3 PIE: `49.46 µs` (`2,806.7 Mbps`). `main` additionally includes Phase 2C 2-way simultaneous scan + 2× unrolled XOR on top of the Phase 2 measurement above.*

### 5.2 ESP32-C6 (rev2, 160 MHz) — Pre-SIMD vs. Portable `c_opt`

| Operation (`1,446 B` chunks, SRAM) | Pre-SIMD Baseline | ESP32-C6 `c_opt` | Speedup |
| :--- | :--- | :--- | :---: |
| `fec_rs_encode RS(12,1)` | `907.61 µs` med (`152.9 Mbps`) | **`180.31 µs`** (**`769.9 Mbps`**) | **`5.0×`** |
| `fec_rs_encode RS(10,2)` | `1,803.85 µs` med (`64.1 Mbps`) | **`1,066.24 µs`** (**`108.5 Mbps`**) | **`1.7×`** |
| `fec_rs_encode RS(8,4)` | `3,117.17 µs` med (`29.7 Mbps`) | **`1,742.70 µs`** (**`53.1 Mbps`**) | **`1.8×`** |
| `fec_rs_decode RS(12,1)` (1-loss) | `859.33 µs` med (`161.5 Mbps`) | **`229.98 µs`** (**`603.6 Mbps`**) | **`3.7×`** |
| `fec_rs_decode RS(10,2)` (2-loss) | `2,819.06 µs` med (`41.0 Mbps`) | **`1,144.64 µs`** (**`101.1 Mbps`**) | **`2.5×`** |
| `fec_rs_decode RS(8,4)` (4-loss) | `5,697.60 µs` med (`16.2 Mbps`) | **`4,249.14 µs`** (**`21.8 Mbps`**) | **`1.3×`** |

### 5.3 Hardware vs. Software Crypto Reference (`1,446 B` payload, SRAM)

| Operation | ESP32-S3 (240 MHz) | ESP32-C6 (160 MHz) |
| :--- | :--- | :--- |
| `AES-128-CTR` (mbedTLS HW) | `53.68 µs` (`215.5 Mbps`) | `67.31 µs` (`171.9 Mbps`) |
| `HMAC-SHA256` (mbedTLS HW) | `110.30 µs` (`104.9 Mbps`) | `97.83 µs` (`118.2 Mbps`) |
| `AES-CTR + HMAC-SHA256` (HW) | `163.72 µs` (`70.7 Mbps`) | `164.60 µs` (`70.3 Mbps`) |
| `mega_hmac_sha256` (portable pure-C SW) | `559.48 µs` (`20.7 Mbps`) | `862.18 µs` (`13.4 Mbps`) |
