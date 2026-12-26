# [ESP32-S3] ESP-NOW v2.0 TX completion callback permanently freezes with Octal 80MHz PSRAM on ESP-IDF v6.1.1 (wifi fw 5bb751d), works on v5.4.5 (f0e6f40)

## Environment

- **Broken:** ESP-IDF **v6.1.1**, Wi-Fi firmware **`5bb751d`**
- **Working:** ESP-IDF **v5.4.5**, Wi-Fi firmware **`f0e6f40`**
- Both: `phy_version 712,87e8c20e,Apr 13 2026,18:51:10`, Wi-Fi certification version `v7.0`
- **TX:** ESP32-S3 rev **v0.2** (Seeed XIAO ESP32-S3 Sense, 8 MB Octal PSRAM, AP generation 3, 80 MHz, 240 MHz CPU)
- **RX:** ESP32-C6 rev **v0.2** (Seeed XIAO ESP32-C6), heavy `esp_now_recv_cb` (1470-byte copy into a 16-slot ring inside `portENTER_CRITICAL()` + `xTaskNotifyGive`)
- **Link:** ESP-NOW v2.0 unicast, fixed channel 11, HT40, peer rate `WIFI_PHY_RATE_MCS7_SGI`, ~1 m desk range, 23 × 1470-byte packets/frame at 30 fps, `high_wm = 20`
- **Common sdkconfig (both IDF versions):** `CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER=y`, `CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER_NUM=64`, `CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM=16`, `CONFIG_ESP_WIFI_DYNAMIC_RX_BUFFER_NUM=64`, `CONFIG_ESP_WIFI_AMPDU_TX_ENABLED=y`, `CONFIG_ESP_WIFI_AMPDU_RX_ENABLED=y`, `CONFIG_ESP_WIFI_IRAM_OPT=y`, `CONFIG_ESP_WIFI_RX_IRAM_OPT=y`, `CONFIG_FREERTOS_HZ=1000`, `CONFIG_COMPILER_OPTIMIZATION_PERF=y`, `CONFIG_CONSOLE_USB_SERIAL_JTAG=y`

## Problem Description

On ESP-IDF v6.1.1, ESP-NOW v2.0 transmit completion callbacks (`esp_now_register_send_cb`) **permanently stop firing** after 4–15 s when the TX side is an ESP32-S3 with Octal 80 MHz PSRAM doing high-rate ESP-NOW TX bursts. The trigger is reproducible without a camera, OTA, USB video stream, or dynamic rate/channel/TPC changes: it needs only

1. `CONFIG_SPIRAM=y` with Octal PSRAM at 80 MHz (AP gen 3),
2. ~23 KB/frame of PSRAM reads (two `RS(8,4)` FEC encodes per frame, source buffer allocated in PSRAM),
3. HT40 MCS7S at `HIGH_WM=20` in-flight ESP-NOW frames (30 fps × 23 packets/frame).

Observed behavior at freeze:

- The send-callback counters stop increasing while `esp_now_send()` still returns `ESP_OK`; as soon as `inflight` reaches the watermark (`20`), the TX task blocks on the watermark wait (`enq_avg/enq_max` rises to ≈ `119.8 / 120.7 ms`). Once `inflight` hits 20, `ok=3358 fail=0` never advances (`PER = 0.00%`), `last_cb_age` grows `663 ms → 1664 ms → 4667 ms …`, and `freeze=1` stays asserted for the rest of the run.
- In the full `espnow-live-video` application (`esp_now_send_cb` frozen at `tcb=697/696/1`, `s=0`), **`esp_now_recv_cb`/C6 feedback callbacks keep firing** (`rcb` continues climbing `25 → 26 → 28 → 29 → 30 → 31 → 32`) and the `wifi` driver task stays alive at **0.1% CPU**:
  `SIMD_TASK[VID_TX] idle=98.4% ... | wifi=0.1%/4536B | heap=free=7910K/...`
- Any subsequent `esp_now_send()` eventually fails permanently with `ESP_ERR_ESPNOW_NO_MEM` despite >7 MB free heap, while `rcb` still increments. In the full app log:
  `HELLO retry on Ch 1 (fixed_ch fallback; send=ESP_ERR_ESPNOW_NO_MEM tcb=1885/1882/3 s=0 rcb=63/0)...`
  repeats indefinitely after a forced in-flight reset.
- The device does not panic/watchdog-reset; the application task keeps running, the Wi-Fi driver task is alive, and only ESP-NOW TX completion + TX buffer recovery stop working.
- The same workload on ESP-IDF v5.4.5 (`wifi fw f0e6f40`) runs continuously at 690 pkt/s / 30 fps with `inflight(avg) = 0–3.5`, `last_cb_age = 0–13 ms`, `freeze=0`.

## Minimal Reproduction

Reproducer source (zero camera, zero dynamic rate/channel/TPC updates, zero OTA): [`examples/espnow-video-repro/`](https://github.com/ryo0223/espnow-mega/tree/chore/idf6-upgrade/examples/espnow-video-repro) (`main/main.c`, `main/Kconfig.projbuild`, `sdkconfig.defaults*`). The `C0_v6` configuration is the broken case; `C0_v54` (same config under ESP-IDF v5.4.5) and `B1` are the working baseline.

Relevant sdkconfig delta for `C0_v6` / `A4a` (`sdkconfig.defaults` + `sdkconfig.defaults.tx` + `sdkconfig.defaults.tx_a4a`):

```ini
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y
CONFIG_SPIRAM_SPEED_80M=y
CONFIG_SPIRAM_USE_MALLOC=y
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y

CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER=y
CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER_NUM=64
CONFIG_ESP_WIFI_AMPDU_TX_ENABLED=y
CONFIG_ESP_WIFI_AMPDU_RX_ENABLED=y
CONFIG_ESP_WIFI_IRAM_OPT=y
CONFIG_ESP_WIFI_RX_IRAM_OPT=y

CONFIG_REPRO_ROLE_TX=y
CONFIG_REPRO_PEER_MAC="10:bd:a3:a0:c4:48"
CONFIG_REPRO_CHANNEL=11
CONFIG_REPRO_HT40=y
CONFIG_REPRO_MCS7S=y
CONFIG_REPRO_TX_FEC_2BLOCK=y
CONFIG_REPRO_PKTS_PER_FRAME=23
CONFIG_REPRO_FPS=30
CONFIG_REPRO_FRAME_DEADLINE_MS=120
CONFIG_REPRO_HIGH_WM=20
CONFIG_REPRO_TX_CB_NOTIFY=y
CONFIG_REPRO_TX_PIN_CORE1=y
CONFIG_REPRO_WIFI_JP_CAL=y
CONFIG_ESP_PHY_RF_CAL_FULL=y
# CONFIG_REPRO_TX_CAMERA is not set
```

The TX task allocates a 16 × 1446 B (23.1 KB) FEC source buffer with `malloc()` (lands in PSRAM; boot logs `data=0x3c0a0ae4 external=1`), runs two `RS(8,4)` PIE encodes per frame (`fec_rs_encode` / `mega_vec`), and sends 23 × 1470 B unicast frames per 30 fps frame with `HIGH_WM=20` and a send-callback notified watermark wait, matching `espnow-live-video` TX accounting. The C6 RX runs a heavy receive callback that copies each 1470-byte payload into a 16-slot ring under `portENTER_CRITICAL()`.

Build / flash (from `examples/espnow-video-repro/`):

```sh
# IDF 6.1.1 S3 TX (C0_v6, broken)
source <path-to-esp-idf-v6.1.1>/export.sh
export SDKCONFIG_DEFAULTS="$PWD/sdkconfig.defaults;$PWD/sdkconfig.defaults.tx;$PWD/sdkconfig.defaults.tx_a4a"
idf.py -B build_c0_v6 -D SDKCONFIG=build_c0_v6/sdkconfig set-target esp32s3 build
python -m esptool --chip esp32s3 --port /dev/ttyACM0 --baud 460800 \
  --before default_reset --after hard_reset write_flash @build_c0_v6/flash_args

# IDF 5.4.5 S3 TX (C0_v54, working): same defaults with the v5.4.5 export.sh and -B build_c0_v54

# C6 RX (either IDF version)
export SDKCONFIG_DEFAULTS="$PWD/sdkconfig.defaults;$PWD/sdkconfig.defaults.rx"
idf.py -B build_c6_rx_v6 -D SDKCONFIG=build_c6_rx_v6/sdkconfig set-target esp32c6 build
python -m esptool --chip esp32c6 --port /dev/ttyACM1 --baud 460800 \
  --before default_reset --after hard_reset write_flash @build_c6_rx_v6/flash_args
```

Expected failure signature on IDF 6.1.1: `inflight` reaches `hw=20`, `ok`/`fail` stop, `last_cb_age` climbs, `freeze=1` stays set. Expected on IDF 5.4.5: `inflight` returns to 0 regularly, `last_cb_age` stays < 25 ms, `freeze=0`.

## Verified A/B Matrix & Isolation Evidence

All rows are S3 TX → C6 RX hardware runs (peer fixed channel 11, HT40 MCS7S, 30 fps, 23 pkts/frame, `HIGH_WM=20` unless noted). `freeze` = permanent `esp_now_send_cb` halt with `inflight` stuck at the watermark and `last_cb_age ≥ 500 ms`.

| Config | IDF / fw | Key configuration | Runs | Result |
| :--- | :--- | :--- | :--- | :--- |
| `C0_v54` | 5.4.5 / `f0e6f40` | Zero-camera baseline: Octal 80 MHz PSRAM, PIE FEC 2-block reading 23 KB PSRAM, HT40 MCS7S, `HIGH_WM=20`, dynamic TX 64 | 2 × 21 s | **Pass 2/2**: 690 pkt/s, 30 fps, `inflight(avg)=3.5`, PER 0.00–0.10%, `freeze=0` |
| `C0_v6` | 6.1.1 / `5bb751d` | Same baseline config | 2 | **Freeze 2/2**: onset ≈ 5.5 s / 2.5 s, `inflight=20`, PER 0.00% at freeze, `enq_max=120.7 ms`, `last_cb_age` 663→4667 ms (run 1) / 592→4596 ms (run 2) |
| `C2` | 6.1.1 / `5bb751d` | HT20 (`CONFIG_REPRO_HT40=n`) | 2 | **Freeze 2/2** (≈ 15 s, ≈ 10 s) — HT40 not required |
| `C3` | 6.1.1 / `5bb751d` | HT40 **MCS6L** (`CONFIG_REPRO_MCS6L=y`) | 2 | 1 pass (21 s), **1 freeze at 13 s** — MCS6L does not eliminate it |
| `C4a` | 6.1.1 / `5bb751d` | `CONFIG_REPRO_HIGH_WM=6` | 2 × 21 s + 60 s | **Pass 2/2 + 60 s soak**: 30 fps, 0 freeze, PER 0.01% |
| `C6` | 6.1.1 / `5bb751d` | 60 s soak re-run of `C4a` | 1 | Pass, byte-identical capture to `C4a_soak60` (690.1 pkt/s, 30 fps, 0 freeze) |
| `C5a` | 6.1.1 / `5bb751d` | `CONFIG_ESP_WIFI_STATIC_TX_BUFFER=y`, `STATIC_TX_BUFFER_NUM=16` | 2 × 21 s | Pass 2/2 (no permanent freeze), but **2377 / 2290 `ESP_ERR_ESPNOW_NO_MEM`** and `inflight_max=17` |
| `C1_txonly` | 6.1.1 / `5bb751d` | `CONFIG_ESP_WIFI_AMPDU_TX_ENABLED=n` only | 2 | **Freeze 2/2** |
| `C1_bothoff` | 6.1.1 / `5bb751d` | AMPDU TX and RX off | 2 × 21 s | Pass 2/2 |
| `C1_rxonly` | 6.1.1 / `5bb751d` | `CONFIG_ESP_WIFI_AMPDU_RX_ENABLED=n` only | 2 × 21 s + 60 s soak | **Pass 2/2 + 60 s soak** (no freeze; 647 pkt/s, PER 4.4%) |
| `C4b` | 6.1.1 / `5bb751d` | `CONFIG_REPRO_HIGH_WM=8` + 300 µs pacing | 2 × 21 s | Pass 2/2 |
| `C5b` | 6.1.1 / `5bb751d` | `CONFIG_ESP_WIFI_IRAM_OPT=n` | 2 × 21 s | Pass 2/2 |
| `C5c` | 6.1.1 / `5bb751d` | JP country/19.5 dBm off + `CONFIG_ESP_PHY_RF_CAL_PARTIAL=y` | 2 | **1 freeze** (run 1); run 2 no freeze but 6.1% PER — RF cal/TPC init not the root cause |
| `B1` | 5.4.5 / `f0e6f40` | Same no-camera 80 MHz PSRAM + PIE FEC + `HIGH_WM=20` workload | 3 × 25 s | **Pass 3/3**, `inflight(avg)=0.0 (min 0 max 0)`, PER 0.02–0.05% |
| `B2` | 6.1.1 / `5bb751d` | FEC backend forced to portable C (PIE disabled) | 3 × 25 s | Pass 3/3, PER 1.1–2.7%, `fec_avg ≈ 1.40 ms` (vs ≈ 0.64 ms PIE) |
| `B3` | 6.1.1 / `5bb751d` | 23 KB PSRAM read stress ×8/frame, FEC disabled | 2 × 25 s | Pass 2/2, PER 4.8–8.0%, 15–17 frames/s |
| `B4` | 6.1.1 / `5bb751d` | Octal PSRAM at **40 MHz** (`CONFIG_SPIRAM_SPEED_40M=y`) | 3 × 25 s | Pass 3/3, PER 0.49–1.08%, 24.8–29.7 frames/s |
| `B4_cam` | 6.1.1 / `5bb751d` | 40 MHz PSRAM + OV3660 camera | 2 | 2/2 heavy stall (PER 4.2%/37.9%), 0/2 permanent freeze |
| `spiram` | 6.1.1 / `5bb751d` | Octal 80 MHz PSRAM, PIE FEC 2-block, 160 MHz CPU, no camera | 2 | **Freeze 2/2** (max callback age 2.56 s / 10.45 s) |
| `spiram_fecint` | 6.1.1 / `5bb751d` | Same as `spiram`, FEC source/parity buffers forced to **internal SRAM** | 3 | **Pass 3/3**, PER 0.03%/0.02%/0.00%, 30 fps |
| `spiram_nofec` | 6.1.1 / `5bb751d` | Octal 80 MHz PSRAM, FEC disabled | 1 | Pass, PER 0.02% |
| `cpu240` | 6.1.1 / `5bb751d` | 240 MHz CPU, no PSRAM | 1 | Pass, PER 0.02% |
| Real-app `build_s3_tx_v54_final` → `build_c6_rx_v54_final` | 5.4.5 / `f0e6f40` | Full `espnow-live-video`, OV3660 1280×720 + bidirectional feedback + USB JPEG, `high_wm=20 low_wm=12`, dynamic TX 64 | 65 s capture | **Pass**: 62.0 s continuous 1280×720, 1,549 valid JPEG frames, 5.46 Mbps steady (max 5.76 Mbps), 0 disconnects, 0 stalls |
| Real-app `build_s3_tx_v54_stagec` | 5.4.5 / `f0e6f40` | Full `espnow-live-video`, OV3660 720p→480p + bidirectional feedback + USB JPEG, `high_wm=20 low_wm=12`, static TX 16 | 70 s capture | Runs continuously: 30.0 FPS, 2.21 Mbps, 480p Q32, no permanent wedge |
| Real-app `build_s3_tx_v6_stagec` | 6.1.1 / `5bb751d` | Same full app with `high_wm=6` + `STATIC_TX_BUFFER=16` | 1 | **Freezes at 607 ms** after `TX watermarks: high_wm=6 low_wm=3`; `0.0 FPS (stale=4)` then `TX stalled (>4s, stale=4, ok=0, fail=0, inflight=9)` |

Interpretation of the isolation rows:

- Removing PSRAM (`cpu240`), disabling FEC (`spiram_nofec`, `B3`), moving FEC buffers into internal SRAM (`spiram_fecint`), or halving PSRAM clock (`B4`) avoids the freeze in the tested windows. `spiram_fecint` and `B1` (IDF 5.4.5) both pass 3/3.
- `B2` (PIE disabled → portable C FEC) also passes 3/3 on IDF 6.1.1, although FEC encode time rises from ≈ 0.64 ms to ≈ 1.40 ms. This points at the interaction between **high-rate PSRAM access during PIE FEC + concurrent HT40 ESP-NOW TX bursts** and the IDF 6.1.1 Wi-Fi firmware (`5bb751d`), not at any application callback bug.
- `C1_rxonly` (AMPDU RX off) and `C4a`/`C6` (`HIGH_WM=6`) avoid the freeze in the reproducer, and `C5a` (static TX 16) avoids the permanent halt but causes `ESP_ERR_ESPNOW_NO_MEM`. However, in the full bidirectional app, the combination of `high_wm=6` + `STATIC_TX_BUFFER=16` still froze at **607 ms** on IDF 6.1.1 — so those are partial mitigations, not a fix.
- `C3` (MCS6L) and `C5c` (reduced JP calibration) still froze in at least one run; `C2` (HT20) froze 2/2, so HT40 is not required.

## Exact Verbatim Boot & Freeze Logs

### Boot difference (same hardware, same `phy_version`)

ESP-IDF v5.4.5 (working, `C0_v54_run1.log`):

```text
[   0.183] I (177) MSPI Timing: PSRAM timing tuning index: 5
[   0.183] I (177) esp_psram: Found 8MB PSRAM device
[   0.184] I (177) esp_psram: Speed: 80MHz
[   0.631] I (640) wifi:wifi firmware version: f0e6f40
[   0.641] I (641) wifi:wifi certification version: v7.0
[   0.643] I (642) wifi:Init dynamic tx buffer num: 64
[   0.647] I (645) phy_init: phy_version 712,87e8c20e,Apr 13 2026,18:51:10
[   0.696] I (695) repro: FEC 2-block backend=ESP32-S3-PIE data=0x3c0a09f8 external=1 par=0x3fcc1bc0 external=0
```

ESP-IDF v6.1.1 (broken, `C0_v6_run1.log`):

```text
[   0.188] I (182) MSPI Timing: Enter psram timing tuning
[   0.188] I (183) esp_psram: Found 8MB PSRAM device
[   0.189] I (183) esp_psram: Speed: 80MHz
[   0.638] I (647) wifi:wifi firmware version: 5bb751d
[   0.648] I (647) wifi:wifi certification version: v7.0
[   0.650] I (648) wifi:Init dynamic tx buffer num: 64
[   0.654] I (652) phy_init: phy_version 712,87e8c20e,Apr 13 2026,18:51:10
[   0.700] I (698) repro: FEC 2-block backend=ESP32-S3-PIE data=0x3c0a0ae4 external=1 par=0x3fcba944 external=0
```

### Zero-camera freeze transition (`C0_v6_run1.log`, IDF 6.1.1)

```text
[   2.104] I (2198) repro: REPRO TX: sent=1035 ok=1035 fail=0 nomem=0(+0) serr=0 inflight=0 hw=20 inflight_max=20 cb_gap_max=4ms enq_avg=4465us enq_max=7816us frames=45 cam_frames=0 stale_frames=0 resets=0 last_cb_age=24ms stall=0 freeze=0 free_heap=8614295 min_internal_heap=185976 fec_n=90 fec_avg=639us
[   3.105] I (3199) repro: REPRO TX: sent=1725 ok=1725 fail=0 nomem=0(+0) serr=0 inflight=0 hw=20 inflight_max=20 cb_gap_max=3ms enq_avg=4414us enq_max=6750us frames=75 cam_frames=0 stale_frames=0 resets=0 last_cb_age=24ms stall=0 freeze=0 free_heap=8614295 min_internal_heap=185976 fec_n=150 fec_avg=640us
[   4.106] I (4200) repro: REPRO TX: sent=2423 ok=2415 fail=0 nomem=0(+0) serr=0 inflight=1 hw=20 inflight_max=20 cb_gap_max=4ms enq_avg=4679us enq_max=7287us frames=105 cam_frames=0 stale_frames=0 resets=0 last_cb_age=24ms stall=0 freeze=0 free_heap=8607495 min_internal_heap=184296 fec_n=212 fec_avg=641us
[   5.108] I (5202) repro: REPRO TX: sent=3126 ok=3107 fail=0 nomem=0(+0) serr=0 inflight=19 hw=20 inflight_max=20 cb_gap_max=4ms enq_avg=4805us enq_max=11613us frames=135 cam_frames=0 stale_frames=0 resets=0 last_cb_age=0ms stall=0 freeze=0 free_heap=8581995 min_internal_heap=184296 fec_n=272 fec_avg=641us
[   6.109] I (6203) repro: REPRO TX: sent=3378 ok=3358 fail=0 nomem=0(+0) serr=0 inflight=20 hw=20 inflight_max=20 cb_gap_max=3ms enq_avg=40347us enq_max=120713us frames=146 cam_frames=0 stale_frames=5 resets=0 last_cb_age=663ms stall=1 freeze=1 free_heap=8580295 min_internal_heap=184296 fec_n=304 fec_avg=639us
[   7.111] I (7204) repro: REPRO TX: sent=3378 ok=3358 fail=0 nomem=0(+0) serr=0 inflight=20 hw=20 inflight_max=20 cb_gap_max=0ms enq_avg=119821us enq_max=119838us frames=146 cam_frames=0 stale_frames=13 resets=0 last_cb_age=1664ms stall=1 freeze=1 free_heap=8580295 min_internal_heap=184296 fec_n=320 fec_avg=636us
[  10.114] I (10207) repro: REPRO TX: sent=3378 ok=3358 fail=0 nomem=0(+0) serr=0 inflight=20 hw=20 inflight_max=20 cb_gap_max=0ms enq_avg=119818us enq_max=119839us frames=146 cam_frames=0 stale_frames=38 resets=0 last_cb_age=4667ms stall=1 freeze=1 free_heap=8580295 min_internal_heap=184296 fec_n=370 fec_avg=629us
```

Second run (`C0_v6_run2.log`) froze earlier at its first busy second:

```text
[   3.105] I (3199) repro: REPRO TX: sent=1347 ok=1327 fail=0 nomem=0(+0) serr=0 inflight=20 hw=20 inflight_max=20 cb_gap_max=3ms enq_avg=32221us enq_max=120722us frames=58 cam_frames=0 stale_frames=4 resets=0 last_cb_age=592ms stall=1 freeze=1 free_heap=8580295 min_internal_heap=185812 fec_n=126 fec_avg=637us
[   5.108] I (5201) repro: REPRO TX: sent=1347 ok=1327 fail=0 nomem=0(+0) serr=0 inflight=20 hw=20 inflight_max=20 cb_gap_max=0ms enq_avg=119829us enq_max=119841us frames=58 cam_frames=0 stale_frames=21 resets=0 last_cb_age=2594ms stall=1 freeze=1 free_heap=8580295 min_internal_heap=185812 fec_n=160 fec_avg=625us
```

Working IDF 5.4.5 tail (`C0_v54_run1.log`, 24 s):

```text
[  24.122] I (24217) repro: REPRO TX: sent=16238 ok=16224 fail=14 nomem=0(+0) serr=0 inflight=0 hw=20 inflight_max=20 cb_gap_max=4ms enq_avg=4142us enq_max=7739us frames=706 cam_frames=0 stale_frames=0 resets=0 last_cb_age=13ms stall=0 freeze=0 free_heap=8574760 min_internal_heap=210287 fec_n=1412 fec_avg=609us
```

### Exact transition with `sent=5989 ok=5650 fail=319 inflight=20 last_cb_age=823ms..15824ms`

Stage A `A4a` no-camera run (IDF 6.1.1, Octal 80 MHz PSRAM, 240 MHz CPU, JP/19.5 dBm init; `a4a_run3.log`):

```text
I (9702) repro: REPRO TX: sent=5888 ok=5571 fail=307 nomem=0(+0) serr=0 inflight=10 hw=20 frames=256 cam_frames=0 stale_frames=0 resets=0 last_cb_age=0ms stall=0 freeze=0 free_heap=8597567 min_internal_heap=186084 fec_n=512 fec_avg=639us
I (10703) repro: REPRO TX: sent=5989 ok=5650 fail=319 nomem=0(+0) serr=0 inflight=20 hw=20 frames=260 cam_frames=0 stale_frames=7 resets=0 last_cb_age=823ms stall=1 freeze=1 free_heap=8580567 min_internal_heap=186084 fec_n=536 fec_avg=638us
I (11704) repro: REPRO TX: sent=5989 ok=5650 fail=319 nomem=0(+0) serr=0 inflight=20 hw=20 frames=260 cam_frames=0 stale_frames=15 resets=0 last_cb_age=1824ms stall=1 freeze=1 free_heap=8580567 min_internal_heap=186084 fec_n=552 fec_avg=637us
I (25704) repro: REPRO TX: sent=5989 ok=5650 fail=319 nomem=0(+0) serr=0 inflight=20 hw=20 frames=260 cam_frames=0 stale_frames=130 resets=0 last_cb_age=15824ms stall=1 freeze=1 free_heap=8580567 min_internal_heap=186084 fec_n=782 fec_avg=620us
```

### Permanent `ESP_ERR_ESPNOW_NO_MEM` after forced in-flight reset + `rcb` still climbing

Full-app `s3_restored_60s.log` (IDF 6.1.1, S3 TX, forced in-flight reset build):

```text
W (7415) espnow_vid: TX inflight reset (20, no send cb for 107ms)
I (8222) espnow_vid: CAM TX [HT40 MCS7S Ch1 480p Q32 RS(8,4)D2]: 0.0 FPS (stale=5, f=0.0/8.6KB) | 0.00 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=98.0 fec=0 reasm_p95=36ms | cap=0.0/0.0ms tx=120.8/121.0ms | tcb=1885/1882/3 s=0 rcb=57/0
I (8828) espnow_vid: CAM TX [HT40 MCS7S Ch1 480p Q32 RS(8,4)D2]: 0.0 FPS (stale=5, f=0.0/8.6KB) | 0.00 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=0.0 fec=0 reasm_p95=0ms | cap=0.0/0.0ms tx=120.9/121.0ms | tcb=1885/1882/3 s=0 rcb=58/0
I (10042) espnow_vid: CAM TX [HT40 MCS7S Ch1 480p Q32 RS(8,4)D2]: 0.0 FPS (stale=5, f=0.0/8.6KB) | 0.00 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=0.0 fec=0 reasm_p95=0ms | cap=0.0/0.0ms tx=120.8/121.0ms | tcb=1885/1882/3 s=0 rcb=61/0
I (12470) espnow_vid: TX stalled (>4s, stale=5, ok=0, fail=0, inflight=13) -> re-negotiating on Ch 11
I (14574) espnow_vid: HELLO retry on Ch 1 (fixed_ch fallback; send=ESP_ERR_ESPNOW_NO_MEM tcb=1885/1882/3 s=0 rcb=63/0)...
I (16676) espnow_vid: HELLO retry on Ch 11 (fixed_ch fallback; send=ESP_ERR_ESPNOW_NO_MEM tcb=1885/1882/3 s=0 rcb=63/0)...
I (58716) espnow_vid: HELLO retry on Ch 11 (fixed_ch fallback; send=ESP_ERR_ESPNOW_NO_MEM tcb=1885/1882/3 s=0 rcb=63/0)...
```

Freeze with live Wi-Fi task (`0.1%` CPU) and climbing `rcb` (`s3_nonotify_test.log`, same app family, IDF 6.1.1):

```text
I (4723) espnow_vid: CAM TX [HT40 MCS7S Ch1 480p Q32 RS(8,4)D2]: 0.0 FPS (stale=5, f=0.0/8.5KB) | 0.00 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=78.0 fec=0 reasm_p95=31ms | cap=0.0/0.0ms tx=120.8/121.0ms | tcb=697/696/1 s=0 rcb=25/0
I (7157) espnow_vid: SIMD_TASK[VID_TX] idle=98.4% top=cam_tx:1.5%,cam_task:0.8%,cam_cap:0.4%,async_log:0.3% | stk=ipc1:540B | wifi=0.1%/4536B | heap=free=7910K/min=7879K/largest=7808K
W (8977) espnow_vid: TX stalled (>4s, stale=5, ok=0, fail=0, inflight=20) -> re-negotiating on Ch 11
```

### Full-app A/B (`build_s3_tx_v54_stagec` vs `build_s3_tx_v6_stagec`)

IDF 6.1.1 with `high_wm=6` + `STATIC_TX_BUFFER=16` froze 607 ms after arming TX watermarks (`I (2871)` → `I (3478)`):

```text
I (693) wifi:wifi firmware version: 5bb751d
I (695) wifi:Init static tx buffer num: 16
I (2823) espnow_vid: LINK UP! Ch 1 (HT40, sec=1) | Rate=HT40 MCS6L | TX=19.5dBm | RX_RSSI=-36dBm
I (2871) espnow_vid: TX watermarks: high_wm=6 low_wm=3
I (3478) espnow_vid: CAM TX [HT40 MCS6L Ch1 720p Q34 RS(8,3)D2]: 24.8 FPS (stale=1, f=21.3/21.4KB) | 4.32 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=0.0 fec=0 reasm_p95=0ms
I (3990) espnow_vid: CAM TX [HT40 MCS7L Ch1 720p Q34 RS(8,3)D2]: 0.0 FPS (stale=4, f=0.0/21.4KB) | 0.00 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=14.0 fec=0 reasm_p95=0ms
I (4511) espnow_vid: CAM TX [HT40 MCS7S Ch1 720p Q34 RS(8,3)D2]: 0.0 FPS (stale=4, f=0.0/21.4KB) | 0.00 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=0.0 fec=0 reasm_p95=0ms
W (7728) espnow_vid: TX stalled (>4s, stale=4, ok=0, fail=0, inflight=9) -> re-negotiating on Ch 11
```

IDF 5.4.5 stage C (same app, `high_wm=20 low_wm=12`, static TX 16) ran 70 s without a permanent wedge:

```text
I (670) app_init: ESP-IDF:          v5.4.5
I (710) wifi:wifi firmware version: f0e6f40
I (2834) espnow_vid: TX watermarks: high_wm=20 low_wm=12
I (69796) espnow_vid: CAM TX [HT40 MCS7S Ch1 480p Q32 RS(8,4)D2]: 30.0 FPS (stale=0, f=9.0/9.0KB) | 2.21 Mbps | PER=0.0% | pwr=19.5dBm | rx_fps=9.9 fec=0 reasm_p95=4ms
```
