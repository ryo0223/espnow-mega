# Changelog

All notable changes to `espnow-mega` are documented in this file.

## Unreleased (`main`, 2026-12-24)

### Added
- **SIMD-accelerated `GF(2^8)` FEC (`mega_vec`)**:
  - Added `mega_vec.h`, portable `c_opt` nibble-LUT + word-wide XOR backend (`mega_vec_c.c`), and ESP32-S3 128-bit PIE SIMD assembly backend (`arch/esp32s3/mega_vec_s3.c`, `mega_vec_s3.S`) featuring 2× unrolled `ee.xorq`, Anvin parallel `xtime` bit-slice GF(256) multiply-accumulate, and 2-way simultaneous scan (`mega_vec_s3_gf256_mul_acc2_{aligned,unaligned}`).
  - Wired `mega_vec` into `fec_rs2.c`, accelerating all Cauchy `RS(K, M)` encode/decode paths (measured up to `49.0×` on `RS(12,1)`, `9.1×` on `RS(10,2)`, and `5.2×` on `RS(8,4)` on ESP32-S3 PIE; up to `5.0×` on ESP32-C6 `c_opt`).
  - Added Kconfig `CONFIG_ESPNOW_MEGA_SIMD_FORCE_C` (default `n`) to force the portable `c_opt` backend on ESP32-S3 for A/B profiling.
  - Added standalone microbenchmark firmware [`examples/simd-step0-bench/`](examples/simd-step0-bench/).
- **SIMD A/B runtime metrics (`simd_ab_metrics`)**:
  - Added `simd_ab_metrics.h` / `simd_ab_metrics.c` and Kconfig `CONFIG_ESPNOW_MEGA_AB_METRICS` (default `y`) emitting `SIMD_AB[...]` telemetry every 2 s (backend name, throughput, CPU %, die temperature via `esp_driver_tsens`, and FEC encode/decode timing). Suppressed during Video RX binary MJPEG streaming; active under `CONFIG_VIDEO_RX_NULL_SINK=y`.
- **MoQ-Now Lite (`moq_now`)**:
  - Added pure-C, zero-heap IP-less Media-over-QUIC-inspired broadcast transport core (`moq_now.h` / `moq_now.c`) and host unit test suite (`tests/test_moq_now.c`, passing `-Wall -Wextra -Werror -O2` and ASan/UBSan).
  - Supports 28 B `"MQ"` wire header (`1,442 B` max payload = `98.1%` of 1,470 B ESP-NOW v2.0 MTU), up to 8 tracks (`0..7`), Group/Object/Priority/TTL semantics, Track 0 `"MCAT"` catalog carousel (`166 B`), 0-RTT late join (`KEY_OBJ` sync), per-packet priority preemption (zero inter-track HoL), `replace_older_on_track`, and direct reuse of `fec_rs2` (Cauchy RS + `D=2` burst interleave) and `vid_pacing`.
- **Open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX`, `bcast_beacon`, `bcast_adapt`)**:
  - Added 1 Hz `BCST` beacon v1 (28 B) / v2 (52 B, 24 B `mega_auth` trailer, domain `BCST-BCN`) carrying group/stream IDs, channel/BW, active rung, FEC `(K, M, D)`, and pacing; passive RX nodes join from the beacon (or fixed channel), filter by group/stream via the `FVI2.reserved` low-8 group tag, and decode with zero RF transmission. An optional designated leader RX may send unicast `FEEDBACK` while all other receivers remain silent.
  - Added `VIDEO_BCAST_FORCE_HT20` and `sdkconfig.defaults.esp32c3` (ESP32-C3 HT20-only receiver support, `VIDEO_RX_NULL_SINK` works on C3/C6/S3), plus `esp32c3` in the component targets.
  - Added low-rate `BSTS` RX stats packets (52 B plain / 76 B signed, domain `BCST-STS`, default off with `VIDEO_BCAST_STATS_TX_SEC=0`), optional NVS snapshot (`VIDEO_BCAST_STATS_NVS`), and video RX console command `bstats [show|hist|nvs|clear]` (RAM counters, 1 s history ring, NVS dump).
  - Added adaptive broadcast FEC/pace controller (`bcast_adapt`, leader-feedback driven): FEC `M` steps `2 -> 3 -> 4` at `>= 70%` of `M` expected losses/block and steps down at `< 30%` sustained with hysteresis/dwell; pace widens `220 -> 400 -> 700 us` only on bursty loss (`max_loss_run >= 2`), capped so frame spread stays inside the `33.3 ms` 30 FPS budget; MCS-down signal only at `M = 4` + max pace with residual drops; decays to `RS(8,2) D2 / 220 us` when leaderless and holds max TX power while a leader is active.
  - TX auto-learns a peer MAC (RAM-only) from feedback/remote-config/OTA frames when `CONFIG_PEER_MAC` is the placeholder; RX feedback adds `rx_max_loss_run` burstiness telemetry.
- **Linux macro-diversity RX (`tools/pi-rx/`)**:
  - Added fragment-level macro-diversity aggregator (`pi_rx_core.h` / `pi_rx_core.c`): Radiotap RSSI capture, ESP-NOW v1/v2 chained `0xDD` extraction, CRC-checked `BCST` parsing with group/stream filter, 20 B `DIV1` UDP envelope (default `239.255.57.1:5700`), 2-frame sliding window for inter-RX skew, dedup, merged Cauchy `RS(K, M)` / `RS(K, 2)` decode across nodes, monotonic output gate, TX-reboot auto-resync, and per-node/per-RX stats.
  - Added VRRP-style election + warm `VICE` (`pi_rx_elect.h` / `pi_rx_elect.c`): zero-quorum `N = 2..8` operation, configurable `--agg-prio` priority tiers, sticky non-preemptive default (`--preemptive` override), 100 ms `DVHB` v2 master heartbeats (`239.255.57.1:5701`), 300 ms `VICE` promotion or graceful `HANDOFF`, strictly monotonic backup skew, 32-bit `instance_id` boot token, dynamic `DIV1` multicast membership (`IP_MULTICAST_ALL=0`), and a `--rf-tx-cap` RF feedback leader with `+2.0%` loss hysteresis.
  - Added `rx_udp_forwarder.py` (DIV1 + DIV_HB v2), `pi_rx_main.c` CLI, [`tools/pi-rx/README.md`](tools/pi-rx/README.md), and C/Python host test suites (`make -C tools/pi-rx test && make -C tools/pi-rx test-san`).
- **Immediate deep sleep (`sleep now` / `remote sleep now`)**:
  - Added local `sleep now [<10..3600>]` console command and remote `remote sleep now [<10..3600>]` (`REMOTE_CFG_OP_SLEEP_NOW = 12`, v1 plaintext and `mega_auth` v2 HMAC-SHA256) across `bench`, `video`, and `still` modes (TX & RX).
  - Duration resolves via `idle_sleep_resolve_now_sec()` in priority order: explicit arg (`10..3600 s`) → NVS saved `sleep` timeout → default `IDLE_SLEEP_WAKE_PERIOD_S` (`15 s`), without modifying the NVS `sleep` setting. Pauses TX (and deinitializes the camera on Video TX), sends ACK + 150 ms grace wait on remote triggers, then enters deep sleep.

### Fixed
- **Video TX FPS display**: Added `vid_adapt_compute_tx_fps()` to divide 500 ms epoch `frames_sent` by `dt_sec` and print `%.1f FPS`, fixing the halving bug where `30 FPS` displayed as `15–16 FPS`.
- **Non-saturated video down-probe suppression**: Added `vid_adapt_rate_ctrl_goodput_mbps()` so goodput is passed to `rate_ctrl_step_ex()` only on actual congestion/loss (`stale_drops > 0 || per_pct >= 2.0f`), returning `0.0f` when clean/unsaturated to prevent false `HT20 MCS7L -> MCS5L` down-probes at ~5 Mbps 720p30.
- **Video HT40 promotion alignment**: Enabled `allow_ht40 = true` on Video TX and aligned C6 RX channel hop with `WIFI_BW_HT40` + `chan_select_ht40_secondary(s_agreed_ch, true)` so links starting in HT20 (initial SNR < 32 dB) can promote to HT40 via `RATE_ACT_BW_UP` without RX bandwidth mismatch.
- **`bench_fec` reset overhead**: Switched `bench_fec` reset to metadata-only clearing, avoiding unnecessary large payload `memset` calls.
- **OTA host `ota bpush` begin**: `OTA_BEGIN` (including flash pre-erase) now runs in a dedicated `ota_bpush` task so long erases no longer block the USB-Serial/JTAG console; `OTA_HOST_BREADY` / `OTA_HOST_ERR` are emitted when begin completes (via `rt_cfg_console_notify_bpush_begin_done()`), and concurrent pushes are rejected with `OTA_HOST_ERR BUSY`.
- **Video dynamic quality**: 480p (`VGA`) fallback now recovers directly to 720p after 6 clean epochs (3 s) when TX rung `>= 7` and RX FPS `>= 18 FPS`.
- **`tools/pi-rx` build**: `Makefile` now links `mega_vec_c.c` alongside `fec_rs2.c`, fixing host test/binary link errors introduced by the SIMD `mega_vec` merge.

---

## v0.1.0 (2026-12-23)

- **Unified firmware (`espnow-mega-unified/`)**: Combined `bench`, `live-video`, and `still-photo` into a single ~`941 KB` image (`940,848 B` ESP32-C6 / `941,776 B` ESP32-S3, ~`48%` of the `1.92 MB` OTA slot), switchable at runtime via `mode bench|video|still|reset` or `remote mode ...` (persisted in NVS `mega_cfg/app_mode`) without reflashing.
- Hardware-verified wireless OTA, all local/remote mode switches, 720p video at ~`30 FPS`, and QXGA still photo (`187.9 KB` in `81 ms`, `19.00 Mbps`, PER `0%`).

---

## v0.0.5 (2026-12-23)

- **Rate control**: Added CCA-regime-aware soft-cap handling (`LINK_OBS_CCA` / `rate_ctrl_note_cca_regime`) so external interference bursts no longer lock the link below MCS7 for tens of seconds; decoupled TPC probing (`tx_tpc_is_probing`) from rate-control cap strikes.
- **OTA**: Hardened `OTA_BEGIN`/`OTA_COMMIT` handshake to survive saturated TX queues (`600 ms` BEGIN retry / `15 s` wall-clock budget, pre-erase progress ACK with `4 s` retry defer, `6 Mbps` fallback after 5 unanswered attempts, `1 s` COMMIT retry / `12.5 s` budget, lost-ACK recovery, peer-rate restore).
- **Remote/console**: Added `SET_APP_MODE` (`11`), unified RX peer resolution (`explicit → linked → last_peer`, treating `02:00:00:00:00:01` as unset), `last_peer` NVS bonding across reboots, and robust console handling (`ota ping` → `OTA_HOST_PONG`, fast `BAD_CMD`).
- **Still photo**: Fixed ACK timing race (cached/resent ACKs by `photo_id`) and added post-OTA/dead-link re-handshake with rendezvous fallback.

---

## v0.0.4 (2026-12-20) & Follow-Up (`2026-12-21`)

- Reached `33.16 Mbps` avg / `45.48 Mbps` max at 1 m (`60 s`) and `30.11 Mbps` avg / `36.23 Mbps` max at 5 m (`60 s`) with uncapped adaptive rate control, TPC, and Cauchy `RS(K, M)` FEC.
- Added `mega_auth` (HMAC-SHA256 + 64-entry anti-replay window) for `remote_cfg` v2 and `ota_proto` control frames, cross-channel handshake TPC seeding, smart 64 KB block-skip OTA pre-erase (`285–306 KB/s` warm e2e), and `33.24 Mbps` 5-minute 1 m average (`0` `fec_recov`).

---

## v0.0.3 (2026-12-19)

- Extracted shared `espnow_mega_core` ESP-IDF component, coordinated near-range TPC (`CONFIG_ESPNOW_MEGA_TPC`), learned soft-cap + down-probe rate adaptation, and `31.72 Mbps` avg / `35.68 Mbps` max at 5 m (`HT40 MCS5L` capped).

---

## v0.0.2 (2026-12-18)

- Added promiscuous airtime + 802.11e/k BSS Load IE automatic channel selection, 13-rung LGI-first rate ladder, and `4.2×` 5 m throughput improvement over `v0.0.1` in identical RF conditions.
