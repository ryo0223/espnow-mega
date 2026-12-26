# espnow_mega_core

Core link-control, reliability, SIMD FEC, MoQ-Now Lite / open-loop broadcast transport, authentication, and wireless OTA modules for high-throughput ESP-NOW v2.0 links on ESP-IDF.

Most modules are pure C with no ESP-IDF dependency and can be compiled and unit-tested directly on a host toolchain.

## Tested Targets & Requirements

- **ESP-IDF:** `>= 5.4` (dual-tested on v5.4.5 and v6.1.1)
- **Targets:** `esp32s3`, `esp32c6`, `esp32c3` (hardware-verified on `esp32s3`, `esp32c6`; ESP32-C3 is HT20-only and supported as a passive broadcast / null-sink RX)
- **License:** Apache-2.0

## Layout

```text
components/espnow_mega_core/
├── CMakeLists.txt
├── Kconfig
├── idf_component.yml
├── LICENSE
├── include/          # Public headers
└── src/              # Implementations (including arch/esp32s3/ PIE SIMD)
```

## Modules

| Header | Scope | Role |
| --- | --- | --- |
| `rate_ctrl.h` | Pure C | MCS/legacy rate ladder adaptation with probe/cap hysteresis and one-shot CCA / RETRY / TPC-probe regime hints (`rate_ctrl_note_cca_regime`, `rate_ctrl_note_retry_regime`, `rate_ctrl_note_tpc_probing`) |
| `chan_select.h` | Pure C | Promiscuous airtime + BSS Load IE scoring and runtime channel retreat |
| `mega_vec.h` | Pure C + S3 PIE asm | Accelerated `GF(2^8)` vector kernels (`xor_acc`, `gf256_mul_acc`, `gf256_mul_acc2`): ESP32-S3 128-bit PIE SIMD assembly backend (`esp32s3_pie`) and portable 4-bit nibble-LUT backend (`c_opt`) |
| `fec_rs2.h` | Pure C | Cauchy Reed-Solomon `RS(K, M)` over `GF(2^8)`, accelerated transparently by `mega_vec` |
| `bench_fec.h` | Pure C | Streaming interleaved `RS(K, M)` TX/RX framing helper with metadata-only reset |
| `moq_now.h` | Pure C | MoQ-Now Lite: zero-heap IP-less Track/Group/Object/Priority/TTL/Catalog broadcast transport with 0-RTT late join, priority preemption, and `fec_rs2` + `vid_pacing` reuse |
| `bcast_beacon.h` | Pure C | Open-loop multi-receiver broadcast: 1 Hz `"BCST"` v1/v2 beacon (28 B / 52 B signed, domain `BCST-BCN`), IEEE CRC-32, group/stream filter with `FVI2.reserved` group tag, and `"BSTS"` v1/v2 RX stats (52 B / 76 B signed, domain `BCST-STS`) |
| `bcast_adapt.h` | Pure C | Leader-feedback adaptive broadcast FEC/pace controller (FEC `M` `2 -> 4`, bursty-loss pace `220/400/700 µs` within the `33.3 ms` frame budget, MCS-down signal, leaderless decay) |
| `vid_pacing.h` | Pure C | Adaptive TX inter-packet pacing |
| `link_obs.h` | Pure C | Epoch airtime-inflation classifier (CLEAN / RETRY / CCA) and dynamic RTT probe cadence |
| `rx_fb_trig.h` | Pure C | Periodic + burst-triggered rate-limited RX feedback helper |
| `mega_auth.h` | Pure C | FIPS 180-4 SHA-256, RFC 2104 HMAC-SHA256, 64-entry anti-replay window |
| `ota_proto.h` | Pure C | Pipelined ESP-NOW OTA framing, AIMD window, table CRC-32, auth trailers, wall-clock BEGIN/COMMIT retry scheduler |
| `remote_cfg.h` | Pure C | Versioned remote-config wire protocol (optional HMAC-SHA256 auth), app-mode op (`SET_APP_MODE`), immediate sleep op (`SLEEP_NOW`), RX peer resolution/bonding |
| `tx_tpc.h` | Pure C + IDF | Near-range transmit power control with hysteresis and collapse revert |
| `ota_mgr.h` | IDF | Dual-partition OTA RX/TX manager, 64 KB block-skip pre-erase, rollback, BEGIN/COMMIT retry loops |
| `ota_service.h` | Pure C + IDF | Shared OTA RX worker task and `rt_cfg` console TX hook / peer-rate-restore registration |
| `espnow_mega_send.h` | IDF | `espnow_mega_send()` wrapper that serializes `esp_now_send()` with `g_wifi_global_lock` (ESP-IDF #19405/#19783 WA) and reports lock state |
| `rt_cfg.h` | Pure C + IDF | NVS-backed runtime config (`fixed_ch`, `peer`, `last_peer`, `app_mode`), auth Kconfig init, serial console parser (including `sleep now` / `remote sleep now`) |
| `idle_sleep.h` | Pure C + IDF | Wake-window idle deep-sleep state machine, `idle_sleep_resolve_now_sec()`, and deep-sleep entry helper |
| `simd_ab_metrics.h` | Pure C + IDF | Periodic `SIMD_AB` A/B telemetry (backend, throughput, FreeRTOS CPU %, `esp_driver_tsens` die temp, FEC encode/decode timing) |
| `async_log.h` | Pure C + IDF | Non-blocking SPSC telemetry log ring for TX hot loops |
| `hw_debug_stats.h` | IDF (`SOC_WIFI_HE_SUPPORT`) | Optional Wi-Fi HE MAC/PHY TX/RX counter dumps (default off) |

## Kconfig Options

All options live under **Component config → ESP-NOW Mega Core**:

- `CONFIG_ESPNOW_MEGA_TPC` (default `y`): Enable near-range adaptive TPC.
- `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` (default `""`): Optional 256-bit pre-shared key (64 hex chars) for HMAC-SHA256 authentication on `remote_cfg` and `ota_proto` control frames.
- `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED` (default `y`): Reject unauthenticated legacy `remote_cfg` v1 and unsigned OTA control frames when a PSK is configured.
- `CONFIG_ESPNOW_MEGA_SIMD` (default `y`, depends on `IDF_TARGET_ESP32S3 || IDF_TARGET_ESP32P4`): Enable architecture-specific PIE SIMD kernels in `mega_vec`.
- `CONFIG_ESPNOW_MEGA_SIMD_FORCE_C` (default `n`, depends on `ESPNOW_MEGA_SIMD`): Force the portable `c_opt` backend instead of ESP32-S3 PIE SIMD assembly in `mega_vec` (for A/B benchmarking on ESP32-S3).
- `CONFIG_ESPNOW_MEGA_SIMD_STATIONARY` (default `n`, depends on `ESPNOW_MEGA_SIMD`): Enable the experimental 2-output output-stationary `GF(2^8)` PIE lincomb kernel on ESP32-S3.
- `CONFIG_ESPNOW_MEGA_AB_METRICS` (default `y`): Enable periodic `SIMD_AB` CPU/temperature/FEC timing telemetry lines.
- `CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG` (default `n`, depends on `SOC_WIFI_HE_SUPPORT`): Enable Wi-Fi HE MAC/PHY debug statistics. Leave disabled during throughput measurements because per-frame hooks add ISR overhead.
- `CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA` (default `y`, depends on `SOC_WIFI_SUPPORTED`): Serialize `esp_now_send()` with `g_wifi_global_lock` (ESP-IDF #19405/#19783 WA). All `esp_now_send()` calls in the application should go through `espnow_mega_send()`.

## Integration Notes

- **ESP-NOW send serialization (`espnow_mega_send`):** `libnet80211.a`'s `ieee80211_post_hmac_tx()` inserts into `s_tx_cacheq` without holding `g_wifi_global_lock` (confirmed via disassembly in ESP-IDF v5.4.5 and v6.1.1; see `espressif/esp-idf#19405` and `#19783`). With `CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA=y` (default, gated on `SOC_WIFI_SUPPORTED`), `espnow_mega_send()` wraps `esp_now_send()` in the recursive `g_wifi_global_lock` mutex on Wi-Fi-capable targets for both IDF 5.4.x and 6.x, eliminating the dual-core ESP32-S3 permanent TX callback freeze. **Rule:** all `esp_now_send()` calls in the binary should go through `espnow_mega_send()` to avoid AB-BA lock-order inversion between `g_wifi_global_lock` and `g_espnow_lock`. Call only from FreeRTOS task context (never from an ISR or while holding a spinlock/critical section). `espnow_mega_send_global_lock_active()` reports whether the workaround is enabled and `g_wifi_global_lock` is non-NULL, and `espnow_mega_send_lock_ptr()` returns the resolved mutex pointer for boot logging.
- **SIMD FEC (`mega_vec`) & A/B metrics (`simd_ab_metrics`):** `fec_rs2` automatically dispatches `GF(2^8)` vector operations through `mega_vec` (`esp32s3_pie` on ESP32-S3 unless `CONFIG_ESPNOW_MEGA_SIMD_FORCE_C=y`; `c_opt` on ESP32-C6 and host builds). To measure CPU % in `SIMD_AB` telemetry, enable `CONFIG_FREERTOS_USE_TRACE_FACILITY=y` and `CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y` (pre-configured in `espnow-mega-unified/sdkconfig.defaults`).
- **MoQ-Now Lite (`moq_now`):** Pure-C, zero-heap TX priority scheduler (`moq_now_tx_t`, `13,760 B` including shared parity cache) and multi-track RX reassembler (`moq_now_rx_t`, `4,600 B`, caller-provided per-track object buffers). Supports up to 8 tracks, 28 B `"MQ"` header (`1,442 B` max payload), Track 0 `"MCAT"` catalog carousel, 0-RTT late join (`require_key_sync=true`), per-packet priority preemption, TTL expiry, and Cauchy RS + `D=2` burst interleave via `fec_rs2`.
- **Open-loop broadcast (`bcast_beacon` / `bcast_adapt`):** 1 Hz `"BCST"` beacon (`bcast_beacon_encode` / `decode`, v2 signed via `encode_auth` / `decode_ex` with domain `BCST-BCN` and `mega_auth` anti-replay) advertises group/stream, channel/BW, rung, FEC, and pacing; RX filters `FVI2` chunks via `bcast_group_chunk_tag()` / `bcast_chunk_group_matches()`. Optional `"BSTS"` RX stats packets (`bcast_rx_stats_*`, domain `BCST-STS`) feed TX logs, and `bcast_adapt_update()` adapts FEC `M` and pace from leader feedback. HT20-only receivers require forcing TX to HT20 (`VIDEO_BCAST_FORCE_HT20`). Linux macro-diversity aggregation/election lives in `tools/pi-rx/` (`DIV1` 20 B UDP envelope, `DVHB` v2 28 B heartbeats).
- **Immediate deep sleep (`sleep now` / `remote sleep now`):** `REMOTE_CFG_OP_SLEEP_NOW` (`12`) and local `sleep now [<10..3600>]` resolve sleep duration via `idle_sleep_resolve_now_sec()` (explicit arg → NVS `sleep` timeout → default `15 s`) without overwriting NVS. Applications pause TX (and call `esp_camera_deinit()` on Video TX), send ACK + 150 ms wait on remote trigger, then call `idle_sleep_enter_now()`.
- **Rate-control regime hints:** `link_obs` classifies each 500 ms epoch; pass `rate_ctrl_note_cca_regime()`, `rate_ctrl_note_retry_regime()`, and `rate_ctrl_note_tpc_probing()` before `rate_ctrl_step_ex()` to suppress false soft-cap/goodput-reversal strikes under external CCA bursts or experimental TX power-backoff.
- **Peer resolution & bonding:** `remote_cfg_resolve_rx_peer_ex()` resolves the RX `remote_cfg`/OTA peer as explicit NVS or non-placeholder Kconfig → linked peer → bonded `mega_cfg/last_peer` (the Kconfig placeholder `02:00:00:00:00:01` is treated as unset); persist `last_peer` with `rt_cfg_save_last_peer_mac()` on link negotiation and accepted OTA `BEGIN`.
- **Unified app mode:** `rt_cfg_console_configure_app_mode()` enables local `mode` / `remote mode`; `remote_cfg` op `SET_APP_MODE` (`11`) saves `mega_cfg/app_mode` and reboots, and is compiled only under `ESPNOW_UNIFIED_BUILD` (standalone builds return `ERR_UNSUP`).
- **OTA handshake retries:** `ota_proto.h` provides the wall-clock `espnow_ota_ctrl_retry_t` scheduler (`600 ms` BEGIN retry / `15 s` budget, `1 s` COMMIT retry / `12.5 s` budget); `ota_service.cfg.restore_peer_rate` restores the negotiated peer rate after a `6 Mbps` control fallback.
- **OTA pre-erase:** By default, `ota_mgr_confirm_boot_health()` performs a one-time 64 KB block-skip pre-erase of the inactive OTA slot after marking the running slot valid (skipped automatically when flash encryption is enabled). If your application repurposes the inactive OTA slot (for example flash recording), call `ota_mgr_set_preerase_enabled(false)` before `ota_mgr_confirm_boot_health()`.
- **Console task on binary USB-Serial/JTAG roles:** Roles that own USB-Serial/JTAG for binary host framing (such as `espnow-live-video` RX and `examples/still-photo-test` RX) **can** call `rt_cfg_console_start()`, provided they (1) install the driver first via `usb_serial_jtag_driver_install()` before calling `rt_cfg_console_start()`, (2) silence background `ESP_LOG` (`esp_log_level_set("*", ESP_LOG_NONE)`) so unsolicited logs do not corrupt binary framing (`rt_cfg` replies bypass `ESP_LOG` and write directly to USB-Serial/JTAG only in response to host commands), and (3) pause binary USB frame output while `ota_service_tx_active()` or a remote-config request is in flight.
- **Public vs. private dependencies:** Only `ota_mgr.h` and `rt_cfg.h` include ESP-IDF headers (`esp_err.h`, `esp_ota_ops.h`, `esp_partition.h`, `esp_now.h`); `tx_tpc.h` includes `sdkconfig.h` under `ESP_PLATFORM`. All other dependencies (including `esp_driver_tsens` for `simd_ab_metrics`) are declared in `PRIV_REQUIRES`.

## Host Unit Tests

From the repository root:

```sh
make test && make test-san && make clean
```

## Publishing Check

Before uploading to the ESP-IDF Component Registry:

```sh
compote component pack --project-dir components/espnow_mega_core --name espnow_mega_core
```
