# SPDX-License-Identifier: Apache-2.0
# Linux RX, Fragment-Level Macro-Diversity Aggregator & VRRP+Warm-VICE Election

## Architecture (Fragment-Level Macro-Diversity + VRRP Warm-VICE)

```
RX Node 0 (X390 / Radxa monitor or C6/Pi bridge) --DIV1 mcast 239.255.57.1:5700--> +--> MASTER (sub=1, emit=1 -> MJPEG)
RX Node 1 (Pi Zero 2 W RPINOW / USB monitor)     --DIV1 mcast 239.255.57.1:5700--> +--> VICE   (sub=1, emit=0, hot 2-frame slot)
                                                 <--DIV_HB v2 239.255.57.1:5701-->      BACKUP (sub=0, idle until promoted)
```

- **Zero TX changes** on ESP32-S3 or P4+C5; **0% extra RF airtime**.
- **2-frame sliding window (`PI_RX_FRAME_SLOTS = 2`)** absorbs LAN/USB inter-RX skew so a slower branch can still complete or RS-recover frame `N` after a faster branch starts frame `N+1`.
- **Merged RS decode (`fec_rs_decode` / `fec_rs2_decode`):** Unique data and parity chunks from all RX nodes merge before Cauchy `RS(K,M)` / legacy `RS(K,2)` decode.
- **VRRP-style Election + Warm Vice (`pi_rx_elect.h` / `pi_rx_elect.c`):**
  - Zero quorum requirement (works cleanly for `N = 2..8` and `N = 1`).
  - **28-byte `DIV_HB` v2 wire format** with non-zero 32-bit per-process `instance_id` boot token (eliminates 8-bit collision risk, re-admits rebooted nodes even if `seq=1` is lost, and blocks replayed pre-handoff / startup frames from handed-off instances).
  - Priority (`--agg-prio`): defaults to `100` in `agg`/`elect` and `0` in `forward` (no automatic hardware detection; set explicitly per host — recommended `X390=200 > Radxa Zero 3W=150 > Pi 3A+=100 > Pi Zero 2 W=50`, `0` = forward-only). Tie-break: lowest `--node-id`.
  - **Non-preemptive (sticky) by default:** A higher-priority node booting/rejoining enters as warm `VICE` without interrupting live FPV output (`--preemptive` overrides).
  - **Fast strictly monotonic failover:** `VICE` promotes after `300 ms` (`3` missed `100 ms` `MASTER` heartbeats) — or immediately on graceful `DIV_HB` `HANDOFF` (`SIGINT`/`SIGTERM`/`EPIPE`). `BACKUP`s use strictly monotonic skew `350 ms + (255 - prio)*8 + node_id` so higher priority strictly beats lower priority for every custom priority `1..255`.
  - **Dynamic `DIV1` multicast membership + interface control:** Only `MASTER` and warm `VICE` join `239.255.57.1:5700` (with `IP_MULTICAST_ALL=0` isolation and `--mcast-if <lan_ip>` for multi-homed hosts); `VICE` decodes muted and unmutes on promotion with zero forwarder reconfiguration.
  - **RF Feedback Leader (`rf_leader_id`):** `MASTER` elects one `--rf-tx-cap` node (weakest-RX loss with `+2.0%` hysteresis) to avoid duplicate `VID_MSG_FEEDBACK` transmissions.
- **Per-RX contribution stats (`PI_RX_AGG` + `PI_RX_NODE[id]`):** Reports merged `ok`, `drop`, `div_saved`, `fec`, `dup`, plus per-node `rssi`, `pkts`, `d_uniq`/`d_dup`, `p_uniq`/`p_dup`, `excl`, `fin`, `solo`, and `fec_trig`.

## 720p60 Pi Zero 2 W / Radxa Zero 3W Notes

- **Pi Zero 2 W (`BCM43430/2`):** 2.4 GHz **HT20-only** silicon; stock `brcmfmac` uses RPINOW `nl80211` `CMD_REGISTER_FRAME` (use `rx_udp_forwarder.py` to stream `DIV1` chunks to `239.255.57.1:5700` and `DIV_HB` v2 presence to `239.255.57.1:5701`).
- **Radxa Zero 3W (`RK3566` + `AIC8800D80`):** Monitor mode requires patched `aic8800` DKMS; `h264_rkmpp`/`mjpeg_rkmpp` (BSP kernel) handles 720p60 decode easily.
- **Channel 13 HT20 lock (monitor-capable interfaces):**

```bash
sudo iw reg set JP
sudo iw dev wlan0 interface add wlan0mon type monitor
sudo ip link set wlan0mon up
sudo iw dev wlan0mon set channel 13 HT20
```

## Build & Host Tests

```bash
cd tools/pi-rx
make test
make test-san
make
```

## Run Examples

```bash
# 1. Standalone monitor RX (single receiver, merged Cauchy RS decode)
sudo ./pi_rx --mode rx -i wlan0mon -g 1 -o stdout --latest-only | ffplay -f mjpeg -

# 2. Forward-only RX node sending DIV1 + 1 Hz DIV_HB v2 to LAN multicast
sudo ./pi_rx --mode forward --elect -i wlan0mon --node-id 2 --rf-tx-cap --channel 13 --mcast-if 192.168.1.118

# 3. Elected MASTER/VICE hub on X390 (prio 200) and Radxa Zero 3W (prio 150)
./pi_rx --mode elect --node-id 0 --agg-prio 200 --mcast-if 192.168.1.50 -g 1 -o udp --udp-host 127.0.0.1 --udp-port 5600
./pi_rx --mode elect --node-id 1 --agg-prio 150 --mcast-if 192.168.1.60 -g 1 -o udp --udp-host 127.0.0.1 --udp-port 5600
```

## Implemented vs. Stub

- **Implemented:** `pi_rx_core.h/.c` (Radiotap RSSI + ESP-NOW v1/v2 chained `0xDD` extraction, CRC `BCST` parser + group/stream filter, `DIV1` UDP wire, 2-frame dedup + merged Cauchy `RS(K,M)` / `RS(K,2)` decode, monotonic output gate, TX-reboot auto-resync, per-radio RF loss tracker, per-RX stats), `pi_rx_elect.h/.c` (28B `DIV_HB` v2 multicast election with 32-bit `instance_id`, strictly monotonic custom-priority failover, non-preemptive sticky master, warm `VICE` dynamic `DIV1` subscription, 300 ms failover + graceful handoff, split-brain heal, LBP RF-leader election with hysteresis), `pi_rx_main.c` (`--mcast-if`, `IP_MULTICAST_ALL=0`, `SIGPIPE` clean handoff, `poll()` error handling, strict CLI validation), `rx_udp_forwarder.py`, C + Python host unit tests, `Makefile`.
- **Stub / Deferred:** Active leader-feedback / remote-cfg / OTA TX over monitor injection (`--leader-fb` logs a stub notice) and HTTP MJPEG server.
