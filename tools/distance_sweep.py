#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Distance-sweep CSV logger & summarizer for esp32-p2p-bench.

Reads `CSV,...` telemetry lines from a serial port (--port) or saved log file
(--input), appends distance/environment/mode metadata, writes a merged CSV,
and prints per-run summary metrics (goodput, PER, RTT p50/p95/p99, RSSI, MCS).
"""
import argparse
import collections
import csv
import os
import statistics
import sys
import time

CSV_FIELDS = [
    "distance_m",
    "env",
    "mode",
    "uptime_ms",
    "ch",
    "bw",
    "mcs",
    "goodput_mbps",
    "ok",
    "fail",
    "per_pct",
    "rtt_p50_us",
    "rtt_p95_us",
    "rtt_p99_us",
    "rssi_dbm",
    "snr_db",
    "tx_pwr_dbm",
    "action",
    "probe_ok",
    "probe_fail",
]


def parse_csv_line(line: str, distance_m: float, env: str, mode: str) -> dict | None:
    line = line.strip()
    if not line.startswith("CSV,"):
        return None
    parts = line.split(",")
    if len(parts) not in (16, 18):
        return None
    try:
        return {
            "distance_m": f"{distance_m:.1f}",
            "env": env,
            "mode": mode,
            "uptime_ms": int(parts[1]),
            "ch": int(parts[2]),
            "bw": parts[3].strip(),
            "mcs": parts[4].strip(),
            "goodput_mbps": float(parts[5]),
            "ok": int(parts[6]),
            "fail": int(parts[7]),
            "per_pct": float(parts[8]),
            "rtt_p50_us": int(parts[9]),
            "rtt_p95_us": int(parts[10]),
            "rtt_p99_us": int(parts[11]),
            "rssi_dbm": int(parts[12]),
            "snr_db": int(parts[13]),
            "tx_pwr_dbm": float(parts[14]),
            "action": parts[15].strip(),
            "probe_ok": int(parts[16]) if len(parts) >= 18 else 0,
            "probe_fail": int(parts[17]) if len(parts) >= 18 else 0,
        }
    except ValueError:
        return None


def iter_lines(port: str | None, baud: int, input_path: str | None, duration_s: float):
    if input_path:
        with open(input_path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                yield line
        return

    import serial  # deferred so offline --input mode works without pyserial

    tools_dir = str(Path(__file__).resolve().parent)
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    from serial_safe import open_serial_safe

    ser = open_serial_safe(port, baudrate=baud, timeout=0.2, serial_mod=serial)
    deadline = time.monotonic() + duration_s if duration_s > 0 else None
    try:
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                break
            raw = ser.readline()
            if raw:
                yield raw.decode("utf-8", errors="replace")
    finally:
        ser.close()


def summarize(rows: list[dict], distance_m: float, env: str, mode: str) -> None:
    if not rows:
        print("[sweep] No CSV rows captured.", file=sys.stderr)
        return
    mbps = [r["goodput_mbps"] for r in rows]
    pers = [r["per_pct"] for r in rows]
    p50s = [r["rtt_p50_us"] for r in rows]
    p95s = [r["rtt_p95_us"] for r in rows]
    p99s = [r["rtt_p99_us"] for r in rows]
    rssis = [r["rssi_dbm"] for r in rows]
    mcs_counts = collections.Counter(f"{r['bw']}:{r['mcs']}" for r in rows)
    top_mcs = ", ".join(f"{k}({v})" for k, v in mcs_counts.most_common(3))

    print(
        f"[sweep] {distance_m:.1f}m | env={env} | mode={mode} | epochs={len(rows)}\n"
        f"  Goodput : avg={statistics.mean(mbps):.2f} Mbps | peak={max(mbps):.2f} Mbps | min={min(mbps):.2f} Mbps\n"
        f"  PER     : avg={statistics.mean(pers):.2f}% | max={max(pers):.2f}%\n"
        f"  RTT (us): med(p50)={statistics.median(p50s):.0f} | med(p95)={statistics.median(p95s):.0f} | max(p99)={max(p99s)}\n"
        f"  RSSI    : min={min(rssis)} dBm | med={statistics.median(rssis):.0f} dBm | max={max(rssis)} dBm\n"
        f"  Top MCS : {top_mcs}"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="espnow-mega distance-sweep CSV logger")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("-p", "--port", help="Serial port (e.g. /dev/ttyACM0)")
    src.add_argument("-i", "--input", help="Offline log file containing CSV,... lines")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("-d", "--distance-m", type=float, required=True, help="Link distance in meters")
    ap.add_argument("--env", default="outdoor-los", help="Environment tag (e.g. outdoor-los, indoor-10ap)")
    ap.add_argument("--mode", default="adaptive", help="Rate mode tag (adaptive or fixed)")
    ap.add_argument("-t", "--duration", type=float, default=30.0, help="Capture duration in seconds (serial mode)")
    ap.add_argument("-o", "--output", default="distance_sweep.csv", help="Output CSV path (appends if exists)")
    args = ap.parse_args()

    file_exists = os.path.exists(args.output) and os.path.getsize(args.output) > 0
    rows: list[dict] = []

    with open(args.output, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        if not file_exists:
            writer.writeheader()
        for line in iter_lines(args.port, args.baud, args.input, args.duration):
            row = parse_csv_line(line, args.distance_m, args.env, args.mode)
            if row:
                writer.writerow(row)
                f.flush()
                rows.append(row)

    summarize(rows, args.distance_m, args.env, args.mode)
    return 0 if rows else 1


if __name__ == "__main__":
    raise SystemExit(main())
