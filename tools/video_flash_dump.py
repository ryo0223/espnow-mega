#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host USB-Serial/JTAG utility for ESP32-C6 Video RX flash burst recording.

Talks to the `record`, `dump`, `erase`, and `rec` console commands on C6 Video RX
using DTR/RTS-safe serial open (tools/serial_safe.py), extracts V2 framed JPEGs
(0xEDFE55AB + 20B header + JPEG payload) from the flash dump, saves them to disk,
and prints FPS / bitrate / frame-size statistics.

Examples:
    # Record 3 seconds to flash, dump frames to ./flash_frames, then erase flash:
    python3 tools/video_flash_dump.py /dev/ttyACM0 --record 3 --out-dir flash_frames --erase

    # Dump an already-recorded flash buffer:
    python3 tools/video_flash_dump.py /dev/ttyACM0 --out-dir flash_frames

    # Pre-erase flash so next `record` starts immediately:
    python3 tools/video_flash_dump.py /dev/ttyACM0 --erase-only
"""

from __future__ import annotations

import argparse
import csv
import pathlib
import re
import struct
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

SYNC_V2 = b"\xab\x55\xfe\xed"
HDR_V2_FMT = "<IIbBHIHH"
HDR_V2_SIZE = struct.calcsize(HDR_V2_FMT)  # 20 bytes after 4-byte sync (24B total)
MAX_FRAME_BYTES = 128 * 1024

RE_DUMP_BEGIN = re.compile(rb"VID_DUMP_BEGIN\s+(\d+)\s+(\d+)\s+(\d+)")
RE_REC_DONE = re.compile(rb"VID_REC_DONE\s+([^\r\n]+)")
RE_ERASE_OK = re.compile(rb"VID_ERASE_OK\s+([^\r\n]+)")
RE_ERR = re.compile(rb"VID_(?:REC|DUMP)_ERR\s+([^\r\n]+)")


def parse_v2_frames(raw: bytes) -> List[Dict[str, Any]]:
    """Parse sequential V2 (24B header + JPEG) frames from a raw flash dump buffer."""
    frames: List[Dict[str, Any]] = []
    pos = 0
    n = len(raw)
    while pos + 4 + HDR_V2_SIZE <= n:
        idx = raw.find(SYNC_V2, pos)
        if idx < 0 or idx + 4 + HDR_V2_SIZE > n:
            break
        hdr_start = idx + 4
        hdr_end = hdr_start + HDR_V2_SIZE
        frame_id, frame_len, rssi, ch, fps_x10, tx_ts_ms, fec_rec, rx_reasm_ms = struct.unpack(
            HDR_V2_FMT, raw[hdr_start:hdr_end]
        )
        if frame_len == 0 or frame_len > MAX_FRAME_BYTES:
            pos = idx + 1
            continue
        jpg_end = hdr_end + frame_len
        if jpg_end > n:
            break
        jpeg = raw[hdr_end:jpg_end]
        frames.append(
            {
                "frame_id": frame_id,
                "frame_len": frame_len,
                "rssi": rssi,
                "ch": ch,
                "fps_x10": fps_x10,
                "tx_ts_ms": tx_ts_ms,
                "fec_rec": fec_rec,
                "rx_reasm_ms": rx_reasm_ms,
                "jpeg": jpeg,
            }
        )
        pos = jpg_end
    return frames


def extract_dump_stream(buf: bytes) -> Tuple[Optional[Dict[str, int]], Optional[bytes]]:
    """Find VID_DUMP_BEGIN <bytes> <frames> <dur_ms> and extract exact binary payload."""
    m = RE_DUMP_BEGIN.search(buf)
    if not m:
        return None, None
    nl = buf.find(b"\n", m.end())
    if nl < 0:
        return None, None
    data_bytes = int(m.group(1))
    frame_count = int(m.group(2))
    duration_ms = int(m.group(3))
    start = nl + 1
    if len(buf) < start + data_bytes:
        return None, None
    meta = {
        "data_bytes": data_bytes,
        "frame_count": frame_count,
        "duration_ms": duration_ms,
    }
    return meta, buf[start : start + data_bytes]


def _read_until_regex(ser: Any, pattern: re.Pattern, timeout_s: float) -> Tuple[Optional[re.Match], bytes]:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(4096)
        if chunk:
            buf.extend(chunk)
            em = RE_ERR.search(buf)
            if em:
                raise RuntimeError(f"Device error: {em.group(0).decode('ascii', errors='replace')}")
            m = pattern.search(buf)
            if m:
                return m, bytes(buf)
    return None, bytes(buf)


def send_record(ser: Any, sec: int, timeout_s: float = 25.0) -> str:
    ser.reset_input_buffer()
    ser.write(f"record {sec}\n".encode("ascii"))
    ser.flush()
    m, _ = _read_until_regex(ser, RE_REC_DONE, timeout_s=max(timeout_s, sec + 18.0))
    if not m:
        raise TimeoutError(f"Timed out waiting for VID_REC_DONE ({sec}s)")
    return m.group(0).decode("ascii", errors="replace").strip()


def send_erase(ser: Any, timeout_s: float = 20.0) -> str:
    ser.reset_input_buffer()
    ser.write(b"erase\n")
    ser.flush()
    m, _ = _read_until_regex(ser, RE_ERASE_OK, timeout_s=timeout_s)
    if not m:
        raise TimeoutError("Timed out waiting for VID_ERASE_OK")
    return m.group(0).decode("ascii", errors="replace").strip()


def send_dump(ser: Any, timeout_s: float = 30.0) -> Tuple[Dict[str, int], bytes]:
    ser.reset_input_buffer()
    ser.write(b"dump\n")
    ser.flush()
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    meta: Optional[Dict[str, int]] = None
    data_start = 0

    while time.monotonic() < deadline:
        chunk = ser.read(4096)
        if chunk:
            buf.extend(chunk)
            if meta is None:
                em = RE_ERR.search(buf)
                if em:
                    raise RuntimeError(f"Device error: {em.group(0).decode('ascii', errors='replace')}")
                m = RE_DUMP_BEGIN.search(buf)
                if m:
                    nl = buf.find(b"\n", m.end())
                    if nl >= 0:
                        meta = {
                            "data_bytes": int(m.group(1)),
                            "frame_count": int(m.group(2)),
                            "duration_ms": int(m.group(3)),
                        }
                        data_start = nl + 1
            if meta is not None and len(buf) >= data_start + meta["data_bytes"]:
                raw = bytes(buf[data_start : data_start + meta["data_bytes"]])
                return meta, raw
    raise TimeoutError(
        f"Timed out waiting for flash dump (meta={meta}, buffered={len(buf)} B)"
    )


def save_frames(
    frames: List[Dict[str, Any]],
    out_dir: pathlib.Path,
    csv_path: Optional[pathlib.Path] = None,
) -> int:
    out_dir.mkdir(parents=True, exist_ok=True)
    saved = 0
    rows: List[List[Any]] = []
    for i, fr in enumerate(frames):
        jpg = fr["jpeg"]
        if len(jpg) >= 2 and jpg[0] == 0xFF and jpg[1] == 0xD8:
            fname = out_dir / f"frame_{i:04d}_id{fr['frame_id']}.jpg"
            fname.write_bytes(jpg)
            saved += 1
            rows.append(
                [
                    i,
                    fr["frame_id"],
                    fr["frame_len"],
                    fr["rssi"],
                    fr["ch"],
                    f"{fr['fps_x10'] / 10.0:.1f}",
                    fr["tx_ts_ms"],
                    fr["fec_rec"],
                    fr["rx_reasm_ms"],
                    fname.name,
                ]
            )
    if csv_path is not None:
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "index",
                    "frame_id",
                    "frame_len",
                    "rssi_dbm",
                    "ch",
                    "rx_fps",
                    "tx_ts_ms",
                    "fec_recovered",
                    "rx_reasm_ms",
                    "filename",
                ]
            )
            w.writerows(rows)
    return saved


def summarize_frames(frames: List[Dict[str, Any]], duration_ms: int) -> str:
    if not frames:
        return f"frames=0 duration_ms={duration_ms}"
    sizes = [fr["frame_len"] for fr in frames]
    total_b = sum(sizes)
    dur_s = max(duration_ms / 1000.0, 1e-3)
    fps = len(frames) / dur_s
    mbps = (total_b * 8.0) / (dur_s * 1e6)
    avg_kb = (total_b / len(frames)) / 1024.0
    min_kb = min(sizes) / 1024.0
    max_kb = max(sizes) / 1024.0
    return (
        f"frames={len(frames)} duration={dur_s:.2f}s eff_fps={fps:.1f} "
        f"throughput={mbps:.2f}Mbps size_kb=avg:{avg_kb:.1f}/min:{min_kb:.1f}/max:{max_kb:.1f}"
    )


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="ESP32-C6 Video RX flash burst record/dump tool")
    ap.add_argument("port", help="Serial device (e.g. /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    ap.add_argument("--record", type=int, default=0, metavar="SEC", help="Record SEC seconds (1..10) before dumping")
    ap.add_argument("--out-dir", type=pathlib.Path, default=pathlib.Path("flash_frames"), help="Output directory for JPEGs")
    ap.add_argument("--csv", type=pathlib.Path, default=None, help="Optional CSV metadata output path")
    ap.add_argument("--erase", action="store_true", help="Erase flash partition after dump")
    ap.add_argument("--erase-only", action="store_true", help="Only erase flash partition (pre-erase for instant record)")
    args = ap.parse_args(argv)

    tools_dir = str(pathlib.Path(__file__).resolve().parent)
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    from serial_safe import open_serial_safe

    with open_serial_safe(args.port, baudrate=args.baud, timeout=0.2) as ser:
        if args.erase_only:
            print(send_erase(ser), flush=True)
            return 0
        if args.record > 0:
            print(f"[flash_dump] Triggering {args.record}s flash recording...", flush=True)
            print(send_record(ser, args.record), flush=True)
        print("[flash_dump] Requesting flash dump...", flush=True)
        meta, raw = send_dump(ser)
        frames = parse_v2_frames(raw)
        saved = save_frames(frames, args.out_dir, args.csv)
        print(
            f"[flash_dump] Dumped {meta['data_bytes']} B (hdr frames={meta['frame_count']}, "
            f"parsed={len(frames)}, saved_jpeg={saved} -> {args.out_dir})",
            flush=True,
        )
        print(f"[flash_dump] {summarize_frames(frames, meta['duration_ms'])}", flush=True)
        if args.erase:
            print(send_erase(ser), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
