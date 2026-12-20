#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host USB-Serial/JTAG receiver & logger for examples/still-photo-test.

Receives 32-byte STIL binary frames from ESP32-C6 RX over USB-Serial/JTAG,
saves received 2048x1536 JPEG photos to disk, logs per-photo transfer time,
size, FEC recovery, and OK/FAIL status, and prints a session summary on DONE.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import pathlib
import struct
import sys
import time
from typing import Any, Dict, List, Optional

SYNC_MAGIC = b"STIL"
HDR_BODY_FMT = "<BBBbIIIIHHHH"
HDR_BODY_SIZE = struct.calcsize(HDR_BODY_FMT)
HDR_TOTAL_SIZE = len(SYNC_MAGIC) + HDR_BODY_SIZE  # 32 bytes
MAX_PHOTO_BYTES = 192 * 1024

TYPE_PHOTO = 1
TYPE_FAIL = 2
TYPE_DONE = 3

STATUS_NAMES = {
    0: "OK",
    1: "INCOMPLETE",
    2: "TOO_LARGE",
    3: "TIMEOUT",
}


def is_valid_jpeg(data: bytes) -> bool:
    return len(data) >= 4 and data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"


def parse_records_from_buffer(buf: bytearray) -> List[Dict[str, Any]]:
    """Extract all complete STIL records from a mutable byte buffer."""
    records: List[Dict[str, Any]] = []
    while True:
        idx = buf.find(SYNC_MAGIC)
        if idx < 0:
            if len(buf) > 3:
                del buf[:-3]
            break
        if idx > 0:
            del buf[:idx]
        if len(buf) < HDR_TOTAL_SIZE:
            break

        (
            rec_type,
            status,
            channel,
            rssi,
            photo_id,
            frame_len,
            expected_len,
            transfer_ms,
            fec_recovered,
            chunks_rx,
            total_chunks,
            reserved,
        ) = struct.unpack_from(HDR_BODY_FMT, buf, len(SYNC_MAGIC))

        valid_hdr = (
            rec_type in (TYPE_PHOTO, TYPE_FAIL, TYPE_DONE)
            and reserved == 0
            and (
                (rec_type == TYPE_PHOTO and 0 < frame_len <= MAX_PHOTO_BYTES)
                or (rec_type in (TYPE_FAIL, TYPE_DONE) and frame_len == 0)
            )
        )
        if not valid_hdr:
            del buf[:1]
            continue

        total_need = HDR_TOTAL_SIZE + frame_len
        if len(buf) < total_need:
            break

        payload = bytes(buf[HDR_TOTAL_SIZE:total_need]) if frame_len > 0 else b""
        del buf[:total_need]

        records.append(
            {
                "type": rec_type,
                "status": status,
                "status_name": STATUS_NAMES.get(status, f"UNKNOWN({status})"),
                "channel": channel,
                "rssi": rssi,
                "photo_id": photo_id,
                "frame_len": frame_len,
                "expected_len": expected_len,
                "transfer_ms": transfer_ms,
                "fec_recovered": fec_recovered,
                "chunks_rx": chunks_rx,
                "total_chunks": total_chunks,
                "payload": payload,
            }
        )
    return records


class StillSessionRecorder:
    """Saves received JPEGs, writes optional CSV rows, and tracks session stats."""

    CSV_FIELDS = [
        "timestamp",
        "photo_id",
        "result",
        "status",
        "jpeg_valid",
        "size_bytes",
        "expected_bytes",
        "transfer_ms",
        "mbps",
        "chunks_rx",
        "total_chunks",
        "fec_recovered",
        "channel",
        "rssi_dbm",
        "saved_path",
    ]

    def __init__(self, out_dir: pathlib.Path, csv_path: Optional[pathlib.Path] = None) -> None:
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = csv_path
        self._csv_file = None
        self._csv_writer = None
        if csv_path is not None:
            csv_path.parent.mkdir(parents=True, exist_ok=True)
            is_new = not csv_path.exists() or csv_path.stat().st_size == 0
            self._csv_file = csv_path.open("a", newline="", encoding="utf-8")
            self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=self.CSV_FIELDS)
            if is_new:
                self._csv_writer.writeheader()
                self._csv_file.flush()

        self.ok_count = 0
        self.fail_count = 0
        self.total_fec = 0
        self.ok_transfer_ms: List[int] = []
        self.ok_sizes: List[int] = []
        self.done_record: Optional[Dict[str, Any]] = None

    def close(self) -> None:
        if self._csv_file is not None:
            self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None

    def handle_record(self, rec: Dict[str, Any]) -> str:
        ts = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        rec_type = rec["type"]

        if rec_type == TYPE_DONE:
            self.done_record = rec
            return (
                f"[{ts}] SESSION DONE | session={rec['photo_id']} | "
                f"rx_ok={rec['expected_len']} rx_fail={rec['fec_recovered']} | "
                f"elapsed={rec['transfer_ms'] / 1000.0:.1f}s | ch={rec['channel']}"
            )

        if rec_type == TYPE_PHOTO:
            payload: bytes = rec["payload"]
            jpeg_ok = is_valid_jpeg(payload)
            saved_path = self.out_dir / f"photo_{rec['photo_id']:03d}.jpg"
            saved_path.write_bytes(payload)

            transfer_ms = rec["transfer_ms"]
            mbps = (len(payload) * 8.0 / (transfer_ms * 1000.0)) if transfer_ms > 0 else 0.0
            result = "OK" if (rec["status"] == 0 and jpeg_ok) else "FAIL"
            status_name = rec["status_name"] if jpeg_ok else "BAD_JPEG"

            if result == "OK":
                self.ok_count += 1
                self.ok_transfer_ms.append(transfer_ms)
                self.ok_sizes.append(len(payload))
            else:
                self.fail_count += 1
            self.total_fec += rec["fec_recovered"]

            self._write_csv(
                {
                    "timestamp": ts,
                    "photo_id": rec["photo_id"],
                    "result": result,
                    "status": status_name,
                    "jpeg_valid": int(jpeg_ok),
                    "size_bytes": len(payload),
                    "expected_bytes": rec["expected_len"],
                    "transfer_ms": transfer_ms,
                    "mbps": f"{mbps:.2f}",
                    "chunks_rx": rec["chunks_rx"],
                    "total_chunks": rec["total_chunks"],
                    "fec_recovered": rec["fec_recovered"],
                    "channel": rec["channel"],
                    "rssi_dbm": rec["rssi"],
                    "saved_path": str(saved_path),
                }
            )
            return (
                f"[{ts}] PHOTO #{rec['photo_id']:03d} {result} ({status_name}) | "
                f"size={len(payload)} B ({len(payload) / 1024.0:.1f} KB) | "
                f"time={transfer_ms} ms ({mbps:.2f} Mbps) | "
                f"chunks={rec['chunks_rx']}/{rec['total_chunks']} fec={rec['fec_recovered']} | "
                f"ch={rec['channel']} rssi={rec['rssi']} dBm -> {saved_path.name}"
            )

        # TYPE_FAIL
        self.fail_count += 1
        self.total_fec += rec["fec_recovered"]
        self._write_csv(
            {
                "timestamp": ts,
                "photo_id": rec["photo_id"],
                "result": "FAIL",
                "status": rec["status_name"],
                "jpeg_valid": 0,
                "size_bytes": 0,
                "expected_bytes": rec["expected_len"],
                "transfer_ms": rec["transfer_ms"],
                "mbps": "0.00",
                "chunks_rx": rec["chunks_rx"],
                "total_chunks": rec["total_chunks"],
                "fec_recovered": rec["fec_recovered"],
                "channel": rec["channel"],
                "rssi_dbm": rec["rssi"],
                "saved_path": "",
            }
        )
        return (
            f"[{ts}] PHOTO #{rec['photo_id']:03d} FAIL ({rec['status_name']}) | "
            f"expected={rec['expected_len']} B | time={rec['transfer_ms']} ms | "
            f"chunks={rec['chunks_rx']}/{rec['total_chunks']} fec={rec['fec_recovered']} | "
            f"ch={rec['channel']} rssi={rec['rssi']} dBm"
        )

    def _write_csv(self, row: Dict[str, Any]) -> None:
        if self._csv_writer is not None and self._csv_file is not None:
            self._csv_writer.writerow(row)
            self._csv_file.flush()

    def summary_line(self) -> str:
        total = self.ok_count + self.fail_count
        rate = (100.0 * self.ok_count / total) if total > 0 else 0.0
        if self.ok_transfer_ms:
            avg_ms = sum(self.ok_transfer_ms) / len(self.ok_transfer_ms)
            min_ms = min(self.ok_transfer_ms)
            max_ms = max(self.ok_transfer_ms)
            avg_kb = (sum(self.ok_sizes) / len(self.ok_sizes)) / 1024.0
            timing = f"time avg/min/max={avg_ms:.1f}/{min_ms}/{max_ms} ms | avg_size={avg_kb:.1f} KB"
        else:
            timing = "time=n/a | avg_size=n/a"
        return (
            f"SUMMARY | total={total} ok={self.ok_count} fail={self.fail_count} "
            f"({rate:.1f}%) | {timing} | total_fec_rec={self.total_fec}"
        )


def run_serial(args: argparse.Namespace) -> int:
    try:
        import serial  # type: ignore
    except ImportError:
        print("ERROR: pyserial is required (pip install pyserial)", file=sys.stderr)
        return 2

    out_dir = pathlib.Path(args.out_dir)
    csv_path = pathlib.Path(args.csv) if args.csv else None
    recorder = StillSessionRecorder(out_dir, csv_path)
    buf = bytearray()
    deadline = (time.monotonic() + args.timeout) if args.timeout > 0 else None

    print(
        f"Listening on {args.port} (baud={args.baud}, out_dir={out_dir}"
        + (f", csv={csv_path}" if csv_path else "")
        + ")..."
    )
    tools_dir = str(pathlib.Path(__file__).resolve().parent.parent.parent / "tools")
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    from serial_safe import open_serial_safe

    try:
        with open_serial_safe(args.port, baudrate=args.baud, timeout=0.2, serial_mod=serial) as ser:
            while True:
                if deadline is not None and time.monotonic() >= deadline:
                    print("Host timeout reached; stopping.", flush=True)
                    break
                chunk = ser.read(4096)
                if chunk:
                    buf.extend(chunk)
                    for rec in parse_records_from_buffer(buf):
                        print(recorder.handle_record(rec), flush=True)
                        if rec["type"] == TYPE_DONE:
                            print(recorder.summary_line(), flush=True)
                            return 0
    except KeyboardInterrupt:
        print("\nInterrupted by user.", flush=True)
    finally:
        recorder.close()

    print(recorder.summary_line(), flush=True)
    return 0


def run_file(args: argparse.Namespace) -> int:
    out_dir = pathlib.Path(args.out_dir)
    csv_path = pathlib.Path(args.csv) if args.csv else None
    recorder = StillSessionRecorder(out_dir, csv_path)
    try:
        buf = bytearray(pathlib.Path(args.read_file).read_bytes())
        for rec in parse_records_from_buffer(buf):
            print(recorder.handle_record(rec), flush=True)
        print(recorder.summary_line(), flush=True)
    finally:
        recorder.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Receive and log 2048x1536 JPEG still photos from ESP32-C6 RX over USB-Serial/JTAG."
    )
    parser.add_argument("--port", default="/dev/ttyACM0", help="Serial device path (default: /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (ignored by USB-Serial/JTAG)")
    parser.add_argument("--out-dir", default="captured_photos", help="Output directory for saved JPEGs")
    parser.add_argument("--csv", default=None, help="Optional CSV log output path")
    parser.add_argument(
        "--timeout",
        type=float,
        default=360.0,
        help="Host safety timeout in seconds (0 = wait forever, default: 360s)",
    )
    parser.add_argument(
        "--read-file",
        default=None,
        help="Read captured raw binary stream from a file instead of a serial port",
    )
    args = parser.parse_args()
    if args.read_file:
        return run_file(args)
    return run_serial(args)


if __name__ == "__main__":
    raise SystemExit(main())
