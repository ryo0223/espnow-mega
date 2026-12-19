#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Cross-chip ESP-NOW OTA host-push uploader.

Reads a compiled ESP-IDF application binary (.bin), extracts its target chip_id
(bytes 12..13 LE uint16) and SHA-256 digest, and streams it over the local TX
board's serial console using the rt_cfg host-push protocol:
  1. ota push <size> <chip_id> <sha256_hex>  -> OTA_HOST_READY <chunk_sz>
  2. ota chunk <seq> <base64>                -> OTA_HOST_ACK <seq> <next_off>
  3. ota commit                              -> OTA_HOST_DONE
"""

import argparse
import base64
import hashlib
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Tuple

ESP_IMAGE_MAGIC = 0xE9
DEFAULT_BAUD = 115200
DEFAULT_CHUNK_SIZE = 512

CHIP_NAMES = {
    0x0000: "ESP32",
    0x0002: "ESP32-S2",
    0x0005: "ESP32-C3",
    0x0009: "ESP32-S3",
    0x000C: "ESP32-C2",
    0x000D: "ESP32-C6",
    0x0010: "ESP32-H2",
    0x0012: "ESP32-P4",
    0x0017: "ESP32-C5",
}


class OtaPushError(RuntimeError):
    """Raised when an ESP-NOW OTA host-push step fails."""


@dataclass(frozen=True)
class ImageInfo:
    size: int
    chip_id: int
    sha256_hex: str

    @property
    def chip_name(self) -> str:
        return CHIP_NAMES.get(self.chip_id, f"0x{self.chip_id:04X}")


def inspect_firmware_bytes(data: bytes) -> ImageInfo:
    """Validate ESP-IDF app image header and extract size, chip_id, and SHA-256."""
    if len(data) < 24:
        raise OtaPushError(f"Firmware image too small ({len(data)} bytes < 24)")
    if data[0] != ESP_IMAGE_MAGIC:
        raise OtaPushError(
            f"Invalid ESP-IDF image magic 0x{data[0]:02X} (expected 0x{ESP_IMAGE_MAGIC:02X})"
        )
    chip_id = struct.unpack_from("<H", data, 12)[0]
    sha256_hex = hashlib.sha256(data).hexdigest()
    return ImageInfo(size=len(data), chip_id=chip_id, sha256_hex=sha256_hex)


def parse_host_response(line: str) -> Optional[Tuple[str, Tuple[str, ...]]]:
    """
    Parse an OTA_HOST_* response line.
    Returns (tag, args) if the line contains an OTA_HOST_* marker, else None.
    Tolerates leading log/prompt text before the marker.
    """
    s = line.strip()
    if not s:
        return None
    idx = s.find("OTA_HOST_")
    if idx < 0:
        return None
    parts = s[idx:].split()
    if not parts:
        return None
    return parts[0], tuple(parts[1:])


class SerialTransport:
    """Thin line-based wrapper over pyserial."""

    def __init__(self, port: str, baud: int = DEFAULT_BAUD) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise OtaPushError(
                "pyserial is required for serial port access (pip install pyserial)"
            ) from exc
        self._ser = serial.Serial(port, baudrate=baud, timeout=0.2, write_timeout=2.0)
        self._ser.reset_input_buffer()

    def write_line(self, line: str) -> None:
        payload = (line.rstrip("\r\n") + "\n").encode("ascii")
        self._ser.write(payload)
        self._ser.flush()

    def read_line(self, timeout_s: float) -> Optional[str]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            raw = self._ser.readline()
            if raw:
                return raw.decode("utf-8", errors="replace").strip()
        return None

    def close(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()


def _wait_for_host_reply(
    transport,
    timeout_s: float,
    verbose: bool = False,
) -> Tuple[str, Tuple[str, ...]]:
    deadline = time.monotonic() + timeout_s
    recent_logs = []
    while True:
        rem = deadline - time.monotonic()
        if rem <= 0:
            tail = (" | last_logs: " + " ; ".join(recent_logs[-3:])) if recent_logs else ""
            raise OtaPushError(
                f"Timed out after {timeout_s:.1f}s waiting for OTA_HOST_* reply{tail}"
            )
        line = transport.read_line(min(rem, 0.5))
        if line is None:
            continue
        parsed = parse_host_response(line)
        if parsed is not None:
            return parsed
        if line and not line.startswith("CSV,"):
            recent_logs.append(line)
            if len(recent_logs) > 6:
                recent_logs.pop(0)
            if verbose:
                print(f"  [dev] {line}")


def push_firmware(
    transport,
    image_bytes: bytes,
    chip_id_override: Optional[int] = None,
    begin_timeout_s: float = 10.0,
    chunk_timeout_s: float = 8.0,
    commit_timeout_s: float = 20.0,
    progress_cb: Optional[Callable[[int, int, int, int], None]] = None,
    verbose: bool = False,
) -> ImageInfo:
    """
    Stream `image_bytes` to the peer over the TX board's serial console.
    Sends `ota abort` if an error occurs after BEGIN succeeds.
    """
    info = inspect_firmware_bytes(image_bytes)
    target_chip_id = info.chip_id if chip_id_override is None else chip_id_override

    transport.write_line(f"ota push {info.size} {target_chip_id} {info.sha256_hex}")
    tag, args = _wait_for_host_reply(transport, begin_timeout_s, verbose=verbose)
    if tag == "OTA_HOST_ERR":
        reason = " ".join(args) if args else "UNKNOWN"
        raise OtaPushError(f"OTA BEGIN failed: {reason}")
    if tag != "OTA_HOST_READY" or not args:
        raise OtaPushError(f"Unexpected BEGIN response: {tag} {' '.join(args)}")

    chunk_size = int(args[0])
    if chunk_size <= 0 or chunk_size > 1024:
        raise OtaPushError(f"Invalid chunk size from device: {chunk_size}")

    total_chunks = (info.size + chunk_size - 1) // chunk_size
    offset = 0
    seq = 0
    try:
        while offset < info.size:
            chunk = image_bytes[offset : offset + chunk_size]
            b64 = base64.b64encode(chunk).decode("ascii")
            transport.write_line(f"ota chunk {seq} {b64}")

            tag, args = _wait_for_host_reply(transport, chunk_timeout_s, verbose=verbose)
            if tag == "OTA_HOST_ERR":
                reason = " ".join(args) if args else "UNKNOWN"
                raise OtaPushError(f"OTA chunk {seq} failed: {reason}")
            if tag != "OTA_HOST_ACK" or len(args) < 2:
                raise OtaPushError(f"Unexpected chunk {seq} response: {tag} {' '.join(args)}")

            ack_seq = int(args[0])
            next_off = int(args[1])
            expected_off = offset + len(chunk)
            if ack_seq != seq or next_off != expected_off:
                raise OtaPushError(
                    f"Chunk ACK mismatch: got seq={ack_seq} off={next_off}, "
                    f"expected seq={seq} off={expected_off}"
                )

            offset = next_off
            seq += 1
            if progress_cb is not None:
                progress_cb(seq, total_chunks, offset, info.size)

        transport.write_line("ota commit")
        tag, args = _wait_for_host_reply(transport, commit_timeout_s, verbose=verbose)
        if tag == "OTA_HOST_ERR":
            reason = " ".join(args) if args else "UNKNOWN"
            raise OtaPushError(f"OTA COMMIT failed: {reason}")
        if tag != "OTA_HOST_DONE":
            raise OtaPushError(f"Unexpected COMMIT response: {tag} {' '.join(args)}")
    except BaseException:
        try:
            transport.write_line("ota abort")
        except Exception:
            pass
        raise

    return info


def main(argv: Optional[list] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Push an ESP-IDF firmware .bin over ESP-NOW via TX board serial console."
    )
    parser.add_argument("port", help="TX board serial port (e.g. /dev/ttyACM0)")
    parser.add_argument("firmware", type=Path, help="Path to target firmware .bin")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="Serial baud rate")
    parser.add_argument(
        "--chip-id",
        type=lambda s: int(s, 0),
        default=None,
        help="Override target chip_id (default: read from .bin header bytes 12..13)",
    )
    parser.add_argument("--verbose", "-v", action="store_true", help="Print device logs during OTA")
    args = parser.parse_args(argv)

    data = args.firmware.read_bytes()
    info = inspect_firmware_bytes(data)
    target_chip = info.chip_id if args.chip_id is None else args.chip_id
    print(
        f"Firmware: {args.firmware} | size={info.size} B ({info.size / 1024.0:.1f} KB) | "
        f"chip_id=0x{target_chip:04X} ({CHIP_NAMES.get(target_chip, 'unknown')}) | "
        f"sha256={info.sha256_hex[:16]}..."
    )

    transport = SerialTransport(args.port, baud=args.baud)
    t0 = time.monotonic()
    last_print = 0.0

    def on_progress(seq: int, total: int, off: int, size: int) -> None:
        nonlocal last_print
        now = time.monotonic()
        if seq == total or (now - last_print) >= 1.0:
            elapsed = max(now - t0, 1e-3)
            kbps = (off / 1024.0) / elapsed
            pct = (100.0 * off) / size
            print(
                f"  [{pct:5.1f}%] chunk {seq}/{total} ({off // 1024}/{size // 1024} KB, {kbps:.1f} KB/s)"
            )
            last_print = now

    try:
        push_firmware(transport, data, chip_id_override=args.chip_id, progress_cb=on_progress, verbose=args.verbose)
    except OtaPushError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    finally:
        transport.close()

    dt = max(time.monotonic() - t0, 1e-3)
    print(f"OTA DONE: {info.size} B verified & committed in {dt:.2f}s ({(info.size / 1024.0) / dt:.1f} KB/s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
