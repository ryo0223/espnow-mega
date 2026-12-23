#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Cross-chip ESP-NOW OTA host-push uploader.

Reads a compiled ESP-IDF application binary (.bin), extracts its target chip_id
(bytes 12..13 LE uint16) and SHA-256 digest, and streams it over the local TX
board's serial console.

Default fast mode (pipelined binary framing, "OTB1"):
  1. ota bpush <size> <chip_id> <sha256_hex> <win>  -> OTA_HOST_BREADY <chunk_sz> <eff_win>
  2. Binary "OTB1" DATA frames (16B hdr + <=1440B raw payload, up to eff_win in flight)
     <- OTA_HOST_BACK <acked_seq> <acked_off> (coalesced cumulative ACKs)
  3. Binary "OTB1" COMMIT frame (16B)               -> OTA_HOST_DONE

Legacy stop-and-wait base64 mode (--legacy-b64):
  1. ota push <size> <chip_id> <sha256_hex>         -> OTA_HOST_READY <chunk_sz>
  2. ota chunk <seq> <base64>                       -> OTA_HOST_ACK <seq> <next_off>
  3. ota commit                                     -> OTA_HOST_DONE
"""

import argparse
import base64
import hashlib
import struct
import sys
import time
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Tuple

ESP_IMAGE_MAGIC = 0xE9
DEFAULT_BAUD = 115200
DEFAULT_WINDOW = 12
MAX_WINDOW = 16

OTA_BIN_MAGIC = b"OTB1"
OTA_BIN_OP_DATA = 1
OTA_BIN_OP_COMMIT = 2
OTA_BIN_OP_ABORT = 3
OTA_BIN_HDR_FMT = "<4sBBHII"  # 16 bytes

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


def pack_bin_frame(op: int, seq: int = 0, payload: bytes = b"") -> bytes:
    """Pack a binary 'OTB1' serial OTA frame (16-byte header + raw payload)."""
    crc = (zlib.crc32(payload) & 0xFFFFFFFF) if payload else 0
    hdr = struct.pack(OTA_BIN_HDR_FMT, OTA_BIN_MAGIC, op, 0, len(payload), seq, crc)
    return hdr + payload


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
    """Thin line + raw binary wrapper over pyserial."""

    def __init__(self, port: str, baud: int = DEFAULT_BAUD) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise OtaPushError(
                "pyserial is required for serial port access (pip install pyserial)"
            ) from exc
        tools_dir = str(Path(__file__).resolve().parent)
        if tools_dir not in sys.path:
            sys.path.insert(0, tools_dir)
        from serial_safe import open_serial_safe
        self._ser = open_serial_safe(
            port, baudrate=baud, timeout=0.05, write_timeout=5.0, serial_mod=serial
        )
        self._ser.reset_input_buffer()
        self._rx_buf = bytearray()

    def flush_console(self) -> None:
        """Send a bare newline to clear any stale partial bytes in the device's CLI line buffer."""
        self._ser.write(b"\n")
        self._ser.flush()
        time.sleep(0.025)
        self._ser.reset_input_buffer()
        self._rx_buf.clear()

    def write_line(self, line: str) -> None:
        payload = (line.rstrip("\r\n") + "\n").encode("ascii")
        self._ser.write(payload)
        self._ser.flush()

    def write_bytes(self, data: bytes) -> None:
        self._ser.write(data)
        self._ser.flush()

    def _drain_rx_nonblock(self) -> None:
        avail = self._ser.in_waiting
        if avail > 0:
            self._rx_buf.extend(self._ser.read(avail))

    def _pop_buffered_line(self) -> Optional[str]:
        nl = self._rx_buf.find(b"\n")
        if nl < 0:
            return None
        raw = bytes(self._rx_buf[: nl + 1])
        del self._rx_buf[: nl + 1]
        return raw.decode("utf-8", errors="replace").strip()

    def read_line_nowait(self) -> Optional[str]:
        self._drain_rx_nonblock()
        return self._pop_buffered_line()

    def read_line(self, timeout_s: float) -> Optional[str]:
        line = self.read_line_nowait()
        if line is not None:
            return line
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._drain_rx_nonblock()
            line = self._pop_buffered_line()
            if line is not None:
                return line
            chunk = self._ser.read(1)
            if chunk:
                self._rx_buf.extend(chunk)
                self._drain_rx_nonblock()
                line = self._pop_buffered_line()
                if line is not None:
                    return line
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
        line = transport.read_line(min(rem, 0.2))
        if line is None:
            continue
        parsed = parse_host_response(line)
        if parsed is not None:
            if parsed[0] == "OTA_HOST_INFO":
                recent_logs.append(line)
                if len(recent_logs) > 6:
                    recent_logs.pop(0)
                if verbose:
                    print(f"  [dev] {line}")
                continue
            return parsed
        if line and not line.startswith("CSV,"):
            recent_logs.append(line)
            if len(recent_logs) > 6:
                recent_logs.pop(0)
            if verbose:
                print(f"  [dev] {line}")


def push_firmware_binary(
    transport,
    image_bytes: bytes,
    chip_id_override: Optional[int] = None,
    window: int = DEFAULT_WINDOW,
    begin_timeout_s: float = 22.0,
    chunk_timeout_s: float = 10.0,
    commit_timeout_s: float = 20.0,
    progress_cb: Optional[Callable[[int, int, int, int], None]] = None,
    verbose: bool = False,
) -> ImageInfo:
    """
    Stream `image_bytes` using pipelined binary 'OTB1' framing (`ota bpush`).
    Sends binary ABORT frame on any error so device cleanly returns to text console.
    """
    info = inspect_firmware_bytes(image_bytes)
    target_chip_id = info.chip_id if chip_id_override is None else chip_id_override
    req_win = max(1, min(MAX_WINDOW, int(window)))

    flush_fn = getattr(transport, "flush_console", None)
    if flush_fn is not None:
        flush_fn()
    transport.write_line(f"ota bpush {info.size} {target_chip_id} {info.sha256_hex} {req_win}")
    tag, args = _wait_for_host_reply(transport, begin_timeout_s, verbose=verbose)
    if tag == "OTA_HOST_ERR":
        reason = " ".join(args) if args else "UNKNOWN"
        raise OtaPushError(f"OTA BPUSH BEGIN failed: {reason}")
    if tag != "OTA_HOST_BREADY" or len(args) < 2:
        raise OtaPushError(f"Unexpected BPUSH response: {tag} {' '.join(args)}")

    chunk_size = int(args[0])
    eff_win = int(args[1])
    if chunk_size <= 0 or chunk_size > 1440:
        raise OtaPushError(f"Invalid chunk size from device: {chunk_size}")
    if eff_win <= 0 or eff_win > MAX_WINDOW:
        raise OtaPushError(f"Invalid window size from device: {eff_win}")

    total_chunks = (info.size + chunk_size - 1) // chunk_size
    acked_seq = 0
    acked_off = 0
    next_seq = 0
    next_off = 0

    def handle_reply(rtag: str, rargs: Tuple[str, ...]) -> bool:
        nonlocal acked_seq, acked_off
        if rtag == "OTA_HOST_ERR":
            reason = " ".join(rargs) if rargs else "UNKNOWN"
            raise OtaPushError(f"OTA binary transfer failed: {reason}")
        if rtag == "OTA_HOST_BACK" and len(rargs) >= 2:
            new_seq = int(rargs[0])
            new_off = int(rargs[1])
            if new_seq > acked_seq or new_off > acked_off:
                acked_seq = max(acked_seq, new_seq)
                acked_off = max(acked_off, new_off)
                if progress_cb is not None:
                    progress_cb(acked_seq, total_chunks, acked_off, info.size)
            return True
        if rtag == "OTA_HOST_DONE":
            acked_seq = total_chunks
            acked_off = info.size
            if progress_cb is not None:
                progress_cb(acked_seq, total_chunks, acked_off, info.size)
            return False
        return False

    def drain_nowait() -> None:
        read_nw = getattr(transport, "read_line_nowait", None)
        if read_nw is None:
            return
        while True:
            line = read_nw()
            if line is None:
                break
            parsed = parse_host_response(line)
            if parsed is not None:
                if parsed[0] == "OTA_HOST_INFO":
                    if verbose:
                        print(f"  [dev] {line}")
                    continue
                handle_reply(parsed[0], parsed[1])
            elif verbose and line and not line.startswith("CSV,"):
                print(f"  [dev] {line}")

    try:
        while next_off < info.size:
            drain_nowait()
            while (next_seq - acked_seq) >= eff_win:
                rtag, rargs = _wait_for_host_reply(transport, chunk_timeout_s, verbose=verbose)
                handle_reply(rtag, rargs)

            # Batch all immediately-available window slots into one USB write for lower latency
            batch = bytearray()
            while next_off < info.size and (next_seq - acked_seq) < eff_win:
                chunk = image_bytes[next_off : next_off + chunk_size]
                batch.extend(pack_bin_frame(OTA_BIN_OP_DATA, seq=next_seq, payload=chunk))
                next_off += len(chunk)
                next_seq += 1
            transport.write_bytes(bytes(batch))
            drain_nowait()

        # Send binary COMMIT frame and wait for OTA_HOST_DONE (draining trailing OTA_HOST_BACK)
        transport.write_bytes(pack_bin_frame(OTA_BIN_OP_COMMIT, seq=next_seq))
        deadline = time.monotonic() + commit_timeout_s
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise OtaPushError(f"Timed out after {commit_timeout_s:.1f}s waiting for OTA_HOST_DONE")
            rtag, rargs = _wait_for_host_reply(transport, rem, verbose=verbose)
            if rtag == "OTA_HOST_DONE":
                handle_reply(rtag, rargs)
                break
            handle_reply(rtag, rargs)
    except BaseException:
        try:
            transport.write_bytes(pack_bin_frame(OTA_BIN_OP_ABORT))
        except Exception:
            pass
        raise

    return info


def push_firmware(
    transport,
    image_bytes: bytes,
    chip_id_override: Optional[int] = None,
    begin_timeout_s: float = 22.0,
    chunk_timeout_s: float = 8.0,
    commit_timeout_s: float = 20.0,
    progress_cb: Optional[Callable[[int, int, int, int], None]] = None,
    verbose: bool = False,
) -> ImageInfo:
    """
    Legacy stop-and-wait base64 push (`ota push` / `ota chunk` / `ota commit`).
    Sends `ota abort` if an error occurs after BEGIN succeeds.
    """
    info = inspect_firmware_bytes(image_bytes)
    target_chip_id = info.chip_id if chip_id_override is None else chip_id_override

    flush_fn = getattr(transport, "flush_console", None)
    if flush_fn is not None:
        flush_fn()
    transport.write_line(f"ota push {info.size} {target_chip_id} {info.sha256_hex}")
    tag, args = _wait_for_host_reply(transport, begin_timeout_s, verbose=verbose)
    if tag == "OTA_HOST_ERR":
        reason = " ".join(args) if args else "UNKNOWN"
        raise OtaPushError(f"OTA BEGIN failed: {reason}")
    if tag != "OTA_HOST_READY" or not args:
        raise OtaPushError(f"Unexpected BEGIN response: {tag} {' '.join(args)}")

    chunk_size = int(args[0])
    if chunk_size <= 0 or chunk_size > 1440:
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
        "--window",
        type=int,
        default=DEFAULT_WINDOW,
        help=f"Max pipelined window size in chunks (1..{MAX_WINDOW}, default {DEFAULT_WINDOW}; AIMD starts at min(4, win))",
    )
    parser.add_argument(
        "--legacy-b64",
        action="store_true",
        help="Use legacy base64 stop-and-wait protocol (ota push/chunk/commit)",
    )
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
    mode_str = "legacy-b64" if args.legacy_b64 else f"binary-pipelined(win={args.window})"
    print(
        f"Firmware: {args.firmware} | size={info.size} B ({info.size / 1024.0:.1f} KB) | "
        f"chip_id=0x{target_chip:04X} ({CHIP_NAMES.get(target_chip, 'unknown')}) | "
        f"sha256={info.sha256_hex[:16]}... | mode={mode_str}"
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
        if args.legacy_b64:
            push_firmware(
                transport,
                data,
                chip_id_override=args.chip_id,
                progress_cb=on_progress,
                verbose=args.verbose,
            )
        else:
            push_firmware_binary(
                transport,
                data,
                chip_id_override=args.chip_id,
                window=args.window,
                progress_cb=on_progress,
                verbose=args.verbose,
            )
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
