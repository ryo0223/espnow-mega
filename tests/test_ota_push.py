#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host unit tests for tools/ota_push.py (pure stdlib, no hardware required)."""

import base64
import hashlib
import struct
import sys
import zlib
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import ota_push  # noqa: E402


def make_fake_esp_image(payload_len: int, chip_id: int = 0x0009) -> bytes:
    """Build a minimal synthetic ESP-IDF image with valid 0xE9 magic and chip_id at bytes 12..13."""
    assert payload_len >= 24
    hdr = bytearray(24)
    hdr[0] = ota_push.ESP_IMAGE_MAGIC
    struct.pack_into("<H", hdr, 12, chip_id)
    body = bytes((i * 37 + 11) & 0xFF for i in range(payload_len - 24))
    return bytes(hdr) + body


class MockOtaDevice:
    """Simulates the TX board's rt_cfg serial console (legacy b64 + binary pipelined)."""

    def __init__(
        self,
        chunk_size: int = 1024,
        win_size: int = 4,
        ack_every: int = 4,
        fail_on_chunk: int = -1,
        fail_commit: bool = False,
    ):
        self.chunk_size = chunk_size
        self.win_size = win_size
        self.ack_every = ack_every
        self.fail_on_chunk = fail_on_chunk
        self.fail_commit = fail_commit
        self.rx_lines = deque()
        self.sent_cmds = []
        self.expected_size = 0
        self.expected_chip_id = 0
        self.expected_sha = ""
        self.buf = bytearray()
        self.expected_seq = 0
        self.aborted = False
        self.committed = False
        self.bin_mode = False
        self.bin_frames_rx = 0
        self._since_ack = 0

    def write_line(self, line: str) -> None:
        self.sent_cmds.append(line)
        parts = line.split()
        assert parts and parts[0] == "ota"
        sub = parts[1]

        # Interleave realistic TX log/CSV noise before every response
        self.rx_lines.append("I (12345) fast_espnow: TX [Ch 13 HT40 MCS5L] 27.10 Mbps | HOLD")
        self.rx_lines.append(
            "CSV,12345,13,HT40,HT40 MCS5L,27.100,1100,0,0.00,3200,5100,6000,-48,49,15.50,HOLD,5,0,1.02,CLEAN"
        )

        if sub == "bpush":
            self.expected_size = int(parts[2])
            self.expected_chip_id = int(parts[3])
            self.expected_sha = parts[4]
            req_win = int(parts[5]) if len(parts) > 5 else self.win_size
            eff_win = min(req_win, self.win_size)
            self.buf.clear()
            self.expected_seq = 0
            self._since_ack = 0
            self.bin_mode = True
            self.rx_lines.append(f"OTA_HOST_BREADY {self.chunk_size} {eff_win}")
        elif sub == "push":
            self.expected_size = int(parts[2])
            self.expected_chip_id = int(parts[3])
            self.expected_sha = parts[4]
            self.buf.clear()
            self.expected_seq = 0
            self.rx_lines.append(f"OTA_HOST_READY {self.chunk_size}")
        elif sub == "chunk":
            seq = int(parts[2])
            raw = base64.b64decode(parts[3])
            if seq == self.fail_on_chunk:
                self.rx_lines.append("OTA_HOST_ERR CHUNK_0x107")
                return
            assert seq == self.expected_seq
            self.buf.extend(raw)
            self.expected_seq += 1
            self.rx_lines.append(f"OTA_HOST_ACK {seq} {len(self.buf)}")
        elif sub == "commit":
            if self.fail_commit:
                self.rx_lines.append("OTA_HOST_ERR COMMIT_0x103")
                return
            assert len(self.buf) == self.expected_size
            assert hashlib.sha256(self.buf).hexdigest() == self.expected_sha
            self.committed = True
            self.rx_lines.append("OTA_HOST_DONE")
        elif sub == "abort":
            self.aborted = True
            self.bin_mode = False

    def write_bytes(self, data: bytes) -> None:
        pos = 0
        while pos < len(data):
            if not self.bin_mode:
                break
            assert (len(data) - pos) >= 16
            magic, op, flags, plen, seq, crc = struct.unpack_from(ota_push.OTA_BIN_HDR_FMT, data, pos)
            assert magic == ota_push.OTA_BIN_MAGIC and flags == 0
            pos += 16
            payload = data[pos : pos + plen]
            assert len(payload) == plen
            pos += plen
            self.bin_frames_rx += 1

            if op == ota_push.OTA_BIN_OP_DATA:
                assert (zlib.crc32(payload) & 0xFFFFFFFF) == crc
                if seq == self.fail_on_chunk:
                    self.bin_mode = False
                    self.rx_lines.append("OTA_HOST_ERR CHUNK_0x107")
                    return
                assert seq == self.expected_seq
                self.buf.extend(payload)
                self.expected_seq += 1
                self._since_ack += 1
                if self._since_ack >= self.ack_every or len(self.buf) == self.expected_size:
                    self._since_ack = 0
                    self.rx_lines.append(f"OTA_HOST_BACK {self.expected_seq} {len(self.buf)}")
            elif op == ota_push.OTA_BIN_OP_COMMIT:
                self.bin_mode = False
                if self.fail_commit:
                    self.rx_lines.append("OTA_HOST_ERR COMMIT_0x103")
                    return
                assert len(self.buf) == self.expected_size
                assert hashlib.sha256(self.buf).hexdigest() == self.expected_sha
                self.committed = True
                self.rx_lines.append("OTA_HOST_DONE")
            elif op == ota_push.OTA_BIN_OP_ABORT:
                self.aborted = True
                self.bin_mode = False
            else:
                raise AssertionError(f"Unknown binary op {op}")

    def read_line_nowait(self):
        return self.rx_lines.popleft() if self.rx_lines else None

    def read_line(self, timeout_s: float):
        return self.rx_lines.popleft() if self.rx_lines else None


def test_inspect_firmware_bytes() -> None:
    img_s3 = make_fake_esp_image(1200, chip_id=0x0009)
    info = ota_push.inspect_firmware_bytes(img_s3)
    assert info.size == 1200
    assert info.chip_id == 0x0009
    assert info.chip_name == "ESP32-S3"
    assert info.sha256_hex == hashlib.sha256(img_s3).hexdigest()

    img_c6 = make_fake_esp_image(64, chip_id=0x000D)
    info_c6 = ota_push.inspect_firmware_bytes(img_c6)
    assert info_c6.chip_id == 0x000D and info_c6.chip_name == "ESP32-C6"

    for bad in (b"\x00" * 32, b"\xE9" * 10):
        try:
            ota_push.inspect_firmware_bytes(bad)
            raise AssertionError("Expected OtaPushError")
        except ota_push.OtaPushError:
            pass


def test_parse_host_response() -> None:
    assert ota_push.parse_host_response("I (100) fast_espnow: HOLD") is None
    assert ota_push.parse_host_response("OTA_HOST_READY 1024") == ("OTA_HOST_READY", ("1024",))
    assert ota_push.parse_host_response("OTA_HOST_BREADY 1440 8") == (
        "OTA_HOST_BREADY",
        ("1440", "8"),
    )
    assert ota_push.parse_host_response("prefix OTA_HOST_BACK 12 17280\r\n") == (
        "OTA_HOST_BACK",
        ("12", "17280"),
    )
    assert ota_push.parse_host_response("OTA_HOST_DONE") == ("OTA_HOST_DONE", ())
    assert ota_push.parse_host_response("OTA_HOST_ERR BEGIN_0x103") == (
        "OTA_HOST_ERR",
        ("BEGIN_0x103",),
    )
    assert ota_push.parse_host_response("OTA_HOST_INFO BEGIN size=903008 chip=9 win=12") == (
        "OTA_HOST_INFO",
        ("BEGIN", "size=903008", "chip=9", "win=12"),
    )
    assert ota_push.parse_host_response("OTA_HOST_PONG") == ("OTA_HOST_PONG", ())
    assert ota_push.parse_host_response("OTA_HOST_ERR BAD_CMD") == ("OTA_HOST_ERR", ("BAD_CMD",))


def test_push_firmware_binary_pipelined() -> None:
    assert ota_push.DEFAULT_WINDOW == 12
    # 15 chunks at 1440B (21,000 B total), coalesced ACK every 2 chunks, default window=12
    img = make_fake_esp_image(21000, chip_id=0x0009)
    dev = MockOtaDevice(chunk_size=1440, win_size=12, ack_every=2)
    progress = []
    info = ota_push.push_firmware_binary(
        dev,
        img,
        progress_cb=lambda seq, tot, off, sz: progress.append((seq, tot, off, sz)),
    )
    assert info.chip_id == 0x0009
    assert dev.committed and not dev.aborted and not dev.bin_mode
    assert bytes(dev.buf) == img
    assert dev.bin_frames_rx == 16  # 15 DATA + 1 COMMIT
    assert progress[-1] == (15, 15, 21000, 21000)


def test_push_firmware_binary_error_sends_abort() -> None:
    img = make_fake_esp_image(1440 * 10, chip_id=0x0009)
    dev = MockOtaDevice(chunk_size=1440, win_size=8, ack_every=4, fail_on_chunk=5)
    try:
        ota_push.push_firmware_binary(dev, img, window=8)
        raise AssertionError("Expected OtaPushError on chunk 5")
    except ota_push.OtaPushError as exc:
        assert "CHUNK_0x107" in str(exc)
    assert not dev.committed and not dev.bin_mode


def test_push_firmware_legacy_b64() -> None:
    img = make_fake_esp_image(2500, chip_id=0x0009)  # 1024 + 1024 + 452 = 3 chunks
    dev = MockOtaDevice(chunk_size=1024)
    progress = []
    info = ota_push.push_firmware(
        dev,
        img,
        progress_cb=lambda seq, tot, off, sz: progress.append((seq, tot, off, sz)),
    )
    assert info.chip_id == 0x0009
    assert dev.committed and not dev.aborted
    assert bytes(dev.buf) == img
    assert progress == [(1, 3, 1024, 2500), (2, 3, 2048, 2500), (3, 3, 2500, 2500)]


def test_push_firmware_timeout_tail() -> None:
    img = make_fake_esp_image(600, chip_id=0x000D)

    class SilentDevice:
        def __init__(self):
            self.lines = deque(["W (4000) ota_mgr: OTA TX chunk 0 ACK timeout (retry 1/12)"])
            self.aborted = False

        def write_line(self, line: str) -> None:
            if line == "ota abort":
                self.aborted = True

        def write_bytes(self, data: bytes) -> None:
            pass

        def read_line(self, timeout_s: float):
            return self.lines.popleft() if self.lines else None

    sd = SilentDevice()
    try:
        ota_push.push_firmware_binary(sd, img, begin_timeout_s=0.05)
        raise AssertionError("Expected timeout")
    except ota_push.OtaPushError as exc:
        assert "Timed out" in str(exc) and "ACK timeout" in str(exc)


def test_real_bins_if_present() -> None:
    for rel, expected_chip in [
        ("esp32-p2p-bench/build-fecfix-c6/esp32-p2p-bench.bin", 0x000D),
        ("esp32-p2p-bench/build-fecfix-s3/esp32-p2p-bench.bin", 0x0009),
    ]:
        p = ROOT / rel
        if p.is_file():
            info = ota_push.inspect_firmware_bytes(p.read_bytes())
            assert info.chip_id == expected_chip, f"{rel}: got 0x{info.chip_id:04X}"


def test_push_firmware_info_and_fast_err() -> None:
    img = make_fake_esp_image(600, chip_id=0x0009)

    class InfoThenErrDevice:
        def __init__(self):
            self.lines = deque([
                "OTA_HOST_INFO BEGIN size=600 chip=9 win=12",
                "OTA_HOST_ERR BEGIN_0x3002",
            ])
            self.bin_sent = 0

        def write_line(self, line: str) -> None:
            pass

        def write_bytes(self, data: bytes) -> None:
            self.bin_sent += len(data)

        def read_line(self, timeout_s: float):
            return self.lines.popleft() if self.lines else None

    dev = InfoThenErrDevice()
    try:
        ota_push.push_firmware_binary(dev, img, begin_timeout_s=1.0)
        raise AssertionError("Expected fast OtaPushError after OTA_HOST_INFO")
    except ota_push.OtaPushError as exc:
        assert "BEGIN_0x3002" in str(exc), str(exc)
    assert dev.bin_sent == 0


def test_open_serial_safe_atomic_dtr_rts() -> None:
    import serial_safe

    events = []

    class FakeSerial:
        def __init__(self, *args, **kwargs):
            assert not args and not kwargs, "Must not pass port to Serial() constructor"
            self.port = None
            self.baudrate = 9600
            self.timeout = None
            self.write_timeout = None
            self.dsrdtr = False
            self.rtscts = False
            self._dtr_state = True
            self._rts_state = True
            self._opened = False

        @property
        def dtr(self):
            return self._dtr_state

        @dtr.setter
        def dtr(self, val):
            events.append(("dtr_setter", val))
            self._dtr_state = val

        @property
        def rts(self):
            return self._rts_state

        @rts.setter
        def rts(self, val):
            events.append(("rts_setter", val))
            self._rts_state = val

        def open(self):
            assert self._dtr_state is True and self._rts_state is True
            self._opened = True
            events.append(("open", self.port, self.baudrate))

        def fileno(self):
            return 42

    class FakeSerialMod:
        Serial = FakeSerial

    class FakeTermios:
        HUPCL = 0x0400
        TCSANOW = 0
        TIOCMGET = 0x5415
        TIOCMSET = 0x5418
        TIOCM_DTR = 0x002
        TIOCM_RTS = 0x004

        def __init__(self):
            self.attrs = [0, 0, 0x0400 | 0x0030, 0, 0, 0, []]

        def tcgetattr(self, fd):
            assert fd == 42
            return list(self.attrs)

        def tcsetattr(self, fd, when, attrs):
            assert fd == 42 and when == self.TCSANOW
            self.attrs = list(attrs)
            events.append(("tcsetattr_hupcl", bool(attrs[2] & self.HUPCL)))

    class FakeFcntl:
        def __init__(self):
            self.modem_bits = 0x002 | 0x004 | 0x020  # DTR | RTS | CTS

        def ioctl(self, fd, req, arg):
            assert fd == 42
            if req == FakeTermios.TIOCMGET:
                return struct.pack("I", self.modem_bits)
            if req == FakeTermios.TIOCMSET:
                self.modem_bits = struct.unpack("I", arg)[0]
                events.append(("tiocmset", self.modem_bits))
                return struct.pack("I", self.modem_bits)
            raise AssertionError(f"unexpected ioctl {req}")

    ft = FakeTermios()
    ff = FakeFcntl()
    ser = serial_safe.open_serial_safe(
        "/dev/ttyACM0",
        baudrate=115200,
        timeout=0.05,
        write_timeout=5.0,
        serial_mod=FakeSerialMod,
        termios_mod=ft,
        fcntl_mod=ff,
    )
    assert ser._opened is True
    # Must NOT have called separate dtr/rts property setters
    assert not any(e[0] in ("dtr_setter", "rts_setter") for e in events), events
    # HUPCL must be cleared and DTR+RTS must be cleared atomically in one TIOCMSET
    assert ("tcsetattr_hupcl", False) in events
    assert ("tiocmset", 0x020) in events
    assert ser._dtr_state is False and ser._rts_state is False


def main() -> None:
    test_inspect_firmware_bytes()
    test_open_serial_safe_atomic_dtr_rts()
    test_parse_host_response()
    test_push_firmware_binary_pipelined()
    test_push_firmware_binary_error_sends_abort()
    test_push_firmware_legacy_b64()
    test_push_firmware_timeout_tail()
    test_push_firmware_info_and_fast_err()
    test_real_bins_if_present()
    print("ALL OTA_PUSH HOST UPLOADER UNIT TESTS PASSED")


if __name__ == "__main__":
    main()
