#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host unit tests for tools/ota_push.py (pure stdlib, no hardware required)."""

import base64
import hashlib
import struct
import sys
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
    """Simulates the TX board's rt_cfg serial console + interleaved ESP_LOG noise."""

    def __init__(self, chunk_size: int = 512, fail_on_chunk: int = -1, fail_commit: bool = False):
        self.chunk_size = chunk_size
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

    def write_line(self, line: str) -> None:
        self.sent_cmds.append(line)
        parts = line.split()
        assert parts and parts[0] == "ota"
        sub = parts[1]

        # Interleave realistic TX log/CSV noise before every response
        self.rx_lines.append("I (12345) fast_espnow: TX [Ch 13 HT40 MCS5L] 27.10 Mbps | HOLD")
        self.rx_lines.append("CSV,12345,13,HT40,HT40 MCS5L,27.100,1100,0,0.00,3200,5100,6000,-48,49,15.50,HOLD,5,0,1.02,CLEAN")

        if sub == "push":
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

    def read_line(self, timeout_s: float):
        if self.rx_lines:
            return self.rx_lines.popleft()
        return None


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

    # Reject bad magic & truncated images
    try:
        ota_push.inspect_firmware_bytes(b"\x00" * 32)
        raise AssertionError("Expected OtaPushError for bad magic")
    except ota_push.OtaPushError:
        pass

    try:
        ota_push.inspect_firmware_bytes(b"\xE9" * 10)
        raise AssertionError("Expected OtaPushError for short image")
    except ota_push.OtaPushError:
        pass


def test_parse_host_response() -> None:
    assert ota_push.parse_host_response("I (100) fast_espnow: HOLD") is None
    assert ota_push.parse_host_response("OTA_HOST_READY 512") == ("OTA_HOST_READY", ("512",))
    assert ota_push.parse_host_response("prefix OTA_HOST_ACK 7 3584\r\n") == (
        "OTA_HOST_ACK",
        ("7", "3584"),
    )
    assert ota_push.parse_host_response("OTA_HOST_DONE") == ("OTA_HOST_DONE", ())
    assert ota_push.parse_host_response("OTA_HOST_ERR BEGIN_0x103") == (
        "OTA_HOST_ERR",
        ("BEGIN_0x103",),
    )


def test_push_firmware_success() -> None:
    img = make_fake_esp_image(1300, chip_id=0x0009)  # 512 + 512 + 276 = 3 chunks
    dev = MockOtaDevice(chunk_size=512)
    progress = []
    info = ota_push.push_firmware(
        dev,
        img,
        progress_cb=lambda seq, tot, off, sz: progress.append((seq, tot, off, sz)),
    )
    assert info.chip_id == 0x0009
    assert dev.committed and not dev.aborted
    assert bytes(dev.buf) == img
    assert progress == [(1, 3, 512, 1300), (2, 3, 1024, 1300), (3, 3, 1300, 1300)]


def test_push_firmware_chunk_error_aborts() -> None:
    img = make_fake_esp_image(1300, chip_id=0x0009)
    dev = MockOtaDevice(chunk_size=512, fail_on_chunk=1)
    try:
        ota_push.push_firmware(dev, img)
        raise AssertionError("Expected OtaPushError on chunk 1")
    except ota_push.OtaPushError as exc:
        assert "chunk 1" in str(exc)
    assert dev.aborted and not dev.committed


def test_push_firmware_commit_error_aborts() -> None:
    img = make_fake_esp_image(600, chip_id=0x000D)
    dev = MockOtaDevice(chunk_size=512, fail_commit=True)
    try:
        ota_push.push_firmware(dev, img)
        raise AssertionError("Expected OtaPushError on commit")
    except ota_push.OtaPushError as exc:
        assert "COMMIT" in str(exc)
    assert dev.aborted and not dev.committed


def test_push_firmware_1024_chunks_and_timeout_tail() -> None:
    img = make_fake_esp_image(2500, chip_id=0x0009)  # 1024 + 1024 + 452 = 3 chunks
    dev = MockOtaDevice(chunk_size=1024)
    ota_push.push_firmware(dev, img)
    assert dev.committed and bytes(dev.buf) == img

    class SilentDevice:
        def __init__(self):
            self.lines = deque(["W (4000) ota_mgr: OTA TX chunk 0 ACK timeout (retry 1/8)"])
            self.aborted = False
        def write_line(self, line: str) -> None:
            if line == "ota abort":
                self.aborted = True
        def read_line(self, timeout_s: float):
            return self.lines.popleft() if self.lines else None

    sd = SilentDevice()
    try:
        ota_push.push_firmware(sd, img, begin_timeout_s=0.05)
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


def main() -> None:
    test_inspect_firmware_bytes()
    test_parse_host_response()
    test_push_firmware_success()
    test_push_firmware_chunk_error_aborts()
    test_push_firmware_commit_error_aborts()
    test_push_firmware_1024_chunks_and_timeout_tail()
    test_real_bins_if_present()
    print("ALL OTA_PUSH HOST UPLOADER UNIT TESTS PASSED")


if __name__ == "__main__":
    main()
