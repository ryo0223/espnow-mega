#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""DTR/RTS-safe serial port opener for ESP32-C6 / ESP32-S3 USB-Serial-JTAG.

Why plain pyserial (`serial.Serial(port)` or `ser.dtr=False; ser.rts=False`)
breaks ESP32-C6 USB-Serial-JTAG on Linux:
1. Linux `cdc_acm` asserts BOTH DTR=1 and RTS=1 inside `os.open()`.
2. Setting `ser.dtr = False` and `ser.rts = False` (even before `ser.open()`)
   makes pyserial issue TWO separate `ioctl(TIOCMBIC)` calls:
     - DTR=0 while RTS=1 -> ESP32-C6 hardware CHIP RESET
     - RTS=0 while DTR=1 -> ESP32-C6 hardware ROM DOWNLOAD MODE latch
3. Linux `termios` enables `HUPCL` by default, so `close()` drops DTR/RTS and
   subsequent `open()`/`close()` cycles can latch ROM download mode
   (`/dev/ttyACM0` stays present with 0 bytes output and no console response).

Safe sequence implemented here:
1. Open with `ser = serial.Serial()` leaving default `_dtr_state=True,
   _rts_state=True` (matches kernel `(1,1)` with zero intermediate state).
2. Clear `termios.HUPCL` on the fd so `close()` never toggles modem lines.
3. Atomically clear BOTH `TIOCM_DTR | TIOCM_RTS` in a single `ioctl(TIOCMSET)`
   call (`(1,1) -> (0,0)` in one USB SET_CONTROL_LINE_STATE packet).
"""

from __future__ import annotations

import struct
from typing import Any, Optional


def configure_fd_safe_dtr_rts(fd: int, termios_mod: Any = None, fcntl_mod: Any = None) -> None:
    """Disable HUPCL and atomically clear DTR+RTS in one TIOCMSET ioctl (POSIX)."""
    if termios_mod is None:
        try:
            import termios as termios_mod  # type: ignore
        except ImportError:
            return
    if fcntl_mod is None:
        try:
            import fcntl as fcntl_mod  # type: ignore
        except ImportError:
            return

    # 1. Clear HUPCL so closing the port does not drop/toggle DTR/RTS.
    attrs = termios_mod.tcgetattr(fd)
    attrs[2] &= ~termios_mod.HUPCL
    termios_mod.tcsetattr(fd, termios_mod.TCSANOW, attrs)

    # 2. Atomically clear both DTR and RTS in a single TIOCMSET ioctl.
    tiocmget = getattr(termios_mod, "TIOCMGET", 0x5415)
    tiocmset = getattr(termios_mod, "TIOCMSET", 0x5418)
    tiocm_dtr = getattr(termios_mod, "TIOCM_DTR", 0x002)
    tiocm_rts = getattr(termios_mod, "TIOCM_RTS", 0x004)
    buf = fcntl_mod.ioctl(fd, tiocmget, struct.pack("I", 0))
    bits = struct.unpack("I", buf)[0]
    new_bits = bits & ~(tiocm_dtr | tiocm_rts)
    fcntl_mod.ioctl(fd, tiocmset, struct.pack("I", new_bits))


def open_serial_safe(
    port: str,
    baudrate: int = 115200,
    timeout: Optional[float] = 0.05,
    write_timeout: Optional[float] = None,
    serial_mod: Any = None,
    termios_mod: Any = None,
    fcntl_mod: Any = None,
):
    """Open a pyserial port without triggering ESP32-C6/S3 DTR/RTS reset/download."""
    if serial_mod is None:
        import serial as serial_mod  # type: ignore

    ser = serial_mod.Serial()
    ser.port = port
    ser.baudrate = baudrate
    ser.timeout = timeout
    if write_timeout is not None:
        ser.write_timeout = write_timeout
    ser.dsrdtr = False
    ser.rtscts = False
    # Keep pyserial's initial _dtr_state/_rts_state at default (True, True) during
    # open() so it does NOT emit two sequential TIOCMBIC calls.
    ser.open()

    try:
        fd = ser.fileno()
    except Exception:
        fd = None

    if isinstance(fd, int) and fd >= 0:
        try:
            configure_fd_safe_dtr_rts(fd, termios_mod=termios_mod, fcntl_mod=fcntl_mod)
            # Sync pyserial's internal shadow flags without issuing extra ioctls.
            if hasattr(ser, "_dtr_state"):
                ser._dtr_state = False
            if hasattr(ser, "_rts_state"):
                ser._rts_state = False
        except OSError:
            pass

    return ser
