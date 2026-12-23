#!/usr/bin/env python3
"""Small, dependency-free SF32 runtime-console helper.

The SiFli downloader may report a successful flash even when its final soft
reset did not take effect.  This helper talks to the RT-Thread console without
toggling DTR/RTS, so the verified flash flow can:

1. identify the physical Micband before writing it; and
2. reboot the running firmware and require fresh startup evidence afterwards.
"""

from __future__ import annotations

import argparse
import fcntl
import os
import re
import select
import struct
import sys
import termios
import time


ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
MAC_RE = re.compile(
    r"MAC-addr:.*?:\s*((?:[0-9A-Fa-f]{2}\s+){5}[0-9A-Fa-f]{2})",
    re.DOTALL,
)
BOOT_ADDR_RE = re.compile(
    r"D/HEX addr:.*?:\s*((?:[0-9A-Fa-f]{2}\s+){5}[0-9A-Fa-f]{2})",
    re.DOTALL,
)


def configure_serial(fd: int, baud: int) -> None:
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = (
        (attrs[2] | termios.CLOCAL | termios.CREAD)
        & ~termios.PARENB
        & ~termios.CSTOPB
        & ~termios.CSIZE
    ) | termios.CS8
    attrs[3] = 0
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0

    speed_name = f"B{baud}"
    speed = getattr(termios, speed_name, None)
    if speed is not None:
        attrs[4] = speed
        attrs[5] = speed
    else:
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)

    if speed is None:
        if sys.platform != "darwin":
            raise RuntimeError(f"termios does not support {baud} baud on {sys.platform}")
        # macOS IOSSIOSPEED: _IOW('T', 2, speed_t)
        fcntl.ioctl(fd, 0x80045402, struct.pack("I", baud))


def open_serial(port: str, baud: int) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        configure_serial(fd, baud)
        termios.tcflush(fd, termios.TCIFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


def read_available(fd: int, timeout_s: float) -> bytes:
    end = time.monotonic() + timeout_s
    output = bytearray()
    while True:
        # Use one remaining-time snapshot. Scheduling between two clock reads
        # can cross the deadline and otherwise pass a negative select timeout.
        remaining = end - time.monotonic()
        if remaining <= 0:
            break
        readable, _, _ = select.select([fd], [], [], min(0.25, remaining))
        if not readable:
            continue
        try:
            chunk = os.read(fd, 65536)
        except BlockingIOError:
            continue
        if chunk:
            output.extend(chunk)
    return bytes(output)


def clean_text(raw: bytes) -> str:
    return ANSI_RE.sub("", raw.decode("utf-8", "replace")).replace("\x00", "")


def identify(port: str, baud: int) -> int:
    fd = open_serial(port, baud)
    raw = bytearray()
    try:
        # A backup/readback may have just soft-reset the chip. Accept either
        # the runtime command response or the MAC printed during fresh boot,
        # and retry long enough for the RT-Thread console to become ready.
        for _ in range(3):
            os.write(fd, b"\r\nnvds get_mac\r\n")
            raw.extend(read_available(fd, 4.0))
            text = clean_text(bytes(raw))
            if MAC_RE.search(text) or BOOT_ADDR_RE.search(text):
                break
    finally:
        os.close(fd)

    text = clean_text(bytes(raw))
    match = MAC_RE.search(text) or BOOT_ADDR_RE.search(text)
    if not match:
        print(text, file=sys.stderr)
        print("ERROR: runtime console did not return a Micband MAC address", file=sys.stderr)
        return 2

    mac_bytes = [int(part, 16) for part in match.group(1).split()]
    device_id = f"{mac_bytes[-2]:02X}{mac_bytes[-1]:02X}"
    android_address = ":".join(f"{part:02X}" for part in reversed(mac_bytes))
    print(f"DEVICE_ID={device_id}")
    print(f"BLE_ADDRESS={android_address}")
    return 0


def reboot_and_verify(
    port: str,
    baud: int,
    expected_version: str,
    panel: str,
    timeout_s: float,
) -> int:
    fd = open_serial(port, baud)
    all_output = bytearray()
    try:
        # A successful sftool soft-reset may already have started booting.  Do
        # not reboot a second time when fresh boot evidence is in flight.
        initial = read_available(fd, 3.0)
        all_output.extend(initial)
        initial_text = clean_text(initial)
        boot_in_progress = any(
            marker in initial_text
            for marker in (
                "SFBL",
                "SiFli Corporation",
                "[micband] app init ok",
                "[micband] power key armed",
                "display status panel started",
            )
        )
        if not boot_in_progress:
            os.write(fd, b"\r\n")
            read_available(fd, 0.5)
            os.write(fd, b"reboot\r\n")

        required = {
            "version": f"[micband] fw {expected_version}",
            "app": "[micband] app init ok",
            "recording": "[micband] recording pipeline ready",
            "ble": "Micband advertising started",
        }
        if panel == "jdi":
            required["panel"] = "Found lcd jdi387a"

        end = time.monotonic() + timeout_s
        seen: set[str] = set()
        while time.monotonic() < end:
            chunk = read_available(fd, min(0.5, end - time.monotonic()))
            if chunk:
                all_output.extend(chunk)
                sys.stdout.buffer.write(chunk)
                sys.stdout.buffer.flush()
            text = clean_text(bytes(all_output))
            seen = {name for name, marker in required.items() if marker in text}
            if len(seen) == len(required):
                print("\nSTARTUP_VERIFY=PASS")
                for name in required:
                    print(f"STARTUP_{name.upper()}=PASS")
                return 0

        text = clean_text(bytes(all_output))
        missing = [name for name, marker in required.items() if marker not in text]
        print(f"\nERROR: startup verification timed out; missing={','.join(missing)}", file=sys.stderr)
        return 3
    finally:
        os.close(fd)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=1_000_000)
    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser("identify")

    verify_parser = subparsers.add_parser("reboot-verify")
    verify_parser.add_argument("--version", required=True)
    verify_parser.add_argument("--panel", choices=("jdi", "sharp"), default="jdi")
    verify_parser.add_argument("--timeout", type=float, default=120.0)

    args = parser.parse_args()
    if args.command == "identify":
        return identify(args.port, args.baud)
    return reboot_and_verify(
        args.port,
        args.baud,
        args.version,
        args.panel,
        args.timeout,
    )


if __name__ == "__main__":
    raise SystemExit(main())
