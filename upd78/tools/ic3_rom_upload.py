#!/usr/bin/env python3
"""Safe staged USB-CDC upload of a 256-byte mirrored ROM image to IC3 reader.

Upload is passive: NEC reset asserted, clocks disabled, AD bus input-only.
Explicit --run opts into a hardware-active test (PIO turnaround NOT validated).
"""
from __future__ import annotations

import argparse
import re
import sys
import time
import zlib
from pathlib import Path

IMAGE_BYTES = 256
PROGRAM_OFFSET = 0x54
ALLOWED_LIMITS = (4, 16, 256, 16384)


def make_image(data: bytes, stub: bool) -> bytes:
    if not stub:
        if len(data) != IMAGE_BYTES:
            raise ValueError(f"Full mirrored ROM must be exactly 256 bytes (got {len(data)})")
        return data
    if len(data) > IMAGE_BYTES - PROGRAM_OFFSET:
        raise ValueError(f"Stub is too long ({len(data)} bytes; max 172 at offset 0x54)")
    out = bytearray([0x54]) * IMAGE_BYTES
    # jmp 5454 at 0000, stub at 0x54
    out[0:3] = b"\x54\x54\x54"
    out[PROGRAM_OFFSET:PROGRAM_OFFSET + len(data)] = data
    return bytes(out)


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def make_packet(image: bytes) -> bytes:
    if len(image) != IMAGE_BYTES:
        raise ValueError("image must be 256 bytes")
    return b"ROM256 " + image.hex().upper().encode('ascii') + b" " + f"{crc32(image):08X}".encode('ascii') + b"\n"


def read_until(ser, text: bytes, timeout: float, *, echo: bool = False) -> bytes:
    deadline = time.monotonic() + timeout
    observed = bytearray()
    while time.monotonic() < deadline:
        line = ser.readline()
        if not line:
            continue
        observed += line
        if echo:
            print(line.decode('utf-8', errors='replace'), end='')
        if text in observed:
            return bytes(observed)
        if len(observed) > 32000:
            observed = observed[-8192:]
    raise TimeoutError(f"Did not receive {text!r}; last output: {bytes(observed[-800:])!r}")


def open_device(port: str, timeout: float):
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("Install pyserial first: python -m pip install pyserial") from exc
    ser = serial.Serial(port, baudrate=115200, timeout=0.2, write_timeout=timeout, rtscts=False, dsrdtr=False)
    time.sleep(0.25)
    ser.reset_input_buffer()
    return ser


def choose_limit(ser, target: int) -> None:
    ser.write(b'i')
    info = read_until(ser, b'custom capture limit=', 3.0)
    match = re.search(rb'custom capture limit=(\d+)', info)
    if not match:
        raise RuntimeError("Could not determine current custom capture limit")
    current = int(match.group(1))
    for _ in range(len(ALLOWED_LIMITS)):
        if current == target:
            return
        ser.write(b'n')
        result = read_until(ser, b'CUSTOM CAPTURE LIMIT ', 3.0)
        match = re.search(rb'CUSTOM CAPTURE LIMIT (\d+)', result)
        if not match:
            raise RuntimeError("Failed to set capture limit")
        current = int(match.group(1))
    raise RuntimeError(f"Could not set capture limit to {target}")


def upload(ser, image: bytes, run: bool, writes: int | None) -> None:
    expected_crc = f"{crc32(image):08X}".encode('ascii')
    print(f"Uploading 256 bytes (CRC32 {expected_crc.decode()}) over USB CDC")
    ser.write(b'u')
    read_until(ser, b'READY ROM256', 4.0, echo=True)
    ser.write(make_packet(image))
    result = read_until(ser, b'\n', 4.0, echo=True)
    if b'UPLOAD OK ' not in result and b'UPLOAD ERROR ' not in result:
        result += read_until(ser, b'UPLOAD ', 4.0, echo=True)
    if b'UPLOAD ERROR ' in result:
        raise RuntimeError('Pico rejected the upload; previous staged image was preserved')
    if b'UPLOAD OK ' not in result or b'crc32=' + expected_crc not in result:
        result += read_until(ser, expected_crc, 4.0, echo=True)
        if b'UPLOAD OK ' not in result or b'crc32=' + expected_crc not in result:
            raise RuntimeError('Pico did not confirm the expected upload CRC')
    print('UPLOAD VERIFIED.')
    if not run:
        return
    if writes is not None:
        choose_limit(ser, writes)
    ser.write(b'x')
    read_until(ser, b'--- END CUSTOM RUN ---', 12.0, echo=True)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('image', type=Path, help='256-byte full ROM image, or stub if --stub')
    p.add_argument('--stub', action='store_true', help='Pack a 0..172-byte 78C06 stub at 0x54; fill rest with 0x54 (JMP 5454)')
    p.add_argument('--port', help='USB CDC port (Linux /dev/ttyACM0, Windows COM5, macOS /dev/cu.usbmodem...)')
    p.add_argument('--run', action='store_true', help='Execute uploaded code after upload')
    p.add_argument('--writes', type=int, choices=ALLOWED_LIMITS, help='Write-capture limit for --run (default 16)')
    p.add_argument('--dry-run', action='store_true', help='Validate image and print protocol/CRC without opening serial')
    p.add_argument('--save-image', type=Path, help='Save the exact 256-byte mirrored ROM image for review')
    args = p.parse_args(argv)
    if args.writes is not None and not args.run:
        p.error('--writes requires --run')
    try:
        image = make_image(args.image.read_bytes(), args.stub)
        packet = make_packet(image)
        if args.save_image:
            args.save_image.write_bytes(image)
            print(f"Saved exact image to {args.save_image}")
        print(f"IMAGE size={len(image)} crc32={crc32(image):08X} reset={image[:3].hex(' ').upper()} packet={len(packet)} bytes")
        if args.dry_run:
            print('DRY RUN: no USB opened, no NEC clock generated, no POWER link movement')
            return 0
        if not args.port:
            p.error('--port is required unless --dry-run')
        with open_device(args.port, 4.0) as ser:
            upload(ser, image, args.run, args.writes)
        return 0
    except (ValueError, OSError, RuntimeError, TimeoutError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
