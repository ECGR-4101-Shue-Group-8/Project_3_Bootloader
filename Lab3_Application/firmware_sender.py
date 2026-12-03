"""Lab 3 USB CDC uploader. Usage: python firmware_sender.py COM4 path/to/app.bin"""
import argparse
from pathlib import Path
import struct
import sys
import time

APP_BASE = 0x08010000
MAX_SIZE = 960 * 1024
CHUNK = 64


def validate_image(data):
    if not 8 <= len(data) <= MAX_SIZE:
        raise ValueError(f"Image must be between 8 and {MAX_SIZE} bytes")
    sp, reset = struct.unpack_from("<II", data)
    ram = 0x20000000 < sp <= 0x20040000 or 0x10000000 < sp <= 0x10010000
    if not ram or sp & 7 or not reset & 1 or not APP_BASE + 8 <= (reset & ~1) < APP_BASE + len(data):
        raise ValueError("Invalid vector table. Check that the application is linked at 0x08010000.")


def expect(port, expected, timeout):
    deadline = time.monotonic() + timeout
    line = bytearray()
    while time.monotonic() < deadline:
        ch = port.read(1)
        if not ch:
            continue
        if ch == b"\n":
            response = bytes(line).rstrip(b"\r")
            if response == expected:
                return
            raise RuntimeError(f"Expected {expected!r}, got {response!r}")
        line.extend(ch)
        if len(line) > 128:
            raise RuntimeError("Invalid bootloader response")
    raise TimeoutError(f"Timed out waiting for {expected.decode()}")


def send(port, data):
    if port.write(data) != len(data):
        raise RuntimeError("Short serial write")
    port.flush()


def upload(port, image):
    validate_image(image)
    port.reset_input_buffer()
    send(port, b"FWUP" + struct.pack("<I", len(image)))
    print("Erasing all 480 application flash pages...", flush=True)
    expect(port, b"READY", 90)
    for offset in range(0, len(image), CHUNK):
        packet = image[offset:offset + CHUNK]
        send(port, packet)
        done = offset + len(packet)
        expect(port, b"DONE" if done == len(image) else b"ACK", 8)
        if done == len(image) or done % 1024 == 0:
            print(f"\rProgrammed {done}/{len(image)} bytes ({100*done/len(image):.1f}%)", end="", flush=True)
    print("\nUpload complete. Press the board's blue USER button to launch the application.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="USB CDC port, e.g. COM4 (not ST-LINK COM3)")
    parser.add_argument("binary", type=Path, help="Application .bin file")
    args = parser.parse_args()
    try:
        import serial
        data = args.binary.read_bytes()
        validate_image(data)
        print(f"Opening {args.port}; image size {len(data)} bytes")
        with serial.Serial(args.port, 115200, timeout=0.2, write_timeout=5) as port:
            upload(port, data)
    except (OSError, ValueError, RuntimeError, ImportError) as exc:
        print(f"Upload failed: {exc}\nReset the board into the bootloader before retrying.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
