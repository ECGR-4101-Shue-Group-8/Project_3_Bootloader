"""
firmware_sender.py - send an application .bin to the Lab 3 USB bootloader.

The bootloader (Lab3_Bootloader) shows up as a USB CDC virtual COM port.
Protocol:

    [image size: 4 bytes, uint32 little-endian] [image bytes ...]

The size tells the bootloader where the image ends, and lets it erase exactly
the flash pages the image needs before programming anything at 0x08010000.
Once the last byte is written it replies with one line:

    OK: wrote <N> bytes at 0x08010000
    ERROR: <reason>

After an OK it immediately jumps to the new application, so the COM port
disappears. After an ERROR it stays in the bootloader so you can retry.

Usage (from the repository root):
    python host/firmware_sender.py                      # auto-detect port, default .bin
    python host/firmware_sender.py --port COM6
    python host/firmware_sender.py path/to/firmware.bin --port COM6

Requires pyserial:  pip install pyserial
"""

import argparse
import struct
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

# Must match the bootloader / linker scripts
APP_ADDRESS = 0x08010000
APP_END = 0x08100000                  # end of the 1 MB flash
APP_MAX_SIZE = APP_END - APP_ADDRESS  # 960 KB
SRAM_START = 0x20000000
SRAM_END = 0x20040000

# USB IDs the bootloader enumerates with (ST's default CDC VID/PID)
BOOTLOADER_VID = 0x0483
BOOTLOADER_PID = 0x5740

# The bootloader replies as soon as the last byte is programmed; allow a few
# seconds. Erasing happens right after the size header (~22 ms per 2 KB page,
# up to ~11 s for a full 960 KB image) while USB flow control makes our
# writes wait - so the write timeout must cover the worst-case erase.
REPLY_TIMEOUT_S = 5.0
WRITE_TIMEOUT_S = 30.0
CHUNK_SIZE = 1024

DEFAULT_BIN = (Path(__file__).resolve().parent.parent
               / "Lab3_Application" / "build" / "Debug" / "Lab3_Application.bin")


def find_bootloader_port():
    """Return the COM port of the first connected bootloader, or None."""
    for port in list_ports.comports():
        if port.vid == BOOTLOADER_VID and port.pid == BOOTLOADER_PID:
            return port.device
    return None


def check_image(data):
    """Sanity-check the image before sending. Returns an error string or None."""
    if len(data) < 8:
        return "file is too small to be an application image"
    if len(data) > APP_MAX_SIZE:
        return (f"image is {len(data)} bytes but only {APP_MAX_SIZE} bytes "
                f"fit after 0x{APP_ADDRESS:08X}")

    # A Cortex-M image starts with its vector table:
    #   word 0 = initial stack pointer, word 1 = address of Reset_Handler
    stack_ptr, reset_handler = struct.unpack_from("<II", data, 0)
    if not SRAM_START <= stack_ptr <= SRAM_END:
        return (f"first word 0x{stack_ptr:08X} is not a valid stack pointer - "
                "is this really an application .bin?")
    if not APP_ADDRESS <= (reset_handler & ~1) < APP_ADDRESS + len(data):
        return (f"reset handler 0x{reset_handler:08X} is outside the image - "
                f"was the application linked at 0x{APP_ADDRESS:08X}? "
                "(check FLASH ORIGIN in its linker script)")
    return None


def send_firmware(port, data):
    """Send the image and return the bootloader's reply line."""
    with serial.Serial(port, baudrate=115200, timeout=REPLY_TIMEOUT_S,
                       write_timeout=WRITE_TIMEOUT_S) as ser:
        print(f"Connected to {ser.name}")
        ser.reset_input_buffer()   # discard anything left over

        # Start signal + end marker: the image size, so the bootloader knows
        # how many pages to erase and when the last byte has arrived.
        ser.write(struct.pack("<I", len(data)))

        sent = 0
        start = time.time()
        while sent < len(data):
            chunk = data[sent:sent + CHUNK_SIZE]
            ser.write(chunk)
            sent += len(chunk)
            pct = 100 * sent // len(data)
            print(f"\rSending: {sent}/{len(data)} bytes ({pct}%)", end="", flush=True)
        ser.flush()
        print(f"\nSent in {time.time() - start:.2f} s, waiting for bootloader...")

        reply = ser.read_until(b"\n")
        return reply.decode(errors="replace").strip()


def main():
    parser = argparse.ArgumentParser(
        description="Send an application .bin to the Lab 3 USB bootloader.")
    parser.add_argument("bin", nargs="?", type=Path, default=DEFAULT_BIN,
                        help=f"firmware image to send (default: {DEFAULT_BIN})")
    parser.add_argument("-p", "--port",
                        help="serial port, e.g. COM6 or /dev/ttyACM0 (default: auto-detect)")
    args = parser.parse_args()

    if not args.bin.is_file():
        sys.exit(f"Error: {args.bin} not found - build the application first.")
    data = args.bin.read_bytes()

    problem = check_image(data)
    if problem:
        sys.exit(f"Error: {problem}")

    port = args.port or find_bootloader_port()
    if port is None:
        print("Error: bootloader COM port not found. Available ports:")
        for p in list_ports.comports():
            print(f"  {p.device}: {p.description}")
        sys.exit("Is the board's USB USER port connected, and is the bootloader "
                 "running? (press RESET)  Or pass --port explicitly.")

    print(f"Image: {args.bin} ({len(data)} bytes)")
    try:
        reply = send_firmware(port, data)
    except serial.SerialException as exc:
        sys.exit(f"Error: serial port problem: {exc}")

    if not reply:
        sys.exit("Error: no reply from bootloader (timed out).")
    print(f"Bootloader: {reply}")
    if not reply.startswith("OK"):
        sys.exit(1)


if __name__ == "__main__":
    main()
