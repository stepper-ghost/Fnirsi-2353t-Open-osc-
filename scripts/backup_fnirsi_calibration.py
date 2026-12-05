#!/usr/bin/env python3
"""Verify and save the 2C53T factory page from a running OpenOSC guest over USB CDC."""
import argparse
import hashlib
import re
from pathlib import Path
from zlib import crc32

PAGE_BYTES = 4096
CHUNK_BYTES = 64


def query(port, command, maximum):
    request = command.encode("ascii") + b"\n"
    if port.write(request) != len(request):
        raise ValueError(f"incomplete request for {command}")
    reply = port.read_until(b"\n", size=maximum + 2)
    if not reply.endswith(b"\n"):
        raise ValueError(f"no complete reply to {command}")
    return reply.rstrip(b"\r\n")


def hex_reply(port, command, length):
    reply = query(port, command, length * 2)
    if len(reply) != length * 2 or not re.fullmatch(rb"[0-9A-Fa-f]+", reply):
        raise ValueError(f"invalid hex reply to {command}")
    return bytes.fromhex(reply.decode("ascii"))


def verify_page(port):
    identity = query(port, "*IDN?", 120).split(b",")
    if len(identity) != 4 or identity[:2] != [b"OpenOSC", b"FNIRSI 2C53T"]:
        raise ValueError("the serial port does not identify as OpenOSC on FNIRSI 2C53T")

    def read_page():
        return b"".join(
            hex_reply(port, f"CAL:FACT:DATA? {offset}", CHUNK_BYTES)
            for offset in range(0, PAGE_BYTES, CHUNK_BYTES)
        )

    expected = int.from_bytes(hex_reply(port, "CAL:FACT:CRC?", 4), "big")
    first = read_page()
    second = read_page()
    actual = crc32(first)
    if first != second or actual != expected:
        raise ValueError("the two page reads or their CRC-32 disagree")
    if first == b"\x00" * PAGE_BYTES or first == b"\xff" * PAGE_BYTES:
        raise ValueError("the factory page is blank")
    return first, actual


def save_page(output, page, before=None):
    if before is not None and before.read_bytes() != page:
        raise ValueError("the page differs from the pre-installation backup")
    with output.open("xb") as file:
        file.write(page)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Requires a compatible guest already installed. Use the OpenScope "
               "factory-calibration backup instructions before your first firmware change.",
    )
    parser.add_argument("port", help="the FNIRSI USB CDC port, for example COM5 or /dev/ttyACM0")
    parser.add_argument("output", type=Path, help="new .bin file (existing files are preserved)")
    parser.add_argument("--compare", type=Path, help="optional pre-installation .bin to compare")
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.exit(1, f"{parser.prog}: this command requires pyserial\n")
    try:
        with serial.Serial(args.port, baudrate=115200, timeout=3, write_timeout=3) as port:
            port.reset_input_buffer()
            page, checksum = verify_page(port)
        save_page(args.output, page, before=args.compare)
        digest = hashlib.sha256(page).hexdigest()
        print(f"Saved {len(page)} bytes to {args.output}. CRC-32 {checksum:08X}, SHA-256 {digest}")
    except (OSError, ValueError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")


if __name__ == "__main__":
    main()
