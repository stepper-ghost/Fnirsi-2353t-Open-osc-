#!/usr/bin/env python3
"""Generate a local OpenOSC assembler input from the FNIRSI 2C53T V1.2.0 stock app."""

import argparse
import hashlib
from pathlib import Path


# OpenScope-2C53T scripts/test_stock_h2_table.py at e5fdee06679deaed0de69b648381786263055cce.
STOCK_SHA256 = "a17c5c35c97bb898f15672a1747bc1041d8ed507c16999ddba0d1e4e2ec0c760"
FPGA_SHA256 = "5a0e73384e496bdb3b3d591b852bec2e806e70cbc71439c9829695324efd5c3b"
FPGA_OFFSET = 0x4AD19
FPGA_LENGTH = 115_638


def extract(stock: bytes) -> bytes:
    if hashlib.sha256(stock).hexdigest() != STOCK_SHA256:
        raise ValueError("expected the exact FNIRSI APP_2C53T_V1.2.0_251015.bin image")
    payload = stock[FPGA_OFFSET:FPGA_OFFSET + FPGA_LENGTH]
    if len(payload) != FPGA_LENGTH or hashlib.sha256(payload).hexdigest() != FPGA_SHA256:
        raise ValueError("FPGA configuration payload is incomplete or invalid")
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stock", type=Path)
    parser.add_argument("assembly", type=Path)
    args = parser.parse_args()
    try:
        if args.assembly.suffix.lower() != ".s":
            raise ValueError("the assembler output path must use the .S suffix")
        binary = args.assembly.with_suffix(".bin")
        if binary.resolve() == args.stock.resolve():
            raise ValueError("the extracted payload must have a different path from the stock image")
        payload = extract(args.stock.read_bytes())
        args.assembly.parent.mkdir(parents=True, exist_ok=True)
        binary.write_bytes(payload)
        # GAS treats backslashes as escape characters; use slash-separated paths.
        path = binary.resolve().as_posix().replace('"', r'\"')
        args.assembly.write_text(
            '.section .rodata.openosc_fnirsi_fpga,"a",%progbits\n'
            ".global openosc_fnirsi_fpga_start\n"
            ".type openosc_fnirsi_fpga_start,%object\n"
            "openosc_fnirsi_fpga_start:\n"
            f'.incbin "{path}"\n'
            ".size openosc_fnirsi_fpga_start, .-openosc_fnirsi_fpga_start\n",
            encoding="utf-8",
        )
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
