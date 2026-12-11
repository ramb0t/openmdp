#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Generate DFU-ready Intel HEX for the Miniware MDP-M01 V3.64D bootloader.

Validates:
- Binary fits inside the 208 KiB application flash region (0x08008000..0x0803BFFF).
- Vector table initial MSP satisfies (msp & 0x2FFF0000) == 0x20000000 (< 0x20010000).
- Checks the practical 169.5 KiB (173,520 B) single-.HEX DFU ceiling on the M01's
  512 KiB virtual FAT12 disk (hard ceiling 176,720 B / 485.5 KiB free space).
  If exceeded, also emits page-aligned split _1.hex and _2.hex files.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import struct
import sys

APP_BASE_DEFAULT = 0x08008000
APP_MAX_BYTES = 208 * 1024
SINGLE_HEX_PRACTICAL_MAX = 173_520  # 169.5 KiB (reserves ~9 KiB for Linux FW1.HEX primer)
SINGLE_HEX_HARD_MAX = 176_720       # 172.6 KiB (485.5 KiB free FAT12 space / 2.8125)
DFU_FREE_BYTES = 497_152            # 971 free 512 B clusters on M01 virtual DFU disk
FLASH_PAGE_BYTES = 2048


def ihex_record(rec_type: int, addr16: int, payload: bytes) -> str:
    length = len(payload)
    body = bytes([length, (addr16 >> 8) & 0xFF, addr16 & 0xFF, rec_type]) + payload
    chk = (-sum(body)) & 0xFF
    return f":{body.hex().upper()}{chk:02X}\r\n"


def encode_ihex(data: bytes, base_addr: int) -> bytes:
    out: list[str] = []
    cur_upper: int | None = None
    offset = 0
    total = len(data)

    while offset < total:
        addr = base_addr + offset
        upper = (addr >> 16) & 0xFFFF
        if upper != cur_upper:
            out.append(ihex_record(0x04, 0x0000, struct.pack(">H", upper)))
            cur_upper = upper
        # Keep each 16-byte record within the current 64 KiB segment
        seg_rem = 0x10000 - (addr & 0xFFFF)
        chunk_len = min(16, total - offset, seg_rem)
        out.append(ihex_record(0x00, addr & 0xFFFF, data[offset : offset + chunk_len]))
        offset += chunk_len

    out.append(ihex_record(0x01, 0x0000, b""))
    return "".join(out).encode("ascii")


def main() -> int:
    ap = argparse.ArgumentParser(description="Build M01 DFU-ready Intel HEX from app .bin")
    ap.add_argument("input_bin", type=Path, help="Input raw binary (linked at 0x08008000)")
    ap.add_argument("output_hex", type=Path, help="Output Intel HEX path")
    ap.add_argument("--base", type=lambda s: int(s, 0), default=APP_BASE_DEFAULT,
                    help="Base flash address (default: 0x08008000)")
    args = ap.parse_args()

    data = args.input_bin.read_bytes()
    n = len(data)
    if n < 8:
        sys.exit(f"ERROR: input binary too small ({n} bytes)")
    if args.base != APP_BASE_DEFAULT:
        sys.exit(f"SAFETY ABORT: base address {args.base:#010x} != {APP_BASE_DEFAULT:#010x}")
    if n > APP_MAX_BYTES:
        sys.exit(f"SAFETY ABORT: binary size {n} B exceeds 208 KiB app flash ({APP_MAX_BYTES} B)")

    msp, reset_vec = struct.unpack_from("<II", data, 0)
    if (msp & 0x2FFF0000) != 0x20000000:
        sys.exit(f"SAFETY ABORT: initial MSP {msp:#010x} fails V3.64D bootloader mask (<0x20010000)")
    if not (args.base <= reset_vec < args.base + APP_MAX_BYTES) or (reset_vec & 1) == 0:
        sys.exit(f"SAFETY ABORT: Reset_Handler {reset_vec:#010x} is invalid")

    args.output_hex.parent.mkdir(parents=True, exist_ok=True)
    # Pad to a 16-byte boundary with 0xFF (erased flash value) so every Intel HEX
    # data record has uniform 16-byte length (:10...) for strict V3.64D parsers.
    pad = (-n) & 15
    if pad:
        data = data + (b"\xFF" * pad)
        n = len(data)
    hex_bytes = encode_ihex(data, args.base)
    args.output_hex.write_bytes(hex_bytes)

    if n <= SINGLE_HEX_PRACTICAL_MAX:
        assert len(hex_bytes) < DFU_FREE_BYTES
        print(
            f"DFU HEX OK (single): {args.output_hex} "
            f"({n} B bin -> {len(hex_bytes)} B hex, "
            f"{SINGLE_HEX_PRACTICAL_MAX - n} B below 169.5 KiB practical ceiling)"
        )
        return 0

    # Exceeds practical single-.HEX DFU ceiling: also emit page-aligned split _1/_2.hex
    split = ((n // 2) + FLASH_PAGE_BYTES - 1) & ~(FLASH_PAGE_BYTES - 1)
    p1 = args.output_hex.with_name(f"{args.output_hex.stem}_1{args.output_hex.suffix}")
    p2 = args.output_hex.with_name(f"{args.output_hex.stem}_2{args.output_hex.suffix}")
    h1 = encode_ihex(data[:split], args.base)
    h2 = encode_ihex(data[split:], args.base + split)
    p1.write_bytes(h1)
    p2.write_bytes(h2)
    status = "HARD CEILING EXCEEDED" if n > SINGLE_HEX_HARD_MAX else "above 169.5 KiB practical ceiling"
    print(
        f"DFU HEX SPLIT ({status}): {n} B bin -> "
        f"{p1.name} ({len(h1)} B), {p2.name} ({len(h2)} B)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
