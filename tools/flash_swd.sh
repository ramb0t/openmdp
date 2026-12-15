#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Safe SWD flash script for Miniware MDP-M01 (STM32F103VCT6) via ST-LINK/V2.1.
# Explicitly verifies that EVERY loadable section lies strictly inside the
# 208 KiB application region (0x08008000..0x0803BFFF) and that initial MSP
# satisfies V3.64D bootloader's < 0x20010000 check. NEVER runs mass_erase.

set -euo pipefail

ELF="${1:-build-stm32/openmdp.elf}"

if [[ ! -f "$ELF" ]]; then
    echo "ERROR: ELF file not found: $ELF" >&2
    exit 1
fi

OBJDUMP="$(command -v arm-none-eabi-objdump || true)"
if [[ -z "$OBJDUMP" ]]; then
    for cand in /opt/st/stm32cubeclt_*/GNU-tools-for-STM32/bin/arm-none-eabi-objdump \
                /Applications/STM32CubeCLT*/GNU-tools-for-STM32/bin/arm-none-eabi-objdump; do
        if [[ -x "$cand" ]]; then
            OBJDUMP="$cand"
            break
        fi
    done
fi
if [[ -z "$OBJDUMP" ]]; then
    echo "ERROR: arm-none-eabi-objdump not found in PATH or STM32CubeCLT directories." >&2
    exit 1
fi

# Verify all LOAD section LMAs stay inside [0x08008000, 0x0803C000) and check MSP.
python3 - "$ELF" "$OBJDUMP" <<'PY'
import re, struct, subprocess, sys

elf, objdump = sys.argv[1], sys.argv[2]
APP_START = 0x08008000
APP_END   = 0x0803C000

out = subprocess.check_output([objdump, "-h", elf], text=True)
lines = out.splitlines()
found_load = False
for i, line in enumerate(lines):
    m = re.match(r"^\s*\d+\s+(\S+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+", line)
    if not m:
        continue
    name, size_s, vma_s, lma_s = m.groups()
    flags = lines[i + 1] if i + 1 < len(lines) else ""
    size = int(size_s, 16)
    lma  = int(lma_s, 16)
    if "LOAD" in flags and size > 0:
        found_load = True
        end = lma + size
        if lma < APP_START or end > APP_END:
            sys.exit(
                f"SAFETY ABORT: section {name} LMA [{lma:#010x}..{end:#010x}) "
                f"falls outside safe app region [{APP_START:#010x}..{APP_END:#010x})!"
            )

if not found_load:
    sys.exit("SAFETY ABORT: no LOAD sections found in ELF!")

# Inspect vector table initial SP at 0x08008000
vec = subprocess.check_output([objdump, "-s", "-j", ".isr_vector", elf], text=True)
m = re.search(r"^\s*8008000\s+([0-9a-fA-F]{8})\s+([0-9a-fA-F]{8})", vec, re.MULTILINE)
if not m:
    sys.exit("SAFETY ABORT: .isr_vector not found at 0x08008000!")
# objdump -s prints bytes in memory order (little-endian hex)
msp = struct.unpack("<I", bytes.fromhex(m.group(1)))[0]
rst = struct.unpack("<I", bytes.fromhex(m.group(2)))[0]
if (msp & 0x2FFF0000) != 0x20000000:
    sys.exit(f"SAFETY ABORT: initial MSP {msp:#010x} fails bootloader check (<0x20010000)!")
if not (APP_START <= rst < APP_END) or (rst & 1) == 0:
    sys.exit(f"SAFETY ABORT: Reset_Handler {rst:#010x} invalid Thumb entry in app flash!")

print(f"Safety check OK: {elf} (MSP={msp:#010x}, Reset={rst:#010x}, all LOADs in 0x08008000..0x0803BFFF)")
PY

exec openocd \
    -f interface/stlink.cfg \
    -c "transport select swd" \
    -f target/stm32f1x.cfg \
    -c "program ${ELF} verify reset exit"
