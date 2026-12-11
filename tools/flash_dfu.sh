#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Safe USB DFU flash script for Miniware MDP-M01 (V3.64D virtual FAT12 bootloader).
#
# Usage:
#   ./tools/flash_dfu.sh [build-stm32/openmdp_dfu.hex]
#
# Options (via env vars):
#   DFU_PRIMER=1      Pre-copy a 200-line FW1.HEX primer (only for old kernels with vfat quirks).
#   DFU_DEV=/dev/sdX  Override block device auto-detection.
#
# Safety checks:
# - Validates every Intel HEX data record stays strictly inside [0x08008000, 0x0803C000).
# - Validates initial MSP satisfies V3.64D bootloader mask ((msp & 0x2FFF0000) == 0x20000000).
# - Verifies file size fits the 512 KiB virtual FAT12 disk (497,152 B free).
# - Mounts via udisksctl, flashes, waits for re-enumeration, verifies OPENMDP.RDY,
#   and unmounts cleanly.

set -euo pipefail

HEX="${1:-build-stm32/openmdp_dfu.hex}"

if [[ ! -f "$HEX" ]]; then
    echo "ERROR: HEX file not found: $HEX" >&2
    exit 1
fi

# 1. Pre-flight Intel HEX bounds & vector-table safety verification.
python3 - "$HEX" "${DFU_PRIMER:-0}" <<'PY'
import pathlib, struct, sys

hex_path = pathlib.Path(sys.argv[1])
use_primer = sys.argv[2] == "1"
raw = hex_path.read_bytes()
APP_START = 0x08008000
APP_END = 0x0803C000
DFU_FREE_BYTES = 497_152
PRIMER_RESERVE_BYTES = 9_216 if use_primer else 0
MAX_HEX_BYTES = DFU_FREE_BYTES - PRIMER_RESERVE_BYTES

if len(raw) == 0 or len(raw) > MAX_HEX_BYTES:
    sys.exit(
        f"SAFETY ABORT: HEX size {len(raw)} B exceeds DFU budget ({MAX_HEX_BYTES} B"
        f"{', reserving 9 KiB for FW1.HEX primer' if use_primer else ''})"
    )

upper = None
saw_eof = False
vec_bytes = bytearray(8)
vec_seen = [False] * 8
data_records = 0

for lineno, line_b in enumerate(raw.splitlines(), 1):
    line = line_b.decode("ascii").strip()
    if not line:
        continue
    if saw_eof:
        sys.exit(f"SAFETY ABORT: unexpected trailing record after EOF on line {lineno}")
    if not line.startswith(":"):
        sys.exit(f"SAFETY ABORT: invalid Intel HEX line {lineno}")
    rec = bytes.fromhex(line[1:])
    if len(rec) < 5 or (sum(rec) & 0xFF) != 0:
        sys.exit(f"SAFETY ABORT: checksum/length error on line {lineno}")
    count = rec[0]
    addr16 = (rec[1] << 8) | rec[2]
    rtype = rec[3]
    if len(rec) != 5 + count:
        sys.exit(f"SAFETY ABORT: length mismatch on line {lineno} (count={count}, bytes={len(rec) - 5})")
    payload = rec[4 : 4 + count]

    if rtype == 0x04:
        if count != 2 or addr16 != 0:
            sys.exit(f"SAFETY ABORT: invalid ELA record on line {lineno}")
        upper = ((payload[0] << 8) | payload[1]) << 16
    elif rtype == 0x00:
        if count == 0 or count > 16:
            sys.exit(
                f"SAFETY ABORT: data record on line {lineno} has {count} bytes "
                "(must be 1..16 B; >20 B overruns V3.64D bootloader parser)"
            )
        if upper is None:
            sys.exit(f"SAFETY ABORT: data record on line {lineno} precedes initial ELA (type 04) record")
        addr = upper + addr16
        end = addr + count
        if addr < APP_START or end > APP_END:
            sys.exit(
                f"SAFETY ABORT: line {lineno} writes [{addr:#010x}..{end:#010x}), "
                f"outside safe app flash [{APP_START:#010x}..{APP_END:#010x})!"
            )
        data_records += 1
        for i, b in enumerate(payload):
            off = (addr + i) - APP_START
            if 0 <= off < 8:
                vec_bytes[off] = b
                vec_seen[off] = True
    elif rtype == 0x05:
        if count != 4:
            sys.exit(f"SAFETY ABORT: invalid Start Linear Address record on line {lineno}")
    elif rtype == 0x01:
        if count != 0:
            sys.exit(f"SAFETY ABORT: invalid EOF record on line {lineno}")
        saw_eof = True
    else:
        sys.exit(f"SAFETY ABORT: unsupported Intel HEX record type 0x{rtype:02x} on line {lineno}")

if not saw_eof or data_records == 0:
    sys.exit("SAFETY ABORT: HEX missing data records or EOF (:00000001FF)")
if not all(vec_seen):
    sys.exit("SAFETY ABORT: HEX does not populate vector table at 0x08008000")

msp, rst = struct.unpack("<II", bytes(vec_bytes))
if (msp & 0x2FFF0000) != 0x20000000 or not (0x20000000 < msp <= 0x2000C000):
    sys.exit(
        f"SAFETY ABORT: initial MSP {msp:#010x} invalid "
        "(must be in (0x20000000, 0x2000C000] for 48 KiB STM32F103VCT6 and V3.64D mask)"
    )
if not (APP_START <= rst < APP_END) or (rst & 1) == 0:
    sys.exit(f"SAFETY ABORT: Reset_Handler {rst:#010x} invalid Thumb address")

print(
    f"HEX safety check OK: {hex_path} ({len(raw)} B, {data_records} records, "
    f"MSP={msp:#010x}, Reset={rst:#010x})"
)
PY

find_dfu_dev() {
    if [[ -n "${DFU_DEV:-}" ]]; then
        if [[ ! -b "$DFU_DEV" ]]; then
            echo "ERROR: DFU_DEV='$DFU_DEV' is not a block device" >&2
            return 1
        fi
        echo "$DFU_DEV"
        return 0
    fi
    python3 - <<'PY'
import json, subprocess, sys

out = subprocess.check_output(
    ["lsblk", "-J", "-b", "-p", "-o", "NAME,LABEL,MODEL,SIZE"],
    text=True,
)
data = json.loads(out)
matches = []

def walk(nodes):
    for node in nodes or []:
        name = node.get("name") or ""
        label = (node.get("label") or "").strip()
        model = (node.get("model") or "").strip()
        try:
            size = int(node.get("size") or 0)
        except (TypeError, ValueError):
            size = 0
        is_dfu_label = label.startswith("DFU") or ("DFU Disk" in model)
        # V3.64D virtual FAT12 disk is strictly 512 KiB (524,288 bytes).
        if is_dfu_label and size == 524288:
            matches.append((name, label, model))
        walk(node.get("children"))

walk(data.get("blockdevices"))

if len(matches) == 0:
    sys.exit(1)
if len(matches) > 1:
    desc = ", ".join(f"{n} (label={l!r}, model={m!r})" for n, l, m in matches)
    sys.exit(
        f"ERROR: multiple 512 KiB DFU block devices detected ({desc}). "
        "Disconnect other DFU devices or set DFU_DEV=/dev/sdX explicitly."
    )
print(matches[0][0])
PY
}

mount_dfu() {
    local dev="$1"
    local mnt
    # Omit -r so mount points containing spaces (e.g. 'DFU V3_64_D') are not \x20-escaped.
    mnt="$(lsblk -no MOUNTPOINT "$dev" | head -n 1)"
    if [[ -n "$mnt" ]]; then
        echo "$mnt"
        return 0
    fi
    local out
    # Mount with -o sync so the root-directory entry (FW.HEX) and 512 B data sectors
    # are flushed synchronously in Windows order (without -o sync, Linux vfat page-cache
    # writeback reorders metadata/data and triggers V3.64D .ERR on the first file).
    if ! out="$(udisksctl mount -b "$dev" -o sync 2>/dev/null)"; then
        out="$(udisksctl mount -b "$dev")"
    fi
    mnt="$(printf '%s\n' "$out" | sed -n 's/^Mounted .* at //p' | sed 's/\.$//')"
    if [[ -z "$mnt" || ! -d "$mnt" ]]; then
        echo "ERROR: failed to determine mount point from: $out" >&2
        return 1
    fi
    echo "$mnt"
}

DEV="$(find_dfu_dev || true)"
if [[ -z "$DEV" ]]; then
    echo "ERROR: M01 DFU disk not found. Hold Key 1 (leftmost) while powering on M01 over USB." >&2
    exit 1
fi

echo "Found M01 DFU device: $DEV"
MNT="$(mount_dfu "$DEV")"
echo "Mounted at: $MNT"

# Refuse to flash onto a dirty/post-session DFU disk (require a fresh empty DFU session).
if compgen -G "$MNT/*.ERR" >/dev/null 2>&1 \
    || compgen -G "$MNT/*.RDY" >/dev/null 2>&1 \
    || compgen -G "$MNT/*.NOT" >/dev/null 2>&1 \
    || compgen -G "$MNT/*.HEX" >/dev/null 2>&1; then
    echo "ERROR: DFU disk already contains prior session files (.HEX/.RDY/.ERR/.NOT)! Unplug and replug M01 holding Key 1 for a fresh DFU session (do not delete files on the virtual disk)." >&2
    udisksctl unmount -b "$DEV" >/dev/null 2>&1 || true
    exit 1
fi

# 2. Optional 200-line FW1.HEX primer (opt-in via DFU_PRIMER=1 only; modern Linux kernels
# flush OPENMDP.HEX cleanly on the first copy, whereas an unterminated FW1.HEX primer
# triggers an immediate V3.64D FW1.ERR + USB disconnect on Fedora 6.x!).
if [[ "${DFU_PRIMER:-0}" == "1" ]]; then
    PRIMER="$(mktemp /tmp/openmdp_fw1.XXXXXX.hex)"
    trap 'rm -f "$PRIMER"' EXIT
    head -n 200 "$HEX" > "$PRIMER"
    echo "Copying 200-line FW1.HEX primer..."
    cp "$PRIMER" "$MNT/FW1.HEX"
    sync
    sleep 3
fi

# 3. Stream full Intel HEX sequentially in 512 B sectors to short 8.3 name FW.HEX.
echo "Flashing $HEX -> $MNT/FW.HEX (512 B synchronous sectors)..."
dd if="$HEX" of="$MNT/FW.HEX" bs=512 conv=fsync status=none
sync

# 4. Wait for V3.64D bootloader to flash and re-enumerate USB mass storage.
echo "Waiting for bootloader re-enumeration..."
# Wait up to 8 s for the pre-flash mount to drop (USB disconnect on EOF), then give
# udisks2 time to register the re-enumerated block device before remounting.
for _ in $(seq 1 16); do
    if ! mountpoint -q "$MNT" 2>/dev/null; then
        break
    fi
    sleep 0.5
done
if mountpoint -q "$MNT" 2>/dev/null; then
    udisksctl unmount -b "$DEV" >/dev/null 2>&1 || true
fi
sleep 1

DEV=""
for _ in $(seq 1 20); do
    cand="$(find_dfu_dev || true)"
    if [[ -n "$cand" ]] && udisksctl info -b "$cand" >/dev/null 2>&1; then
        DEV="$cand"
        break
    fi
    sleep 0.5
done

if [[ -z "$DEV" ]]; then
    echo "ERROR: DFU disk did not reappear after flash; flash is UNVERIFIED. Unplug/replug holding Key 1 for a fresh DFU session." >&2
    exit 1
fi

MNT="$(mount_dfu "$DEV")"
echo "Re-mounted at: $MNT"
ls -la "$MNT"

STATUS=0
if compgen -G "$MNT/*.ERR" >/dev/null 2>&1 || compgen -G "$MNT/*.NOT" >/dev/null 2>&1; then
    echo "ERROR: Bootloader reported .ERR/.NOT on DFU disk! Flash did NOT commit cleanly; unplug/replug holding Key 1 for a fresh session (do not delete files) and retry." >&2
    STATUS=1
elif [[ -f "$MNT/FW.RDY" ]]; then
    echo "OK: Bootloader reported FW.RDY (zero .ERR). Power-cycle M01 and verify firmware version via USB CDC (*IDN?)."
else
    echo "ERROR: FW.RDY not found after re-mount! Unplug/replug holding Key 1 and retry." >&2
    STATUS=1
fi

udisksctl unmount -b "$DEV" >/dev/null 2>&1 || true
exit "$STATUS"
