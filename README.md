# OpenMDP

**Independent, clean-room MIT replacement firmware, host automation suite, and WebSerial dashboard for the Miniware MDP-M01 wireless bench controller.**

OpenMDP replaces the M01's application firmware behind the factory V3.64D bootloader (`0x08008000`) while leaving the bootloader, stock settings, boot logo, and module firmware (**MDP-P905**, **MDP-P906**, **MDP-L1060**) untouched — bringing confirmed radio control, a dark high-contrast instrument UI, hardware-enforced safety limits, dual **SCPI + NDJSON** USB scripting, a Python CLI + MCP server, and a zero-build WebSerial bench dashboard.

---

## Screenshots

### On-Device UI (320×240 RGB565 Strip Renderer)

| Home Dashboard (Multi-Channel Grid) | Focus View (Live Sequence + Dual Sparkline) |
| :---: | :---: |
| ![Home Dashboard](docs/images/ui_home.png) | ![Focus View with Sequence](docs/images/ui_focus_seq.png) |
| **On-Device Soft-Limit Editor** | **Guided Pairing & Software Slot Swap** |
| ![On-Device Soft-Limit Editor](docs/images/ui_soft_limits.png) | ![Guided Pairing and Slot Swap](docs/images/ui_pairing_swap.png) |

### Zero-Build WebSerial Dashboard (`web/` — Instant Demo Mode)

![OpenMDP WebSerial Dashboard](docs/images/web_dashboard.png)

*(All screenshots above are reproduced from OpenMDP's own SDL2 simulator and browser Demo Mode using synthetic demo data.)*

---

## Status & Features

**Verified on STM32F103VCT6 MDP-M01 hardware** (`main` / `v0.3.x`):

- **Compact, deterministic embedded C++20 firmware:** **~142.2 KiB flash / 25.8 KiB RAM** — comfortably below the **169.5 KiB** single-`.HEX` DFU ceiling and 208 KiB app slot (48 KiB SRAM total), built with `-fno-exceptions -fno-rtti -Os -flto`, **0 warnings**, **0 heap**, **0 soft-float**, and **0 forbidden symbols**.
- **Confirmed Si24R1 2.4 GHz radio control:** Per-slot desired-state reconciler for **P905**, **P906**, and **L1060** (CC / CV / CR / CP) with RF echo confirmation, link-quality stats (`ACK %`, misses, retries), and **latched dependable OFF** (continues transmitting OFF until confirmed).
- **Defense-in-depth safety model:**
  - **Bare-metal STM32 IWDG** (~2.0 s hardware watchdog, SWD-safe via `DBGMCU_CR.DBG_IWDG_STOP`).
  - **Front-panel soft-limit authority & editor:** USB/MCP can only *tighten* (lower) per-channel V/I/W ceilings; raising or clearing limits requires the physical M01 front panel.
  - **Supervisory trips & diagnostics:** Firmware-side OVP, OCP, OPP, OTP, and on-time Timer backstops, plus live measurement-mismatch detection and on-device **Remote Lock** (`LOC` badge).
  - **Strict host watchdog:** Optional timeout automatically turns off host-enabled outputs if the host stalls or crashes — read-only queries *never* feed the watchdog (explicit `ping` / `wdog_ping` / `SYST:WDOG:FEED` or control commands required).
  - **Bounded software calibration trim (`cal_trim`):** Per-channel offset (±500 mV / ±200 mA) and gain (±50,000 ppm) trim with soft limits enforced on both trimmed and raw wire values.
- **Standalone List / Sequence Mode:** Up to 32 timed steps per channel (`50 ms`–`24 h` dwell, finite or infinite loops), RF-confirmation gated, with fail-safe OFF on completion, pause, abort, watchdog expiry, or fault.
- **Guided On-Device Pairing & Software Slot Swap:** Interactive channel-78 pairing (`0x05`/`0x06`) plus non-destructive slot reordering (`wire_slot` preserved across swaps) stored in OpenMDP's own ping-pong flash — never touching stock `0x0803C000` or `RX_ADDR.TXT`.
- **Dual SCPI + NDJSON over USB CDC:** Hand-written, zero-heap, fixed-point parser auto-dispatched on byte 0 (`'{'` -> NDJSON, otherwise SCPI) with IEEE 488.2 common commands, channel lists `(@1,2)`, error queue, and push streaming (`2 / 5 / 10 Hz`).
- **Host CLI, Sweeps & MCP Server (`host/`):** Python client, `openmdp` CLI (`status`, `set`, `load`, `limits`, `cal-trim`, `preset`, `group`, `swap`, `seq`, `sweep`, `off`, `save`, `scpi`), and pure-stdlib JSON-RPC 2.0 MCP stdio server (`openmdp-mcp`) with `--read-only`, `--watchdog-ms`, and `--export-dir`.
- **Zero-build WebSerial Dashboard (`web/`):** Pure static HTML/CSS/ES-module browser UI with HiDPI dual-trace sparklines, confirm-before-apply editing, console inspector, and instant 4-channel Demo Mode.

---

## Safety & Flash Map

OpenMDP boots behind the factory V3.64D bootloader at `0x08008000` and enforces strict flash isolation so returning to Miniware's stock firmware is always one standard DFU copy away:

| Flash Region | Address Range | Size | Owner | OpenMDP Policy |
|---|---|---|---|---|
| **Bootloader** | `0x08000000–0x08007FFF` | 32 KiB | Factory V3.64D DFU | **Never erased or written** |
| **Application** | `0x08008000–0x0803BFFF` | 208 KiB | OpenMDP firmware | Linked here (`<= 169.5 KiB` single-`.HEX` DFU) |
| **Stock Settings** | `0x0803C000–0x0803C7FF` | 2 KiB | Miniware stock app | **Read-only** (inherits existing pairings & colors) |
| **OpenMDP Config** | `0x0803C800–0x0803D7FF` | 4 KiB | OpenMDP (2×2 KiB A/B) | Ping-pong CRC32 config, limits, trims, presets, swaps |
| **Boot Logo** | `0x0803D800–0x0803FFFF` | 10 KiB | Factory BMP (`8310 B`) | **Never erased or written** |
| **W25Q64 SPI Flash** | `0x000000–0x7FFFFF` | 8 MiB | Stock FAT + `RX_ADDR.TXT` | **Read-only by default** (`OPENMDP_ENABLE_W25Q64_WRITE=0`) |

> **DFU Safety Note:** The stock V3.64D bootloader only write-protects `< 0x08008000` and will erase any page in `0x08008000–0x0803FFFF` targeted by a `.HEX` file. Always generate and flash images with [`tools/make_dfu_hex.py`](tools/make_dfu_hex.py), [`tools/flash_dfu.sh`](tools/flash_dfu.sh), or [`tools/flash_swd.sh`](tools/flash_swd.sh), which enforce strict `[0x08008000, 0x0803C000)` bounds, `<= 16`-byte Intel HEX records, and valid initial MSP (`< 0x20010000`) before writing.

---

## Quick Start

### 1. Desktop SDL2 Simulator & C++ Unit Tests

Requires CMake 3.20+, Ninja, a C++20 compiler, and `sdl2`:

```bash
cmake -B build-sim -G Ninja -DOPENMDP_TARGET=sim
cmake --build build-sim
ctest --test-dir build-sim --output-on-failure

# Interactive 3x-scaled simulator window (keys A-E/1-5, Arrow keys, F12 screenshot)
./build-sim/openmdp_sim

# Headless/interactive TCP bridge for host CLI, sweeps, sequences, or MCP server
./build-sim/openmdp_sim --tcp 9001
```

### 2. STM32F103VCT6 Firmware Build & Flash

Requires **STM32CubeCLT** GNU ARM toolchain (`14.3.1`), CMake, and Ninja:

```bash
cmake -B build-stm32 -G Ninja -DOPENMDP_TARGET=stm32 -DCMAKE_TOOLCHAIN_FILE=cmake/stm32f103.cmake
cmake --build build-stm32

# Option A — Flash over ST-LINK/V2.1 SWD (verifies [0x08008000, 0x0803C000); never mass-erases)
./tools/flash_swd.sh build-stm32/openmdp.elf

# Option B — Build & flash DFU single Intel HEX (validates <= 169.5 KiB ceiling & FW.RDY)
python3 tools/make_dfu_hex.py build-stm32/openmdp.bin build-stm32/openmdp_dfu.hex
./tools/flash_dfu.sh build-stm32/openmdp_dfu.hex
```

### 3. Python CLI, Sweeps, Sequences & MCP Server (`host/`)

```bash
pip install -e "./host[serial]"   # or `pip install -e ./host` for zero-dep TCP & MCP

# Inspect bench & control PSU / L1060 channels (replace /dev/ttyACM0 with tcp://127.0.0.1:9001 for sim)
openmdp --port /dev/ttyACM0 info
openmdp --port /dev/ttyACM0 status
openmdp --port /dev/ttyACM0 set 3 --v 5.0 --i 1.5 --on --wait
openmdp --port /dev/ttyACM0 load 4 --mode CR --r 12.5 --on --wait
openmdp --port /dev/ttyACM0 off --wait

# Program & run a standalone firmware sequence or a host-driven safety-guarded sweep
openmdp --port /dev/ttyACM0 seq load 1 --steps "3.3:1.0:1.0:on,5.0:1.0:1.0:on" --repeat 2 --start
openmdp --port /dev/ttyACM0 sweep 3 --param voltage --start 1.0 --stop 5.0 --steps 5 --i 1.0 --max-v 6.0 --apply-limits --csv sweep.csv

# Reorder channels in software (preserves radio wire_slot; run `save` to persist)
openmdp --port /dev/ttyACM0 swap 1 3 && openmdp --port /dev/ttyACM0 save

# Pure-stdlib MCP JSON-RPC 2.0 stdio server (use --read-only for monitor-only agents)
openmdp-mcp --port /dev/ttyACM0 --watchdog-ms 5000

# End-to-end host + MCP test suite (spawns headless simulator automatically)
python3 -m unittest discover -s host/tests -v
```

### 4. Zero-Build WebSerial Dashboard (`web/`)

```bash
python3 -m http.server 8080 --directory web
# Open http://localhost:8080 (Demo Mode starts automatically; click "Connect USB" in Chromium/Chrome/Edge for hardware)

# Run Node.js 18+ protocol-fidelity tests (zero npm dependencies)
node --test web/tests/protocol.test.mjs
```

---

## Known Caveats & Roadmap

- **Shared USB development PID (`1209:0001`):** OpenMDP currently uses `pid.codes`' shared private-testing ID (`1209:0001`, product string `"OpenMDP M01"`). Request a dedicated USB PID before distributing public prebuilt binaries.
- **Linux USB DFU (`vfat` writeback vs. `mcopy` / ST-Link):** The factory V3.64D virtual FAT12 disk expects synchronous sequential sector writes. `tools/flash_dfu.sh` mounts with `-o sync` and streams 512 B sectors to an 8.3 filename (`FW.HEX`); if a particular Linux kernel's `vfat` driver still triggers `.ERR`, copy using `mcopy` (`mtools`) directly to the unmounted block device or flash via ST-Link SWD (`./tools/flash_swd.sh`). See [`docs/user-guide.md`](docs/user-guide.md#4-flashing--stock-recovery).
- **Hardware variants untested:** **MDP-M01P** battery power-latch (`PD11`) support and **GD32F303VET6** PCB v1.3+ units have not yet been bench-tested (the binary links conservatively for 256 KiB flash / 48 KiB SRAM and leaves `PD11` untouched on standard M01).
- **W25Q64 SPI-flash logging:** Write/erase opcodes are compiled OFF by default (`OPENMDP_ENABLE_W25Q64_WRITE=0`) because the stock 8 MiB FAT volume spans the entire chip; enabling raw log writes without shrinking/repartitioning stock FAT could overwrite stock files.
- **Planned:** Non-blocking on-device screenshots (`HCOP:DATA?`), USB MSC CSV telemetry export, multi-slot fast waveform streaming (`FETC:ARR`), and upstream sigrok `scpi-pps` profile.

---

## Documentation

| Document | Contents |
|---|---|
| [`docs/user-guide.md`](docs/user-guide.md) | Front-panel controls (A–E & encoders), safety model, SCPI & NDJSON quick reference, flashing & stock recovery |
| [`host/README.md`](host/README.md) | Python client library, `openmdp` CLI subcommands, sweeps, sequences, and `openmdp-mcp` MCP server setup |
| [`web/README.md`](web/README.md) | Zero-build WebSerial dashboard, browser Demo Mode, and protocol test suite |
| [`docs/spec.md`](docs/spec.md) | Architecture specification, platform constraints, Cortex-M3 toolchain decisions, and milestones |
| [`docs/hardware-and-protocol.md`](docs/hardware-and-protocol.md) | Verified M01 pinout, flash map, FSMC/ILI9341 init, Kailh encoder decoding, and Si24R1 radio wire protocol |
| [`docs/prior-art.md`](docs/prior-art.md) | Survey of prior MDP ecosystem projects and community requirements |

---

## License & Clean-Room Statement

Licensed under the **MIT License** ([`LICENSE`](LICENSE)). Independent clean-room implementation built from documented hardware and protocol interoperability facts. Not affiliated with Miniware or e-Design. No proprietary Miniware source code, fonts, or firmware images — and no GPL-3.0 code from third-party projects — are included in this repository.
