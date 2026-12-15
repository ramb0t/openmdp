# OpenMDP

Alternative firmware for the Miniware **MDP-M01** wireless bench controller, plus a Python CLI, MCP server, and WebSerial dashboard.

It replaces only the M01's application image behind the stock V3.64D bootloader (`0x08008000`). Your bootloader, stock settings, boot logo, and module firmware (**P905**, **P906**, **L1060**) stay untouched, so going back to Miniware's firmware is a normal DFU drag-and-drop away.

## Screenshots

### On-Device UI (320×240)

| Home Grid | Focus View (Sequence + Sparkline) |
| :---: | :---: |
| ![Home Dashboard](docs/images/ui_home.png) | ![Focus View with Sequence](docs/images/ui_focus_seq.png) |
| **On-Device Soft Limits** | **Pairing & Slot Swap** |
| ![On-Device Soft-Limit Editor](docs/images/ui_soft_limits.png) | ![Guided Pairing and Slot Swap](docs/images/ui_pairing_swap.png) |

### WebSerial Dashboard (`web/`)

![OpenMDP WebSerial Dashboard](docs/images/web_dashboard.png)

*Captured from the SDL2 desktop simulator and browser demo mode.*

## What's Implemented

Bench-tested on **STM32F103VCT6** MDP-M01 hardware (`v0.4.0`, ~142 KiB flash / 26 KiB RAM):

- **Confirmed 2.4 GHz radio control:** Desired-state reconciler over the Si24R1 for **P905**, **P906**, and **L1060** (CC / CV / CR / CP). Tracks RF echo confirmation, link stats (`ACK %`, misses, retries), and keeps resending OFF until the module confirms it.
- **Safety limits & watchdogs:**
  - Per-channel V/I/W soft limits enforced in firmware; USB/MCP can only lower them, while raising or clearing requires the physical M01 front panel.
  - Firmware supervisory trips (OVP, OCP, OPP, OTP, on-time timer), live measurement-mismatch detection, and front-panel **Remote Lock** (`LOC`).
  - Optional host watchdog that shuts off host-enabled outputs if your script or agent hangs (read-only queries don't reset it; requires control commands or explicit `ping` / `SYST:WDOG:FEED`).
  - STM32 hardware watchdog (~2 s IWDG, automatically paused during SWD halt).
  - Bounded software calibration trim (`±500 mV` / `±200 mA`, `±5%` gain), checked against soft limits on both trimmed and raw wire values.
- **Standalone sequences (List mode):** Up to 32 timed steps per channel (`50 ms`–`24 h` dwell, finite or infinite repeat), gated on RF confirmation and failing safe to OFF on stop, pause, fault, or watchdog expiry.
- **On-device pairing & slot swap:** Guided channel-78 pairing and software slot reordering stored in OpenMDP's own flash pages without touching stock `0x0803C000` or `RX_ADDR.TXT`.
- **SCPI + NDJSON over USB CDC:** Single serial port dispatching on byte 0 (`{` for NDJSON, anything else for SCPI), with IEEE 488.2 commands, channel lists `(@1,2)`, error queue, and `2 / 5 / 10 Hz` telemetry streaming.
- **Python CLI, sweeps & MCP server (`host/`):** `openmdp` CLI (`status`, `set`, `load`, `limits`, `cal-trim`, `preset`, `group`, `swap`, `seq`, `sweep`, `off`, `save`, `scpi`) and a stdlib-only MCP stdio server (`openmdp-mcp`) supporting `--read-only`, `--watchdog-ms`, and `--export-dir`.
- **Static WebSerial dashboard (`web/`):** Plain HTML/CSS/JS (no build step or npm packages) with live V/I sparklines, staged setpoint edits, a protocol console, and an offline 4-channel demo mode.

## Flash Map & Recovery

OpenMDP keeps its own config separate from Miniware's regions so stock pairings and recovery stay intact:

| Region | Address Range | Size | Owner | Policy |
|---|---|---|---|---|
| Bootloader | `0x08000000–0x08007FFF` | 32 KiB | Factory V3.64D DFU | Never touched |
| Application | `0x08008000–0x0803BFFF` | 208 KiB | OpenMDP | Linked here (`<= 169.5 KiB` for single-`.HEX` DFU) |
| Stock Settings | `0x0803C000–0x0803C7FF` | 2 KiB | Miniware stock app | Read-only (inherits existing pairings & colors) |
| OpenMDP Config | `0x0803C800–0x0803D7FF` | 4 KiB | OpenMDP (2×2 KiB A/B) | Ping-pong CRC32 config, limits, trims, presets, swaps |
| Boot Logo | `0x0803D800–0x0803FFFF` | 10 KiB | Factory BMP (`8310 B`) | Never touched |
| W25Q64 SPI Flash | `0x000000–0x7FFFFF` | 8 MiB | Stock FAT + `RX_ADDR.TXT` | Read-only by default (`OPENMDP_ENABLE_W25Q64_WRITE=0`) |

> **Flashing note:** The stock V3.64D bootloader only write-protects `< 0x08008000` and will happily erase pages up to `0x0803FFFF` if a `.HEX` file addresses them. Use [`tools/make_dfu_hex.py`](tools/make_dfu_hex.py), [`tools/flash_dfu.sh`](tools/flash_dfu.sh), or [`tools/flash_swd.sh`](tools/flash_swd.sh) — they verify `[0x08008000, 0x0803C000)` bounds, `<= 16`-byte HEX records, and initial MSP (`< 0x20010000`) before writing.

## Getting Started

### Desktop Simulator & C++ Tests

Requires CMake 3.20+, Ninja, a C++20 compiler, and `sdl2`:

```bash
cmake -B build-sim -G Ninja -DOPENMDP_TARGET=sim
cmake --build build-sim
ctest --test-dir build-sim --output-on-failure

# 3x-scaled interactive window (keys A-E/1-5, arrow keys, F12 screenshot)
./build-sim/openmdp_sim

# Expose a TCP bridge for the Python CLI, sweeps, sequences, or MCP server
./build-sim/openmdp_sim --tcp 9001
```

### STM32 Firmware Build & Flash

Requires an `arm-none-eabi` GCC toolchain with C++20 and `newlib-nano` (e.g., STM32CubeCLT GNU ARM 14.3.1 — auto-detected from `PATH` or `/opt/st/stm32cubeclt_*`, or pass `-DSTM32_TOOLCHAIN_DIR=/path/to/bin`), CMake, and Ninja:

```bash
cmake -B build-stm32 -G Ninja -DOPENMDP_TARGET=stm32 -DCMAKE_TOOLCHAIN_FILE=cmake/stm32f103.cmake
cmake --build build-stm32

# Option A: ST-LINK/V2.1 over SWD (bounds-checked; never mass-erases)
./tools/flash_swd.sh build-stm32/openmdp.elf

# Option B: Factory USB DFU (validates single-.HEX size and checks FW.RDY)
python3 tools/make_dfu_hex.py build-stm32/openmdp.bin build-stm32/openmdp_dfu.hex
./tools/flash_dfu.sh build-stm32/openmdp_dfu.hex
```

### Python CLI & MCP Server (`host/`)

```bash
pip install -e "./host[serial]"   # or `pip install -e ./host` for TCP & MCP without pyserial

# Replace /dev/ttyACM0 with tcp://127.0.0.1:9001 to talk to the simulator
openmdp --port /dev/ttyACM0 info
openmdp --port /dev/ttyACM0 status
openmdp --port /dev/ttyACM0 set 3 --v 5.0 --i 1.5 --on --wait
openmdp --port /dev/ttyACM0 load 4 --mode CR --r 12.5 --on --wait
openmdp --port /dev/ttyACM0 off --wait

# Firmware sequence or host-driven safety-guarded sweep
openmdp --port /dev/ttyACM0 seq load 1 --steps "3.3:1.0:1.0:on,5.0:1.0:1.0:on" --repeat 2 --start
openmdp --port /dev/ttyACM0 sweep 3 --param voltage --start 1.0 --stop 5.0 --steps 5 --i 1.0 --max-v 6.0 --apply-limits --csv sweep.csv

# Reorder slots in software (run `save` to persist)
openmdp --port /dev/ttyACM0 swap 1 3 && openmdp --port /dev/ttyACM0 save

# MCP stdio server (add --read-only for monitor-only agents)
openmdp-mcp --port /dev/ttyACM0 --watchdog-ms 5000

# End-to-end host + MCP tests (spawns the simulator automatically)
python3 -m unittest discover -s host/tests -v
```

### WebSerial Dashboard (`web/`)

```bash
python3 -m http.server 8080 --directory web
# Open http://localhost:8080 (starts in Demo Mode; click "Connect USB" in Chromium/Chrome/Edge for hardware)

# Node.js 18+ protocol tests (no npm install needed)
node --test web/tests/protocol.test.mjs
```

## Caveats & Roadmap

- **Temporary USB PID (`1209:0001`):** Currently uses `pid.codes`' shared testing ID (`"OpenMDP M01"`). A dedicated PID will be requested before publishing prebuilt binaries.
- **Linux USB DFU quirks:** The V3.64D virtual FAT12 disk wants synchronous sequential sector writes. `tools/flash_dfu.sh` mounts with `-o sync` and streams 512 B blocks to `FW.HEX`; if your kernel's `vfat` driver still triggers `.ERR`, copy directly to the unmounted block device with `mcopy` (`mtools`) or flash over ST-Link SWD. See [`docs/user-guide.md`](docs/user-guide.md#4-flashing--stock-recovery).
- **Untested hardware revisions:** **MDP-M01P** (battery latch on `PD11`) and **GD32F303VET6** PCB v1.3+ units haven't been bench-tested yet. The binary links conservatively for 256 KiB flash / 48 KiB RAM and leaves `PD11` untouched on standard M01s.
- **W25Q64 logging:** SPI-flash writes are compiled out by default (`OPENMDP_ENABLE_W25Q64_WRITE=0`) because stock FAT spans the full 8 MiB chip; enabling raw writes without repartitioning would risk overwriting stock files.
- **Next up:** Non-blocking on-device screenshots (`HCOP:DATA?`), USB MSC CSV log export, multi-slot fast waveform streaming (`FETC:ARR`), and an upstream sigrok `scpi-pps` driver.

## Docs

| Document | Contents |
|---|---|
| [`docs/user-guide.md`](docs/user-guide.md) | Front-panel controls, safety model, SCPI & NDJSON reference, flashing & stock recovery |
| [`host/README.md`](host/README.md) | Python client, `openmdp` CLI, sweeps, sequences, and `openmdp-mcp` setup |
| [`web/README.md`](web/README.md) | WebSerial dashboard, demo mode, and protocol tests |
| [`docs/spec.md`](docs/spec.md) | Architecture spec, platform limits, and toolchain tradeoffs |
| [`docs/hardware-and-protocol.md`](docs/hardware-and-protocol.md) | M01 pinout, flash map, FSMC/ILI9341 init, Kailh encoder decoding, and Si24R1 radio protocol |
| [`docs/prior-art.md`](docs/prior-art.md) | Notes on other MDP projects and community feedback |

## License

MIT ([`LICENSE`](LICENSE)). Written from scratch for hardware and protocol interoperability; not affiliated with Miniware or e-Design, and no proprietary firmware, fonts, or third-party GPL code are included.
