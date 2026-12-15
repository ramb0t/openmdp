# OpenMDP specification (v0.1 baseline)

What a replacement application firmware for the Miniware MDP-M01 controller must do, and the
limits it must stay inside. This v0.1 baseline locks the core architecture (embedded C++20,
hand-written RGB565 tile/strip UI, hand-written SCPI + NDJSON over USB CDC) following live SWD
inspection of the target M01 and Cortex-M3 toolchain measurements.

The firmware replaces only the M01's application. The factory bootloader, the modules (P905,
P906, L1060) and their firmware stay stock, and going back to Miniware's firmware must always be
one DFU copy away. For current v0.4.0 implemented features and exact command tables, see
[`../README.md`](../README.md) and [`user-guide.md`](user-guide.md). Prior ecosystem projects are
surveyed in [`prior-art.md`](prior-art.md); the verified hardware map, register tables and radio
protocol live in [`hardware-and-protocol.md`](hardware-and-protocol.md).

## Goals

1. **Reliable control.** Every setting either reaches the module and is confirmed from the
   module's own report, or fails with a named error. The stock firmware sends each setting over
   radio once and reports nothing.
2. **Standard scriptable USB.** SCPI over the USB serial port, covering everything the front
   panel can do, for every module type.
3. **A clearer UI.** All channels visible at once, one obvious way to change a value, and the
   cause shown when something trips, sleeps or drops off the radio.
4. **Agent access.** An MCP server on the PC wraps the SCPI interface. Limits that keep an agent
   safe are enforced in the firmware, not in the server.

Out of scope for the first release: replacing the bootloader, changing module firmware, waking a
sleeping module, clearing a module's own latched protection (both need a key press on the
module), updating modules over radio, languages other than English, and the MDP-M01P battery
variant beyond detecting it.

## Platform limits

| Limit | Value | Consequence |
|---|---|---|
| App flash | 0x08008000–0x0803BFFF, 208 KiB | Link there; never erase or write below 0x08008000 |
| Single-`.HEX` DFU ceiling | 172.6 KiB hard (`176,720 B`) / **169.5 KiB** practical on Linux (`173,520 B` with 200-line `FW1.HEX` primer) | Decoded from bootloader FAT12 BPB (485.5 KiB free after 13 dummy clusters, 2.8125× Intel HEX expansion); stay ≤ 169.5 KiB for single-file DFU or emit split `_1`/`_2.HEX` |
| Stock settings page | 0x0803C000 | Read, never written, so stock firmware keeps its pairing and settings |
| Own settings | 0x0803C800–0x0803D7FF, unused (`0xFF`) under stock firmware | OpenMDP's ping-pong settings, limits, user calibration and slot overrides live here, out of reach of the USB disk |
| Boot logo | 0x0803D800, 8310 bytes | Leave untouched |
| MCU | STM32F103VCT6 (256 KiB, 48 KiB RAM) or GD32F303VET6 (512 KiB, 64 KiB) by PCB revision; verified on STM32F103VCT6 hardware (`DBGMCU_IDCODE` `0x10036414`, Cortex-M3 r1p1, 256 KiB flash, 48 KiB RAM, RDP off) | One binary sized for the smaller part; nothing stored above 0x0803FFFF |
| RAM | 48 KiB | No framebuffer (320×240×16 bpp is 150 KiB); draw in tiles |
| Boot handoff | Bootloader jumps only if the initial stack pointer is below 0x20010000 | Set VTOR, clear the interrupt state the bootloader leaves, reset USB |
| LCD | ILI9341 on FSMC; live SWD registers: `BCR1=0x00005011` (`MBKEN=1`, 16-bit, `WREN=1`, `EXTMOD=1`), `BTR1=0x00000F01` (read `ADDSET=1`, `DATAST=15`), `BWTR1=0x00000300` (write `ADDSET=0`, `DATAST=3`) | The app does its own FSMC and panel init, matching the bootloader's verified sequence (full sequence in [`hardware-and-protocol.md`](hardware-and-protocol.md)) |
| Peripheral power | On PCB v1.21, PD11 switches power to the LCD, SPI flash and radio | Leave PD11 as the bootloader set it and never reset port D; stock drives it only on the M01P |
| Debug | SWD shares the JTAG pin group with the radio (PB3, PB4, PA15) | Always write `AFIO->MAPR` whole with `SWJ_CFG = 0b010` ("JTAG off, SWD on"); `SWJ_CFG` is write-only and reads back undefined on STM32/GD32 |

The image is built in **embedded C++20** (`-fno-exceptions -fno-rtti -fno-threadsafe-statics
-fno-use-cxa-atexit -Os -flto`) with **STM32CubeCLT GNU 14.3.1**
(`/opt/st/stm32cubeclt_1.21.0/GNU-tools-for-STM32/bin`, complete C++20 + `newlib-nano` +
`arm-none-eabi-gdb`; optional `starm-clang` 21.1.1 `-Oz -flto` preset cuts Cortex-M3 code size
~14–16%; do not rely on Fedora's `arm-none-eabi-gcc-cs`, which lacks `g++` and `newlib-nano`) and
CMake/Ninja, with no vendor HAL. Output is emitted as a `.bin` plus the `.hex` form accepted by the
stock DFU disk (single `.HEX` up to 169.5 KiB, or split `_1`/`_2.HEX` above that). Host simulator
builds use system `gcc`/`g++`, CMake/Ninja and SDL2.

## Radio link

The stock M01 keeps one pending control frame for all six slots, lets a later setting silently
replace it, resends a stale frame when the channel changes with one queued, and jams if a frame
is queued for an offline slot. OpenMDP replaces that with a desired-state model.

Each slot holds a desired state (voltage, current, output, and for a load its mode, resistance
and power) and a reported state decoded from poll replies. A reconciler sends the control frame
for any field where the two differ, repeats it on later poll cycles, and raises "not confirmed"
after a bounded number of tries. Slots are independent: a setting for one slot never delays,
replaces or re-targets a setting for another, and selecting a channel on screen only sets the
module focus indicator byte `[7]` (never changing which settings are sent or targeted). Where a
module echoes a setpoint the echo confirms it; where it does not (the output switch), the next
poll's state does.

A setting for an offline, sleeping, locked or error-flagged slot is refused at once with that
reason. OFF is the exception: it is always attempted.

Each slot keeps link statistics (missed polls, retries, time since last reply), shown on screen
and readable over USB; short range is the commonest complaint about the stock unit.

A pairing made under stock keeps working: the module IDs in the stock settings page and the
addresses in `RX_ADDR.TXT` on the SPI-flash volume are read and never written. Pairing is started
only from the front panel; no USB command can start a re-pair on its own.

Calibration follows stock: each module's offset and gain come from its info reply. On top of
that, a per-module user correction (offset and gain for V and I) is stored on the M01, for
modules whose own calibration is off.

Control-frame encoders are checked byte for byte against frames produced by the stock image under
emulation, and compared with the independent implementations in `prior-art.md`, before any of
them is sent to a live module. The L1060 resistance and power registers are tried on an unloaded
module first; registers whose meaning is unknown (L1060 tests, 0x0F–0x13) are not sent at all.

## Safety

- No output is turned on at boot, on USB connect, or when a module comes back online.
- An output that turned itself off is never turned back on automatically.
- Out-of-range values are refused, never clamped. Limits are the module's ratings (P905
  30 V / 5 A / 90 W, P906 30 V / 10 A / 300 W, L1060 60 V / 10 A / 100 W, CR 10 mΩ–4 kΩ)
  and, below those, a per-slot soft limit the user sets on the device.
- Soft limits can be lowered over USB but raised only from the front panel. They are checked
  below every interface, including any legacy binary mode.
- A front-panel "all off" works in every state, including remote lock.
- When a command changes both voltage and current, the one that decreases is sent first.
- With an output on, the firmware compares the module's measurements with the setting and flags
  a mismatch (for example a supply reporting CV while its input has collapsed).
- Optional host watchdog: outputs the host turned on go off if the host is silent for a set time.
- Supervisory trips (over-voltage, over-current, over-power, over-temperature, timer) run on the
  M01 at the poll rate. They are documented as slow backstops, not as fast protection.

## USB interface

The single USB CDC serial port speaks **SCPI + NDJSON**, auto-dispatched on byte 0 (`'{'` routes a
line to the NDJSON handler; all other lines go to SCPI), one command per line, with the IEEE 488.2
common commands and an error queue (see [Architecture Decisions](#architecture-decisions-v01-locked)).
M0–M2 run CDC-only; optional USB MSC/logging is evaluated in M3. Setters return once queued; `*OPC?`
answers when every pending setting is confirmed
or has failed, and failures land in `SYST:ERR?`. Channels are addressed with `INST:NSEL` or a
channel list. The command names follow the EEZ BB3 set where one exists, so that a sigrok
`scpi-pps` profile for the supplies is a small upstream patch; sigrok has no generic fallback and
no place for a load.

| Area | Commands (sketch) |
|---|---|
| Common | `*IDN? *RST *CLS *OPC *OPC? *ESE *ESR? *SRE *STB? *WAI` |
| System | `SYST:ERR? SYST:VERS? SYST:REM SYST:LOC SYST:RWL SYST:COMM:TIM SYST:WDOG:FEED SYST:CHAN:COUN? SYST:CONF:SAVE` |
| Channels | `INST:NSEL n`, `INST:CAT?` (slot, type, online, state), `SYST:LINK?` (link statistics) |
| Source | `VOLT v [,(@list)]`, `CURR i`, `VOLT:LIM`, `CURR:LIM`, `APPL v,i` |
| Output | `OUTP ON\|OFF [,(@list)]`, `OUTP:PROT:CLE` (M01-side trips only) |
| Measure | `MEAS:VOLT? MEAS:CURR? MEAS:POW? MEAS:TEMP? MEAS:VOLT:INP? MEAS:ALL?` |
| Load | `FUNC CURR\|VOLT\|RES\|POW`, `RES r`, `POW p` |
| Status | `STAT:OPER:COND?` (CV, CC, on, confirmed), `STAT:QUES:COND?` (offline, locked, error, tripped, mismatch) |
| Data | `FETC:ARR` for the fast sample stream; `SENS:ENER?` for Ah/Wh counters; `HCOP:DATA?` for a screenshot |
| Sequences | `LIST:VOLT`, `LIST:CURR`, `LIST:DWEL`, `LIST:COUN`, `INIT`, `ABOR` |

`*RST` turns every output off and leaves setpoints alone. The parser is a compact hand-written
SCPI + NDJSON parser (~6–10 KiB flash, no heap, fixed-point mV/mA formatting via `std::to_chars`,
never linking `_printf_float`), chosen over `scpi-parser` (12.9 KiB) to save flash and avoid
soft-float bloat (see [Architecture Decisions](#architecture-decisions-v01-locked)). The transport is plain USB serial, which PyVISA and sigrok reach without a driver; USBTMC can
follow if a tool needs it. The firmware identifies as its own device rather than Miniware's USB
VID:PID (currently using `pid.codes` shared private-testing ID `1209:0001` during development;
a dedicated PID is required before public binary redistribution).

The MCP server lives on the PC, as every instrument MCP server surveyed does. It exposes typed
tools (status, set, output, load mode, measure, wait, log) and no raw SCPI by default, with a
read-only mode. It can start now on the existing `mdp` library and stock firmware, carrying its
own per-channel limits until the firmware enforces them, and move to SCPI later.

## Front panel

The home page shows all paired slots at once: voltage, current, power, output state, CV/CC (or
load mode), link quality, and a plain-language state for anything not normal (asleep, offline,
locked, tripped, not confirmed). A focus page shows one slot with large digits, set values,
limits, input voltage, temperature, energy counters and a rolling graph.

One encoder sets voltage and the other current; pushing an encoder moves the digit cursor, and
the field being edited is unmistakable. A dedicated key toggles the focused output, and a long
press on it turns everything off. Whether edits apply live or on confirm is a setting, default
confirm. A value refused or limited by a power or input limit says so on screen.

Features beyond stock, in rough priority: per-slot names and soft limits; presets; Ah, Wh and
elapsed-time counters with min/max; supervisory trips with the cause shown; linked channels
(tracking setpoints, common on/off); sequences (list mode) for supplies and the load that also
run without a PC; battery charge and discharge helpers with termination and capacity; logging to
the SPI-flash disk as CSV; screenshots that never stall the control loop; a guided pairing page;
brightness, buzzer and LED settings; a remote-control indicator.

Drawing uses a hand-written RGB565 tile/strip renderer (320×16 strip = 10 KiB RAM, DMA2 to
ILI9341) with clean-room pre-rendered fonts; the same C++20 app code runs in the SDL2 desktop
simulator (and optional WASM later). Trimmed LVGL v9 was evaluated and rejected (see
[Architecture Decisions](#architecture-decisions-v01-locked)). The Kailh encoders are not standard
quadrature (one detent edge carries no direction) and need their own decoder.

## Architecture Decisions (v0.1 locked)

All three core architecture choices are locked for v0.1 based on measured Cortex-M3
(`-mcpu=cortex-m3 -mthumb --specs=nano.specs --specs=nosys.specs --gc-sections`) toolchain data:

| Area | Locked choice (v0.1) | Rejected alternative | Measured Cortex-M3 rationale |
|---|---|---|---|
| Language & toolchain | **Embedded C++20** (`-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -Os -flto`) on **STM32CubeCLT GNU 14.3.1** (optional `starm-clang` 21.1.1 `-Oz -flto` preset) | Bare-metal C11 | Core 6-slot state + reconciler + Si24R1 codec + 320×16 strip + dispatcher micro-benchmark: GCC 14.3.1 C11 **2,192 B** vs clean C++20 **2,336 B** (+144 B / +6.6%), **0 B** `.data`, identical **11,400 B** `.bss`; `starm-clang` 21.1.1 (`-Oz -flto`) C11 **1,892 B** vs C++20 **1,964 B** (+72 B / +3.8%). Gives `constexpr` register tables, strong unit types, `std::span` and `std::to_chars` (~2 KiB smaller than `snprintf`). Codebase policy forbids exceptions (+6,376 B), `_printf_float` (+14.3 KiB), `abort`, heap allocation, and `std::string_view::substr()` (+456 B + `_impure_data`; use `remove_prefix()`), verified via ELF symbol inspection (`arm-none-eabi-nm`). |
| UI rendering | **Hand-written RGB565 tile/strip renderer** (`320×16` strip = 10 KiB RAM, DMA2 to ILI9341; same C++20 app code in SDL2 desktop simulator and optional WASM later) | Trimmed LVGL v9 | Minimal linked LVGL 9.6.0 (`label/bar/btn/chart/line/flex`, 2 fonts, 10 KiB partial buf + 12 KiB LVGL heap, all extras off) takes **122.1 KiB flash / 22.4 KiB RAM** before any OpenMDP screens, forcing CDC-only and risking split `.HEX` (150–185 KiB CDC-only; 168–208+ KiB / 42–49 KiB RAM with MSC+FatFs does not fit 48 KiB RAM). The tile/strip renderer projects **56–80 KiB / 20–24 KiB RAM** (CDC-only) and **75–102 KiB / 29–34 KiB RAM** (with optional MSC+FatFs), staying well under the **169.5 KiB** single-`.HEX` DFU ceiling. |
| USB wire protocol | **Hand-written SCPI + NDJSON** auto-dispatched on byte 0 `'{'` over a single USB CDC port (fixed-point mV/mA via `std::to_chars`, no `_printf_float`; CDC-only for M0–M2, optional MSC/logging evaluated in M3) | SCPI-only (`scpi-parser`) | `scpi-parser` (`libscpi`) measures **12.9 KiB** (~9–11 KiB after `--gc-sections`; soft-float risk if `strtod` enabled). A compact hand-written SCPI + NDJSON parser using `std::to_chars` (**660 B** vs `snprintf` int **2,584 B** vs float **15,012 B**) lands at **~6–10 KiB flash** while preserving PyVISA/sigrok SCPI compatibility and adding structured JSON lines for scripts and the MCP server. |

## Implementation roadmap

- **Milestone 0 — Boot, LCD & simulator:** Link and boot cleanly behind the stock bootloader at
  `0x08008000` (VTOR, interrupt/USB cleanup, PD11 preserved, SWD-safe `SWJ_NOJTAG` remap), bring
  up FSMC + ILI9341 with the verified SWD timings, decode the Kailh encoders and keys, and stand up
  a desktop SDL2 simulator running the same UI and core state machine.
- **Milestone 1 — Radio & read-only telemetry:** Implement the Si24R1 SPI1 driver, read-only loader
  for stock settings (`0x0803C000`) and `RX_ADDR.TXT`, the desired-state reconciler core, and
  read-only polling/telemetry for P905, P906 and L1060 (readings cross-checked against stock M01)
  with per-slot link statistics.
- **Milestone 2 — USB CDC, confirmed control & safety:** Bring up USB CDC (CDC-only) with the
  hand-written SCPI + NDJSON protocol (auto-dispatched on byte 0 `'{'`), wire confirmed
  setpoint/output control through the reconciler (control frames checked byte-for-byte against
  stock under emulation before live tests), and enforce per-slot soft limits, front-panel all-off,
  host watchdog and supervisory trips.
- **Milestone 3 — Full UI & advanced features:** Complete home and focus screens (rolling graphs,
  presets, Ah/Wh counters, linked channels, guided pairing), full L1060 modes (CC/CV/CR/CP),
  per-module user calibration trim, standalone macros/sequences, CSV logging and non-blocking
  screenshots, and the PC-side MCP server.

## Verification

Protocol codecs, the reconciler, the SCPI layer and the UI build and run on the PC against a
simulated module set. The same UI code renders screenshots there, so most behaviour and every
screen is reviewed without hardware. Radio frames are compared with the stock image under
emulation. On hardware the order is: boot and draw; read-only polling compared with stock
readings; setpoints on an unloaded module; then loaded sweeps against the L1060.

## Open questions

1. Public or private repository. **Resolved (licence & clean-room):** clean-room MIT (`LICENSE`),
   keeping compatibility with OpenWare and BSD-licensed libraries; no GPL-3.0 code from OpenMDP-RE
   or proprietary Miniware assets may enter the tree. A read-only re-check of
   `ScaleDIN/mdp-open-firmware` confirmed it remains unlicensed (all rights reserved, single
   2026-11-09 push, GD32F303VET6 + single P906 only, no USB/L1060, bundled with patched Miniware
   binaries), so OpenMDP proceeds 100% clean-room rather than forking or contributing there.
2. **Resolved:** Keeping the name **OpenMDP** (clean-room MIT replacement firmware, distinct from
   the dormant GPL-3.0 `Nikolas-S/OpenMDP-RE` hardware-documentation repository).
3. Stand alone, or offer this as OpenWare's M01 firmware?
4. **Resolved:** Hardware inspection confirmed a genuine STM32F103VCT6
   (`DBGMCU_IDCODE` `0x10036414`, Cortex-M3 r1p1, 256 KiB flash, 48 KiB RAM, RDP off). PCB revision
   still needs visual confirmation if opened, so firmware leaves PD11 as set by the bootloader.
5. Keep a legacy mode for the stock `5A 5A` binary protocol, so existing PC tools still work?
6. **Deferred to M3:** M0–M2 run USB CDC-only; optional USB MSC + FatFs logging/screenshots over
   W25Q64 will be evaluated in Milestone 3 (the tile renderer leaves ~70 KiB flash / ~14 KiB RAM
   margin for it).
7. Update through the stock DFU disk only, or add a small loader of our own for updates over
   serial, as OpenWare does?
8. Should a pairing made under OpenMDP be written back to the stock settings page and
   `RX_ADDR.TXT`, so stock sees it too? Baseline says no.
9. **Partially resolved (`hardware-and-protocol.md` §7.1):** Poll byte `[7]` is strictly
   `(poll_slot == selected_slot)` (a selected-slot indicator, not a wave-sample request), and
   live bench tests confirmed that P906 and L1060 act on control frames sent with `byte[7] == 0`.
   Whether modules populate fresh distinct values in the older intra-packet samples (`samples[0..2]`
   for PSU, `sample[0]` for L1060) when `byte[7] == 0` remains to be verified on hardware before
   enabling multi-slot fast waveform streaming (`FETC:ARR`); OpenMDP currently uses only the newest
   sample (`samples[3]` / `samples[1]`).
10. **Partially resolved (`hardware-and-protocol.md` §7.2):** P905 (`len == 0x1B`, BCD5 V + BCD4 I)
    and P906 (`len == 0x1C`, BCD5 V + BCD5 I) echo setpoints in `0x07` replies, and L1060 `len == 0x1C`
    `0x0A` replies carry one 5-byte `[reg][3][3B val]` TLV. While V (`0x03`) and I (`0x02`) L1060
    echoes are established, whether L1060 firmware actively cycles `0x0D` (R) and `0x0E` (P) tags
    across poll replies still requires a dedicated bench packet capture.
