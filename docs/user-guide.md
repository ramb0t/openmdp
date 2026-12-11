# OpenMDP User Guide

Practical reference for operating an **MDP-M01** running OpenMDP from the front panel, automating it over USB CDC (**SCPI + NDJSON**), and flashing or restoring factory firmware safely.

---

## 1. Front-Panel Controls

The MDP-M01 has five softkeys (**A–E**, left to right: `PE6`–`PE2`) and two Kailh thumbwheel encoders (**L-ENC** on the left, **R-ENC** on the right). A **long press** is ~500 ms.

> **Universal Emergency Stop:** **Hold D** triggers **ALL OFF** from **every** screen (Home, Focus, Tools, Soft-Limit Editor, and Pairing), aborts active sequences, and overrides Remote Lock. In Tools and Soft-Limit Editor, a **short press on D** also triggers ALL OFF.

### Home View (Multi-Channel Dashboard)

Shows all paired channels (2×2 or 2×3 grid) with live V / I / W readouts, operating mode (`CV`, `CC`, `CR`, `CP`, `OFF`, `ERR`), RF link `ACK %`, and active fault/trip/lock badges.

| Control | Action |
|---|---|
| **L-ENC** / **A** / **B** | Select previous / next paired channel |
| **C** (short) | Open **Focus** view for the selected channel (or **Pairing** if no channels are paired) |
| **C** (hold) | Open **Tools** menu |
| **D** (short) | Toggle output ON/OFF for the selected channel |
| **D** (hold) | **ALL OFF** across all channels (aborts sequences) |
| **E** (short) | Cycle LCD backlight (`25% / 50% / 75% / 100%`) |
| **E** (hold) | Toggle bottom RF link diagnostics strip |

### Focus View (Single-Channel Control & Sparkline)

Displays large digits, setpoints, input voltage, temperature, `Wh` / `Ah` energy counters, ON-time, RF link stats, live Sequence progress bar (when running), and a rolling dual-trace V + I sparkline.

Edit mode defaults to **Confirm** (edits stage safely as an amber draft until confirmed with **C**; concurrent host updates cancel a stale draft safely). Live edit mode can be toggled in Tools, though L1060 load-mode changes *always* require explicit confirmation with **C**.

| Control | Action |
|---|---|
| **L-ENC** | Select edit field — CCW: left field (PSU `V` / Load `Mode`); CW: right field (PSU `I` / Load setpoint) |
| **R-ENC** | Adjust selected setpoint (or Load mode while OFF) within effective soft limits |
| **A** | Cancel active draft edit; otherwise return to **Home** |
| **B** (short) | Cycle adjustment step size (`fine / medium / coarse`) |
| **B** (hold) | Open the **On-Device Soft-Limit Editor** for this channel |
| **C** | Confirm & send draft edit (or start draft in Confirm mode; or clear a latched supervisory trip while output is OFF) |
| **D** (short) | Toggle channel output ON/OFF |
| **D** (hold) | **ALL OFF** |
| **E** (short) | Cycle sparkline trace (`V+I` -> `V` -> `I`) |
| **E** (hold) | Cycle LCD backlight |

### Tools Menu

Scrollable 12-item bench configuration menu (`Hold C` from Home):

| Row | Item | Short C | Hold C / R-ENC |
|---:|---|---|---|
| 1–4 | **Preset 1–4** | Recall preset (outputs forced OFF safely) | **Hold C:** Stage current setpoints into preset |
| 5 | **Linked Group** | Toggle group outputs ON/OFF | **R-ENC:** Cycle channel mask · **Hold C:** Toggle Track-V |
| 6 | **Sequence** | Start / Pause / Resume sequence on selected CH | **R-ENC:** Select channel · **Hold C:** Stop sequence |
| 7 | **Soft Limits** | Open On-Device Soft-Limit Editor | — |
| 8 | **Remote Lock** | Toggle USB Remote Lock (`LOC` badge) | **R-ENC:** Toggle |
| 9 | **Edit Mode** | Toggle `Confirm` vs. `Live` editing | **R-ENC:** Toggle |
| 10 | **Buzzer** | Toggle audible key/alert buzzer | **R-ENC:** Toggle |
| 11 | **Save Config** | Commit settings, limits, presets, groups & swaps to flash | — |
| 12 | **Pairing & Swap** | Open Guided Pairing & Software Slot Swap UI | — |

Navigation in Tools: **L-ENC** or **B** moves cursor, **A** returns Home, **D** (short or hold) triggers **ALL OFF**, **E** cycles backlight.

### On-Device Soft-Limit Editor

Accessible via **Hold B** from Focus or **Tools -> Soft Limits**. Only the physical front panel can *raise* or *clear* soft limits.

| Control | Action |
|---|---|
| **L-ENC** | Select row: `Channel` / `Max Volt` / `Max Curr` / `Max Pwr` / `Clear All` |
| **R-ENC** | Switch channel (row 0) or adjust soft limit up to module hard rating (rows 1–3) |
| **B** | Cycle step size (`fine / medium / coarse`) |
| **C** (short) | Apply modified fields to RAM (on `Clear All`, requires two presses to confirm) |
| **C** (hold) | Apply and immediately save to OpenMDP ping-pong flash |
| **A** | Exit without applying unsaved edits |
| **D** | **ALL OFF** |
| **E** | Cycle backlight |

### Guided Pairing & Software Slot Swap

Accessible via **Tools -> Pairing & Swap** (or **C** from Home when 0 channels are paired). All outputs must be OFF and no sequence active before scanning, unpairing, changing RF channels, or swapping slots.

**Idle / Overview Phase:**

| Control | Action |
|---|---|
| **L-ENC** / **B** | Select target slot (`CH1–CH6`) |
| **R-ENC** / **E** | Adjust target RF channel (`5..78` -> `2405..2478 MHz`); **Hold E** resets to MCU default channel |
| **C** (short) | Start active channel-78 pairing scan (`0x05` beacon, 30 s window) |
| **C** (hold) | Apply RF channel override to the selected paired slot & save to flash |
| **B** (hold) | Enter **Swap Slots** mode (pins current slot as source `SRC`) |
| **D** (short) | Unpair slot in OpenMDP, or restore stock pairing baseline if overridden |
| **A** | Exit back to Tools (or Home) |

**During Scan / Confirm / Assign / Done:** Put the target module into pairing mode; when discovered, OpenMDP enters **Confirm** showing the 4-byte module UID and duplicate warning if already paired. Use **L-ENC/B** to adjust destination slot, **R-ENC/E** to adjust RF channel, **C** to send the `0x06` assignment & persist to OpenMDP flash, or **A** to cancel cleanly.

**During Swap Slots Mode:** Turn **L-ENC** or press **B** to highlight destination slot (`DST`), press **C** to swap and persist to OpenMDP flash, or **A** / **Hold B** to cancel. Swapping preserves each module's original `wire_slot` in radio packets so stock firmware (`0x0803C000` and `RX_ADDR.TXT`) remains completely untouched and compatible.

---

## 2. Safety Model Summary

1. **Safe Startup & Latched Dependable OFF:** Outputs are never enabled on boot, USB connect, or module reconnect. Once an OFF command is issued (front panel, USB, trip, or watchdog), `force_off_latched` continuously re-transmits OFF until the module confirms OFF.
2. **Front-Panel Soft-Limit Authority:** Hardware ratings (P905: `30 V / 5 A / 90 W`, P906: `30 V / 10 A / 300 W`, L1060: `60 V / 10 A / 100 W / 10 mΩ–4 kΩ`) and per-slot soft limits are enforced below every interface. Out-of-range commands are **refused**, never silently clamped. USB/MCP can only tighten soft limits; raising or clearing requires the physical front panel.
3. **Bounded `cal_trim` Safety:** Software calibration trim is bounded to `±500 mV`, `±200 mA`, and `±50,000 ppm` (±5%). Soft limits are checked against *both* user-trimmed and raw module wire values so trim cannot smuggle a higher physical output past a limit.
4. **Supervisory Trips & Mismatch Detection:** Poll-rate firmware backstops enforce OVP, OCP, OPP, OTP (default `85.0 °C`), and optional on-time Timer limits, latching the channel OFF until explicitly cleared (`C` on Focus, `OUTP:PROT:CLE`, or `clear_trip`). Note that supervisory trips run at the RF poll rate and are slow backstops, not fast hardware fuses. While ON, OpenMDP also flags measurement mismatches (e.g., input voltage collapse).
5. **Remote Lock (`LOC`):** Toggled from the M01 front panel (Tools -> Remote Lock). While locked, mutating USB/MCP/SCPI commands are rejected — *except* emergency OFF commands (`all_off`, `OUTP:ALL OFF`, `*RST`, `ABOR`, `seq_stop`, `seq_pause`) and tightening/feeding the host watchdog.
6. **Strict Host Watchdog:** Arming a timeout (`watchdog` / `SYST:COMM:TIM <ms>`) automatically shuts off all host-enabled outputs and aborts host-started sequences if the host goes silent. **Read-only queries (`status`, `info`, `MEAS:*`, etc.) never feed the watchdog** — only explicit `ping` / `wdog_ping` / `SYST:WDOG:FEED` (or `SYST:COMM:PING`) and active mutating control commands reset the timer.
7. **Hardware Watchdog (STM32 IWDG):** Bare-metal Independent Watchdog (~2.0 s nominal timeout, LSI/32) runs continuously on hardware and automatically freezes during SWD halt (`DBGMCU_CR.DBG_IWDG_STOP`) for safe debugging.

---

## 3. USB CDC Protocol Quick Reference (SCPI + NDJSON)

OpenMDP exposes a single USB CDC serial port (`VID 0x1209`, `PID 0x0001`, `"OpenMDP M01"`, temporary `pid.codes` test PID; also reachable via `./build-sim/openmdp_sim --tcp 9001`). Line-delimited (`\n`): lines beginning with `'{'` dispatch to **NDJSON**; all other lines dispatch to **SCPI**.

### SCPI Commands

Optional leading `:` and `SOUR:` prefix are accepted; short and long SCPI mnemonics are case-insensitive. Channel lists such as `(@1,2)` or `(@1:3)` work on setters/outputs; single-channel queries accept `(@ch)`.

| Group | Commands | Notes |
|---|---|---|
| **IEEE 488.2** | `*IDN?`, `*RST`, `*CLS`, `*OPC`, `*OPC?`, `*WAI`, `*ESE[?]`, `*ESR?`, `*SRE[?]`, `*STB?`, `*SAV <0..3>`, `*RCL <0..3>` | `*RST` forces ALL OFF (keeps setpoints); `*OPC?` waits for RF confirmation; `*RCL` loads preset with outputs OFF |
| **System** | `SYST:ERR?`, `SYST:VERS?`, `SYST:CHAN:COUN?`, `SYST:LINK?`, `SYST:LOC[?]`, `SYST:REM`, `SYST:CONF:SAVE` | `SYST:LOC?` returns `1` if Remote Locked; `SYST:RWL` is rejected (`-203`, front panel retains local safety authority) |
| **Watchdog** | `SYST:COMM:TIM[?] <ms>`, `SYST:WDOG:FEED`, `SYST:COMM:PING` | `0` disables host watchdog (unless Remote Locked); queries never feed |
| **Channels** | `INST:NSEL[?] <1..6>`, `INST:CAT?` | `INST:NSEL` is protocol-local and never moves front-panel UI focus |
| **Source** | `VOLT[?] <v> [,(@list)]`, `CURR[?] <i> [,(@list)]`, `APPL <v>,<i> [,(@list)]` | Accepts `V`/`mV`, `A`/`mA`; decreasing parameter is transmitted first |
| **Soft Limits** | `VOLT:LIM[?] <v> [,(@list)]`, `CURR:LIM[?] <i> [,(@list)]`, `POW:LIM[?] <w> [,(@list)]` | Tighten (lower) only over USB; `:HIGH` suffix optional |
| **Output** | `OUTP[?] ON\|OFF [,(@list)]`, `OUTP:ALL OFF`, `OUTP:PROT:CLE [(@list)]` | `OUTP:ALL OFF` is urgent and bypasses queue/Remote Lock; `OUTP:PROT:CLE` clears M01 supervisory trips while OFF |
| **Measure** | `MEAS:VOLT?`, `MEAS:VOLT:INP?`, `MEAS:CURR?`, `MEAS:POW?`, `MEAS:TEMP?`, `MEAS:ALL?`, `SENS:ENER?` | Optional `(@ch)` argument; `MEAS:ALL?` returns `V,I,P,Vin,Temp` |
| **L1060 Load** | `FUNC[?] CC\|CV\|CR\|CP`, `RES[?] <ohm>`, `POW[?] <w>` | Mode change requires load input OFF; `MODE` alias accepted for `FUNC` |
| **Status** | `STAT:OPER:COND?`, `STAT:QUES:COND?` | Bitmasks for CV/CC/ON/confirmed and offline/locked/error/tripped/mismatch |
| **Sequence / List** | `LIST:CLE`, `LIST:VOLT <v1,v2,...>`, `LIST:CURR <i1,i2,...>`, `LIST:DWEL <s1,s2,...>`, `LIST:COUN[?] <N\|INF>`, `LIST:POIN?`, `LIST:STAT?`, `LIST:PAUS`, `LIST:CONT` (`LIST:RES`), `INIT [(@ch)]`, `ABOR [(@list)]`, `ABOR:ALL` | Up to 32 steps per channel; dwell accepts `s` or `ms` (`50 ms`–`24 h`); `ABOR` / `ABOR:ALL` are urgent |
| **Telemetry Log** | `LOG:STAT[?] ON\|OFF`, `LOG:INT[?] <ms>`, `LOG:COUN?`, `LOG:CLE` | Requires W25Q64 write opt-in on hardware (`OPENMDP_ENABLE_W25Q64_WRITE=1`; active in simulator) |

### NDJSON Commands

Every NDJSON request is a single JSON object with `"cmd"` (and optional integer `"id"` echoed in the reply). Replies include `"ok": true|false`.

| Command | Example Request | Purpose |
|---|---|---|
| `info` | `{"cmd":"info"}` | Firmware version, UID hash, RF state, capabilities, slot summary |
| `status` | `{"cmd":"status"}` or `{"cmd":"status","ch":1}` | Live telemetry, setpoints, limits, confirm state, trips, mismatch |
| `set` | `{"cmd":"set","ch":3,"v_mv":5000,"i_ma":1500,"on":true}` | Atomic channel control (also accepts `r_mohm`, `p_mw`, `mode` for L1060) |
| `all_off` | `{"cmd":"all_off"}` | Urgent bench-wide ALL OFF (bypasses queue & Remote Lock) |
| `limits` | `{"cmd":"limits","ch":3,"max_mv":12000,"max_ma":2000,"max_mw":25000}` | Tighten (lower) per-channel soft limits |
| `cal_trim` | `{"cmd":"cal_trim","ch":3,"v_off_mv":10,"v_gain_ppm":500,"i_off_ma":0,"i_gain_ppm":0}` | Bounded per-channel software calibration trim |
| `trip_limits` | `{"cmd":"trip_limits","ch":3,"otp_dc":750,"timer_s":600}` | Set supervisory OTP (`0.1 °C`) and on-time Timer (`s`) limits |
| `clear_trip` | `{"cmd":"clear_trip","ch":3}` | Clear latched M01 supervisory trip (channel must be OFF) |
| `watchdog` | `{"cmd":"watchdog","timeout_ms":5000}` | Arm/adjust host watchdog (`0` disables unless Remote Locked) |
| `ping` / `wdog_ping` | `{"cmd":"wdog_ping"}` | Explicitly feed host watchdog (urgent) |
| `stream` | `{"cmd":"stream","hz":5}` | Push telemetry stream (`0` = off, `1..10` Hz) |
| `rename` | `{"cmd":"rename","ch":1,"name":"LOGIC5V"}` | Assign channel label (up to 8 printable ASCII chars) |
| `slot_swap` | `{"cmd":"slot_swap","ch_a":1,"ch_b":3}` | Swap two slots in RAM (all outputs must be OFF; follow with `save`) |
| `presets` / `preset_save` / `preset_load` | `{"cmd":"preset_save","slot":0,"name":"BENCH1"}` | List, save, or recall preset `0..3` (`preset_load` forces outputs OFF) |
| `group` / `group_set` | `{"cmd":"group","mask":3,"common_on":true,"track_v":true}` | Configure linked channel group; `group_set` applies `on` and/or `v_mv` |
| `save` | `{"cmd":"save"}` | Persist limits, trims, names, presets, groups, and slot swaps to ping-pong flash |
| `factory_reset_config` | `{"cmd":"factory_reset_config"}` | Reset OpenMDP config to defaults (does not touch stock `0x0803C000`) |
| `seq_clear` / `seq_step` / `seq_config` | `{"cmd":"seq_step","ch":1,"v_mv":5000,"i_ma":1000,"dwell_ms":1000,"on":true}` | Clear, append/update steps (`idx` optional), and set `repeat` (`0` = infinite) |
| `seq_start` / `seq_pause` / `seq_resume` / `seq_stop` | `{"cmd":"seq_start","ch":1}` | Control sequence execution (`seq_stop` without `ch` stops all; `seq_stop`/`seq_pause` are urgent) |
| `seq_status` / `seq_steps` | `{"cmd":"seq_status","ch":1}` | Inspect execution state or dump loaded step table |
| `log_status` / `log_start` / `log_stop` / `log_clear` / `log_dump` | `{"cmd":"log_status"}` | W25Q64 telemetry ring buffer (`interval_ms`, `ch_mask`, `since_seq`, `limit`, `ch`) |

---

## 4. Flashing & Stock Recovery

### Method A: USB DFU (No Programmer Required)

1. Build the STM32 binary and generate the validated DFU `.hex`:
   ```bash
   cmake -B build-stm32 -G Ninja -DOPENMDP_TARGET=stm32 -DCMAKE_TOOLCHAIN_FILE=cmake/stm32f103.cmake
   cmake --build build-stm32
   python3 tools/make_dfu_hex.py build-stm32/openmdp.bin build-stm32/openmdp_dfu.hex
   ```
2. Hold **Key 1 (A, leftmost)** while plugging the M01 into USB to enter the factory **V3.64D DFU** virtual 512 KiB FAT12 disk.
3. Flash using the safety-checked script:
   ```bash
   ./tools/flash_dfu.sh build-stm32/openmdp_dfu.hex
   ```
   The script checks `[0x08008000, 0x0803C000)` bounds, `<= 16`-byte data records, valid initial MSP, unique 512 KiB DFU device, and a clean DFU session, then mounts with `-o sync`, streams 512 B sectors to `FW.HEX`, waits for re-enumeration, and verifies `FW.RDY` with zero `.ERR`/`.NOT`.
4. Unplug and replug the M01 normally (without holding Key 1).

**Linux DFU troubleshooting:** The V3.64D virtual FAT12 bootloader can report `.ERR` if the kernel reorders FAT metadata/data writes or if files are copied onto a previously used DFU session. Always unplug/replug holding Key 1 for a fresh empty DFU session before retrying. If a kernel's `vfat` mount still produces `.ERR`, either copy directly to the unmounted block device with `mtools` (`mcopy -i /dev/sdX build-stm32/openmdp_dfu.hex ::FW.HEX`, using the exact 512 KiB DFU device from `lsblk`) or flash via ST-Link SWD below.

### Method B: ST-Link/V2.1 SWD (Fastest for Development)

Connect an ST-Link/V2.1 SWD adapter (`SWDIO` on micro-USB D− / `PA13`, `SWCLK` on micro-USB D+ / `PA14`, `GND`, `3V3`/`VBUS`) and run:

```bash
./tools/flash_swd.sh build-stm32/openmdp.elf
```

`tools/flash_swd.sh` verifies every ELF `LOAD` section stays inside `[0x08008000, 0x0803C000)` and initial MSP is `< 0x20010000`, then programs and verifies via OpenOCD **without** ever issuing `mass_erase`.

### Returning to Factory Miniware Firmware

Because OpenMDP never erases or writes the V3.64D bootloader (`0x08000000–0x08007FFF`), stock settings (`0x0803C000`), factory boot logo (`0x0803D800`), or `RX_ADDR.TXT` on W25Q64:

1. Hold **Key 1 (A, leftmost)** while powering on the M01 over USB to open the factory DFU disk.
2. Copy Miniware's official M01 `.HEX` firmware onto the DFU disk as usual (Wait for `.RDY` after re-enumeration).
3. Power-cycle the M01 — your original stock pairings, colors, and boot logo are still intact.
