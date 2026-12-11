# OpenMDP WebSerial Dashboard & Interactive Browser Demo

Zero-build, pure static HTML/CSS/ES-module WebSerial dashboard and built-in 4-channel browser simulator for **OpenMDP** (`MDP-M01`, USB CDC development/test ID `1209:0001`).

![OpenMDP WebSerial Dashboard in Demo Mode](../docs/images/web_dashboard.png)

- **No bundler, no npm install, no external CDN dependencies** at runtime.
- **Independent MIT implementation** — speaks OpenMDP's exact USB CDC NDJSON + SCPI protocol ([`src/proto/proto_engine.cpp`](../src/proto/proto_engine.cpp); see [`docs/user-guide.md`](../docs/user-guide.md)).
- **Instant Demo Mode** — opens with a simulated 4-channel bench (`CH1 P905`, `CH2 P905`, `CH3 P906`, `CH4 L1060`) speaking the real NDJSON/SCPI wire protocol so anyone can explore the dashboard immediately without hardware.

## Quick Start

Serve the `web/` directory with any static HTTP server (required for ES modules and WebSerial secure context):

```bash
python3 -m http.server 8080 --directory web
```

Then open **http://localhost:8080** in your browser.

- **Try without hardware:** Demo Mode starts automatically (pass `?demo=0` to start disconnected).
- **Connect real OpenMDP M01 hardware:** Use a WebSerial-capable browser (**Chromium, Chrome, Edge, or Opera**) over `http://localhost` or `https://`, click **Connect USB**, and select `OpenMDP M01` (`VID 0x1209`, `PID 0x0001`).

## Features

- **Live 4-Channel Bench Cards (scales up to 6 paired slots):**
  - High-contrast tabular V / I / W readouts, `VIN`, temperature, RF link ACK `%`, and `Wh`/`Ah` energy counters.
  - Operating mode badges (`CV`, `CC`, `CR`, `CP`, `OFF`, `ERR`, `LOCKED`, `TRIP`, `MISMATCH`, `TRIM`) and RF confirmation status (`IDLE`, `PENDING`, `CONFIRMED`, `FAILED`).
  - HiDPI HTML5 Canvas rolling dual-trace Voltage & Current sparklines with dynamic min/max bounds.
  - **Confirm-before-apply per-field setpoint editing:** edits stage locally (`UNAPPLIED`) with per-field dirty tracking and 3-decimal voltage resolution until explicitly applied (`Apply` / `Enter`) or discarded (`Cancel` / `Esc`), sending only edited fields so concurrent edits to other fields are never overwritten.
  - Inline channel rename (up to 8 printable ASCII chars), per-channel Output ON/OFF toggle (cancels a pending ON safely), and a prominent **ALL OFF** emergency stop button (`Ctrl+Shift+O`).
- **Bench Configuration & Diagnostics Drawer:**
  - **Presets & Flash:** list, save, and recall preset slots `0–3` (enforcing OpenMDP's safety invariant that preset recall forces outputs OFF) plus ping-pong flash commit (`save` -> `seq`/`page`).
  - **Linked Groups:** configure channel bitmask, `common_on`, `track_v`, and send atomic `group_set` commands.
  - **Limits & Cal Trim:** inspect module hard ratings vs. effective soft limits (tighten/lower only over USB; raising or clearing limits requires the M01 front panel) and apply/zero bounded software calibration trim (`cal_trim`) with live 64-bit fixed-point preview matching `radio::apply_trim_u16()`.
  - **NDJSON / SCPI Console:** live color-coded TX/RX/EVENT traffic inspector with stream-event filter, quick-command chips, and Up/Down command history.
- **Stream & Host Watchdog Controls:** configure firmware push streaming (`0` poll or `2 / 5 / 10 Hz`) and optional firmware host watchdog (`3s / 5s / 10s` with explicit **WDT Ping** (`wdog_ping`) / control-action feeding — read-only queries never feed and there is no automatic background keepalive timer).

## Running Automated Protocol Tests

Requires Node.js 18+ (uses built-in `node:test`, zero packages):

```bash
node --test web/tests/protocol.test.mjs
```

## Architecture

| File | Purpose |
|---|---|
| `index.html` | Semantic static dashboard shell (zero external URLs) |
| `styles.css` | High-contrast dark instrument-grade UI & responsive layout |
| `js/protocol.js` | Shared constants, 64-bit integer `cal_trim` math, formatting helpers, and `OpenMdpClient` |
| `js/mock_engine.js` | Clean-room JS OpenMDP M01 simulator implementing the full NDJSON + SCPI protocol |
| `js/transports.js` | `WebSerialTransport` (`1209:0001`) and `DemoTransport` |
| `js/sparkline.js` | HiDPI Canvas rolling V/I sparkline renderer |
| `js/app.js` | Dashboard UI state controller |
| `tests/protocol.test.mjs` | Node.js unit & protocol-fidelity test suite |

## Optional Emscripten WASM Note

This dashboard runs natively in any browser via `js/mock_engine.js` with zero build toolchain required. If you later wish to also embed the C++ SDL2 front-panel pixel renderer (`sim/main_sdl.cpp` + `src/app/`) in a canvas alongside this dashboard, Emscripten (`emcc -sUSE_SDL=2`) can compile the existing C++20 `src/app/` + `src/radio/` + `src/proto/` sources directly without modifying `web/`.
