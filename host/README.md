# OpenMDP Host (`openmdp-host`)

MIT-licensed Python 3 client library, CLI (`openmdp`), and pure-stdlib MCP JSON-RPC 2.0 stdio server (`openmdp-mcp`) for OpenMDP M01 hardware (USB CDC `1209:0001` `"OpenMDP M01"`, temporary `pid.codes` test PID) and the desktop simulator (`build-sim/openmdp_sim --tcp <port>`).

See the [top-level README](../README.md) and [User Guide](../docs/user-guide.md) for firmware architecture, front-panel controls, and full SCPI/NDJSON protocol details.

## Features

- **Zero fragile runtime dependencies**:
  - TCP transport (`tcp://host:port`) uses only Python's standard library (`socket`).
  - MCP JSON-RPC 2.0 stdio server (`openmdp-mcp`) uses only Python's standard library (`json`, `sys`, `threading`).
  - USB CDC-ACM serial (`/dev/ttyACM*`) and auto-discovery (requires unique `"OpenMDP M01"` product match alongside `1209:0001`; opened exclusively) use optional `pyserial`.
- **Safe by design**:
  - Atomic NDJSON setpoints + RF echo confirmation polling (`wait_settled`), with strict MCP schema validation rejecting unknown/misspelled keys.
  - Monotonic soft-limit safety: USB/MCP can only tighten (lower) per-channel soft limits; raising or clearing limits requires the M01 front panel.
  - Hardened sweeps: outputs are enabled once on step 0, subsequent steps verify outputs are still ON before sending setpoint-only updates (aborting immediately without re-enabling after external ALL-OFF, front-panel OFF, or trip), and MCP runs sweeps off the main stdio loop so `all_outputs_off` remains immediately responsive.
  - `--read-only` mode for MCP refuses all mutating tools while keeping live telemetry available.
  - `--watchdog-ms <N>` arms the firmware host watchdog on connect with **no automatic background keepalive timer**: the watchdog is fed only by explicit control actions, `ping_watchdog`, or active sweep steps, so firmware genuinely disables host-enabled outputs if the agent stalls, freezes, or crashes.
  - `--export-dir <DIR>` opt-in restricts MCP `run_sweep` CSV/JSON file exports to plain filenames inside an explicit directory (disabled by default; never overwrites existing files).
  - No raw arbitrary SCPI tool exposed over MCP.

## Installation

```bash
# TCP + MCP server only (zero external dependencies)
pip install -e ./host

# With USB serial (/dev/ttyACM*) support
pip install -e "./host[serial]"

# With development/test tools
pip install -e "./host[dev]"
```

## CLI Usage (`openmdp`)

```bash
# Auto-discover USB M01 or target simulator via --port / OPENMDP_PORT
openmdp --port tcp://127.0.0.1:9001 info
openmdp --port tcp://127.0.0.1:9001 status
openmdp --port tcp://127.0.0.1:9001 status --json

# Set PSU channel voltage, current, output state, and wait for RF confirmation
openmdp --port /dev/ttyACM0 set 3 --v 5.0 --i 1.5 --on --wait

# Configure L1060 electronic load in CR mode
openmdp --port /dev/ttyACM0 load 4 --mode CR --r 12.5 --on --wait

# Per-channel soft limits and software calibration trim
openmdp --port /dev/ttyACM0 limits 3 --max-v 12.0 --max-i 2.0 --max-w 25.0
openmdp --port /dev/ttyACM0 cal-trim 3 --v-off-mv 10 --v-gain-ppm 500

# Channel rename, software slot swap, and flash persistence
openmdp --port /dev/ttyACM0 rename 1 LOGIC5V
openmdp --port /dev/ttyACM0 swap 1 3              # requires all outputs OFF; preserves wire_slot
openmdp --port /dev/ttyACM0 save                  # persists limits, trims, names, presets, groups & swaps

# Presets and linked groups
openmdp --port /dev/ttyACM0 preset list
openmdp --port /dev/ttyACM0 preset save 0 --name BENCH1
openmdp --port /dev/ttyACM0 preset load 0 --wait
openmdp --port /dev/ttyACM0 group --mask 3 --common-on --track-v

# Standalone firmware List / Sequence Mode
openmdp --port /dev/ttyACM0 seq load 1 --steps "3.3:1.0:1.0:on,5.0:1.0:1.0:on,0:0:0.5:off" --repeat 2 --start
openmdp --port /dev/ttyACM0 seq status 1
openmdp --port /dev/ttyACM0 seq pause 1
openmdp --port /dev/ttyACM0 seq resume 1
openmdp --port /dev/ttyACM0 seq stop              # omit channel to stop all
openmdp --port /dev/ttyACM0 seq steps 1
openmdp --port /dev/ttyACM0 seq clear 1

# Bench-wide ALL OFF and raw SCPI (including explicit watchdog feed)
openmdp --port /dev/ttyACM0 off --wait
openmdp --port /dev/ttyACM0 scpi "*IDN?"
openmdp --port /dev/ttyACM0 scpi "SYST:WDOG:FEED"

# Safe voltage/current/load sweeps (single-channel or coupled PSU + L1060)
openmdp --port tcp://127.0.0.1:9001 sweep 3 --param voltage --start 1.0 --stop 5.0 --steps 5 --i 1.0 --max-v 6.0 --apply-limits --csv sweep.csv
openmdp --port tcp://127.0.0.1:9001 sweep 4 --param current --start 0.1 --stop 1.0 --steps 5 --companion-ch 3 --companion-v 5.0 --companion-i 2.0 --json-out loaded.json
```

## MCP Server (`openmdp-mcp`)

Example MCP client configuration:

```json
{
  "mcpServers": {
    "openmdp": {
      "command": "openmdp-mcp",
      "args": ["--port", "/dev/ttyACM0", "--watchdog-ms", "5000"]
    }
  }
}
```

For safe read-only bench monitoring, pass `--read-only`.

Exposed typed tools:
- Read-only: `get_bench_status`, `get_channel`, `list_presets`, `get_sequence_status`
- Control & config: `set_psu_channel`, `set_load_channel`, `set_channel_limits` (tighten only), `set_cal_trim` (bounded), `all_outputs_off`, `load_preset`, `save_preset`, `save_config`, `run_sweep`, `configure_sequence`, `control_sequence`, `ping_watchdog`

## Running End-to-End Tests

```bash
python3 -m unittest discover -s host/tests -v
```

The E2E suite spawns `build-sim/openmdp_sim --tcp <ephemeral_port>` headlessly (`SDL_VIDEODRIVER=dummy`) and verifies `OpenMdpClient`, the `openmdp` CLI, and `openmdp-mcp` over real stdio pipes.
