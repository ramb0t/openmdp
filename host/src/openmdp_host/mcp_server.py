# SPDX-License-Identifier: MIT
"""Pure-stdlib MCP JSON-RPC 2.0 stdio server (`openmdp-mcp`) for OpenMDP.

Implements Model Context Protocol over stdio with zero third-party runtime
dependencies, typed power-supply/electronic-load tools (no raw arbitrary SCPI),
optional `--read-only` enforcement, and optional `--watchdog-ms` host watchdog
keepalive so firmware automatically disables host-enabled outputs if the server
or agent crashes.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
from pathlib import Path
from typing import Any, Sequence, TextIO

from openmdp_host import __version__
from openmdp_host.sequence import SequenceController, SequenceStep
from openmdp_host.sweep import (
    SweepConfig,
    export_sweep_csv,
    export_sweep_json,
    run_sweep,
)
from openmdp_host.transport import (
    OpenMdpClient,
    OpenMdpError,
)

SUPPORTED_PROTOCOL_VERSIONS = ("2025-06-18", "2025-03-26", "2024-11-05")
DEFAULT_PROTOCOL_VERSION = "2024-11-05"

READ_ONLY_TOOLS = frozenset(
    {"get_bench_status", "get_channel", "list_presets", "get_sequence_status"}
)


def _enrich_slot(slot: dict[str, Any]) -> dict[str, Any]:
    """Return a copy of a slot status dict with convenient SI unit fields added."""
    out = dict(slot)
    if "v_mv" in slot:
        out["voltage_v"] = round(slot["v_mv"] / 1000.0, 3)
    if "i_ma" in slot:
        out["current_a"] = round(slot["i_ma"] / 1000.0, 3)
    if "p_mw" in slot:
        out["power_w"] = round(slot["p_mw"] / 1000.0, 3)
    if "in_mv" in slot:
        out["input_voltage_v"] = round(slot["in_mv"] / 1000.0, 3)
    if "temp_dc" in slot:
        out["temp_c"] = round(slot["temp_dc"] / 10.0, 1)
    if "set_mv" in slot:
        out["set_voltage_v"] = round(slot["set_mv"] / 1000.0, 3)
    if "set_ma" in slot:
        out["set_current_a"] = round(slot["set_ma"] / 1000.0, 3)
    if "set_r_mohm" in slot:
        out["set_resistance_ohm"] = round(slot["set_r_mohm"] / 1000.0, 3)
    if "set_p_mw" in slot:
        out["set_power_w"] = round(slot["set_p_mw"] / 1000.0, 3)
    if "lim_mv" in slot:
        out["limit_voltage_v"] = round(slot["lim_mv"] / 1000.0, 3)
    if "lim_ma" in slot:
        out["limit_current_a"] = round(slot["lim_ma"] / 1000.0, 3)
    if "lim_mw" in slot:
        out["limit_power_w"] = round(slot["lim_mw"] / 1000.0, 3)
    return out


TOOL_DEFINITIONS: list[dict[str, Any]] = [
    {
        "name": "get_bench_status",
        "description": "Read OpenMDP controller info and live telemetry for all paired channels.",
        "inputSchema": {
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": True,
            "destructiveHint": False,
        },
    },
    {
        "name": "get_channel",
        "description": "Read live telemetry, setpoints, limits, and confirmation state for one channel (1..6).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Channel number (1..6)",
                }
            },
            "required": ["ch"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": True,
            "destructiveHint": False,
        },
    },
    {
        "name": "set_psu_channel",
        "description": "Atomically configure a P905/P906 PSU channel voltage, current limit, and/or output enable.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Channel number (1..6)",
                },
                "voltage_v": {
                    "type": "number",
                    "minimum": 0,
                    "description": "Target output voltage in Volts",
                },
                "current_a": {
                    "type": "number",
                    "minimum": 0,
                    "description": "Target current limit in Amps",
                },
                "output_on": {
                    "type": "boolean",
                    "description": "Enable (true) or disable (false) channel output",
                },
                "wait_confirm": {
                    "type": "boolean",
                    "default": True,
                    "description": "Wait until module echoes and confirms requested state (default: true)",
                },
            },
            "required": ["ch"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": True,
        },
    },
    {
        "name": "set_load_channel",
        "description": "Atomically configure an L1060 electronic load channel (mode CC/CV/CR/CP, setpoint, output enable).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Channel number (1..6)",
                },
                "mode": {
                    "type": "string",
                    "enum": ["CC", "CV", "CR", "CP"],
                    "description": "Electronic load operating mode",
                },
                "voltage_v": {
                    "type": "number",
                    "minimum": 0,
                    "description": "CV mode voltage setpoint in Volts",
                },
                "current_a": {
                    "type": "number",
                    "minimum": 0,
                    "description": "CC mode current setpoint in Amps",
                },
                "resistance_ohm": {
                    "type": "number",
                    "minimum": 0,
                    "description": "CR mode resistance setpoint in Ohms",
                },
                "power_w": {
                    "type": "number",
                    "minimum": 0,
                    "description": "CP mode power setpoint in Watts",
                },
                "output_on": {
                    "type": "boolean",
                    "description": "Enable (true) or disable (false) load input",
                },
                "wait_confirm": {
                    "type": "boolean",
                    "default": True,
                    "description": "Wait until module echoes and confirms requested state (default: true)",
                },
            },
            "required": ["ch"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": True,
        },
    },
    {
        "name": "set_channel_limits",
        "description": "Tighten (lower) per-channel software upper limits. Limits can only be lowered over USB/MCP; raising or clearing limits requires the M01 front panel.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Channel number (1..6)",
                },
                "max_voltage_v": {
                    "type": "number",
                    "minimum": 0.01,
                    "description": "Tighter soft voltage ceiling in Volts (must be > 0 and <= current limit)",
                },
                "max_current_a": {
                    "type": "number",
                    "minimum": 0.001,
                    "description": "Tighter soft current ceiling in Amps (must be > 0 and <= current limit)",
                },
                "max_power_w": {
                    "type": "number",
                    "minimum": 0.001,
                    "description": "Tighter soft power ceiling in Watts (must be > 0 and <= current limit)",
                },
            },
            "required": ["ch"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": True,
        },
    },
    {
        "name": "set_cal_trim",
        "description": "Set bounded per-channel software calibration trim (offsets in mV/mA and gain trim in ppm). Firmware enforces soft limits on both trimmed and raw wire values.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Channel number (1..6)",
                },
                "v_off_mv": {
                    "type": "integer",
                    "minimum": -2000,
                    "maximum": 2000,
                    "description": "Voltage offset trim in mV (-2000..2000)",
                },
                "v_gain_ppm": {
                    "type": "integer",
                    "minimum": -50000,
                    "maximum": 50000,
                    "description": "Voltage gain trim in ppm (-50000..50000, +/-5%)",
                },
                "i_off_ma": {
                    "type": "integer",
                    "minimum": -1000,
                    "maximum": 1000,
                    "description": "Current offset trim in mA (-1000..1000)",
                },
                "i_gain_ppm": {
                    "type": "integer",
                    "minimum": -50000,
                    "maximum": 50000,
                    "description": "Current gain trim in ppm (-50000..50000, +/-5%)",
                },
            },
            "required": ["ch"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": True,
        },
    },
    {
        "name": "all_outputs_off",
        "description": "Immediately disable outputs across all paired OpenMDP channels.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "wait_confirm": {
                    "type": "boolean",
                    "default": True,
                    "description": "Wait until all channels confirm outputs are OFF (default: true)",
                },
            },
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": False,
        },
    },
    {
        "name": "list_presets",
        "description": "List all 4 bench preset slots (0..3) and their names/validity.",
        "inputSchema": {
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": True,
            "destructiveHint": False,
        },
    },
    {
        "name": "load_preset",
        "description": "Recall a saved bench preset (slot 0..3). For safety, firmware recalls setpoints with outputs OFF.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "slot": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": 3,
                    "description": "Preset slot index (0..3)",
                },
                "wait_confirm": {
                    "type": "boolean",
                    "default": True,
                    "description": "Wait for setpoints to confirm (default: true)",
                },
            },
            "required": ["slot"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": False,
        },
    },
    {
        "name": "save_preset",
        "description": "Capture current paired channel setpoints into preset slot 0..3.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "slot": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": 3,
                    "description": "Preset slot index (0..3)",
                },
                "name": {
                    "type": "string",
                    "maxLength": 8,
                    "description": "Optional preset name (up to 8 ASCII chars)",
                },
            },
            "required": ["slot"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": False,
        },
    },
    {
        "name": "save_config",
        "description": "Persist soft limits, calibration trims, channel names, presets, and linked groups to flash.",
        "inputSchema": {
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": False,
        },
    },
    {
        "name": "run_sweep",
        "description": "Run a bounded, safe voltage/current/resistance/power sweep on a channel (optionally paired with a companion PSU or L1060 load). Enforces soft limits and always disables outputs on completion or abort.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Primary channel to sweep (1..6)",
                },
                "param": {
                    "type": "string",
                    "enum": ["voltage", "current", "resistance", "power"],
                    "description": "Parameter to sweep on primary channel",
                },
                "start": {
                    "type": "number",
                    "minimum": 0,
                    "description": "Sweep start value",
                },
                "stop": {
                    "type": "number",
                    "minimum": 0,
                    "description": "Sweep stop value",
                },
                "steps": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 50,
                    "default": 5,
                    "description": "Number of linear sweep points (1..50, default: 5)",
                },
                "fixed_voltage_v": {"type": "number", "minimum": 0},
                "fixed_current_a": {"type": "number", "minimum": 0},
                "load_mode": {"type": "string", "enum": ["CC", "CV", "CR", "CP"]},
                "companion_ch": {"type": "integer", "minimum": 1, "maximum": 6},
                "companion_voltage_v": {"type": "number", "minimum": 0},
                "companion_current_a": {"type": "number", "minimum": 0},
                "companion_mode": {"type": "string", "enum": ["CC", "CV", "CR", "CP"]},
                "companion_resistance_ohm": {"type": "number", "minimum": 0},
                "companion_power_w": {"type": "number", "minimum": 0},
                "settle_s": {"type": "number", "minimum": 0, "maximum": 5.0, "default": 0.1},
                "dwell_s": {"type": "number", "minimum": 0, "maximum": 5.0, "default": 0.0},
                "samples_per_step": {"type": "integer", "minimum": 1, "maximum": 10, "default": 1},
                "max_voltage_v": {"type": "number", "minimum": 0},
                "max_current_a": {"type": "number", "minimum": 0},
                "max_power_w": {"type": "number", "minimum": 0},
                "max_temp_c": {"type": "number", "minimum": 0, "default": 75.0},
                "min_voltage_v": {"type": "number", "minimum": 0},
                "apply_soft_limits": {"type": "boolean", "default": False},
                "dry_run": {"type": "boolean", "default": False},
                "csv_path": {"type": "string"},
                "json_path": {"type": "string"},
            },
            "required": ["ch", "param", "start", "stop"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": True,
        },
    },
    {
        "name": "get_sequence_status",
        "description": "Read List / Sequence Mode execution status (and optionally the loaded step table) for one channel or all channels.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Optional channel number (1..6); omit for all paired channels",
                },
                "include_steps": {
                    "type": "boolean",
                    "default": False,
                    "description": "When ch is given, also return the loaded step table",
                },
            },
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": True,
            "destructiveHint": False,
        },
    },
    {
        "name": "configure_sequence",
        "description": "Load a validated timed step table (voltage, current, dwell, output_on) and repeat count onto a channel (1..6). Leaves outputs OFF until started via control_sequence.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Channel number (1..6)",
                },
                "steps": {
                    "type": "array",
                    "minItems": 1,
                    "maxItems": 32,
                    "items": {
                        "type": "object",
                        "properties": {
                            "voltage_v": {"type": "number", "minimum": 0},
                            "current_a": {"type": "number", "minimum": 0},
                            "dwell_s": {"type": "number", "minimum": 0.05},
                            "output_on": {"type": "boolean", "default": True},
                        },
                        "required": ["dwell_s"],
                        "additionalProperties": False,
                    },
                    "description": "Ordered list of 1..32 timed sequence steps",
                },
                "repeat": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": 65535,
                    "default": 1,
                    "description": "Loop count (1..65535, or 0 for continuous/infinite loop)",
                },
            },
            "required": ["ch", "steps"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": False,
        },
    },
    {
        "name": "control_sequence",
        "description": "Start, pause, resume, stop, or clear a channel's List / Sequence Mode execution. Stopping or pausing forces outputs OFF immediately.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "action": {
                    "type": "string",
                    "enum": ["start", "pause", "resume", "stop", "clear"],
                    "description": "Sequence control action",
                },
                "ch": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 6,
                    "description": "Channel number (1..6); optional only for action='stop' to abort all channels",
                },
                "wait_complete": {
                    "type": "boolean",
                    "default": False,
                    "description": "For action='start', wait until sequence reaches COMPLETED/ABORTED/FAULTED",
                },
            },
            "required": ["action"],
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": True,
        },
    },
    {
        "name": "ping_watchdog",
        "description": "Explicitly feed the armed firmware host watchdog (no automatic background keepalive runs). Call periodically while supervising live outputs.",
        "inputSchema": {
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
        "annotations": {
            "readOnlyHint": False,
            "destructiveHint": False,
        },
    },
]

TOOL_NAMES = frozenset(t["name"] for t in TOOL_DEFINITIONS)
TOOL_SCHEMAS: dict[str, dict[str, Any]] = {t["name"]: t["inputSchema"] for t in TOOL_DEFINITIONS}
MAX_MCP_SWEEP_DURATION_S = 300.0


def _validate_against_schema(schema: dict[str, Any], value: Any, path: str = "arguments") -> None:
    """Strictly validate JSON tool arguments against a JSON Schema subset."""
    stype = schema.get("type")

    if stype == "object":
        if not isinstance(value, dict):
            raise ValueError(f"{path} must be a JSON object")
        props = schema.get("properties", {})
        if schema.get("additionalProperties") is False:
            unknown = sorted(k for k in value if k not in props)
            if unknown:
                raise ValueError(f"Unknown argument(s) in {path}: {', '.join(unknown)}")
        for req in schema.get("required", ()):
            if req not in value:
                raise ValueError(f"Missing required argument '{req}' in {path}")
        for k, v in value.items():
            if k in props:
                _validate_against_schema(props[k], v, f"{path}.{k}")
        return

    if stype == "integer":
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"{path} must be an integer, got {value!r}")
        if "minimum" in schema and value < schema["minimum"]:
            raise ValueError(f"{path}={value} is below minimum {schema['minimum']}")
        if "maximum" in schema and value > schema["maximum"]:
            raise ValueError(f"{path}={value} exceeds maximum {schema['maximum']}")
        return

    if stype == "number":
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{path} must be a number, got {value!r}")
        fval = float(value)
        if not math.isfinite(fval):
            raise ValueError(f"{path} must be finite, got {value!r}")
        if "minimum" in schema and fval < float(schema["minimum"]):
            raise ValueError(f"{path}={value} is below minimum {schema['minimum']}")
        if "maximum" in schema and fval > float(schema["maximum"]):
            raise ValueError(f"{path}={value} exceeds maximum {schema['maximum']}")
        return

    if stype == "boolean":
        if not isinstance(value, bool):
            raise ValueError(f"{path} must be a boolean, got {value!r}")
        return

    if stype == "string":
        if not isinstance(value, str):
            raise ValueError(f"{path} must be a string, got {value!r}")
        if "enum" in schema and value not in schema["enum"]:
            raise ValueError(f"{path}={value!r} must be one of {schema['enum']}")
        if "maxLength" in schema and len(value) > int(schema["maxLength"]):
            raise ValueError(f"{path} length {len(value)} exceeds maxLength {schema['maxLength']}")
        return

    if stype == "array":
        if not isinstance(value, list):
            raise ValueError(f"{path} must be an array")
        if "minItems" in schema and len(value) < int(schema["minItems"]):
            raise ValueError(f"{path} must contain at least {schema['minItems']} item(s)")
        if "maxItems" in schema and len(value) > int(schema["maxItems"]):
            raise ValueError(f"{path} exceeds maxItems {schema['maxItems']}")
        item_schema = schema.get("items")
        if isinstance(item_schema, dict):
            for idx, item in enumerate(value):
                _validate_against_schema(item_schema, item, f"{path}[{idx}]")
        return


def _verify_confirmed_slot(
    slot: dict[str, Any],
    *,
    voltage_v: float | None = None,
    current_a: float | None = None,
    resistance_ohm: float | None = None,
    power_w: float | None = None,
    mode: str | None = None,
    output_on: bool | None = None,
) -> None:
    """Verify the settled slot actually matches every requested setpoint and output state."""
    tol = 2  # +/-2 mV/mA/mOhm/mW rounding margin when cal_trim is active
    if voltage_v is not None:
        want_mv = int(round(voltage_v * 1000.0))
        got_mv = int(slot.get("set_mv", -1))
        if abs(got_mv - want_mv) > tol:
            raise ValueError(
                f"CH{slot.get('ch')} voltage setpoint mismatch after settle: requested {want_mv}mV, reported {got_mv}mV"
            )
    if current_a is not None:
        want_ma = int(round(current_a * 1000.0))
        got_ma = int(slot.get("set_ma", -1))
        if abs(got_ma - want_ma) > tol:
            raise ValueError(
                f"CH{slot.get('ch')} current setpoint mismatch after settle: requested {want_ma}mA, reported {got_ma}mA"
            )
    if resistance_ohm is not None:
        want_r = int(round(resistance_ohm * 1000.0))
        got_r = int(slot.get("set_r_mohm", -1))
        if abs(got_r - want_r) > tol:
            raise ValueError(
                f"CH{slot.get('ch')} resistance setpoint mismatch after settle: requested {want_r}mOhm, reported {got_r}mOhm"
            )
    if power_w is not None:
        want_p = int(round(power_w * 1000.0))
        got_p = int(slot.get("set_p_mw", -1))
        if abs(got_p - want_p) > tol:
            raise ValueError(
                f"CH{slot.get('ch')} power setpoint mismatch after settle: requested {want_p}mW, reported {got_p}mW"
            )
    if output_on is not None:
        got_on = bool(slot.get("on", False))
        if got_on is not output_on:
            raise ValueError(
                f"CH{slot.get('ch')} output state mismatch after settle: requested on={output_on}, reported on={got_on}"
            )
    if mode is not None and bool(slot.get("on", False)):
        got_mode = str(slot.get("mode", "")).upper()
        if got_mode != mode.strip().upper():
            raise ValueError(
                f"CH{slot.get('ch')} mode mismatch after settle: requested {mode}, reported {got_mode}"
            )


class OpenMdpMcpServer:
    """MCP JSON-RPC 2.0 server backed by an `OpenMdpClient`."""

    def __init__(
        self,
        client: OpenMdpClient,
        *,
        read_only: bool = False,
        watchdog_ms: int = 0,
        timeout_s: float = 3.0,
        export_dir: str | Path | None = None,
    ) -> None:
        self.client = client
        self.read_only = bool(read_only)
        self.watchdog_ms = int(watchdog_ms)
        self.timeout_s = float(timeout_s)
        self.export_dir: Path | None = Path(export_dir).resolve() if export_dir is not None else None
        self._io_lock = threading.Lock()
        self._bg_lock = threading.Lock()
        self._bg_jobs: dict[threading.Thread, threading.Event] = {}
        self._sweep_lock = threading.Lock()
        self._sweep_active = False
        self._tls = threading.local()

    def _resolve_export_path(self, raw_path: str, label: str) -> Path:
        if self.export_dir is None:
            raise ValueError(
                f"{label} export over MCP is disabled by default; start openmdp-mcp with --export-dir <dir>"
            )
        if not raw_path or "\x00" in raw_path:
            raise ValueError(f"Invalid {label}: {raw_path!r}")
        p = Path(raw_path)
        if p.is_absolute() or ".." in p.parts or len(p.parts) != 1:
            raise ValueError(
                f"{label} must be a plain filename inside --export-dir (no directory traversal): {raw_path!r}"
            )
        self.export_dir.mkdir(parents=True, exist_ok=True)
        resolved = (self.export_dir / p.name).resolve()
        if resolved.parent != self.export_dir:
            raise ValueError(f"{label} escapes --export-dir: {raw_path!r}")
        if resolved.exists():
            raise ValueError(f"{label} already exists (refusing to overwrite): {resolved.name}")
        return resolved

    def _call_tool(self, name: str, args: dict[str, Any]) -> dict[str, Any]:
        if name not in TOOL_NAMES:
            return self._tool_error(f"Unknown tool: {name}")

        if self.read_only and name not in READ_ONLY_TOOLS:
            return self._tool_error(
                f"Server is running in --read-only mode; mutating tool '{name}' is refused."
            )

        if not isinstance(args, dict):
            return self._tool_error("Tool arguments must be a JSON object")

        try:
            _validate_against_schema(TOOL_SCHEMAS[name], args)
            result = self._dispatch_tool(name, args)
        except (OpenMdpError, ValueError, TypeError, KeyError, OSError, OverflowError) as exc:
            return self._tool_error(str(exc))
        except Exception as exc:
            return self._tool_error(f"Internal tool error ({type(exc).__name__}): {exc}")

        is_error = False
        if isinstance(result, dict) and result.pop("_mcp_is_error", False):
            is_error = True

        return {
            "content": [{"type": "text", "text": json.dumps(result, indent=2)}],
            "isError": is_error,
        }

    @staticmethod
    def _tool_error(message: str) -> dict[str, Any]:
        return {
            "content": [{"type": "text", "text": message}],
            "isError": True,
        }

    def _dispatch_tool(self, name: str, args: dict[str, Any]) -> dict[str, Any]:
        if name == "get_bench_status":
            info = self.client.info()
            st = self.client.status()
            wdt_err = self.client.watchdog_last_error
            return {
                "fw": info.get("fw"),
                "uid": info.get("uid"),
                "rf_ok": info.get("rf_ok"),
                "capabilities": info.get("capabilities", []),
                "read_only": self.read_only,
                "watchdog_ms": self.watchdog_ms,
                "watchdog_last_error": str(wdt_err) if wdt_err is not None else None,
                "slots": [_enrich_slot(s) for s in st.get("slots", [])],
            }

        if name == "get_channel":
            if "ch" not in args:
                raise ValueError("Missing required argument 'ch'")
            slot = self.client.get_channel(args["ch"])
            return _enrich_slot(slot)

        if name == "set_psu_channel":
            if "ch" not in args:
                raise ValueError("Missing required argument 'ch'")
            wait_confirm = bool(args.get("wait_confirm", True))
            resp = self.client.set_psu(
                args["ch"],
                voltage_v=args.get("voltage_v"),
                current_a=args.get("current_a"),
                output_on=args.get("output_on"),
                wait=wait_confirm,
                timeout_s=self.timeout_s,
            )
            if wait_confirm and "slots" in resp and resp["slots"]:
                slot = resp["slots"][0]
                _verify_confirmed_slot(
                    slot,
                    voltage_v=args.get("voltage_v"),
                    current_a=args.get("current_a"),
                    output_on=args.get("output_on"),
                )
                return {"ok": True, "confirmed": True, "channel": _enrich_slot(slot)}
            return {"ok": True, "queued": bool(resp.get("queued", True))}

        if name == "set_load_channel":
            if "ch" not in args:
                raise ValueError("Missing required argument 'ch'")
            wait_confirm = bool(args.get("wait_confirm", True))
            resp = self.client.set_load(
                args["ch"],
                mode=args.get("mode"),
                voltage_v=args.get("voltage_v"),
                current_a=args.get("current_a"),
                resistance_ohm=args.get("resistance_ohm"),
                power_w=args.get("power_w"),
                output_on=args.get("output_on"),
                wait=wait_confirm,
                timeout_s=self.timeout_s,
            )
            if wait_confirm and "slots" in resp and resp["slots"]:
                slot = resp["slots"][0]
                _verify_confirmed_slot(
                    slot,
                    mode=args.get("mode"),
                    voltage_v=args.get("voltage_v"),
                    current_a=args.get("current_a"),
                    resistance_ohm=args.get("resistance_ohm"),
                    power_w=args.get("power_w"),
                    output_on=args.get("output_on"),
                )
                return {"ok": True, "confirmed": True, "channel": _enrich_slot(slot)}
            return {"ok": True, "queued": bool(resp.get("queued", True))}

        if name == "set_channel_limits":
            if "ch" not in args:
                raise ValueError("Missing required argument 'ch'")
            ch = args["ch"]
            req_v = args.get("max_voltage_v")
            req_i = args.get("max_current_a")
            req_w = args.get("max_power_w")
            if req_v is None and req_i is None and req_w is None:
                raise ValueError("At least one of max_voltage_v, max_current_a, max_power_w is required")
            # Enforce monotonic lowering: never clear (0) or raise above current firmware limit over MCP.
            cur = self.client.get_channel(ch)
            cur_mv = int(cur.get("lim_mv", 0))
            cur_ma = int(cur.get("lim_ma", 0))
            cur_mw = int(cur.get("lim_mw", 0))
            if req_v is not None:
                mv = int(round(float(req_v) * 1000.0))
                if mv <= 0 or (cur_mv > 0 and mv > cur_mv):
                    raise ValueError(
                        f"Refused: max_voltage_v={req_v}V cannot raise/clear CH{ch} limit "
                        f"({cur_mv / 1000.0:.3f}V); raising limits requires the M01 front panel"
                    )
            if req_i is not None:
                ma = int(round(float(req_i) * 1000.0))
                if ma <= 0 or (cur_ma > 0 and ma > cur_ma):
                    raise ValueError(
                        f"Refused: max_current_a={req_i}A cannot raise/clear CH{ch} limit "
                        f"({cur_ma / 1000.0:.3f}A); raising limits requires the M01 front panel"
                    )
            if req_w is not None:
                mw = int(round(float(req_w) * 1000.0))
                if mw <= 0 or (cur_mw > 0 and mw > cur_mw):
                    raise ValueError(
                        f"Refused: max_power_w={req_w}W cannot raise/clear CH{ch} limit "
                        f"({cur_mw / 1000.0:.3f}W); raising limits requires the M01 front panel"
                    )
            self.client.set_limits_units(
                ch,
                max_voltage_v=req_v,
                max_current_a=req_i,
                max_power_w=req_w,
            )
            slot = self.client.get_channel(ch)
            return {"ok": True, "channel": _enrich_slot(slot)}

        if name == "set_cal_trim":
            if "ch" not in args:
                raise ValueError("Missing required argument 'ch'")
            self.client.set_cal_trim(
                args["ch"],
                v_off_mv=args.get("v_off_mv"),
                v_gain_ppm=args.get("v_gain_ppm"),
                i_off_ma=args.get("i_off_ma"),
                i_gain_ppm=args.get("i_gain_ppm"),
            )
            slot = self.client.get_channel(args["ch"])
            return {"ok": True, "channel": _enrich_slot(slot)}

        if name == "ping_watchdog":
            self.client.ping()
            return {
                "ok": True,
                "watchdog_ms": self.client.watchdog_timeout_ms,
                "ping_count": self.client.watchdog_ping_count,
            }

        if name == "all_outputs_off":
            # Immediately cancel ALL active/pending background sweeps and sequence waits,
            # cut power on the wire ASAP, wait for workers to exit, then confirm ALL OFF so
            # no background worker can switch a companion ON after `confirmed: true` returns.
            cur = threading.current_thread()
            with self._bg_lock:
                for evt in self._bg_jobs.values():
                    evt.set()
                workers = [t for t in self._bg_jobs if t is not cur]
            wait_confirm = bool(args.get("wait_confirm", True))
            if workers:
                self.client.all_off(wait=False)
                join_timeout = max(5.0, self.timeout_s * 2.0 + 1.0)
                for worker in workers:
                    if worker.is_alive():
                        worker.join(timeout=join_timeout)
            resp = self.client.all_off(wait=wait_confirm, timeout_s=self.timeout_s)
            if wait_confirm and "slots" in resp:
                return {
                    "ok": True,
                    "confirmed": True,
                    "slots": [_enrich_slot(s) for s in resp["slots"]],
                }
            return {"ok": True}

        if name == "list_presets":
            return self.client.list_presets()

        if name == "load_preset":
            if "slot" not in args:
                raise ValueError("Missing required argument 'slot'")
            wait_confirm = bool(args.get("wait_confirm", True))
            resp = self.client.load_preset(
                args["slot"],
                wait=wait_confirm,
                timeout_s=self.timeout_s,
            )
            if wait_confirm and "slots" in resp:
                return {
                    "ok": True,
                    "confirmed": True,
                    "slots": [_enrich_slot(s) for s in resp["slots"]],
                }
            return {"ok": True}

        if name == "save_preset":
            if "slot" not in args:
                raise ValueError("Missing required argument 'slot'")
            return self.client.save_preset(args["slot"], name=args.get("name"))

        if name == "save_config":
            return self.client.save_config()

        if name == "run_sweep":
            for req in ("ch", "param", "start", "stop"):
                if req not in args:
                    raise ValueError(f"Missing required argument '{req}'")
            steps = int(args.get("steps", 5))
            settle_s = float(args.get("settle_s", 0.1))
            dwell_s = float(args.get("dwell_s", 0.0))
            est_duration = steps * (settle_s + dwell_s)
            if est_duration > MAX_MCP_SWEEP_DURATION_S:
                raise ValueError(
                    f"Planned sweep settle+dwell duration ({est_duration:.1f}s) exceeds "
                    f"MCP maximum ({MAX_MCP_SWEEP_DURATION_S:.0f}s)"
                )

            csv_target: Path | None = None
            json_target: Path | None = None
            if args.get("csv_path"):
                csv_target = self._resolve_export_path(args["csv_path"], "csv_path")
            if args.get("json_path"):
                json_target = self._resolve_export_path(args["json_path"], "json_path")

            cfg = SweepConfig(
                ch=args["ch"],
                param=args["param"],
                start=args["start"],
                stop=args["stop"],
                steps=steps,
                fixed_voltage_v=args.get("fixed_voltage_v"),
                fixed_current_a=args.get("fixed_current_a"),
                load_mode=args.get("load_mode"),
                companion_ch=args.get("companion_ch"),
                companion_voltage_v=args.get("companion_voltage_v"),
                companion_current_a=args.get("companion_current_a"),
                companion_mode=args.get("companion_mode"),
                companion_resistance_ohm=args.get("companion_resistance_ohm"),
                companion_power_w=args.get("companion_power_w"),
                settle_s=settle_s,
                dwell_s=dwell_s,
                samples_per_step=int(args.get("samples_per_step", 1)),
                confirm_timeout_s=self.timeout_s,
                max_voltage_v=args.get("max_voltage_v"),
                max_current_a=args.get("max_current_a"),
                max_power_w=args.get("max_power_w"),
                max_temp_c=args.get("max_temp_c", 75.0),
                min_voltage_v=args.get("min_voltage_v"),
                apply_soft_limits=bool(args.get("apply_soft_limits", False)),
                dry_run=bool(args.get("dry_run", False)),
                turn_off_on_exit=True,
                max_steps=50,
            )
            cancel_evt = getattr(self._tls, "cancel_event", None)
            if cancel_evt is None:
                cancel_evt = threading.Event()
            with self._sweep_lock:
                if self._sweep_active:
                    raise ValueError("Another sweep is already in progress")
                self._sweep_active = True
            try:
                result = run_sweep(self.client, cfg, cancel_event=cancel_evt)
            finally:
                with self._sweep_lock:
                    self._sweep_active = False

            out = result.to_dict()
            if csv_target is not None:
                out["csv_path"] = str(export_sweep_csv(result, csv_target))
            if json_target is not None:
                out["json_path"] = str(export_sweep_json(result, json_target))
            if result.aborted or (not result.dry_run and not result.outputs_confirmed_off):
                out["_mcp_is_error"] = True
            return out

        if name == "get_sequence_status":
            ctrl = SequenceController(self.client)
            ch = args.get("ch")
            st = ctrl.status(ch)
            if ch is not None and bool(args.get("include_steps", False)):
                st = dict(st)
                st["table"] = ctrl.get_steps(ch)
            return st

        if name == "configure_sequence":
            if "ch" not in args or "steps" not in args:
                raise ValueError("Missing required arguments 'ch' and 'steps'")
            raw_steps = args["steps"]
            if not isinstance(raw_steps, list) or not raw_steps:
                raise ValueError("'steps' must be a non-empty list")
            steps = [SequenceStep.from_dict(item) for item in raw_steps]
            repeat = int(args.get("repeat", 1))
            ctrl = SequenceController(self.client)
            return ctrl.load(args["ch"], steps, repeat=repeat)

        if name == "control_sequence":
            if "action" not in args:
                raise ValueError("Missing required argument 'action'")
            action = str(args["action"]).strip().lower()
            ch = args.get("ch")
            ctrl = SequenceController(self.client)
            if action == "stop":
                return ctrl.stop(ch)
            if ch is None:
                raise ValueError(f"action='{action}' requires 'ch'")
            if action == "start":
                cancel_evt = getattr(self._tls, "cancel_event", None)
                if cancel_evt is not None and cancel_evt.is_set():
                    raise ValueError("Sequence start cancelled before execution")
                resp = ctrl.start(ch)
                if bool(args.get("wait_complete", False)):
                    return ctrl.wait_complete(
                        ch,
                        timeout_s=max(self.timeout_s, 30.0),
                        cancel_event=cancel_evt,
                    )
                return resp
            if action == "pause":
                return ctrl.pause(ch)
            if action == "resume":
                return ctrl.resume(ch)
            if action == "clear":
                return ctrl.clear(ch)
            raise ValueError(f"Unsupported sequence action: {action!r}")

        raise ValueError(f"Unhandled tool: {name}")

    def handle_message(self, msg: Any) -> dict[str, Any] | list[dict[str, Any]] | None:
        """Process one JSON-RPC 2.0 request, notification, or batch; return response or None."""
        if isinstance(msg, list):
            if not msg:
                return {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": -32600, "message": "Invalid Request: empty batch"},
                }
            responses: list[dict[str, Any]] = []
            for item in msg:
                r = self._handle_single_message(item)
                if r is not None:
                    responses.append(r)
            return responses if responses else None
        return self._handle_single_message(msg)

    def _handle_single_message(self, msg: Any) -> dict[str, Any] | None:
        if not isinstance(msg, dict):
            return {
                "jsonrpc": "2.0",
                "id": None,
                "error": {"code": -32600, "message": "Invalid Request"},
            }

        req_id = msg.get("id")
        has_id = "id" in msg
        method = msg.get("method")
        params = msg.get("params") or {}

        if not isinstance(method, str):
            if not has_id:
                return None
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": -32600, "message": "Invalid Request: missing method"},
            }

        # Notifications carry no id and expect no response.
        if not has_id:
            if method == "notifications/cancelled":
                with self._bg_lock:
                    for evt in self._bg_jobs.values():
                        evt.set()
            return None

        if method == "initialize":
            client_ver = params.get("protocolVersion") if isinstance(params, dict) else None
            proto_ver = (
                client_ver
                if isinstance(client_ver, str) and client_ver in SUPPORTED_PROTOCOL_VERSIONS
                else DEFAULT_PROTOCOL_VERSION
            )
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "protocolVersion": proto_ver,
                    "capabilities": {
                        "tools": {"listChanged": False},
                    },
                    "serverInfo": {
                        "name": "openmdp-mcp",
                        "version": __version__,
                    },
                },
            }

        if method == "ping":
            return {"jsonrpc": "2.0", "id": req_id, "result": {}}

        if method == "tools/list":
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {"tools": TOOL_DEFINITIONS},
            }

        if method == "tools/call":
            if not isinstance(params, dict) or not isinstance(params.get("name"), str):
                return {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "error": {"code": -32602, "message": "Invalid params: expected tool name"},
                }
            tool_name = params["name"]
            tool_args = params.get("arguments")
            if tool_args is None:
                tool_args = {}
            result = self._call_tool(tool_name, tool_args)
            return {"jsonrpc": "2.0", "id": req_id, "result": result}

        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "error": {"code": -32601, "message": f"Method not found: {method}"},
        }

    def _write_jsonrpc(self, out_stream: TextIO, payload: dict[str, Any] | list[dict[str, Any]]) -> None:
        with self._io_lock:
            out_stream.write(json.dumps(payload, separators=(",", ":")) + "\n")
            out_stream.flush()

    @staticmethod
    def _is_long_running_tool(msg: Any) -> bool:
        if not isinstance(msg, dict) or msg.get("method") != "tools/call":
            return False
        params = msg.get("params")
        if not isinstance(params, dict):
            return False
        name = params.get("name")
        if name == "run_sweep":
            return True
        if name == "control_sequence":
            args = params.get("arguments")
            if isinstance(args, dict) and str(args.get("action", "")).strip().lower() == "start":
                return bool(args.get("wait_complete", False))
        return False

    def serve_stdio(
        self,
        stdin: TextIO | None = None,
        stdout: TextIO | None = None,
    ) -> None:
        """Run the newline-delimited JSON-RPC 2.0 loop over stdio.

        Long-running `run_sweep` calls execute on a worker thread so emergency
        `all_outputs_off`, `ping`, status queries, and `notifications/cancelled`
        remain immediately responsive.
        """
        in_stream = stdin if stdin is not None else sys.stdin
        out_stream = stdout if stdout is not None else sys.stdout

        try:
            for raw_line in in_stream:
                line = raw_line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError as exc:
                    self._write_jsonrpc(
                        out_stream,
                        {
                            "jsonrpc": "2.0",
                            "id": None,
                            "error": {"code": -32700, "message": f"Parse error: {exc}"},
                        },
                    )
                    continue

                if self._is_long_running_tool(msg):
                    cancel_evt = threading.Event()

                    def _run_bg(req_msg: Any, job_cancel: threading.Event) -> None:
                        self._tls.cancel_event = job_cancel
                        try:
                            try:
                                bg_resp = self.handle_message(req_msg)
                            except Exception as exc:
                                req_id = req_msg.get("id") if isinstance(req_msg, dict) else None
                                bg_resp = {
                                    "jsonrpc": "2.0",
                                    "id": req_id,
                                    "error": {
                                        "code": -32603,
                                        "message": f"Internal error: {exc}",
                                    },
                                }
                            if bg_resp is not None:
                                self._write_jsonrpc(out_stream, bg_resp)
                        finally:
                            self._tls.cancel_event = None
                            with self._bg_lock:
                                self._bg_jobs.pop(threading.current_thread(), None)

                    t = threading.Thread(
                        target=_run_bg,
                        args=(msg, cancel_evt),
                        name="openmdp-mcp-bg",
                        daemon=True,
                    )
                    with self._bg_lock:
                        self._bg_jobs[t] = cancel_evt
                    t.start()
                    continue

                try:
                    resp = self.handle_message(msg)
                except Exception as exc:
                    req_id = msg.get("id") if isinstance(msg, dict) else None
                    resp = {
                        "jsonrpc": "2.0",
                        "id": req_id,
                        "error": {"code": -32603, "message": f"Internal error: {exc}"},
                    }

                if resp is not None:
                    self._write_jsonrpc(out_stream, resp)
        finally:
            with self._bg_lock:
                for evt in self._bg_jobs.values():
                    evt.set()
                workers = list(self._bg_jobs.keys())
            join_timeout = max(12.0, self.timeout_s * 3.0 + 3.0)
            for worker in workers:
                if worker.is_alive():
                    worker.join(timeout=join_timeout)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="openmdp-mcp",
        description="MCP JSON-RPC 2.0 stdio server for OpenMDP power supply / electronic load benches.",
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Serial device (/dev/ttyACM0) or TCP endpoint (tcp://127.0.0.1:9001). "
        "Defaults to $OPENMDP_PORT or USB auto-discovery.",
    )
    parser.add_argument(
        "--read-only",
        action="store_true",
        default=False,
        help="Refuse all mutating tools (allow only get_bench_status, get_channel, list_presets).",
    )
    parser.add_argument(
        "--watchdog-ms",
        type=int,
        default=0,
        help="Arm firmware host watchdog on connect (ms) with NO background keepalive timer. "
        "Fed only by explicit tool actions, ping_watchdog, or active sweep steps; if the "
        "agent stalls or crashes, firmware disables host-enabled outputs.",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=3.0,
        help="Device command/confirmation timeout in seconds (default: 3.0)",
    )
    parser.add_argument(
        "--export-dir",
        default=None,
        help="Optional directory where run_sweep csv_path/json_path exports are allowed "
        "(basename-only, no overwrite). Disabled by default for safety.",
    )
    return parser


def run_mcp_server(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)

    if args.watchdog_ms < 0:
        print("error: --watchdog-ms must be >= 0", file=sys.stderr)
        return 2

    client = OpenMdpClient(args.port, timeout_s=args.timeout)
    try:
        client.connect()
        if args.watchdog_ms > 0:
            client.set_watchdog(args.watchdog_ms)
        server = OpenMdpMcpServer(
            client,
            read_only=args.read_only,
            watchdog_ms=args.watchdog_ms,
            timeout_s=args.timeout,
            export_dir=args.export_dir,
        )
        server.serve_stdio()
        return 0
    except (OpenMdpError, ValueError) as exc:
        print(f"openmdp-mcp error: {exc}", file=sys.stderr)
        return 1
    finally:
        # Keep firmware watchdog armed on unexpected disconnect/EOF for bench safety.
        client.close(disarm_watchdog=False)


def main() -> None:
    raise SystemExit(run_mcp_server())


if __name__ == "__main__":
    main()
