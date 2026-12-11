# SPDX-License-Identifier: MIT
"""Safe voltage, current, resistance, and power sweeps for OpenMDP benches.

Supports both single-channel sweeps (PSU or L1060 electronic load) and coupled
loaded sweeps (e.g. stepping an L1060 load while holding and measuring a paired
P905/P906 PSU channel, or sweeping a PSU under fixed load).

Safety invariants:
- Pre-flight validation of module types, online status, error/trip/lock flags,
  existing setpoints, and effective soft limits before any output is enabled.
- Optional firmware soft-limit tightening (`apply_soft_limits=True`) pushed
  before enabling outputs (monotonically lower-only; never raises or clears
  tighter existing limits).
- Outputs are enabled ONCE on step 0; every subsequent step verifies outputs
  are still ON before sending setpoint-only updates (never re-enabling after
  an external ALL-OFF, front-panel OFF, watchdog, or trip).
- Per-step confirmation settlement (`wait_settled`), over-voltage/over-current/
  over-power/thermal/fault/trip/mismatch/under-voltage abort guards, and
  optional activity-tied host watchdog supervision.
- Unconditional output-OFF teardown in `finally` (load disabled before PSU,
  with `all_off` fallback) on completion, abort, or exception.
"""

from __future__ import annotations

import csv
import dataclasses
import io
import json
import math
import threading
import time
from pathlib import Path
from typing import Any, Callable, Sequence

from openmdp_host.transport import (
    VALID_LOAD_MODES,
    OpenMdpClient,
    OpenMdpError,
    _to_milli,
    _validate_channel,
)

VALID_SWEEP_PARAMS = frozenset({"voltage", "current", "resistance", "power"})
PSU_TYPES = frozenset({"P905", "P906"})
LOAD_TYPES = frozenset({"L1060"})

PARAM_TO_LOAD_MODE: dict[str, str] = {
    "voltage": "CV",
    "current": "CC",
    "resistance": "CR",
    "power": "CP",
}

PARAM_UNITS: dict[str, str] = {
    "voltage": "V",
    "current": "A",
    "resistance": "Ohm",
    "power": "W",
}


class SweepValidationError(ValueError):
    """Raised when sweep parameters or pre-flight safety checks fail."""


@dataclasses.dataclass(frozen=True)
class SweepConfig:
    """Configuration for a single-channel or coupled loaded sweep."""

    ch: int
    param: str
    start: float = 0.0
    stop: float = 0.0
    steps: int = 2
    points: tuple[float, ...] | None = None

    # Fixed companion setpoints on the swept channel
    fixed_voltage_v: float | None = None
    fixed_current_a: float | None = None
    load_mode: str | None = None

    # Optional coupled companion channel (e.g. PSU while sweeping L1060, or vice versa)
    companion_ch: int | None = None
    companion_voltage_v: float | None = None
    companion_current_a: float | None = None
    companion_mode: str | None = None
    companion_resistance_ohm: float | None = None
    companion_power_w: float | None = None

    # Timing and sampling
    settle_s: float = 0.10
    dwell_s: float = 0.0
    samples_per_step: int = 1
    confirm_timeout_s: float = 3.0

    # Soft safety limits & runtime abort guards
    max_voltage_v: float | None = None
    max_current_a: float | None = None
    max_power_w: float | None = None
    max_temp_c: float | None = 75.0
    min_voltage_v: float | None = None
    apply_soft_limits: bool = False
    watchdog_ms: int = 0

    # Execution behavior
    dry_run: bool = False
    turn_off_on_exit: bool = True
    max_steps: int = 200


@dataclasses.dataclass
class ChannelReading:
    """Averaged telemetry sample for one channel at a sweep step."""

    ch: int
    module_type: str
    voltage_v: float
    current_a: float
    power_w: float
    input_voltage_v: float
    temp_c: float
    mode: str
    on: bool
    online: bool
    err: int
    confirm: str
    link_ack: int = 0
    trip: str = "NONE"
    mismatch: bool = False
    locked: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "ch": self.ch,
            "type": self.module_type,
            "voltage_v": self.voltage_v,
            "current_a": self.current_a,
            "power_w": self.power_w,
            "input_voltage_v": self.input_voltage_v,
            "temp_c": self.temp_c,
            "mode": self.mode,
            "on": self.on,
            "online": self.online,
            "err": self.err,
            "confirm": self.confirm,
            "link_ack": self.link_ack,
            "trip": self.trip,
            "mismatch": self.mismatch,
            "locked": self.locked,
        }


@dataclasses.dataclass
class SweepPoint:
    """One measured step in a sweep."""

    step: int
    timestamp_s: float
    elapsed_s: float
    target: float
    reading: ChannelReading
    companion: ChannelReading | None = None
    v_drop_v: float | None = None
    r_eff_ohm: float | None = None

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "step": self.step,
            "timestamp_s": round(self.timestamp_s, 6),
            "elapsed_s": round(self.elapsed_s, 4),
            "target": self.target,
            "reading": self.reading.to_dict(),
        }
        if self.companion is not None:
            out["companion"] = self.companion.to_dict()
        if self.v_drop_v is not None:
            out["v_drop_v"] = self.v_drop_v
        if self.r_eff_ohm is not None:
            out["r_eff_ohm"] = self.r_eff_ohm
        return out


@dataclasses.dataclass
class SweepResult:
    """Structured result of an executed or dry-run sweep."""

    config: SweepConfig
    planned_points: list[float]
    started_at: float
    duration_s: float
    points: list[SweepPoint]
    aborted: bool = False
    abort_reason: str | None = None
    dry_run: bool = False
    channel_type: str = "---"
    companion_type: str | None = None
    outputs_confirmed_off: bool = True

    @property
    def completed_steps(self) -> int:
        return len(self.points)

    @property
    def total_steps(self) -> int:
        return len(self.planned_points)

    def summary(self) -> dict[str, Any]:
        if not self.points:
            return {
                "completed_steps": 0,
                "total_steps": self.total_steps,
                "aborted": self.aborted,
                "abort_reason": self.abort_reason,
                "dry_run": self.dry_run,
            }
        vs = [p.reading.voltage_v for p in self.points]
        is_ = [p.reading.current_a for p in self.points]
        ps = [p.reading.power_w for p in self.points]
        ts = [p.reading.temp_c for p in self.points]
        out: dict[str, Any] = {
            "completed_steps": self.completed_steps,
            "total_steps": self.total_steps,
            "aborted": self.aborted,
            "abort_reason": self.abort_reason,
            "dry_run": self.dry_run,
            "v_min_v": round(min(vs), 3),
            "v_max_v": round(max(vs), 3),
            "i_min_a": round(min(is_), 3),
            "i_max_a": round(max(is_), 3),
            "p_max_w": round(max(ps), 3),
            "temp_max_c": round(max(ts), 1),
        }
        comp_pts = [p.companion for p in self.points if p.companion is not None]
        if comp_pts:
            out["companion_v_min_v"] = round(min(c.voltage_v for c in comp_pts), 3)
            out["companion_v_max_v"] = round(max(c.voltage_v for c in comp_pts), 3)
            out["companion_i_max_a"] = round(max(c.current_a for c in comp_pts), 3)
            out["companion_p_max_w"] = round(max(c.power_w for c in comp_pts), 3)
            out["companion_temp_max_c"] = round(max(c.temp_c for c in comp_pts), 1)
        return out

    def to_dict(self) -> dict[str, Any]:
        cfg_dict = dataclasses.asdict(self.config)
        if cfg_dict.get("points") is not None:
            cfg_dict["points"] = list(cfg_dict["points"])
        return {
            "config": cfg_dict,
            "channel_type": self.channel_type,
            "companion_type": self.companion_type,
            "planned_points": list(self.planned_points),
            "started_at": round(self.started_at, 6),
            "duration_s": round(self.duration_s, 4),
            "completed_steps": self.completed_steps,
            "total_steps": self.total_steps,
            "aborted": self.aborted,
            "abort_reason": self.abort_reason,
            "dry_run": self.dry_run,
            "outputs_confirmed_off": self.outputs_confirmed_off,
            "summary": self.summary(),
            "points": [p.to_dict() for p in self.points],
        }


def _check_finite_nonneg(value: float, name: str, *, allow_zero: bool = True) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SweepValidationError(f"{name} must be a number")
    f = float(value)
    if not math.isfinite(f):
        raise SweepValidationError(f"{name} must be finite")
    if f < 0.0 or (not allow_zero and f == 0.0):
        kind = "non-negative" if allow_zero else "positive"
        raise SweepValidationError(f"{name} must be {kind}, got {value!r}")
    return f


def _quantize_milli(value: float) -> float:
    """Quantize engineering value to exact integer milli-units (matching firmware wire units)."""
    return round(int(round(value * 1000.0)) / 1000.0, 3)


def build_sweep_points(cfg: SweepConfig) -> list[float]:
    """Validate and expand sweep configuration into an ordered list of target values."""
    param = cfg.param.strip().lower() if isinstance(cfg.param, str) else ""
    allow_zero_target = param != "resistance"

    if cfg.points is not None:
        if len(cfg.points) < 1:
            raise SweepValidationError("points must contain at least 1 value")
        if len(cfg.points) > cfg.max_steps:
            raise SweepValidationError(
                f"sweep length {len(cfg.points)} exceeds max_steps={cfg.max_steps}"
            )
        return [
            _quantize_milli(
                _check_finite_nonneg(v, f"points[{i}]", allow_zero=allow_zero_target)
            )
            for i, v in enumerate(cfg.points)
        ]

    start = _check_finite_nonneg(cfg.start, "start", allow_zero=allow_zero_target)
    stop = _check_finite_nonneg(cfg.stop, "stop", allow_zero=allow_zero_target)
    if isinstance(cfg.steps, bool) or not isinstance(cfg.steps, int) or cfg.steps < 1:
        raise SweepValidationError(f"steps must be an integer >= 1, got {cfg.steps!r}")
    if cfg.steps > cfg.max_steps:
        raise SweepValidationError(f"steps={cfg.steps} exceeds max_steps={cfg.max_steps}")
    if cfg.steps == 1:
        if abs(stop - start) > 1e-9:
            raise SweepValidationError("steps=1 requires start == stop")
        return [_quantize_milli(start)]

    delta = (stop - start) / float(cfg.steps - 1)
    pts = [_quantize_milli(start + i * delta) for i in range(cfg.steps)]
    pts[0] = _quantize_milli(start)
    pts[-1] = _quantize_milli(stop)
    return pts


def validate_sweep_config(cfg: SweepConfig) -> list[float]:
    """Validate static SweepConfig fields and return the planned target points."""
    try:
        _validate_channel(cfg.ch)
    except ValueError as exc:
        raise SweepValidationError(str(exc)) from exc

    if not isinstance(cfg.param, str):
        raise SweepValidationError(f"param must be a string, got {cfg.param!r}")
    param = cfg.param.strip().lower()
    if param not in VALID_SWEEP_PARAMS:
        raise SweepValidationError(
            f"param must be one of {sorted(VALID_SWEEP_PARAMS)}, got {cfg.param!r}"
        )

    if cfg.companion_ch is not None:
        try:
            _validate_channel(cfg.companion_ch)
        except ValueError as exc:
            raise SweepValidationError(f"companion_ch: {exc}") from exc
        if cfg.companion_ch == cfg.ch:
            raise SweepValidationError("companion_ch must be different from ch")

    if cfg.load_mode is not None:
        if not isinstance(cfg.load_mode, str) or cfg.load_mode.strip().upper() not in VALID_LOAD_MODES:
            raise SweepValidationError(f"Invalid load_mode: {cfg.load_mode!r}")
    if cfg.companion_mode is not None:
        if not isinstance(cfg.companion_mode, str) or cfg.companion_mode.strip().upper() not in VALID_LOAD_MODES:
            raise SweepValidationError(f"Invalid companion_mode: {cfg.companion_mode!r}")

    _check_finite_nonneg(cfg.settle_s, "settle_s")
    _check_finite_nonneg(cfg.dwell_s, "dwell_s")
    _check_finite_nonneg(cfg.confirm_timeout_s, "confirm_timeout_s", allow_zero=False)
    if cfg.settle_s > 60.0:
        raise SweepValidationError(f"settle_s={cfg.settle_s} exceeds safe maximum 60.0s")
    if cfg.dwell_s > 600.0:
        raise SweepValidationError(f"dwell_s={cfg.dwell_s} exceeds safe maximum 600.0s")
    if (
        isinstance(cfg.samples_per_step, bool)
        or not isinstance(cfg.samples_per_step, int)
        or cfg.samples_per_step < 1
        or cfg.samples_per_step > 50
    ):
        raise SweepValidationError("samples_per_step must be an integer in 1..50")

    if isinstance(cfg.watchdog_ms, bool) or not isinstance(cfg.watchdog_ms, int) or cfg.watchdog_ms < 0:
        raise SweepValidationError("watchdog_ms must be a non-negative integer")

    for name, val in (
        ("fixed_voltage_v", cfg.fixed_voltage_v),
        ("fixed_current_a", cfg.fixed_current_a),
        ("companion_voltage_v", cfg.companion_voltage_v),
        ("companion_current_a", cfg.companion_current_a),
        ("companion_resistance_ohm", cfg.companion_resistance_ohm),
        ("companion_power_w", cfg.companion_power_w),
        ("max_voltage_v", cfg.max_voltage_v),
        ("max_current_a", cfg.max_current_a),
        ("max_power_w", cfg.max_power_w),
        ("max_temp_c", cfg.max_temp_c),
        ("min_voltage_v", cfg.min_voltage_v),
    ):
        if val is not None:
            _check_finite_nonneg(val, name)

    if cfg.apply_soft_limits:
        for name, val in (
            ("max_voltage_v", cfg.max_voltage_v),
            ("max_current_a", cfg.max_current_a),
            ("max_power_w", cfg.max_power_w),
        ):
            if val is not None and val <= 0.0:
                raise SweepValidationError(
                    f"{name} must be positive when apply_soft_limits=True "
                    "(USB cannot clear or raise soft limits)"
                )

    points = build_sweep_points(cfg)

    # Check planned targets and fixed setpoints against user soft limits.
    if cfg.max_voltage_v is not None and cfg.max_voltage_v > 0:
        if param == "voltage" and any(p > cfg.max_voltage_v + 1e-6 for p in points):
            raise SweepValidationError(
                f"Sweep voltage target exceeds max_voltage_v={cfg.max_voltage_v}V"
            )
        if cfg.fixed_voltage_v is not None and cfg.fixed_voltage_v > cfg.max_voltage_v + 1e-6:
            raise SweepValidationError(
                f"fixed_voltage_v={cfg.fixed_voltage_v}V exceeds max_voltage_v={cfg.max_voltage_v}V"
            )
        if (
            cfg.companion_voltage_v is not None
            and cfg.companion_voltage_v > cfg.max_voltage_v + 1e-6
        ):
            raise SweepValidationError(
                f"companion_voltage_v={cfg.companion_voltage_v}V exceeds max_voltage_v={cfg.max_voltage_v}V"
            )

    if cfg.max_current_a is not None and cfg.max_current_a > 0:
        if param == "current" and any(p > cfg.max_current_a + 1e-6 for p in points):
            raise SweepValidationError(
                f"Sweep current target exceeds max_current_a={cfg.max_current_a}A"
            )
        if cfg.fixed_current_a is not None and cfg.fixed_current_a > cfg.max_current_a + 1e-6:
            raise SweepValidationError(
                f"fixed_current_a={cfg.fixed_current_a}A exceeds max_current_a={cfg.max_current_a}A"
            )
        if (
            cfg.companion_current_a is not None
            and cfg.companion_current_a > cfg.max_current_a + 1e-6
        ):
            raise SweepValidationError(
                f"companion_current_a={cfg.companion_current_a}A exceeds max_current_a={cfg.max_current_a}A"
            )
        # Check worst-case CR/CP load current when companion/max voltage is known.
        est_v = (
            cfg.companion_voltage_v
            if (cfg.companion_voltage_v is not None and cfg.companion_voltage_v > 0)
            else (cfg.max_voltage_v if (cfg.max_voltage_v is not None and cfg.max_voltage_v > 0) else None)
        )
        if est_v is not None and param == "resistance":
            for r_val in points:
                if r_val > 0 and (est_v / r_val) > cfg.max_current_a + 1e-6:
                    raise SweepValidationError(
                        f"Resistance target {r_val:.3f} Ohm at {est_v:.2f}V implies "
                        f"{est_v / r_val:.2f}A > max_current_a={cfg.max_current_a}A"
                    )
        if est_v is not None and param == "power":
            for p_val in points:
                if (p_val / est_v) > cfg.max_current_a + 1e-6:
                    raise SweepValidationError(
                        f"Power target {p_val:.3f}W at {est_v:.2f}V implies "
                        f"{p_val / est_v:.2f}A > max_current_a={cfg.max_current_a}A"
                    )

    if cfg.max_power_w is not None and cfg.max_power_w > 0:
        if param == "power" and any(p > cfg.max_power_w + 1e-6 for p in points):
            raise SweepValidationError(
                f"Sweep power target exceeds max_power_w={cfg.max_power_w}W"
            )
        if cfg.companion_power_w is not None and cfg.companion_power_w > cfg.max_power_w + 1e-6:
            raise SweepValidationError(
                f"companion_power_w={cfg.companion_power_w}W exceeds max_power_w={cfg.max_power_w}W"
            )

    return points


def _normalize_trip(raw_trip: Any) -> str:
    if raw_trip is None or raw_trip == 0 or raw_trip is False:
        return "NONE"
    s = str(raw_trip).strip().upper()
    return s if s else "NONE"


def _reading_from_samples(samples: Sequence[dict[str, Any]]) -> ChannelReading:
    n = len(samples)
    last = samples[-1]
    return ChannelReading(
        ch=int(last.get("ch", 0)),
        module_type=str(last.get("type", "---")),
        voltage_v=round(sum(float(s.get("v_mv", 0)) for s in samples) / (1000.0 * n), 4),
        current_a=round(sum(float(s.get("i_ma", 0)) for s in samples) / (1000.0 * n), 4),
        power_w=round(sum(float(s.get("p_mw", 0)) for s in samples) / (1000.0 * n), 4),
        input_voltage_v=round(sum(float(s.get("in_mv", 0)) for s in samples) / (1000.0 * n), 4),
        temp_c=round(sum(float(s.get("temp_dc", 0)) for s in samples) / (10.0 * n), 1),
        mode=str(last.get("mode", "OFF")),
        on=bool(last.get("on", False)),
        online=bool(last.get("online", False)),
        err=int(last.get("err", 0)),
        confirm=str(last.get("confirm", "IDLE")),
        link_ack=int(last.get("link_ack", 0)),
        trip=_normalize_trip(last.get("trip")),
        mismatch=bool(last.get("mismatch", False)),
        locked=bool(last.get("locked", False)),
    )


def _validate_slot_online(by_ch: dict[int, dict[str, Any]], ch: int, label: str) -> dict[str, Any]:
    if ch not in by_ch:
        raise SweepValidationError(f"{label} CH{ch} is not paired on this controller")
    slot = by_ch[ch]
    if not slot.get("online", False):
        raise SweepValidationError(f"{label} CH{ch} ({slot.get('type', '---')}) is OFFLINE")
    if int(slot.get("err", 0)) != 0:
        raise SweepValidationError(
            f"{label} CH{ch} ({slot.get('type', '---')}) has active fault err={slot.get('err')}"
        )
    if bool(slot.get("locked", False)):
        raise SweepValidationError(
            f"{label} CH{ch} ({slot.get('type', '---')}) is LOCKED"
        )
    trip = _normalize_trip(slot.get("trip"))
    if trip != "NONE":
        raise SweepValidationError(
            f"{label} CH{ch} ({slot.get('type', '---')}) has active supervisory trip '{trip}'"
        )
    return slot


def _validate_module_param(module_type: str, param: str, load_mode: str | None) -> str | None:
    if module_type in PSU_TYPES:
        if param not in ("voltage", "current"):
            raise SweepValidationError(
                f"PSU module {module_type} only supports 'voltage' or 'current' sweeps, not {param!r}"
            )
        if load_mode is not None:
            raise SweepValidationError(f"load_mode is only valid for L1060, not {module_type}")
        return None
    if module_type in LOAD_TYPES:
        inferred = PARAM_TO_LOAD_MODE[param]
        resolved = load_mode.strip().upper() if load_mode is not None else inferred
        if resolved != inferred:
            raise SweepValidationError(
                f"L1060 {param} sweep requires mode {inferred}, got {resolved}"
            )
        return resolved
    raise SweepValidationError(f"Unsupported module type for sweep: {module_type!r}")


def _effective_limit(fw_val: float, cfg_val: float | None) -> float:
    """Return the strictest (smallest) positive limit across firmware and sweep config."""
    cands = [v for v in (fw_val, cfg_val) if v is not None and v > 0.0]
    return min(cands) if cands else 0.0


def _check_firmware_limits(
    slot: dict[str, Any],
    *,
    param: str,
    points: Sequence[float],
    fixed_v: float | None,
    fixed_i: float | None,
    apply_soft_limits: bool,
    cfg: SweepConfig,
    source_voltage_v: float | None = None,
    source_current_a: float | None = None,
) -> None:
    """Verify planned and existing setpoints fit within effective firmware & sweep limits."""
    del apply_soft_limits  # USB can only tighten limits; always enforce min(fw_lim, cfg_max).
    fw_max_v = float(slot.get("lim_mv", 0)) / 1000.0
    fw_max_i = float(slot.get("lim_ma", 0)) / 1000.0
    fw_max_w = float(slot.get("lim_mw", 0)) / 1000.0

    eff_max_v = _effective_limit(fw_max_v, cfg.max_voltage_v)
    eff_max_i = _effective_limit(fw_max_i, cfg.max_current_a)
    eff_max_w = _effective_limit(fw_max_w, cfg.max_power_w)

    ch = slot.get("ch")
    mtype = str(slot.get("type", "---"))
    existing_v = float(slot.get("set_mv", 0)) / 1000.0
    existing_i = float(slot.get("set_ma", 0)) / 1000.0

    if mtype in PSU_TYPES:
        eff_vs = list(points) if param == "voltage" else [fixed_v if fixed_v is not None else existing_v]
        eff_is = list(points) if param == "current" else [fixed_i if fixed_i is not None else existing_i]
        if eff_max_v > 0:
            for v_val in eff_vs:
                if v_val > eff_max_v + 1e-6:
                    src = "voltage sweep" if param == "voltage" else (
                        "fixed_voltage_v" if fixed_v is not None else "existing channel set_mv"
                    )
                    raise SweepValidationError(
                        f"CH{ch} {src}={v_val:.3f}V exceeds effective limit {eff_max_v:.3f}V"
                    )
        if eff_max_i > 0:
            for i_val in eff_is:
                if i_val > eff_max_i + 1e-6:
                    src = "current sweep" if param == "current" else (
                        "fixed_current_a" if fixed_i is not None else "existing channel set_ma"
                    )
                    raise SweepValidationError(
                        f"CH{ch} {src}={i_val:.3f}A exceeds effective limit {eff_max_i:.3f}A"
                    )
        if eff_max_w > 0:
            for v_val in eff_vs:
                for i_val in eff_is:
                    if v_val > 0 and i_val > 0 and (v_val * i_val) > eff_max_w + 1e-4:
                        raise SweepValidationError(
                            f"CH{ch} planned power {v_val:.3f}V * {i_val:.3f}A = "
                            f"{v_val * i_val:.2f}W exceeds effective limit {eff_max_w:.3f}W"
                        )
        return

    # L1060 electronic load limits
    if eff_max_v > 0:
        if param == "voltage" and any(p > eff_max_v + 1e-6 for p in points):
            raise SweepValidationError(
                f"CH{ch} voltage sweep exceeds effective limit {eff_max_v:.3f}V"
            )
    if eff_max_i > 0:
        if param == "current" and any(p > eff_max_i + 1e-6 for p in points):
            raise SweepValidationError(
                f"CH{ch} current sweep exceeds effective limit {eff_max_i:.3f}A"
            )
    if eff_max_w > 0 and param == "power" and any(p > eff_max_w + 1e-6 for p in points):
        raise SweepValidationError(
            f"CH{ch} power sweep exceeds effective limit {eff_max_w:.3f}W"
        )

    est_v = source_voltage_v
    if est_v is None or est_v <= 0:
        meas_v = float(slot.get("v_mv", 0)) / 1000.0
        if meas_v > 0:
            est_v = meas_v
        elif cfg.max_voltage_v is not None and cfg.max_voltage_v > 0:
            est_v = cfg.max_voltage_v

    if est_v is not None and est_v > 0:
        if param == "resistance":
            for r_val in points:
                if r_val <= 0:
                    raise SweepValidationError(f"CH{ch} resistance sweep target must be positive")
                implied_i = est_v / r_val
                implied_p = (est_v * est_v) / r_val
                if eff_max_i > 0 and implied_i > eff_max_i + 1e-6:
                    raise SweepValidationError(
                        f"CH{ch} resistance {r_val:.3f} Ohm at {est_v:.2f}V implies "
                        f"{implied_i:.2f}A > effective limit {eff_max_i:.3f}A"
                    )
                if eff_max_w > 0 and implied_p > eff_max_w + 1e-4:
                    raise SweepValidationError(
                        f"CH{ch} resistance {r_val:.3f} Ohm at {est_v:.2f}V implies "
                        f"{implied_p:.2f}W > effective limit {eff_max_w:.3f}W"
                    )
        elif param == "power":
            for p_val in points:
                implied_i = p_val / est_v
                if eff_max_i > 0 and implied_i > eff_max_i + 1e-6:
                    raise SweepValidationError(
                        f"CH{ch} power {p_val:.3f}W at {est_v:.2f}V implies "
                        f"{implied_i:.2f}A > effective limit {eff_max_i:.3f}A"
                    )
        elif param == "current" and eff_max_w > 0:
            for i_val in points:
                implied_p = est_v * i_val
                if implied_p > eff_max_w + 1e-4:
                    raise SweepValidationError(
                        f"CH{ch} current {i_val:.3f}A at {est_v:.2f}V implies "
                        f"{implied_p:.2f}W > effective limit {eff_max_w:.3f}W"
                    )

    # L1060 CV sweep: check against max_current_a and max_power_w using known source current limit.
    if param == "voltage":
        est_i = source_current_a
        if est_i is not None and est_i > 0:
            if eff_max_i > 0 and est_i > eff_max_i + 1e-6:
                raise SweepValidationError(
                    f"CH{ch} CV sweep source current limit {est_i:.3f}A exceeds "
                    f"effective limit {eff_max_i:.3f}A"
                )
            if eff_max_w > 0:
                for v_val in points:
                    implied_p = v_val * est_i
                    if implied_p > eff_max_w + 1e-4:
                        raise SweepValidationError(
                            f"CH{ch} CV voltage {v_val:.3f}V at {est_i:.2f}A implies "
                            f"{implied_p:.2f}W > effective limit {eff_max_w:.3f}W"
                        )


def _check_companion_firmware_limits(
    slot: dict[str, Any],
    *,
    apply_soft_limits: bool,
    cfg: SweepConfig,
    primary_max_voltage_v: float | None = None,
) -> None:
    """Verify companion channel setpoints (explicit or existing) fit within effective limits."""
    del apply_soft_limits
    fw_max_v = float(slot.get("lim_mv", 0)) / 1000.0
    fw_max_i = float(slot.get("lim_ma", 0)) / 1000.0
    fw_max_w = float(slot.get("lim_mw", 0)) / 1000.0

    eff_max_v = _effective_limit(fw_max_v, cfg.max_voltage_v)
    eff_max_i = _effective_limit(fw_max_i, cfg.max_current_a)
    eff_max_w = _effective_limit(fw_max_w, cfg.max_power_w)

    ch = slot.get("ch")
    mtype = str(slot.get("type", "---"))

    if mtype in LOAD_TYPES:
        has_explicit_load = any(
            v is not None
            for v in (
                cfg.companion_mode,
                cfg.companion_voltage_v,
                cfg.companion_current_a,
                cfg.companion_resistance_ohm,
                cfg.companion_power_w,
            )
        )
        if not has_explicit_load:
            raise SweepValidationError(
                f"Companion load CH{ch} ({mtype}) requires an explicit mode and setpoint "
                "(refusing to enable load at its previous unknown mode/setpoint)"
            )
        comp_mode = cfg.companion_mode.strip().upper() if cfg.companion_mode else None
        if comp_mode is None:
            if cfg.companion_resistance_ohm is not None:
                comp_mode = "CR"
            elif cfg.companion_power_w is not None:
                comp_mode = "CP"
            elif cfg.companion_voltage_v is not None:
                comp_mode = "CV"
            elif cfg.companion_current_a is not None:
                comp_mode = "CC"
        if comp_mode == "CC" and cfg.companion_current_a is None:
            raise SweepValidationError(f"Companion load CH{ch} CC mode requires companion_current_a")
        if comp_mode == "CV" and cfg.companion_voltage_v is None:
            raise SweepValidationError(f"Companion load CH{ch} CV mode requires companion_voltage_v")
        if comp_mode == "CR" and cfg.companion_resistance_ohm is None:
            raise SweepValidationError(f"Companion load CH{ch} CR mode requires companion_resistance_ohm")
        if comp_mode == "CP" and cfg.companion_power_w is None:
            raise SweepValidationError(f"Companion load CH{ch} CP mode requires companion_power_w")

        if eff_max_v > 0 and cfg.companion_voltage_v is not None and cfg.companion_voltage_v > eff_max_v + 1e-6:
            raise SweepValidationError(
                f"Companion CH{ch} companion_voltage_v={cfg.companion_voltage_v:.3f}V "
                f"exceeds effective limit {eff_max_v:.3f}V"
            )
        if eff_max_i > 0 and cfg.companion_current_a is not None and cfg.companion_current_a > eff_max_i + 1e-6:
            raise SweepValidationError(
                f"Companion CH{ch} companion_current_a={cfg.companion_current_a:.3f}A "
                f"exceeds effective limit {eff_max_i:.3f}A"
            )
        if eff_max_w > 0 and cfg.companion_power_w is not None and cfg.companion_power_w > eff_max_w + 1e-6:
            raise SweepValidationError(
                f"Companion CH{ch} companion_power_w={cfg.companion_power_w:.3f}W "
                f"exceeds effective limit {eff_max_w:.3f}W"
            )
        if primary_max_voltage_v is not None and primary_max_voltage_v > 0:
            if comp_mode == "CR" and cfg.companion_resistance_ohm is not None:
                if cfg.companion_resistance_ohm <= 0:
                    raise SweepValidationError(f"Companion CH{ch} resistance must be positive")
                implied_i = primary_max_voltage_v / cfg.companion_resistance_ohm
                implied_p = (primary_max_voltage_v * primary_max_voltage_v) / cfg.companion_resistance_ohm
                if eff_max_i > 0 and implied_i > eff_max_i + 1e-6:
                    raise SweepValidationError(
                        f"Companion CH{ch} CR={cfg.companion_resistance_ohm:.3f} Ohm at "
                        f"{primary_max_voltage_v:.2f}V implies {implied_i:.2f}A > {eff_max_i:.3f}A"
                    )
                if eff_max_w > 0 and implied_p > eff_max_w + 1e-4:
                    raise SweepValidationError(
                        f"Companion CH{ch} CR={cfg.companion_resistance_ohm:.3f} Ohm at "
                        f"{primary_max_voltage_v:.2f}V implies {implied_p:.2f}W > {eff_max_w:.3f}W"
                    )
            elif comp_mode == "CP" and cfg.companion_power_w is not None:
                implied_i = cfg.companion_power_w / primary_max_voltage_v
                if eff_max_i > 0 and implied_i > eff_max_i + 1e-6:
                    raise SweepValidationError(
                        f"Companion CH{ch} CP={cfg.companion_power_w:.2f}W at "
                        f"{primary_max_voltage_v:.2f}V implies {implied_i:.2f}A > {eff_max_i:.3f}A"
                    )
        return

    eff_v = (
        cfg.companion_voltage_v
        if cfg.companion_voltage_v is not None
        else (float(slot.get("set_mv", 0)) / 1000.0 if mtype in PSU_TYPES else None)
    )
    eff_i = (
        cfg.companion_current_a
        if cfg.companion_current_a is not None
        else (float(slot.get("set_ma", 0)) / 1000.0 if mtype in PSU_TYPES else None)
    )

    if eff_max_v > 0 and eff_v is not None and eff_v > eff_max_v + 1e-6:
        src = "companion_voltage_v" if cfg.companion_voltage_v is not None else "existing set_mv"
        raise SweepValidationError(
            f"Companion CH{ch} {src}={eff_v:.3f}V exceeds effective limit {eff_max_v:.3f}V"
        )
    if eff_max_i > 0 and eff_i is not None and eff_i > eff_max_i + 1e-6:
        src = "companion_current_a" if cfg.companion_current_a is not None else "existing set_ma"
        raise SweepValidationError(
            f"Companion CH{ch} {src}={eff_i:.3f}A exceeds effective limit {eff_max_i:.3f}A"
        )
    if eff_max_w > 0 and cfg.companion_power_w is not None and cfg.companion_power_w > eff_max_w + 1e-6:
        raise SweepValidationError(
            f"Companion CH{ch} companion_power_w={cfg.companion_power_w:.3f}W "
            f"exceeds effective limit {eff_max_w:.3f}W"
        )
    if (
        mtype in PSU_TYPES
        and eff_max_w > 0
        and eff_v is not None
        and eff_i is not None
        and eff_v > 0
        and eff_i > 0
        and (eff_v * eff_i) > eff_max_w + 1e-4
    ):
        raise SweepValidationError(
            f"Companion CH{ch} planned power {eff_v:.3f}V * {eff_i:.3f}A = "
            f"{eff_v * eff_i:.2f}W exceeds effective limit {eff_max_w:.3f}W"
        )


def _check_runtime_guards(
    cfg: SweepConfig,
    reading: ChannelReading,
    companion: ChannelReading | None,
) -> str | None:
    """Return an abort reason string if any runtime safety guard tripped, else None."""
    monitored = [reading] + ([companion] if companion is not None else [])
    for r in monitored:
        if not r.online:
            return f"CH{r.ch} went OFFLINE during sweep"
        if not r.on:
            return f"CH{r.ch} output turned OFF unexpectedly during sweep"
        if r.err != 0:
            return f"CH{r.ch} reported fault err={r.err}"
        if r.trip not in ("", "NONE"):
            return f"CH{r.ch} supervisory trip active ({r.trip})"
        if r.mismatch:
            return f"CH{r.ch} measurement/setting mismatch flagged"
        if r.confirm == "FAILED":
            return f"CH{r.ch} confirmation FAILED"
        if cfg.max_temp_c is not None and cfg.max_temp_c > 0 and r.temp_c > cfg.max_temp_c:
            return f"CH{r.ch} over-temperature ({r.temp_c:.1f}C > {cfg.max_temp_c:.1f}C)"
        if cfg.max_voltage_v is not None and cfg.max_voltage_v > 0:
            if r.voltage_v > (cfg.max_voltage_v * 1.05 + 0.05):
                return f"CH{r.ch} over-voltage ({r.voltage_v:.3f}V > {cfg.max_voltage_v:.3f}V)"
        if cfg.max_current_a is not None and cfg.max_current_a > 0:
            if r.current_a > (cfg.max_current_a * 1.05 + 0.05):
                return f"CH{r.ch} over-current ({r.current_a:.3f}A > {cfg.max_current_a:.3f}A)"
        if cfg.max_power_w is not None and cfg.max_power_w > 0:
            # Allow 5% + 0.1W measurement tolerance above soft limit before tripping.
            if r.power_w > (cfg.max_power_w * 1.05 + 0.1):
                return f"CH{r.ch} over-power ({r.power_w:.2f}W > {cfg.max_power_w:.2f}W)"

    if cfg.min_voltage_v is not None and cfg.min_voltage_v > 0:
        # Check load voltage (or swept channel voltage) against under-voltage cutoff.
        v_check = reading.voltage_v
        if v_check < cfg.min_voltage_v:
            return f"CH{reading.ch} under-voltage cutoff ({v_check:.3f}V < {cfg.min_voltage_v:.3f}V)"
        if companion is not None and companion.voltage_v < cfg.min_voltage_v:
            return (
                f"CH{companion.ch} under-voltage cutoff "
                f"({companion.voltage_v:.3f}V < {cfg.min_voltage_v:.3f}V)"
            )

    return None


def _verify_channels_still_on(client: OpenMdpClient, cfg: SweepConfig) -> str | None:
    """Verify primary (and companion) channels remain online, ON, and fault-free before stepping."""
    if cfg.companion_ch is not None:
        snap = client.status()
        by_ch = {int(s["ch"]): s for s in snap.get("slots", []) if "ch" in s}
        targets = (cfg.ch, cfg.companion_ch)
    else:
        slot = client.get_channel(cfg.ch)
        by_ch = {cfg.ch: slot}
        targets = (cfg.ch,)

    for ch in targets:
        if ch not in by_ch:
            return f"CH{ch} disappeared from status mid-sweep"
        s = by_ch[ch]
        if not bool(s.get("online", False)):
            return f"CH{ch} went OFFLINE mid-sweep"
        if int(s.get("err", 0)) != 0:
            return f"CH{ch} reported fault err={s.get('err')} mid-sweep"
        trip = _normalize_trip(s.get("trip"))
        if trip != "NONE":
            return f"CH{ch} supervisory trip active ({trip}) mid-sweep"
        if bool(s.get("mismatch", False)):
            return f"CH{ch} measurement/setting mismatch mid-sweep"
        if str(s.get("confirm", "IDLE")) == "FAILED":
            return f"CH{ch} confirmation FAILED mid-sweep"
        if not bool(s.get("on", False)):
            return (
                f"CH{ch} output turned OFF unexpectedly mid-sweep "
                "(external ALL-OFF / front-panel OFF / trip / watchdog); aborting without re-enabling"
            )
    return None


def _feed_sweep_watchdog(client: OpenMdpClient, wdt_ms: int) -> None:
    """Explicitly ping the firmware watchdog during active sweep execution (no background timer)."""
    if wdt_ms > 0:
        client.ping()


def _sleep_interruptible(
    seconds: float,
    cancel_event: threading.Event | None,
    *,
    client: OpenMdpClient | None = None,
    wdt_ms: int = 0,
) -> bool:
    """Sleep for `seconds`, returning True immediately if `cancel_event` becomes set.

    When a firmware host watchdog is armed (`wdt_ms > 0`), sleeps in bounded chunks and
    sends explicit `ping` heartbeats strictly from this active sweep loop so a stalled or
    crashed sweep stops feeding the watchdog.
    """
    if seconds <= 0.0:
        return bool(cancel_event and cancel_event.is_set())
    if wdt_ms <= 0 or client is None:
        if cancel_event is None:
            time.sleep(seconds)
            return False
        return cancel_event.wait(timeout=seconds)

    chunk = max(0.05, min(wdt_ms / 3000.0, 1.0))
    deadline = time.monotonic() + seconds
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return bool(cancel_event and cancel_event.is_set())
        wait_s = min(remaining, chunk)
        if cancel_event is None:
            time.sleep(wait_s)
        elif cancel_event.wait(timeout=wait_s):
            return True
        if deadline - time.monotonic() > 0.0:
            client.ping()


def _apply_step_target(
    client: OpenMdpClient,
    cfg: SweepConfig,
    module_type: str,
    resolved_load_mode: str | None,
    target: float,
    *,
    is_first_step: bool,
) -> dict[str, Any]:
    """Apply step setpoint. Enables output ONCE on step 0; subsequent steps update setpoints ONLY."""
    param = cfg.param.strip().lower()
    output_on_arg: bool | None = True if is_first_step else None
    if module_type in PSU_TYPES:
        v_v = target if param == "voltage" else (cfg.fixed_voltage_v if is_first_step else None)
        i_a = target if param == "current" else (cfg.fixed_current_a if is_first_step else None)
        return client.set_psu(
            cfg.ch,
            voltage_v=v_v,
            current_a=i_a,
            output_on=output_on_arg,
            wait=True,
            timeout_s=cfg.confirm_timeout_s,
        )

    # L1060 electronic load: set mode & output_on ONCE on step 0, setpoint-only on later steps.
    kwargs: dict[str, Any] = {
        "mode": resolved_load_mode if is_first_step else None,
        "output_on": output_on_arg,
        "wait": True,
        "timeout_s": cfg.confirm_timeout_s,
    }
    if param == "voltage":
        kwargs["voltage_v"] = target
    elif param == "current":
        kwargs["current_a"] = target
    elif param == "resistance":
        kwargs["resistance_ohm"] = target
    elif param == "power":
        kwargs["power_w"] = target
    return client.set_load(cfg.ch, **kwargs)


def _configure_companion(
    client: OpenMdpClient,
    cfg: SweepConfig,
    companion_type: str,
    *,
    output_on: bool,
) -> None:
    assert cfg.companion_ch is not None
    if companion_type in PSU_TYPES:
        if cfg.companion_voltage_v is None and cfg.companion_current_a is None:
            client.set_channel(cfg.companion_ch, on=output_on)
            client.wait_settled(ch=cfg.companion_ch, timeout_s=cfg.confirm_timeout_s)
        else:
            client.set_psu(
                cfg.companion_ch,
                voltage_v=cfg.companion_voltage_v,
                current_a=cfg.companion_current_a,
                output_on=output_on,
                wait=True,
                timeout_s=cfg.confirm_timeout_s,
            )
        return

    if companion_type in LOAD_TYPES:
        mode = cfg.companion_mode.strip().upper() if cfg.companion_mode else None
        if mode is None:
            if cfg.companion_resistance_ohm is not None:
                mode = "CR"
            elif cfg.companion_power_w is not None:
                mode = "CP"
            elif cfg.companion_voltage_v is not None:
                mode = "CV"
            elif cfg.companion_current_a is not None:
                mode = "CC"
        client.set_load(
            cfg.companion_ch,
            mode=mode,
            voltage_v=cfg.companion_voltage_v,
            current_a=cfg.companion_current_a,
            resistance_ohm=cfg.companion_resistance_ohm,
            power_w=cfg.companion_power_w,
            output_on=output_on,
            wait=True,
            timeout_s=cfg.confirm_timeout_s,
        )
        return

    raise SweepValidationError(f"Unsupported companion module type: {companion_type!r}")


def _safe_teardown_outputs(
    client: OpenMdpClient,
    ch: int,
    channel_type: str,
    companion_ch: int | None,
    companion_type: str | None,
    timeout_s: float,
) -> bool:
    """Turn off load first, then PSU, with `all_off` fallback. Returns True if confirmed OFF."""
    order: list[int] = []
    if companion_ch is not None:
        if channel_type in LOAD_TYPES:
            order = [ch, companion_ch]
        elif companion_type in LOAD_TYPES:
            order = [companion_ch, ch]
        else:
            order = [ch, companion_ch]
    else:
        order = [ch]

    all_confirmed = True
    for target_ch in order:
        try:
            client.set_channel(target_ch, on=False)
            st = client.wait_settled(ch=target_ch, timeout_s=timeout_s, expect_off=True)
            slots = st.get("slots", [])
            if not slots or slots[0].get("on", True):
                all_confirmed = False
        except OpenMdpError:
            all_confirmed = False

    if not all_confirmed:
        try:
            st = client.all_off(wait=True, timeout_s=timeout_s)
            slots = st.get("slots", [])
            all_confirmed = bool(slots) and all(not s.get("on", True) for s in slots)
        except OpenMdpError:
            all_confirmed = False

    return all_confirmed


def run_sweep(
    client: OpenMdpClient,
    cfg: SweepConfig,
    *,
    on_point: Callable[[SweepPoint], None] | None = None,
    cancel_event: threading.Event | None = None,
) -> SweepResult:
    """Execute a safe single-channel or coupled loaded sweep on `client`."""
    planned_points = validate_sweep_config(cfg)
    param = cfg.param.strip().lower()

    # Pre-flight live bench status check.
    st = client.status()
    by_ch = {int(s["ch"]): s for s in st.get("slots", []) if "ch" in s}

    primary_slot = _validate_slot_online(by_ch, cfg.ch, "Swept channel")
    channel_type = str(primary_slot.get("type", "---"))
    resolved_load_mode = _validate_module_param(channel_type, param, cfg.load_mode)

    comp_slot: dict[str, Any] | None = None
    companion_type: str | None = None
    companion_source_v: float | None = None
    companion_source_i: float | None = None
    primary_max_v: float | None = None
    if channel_type in PSU_TYPES:
        if param == "voltage":
            primary_max_v = max(planned_points)
        elif cfg.fixed_voltage_v is not None:
            primary_max_v = cfg.fixed_voltage_v
        else:
            primary_max_v = float(primary_slot.get("set_mv", 0)) / 1000.0

    if cfg.companion_ch is not None:
        comp_slot = _validate_slot_online(by_ch, cfg.companion_ch, "Companion channel")
        companion_type = str(comp_slot.get("type", "---"))
        if companion_type in PSU_TYPES and (
            cfg.companion_resistance_ohm is not None or cfg.companion_power_w is not None
        ):
            raise SweepValidationError(
                f"Companion PSU {companion_type} does not accept resistance or power setpoints"
            )
        _check_companion_firmware_limits(
            comp_slot,
            apply_soft_limits=cfg.apply_soft_limits,
            cfg=cfg,
            primary_max_voltage_v=primary_max_v,
        )
        if companion_type in PSU_TYPES:
            companion_source_v = (
                cfg.companion_voltage_v
                if cfg.companion_voltage_v is not None
                else float(comp_slot.get("set_mv", 0)) / 1000.0
            )
            companion_source_i = (
                cfg.companion_current_a
                if cfg.companion_current_a is not None
                else float(comp_slot.get("set_ma", 0)) / 1000.0
            )

    _check_firmware_limits(
        primary_slot,
        param=param,
        points=planned_points,
        fixed_v=cfg.fixed_voltage_v,
        fixed_i=cfg.fixed_current_a,
        apply_soft_limits=cfg.apply_soft_limits,
        cfg=cfg,
        source_voltage_v=companion_source_v,
        source_current_a=companion_source_i,
    )

    started_wall = time.time()
    started_mono = time.monotonic()

    if cfg.dry_run:
        dry_off = (not bool(primary_slot.get("on", False))) and (
            comp_slot is None or not bool(comp_slot.get("on", False))
        )
        return SweepResult(
            config=cfg,
            planned_points=planned_points,
            started_at=started_wall,
            duration_s=time.monotonic() - started_mono,
            points=[],
            aborted=False,
            abort_reason=None,
            dry_run=True,
            channel_type=channel_type,
            companion_type=companion_type,
            outputs_confirmed_off=dry_off,
        )

    # Tighten soft limits on the primary channel ONLY (monotonically lower; never raise or clear).
    if cfg.apply_soft_limits:
        cur_lim_mv = int(primary_slot.get("lim_mv", 0))
        cur_lim_ma = int(primary_slot.get("lim_ma", 0))
        cur_lim_mw = int(primary_slot.get("lim_mw", 0))
        push_v = (
            cfg.max_voltage_v
            if (
                cfg.max_voltage_v is not None
                and cfg.max_voltage_v > 0
                and (cur_lim_mv == 0 or _to_milli(cfg.max_voltage_v, "max_voltage_v") < cur_lim_mv)
            )
            else None
        )
        push_i = (
            cfg.max_current_a
            if (
                cfg.max_current_a is not None
                and cfg.max_current_a > 0
                and (cur_lim_ma == 0 or _to_milli(cfg.max_current_a, "max_current_a") < cur_lim_ma)
            )
            else None
        )
        push_w = (
            cfg.max_power_w
            if (
                cfg.max_power_w is not None
                and cfg.max_power_w > 0
                and (cur_lim_mw == 0 or _to_milli(cfg.max_power_w, "max_power_w") < cur_lim_mw)
            )
            else None
        )
        if push_v is not None or push_i is not None or push_w is not None:
            client.set_limits_units(
                cfg.ch,
                max_voltage_v=push_v,
                max_current_a=push_i,
                max_power_w=push_w,
            )

    # Arm sweep-owned firmware host watchdog if requested (fed explicitly during active steps only).
    started_watchdog = False
    if cfg.watchdog_ms > 0 and client.watchdog_timeout_ms == 0:
        client.set_watchdog(cfg.watchdog_ms)
        started_watchdog = True
    active_wdt_ms = client.watchdog_timeout_ms

    measured_points: list[SweepPoint] = []
    aborted = False
    abort_reason: str | None = None
    completed_normally = False
    outputs_confirmed_off = True

    try:
        companion_enabled = False
        if cancel_event is not None and cancel_event.is_set():
            aborted = True
            abort_reason = "Sweep cancelled before output enable"
        else:
            # Ensure any L1060 starts confirmed OFF before companion PSU ramp or mode change
            # (firmware strictly refuses switching L1060 mode while output is ON).
            if channel_type in LOAD_TYPES:
                _feed_sweep_watchdog(client, active_wdt_ms)
                client.set_channel(cfg.ch, on=False)
                client.wait_settled(
                    ch=cfg.ch,
                    timeout_s=cfg.confirm_timeout_s,
                    expect_off=True,
                )
            if cfg.companion_ch is not None and companion_type in LOAD_TYPES:
                _feed_sweep_watchdog(client, active_wdt_ms)
                client.set_channel(cfg.companion_ch, on=False)
                client.wait_settled(
                    ch=cfg.companion_ch,
                    timeout_s=cfg.confirm_timeout_s,
                    expect_off=True,
                )

            if cancel_event is not None and cancel_event.is_set():
                aborted = True
                abort_reason = "Sweep cancelled before companion enable"
            # Power-on sequencing: if companion is a PSU and swept channel is a load,
            # bring up the PSU first so the load sees a valid rail before enabling.
            elif cfg.companion_ch is not None and companion_type in PSU_TYPES:
                _feed_sweep_watchdog(client, active_wdt_ms)
                _configure_companion(client, cfg, companion_type, output_on=True)
                companion_enabled = True

        for idx, target in enumerate(planned_points):
            if aborted:
                break
            if cancel_event is not None and cancel_event.is_set():
                aborted = True
                abort_reason = "Sweep cancelled"
                break

            _feed_sweep_watchdog(client, active_wdt_ms)

            # On step 0 with an already-enabled companion PSU, confirm companion is still ON
            # before enabling the swept load. On later steps, verify all channels remain ON.
            if idx == 0 and companion_enabled and cfg.companion_ch is not None:
                comp_now = client.get_channel(cfg.companion_ch)
                if not bool(comp_now.get("on", False)) or not bool(comp_now.get("online", False)):
                    aborted = True
                    abort_reason = (
                        f"Companion CH{cfg.companion_ch} turned OFF before swept channel enable; aborting"
                    )
                    break
            elif idx > 0:
                alive_err = _verify_channels_still_on(client, cfg)
                if alive_err is not None:
                    aborted = True
                    abort_reason = alive_err
                    break

            step_settled = _apply_step_target(
                client,
                cfg,
                channel_type,
                resolved_load_mode,
                target,
                is_first_step=(idx == 0),
            )
            settled_slots = step_settled.get("slots", []) if isinstance(step_settled, dict) else []
            if settled_slots and not bool(settled_slots[0].get("on", False)):
                aborted = True
                abort_reason = (
                    f"CH{cfg.ch} output is OFF after step {idx} confirmation; aborting without re-enabling"
                )
                break

            # If companion is a load and swept channel is a PSU, bring up load
            # right after the PSU is confirmed ON on step 0 (only if not cancelled!).
            if (
                idx == 0
                and cfg.companion_ch is not None
                and companion_type is not None
                and not companion_enabled
            ):
                if cancel_event is not None and cancel_event.is_set():
                    aborted = True
                    abort_reason = "Sweep cancelled before companion enable"
                    break
                _feed_sweep_watchdog(client, active_wdt_ms)
                _configure_companion(client, cfg, companion_type, output_on=True)
                companion_enabled = True

            if _sleep_interruptible(cfg.settle_s, cancel_event, client=client, wdt_ms=active_wdt_ms):
                aborted = True
                abort_reason = "Sweep cancelled during settle"
                break

            # Dwell before single sample so measurement reflects the dwell window.
            if cfg.dwell_s > 0 and cfg.samples_per_step == 1:
                if _sleep_interruptible(cfg.dwell_s, cancel_event, client=client, wdt_ms=active_wdt_ms):
                    aborted = True
                    abort_reason = "Sweep cancelled during dwell"
                    break

            # Collect 1..N telemetry samples spaced across dwell window (min 20ms gap for N>1).
            primary_samples: list[dict[str, Any]] = []
            comp_samples: list[dict[str, Any]] = []
            if cfg.samples_per_step > 1:
                sample_gap = (
                    cfg.dwell_s / float(cfg.samples_per_step - 1)
                    if cfg.dwell_s > 0
                    else 0.02
                )
            else:
                sample_gap = 0.0

            cancelled_sampling = False
            for s_idx in range(cfg.samples_per_step):
                if cancel_event is not None and cancel_event.is_set():
                    aborted = True
                    abort_reason = "Sweep cancelled during sampling"
                    cancelled_sampling = True
                    break
                _feed_sweep_watchdog(client, active_wdt_ms)
                if cfg.companion_ch is not None:
                    snap = client.status()
                    snap_map = {int(s["ch"]): s for s in snap.get("slots", []) if "ch" in s}
                    if cfg.ch not in snap_map:
                        aborted = True
                        abort_reason = f"CH{cfg.ch} disappeared from status"
                        cancelled_sampling = True
                        break
                    if cfg.companion_ch not in snap_map:
                        aborted = True
                        abort_reason = f"CH{cfg.companion_ch} disappeared from status"
                        cancelled_sampling = True
                        break
                    primary_samples.append(snap_map[cfg.ch])
                    comp_samples.append(snap_map[cfg.companion_ch])
                else:
                    primary_samples.append(client.get_channel(cfg.ch))

                if s_idx + 1 < cfg.samples_per_step and sample_gap > 0:
                    if _sleep_interruptible(sample_gap, cancel_event, client=client, wdt_ms=active_wdt_ms):
                        aborted = True
                        abort_reason = "Sweep cancelled during dwell"
                        cancelled_sampling = True
                        break
            if cancelled_sampling:
                break

            reading = _reading_from_samples(primary_samples)
            comp_reading = _reading_from_samples(comp_samples) if comp_samples else None

            v_drop: float | None = None
            if comp_reading is not None:
                if channel_type in LOAD_TYPES and companion_type in PSU_TYPES:
                    v_drop = round(comp_reading.voltage_v - reading.voltage_v, 4)
                elif channel_type in PSU_TYPES and companion_type in LOAD_TYPES:
                    v_drop = round(reading.voltage_v - comp_reading.voltage_v, 4)

            r_eff: float | None = None
            if reading.current_a > 0.001:
                r_eff = round(reading.voltage_v / reading.current_a, 4)

            pt = SweepPoint(
                step=idx,
                timestamp_s=time.time(),
                elapsed_s=time.monotonic() - started_mono,
                target=target,
                reading=reading,
                companion=comp_reading,
                v_drop_v=v_drop,
                r_eff_ohm=r_eff,
            )
            measured_points.append(pt)
            if on_point is not None:
                on_point(pt)

            guard_msg = _check_runtime_guards(cfg, reading, comp_reading)
            if guard_msg is not None:
                aborted = True
                abort_reason = guard_msg
                break

        if not aborted:
            completed_normally = True

    except KeyboardInterrupt:
        aborted = True
        abort_reason = "Interrupted by user (KeyboardInterrupt)"
    except OpenMdpError as exc:
        aborted = True
        abort_reason = str(exc)
    finally:
        if cfg.turn_off_on_exit or aborted or not completed_normally:
            outputs_confirmed_off = _safe_teardown_outputs(
                client,
                cfg.ch,
                channel_type,
                cfg.companion_ch,
                companion_type,
                cfg.confirm_timeout_s,
            )
        else:
            outputs_confirmed_off = False
        if started_watchdog:
            client.stop_watchdog(disarm=outputs_confirmed_off)

    return SweepResult(
        config=cfg,
        planned_points=planned_points,
        started_at=started_wall,
        duration_s=time.monotonic() - started_mono,
        points=measured_points,
        aborted=aborted,
        abort_reason=abort_reason,
        dry_run=False,
        channel_type=channel_type,
        companion_type=companion_type,
        outputs_confirmed_off=outputs_confirmed_off,
    )


# --- Formatting and CSV/JSON export ---


def format_sweep_csv(result: SweepResult) -> str:
    """Serialize a SweepResult to CSV text."""
    buf = io.StringIO()
    has_comp = result.config.companion_ch is not None or any(
        p.companion is not None for p in result.points
    )
    fieldnames = [
        "step",
        "timestamp_s",
        "elapsed_s",
        "ch",
        "type",
        "param",
        "target",
        "v_v",
        "i_a",
        "p_w",
        "in_v",
        "temp_c",
        "mode",
        "on",
        "online",
        "err",
        "confirm",
        "r_eff_ohm",
    ]
    if has_comp:
        fieldnames.extend(
            [
                "companion_ch",
                "companion_type",
                "companion_v_v",
                "companion_i_a",
                "companion_p_w",
                "companion_temp_c",
                "companion_mode",
                "v_drop_v",
            ]
        )

    writer = csv.DictWriter(buf, fieldnames=fieldnames, lineterminator="\n")
    writer.writeheader()
    for pt in result.points:
        r = pt.reading
        row: dict[str, Any] = {
            "step": pt.step,
            "timestamp_s": f"{pt.timestamp_s:.6f}",
            "elapsed_s": f"{pt.elapsed_s:.4f}",
            "ch": r.ch,
            "type": r.module_type,
            "param": result.config.param,
            "target": f"{pt.target:.4f}",
            "v_v": f"{r.voltage_v:.4f}",
            "i_a": f"{r.current_a:.4f}",
            "p_w": f"{r.power_w:.4f}",
            "in_v": f"{r.input_voltage_v:.4f}",
            "temp_c": f"{r.temp_c:.1f}",
            "mode": r.mode,
            "on": int(r.on),
            "online": int(r.online),
            "err": r.err,
            "confirm": r.confirm,
            "r_eff_ohm": f"{pt.r_eff_ohm:.4f}" if pt.r_eff_ohm is not None else "",
        }
        if has_comp:
            c = pt.companion
            row.update(
                {
                    "companion_ch": c.ch if c is not None else "",
                    "companion_type": c.module_type if c is not None else "",
                    "companion_v_v": f"{c.voltage_v:.4f}" if c is not None else "",
                    "companion_i_a": f"{c.current_a:.4f}" if c is not None else "",
                    "companion_p_w": f"{c.power_w:.4f}" if c is not None else "",
                    "companion_temp_c": f"{c.temp_c:.1f}" if c is not None else "",
                    "companion_mode": c.mode if c is not None else "",
                    "v_drop_v": f"{pt.v_drop_v:.4f}" if pt.v_drop_v is not None else "",
                }
            )
        writer.writerow(row)
    return buf.getvalue()


def export_sweep_csv(result: SweepResult, path: str | Path) -> Path:
    """Write a SweepResult as CSV to `path`."""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(format_sweep_csv(result), encoding="utf-8")
    return out_path


def export_sweep_json(result: SweepResult, path: str | Path) -> Path:
    """Write a SweepResult as formatted JSON to `path`."""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(result.to_dict(), indent=2) + "\n", encoding="utf-8")
    return out_path


def format_sweep_table(result: SweepResult) -> str:
    """Format a SweepResult as a human-readable ASCII table."""
    unit = PARAM_UNITS.get(result.config.param, "")
    header_line = (
        f"Sweep CH{result.config.ch} ({result.channel_type}) "
        f"{result.config.param} [{result.planned_points[0]:.3f}..{result.planned_points[-1]:.3f} {unit}] "
        f"({result.completed_steps}/{result.total_steps} steps, {result.duration_s:.2f}s)"
    )
    if result.config.companion_ch is not None:
        header_line += f" + companion CH{result.config.companion_ch} ({result.companion_type})"
    if result.dry_run:
        return f"{header_line}\n(dry-run: pre-flight passed, no outputs enabled)"

    has_comp = any(p.companion is not None for p in result.points)
    cols = ["STEP", f"TARGET({unit})", "V_MEAS", "I_MEAS", "P_MEAS", "TEMP", "MODE"]
    if has_comp:
        cols.extend(["COMP_V", "COMP_I", "V_DROP"])

    rows: list[list[str]] = []
    for pt in result.points:
        r = pt.reading
        row = [
            str(pt.step),
            f"{pt.target:.3f}",
            f"{r.voltage_v:.3f}V",
            f"{r.current_a:.3f}A",
            f"{r.power_w:.2f}W",
            f"{r.temp_c:.1f}C",
            r.mode,
        ]
        if has_comp:
            c = pt.companion
            row.extend(
                [
                    f"{c.voltage_v:.3f}V" if c is not None else "-",
                    f"{c.current_a:.3f}A" if c is not None else "-",
                    f"{pt.v_drop_v:.3f}V" if pt.v_drop_v is not None else "-",
                ]
            )
        rows.append(row)

    widths = [len(c) for c in cols]
    for row in rows:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], len(cell))

    def _fmt(vals: Sequence[str]) -> str:
        return "  ".join(vals[i].ljust(widths[i]) for i in range(len(vals)))

    lines = [header_line, _fmt(cols), "  ".join("-" * w for w in widths)]
    lines.extend(_fmt(r) for r in rows)
    if result.aborted:
        lines.append(f"ABORTED: {result.abort_reason}")
    lines.append(
        f"Outputs confirmed OFF: {'yes' if result.outputs_confirmed_off else 'NO (CHECK BENCH)'}"
    )
    return "\n".join(lines)
