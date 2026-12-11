# SPDX-License-Identifier: MIT
"""Programmable List / Sequence Mode helpers, file I/O, and controller for OpenMDP."""

from __future__ import annotations

import csv
import io
import json
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from openmdp_host.transport import (
    OpenMdpClient,
    OpenMdpCommandError,
    OpenMdpTimeoutError,
    _to_milli,
    _validate_channel,
)

MAX_SEQUENCE_STEPS = 32
MIN_DWELL_MS = 50
MAX_DWELL_MS = 86_400_000
TERMINAL_SEQUENCE_STATES = frozenset({"IDLE", "COMPLETED", "ABORTED", "FAULTED"})


def _validate_repeat(repeat: int) -> int:
    if isinstance(repeat, bool) or not isinstance(repeat, int) or repeat < 0 or repeat > 65535:
        raise ValueError(f"repeat must be an integer in 0..65535 (0 = infinite), got {repeat!r}")
    return repeat


@dataclass(frozen=True)
class SequenceStep:
    """Single timed step in an OpenMDP List / Sequence table."""

    voltage_v: float = 0.0
    current_a: float = 0.0
    dwell_s: float = 1.0
    output_on: bool = True

    def __post_init__(self) -> None:
        _ = self.v_mv
        _ = self.i_ma
        _ = self.dwell_ms
        if not isinstance(self.output_on, bool):
            raise ValueError("output_on must be a boolean")

    @property
    def v_mv(self) -> int:
        return _to_milli(self.voltage_v, "voltage_v", allow_zero=True)

    @property
    def i_ma(self) -> int:
        return _to_milli(self.current_a, "current_a", allow_zero=True)

    @property
    def dwell_ms(self) -> int:
        ms = _to_milli(self.dwell_s, "dwell_s", allow_zero=False)
        if ms < MIN_DWELL_MS or ms > MAX_DWELL_MS:
            raise ValueError(
                f"dwell_s must be between {MIN_DWELL_MS / 1000.0:.3f}s and {MAX_DWELL_MS / 1000.0:.0f}s "
                f"(got {self.dwell_s}s)"
            )
        return ms

    def to_dict(self) -> dict[str, Any]:
        return {
            "voltage_v": round(self.v_mv / 1000.0, 3),
            "current_a": round(self.i_ma / 1000.0, 3),
            "dwell_s": round(self.dwell_ms / 1000.0, 3),
            "output_on": self.output_on,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> SequenceStep:
        if not isinstance(data, dict):
            raise ValueError("sequence step must be an object")
        allowed_keys = frozenset(
            {"v_mv", "voltage_v", "i_ma", "current_a", "dwell_ms", "dwell_s", "output_on", "on"}
        )
        unknown = sorted(k for k in data if k not in allowed_keys)
        if unknown:
            raise ValueError(f"Unknown sequence step key(s): {', '.join(unknown)}")

        def _num(key: str, default: float = 0.0) -> float:
            val = data.get(key, default)
            if isinstance(val, bool) or not isinstance(val, (int, float)):
                raise ValueError(f"sequence step '{key}' must be a number, got {val!r}")
            return float(val)

        if "v_mv" in data:
            v_v = _num("v_mv") / 1000.0
        else:
            v_v = _num("voltage_v", 0.0)

        if "i_ma" in data:
            i_a = _num("i_ma") / 1000.0
        else:
            i_a = _num("current_a", 0.0)

        if "dwell_ms" in data:
            dwell_s = _num("dwell_ms") / 1000.0
        elif "dwell_s" in data:
            dwell_s = _num("dwell_s")
        else:
            raise ValueError("sequence step requires 'dwell_s' or 'dwell_ms'")

        if "output_on" in data:
            if not isinstance(data["output_on"], bool):
                raise ValueError("sequence step 'output_on' must be a boolean")
            on = data["output_on"]
        elif "on" in data:
            if not isinstance(data["on"], bool):
                raise ValueError("sequence step 'on' must be a boolean")
            on = data["on"]
        else:
            on = (v_v > 0.0) or (i_a > 0.0)

        return cls(voltage_v=v_v, current_a=i_a, dwell_s=dwell_s, output_on=on)


@dataclass(frozen=True)
class SequenceTable:
    """Validated step table + repeat count suitable for loading onto an OpenMDP channel."""

    steps: tuple[SequenceStep, ...]
    repeat: int = 1

    def __post_init__(self) -> None:
        _validate_repeat(self.repeat)
        if not self.steps:
            raise ValueError("SequenceTable must contain at least 1 step")
        if len(self.steps) > MAX_SEQUENCE_STEPS:
            raise ValueError(
                f"SequenceTable supports at most {MAX_SEQUENCE_STEPS} steps (got {len(self.steps)})"
            )

    def to_dict(self) -> dict[str, Any]:
        return {
            "repeat": self.repeat,
            "steps": [s.to_dict() for s in self.steps],
        }

    def to_json(self, *, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    def to_csv(self) -> str:
        buf = io.StringIO()
        writer = csv.writer(buf, lineterminator="\n")
        writer.writerow(["voltage_v", "current_a", "dwell_s", "output_on"])
        for s in self.steps:
            writer.writerow(
                [
                    f"{s.v_mv / 1000.0:.3f}",
                    f"{s.i_ma / 1000.0:.3f}",
                    f"{s.dwell_ms / 1000.0:.3f}",
                    "1" if s.output_on else "0",
                ]
            )
        return buf.getvalue()

    @classmethod
    def from_json(cls, text: str) -> SequenceTable:
        raw = json.loads(text)
        if isinstance(raw, list):
            steps = tuple(SequenceStep.from_dict(item) for item in raw)
            return cls(steps=steps, repeat=1)
        if not isinstance(raw, dict) or not isinstance(raw.get("steps"), list):
            raise ValueError("Sequence JSON must be a list of steps or an object with 'steps'")
        unknown_top = sorted(k for k in raw if k not in ("steps", "repeat"))
        if unknown_top:
            raise ValueError(f"Unknown sequence JSON key(s): {', '.join(unknown_top)}")
        steps = tuple(SequenceStep.from_dict(item) for item in raw["steps"])
        raw_rep = raw.get("repeat", 1)
        if isinstance(raw_rep, bool) or not isinstance(raw_rep, int):
            raise ValueError(f"repeat must be an integer, got {raw_rep!r}")
        return cls(steps=steps, repeat=raw_rep)

    @classmethod
    def from_csv(cls, text: str, *, repeat: int = 1) -> SequenceTable:
        reader = csv.DictReader(io.StringIO(text))
        if not reader.fieldnames:
            raise ValueError("Sequence CSV is empty or missing header row")
        steps: list[SequenceStep] = []
        for row in reader:
            norm = {k.strip().lower(): (v or "").strip() for k, v in row.items() if k}
            if not any(norm.values()):
                continue
            v_v = float(norm.get("voltage_v", norm.get("v", "0") or "0"))
            i_a = float(norm.get("current_a", norm.get("i", "0") or "0"))
            if "dwell_ms" in norm and norm["dwell_ms"]:
                dwell_s = float(norm["dwell_ms"]) / 1000.0
            else:
                dwell_s = float(norm.get("dwell_s", norm.get("dwell", "")))
            raw_on = norm.get("output_on", norm.get("on", "")).lower()
            if raw_on in ("",):
                on = (v_v > 0.0) or (i_a > 0.0)
            elif raw_on in ("1", "true", "on", "yes"):
                on = True
            elif raw_on in ("0", "false", "off", "no"):
                on = False
            else:
                raise ValueError(f"Invalid output_on value in CSV: {raw_on!r}")
            steps.append(SequenceStep(voltage_v=v_v, current_a=i_a, dwell_s=dwell_s, output_on=on))
        return cls(steps=tuple(steps), repeat=repeat)

    @classmethod
    def load_file(cls, path: str | Path, *, repeat: int | None = None) -> SequenceTable:
        p = Path(path)
        text = p.read_text(encoding="utf-8")
        if p.suffix.lower() == ".csv":
            return cls.from_csv(text, repeat=1 if repeat is None else repeat)
        tbl = cls.from_json(text)
        if repeat is not None:
            return cls(steps=tbl.steps, repeat=repeat)
        return tbl

    def save_file(self, path: str | Path) -> None:
        p = Path(path)
        if p.suffix.lower() == ".csv":
            p.write_text(self.to_csv(), encoding="utf-8")
        else:
            p.write_text(self.to_json() + "\n", encoding="utf-8")


def parse_steps_spec(spec: str) -> list[SequenceStep]:
    """Parse compact CLI step spec: `V:I:DWELL_S[:on|off],...`.

    Example: `"3.3:1.0:0.5,5.0:1.0:0.5,0:0:0.5:off"`
    """
    steps: list[SequenceStep] = []
    for raw_item in spec.split(","):
        item = raw_item.strip()
        if not item:
            continue
        parts = [p.strip() for p in item.split(":")]
        if len(parts) not in (3, 4):
            raise ValueError(
                f"Invalid step '{item}': expected V:I:DWELL_S or V:I:DWELL_S:on|off"
            )
        v_v = float(parts[0])
        i_a = float(parts[1])
        dwell_s = float(parts[2])
        if len(parts) == 4:
            flag = parts[3].lower()
            if flag in ("1", "on", "true"):
                on = True
            elif flag in ("0", "off", "false"):
                on = False
            else:
                raise ValueError(f"Invalid output flag '{parts[3]}' in step '{item}'")
        else:
            on = (v_v > 0.0) or (i_a > 0.0)
        steps.append(SequenceStep(voltage_v=v_v, current_a=i_a, dwell_s=dwell_s, output_on=on))

    if not steps:
        raise ValueError("Step specification must contain at least one step")
    if len(steps) > MAX_SEQUENCE_STEPS:
        raise ValueError(f"Too many steps ({len(steps)} > {MAX_SEQUENCE_STEPS})")
    return steps


def linear_ramp(
    v_start: float,
    v_end: float,
    num_steps: int,
    *,
    current_a: float,
    dwell_s: float,
    repeat: int = 1,
) -> SequenceTable:
    """Build a linear voltage ramp sequence table."""
    if not isinstance(num_steps, int) or num_steps < 2 or num_steps > MAX_SEQUENCE_STEPS:
        raise ValueError(f"num_steps must be an integer in 2..{MAX_SEQUENCE_STEPS}")
    if not (math.isfinite(v_start) and math.isfinite(v_end)):
        raise ValueError("v_start and v_end must be finite")
    steps: list[SequenceStep] = []
    for k in range(num_steps):
        frac = k / float(num_steps - 1)
        v = v_start + (v_end - v_start) * frac
        steps.append(SequenceStep(voltage_v=v, current_a=current_a, dwell_s=dwell_s, output_on=True))
    return SequenceTable(steps=tuple(steps), repeat=repeat)


def pulse_train(
    v_high: float,
    current_a: float,
    on_s: float,
    off_s: float,
    *,
    repeat: int = 1,
    v_low: float = 0.0,
    i_low: float = 0.0,
) -> SequenceTable:
    """Build a 2-step ON/OFF (or high/low) pulse train sequence table."""
    low_on = (v_low > 0.0) or (i_low > 0.0)
    steps = (
        SequenceStep(voltage_v=v_high, current_a=current_a, dwell_s=on_s, output_on=True),
        SequenceStep(voltage_v=v_low, current_a=i_low, dwell_s=off_s, output_on=low_on),
    )
    return SequenceTable(steps=steps, repeat=repeat)


class SequenceController:
    """Typed NDJSON controller for OpenMDP's on-device List / Sequence Mode engine."""

    def __init__(self, client: OpenMdpClient) -> None:
        self.client = client

    def clear(self, ch: int) -> dict[str, Any]:
        ch = _validate_channel(ch)
        return self.client.request("seq_clear", ch=ch)

    def set_step(
        self,
        ch: int,
        step: SequenceStep,
        *,
        idx: int | None = None,
    ) -> dict[str, Any]:
        ch = _validate_channel(ch)
        if idx is not None and (isinstance(idx, bool) or not isinstance(idx, int) or idx < 0 or idx >= MAX_SEQUENCE_STEPS):
            raise ValueError(f"step idx must be in 0..{MAX_SEQUENCE_STEPS - 1}")
        return self.client.request(
            "seq_step",
            ch=ch,
            idx=idx,
            v_mv=step.v_mv,
            i_ma=step.i_ma,
            dwell_ms=step.dwell_ms,
            on=step.output_on,
        )

    def set_repeat(self, ch: int, repeat: int) -> dict[str, Any]:
        ch = _validate_channel(ch)
        repeat = _validate_repeat(repeat)
        return self.client.request("seq_config", ch=ch, repeat=repeat)

    def load(
        self,
        ch: int,
        steps: Sequence[SequenceStep] | SequenceTable,
        *,
        repeat: int | None = None,
    ) -> dict[str, Any]:
        """Clear and upload a complete step table + repeat count onto channel `ch`."""
        ch = _validate_channel(ch)
        if isinstance(steps, SequenceTable):
            step_list = list(steps.steps)
            eff_repeat = steps.repeat if repeat is None else _validate_repeat(repeat)
        else:
            step_list = list(steps)
            eff_repeat = 1 if repeat is None else _validate_repeat(repeat)

        if not step_list:
            raise ValueError("At least one step is required")
        if len(step_list) > MAX_SEQUENCE_STEPS:
            raise ValueError(f"At most {MAX_SEQUENCE_STEPS} steps are supported")

        self.clear(ch)
        count = 0
        for i, st in enumerate(step_list):
            resp = self.set_step(ch, st, idx=i)
            count = int(resp.get("count", i + 1))
        self.set_repeat(ch, eff_repeat)
        return {
            "ok": True,
            "ch": ch,
            "count": count,
            "repeat": eff_repeat,
        }

    def start(self, ch: int) -> dict[str, Any]:
        ch = _validate_channel(ch)
        return self.client.request("seq_start", ch=ch)

    def pause(self, ch: int) -> dict[str, Any]:
        ch = _validate_channel(ch)
        return self.client.request("seq_pause", ch=ch)

    def resume(self, ch: int) -> dict[str, Any]:
        ch = _validate_channel(ch)
        return self.client.request("seq_resume", ch=ch)

    def stop(self, ch: int | None = None) -> dict[str, Any]:
        if ch is not None:
            ch = _validate_channel(ch)
        return self.client.request("seq_stop", ch=ch)

    def status(self, ch: int | None = None) -> dict[str, Any]:
        if ch is not None:
            ch = _validate_channel(ch)
        return self.client.request("seq_status", ch=ch)

    def get_steps(self, ch: int) -> dict[str, Any]:
        ch = _validate_channel(ch)
        return self.client.request("seq_steps", ch=ch)

    def wait_complete(
        self,
        ch: int,
        *,
        timeout_s: float = 30.0,
        poll_interval_s: float = 0.05,
        raise_on_fault: bool = True,
        cancel_event: threading.Event | None = None,
    ) -> dict[str, Any]:
        """Poll `seq_status` until the sequence finishes (COMPLETED/ABORTED/FAULTED/IDLE).

        When `raise_on_fault` is True (default), any terminal state other than `COMPLETED`
        (including `ABORTED`, `FAULTED`, or `IDLE`) raises `OpenMdpCommandError`.
        """
        ch = _validate_channel(ch)
        deadline = time.monotonic() + float(timeout_s)
        wdt_ms = self.client.watchdog_timeout_ms
        ping_period = max(0.05, min(wdt_ms / 3000.0, 1.0)) if wdt_ms > 0 else 0.0
        last_ping = time.monotonic()
        while True:
            if cancel_event is not None and cancel_event.is_set():
                raise OpenMdpCommandError(
                    "ABORTED",
                    cmd="seq_wait",
                    message=f"CH{ch} sequence wait cancelled",
                )
            if wdt_ms > 0 and (time.monotonic() - last_ping) >= ping_period:
                self.client.ping()
                last_ping = time.monotonic()
            st = self.status(ch)
            state = str(st.get("state", "IDLE"))
            if state in TERMINAL_SEQUENCE_STATES:
                if state != "COMPLETED" and raise_on_fault:
                    reason = str(st.get("reason", state))
                    raise OpenMdpCommandError(
                        reason,
                        cmd="seq_wait",
                        response=st,
                        message=f"CH{ch} sequence did not complete (state={state}, reason={reason})",
                    )
                return st
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise OpenMdpTimeoutError(
                    f"Timed out after {timeout_s:.2f}s waiting for CH{ch} sequence completion"
                )
            sleep_for = min(poll_interval_s, max(0.01, remaining))
            if cancel_event is not None:
                if cancel_event.wait(timeout=sleep_for):
                    raise OpenMdpCommandError(
                        "ABORTED",
                        cmd="seq_wait",
                        message=f"CH{ch} sequence wait cancelled",
                    )
            else:
                time.sleep(sleep_for)


def format_sequence_status(resp: dict[str, Any]) -> str:
    """Format single-channel or multi-channel `seq_status` response as a readable table."""
    items = resp["sequences"] if "sequences" in resp else [resp]
    if not items:
        return "(no channels)"
    headers = ["CH", "STATE", "STEP", "LOOP", "TARGET", "REM", "REASON"]
    rows: list[list[str]] = []
    for item in items:
        ch = f"CH{item.get('ch', '?')}"
        state = str(item.get("state", "IDLE"))
        steps = int(item.get("steps", 0))
        step_idx = int(item.get("step", 0))
        step_str = f"{step_idx + 1}/{steps}" if steps > 0 else "0/0"
        loop = int(item.get("loop", 0))
        rep = int(item.get("repeat", 1))
        loop_str = f"{loop}/INF" if rep == 0 else f"{loop}/{rep}"
        if "v_mv" in item:
            if item.get("step_on", True):
                tgt = f"{item['v_mv'] / 1000.0:.2f}V/{item.get('i_ma', 0) / 1000.0:.2f}A"
            else:
                tgt = "OFF"
        else:
            tgt = "-"
        rem = f"{int(item.get('rem_ms', 0)) / 1000.0:.2f}s"
        reason = str(item.get("reason", "NONE"))
        rows.append([ch, state, step_str, loop_str, tgt, rem, reason])

    widths = [len(h) for h in headers]
    for r in rows:
        for i, cell in enumerate(r):
            widths[i] = max(widths[i], len(cell))

    def _fmt(vals: list[str]) -> str:
        return "  ".join(vals[i].ljust(widths[i]) for i in range(len(vals)))

    lines = [_fmt(headers), "  ".join("-" * w for w in widths)]
    lines.extend(_fmt(r) for r in rows)
    return "\n".join(lines)
