# SPDX-License-Identifier: MIT
"""Transport and NDJSON/SCPI client for OpenMDP hardware and desktop simulator.

Supports:
- TCP sockets (`tcp://host:port`) using only the Python standard library.
- USB CDC-ACM serial devices (`/dev/ttyACM*`, `COM*`) via optional `pyserial`,
  including VID:PID (`1209:0001`) / product (`OpenMDP M01`) auto-discovery.
"""

from __future__ import annotations

import collections
import json
import math
import os
import random
import select
import socket
import threading
import time
import urllib.parse
from typing import Any

OPENMDP_USB_VID = 0x1209
OPENMDP_USB_PID = 0x0001
OPENMDP_USB_PRODUCT = "OpenMDP M01"
VALID_LOAD_MODES = frozenset({"CC", "CV", "CR", "CP"})


class OpenMdpError(Exception):
    """Base exception for OpenMDP host operations."""


class OpenMdpTransportError(OpenMdpError):
    """Raised when opening, reading from, or writing to the device fails."""


class OpenMdpTimeoutError(OpenMdpError):
    """Raised when a device reply or setpoint confirmation times out."""


class OpenMdpCommandError(OpenMdpError):
    """Raised when OpenMDP firmware rejects a command (`ok: false`) or confirm fails."""

    def __init__(
        self,
        code: str,
        cmd: str = "",
        response: dict[str, Any] | None = None,
        message: str | None = None,
    ) -> None:
        self.code = code
        self.cmd = cmd
        self.response = response or {}
        detail = message or (
            f"OpenMDP command '{cmd}' failed: {code}" if cmd else f"OpenMDP error: {code}"
        )
        super().__init__(detail)


def _to_milli(value: float, name: str, *, allow_zero: bool = True) -> int:
    """Convert engineering units (V, A, Ohm, W) to integer milli-units."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    if value < 0 or (not allow_zero and value == 0):
        raise ValueError(f"{name} must be {'non-negative' if allow_zero else 'positive'}")
    return int(round(value * 1000.0))


def _validate_channel(ch: int) -> int:
    if isinstance(ch, bool) or not isinstance(ch, int) or ch < 1 or ch > 6:
        raise ValueError(f"channel must be an integer in 1..6, got {ch!r}")
    return ch


def _validate_preset_slot(slot: int) -> int:
    if isinstance(slot, bool) or not isinstance(slot, int) or slot < 0 or slot > 3:
        raise ValueError(f"preset slot must be an integer in 0..3, got {slot!r}")
    return slot


def discover_port() -> str:
    """Auto-discover a unique OpenMDP USB CDC port.

    Because 1209:0001 is a shared pid.codes development/testing PID, auto-discovery
    requires the USB product/description string to identify OpenMDP (rather than
    matching any arbitrary 1209:0001 device) and refuses ambiguous multi-device setups.
    """
    try:
        from serial.tools import list_ports  # type: ignore[import-untyped]
    except ImportError as exc:
        raise OpenMdpTransportError(
            "USB serial auto-discovery requires 'pyserial' (install with `pip install pyserial`), "
            "or specify a TCP endpoint via --port tcp://127.0.0.1:<port>."
        ) from exc

    ports = list(list_ports.comports())
    exact_matches: list[str] = []
    prod_matches: list[str] = []
    for p in ports:
        product = (p.product or "").strip()
        desc = (p.description or "").strip()
        ident = f"{product} {desc}".lower()
        is_openmdp_str = (OPENMDP_USB_PRODUCT.lower() in ident) or ("openmdp" in ident)
        if p.vid == OPENMDP_USB_VID and p.pid == OPENMDP_USB_PID and is_openmdp_str:
            exact_matches.append(str(p.device))
        elif p.vid is None and p.pid is None and is_openmdp_str:
            prod_matches.append(str(p.device))

    candidates = exact_matches or prod_matches
    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        raise OpenMdpTransportError(
            f"Multiple OpenMDP USB devices found ({', '.join(candidates)}). "
            "Pass --port <dev> explicitly to select the intended controller."
        )

    raise OpenMdpTransportError(
        f"No OpenMDP USB device found (expected VID:PID {OPENMDP_USB_VID:04x}:{OPENMDP_USB_PID:04x} "
        f"with product '{OPENMDP_USB_PRODUCT}'). Pass --port <dev|tcp://host:port> explicitly."
    )


def resolve_port(port: str | None) -> str:
    """Resolve explicit port, OPENMDP_PORT environment variable, or USB auto-discovery."""
    if port:
        return port
    env_port = os.environ.get("OPENMDP_PORT", "").strip()
    if env_port:
        return env_port
    return discover_port()


class OpenMdpTransport:
    """Line-oriented transport supporting `tcp://host:port` (stdlib) and serial (`pyserial`)."""

    def __init__(
        self,
        port: str | None = None,
        *,
        timeout_s: float = 3.0,
        baudrate: int = 115200,
    ) -> None:
        self._requested_port = port
        self.port: str | None = port
        self.timeout_s = float(timeout_s)
        self.baudrate = int(baudrate)
        self._sock: socket.socket | None = None
        self._serial: Any = None
        self._rx_buf = bytearray()
        self._closed = True

    @property
    def is_open(self) -> bool:
        return not self._closed and (self._sock is not None or self._serial is not None)

    def connect(self) -> OpenMdpTransport:
        if self.is_open:
            return self
        target = resolve_port(self._requested_port)
        self.port = target
        self._rx_buf.clear()

        if target.startswith("tcp://"):
            parsed = urllib.parse.urlparse(target)
            host = parsed.hostname or "127.0.0.1"
            port_num = parsed.port
            if port_num is None or not (1 <= port_num <= 65535):
                raise OpenMdpTransportError(f"Invalid TCP endpoint '{target}' (expected tcp://host:port)")
            try:
                sock = socket.create_connection((host, port_num), timeout=self.timeout_s)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(self.timeout_s)
            except OSError as exc:
                raise OpenMdpTransportError(f"Failed to connect to {target}: {exc}") from exc
            self._sock = sock
            self._closed = False
            return self

        serial_dev = target[len("serial://") :] if target.startswith("serial://") else target
        try:
            import serial  # type: ignore[import-untyped]
        except ImportError as exc:
            raise OpenMdpTransportError(
                f"Opening serial port '{serial_dev}' requires 'pyserial'. "
                "Install it with `pip install pyserial` or use a tcp:// endpoint."
            ) from exc

        try:
            try:
                ser = serial.Serial(
                    port=serial_dev,
                    baudrate=self.baudrate,
                    timeout=min(self.timeout_s, 0.25),
                    write_timeout=self.timeout_s,
                    exclusive=True,
                )
            except TypeError:
                ser = serial.Serial(
                    port=serial_dev,
                    baudrate=self.baudrate,
                    timeout=min(self.timeout_s, 0.25),
                    write_timeout=self.timeout_s,
                )
            ser.reset_input_buffer()
        except Exception as exc:
            raise OpenMdpTransportError(f"Failed to open serial port '{serial_dev}': {exc}") from exc

        self._serial = ser
        self._closed = False
        return self

    def close(self) -> None:
        self._closed = True
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
        self._rx_buf.clear()

    def __enter__(self) -> OpenMdpTransport:
        return self.connect()

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def write_line(self, line: str) -> None:
        if not self.is_open:
            raise OpenMdpTransportError("Transport is not open")
        payload = (line.rstrip("\r\n") + "\n").encode("utf-8")
        if self._sock is not None:
            try:
                self._sock.sendall(payload)
            except OSError as exc:
                raise OpenMdpTransportError(f"TCP write error: {exc}") from exc
            return
        if self._serial is not None:
            try:
                self._serial.write(payload)
                self._serial.flush()
            except Exception as exc:
                raise OpenMdpTransportError(f"Serial write error: {exc}") from exc

    def read_line(self, timeout_s: float | None = None) -> str:
        if not self.is_open:
            raise OpenMdpTransportError("Transport is not open")

        deadline = time.monotonic() + (self.timeout_s if timeout_s is None else float(timeout_s))
        while True:
            nl = self._rx_buf.find(b"\n")
            if nl != -1:
                raw = bytes(self._rx_buf[:nl])
                del self._rx_buf[: nl + 1]
                return raw.rstrip(b"\r").decode("utf-8", errors="replace")

            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise OpenMdpTimeoutError("Timed out waiting for response line from OpenMDP")

            if self._sock is not None:
                self._sock.settimeout(min(remaining, 0.25))
                try:
                    chunk = self._sock.recv(4096)
                except socket.timeout:
                    continue
                except OSError as exc:
                    raise OpenMdpTransportError(f"TCP read error: {exc}") from exc
                if not chunk:
                    raise OpenMdpTransportError("TCP peer closed connection")
                self._rx_buf.extend(chunk)
            elif self._serial is not None:
                self._serial.timeout = min(remaining, 0.25)
                try:
                    waiting = getattr(self._serial, "in_waiting", 0) or 1
                    chunk = self._serial.read(min(int(waiting), 4096))
                except Exception as exc:
                    raise OpenMdpTransportError(f"Serial read error: {exc}") from exc
                if chunk:
                    self._rx_buf.extend(chunk)

    def drain_available_lines(self) -> list[str]:
        """Non-blocking drain of any complete lines already buffered or waiting in kernel RX."""
        if not self.is_open:
            return []
        if self._sock is not None:
            try:
                while True:
                    ready, _, _ = select.select([self._sock], [], [], 0.0)
                    if not ready:
                        break
                    chunk = self._sock.recv(4096)
                    if not chunk:
                        break
                    self._rx_buf.extend(chunk)
            except OSError:
                pass
        elif self._serial is not None:
            try:
                waiting = int(getattr(self._serial, "in_waiting", 0) or 0)
                if waiting > 0:
                    chunk = self._serial.read(waiting)
                    if chunk:
                        self._rx_buf.extend(chunk)
            except Exception:
                pass

        lines: list[str] = []
        while True:
            nl = self._rx_buf.find(b"\n")
            if nl == -1:
                break
            raw = bytes(self._rx_buf[:nl])
            del self._rx_buf[: nl + 1]
            lines.append(raw.rstrip(b"\r").decode("utf-8", errors="replace"))
        return lines


class OpenMdpClient:
    """Thread-safe NDJSON + SCPI client for OpenMDP with async event queuing and watchdog."""

    def __init__(
        self,
        port: str | None = None,
        *,
        transport: OpenMdpTransport | None = None,
        timeout_s: float = 3.0,
        baudrate: int = 115200,
    ) -> None:
        self.transport = transport or OpenMdpTransport(port, timeout_s=timeout_s, baudrate=baudrate)
        self.timeout_s = float(timeout_s)
        self._lock = threading.RLock()
        self._next_id = random.randint(1, 100_000)
        self.events: collections.deque[dict[str, Any]] = collections.deque(maxlen=256)

        self._wdt_timeout_ms: int = 0
        self._wdt_last_error: Exception | None = None
        self._wdt_ping_count: int = 0

    def connect(self) -> OpenMdpClient:
        with self._lock:
            self.transport.connect()
        return self

    def close(self, *, disarm_watchdog: bool = False) -> None:
        self.stop_watchdog(disarm=disarm_watchdog)
        with self._lock:
            self.transport.close()

    def __enter__(self) -> OpenMdpClient:
        return self.connect()

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    # --- Explicit host watchdog controls (no automatic background keepalive timer) ---

    @property
    def watchdog_timeout_ms(self) -> int:
        return self._wdt_timeout_ms

    @property
    def watchdog_last_error(self) -> Exception | None:
        return self._wdt_last_error

    @property
    def watchdog_ping_count(self) -> int:
        return self._wdt_ping_count

    def wdog_ping(self) -> dict[str, Any]:
        """Explicitly feed the armed firmware host watchdog."""
        return self.ping()

    def stop_watchdog(self, *, disarm: bool = False) -> None:
        """Optionally disarm the firmware host watchdog."""
        if disarm and self._wdt_timeout_ms > 0 and self.transport.is_open:
            try:
                self.set_watchdog(0)
            except OpenMdpError:
                pass
        if disarm:
            self._wdt_timeout_ms = 0

    # --- Low-level NDJSON and SCPI transport methods ---

    def drain_events(self) -> list[dict[str, Any]]:
        """Pop and return all queued asynchronous `{"event": ...}` messages."""
        with self._lock:
            out = list(self.events)
            self.events.clear()
            return out

    def request(
        self,
        cmd: str,
        *,
        timeout_s: float | None = None,
        **params: Any,
    ) -> dict[str, Any]:
        """Send an NDJSON command with auto-incrementing id and return the matched response."""
        with self._lock:
            req_id = self._next_id
            self._next_id += 1

            payload: dict[str, Any] = {"id": req_id, "cmd": cmd}
            for key, val in params.items():
                if val is not None:
                    payload[key] = val

            encoded = json.dumps(payload, separators=(",", ":"), ensure_ascii=True)
            self.transport.write_line(encoded)

            wait_s = self.timeout_s if timeout_s is None else float(timeout_s)
            deadline = time.monotonic() + wait_s

            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise OpenMdpTimeoutError(
                        f"Timed out waiting for NDJSON reply to cmd='{cmd}' (id={req_id})"
                    )
                line = self.transport.read_line(timeout_s=remaining).strip()
                if not line:
                    continue
                if not line.startswith("{"):
                    # Ignore stray non-JSON line while awaiting NDJSON response.
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if not isinstance(msg, dict):
                    continue
                if "event" in msg:
                    self.events.append(msg)
                    continue
                if "id" not in msg:
                    # Firmware emits id-less error on e.g. LINE_TOO_LONG or malformed framing.
                    if msg.get("ok") is False:
                        raise OpenMdpCommandError(
                            str(msg.get("err", "ERR")), cmd=cmd, response=msg
                        )
                    continue
                if msg.get("id") != req_id:
                    continue
                if msg.get("ok") is not True:
                    raise OpenMdpCommandError(
                        str(msg.get("err", "ERR")), cmd=cmd, response=msg
                    )
                return msg

    def scpi(
        self,
        cmd: str,
        *,
        expect_reply: bool | None = None,
        timeout_s: float | None = None,
    ) -> str | None:
        """Send a raw SCPI command; returns the response line if a query."""
        cleaned = cmd.strip()
        if not cleaned:
            raise ValueError("SCPI command must not be empty")
        if cleaned.startswith("{"):
            raise ValueError("SCPI command must not start with '{' (use request() for NDJSON)")

        if expect_reply is None:
            expect_reply = any("?" in part.split()[0] for part in cleaned.split(";") if part.strip())

        is_stat_json = any(
            part.strip().upper().startswith("STAT:JSON?") or part.strip().upper().startswith(":STAT:JSON?")
            for part in cleaned.split(";")
        )

        with self._lock:
            # Drain any stale buffered lines before issuing an uncorrelated SCPI command.
            for stale in self.transport.drain_available_lines():
                s_line = stale.strip()
                if s_line.startswith("{"):
                    try:
                        parsed = json.loads(s_line)
                    except json.JSONDecodeError:
                        continue
                    if isinstance(parsed, dict) and "event" in parsed:
                        self.events.append(parsed)

            self.transport.write_line(cleaned)
            if not expect_reply:
                return None

            wait_s = self.timeout_s if timeout_s is None else float(timeout_s)
            deadline = time.monotonic() + wait_s
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise OpenMdpTimeoutError(f"Timed out waiting for SCPI reply to '{cleaned}'")
                line = self.transport.read_line(timeout_s=remaining).strip()
                if not line:
                    continue
                # Filter async NDJSON events and any stray/late NDJSON replies so they
                # never get returned as an unrelated SCPI answer.
                if line.startswith("{"):
                    try:
                        parsed = json.loads(line)
                    except json.JSONDecodeError:
                        if is_stat_json:
                            return line
                        continue
                    if isinstance(parsed, dict):
                        if "event" in parsed:
                            self.events.append(parsed)
                            continue
                        if "id" in parsed:
                            continue
                        if not is_stat_json and "ok" in parsed:
                            continue
                return line

    # --- Typed high-level NDJSON commands ---

    def info(self) -> dict[str, Any]:
        return self.request("info")

    def status(self, ch: int | None = None) -> dict[str, Any]:
        if ch is not None:
            ch = _validate_channel(ch)
        return self.request("status", ch=ch)

    def get_channel(self, ch: int) -> dict[str, Any]:
        ch = _validate_channel(ch)
        resp = self.status(ch=ch)
        slots = resp.get("slots", [])
        if not slots:
            raise OpenMdpCommandError("NOT_FOUND", cmd="status", response=resp)
        return slots[0]

    def set_channel(
        self,
        ch: int,
        *,
        v_mv: int | None = None,
        i_ma: int | None = None,
        r_mohm: int | None = None,
        p_mw: int | None = None,
        mode: str | None = None,
        on: bool | None = None,
    ) -> dict[str, Any]:
        ch = _validate_channel(ch)
        norm_mode: str | None = None
        if mode is not None:
            norm_mode = mode.strip().upper()
            if norm_mode not in VALID_LOAD_MODES:
                raise ValueError(f"mode must be one of {sorted(VALID_LOAD_MODES)}, got {mode!r}")
        if (
            v_mv is None
            and i_ma is None
            and r_mohm is None
            and p_mw is None
            and norm_mode is None
            and on is None
        ):
            raise ValueError("At least one setpoint or output parameter must be specified")
        return self.request(
            "set",
            ch=ch,
            v_mv=v_mv,
            i_ma=i_ma,
            r_mohm=r_mohm,
            p_mw=p_mw,
            mode=norm_mode,
            on=on,
        )

    def set_psu(
        self,
        ch: int,
        *,
        voltage_v: float | None = None,
        current_a: float | None = None,
        output_on: bool | None = None,
        wait: bool = False,
        timeout_s: float = 3.0,
    ) -> dict[str, Any]:
        v_mv = _to_milli(voltage_v, "voltage_v") if voltage_v is not None else None
        i_ma = _to_milli(current_a, "current_a") if current_a is not None else None
        resp = self.set_channel(ch, v_mv=v_mv, i_ma=i_ma, on=output_on)
        if wait:
            return self.wait_settled(ch=ch, timeout_s=timeout_s)
        return resp

    def set_load(
        self,
        ch: int,
        *,
        mode: str | None = None,
        voltage_v: float | None = None,
        current_a: float | None = None,
        resistance_ohm: float | None = None,
        power_w: float | None = None,
        output_on: bool | None = None,
        wait: bool = False,
        timeout_s: float = 3.0,
    ) -> dict[str, Any]:
        v_mv = _to_milli(voltage_v, "voltage_v") if voltage_v is not None else None
        i_ma = _to_milli(current_a, "current_a") if current_a is not None else None
        r_mohm = _to_milli(resistance_ohm, "resistance_ohm") if resistance_ohm is not None else None
        p_mw = _to_milli(power_w, "power_w") if power_w is not None else None
        resp = self.set_channel(
            ch,
            mode=mode,
            v_mv=v_mv,
            i_ma=i_ma,
            r_mohm=r_mohm,
            p_mw=p_mw,
            on=output_on,
        )
        if wait:
            return self.wait_settled(ch=ch, timeout_s=timeout_s)
        return resp

    def all_off(self, *, wait: bool = False, timeout_s: float = 3.0) -> dict[str, Any]:
        resp = self.request("all_off")
        if wait:
            return self.wait_settled(timeout_s=timeout_s, expect_off=True)
        return resp

    def set_limits(
        self,
        ch: int,
        *,
        max_mv: int | None = None,
        max_ma: int | None = None,
        max_mw: int | None = None,
    ) -> dict[str, Any]:
        ch = _validate_channel(ch)
        if max_mv is None and max_ma is None and max_mw is None:
            raise ValueError("At least one limit (max_mv, max_ma, max_mw) must be specified")
        return self.request("limits", ch=ch, max_mv=max_mv, max_ma=max_ma, max_mw=max_mw)

    def set_limits_units(
        self,
        ch: int,
        *,
        max_voltage_v: float | None = None,
        max_current_a: float | None = None,
        max_power_w: float | None = None,
    ) -> dict[str, Any]:
        max_mv = _to_milli(max_voltage_v, "max_voltage_v") if max_voltage_v is not None else None
        max_ma = _to_milli(max_current_a, "max_current_a") if max_current_a is not None else None
        max_mw = _to_milli(max_power_w, "max_power_w") if max_power_w is not None else None
        return self.set_limits(ch, max_mv=max_mv, max_ma=max_ma, max_mw=max_mw)

    def set_cal_trim(
        self,
        ch: int,
        *,
        v_off_mv: int | None = None,
        v_gain_ppm: int | None = None,
        i_off_ma: int | None = None,
        i_gain_ppm: int | None = None,
    ) -> dict[str, Any]:
        ch = _validate_channel(ch)
        if v_off_mv is None and v_gain_ppm is None and i_off_ma is None and i_gain_ppm is None:
            raise ValueError("At least one cal_trim field must be specified")
        return self.request(
            "cal_trim",
            ch=ch,
            v_off_mv=v_off_mv,
            v_gain_ppm=v_gain_ppm,
            i_off_ma=i_off_ma,
            i_gain_ppm=i_gain_ppm,
        )

    def set_watchdog(self, timeout_ms: int) -> dict[str, Any]:
        if isinstance(timeout_ms, bool) or not isinstance(timeout_ms, int) or timeout_ms < 0:
            raise ValueError("timeout_ms must be a non-negative integer")
        resp = self.request("watchdog", timeout_ms=timeout_ms)
        self._wdt_timeout_ms = timeout_ms
        self._wdt_last_error = None
        return resp

    def ping(self) -> dict[str, Any]:
        try:
            resp = self.request("ping")
        except Exception as exc:
            self._wdt_last_error = exc
            raise
        self._wdt_ping_count += 1
        self._wdt_last_error = None
        return resp

    def set_stream(self, hz: int) -> dict[str, Any]:
        if isinstance(hz, bool) or not isinstance(hz, int) or hz < 0 or hz > 10:
            raise ValueError("hz must be an integer in 0..10")
        return self.request("stream", hz=hz)

    # --- Milestone 3 commands (names, presets, linked groups, flash persistence) ---

    def rename(self, ch: int, name: str) -> dict[str, Any]:
        ch = _validate_channel(ch)
        if len(name) > 8:
            raise ValueError("Channel name must be at most 8 characters")
        return self.request("rename", ch=ch, name=name)

    def swap_slots(self, ch_a: int, ch_b: int) -> dict[str, Any]:
        """Swap two existing channel slots in RAM (requires all outputs OFF; call save_config() to persist)."""
        ch_a = _validate_channel(ch_a)
        ch_b = _validate_channel(ch_b)
        if ch_a == ch_b:
            raise ValueError("ch_a and ch_b must be different channels")
        return self.request("slot_swap", ch_a=ch_a, ch_b=ch_b)

    def list_presets(self) -> dict[str, Any]:
        return self.request("presets")

    def save_preset(self, slot: int, name: str | None = None) -> dict[str, Any]:
        slot = _validate_preset_slot(slot)
        if name is not None and len(name) > 8:
            raise ValueError("Preset name must be at most 8 characters")
        return self.request("preset_save", slot=slot, name=name)

    def load_preset(
        self,
        slot: int,
        *,
        wait: bool = False,
        timeout_s: float = 3.0,
    ) -> dict[str, Any]:
        slot = _validate_preset_slot(slot)
        resp = self.request("preset_load", slot=slot)
        if wait:
            return self.wait_settled(timeout_s=timeout_s)
        return resp

    def group(
        self,
        *,
        mask: int | None = None,
        common_on: bool | None = None,
        track_v: bool | None = None,
    ) -> dict[str, Any]:
        if mask is not None and (isinstance(mask, bool) or not isinstance(mask, int) or mask < 0 or mask > 63):
            raise ValueError("group mask must be an integer in 0..63")
        return self.request("group", mask=mask, common_on=common_on, track_v=track_v)

    def group_set(
        self,
        *,
        on: bool | None = None,
        v_mv: int | None = None,
        mask: int | None = None,
        wait: bool = False,
        timeout_s: float = 3.0,
    ) -> dict[str, Any]:
        if on is None and v_mv is None:
            raise ValueError("group_set requires at least one of on or v_mv")
        if mask is not None and (isinstance(mask, bool) or not isinstance(mask, int) or mask < 0 or mask > 63):
            raise ValueError("group mask must be an integer in 0..63")
        resp = self.request("group_set", on=on, v_mv=v_mv, mask=mask)
        if wait:
            return self.wait_settled(timeout_s=timeout_s)
        return resp

    def save_config(self) -> dict[str, Any]:
        return self.request("save")

    def factory_reset_config(self) -> dict[str, Any]:
        return self.request("factory_reset_config")

    # --- Synchronization helper ---

    def wait_settled(
        self,
        ch: int | None = None,
        *,
        timeout_s: float = 3.0,
        poll_interval_s: float = 0.05,
        expect_off: bool = False,
    ) -> dict[str, Any]:
        """Poll NDJSON status until pending desired-state confirmations settle."""
        if ch is not None:
            ch = _validate_channel(ch)

        deadline = time.monotonic() + float(timeout_s)
        while True:
            st = self.status(ch=ch)
            slots = st.get("slots", [])
            if expect_off:
                # For OFF / ALL-OFF confirmation, judge success by reported `on == False`
                # and no pending confirmation (do not fail on stale FAILED of an already-OFF offline slot).
                still_pending = any(
                    s.get("confirm") == "PENDING" or bool(s.get("on", False))
                    for s in slots
                )
                if not still_pending:
                    return st
            else:
                failed = [s for s in slots if s.get("confirm") == "FAILED"]
                if failed:
                    chs = ",".join(str(s.get("ch")) for s in failed)
                    raise OpenMdpCommandError(
                        "CONFIRM_FAILED",
                        cmd="wait_settled",
                        response=st,
                        message=f"Setpoint confirmation failed on channel(s): {chs}",
                    )

                pending = any(s.get("confirm") == "PENDING" for s in slots)
                if not pending:
                    return st

            if time.monotonic() >= deadline:
                raise OpenMdpTimeoutError(
                    f"Timed out after {timeout_s:.2f}s waiting for channel settlement"
                )
            time.sleep(min(poll_interval_s, max(0.01, deadline - time.monotonic())))
