# SPDX-License-Identifier: MIT
"""Command-line interface (`openmdp`) for OpenMDP hardware and simulator."""

from __future__ import annotations

import argparse
import json
import sys
from typing import Any, Sequence

from openmdp_host.sequence import (
    SequenceController,
    SequenceTable,
    format_sequence_status,
    parse_steps_spec,
)
from openmdp_host.sweep import (
    SweepConfig,
    export_sweep_csv,
    export_sweep_json,
    format_sweep_table,
    run_sweep,
)
from openmdp_host.transport import (
    OpenMdpClient,
    OpenMdpError,
    _to_milli,
)


def _format_setpoint(slot: dict[str, Any]) -> str:
    mtype = str(slot.get("type", "---"))
    set_v = slot.get("set_mv", 0) / 1000.0
    set_i = slot.get("set_ma", 0) / 1000.0
    if mtype == "L1060":
        mode = str(slot.get("mode", "OFF"))
        if mode == "CR":
            return f"{slot.get('set_r_mohm', 0) / 1000.0:.2f}R"
        if mode == "CP":
            return f"{slot.get('set_p_mw', 0) / 1000.0:.2f}W"
        if mode == "CV":
            return f"{set_v:.2f}V"
        return f"{set_i:.3f}A"
    return f"{set_v:.2f}V/{set_i:.3f}A"


def format_status_table(status_resp: dict[str, Any]) -> str:
    slots = status_resp.get("slots", [])
    if not slots:
        return "(no paired channels)"

    headers = [
        "CH",
        "NAME",
        "TYPE",
        "LINK",
        "OUT",
        "V_OUT",
        "I_OUT",
        "P_OUT",
        "SET",
        "TEMP",
        "CONFIRM",
        "FLAGS",
    ]
    rows: list[list[str]] = []
    for s in slots:
        ch = f"CH{s.get('ch', '?')}"
        name = str(s.get("name", "")) or "-"
        mtype = str(s.get("type", "---"))
        online = bool(s.get("online", False))
        ack = int(s.get("link_ack", 0))
        link = f"ON({ack}%)" if online else "OFFLINE"
        mode = str(s.get("mode", "OFF"))
        out_str = f"ON:{mode}" if s.get("on") else "OFF"
        v_str = f"{s.get('v_mv', 0) / 1000.0:.3f}V"
        i_str = f"{s.get('i_ma', 0) / 1000.0:.3f}A"
        p_str = f"{s.get('p_mw', 0) / 1000.0:.2f}W"
        set_str = _format_setpoint(s)
        temp_str = f"{s.get('temp_dc', 0) / 10.0:.1f}C"
        confirm = str(s.get("confirm", "IDLE"))
        flags: list[str] = []
        if s.get("locked"):
            flags.append("LOCK")
        if s.get("err", 0):
            flags.append(f"ERR:{s.get('err')}")
        trip = str(s.get("trip") or "").strip().upper()
        if trip and trip != "NONE":
            flags.append(f"TRIP:{trip}")
        if s.get("mismatch"):
            flags.append("MISMATCH")
        if s.get("trimmed"):
            flags.append("TRM")
        flag_str = ",".join(flags) if flags else "-"
        rows.append([ch, name, mtype, link, out_str, v_str, i_str, p_str, set_str, temp_str, confirm, flag_str])

    widths = [len(h) for h in headers]
    for row in rows:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], len(cell))

    def _fmt_row(vals: list[str]) -> str:
        return "  ".join(vals[i].ljust(widths[i]) for i in range(len(vals)))

    lines = [
        _fmt_row(headers),
        "  ".join("-" * w for w in widths),
    ]
    lines.extend(_fmt_row(r) for r in rows)
    return "\n".join(lines)


def format_info(info_resp: dict[str, Any]) -> str:
    caps = ", ".join(str(c) for c in info_resp.get("capabilities", []))
    lines = [
        f"OpenMDP Firmware : {info_resp.get('fw', '?')}",
        f"UID              : {info_resp.get('uid', '?')}",
        f"RF Link Ready    : {'yes' if info_resp.get('rf_ok') else 'no'}",
        f"Capabilities     : {caps}",
        "Slots:",
    ]
    for s in info_resp.get("slots", []):
        paired = "paired" if s.get("paired") else "empty"
        online = "online" if s.get("online") else "offline"
        lines.append(f"  CH{s.get('ch')}: {s.get('type', '---'):<5s} ({paired}, {online})")
    return "\n".join(lines)


def _add_common_flags(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--port",
        default=argparse.SUPPRESS,
        help="Serial device (/dev/ttyACM0) or TCP endpoint (tcp://127.0.0.1:9001). "
        "Defaults to $OPENMDP_PORT or USB auto-discovery.",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=argparse.SUPPRESS,
        help="Command/response timeout in seconds (default: 3.0)",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        default=argparse.SUPPRESS,
        help="Output raw JSON response",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="openmdp",
        description="Control and monitor an OpenMDP M01 bench power supply / load controller.",
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Serial device (/dev/ttyACM0) or TCP endpoint (tcp://127.0.0.1:9001). "
        "Defaults to $OPENMDP_PORT or USB auto-discovery.",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=3.0,
        help="Command/response timeout in seconds (default: 3.0)",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        default=False,
        help="Output raw JSON response",
    )

    sub = parser.add_subparsers(dest="subcommand", required=True)

    # info
    p_info = sub.add_parser("info", help="Show firmware info, capabilities, and paired slots")
    _add_common_flags(p_info)

    # status
    p_status = sub.add_parser("status", help="Show live telemetry for all channels or one channel")
    p_status.add_argument("ch", nargs="?", type=int, help="Optional channel number (1..6)")
    _add_common_flags(p_status)

    # set (PSU / generic channel)
    p_set = sub.add_parser("set", help="Set channel voltage, current, and/or output state")
    p_set.add_argument("ch", type=int, help="Channel number (1..6)")
    p_set.add_argument("--v", dest="voltage_v", type=float, default=None, help="Voltage setpoint in Volts")
    p_set.add_argument("--i", dest="current_a", type=float, default=None, help="Current limit/setpoint in Amps")
    on_grp = p_set.add_mutually_exclusive_group()
    on_grp.add_argument("--on", dest="output_on", action="store_const", const=True, default=None, help="Turn output ON")
    on_grp.add_argument("--off", dest="output_on", action="store_const", const=False, help="Turn output OFF")
    p_set.add_argument("--wait", action="store_true", help="Wait for RF confirmation settlement")
    _add_common_flags(p_set)

    # load (L1060 electronic load)
    p_load = sub.add_parser("load", help="Configure L1060 electronic load channel")
    p_load.add_argument("ch", type=int, help="Channel number (1..6)")
    p_load.add_argument("--mode", choices=["CC", "CV", "CR", "CP", "cc", "cv", "cr", "cp"], default=None, help="Load mode")
    p_load.add_argument("--v", dest="voltage_v", type=float, default=None, help="CV voltage setpoint in Volts")
    p_load.add_argument("--i", dest="current_a", type=float, default=None, help="CC current setpoint in Amps")
    p_load.add_argument("--r", dest="resistance_ohm", type=float, default=None, help="CR resistance setpoint in Ohms")
    p_load.add_argument("--p", dest="power_w", type=float, default=None, help="CP power setpoint in Watts")
    load_on_grp = p_load.add_mutually_exclusive_group()
    load_on_grp.add_argument("--on", dest="output_on", action="store_const", const=True, default=None, help="Turn load input ON")
    load_on_grp.add_argument("--off", dest="output_on", action="store_const", const=False, help="Turn load input OFF")
    p_load.add_argument("--wait", action="store_true", help="Wait for RF confirmation settlement")
    _add_common_flags(p_load)

    # off (all_off)
    p_off = sub.add_parser("off", help="Emergency/bench-wide ALL OFF across all paired channels")
    p_off.add_argument("--wait", action="store_true", help="Wait until all channels confirm OFF")
    _add_common_flags(p_off)

    # limits
    p_lim = sub.add_parser(
        "limits",
        help="Tighten (lower) per-channel software upper limits over USB (raising/clearing requires front panel)",
    )
    p_lim.add_argument("ch", type=int, help="Channel number (1..6)")
    p_lim.add_argument("--max-v", dest="max_v", type=float, default=None, help="Max voltage in Volts (lower only over USB)")
    p_lim.add_argument("--max-i", dest="max_i", type=float, default=None, help="Max current in Amps (lower only over USB)")
    p_lim.add_argument("--max-w", dest="max_w", type=float, default=None, help="Max power in Watts (lower only over USB)")
    _add_common_flags(p_lim)

    # cal-trim
    p_cal = sub.add_parser("cal-trim", help="Set per-channel software calibration trim")
    p_cal.add_argument("ch", type=int, help="Channel number (1..6)")
    p_cal.add_argument("--v-off-mv", type=int, default=None, help="Voltage offset in mV (int16)")
    p_cal.add_argument("--v-gain-ppm", type=int, default=None, help="Voltage gain trim in ppm")
    p_cal.add_argument("--i-off-ma", type=int, default=None, help="Current offset in mA (int16)")
    p_cal.add_argument("--i-gain-ppm", type=int, default=None, help="Current gain trim in ppm")
    _add_common_flags(p_cal)

    # rename
    p_ren = sub.add_parser("rename", help="Assign a custom label (up to 8 chars) to a channel")
    p_ren.add_argument("ch", type=int, help="Channel number (1..6)")
    p_ren.add_argument("name", help="Channel label (max 8 characters)")
    _add_common_flags(p_ren)

    # swap
    p_swap = sub.add_parser(
        "swap",
        help="Swap two existing channel slots in RAM (all outputs must be OFF; run 'openmdp save' to persist)",
    )
    p_swap.add_argument("ch_a", type=int, help="First channel number (1..6)")
    p_swap.add_argument("ch_b", type=int, help="Second channel number (1..6)")
    _add_common_flags(p_swap)

    # preset list|save|load
    p_preset = sub.add_parser("preset", help="Manage bench presets (slots 0..3)")
    _add_common_flags(p_preset)
    preset_sub = p_preset.add_subparsers(dest="preset_action", required=True)

    p_pl = preset_sub.add_parser("list", help="List all 4 presets")
    _add_common_flags(p_pl)

    p_ps = preset_sub.add_parser("save", help="Save current paired setpoints to a preset slot")
    p_ps.add_argument("slot", type=int, help="Preset slot (0..3)")
    p_ps.add_argument("--name", default=None, help="Optional preset name (max 8 characters)")
    _add_common_flags(p_ps)

    p_pload = preset_sub.add_parser("load", help="Recall preset setpoints safely (outputs remain OFF)")
    p_pload.add_argument("slot", type=int, help="Preset slot (0..3)")
    p_pload.add_argument("--wait", action="store_true", help="Wait for RF confirmation settlement")
    _add_common_flags(p_pload)

    # group
    p_grp = sub.add_parser("group", help="Query/configure linked channel group or issue group actions")
    p_grp.add_argument("--mask", type=int, default=None, help="Channel bitmask (0..63, bit0=CH1)")
    p_grp.add_argument("--common-on", dest="common_on", action="store_const", const=True, default=None, help="Enable common ON/OFF linking")
    p_grp.add_argument("--no-common-on", dest="common_on", action="store_const", const=False, help="Disable common ON/OFF linking")
    p_grp.add_argument("--track-v", dest="track_v", action="store_const", const=True, default=None, help="Enable voltage tracking across group")
    p_grp.add_argument("--no-track-v", dest="track_v", action="store_const", const=False, help="Disable voltage tracking across group")
    grp_act = p_grp.add_mutually_exclusive_group()
    grp_act.add_argument("--on", dest="group_on", action="store_const", const=True, default=None, help="Turn linked group outputs ON")
    grp_act.add_argument("--off", dest="group_on", action="store_const", const=False, help="Turn linked group outputs OFF")
    p_grp.add_argument("--v", dest="group_v", type=float, default=None, help="Set tracked group voltage in Volts")
    p_grp.add_argument("--wait", action="store_true", help="Wait for RF confirmation settlement")
    _add_common_flags(p_grp)

    # save
    p_save = sub.add_parser("save", help="Persist limits, cal trims, names, presets, and groups to flash")
    _add_common_flags(p_save)

    # seq (List / Sequence Mode)
    p_seq = sub.add_parser("seq", help="Program and control List / Sequence Mode tables")
    _add_common_flags(p_seq)
    seq_sub = p_seq.add_subparsers(dest="seq_action", required=True)

    p_seq_load = seq_sub.add_parser("load", help="Load a timed step table onto a channel")
    p_seq_load.add_argument("ch", type=int, help="Channel number (1..6)")
    seq_src = p_seq_load.add_mutually_exclusive_group(required=True)
    seq_src.add_argument("--steps", default=None, help='Compact step list: "V:I:DWELL_S[:on|off],..."')
    seq_src.add_argument("--file", default=None, help="JSON or CSV sequence table file path")
    p_seq_load.add_argument("--repeat", type=int, default=None, help="Loop count (0 = infinite, default: 1)")
    p_seq_load.add_argument("--start", action="store_true", help="Start sequence immediately after loading")
    p_seq_load.add_argument("--wait", action="store_true", help="Wait for sequence completion (implies --start)")
    _add_common_flags(p_seq_load)

    p_seq_start = seq_sub.add_parser("start", help="Start loaded sequence on a channel")
    p_seq_start.add_argument("ch", type=int, help="Channel number (1..6)")
    p_seq_start.add_argument("--wait", action="store_true", help="Wait for sequence completion")
    _add_common_flags(p_seq_start)

    p_seq_pause = seq_sub.add_parser("pause", help="Pause a running sequence (forces output OFF)")
    p_seq_pause.add_argument("ch", type=int, help="Channel number (1..6)")
    _add_common_flags(p_seq_pause)

    p_seq_resume = seq_sub.add_parser("resume", help="Resume a paused sequence")
    p_seq_resume.add_argument("ch", type=int, help="Channel number (1..6)")
    _add_common_flags(p_seq_resume)

    p_seq_stop = seq_sub.add_parser("stop", help="Stop/abort sequence on one channel or all channels")
    p_seq_stop.add_argument("ch", nargs="?", type=int, default=None, help="Optional channel (1..6); omit to stop all")
    _add_common_flags(p_seq_stop)

    p_seq_clear = seq_sub.add_parser("clear", help="Clear loaded step table on a channel")
    p_seq_clear.add_argument("ch", type=int, help="Channel number (1..6)")
    _add_common_flags(p_seq_clear)

    p_seq_status = seq_sub.add_parser("status", help="Show sequence execution status")
    p_seq_status.add_argument("ch", nargs="?", type=int, default=None, help="Optional channel number (1..6)")
    _add_common_flags(p_seq_status)

    p_seq_steps = seq_sub.add_parser("steps", help="Show loaded step table for a channel")
    p_seq_steps.add_argument("ch", type=int, help="Channel number (1..6)")
    _add_common_flags(p_seq_steps)

    # scpi
    p_scpi = sub.add_parser("scpi", help="Send a raw SCPI command and print reply if any")
    p_scpi.add_argument("command", help='SCPI command string, e.g. "*IDN?"')
    _add_common_flags(p_scpi)

    # sweep
    p_sweep = sub.add_parser(
        "sweep",
        help="Run a safe voltage/current/resistance/power sweep (single-channel or coupled PSU+load)",
    )
    p_sweep.add_argument("ch", type=int, help="Primary channel to sweep (1..6)")
    p_sweep.add_argument(
        "--param",
        choices=["voltage", "current", "resistance", "power"],
        required=True,
        help="Parameter to sweep on primary channel",
    )
    p_sweep.add_argument("--start", type=float, required=True, help="Sweep start value")
    p_sweep.add_argument("--stop", type=float, required=True, help="Sweep stop value")
    p_sweep.add_argument("--steps", type=int, default=5, help="Number of sweep points (default: 5)")
    p_sweep.add_argument("--v", dest="fixed_voltage_v", type=float, default=None, help="Fixed voltage (V) on primary PSU")
    p_sweep.add_argument("--i", dest="fixed_current_a", type=float, default=None, help="Fixed current limit (A) on primary PSU")
    p_sweep.add_argument("--mode", dest="load_mode", choices=["CC", "CV", "CR", "CP", "cc", "cv", "cr", "cp"], default=None, help="Explicit L1060 mode")
    p_sweep.add_argument("--companion-ch", type=int, default=None, help="Optional coupled PSU or L1060 channel (1..6)")
    p_sweep.add_argument("--companion-v", type=float, default=None, help="Companion fixed voltage (V)")
    p_sweep.add_argument("--companion-i", type=float, default=None, help="Companion fixed current (A)")
    p_sweep.add_argument("--companion-mode", choices=["CC", "CV", "CR", "CP", "cc", "cv", "cr", "cp"], default=None, help="Companion L1060 mode")
    p_sweep.add_argument("--companion-r", type=float, default=None, help="Companion L1060 resistance (Ohm)")
    p_sweep.add_argument("--companion-p", type=float, default=None, help="Companion L1060 power (W)")
    p_sweep.add_argument("--settle", type=float, default=0.10, help="Settling delay per step in seconds (default: 0.10)")
    p_sweep.add_argument("--dwell", type=float, default=0.0, help="Measurement dwell window per step in seconds (default: 0.0)")
    p_sweep.add_argument("--samples", type=int, default=1, help="Telemetry samples averaged per step (default: 1)")
    p_sweep.add_argument("--max-v", type=float, default=None, help="Soft max voltage guard (V)")
    p_sweep.add_argument("--max-i", type=float, default=None, help="Soft max current guard (A)")
    p_sweep.add_argument("--max-w", type=float, default=None, help="Soft max power guard (W)")
    p_sweep.add_argument("--max-temp", type=float, default=75.0, help="Thermal abort threshold in C (default: 75.0)")
    p_sweep.add_argument("--min-v", type=float, default=None, help="Under-voltage abort cutoff (V)")
    p_sweep.add_argument("--apply-limits", action="store_true", help="Push soft limits to firmware before enabling outputs")
    p_sweep.add_argument("--watchdog-ms", type=int, default=0, help="Arm host watchdog during sweep (ms)")
    p_sweep.add_argument("--dry-run", action="store_true", help="Validate pre-flight checks without enabling outputs")
    p_sweep.add_argument("--csv", dest="csv_path", default=None, help="Export sweep points to CSV file")
    p_sweep.add_argument("--json-out", dest="json_path", default=None, help="Export full sweep result to JSON file")
    _add_common_flags(p_sweep)

    return parser


def _print_json(data: Any) -> None:
    print(json.dumps(data, indent=2))


def run_cli(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)
    as_json = bool(getattr(args, "json", False))
    timeout = float(getattr(args, "timeout", 3.0))

    try:
        with OpenMdpClient(args.port, timeout_s=timeout) as client:
            cmd = args.subcommand

            if cmd == "info":
                resp = client.info()
                if as_json:
                    _print_json(resp)
                else:
                    print(format_info(resp))
                return 0

            if cmd == "status":
                resp = client.status(ch=args.ch)
                if as_json:
                    _print_json(resp)
                else:
                    print(format_status_table(resp))
                return 0

            if cmd == "set":
                resp = client.set_psu(
                    args.ch,
                    voltage_v=args.voltage_v,
                    current_a=args.current_a,
                    output_on=args.output_on,
                    wait=args.wait,
                    timeout_s=timeout,
                )
                if as_json:
                    _print_json(resp)
                elif args.wait:
                    print(format_status_table(resp))
                else:
                    print(f"CH{args.ch}: queued")
                return 0

            if cmd == "load":
                resp = client.set_load(
                    args.ch,
                    mode=args.mode,
                    voltage_v=args.voltage_v,
                    current_a=args.current_a,
                    resistance_ohm=args.resistance_ohm,
                    power_w=args.power_w,
                    output_on=args.output_on,
                    wait=args.wait,
                    timeout_s=timeout,
                )
                if as_json:
                    _print_json(resp)
                elif args.wait:
                    print(format_status_table(resp))
                else:
                    print(f"CH{args.ch}: queued")
                return 0

            if cmd == "off":
                resp = client.all_off(wait=args.wait, timeout_s=timeout)
                if as_json:
                    _print_json(resp)
                elif args.wait:
                    print(format_status_table(resp))
                else:
                    print("ALL OFF queued")
                return 0

            if cmd == "limits":
                resp = client.set_limits_units(
                    args.ch,
                    max_voltage_v=args.max_v,
                    max_current_a=args.max_i,
                    max_power_w=args.max_w,
                )
                if as_json:
                    _print_json(resp)
                else:
                    print(f"CH{args.ch}: limits updated")
                return 0

            if cmd == "cal-trim":
                resp = client.set_cal_trim(
                    args.ch,
                    v_off_mv=args.v_off_mv,
                    v_gain_ppm=args.v_gain_ppm,
                    i_off_ma=args.i_off_ma,
                    i_gain_ppm=args.i_gain_ppm,
                )
                if as_json:
                    _print_json(resp)
                else:
                    print(f"CH{args.ch}: cal_trim updated")
                return 0

            if cmd == "rename":
                resp = client.rename(args.ch, args.name)
                if as_json:
                    _print_json(resp)
                else:
                    print(f"CH{args.ch}: renamed to '{args.name}'")
                return 0

            if cmd == "swap":
                resp = client.swap_slots(args.ch_a, args.ch_b)
                if as_json:
                    _print_json(resp)
                else:
                    print(
                        f"Swapped CH{args.ch_a} <-> CH{args.ch_b} in RAM "
                        "(run 'openmdp save' to persist to flash)"
                    )
                return 0

            if cmd == "preset":
                action = args.preset_action
                if action == "list":
                    resp = client.list_presets()
                    if as_json:
                        _print_json(resp)
                    else:
                        for p in resp.get("presets", []):
                            state = "valid" if p.get("valid") else "empty"
                            print(f"Preset {p.get('slot')}: {p.get('name') or '-':<8s} ({state})")
                    return 0
                if action == "save":
                    resp = client.save_preset(args.slot, name=args.name)
                    if as_json:
                        _print_json(resp)
                    else:
                        print(f"Preset {args.slot}: saved")
                    return 0
                if action == "load":
                    resp = client.load_preset(args.slot, wait=args.wait, timeout_s=timeout)
                    if as_json:
                        _print_json(resp)
                    elif args.wait:
                        print(format_status_table(resp))
                    else:
                        print(f"Preset {args.slot}: loaded (outputs OFF)")
                    return 0

            if cmd == "group":
                has_cfg = (
                    args.mask is not None
                    or args.common_on is not None
                    or args.track_v is not None
                )
                has_action = args.group_on is not None or args.group_v is not None

                resp: dict[str, Any]
                if has_cfg or not has_action:
                    resp = client.group(
                        mask=args.mask,
                        common_on=args.common_on,
                        track_v=args.track_v,
                    )
                if has_action:
                    v_mv = _to_milli(args.group_v, "v") if args.group_v is not None else None
                    resp = client.group_set(
                        on=args.group_on,
                        v_mv=v_mv,
                        wait=args.wait,
                        timeout_s=timeout,
                    )
                if as_json:
                    _print_json(resp)
                elif has_action and args.wait:
                    print(format_status_table(resp))
                else:
                    _print_json(resp)
                return 0

            if cmd == "save":
                resp = client.save_config()
                if as_json:
                    _print_json(resp)
                else:
                    print("Configuration saved to flash")
                return 0

            if cmd == "seq":
                ctrl = SequenceController(client)
                action = args.seq_action
                if action == "load":
                    if args.file is not None:
                        table = SequenceTable.load_file(args.file, repeat=args.repeat)
                    else:
                        steps = parse_steps_spec(args.steps)
                        table = SequenceTable(
                            steps=tuple(steps),
                            repeat=1 if args.repeat is None else args.repeat,
                        )
                    resp = ctrl.load(args.ch, table)
                    if args.start or args.wait:
                        resp = ctrl.start(args.ch)
                    if args.wait:
                        resp = ctrl.wait_complete(args.ch, timeout_s=max(timeout, 30.0))
                    if as_json:
                        _print_json(resp)
                    elif args.wait:
                        print(format_sequence_status(resp))
                    else:
                        print(f"CH{args.ch}: sequence loaded ({len(table.steps)} steps, repeat={table.repeat})")
                    return 0
                if action == "start":
                    resp = ctrl.start(args.ch)
                    if args.wait:
                        resp = ctrl.wait_complete(args.ch, timeout_s=max(timeout, 30.0))
                    if as_json:
                        _print_json(resp)
                    elif args.wait:
                        print(format_sequence_status(resp))
                    else:
                        print(f"CH{args.ch}: sequence {resp.get('state', 'RUNNING')}")
                    return 0
                if action == "pause":
                    resp = ctrl.pause(args.ch)
                    if as_json:
                        _print_json(resp)
                    else:
                        print(f"CH{args.ch}: sequence {resp.get('state', 'PAUSED')}")
                    return 0
                if action == "resume":
                    resp = ctrl.resume(args.ch)
                    if as_json:
                        _print_json(resp)
                    else:
                        print(f"CH{args.ch}: sequence {resp.get('state', 'RUNNING')}")
                    return 0
                if action == "stop":
                    resp = ctrl.stop(args.ch)
                    if as_json:
                        _print_json(resp)
                    else:
                        target = f"CH{args.ch}" if args.ch is not None else "ALL"
                        print(f"{target}: sequence {resp.get('state', 'ABORTED')}")
                    return 0
                if action == "clear":
                    resp = ctrl.clear(args.ch)
                    if as_json:
                        _print_json(resp)
                    else:
                        print(f"CH{args.ch}: sequence cleared")
                    return 0
                if action == "status":
                    resp = ctrl.status(args.ch)
                    if as_json:
                        _print_json(resp)
                    else:
                        print(format_sequence_status(resp))
                    return 0
                if action == "steps":
                    resp = ctrl.get_steps(args.ch)
                    _print_json(resp)
                    return 0

            if cmd == "scpi":
                reply = client.scpi(args.command)
                if as_json:
                    _print_json({"command": args.command, "reply": reply})
                elif reply is not None:
                    print(reply)
                return 0

            if cmd == "sweep":
                cfg = SweepConfig(
                    ch=args.ch,
                    param=args.param,
                    start=args.start,
                    stop=args.stop,
                    steps=args.steps,
                    fixed_voltage_v=args.fixed_voltage_v,
                    fixed_current_a=args.fixed_current_a,
                    load_mode=args.load_mode,
                    companion_ch=args.companion_ch,
                    companion_voltage_v=args.companion_v,
                    companion_current_a=args.companion_i,
                    companion_mode=args.companion_mode,
                    companion_resistance_ohm=args.companion_r,
                    companion_power_w=args.companion_p,
                    settle_s=args.settle,
                    dwell_s=args.dwell,
                    samples_per_step=args.samples,
                    confirm_timeout_s=timeout,
                    max_voltage_v=args.max_v,
                    max_current_a=args.max_i,
                    max_power_w=args.max_w,
                    max_temp_c=args.max_temp,
                    min_voltage_v=args.min_v,
                    apply_soft_limits=args.apply_limits,
                    watchdog_ms=args.watchdog_ms,
                    dry_run=args.dry_run,
                )
                result = run_sweep(client, cfg)
                if args.csv_path:
                    export_sweep_csv(result, args.csv_path)
                if args.json_path:
                    export_sweep_json(result, args.json_path)
                if as_json:
                    _print_json(result.to_dict())
                else:
                    print(format_sweep_table(result))
                if not result.dry_run and not result.outputs_confirmed_off:
                    print(
                        "error: sweep exited without confirming outputs OFF — CHECK BENCH",
                        file=sys.stderr,
                    )
                    return 2
                return 1 if result.aborted else 0

            parser.error(f"Unknown subcommand: {cmd}")
            return 2

    except (OpenMdpError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


def main() -> None:
    raise SystemExit(run_cli())


if __name__ == "__main__":
    main()
