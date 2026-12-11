# SPDX-License-Identifier: MIT
"""Unit and simulator E2E tests for `openmdp_host.sweep`, CLI `sweep`, and MCP `run_sweep`."""

from __future__ import annotations

import contextlib
import csv
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

HOST_DIR = Path(__file__).resolve().parents[1]
SRC_DIR = HOST_DIR / "src"
TESTS_DIR = Path(__file__).resolve().parent

for p in (SRC_DIR, TESTS_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from openmdp_host.cli import build_parser, run_cli  # noqa: E402
from openmdp_host.sweep import (  # noqa: E402
    SweepConfig,
    SweepValidationError,
    build_sweep_points,
    export_sweep_csv,
    export_sweep_json,
    format_sweep_table,
    run_sweep,
    validate_sweep_config,
)
from openmdp_host.transport import OpenMdpClient  # noqa: E402
from test_host_e2e import McpStdioSession, SimProcess  # noqa: E402


class TestSweepUnit(unittest.TestCase):
    """Offline validation and point-generation unit tests."""

    def test_build_sweep_points_ascending_descending_single_and_explicit(self) -> None:
        self.assertEqual(
            build_sweep_points(SweepConfig(ch=3, param="voltage", start=1.0, stop=5.0, steps=5)),
            [1.0, 2.0, 3.0, 4.0, 5.0],
        )
        self.assertEqual(
            build_sweep_points(SweepConfig(ch=3, param="voltage", start=5.0, stop=1.0, steps=3)),
            [5.0, 3.0, 1.0],
        )
        self.assertEqual(
            build_sweep_points(SweepConfig(ch=3, param="voltage", start=3.3, stop=3.3, steps=1)),
            [3.3],
        )
        self.assertEqual(
            build_sweep_points(SweepConfig(ch=4, param="current", points=(0.1, 0.25, 0.5, 1.0))),
            [0.1, 0.25, 0.5, 1.0],
        )

    def test_validation_rejects_unsafe_or_invalid_configs(self) -> None:
        with self.assertRaises(SweepValidationError):
            validate_sweep_config(SweepConfig(ch=0, param="voltage", start=1.0, stop=2.0, steps=2))
        with self.assertRaises(SweepValidationError):
            validate_sweep_config(SweepConfig(ch=3, param="frequency", start=1.0, stop=2.0, steps=2))
        with self.assertRaises(SweepValidationError):
            validate_sweep_config(
                SweepConfig(ch=3, param="voltage", start=1.0, stop=2.0, steps=2, companion_ch=3)
            )
        with self.assertRaises(SweepValidationError):
            validate_sweep_config(SweepConfig(ch=3, param="voltage", start=-1.0, stop=2.0, steps=2))
        with self.assertRaises(SweepValidationError):
            validate_sweep_config(
                SweepConfig(ch=3, param="voltage", start=1.0, stop=12.0, steps=5, max_voltage_v=10.0)
            )
        with self.assertRaises(SweepValidationError):
            validate_sweep_config(
                SweepConfig(
                    ch=4,
                    param="current",
                    start=0.1,
                    stop=2.0,
                    steps=5,
                    companion_ch=3,
                    companion_voltage_v=15.0,
                    max_voltage_v=12.0,
                )
            )
        with self.assertRaises(SweepValidationError):
            validate_sweep_config(
                SweepConfig(ch=3, param="voltage", start=1.0, stop=5.0, steps=500, max_steps=200)
            )

    def test_cli_parser_sweep_arguments(self) -> None:
        p = build_parser()
        a = p.parse_args(
            [
                "--port",
                "tcp://127.0.0.1:9001",
                "sweep",
                "4",
                "--param",
                "current",
                "--start",
                "0.1",
                "--stop",
                "1.0",
                "--steps",
                "4",
                "--companion-ch",
                "3",
                "--companion-v",
                "5.0",
                "--companion-i",
                "2.0",
                "--max-v",
                "6.0",
                "--max-i",
                "1.5",
                "--max-w",
                "10.0",
                "--apply-limits",
                "--dry-run",
                "--csv",
                "/tmp/out.csv",
            ]
        )
        self.assertEqual(a.subcommand, "sweep")
        self.assertEqual(a.ch, 4)
        self.assertEqual(a.param, "current")
        self.assertEqual(a.steps, 4)
        self.assertEqual(a.companion_ch, 3)
        self.assertEqual(a.companion_v, 5.0)
        self.assertTrue(a.apply_limits)
        self.assertTrue(a.dry_run)
        self.assertEqual(a.csv_path, "/tmp/out.csv")

    def test_cli_sweep_returns_nonzero_when_outputs_not_confirmed_off(self) -> None:
        from unittest.mock import patch
        from openmdp_host.sweep import SweepResult

        fake_cfg = SweepConfig(ch=3, param="voltage", start=1.0, stop=2.0, steps=2)
        fake_result = SweepResult(
            config=fake_cfg,
            planned_points=[1.0, 2.0],
            started_at=0.0,
            duration_s=0.1,
            points=[],
            aborted=False,
            abort_reason=None,
            dry_run=False,
            channel_type="P906",
            outputs_confirmed_off=False,
        )

        class _DummyClient:
            def __init__(self, *args: object, **kwargs: object) -> None:
                pass

            def __enter__(self) -> _DummyClient:
                return self

            def __exit__(self, *args: object) -> None:
                return None

        out_buf = io.StringIO()
        err_buf = io.StringIO()
        with (
            patch("openmdp_host.cli.OpenMdpClient", _DummyClient),
            patch("openmdp_host.cli.run_sweep", return_value=fake_result),
            contextlib.redirect_stdout(out_buf),
            contextlib.redirect_stderr(err_buf),
        ):
            rc = run_cli(
                ["--port", "tcp://127.0.0.1:1", "sweep", "3", "--param", "voltage", "--start", "1", "--stop", "2", "--steps", "2"]
            )
        self.assertEqual(rc, 2)
        self.assertIn("CHECK BENCH", err_buf.getvalue())


class TestSweepSimE2E(unittest.TestCase):
    """End-to-end sweep tests against headless `build-sim/openmdp_sim --tcp`."""

    def test_psu_voltage_sweep_limits_and_export(self) -> None:
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                cfg = SweepConfig(
                    ch=3,
                    param="voltage",
                    start=2.0,
                    stop=6.0,
                    steps=3,
                    fixed_current_a=1.5,
                    settle_s=0.02,
                    samples_per_step=2,
                    max_voltage_v=8.0,
                    max_current_a=2.0,
                    apply_soft_limits=True,
                )
                result = run_sweep(client, cfg)
                self.assertFalse(result.aborted, f"Unexpected abort: {result.abort_reason}")
                self.assertTrue(result.outputs_confirmed_off)
                self.assertEqual(result.channel_type, "P906")
                self.assertEqual(result.completed_steps, 3)
                self.assertEqual([p.target for p in result.points], [2.0, 4.0, 6.0])
                for pt in result.points:
                    self.assertTrue(pt.reading.on)
                    self.assertEqual(pt.reading.confirm, "CONFIRMED")
                    self.assertAlmostEqual(pt.reading.voltage_v, pt.target, delta=0.15)

                # Output must be OFF after sweep exit, and soft limit pushed to firmware.
                ch3 = client.get_channel(3)
                self.assertFalse(ch3["on"])
                self.assertEqual(ch3["lim_mv"], 8000)

                # Verify CSV & JSON export round-trip cleanly.
                with tempfile.TemporaryDirectory() as tmp:
                    csv_path = export_sweep_csv(result, Path(tmp) / "psu.csv")
                    json_path = export_sweep_json(result, Path(tmp) / "psu.json")

                    with csv_path.open("r", encoding="utf-8", newline="") as f:
                        rows = list(csv.DictReader(f))
                    self.assertEqual(len(rows), 3)
                    self.assertEqual(rows[0]["param"], "voltage")
                    self.assertEqual(float(rows[2]["target"]), 6.0)

                    parsed = json.loads(json_path.read_text(encoding="utf-8"))
                    self.assertEqual(parsed["completed_steps"], 3)
                    self.assertTrue(parsed["outputs_confirmed_off"])
                    self.assertEqual(parsed["summary"]["total_steps"], 3)

                table = format_sweep_table(result)
                self.assertIn("Sweep CH3 (P906)", table)
                self.assertIn("Outputs confirmed OFF: yes", table)

    def test_coupled_loaded_sweep_psu_plus_l1060(self) -> None:
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                # Sweep L1060 (CH4) in CC mode while holding P906 (CH3) at 5.0V / 2.0A.
                # Note: MockRadioSim simulates ~12V at L1060 terminals independently of CH3,
                # so max_voltage_v=15.0 allows the simulated 12V load bus while still guarding OV.
                cfg = SweepConfig(
                    ch=4,
                    param="current",
                    start=0.2,
                    stop=0.8,
                    steps=4,
                    companion_ch=3,
                    companion_voltage_v=5.0,
                    companion_current_a=2.0,
                    settle_s=0.02,
                    samples_per_step=1,
                    max_voltage_v=15.0,
                    max_current_a=2.5,
                    max_power_w=15.0,
                    watchdog_ms=3000,
                )
                result = run_sweep(client, cfg)
                self.assertFalse(result.aborted, f"Unexpected abort: {result.abort_reason}")
                self.assertTrue(result.outputs_confirmed_off)
                self.assertEqual(result.channel_type, "L1060")
                self.assertEqual(result.companion_type, "P906")
                self.assertEqual(result.completed_steps, 4)

                for pt in result.points:
                    self.assertEqual(pt.reading.mode, "CC")
                    self.assertTrue(pt.reading.on)
                    self.assertIsNotNone(pt.companion)
                    assert pt.companion is not None
                    self.assertEqual(pt.companion.ch, 3)
                    self.assertTrue(pt.companion.on)
                    self.assertIsNotNone(pt.v_drop_v)

                # Both load and PSU must be confirmed OFF after sweep.
                self.assertFalse(client.get_channel(4)["on"])
                self.assertFalse(client.get_channel(3)["on"])

                with tempfile.TemporaryDirectory() as tmp:
                    csv_path = export_sweep_csv(result, Path(tmp) / "loaded.csv")
                    with csv_path.open("r", encoding="utf-8", newline="") as f:
                        rows = list(csv.DictReader(f))
                    self.assertEqual(len(rows), 4)
                    self.assertIn("companion_v_v", rows[0])
                    self.assertIn("v_drop_v", rows[0])
                    self.assertEqual(rows[0]["companion_ch"], "3")

    def test_dry_run_module_type_check_and_runtime_abort_guard(self) -> None:
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                # Dry-run validates without turning outputs ON.
                dry = run_sweep(
                    client,
                    SweepConfig(
                        ch=4,
                        param="resistance",
                        start=10.0,
                        stop=20.0,
                        steps=3,
                        dry_run=True,
                    ),
                )
                self.assertTrue(dry.dry_run)
                self.assertEqual(dry.completed_steps, 0)
                self.assertEqual(dry.planned_points, [10.0, 15.0, 20.0])
                self.assertFalse(client.get_channel(4)["on"])

                # Invalid param for module type rejected before touching outputs.
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(ch=3, param="resistance", start=10.0, stop=20.0, steps=3),
                    )
                self.assertFalse(client.get_channel(3)["on"])

                # Runtime thermal guard trips cleanly and leaves output OFF.
                aborted = run_sweep(
                    client,
                    SweepConfig(
                        ch=3,
                        param="voltage",
                        start=2.0,
                        stop=6.0,
                        steps=5,
                        fixed_current_a=1.0,
                        settle_s=0.01,
                        max_temp_c=1.0,  # Guaranteed below simulated ambient temp (~25-35C)
                    ),
                )
                self.assertTrue(aborted.aborted)
                self.assertIsNotNone(aborted.abort_reason)
                assert aborted.abort_reason is not None
                self.assertIn("over-temperature", aborted.abort_reason.lower())
                self.assertEqual(aborted.completed_steps, 1)
                self.assertTrue(aborted.outputs_confirmed_off)
                self.assertFalse(client.get_channel(3)["on"])

    def test_companion_firmware_limits_and_exception_teardown(self) -> None:
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                client.all_off(wait=True)
                # Set tight firmware limit on companion CH3 (P906) and verify pre-flight rejects it.
                client.set_limits_units(3, max_voltage_v=4.0)
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=4,
                            param="current",
                            start=0.1,
                            stop=0.3,
                            steps=2,
                            companion_ch=3,
                            companion_voltage_v=5.0,
                            companion_current_a=1.0,
                        ),
                    )
                self.assertFalse(client.get_channel(3)["on"])
                self.assertFalse(client.get_channel(4)["on"])

                # Uncaught callback exception MUST still tear down outputs even if turn_off_on_exit=False.
                def _boom(_pt: object) -> None:
                    raise RuntimeError("callback boom")

                with self.assertRaises(RuntimeError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=3,
                            param="voltage",
                            start=2.0,
                            stop=4.0,
                            steps=3,
                            fixed_current_a=0.5,
                            settle_s=0.01,
                            turn_off_on_exit=False,
                        ),
                        on_point=_boom,
                    )
                self.assertFalse(client.get_channel(3)["on"])

    def test_cli_sweep_and_mcp_run_sweep(self) -> None:
        with SimProcess() as sim:
            with tempfile.TemporaryDirectory() as tmp:
                csv_out = str(Path(tmp) / "cli_sweep.csv")
                json_out = str(Path(tmp) / "cli_sweep.json")
                buf = io.StringIO()
                with contextlib.redirect_stdout(buf):
                    rc = run_cli(
                        [
                            "--port",
                            sim.endpoint,
                            "sweep",
                            "3",
                            "--param",
                            "voltage",
                            "--start",
                            "1.0",
                            "--stop",
                            "3.0",
                            "--steps",
                            "3",
                            "--i",
                            "0.5",
                            "--settle",
                            "0.01",
                            "--csv",
                            csv_out,
                            "--json-out",
                            json_out,
                            "--json",
                        ]
                    )
                self.assertEqual(rc, 0)
                data = json.loads(buf.getvalue())
                self.assertEqual(data["completed_steps"], 3)
                self.assertTrue(data["outputs_confirmed_off"])
                self.assertTrue(Path(csv_out).is_file())
                self.assertTrue(Path(json_out).is_file())

            # MCP run_sweep over stdio
            with McpStdioSession(sim.endpoint, extra_args=["--watchdog-ms", "4000"]) as mcp:
                mcp.request(
                    "initialize",
                    {
                        "protocolVersion": "2024-11-05",
                        "capabilities": {},
                        "clientInfo": {"name": "pytest-sweep", "version": "1.0"},
                    },
                )
                mcp.send_notification("notifications/initialized")

                res = mcp.call_tool(
                    "run_sweep",
                    {
                        "ch": 4,
                        "param": "resistance",
                        "start": 10.0,
                        "stop": 30.0,
                        "steps": 3,
                        "settle_s": 0.01,
                    },
                )
                self.assertFalse(res["isError"], res["content"][0]["text"])
                payload = json.loads(res["content"][0]["text"])
                self.assertFalse(payload["aborted"])
                self.assertTrue(payload["outputs_confirmed_off"])
                self.assertEqual(payload["completed_steps"], 3)
                self.assertEqual(payload["channel_type"], "L1060")

    def test_mid_sweep_external_all_off_aborts_and_never_reenables(self) -> None:
        """Regression test (Defect #2): external ALL-OFF mid-sweep must abort and NEVER re-enable."""
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                client.all_off(wait=True)
                on_true_calls: list[tuple[int, bool | None]] = []
                orig_set_psu = client.set_psu

                def _spy_set_psu(ch: int, *args: object, **kwargs: object) -> dict[str, object]:
                    on_true_calls.append((ch, kwargs.get("output_on")))  # type: ignore[arg-type]
                    return orig_set_psu(ch, *args, **kwargs)  # type: ignore[misc]

                client.set_psu = _spy_set_psu  # type: ignore[method-assign]

                def _kill_after_step_0(pt: object) -> None:
                    if getattr(pt, "step", -1) == 0:
                        client.all_off(wait=True)

                result = run_sweep(
                    client,
                    SweepConfig(
                        ch=3,
                        param="voltage",
                        start=2.0,
                        stop=8.0,
                        steps=4,
                        fixed_current_a=1.0,
                        settle_s=0.02,
                    ),
                    on_point=_kill_after_step_0,
                )

                self.assertTrue(result.aborted, "Sweep must abort when output turns OFF mid-sweep")
                self.assertIsNotNone(result.abort_reason)
                assert result.abort_reason is not None
                self.assertIn("turned off", result.abort_reason.lower())
                self.assertEqual(result.completed_steps, 1, "Must stop immediately before step 1")
                self.assertTrue(result.outputs_confirmed_off)
                # output_on=True MUST only have been sent on step 0 (never re-sent after external OFF).
                self.assertEqual(
                    [c for c in on_true_calls if c[1] is True],
                    [(3, True)],
                )
                self.assertFalse(client.get_channel(3)["on"])

    def test_mid_sweep_companion_off_aborts_and_leaves_all_off(self) -> None:
        """Regression test (Defect #2): turning OFF companion slot mid-sweep aborts without re-enabling."""
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                client.all_off(wait=True)

                def _kill_companion(pt: object) -> None:
                    if getattr(pt, "step", -1) == 0:
                        client.set_channel(3, on=False)
                        client.wait_settled(ch=3, timeout_s=2.0, expect_off=True)

                result = run_sweep(
                    client,
                    SweepConfig(
                        ch=4,
                        param="current",
                        start=0.2,
                        stop=0.8,
                        steps=4,
                        companion_ch=3,
                        companion_voltage_v=5.0,
                        companion_current_a=2.0,
                        settle_s=0.02,
                    ),
                    on_point=_kill_companion,
                )
                self.assertTrue(result.aborted)
                self.assertEqual(result.completed_steps, 1)
                self.assertTrue(result.outputs_confirmed_off)
                self.assertFalse(client.get_channel(3)["on"])
                self.assertFalse(client.get_channel(4)["on"])

    def test_apply_limits_never_raises_or_wipes_and_existing_setpoint_checked(self) -> None:
        """Regression tests: --apply-limits cannot raise/clear tighter limits, and existing PSU V is checked."""
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                client.all_off(wait=True)
                # Leave CH3 at 20V (OFF), then attempt current sweep with max_voltage_v=5.0 and no fixed_voltage_v.
                client.set_psu(3, voltage_v=20.0, current_a=1.0, output_on=False, wait=True)
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=3,
                            param="current",
                            start=0.1,
                            stop=0.5,
                            steps=3,
                            max_voltage_v=5.0,
                            apply_soft_limits=True,
                        ),
                    )
                self.assertFalse(client.get_channel(3)["on"])

                # Tighten CH3 firmware soft limit to 6.0V.
                client.set_limits_units(3, max_voltage_v=6.0)
                self.assertEqual(client.get_channel(3)["lim_mv"], 6000)

                # Sweep requesting 8.0V with max_voltage_v=10.0 and apply_soft_limits=True MUST fail pre-flight
                # and MUST NOT raise CH3's existing 6.0V limit!
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=3,
                            param="voltage",
                            start=2.0,
                            stop=8.0,
                            steps=3,
                            fixed_current_a=1.0,
                            max_voltage_v=10.0,
                            apply_soft_limits=True,
                        ),
                    )
                self.assertEqual(client.get_channel(3)["lim_mv"], 6000)
                self.assertFalse(client.get_channel(3)["on"])

                # max_voltage_v=0 with apply_soft_limits=True MUST be rejected (never clears soft limit).
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=3,
                            param="voltage",
                            start=1.0,
                            stop=3.0,
                            steps=2,
                            fixed_current_a=1.0,
                            max_voltage_v=0.0,
                            apply_soft_limits=True,
                        ),
                    )
                self.assertEqual(client.get_channel(3)["lim_mv"], 6000)

                # L1060 CR sweep implying 5V / 1Ohm = 5A > max_current_a=2.0A MUST fail pre-flight.
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=4,
                            param="resistance",
                            start=10.0,
                            stop=1.0,
                            steps=3,
                            companion_ch=3,
                            companion_voltage_v=5.0,
                            companion_current_a=2.0,
                            max_current_a=2.0,
                        ),
                    )
                self.assertFalse(client.get_channel(3)["on"])
                self.assertFalse(client.get_channel(4)["on"])

    def test_l1060_pre_flight_disables_active_load_before_mode_switch(self) -> None:
        """L1060 currently ON in CR mode must be turned OFF before switching to CC (primary & companion)."""
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                # Put CH4 (L1060) explicitly ON in CR mode first.
                client.all_off(wait=True)
                client.set_load(4, mode="CR", resistance_ohm=10.0, output_on=True, wait=True)
                ch4_before = client.get_channel(4)
                self.assertTrue(ch4_before["on"])
                self.assertEqual(ch4_before["mode"], "CR")

                # 1) Primary L1060 CC sweep must cleanly turn CH4 OFF, switch CR -> CC, and complete.
                res_primary = run_sweep(
                    client,
                    SweepConfig(
                        ch=4,
                        param="current",
                        start=0.2,
                        stop=0.6,
                        steps=3,
                        settle_s=0.01,
                    ),
                )
                self.assertFalse(res_primary.aborted, f"Unexpected abort: {res_primary.abort_reason}")
                self.assertEqual(res_primary.completed_steps, 3)
                self.assertTrue(res_primary.outputs_confirmed_off)
                self.assertTrue(all(pt.reading.mode == "CC" for pt in res_primary.points))
                self.assertFalse(client.get_channel(4)["on"])

                # 2) Companion L1060 ON in CR mode while sweeping PSU (CH3) with companion in CC mode.
                client.set_load(4, mode="CR", resistance_ohm=10.0, output_on=True, wait=True)
                self.assertEqual(client.get_channel(4)["mode"], "CR")
                res_comp = run_sweep(
                    client,
                    SweepConfig(
                        ch=3,
                        param="voltage",
                        start=3.0,
                        stop=5.0,
                        steps=2,
                        fixed_current_a=2.0,
                        companion_ch=4,
                        companion_mode="CC",
                        companion_current_a=0.4,
                        settle_s=0.01,
                    ),
                )
                self.assertFalse(res_comp.aborted, f"Unexpected abort: {res_comp.abort_reason}")
                self.assertEqual(res_comp.completed_steps, 2)
                self.assertTrue(res_comp.outputs_confirmed_off)
                for pt in res_comp.points:
                    self.assertIsNotNone(pt.companion)
                    assert pt.companion is not None
                    self.assertEqual(pt.companion.mode, "CC")
                self.assertFalse(client.get_channel(3)["on"])
                self.assertFalse(client.get_channel(4)["on"])

    def test_l1060_cv_and_companion_load_validation_and_active_watchdog(self) -> None:
        """L1060 CV max_current_a check, companion load explicit-setpoint requirement, and active-step WDT pings."""
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                client.all_off(wait=True)

                # 1) Companion L1060 with NO mode/setpoints MUST be rejected pre-flight.
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=3,
                            param="voltage",
                            start=2.0,
                            stop=4.0,
                            steps=2,
                            fixed_current_a=1.0,
                            companion_ch=4,
                        ),
                    )
                self.assertFalse(client.get_channel(3)["on"])
                self.assertFalse(client.get_channel(4)["on"])

                # 2) L1060 CV sweep with companion PSU current limit > max_current_a MUST be rejected pre-flight.
                with self.assertRaises(SweepValidationError):
                    run_sweep(
                        client,
                        SweepConfig(
                            ch=4,
                            param="voltage",
                            start=4.0,
                            stop=2.0,
                            steps=3,
                            companion_ch=3,
                            companion_voltage_v=5.0,
                            companion_current_a=3.0,
                            max_current_a=1.5,
                        ),
                    )
                self.assertFalse(client.get_channel(3)["on"])
                self.assertFalse(client.get_channel(4)["on"])

                # 3) Active sweep with watchdog_ms=450 and settle_s=0.35 succeeds via explicit
                #    chunked sweep pings (NO background keepalive thread).
                res = run_sweep(
                    client,
                    SweepConfig(
                        ch=3,
                        param="voltage",
                        start=2.0,
                        stop=4.0,
                        steps=2,
                        fixed_current_a=1.0,
                        settle_s=0.35,
                        watchdog_ms=450,
                    ),
                )
                self.assertFalse(res.aborted, f"Unexpected abort: {res.abort_reason}")
                self.assertEqual(res.completed_steps, 2)
                self.assertTrue(res.outputs_confirmed_off)
                self.assertGreaterEqual(client.watchdog_ping_count, 2)
                self.assertFalse(client.get_channel(3)["on"])


if __name__ == "__main__":
    unittest.main()
