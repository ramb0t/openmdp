# SPDX-License-Identifier: MIT
"""Unit and headless-simulator E2E tests for OpenMDP List / Sequence Mode."""

from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

HOST_DIR = Path(__file__).resolve().parents[1]
SRC_DIR = HOST_DIR / "src"
TESTS_DIR = Path(__file__).resolve().parent

for p in (str(SRC_DIR), str(TESTS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from openmdp_host.cli import build_parser, run_cli  # noqa: E402
from openmdp_host.sequence import (  # noqa: E402
    MAX_SEQUENCE_STEPS,
    SequenceController,
    SequenceStep,
    SequenceTable,
    linear_ramp,
    parse_steps_spec,
    pulse_train,
)
from openmdp_host.transport import OpenMdpClient, OpenMdpCommandError  # noqa: E402
from test_host_e2e import McpStdioSession, SimProcess  # noqa: E402


class TestSequenceUnit(unittest.TestCase):
    """Offline unit tests for sequence data models, file I/O, generators, and CLI parsing."""

    def test_step_validation_and_conversions(self) -> None:
        st = SequenceStep(voltage_v=3.3, current_a=1.25, dwell_s=0.5, output_on=True)
        self.assertEqual(st.v_mv, 3300)
        self.assertEqual(st.i_ma, 1250)
        self.assertEqual(st.dwell_ms, 500)

        with self.assertRaises(ValueError):
            SequenceStep(voltage_v=5.0, current_a=1.0, dwell_s=0.01)  # < 50 ms
        with self.assertRaises(ValueError):
            SequenceStep(voltage_v=-1.0, current_a=1.0, dwell_s=0.5)
        with self.assertRaises(ValueError):
            SequenceStep.from_dict({"volt": 5.0, "dwell_s": 0.5})  # Unknown/misspelled key
        with self.assertRaises(ValueError):
            SequenceStep.from_dict({"voltage_v": True, "dwell_s": 0.5})  # bool as number
        with self.assertRaises(ValueError):
            SequenceTable(steps=(), repeat=1)
        with self.assertRaises(ValueError):
            SequenceTable(
                steps=tuple(SequenceStep(1.0, 0.5, 0.2) for _ in range(MAX_SEQUENCE_STEPS + 1)),
                repeat=1,
            )

    def test_json_csv_round_trip_and_generators(self) -> None:
        ramp = linear_ramp(1.0, 5.0, 5, current_a=0.8, dwell_s=0.25, repeat=2)
        self.assertEqual(len(ramp.steps), 5)
        self.assertEqual(ramp.steps[0].v_mv, 1000)
        self.assertEqual(ramp.steps[-1].v_mv, 5000)

        pulses = pulse_train(5.0, 1.0, 0.2, 0.3, repeat=0)
        self.assertEqual(pulses.repeat, 0)
        self.assertTrue(pulses.steps[0].output_on)
        self.assertFalse(pulses.steps[1].output_on)

        with tempfile.TemporaryDirectory() as tmpdir:
            json_path = Path(tmpdir) / "ramp.json"
            csv_path = Path(tmpdir) / "pulses.csv"
            ramp.save_file(json_path)
            pulses.save_file(csv_path)

            loaded_json = SequenceTable.load_file(json_path)
            self.assertEqual(loaded_json, ramp)

            loaded_csv = SequenceTable.load_file(csv_path, repeat=3)
            self.assertEqual(loaded_csv.repeat, 3)
            self.assertEqual(len(loaded_csv.steps), 2)
            self.assertTrue(loaded_csv.steps[0].output_on)
            self.assertFalse(loaded_csv.steps[1].output_on)

    def test_parse_steps_spec_and_cli_parser(self) -> None:
        steps = parse_steps_spec("3.3:1.0:0.25, 5.0:1.2:0.5:on, 0:0:0.2:off")
        self.assertEqual(len(steps), 3)
        self.assertEqual((steps[0].v_mv, steps[0].i_ma, steps[0].dwell_ms, steps[0].output_on),
                         (3300, 1000, 250, True))
        self.assertFalse(steps[2].output_on)

        p = build_parser()
        a1 = p.parse_args(["seq", "load", "1", "--steps", "3.3:1:0.2,5:1:0.2", "--repeat", "2", "--wait"])
        self.assertEqual((a1.subcommand, a1.seq_action, a1.ch, a1.repeat, a1.wait),
                         ("seq", "load", 1, 2, True))
        a2 = p.parse_args(["seq", "stop"])
        self.assertEqual((a2.subcommand, a2.seq_action, a2.ch), ("seq", "stop", None))


class TestSequenceE2E(unittest.TestCase):
    """End-to-end Sequence Mode tests against headless `build-sim/openmdp_sim --tcp`."""

    def test_controller_scpi_limits_pause_resume_and_completion(self) -> None:
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                ctrl = SequenceController(client)

                # Capability advertised in info
                info = client.info()
                self.assertIn("sequence", info.get("capabilities", []))

                # Soft limit enforcement at load time (6.0V covers subsequent 3.3V/5.0V steps)
                client.set_limits_units(1, max_voltage_v=6.0)
                with self.assertRaises(OpenMdpCommandError) as ctx:
                    ctrl.load(1, [SequenceStep(8.0, 1.0, 0.2)])
                self.assertEqual(ctx.exception.code, "CLAMPED")

                # Load finite 3-step ramp and run to completion -> safe output OFF
                steps = [
                    SequenceStep(3.3, 1.0, 0.15, True),
                    SequenceStep(5.0, 1.0, 0.15, True),
                    SequenceStep(0.0, 0.0, 0.10, False),
                ]
                load_resp = ctrl.load(1, steps, repeat=1)
                self.assertTrue(load_resp["ok"])
                self.assertEqual(load_resp["count"], 3)

                table_resp = ctrl.get_steps(1)
                self.assertEqual(len(table_resp["steps"]), 3)
                self.assertEqual(table_resp["steps"][0]["v_mv"], 3300)
                self.assertFalse(table_resp["steps"][2]["on"])

                ctrl.start(1)
                done = ctrl.wait_complete(1, timeout_s=6.0)
                self.assertEqual(done["state"], "COMPLETED")
                self.assertEqual(done["reason"], "COMPLETED")

                client.wait_settled(ch=1, timeout_s=2.0)
                self.assertFalse(client.get_channel(1)["on"])

                # Infinite loop -> Pause (output OFF) -> Resume -> Stop (output OFF)
                ctrl.load(2, [SequenceStep(4.0, 0.8, 1.0, True)], repeat=0)
                ctrl.start(2)
                time.sleep(0.25)
                st_run = ctrl.status(2)
                self.assertEqual(st_run["state"], "RUNNING")

                ctrl.pause(2)
                self.assertEqual(ctrl.status(2)["state"], "PAUSED")
                client.wait_settled(ch=2, timeout_s=2.0)
                self.assertFalse(client.get_channel(2)["on"])

                ctrl.resume(2)
                self.assertEqual(ctrl.status(2)["state"], "RUNNING")

                ctrl.stop(2)
                self.assertEqual(ctrl.status(2)["state"], "ABORTED")
                with self.assertRaises(OpenMdpCommandError):
                    ctrl.wait_complete(2, timeout_s=1.0)
                client.wait_settled(ch=2, timeout_s=2.0)
                self.assertFalse(client.get_channel(2)["on"])

                # SCPI LIST:* round-trip on CH3
                client.scpi("INST:NSEL 3")
                client.scpi("LIST:CLE")
                client.scpi("LIST:VOLT 4.0,6.0")
                client.scpi("LIST:CURR 1.0")
                client.scpi("LIST:DWEL 0.15,0.15")
                client.scpi("LIST:COUN 1")
                self.assertEqual(client.scpi("SYST:ERR?"), '0,"No error"')
                self.assertEqual(client.scpi("LIST:POIN?"), "2")
                self.assertEqual(client.scpi("LIST:VOLT?"), "4.000,6.000")
                client.scpi("INIT")
                done3 = ctrl.wait_complete(3, timeout_s=6.0)
                self.assertEqual(done3["state"], "COMPLETED")
                client.wait_settled(ch=3, timeout_s=2.0)
                self.assertFalse(client.get_channel(3)["on"])

    def test_cli_and_mcp_sequence_tools(self) -> None:
        with SimProcess() as sim:
            # CLI seq load --file + --wait + status
            with tempfile.TemporaryDirectory() as tmpdir:
                profile = Path(tmpdir) / "seq.json"
                SequenceTable(
                    steps=(
                        SequenceStep(3.3, 0.5, 0.12, True),
                        SequenceStep(5.0, 0.5, 0.12, True),
                    ),
                    repeat=1,
                ).save_file(profile)

                buf = io.StringIO()
                with contextlib.redirect_stdout(buf):
                    rc = run_cli(
                        ["--port", sim.endpoint, "seq", "load", "1", "--file", str(profile), "--wait", "--json"]
                    )
                self.assertEqual(rc, 0)
                cli_res = json.loads(buf.getvalue())
                self.assertEqual(cli_res["state"], "COMPLETED")

            # MCP stdio sequence tools
            with McpStdioSession(sim.endpoint) as mcp:
                mcp.request(
                    "initialize",
                    {
                        "protocolVersion": "2024-11-05",
                        "capabilities": {},
                        "clientInfo": {"name": "pytest-seq", "version": "1.0"},
                    },
                )
                mcp.send_notification("notifications/initialized")

                cfg_res = mcp.call_tool(
                    "configure_sequence",
                    {
                        "ch": 3,
                        "repeat": 1,
                        "steps": [
                            {"voltage_v": 4.2, "current_a": 1.0, "dwell_s": 0.15, "output_on": True},
                            {"voltage_v": 6.0, "current_a": 1.0, "dwell_s": 0.15, "output_on": True},
                        ],
                    },
                )
                self.assertFalse(cfg_res["isError"])

                st_before = mcp.call_tool("get_sequence_status", {"ch": 3, "include_steps": True})
                self.assertFalse(st_before["isError"])
                st_data = json.loads(st_before["content"][0]["text"])
                self.assertEqual(st_data["steps"], 2)
                self.assertEqual(len(st_data["table"]["steps"]), 2)

                run_res = mcp.call_tool(
                    "control_sequence",
                    {"action": "start", "ch": 3, "wait_complete": True},
                )
                self.assertFalse(run_res["isError"])
                run_data = json.loads(run_res["content"][0]["text"])
                self.assertEqual(run_data["state"], "COMPLETED")


if __name__ == "__main__":
    unittest.main()
