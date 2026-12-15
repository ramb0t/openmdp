# SPDX-License-Identifier: MIT
"""End-to-end tests for openmdp-host client, CLI, and MCP stdio server.

Spawns the real desktop simulator (`build-sim/openmdp_sim --tcp <port>`) headlessly
with `SDL_VIDEODRIVER=dummy` and tests:
  - OpenMdpClient over TCP (NDJSON + SCPI + async stream events + watchdog)
  - `openmdp` CLI subcommands
  - `openmdp-mcp` JSON-RPC 2.0 stdio server (normal mode + --watchdog-ms + --read-only)
"""

from __future__ import annotations

import contextlib
import io
import json
import os
import socket
import subprocess
import sys
import time
import unittest
from pathlib import Path
from typing import Any

HOST_DIR = Path(__file__).resolve().parents[1]
SRC_DIR = HOST_DIR / "src"
REPO_ROOT = HOST_DIR.parent
SIM_BIN = REPO_ROOT / "build-sim" / "openmdp_sim"

if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from openmdp_host.cli import build_parser, run_cli  # noqa: E402
from openmdp_host.mcp_server import OpenMdpMcpServer  # noqa: E402
from openmdp_host.transport import (  # noqa: E402
    OPENMDP_USB_PID,
    OPENMDP_USB_PRODUCT,
    OPENMDP_USB_VID,
    OpenMdpClient,
    OpenMdpCommandError,
    OpenMdpTransportError,
    discover_port,
)


def _pick_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class SimProcess:
    """Context manager managing a headless `openmdp_sim --tcp <port>` subprocess."""

    def __init__(self, extra_args: list[str] | None = None) -> None:
        self.port = _pick_free_port()
        self.endpoint = f"tcp://127.0.0.1:{self.port}"
        self.extra_args = extra_args or []
        self.proc: subprocess.Popen[str] | None = None

    def __enter__(self) -> SimProcess:
        if not SIM_BIN.is_file():
            raise FileNotFoundError(
                f"Simulator binary not found at {SIM_BIN}; build build-sim/openmdp_sim first."
            )
        env = dict(os.environ)
        env["SDL_VIDEODRIVER"] = "dummy"
        env["SDL_AUDIODRIVER"] = "dummy"
        cmd = [str(SIM_BIN), "--tcp", str(self.port), *self.extra_args]
        self.proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
        )
        self._wait_ready()
        return self

    def _wait_ready(self, timeout_s: float = 5.0) -> None:
        deadline = time.monotonic() + timeout_s
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            if self.proc is not None and self.proc.poll() is not None:
                out, err = self.proc.communicate(timeout=1.0)
                raise RuntimeError(
                    f"openmdp_sim exited early (rc={self.proc.returncode}): stdout={out!r} stderr={err!r}"
                )
            try:
                with OpenMdpClient(self.endpoint, timeout_s=1.0) as client:
                    st = client.status()
                    slots = st.get("slots", [])
                    if len(slots) >= 4 and all(s.get("online") for s in slots):
                        return
            except Exception as exc:
                last_err = exc
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting for openmdp_sim on {self.endpoint}: {last_err}")

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if self.proc is not None:
            if self.proc.poll() is None:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait(timeout=2.0)
            if self.proc.stdout:
                self.proc.stdout.close()
            if self.proc.stderr:
                self.proc.stderr.close()
            self.proc = None


class McpStdioSession:
    """Helper driving `openmdp-mcp` over real stdin/stdout pipes."""

    def __init__(self, endpoint: str, extra_args: list[str] | None = None) -> None:
        self.endpoint = endpoint
        self.extra_args = extra_args or []
        self.proc: subprocess.Popen[str] | None = None
        self._next_id = 1

    def __enter__(self) -> McpStdioSession:
        env = dict(os.environ)
        existing_pp = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = f"{SRC_DIR}{os.pathsep}{existing_pp}" if existing_pp else str(SRC_DIR)
        cmd = [
            sys.executable,
            "-m",
            "openmdp_host.mcp_server",
            "--port",
            self.endpoint,
            *self.extra_args,
        ]
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            env=env,
        )
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if self.proc is not None:
            try:
                if self.proc.stdin and not self.proc.stdin.closed:
                    self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                self.proc.wait(timeout=2.0)
            if self.proc.stdout:
                self.proc.stdout.close()
            if self.proc.stderr:
                self.proc.stderr.close()
            self.proc = None

    def send_notification(self, method: str, params: dict[str, Any] | None = None) -> None:
        assert self.proc is not None and self.proc.stdin is not None
        msg: dict[str, Any] = {"jsonrpc": "2.0", "method": method}
        if params is not None:
            msg["params"] = params
        self.proc.stdin.write(json.dumps(msg, separators=(",", ":")) + "\n")
        self.proc.stdin.flush()

    def request(self, method: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        assert self.proc is not None and self.proc.stdin is not None and self.proc.stdout is not None
        req_id = self._next_id
        self._next_id += 1
        msg: dict[str, Any] = {"jsonrpc": "2.0", "id": req_id, "method": method}
        if params is not None:
            msg["params"] = params
        self.proc.stdin.write(json.dumps(msg, separators=(",", ":")) + "\n")
        self.proc.stdin.flush()

        line = self.proc.stdout.readline()
        if not line:
            err = self.proc.stderr.read() if self.proc.stderr else ""
            raise RuntimeError(f"MCP server closed stdout unexpectedly; stderr={err!r}")
        resp = json.loads(line)
        if resp.get("id") != req_id:
            raise AssertionError(f"Mismatched JSON-RPC id: expected {req_id}, got {resp}")
        return resp

    def call_tool(self, name: str, arguments: dict[str, Any] | None = None) -> dict[str, Any]:
        resp = self.request(
            "tools/call",
            {"name": name, "arguments": arguments if arguments is not None else {}},
        )
        if "error" in resp:
            raise AssertionError(f"Unexpected JSON-RPC error on tools/call({name}): {resp}")
        return resp["result"]


class TestOpenMdpHostE2E(unittest.TestCase):
    """Full end-to-end integration tests against headless openmdp_sim."""

    def test_client_ndjson_scpi_m3_and_watchdog(self) -> None:
        with SimProcess() as sim:
            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                # 1. Info + SCPI *IDN?
                info = client.info()
                self.assertTrue(info["ok"])
                self.assertTrue(info["rf_ok"])
                self.assertRegex(info["uid"], r"^[0-9A-F]{8}$")
                self.assertEqual(info["fw"], "0.4.0")
                paired = [s for s in info["slots"] if s["paired"]]
                self.assertEqual(len(paired), 4)

                idn = client.scpi("*IDN?")
                self.assertEqual(idn, f"OpenMDP,MDP-M01,{info['uid']},{info['fw']}")

                # 2. Status check
                st = client.status()
                self.assertEqual(len(st["slots"]), 4)
                by_ch = {s["ch"]: s for s in st["slots"]}
                self.assertEqual(by_ch[3]["type"], "P906")
                self.assertEqual(by_ch[4]["type"], "L1060")

                # 3. Atomic P906 (CH3) set + wait_settled
                settled_p906 = client.set_psu(
                    3, voltage_v=12.5, current_a=2.5, output_on=True, wait=True
                )
                ch3 = settled_p906["slots"][0]
                self.assertEqual(ch3["set_mv"], 12500)
                self.assertEqual(ch3["set_ma"], 2500)
                self.assertTrue(ch3["on"])
                self.assertEqual(ch3["confirm"], "CONFIRMED")

                # 4. Atomic L1060 (CH4) CR set + wait_settled
                settled_l1060 = client.set_load(
                    4, mode="CR", resistance_ohm=15.0, output_on=True, wait=True
                )
                ch4 = settled_l1060["slots"][0]
                self.assertEqual(ch4["mode"], "CR")
                self.assertEqual(ch4["set_r_mohm"], 15000)
                self.assertTrue(ch4["on"])
                self.assertEqual(ch4["confirm"], "CONFIRMED")

                # 5. Soft-limit clamp rejection (lower only over USB; 10V covers all subsequent steps)
                client.set_limits_units(3, max_voltage_v=10.0)
                with self.assertRaises(OpenMdpCommandError) as ctx:
                    client.set_psu(3, voltage_v=15.0)
                self.assertEqual(ctx.exception.code, "CLAMPED")

                # 5b. SCPI must ignore a stale buffered NDJSON reply and return the real *IDN? answer
                client.transport._rx_buf.extend(b'{"id":999999,"ok":true,"slots":[]}\n')
                idn_clean = client.scpi("*IDN?")
                self.assertEqual(idn_clean, f"OpenMDP,MDP-M01,{info['uid']},{info['fw']}")

                # 6. Software calibration trim
                client.set_cal_trim(3, v_off_mv=10, v_gain_ppm=500, i_off_ma=-5, i_gain_ppm=-200)
                ch3_trimmed = client.get_channel(3)
                self.assertTrue(ch3_trimmed.get("trimmed"))
                client.set_cal_trim(3, v_off_mv=0, v_gain_ppm=0, i_off_ma=0, i_gain_ppm=0)
                self.assertFalse(client.get_channel(3).get("trimmed"))

                # 7. Rename channel (M3)
                client.rename(3, "RAIL_3V3")
                self.assertEqual(client.get_channel(3).get("name"), "RAIL_3V3")

                # 8. Presets save / list / load (M3: load keeps outputs OFF for safety)
                client.set_psu(3, voltage_v=3.3, current_a=1.0, output_on=True, wait=True)
                client.save_preset(0, name="DUT3V3")
                presets = client.list_presets()
                self.assertTrue(presets["ok"])
                slot0 = [p for p in presets["presets"] if p["slot"] == 0][0]
                self.assertTrue(slot0["valid"])
                self.assertEqual(slot0["name"], "DUT3V3")

                client.set_psu(3, voltage_v=9.0, output_on=True, wait=True)
                self.assertEqual(client.get_channel(3)["set_mv"], 9000)

                recalled = client.load_preset(0, wait=True)
                rec_by_ch = {s["ch"]: s for s in recalled["slots"]}
                self.assertEqual(rec_by_ch[3]["set_mv"], 3300)
                self.assertFalse(rec_by_ch[3]["on"])

                # 9. Linked group config + group_set + save_config (M3)
                grp_resp = client.group(mask=0b000011, common_on=True, track_v=True)
                self.assertTrue(grp_resp["ok"])
                grp_query = client.group()
                self.assertEqual(grp_query["mask"], 3)
                self.assertTrue(grp_query["common_on"])
                self.assertTrue(grp_query["track_v"])

                grp_set_st = client.group_set(on=False, v_mv=4200, wait=True)
                gs_by_ch = {s["ch"]: s for s in grp_set_st["slots"]}
                self.assertEqual(gs_by_ch[1]["set_mv"], 4200)
                self.assertEqual(gs_by_ch[2]["set_mv"], 4200)
                self.assertFalse(gs_by_ch[1]["on"])
                self.assertFalse(gs_by_ch[2]["on"])

                save_resp = client.save_config()
                self.assertTrue(save_resp["ok"])
                self.assertIn("seq", save_resp)
                self.assertIn(save_resp.get("page"), (0, 1))

                # 10. Async stream events queued while synchronous commands succeed
                client.set_stream(10)
                time.sleep(0.25)
                pong = client.ping()
                self.assertTrue(pong["ok"])
                client.set_stream(0)
                events = client.drain_events()
                self.assertGreaterEqual(len(events), 1)
                self.assertEqual(events[0]["event"], "status")

                # 11. Explicit host watchdog (NO automatic background keepalive):
                #     Explicit wdog_ping() keeps output alive; going idle trips firmware watchdog!
                client.set_watchdog(500)
                client.set_psu(3, voltage_v=5.0, current_a=1.0, output_on=True, wait=True)
                for _ in range(3):
                    time.sleep(0.20)
                    client.wdog_ping()
                self.assertIsNone(client.watchdog_last_error)
                self.assertGreaterEqual(client.watchdog_ping_count, 3)
                self.assertTrue(client.get_channel(3)["on"])
                # Stop sending pings while client remains open -> firmware watchdog MUST trip!
                time.sleep(0.75)
                self.assertFalse(
                    client.get_channel(3)["on"],
                    "Firmware watchdog must trip when client goes idle (no background keepalive)",
                )
                client.stop_watchdog(disarm=True)

                off_st = client.all_off(wait=True)
                for s in off_st["slots"]:
                    self.assertFalse(s["on"], f"CH{s['ch']} should be OFF after all_off")

    def test_cli_subcommands(self) -> None:
        with SimProcess() as sim:
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = run_cli(["--port", sim.endpoint, "status", "--json"])
            self.assertEqual(rc, 0)
            st = json.loads(buf.getvalue())
            self.assertEqual(len(st["slots"]), 4)

            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = run_cli(
                    ["--port", sim.endpoint, "set", "3", "--v", "6.0", "--i", "1.5", "--on", "--wait", "--json"]
                )
            self.assertEqual(rc, 0)
            set_st = json.loads(buf.getvalue())
            self.assertEqual(set_st["slots"][0]["set_mv"], 6000)
            self.assertTrue(set_st["slots"][0]["on"])

            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = run_cli(["--port", sim.endpoint, "scpi", "*IDN?"])
            self.assertEqual(rc, 0)
            self.assertRegex(buf.getvalue().strip(), r"^OpenMDP,MDP-M01,[0-9A-F]{8},")

            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = run_cli(["--port", sim.endpoint, "off", "--wait", "--json"])
            self.assertEqual(rc, 0)
            off_st = json.loads(buf.getvalue())
            self.assertTrue(all(not s["on"] for s in off_st["slots"]))

            # Swap CH1 (P905) <-> CH3 (P906) via CLI once all outputs are OFF
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = run_cli(["--port", sim.endpoint, "swap", "1", "3", "--json"])
            self.assertEqual(rc, 0)
            swap_resp = json.loads(buf.getvalue())
            self.assertTrue(swap_resp["ok"])

            with OpenMdpClient(sim.endpoint, timeout_s=3.0) as client:
                self.assertEqual(client.get_channel(1)["type"], "P906")
                self.assertEqual(client.get_channel(3)["type"], "P905")
                # Swap back via OpenMdpClient helper
                self.assertTrue(client.swap_slots(1, 3)["ok"])
                self.assertEqual(client.get_channel(1)["type"], "P905")
                self.assertEqual(client.get_channel(3)["type"], "P906")

    def test_mcp_stdio_full_and_read_only(self) -> None:
        with SimProcess() as sim:
            # --- Part A: Full control mode with --watchdog-ms ---
            with McpStdioSession(sim.endpoint, extra_args=["--watchdog-ms", "4000"]) as mcp:
                init_resp = mcp.request(
                    "initialize",
                    {
                        "protocolVersion": "2024-11-05",
                        "capabilities": {},
                        "clientInfo": {"name": "pytest-e2e", "version": "1.0"},
                    },
                )
                self.assertEqual(init_resp["result"]["serverInfo"]["name"], "openmdp-mcp")
                self.assertIn("tools", init_resp["result"]["capabilities"])

                mcp.send_notification("notifications/initialized")
                ping_resp = mcp.request("ping")
                self.assertEqual(ping_resp["result"], {})

                list_resp = mcp.request("tools/list")
                tools = list_resp["result"]["tools"]
                tool_names = {t["name"] for t in tools}
                expected_tools = {
                    "get_bench_status",
                    "get_channel",
                    "set_psu_channel",
                    "set_load_channel",
                    "set_channel_limits",
                    "set_cal_trim",
                    "all_outputs_off",
                    "list_presets",
                    "load_preset",
                    "save_preset",
                    "save_config",
                    "run_sweep",
                    "get_sequence_status",
                    "configure_sequence",
                    "control_sequence",
                    "ping_watchdog",
                }
                self.assertEqual(tool_names, expected_tools)
                # Verify NO raw SCPI tool is exposed
                self.assertFalse(any("scpi" in n.lower() for n in tool_names))

                # get_bench_status
                bench_res = mcp.call_tool("get_bench_status")
                self.assertFalse(bench_res["isError"])
                bench = json.loads(bench_res["content"][0]["text"])
                self.assertEqual(bench["fw"], "0.4.0")
                self.assertEqual(bench["watchdog_ms"], 4000)
                self.assertEqual(len(bench["slots"]), 4)

                # set_psu_channel (CH3 P906)
                psu_res = mcp.call_tool(
                    "set_psu_channel",
                    {
                        "ch": 3,
                        "voltage_v": 7.5,
                        "current_a": 1.8,
                        "output_on": True,
                        "wait_confirm": True,
                    },
                )
                self.assertFalse(psu_res["isError"])
                psu_data = json.loads(psu_res["content"][0]["text"])
                self.assertTrue(psu_data["confirmed"])
                self.assertEqual(psu_data["channel"]["set_mv"], 7500)
                self.assertEqual(psu_data["channel"]["set_ma"], 1800)
                self.assertTrue(psu_data["channel"]["on"])

                # set_load_channel (CH4 L1060 CR)
                load_res = mcp.call_tool(
                    "set_load_channel",
                    {
                        "ch": 4,
                        "mode": "CR",
                        "resistance_ohm": 20.0,
                        "output_on": True,
                        "wait_confirm": True,
                    },
                )
                self.assertFalse(load_res["isError"])
                load_data = json.loads(load_res["content"][0]["text"])
                self.assertTrue(load_data["confirmed"])
                self.assertEqual(load_data["channel"]["mode"], "CR")
                self.assertEqual(load_data["channel"]["set_r_mohm"], 20000)
                self.assertTrue(load_data["channel"]["on"])

                # save_preset + list_presets + save_config
                sp_res = mcp.call_tool("save_preset", {"slot": 1, "name": "MCPTEST"})
                self.assertFalse(sp_res["isError"])
                lp_res = mcp.call_tool("list_presets")
                self.assertFalse(lp_res["isError"])
                lp_data = json.loads(lp_res["content"][0]["text"])
                slot1 = [p for p in lp_data["presets"] if p["slot"] == 1][0]
                self.assertTrue(slot1["valid"])
                self.assertEqual(slot1["name"], "MCPTEST")

                sc_res = mcp.call_tool("save_config")
                self.assertFalse(sc_res["isError"])

                # all_outputs_off
                off_res = mcp.call_tool("all_outputs_off", {"wait_confirm": True})
                self.assertFalse(off_res["isError"])
                off_data = json.loads(off_res["content"][0]["text"])
                self.assertTrue(all(not s["on"] for s in off_data["slots"]))

            # Brief pause for mock_usb to process TCP FIN before next client connects
            time.sleep(0.05)

            # --- Part B: Host watchdog — NO background keepalive; trips when agent stalls or crashes ---
            with McpStdioSession(sim.endpoint, extra_args=["--watchdog-ms", "450"]) as wdt_mcp:
                wdt_mcp.request(
                    "initialize",
                    {
                        "protocolVersion": "2024-11-05",
                        "capabilities": {},
                        "clientInfo": {"name": "pytest-wdt", "version": "1.0"},
                    },
                )
                wdt_mcp.send_notification("notifications/initialized")
                on_res = wdt_mcp.call_tool(
                    "set_psu_channel",
                    {"ch": 3, "voltage_v": 5.0, "current_a": 1.0, "output_on": True, "wait_confirm": True},
                )
                self.assertFalse(on_res["isError"])
                # Explicit ping_watchdog calls keep CH3 alive past the 450ms timeout.
                for _ in range(3):
                    time.sleep(0.18)
                    ping_res = wdt_mcp.call_tool("ping_watchdog", {})
                    self.assertFalse(ping_res["isError"])
                chk_res = wdt_mcp.call_tool("get_channel", {"ch": 3})
                self.assertTrue(json.loads(chk_res["content"][0]["text"])["on"])

                # Now agent stalls/goes idle while openmdp-mcp stays alive: NO background
                # keepalive runs, so M01 watchdog MUST genuinely trip and turn CH3 OFF!
                time.sleep(0.70)
                idle_chk = wdt_mcp.call_tool("get_channel", {"ch": 3})
                self.assertFalse(
                    json.loads(idle_chk["content"][0]["text"])["on"],
                    "Watchdog must trip when MCP agent goes idle (no background keepalive timer)",
                )

                # Re-enable CH3 and simulate hard crash (SIGKILL): watchdog must also turn CH3 OFF.
                on_res2 = wdt_mcp.call_tool(
                    "set_psu_channel",
                    {"ch": 3, "voltage_v": 5.0, "current_a": 1.0, "output_on": True, "wait_confirm": True},
                )
                self.assertFalse(on_res2["isError"])
                assert wdt_mcp.proc is not None
                wdt_mcp.proc.kill()
                wdt_mcp.proc.wait(timeout=2.0)

            time.sleep(0.70)
            with OpenMdpClient(sim.endpoint, timeout_s=2.0) as check_client:
                self.assertFalse(
                    check_client.get_channel(3)["on"],
                    "Firmware watchdog must turn off host-enabled CH3 after MCP crash",
                )
                check_client.set_watchdog(0)

            time.sleep(0.05)

            # --- Part C: --read-only mode refuses all mutating tools ---
            with McpStdioSession(sim.endpoint, extra_args=["--read-only"]) as ro_mcp:
                init_ro = ro_mcp.request(
                    "initialize",
                    {
                        "protocolVersion": "2024-11-05",
                        "capabilities": {},
                        "clientInfo": {"name": "pytest-ro", "version": "1.0"},
                    },
                )
                self.assertEqual(init_ro["result"]["serverInfo"]["name"], "openmdp-mcp")
                ro_mcp.send_notification("notifications/initialized")

                # Read-only tools succeed
                for ok_tool, ok_args in (
                    ("get_bench_status", {}),
                    ("get_channel", {"ch": 1}),
                    ("list_presets", {}),
                    ("get_sequence_status", {}),
                ):
                    res = ro_mcp.call_tool(ok_tool, ok_args)
                    self.assertFalse(res["isError"], f"{ok_tool} should succeed in --read-only mode")

                # Mutating tools are cleanly refused
                for mut_tool, mut_args in (
                    ("set_psu_channel", {"ch": 3, "voltage_v": 5.0, "output_on": True}),
                    ("set_load_channel", {"ch": 4, "mode": "CR", "resistance_ohm": 10.0}),
                    ("set_channel_limits", {"ch": 3, "max_voltage_v": 10.0}),
                    ("set_cal_trim", {"ch": 3, "v_off_mv": 5}),
                    ("all_outputs_off", {}),
                    ("save_preset", {"slot": 0, "name": "NOPE"}),
                    ("load_preset", {"slot": 0}),
                    ("save_config", {}),
                    ("run_sweep", {"ch": 3, "param": "voltage", "start": 1.0, "stop": 3.0, "steps": 3}),
                    ("configure_sequence", {"ch": 1, "steps": [{"voltage_v": 3.3, "current_a": 0.5, "dwell_s": 0.5}]}),
                    ("control_sequence", {"action": "stop"}),
                    ("ping_watchdog", {}),
                ):
                    res = ro_mcp.call_tool(mut_tool, mut_args)
                    self.assertTrue(res["isError"], f"{mut_tool} MUST be refused in --read-only mode")
                    self.assertIn("read-only", res["content"][0]["text"].lower())

            time.sleep(0.05)

            # --- Part D: MCP safety hardening (unknown keys, limits, crash immunity, concurrent all_off) ---
            with McpStdioSession(sim.endpoint) as safe_mcp:
                safe_mcp.request(
                    "initialize",
                    {
                        "protocolVersion": "2025-03-26",
                        "capabilities": {},
                        "clientInfo": {"name": "pytest-safety", "version": "1.0"},
                    },
                )
                safe_mcp.send_notification("notifications/initialized")
                safe_mcp.call_tool("all_outputs_off", {"wait_confirm": True})

                # 1. Misspelled key ("voltage" instead of "voltage_v") MUST be rejected and NOT turn output ON.
                bad_key = safe_mcp.call_tool("set_psu_channel", {"ch": 3, "voltage": 5.0, "output_on": True})
                self.assertTrue(bad_key["isError"])
                self.assertIn("unknown argument", bad_key["content"][0]["text"].lower())
                ch3_after = json.loads(safe_mcp.call_tool("get_channel", {"ch": 3})["content"][0]["text"])
                self.assertFalse(ch3_after["on"])

                # 2. Raising or clearing soft limits over MCP MUST be refused; lowering succeeds.
                low_res = safe_mcp.call_tool("set_channel_limits", {"ch": 3, "max_voltage_v": 10.0})
                self.assertFalse(low_res["isError"], low_res["content"][0]["text"])
                raise_res = safe_mcp.call_tool("set_channel_limits", {"ch": 3, "max_voltage_v": 20.0})
                self.assertTrue(raise_res["isError"])
                zero_res = safe_mcp.call_tool("set_channel_limits", {"ch": 3, "max_voltage_v": 0.0})
                self.assertTrue(zero_res["isError"])

                # 3. Extreme cal_trim offset & out-of-range settle_s & disallowed csv_path MUST be refused.
                bad_trim = safe_mcp.call_tool("set_cal_trim", {"ch": 3, "v_off_mv": -20000})
                self.assertTrue(bad_trim["isError"])
                bad_settle = safe_mcp.call_tool(
                    "run_sweep",
                    {"ch": 3, "param": "voltage", "start": 1.0, "stop": 2.0, "steps": 2, "settle_s": 600.0},
                )
                self.assertTrue(bad_settle["isError"])
                bad_csv = safe_mcp.call_tool(
                    "run_sweep",
                    {
                        "ch": 3,
                        "param": "voltage",
                        "start": 1.0,
                        "stop": 2.0,
                        "steps": 2,
                        "csv_path": "/tmp/should_not_write.csv",
                    },
                )
                self.assertTrue(bad_csv["isError"])

                # 4. Bad input types MUST return tool error without crashing the stdio server.
                bad_type = safe_mcp.call_tool("set_load_channel", {"ch": 4, "mode": 123})
                self.assertTrue(bad_type["isError"])
                self.assertEqual(safe_mcp.request("ping")["result"], {})

                # 5. Concurrent all_outputs_off MUST be served immediately during an active run_sweep.
                assert safe_mcp.proc is not None and safe_mcp.proc.stdin is not None and safe_mcp.proc.stdout is not None
                sweep_id = safe_mcp._next_id
                safe_mcp._next_id += 1
                safe_mcp.proc.stdin.write(
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": sweep_id,
                            "method": "tools/call",
                            "params": {
                                "name": "run_sweep",
                                "arguments": {
                                    "ch": 3,
                                    "param": "voltage",
                                    "start": 1.0,
                                    "stop": 5.0,
                                    "steps": 5,
                                    "fixed_current_a": 1.0,
                                    "settle_s": 0.6,
                                },
                            },
                        }
                    )
                    + "\n"
                )
                safe_mcp.proc.stdin.flush()
                time.sleep(0.15)

                off_id = safe_mcp._next_id
                safe_mcp._next_id += 1
                t0 = time.monotonic()
                safe_mcp.proc.stdin.write(
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": off_id,
                            "method": "tools/call",
                            "params": {"name": "all_outputs_off", "arguments": {"wait_confirm": True}},
                        }
                    )
                    + "\n"
                )
                safe_mcp.proc.stdin.flush()

                # Read both responses (all_outputs_off and aborted run_sweep) well under 2.0s (full sweep would be >3s).
                got: dict[int, dict[str, Any]] = {}
                for _ in range(2):
                    line = safe_mcp.proc.stdout.readline()
                    self.assertTrue(line, "MCP server closed stdout unexpectedly")
                    resp = json.loads(line)
                    got[resp["id"]] = resp
                elapsed = time.monotonic() - t0
                self.assertLess(elapsed, 2.0, "all_outputs_off + sweep cancel must not block for full sweep")
                self.assertFalse(got[off_id]["result"]["isError"])
                self.assertTrue(got[sweep_id]["result"]["isError"])
                sweep_payload = json.loads(got[sweep_id]["result"]["content"][0]["text"])
                self.assertTrue(sweep_payload["aborted"])
                self.assertTrue(sweep_payload["outputs_confirmed_off"])
                ch3_final = json.loads(safe_mcp.call_tool("get_channel", {"ch": 3})["content"][0]["text"])
                self.assertFalse(ch3_final["on"])

                # 6. Concurrent all_outputs_off MUST NOT be blocked by control_sequence(wait_complete=True)
                #    and aborting the sequence causes wait_complete to return isError=True.
                cfg_seq = safe_mcp.call_tool(
                    "configure_sequence",
                    {
                        "ch": 3,
                        "repeat": 0,
                        "steps": [{"voltage_v": 4.0, "current_a": 0.5, "dwell_s": 5.0, "output_on": True}],
                    },
                )
                self.assertFalse(cfg_seq["isError"])
                seq_id = safe_mcp._next_id
                safe_mcp._next_id += 1
                safe_mcp.proc.stdin.write(
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": seq_id,
                            "method": "tools/call",
                            "params": {
                                "name": "control_sequence",
                                "arguments": {"action": "start", "ch": 3, "wait_complete": True},
                            },
                        }
                    )
                    + "\n"
                )
                safe_mcp.proc.stdin.flush()
                time.sleep(0.15)

                seq_off_id = safe_mcp._next_id
                safe_mcp._next_id += 1
                t_seq = time.monotonic()
                safe_mcp.proc.stdin.write(
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": seq_off_id,
                            "method": "tools/call",
                            "params": {"name": "all_outputs_off", "arguments": {"wait_confirm": True}},
                        }
                    )
                    + "\n"
                )
                safe_mcp.proc.stdin.flush()
                seq_got: dict[int, dict[str, Any]] = {}
                for _ in range(2):
                    line = safe_mcp.proc.stdout.readline()
                    self.assertTrue(line)
                    resp = json.loads(line)
                    seq_got[resp["id"]] = resp
                self.assertLess(time.monotonic() - t_seq, 2.0)
                self.assertFalse(seq_got[seq_off_id]["result"]["isError"])
                self.assertTrue(seq_got[seq_id]["result"]["isError"])


class TestHostUnit(unittest.TestCase):
    """Offline unit tests for USB auto-discovery, CLI parsing, and MCP JSON-RPC protocol."""

    def test_discover_port_matches_vid_pid_and_product(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import patch

        # Foreign device sharing pid.codes test PID 1209:0001 MUST NOT be auto-selected.
        fake_ports_foreign = [
            SimpleNamespace(device="/dev/ttyUSB0", vid=0x0403, pid=0x6001, product="FTDI", description="FTDI"),
            SimpleNamespace(device="/dev/ttyACM2", vid=OPENMDP_USB_VID, pid=OPENMDP_USB_PID, product="Other", description="CDC"),
        ]
        with patch("serial.tools.list_ports.comports", return_value=fake_ports_foreign):
            with self.assertRaises(OpenMdpTransportError):
                discover_port()

        # Exact VID:PID + OpenMDP product string matches uniquely.
        fake_ports_exact = [
            SimpleNamespace(device="/dev/ttyACM2", vid=OPENMDP_USB_VID, pid=OPENMDP_USB_PID, product=OPENMDP_USB_PRODUCT, description="CDC"),
        ]
        with patch("serial.tools.list_ports.comports", return_value=fake_ports_exact):
            self.assertEqual(discover_port(), "/dev/ttyACM2")

        # Ambiguous multiple OpenMDP devices MUST raise instead of guessing.
        fake_ports_multi = [
            SimpleNamespace(device="/dev/ttyACM0", vid=OPENMDP_USB_VID, pid=OPENMDP_USB_PID, product=OPENMDP_USB_PRODUCT, description=""),
            SimpleNamespace(device="/dev/ttyACM1", vid=OPENMDP_USB_VID, pid=OPENMDP_USB_PID, product=OPENMDP_USB_PRODUCT, description=""),
        ]
        with patch("serial.tools.list_ports.comports", return_value=fake_ports_multi):
            with self.assertRaises(OpenMdpTransportError):
                discover_port()

        fake_ports_prod = [
            SimpleNamespace(device="/dev/ttyACM7", vid=None, pid=None, product=OPENMDP_USB_PRODUCT, description=""),
        ]
        with patch("serial.tools.list_ports.comports", return_value=fake_ports_prod):
            self.assertEqual(discover_port(), "/dev/ttyACM7")

        with patch("serial.tools.list_ports.comports", return_value=[]):
            with self.assertRaises(OpenMdpTransportError):
                discover_port()

    def test_cli_parser_all_subcommands(self) -> None:
        p = build_parser()
        a1 = p.parse_args(["--port", "tcp://127.0.0.1:9001", "set", "3", "--v", "5.0", "--i", "1.2", "--on", "--wait"])
        self.assertEqual((a1.port, a1.subcommand, a1.ch, a1.voltage_v, a1.current_a, a1.output_on, a1.wait),
                         ("tcp://127.0.0.1:9001", "set", 3, 5.0, 1.2, True, True))
        a2 = p.parse_args(["status", "--port", "/dev/ttyACM0", "--json"])
        self.assertEqual((a2.port, a2.subcommand, a2.json), ("/dev/ttyACM0", "status", True))
        a3 = p.parse_args(["load", "4", "--mode", "CR", "--r", "12.5", "--on"])
        self.assertEqual((a3.subcommand, a3.ch, a3.mode, a3.resistance_ohm, a3.output_on),
                         ("load", 4, "CR", 12.5, True))
        a4 = p.parse_args(["limits", "3", "--max-v", "12", "--max-i", "2", "--max-w", "25"])
        self.assertEqual((a4.subcommand, a4.max_v, a4.max_i, a4.max_w), ("limits", 12.0, 2.0, 25.0))
        a5 = p.parse_args(["cal-trim", "3", "--v-off-mv", "-5", "--v-gain-ppm", "250", "--i-off-ma", "2", "--i-gain-ppm", "-100"])
        self.assertEqual((a5.v_off_mv, a5.v_gain_ppm, a5.i_off_ma, a5.i_gain_ppm), (-5, 250, 2, -100))
        a6 = p.parse_args(["preset", "save", "0", "--name", "BENCH1"])
        self.assertEqual((a6.subcommand, a6.preset_action, a6.slot, a6.name), ("preset", "save", 0, "BENCH1"))
        a7 = p.parse_args(["preset", "load", "2", "--wait"])
        self.assertEqual((a7.preset_action, a7.slot, a7.wait), ("load", 2, True))
        a8 = p.parse_args(["group", "--mask", "3", "--common-on", "--track-v"])
        self.assertEqual((a8.mask, a8.common_on, a8.track_v), (3, True, True))
        a9 = p.parse_args(["save"])
        self.assertEqual(a9.subcommand, "save")
        a10 = p.parse_args(["scpi", "*IDN?"])
        self.assertEqual((a10.subcommand, a10.command), ("scpi", "*IDN?"))

    def test_mcp_jsonrpc_error_paths(self) -> None:
        dummy_client = OpenMdpClient("tcp://127.0.0.1:1")
        srv = OpenMdpMcpServer(dummy_client, read_only=True)
        err_unknown = srv.handle_message({"jsonrpc": "2.0", "id": 1, "method": "no/such"})
        assert err_unknown is not None
        self.assertEqual(err_unknown["error"]["code"], -32601)

        bad_tool = srv.handle_message(
            {"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "raw_scpi", "arguments": {}}}
        )
        assert bad_tool is not None
        self.assertTrue(bad_tool["result"]["isError"])
        self.assertIn("unknown tool", bad_tool["result"]["content"][0]["text"].lower())


if __name__ == "__main__":
    unittest.main()
