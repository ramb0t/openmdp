# Prior art (searched 2026-12-10)

Who else has worked on open firmware or control for the Miniware MDP set, and what each is good
for. Nobody found has an M01 firmware with USB scripting, several modules or the L1060; one
early single-module firmware exists and one project may start a rewrite.

GitHub was searched well (repo, code, issue and fork searches all returned known projects).
Miniware's forum, reddit, Gitee, YouTube and bilibili could not be read, so a forum-only or
Chinese-hosted firmware could exist unseen.

## M01 firmware

| Project | What it is | State | Licence |
|---|---|---|---|
| `ScaleDIN/mdp-open-firmware` | Bare-metal C replacement app at 0x08008000 with its own LCD init, radio, a four-page UI and a PC simulator | One push, 2026-11-09. One P906 in slot 0 only; no USB, no P905 or L1060, no `RX_ADDR.TXT`, one hard-coded pairing address, settings at 0x08040000 (512 KiB parts only). Author reports it flashed over SWD on a GD32F303VET6 unit | None, so facts only |
| `Nikolas-S/OpenMDP-RE` | Schematic, pin map, both PCB revisions, flash layout, brick warnings, and a CubeMX skeleton that configures peripherals but drives none of them | Dormant; the author says he is unlikely to write a firmware | GPL-3.0 |
| `openware-project` (OpenWare) | From-scratch firmware for other Miniware tools (TS1C, MHP50) with SCPI over USB serial, a browser emulator of the real UI code, and its own USB loader | Active. The M01, P905, P906 and L1060 are candidates in a vote opened 2026-12-02; no MDP code, no votes yet | MIT |

IronOS (discussion 1576) and OpenDPS (issue 252) were both asked for MDP support and declined.

## Controllers that replace the M01 with a radio dongle

| Project | What it is | Licence |
|---|---|---|
| `leommxj/mdp_commander` | Arduino + nRF24 adapter and Python CLI for the P906; the protocol source the others credit. Shown working on real units | Unlicense |
| `lbrieden21/mdp_commander`, branch `MDP-L1060` | Adds L1060 and P905, capture tools and written protocol documents (`docs/L1060_PROTOCOL.md`, `docs/P906_PROTOCOL.md`) | Unlicense |
| `ElluIFX/MDP-P906-Controller` | PyQt GUI for P906/P905 over an STM32F030 nRF24 dongle: 100 Hz logging, sweeps, sequences, battery simulator | Unlicense |
| `lbrieden21/MDP-P906-Controller` | Fork, 59 commits ahead: L1060 in all four modes, several modules per dongle, owner says hardware-tested | Unlicense, with GPL parts in the GUI |
| `nemanjan00/mdp-p906` | nRF52840 bridge, Node CLI and a protocol write-up from static analysis; pairing, status, set-V and output confirmed on one P906 | None on the repo; npm package says MIT |
| `chris-zen/mdp-link-*` | 2019 nRF52 experiments with a P905, including a recorded M01↔P905 exchange | Mixed |

## Host software and agent access

`Zubax/miniware_mdp_control` (Apache-2.0) and `mblsha/miniware-mdp-m01` (no licence) drive the
stock M01 over USB. `HwzLoveDz/codex-programmable-instrument-lab` (MIT) is an agent skill that ran
a P906 and an L1060 in CC through the stock M01 on hardware. `nemanjan00/mailab` is an MCP lab
server with a P906 driver through the radio bridge, marked untested on hardware. No SCPI interface
and no sigrok driver for the MDP set was found.

## What the other implementations tell us about the radio

Several independent codebases agree with our notes on the frame (`[type][len][body][XOR^0x88]` in
32 bytes), pairing on channel 78, types 0x05–0x0A, registers 0x02, 0x03, 0x0B and 0x0C, BCD
setpoints, and the calibration conversion. They add the following, each to be confirmed here
before it is relied on.

- The link runs at 2 Mbps with 500 µs × 10 retries.
- The P906 echoes its setpoints in the long form of the poll reply, but builds no fresh reply to
  an output command, so only the next poll confirms a switch.
- L1060 resistance (0x0D) is a raw 24-bit big-endian mΩ value and power (0x0E) exists as
  inferred; its reply cycles through the four mode pages. One hardware-tested source.
- The P906 accepts two types the stock M01 is not known to send: 0x04 (read setpoints) and 0x08
  (burst of up to nine samples).
- A latched protection on a module clears only with its own Run key, and the P906's shutdown
  path looks like a power latch, so radio wake looks impossible (reported in prior community analysis).
- A module does not answer for 3–4.5 s after power-on.
- The stock V3.64D bootloader starts an app only if its initial stack pointer is below `0x20010000`
  (`(app_msp & 0x2FFF0000) == 0x20000000`).
- Open conflict: poll byte 7 is a wave-sample request in our notes and a "selected/blink" flag in
  everyone else's.

## Community wish list

From EEVblog, reviews and the IronOS discussion: radio range and drop-outs are the top complaint,
followed by no scripted control (and none at all for the load), a clumsy UI with weak edit
indication, a screenshot function that freezes the unit, no rolling graph, no logging, no channel
tracking or grouping, awkward pairing, silent clamping at a power limit, and updates that leave
units in DFU.
