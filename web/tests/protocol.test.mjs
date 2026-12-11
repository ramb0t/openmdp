// SPDX-License-Identifier: MIT
// Automated Node.js unit & protocol-fidelity tests for OpenMDP Web Dashboard.
// Run with: node --test web/tests/protocol.test.mjs

import test from 'node:test';
import assert from 'node:assert/strict';

import {
  OPENMDP_USB_PID,
  OPENMDP_USB_VID,
  OpenMdpClient,
  OpenMdpCommandError,
  applyTrimU16,
  inverseTrimU16,
  sanitizeName,
} from '../js/protocol.js';
import { MockOpenMdpEngine } from '../js/mock_engine.js';
import { DemoTransport } from '../js/transports.js';
import { SparklineBuffer } from '../js/sparkline.js';

const EXPECTED_SLOT_KEYS = [
  'ch',
  'name',
  'type',
  'online',
  'trimmed',
  'link_ack',
  'v_mv',
  'i_ma',
  'p_mw',
  'in_mv',
  'temp_dc',
  'mode',
  'on',
  'locked',
  'err',
  'trip',
  'mismatch',
  'set_mv',
  'set_ma',
  'set_r_mohm',
  'set_p_mw',
  'confirm',
  'lim_mv',
  'lim_ma',
  'lim_mw',
  'wh_mwh',
  'ah_mah',
];

test('USB constants match STM32 firmware VID/PID', () => {
  assert.equal(OPENMDP_USB_VID, 0x1209);
  assert.equal(OPENMDP_USB_PID, 0x0001);
});

test('applyTrimU16 and inverseTrimU16 match C++ 64-bit integer math in slot_state.hpp', () => {
  assert.equal(applyTrimU16(10000, 0, 0), 10000);
  assert.equal(inverseTrimU16(10000, 0, 0), 10000);

  // Known CH2 P905 bench trim (+2700 ppm gain)
  assert.equal(applyTrimU16(10000, 0, 2700), 10027);
  assert.equal(inverseTrimU16(10027, 0, 2700), 10000);

  // Exact offset + gain round trip (-2000 ppm: 5000 * 0.998 = 4990 exact)
  assert.equal(applyTrimU16(5000, 12, -2000), 5002);
  assert.equal(inverseTrimU16(5002, 12, -2000), 5000);

  // Halfway rounding parity with C++ slot_state.hpp:
  // (5000 * 998500 + 500000) / 1000000 + 12 = 4993 + 12 = 5005
  // ((5005 - 12) * 1000000 + 998500/2) / 998500 = 5001
  assert.equal(applyTrimU16(5000, 12, -1500), 5005);
  assert.equal(inverseTrimU16(5005, 12, -1500), 5001);

  // Clamping at 0 and 65535 and +/-500000 ppm bounds
  assert.equal(applyTrimU16(10, -50, 0), 0);
  assert.equal(applyTrimU16(60000, 0, 999999), 65535);
  assert.equal(inverseTrimU16(5, 10, 0), 0);
});

test('sanitizeName enforces 8 printable ASCII chars without JSON quotes/backslashes', () => {
  assert.equal(sanitizeName('ABCDEFGHIJ'), 'ABCDEFGH');
  assert.equal(sanitizeName('A"B\\C\nD'), 'ABCD');
});

test('MockOpenMdpEngine info and status schemas match src/proto/proto_engine.cpp', () => {
  const engine = new MockOpenMdpEngine();

  const [infoLine] = engine.handleLine('{"id":1,"cmd":"info"}');
  const info = JSON.parse(infoLine);
  assert.equal(info.id, 1);
  assert.equal(info.ok, true);
  assert.equal(info.fw, '0.3.0');
  assert.equal(info.rf_ok, true);
  assert.ok(info.capabilities.includes('ndjson'));
  assert.ok(info.capabilities.includes('cal_trim'));
  assert.ok(info.capabilities.includes('presets'));
  assert.ok(info.capabilities.includes('groups'));
  assert.equal(info.slots.length, 6);
  assert.deepEqual(
    info.slots.slice(0, 4).map((s) => s.type),
    ['P905', 'P905', 'P906', 'L1060']
  );
  assert.equal(info.slots[4].paired, false);

  const [statusLine] = engine.handleLine('{"id":2,"cmd":"status"}');
  const status = JSON.parse(statusLine);
  assert.equal(status.id, 2);
  assert.equal(status.ok, true);
  assert.equal(status.slots.length, 4);

  for (const slot of status.slots) {
    for (const key of EXPECTED_SLOT_KEYS) {
      assert.ok(key in slot, `Missing expected slot key '${key}'`);
    }
  }
  assert.equal(status.slots[0].mode, 'CV');
  assert.equal(status.slots[1].mode, 'CC');
  assert.equal(status.slots[2].mode, 'OFF');
  assert.equal(status.slots[3].mode, 'CR');
});

test('MockOpenMdpEngine set, soft limits, cal_trim, and confirmation settle', () => {
  const engine = new MockOpenMdpEngine();

  // Set soft limit on CH1 to 12 V / 1.5 A / 15 W
  let res = JSON.parse(engine.handleLine('{"id":10,"cmd":"limits","ch":1,"max_mv":12000,"max_ma":1500,"max_mw":15000}')[0]);
  assert.equal(res.ok, true);

  // Exceeding soft voltage limit must be refused with CLAMPED (never silently clamped)
  res = JSON.parse(engine.handleLine('{"id":11,"cmd":"set","ch":1,"v_mv":15000}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'CLAMPED');

  // Exceeding soft power limit (10V * 1.6A = 16W > 15W, or 11V * 1.4A = 15.4W > 15W) -> CLAMPED
  res = JSON.parse(engine.handleLine('{"id":12,"cmd":"set","ch":1,"v_mv":11000,"i_ma":1400}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'CLAMPED');

  // Within limits -> queued=true, PENDING -> tick -> CONFIRMED
  res = JSON.parse(engine.handleLine('{"id":13,"cmd":"set","ch":1,"v_mv":6000,"i_ma":1200}')[0]);
  assert.equal(res.ok, true);
  assert.equal(res.queued, true);

  let ch1 = JSON.parse(engine.handleLine('{"id":14,"cmd":"status","ch":1}')[0]).slots[0];
  assert.equal(ch1.confirm, 'PENDING');
  assert.equal(ch1.set_mv, 6000);
  assert.equal(ch1.set_ma, 1200);

  engine.tick(200);
  ch1 = JSON.parse(engine.handleLine('{"id":15,"cmd":"status","ch":1}')[0]).slots[0];
  assert.equal(ch1.confirm, 'CONFIRMED');

  // USB cannot raise or clear (0) soft limits; raising/clearing requires the M01 front panel.
  res = JSON.parse(engine.handleLine('{"id":16,"cmd":"limits","ch":1,"max_mv":0,"max_ma":0,"max_mw":0}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'READ_ONLY');
  res = JSON.parse(engine.handleLine('{"id":160,"cmd":"limits","ch":1,"max_mv":20000}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'READ_ONLY');
  ch1 = JSON.parse(engine.handleLine('{"id":17,"cmd":"status","ch":1}')[0]).slots[0];
  assert.equal(ch1.lim_mv, 12000);
  assert.equal(ch1.lim_ma, 1500);
  assert.equal(ch1.lim_mw, 15000);

  // Lowering further over USB succeeds
  res = JSON.parse(engine.handleLine('{"id":170,"cmd":"limits","ch":1,"max_mv":10000}')[0]);
  assert.equal(res.ok, true);
  assert.equal(JSON.parse(engine.handleLine('{"id":171,"cmd":"status","ch":1}')[0]).slots[0].lim_mv, 10000);

  // factory_reset_config refusal parity with firmware ProtoEngine:
  // 1) Refused with OUTPUT_ON while any output is ON
  res = JSON.parse(engine.handleLine('{"id":172,"cmd":"factory_reset_config"}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'OUTPUT_ON');
  assert.equal(JSON.parse(engine.handleLine('{"id":173,"cmd":"status","ch":1}')[0]).slots[0].lim_mv, 10000);

  // cal_trim negative offset (-500mV firmware bound) cannot bypass soft limit (raw checked against effMaxMv)
  res = JSON.parse(engine.handleLine('{"id":174,"cmd":"cal_trim","ch":1,"v_off_mv":-500}')[0]);
  assert.equal(res.ok, true);
  // Requesting 9.7V with -0.5V offset requires 10.2V raw > 10.0V soft limit -> CLAMPED
  res = JSON.parse(engine.handleLine('{"id":175,"cmd":"set","ch":1,"v_mv":9700}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'CLAMPED');

  // Extreme cal_trim offset outside safe +/-500mV firmware bound is refused
  res = JSON.parse(engine.handleLine('{"id":176,"cmd":"cal_trim","ch":1,"v_off_mv":-1000}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'INVALID_ARG');

  // P905 90W hard power rating enforced (30V * 5A = 150W > 90W -> CLAMPED)
  res = JSON.parse(engine.handleLine('{"id":177,"cmd":"set","ch":2,"v_mv":30000,"i_ma":5000}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'CLAMPED');

  // Unknown/misspelled JSON keys rejected instead of silently turning ON at old setpoint
  res = JSON.parse(engine.handleLine('{"id":178,"cmd":"set","ch":3,"v":5000,"on":true}')[0]);
  assert.equal(res.ok, false);
  assert.equal(res.err, 'INVALID_ARG');
  assert.equal(JSON.parse(engine.handleLine('{"id":179,"cmd":"status","ch":3}')[0]).slots[0].on, false);

  // Apply +2700 ppm cal_trim on CH2
  res = JSON.parse(engine.handleLine('{"id":18,"cmd":"cal_trim","ch":2,"v_gain_ppm":2700}')[0]);
  assert.equal(res.ok, true);
  const ch2 = JSON.parse(engine.handleLine('{"id":19,"cmd":"status","ch":2}')[0]).slots[0];
  assert.equal(ch2.trimmed, true);
  assert.equal(ch2.set_mv, applyTrimU16(12000, 0, 2700));
});

test('Presets always force outputs OFF on recall and flash save increments seq/toggles page', () => {
  const engine = new MockOpenMdpEngine();

  // Save current state to slot 2
  let res = JSON.parse(engine.handleLine('{"id":20,"cmd":"preset_save","slot":2,"name":"MYBENCH"}')[0]);
  assert.equal(res.ok, true);

  const list = JSON.parse(engine.handleLine('{"id":21,"cmd":"presets"}')[0]);
  assert.equal(list.ok, true);
  assert.equal(list.presets[2].valid, true);
  assert.equal(list.presets[2].name, 'MYBENCH');

  // Recall preset 0: must force all outputs OFF for safety
  res = JSON.parse(engine.handleLine('{"id":22,"cmd":"preset_load","slot":0}')[0]);
  assert.equal(res.ok, true);
  assert.equal(res.queued, true);

  const st = JSON.parse(engine.handleLine('{"id":23,"cmd":"status"}')[0]);
  for (const slot of st.slots) {
    assert.equal(slot.on, false, `CH${slot.ch} must be forced OFF on preset_load`);
  }

  // Ping-pong flash save
  const s1 = JSON.parse(engine.handleLine('{"id":24,"cmd":"save"}')[0]);
  const s2 = JSON.parse(engine.handleLine('{"id":25,"cmd":"save"}')[0]);
  assert.equal(s1.ok, true);
  assert.equal(s2.ok, true);
  assert.equal(s2.seq, s1.seq + 1);
  assert.notEqual(s2.page, s1.page);
});

test('Linked group config, atomic group_set, all_off, and watchdog timeout', () => {
  const engine = new MockOpenMdpEngine();

  let res = JSON.parse(engine.handleLine('{"id":30,"cmd":"group","mask":3,"common_on":true,"track_v":true}')[0]);
  assert.equal(res.ok, true);
  assert.equal(res.mask, 3);
  assert.equal(res.track_v, true);

  res = JSON.parse(engine.handleLine('{"id":31,"cmd":"group_set","v_mv":7500,"on":true}')[0]);
  assert.equal(res.ok, true);
  assert.equal(res.queued, true);

  let st = JSON.parse(engine.handleLine('{"id":32,"cmd":"status"}')[0]);
  assert.equal(st.slots[0].set_mv, 7500);
  assert.equal(st.slots[1].set_mv, 7500);
  assert.equal(st.slots[0].on, true);
  assert.equal(st.slots[1].on, true);

  // Arm watchdog for 500ms and advance past timeout without commands
  res = JSON.parse(engine.handleLine('{"id":33,"cmd":"watchdog","timeout_ms":500}')[0]);
  assert.equal(res.ok, true);
  engine.tick(600);
  st = JSON.parse(engine.handleLine('{"id":34,"cmd":"status"}')[0]);
  assert.equal(st.slots[0].on, false, 'Watchdog must turn off host-enabled CH1');
  assert.equal(st.slots[1].on, false, 'Watchdog must turn off host-enabled CH2');

  // Enable CH3 via set, then all_off
  engine.handleLine('{"id":35,"cmd":"set","ch":3,"on":true}');
  engine.handleLine('{"id":36,"cmd":"all_off"}');
  st = JSON.parse(engine.handleLine('{"id":37,"cmd":"status"}')[0]);
  assert.ok(st.slots.every((s) => s.on === false));
});

test('MockOpenMdpEngine watchdog feeding & factory_reset_config match firmware contracts', () => {
  const engine = new MockOpenMdpEngine();

  // Turn CH3 ON via host and arm 500ms watchdog
  assert.equal(JSON.parse(engine.handleLine('{"id":1,"cmd":"set","ch":3,"on":true}')[0]).ok, true);
  assert.equal(JSON.parse(engine.handleLine('{"id":2,"cmd":"watchdog","timeout_ms":500}')[0]).ok, true);

  // Read-only queries MUST NOT feed the host watchdog!
  engine.tick(300);
  assert.equal(JSON.parse(engine.handleLine('{"id":3,"cmd":"status"}')[0]).ok, true);
  assert.equal(JSON.parse(engine.handleLine('{"id":4,"cmd":"info"}')[0]).ok, true);
  assert.match(engine.handleLine('*IDN?')[0], /^OpenMDP,/);
  assert.ok(engine.handleLine('MEAS:VOLT? (@3)')[0].length > 0);
  engine.tick(250); // Total 550ms since arm -> must trip despite read-only queries!
  let ch3 = JSON.parse(engine.handleLine('{"id":5,"cmd":"status","ch":3}')[0]).slots[0];
  assert.equal(ch3.on, false, 'Read-only queries must NOT feed the host watchdog');

  // Explicit wdog_ping / SYST:WDOG:FEED DO feed the watchdog
  assert.equal(JSON.parse(engine.handleLine('{"id":6,"cmd":"set","ch":3,"on":true}')[0]).ok, true);
  engine.tick(350);
  assert.equal(JSON.parse(engine.handleLine('{"id":7,"cmd":"wdog_ping"}')[0]).ok, true);
  engine.tick(350);
  engine.handleLine('SYST:WDOG:FEED');
  engine.tick(350);
  ch3 = JSON.parse(engine.handleLine('{"id":8,"cmd":"status","ch":3}')[0]).slots[0];
  assert.equal(ch3.on, true, 'Explicit wdog_ping / SYST:WDOG:FEED must keep host-enabled CH3 alive');

  // Remote lock blocks disarming/raising watchdog while still allowing wdog_ping
  engine.handleLine('SYST:RWL');
  assert.equal(JSON.parse(engine.handleLine('{"id":9,"cmd":"watchdog","timeout_ms":0}')[0]).err, 'REMOTE_LOCKED');
  assert.equal(JSON.parse(engine.handleLine('{"id":10,"cmd":"watchdog","timeout_ms":2000}')[0]).err, 'REMOTE_LOCKED');
  assert.equal(JSON.parse(engine.handleLine('{"id":11,"cmd":"wdog_ping"}')[0]).ok, true);

  // factory_reset_config refusal order: REMOTE_LOCKED -> OUTPUT_ON -> BUSY -> READ_ONLY -> ok
  assert.equal(JSON.parse(engine.handleLine('{"id":12,"cmd":"factory_reset_config"}')[0]).err, 'REMOTE_LOCKED');
  engine.handleLine('SYST:LOC');
  assert.equal(JSON.parse(engine.handleLine('{"id":13,"cmd":"factory_reset_config"}')[0]).err, 'OUTPUT_ON');
  assert.equal(JSON.parse(engine.handleLine('{"id":14,"cmd":"all_off"}')[0]).ok, true);
  // Confirm is still PENDING right after all_off -> BUSY
  assert.equal(JSON.parse(engine.handleLine('{"id":15,"cmd":"factory_reset_config"}')[0]).err, 'BUSY');
  engine.tick(200); // Settle confirms
  // Set a soft limit -> READ_ONLY
  assert.equal(JSON.parse(engine.handleLine('{"id":16,"cmd":"limits","ch":1,"max_mv":10000}')[0]).ok, true);
  assert.equal(JSON.parse(engine.handleLine('{"id":17,"cmd":"factory_reset_config"}')[0]).err, 'READ_ONLY');

  // Fresh engine with all outputs OFF, settled, and no soft limits -> factory_reset_config succeeds
  const clean = new MockOpenMdpEngine();
  clean.handleLine('{"id":1,"cmd":"all_off"}');
  clean.tick(200);
  assert.equal(JSON.parse(clean.handleLine('{"id":2,"cmd":"factory_reset_config"}')[0]).ok, true);
});

test('OpenMdpClient.configureWatchdog runs NO automatic background keepalive timer', async () => {
  const engine = new MockOpenMdpEngine();
  const transport = new DemoTransport({ engine, tickIntervalMs: 30 });
  const client = new OpenMdpClient({ timeoutMs: 1500 });

  await client.attach(transport);
  try {
    await client.setChannel(3, { on: true });
    await client.configureWatchdog(150);
    // Going idle with NO explicit ping must let the watchdog trip and turn CH3 OFF!
    await new Promise((r) => setTimeout(r, 280));
    const st = await client.status(3);
    assert.equal(st.slots[0].on, false, 'Web client must NOT run background watchdog keepalive');
  } finally {
    await client.detach({ disarmWatchdog: true });
  }
});

test('SCPI parser handles common, measure, source, load, and error queue commands', () => {
  const engine = new MockOpenMdpEngine();

  assert.equal(engine.handleLine('*IDN?')[0], 'OpenMDP,MDP-M01,01234567,0.3.0');
  assert.equal(engine.handleLine('SYST:VERS?')[0], '1999.0');
  assert.equal(engine.handleLine('SYST:CHAN:COUN?')[0], '4');
  assert.match(engine.handleLine('SYST:LINK?')[0], /^1:ONLINE:100:0,/);
  assert.match(engine.handleLine('INST:CAT?')[0], /^"CH1:P905:ONLINE:ON"/);

  engine.handleLine('INST:NSEL 4');
  assert.equal(engine.handleLine('INST:NSEL?')[0], '4');
  assert.equal(engine.handleLine('FUNC?')[0], 'RES');
  assert.equal(engine.handleLine('RES?')[0], '10.000');

  // L1060 mode switch while ON is refused; turn OFF first then switch mode cleanly
  engine.handleLine('FUNC CURR');
  assert.equal(engine.handleLine('FUNC?')[0], 'RES');
  assert.match(engine.handleLine('SYST:ERR?')[0], /^-222,/);
  engine.handleLine('OUTP OFF,(@4)');
  engine.handleLine('FUNC CURR');
  engine.handleLine('CURR 2.5');
  assert.equal(engine.handleLine('FUNC?')[0], 'CURR');
  assert.equal(engine.handleLine('CURR?')[0], '2.500');

  // Remote lock (SYST:RWL) blocks mutating writes while still allowing ALL OFF / pure OFF
  engine.handleLine('SYST:RWL');
  const blocked = JSON.parse(engine.handleLine('{"id":91,"cmd":"set","ch":3,"v_mv":5000,"on":true}')[0]);
  assert.equal(blocked.ok, false);
  assert.equal(blocked.err, 'REMOTE_LOCKED');
  const allOffUnderRwl = JSON.parse(engine.handleLine('{"id":92,"cmd":"all_off"}')[0]);
  assert.equal(allOffUnderRwl.ok, true);
  engine.handleLine('SYST:LOC');

  engine.handleLine('APPL 9.0,1.5,(@1)');
  assert.equal(engine.handleLine('APPL? (@1)')[0], '9.000,1.500');

  const statJson = JSON.parse(engine.handleLine('STAT:JSON? (@1)')[0]);
  assert.equal(statJson.ok, true);
  assert.equal(statJson.slots[0].ch, 1);

  // Undefined header pushes SCPI -113
  engine.handleLine('FOO:BAR?');
  assert.equal(engine.handleLine('SYST:ERR?')[0], '-113,"Undefined header"');
  assert.equal(engine.handleLine('SYST:ERR?')[0], '0,"No error"');
});

test('OpenMdpClient matches interleaved NDJSON requests, SCPI queries, and async stream events over DemoTransport', async () => {
  const engine = new MockOpenMdpEngine();
  const transport = new DemoTransport({ engine, tickIntervalMs: 40 });
  const client = new OpenMdpClient({ timeoutMs: 1500 });

  const receivedEvents = [];
  client.on('event', (ev) => receivedEvents.push(ev));

  await client.attach(transport);
  try {
    const info = await client.info();
    assert.equal(info.ok, true);
    assert.equal(info.fw, '0.3.0');

    await client.setStream(10);
    // Wait briefly so several async stream events arrive
    await new Promise((r) => setTimeout(r, 260));
    assert.ok(receivedEvents.length >= 2, `Expected >=2 stream events, got ${receivedEvents.length}`);
    assert.equal(receivedEvents[0].event, 'status');

    // Request/response still matches cleanly while streaming is active
    const [st, idn] = await Promise.all([client.status(1), client.sendRaw('*IDN?')]);
    assert.equal(st.slots[0].ch, 1);
    assert.equal(idn, 'OpenMDP,MDP-M01,01234567,0.3.0');

    // Late/orphan NDJSON reply MUST NOT poison a pending SCPI query
    const scpiPromise = client.sendRaw('*IDN?');
    client._handleIncomingLine('{"id":999999,"ok":true,"slots":[]}');
    assert.equal(await scpiPromise, 'OpenMDP,MDP-M01,01234567,0.3.0');

    // Error propagation via OpenMdpCommandError
    await assert.rejects(
      () => client.setChannel(1, { v_mv: 55000 }),
      (err) => err instanceof OpenMdpCommandError && err.code === 'CLAMPED'
    );
  } finally {
    await client.detach();
  }
});

test('SparklineBuffer circular wrap-around preserves oldest-to-newest ordering', () => {
  const buf = new SparklineBuffer(4);
  for (let i = 1; i <= 6; i++) {
    buf.push(i * 1000, i * 100);
  }
  assert.equal(buf.count, 4);
  assert.deepEqual(
    [0, 1, 2, 3].map((k) => buf.getV(k)),
    [3, 4, 5, 6]
  );
  assert.deepEqual(
    [0, 1, 2, 3].map((k) => Math.round(buf.getI(k) * 10) / 10),
    [0.3, 0.4, 0.5, 0.6]
  );
});
