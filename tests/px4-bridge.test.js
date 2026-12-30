import { test } from 'node:test';
import assert from 'node:assert/strict';
import net from 'node:net';
import { MavEncoder, MavParser, MSG, MAV, encodePayload, decodePayload } from '../src/px4/mavlink.js';
import { px4Config, px4AirframeFile, actuatorsToCommand } from '../src/px4/airframe.js';
import { Px4SitlBridge } from '../src/px4/bridge.js';
import { Simulator } from '../src/sim/simulator.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';

const DEG = Math.PI / 180;
const tilt = buildVehicle(getPreset('tilt-2p2'));

test('mavlink: known frame bytes (HEARTBEAT, CRC_EXTRA 50) and v2 zero truncation', () => {
  const e = new MavEncoder({ sysid: 1, compid: 1 });
  const f = e.encode('HEARTBEAT', { type: 2, autopilot: 12, base_mode: 129, custom_mode: 0, system_status: 4, mavlink_version: 3 });
  // reference bytes from pymavlink 2.4 (same fields, seq 0)
  assert.deepEqual(Array.from(f), [253, 9, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 2, 12, 129, 4, 3, 99, 140]);
  const p = new MavParser();
  const [m] = p.push(f);
  assert.equal(m.name, 'HEARTBEAT');
  assert.equal(m.msg.base_mode, 129);
  // trailing zero bytes are truncated and restored
  const g = e.encode('COMMAND_LONG', { command: 400, param1: 1, target_system: 1, target_component: 1 });
  assert.ok(g[1] < MSG.COMMAND_LONG.len);
  const [c] = p.push(g);
  assert.equal(c.msg.command, 400);
  assert.equal(c.msg.param1, 1);
  assert.equal(c.msg.confirmation, 0);
});

test('mavlink: parser survives garbage, split frames and a corrupted CRC', () => {
  const e = new MavEncoder();
  const a = e.encode('HIL_SENSOR', { time_usec: 123456789, zacc: -9.81, abs_pressure: 1013.25, fields_updated: 0x1fff });
  const b = e.encode('HIL_GPS', { time_usec: 1, lat: 374275000, lon: -1221697000, fix_type: 3 });
  const bad = Uint8Array.from(a); bad[bad.length - 1] ^= 0xff;
  const stream = new Uint8Array([1, 2, 3, ...bad, 0x55, ...a, ...b]);
  const p = new MavParser();
  const out = [...p.push(stream.subarray(0, 40)), ...p.push(stream.subarray(40))];
  assert.deepEqual(out.map((m) => m.name), ['HIL_SENSOR', 'HIL_GPS']);
  assert.equal(p.crcErrors, 1);
  assert.ok(Math.abs(out[0].msg.zacc + 9.81) < 1e-5);
  assert.equal(out[1].msg.lon, -1221697000);
});

test('mavlink: payload round trip for every defined message', () => {
  for (const [name, def] of Object.entries(MSG)) {
    const obj = {};
    for (const f of def.fields) {
      const v = f.type === 'float' || f.type === 'double' ? 1.5 : f.type.startsWith('int') ? -3 : 7;
      obj[f.name] = f.n > 0 ? (f.type === 'char' ? 'ab' : new Array(f.n).fill(v)) : v;
    }
    const back = decodePayload(def, encodePayload(name, obj));
    for (const f of def.fields) assert.deepEqual(back[f.name], obj[f.name], `${name}.${f.name}`);
  }
});

test('airframe: tilt-2p2 geometry, KM signs from the rotor spin, hover throttle, channel order', () => {
  const c = px4Config(tilt);
  assert.equal(c.airframe, 3);
  assert.equal(c.mavType, 21);
  assert.equal(c.rotors.length, 4);
  for (const [i, r] of c.rotors.entries()) {
    assert.equal(Math.sign(r.km), tilt.rotors[i].spin, `${r.name} km sign`);
    assert.ok(Math.abs(r.km) > 0.01 && Math.abs(r.km) < 0.08);
    assert.deepEqual(r.axis.map(Math.round), [0, 0, -1]);
  }
  assert.deepEqual(c.rotors.map((r) => r.tilt), [1, 2, 0, 0]);
  assert.ok(c.thrHover > 0.35 && c.thrHover < 0.75, `${c.thrHover}`);
  assert.deepEqual(c.channels.map((x) => x.func), [101, 102, 103, 104, 201, 202, 203, 204, 205, 206]);
  const ail = c.surfaces.find((s) => s.name === 'aileron-L'), el = c.surfaces.find((s) => s.name === 'elevator');
  assert.ok(ail.torque[0] > 0.5 && el.torque[1] < -0.5);
  const af = px4AirframeFile(c, { id: 22100 });
  assert.match(af.text, /param set-default CA_AIRFRAME 3/);
  assert.match(af.text, /param set-default CA_ROTOR0_KM 0\.0\d+/);
  assert.match(af.text, /param set-default PWM_MAIN_FUNC10 206/);
  assert.equal(af.fileName, `22100_${c.name}`);
  // airspeed-scheduled front transition of the PX4 tiltrotor patch (px4/patches, docs/PX4_TILTROTOR.md)
  assert.match(af.text, /param set-default VT_FT_SCHED_EN 1\n/);
  assert.match(af.text, /param set-default VT_FT_PITCH_MIN 2\n/);
});

test('airframe: the VT_FT_* tiltrotor transition parameters are written for tiltrotors only', () => {
  for (const id of ['quadplane', 'tailsitter-quad']) {
    const af = px4AirframeFile(px4Config(buildVehicle(getPreset(id))), { id: 22100 });
    assert.doesNotMatch(af.text, /VT_FT_/, id);
  }
  // PX4 parameter names are at most 16 characters
  for (const name of px4AirframeFile(px4Config(tilt), { id: 22100 }).text.match(/VT_FT_\w+/g)) assert.ok(name.length <= 16, name);
});

test('airframe: quadplane is a standard VTOL with a forward pusher; tailsitter uses the MC body frame', () => {
  const q = px4Config(buildVehicle(getPreset('quadplane')));
  assert.equal(q.airframe, 2);
  assert.deepEqual(q.rotors[4].axis.map(Math.round), [1, 0, 0]);
  const t = px4Config(buildVehicle(getPreset('tailsitter-quad')));
  assert.equal(t.airframe, 4);
  for (const r of t.rotors) assert.deepEqual(r.axis.map(Math.round), [0, 0, -1]);   // nose = up in hover = −z_mc
});

test('airframe: actuator mapping (motor speed, tilt 0…90°, surfaces, disarmed pose)', () => {
  const c = px4Config(tilt);
  const ctl = new Array(16).fill(0);
  ctl[0] = 0.5; ctl[4] = 1; ctl[6] = -0.5; ctl[8] = 1; ctl[9] = -1;
  const cmd = actuatorsToCommand(c, tilt, ctl, true, null);
  assert.ok(Math.abs(cmd.rotorOmegaCmd[0] - 0.5 * c.rotors[0].omegaMax) < 1e-9);
  assert.equal(cmd.rotorOmegaCmd[1], 0);
  assert.ok(Math.abs(cmd.servoCmd[0] - tilt.servos[0].max) < 1e-12);            // aileron-L full +
  assert.ok(Math.abs(cmd.servoCmd[2] - 0.5 * tilt.servos[2].min) < 1e-12);      // elevator half −
  assert.ok(Math.abs(cmd.servoCmd[4] - 90 * DEG) < 1e-9);                       // tilt +1 → 90°
  assert.ok(Math.abs(cmd.servoCmd[5] - 0) < 1e-9);                              // tilt −1 → 0° (hover)
  const off = actuatorsToCommand(c, tilt, ctl.map(() => 0.7), false, null);
  assert.ok(off.rotorOmegaCmd.every((w) => w === 0));
  assert.ok(off.servoCmd.every((d, j) => Math.abs(d - (tilt.servos[j].kind === 'tilt' ? tilt.servos[j].hoverAngle : 0)) < 1e-12));
});

test('bridge: lockstep protocol against a fake PX4 (HIL_SENSOR ↔ HIL_ACTUATOR_CONTROLS)', async () => {
  const cfg = px4Config(tilt);
  const sim = new Simulator(tilt, { control: 'external', missionType: 'manual', sensorSuite: { profile: 'realistic' } });
  const bridge = new Px4SitlBridge(sim, cfg, { port: 0, speed: 0 });
  // listen on an ephemeral port: patch listen() to report the address
  const listening = bridge.listen();
  await new Promise((r) => setTimeout(r, 50));
  const port = bridge.server.address().port;
  const enc = new MavEncoder({ sysid: 1, compid: 1 }), parser = new MavParser();
  const seen = { sensor: 0, gps: 0, truth: 0, times: [] };
  const sock = net.connect(port, '127.0.0.1');
  sock.on('data', (d) => {
    for (const m of parser.push(d)) {
      if (m.name === 'HIL_SENSOR') {
        seen.sensor++; seen.times.push(m.msg.time_usec);
        assert.equal(m.msg.fields_updated & MAV.HIL_ACCEL, MAV.HIL_ACCEL);
        // reply like PX4 (armed, all four motors at 0.3, tilts at hover = −1)
        const controls = new Array(16).fill(0);
        for (let i = 0; i < 4; i++) controls[i] = 0.3;
        controls[8] = -1; controls[9] = -1;
        sock.write(enc.encode('HIL_ACTUATOR_CONTROLS', { time_usec: m.msg.time_usec, controls, mode: MAV.MODE_FLAG_SAFETY_ARMED, flags: 1 }));
      } else if (m.name === 'HIL_GPS') seen.gps++;
      else if (m.name === 'HIL_STATE_QUATERNION') seen.truth++;
    }
  });
  await listening;
  const stats = await bridge.run({ duration: 1.0 });
  sock.destroy();
  bridge.close();
  assert.equal(stats.timeouts, 0);
  assert.ok(stats.ticks >= 249 && stats.ticks <= 251, `${stats.ticks}`);
  assert.ok(seen.sensor >= 249);
  assert.ok(seen.gps >= 8 && seen.truth >= 45, JSON.stringify({ gps: seen.gps, truth: seen.truth }));
  // simulated time advances exactly one control period per HIL_SENSOR
  for (let k = 1; k < seen.times.length; k++) assert.equal(seen.times[k] - seen.times[k - 1], 4000);
  // the motors follow the commanded 30 % speed
  for (let i = 0; i < 4; i++) assert.ok(Math.abs(sim.state.rotorW[i] - 0.3 * cfg.rotors[i].omegaMax) < 0.05 * cfg.rotors[i].omegaMax);
  assert.ok(!sim.crashed);
});

// fake PX4 with a configurable misbehaviour; returns the bridge stats and the applied rotor speeds
async function fakeRun(behave, { duration = 0.4, timeoutMs = 200 } = {}) {
  const cfg = px4Config(tilt);
  const sim = new Simulator(tilt, { control: 'external', missionType: 'manual', sensorSuite: { profile: 'ideal' } });
  const bridge = new Px4SitlBridge(sim, cfg, { port: 0, speed: 0, actuatorTimeoutMs: timeoutMs });
  const connected = bridge.listen();
  await bridge.listening;
  const enc = new MavEncoder({ sysid: 1, compid: 1 }), parser = new MavParser();
  const sock = net.connect(bridge.server.address().port, '127.0.0.1');
  let n = 0;
  const reply = (usec, lvl) => {
    const controls = new Array(16).fill(0);
    for (let i = 0; i < 4; i++) controls[i] = lvl;
    sock.write(enc.encode('HIL_ACTUATOR_CONTROLS', { time_usec: usec, controls, mode: MAV.MODE_FLAG_SAFETY_ARMED, flags: 1 }));
  };
  sock.on('data', (d) => { for (const m of parser.push(d)) if (m.name === 'HIL_SENSOR') behave(m.msg.time_usec, n++, reply); });
  await connected;
  const stats = await bridge.run({ duration });
  sock.destroy(); bridge.close();
  return { stats, sim, cfg };
}

test('bridge: a stale (duplicate) reply is not paired with the next tick', async () => {
  // every reply is followed by a stale duplicate stamped one tick earlier with a different level: never applied
  const { stats, sim, cfg } = await fakeRun((usec, k, reply) => { reply(usec, 0.3); if (k > 0) reply(usec - 4000, 0.9); });
  assert.equal(stats.timeouts, 0);
  assert.ok(stats.staleDropped > 0 || stats.ticks > 0);
  for (let i = 0; i < 4; i++) assert.ok(sim.state.rotorW[i] < 0.5 * cfg.rotors[i].omegaMax, `rotor ${i} followed a stale reply`);
});

test('bridge: a stalled PX4 aborts the run after maxTimeouts instead of hanging', async () => {
  const t0 = Date.now();
  const { stats } = await fakeRun((usec, k, reply) => { if (k < 20) reply(usec, 0.3); }, { duration: 5, timeoutMs: 100 });
  assert.match(stats.aborted || '', /stalled/);
  assert.equal(stats.timeouts, 3);
  assert.ok(Date.now() - t0 < 3000);
});
