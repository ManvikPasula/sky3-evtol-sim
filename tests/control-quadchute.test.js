// Attitude / rate quad-chute (controller.js _qcMonitor / _quadChuteToMc): thresholds, persistence, action, and a
// closed-loop departure (Osprey, downwind front transition in turbulence).
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator, runMission } from '../src/sim/simulator.js';
import { qFromEuler, DEG } from '../src/core/math.js';
import { DEFAULT_TRANSITION } from '../src/control/vtol.js';

const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };

/** Controller of a built preset placed in `mode`, plus a sensor-packet factory (white-box). */
function ctrlIn(mode, id = 'tilt-2p2') {
  const model = buildVehicle(getPreset(id));
  const sim = new Simulator(model, { env: CALM, sensors: 'ideal' });
  const c = sim.ctrl;
  c.mode = mode;
  const pkt = (euler, omega = [0, 0, 0]) => ({ t: 0, pos: [0, 0, -30], vel: [17, 0, 0], q: qFromEuler(...euler), omega });
  const k = { t: 10, alt: 30, euler: [0, 0, 0] };
  return { c, pkt, k };
}

test('quad-chute defaults: documented PX4/ArduPilot-style thresholds', () => {
  const tr = DEFAULT_TRANSITION;
  assert.equal(tr.qcPitchErrDeg, 30);
  assert.equal(tr.qcRollErrDeg, 30);
  assert.equal(tr.qcRollDeg, 60);
  assert.equal(tr.qcRateDeg, 120);
  assert.ok(tr.qcAttTime > 0 && tr.qcAttTime <= 0.3 && tr.qcRateTime > 0 && tr.qcRateTime <= 0.15);
});

test('quad-chute: a pitch error > 30° must persist 0.25 s; then multicopter mode with an fw-abort event', () => {
  const { c, pkt, k } = ctrlIn('fw');
  const dt = 0.004;
  const out = { qSp: qFromEuler(0, 2 * DEG, 0) };
  // 29° below the setpoint for 1 s: never fires
  for (let i = 0; i < 250; i++) assert.equal(c._qcMonitor(dt, pkt([0, -27 * DEG, 0]), out, k), false);
  assert.equal(c.mode, 'fw');
  // 35° error held for 0.2 s, then cleared: the timer resets
  for (let i = 0; i < 50; i++) c._qcMonitor(dt, pkt([0, -33 * DEG, 0]), out, k);
  c._qcMonitor(dt, pkt([0, 0, 0]), out, k);
  assert.equal(c.mode, 'fw');
  // held: fires once 0.25 s have accumulated
  let n = 0;
  while (c.mode === 'fw' && n < 200) { c._qcMonitor(dt, pkt([0, -33 * DEG, 0]), out, k); n++; }
  assert.equal(c.mode, 'hover');
  assert.ok(Math.abs(n * dt - 0.25) < 0.01, `fired after ${(n * dt).toFixed(3)} s`);
  const ev = c.events.find((e) => e.type === 'fw-abort');
  assert.ok(ev && ev.reason === 'pitch-error' && ev.quadChute === 'attitude', JSON.stringify(ev));
  // hover setpoint: braking point ahead along the motion, current altitude (≥ minAltitude), heading = track
  assert.ok(c.posSp[0] > 17 ** 2 / (2 * c.c.accMaxH) - 0.1 && Math.abs(c.posSp[2] + 30) < 1e-9);
  assert.ok(c.weathervane);
});

test('quad-chute: bank error, absolute bank and the body-rate guard; inactive in hover; can be disabled', () => {
  const dt = 0.004;
  {
    const { c, pkt, k } = ctrlIn('front');
    const out = { qSp: qFromEuler(20 * DEG, 0, 0) };
    for (let i = 0; i < 70 && c.mode === 'front'; i++) c._qcMonitor(dt, pkt([-15 * DEG, 0, 0]), out, k); // 35° bank error
    assert.equal(c.mode, 'hover');
    assert.equal(c.events.find((e) => e.type === 'front-transition-abort').reason, 'roll-error');
  }
  {
    const { c, pkt, k } = ctrlIn('back');
    const out = { qSp: qFromEuler(45 * DEG, 0, 0) };
    for (let i = 0; i < 70 && c.mode === 'back'; i++) c._qcMonitor(dt, pkt([65 * DEG, 0, 0]), out, k); // |φ| 65°, error 20°
    assert.equal(c.mode, 'hover');
    assert.equal(c.events.find((e) => e.type === 'back-transition-abort').reason, 'roll');
  }
  {
    const { c, pkt, k } = ctrlIn('fw');
    const out = { qSp: qFromEuler(0, 0, 0) };
    // pitching AWAY from the level setpoint at 150°/s (a tumble: the attitude follows the rate)
    let th = 0;
    const tumble = () => { th += 150 * DEG * dt; return pkt([0, th, 0], [0, 150 * DEG, 0]); };
    // 150°/s for 0.08 s (a brief kick) does not fire; held 0.1 s it does
    for (let i = 0; i < 20; i++) c._qcMonitor(dt, tumble(), out, k);
    c._qcMonitor(dt, pkt([0, th, 0], [0, 0, 0]), out, k);
    assert.equal(c.mode, 'fw');
    for (let i = 0; i < 30 && c.mode === 'fw'; i++) c._qcMonitor(dt, tumble(), out, k);
    assert.equal(c.mode, 'hover');
    assert.equal(c.events.find((e) => e.type === 'fw-abort').reason, 'rate');
  }
  {
    // the same 150°/s TOWARD the setpoint (the attitude loop removing an error) is not a departure
    const { c, pkt, k } = ctrlIn('fw');
    const out = { qSp: qFromEuler(0, 0, 0) };
    let th = 25 * DEG;
    for (let i = 0; i < 40; i++) { th -= 150 * DEG * dt; c._qcMonitor(dt, pkt([0, th, 0], [0, -150 * DEG, 0]), out, k); }
    assert.equal(c.mode, 'fw');
  }
  {
    const { c, pkt, k } = ctrlIn('hover');
    assert.equal(c._qcMonitor(dt, pkt([0, -80 * DEG, 0], [0, 4, 0]), { qSp: qFromEuler(0, 0, 0) }, k), false);
    const d = ctrlIn('fw');
    d.c.tr.qcAttitude = false;
    for (let i = 0; i < 200; i++) d.c._qcMonitor(dt, d.pkt([0, -80 * DEG, 0], [0, 4, 0]), { qSp: qFromEuler(0, 0, 0) }, d.k);
    assert.equal(d.c.mode, 'fw');
    assert.ok(d.c.qcPeak.fw.pitchErr > 79 * DEG, 'peaks are still recorded');
  }
});

test('quad-chute: a setpoint STEP removed at a rate-limited pace is recovering (no trigger); a stalled error fires', () => {
  const dt = 0.004;
  {
    // manual roll reversal −30° → +30° (60° bank-error step); the bank follows after a 0.1 s rate build-up at 150°/s
    const { c, pkt, k } = ctrlIn('fw');
    const out = { qSp: qFromEuler(30 * DEG, 0, 0) };
    let phi = -30 * DEG;
    for (let i = 0; i < 25; i++) c._qcMonitor(dt, pkt([phi, 0, 0], [0, 0, 0]), out, k);
    for (let i = 0; i < 200 && phi < 30 * DEG; i++) { phi += 150 * DEG * dt; c._qcMonitor(dt, pkt([phi, 0, 0], [150 * DEG, 0, 0]), out, k); }
    assert.equal(c.mode, 'fw', JSON.stringify(c.events));
    // schema maximum rollMax 50°: a 100° step at the 200°/s rate limit
    const d = ctrlIn('fw');
    const out2 = { qSp: qFromEuler(50 * DEG, 0, 0) };
    phi = -50 * DEG;
    for (let i = 0; i < 25; i++) d.c._qcMonitor(dt, d.pkt([phi, 0, 0], [0, 0, 0]), out2, d.k);
    for (let i = 0; i < 200 && phi < 50 * DEG; i++) { phi += 190 * DEG * dt; d.c._qcMonitor(dt, d.pkt([phi, 0, 0], [190 * DEG, 0, 0]), out2, d.k); }
    assert.equal(d.c.mode, 'fw', JSON.stringify(d.c.events));
  }
  {
    // a 40° bank error that stalls (shrinks at only 5°/s, plus noise) is not recovering: fires after 0.25 s
    const { c, pkt, k } = ctrlIn('fw');
    const out = { qSp: qFromEuler(0, 0, 0) };
    let phi = 40 * DEG, n = 0;
    while (c.mode === 'fw' && n < 200) { phi -= 5 * DEG * dt; c._qcMonitor(dt, pkt([phi + 0.2 * DEG * Math.sin(n), 0, 0], [0, 0, 0]), out, k); n++; }
    assert.equal(c.mode, 'hover');
    assert.ok(Math.abs(n * dt - 0.25) < 0.02, `fired after ${(n * dt).toFixed(3)} s`);
    assert.equal(c.events.find((e) => e.type === 'fw-abort').reason, 'roll-error');
  }
  {
    // the absolute bank limit sits ≥ qcRollMarginDeg above the commanded bank envelope
    const { c, pkt, k } = ctrlIn('fw');
    c.c.rollMaxDeg = 50;
    const out = { qSp: qFromEuler(50 * DEG, 0, 0) };
    for (let i = 0; i < 100; i++) c._qcMonitor(dt, pkt([62 * DEG, 0, 0]), out, k); // 12° overshoot of a 50° turn
    assert.equal(c.mode, 'fw');
    for (let i = 0; i < 100 && c.mode === 'fw'; i++) c._qcMonitor(dt, pkt([82 * DEG, 0, 0]), out, k);
    assert.equal(c.mode, 'hover');
  }
});

test('quad-chute closed loop: manual FW full roll-stick reversals (tilt-tri, rate guard fired before) do not quad-chute', () => {
  const model = buildVehicle(getPreset('tilt-tri'));
  const sim = new Simulator(model, { env: CALM, missionType: 'transition-test', sensors: 'realistic', missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 200 }, seed: 1 });
  sim.start();
  while (sim.ctrl.mode !== 'fw' && sim.state.t < 120 && !sim.crashed) sim.step(0.1);
  assert.equal(sim.ctrl.mode, 'fw');
  sim.step(5);
  for (const r of [-1, 1, -1, 0]) { sim.setManual({ roll: r, pitch: 0, yaw: 0, throttle: 0 }); sim.step(4); }
  assert.equal(sim.ctrl.mode, 'fw', JSON.stringify(sim.events.filter((e) => e.quadChute)));
  assert.ok(!sim.crashed);
  const p = sim.ctrl.qcPeak.fw;
  assert.ok(p.rollErr > 55 * DEG && p.rate > 110 * DEG, `the manoeuvre exercised the thresholds: ${JSON.stringify(p)}`);
});

test('quad-chute: tailsitter pitch is the body-x elevation (no Euler singularity nose-up)', () => {
  const { c, pkt, k } = ctrlIn('front', 'tailsitter-quad');
  const dt = 0.004;
  // nose-up hover attitude vs a setpoint 20° below it (pitch-over in progress): 20° error, no trigger
  for (let i = 0; i < 100; i++) c._qcMonitor(dt, pkt([0, 88 * DEG, 0]), { qSp: qFromEuler(0, 68 * DEG, 0) }, k);
  assert.equal(c.mode, 'front');
  assert.ok(Math.abs(c.qcPeak.front.pitchErr / DEG - 20) < 0.5, `${c.qcPeak.front.pitchErr / DEG}`);
});

test('quad-chute closed loop: Osprey downwind front-transition departure is caught within 0.8 s of its onset, before 2 m of height loss', () => {
  // 6.5 m/s tail wind + Dryden turbulence (validate.js wind180, seed offset 13): in the reverse flow of the first
  // seconds of the transition the pitch authority saturates and the nose departs downward.
  const model = buildVehicle(getPreset('osprey'));
  const env = { tempC: 15, wind: { meanSpeed: 6.5, meanDirDeg: 180, turbulence: 'auto', gusts: [], seed: 26 } };
  const sim = new Simulator(model, { env, missionType: 'transition-test', sensors: 'realistic', missionOpts: { cruiseSpeed: 17, cruiseTime: 30 }, seed: 14 });
  sim.start();
  let onset = null, alt0 = null;
  while (!sim.crashed && !sim.finished && sim.state.t < 120) {
    sim.stepOnce();
    const c = sim.ctrl;
    if (c.mode === 'front') {
      if (alt0 == null) alt0 = -sim.state.pos[2];
      const sp = c.status.eulerSp, e = sim.snapshot().euler;
      // onset of THE departure: the last crossing of 10° (an earlier excursion that recovered below 10° is not it)
      const big = sp && Math.abs(e[1] - sp[1] / DEG) > 10;
      if (onset == null && big) onset = sim.state.t;
      else if (onset != null && sp && !big) onset = null;
    }
    if (c.mode === 'hover' && alt0 != null) break;
  }
  const ev = sim.events.concat(sim.ctrl.events).find((e) => e.type === 'front-transition-abort');
  assert.ok(ev && ev.quadChute === 'attitude', `abort event ${JSON.stringify(ev)}`);
  // onset = pitch error 10°: it must grow to 30° and persist 0.25 s (or the rate guard fires); the altitude quad-chute
  // (15 m loss) fired ≈ 2.5 s into the same departure before
  assert.ok(onset != null && ev.t - onset < 0.8, `caught ${(ev.t - onset).toFixed(2)} s after the pitch error passed 10°`);
  assert.ok(alt0 - -sim.state.pos[2] < 2, `height loss at the quad-chute ${(alt0 + sim.state.pos[2]).toFixed(2)} m`);
});

test('quad-chute never fires in calm transitions (tilt-2p2, tailsitter)', () => {
  for (const id of ['tilt-2p2', 'tailsitter-quad']) {
    const model = buildVehicle(getPreset(id));
    const { summary: s } = runMission(model, { env: CALM, missionType: 'transition-test', sensors: 'realistic', missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 6 }, maxTime: 200 });
    assert.ok(s.finished && !s.crashed, id);
    assert.ok(!s.events.some((e) => e.quadChute), `${id}: ${JSON.stringify(s.events.filter((e) => e.quadChute))}`);
    for (const m of ['front', 'fw', 'back']) {
      const p = s.qcPeaks[m];
      assert.ok(p && p.pitchErrDeg < 15 && p.rollErrDeg < 15 && p.rateDeg < 80, `${id} ${m}: ${JSON.stringify(p)}`);
    }
  }
});
