// Physics audit F01: simultaneous pack / bus / ESC / motor solve at every force evaluation (propulsion.solveBus,
// motor.escPrepare / escAtBus, physics/model.js). Acceptance: power balance within 0.1 % (absolute tolerance near zero) in
// smooth regimes, a finite solution or explicit protection at saturation, cold / low SoC, insufficient power, braking and
// full pack, no phantom energy, and no dependence on evaluation order or resets (the old one-step-lagged battery-current
// estimate `lastIbatt` made the ESC duty saturation depend on the previous step).
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { createPhysics } from '../src/physics/model.js';
import { createBattery } from '../src/physics/battery.js';
import { solveBus, fullThrottleOmega } from '../src/physics/propulsion.js';
import { escPrepare, escAtBus, escBusPower, escGovernor, motorCurrent, motorTorque, motorElectricalPower } from '../src/physics/motor.js';
import { makeTrimContext, trimHover, fwTrim, evaluateTrim } from '../src/analysis/trim.js';

const MAIN = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
const models = {};
const M = (id) => models[id] || (models[id] = buildVehicle(getPreset(id)));
const G = 9.80665;

/** State with every rotor at 97 % of its full-throttle speed at 19.5 V, commanded 30 % above it (duty saturates). */
function saturatedCase(id, tempC = 15, usedFrac = 0.4, Vref = 19.5) {
  const model = M(id);
  const ph = createPhysics(model);
  const battery = createBattery(model.battery, tempC);
  const env = { rho: 1.225, tempC, windNED: [0, 0, 0], battery, g: G };
  const s = ph.initialState({ pos: [0, 0, -30], battTempC: tempC });
  s.usedAh = usedFrac * battery.nominalAh;
  s.rotorW = Float64Array.from(model.rotors, (r) => 0.97 * fullThrottleOmega(r, Vref, 1.225));
  const cmd = { rotorOmegaCmd: Float64Array.from(s.rotorW, (w) => 1.3 * w), servoCmd: s.servo };
  return { model, ph, battery, env, s, cmd };
}

/** Every energy identity of one evaluation: motor, ESC, bus and pack. */
function checkBalances(ev, model, label, tolRel = 1e-3) {
  const el = ev.elec;
  let sumBus = 0;
  for (const r of ev.rotors) {
    const motorErr = r.Pelec - (r.Pshaft + r.Pcopper + r.Pnoload);
    assert.ok(Math.abs(motorErr) <= 1e-9 * Math.max(1, Math.abs(r.Pelec)), `${label}: motor balance ${motorErr} W`);
    assert.ok(r.Pesc >= -1e-9, `${label}: ESC loss ${r.Pesc} W must be ≥ 0 (bus side)`);
    assert.ok(Math.abs(r.V) <= el.Vbus + 1e-9, `${label}: ESC output ${r.V} V above the bus ${el.Vbus} V`);
    assert.ok(r.duty <= 1 + 1e-12 && r.duty >= 0);
    sumBus += r.Pbus;
  }
  const busErr = el.Pterm - (sumBus + el.Photel + el.Pdump);
  assert.ok(Math.abs(busErr) <= tolRel * Math.max(1, Math.abs(el.Pterm)), `${label}: bus balance ${busErr} W of ${el.Pterm} W`);
  assert.ok(Math.abs(el.Pchem - (el.Pterm + el.Pohm)) <= 1e-9 * Math.max(1, Math.abs(el.Pchem)), `${label}: pack balance`);
  assert.ok(Math.abs(el.Vbus - (ev.battOCV - el.Ibatt * ev.battR)) <= 1e-9 * ev.battOCV, `${label}: V = E − R·I`);
  // no phantom energy: the pack never delivers more than its maximum power, never more than the loads take
  assert.ok(el.Pterm <= (ev.battOCV * ev.battOCV) / (4 * ev.battR) + 1e-9, `${label}: beyond the maximum-power point`);
  assert.ok(el.Pdelivered <= el.Preq + 1e-9 && el.Pshed >= -1e-12 && el.Pdump >= -1e-12);
}

test('solveBus: constant-power load reproduces the closed-form upper root; no hidden state', () => {
  // a single regulated ESC far from saturation draws a fixed power: V = ½(E + √(E² − 4RP))
  const r = { motor: { Kv: 300, Rm: 0.045, I0: 1, Imax: 40 }, J: 1e-3, escEff: 0.95 };
  const p = escPrepare(r, 500, 500, 0.3, {});
  const Pm = escBusPower(p, 24);
  for (const [E, R, Phot] of [[24, 0.025, 30], [22, 0.06, 0], [18.6, 0.1, 50]]) {
    const out = solveBus([p], 1, { E, R, Photel: Phot });
    const P = Pm + Phot;
    const V = 0.5 * (E + Math.sqrt(E * E - 4 * R * P));
    assert.equal(out.status, 'ok');
    assert.ok(Math.abs(out.V - V) < 1e-9 * E, `${out.V} vs ${V}`);
    assert.ok(out.residualRel < 1e-9);
    // repeated / interleaved calls give bit-identical answers (no warm start)
    const again = solveBus([p], 1, { E: 10, R: 1, Photel: 0 });
    assert.ok(again.V !== out.V);
    assert.equal(solveBus([p], 1, { E, R, Photel: Phot }).V, out.V);
  }
});

test('solveBus: duty-saturated loads (V-dependent) converge; infeasible demand is shed at the admissible floor', () => {
  const r = { motor: { Kv: 360, Rm: 0.031, I0: 1.2, Imax: 45 }, J: 2e-3, escEff: 0.95 };
  // rotor near the full-voltage speed, commanded far above: the ESC sits at duty 1 (P ∝ V(V − e))
  const e = 20.5;
  const Om = e / (60 / (2 * Math.PI * 360));
  const preps = [0, 1, 2, 3].map(() => escPrepare(r, 2 * Om, Om, 0.8, {}));
  const ok = solveBus(preps, 4, { E: 24.5, R: 0.02, Photel: 30 });
  assert.equal(ok.status, 'ok');
  assert.ok(Math.abs(ok.gV) < 1e-9 * 24.5 && ok.residualRel < 1e-9, `residual ${ok.residualRel}`);
  for (const pp of preps) assert.ok(escAtBus(pp, ok.V).duty > 0.999999, 'saturated');
  // a slower rotor (back-EMF 8 V, current-limited) on a weak pack: the floor E/2 (max power) or the 15 V cell floor binds →
  // load shedding, never a collapse onto the unstable branch
  const OmL = 8 / (60 / (2 * Math.PI * 360));
  const slow = [0, 1, 2, 3].map(() => escPrepare(r, 2 * OmL, OmL, 0.8, {}));
  const weak = solveBus(slow, 4, { E: 22, R: 0.5, Photel: 30, Vmin: 15 });
  assert.equal(weak.status, 'limited');
  assert.equal(weak.limit, 'voltage');
  assert.ok(Math.abs(weak.V - 15) < 1e-12 && weak.k < 1 && weak.k > 0);
  assert.ok(Math.abs(weak.Pload - (15 * (22 - 15)) / 0.5) < 1e-6 * weak.Pload, 'loads take exactly what the pack can give');
  const maxP = solveBus(slow, 4, { E: 22, R: 0.5, Photel: 30 });
  assert.equal(maxP.limit, 'power');
  assert.ok(Math.abs(maxP.V - 11) < 1e-12 && maxP.Pterm <= (22 * 22) / 2 + 1e-9);
  // current limit
  const cur = solveBus(slow, 4, { E: 24.5, R: 0.02, Photel: 30, IdisMax: 60 });
  assert.equal(cur.limit, 'current');
  assert.ok(Math.abs(cur.I - 60) < 1e-9);
  // not even the hotel load can be served (exhausted pack: no discharge allowed) → brownout, nothing flows
  // a rotor spinning faster than the bus can drive (back-EMF 20.5 V > a 15 V floor) regenerates instead: no shedding needed
  assert.equal(solveBus(preps, 4, { E: 22, R: 0.5, Photel: 30, Vmin: 15 }).status, 'ok');
  const ex = solveBus(slow, 4, { E: 20, R: 0.03, Photel: 30, IdisMax: 0 });
  assert.equal(ex.status, 'brownout');
  assert.equal(ex.I, 0);
  // unpowered (latched BMS disconnect)
  assert.equal(solveBus(preps, 4, { E: 24, R: 0.02, Photel: 30, powered: false }).status, 'brownout');
});

test('escAtBus = escGovernor + motorCurrent on every regulated path; exact motor energy balance in every mode', () => {
  const base = { motor: { Kv: 300, Rm: 0.045, I0: 1.0, Imax: 40 }, J: 8.3e-4, escEff: 0.95 };
  const RPM = (2 * Math.PI) / 60;
  for (const mode of [undefined, 'hold', 'short', false]) {
    const r = { ...base, escBrake: mode };
    for (const cmd of [0, 3000 * RPM, 6000 * RPM, 9000 * RPM]) {
      for (const Om of [0, 1, 300 * RPM, 4000 * RPM, 7000 * RPM]) {
        for (const Q of [-0.5, 0, 0.4, 1.5]) {
          for (const V of [12, 24]) {
            const p = escPrepare(r, cmd, Om, Q, {});
            const op = escAtBus(p, V);
            const lab = `mode ${mode} cmd ${cmd.toFixed(0)} Ω ${Om.toFixed(0)} Q ${Q} V ${V}`;
            assert.ok(Math.abs(op.Pelec - (op.Pshaft + op.Pcopper + op.Pnoload)) <= 1e-9 * Math.max(1, Math.abs(op.Pelec)), lab);
            assert.ok(op.Pesc >= -1e-12, lab);
            assert.ok(Math.abs(escBusPower(p, V) - op.Pbus) <= 1e-12 * Math.max(1, Math.abs(op.Pbus)), lab);
            if (p.kind === 0) {
              const g = escGovernor(r, cmd, Om, V, Q);
              const I = motorCurrent(r.motor, g.Vapplied, Om, g.Ibrake);
              // identical unless the windmilling back-EMF exceeds the bus (there the old clamp was unphysical)
              if (Om * p.Kt <= V) {
                assert.ok(Math.abs(g.Vapplied - op.Vapplied) < 1e-12 && Math.abs(I - op.I) < 1e-9, lab);
                assert.ok(Math.abs(motorTorque(r.motor, I, Om) - op.Qm) < 1e-9 && Math.abs(motorElectricalPower(I, g.Vapplied, 0.95) - op.Pbus) < 1e-9, lab);
              }
            }
          }
        }
      }
    }
  }
  // brownout: bridge open, no current, no bus power, only the no-load torque
  const p = escPrepare(base, 600, 600, 0.5, {});
  const off = escAtBus(p, 24, 1, false);
  assert.equal(off.I, 0);
  assert.equal(off.Pbus, 0);
  assert.ok(Math.abs(off.Qm + p.Kt * p.I0) < 1e-12);
});

test('plant: evaluation order, history and resets do not change an evaluation (no hidden current state)', () => {
  for (const id of MAIN) {
    const { model, ph, env, s, cmd } = saturatedCase(id);
    const ref = ph.evaluate(s, cmd, env);
    // run an unrelated history on the same instance (high current, then braking), set the deprecated hint, re-evaluate
    let h = ph.initialState({ pos: [0, 0, -100], rotorW: model.rotors.map(() => 650) });
    for (let k = 0; k < 50; k++) h = ph.step(h, cmd, env, 0.002);
    for (let k = 0; k < 50; k++) h = ph.step(h, { rotorOmegaCmd: new Float64Array(ph.nR), servoCmd: h.servo }, env, 0.002);
    ph.setBatteryCurrentHint(250);
    const again = ph.evaluate(s, cmd, env);
    const fresh = createPhysics(model).evaluate(s, cmd, env);
    for (const e of [again, fresh]) {
      assert.equal(e.Vbatt, ref.Vbatt, `${id}: bus voltage`);
      assert.equal(e.Ibatt, ref.Ibatt);
      assert.deepEqual(e.Fbody, ref.Fbody);
      assert.deepEqual(e.rotorOmegaDot, ref.rotorOmegaDot);
    }
    // a step is likewise a pure function of (state, cmd, env, dt)
    const a = ph.step(s, cmd, env, 0.002), b = createPhysics(model).step(s, cmd, env, 0.002);
    assert.deepEqual(Array.from(a.rotorW), Array.from(b.rotorW));
    assert.equal(a.usedJ, b.usedJ);
  }
});

test('plant: power balance at hover and cruise trim, during a command step and at full-throttle saturation', () => {
  for (const id of MAIN) {
    const model = M(id);
    const ctx = makeTrimContext(model, { tempC: 15, soc: 0.6 });
    const h = trimHover(ctx), c = fwTrim(ctx, model.control.cruiseSpeed);
    for (const [tr, lab] of [[h, 'hover'], [c, 'cruise']]) {
      assert.ok(tr.feasible, `${id} ${lab} trim`);
      // the trim's own evaluation of the plant (same forces(), same bus solve)
      const { ev } = evaluateTrim(ctx, tr);
      assert.equal(ev.elec.status, 'ok');
      checkBalances(ev, model, `${id} ${lab} trim`);
      assert.ok(Math.abs(ev.Pbus - tr.Pbus) < 1e-9 * tr.Pbus);
    }
    const { ph, env, s, cmd } = saturatedCase(id);
    const sat = ph.evaluate(s, cmd, env);
    assert.equal(sat.elec.status, 'ok', `${id}: saturated but inside the battery limits`);
    // every ESC saturated: at duty 1 or at its phase-current limit
    sat.rotors.forEach((r, i) => assert.ok(r.duty > 0.999999 || r.I >= model.rotors[i].motor.Imax - 1e-9, `${id}: rotor ${i} duty ${r.duty} I ${r.I}`));
    checkBalances(sat, model, `${id} saturated`);
    // command step from hover speed: integrate 0.3 s and check every evaluation
    let x = ph.initialState({ pos: [0, 0, -200], rotorW: h.rpm.map((r) => (r * 2 * Math.PI) / 60), battTempC: 15 });
    x.usedAh = 0.3 * env.battery.nominalAh;
    const step = { rotorOmegaCmd: Float64Array.from(x.rotorW, (w) => 1.25 * w), servoCmd: x.servo };
    for (let k = 0; k < 150; k++) {
      x.pos = [0, 0, -200]; x.vel = [0, 0, 0]; x.q = [1, 0, 0, 0]; x.omega = [0, 0, 0];
      checkBalances(ph.evaluate(x, step, env), model, `${id} step k=${k}`);
      x = ph.step(x, step, env, 0.002);
    }
    assert.ok(x.battStats.maxResidualRel < 1e-3, `${id}: max stage residual ${x.battStats.maxResidualRel}`);
  }
});

test('plant: cold / low-SoC pack and insufficient power → explicit limiting, finite, no phantom energy', () => {
  for (const id of MAIN) {
    // −10 °C, 3 % deliverable charge left, saturated demand (rotor speeds of a 14 V bus: back-EMF below the 15 V floor)
    const { model, ph, battery, env, s, cmd } = saturatedCase(id, -10, 0, 14);
    s.usedAh = 0.97 * battery.capacityAhAt(-10);
    const ev = ph.evaluate(s, cmd, env);
    assert.equal(ev.elec.status, 'limited', `${id}: ${ev.elec.status}`);
    assert.ok(ev.Vbatt >= ev.elec.limits.Vmin - 1e-9 && ev.Vbatt >= 0.5 * ev.battOCV - 1e-9, 'never below the floor / max-power point');
    assert.ok(ev.elec.Pshed > 0 && ev.battPowerLimited && Number.isFinite(ev.Ibatt));
    checkBalances(ev, model, `${id} cold`);
    for (const r of ev.rotors) assert.ok(Number.isFinite(r.Qm) && Number.isFinite(r.omegaDot));
    // integrate through it: the energy accumulators stay consistent and the cell floor holds at every stage
    let x = s;
    for (let k = 0; k < 200; k++) { x.pos = [0, 0, -30]; x.vel = [0, 0, 0]; x = ph.step(x, cmd, env, 0.002); }
    assert.ok(x.battStats.minLoadedV >= ev.elec.limits.Vmin - 1e-6, `${id}: min ${x.battStats.minLoadedV}`);
    assert.ok(x.battStats.events.voltageLimiting + x.battStats.events.powerLimiting + x.battStats.events.currentLimiting >= 1);
    assert.ok(x.shedJ > 0);
    assert.ok(Math.abs(x.usedChemJ - (x.usedJ + x.ohmicJ)) < 1e-6 * Math.abs(x.usedChemJ));
  }
});

test('plant: braking with a full pack dissipates the regeneration, SoC never exceeds 1; energy accumulators integrate', () => {
  const model = M('tilt-2p2');
  const ph = createPhysics(model);
  const battery = createBattery(model.battery, 25);
  const env = { rho: 0, tempC: 25, windNED: [0, 0, 0], battery };
  let s = ph.initialState({ pos: [0, 0, -1000], rotorW: model.rotors.map(() => 600), battTempC: 25 });
  assert.equal(s.usedAh, 0, 'starts full');
  const stop = { rotorOmegaCmd: new Float64Array(ph.nR), servoCmd: s.servo };
  for (let k = 0; k < 500; k++) {
    const ev = ph.evaluate(s, stop, env);
    if (k < 50) {
      assert.ok(ev.elec.Ibatt >= -1e-9, 'a full pack accepts no charge');
      checkBalances(ev, model, `braking k=${k}`);
    }
    s = ph.step(s, stop, env, 0.002);
    assert.ok(s.usedAh >= -1e-12, `charge state above full: ${s.usedAh}`);
  }
  assert.ok(s.regenEscJ > 100 && s.regenDissipatedJ > 0.8 * (s.regenEscJ - 30), `dissipated ${s.regenDissipatedJ} of ${s.regenEscJ} J`);
  assert.ok(s.regenAcceptedJ < 1, `accepted ${s.regenAcceptedJ} J`);
});
