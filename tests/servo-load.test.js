// Tilt-servo loads and actuator model (physics audit F22): hinge moment of every tilt assembly (weight / inertial /
// gyroscopic / aerodynamic parts), the torque–speed–voltage servo line (rate saturation, back-drive under overload,
// supply voltage, linkage), end stops and the jam fault under load, the per-step outputs and the cumulative statistics.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle, TILT_SERVO_DEFAULT } from '../src/vehicle/builder.js';
import { createPhysics } from '../src/physics/model.js';
import { poseMassProperties } from '../src/vehicle/massprops.js';
import { makeTrimContext, trimHover, fwTrim, evaluateTrim } from '../src/analysis/trim.js';
import { faultedServo } from '../src/sim/faults.js';
import { DEG } from '../src/core/math.js';

const P = () => getPreset('tilt-2p2');
const base = buildVehicle(P());
const VACUUM = { rho: 0, tempC: 15, windNED: [0, 0, 0], battery: null };
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const tiltIdx = (m) => m.servos.map((s, j) => (s.kind === 'tilt' ? j : -1)).filter((j) => j >= 0);
/** Model with the tilt-servo actuator spec `spec` (merged over the defaults by the builder). */
function withActuator(spec) {
  const p = P();
  p.rotors.tilt.tilt.servo = { ...spec };
  return buildVehicle(p);
}
const frozen = (st) => ({ rotorOmegaCmd: Float64Array.from(st.rotorW), servoCmd: Float64Array.from(st.servo) });
/** Free-fall slew in vacuum (no aerodynamic or weight load) from δ = 0 towards `target` for `T` seconds. */
function slew(model, target, T = 0.6, dt = 0.002) {
  const ph = createPhysics(model);
  let s = ph.initialState({ pos: [0, 0, -1000] });
  const cmd = { rotorOmegaCmd: new Float64Array(model.rotors.length), servoCmd: Float64Array.from(s.servo) };
  for (const j of tiltIdx(model)) cmd.servoCmd[j] = target;
  const hist = [];
  for (let k = 0; k < Math.round(T / dt); k++) { s = ph.step(s, cmd, VACUUM, dt); hist.push(s); }
  return { ph, s, hist, cmd };
}

test('F22 actuator defaults and per-preset datasheet override (schema ….tilt.servo)', () => {
  for (const j of tiltIdx(base)) {
    const a = base.servos[j].actuator;
    for (const k of ['stallTorque', 'noLoadSpeed', 'Vnom', 'supplyV', 'stallCurrent', 'idleCurrent', 'linkageRatio', 'efficiency']) assert.equal(a[k], TILT_SERVO_DEFAULT[k], k);
  }
  const m = withActuator({ stallTorque: 6.2, noLoadSpeed: 5.2, Vnom: 8.4 });
  const a = m.servos[tiltIdx(m)[0]].actuator;
  assert.equal(a.stallTorque, 6.2); assert.equal(a.noLoadSpeed, 5.2); assert.equal(a.Vnom, 8.4);
  assert.equal(a.supplyV, 8.4, 'supply defaults to the rated voltage of the datasheet');
  assert.equal(a.stallCurrent, TILT_SERVO_DEFAULT.stallCurrent);
});

test('F22 hinge loads vanish where they must: free fall, and the hover trim (thrust line and weight through the pivot)', () => {
  const ph = createPhysics(base);
  const s = ph.initialState({ pos: [0, 0, -1000], rotorW: base.rotors.map(() => 400) });
  const ev = ph.evaluate(s, frozen(s), VACUUM);
  assert.equal(ev.servoLoads.length, 2, 'one record per tilt servo with an assembly');
  for (const r of ev.servoLoads) assert.ok(Math.abs(r.staticNm) < 1e-12 && Math.abs(r.hingeNm) < 1e-12, `free fall: ${r.name} ${r.staticNm}`);
  const ctx = makeTrimContext(base, {});
  const { state } = evaluateTrim(ctx, trimHover(ctx));
  const eh = ctx.physics.evaluate(state, frozen(state), ctx.env);
  for (const r of eh.servoLoads) assert.ok(Math.abs(r.staticNm) < 0.01, `hover: ${r.name} hinge moment ${r.staticNm.toFixed(4)} N·m`);
});

test('F22 airplane-mode cruise: the servo holds the nacelle weight moment m_j g Δx (plus a small aerodynamic part)', () => {
  const ctx = makeTrimContext(base, {});
  const tr = fwTrim(ctx, 17);
  assert.ok(tr.feasible);
  const { state } = evaluateTrim(ctx, tr);
  const ev = ctx.physics.evaluate(state, frozen(state), ctx.env);
  const pm = poseMassProperties(base, state.servo);
  for (const rec of ev.servoLoads) {
    const as = base.assemblies.find((a) => a.servo === rec.servo), pa = pm.assemblies.find((a) => a.servo === rec.servo);
    const r = sub(pa.cm, as.pivot);
    // the weight / load-factor part: k·(r × m_j f), f = specific force at the CG (trimmed, ω = 0)
    const wt = dot(as.hinge, cross(r, ev.specificForce.map((x) => x * as.mass)));
    assert.ok(Math.abs(wt) > 0.05, `${rec.name}: nacelle CM ahead of the pivot in airplane mode (${wt.toFixed(3)} N·m)`);
    assert.ok(Math.abs(rec.staticNm - wt) < 0.2 * Math.abs(wt), `${rec.name}: hinge ${rec.staticNm.toFixed(4)} vs weight moment ${wt.toFixed(4)} N·m`);
    assert.ok(Math.abs(rec.hingeNm - rec.staticNm) < 1e-12, 'no servo acceleration at a trim');
    assert.ok(rec.torqueFrac > 0 && rec.torqueFrac < 0.2 && rec.overload === false, 'default servo has margin');
  }
});

test('F22 inertial term: hinge torque − static = I_hinge δ̈ (builder hinge inertia), starting a slew', () => {
  const ph = createPhysics(base);
  let s = ph.initialState({ pos: [0, 0, -1000] });
  const cmd = { rotorOmegaCmd: new Float64Array(base.rotors.length), servoCmd: Float64Array.from(s.servo) };
  for (const j of tiltIdx(base)) cmd.servoCmd[j] = base.servos[j].max;
  s = ph.step(s, cmd, VACUUM, 0.002);
  const ev = ph.evaluate(s, cmd, VACUUM);
  for (const rec of ev.servoLoads) {
    const as = base.assemblies.find((a) => a.servo === rec.servo);
    assert.ok(s.servoAcc[rec.servo] > 10, 'servo accelerating');
    assert.ok(Math.abs(rec.hingeNm - rec.staticNm - as.Ihinge * s.servoAcc[rec.servo]) < 1e-12 * Math.max(1, Math.abs(rec.hingeNm)), rec.name);
  }
});

test('F22 torque–speed line: a slow servo saturates at its no-load speed; supply voltage and linkage scale the line', () => {
  const wn = 0.6;   // rad/s, below the 90°/s rate limit
  for (const [spec, expect] of [[{ noLoadSpeed: wn }, wn], [{ noLoadSpeed: wn, supplyV: 3.7 }, wn / 2], [{ noLoadSpeed: 2 * wn, linkageRatio: 2 }, wn]]) {
    const m = withActuator(spec);
    const { s } = slew(m, m.servos[tiltIdx(m)[0]].max, 0.6);
    for (const j of tiltIdx(m)) {
      assert.ok(Math.abs(s.servoRate[j] - expect) < 0.02 * expect, `${JSON.stringify(spec)}: rate ${s.servoRate[j].toFixed(4)} vs ${expect}`);
      assert.equal(s.servoSat[j], 1, 'limited by the torque–speed line');
      assert.ok(s.servoStats.timeSaturatedS[j] > 0.5, 'saturation time');
    }
  }
  // the default servo is not speed-limited by its line in a free-fall slew (no-load 7.5 rad/s ≫ 1.57 rad/s rate limit)
  const { s } = slew(base, base.servos[tiltIdx(base)[0]].max, 0.3);
  for (const j of tiltIdx(base)) assert.ok(Math.abs(s.servoRate[j] - base.servos[j].rate) < 1e-9 && s.servoSat[j] === 0);
});

test('F22 overload back-drives a weak servo; a jammed servo holds; end stops are respected', () => {
  const ctx0 = makeTrimContext(base, {});
  const tr = fwTrim(ctx0, 17);
  const weak = withActuator({ stallTorque: 0.02 });   // ≪ the ≈ 0.1 N·m weight moment of the nacelle
  const fly = (model, T = 0.3, dt = 0.002) => {
    const ctx = makeTrimContext(model, {});
    const { state } = evaluateTrim(ctx, { ...tr });
    const cmd = frozen(state);
    let s = state;
    const load0 = ctx.physics.servoLoadAt(state, cmd, ctx.env);
    for (let k = 0; k < Math.round(T / dt); k++) s = ctx.physics.step(s, cmd, ctx.env, dt);
    return { s, load0, state };
  };
  const w = fly(weak);
  for (const j of tiltIdx(weak)) {
    const dd = w.s.servo[j] - w.state.servo[j];
    assert.ok(Math.abs(w.load0[j]) > weak.servos[j].actuator.stallTorque * 0.9 * 2, 'load beyond stall');
    assert.ok(Math.sign(dd) === -Math.sign(w.load0[j]) && Math.abs(dd) > 1 * DEG, `back-driven ${(dd / DEG).toFixed(2)}° against a load of ${w.load0[j].toFixed(3)} N·m`);
    assert.ok(w.s.servoStats.timeOverloadS[j] > 0, 'overload time recorded');
  }
  const ok = fly(base);
  for (const j of tiltIdx(base)) assert.ok(Math.abs(ok.s.servo[j] - ok.state.servo[j]) < 1e-9, 'the default servo holds the nacelle');
  // jam: travel collapsed onto the position at onset — frozen exactly, even under the overload
  const jam = { ...weak, servos: weak.servos.map((sv) => (sv.kind === 'tilt' ? faultedServo(sv, { kind: 'servo-jam' }, sv.cruiseAngle) : sv)) };
  const jw = fly(jam);
  for (const j of tiltIdx(jam)) assert.equal(jw.s.servo[j], jw.state.servo[j]);
  // end stop: commanded beyond max, the servo never passes max (the first-order lag approaches the clamped command)
  const { s, hist } = slew(base, 3, 2.0);
  for (const j of tiltIdx(base)) {
    assert.ok(hist.every((h) => h.servo[j] <= base.servos[j].max), 'never beyond the stop');
    assert.ok(base.servos[j].max - s.servo[j] < 1e-6, `at the stop (${base.servos[j].max - s.servo[j]})`);
  }
});

test('F22 per-step outputs and statistics: records, current / power model, peaks and energy', () => {
  const { ph, s, hist, cmd } = slew(base, base.servos[tiltIdx(base)[0]].max, 0.4);
  const ev = ph.evaluate(s, cmd, VACUUM);
  const a = TILT_SERVO_DEFAULT;
  for (const rec of ev.servoLoads) {
    for (const k of ['servo', 'name', 'hingeNm', 'staticNm', 'stallNm', 'noLoadSpeed', 'rate', 'torqueFrac', 'currentA', 'PelecW', 'PmechW', 'saturated', 'overload']) assert.ok(k in rec, k);
    assert.ok(Math.abs(rec.stallNm - a.stallTorque * a.linkageRatio * a.efficiency) < 1e-12 && Math.abs(rec.noLoadSpeed - a.noLoadSpeed / a.linkageRatio) < 1e-12);
    // linear current model I = I_idle + (I_stall − I_idle)|τ|/τ_stall, P = V I
    const I = a.idleCurrent + (a.stallCurrent - a.idleCurrent) * Math.abs(rec.hingeNm) / rec.stallNm;
    assert.ok(Math.abs(rec.currentA - I) < 1e-12 && Math.abs(rec.PelecW - a.supplyV * I) < 1e-12 && Math.abs(rec.PmechW - rec.hingeNm * rec.rate) < 1e-12);
  }
  const st = s.servoStats;
  for (const j of tiltIdx(base)) {
    const peak = Math.max(...hist.map((h) => Math.abs(h.servoHinge[j])));
    assert.ok(st.peakHingeNm[j] >= peak - 1e-12 && st.peakHingeNm[j] > 0, 'peak over the RK4 stages ≥ peak of the step means');
    // static peak (no I_k δ̈) ≥ every end-of-step static load, and differs from the total only by the inertial term
    const peakS = Math.max(...hist.map((h) => Math.abs(h.servoLoad[j])));
    const accMax = Math.max(...hist.map((h) => Math.abs(h.servoAcc[j])));
    const Ik = base.assemblies.filter((x) => x.servo === j).reduce((t, x) => t + x.Ihinge, 0);
    assert.ok(st.peakStaticNm[j] >= peakS - 1e-12 && st.peakStaticNm[j] > 0, 'static peak over the stages ≥ end-of-step static loads');
    assert.ok(Math.abs(st.peakHingeNm[j] - st.peakStaticNm[j]) <= Ik * accMax * (1 + 1e-9) + 1e-12, 'total − static ≤ I_k |δ̈|max');
    assert.ok(st.energyJ[j] >= a.supplyV * a.idleCurrent * 0.4 * (1 - 1e-9), 'at least the idle energy');
    assert.ok(Math.abs(st.peakRate[j] - base.servos[j].rate) < 1e-9 && st.peakTorqueFrac[j] > 0 && st.peakPelecW[j] >= a.supplyV * a.idleCurrent);
  }
  assert.equal(st.steps, hist.length);
  // a model without tilt assemblies carries no servo-load fields
  const q = createPhysics(buildVehicle(getPreset('quadplane')));
  const s0 = q.initialState({ pos: [0, 0, -100] });
  assert.equal(s0.servoStats, undefined);
  assert.deepEqual(q.evaluate(s0, frozen(s0), VACUUM).servoLoads, []);
});
