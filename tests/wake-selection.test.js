// Wake-selector contract (physics audit F08): which rotor wakes a lifting surface / drag body sees (washFrom), compiled
// once by rotor.resolveWashSelector and honoured identically by the plant (model.forces) and the controller-side wrenches
// (actuatorWrench / surfacesWrench). Tests: the contract itself, superposition of distinguishable wakes, subsets /
// none / all / exclusions, the parent-rotor token 'own' (drag bodies behind their own rotor), no feedback of a rotor's
// own induced velocity into its inflow, plant ↔ controller consistency and mirror symmetry.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { createPhysics } from '../src/physics/model.js';
import { resolveWashSelector, rotorWashVelocity, rotorAero, rotorAxisAndHub, WASH_NONE } from '../src/physics/rotor.js';
import { bodyDragForces } from '../src/physics/aero.js';
import { DEG } from '../src/core/math.js';

const base = buildVehicle(getPreset('tilt-2p2'));
const ENV = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scl = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const near = (a, b, tol, msg) => { for (let i = 0; i < a.length; i++) assert.ok(Math.abs(a[i] - b[i]) <= tol, `${msg}: [${i}] ${a[i]} vs ${b[i]}`); };
const mirV = (v) => [v[0], -v[1], v[2]];          // mirror image of a vector in the x–z plane
const mirM = (v) => [-v[0], v[1], -v[2]];         // ... of a moment (pseudo-vector)

/** A copy of the model with every surface's (and optionally body's) washFrom replaced by sel(element). */
function withSelectors(model, surf, body) {
  return {
    ...model,
    surfaces: model.surfaces.map((s) => (surf ? { ...s, washFrom: surf(s) } : s)),
    bodies: model.bodies.map((b) => (body ? { ...b, washFrom: body(b) } : b)),
  };
}
/** Transition-like state: V forward, tilt rotors at `tilt` from vertical, every rotor at 500 rad/s (default 6 m/s, 30°). */
function transitionState(ph, model, tilt = 30 * DEG, V = 6) {
  const servo = Float64Array.from(model.servos.map((s) => (s.kind === 'tilt' ? tilt : 0)));
  const st = ph.initialState({ pos: [0, 0, -1000], vel: [V, 0, 0], rotorW: model.rotors.map(() => 500), servo });
  return { st, cmd: { rotorOmegaCmd: Float64Array.from(st.rotorW), servoCmd: servo }, servo };
}

test('F08 selector contract: all / none / name / ids / only / exclude / own, typos are errors', () => {
  const R = base.rotors;   // tilt-R, tilt-L, lift-R, lift-L
  assert.deepEqual(R.map((r) => r.name), ['tilt-R', 'tilt-L', 'lift-R', 'lift-L']);
  for (const s of [undefined, null, 'all']) assert.equal(resolveWashSelector(s, R), null, `${s} = every wake`);
  assert.equal(resolveWashSelector('none', R), WASH_NONE);
  assert.deepEqual(Array.from(resolveWashSelector('lift-L', R)), [0, 0, 0, 1]);
  assert.deepEqual(Array.from(resolveWashSelector(['tilt-R', 3], R)), [1, 0, 0, 1]);
  assert.deepEqual(Array.from(resolveWashSelector({ only: ['tilt-L', 'lift-R'] }, R)), [0, 1, 1, 0]);
  assert.deepEqual(Array.from(resolveWashSelector({ exclude: ['tilt-L'] }, R)), [1, 0, 1, 1]);
  assert.deepEqual(Array.from(resolveWashSelector({ exclude: ['own'] }, R, { rotor: 2 })), [1, 1, 0, 1]);
  assert.deepEqual(Array.from(resolveWashSelector(['own'], R, { rotor: 1 })), [0, 1, 0, 0]);
  // an element without a parent rotor: 'own' selects nothing (exclude own = all, only own = none)
  assert.deepEqual(Array.from(resolveWashSelector({ exclude: ['own'] }, R, {})), [1, 1, 1, 1]);
  assert.deepEqual(Array.from(resolveWashSelector(['own'], R, null)), [0, 0, 0, 0]);
  assert.throws(() => resolveWashSelector('tilt-X', R), /unknown rotor/);
  assert.throws(() => resolveWashSelector([4], R), /unknown rotor/);
  assert.throws(() => resolveWashSelector({ exclude: ['lift-l'] }, R), /unknown rotor/);
  assert.throws(() => resolveWashSelector({ some: [] }, R), /unknown selector/);
  // an unknown name in a model is caught at the first evaluation, not silently ignored
  const bad = withSelectors(base, (s) => (s.group === 'htail' ? ['lift-X'] : s.washFrom));
  const ph = createPhysics(bad), { st, cmd } = transitionState(ph, bad);
  assert.throws(() => ph.evaluate(st, cmd, ENV), /unknown rotor/);
});

test('F08 distinguishable wakes superpose: all = Σ singles, exclude = all − excluded, none = 0, names ≡ ids', () => {
  const ph = createPhysics(base), { st, cmd } = transitionState(ph, base);
  const rs = ph.evaluate(st, cmd, ENV).rotorStates;
  const n = rs.length;
  let seen = 0;
  for (let i = 0; i < n; i++) {
    for (const age of [0.15, 0.6]) {
      const p = add(rs[i].hub, scl(rs[i].wakeDir, age));
      const all = rotorWashVelocity(rs, p), singles = [];
      for (let k = 0; k < n; k++) singles.push(rotorWashVelocity(rs, p, resolveWashSelector([k], base.rotors)));
      near(all, singles.reduce(add, [0, 0, 0]), 1e-12, `superposition at wake ${i}`);
      assert.ok(norm(singles[i]) > 1, `point ${age} m down wake ${i} sees that wake (${norm(singles[i]).toFixed(2)} m/s)`);
      near(rotorWashVelocity(rs, p, resolveWashSelector({ exclude: [i] }, base.rotors)), sub(all, singles[i]), 1e-12, 'exclude');
      near(rotorWashVelocity(rs, p, resolveWashSelector([base.rotors[i].name], base.rotors)), singles[i], 0, 'name ≡ id');
      near(rotorWashVelocity(rs, p, base.rotors[i].name), singles[i], 0, 'raw selector ≡ compiled mask');
      near(rotorWashVelocity(rs, p, 'none'), [0, 0, 0], 0, 'none');
      // a point in one wake only: the other wakes contribute nothing (they are distinguishable)
      if (singles.every((w, k) => k === i || norm(w) === 0)) seen++;
    }
  }
  assert.ok(seen >= n, 'each wake has points seen by it alone');
});

test('F08 plant and controller-side wrenches honour the same selectors (surfaces), and selectors matter', () => {
  const sels = ['all', 'none', ['tilt-R', 'tilt-L'], { exclude: ['lift-R', 'lift-L'] }, 'tilt-R'];
  const tails = [];
  for (const sel of sels) {
    const m = withSelectors(base, () => sel), ph = createPhysics(m);
    // 12 m/s with the tilt rotors 69° forward: their wakes cross the inboard wing (c = 0 at δ = 0 allows ω ≠ 0)
    for (const [tilt, omega] of [[1.2, [0, 0, 0]], [0, [0.3, -0.2, 0.1]]]) {
      const { st: s0, cmd, servo } = transitionState(ph, m, tilt, 12);
      const st = { ...s0, omega };
      const ev = ph.evaluate(st, cmd, ENV);
      for (let k = 0; k < m.surfaces.length; k++) {
        const w = ph.surfacesWrench(st, ENV, servo, ev.rotorStates, [k]);
        near(w.F, ev.surfaces[k].F, 1e-12, `${JSON.stringify(sel)}: ${m.surfaces[k].name} F (plant vs surfacesWrench)`);
        near(w.M, ev.surfaces[k].M, 1e-12, `${JSON.stringify(sel)}: ${m.surfaces[k].name} M`);
      }
      const aw = ph.actuatorWrench(st, ENV, servo, new Float64Array(m.rotors.length), new Float64Array(m.rotors.length), ev.rotorStates);
      near(aw.F, ev.surfaces.reduce((a, s) => add(a, s.F), [0, 0, 0]), 1e-12, 'actuatorWrench surfaces');
      if (tilt) tails.push(ev.surfaces.filter((s) => s.group === 'htail' || s.group === 'wing').map((s) => s.F[2]));
    }
  }
  // all ≠ none (the tilt-rotor wakes reach the wing), the one-sided selection is asymmetric
  const [all, none, , , one] = tails;
  assert.ok(all.some((x, i) => Math.abs(x - none[i]) > 1e-3), 'wakes change the surface loads');
  const iR = base.surfaces.filter((s) => s.group === 'htail' || s.group === 'wing').findIndex((s) => s.name === 'wing-R');
  const iL = base.surfaces.filter((s) => s.group === 'htail' || s.group === 'wing').findIndex((s) => s.name === 'wing-L');
  assert.ok(Math.abs(one[iR] - one[iL]) > 1e-3, `subset selection is honoured (wing-R ${one[iR]}, wing-L ${one[iL]})`);
  assert.ok(Math.abs(one[iR] - all[iR]) < 1e-12 && Math.abs(one[iL] - none[iL]) < 1e-12, 'only tilt-R reaches wing-R; wing-L then sees none');
});

test("F08 parent-wash policy: a nacelle sees its own rotor's slipstream ('all'); {exclude:['own']} removes exactly that", () => {
  const ph = createPhysics(base);
  const st = ph.initialState({ pos: [0, 0, -1000], rotorW: base.rotors.map(() => 550) });
  const cmd = { rotorOmegaCmd: Float64Array.from(st.rotorW), servoCmd: st.servo };
  const ev = ph.evaluate(st, cmd, ENV);
  const washAt = (p, sel, owner) => rotorWashVelocity(ev.rotorStates, p, resolveWashSelector(sel, base.rotors, owner));
  const ctx = { rho: ENV.rho, vBody: [0, 0, 0], omega: [0, 0, 0], windBody: [0, 0, 0], servoPos: st.servo, washAt };
  const nacs = base.bodies.filter((b) => Number.isInteger(b.rotor));
  assert.ok(nacs.length >= 4, 'nacelle / hub bodies carry their parent rotor');
  let dz = 0;
  for (const b of nacs) {
    const own = bodyDragForces([b], ctx), ex = bodyDragForces([{ ...b, washFrom: { exclude: ['own'] } }], ctx);
    const only = bodyDragForces([{ ...b, washFrom: ['own'] }], ctx), byId = bodyDragForces([{ ...b, washFrom: [b.rotor] }], ctx);
    assert.ok(own.F[2] > 0, `${b.name}: download in its own slipstream (${own.F[2].toFixed(4)} N)`);
    near(ex.F, [0, 0, 0], 1e-12, `${b.name}: hover, other wakes elsewhere: no load without its own`);
    near(only.F, byId.F, 0, `${b.name}: 'own' = parent rotor id`);
    near(only.F, own.F, 1e-12, `${b.name}: in hover only its own wake reaches it`);
    dz += own.F[2];
  }
  // the plant: the same model with the parent wash excluded loses exactly that download
  const mx = withSelectors(base, null, (b) => (Number.isInteger(b.rotor) ? { exclude: ['own'] } : b.washFrom));
  const evx = createPhysics(mx).evaluate(st, cmd, ENV);
  assert.ok(Math.abs(ev.Fbody[2] - evx.Fbody[2] - dz) < 1e-9, `plant download difference ${ev.Fbody[2] - evx.Fbody[2]} vs ${dz}`);
});

test("F08 no double counting: a rotor's inflow never contains its own (or any) wake", () => {
  const ph = createPhysics(base), { st, cmd } = transitionState(ph, base);
  const ev = ph.evaluate(st, cmd, ENV);
  // the same rotor with the others stopped: identical thrust (no wake is fed back into a rotor's inflow)
  const st2 = { ...st, rotorW: Float64Array.from(st.rotorW).map((w, i) => (i === 0 ? w : 0)) };
  const ev2 = ph.evaluate(st2, cmd, ENV);
  assert.equal(ev2.rotors[0].T, ev.rotors[0].T);
  // and equal to the isolated rotor in the free stream at its hub (momentum theory solves its own induced velocity)
  // hub velocity: ω = 0 and no servo motion → the airframe velocity v_O = v − ċ = v (the CG offset does not move)
  const r = base.rotors[0], { axis } = rotorAxisAndHub(r, st.servo);
  const vHub = st.vel.slice();
  const iso = rotorAero(r, st.rotorW[0], vHub, axis, ENV.rho, Infinity);
  assert.ok(Math.abs(iso.T - ev.rotors[0].T) < 1e-9 * Math.max(1, iso.T), `isolated ${iso.T} vs plant ${ev.rotors[0].T}`);
});

test('F08 mirror symmetry: mirrored state and mirrored selectors give mirrored surface and body loads', () => {
  const pairs = [['wing-R', 'wing-L'], ['htail-R', 'htail-L'], ['fin-R', 'fin-L']];
  const own = { 'wing-R': ['tilt-R', 'lift-R'], 'wing-L': ['tilt-L', 'lift-L'], 'htail-R': ['lift-R'], 'htail-L': ['lift-L'], 'fin-R': { exclude: ['tilt-L'] }, 'fin-L': { exclude: ['tilt-R'] } };
  for (const sel of [null, (s) => own[s.name]]) {
    const m = sel ? withSelectors(base, sel, (b) => (Number.isInteger(b.rotor) ? { exclude: ['own'] } : b.washFrom)) : base;
    const ph = createPhysics(m), { st, cmd } = transitionState(ph, m, 1.2, 12);
    const ev = ph.evaluate(st, cmd, ENV);
    const byName = new Map(ev.surfaces.map((s) => [s.name, s]));
    for (const [a, b] of pairs) {
      const A = byName.get(a), B = byName.get(b);
      near(B.F, mirV(A.F), 1e-9 * Math.max(1, norm(A.F)), `${a}/${b} F`);
      near(B.M, mirM(A.M), 1e-9 * Math.max(1, norm(A.M)), `${a}/${b} M`);
    }
    assert.ok(Math.abs(ev.Fbody[1]) < 1e-9 && Math.abs(ev.Mbody[0]) < 1e-9 && Math.abs(ev.Mbody[2]) < 1e-9, `symmetric total (${ev.Fbody[1]}, ${ev.Mbody[0]}, ${ev.Mbody[2]})`);
  }
  // a one-sided selection breaks the symmetry (the selector is really applied)
  const lop = withSelectors(base, (s) => (s.name === 'wing-L' ? 'none' : s.washFrom));
  const ph = createPhysics(lop), { st, cmd } = transitionState(ph, lop, 1.2, 12);
  const ev = ph.evaluate(st, cmd, ENV);
  const R = ev.surfaces.find((s) => s.name === 'wing-R'), L = ev.surfaces.find((s) => s.name === 'wing-L');
  assert.ok(norm(sub(L.F, mirV(R.F))) > 1e-4, 'one-sided wake selection is asymmetric');
});
