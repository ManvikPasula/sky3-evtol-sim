// Tests for src/physics/ground.js — penalty spring–damper gear with regularised Coulomb friction.
// Reference values: linear-oscillator theory (static deflection, overshoot, log decrement, damped
// period), Coulomb sliding kinematics (a = μg, s = v²/2μg), energy conservation, rigid-body statics.
// The dynamic tests integrate a local 6-DOF rigid body (gravity + gear only) with the project's RK4
// at the SPEC physics step dt = 2 ms, i.e. exactly the way model.js uses contactForces.
import test from 'node:test';
import assert from 'node:assert/strict';
import { contactForces, contactParamsFor, FRICTION_V_REG } from '../src/physics/ground.js';
import { rk4Step } from '../src/core/integrator.js';
import {
  G0, DEG, qFromEuler, qToEuler, qRotate, qRotateInv, qDerivative, qNormalize, vCross, vNorm,
} from '../src/core/math.js';

const near = (a, b, tol, msg = '') =>
  assert.ok(Math.abs(a - b) <= tol, `${msg} expected ${b}, got ${a} (tol ${tol})`);
const rel = (a, b, rtol, msg = '') =>
  assert.ok(Math.abs(a - b) <= rtol * Math.abs(b), `${msg} expected ${b}, got ${a} (rel tol ${rtol})`);

const DT = 0.002;

// ------------------------------------------------------------------ fixtures
/** Four gear points symmetric about the CG, h below it (body z), sized by contactParamsFor. */
function gear4({ m = 12, a = 0.3, b = 0.25, h = 0.2, defl = 0.015, zeta = 0.6, mu = 0.5 } = {}) {
  const { k, c } = contactParamsFor(m, 4, defl, zeta);
  return [
    { name: 'FL', pos: [a, -b, h], k, c, mu },
    { name: 'FR', pos: [a, b, h], k, c, mu },
    { name: 'RL', pos: [-a, -b, h], k, c, mu },
    { name: 'RR', pos: [-a, b, h], k, c, mu },
  ];
}

/** Minimal 6-DOF rigid body (diagonal inertia) acted on by gravity and the gear only. */
function makeBody(m, I, contacts) {
  const deriv = (t, x) => {
    const pos = [x[0], x[1], x[2]], vel = [x[3], x[4], x[5]];
    const q = qNormalize([x[6], x[7], x[8], x[9]]);
    const w = [x[10], x[11], x[12]];
    const g = contactForces(contacts, pos, q, vel, w);
    const aW = qRotate(q, g.F);
    const qd = qDerivative(q, w);
    const Iw = [I[0] * w[0], I[1] * w[1], I[2] * w[2]];
    const gyro = vCross(w, Iw);
    return Float64Array.of(
      vel[0], vel[1], vel[2],
      aW[0] / m, aW[1] / m, aW[2] / m + G0,
      qd[0], qd[1], qd[2], qd[3],
      (g.M[0] - gyro[0]) / I[0], (g.M[1] - gyro[1]) / I[1], (g.M[2] - gyro[2]) / I[2],
    );
  };
  const state = ({ pos = [0, 0, 0], vel = [0, 0, 0], q = [1, 0, 0, 0], omega = [0, 0, 0] }) =>
    Float64Array.of(...pos, ...vel, ...q, ...omega);
  function run(x, T, onStep) {
    const n = Math.round(T / DT);
    for (let i = 0; i < n; i++) {
      x = rk4Step(deriv, i * DT, x, DT);
      const qn = qNormalize([x[6], x[7], x[8], x[9]]);
      x[6] = qn[0]; x[7] = qn[1]; x[8] = qn[2]; x[9] = qn[3];
      if (onStep && onStep((i + 1) * DT, x) === false) break;
    }
    return x;
  }
  return { deriv, state, run };
}
const qOf = (x) => [x[6], x[7], x[8], x[9]];

// ------------------------------------------------------------------ pointwise law
test('single contact: N = max(0, k·pen + c·ṗen) along world −z, zero above ground, no adhesion', () => {
  const ct = [{ name: 'g', pos: [0, 0, 0.1], k: 2000, c: 50, mu: 0 }];
  // CG at z = −0.08 → gear point at z = +0.02 (2 cm penetration), sinking at 0.3 m/s
  let r = contactForces(ct, [0, 0, -0.08], [1, 0, 0, 0], [0, 0, 0.3], [0, 0, 0]);
  const N = 2000 * 0.02 + 50 * 0.3;
  near(r.normalTotal, N, 1e-9);
  near(r.F[0], 0, 1e-12); near(r.F[1], 0, 1e-12); near(r.F[2], -N, 1e-9);
  assert.equal(r.touching, true);
  near(r.maxPenetrationRate, 0.3, 1e-12);
  // contact on the CG vertical: no moment
  for (let i = 0; i < 3; i++) near(r.M[i], 0, 1e-12);
  // above the ground: nothing, not touching
  r = contactForces(ct, [0, 0, -0.2], [1, 0, 0, 0], [0, 0, 5], [0, 0, 0]);
  assert.equal(r.touching, false); assert.equal(r.normalTotal, 0); assert.equal(r.maxPenetrationRate, 0);
  assert.deepEqual(r.F, [0, 0, 0]);
  // fast rebound: k·pen + c·ṗen < 0 → clamped to 0 (damper must not pull the vehicle down)
  r = contactForces(ct, [0, 0, -0.08], [1, 0, 0, 0], [0, 0, -2], [0, 0, 0]);
  assert.equal(r.touching, true);
  assert.equal(r.normalTotal, 0);
  assert.deepEqual(r.F, [0, 0, 0]);
  near(r.maxPenetrationRate, -2, 1e-12);
});

test('point velocity includes R(ω×r); force converted world→body; moments are r × F about the CG', () => {
  const ct = [{ name: 'nose', pos: [0.5, 0.1, 0.3], k: 4000, c: 80, mu: 0.6 }];
  const q = qFromEuler(4 * DEG, -6 * DEG, 70 * DEG);
  const w = [0.3, -0.4, 0.2], v = [1.2, -0.7, 0.25];
  const pw = qRotate(q, ct[0].pos);
  const pos = [3, -2, -pw[2] + 0.012];                  // 12 mm penetration
  const det = [];
  const r = contactForces(ct, pos, q, v, w, det);
  // reference computation with math.js helpers
  const vp = v.map((x, i) => x + qRotate(q, vCross(w, ct[0].pos))[i]);
  const N = 4000 * 0.012 + 80 * vp[2];
  const vt = Math.hypot(vp[0], vp[1]);
  const fW = [-0.6 * N * vp[0] / Math.max(vt, FRICTION_V_REG), -0.6 * N * vp[1] / Math.max(vt, FRICTION_V_REG), -N];
  const fB = qRotateInv(q, fW);
  const mB = vCross(ct[0].pos, fB);
  for (let i = 0; i < 3; i++) { near(r.F[i], fB[i], 1e-9, `F${i}`); near(r.M[i], mB[i], 1e-9, `M${i}`); }
  near(r.normalTotal, N, 1e-9);
  near(r.maxPenetrationRate, vp[2], 1e-12);
  // details
  near(det[0].pen, 0.012, 1e-12); near(det[0].N, N, 1e-9);
  for (let i = 0; i < 3; i++) near(det[0].pWorld[i], pos[i] + pw[i], 1e-12);
  // friction is horizontal in the world and opposes the contact-point slip; magnitude μN when sliding
  near(det[0].Ft[2], 0, 0);
  assert.ok(det[0].Ft[0] * vp[0] + det[0].Ft[1] * vp[1] < 0);
  near(Math.hypot(det[0].Ft[0], det[0].Ft[1]), 0.6 * N, 1e-9);
  // regularised: below v_reg friction is viscous (∝ slip), so it vanishes at zero slip
  const slow = contactForces(ct, pos, [1, 0, 0, 0], [0.01, 0, 0], [0, 0, 0]);
  const Ns = slow.normalTotal;
  near(slow.F[0], -0.6 * Ns * 0.01 / FRICTION_V_REG, 1e-9);
  const still = contactForces(ct, pos, [1, 0, 0, 0], [0, 0, 0], [0, 0, 0]);
  near(still.F[0], 0, 1e-12); near(still.F[1], 0, 1e-12);
  // details entries are reused (no per-frame garbage)
  const d0 = det[0];
  contactForces(ct, pos, q, v, w, det);
  assert.equal(det[0], d0);
});

test('contactParamsFor: k = mg/(nδ), c = 2ζ√(km/n)', () => {
  const { k, c } = contactParamsFor(12, 4, 0.015, 0.6);
  rel(k, (12 * G0) / (4 * 0.015), 1e-12);
  // heave: ω_n = √(4k/m) = √(g/δ), ζ = 4c/(2 m ω_n)
  const wn = Math.sqrt((4 * k) / 12);
  rel(wn, Math.sqrt(G0 / 0.015), 1e-12);
  rel((4 * c) / (2 * 12 * wn), 0.6, 1e-12);
});

// ------------------------------------------------------------------ statics & heave dynamics
test('static deflection: resting CG sinks by mg/Σk and Σ N = mg (zero moment, any yaw)', () => {
  for (const [m, defl, psi] of [[12, 0.015, 0], [6.5, 0.02, 37 * DEG], [20, 0.01, -120 * DEG]]) {
    const ct = gear4({ m, defl });
    const sumK = ct.reduce((s, c) => s + c.k, 0);
    const body = makeBody(m, [0.8, 1.0, 1.6], ct);
    const q0 = qFromEuler(0, 0, psi);
    const zTouch = -0.2; // gear points (h = 0.2 below CG) just touching
    let x = body.run(body.state({ pos: [0, 0, zTouch], q: q0 }), 3.0);
    const sink = x[2] - zTouch;
    rel(sink, (m * G0) / sumK, 1e-4, `δ_static (m=${m})`);
    near(sink, defl, 1e-6 + 1e-4 * defl, 'equals design deflection');
    const r = contactForces(ct, [x[0], x[1], x[2]], qOf(x), [x[3], x[4], x[5]], [x[10], x[11], x[12]]);
    rel(r.normalTotal, m * G0, 1e-5, 'ΣN = mg');
    near(vNorm(r.M), 0, 1e-6 * m * G0, 'no net moment');
    // body is still level and has not drifted
    const e = qToEuler(qOf(x));
    near(e[0], 0, 1e-9); near(e[1], 0, 1e-9); near(e[2], psi, 1e-9);
    near(Math.hypot(x[0], x[1]), 0, 1e-9);
  }
});

test('heave settling: overshoot, damped period and log decrement match ζ, ω_n of the design', () => {
  // (a) design ζ = 0.6, set down at zero speed with gear just touching: step response of
  //     m z̈ + Σc ż + Σk z = mg → overshoot exp(−πζ/√(1−ζ²)) = 9.48 %, peak at t = π/ω_d.
  const m = 12, defl = 0.015;
  for (const zeta of [0.6, 0.3]) {
    const ct = gear4({ m, defl, zeta });
    const body = makeBody(m, [0.8, 1.0, 1.6], ct);
    const wn = Math.sqrt(G0 / defl), wd = wn * Math.sqrt(1 - zeta * zeta);
    let zMax = -Infinity, tMax = 0;
    body.run(body.state({ pos: [0, 0, -0.2] }), 1.0, (t, x) => {
      const z = x[2] + 0.2;
      if (z > zMax) { zMax = z; tMax = t; }
    });
    const OS = Math.exp((-Math.PI * zeta) / Math.sqrt(1 - zeta * zeta));
    near(zMax / defl - 1, OS, 0.003, `overshoot ζ=${zeta}`);
    near(tMax, Math.PI / wd, 1.5 * DT, `time to peak ζ=${zeta}`);
  }
  // (b) lightly damped (ζ = 0.15): free oscillation about equilibrium, log decrement between
  //     successive peaks Λ = 2πζ/√(1−ζ²) → ζ recovered within 2 %; period 2π/ω_d within 1 %.
  //     Amplitude (3 mm ≪ 15 mm deflection) keeps the gear in contact (linear regime).
  const zeta = 0.15;
  const ct = gear4({ m, defl, zeta });
  const body = makeBody(m, [0.8, 1.0, 1.6], ct);
  const zEq = -0.2 + defl;
  const peaks = [];
  let prev = 0, prev2 = 0;
  body.run(body.state({ pos: [0, 0, zEq], vel: [0, 0, 0.08] }), 1.5, (t, x) => {
    const y = x[2] - zEq;
    if (prev > prev2 && prev >= y && prev > 1e-5) peaks.push({ t: t - DT, y: prev });
    prev2 = prev; prev = y;
  });
  assert.ok(peaks.length >= 3, `${peaks.length} peaks`);
  const L = Math.log(peaks[0].y / peaks[1].y);
  const zetaFit = L / Math.sqrt(4 * Math.PI * Math.PI + L * L);
  rel(zetaFit, zeta, 0.02, 'ζ from log decrement');
  const wd = Math.sqrt(G0 / defl) * Math.sqrt(1 - zeta * zeta);
  rel(peaks[2].t - peaks[1].t, (2 * Math.PI) / wd, 0.01, 'damped period');
});

test('energy: with c = 0, μ = 0 a dropped body bounces back to its drop height (penalty spring conservative); damping only removes energy', () => {
  const m = 10;
  const mk = (zeta) => gear4({ m, zeta, mu: 0 });
  const h0 = 0.25;
  const run = (zeta) => {
    const ct = mk(zeta);
    const body = makeBody(m, [0.8, 1.0, 1.6], ct);
    let E0 = null, Emax = -Infinity, hitGround = false, apex = -Infinity, touchV = 0;
    const energy = (x) => {
      let pe = 0;
      for (const c of ct) {
        const pz = x[2] + qRotate(qOf(x), c.pos)[2];
        if (pz > 0) pe += 0.5 * c.k * pz * pz;
      }
      return 0.5 * m * (x[3] ** 2 + x[4] ** 2 + x[5] ** 2) - m * G0 * x[2] + pe;
    };
    body.run(body.state({ pos: [0, 0, -0.2 - h0] }), 0.8, (t, x) => {
      const E = energy(x);
      if (E0 === null) E0 = E;
      Emax = Math.max(Emax, E);
      const r = contactForces(ct, [x[0], x[1], x[2]], qOf(x), [x[3], x[4], x[5]], [0, 0, 0]);
      if (r.touching && !hitGround) { hitGround = true; touchV = r.maxPenetrationRate; }
      if (hitGround && !r.touching && x[5] < 0) apex = Math.max(apex, -(x[2] + 0.2));
      if (hitGround && x[5] >= 0 && apex > -Infinity) return false; // back at apex
    });
    return { E0, Emax, apex, touchV };
  };
  const el = run(0);
  rel(el.touchV, Math.sqrt(2 * G0 * h0), 0.01, 'touchdown sink rate = √(2gh) (maxPenetrationRate)');
  rel(el.apex, h0, 0.005, 'elastic rebound height');
  assert.ok(el.Emax - el.E0 < 1e-4 * el.E0 + 1e-6, 'no energy gain');
  const dm = run(0.6);
  assert.ok(dm.apex < 0.1 * h0, `damped rebound ${dm.apex}`);
});

// ------------------------------------------------------------------ friction
test('friction (isolated): slider decelerates at μg, stops in v²/(2μg), speed decays monotonically, never reverses', () => {
  // Gear points at CG height (r_z = 0): friction has no pitching lever arm, so the sliding motion is
  // governed by friction alone: v̇ = −μg (|v| > v_reg), v̇ = −(μg/v_reg) v below. RK4 at dt = 2 ms
  // must give a monotone decay with no sign reversal (see ground.js header: R(z) > 0).
  for (const mu of [0.3, 0.6, 1.0, 1.5]) {
    const m = 12;
    const ct = gear4({ m, mu, h: 0 });
    const body = makeBody(m, [0.8, 1.0, 1.6], ct);
    const v0 = 4, dir = [Math.cos(30 * DEG), Math.sin(30 * DEG)];
    let x = body.state({ pos: [0, 0, 0.015], vel: [v0 * dir[0], v0 * dir[1], 0], q: qFromEuler(0, 0, 10 * DEG) });
    let prevV = v0, reversed = false, increased = false, tA = null, tB = null, stopT = null;
    const vA = 3, vB = 1;
    x = body.run(x, 3.0, (t, s) => {
      const along = s[3] * dir[0] + s[4] * dir[1];
      const vh = Math.hypot(s[3], s[4]);
      if (along < 0) reversed = true;
      if (vh > prevV) increased = true;
      if (tA === null && vh <= vA) tA = t;
      if (tB === null && vh <= vB) tB = t;
      if (stopT === null && vh < 1e-4) stopT = t;
      prevV = vh;
    });
    assert.ok(!reversed, `μ=${mu}: velocity reversed`);
    assert.ok(!increased, `μ=${mu}: speed increased`);
    // Coulomb phase: constant deceleration μg (ΣN = mg on level ground)
    rel((vA - vB) / (tB - tA), mu * G0, 0.005, `deceleration μ=${mu}`);
    // stopping distance: v0²/(2μg) + regularised tail (≈ v_reg²/(2μg) extra) → 0.5 % + 1 mm
    const sStop = (v0 * v0) / (2 * mu * G0);
    near(Math.hypot(x[0], x[1]), sStop, 0.005 * sStop + 0.001, `stop distance μ=${mu}`);
    near(Math.abs(x[0] * dir[1] - x[1] * dir[0]), 0, 1e-9, 'straight path');
    // Coulomb stop time v0/(μg) plus a few viscous time constants v_reg/(μg)
    assert.ok(stopT !== null && stopT < v0 / (mu * G0) + 12 * FRICTION_V_REG / (mu * G0), `μ=${mu}: comes to rest`);
  }
});

test('friction (real gear below the CG): μg braking, straight path, contact slip never reverses while sliding', () => {
  // Gear 0.2 m below the CG: braking also pitches the nose down (friction below the CG) and loads
  // the front gear. When the vehicle stops, the compressed front springs rock it back: the CG then
  // moves backward by ≈ h·Δθ (a few mm) — physical rocking, not friction reversal (with true static
  // friction the CG would rock back the same way). We therefore check the contact-point slip.
  for (const mu of [0.3, 0.6, 1.0]) {
    const m = 12;
    const ct = gear4({ m, mu });
    const body = makeBody(m, [0.8, 1.0, 1.6], ct);
    const v0 = 4, dir = [Math.cos(30 * DEG), Math.sin(30 * DEG)];
    let x = body.state({ pos: [0, 0, -0.2 + 0.015], vel: [v0 * dir[0], v0 * dir[1], 0], q: qFromEuler(0, 0, 10 * DEG) });
    let slipReversed = false, sliding = true, tA = null, tB = null, maxPitch = 0, sMax = 0;
    const vA = 3, vB = 1;
    x = body.run(x, 4.0, (t, s) => {
      const q = qOf(s), w = [s[10], s[11], s[12]];
      const vh = Math.hypot(s[3], s[4]);
      if (vh <= FRICTION_V_REG) sliding = false;   // sliding phase ends; rock-back follows
      for (const c of ct) {
        const vp = qRotate(q, vCross(w, c.pos));
        const slip = (s[3] + vp[0]) * dir[0] + (s[4] + vp[1]) * dir[1];
        if (sliding && slip < 0) slipReversed = true;
      }
      if (tA === null && vh <= vA) tA = t;
      if (tB === null && vh <= vB) tB = t;
      maxPitch = Math.min(maxPitch, qToEuler(q)[1]);
      sMax = Math.max(sMax, s[0] * dir[0] + s[1] * dir[1]);
    });
    assert.ok(!slipReversed, `μ=${mu}: contact slip reversed while sliding`);
    rel((vA - vB) / (tB - tA), mu * G0, 0.02, `deceleration μ=${mu}`);
    const sStop = (v0 * v0) / (2 * mu * G0);
    const sEnd = x[0] * dir[0] + x[1] * dir[1];
    near(sMax, sStop, 0.02 * sStop + 0.01, `stop distance μ=${mu}`);
    assert.ok(sMax - sEnd < 0.01, `μ=${mu}: rock-back ${(sMax - sEnd) * 1000} mm`);
    // slide direction is 20° off the body axis and roll/pitch gear stiffness differ (Σkb² ≠ Σka²), so
    // the braking rock happens about a skewed axis: sub-millimetre lateral CG shift is physical
    near(Math.abs(x[0] * dir[1] - x[1] * dir[0]), 0, 1e-3, 'no lateral drift');
    // nose-down pitch while braking: quasi-static estimate θ ≈ −μ m g h / (k_θ), k_θ = Σ k a² (pitch stiffness)
    const kTheta = ct.reduce((acc, c) => acc + c.k * c.pos[0] ** 2, 0);
    near(maxPitch, (-mu * m * G0 * 0.2) / kTheta, 0.35 * (mu * m * G0 * 0.2) / kTheta, `braking pitch μ=${mu}`);
    const e = qToEuler(qOf(x));
    near(e[1], 0, 1e-3, 'ends level');
    near(Math.hypot(x[3], x[4]), 0, 1e-3, 'at rest');
  }
});

test('friction on a slope-free parked vehicle with a small push force: creep bounded by v_reg', () => {
  // a 10 N horizontal push (< μmg = 58.8 N) produces only a regularisation creep v = v_reg·F/(μN)
  const m = 12, mu = 0.5;
  const ct = gear4({ m, mu });
  const Fpush = 10;
  const body = makeBody(m, [0.8, 1.0, 1.6], ct);
  const deriv = (t, x) => {
    const d = body.deriv(t, x);
    d[3] += Fpush / m;
    return d;
  };
  let x = body.state({ pos: [0, 0, -0.185] });
  for (let i = 0; i < 1000; i++) x = rk4Step(deriv, i * DT, x, DT);
  rel(x[3], (FRICTION_V_REG * Fpush) / (mu * m * G0), 0.02, 'creep speed');
});

// ------------------------------------------------------------------ attitude restoring moments
test('tilted touchdown: low-side gear produces a restoring moment (roll and pitch) and the body levels', () => {
  const m = 12;
  const ct = gear4({ m });
  // statically: right wing down (φ > 0) → right gear touches → rolling moment L < 0 (roll left)
  for (const [phi, theta, axis, expectSign] of [
    [6 * DEG, 0, 0, -1], [-6 * DEG, 0, 0, +1],   // roll
    [0, -5 * DEG, 1, +1], [0, 5 * DEG, 1, -1],   // nose down → front gear → nose-up moment, and v.v.
  ]) {
    const q = qFromEuler(phi, theta, 25 * DEG);
    let zLow = -Infinity;
    for (const c of ct) zLow = Math.max(zLow, qRotate(q, c.pos)[2]);
    const pos = [0, 0, -zLow + 0.005]; // lowest gear 5 mm into the ground
    const r = contactForces(ct, pos, q, [0, 0, 0.5], [0, 0, 0]);
    assert.ok(r.touching);
    assert.equal(Math.sign(r.M[axis]), expectSign, `φ=${phi / DEG} θ=${theta / DEG} axis ${axis}`);
    // the touching pair is symmetric about the other axis → no cross-axis moment
    near(r.M[1 - axis], 0, 1e-9 * Math.abs(r.M[axis]), 'cross-axis moment');
    // magnitude: vertical force ΣN on the touching pair, whose horizontal lever arm about the CG is
    // arm·cos(tilt) − h·sin|tilt| (the gear sit h = 0.2 m below the CG and swing toward the low side)
    const arm = axis === 0 ? 0.25 : 0.3, tilt = Math.abs(axis === 0 ? phi : theta);
    near(Math.abs(r.M[axis]), r.normalTotal * (arm * Math.cos(tilt) - 0.2 * Math.sin(tilt)), 1e-9 * r.normalTotal, 'moment magnitude');
  }
  // dynamically: drop with 8° roll and −5° pitch at 1 m/s sink → settles level on all four gear
  const body = makeBody(m, [0.6, 0.9, 1.4], ct);
  const q0 = qFromEuler(8 * DEG, -5 * DEG, 0);
  let zLow = -Infinity;
  for (const c of ct) zLow = Math.max(zLow, qRotate(q0, c.pos)[2]);
  let firstM = null;
  const x = body.run(body.state({ pos: [0, 0, -zLow - 0.01], vel: [0, 0, 1.0], q: q0 }), 3.0, (t, s) => {
    const r = contactForces(ct, [s[0], s[1], s[2]], qOf(s), [s[3], s[4], s[5]], [s[10], s[11], s[12]]);
    if (r.touching && firstM === null) firstM = r.M;
  });
  assert.ok(firstM[0] < 0, 'first contact on the right gear rolls left');
  const e = qToEuler(qOf(x));
  near(e[0], 0, 1e-4, 'roll levelled'); near(e[1], 0, 1e-4, 'pitch levelled');
  const r = contactForces(ct, [x[0], x[1], x[2]], qOf(x), [x[3], x[4], x[5]], [x[10], x[11], x[12]]);
  assert.equal(r.nTouching, 4);
  rel(r.normalTotal, m * G0, 1e-3);
});

test('performance: contactForces is allocation-light and fast (4 contacts)', () => {
  const ct = gear4();
  const q = qFromEuler(0.02, -0.03, 1.0);
  const N = 200000;
  let acc = 0;
  const t0 = performance.now();
  for (let i = 0; i < N; i++) acc += contactForces(ct, [0, 0, -0.19 + (i % 5) * 1e-4], q, [1, 0, 0.1], [0.1, 0, 0]).normalTotal;
  const us = ((performance.now() - t0) * 1000) / N;
  assert.ok(acc > 0);
  assert.ok(us < 2, `${us.toFixed(3)} µs per call`);
});

// ------------------------------------------------------------------ review additions: yaw mode
/** Four gear points at radius r on the diagonals, at CG height (no pitch/roll coupling). */
function gearRing({ m, r, mu, vReg }) {
  const { k, c } = contactParamsFor(m, 4, 0.015, 0.6);
  const a = r / Math.SQRT2;
  return [[a, a], [a, -a], [-a, a], [-a, -a]].map(([x, y], i) => ({ name: `g${i}`, pos: [x, y, 0], k, c, mu, ...(vReg ? { vReg } : {}) }));
}

test('yaw spin-down: Coulomb torque gives ω̇ = −μ m g r / I_zz exactly, monotone stop without reversal', () => {
  // Statically settled (pen = δ_s, N = mg/4 each), spinning about the vertical: every contact slides
  // tangentially at ω r (> v_reg while ω > v_reg/r), friction μN opposes it → constant torque μ m g r.
  // RK4 integrates a constant-torque phase exactly.
  for (const [mu, r] of [[0.5, 0.39], [1.0, 0.3]]) {
    const m = 12, I = [0.8, 1.0, 1.6];
    const ct = gearRing({ m, r, mu });
    const body = makeBody(m, I, ct);
    const w0 = 2.0, alpha = (mu * m * G0 * r) / I[2];
    let reversed = false, increased = false, prev = w0, wAt = null;
    const tCheck = 0.05;   // still in the Coulomb phase: ω(t) = w0 − α t > v_reg/r
    assert.ok(w0 - alpha * tCheck > FRICTION_V_REG / r);
    const x = body.run(body.state({ pos: [0, 0, 0.015], omega: [0, 0, w0] }), 1.0, (t, s) => {
      if (Math.abs(t - tCheck) < DT / 2) wAt = s[12];
      if (s[12] < 0) reversed = true;
      if (s[12] > prev + 1e-15) increased = true;
      prev = s[12];
    });
    rel(w0 - wAt, alpha * tCheck, 1e-6, `Coulomb yaw deceleration μ=${mu}`);
    assert.ok(!reversed && !increased, `μ=${mu}: monotone, no reversal`);
    near(x[12], 0, 1e-9, 'at rest');
    near(Math.hypot(x[0], x[1]), 0, 1e-9, 'CG did not translate');
  }
});

test('viscous-regime stability criterion dt·(μg/v_reg)·max(1, m r²/I) < 2.785: wide gear creeps unless vReg is raised', () => {
  // Wide gear, small yaw inertia (e.g. tailsitter standing on wing/fin tips): m r²/I = 24, μ = 1
  // → z = dt·μg/v_reg·24 ≈ 9.4 ≫ 2.785 with the default v_reg: RK4 cannot bring the slip to rest and
  // the body keeps turning at ≈ v_reg/r (non-physical). The header's recommended per-contact
  // vReg ≥ dt·μg·(m r²/I)/2.5 restores a clean, monotone stop.
  const m = 12, I = [0.5, 0.5, 0.5], r = 1.0, mu = 1.0;
  const z = (DT * mu * G0 * (m * r * r)) / (FRICTION_V_REG * I[2]);
  assert.ok(z > 2.785);
  const spin = (vReg) => {
    const body = makeBody(m, I, gearRing({ m, r, mu, vReg }));
    let reversed = false;
    const x = body.run(body.state({ pos: [0, 0, 0.015], omega: [0, 0, 1.0] }), 2.0, (t, s) => { if (s[12] < -1e-12) reversed = true; });
    return { wEnd: x[12], reversed };
  };
  const bad = spin(undefined);
  assert.ok(bad.wEnd > 0.5 * FRICTION_V_REG / r, `default v_reg: spurious creep ${bad.wEnd} rad/s (documents the limit)`);
  const vReg = (DT * mu * G0 * (m * r * r)) / I[2] / 2.5;
  const good = spin(vReg);
  near(good.wEnd, 0, 1e-9, 'raised vReg: comes to rest');
  assert.ok(!good.reversed, 'no reversal');
  // the override is per contact and does not change the Coulomb (sliding) law
  const ct = gearRing({ m, r: 0.3, mu: 0.5, vReg: 0.2 });
  const fast = contactForces(ct, [0, 0, 0.015], [1, 0, 0, 0], [3, 0, 0], [0, 0, 0]);
  rel(-fast.F[0], 0.5 * fast.normalTotal, 1e-12, 'μN when |v_t| > vReg');
  const slow = contactForces(ct, [0, 0, 0.015], [1, 0, 0, 0], [0.1, 0, 0], [0, 0, 0]);
  rel(-slow.F[0], 0.5 * slow.normalTotal * (0.1 / 0.2), 1e-12, 'viscous below vReg');
});
