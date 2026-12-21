// Tests for src/control/attitude.js
//
// Plant used for the closed-loop tests: ideal rigid body with an INDI-like inner loop, i.e. the
// angular acceleration follows the commanded α_des through a first-order actuator lag,
//     α̇ = (α_des − α)/τ_act,  ω̇ = α,  q̇ = ½ q ⊗ [0, ω]   (exact exponential map per step),
// physics at 500 Hz, controller at 250 Hz (SPEC §0 rates).
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  AttitudeController, attitudeFromThrustAndYaw, eulerToQuat, quatToEuler, attitudeErrorAngles,
} from '../src/control/attitude.js';
import {
  DEG, qFromEuler, qToEuler, qRotate, qRotateInv, qMul, qConj, qFromAxisAngle, qNormalize, vNorm, wrapPi,
} from '../src/core/math.js';
import { createRng } from '../src/core/rng.js';

// gains as used by controller.js (DEFAULT_CONTROL in vtol.js), copied here as a fixture
const MC = { kAtt: [5, 5, 2.5], kRate: [12, 12, 6], rateMax: [200 * DEG, 200 * DEG, 90 * DEG], yawWeight: 0.4 };

function randomQuat(r) { // Shoemake (1992): uniform on SO(3)
  const u1 = r.next(), u2 = r.next(), u3 = r.next();
  const a = Math.sqrt(1 - u1), b = Math.sqrt(u1);
  return [a * Math.sin(2 * Math.PI * u2), a * Math.cos(2 * Math.PI * u2), b * Math.sin(2 * Math.PI * u3), b * Math.cos(2 * Math.PI * u3)];
}
const qDist = (a, b) => { // rotation angle between two attitudes (rad)
  const e = qMul(qConj(a), b);
  return 2 * Math.acos(Math.min(1, Math.abs(e[0])));
};
const sameRot = (a, b, tol) => Math.min(
  Math.max(...a.map((x, i) => Math.abs(x - b[i]))),
  Math.max(...a.map((x, i) => Math.abs(x + b[i]))),
) < tol;
const vMaxDiff = (a, b) => Math.max(...a.map((x, i) => Math.abs(x - b[i])));

/** Closed-loop simulation; returns history and final state. */
function simulate(ctrl, q0, qSp, { T = 10, tau = 0.03, omega0 = [0, 0, 0], dt = 0.002, ctrlEvery = 2, log = 0, yawRateFF = 0 } = {}) {
  let q = q0.slice();
  const w = omega0.slice(), a = [0, 0, 0];
  let ad = [0, 0, 0];
  const hist = [];
  let maxW = [0, 0, 0], maxWsp = [0, 0, 0], finite = true;
  const n = Math.round(T / dt);
  for (let i = 0; i < n; i++) {
    if (i % ctrlEvery === 0) {
      const wsp = ctrl.rateSetpoint(q, qSp, yawRateFF);
      ad = ctrl.angularAccelSetpoint(w, wsp);
      for (let k = 0; k < 3; k++) maxWsp[k] = Math.max(maxWsp[k], Math.abs(wsp[k]));
      if (log && i % (log * ctrlEvery) === 0) hist.push({ t: i * dt, tilt: ctrl.tiltErr, yaw: ctrl.yawErr, err: qDist(q, qSp), q: q.slice(), w: w.slice() });
      if (!wsp.every(Number.isFinite) || !ad.every(Number.isFinite)) finite = false;
    }
    for (let k = 0; k < 3; k++) {
      a[k] += tau > 0 ? (ad[k] - a[k]) * (1 - Math.exp(-dt / tau)) : ad[k] - a[k];
      w[k] += a[k] * dt;
      maxW[k] = Math.max(maxW[k], Math.abs(w[k]));
    }
    const th = vNorm(w) * dt;
    if (th > 0) {
      const s = Math.sin(th / 2) / (vNorm(w));
      q = qNormalize(qMul(q, [Math.cos(th / 2), w[0] * s, w[1] * s, w[2] * s]));
    }
  }
  return { q, w, hist, maxW, maxWsp, finite, err: qDist(q, qSp) };
}

// ------------------------------------------------------------------ attitudeFromThrustAndYaw
test('attitudeFromThrustAndYaw reproduces qFromEuler(φ,θ,ψ) for |φ|,|θ| < 90° (Euler-yaw semantics)', () => {
  const r = createRng(3);
  for (let n = 0; n < 1000; n++) {
    const phi = (r.next() * 2 - 1) * 89.5 * DEG, theta = (r.next() * 2 - 1) * 89.5 * DEG, psi = (r.next() * 2 - 1) * Math.PI;
    const qE = qFromEuler(phi, theta, psi);
    const mag = 0.1 + 20 * r.next(); // any magnitude
    const f = qRotate(qE, [0, 0, -1]).map((x) => x * mag);
    const q = attitudeFromThrustAndYaw(f, psi);
    assert.ok(sameRot(q, qE, 1e-9), `case ${n}: φ=${phi / DEG} θ=${theta / DEG} ψ=${psi / DEG}`);
  }
  // level thrust → pure heading; yaw wraps
  assert.ok(sameRot(attitudeFromThrustAndYaw([0, 0, -9.8], 3 * Math.PI), qFromEuler(0, 0, Math.PI), 1e-12));
});

test('attitudeFromThrustAndYaw maps the thrust axis exactly onto f for any f, yaw and thrust axis', () => {
  const r = createRng(4);
  const axes = [[0, 0, -1], [1, 0, 0], [0.6, 0, -0.8]];
  for (let n = 0; n < 3000; n++) {
    const f = [r.normal(), r.normal(), r.normal()];
    const psi = (r.next() * 2 - 1) * 4;
    const ax = n < 2400 ? axes[n % 3] : qRotate(randomQuat(r), [1, 0, 0]);
    const q = attitudeFromThrustAndYaw(f, psi, ax);
    assert.ok(q.every(Number.isFinite));
    assert.ok(Math.abs(Math.hypot(...q) - 1) < 1e-12);
    const fn = vNorm(f);
    const got = qRotate(q, ax).map((x) => x / vNorm(ax));
    assert.ok(vMaxDiff(got, f.map((x) => x / fn)) < 1e-11, `axis not mapped, case ${n}`);
    // heading semantics for t = [0,0,−1], upright and body x not near vertical: Euler yaw = ψ
    if (ax === axes[0] && f[2] < 0) {
      const bx = qRotate(q, [1, 0, 0]);
      if (Math.abs(bx[2]) < 0.99) {
        const e = qToEuler(q);
        assert.ok(Math.abs(wrapPi(e[2] - psi)) < 1e-9, `yaw ${e[2]} vs ${psi}`);
      }
    }
  }
});

test('attitudeFromThrustAndYaw: degenerate and near-singular inputs give well-defined attitudes', () => {
  const psi = 0.6, xC = [Math.cos(psi), Math.sin(psi), 0], yC = [-Math.sin(psi), Math.cos(psi), 0];
  const ok = (q, f) => {
    assert.ok(q.every(Number.isFinite) && Math.abs(Math.hypot(...q) - 1) < 1e-12);
    if (f) assert.ok(vMaxDiff(qRotate(q, [0, 0, -1]), f.map((x) => x / vNorm(f))) < 1e-9);
  };
  // zero / NaN thrust → level, heading ψ
  for (const f of [[0, 0, 0], [NaN, 0, 1], [Infinity, 0, 0]]) {
    const q = attitudeFromThrustAndYaw(f, psi);
    ok(q, null);
    assert.ok(sameRot(q, qFromEuler(0, 0, psi), 1e-12));
  }
  // non-finite yaw → treated as 0
  assert.ok(sameRot(attitudeFromThrustAndYaw([0, 0, -1], NaN), [1, 0, 0, 0], 1e-12));
  // fully inverted: thrust straight down → roll 180°, nose still toward ψ
  const qi = attitudeFromThrustAndYaw([0, 0, 5], psi);
  ok(qi, [0, 0, 5]);
  assert.ok(vMaxDiff(qRotate(qi, [1, 0, 0]), xC) < 1e-12);
  // horizontal thrust exactly perpendicular to the heading (b ∥ ±y_C) and tiny perturbations of it
  for (const s of [1, -1]) {
    for (const eps of [0, 1e-15, 1e-12, 1e-9, -1e-9, 1e-6]) {
      for (const pert of [[0, 0, eps], [eps * xC[0], eps * xC[1], 0], [eps, -eps, eps]]) {
        const f = [s * yC[0] + pert[0], s * yC[1] + pert[1], pert[2]];
        const q = attitudeFromThrustAndYaw(f, psi);
        ok(q, f);
      }
    }
    // exact singular point: body x = heading direction
    const q0 = attitudeFromThrustAndYaw([s * yC[0], s * yC[1], 0], psi);
    assert.ok(vMaxDiff(qRotate(q0, [1, 0, 0]), xC) < 1e-12);
  }
  // horizontal thrust pointing aft (pitched up 90°): continuous from the upright side → nose up
  const qa = attitudeFromThrustAndYaw([-xC[0], -xC[1], 0], psi);
  ok(qa, [-xC[0], -xC[1], 0]);
  assert.ok(vMaxDiff(qRotate(qa, [1, 0, 0]), [0, 0, -1]) < 1e-12);
  const qb = attitudeFromThrustAndYaw([-xC[0], -xC[1], -1e-9], psi);
  assert.ok(qDist(qa, qb) < 1e-6, 'should be continuous from the upright side');
});

test('attitudeFromThrustAndYaw is Lipschitz-continuous away from the documented singular set', () => {
  const r = createRng(5);
  let worst = 0;
  for (let n = 0; n < 2000; n++) {
    const f = [r.normal(), r.normal(), -Math.abs(r.normal()) - 0.05];
    const psi = (r.next() * 2 - 1) * Math.PI;
    const fn = f.map((x) => x / vNorm(f));
    const yC = [-Math.sin(psi), Math.cos(psi), 0];
    if (Math.abs(fn[0] * yC[0] + fn[1] * yC[1]) > 0.95 || -fn[2] < 0.05) continue;
    const q1 = attitudeFromThrustAndYaw(fn, psi);
    const d = [r.normal(), r.normal(), r.normal()].map((x) => x * 1e-7);
    const q2 = attitudeFromThrustAndYaw([fn[0] + d[0], fn[1] + d[1], fn[2] + d[2]], psi + 1e-7 * r.normal());
    worst = Math.max(worst, qDist(q1, q2) / (vNorm(d) + 1e-7));
  }
  assert.ok(worst < 50, `local Lipschitz constant ${worst}`);
});

test('tailsitter thrust axis [1,0,0]: hover is nose-up, belly toward ψ, consistent with controller.js', () => {
  const r = createRng(6);
  for (const psi of [0, 0.7, -2.5, Math.PI]) {
    const q = attitudeFromThrustAndYaw([0, 0, -1], psi, [1, 0, 0]);
    assert.ok(vMaxDiff(qRotate(q, [1, 0, 0]), [0, 0, -1]) < 1e-12, 'nose must point up');
    assert.ok(vMaxDiff(qRotate(q, [0, 0, 1]), [Math.cos(psi), Math.sin(psi), 0]) < 1e-12, 'belly toward heading');
    assert.ok(sameRot(q, qFromEuler(0, Math.PI / 2, psi), 1e-12));
    // Euler pitch of the hover attitude is +90°
    assert.ok(Math.abs(qToEuler(q)[1] - Math.PI / 2) < 1e-6);
  }
  // tilted thrust: identical to the composition controller.js uses
  const Ry90 = qFromAxisAngle([0, 1, 0], Math.PI / 2);
  for (let n = 0; n < 200; n++) {
    const f = [r.normal() * 0.3, r.normal() * 0.3, -1];
    const psi = (r.next() * 2 - 1) * Math.PI;
    const q = attitudeFromThrustAndYaw(f, psi, [1, 0, 0]);
    assert.ok(sameRot(q, qMul(attitudeFromThrustAndYaw(f, psi), Ry90), 1e-12));
    assert.ok(vMaxDiff(qRotate(q, [1, 0, 0]), f.map((x) => x / vNorm(f))) < 1e-12);
  }
  // the front transition qFromEuler(0, θ, ψ), θ: 90° → 0, ends with the nose toward ψ
  const psi = 1.1;
  assert.ok(vMaxDiff(qRotate(qFromEuler(0, 0, psi), [1, 0, 0]), [Math.cos(psi), Math.sin(psi), 0]) < 1e-12);
  assert.ok(qDist(attitudeFromThrustAndYaw([0, 0, -1], psi, [1, 0, 0]), qFromEuler(0, 0, psi)) - Math.PI / 2 < 1e-12);
});

test('Euler helpers round-trip', () => {
  const q = eulerToQuat(0.1, -0.2, 2.9);
  const e = quatToEuler(q);
  assert.ok(Math.abs(e[0] - 0.1) < 1e-12 && Math.abs(e[1] + 0.2) < 1e-12 && Math.abs(e[2] - 2.9) < 1e-12);
});

// ------------------------------------------------------------------ rate setpoint law
test('rateSetpoint: zero at the setpoint, K_att·δ for small errors (yaw-weight compensated), limits', () => {
  const ac = new AttitudeController(MC);
  const r = createRng(7);
  for (let n = 0; n < 200; n++) {
    const q = randomQuat(r);
    assert.ok(vNorm(ac.rateSetpoint(q, q)) < 1e-12);
    // small body-frame rotation δ: qSp = q ⊗ exp(δ/2) → ω_sp = K ⊙ δ + O(|δ|²)
    const dlt = [r.normal(), r.normal(), r.normal()].map((x) => x * 1e-4);
    const qSp = qMul(q, qFromAxisAngle(dlt, vNorm(dlt)));
    const w = ac.rateSetpoint(q, qSp);
    for (let k = 0; k < 3; k++) assert.ok(Math.abs(w[k] - MC.kAtt[k] * dlt[k]) < 2e-7, `axis ${k}: ${w[k]} vs ${MC.kAtt[k] * dlt[k]}`);
  }
  // large errors: each component within its limit, limit reached for a 90° yaw error
  for (let n = 0; n < 500; n++) {
    const w = ac.rateSetpoint(randomQuat(r), randomQuat(r));
    for (let k = 0; k < 3; k++) assert.ok(Math.abs(w[k]) <= MC.rateMax[k] + 1e-15);
  }
  const wy = ac.rateSetpoint([1, 0, 0, 0], qFromEuler(0, 0, Math.PI / 2));
  assert.ok(Math.abs(wy[2] - MC.rateMax[2]) < 1e-12 && Math.abs(wy[0]) < 1e-12 && Math.abs(wy[1]) < 1e-12);
  // pure-yaw error: ω_z = (k_z/w_y)·2 sin(w_y ψ/2) (PX4 yaw-weight law) — check unsaturated value
  const ac2 = new AttitudeController({ ...MC, rateMax: [10, 10, 10] });
  const psi = 2.0;
  const wz = ac2.rateSetpoint([1, 0, 0, 0], qFromEuler(0, 0, psi))[2];
  assert.ok(Math.abs(wz - (2.5 / 0.4) * 2 * Math.sin(0.4 * psi / 2)) < 1e-12);
  // pure tilt error: unaffected by the yaw weight
  const qT = qFromEuler(0.5, 0, 0);
  assert.ok(Math.abs(ac2.rateSetpoint([1, 0, 0, 0], qT)[0] - 5 * 2 * Math.sin(0.25)) < 1e-12);
});

test('rateSetpoint: yaw-rate feed-forward is a world-z rotation expressed in body axes', () => {
  const ac = new AttitudeController({ ...MC, rateMax: [10, 10, 10] });
  const r = createRng(8);
  for (let n = 0; n < 100; n++) {
    const q = randomQuat(r);
    const ff = r.normal();
    const w = ac.rateSetpoint(q, q, ff);
    const expect = qRotateInv(q, [0, 0, ff]);
    assert.ok(vMaxDiff(w, expect) < 1e-12);
  }
  // coordinated turn bookkeeping: level, roll φ ⇒ body rates (0, ψ̇ sinφ, ψ̇ cosφ)
  const phi = 0.4;
  const w = ac.rateSetpoint(qFromEuler(phi, 0, 0), qFromEuler(phi, 0, 0), 0.3);
  assert.ok(vMaxDiff(w, [0, 0.3 * Math.sin(phi), 0.3 * Math.cos(phi)]) < 1e-12);
});

test('angularAccelSetpoint: α = K_rate(ω_sp − ω) + ω̇_ff, optional limits', () => {
  const ac = new AttitudeController(MC);
  const a = ac.angularAccelSetpoint([0.1, -0.2, 0.3], [0.5, 0.5, -0.5], [1, 2, 3]);
  assert.ok(vMaxDiff(a, [12 * 0.4 + 1, 12 * 0.7 + 2, 6 * -0.8 + 3]) < 1e-12);
  const b = new AttitudeController({ ...MC, alphaMax: [5, 5, 1] }).angularAccelSetpoint([0, 0, 0], [1, -1, 1]);
  assert.deepEqual(b, [5, -5, 1]);
});

test('linear small-step response matches the analytic 2nd-order cascade (ω_n² = k_att·k_rate, 2ζω_n = k_rate)', () => {
  // No actuator lag, controller every 0.5 ms step: θ'' = k_r (k_a (θ_sp − θ) − θ')
  const ka = 5, kr = 12;
  const ac = new AttitudeController({ kAtt: ka, kRate: kr, rateMax: 100, yawWeight: 1 });
  const th0 = 1 * DEG;
  const res = simulate(ac, [1, 0, 0, 0], qFromEuler(th0, 0, 0), { T: 1.5, tau: 0, dt: 0.0005, ctrlEvery: 1, log: 20 });
  const wn = Math.sqrt(ka * kr), z = kr / (2 * wn), wd = wn * Math.sqrt(1 - z * z);
  let worst = 0;
  for (const h of res.hist) {
    const t = h.t;
    const yAn = 1 - Math.exp(-z * wn * t) * (Math.cos(wd * t) + (z / Math.sqrt(1 - z * z)) * Math.sin(wd * t));
    const y = qToEuler(h.q)[0] / th0;
    worst = Math.max(worst, Math.abs(y - yAn));
  }
  assert.ok(worst < 3e-3, `max deviation from analytic step response ${worst}`);
});

test('10° attitude step meets the hover handling targets of research note 06 §5 (with 30 ms actuator lag)', () => {
  const ac = new AttitudeController(MC);
  const step = 10 * DEG;
  const res = simulate(ac, [1, 0, 0, 0], qFromEuler(0, step, 0), { T: 2, tau: 0.03, log: 1 });
  const y = res.hist.map((h) => ({ t: h.t, v: qToEuler(h.q)[1] / step }));
  const t10 = y.find((p) => p.v >= 0.1).t, t90 = y.find((p) => p.v >= 0.9).t;
  const os = Math.max(...y.map((p) => p.v)) - 1;
  let tSettle = 0;
  for (const p of y) if (Math.abs(p.v - 1) > 0.02) tSettle = p.t;
  console.log(`    10° pitch step: rise ${(t90 - t10).toFixed(3)} s, overshoot ${(100 * os).toFixed(1)} %, 2% settling ${tSettle.toFixed(2)} s`);
  assert.ok(t90 - t10 >= 0.15 && t90 - t10 <= 0.4, `rise ${t90 - t10}`);
  assert.ok(os <= 0.10, `overshoot ${os}`);
  assert.ok(tSettle < 1.0, `settling ${tSettle}`);
});

// ------------------------------------------------------------------ closed loop, large errors
test('closed loop: 300 random attitude pairs + 170° yaw / inverted cases converge without singularity', () => {
  const r = createRng(9);
  const cases = [];
  for (let n = 0; n < 300; n++) cases.push({ q0: randomQuat(r), qSp: randomQuat(r), w0: [r.normal(), r.normal(), r.normal()].map((x) => 0.5 * x) });
  const lvl = qFromEuler(0, 0, 0.3);
  const special = [
    qFromEuler(0, 0, 0.3 + 170 * DEG), qFromEuler(0, 0, 0.3 - 179.9 * DEG), // large yaw errors
    qMul(lvl, qFromAxisAngle([1, 0, 0], Math.PI)), // exactly inverted (roll 180°)
    qMul(lvl, qFromAxisAngle([0, 1, 0], Math.PI)), // exactly inverted (pitch 180°)
    qMul(lvl, qFromAxisAngle([1, 1, 0], Math.PI)), // inverted about a diagonal axis
    qMul(lvl, qFromAxisAngle([1, 0, 0], Math.PI - 1e-7)), // just short of inverted
    qMul(lvl, qFromAxisAngle([0, 0, 1], Math.PI)), // exactly 180° yaw (twist-only)
    qMul(lvl, qFromAxisAngle([0.3, -0.2, 1], Math.PI)), // 180° about a mostly-vertical axis
    qFromEuler(Math.PI, 0, 0.3 + 170 * DEG), // inverted AND 170° yaw
  ];
  for (const q0 of special) cases.push({ q0, qSp: lvl, w0: [0, 0, 0] });
  let worst = 0, worstT = 0;
  for (const [i, c] of cases.entries()) {
    const ac = new AttitudeController(MC);
    const res = simulate(ac, c.q0, c.qSp, { T: 10, omega0: c.w0, log: 5 });
    assert.ok(res.finite, `non-finite output in case ${i}`);
    assert.ok(res.err < 0.05 * DEG, `case ${i}: final error ${res.err / DEG}°`);
    for (let k = 0; k < 3; k++) assert.ok(res.maxWsp[k] <= MC.rateMax[k] + 1e-12);
    // body rates bounded by the rate limit plus the initial rate and a small lag overshoot
    for (let k = 0; k < 3; k++) assert.ok(res.maxW[k] <= Math.max(1.1 * MC.rateMax[k], Math.abs(c.w0[k]) + 0.05), `case ${i}: |ω_${k}| = ${res.maxW[k]}`);
    worst = Math.max(worst, res.err);
    const tConv = res.hist.find((h) => h.err < 1 * DEG)?.t ?? Infinity;
    worstT = Math.max(worstT, tConv);
  }
  console.log(`    ${cases.length} cases, worst final error ${(worst / DEG).toExponential(2)}°, worst time to 1° = ${worstT.toFixed(2)} s`);
  assert.ok(worstT < 6, `slowest convergence to 1°: ${worstT} s`);
});

test('yaw de-prioritisation: tilt converges first, yaw follows (yawWeight 0.4 vs full-attitude 1.0)', () => {
  const q0 = qFromEuler(50 * DEG, -30 * DEG, 160 * DEG), qSp = qFromEuler(0, 0, 0);
  const res = {};
  for (const yw of [0.4, 1.0]) {
    const ac = new AttitudeController({ ...MC, yawWeight: yw });
    res[yw] = simulate(ac, q0, qSp, { T: 6, log: 5 }); // log every 20 ms
    assert.ok(res[yw].err < 0.05 * DEG);
  }
  const tTilt = (h, lim) => h.find((x) => x.tilt < lim).t;
  const t04 = tTilt(res[0.4].hist, 5 * DEG), t1 = tTilt(res[1.0].hist, 5 * DEG);
  const at = (h, t) => h.reduce((b, x) => (Math.abs(x.t - t) < Math.abs(b.t - t) ? x : b));
  const yawAtT04 = Math.abs(at(res[0.4].hist, t04).yaw);
  const tiltFullAtT04 = at(res[1.0].hist, t04).tilt;
  console.log(`    tilt < 5° after ${t04.toFixed(2)} s (w_y=0.4, yaw error then ${(yawAtT04 / DEG).toFixed(0)}°) vs ${t1.toFixed(2)} s (w_y=1, tilt then ${(tiltFullAtT04 / DEG).toFixed(0)}°)`);
  assert.ok(t04 < 0.8 * t1, 'reduced-attitude priority must correct the tilt markedly faster');
  assert.ok(yawAtT04 > 90 * DEG, 'yaw error is still large when the tilt has been corrected');
  assert.ok(tiltFullAtT04 > 20 * DEG, 'full-attitude control is still far off in tilt at that time');
  // with priority the tilt error decreases monotonically from rest
  const h = res[0.4].hist;
  for (let i = 1; i < h.length; i++) assert.ok(h[i].tilt <= h[i - 1].tilt + 0.05 * DEG, `tilt increased at t=${h[i].t}`);
  // and the full-attitude geodesic path keeps the tilt above 50° for the first 0.3 s
  assert.ok(res[1.0].hist.filter((x) => x.t <= 0.3).every((x) => x.tilt > 50 * DEG));
});

test('tailsitter attitude control (thrust axis [1,0,0]): level FW attitude → nose-up hover, tilt first', () => {
  const ac = new AttitudeController({ kAtt: [2.5, 5, 5], kRate: [6, 12, 12], rateMax: [90 * DEG, 200 * DEG, 200 * DEG], yawWeight: 0.4, thrustAxis: [1, 0, 0] });
  const q0 = qFromEuler(0, 0, 0.2);
  const qSp = attitudeFromThrustAndYaw([0, 0, -1], 0.2 + 120 * DEG, [1, 0, 0]);
  const res = simulate(ac, q0, qSp, { T: 8, log: 5 });
  assert.ok(res.finite && res.err < 0.05 * DEG, `final error ${res.err / DEG}`);
  assert.ok(vMaxDiff(qRotate(res.q, [1, 0, 0]), [0, 0, -1]) < 1e-3, 'nose up at the end');
  const t5 = res.hist.find((x) => x.tilt < 5 * DEG).t;
  const yawThen = Math.abs(res.hist.find((x) => x.t >= t5).yaw);
  assert.ok(yawThen > 45 * DEG, `twist about the thrust axis should lag (yaw err ${yawThen / DEG}° at ${t5} s)`);
  const ang = attitudeErrorAngles(q0, qSp, [1, 0, 0]);
  assert.ok(Math.abs(ang.tilt - Math.PI / 2) < 1e-12);
});

test('attitudeErrorAngles decomposes tilt and twist', () => {
  const a = attitudeErrorAngles(qFromEuler(0, 0, 0), qFromEuler(0.3, 0, 1.0));
  assert.ok(Math.abs(a.tilt - 0.3) < 1e-12 && Math.abs(a.yaw - 1.0) < 1e-12);
  assert.ok(Math.abs(a.total - qDist(qFromEuler(0, 0, 0), qFromEuler(0.3, 0, 1.0))) < 1e-12);
  const b = attitudeErrorAngles(qFromEuler(0, 0, 0), qFromEuler(0, 0, -2.0));
  assert.ok(Math.abs(b.tilt) < 1e-7 && Math.abs(b.yaw + 2.0) < 1e-12);
});
