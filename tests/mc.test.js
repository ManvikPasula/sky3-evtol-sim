// Tests for src/control/mc.js (multicopter position/velocity loops, manual mapper).
//
// Plant: point mass in NED with a first-order lag on the thrust (specific-force) vector:
//     f_cmd = a_sp − g e_z,   ḟ = (f_cmd − f)/τ,   ẍ = f + g e_z + d,
// where d is an external disturbance acceleration (wind force / mass error). The lag stands in for
// the attitude loop + motor dynamics (τ = 0.1 s unless stated). Controller at 250 Hz.
import test from 'node:test';
import assert from 'node:assert/strict';
import { McPositionController, ManualMcMapper, sqrtController, constrainXY, stickShape } from '../src/control/mc.js';
import { G0, DEG } from '../src/core/math.js';
import { createRng } from '../src/core/rng.js';

// gains/limits used by controller.js (DEFAULT_CONTROL in vtol.js), copied as a fixture
const C = { kPos: [0.9, 1.2], kVel: [1.8, 3.0], kVelI: [0.4, 0.8], velMax: { h: 6, up: 2.5, down: 1.5 }, accMax: { h: 3.5, v: 4 }, tiltMax: 30 * DEG };

function simulate(pc, spFn, { T = 30, tau = 0.1, dist = () => [0, 0, 0], p0 = [0, 0, 0], v0 = [0, 0, 0], dt = 0.004 } = {}) {
  const pos = p0.slice(), vel = v0.slice(), f = [0, 0, -G0];
  const h = [];
  const lag = tau > 0 ? 1 - Math.exp(-dt / tau) : 1;
  for (let i = 0, n = Math.round(T / dt); i < n; i++) {
    const t = i * dt;
    const sp = spFn(t, pos, vel);
    const o = pc.update(dt, { pos, vel }, sp);
    for (let k = 0; k < 3; k++) f[k] += (o.accSpNED[k] - (k === 2 ? G0 : 0) - f[k]) * lag;
    const d = dist(t);
    for (let k = 0; k < 3; k++) {
      const a = f[k] + (k === 2 ? G0 : 0) + d[k];
      vel[k] += a * dt;
      pos[k] += vel[k] * dt;
    }
    h.push({ t, pos: pos.slice(), vel: vel.slice(), o });
  }
  return { pos, vel, h };
}

function stepMetrics(h, k, target, start = 0, band = 0.05) {
  const span = target - start;
  let peak = -Infinity, tS = 0;
  for (const { t, pos } of h) {
    const y = (pos[k] - start) / span;
    if (y > peak) peak = y;
    if (Math.abs(y - 1) > band) tS = t;
  }
  return { overshoot: peak - 1, tSettle: tS };
}

function checkLimits(h, lim, tolV = 0.08) {
  const tanT = Math.tan(lim.tiltMax);
  let maxVh = 0, maxUp = 0, maxDown = 0;
  for (const { o, vel } of h) {
    const [ax, ay, az] = o.accSpNED;
    assert.ok(Math.hypot(ax, ay) <= lim.accMax.h * (1 + 1e-12), 'horizontal acc limit');
    assert.ok(az >= -lim.accMax.v - 1e-12 && az <= lim.accMax.v + 1e-12, 'vertical acc limit');
    assert.ok(Math.hypot(ax, ay) <= (G0 - az) * tanT * (1 + 1e-12), 'tilt limit');
    assert.ok(o.tilt <= lim.tiltMax + 1e-12);
    const [vx, vy, vz] = o.velSpNED;
    assert.ok(Math.hypot(vx, vy) <= lim.velMax.h + 1e-12 && vz >= -lim.velMax.up - 1e-12 && vz <= lim.velMax.down + 1e-12, 'velocity setpoint limits');
    maxVh = Math.max(maxVh, Math.hypot(vel[0], vel[1]));
    maxUp = Math.max(maxUp, -vel[2]);
    maxDown = Math.max(maxDown, vel[2]);
  }
  assert.ok(maxVh <= lim.velMax.h * (1 + tolV), `horizontal speed ${maxVh}`);
  assert.ok(maxUp <= lim.velMax.up * (1 + tolV), `climb rate ${maxUp}`);
  assert.ok(maxDown <= lim.velMax.down * (1 + tolV), `sink rate ${maxDown}`);
  return { maxVh, maxUp, maxDown };
}

// ------------------------------------------------------------------ building blocks
test('sqrtController: linear near zero, braking curve v² = 2a(|e| − e_lin/2) beyond, C¹ and odd', () => {
  const k = 0.9, a = 1.75, lin = a / (k * k);
  for (const e of [0, 0.1, 1, lin * 0.999]) assert.ok(Math.abs(sqrtController(e, k, a) - k * e) < 1e-15);
  for (const e of [lin * 1.001, 5, 50]) {
    const v = sqrtController(e, k, a);
    assert.ok(Math.abs(v * v - 2 * a * (e - lin / 2)) < 1e-12 * (1 + e));
    assert.equal(sqrtController(-e, k, a), -v);
  }
  // value and slope continuous at the junction
  const h = 1e-7;
  assert.ok(Math.abs(sqrtController(lin + h, k, a) - sqrtController(lin - h, k, a)) < 3 * k * h);
  const s1 = (sqrtController(lin + 2 * h, k, a) - sqrtController(lin + h, k, a)) / h;
  assert.ok(Math.abs(s1 - k) < 1e-5);
  assert.equal(sqrtController(3, k, 0), 3 * k); // a ≤ 0 → pure P
  assert.ok(Math.abs(sqrtController(8, 0, 2) - 4 * Math.sqrt(2)) < 1e-12); // k = 0 → pure braking curve
});

test('constrainXY gives priority to the first vector (PX4 ControlMath)', () => {
  assert.deepEqual(constrainXY(1, 0, 1, 0, 5), [2, 0]);
  assert.deepEqual(constrainXY(6, 8, 1, 1, 5), [3, 4]); // v0 alone exceeds → v0 scaled
  const r = createRng(1);
  for (let n = 0; n < 500; n++) {
    const v0 = [r.normal(), r.normal()], v1 = [3 * r.normal(), 3 * r.normal()], max = 0.5 + 3 * r.next();
    const o = constrainXY(v0[0], v0[1], v1[0], v1[1], max);
    const n0 = Math.hypot(...v0), ns = Math.hypot(v0[0] + v1[0], v0[1] + v1[1]);
    if (ns <= max) assert.ok(Math.abs(o[0] - v0[0] - v1[0]) < 1e-12);
    else {
      assert.ok(Math.abs(Math.hypot(...o) - max) < 1e-9);
      if (n0 < max) { // o = v0 + s v1 with 0 ≤ s ≤ 1
        const s = Math.abs(v1[0]) > Math.abs(v1[1]) ? (o[0] - v0[0]) / v1[0] : (o[1] - v0[1]) / v1[1];
        assert.ok(s >= -1e-12 && s <= 1 + 1e-12);
        assert.ok(Math.abs(o[0] - v0[0] - s * v1[0]) < 1e-9 && Math.abs(o[1] - v0[1] - s * v1[1]) < 1e-9);
      }
    }
  }
});

test('all outputs respect velocity, acceleration and tilt limits for random states/setpoints', () => {
  const r = createRng(2);
  for (let n = 0; n < 3000; n++) {
    const lim = { velMax: { h: 1 + 10 * r.next(), up: 0.5 + 3 * r.next(), down: 0.5 + 2 * r.next() }, accMax: { h: 1 + 6 * r.next(), v: 1 + 5 * r.next() }, tiltMax: (5 + 60 * r.next()) * DEG };
    const pc = new McPositionController({ ...C, ...lim });
    pc.velInt = [r.normal() * 3, r.normal() * 3, r.normal() * 3];
    const state = { pos: [50 * r.normal(), 50 * r.normal(), 30 * r.normal()], vel: [8 * r.normal(), 8 * r.normal(), 4 * r.normal()] };
    const sp = { posSp: [50 * r.normal(), 50 * r.normal(), 30 * r.normal()], velFF: [5 * r.normal(), 5 * r.normal(), 2 * r.normal()], accFF: [r.normal(), r.normal(), r.normal()] };
    const o = pc.update(0.004, state, sp);
    checkLimits([{ o, vel: [0, 0, 0] }], lim);
    assert.ok(Math.abs(Math.hypot(...o.thrustDirNED) - 1) < 1e-12);
    const fz = o.accSpNED[2] - G0;
    assert.ok(fz < 0, 'thrust must keep an upward component');
    assert.ok(Math.abs(Math.atan2(Math.hypot(o.accSpNED[0], o.accSpNED[1]), -fz) - o.tilt) < 1e-12);
  }
});

// ------------------------------------------------------------------ closed loop
test('linear regime (no limits active, pure P position law) matches an independent ODE solution', () => {
  // closed loop: ẍ = K_v(K_p(x_sp − x) − ẋ) + I, İ = K_i(K_p(x_sp − x) − ẋ); integrate with fine RK4
  const pc = new McPositionController({ ...C, sqrtBrake: false });
  const step = 0.4;
  const res = simulate(pc, () => ({ posSp: [step, 0, 0] }), { T: 12, tau: 0, dt: 0.0005 });
  const [kp, kv, ki] = [0.9, 1.8, 0.4];
  const deriv = (s) => { const e = kp * (step - s[0]) - s[1]; return [s[1], kv * e + s[2], ki * e]; };
  let s = [0, 0, 0], worst = 0;
  const h = 0.0005;
  for (let i = 0; i < res.h.length; i++) {
    worst = Math.max(worst, Math.abs(res.h[i].pos[0] - s[0]));
    const k1 = deriv(s), k2 = deriv(s.map((x, j) => x + h / 2 * k1[j])), k3 = deriv(s.map((x, j) => x + h / 2 * k2[j])), k4 = deriv(s.map((x, j) => x + h * k3[j]));
    s = s.map((x, j) => x + h / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]));
  }
  // overshoot of the linear system: dominant pair ζ ≈ 0.61 → ≈ 9 %
  const m = stepMetrics(res.h, 0, step);
  console.log(`    linear 0.4 m step: max |x − x_ode| = ${worst.toExponential(2)} m, overshoot ${(100 * m.overshoot).toFixed(1)} %`);
  assert.ok(worst < 2e-3 * step, `deviation ${worst}`);
  assert.ok(m.overshoot > 0.05 && m.overshoot < 0.13);
});

test('step responses with thrust lag: overshoot < 15 %, settle, limits respected', () => {
  const cases = [
    { sp: [2, 0, 0], k: 0, tMax: 5 }, { sp: [5, 0, 0], k: 0, tMax: 6 }, { sp: [10, 0, 0], k: 0, tMax: 6 },
    { sp: [50, 0, 0], k: 0, tMax: 13 }, { sp: [-20, 35, 0], k: 1, tMax: 12 },
    { sp: [0, 0, -2], k: 2, tMax: 3 }, { sp: [0, 0, -5], k: 2, tMax: 4 }, { sp: [0, 0, -30], k: 2, tMax: 15 },
    { sp: [0, 0, 5], k: 2, tMax: 5 }, { sp: [15, 0, -10], k: 0, tMax: 7 },
  ];
  for (const tau of [0.1, 0.2]) {
    for (const c of cases) {
      const pc = new McPositionController(C);
      const res = simulate(pc, () => ({ posSp: c.sp }), { T: 40, tau });
      const m = stepMetrics(res.h, c.k, c.sp[c.k]);
      const v = checkLimits(res.h, C, tau > 0.1 ? 0.15 : 0.08); // a slower thrust response overshoots the speed limit more
      if (tau === 0.1) console.log(`    step ${JSON.stringify(c.sp)}: overshoot ${(100 * m.overshoot).toFixed(1)} %, 5% settling ${m.tSettle.toFixed(2)} s, peak speed h ${v.maxVh.toFixed(2)} up ${v.maxUp.toFixed(2)} down ${v.maxDown.toFixed(2)}`);
      assert.ok(m.overshoot < 0.15, `${JSON.stringify(c.sp)} τ=${tau}: overshoot ${m.overshoot}`);
      assert.ok(m.tSettle < c.tMax * (tau > 0.1 ? 1.3 : 1), `${JSON.stringify(c.sp)} τ=${tau}: settling ${m.tSettle}`);
      // slow tail of the integrator dipole (pole −0.214 vs zero −0.222 rad/s): mm-level after 40 s
      for (let k = 0; k < 3; k++) assert.ok(Math.abs(res.pos[k] - c.sp[k]) < 0.01, `final position ${res.pos}`);
      // diagonal moves keep a straight path (cross-track error small)
      if (c.sp[0] !== 0 && c.sp[1] !== 0) {
        const u = [c.sp[0], c.sp[1]].map((x) => x / Math.hypot(c.sp[0], c.sp[1]));
        const xt = Math.max(...res.h.map(({ pos }) => Math.abs(-pos[0] * u[1] + pos[1] * u[0])));
        assert.ok(xt < 0.05, `cross-track ${xt}`);
      }
    }
  }
  // research note 06 §5: altitude 2 m step overshoot ≤ 10 %, 5 m horizontal step settles < 6 s
  const alt = simulate(new McPositionController(C), () => ({ posSp: [0, 0, -2] }), { T: 15 });
  assert.ok(stepMetrics(alt.h, 2, -2).overshoot <= 0.10);
});

test('integrator rejects a constant wind force and a weight error (zero steady-state error)', () => {
  const pc = new McPositionController(C);
  const d = [0.25 * G0 * Math.cos(0.5), 0.25 * G0 * Math.sin(0.5), 0.15 * G0]; // 14° tilt wind + 15% heavy
  const res = simulate(pc, () => ({ posSp: [0, 0, -20] }), { T: 40, p0: [0, 0, -20], dist: (t) => (t >= 2 ? d : [0, 0, 0]) });
  const peak = Math.max(...res.h.map(({ pos }) => Math.hypot(pos[0], pos[1], pos[2] + 20)));
  const last = res.h.slice(-1)[0];
  console.log(`    disturbance step 0.25 g horizontal + 0.15 g vertical: peak deviation ${peak.toFixed(2)} m, final ${Math.hypot(last.pos[0], last.pos[1], last.pos[2] + 20).toExponential(1)} m`);
  assert.ok(peak < 1.5, `peak deviation ${peak} m`);
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(res.pos[k] - [0, 0, -20][k]) < 0.01);
  // integrator converges to the disturbance (a = −d holds the position)
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(pc.velInt[k] + d[k]) < 0.01, `I_${k} = ${pc.velInt[k]} vs ${-d[k]}`);
  // the steady acceleration setpoint is inside the limits (the disturbance is attainable)
  checkLimits(res.h, C);
});

test('anti-windup: over-limit disturbances saturate the loops; integrators stay bounded, no recovery overshoot', () => {
  // horizontal: 5 m/s² push (> accMax.h = 3.5 m/s²) for 4 s; the position runs away, then returns
  let maxI = 0;
  const pcH = new McPositionController(C);
  const rH = simulate(pcH, () => ({ posSp: [0, 0, -50] }), {
    T: 40, p0: [0, 0, -50], dist: (t) => {
      maxI = Math.max(maxI, Math.hypot(pcH.velInt[0], pcH.velInt[1]));
      return t >= 1 && t < 5 ? [5, 0, 0] : [0, 0, 0];
    },
  });
  const exc = Math.max(...rH.h.map((x) => x.pos[0]));
  const under = -Math.min(...rH.h.filter((x) => x.t > 5).map((x) => x.pos[0]));
  console.log(`    horizontal: excursion ${exc.toFixed(1)} m, overshoot past the setpoint on return ${Math.max(0, under).toFixed(3)} m, max |I_xy| ${maxI.toFixed(2)} m/s²`);
  assert.ok(exc > 10, 'the push must really saturate the controller (position runs away)');
  assert.ok(maxI <= C.accMax.h + 1e-12, 'horizontal integrator bounded by accMax.h');
  assert.ok(under < 0.05 * exc, `return overshoot ${under} m after a ${exc} m excursion`);
  assert.ok(Math.hypot(rH.pos[0], rH.pos[1], rH.pos[2] + 50) < 0.02, 'back on the setpoint');
  checkLimits(rH.h, C, Infinity); // setpoint/acc/tilt limits (the push itself exceeds the speed limit)
  // vertical: 0.6 g downward pull for 3 s exceeds the 4 m/s² upward authority → altitude is lost;
  // conditional integration + |I_z| ≤ g/2 ⇒ no climb overshoot when the pull stops
  let maxIz = 0;
  const pcV = new McPositionController(C);
  const rV = simulate(pcV, () => ({ posSp: [0, 0, -50] }), {
    T: 30, p0: [0, 0, -50], dist: (t) => {
      maxIz = Math.max(maxIz, Math.abs(pcV.velInt[2]));
      return t >= 1 && t < 4 ? [0, 0, 0.6 * G0] : [0, 0, 0];
    },
  });
  const loss = Math.max(...rV.h.map((x) => x.pos[2])) + 50;
  const climbOS = -50 - Math.min(...rV.h.filter((x) => x.t > 4).map((x) => x.pos[2]));
  console.log(`    vertical: altitude loss ${loss.toFixed(1)} m, climb overshoot ${Math.max(0, climbOS).toFixed(3)} m, max |I_z| ${maxIz.toFixed(2)} m/s²`);
  assert.ok(loss > 5, 'vertical disturbance must cause a real altitude loss');
  assert.ok(maxIz <= G0 / 2 + 1e-12);
  assert.ok(climbOS < 0.05 * loss, `climb overshoot ${climbOS} m after a ${loss} m loss`);
  assert.ok(Math.abs(rV.pos[2] + 50) < 0.02);
});

test('feed-forward: ramp tracking with velFF has no lag; NaN axes are velocity-controlled; overrides', () => {
  const V = 3;
  const run = (ff) => simulate(new McPositionController(C), (t) => ({ posSp: [V * t, 0, 0], velFF: ff ? [V, 0, 0] : undefined }), { T: 25 });
  const withFF = run(true), noFF = run(false);
  const errFF = Math.abs(withFF.h.slice(-1)[0].pos[0] - V * withFF.h.slice(-1)[0].t);
  const errNo = Math.abs(noFF.h.slice(-1)[0].pos[0] - V * noFF.h.slice(-1)[0].t);
  assert.ok(errFF < 0.02, `ramp error with FF ${errFF}`);
  // without FF the position loop is type 1 (the velocity integrator only makes v → v_sp exact): the lag
  // settles where the position law outputs V. With the square-root law (V > a_b/K_p here):
  // V = √(2 a_b (e − a_b/(2K_p²)))  ⇒  e = V²/(2 a_b) + a_b/(2 K_p²),  a_b = 0.5·accMax.h
  const ab = 0.5 * C.accMax.h, eAn = (V * V) / (2 * ab) + ab / (2 * 0.9 * 0.9);
  assert.ok(Math.abs(errNo - eAn) < 0.01 * eAn, `ramp lag ${errNo} vs analytic ${eAn}`);
  // NaN horizontal setpoint: pure velocity control on x/y, altitude hold on z
  // (velocity PI: s² + K_v s + K_i ⇒ slow root −0.27 rad/s, so allow 40 s to converge to 1e-3)
  const r = simulate(new McPositionController(C), () => ({ posSp: [NaN, NaN, -10], velFF: [2, -1, 0] }), { T: 40 });
  assert.ok(Math.abs(r.vel[0] - 2) < 1e-3 && Math.abs(r.vel[1] + 1) < 1e-3 && Math.abs(r.pos[2] + 10) < 1e-3, `${r.vel} ${r.pos}`);
  // accFF passes straight through when nothing else acts
  const pc = new McPositionController(C);
  const o = pc.update(0.004, { pos: [0, 0, 0], vel: [0, 0, 0] }, { posSp: [0, 0, 0], accFF: [1, -0.5, 0.2] });
  assert.deepEqual(o.accSpNED.map((x) => +x.toFixed(12)), [1, -0.5, 0.2]);
  // per-call overrides (controller.js passes velMaxH / accMaxH / velMaxUp)
  const ov = simulate(new McPositionController(C), () => ({ posSp: [100, 0, -100], velMaxH: 2, accMaxH: 1, velMaxUp: 1 }), { T: 10 });
  for (const { o: oo } of ov.h) {
    assert.ok(Math.hypot(oo.velSpNED[0], oo.velSpNED[1]) <= 2 + 1e-12 && oo.velSpNED[2] >= -1 - 1e-12);
    assert.ok(Math.hypot(oo.accSpNED[0], oo.accSpNED[1]) <= 1 + 1e-12);
  }
  // reset clears the integrator
  pc.velInt = [1, 2, 3]; pc.reset();
  assert.deepEqual(pc.velInt, [0, 0, 0]);
});

// ------------------------------------------------------------------ manual mapper
test('stickShape: deadzone, continuity, expo, saturation', () => {
  assert.equal(stickShape(0.05), 0);
  assert.equal(stickShape(1), 1);
  assert.equal(stickShape(-1), -1);
  assert.equal(stickShape(2), 1);
  assert.equal(stickShape(NaN), 0);
  assert.ok(Math.abs(stickShape(0.08 + 1e-9)) < 1e-8);
  assert.ok(stickShape(0.5) < 0.5 && stickShape(0.5) > 0); // expo softens the centre
  for (let x = -1; x <= 1; x += 0.01) assert.ok(stickShape(x + 0.01) >= stickShape(x) - 1e-15); // monotone
});

test('ManualMcMapper: heading-frame velocities, yaw rate, brake-then-hold with the position loop', () => {
  const mm = new ManualMcMapper({ velMaxH: 6, velUp: 2.5, velDown: 1.5, yawRateMax: Math.PI / 3 });
  const st = { pos: [0, 0, -10], vel: [0, 0, 0], yaw: Math.PI / 2 }; // facing east
  let o = mm.update(0.004, { pitch: 1 }, st);
  assert.ok(Math.abs(o.velFF[0]) < 1e-12 && Math.abs(o.velFF[1] - 6) < 1e-12, 'full pitch forward = 6 m/s east');
  o = mm.update(0.004, { roll: 1 }, st);
  assert.ok(Math.abs(o.velFF[0] + 6) < 1e-12 && Math.abs(o.velFF[1]) < 1e-12, 'full roll right = 6 m/s south when facing east');
  o = mm.update(0.004, { pitch: 1, roll: 1 }, st);
  assert.ok(Math.abs(Math.hypot(o.velFF[0], o.velFF[1]) - 6) < 1e-12, 'diagonal limited to the disc');
  o = mm.update(0.004, { throttle: 1 }, st);
  assert.ok(Math.abs(o.velFF[2] + 2.5) < 1e-12 && Number.isNaN(o.posSp[2]));
  o = mm.update(0.004, { throttle: -1 }, st);
  assert.ok(Math.abs(o.velFF[2] - 1.5) < 1e-12);
  o = mm.update(0.1, { yaw: 1 }, st);
  assert.ok(Math.abs(o.yawRateSp - Math.PI / 3) < 1e-12 && Math.abs(o.yawSp - (Math.PI / 2 + Math.PI / 30)) < 1e-12);

  // closed loop: fly forward for 5 s, release the sticks → brake, latch, hold
  const mm2 = new ManualMcMapper();
  mm2.reset({ pos: [0, 0, -10], yaw: 0 });
  const pc = new McPositionController(C);
  let latchPos = null;
  const res = simulate(pc, (t, pos, vel) => {
    const out = mm2.update(0.004, t < 5 ? { pitch: 1 } : {}, { pos, vel, yaw: 0 });
    if (out.holding.xy && !latchPos) latchPos = out.posSp.slice(0, 2);
    return { posSp: out.posSp, velFF: out.velFF };
  }, { T: 20, p0: [0, 0, -10] });
  assert.ok(latchPos, 'position must latch after braking');
  const vMax = Math.max(...res.h.map((x) => x.vel[0]));
  assert.ok(vMax > 5.5 && vMax < 6.5, `forward speed ${vMax}`);
  assert.ok(Math.hypot(res.pos[0] - latchPos[0], res.pos[1] - latchPos[1]) < 0.5, 'holds near the latch point');
  assert.ok(Math.abs(res.pos[2] + 10) < 0.05, 'altitude held with centred throttle');
  assert.ok(Math.hypot(res.vel[0], res.vel[1]) < 0.02);
});
