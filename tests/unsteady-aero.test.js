// Tests for the unsteady / flap-dependent aerodynamics of physics audit F15 (src/physics/aero.js header
// "UNSTEADY SEPARATION, FLAP-DEPENDENT STALL, DOWNWASH LAG"; state vector in src/physics/model.js):
//   * separation lag (Goman–Khrabrov form, two states per strip) reduces to the static model for slow α changes and in
//     steady flow, shows hysteresis and rate dependence, stays bounded through reverse flow and near-zero airspeed;
//   * flap-dependent stall window (k_s), all-moving limit, switch-off restores the old polar;
//   * tail downwash lag τ = l_t/V;
//   * plant integration: RK4 states, equilibrium start, switches, stall-load measure, steady-flight invariance.
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  surfaceForces, liftingSurfaceCoeffs, lowSpeedCLalpha, oswaldEfficiency, cd90FromAR, flapTau, flapStallFactor,
  flapChordRatioFromTau, DYN_STALL_DEFAULTS,
} from '../src/physics/aero.js';
import { createPhysics } from '../src/physics/model.js';
import { buildVehicle, AERO_DEFAULTS } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';
import { schemaFor, PARAM_SCHEMA } from '../src/vehicle/schema.js';

const DEG = Math.PI / 180;
const RHO = 1.225;
const near = (a, b, tol, msg = '') => assert.ok(Math.abs(a - b) <= tol, `${msg} expected ${b}, got ${a} (tol ${tol})`);

// ------------------------------------------------------------------ fixtures
function rectWing({ b = 2.4, c = 0.3, n = 8, af = {}, ...rest } = {}) {
  const AR = b / c, strips = [], dy = b / n;
  for (let i = 0; i < n; i++) strips.push({ pos: [0, -b / 2 + (i + 0.5) * dy, 0], area: c * dy, chord: c, span: dy });
  return {
    name: 'wing', group: 'wing', xAxis: [1, 0, 0], zAxis: [0, 0, 1], yAxis: [0, 1, 0], strips, AR, e: oswaldEfficiency(AR),
    CLalpha: lowSpeedCLalpha(AR, 5.8),
    airfoil: { cl0: 0.3, clmax: 1.3, alphaStall: 14 * DEG, cd0: 0.011, cm0: -0.05, cd90: cd90FromAR(AR), ...af },
    eta: 1, incidence: 0, flaps: [], tiltServo: -1, downwash: null, washFrom: 'all', ...rest,
  };
}
const velAt = (V, a) => [V * Math.cos(a), 0, V * Math.sin(a)];
const S = (s) => s.strips.reduce((a, st) => a + st.area, 0);
/** Lift coefficient of a surface from a surfaceForces result at airspeed V, angle α (no rotation, no wind). */
function CLof(s, r, V, a) {
  const q = 0.5 * RHO * V * V;
  return (r.F[0] * Math.sin(a) - r.F[2] * Math.cos(a)) / (q * S(s));
}

/**
 * Integrate the separation states of surface `s` (RK4, step h) for a prescribed α(t) at airspeed V(t); returns the
 * history { t, a, CL, CLs (static), x (mean state) }. Uses surfaceForces with ctx.ds exactly as physics/model.js does.
 */
function integrate(s, alphaFn, { V = 15, T = 1, h = 0.001, T1 = DYN_STALL_DEFAULTS.T1, T2 = DYN_STALL_DEFAULTS.T2, maxDelay, Vfn, x0 } = {}) {
  const n = s.strips.length, ns = 2 * n;
  const dot = new Float64Array(ns);
  const ds = { x: null, base: 0, dot, init: null, T1, T2, maxDelay: maxDelay ?? DYN_STALL_DEFAULTS.maxDelay, vLow: 1, tauMin: 0.002 };
  const Vat = (t) => (Vfn ? Vfn(t) : V);
  const rhs = (t, x) => {
    ds.x = x;
    surfaceForces(s, { vBody: velAt(Vat(t), alphaFn(t)), omega: [0, 0, 0], windBody: [0, 0, 0], rho: RHO, ds, dsOff: 0, dwOff: -1 });
    return Float64Array.from(dot);
  };
  // equilibrium start
  let x = new Float64Array(ns);
  if (x0 != null) x.fill(x0);
  else {
    const init = new Float64Array(ns);
    surfaceForces(s, { vBody: velAt(Vat(0), alphaFn(0)), omega: [0, 0, 0], windBody: [0, 0, 0], rho: RHO, ds: { ...ds, init }, dsOff: 0 });
    x = init;
  }
  const out = [];
  const add = (u, k, f) => { const r = new Float64Array(ns); for (let i = 0; i < ns; i++) r[i] = u[i] + f * k[i]; return r; };
  for (let t = 0; t <= T + 1e-12; t += h) {
    const a = alphaFn(t), Vt = Vat(t);
    ds.x = x; ds.dot = null;
    const r = surfaceForces(s, { vBody: velAt(Vt, a), omega: [0, 0, 0], windBody: [0, 0, 0], rho: RHO, ds, dsOff: 0 });
    ds.dot = dot;
    const rs = surfaceForces(s, { vBody: velAt(Vt, a), omega: [0, 0, 0], windBody: [0, 0, 0], rho: RHO });
    let xm = 0; for (let i = 0; i < n; i++) xm += x[2 * i + 1] / n;
    out.push({ t, a, V: Vt, CL: CLof(s, r, Vt, a), CLs: CLof(s, rs, Vt, a), x: xm, F: r.F, Fs: rs.F });
    const k1 = rhs(t, x), k2 = rhs(t + h / 2, add(x, k1, h / 2)), k3 = rhs(t + h / 2, add(x, k2, h / 2)), k4 = rhs(t + h, add(x, k3, h));
    for (let i = 0; i < ns; i++) x[i] += (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
  }
  return out;
}

// ------------------------------------------------------------------ coefficient level
test('coeffs: static path unchanged — no state / wDyn = 0 / state = x0 reproduce the static blend exactly', () => {
  const s = rectWing();
  for (const aDeg of [-170, -20, -12, 0, 6, 12, 14, 16, 25, 90, 179]) {
    const a = aDeg * DEG;
    const st = liftingSurfaceCoeffs(a, 0, s, 0, {});
    near(st.sigma, st.sigmaStatic, 0, 'static sigma = sigmaStatic');
    near(st.att0, 1 - st.sigma, 1e-15);
    for (const c of [liftingSurfaceCoeffs(a, 0, s, 0, {}, st.att0), liftingSurfaceCoeffs(a, 0, s, 0, {}, 0.0, 0), liftingSurfaceCoeffs(a, 0, s, 0, {}, NaN)]) {
      near(c.CL, st.CL, 1e-14, `CL at ${aDeg}°`); near(c.CD, st.CD, 1e-14); near(c.Cm, st.Cm, 1e-14);
    }
  }
});

test('coeffs: attached state beyond the static stall gives the attached-flow lift, bounded by the max-delay window', () => {
  const s = rectWing();
  const a = 21 * DEG;
  const st = liftingSurfaceCoeffs(a, 0, s, 0, {});
  const dyn = liftingSurfaceCoeffs(a, 0, s, 0, {}, 1);
  assert.ok(st.sigma > 0.99, `statically separated at 21° (σ = ${st.sigma})`);
  assert.ok(dyn.sigma < 0.01, 'attached state (within the 15° delay window)');
  near(dyn.CL, 0.3 + s.CLalpha * a, 0.01, 'attached-line lift');
  // far beyond α_stall + Δα_max the state cannot hold the flow attached
  const far = liftingSurfaceCoeffs(40 * DEG, 0, s, 0, {}, 1);
  near(far.sigma, liftingSurfaceCoeffs(40 * DEG, 0, s, 0, {}).sigma, 2e-3, 'cap at 40°');
  // smaller cap → separated earlier
  assert.ok(liftingSurfaceCoeffs(22 * DEG, 0, s, 0, {}, 1, 1, 4 * DEG).sigma > 0.9);
  // a separated state below the static stall angle (recovery lag) reduces lift
  const rec = liftingSurfaceCoeffs(8 * DEG, 0, s, 0, {}, 0.2);
  assert.ok(rec.CL < liftingSurfaceCoeffs(8 * DEG, 0, s, 0, {}).CL - 0.2, 'recovery lag');
  // states out of range are clamped
  near(liftingSurfaceCoeffs(5 * DEG, 0, s, 0, {}, 7).CL, liftingSurfaceCoeffs(5 * DEG, 0, s, 0, {}, 1).CL, 0);
});

// ------------------------------------------------------------------ flap-dependent stall
test('flap stall factor k_s(E): thin-airfoil LE-suction share × viscous reduction; limits 0.25 (E→0) and 1 (all-moving)', () => {
  const ks = (E) => flapStallFactor(flapTau(E));
  near(ks(1), 1, 1e-12, 'all-moving');
  near(flapStallFactor(0), 0.25, 1e-12, 'E → 0');
  near(ks(1e-4), 0.25, 0.01, 'small-E limit continuous');
  // hand check E = 0.25: θ_f = 120°, k_LE = (1/3)/τ_th, τ_th = 1 − (2π/3 − sin 120°)/π = 0.6090, g = 0.625
  near(ks(0.25), ((1 / 3) / 0.6090) * 0.625, 2e-3, 'E = 0.25');
  let prev = 0;
  for (const E of [0.05, 0.1, 0.2, 0.3, 0.5, 0.7, 0.9]) { const k = ks(E); assert.ok(k > prev, `monotone at E=${E}`); prev = k; }
  // large-deflection stall-angle drop of E = 0.2–0.3 plain flaps: 2.8–4.0° (measured 2–4°)
  for (const [E, lo, hi] of [[0.2, 2.5, 3.2], [0.25, 3.1, 3.7], [0.3, 3.6, 4.4]]) {
    const drop = ks(E) * flapTau(E) * 20.9;   // δ_K → 20.9° at large δ
    assert.ok(drop >= lo && drop <= hi, `E=${E}: drop ${drop.toFixed(2)}°`);
  }
});

test('flap sweep: TE-down flap lowers α_stall and raises C_Lmax by less than its lift increment; switch restores old polar', () => {
  const tau = flapTau(0.25);
  const s = rectWing({ flaps: [{ tau, servo: 0, strips: [], gain: 1 }] });
  const sOld = { ...s, flapStall: false };
  const peak = (surf, dDeg) => {
    let best = -Infinity, aB = 0;
    for (let a = 0; a <= 25; a += 0.02) { const c = liftingSurfaceCoeffs(a * DEG, tau * dDeg * DEG, surf, tau, {}); if (c.CL > best) { best = c.CL; aB = a; } }
    return { CLmax: best, aStall: aB };
  };
  const p0 = peak(s, 0);
  let prevA = p0.aStall, prevC = p0.CLmax;
  for (const d of [5, 10, 20, 30, 40]) {
    const p = peak(s, d), po = peak(sOld, d);
    const dK = d / Math.cbrt(1 + (d / 20.9) ** 3);
    const shift = flapStallFactor(tau) * tau * dK;
    // the static separation window moves by exactly −k_s τ δ_K ...
    for (const aDeg of [-20, -10, 0, 8, 12, 16, 25]) {
      near(liftingSurfaceCoeffs(aDeg * DEG, tau * d * DEG, s, tau, {}).sigmaStatic, liftingSurfaceCoeffs((aDeg + shift) * DEG, 0, s, tau, {}).sigmaStatic, 1e-12, `window at δ = ${d}°`);
    }
    // ... and the C_L peak with it (the blend peak also depends on the attached C_L level: within 0.1° + 10 %)
    near(po.aStall - p.aStall, shift, 0.1 + 0.1 * shift, `stall-angle shift at δ = ${d}°`);
    assert.ok(p.aStall < prevA + 1e-9 && p.CLmax > prevC - 1e-9, `monotone at δ = ${d}°`);
    const dCLalpha = liftingSurfaceCoeffs(2 * DEG, tau * d * DEG, s, tau, {}).CL - liftingSurfaceCoeffs(2 * DEG, 0, s, tau, {}).CL;
    const ratio = (p.CLmax - p0.CLmax) / dCLalpha;
    assert.ok(ratio > 0.5 && ratio < 0.85, `ΔCLmax/ΔCL(α) = ${ratio.toFixed(3)} at δ = ${d}° (plain-flap data 0.6–0.9)`);
    prevA = p.aStall; prevC = p.CLmax;
  }
  // negative flap: positive stall delayed, C_Lmax lower
  const pn = peak(s, -20);
  assert.ok(pn.aStall > p0.aStall + 2 && pn.CLmax < p0.CLmax);
  // switch off = the flap-independent window of the pre-F15 model
  for (const aDeg of [-12, 0, 10, 14, 18]) {
    near(liftingSurfaceCoeffs(aDeg * DEG, tau * 20 * DEG, sOld, tau, {}).sigmaStatic, liftingSurfaceCoeffs(aDeg * DEG, 0, sOld, tau, {}).sigmaStatic, 0, 'old model: flap-independent window');
  }
  // without a flap deflection the switch is immaterial (bitwise)
  for (const a of [0, 10, 14, 30].map((x) => x * DEG)) near(liftingSurfaceCoeffs(a, 0, s, tau, {}).CL, liftingSurfaceCoeffs(a, 0, sOld, tau, {}).CL, 0);
});

test('all-moving limit (E = 1): stall and lift depend on α + δ only (small δ, where δ_K ≈ δ)', () => {
  const s = rectWing({ flaps: [{ tau: 1, servo: 0, strips: [], gain: 1 }] });
  const d = 3 * DEG, dK = d / Math.cbrt(1 + (d / (20.9 * DEG)) ** 3);
  for (const aDeg of [-15, -5, 0, 8, 11, 13, 16, 25]) {
    const a = aDeg * DEG;
    const cf = liftingSurfaceCoeffs(a, dK === d ? d : d, s, 1, {}), cg = liftingSurfaceCoeffs(a + dK, 0, s, 1, {});
    near(cf.sigma, cg.sigma, 5e-3, `σ at α = ${aDeg}°`);
    near(cf.CL, cg.CL, 0.03, `CL at α = ${aDeg}°`);
  }
});

// ------------------------------------------------------------------ separation lag (strip level, integrated)
test('separation lag: slow α ramp through stall reproduces the static C_L(α) (quasi-static limit)', () => {
  const s = rectWing();
  // 1 °/s at 15 m/s, c = 0.3: α̇c/(2V) = 1.7e-4, delay (T1+T2)c/V·α̇ ≈ 0.08°
  const h = integrate(s, (t) => (4 + 1 * t) * DEG, { V: 15, T: 20, h: 0.005 });
  let maxErr = 0;
  for (const p of h) maxErr = Math.max(maxErr, Math.abs(p.CL - p.CLs));
  assert.ok(maxErr < 0.02, `max |CL − CL_static| = ${maxErr}`);
  // and in steady flow the state sits exactly on the static equilibrium
  const st = integrate(s, () => 16 * DEG, { V: 15, T: 0.5, h: 0.002 });
  near(st[st.length - 1].CL, st[st.length - 1].CLs, 1e-12, 'steady');
});

test('separation lag: pitch oscillation through stall gives a hysteresis loop that grows with reduced frequency', () => {
  const s = rectWing();
  const V = 15, c = 0.3;
  const loop = (k) => {
    const w = (2 * k * V) / c, T = (2 * Math.PI) / w;
    const h = integrate(s, (t) => (14 + 8 * Math.sin(w * t)) * DEG, { V, T: 3 * T, h: Math.min(0.002, T / 400) });
    // last cycle: ∮ C_L dα (positive = clockwise loop with the upstroke on top) and dynamic / static C_L,max
    const last = h.filter((p) => p.t >= 2 * T);
    let area = 0, clMax = -Infinity, clMaxS = -Infinity;
    for (let i = 1; i < last.length; i++) {
      area += 0.5 * (last[i].CL + last[i - 1].CL) * (last[i].a - last[i - 1].a);
      clMax = Math.max(clMax, last[i].CL); clMaxS = Math.max(clMaxS, last[i].CLs);
    }
    return { area: area / DEG, clMax, clMaxS };   // ∮ C_L dα > 0: upstroke above downstroke
  };
  const slow = loop(0.002), mid = loop(0.02), fast = loop(0.08);
  assert.ok(Math.abs(slow.area) < 0.2 * mid.area, `slow loop ${slow.area} vs ${mid.area}`);
  assert.ok(mid.area > 0.5, `loop area at k = 0.02: ${mid.area} °`);
  assert.ok(fast.area > mid.area, 'loop grows with k (up to the deep-stall regime)');
  assert.ok(mid.clMax > mid.clMaxS + 0.05, 'dynamic C_L overshoot');
  assert.ok(fast.clMax > mid.clMax, 'overshoot grows with rate');
  near(slow.clMax, slow.clMaxS, 0.03, 'no overshoot when quasi-static');
});

test('separation lag: ramp-up stall delay ≈ (T1 + T2)·c/V·α̇ at moderate rates, bounded at extreme rates', () => {
  const s = rectWing();
  const V = 15, c = 0.3;
  const stallAt = (rateDps, opt = {}) => {
    const h = integrate(s, (t) => (6 + rateDps * t) * DEG, { V, T: (40 / rateDps), h: Math.min(0.002, 0.02 / rateDps), ...opt });
    let best = -Infinity, aB = 0;
    for (const p of h) if (p.CL > best) { best = p.CL; aB = p.a / DEG; }
    return { a: aB, CL: best };
  };
  const st = stallAt(0.5);                       // quasi-static reference
  const r = [20, 60].map((q) => ({ q, ...stallAt(q) }));
  for (const { q, a } of r) {
    const pred = ((DYN_STALL_DEFAULTS.T1 + DYN_STALL_DEFAULTS.T2) * c / V) * q;   // degrees (q in °/s)
    const delay = a - st.a;
    assert.ok(delay > 0.6 * pred && delay < 1.3 * pred, `rate ${q} °/s: delay ${delay.toFixed(2)}° vs ${pred.toFixed(2)}°`);
  }
  assert.ok(r[1].CL > r[0].CL && r[0].CL > st.CL, 'C_L,max rises with rate');
  // extreme rate: the delay is bounded by Δα_max (15°) above the static stall window
  const ex = stallAt(2000);
  assert.ok(ex.a - st.a < 15 + 3, `bounded delay ${ex.a - st.a}`);
  // no lag (T1 = T2 = 0 → τ = τ_min) = essentially static
  const nl = stallAt(60, { T1: 0, T2: 0 });
  assert.ok(Math.abs(nl.a - st.a) < 0.3 * (r[1].a - st.a), `T = 0 removes most of the delay (${nl.a - st.a})`);
});

test('separation lag: recovery (reattachment) lags behind a decreasing α', () => {
  const s = rectWing();
  // hold deep stall, then drop quickly to 6°: the lift recovers over ≈ 3 (T1 + T2) c/V, not instantly
  const V = 15, c = 0.3;
  const h = integrate(s, (t) => (t < 0.3 ? 30 : 6) * DEG, { V, T: 0.6, h: 0.0005 });
  const after = h.filter((p) => p.t > 0.3 + 1e-9);
  assert.ok(after[0].CL < after[0].CLs - 0.3, 'just after the drop: still separated');
  const tRec = after.find((p) => p.CL > p.CLs - 0.05).t - 0.3;
  const tc = ((DYN_STALL_DEFAULTS.T1 + DYN_STALL_DEFAULTS.T2) * c) / V;
  assert.ok(tRec > 0.5 * tc && tRec < 5 * tc, `recovery time ${tRec} s vs ${tc} s`);
});

test('separation lag: bounded and finite through reverse flow, a 360° tumble and near-zero airspeed (static fallback)', () => {
  const s = rectWing();
  // full 360° α rotation at 150 °/s
  const h = integrate(s, (t) => (-180 + 150 * t) * DEG, { V: 12, T: 2.4, h: 0.001 });
  for (const p of h) {
    assert.ok(Number.isFinite(p.CL) && p.x >= -1e-9 && p.x <= 1 + 1e-9, `t=${p.t}`);
    if (Math.abs(Math.atan2(Math.sin(p.a), Math.cos(p.a))) > 40 * DEG) near(p.CL, p.CLs, 2e-3, `reverse/plate flow at ${(p.a / DEG).toFixed(0)}°`);
  }
  // airspeed decaying to zero while α swings wildly: states stay in [0, 1], forces tend to the static ones
  const g = integrate(s, (t) => 3 * Math.sin(40 * t), { Vfn: (t) => Math.max(0, 3 - 3 * t), T: 1.5, h: 0.001 });
  for (const p of g) {
    assert.ok(p.x >= -1e-9 && p.x <= 1 + 1e-9 && Number.isFinite(p.CL) || p.V === 0);
    if (p.V < 0.3 && p.V > 0) {
      const q = 0.5 * RHO * p.V * p.V * S(s);
      assert.ok(Math.hypot(p.F[0] - p.Fs[0], p.F[2] - p.Fs[2]) <= 0.02 * q + 1e-12, `static fallback at V = ${p.V}`);
    }
  }
});

// ------------------------------------------------------------------ downwash lag
test('downwash lag: tail ε relaxes to the quasi-steady value with τ = l_t/V; steady = quasi-steady', () => {
  const tail = { ...rectWing({ b: 0.8, c: 0.15, n: 2 }), name: 'htail', group: 'htail', downwash: { eps0: 0.02, dEpsDAlpha: 0.3 } };
  const lt = 0.9, V = 18;
  const x = new Float64Array(1), dot = new Float64Array(1), init = new Float64Array(1);
  const ctx = (aw) => ({ vBody: velAt(V, 0), omega: [0, 0, 0], windBody: [0, 0, 0], rho: RHO, alphaWing: aw, sigmaWing: 0, dwOff: 0, dwArm: lt, dsOff: -1 });
  // equilibrium
  surfaceForces(tail, { ...ctx(2 * DEG), ds: { x, base: 0, init } });
  near(init[0], 0.02 + 0.3 * 2 * DEG, 1e-15, 'init = ε_qs');
  // step α_w 2° → 6°: integrate ε (RK4)
  x[0] = init[0];
  const ds = { x, base: 0, dot, vLow: 1, tauMin: 0.002 };
  const f = (e) => { x[0] = e; surfaceForces(tail, { ...ctx(6 * DEG), ds }); return dot[0]; };
  const dt = 0.001, tau = lt / Math.sqrt(V * V + 1);
  let e = init[0];
  for (let t = 0; t < tau - 1e-12; t += dt) {
    const k1 = f(e), k2 = f(e + 0.5 * dt * k1), k3 = f(e + 0.5 * dt * k2), k4 = f(e + dt * k3);
    e += (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
  }
  const eq0 = 0.02 + 0.3 * 2 * DEG, eq1 = 0.02 + 0.3 * 6 * DEG;
  near((e - eq0) / (eq1 - eq0), 1 - Math.exp(-1), 0.01, 'one time constant');
  // the force uses the lagged ε: with ε = ε_qs it equals the quasi-steady surface force
  x[0] = eq1;
  const rLag = surfaceForces(tail, { ...ctx(6 * DEG), ds: { x, base: 0, dot } }), rQs = surfaceForces(tail, ctx(6 * DEG));
  for (let i = 0; i < 3; i++) near(rLag.F[i], rQs.F[i], 1e-12);
  near(rLag.eps, eq1, 1e-15); near(rQs.eps, eq1, 1e-15);
});

// ------------------------------------------------------------------ plant integration
function trimLikeState(P, model, V) {
  // level flight at speed V, small pitch: not a trim, only a well-defined flow for the plant-level checks
  const st = P.initialState({ pos: [0, 0, -30], vel: [V, 0, 0], q: [Math.cos(2 * DEG), 0, Math.sin(2 * DEG), 0] });
  return st;
}
const ENV = { rho: RHO, windNED: [0, 0, 0], tempC: 15 };
const cmdFor = (model) => ({ rotorOmegaCmd: new Float64Array(model.rotors.length), servoCmd: Float64Array.from(model.servos.map((s) => s.init ?? 0)) });

test('builder / schema: aero switches default ON, override through params.aero, schema entries for the campaign', () => {
  const m = buildVehicle(getPreset('quadplane'));
  assert.deepEqual(m.aero, { ...AERO_DEFAULTS });
  assert.ok(m.surfaces.every((s) => s.flapStall === true));
  const p = getPreset('quadplane'); p.aero = { dynamicStall: false, flapStall: false, dsT1: 2 };
  const m2 = buildVehicle(p);
  assert.equal(m2.aero.dynamicStall, false); assert.equal(m2.aero.downwashLag, true); assert.equal(m2.aero.dsT1, 2);
  assert.ok(m2.surfaces.every((s) => s.flapStall === false));
  for (const k of ['aero.dynamicStall', 'aero.downwashLag', 'aero.flapStall', 'aero.dsT1', 'aero.dsT2', 'aero.dsMaxDelay']) {
    assert.ok(PARAM_SCHEMA.some((e) => e.key === k), `schema entry ${k}`);
  }
  // shown only where the params carry them (presets do not: UI unchanged)
  assert.ok(!schemaFor(getPreset('quadplane')).some((e) => e.key.startsWith('aero.')));
  assert.equal(schemaFor(p).filter((e) => e.key.startsWith('aero.')).length, 3);
});

test('plant: state layout (2 per strip + downwash), equilibrium start, aeroState carried, static evaluate when absent', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  const P = createPhysics(model);
  const nStrips = model.surfaces.reduce((a, s) => a + s.strips.length, 0);
  const nDw = model.surfaces.filter((s) => s.downwash && s.group !== 'wing').length;
  assert.equal(P.aeroStates.nStates, 2 * nStrips + nDw);
  assert.ok(P.aeroStates.downwashArms.filter((x) => x > 0).every((x) => x > 0.6 && x < 1.4), 'tail arms');
  const off = createPhysics(buildVehicle({ ...getPreset('tilt-2p2'), aero: { dynamicStall: false, downwashLag: false } }));
  assert.equal(P.N - off.N, P.aeroStates.nStates);
  const st0 = trimLikeState(P, model, 17);
  assert.equal(st0.aeroState, null);
  const ev0 = P.evaluate(st0, cmdFor(model), ENV);
  assert.equal(ev0.aeroModel.statesActive, false);
  const st1 = P.step(st0, cmdFor(model), ENV, 0.002);
  assert.ok(st1.aeroState instanceof Float64Array && st1.aeroState.length === P.aeroStates.nStates);
  const sep = st1.aeroState.subarray(0, P.aeroStates.nSeparation);
  assert.ok(sep.every((v) => v >= 0 && v <= 1));
  const ev1 = P.evaluate(st1, cmdFor(model), ENV);
  assert.equal(ev1.aeroModel.statesActive, true);
  // the wing separation measure is the simulator's q·A-weighted strip σ (Simulator._wingStallFraction)
  let num = 0, den = 0;
  for (const sf of ev1.surfaces) {
    if (sf.group !== 'wing' && sf.group !== 'rearwing') continue;
    const surf = model.surfaces.find((x) => x.name === sf.name);
    sf.strips.forEach((d, i) => { const w = d.q * surf.strips[i].area; num += w * d.sigma; den += w; });
  }
  near(ev1.wingSeparation, num / den, 1e-12, 'wingSeparation');
  assert.ok(ev1.stallLoad >= 0 && ev1.stallLoad <= ev1.wingSeparation + 1e-12);
  // switched off: no aero states at all, identical evaluation
  const so = off.step(off.initialState({ pos: [0, 0, -30], vel: [17, 0, 0] }), cmdFor(model), ENV, 0.002);
  assert.equal(so.aeroState, null);
});

test('plant: in steady flow the states stay on the static equilibrium (dynamic ≡ static forces); a pitch-up separates later', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const P = createPhysics(model);
  const Pst = createPhysics(buildVehicle({ ...getPreset('quadplane'), aero: { dynamicStall: false, downwashLag: false } }));
  // constant flow: hold the body still in a 17 m/s wind (no gravity effect on the aero states over a few steps)
  const env = { ...ENV, windNED: [-17, 0, 0] };
  const q = [Math.cos(3 * DEG), 0, Math.sin(3 * DEG), 0];
  let st = P.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q });
  st = P.step(st, cmdFor(model), env, 1e-6);   // equilibrium start; 1 µs later the flow has not changed
  // re-impose the same kinematic state, keep the integrated aero states
  const st2 = { ...P.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q }), aeroState: st.aeroState };
  const a = P.evaluate(st2, cmdFor(model), env), b = Pst.evaluate(Pst.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q }), cmdFor(model), env);
  for (let i = 0; i < 3; i++) { near(a.Fbody[i], b.Fbody[i], 1e-7 * (1 + Math.abs(b.Fbody[i])), `F${i}`); near(a.Mbody[i], b.Mbody[i], 1e-7 * (1 + Math.abs(b.Mbody[i])), `M${i}`); }
  near(a.wingSeparation, a.wingSeparationStatic, 1e-9);
  // sudden pitch-up to 22° (flow held): statically the wing is stalled at once, the states lag by ≈ (T1+T2) c/V
  const qUp = [Math.cos(11 * DEG), 0, Math.sin(11 * DEG), 0];
  let s3 = { ...P.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q: qUp }), aeroState: st.aeroState };
  const e0 = P.evaluate(s3, cmdFor(model), env);
  assert.ok(e0.wingSeparationStatic > 0.8 && e0.wingSeparation < 0.2, `lag: static ${e0.wingSeparationStatic}, dynamic ${e0.wingSeparation}`);
  for (let k = 0; k < 200; k++) {   // 0.4 s ≈ 22 c/V ≈ 7 τ1
    const n = P.step(s3, cmdFor(model), env, 0.002);
    s3 = { ...s3, aeroState: n.aeroState };
  }
  const e1 = P.evaluate(s3, cmdFor(model), env);
  near(e1.wingSeparation, e1.wingSeparationStatic, 0.01, 'relaxed after 0.4 s');
});

test('regression: steady cruise trim forces of every preset are unchanged by the separation / downwash states', () => {
  for (const id of ['tilt-2p2', 'quadplane', 'tailsitter-quad', 'osprey', 'tiltwing-tandem', 'tilt-tri', 'tilt-quad']) {
    const pOn = getPreset(id), pOff = { ...getPreset(id), aero: { dynamicStall: false, downwashLag: false } };
    const mOn = buildVehicle(pOn), mOff = buildVehicle(pOff);
    const Pon = createPhysics(mOn), Poff = createPhysics(mOff);
    const env = { ...ENV, windNED: [-16, 0, 0] };
    const q = [Math.cos(2 * DEG), 0, Math.sin(2 * DEG), 0];   // 4° body pitch in a 16 m/s head wind (cruise-like flow)
    const cmd = cmdFor(mOn);
    let s = Pon.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q });
    s = Pon.step(s, cmd, env, 1e-6);
    const a = Pon.evaluate({ ...Pon.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q }), aeroState: s.aeroState }, cmd, env);
    const b = Poff.evaluate(Poff.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q }), cmd, env);
    for (let i = 0; i < 3; i++) { near(a.Fbody[i], b.Fbody[i], 1e-7 * (1 + Math.abs(b.Fbody[i])), `${id} F${i}`); near(a.Mbody[i], b.Mbody[i], 1e-7 * (1 + Math.abs(b.Mbody[i])), `${id} M${i}`); }
  }
});

test('plant API: aeroEquilibrium() is the step() start state and a fixed point (aeroStateDot = 0 in steady flow)', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  const P = createPhysics(model);
  const env = { ...ENV, windNED: [-17, 0, 0] };
  const q = [Math.cos(2 * DEG), 0, Math.sin(2 * DEG), 0];
  const st = P.initialState({ pos: [0, 0, -30], vel: [0, 0, 0], q });
  const a0 = P.aeroEquilibrium(st, cmdFor(model), env);
  assert.ok(a0 instanceof Float64Array && a0.length === P.aeroStates.nStates);
  assert.equal(P.evaluate(st, cmdFor(model), env).aeroStateDot, null, 'no derivative while not initialised');
  const st1 = P.step(st, cmdFor(model), env, 1e-6);
  for (let j = 0; j < a0.length; j++) near(st1.aeroState[j], a0[j], 1e-9, `state ${j}`);
  const ev = P.evaluate({ ...st, aeroState: a0 }, cmdFor(model), env);
  assert.ok(ev.aeroStateDot instanceof Float64Array);
  for (let j = 0; j < a0.length; j++) near(ev.aeroStateDot[j], 0, 1e-9, `dot ${j}`);
  // a larger lagged downwash angle at the tail lowers the tail lift: nose-up pitching moment
  const k = P.aeroStates.downwashOffsets.find((o) => o >= 0);
  const a1 = Float64Array.from(a0); a1[k] += 0.02;
  const ev1 = P.evaluate({ ...st, aeroState: a1 }, cmdFor(model), env);
  assert.ok(ev1.Mbody[1] > ev.Mbody[1], `dM ${ev1.Mbody[1] - ev.Mbody[1]}`);
  assert.equal(createPhysics(buildVehicle({ ...getPreset('tilt-2p2'), aero: { dynamicStall: false, downwashLag: false } })).aeroEquilibrium(st, cmdFor(model), env), null);
});

test('downwash lag adds the classical M_α̇ pitch damping: short-period overshoot shrinks as predicted by M_α̇ ≈ M_q·dε/dα', async () => {
  // Nonlinear plant (authority.js time-domain check: w + 0.3 m/s at the trimmed cruise, controls frozen). Without the lag
  // the plant matches the quasi-steady linearisation; with it the tail sees ε(t) ≈ ε_qs(t − l_t/V), i.e. the extra
  // damping M_α̇ = M_q,tail·dε/dα (Etkin & Reid §5.4; M_q is almost all tail on these layouts, so ≈ M_q·dε/dα is an
  // upper-bound estimate). Second-order estimate: ζ' = ζ + (−M_α̇)/(2 ω_n), overshoot ∝ exp(−πζ/√(1 − ζ²)).
  const { authorityContext, makePoint, linearize, openLoopModes, timeDomainCheck } = await import('../src/analysis/authority.js');
  const { fwTrim } = await import('../src/analysis/trim.js');
  const resp = (aero) => {
    const m = buildVehicle({ ...getPreset('tilt-2p2'), aero });
    const actx = authorityContext(m, { tempC: 15, soc: 0.6 });
    const V = m.control.cruiseSpeed, tr = fwTrim(actx.ctx, V);
    assert.ok(tr.converged);
    const pt = makePoint(actx, tr, { label: 'cruise', kind: 'cruise', mode: 'fw', V, chi: 1, accel: 0 });
    const lin = linearize(pt);
    const r = timeDomainCheck(pt, lin, { w: 0.3 }, { T: 1 });
    const jw = r.names.indexOf('w');
    return { r, lin, pt, m, wMin: Math.min(...r.nl.map((x) => x[jw])), wLinMin: Math.min(...r.lin.map((x) => x[jw])) };
  };
  const off = resp({ downwashLag: false }), on = resp({});
  assert.ok(off.r.relErrMax < 0.05, `quasi-steady plant = linearisation (${off.r.relErrMax})`);
  const md = openLoopModes(off.pt, off.lin, { regime: 'fw' });
  const sp = md.longitudinal.find((x) => x.label === 'short period');
  const dEps = off.m.surfaces.find((s) => s.downwash && s.group !== 'wing').downwash.dEpsDAlpha;
  const zeta2 = sp.zeta + (-md.derivatives.Mq * dEps) / (2 * sp.wn);
  const os = (z) => Math.exp(-Math.PI * z / Math.sqrt(1 - z * z));
  const predicted = os(zeta2) / os(sp.zeta);
  const observed = on.wMin / off.wMin;   // both negative (overshoot of the w recovery)
  assert.ok(off.wMin < 0 && on.wMin < 0 && on.wMin > off.wMin, `overshoot off ${off.wMin}, on ${on.wMin}`);
  assert.ok(observed > 0.6 * predicted && observed < 1.6 * predicted, `overshoot ratio ${observed.toFixed(3)} vs predicted ${predicted.toFixed(3)}`);
  // the initial decay (before ε has lagged appreciably) is the same
  near(on.r.nl[1][2], off.r.nl[1][2], 0.01 * 0.3, 'first sample');
});
