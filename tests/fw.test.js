// Tests for src/control/fw.js (TECS, L1 lateral guidance, coordinated-turn helper).
//
// Longitudinal plant (point mass in the vertical plane, Sky3-class numbers from research note 03):
//   m V̇ = T cosα − D − m g sinγ,   m V γ̇ = L + T sinα − m g cosγ,   ḣ = V sinγ,   α = θ − γ,
//   C_L = C_L0 + C_Lα α (clamped to ±C_Lmax = stall), C_D = C_D0 + k C_L² (k = 1/(π e AR)),
//   pitch attitude follows θ_sp with a first-order lag τ_θ (attitude loop), thrust follows T_cmd with
//   τ_T (motor/prop), thrust saturates at T_max. RK4, 100 Hz, TECS called every step.
// Lateral plant: constant-airspeed kinematic aircraft, ψ̇ = g tanφ / V, roll follows φ_sp with lag
//   τ_φ, ground velocity = air velocity + wind.
import test from 'node:test';
import assert from 'node:assert/strict';
import { Tecs, LateralGuidance, FwAttitudeSetpoint, fwAttitudeSetpoint, coordinatedTurnYawRate } from '../src/control/fw.js';
import { AttitudeController } from '../src/control/attitude.js';
import { G0, DEG, qFromEuler, qMul, qConj } from '../src/core/math.js';

const AC0 = { m: 9.5, S: 0.70, CL0: 0.3, CLa: 5.0, CLmax: 1.25, CD0: 0.035, k: 1 / (Math.PI * 0.8 * 8.93), rho: 1.225, tauTheta: 0.25, tauT: 0.15, Tmax: 40 };

function makePlant(AC) {
  const aero = (V, a) => {
    const CL = Math.max(-AC.CLmax, Math.min(AC.CLmax, AC.CL0 + AC.CLa * a));
    const q = 0.5 * AC.rho * V * V;
    return { L: q * AC.S * CL, D: q * AC.S * (AC.CD0 + AC.k * CL * CL) };
  };
  const derivs = (s, u) => {
    const [, V, gam, th, T] = s;
    const a = th - gam;
    const { L, D } = aero(V, a);
    return [V * Math.sin(gam), (T * Math.cos(a) - D) / AC.m - G0 * Math.sin(gam), (L + T * Math.sin(a) - AC.m * G0 * Math.cos(gam)) / (AC.m * V),
      (u.th - th) / AC.tauTheta, (Math.min(Math.max(u.T, 0), AC.Tmax) - T) / AC.tauT];
  };
  const trim = (V) => { // level flight: Newton on α
    let a = 0.05;
    for (let i = 0; i < 60; i++) {
      const { L, D } = aero(V, a);
      const T = D / Math.cos(a);
      const q = 0.5 * AC.rho * V * V;
      a -= (L + T * Math.sin(a) - AC.m * G0) / (q * AC.S * AC.CLa + D);
    }
    const { D } = aero(V, a);
    return { alpha: a, T: D / Math.cos(a), D };
  };
  return { derivs, trim, aero };
}

function flyTecs(tecsOpts, spFn, { AC = AC0, V0 = 18, T = 60, dt = 0.01 } = {}) {
  const P = makePlant(AC);
  const tr = P.trim(V0);
  let s = [0, V0, 0, tr.alpha, tr.T];
  const tecs = new Tecs({ mass: AC.m, thrustMax: AC.Tmax, ...tecsOpts });
  tecs.reset({ thrust: tr.T, pitch: tr.alpha, h: 0, V: V0 });
  const hist = [];
  for (let i = 0, n = Math.round(T / dt); i < n; i++) {
    const t = i * dt;
    const d0 = P.derivs(s, { th: s[3], T: s[4] }); // V̇ "measurement" (accelerometer-based estimate)
    const o = tecs.update(dt, { h: s[0], hDot: s[1] * Math.sin(s[2]), V: s[1], Vdot: d0[1] }, spFn(t));
    const u = { th: o.pitchSp, T: o.thrust };
    const k1 = P.derivs(s, u), k2 = P.derivs(s.map((x, j) => x + dt / 2 * k1[j]), u);
    const k3 = P.derivs(s.map((x, j) => x + dt / 2 * k2[j]), u), k4 = P.derivs(s.map((x, j) => x + dt * k3[j]), u);
    s = s.map((x, j) => x + dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]));
    hist.push({ t, h: s[0], V: s[1], gam: s[2], th: s[3], T: s[4], o: { ...o } });
  }
  return { hist, tecs, trim: tr, plant: P };
}

const maxAbs = (arr) => Math.max(...arr.map(Math.abs));
/** Peak |error| in consecutive windows — a decaying sequence means no sustained oscillation. */
function windowPeaks(hist, key, target, t0, t1, n) {
  const w = (t1 - t0) / n, out = [];
  for (let i = 0; i < n; i++) out.push(maxAbs(hist.filter((x) => x.t >= t0 + i * w && x.t < t0 + (i + 1) * w).map((x) => x[key] - target)));
  return out;
}

// ------------------------------------------------------------------ TECS
test('TECS: trimmed level flight is an equilibrium (bumpless reset)', () => {
  const { hist } = flyTecs({}, () => ({ hSp: 0, Vsp: 18 }), { T: 60 });
  assert.ok(maxAbs(hist.map((x) => x.h)) < 1e-3, 'altitude drift');
  assert.ok(maxAbs(hist.map((x) => x.V - 18)) < 1e-3, 'speed drift');
});

test('TECS: +20 m altitude step — decoupled climb at constant speed, no overshoot, analytic climb thrust', () => {
  const { hist, trim, plant } = flyTecs({}, (t) => ({ hSp: t >= 1 ? 20 : 0, Vsp: 18 }), { T: 80 });
  const hPeak = Math.max(...hist.map((x) => x.h));
  const dV = maxAbs(hist.map((x) => x.V - 18));
  const t90 = hist.find((x) => x.h >= 18).t - 1;
  const climbMax = Math.max(...hist.map((x) => x.V * Math.sin(x.gam)));
  console.log(`    +20 m: overshoot ${(hPeak - 20).toFixed(3)} m, |ΔV|max ${dV.toFixed(2)} m/s, t90 ${t90.toFixed(1)} s, max climb ${climbMax.toFixed(2)} m/s`);
  assert.ok(hPeak - 20 < 1.0, `overshoot ${hPeak - 20}`);
  assert.ok(dV < 0.3, `speed excursion ${dV} m/s (should be decoupled)`);
  assert.ok(t90 < 20, `t90 ${t90}`);
  // ḣ_sp is limited to climbRateMax = 3 m/s; the flight-path loop may overshoot it transiently by ~10 %
  assert.ok(climbMax <= 3 * 1.12, `climb rate ${climbMax} exceeds climbRateMax`);
  const end = hist[hist.length - 1];
  assert.ok(Math.abs(end.h - 20) < 0.02 && Math.abs(end.V - 18) < 0.01);
  // no sustained oscillation: the error envelope decays window by window
  const pk = windowPeaks(hist, 'h', 20, 20, 80, 4);
  for (let i = 1; i < pk.length; i++) assert.ok(pk[i] < pk[i - 1] || pk[i] < 1e-3, `altitude error envelope not decaying: ${pk}`);
  // energy balance in a steady climb (long climb so that ḣ = climbRateMax, V̇ = 0 is reached): the force
  // balance along the path T cosα = D + m g sinγ means TECS must have learnt/commanded exactly that thrust
  const long = flyTecs({}, (t) => ({ hSp: t >= 1 ? 300 : 0, Vsp: 18 }), { T: 40 }).hist;
  for (const x of long.filter((y) => y.t >= 30)) {
    const a = x.th - x.gam;
    const { D } = plant.aero(x.V, a);
    const Tbal = (D + AC0.m * G0 * Math.sin(x.gam)) / Math.cos(a);
    assert.ok(Math.abs(x.V * Math.sin(x.gam) - 3) < 0.01 && Math.abs(x.V - 18) < 0.01, 'steady climb at ḣ_sp = 3 m/s');
    assert.ok(Math.abs(x.o.thrust - Tbal) / Tbal < 0.005, `climb thrust ${x.o.thrust} vs D + m g sinγ = ${Tbal}`);
    assert.ok(x.o.thrust > 2.5 * trim.D, 'climb thrust well above level-flight drag');
  }
});

test('TECS: +3 m/s speed step — speed tracked at constant altitude, drag integrator converges to drag', () => {
  const { hist, tecs, plant } = flyTecs({}, (t) => ({ hSp: 0, Vsp: t >= 1 ? 21 : 18 }), { T: 80 });
  const Vpeak = Math.max(...hist.map((x) => x.V));
  const dh = maxAbs(hist.map((x) => x.h));
  const t90 = hist.find((x) => x.V >= 20.7).t - 1;
  console.log(`    +3 m/s: overshoot ${(Vpeak - 21).toFixed(3)} m/s, |Δh|max ${dh.toFixed(2)} m, t90 ${t90.toFixed(1)} s`);
  assert.ok(Vpeak - 21 < 0.15, `speed overshoot ${Vpeak - 21}`);
  assert.ok(dh < 1.0, `altitude excursion ${dh} m (should be decoupled)`);
  assert.ok(t90 < 25, `t90 ${t90}`);
  const end = hist[hist.length - 1];
  assert.ok(Math.abs(end.V - 21) < 0.01 && Math.abs(end.h) < 0.02);
  const pk = windowPeaks(hist, 'V', 21, 20, 80, 4);
  for (let i = 1; i < pk.length; i++) assert.ok(pk[i] < pk[i - 1] || pk[i] < 1e-3, `speed error envelope not decaying: ${pk}`);
  // steady level flight at 21 m/s: the drag estimate equals the plant's trim thrust (T cosα = D)
  const tr21 = plant.trim(21);
  assert.ok(Math.abs(end.o.dragEstimate - tr21.T) / tr21.T < 0.01, `drag estimate ${end.o.dragEstimate} vs trim thrust ${tr21.T}`);
  // and the pitch integrator has converged to the trim angle of attack
  assert.ok(Math.abs(tecs.Itheta - tr21.alpha) < 0.2 * DEG, `I_θ ${tecs.Itheta / DEG}° vs α_trim ${tr21.alpha / DEG}°`);
});

test('TECS: simultaneous +20 m / +3 m/s, descent −20 m, and robustness to slower actuators and other speeds', () => {
  const both = flyTecs({}, (t) => ({ hSp: t >= 1 ? 20 : 0, Vsp: t >= 1 ? 21 : 18 }), { T: 80 }).hist;
  assert.ok(Math.max(...both.map((x) => x.h)) - 20 < 1.0 && Math.max(...both.map((x) => x.V)) - 21 < 0.3);
  const e = both[both.length - 1];
  assert.ok(Math.abs(e.h - 20) < 0.05 && Math.abs(e.V - 21) < 0.02);
  // descent: sink rate limited to sinkRateMax, speed held
  const dn = flyTecs({}, (t) => ({ hSp: t >= 1 ? -20 : 0, Vsp: 18 }), { T: 80 }).hist;
  const sink = Math.max(...dn.map((x) => -x.V * Math.sin(x.gam)));
  assert.ok(sink <= 2 * 1.08, `sink rate ${sink}`); // sinkRateMax = 2 m/s (+ transient overshoot)
  assert.ok(maxAbs(dn.map((x) => x.V - 18)) < 1.0);
  assert.ok(Math.abs(dn[dn.length - 1].h + 20) < 0.05);
  // robustness: doubled lags, near-stall and fast cruise
  for (const [AC, V0] of [[{ ...AC0, tauTheta: 0.5, tauT: 0.3 }, 18], [AC0, 14.5], [{ ...AC0, tauTheta: 0.5, tauT: 0.3 }, 26]]) {
    for (const step of ['h', 'V']) {
      const { hist } = flyTecs({}, (t) => ({ hSp: step === 'h' && t >= 1 ? 20 : 0, Vsp: step === 'V' && t >= 1 ? V0 + 3 : V0 }), { AC, V0, T: 90 });
      const key = step === 'h' ? 'h' : 'V', tgt = step === 'h' ? 20 : V0 + 3;
      const pk = windowPeaks(hist, key, tgt, 30, 90, 4);
      for (let i = 1; i < pk.length; i++) assert.ok(pk[i] < pk[i - 1] || pk[i] < 2e-3, `V0=${V0} ${step}: envelope ${pk}`);
      assert.ok(pk[pk.length - 1] < 0.02 * Math.abs(tgt - (step === 'h' ? 0 : V0)), `V0=${V0} ${step}: residual ${pk[pk.length - 1]}`);
      const other = step === 'h' ? maxAbs(hist.map((x) => x.V - V0)) : maxAbs(hist.map((x) => x.h));
      assert.ok(other < 1.0, `V0=${V0} ${step}: coupling ${other}`);
    }
  }
});

test('TECS: output limits — thrust, pitch and pitch slew rate', () => {
  const opts = { pitchMin: -10 * DEG, pitchMax: 12 * DEG, vertAccMax: 5, thrustMin: 1 };
  const { hist } = flyTecs(opts, (t) => ({ hSp: t >= 1 ? 200 : 0, Vsp: t > 40 ? 14 : 18 }), { T: 60 });
  for (let i = 1; i < hist.length; i++) {
    const o = hist[i].o, p = hist[i - 1].o;
    assert.ok(o.thrust >= 1 - 1e-12 && o.thrust <= AC0.Tmax + 1e-12);
    assert.ok(o.pitchSp >= opts.pitchMin - 1e-12 && o.pitchSp <= opts.pitchMax + 1e-12);
    assert.ok(Math.abs(o.pitchSp - p.pitchSp) <= (opts.vertAccMax / hist[i].V) * 0.01 * 1.02 + 1e-12, 'pitch slew');
    assert.ok(o.hDotSp <= 3 + 1e-12 && o.hDotSp >= -2 - 1e-12);
  }
  assert.ok(hist.some((x) => x.o.saturated.pitch), 'the pitch limit should have been reached');
});

test('TECS: underspeed protection trades height for airspeed when thrust is insufficient', () => {
  // T_max = 12 N gives only ≈ 0.8 m/s climb capability at 18 m/s; a 100 m climb is demanded.
  const AC = { ...AC0, Tmax: 12 };
  const sp = (t) => ({ hSp: t >= 1 ? 100 : 0, Vsp: 18 });
  const prot = flyTecs({ Vmin: 15, underspeedBand: 2.5 }, sp, { AC, T: 60 }).hist;
  const noProt = flyTecs({ underspeed: false }, sp, { AC, T: 60 }).hist;
  const vMinP = Math.min(...prot.map((x) => x.V)), vMinN = Math.min(...noProt.map((x) => x.V));
  console.log(`    insufficient thrust: min airspeed ${vMinP.toFixed(2)} m/s with protection vs ${vMinN.toFixed(2)} m/s without (stall ≈ 13.2 m/s)`);
  assert.ok(vMinN < 13.2, 'without protection the classic TECS stalls (pitch keeps chasing height)');
  assert.ok(vMinP > 12.5 + 0.5 && vMinP > vMinN + 1, 'protection keeps the airspeed above the fully-undersped speed');
  assert.ok(prot.filter((x) => x.t > 20).every((x) => x.o.thrust > 0.99 * 12), 'full thrust while undersped');
  assert.ok(prot[prot.length - 1].h > 5, 'it still climbs with the energy that is available');
  assert.ok(prot.some((x) => x.o.underspeedRatio > 0));
});

test('TECS: airspeed setpoint is clamped to [Vmin, Vmax] — no permanent underspeed blend, height held', () => {
  // Regression: with an explicit Vmin = 15 m/s, commanding 14 m/s left the speed inside the underspeed
  // band for ever (r ≈ 0.21): V settled at 14.48 m/s with a steady +0.9 m height error, i.e. neither
  // target was met. PX4 constrains the TAS setpoint to [tas_min, tas_max]; then V → Vmin exactly.
  const sp = (t) => ({ hSp: 0, Vsp: t > 1 ? 14 : 18 });
  const { hist } = flyTecs({ Vmin: 15, underspeedBand: 2.5 }, sp, { T: 80 });
  const end = hist[hist.length - 1];
  assert.ok(Math.abs(end.V - 15) < 0.02, `speed ${end.V} (should settle at Vmin = 15)`);
  assert.ok(Math.abs(end.h) < 0.02, `height error ${end.h}`);
  assert.ok(end.o.underspeedRatio === 0 && end.o.Vsp === 15);
  assert.ok(hist.filter((x) => x.t > 40).every((x) => x.o.underspeedRatio === 0), 'underspeed blend must fade out');
  // upper clamp
  const hi = flyTecs({ Vmax: 20 }, (t) => ({ hSp: 0, Vsp: t > 1 ? 24 : 18 }), { T: 80 }).hist;
  assert.ok(Math.abs(hi[hi.length - 1].V - 20) < 0.02 && hi[hi.length - 1].o.Vsp === 20);
  // without an explicit Vmin the setpoint is used as given
  const free = flyTecs({}, (t) => ({ hSp: 0, Vsp: t > 1 ? 15.5 : 18 }), { T: 80 }).hist;
  assert.ok(Math.abs(free[free.length - 1].V - 15.5) < 0.02);
});

test('TECS: an exact drag model leaves the drag integrator ≈ 0; mass is required', () => {
  const P = makePlant(AC0);
  // level-flight drag as a function of V (feed-forward the TECS may be given)
  const dragModel = (V) => P.trim(V).T;
  const { hist, tecs } = flyTecs({ dragModel }, (t) => ({ hSp: 0, Vsp: t >= 1 ? 22 : 18 }), { T: 60 });
  assert.ok(Math.abs(tecs.IT) < 0.05, `I_T = ${tecs.IT} N`);
  assert.ok(Math.abs(hist[hist.length - 1].V - 22) < 0.02);
  assert.throws(() => new Tecs({}));
});

// ------------------------------------------------------------------ lateral guidance
function flyLateral(target, { p0 = [0, -50], psi0 = 0, V = 18, wind = [0, 0], T = 120, tauPhi = 0.3, opts = {}, dt = 0.02 } = {}) {
  const lg = new LateralGuidance({ rollMax: 30 * DEG, ...opts });
  const p = p0.slice();
  let psi = psi0, phi = 0;
  const h = [];
  for (let i = 0, n = Math.round(T / dt); i < n; i++) {
    const vel = [V * Math.cos(psi) + wind[0], V * Math.sin(psi) + wind[1], 0];
    const o = lg.update({ posNED: [p[0], p[1], -50], velNED: vel, V }, target);
    phi = tauPhi > 0 ? phi + (o.rollSp - phi) * (1 - Math.exp(-dt / tauPhi)) : o.rollSp;
    psi += (G0 * Math.tan(phi) / V) * dt;
    p[0] += vel[0] * dt; p[1] += vel[1] * dt;
    h.push({ t: i * dt, p: p.slice(), psi, phi, o });
  }
  return h;
}
const LINE = { lineStart: [0, 0], lineEnd: [1e4, 0] }; // northbound line through the origin

test('L1 line following: converges from a 50 m offset, small overshoot, roll limit respected', () => {
  for (const [p0, psi0, wind, label] of [[[0, -50], 0, [0, 0], 'aligned, left'], [[0, 50], 0, [0, 0], 'aligned, right'],
    [[0, -50], Math.PI / 2, [0, 0], 'heading at the line'], [[0, -50], 0, [0, 5], '5 m/s crosswind']]) {
    const h = flyLateral(LINE, { p0, psi0, wind });
    const xt = h.map((x) => x.p[1]);
    const side = Math.sign(p0[1]);
    const overshoot = Math.max(0, ...xt.map((y) => -side * y));
    const tIn = h.find((x, i) => h.slice(i).every((y) => Math.abs(y.p[1]) < 1)).t;
    console.log(`    line (${label}): overshoot ${overshoot.toFixed(2)} m, |e| < 1 m after ${tIn.toFixed(1)} s, final ${xt[xt.length - 1].toExponential(1)} m`);
    assert.ok(Math.abs(xt[xt.length - 1]) < 0.05, `${label}: final cross-track ${xt[xt.length - 1]}`);
    assert.ok(tIn < 45, `${label}: slow convergence ${tIn}`);
    assert.ok(overshoot < (psi0 === 0 ? 5 : 20), `${label}: overshoot ${overshoot}`);
    assert.ok(h.every((x) => Math.abs(x.o.rollSp) <= 30 * DEG + 1e-12));
    // final course along the track (with crosswind the ground track is along the line, heading crabs)
    const vEnd = [18 * Math.cos(h[h.length - 1].psi) + wind[0], 18 * Math.sin(h[h.length - 1].psi) + wind[1]];
    assert.ok(Math.abs(Math.atan2(vEnd[1], vEnd[0])) < 0.01);
  }
  // mirror symmetry: offsets ±50 m give mirrored roll histories
  const a = flyLateral(LINE, { p0: [0, -50], T: 30 }), b = flyLateral(LINE, { p0: [0, 50], T: 30 });
  for (let i = 0; i < a.length; i += 50) assert.ok(Math.abs(a[i].o.rollSp + b[i].o.rollSp) < 1e-9);
});

test('L1 linearised dynamics: cross-track response has natural period T and damping ζ (ideal roll)', () => {
  // small offset so that η stays small and the roll limit is never hit; ideal roll (τ_φ = 0)
  const period = 15, zeta = 0.75, V = 18;
  const h = flyLateral(LINE, { p0: [0, -2], T: 40, tauPhi: 0, opts: { period, damping: zeta }, dt: 0.005 });
  // compare with the analytic 2nd-order response e(t) = e0·e^{−ζωt}(cos ω_d t + ζ/√(1−ζ²) sin ω_d t)
  const wn = 2 * Math.PI / period, wd = wn * Math.sqrt(1 - zeta * zeta);
  let worst = 0;
  for (const x of h) {
    const t = x.t;
    const eAn = 2 * Math.exp(-zeta * wn * t) * (Math.cos(wd * t) + (zeta / Math.sqrt(1 - zeta * zeta)) * Math.sin(wd * t));
    worst = Math.max(worst, Math.abs(-x.p[1] - eAn));
  }
  console.log(`    L1 small-offset response vs analytic 2nd order (ω_n = 2π/T, ζ): max deviation ${(worst / 2 * 100).toFixed(2)} % of e0`);
  assert.ok(worst < 0.04 * 2, `deviation ${worst} m`);
  void V;
});

test('L1 loiter: holds a circle within 5 m (CW/CCW, from inside/outside, with wind)', () => {
  const R = 80, V = 18;
  const phiSS = Math.atan(V * V / (G0 * R));
  for (const [p0, dir, wind, label] of [[[0, 0], 1, [0, 0], 'from centre, CW'], [[-300, 0], 1, [0, 0], 'from 300 m outside, CW'],
    [[0, -200], -1, [0, 0], 'CCW'], [[0, -200], 1, [4, 0], 'CW, 4 m/s wind']]) {
    const h = flyLateral({ center: [0, 0], radius: R, dir }, { p0, wind, T: 200 });
    const tail = h.filter((x) => x.t > 100);
    const err = maxAbs(tail.map((x) => Math.hypot(x.p[0], x.p[1]) - R));
    // direction of circulation: sign of the angular momentum about the centre (+ = clockwise from above in NED)
    const x = tail[tail.length - 1];
    const vel = [V * Math.cos(x.psi) + wind[0], V * Math.sin(x.psi) + wind[1]];
    const circ = Math.sign(x.p[0] * vel[1] - x.p[1] * vel[0]);
    console.log(`    loiter (${label}): max radius error ${err.toFixed(2)} m over the last 100 s`);
    assert.equal(circ, dir, `${label}: wrong direction`);
    assert.ok(err < 5, `${label}: radius error ${err}`);
    assert.equal(x.o.mode, 'loiter');
    if (wind[0] === 0) {
      // steady bank equals the coordinated-turn bank for the circle: tanφ = V²/(gR)
      assert.ok(Math.abs(Math.abs(x.phi) - phiSS) < 1 * DEG, `bank ${x.phi / DEG}° vs ${phiSS / DEG}°`);
      assert.ok(err < 0.5);
    }
  }
});

test('course hold, degenerate inputs and output fields', () => {
  const h = flyLateral({ course: 1.0 }, { p0: [0, 0], psi0: -1.5, T: 40 });
  assert.ok(Math.abs(h[h.length - 1].psi - 1.0) < 1e-3);
  const lg = new LateralGuidance();
  // zero ground speed (e.g. still in hover), 2-D/3-D inputs, coincident line points: finite outputs
  for (const tgt of [LINE, { lineStart: [5, 5], lineEnd: [5, 5] }, { center: [0, 0], radius: 50, dir: 1 }, { course: 2 }, {}, null, undefined]) {
    const o = lg.update({ posNED: [0, 0, -10], velNED: [0, 0, 0], V: 0 }, tgt);
    assert.ok(Number.isFinite(o.rollSp) && Number.isFinite(o.courseSp));
    const o2 = lg.update({ posNED: [0, 0, 0], velNED: [10, 1, 0], V: 10 }, tgt);
    assert.ok(Number.isFinite(o2.rollSp) && Math.abs(o2.rollSp) <= 30 * DEG + 1e-12);
  }
  // left of a northbound line, flying north ⇒ positive cross-track, turn right (positive roll), course east of north
  const o = lg.update({ posNED: [0, -20, 0], velNED: [18, 0, 0], V: 18 }, LINE);
  assert.ok(o.crossTrack > 0 && o.rollSp > 0 && o.courseSp > 0);
  assert.ok(Math.abs(lg.l1Distance(18) - 0.75 * 15 * 18 / Math.PI) < 1e-12);
});

// ------------------------------------------------------------------ coordinated turn
test('coordinated turn: yaw-rate feed-forward and exact body rates of a steady banked turn', () => {
  const phi = 25 * DEG, th = 6 * DEG, V = 18;
  assert.ok(Math.abs(coordinatedTurnYawRate(phi, th, V) - G0 * Math.tan(phi) * Math.cos(th) / V) < 1e-15);
  assert.ok(Math.abs(coordinatedTurnYawRate(phi, 0, 1) - G0 * Math.tan(phi) / 5) < 1e-15, 'V floor');
  assert.ok(Number.isFinite(coordinatedTurnYawRate(Math.PI / 2, 0, 18)), 'roll clamp at 80°');
  const fa = new FwAttitudeSetpoint({ rollMax: 30 * DEG });
  const r = fa.compute({ rollSp: phi, pitchSp: th, yaw: 0.3, V });
  // body rates from finite differences of the attitude of a steady turn ψ(t) = ψ0 + ψ̇ t
  const psiDot = G0 * Math.tan(phi) / V;
  const dt = 1e-5;
  const q0 = qFromEuler(phi, th, 0.3), q1 = qFromEuler(phi, th, 0.3 + psiDot * dt);
  const dq = qMul(qConj(q0), q1);
  const wFD = [2 * dq[1] / dt, 2 * dq[2] / dt, 2 * dq[3] / dt];
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(r.bodyRateFF[k] - wFD[k]) < 1e-6, `body rate ${k}: ${r.bodyRateFF[k]} vs ${wFD[k]}`);
  assert.ok(Math.abs(r.headingRate - psiDot) < 1e-15);
  // r = g sinφ cosθ / V (research note 03 §5)
  assert.ok(Math.abs(r.bodyRateFF[2] - G0 * Math.sin(phi) * Math.cos(th) / V) < 1e-12);
  // the attitude controller's world-z feed-forward reproduces those body rates when fed ψ̇
  const ac = new AttitudeController({ rateMax: 10 });
  const w = ac.rateSetpoint(r.qSp, r.qSp, r.headingRate);
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(w[k] - r.bodyRateFF[k]) < 1e-12);
  // limits and the functional form
  const c = fwAttitudeSetpoint({ rollSp: 1.2, pitchSp: -1, yaw: 0, V: 18 }, { rollMax: 30 * DEG, pitchMin: -15 * DEG });
  assert.ok(Math.abs(c.rollSp - 30 * DEG) < 1e-15 && Math.abs(c.pitchSp + 15 * DEG) < 1e-15);
  // physics: a point mass with horizontal acceleration g·tanφ ⊥ velocity turns at exactly g tanφ / V
  let vx = V, vy = 0;
  const h = 1e-4;
  for (let i = 0; i < 10000; i++) {
    const a = G0 * Math.tan(phi) / V;
    const nvx = vx - a * vy * h, nvy = vy + a * vx * h; // a ⊥ v (right turn)
    const s = V / Math.hypot(nvx, nvy); vx = nvx * s; vy = nvy * s;
  }
  assert.ok(Math.abs(Math.atan2(vy, vx) - psiDot * 1.0) < 1e-3);
});
