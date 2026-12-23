// Tests for src/analysis/liftingline.js — the independent finite-wing check of audit F14.
// Reference values are analytic (elliptic wing, 2-D limit, symmetry), classical closed forms (Jones' edge-corrected
// lifting line for rectangular wings, Helmbold/DATCOM sweep trend) or an independent Glauert-series Prandtl solution
// that shares no code path with the Weissinger solver except the planform description.
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  weissinger, prandtlLiftingLine, ellipticPlanform, taperedPlanform, planformFromWingParams,
  stripWing, stripWingAtCL, compareWing, KROO_KV,
} from '../src/analysis/liftingline.js';
import { lowSpeedCLalpha } from '../src/physics/aero.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';

const DEG = Math.PI / 180;
const PI = Math.PI;
const near = (a, b, tol, msg = '') => assert.ok(Math.abs(a - b) <= tol, `${msg} expected ${b}, got ${a} (tol ${tol})`);
const rel = (a, b, rtol, msg = '') => assert.ok(Math.abs(a - b) <= rtol * Math.abs(b), `${msg} expected ${b}, got ${a} (rel tol ${rtol})`);

// ------------------------------------------------------------------ analytic / classical benchmarks

test('elliptic wing: e_inv = 1 (to 0.5 %), lift slope between the lifting-surface (Helmbold) and Prandtl values', () => {
  for (const AR of [4, 6, 8, 12]) {
    const pf = ellipticPlanform(AR, 4 / PI);   // b = AR, S = π b c0 / 4 = AR ⇒ aspect ratio AR
    near(pf.AR, AR, 1e-12, 'aspect ratio');
    const ll = weissinger(pf, { n: 40 });
    const r = ll.at(5 * DEG);
    assert.ok(r.eInv >= 0.995 && r.eInv <= 1.0005, `AR ${AR}: e_inv ${r.eInv}`);
    const prandtl = (2 * PI * AR) / (AR + 2);
    assert.ok(ll.CLalpha < prandtl, `AR ${AR}: Weissinger ${ll.CLalpha} must be below Prandtl ${prandtl} (chordwise effect)`);
    assert.ok(ll.CLalpha > 0.95 * lowSpeedCLalpha(AR), `AR ${AR}: ${ll.CLalpha} vs Helmbold ${lowSpeedCLalpha(AR)}`);
    // span loading: Prandtl theory gives uniform c_l on an elliptic planform; the extended lifting line (a lifting-
    // surface approximation) keeps it uniform inboard and lets it fall off near the tips, where the 3/4-chord control
    // point approaches the bound vortex (converged in n: −6 % at η = 0.9 for A = 4, −5 % for A = 8)
    const cl = r.cl;
    const mid = cl[Math.floor(cl.length / 2)];
    for (let j = 0; j < cl.length; j++) {
      const eta = Math.abs(ll.y[j]) / (AR / 2);
      if (eta < 0.5) rel(cl[j], mid, 0.01, `AR ${AR} c_l(η ${eta.toFixed(3)})`);
      else if (eta < 0.95) assert.ok(cl[j] <= mid * 1.001 && cl[j] >= 0.88 * mid, `AR ${AR} c_l(η ${eta.toFixed(3)}) = ${cl[j] / mid}`);
    }
  }
});

test('Glauert-series Prandtl solver reproduces the classical elliptic-wing results exactly', () => {
  const AR = 8, pf = ellipticPlanform(AR, 4 / PI);
  const p = prandtlLiftingLine(pf, { M: 20 });
  rel(p.CLalpha, (2 * PI * AR) / (AR + 2), 1e-6, 'C_Lα = 2πA/(A+2)');
  near(p.at(0.1).eInv, 1, 1e-6, 'e = 1');
});

test('rectangular wings: Weissinger lift slope within 2 % of Jones edge-corrected lifting line 2πA/(A+3)', () => {
  for (const AR of [4, 6, 8, 10]) {
    const ll = weissinger(taperedPlanform(AR, 1, 1));
    rel(ll.CLalpha, (2 * PI * AR) / (AR + 3), 0.02, `AR ${AR}`);
  }
});

test('Weissinger and Prandtl span efficiencies bracket each other consistently and both approach 1 for an elliptic wing', () => {
  for (const [AR, lam] of [[6, 1], [8, 1], [8, 0.5], [9, 0.7]]) {
    const pf = taperedPlanform(AR, 2 / (1 + lam), (2 * lam) / (1 + lam));
    const w = weissinger(pf).at(5 * DEG).eInv, p = prandtlLiftingLine(pf).at(5 * DEG).eInv;
    assert.ok(w >= p - 1e-3, `AR ${AR} λ ${lam}: Weissinger e ${w} vs Prandtl ${p}`);
    assert.ok(w - p < 0.05, `AR ${AR} λ ${lam}: methods differ by ${w - p}`);
    assert.ok(w < 1 && p < 1, 'non-elliptic loading ⇒ e < 1');
  }
});

test('optimum straight taper (unswept, untwisted, AR 8) lies at λ ≈ 0.3–0.5 with e_inv ≥ 0.99', () => {
  let best = { lam: 0, e: 0 };
  for (const lam of [0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1]) {
    const e = weissinger(taperedPlanform(8, 2 / (1 + lam), (2 * lam) / (1 + lam))).at(5 * DEG).eInv;
    if (e > best.e) best = { lam, e };
  }
  assert.ok(best.lam >= 0.3 && best.lam <= 0.5, `optimum taper ${best.lam}`);
  assert.ok(best.e >= 0.99, `optimum e ${best.e}`);
});

test('sweep: lift-slope reduction within 3 % of the Helmbold/DATCOM trend (half-chord sweep = quarter-chord for λ = 1)', () => {
  const AR = 6;
  const base = weissinger(taperedPlanform(AR, 1, 1)).CLalpha;
  for (const sw of [20, 30, 45]) {
    const ratio = weissinger(taperedPlanform(AR, 1, 1, { sweepC4: sw * DEG })).CLalpha / base;
    const ref = lowSpeedCLalpha(AR, 2 * PI, sw * DEG) / lowSpeedCLalpha(AR, 2 * PI, 0);
    rel(ratio, ref, 0.03, `sweep ${sw}°`);
    assert.ok(ratio < 1, 'sweep reduces lift slope');
  }
});

test('2-D limit: very high aspect ratio recovers the section lift slope a0 (control point at a0·c/4π)', () => {
  for (const a0 of [2 * PI, 5.7]) {
    const ll = weissinger(taperedPlanform(400, 1, 1, { a0 }), { n: 60 });
    rel(ll.CLalpha, (a0 * 400) / (400 + a0 / PI * (1 + 0.0)), 0.02, `a0 ${a0}`);
    rel(ll.CLalpha, a0, 0.02, `a0 ${a0} (2-D)`);
  }
});

test('resolution convergence: C_Lα and e_inv change < 0.5 % from n = 30 to n = 80 (main wing, tailsitter wing)', () => {
  for (const id of ['tilt-2p2', 'tailsitter-quad']) {
    const pf = planformFromWingParams(getPreset(id).wing);
    const a = weissinger(pf, { n: 30 }), b = weissinger(pf, { n: 80 });
    rel(a.CLalpha, b.CLalpha, 0.005, `${id} C_Lα`);
    rel(a.atCL(0.6).eInv, b.atCL(0.6).eInv, 0.005, `${id} e_inv`);
  }
});

test('symmetry and linearity: zero-lift angle of an untwisted wing equals the section zero-lift angle; twist adds a CL0 shift only', () => {
  const pf = taperedPlanform(8, 1.2, 0.6, { alphaL0: -3 * DEG, a0: 5.8 });
  const ll = weissinger(pf);
  near(ll.alphaZeroLift, -3 * DEG, 1e-9, 'α_L0 wing = α_L0 section (untwisted)');
  // the linear decomposition is exact: at(α) lift is affine in α
  const c1 = ll.at(2 * DEG).CL, c2 = ll.at(4 * DEG).CL, c3 = ll.at(6 * DEG).CL;
  near(c3 - c2, c2 - c1, 1e-12, 'affine C_L(α)');
  // washout: zero-lift angle moves up (tip nose-down ⇒ need more root incidence), induced drag at C_L = 0 is > 0
  const tw = weissinger(taperedPlanform(8, 1.2, 0.6, { alphaL0: -3 * DEG, a0: 5.8, washout: -4 * DEG }));
  assert.ok(tw.alphaZeroLift > ll.alphaZeroLift, 'washout raises the wing zero-lift angle');
  assert.ok(tw.atCL(0).CDi > 0, 'twisted wing has induced drag at zero net lift');
  near(ll.atCL(0).CDi, 0, 1e-12, 'untwisted wing: no induced drag at zero lift');
});

test('critical-section C_Lmax: untwisted rectangular wing reaches c_l,max first at the root, tapered wing further out', () => {
  const rect = weissinger(taperedPlanform(8, 1, 1)).clmaxCritical(1.2);
  assert.ok(rect.etaCrit < 0.1, `rectangular critical section at η ${rect.etaCrit}`);
  assert.ok(rect.factor < 1 && rect.factor > 0.85, `rect factor ${rect.factor}`);
  const tap = weissinger(taperedPlanform(8, 1.6, 0.4)).clmaxCritical(1.2);
  assert.ok(tap.etaCrit > rect.etaCrit + 0.2, `λ = 0.25 critical section moves outboard (η ${tap.etaCrit})`);
});

// ------------------------------------------------------------------ strip model extraction and preset comparison

test('strip-model extraction: affine C_L(α) below stall, lift-dependent drag = C_L²/(π e A) for an untwisted wing', () => {
  const p = getPreset('tilt-2p2');
  const m = buildVehicle(p);
  const s0 = stripWing(m, 0), s2 = stripWing(m, 2 * DEG), s4 = stripWing(m, 4 * DEG);
  near(s4.CL - s2.CL, s2.CL - s0.CL, 2e-3, 'linear lift below stall');
  const st = stripWingAtCL(m, 0.6);
  near(st.CL, 0.6, 1e-6, 'secant solve on C_L');
  const w = m.surfaces.find((s) => s.group === 'wing');
  rel(st.CDld, (0.6 * 0.6) / (PI * w.e * w.AR), 0.03, 'strip lift-dependent drag');
});

test('preset comparison is finite and physically ordered for the three main designs', () => {
  for (const id of ['tilt-2p2', 'quadplane', 'tailsitter-quad']) {
    const p = getPreset(id);
    const m = buildVehicle(p);
    const c = compareWing(p, m, { CLcruise: 0.55, CLs: { high: 5 } });
    assert.ok(c.ll.CLalpha > 3.5 && c.ll.CLalpha < 5.5, `${id} LL C_Lα ${c.ll.CLalpha}`);
    rel(c.ll.CLalpha, c.strip.CLalpha, 0.08, `${id} lift slopes agree to 8 %`);
    const cr = c.points.find((q) => q.label === 'cruise');
    assert.ok(cr.ll.eInv > 0.95 && cr.ll.eInv <= 1, `${id} e_inv ${cr.ll.eInv}`);
    // Oswald estimate is below the inviscid one and ordered by K_v
    assert.ok(cr.eEst.high < cr.eEst.nominal && cr.eEst.nominal < cr.eEst.low && cr.eEst.low < cr.ll.eInv, `${id} e_est ordering`);
    assert.ok(Number.isFinite(cr.eCal.nominal) && cr.eCal.nominal > 0.5 && cr.eCal.nominal < 1, `${id} e_cal ${cr.eCal.nominal}`);
    // a point above the strip model's C_Lmax is reported for the lifting line only
    assert.equal(c.points.find((q) => q.label === 'high').strip, null);
    assert.ok(c.ll.clmaxCrit.CLmax > 0.7 && c.ll.clmaxCrit.CLmax < 1.4, `${id} critical-section C_Lmax`);
    assert.equal(KROO_KV.nominal, 0.38);
  }
});

test('calibration closes the gap: a model built with e = e_cal has the target lift-dependent drag at that C_L', () => {
  const p = getPreset('quadplane');
  const c = compareWing(p, buildVehicle(p), { CLcruise: 0.63 });
  const cr = c.points[0];
  const p2 = { ...p, wing: { ...p.wing, e: cr.eCal.nominal } };
  const c2 = compareWing(p2, buildVehicle(p2), { CLcruise: 0.63 });
  near(c2.points[0].dCD.nominal, 0, 2e-5, 'residual lift-dependent drag difference after calibration');
});

test('Kroo fuselage factor s = 1 − 2(d/b)²: 1/e_est rises by (1/s − 1)/e_inv, e_cal falls; width 0 disables it', () => {
  const p = getPreset('tilt-2p2');
  const m = buildVehicle(p);
  const a = compareWing(p, m, { CLcruise: 0.6, fuselageWidth: 0 }), b = compareWing(p, m, { CLcruise: 0.6 });
  const s = 1 - 2 * (p.fuselage.width / p.wing.span) ** 2;
  near(a.fuselage.s, 1, 1e-12); near(b.fuselage.s, s, 1e-12);
  const pa = a.points[0], pb = b.points[0];
  near(1 / pb.eEst.nominal - 1 / pa.eEst.nominal, (1 / s - 1) / pa.ll.eInv, 1e-9, '1/e_est shift');
  assert.ok(pb.eCal.nominal < pa.eCal.nominal, 'the fuselage dip lowers the calibrated e');
  near(pb.ll.eInvFuse, pb.ll.eInv * s, 1e-12);
});

test('washout: lifting-line zero-lift angle agrees with the Glauert-series solution and with area-weighted twist to 10 %', () => {
  // unswept tapered wing, −4° linear washout. Both lifting lines give the same α_L0; strip theory's area-weighted
  // twist is a close approximation for a straight taper (the tip's lower weight in the loading is offset by its
  // lower area); the presets' clean wings agree with the strip model within 0.15°
  const wo = -4 * DEG, pf = taperedPlanform(8, 1.3, 0.7, { washout: wo });
  const w = weissinger(pf), g = prandtlLiftingLine(pf);
  near(w.alphaZeroLift / DEG, g.alphaZeroLift / DEG, 0.12, 'Weissinger vs Glauert α_L0');
  let num = 0, den = 0;
  for (let k = 0; k < 2000; k++) { const eta = (k + 0.5) / 2000, c = 1.3 + (0.7 - 1.3) * eta; num += eta * c; den += c; }
  const areaShift = -wo * (num / den);
  assert.ok(w.alphaZeroLift > 0, 'washout raises the wing zero-lift angle');
  rel(w.alphaZeroLift, areaShift, 0.10, 'LL vs area-weighted twist');
  for (const id of ['tilt-2p2', 'quadplane', 'tailsitter-quad']) {
    const pr = getPreset(id);
    const c = compareWing(pr, buildVehicle(pr), { CLcruise: 0.5 });
    near(c.ll.alphaZeroLiftDeg, c.strip.alphaZeroLiftDeg, 0.15, `${id}: α_L0 LL vs strip (clean wing)`);
  }
});

test('control deflection (regression: sign): the lifting line sees the strip model\'s zero-lift shift with the same sign', () => {
  // a trailing-edge deflection that raises strip lift at fixed α must lower the lifting line's zero-lift angle too
  const p = getPreset('tailsitter-quad');
  const m = buildVehicle(p);
  const iE = m.servos.findIndex((s) => s.kind === 'surface');
  assert.ok(iE >= 0, 'tailsitter has elevon servos');
  for (const dDeg of [3, -3]) {
    const servoPos = new Float64Array(m.servos.length);
    m.servos.forEach((s, k) => { if (s.kind === 'surface') servoPos[k] = dDeg * DEG; });
    const clean = compareWing(p, m, { CLcruise: 0.5 });
    const defl = compareWing(p, m, { CLcruise: 0.5, servoPos });
    const dStrip = defl.strip.alphaZeroLiftDeg - clean.strip.alphaZeroLiftDeg;
    const dLL = defl.ll.alphaZeroLiftDeg - clean.ll.alphaZeroLiftDeg;
    assert.ok(Math.abs(dStrip) > 0.1, `deflection ${dDeg}° moves the strip zero-lift angle (${dStrip}°)`);
    assert.ok(Math.sign(dLL) === Math.sign(dStrip), `same sign: LL ${dLL}° vs strip ${dStrip}°`);
    rel(dLL, dStrip, 0.30, `deflection ${dDeg}°: LL vs strip zero-lift shift`);
  }
});
