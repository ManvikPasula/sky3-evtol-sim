// Tests for src/physics/aero.js — strip-theory lifting surfaces and drag bodies.
// All reference values are analytic (strip/thin-airfoil theory) or published data (research 02/06).
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  surfaceForces, bodyDragForces, liftingSurfaceCoeffs, lowSpeedCLalpha, oswaldEfficiency,
  cd90FromAR, stripPose, flapTau, flapMomentFactor, flapChordRatioFromTau, stallAngleForCLmax,
} from '../src/physics/aero.js';
import { vDot, vNorm, vCross, vSub, vScale, rodrigues } from '../src/core/math.js';

const DEG = Math.PI / 180;
const RHO = 1.225;

const near = (a, b, tol, msg = '') =>
  assert.ok(Math.abs(a - b) <= tol, `${msg} expected ${b}, got ${a} (tol ${tol})`);
const rel = (a, b, rtol, msg = '') =>
  assert.ok(Math.abs(a - b) <= rtol * Math.abs(b), `${msg} expected ${b}, got ${a} (rel tol ${rtol})`);

// ------------------------------------------------------------------ fixtures (local, builder-free)
function airfoil(o = {}) {
  return { cl0: 0, clmax: 1.4, alphaStall: 14 * DEG, cd0: 0.011, cm0: 0, cd90: cd90FromAR(8), ...o };
}
/**
 * Rectangular horizontal panel, span b centred on y0, chord c, quarter-chord line at x (body), z.
 * n strips across the whole span (uniform).
 */
function rectWing({ b = 2.4, c = 0.3, n = 24, x = 0, y0 = 0, z = 0, AR, CLalpha, e, af = {}, ...rest } = {}) {
  const ARw = AR ?? b / c;
  const strips = [];
  const dy = b / n;
  for (let i = 0; i < n; i++) {
    const y = y0 - b / 2 + (i + 0.5) * dy;
    strips.push({ pos: [x, y, z], area: c * dy, chord: c, span: dy });
  }
  return {
    name: 'wing', group: 'wing', xAxis: [1, 0, 0], zAxis: [0, 0, 1], yAxis: [0, 1, 0],
    strips, AR: ARw, e: e ?? oswaldEfficiency(ARw), CLalpha: CLalpha ?? lowSpeedCLalpha(ARw, 5.8),
    airfoil: airfoil({ cd90: cd90FromAR(ARw), ...af }), eta: 1, incidence: 0, flaps: [],
    tiltServo: -1, downwash: null, washFrom: 'all', ...rest,
  };
}
/** Vertical fin above the tail boom (zAxis = +y per SPEC), strips stacked along −z. */
function fin({ h = 0.4, c = 0.25, n = 4, x = -1.0, zRoot = 0, AR = 2 * 0.4 / 0.25, ...rest } = {}) {
  const strips = [];
  const dz = h / n;
  for (let i = 0; i < n; i++) strips.push({ pos: [x, 0, zRoot - (i + 0.5) * dz], area: c * dz, chord: c, span: dz });
  return {
    name: 'fin', group: 'fin', xAxis: [1, 0, 0], zAxis: [0, 1, 0], yAxis: [0, 0, -1], strips,
    AR, e: oswaldEfficiency(AR), CLalpha: lowSpeedCLalpha(AR, 5.7), airfoil: airfoil({ cd90: cd90FromAR(AR) }),
    eta: 1, incidence: 0, flaps: [], tiltServo: -1, downwash: null, washFrom: 'all', ...rest,
  };
}
const ctxOf = (o = {}) => ({
  vBody: [20, 0, 0], omega: [0, 0, 0], windBody: [0, 0, 0], rho: RHO, servoPos: new Float64Array(8),
  washAt: undefined, alphaWing: 0, sigmaWing: 0, ...o,
});
const velAt = (V, alpha, beta = 0) => [V * Math.cos(alpha) * Math.cos(beta), V * Math.sin(beta), V * Math.sin(alpha) * Math.cos(beta)];
const sumArea = (s) => s.strips.reduce((a, st) => a + st.area, 0);

// ------------------------------------------------------------------ surface-level helpers
test('lowSpeedCLalpha: Helmbold/DATCOM values (research 02 table, κ=0.95) and limits', () => {
  const cla = 0.95 * 2 * Math.PI;
  near(lowSpeedCLalpha(4, cla), 3.77, 0.01, 'A=4');
  near(lowSpeedCLalpha(6, cla), 4.37, 0.01, 'A=6');
  near(lowSpeedCLalpha(8, cla), 4.72, 0.01, 'A=8');
  near(lowSpeedCLalpha(12, cla), 5.10, 0.01, 'A=12');
  // Beard & McLain special case (κ=1, Λ=0): πA/(1+√(1+(A/2)²))
  for (const A of [2, 5, 10, 15]) near(lowSpeedCLalpha(A), (Math.PI * A) / (1 + Math.sqrt(1 + (A / 2) ** 2)), 1e-12);
  // infinite AR -> 2-D slope; sweep reduces the slope
  rel(lowSpeedCLalpha(1e6, 5.8), 5.8, 1e-4, 'A→∞');
  assert.ok(lowSpeedCLalpha(8, 5.8, 30 * DEG) < lowSpeedCLalpha(8, 5.8, 0));
  // Helmbold low-AR limit: CLα → πA/2 as A → 0 (slender-wing theory)
  rel(lowSpeedCLalpha(0.01), (Math.PI * 0.01) / 2, 1e-3, 'slender');
});

test('oswaldEfficiency (Raymer fit, clamped) and cd90FromAR (Hoerner/StC fit)', () => {
  near(oswaldEfficiency(6), 0.87, 0.01);
  near(oswaldEfficiency(8), 0.81, 0.01);
  near(oswaldEfficiency(12), 0.71, 0.01);
  assert.equal(oswaldEfficiency(2), 0.95); // raw formula 1.01 is invalid at low AR -> clamp
  near(cd90FromAR(2), 1.18, 0.01);
  near(cd90FromAR(8), 1.28, 0.01);
  near(cd90FromAR(12), 1.38, 0.01);
  near(cd90FromAR(1e6), 2.0, 1e-3); // 2-D plate (Hoerner 1.98–2.0)
});

test('flapTau: thin-airfoil theory × empirical factor matches Nelson data; all-moving = 1', () => {
  // thin-airfoil τ_th = 1 − (θf − sinθf)/π (research table 0.40/0.55/0.61/0.66/0.75/0.82)
  const nelson = { 0.1: 0.30, 0.2: 0.41, 0.25: 0.48, 0.3: 0.52, 0.4: 0.62, 0.5: 0.70 };
  for (const [E, t] of Object.entries(nelson)) near(flapTau(+E), t, 0.02, `E=${E}`);
  near(flapTau(1), 1, 1e-12);
  near(flapTau(0), 0, 1e-12);
  for (const E of [0.05, 0.15, 0.25, 0.35, 0.6, 0.9]) near(flapChordRatioFromTau(flapTau(E)), E, 1e-9, 'inverse');
  // Moment factor = thin-airfoil Δcm_c/4/δ divided by τ_th: E = 0.25 -> θf = 120°,
  // Δcm/δ = −½ sin120°(1 − cos120°) = −0.6495, τ_th = 0.6090 -> k_m = 1.0665
  near(flapMomentFactor(flapTau(0.25)), 0.6495 / 0.6090, 1e-3);
  // implied centre of pressure of the flap lift increment: x/c = 0.25 + k_m/(2π) ≈ 0.42 (E=0.25)
  near(0.25 + flapMomentFactor(flapTau(0.25)) / (2 * Math.PI), 0.42, 0.01);
  near(flapMomentFactor(1), 0, 1e-12); // all-moving surface pivoting at c/4
  // monotone: smaller flaps put their load further aft relative to their lift
  assert.ok(flapMomentFactor(flapTau(0.1)) > flapMomentFactor(flapTau(0.3)));
});

// ------------------------------------------------------------------ coefficients
test('coeffs: small-α slope equals CLalpha, symmetric section is odd/even, B&M blend limits', () => {
  const s = rectWing();
  const h = 1e-5;
  const d = (liftingSurfaceCoeffs(h, 0, s).CL - liftingSurfaceCoeffs(-h, 0, s).CL) / (2 * h);
  rel(d, s.CLalpha, 2e-3, 'dCL/dα at 0');
  for (let a = -179; a <= 179; a += 7) {
    const p = liftingSurfaceCoeffs(a * DEG, 0, s), m = liftingSurfaceCoeffs(-a * DEG, 0, s);
    near(p.CL, -m.CL, 1e-12, `odd CL at ${a}`);
    near(p.CD, m.CD, 1e-12, `even CD at ${a}`);
    near(p.Cm, -m.Cm, 1e-12, `odd Cm at ${a}`);
  }
  // σ: 0 well inside attached range, 0.5 at ±α0, 1 at 90°/180°
  near(liftingSurfaceCoeffs(0, 0, s).sigma, 0, 2e-4);
  near(liftingSurfaceCoeffs(14 * DEG, 0, s).sigma, 0.5, 1e-3);
  near(liftingSurfaceCoeffs(-14 * DEG, 0, s).sigma, 0.5, 1e-3);
  near(liftingSurfaceCoeffs(Math.PI / 2, 0, s).sigma, 1, 1e-12);
  near(liftingSurfaceCoeffs(Math.PI, 0, s).sigma, 1, 1e-12);
  // the original B&M expression gives the same σ where it does not overflow
  const M = 40, a0 = 14 * DEG;
  for (const a of [-0.5, -0.25, -0.1, 0, 0.2, 0.24, 0.3, 0.6]) {
    const sBM = (1 + Math.exp(-M * (a - a0)) + Math.exp(M * (a + a0))) / ((1 + Math.exp(-M * (a - a0))) * (1 + Math.exp(M * (a + a0))));
    near(liftingSurfaceCoeffs(a, 0, s).sigma, sBM, 1e-12, `σ(${a})`);
  }
  // no NaN for absurd inputs
  for (const a of [1e3, -1e3, 50, -50]) {
    const c = liftingSurfaceCoeffs(a, 0, s);
    assert.ok(Number.isFinite(c.CL) && Number.isFinite(c.CD) && Number.isFinite(c.Cm));
  }
});

test('coeffs: flat-plate limits — CD(90°)=CD90, CL(90°)=0, CD(180°)≈2.5 cd0, CN(45°) Lindenburg', () => {
  const s = rectWing({ af: { cl0: 0.3, cm0: -0.08 } });
  const c90 = liftingSurfaceCoeffs(Math.PI / 2, 0, s);
  near(c90.CL, 0, 1e-9, 'CL(90)');
  rel(c90.CD, s.airfoil.cd90, 1e-9, 'CD(90)');
  // centre of pressure at mid-chord at 90°: Cm_c/4 = −CN·0.25
  rel(c90.Cm, -0.25 * s.airfoil.cd90, 1e-9, 'Cm(90)');
  const c180 = liftingSurfaceCoeffs(Math.PI, 0, s);
  assert.ok(c180.CD >= 0.025 && c180.CD <= 0.05, `CD(180) ${c180.CD} in 0.025..0.05 (research 02 §9)`);
  near(c180.CL, 0, 1e-9);
  // Lindenburg C_N(45°) = CD90·sin45/(0.56+0.44 sin45)  (research table: 1.04 at A=8)
  const c45 = liftingSurfaceCoeffs(45 * DEG, 0, s);
  const CN = c45.CL * Math.cos(45 * DEG) + c45.CD * Math.sin(45 * DEG);
  near(CN, 1.04, 0.02, 'CN(45°)');
  // post-stall C_L ≈ C_N cos α, C_D ≈ C_N sin α (research 06 §8: CL ≈ CD90 sinα cosα form)
  near(c45.CL / c45.CD, 1, 0.03, 'CL≈CD at 45°');
  // stall: maximum CL lies at or just below α0 (B&M blend begins ~2.5° early) and is a real peak
  let best = -1, aBest = 0;
  for (let a = 0; a <= 30; a += 0.05) { const c = liftingSurfaceCoeffs(a * DEG, 0, s); if (c.CL > best) { best = c.CL; aBest = a; } }
  assert.ok(aBest > 9 && aBest <= 14, `CLmax at ${aBest}°`);
  assert.ok(liftingSurfaceCoeffs(20 * DEG, 0, s).CL < 0.7 * best, 'lift drops after stall');
});

test('coeffs: continuous over a dense −180..180 sweep (incl. wrap), CD > 0 always, also with flaps', () => {
  const s = rectWing({ af: { cl0: 0.33, cm0: -0.09, alphaStallNeg: 10 * DEG }, flaps: [{ tau: flapTau(0.25), servo: 0, strips: [], gain: 1 }] });
  const tau = flapTau(0.25);
  for (const dDeg of [-30, -10, 0, 10, 30]) {
    const dEff = tau * dDeg * DEG;
    const maxJump = (step) => {
      let prev = liftingSurfaceCoeffs(-Math.PI, dEff, s, tau);
      let mCL = 0, mCD = 0, mCm = 0;
      const n = Math.round((2 * Math.PI) / step);
      for (let i = 1; i <= n; i++) {
        const c = liftingSurfaceCoeffs(-Math.PI + i * step, dEff, s, tau);
        assert.ok(c.CD > 0, `CD>0 at ${(-Math.PI + i * step) / DEG}° δ=${dDeg}`);
        mCL = Math.max(mCL, Math.abs(c.CL - prev.CL));
        mCD = Math.max(mCD, Math.abs(c.CD - prev.CD));
        mCm = Math.max(mCm, Math.abs(c.Cm - prev.Cm));
        prev = { CL: c.CL, CD: c.CD, Cm: c.Cm };
      }
      return [mCL, mCD, mCm];
    };
    const h = 0.01 * DEG;
    const j1 = maxJump(h), j2 = maxJump(h / 2);
    for (let k = 0; k < 3; k++) {
      // Lipschitz bound (max slope < 25 /rad) and jumps scale with the step (a discontinuity would not)
      assert.ok(j1[k] < 25 * h, `δ=${dDeg} coeff ${k}: max step change ${j1[k]}`);
      assert.ok(j2[k] < 0.6 * j1[k] + 1e-12, `δ=${dDeg} coeff ${k}: jump does not shrink with step (${j1[k]} -> ${j2[k]})`);
    }
    // wrap-around continuity at ±180°
    const a = liftingSurfaceCoeffs(Math.PI, dEff, s, tau), b = liftingSurfaceCoeffs(-Math.PI, dEff, s, tau);
    near(a.CL, b.CL, 1e-9); near(a.CD, b.CD, 1e-9); near(a.Cm, b.Cm, 1e-9);
  }
  // continuity in flap angle at fixed α (attached, near stall, post-stall)
  for (const aDeg of [2, 13, 30, 90, 170]) {
    let prev = liftingSurfaceCoeffs(aDeg * DEG, -tau * 60 * DEG, s, tau);
    for (let d = -60 + 0.01; d <= 60; d += 0.01) {
      const c = liftingSurfaceCoeffs(aDeg * DEG, tau * d * DEG, s, tau);
      assert.ok(Math.abs(c.CL - prev.CL) < 2e-3 && Math.abs(c.CD - prev.CD) < 2e-3 && Math.abs(c.Cm - prev.Cm) < 2e-3,
        `flap continuity α=${aDeg} δ=${d}`);
      prev = c;
    }
  }
});

test('coeffs: flap increments — linear range = CLα·τ·δ, thin-airfoil Cm, saturation, stalled-flap residual', () => {
  const tau = flapTau(0.25);
  const s = rectWing({ af: { cl0: 0.3, cm0: -0.08 }, flaps: [{ tau, servo: 0, strips: [], gain: 1 }] });
  const c0 = liftingSurfaceCoeffs(2 * DEG, 0, s);
  const d = 2 * DEG;
  const c1 = liftingSurfaceCoeffs(2 * DEG, tau * d, s, tau);
  rel(c1.CL - c0.CL, s.CLalpha * tau * d, 0.01, 'ΔCL small δ');
  rel(c1.Cm - c0.Cm, -flapMomentFactor(tau) * tau * d, 0.01, 'ΔCm small δ');
  // DATCOM large-deflection: increment at 40° ≈ 0.5 × linear (K′ = 0.5), at 20° ≈ 0.8
  const inc = (dd) => liftingSurfaceCoeffs(0, tau * dd * DEG, s, tau).CL - liftingSurfaceCoeffs(0, 0, s).CL;
  near(inc(20) / (s.CLalpha * tau * 20 * DEG), 0.8, 0.03, 'K′(20°)');
  near(inc(40) / (s.CLalpha * tau * 40 * DEG), 0.5, 0.03, 'K′(40°)');
  // deflection drag (Raymer plain flap) above 10°: 0.0144·E·(δ−10) = 0.072 at δ = 30°, E = 0.25.
  // Evaluated at α = 0 (fully attached, σ ≈ 1e-4) and with the induced part CL²/(πeA) removed.
  // (An earlier version picked α for zero net CL, ≈ −12.6°, which sits inside the negative-stall
  //  blend and mixes in plate drag — the test, not the model, was wrong.)
  const cd30 = liftingSurfaceCoeffs(0, tau * 30 * DEG, s, tau);
  const prof30 = cd30.CD - s.airfoil.cd0 - (cd30.CL * cd30.CL) / (Math.PI * s.e * s.AR);
  near(prof30, 0.0144 * flapChordRatioFromTau(tau) * 20, 5e-4, 'flap deflection drag at 30°');
  // below 8° the Raymer increment is exactly 0 (C¹ blend over 8–12°)
  const cd5 = liftingSurfaceCoeffs(0, tau * 5 * DEG, s, tau);
  near(cd5.CD - s.airfoil.cd0 - (cd5.CL * cd5.CL) / (Math.PI * s.e * s.AR), 0, 1e-5, 'no flap drag at 5°');
  // stalled: positive flap still adds lift at 30° (chord-line rotation), gives aft force at 90°
  assert.ok(liftingSurfaceCoeffs(30 * DEG, tau * 20 * DEG, s, tau).CL > liftingSurfaceCoeffs(30 * DEG, 0, s, tau).CL);
  assert.ok(liftingSurfaceCoeffs(90 * DEG, tau * 20 * DEG, s, tau).CL < -0.05);
});

// ------------------------------------------------------------------ surfaceForces
test('rectangular wing: small-α lift = CLα(α−α0L)·qS (≤2%) and induced drag = CL²/(πeAR)', () => {
  const s = rectWing({ af: { cl0: 0.33 } });
  const S = sumArea(s);
  const V = 20, q = 0.5 * RHO * V * V;
  for (const aDeg of [-3, 0, 2, 4, 6]) {
    const a = aDeg * DEG;
    const ctx = ctxOf({ vBody: velAt(V, a) });
    const r = surfaceForces(s, ctx);
    const lhat = [Math.sin(a), 0, -Math.cos(a)], dhat = [-Math.cos(a), 0, -Math.sin(a)];
    const L = vDot(r.F, lhat), D = vDot(r.F, dhat);
    const alpha0L = -s.airfoil.cl0 / s.CLalpha;
    const CLexp = s.CLalpha * (a - alpha0L);
    rel(L, CLexp * q * S, 0.02, `lift at ${aDeg}°`);
    const CL = L / (q * S), CDi = D / (q * S) - s.airfoil.cd0;
    rel(CDi, (CL * CL) / (Math.PI * s.e * s.AR), 0.02, `induced drag at ${aDeg}°`);
    near(r.F[1], 0, 1e-9);
    near(r.alphaMean, a, 1e-12, 'alphaMean');
  }
});

test('symmetric wing at β = 0 (with pitch rate and vertical speed): zero side force, roll and yaw', () => {
  const s = rectWing({ af: { cl0: 0.3, cm0: -0.08 } });
  for (const st of [{ v: velAt(18, 5 * DEG), w: [0, 0.3, 0] }, { v: [0, 0, 6], w: [0, 0, 0] }, { v: [-5, 0, 2], w: [0, -0.5, 0] }]) {
    const r = surfaceForces(s, ctxOf({ vBody: st.v, omega: st.w }));
    const scale = vNorm(r.F) + 1;
    near(r.F[1] / scale, 0, 1e-12, 'Fy'); near(r.M[0] / scale, 0, 1e-12, 'L'); near(r.M[2] / scale, 0, 1e-12, 'N');
  }
});

test('α = 90° (wing falling flat): |F| = CD90·qS normal to plate, centre of pressure at 0.5c', () => {
  const s = rectWing({ af: { cl0: 0.3 } });
  const S = sumArea(s), V = 8, q = 0.5 * RHO * V * V;
  const r = surfaceForces(s, ctxOf({ vBody: [0, 0, V] })); // moving down = air from below
  rel(vNorm(r.F), s.airfoil.cd90 * q * S, 1e-6, '|F|');
  // direction: −ẑ (up, normal to plate)
  near(vDot(r.F, [0, 0, -1]) / vNorm(r.F), 1, 1e-9, 'normal');
  // pitching moment about c/4 line (strips at x = 0): −CN·(0.5 − 0.25)·qSc
  rel(r.M[1], -s.airfoil.cd90 * 0.25 * q * S * 0.3, 1e-6, 'Cm(90)');
});

test('roll damping: p > 0 → L < 0, matches strip-theory C_lp = −(CLα + cd0)/6', () => {
  const b = 2.4, c = 0.3;
  const s = rectWing({ b, c, n: 40 });
  const S = b * c, V = 20, q = 0.5 * RHO * V * V;
  const pHat = 0.01, p = (2 * V * pHat) / b;
  const r = surfaceForces(s, ctxOf({ vBody: [V, 0, 0], omega: [p, 0, 0] }));
  assert.ok(r.M[0] < 0, 'roll damping sign');
  // discrete strip analytic: L = −q (CLα + cd0)(p/V) Σ S_i y_i²
  const sumSy2 = s.strips.reduce((acc, st) => acc + st.area * st.pos[1] ** 2, 0);
  const Ldisc = -q * (s.CLalpha + s.airfoil.cd0) * (p / V) * sumSy2;
  rel(r.M[0], Ldisc, 0.005, 'L vs discrete strip theory');
  // continuous: C_lp = −(CLα + cd0)/6 for a rectangular wing  (midpoint error 1/(4n²) ≈ 0.06 %)
  const Clp = r.M[0] / (q * S * b) / pHat;
  rel(Clp, -(s.CLalpha + s.airfoil.cd0) / 6, 0.01, 'Clp');
  // a cambered wing at 4° also damps, with a little adverse/proverse yaw but finite
  const s2 = rectWing({ b, c, af: { cl0: 0.4 } });
  const r2 = surfaceForces(s2, ctxOf({ vBody: velAt(V, 4 * DEG), omega: [p, 0, 0] }));
  assert.ok(r2.M[0] < 0);
});

test('pitch damping from an aft tail: q > 0 → M < 0, matches −η q̄ S_t (a_t + cd0) l_t² q/V', () => {
  const lt = 1.1;
  const tail = rectWing({ b: 0.8, c: 0.2, n: 8, x: -lt, z: -0.1, eta: 0.9 });
  tail.group = 'htail';
  const St = sumArea(tail), V = 18, qd = 0.5 * RHO * V * V;
  const qr = 0.05;
  const r0 = surfaceForces(tail, ctxOf({ vBody: [V, 0, 0] }));
  const r = surfaceForces(tail, ctxOf({ vBody: [V, 0, 0], omega: [0, qr, 0] }));
  const dM = r.M[1] - r0.M[1];
  assert.ok(dM < 0, 'pitch damping sign');
  // tail strip moves down by q·l_t: Δα = q l_t/V; ΔM = −l_t ΔN (z-offset adds the small drag-arm term)
  const expected = -0.9 * qd * St * (tail.CLalpha + tail.airfoil.cd0) * (qr * lt / V) * lt;
  rel(dM, expected, 0.02, 'ΔM');
  // as C_mq on a reference wing S=0.72, c̄=0.3: −2 η a_t V_H l_t/c̄
  const Sref = 0.72, cbar = 0.3;
  const Cmq = dM / (qd * Sref * cbar) / ((qr * cbar) / (2 * V));
  const VH = (St * lt) / (Sref * cbar);
  rel(Cmq, -2 * 0.9 * (tail.CLalpha + tail.airfoil.cd0) * VH * (lt / cbar), 0.02, 'Cmq');
});

test('vertical fin weathercock stability: β > 0 → N > 0 (nose into wind), Y < 0, magnitude l·q·S·a·β', () => {
  const f = fin({ x: -1.0 });
  const Sv = sumArea(f), V = 18, qd = 0.5 * RHO * V * V;
  const beta = 3 * DEG;
  const r = surfaceForces(f, ctxOf({ vBody: velAt(V, 0, beta) }));
  assert.ok(r.M[2] > 0, `N = ${r.M[2]}`);
  assert.ok(r.F[1] < 0, 'side force opposes sideslip');
  // N = l q S (CL cosβ + CD sinβ), CL ≈ a β  (small β)
  rel(r.M[2], 1.0 * qd * Sv * (f.CLalpha * beta + f.airfoil.cd0 * beta), 0.02, 'N');
  // a fin above the CG also gives a (dihedral-like) negative rolling moment for β > 0
  assert.ok(r.M[0] < 0, 'fin above CG: C_lβ contribution < 0');
  // symmetric: β < 0 mirrors
  const rm = surfaceForces(f, ctxOf({ vBody: velAt(V, 0, -beta) }));
  near(rm.M[2], -r.M[2], 1e-9);
});

test('control surfaces: positive flap increases lift by CLα·τ·δ·qS_f; positive elevator on aft tail pitches nose down', () => {
  const tau = flapTau(0.25);
  const w = rectWing({ n: 24, af: { cl0: 0.3 } });
  // flap on the inboard 4 strips each side
  w.flaps = [{ servo: 2, strips: [8, 9, 10, 11, 12, 13, 14, 15], tau, gain: 1 }];
  const V = 20, qd = 0.5 * RHO * V * V, a = 2 * DEG;
  const sp = new Float64Array(4);
  const r0 = surfaceForces(w, ctxOf({ vBody: velAt(V, a), servoPos: sp }));
  sp[2] = 3 * DEG;
  const r1 = surfaceForces(w, ctxOf({ vBody: velAt(V, a), servoPos: sp }));
  const lhat = [Math.sin(a), 0, -Math.cos(a)];
  const Sf = w.flaps[0].strips.reduce((acc, i) => acc + w.strips[i].area, 0);
  rel(vDot(r1.F, lhat) - vDot(r0.F, lhat), w.CLalpha * tau * 3 * DEG * qd * Sf, 0.02, 'ΔL flap');
  // gain −1 reverses (aileron on the other side)
  w.flaps[0].gain = -1;
  const r2 = surfaceForces(w, ctxOf({ vBody: velAt(V, a), servoPos: sp }));
  assert.ok(vDot(r2.F, lhat) < vDot(r0.F, lhat));
  // aileron pair: right TE down (gain +1) and left TE up (gain −1) on servo 3 → roll left (L < 0)
  w.flaps = [{ servo: 3, strips: [20, 21, 22, 23], tau, gain: 1 }, { servo: 3, strips: [0, 1, 2, 3], tau, gain: -1 }];
  const spA = new Float64Array(4); spA[3] = 5 * DEG;
  const rA = surfaceForces(w, ctxOf({ vBody: velAt(V, a), servoPos: spA }));
  const rA0 = surfaceForces(w, ctxOf({ vBody: velAt(V, a) }));
  assert.ok(rA.M[0] - rA0.M[0] < 0, 'aileron roll sign');
  // elevator: aft tail, positive deflection (TE down) => more tail lift => nose-down moment
  const lt = 1.0;
  const tail = rectWing({ b: 0.8, c: 0.2, n: 8, x: -lt, eta: 0.9 });
  const tauE = flapTau(0.4);
  tail.flaps = [{ servo: 1, strips: [0, 1, 2, 3, 4, 5, 6, 7], tau: tauE, gain: 1 }];
  const spe = new Float64Array(4);
  const m0 = surfaceForces(tail, ctxOf({ vBody: [V, 0, 0], servoPos: spe })).M[1];
  spe[1] = 2 * DEG;
  const m1 = surfaceForces(tail, ctxOf({ vBody: [V, 0, 0], servoPos: spe })).M[1];
  assert.ok(m1 - m0 < 0, 'elevator nose-down');
  const St = sumArea(tail);
  const dExp = -lt * 0.9 * qd * St * tail.CLalpha * tauE * 2 * DEG - flapMomentFactor(tauE) * tauE * 2 * DEG * 0.9 * qd * St * 0.2;
  rel(m1 - m0, dExp, 0.02, 'ΔM elevator');
});

test('downwash lowers tail α by (1−σ_w)(ε0 + dε/dα·α_w) and tilts the tail force with the flow', () => {
  const tail = rectWing({ b: 0.8, c: 0.2, n: 4, x: -1, eta: 0.9 });
  const V = 18, a = 4 * DEG;
  const base = [];
  surfaceForces(tail, ctxOf({ vBody: velAt(V, a) }), base);
  tail.downwash = { fromGroup: 'wing', dEpsDAlpha: 0.4, eps0: 0.03 };
  const aw = 0.09;
  for (const sw of [0, 0.5, 1]) {
    const det = [];
    const r = surfaceForces(tail, ctxOf({ vBody: velAt(V, a), alphaWing: aw, sigmaWing: sw }), det);
    const eps = (1 - sw) * (0.03 + 0.4 * aw);
    for (let i = 0; i < det.length; i++) near(det[i].alpha, base[i].alpha - eps, 1e-12, `σw=${sw}`);
    // force must equal qS(CL l̂ε + CD d̂ε) with directions relative to the deflected flow (angle a−ε)
    const ae = a - eps, q = 0.5 * RHO * V * V * 0.9, S = sumArea(tail);
    const c = liftingSurfaceCoeffs(ae, 0, tail);
    const Fexp = [q * S * (c.CL * Math.sin(ae) - c.CD * Math.cos(ae)), 0, q * S * (-c.CL * Math.cos(ae) - c.CD * Math.sin(ae))];
    near(r.F[0], Fexp[0], 1e-9 * q * S); near(r.F[2], Fexp[2], 1e-9 * q * S);
  }
  // downwash depends on the wing reference α given in ctx (not on this surface's α)
  const dA = [], dB = [];
  surfaceForces(tail, ctxOf({ vBody: velAt(V, a), alphaWing: 0, sigmaWing: 0 }), dA);
  surfaceForces(tail, ctxOf({ vBody: velAt(V, a), alphaWing: 0.1, sigmaWing: 0 }), dB);
  near(dA[0].alpha - dB[0].alpha, 0.4 * 0.1, 1e-12);
});

test('rotor wash: strip inside a hovering rotor wake gets download ½ρ v_w² S CD90; washFrom filtering', () => {
  const s = rectWing({ b: 2.4, c: 0.3, n: 24, af: { cl0: 0.35 } });
  // actuator-disk wake below a rotor centred at y = 0.6, radius 0.25 (stub, air moves down +z)
  const R = 0.25, yc = 0.6, vi = 9, vw = 1.6 * vi;
  let lastFilter;
  const washAt = (p, filter) => { lastFilter = filter; return Math.abs(p[1] - yc) < R ? [0, 0, vw] : [0, 0, 0]; };
  const det = [];
  const r = surfaceForces(s, ctxOf({ vBody: [0, 0, 0], washAt }), det);
  const Simm = s.strips.filter((st) => Math.abs(st.pos[1] - yc) < R).reduce((a, st) => a + st.area, 0);
  assert.ok(Simm > 0);
  const D = 0.5 * RHO * vw * vw * Simm * s.airfoil.cd90;
  rel(r.F[2], D, 1e-6, 'download');           // +z = downward force
  near(r.F[0], 0, 1e-9 * D); near(r.F[1], 0, 1e-9 * D);
  assert.equal(lastFilter, 'all');
  const imm = det.filter((d) => Math.abs(d.pos[1] - yc) < R);
  for (const d of imm) near(d.alpha, -Math.PI / 2, 1e-12);
  // research 02 §6.2: D/T = (CD90/4)(v_w/v_i)²(S_imm/A)
  const A = Math.PI * R * R, T = 2 * RHO * A * vi * vi;
  rel(r.F[2] / T, (s.airfoil.cd90 / 4) * (vw / vi) ** 2 * (Simm / A), 1e-9, 'D/T');
  // rolling moment from the one-sided download: force down at y>0 → roll right (L > 0)
  assert.ok(r.M[0] > 0);
  // washFrom 'none' disables, an index list is passed through to washAt
  s.washFrom = 'none';
  near(vNorm(surfaceForces(s, ctxOf({ vBody: [0, 0, 0], washAt })).F), 0, 1e-12);
  s.washFrom = [1, 3];
  surfaceForces(s, ctxOf({ vBody: [0, 0, 0], washAt }));
  assert.deepEqual(lastFilter, [1, 3]);
  // washAt returning undefined = no wash
  s.washFrom = 'all';
  near(vNorm(surfaceForces(s, ctxOf({ vBody: [0, 0, 0], washAt: () => undefined })).F), 0, 1e-12);
});

test('tilt wing: pose rotated about the hinge through the pivot; hover wash flows chordwise (attached, low drag)', () => {
  const pivot = [0.05, 0, -0.02];
  const w = rectWing({ b: 1.6, c: 0.3, n: 8, af: { cl0: 0.3 } });
  Object.assign(w, { tiltServo: 0, pivot, hinge: [0, 1, 0] });
  const sp = new Float64Array(2);
  sp[0] = Math.PI / 2;
  const pose = stripPose(w, 6, sp);
  const p0 = w.strips[6].pos;
  // explicit rotation about +y by 90°: (x,z) relative to pivot -> (z, −x)
  const d = vSub(p0, pivot);
  near(pose.pos[0], pivot[0] + d[2], 1e-12); near(pose.pos[1], p0[1], 1e-12); near(pose.pos[2], pivot[2] - d[0], 1e-12);
  // leading edge up (SPEC: tilt-wing δ=+90° turns x̂ [1,0,0] into [0,0,−1]); normal points forward
  for (let k = 0; k < 3; k++) {
    near(pose.xAxis[k], [0, 0, -1][k], 1e-12, 'xAxis');
    near(pose.zAxis[k], [1, 0, 0][k], 1e-12, 'zAxis');
    near(pose.yAxis[k], [0, 1, 0][k], 1e-12, 'yAxis');
  }
  // general angle: matches Rodrigues and stays orthonormal, with incidence applied after tilt
  w.incidence = 3 * DEG;
  sp[0] = 37 * DEG;
  const pz = stripPose(w, 2, sp);
  const xr = rodrigues(rodrigues([1, 0, 0], [0, 1, 0], 37 * DEG), [0, 1, 0], 3 * DEG);
  for (let k = 0; k < 3; k++) near(pz.xAxis[k], xr[k], 1e-12);
  near(vDot(pz.xAxis, pz.zAxis), 0, 1e-12);
  near(vNorm(vSub(vCross(pz.zAxis, pz.xAxis), pz.yAxis)), 0, 1e-12);
  w.incidence = 0;

  // hover: rotors on the tilted wing blow straight down over it (air velocity +z)
  const vw = 14, washAt = () => [0, 0, vw];
  sp[0] = Math.PI / 2;
  const det = [];
  const rt = surfaceForces(w, ctxOf({ vBody: [0, 0, 0], servoPos: sp, washAt }), det);
  for (const dd of det) { near(dd.alpha, 0, 1e-12, 'chordwise flow'); assert.ok(dd.sigma < 1e-3, 'attached'); }
  const S = sumArea(w), q = 0.5 * RHO * vw * vw;
  const c0 = liftingSurfaceCoeffs(0, 0, w);
  rel(rt.F[2], c0.CD * q * S, 1e-9, 'download = profile drag only');
  rel(rt.F[0], -c0.CL * q * S, 1e-9, 'cambered section lift acts aft (−x)');
  // untilted wing under the same wash: flat-plate download, ~2 orders of magnitude larger
  sp[0] = 0;
  const ru = surfaceForces(w, ctxOf({ vBody: [0, 0, 0], servoPos: sp, washAt }));
  rel(ru.F[2], w.airfoil.cd90 * q * S, 1e-9);
  assert.ok(rt.F[2] / ru.F[2] < 0.02, `tilted/untilted download ${rt.F[2] / ru.F[2]}`);
  // detail positions follow the tilt
  const pd = stripPose(w, 3, Float64Array.of(Math.PI / 2, 0));
  for (let k = 0; k < 3; k++) near(det[3].pos[k], pd.pos[k], 1e-12);
});

test('strip power balance: lift does no work, F·V_rel = −q S CD |V_inplane| (random states)', () => {
  // a single strip on an arbitrarily oriented, tilted panel with wind, rates and wash
  let seed = 7;
  const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647) * 2 - 1;
  for (let k = 0; k < 50; k++) {
    const s = rectWing({ b: 0.1, c: 0.25, n: 1, x: rnd(), y0: rnd(), z: rnd() * 0.2, af: { cl0: 0.3, cm0: -0.07 } });
    Object.assign(s, { tiltServo: 0, pivot: [rnd(), 0, 0], hinge: [0, 1, 0], incidence: rnd() * 0.1 });
    s.flaps = [{ servo: 1, strips: [0], tau: flapTau(0.3), gain: 1 }];
    const sp = Float64Array.of(rnd() * 1.6, rnd() * 0.4);
    const wash = [rnd() * 5, rnd() * 5, rnd() * 10];
    const ctx = ctxOf({ vBody: [rnd() * 20, rnd() * 5, rnd() * 8], omega: [rnd(), rnd(), rnd()], windBody: [rnd() * 6, rnd() * 6, rnd()], servoPos: sp, washAt: () => wash });
    const det = [];
    const r = surfaceForces(s, ctx, det);
    const pose = stripPose(s, 0, sp);
    const rr = pose.pos;
    const Vrel = vSub(vSub(vSub([...ctx.vBody], ctx.windBody), wash), vScale(vCross(rr, ctx.omega), 1)); // v + ω×r = v − r×ω
    const u = vDot(Vrel, pose.xAxis), w = vDot(Vrel, pose.zAxis), Vn = Math.hypot(u, w);
    const P = vDot(r.F, Vrel);
    near(P, -det[0].q * s.strips[0].area * det[0].CD * Vn, 1e-9 * (1 + Math.abs(P)), 'power');
    near(det[0].alpha, Math.atan2(w, u), 1e-12, 'alpha');
    // moment: r×F + q S c Cm ŷ
    const Mexp = vCross(rr, r.F).map((x, i) => x + det[0].q * s.strips[0].area * 0.25 * det[0].Cm * pose.yAxis[i]);
    for (let i = 0; i < 3; i++) near(r.M[i], Mexp[i], 1e-9 * (1 + vNorm(Mexp)));
    // force has no spanwise component
    near(vDot(r.F, pose.yAxis), 0, 1e-9 * (1 + vNorm(r.F)));
  }
});

test('bodyDragForces: F = −½ρ|V| CdA ⊙ V with ω×r, wind and wash; M = r × F', () => {
  const bodies = [
    { name: 'fus', pos: [0.1, 0, 0.05], CdA: [0.008, 0.03, 0.04] },
    { name: 'boom', pos: [-0.3, 0.5, 0], CdA: [0.0004, 0.01, 0.01] },
  ];
  const ctx = ctxOf({ vBody: [17, 1.5, 2], omega: [0.2, -0.3, 0.4], windBody: [3, -2, 0.5], washAt: (p) => (p[1] > 0.2 ? [0, 0, 4] : null) });
  const r = bodyDragForces(bodies, ctx);
  let F = [0, 0, 0], M = [0, 0, 0];
  for (const b of bodies) {
    let V = vSub(vSub(ctx.vBody, vCross(b.pos, ctx.omega)), ctx.windBody);
    const ww = ctx.washAt(b.pos);
    if (ww) V = vSub(V, ww);
    const n = vNorm(V);
    const f = V.map((v, i) => -0.5 * RHO * n * b.CdA[i] * v);
    F = F.map((x, i) => x + f[i]);
    M = M.map((x, i) => x + vCross(b.pos, f)[i]);
  }
  for (let i = 0; i < 3; i++) { near(r.F[i], F[i], 1e-12); near(r.M[i], M[i], 1e-12); }
  // isotropic sphere in a pure headwind: drag = ½ρV²CdA exactly, opposing motion
  const sph = [{ pos: [0, 0, 0], CdA: [0.01, 0.01, 0.01] }];
  const rs = bodyDragForces(sph, ctxOf({ vBody: [10, 0, 0], windBody: [-5, 0, 0] }));
  rel(rs.F[0], -0.5 * RHO * 225 * 0.01, 1e-12);
  // drag power is always dissipative
  for (const b of bodies) {
    const rb = bodyDragForces([b], ctx);
    let V = vSub(vSub(ctx.vBody, vCross(b.pos, ctx.omega)), ctx.windBody);
    const ww = ctx.washAt(b.pos); if (ww) V = vSub(V, ww);
    assert.ok(vDot(rb.F, V) <= 0);
  }
});

test('fuselage Munk moment: free couple ½ρ·u·(K_p w, −K_y v), destabilising in pitch and yaw, no force', () => {
  const mk = { pitch: 0.09, yaw: 0.023 };
  const withM = [{ name: 'fus', pos: [0.05, 0, 0.02], CdA: [0.008, 0.03, 0.04], munk: mk }];
  const noM = [{ ...withM[0], munk: undefined }];
  const V = 17;
  for (const [a, b] of [[4 * DEG, 0], [-3 * DEG, 0], [0, 5 * DEG], [2 * DEG, -3 * DEG], [90 * DEG, 0]]) {
    const vBody = [V * Math.cos(a) * Math.cos(b), V * Math.sin(b), V * Math.sin(a) * Math.cos(b)];
    const ctx = ctxOf({ vBody });
    const r1 = bodyDragForces(withM, ctx), r0 = bodyDragForces(noM, ctx);
    for (let i = 0; i < 3; i++) near(r1.F[i], r0.F[i], 1e-15);
    near(r1.M[0], r0.M[0], 1e-15);
    const dMy = r1.M[1] - r0.M[1], dMz = r1.M[2] - r0.M[2];
    near(dMy, 0.5 * RHO * vBody[0] * vBody[2] * mk.pitch, 1e-12);
    near(dMz, -0.5 * RHO * vBody[0] * vBody[1] * mk.yaw, 1e-12);
    // destabilising: nose-up for α > 0 (sin2α/2 law), nose away from the wind for β > 0
    if (a > 0 && a < 80 * DEG) assert.ok(dMy > 0);
    if (a < 0) assert.ok(dMy < 0);
    if (b > 0) assert.ok(dMz < 0);
    if (b < 0) assert.ok(dMz > 0);
    // vanishes in pure axial flow and in pure cross-flow (slender-body potential flow)
    if (a === 90 * DEG) near(dMy, 0, 1e-12);
  }
  // small-α slope: ∂M/∂α = q·K_p (the builder's S c̄ Cmα_fus)
  const h = 1e-5, q = 0.5 * RHO * V * V;
  const m = (al) => bodyDragForces(withM, ctxOf({ vBody: [V * Math.cos(al), 0, V * Math.sin(al)] })).M[1] -
    bodyDragForces(noM, ctxOf({ vBody: [V * Math.cos(al), 0, V * Math.sin(al)] })).M[1];
  rel((m(h) - m(-h)) / (2 * h), q * mk.pitch, 1e-6);
});

test('details array is reused across calls and per-strip loads sum to the total', () => {
  const s = rectWing({ n: 10, af: { cl0: 0.3 } });
  const det = [];
  const r = surfaceForces(s, ctxOf({ vBody: velAt(20, 3 * DEG), omega: [0.3, 0.1, -0.2] }), det);
  assert.equal(det.length, 10);
  const sum = det.reduce((a, d) => a.map((x, i) => x + d.F[i]), [0, 0, 0]);
  for (let i = 0; i < 3; i++) near(sum[i], r.F[i], 1e-9);
  const ref0 = det[0];
  surfaceForces(s, ctxOf({ vBody: velAt(20, 6 * DEG) }), det);
  assert.equal(det[0], ref0, 'objects reused (no garbage per frame)');
  assert.ok(det[0].alpha > 5 * DEG);
});

test('performance: surfaceForces is cheap enough for 500 Hz RK4 with ~100 strips', () => {
  const s = rectWing({ n: 24, af: { cl0: 0.3 }, flaps: [{ servo: 0, strips: [0, 1, 2, 3, 20, 21, 22, 23], tau: 0.45, gain: 1 }] });
  const ctx = ctxOf({ vBody: velAt(18, 3 * DEG), omega: [0.1, 0.05, 0.02], servoPos: Float64Array.of(0.1) });
  const N = 20000;
  for (let i = 0; i < 2000; i++) surfaceForces(s, ctx); // warm-up
  const t0 = performance.now();
  for (let i = 0; i < N; i++) { ctx.vBody[2] = 1 + (i % 7) * 0.01; surfaceForces(s, ctx); }
  const usPerStrip = ((performance.now() - t0) * 1000) / (N * 24);
  // budget: 100 strips × 4 RK stages × 500 Hz = 2e5 strip evals per simulated second;
  // stay well under 5 µs/strip (= 1 s wall per sim-second) even on slow machines.
  assert.ok(usPerStrip < 5, `${usPerStrip.toFixed(3)} µs/strip`);
});

test('overlapping flaps on one strip: equal τ superpose exactly; mixed τ give CLα·Σ τ_i δ_i (small δ) and stay fast', () => {
  const tA = flapTau(0.25), tB = flapTau(0.4);
  const mk = (flaps) => rectWing({ n: 4, af: { cl0: 0.2 }, flaps });
  const V = 20, a = 2 * DEG, qd = 0.5 * RHO * V * V;
  const lhat = [Math.sin(a), 0, -Math.cos(a)];
  const lift = (s, sp) => vDot(surfaceForces(s, ctxOf({ vBody: velAt(V, a), servoPos: sp })).F, lhat);
  // equal τ: two servos on the same strips == one servo with the summed angle (large δ too)
  const two = mk([{ servo: 0, strips: [0, 1, 2, 3], tau: tA, gain: 1 }, { servo: 1, strips: [0, 1, 2, 3], tau: tA, gain: -1 }]);
  const one = mk([{ servo: 0, strips: [0, 1, 2, 3], tau: tA, gain: 1 }]);
  rel(lift(two, Float64Array.of(25 * DEG, 7 * DEG)), lift(one, Float64Array.of(18 * DEG, 0)), 1e-12, 'equal-τ superposition');
  // mixed τ, small deflections: linear superposition of τ_i δ_i
  const mix = mk([{ servo: 0, strips: [0, 1, 2, 3], tau: tA, gain: 1 }, { servo: 1, strips: [0, 1, 2, 3], tau: tB, gain: 1 }]);
  const S = sumArea(mix), CLa = mix.CLalpha;
  const L0 = lift(mix, Float64Array.of(0, 0));
  const dL = lift(mix, Float64Array.of(1.5 * DEG, -0.8 * DEG)) - L0;
  rel(dL, CLa * (tA * 1.5 - tB * 0.8) * DEG * qd * S, 0.01, 'mixed-τ superposition');
  // continuously varying mixed deflections: bounded τ→(E,k_m) cache keeps the cost per strip low
  const ctx = ctxOf({ vBody: velAt(V, a), servoPos: new Float64Array(2) });
  const N = 20000;
  const t0 = performance.now();
  for (let i = 0; i < N; i++) {
    ctx.servoPos[0] = 0.3 * Math.sin(i * 0.013); ctx.servoPos[1] = 0.2 * Math.cos(i * 0.007);
    surfaceForces(mix, ctx);
  }
  const us = ((performance.now() - t0) * 1000) / (N * 4);
  assert.ok(us < 5, `${us.toFixed(3)} µs/strip with mixed-τ flaps`);
});

test('stallAngleForCLmax: blended C_L peaks at the requested C_Lmax (builder helper)', () => {
  for (const [cl0, clmax] of [[0.33, 1.4], [0, 1.0], [0.42, 1.45]]) {
    const s = rectWing({ af: { cl0, clmax } });
    const a0 = stallAngleForCLmax(s);
    assert.ok(Number.isFinite(a0));
    // linear estimate (clmax − cl0)/CLα would put the peak too low; the blend needs α0 a few ° higher
    assert.ok(a0 > (clmax - cl0) / s.CLalpha, 'α0 above the linear estimate');
    s.airfoil.alphaStall = a0;
    let best = -1, aBest = 0;
    for (let a = 0; a <= 40; a += 0.01) { const c = liftingSurfaceCoeffs(a * DEG, 0, s).CL; if (c > best) { best = c; aBest = a; } }
    near(best, clmax, 2e-3, `CLmax cl0=${cl0}`);
    assert.ok(aBest < a0 / DEG, 'peak occurs below α0');
  }
  // unreachable targets → NaN
  assert.ok(Number.isNaN(stallAngleForCLmax(rectWing({ af: { cl0: 0.5 } }), 0.4)), 'below cl0');
  assert.ok(Number.isNaN(stallAngleForCLmax(rectWing(), 9)), 'absurdly high');
});

// ------------------------------------------------------------------ review additions
test('downwash is a VERTICAL flow deflection: V-tail panel Δα = −atan(tanε·cosΓ), fin unaffected, rotor wash not rotated', () => {
  // Regression (review): downwash used to be applied as a rotation in each panel's own plane, so a fin
  // with `downwash` got α = −ε (spurious side force at β = 0) and a V-tail panel got the full ε instead
  // of its projection ε·cosΓ (the induced velocity ε|V| is vertical in body axes).
  const V = 20, aw = 0.08, dw = { fromGroup: 'wing', dEpsDAlpha: 0.4, eps0: 0.03 };
  const eps = 0.03 + 0.4 * aw;
  const G = 40 * DEG;
  const panelOf = (side, withDw) => {
    // V-tail panel: horizontal panel rolled up by Γ about x (right panel: normal [0, sinΓ, cosΓ])
    const s = rectWing({ b: 0.5, c: 0.2, n: 3, x: -1.1, y0: 0, z: -0.15, eta: 1 });
    s.group = 'vtail';
    s.zAxis = [0, side * Math.sin(G), Math.cos(G)];
    s.yAxis = vCross(s.zAxis, s.xAxis);
    s.downwash = withDw ? dw : null;
    return s;
  };
  for (const a of [0, 3 * DEG]) {
    const ctx = ctxOf({ vBody: velAt(V, a), alphaWing: aw, sigmaWing: 0 });
    let Fy = 0;
    for (const side of [1, -1]) {
      const d0 = [], d1 = [];
      surfaceForces(panelOf(side, false), ctx, d0);
      Fy += surfaceForces(panelOf(side, true), ctx, d1).F[1];
      // exact: rotate V by ε about body y, project on the panel (u along x, w along the tilted normal)
      const Vr = [V * Math.cos(a - eps), 0, V * Math.sin(a - eps)];
      const n = [0, side * Math.sin(G), Math.cos(G)];
      const aExp = Math.atan2(vDot(Vr, n), Vr[0]);
      for (let i = 0; i < d1.length; i++) near(d1[i].alpha, aExp, 1e-12, `V-tail α side ${side}`);
      if (a === 0) near(d1[0].alpha - d0[0].alpha, -Math.atan(Math.tan(eps) * Math.cos(G)), 1e-12, 'Δα = −atan(tanε cosΓ)');
    }
    // symmetric V-tail: lateral components of the two panel forces cancel
    near(Fy, 0, 1e-9, 'V-tail pair side force');
  }
  // vertical fin with a downwash block (builder may attach one to every aft surface): β = 0 → no side
  // force, α = 0 (downwash does not change sideslip at the fin)
  const f = fin({ x: -1.0 });
  f.downwash = dw;
  const det = [];
  const rf = surfaceForces(f, ctxOf({ vBody: [V, 0, 0], alphaWing: aw, sigmaWing: 0 }), det);
  near(rf.F[1], 0, 1e-12, 'fin side force'); near(rf.M[2], 0, 1e-12, 'fin yaw moment');
  for (const d of det) near(d.alpha, 0, 1e-12, 'fin α');
  // hover: a tail in pure rotor wash (no free stream) is unaffected by the (meaningless) α_w downwash
  const tail = rectWing({ b: 0.8, c: 0.2, n: 4, x: -1, eta: 1 });
  const washAt = () => [0, 0, 12];
  const dNo = [], dDw = [];
  const r0 = surfaceForces(tail, ctxOf({ vBody: [0, 0, 0], washAt, alphaWing: 0.1, sigmaWing: 0 }), dNo);
  tail.downwash = dw;
  const r1 = surfaceForces(tail, ctxOf({ vBody: [0, 0, 0], washAt, alphaWing: 0.1, sigmaWing: 0 }), dDw);
  for (let i = 0; i < 3; i++) near(r1.F[i], r0.F[i], 1e-12, 'hover tail force unchanged');
  for (const d of dDw) near(d.alpha, -Math.PI / 2, 1e-12, 'wash stays vertical');
});

test('robustness: missing airfoil.cd90 / alphaStall fall back to physical defaults (no NaN); η = 0 blanks a surface', () => {
  const V = 10, q = 0.5 * RHO * V * V;
  const ref = rectWing({ af: { cl0: 0.3 } });
  const noCd90 = rectWing({ af: { cl0: 0.3 } }); delete noCd90.airfoil.cd90;
  const r = surfaceForces(noCd90, ctxOf({ vBody: [0, 0, V] }));
  rel(vNorm(r.F), cd90FromAR(noCd90.AR) * q * sumArea(noCd90), 1e-9, 'C_D90 from AR');
  const noStall = rectWing({ af: { cl0: 0.3 } }); delete noStall.airfoil.alphaStall;
  for (const a of [5, 14, 25, 120]) {
    const ctx = ctxOf({ vBody: velAt(20, a * DEG) });
    const fa = surfaceForces(noStall, ctx).F, fb = surfaceForces(ref, ctx).F;   // ref uses α0 = 14°
    for (let i = 0; i < 3; i++) { assert.ok(Number.isFinite(fa[i])); near(fa[i], fb[i], 1e-9, `α0 default at ${a}°`); }
  }
  const blank = rectWing({ eta: 0 });
  const rb = surfaceForces(blank, ctxOf({ vBody: velAt(20, 4 * DEG) }));
  assert.deepEqual([...rb.F, ...rb.M].map((x) => Math.abs(x)), [0, 0, 0, 0, 0, 0]);
});

test('stalled flap: drooped flaperon cuts hover download by the shortened LE→TE plate (research 02 §6.2)', () => {
  // Plate geometry (chord units, LE at origin, x aft, z toward +ẑ): hinge at (1−E, 0), TE at
  // (1−E + E cosδ, E sinδ). Separated-flow normal force acts normal to the LE→TE line and scales with
  // its length ℓ; reference area stays the strip area.
  const E = 0.25, tau = flapTau(E), vw = 12, q = 0.5 * RHO * vw * vw;
  const w = rectWing({ b: 1.2, c: 0.3, n: 6, af: { cl0: 0.3 } });
  w.flaps = [{ servo: 0, strips: [0, 1, 2, 3, 4, 5], tau, gain: 1 }];
  const S = sumArea(w);
  const download = (dDeg) => surfaceForces(w, ctxOf({ vBody: [0, 0, 0], washAt: () => [0, 0, vw], servoPos: Float64Array.of(dDeg * DEG) })).F;
  const F0 = download(0);
  rel(F0[2], w.airfoil.cd90 * q * S, 1e-9, 'clean plate download');
  for (const dDeg of [60, 70]) {
    const d = dDeg * DEG;
    const te = [1 - E + E * Math.cos(d), E * Math.sin(d)];
    const ell = Math.hypot(te[0], te[1]), dAc = Math.atan2(te[1], te[0]);
    // flow from above: geometric α = −90°, effective plate angle −90° + Δα_c
    const ap = -Math.PI / 2 + dAc, s = Math.sin(ap), c = Math.cos(ap);
    const CN = (ell * w.airfoil.cd90 * s) / (0.56 + 0.44 * Math.abs(s));
    const CD = CN * s + w.airfoil.cd0 * (1 + 0.75 * (1 - c)) * c * c;
    const F = download(dDeg);
    rel(F[2], CD * q * S, 1e-6, `download δ=${dDeg}`);
    const cut = 1 - F[2] / F0[2];
    assert.ok(cut > 0.12 && cut < 0.25, `δ=${dDeg}: download reduction ${(cut * 100).toFixed(1)} % (≈ flap-chord fraction)`);
    // chord-line rotation also tilts the plate force: lift (here along −x̂, since l̂ = −x̂ for flow from
    // above) = qS·C_N cos(ap) — the deflected flaperon pushes the wing aft
    near(F[0], -CN * c * q * S, 1e-6 * q * S, `chordwise force δ=${dDeg}`);
  }
});
