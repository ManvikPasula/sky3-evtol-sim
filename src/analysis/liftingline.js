// Independent finite-wing check (audit F14): Weissinger extended lifting line ("3/4-chord" method) for the main
// wings of the presets, and the comparison with the strip model the simulator flies (src/physics/aero.js through the
// built VehicleModel).
//
// WHY. The strip model gives every wing strip the whole-wing 3-D lift slope (Helmbold/DATCOM, builder.surfaceAero)
// and charges each strip C_D = c_d0 + C_L²/(π e A) with an ASSUMED Oswald factor e (0.80 main wing, 0.78 tailsitter).
// It has no spanwise lift solution: the span loading is "C_L ∝ local angle", and the induced drag of a twisted or
// swept wing is whatever the e assumption says. This module solves the finite wing from its geometry alone, so the
// lift slope, the span loading, the inviscid span efficiency and a critical-section C_Lmax estimate come from a
// method that shares NO aerodynamic assumption with aero.js except the 2-D section lift slope and zero-lift angle.
//
// METHOD (Weissinger 1947; Katz & Plotkin, Low-Speed Aerodynamics 2nd ed. §12.3 "lifting-line/VLM with one chordwise
// panel"). Wing in its own axes: x downstream, y to the right, z up (projected planform; dihedral ignored: cos 2° =
// 0.9994). The span is divided into 2n panels (cosine spacing, a panel edge at y = 0 so no panel straddles the root
// kink of a swept quarter-chord line). Panel j carries a horseshoe vortex of strength Γ_j: a bound segment on the
// quarter-chord line from its left edge A_j to its right edge B_j and two trailing legs parallel to x to x = +∞
// (truncated at 10⁴·b: relative error < 10⁻⁴). The flow-tangency condition is imposed at one control point per panel,
// at the panel's mid-span on the line x = x_c/4 + a₀c/(4π): for a₀ = 2π this is Weissinger's 3/4-chord point; moving
// it to a₀c/(4π) behind the bound vortex makes the 2-D limit of the method reproduce the section slope a₀ exactly
// (single vortex Γ at c/4, induced velocity Γ/(2π d) = V α ⇒ c_l = 2Γ/(Vc) = 4πd α/c = a₀ α).
//     Σ_j A_ij Γ_j = −V (α + i + θ(y_i) − α_L0)            (small angles; A_ij = Biot–Savart w at CP_i per unit Γ_j)
//   θ(y): geometric twist (washout), continuous: 0 on the constant-chord centre section, linear to `washout` at the
//   tip (the builder bins the same twist into 3 piecewise-constant bands; that difference is part of the comparison);
//   α_L0 = −c_l0/c_lα (section zero-lift angle), i = wing incidence.
// Linear in α: Γ = α Γ_a + Γ_b (Γ_a: unit angle everywhere, Γ_b: incidence + twist − α_L0 at α = 0).
//   Lift (Kutta–Joukowski on the bound segments, projected):  L = ρ V Σ Γ_j Δy_j,  C_L = 2 Σ Γ_j Δy_j /(V S)
//   Local section lift coefficient:  c_l,j = 2 Γ_j /(V c_j)
//   Induced drag in the Trefftz plane (exact for a planar wake, avoids the near-field induced-angle integration):
//     w_T(y) = Σ_k Γ_k/(2π) [1/(y − y_B,k) − 1/(y − y_A,k)],   D_i = −(ρ/2) Σ_j Γ_j w_T(y_j) Δy_j
//   → C_Di(α) = α² D_aa + 2α D_ab + D_bb (quadratic), inviscid span efficiency e_inv = C_L²/(π A C_Di).
//   Critical-section C_Lmax: the wing C_L at which the first section reaches its 2-D c_l,max (Raymer §12.4 / DATCOM
//   "critical section" estimate; conservative for gentle trailing-edge stall, since sections share load past c_l,max).
// VERIFICATION (tests/liftingline.test.js): elliptic wing e_inv = 1 and C_Lα between the lifting-surface value
// (Helmbold) and Prandtl's; rectangular / tapered wings vs an independent Glauert Fourier-series Prandtl solution;
// optimum taper ≈ 0.35–0.45; sweep trend vs Helmbold/DATCOM with the half-chord sweep; 2-D limit; resolution
// convergence; antisymmetric twist gives no lift.
//
// STRIP MODEL SIDE (stripWing): the wing surfaces (group 'wing') of a built model evaluated with aero.surfaceForces in
// a uniform free stream (no rotors, no body, no downwash), so lift slope, C_L(α), the lift-dependent drag and the
// strip c_l distribution are exactly what the simulator charges. Its lift-dependent drag is C_D − c_d0 per strip.
//
// COMPARISON (compareWing): at the same lift coefficient (the cruise trim's, and 1.25 V_s / near-stall values) the
// strip model's lift-dependent drag C_L²/(π e A) (+ its twist term) against the lifting line's inviscid induced drag
// PLUS a viscous drag-due-to-lift estimate: the strip model's e is an Oswald factor (it must also cover the profile-
// drag rise with c_l, which aero.js does not model separately: c_d0 is constant), while e_inv is inviscid only. The
// viscous term uses Kroo's correlation (Stanford AA241 notes; also Raymer §12.6 "e = 1/(1/e_inv + 0.38 C_Dp π A)")
// applied to the wing's own section profile drag: ΔC_D,visc = K_v c_d0 C_L² with K_v = 0.38 (bounded 0.2–0.6 in the
// report: low-Re sections with laminar bubbles sit at the high end). Only the WING section c_d0 enters: the bodies'
// angle-of-attack drag is already in the strip model (per-axis CdA, crossflow), so the whole-aircraft C_Dp of Kroo's
// formula would count it twice. Kroo's fuselage factor s = 1 − 2(d_f/b)² (loading dip where the wing passes through a
// fuselage of width d_f; not represented by either wing model) multiplies e_inv:
//   e_est = C_L² / (π A (C_Di/s + K_v c_d0 C_L²))
// The result is an "e_est" bracket; the strip model's e is compared with it and the cruise-power consequence is
// evaluated from the drag difference at the cruise C_L (ΔP_bus ≈ ΔD·V / η_chain, η_chain = thrust power of the
// running rotors / (P_bus − P_avionics) of the trim); scripts/drag-budget.js also re-trims with e = e_cal.
// TWIST. Strip theory shifts the zero-lift angle by the AREA-weighted twist; lifting-line theory weights the twist
// toward the tips (Munk's integral), so a washed-out wing needs more angle of attack for the same C_L than the strip
// model predicts (compareWing reports alphaZeroLiftDeg of both and the α offset at every point).
//
// Browser-compatible (plain ES module, no Node imports). Cost: one 2n×2n solve (n = 60 → < 5 ms).

import { surfaceForces } from '../physics/aero.js';

const PI = Math.PI;

// ------------------------------------------------------------------------------------------------ planform

/**
 * Planform description of a wing from preset-style params (the same piecewise-linear chord / swept quarter-chord
 * line as builder.wingHalfGeom): { b, S, AR, yc, cr, ct, chord(y), xc4(y) (aft-positive, |y|), twist(y) (rad),
 * incidence, a0 (per rad), alphaL0, clmax2D, cd0, sweepC4, name }.
 * w: params.wing (span, rootChord, tipChord, centerSpan, sweepC4, incidence, washout, airfoil { cl0, cla, clmax, cd0 }).
 */
export function planformFromWingParams(w) {
  const b = w.span, bh = b / 2;
  const yc = Math.min(Math.max((w.centerSpan || 0) / 2, 0), 0.98 * bh);
  const cr = w.rootChord, ct = w.tipChord ?? cr;
  const tL = Math.tan(w.sweepC4 || 0);
  const tw = w.washout || 0;
  const chord = (y) => { const a = Math.abs(y); return a <= yc ? cr : cr + ((ct - cr) * (a - yc)) / (bh - yc); };
  const xc4 = (y) => tL * Math.abs(y);
  const twist = (y) => { const a = Math.abs(y); return a <= yc ? 0 : (tw * (a - yc)) / (bh - yc); };
  const S = 2 * (cr * yc + 0.5 * (cr + ct) * (bh - yc));
  const af = w.airfoil || {};
  const a0 = af.cla ?? 2 * PI;
  return {
    name: af.name || 'wing', b, S, AR: (b * b) / S, yc, cr, ct, chord, xc4, twist, incidence: w.incidence || 0,
    a0, alphaL0: -(af.cl0 ?? 0) / a0, clmax2D: af.clmax ?? null, cd0: af.cd0 ?? null, sweepC4: w.sweepC4 || 0, washout: tw,
  };
}

/** Elliptic planform (benchmark): root chord c0, span b, unswept, untwisted, section slope a0. */
export function ellipticPlanform(b, c0, a0 = 2 * PI) {
  const chord = (y) => c0 * Math.sqrt(Math.max(0, 1 - (2 * y / b) ** 2));
  const S = (PI * b * c0) / 4;
  return { name: 'elliptic', b, S, AR: (b * b) / S, chord, xc4: () => 0, twist: () => 0, incidence: 0, a0, alphaL0: 0, clmax2D: null, cd0: null, sweepC4: 0 };
}

/** Straight-tapered planform (benchmark): span b, root/tip chord, quarter-chord sweep, linear twist to the tip. */
export function taperedPlanform(b, cr, ct, { sweepC4 = 0, washout = 0, a0 = 2 * PI, alphaL0 = 0 } = {}) {
  return planformFromWingParams({ span: b, rootChord: cr, tipChord: ct, centerSpan: 0, sweepC4, washout, incidence: 0, airfoil: { cla: a0, cl0: -alphaL0 * a0 } });
}

// ------------------------------------------------------------------------------------------------ vortex kernel

/** z-velocity at point (px, py, 0) induced by a unit-strength straight vortex segment P1 → P2 (both in z = 0). */
function segW(x1, y1, x2, y2, px, py) {
  // Biot–Savart: v = (1/4π) (r1 × r2)/|r1 × r2|² · r0·(r1/|r1| − r2/|r2|); planar ⇒ only the z component
  const r1x = px - x1, r1y = py - y1, r2x = px - x2, r2y = py - y2;
  const cz = r1x * r2y - r1y * r2x;
  const c2 = cz * cz;
  if (c2 < 1e-20) return 0;   // on the filament line (never at a control point)
  const r1 = Math.hypot(r1x, r1y), r2 = Math.hypot(r2x, r2y);
  const r0x = x2 - x1, r0y = y2 - y1;
  const k = (r0x * (r1x / r1 - r2x / r2) + r0y * (r1y / r1 - r2y / r2)) / (4 * PI);
  return (k * cz) / c2;
}

// ------------------------------------------------------------------------------------------------ solver

function luSolve(A, rhsList) {
  const n = A.length;
  const M = A.map((r) => Float64Array.from(r));
  const piv = new Int32Array(n);
  for (let c = 0; c < n; c++) {
    let p = c, best = Math.abs(M[c][c]);
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > best) { best = Math.abs(M[r][c]); p = r; }
    piv[c] = p;
    if (p !== c) { const t = M[p]; M[p] = M[c]; M[c] = t; }
    const d = M[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / d;
      if (f === 0) continue;
      M[r][c] = f;
      const Mr = M[r], Mc = M[c];
      for (let k = c + 1; k < n; k++) Mr[k] -= f * Mc[k];
    }
  }
  return rhsList.map((rhs) => {
    const x = Float64Array.from(rhs);
    for (let c = 0; c < n; c++) { const p = piv[c]; if (p !== c) { const t = x[p]; x[p] = x[c]; x[c] = t; } }
    for (let r = 1; r < n; r++) { let s = x[r]; const Mr = M[r]; for (let k = 0; k < r; k++) s -= Mr[k] * x[k]; x[r] = s; }
    for (let r = n - 1; r >= 0; r--) { let s = x[r]; const Mr = M[r]; for (let k = r + 1; k < n; k++) s -= Mr[k] * x[k]; x[r] = s / Mr[r]; }
    return x;
  });
}

/**
 * Weissinger extended-lifting-line solution of a planform (see header).
 * opts: { n = 60 panels per half-span, V = 1 (results are coefficients; V only scales Γ) }.
 * Returns { planform, n, y[], dy[], chord[], CLalpha (per rad), alphaZeroLift (rad, wing), at(alpha), atCL(CL),
 *           eInvAt(CL), clmaxCritical(clmax2D?) }, where at()/atCL() return { alpha, CL, CDi, eInv, cl[], ccl[] }.
 */
export function weissinger(pf, opts = {}) {
  const n = Math.max(4, Math.round(opts.n ?? 60));
  const N = 2 * n, b = pf.b, V = 1;
  const yE = new Float64Array(N + 1);
  for (let k = 0; k <= N; k++) yE[k] = -(b / 2) * Math.cos((PI * k) / N);
  yE[n] = 0;
  const y = new Float64Array(N), dy = new Float64Array(N), c = new Float64Array(N), xa = new Float64Array(N + 1), xcp = new Float64Array(N);
  for (let k = 0; k <= N; k++) xa[k] = pf.xc4(yE[k]);
  for (let j = 0; j < N; j++) {
    // control point at the cosine mid-point of the panel (semicircle method, Lan 1974 / Blackwell 1969: with cosine
    // spacing it makes span loading and the Trefftz-plane drag converge fast; the arithmetic mid-point gives O(1/n)
    // errors, e.g. e_inv = 1.015 for an elliptic wing at n = 40) on the bound segment's straight line, a0 c/(4π) behind it
    y[j] = -(b / 2) * Math.cos((PI * (j + 0.5)) / N);
    dy[j] = yE[j + 1] - yE[j];
    c[j] = pf.chord(y[j]);
    const t = (y[j] - yE[j]) / dy[j];
    xcp[j] = xa[j] + t * (xa[j + 1] - xa[j]) + (pf.a0 * c[j]) / (4 * PI);
  }
  const far = 1e4 * b;
  const A = [];
  for (let i = 0; i < N; i++) {
    const row = new Float64Array(N);
    for (let j = 0; j < N; j++) {
      const xA = xa[j], yA = yE[j], xB = xa[j + 1], yB = yE[j + 1];
      // left trailing leg (from +∞ to A), bound A → B, right trailing leg (B to +∞)
      row[j] = segW(xA + far, yA, xA, yA, xcp[i], y[i]) + segW(xA, yA, xB, yB, xcp[i], y[i]) + segW(xB, yB, xB + far, yB, xcp[i], y[i]);
    }
    A.push(row);
  }
  const rhsA = new Float64Array(N), rhsB = new Float64Array(N);
  for (let i = 0; i < N; i++) { rhsA[i] = -V; rhsB[i] = -V * ((pf.incidence || 0) + pf.twist(y[i]) - (pf.alphaL0 || 0)); }
  const [Ga, Gb] = luSolve(A, [rhsA, rhsB]);
  // Trefftz-plane downwash per unit Γ: W[i][k]
  const wT = (G) => {
    const w = new Float64Array(N);
    for (let i = 0; i < N; i++) {
      let s = 0;
      for (let k = 0; k < N; k++) s += G[k] * (1 / (y[i] - yE[k + 1]) - 1 / (y[i] - yE[k]));
      w[i] = s / (2 * PI);
    }
    return w;
  };
  const wa = wT(Ga), wb = wT(Gb);
  const S = pf.S, q = 0.5 * V * V;   // ρ = 1
  const sum = (f) => { let s = 0; for (let j = 0; j < N; j++) s += f(j); return s; };
  const CLa = (2 * sum((j) => Ga[j] * dy[j])) / (V * S);
  const CLb = (2 * sum((j) => Gb[j] * dy[j])) / (V * S);
  // D = −(1/2) Σ Γ w Δy  ⇒ C_D = D/(q S); cross term symmetric (Trefftz operator is symmetric)
  const Daa = (-0.5 * sum((j) => Ga[j] * wa[j] * dy[j])) / (q * S);
  const Dbb = (-0.5 * sum((j) => Gb[j] * wb[j] * dy[j])) / (q * S);
  const Dab = (-0.25 * sum((j) => (Ga[j] * wb[j] + Gb[j] * wa[j]) * dy[j])) / (q * S);
  const AR = pf.AR;
  const at = (alpha) => {
    const CL = alpha * CLa + CLb;
    const CDi = alpha * alpha * Daa + 2 * alpha * Dab + Dbb;
    const cl = new Float64Array(N), ccl = new Float64Array(N);
    for (let j = 0; j < N; j++) { const G = alpha * Ga[j] + Gb[j]; ccl[j] = (2 * G) / V; cl[j] = ccl[j] / c[j]; }
    return { alpha, CL, CDi, eInv: CDi > 1e-12 ? (CL * CL) / (PI * AR * CDi) : null, cl, ccl };
  };
  const atCL = (CL) => at((CL - CLb) / CLa);
  const res = {
    planform: pf, n, y: Array.from(y), dy: Array.from(dy), chord: Array.from(c),
    CLalpha: CLa, CL0: CLb, alphaZeroLift: -CLb / CLa, Daa, Dab, Dbb,
    at, atCL,
    eInvAt: (CL) => atCL(CL).eInv,
    /**
     * Wing C_L when the first section reaches its streamwise c_l,max = clmax2D·cos Λ_c/4 (critical-section estimate,
     * simple-sweep reduction as in the builder's C_Lmax = k·c_l,max·cos Λ_c/4); { CLmax, yCrit, etaCrit, alpha,
     * factor = CLmax / (clmax2D cos Λ) (comparable with the builder's clmaxFactor k) }.
     */
    clmaxCritical(clmax2DIn = pf.clmax2D) {
      if (!(clmax2DIn > 0)) return null;
      const clmax2D = clmax2DIn * Math.cos(pf.sweepC4 || 0);
      // c_l,j(α) = α a_j + b_j  (linear); first section to reach clmax2D as α increases
      let best = Infinity, jb = -1;
      for (let j = 0; j < N; j++) {
        const aj = (2 * Ga[j]) / (V * c[j]), bj = (2 * Gb[j]) / (V * c[j]);
        if (aj <= 0) continue;
        const al = (clmax2D - bj) / aj;
        if (al < best) { best = al; jb = j; }
      }
      if (jb < 0) return null;
      const CL = best * CLa + CLb;
      return { CLmax: CL, alpha: best, yCrit: y[jb], etaCrit: Math.abs(y[jb]) / (b / 2), factor: CL / clmax2D, clmaxStream: clmax2D };
    },
  };
  return res;
}

/**
 * Classical Prandtl lifting line (Glauert Fourier series, symmetric loading, collocation at θ_k = π(k + ½)/(2M)) for
 * UNSWEPT wings: a second, structurally different method (no chordwise position of the bound vortex, no sweep) used
 * as a bracket for the inviscid span efficiency. Γ(θ) = 2bV Σ A_n sin nθ (n odd), y = −(b/2) cos θ;
 *   Σ A_n sin nθ (μ n + sin θ) = μ (α_eff(θ)) sin θ,  μ = c a₀/(4b)   (Anderson, Fundamentals of Aerodynamics §5.3)
 * C_L = π A A₁, C_Di = π A Σ n A_n², e = A₁²/Σ n A_n². Linear in α as above. Returns { CLalpha, at(alpha), atCL(CL) }.
 */
export function prandtlLiftingLine(pf, opts = {}) {
  const M = Math.max(4, Math.round(opts.M ?? 40));
  const b = pf.b, a0 = pf.a0;
  const th = [], ns = [];
  for (let k = 0; k < M; k++) { th.push((PI * (k + 0.5)) / (2 * M)); ns.push(2 * k + 1); }
  const A = th.map((t) => { const yy = -(b / 2) * Math.cos(t), mu = (pf.chord(yy) * a0) / (4 * b); return ns.map((n) => Math.sin(n * t) * (mu * n + Math.sin(t))); });
  const rhs = (f) => th.map((t) => { const yy = -(b / 2) * Math.cos(t), mu = (pf.chord(yy) * a0) / (4 * b); return mu * Math.sin(t) * f(yy); });
  const [Aa, Ab] = luSolve(A, [rhs(() => 1), rhs((yy) => (pf.incidence || 0) + pf.twist(yy) - (pf.alphaL0 || 0))]);
  const AR = pf.AR;
  const at = (alpha) => {
    let s1 = 0, sn = 0;
    for (let k = 0; k < M; k++) { const An = alpha * Aa[k] + Ab[k]; if (k === 0) s1 = An; sn += ns[k] * An * An; }
    const CL = PI * AR * s1, CDi = PI * AR * sn;
    return { alpha, CL, CDi, eInv: CDi > 1e-14 ? (CL * CL) / (PI * AR * CDi) : null };
  };
  const CLa = PI * AR * Aa[0], CLb = PI * AR * Ab[0];
  return { CLalpha: CLa, CL0: CLb, alphaZeroLift: -CLb / CLa, at, atCL: (CL) => at((CL - CLb) / CLa) };
}

// ------------------------------------------------------------------------------------------------ strip model side

/**
 * The simulator's strip model of the wing (group 'wing' surfaces of a built model, aero.surfaceForces) in a uniform
 * free stream at body angle of attack alpha (rad), no rotors / bodies / downwash. Returns { alpha, CL, CD, CDp, CDld,
 * S, AR, e, strips: [{ y, chord, area, cl, cd }] } with C_D referenced to the wing's projected area (model.ref.S when
 * the model has one wing; Σ strip area × cos Γ otherwise) and CDld = CD − Σ c_d0 S_i / S (lift-dependent part).
 */
export function stripWing(model, alpha, opts = {}) {
  const V = opts.V ?? 17, rho = opts.rho ?? 1.225;
  const wings = model.surfaces.filter((s) => (opts.group ?? 'wing') === s.group);
  const servoPos = opts.servoPos ? Float64Array.from(opts.servoPos) : new Float64Array(model.servos?.length || 0);
  const vBody = [V * Math.cos(alpha), 0, V * Math.sin(alpha)];
  const ctx = { vBody, omega: [0, 0, 0], windBody: [0, 0, 0], rho, servoPos, washAt: undefined, alphaWing: alpha + (wings[0]?.incidence || 0), sigmaWing: 0 };
  const lhat = [Math.sin(alpha), 0, -Math.cos(alpha)], vhat = [Math.cos(alpha), 0, Math.sin(alpha)];
  let L = 0, D = 0, Sproj = 0, Dp = 0;
  const strips = [];
  for (const s of wings) {
    const det = [];
    const r = surfaceForces(s, ctx, det);
    L += r.F[0] * lhat[0] + r.F[2] * lhat[2];
    D -= r.F[0] * vhat[0] + r.F[1] * vhat[1] + r.F[2] * vhat[2];
    const cG = Math.abs(s.zAxis?.[2] ?? 1);
    s.strips.forEach((st, i) => {
      const d = det[i];
      Sproj += st.area * cG;
      Dp += d.q * st.area * (s.airfoil.cd0 || 0);
      strips.push({ y: st.pos[1], chord: st.chord, area: st.area, cl: d.CL, cd: d.CD, alpha: d.alpha });
    });
  }
  const S = opts.S ?? Sproj;
  const qS = 0.5 * rho * V * V * S;
  strips.sort((a, b) => a.y - b.y);
  const w0 = wings[0] || {};
  return { alpha, CL: L / qS, CD: D / qS, CDp: Dp / qS, CDld: (D - Dp) / qS, S, AR: w0.AR, e: w0.e, CLalpha3D: w0.CLalpha, strips };
}

/** Strip-model state at a given wing lift coefficient (secant on α). */
export function stripWingAtCL(model, CL, opts = {}) {
  let a0 = 0, f0 = stripWing(model, a0, opts).CL - CL;
  let a1 = 4 * (PI / 180), f1 = stripWing(model, a1, opts).CL - CL;
  for (let it = 0; it < 30 && Math.abs(f1) > 1e-10; it++) {
    const a2 = a1 - (f1 * (a1 - a0)) / (f1 - f0);
    a0 = a1; f0 = f1; a1 = a2; f1 = stripWing(model, a1, opts).CL - CL;
  }
  return stripWing(model, a1, opts);
}

// ------------------------------------------------------------------------------------------------ comparison

/** Kroo's viscous drag-due-to-lift factor (per unit section c_d0 and C_L²) used for the e_est bracket. */
export const KROO_KV = Object.freeze({ low: 0.2, nominal: 0.38, high: 0.6 });

/**
 * Lifting-line vs strip-model comparison for the main wing of one design.
 *   params: preset params (params.wing), model: buildVehicle(params)
 *   opts: { n = 60, CLcruise (wing C_L of the cruise trim), CLs: { label: CL } extra points, Sref,
 *           cruise: { V, rho, etaChain } (optional: converts the cruise-point drag differences to bus power),
 *           servoPos (optional: control deflections of the trim, e.g. the tailsitter's elevons; both models see them),
 *           fuselageWidth (Kroo's s = 1 − 2(d/b)² on e_inv; default params.fuselage.width, 0 disables) }
 * Points above 0.98 × the strip model's C_Lmax are reported for the lifting line only (strip: null).
 * Returns { planform, ll: { CLalpha, alphaZeroLiftDeg, clmaxCrit }, prandtl (unswept wings only: { CLalpha }),
 *           strip: { CLalpha, e, clmax3D, clmaxFactor },
 *           points: [{ label, CL, ll: { alphaDeg, CDi, eInv }, prandtl?: { CDi, eInv }, strip: { alphaDeg, CDld, eStrip } | null,
 *           viscous: { low, nominal, high } (K_v c_d0 C_L²), eEst: {…} (Oswald e of LL + viscous), dCD: {…} (strip −
 *           (LL + viscous)), eCal: {…} (the value of params.wing.e that makes the strip model's lift-dependent drag
 *           equal LL + viscous at this C_L), power?: { dDragN: {…}, dPbusW: {…} } }],
 *           spanLoad (cruise: eta, c_l/C_L for LL and strip) }.
 */
export function compareWing(params, model, opts = {}) {
  const pf0 = planformFromWingParams(params.wing);
  const d2r = PI / 180;
  const S = opts.Sref ?? model.ref?.S ?? pf0.S;
  // control-surface deflections (e.g. the cruise trim's elevons): the lifting line sees the SAME local zero-lift
  // shift the strip model applies, Δα_L0,i = −Δc_l,i / C_Lα,surface (strip increment at fixed α, linear range)
  const servoPos = opts.servoPos && opts.servoPos.some((v) => Math.abs(v) > 1e-9) ? Float64Array.from(opts.servoPos) : null;
  let pf = pf0, flapShift = null;
  if (servoPos) {
    const a0 = 2 * d2r;
    const base = stripWing(model, a0, { S }).strips, defl = stripWing(model, a0, { S, servoPos }).strips;
    const wingSurf0 = model.surfaces.find((s) => s.group === 'wing');
    const cla = wingSurf0?.CLalpha || 2 * PI;
    flapShift = base.map((st, i) => ({ y: st.y, half: st.area / st.chord / 2, d: -(defl[i].cl - st.cl) / cla })).filter((q) => Math.abs(q.d) > 1e-9);
    const extra = (y) => { for (const q of flapShift) if (Math.abs(y - q.y) <= q.half + 1e-9) return q.d; return 0; };
    // twist is an incidence (positive = more lift); a zero-lift-angle shift Δα_L0 enters with the opposite sign
    pf = { ...pf0, twist: (y) => pf0.twist(y) - extra(y) };
  }
  const ll = weissinger(pf, { n: opts.n ?? 60 });
  const unswept = Math.abs(pf.sweepC4) < 1e-6;
  const pr = unswept ? prandtlLiftingLine(pf, { M: 40 }) : null;
  // classical-lifting-line bracket of the inviscid span efficiency (model form): ratio e_inv,Prandtl / e_inv,Weissinger
  // on the planform with its sweep removed (exact planform when unswept), applied to the Weissinger induced drag
  const pfU = unswept ? pf : { ...pf, sweepC4: 0, xc4: () => 0 };
  const prU = unswept ? pr : prandtlLiftingLine(pfU, { M: 40 });
  const llU = unswept ? ll : weissinger(pfU, { n: opts.n ?? 60 });
  // strip model: lift slope from two angles, at the same reference area
  const sOpt = { S, servoPos: servoPos || undefined };
  const s0 = stripWing(model, 0, sOpt), s1 = stripWing(model, 2 * d2r, sOpt);
  const stripCLa = (s1.CL - s0.CL) / (2 * d2r);
  const wingSurf = model.surfaces.find((s) => s.group === 'wing');
  const stripClmax = wingSurf?.airfoil?.clmax ?? Infinity;
  const eModel = wingSurf?.e ?? params.wing?.e ?? 0.8;
  const pts = [];
  const CLs = { ...(opts.CLcruise ? { cruise: opts.CLcruise } : {}), ...(opts.CLs || {}) };
  const cd0 = pf.cd0 ?? wingSurf?.airfoil?.cd0 ?? 0.01;
  const mapK = (f) => Object.fromEntries(Object.keys(KROO_KV).map((k) => [k, f(k, KROO_KV[k])]));
  // Kroo's fuselage span-efficiency factor (opts.fuselageWidth: 0 disables; default: params.fuselage.width)
  const dF = Math.max(0, opts.fuselageWidth ?? params.fuselage?.width ?? 0);
  const sFuse = Math.max(0.5, 1 - 2 * (dF / pf.b) ** 2);
  for (const [label, CL] of Object.entries(CLs)) {
    const L = ll.atCL(CL);
    const st = CL <= 0.98 * stripClmax ? stripWingAtCL(model, CL, sOpt) : null;
    const visc = mapK((k, kv) => kv * cd0 * CL * CL);
    const target = mapK((k) => L.CDi / sFuse + visc[k]);
    const rP = (prU.atCL(CL).eInv ?? 1) / (llU.atCL(CL).eInv ?? 1);
    const targetP = mapK((k) => L.CDi / (rP * sFuse) + visc[k]);
    const pt = {
      label, CL,
      ll: { alphaDeg: L.alpha / d2r, CDi: L.CDi, eInv: L.eInv, eInvFuse: L.eInv != null ? L.eInv * sFuse : null },
      strip: st ? { alphaDeg: st.alpha / d2r, CDld: st.CDld, CDp: st.CDp, eStrip: (CL * CL) / (PI * pf.AR * st.CDld) } : null,
      dAlphaDeg: st ? L.alpha / d2r - st.alpha / d2r : null,
      viscous: visc,
      eEst: mapK((k) => (CL * CL) / (PI * pf.AR * target[k])),
      dCD: st ? mapK((k) => st.CDld - target[k]) : null,
      // strip lift-dependent drag (incl. its twist term) scales exactly as 1/e at fixed C_L ⇒ e_cal = e·CDld/target
      eCal: st && CL > 0.1 ? mapK((k) => (eModel * st.CDld) / target[k]) : null,
      // the same with the classical (Prandtl/Glauert) lifting line's span efficiency: the model-form low end
      prandtlRatio: rP,
      eCalPrandtl: st && CL > 0.1 ? mapK((k) => (eModel * st.CDld) / targetP[k]) : null,
    };
    if (pr) { const P = pr.atCL(CL); pt.prandtl = { CDi: P.CDi, eInv: P.eInv }; }
    if (st && opts.cruise && label === 'cruise') {
      const { V, rho, etaChain } = opts.cruise;
      const qS = 0.5 * rho * V * V * S;
      const dD = mapK((k) => pt.dCD[k] * qS);
      pt.power = { qS, wingDragStripN: (st.CDld + st.CDp) * qS, dDragN: dD, dPbusW: mapK((k) => (dD[k] * V) / etaChain), etaChain };
    }
    pts.push(pt);
  }
  // span loading at the cruise C_L (or C_L = 0.5)
  const CLsp = opts.CLcruise ?? 0.5;
  const Lc = ll.atCL(CLsp), sc = stripWingAtCL(model, CLsp, sOpt);
  const b2 = pf.b / 2;
  const spanLoad = [];
  for (let k = 0; k <= 10; k++) {
    const eta = k / 10;
    const yq = eta * b2 * 0.999;
    // LL: interpolate on the right half
    let j = ll.y.findIndex((v) => v >= yq);
    if (j <= 0) j = Math.max(1, j);
    const yA = ll.y[j - 1], yB = ll.y[j];
    const t = yB > yA ? (yq - yA) / (yB - yA) : 0;
    const clLL = Lc.cl[j - 1] + t * (Lc.cl[j] - Lc.cl[j - 1]);
    const right = sc.strips.filter((s) => s.y > 0);
    const nearest = right.reduce((a, s) => (Math.abs(Math.abs(s.y) - yq) < Math.abs(Math.abs(a.y) - yq) ? s : a), right[0]);
    spanLoad.push({ eta, clLL: clLL / CLsp, clStrip: nearest ? nearest.cl / CLsp : null });
  }
  const crit = ll.clmaxCritical(pf.clmax2D);
  // C_Lmax is a low-speed property: the critical-section estimate of the CLEAN wing (no cruise-trim deflections)
  const critClean = servoPos ? weissinger(pf0, { n: opts.n ?? 60 }).clmaxCritical(pf0.clmax2D) : crit;
  return {
    planform: { name: pf.name, b: pf.b, S: pf.S, AR: pf.AR, cr: pf.cr, ct: pf.ct, taper: pf.ct / pf.cr, sweepC4Deg: pf.sweepC4 / d2r, washoutDeg: (pf.washout || 0) / d2r, a0: pf.a0, alphaL0Deg: pf.alphaL0 / d2r, cd0 },
    ll: { CLalpha: ll.CLalpha, alphaZeroLiftDeg: ll.alphaZeroLift / d2r, CL0: ll.CL0, clmaxCrit: critClean, clmaxCritDeflected: crit },
    prandtl: pr ? { CLalpha: pr.CLalpha, CL0: pr.CL0 } : null,
    fuselage: { width: dF, s: sFuse },
    strip: {
      CLalpha: stripCLa, CLalphaSurface: wingSurf?.CLalpha ?? null, e: eModel, alphaZeroLiftDeg: -s0.CL / stripCLa / d2r,
      CL0: s0.CL, clmax3D: Number.isFinite(stripClmax) ? stripClmax : null,
      clmaxFactor: params.wing?.clmaxFactor ?? null,
    },
    points: pts, spanLoad, n: ll.n,
    deflected: servoPos ? { servoPos: Array.from(servoPos), maxZeroLiftShiftDeg: flapShift.reduce((m, q) => Math.max(m, Math.abs(q.d)), 0) / d2r } : null,
  };
}
