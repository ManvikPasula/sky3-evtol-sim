// rotor.js — propeller / lift-rotor aerodynamics for the Sky 3-1 eVTOL simulator (SPEC §2.2).
//
// MODEL
// -----
// Quasi-steady annular blade-element / momentum theory (BEMT) precomputed into non-dimensional tables over
// the axial inflow ratio λc = Vax/(ΩR) (Vax = v_hub·a with v_hub the hub velocity relative to the air, positive
// for flow entering from the front, i.e. climb / forward flight of a pusher) and advance ratio
// μ = |Vip|/(ΩR), looked up at run time by bilinear
// interpolation and dimensionalised with the instantaneous Ω and ρ:
//     T = CT ρA(ΩR)²,   Q = CQ ρA(ΩR)²R,   H = CH ρA(ΩR)²,   M_hub = CM ρA(ΩR)²R,   A = πR²   (rotor conv.)
// Prop convention (APC/UIUC) used for validation: CTp = T/(ρn²D⁴) = (π³/4)CT, CPp = P/(ρn³D⁵) = (π⁴/4)CQ,
// J = V/(nD) = π·λc, η = J·CTp/CPp, FM = CT^1.5/(√2·CQ) = CTp^1.5/(√(π/2)·CPp).
// table.CT0 / CQ0 are the static rotor-convention coefficients (controller.js uses CQ0/CT0·R = Q/T).
//
// Blade element (Leishman, Principles of Helicopter Aerodynamics 2nd ed. ch. 3; Johnson, Rotorcraft
// Aeromechanics ch. 4). Station x = r/R ∈ [0.15, 1], azimuth ψ (advancing blade at ψ = +90°):
//     u_T = x + μ sinψ,  u_P = λ = λc + λi(x),  φ = atan2(u_P, u_T),  α = θ(x) − φ  (wrapped to ±π)
//     dCT/dx = (Nb ĉ/2π)⟨ū²(Cl cosφ − Cd sinφ)⟩_ψ           ū² = u_T² + u_P²,  ĉ = c/R
//     dCQ/dx = (Nb ĉ/2π)⟨ū²(Cl sinφ + Cd cosφ)⟩_ψ · x
//     dCH/dx = (Nb ĉ/2π)⟨ū²(Cl sinφ + Cd cosφ) sinψ⟩_ψ     (> 0 = opposing the in-plane hub velocity Vip)
//     dCM/dx = (Nb ĉ/2π)⟨ū²(Cl cosφ − Cd sinφ) sinψ⟩_ψ · x (advancing side lifts more ⇒ hub roll moment)
// Radial flow μ cosψ is ignored (independence principle). u_T depends on ψ only through sinψ, so the ψ-average
// is a midpoint rule on ψ ∈ [−π/2, π/2] with 12 stations (≡ 24 stations around the disk). Radial integration:
// 16-point Gauss–Legendre on [0.15, 1]. Section pitch from the geometric pitch length P (SPEC):
// θ(x) = atan(P/(2πxR)) + pitchOffset. Planform: chordShape() (APC-E: chord peak ≈ 1.25·c75 at 0.4R, pointed
// tip; carbon: straighter), research 01 §2.1.
//
// Momentum side, per annulus (Glauert, with Prandtl tip loss F in the momentum term):
//     dCT/dx = 4 F x λi √(μ² + λ²)   ⇔   λi(x) = inducedInflow(λc, μ, (dCT/dx)/(2Fx))
//     F = (2/π) acos(e^−f),  f = (Nb/2)(1 − x)√(x² + λ²)/(x|λ|)
// solved for λi(x) at every annulus by a secant-expanded bracket + Illinois iteration (each annulus has a
// unique root with the softened stall below; verified numerically for M = 15, not for M ≥ 20).
// inducedInflow(λc, μ, CT) is a single-valued inflow model used both per annulus and for the disk:
//   CT > 0: λi = λh·E,  λh = √(CT/2),  E·√(m² + (x_e + E)²) = 1,  x = λc/λh, m = μ/λh;
//           x_e = x in climb; in descent x_e = x + w(m)(1/e(x) − e(x) − x), w = 1 − smoothstep(0.75, 1.5, m),
//           where e(x) = vi/vh = axialInducedRatio(x) is the empirical axial curve: Leishman's vortex-ring
//           polynomial (κ = 1.15, k1..k4 = −1.125, −1.372, −1.718, −0.655) normalised by κ (= momentum theory at
//           x = 0), C¹-blended to the normal-working-state branch over x ∈ [−0.6, 0] and corrected by an x⁴ term
//           to meet the windmill-brake branch −x/2 − √(x²/4 − 1) at x = −2. With m = 0 this reproduces e(x)
//           exactly; at m ≥ 1.5 it is pure Glauert; the root is unique for every (x, m).
//   CT ≤ 0: λi = CT/(2√(μ² + λc² + |CT|/2)) (windmill states; smooth through CT = 0).
// The disk-equivalent λi = inducedInflow(λc, μ, CT_total) is stored in the table (LI) and used for vi and the
// wake, so hover vi = √(T/(2ρA)) exactly (SPEC hover-consistency check); the annular solution itself is
// non-uniform (ideal-blade FM with Cd = 0 and F = 1 is 0.96, i.e. κ ≈ 1.04 from inflow non-uniformity).
//
// Section aerodynamics, valid over ±180° (Beard & McLain 2012 sigmoid blend):
//     attached   Cl = Clα(α − α0),  Cd = cd0 + cd2(Cl_att − clCdMin)²
//     flat plate Cn = cd90 sinα,  Cl = Cn cosα,  Cd = cd0 + Cn sinα
//     σ(α) blend with M = 15 /rad (softened: rotational stall delay; a sharp drop creates multiple BEMT roots);
//     the sigmoid centre is found numerically so that the PEAK of the blended curve equals clmax.
// Defaults (calibrated, see "Validation"): Clα 6.2/rad, α0 −4°, cd0 0.0257 (apcE) / 0.0213 (carbon) at
// Re75 = 1e5, scaled ∝ (Re75/1e5)^−0.3 with Re75 from a nominal 90 m/s tip speed (size effect only; Re is
// constant within one table), cd2 0.07 / 0.05, clCdMin 0.3, clmax 1.35, cd90 1.6. Compressibility, blade
// flexibility, dynamic inflow and dynamic stall are neglected (tip Mach < 0.45 for all presets).
//
// Stopped / slowly turning rotors and out-of-grid inflow: the table is used inside its grid and blended by a
// smoothstep weight w (λc within 0.05 of the low edge, in [2, 3] at the high edge (default grid; custom grids: the
// last 0.10), μ within 0.2 of μmax, or Ω → 0) toward a stopped-blade strip model integrated from the same section
// polar at Ω = 0:
//     T_s = −½ρ Vax|Vax| kAx A + ½ρ Vip² kTip A,   H_s = ½ρ |V| Vip kIp A,   Q_s = ½ρ Vax|Vax| kQ A R
// (kIp averaged over a random parking azimuth, ⟨|sinψ|³⟩ = 4/(3π); kQ gives the windmill starting torque).
// The λc grid extends to 3.0 (a stopped/slowly turning prop in axial flow, λc = Vax/(ΩR) ≫ 1): the BEMT loads per
// ½ρV²A (2CT/λc², 2CQ/λc²) are flat by λc ≈ 2 (turbine/windmill state incl. its small momentum deficit), so the
// windmilling torque curve Q(Ω) at fixed airspeed is BEMT all the way down to Ω ≈ V/(2R) (needed for the ESC braking /
// folding analysis). The stopped-blade limit (no momentum deficit) is ≈ 11 % above the BEMT plateau in axial flow;
// the wide [2, 3] blend spreads that over a 33 % change of Ω. (Before: grid ended at 0.7 and the 2.4× drop of CQ/λc²
// between λc = 0.6 and its plateau was squeezed into λc 0.6–0.7.)
// Result: continuous, bounded and NaN-free for any Ω ≥ 0 and any velocity (tests: dense Ω/V/direction sweeps).
// Folding blades (rotor.fold): a stopped folding prop facing a forward axial flow has its blades swept back flat
// against the spinner/nacelle by the dynamic pressure. The engagement e = e_ax·e_Ω, with
// e_ax = smoothstep(0, 0.5, Vax/|V|) (the blades are only pushed back about their hinges by a forward axial flow
// component; fully folded for incidence ≤ 60°, not at all in edgewise or reverse flow) and
// e_Ω = 1 − smoothstep(0, FOLD_OMEGA, Ω) (centrifugal unfolding), blends the complete unfolded loads (weight 1 − e;
// table and stopped-blade parts alike, since a slowly turning prop in fast axial flow can be on either) with the
// drag of the folded blades (weight e): F_f = −½ρ|V| V·CdA_f along the flow, no torque (a folded prop cannot windmill).
// CdA_f = rotor.foldedCdA (m², e.g. from the prop catalogue) or, by default, two blades lying streamwise:
//     CdA_f = Nb · 2S_b · C_f · FF · K_i,   S_b = R²∫ĉ dx (blade planform), C_f = 0.074 Re^−0.2 (turbulent flat plate,
//     Re = 20 m/s · c75/ν), FF = 1.21 (t/c ≈ 0.10, Raymer 12.30), K_i = 1.5 (root/hinge yoke interference, blades not
//     exactly streamwise). The chord-based Re is deliberately conservative: the folded blade's boundary layer runs
//     along the span (Re on 0.85R would give C_f ≈ 0.6×); the margin covers the twisted root, the hinge and partial
//     unfolding at low dynamic pressure.
// ⇒ ≈ 3.6·10⁻⁴ m² for an 18″ folding prop (research 02 §5: ≈ 8·10⁻⁴ m² for nacelle + folded blades; the nacelle/
// spinner body drag is a separate builder drag body). Before: loads × (1 − 0.9) left ≈ 1.6·10⁻³ m², 3–5× too high.
// Both factors are smooth, so the loads stay continuous through Vax = 0 (a folding rotor passing edgewise flow).
// Known limitation: the stopped-blade model ignores rotation, so in the μ blend band (0.7–0.9) a slowly turning
// rotor's loads fall from the BEMT value toward the Ω = 0 value (e.g. 20×6.5 at μ = 0.9: CT 0.027 → 0.006). Only
// reached in brief spin-up/stop transients of edgewise rotors (|ΔT| < 2 N, |ΔQ| < 0.05 N m).
//
// Ground effect (rotorAero's optional groundDist = distance from the hub to the ground plane along −a, i.e. hub
// height / cos(axis tilt from vertical); model.js computes it): Cheeseman & Bennett (ARC R&M 3021, 1955) image-source
// model. The image rotor induces an upwash Δv = ρ_g·vi at the disk,
//     ρ_g = (R/4z)² · vi²/(vi² + V_ip²)        (forward-flight form: wake skew tan χ = V_ip/vi),
// with z clamped to ≥ 0.5R and the correction faded smoothly to 0 between z = 3R and 4R ((R/4z)² < 0.7 % there).
// CB's statement is that at a given thrust the inflow through the disk is reduced by (1 − ρ_g) (their T_IGE/T_OGE =
// 1/(1 − ρ_g) "at constant power" assumes induced power only). Applied at CONSTANT RPM inside the BEMT: the table is
// re-entered at an equivalent axial inflow λc' < λc chosen so that its total disk inflow equals the CB value,
//     λc' + λi,tab(λc') = λc + (1 − ρ_g)·λi,mom(λc, μ, CT(λc'))      (secant, ≤ 5 lookups; only within 4R of the ground)
// i.e. the blade-element thrust/torque at the reduced inflow (profile power gets no credit). Result for the preset
// rotors in hover (z/R = 0.5 / 1 / 2): T_IGE/T_OGE at fixed Ω = 1.04–1.14 / 1.011–1.034 / 1.003–1.008 (low-pitch lift
// props at the top of the range); P_IGE/P_OGE at fixed thrust = 0.82–0.91 / 0.954–0.976 / 0.988–0.994 (CB at constant
// thrust for FM ≈ 0.65: 1 − 0.65·ρ_g = 0.84 / 0.96 / 0.99). rotorAero returns kGE = T_IGE/T_OGE (1 out of ground
// effect) and the reduced vi.
//
// Wake (rotorWashVelocity): actuator-disk stream tube swept from the disk along wakeDir (= normalised
// −v_hub − vi·a), i.e. a SKEWED (oblique) cylinder: a point p is traced back along wakeDir to the disk plane,
//     d = ((p − hub)·a)/(wakeDir·a)   (wake age: distance along wakeDir from the disk plane),
//     footprint offset e = (p − hub) − d·wakeDir   (lies in the disk plane),  p is in the wake if |e| < Rw(d).
// Induced velocity along −a:  v(d) = vi(1 + d/√(R² + d²)); contracted footprint radius from mass conservation
// through the disk, Rw(d) = R·√((Vn + vi)/(Vn + v(d))) with Vn = max(0, Vax) the axial freestream component
// (rotorState.Vax, optional; 0 ⇒ the hover formula R/√(1 + d/√(R² + d²)) of SPEC). Smooth radial edge over the
// outer 20 % of Rw, faded out between 5R and 8R downstream; also applied for −1.5R < d < 0 (inflow acceleration
// ahead of the disk) so the velocity is continuous through the disk plane (SPEC only requires 0 < d < 8R).
// For an axial wake (hover, cruise propeller) this is identical to SPEC's straight tube (d = (p−hub)·wakeDir,
// radius ⊥ wakeDir). SPEC deviation, on purpose: SPEC measures the radius perpendicular to wakeDir, i.e. a
// circular cylinder of radius R around the skewed wake axis, which for a lift rotor in transition is several
// times too thick in the a-direction (the true cross-section is the disk projected along wakeDir, an ellipse
// with semi-axes R and R·|wakeDir·a|) and put tail surfaces into the wake core that geometrically lie outside it.
//
// Slipstream SWIRL (placement-study E10, model-form sensitivity, default OFF: model.aero.slipstreamSwirl). When the rotor
// state carries its aerodynamic torque Q, the air density rho and the free-stream speed V at the hub (physics/model.js adds
// them only with the switch on), the wake seen by LIFTING-SURFACE strips (aero.js passes the strip's half-span vector:
// averaged over the strip span; drag bodies never) also rotates in the rotor's sense: w_swirl = s·v_θ(r)·(a × e_r),
// s = rotor.spin (ω = s·Ω·a), e_r = e/|e|, with
//     v_θ(r) = N_b·Γ_b(r)/(2π r),   Γ_b(r) = Γ0·(x − 0.2)(1 − x) on 0.2 ≤ x = r/Rw(d) < 1 (0 inboard of 0.2),
// r measured in the contracted wake (radius Rw(d) as for the axial wash) and the same radial / axial fades (fr·fa). Γ0 makes
// the far-wake angular-momentum flux equal the rotor torque, ρ·U·N_b·∫Γ_b r_w dr_w = Q over that wake (0 ≤ r_w ≤ Rw∞), with
// U = V + 2vi, V = |v_hub| the free-stream speed at the hub (rotor state field V) and Rw∞² = R²·(Vn + vi)/(Vn + 2vi) the
// far-wake radius of the axial wash (Vn = max(0, Vax)). This is ρ·U·N_b·Rw∞²·I·Γ0 = Q, I = ∫_0.2^1 (x − 0.2)(1 − x)x dx
// = 0.0512, so N_b cancels:
//     v_θ = s·Q·(x − 0.2)(1 − x)/(2π·ρ·U·Rw∞²·I·r) = s·Q·(Vn + 2vi)(x − 0.2)(1 − x)/(2π·ρ·(V + 2vi)·(Vn + vi)·R²·I·r).
// For an axial, non-descending inflow (V = Vn) this is s·Q·(x − 0.2)(1 − x)/(2π·ρ·(Vn + vi)·R²·I·r). U is the free-stream
// speed V plus 2vi, not the axial component Vn plus 2vi: an edgewise rotor (Vn = 0, a lift rotor in transition) has U ≈ V and
// a bounded coefficient (≤ 2·s·Q/(2π·ρ·V·R²·I)). With U = Vn + 2vi, as coded before, its U was 2vi; vi → 0 at the BEMT table
// edge (μ → 0.9, table weight → 0) while the stopped-blade torque stays finite, so the coefficient had a 1/vi singularity
// (v_θ up to 5.6 km/s at the fin behind a lift rotor spinning up at 16 m/s: the flown swirl-on runs tumbled).
// Swirl exists only DOWNSTREAM of the disk (d > 0; upstream the flow is irrotational: no swirl ahead of an actuator disk) and
// only for vi > 0. Without Q / rho / V in the state (switch off, controller-side states, analysis callers) the term is
// exactly absent and the arithmetic is unchanged.
//
// Validation (tests/rotor.test.js, research 01 §3): APC 10×5E static CT0 0.095 / CP0 0.040 / FM 0.59 vs UIUC
// 0.10 / 0.040–0.045 / 0.6; at J = 0.346 CT 0.0553, CP 0.0316, η 0.60 vs 0.0543, 0.0323, 0.58; APC-E 15–20″
// and T-Motor carbon 15–20″ inside the published CT0/CP0/FM bands ±15 %; zero-thrust J = 1.25–1.42·P/D
// (0.94–0.96 × the aerodynamic pitch); η_max 0.61–0.74; edgewise thrust rise +6.5/+20/+32 % at μ = 0.05/0.1/0.15.
//
// SPEC deviations / extensions: annular (not uniform-inflow) BEMT; rotorAero additionally returns H, Mhub
// (hub moment of the rigid rotor, −s·M·û_ip: the advancing side lifts more; model.js adds it to the airframe moment),
// lamC, mu, Vax (m/s; model.js passes it in the rotorStates given to rotorWashVelocity for the freestream-aware wake
// contraction), kGE; optional 6th argument groundDist (ground effect); table also stores CM, LI, stopped.foldedCdA;
// extra exports bemtPoint, propellerPoint, axialInducedRatio, inducedInflow, groundEffectRatio, foldedBladeCdA,
// estimateRotorInertia, chordShape, clearRotorTableCache.
// Blade fields are taken from rotor.blade, else rotor.prop, else the rotor itself, else the style defaults.

import { clamp, smoothstep, rodrigues, rotateAboutPivot } from '../core/math.js';

const PI = Math.PI;
const TWO_PI = 2 * Math.PI;
const SQRT_HALF_PI = Math.sqrt(Math.PI / 2);

// ----------------------------------------------------------------------------------------- blade geometry
/** Folding-prop model: centrifugal unfold speed (rad/s); see header. */
export const FOLD_OMEGA = 40;
/** Folded-blade drag model (default CdA_f from blade geometry, see header). */
const FOLD_RE_SPEED = 20, FOLD_FF = 1.21, FOLD_KINT = 1.5;
/** Ground effect: z clamp and fade band (in rotor radii). */
export const GE_ZMIN_R = 0.5, GE_FADE0_R = 3, GE_FADE1_R = 4;

/** Blade planform/airfoil presets (c/R at 0.75R, tip chord/c75, airfoil). */
export const BLADE_STYLES = {
  // APC Thin Electric (E): wide root, chord peak ≈0.2R at 0.4R, pointed tip (research 01 §2.1 table).
  apcE: { chordRatio75: 0.1285, taper: 0.16 },
  // Carbon multirotor (T-Motor style): narrower, straighter planform.
  carbon: { chordRatio75: 0.1175, taper: 0.43 },
};
const AIRFOIL_DEFAULT = {
  cla: 6.2, // per rad (thin cambered low-Re section, effective incl. rotational lift augmentation)
  alpha0: -4 * PI / 180, // zero-lift angle relative to the geometric-pitch chord line
  cd0: 0.0257, // minimum profile drag at Re75 = 1e5; scaled by (Re75/1e5)^-0.3 in defaultBladeGeometry
  cd2: 0.07, // Cd = cd0 + cd2 (Cl − clCdMin)²
  clCdMin: 0.3,
  clmax: 1.35, // effective peak Cl of the blended curve (sigmoid centre at α−α0 = clmax/Clα + 0.075 rad)
  cd90: 1.6, // flat-plate normal-force coefficient at 90° (research 01 §2.1)
};
// 'carbon' multirotor props: thinner, less cambered sections, smoother finish (higher FM, lower J0)
const AIRFOIL_CARBON = { cd0: 0.0213, cd2: 0.05 };
/** Nominal operating point for the Reynolds-number size correction of cd0 (tip speed 90 m/s, ISA SL). */
const RE_TIP_SPEED = 90, RE_NU = 1.789e-5 / 1.225;
const X_HUB = 0.15;
const STALL_M_DEFAULT = 15;

/**
 * Sensible default blade for a propeller of diameter D (m), pitch length (m) and blade count.
 * style 'apcE' (default, APC Thin-Electric-like) or 'carbon' (T-Motor-like multirotor carbon prop).
 */
export function defaultBladeGeometry(D, pitch, blades = 2, style = 'apcE') {
  const key = BLADE_STYLES[style] ? style : 'apcE';
  const st = BLADE_STYLES[key];
  const af = { ...AIRFOIL_DEFAULT, ...(key === 'carbon' ? AIRFOIL_CARBON : {}) };
  // Reynolds size effect evaluated once at a nominal hover-like condition (cd0 ∝ Re^-0.3, research 01 §0):
  // Re75 = 0.75·V_tip·c75/ν.  (Within one table Re is held constant; see header.)
  const c75 = st.chordRatio75 * (D / 2);
  const Re75 = (0.75 * RE_TIP_SPEED * c75) / RE_NU;
  const cd0 = af.cd0 * Math.pow(clamp(Re75, 2e4, 1e6) / 1e5, -0.3);
  return {
    style: key,
    chordRatio75: st.chordRatio75,
    taper: st.taper,
    ...af,
    cd0,
    Re75,
    // informational
    D, pitch, blades,
  };
}

/** Normalised chord distribution c(x)/c(0.75) for a given taper (= c_tip/c_75). */
export function chordShape(x, taper) {
  const tp = clamp(taper, 0.05, 1.5);
  const m = Math.max(1.0, 1.67 - 0.63 * tp); // peak (x = 0.4) chord ratio; fits APC-E and carbon rows
  // quadratic outboard of 0.4R through (0.4, m), (0.75, 1), (1, taper)
  const c2 = (m - 1 + 1.4 * (tp - 1)) / 0.21;
  const b = 4 * (tp - 1) - 0.25 * c2;
  let s;
  if (x >= 0.4) {
    const d = x - 0.75;
    s = 1 + b * d + c2 * d * d;
  } else {
    const t = clamp((x - X_HUB) / (0.4 - X_HUB), 0, 1);
    s = m * (0.7 + 0.3 * Math.sin(0.5 * PI * t));
  }
  return Math.max(s, 0.02);
}

/** Polar moment of inertia estimate of prop + motor bell about the shaft (kg m²), research 01 §4.4 / 05 §4. */
export function estimateRotorInertia(D, blades = 2) {
  return 1.5e-4 + 0.022 * Math.pow(D, 5) * (blades / 2);
}

// ----------------------------------------------------------------------------------------- quadrature helpers
function gaussLegendre(n) {
  const x = new Float64Array(n), w = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    let z = Math.cos(PI * (i + 0.75) / (n + 0.5));
    let pp = 1;
    for (let it = 0; it < 100; it++) {
      let p1 = 1, p2 = 0;
      for (let j = 1; j <= n; j++) {
        const p3 = p2;
        p2 = p1;
        p1 = ((2 * j - 1) * z * p2 - (j - 1) * p3) / j;
      }
      pp = (n * (z * p1 - p2)) / (z * z - 1);
      const z1 = z;
      z = z1 - p1 / pp;
      if (Math.abs(z - z1) < 1e-15) break;
    }
    x[i] = z;
    w[i] = 2 / ((1 - z * z) * pp * pp);
  }
  return { x, w };
}

export const NR_DEFAULT = 16;
export const NPSI_HALF_DEFAULT = 12;

// Default grids (non-uniform; finer where CT(λc, μ) has curvature: hover/descent and low μ). Exported (copies) for
// resolution studies (scripts/convergence.js); buildRotorTable uses them when opts.lam / opts.mu are not given.
// The axial cruise band λc 0.10–0.60 (propellers and tilted rotors in wing-borne flight) uses 0.01 / 0.0125 spacing
// (audit F10 resolution study, docs/verification/convergence.md): at the former 0.02 / 0.025 the bilinear lookup
// under-predicted the cruise power of all three main designs by 0.16–0.36 % (Richardson estimate from grids ×2 and ×4;
// table − direct CT up to 0.25 %), a design-dependent bias of the order of the 0.25 % ranking target; now ≤ 0.1 %.
// Cost: 95 instead of 72 λc nodes (+32 % table build time, once per rotor geometry); lookup cost unchanged.
export function defaultLamGrid() {
  const g = [];
  for (let v = -0.30; v < -0.21 - 1e-9; v += 0.02) g.push(v);
  for (let v = -0.21; v < 0.10 - 1e-9; v += 0.01) g.push(v);
  for (let v = 0.10; v < 0.40 - 1e-9; v += 0.01) g.push(v);
  for (let v = 0.40; v < 0.60 - 1e-9; v += 0.0125) g.push(v);
  g.push(0.60, 0.65, 0.70, 0.80, 0.90, 1.0, 1.15, 1.3, 1.5, 1.75, 2.0, 2.5, 3.0);
  return Float64Array.from(g.map((v) => Math.round(v * 1e6) / 1e6));
}
export function defaultMuGrid() {
  return Float64Array.from([0, 0.015, 0.03, 0.045, 0.06, 0.075, 0.09, 0.105, 0.12, 0.15, 0.175, 0.20, 0.25, 0.30,
    0.35, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90]);
}

// ----------------------------------------------------------------------------------------- blade model
const BLADE_KEYS = ['chordRatio75', 'taper', 'cla', 'alpha0', 'cd0', 'cd2', 'clCdMin', 'clmax', 'cd90', 'stallM',
  'pitchOffset', 'tipLoss'];
/**
 * Effective blade geometry. Precedence: rotor.blade.* > rotor.prop.* > rotor.* (the vehicle presets keep
 * style / chordRatio75 / taper on the prop record) > calibrated defaults of the style ('apcE' if none given).
 */
function resolveGeometry(geom) {
  const D = geom.D ?? 2 * geom.R;
  const R = geom.R ?? D / 2;
  const pitch = geom.pitch ?? 0.5 * D;
  const Nb = geom.blades ?? 2;
  const pr = geom.prop && typeof geom.prop === 'object' ? geom.prop : null;
  const style = geom.blade?.style ?? pr?.style ?? geom.style ?? 'apcE';
  const blade = { ...defaultBladeGeometry(D, pitch, Nb, style) };
  for (const src of [geom, pr, geom.blade]) {
    if (!src) continue;
    for (const k of BLADE_KEYS) if (src[k] !== undefined) blade[k] = src[k];
  }
  return { D: 2 * R, R, pitch, Nb, blade };
}

/**
 * Sigmoid centre (α − α0) such that the peak of the blended Cl(α) curve equals clmax (bisection).
 * Blend: Cl = (1−σ)·Clα(α−α0) + σ·cd90 sinα cosα (Beard & McLain 2012 with sharpness M).
 */
function stallCentre(cla, clmax, M, a0, cd90) {
  const peak = (as) => {
    let best = -Infinity;
    for (let ae = 0; ae < as + 0.6; ae += 0.002) {
      const e1 = Math.exp(Math.min(50, -M * (ae - as))), e2 = Math.exp(Math.min(50, M * (ae + as)));
      const sig = (1 + e1 + e2) / ((1 + e1) * (1 + e2));
      const al = ae + a0;
      const cl = (1 - sig) * cla * ae + sig * cd90 * Math.sin(al) * Math.cos(al);
      if (cl > best) best = cl;
    }
    return best;
  };
  let lo = clmax / cla, hi = clmax / cla + 1.0;
  for (let it = 0; it < 40; it++) {
    const mid = 0.5 * (lo + hi);
    if (peak(mid) > clmax) hi = mid; else lo = mid;
  }
  return 0.5 * (lo + hi);
}

function makeSection(bl) {
  const cla = bl.cla, a0 = bl.alpha0, cd0 = bl.cd0, cd2 = bl.cd2, clm = bl.clCdMin ?? 0.3;
  const cd90 = bl.cd90 ?? 1.6, M = bl.stallM ?? STALL_M_DEFAULT;
  const as = stallCentre(cla, bl.clmax, M, a0, cd90);
  const out = new Float64Array(2);
  function sect(alpha) {
    const ae = alpha - a0;
    let z1 = -M * (ae - as); z1 = z1 > 50 ? 50 : z1 < -50 ? -50 : z1;
    let z2 = M * (ae + as); z2 = z2 > 50 ? 50 : z2 < -50 ? -50 : z2;
    const e1 = Math.exp(z1), e2 = Math.exp(z2);
    const sig = (1 + e1 + e2) / ((1 + e1) * (1 + e2));
    const clA = cla * ae;
    const dcl = clA - clm;
    const cdA = cd0 + cd2 * dcl * dcl;
    const s = Math.sin(alpha), c = Math.cos(alpha);
    const cn = cd90 * s;
    out[0] = (1 - sig) * clA + sig * cn * c;
    out[1] = (1 - sig) * cdA + sig * (cd0 + cn * s);
    return out;
  }
  sect.stallCentre = as;
  return sect;
}

function makeBladeModel(g, nr, npsiHalf) {
  const { R, pitch, Nb, blade } = g;
  const gl = gaussLegendre(nr);
  const xs = new Float64Array(nr), wx = new Float64Array(nr), cs = new Float64Array(nr), th = new Float64Array(nr);
  for (let j = 0; j < nr; j++) {
    const u = 0.5 * (gl.x[j] + 1); // (0,1)
    const x = X_HUB + (1 - X_HUB) * u;
    xs[j] = x;
    wx[j] = 0.5 * gl.w[j] * (1 - X_HUB);
    cs[j] = blade.chordRatio75 * chordShape(x, blade.taper);
    th[j] = Math.atan(pitch / (TWO_PI * x * R)) + (blade.pitchOffset || 0);
  }
  const sinPsi = new Float64Array(npsiHalf);
  for (let k = 0; k < npsiHalf; k++) sinPsi[k] = Math.sin(-PI / 2 + ((k + 0.5) * PI) / npsiHalf);
  // solidity σ = Nb ∫ĉ dx / π (over the bladed annulus)
  let cint = 0;
  for (let j = 0; j < nr; j++) cint += cs[j] * wx[j];
  return { R, Nb, xs, wx, cs, th, nr, npsi: npsiHalf, sinPsi, sect: makeSection(blade), sigma: (Nb * cint) / PI,
    tipLoss: blade.tipLoss !== false, alpha0: blade.alpha0 };
}

/**
 * Drag area (m²) of the folded blades of a stopped folding prop (two blades lying streamwise against the spinner):
 * Nb·2S_b·C_f·FF·K_i with S_b = R²∫ĉ dx, C_f = 0.074 Re^−0.2 at Re = 20 m/s·c75/ν (see header).
 */
export function foldedBladeCdA(G, blade) {
  let cint = 0;
  for (let j = 0; j < G.nr; j++) cint += G.cs[j] * G.wx[j];
  const Sb = cint * G.R * G.R;
  const Re = Math.max(1e4, (FOLD_RE_SPEED * blade.chordRatio75 * G.R) / RE_NU);
  const Cf = 0.074 * Math.pow(Re, -0.2);
  return G.Nb * 2 * Sb * Cf * FOLD_FF * FOLD_KINT;
}

const _be = new Float64Array(4);
const _an = new Float64Array(4);
/** Prandtl tip-loss factor (Glauert local-angle form) at station x for total inflow ratio λ. */
function tipLoss(halfNb, x, lam) {
  const alam = Math.abs(lam);
  if (alam < 1e-12) return 1;
  const f = (halfNb * (1 - x) * Math.sqrt(x * x + lam * lam)) / (x * alam);
  return f < 40 ? (2 / PI) * Math.acos(Math.exp(-f)) : 1;
}
/**
 * Azimuth-averaged blade-element loading of annulus j at inflow ratio λ and advance ratio μ.
 * Writes _an = [dCT/dx, dCQ/dx, dCH/dx, dCMroll/dx].
 */
function annulusLoads(G, j, lam, mu) {
  const x = G.xs[j], t = G.th[j], sect = G.sect;
  const np = mu > 0 ? G.npsi : 1;
  const sp = G.sinPsi;
  let tj = 0, qj = 0, hj = 0, mj = 0;
  for (let k = 0; k < np; k++) {
    const s = np === 1 ? 0 : sp[k];
    const uT = x + mu * s;
    const U2 = uT * uT + lam * lam;
    if (U2 < 1e-24) continue;
    const U = Math.sqrt(U2);
    let a = t - Math.atan2(lam, uT);
    if (a > PI) a -= TWO_PI; else if (a < -PI) a += TWO_PI;
    const sc = sect(a);
    const cl = sc[0], cd = sc[1];
    const cph = uT / U, sph = lam / U;
    const dT = U2 * (cl * cph - cd * sph);
    const dP = U2 * (cl * sph + cd * cph);
    tj += dT; qj += dP; hj += dP * s; mj += dT * s;
  }
  const k = (G.Nb * G.cs[j]) / (TWO_PI * np);
  _an[0] = tj * k; _an[1] = qj * k * x; _an[2] = hj * k; _an[3] = mj * k * x;
  return _an;
}

// ----------------------------------------------------------------------------------------- inflow model
const VRS_K = [1.15, -1.125, -1.372, -1.718, -0.655];
function vrsPoly(x) {
  return (VRS_K[0] + x * (VRS_K[1] + x * (VRS_K[2] + x * (VRS_K[3] + x * VRS_K[4])))) / VRS_K[0];
}
const VRS_CORR = vrsPoly(-2) - 1; // ≈ 0.0226: makes the curve meet the windmill-brake branch at x = −2
/** Momentum normal-working-state branch vi/vh (exact for climb, x = Vc/vh). */
function momentumNormal(x) {
  return -x / 2 + Math.sqrt((x * x) / 4 + 1);
}
/**
 * Axial-flight induced velocity ratio vi/vh as a function of x = Vc/vh (all x): momentum theory in climb,
 * Leishman's empirical vortex-ring curve in descent (normalised, C¹ at x = 0), windmill-brake for x < −2.
 */
export function axialInducedRatio(x) {
  if (x >= 0) return momentumNormal(x);
  if (x <= -2) return -x / 2 - Math.sqrt(Math.max(0, (x * x) / 4 - 1));
  const x2 = x / 2;
  const emp = vrsPoly(x) - VRS_CORR * x2 * x2 * x2 * x2;
  if (x >= -0.6) {
    const s = smoothstep(0, -0.6, x);
    return momentumNormal(x) + s * (emp - momentumNormal(x));
  }
  return emp;
}

/**
 * Unique root E ≥ 0 of  E·√(m² + (xe + E)²) = 1  (normalised Glauert equation). Unique whenever
 * xe ≥ 0, or m > 1/√2, or xe ≥ −1.45 (the minimum of the effective axial ratio below), which covers every
 * call made by inducedInflow.
 */
function glauertE(xe, m) {
  if (xe >= 0) {
    // convex & increasing in E ⇒ Newton from an upper bound converges monotonically
    let E = m > 1 ? 1 / m : 1;
    for (let it = 0; it < 40; it++) {
      const y = xe + E, s = Math.sqrt(m * m + y * y);
      const d = (E * s - 1) / (s + (E * y) / s);
      E -= d;
      if (Math.abs(d) < 1e-14) break;
    }
    return E;
  }
  // safeguarded Newton on the bracket [0, hi]
  let lo = 0, hi = 1 - xe;
  if (m > 0) hi = Math.min(hi, 1 / m);
  let E = 0.5 * (lo + hi);
  for (let it = 0; it < 80; it++) {
    const y = xe + E, s = Math.sqrt(m * m + y * y);
    const f = E * s - 1;
    if (f > 0) hi = E; else lo = E;
    const df = s + (E * y) / s;
    let En = df > 1e-12 ? E - f / df : NaN;
    if (!(En > lo && En < hi)) En = 0.5 * (lo + hi);
    if (Math.abs(En - E) < 1e-15 || hi - lo < 1e-15) return En;
    E = En;
  }
  return E;
}

/**
 * Effective axial inflow ratio that makes Glauert's equation reproduce the empirical axial curve e(x):
 * with m = 0, E(E + x_eff) = 1 ⇔ x_eff = 1/e − e (= x in climb). Continuous and C¹ at x = 0, equals 0 at
 * x = −2 (windmill-brake junction), minimum ≈ −1.44 near x = −1.45.
 */
function axialEffective(x) {
  if (x >= 0) return x;
  const e = axialInducedRatio(x);
  return 1 / e - e;
}

/**
 * Induced inflow ratio λi (uniform/annulus momentum, Glauert form) for given λc, μ and thrust coefficient CT
 * (rotor convention, CT = T/(ρA(ΩR)²)):
 *   CT > 0:  λi = λh·E,  λh = √(CT/2),  E·√(m² + (x_eff + E)²) = 1,  x = λc/λh, m = μ/λh,
 *            x_eff = x (climb) or x + w(m)(1/e(x) − e(x) − x) (descent), w = 1 − smoothstep(0.75, 1.5, m)
 *            ⇒ exact Glauert for climb / forward flight, Leishman's empirical VRS curve in axial descent.
 *   CT ≤ 0:  λi = CT / (2√(μ² + λc² + |CT|/2))  (smooth windmill/turbine-state approximation).
 */
export function inducedInflow(lamC, mu, CT) {
  if (!(CT > 1e-12)) {
    return CT / (2 * Math.sqrt(mu * mu + lamC * lamC + 0.5 * Math.abs(CT) + 1e-30));
  }
  const lh = Math.sqrt(0.5 * CT);
  const x = lamC / lh, m = mu / lh;
  let xe = x;
  if (x < 0) {
    const w = 1 - smoothstep(0.75, 1.5, m);
    if (w > 0) xe = x + w * (axialEffective(x) - x);
  }
  return lh * glauertE(xe, m);
}

/**
 * Diagnostics of the last solveIncreasing call (audit F10; no allocation): nEval residual evaluations, res = |residual|
 * at the returned point, bracketed = a sign change was found (Illinois phase reached or the start already met tol),
 * fallback = the damped fixed-point iteration was used (no bracket in [lo, hi]), converged = res < tol, width = final
 * bracket width (0 when no bracket).
 */
const _sd = { nEval: 0, res: 0, bracketed: false, fallback: false, converged: false, width: 0 };
function solveDone(x, f, tol, nEval, bracketed, fallback, width) {
  const r = Math.abs(f);
  _sd.nEval = nEval; _sd.res = r; _sd.bracketed = bracketed; _sd.fallback = fallback; _sd.converged = r < tol; _sd.width = width;
  return x;
}

/**
 * Robust root of an (essentially) increasing scalar residual: secant with expansion until bracketed, then
 * Illinois. slope0 is the expected derivative (for the first step). Writes _sd (diagnostics; the returned root is
 * unchanged by them).
 */
function solveIncreasing(res, x0, slope0, tol, lo = -2, hi = 2) {
  let f0 = res(x0), nEval = 1;
  if (Math.abs(f0) < tol) return solveDone(x0, f0, tol, nEval, true, false, 0);
  let x1 = x0 - f0 / slope0;
  if (Math.abs(x1 - x0) < 1e-8) x1 = x0 + (f0 > 0 ? -1e-8 : 1e-8);
  x1 = clamp(x1, lo, hi);
  let f1 = res(x1); nEval++;
  let it = 0;
  while (f0 * f1 > 0 && it < 60) {
    if (Math.abs(f1) < tol) return solveDone(x1, f1, tol, nEval, true, false, 0);
    const dir = x1 - x0;
    let xn = f1 !== f0 ? x1 - (f1 * dir) / (f1 - f0) : x1 + dir;
    if (!Number.isFinite(xn) || (xn - x1) * -Math.sign(f1) <= 0) xn = x1 - Math.sign(f1) * Math.max(Math.abs(dir) * 2, 1e-6);
    x0 = x1; f0 = f1;
    x1 = clamp(xn, lo, hi);
    f1 = res(x1); nEval++;
    it++;
    if (x1 === x0) break;
  }
  if (Math.abs(f1) < tol) return solveDone(x1, f1, tol, nEval, true, false, 0);
  if (f0 * f1 > 0) {
    // not bracketed (non-physical input): damped fixed point on x = x − res(x)/slope0; the diagnostics report the
    // residual at the returned point (one extra evaluation) instead of returning a silent iterate
    let x = x1;
    for (let k = 0; k < 300; k++) x = clamp(x - (0.5 * res(x)) / slope0, lo, hi);
    return solveDone(x, res(x), tol, nEval + 301, false, true, 0);
  }
  let a = x0, fa = f0, b = x1, fb = f1, side = 0, c = b, fc = f1;
  for (let k = 0; k < 80; k++) {
    c = (a * fb - b * fa) / (fb - fa);
    fc = res(c); nEval++;
    if (Math.abs(fc) < tol || Math.abs(b - a) < 1e-14) break;
    if (fc * fb > 0) { b = c; fb = fc; if (side === -1) fa *= 0.5; side = -1; }
    else { a = c; fa = fc; if (side === 1) fb *= 0.5; side = 1; }
  }
  return solveDone(c, fc, tol, nEval, true, false, Math.abs(b - a));
}

/** Annulus inflow tolerance of the BEMT solve (absolute, on λi; the residual is λi − λi,momentum(dCT/dx)). */
export const BEMT_TOL = 1e-11;
/**
 * Diagnostics of the last solvePoint (F10): maxRes = largest annulus |residual| at the returned inflow, nMiss annuli with
 * |residual| ≥ BEMT_TOL, nUnbracketed annuli without a sign change in [−2, 2] (damped fixed-point fallback), nFallbackFail
 * of those whose fallback missed the tolerance, nEval total residual evaluations, maxEval of one annulus; stallFrac /
 * revFrac = blade-area fractions (chord-weighted over x and ψ) with the section beyond the stall-blend centre
 * (|α − α0| > α_s, i.e. σ > ½) / in reverse flow (u_T = x + μ sinψ < 0) at the solution.
 */
const _pd = { maxRes: 0, nMiss: 0, nUnbracketed: 0, nFallbackFail: 0, nEval: 0, maxEval: 0, stallFrac: 0, revFrac: 0 };

/** Stalled / reversed blade-area fractions of annulus j at inflow λ (accumulated into _pd by solvePoint). */
function annulusFlags(G, j, lam, mu) {
  const x = G.xs[j], t = G.th[j], as = G.sect.stallCentre, a0 = G.alpha0;
  const np = mu > 0 ? G.npsi : 1, sp = G.sinPsi;
  let st = 0, rv = 0;
  for (let k = 0; k < np; k++) {
    const uT = x + mu * (np === 1 ? 0 : sp[k]);
    if (uT < 0) rv++;
    let a = t - Math.atan2(lam, uT);
    if (a > PI) a -= TWO_PI; else if (a < -PI) a += TWO_PI;
    if (Math.abs(a - a0) > as) st++;
  }
  return [st / np, rv / np];
}

/**
 * Annular BEMT solution at (λc, μ). Each annulus satisfies the Glauert momentum balance with Prandtl tip loss
 *     dCT/dx = 4 F x λi √(μ² + λ²)   ⇔  λi = inducedInflow(λc, μ, (dCT/dx)/(2 F x))
 * (the vortex-ring correction is therefore applied with the local loading). lamI (Float64Array(nr)) holds the
 * warm start and receives the solution. Totals go to _be = [CT, CQ, CH, CMroll]. Returns the equivalent
 * uniform (momentum) induced inflow λi = inducedInflow(λc, μ, CT) used for vi and the wake.
 */
function solvePoint(G, lamC, mu, lamI) {
  const halfNb = 0.5 * G.Nb;
  let CT = 0, CQ = 0, CH = 0, CM = 0;
  let maxRes = 0, nMiss = 0, nUnb = 0, nFF = 0, nEval = 0, maxEval = 0, sA = 0, sS = 0, sR = 0;
  for (let j = 0; j < G.nr; j++) {
    const x = G.xs[j];
    const res = (li) => {
      const lam = lamC + li;
      const dct = annulusLoads(G, j, lam, mu)[0];
      const F = G.tipLoss ? Math.max(tipLoss(halfNb, x, lam), 1e-3) : 1;
      return li - inducedInflow(lamC, mu, dct / (2 * F * x));
    };
    const li = solveIncreasing(res, lamI[j], 1.5, BEMT_TOL);
    if (_sd.res > maxRes) maxRes = _sd.res;
    if (!_sd.converged) nMiss++;
    if (_sd.fallback) { nUnb++; if (!_sd.converged) nFF++; }
    nEval += _sd.nEval; if (_sd.nEval > maxEval) maxEval = _sd.nEval;
    lamI[j] = li;
    const L = annulusLoads(G, j, lamC + li, mu);
    const w = G.wx[j];
    CT += w * L[0]; CQ += w * L[1]; CH += w * L[2]; CM += w * L[3];
    const fl = annulusFlags(G, j, lamC + li, mu), wa = w * G.cs[j];
    sA += wa; sS += wa * fl[0]; sR += wa * fl[1];
  }
  _be[0] = CT; _be[1] = CQ; _be[2] = CH; _be[3] = CM;
  _pd.maxRes = maxRes; _pd.nMiss = nMiss; _pd.nUnbracketed = nUnb; _pd.nFallbackFail = nFF; _pd.nEval = nEval; _pd.maxEval = maxEval;
  _pd.stallFrac = sA > 0 ? sS / sA : 0; _pd.revFrac = sA > 0 ? sR / sA : 0;
  return inducedInflow(lamC, mu, CT);
}

// ----------------------------------------------------------------------------------------- table build
const TABLE_CACHE = new Map();

function geometryKey(g, opts) {
  const b = g.blade;
  const f = (v) => (typeof v === 'number' ? +v.toPrecision(10) : v);
  return JSON.stringify([
    f(g.R), f(g.pitch), g.Nb, f(b.chordRatio75), f(b.taper), f(b.cla), f(b.alpha0), f(b.cd0), f(b.cd2),
    f(b.clCdMin ?? 0.3), f(b.clmax), f(b.cd90 ?? 1.6), f(b.stallM ?? STALL_M_DEFAULT), b.tipLoss !== false, f(b.pitchOffset || 0),
    opts.nr ?? NR_DEFAULT, opts.npsi ?? NPSI_HALF_DEFAULT,
    opts.lam ? Array.from(opts.lam).map(f) : 'L', opts.mu ? Array.from(opts.mu).map(f) : 'M',
  ]);
}

/**
 * Build (or fetch from cache) the non-dimensional performance table of a rotor.
 * rotorGeom: { D | R, pitch, blades, blade? } (a full Rotor works). opts: { lam, mu, nr, npsi, cache }.
 */
export function buildRotorTable(rotorGeom, opts = {}) {
  const g = resolveGeometry(rotorGeom);
  const key = geometryKey(g, opts);
  if (opts.cache !== false && TABLE_CACHE.has(key)) return TABLE_CACHE.get(key);
  const t0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
  const G = makeBladeModel(g, opts.nr ?? NR_DEFAULT, opts.npsi ?? NPSI_HALF_DEFAULT);
  const lam = opts.lam ? Float64Array.from(opts.lam) : defaultLamGrid();
  const mu = opts.mu ? Float64Array.from(opts.mu) : defaultMuGrid();
  const nL = lam.length, nM = mu.length, N = nL * nM;
  const CT = new Float64Array(N), CQ = new Float64Array(N), CH = new Float64Array(N);
  const LI = new Float64Array(N), CM = new Float64Array(N);
  // F10 solver diagnostics per node: RES = largest annulus |residual|, FLAG bit 1 = an annulus missed BEMT_TOL, bit 2 = an
  // annulus had no bracket (fixed-point fallback); STALL / REV = stalled / reverse-flow blade-area fractions
  const RES = new Float64Array(N), FLAG = new Uint8Array(N), STALL = new Float64Array(N), REV = new Float64Array(N);
  let dNodesMiss = 0, dNodesUnb = 0, dAnnMiss = 0, dAnnUnb = 0, dAnnFF = 0, dEval = 0, dMaxEval = 0, dMaxRes = 0;
  const dWorst = [];
  // Sweep each μ column outward from hover (λc = 0), warm-starting every annulus from the neighbouring
  // λc point (first column) or from the previous μ column at the same λc.
  const nr = G.nr;
  const iL0 = lam.findIndex((v) => Math.abs(v) < 1e-12);
  const start = iL0 >= 0 ? iL0 : 0;
  const order = [];
  for (let i = start; i < nL; i++) order.push(i);
  for (let i = start - 1; i >= 0; i--) order.push(i);
  let prev = null; // Float64Array(nL*nr) of the previous μ column
  for (let jm = 0; jm < nM; jm++) {
    const m = mu[jm];
    const cur = new Float64Array(nL * nr);
    const li = new Float64Array(nr);
    for (let n = 0; n < order.length; n++) {
      const i = order[n];
      if (prev) li.set(prev.subarray(i * nr, i * nr + nr));
      else if (n === 0) li.fill(0.06);
      else if (i === start - 1) li.set(cur.subarray(start * nr, start * nr + nr));
      // else: keep the previous (neighbouring λc) solution in li
      const liEq = solvePoint(G, lam[i], m, li);
      const idx = i * nM + jm;
      CT[idx] = _be[0]; CQ[idx] = _be[1]; CH[idx] = _be[2]; CM[idx] = _be[3]; LI[idx] = liEq;
      RES[idx] = _pd.maxRes; STALL[idx] = _pd.stallFrac; REV[idx] = _pd.revFrac;
      FLAG[idx] = (_pd.nMiss > 0 ? 1 : 0) | (_pd.nUnbracketed > 0 ? 2 : 0);
      if (_pd.nMiss > 0) { dNodesMiss++; dWorst.push({ lam: lam[i], mu: m, res: _pd.maxRes, annuli: _pd.nMiss, unbracketed: _pd.nUnbracketed }); }
      if (_pd.nUnbracketed > 0) dNodesUnb++;
      dAnnMiss += _pd.nMiss; dAnnUnb += _pd.nUnbracketed; dAnnFF += _pd.nFallbackFail; dEval += _pd.nEval;
      if (_pd.maxEval > dMaxEval) dMaxEval = _pd.maxEval;
      if (_pd.maxRes > dMaxRes) dMaxRes = _pd.maxRes;
      cur.set(li, i * nr);
    }
    prev = cur;
  }
  // stopped-blade coefficients (Ω = 0), per ½ρV² and disk area A (Q additionally per R)
  const sect = G.sect;
  let kAxPos = 0, kAxNeg = 0, kQPos = 0, kQNeg = 0, kIp = 0, kTip = 0;
  for (let j = 0; j < G.nr; j++) {
    const x = G.xs[j], w = G.wx[j] * G.cs[j], t = G.th[j];
    // axial flow from the front (φ = +90°): dT ∝ −Cd, dQ ∝ +Cl·x ; from behind (φ = −90°): dT ∝ +Cd, dQ ∝ −Cl·x
    let s = sect(wrap(t - PI / 2)); kAxPos += w * s[1]; kQPos += w * s[0] * x;
    s = sect(wrap(t + PI / 2)); kAxNeg += w * s[1]; kQNeg += -w * s[0] * x;
    // edgewise (u_P = 0): forward-flow half (α = θ) and reverse-flow half (α = θ − π)
    const sf = sect(t), cdF = sf[1], clF = sf[0];
    const sr = sect(wrap(t - PI)), cdR = sr[1], clR = sr[0];
    kIp += w * 0.5 * (cdF + cdR);
    kTip += w * 0.5 * (clF - clR);
  }
  const kb = G.Nb / PI; // Nb R² ∫ĉ(..)dx / (πR²)
  const stopped = {
    kAxPos: kb * kAxPos, kAxNeg: kb * kAxNeg, kQPos: kb * kQPos, kQNeg: kb * kQNeg,
    kIp: kb * kIp * (4 / (3 * PI)), kTip: kb * kTip * 0.5,
    foldedCdA: foldedBladeCdA(G, g.blade),
  };
  // hover / zero-thrust reference values
  const i0 = iL0 >= 0 ? iL0 : 0;
  const CT0 = CT[i0 * nM], CQ0 = CQ[i0 * nM];
  let lamZero = lam[nL - 1];
  for (let i = i0; i < nL - 1; i++) {
    const a = CT[i * nM], b = CT[(i + 1) * nM];
    if (a > 0 && b <= 0) { lamZero = lam[i] + ((lam[i + 1] - lam[i]) * a) / (a - b); break; }
  }
  const t1 = typeof performance !== 'undefined' ? performance.now() : Date.now();
  dWorst.sort((a, b) => b.res - a.res);
  const diagnostics = {
    tol: BEMT_TOL, nodes: N, annuli: N * nr, maxResidual: dMaxRes,
    nodesMissTol: dNodesMiss, nodesUnbracketed: dNodesUnb,
    annuliMissTol: dAnnMiss, annuliUnbracketed: dAnnUnb, annuliFallbackFailed: dAnnFF,
    meanEvalPerAnnulus: dEval / (N * nr), maxEvalPerAnnulus: dMaxEval,
    worst: dWorst.slice(0, 10),
  };
  const table = {
    lam, mu, nLam: nL, nMu: nM, CT, CQ, CH, LI, CM, RES, FLAG, STALL, REV, diagnostics,
    CT0, CQ0, FM0: CT0 > 0 && CQ0 > 0 ? Math.pow(CT0, 1.5) / (Math.SQRT2 * CQ0) : 0,
    lamZero, sigma: G.sigma, stopped, key,
    geometry: { D: g.D, R: g.R, pitch: g.pitch, blades: g.Nb, blade: { ...g.blade } },
    buildMs: t1 - t0,
    // blend limits (table fully used inside, stopped-blade model outside). A grid reaching λc ≥ 2.5 (default) blends
    // over [2/3·λmax, λmax], where the BEMT loads per ½ρV² are already flat (see header); short grids: last 0.10.
    lamLo: lam[0], lamLoFull: lam[0] + 0.05, lamHi: lam[nL - 1],
    lamHiFull: lam[nL - 1] >= 2.5 ? (2 / 3) * lam[nL - 1] : lam[nL - 1] - 0.10,
    muHiFull: mu[nM - 1] - 0.2, muHi: mu[nM - 1],
  };
  if (opts.cache !== false) TABLE_CACHE.set(key, table);
  return table;
}

function wrap(a) {
  a = (a + PI) % TWO_PI;
  if (a < 0) a += TWO_PI;
  return a - PI;
}

/** Clear the module-level table cache (tests / memory). */
export function clearRotorTableCache() {
  TABLE_CACHE.clear();
}

/**
 * Direct (non-tabulated) BEMT evaluation at a given (λc, μ) — reference for table-accuracy tests.
 * Returns { CT, CQ, CH, CM, lamI } in rotor convention.
 */
export function bemtPoint(rotorGeom, lamC, mu, opts = {}) {
  const g = resolveGeometry(rotorGeom);
  const G = makeBladeModel(g, opts.nr ?? NR_DEFAULT, opts.npsi ?? NPSI_HALF_DEFAULT);
  // continuation from hover to the requested point for a robust warm start (opts.steps, default 8; 1 = a direct solve
  // from the uniform warm start opts.warm, default 0.06 — used to check root uniqueness from several initial guesses)
  const li = new Float64Array(G.nr).fill(opts.warm ?? 0.06);
  const steps = Math.max(1, Math.round(opts.steps ?? 8));
  let liEq = 0;
  for (let k = 1; k <= steps; k++) liEq = solvePoint(G, (lamC * k) / steps, (mu * k) / steps, li);
  return {
    CT: _be[0], CQ: _be[1], CH: _be[2], CM: _be[3], lamI: liEq, lamIRadial: Float64Array.from(li), x: Float64Array.from(G.xs),
    // F10 solver diagnostics of the final solve (see _pd)
    diag: { maxRes: _pd.maxRes, nMiss: _pd.nMiss, nUnbracketed: _pd.nUnbracketed, nFallbackFail: _pd.nFallbackFail, maxEval: _pd.maxEval, stallFrac: _pd.stallFrac, revFrac: _pd.revFrac },
  };
}

// ----------------------------------------------------------------------------------------- table lookup
function locate(grid, n, v) {
  if (v <= grid[0]) return 0;
  if (v >= grid[n - 1]) return n - 2;
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (grid[mid] <= v) lo = mid; else hi = mid;
  }
  return lo;
}

const _lk = new Float64Array(5); // CT, CQ, CH, LI, CM
const _lx = new Float64Array(6);  // last lookup: corner index i00, weights w00 w01 w10 w11, outside-grid (clamped) flag
/** Bilinear table lookup at (λc, μ) clamped to the grid; writes _lk. */
function lookup(tb, lamC, mu) {
  const lam = tb.lam, mug = tb.mu, nL = tb.nLam, nM = tb.nMu;
  const l = lamC < lam[0] ? lam[0] : lamC > lam[nL - 1] ? lam[nL - 1] : lamC;
  const m = mu < 0 ? 0 : mu > mug[nM - 1] ? mug[nM - 1] : mu;
  const i = locate(lam, nL, l), j = locate(mug, nM, m);
  const tl = (l - lam[i]) / (lam[i + 1] - lam[i]);
  const tm = (m - mug[j]) / (mug[j + 1] - mug[j]);
  // Even extension at hover (audit G15): CT, CQ and the induced inflow are even functions of the in-plane advance ratio
  // (∝ μ² at small μ), so in the first cell from μ = 0 they are interpolated in μ²; linear in μ they grew with |μ| (a kink
  // at hover, dT/d|V| ≈ 0.11 N per m/s on the tilt-2p2 lift rotor below the first node). CH and CM are magnitudes of
  // in-plane VECTORS (H-force opposing V_ip, hub moment about û_ip) that are odd in V_ip and vanish at μ = 0: linear in μ
  // they are linear in the velocity vector, which is the smooth physical first-order behaviour, so they stay linear.
  const te = j === 0 && mug[0] === 0 ? tm * tm : tm;
  const i00 = i * nM + j, i01 = i00 + 1, i10 = i00 + nM, i11 = i10 + 1;
  const w00 = (1 - tl) * (1 - te), w01 = (1 - tl) * te, w10 = tl * (1 - te), w11 = tl * te;   // even quantities
  _lx[0] = i00; _lx[1] = w00; _lx[2] = w01; _lx[3] = w10; _lx[4] = w11;
  _lx[5] = lamC < lam[0] || lamC > lam[nL - 1] || mu > mug[nM - 1] ? 1 : 0;
  let a = tb.CT;
  _lk[0] = w00 * a[i00] + w01 * a[i01] + w10 * a[i10] + w11 * a[i11];
  a = tb.CQ;
  _lk[1] = w00 * a[i00] + w01 * a[i01] + w10 * a[i10] + w11 * a[i11];
  a = tb.LI;
  _lk[3] = w00 * a[i00] + w01 * a[i01] + w10 * a[i10] + w11 * a[i11];
  const v00 = (1 - tl) * (1 - tm), v01 = (1 - tl) * tm, v10 = tl * (1 - tm), v11 = tl * tm;   // odd (vector) quantities
  a = tb.CH;
  _lk[2] = v00 * a[i00] + v01 * a[i01] + v10 * a[i10] + v11 * a[i11];
  a = tb.CM;
  _lk[4] = v00 * a[i00] + v01 * a[i01] + v10 * a[i10] + v11 * a[i11];
  return _lk;
}

const _lf = new Float64Array(3);  // stallFrac, revFrac, solver flag of the corner nodes
/** Validity data at the point of the LAST lookup (same bilinear weights): stalled / reversed blade-area fractions and the
 * OR of the corner nodes' solver flags (F10). Tables without these arrays (built elsewhere) give 0. */
function lookupFlags(tb) {
  const i00 = _lx[0], i01 = i00 + 1, i10 = i00 + tb.nMu, i11 = i10 + 1;
  const w00 = _lx[1], w01 = _lx[2], w10 = _lx[3], w11 = _lx[4];
  let a = tb.STALL;
  _lf[0] = a ? w00 * a[i00] + w01 * a[i01] + w10 * a[i10] + w11 * a[i11] : 0;
  a = tb.REV;
  _lf[1] = a ? w00 * a[i00] + w01 * a[i01] + w10 * a[i10] + w11 * a[i11] : 0;
  a = tb.FLAG;
  _lf[2] = a ? a[i00] | a[i01] | a[i10] | a[i11] : 0;
  return _lf;
}

/** Table-validity weight (1 inside the grid, smoothly → 0 at its edges). */
function tableWeight(tb, lamC, mu) {
  let w = 1;
  if (lamC < tb.lamLoFull) w *= smoothstep(tb.lamLo, tb.lamLoFull, lamC);
  if (lamC > tb.lamHiFull) w *= 1 - smoothstep(tb.lamHiFull, tb.lamHi, lamC);
  if (mu > tb.muHiFull) w *= 1 - smoothstep(tb.muHiFull, tb.muHi, mu);
  return w;
}

function ensureTable(rotor) {
  if (!rotor.table) rotor.table = buildRotorTable(rotor);
  return rotor.table;
}

/**
 * Cheeseman–Bennett ground-effect inflow ratio ρ_g = Δv/vi (see header): (R/4z)² with z ≥ GE_ZMIN_R·R, faded to 0
 * over z/R ∈ [GE_FADE0_R, GE_FADE1_R], times the wake-skew factor vi²/(vi² + V_ip²) = λi²/(λi² + μ²).
 * @param zOverR hub-to-ground distance along the rotor axis in radii (non-finite/≥ GE_FADE1_R ⇒ 0)
 */
export function groundEffectRatio(zOverR, lamI, mu) {
  if (!(zOverR < GE_FADE1_R)) return 0;
  const z = zOverR > GE_ZMIN_R ? zOverR : GE_ZMIN_R;
  let r = 1 / (16 * z * z);
  if (z > GE_FADE0_R) r *= 1 - smoothstep(GE_FADE0_R, GE_FADE1_R, z);
  const l2 = lamI * lamI;
  return l2 > 0 ? (r * l2) / (l2 + mu * mu) : 0;
}

// Scalar core shared by rotorAero / omegaForThrust. Writes _core = [T, Q, H, vi, Mroll, lamC, mu, kGE].
// gd: hub-to-ground distance along −a (m); undefined/∞ ⇒ out of ground effect.
// Validity outputs (F10) in _core[8..13]: [8] table weight wt, [9] stalled and [10] reversed blade-area fraction (table, at the
// nominal point, × wt), [11] descent ratio x = λc/λh (λh = √(CT/2); 0 when CT ≤ 0 or no table part), [12] VALID_* bit flags,
// [13] folded-blade engagement.
export const VALID_OFF_TABLE = 1, VALID_VRS = 2, VALID_NEG_THRUST = 4, VALID_SOLVER = 8, VALID_FOLDED = 16;
/** Descent-ratio band flagged as vortex-ring / turbulent-wake state (x = V_c/v_h; with μ/λh < 1.5, see rotorAero). */
export const VRS_BAND = [-2, -0.25];
const A_SOUND_SL = 340.3;   // m/s, ISA sea level (tip-Mach indicator only)
const _core = new Float64Array(15);
function rotorCore(rotor, tb, Omega, Vax, Vip, rho, gd) {
  const R = rotor.R ?? rotor.D / 2;
  const A = PI * R * R;
  const Om = Omega > 0 ? Omega : 0;
  const OR = Om * R;
  const ORs = OR > 1e-9 ? OR : 1e-9;
  let lamC = Vax / ORs, mu = Vip / ORs;
  if (lamC > 1e6) lamC = 1e6; else if (lamC < -1e6) lamC = -1e6;
  if (mu > 1e6) mu = 1e6;
  const wt = OR > 1e-9 ? tableWeight(tb, lamC, mu) : 0;
  let T = 0, Q = 0, H = 0, vi = 0, Mr = 0, kGE = 1;
  let vFlags = wt < 1 ? VALID_OFF_TABLE : 0, vStall = 0, vRev = 0, vX = 0, vFold = 0, vLh = 0;
  if (wt > 0) {
    const c = lookup(tb, lamC, mu);
    let cT = c[0], cQ = c[1], cH = c[2], cL = c[3], cM = c[4];
    {
      // validity at the nominal point (before the ground-effect re-entry)
      if (_lx[5]) vFlags |= VALID_OFF_TABLE;
      const f = lookupFlags(tb);
      vStall = wt * f[0]; vRev = wt * f[1];
      if (f[2]) vFlags |= VALID_SOLVER;
      if (cT > 0) {
        const lh = Math.sqrt(0.5 * cT);
        vX = lamC / lh; vLh = lh;
        if (vX > VRS_BAND[0] && vX < VRS_BAND[1] && mu < 1.5 * lh) vFlags |= VALID_VRS;
      } else vFlags |= VALID_NEG_THRUST;
    }
    if (gd < GE_FADE1_R * R && cT > 0 && cL > 0) {
      const rg = groundEffectRatio(gd / R, cL, mu);
      if (rg > 1e-7) {
        // constant-RPM CB ground effect: find λc' with λc' + λi,tab(λc') = λc + (1 − ρ_g) λi,mom(λc, μ, CT(λc'))
        const k = 1 - rg;
        let x0 = lamC, g0 = rg * cL;
        let x1 = lamC - 2 * rg * cL;   // momentum estimate: dλ_total/dλc = ½ in hover
        let cc = lookup(tb, x1, mu);
        let g1 = x1 + cc[3] - lamC - k * inducedInflow(lamC, mu, cc[0]);
        for (let it = 0; it < 4 && Math.abs(g1) > 1e-10 && g1 !== g0; it++) {
          const x2 = x1 - (g1 * (x1 - x0)) / (g1 - g0);
          x0 = x1; g0 = g1; x1 = x2;
          cc = lookup(tb, x1, mu);
          g1 = x1 + cc[3] - lamC - k * inducedInflow(lamC, mu, cc[0]);
        }
        kGE = cc[0] / cT;
        cT = cc[0]; cQ = cc[1]; cH = cc[2]; cM = cc[4];
        cL = k * inducedInflow(lamC, mu, cT);   // induced inflow at the disk, reduced by the image upwash
      }
    }
    const q = rho * A * OR * OR;
    T = wt * cT * q;
    Q = wt * cQ * q * R;
    H = wt * cH * q;
    vi = wt * cL * OR;
    Mr = wt * cM * q * R;
  }
  const st = tb.stopped;
  if (wt < 1) {
    const Vmag = Math.sqrt(Vax * Vax + Vip * Vip);
    const half = 0.5 * rho * A * (1 - wt);
    const qax = Vax * Math.abs(Vax);
    T += -half * qax * (Vax >= 0 ? st.kAxPos : st.kAxNeg) + half * Vip * Vip * st.kTip;
    Q += half * qax * (Vax >= 0 ? st.kQPos : -st.kQNeg) * R;
    H += half * Vmag * Vip * st.kIp;
  }
  // Folding blades (rotor.fold), see header: engagement e = e_ax·e_Ω blends the complete unfolded loads (table
  // and stopped-blade parts — at Ω < FOLD_OMEGA a slowly turning prop in fast axial flow can be on either)
  // with the drag of the folded blades (no torque, no induced flow).
  if (rotor.fold && Vax > 0 && Om < FOLD_OMEGA) {
    const Vmag = Math.sqrt(Vax * Vax + Vip * Vip);
    const eF = smoothstep(0, 0.5, Vax / Vmag) * (1 - smoothstep(0, FOLD_OMEGA, Om));
    if (eF > 0) {
      vFold = eF; vFlags |= VALID_FOLDED;
      const u = 1 - eF;
      T *= u; Q *= u; H *= u; vi *= u; Mr *= u;
      const cda = rotor.foldedCdA > 0 ? rotor.foldedCdA : st.foldedCdA || 0;
      const kf = 0.5 * rho * eF * cda * Vmag;
      T -= kf * Vax;
      H += kf * Vip;
    }
  }
  _core[0] = T; _core[1] = Q; _core[2] = H; _core[3] = vi; _core[4] = Mr; _core[5] = lamC; _core[6] = mu; _core[7] = kGE;
  _core[8] = wt; _core[9] = vStall; _core[10] = vRev; _core[11] = vX; _core[12] = vFlags; _core[13] = vFold; _core[14] = vLh;
  return _core;
}

// ----------------------------------------------------------------------------------------- public API
/**
 * Aerodynamic loads of one rotor.
 * @param rotor   Rotor (SPEC §2.2); its table is built lazily if absent.
 * @param Omega   rotor speed, rad/s (≥ 0; negative treated as 0)
 * @param vRelHub hub velocity relative to the air, body frame (m/s)
 * @param axis    unit thrust axis (body)
 * @param rho     air density (kg/m³)
 * @param groundDist optional hub-to-ground distance along −axis (m) for the ground effect (omit ⇒ none)
 * @param out     optional record to fill and return instead of a new object (same fields; allocation-free use)
 * @returns { T, Q, Hvec, F, vi, lamC, mu, Pmech, wakeDir, Mhub, H, Vax, kGE, + validity fields below }
 *   T thrust along axis (N), Q aerodynamic torque absorbed (N m, ≥0 when absorbing power),
 *   Hvec in-plane force (opposes Vip), F = T·a + Hvec, vi induced velocity (m/s, along −a),
 *   wakeDir unit wake convection direction, Mhub hub moment of the rigid rotor (body, N m; −s·M_roll·û_ip),
 *   Vax axial hub velocity relative to the air (m/s, = vRelHub·a; for the wake contraction in rotorWashVelocity),
 *   kGE ground-effect thrust ratio T_IGE/T_OGE at this Ω (1 out of ground effect).
 * Validity / exposure fields (audit F10; for mission exposure logging — the loads above are unchanged by them):
 *   tableWeight  weight of the BEMT table (1 = inside its grid; < 1 = blended toward the stopped-blade strip model at the
 *                grid edges or Ω → 0; 0 = stopped-blade model only)
 *   offTable     true when λc or μ lies outside the table grid (clamped lookup) or tableWeight < 1
 *   vrs          true in the vortex-ring / turbulent-wake band: CT > 0, descent ratio x = λc/λh (= V_c/v_h, λh = √(CT/2))
 *                inside VRS_BAND = (−2, −0.25) and μ/λh < 1.5 — where inducedInflow uses the empirical (Leishman) curve
 *                instead of momentum theory (low confidence; onset ≈ −0.25 … −0.3 in the literature)
 *   vrsRatio     x itself (0 when CT ≤ 0 or no table part)
 *   negThrust    table CT ≤ 0 (windmill / turbine branch: smooth momentum approximation, limited validity)
 *   solverFlag   a corner node of the bilinear cell had an annulus that missed BEMT_TOL or needed the fixed-point fallback
 *   stallFrac    blade-area fraction beyond the stall-blend centre (|α − α0| > α_s) at this (λc, μ), × tableWeight
 *   revFrac      blade-area fraction in reverse flow (x + μ sinψ < 0), × tableWeight
 *   foldFrac     folded-blade engagement (0 unless rotor.fold)
 *   tipMach      ΩR / 340.3 m/s (ISA sea-level speed of sound; indicator — compressibility is not modelled)
 *   validFlags   bit set of VALID_OFF_TABLE | VALID_VRS | VALID_NEG_THRUST | VALID_SOLVER | VALID_FOLDED
 */
export function rotorAero(rotor, Omega, vRelHub, axis, rho, groundDist, out) {
  const tb = ensureTable(rotor);
  const ax = axis[0], ay = axis[1], az = axis[2];
  const Vax = vRelHub[0] * ax + vRelHub[1] * ay + vRelHub[2] * az;
  const px = vRelHub[0] - Vax * ax, py = vRelHub[1] - Vax * ay, pz = vRelHub[2] - Vax * az;
  const Vip = Math.sqrt(px * px + py * py + pz * pz);
  const c = rotorCore(rotor, tb, Omega, Vax, Vip, rho, groundDist);
  const T = c[0], Q = c[1], H = c[2], vi = c[3], Mr = c[4], kGE = c[7];
  const vFlags = c[12];
  let hx = 0, hy = 0, hz = 0, mx = 0, my = 0, mz = 0;
  if (Vip > 1e-9) {
    const ux = px / Vip, uy = py / Vip, uz = pz / Vip;
    hx = -H * ux; hy = -H * uy; hz = -H * uz;
    const sMr = -(rotor.spin ?? 1) * Mr;
    mx = sMr * ux; my = sMr * uy; mz = sMr * uz;
  }
  // wake convects with the air relative to the hub plus the induced velocity
  let wx = -vRelHub[0] - vi * ax, wy = -vRelHub[1] - vi * ay, wz = -vRelHub[2] - vi * az;
  const wn = Math.sqrt(wx * wx + wy * wy + wz * wz);
  if (wn > 1e-9) { wx /= wn; wy /= wn; wz /= wn; } else { wx = -ax; wy = -ay; wz = -az; }
  const Om = Omega > 0 ? Omega : 0;
  if (out) {
    // optional record to fill (allocation-free use; its arrays are overwritten by the next call with the same record)
    out.T = T; out.Q = Q; out.H = H;
    const hv = out.Hvec || (out.Hvec = [0, 0, 0]), fv = out.F || (out.F = [0, 0, 0]);
    const wv = out.wakeDir || (out.wakeDir = [0, 0, 0]), mv = out.Mhub || (out.Mhub = [0, 0, 0]);
    hv[0] = hx; hv[1] = hy; hv[2] = hz;
    fv[0] = T * ax + hx; fv[1] = T * ay + hy; fv[2] = T * az + hz;
    out.vi = vi; out.lamC = c[5]; out.mu = c[6]; out.Pmech = Q * Om;
    wv[0] = wx; wv[1] = wy; wv[2] = wz; mv[0] = mx; mv[1] = my; mv[2] = mz;
    out.Vax = Vax; out.kGE = kGE;
    out.tableWeight = c[8]; out.offTable = (vFlags & VALID_OFF_TABLE) !== 0; out.vrs = (vFlags & VALID_VRS) !== 0; out.vrsRatio = c[11]; out.lamH = c[14];
    out.negThrust = (vFlags & VALID_NEG_THRUST) !== 0; out.solverFlag = (vFlags & VALID_SOLVER) !== 0;
    out.stallFrac = c[9]; out.revFrac = c[10]; out.foldFrac = c[13]; out.tipMach = (Om * (rotor.R ?? rotor.D / 2)) / A_SOUND_SL; out.validFlags = vFlags;
    return out;
  }
  return {
    T, Q, H,
    Hvec: [hx, hy, hz],
    F: [T * ax + hx, T * ay + hy, T * az + hz],
    vi, lamC: c[5], mu: c[6],
    Pmech: Q * Om,
    wakeDir: [wx, wy, wz],
    Mhub: [mx, my, mz],
    Vax,
    kGE,
    // validity / exposure (F10; see the rotorAero doc): plain numbers and booleans, no allocation
    tableWeight: c[8], offTable: (vFlags & VALID_OFF_TABLE) !== 0, vrs: (vFlags & VALID_VRS) !== 0, vrsRatio: c[11], lamH: c[14],
    negThrust: (vFlags & VALID_NEG_THRUST) !== 0, solverFlag: (vFlags & VALID_SOLVER) !== 0,
    stallFrac: c[9], revFrac: c[10], foldFrac: c[13], tipMach: (Om * (rotor.R ?? rotor.D / 2)) / A_SOUND_SL, validFlags: vFlags,
  };
}

/** Thrust only (no allocation). */
function thrustOnly(rotor, tb, Om, Vax, Vip, rho) {
  return rotorCore(rotor, tb, Om, Vax, Vip, rho)[0];
}

/**
 * Rotor speed giving thrust T at the given inflow (inverse of rotorAero.T), clamped to [0, OmegaMax].
 * Safeguarded secant on a bracket, initial guess from a linear CT(λc) model. Returns 0 for T ≤ 0.
 */
export function omegaForThrust(rotor, T, vRelHub, axis, rho, OmegaMax) {
  if (!(T > 0)) return 0;
  const tb = ensureTable(rotor);
  const R = rotor.R ?? rotor.D / 2;
  const A = PI * R * R;
  const Vax = vRelHub[0] * axis[0] + vRelHub[1] * axis[1] + vRelHub[2] * axis[2];
  const px = vRelHub[0] - Vax * axis[0], py = vRelHub[1] - Vax * axis[1], pz = vRelHub[2] - Vax * axis[2];
  const Vip = Math.sqrt(px * px + py * py + pz * pz);
  const Omax = OmegaMax > 0 && Number.isFinite(OmegaMax) ? OmegaMax : 1e5 / R;
  const fhi = thrustOnly(rotor, tb, Omax, Vax, Vip, rho) - T;
  if (fhi <= 0) return Omax;
  const flo = thrustOnly(rotor, tb, 0, Vax, Vip, rho) - T;
  if (flo >= 0) return 0;
  // initial guess: CT ≈ CT0 (1 − λc/λz)  ⇒ quadratic in ΩR
  const CT0 = tb.CT0 > 1e-6 ? tb.CT0 : 0.01;
  const lz = tb.lamZero > 1e-3 ? tb.lamZero : 0.2;
  const b = Vax / lz;
  const disc = b * b + (4 * T) / (rho * A * CT0);
  let x0 = clamp((0.5 * (b + Math.sqrt(Math.max(disc, 0)))) / R, 1e-6 * Omax, Omax);
  let lo = 0, fl = flo, hi = Omax, fh = fhi;
  let f0 = thrustOnly(rotor, tb, x0, Vax, Vip, rho) - T;
  // the guess is EXACT at zero inflow (CT = CT0: static hover, Vax = Vip = 0); without this test f0 = 0 became the upper
  // bracket end with fh = 0, every secant / regula-falsi step then landed ON hi and was rejected, and 8 bisections returned
  // an unconverged speed ≈ (hi − lo)/2⁸ ≈ 0.1 rad/s low (4e-4 of the thrust; review of the audit fixes)
  if (Math.abs(f0) <= 1e-6 * T) return x0;
  if (f0 < 0) { lo = x0; fl = f0; } else { hi = x0; fh = f0; }
  let x1 = clamp(x0 * (f0 < 0 ? 1.05 : 0.95), lo, hi);
  // up to 8 safeguarded secant steps (unchanged), then — only if those did not reach the tolerance — further steps with the
  // same safeguards (the bisection fallback guarantees convergence) instead of returning an unconverged iterate
  for (let it = 0; it < 48; it++) {
    const f1 = thrustOnly(rotor, tb, x1, Vax, Vip, rho) - T;
    if (Math.abs(f1) <= 1e-6 * T) return x1;
    if (f1 < 0) { if (x1 > lo) { lo = x1; fl = f1; } } else if (x1 < hi) { hi = x1; fh = f1; }
    let xn = f1 !== f0 ? x1 - (f1 * (x1 - x0)) / (f1 - f0) : NaN;
    if (!(xn > lo && xn < hi)) xn = lo - (fl * (hi - lo)) / (fh - fl); // regula falsi fallback
    if (!(xn > lo && xn < hi)) xn = 0.5 * (lo + hi);
    x0 = x1; f0 = f1; x1 = xn;
  }
  return x1;
}

/** Smallest |wakeDir·axis| used to trace a point back to the disk plane (wake within ~1° of the disk plane). */
const WAKE_WA_MIN = 0.02;
/**
 * WAKE-SELECTOR CONTRACT (physics audit F08). Which rotor wakes a lifting surface / drag body / point sees is given by
 * its `washFrom` selector:
 *   undefined | null | 'all'      every rotor wake (default)
 *   'none'                        no rotor wake
 *   [id | name | 'own', …]        only these rotors (id = index into model.rotors = index into rotorStates, name =
 *   { only: [ … ] }               rotor.name); 'own' = the element's parent rotor (element.rotor)
 *   'name'                        only the rotor of that name
 *   { exclude: [ … ] }            every rotor except these (same tokens; e.g. { exclude: ['own'] })
 * resolveWashSelector compiles a selector to null (= all), WASH_NONE or a Uint8Array mask over the rotors; unknown names
 * or ids are an error (a typo must not silently select nothing). The same compiled mask is used by the plant and the
 * controller-side wrenches (model.js), so every callback honours the same contract.
 */
export const WASH_NONE = Object.freeze({ none: true });
export function resolveWashSelector(sel, rotors, owner) {
  if (sel === undefined || sel === null || sel === 'all') return null;
  if (sel === 'none') return WASH_NONE;
  if (sel instanceof Uint8Array) return sel;
  const n = rotors.length;
  let list, include;
  if (typeof sel === 'string') { list = [sel]; include = true; }         // a single rotor name
  else if (Array.isArray(sel)) { list = sel; include = true; }
  else if (sel && Array.isArray(sel.only)) { list = sel.only; include = true; }
  else if (sel && Array.isArray(sel.exclude)) { list = sel.exclude; include = false; }
  else throw new Error(`washFrom: unknown selector ${JSON.stringify(sel)}`);
  const m = new Uint8Array(n).fill(include ? 0 : 1);
  for (const t of list) {
    let i = -1;
    if (t === 'own') i = owner && Number.isInteger(owner.rotor) ? owner.rotor : -1;
    else if (Number.isInteger(t)) i = t >= 0 && t < n ? t : -1;
    else if (typeof t === 'string') i = rotors.findIndex((r, k) => (r && r.name !== undefined ? r.name : String(k)) === t);
    if (i < 0) {
      if (t === 'own') continue;   // element without a parent rotor: 'own' selects nothing
      throw new Error(`washFrom: unknown rotor ${JSON.stringify(t)}`);
    }
    m[i] = include ? 1 : 0;
  }
  return m;
}
/**
 * Air velocity induced by the rotor wakes at body point p (body frame, m/s). See header for the model
 * (skewed actuator-disk stream tube). rotorStates: [{ hub, axis, R, vi, wakeDir, Vax?, name?, Q?, rho?, spin?, V? }] (index =
 * rotor id; Q / rho / spin / V (free-stream speed at the hub, m/s) only for the E10 swirl term).
 * sel: wake selector (see WAKE-SELECTOR CONTRACT; a compiled mask from resolveWashSelector is the fast path; a raw
 * selector is resolved against rotorStates on every call).
 */
export function rotorWashVelocity(rotorStates, pBody, sel) {
  return rotorWashInto(rotorStates, pBody, sel, [0, 0, 0]);
}
/**
 * rotorWashVelocity writing into `out` (a 3-array, returned; allocation-free form for the per-strip force loops, which read
 * the result before the next call). Same arithmetic, operation for operation, as rotorWashVelocity.
 */
/** ∫_0.2^1 (x − 0.2)(1 − x)·x dx: torque integral of the E10 swirl circulation shape (see header). */
export const SWIRL_I = 0.0512;
/**
 * E10 swirl coefficient s·Q/(2π ρ U Rw∞² I) of a rotor state, U = V + 2vi, Rw∞² = R²(Vn + vi)/(Vn + 2vi) (m³/s² → v_θ·r =
 * coef·(x − 0.2)(1 − x)); 0 = no swirl. V = s.V, the free-stream speed at the hub (the whole speed, not its axial component:
 * bounded for an edgewise rotor whose vi → 0, see header); a state without V gets no swirl. Vn = max(0, Vax).
 */
function swirlCoef(s, Vn) {
  const Q = s.Q, rho = s.rho, vi = s.vi, V = s.V;
  if (!(Number.isFinite(Q) && rho > 0 && vi > 0 && Number.isFinite(V) && V >= 0) || Q === 0) return 0;
  const sp = s.spin === -1 || s.spin === 1 ? s.spin : (s.spin < 0 ? -1 : 1);
  const e = s.fold;
  if (e > 0) {
    // folding prop (rotorCore fold blend): the unfolded loads Q and vi are scaled by u = 1 − e and the folded blades carry no
    // torque and no induced flow, so the swirl is the unfolded rotor's (Q/u, vi/u) times u. Without this, Q/vi keeps its
    // unfolded value while U = V + 2vi shrinks with u, and the swirl grows as 1/u relative to its slipstream.
    const u = 1 - e;
    if (!(u > 0)) return 0;
    const viU = vi / u;
    return (sp * Q * (Vn + 2 * viU)) / (2 * Math.PI * rho * (V + 2 * viU) * (Vn + viU) * s.R * s.R * SWIRL_I);
  }
  return (sp * Q * (Vn + 2 * vi)) / (2 * Math.PI * rho * (V + 2 * vi) * (Vn + vi) * s.R * s.R * SWIRL_I);
}
export function rotorWashInto(rotorStates, pBody, sel, out, swirl) {   // swirl: as rotorWashPackedInto
  let mask = null;
  if (sel !== undefined && sel !== null && sel !== 'all') {
    mask = sel instanceof Uint8Array ? sel : resolveWashSelector(sel, rotorStates);
    if (mask === WASH_NONE) { out[0] = 0; out[1] = 0; out[2] = 0; return out; }
  }
  let ox = 0, oy = 0, oz = 0;
  for (let i = 0; i < rotorStates.length; i++) {
    const s = rotorStates[i];
    if (!s || (mask && !mask[i])) continue;
    const vi = s.vi;
    if (!(Math.abs(vi) > 1e-6)) continue;
    const R = s.R, w = s.wakeDir, h = s.hub, a = s.axis;
    const dx = pBody[0] - h[0], dy = pBody[1] - h[1], dz = pBody[2] - h[2];
    // trace p back along the wake direction to the disk plane: wake age d and footprint offset e (in-plane)
    let wa = w[0] * a[0] + w[1] * a[1] + w[2] * a[2];
    if (wa > -WAKE_WA_MIN && wa < WAKE_WA_MIN) wa = wa < 0 ? -WAKE_WA_MIN : WAKE_WA_MIN;
    const d = (dx * a[0] + dy * a[1] + dz * a[2]) / wa;
    if (d <= -1.5 * R || d >= 8 * R) continue;
    const ex = dx - d * w[0], ey = dy - d * w[1], ez = dz - d * w[2];
    const e2 = ex * ex + ey * ey + ez * ez;
    // conservative early exit (no effect on the result): Rw ≤ R·√2.5 for every d (vfac ≥ 0.4 below, Rw = R for vi < 0),
    // so a footprint offset beyond R·√2.6 is outside the tube — the `rp >= Rw` test below would skip it
    if (e2 > 2.6 * R * R) continue;
    const rp = Math.sqrt(e2);
    const k = d / Math.sqrt(R * R + d * d);
    const vfac = 1 + k;
    let Rw = R;
    if (vi > 0) {
      // mass conservation through the disk with the axial freestream Vn: (Vn + vi)R² = (Vn + v(d))Rw²
      const Vn = s.Vax > 0 ? s.Vax : 0;
      Rw = R * Math.sqrt((Vn + vi) / (Vn + vi * Math.max(vfac, 0.4)));
    }
    if (rp >= Rw) continue;
    const fr = 1 - smoothstep(0.8 * Rw, Rw, rp);
    const fa = d > 5 * R ? 1 - smoothstep(5 * R, 8 * R, d) : d < -0.75 * R ? smoothstep(-1.5 * R, -0.75 * R, d) : 1;
    const v = vi * vfac * fr * fa;
    ox -= a[0] * v; oy -= a[1] * v; oz -= a[2] * v;
  }
  out[0] = ox; out[1] = oy; out[2] = oz;
  if (swirl) {
    // E10 swirl (see header), its own pass so the axial arithmetic above is untouched
    for (let i = 0; i < rotorStates.length; i++) {
      const s = rotorStates[i];
      if (!s || (mask && !mask[i]) || s.Q === undefined || !(Math.abs(s.vi) > 1e-6)) continue;
      const Vn = s.Vax > 0 ? s.Vax : 0, c = swirlCoef(s, Vn);
      if (c === 0) continue;
      const w = s.wakeDir, a = s.axis;
      let wa = w[0] * a[0] + w[1] * a[1] + w[2] * a[2];
      if (wa > -WAKE_WA_MIN && wa < WAKE_WA_MIN) wa = wa < 0 ? -WAKE_WA_MIN : WAKE_WA_MIN;
      const h = s.hub;
      swirlAdd(out, pBody, swirl, h[0], h[1], h[2], a[0], a[1], a[2], w[0], w[1], w[2], wa, s.R, s.vi, Vn, c);
    }
  }
  return out;
}

/**
 * E10 swirl of one rotor wake at strip point p, added to out (see header). span: true (point value) or the strip's
 * half-span vector [3] (body axes): the swirl is then averaged over the strip span (midpoint rule, spacing ≤ 0.05 R),
 * because it changes sign across the wake core and a single centre sample of a strip as wide as the wake radius (the
 * builder's strips are 50–150 mm, the props' R ≈ 0.2 m) leaves a spurious net up- or downwash.
 */
function swirlAdd(out, p, span, h0, h1, h2, a0, a1, a2, w0, w1, w2, wa, R, vi, Vn, c) {
  let sx = 0, sy = 0, sz = 0, K = 1;
  if (span !== true && span && span.length === 3) {
    const hl = Math.sqrt(span[0] * span[0] + span[1] * span[1] + span[2] * span[2]);
    K = Math.min(64, Math.max(1, Math.ceil((2 * hl) / (0.05 * R))));
  }
  for (let k = 0; k < K; k++) {
    let qx = p[0], qy = p[1], qz = p[2];
    if (K > 1) { const t = -1 + (2 * k + 1) / K; qx += t * span[0]; qy += t * span[1]; qz += t * span[2]; }
    const dx = qx - h0, dy = qy - h1, dz = qz - h2;
    const d = (dx * a0 + dy * a1 + dz * a2) / wa;
    if (d <= 0 || d >= 8 * R) continue;              // swirl only downstream of the disk
    const ex = dx - d * w0, ey = dy - d * w1, ez = dz - d * w2;
    const e2 = ex * ex + ey * ey + ez * ez;
    if (e2 > 2.6 * R * R) continue;
    const rp = Math.sqrt(e2);
    const vfac = 1 + d / Math.sqrt(R * R + d * d);
    const Rw = vi > 0 ? R * Math.sqrt((Vn + vi) / (Vn + vi * Math.max(vfac, 0.4))) : R;
    if (rp >= Rw) continue;
    const x = rp / Rw;
    if (x <= 0.2) continue;
    const fr = 1 - smoothstep(0.8 * Rw, Rw, rp);
    const fa = d > 5 * R ? 1 - smoothstep(5 * R, 8 * R, d) : 1;
    const g = (c * (x - 0.2) * (1 - x) * fr * fa) / e2;
    sx += g * (a1 * ez - a2 * ey); sy += g * (a2 * ex - a0 * ez); sz += g * (a0 * ey - a1 * ex);
  }
  out[0] += sx / K; out[1] += sy / K; out[2] += sz / K;
}

/**
 * Packed wake field of a rotor-state list for many rotorWashPackedInto calls (the per-strip loops of one force
 * evaluation): per rotor [hub(3), axis(3), wakeDir(3), R, vi, Vn = max(0, Vax), wakeDir·axis (clamped as in
 * rotorWashInto), active (state present and |vi| > 1e-6), E10 swirl coefficient (0 without Q / rho / V in the state)].
 * A snapshot: build it after the states are final. Written into `buf` when it has the right length (WASH_STRIDE = 15 per
 * rotor), else into a new array; returned.
 */
const WP = 15;
export const WASH_STRIDE = WP;
export function packRotorWash(rotorStates, buf) {
  const n = rotorStates.length;
  const P = buf && buf.length === WP * n ? buf : new Float64Array(WP * n);
  for (let i = 0; i < n; i++) {
    const s = rotorStates[i], o = WP * i;
    if (!s || !(Math.abs(s.vi) > 1e-6)) { P[o + 13] = 0; P[o + 14] = 0; continue; }
    const w = s.wakeDir, h = s.hub, a = s.axis;
    P[o] = h[0]; P[o + 1] = h[1]; P[o + 2] = h[2];
    P[o + 3] = a[0]; P[o + 4] = a[1]; P[o + 5] = a[2];
    P[o + 6] = w[0]; P[o + 7] = w[1]; P[o + 8] = w[2];
    P[o + 9] = s.R; P[o + 10] = s.vi; P[o + 11] = s.Vax > 0 ? s.Vax : 0;
    let wa = w[0] * a[0] + w[1] * a[1] + w[2] * a[2];
    if (wa > -WAKE_WA_MIN && wa < WAKE_WA_MIN) wa = wa < 0 ? -WAKE_WA_MIN : WAKE_WA_MIN;
    P[o + 12] = wa; P[o + 13] = 1;
    P[o + 14] = s.Q !== undefined ? swirlCoef(s, P[o + 11]) : 0;
  }
  return P;
}
/**
 * rotorWashInto on a packed field (packRotorWash); sel: null (all), WASH_NONE or a compiled Uint8Array mask; swirl: for a
 * lifting-surface strip (E10, see header) true or the strip's half-span vector (span-averaged swirl), else falsy. Operation for operation the arithmetic of rotorWashInto, so the result is
 * bit-identical.
 */
export function rotorWashPackedInto(P, pBody, mask, out, swirl) {
  if (mask === WASH_NONE) { out[0] = 0; out[1] = 0; out[2] = 0; return out; }
  const n = P.length / WP, p0 = pBody[0], p1 = pBody[1], p2 = pBody[2];
  let ox = 0, oy = 0, oz = 0;
  for (let i = 0; i < n; i++) {
    const o = WP * i;
    if (P[o + 13] === 0 || (mask && !mask[i])) continue;
    const vi = P[o + 10], R = P[o + 9];
    const a0 = P[o + 3], a1 = P[o + 4], a2 = P[o + 5];
    const dx = p0 - P[o], dy = p1 - P[o + 1], dz = p2 - P[o + 2];
    const d = (dx * a0 + dy * a1 + dz * a2) / P[o + 12];
    if (d <= -1.5 * R || d >= 8 * R) continue;
    const ex = dx - d * P[o + 6], ey = dy - d * P[o + 7], ez = dz - d * P[o + 8];
    const e2 = ex * ex + ey * ey + ez * ez;
    if (e2 > 2.6 * R * R) continue;   // outside the tube for every d (see rotorWashInto)
    const rp = Math.sqrt(e2);
    const k = d / Math.sqrt(R * R + d * d);
    const vfac = 1 + k;
    let Rw = R;
    if (vi > 0) {
      const Vn = P[o + 11];
      Rw = R * Math.sqrt((Vn + vi) / (Vn + vi * Math.max(vfac, 0.4)));
    }
    if (rp >= Rw) continue;
    const fr = 1 - smoothstep(0.8 * Rw, Rw, rp);
    const fa = d > 5 * R ? 1 - smoothstep(5 * R, 8 * R, d) : d < -0.75 * R ? smoothstep(-1.5 * R, -0.75 * R, d) : 1;
    const v = vi * vfac * fr * fa;
    ox -= a0 * v; oy -= a1 * v; oz -= a2 * v;
  }
  out[0] = ox; out[1] = oy; out[2] = oz;
  if (swirl) {
    for (let i = 0; i < n; i++) {
      const o = WP * i;
      if (P[o + 13] === 0 || P[o + 14] === 0 || (mask && !mask[i])) continue;
      swirlAdd(out, pBody, swirl, P[o], P[o + 1], P[o + 2], P[o + 3], P[o + 4], P[o + 5], P[o + 6], P[o + 7], P[o + 8], P[o + 12], P[o + 9], P[o + 10], P[o + 11], P[o + 14]);
    }
  }
  return out;
}

/** Thrust axis and hub (body frame) of a rotor at the current servo positions. */
export function rotorAxisAndHub(rotor, servoPos) {
  const j = rotor.tiltServo;
  if (j === undefined || j === null || j < 0 || !servoPos) return { axis: rotor.axis, hub: rotor.hub };
  const d = servoPos[j] || 0;
  if (d === 0) return { axis: rotor.axis, hub: rotor.hub };
  const k = rotor.hinge || [0, -1, 0];
  const pivot = rotor.pivot || rotor.hub;
  return { axis: rodrigues(rotor.axis, k, d), hub: rotateAboutPivot(rotor.hub, pivot, k, d) };
}

/**
 * Static (V = 0) performance at rotor speed Omega (rad/s; default 5000 rpm).
 * CT, CP are in PROPELLER convention (UIUC/APC: T/(ρn²D⁴), P/(ρn³D⁵)); CTr, CPr in rotor convention.
 */
export function staticPerformance(rotor, rho = 1.225, Omega = (5000 * TWO_PI) / 60) {
  const a = rotorAero(rotor, Omega, [0, 0, 0], rotor.axis || [0, 0, -1], rho);
  const D = rotor.D ?? 2 * rotor.R, R = D / 2;
  const n = Omega / TWO_PI;
  const P = a.Q * Omega;
  const CT = a.T / (rho * n * n * D ** 4);
  const CP = P / (rho * n ** 3 * D ** 5);
  const A = PI * R * R;
  const FM = a.T > 0 && P > 0 ? Math.pow(a.T, 1.5) / (Math.sqrt(2 * rho * A) * P) : 0;
  return { T: a.T, Q: a.Q, P, CT, CP, FM, CTr: a.T / (rho * A * (Omega * R) ** 2), CPr: P / (rho * A * (Omega * R) ** 3), vi: a.vi };
}

/**
 * Axial-flight propeller coefficients at advance ratio J (prop convention), evaluated through rotorAero.
 * Returns { J, CT, CP, eta, T, P }.
 */
export function propellerPoint(rotor, J, rho = 1.225, Omega = (5000 * TWO_PI) / 60) {
  const D = rotor.D ?? 2 * rotor.R;
  const n = Omega / TWO_PI;
  const V = J * n * D;
  const ax = rotor.axis || [1, 0, 0];
  const a = rotorAero(rotor, Omega, [V * ax[0], V * ax[1], V * ax[2]], ax, rho);
  const P = a.Q * Omega;
  const CT = a.T / (rho * n * n * D ** 4), CP = P / (rho * n ** 3 * D ** 5);
  return { J, CT, CP, eta: CP > 1e-9 && CT > 0 ? (J * CT) / CP : 0, T: a.T, P };
}

export { SQRT_HALF_PI };
