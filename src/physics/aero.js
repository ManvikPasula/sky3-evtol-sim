// Aerodynamic surfaces (strip theory, full ±180° angle of attack) and parasite drag bodies.
//
// SPEC §2.1. Body frame FRD, origin at the CG. All quantities SI.
//
// ------------------------------------------------------------------------------------------------
// STRIP KINEMATICS (per strip i of a Surface)
//   Pose: panel axes (x̂ forward along the chord, ẑ normal, ŷ = ẑ × x̂ spanwise) are first rotated by
//   the tilt servo (Rodrigues about `hinge` through `pivot`, tilt-wing only), then by the incidence i
//   about the (rotated) ŷ:  x̂p = x̂ cos i − ẑ sin i,  ẑp = ẑ cos i + x̂ sin i  (nose-up positive).
//   The strip quarter-chord point r rotates with the tilt servo only.
//   Air-relative velocity:   V = v_cg + ω × r + δ̇ k × (r − pivot) − w_wind − w_wash(r)
//   (δ̇ k × (r − pivot): motion of a TILTING strip about its hinge relative to the body, physics audit F06; δ̇ =
//   ctx.servoRate[tiltServo], the constant servo rate of the current physics step, see model.js; 0 ⇒ the old law)
//   In-plane components:     u = V·x̂p,  w = V·ẑp,  α = atan2(w, u) ∈ (−π, π],  q = ½ ρ (u²+w²) η
//   (spanwise component discarded: simple sweep / independence principle).
//   Downwash (aft surfaces):  ε = (1 − σ_w)(ε0 + dε/dα · α_w). The wing's downwash is a DOWNWARD
//   deflection of the free stream in the body x–z plane, so the free-stream part of the strip velocity,
//   V_fs = v_cg + ω×r − w_wind, is rotated about body ŷ by +ε  (V_fs,x' = V_x cos ε + V_z sin ε,
//   V_fs,z' = V_z cos ε − V_x sin ε, i.e. an induced air velocity ≈ ε|V| downward) BEFORE it is
//   projected on the panel and before the rotor wash is subtracted. Consequences:
//     * horizontal tail: α_eff = α − ε exactly (SPEC), and the lift/drag directions follow the deflected
//       flow (tail lift tilts aft by ε, as in the classical tail analysis);
//     * V-tail panel with dihedral Γ: Δα = −ε cos Γ (projection of the vertical induced velocity on the
//       panel normal); vertical fin: no α change, so no spurious side force at β = 0. (A literal
//       "α −= ε" in every panel's own plane over-states V-tail downwash by 1/cos Γ and gives a fin a
//       side force — fixed in review.)
//     * the rotor slipstream is NOT rotated: ε scales with the free stream, so in hover (V_fs ≈ 0) the
//       noisy α_w of a near-zero CG airspeed has no effect on a tail sitting in rotor wash.
//   Force directions:  d̂ = −(u x̂p + w ẑp)/|V|,  l̂ = (w x̂p − u ẑp)/|V|
//   F = q S_i (C_L l̂ + C_D d̂),   M = r × F + q S_i c_i C_m ŷp          (moment about the CG)
//   ω×r reproduces roll damping (strip theory: C_lp = −(C_Lα + C_D0)/6 for a rectangular wing),
//   pitch damping of an aft tail (C_mq = −2 η a_t V_H l_t/c̄) and directional stability of a fin.
//
// COEFFICIENTS  (liftingSurfaceCoeffs)  — Beard & McLain (2012) eq. 4.9 sigmoid blending
//   1 − σ(α) = Λ(M(α0⁺ − α)) · Λ(M(α + α0⁻)),  Λ(x) = 1/(1+e^{−x}),  M = 40
//   (algebraically identical to B&M's σ = (1+e^{−M(α−α0)}+e^{M(α+α0)}) / ((1+e^{−M(α−α0)})(1+e^{M(α+α0)}))
//    but cannot overflow; exponents are additionally clamped to ±60). α0⁺ = airfoil.alphaStall,
//    α0⁻ = airfoil.alphaStallNeg (optional, defaults to alphaStall).
//   C = (1 − σ) C_attached + σ C_plate
//
//   Attached (pre-stall), δ = flap angle, δ_K = large-deflection-corrected flap angle:
//     C_L,a = cl0 + C_Lα (α + τ δ_K)                       (SPEC; cl0 is the 3-D C_L at α = 0)
//     C_D,a = cd0 + ΔC_D,flap + C_L,a² / (π e A)
//     C_m,a = cm0 − k_m(E) τ δ_K
//   * δ_K = δ / (1 + |δ/δc|³)^{1/3}, δc = 20.9°: smooth fit of the DATCOM plain-flap
//     large-deflection factor K′ (K′δ = 10, 16, 18.6, 20° at δ = 10, 20, 30, 40°; fit gives
//     9.7, 16.2, 19.0, 20.0°) [research 02 §3].
//   * k_m: thin-airfoil theory for a plain flap with hinge at θ_f = arccos(2E − 1), E = c_f/c:
//       Δc_l = 2(π − θ_f + sin θ_f) δ,   Δc_m,c/4 = −½ sin θ_f (1 − cos θ_f) δ   (Abbott & von Doenhoff)
//     The same viscous reduction is assumed for lift and moment, so per unit effective angle τδ:
//       k_m = ½ sin θ_f (1 − cos θ_f) / τ_th(E)  (= 1.16, 1.07, 0.97, 0.78 for E = 0.2, 0.25, 0.3, 0.4;
//       → 0 for an all-moving surface, E = 1). This REFINES the SPEC placeholder "−0.6·τ·δ".
//     E is recovered from τ by inverting flapTau() (cached).
//   * ΔC_D,flap = 0.0144 E (|δ|° − 10)₊  (Raymer, plain flap, per flapped area), with the ramp
//     smoothed by a quadratic blend over 8°…12° (exactly 0 below 8°, exactly Raymer above 12°)
//     so the polar stays C¹ in δ.
//
//   Flat plate / separated (post-stall and reversed flow), α_p = α + Δα_c:
//     C_N  = C_D90 sin α_p / (0.56 + 0.44 |sin α_p|)        (Lindenburg ECN-RX-01-004 / Hoerner)
//     C_L,p = C_N cos α_p
//     C_D,p = C_N sin α_p + cd0 (1 + 0.75(1 − cos α_p)) cos² α_p
//     C_m,p = −C_N (x_cp/c − 0.25),  x_cp/c = 0.325 + 0.35 |α_p|/π   (Hansen/AirfoilPrep; = 0.36c at
//             20°, 0.5c at 90°, 0.675c at 180°; agrees with Fage & Johansen flat-plate data)
//   * Lindenburg's C_N replaces SPEC's C_D90 sin α: B&M's Newtonian plate is 2–3× too low at 20–30°.
//     C_N(90°) = C_D90 exactly; the skin-friction term vanishes at 90° so C_D(90°) = C_D90 exactly.
//   * Friction term: cd0 at α=0, rising to 2.5·cd0 in fully reversed flow (sharp TE leading,
//     research 02 §1.6: C_D(180°) ≈ 0.025–0.05). (SPEC had cd0 + C_N sin α.)
//   * Stalled flap (SPEC: "small residual normal-force increment"): in separated flow the plate force
//     is normal to the line from the LE to the deflected TE, so the plate sees the geometric
//     chord-line rotation Δα_c = atan2(E sin δ, 1 − E + E cos δ) ≈ E δ ≈ 0.5 τ δ (research 02 §3:
//     "use α + 0.5·τ·δ inside the plate formulas"). It keeps C_N continuous in δ and gives residual
//     post-stall control power (and the correct aft-force sign at α = 90°).
//     The LE→TE plate is also SHORTER than c: ℓ/c = √((1 − E + E cos δ)² + (E sin δ)²), and the
//     separated-flow normal force scales with plate length, so C_N is multiplied by ℓ/c (reference
//     area stays the strip area). E.g. E = 0.25: ℓ/c = 0.90 at 60°, 0.87 at 70° — drooped flaperons
//     cut the hover download by ≈ 15–20 % (research 02 §6.2: "by about the flap chord fraction";
//     without this factor the model gave only ≈ 4 %).
//
// FLAP EFFECTIVENESS  flapTau(E) = r(E) τ_th(E),  τ_th = 1 − (θ_f − sin θ_f)/π,  r(E) = 0.7 + 0.3 E
//   r(E) fits Nelson's empirical plain-flap data (0.30/0.41/0.52/0.62/0.70 at E = .1/.2/.3/.4/.5,
//   fit 0.29/0.42/0.52/0.62/0.70) and gives τ = 1 for an all-moving surface (research said ≈0.8 τ_th).
//
// SURFACE-LEVEL HELPERS
//   lowSpeedCLalpha  Helmbold/DATCOM: C_Lα = 2πA / (2 + √(A²/κ² (1 + tan²Λ_c/2) + 4)), κ = c_lα/2π
//   oswaldEfficiency Raymer straight wing: e = 1.78(1 − 0.045 A^0.68) − 0.64, clamped to [0.5, 0.95]
//                    (formula invalid below A≈4 where it exceeds 0.93).
//   cd90FromAR       Hoerner fit (Lindenburg/StC): C_D90 = 2.0 − 0.82(1 − e^{−17/A})  (1.28 at A = 8)
//   stallAngleForCLmax  builder helper: the B&M blend (M = 40) peaks ≈ 2.5° BELOW α0 and at only
//                    ≈ 75–80 % of the linear C_L(α0) (σ(α0) = ½). Given a target C_Lmax it returns the
//                    α0 for which max_α C_L(α) = C_Lmax exactly (bisection, build-time only).
//
// BODY DRAG (bodyDragForces):  V = v_cg + ω×r − w_wind − w_wash(r);  F_i = −½ ρ |V| CdA_i V_i;  M = r × F
//   CdA_i are the drag areas along the body's LOCAL axes, which coincide with the body axes in the servo δ = 0 pose (the
//   pose all geometry is defined in). A drag body ATTACHED to a tilt assembly (b.tiltServo ≥ 0 with b.pivot, b.hinge —
//   e.g. the nacelle of a tilt rotor, the hub of a rotor on a tilting wing; physics audit F05) moves with it, with the
//   SAME Rodrigues hinge/pivot convention as rotors and strips: R = R(k, δ), r = pivot + R (r0 − pivot); its local
//   velocity is V_l = Rᵀ V with V = v_cg + ω×r + δ̇ k×(r − pivot) − w_wind − w_wash(r) (hinge velocity F06), the drag law
//   F_l,i = −½ρ|V| CdA_i V_l,i is evaluated in local axes and rotated back, F = R F_l (the full rotated drag tensor
//   R diag(CdA) Rᵀ, not an interpolated diagonal), M = r × F (+ R·M_l,munk). F·V = −½ρ|V| Σ CdA_i V_l,i² ≤ 0: the drag
//   never does positive work in the local flow. bodyPose(b, servoPos) returns the pose (shared with analysis code).
//   + optional free (Munk) moment of a fuselage-like body, DragBody.munk = { pitch, yaw } (m³):
//       M_y = +½ρ·pitch·V_x·V_z,   M_z = −½ρ·yaw·V_x·V_y     (body axes; V as above, i.e. incl. wind and wash)
//   This is the slender-body potential-flow couple −K(V·x̂)(x̂ × V) (Munk 1924, Multhopp's fuselage term) with separate
//   pitch/yaw coefficients: ∂M/∂α = q·pitch and ∂N/∂β = −q·yaw at small angles, both DESTABILISING (it turns the body
//   broadside to the flow), ∝ ½ sin 2α at large angles (zero at 90°, in hover downwash and in pure side flow).
//   The builder sets pitch = K_f W_f² L_f /(1°) (Gilruth/Raymer eq. 16.25 — the SAME term its neutral-point estimate
//   uses, so the simulated static margin and staticMarginEst agree) and yaw = 1.3·Vol·(H/W) (Raymer eq. 16.48).
//
// UNSTEADY SEPARATION, FLAP-DEPENDENT STALL, DOWNWASH LAG (physics audit F15)
//   Flap-dependent stall angle: the attached-flow window of the blend is shifted by the flap,
//     α0⁺ → α0⁺ − k_s τ δ_K,  α0⁻ → α0⁻ + k_s τ δ_K   (TE-down flap: earlier positive stall, later negative stall)
//   so C_L,max rises by (1 − k_s) of the flap's lift increment at fixed α. k_s(E) = k_LE(E)·(g0 + (1 − g0)E):
//     k_LE = (1 − θ_f/π)/τ_th(E) is the thin-airfoil leading-edge-suction criterion (the flap's share of the A0 term,
//     A0 = α + δ(1 − θ_f/π), per unit effective angle τ_th δ; → 0.5 for E → 0, exactly 1 for an all-moving surface,
//     whose stall is then purely geometric in α + δ), g0 = 0.5 the viscous reduction calibrated so that a plain flap of
//     E = 0.2–0.3 at large deflection lowers α_stall by 2.8–4.0° (measured 2–4°, Abbott & von Doenhoff plain/split-flap
//     data) and ΔC_L,max/ΔC_L(α) = 1 − k_s ≈ 0.66 at E = 0.25 (DATCOM/Raymer plain-flap range 0.6–0.9).
//     k_s = 0.32 / 0.34 / 0.39 / 1 at E = 0.2 / 0.25 / 0.35 / 1. Switch: surface.flapStall === false restores the old
//     flap-independent window (builder: model.aero.flapStall).
//   Separation lag (Goman–Khrabrov state-space form, per strip): the static attached-flow weight x0(α, δ) = 1 − σ(α, δ)
//   of the blend above is replaced by an integrated separation state x ∈ [0, 1] (1 = attached):
//       ẏ = (x0(α, δ) − y)/τ2,   ẋ = (y − x)/τ1,   τ1 = T1 c/V,  τ2 = T2 c/V   (c strip chord, V local in-plane speed)
//   y is a first-order realisation of Goman–Khrabrov's input delay x0(α − τ2 α̇) (identical to first order in τ2 α̇;
//   it needs no α̇, so rotor wash, turbulence, flap and tilt motions all enter consistently, and it is bounded in [0, 1]
//   through reverse flow because x0, not α, is lagged), x the separation-point relaxation. Defaults T1 = 3, T2 = 1
//   (convective times c/V): Leishman–Beddoes T_f = 3 / T_p = 1.7 semichords (= 1.5 / 0.85 c/V, NACA 0012), the
//   Hansen–Gaunaa–Madsen / HAWC2 values T_f = 6 / T_p = 1.5 semichords (= 3 / 0.75 c/V) for thick wind-turbine
//   sections; ramp-up data (Jumper et al. 1987) put the dynamic-stall delay at ≈ 5° at α̇c/(2V) = 0.01, i.e.
//   (T1 + T2) ≈ 4.4 c/V. Plausible range T1 1.5–4.5, T2 0.5–2. Force blend C = x_e C_att + (1 − x_e) C_plate with
//     x_e = x0 + w (min(x, x_cap) − x0),  w = V⁴/(V⁴ + V_lo⁴)  (V_lo = 1 m/s: static at very low dynamic pressure)
//   x_cap = the blend window widened by Δα_max = 15° on both sides (bounded dynamic-stall delay: the linear lag would
//   otherwise keep the flow attached far beyond the measured delays at very high pitch rates). In steady flow x = y = x0
//   and the static model is recovered exactly. τ uses V_eff = √(V² + V_lo²) and is floored at τ_min = 2 ms (below that
//   the lag is immaterial; keeps RK4 well inside its stability limit for dt ≤ 4 ms).
//   Downwash lag at aft surfaces: ε̇ = (ε_qs − ε)/τ_d, τ_d = l_t/V_eff (wing-to-surface distance l_t, free-stream speed),
//   ε_qs the quasi-steady value above; gives the classical C_mα̇ tail term, ε = ε_qs in steady flight.
//   States: ctx.ds = { x (state array), base, dot (derivative output) | init (equilibrium output), T1, T2, maxDelay,
//   vLow, tauMin } with ctx.dsOff (this surface's local offset: 2 states per strip, y then x; −1 = static) and
//   ctx.dwOff / ctx.dwArm (downwash-lag state, −1 = quasi-steady); physics/model.js integrates them with RK4. Without
//   ctx.ds (trim, controller models, analysis) the static model is used. details[i].sigma is the separation actually
//   used, details[i].sigmaStatic the static one, details[i].xSep the state.
//
// NOTES / ASSUMPTIONS
//   * Separation lag only (above): no attached-flow circulation lag (Wagner/Theodorsen), no added mass, no
//     dynamic-stall vortex lift / shedding, no static (bistable) low-Re hysteresis. Uniform 3-D lift slope per strip (no
//     spanwise lift-distribution solve): adequate for loads/damping, tip loss not modelled.
//     Lifting-line check (elliptic wing): antisymmetric loading has twice the induced effect of the
//     symmetric mode, C_lp,LL = −(a0/8)·πA/(πA + 2a0), while strips with the 3-D slope give
//     −(a0/8)·πA/(πA + a0): roll damping (and aileron power) are ≈ +19 % high at A = 8, a0 = 5.8;
//     their ratio — steady roll rate per aileron — is unaffected.
//   * The stall window moves with the flap (k_s above; F15). With surface.flapStall === false it is a
//     function of the geometric strip α only (the pre-F15 model), which is right for plain flaps to
//     within 2–4° but WRONG for an all-moving surface (τ = 1, E = 1). Model stabilators / all-moving
//     fins / tailsitter whole-panel controls preferably with a tilt servo on the panel
//     (tiltServo/pivot/hinge): the panel axes rotate, so α, stall and the plate branch are all consistent
//     (the K′ large-deflection saturation would otherwise still apply to an E = 1 "flap").
//   * Reversed flow (|α| → 180°) uses the plate branch only: dC_L/dα ≈ C_D90/0.56 ≈ 2.3 /rad near
//     ±180° (research §1.6 suggests ≈ 0.75 C_Lα with a separate attached reversed-flow sigmoid).
//   * ctx.washAt(r, element.washFrom, element) is called with the surface's / body's washFrom selector (wake-selector
//     contract, rotor.js resolveWashSelector: 'all' | 'none' | [ids/names/'own'] | { exclude: [...] }) and the element
//     itself (for 'own' = element.rotor); washFrom === 'none' skips the call. A falsy return = no wash. Surface strips
//     pass a 4th argument, the strip's half-span vector (placement-study E10: the optional slipstream-swirl term of rotor.js
//     applies to lifting-surface strips only, averaged over the strip span, never to drag bodies; callbacks that ignore
//     the argument are unaffected).
//   * ctx.servoRate (optional, rad/s per servo) adds the hinge velocity of tilting strips / attached bodies (F06).
//   * ctx.hingeM (optional Float64Array(3·nServos)): the aerodynamic moment of every tilting surface / attached body about
//     its own pivot is ADDED to hingeM[3j..3j+2] (j = its tilt servo) for the hinge-moment / servo-load model (F22).
//     The point array passed to washAt is a reused scratch array: washAt must not retain it. Likewise the vector washAt
//     returns may be a scratch array of the callback (model.js): it is read before the next washAt call, never retained.
//   * Allocation-free inner loop: per-surface axes/rotation are computed once per call; strip flap
//     angles use module-level scratch arrays (this module is not re-entrant from inside washAt).
// ------------------------------------------------------------------------------------------------

import { DEG, RAD, rotateAboutPivot } from '../core/math.js';

export const BLEND_M = 40;              // B&M sigmoid sharpness (1/rad); 10–90 % width = 2 ln9/M = 6.3°
const EXP_CLAMP = 60;                   // clamp for sigmoid exponents
const FLAP_DELTA_C = 20.9 * DEG;        // large-deflection saturation angle (fit of DATCOM K′)
const FLAP_DRAG_K = 0.0144;             // Raymer plain-flap deflection drag coefficient (per deg)
const FLAP_DRAG_W = 4;                  // width (deg) of the C¹ quadratic blend centred on the 10° onset
const REV_DRAG_K = 0.75;                // friction drag rises to (1 + 2·0.75)·cd0 in reversed flow
const DEFAULT_TAU = 0.472;              // flapTau(0.25), used when a surface has no flaps
const DEFAULT_ALPHA_STALL = 14 * DEG;   // used only if airfoil.alphaStall is missing/invalid
const FLAP_STALL_G0 = 0.5;              // viscous reduction of the thin-airfoil LE-suction stall shift (see header, F15)
/** Separation-lag / downwash-lag defaults (F15, see header): T1, T2 in convective times c/V; maxDelay rad; vLow m/s; tauMin s. */
export const DYN_STALL_DEFAULTS = Object.freeze({ T1: 3.0, T2: 1.0, maxDelay: 15 * DEG, vLow: 1.0, tauMin: 0.002 });

// ------------------------------------------------------------------------------------------------
// Surface-level helpers

/** Helmbold/DATCOM low-speed 3-D lift-curve slope (per rad). sweepRad = half-chord sweep. */
export function lowSpeedCLalpha(AR, clAlpha2D = 2 * Math.PI, sweepRad = 0) {
  if (!(AR > 0)) return 0;
  const kappa = clAlpha2D / (2 * Math.PI);
  const t = Math.tan(sweepRad);
  return (2 * Math.PI * AR) / (2 + Math.sqrt(((AR * AR) / (kappa * kappa)) * (1 + t * t) + 4));
}

/** Oswald span efficiency, Raymer straight-wing fit, clamped to [0.5, 0.95]. */
export function oswaldEfficiency(AR) {
  if (!(AR > 0)) return 0.9;
  const e = 1.78 * (1 - 0.045 * Math.pow(AR, 0.68)) - 0.64;
  return Math.min(0.95, Math.max(0.5, e));
}

/** Flat-plate normal-force coefficient at 90° vs aspect ratio (Hoerner fit, Lindenburg "StC"). */
export function cd90FromAR(AR) {
  if (!(AR > 0)) return 1.98;
  return 2.0 - 0.82 * (1 - Math.exp(-17 / AR));
}

function thinAirfoilTau(E) {
  const th = Math.acos(Math.min(1, Math.max(-1, 2 * E - 1)));
  return 1 - (th - Math.sin(th)) / Math.PI;
}

/** Plain-flap effectiveness τ = dα0/dδ for flap-chord ratio E = c_f/c (0..1). */
export function flapTau(chordRatio) {
  const E = Math.min(1, Math.max(0, chordRatio));
  return (0.7 + 0.3 * E) * thinAirfoilTau(E);
}

// cache tau -> { E, km }
const flapCache = new Map();
function flapProps(tau) {
  let p = flapCache.get(tau);
  if (p) return p;
  let E;
  if (!(tau > 0)) E = 0;
  else if (tau >= 1) E = 1;
  else {
    let lo = 0, hi = 1;
    for (let k = 0; k < 50; k++) {
      const mid = 0.5 * (lo + hi);
      if (flapTau(mid) < tau) lo = mid; else hi = mid;
    }
    E = 0.5 * (lo + hi);
  }
  let km, ks;
  if (E <= 1e-9) { km = Math.PI / 2; ks = 0.5 * FLAP_STALL_G0; }   // limit E → 0
  else if (E >= 1) { km = 0; ks = 1; }                            // all-moving surface pivoting at c/4
  else {
    const th = Math.acos(2 * E - 1);
    km = (0.5 * Math.sin(th) * (1 - Math.cos(th))) / thinAirfoilTau(E);
    // stall-window shift per unit τδ (F15): thin-airfoil LE-suction share × viscous reduction (see header)
    ks = ((1 - th / Math.PI) / thinAirfoilTau(E)) * (FLAP_STALL_G0 + (1 - FLAP_STALL_G0) * E);
  }
  p = { E, km, ks };
  if (flapCache.size > 256) flapCache.clear();
  flapCache.set(tau, p);
  return p;
}

/** Flap pitching-moment factor k_m (ΔCm_c/4 = −k_m·τ·δ) for a flap of effectiveness tau. */
export function flapMomentFactor(tau) {
  return flapProps(tau).km;
}
/** Flap chord ratio E recovered from tau (inverse of flapTau). */
export function flapChordRatioFromTau(tau) {
  return flapProps(tau).E;
}
/** Stall-window shift factor k_s (Δα_stall = −k_s·τ·δ_K, F15) for a flap of effectiveness tau. */
export function flapStallFactor(tau) {
  return flapProps(tau).ks;
}

// ------------------------------------------------------------------------------------------------
// Coefficients

function defaultTau(surface) {
  const f = surface.flaps;
  return f && f.length && f[0].tau > 0 ? f[0].tau : DEFAULT_TAU;
}

/**
 * Positive stall angle (rad) of a strip of `surface` carrying the effective flap angle deltaEff (Σ τ·gain·δ_servo, rad) of
 * a flap with effectiveness tauStrip: the edge of the attached-flow window α0⁺ − k_s·τ·δ_K that liftingSurfaceCoeffs blends
 * on (F15 flap-dependent stall; δ_K = large-deflection-corrected flap angle). The clean α0⁺ without a flap or with
 * surface.flapStall === false. For consumers that need the plant's stall reference (controller α protections, D-G17).
 */
export function flapStallAlpha(surface, deltaEff, tauStrip) {
  const af = surface.airfoil || {};
  const a0p = af.alphaStall > 0 ? af.alphaStall : DEFAULT_ALPHA_STALL;
  if (!deltaEff || surface.flapStall === false) return a0p;
  const tau = tauStrip > 0 ? tauStrip : defaultTau(surface);
  const delta = deltaEff / tau, r = delta / FLAP_DELTA_C;
  const dK = delta / Math.cbrt(1 + Math.abs(r * r * r));
  return a0p - flapProps(tau).ks * tau * dK;
}

// memo of the last flap-term evaluation of liftingSurfaceCoeffs (inputs deltaEff, tau; outputs as named there)
const FM = { delta: NaN, tau: NaN, dAtt: 0, cmFlap: 0, cdFlap: 0, dAlphaPlate: 0, plateLen: 1, sh: 0, kMb: NaN, kDelay: NaN, k: 0 };

/**
 * Full-range section coefficients of a strip of `surface`.
 * @param alpha    angle of attack (rad), any value (wrapped internally where it matters)
 * @param deltaEff effective flap angle Σ τ·gain·δ_servo over the flaps covering the strip (rad) — the
 *                 SPEC "tau·δe" product (linear, no large-deflection correction; that is applied here)
 * @param surface  Surface (uses CLalpha, AR, e, airfoil)
 * @param tauStrip optional τ of the flap on this strip (to recover δ = deltaEff/τ and E);
 *                 default: surface.flaps[0].tau
 * @param out      optional result object to fill (allocation-free use)
 * @param xDyn     optional separation state x ∈ [0, 1] (1 = attached) replacing the static attached-flow weight
 *                 (F15 separation lag); omitted / NaN / negative → static blend
 * @param wDyn     weight of the dynamic state (0 → static, 1 → fully dynamic; low-dynamic-pressure fallback), default 1
 * @param maxDelay widening (rad) of the attached-flow window that bounds x (maximum dynamic-stall delay), default 15°
 * @returns { CL, CD, Cm, sigma (separation weight used), sigmaStatic (static σ at this α, δ), att0 (= 1 − sigmaStatic) }
 */
export function liftingSurfaceCoeffs(alpha, deltaEff, surface, tauStrip, out, xDyn, wDyn = 1, maxDelay = DYN_STALL_DEFAULTS.maxDelay) {
  const af = surface.airfoil;
  const CLa = surface.CLalpha;
  // Robust defaults (a missing field must not turn the whole simulation into NaN):
  // α0 = 14° (research 02 §1.3 default), C_D90 from the aspect ratio (Hoerner fit).
  const a0p = af.alphaStall > 0 ? af.alphaStall : DEFAULT_ALPHA_STALL;
  const a0n = af.alphaStallNeg > 0 ? af.alphaStallNeg : a0p;
  const Mb = af.blendM > 0 ? af.blendM : BLEND_M;
  const cd0 = af.cd0 || 0;
  const cd90 = af.cd90 > 0 ? af.cd90 : cd90FromAR(surface.AR);

  // --- flap terms
  let dAtt = 0, cmFlap = 0, cdFlap = 0, dAlphaPlate = 0, plateLen = 1, aP = a0p, aN = a0n;
  if (deltaEff) {
    const tau = tauStrip > 0 ? tauStrip : defaultTau(surface);
    // the flap terms are functions of (deltaEff, tau) alone: the strips one flap covers share them, so the last pair is
    // memoised (FM; identical values, the cbrt / cos / sin / atan2 / sqrt and the τ-cache lookup are skipped on a hit)
    if (deltaEff !== FM.delta || tau !== FM.tau) {
      const fp = flapProps(tau);
      const delta = deltaEff / tau;                       // physical flap angle
      const r = delta / FLAP_DELTA_C;
      const dK = delta / Math.cbrt(1 + Math.abs(r * r * r));
      const dA = tau * dK;
      FM.dAtt = dA;
      FM.cmFlap = -fp.km * dA;
      const ddeg = Math.abs(delta) * RAD - 10;
      // ramp(x) = 0 (x ≤ −W/2), (x + W/2)²/(2W) (|x| < W/2), x (x ≥ W/2): C¹ "(δ − 10°)₊"
      const ramp = ddeg >= 0.5 * FLAP_DRAG_W ? ddeg
        : ddeg <= -0.5 * FLAP_DRAG_W ? 0 : ((ddeg + 0.5 * FLAP_DRAG_W) ** 2) / (2 * FLAP_DRAG_W);
      FM.cdFlap = FLAP_DRAG_K * fp.E * ramp;
      const ca = 1 - fp.E + fp.E * Math.cos(delta), sb = fp.E * Math.sin(delta);
      FM.dAlphaPlate = Math.atan2(sb, ca);
      FM.plateLen = Math.sqrt(ca * ca + sb * sb);
      FM.sh = fp.ks * dA;
      FM.delta = deltaEff; FM.tau = tau;
    }
    dAtt = FM.dAtt; cmFlap = FM.cmFlap; cdFlap = FM.cdFlap; dAlphaPlate = FM.dAlphaPlate; plateLen = FM.plateLen;
    // flap-dependent stall window (F15): the attached-flow window moves by −k_s τ δ_K
    if (surface.flapStall !== false) { const sh = FM.sh; aP = a0p - sh; aN = a0n + sh; }
  }

  // --- B&M blending weight (static attached-flow weight x0), overflow-safe form
  let x1 = Mb * (aP - alpha), x2 = Mb * (alpha + aN);
  if (x1 > EXP_CLAMP) x1 = EXP_CLAMP; else if (x1 < -EXP_CLAMP) x1 = -EXP_CLAMP;
  if (x2 > EXP_CLAMP) x2 = EXP_CLAMP; else if (x2 < -EXP_CLAMP) x2 = -EXP_CLAMP;
  const e1 = Math.exp(-x1), e2 = Math.exp(-x2);
  const att0 = 1 / ((1 + e1) * (1 + e2));
  let att = att0;
  if (xDyn >= 0) {
    // separation state (F15): bounded by the window widened by maxDelay (e^{−(x + MΔ)} = e^{−x}·e^{−MΔ}, one exp),
    // blended to static at low dynamic pressure
    let xd = xDyn > 1 ? 1 : xDyn;
    if (xd > att0) {
      // e^{−MΔ} depends on (Mb, maxDelay) only: memoised (identical value)
      if (Mb !== FM.kMb || maxDelay !== FM.kDelay) { FM.k = Math.exp(-Mb * maxDelay); FM.kMb = Mb; FM.kDelay = maxDelay; }
      const k = FM.k;
      const cap = 1 / ((1 + e1 * k) * (1 + e2 * k));
      if (xd > cap) xd = cap > att0 ? cap : att0;
    }
    att = att0 + (wDyn >= 1 ? 1 : wDyn > 0 ? wDyn : 0) * (xd - att0);
  }
  const sig = 1 - att;

  // --- attached branch
  const CLatt = (af.cl0 || 0) + CLa * (alpha + dAtt);
  const ind = surface.AR > 0 && surface.e > 0 ? 1 / (Math.PI * surface.e * surface.AR) : 0;
  const CDatt = cd0 + cdFlap + CLatt * CLatt * ind;
  const Cmatt = (af.cm0 || 0) + cmFlap;

  // --- flat-plate branch
  let ap = alpha + dAlphaPlate;
  if (ap > Math.PI || ap < -Math.PI) ap = Math.atan2(Math.sin(ap), Math.cos(ap));
  const s = Math.sin(ap), c = Math.cos(ap);
  const CN = (plateLen * cd90 * s) / (0.56 + 0.44 * Math.abs(s));
  const CLp = CN * c;
  const CDp = CN * s + cd0 * (1 + REV_DRAG_K * (1 - c)) * c * c;
  const xcp = 0.325 + (0.35 * Math.abs(ap)) / Math.PI;
  const Cmp = -CN * (xcp - 0.25);

  const o = out || {};
  o.CL = att * CLatt + sig * CLp;
  o.CD = att * CDatt + sig * CDp;
  o.Cm = att * Cmatt + sig * Cmp;
  o.sigma = sig;
  o.sigmaStatic = 1 - att0;
  o.att0 = att0;
  return o;
}

/**
 * Blend-centre angle α0 (rad, positive-α side) for which the blended C_L(α) of `surface` peaks at
 * exactly `clmax` (default surface.airfoil.clmax). Uses the surface's CLalpha, cl0, cd90, blendM.
 * The peak is searched over α ∈ [0, α0 + 10°] (the stall peak, not the post-stall plate hump).
 * Build-time helper (≈ 3·10³ coefficient evaluations, ~1 ms). Returns NaN if clmax is unreachable
 * (clmax ≤ cl0, or α0 would exceed 60°).
 */
export function stallAngleForCLmax(surface, clmax = surface.airfoil.clmax) {
  const peak = (a0) => {
    const s = { CLalpha: surface.CLalpha, AR: surface.AR, e: surface.e,
      airfoil: { ...surface.airfoil, alphaStall: a0, alphaStallNeg: surface.airfoil.alphaStallNeg || a0 } };
    const o = {};
    const f = (a) => liftingSurfaceCoeffs(a, 0, s, 0, o).CL;
    // coarse scan (0.5°) then golden-section refinement around the best sample
    const h = 0.5 * DEG;
    let best = -Infinity, aB = 0;
    for (let a = 0; a <= a0 + 10 * DEG; a += h) { const c = f(a); if (c > best) { best = c; aB = a; } }
    let a = Math.max(0, aB - h), b = aB + h;
    const g = 0.6180339887498949;
    let c1 = b - g * (b - a), c2 = a + g * (b - a), f1 = f(c1), f2 = f(c2);
    for (let k = 0; k < 25; k++) {
      if (f1 > f2) { b = c2; c2 = c1; f2 = f1; c1 = b - g * (b - a); f1 = f(c1); }
      else { a = c1; c1 = c2; f1 = f2; c2 = a + g * (b - a); f2 = f(c2); }
    }
    return Math.max(best, f1, f2);
  };
  if (!(clmax > (surface.airfoil.cl0 || 0))) return NaN;
  let lo = 1 * DEG, hi = 60 * DEG;
  if (!(peak(hi) >= clmax) || peak(lo) > clmax) return NaN;
  for (let k = 0; k < 30; k++) {
    const mid = 0.5 * (lo + hi);
    if (peak(mid) < clmax) lo = mid; else hi = mid;
  }
  return 0.5 * (lo + hi);
}

// ------------------------------------------------------------------------------------------------
// Pose

// Per-call panel axes after tilt + incidence, written into module scratch (no allocation).
const AX = { x0: 0, x1: 0, x2: 0, y0: 0, y1: 0, y2: 0, z0: 0, z1: 0, z2: 0,
  tilt: false, R: new Float64Array(9), px: 0, py: 0, pz: 0 };

function computeAxes(surface, servoPos, A) {
  let xa = surface.xAxis, za = surface.zAxis;
  let x0 = xa[0], x1 = xa[1], x2 = xa[2], z0 = za[0], z1 = za[1], z2 = za[2];
  A.tilt = false;
  const ts = surface.tiltServo;
  if (ts !== undefined && ts !== null && ts >= 0 && surface.hinge) {
    const d = servoPos ? servoPos[ts] || 0 : 0;
    const k = surface.hinge, R = A.R;
    const c = Math.cos(d), s = Math.sin(d), t = 1 - c;
    const kx = k[0], ky = k[1], kz = k[2];
    // Rodrigues rotation matrix R = cI + s[k]x + (1-c) k kᵀ
    R[0] = c + t * kx * kx;      R[1] = t * kx * ky - s * kz; R[2] = t * kx * kz + s * ky;
    R[3] = t * kx * ky + s * kz; R[4] = c + t * ky * ky;      R[5] = t * ky * kz - s * kx;
    R[6] = t * kx * kz - s * ky; R[7] = t * ky * kz + s * kx; R[8] = c + t * kz * kz;
    const nx0 = R[0] * x0 + R[1] * x1 + R[2] * x2, nx1 = R[3] * x0 + R[4] * x1 + R[5] * x2,
      nx2 = R[6] * x0 + R[7] * x1 + R[8] * x2;
    const nz0 = R[0] * z0 + R[1] * z1 + R[2] * z2, nz1 = R[3] * z0 + R[4] * z1 + R[5] * z2,
      nz2 = R[6] * z0 + R[7] * z1 + R[8] * z2;
    x0 = nx0; x1 = nx1; x2 = nx2; z0 = nz0; z1 = nz1; z2 = nz2;
    const pv = surface.pivot || [0, 0, 0];
    A.px = pv[0]; A.py = pv[1]; A.pz = pv[2];
    A.tilt = d !== 0;
  }
  // span axis y = z × x
  const y0 = z1 * x2 - z2 * x1, y1 = z2 * x0 - z0 * x2, y2 = z0 * x1 - z1 * x0;
  const inc = surface.incidence || 0;
  if (inc) {
    const ci = Math.cos(inc), si = Math.sin(inc);
    const xi0 = x0 * ci - z0 * si, xi1 = x1 * ci - z1 * si, xi2 = x2 * ci - z2 * si;
    const zi0 = z0 * ci + x0 * si, zi1 = z1 * ci + x1 * si, zi2 = z2 * ci + x2 * si;
    x0 = xi0; x1 = xi1; x2 = xi2; z0 = zi0; z1 = zi1; z2 = zi2;
  }
  A.x0 = x0; A.x1 = x1; A.x2 = x2; A.y0 = y0; A.y1 = y1; A.y2 = y2; A.z0 = z0; A.z1 = z1; A.z2 = z2;
  return A;
}

/**
 * Pose of strip `stripIndex` after tilt-servo rotation and incidence (body frame).
 * @returns { pos, xAxis, yAxis, zAxis }  (new arrays; for renderer/controller use)
 */
export function stripPose(surface, stripIndex, servoPos) {
  const A = computeAxes(surface, servoPos, { R: new Float64Array(9) });
  const p0 = surface.strips[stripIndex].pos;
  let pos = [p0[0], p0[1], p0[2]];
  const ts = surface.tiltServo;
  if (ts !== undefined && ts !== null && ts >= 0 && surface.hinge) {
    const d = servoPos ? servoPos[ts] || 0 : 0;
    if (d) pos = rotateAboutPivot(pos, surface.pivot || [0, 0, 0], surface.hinge, d);
  }
  return { pos, xAxis: [A.x0, A.x1, A.x2], yAxis: [A.y0, A.y1, A.y2], zAxis: [A.z0, A.z1, A.z2] };
}

// ------------------------------------------------------------------------------------------------
// Forces

let scrDelta = new Float64Array(64);   // Σ τ δ per strip
let scrTauW = new Float64Array(64);    // Σ τ |δ| per strip
let scrW = new Float64Array(64);       // Σ |δ| per strip
let scrTau1 = new Float64Array(64);    // τ of the first active flap on the strip
let scrMixed = new Uint8Array(64);     // 1 if flaps of different τ are active on the strip
const COEF = { CL: 0, CD: 0, Cm: 0, sigma: 0, sigmaStatic: 0, att0: 1 };
const ZERO3 = [0, 0, 0];
const RP = [0, 0, 0];                  // scratch point passed to washAt (callee must not retain it)
const SPAN = [0, 0, 0];                // scratch strip half-span vector passed to washAt (E10 swirl; not retained)

/**
 * Aerodynamic force and moment of one Surface (body frame, moment about the CG).
 * @param surface Surface (SPEC §2.1)
 * @param ctx { vBody, omega, windBody, rho, servoPos, washAt, alphaWing, sigmaWing } (+ optional servoRate, hingeM and the
 *            F15 aerodynamic states ds, dsOff, dwOff, dwArm: see header)
 * @param details optional array; details[i] receives { pos, alpha, CL, CD, Cm, sigma, sigmaStatic, xSep, q, V, F } per strip
 * @param out optional result record { F:[3], M:[3] } to fill and return instead of a new object (allocation-free use by
 *            the plant's stage evaluations; its arrays are overwritten by the next call with the same record)
 * @returns { F:[3], M:[3], alphaMean, sigmaMean, eps, epsQS }  (alphaMean/sigmaMean: area-weighted, w/o downwash —
 *          handy as ctx.alphaWing / ctx.sigmaWing for downstream surfaces; eps / epsQS: downwash angle used / quasi-steady)
 *          ctx.noAlphaMean === true skips alphaMean (NaN then; the plant's force sums never read it: one sqrt per strip and
 *          one atan2 per call saved, every other output unchanged)
 */
export function surfaceForces(surface, ctx, details, out) {
  const strips = surface.strips;
  const n = strips.length;
  const wantMean = ctx.noAlphaMean !== true;
  const rho = ctx.rho;
  const eta = surface.eta >= 0 ? surface.eta : 1;   // η = 0 is honoured (blanked surface); missing → 1
  const vb = ctx.vBody || ZERO3, om = ctx.omega || ZERO3, wb = ctx.windBody || ZERO3;
  const servoPos = ctx.servoPos;
  const washFrom = surface.washFrom === undefined ? 'all' : surface.washFrom;
  const washAt = washFrom === 'none' ? null : ctx.washAt;

  const A = computeAxes(surface, servoPos, AX);
  const { x0, x1, x2, y0, y1, y2, z0, z1, z2 } = A;
  const R = A.R, tilt = A.tilt, px = A.px, py = A.py, pz = A.pz;
  // hinge velocity δ̇ k × (r − pivot) of a tilting surface (F06)
  let hr = 0, hkx = 0, hky = 0, hkz = 0, hpx = 0, hpy = 0, hpz = 0;
  {
    const ts = surface.tiltServo;
    if (ctx.servoRate && ts !== undefined && ts !== null && ts >= 0 && surface.hinge) {
      hr = ctx.servoRate[ts] || 0;
      if (hr) {
        const k = surface.hinge, pv = surface.pivot || ZERO3;
        hkx = hr * k[0]; hky = hr * k[1]; hkz = hr * k[2]; hpx = pv[0]; hpy = pv[1]; hpz = pv[2];
      }
    }
  }

  // F15 aerodynamic states (see header): separation lag per strip, downwash lag per surface
  const ds = ctx.ds || null;
  const dsOff = ds && ctx.dsOff >= 0 ? ctx.dsOff : -1;
  const dsInit = ds ? ds.init || null : null, dsDot = ds ? ds.dot || null : null;
  const dsX = ds ? ds.x : null, dsBase = ds ? ds.base || 0 : 0;
  const vLow = ds && ds.vLow > 0 ? ds.vLow : DYN_STALL_DEFAULTS.vLow;
  const tauMin = ds && ds.tauMin > 0 ? ds.tauMin : DYN_STALL_DEFAULTS.tauMin;
  const dsT1 = ds && ds.T1 >= 0 ? ds.T1 : DYN_STALL_DEFAULTS.T1, dsT2 = ds && ds.T2 >= 0 ? ds.T2 : DYN_STALL_DEFAULTS.T2;
  const dsMaxDelay = ds && ds.maxDelay >= 0 ? ds.maxDelay : DYN_STALL_DEFAULTS.maxDelay;
  const vLow2 = vLow * vLow, vLow4 = vLow2 * vLow2;

  // downwash angle (same for every strip of this surface)
  let cE = 1, sE = 0, epsUsed = 0, epsQS = 0;
  if (surface.downwash) {
    const dw = surface.downwash;
    const sw = ctx.sigmaWing || 0;
    // The downwash ANGLE is undefined at zero airspeed (α_w = atan2(w, u) of a vanishing free stream swings through ±180°
    // under a 1 cm/s perturbation in hover), while the wing's induced downwash velocity ≈ V·ε vanishes there: ε is faded
    // to 0 below 2·vLow with a compact C¹ ramp in V² (x = V²/(2 vLow)², f = x²(3 − 2x), f ∝ V⁴ at hover, f = 1 at and above
    // 2 m/s: the textbook (1 − σ_w)(ε0 + dε/dα·α_w) holds unchanged at every flight speed), so the static model, its
    // linearisation and the downwash-lag state are smooth in hover (G15 hover time-domain check: the lag state followed the
    // swinging α_w).
    const gx = vb[0] - wb[0], gy = vb[1] - wb[1], gz = vb[2] - wb[2], xF = (gx * gx + gy * gy + gz * gz) / (4 * vLow2);
    const fade = xF >= 1 ? 1 : xF * xF * (3 - 2 * xF);
    const eps = fade * (1 - sw) * ((dw.eps0 || 0) + (dw.dEpsDAlpha || 0) * (ctx.alphaWing || 0));
    epsQS = eps; epsUsed = eps;
    const dwOff = ds && ctx.dwOff >= 0 ? ctx.dwOff : -1;
    if (dwOff >= 0) {
      if (dsInit) dsInit[dwOff] = eps;   // equilibrium (first step of a fresh state)
      else if (dsX) {
        // downwash lag (F15): ε̇ = (ε_qs − ε)/τ_d, τ_d = l_t / V_eff
        epsUsed = dsX[dsBase + dwOff];
        if (dsDot) {
          const fx = vb[0] - wb[0], fy = vb[1] - wb[1], fz = vb[2] - wb[2];
          const Ve = Math.sqrt(fx * fx + fy * fy + fz * fz + vLow2);
          let td = (ctx.dwArm > 0 ? ctx.dwArm : 0) / Ve;
          if (td < tauMin) td = tauMin;
          dsDot[dwOff] = (eps - epsUsed) / td;
        }
      }
    }
    if (epsUsed) { cE = Math.cos(epsUsed); sE = Math.sin(epsUsed); }
  }

  // flap angles per strip
  const flaps = surface.flaps;
  let anyFlap = false;
  if (flaps && flaps.length && servoPos) {
    if (scrDelta.length < n) {
      scrDelta = new Float64Array(2 * n); scrTauW = new Float64Array(2 * n); scrW = new Float64Array(2 * n);
      scrTau1 = new Float64Array(2 * n); scrMixed = new Uint8Array(2 * n);
    }
    for (let i = 0; i < n; i++) { scrDelta[i] = 0; scrTauW[i] = 0; scrW[i] = 0; scrMixed[i] = 0; }
    for (let f = 0; f < flaps.length; f++) {
      const fl = flaps[f];
      const d = (fl.gain === undefined ? 1 : fl.gain) * (servoPos[fl.servo] || 0);
      if (!d) continue;
      const tau = fl.tau, ad = Math.abs(d), list = fl.strips;
      for (let j = 0; j < list.length; j++) {
        const s = list[j];
        if (s < 0 || s >= n) continue;
        if (scrW[s] === 0) scrTau1[s] = tau; else if (tau !== scrTau1[s]) scrMixed[s] = 1;
        scrDelta[s] += tau * d; scrTauW[s] += tau * ad; scrW[s] += ad;
        anyFlap = true;
      }
    }
  }

  let Fx = 0, Fy = 0, Fz = 0, Mx = 0, My = 0, Mz = 0;
  let aSin = 0, aCos = 0, sigSum = 0, areaSum = 0;
  const p0 = om[0], q0 = om[1], r0 = om[2];

  for (let i = 0; i < n; i++) {
    const st = strips[i];
    let rx = st.pos[0], ry = st.pos[1], rz = st.pos[2];
    if (tilt) {
      const dx = rx - px, dy = ry - py, dz = rz - pz;
      rx = px + R[0] * dx + R[1] * dy + R[2] * dz;
      ry = py + R[3] * dx + R[4] * dy + R[5] * dz;
      rz = pz + R[6] * dx + R[7] * dy + R[8] * dz;
    }
    // V = v + ω×r − wind − wash   (free-stream part rotated by the wing downwash, see header)
    let Vx = vb[0] + q0 * rz - r0 * ry - wb[0];
    let Vy = vb[1] + r0 * rx - p0 * rz - wb[1];
    let Vz = vb[2] + p0 * ry - q0 * rx - wb[2];
    let wwx = 0, wwy = 0, wwz = 0;
    if (washAt) {
      RP[0] = rx; RP[1] = ry; RP[2] = rz;
      // 4th arg: a lifting-surface strip, its half-span vector (E10 slipstream swirl, averaged over the strip; if enabled)
      const hs = st.span > 0 ? 0.5 * st.span : 0;
      SPAN[0] = hs * y0; SPAN[1] = hs * y1; SPAN[2] = hs * y2;
      const ww = washAt(RP, washFrom, surface, hs > 0 ? SPAN : true);
      if (ww) { wwx = ww[0]; wwy = ww[1]; wwz = ww[2]; }
    }
    // the strip's own hinge motion is not free stream: added with the wash, after the downwash rotation
    if (hr) {
      const dx = rx - hpx, dy = ry - hpy, dz = rz - hpz;
      wwx -= hky * dz - hkz * dy; wwy -= hkz * dx - hkx * dz; wwz -= hkx * dy - hky * dx;
    }
    let uGeo, wGeo, u, w;                // *Geo: in-plane components without downwash (for alphaMean)
    if (sE !== 0) {
      uGeo = (Vx - wwx) * x0 + (Vy - wwy) * x1 + (Vz - wwz) * x2;
      wGeo = (Vx - wwx) * z0 + (Vy - wwy) * z1 + (Vz - wwz) * z2;
      const vx = Vx * cE + Vz * sE; Vz = Vz * cE - Vx * sE; Vx = vx;   // rotate free stream about ŷ_body
      Vx -= wwx; Vy -= wwy; Vz -= wwz;
      u = Vx * x0 + Vy * x1 + Vz * x2;
      w = Vx * z0 + Vy * z1 + Vz * z2;
    } else {
      Vx -= wwx; Vy -= wwy; Vz -= wwz;
      u = uGeo = Vx * x0 + Vy * x1 + Vz * x2;
      w = wGeo = Vx * z0 + Vy * z1 + Vz * z2;
    }
    const V2 = u * u + w * w;
    const area = st.area;
    const alpha = Math.atan2(w, u);

    let dEff = 0, tauS = 0;
    if (anyFlap && scrW[i] > 0) {
      dEff = scrDelta[i];
      // single flap (or equal-τ flaps): exact τ; genuinely mixed τ: |δ|-weighted mean, snapped to a
      // 1e-6 grid so the τ→(E, k_m) cache stays bounded and hot.
      tauS = scrMixed[i] ? Math.round((scrTauW[i] / scrW[i]) * 1e6) * 1e-6 : scrTau1[i];
    }
    if (dsOff >= 0 && dsX && !dsInit) {
      // separation-lag state (F15): x for the force, ẏ = (x0 − y)/τ2, ẋ = (y − x)/τ1
      const k = dsBase + dsOff + 2 * i;
      const V4 = V2 * V2;
      liftingSurfaceCoeffs(alpha, dEff, surface, tauS, COEF, dsX[k + 1] < 0 ? 0 : dsX[k + 1], V4 / (V4 + vLow4), dsMaxDelay);
      if (dsDot) {
        const cv = st.chord / Math.sqrt(V2 + vLow2);
        let t1 = dsT1 * cv, t2 = dsT2 * cv;
        if (t1 < tauMin) t1 = tauMin;
        if (t2 < tauMin) t2 = tauMin;
        dsDot[dsOff + 2 * i] = (COEF.att0 - dsX[k]) / t2;
        dsDot[dsOff + 2 * i + 1] = (dsX[k] - dsX[k + 1]) / t1;
      }
    } else {
      liftingSurfaceCoeffs(alpha, dEff, surface, tauS, COEF);
      if (dsOff >= 0 && dsInit) { dsInit[dsOff + 2 * i] = COEF.att0; dsInit[dsOff + 2 * i + 1] = COEF.att0; }
    }

    if (wantMean) {
      const G2 = sE !== 0 ? uGeo * uGeo + wGeo * wGeo : V2;
      if (G2 > 1e-24) { const iv = area / Math.sqrt(G2); aSin += iv * wGeo; aCos += iv * uGeo; }
    }
    sigSum += area * COEF.sigma; areaSum += area;

    const q = 0.5 * rho * V2 * eta;
    let fx = 0, fy = 0, fz = 0, mcx = 0, mcy = 0, mcz = 0;
    if (V2 > 1e-12) {
      const Vn = Math.sqrt(V2);
      const qs = (q * area) / Vn;
      const CL = COEF.CL, CD = COEF.CD;
      // F = qS (CL (w x̂ − u ẑ) + CD (−u x̂ − w ẑ)) / Vn
      const ax = CL * w - CD * u, az = -CL * u - CD * w;
      fx = qs * (ax * x0 + az * z0);
      fy = qs * (ax * x1 + az * z1);
      fz = qs * (ax * x2 + az * z2);
      const mc = q * area * st.chord * COEF.Cm;
      mcx = mc * y0; mcy = mc * y1; mcz = mc * y2;
    }
    Fx += fx; Fy += fy; Fz += fz;
    Mx += ry * fz - rz * fy + mcx;
    My += rz * fx - rx * fz + mcy;
    Mz += rx * fy - ry * fx + mcz;

    if (details) {
      let d = details[i];
      if (!d) d = details[i] = { pos: [0, 0, 0], F: [0, 0, 0] };
      if (!d.pos) d.pos = [0, 0, 0];
      if (!d.F) d.F = [0, 0, 0];
      d.pos[0] = rx; d.pos[1] = ry; d.pos[2] = rz;
      d.F[0] = fx; d.F[1] = fy; d.F[2] = fz;
      // the strip's own pitching moment (Cm·q·S·c about its reference point, body axes): output only, for free bodies
      if (!d.Mc) d.Mc = [0, 0, 0];
      d.Mc[0] = mcx; d.Mc[1] = mcy; d.Mc[2] = mcz;
      d.alpha = alpha; d.CL = COEF.CL; d.CD = COEF.CD; d.Cm = COEF.Cm; d.sigma = COEF.sigma;
      d.sigmaStatic = COEF.sigmaStatic;
      d.xSep = dsOff >= 0 && dsX && !dsInit ? dsX[dsBase + dsOff + 2 * i + 1] : NaN;
      d.q = q; d.V = Math.sqrt(V2);
    }
  }
  if (details && details.length > n) details.length = n;

  const alphaMean = !wantMean ? NaN : areaSum > 0 ? Math.atan2(aSin, aCos) : 0;
  if (out) {
    const oF = out.F, oM = out.M;
    oF[0] = Fx; oF[1] = Fy; oF[2] = Fz; oM[0] = Mx; oM[1] = My; oM[2] = Mz;
    out.alphaMean = alphaMean; out.sigmaMean = areaSum > 0 ? sigSum / areaSum : 0; out.eps = epsUsed; out.epsQS = epsQS;
    return out;
  }
  return {
    F: [Fx, Fy, Fz],
    M: [Mx, My, Mz],
    alphaMean,
    sigmaMean: areaSum > 0 ? sigSum / areaSum : 0,
    eps: epsUsed, epsQS,
  };
}

/**
 * Pose of drag body `b` at servo positions `servoPos` (see header, BODY DRAG): { pos (body frame), R (local → body
 * rotation, row-major Float64Array(9), or null = identity), delta }. Bodies without b.tiltServo ≥ 0 (or at δ = 0)
 * return their stored pos and R = null. `out` (optional) is filled and returned (allocation-free use).
 */
export function bodyPose(b, servoPos, out) {
  const o = out || { pos: [0, 0, 0], R: null, delta: 0 };
  const ts = b.tiltServo;
  const d = ts !== undefined && ts !== null && ts >= 0 && b.hinge && servoPos ? servoPos[ts] || 0 : 0;
  o.delta = d;
  if (!d) {
    o.pos[0] = b.pos[0]; o.pos[1] = b.pos[1]; o.pos[2] = b.pos[2]; o.R = null;
    return o;
  }
  const k = b.hinge, pv = b.pivot || ZERO3;
  const c = Math.cos(d), sn = Math.sin(d), t = 1 - c, kx = k[0], ky = k[1], kz = k[2];
  const R = o.R instanceof Float64Array ? o.R : new Float64Array(9);
  R[0] = c + t * kx * kx;      R[1] = t * kx * ky - sn * kz; R[2] = t * kx * kz + sn * ky;
  R[3] = t * kx * ky + sn * kz; R[4] = c + t * ky * ky;      R[5] = t * ky * kz - sn * kx;
  R[6] = t * kx * kz - sn * ky; R[7] = t * ky * kz + sn * kx; R[8] = c + t * kz * kz;
  const dx = b.pos[0] - pv[0], dy = b.pos[1] - pv[1], dz = b.pos[2] - pv[2];
  o.pos[0] = pv[0] + R[0] * dx + R[1] * dy + R[2] * dz;
  o.pos[1] = pv[1] + R[3] * dx + R[4] * dy + R[5] * dz;
  o.pos[2] = pv[2] + R[6] * dx + R[7] * dy + R[8] * dz;
  o.R = R;
  return o;
}

const BPOSE = { pos: [0, 0, 0], R: new Float64Array(9), delta: 0 };
const BP = [0, 0, 0];                  // scratch point passed to washAt for bodies (callee must not retain it)

/**
 * Parasite drag of bluff bodies (fuselage, booms, nacelles, gear, stopped props, ...) and the free (Munk) moment of
 * bodies that carry `munk` (see header).
 * DragBody = { name, pos (body, δ = 0 pose), CdA:[x,y,z] (m², local axes = body axes at δ = 0), washFrom?, munk?: { pitch, yaw } (m³),
 *              tiltServo?, pivot?, hinge? (attached to a tilt assembly), rotor? (parent rotor index, for washFrom 'own') }
 * ctx as surfaceForces (servoPos, servoRate, washAt, hingeM).
 * @returns { F:[3], M:[3] }
 */
export function bodyDragForces(bodies, ctx) {
  const rho = ctx.rho;
  const vb = ctx.vBody || ZERO3, om = ctx.omega || ZERO3, wb = ctx.windBody || ZERO3;
  const p0 = om[0], q0 = om[1], r0 = om[2];
  const servoPos = ctx.servoPos, servoRate = ctx.servoRate, hingeM = ctx.hingeM;
  let Fx = 0, Fy = 0, Fz = 0, Mx = 0, My = 0, Mz = 0;
  for (let i = 0; i < bodies.length; i++) {
    const b = bodies[i];
    const ts = b.tiltServo;
    const att = ts !== undefined && ts !== null && ts >= 0 && b.hinge;
    let rx = b.pos[0], ry = b.pos[1], rz = b.pos[2], R = null;
    if (att && servoPos && servoPos[ts]) {
      const ps = bodyPose(b, servoPos, BPOSE);
      rx = ps.pos[0]; ry = ps.pos[1]; rz = ps.pos[2]; R = ps.R;
    }
    let Vx = vb[0] + q0 * rz - r0 * ry - wb[0];
    let Vy = vb[1] + r0 * rx - p0 * rz - wb[1];
    let Vz = vb[2] + p0 * ry - q0 * rx - wb[2];
    if (att && servoRate && servoRate[ts]) {
      // hinge velocity δ̇ k × (r − pivot) (F06)
      const hr = servoRate[ts], hk = b.hinge, pv = b.pivot || ZERO3;
      const dx = rx - pv[0], dy = ry - pv[1], dz = rz - pv[2];
      Vx += hr * (hk[1] * dz - hk[2] * dy); Vy += hr * (hk[2] * dx - hk[0] * dz); Vz += hr * (hk[0] * dy - hk[1] * dx);
    }
    if (ctx.washAt && b.washFrom !== 'none') {
      BP[0] = rx; BP[1] = ry; BP[2] = rz;
      const ww = ctx.washAt(BP, b.washFrom === undefined ? 'all' : b.washFrom, b);
      if (ww) { Vx -= ww[0]; Vy -= ww[1]; Vz -= ww[2]; }
    }
    const Vn = Math.sqrt(Vx * Vx + Vy * Vy + Vz * Vz);
    const k = -0.5 * rho * Vn;
    // local-axis velocity (identity in the δ = 0 pose)
    let ux = Vx, uy = Vy, uz = Vz;
    if (R) {
      ux = R[0] * Vx + R[3] * Vy + R[6] * Vz;
      uy = R[1] * Vx + R[4] * Vy + R[7] * Vz;
      uz = R[2] * Vx + R[5] * Vy + R[8] * Vz;
    }
    const flx = k * b.CdA[0] * ux, fly = k * b.CdA[1] * uy, flz = k * b.CdA[2] * uz;
    let mlx = 0, mly = 0, mlz = 0;
    const mk = b.munk;
    if (mk) {
      const h = 0.5 * rho * ux;
      mly = h * (mk.pitch || 0) * uz;
      mlz = -h * (mk.yaw || 0) * uy;
    }
    let fx = flx, fy = fly, fz = flz, mfx = mlx, mfy = mly, mfz = mlz;
    if (R) {
      fx = R[0] * flx + R[1] * fly + R[2] * flz;
      fy = R[3] * flx + R[4] * fly + R[5] * flz;
      fz = R[6] * flx + R[7] * fly + R[8] * flz;
      mfx = R[0] * mlx + R[1] * mly + R[2] * mlz;
      mfy = R[3] * mlx + R[4] * mly + R[5] * mlz;
      mfz = R[6] * mlx + R[7] * mly + R[8] * mlz;
    }
    Fx += fx; Fy += fy; Fz += fz;
    Mx += ry * fz - rz * fy + mfx;
    My += rz * fx - rx * fz + mfy;
    Mz += rx * fy - ry * fx + mfz;
    if (att && hingeM) {
      // aerodynamic moment of the attached body about its own pivot (servo-load model, F22)
      const pv = b.pivot || ZERO3, dx = rx - pv[0], dy = ry - pv[1], dz = rz - pv[2], j = 3 * ts;
      hingeM[j] += dy * fz - dz * fy + mfx;
      hingeM[j + 1] += dz * fx - dx * fz + mfy;
      hingeM[j + 2] += dx * fy - dy * fx + mfz;
    }
  }
  return { F: [Fx, Fy, Fz], M: [Mx, My, Mz] };
}
