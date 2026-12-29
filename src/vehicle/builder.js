// Vehicle builder: design parameters (presets.js / schema.js) → VehicleModel (SPEC §3.1–3.3).
//
//   buildVehicle(params)                    -> VehicleModel
//   estimateStaticThrust(rotor, rho, opts)  -> { T, Omega, rpm, I, Qm, Pshaft, Pelec, CT, CQ, FM, limitedBy }
//   staticThrustToWeight(model, opts)       -> { TW, TWbalanced, perRotor, shares, Vbus, Ibus }
//   transportCheck(model)                   -> { ok, pieces, parts:[…], layers, stackHeight, summary, failures, … }
//
// FRAMES. All params are in the FRD design frame ("datum": origin at the (front) wing-root quarter-chord on
// the centreline). Everything is generated in the datum frame, the mass properties are computed there, and
// finally every position is shifted to the body frame (origin = CG): p_body = p_datum − cg_datum.
// Masses are placed in the servo δ = 0 geometry (tilt-rotors: hover pose; tilt-wing: cruise pose): model.mass /
// model.inertia / the body origin are those of the δ = 0 pose. Components that a tilt servo turns (motor + prop of a tilt
// rotor; panels, joints, flap servos, motors, mounts and ESCs of a tilting wing) carry `tiltServo` and are collected into
// model.assemblies (mass, CM and central inertia at δ = 0, pivot, hinge, inertia about the hinge line): the plant evaluates
// the pose-dependent CG, inertia and the relative momentum of the moving assemblies from them (physics audit F07,
// massprops.js poseMassProperties, physics/model.js). The tilt-servo housing + hardware ("tilt unit") sits at the pivot and
// is treated as part of the airframe. derived.cgShiftCruiseMm / cgPercentMACCruise give the cruise-pose CG; the static
// margin is evaluated at the cruise-pose CG (the neutral-point estimate already uses the cruise-pose propeller hubs).
// Drag bodies of tilting rotors (nacelles, hubs) carry tiltServo / pivot / hinge and their CdA in the δ = 0 pose (local
// axes, axial along the δ = 0 rotor axis): aero.js bodyDragForces moves and rotates them with the assembly (F05).
// Tilt servos carry `actuator` (TILT_SERVO_DEFAULT merged with params ….tilt.servo): the torque–speed–voltage servo model of
// physics/model.js (hinge moments, physics audit F22).
//
// LIFTING SURFACES (SPEC §2.1). Every wing half and every tail panel is its own Surface because aero.js uses a
// single (x̂, ẑ) frame per surface: dihedral Γ ⇒ right half ẑ = [0, sinΓ, cosΓ], left ẑ = [0, −sinΓ, cosΓ]
// (ŷ = ẑ × x̂ is then the outboard-and-up span direction of the right panel). Vertical fins use ẑ = +y.
// Strips: piecewise-linear chord, the half-span is divided into ≥ N uniform strips (wing default 10) plus extra
// breakpoints at every planform kink and every flap edge (points closer than 0.35 strip widths to a kink are
// dropped), so a flap covers whole strips and Σ strip area = true panel area (exact for linear taper).
// Strip area is the TRUE (in-plane) area, i.e. projected area / cos Γ.
//   3-D lift slope      C_Lα = lowSpeedCLalpha(A, c_lα,2D, Λ_c/2)            (Helmbold/DATCOM, aero.js)
//                       tan Λ_c/2 = tan Λ_c/4 − (1/A)(1 − λ)/(1 + λ)
//   zero-α lift         C_L0 = C_Lα · c_l0,2D / c_lα,2D                      (3-D cl0 as aero.js expects)
//   C_Lmax              = k_3D · c_lmax,2D · cos Λ_c/4  (k_3D ≈ 0.9: span loading / tip losses, Raymer §12.4)
//   stall blend α0      stallAngleForCLmax(surface, C_Lmax) so that the B&M-blended peak equals C_Lmax
//   C_D90               cd90FromAR(A) (Hoerner)
//   flap effectiveness  τ = flapTau(c_f/c) (thin-airfoil × Nelson's viscous factor, aero.js)
//   downwash at aft surfaces: ε = ε0 + dε/dα·α_w with the DATCOM near-field gradient (research 02 §4, see 4b),
//                       capped at the elliptic far-field 2 C_Lα,w /(π A_w);  ε0 = dε/dα · C_L0,w / C_Lα,w
//   Tail efficiency η: 0.95 twin-boom/V tails out of the fuselage wake, 0.90 on a tail boom (research 02 §5).
//
// NEUTRAL POINT & STATIC MARGIN (stick-fixed, research 02 §5 / Etkin & Reid ch. 2):
//   x_np = [ Σ_i a_i S_i η_i (1 − dε_i/dα) n_z,i² x_ac,i + Σ_p k_N A_p x_p + S c̄ Cmα_fus ] / [ Σ_i a_i S_i η_i (1 − dε_i/dα) n_z,i² + Σ_p k_N A_p ]
//   (x forward). n_z = ẑ·[0,0,1] = cos Γ projects a dihedral/V panel's lift slope onto the pitch plane (cos²Γ
//   law of V-tails); fins drop out. x_ac,i = area-weighted strip quarter-chord x.
//   Fuselage (Gilruth/Raymer eq. 16.25): Cmα_fus = K_f W_f² L_f /(S c̄) per deg, K_f from Raymer fig. 16.14 vs
//   the wing-root c/4 position in fuselage lengths. Propeller normal force of rotors that run in cruise
//   (Ribner): dN/dα ≈ k_N q A_disk with k_N = 0.09 /rad (rotor.js BEMT at the presets' cruise trims, J ≈ 0.55–0.67:
//   0.07–0.135 /rad; the simulation uses the actual H-force). Stopped lift rotors are ignored.
//   Lift-vector tilt / vertical offset (stability axes at the reference cruise V_REF = 17 m/s): with the surface at
//   (x, z) relative to the CG, a surface force normal/parallel to its LOCAL flow (α_loc = α_b − ε, ε = ε0 + ε'α_w)
//   gives ∂M/∂α = z ∂F_x/∂α − x ∂F_z/∂α with ∂F_x/∂α = L(1 − ε') + α_loc L_α − D_α, −∂F_z/∂α = L_α − α_loc L(1 − ε'),
//   so x_ac,i is replaced by x + z α_loc + [z (C_L,i(1 − ε') − ∂C_D,i/∂α) − x α_loc C_L,i(1 − ε')]/a_eff,i with
//   a_eff = a η (1 − ε'), ∂C_D/∂α = 2 C_L a_eff/(π e AR). C_L,i at V_REF from W (single lifting wing; tandem: moment
//   balance of the two wings about the CG; tails ≈ 0), α_b = (C_L,w − C_L0,w)/a_w − incidence − cruise tilt (no
//   slipstream: ≈ 1.5° high on the presets, ≈ 0.5 % MAC). A wing above the CG is
//   stabilising (≈ +2 % MAC per 5 cm on the presets; tilt-wing: +5 %). Without it the estimate was up to 7 % MAC
//   below the simulated dC_m/dC_L (tests/physics-model.test.js compares).
//   SM = (x_cg − x_np)/c̄ ;  CG %MAC = (x_LE,MAC − x_cg)/c̄ · 100.
//   Tandem (tilt-wing): S = S_front + S_rear, c̄ = area-weighted, the "MAC" for %MAC is an equivalent chord whose
//   quarter-chord sits at the area-weighted aerodynamic centre of the two wings.
//
// MASSES (research 05 §5.1, [M] rules, editable under params.structure): wing = areal·S·factor + joint·(panels−1),
// tail = areal·S, fuselage shell = areal·π√(WH)·L·0.8 + fixed, booms = linear·L + clamp, motor mount (fixed motors),
// ESC per rotor, tilt unit (servo + hardware + extra) per tilt servo, surface servo each, wiring + misc as a fixed
// fraction f of MTOW: m_wm = f/(1 − f)·m_known (closed form). Component shapes: wing/tail segments as thin plates
// in their own panel axes, booms as thin-walled tubes, fuselage as a box, everything small as a point.
//
// GROUND CONTACTS: static loads N_i from the minimum-norm solution of ΣN = W, Σ N r_i⊥ = W r_cg⊥ over the lowest
// contacts (along the resting gravity direction; nose-up for the tailsitter), k_i = N_i/δ_static (δ = 1.5 cm),
// c_i = 2 ζ √(k_i N_i / g) (ζ = 0.6, per-contact effective mass N_i/g).
//
// DRAG BODIES (research 06 §4 build-up, ×1.10 interference): fuselage CdA_x = C_f·FF·S_wet with the fully turbulent
// flat-plate C_f = 0.074 Re^−0.2 (Prandtl, Re at 17 m/s, floor = Blasius; D-G2: no laminar run), FF = 1 + 60/f³ + f/400
// (Raymer eq. 12.31, f = L/√(WH)); broadside CdA = 0.7·projected area; booms C_f·1.1·πdL axially and 1.1·dL
// across (sub-critical cylinder); motor nacelles; gear; misc (antennas, payload window, cooling).
// Stopped-blade drag is modelled by rotor.js, so only motors/hubs of stopped rotors appear here.
//
// STATIC THRUST (estimateStaticThrust): blade-element thrust with uniform momentum inflow for a constant-chord
// equivalent blade at the 0.75 R pitch (Leishman eq. 3.59):  C_T = (σ a /2)(θ_75/3 − λ/2), λ = √(C_T/2),
// θ_75 = atan(P/(2π·0.75R)) − α0, σ = N_b c_75/(πR); power from momentum theory with an assumed figure of merit
// C_Q = C_T^{3/2}/(√2 FM) (FM = 0.65 default); motor at full throttle: I = min((V − K_t Ω)/R_m, I_max),
// Q_m = K_t (I − I0) = Q_aero(Ω)  (bisection).  Calibration: 20×6.5 → C_T,prop = 0.065 (research 01 §2: 0.065);
// 16×10 → 0.113 (APC data ≈ 0.11). Bus voltage: mid-charge 3.6 V/cell minus pack sag (R_pack = S R_cell/P + 5 mΩ).
//
// TRANSPORT (SKY3-014): parts are enumerated from the params (wing split into wing.panels pieces, booms split at
// the wing, tail assemblies, fuselage incl. fixed pusher, pylon-fin assemblies, battery). A part passes the
// opening if its two smaller dimensions fit 995 × 515 mm, and the floor if its footprint fits 1065 × 945 mm
// (Carver's rectangle-in-rectangle condition, so long parts may lie diagonally) with height ≤ 515 mm. All parts
// are then packed flat by first-fit-decreasing into layers (shelf packing per layer); the stack must be ≤ 515 mm.
//
// WASHOUT: wing.washout (rad, tip incidence relative to the root; < 0 = washout) twists the panel linearly from the
// centre-section edge to the tip; a twisted half is split into one sub-surface per twisted strip (see wing loop).
//
// LIMITATIONS: twist is piecewise constant per strip; fuselage lift and side force not
// modelled (only its pitch-stability term in the NP estimate); boom/nacelle destabilising terms ignored; tail
// vertical position not used in the downwash; inertia of tilting masses frozen at δ = 0.

import { DEG, G0, clamp, vAdd, vSub, vScale, vCross, vDot, vNorm, vNormalize, rodrigues, rotateAboutPivot, m3Inverse, interp1, solveLinear } from '../core/math.js';
import { lowSpeedCLalpha, cd90FromAR, flapTau, stallAngleForCLmax, bodyPose } from '../physics/aero.js';
import { applyParts } from './parts.js';
import { computeMassProperties, poseMassProperties, componentInertia } from './massprops.js';

// ------------------------------------------------------------------------------------------ constants
const RHO0 = 1.225;
const NU_AIR = 1.46e-5;          // kinematic viscosity, ISA sea level (m²/s)
const V_REF = 17;                // reference cruise speed for skin-friction Reynolds numbers (m/s)
const INTERFERENCE = 1.10;
// Body skin friction is taken FULLY TURBULENT (D-G2, docs/PARAMETER_SET.md): no laminar run on a hand-built pod with hatches
// and a payload window, or on booms with motor clamps (Raymer §12.5.3: even a carefully built composite airframe keeps only
// ≈ 20–35 % laminar flow on the fuselage). Was the transitional C_f with laminar flow up to Re_x = 5·10⁵ (A = 1742).
const BODY_CF_LAMINAR_A = 0;
const K_PROP_NORMAL = 0.09;      // propeller normal-force slope per disk area (1/rad), BEMT at cruise J (see §12)
export const TRUNK = { openingW: 0.995, openingH: 0.515, floorL: 1.065, floorW: 0.945, height: 0.515 };
const SERVO_SURF_DEFAULT = { rate: 400 * DEG, tau: 0.03 };
const kvToKt = (Kv) => 60 / (2 * Math.PI * Kv);

// Raymer fig. 16.14 (Gilruth): fuselage pitching-moment factor K_f vs wing-root c/4 position / fuselage length.
const KF_X = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7];
const KF_Y = [0.0045, 0.0065, 0.010, 0.016, 0.025, 0.040, 0.060];

// rotor.js blade calibration (duplicated here so the builder does not depend on rotor.js internals; keep in sync)
const BLADE_STYLE = {
  carbon: { chordRatio75: 0.1175, taper: 0.43, cd0Ref: 0.0213, cd2: 0.05 },
  apcE: { chordRatio75: 0.1285, taper: 0.16, cd0Ref: 0.0257, cd2: 0.07 },
};

// ------------------------------------------------------------------------------------------ small helpers
/**
 * Aerodynamic model options (params.aero, all optional; physics audit F15): dynamicStall (separation-lag states,
 * default true), downwashLag (tail downwash lag l_t/V, default true), flapStall (flap-dependent stall window, default
 * true), dsT1 / dsT2 (separation relaxation / input-lag times in convective times c/V, default 3 / 1), dsMaxDelay (rad,
 * bound of the dynamic-stall delay, default 15°). The defaults are the published-range centre values argued in the
 * aero.js header; false switches give the quasi-steady model for model-form sensitivity studies.
 */
export const AERO_DEFAULTS = Object.freeze({ dynamicStall: true, downwashLag: true, flapStall: true, dsT1: 3.0, dsT2: 1.0, dsMaxDelay: 15 * DEG });
// slipstreamSwirl (placement-study E10, default OFF, sensitivity only): the rotor slipstream seen by lifting-surface strips
// carries the swirl of the rotor torque (physics/rotor.js header "SWIRL"). Only written into model.aero when switched on, so
// models built without it are unchanged.
function aeroOptions(pa) {
  const a = pa && typeof pa === 'object' ? pa : {};
  const bool = (v, d) => (typeof v === 'boolean' ? v : d);
  const o = {
    dynamicStall: bool(a.dynamicStall, AERO_DEFAULTS.dynamicStall), downwashLag: bool(a.downwashLag, AERO_DEFAULTS.downwashLag),
    flapStall: bool(a.flapStall, AERO_DEFAULTS.flapStall),
    dsT1: Math.max(0, num(a.dsT1, AERO_DEFAULTS.dsT1)), dsT2: Math.max(0, num(a.dsT2, AERO_DEFAULTS.dsT2)),
    dsMaxDelay: Math.max(0, num(a.dsMaxDelay, AERO_DEFAULTS.dsMaxDelay)),
  };
  if (a.slipstreamSwirl === true) o.slipstreamSwirl = true;
  return o;
}
/** Drag area of drag body b for a flow along body x at servo positions `servo` (attached bodies turned, F05). */
function bodyAxialCdA(b, servo) {
  const R = bodyPose(b, servo).R;
  return R ? R[0] * R[0] * b.CdA[0] + R[1] * R[1] * b.CdA[1] + R[2] * R[2] * b.CdA[2] : b.CdA[0];
}
const deepCopy = (o) => (o === undefined ? undefined : JSON.parse(JSON.stringify(o)));
const num = (v, d) => (typeof v === 'number' && Number.isFinite(v) ? v : d);
const mirrorY = (p) => [p[0], -p[1], p[2]];
const fmtmm = (m) => `${Math.round(m * 1000)}`;

function surfaceAeroCacheKey(o) {
  return [o.CLalpha, o.AR, o.e, o.cl0, o.cd90, o.clmax].map((v) => v.toFixed(6)).join('|');
}
const STALL_CACHE = new Map();
function stallAngle(CLalpha, AR, e, airfoil) {
  const key = surfaceAeroCacheKey({ CLalpha, AR, e, cl0: airfoil.cl0, cd90: airfoil.cd90, clmax: airfoil.clmax });
  let a = STALL_CACHE.get(key);
  if (a === undefined) {
    a = stallAngleForCLmax({ CLalpha, AR, e, airfoil: { ...airfoil } }, airfoil.clmax);
    // fallback: linear estimate + the ≈2.5° the blend peaks below α0 (aero.js note)
    if (!Number.isFinite(a)) a = Math.max(6 * DEG, (airfoil.clmax - airfoil.cl0) / Math.max(CLalpha, 0.5) + 2.5 * DEG);
    if (STALL_CACHE.size > 512) STALL_CACHE.clear();
    STALL_CACHE.set(key, a);
  }
  return a;
}

/**
 * Aerodynamic data of a lifting surface from its 2-D airfoil (see header).
 * af2D = { cl0, cla, clmax, cd0, cm0 }.
 */
function surfaceAero(AR, af2D, { sweepC2 = 0, sweepC4 = 0, clmaxFactor = 0.9, e = 0.8, ARlift } = {}) {
  const ARl = ARlift ?? AR;
  const cla2 = num(af2D.cla, 2 * Math.PI);
  const CLalpha = lowSpeedCLalpha(ARl, cla2, sweepC2);
  const cl0 = (CLalpha * num(af2D.cl0, 0)) / cla2;
  const clmax = Math.max(cl0 + 0.2, clmaxFactor * num(af2D.clmax, 1.2) * Math.cos(sweepC4));
  const airfoil = { cl0, clmax, cd0: num(af2D.cd0, 0.01), cm0: num(af2D.cm0, 0), cd90: cd90FromAR(AR), alphaStall: 0 };
  airfoil.alphaStall = stallAngle(CLalpha, ARl, e, airfoil);
  return { AR: ARl, e, CLalpha, airfoil };
}

/**
 * Strips along a panel of length L (measured along the span direction). chordAt(s), c4At(s) describe the
 * planform; kinks are the s-values of chord-slope breaks and flap edges. Returns strips with s0/s1 metadata.
 */
function genStrips(L, n, kinks, chordAt, c4At) {
  const pts = [0, L];
  for (const k of kinks) if (k > 1e-6 && k < L - 1e-6 && pts.every((p) => Math.abs(p - k) > 1e-6)) pts.push(k);
  const h = L / n, tol = 0.35 * h;
  const imp = pts.slice();
  for (let k = 1; k < n; k++) {
    const s = k * h;
    if (imp.every((p) => Math.abs(p - s) > tol)) pts.push(s);
  }
  pts.sort((a, b) => a - b);
  const strips = [];
  for (let i = 0; i + 1 < pts.length; i++) {
    const s0 = pts[i], s1 = pts[i + 1], ds = s1 - s0;
    const c0 = chordAt(s0), c1 = chordAt(s1);
    const area = (ds * (c0 + c1)) / 2;
    const sm = 0.5 * (s0 + s1);
    strips.push({ pos: c4At(sm), area, chord: area / ds, span: ds, s0, s1 });
  }
  return strips;
}

/** Linear-taper segments of a piecewise-linear chord distribution between consecutive kinks. */
function segmentsOf(L, kinks, chordAt, c4At) {
  const pts = [0, ...kinks.filter((k) => k > 1e-6 && k < L - 1e-6), L].sort((a, b) => a - b);
  const segs = [];
  for (let i = 0; i + 1 < pts.length; i++) {
    const s0 = pts[i], s1 = pts[i + 1];
    segs.push({ s0, s1, c0: chordAt(s0), c1: chordAt(s1), p0: c4At(s0), p1: c4At(s1) });
  }
  return segs;
}

/** Mean aerodynamic chord and area of linear-taper segments: c̄ = ∫c² ds / ∫c ds. */
function macOfSegments(segs) {
  let A = 0, C2 = 0;
  for (const g of segs) {
    const l = g.s1 - g.s0;
    A += (l * (g.c0 + g.c1)) / 2;
    C2 += (l * (g.c0 * g.c0 + g.c0 * g.c1 + g.c1 * g.c1)) / 3;
  }
  return { area: A, mac: A > 0 ? C2 / A : 0 };
}

/** Blade parameters for rotor.js (style defaults mirror rotor.js defaultBladeGeometry; explicit values win). */
function bladeFor(pr) {
  const st = BLADE_STYLE[pr.style] ? pr.style : 'carbon';
  const d = BLADE_STYLE[st];
  const R = pr.D / 2;
  const chordRatio75 = num(pr.chordRatio75, d.chordRatio75);
  const Re75 = (0.75 * 90 * chordRatio75 * R) / (1.789e-5 / 1.225);
  return {
    style: st,
    chordRatio75,
    taper: num(pr.taper, d.taper),
    cla: num(pr.cla, 6.2),
    alpha0: num(pr.alpha0, -4 * DEG),
    cd0: num(pr.cd0, d.cd0Ref * Math.pow(clamp(Re75, 2e4, 1e6) / 1e5, -0.3)),
    cd2: num(pr.cd2, d.cd2),
    clCdMin: 0.3,
    clmax: num(pr.clmax, 1.35),
    cd90: 1.6,
  };
}

/** Transitional flat-plate skin friction (Prandtl–Schlichting, x_tr at Re 5·10⁵), floored at Blasius. */
function skinFriction(Re) {
  const r = Math.max(Re, 1e4);
  return Math.max(1.328 / Math.sqrt(r), 0.074 / Math.pow(r, 0.2) - BODY_CF_LAMINAR_A / r);
}

/** x = argmin |A x − b|² + μ|x|² (A: m×n rows); μ scaled to the problem (min-norm when under-determined). */
function dampedLS(A, b, mu = 1e-10) {
  const n = A[0].length;
  const AtA = [];
  let tr = 0;
  for (let i = 0; i < n; i++) {
    AtA.push(new Array(n).fill(0));
    for (let j = 0; j < n; j++) for (let k = 0; k < A.length; k++) AtA[i][j] += A[k][i] * A[k][j];
    tr += AtA[i][i];
  }
  const d = mu * (tr / n + 1e-12);
  for (let i = 0; i < n; i++) AtA[i][i] += d;
  const Atb = new Array(n).fill(0);
  for (let i = 0; i < n; i++) for (let k = 0; k < A.length; k++) Atb[i] += A[k][i] * b[k];
  return solveLinear(AtA, Atb);
}

// ------------------------------------------------------------------------------------------ servo registry
// Tilt-servo actuator (physics audit F22; physics/model.js stepServos): linear DC-motor torque–speed line at the servo
// output, τ = τ_stall (V/V_nom)(1 − ω/ω_nl(V)), ω_nl ∝ V, through a linkage of ratio N (servo-output radians per hinge
// radian) and efficiency η: at the hinge τ_stall,h = N η τ_stall, ω_nl,h = ω_nl / N. Current I = I_idle + (I_stall − I_idle)
// |τ|/τ_stall. Defaults: a representative ≈ 80 g high-torque HV digital servo (the builder's default tilt-servo mass,
// structure.tiltServo = 0.081 kg) driving the nacelle directly (N = 1): published data for that class are ≈ 30–50 kg·cm
// (2.9–4.9 N·m) stall torque and 0.10–0.17 s/60° at 7.4 V; the default takes the lower-middle of that range (35 kg·cm,
// 0.14 s/60° ⇒ 7.5 rad/s), a 7.4 V BEC supply (servo power is not drawn from the propulsion bus model) and 5 A stall
// current. REPLACE with the selected servo's datasheet (params ….tilt.servo, schema 'Transition').
export const TILT_SERVO_DEFAULT = Object.freeze({
  model: 'generic 80 g high-torque HV digital servo', stallTorque: 3.43, noLoadSpeed: 7.5, Vnom: 7.4, supplyV: 7.4,
  stallCurrent: 5.0, idleCurrent: 0.15, linkageRatio: 1, efficiency: 0.9,
});
function tiltActuator(spec) {
  const a = { ...TILT_SERVO_DEFAULT };
  if (spec && typeof spec === 'object') {
    if (typeof spec.model === 'string') a.model = spec.model;
    for (const k of ['stallTorque', 'noLoadSpeed', 'Vnom', 'supplyV', 'stallCurrent', 'idleCurrent', 'linkageRatio', 'efficiency']) if (num(spec[k], 0) > 0) a[k] = spec[k];
    if (!(num(spec.supplyV, 0) > 0) && num(spec.Vnom, 0) > 0) a.supplyV = a.Vnom;
  }
  a.efficiency = Math.min(1, a.efficiency);
  return a;
}

function servoRegistry() {
  const list = [];
  const byName = new Map();
  return {
    list,
    add(def) {
      const s = {
        name: def.name, kind: def.kind, min: def.min, max: def.max, rate: def.rate, tau: def.tau,
        init: def.init ?? 0, allocate: def.allocate ?? def.kind === 'surface', rotors: [], surfaces: [],
      };
      if (def.kind === 'tilt') { s.hoverAngle = def.hoverAngle ?? 0; s.cruiseAngle = def.cruiseAngle ?? s.hoverAngle; s.actuator = tiltActuator(def.actuator); }
      if (def.label) s.label = def.label;
      byName.set(def.name, list.length);
      list.push(s);
      return list.length - 1;
    },
    idx: (name) => (byName.has(name) ? byName.get(name) : -1),
  };
}

// ------------------------------------------------------------------------------------------ param defaults
const DEFAULT_STRUCTURE = {
  wingAreal: 1.25, wingJoint: 0.06, wingFactor: 1.0, tailAreal: 0.80, fuselageAreal: 0.75, fuselageFixed: 0.08,
  boomLinear: 0.105, boomClamp: 0.05, motorMount: 0.03, esc: 0.055, surfaceServo: 0.036,
  tiltServo: 0.081, tiltHardware: 0.070, tiltExtra: 0,
};
const DEFAULT_MASS = { payload: 1.5, avionics: 0.554, gear: 0.18, wiringFrac: 0.04, miscFrac: 0.02, extra: 0, extraX: 0 };
/**
 * Cross-shaft of a shared (collective) tilt servo, rotors.<g>.crossShaft (placement-study E5; every field optional).
 * Geometry: a tube on the hinge line from pivot to pivot (length L), optionally inside a fixed streamlined fairing.
 * Mass (kg): tube ρ·π/4·(d² − (d − 2·wall)²)·(L + extraLength) (CFRP 1550 kg/m³, Ø12 × 1 mm ⇒ 0.054 kg/m), + bearings ×
 *   bearingMass, + one crank per hinge (crankMass), + the field coupling (the shaft is split at the centre line for transport),
 *   + the fairing (fairingAreal × 2·chord·L), + the servo up-size for the doubled hinge moment (servoUpsize); the second tilt
 *   servo is not built at all. The defaults reproduce the placement plan's itemised stand-in (§3.1 #10: 0.046 + 0.024 + 0.030
 *   + 0.040 + 0.015 − 0.081 + 0.030 = +0.104 kg net with a 60 mm fairing).
 * Drag (m², body axes, one body per E1 segment): x (cruise) = fairingCdA if > 0, else 0.1·thickness·L faired / 1.1·d·L bare;
 *   z (broadside to the hover wash) = 1.2·fairingChord·L faired, 1.1·d·L bare; y (along the shaft) = skin friction.
 */
export const CROSS_SHAFT_DEFAULT = Object.freeze({
  diameter: 0.012, wall: 0.001, density: 1550, extraLength: 0.04, bearings: 4, bearingMass: 0.006, crankMass: 0.015,
  coupling: true, couplingMass: 0.015, fairingChord: 0, fairingThickness: 0, fairingCdA: 0, fairingAreal: 0.41, servoUpsize: 0.030,
});

function normalize(params) {
  const p = deepCopy(params) || {};
  p.mass = { ...DEFAULT_MASS, ...(p.mass || {}) };
  p.structure = { ...DEFAULT_STRUCTURE, ...(p.structure || {}) };
  p.servo = { surfaceRate: SERVO_SURF_DEFAULT.rate, surfaceTau: SERVO_SURF_DEFAULT.tau, ...(p.servo || {}) };
  p.rotors = p.rotors || {};
  p.gear = { deflection: 0.015, zeta: 0.6, mu: 0.5, extra: [], ...(p.gear || {}) };
  p.avionics = { x: 0.3, z: 0.04, powerW: 30, ...(p.avionics || {}) };
  p.payload = { x: 0, z: 0.07, bay: [0.32, 0.2, 0.12], ...(p.payload || {}) };
  p.transition = p.transition || {};
  p.control = p.control || {};
  if (!p.wing) throw new Error('buildVehicle: params.wing is required');
  if (!p.fuselage) throw new Error('buildVehicle: params.fuselage is required');
  if (!p.battery) throw new Error('buildVehicle: params.battery is required');
  return p;
}

// ------------------------------------------------------------------------------------------ wing geometry
/** Planform functions of a wing half (side = +1 right, −1 left). */
function wingHalfGeom(w, side) {
  const G = num(w.dihedral, 0), cG = Math.cos(G), sG = Math.sin(G);
  const tL = Math.tan(num(w.sweepC4, 0));
  const bh = w.span / 2;
  const yc = clamp(num(w.centerSpan, 0) / 2, 0, bh * 0.98);
  const cr = w.rootChord, ct = num(w.tipChord, cr);
  const chordY = (y) => (y <= yc ? cr : cr + ((ct - cr) * (y - yc)) / (bh - yc));
  const L = bh / cG;
  const chordAt = (s) => chordY(s * cG);
  const c4At = (s) => { const y = s * cG; return [num(w.x, 0) - tL * y, side * y, num(w.z, 0) - s * sG]; };
  const kinks = yc > 1e-6 ? [yc / cG] : [];
  const xAxis = [1, 0, 0], zAxis = [0, side * sG, cG];
  const yAxis = vCross(zAxis, xAxis);
  return { G, cG, sG, tL, bh, yc, cr, ct, chordY, L, chordAt, c4At, kinks, xAxis, zAxis, yAxis, side };
}

/** Projected + true area, span, AR, MAC of a (two-half) wing; also the overall taper and sweeps. */
function wingStats(w) {
  const h = wingHalfGeom(w, 1);
  const segs = segmentsOf(h.L, h.kinks, h.chordAt, h.c4At);
  const { area, mac } = macOfSegments(segs);
  const Strue = 2 * area, Sproj = Strue * h.cG;
  const AR = (w.span * w.span) / Sproj;
  const lam = h.ct / h.cr;
  const tanC2 = Math.tan(num(w.sweepC4, 0)) - ((1 - lam) / (1 + lam)) / AR;
  return { half: h, segs, Strue, Sproj, AR, mac, lam, sweepC2: Math.atan(tanC2), sweepC4: num(w.sweepC4, 0) };
}

// ------------------------------------------------------------------------------------------ main builder
/**
 * Build a complete VehicleModel from design params (deterministic, no rotor tables).
 * @param {object} params preset-like parameter object (see presets.js)
 * @returns {object} VehicleModel (SPEC §3.1)
 */
export function buildVehicle(params) {
  const p = normalize(params);
  const st = p.structure;
  const servos = servoRegistry();
  const surfRate = num(p.servo.surfaceRate, SERVO_SURF_DEFAULT.rate), surfTau = num(p.servo.surfaceTau, SERVO_SURF_DEFAULT.tau);
  const addSurfServo = (name, max, label, allocate = true) => servos.add({ name, kind: 'surface', min: -max, max, rate: surfRate, tau: surfTau, init: 0, allocate, label });

  const wings = [{ key: 'wing', w: p.wing, group: 'wing' }];
  if (p.rearWing) wings.push({ key: 'rearWing', w: p.rearWing, group: 'rearwing' });
  const tail = p.tail || { type: 'none' };

  // ---- 1. servos (order: wing surfaces, rear wing surfaces, tail surfaces, wing tilts, rotor tilts)
  for (const W of wings) {
    const w = W.w, pre = W.group === 'wing' ? '' : 'rear-';
    if (w.aileron) { const lab = w.aileron.label || 'aileron'; W.ailL = addSurfServo(`${pre}${lab}-L`, num(w.aileron.max, 20 * DEG), lab); W.ailR = addSurfServo(`${pre}${lab}-R`, num(w.aileron.max, 20 * DEG), lab); }
    if (w.flap) { const lab = w.flap.label || 'flap'; W.flapL = addSurfServo(`${pre}${lab}-L`, num(w.flap.max, 30 * DEG), lab); W.flapR = addSurfServo(`${pre}${lab}-R`, num(w.flap.max, 30 * DEG), lab); }
  }
  const tailServo = {};
  const tmax = num(tail.max, 25 * DEG);
  if (tail.type === 'H' || tail.type === 'conventional') {
    if (num(tail.area, 0) > 0 && num(tail.elevatorChord, 0) > 0) tailServo.elevator = addSurfServo('elevator', tmax, 'elevator');
    if (num(tail.finArea, 0) > 0 && num(tail.rudderChord, 0) > 0) tailServo.rudder = addSurfServo('rudder', tmax, 'rudder');
  } else if (tail.type === 'V' || tail.type === 'invV') {
    if (num(tail.elevatorChord, 0) > 0) { tailServo.rvL = addSurfServo('ruddervator-L', tmax, 'ruddervator'); tailServo.rvR = addSurfServo('ruddervator-R', tmax, 'ruddervator'); }
  } else if (tail.type === 'fin' || tail.type === 'rearTipFins') {
    if (num(tail.rudderChord, 0) > 0) tailServo.rudder = addSurfServo('rudder', tmax, 'rudder');
  }
  for (const W of wings) {
    const t = W.w.tilt;
    if (!t) continue;
    W.tiltIdx = servos.add({
      name: W.group === 'wing' ? 'tilt-wing-front' : 'tilt-wing-rear', kind: 'tilt', min: num(t.min, -5 * DEG), max: num(t.max, 100 * DEG),
      rate: num(t.rate, 45 * DEG), tau: num(t.tau, 0.08), init: num(t.hover, 90 * DEG), allocate: !!t.allocate,
      hoverAngle: num(t.hover, 90 * DEG), cruiseAngle: num(t.cruise, 0), actuator: t.servo,
    });
  }

  // ---- 2. wings
  const surfaces = [];
  const panels = [];       // geometric panels for parts/mass: { surface, name, group, segs, half, tc, flaps:[...], tilt }
  const wingInfo = {};
  for (const W of wings) {
    const w = W.w;
    const ws = wingStats(w);
    const aero = surfaceAero(ws.AR, w.airfoil || {}, { sweepC2: ws.sweepC2, sweepC4: ws.sweepC4, clmaxFactor: num(w.clmaxFactor, 0.9), e: num(w.e, 0.8) });
    const nStr = Math.max(6, Math.round(num(w.strips, 10)));
    let pivot = null;
    if (w.tilt) {
      const xLE = num(w.x, 0) + ws.half.cr / 4;
      pivot = [xLE - num(w.tilt.pivotChordFrac, 0.3) * ws.half.cr, 0, num(w.z, 0)];
    }
    let downwash = null;
    if (W.group !== 'wing' && wingInfo.wing) downwash = { ...wingInfo.wing.downwashSpec };
    const info = { stats: ws, aero, pivot, halves: [], group: W.group, surfaceIdx: [] };
    for (const side of [1, -1]) {
      const h = wingHalfGeom(w, side);
      const L = h.L;
      const kinks = [...h.kinks];
      const flapDefs = [];
      const addFlap = (f, sIdxL, sIdxR) => {
        if (!f) return;
        const a = clamp(num(f.start, 0), 0, 1), b = clamp(num(f.end, 1), 0, 1);
        kinks.push(a * L, b * L);
        flapDefs.push({ servo: side > 0 ? sIdxR : sIdxL, a, b, E: clamp(num(f.chord, 0.25), 0.05, 0.6), label: f.label });
      };
      addFlap(w.aileron, W.ailL, W.ailR);
      addFlap(w.flap, W.flapL, W.flapR);
      const strips = genStrips(L, nStr, kinks, h.chordAt, h.c4At);
      const flaps = flapDefs.map((f) => ({
        servo: f.servo, strips: strips.map((sp, i) => ({ i, m: (sp.s0 + sp.s1) / (2 * L) })).filter((o) => o.m > f.a && o.m < f.b).map((o) => o.i),
        tau: flapTau(f.E), gain: 1, chordRatio: f.E, label: f.label,
      }));
      // Washout (linear twist outboard of the constant-chord centre section, tip incidence = incidence + washout).
      // aero.js has one incidence per surface, so a twisted half is split into sub-surfaces: the untwisted
      // centre-section strips stay together and the twisted span is binned into wing.twistBands (default 3)
      // equal-span bands, each at the area-weighted mean twist of its strips (piecewise-constant twist; every
      // extra surface costs ≈ 1–1.5 % of a physics step). Sub-surfaces keep the whole-wing AR, e and C_Lα.
      const twistTip = num(w.washout, 0);
      const baseName = W.group === 'wing' ? 'wing' : 'rearwing';
      const sideTag = side > 0 ? 'R' : 'L';
      const bands = [];
      if (Math.abs(twistTip) < 1e-9) bands.push({ idx: strips.map((_, i) => i), twist: 0 });
      else {
        const yTw0 = h.yc, span = Math.max(1e-6, h.bh - h.yc);
        const nb = Math.max(1, Math.round(num(w.twistBands, 3)));
        const bins = new Map();
        strips.forEach((sp, i) => {
          const yMid = 0.5 * (sp.s0 + sp.s1) * h.cG;
          const k = yMid <= yTw0 + 1e-9 ? -1 : Math.min(nb - 1, Math.floor((nb * (yMid - yTw0)) / span));
          if (!bins.has(k)) bins.set(k, { idx: [], a: 0, at: 0 });
          const b = bins.get(k);
          b.idx.push(i); b.a += sp.area; b.at += sp.area * (k < 0 ? 0 : (twistTip * (yMid - yTw0)) / span);
        });
        for (const k of [...bins.keys()].sort((a, b) => a - b)) { const b = bins.get(k); bands.push({ idx: b.idx, twist: b.a > 0 ? b.at / b.a : 0 }); }
      }
      let surf = null, si = -1;
      bands.forEach((band, k) => {
        const sub = {
          name: `${baseName}${k ? k + 1 : ''}-${sideTag}`, group: W.group,
          xAxis: h.xAxis, zAxis: h.zAxis, yAxis: h.yAxis,
          strips: band.idx.map((i) => { const sp = strips[i]; return { pos: sp.pos, area: sp.area, chord: sp.chord, span: sp.span }; }),
          AR: aero.AR, e: aero.e, CLalpha: aero.CLalpha, airfoil: { ...aero.airfoil },
          eta: num(w.eta, 1), incidence: num(w.incidence, 0) + band.twist,
          flaps: flaps.map((f) => ({ ...f, strips: band.idx.map((i, j) => (f.strips.includes(i) ? j : -1)).filter((j) => j >= 0) })).filter((f) => f.strips.length),
          tiltServo: W.tiltIdx ?? -1, pivot: pivot ? [...pivot] : null, hinge: pivot ? [0, 1, 0] : null,
          downwash: downwash ? { ...downwash } : null, washFrom: 'all',
        };
        if (twistTip) { sub.twist = band.twist; sub.panel = `${baseName}-${sideTag}`; }  // panel: the untwisted half it came from
        const s = surfaces.push(sub) - 1;
        info.surfaceIdx.push(s);
        if (k === 0) { surf = sub; si = s; }
      });
      const segs = segmentsOf(L, h.kinks, h.chordAt, h.c4At);
      panels.push({ surface: si, name: surf.name, group: W.group, segs, axes: { x: h.xAxis, y: vScale(h.yAxis, 1), z: h.zAxis }, spanDir: side > 0 ? h.yAxis : vScale(h.yAxis, -1), tc: num(w.airfoil?.tc, 0.12), flapDefs, L, strips, tilt: W.tiltIdx ?? -1, pivot, incidence: surf.incidence, half: h });
      info.halves.push({ side, h, strips, surf });
    }
    // aerodynamic centre (area-weighted c/4) and MAC LE
    let A = 0, Ax = 0, Ay = 0;
    for (const hh of info.halves) for (const sp of hh.strips) { A += sp.area; Ax += sp.area * sp.pos[0]; Ay += sp.area * Math.abs(sp.pos[1]); }
    info.xac = Ax / A; info.yMac = Ay / A; info.area = A;
    info.mac = ws.mac; info.macLE = info.xac + ws.mac / 4;
    info.downwashSpec = { fromGroup: 'wing', dEpsDAlpha: (2 * aero.CLalpha) / (Math.PI * ws.AR), eps0: (2 * aero.airfoil.cl0) / (Math.PI * ws.AR) };
    wingInfo[W.key] = info;
    W.info = info;
  }
  const mainWing = wingInfo.wing;
  if (wingInfo.wing && p.rearWing) for (const si of wingInfo.rearWing.surfaceIdx) surfaces[si].downwash = { ...mainWing.downwashSpec };

  // ---- 3. booms (needed for tail placement)
  const booms = p.booms && num(p.booms.y, 0) > 0 ? p.booms : null;
  const boomY = booms ? booms.y : 0;

  // ---- 4. tail surfaces
  const tailInfo = { type: tail.type, SH: 0, SV: 0, xH: 0, xV: 0, chordH: 0, spanH: 0, finChord: 0, finHeight: 0, teX: null, rootX: null };
  const tailAF = tail.airfoil || { cl0: 0, cla: 5.5, clmax: 0.85, cd0: 0.011, cm0: 0, tc: 0.09 };
  const tailStrips = Math.max(2, Math.round(num(tail.strips, 4)));
  const addPanelSurface = (def) => {
    // def: { name, group, P0, u, L, cr, ct, sweepX (x shift per unit s), zAxis, aero, eta, incidence, flap:{servo,E}, tilt, pivot, hinge, downwash, n, side, tc }
    const chordAt = (s) => def.cr + ((def.ct - def.cr) * s) / def.L;
    const c4At = (s) => [def.P0[0] + def.u[0] * s + def.sweepX * s, def.P0[1] + def.u[1] * s, def.P0[2] + def.u[2] * s];
    const strips = genStrips(def.L, def.n, [], chordAt, c4At);
    const xAxis = [1, 0, 0];
    const flaps = def.flap && def.flap.servo >= 0 ? [{ servo: def.flap.servo, strips: strips.map((_, i) => i), tau: flapTau(def.flap.E), gain: def.flap.gain ?? 1, chordRatio: def.flap.E }] : [];
    const surf = {
      name: def.name, group: def.group, xAxis, zAxis: def.zAxis, yAxis: vCross(def.zAxis, xAxis),
      strips: strips.map((sp) => ({ pos: sp.pos, area: sp.area, chord: sp.chord, span: sp.span })),
      AR: def.aero.AR, e: def.aero.e, CLalpha: def.aero.CLalpha, airfoil: { ...def.aero.airfoil },
      eta: def.eta, incidence: def.incidence || 0, flaps,
      tiltServo: def.tilt ?? -1, pivot: def.pivot ? [...def.pivot] : null, hinge: def.hinge ? [...def.hinge] : null,
      downwash: def.downwash || null, washFrom: 'all',
    };
    const si = surfaces.push(surf) - 1;
    const segs = segmentsOf(def.L, [], chordAt, c4At);
    panels.push({ surface: si, name: def.name, group: def.group, segs, axes: { x: xAxis, y: surf.yAxis, z: def.zAxis }, spanDir: def.u, tc: num(def.tc, 0.09), flapDefs: def.flap && def.flap.servo >= 0 ? [{ servo: def.flap.servo, a: 0, b: 1, E: def.flap.E }] : [], L: def.L, strips, tilt: def.tilt ?? -1, pivot: def.pivot, incidence: def.incidence || 0 });
    return si;
  };
  const dw = mainWing ? { ...mainWing.downwashSpec } : null;
  const tType = tail.type || 'none';
  if (tType === 'H' || tType === 'conventional') {
    const SH = num(tail.area, 0);
    if (SH > 0) {
      const span = num(tail.span, 0) > 0 ? tail.span : tType === 'H' && booms ? 2 * boomY : Math.sqrt(SH * 4.5);
      const ch = SH / span;
      const aero = surfaceAero((span * span) / SH, tailAF, { clmaxFactor: 0.9, e: 0.8 });
      for (const side of [1, -1]) {
        addPanelSurface({
          name: `htail-${side > 0 ? 'R' : 'L'}`, group: 'htail', P0: [tail.x, 0, num(tail.z, 0)], u: [0, side, 0], L: span / 2, cr: ch, ct: ch, sweepX: 0,
          zAxis: [0, 0, 1], aero, eta: num(tail.eta, 0.9), incidence: num(tail.incidence, 0),
          flap: tailServo.elevator !== undefined ? { servo: tailServo.elevator, E: num(tail.elevatorChord, 0.35) } : null,
          downwash: dw, n: tailStrips, tc: tailAF.tc,
        });
      }
      Object.assign(tailInfo, { SH, xH: tail.x, chordH: ch, spanH: span, teX: tail.x - 0.75 * ch, rootX: tail.x });
    }
    const SV = num(tail.finArea, 0), hF = num(tail.finHeight, 0);
    if (SV > 0 && hF > 0) {
      const finYs = tType === 'H' && booms ? [boomY, -boomY] : [0];
      const Seach = SV / finYs.length;
      const cbar = Seach / hF, cr = (2 * cbar) / 1.7, ct = 0.7 * cr;
      const aero = surfaceAero((1.55 * hF * hF) / Seach, tailAF, { clmaxFactor: 0.9, e: 0.75 });
      const leX = tailInfo.chordH ? tail.x + tailInfo.chordH / 4 : tail.x + cr / 4;
      finYs.forEach((y) => {
        addPanelSurface({
          name: finYs.length > 1 ? `fin-${y > 0 ? 'R' : 'L'}` : 'fin', group: 'fin', P0: [leX - cr / 4, y, num(tail.z, 0)], u: [0, 0, -1], L: hF, cr, ct,
          sweepX: 0, // straight quarter-chord line
          zAxis: [0, 1, 0], aero, eta: num(tail.eta, 0.9), incidence: 0,
          flap: tailServo.rudder !== undefined ? { servo: tailServo.rudder, E: num(tail.rudderChord, 0.35) } : null,
          n: tailStrips, tc: tailAF.tc,
        });
      });
      Object.assign(tailInfo, { SV, xV: leX - cr / 4, finChord: cbar, finHeight: hF });
      if (tailInfo.teX === null) tailInfo.teX = leX - cr;
    }
  } else if (tType === 'V' || tType === 'invV') {
    const S = num(tail.area, 0);
    const G = num(tail.dihedral, tType === 'V' ? 40 * DEG : -38 * DEG);
    const span = num(tail.span, 0) > 0 ? tail.span : tType === 'invV' && booms ? 2 * boomY : 0.64;
    const Lp = span / 2 / Math.cos(G);
    const c = S / 2 / Lp;
    const aero = surfaceAero(((2 * Lp) ** 2) / S, tailAF, { clmaxFactor: 0.9, e: 0.8 });
    const rootZ = tType === 'invV' ? num(tail.z, 0) + (span / 2) * Math.tan(G) : num(tail.z, 0);
    for (const side of [1, -1]) {
      const sG = Math.sin(G), cG = Math.cos(G);
      addPanelSurface({
        name: `vtail-${side > 0 ? 'R' : 'L'}`, group: 'vtail', P0: [tail.x, 0, rootZ], u: [0, side * cG, -sG], L: Lp, cr: c, ct: c, sweepX: 0,
        zAxis: [0, side * sG, cG], aero, eta: num(tail.eta, 0.95), incidence: num(tail.incidence, 0),
        flap: side > 0 ? (tailServo.rvR !== undefined ? { servo: tailServo.rvR, E: num(tail.elevatorChord, 0.35) } : null)
          : (tailServo.rvL !== undefined ? { servo: tailServo.rvL, E: num(tail.elevatorChord, 0.35) } : null),
        downwash: dw, n: tailStrips, tc: tailAF.tc,
      });
    }
    Object.assign(tailInfo, { SH: S * Math.cos(G) ** 2, SV: S * Math.sin(G) ** 2, xH: tail.x, xV: tail.x, chordH: c, spanH: span, teX: tail.x - 0.75 * c, rootX: tail.x, Vdihedral: G, Vpanel: Lp, Vchord: c, rootZ });
  } else if (tType === 'pylonFins') {
    const h = num(tail.finHeight, 0.3), cr = num(tail.finRootChord, 0.1), ct = num(tail.finTipChord, 0.06);
    const tSw = Math.tan(num(tail.finSweepLE, 0));
    const fy = num(tail.finY, 0.5);
    const Sfin = h * (cr + ct); // both halves (above + below the wing)
    const aero = surfaceAero((4 * h * h) / Sfin, tailAF, { clmaxFactor: 0.9, e: 0.75 });
    const x0 = num(tail.finXRootLE, 0);
    for (const y of [fy, -fy]) {
      const L = 2 * h;
      const chordAt = (s) => cr + ((ct - cr) * Math.abs(s - h)) / h;
      const c4At = (s) => { const d = Math.abs(s - h); const xle = x0 - d * tSw; return [xle - chordAt(s) / 4, y, h - s]; };
      const strips = genStrips(L, Math.max(4, 2 * tailStrips), [h], chordAt, c4At);
      const surf = {
        name: `fin-${y > 0 ? 'R' : 'L'}`, group: 'fin', xAxis: [1, 0, 0], zAxis: [0, 1, 0], yAxis: [0, 0, -1],
        strips: strips.map((sp) => ({ pos: sp.pos, area: sp.area, chord: sp.chord, span: sp.span })),
        AR: aero.AR, e: aero.e, CLalpha: aero.CLalpha, airfoil: { ...aero.airfoil }, eta: num(tail.eta, 1), incidence: 0, flaps: [],
        tiltServo: -1, pivot: null, hinge: null, downwash: null, washFrom: 'all',
      };
      const si = surfaces.push(surf) - 1;
      panels.push({ surface: si, name: surf.name, group: 'fin', segs: segmentsOf(L, [h], chordAt, c4At), axes: { x: [1, 0, 0], y: [0, 0, -1], z: [0, 1, 0] }, spanDir: [0, 0, -1], tc: tailAF.tc ?? 0.09, flapDefs: [], L, strips, tilt: -1, pivot: null, incidence: 0 });
    }
    Object.assign(tailInfo, { SV: 2 * Sfin, xV: x0 - cr / 2, finHeight: 2 * h, finChord: (cr + ct) / 2 });
  } else if (tType === 'rearTipFins' || tType === 'fin') {
    const SV = num(tail.finArea, 0), hF = num(tail.finHeight, 0.15);
    if (SV > 0) {
      const rw = tType === 'rearTipFins' && p.rearWing ? wingInfo.rearWing : null;
      const finDefs = [];
      if (rw) {
        const hR = rw.halves[0].h;
        const tip = hR.c4At(hR.L);                 // right rear-wing tip quarter-chord
        for (const side of [1, -1]) finDefs.push({ y: side * tip[1], z: tip[2], leX: tip[0] + hR.ct / 4 });
      } else finDefs.push({ y: 0, z: num(tail.z, 0), leX: null });
      const Seach = SV / finDefs.length;
      const cbar = Seach / hF, cr = (2 * cbar) / 1.7, ct = 0.7 * cr;
      const aero = surfaceAero(((rw ? 1.4 : 1.55) * hF * hF) / Seach, tailAF, { clmaxFactor: 0.9, e: 0.75 });
      for (const f of finDefs) {
        const leX = f.leX ?? tail.x + cr / 4;
        addPanelSurface({
          name: finDefs.length > 1 ? `fin-${f.y > 0 ? 'R' : 'L'}` : 'fin', group: 'fin', P0: [leX - cr / 4, f.y, f.z], u: [0, 0, -1], L: hF, cr, ct, sweepX: 0,
          zAxis: [0, 1, 0], aero, eta: num(tail.eta, 0.95), incidence: 0,
          flap: tailServo.rudder !== undefined ? { servo: tailServo.rudder, E: num(tail.rudderChord, 0.3) } : null,
          tilt: rw ? rw.halves[0].surf.tiltServo : -1, pivot: rw ? rw.pivot : null, hinge: rw && rw.pivot ? [0, 1, 0] : null,
          n: tailStrips, tc: tailAF.tc,
        });
        tailInfo.xV = leX - cr / 4;
      }
      Object.assign(tailInfo, { SV, finChord: cbar, finHeight: hF });
    }
  }

  // ---- 4b. downwash at aft surfaces: DATCOM near-field gradient (research 02 §4) instead of the elliptic far-field
  // value 2 C_Lα/(πA), which over-predicts the downwash at short tail arms / small heights and, for a tandem, makes
  // the rear wing carry the full mutual induced drag of a zero-gap biplane (σ = 1; Prandtl σ ≈ 0.76 at gap/span 0.06).
  //   dε/dα = 4.44 [K_A K_λ K_H √cos Λ_c/4]^1.19,  K_A = 1/A − 1/(1 + A^1.7),  K_λ = (10 − 3λ)/7,
  //   K_H = (1 − |h/b|)/(2 l/b)^(1/3),  ε0 = dε/dα · C_L0/C_Lα   (l, h: area-centroid offsets from the wing's, b: wing span)
  // capped at the far-field value. One spec per receiving surface group.
  if (mainWing) {
    const ws = mainWing.stats, aero = mainWing.aero, far = mainWing.downwashSpec;
    const b = p.wing.span, A = ws.AR, lam = ws.lam;
    let Aw = 0, xw = 0, zw = 0;
    for (const hh of mainWing.halves) for (const sp of hh.strips) { Aw += sp.area; xw += sp.area * sp.pos[0]; zw += sp.area * sp.pos[2]; }
    xw /= Aw; zw /= Aw;
    const grp = new Map();
    surfaces.forEach((s) => {
      if (!s.downwash || s.group === 'wing') return;
      if (!grp.has(s.group)) grp.set(s.group, { list: [], a: 0, x: 0, z: 0 });
      const g = grp.get(s.group);
      g.list.push(s);
      for (const sp of s.strips) { g.a += sp.area; g.x += sp.area * sp.pos[0]; g.z += sp.area * sp.pos[2]; }
    });
    for (const g of grp.values()) {
      const l = xw - g.x / g.a, h = zw - g.z / g.a;
      let dEdA = far.dEpsDAlpha;
      if (l > 0.05 * b) {
        const KA = 1 / A - 1 / (1 + Math.pow(A, 1.7)), KL = (10 - 3 * lam) / 7, KH = (1 - Math.min(0.9, Math.abs(h / b))) / Math.cbrt((2 * l) / b);
        const d = 4.44 * Math.pow(Math.max(0, KA * KL * KH * Math.sqrt(Math.cos(ws.sweepC4))), 1.19);
        if (Number.isFinite(d)) dEdA = clamp(d, 0, far.dEpsDAlpha);
      }
      const spec = { fromGroup: 'wing', dEpsDAlpha: dEdA, eps0: (dEdA * aero.airfoil.cl0) / aero.CLalpha };
      for (const s of g.list) s.downwash = { ...spec };
    }
  }

  // ---- 5. rotors (+ rotor tilt servos)
  const rotors = [];
  const rotorMeta = [];   // per rotor: { group, mount, nacR, pushSide }
  const groupKeys = Object.keys(p.rotors);
  // pass 1: positions & tilt servos
  const pending = [];
  const sharedTilt = new Map();   // group key → { servo, hinges } of a shared (collective, cross-shaft) tilt servo (E5)
  const buildNotes = [];
  for (const key of groupKeys) {
    const g = p.rotors[key];
    if (!g) continue;
    let y;
    if (g.mount === 'boom' && booms) y = boomY;
    else if (g.mount === 'wingtip') y = p.wing.span / 2;
    else y = num(g.y, 0);
    const sides = g.layout === 'single' || Math.abs(y) < 1e-9 ? [0] : [1, -1];
    // SHARED TILT (placement-study E5): rotors.<g>.tilt.shared = true makes ONE servo object drive both hinges of a mirrored
    // pair through a cross-shaft on the common pitch-hinge line: one collective tilt column (no differential tilt), servo
    // count −1, both rotors and their assemblies on that servo (its hinge moment is the sum of both pods' moments). Only for
    // a pitch hinge of a two-sided group (the two pivots then lie on one hinge line); otherwise ignored with a build note.
    let shared = -1;
    if (g.tilt && g.tilt.shared === true) {
      if (sides.length === 2 && g.tilt.hinge !== 'roll') {
        const t = g.tilt, n = 2;
        // servo up-size for the doubled hinge moment: stall torque (and current) × n unless the params give the servo's
        // own datasheet torque; the speed line is kept
        const act = { ...(t.servo && typeof t.servo === 'object' ? t.servo : {}) };
        if (!(num(act.stallTorque, 0) > 0)) { act.stallTorque = TILT_SERVO_DEFAULT.stallTorque * n; if (!(num(act.stallCurrent, 0) > 0)) act.stallCurrent = TILT_SERVO_DEFAULT.stallCurrent * n; }
        shared = servos.add({
          name: `tilt-${key}`, kind: 'tilt', min: num(t.min, -20 * DEG), max: num(t.max, 100 * DEG), rate: num(t.rate, 90 * DEG), tau: num(t.tau, 0.05),
          init: num(t.hover, 0), allocate: t.allocate !== false, hoverAngle: num(t.hover, 0), cruiseAngle: num(t.cruise, num(t.hover, 0)),
          actuator: act,
        });
        servos.list[shared].shared = true;
        sharedTilt.set(key, { servo: shared, hinges: n });
      } else buildNotes.push(`rotors.${key}.tilt.shared ignored: needs a mirrored pair on a pitch hinge`);
    }
    for (const side of sides) {
      const yy = side === 0 ? num(g.y, 0) : side * Math.abs(y);
      const spin = side < 0 ? -num(g.spinRight, 1) : num(g.spinRight, 1);
      const sideName = side > 0 ? 'R' : side < 0 ? 'L' : 'C';
      const name = `${key}-${sideName}`;
      let tiltIdx = -1;
      if (g.tilt && shared >= 0) tiltIdx = shared;
      else if (g.tilt) {
        const t = g.tilt;
        tiltIdx = servos.add({
          name: `tilt-${name}`, kind: 'tilt', min: num(t.min, -20 * DEG), max: num(t.max, 100 * DEG), rate: num(t.rate, 90 * DEG), tau: num(t.tau, 0.05),
          init: num(t.hover, 0), allocate: t.allocate !== false, hoverAngle: num(t.hover, 0), cruiseAngle: num(t.cruise, num(t.hover, 0)),
          actuator: t.servo,
        });
      }
      pending.push({ key, g, side, yy, spin, name, tiltIdx });
    }
  }
  for (const pr of pending) {
    const { key, g, yy, spin, name, tiltIdx } = pr;
    const P = g.prop || {};
    const D = num(P.D, 0.4), R = D / 2;
    const hub = [num(g.x, 0), yy, num(g.z, 0)];
    let axis = g.axis === 'forward' ? [1, 0, 0] : [0, 0, -1];
    const cant = num(g.cant, 0);
    if (cant && g.axis !== 'forward') axis = [0, spin * Math.sign(hub[0] || 1) * Math.sin(cant), -Math.cos(cant)];
    let pivot = hub.slice(), hinge = [0, -1, 0], tServo = tiltIdx;
    if (tiltIdx >= 0) {
      hinge = g.tilt.hinge === 'roll' ? [1, 0, 0] : [0, -1, 0];
      pivot = vSub(hub, vScale(axis, num(g.tilt.pivotOffset, 0)));
    } else if (g.mount === 'wing' || g.mount === 'rearwing') {
      const wi = g.mount === 'wing' ? wingInfo.wing : wingInfo.rearWing;
      const W = wings.find((ww) => ww.info === wi);
      if (wi && W && W.tiltIdx !== undefined && wi.pivot) { tServo = W.tiltIdx; pivot = [...wi.pivot]; hinge = [0, 1, 0]; }
    }
    const motorP = g.motor || {};
    const rotor = {
      name, group: key, label: g.label || key, D, R, pitch: num(P.pitch, 0.5 * D), blades: Math.round(num(P.blades, 2)), spin,
      hub, axis, tiltServo: tServo, pivot, hinge,
      role: g.role || 'lift', fwMode: g.fwMode || 'off',
      motor: { name: motorP.name || 'motor', Kv: num(motorP.Kv, 400), Rm: num(motorP.Rm, 0.05), I0: num(motorP.I0, 1), Imax: num(motorP.Imax, 40), mass: num(motorP.mass, 0.2) },
      escEff: num(g.escEff, 0.95),
      J: num(P.J, 0.2 * num(P.mass, 0.04) * R * R + 1e-4),
      blade: bladeFor({ ...P, D }),
      propMass: num(P.mass, 0.04), fold: !!P.fold, pusher: !!g.pusher,
      table: undefined,
    };
    // optional: folded-blade drag area (m², else rotor.js derives it from the blade geometry), ESC braking mode
    // (motor.js: 'active' default | 'hold' | 'short' | false) and ESC braking current limit (A, default motor.Imax)
    if (num(P.foldedCdA, 0) > 0) rotor.foldedCdA = P.foldedCdA;
    if (g.escBrake !== undefined) rotor.escBrake = g.escBrake;
    if (num(g.escBrakeImax, 0) > 0) rotor.escBrakeImax = g.escBrakeImax;
    if (num(motorP.ImaxBrake, 0) > 0) rotor.motor.ImaxBrake = motorP.ImaxBrake;
    if (num(g.escTau, 0) > 0) rotor.escTau = g.escTau;
    const ri = rotors.push(rotor) - 1;
    if (tServo >= 0) servos.list[tServo].rotors.push(ri);
    const motorR = 0.028 * Math.cbrt(rotor.motor.mass / 0.17);
    rotorMeta.push({ group: key, mount: g.mount, motorR, tiltOwn: tiltIdx >= 0, pivotOffset: tiltIdx >= 0 ? num(g.tilt.pivotOffset, 0) : 0 });
  }
  // surfaces carried by tilt servos
  surfaces.forEach((s, i) => { if (s.tiltServo >= 0) servos.list[s.tiltServo].surfaces.push(i); });
  // flap servo → surfaces (informational)
  surfaces.forEach((s, i) => { for (const f of s.flaps) if (!servos.list[f.servo].surfaces.includes(i)) servos.list[f.servo].surfaces.push(i); });

  // ---- 6. structure geometry (booms, tail boom, pylons, fuselage)
  const fus = p.fuselage;
  const fusX0 = num(fus.xNose, 0.5), fusL = num(fus.length, 1), fusW = num(fus.width, 0.2), fusH = num(fus.height, 0.18), fusZ = num(fus.z, 0.05);
  const fusCenter = [fusX0 - fusL / 2, 0, fusZ];
  const fusAft = fusX0 - fusL;
  const wingLEat = (y) => { const h = mainWing.halves[0].h; const s = Math.min(Math.abs(y), h.bh) / h.cG; const c4 = h.c4At(s); return c4[0] + h.chordAt(s) / 4; };
  const wingTEat = (y) => { const h = mainWing.halves[0].h; const s = Math.min(Math.abs(y), h.bh) / h.cG; const c4 = h.c4At(s); return c4[0] - (3 * h.chordAt(s)) / 4; };
  const boomList = [];   // { name, start, end, radius, group, pieces }
  if (booms) {
    const zB = num(booms.z, 0.02), rB = num(booms.diameter, 0.025) / 2;
    let xF = -Infinity, xR = Infinity;
    rotors.forEach((r, i) => {
      if (rotorMeta[i].mount !== 'boom') return;
      const px = rotorMeta[i].tiltOwn ? r.pivot[0] : r.hub[0];
      xF = Math.max(xF, px + 0.02); xR = Math.min(xR, px - 0.02);
    });
    if ((tType === 'H' || tType === 'invV') && tailInfo.teX !== null) xR = Math.min(xR, tailInfo.teX - 0.005);
    xF = Math.max(xF, wingLEat(boomY) + 0.02);
    xR = Math.min(xR, wingTEat(boomY) - 0.02);
    // booms.xFront (placement-study E3): extends the boom forward to this station (front gear stubs when the front rotors
    // have left the booms); never shortens it below what the boom-mounted rotors and the wing need
    if (Number.isFinite(booms.xFront)) xF = Math.max(xF, booms.xFront);
    for (const side of [1, -1]) boomList.push({ name: `boom-${side > 0 ? 'R' : 'L'}`, start: [xF, side * boomY, zB], end: [xR, side * boomY, zB], radius: rB, clamp: num(st.boomClamp, 0.05) });
  }
  // tailBoom.enabled === false switches an existing tailBoom object off (UI toggle, placement-study E8); absent = on
  if (p.tailBoom && p.tailBoom.enabled !== false && (tType === 'conventional' || tType === 'V' || tType === 'invV' || tType === 'H') ) {
    const zT = num(p.tailBoom.z, 0.02), rT = num(p.tailBoom.diameter, 0.025) / 2;
    let xR = tailInfo.teX !== null ? tailInfo.teX - 0.005 : fusAft - 0.3;
    rotors.forEach((r, i) => { if (rotorMeta[i].mount === 'tailBoom') xR = Math.min(xR, (rotorMeta[i].tiltOwn ? r.pivot[0] : r.hub[0]) - 0.04); });
    boomList.push({ name: 'tailboom', start: [fusAft + 0.06, 0, zT], end: [xR, 0, zT], radius: rT, clamp: num(st.boomClamp, 0.05) });
  }
  rotors.forEach((r, i) => {
    if (rotorMeta[i].mount !== 'pylon') return;
    const start = [r.hub[0] - 0.06, r.hub[1], r.hub[2]];
    const end = [wingLEat(r.hub[1]) - 0.01, r.hub[1], num(p.wing.z, 0)];
    boomList.push({ name: `pylon-${r.name}`, start, end, radius: num(tail.pylonDiameter, 0.02) / 2, clamp: num(tail.pylonClamp, 0.02) });
  });
  // POD BEAMS (placement-study E2): rotors.<g>.podBeam = { diameter (m, default 0.025), dz (m, default 0.03) } on a 'wingtip' or
  // 'wing' mount: a straight tube parallel to x from 0.02 m ahead of the tilt pivot (hub for a fixed rotor) to the local wing
  // quarter-chord (the spar; for a pod behind the wing, from the quarter-chord to 0.02 m behind the pivot), its axis dz below the pivot
  // (0.03 m with the reference 0.05 m pivot offset reproduces the reference boom-to-hub geometry). Mass, drag, clearance, strike
  // sweep and mesh follow the boom rules (it is a boom-type part); for transport it stays attached to its wing panel.
  rotors.forEach((r, i) => {
    const g = p.rotors[rotorMeta[i].group];
    if (!g || !g.podBeam || typeof g.podBeam !== 'object' || !(g.mount === 'wingtip' || g.mount === 'wing') || !mainWing) return;
    const own = rotorMeta[i].tiltOwn;
    const px = own ? r.pivot[0] : r.hub[0];
    const pz = (own ? r.pivot[2] : r.hub[2]) + num(g.podBeam.dz, 0.03);
    const yy = r.hub[1];
    const h = mainWing.halves[0].h, sAt = Math.min(Math.abs(yy), h.bh) / h.cG, cc = h.chordAt(sAt), c4x = h.c4At(sAt)[0];
    const xLE = c4x + cc / 4, xTE = c4x - 0.75 * cc;
    let start, end;
    if (px > xLE) { start = [px + 0.02, yy, pz]; end = [c4x, yy, pz]; }
    else if (px < xTE) { start = [c4x, yy, pz]; end = [px - 0.02, yy, pz]; }
    else { buildNotes.push(`rotors.${rotorMeta[i].group}.podBeam ignored for ${r.name}: pivot inside the wing chord`); return; }
    boomList.push({ name: `podbeam-${r.name}`, start, end, radius: num(g.podBeam.diameter, 0.025) / 2, clamp: num(st.boomClamp, 0.05), role: 'podBeam', rotor: i });
  });
  // CROSS-SHAFT (placement-study E5): the shaft of a shared tilt servo, pivot to pivot on the hinge line (geometry: a boom-type
  // part with the fairing's half thickness as radius, for clearance, strike sweep and mesh). Mass and drag: see sections 8 / 10.
  const shaftList = [];
  for (const [key, sh] of sharedTilt) {
    const idx = servos.list[sh.servo].rotors;
    if (idx.length !== 2) continue;
    const a = rotors[idx[0]].pivot, b = rotors[idx[1]].pivot;
    const cs = { ...CROSS_SHAFT_DEFAULT, ...(p.rotors[key].crossShaft && typeof p.rotors[key].crossShaft === 'object' ? p.rotors[key].crossShaft : {}) };
    const [lo, hi] = a[1] < b[1] ? [a, b] : [b, a];
    const L = vNorm(vSub(hi, lo));
    const d = Math.max(0.004, num(cs.diameter, 0.012));
    const chord = Math.max(0, num(cs.fairingChord, 0)), thick = chord > 0 ? Math.max(d, num(cs.fairingThickness, d)) : d;
    shaftList.push({ key, servo: sh.servo, hinges: sh.hinges, start: lo.slice(), end: hi.slice(), L, d, chord, thick, cs, name: `crossshaft-${key}` });
  }

  // ---- 7. contacts (positions only; stiffness after the mass properties)
  const gp = p.gear;
  const cpts = [];
  if (Array.isArray(gp.points) && gp.points.length) {
    for (const q of gp.points) { cpts.push([...q]); if (Math.abs(q[1]) > 1e-9) cpts.push(mirrorY(q)); }
  } else {
    const yF = num(gp.y, booms ? boomY : 0.3), yR = num(gp.yRear, yF), zG = num(gp.z, 0.25);
    cpts.push([num(gp.xFront, 0.3), yF, zG], [num(gp.xFront, 0.3), -yF, zG], [num(gp.xRear, -0.3), yR, zG], [num(gp.xRear, -0.3), -yR, zG]);
  }
  const nMain = cpts.length;
  for (const q of gp.extra || []) { cpts.push([...q]); if (Math.abs(q[1]) > 1e-9) cpts.push(mirrorY(q)); }

  // ---- 8. mass components (datum)
  const comps = [];
  const add = (c) => { if (c.mass > 0) comps.push(c); return c; };
  const M = p.mass;
  add({ name: 'payload', group: 'payload', mass: num(M.payload, 0), pos: [p.payload.x, 0, p.payload.z], shape: 'box', dims: p.payload.bay.slice() });
  const bt = p.battery;
  const nCells = Math.round(bt.S) * Math.round(bt.P);
  const battMass = nCells * num(bt.cellMass, 0.07) * (1 + num(bt.overheadFrac, 0.1));
  const cellD = bt.chemistry === 'lipo' ? 0 : 0.0215;
  const battDims = bt.chemistry === 'lipo'
    ? [0.16, 0.05 * Math.ceil(bt.S / 6) + 0.02, 0.012 * bt.S * bt.P / Math.ceil(bt.S / 6) + 0.01]
    : [Math.round(bt.S) * cellD + 0.01, Math.round(bt.P) * cellD + 0.01, 0.075];
  const battComp = add({ name: 'battery', group: 'battery', mass: battMass, pos: [num(bt.x, 0), 0, num(bt.z, 0.08)], shape: 'box', dims: battDims });
  add({ name: 'avionics', group: 'avionics', mass: num(M.avionics, 0.55), pos: [p.avionics.x, 0, p.avionics.z], shape: 'box', dims: [0.16, 0.10, 0.05] });
  if (num(M.extra, 0) > 0) add({ name: 'ballast', group: 'extra', mass: M.extra, pos: [num(M.extraX, 0), 0, fusZ], shape: 'point' });
  // wing & tail structure
  for (const pn of panels) {
    const isWing = pn.group === 'wing' || pn.group === 'rearwing';
    const areal = isWing ? st.wingAreal * num(st.wingFactor, 1) : st.tailAreal;
    for (const sg of pn.segs) {
      const l = sg.s1 - sg.s0, area = (l * (sg.c0 + sg.c1)) / 2;
      // area centroid along s of a trapezoid
      const sC = sg.s0 + (l * (sg.c0 + 2 * sg.c1)) / (3 * (sg.c0 + sg.c1));
      const t = (sC - sg.s0) / l;
      const c4 = vAdd(vScale(sg.p0, 1 - t), vScale(sg.p1, t));
      const cm = 0.5 * (sg.c0 + sg.c1);
      const pos = vAdd(c4, vScale(pn.axes.x, -0.17 * cm)); // area centroid ≈ 42 % chord for thick-skinned foam/composite panels
      add({ name: `${pn.name}#${sg.s0.toFixed(2)}`, group: isWing ? 'wing' : 'tail', mass: areal * area, pos, shape: 'panel', span: l, chord: cm, thickness: pn.tc * cm, axes: { x: pn.axes.x, y: pn.spanDir, z: vCross(pn.axes.x, pn.spanDir) }, tiltServo: pn.tilt ?? -1 });
    }
  }
  for (const W of wings) {
    const n = Math.max(1, Math.round(num(W.w.panels, 1)));
    if (n > 1) {
      const h = W.info.halves[0].h;
      const cuts = wingCuts(W.w, n).filter((y) => y > 1e-6);
      for (const y of cuts) {
        const q = h.c4At(y / h.cG);
        for (const side of [1, -1]) add({ name: `${W.group}-joint`, group: 'wing', mass: st.wingJoint / 2, pos: [q[0], side * y, q[2]], shape: 'point', tiltServo: W.tiltIdx ?? -1 });
      }
      // centreline joint for even counts
      if (n % 2 === 0) add({ name: `${W.group}-joint-centre`, group: 'wing', mass: st.wingJoint, pos: [num(W.w.x, 0), 0, num(W.w.z, 0)], shape: 'point', tiltServo: W.tiltIdx ?? -1 });
    }
  }
  // fuselage shell
  const Swet = Math.PI * Math.sqrt(fusW * fusH) * fusL * 0.8;
  add({ name: 'fuselage', group: 'fuselage', mass: st.fuselageAreal * Swet + st.fuselageFixed, pos: fusCenter, shape: 'box', dims: [fusL, fusW, fusH] });
  // booms, tail boom, pylons
  for (const b of boomList) {
    const L = vNorm(vSub(b.end, b.start));
    add({ name: b.name, group: 'booms', mass: st.boomLinear * L + b.clamp, pos: vScale(vAdd(b.start, b.end), 0.5), shape: 'cylinder', radius: b.radius, innerRadius: b.radius * 0.85, length: L, axis: vNormalize(vSub(b.end, b.start)) });
  }
  // TUBE-WALL DELTA (placement-study F11 hook): mass.tubeDelta (kg, signed) at datum station mass.tubeX = the F11 tube-wall
  // re-sizing mass of the design minus that of the reference re-sized by the same rule (src/analysis/structures.js, E11).
  // Folded into the boom / bar / tail-boom tube components in proportion to their mass, each shifted along x so that the
  // total mass and the x-moment of the delta are exact (y and z stay those of the tubes). Default 0: nothing changes.
  {
    const dTube = num(M.tubeDelta, 0);
    if (dTube !== 0) {
      const tubes = comps.filter((c) => c.group === 'booms');
      const mT = tubes.reduce((s, c) => s + c.mass, 0);
      if (!(mT > 0) || mT + dTube < 0.2 * mT) throw new Error(`builder: mass.tubeDelta ${dTube} kg needs boom tubes of more than ${(-dTube / 0.8).toFixed(3)} kg (have ${mT.toFixed(3)} kg)`);
      const xT = num(M.tubeX, 0);
      for (const c of tubes) {
        const dm = (dTube * c.mass) / mT, m2 = c.mass + dm;
        c.pos = [(c.mass * c.pos[0] + dm * xT) / m2, c.pos[1], c.pos[2]];
        c.mass = m2;
      }
    }
  }
  // propulsion
  const tiltUnit = st.tiltServo + st.tiltHardware + num(st.tiltExtra, 0);
  rotors.forEach((r, i) => {
    // a tilt rotor's motor + prop turns with its servo; a rotor on a tilting wing takes its mount and (wing-installed) ESC along
    const onTiltWing = r.tiltServo >= 0 && !rotorMeta[i].tiltOwn;
    add({ name: `motor+prop ${r.name}`, group: 'propulsion', mass: r.motor.mass + r.propMass, pos: r.hub.slice(), shape: 'cylinder', radius: rotorMeta[i].motorR, length: 0.05, axis: r.axis, tiltServo: r.tiltServo });
    const escPos = rotorMeta[i].mount === 'boom' || rotorMeta[i].mount === 'tailBoom' ? [r.hub[0] * 0.6, r.hub[1], num(p.booms?.z, 0.02)] : [0.6 * r.hub[0] + 0.4 * fusCenter[0], 0.6 * r.hub[1], num(p.wing.z, 0)];
    add({ name: `esc ${r.name}`, group: 'propulsion', mass: st.esc, pos: escPos, shape: 'point', tiltServo: onTiltWing ? r.tiltServo : -1 });
    if (!rotorMeta[i].tiltOwn) add({ name: `mount ${r.name}`, group: 'propulsion', mass: st.motorMount, pos: r.hub.slice(), shape: 'point', tiltServo: onTiltWing ? r.tiltServo : -1 });
  });
  servos.list.forEach((s, j) => {
    if (s.kind === 'tilt') {
      const sh = s.shared ? shaftList.find((q) => q.servo === j) : null;
      if (sh) {
        // shared tilt (E5): ONE servo (+ up-size) at the shaft centre, hinge hardware (+ tiltExtra) at every pivot, cranks and
        // bearings at the pivots, field coupling at the centre, tube + fairing distributed along the hinge line
        const cs = sh.cs, mid = vScale(vAdd(sh.start, sh.end), 0.5), ax = vNormalize(vSub(sh.end, sh.start));
        add({ name: `tilt servo ${s.name}`, group: 'tilt', mass: st.tiltServo + Math.max(0, num(cs.servoUpsize, 0)), pos: mid.slice(), shape: 'point' });
        const nb = Math.max(0, Math.round(num(cs.bearings, 4)));
        for (const i of s.rotors) {
          const r = rotors[i], side = r.hub[1] >= mid[1] ? 'R' : 'L';
          add({ name: `tilt hinge ${s.name} ${side}`, group: 'tilt', mass: st.tiltHardware + num(st.tiltExtra, 0), pos: r.pivot.slice(), shape: 'point' });
          add({ name: `shaft crank + bearings ${s.name} ${side}`, group: 'tilt', mass: Math.max(0, num(cs.crankMass, 0)) + (nb * Math.max(0, num(cs.bearingMass, 0))) / s.rotors.length, pos: r.pivot.slice(), shape: 'point' });
        }
        if (cs.coupling !== false) add({ name: `shaft coupling ${s.name}`, group: 'tilt', mass: Math.max(0, num(cs.couplingMass, 0)), pos: mid.slice(), shape: 'point' });
        const di = Math.max(0, sh.d - 2 * Math.max(0, num(cs.wall, 0.001)));
        const mTube = Math.max(0, num(cs.density, 1550)) * (Math.PI / 4) * (sh.d * sh.d - di * di) * (sh.L + Math.max(0, num(cs.extraLength, 0)));
        add({ name: `cross-shaft ${s.name}`, group: 'tilt', mass: mTube, pos: mid.slice(), shape: 'cylinder', radius: sh.d / 2, innerRadius: di / 2, length: sh.L, axis: ax });
        if (sh.chord > 0) add({ name: `shaft fairing ${s.name}`, group: 'tilt', mass: Math.max(0, num(cs.fairingAreal, 0)) * 2 * sh.chord * sh.L, pos: mid.slice(), shape: 'cylinder', radius: sh.chord / 2, innerRadius: 0.9 * sh.chord / 2, length: sh.L, axis: ax });
        sh.mass = mTube;
      } else if (s.rotors.length && !s.surfaces.length) {
        const r = rotors[s.rotors[0]];
        add({ name: `tilt unit ${s.name}`, group: 'tilt', mass: tiltUnit, pos: r.pivot.slice(), shape: 'point' });
      } else {
        // wing tilt: two servos + hardware at the pivot (both sides)
        const sf = surfaces[s.surfaces[0]];
        const pv = sf && sf.pivot ? sf.pivot : [0, 0, 0];
        for (const side of [1, -1]) add({ name: `wing tilt unit ${s.name} ${side > 0 ? 'R' : 'L'}`, group: 'tilt', mass: tiltUnit, pos: [pv[0], side * 0.12, pv[2]], shape: 'point' });
      }
    } else {
      // surface servo at the mean mid-span point of the flaps it drives (one rudder servo for twin fins sits
      // on the centreline, linked to both)
      // (a twisted wing half is split into bands: its flap strips are re-joined in spanwise order first)
      let pos = [fusCenter[0], 0, fusZ], nMid = 0;
      const acc = [0, 0, 0], runs = new Map();
      for (const sf of surfaces) for (const f of sf.flaps) {
        if (f.servo !== j || !f.strips.length) continue;
        const key = sf.panel || sf.name;
        if (!runs.has(key)) runs.set(key, []);
        for (const k of f.strips) if (sf.strips[k]) runs.get(key).push(sf.strips[k]);
      }
      for (const run of runs.values()) {
        if (!run.length) continue;
        const mid = run[Math.floor(run.length / 2)];
        acc[0] += mid.pos[0]; acc[1] += mid.pos[1]; acc[2] += mid.pos[2]; nMid++;
      }
      if (nMid) pos = vScale(acc, 1 / nMid);
      // a flap servo installed in a tilting wing turns with it
      const tilts = new Set(); for (const sf of surfaces) for (const f of sf.flaps) if (f.servo === j && f.strips.length) tilts.add(sf.tiltServo ?? -1);
      add({ name: `servo ${s.name}`, group: 'servos', mass: st.surfaceServo, pos, shape: 'point', tiltServo: tilts.size === 1 ? [...tilts][0] : -1 });
    }
  });
  // gear
  const gearMass = num(M.gear, 0.18);
  if (gearMass > 0) {
    const mainPts = cpts.slice(0, nMain);
    const mEach = gearMass / mainPts.length;
    mainPts.forEach((q, k) => add({ name: `gear ${k}`, group: 'gear', mass: mEach, pos: [q[0], q[1], 0.5 * (q[2] + num(p.booms?.z, fusZ))], shape: 'point' }));
  }
  // CAD parts (params.parts, src/vehicle/parts.js): measured / CAD-exported components replace the generated ones of the
  // listed groups and are added to the mass model (mass, CG, inertia, moving assemblies via tiltServo)
  const cadParts = applyParts(comps, p.parts, servos.list.map((s) => s.name), servos.list.map((s, j) => (s.kind === 'tilt' ? j : -1)).filter((j) => j >= 0));
  // a CAD battery (role 'battery'; the heaviest if several) replaces the generated pack's geometry in the 3-D view and
  // the packaging check
  const cadBatt = comps.filter((c) => c.cad && c.role === 'battery' && Array.isArray(c.dims) && c.dims.every((v) => v > 0))
    .reduce((a, c) => (!a || c.mass > a.mass ? c : a), null);
  const battBox = cadBatt ? { pos: cadBatt.pos, dims: cadBatt.dims } : { pos: battComp.pos, dims: battDims };
  // battery auto-position to a CG target (optional; only while the battery is a generated component)
  if (bt.autoPosition && Number.isFinite(M.cgTargetMAC) && comps.includes(battComp)) {
    const others = comps.filter((c) => c !== battComp);
    let m0 = 0, mx = 0;
    for (const c of others) { m0 += c.mass; mx += c.mass * c.pos[0]; }
    // wiring + misc mass is placed at the CG of the known masses, so it does not move the CG
    const xTarget = mainWing.macLE - (M.cgTargetMAC / 100) * mainWing.mac;
    const xB = (xTarget * (m0 + battMass) - mx) / battMass;
    battComp.pos[0] = clamp(xB, fusAft + battDims[0] / 2 + 0.02, fusX0 - battDims[0] / 2 - 0.05);
  }
  // wiring + misc (closed form)
  const fWM = cadParts.replacedAll ? 0 : clamp(num(M.wiringFrac, 0.04) + num(M.miscFrac, 0.02), 0, 0.5);
  {
    const known = computeMassProperties(comps);
    const mWM = (fWM / (1 - fWM)) * known.mass;
    const wm = add({ name: 'wiring + misc', group: 'wiringMisc', mass: mWM, pos: known.cg.slice(), shape: 'box', dims: [fusL * 0.6, fusW * 0.6, fusH * 0.5] });
    // HARNESS DELTA (placement-study F9 hook): mass.harnessDelta (kg, signed: a longer / shorter rotor harness than the reference
    // routing) at mass.harnessX (datum x, on the centre line at the fuselage axis), folded into the wiring + misc component (mass
    // and first moment exact) because the fixed wiring fraction scales with total mass only, not with harness length
    const dh = num(M.harnessDelta, 0);
    if (dh !== 0) {
      const m2 = Math.max(1e-6, mWM + dh), xh = [num(M.harnessX, 0), 0, fusZ];
      wm.pos = [0, 1, 2].map((k) => (mWM * known.cg[k] + (m2 - mWM) * xh[k]) / m2);
      wm.mass = m2;
      if (!comps.includes(wm)) comps.push(wm);
    }
  }
  const mp = computeMassProperties(comps);
  const cg = mp.cg;
  const mass = mp.mass;
  const W = mass * G0;
  const B = (q) => (q ? [q[0] - cg[0], q[1] - cg[1], q[2] - cg[2]] : q);
  // ---- 8b. moving assemblies (physics audit F07): mass, CM, central inertia (δ = 0 pose), pivot and hinge per tilt servo
  const assemblies = [];
  servos.list.forEach((s, j) => {
    if (s.kind !== 'tilt') return;
    const list = comps.filter((c) => c.tiltServo === j);
    if (!list.length) return;
    let pivot = null, hinge = null;
    if (s.rotors.length && !s.surfaces.length) { const r = rotors[s.rotors[0]]; pivot = r.pivot; hinge = r.hinge; }
    else { const sf = surfaces[s.surfaces[0]]; if (sf && sf.pivot) { pivot = sf.pivot; hinge = sf.hinge; } }
    if (!pivot || !hinge) return;
    const am = computeMassProperties(list);
    const k = vNormalize(hinge), rel = vSub(am.cg, pivot), kr = vCross(k, rel);
    const Ik = [0, 1, 2].reduce((acc, a) => acc + k[a] * [0, 1, 2].reduce((t, b) => t + am.inertia[a][b] * k[b], 0), 0) + am.mass * vDot(kr, kr);
    s.assembly = assemblies.length;
    assemblies.push({ servo: j, name: s.name, mass: am.mass, cm: B(am.cg), inertia: am.inertia, pivot: B(pivot), hinge: k, Ihinge: Ik, components: list.map((c) => c.name) });
  });
  // cruise pose (tilt servos at their cruise angle, others at init): CG offset from the δ = 0 CG
  const cruisePose = servos.list.map((s) => (s.kind === 'tilt' ? s.cruiseAngle ?? s.init ?? 0 : s.init ?? 0));
  const cgCruise = assemblies.length ? poseMassProperties({ mass, inertia: mp.inertia, assemblies }, cruisePose).cg : [0, 0, 0];

  // ---- 9. contacts: load sharing, k, c
  const gb = p.vtolType === 'tailsitter' ? [-1, 0, 0] : [0, 0, 1];   // resting gravity direction in body axes
  const contactsBody = cpts.map(B);
  const depth = contactsBody.map((q) => vDot(q, gb));
  const dMax = Math.max(...depth);
  const load = new Array(contactsBody.length).fill(0);
  {
    const idx = depth.map((d, i) => (d > dMax - 0.01 ? i : -1)).filter((i) => i >= 0);
    const e1 = Math.abs(gb[0]) > 0.5 ? [0, 1, 0] : [1, 0, 0];
    const e2 = vCross(gb, e1);
    const A = [idx.map(() => 1), idx.map((i) => vDot(contactsBody[i], e1)), idx.map((i) => vDot(contactsBody[i], e2))];
    // ΣN = W, ΣN r⊥ = 0 (moments about the CG): min-norm / least-squares solution
    const N = dampedLS(A, [W, 0, 0]) || idx.map(() => W / idx.length);
    idx.forEach((i, k) => { load[i] = Math.max((0.05 * W) / idx.length, N[k]); });
  }
  const loaded = load.filter((v) => v > 0);
  const nominalN = loaded.length ? loaded.reduce((a, b) => a + b, 0) / loaded.length : W / 4;
  const contacts = contactsBody.map((pos, i) => {
    const N = load[i] > 0 ? load[i] : nominalN;
    const k = N / num(gp.deflection, 0.015);
    const c = 2 * num(gp.zeta, 0.6) * Math.sqrt(k * N / G0);
    return { name: `contact-${i}`, pos, k, c, mu: num(gp.mu, 0.5), staticLoad: load[i] };
  });

  // ---- 10. drag bodies (body frame)
  const bodies = [];
  {
    const Re = (V_REF * fusL) / NU_AIR, f = fusL / Math.sqrt(fusW * fusH);
    const FF = 1 + 60 / (f * f * f) + f / 400;
    const cdaX = skinFriction(Re) * FF * Swet * INTERFERENCE;
    // free (Munk) moment, aero.js bodyDragForces: pitch from the Gilruth term of the neutral-point estimate (§12:
    // ∂M/∂α = q·K_f W² L per rad, identical to S c̄ Cmα_fus), yaw from Raymer eq. 16.48 (C_nβ = −1.3 Vol/(S b)·H/W)
    const fusVol = 0.7 * (Math.PI / 4) * fusW * fusH * fusL;   // pod with tapered nose/tail (cf. Swet factor 0.8)
    const KfM = interp1(KF_X, KF_Y, clamp((fusX0 - num(p.wing.x, 0)) / fusL, 0.1, 0.7));
    const munk = { pitch: (KfM * fusW * fusW * fusL) / DEG, yaw: 1.3 * fusVol * (fusH / fusW) };
    bodies.push({ name: 'fuselage', pos: B(fusCenter), CdA: [cdaX, 0.7 * fusL * fusH, 0.7 * fusL * fusW], munk });
    // SEGMENTED TUBE DRAG (placement-study E1): structure.boomDragSegment = s > 0 splits every boom, pod-beam, tail-boom and
    // cross-shaft drag body into n = ⌈L/s⌉ equal segments, each at its own midpoint with CdA/n (Σ CdA unchanged, so the free-
    // stream drag is unchanged), so that only the parts inside a rotor wash see it (hover download). s = 0 (default): one body
    // at the tube midpoint, as before. Faired pylon struts keep one body.
    const segLen = Math.max(0, num(st.boomDragSegment, 0));
    const pushTube = (name, start, end, CdA) => {
      const L = vNorm(vSub(end, start));
      if (!(segLen > 0)) { bodies.push({ name, pos: B(vScale(vAdd(start, end), 0.5)), CdA }); return; }
      const n = Math.max(1, Math.ceil(L / segLen - 1e-9));
      for (let k = 0; k < n; k++) {
        const c = vAdd(start, vScale(vSub(end, start), (k + 0.5) / n));
        bodies.push({ name: `${name}#${k}`, pos: B(c), CdA: CdA.map((v) => v / n), segment: { of: name, k, n } });
      }
    };
    for (const b of boomList) {
      const L = vNorm(vSub(b.end, b.start)), d = 2 * b.radius;
      const ax = vNormalize(vSub(b.end, b.start));
      const cdAx = skinFriction((V_REF * L) / NU_AIR) * 1.1 * Math.PI * d * L * INTERFERENCE + 0.0001;
      const cdCross = 1.1 * d * L;
      // boom axis mostly along x; pylons are inclined struts, faired (streamlined, Cd ≈ 0.1 on frontal area) in x
      const faired = b.name.startsWith('pylon');
      const CdA = [0, 1, 2].map((k) => cdAx * ax[k] * ax[k] + (faired && k === 0 ? 0.1 * d * L : cdCross) * (1 - ax[k] * ax[k]));
      if (faired) bodies.push({ name: b.name, pos: B(vScale(vAdd(b.start, b.end), 0.5)), CdA });
      else pushTube(b.name, b.start, b.end, CdA);
    }
    // cross-shaft (E5), axis along the pitch-hinge line (body y): x = cruise frontal (faired: fairingCdA), z = broadside to the
    // hover wash (faired: 1.2·chord·L; bare: 1.1·d·L), y = skin friction along it
    for (const sh of shaftList) {
      const cs = sh.cs, faired = sh.chord > 0, L = sh.L;
      const perim = faired ? 2.1 * sh.chord : Math.PI * sh.d;
      const cY = skinFriction((V_REF * L) / NU_AIR) * perim * L * INTERFERENCE;
      const cX = faired ? (num(cs.fairingCdA, 0) > 0 ? cs.fairingCdA : 0.1 * sh.thick * L) : 1.1 * sh.d * L;
      const cZ = faired ? 1.2 * sh.chord * L : 1.1 * sh.d * L;
      pushTube(sh.name, sh.start, sh.end, [cX, cY, cZ]);
    }
    rotors.forEach((r, i) => {
      const own = rotorMeta[i].tiltOwn;
      const area = Math.PI * rotorMeta[i].motorR ** 2;
      // bodies of a tilting rotor (own tilt servo or a tilting wing) are attached to its assembly (aero.js moves and turns
      // them with the servo, F05); `rotor` = parent rotor (wake selector token 'own')
      const att = r.tiltServo >= 0 ? { tiltServo: r.tiltServo, pivot: B(r.pivot), hinge: r.hinge.slice() } : {};
      if (r.fwMode === 'off' && !own) bodies.push({ name: `hub ${r.name}`, pos: B(r.hub), CdA: [0.0012, 0.0012, 0.0015], rotor: i, ...att });
      else {
        // streamlined along the rotor axis (CdA_ax), cross-flow CdA_cr normal to it; diagonal of the drag tensor in the
        // δ = 0 pose (local axes = body axes there): CdA_k = CdA_ax a_k² + CdA_cr (1 − a_k²), a = δ = 0 rotor axis
        const ax = 0.35 * area + 0.0003, cr = 0.002 + 0.4 * area, a = r.axis;
        bodies.push({ name: `nacelle ${r.name}`, pos: B(r.hub), CdA: [0, 1, 2].map((k) => ax * a[k] * a[k] + cr * (1 - a[k] * a[k])), rotor: i, ...att });
      }
    });
    if (gearMass > 0) {
      // gear.CdA (m², axial; or [x, y, z]): default = four legs/skids under booms or fuselage. Integrated gear
      // (e.g. tailsitter fin-tip pads) is much cleaner and sets its own value.
      const gc = gp.CdA;
      const CdA = Array.isArray(gc) && gc.length === 3 ? gc.map((v) => num(v, 0)) : Number.isFinite(gc) ? [gc, 0.8 * gc, 0.4 * gc] : [0.0025, 0.002, 0.001];
      let gpos = [0.5 * (num(gp.xFront, 0) + num(gp.xRear, 0)), 0, num(gp.z, 0.25) - 0.05];
      if (Array.isArray(gp.points) && gp.points.length) {
        const mp = cpts.slice(0, nMain).reduce((a, q) => vAdd(a, q), [0, 0, 0]);
        gpos = [mp[0] / nMain, 0, mp[2] / nMain];
      }
      bodies.push({ name: 'gear', pos: B(gpos), CdA });
    }
    bodies.push({ name: 'misc (antennas, payload window, cooling)', pos: B(fusCenter), CdA: [0.0015, 0.001, 0.001] });
  }

  // ---- 11. geometry parts (datum, shifted later)
  const parts = [];
  let pid = 0;
  const part = (o) => { const id = o.id || `${o.type}-${pid++}`; parts.push({ id, parent: null, servo: -1, pivot: null, hinge: null, color: null, ...o, id }); return id; };
  part({ id: 'fuselage', type: 'fuselage', center: fusCenter.slice(), length: fusL, width: fusW, height: fusH, noseFraction: num(fus.noseFraction, 0.3) });
  for (const pn of panels) {
    const sf = surfaces[pn.surface];
    const segIds = [];
    for (const sg of pn.segs) {
      const rootLE = vAdd(sg.p0, vScale(pn.axes.x, sg.c0 / 4));
      const tipLE = vAdd(sg.p1, vScale(pn.axes.x, sg.c1 / 4));
      const id = part({
        id: `panel-${pn.name}-${segIds.length}`, type: 'panel', rootLE, tipLE, rootChord: sg.c0, tipChord: sg.c1, thickness: pn.tc, normal: sf.zAxis.slice(),
        surface: pn.surface, incidence: pn.incidence || 0, camber: pn.group === 'wing' || pn.group === 'rearwing' ? 0.03 : 0,
        servo: pn.tilt >= 0 ? pn.tilt : -1, pivot: pn.tilt >= 0 ? pn.pivot.slice() : null, hinge: pn.tilt >= 0 ? [0, 1, 0] : null,
      });
      segIds.push({ id, sg });
    }
    for (const fd of pn.flapDefs) {
      const a = fd.a * pn.L, b = fd.b * pn.L;
      for (const { id, sg } of segIds) {
        const s0 = Math.max(a, sg.s0), s1 = Math.min(b, sg.s1);
        if (s1 - s0 < 1e-4) continue;
        const cAt = (s) => sg.c0 + ((sg.c1 - sg.c0) * (s - sg.s0)) / (sg.s1 - sg.s0);
        const pAt = (s) => vAdd(sg.p0, vScale(vSub(sg.p1, sg.p0), (s - sg.s0) / (sg.s1 - sg.s0)));
        const hinge = (s) => vAdd(pAt(s), vScale(pn.axes.x, cAt(s) / 4 - (1 - fd.E) * cAt(s)));
        part({
          type: 'flap', parent: id, hingeRoot: hinge(s0), hingeTip: hinge(s1), rootChord: fd.E * cAt(s0), tipChord: fd.E * cAt(s1),
          normal: sf.zAxis.slice(), servo: fd.servo, gain: 1, surface: pn.surface,
        });
      }
    }
  }
  for (const b of boomList) {
    if (b.role) part({ id: b.name, type: 'boom', start: b.start.slice(), end: b.end.slice(), radius: b.radius, role: b.role, rotor: b.rotor });
    else part({ id: b.name, type: 'boom', start: b.start.slice(), end: b.end.slice(), radius: b.radius });
  }
  // cross-shaft (E5): boom-type part (clearance, strike sweep, mesh) of the fairing envelope (bare: the shaft); fixed fairing
  for (const sh of shaftList) part({ id: sh.name, type: 'boom', start: sh.start.slice(), end: sh.end.slice(), radius: sh.thick / 2, role: 'crossShaft', chord: sh.chord, shaftDiameter: sh.d, servo: -1, tiltServoDriven: sh.servo });
  rotors.forEach((r, i) => {
    const meta = rotorMeta[i];
    let nid;
    if (meta.tiltOwn) {
      const off = meta.pivotOffset;
      const c = vScale(vAdd(r.pivot, r.hub), 0.5);
      nid = part({ id: `nacelle-${r.name}`, type: 'nacelle', center: vSub(c, vScale(r.axis, off >= 0 ? 0.01 : -0.01)), axis: r.axis.slice(), length: Math.abs(off) + 0.05, radius: meta.motorR, servo: r.tiltServo, pivot: r.pivot.slice(), hinge: r.hinge.slice(), rotor: i });
    } else {
      const sgn = r.pusher ? -1 : 1;
      nid = part({ id: `nacelle-${r.name}`, type: 'nacelle', center: vSub(r.hub, vScale(r.axis, sgn * 0.035)), axis: r.axis.slice(), length: 0.06, radius: meta.motorR, rotor: i,
        servo: r.tiltServo >= 0 ? r.tiltServo : -1, pivot: r.tiltServo >= 0 ? r.pivot.slice() : null, hinge: r.tiltServo >= 0 ? r.hinge.slice() : null });
    }
    part({ id: `prop-${r.name}`, type: 'prop', parent: nid, rotor: i, hub: r.hub.slice(), axis: r.axis.slice(), radius: r.R, blades: r.blades, servo: r.tiltServo, pivot: r.tiltServo >= 0 ? r.pivot.slice() : null, hinge: r.tiltServo >= 0 ? r.hinge.slice() : null });
  });
  if (gearMass > 0) {
    const pts = cpts.slice(0, nMain).concat(cpts.slice(nMain));
    const attach = pts.map((q) => {
      const onBoom = booms && Math.abs(Math.abs(q[1]) - boomY) < 0.03;
      const zTop = onBoom ? num(booms.z, 0.02) : Math.abs(q[1]) > fusW / 2 + 0.05 ? num(p.wing.z, 0) : fusZ + fusH / 2 - 0.01;
      return [q[0], Math.abs(q[1]) > fusW / 2 + 0.05 || onBoom ? q[1] : Math.sign(q[1]) * fusW * 0.4, zTop];
    });
    part({ id: 'gear', type: 'gear', points: pts.map((q) => q.slice()), attach, radius: 0.006 });
  }
  part({ id: 'box-payload', type: 'box', center: [p.payload.x, 0, p.payload.z], size: p.payload.bay.slice(), label: 'payload bay' });
  part({ id: 'box-battery', type: 'box', center: battBox.pos.slice(), size: battBox.dims.slice(), label: `battery ${bt.S}S${bt.P}P` });
  part({ id: 'box-avionics', type: 'box', center: [p.avionics.x, 0, p.avionics.z], size: [0.16, 0.10, 0.05], label: 'avionics' });
  // CAD parts (other than the battery, drawn above) as their bounding boxes
  comps.forEach((c, i) => {
    if (!c.cad || c === cadBatt || !Array.isArray(c.dims) || !c.dims.every((v) => v > 0)) return;
    part({ id: `cad-${i}`, type: 'box', center: c.pos.slice(), size: c.dims.slice(), label: c.name, cad: true });
  });

  // ---- 12. aerodynamic reference, neutral point, static margin
  const ref = {};
  let xMacLE, cRef, xacRef;
  if (p.rearWing && wingInfo.rearWing) {
    const f = wingInfo.wing, r = wingInfo.rearWing;
    const S = f.area + r.area;
    cRef = (f.area * f.mac + r.area * r.mac) / S;
    // equivalent single wing: its aerodynamic centre is the wings-only neutral point (lift slopes, η, downwash)
    const wf = f.aero.CLalpha * f.area * (f.halves[0].surf.eta ?? 1) * f.halves[0].h.cG ** 2;
    const wr = r.aero.CLalpha * r.area * (r.halves[0].surf.eta ?? 1) * (1 - (r.halves[0].surf.downwash?.dEpsDAlpha ?? f.downwashSpec.dEpsDAlpha)) * r.halves[0].h.cG ** 2;
    xacRef = (wf * f.xac + wr * r.xac) / (wf + wr);
    xMacLE = xacRef + cRef / 4;
    ref.S = S; ref.b = Math.max(p.wing.span, p.rearWing.span); ref.c = cRef; ref.AR = ref.b * ref.b / S;
  } else {
    cRef = mainWing.mac; xacRef = mainWing.xac; xMacLE = mainWing.macLE;
    ref.S = mainWing.area; ref.b = p.wing.span; ref.c = cRef; ref.AR = mainWing.stats.AR;
  }
  // lifting-surface geometry (relative to the CG) and the reference-cruise lift split (lift-tilt term, header)
  const LIFT_GROUPS = new Set(['wing', 'rearwing', 'canard']);
  const sg = [];
  for (const s of surfaces) {
    const nz = s.zAxis[2];
    if (Math.abs(nz) < 1e-6) continue;
    let A = 0, Ax = 0, Az = 0;
    for (const sp of s.strips) { A += sp.area; Ax += sp.area * sp.pos[0]; Az += sp.area * sp.pos[2]; }
    const aEff = s.CLalpha * (s.eta ?? 1) * (1 - (s.downwash ? s.downwash.dEpsDAlpha : 0)) * nz * nz;
    sg.push({ s, A, x: Ax / A - cg[0], z: Az / A - cg[2], aEff, w: aEff * A, lift: LIFT_GROUPS.has(s.group) });
  }
  const qRef = 0.5 * RHO0 * V_REF * V_REF;
  {
    // lift per group at V_REF: one lifting group carries W; two (tandem/canard) share it by moment balance
    const groups = new Map();
    for (const g of sg) if (g.lift) {
      const e = groups.get(g.s.group) || { A: 0, Ax: 0 };
      e.A += g.A; e.Ax += g.A * g.x; groups.set(g.s.group, e);
    }
    const ge = [...groups.values()].map((e) => ({ ...e, x: e.Ax / e.A, L: 0 }));
    if (ge.length === 1) ge[0].L = W;
    else if (ge.length >= 2) {
      ge.sort((a, b) => b.x - a.x);
      const f = ge[0], r = ge[ge.length - 1];
      const dx = f.x - r.x;
      f.L = dx > 1e-6 ? clamp((W * -r.x) / dx, 0, W) : W / 2;
      r.L = W - f.L;
    }
    for (const [name, e] of groups) {
      const L = ge.find((x) => x.A === e.A && Math.abs(x.Ax - e.Ax) < 1e-15)?.L ?? 0;
      for (const g of sg) if (g.s.group === name) g.CL = L / (qRef * e.A);
    }
  }
  const mainG = sg.find((g) => g.s.group === 'wing') || sg.find((g) => g.lift);
  let alphaB = 0;
  if (mainG && mainG.CL > 0) {
    const a = mainG.s.CLalpha;
    const cl0 = mainG.s.airfoil?.cl0 ?? 0;
    const tiltC = mainG.s.tiltServo >= 0 ? (servos.list[mainG.s.tiltServo]?.cruiseAngle ?? 0) : 0;
    alphaB = clamp((mainG.CL - (cl0 * a) / (2 * Math.PI)) / a - (mainG.s.incidence || 0) - tiltC, -10 * DEG, 15 * DEG);
  }
  const alphaW = mainG ? alphaB + (mainG.s.incidence || 0) + (mainG.s.tiltServo >= 0 ? (servos.list[mainG.s.tiltServo]?.cruiseAngle ?? 0) : 0) : 0;
  let num1 = 0, den1 = 0;
  for (const g of sg) {
    // body-axis form: ∂M/∂α = z ∂F_x/∂α − x ∂F_z/∂α with the surface force ⊥/∥ to its LOCAL flow, which is
    // turned by the downwash ε = ε0 + ε'α_w: ∂F_x/∂α = L(1 − ε') + α_loc L_α − D_α, −∂F_z/∂α = L_α − α_loc L(1 − ε')
    const dw = g.s.downwash;
    const dEps = dw ? dw.dEpsDAlpha ?? 0 : 0;
    const aLoc = alphaB - (dw ? (dw.eps0 ?? 0) + dEps * alphaW : 0);
    let xEff = g.x + g.z * aLoc;
    if (g.lift && g.CL > 0 && g.aEff > 0) {
      const Lk = g.CL * (1 - dEps);
      const dCD = (2 * g.CL * g.aEff) / (Math.PI * (g.s.e || 0.8) * (g.s.AR || 6));
      xEff += (g.z * (Lk - dCD) - g.x * aLoc * Lk) / g.aEff;
    }
    num1 += g.w * (xEff + cg[0]); den1 += g.w;
  }
  const xFrac = clamp((fusX0 - num(p.wing.x, 0)) / fusL, 0.1, 0.7);
  const Kf = interp1(KF_X, KF_Y, xFrac);
  const CmaFus = ((Kf * fusW * fusW * fusL) / (ref.S * cRef)) / DEG;   // per rad
  let numP = 0, denP = 0;
  for (const r of rotors) {
    if (r.fwMode !== 'thrust') continue;
    let a = r.axis, h = r.hub;
    if (r.tiltServo >= 0) {
      const sv = servos.list[r.tiltServo];
      a = rodrigues(r.axis, r.hinge, sv.cruiseAngle ?? 0);
      h = rotateAboutPivot(r.hub, r.pivot, r.hinge, sv.cruiseAngle ?? 0);
    }
    if (Math.abs(a[0]) < 0.7) continue;   // not a cruise propeller in the cruise pose
    const kA = K_PROP_NORMAL * Math.PI * r.R * r.R;
    numP += kA * h[0]; denP += kA;
  }
  const xNP = (num1 + numP + ref.S * cRef * CmaFus) / (den1 + denP);
  // static margin at the CRUISE-pose CG (moving assemblies, F07); SMref / cgPct at the δ = 0 (reference) pose
  const SMref = (cg[0] - xNP) / cRef;
  const SM = (cg[0] + cgCruise[0] - xNP) / cRef;
  const cgPct = ((xMacLE - cg[0]) / cRef) * 100;
  const cgPctCruise = ((xMacLE - cg[0] - cgCruise[0]) / cRef) * 100;
  let cgWithinWing;
  if (p.rearWing && wingInfo.rearWing) {
    const rwh = wingInfo.rearWing.halves[0].h;
    cgWithinWing = cg[0] <= mainWing.halves[0].h.c4At(0)[0] + mainWing.halves[0].h.cr / 4 && cg[0] >= rwh.c4At(0)[0] - 0.75 * rwh.cr;
  } else cgWithinWing = cg[0] <= xMacLE && cg[0] >= xMacLE - cRef;

  // ---- 13. shift to body frame
  for (const s of surfaces) { for (const sp of s.strips) sp.pos = B(sp.pos); if (s.pivot) s.pivot = B(s.pivot); }
  for (const r of rotors) { r.hub = B(r.hub); r.pivot = B(r.pivot); }
  const shiftKeys = ['center', 'rootLE', 'tipLE', 'hingeRoot', 'hingeTip', 'start', 'end', 'hub', 'pivot'];
  for (const pt of parts) {
    for (const k of shiftKeys) if (Array.isArray(pt[k]) && pt[k].length === 3 && typeof pt[k][0] === 'number') pt[k] = B(pt[k]);
    if (pt.points) pt.points = pt.points.map(B);
    if (pt.attach) pt.attach = pt.attach.map(B);
  }
  const components = comps.map((c) => ({
    name: c.name, group: c.group, mass: c.mass, pos: B(c.pos), shape: c.shape || 'point', dims: c.dims || (c.shape === 'panel' ? [c.chord, c.span, c.thickness] : c.shape === 'cylinder' ? [c.length, 2 * c.radius, 2 * c.radius] : null),
    // CAD parts keep their pipeline fields (role → sensor mounts / thermal nodes, area, material, mesh, rotor)
    // central inertia tensor (body axes, kg·m²) so exports to the CG calculator / CAD round-trip exactly
    inertia: componentInertia(c),
    ...(c.shape === 'cylinder' && c.axis ? { axis: Array.isArray(c.axis) ? c.axis.slice() : c.axis } : {}),
    ...(Number.isInteger(c.tiltServo) && c.tiltServo >= 0 ? { tiltServo: c.tiltServo } : {}),
    ...(c.cad ? { cad: true, role: c.role, area: c.area, material: c.material, mesh: c.mesh, rotor: c.rotor } : {}),
  }));

  // ---- 14. model
  const battery = {
    chemistry: bt.chemistry || 'liion', S: Math.round(bt.S), P: Math.round(bt.P), cellAh: num(bt.cellAh, 4.5), cellR0: num(bt.cellR0, 0.015),
    cellMass: num(bt.cellMass, 0.07), cutoffPerCell: num(bt.cutoffPerCell, bt.chemistry === 'lipo' ? 3.3 : 3.0), maxCellA: num(bt.maxCellA, 45),
    name: bt.cellName || '', mass: battMass, overheadFrac: num(bt.overheadFrac, 0.1),
    // lumped thermal model (battery.js packThermal): pack box for the convective area; optional overrides
    packDims: battDims.slice(),
  };
  for (const k of ['cellCp', 'packHA', 'packH', 'arrheniusB', 'wiringR']) if (num(bt[k], 0) > 0) battery[k] = bt[k];
  const inertia = mp.inertia;
  const model = {
    id: p.id || 'custom', name: p.name || p.id || 'Custom design', config: p.config || p.id || 'custom', vtolType: p.vtolType || 'tiltrotor',
    params: deepCopy(params),
    mass, cgDatum: cg.slice(), inertia, inertiaInv: m3Inverse(inertia),
    ref,
    surfaces, bodies, rotors, servos: servos.list, contacts, assemblies,
    battery, avionicsPowerW: num(p.avionics.powerW, 30),
    components,
    geometry: { parts },
    transition: deepCopy(p.transition),
    control: deepCopy(p.control),
    derived: {},
  };
  // aerodynamic model switches / parameters (physics audit F15, physics/aero.js header): separation lag per strip,
  // tail downwash lag (both integrated by physics/model.js), flap-dependent stall window (static polar, every caller)
  model.aero = aeroOptions(p.aero);
  for (const s of surfaces) s.flapStall = model.aero.flapStall;

  // ---- 15. derived metrics
  const d = model.derived;
  d.mtow = mass;
  d.emptyMass = mass - num(M.payload, 0);
  d.massBreakdown = { ...mp.breakdown };
  d.wingArea = ref.S;
  d.wingAreaProjected = (p.rearWing && wingInfo.rearWing ? wingInfo.wing.stats.Sproj + wingInfo.rearWing.stats.Sproj : mainWing.stats.Sproj);
  d.span = ref.b;
  d.mac = cRef;
  d.macLE = xMacLE;
  d.wingLoading = W / ref.S;                 // N/m²
  d.wingLoadingKg = mass / ref.S;            // kg/m²
  d.neutralPointX = xNP;                     // datum
  d.staticMarginEst = SM;
  d.staticMargin = SM;                       // cruise-pose CG (F07); d.staticMarginRefPose = δ = 0 pose
  d.staticMarginRefPose = SMref;
  d.cgPercentMAC = cgPct;                    // δ = 0 pose (tilt-rotors: hover; tilt-wing: cruise)
  d.cgPercentMACCruise = cgPctCruise;
  d.cgShiftCruiseMm = cgCruise.map((v) => 1000 * v);   // CG offset of the cruise pose from the δ = 0 CG (body axes, mm)
  d.cgWithinWing = cgWithinWing;
  d.cgX = cg[0];
  d.fuselageKf = Kf;
  // tail volumes from the surfaces: V_H = Σ S n_z² l /(S c̄) over htail/vtail (and the rear wing of a tandem,
  // relative to the front wing), V_V = Σ S n_y² l /(S b) over vtail/fin; l = x_ac,wing − x_strip
  {
    let vh = 0, vv = 0;
    const xw = mainWing.xac - cg[0];   // body frame (strips are already shifted)
    for (const s of surfaces) {
      const hz = s.group === 'htail' || s.group === 'vtail' || s.group === 'rearwing';
      const vy = s.group === 'vtail' || s.group === 'fin';
      if (!hz && !vy) continue;
      for (const sp of s.strips) {
        const l = xw - sp.pos[0];
        if (hz) vh += sp.area * s.zAxis[2] ** 2 * l;
        if (vy) vv += sp.area * s.zAxis[1] ** 2 * l;
      }
    }
    d.tailVolume = { VH: vh / (ref.S * cRef), VV: vv / (ref.S * ref.b) };
  }
  d.batteryWh = nCells * battery.cellAh * 3.6;
  d.batteryMass = battMass;
  d.packVoltageNominal = battery.S * 3.6;
  // stall speed (clean, wing CLmax; tandem: area-weighted)
  let CLmaxW = mainWing.aero.airfoil.clmax;
  if (p.rearWing && wingInfo.rearWing) CLmaxW = (wingInfo.wing.area * wingInfo.wing.aero.airfoil.clmax + wingInfo.rearWing.area * wingInfo.rearWing.aero.airfoil.clmax) / ref.S;
  d.CLmax = CLmaxW;
  d.vStall = Math.sqrt((2 * W) / (RHO0 * ref.S * CLmaxW));
  // parasite drag estimate (surfaces: cd0 on planform, bodies, stopped rotor blades ≈ 0.001 m² each)
  let cda = 0;
  for (const s of surfaces) for (const sp of s.strips) cda += s.airfoil.cd0 * sp.area * (s.group === 'fin' || s.group === 'htail' || s.group === 'vtail' ? 1.0 : 1.0);
  for (const b of bodies) cda += bodyAxialCdA(b, cruisePose);
  for (const r of rotors) if (r.fwMode === 'off') cda += 0.002 * (r.D / 0.5) ** 2 * 0.5;
  d.CdA0 = cda;
  d.CD0 = cda / ref.S;
  // static thrust and hover balance
  const tw = staticThrustToWeight(model);
  const twSag = staticThrustToWeight(model, { sag: true });
  d.TW = tw.TW;                      // Σ T_max / W, 50 % SoC OCV, FM 0.65 (SKY3-009 convention)
  d.TWbalanced = tw.TWbalanced;      // first rotor to saturate in a moment-balanced hover
  d.TWsag = twSag.TW;                // same with the pack IR drop at full-throttle current
  d.TWbalancedSag = twSag.TWbalanced;
  d.fullThrottleBusCurrent = twSag.Ibus;
  d.hoverShares = tw.shares;
  d.staticThrust = tw.perRotor.map((o) => o.T);
  d.twBusVoltage = tw.Vbus;
  // disk loading (hover rotors), per group from the balanced hover shares
  const dl = {};
  let Asum = 0;
  rotors.forEach((r, i) => {
    if (r.role === 'cruise') return;
    const A = Math.PI * r.R * r.R;
    Asum += A;
    if (!dl[r.group]) dl[r.group] = { T: 0, A: 0 };
    dl[r.group].T += tw.shares[i] || 0; dl[r.group].A += A;
  });
  d.diskLoading = Asum > 0 ? W / Asum : 0;
  d.diskLoadingByGroup = Object.fromEntries(Object.entries(dl).map(([k, v]) => [k, v.A > 0 ? v.T / v.A : 0]));
  d.diskArea = Asum;
  d.payloadBay = { length: p.payload.bay[0], width: p.payload.bay[1], height: p.payload.bay[2] };
  d.packaging = packagingCheck(p, battBox.pos, battBox.dims);
  d.actuators = { motors: rotors.length, surfaceServos: servos.list.filter((s) => s.kind === 'surface').length, tiltServos: servos.list.filter((s) => s.kind === 'tilt').length };
  d.propClearance = propClearance(model);
  d.transport = transportCheck(model);
  if (buildNotes.length) d.buildNotes = buildNotes;   // ignored placement-study switches (E2 / E5), with the reason
  if (p.massBudget) {
    const budget = Object.values(p.massBudget).reduce((a, b) => a + (Number(b) || 0), 0);
    d.massBudgetTotal = budget;
    d.massVsBudget = mass / budget - 1;
  }
  return model;
}

/**
 * Internal packaging: payload bay, battery and avionics boxes (axis-aligned, datum) must lie inside the fuselage
 * envelope (box L×W×H; nose/tail taper ignored) and must not overlap each other.
 */
function packagingCheck(p, battPos, battDims) {
  const f = p.fuselage;
  const boxes = [
    { name: 'payload bay', c: [p.payload.x, 0, p.payload.z], s: p.payload.bay },
    { name: 'battery', c: battPos, s: battDims },
    { name: 'avionics', c: [p.avionics.x, 0, p.avionics.z], s: [0.16, 0.10, 0.05] },
  ];
  const lo = [f.xNose - f.length, -f.width / 2, f.z - f.height / 2], hi = [f.xNose, f.width / 2, f.z + f.height / 2];
  const issues = [];
  const tol = 1e-6;
  for (const b of boxes) {
    for (let k = 0; k < 3; k++) {
      if (b.c[k] - b.s[k] / 2 < lo[k] - tol || b.c[k] + b.s[k] / 2 > hi[k] + tol) { issues.push(`${b.name} outside fuselage (${'xyz'[k]})`); break; }
    }
  }
  for (let i = 0; i < boxes.length; i++) for (let j = i + 1; j < boxes.length; j++) {
    const a = boxes[i], b = boxes[j];
    let overlap = true;
    for (let k = 0; k < 3; k++) if (Math.abs(a.c[k] - b.c[k]) >= (a.s[k] + b.s[k]) / 2 - tol) overlap = false;
    if (overlap) issues.push(`${a.name} overlaps ${b.name}`);
  }
  return { ok: issues.length === 0, issues };
}

/** Spanwise cut positions y ≥ 0 (projected) of a wing split into n pieces (see transportCheck). */
function wingCuts(w, n) {
  const bh = w.span / 2;
  if (n <= 1) return [];
  if (n % 2 === 0) {
    const k = n / 2;
    const cuts = [0];
    for (let i = 1; i < k; i++) cuts.push((bh * i) / k);
    return cuts;
  }
  const wc = n === 3 && num(w.centerSpan, 0) > 0 ? Math.min(w.centerSpan, w.span * 0.9) : w.span / n;
  const k = (n - 1) / 2;
  const cuts = [];
  for (let i = 0; i < k; i++) cuts.push(wc / 2 + ((bh - wc / 2) * i) / k);
  return cuts;
}

// ------------------------------------------------------------------------------------------ static thrust
/**
 * Full-throttle static thrust of one rotor from blade-element + momentum theory with an assumed figure of
 * merit (see header). opts: { Vbus = 22.2 V, FM = 0.65 }.
 */
export function estimateStaticThrust(rotor, rho = RHO0, opts = {}) {
  const FM = opts.FM ?? 0.65, V = opts.Vbus ?? 22.2;
  const R = rotor.R ?? rotor.D / 2, A = Math.PI * R * R;
  const bl = rotor.blade || {};
  const sigma = ((rotor.blades ?? 2) * num(bl.chordRatio75, 0.1175)) / Math.PI;
  const a = num(bl.cla, 6.2);
  const pitch = rotor.pitch ?? R;
  const theta = Math.atan(pitch / (2 * Math.PI * 0.75 * R)) - num(bl.alpha0, -4 * DEG);
  const k = sigma * a;
  const lam = (-k / 4 + Math.sqrt((k * k) / 16 + (8 * k * theta) / 6)) / 4;
  const CT = 2 * lam * lam;
  const CQ = Math.pow(CT, 1.5) / (Math.SQRT2 * FM);
  const m = rotor.motor;
  const Kt = kvToKt(m.Kv);
  const cQ = CQ * rho * A * R * R * R;     // Q_aero = cQ Ω²
  const Imot = (Om) => Math.min((V - Kt * Om) / m.Rm, m.Imax);
  const f = (Om) => Kt * (Imot(Om) - m.I0) - cQ * Om * Om;
  let lo = 0, hi = V / Kt;
  if (f(lo) <= 0) return { T: 0, Omega: 0, rpm: 0, I: 0, Qm: 0, Pshaft: 0, Pelec: 0, CT, CQ, FM, limitedBy: 'none' };
  for (let it = 0; it < 80; it++) { const mid = 0.5 * (lo + hi); if (f(mid) > 0) lo = mid; else hi = mid; }
  const Om = 0.5 * (lo + hi);
  const I = Imot(Om), Qm = Kt * (I - m.I0);
  const T = CT * rho * A * (Om * R) ** 2;
  return { T, Omega: Om, rpm: (Om * 60) / (2 * Math.PI), I, Qm, Pshaft: Qm * Om, Pelec: (V * I) / (rotor.escEff ?? 0.95), CT, CQ, FM, limitedBy: (V - Kt * Om) / m.Rm >= m.Imax ? 'current' : 'voltage' };
}

/** Hover thrust axes (body) of each rotor: tilt servos at hoverAngle. */
function hoverAxes(model) {
  return model.rotors.map((r) => {
    if (r.tiltServo >= 0) {
      const s = model.servos[r.tiltServo];
      const d = s.hoverAngle ?? s.init ?? 0;
      return { axis: rodrigues(r.axis, r.hinge, d), hub: rotateAboutPivot(r.hub, r.pivot, r.hinge, d) };
    }
    return { axis: r.axis.slice(), hub: r.hub.slice() };
  });
}

/**
 * Static thrust-to-weight (all non-cruise rotors at full throttle, hover pose) and the moment-balanced value.
 * opts: { FM = 0.65, vPerCell = mid-charge (50 % SoC) OCV (3.67 V Li-ion, 3.84 V LiPo, battery.js tables),
 *         sag = false (true: subtract the pack IR drop at the full-throttle bus current), rho = 1.225 }.
 * Without sag this matches the convention of analysis/performance.js (terminal voltage at 50 % SoC, I = 0).
 * TW = Σ T_i (a_i·up) / W;  TWbalanced = min_i T_max,i / T_hover,i with the min-norm hover thrust shares that
 * satisfy ΣT_i a_i·up = W and zero pitch/roll moment about the CG.
 */
export function staticThrustToWeight(model, opts = {}) {
  const bt = model.battery;
  const FM = opts.FM ?? 0.65, rho = opts.rho ?? RHO0, vCell = opts.vPerCell ?? (bt.chemistry === 'lipo' ? 3.84 : 3.67);
  const Rpack = (bt.S * (bt.cellR0 ?? 0.015)) / bt.P + 0.003;
  const W = model.mass * G0;
  const tailsitter = (model.vtolType || '').startsWith('tail');
  const up = tailsitter ? [1, 0, 0] : [0, 0, -1];
  const ha = hoverAxes(model);
  const use = model.rotors.map((r) => r.role !== 'cruise');
  let V = bt.S * vCell;
  let per = [];
  let Ibus = 0;
  for (let it = 0; it < (opts.sag ? 6 : 1); it++) {
    per = model.rotors.map((r, i) => (use[i] ? estimateStaticThrust(r, rho, { Vbus: V, FM }) : { T: 0, I: 0 }));
    Ibus = per.reduce((s, o, i) => s + (o.I > 0 ? o.I / (model.rotors[i].escEff ?? 0.95) : 0), 0) + (model.avionicsPowerW || 0) / V;
    if (opts.sag) V = Math.max(0.5 * bt.S * vCell, bt.S * vCell - Ibus * Rpack);
  }
  let Tup = 0;
  per.forEach((o, i) => { if (use[i]) Tup += o.T * Math.max(0, vDot(ha[i].axis, up)); });
  // hover shares
  const idx = model.rotors.map((_, i) => i).filter((i) => use[i]);
  const e1 = tailsitter ? [0, 1, 0] : [1, 0, 0];
  const e2 = vCross(up, e1);
  const rows = [idx.map((i) => vDot(ha[i].axis, up))];
  rows.push(idx.map((i) => vDot(vCross(ha[i].hub, ha[i].axis), e1)));
  rows.push(idx.map((i) => vDot(vCross(ha[i].hub, ha[i].axis), e2)));
  // damped least squares (= min-norm when under-determined); the force row is weighted strongly so that it is
  // met exactly when the moment rows cannot be (two-rotor Osprey with a CG offset: trimmed by nacelle tilt)
  const wF = 10;
  const Aw = rows.map((row, k) => row.map((v) => v * (k === 0 ? wF : 1)));
  let T = dampedLS(Aw, [W * wF, 0, 0]);
  if (!T || T.some((t) => !Number.isFinite(t))) T = idx.map(() => W / Math.max(1, idx.length));
  const shares = model.rotors.map(() => 0);
  idx.forEach((i, k) => { shares[i] = T[k]; });
  let bal = Infinity;
  idx.forEach((i) => { if (shares[i] > 1e-3 * W) bal = Math.min(bal, per[i].T / shares[i]); });
  return { TW: Tup / W, TWbalanced: Number.isFinite(bal) ? bal : 0, perRotor: per, shares, Vbus: V, Ibus };
}

// ------------------------------------------------------------------------------------------ prop clearance
/** Distance from point q to a disc (centre c, unit normal a, radius R). */
function pointDiscDistance(q, c, a, R) {
  const d = vSub(q, c);
  const ax = vDot(d, a);
  const radial = vSub(d, vScale(a, ax));
  const rr = vNorm(radial);
  if (rr <= R) return { dist: Math.abs(ax), radial: rr };
  return { dist: Math.hypot(rr - R, ax), radial: rr };
}

function propClearance(model) {
  // structure samples in body frame: { q, pad, owner }
  const samples = [];
  const servoHover = model.servos.map((s) => (s.kind === 'tilt' ? (s.hoverAngle ?? s.init ?? 0) : 0));
  const servoCruise = model.servos.map((s) => (s.kind === 'tilt' ? (s.cruiseAngle ?? s.hoverAngle ?? 0) : 0));
  const structure = (angles) => {
    const out = [];
    for (const s of model.surfaces) {
      const ang = s.tiltServo >= 0 ? angles[s.tiltServo] : 0;
      const tc = s.group === 'fin' ? 0.09 : 0.12;
      for (const sp of s.strips) {
        const le = vAdd(sp.pos, vScale(s.xAxis, sp.chord / 4));
        const te = vAdd(sp.pos, vScale(s.xAxis, -0.75 * sp.chord));
        const mid = vAdd(sp.pos, vScale(s.xAxis, -0.25 * sp.chord));
        for (const q of [le, mid, te]) out.push({ q: s.tiltServo >= 0 && ang ? rotateAboutPivot(q, s.pivot, s.hinge, ang) : q, pad: 0.5 * tc * sp.chord, owner: `surface:${s.name}` });
      }
    }
    for (const pt of model.geometry.parts) {
      if (pt.type === 'boom') {
        const L = vNorm(vSub(pt.end, pt.start));
        const n = Math.max(2, Math.ceil(L / 0.04));
        for (let k = 0; k <= n; k++) out.push({ q: vAdd(pt.start, vScale(vSub(pt.end, pt.start), k / n)), pad: pt.radius, owner: pt.id });
      } else if (pt.type === 'fuselage') {
        const [cx, cy, cz] = pt.center;
        for (let i = 0; i <= 10; i++) for (const [sy, sz] of [[-1, -1], [1, -1], [-1, 1], [1, 1], [0, -1], [0, 1], [-1, 0], [1, 0]]) {
          out.push({ q: [cx + pt.length * (i / 10 - 0.5), cy + 0.5 * sy * pt.width * 0.9, cz + 0.5 * sz * pt.height * 0.9], pad: 0, owner: 'fuselage' });
        }
      }
    }
    return out;
  };
  let minStructure = Infinity, minGround = Infinity, minRotor = Infinity, worst = '';
  const tailsitter = (model.vtolType || '').startsWith('tail');
  const gb = tailsitter ? [-1, 0, 0] : [0, 0, 1];
  const ground = Math.max(...model.contacts.map((c) => vDot(c.pos, gb)));
  for (const [label, angles] of [['hover', servoHover], ['cruise', servoCruise]]) {
    const st = structure(angles);
    const discs = model.rotors.map((r) => {
      const d = r.tiltServo >= 0 ? angles[r.tiltServo] : 0;
      return { axis: d ? rodrigues(r.axis, r.hinge, d) : r.axis, hub: d ? rotateAboutPivot(r.hub, r.pivot, r.hinge, d) : r.hub, R: r.R, name: r.name };
    });
    discs.forEach((dk, i) => {
      for (const s of st) {
        const { dist, radial } = pointDiscDistance(s.q, dk.hub, dk.axis, dk.R);
        if (radial < 0.045 && Math.abs(vDot(vSub(s.q, dk.hub), dk.axis)) < 0.15) continue;   // own motor / pod mount
        const c = dist - s.pad;
        if (c < minStructure) { minStructure = c; worst = `${dk.name} (${label}) ↔ ${s.owner}`; }
      }
      for (let j = i + 1; j < discs.length; j++) {
        const o = discs[j];
        // sample the rim of disc i against disc j and vice versa
        for (const [A, Bd] of [[dk, o], [o, dk]]) {
          const u = Math.abs(A.axis[0]) < 0.9 ? vNormalize(vCross(A.axis, [1, 0, 0])) : vNormalize(vCross(A.axis, [0, 1, 0]));
          const v = vCross(A.axis, u);
          for (let k = 0; k < 24; k++) {
            const th = (2 * Math.PI * k) / 24;
            const q = vAdd(A.hub, vAdd(vScale(u, A.R * Math.cos(th)), vScale(v, A.R * Math.sin(th))));
            const c = pointDiscDistance(q, Bd.hub, Bd.axis, Bd.R).dist;
            if (c < minRotor) minRotor = c;
          }
        }
      }
      if (label === 'hover') {
        const low = vDot(dk.hub, gb) + dk.R * Math.sqrt(Math.max(0, 1 - vDot(dk.axis, gb) ** 2));
        minGround = Math.min(minGround, ground - low);
      }
    });
  }
  if (!Number.isFinite(minRotor)) minRotor = Infinity;
  // tilt-range sweep (every tilting rotor over its servo travel): a strike inside the servo limits fails the check
  const tilt = tiltClearanceSweep(model);
  const tiltNote = tilt.servos.filter((s) => !s.ok).map((s) => `${s.name}: strike ${s.strikeBackDeg != null && s.strikeBackDeg >= s.rangeDeg[0] ? s.strikeBackDeg : s.strikeFwdDeg}° inside [${s.rangeDeg.join(', ')}]° (strike-free ${s.strikeFreeRange.join('…')}°)`);
  const ok = minStructure >= 0.015 && minGround >= 0.05 && minRotor >= 0.01 && tilt.ok;
  return {
    ok, minStructure, minGround, minRotor: Number.isFinite(minRotor) ? minRotor : null, worst, tilt, tiltOk: tilt.ok,
    note: `closest: ${worst} ${fmtmm(minStructure)} mm; ground ${fmtmm(minGround)} mm${Number.isFinite(minRotor) ? `; rotor–rotor ${fmtmm(minRotor)} mm` : ''} (hover & cruise poses)` +
      (tilt.servos.length ? (tilt.ok ? `; tilt range strike-free (≥ ${fmtmm(tilt.marginM)} mm)` : `; TILT-RANGE PROP STRIKE (< ${fmtmm(tilt.marginM)} mm): ${tiltNote.join('; ')}`) : ''),
  };
}

// ------------------------------------------------------------------------------------------ tilt-range prop clearance
/** Disc-to-structure margin (m) that defines a tilt servo's strike angle and its strike-free range (placement-study E4 / F7):
 *  the first servo angle, going from the hover angle towards either limit, at which a turning prop disc comes closer than
 *  this to any structure (blade flex, rigging and servo overshoot). Contact = clearance ≤ 0. */
export const TILT_STRIKE_MARGIN = 0.010;

/**
 * Tilt-range clearance sweep (physics audit follow-up F7 / placement-study extension E4). Every rotor carried by a tilt
 * servo is swept over that servo's travel [min − extendDeg, max + extendDeg] in stepDeg steps, starting at the hover angle,
 * against the structure: booms, wing / tail / fin panels (strips; a tilting wing turns with its servo), the fuselage, the
 * nacelles and pod structure of the OTHER rotors (moving with their own servo) and the gear legs. Booms, nacelles and gear
 * legs are capsules (segment + radius) whose distance to the disc is found by sampling at ≤ 20 mm and refining the closest
 * sample by golden-section search, so the result does not depend on the sampling of the tube. The rotor's own motor / pod
 * mount (within 45 mm of the hub axis and 150 mm along it) is excluded, as in the static-pose check. Other servos sit at
 * their hover angle.
 * opts: { stepDeg = 0.5, marginM = TILT_STRIKE_MARGIN, extendDeg = 0 }.
 * Returns { ok, marginM, stepDeg, rotors: [{ rotor, servo, rangeDeg, strikeBackDeg, contactBackDeg, strikeFwdDeg, contactFwdDeg,
 *   ownerBack, ownerFwd, minClearance, minAtDeg, minOwner, strikeFreeRange }], servos: [{ servo, name, rangeDeg, strikeBackDeg,
 *   contactBackDeg, strikeFwdDeg, contactFwdDeg, strikeFreeRange, ok }] }. "Back" = from the hover angle towards the servo
 * minimum, "Fwd" = towards the maximum; an angle is null when the swept range holds no strike / contact on that side.
 * strikeFreeRange = [lo, hi] (deg): the largest whole-degree range inside the servo limits that contains the hover angle
 * and keeps ≥ marginM at every swept angle (the limits themselves when nothing strikes inside them). ok: no strike inside
 * any servo's limits. The top-level strikeFreeRange is the range common to all tilt servos (null without any). Pod beams and
 * tilt cross-shafts (placement-study E2 / E5) are boom-type parts and so take part as fixed capsules.
 */
export function tiltClearanceSweep(model, opts = {}) {
  const step = (opts.stepDeg ?? 0.5) * DEG, margin = opts.marginM ?? TILT_STRIKE_MARGIN, ext = (opts.extendDeg ?? 0) * DEG;
  const servos = model.servos || [];
  const hoverOf = (j) => { const s = servos[j]; return s && s.kind === 'tilt' ? (s.hoverAngle ?? s.init ?? 0) : 0; };
  const poseAt = (j, sweptServo, d) => (j === sweptServo ? d : hoverOf(j));
  // structure in the δ = 0 pose: capsules { a, b, pad, owner, servo, pivot, hinge } and points { q, pad, owner, servo, ... }
  const caps = [], pts = [];
  const parts = (model.geometry && model.geometry.parts) || [];
  for (const pt of parts) {
    if (pt.type === 'boom') caps.push({ a: pt.start, b: pt.end, pad: pt.radius || 0, owner: pt.id, servo: -1 });
    else if (pt.type === 'nacelle') {
      const half = vScale(pt.axis, 0.5 * (pt.length || 0));
      caps.push({ a: vSub(pt.center, half), b: vAdd(pt.center, half), pad: pt.radius || 0, owner: pt.id, servo: pt.servo ?? -1, pivot: pt.pivot, hinge: pt.hinge, rotor: pt.rotor });
    } else if (pt.type === 'gear' && Array.isArray(pt.points)) {
      pt.points.forEach((q, k) => { const at = pt.attach && pt.attach[k]; if (at) caps.push({ a: at, b: q, pad: pt.radius || 0, owner: `${pt.id}-${k}`, servo: -1 }); });
    } else if (pt.type === 'fuselage') {
      const [cx, cy, cz] = pt.center;
      for (let i = 0; i <= 10; i++) for (const [sy, sz] of [[-1, -1], [1, -1], [-1, 1], [1, 1], [0, -1], [0, 1], [-1, 0], [1, 0]]) {
        pts.push({ q: [cx + pt.length * (i / 10 - 0.5), cy + 0.5 * sy * pt.width * 0.9, cz + 0.5 * sz * pt.height * 0.9], pad: 0, owner: 'fuselage', servo: -1 });
      }
    }
  }
  for (const s of model.surfaces || []) {
    const tc = s.group === 'fin' ? 0.09 : 0.12;
    for (const sp of s.strips) for (const f of [0.25, 0, -0.25, -0.5, -0.75]) {
      pts.push({ q: vAdd(sp.pos, vScale(s.xAxis, f * sp.chord)), pad: 0.5 * tc * sp.chord, owner: `surface:${s.name}`, servo: s.tiltServo >= 0 ? s.tiltServo : -1, pivot: s.pivot, hinge: s.hinge });
    }
  }
  const dg = (x) => Math.round((x / DEG) * 1e6) / 1e6;   // rad → deg, float noise removed
  const moveQ = (q, o, ang) => (o.servo >= 0 && ang && o.pivot && o.hinge ? rotateAboutPivot(q, o.pivot, o.hinge, ang) : q);
  const results = [];
  model.rotors.forEach((r, ri) => {
    const j = r.tiltServo;
    if (!(j >= 0) || !servos[j] || servos[j].kind !== 'tilt' || !r.pivot || !r.hinge) return;
    const sv = servos[j];
    const h0 = hoverOf(j);
    // structure that does not move with this servo: fixed for the whole sweep
    const fixedCaps = [], movCaps = [], fixedPts = [], movPts = [];
    // structure turned by the same servo about the same hinge line as the rotor (a tilting wing and its rotors) keeps its
    // distance to the disc: evaluated once (rigidCaps / rigidPts at the hover angle) and used as a constant
    const sameHinge = (o) => o.pivot && o.hinge && vNorm(vSub(o.pivot, r.pivot)) < 1e-9 && vNorm(vSub(o.hinge, r.hinge)) < 1e-9;
    const rigidCaps = [], rigidPts = [];
    for (const c of caps) {
      if (c.rotor === ri) continue;   // own nacelle / motor
      if (c.servo === j) (sameHinge(c) ? rigidCaps : movCaps).push(c);
      else { const ang = poseAt(c.servo, j, 0); fixedCaps.push({ ...c, a: moveQ(c.a, c, ang), b: moveQ(c.b, c, ang) }); }
    }
    for (const p of pts) {
      if (p.servo === j) (sameHinge(p) ? rigidPts : movPts).push(p);
      else fixedPts.push({ ...p, q: moveQ(p.q, p, poseAt(p.servo, j, 0)) });
    }
    const fp = new Float64Array(4 * fixedPts.length);   // flat x, y, z, pad for the pruning bound
    fixedPts.forEach((p, k) => { fp[4 * k] = p.q[0]; fp[4 * k + 1] = p.q[1]; fp[4 * k + 2] = p.q[2]; fp[4 * k + 3] = p.pad; });
    let rigid = null;   // { c, owner } of the structure rigid with the rotor
    const clearanceAt = (d) => {
      const axis = d ? rodrigues(r.axis, r.hinge, d) : r.axis, hub = d ? rotateAboutPivot(r.hub, r.pivot, r.hinge, d) : r.hub;
      let best = rigid ? rigid.c : Infinity, owner = rigid ? rigid.owner : '';
      const f = (q, pad) => {
        const dd = vSub(q, hub), ax = vDot(dd, axis);
        const rad = vNorm(vSub(dd, vScale(axis, ax)));
        if (rad < 0.045 && Math.abs(ax) < 0.15) return Infinity;   // own motor / pod mount
        return (rad <= r.R ? Math.abs(ax) : Math.hypot(rad - r.R, ax)) - pad;
      };
      const capsule = (a, b, pad, own) => {
        const L = vNorm(vSub(b, a)), n = Math.max(2, Math.ceil(L / 0.02));
        const at = (t) => f(vAdd(a, vScale(vSub(b, a), t)), pad);
        let kMin = 0, cMin = Infinity;
        for (let k = 0; k <= n; k++) { const c = at(k / n); if (c < cMin) { cMin = c; kMin = k; } }
        if (!Number.isFinite(cMin)) return;
        // golden-section refinement on the bracketing interval of the closest sample
        let lo = Math.max(0, (kMin - 1) / n), hi = Math.min(1, (kMin + 1) / n);
        const gr = 0.6180339887498949;
        let x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo), f1 = at(x1), f2 = at(x2);
        for (let it = 0; it < 30 && hi - lo > 1e-5; it++) {
          if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = at(x1); } else { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = at(x2); }
        }
        const c = Math.min(cMin, f1, f2);
        if (c < best) { best = c; owner = own; }
      };
      // lower bounds prune the exact evaluation: a disc of radius R is never closer to q than |q − hub| − R
      const segLB = (a, b, pad) => {
        const ab = vSub(b, a), L2 = vDot(ab, ab);
        const t = L2 > 0 ? clamp(vDot(vSub(hub, a), ab) / L2, 0, 1) : 0;
        return vNorm(vSub(vAdd(a, vScale(ab, t)), hub)) - r.R - pad;
      };
      if (!rigid) {
        for (const p of rigidPts) { const q = moveQ(p.q, p, d); const c = f(q, p.pad); if (c < best) { best = c; owner = p.owner; } }
        for (const c of rigidCaps) capsule(moveQ(c.a, c, d), moveQ(c.b, c, d), c.pad, c.owner);
        rigid = { c: best, owner };
      }
      const hx = hub[0], hy = hub[1], hz = hub[2], R = r.R;
      for (let k = 0, n = fixedPts.length; k < n; k++) {
        const o = k * 4, dx = fp[o] - hx, dy = fp[o + 1] - hy, dz = fp[o + 2] - hz;
        if (Math.sqrt(dx * dx + dy * dy + dz * dz) - R - fp[o + 3] >= best) continue;
        const p = fixedPts[k], c = f(p.q, p.pad);
        if (c < best) { best = c; owner = p.owner; }
      }
      for (const p of movPts) { const q = moveQ(p.q, p, d); if (vNorm(vSub(q, hub)) - r.R - p.pad >= best) continue; const c = f(q, p.pad); if (c < best) { best = c; owner = p.owner; } }
      for (const c of fixedCaps) if (segLB(c.a, c.b, c.pad) < best) capsule(c.a, c.b, c.pad, c.owner);
      for (const c of movCaps) { const a = moveQ(c.a, c, d), b = moveQ(c.b, c, d); if (segLB(a, b, c.pad) < best) capsule(a, b, c.pad, c.owner); }
      return { c: best, owner };
    };
    const res = { rotor: r.name, rotorIndex: ri, servo: j, servoName: sv.name, rangeDeg: [dg(sv.min), dg(sv.max)], hoverDeg: dg(h0), strikeBackDeg: null, contactBackDeg: null, strikeFwdDeg: null, contactFwdDeg: null, ownerBack: null, ownerFwd: null, minClearance: Infinity, minAtDeg: null, minOwner: null };
    let lastClearLo = h0, lastClearHi = h0;
    for (const [dir, lim] of [[-1, sv.min - ext], [1, sv.max + ext]]) {
      const angles = [];
      for (let k = 0; k < 2000; k++) {
        const d = h0 + dir * k * step;
        if (dir < 0 ? d < lim - 1e-9 : d > lim + 1e-9) { if (angles.length && Math.abs(angles[angles.length - 1] - lim) > 1e-9) angles.push(lim); break; }
        angles.push(d);
      }
      let strikeSeen = false;
      for (const d of angles) {
        const { c, owner } = clearanceAt(d);
        const inRange = d >= sv.min - 1e-9 && d <= sv.max + 1e-9;
        if (inRange && c < res.minClearance) { res.minClearance = c; res.minAtDeg = dg(d); res.minOwner = owner; }
        if (!strikeSeen && c < margin) {
          strikeSeen = true;
          if (dir < 0) { res.strikeBackDeg = dg(d); res.ownerBack = owner; } else { res.strikeFwdDeg = dg(d); res.ownerFwd = owner; }
        }
        if (c <= 0) { if (dir < 0) { if (res.contactBackDeg == null) res.contactBackDeg = dg(d); } else if (res.contactFwdDeg == null) res.contactFwdDeg = dg(d); }
        if (!strikeSeen && inRange) { if (dir < 0) lastClearLo = d; else lastClearHi = d; }
        if (strikeSeen && (dir < 0 ? res.contactBackDeg != null : res.contactFwdDeg != null)) break;
      }
    }
    // largest whole-degree range inside the limits that keeps the margin (limits kept exactly where nothing strikes)
    const lo = res.strikeBackDeg != null && res.strikeBackDeg * DEG >= sv.min - 1e-9 ? Math.ceil(dg(lastClearLo) - 1e-9) : dg(sv.min);
    const hi = res.strikeFwdDeg != null && res.strikeFwdDeg * DEG <= sv.max + 1e-9 ? Math.floor(dg(lastClearHi) + 1e-9) : dg(sv.max);
    res.strikeFreeRange = [lo, hi];
    if (!Number.isFinite(res.minClearance)) res.minClearance = null;
    results.push(res);
  });
  // per servo: the most restrictive of its rotors
  const bySv = new Map();
  for (const r of results) {
    const s = bySv.get(r.servo) || { servo: r.servo, name: r.servoName, rangeDeg: r.rangeDeg.slice(), strikeBackDeg: null, contactBackDeg: null, strikeFwdDeg: null, contactFwdDeg: null, strikeFreeRange: r.rangeDeg.slice(), minClearance: null, rotors: [] };
    const nearer = (a, b, dir) => (a == null ? b : b == null ? a : dir < 0 ? Math.max(a, b) : Math.min(a, b));
    s.strikeBackDeg = nearer(s.strikeBackDeg, r.strikeBackDeg, -1); s.contactBackDeg = nearer(s.contactBackDeg, r.contactBackDeg, -1);
    s.strikeFwdDeg = nearer(s.strikeFwdDeg, r.strikeFwdDeg, 1); s.contactFwdDeg = nearer(s.contactFwdDeg, r.contactFwdDeg, 1);
    s.strikeFreeRange = [Math.max(s.strikeFreeRange[0], r.strikeFreeRange[0]), Math.min(s.strikeFreeRange[1], r.strikeFreeRange[1])];
    if (r.minClearance != null) s.minClearance = s.minClearance == null ? r.minClearance : Math.min(s.minClearance, r.minClearance);
    s.rotors.push(r.rotor);
    bySv.set(r.servo, s);
  }
  const sv = [...bySv.values()].map((s) => ({ ...s, ok: s.strikeFreeRange[0] <= s.rangeDeg[0] + 1e-9 && s.strikeFreeRange[1] >= s.rangeDeg[1] - 1e-9 }));
  // design summary (placement-study E4): the strike-free range common to all tilt servos (null without tilt servos)
  const strikeFreeRange = sv.length ? [Math.max(...sv.map((s) => s.strikeFreeRange[0])) + 0, Math.min(...sv.map((s) => s.strikeFreeRange[1])) + 0] : null;   // + 0: no −0
  return { ok: sv.every((s) => s.ok), marginM: margin, stepDeg: dg(step), extendDeg: dg(ext), rotors: results, servos: sv, strikeFreeRange };
}

// ------------------------------------------------------------------------------------------ transport
/** Carver (1956): does a p×q rectangle (p ≥ q) fit in an a×b rectangle (a ≥ b)? */
function rectFits(p, q, a, b) {
  if (p < q) [p, q] = [q, p];
  if (a < b) [a, b] = [b, a];
  if (p <= a && q <= b) return true;
  if (q > b) return false;
  if (p > a) {
    const s = p * p + q * q;
    if (s < a * a) return true;
    const rhs = (2 * p * q * a + (p * p - q * q) * Math.sqrt(Math.max(0, s - a * a))) / s;
    return b >= rhs;
  }
  return false;
}

/** Bounding-box dims (sorted desc) of a set of points in the (x, span, z) frame. */
function bbox(points) {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const q of points) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], q[k]); hi[k] = Math.max(hi[k], q[k]); }
  return [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
}

/** Points occupied by a rotor in transport (tilt pods stowed in the cruise pose, folding blades folded). */
function rotorTransportPoints(model, r) {
  let axis = r.axis, hub = r.hub;
  if (r.tiltServo >= 0) {
    const s = model.servos[r.tiltServo];
    if (s && !(s.surfaces && s.surfaces.length)) { const d = s.cruiseAngle ?? 0; axis = rodrigues(r.axis, r.hinge, d); hub = rotateAboutPivot(r.hub, r.pivot, r.hinge, d); }
  }
  const pts = [hub, vAdd(hub, vScale(axis, 0.02)), vSub(hub, vScale(axis, 0.06))];
  const mr = 0.03;
  for (const q of [hub, vSub(hub, vScale(axis, 0.05))]) for (const dz of [-mr, mr]) pts.push([q[0], q[1], q[2] + dz], [q[0], q[1] + dz, q[2]]);
  if (r.tiltServo >= 0 && r.pivot) pts.push(r.pivot);
  if (r.fold) pts.push(vSub(hub, vScale(axis, 0.55 * r.R)));
  else { pts.push([hub[0] + r.R, hub[1], hub[2]], [hub[0] - r.R, hub[1], hub[2]]); }   // two-blade prop parked fore–aft
  return pts;
}

/**
 * SKY3-014 transport check of a built model (uses model.params for the split rules). Returns
 * { ok, pieces, parts:[{ name, dims:[a,b,c] (m, sorted desc), fitsOpening, fitsFloor, layer }], layers, stackHeight,
 *   largest, summary, failures, opening, floor }.
 */
export function transportCheck(model) {
  const p = model.params || {};
  const T = TRUNK;
  const cg = model.cgDatum || [0, 0, 0];
  const D = (q) => [q[0] + cg[0], q[1] + cg[1], q[2] + cg[2]];   // body → datum
  const rotorsD = model.rotors.map((r) => ({ ...r, hub: D(r.hub), pivot: D(r.pivot) }));
  const pieces = [];
  const usedRotor = new Set();
  const fusW = p.fuselage?.width ?? 0.2;
  const allParts = model.geometry?.parts || [];
  const podBeams = allParts.filter((q) => q.type === 'boom' && q.role === 'podBeam');
  const shafts = allParts.filter((q) => q.type === 'boom' && q.role === 'crossShaft');
  // wings
  const wingDefs = [['wing', p.wing]];
  if (p.rearWing) wingDefs.push(['rear wing', p.rearWing]);
  for (const [label, w] of wingDefs) {
    if (!w) continue;
    const n = Math.max(1, Math.round(w.panels ?? 1));
    const bh = w.span / 2;
    const cuts = wingCuts(w, n);
    const bounds = n === 1 ? [[-bh, bh]] : [];
    if (n > 1) {
      const allCuts = n % 2 === 0 ? [-bh, ...cuts.slice(1).map((y) => -y).reverse(), 0, ...cuts.slice(1), bh] : [-bh, ...cuts.map((y) => -y).reverse(), ...cuts, bh];
      for (let i = 0; i + 1 < allCuts.length; i++) bounds.push([allCuts[i], allCuts[i + 1]]);
    }
    const h = wingHalfGeom(w, 1);
    const tc = w.airfoil?.tc ?? 0.12;
    const tipFin = label === 'rear wing' && p.tail?.type === 'rearTipFins' ? p.tail : null;
    bounds.forEach(([y0, y1], k) => {
      const pts = [];
      const ns = 8;
      for (let i = 0; i <= ns; i++) {
        const y = y0 + ((y1 - y0) * i) / ns, ay = Math.abs(y);
        const s = ay / h.cG, c = h.chordAt(s), c4 = h.c4At(s);
        const z = c4[2];
        for (const dz of [-0.5 * tc * c - 0.01, 0.5 * tc * c + 0.01]) { pts.push([c4[0] + c / 4, y, z + dz], [c4[0] - 0.75 * c, y, z + dz]); }
      }
      // attached rotors (wing-tip nacelles, tilt-wing rotors)
      rotorsD.forEach((r, i) => {
        const g = p.rotors?.[r.group];
        if (!g || !(g.mount === 'wingtip' || g.mount === (label === 'wing' ? 'wing' : 'rearwing'))) return;
        if (r.hub[1] < Math.min(y0, y1) - 1e-6 || r.hub[1] > Math.max(y0, y1) + 1e-6) return;
        for (const q of rotorTransportPoints(model, r)) pts.push(q);
        usedRotor.add(i);
        // its pod beam (placement-study E2) stays bolted to this panel
        for (const pb of podBeams) {
          if (pb.rotor !== i) continue;
          for (const q of [D(pb.start), D(pb.end)]) for (const dz of [-pb.radius, pb.radius]) pts.push([q[0], q[1], q[2] + dz]);
        }
      });
      if (tipFin && (Math.abs(Math.abs(y0) - bh) < 1e-6 || Math.abs(Math.abs(y1) - bh) < 1e-6)) {
        const yy = Math.abs(y0) > Math.abs(y1) ? y0 : y1;
        const c4 = h.c4At(bh / h.cG);
        pts.push([c4[0], yy, c4[2] - (tipFin.finHeight ?? 0.15)]);
      }
      const box = bbox(pts);
      const dims = [box[1], box[0], box[2]].sort((a, b) => b - a);
      const centre = Math.abs(y0 + y1) < 1e-9 && n > 1 && n % 2 === 1;
      pieces.push({ name: n === 1 ? `${label} (one piece)` : centre ? `${label} centre panel` : `${label} panel ${k + 1}/${n}`, dims, centre, spanLen: Math.abs(y1 - y0) });
    });
  }
  // fuselage (+ fixed fuselage-mounted rotors, e.g. pusher)
  {
    const f = p.fuselage;
    const pts = [[f.xNose, -f.width / 2, f.z - f.height / 2], [f.xNose - f.length, f.width / 2, f.z + f.height / 2]];
    rotorsD.forEach((r, i) => {
      const g = p.rotors?.[r.group];
      if (g?.mount !== 'fuselage') return;
      // prop parked horizontally (blades along y)
      pts.push([r.hub[0] - 0.02, r.hub[1] - r.R, r.hub[2] - 0.03], [r.hub[0] + 0.02, r.hub[1] + r.R, r.hub[2] + 0.03]);
      usedRotor.add(i);
    });
    // merge a narrow integral centre-wing panel into the fuselage piece (tailsitter centre body)
    const ci = pieces.findIndex((q) => q.centre && q.spanLen <= fusW * 1.3 + 1e-9);
    let dims = bbox(pts).sort((a, b) => b - a);
    if (ci >= 0) { const c = pieces[ci].dims; dims = [Math.max(dims[0], c[0]), Math.max(dims[1], c[1]), Math.max(dims[2], c[2])].sort((a, b) => b - a); pieces.splice(ci, 1); }
    pieces.push({ name: 'fuselage', dims });
  }
  // booms (split at the wing) with their rotors
  const parts = model.geometry?.parts || [];
  for (const b of parts.filter((q) => q.type === 'boom')) {
    const s = D(b.start), e = D(b.end);
    const isPylon = b.id.startsWith('pylon');
    if (isPylon) continue;
    if (b.role === 'podBeam' || b.role === 'crossShaft') continue;   // carried by their wing panel / boom pieces (below)
    const segs = [];
    if (b.id.startsWith('boom') && p.booms?.split !== false && p.wing) {
      const h = wingHalfGeom(p.wing, 1);
      const ay = Math.abs(s[1]), sAt = Math.min(ay, h.bh) / h.cG;
      const xLE = h.c4At(sAt)[0] + h.chordAt(sAt) / 4, xTE = h.c4At(sAt)[0] - 0.75 * h.chordAt(sAt);
      if (s[0] > xLE + 0.05) segs.push([s[0], xLE, 'front']);
      if (e[0] < xTE - 0.05) segs.push([xTE, e[0], 'rear']);
      if (!segs.length) segs.push([s[0], e[0], '']);
    } else segs.push([s[0], e[0], '']);
    for (const [x0, x1, tag] of segs) {
      const pts = [[x0, s[1] - b.radius, s[2] - b.radius], [x1, s[1] + b.radius, s[2] + b.radius]];
      rotorsD.forEach((r, i) => {
        if (usedRotor.has(i)) return;
        const near = Math.abs(r.hub[1] - s[1]) < 0.05 || (b.id === 'tailboom' && Math.abs(r.hub[1]) < 0.05);
        const xr = r.tiltServo >= 0 && r.pivot ? r.pivot[0] : r.hub[0];
        if (!near || xr > Math.max(x0, x1) + 0.06 || xr < Math.min(x0, x1) - 0.06) return;
        for (const q of rotorTransportPoints(model, r)) pts.push(q);
        usedRotor.add(i);
      });
      // a tilt cross-shaft (placement-study E5) splits at its centre coupling: each half stays on the boom piece at its pivot
      for (const sh of shafts) {
        const a = D(sh.start), c = D(sh.end);
        for (const q of [a, c]) {
          if (Math.abs(q[1] - s[1]) > 0.05 || q[0] > Math.max(x0, x1) + 0.06 || q[0] < Math.min(x0, x1) - 0.06) continue;
          const mid = [0.5 * (a[0] + c[0]), 0.5 * (a[1] + c[1]), 0.5 * (a[2] + c[2])];
          const hc = 0.5 * Math.max(sh.chord || 0, 2 * sh.radius), ht = sh.radius;
          for (const qq of [q, mid]) pts.push([qq[0] + hc, qq[1], qq[2] + ht], [qq[0] - hc, qq[1], qq[2] - ht]);
        }
      }
      pieces.push({ name: `${b.id}${tag ? ` (${tag})` : ''}`, dims: bbox(pts).sort((a, c) => c - a) });
    }
  }
  // tail assemblies
  const t = p.tail || {};
  if (t.type === 'H' || t.type === 'conventional' || t.type === 'V' || t.type === 'invV') {
    const pts = [];
    for (const s of model.surfaces) {
      if (!['htail', 'vtail', 'fin'].includes(s.group)) continue;
      for (const sp of s.strips) {
        const q = D(sp.pos);
        pts.push(vAdd(q, vScale(s.xAxis, sp.chord / 4)), vAdd(q, vScale(s.xAxis, -0.75 * sp.chord)));
        const ext = vScale(s.yAxis, sp.span / 2);
        pts.push(vAdd(q, ext), vSub(q, ext));
      }
    }
    if (pts.length) pieces.push({ name: 'tail assembly', dims: bbox(pts).sort((a, b) => b - a) });
  } else if (t.type === 'pylonFins') {
    for (const side of [1, -1]) {
      const pts = [];
      for (const s of model.surfaces) {
        if (s.group !== 'fin' || Math.sign(D(s.strips[0].pos)[1]) !== side) continue;
        for (const sp of s.strips) { const q = D(sp.pos); pts.push(vAdd(q, vScale(s.xAxis, sp.chord / 4)), vAdd(q, vScale(s.xAxis, -0.75 * sp.chord)), vAdd(q, vScale(s.yAxis, sp.span / 2)), vSub(q, vScale(s.yAxis, sp.span / 2))); }
      }
      rotorsD.forEach((r, i) => { if (usedRotor.has(i) || Math.sign(r.hub[1]) !== side) return; for (const q of rotorTransportPoints(model, r)) pts.push(q); usedRotor.add(i); });
      if (pts.length) pieces.push({ name: `pylon-fin assembly ${side > 0 ? 'R' : 'L'}`, dims: bbox(pts).sort((a, b) => b - a) });
    }
  }
  // remaining rotors (removable props/pods)
  rotorsD.forEach((r, i) => { if (!usedRotor.has(i)) pieces.push({ name: `rotor ${r.name}`, dims: bbox(rotorTransportPoints(model, r)).sort((a, b) => b - a) }); });
  // battery (removable)
  const bt = model.battery;
  if (bt) {
    const bp = parts.find((q) => q.id === 'box-battery');
    if (bp) pieces.push({ name: 'battery', dims: bp.size.slice().sort((a, b) => b - a) });
  }

  // per-part checks
  const failures = [];
  for (const pc of pieces) {
    const [a, b, c] = pc.dims;
    pc.fitsOpening = b <= T.openingW + 1e-9 && c <= T.openingH + 1e-9;
    pc.fitsFloor = rectFits(a, b, T.floorL, T.floorW) && c <= T.height + 1e-9;
    if (!pc.fitsOpening) failures.push(`${pc.name} ${fmtmm(b)}×${fmtmm(c)} mm cross-section > opening`);
    if (!pc.fitsFloor) failures.push(`${pc.name} ${fmtmm(a)}×${fmtmm(b)} mm does not fit the 1065×945 floor`);
  }
  // packing: first-fit decreasing by height into layers; shelf packing per layer
  const layers = [];
  const order = pieces.map((pc, i) => i).sort((i, j) => pieces[j].dims[2] - pieces[i].dims[2] || pieces[j].dims[0] * pieces[j].dims[1] - pieces[i].dims[0] * pieces[i].dims[1]);
  const tryPlace = (layer, a, b) => {
    if (layer.diagonal) return false;
    for (const [L, Wd] of [[a, b], [b, a]]) {
      if (L > T.floorL + 1e-9 || Wd > T.floorW + 1e-9) continue;
      for (const sh of layer.shelves) if (sh.depth >= Wd - 1e-9 && T.floorL - sh.used >= L - 1e-9) { sh.used += L; return true; }
      const usedW = layer.shelves.reduce((s, sh) => s + sh.depth, 0);
      if (T.floorW - usedW >= Wd - 1e-9) { layer.shelves.push({ depth: Wd, used: L }); return true; }
    }
    return false;
  };
  let packOk = true;
  for (const i of order) {
    const pc = pieces[i];
    const [a, b, c] = pc.dims;
    if (!pc.fitsFloor) { packOk = false; pc.layer = -1; continue; }
    let placed = false;
    if (a > T.floorL + 1e-9 || b > T.floorW + 1e-9) {
      layers.push({ shelves: [], height: c, diagonal: true, items: [pc.name] });
      pc.layer = layers.length - 1; continue;
    }
    for (let l = 0; l < layers.length && !placed; l++) {
      if (tryPlace(layers[l], a, b)) { placed = true; pc.layer = l; layers[l].height = Math.max(layers[l].height, c); layers[l].items.push(pc.name); }
    }
    if (!placed) {
      const L = { shelves: [], height: c, diagonal: false, items: [pc.name] };
      tryPlace(L, a, b);
      layers.push(L);
      pc.layer = layers.length - 1;
    }
  }
  const stackHeight = layers.reduce((s, l) => s + l.height, 0);
  if (stackHeight > T.height + 1e-9) { packOk = false; failures.push(`stacked height ${fmtmm(stackHeight)} mm > ${fmtmm(T.height)} mm`); }
  const ok = packOk && pieces.every((pc) => pc.fitsOpening && pc.fitsFloor);
  const largest = pieces.reduce((m, pc) => (pc.dims[0] > (m?.dims[0] ?? 0) ? pc : m), null);
  const summary = ok
    ? `${pieces.length} pieces, longest ${largest.name} ${largest.dims.map(fmtmm).join('×')} mm; ${layers.length} layer(s), ${fmtmm(stackHeight)} mm stack`
    : `does not fit: ${failures.slice(0, 3).join('; ')}`;
  return {
    ok, pieces: pieces.length,
    parts: pieces.map((pc) => ({ name: pc.name, dims: pc.dims.map((v) => Math.round(v * 1000) / 1000), fitsOpening: pc.fitsOpening, fitsFloor: pc.fitsFloor, layer: pc.layer })),
    layers: layers.length, stackHeight, largest: largest ? `${largest.name} ${largest.dims.map(fmtmm).join('×')} mm` : '',
    summary, failures, opening: { width: T.openingW, height: T.openingH }, floor: { length: T.floorL, width: T.floorW },
  };
}
