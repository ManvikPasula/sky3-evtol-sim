// Sky 3-1 configuration presets (SPEC §3.2). Seven complete, buildable design-parameter sets.
//
// Sources (see docs/research/):
//   05-sizing-presets.md / 05-sizing-calc.py  primary: geometry, rotor positions, hardware, mass budgets,
//                                              transition schedules, gear points (all [S]/[M] tags there)
//   04-configuration-survey.md               pros / cons / real-aircraft examples
//   02-aero-atmosphere-wind.md               airfoils (SD7062, MH45, NACA 0009), control-surface sizing,
//                                              tail volumes, drag build-up
//   01-rotor-motor-battery.md                motor constants, blade geometry (c/R), Molicel P45B cells
//   03-vtol-control-transition.md            controller bandwidths (rate 8–15 rad/s, attitude ω_r/3…4)
//
// UNITS: SI throughout (m, kg, s, rad, rad/s). Angles are written as `n * DEG` for readability.
// Keys ending in `Deg` inside `control` follow the controller's own convention (degrees), see
// src/control/vtol.js DEFAULT_CONTROL. `transition.tiltRate` is a FRACTION of hover→cruise travel per
// second (that is how src/control/controller.js consumes it; SPEC §4.5 says rad/s — see report).
//
// DESIGN FRAME (datum): FRD axes, origin at the (front) wing root quarter-chord on the centreline.
// TILT-RANGE RULE (prop strike, audit G-list / placement plan F7): every tilting rotor's servo limits lie inside its
// strike-free range — the whole-degree range in which the rotor disc keeps ≥ 10 mm (builder TILT_STRIKE_MARGIN) from booms,
// wing, tail, fuselage, gear and the other rotors' pods at every angle (src/vehicle/builder.js tiltClearanceSweep, 0.5° steps;
// model.derived.propClearance.tilt, SKY3-012). A limit beyond it is set to the bound of that range (comment "TILT-RANGE RULE").
// Rotor hub positions are given in the servo δ = 0 pose: tilt-rotors → hover pose (axis up), tilt-wing
// rotors → cruise pose (axis forward, wing at δ = 0). Rotor groups with `mount: 'boom'` take their lateral
// position from `booms.y` (so moving the booms moves the rotors, fins and H-tail with them).
//
// SPIN: s = +1 means the rotor angular velocity is +Ω·axis (SPEC §0); for an upward axis that is CCW seen
// from above, so the airframe reaction torque is nose-right. Pairs are contra-rotating (Σs = 0 for even
// rotor counts) following the PX4 quad-X pattern (FR & RL CCW, FL & RR CW).
//
// SIZING NOTES (Sky 3-1 requirements): 1.5 kg payload; 45 min wing-borne cruise target with 20 % reserve
// (6S4P / 8S3P Molicel P45B, 24 cells, 389 Wh nominal); static T/W ≥ 1.8 (checked by the builder with a
// momentum-theory / blade-element estimate at FM 0.65 and mid-charge 3.6 V/cell with pack sag); sedan
// trunk transport (995 × 515 mm opening, 1065 × 945 mm floor): wings split into ≤ 1.0 m pieces,
// fuselages ≤ 1.05 m, booms split at the wing.

import { DEG } from '../core/math.js';
import { splitPresetId, applyPlacement, bindPlacementBase } from './placements.js';

// ------------------------------------------------------------------------------------------ libraries
/** Airfoils (2-D section data, Re ≈ 3·10⁵) — research 02 §2 / 05 §2.1. tc = thickness/chord. */
export const AIRFOILS = {
  SD7062: { name: 'SD7062 (14 %)', cl0: 0.42, cla: 5.7, clmax: 1.35, cd0: 0.0110, cm0: -0.085, tc: 0.14 },
  MH45: { name: 'MH45 (9.8 %, reflexed)', cl0: 0.10, cla: 5.9, clmax: 1.05, cd0: 0.0095, cm0: 0.005, tc: 0.098 },
  NACA0009: { name: 'NACA 0009', cl0: 0.0, cla: 5.5, clmax: 0.85, cd0: 0.0110, cm0: 0.0, tc: 0.09 },
};

/**
 * Motors — research 05 §4 / 01 §4.2 ([S] T-Motor listings; I0 mostly [M]). Imax = continuous/180 s rating.
 * R_m (D-G2 + review, docs/PARAMETER_SET.md §11): one rule for every motor family — each winding takes its own listed
 * value where two listed windings of the same stator agree with R ∝ Kv⁻² (same stator and slot fill) within 10 %; a
 * listing that agrees with no other winding is treated as a copy error. MN501-S: KV300 63 mΩ and KV360 45 mΩ (the
 * per-variant table of Electric Wingman, KV300 63 also Aerokart / HeliEngadin / UpgradeRC; 63·(300/360)² = 43.8 ≈ 45);
 * the T-Motor store's 45 mΩ on the KV300 page duplicates its KV360 page, KV240 85 mΩ (unused) agrees with neither
 * (Kv⁻² from the pair: ≈ 100 mΩ). MN505-S: KV320 38 mΩ (DrUAV listing; KV260 58 mΩ × (260/320)² = 38.3; the 28 mΩ
 * listing agrees with no other winding); AT3520 KV550 31 mΩ (T-Motor, consistent listings). Bench: 4-wire R_m.
 */
export const MOTORS = {
  'MN501-S KV300': { name: 'T-Motor MN501-S KV300', Kv: 300, Rm: 0.063, I0: 1.0, Imax: 40, mass: 0.170 },
  'MN501-S KV360': { name: 'T-Motor MN501-S KV360', Kv: 360, Rm: 0.045, I0: 1.2, Imax: 45, mass: 0.170 },
  'MN505-S KV320': { name: 'T-Motor MN505-S KV320', Kv: 320, Rm: 0.038, I0: 1.8, Imax: 55, mass: 0.225 },
  'U8 II KV190': { name: 'T-Motor U8 II KV190', Kv: 190, Rm: 0.048, I0: 1.0, Imax: 55, mass: 0.277 },  // Imax [M]: 180 s rating assumed like MN505-S class
  'AT3520 KV550': { name: 'T-Motor AT3520 KV550', Kv: 550, Rm: 0.031, I0: 1.5, Imax: 60, mass: 0.221 },
};

/**
 * Propellers. D, pitch in metres (inches × 0.0254), blade count, planform style ('carbon' = T-Motor-like
 * multirotor carbon blade, 'apcE' = APC Thin-Electric), chordRatio75 = c/R at 0.75 R, taper = c_tip/c_0.75
 * (src/physics/rotor.js convention; research 01 §2.1: carbon 0.1175 / 0.43, APC-E 0.1285 / 0.16), prop mass
 * (kg) and rotor + motor-bell polar inertia J (kg·m², research 05 §4 table). Blade-section aerodynamics
 * (cla, alpha0, cd0, cd2, clmax) are optional overrides; when absent the builder uses the calibrated
 * rotor.js defaults for the style (see builder.js bladeFor()). fold: folding blades (fold back in cruise /
 * for transport).
 */
const prop = (name, Din, Pin, extra) => ({ name, D: Din * 0.0254, pitch: Pin * 0.0254, blades: 2, style: 'carbon', ...extra });
export const PROPS = {
  '16x10 folding': prop('16×10 carbon folding (cruise-biased tilt)', 16, 10, { chordRatio75: 0.11, taper: 0.43, mass: 0.040, J: 6.0e-4, fold: true }),
  // Cruise-biased folding blades (P/D 0.50–0.61, narrow glider-type blades like the 16×10; Aeronaut CAM Carbon /
  // Mejzlik class [M], verify SKU). Used on rotors that also provide cruise thrust: the hover-type 18×8 / 20×8
  // (P/D 0.40–0.44) run at J ≈ 0.5 in cruise, close to their zero-thrust advance ratio (η_p 0.45–0.58 in the BEMT).
  '18x11 folding': prop('18×11 carbon folding (cruise-biased)', 18, 11, { chordRatio75: 0.11, taper: 0.43, mass: 0.045, J: 8.3e-4, fold: true }),
  '20x10 folding': prop('20×10 carbon folding (cruise-biased)', 20, 10, { chordRatio75: 0.11, taper: 0.43, mass: 0.055, J: 1.2e-3, fold: true }),
  '18x6.1 lift': prop('18×6.1 carbon (lift, stops aligned)', 18, 6.1, { chordRatio75: 0.1175, taper: 0.43, mass: 0.030, J: 5.7e-4, fold: false }),
  '18x8 folding': prop('18×8 carbon folding (tilt)', 18, 8, { chordRatio75: 0.1175, taper: 0.43, mass: 0.045, J: 8.3e-4, fold: true }),
  '20x6.5 lift': prop('20×6.5 carbon (lift)', 20, 6.5, { chordRatio75: 0.1175, taper: 0.43, mass: 0.040, J: 9.1e-4, fold: false }),
  '20x8 folding': prop('20×8 carbon folding (tilt)', 20, 8, { chordRatio75: 0.1175, taper: 0.43, mass: 0.055, J: 1.2e-3, fold: true }),
  '26x12 folding': prop('26×12 carbon folding (wingtip tilt)', 26, 12, { chordRatio75: 0.105, taper: 0.43, mass: 0.095, J: 3.5e-3, fold: true }),
  '14x8.5 E': prop('14×8.5 APC E (pusher)', 14, 8.5, { style: 'apcE', chordRatio75: 0.1285, taper: 0.16, mass: 0.035, J: 4.1e-4, fold: false }),
};

/**
 * Molicel INR-21700-P45B (4.5 Ah, 16.2 Wh, 70 g, ≤15 mΩ DCR, 45 A) — research 05 §3 / 01 §5.1. Pack overhead 10 %:
 * 24 × 70 g × 1.10 = 1.848 kg, within 1 % of a vendor-built 6S4P P45B pack (≈ 1.834 kg; D-G2, docs/PARAMETER_SET.md).
 */
const P45B = { chemistry: 'liion', cellName: 'Molicel INR-21700-P45B', cellAh: 4.5, cellR0: 0.015, cellMass: 0.070, cutoffPerCell: 3.0, maxCellA: 45, overheadFrac: 0.10 };

/** Structure rules [M] (research 05 §5.1). */
const STRUCTURE = {
  wingAreal: 1.25, wingJoint: 0.06, wingFactor: 1.0, tailAreal: 0.80, fuselageAreal: 0.75, fuselageFixed: 0.08,
  boomLinear: 0.105, boomClamp: 0.05, motorMount: 0.03, esc: 0.055, surfaceServo: 0.036,
  tiltServo: 0.081, tiltHardware: 0.070, tiltExtra: 0,
};

const MASS = { payload: 1.5, avionics: 0.554, gear: 0.18, wiringFrac: 0.04, miscFrac: 0.02, extra: 0, extraX: 0 };
const SERVO = { surfaceRate: 400 * DEG, surfaceTau: 0.03 };

const motor = (k) => ({ ...MOTORS[k] });
const propOf = (k) => ({ ...PROPS[k] });

/** Controller bandwidths (research 03 §4.2: rate ω_r ≈ 0.577/τ_m, attitude ω_r/3…4). */
const control = (o = {}) => ({
  mcRateBW: [12, 12, 6], mcAttBW: [5, 5, 2.5], fwRateBW: [9, 9, 5], fwAttBW: [4, 4, 0],
  rateMaxDeg: [200, 200, 90], posKp: [0.9, 1.2], velKp: [1.8, 3.0], velKi: [0.4, 0.8],
  velMaxH: 6, velUp: 2.5, velDown: 1.5, accMaxH: 3.5, accMaxV: 4, tiltMaxDeg: 30, indiCutoffHz: 10, indiForceCutoffHz: 3,
  cruiseSpeed: 17, rollMaxDeg: 30, pitchMinDeg: -15, pitchMaxDeg: 20, landDescent: 1.0, landFinalDescent: 0.6,
  takeoffClimb: 2.0, yawWeight: 0.4,
  cruiseTiltDeg: 0, // opt-in partial-conversion cruise (tilt designs only; 0 = airplane mode, see controller._cruiseChi)
  fwDiffThrust: 'auto', // wing-borne effector policy: surfaces first, differential thrust where needed (controller._allocateFw)
  ...o,
});

/** Transition parameters (research 05 §6, PX4 VT_* equivalents). */
const transition = (o = {}) => ({
  vBlend: 11, vTrans: 14.5, tiltP1: 0.45, tiltRate: 0.3, p2Dur: 1.0, tiltSchedule: null,
  accelFront: 2.0, pitchFront: 0, minTime: 3.0, frontTimeout: 20, decelBack: 2.0, decelI: 0.15,
  pitchBackMax: 17 * DEG, vHover: 4.0, backTimeout: 20, btTiltDur: 1.8, liftRampDown: 1.5,
  tailsitterPitchRate: 40 * DEG, tailsitterFwPitch: 6 * DEG, tailsitterBackRate: 30 * DEG,
  altLossAbort: 15, minAltitude: 8, ...o,
});

// Main 2.5 m wing (research 05 §2.1): 0.80 m constant-chord centre section + 2 × 0.85 m tapered outer panels.
// Oswald e 0.87: the strip model's e calibrated against the Weissinger lifting line + Kroo fuselage and viscous terms at the
// cruise C_L (audit F14, docs/verification/lifting-line.md; adopted by D-G2, docs/PARAMETER_SET.md; was 0.80).
const WING_MAIN = {
  span: 2.50, rootChord: 0.31, tipChord: 0.22, centerSpan: 0.80, sweepC4: 0, dihedral: 2 * DEG, incidence: 2 * DEG,
  x: 0, z: 0, panels: 3, strips: 10, airfoil: { ...AIRFOILS.SD7062 }, clmaxFactor: 0.92, e: 0.87, eta: 1,
  aileron: { label: 'aileron', start: 0.44, end: 0.92, chord: 0.25, max: 20 * DEG },
  flap: null, tilt: null,
};
const FUSE_MAIN = { length: 1.00, width: 0.22, height: 0.18, xNose: 0.55, z: 0.05, noseFraction: 0.28 };
const BOOMS_MAIN = { y: 0.41, diameter: 0.025, z: 0.02, split: true };
const TAIL_H = {
  type: 'H', x: -1.00, z: -0.02, area: 0.105, span: null, dihedral: 0, incidence: -0.5 * DEG, eta: 0.95,
  finArea: 0.064, finHeight: 0.20, elevatorChord: 0.35, rudderChord: 0.35, max: 25 * DEG, strips: 4,
  airfoil: { ...AIRFOILS.NACA0009 },
};

const deep = (o) => JSON.parse(JSON.stringify(o));

// ------------------------------------------------------------------------------------------ presets
export const PRESETS = [
  // ======================================================================================== 1 MAIN
  {
    id: 'tilt-2p2', name: '2+2 tilt-rotor (MAIN)', config: 'tilt-2p2', vtolType: 'tiltrotor', recommended: true,
    summary: 'Two front rotors on tilting pods at the boom tips (16×10 cruise-biased props) vector forward for cruise; ' +
      'two larger rear lift rotors (20×6.5) stop and index fore-aft. 2.5 m 3-piece wing, twin booms, H-tail. ' +
      'Recommended for study: lowest cruise power of the set (≈ 222 W at 17 m/s incl. 30 W avionics, sim trim; narrowly ' +
      'ahead of the quadplane and tailsitter) with good hover authority and a robust vectored-thrust transition.',
    pros: [
      'Wide CG range: the CG sits between the two rotor rows (payload swap tolerant, SKY3-007/017)',
      'Only 2 tilt servos; front tilt vectors thrust to hold position in hover gusts without pitching',
      'Hover yaw from differential front tilt (vectored yaw), not just weak rotor torque',
      'Robust vectored-thrust transition with no pusher; ArduPilot/PX4 tilt-rotor support (Q_TILT_MASK=3)',
      'Cruise-biased 16×10 front props (P/D 0.63, J ≈ 0.65, η_p ≈ 0.75 in cruise) + larger rear lift props: ' +
        '≈ +6 min over a symmetric 2+2 (research 05 §7)',
    ],
    cons: [
      'Two stopped rear rotors add cruise drag (≈ +0.004 m² CdA) and dead mass',
      'Front booms carry tilt pods: boom stiffness (first bending mode vs 1P) must be checked',
      'Hover yaw margin is modest (≈ 2.8 rad/s² with ±15° differential tilt)',
      'Front motor-out in hover is not recoverable; folding-prop reliability matters',
    ],
    examples: ['MakeFlyEasy Freeman 2300 (2 front tilt + 2 rear lift, 8 kg MTOW)', 'MakeFlyEasy Freeman 2100', 'Archer Midnight (full scale, 6 tilt + 6 lift)', 'Wisk Gen 6', 'Vertical VX4'],
    massBudget: { payload: 1.5, battery: 1.848, avionics: 0.554, servos: 0.144, tilt: 0.302, propulsion: 1.12, wing: 0.995, tail: 0.135, fuselage: 0.455, booms: 0.478, gear: 0.18, wiringMisc: 0.492 },
    mass: { ...MASS },
    structure: { ...STRUCTURE },
    servo: { ...SERVO },
    wing: deep(WING_MAIN),
    tail: deep(TAIL_H),
    fuselage: { ...FUSE_MAIN },
    booms: { ...BOOMS_MAIN },
    tailBoom: null,
    rotors: {
      tilt: {
        label: 'Front tilt rotors', role: 'tilt', layout: 'pair', mount: 'boom', axis: 'up', x: 0.70, z: -0.06,
        spinRight: 1, fwMode: 'thrust', escEff: 0.95, prop: propOf('16x10 folding'), motor: motor('MN501-S KV360'),
        tilt: { hinge: 'pitch', pivotOffset: 0.05, min: -15 * DEG, max: 100 * DEG, hover: 0, cruise: 90 * DEG, rate: 90 * DEG, tau: 0.05, allocate: true },   // min: TILT-RANGE RULE (strike −16°, contact −19°)
      },
      lift: {
        label: 'Rear lift rotors', role: 'lift', layout: 'pair', mount: 'boom', axis: 'up', x: -0.54, z: -0.06,
        // KV360 (same 170 g MN501-S frame): with KV300 the rear pair saturates first, moment-balanced static T/W
        // with pack sag 1.65 (BEMT); KV360 → 1.90, front and rear then saturate together (research 05 intent ≈ 1.9)
        spinRight: -1, fwMode: 'off', escEff: 0.95, prop: propOf('20x6.5 lift'), motor: motor('MN501-S KV360'), tilt: null,
      },
    },
    battery: { ...P45B, S: 6, P: 4, x: -0.1859, z: 0.08 },   // x re-balanced to the previous static margin (D-G2)
    payload: { x: 0.06, z: 0.075, bay: [0.32, 0.20, 0.12] },
    avionics: { x: 0.36, z: 0.04, powerW: 30 },
    gear: { xFront: 0.30, xRear: -0.40, y: null, yRear: null, z: 0.25, points: null, extra: [], deflection: 0.015, zeta: 0.6, mu: 0.5 },
    transition: transition({ vBlend: 11, vTrans: 14.5, tiltP1: 0.45, tiltRate: 0.3, p2Dur: 1.0, btTiltDur: 1.8 }),
    control: control({ mcRateBW: [12, 12, 6], mcAttBW: [5, 5, 2.5], cruiseSpeed: 17, indiCutoffHz: 10, indiForceCutoffHz: 3 }),
  },

  // ======================================================================================== 2 Osprey
  {
    id: 'osprey', name: 'Wingtip twin tilt-rotor (Osprey)', config: 'osprey', vtolType: 'tiltrotor',
    summary: 'Two large 26″ rotors on wingtip nacelles that tilt as a unit. Roll from differential thrust, yaw from ' +
      'differential tilt, pitch from collective nacelle tilt with the tilt pivot 0.15 m above the CG (no cyclic). ' +
      '2.4 m 3-piece wing (×1.4 structure for tip loads), conventional tail on a tail boom, 8S3P pack.',
    pros: [
      'Low disk loading (≈ 116 N/m²) on just two large rotors',
      'Cleanest airframe in cruise: no stopped rotors, fewest motors (2), highest airframe L/D (≈ 13.6 at 17 m/s)',
      'Both rotors produce cruise thrust (no dead mass in cruise)',
    ],
    cons: [
      'Weak hover pitch authority: only nacelle-tilt × pivot height (≈ 3–4 N·m), no cyclic — SKY3-009 gust risk',
      'Very narrow CG range: the CG must sit on the nacelle axis',
      'Wingtip thrust loads: heavier spar/torsion box, whirl-flutter and large gyroscopic moments',
      'Rotor download on the outer wing: ≈ 17 % of hover thrust in the sim (flaperons not drooped; 12 % assumed with ' +
        '60–70° droop) → highest hover power of the set (≈ 1.37 kW); large rotors complicate transport',
      'Hover-sized 26×12 props (P/D 0.46) run near zero thrust in cruise (J ≈ 0.57, η_p ≈ 0.46): ≈ 292 W at 17 m/s. ' +
        'Higher pitch helps cruise but the current-limited U8 II then drops static T/W below 1.8',
      'No native PX4 support (ArduPilot bicopter tilt only, lightly tested)',
    ],
    examples: ['Bell V-22 Osprey (cyclic + cross-shaft)', 'Bell Eagle Eye TR918', 'KARI TR-60', 'E-flite V-22 VTOL (RC, needs a tail fan)', 'V-Coptr Falcon (wingless bicopter)'],
    massBudget: { payload: 1.5, battery: 1.848, avionics: 0.554, servos: 0.216, tilt: 0.402, propulsion: 0.854, wing: 1.393, tail: 0.144, fuselage: 0.455, booms: 0.113, gear: 0.20, wiringMisc: 0.490 },
    mass: { ...MASS, gear: 0.20 },
    structure: { ...STRUCTURE, wingFactor: 1.40, tiltExtra: 0.05 },
    servo: { ...SERVO },
    wing: {
      ...deep(WING_MAIN), span: 2.40, rootChord: 0.30, tipChord: 0.28, centerSpan: 0.80, dihedral: 0, e: 0.87,   // F14 lifting line e_cal 0.868 (was 0.82)
      aileron: { label: 'aileron', start: 0.40, end: 0.94, chord: 0.25, max: 20 * DEG },
      flap: { label: 'flap', start: 0.08, end: 0.38, chord: 0.25, max: 30 * DEG },
    },
    tail: {
      ...deep(TAIL_H), type: 'conventional', x: -1.05, z: -0.01, area: 0.11, span: 0.70, incidence: -1.0 * DEG, eta: 0.90,
      finArea: 0.07, finHeight: 0.28,
    },
    fuselage: { ...FUSE_MAIN, xNose: 0.50 },
    booms: null,
    tailBoom: { diameter: 0.025, z: 0.01 },
    rotors: {
      tilt: {
        label: 'Wingtip tilt rotors', role: 'tilt', layout: 'pair', mount: 'wingtip', axis: 'up', x: -0.02, y: 1.20, z: -0.27,
        spinRight: -1, fwMode: 'thrust', escEff: 0.95, prop: propOf('26x12 folding'), motor: motor('U8 II KV190'),
        tilt: { hinge: 'pitch', pivotOffset: 0.17, min: -15 * DEG, max: 105 * DEG, hover: 0, cruise: 90 * DEG, rate: 60 * DEG, tau: 0.06, allocate: true },
      },
    },
    battery: { ...P45B, S: 8, P: 3, x: 0.1499, z: 0.08 },   // x re-balanced to the previous static margin (D-G2)
    payload: { x: -0.12, z: 0.075, bay: [0.32, 0.20, 0.12] },
    avionics: { x: 0.36, z: 0.04, powerW: 30 },
    gear: { xFront: 0.30, xRear: -0.35, y: 0.30, yRear: null, z: 0.25, points: null, extra: [[-0.02, 1.20, 0.12]], deflection: 0.015, zeta: 0.6, mu: 0.5 },
    transition: transition({ vBlend: 11, vTrans: 15, tiltP1: 0.40, tiltRate: 0.2, p2Dur: 1.5, btTiltDur: 2.5, accelFront: 1.5, decelBack: 1.5 }),
    control: control({ mcRateBW: [9, 6, 3.5], mcAttBW: [3.5, 2.5, 1.5], rateMaxDeg: [150, 90, 60], tiltMaxDeg: 20, cruiseSpeed: 17, indiCutoffHz: 10, indiForceCutoffHz: 3 }),
  },

  // ======================================================================================== 3 Quadplane
  {
    id: 'quadplane', name: 'Quadplane (4+1 lift + cruise)', config: 'quadplane', vtolType: 'standard',
    summary: 'Four fixed 18×6.1 lift rotors on twin booms (canted 4° for vectored yaw) plus a dedicated 14×8.5 ' +
      'pusher. Lift rotors stop and align in cruise. Inverted-V tail between the boom ends. The PX4 "Standard VTOL".',
    pros: [
      'Simplest and most robust to build, tune and repair: no tilt mechanisms',
      'Dedicated pusher sized for cruise (η_p ≈ 0.73); lift and cruise propulsion are optimised independently',
      'Wide CG range between the rotor rows; mature PX4/ArduPilot support',
      'Transition is aerodynamically simple: pusher accelerates at constant attitude',
    ],
    cons: [
      'Four stopped rotors and long booms: highest parasite drag of the set (C_D0 ≈ 0.038) and ≈ 10–12 % dead mass',
      'Weak hover yaw (rotor torque only, 1.2 rad/s²) unless lift motors are canted',
      'Hover gusts handled by attitude only (or pusher assist); highest motor count (5)',
    ],
    examples: ['PX4 Standard VTOL reference', 'DeltaQuad Pro / Evo', 'JOUAV CW-007', 'MakeFlyEasy Fighter VTOL', 'Foxtech Great Shark 330', 'Avy Aera'],
    massBudget: { payload: 1.5, battery: 1.848, avionics: 0.554, servos: 0.144, tilt: 0, propulsion: 1.481, wing: 0.995, tail: 0.135, fuselage: 0.455, booms: 0.432, gear: 0.18, wiringMisc: 0.493 },
    mass: { ...MASS },
    structure: { ...STRUCTURE },
    servo: { ...SERVO },
    wing: deep(WING_MAIN),
    tail: {
      ...deep(TAIL_H), type: 'invV', x: -1.00, z: -0.005, area: 0.17, span: null, dihedral: -38 * DEG, finArea: 0, finHeight: 0,
      elevatorChord: 0.35, rudderChord: 0.35,
    },
    fuselage: { ...FUSE_MAIN },
    booms: { ...BOOMS_MAIN, y: 0.43 },
    tailBoom: null,
    rotors: {
      liftFront: {
        label: 'Front lift rotors', role: 'lift', layout: 'pair', mount: 'boom', axis: 'up', x: 0.47, z: -0.06, cant: 4 * DEG,
        spinRight: 1, fwMode: 'off', escEff: 0.95, prop: propOf('18x6.1 lift'), motor: motor('MN501-S KV360'), tilt: null,
      },
      liftRear: {
        label: 'Rear lift rotors', role: 'lift', layout: 'pair', mount: 'boom', axis: 'up', x: -0.52, z: -0.06, cant: 4 * DEG,
        spinRight: -1, fwMode: 'off', escEff: 0.95, prop: propOf('18x6.1 lift'), motor: motor('MN501-S KV360'), tilt: null,
      },
      cruise: {
        label: 'Pusher', role: 'cruise', layout: 'single', mount: 'fuselage', axis: 'forward', pusher: true, x: -0.50, y: 0, z: 0.01,
        spinRight: 1, fwMode: 'thrust', escEff: 0.95, prop: propOf('14x8.5 E'), motor: motor('AT3520 KV550'), tilt: null,
      },
    },
    battery: { ...P45B, S: 6, P: 4, x: 0.1491, z: 0.08 },   // x re-balanced to the previous static margin (D-G2)
    payload: { x: -0.10, z: 0.075, bay: [0.32, 0.20, 0.12] },
    avionics: { x: 0.37, z: 0.04, powerW: 30 },
    gear: { xFront: 0.30, xRear: -0.30, y: null, yRear: null, z: 0.25, points: null, extra: [], deflection: 0.015, zeta: 0.6, mu: 0.5 },
    transition: transition({ vBlend: 11, vTrans: 14.5, accelFront: 2.5, pitchFront: 2 * DEG, liftRampDown: 1.5, tiltP1: 0, tiltRate: 0.5 }),
    control: control({ mcRateBW: [12, 12, 4], mcAttBW: [5, 5, 2], cruiseSpeed: 17, indiCutoffHz: 10, indiForceCutoffHz: 3 }),
  },

  // ======================================================================================== 4 Tri
  {
    id: 'tilt-tri', name: 'Tri tilt-rotor (2 tilt + 1 yaw-tilt lift)', config: 'tilt-tri', vtolType: 'tiltrotor',
    summary: 'Two front 20×10 folding rotors on tilting pods (short front booms) plus one rear 20×6.5 lift rotor on the tail ' +
      'boom with a ±25° yaw-tilt servo about the body x-axis. Rear rotor stops in cruise. V-tail on a single tail boom.',
    pros: [
      'Low part count (3 motors, 3 servos for tilt); proven 2.4 m-class endurance (Trinity F90+: 90 min)',
      'Strong hover yaw from the rear yaw-tilt servo (≈ 14 N·m) plus differential front tilt',
      'Compact transport (Trinity case 1002 × 830 × 270 mm)',
      'Smooth vectored-thrust transition, PX4/ArduPilot tri-tilt support',
    ],
    cons: [
      'No motor-out tolerance in hover (any propulsion failure is fatal)',
      'CG range narrower: hover moment balance over three rotors',
      'Front MN505-S/20″ sized by hover run lightly loaded in cruise (η_p ≈ 0.60, η_m+ESC ≈ 0.75): ≈ 260 W at 17 m/s',
      'Single rear rotor saturates first: moment-balanced static T/W ≈ 2.0 at OCV but only ≈ 1.55 with pack sag',
      'Odd rotor count: rear rotor torque must be trimmed with ≈ 2° of yaw tilt',
    ],
    examples: ['Quantum Systems Trinity F90+ / Trinity Pro', 'Foxtech Nimbus VTOL V2', 'HEEWING T1 Ranger VTOL / T2 Cruza', 'E-flite Convergence', 'NUDT tri tilt-rotor (Chen et al. 2017)'],
    massBudget: { payload: 1.5, battery: 1.848, avionics: 0.554, servos: 0.144, tilt: 0.392, propulsion: 1.02, wing: 0.995, tail: 0.128, fuselage: 0.455, booms: 0.376, gear: 0.18, wiringMisc: 0.485 },
    mass: { ...MASS },
    structure: { ...STRUCTURE },
    servo: { ...SERVO },
    wing: deep(WING_MAIN),
    tail: {
      ...deep(TAIL_H), type: 'V', x: -1.24, z: 0.005, area: 0.16, span: 0.64, dihedral: 40 * DEG, eta: 0.95, finArea: 0, finHeight: 0,
    },
    fuselage: { ...FUSE_MAIN },
    booms: { ...BOOMS_MAIN, y: 0.45 },
    tailBoom: { diameter: 0.025, z: 0.02 },
    rotors: {
      tilt: {
        label: 'Front tilt rotors', role: 'tilt', layout: 'pair', mount: 'boom', axis: 'up', x: 0.42, z: -0.06,
        spinRight: 1, fwMode: 'thrust', escEff: 0.95, prop: propOf('20x10 folding'), motor: motor('MN505-S KV320'),
        tilt: { hinge: 'pitch', pivotOffset: 0.05, min: -12 * DEG, max: 100 * DEG, hover: 0, cruise: 90 * DEG, rate: 90 * DEG, tau: 0.05, allocate: true },   // min: TILT-RANGE RULE (strike −13°, contact −15.5°)
      },
      lift: {
        label: 'Rear yaw-tilt lift rotor', role: 'lift', layout: 'single', mount: 'tailBoom', axis: 'up', x: -0.85, y: 0, z: -0.06,
        spinRight: 1, fwMode: 'off', escEff: 0.95, prop: propOf('20x6.5 lift'), motor: motor('MN505-S KV320'),
        tilt: { hinge: 'roll', pivotOffset: 0.06, min: -25 * DEG, max: 25 * DEG, hover: 0, cruise: 0, rate: 120 * DEG, tau: 0.04, allocate: true },
      },
    },
    battery: { ...P45B, S: 6, P: 4, x: 0.1291, z: 0.08 },   // x re-balanced to the previous static margin (D-G2)
    payload: { x: -0.11, z: 0.075, bay: [0.32, 0.20, 0.12] },
    avionics: { x: 0.37, z: 0.04, powerW: 30 },
    gear: { xFront: 0.20, xRear: -0.55, y: 0.45, yRear: 0.25, z: 0.25, points: null, extra: [], deflection: 0.015, zeta: 0.6, mu: 0.5 },
    transition: transition({ vBlend: 11, vTrans: 14.5, tiltP1: 0.45, tiltRate: 0.3, p2Dur: 1.0 }),
    control: control({ mcRateBW: [12, 12, 7], mcAttBW: [5, 5, 3], cruiseSpeed: 17, indiCutoffHz: 10, indiForceCutoffHz: 3 }),
  },

  // ======================================================================================== 5 Tailsitter
  {
    id: 'tailsitter-quad', name: 'Quad tailsitter flying wing', config: 'tailsitter-quad', vtolType: 'tailsitter',
    summary: '2.1 m swept (18°) reflexed flying wing (−3° washout) with two elevons and four 18″ rotors on pylon-fins ' +
      '(thrust along body x). Takes off and lands nose-up on the four fin tips; the whole aircraft pitches 90°. ' +
      'Upper pair (18×8) folds in cruise; lower pair (18×11, below the CG so its thrust helps trim) keeps running.',
    pros: [
      'Lightest design (≈ 7.3 kg; no tilt mechanisms or booms): fewest actuators (4 motors + 2 servos)',
      'Lowest hover power of the set (≈ 0.96 kW): lightest, lowest disk loading, negligible download',
      'No transition hardware; cruise ≈ 226 W at 17 m/s, close to the MAIN; fast transition (3–5 s); compact transport',
    ],
    cons: [
      'Broadside wing in hover: C_D·A ≈ 0.8 m², a 10 m/s gust needs ≈ 35° of lean (SKY3-009 risk)',
      'Tall nose-up landing on fin tips is wind-sensitive (SKY3-020); 8–12 m/s ground-wind limits on real products',
      'Payload rotates 90° between hover and cruise; level 300 × 200 mm bay is hard to accommodate',
      'Narrow CG range (flying-wing static margin 3–10 %); small pylon fins give little yaw stability (V_V ≈ 0.007)',
      'Low-AR reflexed wing: C_Lmax ≈ 0.9, stall ≈ 13.8 m/s at MTOW, cruise at α ≈ 7° (L/D ≈ 10.6); two folded ' +
        'props drag ≈ 0.6 N',
    ],
    examples: ['WingtraOne Gen II', 'WingtraRAY', 'ATMOS Marlyn Cobalt', 'AeroVironment Quantix', 'Bell APT 70', 'TU Delft DelftaCopter'],
    massBudget: { payload: 1.5, battery: 1.848, avionics: 0.554, servos: 0.072, tilt: 0, propulsion: 1.20, wing: 0.945, tail: 0.048, fuselage: 0.339, booms: 0.20, gear: 0.12, wiringMisc: 0.435 },
    mass: { ...MASS, gear: 0.12 },
    structure: { ...STRUCTURE, fuselageAreal: 0.75 },
    servo: { ...SERVO },
    wing: {
      // washout −3° at the tip (research 05 §5.2): with the 18° sweep it gives the wing a nose-up C_m0 ≈ +0.02
      span: 2.10, rootChord: 0.42, tipChord: 0.21, centerSpan: 0.24, sweepC4: 18 * DEG, dihedral: 0, incidence: 0, washout: -3 * DEG,
      // e 0.91: F14 lifting-line calibration at the cruise C_L (e_cal 0.914; D-G2, was 0.78)
      x: 0, z: 0, panels: 3, strips: 10, airfoil: { ...AIRFOILS.MH45 }, clmaxFactor: 0.90, e: 0.91, eta: 1,
      aileron: { label: 'elevon', start: 0.40, end: 0.97, chord: 0.25, max: 25 * DEG }, flap: null, tilt: null,
    },
    tail: {
      type: 'pylonFins', finY: 0.48, finHeight: 0.30, finRootChord: 0.12, finTipChord: 0.08, finXRootLE: -0.10, finSweepLE: 38 * DEG,
      pylonDiameter: 0.020, pylonClamp: 0.02, eta: 1.0, incidence: 0, strips: 3, airfoil: { ...AIRFOILS.NACA0009 },
      x: 0, z: 0, area: 0, span: 0, dihedral: 0, finArea: 0, rudderChord: 0, elevatorChord: 0, max: 25 * DEG,
    },
    fuselage: { length: 0.76, width: 0.24, height: 0.16, xNose: 0.20, z: 0.0, noseFraction: 0.35 },
    booms: null,
    tailBoom: null,
    // Which pair runs in cruise matters for trim: the pylons put the rotors 0.30 m above / below the CG. Running the
    // upper pair (thrust line above the CG, ≈ −2.9 N·m at 17 m/s) needed ≈ −25° of elevon reflex (saturated, L/D 7);
    // the lower pair's nose-up thrust moment complements the reflex/washout C_m0 so the elevons trim near 0°.
    rotors: {
      upper: {
        label: 'Upper rotors (fold in cruise)', role: 'lift', layout: 'pair', mount: 'pylon', axis: 'forward', x: 0.05, y: 0.48, z: -0.30,
        spinRight: -1, fwMode: 'off', escEff: 0.95, prop: propOf('18x8 folding'), motor: motor('MN501-S KV300'), tilt: null,
      },
      lower: {
        label: 'Lower rotors (run in cruise)', role: 'lift', layout: 'pair', mount: 'pylon', axis: 'forward', x: 0.05, y: 0.48, z: 0.30,
        spinRight: 1, fwMode: 'thrust', escEff: 0.95, prop: propOf('18x11 folding'), motor: motor('MN501-S KV300'), tilt: null,
      },
    },
    battery: { ...P45B, S: 6, P: 4, x: -0.065, z: 0.0 },
    payload: { x: -0.29, z: 0.0, bay: [0.30, 0.20, 0.10] },
    avionics: { x: 0.11, z: 0.0, powerW: 30 },
    // fin-tip pads instead of gear legs: drag ≈ 0.0005 m² (legged gear default 0.0025; research 05 §2.2 gives the
    // tailsitter 0.0030 vs 0.0040 m² for gear + antennas + payload window + cooling)
    gear: { xFront: null, xRear: null, y: null, yRear: null, z: null, points: [[-0.42, 0.48, -0.30], [-0.42, 0.48, 0.30]], extra: [], deflection: 0.015, zeta: 0.6, mu: 0.5, CdA: 0.0005 },
    transition: transition({ vBlend: 12.5, vTrans: 16.5, tiltP1: 0, accelFront: 3.0, tailsitterPitchRate: 40 * DEG, tailsitterFwPitch: 6 * DEG, tailsitterBackRate: 30 * DEG, liftRampDown: 1.0 }),
    control: control({ mcRateBW: [10, 12, 8], mcAttBW: [4, 5, 3], fwRateBW: [9, 9, 4], cruiseSpeed: 18, yawWeight: 0.4, indiCutoffHz: 10, indiForceCutoffHz: 3, tiltMaxWindDeg: 50 }),
  },

  // ======================================================================================== 6 Tilt-wing
  {
    id: 'tiltwing-tandem', name: 'Tandem tilt-wing (Vahana-style)', config: 'tiltwing-tandem', vtolType: 'tiltwing',
    summary: 'Front (1.70 m) and rear (1.90 m) wings each pivot as a unit at 30 % chord (δ = 0 cruise, δ = 90° hover) ' +
      'with two rotors on each wing’s leading edge; flaperons on both wings sit in the slipstream for hover ' +
      'yaw/roll. Front 20×10 rotors drive cruise; rear 18×8 rotors fold. Wing tilt is scheduled with airspeed (not allocated).',
    pros: [
      'No rotor download: wing edge-on to the slipstream in hover',
      'Slipstream keeps the wing unstalled through transition; flaperons in the wash give hover yaw',
      'Both wings lift in cruise; no separate tail needed (rear wing = stabiliser)',
    ],
    cons: [
      'Heavy mechanisms: two high-torque wing pivots (4 servos, ≈ 0.6 kg)',
      'Broadside wings in hover (C_D·A ≈ 0.9 m²) and a dangerous mid-transition gust window (wing at 20–60°)',
      'Worst cruise efficiency of the set (tandem interference, short spans, two folded props): ≈ 309 W at 17 m/s, ' +
        'sim L/D ≈ 10; low measured L/D on GL-10 (7.2)',
      'Needs a custom tilt schedule / controller (no PX4 native support)',
    ],
    examples: ['Airbus A³ Vahana Alpha One', 'NASA GL-10 Greased Lightning', 'NASA LA-8 (tandem tilt-wing)', 'Dufour Aero2', 'JAXA quad tilt-wing / DLR AVIGLE'],
    massBudget: { payload: 1.5, battery: 1.848, avionics: 0.554, servos: 0.144, tilt: 0.60, propulsion: 1.32, wing: 1.177, tail: 0.040, fuselage: 0.474, booms: 0, gear: 0.18, wiringMisc: 0.50 },
    mass: { ...MASS },
    structure: { ...STRUCTURE, wingFactor: 1.10, tiltExtra: 0 },
    servo: { ...SERVO },
    wing: {
      span: 1.70, rootChord: 0.20, tipChord: 0.20, centerSpan: 0, sweepC4: 0, dihedral: 1 * DEG, incidence: 2 * DEG,
      x: 0, z: -0.06, panels: 2, strips: 10, airfoil: { ...AIRFOILS.SD7062 }, clmaxFactor: 0.92, e: 0.80, eta: 1,
      aileron: { label: 'flaperon', start: 0.15, end: 0.95, chord: 0.30, max: 30 * DEG }, flap: null,
      tilt: { pivotChordFrac: 0.30, min: -5 * DEG, max: 100 * DEG, hover: 90 * DEG, cruise: 0, rate: 45 * DEG, tau: 0.08, allocate: false },
    },
    rearWing: {
      span: 1.90, rootChord: 0.22, tipChord: 0.22, centerSpan: 0, sweepC4: 0, dihedral: 1 * DEG, incidence: 0.5 * DEG,
      x: -0.80, z: -0.16, panels: 2, strips: 10, airfoil: { ...AIRFOILS.SD7062 }, clmaxFactor: 0.92, e: 0.80, eta: 0.95,
      aileron: { label: 'flaperon', start: 0.15, end: 0.95, chord: 0.30, max: 30 * DEG }, flap: null,
      tilt: { pivotChordFrac: 0.30, min: -5 * DEG, max: 100 * DEG, hover: 90 * DEG, cruise: 0, rate: 45 * DEG, tau: 0.08, allocate: false },
    },
    tail: {
      ...deep(TAIL_H), type: 'rearTipFins', x: -0.80, z: -0.16, area: 0, span: 0, finArea: 0.07, finHeight: 0.16, rudderChord: 0, elevatorChord: 0, eta: 0.95,
    },
    fuselage: { length: 1.05, width: 0.22, height: 0.18, xNose: 0.20, z: 0.05, noseFraction: 0.25 },
    booms: null,
    tailBoom: null,
    rotors: {
      front: {
        label: 'Front-wing rotors', role: 'tilt', layout: 'pair', mount: 'wing', axis: 'forward', x: 0.17, y: 0.50, z: -0.06,
        spinRight: -1, fwMode: 'thrust', escEff: 0.95, prop: propOf('20x10 folding'), motor: motor('MN505-S KV320'), tilt: null,
      },
      rear: {
        label: 'Rear-wing rotors', role: 'tilt', layout: 'pair', mount: 'rearwing', axis: 'forward', x: -0.63, y: 0.72, z: -0.16,
        spinRight: 1, fwMode: 'off', escEff: 0.95, prop: propOf('18x8 folding'), motor: motor('MN505-S KV320'), tilt: null,
      },
    },
    // x −0.55: CG at x ≈ −0.337 (research 05 §5.2: −0.335), SM ≈ 10 % with the DATCOM rear-wing downwash (builder 4b)
    battery: { ...P45B, S: 6, P: 4, x: -0.55, z: 0.08 },
    payload: { x: -0.18, z: 0.075, bay: [0.32, 0.20, 0.12] },
    avionics: { x: 0.08, z: 0.04, powerW: 30 },
    gear: { xFront: 0.10, xRear: -0.70, y: 0.25, yRear: 0.30, z: 0.25, points: null, extra: [], deflection: 0.015, zeta: 0.6, mu: 0.5 },
    transition: transition({
      vBlend: 11.5, vTrans: 15.5, tiltP1: 0.1, tiltRate: 0.17, p2Dur: 1.5,
      tiltSchedule: [[0, 0], [4, 0.111], [7, 0.278], [10, 0.5], [12.5, 0.722], [14, 0.867], [15.5, 1.0]],
      accelFront: 1.5, decelBack: 1.5, btTiltDur: 3.0,
    }),
    control: control({ mcRateBW: [10, 9, 5], mcAttBW: [4, 3.5, 2], cruiseSpeed: 17, indiCutoffHz: 10, indiForceCutoffHz: 3 }),
  },

  // ======================================================================================== 7 Quad tilt
  {
    id: 'tilt-quad', name: 'Quad tilt-rotor, all tilt (Wingcopter-style)', config: 'tilt-quad', vtolType: 'tiltrotor',
    summary: 'All four 18″ rotors tilt on their own servos. Front pair (18×11, cruise-biased) are tractors at the boom ' +
      'tips; rear pair (18×8) are pushers at the aft boom ends (prop below the motor in hover, behind it in cruise) and ' +
      'stop/fold once tilted. Conventional tail on a central tail boom so the spinning rear props never sweep through structure.',
    pros: [
      'Best hover wind tolerance and level-attitude station keeping: all four thrust vectors tilt',
      'Strong hover yaw from 4-rotor differential tilt (≈ 9 N·m)',
      'Partial motor-out potential through re-allocation of four tilting rotors',
    ],
    cons: [
      'Four tilt mechanisms: heaviest design (≈ 8.6 kg) and most actuators (4 motors + 4 tilt + 4 surfaces)',
      'Highest wing loading (≈ 121 N/m², stall ≈ 12.6 m/s) and second-highest hover power (≈ 1.26 kW)',
      'Moment-balanced static T/W ≈ 1.8 with pack sag (≈ 2.4 at OCV): the 6S4P pack’s IR drop sets the margin ' +
        '(use a 5P pack for margin)',
    ],
    examples: ['Wingcopter 178 Heavy Lift', 'Wingcopter 198 (8 rotors, 4 tilting)', 'ArduPilot Q_TILT_MASK=15 tilt-quads'],
    massBudget: { payload: 1.5, battery: 1.848, avionics: 0.554, servos: 0.144, tilt: 0.604, propulsion: 1.30, wing: 0.995, tail: 0.135, fuselage: 0.455, booms: 0.432, gear: 0.18, wiringMisc: 0.520 },
    mass: { ...MASS },
    structure: { ...STRUCTURE },
    servo: { ...SERVO },
    wing: deep(WING_MAIN),
    tail: {
      ...deep(TAIL_H), type: 'conventional', x: -1.05, z: -0.01, area: 0.105, span: 0.70, incidence: -0.5 * DEG, eta: 0.90,
      finArea: 0.064, finHeight: 0.25,
    },
    fuselage: { ...FUSE_MAIN },
    booms: { ...BOOMS_MAIN, y: 0.40 },
    tailBoom: { diameter: 0.022, z: 0.01 },
    rotors: {
      tiltFront: {
        label: 'Front tilt rotors', role: 'tilt', layout: 'pair', mount: 'boom', axis: 'up', x: 0.47, z: -0.06,
        spinRight: 1, fwMode: 'thrust', escEff: 0.95, prop: propOf('18x11 folding'), motor: motor('MN505-S KV320'),
        tilt: { hinge: 'pitch', pivotOffset: 0.05, min: -14 * DEG, max: 100 * DEG, hover: 0, cruise: 90 * DEG, rate: 90 * DEG, tau: 0.05, allocate: true },   // min: TILT-RANGE RULE (strike −14.5°, contact −17°)
      },
      tiltRear: {
        label: 'Rear tilt rotors (pusher)', role: 'tilt', layout: 'pair', mount: 'boom', axis: 'up', pusher: true, x: -0.56, z: 0.08,
        spinRight: -1, fwMode: 'off', escEff: 0.95, prop: propOf('18x8 folding'), motor: motor('MN505-S KV320'),
        tilt: { hinge: 'pitch', pivotOffset: -0.05, min: -9 * DEG, max: 100 * DEG, hover: 0, cruise: 90 * DEG, rate: 90 * DEG, tau: 0.05, allocate: true },   // min: TILT-RANGE RULE (strike −9.5°, contact −12°)
      },
    },
    battery: { ...P45B, S: 6, P: 4, x: 0.1588, z: 0.08 },   // x re-balanced to the previous static margin (D-G2)
    payload: { x: -0.10, z: 0.075, bay: [0.32, 0.20, 0.12] },
    avionics: { x: 0.37, z: 0.04, powerW: 30 },
    gear: { xFront: 0.30, xRear: -0.25, y: null, yRear: null, z: 0.25, points: null, extra: [], deflection: 0.015, zeta: 0.6, mu: 0.5 },
    transition: transition({ vBlend: 11, vTrans: 15, tiltP1: 0.45, tiltRate: 0.3, p2Dur: 1.0, liftRampDown: 1.0 }),
    control: control({ mcRateBW: [12, 12, 7], mcAttBW: [5, 5, 3], cruiseSpeed: 17, indiCutoffHz: 10, indiForceCutoffHz: 3 }),
  },
];

export const PRESET_IDS = PRESETS.map((p) => p.id);

/**
 * Deep copy of a preset's parameter object (safe to edit). 'tilt-2p2@<placement>' returns the tilt-2p2 copy with that
 * motor placement applied (src/vehicle/placements.js, placement study E7).
 */
export function getPreset(id) {
  const { base, placement } = splitPresetId(id);
  const p = PRESETS.find((q) => q.id === base);
  if (!p) throw new Error(`getPreset: unknown preset '${base}' (known: ${PRESET_IDS.join(', ')})`);
  const copy = JSON.parse(JSON.stringify(p));
  return placement === null ? copy : applyPlacement(copy, placement, { props: PROPS });
}
bindPlacementBase(getPreset, PROPS);

/** Lightweight list for pickers/cards. */
export function presetCards() {
  return PRESETS.map((p) => ({ id: p.id, name: p.name, config: p.config, vtolType: p.vtolType, summary: p.summary, pros: [...p.pros], cons: [...p.cons], examples: [...p.examples], recommended: !!p.recommended }));
}
