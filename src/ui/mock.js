// Mock back-end for UI development: presets, param schema, vehicle model, simulator and analysis.
//
// The real modules (src/vehicle/*, src/sim/simulator.js, src/analysis/*) are written concurrently
// and match docs/SPEC.md §3, §5 and §6. The UI loads them dynamically and falls back to the
// functions here when they are missing or fail to load, so the application shell can be developed
// and demonstrated stand-alone. Nothing here is used when the real modules are available.
//
// Although it is a mock, the numbers are first-order physics, not random noise, so that plots look
// like the real thing and the UI layout is exercised with realistic magnitudes:
//   * Hover (momentum theory with figure of merit):  P_ideal = T^1.5 / sqrt(2 ρ A),
//     P_shaft = P_ideal / FM, P_bus = P_shaft / (η_m η_esc) + P_avionics.
//   * Edgewise / transition flight: Glauert inflow  v_i = v_h² / sqrt(V² + v_i²)  (fixed point),
//     P_shaft = κ T v_i + P_0 + D V, with the wing carrying L_w = ½ρV²S·CL_trans.
//   * Fixed-wing cruise (parabolic polar):  D = ½ρV²S·CD0 + W² / (½ρV²S·π e AR),
//     P_bus = D V / (η_p η_m η_esc) + P_avionics;  V_be = argmin P, V_br = argmin P/V.
//   * Battery: Li-ion OCV(SoC) table (11 points, Molicel P45B-class), terminal voltage
//     V = S·(OCV − I/P·R_cell);  usedWh = ∫ P_bus dt / 3600;  SoC = 1 − usedAh / capacity.
//   * Kinematics: point-mass guidance per controller mode (ground → spin-up → take-off → hover →
//     front transition → fixed-wing cruise / loiter with coordinated turns (tan φ = V ψ̇ / g) →
//     back transition → hover → land), driven by the same mission-item vocabulary as
//     src/sim/mission.js, integrated with forward Euler at 100 Hz, telemetry logged at 50 Hz (SPEC §0).
//     TelemetryFrames use the same units as the real Simulator (angles in degrees, vz up-positive).
// Numbers for masses / powers are taken from docs/research/05-sizing-calc.py output so the trade
// table resembles the real study.

import { G0, DEG, RAD, clamp, lerp, smoothstep, qFromEuler, qRotate, wrapPi } from '../core/math.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { summarizeFrames } from './format.js';

// ------------------------------------------------------------------------------------------
// Presets (abbreviated stand-ins for src/vehicle/presets.js)

const common = {
  mass: { payload: 1.5, avionics: 0.554, gear: 0.18, wiring: 0.33, misc: 0.16 },
  battery: { chemistry: 'liion', S: 6, P: 4, cellAh: 4.5, cellR0: 0.015, cellMass: 0.077, cutoffPerCell: 3.0, maxCellA: 45 },
  motor: { Kv: 300, Rm: 0.045, I0: 1.0, Imax: 40 },
  control: { attBandwidth: 6, rateBandwidth: 18, posBandwidth: 0.8 },
  avionicsPowerW: 30,
};

function preset(p) {
  return JSON.parse(JSON.stringify({ ...common, ...p, mass: { ...common.mass, ...(p.mass || {}) } }));
}

export const MOCK_PRESETS = [
  preset({
    id: 'tilt-2p2', name: '2+2 Tilt-rotor (MAIN)', config: 'tilt-2p2', vtolType: 'tiltrotor', recommended: true,
    summary: 'Two front rotors tilt on boom tips; two rear lift rotors stop and align in cruise. Twin booms + H-tail.',
    pros: ['Wide CG range between rotor rows', 'Only 2 tilt servos', 'Front tilt vectors thrust in hover gusts', 'ArduPilot / PX4 native'],
    cons: ['2 stopped rotors add cruise drag', 'Shared front prop is a compromise', 'Front motor-out not recoverable'],
    examples: ['MakeFlyEasy Freeman 2300', 'Archer Midnight', 'Vertical VX4'],
    mass: { structure: 2.07, propulsion: 1.12, tilt: 0.30, battery: 1.85 },
    wing: { span: 2.4, rootChord: 0.32, tipChord: 0.22, incidence: 0.035, sweep: 0, dihedral: 0.035, panels: 2 },
    tail: { type: 'H', area: 0.11, arm: 1.05, finArea: 0.05 },
    fuselage: { length: 1.05, width: 0.16, height: 0.17 },
    booms: { y: 0.55, xFront: 0.62, xRear: -1.05 },
    rotors: { D: 0.457, pitch: 0.203, liftD: 0.457, liftPitch: 0.155, blades: 2, CT0: 0.105, FM: 0.64 },
    transition: { vTrans: 14.5, vBlend: 11, tiltRate: 0.6, accelFront: 1.5, decelBack: 1.2, pitchFront: -0.03, vHover: 1.0 },
  }),
  preset({
    id: 'osprey', name: 'Wingtip twin tilt-rotor', config: 'osprey', vtolType: 'tiltrotor',
    summary: 'Two large wingtip rotors on tilting nacelles. Pitch via collective nacelle tilt, yaw via differential tilt.',
    pros: ['Lowest disk loading', 'Clean cruise, no dead rotors', 'Fewest motors'],
    cons: ['Very narrow CG range (on rotor axis)', 'Weak pitch authority without cyclic', 'Large gyroscopic moments', 'Big rotors complicate transport'],
    examples: ['Bell V-22 Osprey', 'Bell Eagle Eye', 'AW609'],
    mass: { structure: 2.31, propulsion: 0.85, tilt: 0.40, battery: 1.85 },
    wing: { span: 2.45, rootChord: 0.34, tipChord: 0.26, incidence: 0.035, sweep: 0, dihedral: 0, panels: 2 },
    tail: { type: 'H', area: 0.12, arm: 0.95, finArea: 0.06 },
    fuselage: { length: 1.25, width: 0.17, height: 0.18 },
    booms: { y: 0, xFront: 0, xRear: 0 },
    rotors: { D: 0.61, pitch: 0.305, blades: 3, CT0: 0.115, FM: 0.66 },
    transition: { vTrans: 15, vBlend: 11, tiltRate: 0.45, accelFront: 1.2, decelBack: 1.0, pitchFront: 0, vHover: 1.0 },
  }),
  preset({
    id: 'quadplane', name: 'Quadplane (4+1)', config: 'quadplane', vtolType: 'standard',
    summary: 'Four fixed lift rotors on twin booms plus a dedicated pusher for cruise. The PX4 "Standard VTOL".',
    pros: ['Simplest to build and tune', 'Best cruise propulsive efficiency', 'No tilt mechanisms', 'Wide CG range'],
    cons: ['4 stopped rotors: dead mass and drag', 'Hover gusts handled by attitude only', 'Highest motor count'],
    examples: ['PX4 Standard VTOL', 'Quantum Systems Vector (variant)', 'ALTI Transition'],
    mass: { structure: 2.02, propulsion: 1.48, tilt: 0, battery: 1.85 },
    wing: { span: 2.4, rootChord: 0.32, tipChord: 0.22, incidence: 0.035, sweep: 0, dihedral: 0.035, panels: 2 },
    tail: { type: 'H', area: 0.11, arm: 1.05, finArea: 0.05 },
    fuselage: { length: 1.05, width: 0.16, height: 0.17 },
    booms: { y: 0.55, xFront: 0.55, xRear: -1.05 },
    rotors: { D: 0.508, pitch: 0.165, blades: 2, CT0: 0.105, FM: 0.66, pusherD: 0.356, pusherPitch: 0.216 },
    transition: { vTrans: 14.5, vBlend: 11, tiltRate: 0, accelFront: 2.0, decelBack: 1.5, pitchFront: 0, vHover: 1.0 },
  }),
  preset({
    id: 'tilt-tri', name: 'Tri tilt-rotor', config: 'tilt-tri', vtolType: 'tiltrotor',
    summary: 'Two front tilting rotors and one rear lift rotor with a yaw-tilt servo.',
    pros: ['Lowest part count among tilters', 'Proven 2.4 m class endurance', 'Compact transport'],
    cons: ['No motor-out tolerance', 'Rear rotor carries a third of the weight', 'Narrower CG range'],
    examples: ['Quantum Systems Trinity F90+', 'Skyeye Sierra'],
    mass: { structure: 1.98, propulsion: 1.02, tilt: 0.39, battery: 1.85 },
    wing: { span: 2.4, rootChord: 0.32, tipChord: 0.22, incidence: 0.035, sweep: 0, dihedral: 0.035, panels: 2 },
    tail: { type: 'V', area: 0.12, arm: 1.0, finArea: 0 },
    fuselage: { length: 1.1, width: 0.16, height: 0.17 },
    booms: { y: 0.5, xFront: 0.55, xRear: 0 },
    rotors: { D: 0.508, pitch: 0.203, blades: 2, CT0: 0.11, FM: 0.63 },
    transition: { vTrans: 14.5, vBlend: 11, tiltRate: 0.6, accelFront: 1.5, decelBack: 1.2, pitchFront: -0.02, vHover: 1.0 },
  }),
  preset({
    id: 'tailsitter-quad', name: 'Quad tailsitter flying wing', config: 'tailsitter-quad', vtolType: 'tailsitter',
    summary: 'Four fixed motors on a flying wing with fins; the whole aircraft pitches 90° between hover and cruise.',
    pros: ['Fewest actuators, no dead weight', 'Lightest airframe', 'Compact'],
    cons: ['Wind-sensitive on the ground and at landing', 'Large payload bay hard (body rotates 90°)', 'Altitude excursion during pitch-over'],
    examples: ['Wingtra One', 'Atmos Marlyn', 'Google Wing (early)'],
    mass: { structure: 1.53, propulsion: 1.20, tilt: 0, battery: 1.85, gear: 0.12 },
    wing: { span: 2.2, rootChord: 0.45, tipChord: 0.22, incidence: 0, sweep: 0.35, dihedral: 0, panels: 2 },
    tail: { type: 'fins', area: 0, arm: 0, finArea: 0.06 },
    fuselage: { length: 0.75, width: 0.18, height: 0.14 },
    booms: { y: 0, xFront: 0, xRear: 0 },
    rotors: { D: 0.457, pitch: 0.203, blades: 2, CT0: 0.105, FM: 0.64 },
    transition: { vTrans: 16.5, vBlend: 12.5, tiltRate: 0, accelFront: 2.0, decelBack: 1.5, pitchFront: 0, vHover: 1.0, tailsitterPitchRate: 0.6 },
  }),
  preset({
    id: 'tiltwing-tandem', name: 'Tandem tilt-wing', config: 'tiltwing-tandem', vtolType: 'tiltwing',
    summary: 'Front and rear wings tilt with two rotors each; slipstream keeps the wings unstalled.',
    pros: ['No rotor download', 'Smooth slipstream over the wing', 'All rotors used in cruise'],
    cons: ['Heavy wing pivots', 'Dangerous mid-transition gust window', 'Low measured L/D at this scale'],
    examples: ['Airbus A³ Vahana', 'NASA GL-10 Greased Lightning'],
    mass: { structure: 1.87, propulsion: 1.32, tilt: 0.60, battery: 1.85 },
    wing: { span: 1.9, rootChord: 0.24, tipChord: 0.2, incidence: 0.02, sweep: 0, dihedral: 0, panels: 2 },
    tail: { type: 'fins', area: 0, arm: 0, finArea: 0.05 },
    fuselage: { length: 1.4, width: 0.17, height: 0.17 },
    booms: { y: 0, xFront: 0, xRear: 0 },
    rotors: { D: 0.406, pitch: 0.203, blades: 2, CT0: 0.11, FM: 0.62 },
    transition: { vTrans: 15.5, vBlend: 11.5, tiltRate: 0.4, accelFront: 1.2, decelBack: 1.0, pitchFront: 0, vHover: 1.0 },
  }),
  preset({
    id: 'tilt-quad', name: 'Quad tilt-rotor (all tilt)', config: 'tilt-quad', vtolType: 'tiltrotor',
    summary: 'All four rotors tilt; level-attitude station keeping in hover, all four provide thrust in cruise.',
    pros: ['Best hover wind tolerance', 'Partial motor-out re-allocation', 'Level fuselage in hover gusts'],
    cons: ['4 tilt mechanisms', 'Lightly loaded props in cruise', 'Heaviest'],
    examples: ['Wingcopter 198', 'Joby S4 (6 tilt)'],
    mass: { structure: 2.02, propulsion: 1.30, tilt: 0.60, battery: 1.85 },
    wing: { span: 2.4, rootChord: 0.32, tipChord: 0.22, incidence: 0.035, sweep: 0, dihedral: 0.035, panels: 2 },
    tail: { type: 'H', area: 0.11, arm: 1.05, finArea: 0.05 },
    fuselage: { length: 1.05, width: 0.16, height: 0.17 },
    booms: { y: 0.55, xFront: 0.6, xRear: -0.6 },
    rotors: { D: 0.457, pitch: 0.203, blades: 2, CT0: 0.11, FM: 0.62 },
    transition: { vTrans: 15, vBlend: 11, tiltRate: 0.6, accelFront: 1.5, decelBack: 1.2, pitchFront: 0, vHover: 1.0 },
  }),
];

export function mockGetPreset(id) {
  const p = MOCK_PRESETS.find((x) => x.id === id) || MOCK_PRESETS[0];
  return JSON.parse(JSON.stringify(p));
}

// ------------------------------------------------------------------------------------------
// Param schema (subset of the real PARAM_SCHEMA; same entry shape as SPEC §3.2)

const TILT = ['tilt-2p2', 'osprey', 'tilt-tri', 'tilt-quad', 'tiltwing-tandem'];
export const MOCK_SCHEMA = [
  { key: 'mass.payload', group: 'Mass', label: 'Payload', unit: 'kg', min: 0, max: 3, step: 0.05, type: 'number', help: 'SKY3-017: 0–1.5 kg payload at the CG.' },
  { key: 'mass.battery', group: 'Mass', label: 'Battery pack', unit: 'kg', min: 0.5, max: 4, step: 0.05, type: 'number' },
  { key: 'mass.avionics', group: 'Mass', label: 'Avionics', unit: 'kg', min: 0.1, max: 1.5, step: 0.01, type: 'number' },
  { key: 'mass.structure', group: 'Mass', label: 'Structure (wing, tail, fuselage, booms)', unit: 'kg', min: 0.5, max: 5, step: 0.01, type: 'number' },
  { key: 'mass.propulsion', group: 'Mass', label: 'Motors + ESC + props', unit: 'kg', min: 0.3, max: 3, step: 0.01, type: 'number' },
  { key: 'mass.tilt', group: 'Mass', label: 'Tilt mechanisms', unit: 'kg', min: 0, max: 1.5, step: 0.01, type: 'number', configs: TILT },
  { key: 'wing.span', group: 'Wing', label: 'Span', unit: 'm', min: 1.2, max: 3.5, step: 0.01, type: 'number' },
  { key: 'wing.rootChord', group: 'Wing', label: 'Root chord', unit: 'm', min: 0.12, max: 0.6, step: 0.005, type: 'number' },
  { key: 'wing.tipChord', group: 'Wing', label: 'Tip chord', unit: 'm', min: 0.08, max: 0.5, step: 0.005, type: 'number' },
  { key: 'wing.incidence', group: 'Wing', label: 'Incidence', unit: 'rad', min: -0.05, max: 0.12, step: 0.0017453, type: 'number' },
  { key: 'wing.sweep', group: 'Wing', label: 'LE sweep', unit: 'rad', min: 0, max: 0.6, step: 0.0087266, type: 'number' },
  { key: 'wing.panels', group: 'Wing', label: 'Transport pieces', unit: '', min: 1, max: 4, step: 1, type: 'select', options: [1, 2, 3, 4], help: 'SKY3-014: wing splits into this many pieces.' },
  { key: 'tail.area', group: 'Tail', label: 'Horizontal tail area', unit: 'm²', min: 0.03, max: 0.3, step: 0.005, type: 'number', configs: ['tilt-2p2', 'osprey', 'quadplane', 'tilt-quad', 'tilt-tri'] },
  { key: 'tail.arm', group: 'Tail', label: 'Tail arm', unit: 'm', min: 0.4, max: 1.6, step: 0.01, type: 'number', configs: ['tilt-2p2', 'osprey', 'quadplane', 'tilt-quad', 'tilt-tri'] },
  { key: 'tail.finArea', group: 'Tail', label: 'Fin area (total)', unit: 'm²', min: 0, max: 0.15, step: 0.005, type: 'number' },
  { key: 'booms.y', group: 'Rotor layout', label: 'Boom lateral position', unit: 'm', min: 0.3, max: 0.9, step: 0.01, type: 'number', configs: ['tilt-2p2', 'quadplane', 'tilt-quad', 'tilt-tri'] },
  { key: 'booms.xFront', group: 'Rotor layout', label: 'Front rotor station', unit: 'm', min: 0.3, max: 0.9, step: 0.01, type: 'number', configs: ['tilt-2p2', 'quadplane', 'tilt-quad', 'tilt-tri'] },
  { key: 'rotors.D', group: 'Propellers', label: 'Main prop diameter', unit: 'm', min: 0.25, max: 0.8, step: 0.0127, type: 'number' },
  { key: 'rotors.pitch', group: 'Propellers', label: 'Main prop pitch', unit: 'm', min: 0.08, max: 0.4, step: 0.0127, type: 'number' },
  { key: 'rotors.liftD', group: 'Propellers', label: 'Rear lift prop diameter', unit: 'm', min: 0.25, max: 0.8, step: 0.0127, type: 'number', configs: ['tilt-2p2'] },
  { key: 'rotors.blades', group: 'Propellers', label: 'Blades', unit: '', min: 2, max: 4, step: 1, type: 'select', options: [2, 3, 4] },
  { key: 'rotors.FM', group: 'Propellers', label: 'Figure of merit (mock)', unit: '', min: 0.4, max: 0.8, step: 0.01, type: 'number' },
  { key: 'motor.Kv', group: 'Motor', label: 'Kv', unit: 'rpm/V', min: 100, max: 900, step: 5, type: 'number' },
  { key: 'motor.Rm', group: 'Motor', label: 'Winding resistance', unit: 'Ω', min: 0.01, max: 0.3, step: 0.001, type: 'number' },
  { key: 'motor.Imax', group: 'Motor', label: 'Max current', unit: 'A', min: 10, max: 100, step: 1, type: 'number' },
  { key: 'battery.chemistry', group: 'Battery', label: 'Chemistry', unit: '', type: 'select', options: ['liion', 'lipo'] },
  { key: 'battery.S', group: 'Battery', label: 'Cells in series (S)', unit: '', min: 3, max: 14, step: 1, type: 'number' },
  { key: 'battery.P', group: 'Battery', label: 'Parallel strings (P)', unit: '', min: 1, max: 10, step: 1, type: 'number' },
  { key: 'battery.cellAh', group: 'Battery', label: 'Cell capacity', unit: 'Ah', min: 1, max: 10, step: 0.1, type: 'number' },
  { key: 'transition.vTrans', group: 'Transition', label: 'Transition airspeed', unit: 'm/s', min: 8, max: 25, step: 0.5, type: 'number' },
  { key: 'transition.vBlend', group: 'Transition', label: 'Blend airspeed', unit: 'm/s', min: 5, max: 20, step: 0.5, type: 'number' },
  { key: 'transition.tiltRate', group: 'Transition', label: 'Tilt rate', unit: 'rad/s', min: 0.1, max: 2, step: 0.0174533, type: 'number', configs: TILT },
  { key: 'transition.accelFront', group: 'Transition', label: 'Front-transition accel.', unit: 'm/s²', min: 0.5, max: 4, step: 0.1, type: 'number' },
  { key: 'transition.decelBack', group: 'Transition', label: 'Back-transition decel.', unit: 'm/s²', min: 0.5, max: 4, step: 0.1, type: 'number' },
  { key: 'control.attBandwidth', group: 'Controller', label: 'Attitude bandwidth', unit: '1/s', min: 1, max: 15, step: 0.5, type: 'number' },
  { key: 'control.rateBandwidth', group: 'Controller', label: 'Rate bandwidth', unit: '1/s', min: 5, max: 60, step: 1, type: 'number' },
  { key: 'control.posBandwidth', group: 'Controller', label: 'Position bandwidth', unit: '1/s', min: 0.2, max: 3, step: 0.1, type: 'number' },
];

// ------------------------------------------------------------------------------------------
// Real preset shape (src/vehicle/presets.js) → mock shape, and a curated fallback schema for the
// real shape used while src/vehicle/schema.js does not exist yet.

/** True for parameter objects in the real src/vehicle/presets.js shape (rotor groups with prop/motor). */
export function isRealParams(p) {
  if (!p || typeof p !== 'object') return false;
  if (p.massBudget) return true;
  const r = p.rotors;
  return !!(r && typeof r === 'object' && Object.values(r).some((g) => g && typeof g === 'object' && (g.prop || g.motor)));
}

/** Planform area of a real wing spec: constant-chord centre section + two linearly tapered outer panels. */
export function realWingArea(w) {
  if (!w) return 0;
  const cs = Math.min(w.centerSpan || 0, w.span);
  return cs * w.rootChord + (w.span - cs) * (w.rootChord + w.tipChord) / 2;
}

/**
 * Map a real preset (SPEC §3.2 / presets.js) onto the flat mock parameter set used by mockBuildVehicle.
 * Masses: battery = S·P·m_cell·(1 + overhead) (as the real builder); wing = areal density × S × factor
 * + joints; payload/avionics/gear from `mass`; the remaining groups from the research mass budget.
 * Tilt rate: presets give a fraction of hover→cruise travel per second; the mock servo wants rad/s, so
 * ω = f·(δ_cruise − δ_hover) with the travel of the first tilting group (π/2 when unknown).
 */
export function adaptRealParams(src) {
  const p = JSON.parse(JSON.stringify(src));
  const groups = Object.entries(p.rotors || {}).filter(([, g]) => g && typeof g === 'object');
  const byRole = (role) => groups.find(([, g]) => g.role === role)?.[1];
  const primary = byRole('tilt') || byRole('lift') || groups[0]?.[1] || {};
  const lift = byRole('lift');
  const cruise = byRole('cruise');
  const mb = p.massBudget || {};
  const m = p.mass || {};
  const st = p.structure || {};
  const b = p.battery || {};
  const wing = p.wing || {};
  const S1 = realWingArea(wing), S2 = realWingArea(p.rearWing);
  const wingMass = Number.isFinite(st.wingAreal) ? (st.wingAreal * (st.wingFactor || 1) * (S1 + S2) + 2 * (st.wingJoint || 0)) : (mb.wing || 0);
  const batteryMass = (b.S && b.P && b.cellMass) ? b.S * b.P * b.cellMass * (1 + (b.overheadFrac || 0)) : (mb.battery || 1.85);
  const tiltGroup = groups.find(([, g]) => g.tilt)?.[1];
  const travel = tiltGroup ? Math.abs((tiltGroup.tilt.cruise ?? Math.PI / 2) - (tiltGroup.tilt.hover ?? 0)) || Math.PI / 2 : Math.PI / 2;
  const tailArm = p.tail && Number.isFinite(p.tail.x) ? Math.abs(p.tail.x) : 0;
  const boomGroups = groups.filter(([, g]) => g.mount === 'boom');
  const xs = boomGroups.map(([, g]) => g.x).filter(Number.isFinite);
  return {
    id: p.id, name: p.name, config: p.config, vtolType: p.vtolType, recommended: !!p.recommended,
    mass: {
      payload: m.payload ?? mb.payload ?? 1.5, battery: batteryMass, avionics: m.avionics ?? mb.avionics ?? 0.55,
      structure: wingMass + (mb.tail || 0) + (mb.fuselage || 0) + (mb.booms || 0),
      propulsion: mb.propulsion ?? 1.1, tilt: (mb.tilt || 0) + (mb.servos || 0), gear: m.gear ?? mb.gear ?? 0.18,
      wiring: mb.wiringMisc ?? 0.45, misc: m.extra || 0,
    },
    wing: { span: (wing.span || 2.4), rootChord: wing.rootChord || 0.3, tipChord: wing.tipChord || 0.22, area: S1 + S2,
      sweep: wing.sweepC4 || 0, dihedral: wing.dihedral || 0, incidence: wing.incidence || 0, panels: wing.centerSpan > 0 ? 3 : 2 },
    tail: { area: p.tail?.area || 0, arm: tailArm, finArea: p.tail?.finArea || 0, type: p.tail?.type === 'V' || p.tail?.type === 'invV' ? 'V' : p.tail?.type },
    fuselage: { length: p.fuselage?.length ?? 1, width: p.fuselage?.width ?? 0.2, height: p.fuselage?.height ?? 0.18 },
    booms: { y: p.booms?.y ?? 0.45, xFront: xs.length ? Math.max(...xs) : 0.6, xRear: p.tail?.x ?? -1.0 },
    rotors: { D: primary.prop?.D ?? 0.457, pitch: primary.prop?.pitch ?? 0.2, blades: primary.prop?.blades ?? 2,
      liftD: lift?.prop?.D ?? primary.prop?.D ?? 0.457, pusherD: cruise?.prop?.D ?? 0.356, FM: 0.65,
      // loaded full-throttle speed / no-load speed, calibrated so MAIN gives T/W ≈ 2.0 (research 05 table)
      speedFrac: 0.62 },
    motor: { Kv: primary.motor?.Kv ?? 360, Rm: primary.motor?.Rm ?? 0.04, I0: primary.motor?.I0 ?? 1, Imax: primary.motor?.Imax ?? 45 },
    battery: { chemistry: b.chemistry || 'liion', S: b.S || 6, P: b.P || 4, cellAh: b.cellAh || 4.5, cellR0: b.cellR0 ?? 0.015 },
    transition: { ...(p.transition || {}), tiltRate: (p.transition?.tiltRate ?? 0.3) * travel },
    control: { ...(p.control || {}), attBandwidth: p.control?.mcAttBW?.[0] ?? 6, rateBandwidth: p.control?.mcRateBW?.[0] ?? 18, posBandwidth: p.control?.posKp?.[0] ?? 0.8 },
    avionicsPowerW: p.avionics?.powerW ?? 30,
  };
}

const ROTOR_GROUP_HINT = { tilt: 'tilting', lift: 'lift (hover only)', cruise: 'cruise (pusher)' };

/**
 * Curated editor schema for the real preset shape (SPEC §3.2 entry format). Rotor-group entries are
 * generated for every group name that occurs in `presets`, restricted (`configs`) to the presets that
 * have it; entries whose value is missing/null in the current params are hidden by the editor.
 * Units are SI; 'rad' fields are shown in degrees by the editor; '1/s' marks bandwidths (no conversion).
 */
export function fallbackSchemaFor(presets = []) {
  const n = (key, group, label, unit, min, max, step, extra = {}) => ({ key, group, label, unit, min, max, step, type: 'number', ...extra });
  const out = [
    n('mass.payload', 'Mass & balance', 'Payload', 'kg', 0, 3, 0.05, { help: 'SKY3-017: 0–1.5 kg payload.' }),
    n('payload.x', 'Mass & balance', 'Payload station x', 'm', -0.5, 0.6, 0.005, { help: 'FRD design frame, origin at wing-root quarter chord.' }),
    n('battery.x', 'Mass & balance', 'Battery station x', 'm', -0.7, 0.7, 0.005),
    n('mass.avionics', 'Mass & balance', 'Avionics mass', 'kg', 0.1, 1.5, 0.01),
    n('mass.gear', 'Mass & balance', 'Landing gear mass', 'kg', 0.05, 0.6, 0.01),
    n('mass.extra', 'Mass & balance', 'Extra / ballast mass', 'kg', 0, 2, 0.01),
    n('mass.extraX', 'Mass & balance', 'Ballast station x', 'm', -0.8, 0.8, 0.005),
    n('structure.wingFactor', 'Mass & balance', 'Wing structure factor', '', 0.6, 2, 0.05, { help: 'Multiplies the wing areal density (wingtip rotor loads etc.).' }),
    n('wing.span', 'Wing', 'Span', 'm', 1.2, 3.5, 0.01),
    n('wing.rootChord', 'Wing', 'Root chord', 'm', 0.12, 0.6, 0.005),
    n('wing.tipChord', 'Wing', 'Tip chord', 'm', 0.08, 0.5, 0.005),
    n('wing.centerSpan', 'Wing', 'Centre-section span', 'm', 0, 1.2, 0.01, { help: 'Constant-chord centre piece; outer panels taper to the tip chord.' }),
    n('wing.sweepC4', 'Wing', 'Quarter-chord sweep', 'rad', -0.1, 0.7, 0.0087266),
    n('wing.dihedral', 'Wing', 'Dihedral', 'rad', -0.1, 0.2, 0.0043633),
    n('wing.incidence', 'Wing', 'Incidence', 'rad', -0.05, 0.12, 0.0017453),
    n('wing.e', 'Wing', 'Oswald efficiency e', '', 0.6, 0.95, 0.01),
    n('wing.clmaxFactor', 'Wing', '3-D CLmax / section clmax', '', 0.7, 1, 0.01),
    n('wing.aileron.chord', 'Wing', 'Aileron chord fraction', '', 0.15, 0.4, 0.01),
    n('wing.aileron.max', 'Wing', 'Aileron max deflection', 'rad', 0.1, 0.6, 0.0087266),
    n('wing.tilt.rate', 'Wing', 'Wing tilt rate limit', 'rad/s', 0.2, 2, 0.0174533, { help: 'Tilt-wing only.' }),
    n('wing.tilt.pivotChordFrac', 'Wing', 'Wing tilt pivot (chord fraction)', '', 0, 0.6, 0.01),
    n('rearWing.span', 'Wing', 'Rear wing span', 'm', 0.8, 3, 0.01),
    n('rearWing.rootChord', 'Wing', 'Rear wing root chord', 'm', 0.1, 0.5, 0.005),
    n('rearWing.tipChord', 'Wing', 'Rear wing tip chord', 'm', 0.08, 0.5, 0.005),
    n('tail.x', 'Tail & fuselage', 'Tail station x (arm)', 'm', -1.8, 0.3, 0.01),
    n('tail.area', 'Tail & fuselage', 'Horizontal tail area', 'm²', 0, 0.3, 0.005, { help: '0 = no horizontal tail (tailless layouts).' }),
    n('tail.incidence', 'Tail & fuselage', 'Tail incidence', 'rad', -0.1, 0.05, 0.0017453),
    n('tail.elevatorChord', 'Tail & fuselage', 'Elevator chord fraction', '', 0, 0.5, 0.01),
    n('tail.finArea', 'Tail & fuselage', 'Fin area (total)', 'm²', 0, 0.2, 0.005),
    n('tail.finHeight', 'Tail & fuselage', 'Fin height', 'm', 0, 0.5, 0.01),
    n('fuselage.length', 'Tail & fuselage', 'Fuselage length', 'm', 0.4, 1.4, 0.01, { help: 'SKY3-014: ≤ 1.05 m to fit the trunk floor.' }),
    n('fuselage.width', 'Tail & fuselage', 'Fuselage width', 'm', 0.08, 0.4, 0.005),
    n('fuselage.height', 'Tail & fuselage', 'Fuselage height', 'm', 0.08, 0.35, 0.005),
    n('booms.y', 'Tail & fuselage', 'Boom lateral position', 'm', 0.2, 0.9, 0.005),
  ];
  // rotor groups (union over presets)
  const seen = new Map();
  for (const pr of presets) {
    for (const [gk, g] of Object.entries(pr.rotors || {})) {
      if (!g || typeof g !== 'object') continue;
      if (!seen.has(gk)) seen.set(gk, { label: g.label || gk, role: g.role, configs: [], tilt: false });
      seen.get(gk).configs.push(pr.id);
      if (g.tilt) seen.get(gk).tilt = true;
    }
  }
  for (const [gk, info] of seen) {
    const group = `Rotors: ${info.label}`;
    const c = { configs: info.configs };
    const k = (s) => `rotors.${gk}.${s}`;
    out.push(
      n(k('x'), group, 'Hub station x', 'm', -1.4, 1.2, 0.005, { ...c, help: `${ROTOR_GROUP_HINT[info.role] || info.role} group; design-frame x of the hub (servo neutral).` }),
      n(k('prop.D'), group, 'Prop diameter', 'm', 0.2, 0.9, 0.0127, { ...c, help: 'Half-inch steps (0.0127 m).' }),
      n(k('prop.pitch'), group, 'Prop pitch', 'm', 0.05, 0.4, 0.0127, c),
      { key: k('prop.blades'), group, label: 'Blades', unit: '', type: 'select', options: [2, 3, 4], ...c },
      n(k('motor.Kv'), group, 'Motor Kv', 'rpm/V', 100, 900, 5, c),
      n(k('motor.Rm'), group, 'Winding resistance', 'Ω', 0.01, 0.2, 0.001, c),
      n(k('motor.Imax'), group, 'Max motor current', 'A', 10, 100, 1, c),
    );
    if (info.tilt) {
      out.push(
        n(k('tilt.cruise'), group, 'Cruise tilt angle', 'rad', 0, 1.75, 0.0087266, c),
        n(k('tilt.max'), group, 'Tilt upper limit', 'rad', 0, 1.9, 0.0087266, c),
        n(k('tilt.rate'), group, 'Tilt servo rate limit', 'rad/s', 0.3, 3, 0.0174533, c),
      );
    }
  }
  out.push(
    { key: 'battery.chemistry', group: 'Battery & avionics', label: 'Chemistry', unit: '', type: 'select', options: ['liion', 'lipo'] },
    n('battery.S', 'Battery & avionics', 'Cells in series (S)', '', 3, 14, 1),
    n('battery.P', 'Battery & avionics', 'Parallel strings (P)', '', 1, 10, 1),
    n('battery.cellAh', 'Battery & avionics', 'Cell capacity', 'Ah', 1, 10, 0.1),
    n('battery.cellR0', 'Battery & avionics', 'Cell resistance', 'Ω', 0.005, 0.06, 0.001),
    n('avionics.powerW', 'Battery & avionics', 'Avionics power', 'W', 5, 80, 1),
    n('transition.vBlend', 'Transition', 'Blend airspeed', 'm/s', 5, 20, 0.5, { help: 'Above this airspeed fixed-wing surfaces blend in.' }),
    n('transition.vTrans', 'Transition', 'Transition airspeed', 'm/s', 8, 25, 0.5, { help: 'Front transition completes at this airspeed (PX4 VT_ARSP_TRANS).' }),
    n('transition.tiltP1', 'Transition', 'Phase-1 tilt fraction', '', 0, 0.8, 0.01),
    n('transition.tiltRate', 'Transition', 'Tilt rate (fraction of travel)', '1/s', 0.05, 1.5, 0.01),
    n('transition.p2Dur', 'Transition', 'Phase-2 duration', 's', 0.2, 5, 0.1),
    n('transition.accelFront', 'Transition', 'Front-transition accel.', 'm/s²', 0.5, 4, 0.1),
    n('transition.decelBack', 'Transition', 'Back-transition decel.', 'm/s²', 0.5, 4, 0.1),
    n('transition.pitchBackMax', 'Transition', 'Max back-transition pitch', 'rad', 0, 0.5, 0.0087266),
    n('transition.vHover', 'Transition', 'Back-transition done below', 'm/s', 1, 8, 0.5),
    n('transition.btTiltDur', 'Transition', 'Back-transition tilt time', 's', 0.5, 5, 0.1),
    n('transition.frontTimeout', 'Transition', 'Front-transition timeout', 's', 5, 40, 1),
    n('transition.altLossAbort', 'Transition', 'Abort on altitude loss', 'm', 3, 30, 1),
    n('control.cruiseSpeed', 'Controller', 'Cruise airspeed', 'm/s', 12, 28, 0.5),
    n('control.mcRateBW.0', 'Controller', 'MC roll-rate bandwidth', '1/s', 4, 30, 0.5),
    n('control.mcAttBW.0', 'Controller', 'MC roll-attitude bandwidth', '1/s', 1, 12, 0.25),
    n('control.fwAttBW.0', 'Controller', 'FW roll-attitude bandwidth', '1/s', 1, 10, 0.25),
    n('control.tiltMaxDeg', 'Controller', 'Max hover tilt', 'deg', 10, 45, 1),
    n('control.rollMaxDeg', 'Controller', 'Max FW bank', 'deg', 10, 50, 1),
    n('control.velMaxH', 'Controller', 'Max hover ground speed', 'm/s', 1, 12, 0.5),
    n('control.takeoffClimb', 'Controller', 'Take-off climb rate', 'm/s', 0.5, 4, 0.1),
    n('control.landDescent', 'Controller', 'Landing descent rate', 'm/s', 0.3, 2, 0.1),
    n('gear.z', 'Controller', 'Gear contact depth below datum', 'm', 0.1, 0.45, 0.005),
  );
  return out;
}

// ------------------------------------------------------------------------------------------
// Vehicle model (subset of SPEC §3.1 VehicleModel)

const COLORS = {
  fuselage: '#cbd5e1', wing: '#e2e8f0', tail: '#cbd5e1', flap: '#94a3b8', boom: '#475569',
  nacelle: '#334155', prop: '#0f172a', gear: '#1e293b', battery: '#f59e0b', payload: '#22c55e', avionics: '#38bdf8',
};

/** Rotor + servo layout per configuration (body frame, CG origin, metres). */
function layoutFor(p) {
  const by = p.booms?.y ?? 0.55, xf = p.booms?.xFront ?? 0.6, xr = p.booms?.xRear ?? -1.0;
  const D = p.rotors?.D ?? 0.457, Dl = p.rotors?.liftD ?? D;
  const hw = (p.wing?.span ?? 2.4) / 2;
  const up = [0, 0, -1], fwd = [1, 0, 0];
  const tiltHinge = [0, -1, 0];
  const R = [];
  const S = [];
  const surf = (name, min = -0.44, max = 0.44) => S.push({ name, kind: 'surface', min, max, rate: 6, tau: 0.03, init: 0, allocate: true });
  const tilt = (name, hoverAngle = 0, cruiseAngle = Math.PI / 2, min = -0.2, max = 1.75) =>
    S.push({ name, kind: 'tilt', min, max, rate: p.transition?.tiltRate || 0.6, tau: 0.05, init: hoverAngle, allocate: true, hoverAngle, cruiseAngle });
  const rotor = (name, hub, axis, Dm, role, spin, tiltServo = -1, pivot = null) =>
    R.push({ name, D: Dm, R: Dm / 2, pitch: p.rotors?.pitch ?? 0.2, blades: p.rotors?.blades ?? 2, spin, hub, axis, role,
      tiltServo, pivot: pivot || hub, hinge: tiltHinge, fwMode: role === 'lift' ? 'off' : 'thrust',
      motor: { ...p.motor }, escEff: 0.95 });
  switch (p.config) {
    case 'osprey':
      surf('aileron L'); surf('aileron R'); surf('elevator'); surf('rudder');
      tilt('tilt L'); tilt('tilt R');
      rotor('wingtip L', [0.32, -hw, -0.06], up, D, 'tilt', 1, 4, [0.05, -hw, -0.06]);
      rotor('wingtip R', [0.32, hw, -0.06], up, D, 'tilt', -1, 5, [0.05, hw, -0.06]);
      break;
    case 'quadplane':
      surf('aileron L'); surf('aileron R'); surf('elevator'); surf('rudder');
      rotor('lift FL', [xf, -by, -0.08], up, D, 'lift', 1);
      rotor('lift FR', [xf, by, -0.08], up, D, 'lift', -1);
      rotor('lift RL', [-0.5, -by, -0.08], up, D, 'lift', -1);
      rotor('lift RR', [-0.5, by, -0.08], up, D, 'lift', 1);
      rotor('pusher', [-0.62, 0, 0], fwd, p.rotors?.pusherD ?? 0.356, 'cruise', 1);
      break;
    case 'tilt-tri':
      surf('aileron L'); surf('aileron R'); surf('ruddervator L'); surf('ruddervator R');
      tilt('tilt L'); tilt('tilt R'); tilt('yaw tilt', 0, 0, -0.35, 0.35);
      rotor('front L', [xf, -by, -0.05], up, D, 'tilt', 1, 4, [xf - 0.05, -by, -0.02]);
      rotor('front R', [xf, by, -0.05], up, D, 'tilt', -1, 5, [xf - 0.05, by, -0.02]);
      rotor('rear', [-0.85, 0, -0.1], up, D, 'lift', 1);
      R[2].tiltServo = 6; R[2].hinge = [1, 0, 0]; R[2].pivot = [-0.85, 0, -0.05];
      break;
    case 'tailsitter-quad':
      surf('elevon L', -0.5, 0.5); surf('elevon R', -0.5, 0.5);
      rotor('top L', [0.28, -0.42, -0.2], fwd, D, 'tilt', 1);
      rotor('top R', [0.28, 0.42, -0.2], fwd, D, 'tilt', -1);
      rotor('bottom L', [0.28, -0.42, 0.2], fwd, D, 'tilt', -1);
      rotor('bottom R', [0.28, 0.42, 0.2], fwd, D, 'tilt', 1);
      break;
    case 'tiltwing-tandem': {
      surf('flaperon FL'); surf('flaperon FR'); surf('flaperon RL'); surf('flaperon RR');
      tilt('front wing', Math.PI / 2, 0, -0.1, 1.7); tilt('rear wing', Math.PI / 2, 0, -0.1, 1.7);
      const wf = 0.55, wr = -0.6;
      const twHinge = [0, 1, 0];
      rotor('front L', [wf + 0.25, -0.5, 0], fwd, D, 'tilt', 1, 4, [wf, -0.5, 0]);
      rotor('front R', [wf + 0.25, 0.5, 0], fwd, D, 'tilt', -1, 4, [wf, 0.5, 0]);
      rotor('rear L', [wr + 0.25, -0.7, -0.12], fwd, D, 'tilt', -1, 5, [wr, -0.7, -0.12]);
      rotor('rear R', [wr + 0.25, 0.7, -0.12], fwd, D, 'tilt', 1, 5, [wr, 0.7, -0.12]);
      for (const r of R) r.hinge = twHinge;
      break;
    }
    case 'tilt-quad':
      surf('aileron L'); surf('aileron R'); surf('elevator'); surf('rudder');
      tilt('tilt FL'); tilt('tilt FR'); tilt('tilt RL'); tilt('tilt RR');
      rotor('front L', [xf, -by, -0.05], up, D, 'tilt', 1, 4, [xf - 0.05, -by, -0.02]);
      rotor('front R', [xf, by, -0.05], up, D, 'tilt', -1, 5, [xf - 0.05, by, -0.02]);
      rotor('rear L', [xr, -by, -0.05], up, D, 'tilt', -1, 6, [xr + 0.05, -by, -0.02]);
      rotor('rear R', [xr, by, -0.05], up, D, 'tilt', 1, 7, [xr + 0.05, by, -0.02]);
      break;
    case 'tilt-2p2':
    default:
      surf('aileron L'); surf('aileron R'); surf('elevator'); surf('rudder');
      tilt('tilt L'); tilt('tilt R');
      rotor('front L', [xf, -by, -0.05], up, D, 'tilt', 1, 4, [xf - 0.06, -by, -0.02]);
      rotor('front R', [xf, by, -0.05], up, D, 'tilt', -1, 5, [xf - 0.06, by, -0.02]);
      rotor('rear L', [-0.5, -by, -0.08], up, Dl, 'lift', -1);
      rotor('rear R', [-0.5, by, -0.08], up, Dl, 'lift', 1);
  }
  return { rotors: R, servos: S };
}

function macOf(cr, ct) {
  const l = ct / cr;
  return (2 / 3) * cr * (1 + l + l * l) / (1 + l);
}

function geometryFor(p, rotors, servos) {
  const parts = [];
  const add = (part) => { parts.push({ parent: null, servo: -1, ...part }); return part.id; };
  const w = p.wing || {}, f = p.fuselage || {}, b = p.booms || {};
  const span = w.span ?? 2.4, cr = w.rootChord ?? 0.3, ct = w.tipChord ?? 0.22;
  const sweepX = Math.tan(w.sweep || 0) * span / 2;
  const zw = -0.07, xLE = 0.1;
  const fl = f.length ?? 1.05;
  add({ id: 'fuselage', type: 'fuselage', center: [0.0, 0, 0], length: fl, width: f.width ?? 0.16, height: f.height ?? 0.17, noseFraction: 0.3, color: COLORS.fuselage });
  const tandem = p.config === 'tiltwing-tandem';
  const wings = tandem
    ? [{ x: 0.55 + 0.06, hs: 0.62, servo: 4, z: 0, name: 'front' }, { x: -0.6 + 0.06, hs: 0.95, servo: 5, z: -0.12, name: 'rear' }]
    : [{ x: xLE, hs: span / 2, servo: -1, z: zw, name: 'main' }];
  wings.forEach((wg, wi) => {
    for (const side of [-1, 1]) {
      const rootLE = [wg.x, side * 0.08, wg.z];
      const tipLE = [wg.x - sweepX * (wg.hs / (span / 2)), side * wg.hs, wg.z - (w.dihedral || 0) * wg.hs];
      const id = `wing-${wg.name}-${side < 0 ? 'L' : 'R'}`;
      const pivot = [wg.x - 0.06, side * 0.08, wg.z];
      add({ id, type: 'panel', rootLE, tipLE, rootChord: cr, tipChord: ct, thickness: 0.12, normal: [0, 0, 1], surface: wi * 2 + (side > 0 ? 1 : 0),
        color: COLORS.wing, servo: wg.servo, pivot, hinge: [0, 1, 0] });
      // control surface on outer 45 %
      const sIdx = tandem ? wi * 2 + (side > 0 ? 1 : 0) : (side < 0 ? 0 : 1);
      const e0 = 0.5, e1 = 0.95;
      const chordAt = (e) => cr + (ct - cr) * e;
      const leAt = (e) => [lerp(rootLE[0], tipLE[0], e), lerp(rootLE[1], tipLE[1], e), lerp(rootLE[2], tipLE[2], e)];
      const h0 = leAt(e0), h1 = leAt(e1);
      h0[0] -= 0.75 * chordAt(e0); h1[0] -= 0.75 * chordAt(e1);
      add({ id: `${id}-flap`, parent: tandem ? id : null, type: 'flap', hingeRoot: h0, hingeTip: h1, rootChord: 0.25 * chordAt(e0), tipChord: 0.25 * chordAt(e1),
        normal: [0, 0, 1], servo: sIdx, color: COLORS.flap });
    }
  });
  const hasBooms = ['tilt-2p2', 'quadplane', 'tilt-quad', 'tilt-tri'].includes(p.config);
  if (hasBooms) {
    const by = b.y ?? 0.55;
    const xTail = p.config === 'tilt-tri' ? -0.6 : (b.xRear ?? -1.05);
    const xStart = (b.xFront ?? 0.6) + 0.06;
    if (p.config !== 'tilt-tri') {
      for (const s of [-1, 1]) add({ id: `boom-${s < 0 ? 'L' : 'R'}`, type: 'boom', start: [xStart, s * by, -0.04], end: [xTail - 0.12, s * by, -0.04], radius: 0.014, color: COLORS.boom });
    } else {
      for (const s of [-1, 1]) add({ id: `boom-${s < 0 ? 'L' : 'R'}`, type: 'boom', start: [xStart, s * by, -0.04], end: [-0.05, s * by, -0.04], radius: 0.014, color: COLORS.boom });
      add({ id: 'tailboom', type: 'boom', start: [-0.4, 0, -0.02], end: [-0.95, 0, -0.05], radius: 0.014, color: COLORS.boom });
    }
    const tailC = 0.22;
    if (p.tail?.type === 'V' || p.config === 'tilt-tri') {
      for (const s of [-1, 1]) add({ id: `vtail-${s < 0 ? 'L' : 'R'}`, type: 'panel', rootLE: [-0.82, 0, -0.06], tipLE: [-0.92, s * 0.32, -0.3], rootChord: tailC, tipChord: 0.13,
        thickness: 0.09, normal: [0, s * 0.64, 0.77], surface: -1, color: COLORS.tail });
    } else {
      const hs = (p.tail?.area ?? 0.11) / tailC / 2;
      add({ id: 'htail', type: 'panel', rootLE: [xTail - 0.04, -Math.max(hs, by), -0.06], tipLE: [xTail - 0.04, Math.max(hs, by), -0.06], rootChord: tailC * 0.75, tipChord: tailC * 0.75,
        thickness: 0.09, normal: [0, 0, 1], surface: 2, color: COLORS.tail });
      add({ id: 'elevator', type: 'flap', hingeRoot: [xTail - 0.04 - 0.7 * tailC * 0.75, -by, -0.06], hingeTip: [xTail - 0.04 - 0.7 * tailC * 0.75, by, -0.06], rootChord: 0.3 * tailC * 0.75, tipChord: 0.3 * tailC * 0.75,
        normal: [0, 0, 1], servo: 2, color: COLORS.flap });
      for (const s of [-1, 1]) add({ id: `fin-${s < 0 ? 'L' : 'R'}`, type: 'panel', rootLE: [xTail + 0.02, s * by, -0.05], tipLE: [xTail - 0.08, s * by, -0.28], rootChord: 0.2, tipChord: 0.12,
        thickness: 0.09, normal: [0, 1, 0], surface: 3, color: COLORS.tail });
    }
  } else if (p.config === 'osprey') {
    add({ id: 'tailboom', type: 'boom', start: [-0.3, 0, -0.03], end: [-1.0, 0, -0.06], radius: 0.02, color: COLORS.boom });
    add({ id: 'htail', type: 'panel', rootLE: [-0.88, -0.32, -0.07], tipLE: [-0.88, 0.32, -0.07], rootChord: 0.18, tipChord: 0.18, thickness: 0.09, normal: [0, 0, 1], surface: 2, color: COLORS.tail });
    add({ id: 'fin', type: 'panel', rootLE: [-0.86, 0, -0.07], tipLE: [-0.95, 0, -0.32], rootChord: 0.2, tipChord: 0.13, thickness: 0.09, normal: [0, 1, 0], surface: 3, color: COLORS.tail });
  } else {
    // flying wing / tandem: wingtip or tail fins
    const tipX = tandem ? -0.6 : xLE - sweepX;
    const tipY = tandem ? 0.95 : span / 2;
    for (const s of [-1, 1]) add({ id: `fin-${s < 0 ? 'L' : 'R'}`, type: 'panel', rootLE: [tipX, s * tipY, tandem ? -0.12 : zw], tipLE: [tipX - 0.08, s * tipY, (tandem ? -0.12 : zw) - 0.2], rootChord: 0.2, tipChord: 0.12,
      thickness: 0.09, normal: [0, 1, 0], surface: -1, color: COLORS.tail });
  }
  rotors.forEach((r, i) => {
    const sv = r.tiltServo;
    const nacLen = 0.12;
    add({ id: `nacelle-${i}`, type: 'nacelle', center: [r.hub[0] - r.axis[0] * 0.06, r.hub[1] - r.axis[1] * 0.06, r.hub[2] - r.axis[2] * 0.06], axis: r.axis, length: nacLen, radius: 0.025,
      servo: sv, pivot: r.pivot, hinge: r.hinge, color: COLORS.nacelle });
    add({ id: `prop-${i}`, type: 'prop', rotor: i, hub: r.hub, axis: r.axis, radius: r.R, blades: r.blades, servo: sv, pivot: r.pivot, hinge: r.hinge, color: COLORS.prop });
  });
  const gz = 0.2;
  add({ id: 'gear', type: 'gear', points: [[0.3, -0.22, gz], [0.3, 0.22, gz], [-0.3, -0.22, gz], [-0.3, 0.22, gz]],
    attach: [[0.2, -0.06, 0.06], [0.2, 0.06, 0.06], [-0.2, -0.06, 0.06], [-0.2, 0.06, 0.06]], color: COLORS.gear });
  add({ id: 'battery', type: 'box', center: [0.12, 0, 0.02], size: [0.22, 0.12, 0.08], label: 'Battery', color: COLORS.battery });
  add({ id: 'payload', type: 'box', center: [-0.08, 0, 0.03], size: [0.3, 0.2, 0.1], label: 'Payload bay', color: COLORS.payload });
  add({ id: 'avionics', type: 'box', center: [0.32, 0, 0.0], size: [0.14, 0.09, 0.06], label: 'Avionics', color: COLORS.avionics });
  return { parts };
}

/** Build a mock VehicleModel from (mock or real) preset params. Deterministic. */
export function mockBuildVehicle(params = MOCK_PRESETS[0]) {
  const real = isRealParams(params);
  const p = real ? adaptRealParams(params) : JSON.parse(JSON.stringify(params));
  // fill gaps when given real params of a different shape
  const base = mockGetPreset(MOCK_PRESETS.some((x) => x.id === p.id) ? p.id : 'tilt-2p2');
  for (const k of ['mass', 'wing', 'tail', 'fuselage', 'booms', 'rotors', 'motor', 'battery', 'transition', 'control']) {
    p[k] = { ...base[k], ...(p[k] && typeof p[k] === 'object' ? p[k] : {}) };
  }
  p.config = p.config || base.config;
  p.vtolType = p.vtolType || base.vtolType;
  const m = p.mass;
  const mass = ['payload', 'battery', 'avionics', 'structure', 'propulsion', 'tilt', 'gear', 'wiring', 'misc']
    .reduce((s, k) => s + (Number(m[k]) || 0), 0);
  const w = p.wing;
  const S = w.area || w.span * (w.rootChord + w.tipChord) / 2 * (p.config === 'tiltwing-tandem' ? 1.6 : 1);
  const c = macOf(w.rootChord, w.tipChord);
  const AR = w.span * w.span / S * (p.config === 'tiltwing-tandem' ? 1.6 : 1);
  const { rotors, servos } = layoutFor(p);
  const W = mass * G0;
  const hoverRotors = rotors.filter((r) => r.role !== 'cruise');
  const A = hoverRotors.reduce((s, r) => s + Math.PI * r.R * r.R, 0);
  const rho = 1.225;
  const CT0 = p.rotors.CT0 ?? 0.105;
  // static max thrust per rotor from motor no-load speed at 85 % of pack voltage: n = Kv·V·0.85/60
  const V = p.battery.S * 3.7;
  const Tmax = hoverRotors.reduce((s, r) => {
    const n = (p.motor.Kv * V * (p.rotors.speedFrac ?? 0.72)) / 60;
    return s + CT0 * rho * n * n * r.D ** 4;
  }, 0);
  const cgPct = 0.25 - ((m.battery - 1.85) * 0.02 + (m.payload - 1.5) * 0.005) / c;
  // horizontal-tail volume V_h = S_h l_h / (S c); SM ≈ 0.08 + 0.3 (V_h − 0.45) − Δx_cg/c (crude, mock only);
  // tailless layouts (flying wing, tandem) get a fixed design value of 7 % MAC
  const tailVol = (p.tail?.area || 0) * (p.tail?.arm || 0) / (S * c);
  const SM = tailVol > 0.05 ? clamp(0.08 + 0.3 * (tailVol - 0.45) - (cgPct - 0.25), -0.2, 0.4) : 0.07 - (cgPct - 0.25);
  const halfSpanPiece = w.span / (w.panels || 2);
  const transportOk = halfSpanPiece <= Math.hypot(1.065, 0.945) - 0.05 && (p.fuselage.length ?? 1) <= 1.4;
  const model = {
    id: p.id, name: p.name, config: p.config, vtolType: p.vtolType, params: p, sourceParams: real ? params : undefined,
    mass, cgDatum: [-0.03, 0, 0.02], inertia: [[0.9, 0, 0], [0, 1.1, 0], [0, 0, 1.9]],
    ref: { S, b: w.span, c, AR },
    surfaces: [{ name: 'wing L' }, { name: 'wing R' }, { name: 'htail' }, { name: 'fin' }],
    bodies: [], rotors, servos, contacts: [],
    battery: { ...p.battery }, avionicsPowerW: p.avionicsPowerW ?? 30,
    components: Object.entries(m).map(([name, mm]) => ({ name, group: name, mass: mm })),
    geometry: geometryFor(p, rotors, servos),
    transition: { ...p.transition, tiltSchedule: [[0, 0], [p.transition.vBlend * 0.5, 0.35], [p.transition.vBlend, 0.6], [p.transition.vTrans, 1]] },
    control: { ...p.control },
    derived: {
      wingLoading: W / S, diskLoading: W / A, staticMarginEst: SM, cgPercentMAC: cgPct * 100, TW: Tmax / W,
      CD0: 0.026 + (p.config === 'quadplane' ? 0.014 : p.config === 'tilt-2p2' ? 0.008 : 0.004),
      span: w.span, length: Math.max(p.fuselage.length, (p.booms?.xFront ?? 0) - (p.booms?.xRear ?? 0) + 0.3),
      emptyMass: mass - m.payload - m.battery, batteryWh: p.battery.S * p.battery.P * p.battery.cellAh * 3.6,
      vStall: Math.sqrt(2 * W / (rho * S * 1.25)),
      transport: { ok: transportOk, pieces: (w.panels || 2) + 3, largest: `wing piece ${(halfSpanPiece * 1000).toFixed(0)} mm`, note: transportOk ? 'All parts fit 995×515 opening & 1065×945 floor' : 'Wing piece too long for trunk floor diagonal' },
    },
    mock: true,
  };
  return model;
}
export const mockModel = mockBuildVehicle;

// ------------------------------------------------------------------------------------------
// Battery helpers (Li-ion / LiPo OCV per cell vs SoC, 11 points 0..100 %)

const OCV = {
  liion: [2.9, 3.3, 3.45, 3.53, 3.6, 3.66, 3.73, 3.82, 3.92, 4.04, 4.18],
  lipo: [3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.79, 3.84, 3.92, 4.03, 4.18],
};
export function mockOCV(soc, chem = 'liion') {
  const t = OCV[chem] || OCV.liion;
  const x = clamp(soc, 0, 1) * 10;
  const i = Math.min(9, Math.floor(x));
  return lerp(t[i], t[i + 1], x - i);
}

// ------------------------------------------------------------------------------------------
// Mock simulator — same surface as the real src/sim/simulator.js (SPEC §5 + what the integration
// code actually exposes): start(), reset(), step(dtSim), snapshot(), log, events, state,
// setManual(sticks | null), command(name, arg), setEnvironment(env), setMission(type, opts),
// summary() (non-mutating here), finished / crashed / crashReason.
// TelemetryFrame units follow the real Simulator._frame(): euler/omega/alpha/beta/servos/tiltDeg in
// DEGREES (deg/s), vz positive UP, everything else SI. Phases: ground, takeoff, hover, front, cruise,
// back, land, landed (controller modes ground/spinup/takeoff/hover/front/fw/back/land/landed).

const MOCK_PHASE_OF_MODE = { ground: 'ground', spinup: 'takeoff', takeoff: 'takeoff', hover: 'hover', front: 'front', fw: 'cruise', back: 'back', land: 'land', landed: 'landed' };

/** Mission items (same item vocabulary as src/sim/mission.js buildMission). */
export function mockMission(type = 'transition-test', o = {}) {
  const alt = o.takeoffAlt ?? 30, V = o.cruiseSpeed ?? 18, T = o.cruiseTime ?? 40, heading = o.heading ?? 0;
  switch (type) {
    case 'manual': return [];
    case 'hover-gust':
      return [{ type: 'takeoff', alt: o.takeoffAlt ?? 20 }, { type: 'hover', duration: o.hoverTime ?? 60, gustTest: true }, { type: 'land' }];
    case 'endurance-sample':
      return [{ type: 'takeoff', alt }, { type: 'front-transition', heading }, { type: 'cruise', speed: V, duration: o.cruiseTime ?? 600, heading }, { type: 'back-transition' }, { type: 'land' }];
    case 'circuit':
      return [{ type: 'takeoff', alt }, { type: 'hover', duration: 3 }, { type: 'front-transition', heading }, { type: 'cruise', speed: V, duration: T / 2, heading },
        { type: 'loiter', speed: V, radius: o.loiterRadius ?? 80, duration: o.loiterTime ?? 60 }, { type: 'cruise', speed: V, returnHome: true },
        { type: 'back-transition' }, { type: 'goto', pos: [0, 0] }, { type: 'land' }];
    case 'transition-test':
    default:
      return [{ type: 'takeoff', alt }, { type: 'hover', duration: o.hoverTime ?? 4 }, { type: 'front-transition', heading }, { type: 'cruise', speed: V, duration: T, heading },
        { type: 'back-transition' }, { type: 'hover', duration: 4 }, { type: 'land' }];
  }
}

/**
 * createMockSimulator(model, { env: { tempC, elevation, wind: { meanSpeed, meanDirDeg, turbulence, gusts } },
 *                              missionType, missionOpts, mission?, seed })
 * `mission` (SPEC §5 spelling) may be a type string, an item array or { type, ...missionOpts }.
 */
export function createMockSimulator(model, opts = {}) {
  let missionType = opts.missionType ?? (typeof opts.mission === 'string' ? opts.mission : opts.mission?.type) ?? 'transition-test';
  let missionOpts = { ...(opts.mission && typeof opts.mission === 'object' && !Array.isArray(opts.mission) ? opts.mission : {}), ...(opts.missionOpts || {}) };
  let customItems = Array.isArray(opts.mission) ? opts.mission : null;
  let env = { tempC: 15, elevation: 0, ...(opts.env || {}), wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [], ...((opts.env || {}).wind || {}) } };

  const W = model.mass * G0, m = model.mass;
  const S = model.ref?.S ?? 0.65, AR = model.ref?.AR ?? 8.9, e = 0.8;
  const CD0 = model.derived?.CD0 ?? 0.032;
  const tr = model.transition || {};
  const vTrans = tr.vTrans ?? 14.5, vBlend = tr.vBlend ?? 11;
  const accelFront = tr.accelFront ?? 1.5, decelBack = tr.decelBack ?? 1.2;
  const rotors = model.rotors || [];
  const servos = model.servos || [];
  const tiltIdx = servos.map((s, i) => (s.kind === 'tilt' ? i : -1)).filter((i) => i >= 0);
  const hasTransitionTilt = servos.some((s) => s.kind === 'tilt' && (s.hoverAngle ?? 0) !== (s.cruiseAngle ?? s.hoverAngle ?? 0));
  const isTailsitter = model.vtolType === 'tailsitter';
  // Resting height: the kinematics below integrate the height of the lowest gear point (0 on the ground);
  // published pos/alt refer to the CG like the real simulator (physics.restingZ):
  // z_rest = −max_i (R(q₀) p_i)_z over the gear contact points p_i (body FRD, metres).
  const zRest = (() => {
    const gear = (model.geometry?.parts || []).find((g) => g.type === 'gear' && Array.isArray(g.points));
    const pts = gear ? gear.points : (model.contacts || []).map((c) => c.pos || c.p).filter(Array.isArray);
    if (!pts.length) return -0.2;
    const q0 = qFromEuler(0, isTailsitter ? Math.PI / 2 : 0, 0);
    return -Math.max(...pts.map((p) => qRotate(q0, p)[2]));
  })();
  const bat = model.battery || { S: 6, P: 4, cellAh: 4.5, cellR0: 0.015, chemistry: 'liion' };
  const capAh = bat.P * bat.cellAh;
  const Rpack = (bat.S * (bat.cellR0 ?? 0.015)) / bat.P;
  const Pav = model.avionicsPowerW ?? 30;
  const etaME = 0.85 * 0.95;
  const FM = model.params?.rotors?.FM ?? 0.64;
  const liftIdx = rotors.map((r, i) => (r.role !== 'cruise' ? i : -1)).filter((i) => i >= 0);
  const cruiseIdx = rotors.map((r, i) => (r.role === 'cruise' ? i : -1)).filter((i) => i >= 0);
  const nTilt = Math.max(1, rotors.filter((r) => r.role === 'tilt').length);
  const DT = 0.01; // internal kinematic step (100 Hz)

  let rho = 1.225, meanWind = 0, windFrom = 0, gusts = [], turb = 0;
  function buildEnv() {
    rho = atmosphereFromSurfaceTemp(env.tempC ?? 15, env.elevation ?? 0, 0).rho;
    const w = env.wind || {};
    meanWind = w.meanSpeed ?? 0;
    windFrom = (w.meanDirDeg ?? 0) * DEG;
    gusts = w.gusts || [];
    const lv = { none: 0, light: 0.4, moderate: 0.9, severe: 1.6 };
    turb = typeof w.turbulence === 'number' ? w.turbulence * 0.5 : (lv[w.turbulence] ?? (meanWind > 0 ? 0.25 + 0.06 * meanWind : 0));
  }

  const sim = { model, mock: true, log: [], events: [], phases: [], state: null, finished: false, crashed: false, crashReason: null, missionStarted: false, manual: null };
  let s = null;           // kinematic state
  let items = [], itemIdx = 0;
  let acc = 0, logAcc = 0;

  function windAt(t, alt) {
    const shear = Math.pow(Math.max(alt, 0.5) / 6, 1 / 7);
    let wN = -meanWind * shear * Math.cos(windFrom), wE = -meanWind * shear * Math.sin(windFrom), wD = 0;
    for (const g of gusts) {
      const tau = t - g.tStart;
      if (!(tau >= 0 && tau <= g.duration)) continue;
      const v = (g.amplitude / 2) * (1 - Math.cos((2 * Math.PI * tau) / g.duration));
      if (g.vertical) wD -= v;
      else { const d = (g.dirDeg ?? env.wind?.meanDirDeg ?? 0) * DEG; wN -= v * Math.cos(d); wE -= v * Math.sin(d); }
    }
    // deterministic pseudo-turbulence: incommensurate sines (stand-in for the Dryden model)
    wN += turb * (0.6 * Math.sin(0.73 * t) + 0.4 * Math.sin(1.91 * t + 1.3));
    wE += turb * (0.6 * Math.sin(0.57 * t + 0.4) + 0.4 * Math.sin(2.3 * t + 2.1));
    wD += turb * 0.3 * Math.sin(1.37 * t + 0.7);
    return [wN, wE, wD];
  }
  const meanWindNE = () => [-meanWind * Math.cos(windFrom), -meanWind * Math.sin(windFrom)];

  function ev(type, extra = {}) { sim.events.push({ t: s.t, type, ...extra }); }
  function setMode(mode) {
    if (s.mode === mode) return;
    ev('mode', { from: s.mode, to: mode });
    s.mode = mode; s.tMode = 0;
  }

  sim.setEnvironment = (e2) => { env = { ...env, ...e2, wind: { ...env.wind, ...((e2 && e2.wind) || {}) } }; buildEnv(); };
  sim.setMission = (type, o = {}) => { missionType = type; missionOpts = o; customItems = null; items = mockMission(type, o).map((x) => ({ ...x })); itemIdx = 0; sim.missionStarted = false; };

  sim.reset = function reset() {
    buildEnv();
    s = {
      t: 0, pos: [0, 0, 0], vel: [0, 0, 0], psi: missionOpts.heading ?? 0, phi: 0, theta: isTailsitter ? Math.PI / 2 : 0,
      chi: 0, mode: 'ground', tMode: 0, usedWh: 0, usedAh: 0, V: 0, alpha: 0, beta: 0, nz: 1, omega: [0, 0, 0], prevEuler: null,
      rotorW: new Float64Array(rotors.length), servo: new Float64Array(servos.length), wingLift: 0, rotorLift: 0, Pbus: Pav, Ibatt: 0,
      Vbatt: bat.S * mockOCV(1, bat.chemistry), soc: 1, sat: 0, wind: [0, 0, 0], airspeed: 0, posSp: [0, 0, 0], hSp: 0, Vsp: 0, turnRate: 0,
      loiter: null, collective: 0, touchdown: null, maxNz: 1, minNz: 1, touchdownVz: null, gust: null, dist: [0, 0, 0, 0],
      rotorOut: rotors.map(() => ({ rpm: 0, thrust: 0, power: 0, current: 0, duty: 0 })),
    };
    for (let i = 0; i < servos.length; i++) s.servo[i] = servos[i].init ?? 0;
    sim.log = []; sim.events = []; sim.phases = [];
    sim.finished = false; sim.crashed = false; sim.crashReason = null;
    acc = 0; logAcc = 0;
    sim.setMission(missionType, missionOpts);
    if (customItems) { items = customItems.map((x) => ({ ...x })); }
    if (sim.manual) sim.missionStarted = false;
    publish();
    sim.log.push(sim.snapshot());
  };

  sim.start = () => { sim.missionStarted = true; };
  sim.setManual = (sticks) => { sim.manual = sticks || null; };

  function startFront(heading) { s.psi = heading ?? s.psi; setMode('front'); ev('front-transition-start'); s.frontAlt0 = -s.pos[2]; s.hSp = -s.pos[2]; }
  function startBack() { setMode('back'); ev('back-transition-start', { V: s.V }); }

  sim.command = function command(name, arg = {}) {
    switch (name) {
      case 'start': sim.start(); break;
      case 'takeoff': if (s.mode === 'ground' || s.mode === 'landed') { s.takeoffAlt = arg.alt ?? 30; s.posSp = [s.pos[0], s.pos[1], -s.takeoffAlt]; setMode('spinup'); } break;
      case 'transition':
        if (s.mode === 'hover') startFront(s.psi);
        else if (s.mode === 'fw' || s.mode === 'front') startBack();
        break;
      case 'front': if (s.mode === 'hover' || s.mode === 'takeoff') startFront(arg.heading); break;
      case 'back': if (s.mode === 'fw' || s.mode === 'front') startBack(); break;
      case 'hover': if (s.mode === 'fw' || s.mode === 'front') startBack(); else if (s.mode !== 'back') { s.posSp = [s.pos[0], s.pos[1], s.pos[2]]; setMode('hover'); } break;
      case 'land': if (s.mode === 'hover' || s.mode === 'takeoff') { s.posSp = [s.pos[0], s.pos[1], s.pos[2]]; setMode('land'); s.touchdown = null; } else if (s.mode === 'fw') startBack(); break;
      case 'fw': Object.assign(s, { Vsp: arg.speed ?? s.Vsp, hSp: arg.hSp ?? s.hSp }); break;
      default: ev('unknown-command', { text: `Unknown command '${name}'` });
    }
  };

  // -------------------------------------------------------------------- mission sequencing
  function missionTick() {
    if (!sim.missionStarted || itemIdx >= items.length || sim.manual) return;
    const it = items[itemIdx];
    if (!it._issued) {
      it._issued = true; it._t0 = s.t;
      switch (it.type) {
        case 'takeoff': sim.command('takeoff', { alt: it.alt }); break;
        case 'hover': sim.command('hover'); it._hoverPos = [...s.pos]; break;
        case 'front-transition': startFront(it.heading ?? s.psi); break;
        case 'cruise':
          s.Vsp = it.speed ?? 18; s.loiter = null; s.homing = !!it.returnHome; it._start = [...s.pos];
          if (it.heading != null && !it.returnHome) s.psiSp = it.heading; else s.psiSp = null;
          break;
        case 'loiter': {
          const r = it.radius ?? 80;
          s.Vsp = it.speed ?? 18; s.loiter = { r }; s.homing = false; s.psiSp = null;
          break;
        }
        case 'back-transition': startBack(); break;
        case 'goto': s.posSp = [it.pos[0], it.pos[1], s.posSp[2]]; break;
        case 'land': sim.command('land'); break;
        default: break;
      }
    }
    const el = s.t - it._t0;
    let done = false;
    switch (it.type) {
      case 'takeoff': done = s.mode === 'hover' && el > 0.5; break;
      case 'hover':
        if (it.gustTest) gustTick(it);
        done = s.mode === 'hover' && el >= it.duration; break;
      case 'front-transition': done = s.mode === 'fw'; break;
      case 'cruise':
        if (it.returnHome) done = Math.hypot(s.pos[0], s.pos[1]) < Math.max(60, 4 * (it.speed || 18));
        else done = el >= (it.duration ?? 30);
        if (s.mode !== 'fw') done = true;
        break;
      case 'loiter': done = el >= (it.duration ?? 60) || s.mode !== 'fw'; break;
      case 'back-transition': done = s.mode === 'hover'; break;
      case 'goto': done = (Math.hypot(s.pos[0] - it.pos[0], s.pos[1] - it.pos[1]) < 1.5 && Math.hypot(s.vel[0], s.vel[1]) < 0.6) || el > 60; break;
      case 'land': done = s.mode === 'landed' && s.tMode > 1.5; break;
      default: done = true;
    }
    if (done) {
      ev('mission-item-done', { item: it.type });
      itemIdx++;
      if (itemIdx >= items.length) { sim.finished = true; ev('mission-complete'); }
    }
  }

  function gustTick(it) {
    const h = it._hoverPos;
    if (!s.gust) s.gust = { n: 0, sumSq: 0, max: 0, altMax: 0, sumSqAlt: 0 };
    const g = s.gust;
    const err = Math.hypot(s.pos[0] - h[0], s.pos[1] - h[1]);
    const ea = Math.abs(s.pos[2] - h[2]);
    g.n++; g.sumSq += err * err; g.max = Math.max(g.max, err); g.altMax = Math.max(g.altMax, ea); g.sumSqAlt += ea * ea;
  }

  // -------------------------------------------------------------------- kinematics
  function stepOnce(dt) {
    missionTick();
    const alt = -s.pos[2];
    const st = sim.manual;
    s.tMode += dt;
    const hoverLike = ['ground', 'spinup', 'takeoff', 'hover', 'land', 'landed'].includes(s.mode);
    const w = windAt(s.t, alt);
    let vzUpSp = 0; // commanded climb rate (up +)
    let vSpNE = null; // hover horizontal velocity setpoint
    s.turnRate = 0;

    switch (s.mode) {
      case 'ground': s.collective = 0; break;
      case 'spinup': if (s.tMode >= 1.0) setMode('takeoff'); break;
      case 'takeoff': {
        const err = (s.takeoffAlt ?? 30) - alt;
        vzUpSp = clamp(0.7 * err + 0.2, 0.3, 2.0);
        if (err < 0.6 && Math.abs(s.vel[2]) < 0.6) { ev('takeoff-complete'); s.posSp = [s.pos[0], s.pos[1], -(s.takeoffAlt ?? 30)]; setMode('hover'); }
        vSpNE = [0.9 * (s.posSp[0] - s.pos[0]), 0.9 * (s.posSp[1] - s.pos[1])];
        break;
      }
      case 'hover':
      case 'land': {
        if (st) {
          const vf = (st.pitch || 0) * 6, vr = (st.roll || 0) * 6;
          vSpNE = [vf * Math.cos(s.psi) - vr * Math.sin(s.psi), vf * Math.sin(s.psi) + vr * Math.cos(s.psi)];
          vzUpSp = (st.throttle || 0) * 2.5;
          s.psi = wrapPi(s.psi + (st.yaw || 0) * 60 * DEG * dt);
          s.posSp = [s.pos[0], s.pos[1], s.pos[2]];
        } else {
          vSpNE = [clamp(0.9 * (s.posSp[0] - s.pos[0]), -6, 6), clamp(0.9 * (s.posSp[1] - s.pos[1]), -6, 6)];
          vzUpSp = clamp(1.0 * (-s.posSp[2] - alt), -1.5, 2.5);
        }
        if (s.mode === 'land') {
          vzUpSp = -(alt > 4 ? 1.0 : 0.6);
          if (alt <= 0.003 && !s.touchdown) { s.touchdown = { t: s.t }; s.touchdownVz = s.vel[2]; ev('touchdown', { vz: s.vel[2] }); }
          if (s.touchdown && s.t - s.touchdown.t > 0.4) setMode('landed');
        }
        break;
      }
      case 'landed': break;
      case 'front': {
        if (st) s.psi = wrapPi(s.psi + (st.yaw || 0) * 20 * DEG * dt);
        s.Vsp = Math.max(s.Vsp || 0, vTrans + 2);
        vzUpSp = clamp(0.6 * ((s.hSp ?? alt) - alt), -2, 2);
        if (s.V >= vTrans && s.chi >= 0.999) { ev('fw-mode', { V: s.V, altLoss: (s.frontAlt0 ?? alt) - alt }); s.hSp = s.hSp ?? alt; if (!s.Vsp || s.Vsp < vTrans) s.Vsp = (missionOpts.cruiseSpeed ?? 18); setMode('fw'); }
        break;
      }
      case 'fw': {
        if (st) {
          s.Vsp = clamp((s.Vsp || 18) + (st.pitch || 0) * 2 * dt, vTrans, 28);
          s.hSp = (s.hSp ?? alt) + (st.throttle || 0) * 3 * dt;
          s.turnRate = (G0 * Math.tan((st.roll || 0) * 30 * DEG)) / Math.max(s.V, 8);
        } else if (s.loiter) {
          s.turnRate = Math.max(s.V, 8) / s.loiter.r;
        } else {
          let psiSp = s.psiSp;
          if (s.homing) psiSp = Math.atan2(-s.pos[1], -s.pos[0]);
          if (psiSp != null) {
            const err = wrapPi(psiSp - s.psi);
            const rMax = (G0 * Math.tan(30 * DEG)) / Math.max(s.V, 8);
            s.turnRate = clamp(0.5 * err, -rMax, rMax);
          }
        }
        vzUpSp = clamp(0.5 * ((s.hSp ?? alt) - alt), -3, 3);
        break;
      }
      case 'back': {
        s.Vsp = 0;
        vzUpSp = clamp(0.6 * ((s.hSp ?? alt) - alt), -2, 2);
        const gs = Math.hypot(s.vel[0], s.vel[1]);
        if (s.V < 1.0 && s.chi < 0.02) { ev('hover-mode', { gs }); s.posSp = [s.pos[0], s.pos[1], s.pos[2]]; setMode('hover'); }
        break;
      }
      default: break;
    }

    // speed / heading dynamics
    const Vprev = s.V;
    if (s.mode === 'front') s.V = Math.min(s.Vsp, s.V + accelFront * dt);
    else if (s.mode === 'back') s.V = Math.max(0, s.V - decelBack * dt);
    else if (s.mode === 'fw') s.V += clamp(s.Vsp - s.V, -1.5 * dt, 1.5 * dt);
    else s.V = Math.max(0, s.V - 3 * dt);
    const ax = (s.V - Vprev) / dt;
    s.psi = wrapPi(s.psi + s.turnRate * dt);

    // vertical first-order response (τ 0.7 s), NED vel[2] positive down
    const vzPrev = s.vel[2];
    s.vel[2] += ((-vzUpSp - s.vel[2]) / 0.7) * dt;
    const azUp = -(s.vel[2] - vzPrev) / dt; // commanded vertical acceleration (before ground clamp)
    const onGround = alt <= 0.0005;
    if (onGround && s.vel[2] > 0) s.vel[2] = 0;
    if (s.mode === 'ground' || s.mode === 'landed' || s.mode === 'spinup') s.vel[2] = 0;

    // horizontal
    if (hoverLike && vSpNE && !(s.mode === 'ground' || s.mode === 'landed' || s.mode === 'spinup')) {
      // velocity loop τ = 0.8 s plus a wind-gust disturbance acceleration k·(w − w_mean) acting on the
      // position-hold loop (approximates drag of the gust on the airframe before the loop reacts)
      const wm = meanWindNE();
      for (let k = 0; k < 2; k++) {
        const a = clamp((vSpNE[k] - s.vel[k]) / 0.8, -3.5, 3.5) + 0.06 * (w[k] - wm[k]);
        s.vel[k] += a * dt;
      }
      s.V = Math.hypot(s.vel[0], s.vel[1]);
    } else if (!hoverLike) {
      s.vel[0] = s.V * Math.cos(s.psi);
      s.vel[1] = s.V * Math.sin(s.psi);
    } else {
      s.vel[0] = 0; s.vel[1] = 0;
    }
    s.pos[0] += s.vel[0] * dt; s.pos[1] += s.vel[1] * dt; s.pos[2] += s.vel[2] * dt;
    if (s.pos[2] > 0) s.pos[2] = 0;
    s.t += dt;

    // air data
    const air = [s.vel[0] - w[0], s.vel[1] - w[1], s.vel[2] - w[2]];
    const Vair = Math.hypot(air[0], air[1], air[2]);
    const Vh = Math.hypot(air[0], air[1]);

    // transition fraction χ (tilt): schedule vs airspeed, rate-limited
    let chiT = 0;
    if (s.mode === 'front') chiT = Vh >= vTrans * 0.98 ? 1 : clamp(0.35 + 0.5 * smoothstep(vBlend * 0.5, vTrans, Vh), 0, 0.9);
    else if (s.mode === 'fw') chiT = 1;
    else if (s.mode === 'back') chiT = clamp(smoothstep(2, vTrans, Vh), 0, 1);
    if (st && s.mode === 'fw') chiT = 1;
    const chiRate = isTailsitter ? 0.55 : (tr.tiltRate ?? 0.5);
    s.chi += clamp(chiT - s.chi, -chiRate * dt, chiRate * dt);
    if (!hasTransitionTilt && !isTailsitter) s.chi = clamp(smoothstep(vBlend * 0.6, vTrans, Vh), 0, 1) * (s.mode === 'fw' || s.mode === 'front' || s.mode === 'back' ? 1 : 0);

    // lift share and load factor
    const phi = clamp(Math.atan((s.V * s.turnRate) / G0), -0.6, 0.6);
    const n = (s.mode === 'ground' || s.mode === 'landed' || s.mode === 'spinup') ? 1 : clamp(1 / Math.cos(phi) + azUp / G0, 0.3, 2.5);
    const q = 0.5 * rho * Vair * Vair;
    const share = isTailsitter ? s.chi : smoothstep(vBlend * 0.55, vTrans * 1.05, Vh);
    const wingLift = Math.min(W * n * share, q * S * 1.3);
    const rotorLift = Math.max(0, W * n - wingLift);
    const CL = q > 1 ? wingLift / (q * S) : 0;
    const alpha = q > 20 ? clamp((CL - 0.3) / 4.6, -0.1, 0.25) : 0;
    const D = 0.5 * rho * Vair * Vair * S * CD0 + (q > 5 ? (wingLift * wingLift) / (q * S * Math.PI * e * AR) : 0);
    const thrustX = Math.max(0, D + m * ax);

    // attitude
    const gamma = Math.atan2(-s.vel[2], Math.max(Vh, 1));
    const thetaFW = alpha + gamma;
    const axHover = hoverLike && vSpNE ? clamp((vSpNE[0] - s.vel[0]) * Math.cos(s.psi) + (vSpNE[1] - s.vel[1]) * Math.sin(s.psi), -3.5, 3.5) / 0.8 : ax;
    let theta;
    if (isTailsitter) theta = lerp(Math.PI / 2 - 0.02 * Vh, thetaFW, s.chi);
    else theta = lerp(-Math.atan2(m * axHover, W) * (hasTransitionTilt ? 0.3 : 1) + (tr.pitchFront || 0) * Math.min(1, s.V / 3), thetaFW, share);
    const grounded = s.mode === 'ground' || s.mode === 'landed' || s.mode === 'spinup';
    if (grounded) theta = isTailsitter ? Math.PI / 2 : 0;
    const prev = s.prevEuler || [s.phi, s.theta, s.psi];
    s.phi = grounded ? 0 : phi + (hoverLike ? 0.02 * (w[1] - meanWindNE()[1]) : 0);
    s.theta = theta;
    s.omega = [(s.phi - prev[0]) / dt, (s.theta - prev[1]) / dt, wrapPi(s.psi - prev[2]) / dt];
    s.prevEuler = [s.phi, s.theta, s.psi];
    s.alpha = alpha;
    s.beta = Vair > 2 ? clamp(Math.atan2(air[1] * Math.cos(s.psi) - air[0] * Math.sin(s.psi), Vair), -0.3, 0.3) : 0;
    s.nz = n;
    if (!grounded) { s.maxNz = Math.max(s.maxNz, n); s.minNz = Math.min(s.minNz, n); }
    s.wingLift = wingLift; s.rotorLift = rotorLift;

    // rotors: momentum theory with Glauert inflow (see header)
    const spin = s.mode === 'spinup' ? clamp(s.tMode, 0, 1) * 0.35 : s.mode === 'landed' ? clamp(1 - s.tMode / 1.2, 0, 1) : s.mode === 'ground' ? 0 : 1;
    let Pbus = Pav;
    const Vb = s.Vbatt;
    const nL = Math.max(1, liftIdx.length);
    const liftOff = s.mode === 'fw' && rotors.some((r) => r.fwMode === 'off');
    for (let i = 0; i < rotors.length; i++) {
      const r = rotors[i];
      const A = Math.PI * r.R * r.R;
      let T = 0, Vax = 0;
      if (r.role === 'cruise') { T = share > 0.05 || s.mode === 'front' || s.mode === 'back' ? thrustX : 0; Vax = Vh; }
      else if (r.role === 'lift') T = (liftOff ? 0 : rotorLift / nL) * (1 + 0.04 * Math.sin(3 * s.t + i));
      else {
        const nOn = liftOff ? nTilt : nL;
        const Tv = rotorLift / nOn, Th = cruiseIdx.length ? 0 : thrustX / nTilt;
        T = Math.hypot(Tv, Th) * (1 + 0.03 * Math.sin(2.7 * s.t + i));
        Vax = Vh * s.chi;
      }
      if (grounded) T = (W / Math.max(1, nL)) * spin * (s.mode === 'spinup' ? 1 : 0.3);
      const vh = Math.sqrt(Math.max(T, 0) / (2 * rho * A));
      let vi = vh;
      const Vip = r.role === 'cruise' ? 0 : Vh * (1 - s.chi);
      for (let k = 0; k < 4; k++) vi = (vh * vh) / Math.sqrt(Vip * Vip + (Vax + vi) ** 2 + 1e-9);
      const Pshaft = T > 0 ? 1.15 * T * vi + T * vh * (1 / FM - 1.15) * 0.6 + (T * Vax) / 0.82 : 0;
      const Pel = Pshaft / etaME;
      let rpm = T > 0 ? 60 * Math.sqrt(T / (0.105 * rho * r.D ** 4)) : 0;
      rpm += (Vax / (r.pitch || 0.2)) * 60 * 0.6 * (T > 0);
      const Kv = r.motor?.Kv ?? 300;
      s.rotorW[i] += ((rpm * Math.PI) / 30 - s.rotorW[i]) * Math.min(1, dt / 0.08);
      const o = s.rotorOut[i];
      o.rpm = (s.rotorW[i] * 30) / Math.PI;
      o.thrust = T; o.power = Pel; o.current = Pel / Math.max(Vb, 1); o.duty = clamp(o.rpm / (Kv * Vb), 0, 1);
      Pbus += Pel;
    }
    // battery: V = S·OCV(SoC) − I·R_pack, ∫P dt
    const I = Pbus / Math.max(Vb, 1);
    s.usedWh += (Pbus * dt) / 3600;
    s.usedAh += (I * dt) / 3600;
    s.soc = clamp(1 - s.usedAh / capAh, 0, 1);
    s.Vbatt = Math.max(0, bat.S * mockOCV(s.soc, bat.chemistry) - I * Rpack);
    s.Pbus = Pbus; s.Ibatt = I;
    // servos (rad internally)
    for (let k = 0; k < servos.length; k++) {
      const sv = servos[k];
      if (sv.kind === 'tilt') {
        if ((sv.hoverAngle ?? 0) === (sv.cruiseAngle ?? sv.hoverAngle ?? 0)) s.servo[k] = clamp(0.15 * Math.sin(0.9 * s.t) * (1 - s.chi) * (hoverLike ? 1 : 0), sv.min ?? -0.3, sv.max ?? 0.3);
        else s.servo[k] = lerp(sv.hoverAngle ?? 0, sv.cruiseAngle ?? Math.PI / 2, s.chi);
      } else {
        const nm = String(sv.name || '').toLowerCase();
        let d = 0;
        if (nm.includes('aileron') || nm.includes('flaperon') || nm.includes('elevon')) d = (/\bl\b|left| l$/.test(nm) ? 1 : -1) * 0.6 * s.phi * share;
        if (nm.includes('elev') || nm.includes('ruddervator')) d += -0.5 * (alpha - 0.05) * share + 0.04 * Math.sin(1.3 * s.t) * share;
        if (nm.includes('rudder')) d += 0.3 * s.beta;
        s.servo[k] = clamp(d, sv.min ?? -0.5, sv.max ?? 0.5);
      }
    }
    s.sat = s.mode === 'front' || s.mode === 'back' ? clamp(0.25 * Math.sin(Math.PI * clamp(Vh / vTrans, 0, 1)) ** 2, 0, 1) : 0;
    s.wind = w;
    s.airspeed = Vair;
  }

  function publish() {
    const q = qFromEuler(s.phi, s.theta, s.psi);
    sim.state = { t: s.t, pos: [s.pos[0], s.pos[1], s.pos[2] + zRest], vel: [...s.vel], q, omega: [...s.omega], rotorW: s.rotorW, servo: s.servo, usedAh: s.usedAh, usedJ: s.usedWh * 3600 };
  }

  sim.snapshot = function snapshot() {
    const q = sim.state?.q || qFromEuler(s.phi, s.theta, s.psi);
    return {
      t: s.t, mode: s.mode, phase: MOCK_PHASE_OF_MODE[s.mode] || s.mode, sub: '',
      pos: [s.pos[0], s.pos[1], s.pos[2] + zRest], vel: [...s.vel], q: [...q], euler: [s.phi * RAD, s.theta * RAD, s.psi * RAD], omega: s.omega.map((x) => x * RAD),
      airspeed: s.airspeed ?? 0, groundspeed: Math.hypot(s.vel[0], s.vel[1]), alt: -(s.pos[2] + zRest), vz: -s.vel[2],
      alpha: s.alpha * RAD, alphaWing: s.alpha * RAD, beta: s.beta * RAD, nz: s.nz,
      rotors: s.rotorOut.map((r) => ({ ...r })), servos: Array.from(s.servo, (x) => x * RAD),
      tiltDeg: tiltIdx.map((k) => s.servo[k] * RAD),
      Pbus: s.Pbus, Pavionics: Pav, Vbatt: s.Vbatt, Ibatt: s.Ibatt, soc: s.soc, usedWh: s.usedWh,
      wingLift: s.wingLift, rotorLift: s.rotorLift, wind: [...s.wind], saturation: s.sat, transition: s.chi, rho,
    };
  };

  /** Advance simulated time by dtSim seconds (fixed 10 ms kinematic steps, 50 Hz telemetry). */
  sim.step = function step(dtSim) {
    acc += Math.max(0, dtSim);
    let n = Math.floor(acc / DT + 1e-9);
    acc -= n * DT;
    while (n-- > 0) {
      stepOnce(DT);
      logAcc += DT;
      if (logAcc >= 0.02 - 1e-9) { logAcc -= 0.02; publish(); sim.log.push(sim.snapshot()); }
    }
    publish();
    return sim.snapshot();
  };

  /** Same shape as the real Simulator.summary(), but computed from the log without side effects. */
  sim.summary = function summary() {
    const { phases } = summarizeFrames(sim.log);
    const first = (n) => phases.find((p) => p.name === n) || null;
    const pick = (p) => p && { duration: p.duration, distance: p.distance, energyWh: p.energyWh, peakPowerW: p.peakPowerW, altLoss: p.altLoss, altGain: p.altGain };
    const avg = (n) => {
      const ps = phases.filter((p) => p.name === n);
      const d = ps.reduce((a, p) => a + p.duration, 0);
      return d > 0 ? ps.reduce((a, p) => a + p.avgPowerW * p.duration, 0) / d : null;
    };
    const g = s.gust;
    return {
      model: model.id, mock: true, crashed: false, crashReason: null, finished: sim.finished, simTime: s.t, totalWh: s.usedWh, phases,
      front: pick(first('front')), back: pick(first('back')), cruiseAvgPowerW: avg('cruise'), hoverAvgPowerW: avg('hover'),
      touchdownVz: s.touchdownVz, maxNz: s.maxNz, minNz: s.minNz,
      gustHold: g ? { rmsM: Math.sqrt(g.sumSq / g.n), maxM: g.max, altMaxM: g.altMax, altRmsM: Math.sqrt(g.sumSqAlt / g.n) } : null,
      events: sim.events.slice(),
    };
  };

  sim.reset();
  return sim;
}

/** Headless mock mission (same contract as simulator.runMission). */
export function mockRunMission(model, opts = {}) {
  const sim = createMockSimulator(model, opts);
  sim.start();
  const maxTime = opts.maxTime ?? 400;
  while (!sim.finished && !sim.crashed && sim.state.t < maxTime) sim.step(0.5);
  return { sim, log: sim.log, summary: sim.summary() };
}

// ------------------------------------------------------------------------------------------
// Mock analysis (SPEC §6 shapes)

export const MOCK_DEFAULT_WEIGHTS = { endurance: 0.30, hoverPower: 0.10, transitionEnergy: 0.10, gustHold: 0.15, complexity: 0.15, mass: 0.10, transport: 0.10 };

function rhoOf(env) {
  if (env && Number.isFinite(env.rho)) return env.rho;
  return atmosphereFromSurfaceTemp(env?.tempC ?? 15, env?.elevation ?? 0, 0).rho;
}

function mockAero(model) {
  const W = model.mass * G0;
  const S = model.ref.S, AR = model.ref.AR, e = 0.8;
  const CD0 = model.derived?.CD0 ?? 0.032;
  const hover = model.rotors.filter((r) => r.role !== 'cruise');
  const A = hover.reduce((s, r) => s + Math.PI * r.R * r.R, 0);
  const FM = model.params?.rotors?.FM ?? 0.64;
  const etaP = model.rotors.some((r) => r.role === 'cruise') ? 0.78 : 0.66;
  return { W, S, AR, e, CD0, A, FM, etaP, Pav: model.avionicsPowerW ?? 30, etaME: 0.85 * 0.95 };
}

export function mockPowerCurve(model, env = {}, { vMax = 26, step = 1 } = {}) {
  const rho = rhoOf(env);
  const a = mockAero(model);
  const vStall = Math.sqrt((2 * a.W) / (rho * a.S * 1.25));
  const vTrans = model.transition?.vTrans ?? 14.5;
  const kappa = 1.15;
  const vh = Math.sqrt(a.W / (2 * rho * a.A));
  const P0 = a.W * vh * (1 / a.FM - kappa);
  const points = [];
  for (let V = 0; V <= vMax + 1e-9; V += step) {
    const q = 0.5 * rho * V * V;
    let P, mode, tilt, alpha, feasible = true;
    const Dpar = q * a.S * a.CD0;
    const fwPossible = V >= vStall * 1.05;
    if (V < 3) mode = 'hover';
    else if (V < vTrans) mode = 'transition';
    else mode = 'fw';
    if (mode === 'fw') {
      const CL = a.W / (q * a.S);
      const D = Dpar + (a.W * a.W) / (q * a.S * Math.PI * a.e * a.AR);
      P = (D * V) / (a.etaP * a.etaME) + a.Pav;
      alpha = ((CL - 0.3) / 4.6) * RAD;
      tilt = 90;
      feasible = fwPossible && CL <= 1.25;
    } else {
      const Lw = Math.min(a.W, q * a.S * 0.55);
      const Tv = a.W - Lw;
      const T = Math.hypot(Tv, Dpar);
      const vht = Math.sqrt(T / (2 * rho * a.A));
      let vi = vht;
      for (let k = 0; k < 20; k++) vi = 0.5 * vi + 0.5 * (vht * vht) / Math.sqrt(V * V + vi * vi);
      P = (kappa * T * vi + P0 * (T / a.W) * (1 + 3 * (V / 60) ** 2) + Dpar * V) / a.etaME + a.Pav;
      tilt = mode === 'hover' ? 0 : 90 * smoothstep(0, vTrans, V) * 0.8;
      alpha = 4;
    }
    points.push({ V, Pbus: P, mode, tiltDeg: tilt, alphaDeg: alpha, thetaDeg: alpha, feasible });
  }
  const fw = points.filter((p) => p.mode === 'fw' && p.feasible);
  const be = fw.reduce((b, p) => (!b || p.Pbus < b.Pbus ? p : b), null);
  const br = fw.reduce((b, p) => (!b || p.Pbus / p.V < b.Pbus / b.V ? p : b), null);
  return { points, vBestEndurance: be?.V ?? NaN, vBestRange: br?.V ?? NaN, pHover: points[0].Pbus, pAtVbe: be?.Pbus ?? NaN, vStall };
}

export function mockEnduranceEstimate(model, env = {}, { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2 } = {}) {
  const pc = mockPowerCurve(model, env, { vMax: 30, step: 0.5 });
  const V = cruiseV ?? pc.vBestEndurance;
  const pt = pc.points.reduce((b, p) => (Math.abs(p.V - V) < Math.abs(b.V - V) ? p : b), pc.points[0]);
  const bat = model.battery;
  const nominalWh = bat.S * bat.P * bat.cellAh * 3.6;
  const usableWh = nominalWh * 0.88;
  const hoverWh = (pc.pHover * hoverTimeS) / 3600;
  const reserveWh = usableWh * reserveFrac;
  const cruiseWh = Math.max(0, usableWh - hoverWh - transitionEnergyWh - reserveWh);
  const cruiseMinutes = (cruiseWh / pt.Pbus) * 60;
  return { cruiseMinutes, totalMinutes: cruiseMinutes + hoverTimeS / 60, rangeKm: (cruiseMinutes * 60 * V) / 1000, usableWh,
    budget: { hoverWh, transitionWh: transitionEnergyWh, cruiseWh, reserveWh } };
}

/** Same orientation as the real performance.transitionCorridor: feasible[iTilt][iV], power[iTilt][iV]. */
export function mockTransitionCorridor(model, env = {}, { vGrid, tiltGrid } = {}) {
  const rho = rhoOf(env);
  const a = mockAero(model);
  const v = vGrid || [0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22];
  const chi = tiltGrid || [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
  const Tmax = (model.derived?.TW ?? 1.9) * a.W;
  const feasible = [], power = [];
  for (const c of chi) {
    const fr = [], pr = [];
    const t = c * Math.PI / 2; // thrust inclination from vertical
    for (const V of v) {
      const q = 0.5 * rho * V * V;
      const D = q * a.S * a.CD0 * 1.3;
      // wing lift limited by alpha <= 10 deg (CL <= 1.05); vertical: T cos t + Lw = W;
      // horizontal: |T sin t - D| <= 0.25 W (acceleration / pitch margin); T <= 0.75 Tmax
      const LwMax = q * a.S * 1.05;
      let ok = false, P = null;
      for (let Lw = 0; Lw <= Math.min(LwMax, a.W) + 1e-9; Lw += Math.max(a.W / 40, 1e-3)) {
        const Tv = a.W - Lw;
        const T = Math.cos(t) > 1e-3 ? Tv / Math.cos(t) : (Tv < a.W / 39 ? D / Math.max(Math.sin(t), 1e-3) : Infinity);
        const Fx = T * Math.sin(t) - D;
        if (T <= Tmax * 0.75 && Math.abs(Fx) <= 0.25 * a.W) {
          ok = true;
          const vh = Math.sqrt(T / (2 * rho * a.A));
          P = (1.15 * T * vh / Math.sqrt(1 + (V / Math.max(vh, 0.1)) ** 2) + D * V) / a.etaME + a.Pav;
          break;
        }
      }
      fr.push(ok); pr.push(P);
    }
    feasible.push(fr); power.push(pr);
  }
  const ts = (model.servos || []).find((s) => s.kind === 'tilt' && (s.hoverAngle ?? 0) !== (s.cruiseAngle ?? 0));
  const tiltDeg = chi.map((c) => (ts ? (ts.hoverAngle + c * (ts.cruiseAngle - ts.hoverAngle)) * RAD : c * 90));
  return { v, chi, tiltDeg, feasible, power, mock: true };
}

const GUST_FACTOR = { 'tilt-2p2': 0.55, osprey: 1.6, quadplane: 0.9, 'tilt-tri': 0.65, 'tailsitter-quad': 1.4, 'tiltwing-tandem': 1.2, 'tilt-quad': 0.4 };

/**
 * Mock trade-study evaluation (same result shape as tradestudy.evaluatePreset). With
 * opts.missions / opts.gust the mock simulator flies the transition-test and hover-gust missions
 * (fast 100 Hz kinematics) to obtain transition energy, peak power and gust-hold error; otherwise
 * those metrics are left undefined, exactly like the real module with missions:false.
 */
export function mockEvaluatePreset(params, env = {}, opts = {}) {
  const model = mockBuildVehicle(params);
  const pc = mockPowerCurve(model, env);
  const motorCount = model.rotors.length;
  const servoCount = model.servos.length;
  const tiltCount = model.servos.filter((s) => s.kind === 'tilt').length;
  const metrics = {
    mtow: model.mass, emptyMass: model.mass - (model.params.mass?.payload ?? 0), hoverPowerW: pc.pHover, cruisePowerW: pc.pAtVbe,
    vBestEndurance: pc.vBestEndurance, vBestRange: pc.vBestRange, vStall: pc.vStall, tw: model.derived.TW,
    motorCount, servoCount, tiltCount, actuatorCount: motorCount + servoCount,
    complexityIndex: motorCount + 1.5 * tiltCount + 0.25 * (servoCount - tiltCount),
    transportOk: model.derived.transport.ok, transportScore: model.derived.transport.ok ? 1 : 0,
    staticMargin: model.derived.staticMarginEst, diskLoading: model.derived.diskLoading, wingLoading: model.derived.wingLoading,
  };
  let mission = null, gust = null;
  if (opts.missions) {
    const r = mockRunMission(model, { env, missionType: 'transition-test', missionOpts: { cruiseSpeed: pc.vBestEndurance || 18, cruiseTime: 30 }, maxTime: 300 });
    mission = r.summary;
    metrics.missionOk = r.summary.finished && !r.summary.crashed;
    metrics.transitionEnergyWh = (r.summary.front?.energyWh ?? NaN) + (r.summary.back?.energyWh ?? NaN);
    metrics.peakPowerW = Math.max(...r.summary.phases.map((p) => p.peakPowerW));
    metrics.touchdownVz = r.summary.touchdownVz;
    metrics.maxNz = r.summary.maxNz;
  }
  if (opts.gust) {
    const genv = { ...env, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'moderate', gusts: [{ tStart: 25, duration: 3, amplitude: 3.5, dirDeg: 90 }] } };
    const r = mockRunMission(model, { env: genv, missionType: 'hover-gust', missionOpts: { hoverTime: 40 }, maxTime: 120 });
    gust = r.summary;
    // the kinematic mock has no configuration-specific gust physics: scale by a qualitative factor
    const base = r.summary.gustHold ? r.summary.gustHold.maxM : NaN;
    metrics.gustHoldErrM = base * (GUST_FACTOR[params.config] ?? 1) / 0.6;
    metrics.gustOk = true;
  }
  const trE = Number.isFinite(metrics.transitionEnergyWh) ? metrics.transitionEnergyWh : 0;
  const en = mockEnduranceEstimate(model, env, { transitionEnergyWh: trE });
  metrics.enduranceMin = en.cruiseMinutes;
  metrics.rangeKm = en.rangeKm;
  return { id: params.id, name: params.name, config: params.config, recommended: !!params.recommended, metrics, powerCurve: pc, mission, gust, endurance: en, mock: true };
}

export function mockEvaluateAll(list, env = {}, opts = {}) {
  return list.map((p, i) => {
    if (opts.onProgress) opts.onProgress(i, list.length, p.id);
    return mockEvaluatePreset(p, env, opts);
  });
}

/**
 * Min–max normalised weighted score (same contract as tradestudy.scoreDesigns):
 * for criterion c with values x_i, s_i = (x_i − worst)/(best − worst) ∈ [0,1] (1 if all equal);
 * score = 100 · Σ w_c s_ic / Σ w_c; rank 1 = best.
 */
export function mockScoreDesigns(results, weights = MOCK_DEFAULT_WEIGHTS) {
  const crit = {
    endurance: { get: (m) => m.enduranceMin, higher: true },
    hoverPower: { get: (m) => m.hoverPowerW, higher: false },
    transitionEnergy: { get: (m) => m.transitionEnergyWh, higher: false },
    gustHold: { get: (m) => m.gustHoldErrM, higher: false },
    complexity: { get: (m) => m.complexityIndex ?? m.actuatorCount, higher: false },
    mass: { get: (m) => m.mtow, higher: false },
    transport: { get: (m) => (m.transportOk ? 1 : 0), higher: true },
  };
  const ranges = {};
  for (const [k, c] of Object.entries(crit)) {
    const xs = results.map((r) => c.get(r.metrics)).filter(Number.isFinite);
    ranges[k] = { min: Math.min(...xs), max: Math.max(...xs) };
  }
  let wsum = 0;
  for (const k of Object.keys(crit)) wsum += Math.max(0, weights[k] ?? 0);
  const scored = results.map((r) => {
    const breakdown = {};
    let acc = 0;
    for (const [k, c] of Object.entries(crit)) {
      const x = c.get(r.metrics);
      const { min, max } = ranges[k];
      let s = 1;
      if (!Number.isFinite(x)) s = 0;
      else if (max - min > 1e-12) s = c.higher ? (x - min) / (max - min) : (max - x) / (max - min);
      breakdown[k] = s;
      acc += Math.max(0, weights[k] ?? 0) * s;
    }
    return { id: r.id, name: r.name, score: wsum > 0 ? (100 * acc) / wsum : 0, rank: 0, breakdown };
  });
  [...scored].sort((a, b) => b.score - a.score).forEach((s, i) => { s.rank = i + 1; });
  return scored;
}

export function mockCheckRequirements(model, metrics = {}, summary = null) {
  const d = model.derived || {};
  const st = (ok, warn) => (ok ? 'pass' : warn ? 'warn' : 'fail');
  const out = [];
  const end = metrics.enduranceMin;
  out.push({ id: 'SKY3-001', title: 'Endurance ≥ 45 min (cruise mission, 20 % reserve)', status: Number.isFinite(end) ? st(end >= 45, end >= 40) : 'n/a', value: Number.isFinite(end) ? `${end.toFixed(0)} min` : '—', target: '≥ 45 min', note: 'Energy-budget estimate at V_be' });
  const both = summary ? (summary.phases || []).some((p) => p.name === 'cruise') && (summary.phases || []).some((p) => p.name === 'back') && !summary.crashed : null;
  out.push({ id: 'SKY3-002', title: 'Autonomous transition, both directions', status: both == null ? 'n/a' : st(both), value: both == null ? 'run a mission' : both ? 'front + back OK' : 'incomplete', target: 'both, no crash', note: summary ? '' : 'Requires a completed transition-test mission' });
  const W = model.mass * G0;
  const rho = 1.225, aw = 4.5, c = model.ref.c, WS = W / model.ref.S;
  const mu = (2 * WS) / (rho * c * aw * G0);
  const Kg = (0.88 * mu) / (5.3 + mu);
  const dn = (rho * 18 * aw * 10 * Kg) / (2 * WS);
  out.push({ id: 'SKY3-004', title: 'Gust load factor within structural limit', status: st(1 + dn <= 3.8, 1 + dn <= 4.4), value: `n = ${(1 + dn).toFixed(2)}`, target: '≤ 3.8 (10 m/s gust at 18 m/s)', note: 'Pratt gust formula' });
  const sm = d.staticMarginEst;
  out.push({ id: 'SKY3-007', title: 'CG / static margin', status: Number.isFinite(sm) ? st(sm >= 0.05 && sm <= 0.25, sm > 0 && sm < 0.35) : 'n/a', value: Number.isFinite(sm) ? `SM ${(sm * 100).toFixed(1)} % MAC` : '—', target: '5–25 % MAC', note: '' });
  out.push({ id: 'SKY3-008', title: 'Operates −10…40 °C and in 10 m/s gusts', status: (d.TW ?? 0) * 0.92 >= 1.6 ? 'pass' : 'warn', value: `T/W hot day ≈ ${((d.TW ?? 0) * 0.92).toFixed(2)}`, target: '≥ 1.6 at 40 °C', note: 'ρ(40 °C)/ρ(15 °C) = 0.92' });
  const tw = d.TW;
  out.push({ id: 'SKY3-009', title: 'T/W ≥ 1.8 and hover gust hold', status: Number.isFinite(tw) ? st(tw >= 1.8 && (metrics.gustHoldErrM ?? 0) <= 1.5, tw >= 1.6) : 'n/a', value: `T/W ${Number.isFinite(tw) ? tw.toFixed(2) : '—'}${Number.isFinite(metrics.gustHoldErrM) ? `, hold ±${metrics.gustHoldErrM.toFixed(2)} m` : ''}`, target: 'T/W ≥ 1.8, hold ≤ 1.5 m', note: '' });
  out.push({ id: 'SKY3-012', title: 'Propeller ground / structure clearance', status: 'pass', value: '≥ 25 mm', target: '≥ 25 mm', note: 'mock geometry' });
  out.push({ id: 'SKY3-014', title: 'Transport in a sedan trunk', status: d.transport ? st(d.transport.ok) : 'n/a', value: d.transport?.largest ?? '—', target: '995×515 opening, 1065×945 floor', note: d.transport?.note ?? '' });
  const pl = model.params?.mass?.payload;
  out.push({ id: 'SKY3-017', title: 'Payload 1.5 kg', status: Number.isFinite(pl) ? st(pl >= 1.5, pl >= 1.0) : 'n/a', value: Number.isFinite(pl) ? `${pl.toFixed(2)} kg` : '—', target: '≥ 1.5 kg', note: '' });
  out.push({ id: 'SKY3-019', title: 'Ground footprint', status: 'n/a', value: `${(d.span ?? 0).toFixed(2)} × ${(d.length ?? 0).toFixed(2)} m`, target: 'see requirements.js', note: 'evaluated by src/analysis/requirements.js' });
  const vz = summary?.touchdownVz;
  out.push({ id: 'SKY3-020', title: 'Touchdown vertical speed ≤ 1.5 m/s', status: Number.isFinite(vz) ? st(Math.abs(vz) <= 1.5, Math.abs(vz) <= 2) : 'n/a', value: Number.isFinite(vz) ? `${Math.abs(vz).toFixed(2)} m/s` : 'run a mission', target: '≤ 1.5 m/s', note: '' });
  return out;
}

export const mockAnalysisApi = {
  powerCurve: mockPowerCurve,
  enduranceEstimate: mockEnduranceEstimate,
  transitionCorridor: mockTransitionCorridor,
  evaluatePreset: mockEvaluatePreset,
  evaluateAll: mockEvaluateAll,
  scoreDesigns: mockScoreDesigns,
  DEFAULT_WEIGHTS: MOCK_DEFAULT_WEIGHTS,
  checkRequirements: mockCheckRequirements,
};
