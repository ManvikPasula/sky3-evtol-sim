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
//   * Kinematics: point-mass guidance per mission phase (takeoff → hover → front transition →
//     cruise with a 180° coordinated turn (tan φ = V ψ̇ / g) → back transition → hover → land),
//     integrated with forward Euler at 100 Hz, telemetry logged at 50 Hz (SPEC §0).
// Numbers for masses / powers are taken from docs/research/05-sizing-calc.py output so the trade
// table resembles the real study.

import { G0, DEG, RAD, clamp, lerp, smoothstep, qFromEuler, wrapPi } from '../core/math.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';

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
  { key: 'control.attBandwidth', group: 'Controller', label: 'Attitude bandwidth', unit: 'rad/s', min: 1, max: 15, step: 0.5, type: 'number' },
  { key: 'control.rateBandwidth', group: 'Controller', label: 'Rate bandwidth', unit: 'rad/s', min: 5, max: 60, step: 1, type: 'number' },
  { key: 'control.posBandwidth', group: 'Controller', label: 'Position bandwidth', unit: 'rad/s', min: 0.2, max: 3, step: 0.1, type: 'number' },
];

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
  const p = JSON.parse(JSON.stringify(params));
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
  const S = w.span * (w.rootChord + w.tipChord) / 2 * (p.config === 'tiltwing-tandem' ? 1.6 : 1);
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
    const n = (p.motor.Kv * V * 0.72) / 60;
    return s + CT0 * rho * n * n * r.D ** 4;
  }, 0);
  const cgPct = 0.25 - ((m.battery - 1.85) * 0.02 + (m.payload - 1.5) * 0.005) / c;
  const tailVol = (p.tail?.area || 0.02) * (p.tail?.arm || 0.3) / (S * c);
  const SM = clamp(0.32 * tailVol / 0.45 - (cgPct - 0.25) - 0.05, -0.2, 0.4);
  const halfSpanPiece = w.span / (w.panels || 2);
  const transportOk = halfSpanPiece <= Math.hypot(1.065, 0.945) - 0.05 && (p.fuselage.length ?? 1) <= 1.4;
  const model = {
    id: p.id, name: p.name, config: p.config, vtolType: p.vtolType, params: p,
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
// Mock simulator — SPEC §5 surface

const PHASE_TEXT = {
  idle: 'Motors armed, spinning up', takeoff: 'Vertical take-off', hover: 'Hover / position hold',
  'front-transition': 'Front transition started', cruise: 'Wing-borne cruise', 'back-transition': 'Back transition started',
  land: 'Landing descent', landed: 'Touchdown', manual: 'Manual control',
};

/**
 * createMockSimulator(model, { env: { tempC, elevation, wind: { meanSpeed, meanDirDeg, gusts } }, mission, seed })
 * mission: array of mission items (src/sim/mission.js buildMission) with optional .type, or an object
 * { type, takeoffAlt, cruiseSpeed, cruiseTime, hoverTime }. type 'manual' starts idle in manual mode.
 */
export function createMockSimulator(model, opts = {}) {
  const env = opts.env || {};
  const mission = opts.mission || {};
  const items = Array.isArray(mission) ? mission : (mission.items || []);
  const mtype = mission.type || (items.some((i) => i.gustTest) ? 'hover-gust' : 'transition-test');
  const findItem = (type) => items.find((i) => i.type === type) || {};
  const cfg = {
    takeoffAlt: mission.takeoffAlt ?? findItem('takeoff').alt ?? 30,
    cruiseSpeed: mission.cruiseSpeed ?? findItem('cruise').speed ?? 18,
    cruiseTime: mission.cruiseTime ?? findItem('cruise').duration ?? 40,
    hoverTime: mission.hoverTime ?? findItem('hover').duration ?? (mtype === 'hover-gust' ? 60 : 4),
  };
  const atm = atmosphereFromSurfaceTemp(env.tempC ?? 15, env.elevation ?? 0, 0);
  const rho = atm.rho;
  const wind = env.wind || {};
  const windFrom = (wind.meanDirDeg ?? 0) * DEG;
  const meanWind = wind.meanSpeed ?? 0;
  const gusts = wind.gusts || [];
  const m = model.mass, W = m * G0;
  const S = model.ref?.S ?? 0.65, AR = model.ref?.AR ?? 8.9, e = 0.8;
  const CD0 = model.derived?.CD0 ?? 0.032;
  const tr = model.transition || {};
  const vTrans = tr.vTrans ?? 14.5, vBlend = tr.vBlend ?? 11;
  const accelFront = tr.accelFront ?? 1.5, decelBack = tr.decelBack ?? 1.2;
  const rotors = model.rotors || [];
  const servos = model.servos || [];
  const tiltIdx = servos.map((s, i) => (s.kind === 'tilt' ? i : -1)).filter((i) => i >= 0);
  const isTailsitter = model.vtolType === 'tailsitter';
  const isTiltwing = model.vtolType === 'tiltwing';
  const bat = model.battery || { S: 6, P: 4, cellAh: 4.5, cellR0: 0.015, chemistry: 'liion' };
  const capAh = bat.P * bat.cellAh;
  const Rpack = (bat.S * (bat.cellR0 ?? 0.015)) / bat.P;
  const Pav = model.avionicsPowerW ?? 30;
  const etaME = 0.85 * 0.95;

  const sim = {
    model, log: [], events: [], t: 0, paused: false, done: false, mock: true,
    state: null,
  };
  let s; // internal kinematic state
  let manual = { roll: 0, pitch: 0, yaw: 0, throttle: 0 };
  let manualMode = mtype === 'manual';
  let manualFW = false;
  let logAcc = 0;
  let landedVz = NaN;

  function windAt(t, alt) {
    const shear = Math.pow(Math.max(alt, 0.5) / 6, 1 / 7);
    let wN = -meanWind * shear * Math.cos(windFrom), wE = -meanWind * shear * Math.sin(windFrom), wD = 0;
    for (const g of gusts) {
      const tau = t - g.tStart;
      if (tau < 0 || tau > g.duration) continue;
      const v = (g.amplitude / 2) * (1 - Math.cos((2 * Math.PI * tau) / g.duration));
      if (g.vertical) wD -= v;
      else { const d = (g.dirDeg ?? wind.meanDirDeg ?? 0) * DEG; wN -= v * Math.cos(d); wE -= v * Math.sin(d); }
    }
    // light deterministic "turbulence": sum of incommensurate sines scaled by level
    const lvl = { none: 0, light: 0.4, moderate: 0.9, severe: 1.6 }[wind.turbulence] ?? (typeof wind.turbulence === 'number' ? wind.turbulence * 0.15 : 0.3 * (meanWind > 0));
    wN += lvl * (0.6 * Math.sin(0.73 * t) + 0.4 * Math.sin(1.91 * t + 1.3));
    wE += lvl * (0.6 * Math.sin(0.57 * t + 0.4) + 0.4 * Math.sin(2.3 * t + 2.1));
    wD += lvl * 0.3 * Math.sin(1.37 * t + 0.7);
    return [wN, wE, wD];
  }

  function event(text, type = 'info') { sim.events.push({ t: s.t, type, text }); }
  function setPhase(ph) {
    if (s.phase === ph) return;
    s.phase = ph; s.phaseT0 = s.t;
    event(PHASE_TEXT[ph] || ph, ph === 'landed' ? 'success' : 'phase');
  }

  sim.reset = function reset() {
    s = {
      t: 0, pos: [0, 0, 0], vel: [0, 0, 0], psi: 0, phi: 0, theta: isTailsitter ? Math.PI / 2 : 0,
      tilt: 0, phase: manualMode ? 'manual' : 'idle', phaseT0: 0, usedWh: 0, usedAh: 0, V: 0, turned: 0,
      omega: [0, 0, 0], prevEuler: null, rotorW: new Float64Array(rotors.length), servo: new Float64Array(servos.length),
      alpha: 0, beta: 0, nz: 1, wingLift: 0, rotorLift: 0, Pbus: 0, Ibatt: 0, Vbatt: bat.S * mockOCV(1, bat.chemistry), soc: 1,
      sat: 0, rotorOut: rotors.map(() => ({ rpm: 0, thrust: 0, power: 0, current: 0, duty: 0 })), landed: true, vxCmd: 0,
    };
    for (let i = 0; i < servos.length; i++) s.servo[i] = servos[i].init ?? 0;
    sim.log.length = 0;
    sim.events.length = 0;
    sim.t = 0; sim.done = false; landedVz = NaN; logAcc = 0;
    event(manualMode ? 'Manual mode — use W/A/S/D, R/F, Q/E, T, L' : `Mission loaded: ${mtype}`, 'info');
    s.phase = manualMode ? 'manual' : 'idle';
    publish();
    sim.log.push(sim.snapshot());
  };

  sim.setManual = function setManual(sticks) { manual = { ...manual, ...sticks }; };
  sim.command = function command(name) {
    switch (name) {
      case 'manual': manualMode = true; setPhase('manual'); event('Switched to MANUAL', 'info'); break;
      case 'auto': manualMode = false; event('Switched to AUTO (mission resumes)', 'info'); if (s.phase === 'manual') setPhase(s.landed ? 'idle' : 'hover'); break;
      case 'transition': manualFW = !manualFW; event(manualFW ? 'Manual front transition' : 'Manual back transition', 'phase'); break;
      case 'land': if (manualMode) { manualFW = false; manual.throttle = -0.6; event('Manual land requested', 'phase'); } else setPhase('back-transition'); break;
      default: event(`Unknown command '${name}'`, 'warn');
    }
  };

  function guidance(dt) {
    const alt = -s.pos[2];
    const el = s.t - s.phaseT0;
    let vzCmd = 0, Vcmd = s.V, turnRate = 0;
    if (manualMode) {
      vzCmd = -2.5 * (manual.throttle || 0);
      turnRate = 0.6 * (manual.yaw || 0);
      if (manualFW) { Vcmd = cfg.cruiseSpeed + 4 * (manual.pitch || 0); turnRate += 0.35 * (manual.roll || 0); }
      else Vcmd = 6 * (manual.pitch || 0);
      if (alt <= 0.02 && vzCmd >= 0) Vcmd = 0;
      return { vzCmd, Vcmd, turnRate, hoverLike: !manualFW };
    }
    switch (s.phase) {
      case 'idle': if (el > 1.2) setPhase('takeoff'); return { vzCmd: 0, Vcmd: 0, turnRate: 0, hoverLike: true };
      case 'takeoff': {
        const err = cfg.takeoffAlt - alt;
        vzCmd = -clamp(0.7 * err + 0.2, 0.3, 2.5);
        if (err < 0.3) setPhase('hover');
        return { vzCmd, Vcmd: 0, turnRate: 0, hoverLike: true };
      }
      case 'hover': {
        vzCmd = -0.8 * (cfg.takeoffAlt - alt);
        if (el > cfg.hoverTime) {
          if (mtype === 'hover-gust' || s.backDone) setPhase('land'); else setPhase('front-transition');
        }
        return { vzCmd, Vcmd: 0, turnRate: 0, hoverLike: true };
      }
      case 'front-transition':
        vzCmd = -0.8 * (cfg.takeoffAlt - alt) + 0.6 * Math.sin(Math.min(1, s.V / vTrans) * Math.PI) * (isTailsitter ? 3 : 1);
        Vcmd = s.V + accelFront * dt * 1.0001;
        if (s.V >= vTrans && s.tilt >= 0.999) setPhase('cruise');
        return { vzCmd, Vcmd, turnRate: 0, hoverLike: false };
      case 'cruise': {
        vzCmd = -0.5 * (cfg.takeoffAlt - alt);
        Vcmd = cfg.cruiseSpeed;
        const tTurn0 = cfg.cruiseTime * 0.35;
        if (el > tTurn0 && s.turned < Math.PI) turnRate = (G0 * Math.tan(25 * DEG)) / Math.max(s.V, 8);
        if (el > cfg.cruiseTime) setPhase('back-transition');
        return { vzCmd, Vcmd, turnRate, hoverLike: false };
      }
      case 'back-transition':
        vzCmd = -0.8 * (cfg.takeoffAlt - alt) - 0.5 * Math.sin(Math.min(1, s.V / vTrans) * Math.PI);
        Vcmd = Math.max(0, s.V - decelBack * dt);
        if (s.V < 0.4) { s.backDone = true; setPhase('hover'); }
        return { vzCmd, Vcmd, turnRate: 0, hoverLike: false };
      case 'land': {
        vzCmd = alt > 4 ? 1.3 : 0.45 + 0.2 * alt;
        if (alt <= 0.01) { landedVz = s.vel[2]; event(`Touchdown at ${landedVz.toFixed(2)} m/s`, 'success'); setPhase('landed'); }
        return { vzCmd, Vcmd: 0, turnRate: 0, hoverLike: true };
      }
      case 'landed': default:
        if (!sim.done && s.phase === 'landed' && s.t - s.phaseT0 > 2) { sim.done = true; event('Mission complete', 'success'); }
        return { vzCmd: 0, Vcmd: 0, turnRate: 0, hoverLike: true };
    }
  }

  function physicsStep(dt) {
    const g = guidance(dt);
    const alt = -s.pos[2];
    // longitudinal speed along heading (ground-relative for simplicity)
    const Vprev = s.V;
    const dV = clamp(g.Vcmd - s.V, -3 * dt, 3 * dt);
    s.V = Math.max(manualMode ? -4 : 0, s.V + dV);
    const ax = (s.V - Vprev) / dt;
    s.psi = wrapPi(s.psi + g.turnRate * dt);
    if (s.phase === 'cruise') s.turned += Math.abs(g.turnRate) * dt;
    // vertical: first-order response
    const vzPrev = s.vel[2];
    s.vel[2] += ((g.vzCmd - s.vel[2]) / 0.7) * dt;
    if (alt <= 0 && s.vel[2] > 0) { s.vel[2] = 0; s.pos[2] = 0; }
    const azUp = -(s.vel[2] - vzPrev) / dt;
    // hover-gust test: wind displaces horizontal position, controller fights back
    const w = windAt(s.t, alt);
    let gustDx = 0, gustDy = 0;
    if (g.hoverLike && !s.landed) { gustDx = 0.05 * w[0] * dt; gustDy = 0.05 * w[1] * dt; }
    s.vel[0] = s.V * Math.cos(s.psi) + (g.hoverLike ? (gustDx - 0.6 * s.pos[0] * dt) / dt * 0 : 0);
    s.vel[1] = s.V * Math.sin(s.psi);
    if (g.hoverLike && !s.landed && !manualMode) {
      // position-hold error dynamics x'' = −2ζω x' − ω² x + k·w  (ζ = 0.8, ω = 0.9 rad/s)
      s.hx = s.hx || [0, 0, 0, 0];
      const om = 0.9, ze = 0.8, kw = 0.06;
      for (let k = 0; k < 2; k++) {
        const acc = -2 * ze * om * s.hx[2 + k] - om * om * s.hx[k] + kw * (w[k] - (k === 0 ? -meanWind * Math.cos(windFrom) : -meanWind * Math.sin(windFrom)));
        s.hx[2 + k] += acc * dt; s.hx[k] += s.hx[2 + k] * dt;
      }
      s.vel[0] += s.hx[2]; s.vel[1] += s.hx[3];
    }
    s.pos[0] += s.vel[0] * dt; s.pos[1] += s.vel[1] * dt; s.pos[2] += s.vel[2] * dt;
    if (s.pos[2] > 0) s.pos[2] = 0;
    s.landed = -s.pos[2] <= 0.005 && s.vel[2] >= -0.01;
    s.t += dt;

    // air data
    const air = [s.vel[0] - w[0], s.vel[1] - w[1], s.vel[2] - w[2]];
    const Vair = Math.hypot(air[0], air[1], air[2]);
    const Vh = Math.hypot(air[0], air[1]);
    // tilt / transition fraction
    let tiltTarget;
    if (manualMode) tiltTarget = manualFW ? 1 : 0;
    else if (s.phase === 'front-transition') tiltTarget = clamp(0.3 + 0.7 * smoothstep(0, vTrans, Vh), 0, 1);
    else if (s.phase === 'back-transition') tiltTarget = clamp(smoothstep(vBlend * 0.3, vTrans, Vh), 0, 1);
    else if (s.phase === 'cruise') tiltTarget = 1;
    else tiltTarget = 0;
    if (s.phase === 'front-transition' && Vh >= vTrans * 0.98) tiltTarget = 1;
    const tiltRate = (tr.tiltRate || 0.6) / (Math.PI / 2);
    s.tilt += clamp(tiltTarget - s.tilt, -tiltRate * dt * (isTailsitter ? 1.5 : 1), tiltRate * dt * (isTailsitter ? 1.5 : 1));
    if (!tiltIdx.length && !isTailsitter) s.tilt = clamp(smoothstep(vBlend * 0.6, vTrans, Vh), 0, 1);
    // lift share
    const phi = clamp(Math.atan((s.V * g.turnRate) / G0), -0.6, 0.6);
    const n = 1 / Math.cos(phi) + azUp / G0;
    const q = 0.5 * rho * Vair * Vair;
    const share = isTailsitter ? s.tilt : smoothstep(vBlend * 0.55, vTrans * 1.05, Vh);
    const wingLift = Math.min(W * n * share, q * S * 1.3);
    const rotorLift = Math.max(0, W * n - wingLift);
    const CL = q > 1 ? wingLift / (q * S) : 0;
    const alpha = q > 20 ? clamp((CL - 0.3) / 4.6, -0.1, 0.25) : (s.V > 0.5 ? 0.12 * Math.min(1, Vh / 4) : 0);
    const D = 0.5 * rho * Vair * Vair * S * CD0 + (q > 5 ? (wingLift * wingLift) / (q * S * Math.PI * e * AR) : 0);
    const thrustX = Math.max(0, D + m * ax);
    // attitude
    const thetaFW = alpha + Math.atan2(-s.vel[2], Math.max(Vh, 1));
    let theta;
    if (isTailsitter) theta = lerp(Math.PI / 2 - 0.02 * Vh, thetaFW, s.tilt);
    else theta = lerp(-Math.atan2(m * ax, W) * (tiltIdx.length ? 0.15 : 0.5) + (tr.pitchFront || 0) * Math.min(1, s.V / 3), thetaFW, share);
    if (s.landed) theta = isTailsitter ? Math.PI / 2 : 0;
    const prev = s.prevEuler || [s.phi, s.theta, s.psi];
    s.phi = s.landed ? 0 : phi + (g.hoverLike ? 0.02 * w[1] : 0);
    s.theta = theta;
    s.omega = [(s.phi - prev[0]) / dt, (s.theta - prev[1]) / dt, wrapPi(s.psi - prev[2]) / dt];
    s.prevEuler = [s.phi, s.theta, s.psi];
    s.alpha = alpha; s.beta = Vair > 2 ? clamp(Math.atan2(air[1] * Math.cos(s.psi) - air[0] * Math.sin(s.psi), Vair), -0.3, 0.3) : 0;
    s.nz = s.landed ? 1 : n;
    s.wingLift = wingLift; s.rotorLift = rotorLift;

    // rotors
    const armed = !(s.phase === 'idle' && s.t - s.phaseT0 < 0.4) && !(s.phase === 'landed' && s.t - s.phaseT0 > 1.5) && !(manualMode && s.landed && (manual.throttle || 0) <= 0);
    const liftRotors = rotors.map((r, i) => i).filter((i) => rotors[i].role !== 'cruise');
    const cruiseRotors = rotors.map((r, i) => i).filter((i) => rotors[i].role === 'cruise');
    const nL = Math.max(1, liftRotors.length);
    let Pbus = Pav;
    const Vb = s.Vbatt;
    for (let i = 0; i < rotors.length; i++) {
      const r = rotors[i];
      const A = Math.PI * r.R * r.R;
      let T = 0, Vax = 0;
      if (!armed) T = 0;
      else if (r.role === 'cruise') T = share > 0.05 || s.phase.includes('transition') ? thrustX : 0;
      else if (r.role === 'lift') T = (rotorLift / nL) * (1 + 0.04 * Math.sin(3 * s.t + i));
      else {
        // tilting rotor: vertical share + horizontal (cruise thrust shared with other tilt rotors)
        const tiltN = Math.max(1, rotors.filter((x) => x.role === 'tilt').length);
        const Tv = rotorLift / nL, Th = cruiseRotors.length ? 0 : thrustX / tiltN;
        T = Math.hypot(Tv, Th) * (1 + 0.03 * Math.sin(2.7 * s.t + i));
        Vax = Vh * s.tilt;
      }
      if (s.landed && armed && s.phase !== 'takeoff') T = Math.min(T, W / nL * 0.25);
      if (r.role === 'cruise') Vax = Vh;
      // induced velocity (Glauert, fixed point) and shaft power
      const vh = Math.sqrt(Math.max(T, 0) / (2 * rho * A));
      let vi = vh;
      const Vip = r.role === 'cruise' ? 0 : Vh * (1 - s.tilt);
      for (let k = 0; k < 4; k++) vi = vh * vh / Math.sqrt(Vip * Vip + (Vax + vi) ** 2 + 1e-9);
      const FM = model.params?.rotors?.FM ?? 0.64;
      const Pshaft = T > 0 ? 1.15 * T * vi + (T * vh) * (1 / FM - 1.15) * 0.6 + T * Vax / 0.82 : 0;
      const Pel = Pshaft / etaME;
      const CT = 0.105;
      let rpm = T > 0 ? 60 * Math.sqrt(T / (CT * rho * r.D ** 4)) : 0;
      rpm += (Vax / (r.pitch || 0.2)) * 60 * 0.6 * (T > 0);
      const Kv = r.motor?.Kv ?? 300;
      s.rotorW[i] += ((rpm * Math.PI / 30) - s.rotorW[i]) * Math.min(1, dt / 0.08);
      const o = s.rotorOut[i];
      o.rpm = s.rotorW[i] * 30 / Math.PI;
      o.thrust = T; o.power = Pel; o.current = Pel / Math.max(Vb, 1); o.duty = clamp(o.rpm / (Kv * Vb), 0, 1);
      Pbus += Pel;
    }
    // battery
    const I = Pbus / Math.max(Vb, 1);
    s.usedWh += (Pbus * dt) / 3600;
    s.usedAh += (I * dt) / 3600;
    s.soc = clamp(1 - s.usedAh / capAh, 0, 1);
    s.Vbatt = Math.max(0, bat.S * mockOCV(s.soc, bat.chemistry) - I * Rpack);
    s.Pbus = Pbus; s.Ibatt = I;
    // servos: tilt angles from fraction; surfaces from rates
    for (let k = 0; k < servos.length; k++) {
      const sv = servos[k];
      if (sv.kind === 'tilt') {
        if (sv.hoverAngle === sv.cruiseAngle) s.servo[k] = clamp(0.15 * Math.sin(0.9 * s.t) * (1 - s.tilt), sv.min, sv.max);
        else s.servo[k] = lerp(sv.hoverAngle ?? 0, sv.cruiseAngle ?? Math.PI / 2, s.tilt);
      } else {
        const nm = sv.name.toLowerCase();
        let d = 0;
        if (nm.includes('aileron') || nm.includes('flaperon') || nm.includes('elevon')) d = (nm.includes(' l') ? 1 : -1) * 0.6 * s.phi * share;
        if (nm.includes('elev') || nm.includes('ruddervator')) d += -0.5 * (alpha - 0.05) * share + 0.04 * Math.sin(1.3 * s.t) * share;
        if (nm.includes('rudder')) d += 0.3 * s.beta;
        s.servo[k] = clamp(d, sv.min, sv.max);
      }
    }
    s.sat = s.phase.includes('transition') ? clamp(0.25 * Math.sin(Math.PI * clamp(Vh / vTrans, 0, 1)) ** 2, 0, 1) : 0;
    s.wind = w;
    s.airspeed = Vair;
  }

  function publish() {
    const q = qFromEuler(s.phi, s.theta, s.psi);
    sim.state = { t: s.t, pos: [...s.pos], vel: [...s.vel], q, omega: [...s.omega], rotorW: s.rotorW, servo: s.servo, usedAh: s.usedAh, usedJ: s.usedWh * 3600 };
  }

  sim.snapshot = function snapshot() {
    const q = sim.state?.q || qFromEuler(s.phi, s.theta, s.psi);
    const mode = manualMode ? (manualFW ? 'fw' : 'mc') : (s.phase === 'cruise' ? 'fw' : s.phase.includes('transition') ? 'transition' : 'mc');
    return {
      t: s.t, mode, phase: s.phase, pos: [...s.pos], vel: [...s.vel], q, euler: [s.phi, s.theta, s.psi], omega: [...s.omega],
      airspeed: s.airspeed ?? 0, groundspeed: Math.hypot(s.vel[0], s.vel[1]), alt: -s.pos[2], vz: s.vel[2],
      alpha: s.alpha, beta: s.beta, nz: s.nz,
      rotors: s.rotorOut.map((r) => ({ ...r })), servos: Array.from(s.servo),
      tiltDeg: tiltIdx.map((k) => s.servo[k] * RAD),
      Pbus: s.Pbus, Pavionics: Pav, Vbatt: s.Vbatt, Ibatt: s.Ibatt, soc: s.soc, usedWh: s.usedWh,
      wingLift: s.wingLift, rotorLift: s.rotorLift, wind: s.wind ? [...s.wind] : [0, 0, 0], saturation: s.sat, transition: s.tilt,
    };
  };

  /** Advance by dtSim seconds of simulated time (fixed 10 ms substeps, 50 Hz logging). */
  sim.step = function step(dtSim) {
    const h = 0.01;
    let n = Math.max(0, Math.round(dtSim / h));
    while (n-- > 0) {
      physicsStep(h);
      logAcc += h;
      if (logAcc >= 0.02 - 1e-9) { logAcc -= 0.02; publish(); sim.log.push(sim.snapshot()); }
    }
    publish();
    sim.t = s.t;
    return sim.state;
  };

  sim.summary = function summary() { return summarizeLog(sim.log, { landedVz, crashed: false }); };

  sim.reset();
  return sim;
}

/** Mission summary from frames (same shape as SPEC §5 runMission().summary). */
export function summarizeLog(frames, extra = {}) {
  const phases = [];
  let cur = null, prev = null;
  for (const f of frames) {
    if (!cur || cur.name !== f.phase) {
      cur = { name: f.phase, t0: prev ? prev.t : f.t, t1: f.t, energyWh: 0, distance: 0, peakPowerW: 0, alt0: prev ? prev.alt : f.alt, altMin: f.alt, _w0: prev ? prev.usedWh : f.usedWh };
      phases.push(cur);
    }
    if (prev) cur.distance += Math.hypot(f.pos[0] - prev.pos[0], f.pos[1] - prev.pos[1]);
    cur.t1 = f.t;
    cur.energyWh = f.usedWh - cur._w0;
    cur.peakPowerW = Math.max(cur.peakPowerW, f.Pbus);
    cur.altMin = Math.min(cur.altMin, f.alt);
    prev = f;
  }
  for (const p of phases) { p.altLoss = Math.max(0, p.alt0 - p.altMin); delete p._w0; delete p.alt0; delete p.altMin; }
  const last = frames[frames.length - 1];
  return {
    phases,
    totals: { time: last ? last.t : 0, energyWh: last ? last.usedWh : 0, distance: phases.reduce((a, p) => a + p.distance, 0), peakPowerW: Math.max(0, ...phases.map((p) => p.peakPowerW)) },
    crashed: !!extra.crashed, landedVz: extra.landedVz ?? NaN, maxTiltErr: 0,
    transitions: { front: phases.some((p) => /front/.test(p.name)), back: phases.some((p) => /back/.test(p.name)) },
  };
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

export function mockTransitionCorridor(model, env = {}, { vGrid, tiltGrid } = {}) {
  const rho = rhoOf(env);
  const a = mockAero(model);
  const v = vGrid || Array.from({ length: 27 }, (_, i) => i);
  const tiltDeg = tiltGrid || Array.from({ length: 19 }, (_, i) => i * 5);
  const Tmax = (model.derived?.TW ?? 1.9) * a.W;
  const feasible = [], power = [];
  for (const V of v) {
    const fr = [], pr = [];
    const q = 0.5 * rho * V * V;
    const D = q * a.S * a.CD0 * 1.3;
    for (const td of tiltDeg) {
      const t = td * DEG;
      // wing lift at attitude-limited α ≤ 10° (CL ≤ 1.05)
      const LwMax = q * a.S * 1.05;
      // horizontal balance: T sin t = D (± 0.25 W accel margin) → T from vertical balance
      // vertical: T cos t + Lw = W with Lw ≤ LwMax
      let ok = false, P = NaN;
      for (let Lw = 0; Lw <= Math.min(LwMax, a.W) + 1e-9; Lw += Math.max(a.W / 40, 1e-3)) {
        const Tv = a.W - Lw;
        const T = Math.cos(t) > 1e-3 ? Tv / Math.cos(t) : (Tv < 1e-6 ? D / Math.max(Math.sin(t), 1e-3) : Infinity);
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
  return { v, tiltDeg, feasible, power };
}

const GUST_FACTOR = { 'tilt-2p2': 0.55, osprey: 1.6, quadplane: 0.9, 'tilt-tri': 0.65, 'tailsitter-quad': 1.4, 'tiltwing-tandem': 1.2, 'tilt-quad': 0.4 };

export function mockEvaluatePreset(params, env = {}) {
  const model = mockBuildVehicle(params);
  const pc = mockPowerCurve(model, env);
  const trE = (pc.pHover * 0.6 * ((model.transition.vTrans / model.transition.accelFront) + (model.transition.vTrans / model.transition.decelBack))) / 3600;
  const en = mockEnduranceEstimate(model, env, { transitionEnergyWh: trE });
  const motorCount = model.rotors.length;
  const servoCount = model.servos.length;
  return {
    id: params.id, name: params.name,
    metrics: {
      mtow: model.mass, emptyMass: model.derived.emptyMass, hoverPowerW: pc.pHover, cruisePowerW: pc.pAtVbe, vBestEndurance: pc.vBestEndurance,
      enduranceMin: en.totalMinutes, transitionEnergyWh: trE, peakPowerW: pc.pHover * 1.45, gustHoldErrM: GUST_FACTOR[params.config] ?? 1,
      actuatorCount: motorCount + servoCount, motorCount, servoCount, transportOk: model.derived.transport.ok, tw: model.derived.TW,
      staticMargin: model.derived.staticMarginEst, diskLoading: model.derived.diskLoading, wingLoading: model.derived.wingLoading,
    },
  };
}

export function mockEvaluateAll(list, env = {}, opts = {}) { return list.map((p) => mockEvaluatePreset(p, env, opts)); }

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
    complexity: { get: (m) => m.actuatorCount, higher: false },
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
    return { id: r.id, score: wsum > 0 ? (100 * acc) / wsum : 0, rank: 0, breakdown };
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
  const both = summary ? summary.transitions?.front && summary.transitions?.back && !summary.crashed : null;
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
  const vz = summary?.landedVz;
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
