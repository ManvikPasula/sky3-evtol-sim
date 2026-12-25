// Parameter schema for the Sky 3-1 vehicle builder (SPEC §3.2). Drives the UI parameter editor and the
// vehicle tests. Pure data + tiny path helpers; no imports besides nothing.
//
// UNITS: every min / max / step / value is the SI quantity exactly as stored in the preset params object
// (m, kg, s, rad, rad/s, W, A, V, Ohm, Ah). Angles are therefore RADIANS: entries declare unit 'rad' or
// 'rad/s' and the UI (src/ui/format.js unitConversion) shows degrees and converts min/max/step itself.
// No separate `scale` field is needed (and none is emitted) so there is one source of truth for conversion.
//
// Entry: { key (dot path, array indices allowed), label, unit, min, max, step, group, type:'number'|'select'|'bool',
//          options?, configs?: [preset ids], help?, rotorGroup? }
// schemaFor(params) keeps only entries whose key resolves to a value of the right type in that params object
// (and whose `configs`, if given, contains params.config), and prefixes rotor entries with the rotor group's label.

const DEG = Math.PI / 180;

export const SCHEMA_GROUPS = [
  'Mission & Mass', 'Wing', 'Tail', 'Fuselage', 'Layout/Booms',
  'Rotors: lift', 'Rotors: tilt', 'Rotors: cruise',
  'Motor', 'Battery', 'Transition', 'Controller', 'Structure',
];

const ALL = null; // no config restriction

const num = (key, label, unit, min, max, step, group, extra = {}) =>
  ({ key, label, unit, min, max, step, group, type: 'number', ...extra });
const sel = (key, label, options, group, extra = {}) =>
  ({ key, label, unit: '', min: Math.min(...options.filter((o) => typeof o === 'number')), max: Math.max(...options.filter((o) => typeof o === 'number')), step: 1, group, type: 'select', options, ...extra });

const E = [];
const add = (...es) => { for (const e of es) E.push(e); };

// ------------------------------------------------------------------------------------------ Mission & mass
const MM = 'Mission & Mass';
add(
  num('mass.payload', 'Payload mass', 'kg', 0, 3, 0.05, MM, { help: 'Requirement: 1.5 kg payload, carried in the bay at payload.x/z.' }),
  num('mass.avionics', 'Avionics mass', 'kg', 0.2, 1.5, 0.01, MM, { help: 'Flight computer, GNSS, radio, sensors.' }),
  num('mass.gear', 'Landing gear mass', 'kg', 0.05, 0.6, 0.01, MM),
  num('mass.wiringFrac', 'Wiring mass fraction', '', 0, 0.1, 0.005, MM, { help: 'Fraction of the summed component mass.' }),
  num('mass.miscFrac', 'Misc. hardware mass fraction', '', 0, 0.1, 0.005, MM, { help: 'Fasteners, connectors, paint, fraction of summed mass.' }),
  num('mass.extra', 'Extra ballast mass', 'kg', 0, 2, 0.05, MM, { help: 'Added trim ballast / experiment mass at mass.extraX.' }),
  num('mass.extraX', 'Extra ballast station', 'm', -1.2, 1.0, 0.01, MM, { help: 'Forward-positive x of the ballast, in the design frame.' }),
  // placement study F9 hook (builder: added to the wiring mass at mass.harnessX; signed): shown when present (placements)
  num('mass.harnessDelta', 'Rotor-harness mass vs reference', 'kg', -0.3, 0.3, 0.001, MM, { help: 'Signed harness mass difference to the tilt-2p2 reference (0.06 kg per harness metre, placement study F9), booked with the wiring at mass.harnessX.' }),
  num('mass.harnessX', 'Rotor-harness mass station', 'm', -1.2, 1.0, 0.01, MM, { help: 'Forward-positive x of the harness-mass centroid, in the design frame.' }),
  // placement study F11 hook (builder: folded into the boom tubes at mass.tubeX; signed): shown when present (placements)
  num('mass.tubeDelta', 'Tube-wall re-sizing mass vs reference', 'kg', -0.3, 0.3, 0.001, MM, { help: 'Signed F11 tube-wall re-sizing mass of this design minus that of the tilt-2p2 reference re-sized by the same rule (placement study, src/analysis/structures.js), folded into the boom tubes at mass.tubeX.' }),
  num('mass.tubeX', 'Tube-wall re-sizing mass station', 'm', -1.2, 1.0, 0.01, MM, { help: 'Forward-positive x of the tube-wall mass delta, in the design frame.' }),
  num('avionics.powerW', 'Avionics power draw', 'W', 5, 150, 1, MM),
  num('control.cruiseSpeed', 'Cruise speed', 'm/s', 10, 30, 0.5, MM, { help: 'Wing-borne cruise airspeed set-point (requirement: >= 45 min cruise).' }),
);

// ------------------------------------------------------------------------------------------ Wing(s)
// Tilt-servo datasheet entries (physics audit F22): torque–speed–voltage line referred to the servo output shaft;
// linkageRatio N (hinge rad per servo rad⁻¹: hinge torque = N·η·servo torque, hinge speed = servo speed / N) and
// efficiency η of the linkage. Optional: shown only when present in the params (defaults: builder TILT_SERVO_DEFAULT).
function tiltServoEntries(k, label, group = 'Transition', extra = {}) {
  return [
    num(`${k}.stallTorque`, `${label} stall torque at Vnom`, 'N·m', 0.2, 30, 0.05, group, { ...extra, help: 'Servo output stall torque at the rated voltage (1 kg·cm = 0.0981 N·m). Default 3.43 N·m (35 kg·cm).' }),
    num(`${k}.noLoadSpeed`, `${label} no-load speed at Vnom`, 'rad/s', 1, 20, 0.1, group, { ...extra, help: 'Servo output no-load speed at the rated voltage (0.14 s/60° = 7.5 rad/s, the default). Linear torque–speed line between the two.' }),
    num(`${k}.Vnom`, `${label} rated voltage`, 'V', 4.8, 12.6, 0.1, group, { ...extra, help: 'Voltage at which stall torque / no-load speed are rated. Default 7.4 V.' }),
    num(`${k}.supplyV`, `${label} supply voltage`, 'V', 4.8, 12.6, 0.1, group, { ...extra, help: 'BEC voltage the servo runs at; torque and speed scale with supplyV / Vnom. Default 7.4 V.' }),
    num(`${k}.stallCurrent`, `${label} stall current`, 'A', 0.5, 20, 0.1, group, { ...extra, help: 'Current at stall torque (current ∝ torque, plus idle). Default 5 A.' }),
    num(`${k}.idleCurrent`, `${label} idle current`, 'A', 0, 1, 0.01, group, { ...extra, help: 'Holding/idle current. Default 0.15 A.' }),
    num(`${k}.linkageRatio`, `${label} linkage ratio`, '', 0.25, 20, 0.05, group, { ...extra, help: 'Servo rad per hinge rad (1 = direct drive, the default). Hinge torque N·η·τ, hinge speed ω/N.' }),
    num(`${k}.efficiency`, `${label} linkage efficiency`, '', 0.3, 1, 0.01, group, { ...extra, help: 'Linkage / gear efficiency η. Default 0.9.' }),
  ];
}

function wingEntries(root, label, cfgs) {
  const W = 'Wing';
  const c = cfgs ? { configs: cfgs } : {};
  add(
    num(`${root}.span`, `${label} span`, 'm', 1.2, 3.2, 0.01, W, { ...c, help: 'Every wing piece must fit the 995x515 mm trunk opening: see panels.' }),
    num(`${root}.rootChord`, `${label} root chord`, 'm', 0.12, 0.6, 0.005, W, c),
    num(`${root}.tipChord`, `${label} tip chord`, 'm', 0.08, 0.5, 0.005, W, { ...c, help: 'Taper = tip / root chord (outer panels).' }),
    num(`${root}.centerSpan`, `${label} constant-chord centre span`, 'm', 0, 1.2, 0.01, W, { ...c, help: 'Above about 1.0 m the centre section no longer fits the trunk with the other pieces: see the transport check.' }),
    num(`${root}.sweepC4`, `${label} quarter-chord sweep`, 'rad', -0.1, 0.5, 0.5 * DEG, W, c),
    num(`${root}.dihedral`, `${label} dihedral`, 'rad', -0.05, 0.15, 0.25 * DEG, W, c),
    num(`${root}.incidence`, `${label} incidence`, 'rad', -0.05, 0.12, 0.25 * DEG, W, c),
    num(`${root}.washout`, `${label} washout (tip incidence relative to root)`, 'rad', -8 * DEG, 4 * DEG, 0.25 * DEG, W, { ...c, help: 'Linear twist outboard of the centre section; negative = washout (nose-down tip). Gives a nose-up Cm0 on swept wings and a more benign stall.' }),
    sel(`${root}.twistBands`, `${label} twist bands`, [1, 2, 3, 4, 6], W, { ...c, help: 'Number of spanwise bins the twisted outboard span is lumped into (accuracy vs. speed of the strip model).' }),
    num(`${root}.x`, `${label} root x`, 'm', -1.2, 0.5, 0.005, W, { ...c, help: 'Longitudinal position of the root quarter-chord relative to the design datum.' }),
    num(`${root}.z`, `${label} root z`, 'm', -0.4, 0.3, 0.005, W, c),
    sel(`${root}.panels`, `${label} transport pieces`, [1, 2, 3, 4], W, { ...c, help: 'Wing splits into this many pieces for the sedan trunk (SKY3-014).' }),
    sel(`${root}.strips`, `${label} aero strips`, [6, 8, 10, 12, 16, 20], W, { ...c, help: 'Spanwise strips per semispan-pair in the strip-theory model (accuracy vs. speed).' }),
    num(`${root}.clmaxFactor`, `${label} 3-D CLmax factor`, '', 0.6, 1.0, 0.01, W, c),
    num(`${root}.e`, `${label} Oswald efficiency`, '', 0.6, 0.95, 0.01, W, c),
    num(`${root}.eta`, `${label} dynamic-pressure ratio`, '', 0.6, 1.0, 0.01, W, c),
    num(`${root}.airfoil.cl0`, `${label} airfoil CL at alpha=0`, '', -0.1, 0.6, 0.01, W, c),
    num(`${root}.airfoil.cla`, `${label} airfoil lift slope`, '1/rad', 4.5, 6.3, 0.05, W, c),
    num(`${root}.airfoil.clmax`, `${label} airfoil section CLmax`, '', 0.7, 1.6, 0.01, W, c),
    num(`${root}.airfoil.cd0`, `${label} airfoil profile drag cd0`, '', 0.006, 0.03, 0.0005, W, c),
    num(`${root}.airfoil.cm0`, `${label} airfoil Cm0`, '', -0.15, 0.05, 0.005, W, c),
    num(`${root}.airfoil.tc`, `${label} airfoil thickness ratio`, '', 0.06, 0.18, 0.005, W, c),
    num(`${root}.aileron.start`, `${label} aileron inboard station`, '', 0.1, 0.6, 0.01, W, { ...c, help: 'Fraction of semispan.' }),
    num(`${root}.aileron.end`, `${label} aileron outboard station`, '', 0.65, 0.99, 0.01, W, { ...c, help: 'Fraction of semispan.' }),
    num(`${root}.aileron.chord`, `${label} aileron chord fraction`, '', 0.1, 0.4, 0.01, W, c),
    num(`${root}.aileron.max`, `${label} aileron max deflection`, 'rad', 0.17, 0.6, 1 * DEG, W, c),
    num(`${root}.flap.start`, `${label} flap inboard station`, '', 0.02, 0.2, 0.01, W, { ...c, configs: ['osprey'] }),
    num(`${root}.flap.end`, `${label} flap outboard station`, '', 0.25, 0.6, 0.01, W, { ...c, configs: ['osprey'] }),
    num(`${root}.flap.chord`, `${label} flap chord fraction`, '', 0.1, 0.4, 0.01, W, { ...c, configs: ['osprey'] }),
    num(`${root}.flap.max`, `${label} flap max deflection`, 'rad', 0.17, 0.8, 1 * DEG, W, { ...c, configs: ['osprey'] }),
    num(`${root}.tilt.pivotChordFrac`, `${label} tilt pivot (chord fraction)`, '', 0.15, 0.5, 0.01, W, c),
    num(`${root}.tilt.rate`, `${label} tilt rate limit`, 'rad/s', 10 * DEG, 120 * DEG, 5 * DEG, W, c),
    num(`${root}.tilt.tau`, `${label} tilt servo time constant`, 's', 0.01, 0.3, 0.005, W, c),
    num(`${root}.tilt.hover`, `${label} tilt angle, hover`, 'rad', 0, 100 * DEG, 1 * DEG, W, c),
    num(`${root}.tilt.cruise`, `${label} tilt angle, cruise`, 'rad', 0, 20 * DEG, 1 * DEG, W, c),
    ...tiltServoEntries(`${root}.tilt.servo`, `${label} tilt servo`, W, c),
  );
}
wingEntries('wing', 'Wing', null);
wingEntries('rearWing', 'Rear wing', ['tiltwing-tandem']);

// Aerodynamic model options (physics audit F15, builder.js AERO_DEFAULTS, physics/aero.js header): model-form switches for
// sensitivity studies. Optional: shown only when present in the params (the presets do not carry them; defaults apply).
add(
  { key: 'aero.dynamicStall', label: 'Dynamic stall (separation lag per strip)', unit: '', group: 'Wing', type: 'bool', help: 'Goman–Khrabrov separation-lag states on every lifting strip (stall delay / overshoot on fast α increases, recovery lag on decreases). Off = quasi-steady stall. Default on.' },
  { key: 'aero.downwashLag', label: 'Tail downwash lag (l_t / V)', unit: '', group: 'Wing', type: 'bool', help: 'Wing downwash reaches the tail after the convection time l_t/V (C_mα̇ term). Off = instantaneous downwash. Default on.' },
  { key: 'aero.flapStall', label: 'Flap-dependent stall angle', unit: '', group: 'Wing', type: 'bool', help: 'TE-down flap / aileron / elevon deflection lowers the stall angle (C_Lmax rises by ≈ 2/3 of the flap lift increment). Off = stall angle independent of the flap. Default on.' },
  num('aero.dsT1', 'Separation relaxation time T1', 'c/V', 0, 8, 0.1, 'Wing', { help: 'Separation-point relaxation time in convective times (chord / local airspeed). Published 1.5–4.5; default 3.' }),
  num('aero.dsT2', 'Separation input lag T2', 'c/V', 0, 4, 0.1, 'Wing', { help: 'Boundary-layer (pressure) lag of the separation onset in convective times. Published 0.5–2; default 1.' }),
  num('aero.dsMaxDelay', 'Maximum dynamic-stall delay', 'rad', 0, 40 * DEG, 1 * DEG, 'Wing', { help: 'Bound of the stall-angle delay the separation state can produce (very high pitch rates). Default 15°.' }),
  { key: 'aero.slipstreamSwirl', label: 'Rotor slipstream swirl on surfaces (sensitivity)', unit: '', group: 'Wing', type: 'bool', help: 'Placement study E10, model-form sensitivity (default off): the rotor wake seen by wing / tail strips also rotates with the rotor torque (v_θ = N_b Γ_b(r)/(2πr), Γ_b ∝ (r/R − 0.2)(1 − r/R), torque-scaled; downstream only). Switch on for compared designs together.' },
);

// ------------------------------------------------------------------------------------------ Tail
const T = 'Tail';
const HT = ['tilt-2p2', 'osprey', 'quadplane', 'tilt-tri', 'tilt-quad'];
add(
  { key: 'tail.type', label: 'Tail type', unit: '', group: T, type: 'select', options: ['H', 'conventional'], configs: ['tilt-2p2'], help: "'H': twin fins on the boom ends with the horizontal tail between them (span = 2 x booms.y). 'conventional': horizontal tail + central fin on a tail boom (switch the tail boom on; the booms then end at the rear rotors). Placement study E8." },
);
add(
  num('tail.x', 'Tail x (aerodynamic centre)', 'm', -1.6, -0.3, 0.01, T, { configs: HT, help: 'Tail arm = wing quarter-chord x minus this.' }),
  num('tail.z', 'Tail z', 'm', -0.2, 0.2, 0.005, T, { configs: HT }),
  num('tail.area', 'Horizontal tail area', 'm²', 0.03, 0.3, 0.005, T, { configs: HT, help: 'Tail volume coefficient drives the static margin (target 5-25 % MAC).' }),
  num('tail.span', 'Horizontal tail span', 'm', 0.3, 1.2, 0.01, T, { configs: ['osprey', 'tilt-tri', 'tilt-quad', 'tilt-2p2'], help: 'tilt-2p2: used by the conventional tail only (the H-tail span is 2 x booms.y).' }),
  num('tail.dihedral', 'Tail dihedral', 'rad', -45 * DEG, 45 * DEG, 1 * DEG, T, { configs: HT }),
  num('tail.incidence', 'Tail incidence', 'rad', -4 * DEG, 4 * DEG, 0.25 * DEG, T, { configs: HT }),
  num('tail.eta', 'Tail dynamic-pressure ratio', '', 0.6, 1.0, 0.01, T, { configs: HT }),
  num('tail.finArea', 'Vertical fin area (total)', 'm²', 0.02, 0.15, 0.005, T, { configs: ['tilt-2p2', 'osprey', 'tilt-quad', 'tiltwing-tandem'] }),
  num('tail.finHeight', 'Fin height', 'm', 0.1, 0.4, 0.01, T, { configs: ['tilt-2p2', 'osprey', 'tilt-quad', 'tiltwing-tandem', 'tailsitter-quad'] }),
  num('tail.elevatorChord', 'Elevator chord fraction', '', 0.2, 0.5, 0.01, T, { configs: HT }),
  num('tail.rudderChord', 'Rudder chord fraction', '', 0.2, 0.5, 0.01, T, { configs: ['tilt-2p2', 'osprey', 'tilt-quad', 'quadplane', 'tilt-tri'] }),
  num('tail.max', 'Tail surface max deflection', 'rad', 10 * DEG, 40 * DEG, 1 * DEG, T, { configs: HT }),
  num('tail.strips', 'Tail aero strips', '', 2, 8, 1, T, { configs: HT }),
  num('tail.finY', 'Pylon-fin lateral position', 'm', 0.2, 0.9, 0.01, T, { configs: ['tailsitter-quad'] }),
  num('tail.finRootChord', 'Pylon-fin root chord', 'm', 0.06, 0.25, 0.005, T, { configs: ['tailsitter-quad'] }),
  num('tail.finTipChord', 'Pylon-fin tip chord', 'm', 0.04, 0.2, 0.005, T, { configs: ['tailsitter-quad'] }),
  num('tail.finXRootLE', 'Pylon-fin root LE station', 'm', -0.4, 0.1, 0.01, T, { configs: ['tailsitter-quad'] }),
  num('tail.finSweepLE', 'Pylon-fin LE sweep', 'rad', 0, 60 * DEG, 1 * DEG, T, { configs: ['tailsitter-quad'] }),
  num('tail.pylonDiameter', 'Pylon tube diameter', 'm', 0.01, 0.04, 0.001, T, { configs: ['tailsitter-quad'] }),
  num('tail.pylonClamp', 'Pylon clamp mass', 'kg', 0, 0.08, 0.005, T, { configs: ['tailsitter-quad'] }),
);

// ------------------------------------------------------------------------------------------ Fuselage
const F = 'Fuselage';
add(
  num('fuselage.length', 'Fuselage length', 'm', 0.5, 1.05, 0.01, F, { help: 'Transport limit: pieces must pass the 995 x 515 mm trunk opening.' }),
  num('fuselage.width', 'Fuselage width', 'm', 0.12, 0.35, 0.005, F),
  num('fuselage.height', 'Fuselage height', 'm', 0.1, 0.3, 0.005, F),
  num('fuselage.xNose', 'Nose station', 'm', 0.1, 0.9, 0.01, F, { help: 'Forward-positive x of the nose tip from the design datum.' }),
  num('fuselage.z', 'Fuselage centreline z', 'm', -0.1, 0.15, 0.005, F),
  num('fuselage.noseFraction', 'Nose fraction (tapered)', '', 0.1, 0.5, 0.01, F),
);

// ------------------------------------------------------------------------------------------ Layout / booms / internal stations
const L = 'Layout/Booms';
const BM = ['tilt-2p2', 'quadplane', 'tilt-tri', 'tilt-quad'];
add(
  num('booms.y', 'Boom lateral position', 'm', 0.3, 0.9, 0.01, L, { configs: ['tilt-2p2', 'quadplane', 'tilt-quad'], help: 'Rotors, fins and the H-tail ride on the booms, so they move with this.' }),
  num('booms.diameter', 'Boom diameter', 'm', 0.015, 0.05, 0.001, L, { configs: ['tilt-2p2', 'quadplane', 'tilt-quad'] }),
  num('booms.z', 'Boom height', 'm', -0.1, 0.1, 0.005, L, { configs: ['tilt-2p2', 'quadplane', 'tilt-quad'] }),
  num('booms.xFront', 'Boom front end (at least)', 'm', 0.0, 0.9, 0.01, L, { configs: ['tilt-2p2', 'quadplane', 'tilt-quad'], help: 'Extends the booms forward to this station (e.g. front gear stubs when the front rotors leave the booms); never shortens them below the rotors / wing. Placement study E3.' }),
  { key: 'tailBoom.enabled', label: 'Central tail boom', unit: '', group: L, type: 'bool', help: 'Tail boom from the fuselage to the tail (conventional / V tails). Off removes it. Placement study E8.' },
  num('tailBoom.diameter', 'Tail boom diameter', 'm', 0.015, 0.05, 0.001, L),
  num('tailBoom.z', 'Tail boom height', 'm', -0.1, 0.1, 0.005, L),
  num('battery.x', 'Battery x position', 'm', -0.9, 0.5, 0.005, L, { help: 'Move the battery to trim the CG.' }),
  num('battery.z', 'Battery z position', 'm', -0.1, 0.2, 0.005, L),
  num('payload.x', 'Payload x position', 'm', -0.6, 0.4, 0.005, L),
  num('payload.z', 'Payload z position', 'm', -0.1, 0.2, 0.005, L),
  num('avionics.x', 'Avionics x position', 'm', -0.3, 0.6, 0.005, L),
  num('avionics.z', 'Avionics z position', 'm', -0.1, 0.2, 0.005, L),
  num('gear.xFront', 'Front gear x', 'm', -0.2, 0.6, 0.01, L),
  num('gear.xRear', 'Rear gear x', 'm', -1.0, 0.0, 0.01, L),
  num('gear.y', 'Front gear half-track', 'm', 0.1, 0.9, 0.01, L),
  num('gear.yRear', 'Rear gear half-track', 'm', 0.1, 0.9, 0.01, L),
  num('gear.z', 'Gear height below datum', 'm', 0.1, 0.5, 0.005, L),
  num('gear.deflection', 'Gear static deflection', 'm', 0.005, 0.05, 0.001, L),
  num('gear.zeta', 'Gear damping ratio', '', 0.2, 1.0, 0.05, L),
  num('gear.mu', 'Ground friction coefficient', '', 0.2, 1.0, 0.05, L),
  num('gear.CdA', 'Gear drag area (axial)', 'm²', 0, 0.02, 0.0001, L, { help: 'Axial drag area of the landing gear (side/vertical scale with it). Retractable or integrated gear: close to 0.' }),
);

// ------------------------------------------------------------------------------------------ Rotor groups
// Group keys used by the presets, mapped to the schema group by role (lift / tilt / cruise).
const ROTOR_KEYS = {
  tilt: 'tilt', tiltFront: 'tilt', tiltRear: 'tilt', front: 'tilt', rear: 'tilt',
  lift: 'lift', liftFront: 'lift', liftRear: 'lift', upper: 'lift', lower: 'lift',
  cruise: 'cruise',
};
const GROUP_OF = { lift: 'Rotors: lift', tilt: 'Rotors: tilt', cruise: 'Rotors: cruise' };

for (const [rk, role] of Object.entries(ROTOR_KEYS)) {
  const R = `rotors.${rk}`;
  const G = GROUP_OF[role];
  const rg = { rotorGroup: rk };
  const t = (e) => add({ ...e, ...rg });
  const sub = role === 'tilt' ? 'tilt rotor' : role === 'lift' ? 'lift rotor' : 'cruise rotor';
  t(num(`${R}.x`, `${sub}: x position`, 'm', -1.2, 1.2, 0.005, G));
  t(num(`${R}.y`, `${sub}: lateral position`, 'm', 0, 1.6, 0.01, G, { help: 'Boom-mounted groups take their lateral position from booms.y.' }));
  t(num(`${R}.z`, `${sub}: z position`, 'm', -0.6, 0.6, 0.005, G));
  t(num(`${R}.cant`, `${sub}: cant (torque-aiding +)`, 'rad', -15 * DEG, 15 * DEG, 0.5 * DEG, G, { help: 'Cants the hover axis for vectored yaw; positive = the torque-aiding sense, negative = the opposite sense.' }));
  t({ key: `${R}.mount`, label: `${sub}: mount`, unit: '', group: G, type: 'select', options: ['boom', 'wing', 'wingtip'], configs: ['tilt-2p2'], help: "Where the group sits: 'boom' (y = booms.y), 'wing' (y below), 'wingtip' (y = span/2). Wing / wingtip pods need a pod beam (podBeam). Placement study E8." });
  t({ key: `${R}.pusher`, label: `${sub}: pusher / inverted motor`, unit: '', group: G, type: 'bool', configs: ['tilt-2p2'], help: 'Prop behind the motor along the thrust axis (rear pusher pod; an inverted under-slung lift motor). Geometry only (nacelle side).' });
  t(num(`${R}.podBeam.diameter`, `${sub}: pod beam diameter`, 'm', 0.015, 0.05, 0.001, G, { help: 'Wing / wingtip pods: tube from the pivot to the local wing quarter-chord (mass, drag, clearance like a boom). Placement study E2.' }));
  t(num(`${R}.podBeam.dz`, `${sub}: pod beam axis below the pivot`, 'm', -0.05, 0.12, 0.005, G));
  t({ key: `${R}.tilt.allocate`, label: `${sub}: tilt used for hover control`, unit: '', group: 'Transition', type: 'bool', configs: ['tilt-2p2'], help: 'Hover allocation uses the tilt servo(s) for pitch / yaw (vectored thrust). Off: the tilt follows the transition schedule only.' });
  t({ key: `${R}.tilt.shared`, label: `${sub}: one shared (collective) tilt servo`, unit: '', group: 'Transition', type: 'bool', configs: ['tilt-2p2'], help: 'Both pods on one servo through a cross-shaft: one tilt actuator fewer, no differential tilt. Placement study E5 (crossShaft fields below).' });
  t(num(`${R}.crossShaft.diameter`, `${sub}: cross-shaft diameter`, 'm', 0.006, 0.03, 0.001, 'Transition'));
  t(num(`${R}.crossShaft.wall`, `${sub}: cross-shaft wall`, 'm', 0.0005, 0.004, 0.0005, 'Transition'));
  t(num(`${R}.crossShaft.bearings`, `${sub}: cross-shaft bearings`, '', 0, 8, 1, 'Transition'));
  t(num(`${R}.crossShaft.fairingChord`, `${sub}: cross-shaft fairing chord`, 'm', 0, 0.12, 0.005, 'Transition', { help: '0 = bare shaft.' }));
  t(num(`${R}.crossShaft.fairingThickness`, `${sub}: cross-shaft fairing thickness`, 'm', 0, 0.04, 0.001, 'Transition'));
  t(num(`${R}.crossShaft.fairingCdA`, `${sub}: cross-shaft fairing drag area (axial)`, 'm²', 0, 0.005, 0.0001, 'Transition', { help: 'Cruise (x) drag area of the faired shaft; 0 = from the thickness.' }));
  t(sel(`${R}.spinRight`, `${sub}: spin direction (+1 = CCW from above)`, [-1, 1], G));
  t({ key: `${R}.fwMode`, label: `${sub}: cruise behaviour`, unit: '', group: G, type: 'select', options: ['thrust', 'off'], help: "'thrust' keeps the rotor running in cruise, 'off' stops (and folds/indexes) it." });
  t(num(`${R}.escEff`, `${sub}: ESC efficiency`, '', 0.85, 0.99, 0.005, G));
  t(num(`${R}.prop.D`, `${sub}: prop diameter`, 'm', 0.25, 0.75, 0.0127, G));
  t(num(`${R}.prop.pitch`, `${sub}: prop pitch`, 'm', 0.08, 0.4, 0.0127, G));
  t(sel(`${R}.prop.blades`, `${sub}: blades`, [2, 3, 4], G));
  t(num(`${R}.prop.chordRatio75`, `${sub}: chord ratio c/R @0.75R`, '', 0.07, 0.17, 0.005, G));
  t(num(`${R}.prop.taper`, `${sub}: blade taper`, '', 0.1, 1.0, 0.01, G));
  t(num(`${R}.prop.mass`, `${sub}: prop mass`, 'kg', 0.01, 0.15, 0.005, G));
  t(num(`${R}.prop.J`, `${sub}: rotor polar inertia`, 'kg·m²', 1e-4, 6e-3, 1e-4, G));
  t({ key: `${R}.prop.fold`, label: `${sub}: folding blades`, unit: '', group: G, type: 'bool', help: 'Folding blades streamline against the nacelle once the ESC has braked the rotor to a stop (cruise, fwMode off): the stopped-rotor drag is the folded-blade drag area (foldedCdA below) instead of two unfolded blades windmilling or standing in the flow.' });
  t(num(`${R}.prop.foldedCdA`, `${sub}: folded-blade drag area`, 'm²', 0.00005, 0.005, 0.00005, G, { help: 'Optional override (only present when set in the params): drag area CdA of the folded blades (F = 0.5 rho V^2 CdA). Default is derived from the blade geometry (flat-plate skin friction of two blades lying streamwise with form-factor and hinge interference).' }));
  t(num(`${R}.escBrakeImax`, `${sub}: ESC brake current limit`, 'A', 5, 100, 1, 'Motor', { help: 'Optional (only present when set): current limit used when the ESC brakes the rotor to a stop (fold / index in cruise). Default is the motor max current (motor.Imax); FOC ESCs can brake harder or softer than they drive.' }));
  t(num(`${R}.motor.ImaxBrake`, `${sub}: motor brake current limit`, 'A', 5, 100, 1, 'Motor', { help: 'Optional (only present when set): braking-current limit of the motor itself (rotor.escBrakeImax takes precedence). Default motor.Imax.' }));
  t(num(`${R}.motor.Kv`, `${sub}: motor Kv`, 'rpm/V', 100, 900, 5, 'Motor'));
  t(num(`${R}.motor.Rm`, `${sub}: motor winding resistance`, 'Ω', 0.01, 0.2, 0.001, 'Motor'));
  t(num(`${R}.motor.I0`, `${sub}: motor no-load current`, 'A', 0.3, 4, 0.1, 'Motor'));
  t(num(`${R}.motor.Imax`, `${sub}: motor max current`, 'A', 20, 100, 1, 'Motor'));
  t(num(`${R}.motor.mass`, `${sub}: motor mass`, 'kg', 0.08, 0.4, 0.005, 'Motor'));
  t(num(`${R}.tilt.min`, `${sub}: tilt min`, 'rad', -45 * DEG, 0, 1 * DEG, 'Transition'));
  t(num(`${R}.tilt.max`, `${sub}: tilt max`, 'rad', 20 * DEG, 120 * DEG, 1 * DEG, 'Transition'));
  t(num(`${R}.tilt.hover`, `${sub}: hover tilt angle`, 'rad', -10 * DEG, 10 * DEG, 0.5 * DEG, 'Transition'));
  t(num(`${R}.tilt.cruise`, `${sub}: cruise tilt angle`, 'rad', -10 * DEG, 100 * DEG, 1 * DEG, 'Transition'));
  t(num(`${R}.tilt.rate`, `${sub}: tilt servo rate limit`, 'rad/s', 15 * DEG, 240 * DEG, 5 * DEG, 'Transition', { help: 'Hardware limit of the tilt servo (the schedule rate is transition.tiltRate).' }));
  t(num(`${R}.tilt.tau`, `${sub}: tilt servo time constant`, 's', 0.01, 0.3, 0.005, 'Transition'));
  t(num(`${R}.tilt.pivotOffset`, `${sub}: tilt pivot offset`, 'm', -0.2, 0.25, 0.005, 'Transition', { help: 'Hub offset ahead of (+) or behind (-) the tilt axis.' }));
  // tilt-servo actuator (physics audit F22; builder TILT_SERVO_DEFAULT, physics/model.js stepServos): optional, only
  // present when a preset gives the selected servo's datasheet; the default is a ≈ 35 kg·cm / 0.14 s/60° 7.4 V servo
  for (const e of tiltServoEntries(`${R}.tilt.servo`, `${sub}: tilt servo`)) t(e);
}

// ------------------------------------------------------------------------------------------ Battery
const B = 'Battery';
add(
  { key: 'battery.chemistry', label: 'Cell chemistry', unit: '', group: B, type: 'select', options: ['liion', 'lipo'], help: 'Li-ion (Molicel P45B 21700) vs LiPo pouch: energy density vs. current capability.' },
  num('battery.S', 'Cells in series (S)', '', 3, 14, 1, B, { help: 'Pack voltage ~ 3.6 V x S. Match the motor Kv to it.' }),
  num('battery.P', 'Parallel strings (P)', '', 1, 8, 1, B),
  num('battery.cellAh', 'Cell capacity', 'Ah', 1, 10, 0.1, B),
  num('battery.cellR0', 'Cell DC resistance', 'Ω', 0.005, 0.05, 0.001, B),
  num('battery.cellMass', 'Cell mass', 'kg', 0.03, 0.15, 0.001, B),
  num('battery.cutoffPerCell', 'Cut-off voltage per cell', 'V', 2.8, 3.6, 0.05, B),
  num('battery.maxCellA', 'Max cell current', 'A', 10, 100, 1, B),
  num('battery.overheadFrac', 'Pack overhead fraction', '', 0, 0.3, 0.01, B, { help: 'Holder, wiring, BMS mass as a fraction of cell mass.' }),
  num('battery.cellCp', 'Cell specific heat', 'J/(kg·K)', 600, 1400, 10, B, { help: 'Optional (only present when set). Thermal model C_th = cells x c_p + overhead x 600 J/(kg K); default 1000 J/(kg K) (Li-ion / LiPo 900-1100).' }),
  num('battery.packH', 'Pack convection coefficient', 'W/(m²·K)', 3, 60, 1, B, { help: 'Optional (only present when set). hA = h x pack outer area. Default 15 (some cooling air); sealed / insulated about 5, ducted 30-50. Ignored when packHA is set.' }),
  num('battery.packHA', 'Pack thermal conductance hA', 'W/K', 0.2, 10, 0.1, B, { help: 'Optional (only present when set): overrides h x area directly. Default about 0.9 W/K for 6S4P 21700 (thermal time constant about 32 min). Pack temperature is a simulated state that sets capacity and resistance; by default the initial pack temperature equals the ambient (environment) temperature; a run can start from another pack temperature or state of charge with the Simulator options packTempC / initialSoc (cold-soak and low-charge cases).' }),
);

// ------------------------------------------------------------------------------------------ Transition
const TR = 'Transition';
add(
  num('transition.vBlend', 'Blend start airspeed', 'm/s', 5, 20, 0.5, TR, { help: 'Hover thrust starts to hand over to the wing above this airspeed.' }),
  num('transition.vTrans', 'Transition-complete airspeed', 'm/s', 9, 25, 0.5, TR, { help: 'Should be ~1.2-1.3 x stall speed.' }),
  num('transition.tiltP1', 'Phase-1 tilt fraction', '', 0, 0.8, 0.05, TR, { help: 'Fraction of the tilt travel flown before the blend starts.' }),
  num('transition.tiltRate', 'Tilt schedule rate', '1/s', 0.05, 1.0, 0.01, TR, { help: 'Fraction of hover-to-cruise travel per second (not rad/s).' }),
  num('transition.p2Dur', 'Phase-2 duration', 's', 0.2, 4, 0.1, TR),
  num('transition.accelFront', 'Front-transition acceleration', 'm/s²', 0.5, 4, 0.1, TR),
  num('transition.pitchFront', 'Front-transition pitch', 'rad', -5 * DEG, 10 * DEG, 0.5 * DEG, TR),
  num('transition.minTime', 'Minimum transition time', 's', 1, 8, 0.5, TR),
  num('transition.frontTimeout', 'Front-transition timeout', 's', 8, 40, 1, TR),
  num('transition.decelBack', 'Back-transition deceleration', 'm/s²', 0.5, 4, 0.1, TR),
  num('transition.decelI', 'Back-transition decel integral gain', '', 0, 0.5, 0.01, TR),
  num('transition.pitchBackMax', 'Back-transition max pitch-up', 'rad', 5 * DEG, 30 * DEG, 1 * DEG, TR),
  num('transition.vHover', 'Hover handover speed', 'm/s', 1, 8, 0.5, TR),
  num('transition.backTimeout', 'Back-transition timeout', 's', 8, 40, 1, TR),
  num('transition.btTiltDur', 'Back-transition tilt duration', 's', 0.5, 6, 0.1, TR),
  num('transition.liftRampDown', 'Lift-rotor ramp-down time', 's', 0.2, 4, 0.1, TR),
  num('transition.tailsitterPitchRate', 'Tailsitter pitch-over rate', 'rad/s', 10 * DEG, 90 * DEG, 5 * DEG, TR, { configs: ['tailsitter-quad'] }),
  num('transition.tailsitterFwPitch', 'Tailsitter cruise pitch', 'rad', -5 * DEG, 15 * DEG, 0.5 * DEG, TR, { configs: ['tailsitter-quad'] }),
  num('transition.tailsitterBackRate', 'Tailsitter pitch-up rate (back)', 'rad/s', 10 * DEG, 90 * DEG, 5 * DEG, TR, { configs: ['tailsitter-quad'] }),
  num('transition.altLossAbort', 'Altitude-loss abort threshold', 'm', 3, 40, 1, TR),
  num('transition.minAltitude', 'Minimum transition altitude', 'm', 3, 40, 1, TR),
);

// ------------------------------------------------------------------------------------------ Controller
const C = 'Controller';
const ax = ['roll', 'pitch', 'yaw'];
for (let i = 0; i < 3; i++) {
  add(
    num(`control.mcRateBW.${i}`, `Hover rate bandwidth (${ax[i]})`, 'rad/s', 2, 30, 0.5, C, { help: 'INDI rate-loop bandwidth; limited by actuator lag.' }),
    num(`control.mcAttBW.${i}`, `Hover attitude bandwidth (${ax[i]})`, '1/s', 1, 10, 0.25, C),
    num(`control.rateMaxDeg.${i}`, `Max body rate (${ax[i]})`, 'deg/s', 30, 400, 5, C),
  );
}
for (let i = 0; i < 3; i++) {
  add(
    num(`control.fwRateBW.${i}`, `Cruise rate bandwidth (${ax[i]})`, 'rad/s', 2, 20, 0.5, C),
    num(`control.fwAttBW.${i}`, `Cruise attitude bandwidth (${ax[i]})`, '1/s', 0, 8, 0.25, C),
  );
}
const hv = ['horizontal', 'vertical'];
for (let i = 0; i < 2; i++) {
  add(num(`control.posKp.${i}`, `Position gain (${hv[i]})`, '1/s', 0.2, 3, 0.05, C));
  add(num(`control.velKp.${i}`, `Velocity P gain (${hv[i]})`, '1/s', 0.5, 6, 0.1, C));
  add(num(`control.velKi.${i}`, `Velocity I gain (${hv[i]})`, '1/s²', 0, 2, 0.05, C));
}
add(
  num('control.velMaxH', 'Max horizontal speed (hover)', 'm/s', 1, 15, 0.5, C),
  num('control.velUp', 'Max climb rate (hover)', 'm/s', 0.5, 6, 0.1, C),
  num('control.velDown', 'Max descent rate (hover)', 'm/s', 0.5, 4, 0.1, C),
  num('control.accMaxH', 'Max horizontal acceleration', 'm/s²', 1, 8, 0.1, C),
  num('control.accMaxV', 'Max vertical acceleration', 'm/s²', 1, 8, 0.1, C),
  num('control.tiltMaxDeg', 'Max commanded hover tilt', 'deg', 5, 45, 1, C),
  num('control.indiCutoffHz', 'INDI filter cut-off', 'Hz', 5, 60, 1, C, { help: 'Matches the actuator-feedback filter to the gyro filter.' }),
  num('control.cruiseTiltDeg', 'Partial-conversion cruise tilt (advanced)', 'deg', 0, 75, 1, C, {
    configs: ['tilt-2p2', 'osprey', 'tilt-tri', 'tilt-quad', 'tiltwing-tandem'],
    help: 'Opt-in, unscored. In fixed-wing cruise, hold the tilt this many degrees back from the cruise position toward hover so the rotors carry part of the weight (0 = airplane mode, the default). Helps big hover-pitched props (Osprey: about 210 W vs 290 W at 17 m/s near 56-60 deg); the other tilt designs gain nothing. Needs flight software beyond stock PX4/ArduPilot fixed-wing mode (SKY3-005).',
  }),
  num('control.rollMaxDeg', 'Max cruise bank angle', 'deg', 10, 50, 1, C),
  num('control.pitchMinDeg', 'Min cruise pitch', 'deg', -30, 0, 1, C),
  num('control.pitchMaxDeg', 'Max cruise pitch', 'deg', 5, 35, 1, C),
  num('control.landDescent', 'Landing descent rate', 'm/s', 0.3, 2, 0.05, C, { help: 'Requirement: touchdown <= 1.5 m/s.' }),
  num('control.landFinalDescent', 'Landing final descent rate', 'm/s', 0.2, 1.5, 0.05, C),
  num('control.takeoffClimb', 'Takeoff climb rate', 'm/s', 0.5, 4, 0.1, C),
  num('control.yawWeight', 'Yaw allocation weight', '', 0.05, 1, 0.05, C),
  {
    key: 'control.fwDiffThrust', label: 'Cruise differential thrust', unit: '', group: C, type: 'select', options: ['auto', 'off', 'yaw', 'on'],
    help: "How wing-borne flight uses the rotors besides their symmetric (collective) thrust. 'auto' (default): control surfaces first; differential thrust of mirror rotor pairs only on axes where the surfaces' attainable moment at the current airspeed is below 1.5x the cruise requirement (e.g. yaw of designs without a rudder), and as a backup when the surfaces saturate (motor failure, strong gusts). 'off': surfaces only (stock PX4 fixed-wing, VT_FW_DIFTHR_EN = 0). 'yaw': differential thrust always on yaw as second priority. 'on': the former single allocation in which rotors and surfaces share every axis.",
  },
  num('servo.surfaceRate', 'Surface servo rate limit', 'rad/s', 100 * DEG, 800 * DEG, 10 * DEG, C),
  num('servo.surfaceTau', 'Surface servo time constant', 's', 0.01, 0.12, 0.005, C),
);

// ------------------------------------------------------------------------------------------ Structure
const S = 'Structure';
add(
  num('structure.wingAreal', 'Wing areal density', 'kg/m²', 0.6, 2.5, 0.05, S, { help: 'Skin + spar + ribs mass per planform area.' }),
  num('structure.wingJoint', 'Wing joint mass (each)', 'kg', 0, 0.2, 0.005, S),
  num('structure.wingFactor', 'Wing structure factor', '', 0.7, 2.0, 0.05, S, { help: 'Multiplier on wing mass (e.g. 1.4 for tip-nacelle bending loads).' }),
  num('structure.tailAreal', 'Tail areal density', 'kg/m²', 0.4, 2, 0.05, S),
  num('structure.fuselageAreal', 'Fuselage areal density', 'kg/m²', 0.4, 2, 0.05, S),
  num('structure.fuselageFixed', 'Fuselage fixed mass', 'kg', 0, 0.3, 0.01, S),
  num('structure.boomLinear', 'Boom linear density', 'kg/m', 0.04, 0.3, 0.005, S),
  num('structure.boomClamp', 'Boom clamp mass', 'kg', 0, 0.15, 0.005, S),
  num('structure.motorMount', 'Motor mount mass', 'kg', 0, 0.1, 0.005, S),
  num('structure.esc', 'ESC mass (each)', 'kg', 0.02, 0.15, 0.005, S),
  num('structure.surfaceServo', 'Surface servo mass (each)', 'kg', 0.01, 0.1, 0.002, S),
  num('structure.tiltServo', 'Tilt servo mass (each)', 'kg', 0.03, 0.2, 0.005, S),
  num('structure.tiltHardware', 'Tilt hardware mass (each)', 'kg', 0, 0.2, 0.005, S),
  num('structure.tiltExtra', 'Tilt extra mass (each)', 'kg', 0, 0.2, 0.005, S),
  num('structure.boomDragSegment', 'Boom drag-body segment length', 'm', 0, 0.2, 0.01, S, { help: 'Splits boom, pod-beam, tail-boom and cross-shaft drag bodies into segments this long so only the parts in a rotor wash see it (0 = one lumped body per tube, the preset default). Placement study E1: 0.05.' }),
);

export const PARAM_SCHEMA = E;

// ------------------------------------------------------------------------------------------ path helpers
function pathParts(path) {
  return Array.isArray(path) ? path : String(path).split('.');
}

/** Value at a dot path ('rotors.0.prop.D', 'control.mcRateBW.1'), or undefined if any link is missing. */
export function getByPath(obj, path) {
  let o = obj;
  for (const k of pathParts(path)) {
    if (o === null || o === undefined || typeof o !== 'object') return undefined;
    o = o[k];
  }
  return o;
}

/**
 * Set the value at a dot path, creating intermediate objects (arrays when the next key is an integer).
 * Mutates and returns `obj` so it can be chained or used on a getPreset() copy.
 */
export function setByPath(obj, path, value) {
  const parts = pathParts(path);
  let o = obj;
  for (let i = 0; i < parts.length - 1; i++) {
    const k = parts[i];
    if (o[k] === null || o[k] === undefined || typeof o[k] !== 'object') o[k] = /^\d+$/.test(parts[i + 1]) ? [] : {};
    o = o[k];
  }
  o[parts[parts.length - 1]] = value;
  return obj;
}

/** Schema entries applicable to a preset params object (key resolves to the right type; configs match). */
export function schemaFor(params) {
  const out = [];
  for (const e of PARAM_SCHEMA) {
    if (e.configs && !e.configs.includes(params.config)) continue;
    const v = getByPath(params, e.key);
    if (e.type === 'bool') { if (typeof v !== 'boolean') continue; }
    else if (e.type === 'select' && typeof e.options[0] === 'string') { if (typeof v !== 'string') continue; }
    else if (typeof v !== 'number' || !Number.isFinite(v)) continue;
    if (e.rotorGroup) {
      const lbl = params.rotors[e.rotorGroup].label;
      out.push({ ...e, label: `${lbl}: ${e.label.replace(/^[^:]*: /, '')}` });
    } else out.push(e);
  }
  return out;
}
