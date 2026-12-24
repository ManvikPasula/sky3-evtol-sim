// Motor-placement registry of the tilt-2p2 placement study (docs/placement-study/PLAN.md §2.2, §3.1, §3.2; extension E7).
//
// Every design is the CURRENT tilt-2p2 preset with
//   1. the study-wide settings (structure.boomDragSegment = 0.05 for all 11 designs, E1; explicit neutral values of the
//      placement switches so the UI parameter editor (E8) can show and edit them; none of them changes the built model),
//   2. the variant's parameter deltas (§3.1, incl. the F9 / F11 hooks below),
//   3. the FROZEN results of the CG rule R-CG (F2: battery.x, if needed payload.x) and the tail rule R-TAIL (F3: tail.area,
//      tail.span, tail.finArea), and
//   4. the F7 strike-free clip of the tilt-servo limits (tilt.min / tilt.max, whole degrees, from the E4 sweep).
// The rule results are plain numbers (no solver runs at load time). They were produced once on this tree by the solver
// functions exported below (solvePlacementRules), and tests/placements.test.js re-runs the solver to flag stale numbers.
//
// API
//   PLACEMENTS[id] = { id, name, criterion ('P' | 'M' | 'P+M' | '—'), summary, why, kind ('primary' | 'sensitivity'),
//                      of (primary id a sensitivity belongs to), trimOnly, tailRule, hooks, frozen, screening,
//                      deltas(p, ctx), apply(p, ctx) }
//     deltas(p, ctx)  the §3.1 parameter deltas + hooks only (no study-wide settings, no frozen rule results, no clip):
//                     the input of the rule solvers.
//     apply(p, ctx)   the full design: study-wide settings + deltas + frozen R-CG / R-TAIL + F7 clip. Mutates and returns p,
//                     which must be a fresh copy of the tilt-2p2 preset. ctx = { props } (the PROPS table of presets.js;
//                     only short-pods needs it) — getPreset passes it.
//     hooks = { wingFactor, harnessKg, harnessX, tubeKg, tubeX } — the per-design numbers of the structures analysis (E11,
//                     src/analysis/structures.js; FROZEN 2026-12-24 from docs/placement-study/structures.json, PLAN.md D2):
//                     wingFactor  → structure.wingFactor (F11; wing mass multiplier; 1 unless |raw − 1| > 0.01, §5.4);
//                     harnessKg   → mass.harnessDelta (F9; signed harness mass difference to the reference, kg, at
//                                   mass.harnessX m in the datum frame; booked by the builder as part of the wiring mass);
//                     tubeKg      → mass.tubeDelta (F11; signed tube-wall re-sizing mass vs the reference re-sized by the same
//                                   rule, kg, at mass.tubeX; folded into the boom tubes by the builder; booked when
//                                   ≥ 0.1 % of MTOW, the F9 negligible-item threshold).
//   PLACEMENT_IDS                  the 11 designs (ref + 10 variants) in plan order; PLACEMENT_SENSITIVITY_IDS the others.
//   splitPresetId('tilt-2p2@wingtip-tilt') → { base: 'tilt-2p2', placement: 'wingtip-tilt' } (placement null without '@').
//   applyPlacement(p, id, ctx)     PLACEMENTS[id].apply with an id check.
//   getPlacementPreset(id)         a fresh tilt-2p2 copy with placement id applied (= getPreset(`tilt-2p2@${id}`)).
//   placementCards()               light list for pickers { id, name, criterion, summary, why, kind, of }.
//   solvePlacementRules(id, env)   re-runs R-CG / R-TAIL / F7 on a design (env = { buildVehicle, getPreset, props, tiltClearanceSweep });
//                                  returns the numbers to freeze. Used by the freeze tool and the staleness test only.
//
// This module does not import presets.js (presets.js imports it for getPreset's 'tilt-2p2@<id>' ids; the single-file
// bundler forbids import cycles): presets.js hands it getPreset / PROPS through bindPlacementBase at load.

const DEG = Math.PI / 180;

export const PLACEMENT_BASE = 'tilt-2p2';
/** E1 drag-body segment length of the study (m), applied to all 11 designs alike (F10). */
export const STUDY_BOOM_DRAG_SEGMENT = 0.05;
/** F9: rotor-harness mass per metre (DC pair 2 × 12 AWG + signal), kg/m. */
export const HARNESS_KG_PER_M = 0.06;

/**
 * Reference values of the rules, frozen from the ref design on this tree (R-CG target station and R-TAIL tail volumes):
 * cgX = cruise-pose CG station (datum frame, m) = 30.05 % MAC; VH, VV = builder tail volumes; etaVH = 0.95·VH.
 */
export const PLACEMENT_REF = Object.freeze({ cgX: -0.0142692, cgPctMAC: 30.05, VH: 0.5315639, VV: 0.0371788, eta: 0.95 });

/** R-CG tolerance (m): the frozen battery / bay positions put the cruise-pose CG within this of PLACEMENT_REF.cgX. */
export const RCG_TOL = 5e-4;
/** F2 fallback search range of the payload bay (m either side of its start) when no position restores the CG. */
export const RCG_FALLBACK_BAY = 0.15;

const clone = (o) => JSON.parse(JSON.stringify(o));

// ------------------------------------------------------------------------------------------------ study-wide settings
function studyBase(p) {
  p.structure = { ...(p.structure || {}), boomDragSegment: STUDY_BOOM_DRAG_SEGMENT };
  // explicit neutral values (UI-editable, E8); each equals the builder default, so the model is unchanged
  for (const g of ['tilt', 'lift']) {
    const r = p.rotors[g];
    if (!r) continue;
    if (r.pusher === undefined) r.pusher = false;
    if (r.cant === undefined) r.cant = 0;
    if (r.mount === undefined) r.mount = 'boom';
  }
  if (p.rotors.tilt && p.rotors.tilt.tilt && p.rotors.tilt.tilt.shared === undefined) p.rotors.tilt.tilt.shared = false;
  if (!p.tailBoom) p.tailBoom = { enabled: false, diameter: 0.025, z: 0.01 };
  p.aero = { ...(p.aero || {}), slipstreamSwirl: false };
  p.mass = { ...(p.mass || {}), harnessDelta: 0, harnessX: 0.10, tubeDelta: 0, tubeX: 0.10 };
  return p;
}
function applyHooks(p, h) {
  p.structure.wingFactor = h.wingFactor;
  p.mass.harnessDelta = h.harnessKg;
  p.mass.harnessX = h.harnessX;
  p.mass.tubeDelta = h.tubeKg;
  p.mass.tubeX = h.tubeX;
}
function applyFrozen(p, f) {
  if (!f) return;
  if (f.batteryX !== undefined) p.battery.x = f.batteryX;
  if (f.payloadX !== undefined) p.payload.x = f.payloadX;
  if (f.tail) Object.assign(p.tail, f.tail);
  if (f.tiltMin !== undefined) p.rotors.tilt.tilt.min = f.tiltMin * DEG;
  if (f.tiltMax !== undefined) p.rotors.tilt.tilt.max = f.tiltMax * DEG;
}
const HOOKS0 = Object.freeze({ wingFactor: 1.0, harnessKg: 0, harnessX: 0.10, tubeKg: 0, tubeX: 0.10 });

// ------------------------------------------------------------------------------------------------ shared deltas
const conventionalTail = (p) => {
  p.tail = { ...p.tail, type: 'conventional', x: -1.00, z: -0.01, span: 0.82, eta: 0.90, finHeight: 0.28 };
  p.tailBoom = { enabled: true, diameter: 0.025, z: 0.01 };
};
const wingPods = (mount, y, z) => (p) => {
  const t = p.rotors.tilt;
  t.mount = mount; t.x = 0.70; t.z = z; t.spinRight = 1;
  if (y !== null) t.y = y;
  t.label = mount === 'wingtip' ? 'Wingtip tilt rotors' : 'Outer-wing tilt rotors';
  t.podBeam = { diameter: 0.025, dz: 0.03 };      // E2: axis 30 mm below the pivot (reference boom-to-hub geometry)
  p.booms.xFront = 0.32;                          // E3: rear booms carry the front gear legs (F8)
};
const swap = (xF, xR, zR, { gearXRear } = {}) => (p) => {
  const t = p.rotors.tilt, l = p.rotors.lift;
  t.label = 'Rear tilt rotors (pusher)'; t.pusher = true; t.x = xR; t.z = zR; t.spinRight = -1;
  t.tilt.pivotOffset = -0.05; t.tilt.min = -10 * DEG;
  l.label = 'Front lift rotors'; l.x = xF; l.z = -0.06; l.spinRight = 1;
  conventionalTail(p);
  // F8 (lead decision 2026-12-24, PLAN.md D2): the rear gear legs move by the minimum shift that keeps ≥ 10 mm between the
  // pusher disc and the leg over the pre-registered −10…100° servo range (same legs, mass and drag budget)
  if (gearXRear !== undefined) p.gear.xRear = gearXRear;
};
const prop18 = (p, ctx) => {
  const props = (ctx && ctx.props) || BOUND.props;
  if (!props || !props['18x11 folding']) throw new Error("placements: the PROPS table (with '18x11 folding') is needed: pass ctx.props or import presets.js");
  p.rotors.tilt.prop = clone(props['18x11 folding']);
};

/** §3.3 cant of canted-lift (deg), the rule re-applied on this tree (see PLAN.md Deviations). */
export const CANT_LIFT_DEG = 10;
/**
 * F8 rear gear-leg station of swap-pusher (datum x, m; reference −0.40). Lead decision 2026-12-24 (PLAN.md D2): the minimum
 * shift (1 mm grid) that restores ≥ 10 mm (TILT_STRIKE_MARGIN) between the pusher disc and the rear leg over the
 * pre-registered −10…100° servo range: 5 mm forward (10.2 mm at −10°; 9.2 mm at −0.396). Static tip-over angles stay no
 * worse than the reference's (rear 61.5° vs 60.5°, forward 56.4° vs 55.6°, lateral 63.1° vs 62.1°).
 */
export const SWAP_PUSHER_GEAR_X_REAR = -0.395;
/**
 * Station of the F11 tube-wall delta (hooks.tubeX): the R-CG target station (mass-only booking, PLAN.md D2). The delta is
 * E_design − E_ref, the difference of two re-sizing results by the same rule; its first moment is not a property of the
 * variant (for a credit the re-sized member is the REFERENCE's front boom, which the variant may not have), and R-CG re-trims
 * every design to this station anyway. Booking it here gives the exact mass effect without a fictitious CG / packaging shift.
 */
const TUBE_X = PLACEMENT_REF.cgX;

// presets.js binds its getPreset / PROPS here at load (no import of presets.js: the bundler forbids cycles)
const BOUND = { getPreset: null, props: null };
export function bindPlacementBase(getPreset, props) { BOUND.getPreset = getPreset; BOUND.props = props; }

// ------------------------------------------------------------------------------------------------ registry
const DEFS = [
  { id: 'ref', name: 'tilt-2p2 reference', criterion: '—', kind: 'primary',
    summary: 'The current tilt-2p2: front tilt pods at the boom fronts (x 0.70 m), rear lift rotors, twin booms, H-tail.',
    why: 'Baseline for every pairwise comparison.',
    deltas: () => {} },
  { id: 'wingtip-tilt', name: 'Wingtip front tilt pods', criterion: 'P', kind: 'primary',
    summary: 'Front tilt pods move from the boom fronts to the wingtips (y 1.25 m) on pod beams; the rear lift rotors stay on short booms that also carry the front gear legs.',
    why: 'Tractor rotors at the tip turning against the tip vortex (inboard-up, spinRight +1): swirl recovery and lower induced drag (E10 sensitivity only, not in the base model); hover yaw arm ×3.',
    hooks: { wingFactor: 1.115, harnessKg: 0.125, harnessX: -0.01 },
    deltas: wingPods('wingtip', null, -0.094) },
  { id: 'wide-booms', name: 'Wide booms', criterion: 'P', kind: 'primary',
    summary: 'Booms (both rotor pairs, fins and H-tail ends) move from y 0.41 to 0.55 m; the reference wing cuts are kept.',
    why: 'Larger roll / yaw arms for the weakest hover axis (yaw); rear discs further from the fuselage.',
    hooks: { harnessKg: 0.044, harnessX: -0.08 },
    deltas: (p) => { p.booms.y = 0.55; } },
  { id: 'long-front-arm', name: 'Long front arm', criterion: 'P', kind: 'primary',
    summary: 'Front tilt pivots move from x 0.70 to 0.80 m.',
    why: 'Moves the hover thrust centroid forward to the CG: better moment-balanced thrust margin (SKY3-008).',
    hooks: { harnessKg: 0.029, harnessX: 0.31, tubeKg: 0.011, tubeX: TUBE_X },
    deltas: (p) => { p.rotors.tilt.x = 0.80; } },
  { id: 'short-pods', name: 'Close-coupled front pods', criterion: 'M', kind: 'primary',
    summary: 'Front tilt pivots move from x 0.70 to 0.59 m, with 18x11 folding front props (forced by SKY3-008, F1).',
    why: 'Shorter, stiffer front cantilevers, less wiring and tube; the 18x11 prop is a forced enabler whose effect is reported separately (short-pods-16x10, prop-18x11-x070).',
    hooks: { harnessKg: -0.025, harnessX: 0.39, tubeKg: -0.012, tubeX: TUBE_X },
    deltas: (p, ctx) => { p.rotors.tilt.x = 0.59; prop18(p, ctx); } },
  { id: 'underslung-lift', name: 'Under-slung rear lift rotors', criterion: 'P', kind: 'primary',
    summary: 'Rear motors hang inverted under the boom (hub z −0.06 → +0.10 m, prop below the boom).',
    why: 'The boom sits in the inflow instead of the wake: less hover download.',
    deltas: (p) => { p.rotors.lift.z = 0.10; p.rotors.lift.pusher = true; } },
  { id: 'canted-lift', name: 'Canted rear lift rotors', criterion: 'P', kind: 'primary',
    summary: 'Rear lift rotors canted in the torque-aiding sense (angle by the §3.3 rule).',
    why: 'Thrust-vectored yaw authority at about 1 % hover cost; yaw is the weakest hover axis.',
    deltas: (p) => { p.rotors.lift.cant = CANT_LIFT_DEG * DEG; } },
  { id: 'low-boom', name: 'Low booms, strike-free tilt', criterion: 'P+M', kind: 'primary',
    summary: 'Booms 50 mm lower (z 0.02 → 0.07 m) on wing saddles; tilt range −28°…95° strike-free; rear motor posts unchanged.',
    why: 'Keeps a large strike-free back-tilt range by geometry (≥ 10 mm margin over the whole servo travel) instead of the software clip.',
    hooks: { harnessKg: 0.012, harnessX: 0.27 },
    deltas: (p) => {
      p.booms.z = 0.07; p.rotors.tilt.tilt.min = -28 * DEG; p.rotors.tilt.tilt.max = 95 * DEG;
      p.rotors.lift.z = -0.01;                                                    // rear motors keep their 80 mm post
      p.mass.extra = (p.mass.extra || 0) + 0.05; p.mass.extraX = 0.0;             // two wing-to-boom saddles (F9 stand-in)
      p.gear.CdA = [0.0025 + 0.0006, 0.002, 0.001];                               // their faired frontal drag (stand-in)
      p.structure.tiltExtra = (p.structure.tiltExtra || 0) + 0.015;               // 50 mm taller tilt posts, per side
    } },
  { id: 'swap-pusher', name: 'Swapped pairs: front fixed lift, rear pusher tilt', criterion: 'P+M', kind: 'primary', tailRule: true,
    summary: 'The tilting pair moves to the rear as pushers (x −0.62 m), the fixed lift pair to the front (x 0.42 m); conventional tail on a central tail boom.',
    why: 'Changes which pair tilts: cruise props behind the wing, tilt mechanisms protected in a nose-over, short stiff front stubs.',
    hooks: { harnessKg: -0.042, harnessX: 0.44, tubeKg: -0.070, tubeX: TUBE_X },
    deltas: swap(0.42, -0.62, 0.08, { gearXRear: SWAP_PUSHER_GEAR_X_REAR }) },
  { id: 'tailboom-bars', name: 'Rotor bars + central tail boom', criterion: 'M', kind: 'primary', tailRule: true,
    summary: 'The booms end at the rear rotors; a conventional tail on one central tail boom replaces the twin-boom H-tail.',
    why: 'Single removable tail module and identical straight rotor bars; isolates the tail-boom effect inside swap-pusher.',
    hooks: { harnessKg: -0.015, harnessX: -0.57 },
    deltas: conventionalTail },
  { id: 'collective-shaft', name: 'Collective tilt cross-shaft', criterion: 'M', kind: 'primary',
    summary: 'One servo drives both front pods through a faired cross-shaft (no differential tilt); cants (rear 15°, front 6°) recover hover yaw.',
    why: 'One tilt actuator fewer and mechanically symmetric tilt (no asymmetric tilt failure); contestable: shaft, bearings, cranks, coupling, fairing.',
    hooks: { harnessKg: -0.003, harnessX: 0.9 },
    deltas: (p) => {
      p.rotors.tilt.tilt.shared = true;                                           // E5
      // E11 / F11 (PLAN.md D2): the plan's Ø12 × 1 shaft winds up 2.5° under the LC6 hinge moment (limit 0.5°); the smallest
      // passing roll-wrapped shaft is Ø16 × 3 (+0.116 kg, booked by the builder's tube rule). The 60 mm fairing grows from
      // 15 to 20 mm thickness to enclose it; its cruise CdA keeps the pre-registered value's thickness coefficient
      // (0.0012 m² at 15 mm → 0.0016 m² at 20 mm, ≈ 0.1·t·L); the hover broadside (1.2·chord·L) is unchanged.
      p.rotors.tilt.crossShaft = { diameter: 0.016, wall: 0.003, bearings: 4, fairingCdA: 0.0016, fairingChord: 0.06, fairingThickness: 0.020 };
      p.rotors.lift.cant = 15 * DEG; p.rotors.tilt.cant = 6 * DEG;
    } },

  // ---- sensitivities (trim-only unless the plan flies them)
  { id: 'ref-asbuilt', of: 'ref', name: 'Reference as built (tilt.min −20°)', criterion: '—', kind: 'sensitivity',
    summary: 'The unclipped reference: tilt servo range −20°…100° (strike at −16°, contact at −18.75°).',
    why: 'Links the study to the updated campaign (F7 link sensitivity).',
    noClip: true, deltas: (p) => { p.rotors.tilt.tilt.min = -20 * DEG; } },
  { id: 'outer-wing-tilt', of: 'wingtip-tilt', trimOnly: true, name: 'Outer-wing tilt pods', criterion: 'P', kind: 'sensitivity',
    summary: "As wingtip-tilt but on the outer wing ('wing' mount, y 1.05 m, disc inside the tip).",
    why: 'Separates the tip position from the outboard-mount effect.',
    hooks: { wingFactor: 1.084, harnessKg: 0.096, harnessX: -0.01 },
    deltas: wingPods('wing', 1.05, -0.087) },
  { id: 'wide-booms-cs110', of: 'wide-booms', trimOnly: true, name: 'Wide booms, 1.10 m centre section', criterion: 'P', kind: 'sensitivity',
    summary: 'As wide-booms plus wing.centerSpan 0.80 → 1.10 m (boom at the panel joint).',
    why: 'Transport / structures sensitivity of the wing-cut choice.',
    hooks: { wingFactor: 1.013, harnessKg: 0.044, harnessX: -0.08 },
    deltas: (p) => { p.booms.y = 0.55; p.wing.centerSpan = 1.10; } },
  { id: 'short-pods-16x10', of: 'short-pods', trimOnly: true, name: 'Decomposition: x 0.59 with 16x10', criterion: 'M', kind: 'sensitivity',
    summary: 'Front pivots at x 0.59 m with the reference 16x10 props.', why: 'Placement part of the short-pods effect.',
    hooks: { harnessKg: -0.025, harnessX: 0.39, tubeKg: -0.012, tubeX: TUBE_X },
    deltas: (p) => { p.rotors.tilt.x = 0.59; } },
  { id: 'prop-18x11-x070', of: 'short-pods', trimOnly: true, name: 'Decomposition: 18x11 at x 0.70', criterion: 'P', kind: 'sensitivity',
    summary: 'Reference pivots with 18x11 folding front props.', why: 'Prop part of the short-pods effect.',
    deltas: (p, ctx) => { prop18(p, ctx); } },
  ...[5, 8, 12].map((c) => ({
    id: `canted-lift-${c}`, of: 'canted-lift', trimOnly: true, name: `Canted rear lift rotors ${c}°`, criterion: 'P', kind: 'sensitivity',
    summary: `Rear lift rotors canted ${c}° (torque-aiding).`, why: 'Cant-angle sensitivity of canted-lift (§3.3).',
    deltas: (p) => { p.rotors.lift.cant = c * DEG; },
  })),
  { id: 'swap-pusher-b', of: 'swap-pusher', trimOnly: true, tailRule: true, name: 'Swapped pairs, alternative stations', criterion: 'P+M', kind: 'sensitivity',
    summary: 'As swap-pusher with front lift x 0.50 m and rear pusher x −0.66 m, z 0.09 m.', why: 'Station sensitivity of swap-pusher (rejected stations).',
    // E11 harness on the 1 g rounding boundary (raw ≈ −0.0265 kg: −0.027 → battery 0.2062 → −0.026 → 0.2058 → −0.027);
    // kept at −0.027 with its R-CG battery (CG effect of 1 g < 0.1 mm; PLAN.md D2)
    hooks: { harnessKg: -0.027, harnessX: 0.7, tubeKg: -0.070, tubeX: TUBE_X },
    deltas: swap(0.50, -0.66, 0.09) },
];


// Frozen rule results (R-CG battery / bay, R-TAIL tail, F7 clip in whole degrees) and the screening values for reference.
// Produced on this tree by solvePlacementRules (scratch freeze tool), 2026-12-24; re-frozen after the E11 hook freeze (F9 / F11),
// the swap-pusher F8 rear-leg move and the collective-shaft shaft re-size (PLAN.md D2), 2026-12-24.
const FROZEN = {
  'ref':               { batteryX: -0.1859, tiltMin: -15, tiltMax: 100 },
  'wingtip-tilt':      { batteryX: -0.2012, tiltMin: -15, tiltMax: 100 },
  'wide-booms':        { batteryX: -0.1879, tiltMin: -15, tiltMax: 100 },
  'long-front-arm':    { batteryX: -0.245, tiltMin: -15, tiltMax: 100 },
  'short-pods':        { batteryX: -0.1462, payloadX: 0.085, tiltMin: -14, tiltMax: 100 },
  'underslung-lift':   { batteryX: -0.1859, tiltMin: -15, tiltMax: 100 },
  'canted-lift':       { batteryX: -0.1859, tiltMin: -15, tiltMax: 100 },
  'low-boom':          { batteryX: -0.1996, tiltMin: -28, tiltMax: 95 },
  // F2 fallback: with the E11 harness delta (−0.042 kg @ x 0.44) no packaging-feasible battery / bay position restores the CG
  // (the battery sits against the fixed avionics); the closest feasible CG is kept, 1.1 mm aft of the reference station.
  // F7: −10…100° strike-free with the F8 rear-leg move (SWAP_PUSHER_GEAR_X_REAR; lead decision, PLAN.md D2)
  'swap-pusher':       { batteryX: 0.2105, rcgFallback: true, payloadX: -0.025, tail: { area: 0.1108, span: 0.842, finArea: 0.0629 }, tiltMin: -10, tiltMax: 100 },
  'tailboom-bars':     { batteryX: -0.2022, tail: { area: 0.1108, span: 0.842, finArea: 0.0629 }, tiltMin: -15, tiltMax: 100 },
  'collective-shaft':  { batteryX: -0.2692, tiltMin: -15, tiltMax: 100 },
  'ref-asbuilt':       { batteryX: -0.1859 },
  'outer-wing-tilt':   { batteryX: -0.2017, tiltMin: -15, tiltMax: 100 },
  'wide-booms-cs110':  { batteryX: -0.187, tiltMin: -15, tiltMax: 100 },
  'short-pods-16x10':  { batteryX: -0.1467, payloadX: 0.09, tiltMin: -15, tiltMax: 100 },
  'prop-18x11-x070':   { batteryX: -0.19, tiltMin: -14, tiltMax: 100 },
  'canted-lift-5':     { batteryX: -0.1859, tiltMin: -15, tiltMax: 100 },
  'canted-lift-8':     { batteryX: -0.1859, tiltMin: -15, tiltMax: 100 },
  'canted-lift-12':    { batteryX: -0.1859, tiltMin: -15, tiltMax: 100 },
  'swap-pusher-b':     { batteryX: 0.2062, payloadX: -0.025, tail: { area: 0.1108, span: 0.842, finArea: 0.0629 }, tiltMin: -10, tiltMax: 100 },
};
/** Screening values (PLAN.md §3.1 / Appendix A) the frozen numbers are compared with (Deviations). */
const SCREENING = {
  'ref': { batteryX: -0.1859 },
  'wingtip-tilt': { batteryX: -0.205 },
  'outer-wing-tilt': { batteryX: -0.200 },
  'wide-booms': { batteryX: -0.189 },
  'wide-booms-cs110': { batteryX: -0.188 },
  'long-front-arm': { batteryX: -0.239 },
  'short-pods': { batteryX: -0.151, payloadX: 0.085 },
  'underslung-lift': { batteryX: -0.1859 },
  'canted-lift': { batteryX: -0.1859, cantDeg: 10 },
  'low-boom': { batteryX: -0.197 },
  'swap-pusher': { batteryX: 0.207, payloadX: -0.025, tail: { area: 0.1108, span: 0.842, finArea: 0.0629 } },
  'tailboom-bars': { batteryX: -0.197, tail: { area: 0.1108, span: 0.842, finArea: 0.0629 } },
  'collective-shaft': { batteryX: -0.225 },
};

export const PLACEMENTS = {};
for (const d of DEFS) {
  const hooks = Object.freeze({ ...HOOKS0, ...(d.hooks || {}) });
  const frozen = FROZEN[d.id] ? Object.freeze(clone(FROZEN[d.id])) : null;
  const entry = {
    id: d.id, name: d.name, criterion: d.criterion, summary: d.summary, why: d.why, kind: d.kind, of: d.of ?? null,
    trimOnly: !!d.trimOnly, tailRule: !!d.tailRule, noClip: !!d.noClip, hooks, frozen, screening: SCREENING[d.id] ? Object.freeze(clone(SCREENING[d.id])) : null,
    /** §3.1 deltas + hooks on a tilt-2p2 copy (with the study-wide settings already applied by apply). */
    deltas(p, ctx) { d.deltas(p, ctx); applyHooks(p, hooks); return p; },
    /** The full design (study-wide settings, deltas, frozen R-CG / R-TAIL, F7 clip). */
    apply(p, ctx) {
      studyBase(p);
      this.deltas(p, ctx);
      applyFrozen(p, frozen);
      p.placement = d.id;
      return p;
    },
  };
  PLACEMENTS[d.id] = Object.freeze(entry);
}
Object.freeze(PLACEMENTS);

export const PLACEMENT_IDS = Object.freeze(DEFS.filter((d) => d.kind === 'primary').map((d) => d.id));
export const PLACEMENT_SENSITIVITY_IDS = Object.freeze(DEFS.filter((d) => d.kind !== 'primary').map((d) => d.id));

/** 'tilt-2p2@wingtip-tilt' → { base: 'tilt-2p2', placement: 'wingtip-tilt' }; 'osprey' → { base: 'osprey', placement: null }. */
export function splitPresetId(id) {
  const s = String(id);
  const k = s.indexOf('@');
  return k < 0 ? { base: s, placement: null } : { base: s.slice(0, k), placement: s.slice(k + 1) };
}

/** Apply placement `id` to `p` (a fresh tilt-2p2 copy); ctx = { props }. */
export function applyPlacement(p, id, ctx) {
  const e = PLACEMENTS[id];
  if (!e) throw new Error(`placement: unknown placement '${id}' (known: ${[...PLACEMENT_IDS, ...PLACEMENT_SENSITIVITY_IDS].join(', ')})`);
  if (!p || p.config !== PLACEMENT_BASE) throw new Error(`placement: '${id}' applies to the ${PLACEMENT_BASE} preset only`);
  return e.apply(p, ctx);
}


/** Fresh tilt-2p2 copy with placement `id` applied (needs presets.js loaded; equals getPreset(`tilt-2p2@${id}`)). */
export function getPlacementPreset(id) {
  if (!BOUND.getPreset) throw new Error('getPlacementPreset: import src/vehicle/presets.js first (or use getPreset(\'tilt-2p2@<id>\'))');
  return BOUND.getPreset(`${PLACEMENT_BASE}@${id}`);
}

/** Light list for pickers (UI "Motor placement" selector). */
export function placementCards({ sensitivities = false } = {}) {
  const ids = sensitivities ? [...PLACEMENT_IDS, ...PLACEMENT_SENSITIVITY_IDS] : PLACEMENT_IDS;
  return ids.map((id) => { const e = PLACEMENTS[id]; return { id, name: e.name, criterion: e.criterion, summary: e.summary, why: e.why, kind: e.kind, of: e.of }; });
}

// ------------------------------------------------------------------------------------------------ rule solvers (freeze tool / tests)
const cgCruiseX = (m) => m.cgDatum[0] + (m.derived.cgShiftCruiseMm?.[0] ?? 0) / 1000;
const r4 = (x) => Math.round(x * 1e4) / 1e4;

/**
 * F3 R-TAIL on params p (conventional tail on a tail boom): scale tail.area by (η_ref·VH_ref)/(η·VH), tail.finArea by
 * VV_ref/VV and tail.span by √(area ratio) (aspect ratio kept), x and η kept; iterated to 1e-4. Mutates p.
 */
export function rTail(p, { buildVehicle, ref = PLACEMENT_REF }) {
  for (let it = 0; it < 8; it++) {
    const tv = buildVehicle(p).derived.tailVolume, eta = p.tail.eta ?? 0.9;
    const kH = (ref.eta * ref.VH) / (eta * tv.VH), kV = ref.VV / tv.VV;
    p.tail.area *= kH; p.tail.finArea *= kV; p.tail.span *= Math.sqrt(kH);
    if (Math.abs(kH - 1) < 1e-5 && Math.abs(kV - 1) < 1e-5) break;
  }
  return p;
}

/**
 * F2 R-CG on params p: move battery.x until the cruise-pose CG is at ref.cgX; if packaging then fails, move the payload bay
 * in 5 mm steps (−, + alternately, nearest first; the battery may pass the bay); avionics fixed. If no bay position restores
 * the CG within the packaging limits, the closest FEASIBLE CG is kept (F2 fallback): for each bay position within
 * ±RCG_FALLBACK_BAY of the start (5 mm steps) the battery goes to the packaging-feasible station nearest its CG-target
 * station (the CG is monotonic in battery.x; 0.1 mm, rounded to the feasible side), and the smallest |CG error| wins (ties:
 * the smaller bay move). Returns { p, ok, err (m), bayMoved, fallback }: ok = CG within RCG_TOL and packaging ok; fallback
 * = the closest feasible CG was kept (ok false, packaging ok, |err| reported). Mutates nothing (works on copies).
 */
export function rCg(p0, { buildVehicle, ref = PLACEMENT_REF }) {
  // a bay position whose box leaves the fuselage envelope (x) fails packaging whatever the battery does: skipped unbuilt
  const f = p0.fuselage, bayL = p0.payload.bay[0];
  const bayOut = (px) => f && Number.isFinite(f.xNose) && Number.isFinite(f.length) && (px - bayL / 2 < f.xNose - f.length - 1e-6 || px + bayL / 2 > f.xNose + 1e-6);
  const tryBay = (px) => {
    const q = clone(p0); q.payload.x = px;
    if (bayOut(px)) return { p: q, ok: false, err: Infinity, out: true };
    for (let it = 0; it < 40; it++) {
      const m = buildVehicle(q), err = cgCruiseX(m) - ref.cgX;
      if (Math.abs(err) < 2e-5) break;
      q.battery.x -= (err * m.mass) / m.battery.mass;
    }
    q.battery.x = r4(q.battery.x);
    const m = buildVehicle(q), err = cgCruiseX(m) - ref.cgX;
    return { p: q, ok: Math.abs(err) < RCG_TOL && m.derived.packaging.ok, err };
  };
  const px0 = p0.payload.x;
  const tried = new Map();
  const r0 = tryBay(px0);
  if (r0.ok) return { ...r0, bayMoved: false, fallback: false };
  tried.set(px0, r0);
  for (let k = 1; k <= 120; k++) for (const s of [-1, 1]) {
    const px = r4(px0 + s * k * 0.005);
    const r = tryBay(px);
    if (r.ok) return { ...r, bayMoved: true, fallback: false };
    tried.set(px, r);
  }
  // fallback: closest feasible CG. The battery-position search uses a geometric copy of the builder's packaging check (boxes
  // inside the fuselage envelope, no overlaps; battery box from one build); every kept candidate is re-verified with
  // buildVehicle, so the copy can only cost speed, never correctness.
  const battBox = (() => { const m = buildVehicle(p0); const b = m.geometry.parts.find((q) => q.id === 'box-battery'); return b ? b.size.slice() : null; })();
  const packOk = (q, x) => {
    const fz = q.fuselage, tol = 1e-6;
    const boxes = [{ c: [q.payload.x, 0, q.payload.z], s: q.payload.bay }, { c: [x, 0, q.battery.z ?? 0.08], s: battBox }, { c: [q.avionics.x, 0, q.avionics.z], s: [0.16, 0.10, 0.05] }];
    const lo = [fz.xNose - fz.length, -fz.width / 2, fz.z - fz.height / 2], hi = [fz.xNose, fz.width / 2, fz.z + fz.height / 2];
    for (const bx of boxes) for (let k = 0; k < 3; k++) if (bx.c[k] - bx.s[k] / 2 < lo[k] - tol || bx.c[k] + bx.s[k] / 2 > hi[k] + tol) return false;
    for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++) {
      let ov = true;
      for (let k = 0; k < 3; k++) if (Math.abs(boxes[i].c[k] - boxes[j].c[k]) >= (boxes[i].s[k] + boxes[j].s[k]) / 2 - tol) ov = false;
      if (ov) return false;
    }
    return true;
  };
  const fast = !!(battBox && p0.fuselage && Number.isFinite(p0.fuselage.xNose) && p0.avionics);
  const feasibleAt = (q, x) => { q.battery.x = x; return fast ? packOk(q, x) : buildVehicle(q).derived.packaging.ok; };
  const nearestFeasible = (r) => {
    const q = clone(r.p), xb = r.p.battery.x;
    for (let k = 1; k <= 80; k++) for (const s of [-1, 1]) {
      const x = xb + s * k * 0.005;
      if (!feasibleAt(q, x)) continue;
      let lo = xb + s * (k - 1) * 0.005, hi = x;                       // lo infeasible, hi feasible
      for (let it = 0; it < 12; it++) { const mid = 0.5 * (lo + hi); if (feasibleAt(q, mid)) hi = mid; else lo = mid; }
      let xr = s > 0 ? Math.ceil(hi * 1e4 - 1e-6) / 1e4 : Math.floor(hi * 1e4 + 1e-6) / 1e4;
      for (let g = 0; g < 5 && !feasibleAt(q, xr); g++) xr = r4(xr + s * 1e-4);
      q.battery.x = xr;
      return q;
    }
    return null;
  };
  let best = null;
  for (let k = 0; k <= Math.round(RCG_FALLBACK_BAY / 0.005); k++) for (const s of k ? [-1, 1] : [1]) {
    const px = r4(px0 + s * k * 0.005);
    const rb = tried.get(px) ?? tryBay(px);
    if (rb.out) continue;
    const q = nearestFeasible(rb);
    if (!q) continue;
    const m = buildVehicle(q);
    if (!m.derived.packaging.ok) continue;
    const err = cgCruiseX(m) - ref.cgX;
    if (!best || Math.abs(err) < Math.abs(best.err) - 1e-7) best = { p: q, err };
  }
  if (!best) { const any = [...tried.values()].reduce((a, r) => (Math.abs(r.err) < Math.abs(a.err) ? r : a)); return { ...any, ok: false, bayMoved: any.p.payload.x !== px0, fallback: false }; }
  return { ...best, ok: false, bayMoved: best.p.payload.x !== px0, fallback: true };
}

/**
 * Re-run the rules for design `id` on this tree: deltas → (R-TAIL ↔ R-CG, 3 outer iterations for tail-rule designs) → F7
 * clip from the E4 sweep (tiltClearanceSweep strikeFreeRange within the design's own servo limits). Returns the numbers to
 * freeze { batteryX, payloadX?, tail?, tiltMin, tiltMax } plus diagnostics { cgErr, ok, sweep }.
 * env = { buildVehicle, getPreset, props, tiltClearanceSweep, ref? }.
 */
export function solvePlacementRules(id, env) {
  const e = PLACEMENTS[id];
  if (!e) throw new Error(`solvePlacementRules: unknown placement '${id}'`);
  const ctx = { props: env.props };
  let p = studyBase(env.getPreset(PLACEMENT_BASE));
  e.deltas(p, ctx);
  let r = { p, ok: true, err: 0, bayMoved: false };
  if (id !== 'ref') {
    for (let it = 0; it < (e.tailRule ? 3 : 1); it++) {
      if (e.tailRule) p = rTail(p, env);
      r = rCg(p, env); p = r.p;
    }
  }
  const out = { batteryX: r4(p.battery.x) };
  if (r.fallback) out.rcgFallback = true;   // F2: no packaging-feasible position restores the CG; the closest feasible CG is kept
  if (Math.abs(p.payload.x - env.getPreset(PLACEMENT_BASE).payload.x) > 1e-9) out.payloadX = r4(p.payload.x);
  if (e.tailRule) out.tail = { area: r4(p.tail.area), span: Math.round(p.tail.span * 1e3) / 1e3, finArea: r4(p.tail.finArea) };
  let sweep = null;
  if (!e.noClip) {
    const m = env.buildVehicle(p);
    sweep = env.tiltClearanceSweep(m);
    const rng = sweep.strikeFreeRange;
    if (rng) { out.tiltMin = rng[0] + 0; out.tiltMax = rng[1] + 0; }   // + 0: no −0
  }
  return { frozen: out, cgErr: r.err, ok: r.ok, fallback: !!r.fallback, bayMoved: r.bayMoved, sweep };
}
