// Placement registry of the tilt-2p2 motor-placement study (src/vehicle/placements.js, docs/placement-study/PLAN.md §3.1,
// §3.2, extension E7): every design builds and passes the clearance, transport, packaging and strike-free checks; the
// parameter deltas are exactly the plan's; the frozen R-CG / R-TAIL / F7 numbers are not stale; getPreset round trip.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset, PROPS, PRESET_IDS } from '../src/vehicle/presets.js';
import { buildVehicle, tiltClearanceSweep } from '../src/vehicle/builder.js';
import { schemaFor, getByPath } from '../src/vehicle/schema.js';
import {
  PLACEMENTS, PLACEMENT_IDS, PLACEMENT_SENSITIVITY_IDS, PLACEMENT_BASE, PLACEMENT_REF, RCG_TOL, CANT_LIFT_DEG,
  STUDY_BOOM_DRAG_SEGMENT, splitPresetId, applyPlacement, getPlacementPreset, placementCards, solvePlacementRules,
  SWAP_PUSHER_GEAR_X_REAR,
} from '../src/vehicle/placements.js';

const DEG = Math.PI / 180;
const ALL = [...PLACEMENT_IDS, ...PLACEMENT_SENSITIVITY_IDS];
const json = (m) => JSON.stringify(m, (k, v) => (v instanceof Float64Array ? Array.from(v) : v));
const cgCruiseX = (m) => m.cgDatum[0] + m.derived.cgShiftCruiseMm[0] / 1000;
const built = new Map();
const model = (id) => { if (!built.has(id)) built.set(id, buildVehicle(getPreset(`tilt-2p2@${id}`))); return built.get(id); };

test('registry: the 11 designs in plan order, the sensitivities, entry shape', () => {
  assert.deepEqual([...PLACEMENT_IDS], ['ref', 'wingtip-tilt', 'wide-booms', 'long-front-arm', 'short-pods', 'underslung-lift',
    'canted-lift', 'low-boom', 'swap-pusher', 'tailboom-bars', 'collective-shaft']);
  assert.deepEqual([...PLACEMENT_SENSITIVITY_IDS], ['ref-asbuilt', 'outer-wing-tilt', 'wide-booms-cs110', 'short-pods-16x10',
    'prop-18x11-x070', 'canted-lift-5', 'canted-lift-8', 'canted-lift-12', 'swap-pusher-b']);
  assert.ok(Object.isFrozen(PLACEMENTS));
  for (const id of ALL) {
    const e = PLACEMENTS[id];
    assert.equal(e.id, id);
    assert.ok(Object.isFrozen(e) && Object.isFrozen(e.hooks) && Object.isFrozen(e.frozen));
    for (const k of ['name', 'summary', 'why']) assert.ok(typeof e[k] === 'string' && e[k].length > 5, `${id}.${k}`);
    assert.ok(['P', 'M', 'P+M', '—'].includes(e.criterion), `${id} criterion`);
    assert.ok(typeof e.apply === 'function' && typeof e.deltas === 'function');
    assert.ok(Number.isFinite(e.hooks.wingFactor) && Number.isFinite(e.hooks.harnessKg) && Number.isFinite(e.hooks.harnessX));
    assert.ok(Number.isFinite(e.hooks.tubeKg) && Number.isFinite(e.hooks.tubeX));
    assert.equal(e.kind, PLACEMENT_IDS.includes(id) ? 'primary' : 'sensitivity');
    if (e.kind === 'sensitivity') assert.ok(PLACEMENT_IDS.includes(e.of), `${id} belongs to a primary design`);
  }
  // criteria of §2.2 after the review (5 P / 3 M / 2 P+M among the variants)
  const crit = PLACEMENT_IDS.slice(1).map((id) => PLACEMENTS[id].criterion);
  assert.deepEqual([crit.filter((c) => c === 'P').length, crit.filter((c) => c === 'M').length, crit.filter((c) => c === 'P+M').length], [5, 3, 2]);
  const cards = placementCards();
  assert.deepEqual(cards.map((c) => c.id), [...PLACEMENT_IDS]);
  assert.equal(placementCards({ sensitivities: true }).length, ALL.length);
  assert.ok(cards.every((c) => !('apply' in c)) && JSON.parse(JSON.stringify(cards)).length === cards.length);
});

test('getPreset round trip: tilt-2p2@<id> ids, splitPresetId, errors, fresh copies', () => {
  assert.deepEqual(splitPresetId('tilt-2p2@wingtip-tilt'), { base: 'tilt-2p2', placement: 'wingtip-tilt' });
  assert.deepEqual(splitPresetId('osprey'), { base: 'osprey', placement: null });
  for (const id of PRESET_IDS) assert.equal(getPreset(id).placement, undefined, `${id}: plain ids untouched`);
  for (const id of ALL) {
    const p = getPreset(`tilt-2p2@${id}`);
    assert.equal(p.placement, id);
    assert.equal(p.config, PLACEMENT_BASE);
    assert.deepEqual(getPlacementPreset(id), p, `${id}: getPlacementPreset = getPreset`);
    assert.deepEqual(JSON.parse(JSON.stringify(p)), p, `${id}: JSON round trip`);
    assert.deepEqual(applyPlacement(getPreset(PLACEMENT_BASE), id, { props: PROPS }), p, `${id}: applyPlacement on a fresh copy`);
    assert.equal(json(buildVehicle(JSON.parse(JSON.stringify(p))).derived), json(model(id).derived), `${id}: the saved design rebuilds identically`);
  }
  const a = getPreset('tilt-2p2@wingtip-tilt'); a.rotors.tilt.x = 0.5;
  assert.equal(getPreset('tilt-2p2@wingtip-tilt').rotors.tilt.x, 0.70, 'copies are independent');
  assert.throws(() => getPreset('tilt-2p2@nope'), /unknown placement 'nope'/);
  assert.throws(() => getPreset('osprey@ref'), /applies to the tilt-2p2 preset only/);
  assert.throws(() => getPreset('nope@ref'), /unknown preset 'nope'/);
});

test('ref design = the tilt-2p2 preset with the study drag segmentation (all other study settings neutral)', () => {
  const p = getPreset(PLACEMENT_BASE); p.structure.boomDragSegment = STUDY_BOOM_DRAG_SEGMENT;
  const a = buildVehicle(p), b = model('ref');
  assert.equal(json({ ...b, params: null }), json({ ...a, params: null }));
  // ref-asbuilt: the unclipped reference (tilt.min −20°), the F7-link sensitivity
  const asb = getPreset('tilt-2p2@ref-asbuilt');
  assert.equal(asb.rotors.tilt.tilt.min, -20 * DEG);
});

test('every design builds and passes clearance, transport, packaging and the strike-free check (F7)', () => {
  for (const id of ALL) {
    const m = model(id), p = m.params;
    assert.ok(Number.isFinite(m.mass) && m.mass > 7.5 && m.mass < 9, `${id} mass ${m.mass}`);
    assert.ok(m.derived.transport.ok, `${id} transport: ${m.derived.transport.summary}`);
    assert.ok(m.derived.packaging.ok, `${id} packaging`);
    const sw = tiltClearanceSweep(m), lo = p.rotors.tilt.tilt.min / DEG, hi = p.rotors.tilt.tilt.max / DEG;
    if (id === 'ref-asbuilt') {
      // the as-built −20° servo travel passes the boom-to-hub strike (−16°): the reason for the clip
      assert.equal(sw.ok, false); assert.equal(m.derived.propClearance.ok, false);
      assert.ok(sw.strikeFreeRange[0] > lo);
      continue;
    }
    assert.ok(m.derived.propClearance.ok, `${id} clearance: ${m.derived.propClearance.note || m.derived.propClearance.worst}`);
    assert.ok(sw.ok, `${id} strike sweep`);
    assert.ok(sw.strikeFreeRange[0] <= lo + 1e-9 && sw.strikeFreeRange[1] >= hi - 1e-9, `${id} servo travel [${lo}, ${hi}] inside the strike-free range ${sw.strikeFreeRange}`);
    // the clip is the whole strike-free range inside the design's own travel (no tighter than needed)
    assert.ok(Number.isInteger(Math.round(lo * 1e9) / 1e9), `${id} whole-degree clip`);
    assert.equal(m.derived.buildNotes, undefined, `${id}: no ignored switches (${m.derived.buildNotes})`);
  }
});

test('R-CG: every frozen design puts the cruise-pose CG on the reference station within RCG_TOL; ref values', () => {
  const ref = model('ref');
  assert.ok(Math.abs(cgCruiseX(ref) - PLACEMENT_REF.cgX) < 1e-6, `PLACEMENT_REF.cgX is the ref design's station (${cgCruiseX(ref)})`);
  assert.ok(Math.abs(ref.derived.tailVolume.VH - PLACEMENT_REF.VH) < 1e-6 && Math.abs(ref.derived.tailVolume.VV - PLACEMENT_REF.VV) < 1e-6);
  for (const id of ALL) {
    const m = model(id), err = cgCruiseX(m) - PLACEMENT_REF.cgX;
    if (PLACEMENTS[id].frozen.rcgFallback) {
      // F2 fallback (PLAN.md D2): no packaging-feasible position restores the CG; the closest feasible CG is kept and reported
      assert.ok(m.derived.packaging.ok && Math.abs(err) >= RCG_TOL && Math.abs(err) < 0.003, `${id}: fallback CG ${1000 * err} mm`);
      continue;
    }
    assert.ok(Math.abs(err) < RCG_TOL, `${id}: CG ${1000 * err} mm off the reference station`);
  }
  assert.deepEqual(ALL.filter((id) => PLACEMENTS[id].frozen.rcgFallback), ['swap-pusher'], 'only swap-pusher needs the F2 fallback');
  // R-TAIL: η·VH and VV of the conventional-tail designs equal the reference (within the 4-digit freeze)
  for (const id of ['swap-pusher', 'tailboom-bars', 'swap-pusher-b']) {
    const m = model(id), tv = m.derived.tailVolume, eta = m.params.tail.eta;
    assert.equal(m.params.tail.type, 'conventional');
    assert.ok(Math.abs((eta * tv.VH) / (PLACEMENT_REF.eta * PLACEMENT_REF.VH) - 1) < 2e-3, `${id} η·VH ${eta * tv.VH}`);
    assert.ok(Math.abs(tv.VV / PLACEMENT_REF.VV - 1) < 2e-3, `${id} VV ${tv.VV}`);
  }
});

test('frozen R-CG / R-TAIL / F7 numbers are not stale (rules re-run on this tree)', () => {
  const env = { buildVehicle, getPreset, props: PROPS, tiltClearanceSweep };
  for (const id of ALL) {
    const r = solvePlacementRules(id, env);
    assert.ok(r.ok || r.fallback, `${id}: the rule converged within the packaging limits (or kept the closest feasible CG)`);
    assert.equal(!!r.fallback, !!PLACEMENTS[id].frozen.rcgFallback, `${id}: F2 fallback flag`);
    assert.deepEqual(r.frozen, { ...PLACEMENTS[id].frozen }, `${id}: frozen numbers are stale — re-freeze and log the change in PLAN.md Deviations`);
  }
});

// §3.1 deltas (relative to the ref design; angles in degrees; battery / payload / tail = frozen rule results; tilt.min/max =
// F7 clip). Every changed leaf must be listed: nothing else may differ.
const TX = PLACEMENT_REF.cgX;   // F11 tube-delta station (mass-only booking, PLAN.md D2)
const H = (kg, x) => ({ 'mass.harnessDelta': kg, 'mass.harnessX': x });
const T = (kg) => ({ 'mass.tubeDelta': kg, 'mass.tubeX': TX });
const SWAP = (xF, xR, zR, tiltMin, batteryX, payloadX) => ({
  'tail.type': 'conventional', 'tail.z': -0.01, 'tail.eta': 0.9, 'tail.finHeight': 0.28, 'tail.area': 0.1108, 'tail.span': 0.842, 'tail.finArea': 0.0629,
  'tailBoom.enabled': true,
  'rotors.tilt.label': 'Rear tilt rotors (pusher)', 'rotors.tilt.pusher': true, 'rotors.tilt.x': xR, 'rotors.tilt.z': zR, 'rotors.tilt.spinRight': -1,
  'rotors.tilt.tilt.pivotOffset': -0.05, 'rotors.tilt.tilt.min': tiltMin,
  'rotors.lift.label': 'Front lift rotors', 'rotors.lift.x': xF, 'rotors.lift.spinRight': 1,
  'battery.x': batteryX, 'payload.x': payloadX,
});
const POD = (mount, label, z, wingFactor, batteryX, y, harnessKg, harnessX) => ({
  'rotors.tilt.mount': mount, 'rotors.tilt.label': label, 'rotors.tilt.z': z, ...(y ? { 'rotors.tilt.y': y } : {}),
  'rotors.tilt.podBeam.diameter': 0.025, 'rotors.tilt.podBeam.dz': 0.03, 'booms.xFront': 0.32,
  'structure.wingFactor': wingFactor, ...H(harnessKg, harnessX), 'battery.x': batteryX,
});
const DELTAS = {
  'wingtip-tilt': POD('wingtip', 'Wingtip tilt rotors', -0.094, 1.115, -0.2012, null, 0.125, -0.01),
  'wide-booms': { 'booms.y': 0.55, 'battery.x': -0.1879, ...H(0.044, -0.08) },
  'long-front-arm': { 'rotors.tilt.x': 0.80, 'battery.x': -0.245, ...H(0.029, 0.31), ...T(0.011) },
  'short-pods': { 'rotors.tilt.x': 0.59, 'rotors.tilt.tilt.min': -14, 'battery.x': -0.1462, 'payload.x': 0.085, ...H(-0.025, 0.39), ...T(-0.012) },   // + 18x11 prop (below)
  'underslung-lift': { 'rotors.lift.z': 0.10, 'rotors.lift.pusher': true },
  'canted-lift': { 'rotors.lift.cant': 10 },
  'low-boom': { 'booms.z': 0.07, 'rotors.tilt.tilt.min': -28, 'rotors.tilt.tilt.max': 95, 'rotors.lift.z': -0.01, 'mass.extra': 0.05,
    'gear.CdA': [0.0031, 0.002, 0.001], 'structure.tiltExtra': 0.015, 'battery.x': -0.1996, ...H(0.012, 0.27) },
  // F8 rear-leg move (lead decision, PLAN.md D2) restores the pre-registered −10° back-tilt
  'swap-pusher': { ...SWAP(0.42, -0.62, 0.08, -10, 0.2105, -0.025), 'gear.xRear': -0.395, ...H(-0.042, 0.44), ...T(-0.070) },
  'tailboom-bars': { 'tail.type': 'conventional', 'tail.z': -0.01, 'tail.eta': 0.9, 'tail.finHeight': 0.28, 'tail.area': 0.1108, 'tail.span': 0.842,
    'tail.finArea': 0.0629, 'tailBoom.enabled': true, 'battery.x': -0.2022, ...H(-0.015, -0.57) },
  // E11 / F11 shaft re-size (Ø16 × 3 roll-wrapped; fairing 60 × 20 mm, cruise CdA at the pre-registered thickness coefficient)
  'collective-shaft': { 'rotors.tilt.tilt.shared': true, 'rotors.tilt.crossShaft.diameter': 0.016, 'rotors.tilt.crossShaft.wall': 0.003,
    'rotors.tilt.crossShaft.bearings': 4, 'rotors.tilt.crossShaft.fairingCdA': 0.0016, 'rotors.tilt.crossShaft.fairingChord': 0.06,
    'rotors.tilt.crossShaft.fairingThickness': 0.020, 'rotors.lift.cant': 15, 'rotors.tilt.cant': 6, 'battery.x': -0.2692, ...H(-0.003, 0.9) },
  'ref-asbuilt': { 'rotors.tilt.tilt.min': -20 },
  'outer-wing-tilt': POD('wing', 'Outer-wing tilt rotors', -0.087, 1.084, -0.2017, 1.05, 0.096, -0.01),
  'wide-booms-cs110': { 'booms.y': 0.55, 'wing.centerSpan': 1.10, 'battery.x': -0.187, 'structure.wingFactor': 1.013, ...H(0.044, -0.08) },
  'short-pods-16x10': { 'rotors.tilt.x': 0.59, 'battery.x': -0.1467, 'payload.x': 0.09, ...H(-0.025, 0.39), ...T(-0.012) },
  'prop-18x11-x070': { 'rotors.tilt.tilt.min': -14, 'battery.x': -0.19 },
  'canted-lift-5': { 'rotors.lift.cant': 5 }, 'canted-lift-8': { 'rotors.lift.cant': 8 }, 'canted-lift-12': { 'rotors.lift.cant': 12 },
  'swap-pusher-b': { ...SWAP(0.50, -0.66, 0.09, -10, 0.2062, -0.025), ...H(-0.027, 0.7), ...T(-0.070) },
};
const ANGLE = /(\.cant|\.tilt\.min|\.tilt\.max)$/;
function leaves(o, pre = '', out = {}) {
  for (const [k, v] of Object.entries(o)) {
    const key = pre ? `${pre}.${k}` : k;
    if (v && typeof v === 'object' && !Array.isArray(v)) leaves(v, key, out); else out[key] = v;
  }
  return out;
}

test('deltas match the plan (§3.1 + frozen rules + F7 clip): exactly the listed leaves change', () => {
  const ref = leaves(getPreset('tilt-2p2@ref'));
  for (const id of ALL.filter((q) => q !== 'ref')) {
    const exp = DELTAS[id];
    assert.ok(exp, `${id}: no expected deltas`);
    const got = leaves(getPreset(`tilt-2p2@${id}`)), diff = {};
    for (const k of new Set([...Object.keys(ref), ...Object.keys(got)])) {
      if (k === 'placement' || k.startsWith('rotors.tilt.prop.')) continue;
      if (JSON.stringify(ref[k]) !== JSON.stringify(got[k])) diff[k] = got[k];
    }
    assert.deepEqual(Object.keys(diff).sort(), Object.keys(exp).sort(), `${id}: changed parameters`);
    for (const [k, v] of Object.entries(exp)) {
      const g = ANGLE.test(k) ? diff[k] / DEG : diff[k];
      if (typeof v === 'number') assert.ok(Math.abs(g - v) < 1e-12, `${id} ${k} = ${g}, plan ${v}`);
      else assert.deepEqual(g, v, `${id} ${k}`);
    }
  }
  // the 18x11 folding front props of short-pods and its decomposition (F1), the reference 16x10 elsewhere
  for (const id of ALL) {
    const exp = ['short-pods', 'prop-18x11-x070'].includes(id) ? PROPS['18x11 folding'] : getPreset(PLACEMENT_BASE).rotors.tilt.prop;
    assert.deepEqual(getPreset(`tilt-2p2@${id}`).rotors.tilt.prop, exp, `${id} front prop`);
  }
  assert.equal(CANT_LIFT_DEG, 10);
  assert.equal(getPreset('tilt-2p2@canted-lift').rotors.lift.cant, CANT_LIFT_DEG * DEG);
});

test('study-wide settings: boom drag segmentation on all designs, neutral switches explicit, swirl off, F9 / F11 hooks applied', () => {
  for (const id of ALL) {
    const p = getPreset(`tilt-2p2@${id}`), e = PLACEMENTS[id];
    assert.equal(p.structure.boomDragSegment, STUDY_BOOM_DRAG_SEGMENT);
    assert.equal(p.aero.slipstreamSwirl, false);
    assert.equal(p.structure.wingFactor ?? 1, e.hooks.wingFactor, `${id} F11 hook`);
    assert.equal(p.mass.harnessDelta, e.hooks.harnessKg, `${id} F9 hook`);
    assert.equal(p.mass.harnessX, e.hooks.harnessX);
    assert.equal(p.mass.tubeDelta, e.hooks.tubeKg, `${id} F11 tube hook`);
    assert.equal(p.mass.tubeX, e.hooks.tubeX);
    for (const g of ['tilt', 'lift']) for (const k of ['mount', 'pusher', 'cant']) assert.ok(p.rotors[g][k] !== undefined, `${id} ${g}.${k} explicit`);
    assert.equal(typeof p.rotors.tilt.tilt.shared, 'boolean');
    assert.equal(typeof p.tailBoom.enabled, 'boolean');
  }
  // the F9 hook is booked as mass (wiring group)
  const ref2 = getPreset('tilt-2p2@ref'); ref2.mass.harnessDelta = 0.088;
  assert.ok(Math.abs(buildVehicle(ref2).mass - model('ref').mass - 0.088) < 1e-12, 'harness delta adds its mass');
  // the F11 tube hook is booked as boom-tube mass (scaled by the wiring + misc fraction like all structure), x-moment exact
  const ref3 = getPreset('tilt-2p2@ref'); ref3.mass.tubeDelta = -0.07; ref3.mass.tubeX = 0.4;
  const m3 = buildVehicle(ref3), m0 = model('ref');
  const fWM = m0.params.mass.wiringFrac + m0.params.mass.miscFrac;
  assert.ok(Math.abs((m3.derived.massBreakdown.booms - m0.derived.massBreakdown.booms) + 0.07) < 1e-12, 'tube delta books into the booms group');
  assert.ok(Math.abs(m3.mass - m0.mass + 0.07 / (1 - fWM)) < 1e-9, 'tube delta + its wiring share');
  assert.throws(() => { const q = getPreset('tilt-2p2@ref'); q.mass.tubeDelta = -5; buildVehicle(q); }, /tubeDelta/);
  // swap-pusher F8: the moved rear legs keep ≥ 10 mm to the pusher disc over −10…100° and the static tip-over angles no worse
  // than the reference's (lead decision, PLAN.md D2)
  assert.equal(SWAP_PUSHER_GEAR_X_REAR, -0.395);
  const tip = (m) => { const cg = m.cgDatum, g = m.params.gear, h = g.z - cg[2]; return [Math.atan2(g.xFront - cg[0], h), Math.atan2(cg[0] - g.xRear, h), Math.atan2(m.params.booms.y, h)]; };
  const tr = tip(model('ref')), ts = tip(model('swap-pusher'));
  for (let k = 0; k < 3; k++) assert.ok(ts[k] >= tr[k], `swap-pusher tip-over angle ${k}: ${ts[k] / DEG} vs ref ${tr[k] / DEG}`);
  const sw = tiltClearanceSweep(model('swap-pusher'));
  assert.ok(sw.ok && sw.strikeFreeRange[0] === -10 && sw.rotors.every((r) => r.minClearance >= 0.010), 'swap-pusher −10…100° strike-free');
  const q = getPreset('tilt-2p2@swap-pusher'); q.gear.xRear = -0.396;
  assert.ok(tiltClearanceSweep(buildVehicle(q)).strikeFreeRange[0] > -10, 'a 1 mm smaller shift does not restore −10°');
});

test('F4 surfaces and servos: ailerons, elevator, rudder on every design; one rudder servo; collective-shaft has one tilt servo', () => {
  const ref = model('ref');
  const kinds = (m) => m.servos.map((s) => s.name);
  for (const id of ALL) {
    const m = model(id), names = kinds(m);
    for (const s of ['aileron', 'elevator', 'rudder']) assert.ok(names.some((n) => n.startsWith(s)), `${id} has ${s}`);
    assert.equal(names.filter((n) => n.startsWith('rudder')).length, 1, `${id}: one rudder servo`);
    const nt = m.servos.filter((s) => s.kind === 'tilt').length;
    assert.equal(nt, id === 'collective-shaft' ? 1 : 2, `${id} tilt servos`);
    assert.equal(m.servos.length, ref.servos.length - (id === 'collective-shaft' ? 1 : 0), `${id} servo count`);
  }
});

test('schema (E8): every applicable parameter of every design is in its UI range; the new switches are editable', () => {
  for (const id of ALL) {
    const p = getPreset(`tilt-2p2@${id}`), entries = schemaFor(p), keys = new Set(entries.map((e) => e.key));
    for (const e of entries) {
      const v = getByPath(p, e.key);
      if (e.type === 'number') assert.ok(v >= e.min - 1e-9 && v <= e.max + 1e-9, `${id} ${e.key} = ${v} outside [${e.min}, ${e.max}]`);
      if (e.type === 'select' && typeof e.options[0] === 'string') assert.ok(e.options.includes(v), `${id} ${e.key} = ${v}`);
    }
    for (const k of ['structure.boomDragSegment', 'aero.slipstreamSwirl', 'mass.harnessDelta', 'mass.harnessX', 'rotors.tilt.mount', 'rotors.lift.mount',
      'rotors.tilt.pusher', 'rotors.lift.cant', 'rotors.tilt.cant', 'rotors.tilt.tilt.shared', 'tailBoom.enabled', 'tail.type']) {
      assert.ok(keys.has(k), `${id}: ${k} editable`);
    }
    if (p.rotors.tilt.podBeam) for (const k of ['rotors.tilt.podBeam.diameter', 'rotors.tilt.podBeam.dz']) assert.ok(keys.has(k), `${id} ${k}`);
    if (p.booms.xFront !== undefined) assert.ok(keys.has('booms.xFront'));
    if (p.rotors.tilt.crossShaft) for (const k of ['diameter', 'bearings', 'fairingChord', 'fairingThickness', 'fairingCdA']) assert.ok(keys.has(`rotors.tilt.crossShaft.${k}`), `${id} crossShaft.${k}`);
    if (p.tailBoom.enabled) assert.ok(keys.has('tailBoom.diameter') && keys.has('tailBoom.z'));
  }
});

test('design-specific geometry: pod beams on #1, shaft on #10, tail boom on #8/#9, lowered booms on #7', () => {
  const w = model('wingtip-tilt');
  assert.equal(w.geometry.parts.filter((q) => q.role === 'podBeam').length, 2);
  for (const r of w.rotors.filter((q) => q.group === 'tilt')) assert.ok(Math.abs(Math.abs(r.pivot[1] + w.cgDatum[1]) - 1.25) < 1e-9, `${r.name} pivot at the tip (y ${r.pivot[1] + w.cgDatum[1]})`);
  const c = model('collective-shaft');
  assert.equal(c.geometry.parts.filter((q) => q.role === 'crossShaft').length, 1);
  for (const id of ['swap-pusher', 'tailboom-bars']) assert.ok(model(id).geometry.parts.some((q) => /tailboom/i.test(q.id)), `${id} tail boom`);
  const lb = model('low-boom'), rf = model('ref');
  const bz = (m) => m.geometry.parts.find((q) => q.id === 'boom-R').start[2] + m.cgDatum[2];
  assert.ok(Math.abs(bz(lb) - bz(rf) - 0.05) < 1e-9, 'booms 50 mm lower');
});
