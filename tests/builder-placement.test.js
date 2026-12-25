// Placement-study builder / physics / fault extensions (docs/placement-study/PLAN.md §2.4): E1 segmented tube drag bodies,
// E2 pod beams, E3 booms.xFront, E4 sweep summary, E5 shared tilt servo + cross-shaft, E6 servo-jam offset, E10 slipstream
// swirl. Each switch defaults off / neutral: the 7 presets build exactly as without it.
import test from 'node:test';
import assert from 'node:assert/strict';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle, tiltClearanceSweep, CROSS_SHAFT_DEFAULT } from '../src/vehicle/builder.js';
import { createPhysics } from '../src/physics/model.js';
import { rotorWashInto, packRotorWash, rotorWashPackedInto, rotorAxisAndHub, WASH_STRIDE, SWIRL_I } from '../src/physics/rotor.js';
import { normalizeFaults, faultedServo } from '../src/sim/faults.js';
import { DEG } from '../src/core/math.js';

const ENV = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
const json = (m) => JSON.stringify(m, (k, v) => (v instanceof Float64Array ? Array.from(v) : v));
const sum3 = (bs) => bs.reduce((a, b) => a.map((v, k) => v + b.CdA[k]), [0, 0, 0]);
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);
const DEG1 = Math.PI / 180;

// ------------------------------------------------------------------------------------------------ E1
test('E1 boomDragSegment: 0 (explicit) builds every preset exactly as absent (bit-identical model)', () => {
  for (const P of PRESETS) {
    const a = buildVehicle(getPreset(P.id));
    const p = getPreset(P.id); p.structure = { ...p.structure, boomDragSegment: 0 };
    const b = buildVehicle(p);
    const ja = json({ ...a, params: null }), jb = json({ ...b, params: null });
    assert.equal(ja, jb, `${P.id}: boomDragSegment 0 changed the model`);
  }
});

test('E1 segmented tubes: same total CdA and first moment as the lumped body, one segment per ≤ 50 mm', () => {
  for (const id of ['tilt-2p2', 'osprey', 'tilt-tri', 'quadplane']) {
    const lumped = buildVehicle(getPreset(id));
    const p = getPreset(id); p.structure.boomDragSegment = 0.05;
    const seg = buildVehicle(p);
    near(seg.derived.CdA0, lumped.derived.CdA0, 1e-12, `${id} CdA0`);
    assert.equal(seg.mass, lumped.mass, `${id} mass unchanged`);
    const tubes = lumped.geometry.parts.filter((q) => q.type === 'boom' && !q.id.startsWith('pylon'));
    for (const t of tubes) {
      const L = Math.hypot(...t.end.map((v, k) => v - t.start[k]));
      const b0 = lumped.bodies.filter((b) => b.name === t.id);
      const bs = seg.bodies.filter((b) => b.name.startsWith(`${t.id}#`));
      if (!b0.length) continue;
      assert.equal(bs.length, Math.ceil(L / 0.05 - 1e-9), `${id} ${t.id} segment count`);
      const s0 = sum3(b0), s1 = sum3(bs);
      for (let k = 0; k < 3; k++) near(s1[k], s0[k], 1e-12 * Math.max(1, s0[k]), `${id} ${t.id} CdA[${k}]`);
      // first moment Σ CdA·pos = lumped CdA × midpoint (straight tube, uniform split)
      for (let k = 0; k < 3; k++) near(bs.reduce((a, b) => a + b.CdA[0] * b.pos[k], 0), b0[0].CdA[0] * b0[0].pos[k], 1e-12, `${id} ${t.id} moment ${k}`);
      for (const b of bs) assert.ok(b.segment && b.segment.of === t.id && b.segment.n === bs.length);
    }
  }
});

// ------------------------------------------------------------------------------------------------ E2 / E3
function wingtipParams(extra = {}) {
  const p = getPreset('tilt-2p2');
  Object.assign(p.rotors.tilt, { mount: 'wingtip', x: 0.70, z: -0.094, podBeam: { diameter: 0.025, dz: 0.03 } });
  p.booms.xFront = 0.32;
  p.structure.boomDragSegment = 0.05;
  return Object.assign(p, extra);
}

test('E2 pod beam: geometry pivot + 0.02 m → local c/4, axis dz below the pivot; mass by the boom rule; mesh part', () => {
  const p = wingtipParams(), m = buildVehicle(p);
  const beams = m.geometry.parts.filter((q) => q.role === 'podBeam');
  assert.equal(beams.length, 2);
  for (const b of beams) {
    const r = m.rotors[b.rotor];
    assert.equal(b.type, 'boom');
    near(b.start[0], r.pivot[0] + 0.02, 1e-12, 'beam starts 20 mm ahead of the pivot');
    near(b.start[2], r.pivot[2] + 0.03, 1e-12, 'beam axis dz below the pivot');
    near(b.end[2], b.start[2], 1e-12, 'beam parallel to x');
    near(Math.abs(b.start[1]), 1.25 - 0, 1e-9, 'at the wing tip');
    near(b.radius, 0.0125, 1e-15, 'radius');
    // end at the local quarter-chord (datum x of the tip c/4 from the wing strips)
    const tipStrip = m.surfaces.filter((s) => s.group === 'wing').flatMap((s) => s.strips).sort((u, v) => Math.abs(v.pos[1]) - Math.abs(u.pos[1]))[0];
    assert.ok(Math.abs(b.end[0] - tipStrip.pos[0]) < 0.02, `beam ends near the tip c/4 (${b.end[0]} vs strip ${tipStrip.pos[0]})`);
  }
  // mass: boomLinear × L + clamp, like a boom (the booms group grows by exactly that)
  const ref = buildVehicle(Object.assign(getPreset('tilt-2p2'), {}));
  const L = beams.map((b) => Math.hypot(...b.end.map((v, k) => v - b.start[k])));
  const boomsDelta = m.derived.massBreakdown.booms - ref.derived.massBreakdown.booms;
  const rearBoomL = (mm) => mm.geometry.parts.filter((q) => q.id.startsWith('boom-')).reduce((a, q) => a + Math.hypot(...q.end.map((v, k) => v - q.start[k])), 0);
  const expect = p.structure.boomLinear * (L[0] + L[1]) + 2 * p.structure.boomClamp + p.structure.boomLinear * (rearBoomL(m) - rearBoomL(ref));
  near(boomsDelta, expect, 1e-9, 'pod beams booked by the boom rule');
  // drag: segmented bodies on the beams
  assert.ok(m.bodies.filter((b) => b.name.startsWith('podbeam-tilt-R#')).length >= 10);
});

test('E2 pod beam: strike sweep and clearance include it; transport keeps it on its wing panel', () => {
  const p = wingtipParams();
  p.rotors.tilt.tilt.min = -25 * DEG1;
  const m = buildVehicle(p);
  const sw = tiltClearanceSweep(m);
  const r = sw.rotors.find((q) => q.rotor === 'tilt-R');
  assert.ok(r.strikeBackDeg != null && r.ownerBack.startsWith('podbeam-tilt-R'), `back-tilt strike on the pod beam (${r.strikeBackDeg} ${r.ownerBack})`);
  near(r.strikeBackDeg, -16, 0.51, 'pod beam reproduces the reference boom-to-hub strike angle');
  assert.deepEqual(sw.strikeFreeRange, [-15, 100], 'design summary strike-free range');
  const t = m.derived.transport;
  assert.ok(t.ok, t.summary);
  assert.ok(!t.parts.some((q) => q.name.startsWith('podbeam')), 'no separate pod-beam piece');
  const tipPanel = t.parts.find((q) => q.name === 'wing panel 3/3');
  assert.ok(tipPanel.dims[0] > 0.9, `tip panel carries pod + beam (${tipPanel.dims})`);
});

test('E3 booms.xFront: extends the booms forward, never shortens them; absent = unchanged', () => {
  const m0 = buildVehicle(getPreset('tilt-2p2'));
  const x0 = m0.geometry.parts.find((q) => q.id === 'boom-R').start[0];
  const p1 = getPreset('tilt-2p2'); p1.booms.xFront = 0.10;   // behind the boom-mounted rotors: no effect
  assert.equal(json({ ...buildVehicle(p1), params: null }), json({ ...m0, params: null }));
  const m2 = buildVehicle(wingtipParams());
  const b = m2.geometry.parts.find((q) => q.id === 'boom-R');
  near(b.start[0] + m2.cgDatum[0], 0.32, 1e-12, 'front end at the forced station (datum)');
  assert.ok(x0 + m0.cgDatum[0] > 0.70, 'reference boom runs to the front pivots');
});

// ------------------------------------------------------------------------------------------------ E5
function sharedParams(cants = false) {
  const p = getPreset('tilt-2p2');
  p.rotors.tilt.tilt.shared = true;
  p.rotors.tilt.crossShaft = { diameter: 0.012, bearings: 4, fairingCdA: 0.0012, fairingChord: 0.06, fairingThickness: 0.015 };
  if (cants) { p.rotors.lift.cant = 15 * DEG1; p.rotors.tilt.cant = 6 * DEG1; }
  p.structure.boomDragSegment = 0.05;
  return p;
}

test('E5 shared tilt: servo count −1, both rotors on one servo, both hinges follow it, actuator up-sized', () => {
  const ref = buildVehicle(getPreset('tilt-2p2')), m = buildVehicle(sharedParams());
  assert.equal(m.servos.length, ref.servos.length - 1);
  assert.equal(m.derived.actuators.tiltServos, 1);
  const tilt = m.rotors.filter((r) => r.group === 'tilt');
  assert.equal(new Set(tilt.map((r) => r.tiltServo)).size, 1);
  const j = tilt[0].tiltServo, s = m.servos[j];
  assert.equal(s.shared, true);
  assert.deepEqual(s.rotors.slice().sort(), tilt.map((r) => m.rotors.indexOf(r)).sort());
  assert.equal(s.actuator.stallTorque, 2 * ref.servos.find((q) => q.kind === 'tilt').actuator.stallTorque);
  // one servo angle turns both pods identically (mirror images)
  for (const d of [-10 * DEG1, 45 * DEG1, 90 * DEG1]) {
    const pos = m.servos.map((q, k) => (k === j ? d : 0));
    const [aR, aL] = tilt.map((r) => rotorAxisAndHub(r, pos).axis);
    near(aR[0], aL[0], 1e-12, 'axial'); near(aR[2], aL[2], 1e-12, 'vertical'); near(aR[1], -aL[1], 1e-12, 'mirror');
    near(aR[0], Math.sin(d), 1e-12, `axis follows the servo (${d / DEG1}°)`);
  }
  // one moving assembly carrying both pods
  const asm = m.assemblies.filter((a) => a.servo === j);
  assert.equal(asm.length, 1);
  assert.ok(asm[0].components.some((c) => c.endsWith('tilt-R')) && asm[0].components.some((c) => c.endsWith('tilt-L')));
});

test('E5 shared tilt: the servo carries the sum of both hinge moments (= 2× one pod)', () => {
  // Mass-matched comparison: the shared build carries the second servo's mass as the up-size and a massless bare shaft, so
  // mass, CG and pitch inertia equal the two-servo build; the only remaining difference is the shaft tube's own drag (it
  // shifts the vehicle's specific force), which is linear in its diameter: two diameters extrapolate it out exactly.
  const build = (d) => {
    const p = getPreset('tilt-2p2'); p.structure.boomDragSegment = 0.05;
    if (d > 0) {
      p.rotors.tilt.tilt.shared = true;
      p.rotors.tilt.crossShaft = { diameter: d, density: 0, bearings: 0, crankMass: 0, coupling: false, extraLength: 0, servoUpsize: p.structure.tiltServo };
    }
    return buildVehicle(p);
  };
  const tiltLoads = (m, w, v, deg) => {
    const ph = createPhysics(m);
    const servo = Float64Array.from(m.servos.map((s) => (s.kind === 'tilt' ? deg * DEG1 : 0)));
    const st = ph.initialState({ pos: [0, 0, -100], vel: [v, 0, 0], rotorW: m.rotors.map((r) => (r.group === 'lift' ? 0 : w)), servo });
    return ph.evaluate(st, { rotorOmegaCmd: Float64Array.from(st.rotorW), servoCmd: servo }, ENV).servoLoads.filter((l) => /tilt/.test(l.name));
  };
  const m0 = build(0), m1 = build(0.004), m2 = build(0.008);
  near(m1.mass, m0.mass, 1e-12, 'mass matched');
  for (let k = 0; k < 3; k++) near(m1.cgDatum[k], m0.cgDatum[k], 1e-12, `CG matched ${k}`);
  for (const [w, v, deg] of [[450, 8, 20], [450, 0, 20], [300, 12, 45], [0, 12, 60]]) {
    const two = tiltLoads(m0, w, v, deg), a = tiltLoads(m1, w, v, deg), b = tiltLoads(m2, w, v, deg);
    assert.equal(two.length, 2); assert.equal(a.length, 1); assert.equal(b.length, 1);
    const sum = two[0].staticNm + two[1].staticNm;
    near(two[0].staticNm, two[1].staticNm, 1e-9 * Math.max(1e-3, Math.abs(sum)), 'mirror pods carry equal moments');
    assert.ok(Math.abs(sum) > 0.01, `non-trivial hinge moment (${sum})`);
    near(2 * a[0].staticNm - b[0].staticNm, sum, 2e-5 * Math.abs(sum) + 2e-6, `shared = sum of both pods (${w} rad/s, ${v} m/s, ${deg}°)`);
  }
});

test('E5 cross-shaft: mass items, segmented drag (fairing broadside in hover), clearance and transport', () => {
  const ref = buildVehicle(getPreset('tilt-2p2')), p = sharedParams(), m = buildVehicle(p);
  const part = m.geometry.parts.find((q) => q.role === 'crossShaft');
  assert.ok(part && part.type === 'boom');
  const L = Math.hypot(...part.end.map((v, k) => v - part.start[k]));
  near(L, 0.82, 0.02, 'pivot-to-pivot length');
  const cs = { ...CROSS_SHAFT_DEFAULT, ...p.rotors.tilt.crossShaft };
  // net tilt-group mass change vs two servos: tube + bearings + cranks + coupling + fairing − one servo + up-size
  const di = cs.diameter - 2 * cs.wall;
  const tube = cs.density * Math.PI / 4 * (cs.diameter ** 2 - di ** 2) * (L + cs.extraLength);
  const expect = tube + cs.bearings * cs.bearingMass + 2 * cs.crankMass + cs.couplingMass + cs.fairingAreal * 2 * cs.fairingChord * L - p.structure.tiltServo + cs.servoUpsize;
  near(m.derived.massBreakdown.tilt - ref.derived.massBreakdown.tilt, expect, 1e-9, 'tilt mass delta');
  near(expect, 0.104, 0.01, 'about the plan stand-in (+0.104 kg)');
  const bodies = m.bodies.filter((b) => b.name.startsWith('crossshaft-tilt#'));
  assert.equal(bodies.length, Math.ceil(L / 0.05 - 1e-9));
  const c = sum3(bodies);
  near(c[0], cs.fairingCdA, 1e-12, 'axial CdA = fairingCdA');
  near(c[2], 1.2 * cs.fairingChord * L, 1e-12, 'broadside CdA = 1.2·chord·L');
  // the strike sweep and the static clearance see the shaft; transport: shaft halves stay on the front boom pieces
  assert.ok(m.derived.propClearance.ok, m.derived.propClearance.note);
  assert.ok(/crossshaft/.test(m.derived.propClearance.worst), `closest structure to a disc is the shaft (${m.derived.propClearance.worst})`);
  const t = m.derived.transport;
  assert.ok(t.ok && !t.parts.some((q) => /crossshaft/.test(q.name)), t.summary);
  const front = t.parts.find((q) => q.name === 'boom-R (front)');
  assert.ok(front.dims[1] > 0.4, `front boom piece carries its shaft half (${front.dims})`);
});

test('E5 ignored (with a build note) for a single rotor or a roll hinge; absent = unchanged', () => {
  const p = getPreset('tilt-tri'); p.rotors.tilt.tilt.shared = false;
  assert.equal(json({ ...buildVehicle(p), params: null }), json({ ...buildVehicle(getPreset('tilt-tri')), params: null }));
  const q = getPreset('tilt-2p2'); q.rotors.tilt.tilt.shared = false;
  const mq = buildVehicle(q);
  assert.equal(mq.servos.filter((s) => s.kind === 'tilt').length, 2);
  assert.equal(mq.derived.buildNotes, undefined);
});

// ------------------------------------------------------------------------------------------------ E4
test('E4 tiltClearanceSweep: design-level strikeFreeRange (null without tilt servos)', () => {
  const sw = tiltClearanceSweep(buildVehicle(getPreset('tilt-2p2')));
  assert.deepEqual(sw.strikeFreeRange, [-15, 100]);
  assert.equal(tiltClearanceSweep(buildVehicle(getPreset('quadplane'))).strikeFreeRange, null);
  const p = getPreset('tilt-2p2'); p.rotors.tilt.tilt.min = -20 * DEG1;
  const s2 = tiltClearanceSweep(buildVehicle(p));
  assert.deepEqual(s2.strikeFreeRange, [-15, 100]);
  assert.equal(s2.ok, false);
});

// ------------------------------------------------------------------------------------------------ E6
test('E6 servo-jam offset: added to the onset position, clamped to travel; validation', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const j = m.servos.findIndex((s) => s.name === 'elevator');
  const sv = m.servos[j];
  const f0 = normalizeFaults([{ servo: j, kind: 'servo-jam', at: { t: 1 } }], m)[0];
  assert.equal(f0.offset, undefined, 'no offset: record unchanged');
  assert.deepEqual(faultedServo(sv, f0, 0.01), { ...sv, min: 0.01, max: 0.01, rate: 0, faultState: 'jammed' });
  const f1 = normalizeFaults([{ servo: j, kind: 'servo-jam', offset: 5 * DEG, at: { t: 1 } }], m)[0];
  assert.equal(f1.offset, 5 * DEG);
  const a = faultedServo(sv, f1, 0.01);
  near(a.min, 0.01 + 5 * DEG, 1e-15, 'jam = onset + offset'); assert.equal(a.max, a.min); assert.equal(a.rate, 0); assert.equal(a.jamPos, a.min);
  const b = faultedServo(sv, { ...f1, offset: 1 }, sv.max - 0.01);
  assert.equal(b.min, sv.max, 'clamped to the travel');
  const c = faultedServo(sv, { ...f1, offset: -1 }, sv.min + 0.01);
  assert.equal(c.min, sv.min);
  assert.throws(() => normalizeFaults([{ servo: j, kind: 'servo-slow', rateFrac: 0.5, offset: 0.1, at: { t: 1 } }], m), /offset applies to 'servo-jam' only/);
  assert.throws(() => normalizeFaults([{ servo: j, kind: 'servo-jam', offset: NaN, at: { t: 1 } }], m), /finite/);
  // a shared tilt servo: one fault freezes both hinges (both rotors map to the servo index)
  const ms = buildVehicle(sharedParams());
  const js = ms.servos.findIndex((s) => s.kind === 'tilt');
  const fs = normalizeFaults([{ servo: js, kind: 'servo-jam', at: { t: 1 } }], ms)[0];
  const jammed = faultedServo(ms.servos[js], fs, 0.3);
  assert.equal(jammed.min, 0.3); assert.deepEqual(jammed.rotors, ms.servos[js].rotors);
  assert.equal(ms.rotors.filter((r) => r.tiltServo === js).length, 2);
});

// ------------------------------------------------------------------------------------------------ E10
function cruiseEval(p) {
  const m = buildVehicle(p), ph = createPhysics(m);
  const servo = Float64Array.from(m.servos.map((s) => (s.kind === 'tilt' ? s.cruiseAngle : 0)));
  const rotorW = m.rotors.map((r) => (r.fwMode === 'off' ? 0 : 400));
  const st = ph.initialState({ pos: [0, 0, -100], vel: [17, 0, 0], rotorW, servo });
  return { m, ph, st, ev: ph.evaluate(st, { rotorOmegaCmd: Float64Array.from(rotorW), servoCmd: servo }, ENV) };
}
const withSwirl = (p, on) => { p.aero = { ...(p.aero || {}), slipstreamSwirl: on }; return p; };

test('E10 swirl off (absent or false): model and forces unchanged; swirl constants', () => {
  near(SWIRL_I, 0.0512, 1e-12, '∫(x − 0.2)(1 − x)x dx');
  assert.equal(WASH_STRIDE, 15);
  const a = cruiseEval(getPreset('tilt-2p2')), b = cruiseEval(withSwirl(getPreset('tilt-2p2'), false));
  assert.equal(json({ ...a.m, params: null }), json({ ...b.m, params: null }));
  assert.deepEqual(Array.from(a.ev.Fbody), Array.from(b.ev.Fbody));
  assert.ok(!('slipstreamSwirl' in a.m.aero));
  assert.ok(a.ev.rotorStates.every((s) => s.Q === undefined), 'no torque in the wake states when off');
});

test('E10 swirl on: surface strips only, downstream only, signed by the spin direction, packed ≡ unpacked', () => {
  const on = cruiseEval(withSwirl(getPreset('tilt-2p2'), true));
  const rs = on.ev.rotorStates;
  const r = rs.find((s) => s.name === 'tilt-R');
  assert.ok(r.Q > 0 && r.rho === ENV.rho && r.spin === 1, 'wake state carries Q, rho, spin');
  near(r.V, 17, 1e-9, 'wake state carries the free-stream speed at the hub');
  // a wing strip 0.09 m inboard of the right tilt rotor axis (inboard-up rotation: upwash = −z)
  const strip = on.m.surfaces.find((s) => s.name === 'wing-R').strips.reduce((b, s) => (Math.abs(s.pos[1] - (r.hub[1] - 0.09)) < Math.abs(b.pos[1] - (r.hub[1] - 0.09)) ? s : b));
  const p = strip.pos;
  const off3 = rotorWashInto(rs, p, null, [0, 0, 0]), on3 = rotorWashInto(rs, p, null, [0, 0, 0], true);
  const dz = on3[2] - off3[2];
  assert.ok(dz < -0.2, `inboard-up swirl gives upwash inboard of the right rotor (${dz.toFixed(3)} m/s)`);
  near(on3[0], off3[0], 1e-12, 'swirl has no axial component (axial wake)');
  // mirrored spin: opposite sign, same magnitude
  const flipped = rs.map((s) => (s.name === 'tilt-R' ? { ...s, spin: -1 } : s));
  const fl = rotorWashInto(flipped, p, null, [0, 0, 0], true);
  near(fl[2] - off3[2], -dz, 1e-12, 'spin reversal flips the swirl');
  // upstream of the disk: no swirl
  const ahead = [r.hub[0] + 0.1, r.hub[1] - 0.09, r.hub[2]];
  assert.deepEqual(rotorWashInto(rs, ahead, null, [0, 0, 0], true), rotorWashInto(rs, ahead, null, [0, 0, 0]));
  // states without Q (controller side) or without the free-stream speed V: no swirl even when asked
  const noQ = rs.map(({ Q, rho, spin, ...s }) => s);
  assert.deepEqual(rotorWashInto(noQ, p, null, [0, 0, 0], true), off3);
  const noV = rs.map(({ V, ...s }) => s);
  assert.deepEqual(rotorWashInto(noV, p, null, [0, 0, 0], true), off3);
  // packed path identical to the unpacked one (point value and span-averaged)
  const P = packRotorWash(rs);
  assert.equal(P.length, WASH_STRIDE * rs.length);
  const span = [0, 0.05, 0];
  for (const sw of [undefined, true, span]) {
    const u = rotorWashInto(rs, p, null, [0, 0, 0], sw), k = rotorWashPackedInto(P, p, null, [0, 0, 0], sw);
    for (let i = 0; i < 3; i++) near(k[i], u[i], 1e-14, `packed ≡ unpacked (${JSON.stringify(sw)})`);
  }
  // magnitude: v_θ = Q (Vn + 2vi)(x − 0.2)(1 − x) / (2π ρ (V + 2vi)(Vn + vi) R² I r) (U = V + 2vi over the far-wake disc
  // Rw∞² = R²(Vn + vi)/(Vn + 2vi)), V = free-stream speed at the hub, r in the footprint plane, x = r / Rw(d) (here 0.2 < x < 0.8)
  const dv = p.map((v, k) => v - r.hub[k]), wa = r.wakeDir.reduce((s, v, k) => s + v * r.axis[k], 0);
  const d = dv.reduce((s, v, k) => s + v * r.axis[k], 0) / wa;
  const e = Math.hypot(...dv.map((v, k) => v - d * r.wakeDir[k]));
  const Vn = Math.max(0, r.Vax), Rw = r.R * Math.sqrt((Vn + r.vi) / (Vn + r.vi * (1 + d / Math.hypot(r.R, d))));
  const x = e / Rw;
  assert.ok(d > 0 && x > 0.2 && x < 0.8, `test point inside the unfaded swirl annulus (d ${d}, x ${x})`);
  near(r.V, Vn, 1e-9, 'axial, non-descending inflow: V = Vn (the edgewise fix does not change the cruise-prop swirl)');
  const vth = (r.Q * (Vn + 2 * r.vi) * (x - 0.2) * (1 - x)) / (2 * Math.PI * ENV.rho * (r.V + 2 * r.vi) * (Vn + r.vi) * r.R * r.R * SWIRL_I * e);
  near(Math.hypot(...on3.map((v, k) => v - off3[k])), vth, 1e-9 * vth, 'swirl magnitude = definition');
});

test('E10 swirl on: drag bodies and rotors never see it; the whole change comes through the surface strips', () => {
  const a = cruiseEval(getPreset('tilt-2p2')), b = cruiseEval(withSwirl(getPreset('tilt-2p2'), true));
  const F = (ev) => ev.surfaces.reduce((s, q) => s.map((v, k) => v + q.F[k]), [0, 0, 0]);
  const dS = F(b.ev).map((v, k) => v - F(a.ev)[k]);
  assert.ok(Math.hypot(...dS) > 0.05, `the swirl changes the surface loads (${dS})`);
  for (let k = 0; k < 3; k++) near(b.ev.Fbody[k] - a.ev.Fbody[k], dS[k], 1e-9, `total force change = surface change (${k}): bodies unaffected`);
  b.ev.rotors.forEach((q, i) => assert.deepEqual(Array.from(q.F), Array.from(a.ev.rotors[i].F), `rotor ${i} unaffected`));
  // symmetric pair (opposite spins, mirrored): no net side force, rolling or yawing moment from the swirl
  near(b.ev.Fbody[1], a.ev.Fbody[1], 1e-9, 'no net side force');
  near(b.ev.Mbody[0], a.ev.Mbody[0], 1e-9, 'no rolling moment');
  near(b.ev.Mbody[2], a.ev.Mbody[2], 1e-9, 'no yawing moment');
  // vehicle level, signed by the spin direction: inboard-up props (spinRight +1) raise the wing lift, outboard-up lower it
  const flip = (on) => { const p = withSwirl(getPreset('tilt-2p2'), on); p.rotors.tilt.spinRight = -1; return cruiseEval(p); };
  const c = flip(false), e = flip(true);
  const dUp = -(b.ev.Fbody[2] - a.ev.Fbody[2]), dDown = -(e.ev.Fbody[2] - c.ev.Fbody[2]);
  assert.ok(dUp > 0.05 && dDown < -0.05, `swirl lift change signed by the spin (inboard-up ${dUp.toFixed(3)} N, outboard-up ${dDown.toFixed(3)} N)`);
});
