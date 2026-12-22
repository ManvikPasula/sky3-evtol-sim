// Vehicle module tests: mass properties vs analytic results, preset build sanity, schema coverage.
import test from 'node:test';
import assert from 'node:assert/strict';
import { computeMassProperties, componentInertia, principalMoments } from '../src/vehicle/massprops.js';
import { buildVehicle, staticThrustToWeight, transportCheck } from '../src/vehicle/builder.js';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { PARAM_SCHEMA, SCHEMA_GROUPS, getByPath, setByPath, schemaFor } from '../src/vehicle/schema.js';

const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol * Math.max(1, Math.abs(b)), `${msg || ''} ${a} vs ${b}`);
const finite = (x) => typeof x === 'number' && Number.isFinite(x);
const flat = (J) => J.flat();

// ------------------------------------------------------------------------------------------ massprops
test('massprops: point masses (centre of gravity, parallel axis)', () => {
  const r = computeMassProperties([
    { mass: 2, pos: [1, 0, 0] },
    { mass: 2, pos: [-1, 0, 0] },
  ]);
  near(r.mass, 4, 1e-12);
  near(r.cg[0], 0, 1e-12);
  // two 2 kg points at x = +-1: Iyy = Izz = 4, Ixx = 0
  near(r.inertia[0][0], 0, 1e-12);
  near(r.inertia[1][1], 4, 1e-12);
  near(r.inertia[2][2], 4, 1e-12);
  const r2 = computeMassProperties([{ mass: 1, pos: [0, 0, 0] }, { mass: 3, pos: [4, 0, 0] }]);
  near(r2.cg[0], 3, 1e-12);
  near(r2.inertia[1][1], 1 * 9 + 3 * 1, 1e-12); // m1 d1² + m2 d2²
});

test('massprops: solid box about its centre', () => {
  const m = 3, [lx, ly, lz] = [0.4, 0.2, 0.1];
  const r = computeMassProperties([{ mass: m, pos: [0.3, -0.2, 0.1], shape: 'box', dims: [lx, ly, lz] }]);
  near(r.inertia[0][0], (m * (ly * ly + lz * lz)) / 12, 1e-12);
  near(r.inertia[1][1], (m * (lx * lx + lz * lz)) / 12, 1e-12);
  near(r.inertia[2][2], (m * (lx * lx + ly * ly)) / 12, 1e-12);
  for (const [i, j] of [[0, 1], [0, 2], [1, 2]]) near(r.inertia[i][j], 0, 1e-15);
});

test('massprops: solid cylinder, any axis, and thick tube', () => {
  const m = 2, R = 0.05, L = 0.6;
  for (const [ax, ia] of [['x', 0], ['y', 1], ['z', 2]]) {
    const J = componentInertia({ mass: m, shape: 'cylinder', radius: R, length: L, axis: ax });
    for (let i = 0; i < 3; i++) near(J[i][i], i === ia ? (m * R * R) / 2 : (m * (3 * R * R + L * L)) / 12, 1e-12);
  }
  const Jt = componentInertia({ mass: m, shape: 'cylinder', radius: R, innerRadius: 0.04, length: L, axis: 'x' });
  near(Jt[0][0], (m * (R * R + 0.04 * 0.04)) / 2, 1e-12);
  // diagonal axis: trace invariant (Ja + 2 Jt) and non-zero product of inertia
  const s = Math.SQRT1_2;
  const Jd = componentInertia({ mass: m, shape: 'cylinder', radius: R, length: L, axis: [s, s, 0] });
  const Ja = (m * R * R) / 2, Jtr = (m * (3 * R * R + L * L)) / 12;
  near(Jd[0][0] + Jd[1][1] + Jd[2][2], Ja + 2 * Jtr, 1e-12);
  near(Jd[0][1], (Ja - Jtr) * 0.5, 1e-12); // J = Jt E + (Ja - Jt) a aT
});

test('massprops: parallel-axis theorem against a direct point-mass integral', () => {
  // a box offset from the CG vs the same box discretised into 6x6x6 point masses
  const m = 1.2, dims = [0.3, 0.2, 0.1], pos = [0.5, 0.2, -0.1];
  const exact = computeMassProperties([{ mass: m, pos, shape: 'box', dims }, { mass: 1, pos: [-0.4, 0, 0] }]);
  const pts = [{ mass: 1, pos: [-0.4, 0, 0] }];
  const n = 6;
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) for (let k = 0; k < n; k++) {
    pts.push({ mass: m / n ** 3, pos: [pos[0] + dims[0] * ((i + 0.5) / n - 0.5), pos[1] + dims[1] * ((j + 0.5) / n - 0.5), pos[2] + dims[2] * ((k + 0.5) / n - 0.5)] });
  }
  const disc = computeMassProperties(pts);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) near(disc.inertia[i][j], exact.inertia[i][j], 0.01, `J[${i}][${j}]`);
  for (let i = 0; i < 3; i++) near(disc.cg[i], exact.cg[i], 1e-12);
});

test('massprops: symmetric assemblies have zero products of inertia; principal moments sorted', () => {
  const comps = [];
  for (const sx of [1, -1]) for (const sy of [1, -1]) for (const sz of [1, -1]) comps.push({ mass: 0.5, pos: [0.4 * sx, 0.3 * sy, 0.1 * sz], shape: 'box', dims: [0.1, 0.05, 0.02] });
  const r = computeMassProperties(comps);
  for (const [i, j] of [[0, 1], [0, 2], [1, 2]]) near(r.inertia[i][j], 0, 1e-14);
  const pm = principalMoments(r.inertia);
  assert.ok(pm[0] <= pm[1] && pm[1] <= pm[2]);
  near(pm[0] + pm[1] + pm[2], r.inertia[0][0] + r.inertia[1][1] + r.inertia[2][2], 1e-12);
  // physical: triangle inequality for principal moments
  assert.ok(pm[2] <= pm[0] + pm[1] + 1e-12);
});

// ------------------------------------------------------------------------------------------ presets
test('presets: seven presets with unique ids', () => {
  assert.equal(PRESETS.length, 7);
  assert.equal(new Set(PRESETS.map((p) => p.id)).size, 7);
});

for (const P of PRESETS) {
  test(`preset ${P.id}: build is finite and physically consistent`, () => {
    const m = buildVehicle(getPreset(P.id));
    const d = m.derived;
    assert.ok(finite(m.mass) && m.mass > 0);
    assert.ok(m.cgDatum.every(finite));
    assert.ok(flat(m.inertia).every(finite) && flat(m.inertiaInv).every(finite));
    // inertia tensor symmetric, positive definite
    for (const [i, j] of [[0, 1], [0, 2], [1, 2]]) near(m.inertia[i][j], m.inertia[j][i], 1e-12);
    assert.ok(principalMoments(m.inertia)[0] > 0);
    // left/right symmetry gives ~zero Ixy, Iyz
    near(m.inertia[0][1], 0, 1e-6);
    near(m.inertia[1][2], 0, 1e-6);
    // mass within +-15 % of the declared budget
    const budget = Object.values(P.massBudget).reduce((a, b) => a + b, 0);
    assert.ok(Math.abs(m.mass / budget - 1) <= 0.15, `mass ${m.mass} vs budget ${budget}`);
    // CG within the wing chord, static margin 5-25 % MAC
    assert.equal(d.cgWithinWing, true, 'CG within wing chord');
    assert.ok(d.staticMargin >= 0.05 && d.staticMargin <= 0.25, `static margin ${d.staticMargin}`);
    // T/W
    const tw = staticThrustToWeight(m);
    assert.ok(tw.TWbalanced >= 1.8 && d.TW >= 1.8, `T/W ${tw.TWbalanced}`);
    // transport
    const tc = transportCheck(m);
    assert.equal(tc.ok, true, JSON.stringify(tc.parts?.filter((q) => !q.fitsOpening)));
  });

  test(`preset ${P.id}: wing strip area = planform area, indices valid, symmetry`, () => {
    const m = buildVehicle(getPreset(P.id));
    // strip area
    const wingGroups = m.surfaces.filter((s) => s.group === 'wing' || s.group === 'rearwing');
    const stripArea = wingGroups.reduce((a, s) => a + s.strips.reduce((b, t) => b + t.area, 0), 0);
    near(stripArea, m.derived.wingArea, 1e-9, 'strip area');
    // servo indices
    const ns = m.servos.length, nr = m.rotors.length, nsurf = m.surfaces.length;
    for (const s of m.surfaces) {
      for (const f of s.flaps || []) {
        assert.ok(Number.isInteger(f.servo) && f.servo >= 0 && f.servo < ns, `${s.name} flap servo`);
        for (const k of f.strips) assert.ok(k >= 0 && k < s.strips.length);
      }
      if (s.tiltServo !== undefined && s.tiltServo !== -1 && s.tiltServo !== null) assert.ok(s.tiltServo >= 0 && s.tiltServo < ns);
    }
    for (const r of m.rotors) assert.ok(r.tiltServo === -1 || (r.tiltServo >= 0 && r.tiltServo < ns), `${r.name} tiltServo`);
    for (const sv of m.servos) {
      for (const i of sv.rotors) assert.ok(i >= 0 && i < nr);
      for (const i of sv.surfaces) assert.ok(i >= 0 && i < nsurf);
      assert.ok(sv.min < sv.max && sv.rate > 0 && sv.tau >= 0);
    }
    // left/right symmetry of rotors (hub y mirrored, same size & x)
    for (const r of m.rotors) {
      if (Math.abs(r.hub[1]) < 1e-9) continue;
      const mate = m.rotors.find((q) => q !== r && Math.abs(q.hub[1] + r.hub[1]) < 1e-6 && Math.abs(q.hub[0] - r.hub[0]) < 1e-6 && Math.abs(q.hub[2] - r.hub[2]) < 1e-6);
      assert.ok(mate, `${r.name} has a mirrored mate`);
      near(mate.D, r.D, 1e-12);
      assert.equal(mate.spin, -r.spin, 'mirrored rotors counter-rotate');
    }
    // surface strips mirrored
    for (const s of m.surfaces) {
      if (!/-R$/.test(s.name)) continue;
      const L = m.surfaces.find((q) => q.name === s.name.replace(/-R$/, '-L'));
      if (!L) continue;
      assert.equal(L.strips.length, s.strips.length);
      for (let i = 0; i < s.strips.length; i++) {
        near(L.strips[i].area, s.strips[i].area, 1e-9);
        near(L.strips[i].pos[1], -s.strips[i].pos[1], 1e-9);
      }
    }
    // net spin balance for even rotor counts
    if (nr % 2 === 0) assert.equal(m.rotors.reduce((a, r) => a + r.spin, 0), 0, 'sum of spins');
  });
}

// ------------------------------------------------------------------------------------------ direction of change
test('setByPath + rebuild: span, chord and battery change mass/CG/inertia in the right direction', () => {
  const base = buildVehicle(getPreset('tilt-2p2'));
  const mod = (path, v) => { const p = getPreset('tilt-2p2'); setByPath(p, path, v); return buildVehicle(p); };

  const wide = mod('wing.span', 2.9);
  assert.ok(wide.mass > base.mass, 'longer span adds structure mass');
  assert.ok(wide.inertia[0][0] > base.inertia[0][0], 'roll inertia grows with span');
  assert.ok(wide.derived.wingArea > base.derived.wingArea);

  const chord = mod('wing.rootChord', 0.40);
  assert.ok(chord.mass > base.mass && chord.derived.wingArea > base.derived.wingArea);

  const big = mod('battery.P', 5);
  assert.ok(big.mass > base.mass && big.derived.batteryWh > base.derived.batteryWh);
  assert.ok(big.cgDatum[0] < base.cgDatum[0], 'battery sits aft of the CG so more battery moves the CG aft');

  const aft = mod('battery.x', -0.45);
  near(aft.mass, base.mass, 1e-9);
  assert.ok(aft.cgDatum[0] < base.cgDatum[0], 'moving the battery aft moves the CG aft');
  assert.ok(Math.abs(aft.inertia[1][1] - base.inertia[1][1]) > 1e-4, 'pitch inertia responds to battery position');

  const heavy = mod('mass.payload', 3);
  const dm = heavy.mass - base.mass; // payload + its share of the wiring/misc mass fractions (6 %)
  assert.ok(dm >= 1.5 && dm <= 1.5 * 1.1, `dm ${dm}`);
});

// ------------------------------------------------------------------------------------------ path helpers
test('getByPath / setByPath incl. array indices', () => {
  const o = { a: { b: [{ c: 1 }, { c: 2 }] }, rotors: [{ prop: { D: 0.4 } }] };
  assert.equal(getByPath(o, 'a.b.1.c'), 2);
  assert.equal(getByPath(o, 'a.x.y'), undefined);
  assert.equal(getByPath(o, 'rotors.0.prop.D'), 0.4);
  assert.equal(setByPath(o, 'rotors.0.prop.D', 0.5), o);
  assert.equal(o.rotors[0].prop.D, 0.5);
  setByPath(o, 'n.list.2', 7);
  assert.ok(Array.isArray(o.n.list) && o.n.list.length === 3 && o.n.list[2] === 7);
});

// ------------------------------------------------------------------------------------------ schema
test('schema: shape, groups, uniqueness', () => {
  assert.ok(PARAM_SCHEMA.length > 100);
  const keys = new Set();
  for (const e of PARAM_SCHEMA) {
    assert.ok(!keys.has(e.key), `duplicate key ${e.key}`);
    keys.add(e.key);
    assert.ok(SCHEMA_GROUPS.includes(e.group) || e.group === 'Motor' || e.group === 'Transition', `group ${e.group} (${e.key})`);
    assert.ok(typeof e.label === 'string' && e.label && ['number', 'select', 'bool'].includes(e.type));
    if (e.type === 'number') assert.ok(e.min < e.max && e.step > 0, e.key);
    if (e.type === 'select') assert.ok(Array.isArray(e.options) && e.options.length > 1);
  }
  for (const g of ['Mission & Mass', 'Wing', 'Tail', 'Fuselage', 'Layout/Booms', 'Motor', 'Battery', 'Transition', 'Controller', 'Structure']) assert.ok(SCHEMA_GROUPS.includes(g));
});

for (const P of PRESETS) {
  test(`schema ${P.id}: every applicable entry is in range and survives min/max rebuilds`, () => {
    const entries = schemaFor(P);
    assert.ok(entries.length > 80, `only ${entries.length} entries`);
    // key coverage a student expects
    const keys = new Set(entries.map((e) => e.key));
    for (const k of ['mass.payload', 'battery.S', 'battery.P', 'battery.chemistry', 'wing.span', 'wing.rootChord', 'wing.tipChord', 'wing.panels', 'wing.incidence', 'fuselage.length', 'transition.vTrans', 'control.cruiseSpeed', 'structure.wingAreal']) {
      assert.ok(keys.has(k), `${P.id} lacks ${k}`);
    }
    assert.ok([...keys].some((k) => /^rotors\.\w+\.prop\.D$/.test(k)) && [...keys].some((k) => /\.motor\.Kv$/.test(k)));
    for (const e of entries) {
      const v = getByPath(P, e.key);
      if (e.type === 'number' || (e.type === 'select' && typeof v === 'number')) {
        assert.ok(finite(v) && v >= e.min - 1e-9 && v <= e.max + 1e-9, `${P.id} ${e.key}=${v} outside [${e.min}, ${e.max}]`);
      }
      const trials = e.type === 'bool' ? [false, true] : e.type === 'select' && typeof e.options[0] === 'string' ? e.options : [e.min, e.max];
      for (const x of trials) {
        const p = getPreset(P.id);
        setByPath(p, e.key, x);
        let m;
        try { m = buildVehicle(p); } catch (err) { assert.fail(`${P.id} ${e.key}=${x} threw: ${err.message}`); }
        assert.ok(finite(m.mass) && m.mass > 0, `${P.id} ${e.key}=${x} mass ${m.mass}`);
        assert.ok(flat(m.inertia).every(finite), `${P.id} ${e.key}=${x} inertia`);
        assert.ok(m.cgDatum.every(finite), `${P.id} ${e.key}=${x} cg`);
      }
    }
  });
}

test('schemaFor: only keys that exist in the preset (no tail boom on tilt-2p2, no rear wing on tilt-2p2)', () => {
  const k = new Set(schemaFor(getPreset('tilt-2p2')).map((e) => e.key));
  assert.ok(!k.has('tailBoom.diameter') && !k.has('rearWing.span') && !k.has('rotors.upper.prop.D'));
  assert.ok(k.has('booms.y') && k.has('rotors.tilt.prop.D') && k.has('rotors.lift.motor.Kv'));
  const kt = new Set(schemaFor(getPreset('tiltwing-tandem')).map((e) => e.key));
  assert.ok(kt.has('rearWing.span') && !kt.has('booms.y'));
});

// ------------------------------------------------------------------------------------------ washout, gear drag, downwash
test('wing washout: banded incidence decreases outboard, strips/flaps/area preserved, mass unchanged', () => {
  const p0 = getPreset('tailsitter-quad');
  p0.wing.washout = 0;
  const flatW = buildVehicle(p0);
  const p1 = getPreset('tailsitter-quad');
  p1.wing.washout = -3 * Math.PI / 180;
  const tw = buildVehicle(p1);
  const right = (m) => m.surfaces.filter((s) => s.group === 'wing' && /-R$/.test(s.name));
  const r0 = right(flatW), r1 = right(tw);
  assert.equal(r0.length, 1, 'untwisted wing is one surface per half');
  assert.ok(r1.length >= 2 && r1.length <= 1 + 3, `twist bands ${r1.length}`);
  const n = (list) => list.reduce((a, s) => a + s.strips.length, 0);
  const area = (list) => list.reduce((a, s) => a + s.strips.reduce((b, t) => b + t.area, 0), 0);
  const nFlap = (list) => list.reduce((a, s) => a + (s.flaps || []).reduce((b, f) => b + f.strips.length, 0), 0);
  assert.equal(n(r1), n(r0), 'same strips');
  near(area(r1), area(r0), 1e-12, 'same area');
  assert.equal(nFlap(r1), nFlap(r0), 'every elevon strip still mapped');
  // incidence: root band untwisted, outboard bands monotonically more nose-down, all within [washout, root]
  const inc = r1.map((s) => s.incidence - p1.wing.incidence);
  near(inc[0], 0, 1e-12, 'root band');
  for (let i = 1; i < inc.length; i++) {
    assert.ok(inc[i] < inc[i - 1] + 1e-12, `band ${i} not decreasing`);
    assert.ok(inc[i] >= p1.wing.washout - 1e-12 && inc[i] <= 0);
  }
  // twisting is aerodynamic only
  near(tw.mass, flatW.mass, 1e-12, 'mass');
  near(tw.cgDatum[0], flatW.cgDatum[0], 1e-12, 'cg');
});

test('gear.CdA: default legged-gear drag, scalar override scales the axes', () => {
  const base = buildVehicle(getPreset('tilt-2p2'));
  const g0 = base.bodies.find((b) => b.name === 'gear');
  assert.deepEqual(g0.CdA, [0.0025, 0.002, 0.001]);
  const p = getPreset('tilt-2p2');
  p.gear.CdA = 0.001;
  const g1 = buildVehicle(p).bodies.find((b) => b.name === 'gear');
  near(g1.CdA[0], 0.001, 1e-12);
  near(g1.CdA[1], 0.0008, 1e-12);
  near(g1.CdA[2], 0.0004, 1e-12);
  p.gear.CdA = [0.003, 0.002, 0.001];
  assert.deepEqual(buildVehicle(p).bodies.find((b) => b.name === 'gear').CdA, [0.003, 0.002, 0.001]);
});

test('downwash at aft surfaces: DATCOM gradient is positive, below the far-field bound, longer arm → less', () => {
  for (const P of PRESETS) {
    const m = buildVehicle(getPreset(P.id));
    const wingArea = m.surfaces.filter((s) => s.group === 'wing').reduce((a, s) => a + s.strips.reduce((b, t) => b + t.area, 0), 0);
    const AR = P.wing.span ** 2 / wingArea;
    for (const s of m.surfaces) {
      if (!s.downwash || s.group === 'wing') continue;
      const d = s.downwash;
      assert.ok(d.dEpsDAlpha > 0 && d.dEpsDAlpha <= 4 / AR, `${P.id} ${s.name} dε/dα ${d.dEpsDAlpha} (far-field bound ${4 / AR})`);
      assert.ok(d.eps0 >= 0 && d.eps0 < 5 * Math.PI / 180, `${P.id} ${s.name} ε0 ${d.eps0}`);
    }
  }
  const dEps = (m) => m.surfaces.find((s) => s.group === 'htail' && s.downwash).downwash.dEpsDAlpha;
  const p = getPreset('tilt-2p2');
  const short = dEps(buildVehicle(p));
  p.tail.x -= 0.3;
  assert.ok(dEps(buildVehicle(p)) < short, 'longer tail arm sees less downwash');
});

test('schema: optional folded-blade drag / ESC brake / battery thermal entries are absent by default and build at their limits when set', () => {
  const p0 = getPreset('tilt-2p2');
  const optional = ['rotors.tilt.prop.foldedCdA', 'rotors.tilt.escBrakeImax', 'rotors.tilt.motor.ImaxBrake', 'battery.cellCp', 'battery.packH', 'battery.packHA'];
  const present = new Set(schemaFor(p0).map((e) => e.key));
  for (const k of optional) {
    const e = PARAM_SCHEMA.find((x) => x.key === k);
    assert.ok(e && e.unit && e.min < e.max && e.help, k);
    assert.ok(!present.has(k) || getByPath(p0, k) !== undefined, k);
    for (const x of [e.min, e.max]) {
      const p = getPreset('tilt-2p2');
      setByPath(p, k, x);
      assert.ok(schemaFor(p).some((s) => s.key === k), `${k} applies once set`);
      const m = buildVehicle(p);
      assert.ok(Number.isFinite(m.mass) && m.mass > 0, `${k}=${x}`);
    }
  }
  assert.ok(!PARAM_SCHEMA.some((e) => /FOLD_REDUCTION/.test(e.help || '')));
});
