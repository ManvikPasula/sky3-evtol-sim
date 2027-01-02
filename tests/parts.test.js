import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';
import { importParts, exportDroneCom, partsFromJson, applyParts, guessRole, sensorMountsFromModel } from '../src/vehicle/parts.js';
import { componentInertia, computeMassProperties } from '../src/vehicle/massprops.js';
import { SensorSuite } from '../src/sensors/suite.js';

const maxDiff = (a, b) => Math.max(...a.flat().map((v, i) => Math.abs(v - b.flat()[i])));
const kit = JSON.parse(fs.readFileSync(new URL('../examples/parts/tilt-2p2-autonomy-kit.drone-com.json', import.meta.url), 'utf8'));

test('drone-com → sim frame and units', () => {
  const doc = { components: [{ name: 'thing', mass: 500, pos: [100, 20, 30], size: [100, 50, 20], shape: 'box' }] };
  const { items } = importParts(doc, { origin: [10, 0, 0] });
  assert.equal(items.length, 1);
  const it = items[0];
  assert.equal(it.mass, 0.5);
  assert.deepEqual(it.pos.map((v) => +v.toFixed(6)), [0.09, -0.02, -0.03]);   // x fwd, y left → right, z up → down
  // box inertia: Ixx = m(ly²+lz²)/12 (kg·m²)
  assert.ok(Math.abs(it.inertia[0][0] - (0.5 * (0.05 ** 2 + 0.02 ** 2)) / 12) < 1e-12);
  assert.ok(Math.abs(it.inertia[2][2] - (0.5 * (0.1 ** 2 + 0.05 ** 2)) / 12) < 1e-12);
  assert.equal(it.role, 'structure');
});

test('rotated parts and explicit CAD tensors transform as T I Tᵀ', () => {
  // a long thin rod along drone-com x, rotated 90° about z → along y; Iyy becomes small
  const rod = { name: 'rod', mass: 100, pos: [0, 0, 0], size: [400, 10, 10], shape: 'box', rot: [0, 0, 90] };
  const [r] = importParts({ components: [rod] }).items;
  assert.ok(r.inertia[1][1] < r.inertia[0][0] / 100);
  // products of inertia flip sign with y and z (T = diag(1, −1, −1)): Ixy → −Ixy, Ixz → −Ixz, Iyz → Iyz
  const [p] = importParts({ components: [{ name: 'p', mass: 1, pos: [0, 0, 0], size: [1, 1, 1], inertia: { xx: 3e6, yy: 4e6, zz: 5e6, xy: 1e5, xz: 2e5, yz: 3e5 } }] }).items;
  assert.ok(Math.abs(p.inertia[0][1] + 1e-4) < 1e-12 && Math.abs(p.inertia[0][2] + 2e-4) < 1e-12 && Math.abs(p.inertia[1][2] - 3e-4) < 1e-12);
  assert.deepEqual(componentInertia({ ...p }), p.inertia);
  assert.throws(() => componentInertia({ name: 'bad', mass: 1, shape: 'inertia', inertia: [[1, 0], [0, 1]] }), /3×3/);
});

test('round trip: sim vehicle → drone-com → sim reproduces mass, CG, inertia and tilt assemblies', () => {
  for (const id of ['tilt-2p2', 'tiltwing-tandem', 'quadplane']) {
    const base = buildVehicle(getPreset(id));
    const doc = JSON.parse(JSON.stringify(exportDroneCom(base)));   // through JSON, as a saved file
    assert.equal(doc.format, 'drone-com');
    const m = buildVehicle({ ...getPreset(id), parts: importParts(doc, { replaceGroups: ['*'] }) });
    assert.ok(Math.abs(m.mass - base.mass) < 1e-4, `${id} mass`);
    assert.ok(maxDiff([m.cgDatum], [base.cgDatum]) < 1e-5, `${id} CG`);
    assert.ok(maxDiff(m.inertia, base.inertia) < 1e-4, `${id} inertia`);
    assert.equal(m.assemblies.length, base.assemblies.length, `${id} assemblies`);
    m.assemblies.forEach((a, i) => assert.ok(Math.abs(a.mass - base.assemblies[i].mass) < 1e-5));
    assert.ok(!m.components.some((c) => c.group === 'wiringMisc' && !c.cad), `${id}: '*' drops the generated wiring allowance`);
  }
});

test('replaceGroups swaps generated items for CAD parts; CG moves by the first-moment change', () => {
  const p = getPreset('tilt-2p2');
  const base = buildVehicle(p);
  const parts = importParts(kit);
  assert.deepEqual(parts.replaceGroups, ['battery', 'payload', 'avionics']);
  const m = buildVehicle({ ...p, parts });
  for (const g of ['battery', 'payload', 'avionics']) assert.ok(m.components.filter((c) => c.group === g).every((c) => c.cad), g);
  assert.equal(m.components.filter((c) => c.cad).length, kit.components.length);
  // mass matches a direct sum (wiring/misc allowance kept as a fraction of the rest)
  const sumCad = kit.components.reduce((s, c) => s + c.mass / 1000, 0);
  const keep = base.components.filter((c) => !['battery', 'payload', 'avionics', 'wiringMisc'].includes(c.group));
  const keepMass = keep.reduce((s, c) => s + c.mass, 0);
  const wm = base.components.find((c) => c.group === 'wiringMisc');
  const frac = wm.mass / (base.mass);
  assert.ok(Math.abs(m.mass - (keepMass + sumCad) / (1 - frac)) < 1e-3, `${m.mass}`);
  // a no-replace import just adds mass
  const extra = { items: [{ name: 'camera', mass: 0.3, pos: [0.5, 0, 0.1], shape: 'point' }] };
  const m3 = buildVehicle({ ...p, parts: extra });
  assert.ok(m3.mass > base.mass + 0.3 && m3.cgDatum[0] > base.cgDatum[0]);
  // the 3-D view gets a box per CAD part, and the battery box follows the CAD pack
  assert.ok(m.geometry.parts.some((q) => q.cad && /Jetson/.test(q.label)));
  const bb = m.geometry.parts.find((q) => q.id === 'box-battery');
  assert.ok(Math.abs(bb.size[0] - 0.14) < 1e-9);
});

test('tiltServo by name joins the tilt assembly; unknown servo names are rejected', () => {
  const p = getPreset('tilt-2p2');
  const base = buildVehicle(p);
  const servo = base.servos.find((s) => s.kind === 'tilt' || /tilt/.test(s.name)).name;
  const parts = { items: [{ name: 'pod camera', mass: 0.05, pos: [0.3, 0.4, 0], shape: 'point', tiltServo: servo }] };
  const m = buildVehicle({ ...p, parts });
  const a = m.assemblies.find((x) => x.name === servo);
  assert.ok(a.components.includes('pod camera'));
  assert.ok(Math.abs(a.mass - (base.assemblies.find((x) => x.name === servo).mass + 0.05)) < 1e-9);
  assert.throws(() => buildVehicle({ ...p, parts: { items: [{ name: 'x', mass: 0.1, pos: [0, 0, 0], tiltServo: 'nope' }] } }), /not a tilt servo/);
  // a surface servo or an out-of-range index is not a tilt assembly either
  assert.throws(() => buildVehicle({ ...p, parts: { items: [{ name: 'x', mass: 0.1, pos: [0, 0, 0], tiltServo: 'aileron-L' }] } }), /not a tilt servo/);
  assert.throws(() => buildVehicle({ ...p, parts: { items: [{ name: 'x', mass: 0.1, pos: [0, 0, 0], tiltServo: 99 }] } }), /not a tilt servo/);
  assert.throws(() => applyParts([], { items: [{ name: 'x', mass: 0.1, pos: [0, 0] }] }), /pos must be/);
});

test('roles: name guesses, sensor mounts and SensorSuite offsets come from CAD', () => {
  assert.equal(guessRole('Here3 GPS'), 'gnss');
  assert.equal(guessRole('6S LiPo pack'), 'battery');
  assert.equal(guessRole('T-Motor MN501 motor'), 'motor');
  assert.equal(guessRole('Pixhawk Cube Orange'), 'avionics');
  const m = buildVehicle({ ...getPreset('tilt-2p2'), parts: importParts(kit) });
  const mounts = sensorMountsFromModel(m);
  assert.ok(mounts.imu && mounts.gnss && mounts.mag && mounts.range);
  const suite = new SensorSuite(m, { profile: 'ideal', seed: 1 });
  const d = suite.describe();
  assert.deepEqual(d.offsets.gnss, mounts.gnss);
  assert.deepEqual(d.offsets.imu, mounts.imu);
  assert.ok(mounts.gnss[2] < mounts.imu[2] - 0.05, 'GNSS on the mast above the IMU');
});

test('sky3-parts format passes through; unknown formats are rejected', () => {
  const sp = partsFromJson({ format: 'sky3-parts', items: [{ name: 'a', mass: 0.1, pos: [0, 0, 0] }] });
  assert.deepEqual(sp.replaceGroups, []);
  assert.throws(() => partsFromJson({ format: 'stl' }), /unknown file format/);
  const off = importParts({ components: [{ name: 'a', mass: 10, pos: [0, 0, 0], on: false }, { name: 'b', mass: 0, pos: [0, 0, 0] }] });
  assert.equal(off.items.length, 0);
  // the exported document's CG (drone-com axes) is the model CG
  const base = buildVehicle(getPreset('tilt-2p2'));
  const doc = exportDroneCom(base);
  const comps = doc.components.map((c) => ({ mass: c.mass, pos: c.pos, shape: 'point' }));
  const mp = computeMassProperties(comps);
  assert.ok(Math.abs(mp.cg[0] - base.cgDatum[0] * 1000) < 0.05 && Math.abs(mp.cg[2] + base.cgDatum[2] * 1000) < 0.05);
});

test('rotated CAD parts: footprint, rotor field, units, roles, bad input', () => {
  const p = getPreset('tilt-2p2');
  // a 250 × 92 × 60 mm pack turned 90° about z lies across the fuselage: its box (and the packaging check) turn with it
  const pack = { name: 'pack', role: 'battery', mass: 1790, pos: [0, 0, -80], size: [250, 92, 60], rot: [0, 0, 90] };
  const it = importParts({ components: [pack] }).items[0];
  assert.ok(Math.abs(it.dims[0] - 0.092) < 1e-9 && Math.abs(it.dims[1] - 0.25) < 1e-9, JSON.stringify(it.dims));
  const m = buildVehicle({ ...p, parts: importParts({ components: [pack], sky3: { replaceGroups: ['battery'] } }) });
  assert.ok(m.derived.packaging.issues.some((s) => /battery outside fuselage \(y\)/.test(s)), JSON.stringify(m.derived.packaging));
  // export keeps the rotor a CAD motor belongs to
  const motor = { name: 'motor R', role: 'motor', rotor: 'tilt-R', mass: 400, pos: [300, -400, 0], size: [40, 40, 30] };
  const m2 = buildVehicle({ ...p, parts: importParts({ components: [motor] }) });
  const back = exportDroneCom(m2).components.find((c) => c.name === 'motor R');
  assert.equal(back.rotor, 'tilt-R');
  // units block: metres and kilograms
  const si = importParts({ units: { length: 'm', mass: 'kg' }, components: [{ name: 'b', mass: 1.5, pos: [0.1, 0, 0], size: [0.1, 0.1, 0.1] }] }).items[0];
  assert.ok(Math.abs(si.mass - 1.5) < 1e-12 && Math.abs(si.pos[0] - 0.1) < 1e-12);
  // roles: accessories are not batteries; the first keyword in the name decides
  assert.equal(guessRole('Battery tray (CF plate)'), 'structure');
  assert.equal(guessRole('XT90 battery connector'), 'wiring');
  assert.equal(guessRole('Backpack strap'), 'structure');
  assert.equal(guessRole('Compass (in GNSS puck)'), 'mag');
  assert.equal(guessRole('GPS + compass module'), 'gnss');
  // replaceGroups as a string; a group that matches nothing is an error, not a silent no-op
  assert.deepEqual(partsFromJson({ format: 'sky3-parts', items: [], replaceGroups: 'battery, payload' }).replaceGroups, ['battery', 'payload']);
  assert.throws(() => buildVehicle({ ...p, parts: { items: [], replaceGroups: ['foo'] } }), /match no generated component/);
  // clear errors for bad input
  assert.throws(() => importParts({ components: [null] }), /not an object/);
  assert.throws(() => importParts({ components: [{ name: 'n', mass: -3 }] }), /non-negative/);
  assert.throws(() => importParts({ components: [{ name: 'n', mass: 10, inertia: [[1, 0, 0], [0, 1, 0], [0, 0, 5]] }] }), /not a physical tensor/);
  assert.equal(importParts({ components: [{ name: 42, mass: 10 }] }).items[0].name, '42');
  assert.equal(partsFromJson([{ name: 'a', mass: 10 }]).items.length, 1);
});

test('export: sim cylinders become drone-com cylinders along the same axis', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const boom = m.components.find((c) => c.group === 'booms');
  const d = exportDroneCom(m).components.find((c) => c.name === boom.name);
  // drone-com shape inertia from size + rot must match the exact tensor (the fallback after a size edit)
  const back = importParts({ components: [{ ...d, inertia: undefined }] }).items[0].inertia;
  const exact = importParts({ components: [d] }).items[0].inertia;
  const rel = Math.abs(back[1][1] - exact[1][1]) / exact[1][1];
  assert.ok(rel < 0.25, `boom Iyy from shape ${back[1][1]} vs exact ${exact[1][1]}`);
  assert.ok(Math.abs(d.size[2] - Math.max(...d.size)) < 1e-9, `cylinder length on z: ${d.size}`);
});

test("replaceGroups 'wiringMisc' is accepted (the builder adds that group after the parts) and drops the allowance", () => {
  const p = getPreset('tilt-2p2');
  const base = buildVehicle(p);
  const wm = base.components.find((c) => c.group === 'wiringMisc');
  p.parts = { replaceGroups: ['wiringMisc'], items: [{ name: 'harness', group: 'wiringMisc', mass: 0.3, pos: [0.1, 0, 0.02] }] };
  const m = buildVehicle(p);
  assert.ok(!m.components.some((c) => c.group === 'wiringMisc' && !c.cad), 'generated allowance dropped');
  assert.ok(Math.abs(m.mass - (base.mass - wm.mass + 0.3)) < 1e-9);
  p.parts = { replaceGroups: ['foo'], items: [] };
  assert.throws(() => buildVehicle(p), /'foo' match no generated component/);
});
