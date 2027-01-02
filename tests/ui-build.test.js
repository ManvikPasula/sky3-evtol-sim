// Build view model (src/ui/buildModel.js): drone-com normalisation, mass properties, inertia, CSV, history, mirror,
// import routing, suggestion changes, and the document → params.parts → buildVehicle round trip on tilt-2p2.
import test from 'node:test';
import assert from 'node:assert/strict';
import * as B from '../src/ui/buildModel.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { exportDroneCom, partsFromJson } from '../src/vehicle/parts.js';

const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);

test('normDoc fills defaults, converts units and keeps the sky3 fields', () => {
  const d = B.normDoc({ name: 'x', units: { length: 'cm', mass: 'kg' }, components: [
    { name: 'bat', mass: 1.5, pos: [1, 2, 3], size: [10, 5, 4], role: 'battery', group: 'battery', area: 2, inertia: { xx: 1, yy: 2, zz: 3 } },
    { mass: -3, pos: [0, 0, 0], shape: 'cone', on: false, opacity: 7 },
  ] });
  assert.equal(d.format, 'drone-com');
  const [a, b] = d.components;
  assert.equal(a.mass, 1500);
  assert.deepEqual(a.pos, [10, 20, 30]);
  assert.deepEqual(a.size, [100, 50, 40]);
  assert.equal(a.role, 'battery');
  assert.equal(a.area, 200);
  assert.deepEqual(a.inertia, [[1e5, 0, 0], [0, 2e5, 0], [0, 0, 3e5]]);
  assert.equal(b.mass, 0);
  assert.equal(b.shape, 'box');
  assert.equal(b.on, false);
  assert.equal(b.opacity, 1);
  assert.equal(b.name, 'Part 2');
  assert.notEqual(a.id, b.id);
  // a bare array is a document too
  assert.equal(B.normDoc([{ name: 'm', mass: 5, pos: [1, 1, 1] }]).components[0].mass, 5);
});

test('massProps, thrust centre and target follow drone-com', () => {
  const parts = B.normDoc({ components: [
    { name: 'a', mass: 100, pos: [0, 0, 0], thrust: true },
    { name: 'b', mass: 300, pos: [100, 0, 0], thrust: true },
    { name: 'c', mass: 1000, pos: [999, 999, 999], on: false },
  ] }).components;
  const { M, com } = B.massProps(parts);
  assert.equal(M, 400);
  assert.deepEqual(com, [75, 0, 0]);
  assert.deepEqual(B.thrustCentre(parts), [50, 0, 0]);
  assert.deepEqual(B.targetPoint({ target: { mode: 'thrust' }, components: parts }), [50, 0, 0]);
  assert.deepEqual(B.targetPoint({ target: { mode: 'custom', x: 1, y: 2, z: 3 }, components: parts }), [1, 2, 3]);
  assert.equal(B.massProps([]).com, null);
});

test('inertia tensor: shapes, parallel axis, rotation and principal moments', () => {
  const box = B.normPart({ mass: 12, pos: [0, 0, 0], size: [1, 2, 3] });
  const I = B.inertiaTensor([box], [0, 0, 0]);
  close(I[0][0], 12 * (4 + 9) / 12, 1e-12, 'Ixx box');
  close(I[2][2], 12 * (1 + 4) / 12, 1e-12, 'Izz box');
  // parallel axis: point-like part 10 mm along x adds m d² about y and z
  const pt = B.normPart({ mass: 2, pos: [10, 0, 0], size: [0.1, 0.1, 0.1], shape: 'sphere' });
  const Ip = B.inertiaTensor([pt], [0, 0, 0]);
  close(Ip[1][1], 200, 1e-2, 'Iyy parallel axis');
  close(Ip[0][0], 0, 1e-2, 'Ixx parallel axis');
  // a box turned 90° about z swaps Ixx and Iyy
  const turned = B.normPart({ mass: 12, size: [1, 2, 3], rot: [0, 0, 90] });
  const It = B.inertiaTensor([turned], [0, 0, 0]);
  close(It[0][0], I[1][1], 1e-9, 'rotated Ixx');
  close(It[1][1], I[0][0], 1e-9, 'rotated Iyy');
  // eigenvalues of a symmetric matrix with products, against the trace and a known case
  const A = [[4, 1, 0], [1, 3, 0], [0, 0, 1]];
  const e = B.eigSym(A);
  close(e[0] + e[1] + e[2], 8, 1e-12, 'trace');
  close(e[0], (7 + Math.sqrt(5)) / 2, 1e-12, 'λ1');
  close(e[2], 1, 1e-12, 'λ3');
  // eulerXYZ inverts rotMat
  const r = [10, -20, 30];
  B.eulerXYZ(B.rotMat(r)).forEach((v, k) => close(v, r[k], 1e-9, `euler ${k}`));
  // a CAD tensor turns with the part
  const cad = B.normPart({ mass: 1, inertia: [[1, 0, 0], [0, 2, 0], [0, 0, 3]] });
  cad.rot = [0, 0, 90];
  const Ir = B.rotateTensor(cad, [0, 0, 0]);
  close(Ir[0][0], 2, 1e-12, 'turned CAD Ixx');
  close(Ir[1][1], 1, 1e-12, 'turned CAD Iyy');
});

test('breakdown sums by group with shares', () => {
  const parts = B.normDoc({ components: [
    { mass: 1, pos: [0, 0, 0], group: 'a' }, { mass: 3, pos: [0, 0, 0], group: 'b' }, { mass: 1, pos: [0, 0, 0] },
  ] }).components;
  const br = B.breakdown(parts, 'group');
  assert.deepEqual(br.map((x) => x.key), ['b', 'a', '(none)']);
  close(br[0].share, 0.6, 1e-12, 'share');
});

test('CSV round trip keeps every column', () => {
  const d = B.normDoc({ components: [
    { name: 'Battery, "main"', mass: 1848, pos: [-185.9, 0, -80], size: [139, 96, 75], rot: [0, 5, 0], shape: 'box', color: '#112233', role: 'battery', group: 'battery' },
    { name: 'Motor left', mass: 120, pos: [700, 410, 60], shape: 'cylinder', thrust: true, on: false },
  ] });
  const back = B.csvToParts(B.toCsv(d));
  assert.equal(back.length, 2);
  assert.equal(back[0].name, 'Battery, "main"');
  assert.deepEqual(back[0].pos, [-185.9, 0, -80]);
  assert.deepEqual(back[0].size, [139, 96, 75]);
  assert.deepEqual(back[0].rot, [0, 5, 0]);
  assert.equal(back[0].role, 'battery');
  assert.equal(back[0].group, 'battery');
  assert.equal(back[1].thrust, true);
  assert.equal(back[1].on, false);
  assert.equal(back[1].shape, 'cylinder');
  // headerless CSV: name, mass, x, y, z; scale factors
  const h = B.csvToParts('gps,0.05,0.1,0,0.2\n', 1000, 1000);
  assert.equal(h[0].mass, 50);
  assert.deepEqual(h[0].pos, [100, 0, 200]);
  assert.throws(() => B.csvToParts('a,b\n1,2\n'), /mass, x, y and z/);
});

test('history: push, undo, redo and the redo branch is dropped on a new push', () => {
  const h = B.createHistory(3);
  h.reset('a');
  assert.equal(h.canUndo, false);
  h.push('b'); h.push('c');
  assert.equal(h.undo(), 'b');
  assert.equal(h.undo(), 'a');
  assert.equal(h.undo(), null);
  assert.equal(h.redo(), 'b');
  h.push('x');
  assert.equal(h.canRedo, false);
  assert.equal(h.push('x'), false, 'an unchanged state is not pushed');
  for (const s of ['1', '2', '3', '4', '5']) h.push(s);
  let n = 0;
  while (h.undo() !== null) n++;
  assert.equal(n, 3, 'limit 3 keeps three undo steps');
});

test('mirrorPart flips y, the x / z rotations, the name and the CAD products', () => {
  const p = B.normPart({ name: 'Motor left', mass: 100, pos: [10, 200, 5], rot: [10, 20, 30], inertia: [[1, 0.1, 0.2], [0.1, 2, 0.3], [0.2, 0.3, 3]] });
  const q = B.mirrorPart(p);
  assert.equal(q.name, 'Motor right');
  assert.deepEqual(q.pos, [10, -200, 5]);
  assert.deepEqual(q.rot, [-10, 20, -30]);
  assert.deepEqual(q.inertia, [[1, -0.1, 0.2], [-0.1, 2, -0.3], [0.2, -0.3, 3]]);
  assert.notEqual(q.id, p.id);
  assert.equal(B.mirrorPart(B.normPart({ name: 'GPS' })).name, 'GPS (mirror)');
  const y = B.yUpPart(B.normPart({ pos: [1, 2, 3], size: [10, 20, 30] }));
  assert.deepEqual(y.pos, [1, -3, 2]);
  assert.deepEqual(y.size, [10, 30, 20]);
});

test('mesh display triangles: units, Y-up and centre as mesh.js', () => {
  const pos = new Float32Array([1, 2, 3, 4, 5, 6, 7, 8, 9]);
  assert.deepEqual([...B.meshLocalPositions(pos, { units: 'cm', upAxis: 'y', center: [10, -30, 20] })], [0, 0, 0, 30, -30, 30, 60, -60, 60]);
  const parts = B.shiftParts([{ pos: [1, 1, 1], mesh: { bbox: { min: [0, 0, 0], max: [2, 2, 2] } } }], [10, 0, -1]);
  assert.deepEqual(parts[0].pos, [11, 1, 0]);
  assert.deepEqual(parts[0].mesh.bbox.max, [12, 2, 1]);
});

test('import routing: file kinds and JSON classes', () => {
  assert.equal(B.fileKind('a/b/Frame.STL'), 'stl');
  assert.equal(B.fileKind('x.obj'), 'obj');
  assert.equal(B.fileKind('ctrl.js'), 'js');
  assert.equal(B.fileKind('parts.csv'), 'csv');
  assert.equal(B.fileKind('noext'), null);
  assert.equal(B.classifyJson({ format: 'drone-com', components: [] }), 'drone-com');
  assert.equal(B.classifyJson([{ name: 'a', mass: 1, pos: [0, 0, 0] }]), 'parts');
  assert.equal(B.classifyJson({ format: 'sky3-parts', items: [] }), 'sky3-parts');
  assert.equal(B.classifyJson({ format: 'sky3-mission-map', home: {} }), 'map');
  assert.equal(B.classifyJson({ stats: {}, log: [] }), 'run');
  assert.equal(B.classifyJson({ format: 'sky3-design', params: {} }), 'design');
  assert.equal(B.classifyJson({ vtolType: 'tiltrotor', wing: {} }), 'design');
  assert.equal(B.classifyJson(42), null);
});

test('suggestion changes: a move shifts the document part, a param change sets the path', () => {
  const d = B.normDoc({ components: [{ name: 'battery', mass: 1000, pos: [100, 0, -50] }] });
  const p = B.applyMove(d, { kind: 'move', component: 'battery', delta: [0.02, 0.01, -0.005] });
  assert.deepEqual(p.pos, [120, -10, -45]);
  assert.equal(B.applyMove(d, { component: 'nope', delta: [1, 0, 0] }), null);
  const params = { battery: { S: 6 } };
  const q = B.applyParam(params, { kind: 'param', param: 'battery.S', to: 7 });
  assert.equal(q.battery.S, 7);
  assert.equal(params.battery.S, 6, 'the input is not mutated');
  assert.throws(() => B.applyParam(params, { kind: 'param' }));
  assert.deepEqual(B.simToDoc({ sky3: { origin: [5, 0, 0] } }, [0.1, 0.2, 0.3]), [105, -200, -300]);
  assert.deepEqual(B.docToSim({ sky3: { origin: [5, 0, 0] } }, [105, -200, -300]), [0.1, 0.2, 0.3]);
});

test('tilt-2p2: model → document → params.parts → buildVehicle keeps mass, CG and inertia', () => {
  const params = getPreset('tilt-2p2');
  const m = buildVehicle(params);
  const doc = B.docFromModel(m, exportDroneCom);
  assert.deepEqual(doc.sky3.replaceGroups, ['*']);
  assert.ok(B.docGroups(doc).includes('battery'));
  // document-level mass properties (drone-com formulas) match the model
  const { M, com } = B.massProps(doc.components);
  close(M / 1000, m.mass, 1e-5, 'document mass');
  B.docToSim(doc, com).forEach((v, k) => close(v, m.cgDatum[k], 1e-5, `document CG ${k}`));
  const I = B.inertiaTensor(doc.components, com);
  const flip = [1, -1, -1];   // FLU → FRD: products with one flipped axis change sign
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) close(I[i][j] * 1e-9 * flip[i] * flip[j], m.inertia[i][j], 2e-5, `document I${i}${j}`);
  // rebuilt from the document
  const p2 = B.docToParams(params, doc, partsFromJson);
  assert.deepEqual(p2.parts.replaceGroups, ['*']);
  assert.equal(p2.parts.droneCom.components.length, doc.components.length);
  const m2 = buildVehicle(p2);
  close(m2.mass, m.mass, 1e-5, 'rebuilt mass');
  m2.cgDatum.forEach((v, k) => close(v, m.cgDatum[k], 1e-5, `rebuilt CG ${k}`));
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) close(m2.inertia[i][j], m.inertia[i][j], 1e-5, `rebuilt I${i}${j}`);
  // moving the battery 50 mm aft moves the CG by m_batt / M × 50 mm
  const bat = doc.components.find((c) => c.group === 'battery');
  bat.pos[0] -= 50;
  const m3 = buildVehicle(B.docToParams(params, doc, partsFromJson));
  close(m3.cgDatum[0] - m.cgDatum[0], -0.05 * (bat.mass / 1000) / m.mass, 2e-5, 'battery move');
  // groups mode: only the listed groups come from the document
  const p4 = B.docToParams(params, doc, partsFromJson, { groups: ['battery'] });
  assert.deepEqual(p4.parts.replaceGroups, ['battery']);
  assert.ok(p4.parts.items.every((it) => it.group === 'battery'));
  const m4 = buildVehicle(p4);
  // the generated 'wiring + misc' item sits at the CG and follows it; in '*' mode it is a fixed document part instead
  const wir = m.components.find((c) => c.group === 'wiringMisc').mass;
  close(m4.cgDatum[0] - m.cgDatum[0], -0.05 * (bat.mass / 1000) / (m.mass - wir), 2e-5, 'groups mode moves the battery as well');
  // the default Apply set: only the groups that differ from the generated design (added parts without a group ride along)
  const base = B.docFromModel(m, exportDroneCom);
  assert.deepEqual(B.changedGroups(B.docFromModel(m, exportDroneCom), base), []);
  assert.deepEqual(B.changedGroups(doc, base), ['battery']);
  const d2 = JSON.parse(JSON.stringify(doc));
  const offPart = d2.components.find((c) => c.group === 'avionics');
  offPart.on = false;
  d2.components.push(B.normPart({ name: 'GNSS mast', mass: 40, pos: [300, 0, 150] }));
  d2.components.push(B.normPart({ name: 'Camera', mass: 1e-9, pos: [300, 0, 150], group: 'cad' }));
  d2.components = d2.components.filter((c) => c.group !== 'gear');
  assert.deepEqual(B.changedGroups(d2, base), ['avionics', 'battery', 'gear']);
  const p5 = B.docToParams(params, d2, partsFromJson, { groups: B.changedGroups(d2, base), baseGroups: B.docGroups(base) });
  assert.ok(p5.parts.items.some((it) => it.name === 'Camera'), 'an added part in a group the generator lacks is applied');
  assert.ok(p5.parts.items.some((it) => it.name === 'GNSS mast'), 'an added part without a group is applied');
  assert.ok(!p5.parts.items.some((it) => it.name === offPart.name), 'a part switched off is left out');
  const m5 = buildVehicle(p5);
  close(m5.mass, m.mass - (offPart.mass + doc.components.filter((c) => c.group === 'gear').reduce((a, c) => a + c.mass, 0) - 40) / 1000, 0.07, 'mass after off / removed / added (the generated wiring item scales with the rest)');
});

test('re-applying a document reloaded after a CAD import works (wiring + misc is never a changed group)', () => {
  const p0 = getPreset('tilt-2p2');
  const base = B.docFromModel(buildVehicle(p0), exportDroneCom);
  const gen = B.docGroups(base);
  const doc = structuredClone(base);
  doc.components.push({ id: 'cad0', name: 'gps puck', group: 'avionics', role: 'gnss', on: true, mass: 60, pos: [100, 0, 50], rot: [0, 0, 0], size: [20, 20, 20], shape: 'box' });
  const m1 = buildVehicle(B.docToParams(p0, doc, partsFromJson, { groups: B.changedGroups(doc, base), baseGroups: gen }));
  // the view reloads the document from the rebuilt vehicle: its wiring item grew with the added mass
  const doc2 = B.docFromModel(m1, exportDroneCom);
  const groups = B.changedGroups(doc2, base);
  assert.ok(!groups.includes('wiringMisc'), `changed groups ${groups}`);
  const m2 = buildVehicle(B.docToParams(p0, doc2, partsFromJson, { groups, baseGroups: gen }));
  assert.ok(Math.abs(m2.mass - m1.mass) < 1e-9, `mass ${m2.mass} vs ${m1.mass}`);
  assert.ok(m2.components.some((c) => c.group === 'wiringMisc' && !c.cad), 'the generator still places the wiring + misc allowance');
});

test('mesh import "replace everything": only mesh parts fly, applied as the whole design', async () => {
  const { parseMesh, meshToParts } = await import('../src/vehicle/mesh.js');
  const v = [[0, 0, 0], [200, 0, 0], [200, 100, 0], [0, 100, 0], [0, 0, 50], [200, 0, 50], [200, 100, 50], [0, 100, 50]];
  const F = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
  const stl = (n) => `solid ${n}\n` + F.map((f) => `facet normal 0 0 0\nouter loop\n${f.map((i) => `vertex ${v[i].join(' ')}`).join('\n')}\nendloop\nendfacet`).join('\n') + `\nendsolid ${n}\n`;
  const p0 = getPreset('tilt-2p2');
  const doc = B.docFromModel(buildVehicle(p0), exportDroneCom);
  const add = (name, grams, at) => {
    const { parts } = meshToParts(parseMesh(stl(name), name + '.stl').objects, { units: 'mm', masses: { [name]: grams } });
    B.shiftParts(parts, at.map((x, k) => x - parts[0].pos[k]));
    doc.components.push(...parts.map((q, i) => B.normPart(q, doc.components.length + i)));
  };
  const nGen = doc.components.length;
  assert.equal(B.switchOffNonMesh(doc), nGen);
  add('airframe', 6000, [-100, 0, 0]);
  assert.equal(B.switchOffNonMesh(doc), 0, 'a second file keeps the first mesh');
  add('pack', 1800, [50, 0, -20]);
  const m = buildVehicle(B.docToParams(p0, doc, partsFromJson));          // whole design (replaceGroups ['*'])
  close(m.mass, 7.8, 1e-9, 'only the two meshes (no generated masses, no wiring allowance)');
  assert.ok(m.components.every((c) => c.cad), 'every component is a CAD part');
  // CG in sim FRD (m): drone-com x fwd / z up at the datum origin
  close(m.cgDatum[0], (6 * -0.1 + 1.8 * 0.05) / 7.8, 1e-6, 'cg x');
  close(m.cgDatum[2], (1.8 * 0.02) / 7.8, 1e-6, 'cg z (down)');
  // switching a generated part back on (e.g. the battery) brings it back
  const batt = doc.components.find((c) => c.group === 'battery' && !c.mesh);
  batt.on = true;
  close(buildVehicle(B.docToParams(p0, doc, partsFromJson)).mass, 7.8 + batt.mass / 1000, 1e-9, 'battery back on');
});
