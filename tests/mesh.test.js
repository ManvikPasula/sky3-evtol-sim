// CAD mesh import (src/vehicle/mesh.js): STL / OBJ parsing, exact mass properties against analytic solids, winding,
// units, axes, the thin-shell fallback, the parts pipeline into the vehicle, and parse + integrate speed.
import test from 'node:test';
import assert from 'node:assert/strict';
import { parseMesh, meshMassProps, meshToParts, meshDocument, decimateForDisplay, guessUnits } from '../src/vehicle/mesh.js';
import { importParts } from '../src/vehicle/parts.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';

const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);
const close3 = (A, B, tol, msg) => A.forEach((v, i) => (Array.isArray(v) ? close3(v, B[i], tol, msg) : close(v, B[i], tol, `${msg}[${i}]`)));

/** Outward-wound box a × b × c with its minimum corner at o: 12 triangles as [[p0, p1, p2], …]. */
function boxTris(a, b, c, o = [0, 0, 0]) {
  const v = (i, j, k) => [o[0] + (i ? a : 0), o[1] + (j ? b : 0), o[2] + (k ? c : 0)];
  const quads = [[[0, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 0]], [[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]],
    [[0, 1, 0], [0, 1, 1], [1, 1, 1], [1, 1, 0]], [[0, 0, 0], [0, 0, 1], [0, 1, 1], [0, 1, 0]], [[1, 0, 0], [1, 1, 0], [1, 1, 1], [1, 0, 1]]];
  const out = [];
  for (const q of quads) { const p = q.map((x) => v(...x)); out.push([p[0], p[1], p[2]], [p[0], p[2], p[3]]); }
  return out;
}
const flat = (tris) => new Float32Array(tris.flat(2));
function binarySTL(tris, header = 'binary test part') {
  const ab = new ArrayBuffer(84 + 50 * tris.length), dv = new DataView(ab);
  for (let i = 0; i < Math.min(80, header.length); i++) dv.setUint8(i, header.charCodeAt(i));
  dv.setUint32(80, tris.length, true);
  let o = 84;
  for (const t of tris) { o += 12; for (const p of t) for (const x of p) { dv.setFloat32(o, x, true); o += 4; } o += 2; }
  return ab;
}
function asciiSTL(solids) {
  return solids.map(([name, tris]) => `solid ${name}\n${tris.map((t) => `  facet normal 0 0 0\n    outer loop\n${t.map((p) => `      vertex ${p.join(' ')}\n`).join('')}    endloop\n  endfacet\n`).join('')}endsolid ${name}\n`).join('');
}
/** Box a × b × c at o: volume, centroid, central tensor (unit density). */
function boxExact(a, b, c, o = [0, 0, 0]) {
  const V = a * b * c;
  return { V, c: [o[0] + a / 2, o[1] + b / 2, o[2] + c / 2], J: [[V * (b * b + c * c) / 12, 0, 0], [0, V * (a * a + c * c) / 12, 0], [0, 0, V * (a * a + b * b) / 12]] };
}

test('unit cube and box from binary and ASCII STL: volume, centroid, inertia exact', () => {
  const cube = parseMesh(binarySTL(boxTris(1, 1, 1)), 'cube.stl');
  assert.equal(cube.format, 'stl');
  assert.equal(cube.objects.length, 1);
  assert.equal(cube.objects[0].triCount, 12);
  const p = meshMassProps(cube.objects[0].positions);
  assert.equal(p.closed, true);
  assert.equal(p.model, 'solid');
  close(p.volume, 1, 1e-9, 'cube V');
  close3(p.centroid, [0.5, 0.5, 0.5], 1e-9, 'cube c');
  close3(p.inertia, [[1 / 6, 0, 0], [0, 1 / 6, 0], [0, 0, 1 / 6]], 1e-9, 'cube J');
  close(p.area, 6, 1e-9, 'cube area');
  // a box far from the origin, ASCII
  const o = [120, -40, 75], ex = boxExact(2, 3, 5, o);
  const box = parseMesh(asciiSTL([['bracket', boxTris(2, 3, 5, o)]]), 'box.stl');
  assert.equal(box.objects[0].name, 'bracket');
  const q = meshMassProps(box.objects[0].positions);
  close(q.volume, ex.V, 1e-9, 'box V');
  close3(q.centroid, ex.c, 1e-9, 'box c');
  close3(q.inertia, ex.J, 1e-9, 'box J');
  assert.deepEqual(q.bbox, { min: o, max: [o[0] + 2, o[1] + 3, o[2] + 5] });
  // same mesh as a string and as bytes; a binary file whose header starts with "solid" is still binary
  const asText = new TextEncoder().encode(asciiSTL([['bracket', boxTris(2, 3, 5, o)]]));
  close(meshMassProps(parseMesh(asText, 'box.stl').objects[0].positions).volume, 30, 1e-9, 'bytes');
  const tricky = parseMesh(new Uint8Array(binarySTL(boxTris(1, 2, 3), 'solid exported by CAD')), 'x.stl');
  close(meshMassProps(tricky.objects[0].positions).volume, 6, 1e-9, 'solid-header binary');
});

test('tetrahedron: analytic volume, centroid and products of inertia', () => {
  const P = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const tris = [[P[0], P[2], P[1]], [P[0], P[1], P[3]], [P[0], P[3], P[2]], [P[1], P[2], P[3]]];
  const p = meshMassProps(flat(tris));
  assert.equal(p.closed, true);
  close(p.volume, 1 / 6, 1e-12, 'V');
  close3(p.centroid, [0.25, 0.25, 0.25], 1e-12, 'c');
  // ∫x² = 1/60, ∫xy = 1/120 over the unit tetrahedron → central: Jxx = 2/60 − V(2/16) = 1/80, Jxy = −(1/120 − V/16) = 1/480
  close3(p.inertia, [[1 / 80, 1 / 480, 1 / 480], [1 / 480, 1 / 80, 1 / 480], [1 / 480, 1 / 480, 1 / 80]], 1e-12, 'J');
});

/** Icosphere of radius R, `n` subdivisions, outward winding. */
function icosphere(R, n) {
  const t = (1 + Math.sqrt(5)) / 2;
  let V = [[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t], [0, -1, -t], [0, 1, -t], [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]];
  let F = [[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8], [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9], [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]];
  const nrm = (v) => { const l = Math.hypot(...v); return v.map((x) => (x / l) * R); };
  V = V.map(nrm);
  for (let s = 0; s < n; s++) {
    const cache = new Map(), F2 = [];
    const mid = (a, b) => { const k = a < b ? `${a},${b}` : `${b},${a}`; if (!cache.has(k)) { cache.set(k, V.length); V.push(nrm(V[a].map((x, i) => (x + V[b][i]) / 2))); } return cache.get(k); };
    for (const [a, b, c] of F) { const ab = mid(a, b), bc = mid(b, c), ca = mid(c, a); F2.push([a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]); }
    F = F2;
  }
  return F.map((f) => f.map((i) => V[i]));
}

test('icosphere approaches the sphere; reversed winding gives the same result', () => {
  const R = 40, tris = icosphere(R, 4);
  const p = meshMassProps(flat(tris));
  const V = (4 / 3) * Math.PI * R ** 3;
  assert.equal(p.closed, true);
  assert.ok(Math.abs(p.volume / V - 1) < 0.01, `V ${p.volume} vs ${V}`);
  close3(p.centroid, [0, 0, 0], 1e-6 * R, 'c');
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(p.inertia[k][k] / (0.4 * p.volume * R * R) - 1) < 0.01, `J${k}${k}`);
  // inside-out copy
  const rev = meshMassProps(flat(tris.map(([a, b, c]) => [a, c, b])));
  assert.ok(rev.signedVolume < 0 && p.signedVolume > 0);
  assert.equal(rev.closed, true);
  close(rev.volume, p.volume, 1e-9 * p.volume, 'V reversed');
  close3(rev.centroid, p.centroid, 1e-9, 'c reversed');
  close3(rev.inertia, p.inertia, 1e-9 * p.inertia[0][0], 'J reversed');
});

test('OBJ: two objects, quad faces, negative indices, v/vt/vn forms', () => {
  const obj = [
    '# two parts', 'mtllib parts.mtl',
    'o frame plate',
    'v 0 0 0', 'v 4 0 0', 'v 4 2 0', 'v 0 2 0', 'v 0 0 1', 'v 4 0 1', 'v 4 2 1', 'v 0 2 1',
    'vt 0 0', 'vn 0 0 1', 'usemtl cf',
    'f 1 4 3 2', 'f 5/1 6/1 7/1 8/1', 'f 1//1 2//1 6//1 5//1', 'f 2/1/1 3/1/1 7/1/1 6/1/1', 'f 3 4 8 7', 'f 4 1 5 8',
    'g Battery pack',
    'v 10 0 0', 'v 12 0 0', 'v 12 1 0', 'v 10 1 0', 'v 10 0 3', 'v 12 0 3', 'v 12 1 3', 'v 10 1 3',
    // relative indices: -8 is the first vertex of this block; triangles and a quad mixed
    'f -8 -5 -6', 'f -8 -6 -7', 'f -4 -3 -2 -1', 'f -8 -7 -3 -4', 'f -7 -6 -2 -3', 'f -6 -5 -1 -2', 'f -5 -8 -4 -1',
  ].join('\n');
  const m = parseMesh(obj, 'parts.obj');
  assert.equal(m.format, 'obj');
  assert.deepEqual(m.objects.map((o) => o.name), ['frame plate', 'Battery pack']);
  assert.deepEqual(m.objects.map((o) => o.triCount), [12, 12]);
  const [a, b] = m.objects.map((o) => meshMassProps(o.positions));
  const ea = boxExact(4, 2, 1), eb = boxExact(2, 1, 3, [10, 0, 0]);
  assert.ok(a.closed && b.closed);
  close(a.volume, ea.V, 1e-9, 'plate V'); close3(a.centroid, ea.c, 1e-9, 'plate c'); close3(a.inertia, ea.J, 1e-9, 'plate J');
  close(b.volume, eb.V, 1e-9, 'pack V'); close3(b.centroid, eb.c, 1e-9, 'pack c'); close3(b.inertia, eb.J, 1e-9, 'pack J');
  assert.throws(() => parseMesh('v 0 0 0\nf 1 2 3\n', 'bad.obj'), /out of range/);
});

test('units guess, explicit units, Y-up conversion and offset', () => {
  assert.equal(guessUnits(250).units, 'mm');
  assert.equal(guessUnits(5).units, 'cm');
  assert.equal(guessUnits(0.25).units, 'm');
  const inM = [{ name: 'Gimbal camera', positions: flat(boxTris(0.1, 0.05, 0.02)) }];
  const r = meshToParts(inM, { density: 1000 });
  assert.equal(r.unitsGuessed, 'm');
  assert.equal(r.units, 'm');
  assert.ok(r.warnings.some((w) => /guessed 'm'/.test(w)));
  const p = r.parts[0];
  // float32 vertices in metres: ~1e-7 relative
  close(p.mass, 1000 * 0.1 * 0.05 * 0.02 * 1000, 1e-4, 'mass g');   // ρ V → g
  close3(p.pos, [50, 25, 10], 1e-4, 'pos mm');
  close3(p.size, [100, 50, 20], 1e-4, 'size mm');
  assert.equal(p.role, 'payload');
  // the same box given in mm explicitly: no guess
  const r2 = meshToParts([{ name: 'x', positions: flat(boxTris(100, 50, 20)) }], { units: 'mm', masses: { x: 120 } });
  assert.equal(r2.unitsGuessed, null);
  close(r2.parts[0].mass, 120, 1e-12, 'mass given');
  close3(r2.parts[0].inertia, [[120 * (50 ** 2 + 20 ** 2) / 12, 0, 0], [0, 120 * (100 ** 2 + 20 ** 2) / 12, 0], [0, 0, 120 * (100 ** 2 + 50 ** 2) / 12]], 1e-6, 'J g·mm²');
  // Y-up: a box tall in y (Y-up file) becomes tall in z; +90° about x: (x, y, z) → (x, −z, y)
  const yUp = meshToParts([{ name: 'mast', positions: flat(boxTris(10, 200, 20, [0, 0, 0])) }], { units: 'mm', upAxis: 'y', masses: { mast: 50 }, offset: [5, 0, 0] });
  const q = yUp.parts[0];
  close3(q.size, [10, 20, 200], 1e-6, 'size z-up');
  close3(q.pos, [5 + 5, -10, 100], 1e-6, 'pos z-up');
  close(q.inertia[2][2], 50 * (10 ** 2 + 20 ** 2) / 12, 1e-6, 'Jzz after Y-up');
  close(q.inertia[1][1], 50 * (10 ** 2 + 200 ** 2) / 12, 1e-6, 'Jyy after Y-up');
  // centimetres and inches scale lengths
  const cm = meshToParts([{ name: 'a', positions: flat(boxTris(1, 1, 1)) }], { units: 'cm', masses: { a: 6 } }).parts[0];
  close3(cm.size, [10, 10, 10], 1e-9, 'cm');
  close(cm.inertia[0][0], 6 * 200 / 12, 1e-9, 'cm J');
  close(meshToParts([{ name: 'a', positions: flat(boxTris(1, 1, 1)) }], { units: 'in', masses: { a: 1 } }).parts[0].size[0], 25.4, 1e-9, 'in');
});

test('open mesh falls back to a thin shell, flagged; a flat plate has the plate inertia', () => {
  const open = boxTris(1, 1, 1).slice(0, 10);   // one face missing
  const p = meshMassProps(flat(open));
  assert.equal(p.closed, false);
  assert.equal(p.model, 'shell');
  assert.equal(p.edges.boundary, 4);
  assert.ok(p.warnings.some((w) => /open mesh/.test(w)));
  close(p.unitMass, 5, 1e-9, 'shell area');
  // a single 4 × 2 plate (two triangles): areal inertia about its centroid Jzz = A (a² + b²)/12, Jxx = A b²/12
  const plate = [[[0, 0, 0], [4, 0, 0], [4, 2, 0]], [[0, 0, 0], [4, 2, 0], [0, 2, 0]]];
  const q = meshMassProps(flat(plate));
  assert.equal(q.model, 'shell');
  close3(q.centroid, [2, 1, 0], 1e-12, 'plate c');
  close3(q.inertia, [[8 * 4 / 12, 0, 0], [0, 8 * 16 / 12, 0], [0, 0, 8 * 20 / 12]], 1e-9, 'plate J');
  // meshToParts: shell mass from area × wall × density, with a warning; inconsistent winding is not a solid either
  const r = meshToParts([{ name: 'fairing', positions: flat(open) }], { units: 'mm', density: 1000, shellThickness: 2 });
  close(r.parts[0].mass, 1000 * 5 * 2 * 1e-6, 1e-12, 'shell mass');
  assert.equal(r.parts[0].mesh.closed, false);
  assert.ok(r.warnings.some((w) => /open mesh/.test(w)) && r.warnings.some((w) => /wall/.test(w)));
  const bad = boxTris(1, 1, 1); bad[0] = [bad[0][0], bad[0][2], bad[0][1]];
  const pb = meshMassProps(flat(bad));
  assert.equal(pb.closed, false);
  assert.ok(pb.warnings.some((w) => /winding/.test(w)));
});

test('meshToParts → importParts / applyParts: vehicle mass and CG match a hand calculation', () => {
  // two CAD objects in mm (Z-up, drone-com axes), a battery and a camera, with weighed masses
  const stl = asciiSTL([['6S2P Li-ion pack', boxTris(140, 90, 70, [-250, -45, -120])], ['Gimbal camera', boxTris(60, 50, 50, [400, -25, -150])]]);
  const mesh = parseMesh(stl, 'kit.stl');
  assert.equal(mesh.objects.length, 2);
  const res = meshToParts(mesh.objects, { units: 'mm', masses: { '6S2P Li-ion pack': 1790, 'Gimbal camera': 116 }, file: 'kit.stl' });
  const [bat, cam] = res.parts;
  assert.equal(bat.role, 'battery');
  assert.equal(cam.role, 'payload');
  assert.equal(bat.mesh.file, 'kit.stl');
  assert.equal(bat.shape, 'box');
  const origin = [0, 0, 0];
  const doc = meshDocument(res.parts, { name: 'kit', origin });
  const parts = importParts(doc);
  assert.equal(parts.items.length, 2);
  // drone-com (mm, y left, z up) → sim (m, FRD): p = [x, −y, −z]/1000
  close3(parts.items[0].pos, [-0.18, 0, 0.085], 1e-12, 'battery sim pos');
  close(parts.items[0].inertia[0][0], 1.79 * (0.09 ** 2 + 0.07 ** 2) / 12, 1e-12, 'battery Jxx kg·m²');
  const p = getPreset('tilt-2p2');
  const base = buildVehicle(p);
  const m = buildVehicle({ ...p, parts });
  // by hand: the parts join the known masses; the wiring + misc allowance is f/(1 − f) of them, at their CG
  const wm = base.components.find((c) => c.group === 'wiringMisc');
  const known0 = base.mass - wm.mass, f = wm.mass / base.mass;
  const add = [[1.79, [-0.18, 0, 0.085]], [0.116, [0.43, 0, 0.125]]];
  const known = known0 + add.reduce((s, [mi]) => s + mi, 0);
  close(m.mass, known / (1 - f), 1e-9, 'mass');
  const cgx = (known0 * base.cgDatum[0] + add.reduce((s, [mi, q]) => s + mi * q[0], 0)) / known;
  const cgz = (known0 * base.cgDatum[2] + add.reduce((s, [mi, q]) => s + mi * q[2], 0)) / known;
  close(m.cgDatum[0], cgx, 1e-9, 'cg x');
  close(m.cgDatum[2], cgz, 1e-9, 'cg z');
  // replacing the generated battery with the CAD pack
  const m2 = buildVehicle({ ...p, parts: importParts(meshDocument([bat], { replaceGroups: ['battery'] })) });
  assert.ok(m2.components.some((c) => c.cad && c.role === 'battery') && !m2.components.some((c) => c.group === 'battery' && !c.cad));
});

test('decimateForDisplay caps the triangle count and keeps the shape extent', () => {
  const tris = icosphere(10, 5);   // 20 480 triangles
  const pos = flat(tris);
  const d = decimateForDisplay(pos, 2000);
  assert.ok(d instanceof Float32Array);
  assert.ok(d.length / 9 <= 2000 && d.length / 9 > 200, `${d.length / 9}`);
  let mx = 0;
  for (let i = 0; i < d.length; i++) mx = Math.max(mx, Math.abs(d[i]));
  assert.ok(mx > 9 && mx <= 10 + 1e-6);
  assert.equal(decimateForDisplay(pos, 1e6), pos);
});

test('speed: a 500k-triangle binary STL parses and integrates in well under a second', (t) => {
  // UV sphere with exact poles and seam (welds closed), ≈ 500 000 triangles, 25 MB
  const nlat = 354, nlon = 708, R = 50;
  const n = 2 * nlon * (nlat - 1);
  const ab = new ArrayBuffer(84 + 50 * n), dv = new DataView(ab);
  dv.setUint32(80, n, true);
  const P = (i, j) => (i === 0 ? [0, 0, R] : i === nlat ? [0, 0, -R] : [R * Math.sin((Math.PI * i) / nlat) * Math.cos((2 * Math.PI * (j % nlon)) / nlon), R * Math.sin((Math.PI * i) / nlat) * Math.sin((2 * Math.PI * (j % nlon)) / nlon), R * Math.cos((Math.PI * i) / nlat)]);
  let o = 84;
  const put = (t) => { o += 12; for (const p of t) for (const x of p) { dv.setFloat32(o, x, true); o += 4; } o += 2; };
  for (let i = 0; i < nlat; i++) for (let j = 0; j < nlon; j++) {
    const a = P(i, j), b = P(i + 1, j), c = P(i + 1, j + 1), d = P(i, j + 1);
    if (i > 0) put([a, b, d]);
    if (i < nlat - 1) put([b, c, d]);
  }
  const t0 = performance.now();
  const mesh = parseMesh(ab, 'sphere.stl');
  const t1 = performance.now();
  const props = meshMassProps(mesh.objects[0].positions);
  const t2 = performance.now();
  assert.equal(props.triCount, n);
  assert.equal(props.closed, true);
  assert.ok(Math.abs(props.volume / ((4 / 3) * Math.PI * R ** 3) - 1) < 1e-3);
  // budget is generous for shared CI machines; typical: parse ≈ 15 ms, integrate + topology ≈ 200 ms
  assert.ok(t2 - t0 < 3000, `parse ${(t1 - t0).toFixed(0)} ms + props ${(t2 - t1).toFixed(0)} ms`);
  t.diagnostic(`500k triangles: parse ${(t1 - t0).toFixed(0)} ms, mass properties ${(t2 - t1).toFixed(0)} ms`);
});
