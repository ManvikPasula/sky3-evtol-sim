// Build view (SPEC §7.1): DOM-free model of the centre-of-mass editor. Runs in Node (tests/ui-build.test.js).
//
// The Build view edits a drone-com document (the format of the team's stand-alone CG calculator drone-com; parts.js
// header): millimetres and grams, x forward, y left, z up, `sky3.origin` = the sim datum (front wing-root quarter chord)
// in document coordinates. It starts from exportDroneCom(model) of the simulator's current design, or from the document
// a previous "Apply to simulator" stored in params.parts.droneCom. "Apply" turns it into params.parts (partsFromJson,
// replaceGroups ['*'] = every generated mass item comes from the document, or the chosen groups only), so the builder
// rebuilds mass, CG, inertia and tilt assemblies from it.
//
//   normPart(p, i), normDoc(d)               drone-com normalisation (ids, defaults; sky3 fields kept: role, group, area,
//                                            material, mesh, rotor, tiltServo, inertia)
//   massProps(parts), thrustCentre(parts), targetPoint(doc)
//   inertiaTensor(parts, com), eigSym(A), rotMat(rot), eulerXYZ(R), rotateTensor(p, rot0)
//   breakdown(parts, key)                    mass by group / role
//   docFromModel(model, exportDroneCom)      working document of a built vehicle (replaceGroups ['*'])
//   docToParams(params, doc, { groups, baseGroups })  params with params.parts from the document (partsFromJson injected)
//   changedGroups(doc, base)                 groups that differ from the generated design (the default 'Apply' set)
//   switchOffNonMesh(doc)                    "replace everything" on a mesh import: every non-mesh part switched off
//   simToDoc / docToSim                      positions: sim datum frame (m, FRD) ↔ document (mm, FLU)
//   applyMove(doc, change), applyParam(params, change)   suggestion changes (src/analysis/suggest.js)
//   toCsv(doc), parseCsv(text), csvToParts(text, lenF, massF)
//   meshLocalPositions(pos, o), shiftParts(parts, d)   imported mesh display triangles; moving imported parts
//   fileKind(name), classifyJson(obj)        import routing (drone-com / parts array / design params / mission map)
//   createHistory(limit)                     undo / redo stack of JSON snapshots
//   mirrorPart(p)                            duplicate mirrored left / right (drone-com's D key)
//
// The formulas are drone-com's (its README "The math"): COM = Σ mᵢ rᵢ / Σ mᵢ over parts that are on; inertia = Σ (R Iᵢ Rᵀ
// or the CAD tensor) + parallel-axis terms, g·mm²; principal moments from the closed-form symmetric 3×3 eigenvalues.

import { getPath, setPath } from './format.js';

export const SHAPES = ['box', 'cylinder', 'sphere'];
const PALETTE = ['#3a6fd8', '#e0643c', '#1f8a4c', '#8a5cd6', '#c9a227', '#2aa3b8', '#d6457a', '#6b7280'];
const D2R = Math.PI / 180;
let idSeq = 0;
export const newId = () => `p${(++idSeq).toString(36)}${Date.now().toString(36).slice(-4)}`;
const num = (v, d = 0) => { const n = Number.parseFloat(v); return Number.isFinite(n) ? n : d; };
const optNum = (v) => (v === null || v === undefined || v === '' ? null : Number.isFinite(+v) ? +v : null);
export const r2 = (v) => Math.round(v * 100) / 100;
const clone = (o) => JSON.parse(JSON.stringify(o));

function tensorFrom(I) {
  if (!I) return null;
  let M = null;
  if (Array.isArray(I) && I.length === 3 && I.every((r) => Array.isArray(r) && r.length === 3)) M = I.map((r) => r.map(Number));
  else if (typeof I === 'object') { const g = (k) => Number(I[k]) || 0; M = [[g('xx'), g('xy'), g('xz')], [g('xy'), g('yy'), g('yz')], [g('xz'), g('yz'), g('zz')]]; }
  if (!M || !M.flat().every(Number.isFinite) || !(M[0][0] >= 0 && M[1][1] >= 0 && M[2][2] >= 0)) return null;
  return M.map((r, i) => r.map((v, j) => (v + M[j][i]) / 2));
}

/** A drone-com part with every field defined (unknown sky3 fields kept as they are). */
export function normPart(p, i = 0) {
  p = p || {};
  const a3 = (v, d) => [0, 1, 2].map((k) => num(v?.[k], d[k]));
  const out = {
    id: typeof p.id === 'string' && p.id ? p.id : newId(),
    name: String(p.name ?? `Part ${i + 1}`).slice(0, 120),
    mass: Math.max(0, num(p.mass)),
    pos: a3(p.pos, [0, 0, 0]),
    rot: a3(p.rot, [0, 0, 0]),
    size: a3(p.size, [20, 20, 20]).map((v) => Math.max(0.1, v)),
    shape: SHAPES.includes(p.shape) ? p.shape : 'box',
    color: /^#[0-9a-f]{6}$/i.test(p.color || '') ? p.color : PALETTE[i % PALETTE.length],
    opacity: Math.min(1, Math.max(0.1, num(p.opacity, 1))),
    on: p.on !== false,
    thrust: !!p.thrust,
    opt: {
      axes: [0, 1, 2].map((k) => !!p.opt?.axes?.[k]),
      min: [0, 1, 2].map((k) => optNum(p.opt?.min?.[k])),
      max: [0, 1, 2].map((k) => optNum(p.opt?.max?.[k])),
      cost: Math.max(0.01, num(p.opt?.cost, 1)),
    },
  };
  for (const k of ['role', 'group', 'material', 'rotor']) if (typeof p[k] === 'string' && p[k]) out[k] = p[k].slice(0, 200);
  if ((typeof p.tiltServo === 'string' && p.tiltServo) || (Number.isInteger(p.tiltServo) && p.tiltServo >= 0)) out.tiltServo = p.tiltServo;
  if (Number.isFinite(+p.area) && +p.area > 0 && p.area !== '') out.area = +p.area;
  if (p.mesh && (typeof p.mesh === 'string' || typeof p.mesh === 'object')) out.mesh = clone(p.mesh);
  const I = tensorFrom(p.inertia);
  if (I) out.inertia = I;
  return out;
}

/** A drone-com document with every field defined; units other than mm / g are converted. */
export function normDoc(d) {
  d = d || {};
  const t = d.target || {};
  const u = d.units || {};
  const kL = { mm: 1, cm: 10, m: 1000, in: 25.4 }[u.length || 'mm'] || 1, kM = { g: 1, kg: 1000, lb: 453.59237, oz: 28.349523125 }[u.mass || 'g'] || 1;
  const comps = (Array.isArray(d) ? d : Array.isArray(d.components) ? d.components : []).map((p) => (kL === 1 && kM === 1 ? p : {
    ...p, mass: num(p.mass) * kM, pos: (p.pos || [0, 0, 0]).map((v) => num(v) * kL), size: p.size ? p.size.map((v) => num(v) * kL) : p.size,
    ...(p.inertia ? { inertia: tensorFrom(p.inertia)?.map((r) => r.map((v) => v * kM * kL * kL)) } : {}), ...(p.area ? { area: num(p.area) * kL * kL } : {}),
  }));
  const out = {
    format: 'drone-com', version: 1,
    name: String((!Array.isArray(d) && d.name) || 'Untitled drone').slice(0, 120),
    target: { mode: t.mode === 'custom' ? 'custom' : 'thrust', x: num(t.x), y: num(t.y), z: num(t.z) },
    components: comps.map(normPart),
  };
  if (!Array.isArray(d) && d.sky3 && typeof d.sky3 === 'object') out.sky3 = clone(d.sky3);
  return out;
}

// ------------------------------------------------------------------------------------------ physics (drone-com's)

export function massProps(parts) {
  let M = 0;
  const s = [0, 0, 0];
  for (const p of parts) { if (!p.on) continue; M += p.mass; for (let k = 0; k < 3; k++) s[k] += p.mass * p.pos[k]; }
  return { M, com: M > 0 ? s.map((v) => v / M) : null };
}
export function thrustCentre(parts) {
  const t = parts.filter((p) => p.on && p.thrust);
  return t.length ? [0, 1, 2].map((k) => t.reduce((a, p) => a + p.pos[k], 0) / t.length) : null;
}
export function targetPoint(d) {
  if (d.target.mode === 'thrust') { const t = thrustCentre(d.components); if (t) return t; }
  return [d.target.x, d.target.y, d.target.z];
}
const mm3 = (A, B) => A.map((r) => B[0].map((_, j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
const tr3 = (A) => [0, 1, 2].map((i) => [A[0][i], A[1][i], A[2][i]]);
/** three.js Euler 'XYZ' (R = Rx·Ry·Rz), degrees: drone-com's and parts.js's convention. */
export function rotMat(r) {
  const [a, b, c] = r.map((v) => v * D2R);
  const Rx = [[1, 0, 0], [0, Math.cos(a), -Math.sin(a)], [0, Math.sin(a), Math.cos(a)]];
  const Ry = [[Math.cos(b), 0, Math.sin(b)], [0, 1, 0], [-Math.sin(b), 0, Math.cos(b)]];
  const Rz = [[Math.cos(c), -Math.sin(c), 0], [Math.sin(c), Math.cos(c), 0], [0, 0, 1]];
  return mm3(mm3(Rx, Ry), Rz);
}
export function eulerXYZ(R) {
  const b = Math.asin(Math.max(-1, Math.min(1, R[0][2])));
  const [a, c] = Math.abs(R[0][2]) < 0.9999999 ? [Math.atan2(-R[1][2], R[2][2]), Math.atan2(-R[0][1], R[0][0])] : [Math.atan2(R[2][1], R[1][1]), 0];
  return [a, b, c].map((v) => +(v / D2R).toFixed(4) + 0);
}
function localInertia(p) {
  const [x, y, z] = p.size, m = p.mass;
  if (p.shape === 'cylinder') { const a = x / 2, b = y / 2; return [m * (b * b / 4 + z * z / 12), m * (a * a / 4 + z * z / 12), m * (a * a + b * b) / 4]; }
  if (p.shape === 'sphere') { const a = x / 2, b = y / 2, c = z / 2; return [m * (b * b + c * c) / 5, m * (a * a + c * c) / 5, m * (a * a + b * b) / 5]; }
  return [m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12];
}
/** Inertia tensor about `com` (g·mm²): each part's shape tensor (or CAD tensor) plus the parallel-axis terms. */
export function inertiaTensor(parts, com) {
  const I = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const p of parts) {
    if (!p.on || !p.mass) continue;
    let Iw = p.inertia;
    if (!Iw) { const L = localInertia(p), R = rotMat(p.rot); Iw = mm3(mm3(R, [[L[0], 0, 0], [0, L[1], 0], [0, 0, L[2]]]), tr3(R)); }
    const d = p.pos.map((v, k) => v - com[k]), dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I[i][j] += Iw[i][j] + p.mass * ((i === j ? dd : 0) - d[i] * d[j]);
  }
  return I;
}
/** Eigenvalues of a symmetric 3×3, descending (closed form). */
export function eigSym(A) {
  const p1 = A[0][1] ** 2 + A[0][2] ** 2 + A[1][2] ** 2;
  if (p1 < 1e-18 * (Math.abs(A[0][0]) + Math.abs(A[1][1]) + Math.abs(A[2][2]) + 1e-30)) return [A[0][0], A[1][1], A[2][2]].sort((a, b) => b - a);
  const q = (A[0][0] + A[1][1] + A[2][2]) / 3;
  const p = Math.sqrt(((A[0][0] - q) ** 2 + (A[1][1] - q) ** 2 + (A[2][2] - q) ** 2 + 2 * p1) / 6);
  const B = A.map((r, i) => r.map((v, j) => (v - (i === j ? q : 0)) / p));
  const det = B[0][0] * (B[1][1] * B[2][2] - B[1][2] * B[2][1]) - B[0][1] * (B[1][0] * B[2][2] - B[1][2] * B[2][0]) + B[0][2] * (B[1][0] * B[2][1] - B[1][1] * B[2][0]);
  const r = Math.max(-1, Math.min(1, det / 2)), phi = Math.acos(r) / 3;
  const e1 = q + 2 * p * Math.cos(phi), e3 = q + 2 * p * Math.cos(phi + (2 * Math.PI) / 3);
  return [e1, 3 * q - e1 - e3, e3];
}
/** A part's CAD tensor turned with a rotation change rot0 → p.rot (drone-com keeps the tensor when the gizmo rotates). */
export function rotateTensor(p, rot0) {
  if (!p.inertia) return p.inertia;
  const D = mm3(rotMat(p.rot), tr3(rotMat(rot0)));
  return mm3(mm3(D, p.inertia), tr3(D));
}
/** Mass (g) and share by `key` ('group' | 'role'), descending, parts that are on only. */
export function breakdown(parts, key = 'group') {
  const m = new Map();
  let M = 0;
  for (const p of parts) { if (!p.on) continue; const k = p[key] || '(none)'; m.set(k, (m.get(k) || 0) + p.mass); M += p.mass; }
  return [...m.entries()].map(([k, v]) => ({ key: k, mass: v, share: M > 0 ? v / M : 0 })).sort((a, b) => b.mass - a.mass);
}

// ------------------------------------------------------------------------------------------ frames and the simulator

const originOf = (doc) => (doc && doc.sky3 && Array.isArray(doc.sky3.origin) && doc.sky3.origin.length === 3 ? doc.sky3.origin.map(Number) : [0, 0, 0]);
/** Sim datum frame (m, FRD) → document coordinates (mm, FLU). */
export function simToDoc(doc, p) { const o = originOf(doc); return [p[0] * 1000 + o[0], -p[1] * 1000 + o[1], -p[2] * 1000 + o[2]]; }
/** Document coordinates (mm, FLU) → sim datum frame (m, FRD). */
export function docToSim(doc, p) { const o = originOf(doc); return [(p[0] - o[0]) / 1000, -(p[1] - o[1]) / 1000, -(p[2] - o[2]) / 1000]; }

/** Working document of a built vehicle: every model component (exportDroneCom), replaceGroups ['*']. */
export function docFromModel(model, exportDroneCom) {
  const d = normDoc(exportDroneCom(model));
  d.sky3 = { ...(d.sky3 || {}), replaceGroups: ['*'] };
  return d;
}

/** Generated mass groups of a document (the groups 'Apply' can replace one by one). */
export function docGroups(doc) { return [...new Set(doc.components.map((p) => p.group).filter(Boolean))].sort(); }

/**
 * params with params.parts built from the document. groups: null = the whole design (replaceGroups ['*']), else the
 * listed groups only (parts of other groups are left to the generator). partsFromJson: parts.js's (injected so this
 * module stays free of vehicle imports). The document itself is kept in params.parts.droneCom for the next edit.
 */
export function docToParams(params, doc, partsFromJson, { groups = null, baseGroups = null } = {}) {
  const d = clone(doc);
  const keep = groups ? new Set(groups) : null;
  const gen = baseGroups ? new Set(baseGroups) : null;
  // groups mode: the parts of the listed groups, plus added parts (no group, or a group the generator does not have
  // when baseGroups is given): they replace nothing
  const comps = d.components.filter((p) => p.mass > 0 && (!keep || !p.group || keep.has(p.group) || (gen && !gen.has(p.group))));
  const src = { ...d, components: comps, sky3: { ...(d.sky3 || {}), replaceGroups: groups ? [...groups] : ['*'] } };
  const parts = partsFromJson(src);
  const out = clone(params);
  out.parts = { ...parts, droneCom: { ...d, sky3: { ...(d.sky3 || {}), replaceGroups: src.sky3.replaceGroups } } };
  return out;
}

/**
 * Groups whose parts differ from the generated design `base` (a document of the model built without params.parts):
 * a part moved, turned, resized, re-massed, switched off, added or removed ('wiringMisc' never counts: that allowance follows
 * the other masses and is regenerated). 'Apply' in the default mode replaces only
 * these groups, so the generator keeps every other group (and follows later parameter edits there). Parts without a
 * group (or with a group the generator does not have) are always applied and do not count here. Tolerances: 0.01 mm, 0.01°, 0.001 g.
 */
export function changedGroups(doc, base) {
  // parts are matched by group, name and occurrence (generated designs repeat names, e.g. two 'wing-joint' items)
  const keyer = () => { const n = new Map(); return (p) => { const k = `${p.group}\u0000${p.name}`; const i = n.get(k) || 0; n.set(k, i + 1); return `${k}\u0000${i}`; }; };
  const near = (a, b, tol) => a.length === b.length && a.every((v, k) => Math.abs(v - b[k]) <= tol);
  const same = (p, q) => Math.abs(p.mass - q.mass) <= 1e-3 && p.on === q.on && p.shape === q.shape && near(p.pos, q.pos, 0.01) && near(p.rot, q.rot, 0.01)
    && near(p.size, q.size, 0.01) && JSON.stringify(p.inertia || null) === JSON.stringify(q.inertia || null);
  const kb = keyer(), kd = keyer();
  const bm = new Map(base.components.filter((p) => p.group).map((p) => [kb(p), p]));
  const out = new Set();
  const seen = new Set();
  const gen = new Set(base.components.map((p) => p.group).filter(Boolean));
  for (const p of doc.components) {
    if (!p.group || !gen.has(p.group)) continue;   // added parts replace nothing
    if (p.group === 'wiringMisc') continue;         // the wiring + misc allowance follows the other masses (locked here)
    const k = kd(p);
    const q = bm.get(k);
    seen.add(k);
    if (!q || !same(p, q)) out.add(p.group);
  }
  for (const [k, q] of bm) if (!seen.has(k) && q.group !== 'wiringMisc') out.add(q.group);
  return [...out].sort();
}

/**
 * 'Replace everything' for a mesh import: switch off every part that did not come from a mesh (the generated design and
 * other non-mesh parts), keeping earlier mesh imports, so several files dropped together build up the new design.
 * Returns the number of parts switched off. The caller also sets the apply mode to the whole design (replaceGroups ['*']).
 */
export function switchOffNonMesh(doc) {
  let n = 0;
  for (const p of doc.components) if (!p.mesh && p.on) { p.on = false; n++; }
  return n;
}

/** Document position change of a suggestion { kind: 'move', component, delta: [dx, dy, dz] (m, sim FRD) }; returns the part or null. */
export function applyMove(doc, change) {
  const p = doc.components.find((q) => q.name === change.component) || doc.components.find((q) => q.id === change.component);
  if (!p || !Array.isArray(change.delta)) return null;
  const d = change.delta.map((v) => Number(v) || 0);
  p.pos = [r2(p.pos[0] + d[0] * 1000), r2(p.pos[1] - d[1] * 1000), r2(p.pos[2] - d[2] * 1000)];
  return p;
}
/** params copy with a suggestion { kind: 'param', param: 'a.b.c', to } applied. */
export function applyParam(params, change) {
  const out = clone(params);
  if (!change || !change.param) throw new Error('suggestion has no parameter path');
  setPath(out, change.param, clone(change.to));
  return out;
}
export { getPath };

// ------------------------------------------------------------------------------------------ CSV (drone-com's)

export function toCsv(d) {
  const q = (v) => (/[",\n]/.test(String(v)) ? `"${String(v).replace(/"/g, '""')}"` : String(v));
  const head = ['name', 'mass_g', 'x_mm', 'y_mm', 'z_mm', 'size_x_mm', 'size_y_mm', 'size_z_mm', 'rot_x_deg', 'rot_y_deg', 'rot_z_deg', 'shape', 'color', 'included', 'thrust', 'role', 'group'];
  return [head.join(',')].concat(d.components.map((p) => [p.name, p.mass, ...p.pos, ...p.size, ...p.rot, p.shape, p.color, p.on, p.thrust, p.role || '', p.group || ''].map(q).join(','))).join('\n') + '\n';
}
export function parseCsv(text) {
  const rows = [];
  let row = [], cell = '', inQ = false;
  for (let i = 0; i < text.length; i++) {
    const ch = text[i];
    if (inQ) { if (ch === '"') { if (text[i + 1] === '"') { cell += '"'; i++; } else inQ = false; } else cell += ch; }
    else if (ch === '"') inQ = true;
    else if (ch === ',' || ch === ';' || ch === '\t') { row.push(cell); cell = ''; }
    else if (ch === '\n' || ch === '\r') { if (ch === '\r' && text[i + 1] === '\n') i++; row.push(cell); rows.push(row); row = []; cell = ''; }
    else cell += ch;
  }
  if (cell !== '' || row.length) { row.push(cell); rows.push(row); }
  return rows.filter((r) => r.some((c) => c.trim() !== ''));
}
export function csvToParts(text, lenF = 1, massF = 1) {
  const rows = parseCsv(text);
  if (!rows.length) throw new Error('the CSV is empty');
  const hasHead = rows[0].some((c) => /[a-z]/i.test(c) && !Number.isFinite(+c)) && !Number.isFinite(Number.parseFloat(rows[0][1]));
  const head = hasHead ? rows[0].map((h) => h.trim().toLowerCase()) : ['name', 'mass', 'x', 'y', 'z'];
  const col = (re) => head.findIndex((h) => re.test(h));
  const C = {
    name: col(/^(name|part|component|item|description)/), mass: col(/^(mass|weight|m\b|m_|g$|grams)/),
    x: col(/^(x|pos_?x|x_|cx|com_?x)\b|^x[_ ]/), y: col(/^(y|pos_?y|y_|cy|com_?y)\b|^y[_ ]/), z: col(/^(z|pos_?z|z_|cz|com_?z)\b|^z[_ ]/),
    sx: col(/^(size_?x|sx|length|len|dx|l\b)/), sy: col(/^(size_?y|sy|width|dy|w\b)/), sz: col(/^(size_?z|sz|height|dz|h\b)/),
    rx: col(/^(rot_?x|rx|roll)/), ry: col(/^(rot_?y|ry|pitch)/), rz: col(/^(rot_?z|rz|yaw)/),
    shape: col(/^shape/), color: col(/^(color|colour)/), on: col(/^(included|on|enabled)/), thrust: col(/^thrust/), role: col(/^role/), group: col(/^group/),
  };
  if (C.mass < 0 || C.x < 0 || C.y < 0 || C.z < 0) throw new Error('could not find mass, x, y and z columns');
  const g = (r, i, d) => (i >= 0 && r[i] !== undefined && r[i].trim() !== '' ? r[i].trim() : d);
  const b = (v) => !/^(false|0|no|n|off)$/i.test(String(v));
  return rows.slice(hasHead ? 1 : 0).map((r, i) => ({
    name: g(r, C.name, `Part ${i + 1}`), mass: num(g(r, C.mass, 0)) * massF,
    pos: [num(g(r, C.x, 0)) * lenF, num(g(r, C.y, 0)) * lenF, num(g(r, C.z, 0)) * lenF],
    size: [num(g(r, C.sx, 20 / lenF)) * lenF, num(g(r, C.sy, 20 / lenF)) * lenF, num(g(r, C.sz, 20 / lenF)) * lenF],
    rot: [num(g(r, C.rx, 0)), num(g(r, C.ry, 0)), num(g(r, C.rz, 0))],
    shape: String(g(r, C.shape, 'box')).toLowerCase(), color: g(r, C.color, ''), on: b(g(r, C.on, true)),
    thrust: C.thrust >= 0 ? b(g(r, C.thrust, false)) : /motor/i.test(g(r, C.name, '')),
    ...(g(r, C.role, '') ? { role: g(r, C.role, '') } : {}), ...(g(r, C.group, '') ? { group: g(r, C.group, '') } : {}),
  }));
}

/** Y-up → Z-up of a part: (x, y, z) → (x, −z, y); the box size and a CAD tensor turn with it (drone-com's import option). */
export function yUpPart(p) {
  const Y = [[1, 0, 0], [0, 0, -1], [0, 1, 0]];
  return { ...p, pos: [p.pos[0], -p.pos[2], p.pos[1]], size: [p.size[0], p.size[2], p.size[1]], rot: eulerXYZ(mm3(mm3(Y, rotMat(p.rot)), tr3(Y))), ...(p.inertia ? { inertia: mm3(mm3(Y, p.inertia), tr3(Y)) } : {}) };
}

/** Duplicate mirrored left / right: y → −y, rotations about x and z flip, a CAD tensor's xy / yz products flip. */
export function mirrorPart(p) {
  const name = /left/i.test(p.name) ? p.name.replace(/left/i, (m) => (m[0] === 'L' ? 'Right' : 'right')) : /right/i.test(p.name) ? p.name.replace(/right/i, (m) => (m[0] === 'R' ? 'Left' : 'left')) : `${p.name} (mirror)`;
  const q = { ...clone(p), id: newId(), name, pos: [p.pos[0], -p.pos[1], p.pos[2]], rot: [-p.rot[0], p.rot[1], -p.rot[2]] };
  if (q.inertia) q.inertia = q.inertia.map((r, i) => r.map((v, j) => (i !== j && (i === 1 || j === 1) ? -v : v)));
  return q;
}

/**
 * Display triangles of an imported mesh in the part's own frame: file units → mm, Y-up → Z-up as mesh.js does, minus the
 * part centre (mm, document frame before any offset), so the 3-D view draws it at the part's pos and rot.
 */
export function meshLocalPositions(positions, { units = 'mm', upAxis = 'z', center = [0, 0, 0] } = {}) {
  const s = { mm: 1, cm: 10, m: 1000, in: 25.4 }[units] || 1;
  const out = new Float32Array(positions.length);
  for (let i = 0; i + 2 < positions.length; i += 3) {
    let x = positions[i] * s, y = positions[i + 1] * s, z = positions[i + 2] * s;
    if (upAxis === 'y') { const t = y; y = -z; z = t; }
    out[i] = x - center[0]; out[i + 1] = y - center[1]; out[i + 2] = z - center[2];
  }
  return out;
}

/** Shift parts (and their mesh bounding boxes) by d (mm). */
export function shiftParts(parts, d) {
  for (const p of parts) {
    p.pos = p.pos.map((v, k) => v + d[k]);
    if (p.mesh && p.mesh.bbox) p.mesh.bbox = { min: p.mesh.bbox.min.map((v, k) => v + d[k]), max: p.mesh.bbox.max.map((v, k) => v + d[k]) };
  }
  return parts;
}

// ------------------------------------------------------------------------------------------ import routing

/** 'stl' | 'obj' | 'json' | 'csv' | 'js' | null from a file name. */
export function fileKind(name) {
  const ext = (/\.([a-z0-9]+)$/i.exec(String(name || '')) || [])[1]?.toLowerCase();
  return { stl: 'stl', obj: 'obj', json: 'json', csv: 'csv', txt: 'csv', js: 'js', mjs: 'js' }[ext] || null;
}

/** What a parsed JSON file is: 'drone-com' | 'parts' (bare parts array) | 'sky3-parts' | 'map' | 'run' | 'design' | null. */
export function classifyJson(j) {
  if (Array.isArray(j)) return j.length && j.every((p) => p && typeof p === 'object' && ('mass' in p) && Array.isArray(p.pos)) ? 'parts' : null;
  if (!j || typeof j !== 'object') return null;
  if (j.format === 'drone-com' || Array.isArray(j.components)) return 'drone-com';
  if (j.format === 'sky3-parts') return 'sky3-parts';
  if (j.format === 'sky3-mission-map' || (j.home && (j.mission || j.geofence || j.obstacles))) return 'map';
  if (Array.isArray(j.log) && (j.stats || j.summary)) return 'run';
  if ((j.params && typeof j.params === 'object') || j.vtolType || j.config || j.wing) return 'design';
  return null;
}

/** sky3-parts (params.parts, sim units) → drone-com components (mm, g, FLU; CAD tensor kept). */
export function partsFromSky3(parts, origin = [0, 0, 0]) {
  const T = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
  return (parts.items || []).map((it) => ({
    name: it.name, mass: +(it.mass * 1000).toFixed(3),
    pos: [it.pos[0] * 1000 + origin[0], -it.pos[1] * 1000 + origin[1], -it.pos[2] * 1000 + origin[2]].map((v) => +v.toFixed(2)),
    size: (it.dims || [0.02, 0.02, 0.02]).map((v) => Math.max(1, +(v * 1000).toFixed(1))),
    ...(Array.isArray(it.inertia) ? { inertia: mm3(mm3(T, it.inertia), T).map((r) => r.map((v) => +(v * 1e9).toPrecision(9))) } : {}),
    ...(it.role ? { role: it.role } : {}), ...(it.group ? { group: it.group } : {}),
    ...(it.area ? { area: +(it.area * 1e6).toFixed(1) } : {}), ...(it.mesh ? { mesh: it.mesh } : {}), ...(it.rotor ? { rotor: it.rotor } : {}),
    ...(it.tiltServo != null ? { tiltServo: it.tiltServo } : {}),
  }));
}

// ------------------------------------------------------------------------------------------ undo / redo

/** Snapshot history: push(state) after a change, undo() / redo() return the state to restore (or null). */
export function createHistory(limit = 300) {
  let cur = null;
  const back = [], fwd = [];
  return {
    reset(s) { cur = s; back.length = 0; fwd.length = 0; },
    push(s) { if (s === cur) return false; if (cur !== null) back.push(cur); if (back.length > limit) back.shift(); fwd.length = 0; cur = s; return true; },
    undo() { if (!back.length) return null; fwd.push(cur); cur = back.pop(); return cur; },
    redo() { if (!fwd.length) return null; back.push(cur); cur = fwd.pop(); return cur; },
    get current() { return cur; },
    get canUndo() { return back.length > 0; },
    get canRedo() { return fwd.length > 0; },
  };
}
