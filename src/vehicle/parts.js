// CAD parts pipeline: measured / CAD-exported components into the vehicle model, and the model's components out to the
// drone-com centre-of-mass calculator (a separate repository) and back.
//
//   Fusion 360 ──ExportDroneCOM.py──▶ drone-com JSON ◀──▶ drone-com app (drag parts, optimise the CG)
//                                         │  ▲
//                     importParts / partsFromJson│  │ exportDroneCom (node scripts/parts.js export)
//                                         ▼  │
//                       params.parts ──▶ buildVehicle ──▶ mass, CG, inertia, sensor mounts, thermal parts
//
// FRAMES AND UNITS. drone-com: millimetres, grams, x forward, y left, z up, origin wherever the CAD origin is. Sim:
// metres, kilograms, body FRD (x forward, y right, z down) about the vehicle DATUM (front wing-root quarter chord, the
// builder's reference point). `origin` is the position of the sim datum in drone-com coordinates (mm), so
//   p_sim = [ (x − ox), −(y − oy), −(z − oz) ] / 1000.
// Inertia: a part's tensor about its own centroid, from CAD (`inertia`, g·mm², drone-com axes: [[Ixx,Ixy,Ixz],…] or
// { xx, yy, zz, xy, xz, yz }) or from its shape (box / cylinder / sphere of `size`, rotated by `rot`, drone-com's
// three.js 'XYZ' Euler convention), transformed by T = diag(1, −1, −1) (I_sim = T I Tᵀ) and scaled to kg·m².
//
// EXTRA FIELDS (optional; drone-com keeps them when it saves): role ('battery' | 'motor' | 'esc' | 'avionics' | 'imu' |
// 'gnss' | 'mag' | 'rangefinder' | 'payload' | 'structure' | 'servo' | 'gear' | …), group (sim mass group; default
// from the role), area (wetted / exposed surface, mm², for the thermal model), material, mesh (path of an STL), rotor
// (name of the sim rotor a motor / ESC belongs to), tiltServo (name of the sim tilt servo the part moves with).
//
// params.parts = { items, replaceGroups?: ['payload', 'avionics', …] | ['*'], origin?, source? }
//   items are in sim units (see importParts); builder components of the listed groups are removed and the CAD parts
//   added ('*' replaces every generated mass item, including the wiring / misc allowance: the CAD model is complete).

const ROLE_GROUP = {
  battery: 'battery', motor: 'propulsion', esc: 'propulsion', prop: 'propulsion', avionics: 'avionics', imu: 'avionics',
  gnss: 'avionics', mag: 'avionics', rangefinder: 'avionics', radio: 'avionics', payload: 'payload', servo: 'servos',
  gear: 'gear', wing: 'wing', tail: 'tail', fuselage: 'fuselage', boom: 'booms', structure: 'structure', wiring: 'wiringMisc',
};

const D2R = Math.PI / 180;
const mm3 = (A, B) => A.map((r) => B[0].map((_, j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
const tr3 = (A) => [0, 1, 2].map((i) => [A[0][i], A[1][i], A[2][i]]);
function rotMat(r) {   // three.js Euler 'XYZ': R = Rx · Ry · Rz (drone-com's convention)
  const [a, b, c] = (r || [0, 0, 0]).map((v) => (Number(v) || 0) * D2R);
  const Rx = [[1, 0, 0], [0, Math.cos(a), -Math.sin(a)], [0, Math.sin(a), Math.cos(a)]];
  const Ry = [[Math.cos(b), 0, Math.sin(b)], [0, 1, 0], [-Math.sin(b), 0, Math.cos(b)]];
  const Rz = [[Math.cos(c), -Math.sin(c), 0], [Math.sin(c), Math.cos(c), 0], [0, 0, 1]];
  return mm3(mm3(Rx, Ry), Rz);
}
/** Principal-axis inertia (g·mm²) of a drone-com shape of `size` (mm) and mass (g); identical to drone-com's. */
function localInertia(shape, size, m) {
  const [x, y, z] = size;
  if (shape === 'cylinder') { const a = x / 2, b = y / 2; return [m * (b * b / 4 + z * z / 12), m * (a * a / 4 + z * z / 12), m * (a * a + b * b) / 4]; }
  if (shape === 'sphere') { const a = x / 2, b = y / 2, c = z / 2; return [m * (b * b + c * c) / 5, m * (a * a + c * c) / 5, m * (a * a + b * b) / 5]; }
  return [m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12];
}
function tensorOf(v) {
  if (!v) return null;
  if (Array.isArray(v) && v.length === 3 && Array.isArray(v[0])) return v.map((r) => r.map(Number));
  if (typeof v === 'object' && Number.isFinite(v.xx)) {
    const { xx, yy, zz, xy = 0, xz = 0, yz = 0 } = v;
    return [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]];
  }
  throw new Error('parts: inertia must be a 3×3 array or { xx, yy, zz, xy, xz, yz }');
}
const T = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
/** XYZ Euler angles (deg) of a rotation matrix, three.js 'XYZ' convention (inverse of rotMat). */
function eulerXYZ(R) {
  const b = Math.asin(Math.max(-1, Math.min(1, R[0][2])));
  let a, c;
  if (Math.abs(R[0][2]) < 0.9999999) { a = Math.atan2(-R[1][2], R[2][2]); c = Math.atan2(-R[0][1], R[0][0]); }
  else { a = Math.atan2(R[2][1], R[1][1]); c = 0; }
  return [a, b, c].map((v) => +(v / D2R).toFixed(4));
}
// unit conversions for a document's optional `units` block (drone-com writes mm / g)
const LEN = { mm: 1, cm: 10, m: 1000, in: 25.4 };
const MASS = { g: 1, kg: 1000, lb: 453.59237, oz: 28.349523125 };
function physical(I, name) {
  const d = [I[0][0], I[1][1], I[2][2]], tol = 1e-9 * Math.max(...d.map(Math.abs), 1e-30);
  const ok = I.every((r) => r.every(Number.isFinite)) && d.every((v) => v >= -tol)
    && d[0] + d[1] >= d[2] - tol && d[1] + d[2] >= d[0] - tol && d[0] + d[2] >= d[1] - tol
    && Math.abs(I[0][1] - I[1][0]) <= tol + 1e-9 * Math.abs(I[0][1]) && Math.abs(I[0][2] - I[2][0]) <= tol + 1e-9 * Math.abs(I[0][2]) && Math.abs(I[1][2] - I[2][1]) <= tol + 1e-9 * Math.abs(I[1][2]);
  if (!ok) throw new Error(`parts: ${name}: inertia is not a physical tensor (needs a symmetric matrix with non-negative moments that satisfy the triangle inequality)`);
  return I;
}

/**
 * drone-com document (or its component list) → params.parts.
 * @param {object} doc drone-com JSON { format: 'drone-com', components: [...], sky3?: { origin, replaceGroups } }
 * @param {{origin?:number[], replaceGroups?:string[], includeOff?:boolean}} [opts]
 */
export function importParts(doc, opts = {}) {
  const list = Array.isArray(doc) ? doc : doc && doc.components;
  if (!Array.isArray(list)) throw new Error('parts: expected a drone-com document with components[]');
  const meta = (!Array.isArray(doc) && doc.sky3) || {};
  const u = (!Array.isArray(doc) && doc.units) || {};
  const kL = LEN[u.length || 'mm'], kM = MASS[u.mass || 'g'];
  if (!kL || !kM) throw new Error(`parts: unsupported units ${JSON.stringify(u)} (length: ${Object.keys(LEN).join('|')}; mass: ${Object.keys(MASS).join('|')})`);
  const o = opts.origin || meta.origin || [0, 0, 0];
  if (!Array.isArray(o) || o.length !== 3 || !o.every(Number.isFinite)) throw new Error(`parts: origin must be 3 finite numbers (mm), got ${JSON.stringify(o)}`);
  const items = [];
  for (const [i, p] of list.entries()) {
    if (!p || typeof p !== 'object') throw new Error(`parts: component ${i + 1} is not an object`);
    if (p.on === false && !opts.includeOff) continue;
    const name = p.name != null ? String(p.name) : `part ${i + 1}`;
    const mRaw = p.mass == null || p.mass === '' ? 0 : Number(p.mass);
    if (!Number.isFinite(mRaw) || mRaw < 0) throw new Error(`parts: ${name}: mass must be a non-negative number, got ${JSON.stringify(p.mass)}`);
    const mG = mRaw * kM;
    if (!(mG > 0)) continue;   // zero-mass placeholders are skipped
    const num3 = (v, what, def) => {
      if (v == null) return def;
      const a = Array.isArray(v) ? v.map(Number) : null;
      if (!a || a.length !== 3 || !a.every(Number.isFinite)) throw new Error(`parts: ${name}: ${what} must be 3 finite numbers, got ${JSON.stringify(v)}`);
      return a;
    };
    const pos = num3(p.pos, 'pos', [0, 0, 0]).map((v) => v * kL);
    const size = num3(p.size, 'size', [0, 0, 0]).map((v) => Math.abs(v) * kL);
    const shape = ['box', 'cylinder', 'sphere'].includes(p.shape) ? p.shape : 'box';
    const R = rotMat(p.rot);
    let I = tensorOf(p.inertia);
    if (I) I = physical(I.map((r) => r.map((v) => v * kM * kL * kL)), name);
    else {
      const L = localInertia(shape, size, mG);
      I = mm3(mm3(R, [[L[0], 0, 0], [0, L[1], 0], [0, 0, L[2]]]), tr3(R));
    }
    const Is = mm3(mm3(T, I), T).map((r) => r.map((v) => v * 1e-9));   // g·mm² → kg·m², drone-com → sim axes
    const role = p.role || guessRole(name);
    // axis-aligned extent of the rotated part (sim axes are drone-com's up to sign): used for the 3-D box, the battery
    // bay packaging check and the thermal model, so a part turned 90° occupies its turned footprint
    const dims = [0, 1, 2].map((r) => (Math.abs(R[r][0]) * size[0] + Math.abs(R[r][1]) * size[1] + Math.abs(R[r][2]) * size[2]) / 1000);
    const area = p.area == null || p.area === '' ? NaN : Number(p.area) * kL * kL;
    items.push({
      name, group: p.group || ROLE_GROUP[role] || 'cad', role,
      mass: mG / 1000,
      pos: [(pos[0] - o[0]) / 1000, -(pos[1] - o[1]) / 1000, -(pos[2] - o[2]) / 1000],
      shape: 'inertia', inertia: Is, dims,
      ...(Number.isFinite(area) && area > 0 ? { area: area * 1e-6 } : {}),
      ...(p.material ? { material: p.material } : {}),
      ...(p.mesh ? { mesh: p.mesh } : {}),
      ...(p.rotor ? { rotor: p.rotor } : {}),
      ...(p.tiltServo != null ? { tiltServo: p.tiltServo } : {}),
      ...(p.thrust ? { thrust: true } : {}),
    });
  }
  return { source: 'drone-com', name: Array.isArray(doc) ? undefined : doc.name, origin: o, replaceGroups: groupList(opts.replaceGroups || meta.replaceGroups || []), items };
}

const groupList = (g) => (Array.isArray(g) ? g : typeof g === 'string' ? g.split(',') : []).map((s) => String(s).trim()).filter(Boolean);

/**
 * Role from common part names (used when a CAD export has no role field). Battery accessories (tray, connector, strap…)
 * are not batteries; when several rules match, the keyword that comes first in the name wins ("Compass (in GNSS puck)"
 * is a magnetometer, "GPS + compass module" a GNSS receiver).
 */
export function guessRole(name) {
  const n = String(name ?? '').toLowerCase();
  if (/batt|lipo|li-?ion|\bpack\b/.test(n)) {
    if (/connector|cable|lead|wire|xt\d+|plug/.test(n)) return 'wiring';
    if (/tray|holder|strap|mount|bracket|cover|door|plate|box|foam|velcro/.test(n)) return 'structure';
  }
  const rules = [
    [/batt|lipo|li-?ion|\bpack\b/, 'battery'], [/\besc\b|speed controller/, 'esc'], [/motor/, 'motor'], [/prop(eller)?\b/, 'prop'],
    [/gps|gnss|rtk/, 'gnss'], [/\bimu\b/, 'imu'], [/compass|magnetometer|\bmag\b/, 'mag'], [/lidar|rangefinder|sonar/, 'rangefinder'],
    [/flight controller|autopilot|pixhawk|\bfc\b|cube|companion|jetson|raspberry|avionics/, 'avionics'],
    [/radio|telemetry|receiver|\brx\b|vtx|antenna/, 'radio'], [/camera|gimbal|payload/, 'payload'], [/servo/, 'servo'],
    [/gear|skid|leg/, 'gear'], [/wing/, 'wing'], [/tail|fin|stab/, 'tail'], [/fuselage|body|frame|plate|arm|boom/, 'structure'],
  ];
  let best = null;
  for (const [re, r] of rules) { const m = re.exec(n); if (m && (!best || m.index < best.i)) best = { i: m.index, r }; }
  return best ? best.r : 'structure';
}

/** Parts from parsed JSON (drone-com document, a bare drone-com component array, or sky3-parts). Reading the file is
 *  left to the caller (scripts/lib/partsFile.js in Node, a file input in the browser). */
export function partsFromJson(json, opts = {}) {
  if (json && json.format === 'sky3-parts') {
    const out = { replaceGroups: [], ...json, ...(opts.replaceGroups ? { replaceGroups: opts.replaceGroups } : {}) };
    return { ...out, replaceGroups: groupList(out.replaceGroups) };
  }
  if (Array.isArray(json) || (json && (json.format === 'drone-com' || Array.isArray(json.components)))) return importParts(json, opts);
  throw new Error(`parts: unknown file format '${json && json.format}' (expected a drone-com document or 'sky3-parts')`);
}

/**
 * Builder hook: apply params.parts to the component list `comps` (datum frame). Removes the generated components of
 * the replaced groups and appends the CAD parts. Returns { replacedAll, removed, added }.
 */
export function applyParts(comps, parts, servoNames = [], tiltServos = null) {
  if (!parts) return { replacedAll: false, removed: 0, added: 0, unmatchedGroups: [] };
  const rg = new Set(groupList(parts.replaceGroups));
  const all = rg.has('*');
  // 'wiringMisc' is valid although it is not in comps yet: the builder adds the wiring + misc allowance after the parts
  // (at the CG of the other masses); replacing it drops that allowance (replacedAll)
  const present = new Set([...comps.map((c) => c.group), 'wiringMisc']);
  const unmatchedGroups = [...rg].filter((g) => g !== '*' && !present.has(g));
  if (unmatchedGroups.length) throw new Error(`parts: replaceGroups ${unmatchedGroups.map((g) => `'${g}'`).join(', ')} match no generated component (groups: ${[...present].sort().join(', ')}, or '*')`);
  let removed = 0;
  for (let i = comps.length - 1; i >= 0; i--) if (all || rg.has(comps[i].group)) { comps.splice(i, 1); removed++; }
  let added = 0;
  const tilts = tiltServos || servoNames.map((_, j) => j);
  for (const it of parts.items || []) {
    if (!(it.mass > 0)) continue;
    if (!Array.isArray(it.pos) || it.pos.length !== 3 || !it.pos.every(Number.isFinite)) throw new Error(`parts: ${it.name}: pos must be 3 finite numbers (m)`);
    const c = { ...it, pos: it.pos.slice(), cad: true };
    if (c.tiltServo != null) {
      const j = typeof c.tiltServo === 'string' ? servoNames.indexOf(c.tiltServo) : Number.isInteger(c.tiltServo) ? c.tiltServo : -1;
      if (!tilts.includes(j)) throw new Error(`parts: ${it.name}: '${c.tiltServo}' is not a tilt servo of this design (tilt servos: ${tilts.map((k) => servoNames[k]).join(', ') || 'none'})`);
      c.tiltServo = j;
    }
    comps.push(c);
    added++;
  }
  return { replacedAll: all || rg.has('wiringMisc'), removed, added, unmatchedGroups };
}

/**
 * Model components → drone-com document (mm, g, x fwd / y left / z up, origin at the sim datum by default), so the
 * vehicle opens in the CG calculator. Each component keeps its role / group, and a sky3 block records the frame.
 * @param {object} model built vehicle
 * @param {{origin?:number[], name?:string}} [opts] origin: where the sim datum goes in drone-com coordinates (mm)
 */
export function exportDroneCom(model, opts = {}) {
  const o = opts.origin || [0, 0, 0];
  const cg = model.cgDatum || [0, 0, 0];
  const PAL = { battery: '#f2b134', propulsion: '#d6457a', avionics: '#3b8ea5', payload: '#7a5cd6', wing: '#8fa3b8', tail: '#8fa3b8', fuselage: '#c9ced6', booms: '#555b66', gear: '#2b2f36', servos: '#4f9d69', tilt: '#4f9d69', wiringMisc: '#999999' };
  const components = (model.components || []).map((c) => {
    // model components are about the CG (body frame); back to the datum
    const pd = [c.pos[0] + cg[0], c.pos[1] + cg[1], c.pos[2] + cg[2]];
    const d = c.dims || [0.02, 0.02, 0.02];
    // drone-com cylinders lie along their z axis: turn the sim cylinder (dims [L, 2r, 2r] along `axis`) onto it
    let rot = [0, 0, 0], sz = d;
    if (c.shape === 'cylinder') {
      const ax = Array.isArray(c.axis) ? c.axis : { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] }[c.axis || 'x'];
      const a = [ax[0], -ax[1], -ax[2]], n = Math.hypot(...a) || 1, z = a.map((v) => v / n);
      // rotation taking ẑ to z (Rodrigues about ẑ × z)
      const k = [-z[1], z[0], 0], s = Math.hypot(k[0], k[1]), cth = z[2];
      let R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
      if (s > 1e-12) {
        const kx = k[0] / s, ky = k[1] / s, v = 1 - cth;
        R = [[cth + kx * kx * v, kx * ky * v, ky * s], [kx * ky * v, cth + ky * ky * v, -kx * s], [-ky * s, kx * s, cth]];
      } else if (cth < 0) R = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
      rot = eulerXYZ(R); sz = [d[1], d[2], d[0]];
    }
    return {
      name: c.name, mass: +(c.mass * 1000).toFixed(3),
      pos: [+(pd[0] * 1000 + o[0]).toFixed(2), +(-pd[1] * 1000 + o[1]).toFixed(2), +(-pd[2] * 1000 + o[2]).toFixed(2)],
      rot, size: sz.map((v) => Math.max(1, +(Math.abs(v) * 1000).toFixed(1))),
      shape: c.shape === 'cylinder' ? 'cylinder' : 'box', color: PAL[c.group] || '#a0a7b4', on: true, thrust: c.group === 'propulsion' && /motor/.test(c.name),
      group: c.group, ...(c.role ? { role: c.role } : {}),
      // exact central tensor (g·mm², drone-com axes) so a re-import reproduces the sim's inertia
      ...(Array.isArray(c.inertia) ? { inertia: mm3(mm3(T, c.inertia), T).map((r) => r.map((v) => +(v * 1e9).toPrecision(9))) } : {}),
      ...(c.area ? { area: +(c.area * 1e6).toFixed(1) } : {}),
      ...(c.material ? { material: c.material } : {}),
      ...(c.mesh ? { mesh: c.mesh } : {}),
      ...(c.rotor ? { rotor: c.rotor } : {}),
      ...(Number.isInteger(c.tiltServo) && model.servos && model.servos[c.tiltServo] ? { tiltServo: model.servos[c.tiltServo].name } : {}),
    };
  });
  return {
    format: 'drone-com', version: 1, name: opts.name || model.name || model.id,
    target: { mode: 'thrust', x: 0, y: 0, z: 0 }, components,
    sky3: { origin: o, model: model.id, note: 'Exported from sky3-evtol-sim. Positions: mm, x forward, y left, z up; origin = sim datum + origin.' },
  };
}

/** Sensor mounting positions (body FRD about the CG, m) from parts with sensor roles, for SensorSuite offsets. */
export function sensorMountsFromModel(model) {
  const out = {};
  for (const c of model.components || []) {
    const r = c.role;
    if (!r) continue;
    const key = r === 'gnss' ? 'gnss' : r === 'imu' ? 'imu' : r === 'mag' ? 'mag' : r === 'rangefinder' ? 'range' : null;
    if (key && !out[key]) out[key] = c.pos.slice();
  }
  return out;
}
