// CAD parts pipeline: measured / CAD-exported components into the vehicle model, and the model's components out to the
// drone-com centre-of-mass calculator (https://github.com/MightyMark3/drone-com) and back.
//
//   Fusion 360 ──ExportDroneCOM.py──▶ drone-com JSON ◀──▶ drone-com app (drag parts, optimise the CG)
//                                         │  ▲
//                     importParts / loadPartsFile │  │ exportDroneCom (node scripts/parts.js export)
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

/**
 * drone-com document (or its component list) → params.parts.
 * @param {object} doc drone-com JSON { format: 'drone-com', components: [...], sky3?: { origin, replaceGroups } }
 * @param {{origin?:number[], replaceGroups?:string[], includeOff?:boolean}} [opts]
 */
export function importParts(doc, opts = {}) {
  const list = Array.isArray(doc) ? doc : doc.components;
  if (!Array.isArray(list)) throw new Error('parts: expected a drone-com document with components[]');
  const meta = (!Array.isArray(doc) && doc.sky3) || {};
  const o = opts.origin || meta.origin || [0, 0, 0];
  const items = [];
  for (const [i, p] of list.entries()) {
    if (p.on === false && !opts.includeOff) continue;
    const mG = Number(p.mass) || 0;
    if (!(mG > 0)) continue;
    const pos = p.pos || [0, 0, 0];
    const size = p.size || [0, 0, 0];
    const shape = ['box', 'cylinder', 'sphere'].includes(p.shape) ? p.shape : 'box';
    let I = tensorOf(p.inertia);
    if (!I) {
      const L = localInertia(shape, size, mG), R = rotMat(p.rot);
      I = mm3(mm3(R, [[L[0], 0, 0], [0, L[1], 0], [0, 0, L[2]]]), tr3(R));
    }
    const Is = mm3(mm3(T, I), T).map((r) => r.map((v) => v * 1e-9));   // g·mm² → kg·m², drone-com → sim axes
    const role = p.role || guessRole(p.name || '');
    items.push({
      name: String(p.name || `part ${i + 1}`), group: p.group || ROLE_GROUP[role] || 'cad', role,
      mass: mG / 1000,
      pos: [(pos[0] - o[0]) / 1000, -(pos[1] - o[1]) / 1000, -(pos[2] - o[2]) / 1000],
      shape: 'inertia', inertia: Is, dims: size.map((v) => v / 1000),
      ...(Number.isFinite(p.area) ? { area: p.area * 1e-6 } : {}),
      ...(p.material ? { material: p.material } : {}),
      ...(p.mesh ? { mesh: p.mesh } : {}),
      ...(p.rotor ? { rotor: p.rotor } : {}),
      ...(p.tiltServo != null ? { tiltServo: p.tiltServo } : {}),
      ...(p.thrust ? { thrust: true } : {}),
    });
  }
  return { source: 'drone-com', name: doc.name, origin: o, replaceGroups: opts.replaceGroups || meta.replaceGroups || [], items };
}

/** Role from common part names (used when a CAD export has no role field). */
export function guessRole(name) {
  const n = name.toLowerCase();
  const rules = [
    [/batt|lipo|li-?ion|pack/, 'battery'], [/\besc\b|speed controller/, 'esc'], [/motor/, 'motor'], [/prop(eller)?\b/, 'prop'],
    [/gps|gnss|rtk/, 'gnss'], [/\bimu\b/, 'imu'], [/compass|magnetometer|\bmag\b/, 'mag'], [/lidar|rangefinder|sonar/, 'rangefinder'],
    [/flight controller|autopilot|pixhawk|\bfc\b|cube|companion|jetson|raspberry|avionics/, 'avionics'],
    [/radio|telemetry|receiver|\brx\b|vtx|antenna/, 'radio'], [/camera|gimbal|payload/, 'payload'], [/servo/, 'servo'],
    [/gear|skid|leg/, 'gear'], [/wing/, 'wing'], [/tail|fin|stab/, 'tail'], [/fuselage|body|frame|plate|arm|boom/, 'structure'],
  ];
  for (const [re, r] of rules) if (re.test(n)) return r;
  return 'structure';
}

/** Read a parts file: drone-com JSON, or sky3 'sky3-parts' JSON (already in sim units). Node only. */
export function loadPartsFile(file, opts = {}) {
  // dynamic require of fs keeps this module importable in the browser bundle
  const fs = globalThis.process?.getBuiltinModule ? globalThis.process.getBuiltinModule('fs') : null;
  if (!fs) throw new Error('loadPartsFile: needs Node ≥ 20.16 (process.getBuiltinModule)');
  return partsFromJson(JSON.parse(fs.readFileSync(file, 'utf8')), opts);
}

/** Parts from parsed JSON (drone-com or sky3-parts). */
export function partsFromJson(json, opts = {}) {
  if (json.format === 'sky3-parts') return { replaceGroups: [], ...json, ...(opts.replaceGroups ? { replaceGroups: opts.replaceGroups } : {}) };
  if (json.format === 'drone-com' || Array.isArray(json.components)) return importParts(json, opts);
  throw new Error(`parts: unknown file format '${json.format}'`);
}

/**
 * Builder hook: apply params.parts to the component list `comps` (datum frame). Removes the generated components of
 * the replaced groups and appends the CAD parts. Returns { replacedAll, removed, added }.
 */
export function applyParts(comps, parts, servoNames = []) {
  if (!parts) return { replacedAll: false, removed: 0, added: 0 };
  const rg = new Set(parts.replaceGroups || []);
  const all = rg.has('*');
  let removed = 0;
  for (let i = comps.length - 1; i >= 0; i--) if (all || rg.has(comps[i].group)) { comps.splice(i, 1); removed++; }
  let added = 0;
  for (const it of parts.items || []) {
    if (!(it.mass > 0)) continue;
    if (!Array.isArray(it.pos) || it.pos.length !== 3 || !it.pos.every(Number.isFinite)) throw new Error(`parts: ${it.name}: pos must be 3 finite numbers (m)`);
    const c = { ...it, pos: it.pos.slice(), cad: true };
    if (typeof c.tiltServo === 'string') {
      const j = servoNames.indexOf(c.tiltServo);
      if (j < 0) throw new Error(`parts: ${it.name}: unknown tilt servo '${c.tiltServo}' (have ${servoNames.join(', ')})`);
      c.tiltServo = j;
    }
    comps.push(c);
    added++;
  }
  return { replacedAll: all || rg.has('wiringMisc'), removed, added };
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
    return {
      name: c.name, mass: +(c.mass * 1000).toFixed(3),
      pos: [+(pd[0] * 1000 + o[0]).toFixed(2), +(-pd[1] * 1000 + o[1]).toFixed(2), +(-pd[2] * 1000 + o[2]).toFixed(2)],
      rot: [0, 0, 0], size: d.map((v) => Math.max(1, +(Math.abs(v) * 1000).toFixed(1))),
      shape: c.shape === 'cylinder' ? 'cylinder' : 'box', color: PAL[c.group] || '#a0a7b4', on: true, thrust: c.group === 'propulsion' && /motor/.test(c.name),
      group: c.group, ...(c.role ? { role: c.role } : {}),
      // exact central tensor (g·mm², drone-com axes) so a re-import reproduces the sim's inertia
      ...(Array.isArray(c.inertia) ? { inertia: mm3(mm3(T, c.inertia), T).map((r) => r.map((v) => +(v * 1e9).toPrecision(9))) } : {}),
      ...(c.area ? { area: +(c.area * 1e6).toFixed(1) } : {}),
      ...(c.material ? { material: c.material } : {}),
      ...(c.mesh ? { mesh: c.mesh } : {}),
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
