// CAD mesh import: STL / OBJ files (Fusion 360, SolidWorks, Onshape, any slicer or CAD tool) → triangle soups → exact
// mass properties → drone-com parts, so a part can be dropped into the sim without a CAD plug-in (docs/CAD_AND_SUGGESTIONS.md).
//
//   parseMesh(data, fileName)          ArrayBuffer | Uint8Array | string → { format, objects: [{ name, positions, triCount }] }
//   meshMassProps(positions)           → { volume, centroid, inertia, bbox, area, closed, triCount, model, unitMass, … }
//   meshToParts(objects, opts)         → { parts (drone-com components), units, unitsGuessed, warnings, totalMass, cg }
//   meshDocument(parts, opts)          → drone-com document { format: 'drone-com', components, sky3 } for importParts
//   decimateForDisplay(positions, n)   → Float32Array with ≤ n triangles (vertex clustering) for the 3-D view
//
// FORMATS. Binary STL (80-byte header, uint32 count, 50 bytes per facet; recognised by its exact length even when the
// header starts with "solid"), ASCII STL (every `solid … endsolid` block is one object; loops with more than three
// vertices are fan-triangulated), Wavefront OBJ (`o` / `g` start an object, groups of the same name are merged; faces
// `f a b c …` with `v`, `v/vt`, `v//vn`, `v/vt/vn` forms and negative (relative) indices; polygons fan-triangulated;
// `vt`, `vn`, materials and the optional w coordinate ignored). positions hold 9 floats per triangle (x0 y0 z0 x1 … z2),
// in the file's units and axes.
//
// MASS PROPERTIES (unit density). Divergence theorem over the closed surface (Eberly, "Polyhedral Mass Properties
// (Revisited)", 2002; Mirtich 1996): per triangle with d = (p1 − p0) × (p2 − p0), the integrals of 1, x, y, z, x², y², z²,
// xy, yz, zx over the enclosed volume follow from polynomial sub-expressions of the vertex coordinates, exactly (no
// quadrature error). The vertices are shifted to the bounding-box centre first, so a part far from the CAD origin keeps
// its precision. A mesh wound inside-out gives the same integrals with the opposite sign: the signs of all of them are
// flipped together when the volume comes out negative, so either winding gives the same result.
//   inertia = central inertia TENSOR (Jxx = ∫(y² + z²) dV, Jxy = −∫xy dV, … about the centroid; the convention of
//   massprops.js and of drone-com's `inertia` field), in mesh units⁵ at unit density.
// CLOSED / SHELL FALLBACK. Vertices are welded on their exact float32 bit patterns; the mesh is `closed` when every
// edge is shared by an even number of triangles whose directed uses cancel (watertight and consistently wound). An open
// or inconsistently wound mesh, or one with a volume below 1e-9 of its bounding-box diagonal cubed (a single surface),
// falls back to a THIN-SHELL model: mass proportional to area, triangle second moments ∫ r rᵀ dA = A/12 (Σ_k v_k v_kᵀ
// + s sᵀ), s = v0 + v1 + v2; inertia then per unit areal density (mesh units⁴), model: 'shell', and a warning.
//
// PARTS (drone-com frame: mm, g, x forward, y left, z up; inertia g·mm² about the part's own centroid). Units: 'mm' |
// 'cm' | 'm' | 'in'; when not given they are guessed from the largest bounding-box extent of all objects together
// (≥ 10 → mm, 3–10 → cm, < 3 → m: a drone part or airframe is taken to be 10 mm … 5 m long; inches are never guessed)
// and the guess is reported. upAxis 'y' converts a Y-up export to drone-com's Z-up by +90° about x: (x, y, z) →
// (x, −z, y). Mass: opts.masses[objectName] (g) when given, else density × volume (default density 1250 kg/m³, solid
// PLA ≈ 1240; printed parts with infill weigh less: weigh them and pass `masses`), for a shell density × area ×
// shellThickness (default 2 mm). Inertia is the unit-density tensor scaled to the part mass. pos = centroid (+ offset, mm),
// size = bounding-box extent; role from the object name (parts.js guessRole) unless opts.role is given.
//
// DEVIATIONS / LIMITS. Self-intersecting or overlapping shells are integrated as given (overlaps count twice). Welding
// on exact bit patterns does not join vertices that differ in the last float bit (rare in CAD exports; such meshes
// report as open and use the shell model, with a warning). No dependencies, no DOM / fs: runs in Node and the browser.

import { guessRole } from './parts.js';

const UNIT_MM = { mm: 1, cm: 10, m: 1000, in: 25.4 };

// ------------------------------------------------------------------------------------------ parsing

class FloatBuf {
  constructor(n = 1024) { this.a = new Float32Array(n); this.n = 0; }
  push3(x, y, z) {
    if (this.n + 3 > this.a.length) { const b = new Float32Array(this.a.length * 2); b.set(this.a); this.a = b; }
    this.a[this.n++] = x; this.a[this.n++] = y; this.a[this.n++] = z;
  }
  out() { return this.a.slice(0, this.n); }
}

function toBytes(data) {
  if (data instanceof Uint8Array) return data;
  if (data instanceof ArrayBuffer) return new Uint8Array(data);
  if (ArrayBuffer.isView(data)) return new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
  throw new Error('mesh: data must be an ArrayBuffer, a Uint8Array or a string');
}

const baseName = (f) => String(f || '').replace(/^.*[\\/]/, '').replace(/\.[^.]*$/, '') || 'mesh';

/**
 * Parse an STL (binary or ASCII) or OBJ file.
 * @param {ArrayBuffer|Uint8Array|string} data file contents
 * @param {string} [fileName] used for the format hint (extension) and default object names
 * @returns {{format:'stl'|'obj', objects:{name:string, positions:Float32Array, triCount:number}[]}}
 */
export function parseMesh(data, fileName = '') {
  const ext = (/\.([a-z0-9]+)$/i.exec(String(fileName)) || [])[1]?.toLowerCase() || '';
  if (typeof data === 'string') return parseText(data, ext, fileName);
  const u8 = toBytes(data);
  if (u8.byteLength >= 84) {
    const n = new DataView(u8.buffer, u8.byteOffset, u8.byteLength).getUint32(80, true);
    if (84 + 50 * n === u8.byteLength && ext !== 'obj') return { format: 'stl', objects: [parseBinarySTL(u8, n, fileName)] };
  }
  const text = new TextDecoder('utf-8').decode(u8);
  return parseText(text, ext, fileName);
}

function parseText(text, ext, fileName) {
  const head = text.slice(0, 1024);
  if (ext === 'obj') return { format: 'obj', objects: parseOBJ(text, fileName) };
  if (/^\s*solid\b/.test(head) && (ext === 'stl' || /\bfacet\b|\bendsolid\b/.test(text.slice(0, 1 << 16)))) return { format: 'stl', objects: parseAsciiSTL(text, fileName) };
  if (/^\s*(v|f|o|g)\s/m.test(head) || ext === 'obj') return { format: 'obj', objects: parseOBJ(text, fileName) };
  if (/^\s*solid\b/.test(head)) return { format: 'stl', objects: parseAsciiSTL(text, fileName) };
  throw new Error(`mesh: ${fileName || 'data'} is not a binary STL (length does not match its facet count), an ASCII STL or an OBJ file`);
}

function parseBinarySTL(u8, n, fileName) {
  const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
  const pos = new Float32Array(9 * n);
  let o = 84, k = 0;
  for (let i = 0; i < n; i++, o += 50) {
    // skip the facet normal (12 bytes): it is recomputed from the winding where needed
    for (let j = 12; j < 48; j += 4) pos[k++] = dv.getFloat32(o + j, true);
  }
  // header text as the object name when it is printable, else the file name
  let hdr = '';
  for (let i = 0; i < 80 && u8[i]; i++) hdr += String.fromCharCode(u8[i]);
  hdr = hdr.replace(/^solid\s*/i, '').trim();
  const name = hdr && /^[\x20-\x7e]+$/.test(hdr) && !/^(binary|exported|stl)\b/i.test(hdr) ? hdr.slice(0, 64) : baseName(fileName);
  return { name, positions: pos, triCount: n };
}

function parseAsciiSTL(text, fileName) {
  const objects = [];
  let cur = null, loop = [];
  const lines = text.split('\n');
  const start = (name) => { cur = { name: name || `${baseName(fileName)}${objects.length ? `#${objects.length + 1}` : ''}`, buf: new FloatBuf() }; objects.push(cur); };
  for (let li = 0; li < lines.length; li++) {
    const s = lines[li].trim();
    if (!s) continue;
    const c = s.charCodeAt(0);
    if (c === 118 /* v */ && s.startsWith('vertex')) {
      const t = s.split(/\s+/);
      loop.push(+t[1], +t[2], +t[3]);
    } else if (c === 101 /* e */ && s.startsWith('endloop')) {
      if (!cur) start('');
      for (let j = 3; j + 5 < loop.length; j += 3) {
        cur.buf.push3(loop[0], loop[1], loop[2]); cur.buf.push3(loop[j], loop[j + 1], loop[j + 2]); cur.buf.push3(loop[j + 3], loop[j + 4], loop[j + 5]);
      }
      loop = [];
    } else if (c === 115 /* s */ && /^solid\b/.test(s)) start(s.slice(5).trim());
    else if (c === 111 /* o */ && s.startsWith('outer')) loop = [];
  }
  return objects.map((o) => { const p = o.buf.out(); return { name: o.name, positions: p, triCount: p.length / 9 }; }).filter((o) => o.triCount > 0);
}

function parseOBJ(text, fileName) {
  const V = new FloatBuf(3 * 4096);
  const byName = new Map();
  let cur = null;
  const use = (name) => {
    const nm = name || baseName(fileName);
    if (cur && cur.buf.n === 0 && !byName.has(nm)) { byName.delete(cur.name); cur.name = nm; byName.set(nm, cur); return; }
    cur = byName.get(nm);
    if (!cur) { cur = { name: nm, buf: new FloatBuf() }; byName.set(nm, cur); }
  };
  const lines = text.split('\n');
  const idx = [];
  for (let li = 0; li < lines.length; li++) {
    let s = lines[li];
    const h = s.indexOf('#');
    if (h >= 0) s = s.slice(0, h);
    s = s.trim();
    if (s.length < 2) continue;
    const c0 = s.charCodeAt(0), c1 = s.charCodeAt(1);
    if (c0 === 118 /* v */ && (c1 === 32 || c1 === 9)) {
      const t = s.split(/\s+/);
      V.push3(+t[1], +t[2], +t[3]);
    } else if (c0 === 102 /* f */ && (c1 === 32 || c1 === 9)) {
      if (!cur) use('');
      const t = s.split(/\s+/);
      const nv = V.n / 3;
      idx.length = 0;
      for (let j = 1; j < t.length; j++) {
        const sl = t[j].indexOf('/');
        const i = parseInt(sl >= 0 ? t[j].slice(0, sl) : t[j], 10);
        if (!Number.isFinite(i) || i === 0) throw new Error(`mesh: OBJ line ${li + 1}: bad vertex index '${t[j]}'`);
        const k = i < 0 ? nv + i : i - 1;
        if (k < 0 || k >= nv) throw new Error(`mesh: OBJ line ${li + 1}: vertex index ${i} out of range (1…${nv})`);
        idx.push(k);
      }
      const a = V.a;
      for (let j = 1; j + 1 < idx.length; j++) {
        const p = 3 * idx[0], q = 3 * idx[j], r = 3 * idx[j + 1];
        cur.buf.push3(a[p], a[p + 1], a[p + 2]); cur.buf.push3(a[q], a[q + 1], a[q + 2]); cur.buf.push3(a[r], a[r + 1], a[r + 2]);
      }
    } else if ((c0 === 111 /* o */ || c0 === 103 /* g */) && (c1 === 32 || c1 === 9)) use(s.slice(2).trim());
  }
  return [...byName.values()].map((o) => { const p = o.buf.out(); return { name: o.name, positions: p, triCount: p.length / 9 }; }).filter((o) => o.triCount > 0);
}

// ------------------------------------------------------------------------------------------ topology

function nextPow2(n) { let p = 1; while (p < n) p <<= 1; return p; }

/** Weld vertices on exact float32 bits → Int32Array vertex id per corner. */
function weld(positions) {
  const f32 = positions instanceof Float32Array ? positions : Float32Array.from(positions);
  const u = new Uint32Array(f32.buffer, f32.byteOffset, f32.length);
  const nc = f32.length / 3;
  const size = nextPow2(2 * nc + 16), mask = size - 1;
  const table = new Int32Array(size).fill(-1);
  const ids = new Int32Array(nc);
  let nextId = 0;
  const firstCorner = new Int32Array(nc);
  for (let c = 0; c < nc; c++) {
    let a = u[3 * c], b = u[3 * c + 1], d = u[3 * c + 2];
    if (a === 0x80000000) a = 0; if (b === 0x80000000) b = 0; if (d === 0x80000000) d = 0;   // −0 = +0
    let h = (Math.imul(a, 73856093) ^ Math.imul(b, 19349663) ^ Math.imul(d, 83492791)) & mask;
    for (;;) {
      const e = table[h];
      if (e < 0) { table[h] = nextId; firstCorner[nextId] = c; ids[c] = nextId++; break; }
      const fc = firstCorner[e];
      let a2 = u[3 * fc], b2 = u[3 * fc + 1], d2 = u[3 * fc + 2];
      if (a2 === 0x80000000) a2 = 0; if (b2 === 0x80000000) b2 = 0; if (d2 === 0x80000000) d2 = 0;
      if (a2 === a && b2 === b && d2 === d) { ids[c] = e; break; }
      h = (h + 1) & mask;
    }
  }
  return { ids, nVerts: nextId };
}

/** Edge census: boundary (odd use), non-manifold (> 2 uses), mis-oriented (directed uses do not cancel). */
function edgeCensus(ids, nTri) {
  const nE = 3 * nTri;
  const size = nextPow2(2 * nE + 16), mask = size - 1;
  const lo = new Int32Array(size).fill(-1), hi = new Int32Array(size), cnt = new Int32Array(size), sum = new Int32Array(size);
  let degenerate = 0;
  for (let t = 0; t < nTri; t++) {
    const v = [ids[3 * t], ids[3 * t + 1], ids[3 * t + 2]];
    if (v[0] === v[1] || v[1] === v[2] || v[0] === v[2]) { degenerate++; continue; }
    for (let k = 0; k < 3; k++) {
      const a = v[k], b = v[(k + 1) % 3];
      const l = a < b ? a : b, g = a < b ? b : a, dir = a < b ? 1 : -1;
      let h = (Math.imul(l, 73856093) ^ Math.imul(g, 19349663)) & mask;
      for (;;) {
        if (lo[h] < 0) { lo[h] = l; hi[h] = g; cnt[h] = 1; sum[h] = dir; break; }
        if (lo[h] === l && hi[h] === g) { cnt[h]++; sum[h] += dir; break; }
        h = (h + 1) & mask;
      }
    }
  }
  let boundary = 0, nonManifold = 0, misoriented = 0, edges = 0;
  for (let h = 0; h < size; h++) {
    if (lo[h] < 0) continue;
    edges++;
    if (cnt[h] & 1) boundary++;
    else if (sum[h] !== 0) misoriented++;
    if (cnt[h] > 2) nonManifold++;
  }
  return { edges, boundary, nonManifold, misoriented, degenerate };
}

// ------------------------------------------------------------------------------------------ mass properties

/**
 * Mass properties of a triangle soup at unit density (see header).
 * @param {Float32Array|Float64Array|number[]} positions 9 numbers per triangle
 */
export function meshMassProps(positions) {
  const n = Math.floor(positions.length / 9);
  const warnings = [];
  if (n === 0) {
    return { volume: 0, centroid: [0, 0, 0], inertia: [[0, 0, 0], [0, 0, 0], [0, 0, 0]], bbox: { min: [0, 0, 0], max: [0, 0, 0] }, area: 0, closed: false, triCount: 0, model: 'shell', unitMass: 0, signedVolume: 0, edges: null, warnings: ['empty mesh'] };
  }
  const P = positions;
  // bounding box → shift
  let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
  for (let i = 0; i < 9 * n; i += 3) {
    const x = P[i], y = P[i + 1], z = P[i + 2];
    if (x < x0) x0 = x; if (x > x1) x1 = x;
    if (y < y0) y0 = y; if (y > y1) y1 = y;
    if (z < z0) z0 = z; if (z > z1) z1 = z;
  }
  if (![x0, y0, z0, x1, y1, z1].every(Number.isFinite)) throw new Error('mesh: non-finite vertex coordinates');
  const cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1), cz = 0.5 * (z0 + z1);
  // volume integrals (Eberly) and shell (area) integrals in one pass
  let i0 = 0, ix = 0, iy = 0, iz = 0, ixx = 0, iyy = 0, izz = 0, ixy = 0, iyz = 0, izx = 0;
  let A = 0, ax = 0, ay = 0, az = 0, sxx = 0, syy = 0, szz = 0, sxy = 0, syz = 0, szx = 0;
  for (let t = 0, o = 0; t < n; t++, o += 9) {
    const xa = P[o] - cx, ya = P[o + 1] - cy, za = P[o + 2] - cz;
    const xb = P[o + 3] - cx, yb = P[o + 4] - cy, zb = P[o + 5] - cz;
    const xc = P[o + 6] - cx, yc = P[o + 7] - cy, zc = P[o + 8] - cz;
    const e1x = xb - xa, e1y = yb - ya, e1z = zb - za, e2x = xc - xa, e2y = yc - ya, e2z = zc - za;
    const d0 = e1y * e2z - e1z * e2y, d1 = e1z * e2x - e1x * e2z, d2 = e1x * e2y - e1y * e2x;
    // sub-expressions per axis
    let t0 = xa + xb, f1x = t0 + xc, t1 = xa * xa, t2 = t1 + xb * t0, f2x = t2 + xc * f1x, f3x = xa * t1 + xb * t2 + xc * f2x;
    const g0x = f2x + xa * (f1x + xa), g1x = f2x + xb * (f1x + xb), g2x = f2x + xc * (f1x + xc);
    t0 = ya + yb; const f1y = t0 + yc; t1 = ya * ya; t2 = t1 + yb * t0; const f2y = t2 + yc * f1y, f3y = ya * t1 + yb * t2 + yc * f2y;
    const g0y = f2y + ya * (f1y + ya), g1y = f2y + yb * (f1y + yb), g2y = f2y + yc * (f1y + yc);
    t0 = za + zb; const f1z = t0 + zc; t1 = za * za; t2 = t1 + zb * t0; const f2z = t2 + zc * f1z, f3z = za * t1 + zb * t2 + zc * f2z;
    const g0z = f2z + za * (f1z + za), g1z = f2z + zb * (f1z + zb), g2z = f2z + zc * (f1z + zc);
    i0 += d0 * f1x;
    ix += d0 * f2x; iy += d1 * f2y; iz += d2 * f2z;
    ixx += d0 * f3x; iyy += d1 * f3y; izz += d2 * f3z;
    ixy += d0 * (ya * g0x + yb * g1x + yc * g2x);
    iyz += d1 * (za * g0y + zb * g1y + zc * g2y);
    izx += d2 * (xa * g0z + xb * g1z + xc * g2z);
    // thin shell: area-weighted first and second moments
    const a = 0.5 * Math.sqrt(d0 * d0 + d1 * d1 + d2 * d2);
    A += a;
    const sx = f1x, sy = f1y, sz = f1z, a12 = a / 12;
    ax += a * sx / 3; ay += a * sy / 3; az += a * sz / 3;
    sxx += a12 * (xa * xa + xb * xb + xc * xc + sx * sx);
    syy += a12 * (ya * ya + yb * yb + yc * yc + sy * sy);
    szz += a12 * (za * za + zb * zb + zc * zc + sz * sz);
    sxy += a12 * (xa * ya + xb * yb + xc * yc + sx * sy);
    syz += a12 * (ya * za + yb * zb + yc * zc + sy * sz);
    szx += a12 * (za * xa + zb * xb + zc * xc + sz * sx);
  }
  i0 /= 6; ix /= 24; iy /= 24; iz /= 24; ixx /= 60; iyy /= 60; izz /= 60; ixy /= 120; iyz /= 120; izx /= 120;
  const signedVolume = i0;
  if (i0 < 0) { i0 = -i0; ix = -ix; iy = -iy; iz = -iz; ixx = -ixx; iyy = -iyy; izz = -izz; ixy = -ixy; iyz = -iyz; izx = -izx; }
  // topology
  const { ids } = weld(P.length === 9 * n ? P : P.subarray ? P.subarray(0, 9 * n) : P.slice(0, 9 * n));
  const edges = edgeCensus(ids, n);
  const watertight = edges.boundary === 0;
  const oriented = edges.misoriented === 0;
  const closed = watertight && oriented;
  const diag = Math.hypot(x1 - x0, y1 - y0, z1 - z0);
  const tiny = !(i0 > 1e-9 * diag * diag * diag);
  const bbox = { min: [x0, y0, z0], max: [x1, y1, z1] };
  let model, unitMass, c, J;
  const tensor = (m, sx_, sy_, sz_, Sxx, Syy, Szz, Sxy, Syz, Szx) => {
    const gx = sx_ / m, gy = sy_ / m, gz = sz_ / m;
    const Jxx = Syy + Szz - m * (gy * gy + gz * gz), Jyy = Sxx + Szz - m * (gx * gx + gz * gz), Jzz = Sxx + Syy - m * (gx * gx + gy * gy);
    const Jxy = -(Sxy - m * gx * gy), Jyz = -(Syz - m * gy * gz), Jzx = -(Szx - m * gz * gx);
    const z = (v) => (v === 0 ? 0 : v);   // no −0 in the output
    return { c: [gx + cx, gy + cy, gz + cz], J: [[Jxx, Jxy, Jzx], [Jxy, Jyy, Jyz], [Jzx, Jyz, Jzz]].map((r) => r.map(z)) };
  };
  if (closed && !tiny) {
    model = 'solid'; unitMass = i0;
    ({ c, J } = tensor(i0, ix, iy, iz, ixx, iyy, izz, ixy, iyz, izx));
  } else {
    model = 'shell'; unitMass = A;
    if (!(A > 0)) { c = [cx, cy, cz]; J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]; }
    else ({ c, J } = tensor(A, ax, ay, az, sxx, syy, szz, sxy, syz, szx));
    if (!watertight) warnings.push(`open mesh (${edges.boundary} boundary edges): thin-shell model, mass ∝ area`);
    else if (!oriented) warnings.push(`inconsistent triangle winding (${edges.misoriented} edges): thin-shell model, mass ∝ area`);
    else warnings.push('enclosed volume ≈ 0 (a single surface): thin-shell model, mass ∝ area');
  }
  if (edges.nonManifold) warnings.push(`${edges.nonManifold} non-manifold edges (shared by more than two triangles)`);
  if (edges.degenerate) warnings.push(`${edges.degenerate} degenerate triangles (repeated vertex) ignored in the topology check`);
  return { volume: i0, centroid: c, inertia: J, bbox, area: A, closed, triCount: n, model, unitMass, signedVolume, edges, warnings };
}

// ------------------------------------------------------------------------------------------ parts

/** Unit guess from the largest bounding-box extent (mesh units); see header. */
export function guessUnits(extent) {
  if (!(extent > 0)) return { units: 'mm', reason: 'empty mesh' };
  if (extent >= 10) return { units: 'mm', reason: `largest extent ${+extent.toPrecision(4)} → millimetres (a part 10 mm … 5 m long)` };
  if (extent >= 3) return { units: 'cm', reason: `largest extent ${+extent.toPrecision(4)} → centimetres (3–10 units: too small for mm, too large for m)` };
  return { units: 'm', reason: `largest extent ${+extent.toPrecision(4)} → metres (< 3 units)` };
}

const R_YUP = [[1, 0, 0], [0, 0, -1], [0, 1, 0]];   // Y-up → Z-up: +90° about x
const mv3 = (R, v) => [R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2], R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2], R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2]];
const rot3 = (R, J) => { const RJ = J.map((_, i) => [0, 1, 2].map((j) => R[i][0] * J[0][j] + R[i][1] * J[1][j] + R[i][2] * J[2][j])); return RJ.map((r) => [0, 1, 2].map((j) => r[0] * R[j][0] + r[1] * R[j][1] + r[2] * R[j][2])); };

/**
 * Mesh objects → drone-com parts (see header).
 * @param {{name:string, positions:Float32Array, props?:object}[]} objects from parseMesh (props: a cached meshMassProps)
 * @param {{units?:'mm'|'cm'|'m'|'in', upAxis?:'z'|'y', masses?:Object<string,number>, density?:number, shellThickness?:number,
 *          role?:string, offset?:number[], file?:string}} [opts]
 */
export function meshToParts(objects, opts = {}) {
  const list = Array.isArray(objects) ? objects : objects && Array.isArray(objects.objects) ? objects.objects : null;
  if (!list) throw new Error('mesh: meshToParts expects the objects array of parseMesh');
  const warnings = [];
  const props = list.map((o) => o.props || meshMassProps(o.positions));
  // units
  let units = opts.units, unitsGuessed = null;
  if (units == null) {
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (const p of props) if (p.triCount) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], p.bbox.min[k]); hi[k] = Math.max(hi[k], p.bbox.max[k]); }
    const ext = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]);
    const g = guessUnits(ext);
    units = g.units; unitsGuessed = g.units;
    warnings.push(`units not given: guessed '${g.units}' (${g.reason}); pass units to override`);
  }
  const s = UNIT_MM[units];
  if (!s) throw new Error(`mesh: unsupported units '${units}' (${Object.keys(UNIT_MM).join(' | ')})`);
  const up = opts.upAxis || 'z';
  if (up !== 'z' && up !== 'y') throw new Error(`mesh: upAxis must be 'z' or 'y', got '${up}'`);
  const R = up === 'y' ? R_YUP : null;
  const off = opts.offset || [0, 0, 0];
  if (!Array.isArray(off) || off.length !== 3 || !off.every(Number.isFinite)) throw new Error('mesh: offset must be 3 finite numbers (mm)');
  const rho = opts.density ?? 1250;   // kg/m³
  const tShell = opts.shellThickness ?? 2;   // mm
  const masses = opts.masses || {};
  const parts = [];
  let mTot = 0;
  const mc = [0, 0, 0];
  list.forEach((o, i) => {
    const p = props[i];
    if (!p.triCount) { warnings.push(`${o.name}: no triangles, skipped`); return; }
    for (const w of p.warnings) warnings.push(`${o.name}: ${w}`);
    const volMm3 = p.volume * s * s * s, areaMm2 = p.area * s * s;
    let mass;
    if (masses[o.name] != null) {
      mass = Number(masses[o.name]);
      if (!Number.isFinite(mass) || mass < 0) throw new Error(`mesh: ${o.name}: mass must be a non-negative number of grams`);
    } else if (p.model === 'solid') mass = rho * volMm3 * 1e-6;
    else { mass = rho * areaMm2 * tShell * 1e-6; warnings.push(`${o.name}: mass from area × ${tShell} mm wall × ${rho} kg/m³ (open mesh); pass masses['${o.name}'] for a weighed value`); }
    // unit-density tensor → part tensor (g·mm²): scale lengths (⁵ solid, ⁴ shell) and density
    const kLen = p.model === 'solid' ? s ** 5 : s ** 4;
    const unitMassScaled = p.model === 'solid' ? volMm3 : areaMm2;
    let J = p.inertia.map((r) => r.map((v) => (unitMassScaled > 0 ? (v * kLen * mass) / unitMassScaled : 0)));
    let c = p.centroid.map((v) => v * s), bmin = p.bbox.min.map((v) => v * s), bmax = p.bbox.max.map((v) => v * s);
    if (R) {
      J = rot3(R, J); c = mv3(R, c);
      const a = mv3(R, bmin), b = mv3(R, bmax);
      bmin = [0, 1, 2].map((k) => Math.min(a[k], b[k])); bmax = [0, 1, 2].map((k) => Math.max(a[k], b[k]));
    }
    c = c.map((v, k) => v + off[k]); bmin = bmin.map((v, k) => v + off[k]); bmax = bmax.map((v, k) => v + off[k]);
    // symmetrise (round-off) so parts.js accepts the tensor as physical
    for (const [a, b] of [[0, 1], [0, 2], [1, 2]]) { const m = 0.5 * (J[a][b] + J[b][a]); J[a][b] = m; J[b][a] = m; }
    const r6 = (v) => +v.toPrecision(12);
    parts.push({
      name: o.name, mass: r6(mass), pos: c.map(r6), size: [0, 1, 2].map((k) => r6(Math.max(bmax[k] - bmin[k], 1e-6))),
      inertia: J.map((r) => r.map(r6)), role: opts.role || guessRole(o.name), area: r6(areaMm2), shape: 'box',
      mesh: { file: opts.file || o.file || '', triCount: p.triCount, closed: p.closed, model: p.model, volume: r6(volMm3), bbox: { min: bmin.map(r6), max: bmax.map(r6) } },
    });
    mTot += mass;
    for (let k = 0; k < 3; k++) mc[k] += mass * c[k];
  });
  return { parts, units, unitsGuessed, upAxis: up, warnings, totalMass: mTot, cg: mTot > 0 ? mc.map((v) => v / mTot) : [0, 0, 0] };
}

/**
 * Wrap parts in a drone-com document (what importParts / partsFromJson in parts.js read).
 * @param {object[]} parts from meshToParts
 * @param {{name?:string, origin?:number[], replaceGroups?:string[]}} [opts] origin: the sim datum in these coordinates (mm)
 */
export function meshDocument(parts, opts = {}) {
  return {
    format: 'drone-com', version: 1, name: opts.name || 'CAD mesh import', units: { length: 'mm', mass: 'g' }, components: parts,
    sky3: { origin: opts.origin || [0, 0, 0], replaceGroups: opts.replaceGroups || [], note: 'Generated by src/vehicle/mesh.js from STL / OBJ meshes.' },
  };
}

// ------------------------------------------------------------------------------------------ display

/**
 * Reduce a triangle soup to at most maxTris triangles for drawing: vertex clustering on a uniform grid over the bounding
 * box (each vertex snaps to its cell's mean, triangles that collapse are dropped), coarsening the grid until the count
 * fits; a stride sample is the last resort. Not for mass properties.
 * @returns {Float32Array}
 */
export function decimateForDisplay(positions, maxTris) {
  const n = Math.floor(positions.length / 9);
  const max = Math.max(1, Math.floor(maxTris));
  if (n <= max) return positions instanceof Float32Array ? positions : Float32Array.from(positions);
  const P = positions, nc = 3 * n;
  let lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < 9 * n; i += 3) for (let k = 0; k < 3; k++) { const v = P[i + k]; if (v < lo[k]) lo[k] = v; if (v > hi[k]) hi[k] = v; }
  const ext = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) || 1;
  // a closed surface on a g³ grid keeps ≈ c·g² triangles: start from g ≈ √maxTris and shrink
  let g = Math.max(2, Math.ceil(Math.sqrt(max)));
  const cell = new Float64Array(nc);
  for (let attempt = 0; attempt < 12; attempt++, g = Math.max(2, Math.floor(g * 0.75))) {
    const h = ext / g;
    const map = new Map();
    const sums = [];
    for (let c = 0; c < nc; c++) {
      const ix = Math.min(g, Math.floor((P[3 * c] - lo[0]) / h)), iy = Math.min(g, Math.floor((P[3 * c + 1] - lo[1]) / h)), iz = Math.min(g, Math.floor((P[3 * c + 2] - lo[2]) / h));
      const key = ix + (g + 1) * (iy + (g + 1) * iz);
      let id = map.get(key);
      if (id === undefined) { id = sums.length / 4; map.set(key, id); sums.push(0, 0, 0, 0); }
      cell[c] = id;
      sums[4 * id] += P[3 * c]; sums[4 * id + 1] += P[3 * c + 1]; sums[4 * id + 2] += P[3 * c + 2]; sums[4 * id + 3]++;
    }
    let kept = 0;
    for (let t = 0; t < n; t++) { const a = cell[3 * t], b = cell[3 * t + 1], c = cell[3 * t + 2]; if (a !== b && b !== c && a !== c) kept++; }
    if (kept > max && attempt < 11) continue;
    const out = new Float32Array(9 * Math.min(kept, max));
    const stride = kept > max ? kept / max : 1;
    let k = 0, j = 0, next = 0;
    for (let t = 0; t < n && k < out.length; t++) {
      const ids = [cell[3 * t], cell[3 * t + 1], cell[3 * t + 2]];
      if (ids[0] === ids[1] || ids[1] === ids[2] || ids[0] === ids[2]) continue;
      if (j++ < next) continue;
      next += stride;
      for (const id of ids) { const w = sums[4 * id + 3]; out[k++] = sums[4 * id] / w; out[k++] = sums[4 * id + 1] / w; out[k++] = sums[4 * id + 2] / w; }
    }
    return k === out.length ? out : out.slice(0, k);
  }
  return Float32Array.from(P.slice(0, 9 * max));
}
