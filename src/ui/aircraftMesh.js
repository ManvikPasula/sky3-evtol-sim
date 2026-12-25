// Procedural three.js renderer for a VehicleModel (docs/SPEC.md §3.3 geometry parts).
//
//   buildAircraftMesh(model, opts?) -> { group, update(state, opts), setXray(on), setForcesVisible(on),
//                                        setWashVisible(on), size, joints, props, dispose() }
//
// FRAMES. All Part coordinates are FRD body metres (origin = CG) in the δ = 0 pose. Every vertex is
// converted with the proper rotation of coords.js (three = (y, −z, −x)), so the whole aircraft lives
// in "three-body" coordinates inside `group`, whose pose is set from state.pos (NED) and state.q
// (body→NED) via q3 = [w, y, −z, −x] (see coords.js for the derivation).
//
// HINGED PARTS (servo ≥ 0). A part rotates about the line through `pivot` with unit axis `hinge`
// (right-hand rule, angle δ = gain·state.servo[servo] relative to the δ = 0 geometry). This is the
// rigid transform  p' = pivot + Rot(k, δ)(p − pivot)  (Rodrigues; identical to rotateAboutPivot in
// math.js). It is realised with two nested Object3Ds: `pivot` (translation = pivot, rotation =
// Rot(k, δ)) → `offset` (translation = −pivot) → geometry in δ = 0 body coordinates. A child part is
// attached under its parent's `offset`, so its own hinge (also given in the parent's δ = 0 frame)
// is applied first and the parent's rotation after it: p_world = T_parent·T_child·p, which is the
// correct composition for chained hinges (prop on tilting nacelle, flap on tilting wing).
// If a child lists the SAME servo as one of its ancestors it is treated as inherited (not applied
// twice). Optional extension field Part.gain (default +1; for flaps it is looked up from
// model.surfaces[*].flaps[].gain when absent) supports mixed surfaces driven by one servo.
// update(state, { surfaceGain }) multiplies the angle of control-surface (flap) joints only — a
// display-only exaggeration (scene toggle 'surfx'); tilt joints always show the true angle.
//
// CONTROL-SURFACE SIGN (SPEC §0): positive deflection moves the trailing edge toward the surface's
// +zAxis (part.normal). With t̂ = aft chord direction (hinge → TE) and n̂ = normal, the TE velocity
// is k × (t̂·c) so we need k × t̂ = n̂, i.e. k ∥ t̂ × n̂. The flap hinge axis is therefore taken along
// the actual hinge line, signed so that k·(t̂ × n̂) > 0 — this is independent of whether the
// builder listed hingeRoot→hingeTip outboard on the left or right side.
//
// AIRFOILS. Panels and flaps are lofted NACA 4-digit sections (Abbott & von Doenhoff 1959, §6.4):
//   y_t = 5t(0.2969√x − 0.1260x − 0.3516x² + 0.2843x³ − 0.1036x⁴)   (closed-TE coefficient)
//   y_c = m/p²(2px − x²) (x<p),  m/(1−p)²((1−2p) + 2px − x²) (x≥p);  θ = atan(dy_c/dx)
//   upper = (x − y_t sinθ, y_c + y_t cosθ), lower = (x + y_t sinθ, y_c − y_t cosθ)
// The Part only carries t/c; camber m for wings is inferred from the section cl0 by thin-airfoil
// theory for p = 0.4: α_L0 = −(1/π)∫₀^π (dy_c/dx)(cos φ − 1) dφ is linear in m, giving
// cl0 = −2π α_L0 ≈ 11.4·m (NACA 2412: α_L0 = −2.08°, Anderson, Fundamentals of Aerodynamics Ex. 4.6;
// NACA 4412: −4.15°), unless Part.camber is given; clamped to m ≤ 0.07. Tail groups are symmetric. Sections are
// streamwise (chord ∥ projection of the body −x axis onto the panel plane, or −surface.xAxis), with
// surface incidence applied as a nose-up rotation about the span axis ŷ = ẑ × x̂.
// Where a flap lies on a panel, the panel skin is truncated at the hinge (x_h = 1 − c_f/c) and the
// flap is lofted from x_h to the TE, so the deflected flap reveals a correctly shaped cut.
//
// PROPS. Blade twist follows the geometric pitch: θ(r) = atan(P / (2πr)); the leading edge leads in
// the rotation sense given by the rotor spin s (ω = s·Ω·â), and the blade surfaces offset toward +â
// (thrust side). Visual spin rate is strobed: Ω_vis = Ω_c·tanh(Ω/Ω_c) with Ω_c = 0.3·(2π/B)/Δt_ref
// (Δt_ref = smoothed frame interval; 0.3·(2π/B)·60 rad/s at 60 fps) and the per-frame step clamped to
// 0.9π/B, which keeps the blade step below the wagon-wheel limit π/B at any frame rate. Disc opacity ∝
// Ω/Ω_ref (Ω_ref ≈ 0.75 × no-load speed Kv·V_nom when the motor/battery are known, else 700 rad/s).
//
// FORCES. update(state, { showForces, forces }) draws ArrowHelpers (always on top):
//   forces.rotors[i] = { T } (thrust N along the rendered, tilted rotor axis) or { F: body [3] },
//   forces.aero      = { F: body [3], at?: body [3] }   aerodynamic resultant (default at CG),
//   forces.surfaces[j] = { F, at? }                     optional per-surface arrows,
//   forces.weight    = N (default model.mass·g0), drawn along world down.
// Length = |F|·scale, scale = opts.forceScale or 0.45·span / W.
//
// ROTOR WASH (opts.showWash): streamtube per rotor along the wake direction
//   ŵ = normalize(−V_hub,air − v_i â)  (SPEC §2.2),  v_i from forces.rotors[i].vi when provided,
//   else from momentum theory with Glauert's formula v_i = T / (2ρA·√(V_ip² + (V_ax + v_i)²)).
//   V_hub,air = opts.wash.airVelBody (CG velocity w.r.t. the air, body frame; ω×r neglected); when it is
//   missing the hover assumption V = 0 is used, so callers should always supply it (scene.js derives it
//   from the frame as Rᵀ(v_NED − w_NED) when no Physics.evaluate() result is passed). The solved v_i is
//   kept in props[k].vi.
//
// No DOM access at build time except optional text labels (guarded), so geometry construction can be
// unit-tested under Node.

import * as THREE from '../../vendor/three.module.min.js';
import { setThreeBodyVector, setThreeQuaternion, setThreeVector } from './coords.js';
import {
  G0, clamp, lerp, vAdd, vSub, vScale, vDot, vCross, vNorm, vNormalize, rodrigues,
} from '../core/math.js';

// ------------------------------------------------------------------------------------- airfoils
/** NACA 4-digit half-thickness (fraction of chord) with the closed trailing-edge coefficient. */
export function nacaThickness(x, t) {
  if (x <= 0 || x >= 1) return 0;
  return 5 * t * (0.2969 * Math.sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1036 * x * x * x * x);
}

/** NACA 4-digit mean camber line: returns [yc, dyc/dx]. m = max camber, p = its chordwise position. */
export function nacaCamber(x, m, p) {
  if (m <= 0 || p <= 0 || p >= 1) return [0, 0];
  if (x < p) return [(m / (p * p)) * (2 * p * x - x * x), ((2 * m) / (p * p)) * (p - x)];
  const q = 1 - p;
  return [(m / (q * q)) * (1 - 2 * p + 2 * p * x - x * x), ((2 * m) / (q * q)) * (p - x)];
}

/**
 * Thin-airfoil zero-lift angle of a NACA 4-digit camber line:
 *   α_L0 = −(1/π) ∫₀^π (dy_c/dx)(cos φ − 1) dφ,  x = (1 − cos φ)/2.
 * Returns cl0 = −2π α_L0 (per unit camber when m = 1 by linearity).
 */
export function camberCl0(m, p = 0.4) {
  const n = 400;
  let s = 0;
  for (let i = 0; i < n; i++) {
    const ph = ((i + 0.5) / n) * Math.PI;
    const x = (1 - Math.cos(ph)) / 2;
    s += nacaCamber(x, m, p)[1] * (Math.cos(ph) - 1);
  }
  const alphaL0 = (-1 / Math.PI) * s * (Math.PI / n);
  return -2 * Math.PI * alphaL0;
}
const CL0_PER_CAMBER = camberCl0(1, 0.4); // ≈ 11.4 (NACA 4412: m = 0.04 → cl0 ≈ 0.456, α_L0 ≈ −4.15°)

/** Camber m (p = 0.4) reproducing a section cl0 by thin-airfoil theory, clamped to [0, 0.07]. */
export function camberFromCl0(cl0) {
  if (!(cl0 > 0)) return 0;
  return clamp(cl0 / CL0_PER_CAMBER, 0, 0.07);
}

/**
 * 2-D section contour between chord fractions x0..x1 (0 ≤ x0 < x1 ≤ 1).
 * Returns { lower: [[x,y]...] from x1 → x0, upper: [[x,y]...] from x0 → x1 } (unit chord, y up).
 */
export function airfoilContour(t, m, p, x0, x1, n) {
  const lower = new Array(n + 1), upper = new Array(n + 1);
  for (let k = 0; k <= n; k++) {
    const s = (1 - Math.cos((Math.PI * k) / n)) / 2; // cosine clustering at both ends
    const x = x0 + (x1 - x0) * s;
    const yt = nacaThickness(x, t);
    const [yc, dyc] = nacaCamber(x, m, p);
    const th = Math.atan(dyc);
    const st = Math.sin(th), ct = Math.cos(th);
    upper[k] = [x - yt * st, yc + yt * ct];
    lower[n - k] = [x + yt * st, yc - yt * ct];
  }
  if (x0 <= 0) { // exact shared leading edge
    upper[0] = [0, 0];
    lower[n] = [0, 0];
  }
  return { lower, upper };
}

// ------------------------------------------------------------------------------------- helpers
const t3 = (v) => new THREE.Vector3(v[1], -v[2], -v[0]);
const Y_UP = new THREE.Vector3(0, 1, 0);

/** Indexed BufferGeometry accumulator; input vertices are FRD body, stored in three-body coords. */
class GeoBuilder {
  constructor() { this.pos = []; this.idx = []; }
  vert(pb) { const i = this.pos.length / 3; this.pos.push(pb[1], -pb[2], -pb[0]); return i; }
  tri(a, b, c) { this.idx.push(a, b, c); }
  get empty() { return this.idx.length === 0; }
  build() {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(this.pos, 3));
    g.setIndex(this.idx);
    g.computeVertexNormals();
    g.computeBoundingSphere();
    return g;
  }
}

/**
 * Loft a quad strip between two rings of body points (same length). Winding is chosen so that
 * face normals point away from the interior reference point `ref` (body).
 */
function loftStrip(gb, ringA, ringB, ref, closed = false) {
  const n = ringA.length;
  const m = closed ? n : n - 1;
  if (m < 1) return;
  // orientation test on the quad with the largest area (robust for degenerate ends)
  let best = -1, flip = false;
  for (let j = 0; j < m; j++) {
    const j1 = (j + 1) % n;
    const a = ringA[j], a1 = ringA[j1], b = ringB[j], b1 = ringB[j1];
    const nrm = vCross(vSub(b, a), vSub(a1, a));
    const nrm2 = vCross(vSub(a1, b1), vSub(b, b1));
    const tot = vAdd(nrm, nrm2);
    const area = vNorm(tot);
    if (area > best) {
      best = area;
      const c = vScale(vAdd(vAdd(a, a1), vAdd(b, b1)), 0.25);
      flip = vDot(tot, vSub(c, ref)) < 0;
    }
  }
  const ia = ringA.map((p) => gb.vert(p));
  const ib = ringB.map((p) => gb.vert(p));
  for (let j = 0; j < m; j++) {
    const j1 = (j + 1) % n;
    if (!flip) { gb.tri(ia[j], ib[j], ia[j1]); gb.tri(ia[j1], ib[j], ib[j1]); }
    else { gb.tri(ia[j], ia[j1], ib[j]); gb.tri(ia[j1], ib[j1], ib[j]); }
  }
}

/** Planar cap from a 2-D contour (triangulated with earcut) mapped to body by `map(x,y)`. */
function capPolygon(gb, contour2d, map, outward) {
  let pts = contour2d;
  if (pts.length > 2) {
    const f = pts[0], l = pts[pts.length - 1];
    if (Math.abs(f[0] - l[0]) < 1e-9 && Math.abs(f[1] - l[1]) < 1e-9) pts = pts.slice(0, -1);
  }
  if (pts.length < 3) return;
  const v2 = pts.map((p) => new THREE.Vector2(p[0], p[1]));
  let tris;
  try { tris = THREE.ShapeUtils.triangulateShape(v2, []); } catch { return; }
  const body = pts.map((p) => map(p[0], p[1]));
  const ids = body.map((p) => gb.vert(p));
  for (const [a, b, c] of tris) {
    const nrm = vCross(vSub(body[b], body[a]), vSub(body[c], body[a]));
    if (vDot(nrm, outward) >= 0) gb.tri(ids[a], ids[b], ids[c]);
    else gb.tri(ids[a], ids[c], ids[b]);
  }
}

function parseColor(c, fallback) {
  try { return new THREE.Color(c ?? fallback); } catch { return new THREE.Color(fallback); }
}

const PALETTE = {
  fuselage: '#e9edf2', wing: '#f4f6f8', tail: '#edf0f3', flap: '#e3a857', boom: '#2a2e35',
  nacelle: '#3b4049', blade: '#1c1f24', gear: '#50565f', spinner: '#c9ced6', motor: '#8a929e',
  battery: '#ff9f1c', payload: '#2ec4b6', avionics: '#4cc9f0', box: '#b388ff',
  fairing: '#59616e', saddle: '#3a3f47',
};

function boxColor(label = '') {
  const s = String(label).toLowerCase();
  if (s.includes('batt')) return PALETTE.battery;
  if (s.includes('payload') || s.includes('cargo') || s.includes('bay')) return PALETTE.payload;
  if (s.includes('avion') || s.includes('fc') || s.includes('computer') || s.includes('flight') || s.includes('gps')) return PALETTE.avionics;
  return PALETTE.box;
}

// Shared procedural textures (DataTexture: no DOM needed) ------------------------------------
let _discTex = null, _flowTex = null;
function discTexture() {
  if (_discTex) return _discTex;
  const N = 128, data = new Uint8Array(N * N * 4);
  for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
    const x = (i + 0.5) / N * 2 - 1, y = (j + 0.5) / N * 2 - 1;
    const r = Math.hypot(x, y);
    // blurred-blade look: faint inboard, denser outboard, bright tip ring, two soft bands
    let a = 0;
    if (r < 1) {
      a = 0.18 + 0.55 * clamp((r - 0.18) / 0.75, 0, 1);
      a *= 0.85 + 0.15 * Math.cos(r * 38);
      if (r > 0.93) a = 0.95;
      if (r < 0.16) a = 0.05;
    }
    const k = (j * N + i) * 4;
    data[k] = data[k + 1] = data[k + 2] = 255;
    data[k + 3] = Math.round(255 * clamp(a, 0, 1));
  }
  _discTex = new THREE.DataTexture(data, N, N, THREE.RGBAFormat);
  _discTex.magFilter = THREE.LinearFilter;
  _discTex.minFilter = THREE.LinearFilter;
  _discTex.needsUpdate = true;
  return _discTex;
}
function flowTexture() {
  if (_flowTex) return _flowTex;
  const W = 4, H = 64, data = new Uint8Array(W * H * 4);
  for (let j = 0; j < H; j++) {
    const v = j / H;
    const a = 0.25 + 0.75 * Math.pow(0.5 + 0.5 * Math.sin(v * Math.PI * 2 * 3), 3);
    for (let i = 0; i < W; i++) {
      const k = (j * W + i) * 4;
      data[k] = data[k + 1] = data[k + 2] = 255;
      data[k + 3] = Math.round(255 * a);
    }
  }
  _flowTex = new THREE.DataTexture(data, W, H, THREE.RGBAFormat);
  _flowTex.wrapS = _flowTex.wrapT = THREE.RepeatWrapping;
  _flowTex.magFilter = THREE.LinearFilter;
  _flowTex.needsUpdate = true;
  return _flowTex;
}

// ------------------------------------------------------------------------------------- panel frames
/** Streamwise section frame of a panel part: LE(η), chord(η), aft chord dir u, up dir w. */
function panelFrame(part, surface) {
  const n0 = vNormalize(part.normal || [0, 0, 1]);
  let u0;
  if (surface && surface.xAxis) u0 = vNormalize(vScale(surface.xAxis, -1));
  else {
    const a = [-1, 0, 0];
    u0 = vNormalize(vSub(a, vScale(n0, vDot(n0, a))));
    if (vNorm(u0) < 0.5) u0 = vNormalize(vCross(n0, vSub(part.tipLE, part.rootLE)));
  }
  const yAx = vNormalize(vCross(n0, vScale(u0, -1))); // ŷ = ẑ × x̂ (x̂ forward)
  const inc = part.incidence ?? surface?.incidence ?? 0;
  const u = inc ? rodrigues(u0, yAx, inc) : u0;
  const nP = inc ? rodrigues(n0, yAx, inc) : n0;
  const w = vScale(nP, -1); // upper (suction) side
  const rootLE = part.rootLE, tipLE = part.tipLE;
  const span = vSub(tipLE, rootLE);
  const span2 = Math.max(vDot(span, span), 1e-12);
  return {
    u, w, nP, n0, span, span2, rootLE, tipLE,
    LE: (e) => vAdd(rootLE, vScale(span, e)),
    chord: (e) => lerp(part.rootChord, part.tipChord, e),
    point(e, x, y) {
      const le = this.LE(e), c = this.chord(e);
      return [le[0] + (u[0] * x + w[0] * y) * c, le[1] + (u[1] * x + w[1] * y) * c, le[2] + (u[2] * x + w[2] * y) * c];
    },
    eta(p) { return vDot(vSub(p, rootLE), span) / span2; },
  };
}

/**
 * Loft one spanwise segment [e0,e1] of a lifting section between chord fractions x0(e)..x1(e).
 * af = { t, m, p, n }. Adds skins, cut faces and both end caps.
 */
function loftSegment(gb, fr, e0, e1, xr0, xr1, af, caps = [true, true]) {
  const ends = [e0, e1];
  const cont = ends.map((e, i) => airfoilContour(af.t, af.m, af.p, xr0[i], xr1[i], af.n));
  const lead = xr0[0] > 1e-6 || xr0[1] > 1e-6; // cut leading face (flap)
  const trunc = xr1[0] < 0.999 || xr1[1] < 0.999; // cut trailing face (panel ahead of a flap)
  const map = (e) => (p) => fr.point(e, p[0], p[1]);
  const ref = (i) => { const xm = lerp(xr0[i], xr1[i], 0.4); return fr.point(ends[i], xm, nacaCamber(xm, af.m, af.p)[0]); };
  const refMid = vScale(vAdd(ref(0), ref(1)), 0.5);
  if (!lead) {
    const ring = (i) => cont[i].lower.concat(cont[i].upper.slice(1)).map(map(ends[i]));
    loftStrip(gb, ring(0), ring(1), refMid);
  } else {
    loftStrip(gb, cont[0].lower.map(map(e0)), cont[1].lower.map(map(e1)), refMid);
    loftStrip(gb, cont[0].upper.map(map(e0)), cont[1].upper.map(map(e1)), refMid);
    const lf = (i) => [cont[i].lower[cont[i].lower.length - 1], cont[i].upper[0]].map(map(ends[i]));
    loftStrip(gb, lf(0), lf(1), refMid);
  }
  if (trunc) {
    const tf = (i) => [cont[i].upper[cont[i].upper.length - 1], cont[i].lower[0]].map(map(ends[i]));
    loftStrip(gb, tf(0), tf(1), refMid);
  }
  for (let i = 0; i < 2; i++) {
    if (!caps[i]) continue;
    const c = cont[i];
    const poly = lead ? c.lower.concat(c.upper) : c.lower.concat(c.upper.slice(1));
    const outward = vScale(fr.span, i === 0 ? -1 : 1);
    capPolygon(gb, poly, (x, y) => fr.point(ends[i], x, y), outward);
  }
}

// ------------------------------------------------------------------------------------- part meshes
function fuselageGeometry(p) {
  const L = p.length, W = p.width, H = p.height;
  const nf = clamp(p.noseFraction ?? 0.25, 0.05, 0.6);
  const tf = clamp(p.tailFraction ?? 0.42 * (1 - nf), 0.1, 0.7);
  const rhoEnd = p.tailRadiusFraction ?? 0.18;
  const ex = 2 / (p.sectionExponent ?? 2.6); // super-ellipse
  const c = p.center || [0, 0, 0];
  const NS = 44, K = 36;
  const gb = new GeoBuilder();
  const rings = [];
  const prof = (s) => {
    let rho = 1, dz = 0;
    if (s < nf) { const u = 1 - s / nf; rho = Math.sqrt(Math.max(0, 1 - u * u)); dz = 0.08 * H * (1 - rho); }
    if (s > 1 - tf) {
      const u = (s - (1 - tf)) / tf;
      const sm = u * u * (3 - 2 * u);
      rho = 1 - (1 - rhoEnd) * sm;
      dz = -0.72 * (H / 2) * (1 - rho); // upswept tail cone (FRD: up = −z)
    }
    return [rho, dz];
  };
  for (let i = 1; i <= NS; i++) {
    const s = (1 - Math.cos((Math.PI * i) / NS)) / 2;
    const [rho, dz] = prof(s);
    const x = c[0] + L / 2 - s * L;
    const ring = [];
    for (let j = 0; j < K; j++) {
      const a = (j / K) * Math.PI * 2;
      const ca = Math.cos(a), sa = Math.sin(a);
      const y = (W / 2) * rho * Math.sign(ca) * Math.pow(Math.abs(ca), ex);
      const z = (H / 2) * rho * Math.sign(sa) * Math.pow(Math.abs(sa), ex);
      ring.push([x, c[1] + y, c[2] + dz + z]);
    }
    rings.push(ring);
  }
  const center = [c[0], c[1], c[2]];
  const apex = [c[0] + L / 2, c[1], c[2] + 0.08 * H];
  const ia = gb.vert(apex);
  const idx = rings.map((r) => r.map((pt) => gb.vert(pt)));
  // orientation: check first ring quad normal against outward (from centre axis)
  const test = (() => {
    const r0 = rings[Math.floor(NS / 2)], r1 = rings[Math.floor(NS / 2) + 1];
    const nrm = vCross(vSub(r1[0], r0[0]), vSub(r0[1], r0[0]));
    return vDot(nrm, vSub(r0[0], [r0[0][0], center[1], center[2]])) >= 0;
  })();
  const T = (a, b, d) => (test ? gb.tri(a, b, d) : gb.tri(a, d, b));
  // Nose fan: the shared edge ring0[j]→ring0[j+1] must be traversed opposite to the adjacent body
  // triangle (which walks it j+1 → j), so the fan is (apex, j, j+1).
  for (let j = 0; j < K; j++) T(ia, idx[0][j], idx[0][(j + 1) % K]);
  for (let i = 0; i < NS - 1; i++) for (let j = 0; j < K; j++) {
    const j1 = (j + 1) % K;
    T(idx[i][j], idx[i + 1][j], idx[i][j1]);
    T(idx[i][j1], idx[i + 1][j], idx[i + 1][j1]);
  }
  // tail cap
  const last = rings[NS - 1];
  const tc = last.reduce((acc, q) => vAdd(acc, q), [0, 0, 0]).map((v) => v / K);
  const it = gb.vert(tc);
  // Tail fan: adjacent body triangle walks ringL[j]→ringL[j+1], so the fan walks j+1 → j.
  for (let j = 0; j < K; j++) T(it, idx[NS - 1][(j + 1) % K], idx[NS - 1][j]);
  return gb.build();
}

function latheAlong(profile, segs) {
  return new THREE.LatheGeometry(profile.map(([r, y]) => new THREE.Vector2(Math.max(r, 0), y)), segs);
}

function orientMeshAlong(mesh, centerBody, axisBody) {
  setThreeBodyVector(mesh.position, centerBody);
  const a = t3(axisBody).normalize();
  mesh.quaternion.setFromUnitVectors(Y_UP, a);
}

function nacelleGeometry(L, R) {
  const prof = [];
  const n = 14;
  for (let i = 0; i <= n; i++) { // rear dome
    const ph = (i / n) * (Math.PI / 2);
    prof.push([R * Math.sin(ph), -L / 2 + 0.32 * L * (1 - Math.cos(ph))]);
  }
  prof.push([R, L * 0.25]);
  prof.push([R * 0.92, L / 2 - 0.02 * L]);
  prof.push([R * 0.9, L / 2]);
  prof.push([0, L / 2]);
  const g = latheAlong(prof, 24);
  g.computeVertexNormals();
  return g;
}

/** Twisted propeller blade along +X (local), rotating about +Y with sense s (ω = s Ω Ŷ). */
function bladeGeometry(R, pitch, s, chordRatio75 = 0.1) {
  const NR = 14, K = 10;
  const r0 = 0.11 * R;
  const gb = new GeoBuilder(); // NOTE: builds directly in local three coords via identity mapping below
  const pos = [], idx = [];
  const rings = [];
  for (let i = 0; i <= NR; i++) {
    const x = (r0 + (R - r0) * (i / NR)) / R; // r/R
    let cr = chordRatio75 * (1 + 0.9 * (0.75 - x));
    if (x < 0.25) cr *= 0.55 + 0.45 * ((x - 0.11) / 0.14);
    if (x > 0.9) cr *= Math.sqrt(Math.max(0.04, 1 - ((x - 0.9) / 0.1) ** 2));
    const c = cr * R;
    const r = x * R;
    const th = Math.atan(pitch / (2 * Math.PI * Math.max(r, 1e-3)));
    // chord dir (TE→LE): cosθ·t + sinθ·Ŷ with t = −s Ẑ ; thickness dir w = s sinθ Ẑ + cosθ Ŷ
    const uz = -s * Math.cos(th), uy = Math.sin(th);
    const wz = s * Math.sin(th), wy = Math.cos(th);
    const tc = lerp(0.14, 0.08, x);
    const ring = [];
    for (let j = 0; j < K; j++) {
      const a = (j / K) * 2 * Math.PI;
      const xi = 0.5 + 0.5 * Math.cos(a); // 1 = LE … 0 = TE (chord position from TE)
      const half = tc * 1.3 * Math.sqrt(Math.max(xi, 0)) * (1 - xi) * Math.sign(Math.sin(a));
      const camber = 0.03 * Math.sin(Math.PI * xi);
      const along = (xi - 0.65) * c; // pitch axis at ~35 % chord from LE
      const off = (half + camber) * c;
      ring.push([r, uy * along + wy * off, uz * along + wz * off]);
    }
    rings.push(ring);
  }
  for (const ring of rings) for (const p of ring) pos.push(p[0], p[1], p[2]);
  // orientation test
  const mid = Math.floor(NR / 2);
  const P = (i, j) => rings[i][j];
  const nrm = vCross(vSub(P(mid + 1, 0), P(mid, 0)), vSub(P(mid, 1), P(mid, 0)));
  const cen = rings[mid].reduce((a, b) => vAdd(a, b), [0, 0, 0]).map((v) => v / K);
  const ok = vDot(nrm, vSub(P(mid, 0), cen)) >= 0;
  const T = (a, b, c) => (ok ? idx.push(a, b, c) : idx.push(a, c, b));
  for (let i = 0; i < NR; i++) for (let j = 0; j < K; j++) {
    const a = i * K + j, b = i * K + ((j + 1) % K), c = (i + 1) * K + j, d = (i + 1) * K + ((j + 1) % K);
    T(a, c, b); T(b, c, d);
  }
  // tip cap (fan)
  const tipC = rings[NR].reduce((a, b) => vAdd(a, b), [0, 0, 0]).map((v) => v / K);
  const ti = pos.length / 3; pos.push(...tipC);
  for (let j = 0; j < K; j++) T(NR * K + j, ti, NR * K + ((j + 1) % K));
  void gb;
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}

// ------------------------------------------------------------------------------------- main builder
/**
 * Build the renderable aircraft.
 * @param {object} model VehicleModel (uses model.geometry.parts; optionally rotors, surfaces, mass, battery)
 * @param {object} [opts] { omegaRef, forceScale, labels: bool (default true in browser) }
 */
export function buildAircraftMesh(model, opts = {}) {
  const parts = (model && model.geometry && Array.isArray(model.geometry.parts)) ? model.geometry.parts : [];
  const rotorsM = model?.rotors || [];
  const surfacesM = model?.surfaces || [];

  const group = new THREE.Group();
  group.name = `aircraft:${model?.id ?? 'unnamed'}`;
  const body = new THREE.Group();
  body.name = 'body';
  group.add(body);

  const disposables = [];
  const airframeMats = [];
  const track = (o) => { disposables.push(o); return o; };
  const mat = (color, o = {}) => {
    const m = track(new THREE.MeshStandardMaterial({
      color: parseColor(color, '#cccccc'), roughness: o.roughness ?? 0.5, metalness: o.metalness ?? 0.05,
      side: o.side ?? THREE.FrontSide, flatShading: false,
    }));
    if (o.airframe !== false) airframeMats.push(m);
    return m;
  };
  const addMesh = (parent, geom, material, partId, shadow = true) => {
    track(geom);
    const m = new THREE.Mesh(geom, material);
    m.castShadow = shadow;
    m.receiveShadow = shadow;
    m.userData.partId = partId;
    parent.add(m);
    return m;
  };

  // ---- index parts, resolve parents, match flaps to panels
  const byId = new Map();
  parts.forEach((p, i) => byId.set(p.id ?? `part${i}`, p));
  const idOf = (p) => p.id ?? `part${parts.indexOf(p)}`;
  const panels = parts.filter((p) => p.type === 'panel' && p.rootLE && p.tipLE);
  const panelFrames = new Map(panels.map((p) => [idOf(p), panelFrame(p, surfacesM[p.surface])]));
  const effParent = new Map();
  for (const p of parts) effParent.set(idOf(p), p.parent != null && byId.has(p.parent) ? p.parent : null);

  // flap ↔ panel matching
  const flapInfo = new Map(); // flapId -> { panelId, ea, eb, xa, xb }
  const panelCuts = new Map(); // panelId -> [{ea, eb, xa, xb}]
  for (const f of parts) {
    if (f.type !== 'flap' || !f.hingeRoot || !f.hingeTip) continue;
    const fid = idOf(f);
    let cand = [];
    const par = effParent.get(fid);
    if (par && panelFrames.has(par)) cand = [par];
    else cand = [...panelFrames.keys()];
    let best = null;
    for (const pid of cand) {
      const fr = panelFrames.get(pid);
      const ea0 = fr.eta(f.hingeRoot), eb0 = fr.eta(f.hingeTip);
      const mid = vScale(vAdd(f.hingeRoot, f.hingeTip), 0.5);
      const em = fr.eta(mid);
      // distance of hinge midpoint from the panel chord plane at em
      const le = fr.LE(clamp(em, 0, 1));
      const d = vSub(mid, le);
      const off = Math.abs(vDot(d, fr.nP)), chordPos = vDot(d, fr.u) / fr.chord(clamp(em, 0, 1));
      const inside = em > -0.05 && em < 1.05 && chordPos > -0.1 && chordPos < 1.25;
      const score = off + (inside ? 0 : 10);
      if (cand.length === 1 || (inside && off < 0.1 * fr.chord(clamp(em, 0, 1)) + 0.02)) {
        if (!best || score < best.score) best = { pid, fr, ea0, eb0, score };
      }
    }
    if (!best) continue;
    let { ea0: ea, eb0: eb } = best;
    let ca = f.rootChord, cb = f.tipChord ?? f.rootChord;
    if (ea > eb) { [ea, eb] = [eb, ea]; [ca, cb] = [cb, ca]; }
    const e0 = clamp(ea, 0, 1), e1 = clamp(eb, 0, 1);
    if (e1 - e0 < 0.01) continue;
    const cAt = (e) => lerp(ca, cb, (e - ea) / Math.max(eb - ea, 1e-9));
    const xa = 1 - cAt(e0) / best.fr.chord(e0), xb = 1 - cAt(e1) / best.fr.chord(e1);
    if (!(xa > 0.2 && xb > 0.2 && xa < 0.97 && xb < 0.97)) continue; // external flap → standalone
    const info = { panelId: best.pid, ea: e0, eb: e1, xa, xb };
    flapInfo.set(fid, info);
    if (!effParent.get(fid)) effParent.set(fid, best.pid);
    if (!panelCuts.has(best.pid)) panelCuts.set(best.pid, []);
    panelCuts.get(best.pid).push(info);
  }

  // ---- servo gain lookup for flaps
  const flapGain = (f) => {
    if (typeof f.gain === 'number') return f.gain;
    const sIdx = f.servo;
    const surfIdx = f.surface ?? (flapInfo.get(idOf(f)) ? byId.get(flapInfo.get(idOf(f)).panelId)?.surface : undefined);
    const tryS = (s) => s?.flaps?.find((fl) => fl.servo === sIdx)?.gain;
    if (surfIdx != null && surfacesM[surfIdx]) { const g = tryS(surfacesM[surfIdx]); if (typeof g === 'number') return g; }
    return 1;
  };

  // ---- create joints
  const joints = new Map();
  for (const p of parts) {
    const id = idOf(p);
    const pivot = new THREE.Group();
    const offset = new THREE.Group();
    pivot.name = `joint:${id}`;
    pivot.add(offset);
    joints.set(id, { id, part: p, pivot, offset, servo: -1, gain: 1, axis: null, angle: 0, pivotBody: null, axisBody: null });
  }
  // ancestor servo sets
  const ancestorServos = (id) => {
    const set = new Set();
    let cur = effParent.get(id), guard = 0;
    while (cur && guard++ < 64) {
      const pp = byId.get(cur);
      if (pp && typeof pp.servo === 'number' && pp.servo >= 0) set.add(pp.servo);
      cur = effParent.get(cur);
    }
    return set;
  };
  for (const p of parts) {
    const id = idOf(p);
    const j = joints.get(id);
    const parentId = effParent.get(id);
    // cycle guard: walk up
    let ok = true, cur = parentId, guard = 0;
    while (cur) { if (cur === id || guard++ > 64) { ok = false; break; } cur = effParent.get(cur); }
    const parentObj = ok && parentId ? joints.get(parentId).offset : body;
    parentObj.add(j.pivot);
    const s = typeof p.servo === 'number' ? p.servo : -1;
    if (s < 0 || ancestorServos(id).has(s)) continue;
    let piv = null, ax = null;
    if (p.type === 'flap' && p.hingeRoot && p.hingeTip) {
      const info = flapInfo.get(id);
      let u, n;
      if (info) {
        const fr = panelFrames.get(info.panelId);
        const af = panelAirfoil(byId.get(info.panelId));
        const ha = fr.point(info.ea, info.xa, nacaCamber(info.xa, af.m, af.p)[0]);
        const hb = fr.point(info.eb, info.xb, nacaCamber(info.xb, af.m, af.p)[0]);
        piv = ha; ax = vNormalize(vSub(hb, ha)); u = fr.u; n = fr.nP;
      } else {
        n = vNormalize(p.normal || [0, 0, 1]);
        const a = [-1, 0, 0];
        u = vNormalize(vSub(a, vScale(n, vDot(n, a))));
        piv = p.hingeRoot; ax = vNormalize(vSub(p.hingeTip, p.hingeRoot));
      }
      if (vDot(ax, vCross(u, n)) < 0) ax = vScale(ax, -1);
      j.gain = flapGain(p);
    } else {
      piv = p.pivot; ax = p.hinge;
      if (!piv || !ax) {
        const r = p.type === 'prop' ? rotorsM[p.rotor] : rotorsM.find((ro) => ro.tiltServo === s);
        const sf = p.type === 'panel' ? surfacesM[p.surface] : null;
        piv = piv || r?.pivot || sf?.pivot || p.center || p.hub || [0, 0, 0];
        ax = ax || r?.hinge || sf?.hinge || [0, -1, 0];
      }
      ax = vNormalize(ax);
      j.gain = typeof p.gain === 'number' ? p.gain : 1;
    }
    j.servo = s;
    j.pivotBody = piv;
    j.axisBody = ax;
    j.axis = t3(ax).normalize();
    setThreeBodyVector(j.pivot.position, piv);
    setThreeBodyVector(j.offset.position, piv).multiplyScalar(-1);
  }

  function panelAirfoil(p) {
    const sf = surfacesM[p.surface];
    const grp = sf?.group;
    let m = typeof p.camber === 'number' ? p.camber : 0;
    if (typeof p.camber !== 'number' && sf?.airfoil && (grp === 'wing' || grp === 'canard' || grp === 'rearwing')) m = camberFromCl0(sf.airfoil.cl0);
    const chord = Math.max(p.rootChord, p.tipChord ?? p.rootChord);
    return { t: clamp(p.thickness ?? 0.12, 0.02, 0.3), m, p: 0.4, n: chord > 0.15 ? 20 : 14 };
  }

  // ---- build geometry per part
  const props = [];
  const boxes = [];
  const labelSprites = [];
  const wantLabels = opts.labels ?? (typeof document !== 'undefined');

  for (const p of parts) {
    const id = idOf(p);
    const j = joints.get(id);
    const holder = j.offset;
    try {
      switch (p.type) {
        case 'fuselage': {
          if (!(p.length > 0)) break;
          addMesh(holder, fuselageGeometry(p), mat(p.color ?? PALETTE.fuselage, { roughness: 0.38 }), id);
          break;
        }
        case 'panel': {
          if (!p.rootLE || !p.tipLE) break;
          const fr = panelFrames.get(id);
          const af = panelAirfoil(p);
          // spanwise breakpoints from flap cuts
          const cuts = (panelCuts.get(id) || []).slice().sort((a, b) => a.ea - b.ea);
          const gb = new GeoBuilder();
          let e = 0;
          const xh = (c, ee) => lerp(c.xa, c.xb, (ee - c.ea) / Math.max(c.eb - c.ea, 1e-9));
          for (const c of cuts) {
            const ea = Math.max(c.ea, e);
            if (ea > e + 1e-4) loftSegment(gb, fr, e, ea, [0, 0], [1, 1], af);
            if (c.eb > ea + 1e-4) loftSegment(gb, fr, ea, c.eb, [0, 0], [xh(c, ea), xh(c, c.eb)], af);
            e = Math.max(e, c.eb);
          }
          if (e < 1 - 1e-4) loftSegment(gb, fr, e, 1, [0, 0], [1, 1], af);
          const sf = surfacesM[p.surface];
          const isTail = sf ? !['wing', 'canard', 'rearwing'].includes(sf.group) : (Math.abs(fr.n0[2]) < 0.7 || Math.max(p.rootChord, p.tipChord) < 0.22);
          addMesh(holder, gb.build(), mat(p.color ?? (isTail ? PALETTE.tail : PALETTE.wing), { roughness: 0.42 }), id);
          break;
        }
        case 'flap': {
          if (!p.hingeRoot || !p.hingeTip) break;
          const info = flapInfo.get(id);
          const gb = new GeoBuilder();
          if (info) {
            const pp = byId.get(info.panelId);
            const fr = panelFrames.get(info.panelId);
            const af = panelAirfoil(pp);
            const g = 0.002 / Math.sqrt(fr.span2); // 2 mm spanwise gap at each end
            const ea = info.ea + (info.ea > 1e-3 ? g : 0), eb = info.eb - (info.eb < 1 - 1e-3 ? g : 0);
            const xAt = (ee) => lerp(info.xa, info.xb, (ee - info.ea) / Math.max(info.eb - info.ea, 1e-9));
            loftSegment(gb, fr, ea, eb, [xAt(ea) + 0.004, xAt(eb) + 0.004], [1, 1], af);
          } else {
            // standalone thin plate flap behind a hinge line
            const n = vNormalize(p.normal || [0, 0, 1]);
            const a = [-1, 0, 0];
            const u = vNormalize(vSub(a, vScale(n, vDot(n, a))));
            const fr = {
              span: vSub(p.hingeTip, p.hingeRoot), u, nP: n,
              point(e, x, y) {
                const le = vAdd(p.hingeRoot, vScale(this.span, e));
                const c = lerp(p.rootChord, p.tipChord ?? p.rootChord, e);
                return vAdd(le, vAdd(vScale(u, x * c), vScale(n, -y * c)));
              },
            };
            loftSegment(gb, fr, 0, 1, [0.02, 0.02], [1, 1], { t: 0.1, m: 0, p: 0.4, n: 8 });
          }
          addMesh(holder, gb.build(), mat(p.color ?? PALETTE.flap, { roughness: 0.45 }), id);
          break;
        }
        case 'boom': {
          if (!p.start || !p.end) break;
          if (p.role === 'crossShaft' && p.chord > 0) { // faired collective-tilt cross-shaft (placement study E5)
            addMesh(holder, fairingGeometry(p), mat(p.color ?? PALETTE.fairing, { roughness: 0.4, metalness: 0.15 }), id);
            break;
          }
          const d = vSub(p.end, p.start);
          const len = vNorm(d), r = p.radius ?? 0.012;
          const geom = new THREE.CapsuleGeometry(r, Math.max(len - 2 * r, 0.001), 6, 16);
          const m = addMesh(holder, geom, mat(p.color ?? PALETTE.boom, { roughness: 0.32, metalness: 0.35 }), id);
          orientMeshAlong(m, vScale(vAdd(p.start, p.end), 0.5), d);
          break;
        }
        case 'nacelle': {
          const L = p.length ?? 0.1, R = p.radius ?? 0.025;
          const m = addMesh(holder, nacelleGeometry(L, R), mat(p.color ?? PALETTE.nacelle, { roughness: 0.4, metalness: 0.2 }), id);
          orientMeshAlong(m, p.center || [0, 0, 0], p.axis || [0, 0, -1]);
          break;
        }
        case 'prop': {
          const rotor = rotorsM[p.rotor] || {};
          const R = p.radius ?? rotor.R ?? (rotor.D ? rotor.D / 2 : 0.19);
          const B = clamp(Math.round(p.blades ?? rotor.blades ?? 2), 2, 6);
          const s = (p.spin ?? rotor.spin ?? 1) >= 0 ? 1 : -1;
          const pitch = p.pitch ?? rotor.pitch ?? R; // P/D = 0.5 default
          const frame = new THREE.Group();
          frame.name = `prop:${id}`;
          orientMeshAlong(frame, p.hub || [0, 0, 0], p.axis || [0, 0, -1]);
          holder.add(frame);
          const blades = new THREE.Group();
          frame.add(blades);
          const bladeMat = track(new THREE.MeshStandardMaterial({ color: parseColor(p.color, PALETTE.blade), roughness: 0.55, metalness: 0.1, transparent: true, side: THREE.DoubleSide }));
          const bg = track(bladeGeometry(R, pitch, s, rotor.blade?.chordRatio75 ?? 0.1));
          for (let k = 0; k < B; k++) {
            const bm = new THREE.Mesh(bg, bladeMat);
            bm.rotation.y = (k / B) * Math.PI * 2;
            bm.castShadow = true;
            bm.userData.partId = id;
            blades.add(bm);
          }
          // hub spinner + motor bell
          const hubR = Math.max(0.1 * R, 0.012);
          const spin = addMesh(frame, new THREE.SphereGeometry(hubR, 16, 10, 0, Math.PI * 2, 0, Math.PI / 2), mat(PALETTE.spinner, { roughness: 0.3, metalness: 0.6, airframe: false }), id);
          spin.scale.set(1, 1.5, 1);
          const motorR = Math.max(0.12 * R, 0.014), motorH = Math.max(0.085 * R, 0.012);
          const motor = addMesh(frame, new THREE.CylinderGeometry(motorR, motorR, motorH, 20), mat(PALETTE.motor, { roughness: 0.28, metalness: 0.75, airframe: false }), id);
          // tractor: motor bell behind the disc (−â, downstream) and the spinner in front; pusher (incl. an inverted
          // under-slung motor, rotor.pusher): motor upstream (+â, toward its nacelle), spinner on the downstream side
          const pusher = !!(p.pusher ?? rotor.pusher);
          motor.position.y = pusher ? motorH / 2 + 0.002 : -motorH / 2 - 0.002;
          if (pusher) { spin.rotation.x = Math.PI; }
          // disc
          const discCol = s > 0 ? '#9adcff' : '#ffd29a';
          const discMat = track(new THREE.MeshBasicMaterial({ color: parseColor(discCol), map: discTexture(), transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide }));
          const discGeom = track(new THREE.CircleGeometry(R, 56));
          discGeom.rotateX(-Math.PI / 2);
          const disc = new THREE.Mesh(discGeom, discMat);
          disc.position.y = 0.002;
          disc.renderOrder = 2;
          disc.userData.partId = id;
          frame.add(disc);
          // wake streamtube (hidden unless wash enabled)
          const wakeLen = 4 * R;
          const wg = track(new THREE.CylinderGeometry(R * 0.98, R * 0.72, 1, 28, 1, true));
          wg.translate(0, -0.5, 0);
          const wtex = flowTexture().clone();
          wtex.needsUpdate = true;
          wtex.repeat.set(1, 1);
          track(wtex);
          const wakeMat = track(new THREE.MeshBasicMaterial({ color: 0x7cc8ff, map: wtex, transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide }));
          const wake = new THREE.Mesh(wg, wakeMat);
          wake.scale.set(1, wakeLen, 1);
          wake.visible = false;
          wake.renderOrder = 3;
          frame.add(wake);
          // Ω reference for disc opacity
          let omegaRef = opts.omegaRef;
          if (!omegaRef && rotor.motor?.Kv) {
            const S = model?.battery?.S ?? 6;
            omegaRef = 0.75 * rotor.motor.Kv * S * 3.7 * (2 * Math.PI / 60);
          }
          props.push({
            id, rotor: p.rotor ?? props.length, R, B, s, frame, blades, bladeMat, disc, discMat, wake, wakeMat, wtex,
            wakeLen, vi: 0, phase: (props.length * 1.37) % (2 * Math.PI), omegaRef: omegaRef || 700,
            omegaCap: 0.3 * (2 * Math.PI / B) * 60,
          });
          break;
        }
        case 'gear': {
          const pts = p.points || [];
          const att = p.attach || [];
          const r = p.radius ?? 0.0065;
          const gm = mat(p.color ?? PALETTE.gear, { roughness: 0.5, metalness: 0.3 });
          const fm = mat('#1f2329', { roughness: 0.8 });
          const footR = p.footRadius ?? 0.016;
          pts.forEach((pt, i) => {
            const foot = [pt[0], pt[1], pt[2] - footR];
            const a = att[i] || [pt[0], pt[1], pt[2] - 0.15];
            const d = vSub(foot, a);
            const len = vNorm(d);
            if (len > 1e-3) {
              const m = addMesh(holder, new THREE.CylinderGeometry(r, r, len, 10), gm, id);
              orientMeshAlong(m, vScale(vAdd(a, foot), 0.5), d);
            }
            const fmsh = addMesh(holder, new THREE.SphereGeometry(footR, 14, 10), fm, id);
            setThreeBodyVector(fmsh.position, foot);
          });
          break;
        }
        case 'box': {
          const sz = p.size || [0.1, 0.1, 0.1];
          const col = parseColor(p.color, boxColor(p.label ?? p.id));
          const bgeo = track(new THREE.BoxGeometry(sz[1], sz[2], sz[0]));
          const fill = track(new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.38, depthWrite: false }));
          const bx = new THREE.Group();
          setThreeBodyVector(bx.position, p.center || [0, 0, 0]);
          const fm = new THREE.Mesh(bgeo, fill);
          fm.renderOrder = 4;
          bx.add(fm);
          const eg = track(new THREE.EdgesGeometry(bgeo));
          const lm = track(new THREE.LineBasicMaterial({ color: col, transparent: true, opacity: 0.95, depthTest: false }));
          const lines = new THREE.LineSegments(eg, lm);
          lines.renderOrder = 5;
          bx.add(lines);
          if (wantLabels && typeof document !== 'undefined') {
            const sp = makeLabelSprite(String(p.label ?? p.id ?? 'box'), col);
            if (sp) {
              sp.position.set(0, sz[2] / 2 + 0.035, 0);
              track(sp.material.map); track(sp.material);
              bx.add(sp);
              labelSprites.push(sp);
            }
          }
          bx.visible = false;
          bx.userData.partId = id;
          holder.add(bx);
          boxes.push(bx);
          break;
        }
        default:
          break;
      }
    } catch (err) {
      // a malformed part must not take the whole view down
      if (typeof console !== 'undefined') console.warn(`aircraftMesh: part ${id} (${p.type}) failed:`, err);
    }
  }

  // ---- saddles: a boom that hangs below the wing (placement study 'low-boom') is clamped to it by a faired saddle
  const saddles = [];
  try { for (const sd of boomSaddles(parts, panels, panelFrames, surfacesM, panelAirfoil)) {
    addMesh(body, sd.geometry, mat(PALETTE.saddle, { roughness: 0.35, metalness: 0.3 }), sd.id);
    saddles.push(sd);
  } } catch (err) { if (typeof console !== 'undefined') console.warn('aircraftMesh: saddles failed:', err); }
  // ---- tilt posts: a tilting pod hinged clear of its boom ('low-boom': 80 mm above the tube axis) stands on a post
  const posts = [];
  try { for (const tp of tiltPosts(parts)) {
    addMesh(body, tp.geometry, mat(PALETTE.saddle, { roughness: 0.35, metalness: 0.3 }), tp.id);
    posts.push(tp);
  } } catch (err) { if (typeof console !== 'undefined') console.warn('aircraftMesh: tilt posts failed:', err); }

  if (parts.length === 0) {
    // placeholder so the scene is never empty
    addMesh(body, new THREE.BoxGeometry(0.3, 0.1, 0.6), mat('#9aa4b1'), 'placeholder');
  }

  // ---- size (body extent) for camera distances & arrow scaling
  group.updateMatrixWorld(true);
  const bbox = new THREE.Box3();
  body.traverse((o) => { if (o.isMesh && o.geometry && o.material !== undefined && !o.material.map) bbox.expandByObject(o); });
  if (bbox.isEmpty()) bbox.set(new THREE.Vector3(-0.5, -0.2, -0.5), new THREE.Vector3(0.5, 0.2, 0.5));
  const ext = bbox.getSize(new THREE.Vector3());
  const span = model?.ref?.b ?? Math.max(ext.x, 0.3);
  const size = {
    span, length: Math.max(ext.z, 0.3), height: Math.max(ext.y, 0.1),
    radius: Math.max(0.5 * Math.hypot(ext.x, ext.y, ext.z), 0.3),
    bottom: -bbox.min.y, // distance from CG down to the lowest point (three-body Y)
  };

  // ---- force arrows
  const forcesGroup = new THREE.Group();
  forcesGroup.name = 'forces';
  forcesGroup.visible = false;
  group.add(forcesGroup);
  const arrows = { rotors: [], aero: null, weight: null, surfaces: [] };
  const mkArrow = (color) => {
    const a = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 1, color, 0.1, 0.05);
    for (const o of [a.line, a.cone]) {
      o.material.depthTest = false;
      o.material.transparent = true;
      o.material.opacity = 0.95;
      o.renderOrder = 10;
      track(o.material);
    }
    track(a.line.geometry); track(a.cone.geometry);
    a.visible = false;
    forcesGroup.add(a);
    return a;
  };
  const W = (model?.mass > 0 ? model.mass : 0) * G0;
  const defaultForceScale = W > 0 ? (0.45 * span) / W : 0.02;

  // ---- temporaries (no per-frame allocation)
  const _m = new THREE.Matrix4(), _inv = new THREE.Matrix4();
  const _p = new THREE.Vector3(), _a = new THREE.Vector3(), _d = new THREE.Vector3(), _q = new THREE.Quaternion();
  const _wake = new THREE.Vector3(), _vrel = new THREE.Vector3(), _down = new THREE.Vector3();
  const NEG_Y = new THREE.Vector3(0, -1, 0);
  let lastWall = null, lastT = null;
  let dtRef = 1 / 60; // smoothed visual frame interval (s) for the prop strobe cap
  let xray = false;

  function setArrow(arrow, origin, dir, magnitude, scale) {
    const L = Math.abs(magnitude) * scale;
    if (!(L > 0.01) || !Number.isFinite(L) || dir.lengthSq() < 1e-12) { arrow.visible = false; return; }
    arrow.visible = true;
    arrow.position.copy(origin);
    arrow.setDirection(dir.normalize());
    const head = Math.min(0.3 * L, 0.08 * span + 0.03);
    arrow.setLength(L, head, 0.5 * head);
  }

  /** hub (three-body) and axis of prop i after all joint rotations; writes into outP/outA. */
  function propPose(pr, outP, outA) {
    _inv.copy(group.matrixWorld).invert();
    _m.multiplyMatrices(_inv, pr.frame.matrixWorld);
    outP.setFromMatrixPosition(_m);
    outA.set(0, 1, 0).transformDirection(_m);
  }

  function setXray(on) {
    xray = !!on;
    for (const m of airframeMats) {
      m.transparent = xray;
      m.opacity = xray ? 0.26 : 1;
      m.depthWrite = !xray;
      m.needsUpdate = true;
    }
    for (const b of boxes) b.visible = xray;
  }

  function setForcesVisible(on) { forcesGroup.visible = !!on; }
  let washOn = false;
  function setWashVisible(on) { washOn = !!on; if (!washOn) for (const pr of props) pr.wake.visible = false; }

  /**
   * @param {object} state SimState-like: { t, pos, q, servo, rotorW }
   * @param {object} [o] { showForces, forces, forceScale, xray, showWash, wash: { airVelBody, rho }, dt,
   *   surfaceGain (display factor on flap deflections, default 1) }
   */
  function update(state, o = {}) {
    if (!state) return;
    if (state.pos && state.q) {
      setThreeVector(group.position, state.pos);
      setThreeQuaternion(group.quaternion, state.q);
    }
    if (typeof o.xray === 'boolean' && o.xray !== xray) setXray(o.xray);
    // servos
    const sv = state.servo;
    const kSurf = Number.isFinite(o.surfaceGain) ? o.surfaceGain : 1;
    if (sv) {
      for (const j of joints.values()) {
        if (j.servo < 0) continue;
        const ang = (j.part.type === 'flap' ? kSurf : 1) * j.gain * (sv[j.servo] ?? 0);
        if (ang !== j.angle) {
          j.angle = ang;
          j.pivot.quaternion.setFromAxisAngle(j.axis, ang);
        }
      }
    }
    // visual dt (wall clock, frozen when sim time does not advance)
    const now = (typeof performance !== 'undefined' ? performance.now() : Date.now()) / 1000;
    let dtv = o.dt ?? (lastWall == null ? 0 : clamp(now - lastWall, 0, 0.1));
    if (o.dt == null && state.t != null && lastT != null && state.t === lastT) dtv = 0;
    lastWall = now; lastT = state.t ?? null;
    // props. The strobe cap is defined per frame, not per second: Ω_c = 0.3·(2π/B)/Δt_ref with Δt_ref a
    // smoothed frame interval, so the step stays ≈ 0.6π/B at ANY steady frame rate (with a fixed 60 fps
    // cap the props aliased to backward rotation at 30 fps and below). The per-frame step is also hard-
    // clamped to 0.9π/B so a single long frame can never reverse the apparent spin.
    if (dtv > 0) dtRef += (clamp(dtv, 1 / 240, 0.1) - dtRef) * 0.15;
    const capScale = (1 / 60) / dtRef;
    const rw = state.rotorW;
    for (const pr of props) {
      const W_ = rw ? Math.abs(rw[pr.rotor] ?? 0) : 0;
      const cap = pr.omegaCap * capScale;
      const wv = cap * Math.tanh(W_ / cap);
      const step = Math.min(wv * dtv, (0.9 * Math.PI) / pr.B);
      pr.phase = (pr.phase + pr.s * step) % (2 * Math.PI);
      pr.blades.rotation.y = pr.phase;
      const f = clamp(W_ / pr.omegaRef, 0, 1);
      pr.discMat.opacity = f > 0.02 ? 0.06 + 0.42 * f : 0;
      pr.disc.visible = f > 0.02;
      pr.bladeMat.opacity = 1 - 0.85 * f;
      pr.bladeMat.depthWrite = f < 0.5;
    }
    const needPoses = (o.showForces && o.forces !== null) || (washOn || o.showWash);
    if (needPoses) group.updateMatrixWorld(true);
    // forces
    const showF = !!o.showForces;
    forcesGroup.visible = showF;
    if (showF) {
      const F = o.forces || {};
      const scale = o.forceScale ?? opts.forceScale ?? defaultForceScale;
      const fr = F.rotors || [];
      for (let i = 0; i < props.length; i++) {
        if (!arrows.rotors[i]) arrows.rotors[i] = mkArrow(0x38bdf8);
        const pr = props[i];
        const rf = fr[pr.rotor];
        propPose(pr, _p, _a);
        if (rf && Array.isArray(rf.F)) { setThreeBodyVector(_d, rf.F); setArrow(arrows.rotors[i], _p, _d, _d.length(), scale); }
        else {
          const T = rf ? (rf.T ?? rf.thrust ?? 0) : 0;
          _d.copy(_a).multiplyScalar(T >= 0 ? 1 : -1);
          setArrow(arrows.rotors[i], _p, _d, T, scale);
        }
      }
      if (F.aero && Array.isArray(F.aero.F)) {
        if (!arrows.aero) arrows.aero = mkArrow(0x4ade80);
        setThreeBodyVector(_d, F.aero.F);
        if (F.aero.at) setThreeBodyVector(_p, F.aero.at); else _p.set(0, 0, 0);
        setArrow(arrows.aero, _p, _d, _d.length(), scale);
      } else if (arrows.aero) arrows.aero.visible = false;
      const wN = typeof F.weight === 'number' ? F.weight : W;
      if (wN > 0) {
        if (!arrows.weight) arrows.weight = mkArrow(0xf87171);
        _q.copy(group.quaternion).invert();
        _down.set(0, -1, 0).applyQuaternion(_q);
        _p.set(0, 0, 0);
        setArrow(arrows.weight, _p, _down, wN, scale);
      }
      const fs = F.surfaces || [];
      for (let k = 0; k < Math.max(fs.length, arrows.surfaces.length); k++) {
        const sfF = fs[k];
        if (!sfF || !Array.isArray(sfF.F)) { if (arrows.surfaces[k]) arrows.surfaces[k].visible = false; continue; }
        if (!arrows.surfaces[k]) arrows.surfaces[k] = mkArrow(0xbef264);
        let at = sfF.at;
        if (!at && surfacesM[k]?.strips?.length) {
          let A = 0; const c = [0, 0, 0];
          for (const st of surfacesM[k].strips) { A += st.area; c[0] += st.pos[0] * st.area; c[1] += st.pos[1] * st.area; c[2] += st.pos[2] * st.area; }
          at = A > 0 ? vScale(c, 1 / A) : [0, 0, 0];
        }
        setThreeBodyVector(_p, at || [0, 0, 0]);
        setThreeBodyVector(_d, sfF.F);
        setArrow(arrows.surfaces[k], _p, _d, _d.length(), scale);
      }
    }
    // wash
    const showW = washOn || !!o.showWash;
    if (showW) {
      const wo = o.wash || {};
      const rho = wo.rho ?? 1.225;
      const fr = (o.forces && o.forces.rotors) || wo.rotors || [];
      for (const pr of props) {
        const rf = fr[pr.rotor] || {};
        const T = rf.T ?? rf.thrust ?? 0;
        let vi = rf.vi;
        // air-relative hub velocity in prop-frame coordinates (a = +Y)
        if (wo.airVelBody) setThreeBodyVector(_vrel, wo.airVelBody); else _vrel.set(0, 0, 0);
        _inv.copy(group.matrixWorld).invert();
        _m.multiplyMatrices(_inv, pr.frame.matrixWorld);
        _q.setFromRotationMatrix(_m).invert();
        _vrel.applyQuaternion(_q);
        if (vi == null) {
          const A = Math.PI * pr.R * pr.R;
          const k = T > 0 ? T / (2 * rho * A) : 0;
          const Vax = _vrel.y, Vip = Math.hypot(_vrel.x, _vrel.z);
          vi = Math.sqrt(k);
          for (let it = 0; it < 12; it++) {
            const vn = k / Math.max(Math.hypot(Vip, Vax + vi), 1e-3);
            vi = 0.5 * (vi + vn);
          }
        }
        pr.vi = vi;
        if (!(vi > 0.2)) { pr.wake.visible = false; continue; }
        _wake.copy(_vrel).multiplyScalar(-1).addScaledVector(Y_UP, -vi).normalize();
        pr.wake.quaternion.setFromUnitVectors(NEG_Y, _wake);
        pr.wake.visible = true;
        pr.wakeMat.opacity = clamp(vi / 14, 0.05, 1) * 0.38;
        const speed = Math.hypot(_vrel.x, _vrel.y + vi, _vrel.z) + vi;
        pr.wtex.offset.y = (pr.wtex.offset.y + (speed * dtv) / pr.wakeLen) % 1;
      }
    } else {
      for (const pr of props) pr.wake.visible = false;
    }
  }

  function dispose() {
    for (const d of disposables) { try { d.dispose?.(); } catch { /* ignore */ } }
    group.removeFromParent();
  }

  return { group, body, update, setXray, setForcesVisible, setWashVisible, size, joints, props, boxes, saddles, posts, dispose, get xray() { return xray; } };
}

// ------------------------------------------------------------------------------------- placement-study parts
/** Section frame of a straight extruded part: LE(e) = le0 + e·span, chord direction u, thickness direction w. */
function straightFrame(le0, span, u, w, c) {
  return {
    span, span2: Math.max(vDot(span, span), 1e-12),
    point(e, x, y) { return [le0[0] + span[0] * e + (u[0] * x + w[0] * y) * c, le0[1] + span[1] * e + (u[1] * x + w[1] * y) * c, le0[2] + span[2] * e + (u[2] * x + w[2] * y) * c]; },
  };
}

/**
 * Cross-shaft fairing (boom part, role 'crossShaft', chord > 0): a symmetric NACA 00xx section of the given chord and
 * thickness (2·radius), streamwise, with the shaft at 30 % chord (the section's thickest point), from start to end.
 */
export function fairingGeometry(p) {
  const c = p.chord, t = clamp((2 * (p.radius ?? 0.0075)) / c, 0.04, 0.5);
  const span = vSub(p.end, p.start);
  const fr = straightFrame(vAdd(p.start, [0.3 * c, 0, 0]), span, [-1, 0, 0], [0, 0, -1], c);
  const gb = new GeoBuilder();
  loftSegment(gb, fr, 0, 1, [0, 0], [1, 1], { t, m: 0, p: 0.4, n: 12 });
  return gb.build();
}

/**
 * Minimum vertical gap (m) between the boom-tube top and the wing's lower skin (at 30 % chord) that makes a boom count
 * as hanging below the wing. The presets and every other placement design have their booms clamped under the skin with
 * 5–11 mm clearance (drawn as before, no saddle); 'low-boom' hangs 56 mm below it and its tilt hinge 40 mm above the
 * tube, so 20 mm separates the two cleanly.
 */
export const SADDLE_MIN_GAP = 0.02;

/**
 * Saddles between a plain boom (no role, outboard of the fuselage) and a main-wing panel it passes under: wherever
 * the top of the boom tube lies more than SADDLE_MIN_GAP below the wing's lower surface at 30 % chord (the spar /
 * clamp station), a faired vertical block (NACA 00xx plan section, thickness ≈ the tube diameter, chord 15–75 % of
 * the local wing chord inside the boom's length) runs from the boom axis up to the wing chord line. Booms that touch
 * the wing (every preset) get none. Returns [{ id, boom, panel, gap, geometry }].
 */
export function boomSaddles(parts, panels, panelFrames, surfaces, panelAirfoil) {
  const out = [];
  const fus = parts.find((q) => q.type === 'fuselage');
  const fusHalf = fus ? (fus.width ?? 0.15) / 2 : 0.08;
  const idOf = (q) => q.id ?? `part${parts.indexOf(q)}`;
  for (const b of parts) {
    if (b.type !== 'boom' || b.role || !b.start || !b.end) continue;
    const y = 0.5 * (b.start[1] + b.end[1]);
    if (Math.abs(b.start[1] - b.end[1]) > 1e-3 || Math.abs(y) <= fusHalf + 0.02) continue;
    const r = b.radius ?? 0.0125;
    const bx0 = Math.min(b.start[0], b.end[0]), bx1 = Math.max(b.start[0], b.end[0]);
    for (const pn of panels) {
      const sf = surfaces[pn.surface];
      if (!sf || sf.group !== 'wing') continue;
      const fr = panelFrames.get(idOf(pn));
      const dy = pn.tipLE[1] - pn.rootLE[1];
      if (Math.abs(dy) < 1e-6) continue;
      const e = (y - pn.rootLE[1]) / dy;
      if (!(e >= 0 && e <= 1)) continue;
      const af = panelAirfoil(pn);
      const lower = (xc) => fr.point(e, xc, nacaCamber(xc, af.m, af.p)[0] - nacaThickness(xc, af.t));
      const chordLine = (xc) => fr.point(e, xc, nacaCamber(xc, af.m, af.p)[0]);
      // boom axis z at a body x (straight boom)
      const zAt = (x) => b.start[2] + (b.end[2] - b.start[2]) * ((x - b.start[0]) / ((b.end[0] - b.start[0]) || 1));
      const p30 = lower(0.3);
      if (p30[0] < bx0 || p30[0] > bx1) continue;
      const gap = (zAt(p30[0]) - r) - p30[2]; // FRD: z down, boom top below the skin → gap > 0
      if (!(gap > SADDLE_MIN_GAP)) continue;
      const xa = chordLine(0.15)[0], xb = chordLine(0.75)[0];
      const xFront = Math.min(Math.max(xa, xb), bx1), xBack = Math.max(Math.min(xa, xb), bx0);
      const cS = xFront - xBack;
      if (cS < 0.02) continue;
      // a boom under a panel joint meets both panels at the same station: one saddle per boom per x-interval
      if (out.some((o) => o.boom === idOf(b) && o.x0 < xFront && o.x1 > xBack)) continue;
      const zTop = chordLine(0.45)[2], zBot = zAt(0.5 * (xFront + xBack));
      const t = clamp((1.8 * r) / cS, 0.04, 0.35);
      const fr2 = straightFrame([xFront, y, zBot], [0, 0, zTop - zBot], [-1, 0, 0], [0, 1, 0], cS);
      const gb = new GeoBuilder();
      loftSegment(gb, fr2, 0, 1, [0, 0], [1, 1], { t, m: 0, p: 0.4, n: 10 });
      out.push({ id: `saddle:${idOf(b)}${out.some((o) => o.boom === idOf(b)) ? `:${idOf(pn)}` : ''}`, boom: idOf(b), panel: idOf(pn), gap, x0: xBack, x1: xFront, geometry: gb.build() });
    }
  }
  return out;
}

/**
 * Posts under tilting pods: a nacelle with a tilt servo and a hinge (pivot) above or below a straight boom whose
 * swept body (radius about the hinge) clears the tube by more than SADDLE_MIN_GAP gets a faired vertical post from
 * the boom axis to the hinge (it does not tilt). Pods hinged on their tube (every preset) get none.
 * Returns [{ id, nacelle, boom, gap, geometry }].
 */
export function tiltPosts(parts) {
  const out = [];
  const idOf = (q) => q.id ?? `part${parts.indexOf(q)}`;
  const booms = parts.filter((b) => b.type === 'boom' && b.role !== 'crossShaft' && b.start && b.end && Math.abs(b.start[1] - b.end[1]) <= 1e-3);
  for (const n of parts) {
    if (n.type !== 'nacelle' || !n.pivot || !(n.servo >= 0)) continue;
    const R = n.radius ?? 0.025, [px, py, pz] = n.pivot;
    for (const b of booms) {
      const r = b.radius ?? 0.0125, y = 0.5 * (b.start[1] + b.end[1]);
      const bx0 = Math.min(b.start[0], b.end[0]), bx1 = Math.max(b.start[0], b.end[0]);
      if (Math.abs(py - y) > r || px < bx0 - r || px > bx1 + r) continue;
      const xs = clamp(px, bx0, bx1);
      const zb = b.start[2] + (b.end[2] - b.start[2]) * ((xs - b.start[0]) / ((b.end[0] - b.start[0]) || 1));
      const gap = Math.abs(pz - zb) - r - R;
      if (!(gap > SADDLE_MIN_GAP)) break;
      const c = clamp(1.2 * R, 0.02, 0.06), t = clamp(r / c, 0.1, 0.4);
      const fr = straightFrame([xs + 0.5 * c, y, zb], [0, 0, pz - zb], [-1, 0, 0], [0, 1, 0], c);
      const gb = new GeoBuilder();
      loftSegment(gb, fr, 0, 1, [0, 0], [1, 1], { t, m: 0, p: 0.4, n: 8 });
      out.push({ id: `post:${idOf(n)}`, nacelle: idOf(n), boom: idOf(b), gap, geometry: gb.build() });
      break;
    }
  }
  return out;
}

function makeLabelSprite(text, color) {
  try {
    const cv = document.createElement('canvas');
    const ctx = cv.getContext('2d');
    if (!ctx) return null;
    const fs = 44;
    ctx.font = `600 ${fs}px Inter, system-ui, sans-serif`;
    const w = Math.ceil(ctx.measureText(text).width) + 28;
    cv.width = w; cv.height = fs + 22;
    ctx.font = `600 ${fs}px Inter, system-ui, sans-serif`;
    ctx.fillStyle = 'rgba(10,14,20,0.78)';
    const r = 14;
    ctx.beginPath();
    ctx.roundRect ? ctx.roundRect(0, 0, cv.width, cv.height, r) : ctx.rect(0, 0, cv.width, cv.height);
    ctx.fill();
    ctx.fillStyle = `#${color.getHexString()}`;
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 14, cv.height / 2 + 2);
    const tex = new THREE.CanvasTexture(cv);
    tex.colorSpace = THREE.SRGBColorSpace;
    // constant screen size (sizeAttenuation off: scale is a fraction of the viewport height)
    const sm = new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true, sizeAttenuation: false });
    const sp = new THREE.Sprite(sm);
    const h = 0.026;
    sp.scale.set((h * cv.width) / cv.height, h, 1);
    sp.renderOrder = 12;
    return sp;
  } catch {
    return null;
  }
}
