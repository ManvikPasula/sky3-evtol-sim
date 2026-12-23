// Three.js 3-D view of the simulated aircraft: sky, sun & shadows, ground with grid and distance
// rings, take-off pad, windsock, phase-coloured flight-path trail, cameras.
//
//   createScene(container, opts?) -> {
//     setModel(model), update(state, snapshot, evalLike?), setCamera(mode), setToggles(t), getToggles(),
//     (toggles: forces, trail, xray, wash, grid, wind = windsock, surfx = control-surface deflections drawn
//      SURFACE_EXAGGERATION× (display only, default off); unknown keys ignored)
//     resetTrail(), resize(), render(dt?), dispose(), renderer, camera, scene, controls, aircraft, cameraMode, stats }
//
// FRAMES. World is NED; three.js world is (X, Y, Z) = (East, Up, South) (see coords.js). The pad is
// at NED opts.padNED (default origin), ground plane at three Y = 0 (NED z = 0, altitude h = −z).
//
// update(state, snapshot, evalLike):
//   state     SimState-like { t, pos (NED m), q (body→NED), vel, rotorW (rad/s), servo (rad) }. May be
//             null: it is then reconstructed from the TelemetryFrame (rotors[].rpm, servos with the
//             angle unit auto-detected, see coords.frameAngleScale).
//   snapshot  TelemetryFrame (SPEC §5): phase/mode (trail colour), wind (NED air velocity → windsock),
//             rotors[].thrust (force arrows), wingLift, rho.
//   evalLike  optional Physics.evaluate() result (SPEC §2.6): rotors[].{T,vi}, surfaces[].F, airVelBody
//             give exact force arrows and rotor-wash streamtubes. evalLike.forces (aircraftMesh format)
//             overrides everything. Without it the wash uses airVelBodyFromNED(q, vel, frame.wind) and the
//             frame's rotor thrust with Glauert's induced velocity.
//   Non-finite pos/q (diverged sim) are ignored (last good pose kept); non-finite wind reads as calm.
//   Force arrows: per-rotor thrust (blue) along the rendered tilted axis, aerodynamic resultant of the
//   lifting surfaces Σ F_surface (green; falls back to the frame's wing lift along world-up), weight
//   m·g0 (red), all with one length scale (0.45·span per weight) so lengths are comparable.
//
// CAMERAS (target P = aircraft CG; distances scale with the span b):
//   chase  behind and 12° above the aircraft along a smoothed heading, d = 1.3 b + 1.3 m (wheel zooms)
//   side   from the right wing side, d = 1.25 b + 1.1 m: the nose points to screen-right, so tilt angles
//          and pitch read directly during transitions
//   top    looking down, North up
//   orbit  OrbitControls whose target follows the aircraft (user drags to orbit)
//   free   OrbitControls, no following
// The heading used by chase/side (viewHeading) is a unit-vector blend of the ground-track direction
// (weight smoothstep(1.5, 5, V_ground)) and the body heading (Euler yaw, switching smoothly to the
// belly direction z_b·sinθ near θ = ±90° so it stays defined for a tail-sitter in hover), filtered with
// a first-order lag (τ 0.7 s chase, 1.6 s side). The camera OFFSET is filtered (τ 0.25 s), the target itself is not, so the aircraft
// stays centred at any speed (no follow lag).
//
// WINDSOCK. Streams along the horizontal NED wind (air velocity w.r.t. ground — the direction the air
// moves). Droop below horizontal θ_d = 80°·(1 − min(V/7.7, 1))^1.4: a standard sock is fully extended
// at 15 kt (7.7 m/s); 3 kt per band. Direction and droop are low-pass filtered (τ 0.6 s) plus a small
// flutter.
//
// TRAIL. Pre-allocated Line (capacity opts.trailCapacity, default 20 000 points) with per-vertex phase
// colour (coords.PHASE_PALETTE, identical to the strip charts); a point is appended when the
// aircraft moved more than max(0.15 m, 0.06 b) or the phase changed. When full, the oldest half is
// discarded. A faint ground projection and a vertical drop line help depth perception. The trail resets
// automatically when sim time goes backwards or the aircraft jumps > 250 m in one update.
//
// LOOK. Physically based lights (three r160 defaults): hemisphere sky/ground light + warm sun
// (elevation 52°) with a 2048² PCF-soft shadow map whose orthographic frustum follows the aircraft
// (≈ 2–3 mm/texel). Sky = gradient dome with sun glow rendered at the far plane, tone-mapped like the
// scene (ACES filmic) so it matches the distance fog at the horizon. Ground grid is procedural in the
// fragment shader (1 m / 10 m / 100 m lines + range rings at 10…1000 m, fwidth anti-aliased and faded
// where denser than ~3 px per cell) — one draw call, no textures, no moiré.

import * as THREE from '../../vendor/three.module.min.js';
import { OrbitControls } from '../../vendor/OrbitControls.js';
import { buildAircraftMesh } from './aircraftMesh.js';
import { setThreeVector, frameAngleScale, stateFromFrame, PHASE_PALETTE, phaseKey } from './coords.js';
import { G0, clamp, smoothstep, qRotateInv } from '../core/math.js';

export const CAMERA_MODES = Object.freeze(['chase', 'orbit', 'side', 'top', 'free']);
/** Display factor on control-surface (flap) deflections when the 'surfx' toggle is on (tilts stay true). */
export const SURFACE_EXAGGERATION = 3;
const finiteN = (a, n) => { for (let i = 0; i < n; i++) if (!Number.isFinite(a[i])) return false; return true; };
const LEGEND_PHASES = ['takeoff', 'hover', 'front', 'cruise', 'back', 'land'];

const SKY = {
  zenith: '#2f6db5', horizon: '#c9dcec', below: '#8b9aa6', sun: '#fff3dc',
};
const GROUND = {
  grassA: '#5f7550', grassB: '#788a5c', concrete: '#9a9d9f', grid: '#f4f7fa', ring: '#ffffff', axisN: '#ff5a4f', axisE: '#5aa8ff',
};
const RING_RADII = [10, 25, 50, 100, 200, 500, 1000];

// ------------------------------------------------------------------------------ pure helpers (tested)
/** Windsock full-extension speed: 15 kt (FAA AC 150/5345-27E: fully extended at 15 kt, 3 kt per band). */
export const WINDSOCK_FULL_MS = 15 * 0.514444;

/**
 * Target windsock pose for a NED wind vector (air velocity w.r.t. ground).
 * psi: azimuth the sock streams TOWARD (rad, 0 = North, +π/2 = East) = atan2(w_E, w_N)
 * droop: angle below horizontal, 80°·(1 − min(V_h/7.7, 1))^1.4 (limp sock ≈ 80° at calm).
 */
export function windsockTarget(windNED, prevPsi = 0) {
  // non-finite input (diverged sim) is treated as calm so the filtered sock state can never become NaN
  const wN = windNED && Number.isFinite(windNED[0]) ? windNED[0] : 0;
  const wE = windNED && Number.isFinite(windNED[1]) ? windNED[1] : 0;
  const V = Math.hypot(wN, wE);
  const psi = V > 0.05 ? Math.atan2(wE, wN) : (Number.isFinite(prevPsi) ? prevPsi : 0);
  const ext = clamp(V / WINDSOCK_FULL_MS, 0, 1);
  return { psi, droop: (80 * Math.PI / 180) * Math.pow(1 - ext, 1.4), speed: V, extension: ext };
}

/**
 * Heading (rad, NED azimuth) used to place chase/side cameras: unit-vector blend of the body heading
 * and the ground track, the latter weighted by smoothstep(1.5, 5, V_ground). Body heading = azimuth of
 * the horizontal projection of x_b (exactly the Euler yaw ψ, independent of roll, for |θ| < 90°); near
 * the vertical (|sinθ| > 0.85, tail-sitter hover) z_b·sinθ is blended in with weight
 * smoothstep(0.85, 0.98, |sinθ|), so the heading stays defined at θ = ±90° (belly direction).
 */
export function viewHeading(q, velNED) {
  const w = q[0], x = q[1], y = q[2], z = q[3];
  const xbN = 1 - 2 * (y * y + z * z), xbE = 2 * (x * y + w * z), xbD = 2 * (x * z - w * y);
  const zbN = 2 * (x * z + w * y), zbE = 2 * (y * z - w * x);
  const sTh = -xbD;
  const wz = smoothstep(0.85, 0.98, Math.abs(sTh)) * sTh;
  let hN = xbN + zbN * wz, hE = xbE + zbE * wz;
  const hb = Math.hypot(hN, hE) || 1;
  hN /= hb; hE /= hb;
  const vN = velNED ? velNED[0] : 0, vE = velNED ? velNED[1] : 0;
  const gs = Math.hypot(vN, vE);
  if (gs > 1e-6) {
    const wv = smoothstep(1.5, 5, gs);
    hN = (1 - wv) * hN + (wv * vN) / gs;
    hE = (1 - wv) * hE + (wv * vE) / gs;
  }
  return Math.atan2(hE, hN);
}

/**
 * Velocity of the CG relative to the air, in body axes: v_air,b = Rᵀ(q)·(v_NED − w_NED), where w_NED is
 * the wind (air velocity w.r.t. ground, TelemetryFrame.wind) — the same quantity as Physics.evaluate()'s
 * airVelBody (model.js), so rotor-wash streamtubes are correct when only frames are available.
 * Missing/non-finite wind is taken as calm. Returns null when q or v is unusable.
 */
export function airVelBodyFromNED(q, velNED, windNED, out = [0, 0, 0]) {
  if (!q || !velNED) return null;
  const w = windNED || [0, 0, 0];
  const a = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    const wi = Number.isFinite(w[i]) ? w[i] : 0;
    a[i] = velNED[i] - wi;
    if (!Number.isFinite(a[i])) return null;
  }
  for (let i = 0; i < 4; i++) if (!Number.isFinite(q[i])) return null;
  const b = qRotateInv(q, a);
  out[0] = b[0]; out[1] = b[1]; out[2] = b[2];
  return out;
}

/**
 * Fixed-capacity polyline store for the flight-path trail: positions, per-vertex colours and a ground
 * projection (y = groundY), all Float32Array views ready for BufferAttributes. When full, the oldest
 * half is discarded (amortised O(1) per point). Tracks the contiguous vertex range modified since the
 * last takeDirty() so that several pushes between two rendered frames are uploaded together.
 */
export class TrailBuffer {
  constructor(capacity = 20000, groundY = 0.03) {
    this.cap = Math.max(4, capacity | 0);
    this.pos = new Float32Array(this.cap * 3);
    this.col = new Float32Array(this.cap * 3);
    this.ground = new Float32Array(this.cap * 3);
    this.groundY = groundY;
    this.n = 0;
    this.dirtyFrom = Infinity;
    this.dirtyTo = -1;
  }
  reset() { this.n = 0; this.dirtyFrom = Infinity; this.dirtyTo = -1; }
  _mark(from, to) { if (from < this.dirtyFrom) this.dirtyFrom = from; if (to > this.dirtyTo) this.dirtyTo = to; }
  push(x, y, z, r, g, b) {
    if (this.n >= this.cap) {
      const keep = this.cap >> 1, drop = this.n - keep;
      this.pos.copyWithin(0, drop * 3, this.n * 3);
      this.col.copyWithin(0, drop * 3, this.n * 3);
      this.ground.copyWithin(0, drop * 3, this.n * 3);
      this.n = keep;
      this._mark(0, keep);
    }
    const i = this.n * 3;
    this.pos[i] = x; this.pos[i + 1] = y; this.pos[i + 2] = z;
    this.col[i] = r; this.col[i + 1] = g; this.col[i + 2] = b;
    this.ground[i] = x; this.ground[i + 1] = this.groundY; this.ground[i + 2] = z;
    this._mark(this.n, this.n + 1);
    this.n++;
  }
  /** Vertex range [from, to) modified since the last call, or null. Clears the range. */
  takeDirty() {
    if (this.dirtyTo < this.dirtyFrom) return null;
    const r = [this.dirtyFrom, this.dirtyTo];
    this.dirtyFrom = Infinity; this.dirtyTo = -1;
    return r;
  }
}

/**
 * Ground mesh: a disc in the three.js XZ plane (y = 0, normal +Y) built from geometrically growing
 * rings r_k = r1·ratio^(k−1) (k ≥ 1, plus the centre) up to rMax, nTheta sectors.
 *
 * Why not one 2-triangle plane: rasterisers interpolate depth over each triangle from clipped vertex
 * coordinates in float32. With a 24 km triangle and a 5 cm near plane, the per-pixel depth error near
 * the camera is larger than the few-mm separation of decals that lie on the ground (pad, labels,
 * shadows), so they z-fight or disappear (seen in SwiftShader when the camera sits 1–5 m from the pad).
 * With a ring spacing that grows with distance, each triangle's size stays a fixed fraction
 * (ratio − 1) of its distance from the centre, so the relative interpolation error stays bounded.
 * Cost: rings·nTheta·2 triangles (≈ 2 k for the defaults).
 *
 * @returns {{positions: Float32Array, indices: Uint16Array|Uint32Array, rings: number}}
 */
export function groundDiscMesh(rMax = 12000, r1 = 1.5, ratio = 1.5, nTheta = 48) {
  const radii = [0];
  for (let r = r1; r < rMax; r *= ratio) radii.push(r);
  radii.push(rMax);
  const nr = radii.length;
  // centre vertex + nTheta vertices per ring (k ≥ 1)
  const nv = 1 + (nr - 1) * nTheta;
  const positions = new Float32Array(nv * 3);
  for (let k = 1; k < nr; k++) {
    for (let j = 0; j < nTheta; j++) {
      const a = (j / nTheta) * 2 * Math.PI, v = 1 + (k - 1) * nTheta + j;
      positions[v * 3] = radii[k] * Math.cos(a);
      positions[v * 3 + 2] = radii[k] * Math.sin(a);
    }
  }
  const idx = [];
  const at = (k, j) => (k === 0 ? 0 : 1 + (k - 1) * nTheta + (j % nTheta));
  // winding: counter-clockwise seen from +Y. With x = cos a, z = sin a, increasing a turns from +X
  // towards +Z, which is clockwise seen from above (+Y), so (outer j+1, outer j) order gives +Y normals.
  for (let j = 0; j < nTheta; j++) idx.push(0, at(1, j + 1), at(1, j));
  for (let k = 1; k < nr - 1; k++) {
    for (let j = 0; j < nTheta; j++) {
      const a = at(k, j), b = at(k, j + 1), c = at(k + 1, j), d = at(k + 1, j + 1);
      idx.push(a, b, c, b, d, c);
    }
  }
  const indices = nv < 65536 ? new Uint16Array(idx) : new Uint32Array(idx);
  return { positions, indices, rings: nr - 1 };
}

function injectStyle() {
  if (typeof document === 'undefined' || document.getElementById('sky3-scene-style')) return;
  const st = document.createElement('style');
  st.id = 'sky3-scene-style';
  st.textContent = `
.sky3-scene-canvas { display:block; width:100%; height:100%; outline:none; touch-action:none; }
.sky3-legend { position:absolute; left:12px; bottom:12px; z-index:4; pointer-events:none; display:flex; gap:10px; flex-wrap:wrap;
  padding:6px 10px; border-radius:8px; background:rgba(13,17,23,0.66); border:1px solid rgba(255,255,255,0.08);
  font:500 11px/1.2 Inter, ui-sans-serif, system-ui, -apple-system, 'Segoe UI', Roboto, sans-serif; color:#c9d1d9;
  letter-spacing:0.02em; backdrop-filter: blur(6px); -webkit-backdrop-filter: blur(6px); }
.sky3-legend span { display:inline-flex; align-items:center; gap:5px; }
.sky3-legend i { display:inline-block; width:14px; height:3px; border-radius:2px; }
.sky3-scene-error { position:absolute; inset:0; display:flex; align-items:center; justify-content:center; color:#f0883e;
  font:13px system-ui, sans-serif; background:#0d1117; }`;
  document.head.appendChild(st);
}

/** Canvas texture helper (UI-only module, so DOM use is fine). */
function canvasTexture(w, h, draw) {
  const cv = document.createElement('canvas');
  cv.width = w; cv.height = h;
  const ctx = cv.getContext('2d');
  draw(ctx, w, h);
  const tex = new THREE.CanvasTexture(cv);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

// ------------------------------------------------------------------------------------------ shaders
const SKY_VERT = /* glsl */`
varying vec3 vDir;
void main() {
  vDir = position;
  vec4 p = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  gl_Position = p.xyww; // depth = 1 (far plane)
}`;
const SKY_FRAG = /* glsl */`
uniform vec3 uZenith;
uniform vec3 uHorizon;
uniform vec3 uBelow;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
varying vec3 vDir;
float sHash(vec2 p) { p = fract(p * vec2(234.34, 435.345)); p += dot(p, p + 34.23); return fract(p.x * p.y); }
float sNoise(vec2 p) {
  vec2 i = floor(p), f = fract(p); vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(sHash(i), sHash(i + vec2(1.0, 0.0)), u.x), mix(sHash(i + vec2(0.0, 1.0)), sHash(i + vec2(1.0, 1.0)), u.x), u.y);
}
void main() {
  vec3 d = normalize(vDir);
  float h = d.y;
  vec3 col;
  if (h >= 0.0) {
    col = mix(uHorizon, uZenith, pow(clamp(h, 0.0, 1.0), 0.5));
    // fair-weather cumulus: fbm on the cloud-deck plane (direction / height), faded toward the horizon
    vec2 uv = d.xz / (h + 0.06) * 0.9;
    float c = 0.0, a = 0.55;
    for (int k = 0; k < 5; k++) { c += a * sNoise(uv); uv = uv * 2.07 + 13.7; a *= 0.5; }
    float cov = smoothstep(0.52, 0.78, c) * smoothstep(0.02, 0.2, h);
    vec3 cloud = mix(uHorizon * 1.02, vec3(1.0), smoothstep(0.5, 0.9, c)) ;
    col = mix(col, cloud, cov * 0.85);
  } else col = mix(uHorizon, uBelow, clamp(-h * 5.0, 0.0, 1.0));
  float sd = max(dot(d, uSunDir), 0.0);
  col += uSunColor * (pow(sd, 900.0) * 6.0 + pow(sd, 24.0) * 0.22 + pow(sd, 4.0) * 0.06);
  gl_FragColor = vec4(col, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

const GROUND_FRAG_HEAD = /* glsl */`
uniform float uGridOn;
uniform vec3 uGrassA;
uniform vec3 uGrassB;
uniform vec3 uConcrete;
uniform vec3 uGridCol;
uniform vec3 uRingCol;
uniform vec3 uAxisN;
uniform vec3 uAxisE;
uniform vec2 uPad;
uniform float uApron;
varying vec3 vGWorld;
float gHash(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
float gNoise(vec2 p) {
  vec2 i = floor(p), f = fract(p); vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(gHash(i), gHash(i + vec2(1.0, 0.0)), u.x), mix(gHash(i + vec2(0.0, 1.0)), gHash(i + vec2(1.0, 1.0)), u.x), u.y);
}
float gFbm(vec2 p) { float a = 0.5, s = 0.0; for (int k = 0; k < 4; k++) { s += a * gNoise(p); p *= 2.03; a *= 0.5; } return s; }
// anti-aliased grid line of period 'cell' and width 'px' pixels, faded where cells get denser than ~3 px
float gLine(vec2 p, float cell, float px) {
  vec2 c = p / cell; vec2 w = max(fwidth(c), vec2(1e-6));
  vec2 g = abs(fract(c - 0.5) - 0.5) / w;
  float l = 1.0 - clamp(min(g.x, g.y) / px, 0.0, 1.0);
  return l * (1.0 - smoothstep(0.05, 0.25, max(w.x, w.y)));
}
float gRing(float r, float R, float px) {
  float w = max(fwidth(r), 1e-6);
  return (1.0 - clamp(abs(r - R) / (w * px), 0.0, 1.0)) * (1.0 - smoothstep(0.02 * R, 0.08 * R, w));
}
`;
const GROUND_FRAG_BODY = /* glsl */`
#include <map_fragment>
{
  vec2 gp = vGWorld.xz;
  vec2 dp = gp - uPad;
  float r = length(dp);
  float n1 = gFbm(gp * 0.03);
  float n2 = gNoise(gp * 0.7);
  vec3 col = mix(uGrassA, uGrassB, smoothstep(0.3, 0.72, n1));
  col *= 0.94 + 0.1 * n2;
  float apron = 1.0 - smoothstep(uApron - 0.12, uApron + 0.12, r);
  col = mix(col, uConcrete * (0.95 + 0.07 * n2), apron);
  if (uGridOn > 0.5) {
    float g = max(gLine(gp, 1.0, 0.8) * 0.07, max(gLine(gp, 10.0, 1.0) * 0.17, gLine(gp, 100.0, 1.3) * 0.28));
    col = mix(col, uGridCol, g);
    float rg = 0.0;
    rg = max(rg, gRing(r, 10.0, 1.1)); rg = max(rg, gRing(r, 25.0, 1.1)); rg = max(rg, gRing(r, 50.0, 1.2));
    rg = max(rg, gRing(r, 100.0, 1.3)); rg = max(rg, gRing(r, 200.0, 1.3)); rg = max(rg, gRing(r, 500.0, 1.4));
    rg = max(rg, gRing(r, 1000.0, 1.4));
    col = mix(col, uRingCol, rg * 0.42);
    float lim = 1.0 - smoothstep(900.0, 1000.0, r);
    float ax = (1.0 - clamp(abs(dp.x) / (max(fwidth(dp.x), 1e-6) * 1.8), 0.0, 1.0)) * lim * step(uApron, r);
    float ay = (1.0 - clamp(abs(dp.y) / (max(fwidth(dp.y), 1e-6) * 1.8), 0.0, 1.0)) * lim * step(uApron, r);
    col = mix(col, uAxisN, ax * (dp.y < 0.0 ? 0.75 : 0.35));
    col = mix(col, uAxisE, ay * 0.45);
  }
  diffuseColor.rgb *= col;
}`;

// ------------------------------------------------------------------------------------------ scene
/**
 * @param {HTMLElement} container element that will hold the canvas (made position:relative if static)
 * @param {object} [opts] { padNED=[0,0,0], windsockNED=[9,13,0], trailCapacity=20000, maxPixelRatio=2,
 *   shadows=true, antialias=true, autoRender=true, legend=true, preserveDrawingBuffer=false,
 *   camera='chase', toggles={}, sunElevationDeg=52, sunAzimuthDeg=215 (direction the light comes FROM,
 *   deg from North) }
 */
export function createScene(container, opts = {}) {
  injectStyle();
  const o = {
    padNED: [0, 0, 0], windsockNED: [9, 13, 0], trailCapacity: 20000, maxPixelRatio: 2, shadows: true,
    antialias: true, autoRender: true, legend: true, preserveDrawingBuffer: false, camera: 'chase',
    sunElevationDeg: 52, sunAzimuthDeg: 215, ...opts,
  };
  if (getComputedStyle(container).position === 'static') container.style.position = 'relative';

  // ---- renderer
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({ antialias: o.antialias, powerPreference: 'high-performance', preserveDrawingBuffer: o.preserveDrawingBuffer });
  } catch (err) {
    const div = document.createElement('div');
    div.className = 'sky3-scene-error';
    div.textContent = `WebGL is not available: ${err?.message || err}`;
    container.appendChild(div);
    throw err;
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, o.maxPixelRatio));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.0;
  renderer.shadowMap.enabled = !!o.shadows;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.domElement.className = 'sky3-scene-canvas';
  renderer.domElement.tabIndex = 0;
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const horizonColor = new THREE.Color(SKY.horizon);
  scene.fog = new THREE.Fog(horizonColor, 250, 5200);
  scene.background = horizonColor.clone();

  const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 30000);
  camera.position.set(6, 3, 6);

  // ---- sun & sky
  const el = o.sunElevationDeg * Math.PI / 180, az = o.sunAzimuthDeg * Math.PI / 180;
  // direction TOWARD the sun (three): horizontal part along the azimuth it shines from
  const sunDir = new THREE.Vector3(Math.sin(az) * Math.cos(el), Math.sin(el), -Math.cos(az) * Math.cos(el)).normalize();
  const hemi = new THREE.HemisphereLight(0xcfe3f7, 0x5b5546, 1.25);
  scene.add(hemi);
  const sun = new THREE.DirectionalLight(0xfff0dc, 2.6);
  sun.castShadow = !!o.shadows;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.bias = -0.0002;
  sun.shadow.normalBias = 0.015;
  scene.add(sun);
  scene.add(sun.target);
  // weak shadowless fill from the opposite side so the shaded side of the airframe keeps its form
  const fill = new THREE.DirectionalLight(0xdfe9ff, 0.55);
  fill.position.set(-sunDir.x, 0.45, -sunDir.z).multiplyScalar(50);
  scene.add(fill);

  const skyMat = new THREE.ShaderMaterial({
    vertexShader: SKY_VERT, fragmentShader: SKY_FRAG, side: THREE.BackSide, depthWrite: false, fog: false,
    uniforms: {
      uZenith: { value: new THREE.Color(SKY.zenith) }, uHorizon: { value: horizonColor.clone() },
      uBelow: { value: new THREE.Color(SKY.below) }, uSunDir: { value: sunDir.clone() }, uSunColor: { value: new THREE.Color(SKY.sun) },
    },
  });
  const sky = new THREE.Mesh(new THREE.SphereGeometry(10, 32, 16), skyMat);
  sky.frustumCulled = false;
  sky.renderOrder = -10;
  scene.add(sky);

  // ---- ground
  const padThree = new THREE.Vector3();
  setThreeVector(padThree, o.padNED);
  padThree.y = 0;
  const groundUniforms = {
    uGridOn: { value: 1 }, uGrassA: { value: new THREE.Color(GROUND.grassA) }, uGrassB: { value: new THREE.Color(GROUND.grassB) },
    uConcrete: { value: new THREE.Color(GROUND.concrete) }, uGridCol: { value: new THREE.Color(GROUND.grid) },
    uRingCol: { value: new THREE.Color(GROUND.ring) }, uAxisN: { value: new THREE.Color(GROUND.axisN) }, uAxisE: { value: new THREE.Color(GROUND.axisE) },
    uPad: { value: new THREE.Vector2(padThree.x, padThree.z) }, uApron: { value: 7 },
  };
  const groundMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.96, metalness: 0 });
  groundMat.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, groundUniforms);
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vGWorld;')
      .replace('#include <project_vertex>', '#include <project_vertex>\nvGWorld = (modelMatrix * vec4(transformed, 1.0)).xyz;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', `#include <common>\n${GROUND_FRAG_HEAD}`)
      .replace('#include <map_fragment>', GROUND_FRAG_BODY);
  };
  groundMat.customProgramCacheKey = () => 'sky3-ground-v1';
  // tessellated disc (see groundDiscMesh) so decals a few mm above the ground keep their depth order
  const gm = groundDiscMesh(12000, 1.5, 1.5, 48);
  const groundGeo = new THREE.BufferGeometry();
  groundGeo.setAttribute('position', new THREE.BufferAttribute(gm.positions, 3));
  groundGeo.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(gm.positions.length).map((_, i) => (i % 3 === 1 ? 1 : 0)), 3));
  groundGeo.setIndex(new THREE.BufferAttribute(gm.indices, 1));
  groundGeo.translate(padThree.x, 0, padThree.z);
  const ground = new THREE.Mesh(groundGeo, groundMat);
  ground.receiveShadow = true;
  ground.name = 'ground';
  scene.add(ground);

  // ---- static props: pad, labels, windsock
  const statics = new THREE.Group();
  statics.name = 'statics';
  scene.add(statics);
  const labels = new THREE.Group();
  labels.name = 'labels';
  statics.add(labels);
  let pad = null;
  function buildPad(radius) {
    if (pad) { statics.remove(pad); disposeTree(pad); }
    pad = new THREE.Group();
    pad.name = 'pad';
    const tex = canvasTexture(512, 512, (c, w, h) => {
      const cx = w / 2, cy = h / 2, R = w / 2 - 2;
      c.clearRect(0, 0, w, h);
      c.fillStyle = '#3a3e44'; c.beginPath(); c.arc(cx, cy, R, 0, Math.PI * 2); c.fill();
      c.strokeStyle = '#f2c230'; c.lineWidth = 0.07 * w; c.beginPath(); c.arc(cx, cy, R - 0.06 * w, 0, Math.PI * 2); c.stroke();
      c.strokeStyle = 'rgba(255,255,255,0.85)'; c.lineWidth = 0.012 * w; c.beginPath(); c.arc(cx, cy, R - 0.13 * w, 0, Math.PI * 2); c.stroke();
      c.fillStyle = '#f5f7fa';
      const hw = 0.3 * w, hh = 0.42 * w, bar = 0.085 * w;
      c.fillRect(cx - hw / 2, cy - hh / 2, bar, hh);
      c.fillRect(cx + hw / 2 - bar, cy - hh / 2, bar, hh);
      c.fillRect(cx - hw / 2, cy - bar / 2, hw, bar);
    });
    const m = new THREE.MeshStandardMaterial({ map: tex, transparent: true, roughness: 0.85, metalness: 0, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -4 });
    const g = new THREE.CircleGeometry(radius, 64);
    g.rotateX(-Math.PI / 2);
    const disc = new THREE.Mesh(g, m);
    disc.receiveShadow = true;
    disc.position.y = 0.01;
    disc.renderOrder = 1;
    pad.add(disc);
    // edge lights
    const lg = new THREE.CylinderGeometry(0.022, 0.03, 0.05, 10);
    const lm = new THREE.MeshStandardMaterial({ color: 0xb9f59a, emissive: 0x58c43c, emissiveIntensity: 0.9, roughness: 0.4 });
    const n = 16;
    for (let k = 0; k < n; k++) {
      const a = (k / n) * Math.PI * 2;
      const s = new THREE.Mesh(lg, lm);
      s.position.set(Math.cos(a) * (radius + 0.18), 0.025, Math.sin(a) * (radius + 0.18));
      pad.add(s);
    }
    pad.position.copy(padThree);
    statics.add(pad);
    groundUniforms.uApron.value = radius + 4.5;
  }

  function makeGroundLabel(text, color, height) {
    const fs = 96;
    let tw = 0;
    const tex = canvasTexture(1, 1, () => {});
    const cv = tex.image;
    const ctx = cv.getContext('2d');
    ctx.font = `700 ${fs}px Inter, system-ui, sans-serif`;
    tw = Math.ceil(ctx.measureText(text).width) + 24;
    cv.width = tw; cv.height = fs + 24;
    ctx.font = `700 ${fs}px Inter, system-ui, sans-serif`;
    ctx.fillStyle = color;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, cv.width / 2, cv.height / 2 + 4);
    tex.needsUpdate = true;
    const m = new THREE.MeshBasicMaterial({ map: tex, transparent: true, opacity: 0.85, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -6 });
    const g = new THREE.PlaneGeometry((height * cv.width) / cv.height, height);
    const mesh = new THREE.Mesh(g, m);
    mesh.renderOrder = 2;
    return mesh;
  }
  function buildLabels() {
    for (const R of RING_RADII) {
      const h = clamp(0.055 * R, 0.7, 40);
      const txt = R >= 1000 ? `${R / 1000} km` : `${R} m`;
      for (let k = 0; k < 4; k++) {
        const lab = makeGroundLabel(txt, '#ffffff', h);
        // place just outside the ring at N/E/S/W, text 'up' pointing outward (readable from the pad)
        const a = (k * Math.PI) / 2; // heading 0 = North
        const rr = R + 0.75 * h;
        lab.position.set(padThree.x + Math.sin(a) * rr, 0.02, padThree.z - Math.cos(a) * rr);
        // intrinsic Y·X: Rx(−90°) lays the text flat with its 'up' toward North, Ry(−a) turns it to heading a
        lab.rotation.set(-Math.PI / 2, -a, 0, 'YXZ');
        labels.add(lab);
      }
    }
    const letters = [['N', 0, '#ff6b61'], ['E', 90, '#ffffff'], ['S', 180, '#ffffff'], ['W', 270, '#ffffff']];
    for (const [L, deg, col] of letters) {
      const a = deg * Math.PI / 180;
      const lab = makeGroundLabel(L, col, 3.2);
      lab.position.set(padThree.x + Math.sin(a) * 35, 0.02, padThree.z - Math.cos(a) * 35);
      lab.rotation.set(-Math.PI / 2, -a, 0, 'YXZ');
      labels.add(lab);
    }
  }

  // windsock
  const sock = { group: new THREE.Group(), yaw: new THREE.Group(), droop: new THREE.Group(), cloth: null, psi: 0, droopAng: 1.3, speed: 0, t: 0, target: [0, 0, 0] };
  (function buildWindsock() {
    const poleH = 4.6;
    const pm = new THREE.MeshStandardMaterial({ color: 0xd9dde2, roughness: 0.5, metalness: 0.4 });
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.05, poleH, 12), pm);
    pole.position.y = poleH / 2;
    pole.castShadow = true;
    sock.group.add(pole);
    const base = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.26, 0.12, 16), new THREE.MeshStandardMaterial({ color: 0x8d9196, roughness: 0.9 }));
    base.position.y = 0.06;
    base.receiveShadow = true;
    sock.group.add(base);
    sock.yaw.position.y = poleH - 0.12;
    sock.group.add(sock.yaw);
    sock.yaw.add(sock.droop);
    // stripes: 5 bands orange/white (DataTexture → no DOM needed)
    const bands = 5, data = new Uint8Array(bands * 4);
    for (let i = 0; i < bands; i++) {
      const orange = i % 2 === 0;
      data.set(orange ? [255, 92, 20, 255] : [245, 245, 245, 255], i * 4);
    }
    const stripe = new THREE.DataTexture(data, 1, bands, THREE.RGBAFormat);
    stripe.colorSpace = THREE.SRGBColorSpace;
    stripe.magFilter = THREE.NearestFilter;
    stripe.needsUpdate = true;
    const L = 2.1;
    const cg = new THREE.CylinderGeometry(0.085, 0.24, L, 20, 6, true);
    // CylinderGeometry: axis +Y, v=0 at bottom (wide mouth). Map +Y → +X and put the mouth at the pole.
    cg.rotateZ(-Math.PI / 2);
    cg.translate(L / 2 + 0.05, 0, 0);
    const cloth = new THREE.Mesh(cg, new THREE.MeshStandardMaterial({ map: stripe, side: THREE.DoubleSide, roughness: 0.8 }));
    cloth.castShadow = true;
    sock.cloth = cloth;
    sock.droop.add(cloth);
    const ring = new THREE.Mesh(new THREE.TorusGeometry(0.24, 0.012, 6, 24), pm);
    ring.rotation.y = Math.PI / 2;
    ring.position.x = 0.05;
    sock.droop.add(ring);
    const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.3, 6), pm);
    arm.rotation.z = Math.PI / 2;
    arm.position.x = -0.1;
    sock.yaw.add(arm);
    setThreeVector(sock.group.position, o.windsockNED);
    sock.group.position.y = 0;
    statics.add(sock.group);
  })();

  // scattered trees (2 instanced draw calls): scale reference and motion parallax at altitude.
  // Deterministic layout (mulberry32), kept clear of the pad (r > 70 m) and out to 1.6 km.
  (function buildTrees() {
    let seed = 0x5eed1234;
    const rnd = () => { seed |= 0; seed = (seed + 0x6d2b79f5) | 0; let t = Math.imul(seed ^ (seed >>> 15), 1 | seed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
    const N = 900;
    const foliageGeo = new THREE.ConeGeometry(1, 1, 7, 1);
    foliageGeo.translate(0, 0.5, 0);
    const trunkGeo = new THREE.CylinderGeometry(0.12, 0.16, 1, 5);
    trunkGeo.translate(0, 0.5, 0);
    const fol = new THREE.InstancedMesh(foliageGeo, new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.9, flatShading: true }), N);
    const trk = new THREE.InstancedMesh(trunkGeo, new THREE.MeshStandardMaterial({ color: 0x5a4632, roughness: 0.95 }), N);
    const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), sc = new THREE.Vector3(), ps = new THREE.Vector3(), col = new THREE.Color();
    const greens = [0x2f5a2e, 0x3b6b35, 0x466f3a, 0x2c4f30, 0x557a3d];
    let k = 0;
    while (k < N) {
      // clustered: pick a grove centre, then jitter around it
      const r = 70 + Math.pow(rnd(), 0.7) * 1530, a = rnd() * Math.PI * 2;
      const cx = padThree.x + Math.cos(a) * r, cz = padThree.z + Math.sin(a) * r;
      const nGrove = 3 + Math.floor(rnd() * 9);
      for (let j = 0; j < nGrove && k < N; j++, k++) {
        const x = cx + (rnd() - 0.5) * 40, z = cz + (rnd() - 0.5) * 40;
        const h = 6 + rnd() * 9, w = 1.6 + rnd() * 1.8;
        const trunkH = 0.22 * h;
        q.setFromAxisAngle(ps.set(0, 1, 0), rnd() * 6.28);
        m4.compose(ps.set(x, trunkH * 0.85, z), q, sc.set(w, h - trunkH * 0.85, w));
        fol.setMatrixAt(k, m4);
        fol.setColorAt(k, col.setHex(greens[Math.floor(rnd() * greens.length)]).multiplyScalar(0.85 + 0.3 * rnd()));
        m4.compose(ps.set(x, 0, z), q, sc.set(1, trunkH, 1));
        trk.setMatrixAt(k, m4);
      }
    }
    fol.instanceMatrix.needsUpdate = true;
    trk.instanceMatrix.needsUpdate = true;
    if (fol.instanceColor) fol.instanceColor.needsUpdate = true;
    fol.frustumCulled = false; trk.frustumCulled = false; // spread over the whole field
    fol.name = 'trees';
    statics.add(fol, trk);
  })();

  function updateWindsock(dt) {
    const tgt = windsockTarget(sock.target, sock.psi);
    const a = 1 - Math.exp(-dt / 0.6);
    let d = tgt.psi - sock.psi;
    d -= 2 * Math.PI * Math.round(d / (2 * Math.PI));
    sock.psi += d * a;
    sock.speed += (tgt.speed - sock.speed) * a;
    const ext = tgt.extension;
    sock.droopAng += (tgt.droop - sock.droopAng) * a;
    sock.t += dt;
    const flutter = (0.02 + 0.05 * ext) * Math.sin(sock.t * (5 + 6 * ext)) + 0.02 * Math.sin(sock.t * 13.7);
    // sock local +X → three heading ψ: Ry(π/2 − ψ)
    sock.yaw.rotation.y = Math.PI / 2 - sock.psi + flutter;
    sock.droop.rotation.z = -sock.droopAng + 0.5 * flutter * ext;
  }

  // ---- trail
  const tb = new TrailBuffer(Math.max(1000, o.trailCapacity | 0), 0.03);
  const trailGeo = new THREE.BufferGeometry();
  const trailPosAttr = new THREE.BufferAttribute(tb.pos, 3).setUsage(THREE.DynamicDrawUsage);
  const trailColAttr = new THREE.BufferAttribute(tb.col, 3).setUsage(THREE.DynamicDrawUsage);
  trailGeo.setAttribute('position', trailPosAttr);
  trailGeo.setAttribute('color', trailColAttr);
  trailGeo.setDrawRange(0, 0);
  const trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.95, fog: true }));
  trailLine.frustumCulled = false;
  trailLine.renderOrder = 3;
  const shadowGeo = new THREE.BufferGeometry();
  const shadowPosAttr = new THREE.BufferAttribute(tb.ground, 3).setUsage(THREE.DynamicDrawUsage);
  shadowGeo.setAttribute('position', shadowPosAttr);
  shadowGeo.setDrawRange(0, 0);
  const shadowLine = new THREE.Line(shadowGeo, new THREE.LineBasicMaterial({ color: 0x0b0f14, transparent: true, opacity: 0.28, depthWrite: false }));
  shadowLine.frustumCulled = false;
  const dropGeo = new THREE.BufferGeometry();
  const dropPos = new Float32Array(6);
  const dropAttr = new THREE.BufferAttribute(dropPos, 3).setUsage(THREE.DynamicDrawUsage);
  dropGeo.setAttribute('position', dropAttr);
  const dropLine = new THREE.Line(dropGeo, new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.45, depthWrite: false }));
  dropLine.frustumCulled = false;
  const nadirGeo = new THREE.RingGeometry(0.85, 1, 40);
  nadirGeo.rotateX(-Math.PI / 2);
  const nadir = new THREE.Mesh(nadirGeo, new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.5, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -8 }));
  nadir.renderOrder = 3;
  const trailGroup = new THREE.Group();
  trailGroup.name = 'trail';
  trailGroup.add(trailLine, shadowLine, dropLine, nadir);
  scene.add(trailGroup);
  const trail = { last: new THREE.Vector3(), lastKey: null, lastT: null, minStep: 0.15 };
  const phaseRGB = {};
  for (const [k, hex] of Object.entries(PHASE_PALETTE)) { const c = new THREE.Color(hex); phaseRGB[k] = [c.r, c.g, c.b]; }

  /** Upload the vertex range touched since the last frame (one contiguous range per attribute). */
  function flushTrail() {
    const r = tb.takeDirty();
    if (!r) return;
    const start = r[0] * 3, count = (r[1] - r[0]) * 3;
    for (const attr of [trailPosAttr, trailColAttr, shadowPosAttr]) {
      if (typeof attr.addUpdateRange === 'function') { attr.clearUpdateRanges(); attr.addUpdateRange(start, count); }
      attr.needsUpdate = true;
    }
  }
  function resetTrail() {
    tb.reset();
    trail.lastKey = null;
    trailGeo.setDrawRange(0, 0);
    shadowGeo.setDrawRange(0, 0);
  }
  function pushTrail(p, key) {
    const c = phaseRGB[key] || phaseRGB.other;
    tb.push(p.x, p.y, p.z, c[0], c[1], c[2]);
    trailGeo.setDrawRange(0, tb.n);
    shadowGeo.setDrawRange(0, tb.n);
    trail.last.copy(p);
    trail.lastKey = key;
  }

  // ---- legend
  let legendEl = null;
  if (o.legend && typeof document !== 'undefined') {
    legendEl = document.createElement('div');
    legendEl.className = 'sky3-legend';
    legendEl.innerHTML = LEGEND_PHASES.map((k) => `<span><i style="background:${PHASE_PALETTE[k]}"></i>${k === 'front' ? 'front trans.' : k === 'back' ? 'back trans.' : k}</span>`).join('');
    container.appendChild(legendEl);
  }

  // ---- controls & camera rig
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.12;
  controls.enabled = false;
  controls.maxPolarAngle = Math.PI * 0.495;
  const rig = {
    mode: CAMERA_MODES.includes(o.camera) ? o.camera : 'chase',
    heading: 0, offset: new THREE.Vector3(), init: false, zoom: 1,
    target: new THREE.Vector3(), lastTarget: new THREE.Vector3(), headingInit: false,
  };
  const _desired = new THREE.Vector3(), _tmp = new THREE.Vector3();
  const onWheel = (ev) => {
    if (controls.enabled) return;
    ev.preventDefault();
    rig.zoom = clamp(rig.zoom * Math.exp(ev.deltaY * 0.0012), 0.25, 12);
  };
  renderer.domElement.addEventListener('wheel', onWheel, { passive: false });

  // ---- aircraft
  let aircraft = null;
  let model = null;
  let span = 2.4;
  let weightN = 0;
  const latest = { t: null, vel: [0, 0, 0], q: [1, 0, 0, 0] };
  let angleScale = Math.PI / 180;
  const _frameState = {};
  const toggles = { forces: false, trail: true, xray: false, wash: false, grid: true, wind: true, surfx: false, ...(o.toggles || {}) };

  function setModel(m) {
    if (aircraft) { aircraft.dispose(); aircraft = null; }
    model = m || null;
    if (!model) return;
    aircraft = buildAircraftMesh(model, { labels: true });
    span = aircraft.size.span || 2.4;
    weightN = (model.mass > 0 ? model.mass : 0) * G0;
    scene.add(aircraft.group);
    aircraft.setXray(toggles.xray);
    aircraft.setWashVisible(toggles.wash);
    aircraft.setForcesVisible(toggles.forces);
    // rest on the pad until the first update
    aircraft.group.position.set(padThree.x, aircraft.size.bottom + 0.02, padThree.z);
    aircraft.group.quaternion.identity();
    rig.target.copy(aircraft.group.position);
    rig.init = false;
    trail.minStep = Math.max(0.15, 0.06 * span);
    buildPad(clamp(0.75 * span, 1.6, 6));
    const s = clamp(aircraft.size.radius * 1.25 + 0.6, 1.5, 30);
    const sc = sun.shadow.camera;
    sc.left = -s; sc.right = s; sc.top = s; sc.bottom = -s;
    sc.updateProjectionMatrix();
    resetTrail();
  }

  // ---- forces from snapshot / eval (reused containers)
  const forcesOut = { rotors: [], aero: null, weight: 0 };
  const aeroF = { F: [0, 0, 0] };
  function gatherForces(snapshot, ev) {
    if (ev && ev.forces) return ev.forces;
    const src = (ev && Array.isArray(ev.rotors)) ? ev.rotors : (snapshot && snapshot.rotors) || [];
    forcesOut.rotors.length = src.length;
    for (let i = 0; i < src.length; i++) {
      const r = src[i] || {};
      const slot = forcesOut.rotors[i] || (forcesOut.rotors[i] = { T: 0, vi: undefined });
      slot.T = Number.isFinite(r.T) ? r.T : Number.isFinite(r.thrust) ? r.thrust : 0;
      slot.vi = Number.isFinite(r.vi) ? r.vi : undefined;
    }
    forcesOut.aero = null;
    if (ev && Array.isArray(ev.surfaces) && ev.surfaces.length) {
      aeroF.F[0] = aeroF.F[1] = aeroF.F[2] = 0;
      for (const s of ev.surfaces) if (s && s.F) { aeroF.F[0] += s.F[0]; aeroF.F[1] += s.F[1]; aeroF.F[2] += s.F[2]; }
      forcesOut.aero = aeroF;
    } else if (snapshot && Number.isFinite(snapshot.wingLift) && snapshot.q) {
      const fb = qRotateInv(snapshot.q, [0, 0, -snapshot.wingLift]); // world-up lift → body
      aeroF.F[0] = fb[0]; aeroF.F[1] = fb[1]; aeroF.F[2] = fb[2];
      forcesOut.aero = aeroF;
    }
    forcesOut.weight = weightN;
    return forcesOut;
  }
  const washOut = { airVelBody: null, rho: 1.225, rotors: null };
  const airVelScratch = [0, 0, 0];

  /** Apply a simulation state (see header). */
  function update(state, snapshot, ev) {
    if (!aircraft) return;
    let st = state;
    if ((!st || !st.q || !st.pos) && snapshot) {
      angleScale = frameAngleScale(snapshot, angleScale);
      st = stateFromFrame(snapshot, angleScale, _frameState);
    }
    if (!st || !st.pos || !st.q) return;
    // A diverged simulation (NaN/Inf pose) must not poison the filtered camera, trail or windsock state:
    // keep showing the last good pose.
    if (!finiteN(st.pos, 3) || !finiteN(st.q, 4)) return;
    if (snapshot && snapshot.wind && finiteN(snapshot.wind, 3)) { sock.target[0] = snapshot.wind[0]; sock.target[1] = snapshot.wind[1]; sock.target[2] = snapshot.wind[2]; }
    const forces = toggles.forces ? gatherForces(snapshot, ev) : null;
    if (toggles.wash) {
      // streamtubes need rotor thrust / induced velocity: taken from the force set (or gathered here),
      // and the air-relative velocity (from the eval, else Rᵀ(v − w) from the state/frame)
      washOut.airVelBody = (ev && ev.airVelBody)
        || airVelBodyFromNED(st.q, st.vel || snapshot?.vel, snapshot?.wind, airVelScratch);
      washOut.rho = (snapshot && snapshot.rho) || 1.225;
      washOut.rotors = (forces || gatherForces(snapshot, ev)).rotors;
    }
    aircraft.update(st, { showForces: toggles.forces, forces, showWash: toggles.wash, wash: toggles.wash ? washOut : undefined, surfaceGain: toggles.surfx ? SURFACE_EXAGGERATION : 1 });
    const P = aircraft.group.position;
    const t = st.t ?? snapshot?.t ?? null;
    // trail bookkeeping
    if (t != null && trail.lastT != null && t < trail.lastT - 1e-6) resetTrail();
    if (tb.n > 0 && P.distanceToSquared(trail.last) > 250 * 250) { resetTrail(); rig.init = false; }
    trail.lastT = t;
    const key = phaseKey(snapshot ? (snapshot.phase ?? snapshot.mode) : 'other');
    if (tb.n === 0 || key !== trail.lastKey || P.distanceToSquared(trail.last) > trail.minStep * trail.minStep) pushTrail(P, key);
    latest.t = t;
    const v = st.vel || snapshot?.vel;
    if (v && finiteN(v, 3)) { latest.vel[0] = v[0]; latest.vel[1] = v[1]; latest.vel[2] = v[2]; }
    latest.q[0] = st.q[0]; latest.q[1] = st.q[1]; latest.q[2] = st.q[2]; latest.q[3] = st.q[3];
  }

  // ---- camera update
  function desiredOffset(mode, psi, out) {
    const z = rig.zoom;
    if (mode === 'side') {
      const d = (1.25 * span + 1.1) * z;
      // right-wing direction of heading ψ in three: (cos ψ, 0, sin ψ)
      return out.set(Math.cos(psi) * d, 0.1 * d, Math.sin(psi) * d);
    }
    if (mode === 'top') {
      const h = (3.2 * span + 6) * z;
      return out.set(0, h, 0.001 * h);
    }
    const d = (1.3 * span + 1.3) * z;
    const elv = 12 * Math.PI / 180;
    return out.set(-Math.sin(psi) * Math.cos(elv) * d, Math.sin(elv) * d + 0.12 * span, Math.cos(psi) * Math.cos(elv) * d);
  }

  function updateCamera(dt) {
    if (!aircraft) return;
    const P = aircraft.group.position;
    rig.target.copy(P);
    const mode = rig.mode;
    if (mode === 'orbit' || mode === 'free') {
      if (mode === 'orbit') {
        _tmp.subVectors(P, rig.lastTarget);
        camera.position.add(_tmp);
        controls.target.add(_tmp);
      }
      controls.update();
    } else {
      const psiT = viewHeading(latest.q, latest.vel);
      if (!rig.headingInit) { rig.heading = psiT; rig.headingInit = true; }
      const tauH = mode === 'side' ? 1.6 : 0.7;
      let d = psiT - rig.heading;
      d -= 2 * Math.PI * Math.round(d / (2 * Math.PI));
      rig.heading += d * (1 - Math.exp(-dt / tauH));
      desiredOffset(mode, rig.heading, _desired);
      if (!rig.init) { rig.offset.copy(_desired); rig.init = true; }
      else rig.offset.lerp(_desired, 1 - Math.exp(-dt / 0.25));
      camera.position.copy(P).add(rig.offset);
      if (camera.position.y < 0.25) camera.position.y = 0.25;
      if (mode === 'top') camera.up.set(0, 0, -1); else camera.up.set(0, 1, 0);
      camera.lookAt(P);
    }
    rig.lastTarget.copy(P);
    // dynamic near plane for depth precision
    const dist = camera.position.distanceTo(P);
    const near = clamp(dist * 0.01, 0.02, 2);
    if (Math.abs(near - camera.near) > 0.1 * camera.near) { camera.near = near; camera.updateProjectionMatrix(); }
  }

  function updateSun() {
    const P = aircraft ? aircraft.group.position : padThree;
    const D = 60;
    sun.position.copy(P).addScaledVector(sunDir, D);
    sun.target.position.copy(P);
    sun.target.updateMatrixWorld();
    const sc = sun.shadow.camera;
    const r = aircraft ? aircraft.size.radius : 2;
    const far = D + Math.max(P.y, 0) / Math.max(sunDir.y, 0.1) + 3 * r + 5;
    const near = Math.max(0.5, D - 3 * r - 3);
    if (Math.abs(sc.far - far) > 0.03 * sc.far || sc.near !== near) { sc.far = far; sc.near = near; sc.updateProjectionMatrix(); }
  }

  function setCamera(mode) {
    if (!CAMERA_MODES.includes(mode)) return rig.mode;
    const prev = rig.mode;
    rig.mode = mode;
    const orbitLike = mode === 'orbit' || mode === 'free';
    controls.enabled = orbitLike;
    camera.up.set(0, 1, 0);
    if (orbitLike) {
      controls.target.copy(aircraft ? aircraft.group.position : padThree);
      if (prev === 'top') camera.position.copy(controls.target).add(_tmp.set(0.4 * span + 2, 0.8 * span + 3, 2 * span + 4));
      controls.update();
    } else if (prev === 'orbit' || prev === 'free') {
      // blend from the current viewpoint into the rig
      if (aircraft) rig.offset.copy(camera.position).sub(aircraft.group.position);
      rig.init = true;
    }
    if (mode === 'top' || prev === 'top') rig.init = false;
    rig.zoom = 1;
    return rig.mode;
  }

  function setToggles(t = {}) {
    for (const k of Object.keys(t)) if (k in toggles) toggles[k] = !!t[k];
    trailGroup.visible = toggles.trail;
    if (legendEl) legendEl.style.display = toggles.trail ? '' : 'none';
    groundUniforms.uGridOn.value = toggles.grid ? 1 : 0;
    labels.visible = toggles.grid;
    sock.group.visible = toggles.wind;
    if (aircraft) {
      aircraft.setXray(toggles.xray);
      aircraft.setWashVisible(toggles.wash);
      aircraft.setForcesVisible(toggles.forces);
    }
    return { ...toggles };
  }

  // ---- render loop
  const stats = { fps: 0, frameMs: 0, frames: 0 };
  let lastNow = null, raf = 0, disposed = false;
  function render(dtArg) {
    const now = performance.now();
    const dt = dtArg ?? (lastNow == null ? 1 / 60 : clamp((now - lastNow) / 1000, 0, 0.1));
    lastNow = now;
    if (dt > 0) stats.fps += ((1 / Math.max(dt, 1e-3)) - stats.fps) * 0.05;
    updateCamera(dt);
    updateWindsock(dt);
    updateSun();
    sky.position.copy(camera.position);
    // drop line & nadir marker
    if (aircraft && toggles.trail) {
      const P = aircraft.group.position;
      dropPos[0] = P.x; dropPos[1] = P.y; dropPos[2] = P.z;
      dropPos[3] = P.x; dropPos[4] = 0.03; dropPos[5] = P.z;
      dropAttr.needsUpdate = true;
      const showDrop = P.y > aircraft.size.bottom + 0.6;
      dropLine.visible = showDrop;
      nadir.visible = showDrop;
      nadir.position.set(P.x, 0.025, P.z);
      const s = clamp(0.25 * span, 0.3, 3);
      nadir.scale.set(s, 1, s);
    }
    flushTrail();
    const t0 = performance.now();
    renderer.render(scene, camera);
    stats.frameMs += ((performance.now() - t0) - stats.frameMs) * 0.05;
    stats.frames++;
  }
  function loop() {
    if (disposed) return;
    raf = requestAnimationFrame(loop);
    render();
  }

  // ---- sizing
  function resize() {
    const w = Math.max(1, container.clientWidth | 0), h = Math.max(1, container.clientHeight | 0);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, o.maxPixelRatio));
    renderer.setSize(w, h, false);
    renderer.domElement.style.width = '100%';
    renderer.domElement.style.height = '100%';
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  let ro = null;
  if (typeof ResizeObserver !== 'undefined') { ro = new ResizeObserver(() => resize()); ro.observe(container); }
  else window.addEventListener('resize', resize);
  // device-pixel-ratio changes (moving between monitors / zoom)
  let dprMql = null;
  const onDpr = () => { resize(); watchDpr(); };
  function watchDpr() {
    if (!window.matchMedia) return;
    dprMql?.removeEventListener?.('change', onDpr);
    dprMql = window.matchMedia(`(resolution: ${window.devicePixelRatio || 1}dppx)`);
    dprMql.addEventListener?.('change', onDpr, { once: true });
  }
  watchDpr();

  function disposeTree(root) {
    root.traverse((obj) => {
      obj.geometry?.dispose?.();
      const mats = Array.isArray(obj.material) ? obj.material : obj.material ? [obj.material] : [];
      for (const m of mats) { for (const v of Object.values(m)) if (v && v.isTexture) v.dispose(); m.dispose(); }
    });
  }

  function dispose() {
    if (disposed) return;
    disposed = true;
    cancelAnimationFrame(raf);
    ro?.disconnect();
    window.removeEventListener('resize', resize);
    dprMql?.removeEventListener?.('change', onDpr);
    renderer.domElement.removeEventListener('wheel', onWheel);
    controls.dispose();
    if (aircraft) { aircraft.dispose(); aircraft = null; }
    disposeTree(scene);
    renderer.dispose();
    renderer.domElement.remove();
    legendEl?.remove();
  }

  // ---- init
  buildPad(1.8);
  buildLabels();
  resize();
  setToggles(toggles);
  setCamera(rig.mode);
  if (o.autoRender) loop();

  return {
    setModel, update, setCamera, setToggles, resetTrail, resize, render, dispose,
    getToggles: () => ({ ...toggles }),
    renderer, camera, scene, controls, stats,
    get aircraft() { return aircraft; },
    get model() { return model; },
    get cameraMode() { return rig.mode; },
    get trailLength() { return tb.n; },
  };
}
