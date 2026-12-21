// Tests for src/ui/aircraftMesh.js (runs headless: three.js scene-graph maths only, no WebGL).
//
// References / invariants checked:
//   * NACA 4-digit thickness (Abbott & von Doenhoff 1959): y_t(0.3) = t/2 (max), closed TE y_t(1) = 0,
//     section area ∫2y_t dx = 0.6809·t·c² (closed-TE coefficients, exact integral of the polynomial).
//   * Thin-airfoil theory: NACA 2412 α_L0 = −2.08° (Anderson, Fundamentals of Aerodynamics, Ex. 4.6),
//     linear in camber ⇒ NACA 4412 α_L0 = −4.15°, cl0 = 0.456.
//   * Closed, outward-oriented surfaces: divergence theorem V = Σ a·(b×c)/6 > 0 and, for a lofted
//     panel, V = 0.6809·t·h⊥·(c_r² + c_r c_t + c_t²)/3 (Cavalieri: sheared/tapered loft, h⊥ = span
//     component normal to the streamwise section planes). Watertight: every edge used exactly once in
//     each direction.
//   * Hinge kinematics (SPEC §0): p' = pivot + Rot(k, δ)(p − pivot) (math.js rotateAboutPivot);
//     tilt-rotor hinge k = [0,−1,0] takes the axis [0,0,−1] → [1,0,0] at δ = 90°; chained hinges
//     compose parent ∘ child; a child listing its ancestor's servo is not rotated twice; positive
//     flap deflection moves the TE toward +normal; Part/surface flap gain sign respected.
//   * Propeller blade: section pitch θ(r) = atan(P/(2πr)), leading edge leads the rotation sense
//     ω = s·Ω·â; strobed visual rate below the wagon-wheel limit π/B per 60 Hz frame.
//   * Force arrows: thrust arrow at the rendered hub along the tilted axis with |F|·scale length;
//     weight arrow world-down for any attitude, default length 0.45·span.
import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from '../vendor/three.module.min.js';
import {
  buildAircraftMesh, nacaThickness, nacaCamber, camberCl0, camberFromCl0, airfoilContour,
} from '../src/ui/aircraftMesh.js';
import { bodyToThree, threeToBody, nedToThree } from '../src/ui/coords.js';
import {
  DEG, G0, rotateAboutPivot, qFromEuler, qRotate, vSub, vDot, vCross, vNorm, vNormalize, vScale, vAdd,
} from '../src/core/math.js';

const NACA_AREA = 10 * (0.2969 * 2 / 3 - 0.126 / 2 - 0.3516 / 3 + 0.2843 / 4 - 0.1036 / 5); // 0.68088

function closeV(a, b, tol, msg = '') {
  for (let i = 0; i < 3; i++) assert.ok(Math.abs(a[i] - b[i]) <= tol, `${msg} [${i}] ${a[i]} vs ${b[i]} (tol ${tol})`);
}

// ----------------------------------------------------------------------------------- fixture model
const PIV = [0.6, 0.5, -0.05], HUB = [0.6, 0.5, -0.17];
const TW_PIVOT = [-0.45, 0, -0.1];
function fixture() {
  // right wing with an aileron at 74 % chord on η 0.2…0.9
  const rootLE = [0.1, 0.1, -0.08], tipLE = [0.08, 1.1, -0.08];
  const LE = (e) => vAdd(rootLE, vScale(vSub(tipLE, rootLE), e));
  const c = (e) => 0.3 - 0.1 * e;
  const hinge = (e) => vSub(LE(e), [0.74 * c(e), 0, 0]);
  return {
    id: 'fixture', mass: 6, ref: { b: 2.2 },
    rotors: [{ R: 0.2, blades: 2, spin: -1, pitch: 0.24 }, { R: 0.2, blades: 3, spin: 1, pitch: 0.2 }],
    surfaces: [
      { group: 'wing', airfoil: { cl0: 0.35 }, flaps: [{ servo: 0, gain: 1 }] },
      { group: 'wing', airfoil: { cl0: 0.3 }, flaps: [{ servo: 3, gain: -1 }] }, // inverted gain
      { group: 'fin', airfoil: { cl0: 0 }, flaps: [] },
    ],
    geometry: {
      parts: [
        { id: 'fus', type: 'fuselage', center: [0, 0, 0], length: 1.0, width: 0.16, height: 0.18, noseFraction: 0.28 },
        { id: 'wingR', type: 'panel', rootLE, tipLE, rootChord: 0.3, tipChord: 0.2, thickness: 0.12, normal: [0, 0, 1], surface: 0 },
        { id: 'ailR', type: 'flap', parent: 'wingR', hingeRoot: hinge(0.2), hingeTip: hinge(0.9), rootChord: 0.26 * c(0.2), tipChord: 0.26 * c(0.9), normal: [0, 0, 1], servo: 0 },
        { id: 'nac', type: 'nacelle', center: [0.6, 0.5, -0.1], axis: [0, 0, -1], length: 0.12, radius: 0.03, servo: 1, pivot: PIV, hinge: [0, -1, 0] },
        { id: 'propF', type: 'prop', parent: 'nac', rotor: 0, hub: HUB, axis: [0, 0, -1], radius: 0.2, blades: 2, servo: 1, pivot: PIV, hinge: [0, -1, 0] },
        { id: 'propR', type: 'prop', rotor: 1, hub: [-0.8, 0.5, -0.12], axis: [0, 0, -1], radius: 0.2, blades: 3 },
        { id: 'tw', type: 'panel', rootLE: [-0.4, 0.1, -0.1], tipLE: [-0.4, 0.6, -0.1], rootChord: 0.2, tipChord: 0.2, thickness: 0.1, normal: [0, 0, 1], surface: 1, servo: 2, pivot: TW_PIVOT, hinge: [0, 1, 0] },
        { id: 'twFlap', type: 'flap', parent: 'tw', hingeRoot: [-0.54, 0.15, -0.1], hingeTip: [-0.54, 0.55, -0.1], rootChord: 0.06, tipChord: 0.06, normal: [0, 0, 1], servo: 3 },
        { id: 'fin', type: 'panel', rootLE: [-1, 0, -0.05], tipLE: [-1.05, 0, -0.35], rootChord: 0.2, tipChord: 0.12, thickness: 0.09, normal: [0, 1, 0], surface: 2 },
        { id: 'gear', type: 'gear', points: [[0.3, -0.2, 0.2], [0.3, 0.2, 0.2]], attach: [[0.3, -0.05, 0.05], [0.3, 0.05, 0.05]] },
        { id: 'bat', type: 'box', center: [0.1, 0, 0.02], size: [0.2, 0.1, 0.07], label: 'Battery' },
        { id: 'boom', type: 'boom', start: [0.6, 0.5, -0.05], end: [-1, 0.5, -0.05], radius: 0.015 },
      ],
    },
  };
}

const meshesOf = (ac, id) => { const out = []; ac.group.traverse((o) => { if (o.isMesh && o.userData.partId === id) out.push(o); }); return out; };
/** Matrix mapping an object's local three coords to aircraft-group (three-body) coords. */
function toGroup(ac, obj) {
  ac.group.updateMatrixWorld(true);
  return new THREE.Matrix4().multiplyMatrices(ac.group.matrixWorld.clone().invert(), obj.matrixWorld);
}
/** Render-pipeline position (body FRD) of a δ = 0 body point carried by `obj`. */
function renderedBodyPoint(ac, obj, pBody) {
  const v = new THREE.Vector3(...bodyToThree(pBody)).applyMatrix4(toGroup(ac, obj));
  return threeToBody([v.x, v.y, v.z]);
}
function signedVolume(geom, matrix = null) {
  const p = geom.attributes.position, idx = geom.index ? geom.index.array : null;
  const n = idx ? idx.length : p.count;
  const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
  let V = 0;
  for (let i = 0; i < n; i += 3) {
    a.fromBufferAttribute(p, idx ? idx[i] : i); b.fromBufferAttribute(p, idx ? idx[i + 1] : i + 1); c.fromBufferAttribute(p, idx ? idx[i + 2] : i + 2);
    if (matrix) { a.applyMatrix4(matrix); b.applyMatrix4(matrix); c.applyMatrix4(matrix); }
    V += a.dot(new THREE.Vector3().crossVectors(b, c));
  }
  return V / 6;
}
/** Watertight + consistently oriented: after welding coincident vertices every undirected edge of a
 *  non-degenerate triangle appears exactly once in each direction. Returns the number of bad edges. */
function badEdges(geom) {
  const p = geom.attributes.position, idx = geom.index.array;
  const key = (i) => `${Math.round(p.getX(i) * 1e5)},${Math.round(p.getY(i) * 1e5)},${Math.round(p.getZ(i) * 1e5)}`;
  const ids = new Map();
  const weld = (i) => { const k = key(i); if (!ids.has(k)) ids.set(k, ids.size); return ids.get(k); };
  const directed = new Map();
  for (let t = 0; t < idx.length; t += 3) {
    const v = [weld(idx[t]), weld(idx[t + 1]), weld(idx[t + 2])];
    if (v[0] === v[1] || v[1] === v[2] || v[0] === v[2]) continue;
    for (let e = 0; e < 3; e++) { const k = `${v[e]}>${v[(e + 1) % 3]}`; directed.set(k, (directed.get(k) || 0) + 1); }
  }
  let bad = 0;
  for (const [k, cnt] of directed) {
    const [a, b] = k.split('>');
    if (cnt !== 1 || directed.get(`${b}>${a}`) !== 1) bad++;
  }
  return bad;
}
const pose0 = (servo = [0, 0, 0, 0], rotorW = [0, 0], extra = {}) => ({ t: 0, pos: [0, 0, 0], q: [1, 0, 0, 0], servo: Float64Array.from(servo), rotorW: Float64Array.from(rotorW), ...extra });

// --------------------------------------------------------------------------------------- airfoils
test('NACA 4-digit thickness: max t/2 at x = 0.3, closed trailing edge, exact section area', () => {
  const t = 0.12;
  // the published coefficients give y_t(0.3) = 0.50006·t (sum of coefficients rounded to 4 digits)
  assert.ok(Math.abs(nacaThickness(0.3, t) - t / 2) < 2e-4 * t, `y_t(0.3) = ${nacaThickness(0.3, t)}`);
  let xm = 0, ym = 0;
  for (let i = 1; i < 10000; i++) { const x = i / 10000, y = nacaThickness(x, t); if (y > ym) { ym = y; xm = x; } }
  assert.ok(Math.abs(xm - 0.3) < 0.01, `max at ${xm}`);
  assert.ok(Math.abs(nacaThickness(1 - 1e-9, t)) < 1e-6, 'closed TE');
  let A = 0; const N = 20000;
  for (let i = 0; i < N; i++) A += 2 * nacaThickness((i + 0.5) / N, t) / N;
  assert.ok(Math.abs(A / t - NACA_AREA) < 2e-4, `area/t = ${A / t} vs ${NACA_AREA}`);
  // contour: closed loop through LE (0,0) and TE (1, yc(1) = 0), upper above lower
  const { lower, upper } = airfoilContour(t, 0.04, 0.4, 0, 1, 24);
  assert.deepEqual(upper[0], [0, 0]); assert.deepEqual(lower[24], [0, 0]);
  assert.ok(Math.abs(upper[24][0] - 1) < 1e-12 && Math.abs(upper[24][1]) < 1e-6);
  for (let k = 1; k < 24; k++) assert.ok(upper[k][1] > lower[24 - k][1] - 1e-12);
});

test('thin-airfoil camber ↔ cl0: NACA 2412 α_L0 = −2.08°, 4412 cl0 = 0.456; inverse round-trips', () => {
  const aL0 = (m) => -camberCl0(m, 0.4) / (2 * Math.PI) / DEG;
  assert.ok(Math.abs(aL0(0.02) - -2.077) < 0.01, `2412: ${aL0(0.02)}°`);
  assert.ok(Math.abs(aL0(0.04) - -4.154) < 0.02, `4412: ${aL0(0.04)}°`);
  assert.ok(Math.abs(camberCl0(0.04) - 0.4555) < 0.002);
  assert.ok(Math.abs(camberFromCl0(camberCl0(0.03)) - 0.03) < 1e-9);
  assert.equal(camberFromCl0(-0.2), 0);
  assert.equal(camberFromCl0(5), 0.07, 'clamped');
  // camber line: y_c(p) = m, slope 0 at p, y_c(0) = y_c(1) = 0
  const [yc, dy] = nacaCamber(0.4, 0.04, 0.4);
  assert.ok(Math.abs(yc - 0.04) < 1e-15 && Math.abs(dy) < 1e-15);
  assert.ok(Math.abs(nacaCamber(1, 0.04, 0.4)[0]) < 1e-15);
});

// --------------------------------------------------------------------------------------- geometry
test('closed outward-oriented surfaces; panel volume matches the NACA loft integral', () => {
  const ac = buildAircraftMesh(fixture());
  // fin: plain tapered, swept panel, sections in the x–y plane, span component ⊥ sections = 0.30 m
  const fin = meshesOf(ac, 'fin')[0];
  const Vfin = signedVolume(fin.geometry);
  const cr = 0.2, ct = 0.12, t = 0.09, h = 0.3;
  const Vexp = NACA_AREA * t * h * (cr * cr + cr * ct + ct * ct) / 3;
  assert.ok(Vfin > 0, 'outward normals');
  assert.ok(Math.abs(Vfin / Vexp - 1) < 0.015, `fin V ${Vfin} vs ${Vexp}`);
  assert.equal(badEdges(fin.geometry), 0, 'fin watertight & consistently wound');
  // wing with aileron cut-out: panel + flap ≈ analytic (2 mm end gaps, 0.4 % chord hinge gap)
  const wing = meshesOf(ac, 'wingR')[0], ail = meshesOf(ac, 'ailR')[0];
  const Vw = signedVolume(wing.geometry), Va = signedVolume(ail.geometry);
  const Vwexp = NACA_AREA * 0.12 * 1.0 * (0.09 + 0.06 + 0.04) / 3;
  assert.ok(Vw > 0 && Va > 0);
  assert.ok(Math.abs((Vw + Va) / Vwexp - 1) < 0.02, `wing+aileron V ${Vw + Va} vs ${Vwexp}`);
  // aileron alone: aft section area ∫_{0.74}^{1} 2y_t dx (closed form) × ∫ c² dη over η 0.2…0.9
  const F = (x) => 10 * (0.2969 * (2 / 3) * x ** 1.5 - 0.063 * x * x - 0.1172 * x ** 3 + 0.071075 * x ** 4 - 0.02072 * x ** 5);
  const Aaft = F(1) - F(0.74);
  const c2 = (e) => ((0.3 - 0.1 * e) ** 3) / (-0.3); // ∫ c² dη antiderivative, c = 0.3 − 0.1η
  const Vaexp = Aaft * 0.12 * (c2(0.9) - c2(0.2));
  assert.ok(Math.abs(Va / Vaexp - 1) < 0.06, `aileron V ${Va} vs ${Vaexp}`);
  assert.equal(badEdges(wing.geometry), 0, 'cut wing watertight');
  assert.equal(badEdges(ail.geometry), 0, 'aileron watertight');
  // fuselage: closed, outward, volume between 45 % and 100 % of the bounding box, extent = length
  const fus = meshesOf(ac, 'fus')[0];
  const Vf = signedVolume(fus.geometry);
  assert.ok(Vf > 0.45 * 0.16 * 0.18 * 1.0 && Vf < 0.16 * 0.18 * 1.0, `fuselage V ${Vf}`);
  assert.equal(badEdges(fus.geometry), 0, 'fuselage watertight');
  fus.geometry.computeBoundingBox();
  const bb = fus.geometry.boundingBox; // three-body: body x = −Z
  assert.ok(Math.abs(-bb.min.z - 0.5) < 1e-6 && Math.abs(-bb.max.z + 0.5) < 0.01, 'nose at +L/2, tail at −L/2');
  // nacelle (lathe) closed & outward after its placement transform
  const nac = meshesOf(ac, 'nac')[0];
  assert.ok(signedVolume(nac.geometry) > 0);
});

test('size: span from model.ref.b, bottom = lowest gear contact point', () => {
  const ac = buildAircraftMesh(fixture());
  assert.equal(ac.size.span, 2.2);
  assert.ok(Math.abs(ac.size.bottom - 0.2) < 1e-3, `bottom ${ac.size.bottom}`);
  assert.ok(ac.size.radius > 1 && ac.size.radius < 2);
});

// --------------------------------------------------------------------------------- hinge kinematics
function propPoseBody(ac, k) {
  const m = toGroup(ac, ac.props[k].frame);
  const p = new THREE.Vector3().setFromMatrixPosition(m);
  const a = new THREE.Vector3(0, 1, 0).transformDirection(m);
  return { hub: threeToBody([p.x, p.y, p.z]), axis: threeToBody([a.x, a.y, a.z]) };
}

test('tilt-rotor: δ = 90° turns axis [0,0,−1] → [1,0,0]; hub follows rotateAboutPivot; not applied twice', () => {
  const ac = buildAircraftMesh(fixture());
  for (const d of [0, 0.4, Math.PI / 2, 1.7]) {
    ac.update(pose0([0, d, 0, 0]));
    const { hub, axis } = propPoseBody(ac, 0);
    closeV(hub, rotateAboutPivot(HUB, PIV, [0, -1, 0], d), 1e-9, `hub δ=${d}`);
    closeV(axis, [Math.sin(d), 0, -Math.cos(d)], 1e-9, `axis δ=${d}`);
    // nacelle mesh rides along: its rear-dome apex (centre − axis·L/2) is rotated the same way
    const nac = meshesOf(ac, 'nac')[0];
    const apex0 = [0.6, 0.5, -0.1 + 0.06];
    const apex = new THREE.Vector3(0, -0.06, 0).applyMatrix4(toGroup(ac, nac));
    closeV(threeToBody([apex.x, apex.y, apex.z]), rotateAboutPivot(apex0, PIV, [0, -1, 0], d), 1e-9, `nacelle δ=${d}`);
  }
  // the fixed rear prop never moves
  ac.update(pose0([0, 1, 0, 0]));
  const r = propPoseBody(ac, 1);
  closeV(r.hub, [-0.8, 0.5, -0.12], 1e-12); closeV(r.axis, [0, 0, -1], 1e-12);
});

test('flap: hinge along the hinge line, positive δ moves the TE toward +normal (SPEC §0), rigid rotation', () => {
  const model = fixture();
  const ac = buildAircraftMesh(model);
  const f = model.geometry.parts.find((p) => p.id === 'ailR');
  const j = ac.joints.get('ailR');
  const hingeDir = vNormalize(vSub(f.hingeTip, f.hingeRoot));
  // hinge sits on the camber line (y_c·c differs root→tip on a tapered cambered wing): ≤ 0.5° off
  assert.ok(Math.abs(vDot(j.axisBody, hingeDir)) > Math.cos(0.5 * DEG), 'axis ∥ hinge line');
  const tAft = [-1, 0, 0], n = [0, 0, 1];
  assert.ok(vDot(vCross(j.axisBody, tAft), n) > 0.99, 'k × t̂ = n̂');
  // TE point of the flap (mid-span): hinge midpoint + flap chord aft
  const mid = vScale(vAdd(f.hingeRoot, f.hingeTip), 0.5);
  const cf = (f.rootChord + f.tipChord) / 2;
  const te0 = vAdd(mid, [-cf, 0, 0]);
  const mesh = meshesOf(ac, 'ailR')[0];
  for (const d of [0.3, -0.25]) {
    ac.update(pose0([d, 0, 0, 0]));
    const te = renderedBodyPoint(ac, mesh, te0);
    closeV(te, rotateAboutPivot(te0, j.pivotBody, j.axisBody, d), 1e-9, `rigid rotation δ=${d}`);
    const dz = vDot(vSub(te, te0), n);
    assert.ok(Math.sign(dz) === Math.sign(d), `TE moves toward ${d > 0 ? '+' : '−'}normal`);
    assert.ok(Math.abs(dz - cf * Math.sin(d)) < 0.03 * cf, `TE drop ${dz} ≈ c_f sin δ = ${cf * Math.sin(d)}`);
    // the parent panel does not move
    const wing = meshesOf(ac, 'wingR')[0];
    closeV(renderedBodyPoint(ac, wing, [0.1, 0.1, -0.08]), [0.1, 0.1, -0.08], 1e-12);
  }
});

test('chained hinges: flap on a tilt-wing composes Rot_wing ∘ Rot_flap; surface flap gain −1 honoured', () => {
  const ac = buildAircraftMesh(fixture());
  const jf = ac.joints.get('twFlap');
  assert.equal(jf.gain, -1, 'gain from model.surfaces[1].flaps');
  const dW = 0.8, dF = 0.25;
  ac.update(pose0([0, 0, dW, dF]));
  const mesh = meshesOf(ac, 'twFlap')[0];
  const p0 = [-0.6, 0.35, -0.1]; // flap TE mid-span (δ = 0)
  const p1 = rotateAboutPivot(p0, jf.pivotBody, jf.axisBody, -dF);
  const p2 = rotateAboutPivot(p1, TW_PIVOT, [0, 1, 0], dW);
  closeV(renderedBodyPoint(ac, mesh, p0), p2, 1e-9, 'composition');
  // tilt-wing LE rotates nose-up about +y (SPEC tilt-wing hinge)
  const twMesh = meshesOf(ac, 'tw')[0];
  const le = renderedBodyPoint(ac, twMesh, [-0.4, 0.35, -0.1]);
  closeV(le, rotateAboutPivot([-0.4, 0.35, -0.1], TW_PIVOT, [0, 1, 0], dW), 1e-9);
  assert.ok(le[2] < -0.1, 'leading edge moved up (−z)');
});

// ------------------------------------------------------------------------------------------- props
test('blade geometry: section pitch atan(P/2πr) and leading edge leads the spin sense', () => {
  const model = fixture();
  const ac = buildAircraftMesh(model);
  for (const k of [0, 1]) {
    const pr = ac.props[k];
    const P = model.rotors[k].pitch, s = model.rotors[k].spin;
    const geom = pr.blades.children[0].geometry;
    const pos = geom.attributes.position;
    const K = 10, NR = 14; // ring layout of bladeGeometry
    let checked = 0;
    for (let i = 2; i <= NR - 2; i++) {
      const le = new THREE.Vector3().fromBufferAttribute(pos, i * K); // a = 0 → LE
      const te = new THREE.Vector3().fromBufferAttribute(pos, i * K + K / 2); // a = π → TE
      const r = le.x;
      const ch = new THREE.Vector3().subVectors(le, te);
      const theta = Math.atan2(ch.y, Math.hypot(ch.z, 0));
      assert.ok(Math.abs(theta - Math.atan(P / (2 * Math.PI * r))) < 1e-4, `θ(r=${r.toFixed(3)})`);
      // blade at +X moving with ω = s·Ŷ has velocity ∝ s·(Ŷ × X̂) = −s·Ẑ; LE must lead
      assert.ok(ch.z * -s > 0, `LE leads (spin ${s})`);
      assert.ok(ch.y > 0, 'LE raised toward the thrust side (+axis)');
      checked++;
    }
    assert.ok(checked >= 10);
    assert.equal(pr.blades.children.length, model.rotors[k].blades);
  }
});

test('prop visuals: strobe-limited spin step < π/B per 60 Hz frame with sign = spin; disc opacity ∝ Ω', () => {
  const model = fixture();
  const ac = buildAircraftMesh(model);
  const dt = 1 / 60;
  let prevOpacity = -1;
  for (const W of [0, 50, 200, 500, 900, 2000, 6000]) {
    ac.update(pose0([0, 0, 0, 0], [W, W]), { dt: 0 });
    const before = ac.props.map((p) => p.blades.rotation.y);
    ac.update(pose0([0, 0, 0, 0], [W, W]), { dt });
    ac.props.forEach((pr, k) => {
      let step = pr.blades.rotation.y - before[k];
      step -= 2 * Math.PI * Math.round(step / (2 * Math.PI));
      assert.ok(Math.abs(step) < Math.PI / pr.B, `Ω=${W}: step ${step} < π/${pr.B}`);
      if (W > 0) assert.equal(Math.sign(step), model.rotors[k].spin, 'right-hand about the thrust axis');
      else assert.equal(step, 0);
    });
    const op = ac.props[0].discMat.opacity;
    assert.ok(op >= prevOpacity, 'opacity non-decreasing in Ω');
    assert.ok(op <= 0.48 + 1e-12);
    if (W === 0) { assert.equal(op, 0); assert.equal(ac.props[0].disc.visible, false); }
    prevOpacity = op;
  }
  // frozen sim time (paused) → props do not spin even if wall time passes
  ac.update(pose0([0, 0, 0, 0], [800, 800], { t: 5 }));
  const r0 = ac.props[0].blades.rotation.y;
  ac.update(pose0([0, 0, 0, 0], [800, 800], { t: 5 }));
  assert.equal(ac.props[0].blades.rotation.y, r0);
});

// Regression: the strobe cap used to be fixed for 60 fps (Ω_c = 0.3·(2π/B)·60), so at a steady 30 fps the
// per-frame step was 1.2π/B (> π/B: blades appear to turn backwards) and at 10 fps the step aliased to the
// opposite sign. The cap now follows the smoothed frame interval and the step is clamped to 0.9π/B.
test('prop strobe holds at any frame rate: |step| < π/B with the spin sign at 144/30/20/10 fps and on a long frame', () => {
  const model = fixture();
  const st = (t, W) => pose0([0, 0, 0, 0], [W, W], { t });
  for (const fps of [144, 30, 20, 10]) {
    const ac = buildAircraftMesh(model);
    const dt = 1 / fps;
    let t = 0;
    ac.update(st(t, 0), { dt: 0 });
    for (let k = 0; k < 120; k++) { // spin-up through the whole tanh range while the frame-rate estimate settles
      const W = Math.min(900, 10 * k);
      const before = ac.props.map((p) => p.blades.rotation.y);
      ac.update(st((t += dt), W), { dt });
      ac.props.forEach((pr, i) => {
        let step = pr.blades.rotation.y - before[i];
        step -= 2 * Math.PI * Math.round(step / (2 * Math.PI));
        assert.ok(Math.abs(step) < Math.PI / pr.B, `${fps} fps, Ω=${W}: |step| ${Math.abs(step).toFixed(3)} < π/${pr.B}`);
        if (W > 0) assert.equal(Math.sign(step), model.rotors[i].spin, `${fps} fps, Ω=${W}: apparent spin sense kept`);
      });
    }
    // steady state: step ≈ 0.6π/B (the 60 fps design value), independent of the frame rate
    const before = ac.props.map((p) => p.blades.rotation.y);
    ac.update(st((t += dt), 900), { dt });
    ac.props.forEach((pr, i) => {
      let step = Math.abs(pr.blades.rotation.y - before[i]);
      step = Math.min(step, 2 * Math.PI - step);
      assert.ok(Math.abs(step - 0.6 * Math.PI / pr.B) < 0.03 * Math.PI / pr.B, `${fps} fps steady step ${step} ≈ 0.6π/B`);
    });
  }
  // a single 100 ms hitch after steady 60 fps must not reverse the apparent rotation
  const ac = buildAircraftMesh(model);
  let t = 0;
  for (let k = 0; k < 60; k++) ac.update(st((t += 1 / 60), 900), { dt: 1 / 60 });
  const before = ac.props.map((p) => p.blades.rotation.y);
  ac.update(st((t += 0.1), 900), { dt: 0.1 });
  ac.props.forEach((pr, i) => {
    let step = pr.blades.rotation.y - before[i];
    step -= 2 * Math.PI * Math.round(step / (2 * Math.PI));
    assert.ok(Math.abs(step) <= 0.9 * Math.PI / pr.B + 1e-12 && Math.sign(step) === model.rotors[i].spin, `hitch step ${step}`);
  });
});

// ------------------------------------------------------------------------------------- rotor wash
/** Glauert/momentum induced velocity by bisection (independent of the renderer's fixed-point loop). */
function glauertVi(T, rho, R, Vax, Vip) {
  const k = T / (2 * rho * Math.PI * R * R);
  let lo = 0, hi = 100;
  for (let i = 0; i < 200; i++) { const m = 0.5 * (lo + hi); if (m - k / Math.hypot(Vip, Vax + m) > 0) hi = m; else lo = m; }
  return 0.5 * (lo + hi);
}
/** Wake streamtube axis (unit, body FRD) of prop k. */
function wakeDirBody(ac, k) {
  const d = new THREE.Vector3(0, -1, 0).transformDirection(toGroup(ac, ac.props[k].wake));
  return threeToBody([d.x, d.y, d.z]);
}

test('rotor wash: ŵ = normalize(−V_air − v_i â) with Glauert v_i (hover, edgewise, axial), any attitude', () => {
  const model = fixture();
  const ac = buildAircraftMesh(model);
  const T = 15, rho = 1.225, R = 0.2;
  const run = (servo, airVelBody, q = [1, 0, 0, 0], rotors = [{ T }, { T }]) => ac.update(
    { t: 0, pos: [3, 4, -20], q, servo: Float64Array.from(servo), rotorW: Float64Array.from([600, 600]) },
    { showWash: true, wash: { airVelBody, rho, rotors } });
  // hover: actuator-disk v_h = √(T / 2ρA), wake straight down the (untilted) axis
  run([0, 0, 0, 0], [0, 0, 0]);
  const vh = Math.sqrt(T / (2 * rho * Math.PI * R * R));
  assert.ok(Math.abs(ac.props[1].vi / vh - 1) < 1e-9, `hover v_i ${ac.props[1].vi} vs ${vh}`);
  closeV(wakeDirBody(ac, 1), [0, 0, 1], 1e-9, 'hover wake along −â');
  assert.equal(ac.props[1].wake.visible, true);
  // edgewise forward flight of the fixed lift rotor (â = −z): V_ax = 0, V_ip = 18 m/s
  for (const q of [[1, 0, 0, 0], qFromEuler(0.3, -0.2, 2.0)]) {
    run([0, 0, 0, 0], [18, 0, 0], q);
    const vi = glauertVi(T, rho, R, 0, 18);
    assert.ok(Math.abs(ac.props[1].vi / vi - 1) < 2e-3, `edgewise v_i ${ac.props[1].vi} vs Glauert ${vi}`);
    closeV(wakeDirBody(ac, 1), vNormalize([-18, 0, ac.props[1].vi]), 1e-9, 'edgewise wake swept aft (body frame, attitude-independent)');
  }
  // tilt rotor at δ = 90° (â = +x) in 18 m/s axial inflow: momentum theory v_i = −V/2 + √(V²/4 + v_h²)
  run([0, Math.PI / 2, 0, 0], [18, 0, 0]);
  const viAx = -9 + Math.sqrt(81 + vh * vh);
  assert.ok(Math.abs(ac.props[0].vi / viAx - 1) < 2e-3, `axial v_i ${ac.props[0].vi} vs ${viAx}`);
  closeV(wakeDirBody(ac, 0), [-1, 0, 0], 1e-9, 'axial wake straight aft');
  // an induced velocity supplied by the physics (rotorAero vi) is used verbatim
  run([0, 0, 0, 0], [5, 0, -1], [1, 0, 0, 0], [{ T }, { T, vi: 4.2 }]);
  assert.equal(ac.props[1].vi, 4.2);
  closeV(wakeDirBody(ac, 1), vNormalize([-5, 0, 1 + 4.2]), 1e-9, 'wake from supplied v_i');
  // zero thrust → no streamtube
  run([0, 0, 0, 0], [18, 0, 0], [1, 0, 0, 0], [{ T: 0 }, { T: 0 }]);
  assert.equal(ac.props[1].wake.visible, false);
});

// ------------------------------------------------------------------------------------ force arrows
test('force arrows: thrust along the tilted axis at the hub, weight world-down, common length scale', () => {
  const model = fixture();
  const ac = buildAircraftMesh(model);
  const scene = new THREE.Scene();
  scene.add(ac.group);
  const q = qFromEuler(20 * DEG, -15 * DEG, 130 * DEG);
  const d = Math.PI / 2;
  ac.update({ t: 1, pos: [10, -5, -30], q, servo: Float64Array.from([0, d, 0, 0]), rotorW: Float64Array.from([600, 600]) },
    { showForces: true, forces: { rotors: [{ T: 20 }, { T: 12 }], aero: { F: [0, 0, -40] } } });
  const fg = ac.group.getObjectByName('forces');
  assert.equal(fg.visible, true);
  const arrows = fg.children.filter((o) => o.type === 'ArrowHelper');
  const W = model.mass * G0, scale = 0.45 * 2.2 / W;
  const len = (a) => a.cone.position.y; // ArrowHelper: tip at local y = length
  const dirGroup = (a) => new THREE.Vector3(0, 1, 0).applyQuaternion(a.quaternion);
  // rotor 0 (tilted to forward)
  const a0 = arrows[0];
  assert.ok(Math.abs(len(a0) - 20 * scale) < 1e-9, 'thrust length');
  closeV(threeToBody(dirGroup(a0).toArray()), [1, 0, 0], 1e-9, 'thrust along tilted axis');
  closeV(threeToBody(a0.position.toArray()), rotateAboutPivot(HUB, PIV, [0, -1, 0], d), 1e-9, 'at hub');
  // rotor 1 fixed lift rotor
  closeV(threeToBody(dirGroup(arrows[1]).toArray()), [0, 0, -1], 1e-9);
  assert.ok(Math.abs(len(arrows[1]) - 12 * scale) < 1e-9);
  // aero resultant then weight
  const aero = arrows[2], weight = arrows[3];
  assert.ok(Math.abs(len(aero) - 40 * scale) < 1e-9);
  assert.ok(Math.abs(len(weight) - 0.45 * 2.2) < 1e-9, 'weight arrow = 0.45 span');
  ac.group.updateMatrixWorld(true);
  const wq = new THREE.Quaternion(); weight.getWorldQuaternion(wq);
  closeV(new THREE.Vector3(0, 1, 0).applyQuaternion(wq).toArray(), [0, -1, 0], 1e-9, 'weight world-down');
  // pose: body point → world equals NED kinematics mapped to three
  const r = propPoseBody(ac, 1);
  const pw = new THREE.Vector3().setFromMatrixPosition(ac.props[1].frame.matrixWorld);
  closeV(pw.toArray(), nedToThree(vAdd([10, -5, -30], qRotate(q, r.hub))), 1e-9, 'world position of rear hub');
  // hide
  ac.update(pose0(), { showForces: false });
  assert.equal(fg.visible, false);
});

// ------------------------------------------------------------------------------------- misc / robust
test('x-ray toggles transparency and reveals component boxes', () => {
  const ac = buildAircraftMesh(fixture());
  const box = ac.boxes[0];
  assert.equal(box.visible, false);
  ac.setXray(true);
  assert.equal(box.visible, true);
  const fusMat = meshesOf(ac, 'fus')[0].material;
  assert.equal(fusMat.transparent, true);
  assert.ok(fusMat.opacity < 0.5);
  ac.setXray(false);
  assert.equal(box.visible, false);
  assert.equal(fusMat.opacity, 1);
});

test('robustness: malformed / unknown parts, empty model, dispose', () => {
  const bad = { geometry: { parts: [
    { id: 'a', type: 'panel' }, { id: 'b', type: 'flap', hingeRoot: [0, 0, 0] }, { id: 'c', type: 'wat' },
    { id: 'd', type: 'prop' }, { id: 'e', type: 'boom', start: [0, 0, 0] }, { id: 'f', type: 'gear' },
    { id: 'g', type: 'fuselage', length: 0 }, { id: 'h', type: 'box', parent: 'h' }, // self-parent cycle
    { id: 'i', type: 'nacelle', servo: 4 }, // servo without pivot/hinge, no rotors
  ] } };
  const ac = buildAircraftMesh(bad);
  assert.doesNotThrow(() => ac.update(pose0([0, 0, 0, 0, 0.5], [100])));
  assert.doesNotThrow(() => ac.update({ pos: [0, 0, 0], q: [1, 0, 0, 0] }, { showForces: true, forces: {} }));
  const empty = buildAircraftMesh({});
  let meshes = 0; empty.group.traverse((o) => { if (o.isMesh) meshes++; });
  assert.ok(meshes >= 1, 'placeholder mesh');
  assert.doesNotThrow(() => buildAircraftMesh(null));
  const parent = new THREE.Group();
  parent.add(ac.group);
  ac.dispose();
  assert.equal(ac.group.parent, null);
});
