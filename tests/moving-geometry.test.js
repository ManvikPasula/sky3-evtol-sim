// Moving geometry of tilt assemblies (physics audit F05, F06, F07):
//   F05  drag bodies attached to their tilt assembly: pose (same hinge/pivot convention as the rotor), local drag law
//        rotated back (frame covariance), dissipation, moment arm and pivot moment, plant ↔ analysis consistency
//   F06  hinge-induced flow δ̇ k × (r − pivot): finite-difference pose derivative, zero-rate limit, equivalence with a
//        rigid rotation about the pivot (combined body rotation + tilt), reversing rate
//   F07  pose-dependent mass properties: plant vs reference implementation, component CG, symmetry, fixed-geometry
//        limit, force-free linear / angular momentum conservation with moving assemblies, CG vs airframe motion, gear,
//        finite-difference ċ / c̈ / İ / ḣ_rel, kinetic energy about the CG vs servo work (F07 ↔ F22 hinge torques)
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { createPhysics } from '../src/physics/model.js';
import { rotorAxisAndHub } from '../src/physics/rotor.js';
import { bodyPose, bodyDragForces, surfaceForces, stripPose } from '../src/physics/aero.js';
import { poseMassProperties, hingeRotation } from '../src/vehicle/massprops.js';
import { makeTrimContext, evaluateTrim, fwTrim, vtolCandidates } from '../src/analysis/trim.js';
import { conversionCruiseStudy, nacelleOrientedModel } from '../src/analysis/performance.js';
import { qRotate, qFromEuler, m3MulV, DEG } from '../src/core/math.js';
import { Simulator } from '../src/sim/simulator.js';

const models = new Map();
const M = (id) => { if (!models.has(id)) models.set(id, buildVehicle(getPreset(id))); return models.get(id); };
const TILTING = ['tilt-2p2', 'osprey', 'tilt-tri', 'tilt-quad', 'tiltwing-tandem'];

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scl = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const mv = (R, v) => [0, 1, 2].map((i) => R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2]);
const mtv = (R, v) => [0, 1, 2].map((i) => R[0][i] * v[0] + R[1][i] * v[1] + R[2][i] * v[2]);
const near = (a, b, tol, msg) => { for (let i = 0; i < a.length; i++) assert.ok(Math.abs(a[i] - b[i]) <= tol, `${msg}: [${i}] ${a[i]} vs ${b[i]} (tol ${tol})`); };
const rows = (R) => [[R[0], R[1], R[2]], [R[3], R[4], R[5]], [R[6], R[7], R[8]]];
function rng(seed) { let s = seed >>> 0; return () => { s = (1664525 * s + 1013904223) >>> 0; return s / 4294967296; }; }
const servoAt = (model, j, d) => { const s = new Float64Array(model.servos.length); s[j] = d; return s; };
const VACUUM = { rho: 0, tempC: 15, windNED: [0, 0, 0], battery: null };

// ------------------------------------------------------------------------------------------------ F05

test('F05 nacelle drag body follows its rotor: same hinge/pivot convention at 0°, 45°, 90° and reverse tilt', () => {
  const m = M('tilt-2p2');
  const ri = m.rotors.findIndex((r) => r.tiltServo >= 0);
  const r = m.rotors[ri], j = r.tiltServo;
  const b = m.bodies.find((x) => x.name === `nacelle ${r.name}`);
  assert.ok(b && b.tiltServo === j && b.rotor === ri && b.hinge && b.pivot, 'nacelle attached to its tilt assembly');
  near(b.pivot, r.pivot, 1e-12, 'nacelle pivot = rotor pivot');
  near(b.hinge, r.hinge, 1e-12, 'nacelle hinge = rotor hinge');
  const z = new Float64Array(m.servos.length);
  const { axis: a0, hub: h0 } = rotorAxisAndHub(r, z);
  // local axial direction of the nacelle in the δ = 0 pose = the smallest-CdA axis, parallel to the rotor axis
  const kAx = b.CdA.indexOf(Math.min(...b.CdA));
  assert.ok(Math.abs(Math.abs(a0[kAx]) - 1) < 1e-9, 'nacelle axial axis ∥ rotor axis at δ = 0');
  const rho = 1.2, V = 15, q = 0.5 * rho * V * V;
  const cdaX = [];
  for (const d of [0, 45 * DEG, 90 * DEG, m.servos[j].min]) {
    const sv = servoAt(m, j, d);
    const ps = bodyPose(b, sv);
    const Rh = hingeRotation(b.hinge, d);
    near(ps.pos, add(b.pivot, mv(Rh, sub(b.pos, b.pivot))), 1e-12, `pose position at ${(d / DEG).toFixed(0)}°`);
    const { axis, hub } = rotorAxisAndHub(r, sv);
    near(sub(hub, r.pivot), mv(Rh, sub(h0, r.pivot)), 1e-12, 'rotor hub turned by the same rotation');
    near(axis, mv(Rh, a0), 1e-12, 'rotor axis turned by the same rotation');
    const Rb = ps.R ? rows(ps.R) : [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const eAx = [Rb[0][kAx], Rb[1][kAx], Rb[2][kAx]];
    assert.ok(Math.abs(Math.abs(dot(eAx, axis)) - 1) < 1e-12, 'nacelle axial axis stays ∥ rotor axis');
    // flow along the rotor axis sees the axial drag area only; flow along the hinge the cross area
    const fa = bodyDragForces([b], { rho, vBody: scl(axis, V), omega: [0, 0, 0], windBody: [0, 0, 0], servoPos: sv });
    near(fa.F, scl(axis, -q * b.CdA[kAx]), 1e-12, 'axial flow');
    const kh = b.hinge.findIndex((x) => Math.abs(x) > 0.5);
    const fh = bodyDragForces([b], { rho, vBody: scl(b.hinge, V), omega: [0, 0, 0], windBody: [0, 0, 0], servoPos: sv });
    near(fh.F, scl(b.hinge, -q * b.CdA[kh]), 1e-12, 'flow along the hinge');
    // forward flight: drag area along body x = Σ_k R_xk² CdA_k, plus the cross force of the rotated tensor
    const fx = bodyDragForces([b], { rho, vBody: [V, 0, 0], omega: [0, 0, 0], windBody: [0, 0, 0], servoPos: sv });
    const Cxx = [0, 1, 2].reduce((s, k) => s + Rb[0][k] * Rb[0][k] * b.CdA[k], 0), Czx = [0, 1, 2].reduce((s, k) => s + Rb[2][k] * Rb[0][k] * b.CdA[k], 0);
    near(fx.F, [-q * Cxx, 0, -q * Czx], 1e-12, 'forward flow');
    near(fx.M, cross(ps.pos, fx.F), 1e-12, 'moment = r(δ) × F');
    cdaX.push(Cxx);
  }
  // hover pose (axis vertical) shows the cross area to forward flow, airplane mode the axial area, 45° in between
  assert.ok(Math.abs(cdaX[0] - b.CdA[0]) < 1e-12 && Math.abs(cdaX[2] - b.CdA[kAx]) < 1e-12, `CdA_x hover ${cdaX[0]}, cruise ${cdaX[2]}`);
  assert.ok(cdaX[1] < cdaX[0] && cdaX[1] > cdaX[2], '45°: between');
  assert.ok(cdaX[0] > 2 * cdaX[2], 'a nacelle across the flow costs more than twice the aligned drag');
});

test('F05 attached drag law: frame covariance, non-positive work, moment arm and pivot moment (random states)', () => {
  const m = M('tilt-2p2');
  const nS = m.servos.length;
  const nac = m.bodies.find((x) => x.tiltServo >= 0);
  const j = nac.tiltServo;
  // a second, anisotropic body with a Munk moment attached to the same assembly (exercises the local-axis moment)
  const pod = { name: 'pod', pos: add(nac.pivot, [0.12, 0.03, -0.05]), CdA: [0.0011, 0.0042, 0.0063], munk: { pitch: 0.0021, yaw: 0.0033 }, tiltServo: j, pivot: nac.pivot, hinge: nac.hinge };
  const rnd = rng(7);
  const R3 = (s) => [s * (2 * rnd() - 1), s * (2 * rnd() - 1), s * (2 * rnd() - 1)];
  for (const b of [nac, pod]) {
    const ref = { ...b, pos: [0, 0, 0], tiltServo: -1 };   // the same body, fixed, at the origin (local axes = body axes)
    for (let n = 0; n < 200; n++) {
      const d = m.servos[j].min + rnd() * (m.servos[j].max - m.servos[j].min);
      const sv = servoAt(m, j, d), rate = new Float64Array(nS);
      rate[j] = 3 * (2 * rnd() - 1);
      const v = R3(20), w = R3(2), rho = 1.225;
      const hingeM = new Float64Array(3 * nS);
      const out = bodyDragForces([b], { rho, vBody: v, omega: w, windBody: [0, 0, 0], servoPos: sv, servoRate: rate, hingeM });
      const ps = bodyPose(b, sv), R = ps.R ? rows(ps.R) : hingeRotation(b.hinge, 0);
      // local air velocity at the body: v + ω × r(δ) + δ̇ k × (r(δ) − p)
      const Vrel = add(add(v, cross(w, ps.pos)), scl(cross(b.hinge, sub(ps.pos, b.pivot)), rate[j]));
      const loc = bodyDragForces([ref], { rho, vBody: mtv(R, Vrel), omega: [0, 0, 0], windBody: [0, 0, 0] });
      const F = mv(R, loc.F), Mf = mv(R, loc.M);   // ref at the origin: loc.M is the free (Munk) moment in local axes
      const tol = 1e-12 * Math.max(1, norm(F));
      near(out.F, F, tol, `${b.name}: F = R F_local(Rᵀ V)`);
      near(out.M, add(cross(ps.pos, F), Mf), tol, `${b.name}: M = r × F + R M_munk`);
      near(Array.from(hingeM.subarray(3 * j, 3 * j + 3)), add(cross(sub(ps.pos, b.pivot), F), Mf), tol, `${b.name}: moment about the pivot`);
      assert.ok(dot(out.F, Vrel) <= 1e-12, `${b.name}: drag does no positive work (F·V ${dot(out.F, Vrel)})`);
    }
  }
});

test('F05 builder parasite area uses the cruise pose; the analysis-side nacelle correction is retired (no double count)', () => {
  for (const id of TILTING) {
    const m = M(id);
    const cruise = m.servos.map((s) => (s.kind === 'tilt' ? s.cruiseAngle ?? 0 : 0));
    let cdaAtt = 0, nAtt = 0;
    for (const b of m.bodies) {
      if (!(b.tiltServo >= 0)) continue;
      nAtt++;
      const ps = bodyPose(b, cruise), R = ps.R ? rows(ps.R) : [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
      cdaAtt += [0, 1, 2].reduce((s, k) => s + R[0][k] * R[0][k] * b.CdA[k], 0);
    }
    assert.ok(nAtt > 0, `${id}: attached bodies`);
    // the same parasite sum with the attached bodies taken as fixed in their cruise-pose orientation
    const frozen = { ...m, bodies: m.bodies.filter((b) => !(b.tiltServo >= 0)) };
    const other = frozen.bodies.reduce((s, b) => s + b.CdA[0], 0);
    assert.ok(m.derived.CdA0 > other + cdaAtt - 1e-12, `${id}: CdA0 includes the attached bodies at the cruise pose`);
    assert.equal(nacelleOrientedModel(m, cruise), null, `${id}: no analysis-side nacelle correction`);
  }
});

test('F05 analysis ↔ time domain: trims and flight share the attached nacelle drag (Osprey, airplane mode + conversion)', () => {
  const m = M('osprey');
  const ctx = makeTrimContext(m, {});
  const { physics: ph, env } = ctx;
  const cs = conversionCruiseStudy(m, {}, { speeds: [17], ctx, breakdown: false, scan: false });
  assert.equal(cs.nacelleCorrection, 'plant');
  const row = cs.design;
  if (row.savingW > 0.5) assert.ok(row.convNacelleW === row.convW && row.savingNacelleW === row.savingW, 'corrected = plant values');
  let conv = null;
  for (const c of vtolCandidates(ctx, 17)) if (c.feasible && (!conv || c.Pbus < conv.Pbus)) conv = c;
  const fw = fwTrim(ctx, 17);
  assert.ok(fw.feasible && conv, 'both trims exist');
  const tj = m.servos.findIndex((s) => s.kind === 'tilt');
  assert.ok(Math.abs(conv.servo[tj] - m.servos[tj].cruiseAngle) > 5 * DEG, `conversion trim tilted (${(conv.servo[tj] / DEG).toFixed(1)}°)`);
  for (const tr of [fw, conv]) {
    const { state, ev } = evaluateTrim(ctx, tr);
    // plant power at the trim state = the trim's power; frozen inputs hold the trimmed point (one model for both)
    assert.ok(Math.abs(ev.Pbus - tr.Pbus) < 1e-9 * tr.Pbus, 'trim power = plant power');
    const cmd = { rotorOmegaCmd: Float64Array.from(state.rotorW), servoCmd: Float64Array.from(state.servo) };
    let s = state;
    for (let k = 0; k < 150; k++) s = ph.step(s, cmd, env, 0.002);
    const dv = norm(sub(s.vel, state.vel));
    assert.ok(dv < 0.05, `frozen-input drift ${dv.toFixed(4)} m/s in 0.3 s at tilt ${(tr.servo[tj] / DEG).toFixed(1)}°`);
  }
  // the tilted nacelles of the conversion trim cost more drag than aligned ones (no wash, same airspeed)
  const nacs = m.bodies.filter((b) => b.tiltServo >= 0);
  const vb = [17, 0, 0], c0 = { rho: env.rho, vBody: vb, omega: [0, 0, 0], windBody: [0, 0, 0] };
  const att = bodyDragForces(nacs, { ...c0, servoPos: conv.servo });
  const aligned = bodyDragForces(nacs, { ...c0, servoPos: fw.servo });
  assert.ok(-att.F[0] > -aligned.F[0] * 1.2, `tilted nacelles: drag ${(-att.F[0]).toFixed(3)} N vs aligned ${(-aligned.F[0]).toFixed(3)} N`);
});

// ------------------------------------------------------------------------------------------------ F06

test('F06 hinge velocity = finite-difference pose derivative (rotor hubs, tilt-wing strips, attached bodies)', () => {
  const h = 1e-6;
  for (const id of TILTING) {
    const m = M(id);
    for (const [j, s] of m.servos.entries()) {
      if (s.kind !== 'tilt') continue;
      for (const d of [0, 0.4, 1.2]) {
        const sp = servoAt(m, j, d + h), sm = servoAt(m, j, d - h), s0 = servoAt(m, j, d);
        for (const r of m.rotors.filter((x) => x.tiltServo === j)) {
          const hub = rotorAxisAndHub(r, s0).hub, fd = scl(sub(rotorAxisAndHub(r, sp).hub, rotorAxisAndHub(r, sm).hub), 1 / (2 * h));
          near(fd, cross(r.hinge, sub(hub, r.pivot)), 1e-7, `${id} ${r.name} hub`);
        }
        for (const b of m.bodies.filter((x) => x.tiltServo === j)) {
          const p = bodyPose(b, s0).pos, fd = scl(sub(bodyPose(b, sp).pos, bodyPose(b, sm).pos), 1 / (2 * h));
          near(fd, cross(b.hinge, sub(p, b.pivot)), 1e-7, `${id} ${b.name}`);
        }
        for (const sf of m.surfaces.filter((x) => x.tiltServo === j && x.hinge)) {
          for (const i of [0, sf.strips.length - 1]) {
            const p = stripPose(sf, i, s0).pos, fd = scl(sub(stripPose(sf, i, sp).pos, stripPose(sf, i, sm).pos), 1 / (2 * h));
            near(fd, cross(sf.hinge, sub(p, sf.pivot)), 1e-7, `${id} ${sf.name} strip ${i}`);
          }
        }
      }
    }
  }
});

test('F06 hinge motion ≡ rigid rotation about the pivot (combined with body rotation), odd in the rate, zero-rate limit unchanged', () => {
  const m = M('tiltwing-tandem');
  const nS = m.servos.length;
  const sf = m.surfaces.find((s) => s.tiltServo >= 0 && s.hinge && !s.downwash);
  const j = sf.tiltServo, k = sf.hinge, p = sf.pivot;
  const bodies = m.bodies.filter((b) => b.tiltServo === j);
  const sv = servoAt(m, j, 50 * DEG);
  const rho = 1.225, wind = [0, 0, 0];
  for (const [v, w0, rt] of [[[8, 0.5, -1.5], [0.2, -0.3, 0.1], 0.7], [[3, 0, 0], [0, 0.5, 0], -1.1], [[0, 0, 0], [0, 0, 0], 0.9]]) {
    const rate = new Float64Array(nS); rate[j] = rt;
    const base = { rho, windBody: wind, servoPos: sv, alphaWing: 0.1, sigmaWing: 0 };
    // (v, ω0, δ̇) ≡ (v − δ̇ k × p, ω0 + δ̇ k, 0): every point of the assembly has the same velocity
    const c1 = { ...base, vBody: v, omega: w0, servoRate: rate };
    const c2 = { ...base, vBody: sub(v, scl(cross(k, p), rt)), omega: add(w0, scl(k, rt)), servoRate: new Float64Array(nS) };
    const a1 = surfaceForces(sf, c1), a2 = surfaceForces(sf, c2);
    near(a1.F, a2.F, 1e-10 * Math.max(1, norm(a1.F)), `surface F (v ${v}, δ̇ ${rt})`);
    near(a1.M, a2.M, 1e-10 * Math.max(1, norm(a1.M)), 'surface M');
    const b1 = bodyDragForces(bodies, c1), b2 = bodyDragForces(bodies, c2);
    near(b1.F, b2.F, 1e-12, 'body F'); near(b1.M, b2.M, 1e-12, 'body M');
    // reversing the rate in still air reverses the (odd) body drag exactly
    if (norm(v) === 0 && norm(w0) === 0) {
      const rr = new Float64Array(nS); rr[j] = -rt;
      const b3 = bodyDragForces(bodies, { ...c1, servoRate: rr });
      near(b3.F, scl(b1.F, -1), 1e-15, 'reversed rate: −F');
      assert.ok(norm(b1.F) > 0, 'slewing assembly in still air sees its own hinge flow');
    }
  }
  // zero-rate limit: rate 0 ≡ no rate given (surfaces, bodies, the assembled plant)
  const c0 = { rho, vBody: [12, 0, 1], omega: [0.1, 0.2, 0], windBody: wind, servoPos: sv, alphaWing: 0.1, sigmaWing: 0 };
  assert.deepEqual(surfaceForces(sf, { ...c0, servoRate: new Float64Array(nS) }), surfaceForces(sf, c0));
  assert.deepEqual(bodyDragForces(bodies, { ...c0, servoRate: new Float64Array(nS) }), bodyDragForces(bodies, c0));
  const ph = createPhysics(m);
  const st = ph.initialState({ pos: [0, 0, -50], vel: [12, 0, 1], rotorW: m.rotors.map(() => 400), servo: sv });
  const env = { rho, tempC: 15, windNED: [0, 0, 0], battery: null };
  const cmd = { rotorOmegaCmd: Float64Array.from(st.rotorW), servoCmd: sv };
  const e1 = ph.evaluate({ ...st, servoRate: new Float64Array(nS) }, cmd, env), e2 = ph.evaluate({ ...st, servoRate: undefined }, cmd, env);
  assert.deepEqual(e1.Fbody, e2.Fbody); assert.deepEqual(e1.Mbody, e2.Mbody);
});

test('F06 rotor hub inflow includes the hinge velocity (plant): slewing ≡ rotating the airframe about the pivot', () => {
  const m = M('tilt-2p2');
  const nS = m.servos.length, ph = createPhysics(m);
  const ri = m.rotors.findIndex((r) => r.tiltServo >= 0), r = m.rotors[ri], j = r.tiltServo, k = r.hinge;
  const env = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
  const sv = servoAt(m, j, 30 * DEG);
  for (const rt of [1.2, -1.2]) {
    const rate = new Float64Array(nS); rate[j] = rt;
    const rotorW = m.rotors.map(() => 450);
    const s1 = { ...ph.initialState({ pos: [0, 0, -50], vel: [6, 0, -1], rotorW, servo: sv }), servoRate: rate };
    const mp1 = ph.massProperties(sv, rate);
    // airframe-origin velocity of s1: v − ċ (ω = 0); s2 rotates at δ̇ k with the same hub velocity of rotor ri
    const vO1 = sub(s1.vel, mp1.cgRate);
    const w2 = scl(k, rt), mp2 = ph.massProperties(sv, null);
    const v2 = add(sub(vO1, scl(cross(k, r.pivot), rt)), cross(w2, mp2.cg));
    const s2 = { ...ph.initialState({ pos: [0, 0, -50], vel: v2, omega: w2, rotorW, servo: sv }), servoRate: new Float64Array(nS) };
    const cmd = { rotorOmegaCmd: Float64Array.from(rotorW), servoCmd: sv };
    const e1 = ph.evaluate(s1, cmd, env), e2 = ph.evaluate(s2, cmd, env);
    near(e1.rotors[ri].F, e2.rotors[ri].F, 1e-9, `rotor ${r.name} force, δ̇ ${rt}`);
    assert.ok(Math.abs(e1.rotors[ri].T - e2.rotors[ri].T) < 1e-9);
    const s0 = { ...s1, servoRate: new Float64Array(nS) };
    const e0 = ph.evaluate(s0, cmd, env);
    assert.ok(Math.abs(e1.rotors[ri].T - e0.rotors[ri].T) > 1e-4, 'the hinge rate changes the rotor inflow');
  }
});

// ------------------------------------------------------------------------------------------------ F07

test('F07 pose mass properties: plant = reference implementation = component sum; δ = 0 reference; symmetry', () => {
  const rnd = rng(11);
  for (const id of TILTING) {
    const m = M(id), ph = createPhysics(m), nS = m.servos.length;
    assert.ok(m.assemblies.length > 0, `${id}: tilt assemblies`);
    // δ = 0: the reference pose of model.inertia / the body origin
    const z = new Float64Array(nS), p0 = ph.massProperties(z);
    near(p0.cg, [0, 0, 0], 1e-15, `${id}: cg at δ = 0`);
    for (let i = 0; i < 3; i++) near(p0.inertia[i], m.inertia[i], 1e-12, `${id}: inertia at δ = 0`);
    const byName = new Map(m.components.map((c) => [c.name, c]));
    for (let n = 0; n < 6; n++) {
      const sv = new Float64Array(nS);
      m.servos.forEach((s, j) => { if (s.kind === 'tilt') sv[j] = s.min + rnd() * (s.max - s.min); });
      const a = ph.massProperties(sv), b = poseMassProperties(m, sv);
      near(a.cg, b.cg, 1e-13, `${id}: cg plant vs reference`);
      for (let i = 0; i < 3; i++) near(a.inertia[i], b.inertia[i], 1e-12, `${id}: inertia plant vs reference`);
      // CG from the components themselves (each assembly member turned about its pivot)
      let sx = [0, 0, 0], mm = 0;
      const moved = new Map();
      for (const as of m.assemblies) {
        const R = hingeRotation(as.hinge, sv[as.servo]);
        for (const nm of as.components) moved.set(nm, add(as.pivot, mv(R, sub(byName.get(nm).pos, as.pivot))));
      }
      for (const c of m.components) { const pp = moved.get(c.name) || c.pos; sx = add(sx, scl(pp, c.mass)); mm += c.mass; }
      const cg0 = m.components.reduce((s, c) => add(s, scl(c.pos, c.mass / mm)), [0, 0, 0]);
      near(sub(scl(sx, 1 / mm), cg0), a.cg, 1e-12, `${id}: cg from components`);
      // inertia stays symmetric positive definite
      assert.ok(Math.abs(a.inertia[0][1] - a.inertia[1][0]) < 1e-12 && a.inertia[0][0] > 0 && a.inertia[1][1] > 0 && a.inertia[2][2] > 0);
    }
    // symmetric tilt of mirror-image assemblies keeps the CG on the plane of symmetry and Ixy = Iyz = 0
    const sym = new Float64Array(nS);
    m.servos.forEach((s, j) => { if (s.kind === 'tilt') sym[j] = s.cruiseAngle ?? 0; });
    const ps = ph.massProperties(sym);
    assert.ok(Math.abs(ps.cg[1]) < 1e-12 && Math.abs(ps.inertia[0][1] - m.inertia[0][1]) < 1e-12 && Math.abs(ps.inertia[1][2] - m.inertia[1][2]) < 1e-12, `${id}: mirror symmetry`);
  }
  // fixed geometry: no assemblies, no CG motion
  for (const id of ['quadplane', 'tailsitter-quad']) {
    const m = M(id), ph = createPhysics(m);
    assert.equal(m.assemblies.length, 0);
    const p = ph.massProperties(Float64Array.from(m.servos.map((s) => s.max)), Float64Array.from(m.servos.map(() => 1)));
    near(p.cg, [0, 0, 0], 0, id); near(p.hRel, [0, 0, 0], 0, id);
    for (let i = 0; i < 3; i++) near(p.inertia[i], m.inertia[i], 0, id);
  }
});

test('F07 builder reports the hover → cruise CG shift and the cruise-pose static margin', () => {
  for (const id of TILTING) {
    const m = M(id), d = m.derived;
    const cruise = m.servos.map((s) => (s.kind === 'tilt' ? s.cruiseAngle ?? 0 : 0));
    const cc = poseMassProperties(m, cruise).cg;
    near(d.cgShiftCruiseMm, scl(cc, 1000), 1e-9, `${id}: cruise-pose CG offset`);
    // static margin at the cruise pose = reference-pose margin + the x shift of the CG (fractions of the MAC)
    assert.ok(Math.abs(d.staticMargin - d.staticMarginRefPose - cc[0] / d.mac) < 1e-12, `${id}: static margin shift`);
    assert.ok(Math.abs(d.cgPercentMAC - d.cgPercentMACCruise - (100 * cc[0]) / d.mac) < 1e-9, `${id}: CG % MAC shift`);
  }
  // the designs where the shift exceeds the 5 mm audit tolerance (the reason the multibody model exists)
  const shift = (id) => { const m = M(id); const h = m.servos.map((s) => (s.kind === 'tilt' ? s.hoverAngle ?? 0 : 0)), c = m.servos.map((s) => (s.kind === 'tilt' ? s.cruiseAngle ?? 0 : 0)); return 1000 * norm(sub(poseMassProperties(m, c).cg, poseMassProperties(m, h).cg)); };
  assert.ok(shift('osprey') > 5 && shift('tiltwing-tandem') > 5, `osprey ${shift('osprey').toFixed(1)} mm, tiltwing ${shift('tiltwing-tandem').toFixed(1)} mm`);
});

test('F07 force-free flight with slewing assemblies: CG ballistic, |H| conserved, the airframe recoils', () => {
  for (const id of ['osprey', 'tiltwing-tandem']) {
    const m = M(id), ph = createPhysics(m), nS = m.servos.length;
    const tilt = m.servos.map((s, j) => (s.kind === 'tilt' ? j : -1)).filter((j) => j >= 0);
    const v0 = [3, -1, 0.5];
    let s = ph.initialState({ pos: [0, 0, -1000], vel: v0, omega: [0.05, -0.02, 0.03], q: qFromEuler(0.1, 0.05, 0.3) });
    const H = (st) => { const mp = ph.massProperties(st.servo, st.servoRate); return qRotate(st.q, add(m3MulV(mp.inertia, st.omega), mp.hRel)); };
    const xO = (st) => sub(st.pos, qRotate(st.q, ph.massProperties(st.servo).cg));
    const H0 = H(s), x0 = s.pos.slice(), xO0 = xO(s);
    const dt = 0.002, n = 1500;
    let maxH = 0, maxX = 0;
    for (let k = 0; k < n; k++) {
      const t = k * dt;
      const servoCmd = Float64Array.from(s.servo);
      for (const j of tilt) servoCmd[j] = Math.sin(2 * Math.PI * 0.5 * t) > 0 ? m.servos[j].max : m.servos[j].min;
      s = ph.step(s, { rotorOmegaCmd: new Float64Array(m.rotors.length), servoCmd }, VACUUM, dt);
      const T = (k + 1) * dt;
      maxH = Math.max(maxH, norm(sub(H(s), H0)));
      maxX = Math.max(maxX, norm(sub(s.pos, [x0[0] + v0[0] * T, x0[1] + v0[1] * T, x0[2] + v0[2] * T + 0.5 * 9.80665 * T * T])));
    }
    assert.ok(maxX < 1e-9, `${id}: CG follows the ballistic path (max dev ${maxX})`);
    assert.ok(maxH < 1e-9 * Math.max(1, norm(H0)), `${id}: |ΔH| ${maxH}`);
    // ... while the airframe origin left that path: the assemblies moved one way, the airframe the other
    const recoil = norm(sub(xO(s), add(xO0, sub(s.pos, x0))));
    assert.ok(recoil > 1e-3, `${id}: airframe displaced ${(recoil * 1000).toFixed(1)} mm from the CG path`);
  }
});

test('F07 finite differences: ċ, c̈, İ and ḣ_rel of the plant are the time derivatives along a constant-rate slew', () => {
  const rnd = rng(23);
  for (const id of ['osprey', 'tiltwing-tandem', 'tilt-2p2']) {
    const m = M(id), ph = createPhysics(m), nS = m.servos.length;
    for (let n = 0; n < 4; n++) {
      const sv = new Float64Array(nS), w = new Float64Array(nS);
      m.servos.forEach((s, j) => { if (s.kind === 'tilt') { sv[j] = s.min + rnd() * (s.max - s.min); w[j] = (rnd() - 0.5) * 3; } });
      const at = (h) => ph.massProperties(sv.map((d, j) => d + w[j] * h), w);
      const p = at(0), h = 1e-5, a = at(h), b = at(-h), H = 1e-3, A = at(H), B = at(-H);
      const fd = (x, y, hh) => x.map((v, i) => (v - y[i]) / (2 * hh));
      near(p.cgRate, fd(a.cg, b.cg, h), 1e-10, `${id}: ċ`);
      near(p.cgAcc, p.cg.map((c, i) => (A.cg[i] - 2 * c + B.cg[i]) / (H * H)), 1e-6, `${id}: c̈`);
      for (let i = 0; i < 3; i++) near(p.inertiaRate[i], fd(a.inertia[i], b.inertia[i], h), 1e-9, `${id}: İ row ${i}`);
      near(p.hRelRate, fd(a.hRel, b.hRel, h), 1e-9, `${id}: ḣ_rel`);
    }
  }
});

test('F07 + F22 energy: internal kinetic energy about the CG changes by exactly the servo work Σ τ_j δ̇_j dt (force-free)', () => {
  // T_cg = ½ ω·I ω + ω·h_rel + Σ_j [½ m_j |ċ_j|² + ½ (δ̇ k)·I_j (δ̇ k)] − ½ m |ċ|²; with no aerodynamic or contact loads and
  // the rotors stopped only the tilt servos do work on the system, so over every constant-rate step ΔT_cg = ∫ τ δ̇ dt
  // (the hinge torque of model.js hingeTorques, RK4-weighted mean): the multibody equations and the servo-load model
  // must agree to round-off
  const RIRt = (R, I) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => { let v = 0; for (let u = 0; u < 3; u++) for (let x = 0; x < 3; x++) v += R[i][u] * I[u][x] * R[j][x]; return v; }));
  for (const id of ['osprey', 'tiltwing-tandem', 'tilt-2p2']) {
    const m = M(id), ph = createPhysics(m);
    const Tcg = (s) => {
      const mp = ph.massProperties(s.servo, s.servoRate), w = s.omega;
      let T = 0.5 * dot(w, m3MulV(mp.inertia, w)) + dot(w, mp.hRel) - 0.5 * m.mass * dot(mp.cgRate, mp.cgRate);
      for (const a of m.assemblies) {
        const r = s.servoRate[a.servo], R = hingeRotation(a.hinge, s.servo[a.servo]);
        const cd = scl(cross(a.hinge, mv(R, sub(a.cm, a.pivot))), r), wj = scl(a.hinge, r);
        T += 0.5 * a.mass * dot(cd, cd) + 0.5 * dot(wj, mv(RIRt(R, a.inertia), wj));
      }
      return T;
    };
    let s = ph.initialState({ pos: [0, 0, -1000], vel: [3, -1, 0.5], omega: [0.3, -0.2, 0.25], q: qFromEuler(0.1, 0.05, 0.3) });
    const tilt = m.servos.map((sv, j) => (sv.kind === 'tilt' ? j : -1)).filter((j) => j >= 0);
    const servoCmd = Float64Array.from(s.servo);
    for (const j of tilt) servoCmd[j] = m.servos[j].max;
    const cmd = { rotorOmegaCmd: new Float64Array(m.rotors.length), servoCmd };
    let n = 0, sumW = 0;
    for (let k = 0; k < 300; k++) {
      const T0 = Tcg(s), s1 = ph.step(s, cmd, VACUUM, 0.002);
      if (tilt.every((j) => s1.servoAcc[j] === 0) && tilt.some((j) => s1.servoRate[j] !== 0)) {
        const W = tilt.reduce((t, j) => t + s1.servoHinge[j] * s1.servoRate[j] * 0.002, 0);
        assert.ok(Math.abs(Tcg(s1) - T0 - W) < 1e-14, `${id}: ΔT ${Tcg(s1) - T0} vs servo work ${W}`);
        n++; sumW += Math.abs(W);
      }
      s = s1;
    }
    assert.ok(n > 50 && sumW > 1e-4, `${id}: ${n} constant-rate steps, Σ|W| ${sumW} J (the check is not vacuous)`);
  }
});

test('F07 gear and resting height use the airframe points at the current pose', () => {
  const m = M('osprey'), ph = createPhysics(m), nS = m.servos.length;
  const cruise = Float64Array.from(m.servos.map((s) => (s.kind === 'tilt' ? s.cruiseAngle : 0)));
  const q = [1, 0, 0, 0];
  const z0 = ph.restingZ(q, new Float64Array(nS)), z1 = ph.restingZ(q, cruise);
  const c1 = ph.massProperties(cruise).cg;
  assert.ok(Math.abs(z1 - z0 - c1[2]) < 1e-12, 'resting CG height shifts with the CG offset');
  const env = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
  const cmd = { rotorOmegaCmd: new Float64Array(m.rotors.length), servoCmd: cruise };
  const st = (z) => ph.initialState({ pos: [0, 0, z], servo: cruise });
  const touch = ph.evaluate(st(z1), cmd, env), pressed = ph.evaluate(st(z1 + 0.002), cmd, env);
  assert.ok(Math.abs(touch.gear.F[2]) < 1e-9, `just touching at restingZ (${touch.gear.F[2]})`);
  assert.ok(pressed.gear.F[2] < -1, 'pressed 2 mm into the ground: the gear pushes up');
});

test('F07 controller: the INDI loop removes the moving-assembly reaction torque (osprey hover: no nacelle / aileron limit cycle)', () => {
  // review of the audit fixes: without M_asm = −ḣ_rel,f (controller.js, next to the rotor spin-up M_acc) the INDI loop read
  // the reaction of a nacelle tilt acceleration (−I_k δ̈ k) as a moment deficit and answered with more tilt in the same
  // sense: the osprey hover limit-cycled at ≈ 8 Hz (nacelle tilt 1.08° rms, ailerons 5.4° rms, ideal sensors, calm)
  const model = buildVehicle(getPreset('osprey'));
  const sim = new Simulator(model, {
    env: { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } }, missionType: 'transition-test', sensors: 'ideal',
    missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 60 }, seed: 1,
  });
  sim.start();
  while (sim.state.t < 8 && !sim.crashed) sim.step(0.1);
  assert.ok(['takeoff', 'hover'].includes(sim.ctrl.mode), `still rotor-borne at t = 8 s (${sim.ctrl.mode})`);
  const js = model.servos.map((_, j) => j).filter((j) => model.servos[j].kind === 'tilt' || /aileron/.test(model.servos[j].name));
  assert.ok(js.some((j) => model.servos[j].kind === 'tilt') && js.some((j) => /aileron/.test(model.servos[j].name)));
  const xs = js.map(() => []);
  for (let k = 0; k < 500; k++) { sim.step(0.004); js.forEach((j, n) => xs[n].push(sim.state.servo[j])); }
  js.forEach((j, n) => {
    const a = xs[n], m = a.reduce((p, x) => p + x, 0) / a.length;
    const sd = Math.sqrt(a.reduce((p, x) => p + (x - m) ** 2, 0) / a.length) / DEG;
    assert.ok(sd < 0.3, `${model.servos[j].name}: ${sd.toFixed(3)}° rms over 2 s of steady climb (limit cycle: 1–5°)`);
  });
});
