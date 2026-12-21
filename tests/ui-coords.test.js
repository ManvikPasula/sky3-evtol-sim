// Tests for src/ui/coords.js — NED/FRD <-> three.js frame conversion.
//
// Reference facts used (all exact up to floating point, tolerance 1e-12):
//   * three (X,Y,Z) = (East, Up, South).
//   * A body-frame nose vector [1,0,0] after a +90° yaw (ZYX, right-hand about NED down) points
//     East; after +θ pitch points up by θ; a +φ roll lowers the right wing.
//   * The map must be a proper rotation: orthonormal, det = +1, preserves cross products.
//   * Rendering consistency: rotating the three-body vector by the converted quaternion must equal
//     converting the NED-rotated vector, for arbitrary attitudes (checked with THREE.Quaternion
//     itself, i.e. exactly what the renderer will do).
import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from '../vendor/three.module.min.js';
import {
  M_NED_TO_THREE, nedToThree, threeToNed, bodyToThree, threeToBody, quatNedToThree, quatThreeToNed,
  setThreeVector, setThreeBodyVector, setThreeQuaternion, applyPoseNed, headingFromThree, threeDirFromHeading,
  frameAngleScale, stateFromFrame, PHASE_PALETTE, phaseKey, phaseColorOf,
} from '../src/ui/coords.js';
import {
  DEG, qFromEuler, qRotate, qMul, qNormalize, qToDCM, qToEuler, vCross, m3Mul, m3Transpose, m3Det,
} from '../src/core/math.js';
import { createRng } from '../src/core/rng.js';

const TOL = 1e-12;
function close(a, b, tol = TOL, msg = '') {
  assert.equal(a.length, b.length);
  for (let i = 0; i < a.length; i++) {
    assert.ok(Math.abs(a[i] - b[i]) <= tol, `${msg} component ${i}: ${a[i]} vs ${b[i]} (|a|=${JSON.stringify(a)}, b=${JSON.stringify(b)})`);
  }
}
const v3 = (v) => [v.x, v.y, v.z];

/** Render-pipeline emulation: body vector -> three-body -> rotated by THREE.Quaternion. */
function renderBodyVector(qNed, vBody) {
  const q3 = new THREE.Quaternion();
  setThreeQuaternion(q3, qNed);
  const v = new THREE.Vector3();
  setThreeBodyVector(v, vBody);
  return v3(v.applyQuaternion(q3));
}

test('axis mapping: North->-Z, East->+X, Down->-Y (three = East, Up, South)', () => {
  close(nedToThree([1, 0, 0]), [0, 0, -1]);
  close(nedToThree([0, 1, 0]), [1, 0, 0]);
  close(nedToThree([0, 0, 1]), [0, -1, 0]);
  close(nedToThree([0, 0, -10]), [0, 10, 0], TOL, 'altitude 10 m is +Y 10');
  close(bodyToThree([1, 0, 0]), [0, 0, -1], TOL, 'body nose = three forward (-Z)');
  close(bodyToThree([0, 1, 0]), [1, 0, 0], TOL, 'right wing = +X');
  close(bodyToThree([0, 0, -1]), [0, 1, 0], TOL, 'body up = +Y');
});

test('M is a proper rotation (orthonormal, det +1) and preserves cross products', () => {
  const M = M_NED_TO_THREE.map((r) => [...r]);
  close(m3Mul(M, m3Transpose(M)).flat(), [1, 0, 0, 0, 1, 0, 0, 0, 1]);
  assert.equal(m3Det(M), 1);
  const rng = createRng(7);
  for (let k = 0; k < 200; k++) {
    const a = [rng.normal(), rng.normal(), rng.normal()];
    const b = [rng.normal(), rng.normal(), rng.normal()];
    close(nedToThree(vCross(a, b)), vCross(nedToThree(a), nedToThree(b)), 1e-12, 'cross');
  }
});

test('inverse maps round-trip exactly', () => {
  const rng = createRng(11);
  for (let k = 0; k < 100; k++) {
    const v = [rng.normal() * 50, rng.normal() * 50, rng.normal() * 50];
    close(threeToNed(nedToThree(v)), v);
    close(threeToBody(bodyToThree(v)), v);
    const q = qNormalize([rng.normal(), rng.normal(), rng.normal(), rng.normal()]);
    close(quatThreeToNed(quatNedToThree(q)), q);
  }
  // out-parameter variant writes in place and returns it
  const out = [9, 9, 9];
  assert.equal(nedToThree([1, 2, 3], out), out);
  close(out, [2, -3, -1]);
});

test('nose after +90° yaw points East (+X); -90° yaw points West', () => {
  const qYaw = qFromEuler(0, 0, 90 * DEG);
  close(renderBodyVector(qYaw, [1, 0, 0]), [1, 0, 0], 1e-12, 'nose East');
  close(renderBodyVector(qYaw, [0, 1, 0]), [0, 0, 1], 1e-12, 'right wing South (+Z)');
  close(renderBodyVector(qFromEuler(0, 0, -90 * DEG), [1, 0, 0]), [-1, 0, 0], 1e-12, 'nose West');
  close(renderBodyVector(qFromEuler(0, 0, 180 * DEG), [1, 0, 0]), [0, 0, 1], 1e-12, 'nose South');
});

test('pitch-up points the nose Up; positive roll lowers the right wing', () => {
  const th = 30 * DEG;
  const nose = renderBodyVector(qFromEuler(0, th, 0), [1, 0, 0]);
  close(nose, [0, Math.sin(th), -Math.cos(th)], 1e-12, 'nose pitched up 30°');
  close(renderBodyVector(qFromEuler(0, 90 * DEG, 0), [1, 0, 0]), [0, 1, 0], 1e-12, 'nose vertical');
  const ph = 25 * DEG;
  const rw = renderBodyVector(qFromEuler(ph, 0, 0), [0, 1, 0]);
  close(rw, [Math.cos(ph), -Math.sin(ph), 0], 1e-12, 'right wing down');
  // Tilt-rotor thrust axis (body up [0,0,-1]) in a nose-down 10° hover pitch tips forward (North, -Z)
  const ax = renderBodyVector(qFromEuler(0, -10 * DEG, 0), [0, 0, -1]);
  close(ax, [0, Math.cos(10 * DEG), -Math.sin(10 * DEG)], 1e-12, 'thrust axis tips North');
});

test('combined ZYX attitude: yaw 90 then pitch 20: nose points East and up 20°', () => {
  const q = qFromEuler(0, 20 * DEG, 90 * DEG);
  close(renderBodyVector(q, [1, 0, 0]), [Math.cos(20 * DEG), Math.sin(20 * DEG), 0], 1e-12);
});

test('quaternion conversion equals M R M^T and is consistent for random attitudes', () => {
  const rng = createRng(2024);
  const M = M_NED_TO_THREE.map((r) => [...r]);
  for (let k = 0; k < 500; k++) {
    const q = qNormalize([rng.normal(), rng.normal(), rng.normal(), rng.normal()]);
    const vb = [rng.normal(), rng.normal(), rng.normal()];
    // render path (THREE.Quaternion.applyQuaternion) vs sim path (qRotate in NED, then map)
    close(renderBodyVector(q, vb), nedToThree(qRotate(q, vb)), 1e-12, `attitude ${k}`);
    // DCM identity
    const R3 = m3Mul(m3Mul(M, qToDCM(q)), m3Transpose(M));
    const q3 = quatNedToThree(q);
    // qToDCM works on any [w,x,y,z] rotation; compare elementwise
    close(qToDCM(q3).flat(), R3.flat(), 1e-12, 'DCM');
  }
});

test('quaternion conversion is a group homomorphism (composition preserved)', () => {
  const rng = createRng(5);
  for (let k = 0; k < 100; k++) {
    const a = qNormalize([rng.normal(), rng.normal(), rng.normal(), rng.normal()]);
    const b = qNormalize([rng.normal(), rng.normal(), rng.normal(), rng.normal()]);
    close(quatNedToThree(qMul(a, b)), qMul(quatNedToThree(a), quatNedToThree(b)), 1e-12);
  }
});

test('Object3D pose helper places a body point at the correct world location', () => {
  const obj = new THREE.Object3D();
  const pos = [100, -20, -35]; // 100 m N, 20 m W, 35 m up
  const q = qFromEuler(10 * DEG, -5 * DEG, 135 * DEG);
  applyPoseNed(obj, pos, q);
  obj.updateMatrixWorld(true);
  const pb = [0.6, 0.5, -0.15]; // e.g. a front-right rotor hub, body frame
  const local = new THREE.Vector3();
  setThreeBodyVector(local, pb);
  const world = v3(local.applyMatrix4(obj.matrixWorld));
  const expectNed = qRotate(q, pb).map((c, i) => c + pos[i]);
  close(world, nedToThree(expectNed), 1e-9);
  const v = new THREE.Vector3();
  setThreeVector(v, [1, 2, 3]);
  close(v3(v), [2, -3, -1]);
});

test('heading helpers: 0 = North, 90° = East', () => {
  assert.ok(Math.abs(headingFromThree(nedToThree([1, 0, 0]))) < TOL);
  assert.ok(Math.abs(headingFromThree(nedToThree([0, 1, 0])) - Math.PI / 2) < TOL);
  close(threeDirFromHeading(Math.PI / 2), [1, 0, 0 * -1], 1e-15);
  const rng = createRng(3);
  for (let k = 0; k < 50; k++) {
    const psi = (rng.next() * 2 - 1) * Math.PI * 0.999;
    assert.ok(Math.abs(headingFromThree(threeDirFromHeading(psi)) - psi) < 1e-12);
  }
});

// ---------------------------------------------------------------------------------------------
// Telemetry-frame helpers. The integration Simulator emits euler/alpha/servos in degrees, the UI mock
// in radians; the unit is identified from the quaternion (unit-free) with no prior knowledge.
test('frameAngleScale identifies degree and radian frames from q (random attitudes)', () => {
  const rng = createRng(99);
  let n = 0;
  for (let k = 0; k < 300; k++) {
    const e = [(rng.next() - 0.5) * 2 * Math.PI * 0.95, (rng.next() - 0.5) * Math.PI * 0.95, (rng.next() - 0.5) * 2 * Math.PI * 0.95];
    const q = qFromEuler(...e);
    const eq = qToEuler(q);
    if (Math.abs(eq[0]) + Math.abs(eq[1]) + Math.abs(eq[2]) < 0.02) continue;
    assert.equal(frameAngleScale({ q, euler: eq.map((a) => a / DEG) }, 1), DEG, `deg frame ${k}`);
    assert.equal(frameAngleScale({ q, euler: eq }, DEG), 1, `rad frame ${k}`);
    n++;
  }
  assert.ok(n > 250);
});

test('frameAngleScale: small but resolvable attitudes, wrap at ±180°, and undecidable fallback', () => {
  // 2° yaw: deg hypothesis residual 0, rad hypothesis residual |2 − 0.035| → decided
  const q2 = qFromEuler(0, 0, 2 * DEG);
  assert.equal(frameAngleScale({ q: q2, euler: [0, 0, 2] }, 1), DEG);
  assert.equal(frameAngleScale({ q: q2, euler: [0, 0, 2 * DEG] }, DEG), 1);
  // heading 179.9° reported as −180.1° style wrap must still be recognised
  const qw = qFromEuler(0, 0, 179.9 * DEG);
  assert.equal(frameAngleScale({ q: qw, euler: [0, 0, -180.1] }, 1), DEG);
  // level, north: both hypotheses fit → fallback returned unchanged
  const q0 = [1, 0, 0, 0];
  assert.equal(frameAngleScale({ q: q0, euler: [0, 0, 0] }, 1), 1);
  assert.equal(frameAngleScale({ q: q0, euler: [0, 0, 0] }, DEG), DEG);
  assert.equal(frameAngleScale(null, 1), 1);
  assert.equal(frameAngleScale({ q: q2 }, DEG), DEG, 'no euler field');
  assert.equal(frameAngleScale({ q: q2, euler: [NaN, 0, 0] }, 1), 1, 'non-finite euler');
});

test('stateFromFrame converts rpm → rad/s and servo units, reusing buffers', () => {
  const q = qFromEuler(0.1, 0.2, 1.0);
  const frame = {
    t: 12.5, pos: [1, 2, -3], vel: [4, 5, 6], q, euler: qToEuler(q).map((a) => a / DEG),
    rotors: [{ rpm: 6000 }, { rpm: 0 }, { omega: 123.4 }, {}], servos: [90, -10, 0],
  };
  const s = stateFromFrame(frame);
  assert.equal(s.t, 12.5);
  assert.deepEqual(s.pos, [1, 2, -3]);
  assert.ok(Math.abs(s.rotorW[0] - 6000 * 2 * Math.PI / 60) < 1e-9, '6000 rpm = 628.3 rad/s');
  assert.equal(s.rotorW[1], 0);
  assert.equal(s.rotorW[2], 123.4);
  assert.equal(s.rotorW[3], 0, 'missing data → 0');
  close(Array.from(s.servo), [Math.PI / 2, -10 * DEG, 0], 1e-12, 'servo deg → rad');
  const keep = s.rotorW;
  const s2 = stateFromFrame({ ...frame, servos: [0.5, 0, 0] }, 1, s);
  assert.equal(s2, s, 'out object reused');
  assert.equal(s2.rotorW, keep, 'typed array reused when size matches');
  close(Array.from(s2.servo), [0.5, 0, 0], 0, 'explicit rad scale');
});

test('phase palette: simulator and mock phase/mode names map to distinct trail colours', () => {
  const cases = {
    takeoff: 'takeoff', spinup: 'takeoff', hover: 'hover', mc: 'hover', front: 'front', 'transition-front': 'front',
    cruise: 'cruise', fw: 'cruise', back: 'back', 'back-transition': 'back', land: 'land', landed: 'landed', ground: 'landed',
    crash: 'crash', manual: 'manual', '': 'other', whatever: 'other',
  };
  for (const [name, key] of Object.entries(cases)) assert.equal(phaseKey(name), key, name);
  const main = ['hover', 'front', 'cruise', 'back', 'land'].map((k) => PHASE_PALETTE[k]);
  assert.equal(new Set(main).size, 5, 'hover/front/fw/back/land colours distinct');
  for (const c of Object.values(PHASE_PALETTE)) assert.match(c, /^#[0-9a-f]{6}$/);
  assert.equal(phaseColorOf('fw'), PHASE_PALETTE.cruise);
});
