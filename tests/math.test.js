import test from 'node:test';
import assert from 'node:assert/strict';
import * as M from '../src/core/math.js';

const close = (a, b, tol = 1e-9) => assert.ok(Math.abs(a - b) <= tol, `${a} != ${b}`);
const vclose = (a, b, tol = 1e-9) => a.forEach((x, i) => close(x, b[i], tol));

test('euler <-> quaternion round trip', () => {
  for (const [r, p, y] of [[0.1, 0.2, 0.3], [-1.2, 0.7, 2.9], [0.5, -1.4, -3.0]]) {
    const q = M.qFromEuler(r, p, y);
    vclose(M.qToEuler(q), [r, p, y], 1e-9);
  }
});

test('qRotate matches DCM and inverse', () => {
  const q = M.qNormalize([0.3, -0.5, 0.7, 0.2]);
  const v = [1.5, -2, 0.25];
  vclose(M.qRotate(q, v), M.m3MulV(M.qToDCM(q), v));
  vclose(M.qRotateInv(q, M.qRotate(q, v)), v);
  vclose(M.qFromDCM(M.qToDCM(q)), q[0] < 0 ? q.map((x) => -x) : q, 1e-9);
});

test('pitch-up 90 deg maps body x to world up (-z)', () => {
  const q = M.qFromEuler(0, Math.PI / 2, 0);
  vclose(M.qRotate(q, [1, 0, 0]), [0, 0, -1], 1e-12);
});

test('rodrigues forward tilt convention', () => {
  // tilt-rotor hinge (0,-1,0): axis up (0,0,-1) tilts forward to (1,0,0) at +90 deg
  vclose(M.rodrigues([0, 0, -1], [0, -1, 0], Math.PI / 2), [1, 0, 0], 1e-12);
  // tilt-wing hinge (0,1,0): forward axis (1,0,0) rotates up to (0,0,-1) at +90 deg
  vclose(M.rodrigues([1, 0, 0], [0, 1, 0], Math.PI / 2), [0, 0, -1], 1e-12);
});

test('qErrorVector gives small-angle rotation vector', () => {
  const q = M.qIdentity();
  const qd = M.qFromAxisAngle([0, 0, 1], 0.1);
  vclose(M.qErrorVector(q, qd), [0, 0, 0.1], 1e-3);
});

test('solveLinear and lstsq', () => {
  const A = [[4, 1, 2], [1, 5, 3], [2, 3, 6]];
  const x = [1, -2, 0.5];
  vclose(M.solveLinear(A, M.matVec(A, x)), x, 1e-12);
  vclose(M.lstsq(A, M.matVec(A, x), 0), x, 1e-9);
});
