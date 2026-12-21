// Shared math utilities for the Sky 3-1 eVTOL simulator.
//
// CONVENTIONS (see docs/SPEC.md):
//   - Vectors are plain JS arrays [x, y, z]. Quaternions are [w, x, y, z] (Hamilton).
//   - A quaternion q maps BODY-frame vectors to WORLD-frame vectors: v_w = q * v_b * q^-1.
//   - World frame: NED (x North, y East, z Down). Body frame: FRD (x fwd, y right, z down).
//   - Euler angles are aerospace ZYX: yaw (psi), pitch (theta), roll (phi).
//   - All functions are pure (return new arrays) unless the name ends in "To" / "InPlace".

export const DEG = Math.PI / 180;
export const RAD = 180 / Math.PI;
export const G0 = 9.80665;

// ---------------------------------------------------------------- scalars
export const clamp = (x, lo, hi) => (x < lo ? lo : x > hi ? hi : x);
export const lerp = (a, b, t) => a + (b - a) * t;
export const sign = (x) => (x > 0 ? 1 : x < 0 ? -1 : 0);
export const sq = (x) => x * x;
export function smoothstep(e0, e1, x) {
  const t = clamp((x - e0) / (e1 - e0), 0, 1);
  return t * t * (3 - 2 * t);
}
export function wrapPi(a) {
  a = (a + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}
/** Rate-limit x toward target by at most maxStep. */
export function slew(x, target, maxStep) {
  const d = target - x;
  return Math.abs(d) <= maxStep ? target : x + Math.sign(d) * maxStep;
}

// ---------------------------------------------------------------- vec3
export const v3 = (x = 0, y = 0, z = 0) => [x, y, z];
export const vAdd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const vSub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const vScale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
export const vNeg = (a) => [-a[0], -a[1], -a[2]];
export const vAddScaled = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
export const vDot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const vCross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const vNorm = (a) => Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
export const vNorm2 = (a) => a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
export function vNormalize(a) {
  const n = vNorm(a);
  return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 0];
}
export const vLerp = (a, b, t) => [lerp(a[0], b[0], t), lerp(a[1], b[1], t), lerp(a[2], b[2], t)];
export const vClone = (a) => [a[0], a[1], a[2]];
export const vMul = (a, b) => [a[0] * b[0], a[1] * b[1], a[2] * b[2]]; // element-wise
/** Accumulate b*s into a (mutates a). */
export function vAccum(a, b, s = 1) {
  a[0] += b[0] * s;
  a[1] += b[1] * s;
  a[2] += b[2] * s;
  return a;
}

/** Rodrigues rotation of vector v about unit axis k by angle th (right-hand rule). */
export function rodrigues(v, k, th) {
  const c = Math.cos(th), s = Math.sin(th);
  const kxv = vCross(k, v);
  const kdv = vDot(k, v);
  return [
    v[0] * c + kxv[0] * s + k[0] * kdv * (1 - c),
    v[1] * c + kxv[1] * s + k[1] * kdv * (1 - c),
    v[2] * c + kxv[2] * s + k[2] * kdv * (1 - c),
  ];
}
/** Rotate point p about a hinge line through `pivot` with unit axis k by angle th. */
export function rotateAboutPivot(p, pivot, k, th) {
  return vAdd(pivot, rodrigues(vSub(p, pivot), k, th));
}

// ---------------------------------------------------------------- quaternion
export const qIdentity = () => [1, 0, 0, 0];
export function qMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}
export const qConj = (q) => [q[0], -q[1], -q[2], -q[3]];
export function qNormalize(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  return n > 1e-12 ? [q[0] / n, q[1] / n, q[2] / n, q[3] / n] : [1, 0, 0, 0];
}
export function qFromAxisAngle(axis, angle) {
  const k = vNormalize(axis);
  const s = Math.sin(angle / 2);
  return [Math.cos(angle / 2), k[0] * s, k[1] * s, k[2] * s];
}
/** Rotate body vector v into world frame: q v q*. */
export function qRotate(q, v) {
  const [w, x, y, z] = q;
  // t = 2 * cross(q.xyz, v)
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + (y * tz - z * ty),
    v[1] + w * ty + (z * tx - x * tz),
    v[2] + w * tz + (x * ty - y * tx),
  ];
}
/** Rotate world vector v into body frame: q* v q. */
export function qRotateInv(q, v) {
  return qRotate([q[0], -q[1], -q[2], -q[3]], v);
}
/** Quaternion from aerospace ZYX Euler angles (roll phi, pitch theta, yaw psi). Body->world. */
export function qFromEuler(phi, theta, psi) {
  const cr = Math.cos(phi / 2), sr = Math.sin(phi / 2);
  const cp = Math.cos(theta / 2), sp = Math.sin(theta / 2);
  const cy = Math.cos(psi / 2), sy = Math.sin(psi / 2);
  return [
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
  ];
}
/** Euler angles [phi, theta, psi] (ZYX) from quaternion. */
export function qToEuler(q) {
  const [w, x, y, z] = q;
  const phi = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const s = clamp(2 * (w * y - z * x), -1, 1);
  const theta = Math.asin(s);
  const psi = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [phi, theta, psi];
}
/** Direction-cosine matrix (body->world) as rows [[..],[..],[..]]. */
export function qToDCM(q) {
  const [w, x, y, z] = q;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
}
/** Quaternion from a body->world DCM (rows). Shepperd's method. */
export function qFromDCM(R) {
  const tr = R[0][0] + R[1][1] + R[2][2];
  let q;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q = [0.25 * s, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s];
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    const s = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2;
    q = [(R[2][1] - R[1][2]) / s, 0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s];
  } else if (R[1][1] > R[2][2]) {
    const s = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2;
    q = [(R[0][2] - R[2][0]) / s, (R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s];
  } else {
    const s = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2;
    q = [(R[1][0] - R[0][1]) / s, (R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s];
  }
  if (q[0] < 0) q = [-q[0], -q[1], -q[2], -q[3]];
  return qNormalize(q);
}
/** Kinematic derivative qdot = 0.5 * q (x) [0, omega_body]. */
export function qDerivative(q, w) {
  return [
    0.5 * (-q[1] * w[0] - q[2] * w[1] - q[3] * w[2]),
    0.5 * (q[0] * w[0] + q[2] * w[2] - q[3] * w[1]),
    0.5 * (q[0] * w[1] - q[1] * w[2] + q[3] * w[0]),
    0.5 * (q[0] * w[2] + q[1] * w[1] - q[2] * w[0]),
  ];
}
/**
 * Attitude error rotation vector (body frame of the CURRENT attitude) that rotates q toward qDes.
 * Returns 2*sign(w)*xyz of qErr = q^-1 * qDes (small-angle ~ rotation vector in radians).
 */
export function qErrorVector(q, qDes) {
  const e = qMul(qConj(q), qDes);
  const s = e[0] >= 0 ? 2 : -2;
  return [s * e[1], s * e[2], s * e[3]];
}
/** Shortest rotation quaternion taking unit vector a to unit vector b. */
export function qFromTwoVectors(a, b) {
  const d = vDot(a, b);
  if (d < -0.999999) {
    // 180 deg: pick any orthogonal axis
    let ax = vCross([1, 0, 0], a);
    if (vNorm(ax) < 1e-6) ax = vCross([0, 1, 0], a);
    return qFromAxisAngle(ax, Math.PI);
  }
  const c = vCross(a, b);
  return qNormalize([1 + d, c[0], c[1], c[2]]);
}
export function qSlerp(a, b, t) {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  let bb = b;
  if (d < 0) { d = -d; bb = [-b[0], -b[1], -b[2], -b[3]]; }
  if (d > 0.9995) return qNormalize(a.map((x, i) => lerp(x, bb[i], t)));
  const th = Math.acos(d), s = Math.sin(th);
  const wa = Math.sin((1 - t) * th) / s, wb = Math.sin(t * th) / s;
  return [a[0] * wa + bb[0] * wb, a[1] * wa + bb[1] * wb, a[2] * wa + bb[2] * wb, a[3] * wa + bb[3] * wb];
}

// ---------------------------------------------------------------- 3x3 matrices (row-major arrays of rows)
export const m3Identity = () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
export const m3Zero = () => [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
export const m3MulV = (M, v) => [
  M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
  M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
  M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
];
export function m3Mul(A, B) {
  const C = m3Zero();
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
  return C;
}
export const m3Transpose = (M) => [
  [M[0][0], M[1][0], M[2][0]],
  [M[0][1], M[1][1], M[2][1]],
  [M[0][2], M[1][2], M[2][2]],
];
export function m3Add(A, B) {
  return A.map((r, i) => r.map((x, j) => x + B[i][j]));
}
export function m3Scale(A, s) {
  return A.map((r) => r.map((x) => x * s));
}
export function m3Det(M) {
  return (
    M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) -
    M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
    M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0])
  );
}
export function m3Inverse(M) {
  const d = m3Det(M);
  if (Math.abs(d) < 1e-15) throw new Error('m3Inverse: singular matrix');
  const id = 1 / d;
  return [
    [
      (M[1][1] * M[2][2] - M[1][2] * M[2][1]) * id,
      (M[0][2] * M[2][1] - M[0][1] * M[2][2]) * id,
      (M[0][1] * M[1][2] - M[0][2] * M[1][1]) * id,
    ],
    [
      (M[1][2] * M[2][0] - M[1][0] * M[2][2]) * id,
      (M[0][0] * M[2][2] - M[0][2] * M[2][0]) * id,
      (M[0][2] * M[1][0] - M[0][0] * M[1][2]) * id,
    ],
    [
      (M[1][0] * M[2][1] - M[1][1] * M[2][0]) * id,
      (M[0][1] * M[2][0] - M[0][0] * M[2][1]) * id,
      (M[0][0] * M[1][1] - M[0][1] * M[1][0]) * id,
    ],
  ];
}
/** Skew-symmetric (cross-product) matrix of v. */
export const m3Skew = (v) => [
  [0, -v[2], v[1]],
  [v[2], 0, -v[0]],
  [-v[1], v[0], 0],
];

// ---------------------------------------------------------------- general dense linear algebra (small n)
/** Matrix (array of rows) times vector. */
export function matVec(A, x) {
  const m = A.length, out = new Array(m);
  for (let i = 0; i < m; i++) {
    let s = 0;
    const r = A[i];
    for (let j = 0; j < r.length; j++) s += r[j] * x[j];
    out[i] = s;
  }
  return out;
}
export function matMul(A, B) {
  const m = A.length, n = B[0].length, k = B.length;
  const C = Array.from({ length: m }, () => new Array(n).fill(0));
  for (let i = 0; i < m; i++)
    for (let p = 0; p < k; p++) {
      const a = A[i][p];
      if (a === 0) continue;
      for (let j = 0; j < n; j++) C[i][j] += a * B[p][j];
    }
  return C;
}
export function matTranspose(A) {
  const m = A.length, n = A[0].length;
  const T = Array.from({ length: n }, () => new Array(m));
  for (let i = 0; i < m; i++) for (let j = 0; j < n; j++) T[j][i] = A[i][j];
  return T;
}
/** Solve A x = b (square) by Gaussian elimination with partial pivoting. Returns null if singular. */
export function solveLinear(A, b) {
  const n = A.length;
  const M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let piv = c, best = Math.abs(M[c][c]);
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > best) { best = Math.abs(M[r][c]); piv = r; }
    if (best < 1e-14) return null;
    if (piv !== c) [M[c], M[piv]] = [M[piv], M[c]];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      if (f === 0) continue;
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}
/** Least-squares solution of A x ~= b via normal equations with Tikhonov damping. */
export function lstsq(A, b, damping = 1e-9) {
  const At = matTranspose(A);
  const AtA = matMul(At, A);
  for (let i = 0; i < AtA.length; i++) AtA[i][i] += damping;
  return solveLinear(AtA, matVec(At, b));
}

// ---------------------------------------------------------------- interpolation
/** Linear interpolation in a monotonically increasing table xs -> ys (clamped at ends). */
export function interp1(xs, ys, x) {
  const n = xs.length;
  if (x <= xs[0]) return ys[0];
  if (x >= xs[n - 1]) return ys[n - 1];
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (xs[mid] <= x) lo = mid; else hi = mid;
  }
  const t = (x - xs[lo]) / (xs[hi] - xs[lo]);
  return ys[lo] + (ys[hi] - ys[lo]) * t;
}
