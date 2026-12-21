// Tests for src/control/allocator.js (Härkegård active-set WLS + pseudo-inverse baseline).
//
// References used here are written independently of the solver:
//   * bruteForce(): exact global optimum by enumerating every working set W ∈ {−1,0,+1}^m
//     (each candidate solved by modified Gram–Schmidt least squares; the optimum is the feasible
//     candidate of least cost). Exact, but O(3^m) — used for m ≤ 8.
//   * pgReference(): FISTA projected gradient (diagonal preconditioning + adaptive restart) to
//     identify the active set, then an exact MGS least-squares polish on the free set and a KKT
//     certificate (primal feasibility, stationarity, multiplier signs). For a strictly convex QP
//     (all Wu > 0) the KKT point is the unique global optimum. Used for m up to 14.
import test from 'node:test';
import assert from 'node:assert/strict';
import { wlsAlloc, wlsCost, pinvAlloc, incrementBounds, normalizeProblem } from '../src/control/allocator.js';
import { createRng } from '../src/core/rng.js';

// ------------------------------------------------------------------ independent reference tools
function stacked(prob) {
  const { B, v, Wv, Wu, ud } = prob;
  const k = v.length, m = prob.umin.length, sg = Math.sqrt(prob.gamma ?? 1e4);
  const A = [], b = [];
  for (let i = 0; i < k; i++) {
    A.push(Array.from({ length: m }, (_, j) => sg * (Wv ? Wv[i] : 1) * B[i][j]));
    b.push(sg * (Wv ? Wv[i] : 1) * v[i]);
  }
  for (let j = 0; j < m; j++) {
    A.push(Array.from({ length: m }, (_, c) => (c === j ? (Wu ? Wu[j] : 1) : 0)));
    b.push((Wu ? Wu[j] : 1) * (ud ? ud[j] : 0));
  }
  return { A, b };
}

/** min ‖A[:,cols] x − r‖ by modified Gram–Schmidt on the augmented matrix [A_F | r] (Björck). */
function mgsLS(A, r, cols) {
  const n = A.length, nf = cols.length;
  const Qc = cols.map((c) => A.map((row) => row[c]));
  const rr = r.slice();
  const R = Array.from({ length: nf }, () => new Array(nf).fill(0));
  const z = new Array(nf).fill(0);
  const ok = new Array(nf).fill(true);
  let maxR = 0;
  for (let j = 0; j < nf; j++) {
    let nrm = 0;
    for (let i = 0; i < n; i++) nrm += Qc[j][i] * Qc[j][i];
    nrm = Math.sqrt(nrm);
    R[j][j] = nrm;
    maxR = Math.max(maxR, nrm);
    if (nrm <= 1e-13 * Math.max(maxR, 1e-300)) { ok[j] = false; continue; }
    for (let i = 0; i < n; i++) Qc[j][i] /= nrm;
    for (let c = j + 1; c < nf; c++) {
      let s = 0;
      for (let i = 0; i < n; i++) s += Qc[j][i] * Qc[c][i];
      R[j][c] = s;
      for (let i = 0; i < n; i++) Qc[c][i] -= s * Qc[j][i];
    }
    let s = 0;
    for (let i = 0; i < n; i++) s += Qc[j][i] * rr[i];
    z[j] = s;
    for (let i = 0; i < n; i++) rr[i] -= s * Qc[j][i];
  }
  const x = new Array(nf).fill(0);
  for (let j = nf - 1; j >= 0; j--) {
    if (!ok[j]) { x[j] = 0; continue; }
    let s = z[j];
    for (let c = j + 1; c < nf; c++) s -= R[j][c] * x[c];
    x[j] = s / R[j][j];
  }
  return x;
}

function residualOf(A, b, u) {
  return b.map((bi, i) => bi - A[i].reduce((s, a, j) => s + a * u[j], 0));
}

/** KKT check. Returns the worst violation (scaled), 0 when u is optimal. */
function kktViolation(prob, u) {
  const { A, b } = stacked(prob);
  const m = u.length;
  const d = residualOf(A, b, u);
  let gScale = 0;
  for (let j = 0; j < m; j++) for (let i = 0; i < A.length; i++) gScale = Math.max(gScale, Math.abs(A[i][j]));
  const bn = Math.hypot(...b) + gScale * Math.hypot(...u) + 1e-12;
  let worst = 0;
  for (let j = 0; j < m; j++) {
    const lo = prob.umin[j], hi = prob.umax[j];
    worst = Math.max(worst, lo - u[j], u[j] - hi); // feasibility
    let g = 0; // g = (Aᵀ d)_j = −½ ∂J/∂u_j
    for (let i = 0; i < A.length; i++) g += A[i][j] * d[i];
    g /= gScale * bn;
    const atLo = u[j] <= lo + 1e-12, atHi = u[j] >= hi - 1e-12;
    if (atLo && atHi) continue;
    if (atHi) worst = Math.max(worst, -g); // need g ≥ 0
    else if (atLo) worst = Math.max(worst, g); // need g ≤ 0
    else worst = Math.max(worst, Math.abs(g));
  }
  return worst;
}

function bruteForce(prob) {
  const { A, b } = stacked(prob);
  const m = prob.umin.length;
  const W = new Array(m).fill(-1);
  let best = null, bestJ = Infinity;
  const total = 3 ** m;
  for (let n = 0; n < total; n++) {
    let t = n;
    for (let j = 0; j < m; j++) { W[j] = (t % 3) - 1; t = Math.floor(t / 3); }
    const u = W.map((w, j) => (w < 0 ? prob.umin[j] : w > 0 ? prob.umax[j] : 0));
    const free = [];
    for (let j = 0; j < m; j++) if (W[j] === 0) free.push(j);
    const r = residualOf(A, b, u);
    const x = free.length ? mgsLS(A, r, free) : [];
    let feas = true;
    free.forEach((j, c) => {
      u[j] = x[c];
      if (u[j] < prob.umin[j] - 1e-10 || u[j] > prob.umax[j] + 1e-10) feas = false;
    });
    if (!feas) continue;
    const J = wlsCost(prob, u);
    if (J < bestJ) { bestJ = J; best = u.slice(); }
  }
  return { u: best, J: bestJ };
}

function pgReference(prob, maxIter = 400000) {
  const { A, b } = stacked(prob);
  const m = prob.umin.length, n = A.length;
  // H = AᵀA, f = Aᵀb ; precondition with D = sqrt(diag H)
  const H = Array.from({ length: m }, (_, i) => Array.from({ length: m }, (_, j) => {
    let s = 0; for (let r = 0; r < n; r++) s += A[r][i] * A[r][j]; return s;
  }));
  const f = Array.from({ length: m }, (_, j) => { let s = 0; for (let r = 0; r < n; r++) s += A[r][j] * b[r]; return s; });
  const D = H.map((row, i) => Math.sqrt(row[i]));
  const Hs = H.map((row, i) => row.map((x, j) => x / (D[i] * D[j])));
  const fs = f.map((x, i) => x / D[i]);
  const lo = prob.umin.map((x, i) => x * D[i]), hi = prob.umax.map((x, i) => x * D[i]);
  // Lipschitz constant by power iteration (+5 % margin)
  let w = new Array(m).fill(1), L = 1;
  for (let it = 0; it < 200; it++) {
    const hw = Hs.map((row) => row.reduce((s, x, j) => s + x * w[j], 0));
    L = Math.hypot(...hw) / Math.hypot(...w);
    w = hw.map((x) => x / L);
  }
  L *= 1.05;
  const proj = (z) => z.map((x, i) => Math.min(Math.max(x, lo[i]), hi[i]));
  const grad = (z) => Hs.map((row, i) => row.reduce((s, x, j) => s + x * z[j], 0) - fs[i]);
  let z = proj(new Array(m).fill(0)), yv = z.slice(), tk = 1;
  const polish = (zz) => {
    // active set from the PG iterate: at a bound and gradient pushing outward
    const uu = zz.map((x, i) => x / D[i]);
    const g = grad(zz);
    const free = [];
    for (let j = 0; j < m; j++) {
      const atLo = zz[j] <= lo[j] + 1e-9 * (1 + Math.abs(lo[j])) && g[j] > 0;
      const atHi = zz[j] >= hi[j] - 1e-9 * (1 + Math.abs(hi[j])) && g[j] < 0;
      if (atLo) uu[j] = prob.umin[j];
      else if (atHi) uu[j] = prob.umax[j];
      else free.push(j);
    }
    const r = residualOf(A, b, uu.map((x, j) => (free.includes(j) ? 0 : x)));
    const x = free.length ? mgsLS(A, r, free) : [];
    free.forEach((j, c) => { uu[j] = x[c]; });
    return uu;
  };
  for (let it = 1; it <= maxIter; it++) {
    const g = grad(yv);
    const zNew = proj(yv.map((x, i) => x - g[i] / L));
    // gradient-based adaptive restart (O'Donoghue & Candès 2015)
    let dotv = 0;
    for (let i = 0; i < m; i++) dotv += (yv[i] - zNew[i]) * (zNew[i] - z[i]);
    const tNew = dotv > 0 ? 1 : (1 + Math.sqrt(1 + 4 * tk * tk)) / 2;
    const beta = dotv > 0 ? 0 : (tk - 1) / tNew;
    yv = zNew.map((x, i) => x + beta * (x - z[i]));
    z = zNew; tk = tNew;
    if (it % 500 === 0) {
      const uu = polish(z);
      if (kktViolation(prob, uu) < 1e-11) return { u: uu, iterations: it };
    }
  }
  return { u: polish(z), iterations: maxIter, failed: true };
}

// ------------------------------------------------------------------ random problems
function logUniform(r, a, b) { return Math.exp(Math.log(a) + (Math.log(b) - Math.log(a)) * r.next()); }

function randomProblem(r, m, opts = {}) {
  const k = opts.k ?? 6;
  const gammas = opts.gammas ?? [1, 1e2, 1e4];
  const gamma = gammas[Math.floor(r.next() * gammas.length)];
  const B = Array.from({ length: k }, () => Array.from({ length: m }, () => r.normal()));
  // occasionally zero columns (actuator without effect) and zero rows (unused virtual control)
  for (let j = 0; j < m; j++) if (r.next() < 0.08) for (let i = 0; i < k; i++) B[i][j] = 0;
  const Wv = Array.from({ length: k }, () => (r.next() < 0.1 ? 0 : logUniform(r, 1, gamma >= 1e4 ? 30 : 100)));
  const Wu = Array.from({ length: m }, () => logUniform(r, 0.3, 3));
  const umin = [], umax = [];
  for (let j = 0; j < m; j++) {
    const lo = r.normal() * 0.5;
    umin.push(lo);
    umax.push(lo + 0.05 + 1.5 * r.next());
  }
  const ud = umin.map((lo, j) => (r.next() < 0.3 ? 0 : lo + (umax[j] - lo) * (r.next() * 1.4 - 0.2)));
  const scale = [0.1, 1, 4][Math.floor(r.next() * 3)];
  const v = Array.from({ length: k }, () => r.normal() * scale);
  return { B, v, Wv, Wu, ud, umin, umax, gamma };
}

const maxAbsDiff = (a, b) => a.reduce((s, x, i) => Math.max(s, Math.abs(x - b[i])), 0);

// ------------------------------------------------------------------ tests
test('unconstrained WLS equals the closed-form normal-equation solution', () => {
  const r = createRng(11);
  for (let n = 0; n < 30; n++) {
    const m = 3 + Math.floor(r.next() * 10);
    const prob = randomProblem(r, m, { gammas: [1, 1e2] });
    prob.umin = prob.umin.map(() => -1e6); prob.umax = prob.umax.map(() => 1e6);
    const res = wlsAlloc(prob);
    assert.ok(res.converged);
    assert.ok(res.saturated.every((s) => !s));
    // closed form: (γ BᵀWv²B + Wu²) u = γ BᵀWv² v + Wu² ud  (solved with MGS on the stacked system)
    const { A, b } = stacked(prob);
    const uRef = mgsLS(A, b, [...Array(m).keys()]);
    assert.ok(maxAbsDiff(res.u, uRef) < 1e-9, `diff ${maxAbsDiff(res.u, uRef)}`);
  }
});

test('large gamma, unsaturated: B u = v to 1e-9 and u → weighted minimum-norm (pinv) solution', () => {
  const r = createRng(12);
  for (let n = 0; n < 40; n++) {
    const m = 6 + Math.floor(r.next() * 9); // m ≥ k: Bu = v solvable
    const prob = randomProblem(r, m, { gammas: [1e10] });
    prob.Wv = prob.Wv.map(() => 1 + 9 * r.next());
    prob.umin = prob.umin.map(() => -1e3); prob.umax = prob.umax.map(() => 1e3);
    const res = wlsAlloc(prob);
    const scale = Math.max(1, ...prob.v.map(Math.abs));
    assert.ok(res.residual < 1e-9 * scale, `residual ${res.residual}`);
    const pv = pinvAlloc(prob);
    assert.ok(maxAbsDiff(res.u, pv.u) < 1e-6, `wls vs pinv ${maxAbsDiff(res.u, pv.u)}`);
  }
});

test('exact brute-force enumeration reference (m ≤ 8): wlsAlloc matches to 1e-6 in u and 1e-9 rel. in J', () => {
  const r = createRng(2024);
  let worst = 0, nSat = 0;
  const N = 70;
  for (let n = 0; n < N; n++) {
    const m = 2 + (n % 7); // 2..8
    const prob = randomProblem(r, m);
    const res = wlsAlloc(prob);
    const ref = bruteForce(prob);
    assert.ok(res.converged, 'not converged');
    const diff = maxAbsDiff(res.u, ref.u);
    worst = Math.max(worst, diff);
    if (res.saturated.some(Boolean)) nSat++;
    assert.ok(diff < 1e-6, `problem ${n}: |u - u_bf| = ${diff}`);
    assert.ok(res.cost <= ref.J * (1 + 1e-9) + 1e-12, `cost ${res.cost} > ${ref.J}`);
  }
  assert.ok(nSat > N / 3, `too few saturated problems in the sample (${nSat})`);
  console.log(`    brute force: ${N} problems, ${nSat} with active bounds, worst |Δu| = ${worst.toExponential(2)}`);
});

test('projected-gradient reference on 240 random problems (k=6, m=2..14): match to 1e-6, KKT certificate', () => {
  const r = createRng(777);
  let worst = 0, worstKkt = 0, nSat = 0, nInfeas = 0, itSum = 0;
  const N = 240;
  for (let n = 0; n < N; n++) {
    const m = 2 + (n % 13); // 2..14
    const prob = randomProblem(r, m);
    const res = wlsAlloc(prob);
    assert.ok(res.converged, `problem ${n} not converged in ${res.iterations}`);
    itSum += res.iterations;
    const kkt = kktViolation(prob, res.u);
    worstKkt = Math.max(worstKkt, kkt);
    assert.ok(kkt < 1e-10, `problem ${n}: KKT violation ${kkt}`);
    const ref = pgReference(prob);
    assert.ok(!ref.failed, `reference failed on problem ${n}`);
    const diff = maxAbsDiff(res.u, ref.u);
    worst = Math.max(worst, diff);
    assert.ok(diff < 1e-6, `problem ${n} (m=${m}, γ=${prob.gamma}): |u - u_ref| = ${diff}`);
    if (res.saturated.some(Boolean)) nSat++;
    if (res.residual > 1e-3) nInfeas++;
  }
  assert.ok(nSat > N / 3 && nInfeas > N / 5, `sample not diverse: sat ${nSat}, infeasible ${nInfeas}`);
  console.log(`    PG reference: ${N} problems, ${nSat} saturated, ${nInfeas} with ‖Bu−v‖>1e-3, ` +
    `worst |Δu| = ${worst.toExponential(2)}, worst KKT = ${worstKkt.toExponential(2)}, mean iters (cold) = ${(itSum / N).toFixed(2)}`);
});

test('realistic INDI weights (γ=1e4, Wv up to 1000): KKT optimal on 300 random problems', () => {
  const r = createRng(99);
  for (let n = 0; n < 300; n++) {
    const m = 4 + (n % 11);
    const prob = randomProblem(r, m, { gammas: [1e4] });
    prob.Wv = [1000, 1000, 1, 100, 10, 0].map((w) => w * (0.5 + r.next()));
    const res = wlsAlloc(prob);
    assert.ok(res.converged);
    const kkt = kktViolation(prob, res.u);
    assert.ok(kkt < 1e-9, `KKT violation ${kkt}`);
    for (let j = 0; j < m; j++) assert.ok(res.u[j] >= prob.umin[j] && res.u[j] <= prob.umax[j]);
  }
});

test('zero columns / rank-deficient B: unused actuators go to their preferred value, no NaN', () => {
  const B = [
    [1, -1, 0, 0.5, 0],
    [1, 1, 0, -0.5, 0],
    [0.1, -0.1, 0, 0, 0],
  ];
  const prob = { B, v: [0.3, 0.8, 0.0], Wv: [10, 10, 1], Wu: [1, 1, 2, 1, 1], ud: [0, 0, 0.25, 0, -3],
    umin: [-1, -1, -1, -1, -1], umax: [1, 1, 1, 1, 1], gamma: 1e4 };
  const res = wlsAlloc(prob);
  assert.ok(res.u.every(Number.isFinite));
  assert.equal(res.u[2], 0.25); // zero column: only the Wu term acts → exactly ud
  assert.equal(res.u[4], -1); // zero column with ud outside bounds → clipped to the bound
  assert.ok(res.saturated[4] && !res.saturated[2]);
  assert.ok(kktViolation(prob, res.u) < 1e-10);
  // Wu = 0 on a zero column: actuator is completely undetermined; must stay finite (warm-start value)
  const res2 = wlsAlloc({ ...prob, Wu: [1, 1, 0, 1, 0], u0: [0, 0, 0.4, 0, 0.1] });
  assert.ok(res2.u.every(Number.isFinite));
  assert.equal(res2.u[2], 0.4);
  assert.equal(res2.u[4], 0.1);
  // all-zero B: u = clamp(ud)
  const res3 = wlsAlloc({ ...prob, B: B.map((row) => row.map(() => 0)) });
  assert.deepEqual(Array.from(res3.u), [0, 0, 0.25, 0, -1]);
});

test('infeasible demand: priority weights give lexicographic saturation (roll/pitch > thrust > yaw)', () => {
  // X-quad, rotor thrust u_i ∈ [0, 10] N, arm 0.25 m, yaw moment coefficient kQ = 0.02 m.
  // rows: [L, M, N, Fz(up thrust)]
  const l = 0.25 / Math.SQRT2, kQ = 0.02;
  const pos = [[l, l], [-l, -l], [l, -l], [-l, l]]; // FR, RL, FL, RR (x fwd, y right)
  const spin = [1, 1, -1, -1];
  const B = [
    pos.map(([, y]) => -y), // L = −y·T  (thrust along −z)
    pos.map(([x]) => x), // M = x·T
    spin.map((s) => -s * kQ), // N = −s·kQ·T
    [1, 1, 1, 1], // total thrust
  ];
  const umin = [0, 0, 0, 0], umax = [10, 10, 10, 10];
  const Wv = [1000, 1000, 1, 100];
  // demand: hover-ish thrust 30 N, large roll 4 N·m, yaw 0.5 N·m (infeasible together)
  const v = [4, 0, 0.5, 30];
  const res = wlsAlloc({ B, v, Wv, Wu: [1, 1, 1, 1], ud: [7.5, 7.5, 7.5, 7.5], umin, umax, gamma: 1e4 });
  const e = res.residualVec;
  // roll & pitch: attainable → satisfied up to the soft-constraint level
  assert.ok(Math.abs(e[0]) < 1e-3 && Math.abs(e[1]) < 1e-3, `roll/pitch residual ${e[0]}, ${e[1]}`);
  // max roll with thrust 30 N: 4 N·m needs ΔT = 4/(2·2·l·...) — check thrust row is next priority:
  // relative (weighted) errors must be ordered |Wv e|: roll,pitch ≪ thrust; yaw gives way most.
  assert.ok(Math.abs(e[2]) / 0.5 > 0.5, `yaw should be mostly sacrificed, residual ${e[2]}`);
  assert.ok(Math.abs(e[3]) < 0.05 * 30, `thrust residual ${e[3]}`);
  assert.ok(res.saturated.some(Boolean));
  // Lexicographic reference: (1) roll+pitch exactly; (2) thrust as close as possible given (1);
  // (3) yaw with the remaining freedom. With 4 rotors, (1)+(2) leaves 1 DOF for yaw within bounds.
  // Brute-force check: no feasible u achieves |e_roll|,|e_pitch| ≤ 1e-3 with smaller |e_thrust|.
  const rr = createRng(5);
  let bestThrustErr = Infinity;
  for (let n = 0; n < 200000; n++) {
    const uu = umin.map((lo, j) => lo + (umax[j] - lo) * rr.next());
    // project onto roll/pitch constraints in the (T1..T4) space using the exact affine structure
    const ev = B.map((row, i) => row.reduce((s, x, j) => s + x * uu[j], 0) - v[i]);
    if (Math.abs(ev[0]) < 0.05 && Math.abs(ev[1]) < 0.05) bestThrustErr = Math.min(bestThrustErr, Math.abs(ev[3]));
  }
  assert.ok(Math.abs(e[3]) <= bestThrustErr + 0.2, `WLS thrust error ${e[3]} vs sampled best ${bestThrustErr}`);
  // pseudo-inverse + clipping loses the roll objective
  const pv = pinvAlloc({ B, v, Wv, Wu: [1, 1, 1, 1], ud: [7.5, 7.5, 7.5, 7.5], umin, umax });
  assert.ok(Math.abs(pv.residualVec[0]) > 10 * Math.abs(e[0]), 'pinv+clip should violate the roll demand more');
});

test('priority under saturation: high-weight row exact, low-weight row absorbs the deficit', () => {
  // 2 virtual controls, 2 actuators in [−1,1]; demand outside the attainable set
  const B = [[1, 1], [1, -1]];
  const v = [1.8, 1.0]; // u = [1.4, 0.4] would be needed for row1+row2 → infeasible (1.4 > 1)
  for (const [w1, w2, exactRow] of [[100, 1, 0], [1, 100, 1]]) {
    const res = wlsAlloc({ B, v, Wv: [w1, w2], Wu: [1e-3, 1e-3], umin: [-1, -1], umax: [1, 1], gamma: 1e6 });
    const e = res.residualVec;
    assert.ok(Math.abs(e[exactRow]) < 1e-6, `row ${exactRow} residual ${e[exactRow]}`);
    assert.ok(Math.abs(e[1 - exactRow]) > 0.1);
  }
});

test('warm start: identical solutions with fewer iterations along a slowly varying demand', () => {
  const r = createRng(31);
  const m = 10, k = 6;
  const base = randomProblem(r, m, { gammas: [1e4] });
  base.Wv = [100, 100, 3, 30, 10, 10];
  let prev = null, itWarm = 0, itCold = 0;
  const N = 600;
  for (let n = 0; n < N; n++) {
    const t = n * 0.01;
    const v = Array.from({ length: k }, (_, i) => 2.5 * Math.sin(t * (1 + 0.3 * i) + i));
    const prob = { ...base, v };
    const cold = wlsAlloc(prob);
    const warm = wlsAlloc({ ...prob, u0: prev ? prev.u : undefined, W0: prev ? prev.W : undefined });
    assert.ok(cold.converged && warm.converged);
    assert.ok(maxAbsDiff(cold.u, warm.u) < 1e-9, `warm/cold mismatch ${maxAbsDiff(cold.u, warm.u)}`);
    itWarm += warm.iterations; itCold += cold.iterations;
    prev = warm;
  }
  console.log(`    mean iterations: cold ${(itCold / N).toFixed(2)}, warm ${(itWarm / N).toFixed(2)}`);
  assert.ok(itWarm < 0.6 * itCold, `warm start not effective: ${itWarm} vs ${itCold}`);
  assert.ok(itWarm / N < 2.0);
});

test('degenerate boxes: fixed actuator (umin = umax) and inverted bounds are handled', () => {
  const B = [[1, 1, 1], [0, 1, -1]];
  const res = wlsAlloc({ B, v: [2, 0.5], umin: [0.3, -1, -1], umax: [0.3, 1, 1], gamma: 1e4 });
  assert.equal(res.u[0], 0.3);
  assert.ok(res.converged && res.saturated[0]);
  assert.ok(Math.abs(res.residualVec[0]) < 1e-3 && Math.abs(res.residualVec[1]) < 1e-3);
  const res2 = wlsAlloc({ B, v: [2, 0.5], umin: [0.5, -1, -1], umax: [0.1, 1, 1] });
  assert.ok(Math.abs(res2.u[0] - 0.3) < 1e-15 && res2.converged);
});

test('normalizeProblem is a pure re-parametrisation (same optimum)', () => {
  const r = createRng(8);
  for (let n = 0; n < 40; n++) {
    const prob = randomProblem(r, 8);
    // mix of units: actuators 0..3 in "newtons" (×20), others in radians
    for (let j = 0; j < 4; j++) {
      prob.umin[j] *= 20; prob.umax[j] *= 20; prob.ud[j] *= 20; prob.Wu[j] /= 20;
      for (let i = 0; i < 6; i++) prob.B[i][j] /= 20;
    }
    const a = wlsAlloc(prob);
    const nz = normalizeProblem(prob);
    const bsol = nz.denormalize(wlsAlloc(nz.prob).u);
    assert.ok(maxAbsDiff(a.u, bsol) < 1e-7 * 20, `diff ${maxAbsDiff(a.u, bsol)}`);
  }
});

test('incrementBounds: rate and position limits for INDI increments', () => {
  const ib = incrementBounds([0.5, 0.0, 1.2], [0, 0, 0], [1, 1, 1], [0.6, 0.2, 0.5], [2, 2, 2], 0.01);
  assert.deepEqual(Array.from(ib.umin), [-0.02, 0, -0.02]); // uf above umax → must come down at full rate
  assert.deepEqual(Array.from(ib.umax), [0.02, 0.02, -0.02]);
  assert.ok(Math.abs(ib.ud[0] - 0.1) < 1e-15 && Math.abs(ib.ud[2] + 0.7) < 1e-15);
  const nb = incrementBounds([0.5], [0], [1]);
  assert.deepEqual([nb.umin[0], nb.umax[0]], [-0.5, 0.5]);
});

test('performance: k=6, m=14 warm-started solves are fast enough for a 250 Hz loop', () => {
  const r = createRng(1);
  const prob = randomProblem(r, 14, { gammas: [1e4] });
  let prev = null;
  const t0 = performance.now();
  const N = 5000;
  for (let n = 0; n < N; n++) {
    const v = prob.v.map((x, i) => x + 0.5 * Math.sin(n * 0.01 + i));
    prev = wlsAlloc({ ...prob, v, u0: prev?.u, W0: prev?.W });
  }
  const perSolve = (performance.now() - t0) / N;
  console.log(`    ${(perSolve * 1000).toFixed(1)} µs per warm-started solve (k=6, m=14)`);
  assert.ok(perSolve < 0.2, `too slow: ${perSolve} ms`);
});
