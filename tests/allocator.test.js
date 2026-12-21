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
  const zeroCols = opts.zeroCols ?? true;
  for (let j = 0; j < m; j++) if (r.next() < 0.08 && zeroCols) for (let i = 0; i < k; i++) B[i][j] = 0;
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
    // no zero columns here: B must have full row rank k for B u = v to be attainable
    const prob = randomProblem(r, m, { gammas: [1e10], zeroCols: false });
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
  assert.ok(Math.abs(res.u[2] - 0.25) < 1e-14, `u2 = ${res.u[2]}`); // zero column: only the Wu term acts → ud (to rounding)
  assert.equal(res.u[4], -1); // zero column with ud outside bounds → clipped to the bound
  assert.ok(res.saturated[4] && !res.saturated[2]);
  assert.ok(kktViolation(prob, res.u) < 1e-10);
  // Wu = 0 on a zero column: actuator is completely undetermined; must stay finite (warm-start value)
  const prob2 = { ...prob, Wu: [1, 1, 0, 1, 0], u0: [0, 0, 0.4, 0, 0.1] };
  const res2 = wlsAlloc(prob2);
  assert.ok(res2.u.every(Number.isFinite));
  assert.ok(Math.abs(res2.u[2] - 0.4) < 1e-14 && Math.abs(res2.u[4] - 0.1) < 1e-14);
  // ...and the OTHER actuators must still be optimal. (Regression: an unpivoted QR skipped the zero
  // column's row of R and returned a non-minimising step for the later columns with converged = true,
  // J = 12.6 instead of 0.936.) Reference: the same problem with the two dead columns removed.
  assert.ok(kktViolation(prob2, res2.u) < 1e-10, `KKT ${kktViolation(prob2, res2.u)}`);
  const sub = { B: B.map((row) => [row[0], row[1], row[3]]), v: prob.v, Wv: prob.Wv, Wu: [1, 1, 1], ud: [0, 0, 0], umin: [-1, -1, -1], umax: [1, 1, 1], gamma: 1e4 };
  const resSub = wlsAlloc(sub);
  assert.ok(maxAbsDiff([res2.u[0], res2.u[1], res2.u[3]], resSub.u) < 1e-12);
  assert.ok(Math.abs(res2.cost - resSub.cost) < 1e-12 * (1 + resSub.cost));
  // all-zero B: u = clamp(ud) (to rounding: the unattainable B-rows carry residuals of ~1e3 that the
  // Householder reflectors mix with the O(1) Wu rows, so allow a few hundred ulp)
  const res3 = wlsAlloc({ ...prob, B: B.map((row) => row.map(() => 0)) });
  assert.ok(maxAbsDiff(res3.u, [0, 0, 0.25, 0, -1]) < 1e-12, `${Array.from(res3.u)}`);
  assert.equal(res3.u[4], -1);
});

test('rank-deficient A (Wu = 0 on zero / duplicated / dependent columns): KKT-optimal, cost ≤ brute force', () => {
  // With Wu_j = 0 the stacked matrix [√γWvB; Wu] loses rank whenever B's column j is zero or a
  // combination of other free columns; the QP is then convex but not strictly convex (u non-unique),
  // so the solver is checked by its KKT certificate and against the brute-force optimal cost.
  const r = createRng(4242);
  let nDef = 0;
  for (let n = 0; n < 150; n++) {
    const m = 3 + (n % 6); // 3..8
    const prob = randomProblem(r, m, { zeroCols: false });
    const nDead = 1 + Math.floor(r.next() * Math.min(3, m - 1));
    for (let q = 0; q < nDead; q++) {
      const j = Math.floor(r.next() * m);
      prob.Wu[j] = 0;
      const kind = n % 3;
      for (let i = 0; i < 6; i++) {
        if (kind === 0) prob.B[i][j] = 0; // dead actuator
        else if (kind === 1) prob.B[i][j] = 1.7 * prob.B[i][(j + 1) % m]; // duplicate (scaled) of a neighbour
        else prob.B[i][j] = prob.B[i][(j + 1) % m] - 0.5 * prob.B[i][(j + 2) % m]; // linear combination
      }
    }
    if (prob.Wu.some((w) => w === 0)) nDef++;
    const res = wlsAlloc(prob);
    assert.ok(res.converged && res.u.every(Number.isFinite), `problem ${n}: converged ${res.converged}`);
    const kkt = kktViolation(prob, res.u);
    assert.ok(kkt < 1e-9, `problem ${n} (m=${m}): KKT violation ${kkt}`);
    const ref = bruteForce(prob);
    assert.ok(res.cost <= ref.J * (1 + 1e-9) + 1e-12, `problem ${n}: cost ${res.cost} > brute force ${ref.J}`);
    // warm start from an arbitrary interior point must reach the same optimal cost
    const u0 = prob.umin.map((lo, j) => lo + (prob.umax[j] - lo) * r.next());
    const res2 = wlsAlloc({ ...prob, u0 });
    assert.ok(Math.abs(res2.cost - res.cost) <= 1e-9 * (1 + res.cost), `problem ${n}: warm ${res2.cost} vs cold ${res.cost}`);
  }
  assert.ok(nDef === 150);
});

test('scratch buffers grow per dimension: a tall problem after a wide one is solved correctly', () => {
  // Regression: capacity was checked on (k+m)·m only, so k = 50, m = 4 after k = 6, m = 14 wrote past
  // the end of the row-vector buffers and returned NaN with converged = true.
  const r = createRng(5);
  wlsAlloc(randomProblem(r, 14));
  for (const [k, m] of [[50, 4], [3, 2], [120, 3], [6, 30]]) {
    const prob = randomProblem(r, m, { k, zeroCols: false });
    const res = wlsAlloc(prob);
    assert.ok(res.converged && res.u.every(Number.isFinite), `k=${k}, m=${m}: ${Array.from(res.u)}`);
    assert.ok(kktViolation(prob, res.u) < 1e-9, `k=${k}, m=${m}: KKT ${kktViolation(prob, res.u)}`);
  }
});

test('infeasible demand on an X-quad: WLS → lexicographic (roll/pitch > thrust > yaw) as priority ratio grows', () => {
  // X-quad, rotor thrust u_i ∈ [0, 10] N, arm 0.25 m, yaw moment coefficient kQ = 0.02 m.
  // rows: [L, M, N, total up-thrust]
  const l = 0.25 / Math.SQRT2, kQ = 0.02;
  const pos = [[l, l], [-l, -l], [l, -l], [-l, l]]; // FR, RL, FL, RR (x fwd, y right)
  const spin = [1, 1, -1, -1];
  const B = [
    pos.map(([, y]) => -y), // L = −y·T  (thrust along −z)
    pos.map(([x]) => x), // M = x·T
    spin.map((s) => -s * kQ), // N = −s·kQ·T
    [1, 1, 1, 1], // total thrust
  ];
  const umin = [0, 0, 0, 0], umax = [10, 10, 10, 10], ud = [7.5, 7.5, 7.5, 7.5];
  // demand: roll 1 N·m, pitch 0, yaw 0.5 N·m, thrust 38 N — infeasible together.
  const v = [1.0, 0, 0.5, 38];
  // Lexicographic reference (exact, by hand): (1) roll & pitch exact; (2) max thrust given (1):
  // total = 2(T2+T3) − 1/l ≤ 40 − 1/l with equality iff T2 = T3 = 10, then pitch ⇒ T1 = T4 = (20 − 1/l)/2;
  // (3) no freedom left for yaw ⇒ N = −kQ(T1+T2−T3−T4) = 0, yaw residual −0.5.
  const T14 = (20 - 1 / l) / 2;
  const uLex = [T14, 10, 10, T14];
  const eThrustLex = 40 - 1 / l - 38; // −3.657 N
  // Soft-weight perturbation theory (Wv = [ρ², ρ², 1, ρ]): trading δF of thrust costs l·δF of roll, so
  // min ρ⁴(l δF)² + ρ²(eF − δF)² ⇒ roll residual ≈ eF/(ρ² l) + O(ρ⁻⁴).
  const dist = [];
  for (const rho of [100, 300, 1000]) {
    const res = wlsAlloc({ B, v, Wv: [rho * rho, rho * rho, 1, rho], Wu: [1, 1, 1, 1], ud, umin, umax, gamma: 1e6 });
    const e = res.residualVec;
    const rollPred = eThrustLex / (rho * rho * l);
    assert.ok(Math.abs(e[0] - rollPred) < 0.03 * Math.abs(rollPred), `ρ=${rho}: roll residual ${e[0]} vs ${rollPred}`);
    assert.ok(Math.abs(e[1]) < 1e-8, `pitch residual ${e[1]}`);
    assert.ok(Math.abs(e[2] + 0.5) < 1e-3, `yaw must be fully sacrificed, residual ${e[2]}`);
    assert.ok(Math.abs(e[3] - eThrustLex) < 0.02, `thrust residual ${e[3]} vs ${eThrustLex}`);
    assert.ok(res.saturated[1] && res.saturated[2] && !res.saturated[0] && !res.saturated[3]);
    dist.push(Math.max(...res.u.map((x, i) => Math.abs(x - uLex[i]))));
  }
  // quadratic convergence to the lexicographic solution: ×10 in ρ ⇒ ÷100 in distance
  const ratio = dist[0] / dist[2];
  assert.ok(ratio > 80 && ratio < 120, `convergence ratio ${ratio}`);
  assert.ok(dist[2] < 1e-4, `distance to lexicographic solution ${dist[2]}`);
  // pseudo-inverse + clipping loses the roll objective (no redistribution after clipping)
  const pv = pinvAlloc({ B, v, Wv: [1e4, 1e4, 1, 100], Wu: [1, 1, 1, 1], ud, umin, umax });
  assert.ok(Math.abs(pv.residualVec[0]) > 0.2, `pinv+clip roll residual ${pv.residualVec[0]}`);
});

test('priority under saturation: analytic soft-constraint optimum, → lexicographic as weight ratio grows', () => {
  // 2 virtual controls, 2 actuators in [−1,1]; demand outside the attainable set:
  // rows exact would need u = [1.4, 0.4] (infeasible, 1.4 > 1).
  // Lexicographic solution: priority row exact with u1 = 1 on its bound, u2 = 0.8 (row 0 first) or
  // u2 = 0 (row 1 first). With finite weights the soft optimum (u1 = 1 active) is, in both cases,
  //   u2 = γ w0²·0.8 / (γ (w0² + w1²) + wu²)     (from ∂J/∂u2 = 0 with ud = 0),
  // so the priority-row residual is 0.8·w_low²/(w_high² + w_low²) + O(wu²/γ).
  const B = [[1, 1], [1, -1]];
  const v = [1.8, 1.0];
  const wu = 1e-3, gamma = 1e6;
  for (const ratio of [100, 1000]) {
    for (const [w0, w1, exactRow] of [[ratio, 1, 0], [1, ratio, 1]]) {
      const res = wlsAlloc({ B, v, Wv: [w0, w1], Wu: [wu, wu], umin: [-1, -1], umax: [1, 1], gamma });
      const u2 = (gamma * w0 * w0 * 0.8) / (gamma * (w0 * w0 + w1 * w1) + wu * wu);
      assert.equal(res.u[0], 1);
      assert.ok(res.saturated[0] && !res.saturated[1]);
      assert.ok(Math.abs(res.u[1] - u2) < 1e-12, `u2 ${res.u[1]} vs analytic ${u2}`);
      const e = res.residualVec;
      const bound = (0.8 * 1.0001) / (ratio * ratio + 1);
      assert.ok(Math.abs(e[exactRow]) <= bound, `priority row ${exactRow} residual ${e[exactRow]} > ${bound}`);
      assert.ok(Math.abs(e[1 - exactRow]) > 0.79, 'low-priority row must absorb the deficit');
    }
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
  // u0 fixed at 0.3 ⇒ u1 + u2 = 1.2, u1 − u2 = 0.5 ⇒ u = [0.3, 0.85, 0.35] (attainable)
  const res = wlsAlloc({ B, v: [1.5, 0.5], umin: [0.3, -1, -1], umax: [0.3, 1, 1], gamma: 1e4 });
  assert.equal(res.u[0], 0.3);
  assert.ok(res.converged && res.saturated[0]);
  assert.ok(Math.abs(res.residualVec[0]) < 1e-3 && Math.abs(res.residualVec[1]) < 1e-3);
  const res2 = wlsAlloc({ B, v: [1.5, 0.5], umin: [0.5, -1, -1], umax: [0.1, 1, 1] });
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
