// Control allocation: weighted-least-squares (WLS) active-set solver and a pseudo-inverse reference.
//
// PROBLEM (SPEC §4.1). Given the control-effectiveness matrix B (k×m, rows = virtual controls,
// columns = actuators), a desired virtual-control vector v (k), diagonal priority weights Wv (k),
// diagonal actuator weights Wu (m), preferred actuator values ud (m) and box limits umin ≤ u ≤ umax,
//
//     minimise   J(u) = ‖Wu (u − ud)‖² + γ ‖Wv (B u − v)‖²      subject to  umin ≤ u ≤ umax.
//
// Written as one least-squares problem  J = ‖A u − b‖²  with
//
//     A = [ √γ·Wv·B ]  ((k+m)×m),     b = [ √γ·Wv·v ]
//         [   Wu    ]                     [  Wu·ud  ]
//
// ALGORITHM. Primal active-set method of Härkegård (2002) ("Efficient active set algorithms for
// solving constrained least squares problems in aircraft control allocation", IEEE CDC; QCAT
// wls_alloc.m; Paparazzi sw/airborne/math/wls/wls_alloc.c). The working set W_i ∈ {−1, 0, +1}
// marks actuators held at their lower bound, free, or held at their upper bound. Each iteration:
//
//   1. d = b − A u (kept up to date incrementally).
//   2. Solve the equality-constrained sub-problem on the free set F:  p_F = argmin ‖A_F p − d‖
//      (column-pivoted Householder QR of A_F — rank-revealing, so a zero or dependent column with
//      Wu = 0 gets p = 0 and the step is still a true minimiser; numerically better than normal
//      equations, whose condition number is cond(A)² ≈ γ·Wv²·σ(B)²/Wu², easily 1e10 for the
//      weights used in INDI allocators).
//   3. If u + p is feasible: take the full step and compute the Lagrange multipliers of the
//      bounded actuators  λ_i = W_i·(Aᵀ d)_i. (∂J/∂u_i = −2(Aᵀd)_i, so an actuator at its upper bound
//      is optimal iff (Aᵀd)_i ≥ 0, at its lower bound iff (Aᵀd)_i ≤ 0, i.e. λ_i ≥ 0.) If all λ ≥ 0 the
//      KKT conditions hold and, J being convex, u is the global optimum (unique when all Wu_i > 0).
//      Otherwise release the bound with the most negative λ (QCAT rule; guarantees finite
//      termination — Paparazzi releases all negative ones).
//   4. Otherwise step to the first bound hit, α = min_i (bound_i − u_i)/p_i, and add it to W.
//
// Warm start: pass the previous solution u0 (and optionally its working set W0) — in an INDI loop
// running at 250 Hz the active set rarely changes, so 1–2 iterations are typical.
// Actuators with umax − umin ≈ 0 are treated as fixed (never released) — this avoids the
// release/re-block cycle a degenerate box would otherwise cause.
//
// Weight selection (research note 03 §3.3): γ·min(Wv)²·σ_min(B)² ≥ 1e2…1e4·max(Wu)² makes the
// secondary objective negligible while the primary (Bu = v) is feasible; ratios of 10–1000 between
// priority levels in Wv give near-lexicographic behaviour under saturation (Smeur, Höppener,
// De Wagter, IMAV 2017: roll = pitch > thrust > yaw).
//
// INCREMENTAL USE (INDI): solve for Δu with umin = max(u_min − u_f, −rate·dt),
// umax = min(u_max − u_f, rate·dt), ud = u_pref − u_f; see `incrementBounds`.
//
// Units: whatever the caller uses; B must be consistent with them. `normalizeProblem` rescales
// actuators to similar magnitudes (pure re-parametrisation — the optimum is unchanged) which helps
// conditioning when mixing newtons and radians.

const EPS = 2.220446049250313e-16;

// Module-level scratch (JS is single-threaded; wlsAlloc is not re-entrant). Each buffer family is
// sized independently: the (k+m)×m matrices, the (k+m)-vectors and the m-vectors (a later call with
// more rows but fewer actuators than an earlier one must still find room for its row vectors).
let _capA = 0, _capV = 0, _capM = 0;
let A, Q, b, d, y, u, p, z, diag, W, fixed, freeIdx, perm;
function ensureScratch(nr, m) {
  if (nr * m > _capA) {
    _capA = Math.max(nr * m, 2 * _capA, 320);
    A = new Float64Array(_capA);
    Q = new Float64Array(_capA);
  }
  if (nr > _capV) {
    _capV = Math.max(nr, 2 * _capV, 32);
    b = new Float64Array(_capV);
    d = new Float64Array(_capV);
    y = new Float64Array(_capV);
  }
  if (m > _capM) {
    _capM = Math.max(m, 2 * _capM, 16);
    u = new Float64Array(_capM);
    p = new Float64Array(_capM);
    z = new Float64Array(_capM);
    diag = new Float64Array(_capM);
    W = new Int8Array(_capM);
    fixed = new Uint8Array(_capM);
    freeIdx = new Int32Array(_capM);
    perm = new Int32Array(_capM);
  }
}

/**
 * Least squares  min ‖Q p − y‖  for the nr×nf column-major matrix stored in Q (destroyed) and
 * right-hand side y (destroyed), by Householder QR WITH COLUMN PIVOTING (Businger & Golub 1965;
 * Golub & Van Loan §5.4.1). At step j the remaining column of largest norm (rows j..nr−1) is moved
 * to position j, so |R_00| ≥ |R_11| ≥ … and the numerical rank r is the first j with
 * |R_jj| ≤ 1e-13·|R_00|. The leading r×r triangle is solved and the r..nf−1 (dependent) columns get
 * p = 0 — the "basic" least-squares solution, which is a true minimiser of ‖Q p − y‖.
 * (Without pivoting, a zero or dependent column — possible when the corresponding Wu = 0 — leaves a
 * row of R unused and back-substitution then returns a NON-minimising p for the later columns.)
 * With all Wu_j > 0 the matrix [√γWvB; Wu] has full column rank and r = nf always.
 * Writes p[0..nf-1] in the caller's column order.
 */
function householderLS(nr, nf) {
  for (let c = 0; c < nf; c++) perm[c] = c;
  let rank = nf, r00 = 0;
  for (let j = 0; j < nf; j++) {
    // pivot: remaining column with the largest norm over rows j..nr−1
    let piv = j, best = -1;
    for (let c = j; c < nf; c++) {
      const cc = c * nr;
      let s2 = 0;
      for (let i = j; i < nr; i++) s2 += Q[cc + i] * Q[cc + i];
      if (s2 > best) { best = s2; piv = c; }
    }
    const nrm = Math.sqrt(best);
    if (j === 0) r00 = nrm;
    if (!(nrm > 1e-13 * r00)) { rank = j; break; } // also catches an all-zero matrix
    const cj = j * nr;
    if (piv !== j) {
      const cp = piv * nr;
      for (let i = 0; i < nr; i++) { const t = Q[cj + i]; Q[cj + i] = Q[cp + i]; Q[cp + i] = t; }
      const t = perm[j]; perm[j] = perm[piv]; perm[piv] = t;
    }
    const x0 = Q[cj + j];
    const alpha = x0 > 0 ? -nrm : nrm;
    const v0 = x0 - alpha;
    Q[cj + j] = v0;
    const beta = 2 / (best - x0 * x0 + v0 * v0); // ‖v‖² = 2‖x‖(‖x‖ + |x0|) > 0
    diag[j] = alpha;
    for (let c = j + 1; c < nf; c++) {
      const cc = c * nr;
      let s = 0;
      for (let i = j; i < nr; i++) s += Q[cj + i] * Q[cc + i];
      s *= beta;
      if (s !== 0) for (let i = j; i < nr; i++) Q[cc + i] -= s * Q[cj + i];
    }
    let s = 0;
    for (let i = j; i < nr; i++) s += Q[cj + i] * y[i];
    s *= beta;
    for (let i = j; i < nr; i++) y[i] -= s * Q[cj + i];
  }
  for (let r = nf - 1; r >= rank; r--) z[r] = 0;
  for (let r = rank - 1; r >= 0; r--) {
    let s = y[r];
    for (let c = r + 1; c < rank; c++) s -= Q[c * nr + r] * z[c];
    z[r] = s / diag[r];
  }
  for (let c = 0; c < nf; c++) p[perm[c]] = z[c];
}

/**
 * Härkegård active-set WLS control allocation (SPEC §4.1).
 * @param {object} prob
 * @param {ArrayLike<number>[]} prob.B   k rows × m columns
 * @param {ArrayLike<number>} prob.v      k desired virtual controls (increments in INDI use)
 * @param {ArrayLike<number>} [prob.Wv]   k priority weights (default 1)
 * @param {ArrayLike<number>} [prob.Wu]   m actuator weights (default 1; should be > 0 for uniqueness)
 * @param {ArrayLike<number>} [prob.ud]   m preferred actuator values (default 0)
 * @param {ArrayLike<number>} prob.umin   m lower bounds
 * @param {ArrayLike<number>} prob.umax   m upper bounds
 * @param {number} [prob.gamma=1e4]       weight of the primary objective
 * @param {ArrayLike<number>} [prob.u0]   warm start (clipped to bounds; default mid-range)
 * @param {ArrayLike<number>} [prob.W0]   warm-start working set (−1/0/+1), e.g. previous result.W
 * @param {number} [prob.maxIter=100]
 * @returns {{u: Float64Array, iterations: number, saturated: boolean[], residual: number,
 *            residualVec: Float64Array, converged: boolean, W: Int8Array, cost: number}}
 *   residual = ‖B u − v‖₂ (unweighted), residualVec = B u − v, cost = J(u).
 */
export function wlsAlloc(prob) {
  const { B, v, Wv, Wu, ud, umin, umax, u0, W0 } = prob;
  const gamma = prob.gamma ?? 1e4;
  const maxIter = prob.maxIter ?? 100;
  const k = v.length, m = umin.length;
  const nr = k + m;
  ensureScratch(nr, m);
  const sg = Math.sqrt(gamma);

  // ---- assemble A (column-major) and b
  let maxCol = 0;
  for (let j = 0; j < m; j++) {
    const cj = j * nr;
    let n2 = 0;
    for (let i = 0; i < k; i++) {
      const a = sg * (Wv ? Wv[i] : 1) * B[i][j];
      A[cj + i] = a;
      n2 += a * a;
    }
    for (let i = 0; i < m; i++) A[cj + k + i] = 0;
    const wu = Wu ? Wu[j] : 1;
    A[cj + k + j] = wu;
    n2 += wu * wu;
    if (n2 > maxCol) maxCol = n2;
  }
  maxCol = Math.sqrt(maxCol);
  let normB = 0;
  for (let i = 0; i < k; i++) { b[i] = sg * (Wv ? Wv[i] : 1) * v[i]; normB += b[i] * b[i]; }
  for (let j = 0; j < m; j++) { b[k + j] = (Wu ? Wu[j] : 1) * (ud ? ud[j] : 0); normB += b[k + j] * b[k + j]; }
  normB = Math.sqrt(normB);

  // ---- initial point and working set
  let normU = 0;
  for (let j = 0; j < m; j++) {
    let lo = umin[j], hi = umax[j];
    if (lo > hi) { const mid = 0.5 * (lo + hi); lo = hi = mid; }
    fixed[j] = hi - lo <= 1e-12 * Math.max(1, Math.abs(lo), Math.abs(hi)) ? 1 : 0;
    let uj = u0 ? u0[j] : 0.5 * (lo + hi);
    if (!(uj >= lo)) uj = lo; // also catches NaN
    if (uj > hi) uj = hi;
    let wj = 0;
    if (fixed[j]) { wj = 1; uj = lo; }
    else if (W0 && W0[j] > 0) { wj = 1; uj = hi; }
    else if (W0 && W0[j] < 0) { wj = -1; uj = lo; }
    else if (W0) { wj = 0; }
    else wj = uj >= hi ? 1 : uj <= lo ? -1 : 0;
    W[j] = wj;
    u[j] = uj;
    normU += uj * uj;
  }
  normU = Math.sqrt(normU);
  for (let i = 0; i < nr; i++) d[i] = b[i];
  for (let j = 0; j < m; j++) {
    const uj = u[j];
    if (uj === 0) continue;
    const cj = j * nr;
    for (let i = 0; i < nr; i++) d[i] -= A[cj + i] * uj;
  }
  // multiplier tolerance ~ rounding level of Aᵀd
  const tolLam = 1e3 * EPS * maxCol * (normB + maxCol * normU + 1e-300);

  const lo = (j) => (umin[j] > umax[j] ? 0.5 * (umin[j] + umax[j]) : umin[j]);
  const hi = (j) => (umin[j] > umax[j] ? 0.5 * (umin[j] + umax[j]) : umax[j]);

  let iter = 0, converged = false;
  while (iter < maxIter) {
    iter++;
    let nf = 0;
    for (let j = 0; j < m; j++) if (W[j] === 0) freeIdx[nf++] = j;

    let feasible = true;
    if (nf > 0) {
      for (let c = 0; c < nf; c++) {
        const src = freeIdx[c] * nr, dst = c * nr;
        for (let i = 0; i < nr; i++) Q[dst + i] = A[src + i];
      }
      for (let i = 0; i < nr; i++) y[i] = d[i];
      householderLS(nr, nf);
      for (let c = 0; c < nf; c++) {
        const j = freeIdx[c], un = u[j] + p[c];
        if (un < lo(j) || un > hi(j)) { feasible = false; break; }
      }
    }

    if (feasible) {
      for (let c = 0; c < nf; c++) {
        const j = freeIdx[c], pc = p[c];
        if (pc === 0) continue;
        u[j] += pc;
        const cj = j * nr;
        for (let i = 0; i < nr; i++) d[i] -= A[cj + i] * pc;
      }
      let minLam = -tolLam, iNeg = -1;
      for (let j = 0; j < m; j++) {
        if (W[j] === 0 || fixed[j]) continue;
        const cj = j * nr;
        let s = 0;
        for (let i = 0; i < nr; i++) s += A[cj + i] * d[i];
        const lam = W[j] * s;
        if (lam < minLam) { minLam = lam; iNeg = j; }
      }
      if (iNeg < 0) { converged = true; break; }
      W[iNeg] = 0;
    } else {
      let alpha = Infinity, cBlk = -1;
      for (let c = 0; c < nf; c++) {
        const j = freeIdx[c], pc = p[c];
        const un = u[j] + pc;
        let dist;
        if (un > hi(j)) dist = (hi(j) - u[j]) / pc;
        else if (un < lo(j)) dist = (lo(j) - u[j]) / pc;
        else continue;
        if (dist < alpha) { alpha = dist; cBlk = c; }
      }
      if (!(alpha > 0)) alpha = 0;
      if (alpha > 1) alpha = 1;
      for (let c = 0; c < nf; c++) {
        const j = freeIdx[c], st = alpha * p[c];
        if (st === 0) continue;
        u[j] += st;
        const cj = j * nr;
        for (let i = 0; i < nr; i++) d[i] -= A[cj + i] * st;
      }
      // snap the blocking actuator exactly onto its bound (and keep d consistent)
      const jb = freeIdx[cBlk];
      const target = p[cBlk] > 0 ? hi(jb) : lo(jb);
      const corr = target - u[jb];
      if (corr !== 0) {
        u[jb] = target;
        const cj = jb * nr;
        for (let i = 0; i < nr; i++) d[i] -= A[cj + i] * corr;
      }
      W[jb] = p[cBlk] > 0 ? 1 : -1;
    }
  }

  // ---- outputs
  const uOut = new Float64Array(m);
  const sat = new Array(m);
  const Wout = new Int8Array(m);
  for (let j = 0; j < m; j++) { uOut[j] = u[j]; sat[j] = W[j] !== 0; Wout[j] = W[j]; }
  const res = new Float64Array(k);
  let r2 = 0, cost = 0;
  for (let i = 0; i < k; i++) {
    let s = -v[i];
    const row = B[i];
    for (let j = 0; j < m; j++) s += row[j] * uOut[j];
    res[i] = s;
    r2 += s * s;
    const w = (Wv ? Wv[i] : 1) * s;
    cost += gamma * w * w;
  }
  for (let j = 0; j < m; j++) {
    const w = (Wu ? Wu[j] : 1) * (uOut[j] - (ud ? ud[j] : 0));
    cost += w * w;
  }
  return { u: uOut, iterations: iter, saturated: sat, residual: Math.sqrt(r2), residualVec: res, converged, W: Wout, cost };
}

/** Objective J(u) = ‖Wu(u−ud)‖² + γ‖Wv(Bu−v)‖² of a WLS problem (for tests and diagnostics). */
export function wlsCost(prob, uu) {
  const { B, v, Wv, Wu, ud } = prob;
  const gamma = prob.gamma ?? 1e4;
  let J = 0;
  for (let i = 0; i < v.length; i++) {
    let s = -v[i];
    for (let j = 0; j < uu.length; j++) s += B[i][j] * uu[j];
    const w = (Wv ? Wv[i] : 1) * s;
    J += gamma * w * w;
  }
  for (let j = 0; j < uu.length; j++) {
    const w = (Wu ? Wu[j] : 1) * (uu[j] - (ud ? ud[j] : 0));
    J += w * w;
  }
  return J;
}

/**
 * Weighted pseudo-inverse allocation with clipping (PX4 "pseudo-inverse" style, for comparison):
 *   u* = ud + Wu⁻¹ (Wv B Wu⁻¹)⁺ Wv (v − B ud),   then  u = clamp(u*, umin, umax).
 * The Moore–Penrose inverse M⁺ = Mᵀ(MMᵀ + δI)⁻¹ uses a tiny relative Tikhonov term δ so that rows
 * with zero weight / rank-deficient B are handled. No re-distribution after clipping — this is the
 * baseline the WLS allocator improves on under saturation.
 * @returns {{u: Float64Array, uUnclipped: Float64Array, saturated: boolean[], residual: number, residualVec: Float64Array}}
 */
export function pinvAlloc({ B, v, Wv, Wu, ud, umin, umax }) {
  const k = v.length, m = umin.length;
  const wu = new Float64Array(m);
  for (let j = 0; j < m; j++) wu[j] = Math.max(Wu ? Wu[j] : 1, 1e-9);
  // M = Wv B Wu^-1, y = Wv (v − B ud)
  const M = [], yv = new Float64Array(k);
  for (let i = 0; i < k; i++) {
    const wv = Wv ? Wv[i] : 1;
    const row = new Float64Array(m);
    let s = v[i];
    for (let j = 0; j < m; j++) { row[j] = (wv * B[i][j]) / wu[j]; s -= B[i][j] * (ud ? ud[j] : 0); }
    M.push(row);
    yv[i] = wv * s;
  }
  // G = M Mᵀ + δ I
  const G = [];
  let tr = 0;
  for (let i = 0; i < k; i++) {
    G.push(new Array(k));
    for (let l = 0; l < k; l++) {
      let s = 0;
      for (let j = 0; j < m; j++) s += M[i][j] * M[l][j];
      G[i][l] = s;
    }
    tr += G[i][i];
  }
  const delta = 1e-12 * (tr / Math.max(k, 1)) + 1e-300;
  for (let i = 0; i < k; i++) G[i][i] += delta;
  const z = solveSPD(G, yv);
  const uu = new Float64Array(m), uc = new Float64Array(m);
  const sat = new Array(m);
  for (let j = 0; j < m; j++) {
    let s = 0;
    for (let i = 0; i < k; i++) s += M[i][j] * z[i];
    uu[j] = (ud ? ud[j] : 0) + s / wu[j];
    uc[j] = Math.min(Math.max(uu[j], umin[j]), umax[j]);
    sat[j] = uc[j] !== uu[j];
  }
  const res = new Float64Array(k);
  let r2 = 0;
  for (let i = 0; i < k; i++) {
    let s = -v[i];
    for (let j = 0; j < m; j++) s += B[i][j] * uc[j];
    res[i] = s; r2 += s * s;
  }
  return { u: uc, uUnclipped: uu, saturated: sat, residual: Math.sqrt(r2), residualVec: res };
}

/** Cholesky solve of a small symmetric positive (semi-)definite system (with pivot floor). */
function solveSPD(G, rhs) {
  const n = rhs.length;
  const L = G.map((r) => r.slice());
  for (let j = 0; j < n; j++) {
    let s = L[j][j];
    for (let c = 0; c < j; c++) s -= L[j][c] * L[j][c];
    const ljj = Math.sqrt(Math.max(s, 1e-300));
    L[j][j] = ljj;
    for (let i = j + 1; i < n; i++) {
      let t = L[i][j];
      for (let c = 0; c < j; c++) t -= L[i][c] * L[j][c];
      L[i][j] = t / ljj;
    }
  }
  const z = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    let s = rhs[i];
    for (let c = 0; c < i; c++) s -= L[i][c] * z[c];
    z[i] = s / L[i][i];
  }
  for (let i = n - 1; i >= 0; i--) {
    let s = z[i];
    for (let c = i + 1; c < n; c++) s -= L[c][i] * z[c];
    z[i] = s / L[i][i];
  }
  return z;
}

/**
 * Bounds for an incremental (INDI) allocation around the current (filtered) actuator state uf:
 *   Δumin = max(umin − uf, −rate·dt),  Δumax = min(umax − uf, rate·dt),  Δud = upref − uf.
 * `rate` (per-actuator array or scalar, units/s) and `dt` are optional (no rate limit if omitted).
 * If uf lies outside [umin, umax] (e.g. filter lag) the increment pushes it back inside; if that is
 * further than one rate step away the interval collapses to the full-rate step toward the range.
 */
export function incrementBounds(uf, umin, umax, upref = null, rate = null, dt = 0) {
  const m = uf.length;
  const dumin = new Float64Array(m), dumax = new Float64Array(m), dud = new Float64Array(m);
  for (let j = 0; j < m; j++) {
    let lo = umin[j] - uf[j], hi = umax[j] - uf[j];
    if (rate !== null && dt > 0) {
      const r = (typeof rate === 'number' ? rate : rate[j]) * dt;
      if (Number.isFinite(r)) { lo = Math.max(lo, -r); hi = Math.min(hi, r); }
    }
    // uf outside [umin, umax] by more than one rate step: move back toward the range at full rate
    if (lo > hi) { if (uf[j] < umin[j]) lo = hi; else hi = lo; }
    dumin[j] = lo; dumax[j] = hi;
    dud[j] = upref ? upref[j] - uf[j] : 0;
  }
  return { umin: dumin, umax: dumax, ud: dud };
}

/**
 * Re-parametrise a WLS problem with per-actuator scale s_j (u_j = s_j·û_j) so that all actuators
 * have comparable magnitudes. The objective is unchanged (B̂ = B·S, Ŵu = Wu·S, bounds/ud/u0 ÷ s),
 * so `denormalize(wlsAlloc(normalized).u)` equals `wlsAlloc(original).u` up to rounding.
 * Default scale: max(|umin|, |umax|) per actuator (1 if both are 0).
 * @returns {{prob: object, scale: Float64Array, denormalize: (uhat) => Float64Array}}
 */
export function normalizeProblem(prob, scale = null) {
  const m = prob.umin.length, k = prob.v.length;
  const s = new Float64Array(m);
  for (let j = 0; j < m; j++) {
    const sj = scale ? scale[j] : Math.max(Math.abs(prob.umin[j]), Math.abs(prob.umax[j]));
    s[j] = sj > 0 && Number.isFinite(sj) ? sj : 1;
  }
  const div = (a) => (a ? Float64Array.from(a, (x, j) => x / s[j]) : a);
  const Bn = [];
  for (let i = 0; i < k; i++) Bn.push(Float64Array.from(prob.B[i], (x, j) => x * s[j]));
  const Wun = Float64Array.from({ length: m }, (_, j) => (prob.Wu ? prob.Wu[j] : 1) * s[j]);
  const out = { ...prob, B: Bn, Wu: Wun, umin: div(prob.umin), umax: div(prob.umax), ud: div(prob.ud), u0: div(prob.u0) };
  return { prob: out, scale: s, denormalize: (uh) => Float64Array.from(uh, (x, j) => x * s[j]) };
}
