// Control-authority and open-loop stability screening (physics audit F16: "static trim is not stabilisability").
//
// A converged, unsaturated trim (trim.js `feasible`) only says that the forces and moments balance with every actuator
// inside its range. It says nothing about how much moment is left to stabilise and manoeuvre the aircraft, nor whether
// the bare airframe is stable. This module adds three screens on top of the same plant the simulator integrates
// (physics.evaluate through the trim.js operating-point mapping); it never changes the plant.
//
// 1. ATTAINABLE MOMENT MARGINS at a trim point: the largest ADDITIONAL roll, pitch and yaw moment (each sign) the
//    actuators can produce with the real limits: rotor thrust between idle and the full-throttle thrust at the rotor's
//    own inflow and the SAGGED bus voltage at the operating point's own bus power (trim.js fullThrottleOmegaAt /
//    saggedBusVoltage — the ESC duty-1 limit the simulator applies; the sag is iterated with the solution), surface
//    deflection limits, tilt servo limits intersected with the controller's tilt band (control.tiltAuthDeg around the
//    transition schedule; tilts fixed at the cruise angle in airplane mode), and the controller's availability rules
//    (lift rotors off in airplane mode, quadplane pusher off in hover), and the PACK limit: the power the rotors request
//    at the plant's bus voltage stays below what the network delivers without shedding (propulsion.solveBus: bus floor
//    max(E/2, V_min, E − R·I_dis,max) from battery.limitsAt, P_lim = V_lo(E − V_lo)/R; a one-sided row of the solve).
//    Without it a cold, low-SOC pack showed rotor speeds the plant cannot hold (tilt-2p2 −10 °C SOC 0.2 hover collective
//    0.50 g with the bus at V_min and the plant shedding load → 0.35 g with it). The full-throttle limits follow the
//    plant's own loaded bus voltage (physics.evaluate Vbatt), settled by a bisection on that voltage from below, and a
//    margin is ATTAINABLE only if every running rotor's governor holds its speed there (J·Ω̇/Q ≥ −1 %: duty 1 at the
//    loaded bus voltage, phase-current limit, load shedding), otherwise it is backed off along trim → solution until it
//    is. Attitude, airspeed and acceleration are frozen at the trim point. Held while the margin is taken: the other
//    two moments (at trim) and the body force rows the controller's allocator regulates in that phase (heldForceRows:
//    F_z in multicopter hover, F_x and F_z in front transition, F_x in airplane mode and for a tailsitter), within
//    ±0.05 W (a 0.5 m/s² transient acceleration error;
//    the force components the allocator does not regulate are produced through the attitude and are free).
//    Solved as a NONLINEAR program on the complete residual (finite-difference Jacobian of the full plant: slipstream
//    on surfaces incl. the skewed wake, tilt geometry, inflow-dependent torque) by sequential bounded least squares with
//    a trust region (Härkegård's active-set WLS from control/allocator.js as the step solver, lexicographic weights so
//    the held rows dominate, a bounded slack per banded row), from three starts (the trim, half-way and all the way along the linear
//    allocation), then a polish that restores the held rows; a margin counts as converged when the held rows are within
//    trim.js's own feasibility tolerance (3e-3 W, 3e-3 W·Lref). (A plain bisection on trimAt convergence with an external
//    test moment was tried first: the trim solver stalls when one moment route saturates before it switches to another
//    — tilt-2p2 hover yaw: converged at 1.5 and 2.5 N·m, not at 2.0 — so its convergence is not a monotone
//    attainability test.)
//    The same solver gives the COLLECTIVE margin: the additional upward force with the three moments held (hover:
//    along the thrust axis; transition: world-up with the along-track force free; airplane mode: the additional force
//    along the flight path). Margins are reported in N·m and as angular acceleration α = (I⁻¹)_kk ΔM (rad/s²).
//    A LINEAR cross-check uses the controller's effectiveness matrix (control/effectiveness.js) at the trim with the
//    same box, and a RATE-LIMITED variant restricts each actuator to what it reaches within the controller's 0.15 s
//    increment horizon (servo rate limit; rotor spin-up at full duty / spin-down under the ESC's braking or the aero
//    torque alone).
//
// 2. REQUIREMENT. Margin fraction = margin / requirement per axis and sign, requirement = stabilisation floor + gust:
//    • floor: the shared controller's reference attitude loops (control/vtol.js DEFAULT_CONTROL: multicopter
//      mcAttBW × mcRateBW = 5 × 12 rad/s roll/pitch, 2.5 × 6 yaw; airplane mode fwAttBW × fwRateBW = 4 × 9 roll/pitch,
//      yaw damper fwRateBW 5 on a 10 °/s yaw-rate disturbance) command α = k_rate·k_att·e; staying linear (unsaturated)
//      for an attitude error e = 5° (about half the 11.3° worst attitude error of the calm/gust validation matrix, one
//      sixth of the 30° quad-chute threshold) needs 5.2 / 5.2 / 1.3 rad/s² in hover and transition, 3.1 / 3.1 /
//      0.87 rad/s² in airplane mode. A nose-up tailsitter's hover "heading" axis is body x, so its floor goes there.
//    • gust: the moment change of a sharp-edged gust at frozen attitude, rotor speeds and actuators, which the
//      actuators must cancel on top of the floor: in hover the SKY3-009 10 m/s horizontal gust (8 headings) on still
//      air plus ±3.5 m/s vertical; elsewhere the 3.5 m/s increment of gusts to 10 m/s on the 6.5 m/s operating wind
//      (the campaign / validation envelope, SKY3-008), from ±x, ±y, ±z (the trim airspeed already carries the mean
//      wind). The quasi-steady gust moment ignores the gust penetration time and the aircraft's response: a screening
//      number, conservative for a sharp edge.
//    fraction < 1: INSUFFICIENT; < 1.5: limited. Collective: hover margin ≥ 0.8 g (SKY3-009a T/W ≥ 1.8).
//    The floor is a COMMON reference (DEFAULT_CONTROL), the same for every design, so that a design's own (tunable) gains
//    do not lower its requirement; the margins against the design's own tuned loops (model.control, applied per body axis
//    exactly as control/attitude.js does — a nose-up tailsitter's body x keeps the roll gains) are reported alongside
//    (fraction.ownGains). The floor-only fraction (no gust) bounds the conservative gust share from the other side.
//
// 3. OPEN-LOOP LINEARISATION (approximate) about steady trims (hover, cruise): central finite differences of the
//    plant with the rotor-speed commands and servo positions frozen (ESC governors active: rotor speeds are states,
//    J Ω̇ = Q_motor − Q_aero). States: body velocity, body rates, attitude as a world-frame rotation vector δ
//    (q = exp(δ) ⊗ q₀: with body velocities δ_z is a pure heading change, exactly neutral, and is dropped; no Euler
//    singularity for a nose-up tailsitter) and the rotor speeds. Rotor speeds are residualised (quasi-steady,
//    A_red = A₁₁ − A₁₂A₂₂⁻¹A₂₁) for the rigid-body modes, which decouple by symmetry into longitudinal (u, w, q, δ_y)
//    and lateral (v, p, r, δ_x) blocks (the coupling norm is reported). Modes are labelled from eigenvalues and
//    eigenvectors: airplane mode short period / phugoid / speed–pitch divergence / Dutch roll / roll subsidence /
//    spiral; hover heave, pitch–surge and roll–sway (pendulum) and heading. Quasi-steady aerodynamics (no dynamic
//    inflow, dynamic stall or downwash lag), rigid airframe and the finite-difference steps (0.2 m/s, 0.02 rad/s,
//    0.01 rad, 1 % Ω) make these approximate: a screening of trends and of clearly unstable modes, not a stability
//    guarantee. TIME-DOMAIN CHECK (timeDomainCheck): the nonlinear plant (physics.step, the simulator's RK4) flown from
//    the trim with a small single-state perturbation and the same frozen commands, minus the unperturbed run, against the
//    linear model. Cruise agrees within ≈ 1–3 % of the response over 1–1.5 s (the tailsitter's divergent u case ≈ 13 %).
//    Hover edgewise perturbations (u, v; tailsitter body z, v) agree within ≈ 2–10 % (2+2 ≈ 9 %, quadplane ≈ 2 %, tailsitter
//    ≈ 5 %) since the rotor tables are even in μ at hover (physics/rotor.js lookup: CT / CQ / λi in μ² in the first cell,
//    audit G15; before, a kink of dT/d|V| ≈ 0.11 N per m/s gave 20–100 %) and the downwash angle fades out smoothly below
//    2 m/s (aero.js, ∝ V⁴ at hover). Heave and yaw agree within ≈ 0.2–10 % (2+2 heave ≈ 10 %), except the tailsitter's axial
//    body-x case at 0.2 m/s (≈ 25 %): it is 3.5 % at 0.05 m/s and 74 % at 0.8 m/s, i.e. a strong physical nonlinearity of the
//    axial response (the error shrinks with the amplitude), not a kink.
//
// Labels per point: TRIM-FEASIBLE (trim.js: converged, no actuator at a limit), STABILISABLE (screen: every moment axis
// has a non-zero margin in both signs, so the attitude — through which every rigid-body mode is reached — is
// controllable), REQUIREMENT-FEASIBLE (every moment fraction ≥ 1; 'limited' < 1.5).
//
// All functions are pure (no Node APIs); scripts/authority.js runs the study and writes docs/verification/.

import { DEG, clamp, qFromEuler, qFromAxisAngle, qMul, qRotate, qRotateInv, m3Inverse } from '../core/math.js';
import { makeTrimContext, trimAt, trimHover, fwTrim, fwMotorOutTrim, fullThrottleOmegaAt, saggedBusVoltage, scheduledServos } from './trim.js';
import { omegaForThrust, rotorAxisAndHub, rotorAero } from '../physics/rotor.js';
import { kvToKt, brakeCurrentLimit } from '../physics/motor.js';
import { wlsAlloc } from '../control/allocator.js';
import { buildEffectivenessPlan, computeEffectiveness, rotorMirrorGroups, surfaceAuthority, FW_POLICY } from '../control/effectiveness.js';
import { DEFAULT_CONTROL, DEFAULT_TRANSITION, defaultTiltSchedule, scheduleFraction } from '../control/vtol.js';

// ============================================================================================ linear algebra
// Real general eigenproblem: balancing, reduction to upper Hessenberg form by stabilised elementary similarity
// transforms, then the shifted (Francis double-shift) QR algorithm — EISPACK balanc / elmhes / hqr as given in Press
// et al., Numerical Recipes (2nd ed., §11.5–11.6). 1-based internally to stay close to the reference algorithm.

function toOneBased(A) {
  const n = A.length;
  const a = Array.from({ length: n + 1 }, () => new Float64Array(n + 1));
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) a[i + 1][j + 1] = A[i][j];
  return a;
}

function balance(a, n) {
  const RADIX = 2, sqrdx = RADIX * RADIX;
  let last = false;
  for (let guard = 0; !last && guard < 200; guard++) {
    last = true;
    for (let i = 1; i <= n; i++) {
      let r = 0, c = 0;
      for (let j = 1; j <= n; j++) if (j !== i) { c += Math.abs(a[j][i]); r += Math.abs(a[i][j]); }
      if (c && r) {
        let g = r / RADIX, f = 1;
        const s = c + r;
        while (c < g) { f *= RADIX; c *= sqrdx; }
        g = r * RADIX;
        while (c > g) { f /= RADIX; c /= sqrdx; }
        if ((c + r) / f < 0.95 * s) {
          last = false;
          g = 1 / f;
          for (let j = 1; j <= n; j++) a[i][j] *= g;
          for (let j = 1; j <= n; j++) a[j][i] *= f;
        }
      }
    }
  }
}

function hessenbergReduce(a, n) {
  for (let m = 2; m < n; m++) {
    let x = 0, i = m;
    for (let j = m; j <= n; j++) if (Math.abs(a[j][m - 1]) > Math.abs(x)) { x = a[j][m - 1]; i = j; }
    if (i !== m) {
      for (let j = m - 1; j <= n; j++) { const t = a[i][j]; a[i][j] = a[m][j]; a[m][j] = t; }
      for (let j = 1; j <= n; j++) { const t = a[j][i]; a[j][i] = a[j][m]; a[j][m] = t; }
    }
    if (x) {
      for (let ii = m + 1; ii <= n; ii++) {
        let y = a[ii][m - 1];
        if (y !== 0) {
          y /= x;
          a[ii][m - 1] = y;
          for (let j = m; j <= n; j++) a[ii][j] -= y * a[m][j];
          for (let j = 1; j <= n; j++) a[j][m] += y * a[j][ii];
        }
      }
    }
  }
  for (let i = 1; i <= n; i++) for (let j = 1; j < i - 1; j++) a[i][j] = 0;   // drop the stored multipliers
}

const sgn = (a, b) => (b >= 0 ? Math.abs(a) : -Math.abs(a));

function hqr(a, n) {
  const wr = new Float64Array(n + 1), wi = new Float64Array(n + 1);
  let anorm = 0;
  for (let i = 1; i <= n; i++) for (let j = Math.max(i - 1, 1); j <= n; j++) anorm += Math.abs(a[i][j]);
  let nn = n, t = 0;
  while (nn >= 1) {
    let its = 0, l;
    do {
      for (l = nn; l >= 2; l--) {
        let s = Math.abs(a[l - 1][l - 1]) + Math.abs(a[l][l]);
        if (s === 0) s = anorm;
        if (Math.abs(a[l][l - 1]) + s === s) { a[l][l - 1] = 0; break; }
      }
      let x = a[nn][nn];
      if (l === nn) {
        wr[nn] = x + t; wi[nn--] = 0;
      } else {
        let y = a[nn - 1][nn - 1], w = a[nn][nn - 1] * a[nn - 1][nn];
        if (l === nn - 1) {
          const p = 0.5 * (y - x), q = p * p + w;
          let z = Math.sqrt(Math.abs(q));
          x += t;
          if (q >= 0) {
            z = p + sgn(z, p);
            wr[nn - 1] = wr[nn] = x + z;
            if (z) wr[nn] = x - w / z;
            wi[nn - 1] = wi[nn] = 0;
          } else {
            wr[nn - 1] = wr[nn] = x + p;
            wi[nn - 1] = -(wi[nn] = z);
          }
          nn -= 2;
        } else {
          if (its === 60) throw new Error('eigenvalues: no convergence in hqr');
          if (its === 10 || its === 20 || its === 40) {   // exceptional shifts
            t += x;
            for (let i = 1; i <= nn; i++) a[i][i] -= x;
            const s = Math.abs(a[nn][nn - 1]) + Math.abs(a[nn - 1][nn - 2]);
            y = x = 0.75 * s;
            w = -0.4375 * s * s;
          }
          ++its;
          let m, p = 0, q = 0, r = 0, z;
          for (m = nn - 2; m >= l; m--) {
            z = a[m][m];
            r = x - z;
            let s = y - z;
            p = (r * s - w) / a[m + 1][m] + a[m][m + 1];
            q = a[m + 1][m + 1] - z - r - s;
            r = a[m + 2][m + 1];
            s = Math.abs(p) + Math.abs(q) + Math.abs(r);
            p /= s; q /= s; r /= s;
            if (m === l) break;
            const u = Math.abs(a[m][m - 1]) * (Math.abs(q) + Math.abs(r));
            const v = Math.abs(p) * (Math.abs(a[m - 1][m - 1]) + Math.abs(z) + Math.abs(a[m + 1][m + 1]));
            if (u + v === v) break;
          }
          for (let i = m + 2; i <= nn; i++) {
            a[i][i - 2] = 0;
            if (i !== m + 2) a[i][i - 3] = 0;
          }
          for (let k = m; k <= nn - 1; k++) {
            if (k !== m) {
              p = a[k][k - 1]; q = a[k + 1][k - 1]; r = 0;
              if (k !== nn - 1) r = a[k + 2][k - 1];
              x = Math.abs(p) + Math.abs(q) + Math.abs(r);
              if (x !== 0) { p /= x; q /= x; r /= x; }
            }
            const s = sgn(Math.sqrt(p * p + q * q + r * r), p);
            if (s !== 0) {
              if (k === m) { if (l !== m) a[k][k - 1] = -a[k][k - 1]; } else a[k][k - 1] = -s * x;
              p += s; x = p / s; y = q / s; z = r / s; q /= p; r /= p;
              for (let j = k; j <= nn; j++) {
                p = a[k][j] + q * a[k + 1][j];
                if (k !== nn - 1) { p += r * a[k + 2][j]; a[k + 2][j] -= p * z; }
                a[k + 1][j] -= p * y;
                a[k][j] -= p * x;
              }
              const mmin = nn < k + 3 ? nn : k + 3;
              for (let i = l; i <= mmin; i++) {
                p = x * a[i][k] + y * a[i][k + 1];
                if (k !== nn - 1) { p += z * a[i][k + 2]; a[i][k + 2] -= p * r; }
                a[i][k + 1] -= p * q;
                a[i][k] -= p;
              }
            }
          }
        }
      }
    } while (l < nn - 1);
  }
  const out = [];
  for (let i = 1; i <= n; i++) out.push({ re: wr[i], im: wi[i] });
  return out;
}

/** Eigenvalues [{re, im}] of a real square matrix (array of rows), sorted by real part then |imag|. */
export function eigenvalues(A) {
  const n = A.length;
  if (n === 0) return [];
  if (n === 1) return [{ re: A[0][0], im: 0 }];
  const a = toOneBased(A);
  balance(a, n);
  hessenbergReduce(a, n);
  return hqr(a, n).sort((p, q) => p.re - q.re || Math.abs(q.im) - Math.abs(p.im) || q.im - p.im);
}

/**
 * Eigenvector of A for eigenvalue λ = (re, im) by complex inverse iteration: (A − μI)x_{k+1} = x_k, μ = λ(1 + 1e-9) + 1e-12,
 * Gaussian elimination with partial pivoting in complex arithmetic. Returns { re[], im[] } normalised to unit 2-norm
 * with the largest component real and positive.
 */
export function eigenvector(A, lam) {
  const n = A.length;
  const mr = lam.re * (1 + 1e-9) + 1e-12, mi = lam.im * (1 + 1e-9);
  // complex LU (Doolittle with partial pivoting) of (A − μI)
  const Re = A.map((row, i) => row.map((x, j) => x - (i === j ? mr : 0)));
  const Im = A.map((row, i) => row.map((_, j) => (i === j ? -mi : 0)));
  const piv = new Int32Array(n);
  for (let c = 0; c < n; c++) {
    let p = c, best = -1;
    for (let r = c; r < n; r++) { const m2 = Re[r][c] * Re[r][c] + Im[r][c] * Im[r][c]; if (m2 > best) { best = m2; p = r; } }
    piv[c] = p;
    if (p !== c) { [Re[c], Re[p]] = [Re[p], Re[c]]; [Im[c], Im[p]] = [Im[p], Im[c]]; }
    let dr = Re[c][c], di = Im[c][c];
    if (dr * dr + di * di < 1e-300) { Re[c][c] = dr = 1e-150; Im[c][c] = di = 0; }
    const dd = dr * dr + di * di;
    for (let r = c + 1; r < n; r++) {
      // f = A[r][c] / A[c][c]
      const fr = (Re[r][c] * dr + Im[r][c] * di) / dd, fi = (Im[r][c] * dr - Re[r][c] * di) / dd;
      Re[r][c] = fr; Im[r][c] = fi;
      for (let k = c + 1; k < n; k++) {
        Re[r][k] -= fr * Re[c][k] - fi * Im[c][k];
        Im[r][k] -= fr * Im[c][k] + fi * Re[c][k];
      }
    }
  }
  let xr = new Float64Array(n).fill(1), xi = new Float64Array(n);
  for (let it = 0; it < 3; it++) {
    // apply the row permutation, forward then back substitution
    const br = Float64Array.from(xr), bi = Float64Array.from(xi);
    for (let c = 0; c < n; c++) { const p = piv[c]; if (p !== c) { [br[c], br[p]] = [br[p], br[c]]; [bi[c], bi[p]] = [bi[p], bi[c]]; } }
    for (let r = 0; r < n; r++) for (let k = 0; k < r; k++) { br[r] -= Re[r][k] * br[k] - Im[r][k] * bi[k]; bi[r] -= Re[r][k] * bi[k] + Im[r][k] * br[k]; }
    for (let r = n - 1; r >= 0; r--) {
      let sr = br[r], si = bi[r];
      for (let k = r + 1; k < n; k++) { sr -= Re[r][k] * br[k] - Im[r][k] * bi[k]; si -= Re[r][k] * bi[k] + Im[r][k] * br[k]; }
      const dr = Re[r][r], di = Im[r][r], dd = dr * dr + di * di;
      br[r] = (sr * dr + si * di) / dd; bi[r] = (si * dr - sr * di) / dd;
    }
    let nrm = 0;
    for (let k = 0; k < n; k++) nrm += br[k] * br[k] + bi[k] * bi[k];
    nrm = Math.sqrt(nrm) || 1;
    for (let k = 0; k < n; k++) { xr[k] = br[k] / nrm; xi[k] = bi[k] / nrm; }
  }
  // phase: largest component real positive
  let kb = 0, mb = -1;
  for (let k = 0; k < n; k++) { const m2 = xr[k] * xr[k] + xi[k] * xi[k]; if (m2 > mb) { mb = m2; kb = k; } }
  const pr = xr[kb], pi = xi[kb], pm = Math.hypot(pr, pi) || 1;
  const cr = pr / pm, ci = -pi / pm;
  const re = new Array(n), im = new Array(n);
  for (let k = 0; k < n; k++) { re[k] = xr[k] * cr - xi[k] * ci; im[k] = xr[k] * ci + xi[k] * cr; }
  return { re, im };
}

/** Inverse of a small dense matrix (Gauss–Jordan, partial pivoting); null if singular. */
export function matInverse(A) {
  const n = A.length;
  const M = A.map((r, i) => [...r, ...Array.from({ length: n }, (_, j) => (i === j ? 1 : 0))]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (!(Math.abs(M[p][c]) > 1e-300)) return null;
    if (p !== c) [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c];
    for (let k = 0; k < 2 * n; k++) M[c][k] /= d;
    for (let r = 0; r < n; r++) {
      if (r === c || M[r][c] === 0) continue;
      const f = M[r][c];
      for (let k = 0; k < 2 * n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return M.map((r) => r.slice(n));
}

const matMulD = (A, B) => A.map((row) => B[0].map((_, j) => row.reduce((s, x, k) => s + x * B[k][j], 0)));

/**
 * Singular values of a k×m matrix (k ≤ m typical): square roots of the eigenvalues of M Mᵀ by cyclic Jacobi
 * rotations (symmetric, small). Sorted descending.
 */
export function singularValues(M) {
  const k = M.length;
  const S = Array.from({ length: k }, (_, i) => Array.from({ length: k }, (_, j) => M[i].reduce((s, x, c) => s + x * M[j][c], 0)));
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (let p = 0; p < k; p++) for (let q = p + 1; q < k; q++) off += S[p][q] * S[p][q];
    if (off < 1e-30) break;
    for (let p = 0; p < k; p++) {
      for (let q = p + 1; q < k; q++) {
        if (Math.abs(S[p][q]) < 1e-300) continue;
        const th = 0.5 * Math.atan2(2 * S[p][q], S[q][q] - S[p][p]);
        const c = Math.cos(th), s = Math.sin(th);
        for (let r = 0; r < k; r++) {
          const a = S[r][p], b = S[r][q];
          S[r][p] = c * a - s * b; S[r][q] = s * a + c * b;
        }
        for (let r = 0; r < k; r++) {
          const a = S[p][r], b = S[q][r];
          S[p][r] = c * a - s * b; S[q][r] = s * a + c * b;
        }
      }
    }
  }
  return S.map((r, i) => Math.sqrt(Math.max(0, r[i]))).sort((a, b) => b - a);
}

// ============================================================================================ requirements
const AXES = ['roll', 'pitch', 'yaw'];
const ATT_ERR = 5 * DEG;

/**
 * Requirement definitions (fixed before any margin was computed; see the header). Floors from the shared controller's
 * reference loop gains (DEFAULT_CONTROL), gusts from SKY3-008/009.
 */
export const AUTHORITY_REQUIREMENTS = Object.freeze({
  attErrDeg: ATT_ERR / DEG,
  floorMc: Object.freeze([0, 1, 2].map((k) => DEFAULT_CONTROL.mcRateBW[k] * DEFAULT_CONTROL.mcAttBW[k] * ATT_ERR)),
  floorFw: Object.freeze([
    DEFAULT_CONTROL.fwRateBW[0] * DEFAULT_CONTROL.fwAttBW[0] * ATT_ERR,
    DEFAULT_CONTROL.fwRateBW[1] * DEFAULT_CONTROL.fwAttBW[1] * ATT_ERR,
    DEFAULT_CONTROL.fwRateBW[2] * 10 * DEG,   // yaw damper on a 10 °/s yaw-rate disturbance (fwAttBW yaw = 0)
  ]),
  gustHoverH: 10,      // m/s, horizontal, on still-air hover (SKY3-009)
  gustHoverV: 3.5,     // m/s, vertical, hover
  gustFlight: 3.5,     // m/s increment, gusts to 10 m/s on the 6.5 m/s operating wind (SKY3-008)
  limited: 1.5,        // fraction below which a margin is flagged 'limited'
  collectiveHoverG: 0.8,   // SKY3-009a: T/W ≥ 1.8
  rateHorizonS: 0.15,  // controller INDI servo increment horizon (controller._allocate)
  forceBandW: 0.05,    // held force rows of a moment margin may move by ±0.05 W (a 0.5 m/s² transient acceleration error)
});

// ============================================================================================ context / points
const IDLE_FRAC = 0.01;   // controller idle thrust = 1 % of the static full-throttle thrust

/**
 * Authority context for one model and environment: a trim.js context whose physics adds a d'Alembert force −m·a
 * (world, for quasi-steady accelerating trims along the transition schedule) to every evaluation. The plant itself is
 * untouched; `real` is the unwrapped physics instance.
 * env: makeTrimContext env { tempC, elevation, soc, heightAGL }.
 */
export function authorityContext(model, env = {}) {
  const ctx = makeTrimContext(model, env);
  const real = ctx.physics;
  const ext = { Fw: [0, 0, 0] };
  ctx.physics = {
    ...real,
    evaluate(st, cmd, e) {
      const ev = real.evaluate(st, cmd, e);
      if (ext.Fw[0] || ext.Fw[1] || ext.Fw[2]) {
        const fb = qRotateInv(st.q, ext.Fw);
        ev.Fbody[0] += fb[0]; ev.Fbody[1] += fb[1]; ev.Fbody[2] += fb[2];
      }
      return ev;
    },
    // trim.js Jacobian columns use the light path (physics.wrench); it must carry the same d'Alembert force, or every
    // column is offset by −m·a / step and accelerating corridor trims fail to converge
    wrench(st, cmd, e) {
      const w = real.wrench(st, cmd, e);
      if (ext.Fw[0] || ext.Fw[1] || ext.Fw[2]) {
        const fb = qRotateInv(st.q, ext.Fw);
        w.Fbody[0] += fb[0]; w.Fbody[1] += fb[1]; w.Fbody[2] += fb[2];
      }
      return w;
    },
  };
  const I = model.inertia, Iinv = model.inertiaInv || m3Inverse(I);
  const Tnom = model.rotors.map((r, i) => Math.max(1, Math.max(0, rotorAero(r, ctx.OmMax[i], [0, 0, 0], r.axis, ctx.rho).T)));
  const c = { ...DEFAULT_CONTROL, ...(model.control || {}) };
  const tr = { ...DEFAULT_TRANSITION, ...(model.transition || {}) };
  return { model, ctx, real, ext, env: { ...env }, I, Iinv, Tnom, control: c, transition: tr, tiltBand: (c.tiltAuthDeg ?? 35) * DEG };
}

function attitudeQ(a) {
  let q = qFromEuler(0, a[0], 0);
  if (a[1]) q = qMul(q, qFromAxisAngle([1, 0, 0], a[1]));
  if (a[2]) q = qMul(q, qFromAxisAngle([0, 0, 1], a[2]));
  return q;
}

/**
 * Operating point for authority analysis from a trimAt result. spec: { label, kind ('hover'|'corridor'|'fw'|'cruise'),
 * mode ('all'|'fw'), V, chi, accel (m/s², along the flight direction world x) }.
 * Builds the decision vector u = [T_0..T_{nR−1}, δ_0..δ_{nS−1}] (thrust targets and ALL servo positions), the free set
 * and bounds (rotor [idle, T_max(u)], servos [min, max] ∩ tilt band), and the residual function.
 */
export function makePoint(actx, tr, spec) {
  const { model, ctx } = actx;
  const nR = model.rotors.length, nS = model.servos.length;
  const mode = spec.mode ?? tr.mode ?? 'all';
  const V = tr.V ?? spec.V ?? 0, chi = tr.chi ?? spec.chi ?? 0;
  const velNED = tr.airDir === 'y' ? [0, V, 0] : tr.airDir === '-x' ? [-V, 0, 0] : [V, 0, 0];
  const att = tr.warm?.att ? tr.warm.att.slice() : [tr.theta ?? 0, tr.phi ?? 0, tr.psiB ?? 0];
  const q = attitudeQ(att);
  const accel = spec.accel ?? 0;
  const hoverLike = spec.kind === 'hover';
  // availability (controller rules): airplane mode → fwMode 'off' rotors stopped; quadplane pusher off in hover
  const allowed = model.rotors.map((r) => (mode === 'fw' ? r.fwMode !== 'off' : !(hoverLike && r.role === 'cruise' && model.vtolType === 'standard')));
  if (mode === 'fw' && spec.rotorsOut) for (const i of spec.rotorsOut) allowed[i] = false;   // failed (stopped) rotors
  const sched = scheduledServos(model, mode === 'fw' ? 1 : chi);
  const servoLo = new Float64Array(nS), servoHi = new Float64Array(nS), servoFree = new Array(nS).fill(false);
  model.servos.forEach((s, j) => {
    servoLo[j] = s.min; servoHi[j] = s.max;
    if (s.kind === 'surface' && s.allocate !== false) servoFree[j] = true;
    if (s.kind === 'tilt' && s.allocate && mode !== 'fw') {
      servoFree[j] = true;
      const transition = Math.abs((s.cruiseAngle ?? s.hoverAngle ?? 0) - (s.hoverAngle ?? 0)) > 1e-6;
      if (transition) { servoLo[j] = Math.max(s.min, sched[j] - actx.tiltBand); servoHi[j] = Math.min(s.max, sched[j] + actx.tiltBand); }
    }
  });
  const T0 = Float64Array.from(tr.warm?.T ?? tr.thrust);
  const servo0 = Float64Array.from(tr.warm?.servo ?? tr.servo);
  for (let i = 0; i < nR; i++) if (!allowed[i]) T0[i] = 0;
  const u0 = new Float64Array(nR + nS);
  u0.set(T0, 0); u0.set(servo0, nR);
  const free = [];
  // spec.effectors 'surfaces' (airplane mode): the cruise policy's stage 1 — moments from the control surfaces, rotors held
  // at their trim thrust (with F_x held to ±0.05 W the symmetric collective could only move inside that band)
  const surfacesOnly = mode === 'fw' && spec.effectors === 'surfaces';
  if (!surfacesOnly) for (let i = 0; i < nR; i++) if (allowed[i]) free.push(i);
  for (let j = 0; j < nS; j++) if (servoFree[j]) free.push(nR + j);
  const state = ctx.physics.initialState({ pos: [0, 0, -30], vel: velNED, q });
  state.usedAh = ctx.usedAh;
  const P = {
    actx, spec: { ...spec, mode, V, chi }, tr, velNED, att, q, accel, allowed, sched, servoLo, servoHi, u0, free, nR, nS, state,
    Vbus: tr.warm?.Vbus > 0 ? tr.warm.Vbus : ctx.Vbus, omCache: model.rotors.map(() => ({ key: '', om: 0 })),
    W: ctx.W, Lref: ctx.Lref, m: model.mass, cmd: {},
  };
  P.Plim = Infinity;
  P.base = evalU(P, u0);
  P.Vbus = busVoltageOf(P, P.base.ev);
  P.base = evalU(P, u0);
  P.Plim = busPowerLimit(P.base.ev);
  P.base.rn[6] = busRowValue(P, P.base.ev);
  return P;
}

/**
 * Largest bus power the pack network delivers without load shedding (physics/propulsion.js solveBus): the bus voltage
 * floor V_lo = max(E/2, V_min, E − R·I_dis,max) (maximum-power point, ESC low-voltage limit, BMS current limit, battery.js
 * limitsAt), P_lim = V_lo(E − V_lo)/R; E·I_dis,max for a stiff source; ∞ without a pack model.
 */
export function busPowerLimit(ev) {
  const E = ev.battOCV, R = ev.battR, lim = ev.elec && ev.elec.limits;
  if (!(E > 0) || !lim) return Infinity;
  const Imax = lim.IdisMax >= 0 ? lim.IdisMax : Infinity, Vmin = lim.Vmin > 0 ? lim.Vmin : 0;
  if (!(R > 1e-12)) return Number.isFinite(Imax) ? E * Imax : Infinity;
  const Vlo = Math.min(E, Math.max(0.5 * E, Vmin, E - R * Imax));
  return (Vlo * (E - Vlo)) / R;
}

/** Plant's loaded bus voltage at an evaluation (the full-throttle limits follow it); trim.js constant-power sag otherwise. */
function busVoltageOf(P, ev) {
  return Number.isFinite(ev.Vbatt) && ev.Vbatt > 0 ? ev.Vbatt : saggedBusVoltage(P.actx.ctx, ev.Pbus);
}

/** Normalised bus row: power the loads REQUEST at the plant's bus voltage / P_lim (> 1 ⇔ the plant sheds load). */
function busRowValue(P, ev) {
  if (!Number.isFinite(P.Plim) || !(P.Plim > 0)) return 0;
  const el = ev.elec;
  const Preq = el && Number.isFinite(el.Preq) ? el.Preq : ev.Pbus;
  return Preq / P.Plim;
}

/**
 * Residual at decision vector u (same mapping as trim.js evalPoint: thrust target → rotor speed at the local inflow,
 * capped at the full-throttle thrust at the current loaded bus voltage P.Vbus). Returns { r[6] (N, N·m: body force incl.
 * weight and d'Alembert −m·a, body moment), rn[6] (normalised by W, W·Lref), Tmax[], Om[], ev }.
 */
export function evalU(P, u, env = null) {
  const { model, ctx, real } = P.actx;
  const nR = P.nR, nS = P.nS;
  const st = P.state;
  const servo = u.subarray ? u.subarray(nR, nR + nS) : Float64Array.from(u.slice(nR, nR + nS));
  st.q = P.q; st.vel = P.velNED; st.servo = Float64Array.from(servo); st.omega = [0, 0, 0];
  const airVel = qRotateInv(P.q, P.velNED);
  const Tmax = new Float64Array(nR), Om = new Float64Array(nR);
  for (let i = 0; i < nR; i++) {
    const r = model.rotors[i];
    if (!P.allowed[i]) { Om[i] = 0; continue; }
    const { axis } = rotorAxisAndHub(r, st.servo);
    const c = P.omCache[i];
    const key = `${P.Vbus}|${axis[0]}|${axis[1]}|${axis[2]}`;
    let om;
    if (c.key === key) om = c.om;
    else { om = fullThrottleOmegaAt(r, P.Vbus, ctx.rho, airVel, axis, c.om > 0 ? c.om : ctx.OmMax[i]); c.key = key; c.om = om; }
    Tmax[i] = Math.max(0, rotorAero(r, om, airVel, axis, ctx.rho).T);
    const Ti = Math.min(u[i], Tmax[i]);
    Om[i] = Ti > 1e-3 ? omegaForThrust(r, Ti, airVel, axis, ctx.rho, om) : 0;
  }
  st.rotorW = Om;
  P.cmd.rotorOmegaCmd = Om; P.cmd.servoCmd = st.servo;
  const ev = real.evaluate(st, P.cmd, env || ctx.env);
  const Fg = qRotateInv(P.q, [-P.m * P.accel, 0, P.W]);
  const r = [ev.Fbody[0] + Fg[0], ev.Fbody[1] + Fg[1], ev.Fbody[2] + Fg[2], ev.Mbody[0], ev.Mbody[1], ev.Mbody[2]];
  const rn = r.map((x, k) => (k < 3 ? x / P.W : x / (P.W * P.Lref)));
  rn.push(busRowValue(P, ev));
  // rotor sustainability: with the governor commanded to the current speed, the plant's ESC holds it exactly unless it
  // is limited (duty 1 at the plant's bus voltage, phase-current limit, bus load shedding); the worst torque balance
  // J·Ω̇ / Q over the running rotors (0 = all held, −0.05 = a 5 % torque deficit)
  let sustain = 0;
  const wd = ev.rotorOmegaDot;
  if (wd) for (let i = 0; i < nR; i++) {
    if (!(Om[i] > 1)) continue;
    const Q = ev.rotors && ev.rotors[i] ? Math.abs(ev.rotors[i].Q) : 0;
    sustain = Math.min(sustain, (model.rotors[i].J * wd[i]) / Math.max(Q, 1e-3));
  }
  return { r, rn, Tmax, Om, ev, sustain };
}

// ============================================================================================ attainable-wrench solver
const WH = 100;          // weight of the held rows relative to the objective row (lexicographic)
const MU = 5;            // exact-penalty weight of held-row violation in the merit (normalised units)
const TOL_HELD = 1e-3;   // polish target for the held rows (× W or × W·Lref)
const TOL_HELD_OK = 3e-3;   // converged margin: held rows within trim.js's feasibility tolerance (3e-3 W, 3e-3 W·Lref)
const SUSTAIN_TOL = 0.01;  // attainable: every running rotor's governor holds its speed within a 1 % torque deficit
const MOVE_T = 0.35, MOVE_S = 8 * DEG;        // trust-region move limits (× T_nom; rad)
const unitRow = (k) => [0, 1, 2, 3, 4, 5].map((i) => (i === k ? 1 : 0));

function varScale(P, c) {
  if (c < P.nR) return P.actx.Tnom[c];
  const s = P.actx.model.servos[c - P.nR];
  return s.kind === 'tilt' ? 0.5 : Math.max(1e-3, s.max - s.min);
}

function boundsAt(P, ev, c) {
  if (c < P.nR) { const lo = IDLE_FRAC * P.actx.Tnom[c]; return [lo, Math.max(lo, ev.Tmax[c])]; }
  const j = c - P.nR;
  return [P.servoLo[j], P.servoHi[j]];
}

const tailsitterHoverLike = (P) => P.actx.model.vtolType === 'tailsitter' && P.spec.mode !== 'fw';

/**
 * Body force rows the controller's allocator holds in this flight phase (controller.js Wv force weights, moments ~100):
 * multicopter hover [0, 0, 10 | …] → F_z; front transition [6, 0, 10 | …] → F_x, F_z; airplane mode [3, 0, 0 | …] → F_x;
 * tailsitter hover and transition _tsWv(q, 10, 0 | 1) → F_x (its thrust axis) only: the wing-normal weight of 1 is a
 * tenth of the thrust-axis weight and 1/27…1/100 of the moment weights, i.e. the allocator gives F_z up first and the wing
 * normal force is regulated through pitch attitude. The other force components are produced through the attitude (lean,
 * angle of attack, bank) and are free in a moment margin.
 */
export function heldForceRows(P) {
  const k = P.spec.kind;
  if (P.spec.mode === 'fw') return [unitRow(0)];
  if (tailsitterHoverLike(P)) return [unitRow(0)];
  if (k === 'hover') return [unitRow(2)];
  return [unitRow(0), unitRow(2)];
}

/**
 * { obj: 6-vector, held: [6-vectors], band: [normalised half-width per held row], unit } in normalised residual space
 * for an objective. Held force rows of a moment margin may move within ±FORCE_BAND·W (see AUTHORITY_REQUIREMENTS); the
 * other two moments are held at their trim values.
 */
function rowsFor(P, objective, opts = {}) {
  const fb = (w) => { const b = qRotateInv(P.q, w); return [b[0], b[1], b[2], 0, 0, 0]; };
  let out;
  if (objective.type === 'moment') {
    const k = objective.axis;
    // spec.freeAxes: moment axes left free (cruise policy stage 1: an axis the surfaces do not serve is absorbed by stage 2)
    const fa = P.spec.freeAxes || [];
    const hf = heldForceRows(P), hm = [0, 1, 2].filter((j) => j !== k && !fa.includes(j)).map((j) => unitRow(3 + j));
    out = { obj: unitRow(3 + k), held: [...hf, ...hm], band: [...hf.map(() => AUTHORITY_REQUIREMENTS.forceBandW), ...hm.map(() => 0)], unit: P.W * P.Lref };
  } else {
    // collective
    const M3 = [unitRow(3), unitRow(4), unitRow(5)], b3 = [0, 0, 0];
    if (P.spec.mode === 'fw') out = { obj: unitRow(0), held: M3, band: b3, unit: P.W };
    else if (P.spec.kind === 'hover') out = { obj: tailsitterHoverLike(P) ? unitRow(0) : unitRow(2).map((x) => -x), held: M3, band: b3, unit: P.W };
    // transition corridor: world-up force increment at fixed attitude with the moments held and the forward force free
    // (the accompanying change of the along-track acceleration is accepted; holding it would make a tailsitter's margin
    // zero by construction, its thrust axis being inclined)
    else out = { obj: fb([0, 0, -1]), held: M3, band: b3, unit: P.W };
  }
  out.targets = out.held.map(() => null);   // null: hold at the trim value
  // bus limit (one-sided): requested bus power within [0, P_lim] — the plant sheds motor load beyond it, so a point
  // above P_lim is not attainable. Expressed as a banded row 0.5 ± 0.5 of the normalised value Preq/P_lim.
  if (opts.bus !== false && Number.isFinite(P.Plim)) {
    out.held.push(BUS_ROW); out.band.push(0.5); out.targets.push(0.5);
  }
  return out;
}

const BUS_ROW = Object.freeze([0, 0, 0, 0, 0, 0, 1]);
const BUS_ACTIVE = 0.8;   // the bus row joins the step once the requested power exceeds 80 % of P_lim
const isBusRow = (row) => row.length === 7;

const dotRow = (row, rn) => row.reduce((s, x, k) => s + x * rn[k], 0);

/**
 * Maximise s·(obj·r̂) over the free actuators with the held rows kept at their trim values, by sequential bounded least
 * squares (active-set WLS step, held rows weighted WH, increment target far beyond attainable) with a trust region on
 * the full nonlinear plant, then a polish that restores the held rows.
 * objective: { type: 'moment', axis: 0|1|2 } | { type: 'collective' }. opts: { maxIter (40), start (decision vector to
 * start from instead of the trim; the held targets and the reported increment stay relative to the trim), trace (fn) }.
 * Returns { value (N·m or N in the requested direction from the trim), valueN (normalised), held (max |held residual|,
 * normalised), converged, iterations, evals, u, limiting: actuator names at a bound }.
 */
export function maxWrench(P, objective, s = 1, opts = {}) {
  const { obj, held, band, unit, targets } = rowsFor(P, objective);
  const rows = [obj, ...held], nRows = rows.length;
  const busIdx = rows.findIndex(isBusRow);
  // banded held rows: a virtual slack column per row, bounded to ±band, lets the step use the band (B·Δ + s = t − y)
  const slackRows = [];
  band.forEach((b, kk) => { if (b > 0) slackRows.push(kk + 1); });
  const free = P.free, nF = free.length;
  const maxIt = opts.maxIter ?? 40;
  let evals = 0;
  const ev = (u) => { evals++; return evalU(P, u); };
  const proj = (rn) => rows.map((row) => dotRow(row, rn));
  const Vtrim = P.Vbus;
  const yBase = proj(P.base.rn);
  const target = held.map((_, k) => targets[k] ?? yBase[k + 1]);
  const excess = (y, k) => Math.max(0, Math.abs(y[k] - target[k - 1]) - band[k - 1]);
  const heldViol = (y) => { let v = 0; for (let k = 1; k < nRows; k++) v += excess(y, k); return v; };
  const merit = (y) => s * y[0] - MU * heldViol(y);
  const sc = free.map((c) => varScale(P, c));
  const Wv = [1, ...held.map(() => WH)];
  let u = Float64Array.from(opts.start ?? P.u0), cur = opts.start ? ev(u) : P.base, yc = proj(cur.rn), mc = merit(yc);
  let fd = 1;   // finite-difference step multiplier (raised once when no step is accepted: secant over the kinks)
  const jacobian = () => {
    const B = Array.from({ length: nRows }, () => []);
    for (let n = 0; n < nF; n++) {
      const c = free[n];
      let col;
      if (c < P.nR) {
        const h = fd * Math.max(0.5, 0.05 * P.actx.Tnom[c]);
        const Tc = Math.min(u[c], cur.Tmax[c]);
        if (Tc < 2 * h) {   // (nearly) idle rotor: slope on the running branch between h and 3h
          const ua = Float64Array.from(u), ub = Float64Array.from(u); ua[c] = h; ub[c] = 3 * h;
          const ya = proj(ev(ua).rn), yb = proj(ev(ub).rn);
          col = ya.map((x, k) => (yb[k] - x) / (2 * h));
        } else {
          const hh = Tc + h > cur.Tmax[c] ? -h : h;
          const u2 = Float64Array.from(u); u2[c] = Tc + hh;
          const y2 = proj(ev(u2).rn);
          col = y2.map((x, k) => (x - yc[k]) / hh);
        }
      } else {
        const j = c - P.nR, h0 = fd * 2 * DEG, h = u[c] + h0 > P.servoHi[j] ? -h0 : h0;
        const u2 = Float64Array.from(u); u2[c] += h;
        const y2 = proj(ev(u2).rn);
        col = y2.map((x, k) => (x - yc[k]) / h);
      }
      for (let k = 0; k < nRows; k++) B[k].push(col[k] * sc[n]);
    }
    return B;
  };
  const stepTo = (B, v, k, uB = u, eB = cur) => {
    const umin = new Array(nF), umax = new Array(nF);
    for (let n = 0; n < nF; n++) {
      const c = free[n];
      const [lo, hi] = boundsAt(P, eB, c);
      const mv = c < P.nR ? MOVE_T * P.actx.Tnom[c] * k : MOVE_S * k;
      const a = Math.max(lo - uB[c], -mv), b = Math.min(hi - uB[c], mv);
      umin[n] = Math.min(a, 0) / sc[n]; umax[n] = Math.max(b, 0, a) / sc[n];
    }
    let Ba = slackRows.length ? B.map((row, r) => [...row, ...slackRows.map((sr) => (sr === r ? 1 : 0))]) : B;
    for (const sr of slackRows) { umin.push(-band[sr - 1]); umax.push(band[sr - 1]); }
    const nA = nF + slackRows.length;
    // the one-sided bus row enters the step only near its limit: an inactive inequality must not steer the path
    let vv = v;
    if (busIdx > 0 && dotRow(rows[busIdx], eB.rn) < BUS_ACTIVE) {
      Ba = Ba.map((row, r) => (r === busIdx ? row.map(() => 0) : row));
      vv = v.map((x, r) => (r === busIdx ? 0 : x));
    }
    const res = wlsAlloc({ B: Ba, v: vv, Wv, Wu: new Array(nA).fill(1e-3), ud: new Array(nA).fill(0), umin, umax, gamma: 1, maxIter: 100 });
    const u2 = Float64Array.from(uB);
    for (let n = 0; n < nF; n++) { const c = free[n]; const [lo, hi] = boundsAt(P, eB, c); u2[c] = clamp(uB[c] + res.u[n] * sc[n], Math.min(lo, uB[c]), Math.max(hi, uB[c])); }
    return u2;
  };
  // trial step with second-order corrections: up to two restorations of the held rows with the same Jacobian (the
  // residual is not smooth at the 1e-3 level — rotor-table interpolation, wing strips entering a slipstream as a tilt or a
  // thrust changes — so a pure first-order step can violate the held rows at first order and never pass a merit test)
  const trial = (B, v, k) => {
    let u2 = stepTo(B, v, k), p2 = ev(u2), y2 = proj(p2.rn);
    for (let c = 0; c < 2 && heldViol(y2) > 0.3 * TOL_HELD; c++) {
      const u3 = stepTo(B, [0, ...target.map((t, kk) => t - y2[kk + 1])], k, u2, p2), p3 = ev(u3), y3 = proj(p3.rn);
      if (heldViol(y3) >= heldViol(y2)) break;
      u2 = u3; p2 = p3; y2 = y3;
    }
    return { u2, p2, y2, m2: merit(y2) };
  };
  // acceptance (filter with a tolerance tube): inside the tube a step is accepted when it raises the objective, outside it
  // only when the exact-penalty merit improves; the final polish restores the held rows to TOL_HELD
  const TUBE = 5 * TOL_HELD;
  const accept = (t) => {
    const hv = heldViol(t.y2), hc = heldViol(yc);
    if (hv <= Math.max(TUBE, hc)) return s * t.y2[0] > s * yc[0] + 1e-7 || (hv < 0.5 * hc && s * t.y2[0] >= s * yc[0] - MU * (hc - hv));
    return t.m2 > mc + 1e-7;
  };
  // a thrust target above the full-throttle thrust has no effect (evalU clamps it); keep u on the attainable side so the
  // next linearisation does not see a dead band
  const clampU = () => { for (let i = 0; i < P.nR; i++) if (u[i] > cur.Tmax[i]) u[i] = cur.Tmax[i]; };
  clampU();
  let trust = 1, it = 0, stall = 0;
  for (; it < maxIt; it++) {
    const B = jacobian();
    const v = [2 * s, ...target.map((t, kk) => t - yc[kk + 1])];   // objective increment far beyond attainable (2·W·Lref or 2·W)
    let next = null;
    for (let tr = 0; tr < 7 && !next; tr++) {
      const k = trust * 0.5 ** tr;
      const t = trial(B, v, k);
      if (accept(t)) next = { ...t, k };
    }
    if (!next) {
      if (opts.trace) opts.trace({ it, reject: true, fd, y: yc.slice() });
      if (fd === 1) { fd = 2.5; trust = 1; continue; }   // one restart with a coarser secant Jacobian
      break;
    }
    const gain = s * (next.y2[0] - yc[0]) + MU * Math.max(0, heldViol(yc) - heldViol(next.y2));
    u = next.u2; cur = next.p2; yc = next.y2; mc = next.m2;
    if (opts.trace) opts.trace({ it, k: next.k, y: yc.slice(), held: heldViol(yc), u: Array.from(u), fd });
    trust = Math.min(1, next.k * 2);
    // pack sag at the new operating point → full-throttle limits. Under-relaxed (factor ½): with a weak (cold, low-SOC)
    // pack, thrust at the voltage limit → power → sag → limit is a fixed point with loop gain beyond −1, which plain
    // substitution turns into an oscillation
    const Vn = busVoltageOf(P, cur.ev);
    if (Math.abs(Vn - P.Vbus) > 1e-3 * P.actx.ctx.Vbus) { P.Vbus += 0.5 * (Vn - P.Vbus); cur = ev(u); yc = proj(cur.rn); mc = merit(yc); }
    clampU();
    if (gain < 1e-5) { if (++stall >= 2) break; } else stall = 0;
  }
  // polish: restore the held rows (objective row held at its current value with weight 1)
  for (let pIt = 0; pIt < 10; pIt++) {
    if (heldViol(yc) < 0.3 * TOL_HELD) break;
    const B = jacobian();
    let ok = false;
    for (const kk of [1, 0.5, 0.25, 0.1]) {
      const u2 = stepTo(B, [0, ...target.map((t, j) => t - yc[j + 1])], kk);
      const p2 = ev(u2), y2 = proj(p2.rn);
      if (heldViol(y2) < heldViol(yc)) { u = u2; cur = p2; yc = y2; clampU(); ok = true; break; }
    }
    if (!ok) break;
  }
  const heldMaxOf = (y) => { let h = 0; for (let k = 1; k < nRows; k++) h = Math.max(h, excess(y, k)); return h; };
  // settle the bus voltage at the solution. The iteration relaxes P.Vbus, so it can lag the plant's loaded voltage and
  // leave the full-throttle caps too high (rotors the governors cannot hold). The plant voltage falls as the caps (and
  // with them the power) rise, so the consistent cap voltage V* (plant voltage at the clamped solution = V) is found by
  // bisection and taken from BELOW (caps at V ≤ V* — attainable, conservative by < 1e-4·E); then the held rows are
  // restored once more at those fixed caps.
  if (opts.trace) opts.trace({ preSettle: true, y: yc.slice(), held: heldViol(yc), sustain: cur.sustain, Vbus: P.Vbus, Vplant: busVoltageOf(P, cur.ev) });
  if (cur.sustain < -0.1 * SUSTAIN_TOL || busVoltageOf(P, cur.ev) < P.Vbus - 1e-4 * P.actx.ctx.Vbus) {
    const E = P.actx.ctx.Vbus, uS = Float64Array.from(u);
    const at = (V) => {
      P.Vbus = V;
      const ua = Float64Array.from(uS);
      const pa = ev(ua);
      for (let i = 0; i < P.nR; i++) if (ua[i] > pa.Tmax[i]) ua[i] = pa.Tmax[i];
      const pb = ev(ua);
      return { ua, pb, ok: busVoltageOf(P, pb.ev) >= V - 1e-4 * E && pb.sustain >= -SUSTAIN_TOL };
    };
    let hi = Math.max(P.Vbus, busVoltageOf(P, cur.ev)), lo = 0.5 * E;
    let best = at(lo);
    if (best.ok) {
      for (let b = 0; b < 14 && hi - lo > 1e-4 * E; b++) {
        const mid = 0.5 * (lo + hi), r = at(mid);
        if (r.ok) { lo = mid; best = r; } else hi = mid;
      }
      P.Vbus = lo; u = best.ua; cur = best.pb; yc = proj(cur.rn);
    } else { P.Vbus = hi; cur = ev(u); yc = proj(cur.rn); }
    for (let pIt = 0; pIt < 6 && heldViol(yc) >= 0.3 * TOL_HELD; pIt++) {
      let ok = false;
      const B = jacobian();
      for (const kk of [0.5, 0.25, 0.1]) {
        const u2 = stepTo(B, [0, ...target.map((t, j) => t - yc[j + 1])], kk);
        const p2 = ev(u2), y2 = proj(p2.rn);
        if (heldViol(y2) < heldViol(yc)) { u = u2; cur = p2; yc = y2; clampU(); ok = true; break; }
      }
      if (!ok) break;
    }
  }
  if (opts.trace) opts.trace({ postSettle: true, y: yc.slice(), held: heldViol(yc), sustain: cur.sustain, Vbus: P.Vbus, Vplant: busVoltageOf(P, cur.ev) });
  let heldMax = heldMaxOf(yc), backoff = null;
  const attainable = (p, y) => heldMaxOf(y) <= TOL_HELD_OK && p.sustain >= -SUSTAIN_TOL;
  // back-off: not attainable (held rows outside the tolerance, or a rotor the plant cannot hold at that speed) → the
  // largest λ on the segment trim → u (bisection) that is. The trim itself holds the rows exactly and its rotors are
  // governed, so this returns an ATTAINABLE, conservative margin
  if (!attainable(cur, yc)) {
    const u0 = Float64Array.from(P.u0); for (let i = 0; i < P.nR; i++) if (u0[i] > P.base.Tmax[i]) u0[i] = P.base.Tmax[i];
    let lo = 0, hi = 1, bestL = null;
    for (let b = 0; b < 12; b++) {
      const lam = 0.5 * (lo + hi);
      const ul = u0.map((x, c) => x + lam * (u[c] - x));
      const pl = ev(ul), yl = proj(pl.rn);
      if (opts.trace) opts.trace({ backoff: lam, held: heldMaxOf(yl), sustain: pl.sustain, y: yl.slice() });
      if (heldMaxOf(yl) <= TOL_HELD && pl.sustain >= -SUSTAIN_TOL) { lo = lam; bestL = { lam, u: ul, p: pl, y: yl }; } else hi = lam;
    }
    if (bestL) { backoff = bestL.lam; u = bestL.u; cur = bestL.p; yc = bestL.y; }
    heldMax = heldMaxOf(yc);
  }
  const sustain = cur.sustain;
  const forceUsed = slackRows.filter((k) => !isBusRow(rows[k])).map((k) => (yc[k] - target[k - 1]) * P.W);   // N moved within the band
  const busFrac = cur.rn[6];
  const limiting = [];
  if (Number.isFinite(P.Plim) && busFrac > 0.995) limiting.push('bus@limit');
  if (backoff != null) limiting.push(`backoff λ=${backoff.toFixed(3)}`);
  for (const c of free) {
    const [lo, hi] = boundsAt(P, cur, c);
    const tolB = c < P.nR ? 0.01 * P.actx.Tnom[c] : 0.25 * DEG;
    const name = c < P.nR ? P.actx.model.rotors[c].name : P.actx.model.servos[c - P.nR].name;
    if (u[c] >= hi - tolB) limiting.push(`${name}${c < P.nR ? '@max' : '@hi'}`);
    else if (u[c] <= lo + tolB) limiting.push(`${name}${c < P.nR ? '@idle' : '@lo'}`);
  }
  P.Vbus = Vtrim;
  const valueN = s * (yc[0] - yBase[0]);
  return { value: valueN * unit, valueN, held: heldMax, sustain, converged: heldMax <= TOL_HELD_OK && sustain >= -SUSTAIN_TOL, backoff, forceUsed, busFrac, iterations: it, evals, u: Array.from(u), limiting, Vbus: busVoltageOf(P, cur.ev) };
}

// ============================================================================================ gust requirement
/**
 * Moment change (body, N·m) of sharp-edged gusts at frozen attitude, rotor speeds and actuators (P.u0), and the
 * resulting per-axis requirement. Hover: 8 horizontal headings at gustHoverH plus ±gustHoverV vertical; other points:
 * ±x, ±y, ±z world at gustFlight. Returns { cases: [{ dir, wind, dM }], need: { pos[3], neg[3] } (N·m the actuators
 * must add in that direction), worst: { pos[3], neg[3] } (case labels) }.
 */
export function gustMoments(P) {
  const R = AUTHORITY_REQUIREMENTS;
  const env0 = P.actx.ctx.env;
  const cases = [];
  const add = (dir, wind) => {
    const p = evalU(P, P.u0, { ...env0, windNED: wind });
    const dM = [0, 1, 2].map((k) => p.ev.Mbody[k] - P.base.ev.Mbody[k]);
    cases.push({ dir, wind, dM });
  };
  if (P.spec.kind === 'hover') {
    for (let h = 0; h < 360; h += 45) {
      const g = R.gustHoverH, a = h * DEG;
      add(`from ${h}°`, [-g * Math.cos(a), -g * Math.sin(a), 0]);
    }
    add('updraft', [0, 0, -R.gustHoverV]); add('downdraft', [0, 0, R.gustHoverV]);
  } else {
    const g = R.gustFlight;
    add('head', [-g, 0, 0]); add('tail', [g, 0, 0]); add('from right', [0, -g, 0]); add('from left', [0, g, 0]);
    add('updraft', [0, 0, -g]); add('downdraft', [0, 0, g]);
  }
  const need = { pos: [0, 0, 0], neg: [0, 0, 0] }, worst = { pos: [null, null, null], neg: [null, null, null] };
  for (const c of cases) {
    for (let k = 0; k < 3; k++) {
      if (-c.dM[k] > need.pos[k]) { need.pos[k] = -c.dM[k]; worst.pos[k] = c.dir; }
      if (c.dM[k] > need.neg[k]) { need.neg[k] = c.dM[k]; worst.neg[k] = c.dir; }
    }
  }
  return { cases, need, worst };
}

/**
 * Angular-acceleration floor (rad/s², body axes) at a point: multicopter / airplane-mode loops. Tailsitter out of airplane
 * mode: body x turns from the roll axis (level) into the heading axis (nose up), so the roll and yaw floors are blended
 * with s² = sin²(elevation of body x), the same blend the controller applies to its body-x / body-z allocation weights
 * (controller._tsWv: 100 − 95 s², 5 + 95 s²).
 */
export function floorAlphaOwn(P) {
  // the design's OWN tuned loops (model.control over DEFAULT_CONTROL), applied per body axis exactly as the
  // AttitudeController does (it does not swap axes for a nose-up tailsitter: body x keeps the roll gains)
  const c = P.actx.control;
  if (P.spec.mode === 'fw') return [c.fwRateBW[0] * c.fwAttBW[0] * ATT_ERR, c.fwRateBW[1] * c.fwAttBW[1] * ATT_ERR, c.fwRateBW[2] * 10 * DEG];
  return [0, 1, 2].map((k) => c.mcRateBW[k] * c.mcAttBW[k] * ATT_ERR);
}

/** Common-reference stabilisation floor (rad/s², body axes); see the header and AUTHORITY_REQUIREMENTS. */
export function floorAlpha(P) {
  const R = AUTHORITY_REQUIREMENTS;
  if (P.spec.mode === 'fw') return R.floorFw.slice();
  const f = R.floorMc.slice();
  if (P.actx.model.vtolType === 'tailsitter') {
    const xb = qRotate(P.q, [1, 0, 0]);
    const s2 = xb[2] * xb[2];
    return [f[2] * s2 + f[0] * (1 - s2), f[1], f[0] * s2 + f[2] * (1 - s2)];
  }
  return f;
}

// ============================================================================================ linear cross-check
/**
 * Rotor thrust reachable within `dt` from the trim speed: full duty at the trim's loaded bus voltage with the phase-
 * current limit (spin-up) and the ESC's braking current limit −min(I_brake, ΩK_t/R_m) plus the aero torque (spin-down;
 * aero torque alone for a free-wheeling ESC), integrated at the trim inflow. Returns [Tlo, Thi] (N).
 */
export function rotorReach(P, i, dt) {
  const { model, ctx } = P.actx;
  const r = model.rotors[i], mo = r.motor;
  const Kt = kvToKt(mo.Kv), Rm = mo.Rm, I0 = mo.I0 ?? 0, Imax = mo.Imax ?? 1e9, Ib = brakeCurrentLimit(mo, r);
  const J = r.J > 0 ? r.J : 1e-3;
  const servo = P.u0.subarray(P.nR, P.nR + P.nS);
  const { axis } = rotorAxisAndHub(r, servo);
  const airVel = qRotateInv(P.q, P.velNED);
  const Om0 = P.base.Om[i];
  const n = 20, h = dt / n;
  let up = Om0, dn = Om0;
  for (let k = 0; k < n; k++) {
    const Qu = rotorAero(r, up, airVel, axis, ctx.rho).Q;
    up += (h * (Kt * (Math.min((P.Vbus - up * Kt) / Rm, Imax) - I0) - Qu)) / J;
    const Qd = rotorAero(r, dn, airVel, axis, ctx.rho).Q;
    const brake = r.escBrake === false ? 0 : Kt * Math.min(Ib, (Math.max(0, dn) * Kt) / Rm);
    dn = Math.max(0, dn - (h * (Qd + brake + Kt * I0)) / J);
  }
  const Thi = Math.min(P.base.Tmax[i], Math.max(0, rotorAero(r, up, airVel, axis, ctx.rho).T));
  const Tlo = Math.max(IDLE_FRAC * P.actx.Tnom[i], Math.max(0, rotorAero(r, dn, airVel, axis, ctx.rho).T));
  return [Math.min(Tlo, P.u0[i]), Math.max(Thi, P.u0[i])];
}

/**
 * Linear attainable margins from the controller's effectiveness matrix (control/effectiveness.js) at the trim: the
 * same objective / held rows as maxWrench, the box [lo − u0, hi − u0] (static) or the rate-limited box (servo rate ×
 * dt, rotorReach) when opts.rateLimited. Solved with the same lexicographic WLS (one step, no re-linearisation).
 * Returns { moments: [{ pos, neg }] (N·m), collective (N), B (6 × m physical), cols, sigma (singular values of the
 * controlled rows — held force rows + moments — of the normalised B) }.
 */
export function linearMargins(P, opts = {}) {
  const { model, real } = P.actx;
  const dt = opts.dt ?? AUTHORITY_REQUIREMENTS.rateHorizonS;
  const servoCols = P.free.filter((c) => c >= P.nR).map((c) => c - P.nR);
  const servo = Float64Array.from(P.u0.subarray(P.nR, P.nR + P.nS));
  const st = { q: P.q, vel: P.velNED, omega: [0, 0, 0] };
  const env = { ...P.actx.ctx.env, windNED: [0, 0, 0] };
  const airVel = qRotateInv(P.q, P.velNED);
  const T = Array.from(P.u0.subarray(0, P.nR), (x, i) => (P.allowed[i] ? Math.min(x, P.base.Tmax[i]) : 0));
  const kQ = model.rotors.map((r, i) => {
    const { axis } = rotorAxisAndHub(r, servo);
    const Om = P.base.Om[i];
    const a = rotorAero(r, Om, airVel, axis, P.actx.ctx.rho), b = rotorAero(r, Om * 1.02 + 0.5, airVel, axis, P.actx.ctx.rho);
    const kq0 = a.T > 0.5 ? a.Q / a.T : 0.02;
    return b.T - a.T > 1e-3 ? clamp((b.Q - a.Q) / (b.T - a.T), 0.3 * kq0, 3 * kq0) : kq0;
  });
  const plan = buildEffectivenessPlan(model);
  const { B } = computeEffectiveness(model, real, plan, st, env, servo, T, kQ, P.base.ev.rotorStates, servoCols);
  // columns: all rotors then servoCols; keep the free ones
  const colIdx = [], lo = [], hi = [], sc = [];
  P.free.forEach((c) => {
    const col = c < P.nR ? c : P.nR + servoCols.indexOf(c - P.nR);
    colIdx.push(col);
    let a, b;
    if (c < P.nR) {
      [a, b] = opts.rateLimited ? rotorReach(P, c, dt) : boundsAt(P, P.base, c);
    } else {
      const j = c - P.nR, sv = model.servos[j];
      a = P.servoLo[j]; b = P.servoHi[j];
      if (opts.rateLimited) { const mv = (sv.rate ?? 5) * dt; a = Math.max(a, P.u0[c] - mv); b = Math.min(b, P.u0[c] + mv); }
    }
    lo.push(Math.min(0, a - P.u0[c])); hi.push(Math.max(0, b - P.u0[c])); sc.push(varScale(P, c));
  });
  const nrm = [1 / P.W, 1 / P.W, 1 / P.W, 1 / (P.W * P.Lref), 1 / (P.W * P.Lref), 1 / (P.W * P.Lref)];
  const Bn = B.map((row, r) => colIdx.map((col, n) => row[col] * nrm[r] * sc[n]));
  const solve = (objective, s) => {
    const { obj, held, band, unit } = rowsFor(P, objective, { bus: false });   // the effectiveness matrix has no bus row
    const rows = [obj, ...held];
    const slack = [];
    band.forEach((b, kk) => { if (b > 0) slack.push(kk + 1); });
    const Bq = rows.map((row, r) => [...colIdx.map((_, n) => row.reduce((acc, x, rr) => acc + x * Bn[rr][n], 0)), ...slack.map((k) => (k === r ? 1 : 0))]);
    const nA = colIdx.length + slack.length;
    const res = wlsAlloc({ B: Bq, v: [2 * s, ...held.map(() => 0)], Wv: [1, ...held.map(() => WH)], Wu: new Array(nA).fill(1e-3), ud: new Array(nA).fill(0),
      umin: [...lo.map((x, n) => x / sc[n]), ...slack.map((k) => -band[k - 1])], umax: [...hi.map((x, n) => x / sc[n]), ...slack.map((k) => band[k - 1])], gamma: 1, maxIter: 100 });
    const nU = colIdx.length;
    const y = Bq.map((row) => row.slice(0, nU).reduce((acc, x, n) => acc + x * res.u[n], 0));
    return { value: s * y[0] * unit, held: Math.max(0, ...y.slice(1).map((x, kk) => Math.max(0, Math.abs(x) - band[kk]))), du: res.u.slice(0, nU).map((x, n) => x * sc[n]) };
  };
  const moments = [0, 1, 2].map((k) => {
    const a = solve({ type: 'moment', axis: k }, 1), b = solve({ type: 'moment', axis: k }, -1);
    return { pos: a.value, neg: b.value, duPos: a.du, duNeg: b.du };
  });
  const colSol = solve({ type: 'collective' }, 1);
  const collective = colSol.value;
  // conditioning of the CONTROLLED rows (the held force rows of this phase + the three moments); the free force rows
  // (e.g. F_x, F_y in hover) are produced through the attitude and have no actuator route by design
  const ctrlRows = [...heldForceRows(P).map((row) => row.indexOf(1)), 3, 4, 5];
  let sigma = null;
  try { sigma = singularValues(ctrlRows.map((r) => Bn[r])); } catch { sigma = null; }
  return { moments, collective, duCollective: colSol.du, sigma, cols: P.free.map((c) => (c < P.nR ? model.rotors[c].name : model.servos[c - P.nR].name)) };
}

// ============================================================================================ open-loop linearisation
const LIN_STEPS = { v: 0.2, w: 0.02, d: 0.01, omFrac: 0.01, eps: 0.005 };
const LONG = [0, 2, 4, 7], LAT = [1, 3, 5, 6];   // indices in the 8 rigid states [u, v, w, p, q, r, δx, δy]

function rotVecQ(d) {
  const a = Math.hypot(d[0], d[1], d[2]);
  if (a < 1e-15) return [1, 0, 0, 0];
  return qFromAxisAngle([d[0] / a, d[1] / a, d[2] / a], a);
}

/**
 * Jacobian of the open-loop plant about a steady trim point (P.accel must be 0): rotor-speed commands and servos frozen.
 * States [u, v, w (body velocity), p, q, r, δx, δy, δz (world-frame rotation vector, q = exp(δ) ⊗ q₀), Ω_running…,
 * ε_lagged…]: with body-frame velocities a heading change δz rotates the velocity with the airframe, so it is exactly neutral.
 * v̇_b = R(q)ᵀ v̇_NED − ω × v_b, δ̇ = R(q₀) ω (first order at ω₀ = 0).
 * Aerodynamic states of the plant (F15, model.aero): the lagged downwash angles (model.aero.downwashLag) are explicit states
 * (ε̇ = (ε_qs − ε)/τ_d from evaluate().aeroStateDot, deviation from their static equilibrium at the trim); the separation
 * states (model.aero.dynamicStall) are taken quasi-static, at the static equilibrium of each perturbed flow (they bound a
 * logistic attached weight that is clamped at 1, so a finite-difference Jacobian through them is not defined at an
 * attached-flow trim, where the forces are exponentially insensitive to them; the time-domain check flies them dynamic).
 * Returns { A, names, Ared (8 × 8 rigid, rotors and lagged-downwash states residualised, i.e. quasi-steady), headingColumnNorm
 * (|∂f/∂δz|, ≈ 0), running, aero: { idx (offsets in state.aeroState), x0 (static equilibrium at the trim) } | null }.
 */
export function linearize(P, opts = {}) {
  const { model, real, ctx } = P.actx;
  const st0 = P.state;
  const servo0 = Float64Array.from(P.u0.subarray(P.nR, P.nR + P.nS));
  const Om0 = Float64Array.from(P.base.Om);
  const vb0 = qRotateInv(P.q, P.velNED);
  const running = [];
  for (let i = 0; i < P.nR; i++) if (Om0[i] > 1) running.push(i);
  const cmd = { rotorOmegaCmd: Om0, servoCmd: servo0 };
  if (typeof real.setBatteryCurrentHint === 'function' && Number.isFinite(P.base.ev.Ibatt)) real.setBatteryCurrentHint(P.base.ev.Ibatt);
  const nb = 9 + running.length;
  const rigidState = (x) => {
    const st = { ...st0 };
    const q = qMul(rotVecQ([x[6], x[7], x[8]]), P.q);
    const vb = [vb0[0] + x[0], vb0[1] + x[1], vb0[2] + x[2]];
    st.q = q; st.vel = qRotate(q, vb); st.omega = [x[3], x[4], x[5]];
    const W = Float64Array.from(Om0);
    running.forEach((i, kk) => { W[i] = Math.max(0, Om0[i] + x[9 + kk]); });
    st.rotorW = W; st.servo = servo0; st.servoRate = new Float64Array(P.nS);
    return { st, q, vb };
  };
  // aerodynamic states (F15, see above): lagged downwash angles explicit, separation states quasi-static
  const AS = real.aeroStates && real.aeroStates.nStates > 0 && typeof real.aeroEquilibrium === 'function' ? real.aeroStates : null;
  const aIdx = AS && AS.downwashLag ? AS.downwashOffsets.filter((o) => o >= 0) : [];
  const aName = AS && AS.downwashLag ? AS.downwashOffsets.map((o, k) => (o >= 0 ? `eps_${model.surfaces[k].name}` : null)).filter((x) => x) : [];
  const xa0 = AS ? real.aeroEquilibrium(rigidState(new Array(nb).fill(0)).st, cmd, ctx.env) : null;
  const n = nb + aIdx.length;
  const f = (x) => {
    const { st, q, vb } = rigidState(x);
    const w = st.omega;
    if (AS) {
      const a = AS.nSeparation > 0 ? real.aeroEquilibrium(st, cmd, ctx.env) : Float64Array.from(xa0);
      aIdx.forEach((o, kk) => { a[o] = xa0[o] + x[nb + kk]; });
      st.aeroState = a;
    }
    const ev = real.evaluate(st, cmd, ctx.env);
    const ab = qRotateInv(q, ev.vDotNED);
    const vd = [ab[0] - (w[1] * vb[2] - w[2] * vb[1]), ab[1] - (w[2] * vb[0] - w[0] * vb[2]), ab[2] - (w[0] * vb[1] - w[1] * vb[0])];
    const wW = qRotate(P.q, w);
    const out = [vd[0], vd[1], vd[2], ev.omegaDot[0], ev.omegaDot[1], ev.omegaDot[2], wW[0], wW[1], wW[2]];
    running.forEach((i) => {
      const ro = ev.rotors[i];
      const wd = ev.rotorOmegaDot ? ev.rotorOmegaDot[i] : Number.isFinite(ro.omegaDot) ? ro.omegaDot : (ro.Qm - ro.Q) / model.rotors[i].J;
      out.push(wd);
    });
    for (const o of aIdx) out.push(ev.aeroStateDot ? ev.aeroStateDot[o] : 0);
    return out;
  };
  const steps = [LIN_STEPS.v, LIN_STEPS.v, LIN_STEPS.v, LIN_STEPS.w, LIN_STEPS.w, LIN_STEPS.w, LIN_STEPS.d, LIN_STEPS.d, LIN_STEPS.d,
    ...running.map((i) => Math.max(2, LIN_STEPS.omFrac * Om0[i])), ...aIdx.map(() => LIN_STEPS.eps)];
  const A = Array.from({ length: n }, () => new Array(n).fill(0));
  for (let j = 0; j < n; j++) {
    const xp = new Array(n).fill(0), xm = new Array(n).fill(0);
    xp[j] = steps[j]; xm[j] = -steps[j];
    const fp = f(xp), fm = f(xm);
    for (let i = 0; i < n; i++) A[i][j] = (fp[i] - fm[i]) / (2 * steps[j]);
  }
  const headingColumnNorm = Math.hypot(...A.map((row) => row[8]));
  // rigid 8 states (δz dropped) with the fast states (rotor speeds, lagged downwash angles) residualised
  const rig = [0, 1, 2, 3, 4, 5, 6, 7], rot = [...running.map((_, kk) => 9 + kk), ...aIdx.map((_, kk) => nb + kk)];
  let Ared = rig.map((i) => rig.map((j) => A[i][j]));
  if (rot.length) {
    const A22i = matInverse(rot.map((i) => rot.map((j) => A[i][j])));
    if (A22i) {
      const A12 = rig.map((i) => rot.map((j) => A[i][j])), A21 = rot.map((i) => rig.map((j) => A[i][j]));
      const corr = matMulD(matMulD(A12, A22i), A21);
      Ared = Ared.map((row, i) => row.map((x, j) => x - corr[i][j]));
    }
  }
  const names = ['u', 'v', 'w', 'p', 'q', 'r', 'dx', 'dy', 'dz', ...running.map((i) => `Om_${model.rotors[i].name}`), ...aName];
  return { A, names, Ared, headingColumnNorm, running, vb0, aero: AS ? { idx: aIdx, x0: xa0 } : null };
}

function modeEntry(lam, label, extra = {}) {
  const wn = Math.hypot(lam.re, lam.im);
  const osc = Math.abs(lam.im) > 1e-9;
  return {
    label, re: lam.re, im: Math.abs(lam.im), wn, zeta: osc ? -lam.re / wn : null, oscillatory: osc,
    periodS: osc ? (2 * Math.PI) / Math.abs(lam.im) : null,
    timeConstantS: !osc && lam.re < 0 ? -1 / lam.re : null,
    doubleS: lam.re > 1e-9 ? Math.LN2 / lam.re : null,
    stable: lam.re < 0, ...extra,
  };
}

/** Group eigenvalues into modes: complex pairs (one entry, im > 0) and real roots. */
function groupModes(eigs) {
  const out = [];
  for (const e of eigs) {
    if (Math.abs(e.im) <= 1e-9 * Math.max(1, Math.abs(e.re))) out.push({ re: e.re, im: 0 });
    else if (e.im > 0) out.push({ re: e.re, im: e.im });
  }
  return out;
}

/**
 * Open-loop modes from the residualised rigid-body matrix: longitudinal block (u, w, q, δy) and lateral block
 * (v, p, r, δx). Labels: airplane mode (opts.regime 'fw') short period / phugoid (by the speed-to-AoA ratio of the
 * eigenvector), Dutch roll / roll subsidence / spiral; hover heave, pitch–surge, heading, roll–sway.
 * Returns { longitudinal: [mode], lateral: [mode], coupling, fullRigid: [eigs], rotorPoles: [eigs] }.
 */
export function openLoopModes(P, lin, opts = {}) {
  const regime = opts.regime ?? (P.spec.mode === 'fw' ? 'fw' : 'hover');
  const Ar = lin.Ared;
  const sub = (idx) => idx.map((i) => idx.map((j) => Ar[i][j]));
  const V = Math.max(1, Math.hypot(...P.velNED));
  // coupling between the blocks (states scaled: velocity / V, rates 1 rad/s, angles 0.1 rad)
  const sc = [V, V, V, 1, 1, 1, 0.1, 0.1];   // u, v, w / V; rates 1 rad/s; angles 0.1 rad
  let inB = 0, offB = 0;
  for (let i = 0; i < 8; i++) for (let j = 0; j < 8; j++) {
    const a = (Ar[i][j] * sc[j]) / sc[i];
    const same = LONG.includes(i) === LONG.includes(j);
    if (same) inB += a * a; else offB += a * a;
  }
  const coupling = Math.sqrt(offB / Math.max(inB, 1e-30));
  const label = (idx, kind) => {
    const M = sub(idx);
    const modes = groupModes(eigenvalues(M));
    const vecs = modes.map((m) => eigenvector(M, m));
    const mag = (vec, k) => Math.hypot(vec.re[k], vec.im[k]);
    const out = [];
    if (kind === 'long') {
      // states [u, w, q, δy] (body velocity): ΔV = (u₀Δu + w₀Δw)/V, Δα = (u₀Δw − w₀Δu)/V², world vertical velocity from R(q₀)
      const vb0 = lin.vb0, V2 = Math.max(1e-6, vb0[0] * vb0[0] + vb0[2] * vb0[2]);
      const xb = qRotate(P.q, [1, 0, 0]), zb = qRotate(P.q, [0, 0, 1]);
      modes.forEach((m, n) => {
        const v = vecs[n];
        const cpx = (k) => [v.re[k], v.im[k]];
        const du = cpx(0), dw = cpx(1);
        const dVc = [(vb0[0] * du[0] + vb0[2] * dw[0]) / Math.sqrt(V2), (vb0[0] * du[1] + vb0[2] * dw[1]) / Math.sqrt(V2)];
        const dAc = [(vb0[0] * dw[0] - vb0[2] * du[0]) / V2, (vb0[0] * dw[1] - vb0[2] * du[1]) / V2];
        const ratio = (Math.hypot(...dVc) / V) / Math.max(Math.hypot(...dAc), 1e-12);
        let lab;
        const vz = Math.hypot(xb[2] * du[0] + zb[2] * dw[0], xb[2] * du[1] + zb[2] * dw[1]);
        const heave = vz / (Math.hypot(du[0], du[1], dw[0], dw[1]) + 1e-12);
        if (regime === 'fw') lab = ratio > 1 ? (m.im === 0 && m.re > 0 ? 'speed–pitch divergence' : 'phugoid') : 'short period';
        else lab = 'pitch–surge';
        out.push(modeEntry(m, lab + (m.im || lab.endsWith('divergence') ? '' : ' (real)'), { speedToAoA: ratio, heaveShare: heave }));
      });
      // hover: the real root with the largest world-vertical velocity share is the heave subsidence (the front/rear
      // rotor asymmetry of a 2+2 or a tailsitter couples heave into pitch, so a fixed threshold misses it)
      if (regime !== 'fw') {
        const reals = out.filter((x) => !x.oscillatory);
        const hv = reals.reduce((a, b) => (!a || b.heaveShare > a.heaveShare ? b : a), null);
        if (hv && hv.heaveShare > 0.5) hv.label = 'heave';
      }
    } else {
      // states [v, p, r, δx]; heading rate = ω · (world up in body axes)
      const upB = qRotateInv(P.q, [0, 0, -1]);
      modes.forEach((m, n) => {
        const v = vecs[n];
        const p = [v.re[1], v.im[1]], r = [v.re[2], v.im[2]];
        const wUp = Math.hypot(p[0] * upB[0] + r[0] * upB[2], p[1] * upB[0] + r[1] * upB[2]);
        const wAll = Math.hypot(p[0], p[1], r[0], r[1]) + 1e-12;
        let lab;
        if (regime === 'fw') lab = m.im ? 'Dutch roll' : '';
        else lab = m.im === 0 && wUp / wAll > 0.9 ? 'heading' : 'roll–sway';
        out.push(modeEntry(m, lab + (regime !== 'fw' && !m.im ? ' (real)' : ''), { betaToPhi: (mag(v, 0) / V) / Math.max(mag(v, 3), 1e-12) }));
      });
      if (regime === 'fw') {
        const reals = out.filter((x) => !x.oscillatory).sort((a, b) => Math.abs(b.re) - Math.abs(a.re));
        const cplx = out.filter((x) => x.oscillatory).sort((a, b) => b.betaToPhi - a.betaToPhi);
        if (reals.length >= 2) { reals[0].label = 'roll subsidence'; reals[reals.length - 1].label = 'spiral'; for (const x of reals.slice(1, -1)) x.label = 'Dutch roll (real)'; }
        else if (reals.length === 1) reals[0].label = 'roll/spiral (real)';
        cplx.forEach((x, kk) => { x.label = kk === 0 ? 'Dutch roll' : 'roll–spiral (lateral phugoid)'; });
      }
    }
    return out.sort((a, b) => b.wn - a.wn);
  };
  // dimensional stability derivatives of the residualised plant (per unit mass / inertia: 1/s, rad/(s·m), …)
  const ix = { u: 0, v: 1, w: 2, p: 3, q: 4, r: 5 };
  const d = (row, col) => Ar[ix[row]][ix[col]];
  const derivatives = {
    Xu: d('u', 'u'), Xw: d('u', 'w'), Zu: d('w', 'u'), Zw: d('w', 'w'), Mu: d('q', 'u'), Mw: d('q', 'w'), Mq: d('q', 'q'),
    Yv: d('v', 'v'), Lv: d('p', 'v'), Nv: d('r', 'v'), Lp: d('p', 'p'), Lr: d('p', 'r'), Np: d('r', 'p'), Nr: d('r', 'r'),
  };
  const fullRigid = groupModes(eigenvalues(Ar));
  // rotor-speed (governor + rotor inertia) poles: eigenvalues of the rotor-speed block of A, the fast subsystem that the
  // residualisation removes
  const rot = lin.running.map((_, kk) => 9 + kk);
  const rotorPoles = rot.length ? groupModes(eigenvalues(rot.map((i) => rot.map((j) => lin.A[i][j])))) : [];
  return { longitudinal: label(LONG, 'long'), lateral: label(LAT, 'lat'), coupling, fullRigid, rotorPoles, regime, headingColumnNorm: lin.headingColumnNorm, derivatives };
}

/**
 * Contributions to the pitching-moment speed derivative ∂M_y/∂u (N·m per m/s, body u at constant w, rotor speeds and
 * actuators frozen, central difference ±0.5 m/s): rotors (hub × force + hub moment + reaction torque), lifting surfaces
 * by name, and the rest (bodies, gear). Explains the sign of M_u in the open-loop modes.
 */
export function pitchSpeedBreakdown(P, du = 0.5) {
  const { model, real, ctx } = P.actx;
  const servo0 = Float64Array.from(P.u0.subarray(P.nR, P.nR + P.nS));
  const Om0 = Float64Array.from(P.base.Om);
  const vb0 = qRotateInv(P.q, P.velNED);
  const parts = (dU) => {
    const st = { ...P.state, q: P.q, omega: [0, 0, 0], rotorW: Om0, servo: servo0, servoRate: new Float64Array(P.nS) };
    st.vel = qRotate(P.q, [vb0[0] + dU, vb0[1], vb0[2]]);
    const ev = real.evaluate(st, { rotorOmegaCmd: Om0, servoCmd: servo0 }, ctx.env);
    let rot = 0;
    const T = ev.rotors.map((r) => r.T);
    ev.rotors.forEach((r, i) => {
      const ro = model.rotors[i];
      const hx = r.hub, F = r.F || [0, 0, 0];
      rot += hx[2] * F[0] - hx[0] * F[2] + (r.Mhub ? r.Mhub[1] : 0) - ro.spin * (r.Q + ro.J * (r.omegaDot || 0)) * r.axis[1];
    });
    const surf = {};
    let sSum = 0;
    for (const sf of ev.surfaces) { surf[sf.name] = (surf[sf.name] || 0) + sf.M[1]; sSum += sf.M[1]; }
    return { total: ev.Mbody[1], rotors: rot, surf, rest: ev.Mbody[1] - rot - sSum, T, hubs: ev.rotors.map((r) => r.hub) };
  };
  const a = parts(du), b = parts(-du), c = parts(0);
  const g = (x, y) => (x - y) / (2 * du);
  const surfaces = {};
  for (const k of Object.keys(a.surf)) surfaces[k] = g(a.surf[k], b.surf[k]);
  const running = [];
  model.rotors.forEach((r, i) => { if (Om0[i] > 1) running.push({ name: r.name, T: c.T[i], dTdu: g(a.T[i], b.T[i]), hubZ: c.hubs[i][2] - 0 }); });
  return { total: g(a.total, b.total), rotors: g(a.rotors, b.rotors), surfaces, surfacesSum: Object.values(surfaces).reduce((x, y) => x + y, 0), rest: g(a.rest, b.rest), running };
}

/** World-frame rotation vector δ with q = exp(δ) ⊗ qRef. */
function rotVecBetween(q, qRef) {
  const qi = [qRef[0], -qRef[1], -qRef[2], -qRef[3]];
  let e = qMul(q, qi);
  if (e[0] < 0) e = e.map((x) => -x);
  const sn = Math.hypot(e[1], e[2], e[3]);
  if (sn < 1e-15) return [0, 0, 0];
  const ang = 2 * Math.atan2(sn, e[0]);
  return [(e[1] / sn) * ang, (e[2] / sn) * ang, (e[3] / sn) * ang];
}

/**
 * Time-domain check of the linearisation: the NONLINEAR plant (physics.step, RK4, the simulator's integrator) from the
 * trim with a small initial perturbation, rotor-speed commands and servos frozen exactly as in linearize(), against the
 * linear model x' = A x (same states, RK4 on A). The unperturbed trajectory is flown alongside and subtracted, so the
 * trim residual drift cancels. dx0: { stateName: value } over lin.names (e.g. { w: 0.3 }, { q: 0.05 }).
 * Returns { t[], names, nl[][], lin[][], peak[], errAbs[] (max |nl − lin| per state), relErr (per state: errAbs / peak),
 * relErrMax: max_j errAbs_j / scale_j over the largest normalised response max_j peak_j / scale_j (scales: 1 m/s, 0.1 rad/s,
 * 0.1 rad, 1 % of the trim rotor speed, 0.01 rad for a lagged downwash angle) }. Both plant trajectories start their
 * aerodynamic states (F15) at the static equilibrium of their initial flow; the linear model starts from that difference.
 */
export function timeDomainCheck(P, lin, dx0, opts = {}) {
  const { real, ctx } = P.actx;
  const T = opts.T ?? 1, dt = opts.dt ?? 0.002, every = opts.every ?? 5;
  const n = lin.names.length, nb = 9 + lin.running.length;
  const x0 = new Array(n).fill(0), named = new Array(n).fill(false);
  for (const [k, v] of Object.entries(dx0)) { const j = lin.names.indexOf(k); if (j < 0) throw new Error(`timeDomainCheck: unknown state ${k}`); x0[j] = v; named[j] = true; }
  const servo0 = Float64Array.from(P.u0.subarray(P.nR, P.nR + P.nS));
  const Om0 = Float64Array.from(P.base.Om);
  const vb0 = lin.vb0;
  const cmd = { rotorOmegaCmd: Om0, servoCmd: servo0 };
  const mk = (x) => {
    const q = qMul(rotVecQ([x[6], x[7], x[8]]), P.q);
    const W = Float64Array.from(Om0);
    lin.running.forEach((i, kk) => { W[i] = Math.max(0, Om0[i] + x[9 + kk]); });
    const st = real.initialState({ pos: [0, 0, -30], vel: qRotate(q, [vb0[0] + x[0], vb0[1] + x[1], vb0[2] + x[2]]), q, omega: [x[3], x[4], x[5]], rotorW: W, servo: servo0, battTempC: ctx.tempC });
    st.usedAh = ctx.usedAh;
    if (lin.aero) {
      // aerodynamic states (F15): the static equilibrium of the perturbed flow (what step() starts from with a null
      // aeroState), lagged downwash angles named in dx0 offset from the trim equilibrium; the linear initial condition of
      // the unnamed ones is set to match below
      const a = real.aeroEquilibrium(st, cmd, ctx.env);
      lin.aero.idx.forEach((o, kk) => { if (named[nb + kk]) a[o] = lin.aero.x0[o] + x[nb + kk]; });
      st.aeroState = a;
    }
    return st;
  };
  const coords = (st, ref) => {
    const vb = qRotateInv(st.q, st.vel), vr = qRotateInv(ref.q, ref.vel);
    const dd = rotVecBetween(st.q, ref.q);
    const out = [vb[0] - vr[0], vb[1] - vr[1], vb[2] - vr[2], st.omega[0] - ref.omega[0], st.omega[1] - ref.omega[1], st.omega[2] - ref.omega[2], dd[0], dd[1], dd[2]];
    lin.running.forEach((i) => out.push(st.rotorW[i] - ref.rotorW[i]));
    if (lin.aero) for (const o of lin.aero.idx) out.push(st.aeroState[o] - ref.aeroState[o]);
    return out;
  };
  const A = lin.A;
  const fl = (x) => A.map((row) => row.reduce((acc, a, j) => acc + a * x[j], 0));
  const rk4 = (x) => {
    const k1 = fl(x), k2 = fl(x.map((v, i) => v + 0.5 * dt * k1[i])), k3 = fl(x.map((v, i) => v + 0.5 * dt * k2[i])), k4 = fl(x.map((v, i) => v + dt * k3[i]));
    return x.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  };
  if (typeof real.setBatteryCurrentHint === 'function' && Number.isFinite(P.base.ev.Ibatt)) real.setBatteryCurrentHint(P.base.ev.Ibatt);
  let sp = mk(x0), sr = mk(new Array(n).fill(0)), xl = x0.slice();
  // the plant's initial aero-state deviation (equilibrium of the perturbed flow) is the linear model's initial condition
  if (lin.aero) lin.aero.idx.forEach((o, kk) => { xl[nb + kk] = sp.aeroState[o] - sr.aeroState[o]; });
  const t = [0], nl = [coords(sp, sr)], li = [xl.slice()];
  const steps = Math.round(T / dt);
  for (let k = 1; k <= steps; k++) {
    sp = real.step(sp, cmd, ctx.env, dt);
    sr = real.step(sr, cmd, ctx.env, dt);
    xl = rk4(xl);
    if (k % every === 0) { t.push(k * dt); nl.push(coords(sp, sr)); li.push(xl.slice()); }
  }
  // normalised responses: velocities / 1 m/s, rates / 0.1 rad/s, angles / 0.1 rad, rotor speeds / 1 % of trim, lagged
  // downwash angles / 0.01 rad
  const scale = lin.names.map((nm, j) => (j < 3 ? 1 : j < 6 ? 0.1 : j < 9 ? 0.1 : j < nb ? Math.max(1, 0.01 * Om0[lin.running[j - 9]]) : 0.01));
  const peak = lin.names.map((_, j) => Math.max(...nl.map((r) => Math.abs(r[j]))));
  const errAbs = lin.names.map((_, j) => Math.max(...nl.map((r, k) => Math.abs(r[j] - li[k][j]))));
  const relErr = lin.names.map((_, j) => (peak[j] > 0 ? errAbs[j] / peak[j] : 0));
  const big = Math.max(...peak.map((p, j) => p / scale[j]));
  const considered = lin.names.map((_, j) => peak[j] / scale[j] > 0.05 * big);
  // headline: the largest state error in the normalised units, relative to the largest normalised response
  const errMaxNorm = Math.max(...errAbs.map((e, j) => e / scale[j])) / big;
  return { t, names: lin.names, nl, lin: li, peak, errAbs, scale, relErr, considered, relErrMax: errMaxNorm };
}

// ============================================================================================ study
/**
 * Front-transition schedule points (quasi-steady, accelerating at transition.accelFront along the track):
 *   tilt-rotor / tilt-wing: χ = max(tiltP1, χ_sched(V)) (the P1 phase of controller._frontOut), fuselage pitch held at
 *     pitchFront, every dv m/s from 0 to vTrans, plus the P2 end (χ = 1 with the lift rotors still available) at vTrans;
 *   quadplane: lift rotors + pusher at pitchFront; tailsitter: body pitch free (quasi-steady pitch-over).
 * Then airplane-mode points (steady) every dv m/s from above vTrans to below the cruise speed.
 */
export function transitionPoints(model, opts = {}) {
  const dv = opts.dv ?? 1;
  const tr = { ...DEFAULT_TRANSITION, ...(model.transition || {}) };
  const sched = tr.tiltSchedule || defaultTiltSchedule(tr);
  const type = model.vtolType;
  const vT = tr.vTrans, Vc = model.control?.cruiseSpeed ?? DEFAULT_CONTROL.cruiseSpeed;
  const out = [];
  const speeds = [];
  for (let V = 0; V < vT - 1e-9; V += dv) speeds.push(Math.round(V * 1000) / 1000);
  speeds.push(vT);
  const tilts = type === 'tiltrotor' || type === 'tiltwing';
  for (const V of speeds) {
    const chi = tilts ? Math.max(tr.tiltP1 ?? 0, scheduleFraction(sched, V)) : 0;
    out.push({ label: `front ${V} m/s`, kind: 'corridor', mode: 'all', V, chi, accel: tr.accelFront, theta: type === 'tailsitter' ? null : tr.pitchFront });
  }
  if (tilts) out.push({ label: `P2 end ${vT} m/s`, kind: 'corridor', mode: 'all', V: vT, chi: 1, accel: tr.accelFront, theta: tr.pitchFront });
  for (let V = Math.floor(vT / dv + 1e-9) * dv + dv; V < Vc - 1e-9; V += dv) out.push({ label: `FW ${V} m/s`, kind: 'fw', mode: 'fw', V, chi: 1, accel: 0, theta: null });
  return out;
}

const trimOk = (r) => !!(r && r.converged);

/** Trim for a transition / airplane-mode point (spec from transitionPoints), warm-started; null if none converges. */
export function trimForSpec(actx, spec, warm = null) {
  const { ctx, model } = actx;
  const ts = model.vtolType === 'tailsitter';
  actx.ext.Fw = [-model.mass * (spec.accel || 0), 0, 0];
  try {
    if (spec.mode === 'fw') {
      const r = fwTrim(ctx, spec.V, { warm: warm && warm.mode === 'fw' ? warm.warm : undefined });
      return trimOk(r) ? r : null;
    }
    const base = { V: spec.V, chi: spec.chi, mode: 'all', tiltRange: actx.tiltBand, iterations: 25 };
    const tries = [];
    if (spec.theta != null) {
      const fixed = { ...base, theta: spec.theta, freeTheta: false };
      tries.push({ ...fixed, warm: warm?.warm }, fixed);
      const win = model.vtolType === 'standard' ? [-8 * DEG, 16 * DEG] : [-6 * DEG, 10 * DEG];
      tries.push({ ...base, theta: spec.theta, thetaRange: win, warm: warm?.warm, fallback: 'theta free' }, { ...base, theta: spec.theta, thetaRange: win, fallback: 'theta free' });
    } else if (ts) {
      const th0 = warm ? warm.theta : 90 * DEG;
      tries.push({ ...base, theta: th0, warm: warm?.warm }, { ...base, theta: th0 });
      for (const td of [85, 65, 45, 28, 14, 6]) tries.push({ ...base, theta: td * DEG, thetaRange: [Math.max(-10, td - 12) * DEG, Math.min(100, td + 12) * DEG] });
    } else tries.push({ ...base, warm: warm?.warm }, base);
    let best = null;
    for (const o of tries) {
      const { fallback, ...opt } = o;
      const r = trimAt(ctx, opt);
      if (!trimOk(r)) continue;
      r.fallback = fallback || null;
      if (!ts) return r;
      // tailsitter: the converged pitch closest to the previous point (continuation along the pitch-over)
      const ref = warm ? warm.theta : 90 * DEG;
      if (!best || Math.abs(r.theta - ref) < Math.abs(best.theta - ref)) best = r;
      if (Math.abs(r.theta - ref) < 15 * DEG) break;
    }
    return best;
  } finally {
    actx.ext.Fw = [0, 0, 0];
  }
}

const r3 = (x) => (Number.isFinite(x) ? Math.round(x * 1000) / 1000 : null);
const START_FRACTIONS = [0.5, 1];   // extra margin-solver starts along the linear allocation (see analysePoint)
const STAB_EPS = 0.1;   // rad/s²: a margin below this counts as zero for the 'stabilisable' label

/**
 * Full authority analysis of one trim point. opts: { linear (true), rate (true) }.
 */
export function analysePoint(actx, tr, spec, opts = {}) {
  const { model } = actx;
  const P = makePoint(actx, tr, spec);
  const Iinv = actx.Iinv;
  const pos = [], neg = [], lim = { pos: [], neg: [] }, conv = [];
  // three starts per direction (the trim, half-way and all the way along the linear allocation of linearMargins): the residual has kinks
  // (strips entering a skewed slipstream, stall, rotor-table cells) where the local solver can stop short of the bound
  const lm = linearMargins(P);
  const startFrom = (du, f) => {
    const u = Float64Array.from(P.u0);
    P.free.forEach((c, n) => { const [lo, hi] = boundsAt(P, P.base, c); u[c] = clamp(P.u0[c] + f * du[n], Math.min(lo, P.u0[c]), Math.max(hi, P.u0[c])); });
    return u;
  };
  // a converged (attainable: held rows within tolerance, possibly after the back-off) solve beats a non-converged one,
  // then the largest value
  const pickBest = (runs) => runs.reduce((a, b) => (a.converged !== b.converged ? (a.converged ? a : b) : b.value > a.value ? b : a));
  const best = (k, sgn) => {
    // three starts: the trim, half-way and all the way along the linear allocation; the best converged solve wins
    const du = sgn > 0 ? lm.moments[k].duPos : lm.moments[k].duNeg;
    return pickBest([maxWrench(P, { type: 'moment', axis: k }, sgn), ...START_FRACTIONS.map((f) => maxWrench(P, { type: 'moment', axis: k }, sgn, { start: startFrom(du, f) }))]);
  };
  for (let k = 0; k < 3; k++) {
    const a = best(k, 1), b = best(k, -1);
    pos.push(a.value); neg.push(b.value); lim.pos.push(a.limiting); lim.neg.push(b.limiting); conv.push(a.converged && b.converged);
  }
  const col = pickBest([maxWrench(P, { type: 'collective' }, 1), ...START_FRACTIONS.map((f) => maxWrench(P, { type: 'collective' }, 1, { start: startFrom(lm.duCollective, f) }))]);
  const gust = gustMoments(P);
  const fa = floorAlpha(P);
  const floorNm = fa.map((a, k) => a / Iinv[k][k]);
  const reqPos = floorNm.map((f, k) => f + gust.need.pos[k]), reqNeg = floorNm.map((f, k) => f + gust.need.neg[k]);
  const fracPos = pos.map((m, k) => m / reqPos[k]), fracNeg = neg.map((m, k) => m / reqNeg[k]);
  const fracMin = fracPos.map((x, k) => Math.min(x, fracNeg[k]));
  const floorFrac = pos.map((m, k) => Math.min(m, neg[k]) / floorNm[k]);
  // secondary: the same margins against the design's own tuned attitude loops (+ the same gust share)
  const faOwn = floorAlphaOwn(P);
  const ownMin = pos.map((m, k) => Math.min(m / (faOwn[k] / Iinv[k][k] + gust.need.pos[k]), neg[k] / (faOwn[k] / Iinv[k][k] + gust.need.neg[k])));
  const out = {
    label: spec.label, kind: spec.kind, mode: P.spec.mode, V: r3(P.spec.V), chi: r3(P.spec.chi), thetaDeg: r3((tr.theta ?? 0) / DEG), accel: spec.accel || 0,
    trim: { feasible: !!tr.feasible, converged: !!tr.converged, satRotor: !!tr.satRotor, satSurface: !!tr.satSurface, thrustMargin: r3(tr.thrustMargin), PbusW: r3(tr.Pbus), fallback: tr.fallback || null,
      statusReason: tr.statusReason || null, VbusLoaded: r3(P.Vbus), busLimitW: Number.isFinite(P.Plim) ? r3(P.Plim) : null, busFrac: r3(P.base.rn[6]) },
    marginNm: { pos: pos.map(r3), neg: neg.map(r3) },
    alpha: { pos: pos.map((m, k) => r3(m * Iinv[k][k])), neg: neg.map((m, k) => r3(m * Iinv[k][k])) },
    limiting: lim, solverConverged: conv.every(Boolean) && col.converged,
    collective: { N: r3(col.value), g: r3(col.value / P.W), limiting: col.limiting },
    requirement: {
      floorAlpha: fa.map(r3), floorNm: floorNm.map(r3), gustPos: gust.need.pos.map(r3), gustNeg: gust.need.neg.map(r3),
      totalPos: reqPos.map(r3), totalNeg: reqNeg.map(r3), gustWorstPos: gust.worst.pos, gustWorstNeg: gust.worst.neg,
    },
    fraction: { pos: fracPos.map(r3), neg: fracNeg.map(r3), min: fracMin.map(r3), floorOnly: floorFrac.map(r3), ownGains: ownMin.map(r3), ownFloorAlpha: faOwn.map(r3) },
  };
  const minAll = Math.min(...fracMin);
  out.fraction.minAll = r3(minAll);
  out.fraction.axis = AXES[fracMin.indexOf(minAll)];
  if (opts.linear !== false) {
    out.linear = { pos: lm.moments.map((m) => r3(m.pos)), neg: lm.moments.map((m) => r3(m.neg)), collectiveN: r3(lm.collective) };
    // conditioning of the controlled wrench rows (held force rows + moments) of the normalised effectiveness
    out.sigma = lm.sigma ? lm.sigma.map(r3) : null;
  }
  if (opts.rate !== false) {
    const lr = linearMargins(P, { rateLimited: true });
    out.rate = { pos: lr.moments.map((m) => r3(m.pos)), neg: lr.moments.map((m) => r3(m.neg)), collectiveN: r3(lr.collective),
      alphaMin: lr.moments.map((m, k) => r3(Math.min(m.pos, m.neg) * Iinv[k][k])) };
  }
  const flags = [];
  fracMin.forEach((f, k) => {
    if (f < 1) flags.push(`${AXES[k]} INSUFFICIENT (${f.toFixed(2)})`);
    else if (f < AUTHORITY_REQUIREMENTS.limited) flags.push(`${AXES[k]} limited (${f.toFixed(2)})`);
  });
  if (spec.kind === 'hover' && col.value / P.W < AUTHORITY_REQUIREMENTS.collectiveHoverG) flags.push(`collective ${(col.value / P.W).toFixed(2)} g < ${AUTHORITY_REQUIREMENTS.collectiveHoverG} g`);
  if (!out.solverConverged) flags.push('margin solver: held rows not restored (value approximate)');
  if (P.base.rn[6] > 1) flags.push('trim requests more bus power than the pack delivers (plant sheds load)');
  out.flags = flags;
  const alphaMin = Math.min(...out.alpha.pos, ...out.alpha.neg);
  const collOk = spec.kind !== 'hover' || col.value / P.W >= AUTHORITY_REQUIREMENTS.collectiveHoverG;
  out.labels = {
    trimFeasible: !!tr.feasible,
    stabilisable: alphaMin > STAB_EPS,
    requirementFeasible: minAll >= 1 && collOk,
    authority: minAll < 1 ? 'insufficient' : minAll < AUTHORITY_REQUIREMENTS.limited ? 'limited' : 'adequate',
  };
  if (P.spec.mode === 'fw' && opts.policy !== false && spec.effectors !== 'surfaces') out.policy = cruisePolicyMargins(actx, tr, spec, { ...out, _P: P }, opts);
  out._P = P;
  return out;
}

/**
 * Airplane-mode margins under the cruise effector policy (controller._allocateFw, control.fwDiffThrust 'auto').
 *   served axes   the controller's structural test at the trim point (control/effectiveness.surfaceAuthority: odd part of
 *                 the surface moments over the full deflection, other served axes held; ≥ FW_POLICY.authLo × the floor
 *                 requirement I·α_floor) — an axis the surfaces cannot serve is left to differential thrust
 *   STAGE 1       margins of the control surfaces alone (rotors at their trim thrust; makePoint effectors 'surfaces'),
 *                 holding F_x and the other SERVED moment axes (an unserved axis is absorbed by stage 2), against the same
 *                 floor + gust requirement as analysePoint; floorFraction against the floor alone
 *   structural stage-2 axes  surfaces' floor fraction < FW_POLICY.authHi (1.5): the controller engages differential
 *                 thrust there as the primary effector (rudderless yaw)
 *   policy fraction  stage 1 on the other axes, every effector (analysePoint, stage 2 incl. differential thrust) on the
 *                 structural axes; backupAxes: axes where the surfaces fall short of the full requirement (fraction < 1)
 *                 and the controller's residual-driven stage 2 (backup) has to supply the rest
 * Returns { served, surfaces: { marginNm, fraction, floorFraction, limiting }, withDifferential: { fraction },
 *   policyFraction, stage2Axes, backupAxes }.
 */
function cruisePolicyMargins(actx, tr, spec, full, opts) {
  const { model } = actx;
  const P = full._P || makePoint(actx, tr, spec);
  const req = [0, 1, 2].map((a) => model.inertia[a][a] * FW_POLICY.floor[a]);
  const surfServos = actx.ctx.surfCols;
  if (!actx.plan) actx.plan = buildEffectivenessPlan(model);
  const st = { ...P.state, q: P.q, vel: P.velNED, omega: [0, 0, 0] };
  const servo = Float64Array.from(P.u0.slice(P.nR));
  const sa = surfServos.length ? surfaceAuthority(model, actx.ctx.physics, actx.plan, st, actx.ctx.env, servo, P.base.ev.rotorStates, surfServos, req, FW_POLICY.authLo) : { served: [false, false, false], pure: [0, 0, 0] };
  const freeAxes = [0, 1, 2].filter((a) => !sa.served[a]);
  const Ps = makePoint(actx, tr, { ...spec, effectors: 'surfaces', freeAxes });
  const pos = [], neg = [], lim = { pos: [], neg: [] };
  for (let k = 0; k < 3; k++) {
    const a = maxWrench(Ps, { type: 'moment', axis: k }, 1), b = maxWrench(Ps, { type: 'moment', axis: k }, -1);
    pos.push(Math.max(0, a.value)); neg.push(Math.max(0, b.value)); lim.pos.push(a.limiting); lim.neg.push(b.limiting);
  }
  const rq = full.requirement;
  const frac = pos.map((m, k) => Math.min(m / rq.totalPos[k], neg[k] / rq.totalNeg[k]));
  const floorFrac = pos.map((m, k) => Math.min(m, neg[k]) / rq.floorNm[k]);
  const stage2Axes = [], backupAxes = [], policyFraction = [];
  for (let k = 0; k < 3; k++) {
    const structural = !sa.served[k] || floorFrac[k] < FW_POLICY.authHi;
    if (structural) stage2Axes.push(AXES[k]);
    else if (frac[k] < 1) backupAxes.push(AXES[k]);
    policyFraction.push(r3(structural ? Math.max(frac[k], full.fraction.min[k]) : frac[k]));
  }
  return {
    served: sa.served.slice(), surfaceAuthorityRatio: sa.pure.map((x, k) => r3(x / req[k])),
    surfaces: { marginNm: { pos: pos.map(r3), neg: neg.map(r3) }, fraction: frac.map(r3), floorFraction: floorFrac.map(r3), limiting: lim },
    withDifferential: { fraction: full.fraction.min.slice() },
    policyFraction, stage2Axes, backupAxes,
  };
}

/**
 * MOTOR-OUT IN CRUISE: the right-hand rotor of the first running mirror pair fails (stopped) at cruise speed. Trim with
 * free pitch, bank (±10°) and sideslip (±15°) under the cruise policy (analysis/trim.fwMotorOutTrim: surfaces first,
 * the surviving rotors as stage-2 backup), then the attainable moment margins at that trim with every remaining effector
 * (the policy engages stage 2 after a failure). Verdict: 'continue' (trim feasible, every axis fraction ≥ 1, the yaw
 * surfaces used ≤ 80 % of their travel), 'marginal' (feasible but a fraction < 1 or > 80 % travel), 'convert' (no feasible
 * cruise trim: the aircraft must convert to hover / land). Designs without a running pair (single centre-line cruise
 * rotor) return { applicable: false }.
 */
export function cruiseMotorOut(actx, V, opts = {}) {
  const { model } = actx;
  const pair = rotorMirrorGroups(model).find((g) => g.idx.length === 2 && g.idx.every((i) => model.rotors[i].fwMode !== 'off'));
  if (!pair) return { applicable: false, reason: 'no running mirror pair in cruise (single centre-line cruise rotor): a motor failure leaves no thrust' };
  const rotor = pair.idx[0];
  const tr = fwMotorOutTrim(actx.ctx, V, rotor);
  const base = { applicable: true, rotor, rotorName: model.rotors[rotor].name, V: r3(V) };
  if (!tr || !tr.converged) return { ...base, verdict: 'convert', trim: { feasible: false, converged: false, status: tr?.status ?? 'no-trim', statusReason: tr?.statusReason ?? null } };
  const usage = {};
  let yawUse = 0;
  for (const j of actx.ctx.surfCols) {
    const sv = model.servos[j], d = tr.servo[j];
    const f = Math.abs(d) / Math.max(1e-9, d >= 0 ? sv.max : -sv.min);   // fraction of the travel used in that direction
    usage[sv.name] = r3(f);
    if (/rudder|ruddervator/.test(sv.name)) yawUse = Math.max(yawUse, f);
  }
  const out = {
    ...base,
    trim: { feasible: !!tr.feasible, converged: true, status: tr.status, statusReason: tr.statusReason || null, PbusW: r3(tr.Pbus), phiDeg: r3(tr.phi / DEG), betaDeg: r3(-tr.psiB / DEG),
      thetaDeg: r3(tr.theta / DEG), surfaceDeg: Object.fromEntries(Object.entries(tr.surfaceDeg).map(([k, v]) => [k, r3(v)])), surfaceUse: usage, fwPolicy: tr.fwPolicy },
  };
  if (opts.margins !== false) {
    const spec = { label: `cruise motor-out (${model.rotors[rotor].name})`, kind: 'cruise-motorout', mode: 'fw', V, chi: 1, accel: 0, rotorsOut: [rotor] };
    const pt = analysePoint(actx, tr, spec, { linear: false, rate: false, policy: false });
    out.fraction = { min: pt.fraction.min, minAll: pt.fraction.minAll, axis: pt.fraction.axis };
    out.alpha = pt.alpha;
  }
  const fOk = !out.fraction || out.fraction.minAll >= 1;
  out.verdict = !tr.feasible ? 'convert' : fOk && yawUse <= 0.8 ? 'continue' : 'marginal';
  out.yawSurfaceUse = r3(yawUse);
  return out;
}

/** Variant of preset params with the MTOW scaled by k (extra point mass at the nominal CG, builder ballast). */
export function massVariantParams(params, k, buildVehicle) {
  const p = JSON.parse(JSON.stringify(params));
  const m0 = buildVehicle(p);
  const target = k * m0.mass;
  p.mass = { ...(p.mass || {}), extra: (p.mass?.extra || 0), extraX: m0.cgDatum[0] };
  let extra = (k - 1) * m0.mass;
  for (let it = 0; it < 8; it++) {
    p.mass.extra = Math.max(0, extra);
    const m = buildVehicle(p);
    const err = target - m.mass;
    if (Math.abs(err) < 1e-5) break;
    extra += err * 0.94;
  }
  return p;
}

function modesSummary(m) {
  const pick = (list) => list.map((x) => ({ label: x.label, re: r3(x.re), im: r3(x.im), wn: r3(x.wn), zeta: r3(x.zeta), periodS: r3(x.periodS),
    timeConstantS: r3(x.timeConstantS), doubleS: r3(x.doubleS), stable: x.stable }));
  const der = {};
  for (const [k, v] of Object.entries(m.derivatives || {})) der[k] = Math.round(v * 1e4) / 1e4;
  return { regime: m.regime, longitudinal: pick(m.longitudinal), lateral: pick(m.lateral), coupling: m.coupling, headingColumnNorm: m.headingColumnNorm,
    rotorPoles: m.rotorPoles.map((e) => r3(e.re)), derivatives: der };
}

/** Time-domain checks of a linearisation (see timeDomainCheck): small single-state perturbations, summary only. */
export const TD_CASES = Object.freeze({
  fw: [[{ w: 0.3 }, 1], [{ q: 0.05 }, 1], [{ u: 0.3 }, 1.5], [{ v: 0.3 }, 1.5], [{ p: 0.05 }, 1]],
  hover: [[{ w: 0.2 }, 2], [{ r: 0.05 }, 2], [{ u: 0.2 }, 2], [{ v: 0.2 }, 2]],
});

function tdSummary(P, lin, regime) {
  return TD_CASES[regime === 'fw' ? 'fw' : 'hover'].map(([dx, T]) => {
    const r = timeDomainCheck(P, lin, dx, { T });
    return { dx, T, relErrMax: r3(r.relErrMax) };
  });
}

/**
 * Moment of each allocated control surface at a point: ΔM (body, N·m) for a +ddeg deflection from the trim, actuators
 * otherwise at trim (evalU). Shows which surfaces are in a slipstream or airflow at all (e.g. at V = 0 in hover).
 */
export function surfaceEffect(P, ddeg = 10) {
  const out = [];
  P.actx.model.servos.forEach((sv, j) => {
    if (sv.kind !== 'surface' || sv.allocate === false) return;
    const u = Float64Array.from(P.u0);
    const c = P.nR + j;
    u[c] = clamp(u[c] + ddeg * DEG, sv.min, sv.max);
    if (u[c] === P.u0[c]) u[c] = clamp(P.u0[c] - ddeg * DEG, sv.min, sv.max);
    const e = evalU(P, u);
    const scale = (ddeg * DEG) / Math.max(1e-9, Math.abs(u[c] - P.u0[c]));
    out.push({ name: sv.name, dM: [3, 4, 5].map((k) => (e.r[k] - P.base.r[k]) * scale * Math.sign(u[c] - P.u0[c])) });
  });
  return out;
}

/**
 * Complete study for one design. model = buildVehicle(params); opts: { buildVehicle (for the +15 % mass variant),
 * dv (1 m/s), linear, rate, cruiseFactors ([0.9, 1, 1.2]), massFactor (1.15), cold ({ tempC: −10, soc: 0.2 }),
 * nominal ({ tempC: 15, soc: 0.6 }) }. Returns { id, name, vtolType, mass, inertia, points, hover, modes, summary }.
 */
export function designAuthority(model, opts = {}) {
  const t0 = Date.now();
  const nominalEnv = opts.nominal ?? { tempC: 15, soc: 0.6 };
  const actx = authorityContext(model, nominalEnv);
  const aopts = { linear: opts.linear, rate: opts.rate };
  const points = [];
  const strip = (pt) => { const { _P, ...rest } = pt; return rest; };
  // hover cases
  const hoverCase = (ax, label) => {
    const h = trimHover(ax.ctx, { tiltRange: ax.tiltBand });
    if (!trimOk(h)) return { label, kind: 'hover', noTrim: true, trim: { feasible: false, converged: false } };
    return analysePoint(ax, h, { label, kind: 'hover', mode: 'all', V: 0, chi: 0, accel: 0 }, aopts);
  };
  const hNom = hoverCase(actx, 'hover nominal');
  points.push(hNom);
  if (opts.buildVehicle && model.params) {
    const mv = opts.buildVehicle(massVariantParams(model.params, opts.massFactor ?? 1.15, opts.buildVehicle));
    points.push(strip(hoverCase(authorityContext(mv, nominalEnv), `hover +${Math.round(((opts.massFactor ?? 1.15) - 1) * 100)} % mass`)));
  }
  const cold = opts.cold ?? { tempC: -10, soc: 0.2 };
  points.push(strip(hoverCase(authorityContext(model, cold), `hover ${cold.tempC} °C, SOC ${cold.soc}`)));
  // transition corridor + airplane-mode points
  let warm = null;
  for (const spec of transitionPoints(model, opts)) {
    const tr = trimForSpec(actx, spec, warm);
    if (!tr) { points.push({ label: spec.label, kind: spec.kind, mode: spec.mode, V: spec.V, chi: spec.chi, noTrim: true, trim: { feasible: false, converged: false } }); continue; }
    warm = tr;
    points.push(strip(analysePoint(actx, tr, spec, aopts)));
  }
  // cruise
  const Vc = model.control?.cruiseSpeed ?? DEFAULT_CONTROL.cruiseSpeed;
  const cruisePts = [];
  for (const f of opts.cruiseFactors ?? [0.9, 1.0, 1.2]) {
    const V = r3(f * Vc);
    const tr = fwTrim(actx.ctx, V);
    const spec = { label: `cruise ${f} Vc (${V} m/s)`, kind: 'cruise', mode: 'fw', V, chi: 1, accel: 0 };
    if (!trimOk(tr)) { points.push({ ...spec, noTrim: true, trim: { feasible: false, converged: false } }); continue; }
    const pt = analysePoint(actx, tr, spec, aopts);
    cruisePts.push({ f, pt });
    points.push(pt);
  }
  // motor-out in cruise (not part of the nominal airplane-mode summary)
  const motorOut = opts.motorOut === false ? null : cruiseMotorOut(actx, Vc);
  // open-loop modes: hover (nominal) and cruise at each factor
  const modes = {};
  const td = opts.timeDomain !== false;
  let hoverSurfaces = null;
  if (hNom._P) {
    hoverSurfaces = surfaceEffect(hNom._P).map((x) => ({ name: x.name, dMper10deg: x.dM.map((v) => Math.round(v * 1e6) / 1e6) }));
    const lin = linearize(hNom._P);
    modes.hover = modesSummary(openLoopModes(hNom._P, lin, { regime: 'hover' }));
    if (td) modes.hover.timeDomain = tdSummary(hNom._P, lin, 'hover');
  }
  for (const { f, pt } of cruisePts) {
    const lin = linearize(pt._P);
    modes[`cruise ${f}`] = modesSummary(openLoopModes(pt._P, lin, { regime: 'fw' }));
    if (f === 1) {
      const b = pitchSpeedBreakdown(pt._P);
      const top = Object.entries(b.surfaces).sort((x, y) => Math.abs(y[1]) - Math.abs(x[1])).slice(0, 4);
      modes['cruise 1'].MuBreakdown = { totalNmPerMs: r3(b.total), rotors: r3(b.rotors), surfaces: r3(b.surfacesSum), rest: r3(b.rest),
        topSurfaces: Object.fromEntries(top.map(([k, v]) => [k, r3(v)])),
        running: b.running.map((x) => ({ name: x.name, T: r3(x.T), dTdu: r3(x.dTdu), hubZ: r3(x.hubZ) })) };
      if (td) modes['cruise 1'].timeDomain = tdSummary(pt._P, lin, 'fw');
    }
  }
  const clean = points.map((p) => (p._P ? strip(p) : p));
  // summary: worst fraction per axis over each phase
  const phase = (p) => (p.kind === 'hover' ? 'hover' : p.kind === 'corridor' ? 'transition' : 'airplane');
  const summary = {};
  for (const p of clean) {
    if (p.noTrim) { const s = summary[phase(p)] || (summary[phase(p)] = { noTrim: [] }); (s.noTrim || (s.noTrim = [])).push(p.label); continue; }
    const s = summary[phase(p)] || (summary[phase(p)] = { noTrim: [] });
    for (let k = 0; k < 3; k++) {
      const key = AXES[k];
      const f = p.fraction.min[k];
      if (!s[key] || f < s[key].fraction) s[key] = { fraction: f, point: p.label, alphaPos: p.alpha.pos[k], alphaNeg: p.alpha.neg[k], limiting: f === p.fraction.pos[k] ? p.limiting.pos[k] : p.limiting.neg[k] };
    }
    if (!s.collective || p.collective.g < s.collective.g) s.collective = { g: p.collective.g, point: p.label, limiting: p.collective.limiting };
    s.trimFeasible = (s.trimFeasible || 0) + (p.trim.feasible ? 1 : 0);
    s.n = (s.n || 0) + 1;
    s.feasibleButInsufficient = (s.feasibleButInsufficient || 0) + (p.trim.feasible && p.fraction.minAll < 1 ? 1 : 0);
    s.feasibleButLimited = (s.feasibleButLimited || 0) + (p.trim.feasible && p.fraction.minAll >= 1 && p.fraction.minAll < AUTHORITY_REQUIREMENTS.limited ? 1 : 0);
    s.notStabilisable = (s.notStabilisable || 0) + (p.labels.stabilisable ? 0 : 1);
    if (p.fraction.minAll < 1) (s.insufficient || (s.insufficient = [])).push({ point: p.label, axis: p.fraction.axis, fraction: p.fraction.minAll, trimFeasible: p.trim.feasible });
  }
  return {
    id: model.id, name: model.name, vtolType: model.vtolType, mass: r3(model.mass), inertiaDiag: [0, 1, 2].map((k) => r3(model.inertia[k][k])),
    iinvDiag: [0, 1, 2].map((k) => actx.Iinv[k][k]), cruiseSpeed: Vc,
    env: nominalEnv, cold, points: clean, modes, hoverSurfaces, summary, motorOut, wallS: (Date.now() - t0) / 1000,
  };
}

// ============================================================================================ report (markdown)
const fx = (x, d = 1) => (Number.isFinite(x) ? x.toFixed(d) : '—');
const AXIS_LABEL = { roll: 'roll (body x)', pitch: 'pitch (body y)', yaw: 'yaw (body z)' };

/** Worst-sign required angular acceleration (rad/s²) for axis k of a point (α / fraction of the limiting sign). */
function reqAlpha(p, k) {
  const fp = p.fraction.pos[k], fn = p.fraction.neg[k];
  const usePos = fp <= fn;
  const a = usePos ? p.alpha.pos[k] : p.alpha.neg[k], f = usePos ? fp : fn;
  return f > 1e-6 ? a / f : (usePos ? p.requirement.totalPos[k] : p.requirement.totalNeg[k]) * NaN;
}

function worstLimiting(p) {
  const k = AXES.indexOf(p.fraction.axis);
  if (k < 0) return [];
  return p.fraction.pos[k] <= p.fraction.neg[k] ? p.limiting.pos[k] : p.limiting.neg[k];
}

function modeRows(m) {
  const rows = [];
  for (const blk of ['longitudinal', 'lateral']) {
    for (const x of m[blk] || []) {
      const ev = x.im ? `${fx(x.re, 3)} ± ${fx(x.im, 3)}j` : fx(x.re, 3);
      const t = x.stable ? (x.timeConstantS != null ? `τ ${fx(x.timeConstantS, 2)}` : x.periodS != null ? `T½ ${fx(Math.LN2 / Math.max(1e-9, -x.re), 2)}` : '')
        : `T2 ${fx(x.doubleS, 2)}`;
      rows.push(`| ${blk === 'longitudinal' ? 'long' : 'lat'} | ${x.label} | ${ev} | ${fx(x.wn, 2)} | ${x.zeta != null ? fx(x.zeta, 2) : '—'} | ${x.periodS != null ? fx(x.periodS, 2) : '—'} | ${t} | ${x.stable ? 'stable' : '**UNSTABLE**'} |`);
    }
  }
  return rows;
}

function unstableList(m) {
  if (!m) return '—';
  const u = [...(m.longitudinal || []), ...(m.lateral || [])].filter((x) => !x.stable);
  if (!u.length) return 'none';
  return u.map((x) => `${x.label} (T2 ${fx(x.doubleS, 1)} s)`).join('; ');
}

/** Group consecutive point labels with the same flag into ranges for compact findings. */
function listPoints(arr) {
  return arr.map((x) => `${x.point} (${x.axis} ${fx(x.fraction, 2)})`).join(', ');
}

function designHighlights(d) {
  const out = [];
  const pts = d.points.filter((p) => !p.noTrim);
  const byLabel = (re) => pts.find((p) => re.test(p.label));
  const hov = byLabel(/^hover nominal/);
  if (d.vtolType === 'tiltrotor' || d.vtolType === 'tiltwing') {
    const p2 = byLabel(/^P2 end/);
    const fe = pts.filter((p) => /^front /.test(p.label)).slice(-1)[0];
    if (p2) {
      const k = 1;
      out.push(`End of conversion (P2 end, χ = 1 at ${fx(p2.V, 1)} m/s, accelerating at ${fx(p2.accel, 1)} m/s²): pitch-up margin ${fx(p2.alpha.pos[k], 1)} rad/s² `
        + `(fraction ${fx(p2.fraction.pos[k], 2)}), pitch-down ${fx(p2.alpha.neg[k], 1)} rad/s²; pitch-up limited by ${(p2.limiting.pos[k] || []).join(', ') || '—'}. `
        + (fe ? `At the last P1 point (${fe.label}, χ = ${fx(fe.chi, 2)}) pitch-up is ${fx(fe.alpha.pos[k], 1)} rad/s² (fraction ${fx(fe.fraction.pos[k], 2)}). ` : '')
        + `Requirement there ${fx(p2.requirement.totalPos[k], 2)} N·m = floor ${fx(p2.requirement.floorNm[k], 2)} + gust ${fx(p2.requirement.gustPos[k], 2)} (worst: ${p2.requirement.gustWorstPos[k] || '—'}); floor-only fraction ${fx(p2.fraction.floorOnly[k], 2)}. `
        + `Collective margin at P2 end ${fx(p2.collective.g, 2)} g.`);
    }
  }
  if (d.vtolType === 'standard' && hov) {
    const k = 2;
    out.push(`Hover yaw: ${fx(hov.marginNm.pos[k], 2)} N·m (${fx(hov.alpha.pos[k], 2)} rad/s²) from differential rotor torque and the lift-rotor cant, limited by ${(hov.limiting.pos[k] || []).join(', ') || '—'}; `
      + `requirement ${fx(hov.requirement.totalPos[k], 2)} N·m = floor ${fx(hov.requirement.floorNm[k], 2)} + gust ${fx(hov.requirement.gustPos[k], 2)} (worst: ${hov.requirement.gustWorstPos[k] || '—'}) → fraction ${fx(hov.fraction.min[k], 2)}`
      + (hov.rate ? `; within the 0.15 s rate horizon only ${fx(hov.rate.alphaMin[k], 2)} rad/s².` : '.'));
  }
  if (d.vtolType === 'tailsitter' && hov) {
    const k = 0;
    const sfx = d.hoverSurfaces && d.hoverSurfaces.length ? Math.max(...d.hoverSurfaces.map((x) => Math.hypot(...x.dMper10deg))) : null;
    out.push(`Hover heading (body x): ${fx(hov.marginNm.pos[k], 2)} N·m (${fx(hov.alpha.pos[k], 2)} rad/s²), limited by ${(hov.limiting.pos[k] || []).join(', ') || '—'}; fraction ${fx(hov.fraction.min[k], 2)}.`
      + (sfx != null ? ` Largest surface moment at V = 0: ${sfx < 1e-6 ? '0 (the rotor slipstreams miss the surfaces: heading authority is differential rotor torque only)' : `${fx(sfx, 3)} N·m per 10°`}.` : ''));
    const corr = pts.filter((p) => p.kind === 'corridor' && p.fraction.min[0] < 1);
    if (corr.length) {
      const worst = corr.reduce((a, b) => (b.fraction.min[0] < a.fraction.min[0] ? b : a));
      out.push(`Pitch-over (corridor) body-x authority: fraction < 1 at ${corr.map((p) => p.label.replace('front ', '')).join(', ')} (worst ${fx(worst.fraction.min[0], 2)} at ${worst.label}, θ = ${fx(worst.thetaDeg, 0)}°: margin ${fx(worst.alpha.pos[0], 2)} rad/s² against ${fx(reqAlpha(worst, 0), 2)} required; gust share ${fx(worst.requirement.gustPos[0], 2)} N·m, worst ${worst.requirement.gustWorstPos[0] || '—'}).`);
    }
  }
  // any design: an unstable real longitudinal root in cruise (speed–pitch divergence), explained by M_u and its sources
  const cr = d.modes && d.modes['cruise 1'];
  const div = cr && cr.longitudinal.find((x) => !x.stable && x.im === 0);
  if (div && cr.MuBreakdown) {
    const b = cr.MuBreakdown, Mu = cr.derivatives?.Mu;
    const tuck = b.totalNmPerMs < 0;
    const src = Math.abs(b.rotors) >= Math.abs(b.surfaces) ? `the running rotors (${fx(b.rotors, 2)} of ${fx(b.totalNmPerMs, 2)} N·m per m/s)` : `the lifting surfaces (${fx(b.surfaces, 2)} of ${fx(b.totalNmPerMs, 2)} N·m per m/s)`;
    out.push(`Cruise (1.0 Vc) open loop: an unstable real longitudinal root ${fx(div.re, 3)} 1/s (time to double ${fx(div.doubleS, 2)} s), a speed–pitch divergence `
      + `with M_u = ${fx(Mu, 2)} rad/s² per m/s: a speed increase pitches the nose ${tuck ? 'DOWN (tuck: nose-down → dive → more speed)' : 'UP'}. `
      + `M_u comes mainly from ${src}` + (Math.abs(b.rotors) >= Math.abs(b.surfaces) && b.running && b.running.length ? `: running in cruise ${b.running.map((x) => `${x.name} (T ${fx(x.T, 2)} N, hub ${fx(Math.abs(x.hubZ), 2)} m ${x.hubZ > 0 ? 'below' : 'above'} the CG, ∂T/∂u ${fx(x.dTdu, 2)} N per m/s at the governed speed)`).join(', ')}; a thrust line off the CG whose thrust falls steeply with airspeed (propeller near its zero-thrust advance ratio) turns a speed change into a pitching moment` : '')
      + '. The attitude loop (4 × 9 rad/s) is much faster, so this is a requirement on the inner loop and on the pitch margin, not a flying-qualities verdict.');
  }
  return out;
}

/**
 * Markdown report of designAuthority results. results: [designAuthority result]; meta: { command, generated, wallS,
 * notes: [string] }.
 */
export function authorityMarkdown(results, meta = {}) {
  const R = AUTHORITY_REQUIREMENTS;
  const L = [];
  const push = (...x) => L.push(...x);
  push('# Control authority and open-loop stability screening', '');
  push(`Physics audit finding F16 ("static trim is not stabilisability"). Generated by \`${meta.command || 'node scripts/authority.js'}\``
    + `${meta.generated ? ` on ${meta.generated}` : ''}${Number.isFinite(meta.wallS) ? ` (${fx(meta.wallS, 0)} s)` : ''}. `
    + 'Every number below is computed from the current plant (`physics.evaluate`, through the trim.js operating-point mapping); re-run the script after any physics change. Method, requirement derivation and approximations: header of `src/analysis/authority.js`.', '');
  push('## How to read this', '');
  push('- **Margin**: the additional moment (each sign) the actuators can produce at the trim point with real limits — rotor thrust between idle and the full-throttle thrust at the rotor\'s inflow and the plant\'s loaded bus voltage, the pack limit (no load shedding by the bus protection: requested bus power ≤ P_lim), surface and tilt limits (tilts within the controller\'s ±35° band around the schedule), availability rules — while the other two moments stay at trim and the force rows the allocator regulates in that phase stay within ±' + R.forceBandW + ' W. Shown as angular acceleration α = (I⁻¹)ₖₖ ΔM in rad/s².');
  push('- **Fraction** = margin / requirement per axis and sign (worse sign shown). < 1: **INSUFFICIENT**; < ' + R.limited + ': limited. Requirement = stabilisation floor + quasi-steady gust moment (table below).');
  push('- **Labels**: *trim-feasible* (trim.js converged, no actuator at a limit) → *stabilisable* (all six margins > ' + STAB_EPS + ' rad/s²) → *requirement-feasible* (all fractions ≥ 1, hover collective ≥ ' + R.collectiveHoverG + ' g). The first label is what trim alone reported before this screen.');
  push('- **Collective**: additional upward force with the moments held (hover: thrust axis; transition: world-up, along-track force free; airplane mode: along the flight path), in g.');
  push('- **Open-loop modes** (approximate): linearisation of the bare airframe with rotor-speed commands and surfaces frozen, rotors residualised. Unstable open-loop modes are normal for VTOL aircraft (hover pendulum modes); the inner loops must stabilise them, which needs the margins above.', '');
  push('## Requirement definitions (fixed before any margin was computed)', '');
  push('| Item | Value | Basis |', '|---|---|---|');
  push(`| Stabilisation floor, hover / transition (roll, pitch, yaw) | ${R.floorMc.map((x) => fx(x, 2)).join(' / ')} rad/s² | DEFAULT_CONTROL mcRateBW × mcAttBW × e, e = ${R.attErrDeg}° (≈ half the 11.3° worst attitude error of the calm/gust validation matrix; 1/6 of the 30° quad-chute threshold) |`);
  push(`| Stabilisation floor, airplane mode | ${R.floorFw.map((x) => fx(x, 2)).join(' / ')} rad/s² | fwRateBW × fwAttBW × e; yaw: damper gain fwRateBW on a 10 °/s yaw-rate disturbance |`);
  push('| Tailsitter out of airplane mode | roll/yaw floors blended with sin²(elevation of body x) | the controller\'s own body-x / body-z weight blend (_tsWv) — body x is the heading axis nose-up |');
  push(`| Gust, hover | ${R.gustHoverH} m/s horizontal from 8 headings, ±${R.gustHoverV} m/s vertical, on still air | SKY3-009 |`);
  push(`| Gust, transition / airplane mode | ±${R.gustFlight} m/s along world ±x, ±y, ±z | SKY3-008: gusts to 10 m/s on the 6.5 m/s operating wind |`);
  push('| Gust moment model | sharp edge, attitude / rotor speeds / actuators frozen | conservative screening value (no penetration time, no response) |');
  push(`| Held force band | ±${R.forceBandW} W on the allocator-regulated force rows | a 0.5 m/s² transient acceleration error |`);
  push(`| Collective, hover | ≥ ${R.collectiveHoverG} g | SKY3-009a (T/W ≥ 1.8) |`);
  push(`| Rate-limited cross-check horizon | ${R.rateHorizonS} s | controller INDI increment horizon |`);
  push('| Own-gains variant (secondary) | each design\'s tuned mcAttBW × mcRateBW (fw: fwAttBW × fwRateBW) per body axis, same e and gust | shown in the cross-check tables; the common floor above is the comparison basis |', '');
  // comparison
  push('## Design comparison', '');
  push('| Design | Hover fraction r / p / y | Hover collective | +15 % mass: worst fraction, collective | −10 °C SOC 0.2: worst fraction, collective | Transition worst | Airplane-mode worst | Trim-feasible points with insufficient / limited authority | Unstable open-loop modes: hover / cruise 1.0 Vc |');
  push('|---|---|---|---|---|---|---|---|---|');
  for (const d of results) {
    const pts = d.points;
    const hov = pts.find((p) => /^hover nominal/.test(p.label));
    const hm = pts.find((p) => /^hover \+/.test(p.label));
    const hc = pts.find((p) => /^hover -?\d/.test(p.label));
    const ph = (name) => d.summary[name];
    const worst = (s) => {
      if (!s) return '—';
      const ax = AXES.filter((a) => s[a]).reduce((a, b) => (s[b].fraction < s[a].fraction ? b : a), AXES.find((a) => s[a]));
      return ax ? `${ax} ${fx(s[ax].fraction, 2)} (${s[ax].point})` : '—';
    };
    const cnt = (s) => (s ? `${s.feasibleButInsufficient || 0} / ${s.feasibleButLimited || 0}` : '—');
    const hp = (p) => (p && !p.noTrim ? `${p.fraction.axis} ${fx(p.fraction.minAll, 2)}, ${fx(p.collective.g, 2)} g` : 'no trim');
    push(`| **${d.id}** | ${hov && !hov.noTrim ? hov.fraction.min.map((x) => fx(x, 2)).join(' / ') : 'no trim'} | ${hov && !hov.noTrim ? fx(hov.collective.g, 2) + ' g' : '—'} | ${hp(hm)} | ${hp(hc)} | ${worst(ph('transition'))} | ${worst(ph('airplane'))} | hover ${cnt(ph('hover'))}; transition ${cnt(ph('transition'))}; airplane ${cnt(ph('airplane'))} | ${unstableList(d.modes.hover)} / ${unstableList(d.modes['cruise 1'])} |`);
  }
  push('');
  // cruise effector policy (surfaces first) and motor-out in cruise
  if (results.some((d) => d.points.some((p) => p.policy) || d.motorOut)) {
    push('## Cruise effector policy and motor-out in cruise', '');
    push('Airplane mode flies on the control surfaces; differential thrust of mirror rotor pairs is engaged only on axes the surfaces cannot serve (structural: surface floor fraction < 1.5) and as a backup when the surfaces saturate (control.fwDiffThrust \'auto\', controller._allocateFw). Fractions at 1.0 Vc against the floor + gust requirement above: surfaces alone (rotors at trim thrust), with differential thrust, and the policy (surfaces, or with differential on structural axes). Motor-out: the right-hand rotor of the first running pair stopped at cruise speed, trimmed with free pitch, bank (±10°) and sideslip (±15°); verdict continue / marginal (an axis fraction < 1 or the rudder > 80 % of its travel) / convert (no feasible cruise trim: convert to hover and land).', '');
    push('| Design | Surfaces r / p / y | With differential r / p / y | Policy r / p / y | Structural stage-2 axes | Backup axes | Motor-out in cruise |');
    push('|---|---|---|---|---|---|---|');
    for (const d of results) {
      const p = d.points.find((x) => x.kind === 'cruise' && x.policy && /cruise 1 Vc/.test(x.label)) || d.points.find((x) => x.kind === 'cruise' && x.policy);
      const mo = d.motorOut;
      const moTxt = !mo ? '—' : !mo.applicable ? 'n/a (single cruise rotor)' : mo.verdict === 'convert' ? `**convert** (${mo.rotorName}: ${mo.trim.status})`
        : `${mo.verdict} (${mo.rotorName}: ${fx(mo.trim.PbusW, 0)} W, bank ${fx(mo.trim.phiDeg, 1)}°, β ${fx(mo.trim.betaDeg, 1)}°, rudder use ${fx(100 * (mo.yawSurfaceUse || 0), 0)} %, worst fraction ${mo.fraction ? `${mo.fraction.axis} ${fx(mo.fraction.minAll, 2)}` : '—'})`;
      if (!p) { push(`| **${d.id}** | no cruise trim | | | | | ${moTxt} |`); continue; }
      const pp = p.policy;
      push(`| **${d.id}** | ${pp.surfaces.fraction.map((x) => fx(x, 2)).join(' / ')} | ${pp.withDifferential.fraction.map((x) => fx(x, 2)).join(' / ')} | ${pp.policyFraction.map((x) => fx(x, 2)).join(' / ')} | ${pp.stage2Axes.join(', ') || '—'} | ${pp.backupAxes.join(', ') || '—'} | ${moTxt} |`);
    }
    push('');
  }
  // findings
  push('## Findings', '');
  for (const d of results) {
    push(`### ${d.id}`, '');
    const totalPts = d.points.length;
    const feas = d.points.filter((p) => p.trim && p.trim.feasible).length;
    const ins = d.points.filter((p) => !p.noTrim && p.trim.feasible && p.fraction.minAll < 1);
    const lim = d.points.filter((p) => !p.noTrim && p.trim.feasible && p.fraction.minAll >= 1 && p.fraction.minAll < R.limited);
    const notStab = d.points.filter((p) => !p.noTrim && !p.labels.stabilisable);
    const noTrim = d.points.filter((p) => p.noTrim);
    push(`- ${feas} of ${totalPts} points are trim-feasible; of those **${ins.length} have insufficient** and ${lim.length} limited authority${notStab.length ? `; ${notStab.length} not stabilisable (a zero margin): ${notStab.map((p) => p.label).join(', ')}` : ''}${noTrim.length ? `; no trim at ${noTrim.map((p) => p.label).join(', ')}` : ''}.`);
    for (const [name, s] of Object.entries(d.summary)) {
      if (s.insufficient && s.insufficient.length) push(`- ${name}: insufficient at ${listPoints(s.insufficient)}.`);
    }
    for (const h of designHighlights(d)) push(`- ${h}`);
    push('');
  }
  // per design detail
  for (const d of results) {
    push(`## ${d.name} (\`${d.id}\`)`, '');
    push(`${d.vtolType}, mass ${fx(d.mass, 3)} kg, I_xx / I_yy / I_zz ${d.inertiaDiag.map((x) => fx(x, 3)).join(' / ')} kg·m², cruise ${fx(d.cruiseSpeed, 1)} m/s. Nominal environment ${d.env.tempC} °C, SOC ${d.env.soc}; cold case ${d.cold.tempC} °C, SOC ${d.cold.soc}. Study wall time ${fx(d.wallS, 1)} s.`, '');
    push('### Attainable moment margins', '');
    push('α in rad/s² (+ / −); required α for the worse sign; fraction of requirement (worse sign); collective margin; labels: T trim-feasible, S stabilisable, R requirement-feasible.', '');
    push('| Point | V m/s | χ | θ ° | α roll + / − | α pitch + / − | α yaw + / − | req. α r / p / y | fraction r / p / y | collective g | labels | worst axis limited by | flags |');
    push('|---|---|---|---|---|---|---|---|---|---|---|---|---|');
    for (const p of d.points) {
      if (p.noTrim) { push(`| ${p.label} | ${fx(p.V, 1)} | ${fx(p.chi, 2)} | — | no trim | | | | | | | | |`); continue; }
      const lab = `${p.labels.trimFeasible ? 'T' : '–'}${p.labels.stabilisable ? 'S' : '–'}${p.labels.requirementFeasible ? 'R' : '–'}`;
      const fr = p.fraction.min.map((x) => (x < 1 ? `**${fx(x, 2)}**` : fx(x, 2))).join(' / ');
      push(`| ${p.label} | ${fx(p.V, 1)} | ${fx(p.chi, 2)} | ${fx(p.thetaDeg, 1)} | ${fx(p.alpha.pos[0])} / ${fx(p.alpha.neg[0])} | ${fx(p.alpha.pos[1])} / ${fx(p.alpha.neg[1])} | ${fx(p.alpha.pos[2])} / ${fx(p.alpha.neg[2])} | ${[0, 1, 2].map((k) => fx(reqAlpha(p, k))).join(' / ')} | ${fr} | ${fx(p.collective.g, 2)} | ${lab} | ${worstLimiting(p).join(', ') || '—'} | ${p.flags.filter((f) => !/INSUFFICIENT|limited \(/.test(f)).join('; ')} |`);
    }
    push('');
    push('### Cross-checks: linear effectiveness and rate-limited (0.15 s) authority', '');
    push('Worse-sign α (rad/s²) per axis r / p / y: nonlinear (above), linear effectiveness matrix with the same box (no pack limit), and linear within the 0.15 s actuator reach; σ_min / σ_max of the normalised effectiveness of the free actuators on the controlled rows (the held force rows of the phase + the three moments; conditioning); fraction against the design\'s own tuned attitude loops; requested bus power at the trim over the pack limit P_lim.', '');
    push('| Point | nonlinear | linear | rate-limited | σ_min / σ_max | own-gains fraction r / p / y | trim P / P_lim |');
    push('|---|---|---|---|---|---|---|');
    for (const p of d.points) {
      if (p.noTrim) continue;
      const nl = [0, 1, 2].map((k) => fx(Math.min(p.alpha.pos[k], p.alpha.neg[k]))).join(' / ');
      const li = p.linear ? [0, 1, 2].map((k) => fx(Math.min(p.linear.pos[k], p.linear.neg[k]) * d.iinvDiag[k])).join(' / ') : '—';
      const ra = p.rate ? p.rate.alphaMin.map((x) => fx(x)).join(' / ') : '—';
      const sg = p.sigma && p.sigma.length ? `${fx(p.sigma[p.sigma.length - 1] / Math.max(1e-12, p.sigma[0]), 3)}` : '—';
      const og = p.fraction.ownGains ? p.fraction.ownGains.map((x) => (x < 1 ? `**${fx(x, 2)}**` : fx(x, 2))).join(' / ') : '—';
      const bf = p.trim.busFrac != null ? `${fx(p.trim.busFrac, 2)} (${fx(p.trim.busLimitW, 0)} W)` : '—';
      push(`| ${p.label} | ${nl} | ${li} | ${ra} | ${sg} | ${og} | ${bf} |`);
    }
    push('');
    push('### Open-loop modes (approximate)', '');
    for (const [cond, m] of Object.entries(d.modes)) {
      push(`**${cond}** (block coupling ${fx(m.coupling, 3)}; rotor-speed poles ${m.rotorPoles.length ? `${m.rotorPoles.map((x) => fx(x, 1)).join(', ')} 1/s` : '— (no rotor running)'})`, '');
      push('| block | mode | eigenvalue 1/s | ωn rad/s | ζ | period s | τ / T½ / T2 s | |', '|---|---|---|---|---|---|---|---|');
      push(...modeRows(m), '');
      const dv = m.derivatives || {};
      if (Object.keys(dv).length) push(`Derivatives (rotors residualised, per unit mass / inertia): X_u ${fx(dv.Xu, 3)}, Z_w ${fx(dv.Zw, 3)} 1/s; M_u ${fx(dv.Mu, 3)}, M_w ${fx(dv.Mw, 3)} rad/(s²·m/s); M_q ${fx(dv.Mq, 3)} 1/s; Y_v ${fx(dv.Yv, 3)} 1/s; L_v ${fx(dv.Lv, 3)}, N_v ${fx(dv.Nv, 3)} rad/(s²·m/s); L_p ${fx(dv.Lp, 3)}, N_r ${fx(dv.Nr, 3)} 1/s.`, '');
      if (m.MuBreakdown) {
        const b = m.MuBreakdown;
        push(`∂M_y/∂u sources (N·m per m/s, rotor speeds and actuators frozen): rotors ${fx(b.rotors, 3)}, lifting surfaces ${fx(b.surfaces, 3)} (largest: ${Object.entries(b.topSurfaces).map(([k, v]) => `${k} ${fx(v, 3)}`).join(', ')}), bodies/gear ${fx(b.rest, 3)}; total ${fx(b.totalNmPerMs, 3)}.`, '');
      }
      if (m.timeDomain) {
        push(`Time-domain check (nonlinear plant via physics.step vs the linear model, same frozen commands; error relative to the response): ${m.timeDomain.map((x) => `${Object.entries(x.dx).map(([k, v]) => `Δ${k} ${v}`).join(', ')} over ${x.T} s → ${fx(100 * x.relErrMax, 1)} %`).join('; ')}.`, '');
      }
    }
  }
  push('## Approximations and open issues', '');
  push('- Quasi-steady, sharp-edged gust moments at frozen attitude and actuators: conservative (no penetration time, no aircraft response). In airplane mode the vertical-gust pitching moment of a statically stable airframe is itself restoring for the attitude loop; requiring the actuators to cancel it, as done here, is conservative — the floor-only fraction (`fraction.floorOnly` in the JSON) bounds the other side.');
  push('- Attitude, airspeed and acceleration are frozen while a margin is taken (instantaneous authority). Transition points are quasi-steady accelerating trims along the controller schedule (accelFront, pitchFront); back-transition (deceleration) is not screened.');
  push('- The held force rows follow the controller\'s allocation weights with a ±' + R.forceBandW + ' W band; a stricter or looser interpretation moves the margins of designs whose moment routes also produce force (collective-tilt pitch, elevon drag-yaw).');
  push('- Open-loop linearisation: quasi-steady aerodynamics (no dynamic inflow, dynamic stall or downwash lag), rigid airframe, finite-difference steps; rotor dynamics residualised. Trends and clearly unstable modes only. The time-domain checks agree in cruise and, since the rotor tables are interpolated evenly in μ at hover (G15) and the downwash angle fades out smoothly at hover, in hover (within ≈ 10 %); the exception is the tailsitter\'s axial (body-x) hover response, whose linear prediction holds only for small amplitudes (3.5 % at 0.05 m/s, 25 % at 0.2 m/s: a physical nonlinearity, not a kink).');
  push('- The margins inherit every plant approximation (rotor tables, slipstream / skewed-wake tube on the strips, battery model); they are re-computed, not re-derived, when the plant changes.', '');
  for (const n of meta.notes || []) push(`- ${n}`);
  return L.join('\n') + '\n';
}
