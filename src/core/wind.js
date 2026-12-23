// Wind model: mean wind with power-law shear + Dryden turbulence (MIL-F-8785C low altitude)
// + discrete 1-cosine gusts.
//
// Dryden low-altitude model (h < 1000 ft), lengths in ft inside the formulas:
//   L_w = h,  L_u = L_v = h / (0.177 + 0.000823 h)^1.2
//   sigma_w = 0.1 W20,  sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
// Shaping filters (T = L / V):
//   H_u(s) ∝ 1/(1 + T s)                     (first order)
//   H_v,w(s) ∝ (1 + √3 T s)/(1 + T s)^2      (second order)
// Implementation in NORMALISED time τ = t/T (exact discretisation, unit stationary variance):
//   u:    y' = −y + √2 n                    ⇒ y_k+1 = a y_k + √(1 − a²) N(0,1),   a = e^(−h)
//   v, w: x' = A x + B n, A = [[0, 1], [−1, −2]], B = [0, 1]ᵀ, y = x1 + √3 x2   ( = (1 + √3σ)/(1 + σ)² )
//         stationary covariance P = ¼ I (var y = 1);  Φ = e^(Ah) = e^(−h) [[1 + h, h], [−h, 1 − h]],
//         x_k+1 = Φ x_k + L N(0, I₂),  L Lᵀ = Q_d = P − Φ P Φᵀ
//              = ¼ [[1 − e^(−2h)(1 + 2h + 2h²), 2h² e^(−2h)], [2h² e^(−2h), 1 − e^(−2h)(1 − 2h + 2h²)]]
//   with h = dt/T = dt·V/L. Because the stationary covariance does not depend on T, a time-varying airspeed only
//   changes the step h: the output variance stays σ² (the previous form kept the state in physical time and
//   rescaled its output by √T, which changed the variance whenever V changed — a positive feedback when V contained
//   the turbulence itself), and it is exact and unconditionally stable for any h (V → 0 freezes the field,
//   h ≫ 1 gives white samples). Q₁₁ uses its series (h³/3 − h⁴/2 + 2h⁵/5 − 2h⁶/9) for h < 0.02 (cancellation).
//   Autocorrelations (tests/core.test.js): u: e^(−τ/T); v, w: (1 − τ/2T) e^(−τ/T) (Dryden transverse form).
// V is the speed through the frozen turbulence field (Taylor), i.e. relative to the MEAN wind: pass the vehicle's
// NED velocity as sample()'s 5th argument (V = max(|v − U_mean|, 1 m/s)); otherwise the 3rd argument is used as
// before, V = max(airspeed, U_mean, 1 m/s).
//
// FIXED-CLOCK REALISATION (audit F04: the disturbance must not depend on the caller's step). The filters above are
// advanced on a fixed time grid of knots t_k = k·TURB_KNOT_DT (1 ms), five N(0,1) draws per knot in a fixed order
// (u, v₁, v₂, w₁, w₂), each knot step with h = TURB_KNOT_DT·V/L from the V and L (altitude) of the call that needs the
// knot; between knots the unit-variance states are interpolated linearly. sample(t, …, dt) returns the wind at the
// MIDPOINT t + dt/2 of the caller's step (the value the simulator holds over its RK4 step: midpoint quadrature of the
// forcing, second order in dt, where the step-start value was first order), for the turbulence and the 1-cos gusts
// alike. Hence for a given seed the turbulence is ONE function of time, the same for every physics step: identical knots
// (bit for bit at a fixed V and altitude; to O(dt) when V and L follow the vehicle) whenever a call advances at most
// TURB_SINGLE_MAX knots (≤ 16 ms steps; every physics step in use is 0.5–4 ms). A longer gap (offline sampling at
// 10–200 ms, tests) is bridged by ONE exact step over the whole gap (same stationary law and autocorrelation, cheaper,
// but a different draw sequence) followed by one knot step. Steps of 2 ms and 4 ms sample exactly at knots (exact Dryden
// variance and autocorrelation); finer steps also sample between knots, where linear interpolation lowers the variance
// by at most (1 − R(Δ))/2 ≈ 0.75·Δ/T (Δ = 1 ms; worst case T_w = 0.12 s at the 3 m floor of L_w and 25 m/s: 0.6 %; at
// 30 m and 18 m/s: 0.04 %). The state starts at zero at t = 0 (or when the turbulence is switched on) as before.
//
// Mapping of the requirements: "6.5 m/s wind" = mean wind 6.5 m/s with Dryden turbulence whose W20 is
// the mean wind speed ('auto'), giving ~3-sigma peaks of +3–4 m/s; a discrete 1-cos gust can be
// added on top to reproduce a specific peak gust (e.g. 10 m/s for SKY3-008/009).

import { createRng } from './rng.js';
import { DEG } from './math.js';

const FT = 0.3048;
const KT = 0.514444;

// MIL-HDBK-1797 (MIL-F-8785C) low-altitude intensities: wind speed at 20 ft W20 = 15 kt (light), 30 kt (moderate),
// 45 kt (severe); σ_w = 0.1 W20 (light 0.77 m/s, moderate 1.54 m/s, severe 2.31 m/s) and σ_u = σ_v = σ_w/(0.177 +
// 0.000823 h)^0.4 (h in ft; at 30 m: ×1.72). 'auto' = W20 equal to the mean wind speed (the requirement mapping above).
// The turbulence intensity is independent of the mean wind (meanSpeed), which is set separately.
export const TURBULENCE_W20 = { none: 0, light: 15 * KT, moderate: 30 * KT, severe: 45 * KT };
export const TURBULENCE_LEVELS = ['none', 'light', 'moderate', 'severe', 'auto'];

/**
 * W20 (m/s) of a turbulence option: a level name (TURBULENCE_LEVELS, case-insensitive), 'auto' (= meanSpeed), a number
 * (W20 in m/s), or null/undefined (none). An unknown name throws (a typo must not silently fly without turbulence).
 */
export function turbulenceW20(turbulence, meanSpeed = 0) {
  if (turbulence == null || turbulence === false) return 0;
  if (typeof turbulence === 'number') return turbulence > 0 ? turbulence : 0;
  const k = String(turbulence).toLowerCase();
  if (k === 'auto') return meanSpeed > 0 ? meanSpeed : 0;
  if (k in TURBULENCE_W20) return TURBULENCE_W20[k];
  throw new Error(`unknown turbulence level '${turbulence}' (expected ${TURBULENCE_LEVELS.join(' | ')} or W20 in m/s)`);
}

export function drydenParams(heightM, W20) {
  const hft = Math.min(Math.max(heightM / FT, 10), 1000);
  const k = 0.177 + 0.000823 * hft;
  const Lw = hft * FT;
  const Lu = (hft / Math.pow(k, 1.2)) * FT;
  const sw = 0.1 * W20;
  const su = sw / Math.pow(k, 0.4);
  return { Lu, Lv: Lu, Lw, su, sv: su, sw };
}

/** Fixed clock of the turbulence realisation (s): the filters are advanced on knots t_k = k·TURB_KNOT_DT (see header). */
export const TURB_KNOT_DT = 0.001;
/** A call advancing more knots than this bridges the gap with one exact step (different draws, same statistics). */
export const TURB_SINGLE_MAX = 16;

export function createWindModel(opts = {}) {
  const o = {
    meanSpeed: 0,
    meanDirDeg: 0,          // direction the wind comes FROM (0 = from North)
    turbulence: 'auto',     // 'none'|'light'|'moderate'|'severe'|'auto' (W20 = mean speed)|number (W20 in m/s)
    gusts: [],
    seed: 7,
    ...opts,
  };
  // Fixed-clock knots: lower knot kLo (time kLo·KD) and the next one; states in normalised time, unit variance.
  // uL/uH: u filter output; vL/vH, wL/wH: [x1, x2] of the second-order filters.
  const KD = TURB_KNOT_DT;
  let rng, kLo, haveHi, uL, uH, vL, vH, wL, wH, lastFrac, wasOn;
  turbulenceW20(o.turbulence, o.meanSpeed); // validate the level at construction

  function W20() {
    return turbulenceW20(o.turbulence, o.meanSpeed);
  }

  function reset() {
    rng = createRng(o.seed);
    kLo = 0; haveHi = false; lastFrac = 0; wasOn = false;
    uL = 0; uH = 0;
    vL = [0, 0]; vH = [0, 0];
    wL = [0, 0]; wH = [0, 0];
  }
  reset();

  // Exact one-step coefficients for a step of h (normalised time): first-order (u) [a, √(1 − a²)]; second-order (v, w)
  // Φ = e^(−h)[[1 + h, h], [−h, 1 − h]] and the Cholesky factor of Q_d (see header).
  function coef1(h) {
    const a = Math.exp(-h);
    return [a, Math.sqrt(Math.max(0, 1 - a * a))];
  }
  function coef2(h) {
    const e = Math.exp(-h), e2 = e * e, h2 = h * h;
    const q11 = h < 0.02 ? h * h2 * (1 / 3 - h / 2 + 0.4 * h2 - (2 / 9) * h * h2) : 0.25 * (1 - e2 * (1 + 2 * h + 2 * h2));
    const q12 = 0.5 * h2 * e2;
    const q22 = 0.25 * (1 - e2 * (1 - 2 * h + 2 * h2));
    const l11 = Math.sqrt(Math.max(q11, 0));
    const l21 = l11 > 0 ? q12 / l11 : 0;
    const l22 = Math.sqrt(Math.max(q22 - l21 * l21, 0));
    return [e * (1 + h), e * h, -e * h, e * (1 - h), l11, l21, l22];
  }
  // one knot step (draw order u, v1, v2, w1, w2): from the state (u0, v0, w0) into (vOut, wOut); returns the new u
  function knot(u0, v0, w0, vOut, wOut, cu, cv, cw) {
    const u1 = cu[0] * u0 + cu[1] * rng.normal();
    let n1 = rng.normal(), n2 = rng.normal();
    let a = v0[0], b = v0[1];
    vOut[0] = cv[0] * a + cv[1] * b + cv[4] * n1;
    vOut[1] = cv[2] * a + cv[3] * b + cv[5] * n1 + cv[6] * n2;
    n1 = rng.normal(); n2 = rng.normal();
    a = w0[0]; b = w0[1];
    wOut[0] = cw[0] * a + cw[1] * b + cw[4] * n1;
    wOut[1] = cw[2] * a + cw[3] * b + cw[5] * n1 + cw[6] * n2;
    return u1;
  }
  const SQ3 = Math.sqrt(3);
  const out2 = (x) => x[0] + SQ3 * x[1];

  /**
   * Advance the knots so that kLo·KD ≤ tq < (kLo + 1)·KD (knot steps with the current V and Dryden scales p) and return the
   * interpolation fraction. A gap of more than TURB_SINGLE_MAX knots is bridged by one exact step (see header).
   */
  function advanceTo(tq, V, p, t0) {
    const kt = Math.floor(tq / KD + 1e-6);
    // (re)start at the knot of the step START t0 (not of tq = t0 + dt/2, which depends on the step): the state ramps up
    // from there (t0 = 0 for a simulation, so every physics step shares knot 0)
    if (!wasOn) { kLo = Math.max(0, Math.floor(t0 / KD + 1e-6)); haveHi = false; wasOn = true; }
    const n = kt - kLo;
    if (!haveHi || n > 0) {
      const cu = coef1((KD * V) / p.Lu), cv = coef2((KD * V) / p.Lv), cw = coef2((KD * V) / p.Lw);
      if (!haveHi) { uH = knot(uL, vL, wL, vH, wH, cu, cv, cw); haveHi = true; }
      if (n > TURB_SINGLE_MAX) {
        // exact step over the n − 1 knots from the upper knot to the new lower knot kt, then one knot step
        const m = (n - 1) * KD * V;
        // the old lower-knot arrays receive the new lower knot (read from the upper knot), then the upper knot is redrawn
        uL = knot(uH, vH, wH, vL, wL, coef1(m / p.Lu), coef2(m / p.Lv), coef2(m / p.Lw));
        uH = knot(uL, vL, wL, vH, wH, cu, cv, cw);
        kLo = kt;
      } else {
        for (let k = 0; k < n; k++) {
          // the upper knot becomes the lower one; the new upper knot is one step beyond it
          const tv = vL, tw = wL;
          vL = vH; wL = wH; uL = uH;
          vH = tv; wH = tw;
          uH = knot(uL, vL, wL, vH, wH, cu, cv, cw);
          kLo++;
        }
      }
    }
    const f = tq / KD - kLo;
    return f < 0 ? 0 : f > 1 ? 1 : f;
  }

  function meanAt(h) {
    if (o.meanSpeed <= 0) return 0;
    return o.meanSpeed * Math.pow(Math.max(h, 0.5) / 6, 1 / 7);
  }

  /**
   * Wind (NED, m/s) for the step [t, t + dt] at position posNED: the value at the step MIDPOINT t + dt/2 (turbulence on
   * the fixed-clock knots, see header; gusts). dt > 0 advances the turbulence to t + dt/2 (call once per step); dt = 0
   * returns the turbulence of the last call without advancing it (gusts at t). The Dryden speed V (T = L/V) is
   * max(|velNED − U_mean|, 1) when velNED is given, else max(airspeed, U_mean, 1).
   */
  function sample(t, posNED, airspeed = 1, dt = 0, velNED = null) {
    const h = Math.max(-posNED[2], 0);
    const dirTo = (o.meanDirDeg + 180) * DEG;
    const ex = [Math.cos(dirTo), Math.sin(dirTo), 0];   // along-wind unit vector
    const ey = [-ex[1], ex[0], 0];                      // cross-wind
    const U = meanAt(h);
    const wind = [U * ex[0], U * ex[1], 0];
    const tq = dt > 0 ? t + 0.5 * dt : t;

    const w20 = W20();
    if (w20 > 0) {
      const p = drydenParams(Math.max(h, 3.05), w20);
      if (dt > 0) {
        let V;
        if (velNED && velNED.length === 3) {
          V = Math.max(Math.hypot(velNED[0] - U * ex[0], velNED[1] - U * ex[1], velNED[2]), 1);
        } else V = Math.max(airspeed || 0, U, 1);
        lastFrac = advanceTo(tq, V, p, t);
      }
      const f = haveHi ? lastFrac : 0, g = 1 - f;
      const gu = haveHi ? g * uL + f * uH : uL;
      const gv = haveHi ? g * out2(vL) + f * out2(vH) : out2(vL);
      const gw = haveHi ? g * out2(wL) + f * out2(wH) : out2(wL);
      const tu = p.su * gu, tv = p.sv * gv, tw = p.sw * gw;
      wind[0] += tu * ex[0] + tv * ey[0];
      wind[1] += tu * ex[1] + tv * ey[1];
      wind[2] += tw;
    } else wasOn = false;

    for (const g of o.gusts || []) {
      const tau = tq - g.tStart;
      if (tau < 0 || tau > g.duration) continue;
      const v = (g.amplitude / 2) * (1 - Math.cos((2 * Math.PI * tau) / g.duration));
      if (g.vertical) {
        wind[2] -= v; // updraft (NED z down)
      } else {
        const d = ((g.dirDeg ?? o.meanDirDeg) + 180) * DEG;
        wind[0] += v * Math.cos(d);
        wind[1] += v * Math.sin(d);
      }
    }
    return wind;
  }

  return {
    get options() { return o; },
    set(newOpts) { Object.assign(o, newOpts); },
    reset,
    sample,
    meanAt,
  };
}
