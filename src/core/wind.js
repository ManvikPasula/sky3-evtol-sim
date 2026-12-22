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

export function createWindModel(opts = {}) {
  const o = {
    meanSpeed: 0,
    meanDirDeg: 0,          // direction the wind comes FROM (0 = from North)
    turbulence: 'auto',     // 'none'|'light'|'moderate'|'severe'|'auto' (W20 = mean speed)|number (W20 in m/s)
    gusts: [],
    seed: 7,
    ...opts,
  };
  let rng, yu, xv, xw;
  turbulenceW20(o.turbulence, o.meanSpeed); // validate the level at construction

  function W20() {
    return turbulenceW20(o.turbulence, o.meanSpeed);
  }

  function reset() {
    rng = createRng(o.seed);
    yu = 0;
    xv = [0, 0];
    xw = [0, 0];
  }
  reset();

  // first-order (u) exact step in normalised time, h = dt/T; unit stationary variance
  function step1(y, h) {
    const a = Math.exp(-h);
    return a * y + Math.sqrt(Math.max(0, 1 - a * a)) * rng.normal();
  }
  // second-order (v, w) exact step in normalised time (see header); returns the unit-variance output
  function step2(x, h) {
    const e = Math.exp(-h), e2 = e * e, h2 = h * h;
    const q11 = h < 0.02 ? h * h2 * (1 / 3 - h / 2 + 0.4 * h2 - (2 / 9) * h * h2) : 0.25 * (1 - e2 * (1 + 2 * h + 2 * h2));
    const q12 = 0.5 * h2 * e2;
    const q22 = 0.25 * (1 - e2 * (1 - 2 * h + 2 * h2));
    const l11 = Math.sqrt(Math.max(q11, 0));
    const l21 = l11 > 0 ? q12 / l11 : 0;
    const l22 = Math.sqrt(Math.max(q22 - l21 * l21, 0));
    const n1 = rng.normal(), n2 = rng.normal();
    const x0 = x[0], x1 = x[1];
    x[0] = e * ((1 + h) * x0 + h * x1) + l11 * n1;
    x[1] = e * (-h * x0 + (1 - h) * x1) + l21 * n1 + l22 * n2;
    return out2(x);
  }
  const SQ3 = Math.sqrt(3);
  const out2 = (x) => x[0] + SQ3 * x[1];

  function meanAt(h) {
    if (o.meanSpeed <= 0) return 0;
    return o.meanSpeed * Math.pow(Math.max(h, 0.5) / 6, 1 / 7);
  }

  /**
   * Wind (NED, m/s) at time t and position posNED. dt > 0 advances the turbulence filters by dt (call once per
   * step); dt = 0 returns the current turbulence without advancing it. The Dryden speed V (T = L/V) is
   * max(|velNED − U_mean|, 1) when velNED is given, else max(airspeed, U_mean, 1).
   */
  function sample(t, posNED, airspeed = 1, dt = 0, velNED = null) {
    const h = Math.max(-posNED[2], 0);
    const dirTo = (o.meanDirDeg + 180) * DEG;
    const ex = [Math.cos(dirTo), Math.sin(dirTo), 0];   // along-wind unit vector
    const ey = [-ex[1], ex[0], 0];                      // cross-wind
    const U = meanAt(h);
    const wind = [U * ex[0], U * ex[1], 0];

    const w20 = W20();
    if (w20 > 0) {
      const p = drydenParams(Math.max(h, 3.05), w20);
      let V;
      if (velNED && velNED.length === 3) {
        V = Math.max(Math.hypot(velNED[0] - U * ex[0], velNED[1] - U * ex[1], velNED[2]), 1);
      } else V = Math.max(airspeed || 0, U, 1);
      let gu = yu, gv, gw;
      if (dt > 0) {
        yu = gu = step1(yu, (dt * V) / p.Lu);
        gv = step2(xv, (dt * V) / p.Lv);
        gw = step2(xw, (dt * V) / p.Lw);
      } else { gv = out2(xv); gw = out2(xw); }
      const tu = p.su * gu, tv = p.sv * gv, tw = p.sw * gw;
      wind[0] += tu * ex[0] + tv * ey[0];
      wind[1] += tu * ex[1] + tv * ey[1];
      wind[2] += tw;
    }

    for (const g of o.gusts || []) {
      const tau = t - g.tStart;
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
