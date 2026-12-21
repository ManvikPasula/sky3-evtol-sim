// Wind model: mean wind with power-law shear + Dryden turbulence (MIL-F-8785C low altitude)
// + discrete 1-cosine gusts.
//
// Dryden low-altitude model (h < 1000 ft), lengths in ft inside the formulas:
//   L_w = h,  L_u = L_v = h / (0.177 + 0.000823 h)^1.2
//   sigma_w = 0.1 W20,  sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
// Shaping filters (T = L / V):
//   H_u(s) ∝ 1/(1 + T s)                     (first order)
//   H_v,w(s) ∝ (1 + √3 T s)/(1 + T s)^2      (second order)
// Each filter is driven by unit-intensity white noise and scaled analytically so that the
// stationary output standard deviation equals sigma (first order: var = 1/(2T); second order in the
// controllable canonical form below: var = 1/T).
//
// Mapping of the requirements: "6.5 m/s wind" = mean wind 6.5 m/s with Dryden turbulence whose W20 is
// the mean wind speed ('auto'), giving ~3-sigma peaks of +3–4 m/s; a discrete 1-cos gust can be
// added on top to reproduce a specific peak gust (e.g. 10 m/s for SKY3-008/009).

import { createRng } from './rng.js';
import { DEG } from './math.js';

const FT = 0.3048;
const KT = 0.514444;

export const TURBULENCE_W20 = { none: 0, light: 15 * KT, moderate: 30 * KT, severe: 45 * KT };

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
  let rng, xu, xv, xw;

  function W20() {
    if (typeof o.turbulence === 'number') return o.turbulence;
    if (o.turbulence === 'auto') return o.meanSpeed;
    return TURBULENCE_W20[o.turbulence] ?? 0;
  }

  function reset() {
    rng = createRng(o.seed);
    xu = 0;
    xv = [0, 0];
    xw = [0, 0];
  }
  reset();

  // second-order filter state update (controllable canonical form), Euler sub-stepped for stability
  function step2(x, T, dt, n) {
    const a0 = 1 / (T * T), a1 = 2 / T;
    const nsub = Math.max(1, Math.ceil(dt / (0.1 * T)));
    const h = dt / nsub;
    for (let i = 0; i < nsub; i++) {
      // white noise of unit intensity held over the sub-step: n / sqrt(dt) spread over sub-steps
      const x0 = x[0], x1 = x[1];
      x[0] = x0 + h * x1;
      x[1] = x1 + h * (-a0 * x0 - a1 * x1) + (n * h) / Math.sqrt(dt);
    }
    // output y = c0 x0 + c1 x1 with c0 = 1/T^2, c1 = sqrt(3)/T  -> var(y) = 1/T
    return x[0] / (T * T) + (Math.sqrt(3) / T) * x[1];
  }

  function meanAt(h) {
    if (o.meanSpeed <= 0) return 0;
    return o.meanSpeed * Math.pow(Math.max(h, 0.5) / 6, 1 / 7);
  }

  function sample(t, posNED, airspeed = 1, dt = 0) {
    const h = Math.max(-posNED[2], 0);
    const dirTo = (o.meanDirDeg + 180) * DEG;
    const ex = [Math.cos(dirTo), Math.sin(dirTo), 0];   // along-wind unit vector
    const ey = [-ex[1], ex[0], 0];                      // cross-wind
    const U = meanAt(h);
    const wind = [U * ex[0], U * ex[1], 0];

    const w20 = W20();
    if (w20 > 0 && dt > 0) {
      const p = drydenParams(Math.max(h, 3.05), w20);
      const V = Math.max(airspeed, U, 1);
      const Tu = p.Lu / V, Tv = p.Lv / V, Tw = p.Lw / V;
      // u: exact discretisation of x' = -x/T + n
      const a = Math.exp(-dt / Tu);
      xu = a * xu + Math.sqrt((1 - a * a) * Tu / 2) * rng.normal();
      const yu = xu * Math.sqrt(2 / Tu);           // unit variance
      const yv = step2(xv, Tv, dt, rng.normal()) * Math.sqrt(Tv);
      const yw = step2(xw, Tw, dt, rng.normal()) * Math.sqrt(Tw);
      const tu = p.su * yu, tv = p.sv * yv, tw = p.sw * yw;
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
