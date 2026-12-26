// Air-data and ranging sensors: differential-pressure airspeed sensor and a downward rangefinder.

import { quantize } from './noise.js';

/**
 * Pitot-static probe along body x: airspeed reading (before scale error and noise) for the body-frame air velocity
 * `ab` of magnitude V. c(θ) = cosθ(1 + cosθ − cos²θ) = 1 − (1 − cosθ)²(1 + cosθ) ≈ 1 − θ⁴/2: flat to ≈ ±15°
 * (−0.23 % at 15°, −0.7 % at 20°), 0.97 at 30°, 0.85 at 45°, 0.63 at 60°, 0 at 90° and in reverse flow.
 */
export function pitotReading(ab, V) {
  if (!(V > 1e-6)) return 0;
  const c = ab[0] / V;
  return c > 0 ? V * c * (1 + c - c * c) : 0;
}

export const AIRSPEED_DEFAULTS = {
  rateHz: 50,
  noisePa: 0.8,          // 1σ white
  offsetPa: 0.5,         // 1σ zero offset, drawn once
  scaleSigma: 0.02,      // 1σ (pressure) scale error, drawn once
  lsbPa: 0.01,
  rangePa: 6900,         // ±1 psid sensor
};

/** Differential-pressure (pitot) sensor: Δp = ½ρ V_p² (1 + s) + offset + n. */
export class AirspeedModel {
  constructor(cfg, rng) {
    this.cfg = { ...AIRSPEED_DEFAULTS, ...cfg };
    this.rng = rng;
    this.offset = this.cfg.offsetPa * rng.normal();
    this.scale = 1 + this.cfg.scaleSigma * rng.normal();
  }
  /** @param {{airVelBody:number[], airspeed:number, rho:number, tempC:number}} tr */
  sample(t, tr) {
    const c = this.cfg, n = this.rng.normal();
    const Vp = pitotReading(tr.airVelBody, tr.airspeed);
    let dp = 0.5 * (tr.rho || 1.225) * Vp * Vp * this.scale + this.offset + c.noisePa * n;
    dp = quantize(Math.max(-c.rangePa, Math.min(c.rangePa, dp)), c.lsbPa);
    return { t, diffPressurePa: dp, tempC: Number.isFinite(tr.tempC) ? tr.tempC : 15, trueIas: Vp };
  }
}

export const RANGE_DEFAULTS = {
  rateHz: 20,
  minM: 0.1,
  maxM: 30,
  noiseM: 0.02,
  noiseFrac: 0.005,       // additional 1σ ∝ range
  offset: [0, 0, 0.05],   // sensor position relative to the CG, body FRD (m); points along body +z (down)
  fovDeg: 6,
};

/**
 * Downward rangefinder: distance along body +z from the sensor to the terrain surface, by ray marching against the
 * terrain height function (flat ground at z = 0 when none is given). Out of range → distance NaN, valid false.
 */
export class RangefinderModel {
  constructor(cfg, rng) {
    this.cfg = { ...RANGE_DEFAULTS, ...cfg };
    this.rng = rng;
  }
  /**
   * @param {{posNED:number[], dirNED:number[]}} tr sensor position and pointing direction (unit, world)
   * @param {(n:number,e:number)=>number} groundZ terrain surface z (NED, m) at (n, e)
   */
  sample(t, tr, groundZ) {
    const c = this.cfg, n = this.rng.normal();
    const d = rayTerrain(tr.posNED, tr.dirNED, groundZ, c.maxM * 1.5);
    const valid = Number.isFinite(d) && d >= c.minM && d <= c.maxM;
    const meas = valid ? Math.max(c.minM, d + (c.noiseM + c.noiseFrac * d) * n) : NaN;
    return { t, distance: meas, valid, trueDistance: d, minM: c.minM, maxM: c.maxM };
  }
}

/** Distance along unit ray dir from p to the surface z = groundZ(n, e) (NaN if not hit within maxD). */
export function rayTerrain(p, dir, groundZ, maxD) {
  const gz = groundZ || (() => 0);
  const f = (s) => p[2] + dir[2] * s - gz(p[0] + dir[0] * s, p[1] + dir[1] * s);   // < 0 above ground
  if (f(0) >= 0) return 0;
  const step = 0.25;
  let s0 = 0, f0 = f(0);
  for (let s = step; s <= maxD + 1e-9; s += step) {
    const fs = f(s);
    if (fs >= 0) {
      let a = s0, b = s, fa = f0;
      for (let k = 0; k < 30; k++) {
        const m = 0.5 * (a + b), fm = f(m);
        if ((fm >= 0) === (fa >= 0)) { a = m; fa = fm; } else b = m;
      }
      return 0.5 * (a + b);
    }
    s0 = s; f0 = fs;
  }
  return NaN;
}
