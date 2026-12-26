// Barometric altimeter model (static pressure + temperature).
//
//   p = p_ISA(h_AMSL; QNH) + drift_GM + n + Cp_static · q∞ + washPa · rotorLevel
//
// h_AMSL = home altitude − z_NED (+ the sensor's offset below the CG). p_ISA is the standard barometric law referred
// to the sea-level pressure QNH (default 101 325 Pa), which is what PX4 inverts (with its own 101 325 Pa reference)
// to get its baro altitude. drift_GM is the slow weather / thermal drift (Gauss–Markov), n white noise, Cp_static the
// static-port position error coefficient on the free-stream dynamic pressure, washPa the rotor-wash pressure error at
// the reference rotor speed (scaled by mean (Ω/Ω_ref)², the same level the IMU vibration uses).

import { GaussMarkov, quantize } from './noise.js';

const G = 9.80665, R_AIR = 287.053, LAPSE = 0.0065, T0 = 288.15;

export const BARO_DEFAULTS = {
  rateHz: 50,
  noisePa: 1.2,            // 1σ white
  driftPa: 8,              // 1σ GM
  driftTau: 300,           // s
  offsetPa: 0,             // constant bias
  staticCp: -0.02,         // static-port error coefficient (Δp / q∞)
  washPa: 6,               // rotor-wash error at the reference rotor speed (Pa, + = reads high pressure / low altitude)
  lsbPa: 0.02,
  tempNoiseC: 0.05,
  tempOffsetC: 5,          // sensor die above ambient
  qnhPa: 101325,
};

/** ISA pressure (Pa) at geometric altitude h (m AMSL) for sea-level pressure p0. */
export const isaPressure = (h, p0 = 101325) => p0 * Math.pow(1 - (LAPSE * h) / T0, G / (R_AIR * LAPSE));
/** Inverse: pressure altitude (m) for pressure p and reference p0 (what PX4's baro altitude computes). */
export const pressureAltitude = (p, p0 = 101325) => (T0 / LAPSE) * (1 - Math.pow(p / p0, (R_AIR * LAPSE) / G));

export class BaroModel {
  constructor(cfg, rng) {
    this.cfg = { ...BARO_DEFAULTS, ...cfg };
    this.rng = rng;
    this.drift = new GaussMarkov(this.cfg.driftPa, this.cfg.driftTau, rng, 'stationary');
    this.tLast = null;
  }

  /** @param {{altAmsl:number, tempC:number, rho:number, airspeed:number, rotorLevel:number}} tr */
  sample(t, tr) {
    const c = this.cfg, r = this.rng;
    const dt = this.tLast === null ? 1 / c.rateHz : Math.max(0, t - this.tLast);
    this.tLast = t;
    const d = this.drift.step(dt);
    const n = r.normal(), nT = r.normal();
    const q = 0.5 * (tr.rho || 1.225) * (tr.airspeed || 0) ** 2;
    const pTrue = isaPressure(tr.altAmsl, c.qnhPa);
    const p = quantize(pTrue + d + c.offsetPa + c.noisePa * n + c.staticCp * q + c.washPa * (tr.rotorLevel || 0), c.lsbPa);
    const tempC = (Number.isFinite(tr.tempC) ? tr.tempC : 15) + c.tempOffsetC + c.tempNoiseC * nT;
    return { t, pressurePa: p, tempC, pressureAltM: pressureAltitude(p, 101325), truePressurePa: pTrue };
  }
}
