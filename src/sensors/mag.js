// Three-axis magnetometer model.
//
//   m = sat(q( W · (R_wb^T · B_earth) + b_hard + Σ_i k_i · I_motor,i + k_batt · I_batt + n ))
//
// B_earth from PX4's WMM tables at the vehicle's position (geo.js), so the field direction and strength match what
// PX4's EKF2 and preflight checks expect. W = I + soft-iron error (drawn once), b_hard the hard-iron offset (drawn once
// unless given). Current interference: each motor lead / ESC and the battery leads produce a field proportional to
// their current, falling off as 1/d³ (dipole) from a reference distance of 0.3 m; the direction is drawn once per run
// (a fixed property of the wiring loom). The default coefficients are typical of a mag on a mast ≈ 0.3 m from the
// motors; mounting it next to the power wiring is what `degraded` represents. Units: gauss (PX4's HIL_SENSOR unit).

import { drawVec, drawErrorMatrix, mulMV, quantize, saturate } from './noise.js';

export const MAG_DEFAULTS = {
  rateHz: 100,
  offset: [0, 0, 0],         // mag position relative to the CG, body FRD (m)
  noiseGauss: 0.002,         // 1σ white per axis
  hardIronGauss: 0.01,       // 1σ per axis, drawn once (or give hardIron: [x,y,z])
  softIronSigma: 0.01,       // 1σ scale / cross terms
  motorGaussPerA: 0.0006,    // at the 0.3 m reference distance
  battGaussPerA: 0.0003,     // at the 0.3 m reference distance
  refDistance: 0.3,
  rangeGauss: 8,
  lsbGauss: 0.0015,
  anomalyGauss: [0, 0, 0],   // local field anomaly, NED (e.g. steel structure near the pad)
};

export class MagModel {
  constructor(cfg, rng, { rotorHubs = [], battPos = null } = {}) {
    this.cfg = { ...MAG_DEFAULTS, ...cfg };
    const c = this.cfg;
    this.rng = rng;
    this.W = drawErrorMatrix(rng, c.softIronSigma, c.softIronSigma);
    const hi = drawVec(rng, c.hardIronGauss);
    this.hardIron = Array.isArray(c.hardIron) ? c.hardIron.slice() : hi;
    const dist = (p) => Math.max(0.05, Math.hypot(p[0] - c.offset[0], p[1] - c.offset[1], p[2] - c.offset[2]));
    const unit = () => { const v = drawVec(rng, 1); const n = Math.hypot(...v) || 1; return v.map((x) => x / n); };
    this.motorK = rotorHubs.map((h) => {
      const u = unit(), k = c.motorGaussPerA * (c.refDistance / dist(h)) ** 3;
      return u.map((x) => x * k);
    });
    const ub = unit(), kb = battPos ? c.battGaussPerA * (c.refDistance / dist(battPos)) ** 3 : 0;
    this.battK = ub.map((x) => x * kb);
  }

  /** @param {{q:number[], earthNED:number[], motorCurrents?:number[], battCurrent?:number}} tr */
  sample(t, tr, qRotateInv) {
    const c = this.cfg, r = this.rng;
    const n = [r.normal(), r.normal(), r.normal()];
    const B = tr.earthNED, a = c.anomalyGauss || [0, 0, 0];
    const bBody = qRotateInv(tr.q, [B[0] + a[0], B[1] + a[1], B[2] + a[2]]);
    const m = mulMV(this.W, bBody);
    const I = tr.motorCurrents || [];
    for (let i = 0; i < this.motorK.length; i++) {
      const Ii = Math.abs(I[i] || 0), k = this.motorK[i];
      m[0] += k[0] * Ii; m[1] += k[1] * Ii; m[2] += k[2] * Ii;
    }
    const Ib = tr.battCurrent || 0;
    for (let k = 0; k < 3; k++) {
      m[k] += this.hardIron[k] + this.battK[k] * Ib + c.noiseGauss * n[k];
      m[k] = quantize(saturate(m[k], c.rangeGauss), c.lsbGauss);
    }
    return { t, field: m, trueBody: bBody };
  }
}
