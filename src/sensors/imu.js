// MEMS IMU (accelerometer + gyroscope) model.
//
//   gyro  = sat(q( M_g · ω_true            + b_g + n_g + v_g ))
//   accel = sat(q( M_a · f_true(at the IMU) + b_a + n_a + v_a ))
//
// f at the IMU = f_CG + ω̇ × r + ω × (ω × r), r = IMU position relative to the (true, pose-dependent) CG in body axes.
// M = I + scale error + cross-axis/misalignment (drawn once per run). b = turn-on bias (drawn once) + bias instability
// (Gauss–Markov) + bias random walk. n = white noise of density ND (σ = ND·√(fs/2)). v = rotor-induced vibration, white
// with RMS ∝ mean (Ω/Ω_ref)² over the rotors (imbalance force ∝ Ω²), capped at 2.5× the reference level.
// sat = full-scale range clip, q = quantisation to the LSB. Gyro g-sensitivity adds G·f (rad/s per m/s²).
// All of it is in body FRD axes, as PX4 expects HIL_SENSOR (the IMU is assumed aligned with the body; misalignment is
// part of M).

import { GaussMarkov3, drawVec, drawErrorMatrix, mulMV, quantize, saturate } from './noise.js';

const DEG = Math.PI / 180, G0 = 9.80665;

export const IMU_DEFAULTS = {
  rateHz: 250,
  offset: [0, 0, 0],          // IMU position relative to the CG, body FRD (m)
  // accelerometer
  accelNoiseDensity: 100e-6 * G0,     // m/s²/√Hz (100 µg/√Hz)
  accelBiasTurnOn: 0.05,              // m/s² 1σ per axis, drawn once
  accelBiasInstability: 0.004,        // m/s² 1σ, GM
  accelBiasTau: 300,                  // s
  accelRandomWalk: 0.0003,            // m/s² per √s
  accelScaleSigma: 0.002,             // 1σ scale error
  accelCrossSigma: 0.001,             // 1σ cross-axis / misalignment (rad)
  accelRange: 16 * G0,                // m/s²
  accelLsb: G0 / 2048,                // m/s² per count
  accelVibration: 0.4,                // m/s² RMS at the reference rotor speed
  // gyroscope
  gyroNoiseDensity: 0.003 * DEG,      // rad/s/√Hz
  gyroBiasTurnOn: 0.2 * DEG,          // rad/s 1σ
  gyroBiasInstability: 0.01 * DEG,    // rad/s 1σ, GM
  gyroBiasTau: 300,
  gyroRandomWalk: 0.001 * DEG,        // rad/s per √s
  gyroScaleSigma: 0.002,
  gyroCrossSigma: 0.001,
  gyroRange: 2000 * DEG,
  gyroLsb: (2000 * DEG) / 32768,
  gyroVibration: 0.3 * DEG,           // rad/s RMS at the reference rotor speed
  gyroGSensitivity: 0,                // rad/s per m/s²
  tempOffsetC: 8,                     // IMU die above ambient
};

export class ImuModel {
  constructor(cfg, rng, OmRef) {
    this.cfg = { ...IMU_DEFAULTS, ...cfg };
    this.rng = rng;
    this.OmRef = OmRef || [];
    const c = this.cfg;
    this.Mg = drawErrorMatrix(rng, c.gyroScaleSigma, c.gyroCrossSigma);
    this.Ma = drawErrorMatrix(rng, c.accelScaleSigma, c.accelCrossSigma);
    this.bg0 = drawVec(rng, c.gyroBiasTurnOn);
    this.ba0 = drawVec(rng, c.accelBiasTurnOn);
    this.bgGM = new GaussMarkov3(c.gyroBiasInstability, c.gyroBiasTau, rng, 'stationary');
    this.baGM = new GaussMarkov3(c.accelBiasInstability, c.accelBiasTau, rng, 'stationary');
    this.bgRW = new GaussMarkov3(c.gyroRandomWalk, Infinity, rng);
    this.baRW = new GaussMarkov3(c.accelRandomWalk, Infinity, rng);
    this.tLast = null;
  }

  /** Vibration level relative to the reference (0 with rotors stopped). */
  vibrationLevel(rotorW) {
    const n = rotorW ? rotorW.length : 0;
    if (!n) return 0;
    let acc = 0;
    for (let i = 0; i < n; i++) acc += (rotorW[i] / (this.OmRef[i] || 1)) ** 2;
    return Math.min(2.5, acc / n);
  }

  /** Total current bias (for tests and the truth log). */
  get bias() {
    const g = this.bgGM.value, gr = this.bgRW.value, a = this.baGM.value, ar = this.baRW.value;
    return {
      gyro: [0, 1, 2].map((k) => this.bg0[k] + g[k] + gr[k]),
      accel: [0, 1, 2].map((k) => this.ba0[k] + a[k] + ar[k]),
    };
  }

  /**
   * @param {number} t time (s)
   * @param {{omega:number[], specificForce:number[], omegaDot?:number[], cgOffset?:number[], rotorW?:ArrayLike<number>, tempC?:number}} tr
   */
  sample(t, tr) {
    const c = this.cfg, r = this.rng;
    const dt = this.tLast === null ? 1 / c.rateHz : Math.max(0, t - this.tLast);
    this.tLast = t;
    this.bgGM.step(dt); this.baGM.step(dt); this.bgRW.step(dt); this.baRW.step(dt);
    const nd = [r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal()];
    const bw = c.rateHz / 2, vib = this.vibrationLevel(tr.rotorW);
    const sgN = c.gyroNoiseDensity * Math.sqrt(bw), saN = c.accelNoiseDensity * Math.sqrt(bw);
    const sgV = c.gyroVibration * vib, saV = c.accelVibration * vib;
    const w = tr.omega;
    // lever arm about the true CG (the model body origin is the reference CG; cgOffset is the pose-dependent shift)
    const ro = c.offset, co = tr.cgOffset || [0, 0, 0];
    const rr = [ro[0] - co[0], ro[1] - co[1], ro[2] - co[2]];
    let f = tr.specificForce;
    if (rr[0] || rr[1] || rr[2]) {
      const wd = tr.omegaDot || [0, 0, 0];
      const a1 = cross(wd, rr), a2 = cross(w, cross(w, rr));
      f = [f[0] + a1[0] + a2[0], f[1] + a1[1] + a2[1], f[2] + a1[2] + a2[2]];
    }
    const b = this.bias;
    const gT = mulMV(this.Mg, w), aT = mulMV(this.Ma, f);
    const gyro = new Array(3), accel = new Array(3);
    for (let k = 0; k < 3; k++) {
      const gs = c.gyroGSensitivity ? c.gyroGSensitivity * f[k] : 0;
      gyro[k] = quantize(saturate(gT[k] + b.gyro[k] + gs + sgN * nd[k] + sgV * nd[6 + k], c.gyroRange), c.gyroLsb);
      accel[k] = quantize(saturate(aT[k] + b.accel[k] + saN * nd[3 + k] + saV * nd[9 + k], c.accelRange), c.accelLsb);
    }
    return { t, gyro, accel, tempC: (Number.isFinite(tr.tempC) ? tr.tempC : 15) + c.tempOffsetC, vibration: vib };
  }
}

function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
