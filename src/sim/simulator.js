// Simulator: fixed-step physics (500 Hz RK4) + flight controller (250 Hz) + environment + sensor model +
// mission sequencing + telemetry. Runs identically in Node (tests, trade study) and the browser (UI).
//
// SENSORS (SensorModel below): the controller never sees physics internals. Each control tick it gets
//   omega        rate gyro  = ω + white noise (density gyroNoiseDensity) + broadband vibration
//   specificForce accelerometer = F_aero+rotor+gear / m + white noise + vibration
//   rotorW       ESC RPM telemetry (rad/s) with relative noise
//   airspeed     pitot-static probe along body x: true airspeed (incl. turbulence) × flow-angle response c(θ) ×
//                calibration scale (2 % 1σ per seed) + noise, 0 in reverse flow. c(θ) = cosθ(1 + cosθ − cos²θ), θ = angle
//                between the flow and the probe axis: flat to ≈ ±15° (|Δq/q| < 0.5 %, the insensitivity cone of a
//                hemispherical-head pitot-static tube, Gracey NACA R-1303), 0.97 at 30°, 0.63 at 60°, 0 at 90°. (A bare
//                body-x component V cosθ read 0.55 % low at a tailsitter's 6° cruise AoA, so its TECS flew 18.14 m/s
//                for an 18.0 m/s setpoint.)
//   windNED      nav-filter wind estimate ŵ: first-order lag (windEstTau) of the true wind — the controller does
//                not see instantaneous turbulence through it
//   airVelBody   nav-filter air-relative velocity Rᵀ(v_NED − ŵ)  ('ideal': all three are the true values)
//   pos, vel, q  navigation-filter output: truth + EKF2-class estimator errors ('realistic': Gauss–Markov tilt 0.3°,
//                heading 1.5°, horizontal position 0.7 m, baro height 0.4 m, velocity 0.07 m/s; see SENSOR_PROFILES)
//   servo        servo position feedback; gear.touching = landing detector; Vbatt = pack voltage
//   aoaVane      (optional, cfg.aoaVane) body angle of attack from a flow vane, 0.5° 1σ noise; absent by default
// All of it is delayed by `delaySteps` controller samples (transport delay). Vibration amplitude scales
// with rotor speed squared (rotor imbalance force ∝ Ω²), normalised to Ω_ref = 0.6·Ω_max (≈ hover).
// Profiles: 'realistic' (default) and 'ideal' (no noise, no delay). Select with opts.sensors
// ('ideal' | 'realistic' | { ...overrides }) or, in Node, the environment variable SKY3_SENSORS.
// Optional constant sensor errors (cfg.gyroBias rad/s, cfg.accelBias m/s², 3-vectors) and an IMU lever arm
// (cfg.imuOffset, body m from the true CG: f_imu = f_cg + ω̇×r + ω×(ω×r)) are used by the model-mismatch cases.
//
// MODEL MISMATCH (opts.plant, see perturbPlantModel): the PLANT (physics) can be given a perturbed copy of the
// vehicle while the CONTROLLER keeps the nominal model it was designed with — the controller's mass, inertia,
// rotor thrust model (RPM → thrust estimate, Ω command inversion), CG/arm lengths and effectiveness are then
// wrong by the stated amount, as on a real aircraft with an unannounced heavier payload, a worn prop, a
// mis-loaded battery or an inertia estimate from CAD. { massFrac, thrustFrac, cgShiftX, inertiaFrac,
// gyroBiasDeg, accelBias, navAttBiasDeg }.

import { G0, DEG, qFromEuler, qToEuler, vNorm, qRotate, m3Inverse, vCross, qMul, qNormalize } from '../core/math.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { createWindModel } from '../core/wind.js';
import { createRng } from '../core/rng.js';
import { createPhysics } from '../physics/model.js';
import { createBattery } from '../physics/battery.js';
import { kvToKt } from '../physics/motor.js';
import { buildRotorTable } from '../physics/rotor.js';
import { buildVehicle } from '../vehicle/builder.js';
import { FlightController } from '../control/controller.js';
import { buildMission, MissionSequencer } from './mission.js';

export const DEFAULT_ENV = {
  tempC: 15, elevation: 0,
  wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'auto', gusts: [] },
};

export const SENSOR_PROFILES = {
  ideal: {
    gyroNoiseDensity: 0, accelNoiseDensity: 0, gyroVibration: 0, accelVibration: 0, vibration: 0,
    rpmNoise: 0, airspeedNoise: 0, delaySteps: 0,
    windEstTau: 0,                   // nav-filter wind estimate = true instantaneous wind
    pitot: false,                    // airspeed = magnitude of the true air-relative velocity
    // navigation filter = truth (no estimator errors)
    navAttSigmaDeg: 0, navYawSigmaDeg: 0, navPosSigmaH: 0, navPosSigmaV: 0, navVelSigma: 0, airspeedScaleSigma: 0,
    aoaVane: false,                  // optional AoA vane (see measure); off by default
  },
  realistic: {
    gyroNoiseDensity: 0.003 * DEG,   // rad/s/√Hz   (ICM-42688-P class MEMS gyro)
    accelNoiseDensity: 100e-6 * G0,  // m/s²/√Hz    (100 µg/√Hz)
    gyroVibration: 0.3 * DEG,        // rad/s RMS broadband vibration at Ω_ref (after the IMU's on-chip DLPF)
    accelVibration: 0.4,             // m/s² RMS at Ω_ref
    vibration: 1,                    // multiplier on the two vibration terms (0 = isolated IMU, 3 = poor mount)
    rpmNoise: 0.003,                 // ESC eRPM telemetry, 1σ relative
    airspeedNoise: 0.3,              // m/s 1σ (differential-pressure pitot)
    delaySteps: 1,                   // transport delay, controller samples (4 ms at 250 Hz)
    // Air data. A pitot-static probe measures the flow component along the probe (body x) and reads 0 for
    // reverse flow; nothing on the aircraft measures the instantaneous 3-D air vector. The air-relative velocity
    // the controller uses (rotor inflow, surface effectiveness, crab, tailsitter flight-path angle) is the nav
    // filter's v_NED − ŵ, with the wind estimate ŵ lagging the true wind by windEstTau (PX4 EKF2 defaults,
    // EKF2_WIND_NSD = 0.05 m/s²/√Hz vs 1.4 m/s airspeed noise, give τ ≈ 9 s; 5 s is generous). Turbulence is
    // therefore NOT known to the controller except through the pitot (along x) and the accelerometer.
    windEstTau: 5,
    pitot: true,
    // NAVIGATION-FILTER ERRORS (PX4 EKF2-class estimate from GNSS + baro + magnetometer + IMU). The controller's pos, vel
    // and q are the estimate, not the truth. Each error is a first-order Gauss–Markov process (seeded, own RNG stream so
    // the IMU-noise sequence is unchanged), x_k+1 = e^(−dt/τ) x_k + σ√(1 − e^(−2dt/τ)) n_k, smoothed by a first-order
    // low-pass (1–5 s, see SensorModel._initNav) because an EKF error evolves smoothly between aiding updates. 1σ values:
    //  * tilt (about N and E, each): 0.3° 1σ, τ 60 s — EKF2 tilt accuracy with a MEMS IMU and GNSS velocity aiding is
    //    0.1–0.5° (accelerometer-bias-limited: 0.1 m/s² ≈ 0.6°; PX4 log review guide: < 1° innovation-consistent);
    //  * heading: 1.5° 1σ, τ 100 s — magnetometer heading after calibration, 1–3° with motor-current interference
    //    (PX4 EKF2 with mag fusion; GNSS-heading systems reach 0.3°);
    //  * horizontal position: 0.7 m 1σ per axis, τ 60 s — GNSS (u-blox M8N/M9N class: 1.5–2.5 m CEP absolute, but the
    //    position RELATIVE to the take-off point drifts with ionosphere/multipath correlation times of ~1 min); starts at 0
    //    at arming (home = where the GNSS said the vehicle was);
    //  * vertical: 0.4 m 1σ, τ 30 s — barometer (MS5611/BMP388 class, ±0.08 hPa relative ≈ ±0.7 m, prop-wash static-
    //    pressure error 0.2–1 m); starts at 0 at arming (EKF2 height origin);
    //  * velocity: 0.07 m/s 1σ per axis, τ 5 s — GNSS Doppler velocity (u-blox 0.05 m/s CEP) through the EKF;
    //  * airspeed: constant scale error (pitot calibration / installation position error), 2 % 1σ, drawn once per seed;
    //    the pitot white noise is airspeedNoise.
    // Attitude errors start from a steady-state draw (alignment error); the heading/tilt errors rotate the estimate in the
    // local-level (NED) frame: q̂ = δq(e_N, e_E, e_ψ) ⊗ q. The nav air velocity R(q̂)ᵀ(v̂ − ŵ) carries the errors.
    // Constant estimator biases (mismatch-bias case): cfg.navAttBias = [e_N, e_E, e_ψ] rad.
    navAttSigmaDeg: 0.3, navAttTau: 60,
    navYawSigmaDeg: 1.5, navYawTau: 100,
    navPosSigmaH: 0.7, navPosTauH: 60,
    navPosSigmaV: 0.4, navPosTauV: 30,
    navVelSigma: 0.07, navVelTau: 5,
    airspeedScaleSigma: 0.02,
    // Optional AoA vane (opts.sensors { aoaVane: true }): not fitted by default (small UAVs rarely carry one).
    aoaVane: false, aoaVaneNoiseDeg: 0.5,
  },
};

/** Resolve a sensor option ('ideal' | 'realistic' | object | undefined → env SKY3_SENSORS → realistic). */
export function resolveSensorConfig(opt) {
  let name = 'realistic', over = {};
  const envName = typeof process !== 'undefined' && process.env ? process.env.SKY3_SENSORS : undefined;
  if (typeof opt === 'string') name = opt;
  else if (opt && typeof opt === 'object') { name = opt.profile || envName || 'realistic'; over = opt; }
  else if (envName) name = envName;
  const base = SENSOR_PROFILES[name] || SENSOR_PROFILES.realistic;
  const cfg = { ...base, ...over, profile: SENSOR_PROFILES[name] ? name : 'realistic' };
  delete cfg.seed;
  return cfg;
}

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

export class SensorModel {
  constructor(model, cfg, hz, seed = 1) {
    this.model = model;
    this.cfg = cfg;
    this.hz = hz;
    this.rng = createRng(((seed * 7919) ^ 0x5bd1e995) >>> 0);
    this.seed = seed;
    const Vnom = model.battery ? model.battery.S * 3.7 : 22.2;
    this.OmRef = model.rotors.map((r) => 0.6 * 0.92 * Vnom / kvToKt(r.motor.Kv));
    this.queue = [];
    this._initNav();
  }
  reset() { this.queue.length = 0; this.wEst = null; this._initNav(); }

  /**
   * Navigation-error state (see SENSOR_PROFILES.realistic): Gauss–Markov processes on its own RNG stream. Position errors
   * start at 0 (home / height origin at arming), velocity and attitude errors from their steady-state distribution;
   * the pitot scale error is drawn once.
   */
  _initNav() {
    const c = this.cfg, D = Math.PI / 180;
    this.navRng = createRng(((this.seed * 104729) ^ 0x2545f491) >>> 0);
    const r = this.navRng;
    // GM state x (σ_x, τ) smoothed by a first-order low-pass y (τ_s): the estimator propagates with the IMU between aiding
    // updates, so its error is smooth (a bare first-order GM has white increments: its "velocity" is unbounded and its
    // high-frequency content reached the yaw/thrust loops as RPM noise). σ_x = σ√((τ + τ_s)/τ) so that σ_y = σ.
    // τ_s: position 2 s (error rate ≈ σ/√(τ τ_s) ≈ 0.06 m/s, consistent with the velocity error), height 2 s, velocity 1 s,
    // tilt 2 s (≈ 0.03°/s), heading 5 s (≈ 0.07°/s).
    const gm = (sigma, tau, ts) => ({ sigma: (sigma || 0) * Math.sqrt(((tau || 60) + ts) / (tau || 60)), tau: tau || 60, ts, x: 0, y: 0 });
    this.nav = {
      att: [gm(c.navAttSigmaDeg * D, c.navAttTau, 2), gm(c.navAttSigmaDeg * D, c.navAttTau, 2), gm(c.navYawSigmaDeg * D, c.navYawTau, 5)],
      pos: [gm(c.navPosSigmaH, c.navPosTauH, 2), gm(c.navPosSigmaH, c.navPosTauH, 2), gm(c.navPosSigmaV, c.navPosTauV, 2)],
      vel: [gm(c.navVelSigma, c.navVelTau, 1), gm(c.navVelSigma, c.navVelTau, 1), gm(c.navVelSigma, c.navVelTau, 1)],
      scale: 1 + (c.airspeedScaleSigma > 0 ? c.airspeedScaleSigma * r.normal() : 0),
    };
    // steady-state start (alignment error): y ~ N(0, σ²), x ~ y + N(0, σ_x² − σ²) (approximately the joint stationary law)
    for (const p of [...this.nav.att, ...this.nav.vel]) {
      if (!(p.sigma > 0)) continue;
      const sy = p.sigma * Math.sqrt(p.tau / (p.tau + p.ts));
      p.y = sy * r.normal(); p.x = p.y + Math.sqrt(Math.max(0, p.sigma ** 2 - sy ** 2)) * r.normal();
    }
    this.navOn = this.nav.att.some((p) => p.sigma > 0) || this.nav.pos.some((p) => p.sigma > 0) || this.nav.vel.some((p) => p.sigma > 0) || !!c.navAttBias;
  }

  /** Advance the navigation-error processes by one sample; returns { dPos, dVel, dAtt } (dAtt incl. constant bias). */
  _navStep() {
    const dt = 1 / this.hz, r = this.navRng;
    const step = (p) => {
      if (!(p.sigma > 0)) return 0;
      const a = Math.exp(-dt / p.tau);
      p.x = a * p.x + p.sigma * Math.sqrt(1 - a * a) * r.normal();
      p.y += (1 - Math.exp(-dt / p.ts)) * (p.x - p.y);
      return p.y;
    };
    const n = this.nav, b = this.cfg.navAttBias;
    return {
      dPos: n.pos.map(step), dVel: n.vel.map(step),
      dAtt: n.att.map((p, k) => step(p) + (b ? b[k] || 0 : 0)),
    };
  }

  /** Build the measured packet from the true state `s` and physics evaluation `ev`. */
  measure(s, ev, envNow) {
    const c = this.cfg, rng = this.rng, nR = this.model.rotors.length;
    const bw = this.hz / 2;
    // vibration ∝ rotor imbalance force ∝ Ω²
    let vib = 0;
    if (c.vibration > 0) {
      let acc = 0;
      for (let i = 0; i < nR; i++) acc += (s.rotorW[i] / this.OmRef[i]) ** 2;
      vib = c.vibration * Math.min(2.5, acc / Math.max(1, nR));
    }
    const sg = Math.sqrt(c.gyroNoiseDensity ** 2 * bw + (c.gyroVibration * vib) ** 2);
    const sa = Math.sqrt(c.accelNoiseDensity ** 2 * bw + (c.accelVibration * vib) ** 2);
    const omega = sg > 0 ? [s.omega[0] + sg * rng.normal(), s.omega[1] + sg * rng.normal(), s.omega[2] + sg * rng.normal()] : [...s.omega];
    let sf = ev.specificForce;
    const ro = c.imuOffset;
    if (ro && ev.omegaDot) {
      // IMU not at the (true) CG: f_imu = f_cg + ω̇ × r + ω × (ω × r)
      const a1 = vCross(ev.omegaDot, ro), a2 = vCross(s.omega, vCross(s.omega, ro));
      sf = [sf[0] + a1[0] + a2[0], sf[1] + a1[1] + a2[1], sf[2] + a1[2] + a2[2]];
    }
    const specificForce = sa > 0 ? [sf[0] + sa * rng.normal(), sf[1] + sa * rng.normal(), sf[2] + sa * rng.normal()] : [...sf];
    const gb = c.gyroBias, ab = c.accelBias;
    if (gb) for (let k = 0; k < 3; k++) omega[k] += gb[k];
    if (ab) for (let k = 0; k < 3; k++) specificForce[k] += ab[k];
    const rotorW = new Float64Array(nR);
    for (let i = 0; i < nR; i++) rotorW[i] = s.rotorW[i] > 0 ? Math.max(0, s.rotorW[i] * (1 + c.rpmNoise * (c.rpmNoise > 0 ? rng.normal() : 0))) : 0;
    const V = ev.airspeed;
    const nz = c.airspeedNoise > 0 ? c.airspeedNoise * rng.normal() : 0;
    // navigation estimate: v̂ = v + δv, p̂ = p + δp, q̂ = δq ⊗ q (local-level small rotation e_N, e_E, e_ψ)
    let pos = s.pos, vel = s.vel, q = s.q;
    if (this.navOn) {
      const e = this._navStep();
      pos = [s.pos[0] + e.dPos[0], s.pos[1] + e.dPos[1], s.pos[2] + e.dPos[2]];
      vel = [s.vel[0] + e.dVel[0], s.vel[1] + e.dVel[1], s.vel[2] + e.dVel[2]];
      const h = 0.5, dq = [1, h * e.dAtt[0], h * e.dAtt[1], h * e.dAtt[2]];
      const nq = Math.hypot(dq[0], dq[1], dq[2], dq[3]);
      q = qNormalize(qMul([dq[0] / nq, dq[1] / nq, dq[2] / nq, dq[3] / nq], s.q));
    }
    const ks = this.nav.scale;
    let airVelBody, windNED, Vm;
    if (c.windEstTau > 0 || c.pitot) {
      // nav-filter wind estimate: first-order lag of the true wind (starts unknown = 0 on the ground)
      const wt = envNow.windNED || [0, 0, 0];
      if (!this.wEst) this.wEst = [0, 0, 0];
      const a = c.windEstTau > 0 ? Math.min(1, 1 / (this.hz * c.windEstTau)) : 1;
      for (let k = 0; k < 3; k++) this.wEst[k] += a * (wt[k] - this.wEst[k]);
      windNED = [...this.wEst];
      const rel = [vel[0] - windNED[0], vel[1] - windNED[1], vel[2] - windNED[2]];
      // body frame: R(q̂)ᵀ rel
      const qc = [q[0], -q[1], -q[2], -q[3]];
      airVelBody = qRotate(qc, rel);
      // pitot: true airspeed (incl. turbulence) × flow-angle response × calibration scale + noise, no reverse-flow reading
      Vm = c.pitot ? Math.max(0, ks * pitotReading(ev.airVelBody, V) + nz) : Math.max(0, ks * V + nz);
    } else {
      Vm = Math.max(0, ks * V + nz);
      const k = V > 1e-3 ? Vm / V : 0;
      airVelBody = V > 1e-3 ? [ev.airVelBody[0] * k, ev.airVelBody[1] * k, ev.airVelBody[2] * k] : [Vm, 0, 0];
      const aW = qRotate(s.q, airVelBody);
      windNED = [s.vel[0] - aW[0], s.vel[1] - aW[1], s.vel[2] - aW[2]];
    }
    const pkt = {
      t: s.t, pos: [...pos], vel: [...vel], q: [...q], omega, specificForce,
      airVelBody, airspeed: Vm, rotorW, servo: Float64Array.from(s.servo), rho: envNow.rho, windNED,
      gear: { touching: !!(ev.gear && ev.gear.touching) }, Vbatt: ev.Vbatt,
    };
    // optional AoA vane (cfg.aoaVane, off in both profiles): body AoA of the true local air velocity at the CG (incl.
    // turbulence) + white noise aoaVaneNoiseDeg; no reading below 5 m/s (vane not aligned) or in reverse flow.
    // Not modelled: pitch-rate-induced flow at the vane station and wing upwash (calibrated out on a real installation).
    if (c.aoaVane) {
      const ab = ev.airVelBody;
      pkt.aoaVane = V > 5 && ab[0] > 0 ? Math.atan2(ab[2], ab[0]) + (c.aoaVaneNoiseDeg ?? 0.5) * DEG * rng.normal() : null;
    }
    const d = c.delaySteps | 0;
    if (d <= 0) return pkt;
    this.queue.push(pkt);
    while (this.queue.length > d + 1) this.queue.shift();
    return this.queue[0];
  }
}

/**
 * Perturbed PLANT copy of a built vehicle for model-mismatch runs (the controller keeps `model`).
 *   massFrac     +0.15 = 15 % heavier: the extra mass is added to the PAYLOAD (unannounced heavier payload), so the
 *                CG and inertia move with it as they would; the payload increment is iterated to hit the fraction.
 *   cgShiftX     +0.03 = true CG 3 cm FORWARD of the nominal one (−: aft): the payload is moved along x by the
 *                amount that shifts the CG by exactly this (mis-loaded payload; mass unchanged).
 *   inertiaFrac  +0.2 = inertia tensor ×1.2 (CAD estimate error); applied after the above.
 *   thrustFrac   −0.08 = every rotor makes 8 % less thrust at a given speed and inflow (worn/chipped props, wrong
 *                prop batch: C_T table ×0.92, induced-inflow ratio ×√0.92, torque unchanged ⇒ worse FM).
 * The geometry changes are made by rebuilding from model.params with the vehicle builder (every position is then
 * consistent with the new CG). Returns { plant, info } with the achieved Δmass, ΔCG, inertia scale and the IMU
 * lever arm r_imu = cg_nominal − cg_true (body axes; the IMU stays where the nominal CG was).
 */
export function perturbPlantModel(model, p = {}) {
  const info = { massFrac: 0, cgShiftX: 0, inertiaFrac: 0, thrustFrac: 0, imuOffset: [0, 0, 0] };
  const massFrac = p.massFrac || 0, cgShiftX = p.cgShiftX || 0, inertiaFrac = p.inertiaFrac || 0, thrustFrac = p.thrustFrac || 0;
  let plant = model;
  if ((massFrac || cgShiftX) && model.params) {
    const base = model.params;
    const m0 = model.mass, cg0 = model.cgDatum || [0, 0, 0];
    const pay0 = (base.mass && base.mass.payload) ?? 1.5;
    const payX0 = (base.payload && base.payload.x) ?? 0;
    let dPay = massFrac * m0, dX = 0;
    const build = () => {
      const q = JSON.parse(JSON.stringify(base));
      q.mass = { ...(q.mass || {}), payload: pay0 + dPay };
      q.payload = { ...(q.payload || {}), x: payX0 + dX };
      return buildVehicle(q);
    };
    // CG shift by payload displacement: Δx_cg = m_pay·Δx_pay/m (one Newton step, then a correction)
    let b = build();
    for (let it = 0; it < 4; it++) {
      const em = massFrac ? (b.mass - m0) / m0 - massFrac : 0;
      const ec = cgShiftX ? (b.cgDatum[0] - cg0[0]) - cgShiftX : 0;
      if (Math.abs(em) < 1e-4 && Math.abs(ec) < 2e-4) break;
      if (massFrac) dPay -= em * m0;
      if (cgShiftX) dX -= ec * b.mass / Math.max(0.05, pay0 + dPay);
      b = build();
    }
    plant = b;
    info.massFrac = (b.mass - m0) / m0;
    info.cgShift = [b.cgDatum[0] - cg0[0], b.cgDatum[1] - cg0[1], b.cgDatum[2] - cg0[2]];
    info.cgShiftX = info.cgShift[0];
    info.payloadKg = pay0 + dPay; info.payloadDx = dX;
    info.imuOffset = [-info.cgShift[0], -info.cgShift[1], -info.cgShift[2]];
  } else if (massFrac) {
    // no params (hand-built model): scale the rigid body only
    plant = { ...model, mass: model.mass * (1 + massFrac), inertia: model.inertia.map((r) => r.map((x) => x * (1 + massFrac))) };
    plant.inertiaInv = m3Inverse(plant.inertia);
    info.massFrac = massFrac;
  }
  if (inertiaFrac) {
    const I = plant.inertia.map((r) => r.map((x) => x * (1 + inertiaFrac)));
    plant = { ...plant, inertia: I, inertiaInv: m3Inverse(I) };
    info.inertiaFrac = inertiaFrac;
  }
  if (thrustFrac) {
    const k = 1 + thrustFrac, kv = Math.sqrt(Math.max(k, 0));
    plant = {
      ...plant,
      rotors: plant.rotors.map((r) => {
        const tb = r.table || buildRotorTable(r);
        const t2 = { ...tb, CT: Float64Array.from(tb.CT, (x) => x * k), LI: Float64Array.from(tb.LI, (x) => x * kv), CT0: tb.CT0 * k, key: `${tb.key}|ct×${k}` };
        return { ...r, table: t2 };
      }),
    };
    info.thrustFrac = thrustFrac;
  }
  info.massKg = plant.mass;
  info.nominalMassKg = model.mass;
  return { plant, info };
}

const PHASE_OF_MODE = { ground: 'ground', spinup: 'takeoff', takeoff: 'takeoff', hover: 'hover', front: 'front', fw: 'cruise', back: 'back', land: 'land', landed: 'landed' };
const STEADY_WIN = 2.0; // s, limit-cycle analysis window at the end of hover / cruise phases
/** Minimum of arr[i0..] by a loop (Math.min(...arr) overflows the call stack beyond ~1e5 elements: a 45-min cruise). */
function minFrom(arr, i0 = 0) {
  let m = Infinity;
  for (let i = i0; i < arr.length; i++) if (arr[i] < m) m = arr[i];
  return m;
}

export class Simulator {
  constructor(model, opts = {}) {
    this.model = model;
    this.opts = { dt: 0.002, ctrlEvery: 2, logHz: 50, seed: 1, missionType: 'transition-test', missionOpts: {}, ...opts };
    this.env0 = { ...DEFAULT_ENV, ...(opts.env || {}), wind: { ...DEFAULT_ENV.wind, ...((opts.env || {}).wind || {}) } };
    // model mismatch: the plant flies a perturbed copy, the controller keeps the nominal model (and its own
    // physics instance for the surface-effectiveness finite differences)
    this.plantPerturbation = opts.plant || null;
    const pert = this.plantPerturbation;
    const { plant, info } = pert ? perturbPlantModel(model, pert) : { plant: model, info: null };
    this.plantModel = plant;
    this.plantInfo = info;
    this.sensorCfg = this._sensorCfgWithErrors(resolveSensorConfig(opts.sensors));
    this.physics = createPhysics(plant);
    this.ctrlPhysics = plant === model ? this.physics : createPhysics(model);
    this.ctrlHz = 1 / (this.opts.dt * this.opts.ctrlEvery);
    this.ctrl = new FlightController(model, this.ctrlPhysics, { rateHz: this.ctrlHz });
    this.reset();
  }

  /** Add the mismatch case's constant IMU errors / lever arm to a resolved sensor config. */
  _sensorCfgWithErrors(cfg) {
    const p = this.plantPerturbation;
    if (!p) return cfg;
    const out = { ...cfg };
    const vec = (x, scale = 1) => (Array.isArray(x) ? x.map((v) => v * scale) : [x * scale, x * scale, x * scale]);
    if (p.gyroBiasDeg) out.gyroBias = vec(p.gyroBiasDeg, DEG);
    if (p.accelBias) out.accelBias = vec(p.accelBias);
    // constant navigation-estimate attitude bias [e_N, e_E, e_ψ] (deg): tilt about north / east and heading
    if (p.navAttBiasDeg) out.navAttBias = vec(p.navAttBiasDeg, DEG);
    const r = this.plantInfo && this.plantInfo.imuOffset;
    if (r && (r[0] || r[1] || r[2])) out.imuOffset = r;
    return out;
  }

  setEnvironment(env) {
    this.env0 = { ...this.env0, ...env, wind: { ...this.env0.wind, ...(env.wind || {}) } };
    this._buildEnv();
  }

  setSensors(opt) {
    this.sensorCfg = this._sensorCfgWithErrors(resolveSensorConfig(opt));
    this.sensors = new SensorModel(this.model, this.sensorCfg, this.ctrlHz, this.opts.seed);
  }

  setMission(type, missionOpts = {}) {
    this.opts.missionType = type;
    this.opts.missionOpts = missionOpts;
    this.mission = new MissionSequencer(type === 'manual' ? [] : buildMission(type, missionOpts));
    this.missionStarted = false;
  }

  _buildEnv() {
    const e = this.env0;
    this.atmo = atmosphereFromSurfaceTemp(e.tempC, e.elevation, 0);
    this.wind = createWindModel({ ...e.wind, seed: e.wind.seed ?? this.opts.seed });
    this.battery = this.model.battery ? createBattery(this.model.battery, e.tempC) : null;
  }

  reset() {
    this._buildEnv();
    const tail = this.model.vtolType === 'tailsitter';
    const heading = this.opts.missionOpts.heading ?? 0;
    const q = qFromEuler(0, tail ? 90 * DEG : 0, heading);
    const z = this.physics.restingZ(q);
    this.state = this.physics.initialState({ pos: [0, 0, z + 0.002], q });
    this.ctrl.reset(this.state);
    this.sensors = new SensorModel(this.model, this.sensorCfg, this.ctrlHz, this.opts.seed);
    this.cmd = this.ctrl.lastCmd;
    this.envNow = { rho: this.atmo.rho, tempC: this.env0.tempC, windNED: [0, 0, 0], battery: this.battery, g: G0 };
    this.stepCount = 0;
    this.log = [];
    this.events = [];
    this.phases = [];
    this.curPhase = null;
    this.crashed = false;
    this.crashReason = null;
    this.finished = false;
    this.manual = null;
    this.setMission(this.opts.missionType, this.opts.missionOpts);
    this.lastEval = this.physics.evaluate(this.state, this.cmd, this.envNow);
    this.lastSensors = null;
    this.maxNz = 1; this.minNz = 1;
    this.maxNzAir = 1; this.minNzAir = 1; this.maxLoadG = 1;
    this.touchdownVz = null;
    this.touchdown = null;        // first landing contact { t, vz, vh, speed, tiltDeg }
    this.touchdownWorst = null;   // worst over all landing contacts (bounces)
    this._wasTouching = true;     // starts resting on the gear
    this._airborne = false;
    this.gustStats = null;
    this._accum = 0;
  }

  /** Begin the loaded mission (auto mode). */
  start() { this.missionStarted = true; }

  setManual(sticks) {
    this.manual = sticks;
    this.ctrl.manualMode = !!sticks;
    this.ctrl.manual = sticks;
  }

  command(name, arg) {
    if (name === 'start') return this.start();
    if (name === 'transition') {
      const mode = this.ctrl.mode;
      // current heading as the autopilot knows it (navigation estimate), not the true attitude
      if (mode === 'hover') this.ctrl.command('front', { heading: this.ctrl._heading((this.lastSensors || this.state).q) });
      else if (mode === 'fw' || mode === 'front') this.ctrl.command('back');
      return;
    }
    this.ctrl.command(name, arg);
  }

  // ------------------------------------------------------------------------------------------ mission
  _missionTick(t) {
    if (!this.missionStarted || this.mission.done) return;
    const it = this.mission.current;
    const c = this.ctrl;
    // the navigator works with the navigation estimate (what the autopilot knows), not the true state
    const nav = this.lastSensors || this.state;
    if (!it._issued) {
      it._issued = true;
      it._t0 = t;
      c.itemDone = false;
      const pos = nav.pos;
      switch (it.type) {
        case 'takeoff': c.command('takeoff', { alt: it.alt }); break;
        case 'hover': c.command('hover'); it._hoverPos = [...this.state.pos]; it._hoverPosNav = [...pos]; break; // gust-hold metrics: TRUE position, and the controller's own hold error against its NAV estimate
        case 'front-transition': {
          // transitionHeading 'track' (default): accelerate along the mission heading. 'into-wind': accelerate into
          // the measured wind (upwind direction of the hover drag estimate, ≥ 2 m/s of wind ≈ 0.25 m/s² of drag
          // acceleration), then the cruise item turns onto the track in FW; falls back to the track heading in calm.
          let h = it.heading ?? 0;
          const mode = it.transitionHeading ?? this.opts.missionOpts.transitionHeading ?? 'track';
          if (mode === 'into-wind') {
            const w = this.lastSensors?.windNED;
            if (w && Math.hypot(w[0], w[1]) >= 2) h = Math.atan2(-w[1], -w[0]);
            else if (c.windAccNE && Math.hypot(c.windAccNE[0], c.windAccNE[1]) > 0.25) h = Math.atan2(-c.windAccNE[1], -c.windAccNE[0]);
            it._intoWindHeading = h;
          }
          c.command('front', { heading: h });
          break;
        }
        case 'cruise': {
          const h = it.heading ?? c.track?.heading ?? 0;
          let line = { start: [pos[0], pos[1]], dir: [Math.cos(h), Math.sin(h)] };
          if (it.returnHome) {
            const d = Math.hypot(pos[0], pos[1]) || 1;
            line = { start: [pos[0], pos[1]], dir: [-pos[0] / d, -pos[1] / d] };
          }
          c.command('fw', { speed: it.speed, hSp: it.alt ?? -pos[2], line, loiter: null });
          it._startPos = [...pos];
          break;
        }
        case 'loiter': {
          const v = nav.vel, sp = Math.hypot(v[0], v[1]) || 1;
          const r = it.radius;
          const center = [pos[0] - (v[1] / sp) * r, pos[1] + (v[0] / sp) * r];
          c.command('fw', { speed: it.speed, loiter: { center, radius: r, dir: 1 } });
          break;
        }
        case 'back-transition': c.command('back'); break;
        case 'goto': c.command('goto', { pos: it.pos }); break;
        case 'land': c.command('land'); break;
        default: break;
      }
    }
    let done = false;
    const el = t - it._t0;
    switch (it.type) {
      case 'takeoff': done = c.mode === 'hover' && el > 0.5; break;
      case 'hover':
        if (it.gustTest) this._gustTick(it);
        done = c.mode === 'hover' && el >= it.duration;
        break;
      // done in FW, or back in hover after an aborted transition (not while the stability gate still holds it)
      case 'front-transition': done = c.mode === 'fw'; if (c.mode === 'hover' && el > 1 && !c.frontPending) done = true; break;
      case 'cruise': {
        const p = nav.pos, s = it._startPos;
        const dist = Math.hypot(p[0] - s[0], p[1] - s[1]);
        if (it.returnHome) done = Math.hypot(p[0], p[1]) < Math.max(60, 4 * (it.speed || 18));
        else done = (it.duration != null && el >= it.duration) || (it.distance != null && dist >= it.distance);
        if (c.mode !== 'fw') done = true;
        break;
      }
      case 'loiter': done = el >= it.duration || c.mode !== 'fw'; break;
      case 'back-transition': done = c.mode === 'hover'; break;
      case 'goto': {
        const p = nav.pos;
        done = (Math.hypot(p[0] - it.pos[0], p[1] - it.pos[1]) < 1.5 && vNorm(nav.vel) < 0.6) || el > 60;
        break;
      }
      case 'land': done = c.mode === 'landed' && c.collective <= 0; break;
      default: done = true;
    }
    if (done) {
      this.events.push({ t, type: 'mission-item-done', item: it.type });
      this.mission.itemDone(t);
      if (this.mission.done) { this.finished = true; this.events.push({ t, type: 'mission-complete' }); }
    }
  }

  _gustTick(it) {
    const p = this.state.pos, h = it._hoverPos;
    if (!this.gustStats) this.gustStats = { n: 0, sumSq: 0, max: 0, altMax: 0, sumSqAlt: 0, yawMax: 0, navSumSq: 0, navMax: 0 };
    const g = this.gustStats;
    const e = Math.hypot(p[0] - h[0], p[1] - h[1]);
    const ea = Math.abs(p[2] - h[2]);
    g.n++; g.sumSq += e * e; g.max = Math.max(g.max, e); g.altMax = Math.max(g.altMax, ea); g.sumSqAlt += ea * ea;
    // controller hold error: the navigation estimate against the estimate at the start of the hold. The true error
    // above adds the GNSS/EKF position drift (Gauss–Markov, the same statistics for every design); this one is the
    // design-dependent part (airframe + control law + wind response). With the 'ideal' profile both coincide.
    const pn = (this.lastSensors || this.state).pos, hn = it._hoverPosNav || h;
    const en = Math.hypot(pn[0] - hn[0], pn[1] - hn[1]);
    g.navSumSq += en * en; g.navMax = Math.max(g.navMax, en);
  }

  // ------------------------------------------------------------------------------------------ stepping
  stepOnce() {
    if (this.crashed) return;
    const dt = this.opts.dt;
    const s = this.state;
    // environment
    // Dryden: wind.js takes the vehicle velocity and uses the speed relative to the MEAN wind (frozen field);
    // its filters are exact in normalised time, so a time-varying speed never changes the turbulence variance.
    this.envNow.windNED = this.wind.sample(s.t, s.pos, undefined, dt, s.vel);
    this.envNow.rho = atmosphereFromSurfaceTemp(this.env0.tempC, this.env0.elevation, Math.max(0, -s.pos[2])).rho;

    if (this.stepCount % this.opts.ctrlEvery === 0) {
      const ev = this.physics.evaluate(s, this.cmd, this.envNow);
      this.lastEval = ev;
      const sensors = this.sensors.measure(s, ev, this.envNow);
      this.lastSensors = sensors;
      this._missionTick(s.t);
      this.cmd = this.ctrl.update(dt * this.opts.ctrlEvery, sensors);
      if (this.ctrl.events.length) { this.events.push(...this.ctrl.events); this.ctrl.events.length = 0; }
      this._trackPhase(ev);
      if (this.stepCount % Math.round(1 / (this.opts.logHz * dt)) === 0) this.log.push(this._frame(ev));
      this._checkCrash(ev);
    }
    this.state = this.physics.step(s, this.cmd, this.envNow, dt);
    this.stepCount++;
  }

  /** Advance simulated time by dtSim (seconds). */
  step(dtSim) {
    this._accum += dtSim;
    const dt = this.opts.dt;
    let n = Math.floor(this._accum / dt + 1e-9);
    this._accum -= n * dt;
    while (n-- > 0 && !this.crashed) this.stepOnce();
    return this.snapshot();
  }

  _checkCrash(ev) {
    const s = this.state;
    const bad = !Number.isFinite(s.pos[2]) || !Number.isFinite(s.q[0]) || !Number.isFinite(s.vel[0]);
    if (bad) { this.crashed = true; this.crashReason = 'numerical divergence (NaN)'; }
    const touching = !!(ev.gear && ev.gear.touching);
    const vmag = vNorm(s.vel);
    const mode = this.ctrl.mode;
    const alt = -s.pos[2];
    if (mode === 'ground' || mode === 'landed') this._airborne = false;
    else if (alt > 1.0) this._airborne = true;
    if (touching) {
      // Every NEW gear contact of the landing (first touchdown and any bounce) is recorded with its sink rate,
      // horizontal speed and attitude: a vertical-speed-only check passes a touchdown that slides in at 4 m/s
      // with 30° of lean (tilt-wing, 6.5 m/s head wind), i.e. a nose-over / prop strike on a real aircraft.
      if (!this._wasTouching && (mode === 'land' || mode === 'landed')) {
        const ax = qRotate(s.q, this.model.vtolType === 'tailsitter' ? [1, 0, 0] : [0, 0, -1]);
        const rec = {
          t: s.t, mode, vz: s.vel[2], vh: Math.hypot(s.vel[0], s.vel[1]), speed: vmag,
          tiltDeg: Math.acos(Math.max(-1, Math.min(1, -ax[2]))) / DEG,
        };
        if (this.touchdownVz == null) { this.touchdownVz = s.vel[2]; this.touchdown = rec; }
        const w = this.touchdownWorst || (this.touchdownWorst = { vz: -Infinity, vh: 0, speed: 0, tiltDeg: 0, n: 0 });
        w.vz = Math.max(w.vz, rec.vz); w.vh = Math.max(w.vh, rec.vh); w.speed = Math.max(w.speed, rec.speed);
        w.tiltDeg = Math.max(w.tiltDeg, rec.tiltDeg); w.n++;
      }
      // impact: fast ground contact in the landing, or ANY ground contact once airborne outside the landing /
      // take-off phases (a 2 m/s sink onto the ground in hover or during a transition is not a landing)
      const flight = mode === 'hover' || mode === 'front' || mode === 'fw' || mode === 'back' || (mode === 'takeoff' && this._airborne);
      if (vmag > 4.5 || (flight && this._airborne)) {
        this.crashed = true;
        this.crashReason = vmag > 4.5 ? `ground impact at ${vmag.toFixed(1)} m/s in mode ${mode}` : `unplanned ground contact at ${vmag.toFixed(1)} m/s in mode ${mode}`;
      }
    }
    this._wasTouching = touching;
    // structural check: hard upside-down near ground
    const up = qRotate(s.q, [0, 0, -1]);
    if (!this.model.vtolType.startsWith('tail') && -s.pos[2] < 2 && up[2] > 0.3 && this.ctrl.mode !== 'ground') {
      this.crashed = true; this.crashReason = 'inverted near ground';
    }
    if (this.crashed) this.events.push({ t: s.t, type: 'crash', reason: this.crashReason });
  }

  _trackPhase(ev) {
    const s = this.state;
    const name = PHASE_OF_MODE[this.ctrl.mode] || this.ctrl.mode;
    const P = ev.Pbus;
    if (!this.curPhase || this.curPhase.name !== name) {
      if (this.curPhase) this.phases.push(this._phaseRecord(this.curPhase));
      const nR = this.model.rotors.length, nS = this.model.servos.length;
      const N = Math.round(STEADY_WIN * this.ctrlHz);
      this.curPhase = {
        name, t0: s.t, J0: s.usedJ, Ah0: s.usedAh, pos0: [...s.pos], alt0: -s.pos[2], altMin: -s.pos[2], altMax: -s.pos[2],
        peakPowerW: 0, sumP: 0, n: 0, maxPitch: 0, maxRoll: 0, maxAlpha: -1e9, vMax: 0, maxTiltDev: 0,
        maxAlphaAtVs: -1e9, // max (free-stream, geometric) wing AoA while the airspeed is ≥ the 1-g stall speed
        maxStallAtVs: 0,    // max stalled fraction of the lifting wing(s) while V ≥ V_s (see _wingStallFraction)
        maxStallLoadAtVs: 0, // max (stalled fraction × wing share of the weight) while V ≥ 1.1 V_s
        // power history at the control rate (steady-state mean over the last half of the phase)
        pHist: [],
        // energy-corrected steady power (see _phaseRecord): mechanical energy m g h + ½ m V_air² (J), rotor thrust power
        // Σ T·V_ax and rotor electrical power Σ P_rotor (W) at the control rate
        eHist: [], tpHist: [], prHist: [],
        vfHist: [],          // airspeed low-passed with τ = 0.5 s (speed-margin metric over the last half)
        // ring buffers over the last STEADY_WIN seconds (limit-cycle metrics)
        ring: { N, k: 0, full: false, P: new Float64Array(N), W: Array.from({ length: nR }, () => new Float64Array(N)), S: Array.from({ length: nS }, () => new Float64Array(N)) },
      };
    }
    const c = this.curPhase;
    const e = qToEuler(s.q);
    c.altMin = Math.min(c.altMin, -s.pos[2]); c.altMax = Math.max(c.altMax, -s.pos[2]);
    c.peakPowerW = Math.max(c.peakPowerW, P); c.sumP += P; c.n++;
    c.pHist.push(P);
    {
      const mP = this.plantModel.mass;
      c.eHist.push(mP * (G0 * -s.pos[2] + 0.5 * ev.airspeed * ev.airspeed));
      let tp = 0, pr = 0;
      const ro = ev.rotors, rs = ev.rotorStates;
      if (ro) for (let i = 0; i < ro.length; i++) { pr += ro[i].Pbus || 0; tp += (ro[i].T || 0) * ((rs && rs[i] && rs[i].Vax) || 0); }
      c.tpHist.push(tp); c.prHist.push(pr);
    }
    c.maxPitch = Math.max(c.maxPitch, Math.abs(e[1])); c.maxRoll = Math.max(c.maxRoll, Math.abs(e[0]));
    // quaternion-based tilt metric (Euler roll/yaw are singular for a nose-up tailsitter): angle of the
    // hover thrust axis (body −z, or +x for a tailsitter) from the vertical
    const up = qRotate(s.q, this.model.vtolType === 'tailsitter' ? [1, 0, 0] : [0, 0, -1]);
    c.maxTiltDev = Math.max(c.maxTiltDev, Math.acos(Math.max(-1, Math.min(1, -up[2]))));
    if (ev.airspeed > 5) c.maxAlpha = Math.max(c.maxAlpha, ev.alphaWing ?? ev.alpha);
    c.vMax = Math.max(c.vMax, ev.airspeed);
    // 1-g stall speed at the current density (TAS) of the PLANT
    const vs = this._vStall();
    if (vs > 0 && ev.airspeed >= vs) {
      c.maxAlphaAtVs = Math.max(c.maxAlphaAtVs, ev.alphaWing ?? ev.alpha);
      const sf = this._wingStallFraction(ev);
      c.maxStallAtVs = Math.max(c.maxStallAtVs, sf);
      // share of the weight that hangs on the (partly) separated wing: σ_wing × (1 − rotor vertical force / W), counted
      // above 1.1 V_s (stall-warning margin: there 1-g flight needs only C_L ≤ 0.83 C_L,max, so separation means the
      // control law drove the wing past what it needs; between V_s and 1.1 V_s the wing is near C_L,max by definition
      // and a tilt-wing/tailsitter conversion has to pass through separated flow while the rotors take the weight).
      // A stalled wing is harmless while the rotors carry the aircraft (tailsitter/tilt-wing pitch-up, deliberate
      // post-stall deceleration); it is a stall in the flight-mechanics sense when the wing must carry the load.
      if (ev.airspeed >= 1.1 * vs) {
        const W = this.plantModel.mass * G0;
        const share = Math.max(0, Math.min(1, 1 - (ev.rotorLift || 0) / W));
        c.maxStallLoadAtVs = Math.max(c.maxStallLoadAtVs, sf * share);
      }
    }
    const kf = Math.min(1, (1 / this.ctrlHz) / 0.5);
    this._vf = this._vf == null ? ev.airspeed : this._vf + kf * (ev.airspeed - this._vf);
    c.vfHist.push(this._vf);
    const r = c.ring;
    r.P[r.k] = P;
    for (let i = 0; i < r.W.length; i++) r.W[i][r.k] = s.rotorW[i];
    for (let j = 0; j < r.S.length; j++) r.S[j][r.k] = s.servo[j];
    r.k++; if (r.k >= r.N) { r.k = 0; r.full = true; }
    if (!['ground', 'landed'].includes(name)) { this.maxNz = Math.max(this.maxNz, ev.nz); this.minNz = Math.min(this.minNz, ev.nz); }
    // airborne load factors (no gear contact): body-z nz and the total specific-force magnitude |f|/g, which is
    // the thrust-axis load for a nose-up tailsitter (whose body z is horizontal in hover)
    if (!(ev.gear && ev.gear.touching) && !['ground', 'landed'].includes(name)) {
      const f = ev.specificForce;
      this.maxNzAir = Math.max(this.maxNzAir, ev.nz); this.minNzAir = Math.min(this.minNzAir, ev.nz);
      this.maxLoadG = Math.max(this.maxLoadG, Math.hypot(f[0], f[1], f[2]) / G0);
    }
  }

  /**
   * Stalled fraction of the lifting wing(s): Σ q·A·σ / Σ q·A over the strips of the 'wing' and 'rearwing' surfaces,
   * with the strip's LOCAL dynamic pressure q and separation blend σ (0 attached … 1 separated) from the physics, so
   * strips washed by a rotor slipstream (tilt-wing, tailsitter, blown inboard sections) count with their own, lower
   * angle of attack and higher q. > 0.5 means most of the lift-carrying wing is separated.
   */
  _wingStallFraction(ev) {
    if (!ev.surfaces) return 0;
    let num = 0, den = 0;
    for (const sf of ev.surfaces) {
      if ((sf.group !== 'wing' && sf.group !== 'rearwing') || !sf.strips) continue;
      const surf = this.plantModel.surfaces.find((x) => x.name === sf.name);
      for (let i = 0; i < sf.strips.length; i++) {
        const d = sf.strips[i];
        const A = surf && surf.strips[i] ? surf.strips[i].area : 1;
        const w = (d.q || 0) * A;
        num += w * (d.sigma || 0); den += w;
      }
    }
    return den > 0 ? num / den : 0;
  }

  /** 1-g stall speed (TAS) of the plant at the current air density, from the builder's sea-level V_s. */
  _vStall() {
    const vs0 = this.plantModel.derived && this.plantModel.derived.vStall;
    if (!(vs0 > 0)) return 0;
    return vs0 * Math.sqrt(1.225 / Math.max(0.5, this.envNow.rho || 1.225));
  }

  /** Limit-cycle metrics over the ring buffer (last STEADY_WIN s of a phase). */
  _steadyStats(c) {
    const r = c.ring;
    const n = r.full ? r.N : r.k;
    if (n < 0.5 * r.N) return null;
    const order = (arr) => { const o = new Float64Array(n); const k0 = r.full ? r.k : 0; for (let i = 0; i < n; i++) o[i] = arr[(k0 + i) % r.N]; return o; };
    const mean = (a) => a.reduce((x, y) => x + y, 0) / a.length;
    const std = (a, m) => Math.sqrt(a.reduce((x, y) => x + (y - m) ** 2, 0) / a.length);
    const P = order(r.P);
    const Pm = mean(P);
    // high-frequency ripple: deviation from a 0.1 s centred moving average (removes the slow manoeuvre/trim
    // drift, keeps oscillations above ~5 Hz) — a bang-bang / limit cycle shows up here
    const hfRms = (a) => {
      const w = Math.max(3, Math.round(0.1 * this.ctrlHz)), h = Math.floor(w / 2);
      let s2 = 0, cnt = 0;
      for (let i = h; i < a.length - h; i++) {
        let s = 0; for (let k = i - h; k <= i + h; k++) s += a[k];
        s2 += (a[i] - s / (2 * h + 1)) ** 2; cnt++;
      }
      return cnt ? Math.sqrt(s2 / cnt) : 0;
    };
    let rpmRipple = 0, rpmRippleRotor = -1;
    r.W.forEach((buf, i) => {
      const a = order(buf); const m = mean(a);
      if (m < 30) return; // stopped / folded rotor
      const f = hfRms(a) / m;
      if (f > rpmRipple) { rpmRipple = f; rpmRippleRotor = i; }
    });
    let servoRippleDeg = 0, servoRippleName = null;
    r.S.forEach((buf, j) => {
      const f = hfRms(order(buf)) / DEG;
      if (f > servoRippleDeg) { servoRippleDeg = f; servoRippleName = this.model.servos[j].name; }
    });
    return {
      window: n / this.ctrlHz, powerMeanW: Pm, powerStdW: std(P, Pm), powerStdFrac: Pm > 1 ? std(P, Pm) / Pm : 0,
      powerHfFrac: Pm > 1 ? hfRms(P) / Pm : 0, rpmRipple, rpmRippleRotor: rpmRippleRotor >= 0 ? this.model.rotors[rpmRippleRotor].name : null,
      servoRippleDeg, servoRippleName,
    };
  }

  /** True when the air mass moved uniformly over [t0, t1]: no Dryden turbulence (W20 = 0) and no discrete gust active. */
  _uniformAir(t0, t1) {
    const w = this.env0.wind || {};
    const tb = w.turbulence;
    const w20 = typeof tb === 'number' ? tb : tb === 'auto' ? (w.meanSpeed || 0) : tb && tb !== 'none' ? 1 : 0;
    if (w20 > 0) return false;
    return !(w.gusts || []).some((g) => g.tStart < t1 && g.tStart + (g.duration || 0) > t0);
  }

  /** Phase summary record (pure: does not modify the running phase). */
  _phaseRecord(c) {
    const s = this.state;
    const dur = s.t - c.t0;
    const h = c.pHist;
    const i0 = Math.floor(h.length / 2);
    const nH = h.length - i0;
    let pRaw = null, dEdt = null, etaP = null, pSteady = null;
    if (nH > 0) {
      let sp = 0, st = 0, se = 0, ste = 0, stt = 0, tp = 0, pr = 0;
      for (let i = i0; i < h.length; i++) {
        const t = (i - i0) / this.ctrlHz, E = c.eHist[i];
        sp += h[i]; st += t; se += E; ste += t * E; stt += t * t; tp += c.tpHist[i]; pr += c.prHist[i];
      }
      pRaw = sp / nH;
      pSteady = pRaw;
      // ENERGY-CORRECTED STEADY POWER (wing-borne phases): P_steady = P̄_bus − (dE_mech/dt)/η_p over the last half of the
      // phase, E_mech = m g h + ½ m V_air² (plant mass, true altitude and airspeed), dE/dt = least-squares slope over the
      // window, η_p = Σ T·V_ax / Σ P_rotor = the propulsive (thrust-power / electrical) efficiency measured over the same
      // window (prop × motor × ESC, ≈ 0.45–0.65 in cruise). The bare window mean is biased while the altitude/speed still
      // settle after the FW entry (TECS: a 0.7 m descent over the 15 s window of a 30 s cruise is ≈ 3 % of the cruise
      // power). The first-order correction uses the average η_p for the marginal one (small window drift: residual error
      // ≈ 0.1 × correction). Applied only where η_p ≥ 0.2 (thrust along the flight path); hover phases keep the mean.
      // Valid only in a uniformly moving air mass (calm or steady mean wind): in turbulence or a discrete gust the air
      // does work on the aircraft and the air-relative E_mech changes are gust work, not propulsive work (a 15 s slope of
      // ½ m V_air² with σ_u ≈ 1 m/s, L_u/V ≈ 9 s is ±10–25 W of "correction"): the window mean is reported there.
      if (nH > 10 && pr > 0) {
        const den = nH * stt - st * st;
        dEdt = den > 0 ? (nH * ste - st * se) / den : 0;
        etaP = tp / pr;
        // power balance η_p P_bus = D V + dE/dt: a descent (dE/dt < 0) is paid for by gravity, steady flight costs more
        if (etaP >= 0.2 && this._uniformAir(c.t0 + i0 / this.ctrlHz, s.t)) pSteady = pRaw - dEdt / etaP;
      }
    }
    return {
      name: c.name, t0: c.t0, t1: s.t, duration: dur,
      energyWh: (s.usedJ - c.J0) / 3600, avgPowerW: c.n ? c.sumP / c.n : 0, peakPowerW: c.peakPowerW,
      steadyPowerW: pSteady, steadyPowerRawW: pRaw, steadyDEdtW: dEdt, steadyEtaP: etaP,
      distance: Math.hypot(s.pos[0] - c.pos0[0], s.pos[1] - c.pos0[1]),
      altStart: c.alt0, altEnd: -s.pos[2], altMin: c.altMin, altMax: c.altMax, altLoss: c.alt0 - c.altMin, altGain: c.altMax - c.alt0,
      maxPitchDeg: c.maxPitch / DEG, maxRollDeg: c.maxRoll / DEG, maxTiltDeg: c.maxTiltDev / DEG, maxAlphaDeg: c.maxAlpha > -1e8 ? c.maxAlpha / DEG : null, vMax: c.vMax,
      maxAlphaAtVsDeg: c.maxAlphaAtVs > -1e8 ? c.maxAlphaAtVs / DEG : null, maxStallAtVs: c.maxStallAtVs, maxStallLoadAtVs: c.maxStallLoadAtVs,
      vMinSteady: c.vfHist.length > 10 ? minFrom(c.vfHist, Math.floor(c.vfHist.length / 2)) : null,
      vStall: this._vStall(),
      steady: this._steadyStats(c),
    };
  }

  _frame(ev) {
    const s = this.state;
    const e = qToEuler(s.q);
    const st = this.ctrl.status;
    return {
      t: s.t, mode: this.ctrl.mode, phase: PHASE_OF_MODE[this.ctrl.mode] || this.ctrl.mode, sub: this.ctrl.sub,
      pos: [...s.pos], vel: [...s.vel], q: [...s.q], euler: e.map((x) => x / DEG), omega: s.omega.map((x) => x / DEG),
      airspeed: ev.airspeed, groundspeed: Math.hypot(s.vel[0], s.vel[1]), alt: -s.pos[2], vz: -s.vel[2],
      alpha: ev.alpha / DEG, alphaWing: (ev.alphaWing ?? ev.alpha) / DEG, beta: ev.beta / DEG, nz: ev.nz,
      rotors: ev.rotors.map((r) => ({ rpm: (r.Omega * 60) / (2 * Math.PI), thrust: r.T, power: r.Pbus, current: r.I, duty: r.duty })),
      servos: Array.from(s.servo).map((x) => x / DEG), tiltDeg: st.tiltDeg || [],
      Pbus: ev.Pbus, Pavionics: this.model.avionicsPowerW || 0, Vbatt: ev.Vbatt, Ibatt: ev.Ibatt, soc: ev.soc, usedWh: s.usedJ / 3600,
      // battery thermal state and current rating (physics/model.js; exceedance is reported, not enforced)
      battTempC: ev.battTempC, battIcell: ev.battIcell, battCurrentRatio: ev.battCurrentRatio,
      battOverCurrent: !!ev.battOverCurrent, battPowerLimited: !!ev.battPowerLimited,
      wingLift: ev.wingLift, rotorLift: ev.rotorLift, wind: [...this.envNow.windNED], saturation: st.satFrac || 0,
      transition: st.chi ?? 0, rho: this.envNow.rho,
    };
  }

  snapshot() {
    const ev = this.lastEval;
    return ev ? this._frame(ev) : null;
  }

  /** Mission summary. Side-effect free: the running phase is reported as if it ended now. */
  summary() {
    const ph = this.curPhase ? [...this.phases, this._phaseRecord(this.curPhase)] : [...this.phases];
    const find = (n) => ph.filter((p) => p.name === n);
    const front = find('front')[0] || null, back = find('back')[0] || null;
    const cruise = find('cruise');
    const hover = find('hover');
    const totalWh = this.state.usedJ / 3600;
    const g = this.gustStats;
    const wavg = (list) => (list.length ? list.reduce((a, p) => a + p.avgPowerW * p.duration, 0) / Math.max(1e-6, list.reduce((a, p) => a + p.duration, 0)) : null);
    // steady cruise: the longest cruise segment (last 50 % of it); steady hover: the first hover phase
    const mainCruise = cruise.length ? cruise.reduce((a, p) => (p.duration > a.duration ? p : a)) : null;
    const firstHover = hover[0] || null;
    return {
      model: this.model.id, crashed: this.crashed, crashReason: this.crashReason, finished: this.finished,
      simTime: this.state.t, totalWh, phases: ph, sensors: this.sensorCfg.profile,
      front: front && { duration: front.duration, distance: front.distance, energyWh: front.energyWh, peakPowerW: front.peakPowerW, altLoss: front.altLoss, altGain: front.altGain, maxAlphaDeg: front.maxAlphaDeg, maxAlphaAtVsDeg: front.maxAlphaAtVsDeg, maxStallAtVs: front.maxStallAtVs, maxStallLoadAtVs: front.maxStallLoadAtVs },
      back: back && { duration: back.duration, distance: back.distance, energyWh: back.energyWh, peakPowerW: back.peakPowerW, altLoss: back.altLoss, altGain: back.altGain, maxAlphaDeg: back.maxAlphaDeg, maxAlphaAtVsDeg: back.maxAlphaAtVsDeg, maxStallAtVs: back.maxStallAtVs, maxStallLoadAtVs: back.maxStallLoadAtVs },
      // cruise speed margin: minimum of the 0.5 s-filtered airspeed over the steady half of the main cruise / V_s
      cruiseVminSteady: mainCruise ? mainCruise.vMinSteady : null,
      cruiseSpeedMargin: mainCruise && mainCruise.vMinSteady != null && mainCruise.vStall > 0 ? mainCruise.vMinSteady / mainCruise.vStall : null,
      plant: this.plantInfo,
      cruiseAvgPowerW: wavg(cruise),
      hoverAvgPowerW: wavg(hover),
      // energy-corrected (see _phaseRecord); the bare window mean, dE_mech/dt and η_p alongside
      cruiseSteadyPowerW: mainCruise ? mainCruise.steadyPowerW : null,
      cruiseSteadyPowerRawW: mainCruise ? mainCruise.steadyPowerRawW : null,
      cruiseSteadyDEdtW: mainCruise ? mainCruise.steadyDEdtW : null, cruiseSteadyEtaP: mainCruise ? mainCruise.steadyEtaP : null,
      hoverSteadyPowerW: firstHover ? firstHover.steadyPowerW : null,
      cruiseSteady: mainCruise ? mainCruise.steady : null,
      hoverSteady: firstHover ? firstHover.steady : null,
      touchdownVz: this.touchdownVz, touchdown: this.touchdown, touchdownWorst: this.touchdownWorst,
      maxNz: this.maxNz, minNz: this.minNz,
      maxNzAir: this.maxNzAir, minNzAir: this.minNzAir, maxLoadG: this.maxLoadG,
      // maxM / rmsM: TRUE horizontal position error (includes the GNSS/EKF drift); ctrlMaxM / ctrlRmsM: the controller's hold
      // error measured on its navigation estimate (design-dependent part; equals the true error with ideal sensors)
      gustHold: g ? { rmsM: Math.sqrt(g.sumSq / g.n), maxM: g.max, altMaxM: g.altMax, altRmsM: Math.sqrt(g.sumSqAlt / g.n), ctrlMaxM: g.navMax, ctrlRmsM: Math.sqrt(g.navSumSq / g.n) } : null,
      // peaks of the attitude / rate quad-chute metrics per mode (controller._qcMonitor): pitch / bank error and |bank| (deg),
      // |ω| (deg/s) — margins to the quad-chute thresholds in normal flight
      qcPeaks: Object.fromEntries(Object.entries(this.ctrl.qcPeak || {}).map(([m, p]) => [m, { pitchErrDeg: p.pitchErr / DEG, rollErrDeg: p.rollErr / DEG, rollDeg: p.roll / DEG, rateDeg: p.rate / DEG }])),
      // turbulence-aware back transition: vertical-gust intensity measured in FW (m/s) and the α margin at entry (deg)
      backTurb: (() => { const e = this.events.find((x) => x.type === 'back-transition-start'); return e && e.sigmaW != null ? { sigmaW: e.sigmaW, marginDeg: e.turbMarginDeg } : null; })(),
      events: this.events,
    };
  }
}

/** Headless mission run. */
export function runMission(model, opts = {}) {
  const sim = new Simulator(model, opts);
  sim.start();
  const maxTime = opts.maxTime ?? 400;
  const chunk = 0.5;
  while (!sim.finished && !sim.crashed && sim.state.t < maxTime) sim.step(chunk);
  return { sim, log: sim.log, summary: sim.summary() };
}
