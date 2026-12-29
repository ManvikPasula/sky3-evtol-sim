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
//   windNED      nav-filter wind estimate ŵ (horizontal; EKF2 has no vertical-wind state) from MEASURED signals only:
//                in wing-borne flight ŵ = v̂ − V_pitot·û (û = air-velocity direction from the estimated attitude with the
//                zero-sideslip and zero-vertical-wind assumptions), low-passed with τ = windEstTau; held at low airspeed
//                (see SensorModel._windStep). windValid = it has been initialised by airspeed fusion at least once.
//   airVelBody   nav-filter air-relative velocity Rᵀ(v_NED − ŵ)  ('ideal': all three are the true values)
//   pos, vel, q  navigation-filter output: truth + EKF2-class estimator errors ('realistic': Gauss–Markov tilt 0.3°,
//                heading 1.5°, horizontal position 0.7 m, baro height 0.4 m, velocity 0.07 m/s; see SENSOR_PROFILES)
//   servo        servo position feedback; Vbatt = pack voltage. truthGearTouching = TRUE gear contact, for logging only: the
//                controller detects ground contact itself from measured signals (controller.js _landDetect)
//   aoaVane      (optional, cfg.aoaVane) body angle of attack from a flow vane, 0.5° 1σ noise; absent by default
// All of it is delayed by `delaySteps` controller samples (transport delay). Vibration amplitude scales
// with rotor speed squared (rotor imbalance force ∝ Ω²), normalised to Ω_ref = 0.6·Ω_max (≈ hover).
// Profiles: 'realistic' (default), 'ideal' (no noise, no delay) and 'degraded' (2× IMU noise, 2× tilt error, GNSS 2.5 m /
// 1.5 m, heading 4°, pitot scale 5 %; see below). Select with opts.sensors
// ('ideal' | 'realistic' | 'degraded' | { profile?, ...overrides }) or, in Node, the environment variable SKY3_SENSORS.
// Optional constant sensor errors (cfg.gyroBias rad/s, cfg.accelBias m/s², 3-vectors) and an IMU lever arm
// (cfg.imuOffset, body m from the true CG: f_imu = f_cg + ω̇×r + ω×(ω×r)) are used by the model-mismatch cases.
//
// MODEL MISMATCH (opts.plant, see perturbPlantModel): the PLANT (physics) can be given a perturbed copy of the
// vehicle while the CONTROLLER keeps the nominal model it was designed with — the controller's mass, inertia,
// rotor thrust model (RPM → thrust estimate, Ω command inversion), CG/arm lengths and effectiveness are then
// wrong by the stated amount, as on a real aircraft with an unannounced heavier payload, a worn prop, a
// mis-loaded battery or an inertia estimate from CAD. { massFrac, thrustFrac, cgShiftX, inertiaFrac,
// gyroBiasDeg, accelBias, navAttBiasDeg }.
//
// FAULTS (opts.faults, src/sim/faults.js): motor/ESC failure ('fail') or blade-area loss ('degrade', thrustFrac) of one rotor
// at a time or phase, applied to the PLANT copy of the rotor only (the controller is not told); servo / actuator faults
// ('servo-jam', 'servo-slow' rate ×k, 'servo-float' zero-hinge-moment trail of a disconnected control surface) on the PLANT copy
// of the servo, same trigger. summary.faults lists them (servo entries: role, position/command at onset, max |cmd − achieved|).
//
// SUMMARY METRICS added for the design-comparison campaign: touchdownPosErrM (final touchdown vs the intended landing point,
// see mission.js 'land' landAt; landings[] has every landing), quadChutes (count of quad-chute / abort events), minAltAGL
// (lowest true CG height above ground in hover / transitions / FW), missionTimeS, maxAttitudeDeg (largest roll or pitch
// deviation from the mode's nominal attitude, see _attitudeDev) and energyByPhaseWh.
//
// AUTONOMY OPTIONS (all opt-in, default off; docs/AUTONOMY_SIM.md): missionMap (a MissionMap or its JSON: home, terrain,
// obstacles, geofence, environment, GNSS outages; with no missionType it flies the map's mission as type 'custom'),
// sensorSuite (true | profile name | { profile, seed, faults, … }: raw sensors in sim.lastSuite every control tick),
// control: 'external' with externalController(sensors, sim, dt) → { rotorOmegaCmd (rad/s), servoCmd (rad), mode } or
// beginControlTick() / endControlTick(cmd) for out-of-process autopilots (PX4 bridge), thermal (true | overrides of
// THERMAL_DEFAULTS; summary.thermal) and loads (true, after importing src/analysis/flownLoads.js; summary.loads).

import { G0, DEG, qFromEuler, qToEuler, vNorm, qRotate, qRotateInv, m3Inverse, vCross, qMul, qNormalize } from '../core/math.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { createWindModel, turbulenceW20 } from '../core/wind.js';
import { createRng } from '../core/rng.js';
import { createPhysics } from '../physics/model.js';
import { createBattery } from '../physics/battery.js';
import { kvToKt } from '../physics/motor.js';
import { buildRotorTable, rotorAero, VALID_OFF_TABLE, VALID_VRS, VALID_NEG_THRUST, VALID_SOLVER, VALID_FOLDED, VRS_BAND } from '../physics/rotor.js';
import { buildVehicle } from '../vehicle/builder.js';
import { FlightController } from '../control/controller.js';
import { buildMission, MissionSequencer, PLAN_MISSION_TYPES, estimateMissionTime } from './mission.js';
import { normalizeFaults, faultedRotor, rotorRoles, servoRoles, faultedServo, floatServoTarget } from './faults.js';
import { pitotReading } from '../sensors/airdata.js';
import { SensorSuite } from '../sensors/suite.js';
import { ThermalModel } from '../physics/thermal.js';
import { loadMissionMap, mapCheck, newMapStats } from './missionMap.js';

// flown-loads monitor factory, registered by src/analysis/flownLoads.js on import (keeps structures.js out of the UI bundle)
let LOADS_FACTORY = null;
/** Register the factory behind opts.loads (src/analysis/flownLoads.js does this when imported). */
export function registerLoadsMonitor(factory) { LOADS_FACTORY = factory; }

export const DEFAULT_ENV = {
  tempC: 15, elevation: 0,
  wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'auto', gusts: [] },
};

export const SENSOR_PROFILES = {
  ideal: {
    gyroNoiseDensity: 0, accelNoiseDensity: 0, gyroVibration: 0, accelVibration: 0, vibration: 0,
    rpmNoise: 0, airspeedNoise: 0, delaySteps: 0,
    windEstTau: 0,                   // nav-filter wind estimate = true instantaneous wind
    windEstimator: 'truth',          // (truth-only baseline: no pitot, no wind estimator)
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
    // filter's v_NED − ŵ. The wind estimate ŵ is formed as an EKF2-class estimator forms it (SensorModel._windStep):
    // airspeed + synthetic-sideslip fusion in wing-borne flight, smoothed with τ = windEstTau (PX4 EKF2 defaults,
    // EKF2_WIND_NSD = 0.05 m/s²/√Hz vs 1.4 m/s airspeed noise, give τ ≈ 9 s; 5 s is generous), held when the air data
    // cannot observe it. Turbulence is therefore NOT known to the controller except through the pitot (along x) and the
    // accelerometer, and the pitot scale error, the heading error and any real sideslip go into ŵ.
    windEstTau: 5,
    // 'airspeed' = the measured-signal estimator; 'truth-lag' = the former first-order lag of the TRUE wind (privileged
    // information; kept only for A/B comparisons of the audit F24 change)
    windEstimator: 'airspeed',
    windFuseMinFrac: 0.9,            // airspeed fusion only above 0.9 V_s (EKF2_ARSP_THR guidance: ≈ 90 % of the stall speed)
    windFuseAlphaMaxDeg: 15,         // ... and while the inferred flow angle at the probe is inside the pitot's ±15° cone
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
// 'degraded' (campaign profile C): a cheaper / poorly installed sensor suite, otherwise the realistic model.
//  * IMU noise ×2: white-noise densities AND the broadband vibration terms ×2, so the total gyro / accelerometer noise the
//    controller sees is exactly twice the realistic value at every rotor speed;
//  * bias instability ×2: this model has no explicit in-run IMU bias process — the EKF estimates the IMU biases and the
//    residual shows up as the navigation tilt error, which is accelerometer-bias-limited (realistic comment above) — so the
//    tilt error is doubled (0.3° → 0.6° 1σ per axis);
//  * GNSS: horizontal position 2.5 m 1σ per axis (realistic 0.7 m), vertical 1.5 m (realistic 0.4 m baro), same Gauss–Markov
//    correlation times; heading 4° 1σ (realistic 1.5°); pitot calibration scale 5 % 1σ per seed (realistic 2 %).
// Unchanged: velocity error (0.07 m/s), air-data noise, RPM telemetry, transport delay, wind-estimate lag. The wind estimate
// (SensorModel._windStep) is formed from the nav heading and the pitot, so it inherits the larger heading and scale errors
// (≈ 1.2 m/s across and 0.9 m/s along the heading at 17 m/s, 1σ).
{
  const R = SENSOR_PROFILES.realistic;
  SENSOR_PROFILES.degraded = {
    ...R,
    gyroNoiseDensity: 2 * R.gyroNoiseDensity, accelNoiseDensity: 2 * R.accelNoiseDensity,
    gyroVibration: 2 * R.gyroVibration, accelVibration: 2 * R.accelVibration,
    navAttSigmaDeg: 2 * R.navAttSigmaDeg,
    navYawSigmaDeg: 4,
    navPosSigmaH: 2.5, navPosSigmaV: 1.5,
    airspeedScaleSigma: 0.05,
  };
}

/** Resolve a sensor option ('ideal' | 'realistic' | 'degraded' | object | undefined → env SKY3_SENSORS → realistic). */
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

// Pitot-static probe reading: shared with the raw airspeed-sensor model (src/sensors/airdata.js).
export { pitotReading };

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
  reset() { this.queue.length = 0; this.wEst = null; this.windSt = null; this._initNav(); }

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

  /**
   * WIND ESTIMATOR from measured signals (audit F24; the EKF2 wind states with airspeed + synthetic-sideslip fusion, in
   * steady state). Inputs: nav velocity v̂, nav attitude q̂, pitot reading V_m (calibration scale error, flow-angle response
   * and noise included). Measurement model: the air-relative velocity lies in the body x–z plane (zero sideslip: the
   * fin weathervanes the airframe in wing-borne flight; synthetic sideslip fusion) with magnitude V_m, and the wind has no
   * vertical component (EKF2 estimates horizontal wind only), so v̂ − ŵ = V_m (cos α x̂_b + sin α ẑ_b) with its down
   * component equal to v̂_D: A cos α + B sin α = v̂_D / V_m (A, B = down components of x̂_b, ẑ_b) gives the inferred flow
   * angle α (smaller-|α| root), and the horizontal wind sample is ŵ_m = (v̂ − V_m û)_N,E.
   * Fusion only when the measurement model can hold: V_m ≥ windFuseMinFrac·V_s (EKF2_ARSP_THR ≈ 0.9 V_s; below it the
   * airframe does not weathervane and the dynamic pressure is small) and |α| ≤ windFuseAlphaMaxDeg (pitot insensitivity
   * cone; a tailsitter in hover or a deep transition attitude is excluded). The first fused sample initialises ŵ (EKF2
   * resetWindUsingAirspeed); afterwards ŵ += a (ŵ_m − ŵ) with a = max(1/n, 1 − e^(−dt/τ)) — an expanding average (the
   * Kalman gain of a large initial covariance) that settles to the first-order lag τ = windEstTau.
   * NOT fused (hover, slow transition, reverse flow): ŵ is HELD (EKF2 without aiding keeps the wind states; there is no
   * multirotor drag fusion here, EKF2_DRAG_CTRL off by default) — 0 and windValid = false until the first fusion, else the
   * last estimate (e.g. from the cruise before a back transition and landing). Errors that reach ŵ, as on the real
   * aircraft: pitot scale (2 % ⇒ ≈ 0.35 m/s along the heading at cruise), heading error (1.5° ⇒ ≈ 0.45 m/s across),
   * real sideslip (a nose held along the track in a crosswind reads as zero crosswind), vertical gusts (as α errors) and
   * the instantaneous along-probe turbulence through the lag.
   */
  _windStep(vel, q, Vm) {
    const c = this.cfg;
    const st = this.windSt || (this.windSt = { valid: false, n: 0, fusing: false, resets: 0, resetDelta: [0, 0, 0] });
    st.fusing = false;
    const vs = this.model.derived && this.model.derived.vStall;
    const vThr = c.windFuseMinAirspeed ?? (vs > 0 ? (c.windFuseMinFrac ?? 0.9) * vs : Infinity);
    if (Vm >= vThr && Vm > 1) {
      const xb = qRotate(q, [1, 0, 0]), zb = qRotate(q, [0, 0, 1]);
      const A = xb[2], B = zb[2], rr = Math.hypot(A, B), r = vel[2] / Vm;
      if (rr > 1e-6 && Math.abs(r) <= rr) {
        const phi0 = Math.atan2(B, A), dA = Math.acos(r / rr);
        const wrap = (x) => Math.atan2(Math.sin(x), Math.cos(x));
        const a1 = wrap(phi0 + dA), a2 = wrap(phi0 - dA);
        const alpha = Math.abs(a1) <= Math.abs(a2) ? a1 : a2;
        if (Math.abs(alpha) <= (c.windFuseAlphaMaxDeg ?? 15) * DEG) {
          const ca = Math.cos(alpha), sa = Math.sin(alpha);
          const wN = vel[0] - Vm * (ca * xb[0] + sa * zb[0]), wE = vel[1] - Vm * (ca * xb[1] + sa * zb[1]);
          if (!st.valid) {
            // RESET (EKF2 resetWindUsingAirspeed): the estimate jumps to the first sample. Published as a reset counter and
            // the delta of ŵ (PX4 estimator reset convention, D-G7), so that the controller can shift its ŵ-dependent states
            // instead of seeing the re-estimate as a step of the air velocity
            st.resetDelta = [wN - this.wEst[0], wE - this.wEst[1], 0 - this.wEst[2]];
            st.resets++;
            this.wEst[0] = wN; this.wEst[1] = wE; st.valid = true; st.n = 1;
          }
          else {
            st.n++;
            const a = Math.max(1 / st.n, c.windEstTau > 0 ? 1 - Math.exp(-1 / (this.hz * c.windEstTau)) : 1);
            this.wEst[0] += a * (wN - this.wEst[0]); this.wEst[1] += a * (wE - this.wEst[1]);
          }
          this.wEst[2] = 0;
          st.fusing = true;
        }
      }
    }
    return st;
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
    // Fixed draw order (audit G6): every standard normal of the tick is drawn every tick in the same order — gyro ×3, accel ×3,
    // RPM ×nR, airspeed, AoA vane — and used only where it applies (a spinning rotor, a vane reading, a non-zero noise level).
    // Draws conditioned on the state (stopped rotors, the vane's airspeed gate) shifted the stream, so a rotor stopping in
    // cruise changed every later noise sample of the run and two runs differing in one decision lost common random numbers.
    const nd = this._nd || (this._nd = new Float64Array(8 + nR));
    for (let k = 0; k < nd.length; k++) nd[k] = rng.normal();
    const omega = sg > 0 ? [s.omega[0] + sg * nd[0], s.omega[1] + sg * nd[1], s.omega[2] + sg * nd[2]] : [...s.omega];
    let sf = ev.specificForce;
    const ro = c.imuOffset;
    if (ro && ev.omegaDot) {
      // IMU not at the (true) CG: f_imu = f_cg + ω̇ × r + ω × (ω × r)
      const a1 = vCross(ev.omegaDot, ro), a2 = vCross(s.omega, vCross(s.omega, ro));
      sf = [sf[0] + a1[0] + a2[0], sf[1] + a1[1] + a2[1], sf[2] + a1[2] + a2[2]];
    }
    const specificForce = sa > 0 ? [sf[0] + sa * nd[3], sf[1] + sa * nd[4], sf[2] + sa * nd[5]] : [...sf];
    const gb = c.gyroBias, ab = c.accelBias;
    if (gb) for (let k = 0; k < 3; k++) omega[k] += gb[k];
    if (ab) for (let k = 0; k < 3; k++) specificForce[k] += ab[k];
    const rotorW = new Float64Array(nR);
    for (let i = 0; i < nR; i++) rotorW[i] = s.rotorW[i] > 0 ? Math.max(0, s.rotorW[i] * (1 + (c.rpmNoise > 0 ? c.rpmNoise * nd[6 + i] : 0))) : 0;
    const V = ev.airspeed;
    const nz = c.airspeedNoise > 0 ? c.airspeedNoise * nd[6 + nR] : 0;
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
    let windValid = true, windFusing = false, windResetCounter = 0, windResetDelta = null;
    if (c.windEstTau > 0 || c.pitot) {
      // pitot: true airspeed (incl. turbulence) × flow-angle response × calibration scale + noise, no reverse-flow reading
      Vm = c.pitot ? Math.max(0, ks * pitotReading(ev.airVelBody, V) + nz) : Math.max(0, ks * V + nz);
      if (!this.wEst) this.wEst = [0, 0, 0];
      if (c.windEstimator === 'truth-lag') {
        // LEGACY (privileged): first-order lag of the TRUE wind (starts unknown = 0 on the ground)
        const wt = envNow.windNED || [0, 0, 0];
        const a = c.windEstTau > 0 ? Math.min(1, 1 / (this.hz * c.windEstTau)) : 1;
        for (let k = 0; k < 3; k++) this.wEst[k] += a * (wt[k] - this.wEst[k]);
      } else {
        const w = this._windStep(vel, q, Vm);
        windValid = w.valid; windFusing = w.fusing;
        windResetCounter = w.resets; windResetDelta = w.resetDelta;
      }
      windNED = [...this.wEst];
      const rel = [vel[0] - windNED[0], vel[1] - windNED[1], vel[2] - windNED[2]];
      // body frame: R(q̂)ᵀ rel
      const qc = [q[0], -q[1], -q[2], -q[3]];
      airVelBody = qRotate(qc, rel);
    } else {
      Vm = Math.max(0, ks * V + nz);
      const k = V > 1e-3 ? Vm / V : 0;
      airVelBody = V > 1e-3 ? [ev.airVelBody[0] * k, ev.airVelBody[1] * k, ev.airVelBody[2] * k] : [Vm, 0, 0];
      const aW = qRotate(s.q, airVelBody);
      windNED = [s.vel[0] - aW[0], s.vel[1] - aW[1], s.vel[2] - aW[2]];
    }
    const pkt = {
      t: s.t, pos: [...pos], vel: [...vel], q: [...q], omega, specificForce,
      airVelBody, airspeed: Vm, rotorW, servo: Float64Array.from(s.servo), rho: envNow.rho, windNED, windValid, windFusing,
      // wind-estimate resets (D-G7): counter of resets so far and the ŵ jump (NED) of the latest one
      windResetCounter, windResetDelta: windResetDelta ? [...windResetDelta] : null,
      Vbatt: ev.Vbatt,
      // TRUE gear contact: logging / diagnostics only (the controller's land detector does not read it)
      truthGearTouching: !!(ev.gear && ev.gear.touching),
    };
    // optional AoA vane (cfg.aoaVane, off in both profiles): body AoA of the true local air velocity at the CG (incl.
    // turbulence) + white noise aoaVaneNoiseDeg; no reading below 5 m/s (vane not aligned) or in reverse flow.
    // Not modelled: pitch-rate-induced flow at the vane station and wing upwash (calibrated out on a real installation).
    if (c.aoaVane) {
      const ab = ev.airVelBody;
      pkt.aoaVane = V > 5 && ab[0] > 0 ? Math.atan2(ab[2], ab[0]) + (c.aoaVaneNoiseDeg ?? 0.5) * DEG * nd[7 + nR] : null;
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

const Q_TS_INV = (() => { const q = qFromEuler(0, 90 * DEG, 0); return [q[0], -q[1], -q[2], -q[3]]; })(); // tailsitter MC frame = body ⊗ qy(90°)⁻¹
const QC_EVENTS = new Set(['front-transition-abort', 'fw-abort', 'back-transition-abort']);
const PHASE_OF_MODE = { ground: 'ground', spinup: 'takeoff', takeoff: 'takeoff', hover: 'hover', front: 'front', fw: 'cruise', back: 'back', land: 'land', landed: 'landed' };
const STEADY_WIN = 2.0; // s, limit-cycle analysis window at the end of hover / cruise phases
/** Minimum of arr[i0..] by a loop (Math.min(...arr) overflows the call stack beyond ~1e5 elements: a 45-min cruise). */
function minFrom(arr, i0 = 0) {
  let m = Infinity;
  for (let i = i0; i < arr.length; i++) if (arr[i] < m) m = arr[i];
  return m;
}

// ------------------------------------------------------------------------------------------ result status (audit F29)
// RUN DIAGNOSTICS AND RESULT STATUS. Besides the mission metrics every summary carries diagnostics measured at PHYSICS-STEP
// resolution (not only at the control rate or the 50 Hz log rate) and a machine-readable status derived from them:
//   integrity      finiteness of EVERY state component at the start and end of every physics step (t, pos, vel, q, ω, rotor
//                  speeds, servo positions / rates / loads, charge, energy accumulators, pack temperature, the battery
//                  extrema record) and of the forces, moments, rotor loads and bus V / I / P of every control-rate evaluation,
//                  plus invariants (|q| = 1, Ω ≥ 0, servos inside their travel, no charge stored above full, a physical pack
//                  temperature). The first violation stops the run at the LAST FINITE state with crashReason 'numerical
//                  failure: <component> …' and status 'numerical-failure' — a NaN never ends as a plausible 'ground impact'
//                  or as a NaN energy inside a 'pass'.
//   extrema        load factor (body-z nz and |f|/g of the step-mean specific force Δv/Δt − g of every physics step; airborne =
//                  no gear contact at both bracketing control ticks and not on the ground), body rates and rotor speeds per
//                  physics step; pack current at RK4-stage resolution (state.battStats); motor currents at the control rate
//   limitExposure  battery: longest CONTIGUOUS time (physics steps) with the cell current above the continuous rating or held at
//                  the enforced current limit (the demand exceeded the rating), time with the loaded voltage held at the
//                  absolute cell floor (voltage limiting) or below it, longest contiguous time below the operating cutoff, pack
//                  temperature range, BMS brownouts; tilt servos: time over the stall torque (back-driven) and saturated, and
//                  time beyond the tilt-range prop-strike angle (propStrike; builder tiltClearanceSweep, 10 mm disc margin)
//   rotorValidity  rotor-model validity exposure (rotorAero validity flags, audit F10) in weight-seconds E = ∫ Σ_flagged |T_i| /
//                  (m g) dt per flag, sampled at the control rate; the rotor evaluation is re-derived from the plant's own rotor
//                  inputs and checked against the plant thrust (mismatches > 0 ⇒ verified = false)
//   servoLoads     tilt-servo hinge moments, torque fraction, saturation / overload time, energy (state.servoStats, audit F22)
//   solver         bus power-balance residual / iterations (battStats) and the BEMT table diagnostics of the plant rotors
//   resultStatus   resultStatus(resultChecks(summary)): the simulator-level status ('ok' where evaluateRun would say 'pass':
//                  the mission criteria are scripts/validate.js evaluateRun's, which uses the same checks and limits)
/**
 * Run status values in order of precedence (a run gets the first that applies; `reasons` lists every failed check):
 *   numerical-failure            non-finite / invariant-breaking state, force or bus value (integrity)
 *   solver-nonconvergence        an algebraic solve inside the plant missed its tolerance (bus power balance; BEMT table
 *                                nodes flagged by the rotor solver used by a loaded rotor)
 *   invalid-model-domain         material time outside the rotor model's validity domain
 *   mission-fail                 crash / not finished, or a mission criterion of evaluateRun
 *   operational-limit-violation  flown, but an electrical / thermal / actuator limit was violated
 *   pass                         none of the above
 * The first three mean the simulated result is not a valid prediction (neither its pass nor its fail can be used);
 * mission-fail is a credible failure; operational-limit-violation a credible completion that broke a hardware limit.
 */
export const RESULT_STATUSES = Object.freeze(['numerical-failure', 'solver-nonconvergence', 'invalid-model-domain', 'mission-fail', 'operational-limit-violation', 'pass']);
export const CHECK_CATEGORY_STATUS = Object.freeze({ numerical: 'numerical-failure', solver: 'solver-nonconvergence', 'model-domain': 'invalid-model-domain', mission: 'mission-fail', 'operational-limit': 'operational-limit-violation' });
/**
 * Thresholds of the simulator-level checks (defined before any result was inspected; scripts/validate.js LIMITS includes them
 * and documents the rationale). Times in s, weight-seconds in s.
 */
export const RESULT_LIMITS = Object.freeze({
  // numerical (any occurrence): quaternion norm, servo travel, charge stored above full (fraction of C_nom), pack temperature
  quatNormTol: 1e-6, servoRangeTolRad: 1e-9, chargeAboveFullFrac: 1e-6, packTempPhysMinC: -100, packTempPhysMaxC: 300,
  // solver: bus power-balance residual / load (trim uses the same 1e-6; flown ≈ 1e-12); rotor-solver flags on loaded rotors
  busResidualRel: 1e-6, rotorSolverWs: 0,
  // model domain: weight-seconds per validity flag; tip-Mach validity bound (incompressible polars)
  rotorOffTableWs: 1.0, rotorVrsWs: 1.0, rotorNegThrustWs: 1.0, rotorTipMachWs: 1.0, tipMachMax: 0.70,
  // operational limits
  battOverCurrentS: 10, battVoltageFloorS: 0, battCutoffS: 1.0, packTempMaxC: 60, packTempMinC: -40, battBrownouts: 0,
  servoOverloadS: 0.1,
  // tilt-range prop strike: any time a tilt servo is beyond the angle at which its rotor disc comes within the clearance margin
  // (10 mm, builder TILT_STRIKE_MARGIN) of the airframe (model.derived.propClearance.tilt, swept over the servo travel)
  propStrikeS: 0,
});
/** Numerics of a Simulator built without dt / ctrlHz / logHz options (for the provenance of studies that use the defaults). */
export const SIM_DEFAULTS = Object.freeze({ integrator: 'RK4', dt: 0.002, ctrlHz: 250, logHz: 50 });
const LOADED_ROTOR_FRAC = 0.02;   // a rotor carrying ≥ 2 % of the weight counts for rotorValidity.timeAnyS
/**
 * TIME-AVERAGED VRS GATE (D-G1b). A vortex ring is an ACCUMULATION of wake vorticity near the disc: the tip vortices are not
 * convected away fast enough, the wake builds up over many revolutions and periodically breaks away (Johnson,
 * NASA/TP-2005-213477, 2005). Towing-tank flow visualisations with long thrust records (Stack, Caradonna & Savaş, "Flow
 * visualizations and extended thrust time histories of rotor vortex wakes in descent", JAHS 50(3), 2005, doi:10.4050/1.3092864)
 * show the merged ring staying just above the rotor for 20–50 revolutions before it detaches, with thrust fluctuations of the
 * same period; Ahlin & Brown (Univ. of Strathclyde) describe the ring vorticity building up over a number of revolutions
 * before ejection. The wake build-up time scale is therefore taken as VRS_WAKE_REVS = 20 rotor revolutions (the lower end
 * of the observed range; ≈ 0.2–0.25 s for these rotors at hover rpm) and 50 revolutions (VRS_WAKE_REVS_LONG) is reported as a
 * sensitivity. The gate uses the descent ratio x̄ = ΣV_c / Σv_h and the edgewise ratio ΣV_ip / Σv_h over the last 20
 * revolutions of each rotor (v_h = λh ΩR, the momentum induced velocity at the current thrust; ratio of window sums so that
 * samples of a lightly loaded rotor with a tiny v_h do not dominate; at most VRS_AVG_MAX_S), inside the same band as the
 * instantaneous flag (VRS_BAND, μ̄/λ̄h < 1.5): a turbulent vertical gust crossing the band edge for a few control ticks is not a
 * vortex ring, a sustained steep descent is. The instantaneous flags stay a diagnostic (rotorValidity.weightSeconds.vrs).
 * Johnson-type core boundary (diagnostic only): descent ratio inside VRS_CORE = (−1.5, −0.45), the TP-2005 UH-60A
 * stability boundary (≈ −0.45 … −1.49 v_h) as reproduced in secondary sources (the primary report could not be re-read in
 * this environment), reported with the minimum descent ratio, not gated.
 */
export const VRS_WAKE_REVS = 20, VRS_WAKE_REVS_LONG = 50, VRS_AVG_MAX_S = 2.0;
export const VRS_CORE = Object.freeze([-1.5, -0.45]);
const VALIDITY_FLAGS = [['offTable', VALID_OFF_TABLE], ['vrs', VALID_VRS], ['negThrust', VALID_NEG_THRUST], ['solver', VALID_SOLVER], ['folded', VALID_FOLDED]];
const STATE_SCALARS = ['usedAh', 'usedJ', 'battTempC', 'usedChemJ', 'ohmicJ', 'regenEscJ', 'regenAcceptedJ', 'regenDissipatedJ', 'shedJ'];
// aeroState (F15) included: a NaN in its first component would otherwise read as "not initialised" in the plant and be silently
// re-initialised at the static equilibrium on the next step (review of the audit fixes)
const STATE_ARRAYS = ['pos', 'vel', 'q', 'omega', 'rotorW', 'servo', 'servoRate', 'servoLoad', 'servoAcc', 'servoHinge', 'aeroState'];
const BATTSTAT_KEYS = ['peakDischargeA', 'peakChargeA', 'maxResidualW', 'maxResidualRel', 'minShedK', 'timeAboveContS', 'timeCurrentLimitS', 'timeVoltageLimitS', 'timeBelowCutoffS'];
const fmtV = (v) => (typeof v === 'number' ? (Number.isFinite(v) ? +v.toPrecision(6) : String(v)) : v);
// ok when v ≤ lim; a missing metric (null / undefined: not recorded) passes; a non-finite one fails
const le = (v, lim) => (v == null ? true : Number.isFinite(v) && v <= lim);

/**
 * Simulator-level checks of a run summary: [{ name, ok, value, limit, category }] with category 'mission' (crash / not
 * finished; only when opts.mission), 'numerical', 'solver', 'model-domain' or 'operational-limit'. Checks whose data the
 * summary does not carry (an older summary, no battery, no tilt servo) are omitted.
 */
export function resultChecks(s, L = RESULT_LIMITS, opts = {}) {
  const out = [];
  const add = (category, name, ok, value, limit = null) => out.push({ name, ok: !!ok, value: fmtV(value), limit, category });
  if (opts.mission !== false) add('mission', 'finished', s.finished && !s.crashed, s.crashed ? `crash: ${s.crashReason}` : s.finished ? 'yes' : 'not finished');
  const ig = s.integrity;
  if (ig) add('numerical', 'integrity', ig.ok, ig.ok ? `${ig.checkedSteps} steps ok` : ig.firstFailure && ig.firstFailure.text);
  const b = s.battery;
  if (b && b.maxPowerBalanceResidualRel != null) add('solver', 'bus-solver', le(b.maxPowerBalanceResidualRel, L.busResidualRel), b.maxPowerBalanceResidualRel, L.busResidualRel);
  const rv = s.rotorValidity;
  if (rv && rv.weightSeconds) {
    const w = rv.weightSeconds;
    add('solver', 'rotor-solver', le(w.solver, L.rotorSolverWs), w.solver, L.rotorSolverWs);
    // the stopped-blade part (rotorValidity.offTableStoppedBladeWs: parked / stopped rotors on their designated stopped-blade strip
    // model, a drag force, not an extrapolated table lookup of a lifting rotor) is reported but not gated: gating it made the
    // verdict scale with the number of parked lift rotors × cruise time (review of the audit fixes)
    const offGate = w.offTable == null || !Number.isFinite(w.offTable) ? w.offTable : Math.max(0, w.offTable - (Number.isFinite(rv.offTableStoppedBladeWs) ? rv.offTableStoppedBladeWs : 0));
    add('model-domain', 'rotor-off-table', le(offGate, L.rotorOffTableWs), offGate, L.rotorOffTableWs);
    // VRS gated on the time-averaged descent ratio (D-G1b, VRS_WAKE_REVS); the instantaneous exposure w.vrs is a diagnostic
    // (older summaries without rotorValidity.vrsAveraged fall back to it)
    const vrsG = rv.vrsAveraged && rv.vrsAveraged.weightSeconds != null ? rv.vrsAveraged.weightSeconds : w.vrs;
    add('model-domain', 'rotor-vrs', le(vrsG, L.rotorVrsWs), vrsG, L.rotorVrsWs);
    add('model-domain', 'rotor-neg-thrust', le(w.negThrust, L.rotorNegThrustWs), w.negThrust, L.rotorNegThrustWs);
    add('model-domain', 'rotor-tip-mach', le(w.tipMach, L.rotorTipMachWs), w.tipMach, L.rotorTipMachWs);
  }
  const x = s.limitExposure;
  const e = x && x.battery;
  if (e) {
    add('operational-limit', 'batt-overcurrent', le(e.overCurrentEpisodeMaxS, L.battOverCurrentS), e.overCurrentEpisodeMaxS, L.battOverCurrentS);
    // at the absolute floor = the voltage-floor limiter held the bus there (or a stage was below it)
    const below = e.minLoadedCellV != null && e.minCellV != null && e.minLoadedCellV < e.minCellV - 1e-6;
    add('operational-limit', 'batt-voltage-floor', le(e.voltageFloorS, L.battVoltageFloorS) && !below, below ? `${fmtV(e.minLoadedCellV)} V/cell` : e.voltageFloorS, L.battVoltageFloorS);
    add('operational-limit', 'batt-cutoff', le(e.cutoffEpisodeMaxS, L.battCutoffS), e.cutoffEpisodeMaxS, L.battCutoffS);
    add('operational-limit', 'batt-temperature', le(e.packTempMaxC, L.packTempMaxC) && (e.packTempMinC == null || (Number.isFinite(e.packTempMinC) && e.packTempMinC >= L.packTempMinC)),
      e.packTempMaxC == null ? null : `${fmtV(e.packTempMinC)}..${fmtV(e.packTempMaxC)} °C`, [L.packTempMinC, L.packTempMaxC]);
    add('operational-limit', 'batt-brownout', le(e.brownouts, L.battBrownouts), e.brownouts, L.battBrownouts);
  }
  if (x && x.servo && x.servo.n > 0) add('operational-limit', 'servo-overload', le(x.servo.overloadMaxS, L.servoOverloadS), x.servo.overloadMaxS, L.servoOverloadS);
  if (x && x.propStrike && x.propStrike.servos.length) add('operational-limit', 'prop-strike', le(x.propStrike.timeBeyondStrikeS, L.propStrikeS ?? 0), x.propStrike.timeBeyondStrikeS, L.propStrikeS ?? 0);
  return out;
}

/**
 * Status from a check list ({ category } per check, see resultChecks; a check without a category counts as 'mission'):
 * { status, reasons: [{ status, category, name, value, limit }] } — the first RESULT_STATUSES entry any failed check maps to.
 */
export function resultStatus(checks) {
  const reasons = checks.filter((c) => !c.ok).map((c) => ({ status: CHECK_CATEGORY_STATUS[c.category] || 'mission-fail', category: c.category || 'mission', name: c.name, value: c.value ?? null, limit: c.limit ?? null }));
  const status = RESULT_STATUSES.find((st) => reasons.some((r) => r.status === st)) || 'pass';
  return { status, reasons };
}

/**
 * SCORING RULE (lead decision D-G1) of one run verdict — { status, missionPass, reasons } as returned by scripts/validate.js
 * evaluateRun / runCase (or a summary's resultStatus with missionPass) — for the campaign and the trade study:
 *   pass              status 'pass' (mission criteria AND every gate)
 *   missionPass       the mission criteria alone (crash / landing / transition / gust / load-factor checks)
 *   limitViolation    an operational limit was broken (battery current / voltage / charge / temperature / brownout, servo
 *                     overload, tilt prop strike) or the structural load factor (validate 'load' check): NOT a pass, whatever
 *                     else holds
 *   modelDomain       a rotor-model-domain gate failed (off-table, VRS time-averaged, windmill branch, tip Mach)
 *   invalid           numerical failure or solver non-convergence: no prediction (neither pass nor fail is usable)
 *   domainOnly        model domain is the only reason the run is not a pass (mission criteria pass, no limit violation)
 *   passIgnoringDomain   the verdict with the model-domain gates ignored (= mission criteria and limits): DOMAIN-only runs
 *                     are scored on the mission criteria this way, the strict verdict counts them as fail
 *   outcome           'pass' | 'fail' | 'domain' (passes only if the model-domain flags are ignored) | 'invalid'
 */
export function scoreRun(v) {
  if (!v) return null;
  const reasons = v.reasons || v.failures || [];
  const cat = (r) => r.category || (r.status && Object.keys(CHECK_CATEGORY_STATUS).find((k) => CHECK_CATEGORY_STATUS[k] === r.status)) || 'mission';
  const cats = new Set(reasons.map(cat));
  const status = v.status ?? (v.pass === true ? 'pass' : v.pass === false ? 'mission-fail' : null);
  const missionPass = v.missionPass ?? (status === 'pass');
  const loadFail = reasons.some((r) => cat(r) === 'mission' && r.name === 'load');
  const limitViolation = cats.has('operational-limit') || loadFail;
  const invalid = status === 'numerical-failure' || status === 'solver-nonconvergence' || cats.has('numerical') || cats.has('solver');
  const modelDomain = cats.has('model-domain') || status === 'invalid-model-domain';
  const passIgnoringDomain = !invalid && !!missionPass && !limitViolation;
  const pass = status === 'pass';
  const domainOnly = modelDomain && passIgnoringDomain;
  return { status, pass, missionPass: !!missionPass, limitViolation, modelDomain, invalid, domainOnly, passIgnoringDomain,
    outcome: invalid ? 'invalid' : pass ? 'pass' : domainOnly ? 'domain' : 'fail' };
}

/**
 * Verdict over a set of run verdicts that must hold with the DOMAIN-only runs counted BOTH ways (D-G1): decide(passFlags)
 * maps the per-run pass booleans (same order as `runs`) to a verdict value (e.g. a pass count ≥ k, a comparison label); it
 * is evaluated with every domain-only run as a pass and as a fail. Equal → { verdict, established: true }; different →
 * { verdict: 'not established (model domain)', established: false, optimistic, strict }. Invalid runs (numerical / solver)
 * count as fail in both and are reported. Also returns the status counts and the counts of limit / domain / invalid runs.
 */
export function domainRobustVerdict(runs, decide) {
  const sc = runs.map(scoreRun);
  const optimistic = decide(sc.map((x) => !!x && (x.pass || x.domainOnly)));
  const strict = decide(sc.map((x) => !!x && x.pass));
  const same = JSON.stringify(optimistic) === JSON.stringify(strict);
  return {
    verdict: same ? strict : 'not established (model domain)', established: same, optimistic, strict,
    counts: statusCounts(runs), domainOnly: sc.filter((x) => x && x.domainOnly).length,
    limitViolations: sc.filter((x) => x && x.limitViolation).length, invalid: sc.filter((x) => x && x.invalid).length,
  };
}

/** Counts per result status (RESULT_STATUSES order, plus 'unknown'), and missionPass / domainOnly / limitViolation counts. */
export function statusCounts(runs) {
  const out = Object.fromEntries(RESULT_STATUSES.map((k) => [k, 0]));
  out.unknown = 0; out.missionPass = 0; out.domainOnly = 0; out.limitViolation = 0; out.n = 0;
  for (const r of runs) {
    const x = scoreRun(r);
    out.n++;
    if (!x || !x.status || !(x.status in out)) { out.unknown++; continue; }
    out[x.status]++;
    if (x.missionPass) out.missionPass++;
    if (x.domainOnly) out.domainOnly++;
    if (x.limitViolation) out.limitViolation++;
  }
  return out;
}

export class Simulator {
  constructor(model, opts = {}) {
    this.model = model;
    this.opts = { dt: 0.002, logHz: 50, seed: 1, missionType: 'transition-test', missionOpts: {}, ...opts };
    // physics step dt (s, default 2 ms) and controller decimation ctrlEvery (controller runs every ctrlEvery physics
    // steps). Without an explicit ctrlEvery it follows from the controller rate ctrlHz (default 250 Hz), so changing only
    // dt keeps the controller at 250 Hz (a convergence study changes the plant integration, not the control law; F04).
    if (!(this.opts.dt > 0)) throw new Error(`Simulator: dt must be > 0 (got ${this.opts.dt})`);
    if (this.opts.ctrlEvery == null) {
      const hz = this.opts.ctrlHz ?? 250, n = Math.max(1, Math.round(1 / (this.opts.dt * hz)));
      if (this.opts.ctrlHz != null && Math.abs(n * this.opts.dt * hz - 1) > 1e-6) throw new Error(`Simulator: ctrlHz ${hz} is not an integer decimation of dt ${this.opts.dt}`);
      this.opts.ctrlEvery = n;
    } else this.opts.ctrlEvery = Math.max(1, Math.round(this.opts.ctrlEvery));
    // mission map (src/sim/missionMap.js): home, terrain, obstacles, geofence, environment and — unless a mission type is
    // given — the mission itself ('custom' items from the map)
    this.map = opts.missionMap ? loadMissionMap(opts.missionMap) : null;
    const mapEnv = this.map ? this.map.simEnv() : {};
    if (this.map && opts.missionType == null) { this.opts.missionType = 'custom'; this.opts.missionOpts = { ...(opts.missionOpts || {}), items: this.map.toSimMission() }; }
    this.env0 = { ...DEFAULT_ENV, ...mapEnv, ...(opts.env || {}), wind: { ...DEFAULT_ENV.wind, ...(mapEnv.wind || {}), ...((opts.env || {}).wind || {}) } };
    // model mismatch: the plant flies a perturbed copy, the controller keeps the nominal model (and its own
    // physics instance for the surface-effectiveness finite differences)
    this.plantPerturbation = opts.plant || null;
    const pert = this.plantPerturbation;
    let { plant, info } = pert ? perturbPlantModel(model, pert) : { plant: model, info: null };
    // faults (src/sim/faults.js): the plant gets its own rotor records (a fault replaces plant.rotors[i]; the controller's
    // model is never touched). Before a fault fires the copy is identical to the nominal records.
    this.faultSpecs = normalizeFaults(opts.faults, model);
    if (this.faultSpecs.length) plant = { ...plant, rotors: plant.rotors.map((r) => ({ ...r })), servos: plant.servos.map((x) => ({ ...x })) };
    this._plantRotors0 = plant.rotors.slice();
    this._plantServos0 = plant.servos.slice();
    this.rotorRoles = rotorRoles(model);
    this.servoRoles = servoRoles(model);
    this.plantModel = plant;
    this.plantInfo = info;
    this.sensorCfg = this._sensorCfgWithErrors(resolveSensorConfig(opts.sensors));
    this.physics = createPhysics(plant);
    this.ctrlPhysics = plant === model ? this.physics : createPhysics(model);
    this.ctrlHz = 1 / (this.opts.dt * this.opts.ctrlEvery);
    this.ctrl = new FlightController(model, this.ctrlPhysics, { rateHz: this.ctrlHz });
    this._ctrlFresh = true;   // reset() rebuilds the controller unless it was just constructed (F29 reset reproducibility)
    // external control (see EXTERNAL CONTROL below) and the raw sensor suite (src/sensors/suite.js): both opt-in
    if (opts.control != null && opts.control !== 'internal' && opts.control !== 'external') throw new Error(`Simulator: control must be 'internal' or 'external' (got ${opts.control})`);
    this.external = opts.control === 'external';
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
    // 'custom': missionOpts.items is the item list itself (mission.js item types), e.g. from a mission map
    const items = type === 'manual' ? [] : type === 'custom' ? (missionOpts.items || []).map((it) => ({ ...it })) : buildMission(type, missionOpts);
    this.mission = new MissionSequencer(items);
    this.missionStarted = false;
  }

  _buildEnv() {
    const e = this.env0;
    this.atmo = atmosphereFromSurfaceTemp(e.tempC, e.elevation, 0);
    this.wind = createWindModel({ ...e.wind, seed: e.wind.seed ?? this.opts.seed });
    this.battery = this.model.battery ? createBattery(this.model.battery, e.tempC) : null;
  }

  /**
   * Reset to the start of the mission. opts (also accepted by the constructor; given here they replace the constructor's):
   *   initialSoc  electrochemical state of charge at the start, 0…1 (default 1 = full): the plant's conserved charge drawn
   *               starts at usedAh = (1 − initialSoc)·C_nom (C_nom = P·cellAh rated at 25 °C; battery.js CHARGE STATE)
   *   packTempC   pack temperature at the start, °C (default null = the ambient temperature: a pack soaked at the field
   *               temperature); e.g. a pack cold-soaked at −10 °C on a +15 °C day
   */
  reset(opts = {}) {
    for (const k of ['initialSoc', 'packTempC']) if (opts[k] !== undefined) this.opts[k] = opts[k];
    const soc0 = this.opts.initialSoc ?? 1;
    if (!(soc0 >= 0 && soc0 <= 1)) throw new Error(`Simulator: initialSoc must be within 0…1 (got ${soc0})`);
    if (this.opts.packTempC != null && !Number.isFinite(this.opts.packTempC)) throw new Error(`Simulator: packTempC must be finite (got ${this.opts.packTempC})`);
    // faults: restore the nominal plant rotor records and re-arm
    for (let i = 0; i < this._plantRotors0.length; i++) this.plantModel.rotors[i] = this._plantRotors0[i];
    for (let j = 0; j < this._plantServos0.length; j++) this.plantModel.servos[j] = this._plantServos0[j];
    this.faults = this.faultSpecs.map((f) => ({
      ...f, fired: false, tFail: null, phaseAtFail: null, modeAtFail: null, altAtFail: null, airspeedAtFail: null,
      ...(f.servo != null ? { posAtFail: null, cmdAtFail: null, maxCmdErr: 0, floatTarget: null, jamPos: null } : {}),
    }));
    this._failedRotors = [];
    this._servoFaults = [];   // fired servo faults (commanded-vs-achieved tracking; 'servo-float' command override)
    this._buildEnv();
    const tail = this.model.vtolType === 'tailsitter';
    const heading = this.opts.missionOpts.heading ?? 0;
    const q = qFromEuler(0, tail ? 90 * DEG : 0, heading);
    const z = this.physics.restingZ(q);
    this.state = this.physics.initialState({ pos: [0, 0, z + 0.002], q, battTempC: this.opts.packTempC != null ? this.opts.packTempC : NaN });
    // initial charge state (opts.initialSoc): conserved charge drawn before the run
    this._usedAh0 = this.battery && this.battery.nominalAh > 0 ? (1 - soc0) * this.battery.nominalAh : 0;
    this.state.usedAh = this._usedAh0;
    // F29 reset reproducibility: FlightController.reset() alone leaves integrators, TECS / L1 and estimator filters set, so a
    // reused simulator diverged from a fresh one; a new controller instance (plus the simulator's own filter _vf and run
    // monitor) makes reset() equivalent to construction
    if (!this._ctrlFresh) this.ctrl = new FlightController(this.model, this.ctrlPhysics, { rateHz: this.ctrlHz });
    this._ctrlFresh = false;
    this.ctrl.reset(this.state);
    this._vf = null;
    this._mon = this._newMonitor();
    this.sensors = new SensorModel(this.model, this.sensorCfg, this.ctrlHz, this.opts.seed);
    this.cmd = this.ctrl.lastCmd;
    this.suite = null;
    this.lastSuite = null;
    if (this.opts.sensorSuite) {
      const so = this.opts.sensorSuite === true ? {} : typeof this.opts.sensorSuite === 'string' ? { profile: this.opts.sensorSuite } : this.opts.sensorSuite;
      const mo = this.map ? { home: this.map.geo.home, terrain: this.map.groundZ, gnssOutages: this.map.gnssOutages } : {};
      this.suite = new SensorSuite(this.model, { seed: this.opts.seed, ...mo, ...so });
    }
    // thermal network (src/physics/thermal.js): opts.thermal = true | { …THERMAL_DEFAULTS overrides }
    this.thermal = this.opts.thermal ? new ThermalModel(this.model, this.opts.thermal === true ? {} : this.opts.thermal) : null;
    this.lastThermal = null;
    // flown structural loads (src/analysis/flownLoads.js): opts.loads = true | { structures, m, keepHistory, gateFrac } |
    // a monitor instance ({ step, summary, reset }). The config forms need src/analysis/flownLoads.js imported (it
    // registers itself; kept out of the browser bundle). Built once per simulator (≈ 1 s) and reused across resets.
    if (this.opts.loads) {
      if (!this._loadsMon) {
        const lo = this.opts.loads;
        if (typeof lo === 'object' && typeof lo.step === 'function' && typeof lo.summary === 'function') this._loadsMon = lo;
        else if (LOADS_FACTORY) this._loadsMon = LOADS_FACTORY(this.model, lo === true ? {} : lo);
        else throw new Error("Simulator: opts.loads needs src/analysis/flownLoads.js — import it first (it registers the loads monitor)");
      }
      if (typeof this._loadsMon.reset === 'function') this._loadsMon.reset();
      this.loads = this._loadsMon;
    } else this.loads = null;
    this.mapStats = this.map ? newMapStats() : null;
    if (this.map) {
      const span = this.model.derived && this.model.derived.span;
      let rr = 0;
      for (const r of this.model.rotors) rr = Math.max(rr, Math.hypot(r.hub[0], r.hub[1]) + (r.R || 0));
      this._mapVehRadius = Math.max(span ? span / 2 : 0, rr);
      this._mapCgHeight = Math.max(0, -this.physics.restingZ(this.state.q));
    }
    this._pendingEv = null;
    this._extModeDecl = null; this._extModeNow = null; this._extFlown = false;
    if (this.external) { this._extCmd = null; this.setExternalCommand(this._initialExternalCmd()); this.cmd = this._extCmd; }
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
    // campaign metrics (see summary): landings with their intended point, phase-occurrence counts (fault triggers),
    // lowest en-route height, attitude deviation from the mode's nominal attitude
    this.landings = [];
    this._landing = null;
    this._phaseCount = {};
    this.minAltAGL = Infinity;
    this.attDev = { roll: 0, pitch: 0, mcTiltErr: 0, byPhase: {} };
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
        case 'hover': c.command('hover', it.pos ? { pos: it.pos } : undefined); it._hoverPos = [...this.state.pos]; it._hoverPosNav = [...pos]; break; // gust-hold metrics: TRUE position, and the controller's own hold error against its NAV estimate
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
          if (it.to) {
            // leg to a point: track the line from → to (the planned route, not the line from wherever the transition ended)
            const f = it.from || [pos[0], pos[1]];
            const dx = it.to[0] - f[0], dy = it.to[1] - f[1], L = Math.hypot(dx, dy);
            line = { start: [f[0], f[1]], dir: L > 1e-6 ? [dx / L, dy / L] : [Math.cos(h), Math.sin(h)] };
            it._line = line; it._legLen = L;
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
        case 'goto': {
          c.command('goto', { pos: it.pos });
          it._dist0 = Math.hypot(pos[0] - it.pos[0], pos[1] - it.pos[1]);
          it._timeout = it.timeout === 'auto' ? 60 + 1.5 * it._dist0 / Math.max(1, c.c.velMaxH || 6) : (it.timeout ?? 60);
          // after cruise-to-point → back transition: signed along-route miss of the back transition (+ = overshoot)
          const p1 = this.mission.items[this.mission.index - 1], p2 = this.mission.items[this.mission.index - 2];
          if (p1 && p1.type === 'back-transition' && p2 && p2.type === 'cruise' && p2._line) {
            const L = p2._line;
            it._overshoot = (pos[0] - it.pos[0]) * L.dir[0] + (pos[1] - it.pos[1]) * L.dir[1];
            it._lead = p2._lead ?? null;
          }
          break;
        }
        case 'land': {
          c.command('land');
          // intended landing point (touchdown-position metric only): landAt, else the preceding goto's target, else the
          // navigation position where the descent starts ("land here")
          const prev = this.mission.items[this.mission.index - 1];
          const viaGoto = prev && prev.type === 'goto';
          const target = it.landAt ? [it.landAt[0], it.landAt[1]] : viaGoto ? [prev.pos[0], prev.pos[1]] : [pos[0], pos[1]];
          this._landing = {
            item: this.mission.index, tCmd: t, target, targetSource: it.landAt ? 'mission' : viaGoto ? 'goto' : 'land-start',
            gotoDistM: viaGoto ? prev._dist0 ?? null : null, gotoOvershootM: viaGoto ? prev._overshoot ?? null : null, backLeadM: viaGoto ? prev._lead ?? null : null,
            gotoTimedOut: viaGoto ? !!prev._timedOut : null, td: null, posErrM: null,
          };
          this.landings.push(this._landing);
          break;
        }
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
        else if (it.to) {
          // remaining along-track distance to the leg end ≤ stopping lead of the back transition
          const L = it._line, v = nav.vel;
          const rem = it._legLen - ((p[0] - L.start[0]) * L.dir[0] + (p[1] - L.start[1]) * L.dir[1]);
          const lead = it.stopLead == null || it.stopLead === 'auto' ? this.backTransitionLead(Math.max(0, v[0] * L.dir[0] + v[1] * L.dir[1])) : it.stopLead;
          done = rem <= lead;
          if (done) it._lead = lead;
        } else done = (it.duration != null && el >= it.duration) || (it.distance != null && dist >= it.distance);
        if (c.mode !== 'fw') done = true;
        break;
      }
      case 'loiter': done = el >= it.duration || c.mode !== 'fw'; break;
      case 'back-transition': done = c.mode === 'hover'; break;
      case 'goto': {
        const p = nav.pos;
        const arrived = Math.hypot(p[0] - it.pos[0], p[1] - it.pos[1]) < 1.5 && vNorm(nav.vel) < 0.6;
        done = arrived || el > (it._timeout ?? 60);
        if (done && !arrived) it._timedOut = true;
        break;
      }
      case 'land': done = c.mode === 'landed' && c.collective <= 0; break;
      case 'wait': done = el >= (it.duration ?? 0); break;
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

  /**
   * Distance (m) before a stop point at which the back transition must start, from the ground speed Vg along the leg:
   * PX4's VT_B_DEC_MSS rule with this vehicle's own transition parameters — decelerate at decelBack to the hover hand-over
   * speed vHover, then brake in multicopter mode at accMaxH: (Vg² − vHover²)/(2·decelBack) + min(Vg, vHover)²/(2·accMaxH).
   * The navigator uses it for every design alike; what the back transition then actually needs is the design's own
   * behaviour, and the residual is flown by the 'goto' item (landings[].gotoDistM reports it).
   */
  backTransitionLead(Vg) {
    const tr = this.ctrl.tr, c = this.ctrl.c;
    const vH = Math.max(0.5, tr.vHover ?? 4), aB = Math.max(0.2, tr.decelBack ?? 2), aM = Math.max(0.5, c.accMaxH ?? 3.5);
    const v = Math.max(0, Vg);
    return Math.max(0, v * v - vH * vH) / (2 * aB) + Math.min(v, vH) ** 2 / (2 * aM);
  }

  // ------------------------------------------------------------------------------------------ faults
  /** Fire due faults (src/sim/faults.js) at the start of a physics step. */
  _faultTick() {
    const t = this.state.t;
    for (const f of this.faults) {
      if (f.fired) continue;
      const a = f.at;
      let due;
      if (a.t != null) due = t >= a.t - 1e-9;
      else {
        const c = this.curPhase;
        due = !!c && c.name === a.phase && (a.occurrence == null || this._phaseCount[a.phase] === a.occurrence) && t - c.t0 >= a.after - 1e-9;
      }
      if (due) this._fireFault(f, t);
    }
  }

  _fireFault(f, t) {
    if (f.servo != null) return this._fireServoFault(f, t);
    const i = f.rotor;
    this.plantModel.rotors[i] = faultedRotor(this.plantModel.rotors[i], f);
    if (f.kind === 'fail' && !this._failedRotors.includes(i)) this._failedRotors.push(i);
    const role = this.rotorRoles[i];
    f.fired = true; f.tFail = t;
    f.phaseAtFail = this.curPhase ? this.curPhase.name : PHASE_OF_MODE[this.flightMode] || this.flightMode;
    f.modeAtFail = this.flightMode; f.altAtFail = -this.state.pos[2]; f.airspeedAtFail = this.lastEval ? this.lastEval.airspeed : null;
    this.events.push({ t, type: 'fault', rotor: i, name: role.name, role: role.role, side: role.side, kind: f.kind, thrustFrac: f.thrustFrac, phase: f.phaseAtFail });
  }

  /** Servo fault (faults.js 'servo-jam' | 'servo-slow' | 'servo-float'): replace the plant servo record at onset. */
  _fireServoFault(f, t) {
    const j = f.servo, role = this.servoRoles[j];
    const pos = this.state.servo[j];
    this.plantModel.servos[j] = faultedServo(this.plantModel.servos[j], f, pos);
    f.fired = true; f.tFail = t; f.posAtFail = pos;
    // jam position (E6 offset jam: onset + offset clamped to the travel; plain jam: the onset position)
    if (f.kind === 'servo-jam') f.jamPos = this.plantModel.servos[j].jamPos ?? pos;
    f.cmdAtFail = this.cmd && this.cmd.servoCmd ? this.cmd.servoCmd[j] : null;
    f.phaseAtFail = this.curPhase ? this.curPhase.name : PHASE_OF_MODE[this.flightMode] || this.flightMode;
    f.modeAtFail = this.flightMode; f.altAtFail = -this.state.pos[2]; f.airspeedAtFail = this.lastEval ? this.lastEval.airspeed : null;
    this._servoFaults.push(f);
    this.events.push({ t, type: 'fault', servo: j, name: role.name, role: role.role, side: role.side, kind: f.kind, rateFrac: f.rateFrac ?? null, posDeg: pos / DEG, ...(f.kind === 'servo-jam' ? { jamDeg: f.jamPos / DEG } : {}), phase: f.phaseAtFail });
  }

  /**
   * Control-rate bookkeeping of the fired servo faults: largest |command − achieved position| since onset (the controller
   * keeps commanding; the plant does not follow) and the zero-hinge-moment target of a floating surface from this tick's
   * plant evaluation (held while the strip dynamic pressure is below floatMinQ).
   */
  _servoFaultTick(ev) {
    for (const f of this._servoFaults) {
      const j = f.servo;
      if (this.cmd && this.cmd.servoCmd) f.maxCmdErr = Math.max(f.maxCmdErr, Math.abs(this.cmd.servoCmd[j] - this.state.servo[j]));
      if (f.kind === 'servo-float') {
        const tgt = floatServoTarget(this.plantModel, j, ev, f.floatRatio, f.floatMinQ);
        if (tgt != null) f.floatTarget = tgt;
      }
    }
  }

  /**
   * Command as the PLANT receives it: a failed motor's ESC gets no speed command (free-wheel, see faults.js); a floating
   * control surface goes to its zero-hinge-moment angle (or stays where it is at low dynamic pressure), whatever the
   * controller commands.
   */
  _plantCmd(cmd) {
    if (!cmd || (!this._failedRotors.length && !this._servoFaults.length)) return cmd;
    let out = cmd;
    if (this._failedRotors.length) {
      const w = Float64Array.from(cmd.rotorOmegaCmd);
      for (const i of this._failedRotors) w[i] = 0;
      out = { ...out, rotorOmegaCmd: w };
    }
    let sc = null;
    for (const f of this._servoFaults) {
      if (f.kind !== 'servo-float') continue;
      if (!sc) sc = Float64Array.from(cmd.servoCmd);
      sc[f.servo] = f.floatTarget ?? f.posAtFail;
    }
    if (sc) out = { ...out, servoCmd: sc };
    return out;
  }

  // ------------------------------------------------------------------------------------------ stepping
  stepOnce() {
    if (!this._stepPre()) return;
    if (this.stepCount % this.opts.ctrlEvery === 0) {
      const ev = this._controlSense();
      if (!ev) return;
      this._controlDecide(ev);
      this._controlPost(ev);
    }
    this._physicsStep();
  }

  /** Every physics step, before anything else: state integrity, fault triggers, environment. false = stop the step. */
  _stepPre() {
    if (this.crashed) return false;
    // integrity of the state the step starts from (a state set or modified from outside; the initial pack temperature may be
    // NaN = "ambient", model.js initialState)
    const bad0 = this._stateIntegrity(this.state, this.stepCount === 0);
    if (bad0) { this._numericalFailure(bad0, 'state at step start'); return false; }
    if (this.faults.length) this._faultTick();
    const dt = this.opts.dt;
    const s = this.state;
    // environment
    // Dryden: wind.js takes the vehicle velocity and uses the speed relative to the MEAN wind (frozen field);
    // its filters are exact in normalised time, so a time-varying speed never changes the turbulence variance.
    this.envNow.windNED = this.wind.sample(s.t, s.pos, undefined, dt, s.vel);
    this.envNow.rho = atmosphereFromSurfaceTemp(this.env0.tempC, this.env0.elevation, Math.max(0, -s.pos[2])).rho;
    return true;
  }

  /** Control tick, sensing half: plant evaluation, run monitor, navigation sensors and the raw sensor suite. */
  _controlSense() {
    const s = this.state;
    const ev = this.physics.evaluate(s, this._plantCmd(this.cmd), this.envNow);
    // a non-finite force / bus value from a finite state: stop before the controller sees it (lastEval keeps the last
    // finite evaluation)
    const badEv = this._evalIntegrity(ev);
    if (badEv) { this._numericalFailure(badEv, 'control-rate evaluation'); return null; }
    this.lastEval = ev;
    this._monitorTick(ev);
    const sensors = this.sensors.measure(s, ev, this.envNow);
    this.lastSensors = sensors;
    if (this.suite) this.lastSuite = this.suite.sample(s.t, SensorSuite.truthFrom(s, ev, this.envNow));
    return ev;
  }

  /** Control tick, decision: the built-in mission + flight controller, or the external controller's command. */
  _controlDecide(ev) {
    const dtc = this.opts.dt * this.opts.ctrlEvery;
    if (this.external) {
      const fn = this.opts.externalController;
      if (typeof fn === 'function') {
        const r = fn(this.lastSuite, this, dtc);
        if (r) this.setExternalCommand(r.cmd || r, r.mode ? { mode: r.mode } : undefined);
      }
      this.cmd = this._extCmd;
      this._extModeNow = this._externalMode(ev);
      return;
    }
    this._missionTick(this.state.t);
    this.cmd = this.ctrl.update(dtc, this.lastSensors);
    if (this.ctrl.events.length) { this.events.push(...this.ctrl.events); this.ctrl.events.length = 0; }
  }

  /** Control tick, bookkeeping after the command is set: servo faults, phases, flight metrics, log frame, crash check. */
  _controlPost(ev) {
    if (this.thermal) this._thermalTick(ev);
    if (this.loads) this.loads.step(ev, this.state);
    if (this._servoFaults.length) this._servoFaultTick(ev);
    this._trackPhase(ev);
    this._trackFlight(ev);
    if (this.stepCount % Math.round(1 / (this.opts.logHz * this.opts.dt)) === 0) this.log.push(this._frame(ev));
    this._checkCrash(ev);
    if (this.map && !this.crashed) {
      const was = this.mapStats.fenceBreaches;
      const crash = mapCheck(this.map, this.state, !!(ev.gear && ev.gear.touching), this.mapStats, this._mapVehRadius, this._mapCgHeight);
      if (this.mapStats.fenceBreaches > was) this.events.push({ t: this.state.t, type: 'geofence-breach', pos: [...this.state.pos] });
      if (crash) { this.crashed = true; this.crashReason = crash; this.events.push({ t: this.state.t, type: 'crash', reason: crash }); }
    }
  }

  /** Thermal network at the control rate; with couplePack the core temperature becomes the plant's pack temperature. */
  _thermalTick(ev) {
    const s = this.state;
    const dtc = this.opts.dt * this.opts.ctrlEvery;
    const atm = atmosphereFromSurfaceTemp(this.env0.tempC, this.env0.elevation, Math.max(0, -s.pos[2]));
    const snap = this.thermal.step(dtc, ev, atm.T - 273.15, atm.rho, { t: s.t, battTempC: s.battTempC });
    if (this.thermal.cfg.couplePack && Number.isFinite(snap.battCore)) s.battTempC = snap.battCore;
    if (this.thermal.events.length) { this.events.push(...this.thermal.events); this.thermal.events.length = 0; }
    this.lastThermal = snap;
  }

  _physicsStep() {
    const s = this.state;
    const next = this.physics.step(s, this._plantCmd(this.cmd), this.envNow, this.opts.dt);
    // integrity + physics-step extrema / limit exposure; a non-finite or invariant-breaking result is not committed (the run
    // stops at the last finite state, status 'numerical-failure')
    if (this._postStep(s, next, this.opts.dt)) this.state = next;
    this.stepCount++;
  }

  // ------------------------------------------------------------------------------------------ external control
  // EXTERNAL CONTROL (opts.control === 'external'): the built-in mission sequencer and flight controller are bypassed and
  // the actuator command comes from outside — autonomy code in the same process (opts.externalController(sensors, sim,
  // dt) → { rotorOmegaCmd, servoCmd } | { cmd, mode }, called every control tick with the raw sensor packet) or an
  // autopilot over a link (the PX4 SITL bridge, src/px4/bridge.js, which uses beginControlTick / endControlTick so the
  // command computed from the sensors at t_k is applied from t_k on, as in a lockstep Gazebo / jMAVSim co-simulation).
  // Plant, faults, environment, run monitor, phase tracking, log and crash detection all run as usual; the flight mode
  // they use comes from the external side (setExternalCommand(cmd, { mode })) or, without one, from the flight state
  // (_externalMode). With opts.sensorSuite the raw sensors (src/sensors/suite.js) are sampled every control tick.

  /** External control starts with rotors stopped and every servo at its initial position. */
  _initialExternalCmd() {
    return { rotorOmegaCmd: new Float64Array(this.model.rotors.length), servoCmd: Float64Array.from(this.state.servo || this.model.servos.map((x) => x.init || 0)) };
  }

  /** Flight mode used by the bookkeeping: the controller's, or the external side's / the inferred one. */
  get flightMode() { return this.external ? this._extModeNow || 'ground' : this.ctrl.mode; }

  /** Set the actuator command used from the next control tick on (external control). */
  // rotorOmegaCmd: rad/s per rotor (model.rotors order); servoCmd: rad per servo (model.servos order, clamped to each
  // servo's limits by the plant). A field left out holds its previous value; a wrong length or a non-finite entry is
  // an error (it used to become a stopped rotor without a word).
  setExternalCommand(cmd, { mode } = {}) {
    const nR = this.model.rotors.length, nS = this.model.servos.length;
    const w = new Float64Array(nR), sv = new Float64Array(nS);
    const check = (a, n, what) => {
      if (a == null || typeof a.length !== 'number' || a.length !== n) throw new Error(`Simulator: external ${what} must have ${n} entries (got ${a == null ? a : a.length})`);
      for (let i = 0; i < n; i++) if (!Number.isFinite(Number(a[i]))) throw new Error(`Simulator: external ${what}[${i}] is ${a[i]}`);
    };
    if (cmd && cmd.rotorOmegaCmd != null) { check(cmd.rotorOmegaCmd, nR, 'rotorOmegaCmd'); for (let i = 0; i < nR; i++) w[i] = Math.max(0, Number(cmd.rotorOmegaCmd[i])); }
    else if (this._extCmd) w.set(this._extCmd.rotorOmegaCmd);
    if (cmd && cmd.servoCmd != null) { check(cmd.servoCmd, nS, 'servoCmd'); for (let j = 0; j < nS; j++) sv[j] = Number(cmd.servoCmd[j]); }
    else if (this._extCmd) sv.set(this._extCmd.servoCmd);
    this._extCmd = { ...(this._extCmd || {}), rotorOmegaCmd: w, servoCmd: sv };
    if (mode !== undefined) this.setExternalMode(mode);
  }

  /** Declare the external autopilot's flight mode (one of PHASE_OF_MODE's keys), or null to infer it. */
  setExternalMode(mode) {
    if (mode && !Object.hasOwn(PHASE_OF_MODE, mode)) throw new Error(`Simulator: unknown external mode '${mode}' (modes: ${Object.keys(PHASE_OF_MODE).join(', ')})`);
    this._extModeDecl = mode || null;
  }

  /**
   * Flight mode under external control. Declared by the external side, else inferred: on the gear → 'ground' (rotors
   * idle, before the first flight), 'landed' (idle after a flight), 'takeoff' (spinning before the first lift-off),
   * 'land' (in contact after a flight); in the air → 'hover' / 'front' / 'fw' by airspeed against the model's
   * transition speeds. Inferred contact modes never count a gentle touchdown as a crash (only impacts > 4.5 m/s and
   * inversion near the ground do).
   */
  _externalMode(ev) {
    if (this._extModeDecl) return this._extModeDecl;
    const s = this.state, touching = !!(ev.gear && ev.gear.touching);
    const OmRef = this.sensors.OmRef;
    let spin = false;
    for (let i = 0; i < s.rotorW.length; i++) if (s.rotorW[i] > 0.2 * OmRef[i]) spin = true;
    const flown = this._airborne || this._extFlown;
    if (-s.pos[2] > 1) this._extFlown = true;
    if (touching) return flown ? (spin ? 'land' : 'landed') : spin ? 'takeoff' : 'ground';
    const tr = this.model.transition || {}, V = ev.airspeed;
    const vT = tr.vTrans || 15, vB = tr.vBlend || 0.75 * vT;
    return V >= vT ? 'fw' : V >= vB ? 'front' : 'hover';
  }

  /**
   * Asynchronous external control, sensing half: run the control tick up to the sensors and return the raw sensor packet
   * (null if the run stopped). Must be followed by endControlTick(cmd). Call only on a control-tick boundary (the state
   * after construction, reset() or endControlTick()).
   */
  beginControlTick() {
    if (!this.external) throw new Error('Simulator.beginControlTick: needs opts.control = "external"');
    if (this.stepCount % this.opts.ctrlEvery !== 0) throw new Error('Simulator.beginControlTick: not on a control-tick boundary');
    if (this._pendingEv) throw new Error('Simulator.beginControlTick: previous tick not ended');
    if (!this._stepPre()) return null;
    const ev = this._controlSense();
    if (!ev) return null;
    this._pendingEv = ev;
    return this.lastSuite || { t: this.state.t };
  }

  /** Asynchronous external control, second half: apply cmd (if given) and integrate to the next control tick. */
  endControlTick(cmd, opts) {
    const ev = this._pendingEv;
    if (!ev) throw new Error('Simulator.endControlTick: no tick begun');
    this._pendingEv = null;
    if (cmd) this.setExternalCommand(cmd, opts);
    this.cmd = this._extCmd;
    this._extModeNow = this._externalMode(ev);
    this._controlPost(ev);
    this._physicsStep();
    for (let k = 1; k < this.opts.ctrlEvery && !this.crashed; k++) this.stepOnce();
    return !this.crashed;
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

  // ------------------------------------------------------------------------------------------ run monitor (audit F29)
  /** Fresh run-monitor record: integrity, physics-step extrema, battery limit exposure, rotor validity exposure. */
  _newMonitor() {
    const nR = this.plantModel.rotors.length;
    const z = () => ({ offTable: 0, vrs: 0, negThrust: 0, solver: 0, folded: 0, tipMach: 0 });
    return {
      steps: 0, fail: null,
      // physics-step load factor of the steps since the last control tick (pend), committed to the airborne extrema when both
      // bracketing ticks are airborne (no gear contact, not ground / landed); *All = every step incl. ground contact
      pend: { nzMax: -Infinity, nzMin: Infinity, lg: 0 }, airPrev: false,
      nzMaxAir: -Infinity, nzMinAir: Infinity, lgMaxAir: 0, nzMaxAll: -Infinity, nzMinAll: Infinity, lgMaxAll: 0,
      rateMax: 0, pMax: 0, qMax: 0, rMax: 0, wMax: new Float64Array(nR), motorIMax: new Float64Array(nR),
      // battery: contiguous episodes (whole physics steps) above the continuous current rating / below the operating cutoff
      overEp: 0, overEpMax: 0, overT: 0, cutEp: 0, cutEpMax: 0, tMax: -Infinity, tMin: Infinity,
      // rotor validity exposure: weight-seconds per flag (total / per rotor / per phase for the domain flags), time with a
      // loaded rotor flagged, reconstruction check against the plant thrust
      rv: {
        evals: 0, reconstructed: 0, mismatch: 0, maxMismatchRel: 0, ws: z(), tAny: z(), wsRotor: Array.from({ length: nR }, z), byPhase: {}, wsStoppedBlade: 0,
        maxTipMach: 0, minVrsRatio: 0, maxStallFrac: 0, maxRevFrac: 0,
        // time-averaged VRS (D-G1b): per-rotor ring buffers of (V_c, V_ip, v_h, revolutions), windows of 20 and 50 revolutions
        vrsAvg: this._newVrsAvg(nR), vrsAvgWs: 0, vrsAvgWsLong: 0, vrsCoreWs: 0, vrsCoreWsInst: 0, vrsAvgTAny: 0,
        minDescentRatio: 0, minDescentRatioAvg: 0, vrsAvgByRotor: new Float64Array(nR),
      },
      ps: this._newStrikeMonitor(),
    };
  }

  /**
   * Tilt-range prop-strike monitor: per tilt servo of the builder's tilt-range clearance sweep (model.derived.propClearance.tilt,
   * nominal geometry) the strike angles (disc clearance < margin) and contact angles (clearance ≤ 0) on both sides of the hover
   * angle; _postStep accumulates the time each servo spends beyond them (physics steps) and the servo's angle range.
   */
  _newStrikeMonitor() {
    const tl = this.model.derived && this.model.derived.propClearance && this.model.derived.propClearance.tilt;
    const R = (d) => (d == null ? null : d * DEG);
    const servos = tl && Array.isArray(tl.servos) ? tl.servos.filter((x) => x.servo != null && x.servo >= 0).map((x) => ({
      servo: x.servo, name: x.name, strikeBack: R(x.strikeBackDeg), contactBack: R(x.contactBackDeg), strikeFwd: R(x.strikeFwdDeg), contactFwd: R(x.contactFwdDeg),
      strikeBackDeg: x.strikeBackDeg ?? null, contactBackDeg: x.contactBackDeg ?? null, strikeFwdDeg: x.strikeFwdDeg ?? null, contactFwdDeg: x.contactFwdDeg ?? null,
      tStrike: 0, tContact: 0, min: Infinity, max: -Infinity,
    })) : [];
    return { marginM: tl ? tl.marginM : null, servos, tStrike: 0, tContact: 0 };
  }

  /** Per-rotor sliding windows of the time-averaged VRS gate (D-G1b), see VRS_WAKE_REVS. */
  _newVrsAvg(nR) {
    const N = Math.max(2, Math.ceil(VRS_AVG_MAX_S / (this.opts.dt * this.opts.ctrlEvery)) + 1);
    return Array.from({ length: nR }, () => ({
      N, C: new Float64Array(N), P: new Float64Array(N), H: new Float64Array(N), Tr: new Float64Array(N), head: 0,
      w: [VRS_WAKE_REVS, VRS_WAKE_REVS_LONG].map((len) => ({ len, start: 0, n: 0, sc: 0, sp: 0, sh: 0, st: 0 })),
    }));
  }

  /**
   * Push one control-rate sample of a rotor (descent velocity vc = λc ΩR, in-plane speed vp = μ ΩR, hover induced velocity
   * vh = λh ΩR, all m/s; revolutions tr turned during the tick); returns the windows (sums over the last `len` revolutions).
   */
  _vrsAvgPush(b, vc, vp, vh, tr) {
    const i = b.head;
    b.C[i] = vc; b.P[i] = vp; b.H[i] = vh; b.Tr[i] = tr;
    b.head = (i + 1) % b.N;
    for (const w of b.w) {
      w.sc += vc; w.sp += vp; w.sh += vh; w.st += tr; w.n++;
      // drop the oldest samples while the rest still spans the window length (or the buffer is full)
      while (w.n > 1 && (w.st - b.Tr[w.start] >= w.len || w.n > b.N - 1)) {
        const j = w.start;
        w.sc -= b.C[j]; w.sp -= b.P[j]; w.sh -= b.H[j]; w.st -= b.Tr[j]; w.n--;
        w.start = (j + 1) % b.N;
      }
    }
    return b.w;
  }

  /** First non-finite or invariant-breaking component of a plant state ({ component, value, kind }) or null. */
  _stateIntegrity(s, initial = false) {
    if (!s || typeof s !== 'object') return { component: 'state', value: s, kind: 'non-finite' };
    if (!Number.isFinite(s.t)) return { component: 't', value: s.t, kind: 'non-finite' };
    for (const k of STATE_ARRAYS) {
      const a = s[k];
      if (a == null) continue;
      for (let i = 0; i < a.length; i++) if (!Number.isFinite(a[i])) return { component: `${k}[${i}]`, value: a[i], kind: 'non-finite' };
    }
    for (const k of STATE_SCALARS) {
      const v = s[k];
      if (v === undefined || (initial && k === 'battTempC' && Number.isNaN(v))) continue;
      if (!Number.isFinite(v)) return { component: k, value: v, kind: 'non-finite' };
    }
    const b = s.battStats;
    if (b) {
      for (const k of BATTSTAT_KEYS) if (b[k] !== undefined && !Number.isFinite(b[k])) return { component: `battStats.${k}`, value: b[k], kind: 'non-finite' };
      if (!(b.minLoadedV === Infinity || Number.isFinite(b.minLoadedV))) return { component: 'battStats.minLoadedV', value: b.minLoadedV, kind: 'non-finite' };
    }
    const L = RESULT_LIMITS, q = s.q;
    const qn = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (Math.abs(qn - 1) > L.quatNormTol) return { component: '|q|', value: qn, kind: 'invariant' };
    for (let i = 0; i < s.rotorW.length; i++) if (s.rotorW[i] < 0) return { component: `rotorW[${i}]`, value: s.rotorW[i], kind: 'invariant' };
    const sv = this.plantModel.servos;
    for (let j = 0; j < s.servo.length; j++) {
      const d = sv[j];
      if (d && ((d.min != null && s.servo[j] < d.min - L.servoRangeTolRad) || (d.max != null && s.servo[j] > d.max + L.servoRangeTolRad))) return { component: `servo[${j}]`, value: s.servo[j], kind: 'invariant' };
    }
    const bt = this.battery;
    if (bt && bt.nominalAh > 0 && s.usedAh < -L.chargeAboveFullFrac * bt.nominalAh) return { component: 'usedAh (charge above full)', value: s.usedAh, kind: 'invariant' };
    if (Number.isFinite(s.battTempC) && (s.battTempC < L.packTempPhysMinC || s.battTempC > L.packTempPhysMaxC)) return { component: 'battTempC', value: s.battTempC, kind: 'invariant' };
    return null;
  }

  /** First non-finite force / moment / bus / rotor-load value of a control-rate evaluation, or null. */
  _evalIntegrity(ev) {
    for (const k of ['Fbody', 'Mbody']) {
      const a = ev[k];
      if (a) for (let i = 0; i < a.length; i++) if (!Number.isFinite(a[i])) return { component: `${k}[${i}]`, value: a[i], kind: 'non-finite' };
    }
    for (const k of ['Pbus', 'Vbatt', 'Ibatt', 'airspeed']) if (ev[k] !== undefined && !Number.isFinite(ev[k])) return { component: k, value: ev[k], kind: 'non-finite' };
    const ro = ev.rotors;
    if (ro) for (let i = 0; i < ro.length; i++) for (const k of ['T', 'Q', 'I', 'omegaDot']) {
      const v = ro[i][k];
      if (v !== undefined && !Number.isFinite(v)) return { component: `rotors[${i}].${k}`, value: v, kind: 'non-finite' };
    }
    return null;
  }

  /** Stop the run on a numerical failure (crashed, crashReason 'numerical failure …', events, monitor record). */
  _numericalFailure(bad, where) {
    const t = this.state && Number.isFinite(this.state.t) ? this.state.t : NaN, m = this._mon;
    const text = `${bad.kind === 'invariant' ? 'invariant broken' : 'non-finite'} ${bad.component} = ${String(bad.value)} (${where}, step ${this.stepCount}, t = ${Number.isFinite(t) ? t.toFixed(3) : t} s)`;
    if (!m.fail) m.fail = { t, step: this.stepCount, where, component: bad.component, value: String(bad.value), kind: bad.kind, text };
    this.crashed = true;
    this.crashReason = `numerical failure: ${text}`;
    this.events.push({ t, type: 'numerical-failure', where, component: bad.component, value: String(bad.value), kind: bad.kind });
    this.events.push({ t, type: 'crash', reason: this.crashReason });
  }

  /**
   * After every physics step: integrity of the new state (false = not committed), physics-step load factor (step-mean specific
   * force Δv/Δt − g in the body axes of the end of the step), body rates, rotor speeds, contiguous battery-limit episodes from
   * the battStats time accumulators (a step counts whole when any of its RK4 stages was above the continuous rating / at the
   * current limit, or below the operating cutoff) and the pack temperature range.
   */
  _postStep(prev, next, dt) {
    const bad = this._stateIntegrity(next);
    if (bad) { this._numericalFailure(bad, 'state after step'); return false; }
    const m = this._mon;
    m.steps++;
    const ax = (next.vel[0] - prev.vel[0]) / dt, ay = (next.vel[1] - prev.vel[1]) / dt, az = (next.vel[2] - prev.vel[2]) / dt - G0;
    const fb = qRotateInv(next.q, [ax, ay, az]);
    const nz = -fb[2] / G0, lg = Math.sqrt(ax * ax + ay * ay + az * az) / G0;
    const p = m.pend;
    if (nz > p.nzMax) p.nzMax = nz;
    if (nz < p.nzMin) p.nzMin = nz;
    if (lg > p.lg) p.lg = lg;
    if (nz > m.nzMaxAll) m.nzMaxAll = nz;
    if (nz < m.nzMinAll) m.nzMinAll = nz;
    if (lg > m.lgMaxAll) m.lgMaxAll = lg;
    const w = next.omega, a0 = Math.abs(w[0]), a1 = Math.abs(w[1]), a2 = Math.abs(w[2]);
    const wn = Math.sqrt(a0 * a0 + a1 * a1 + a2 * a2);
    if (wn > m.rateMax) m.rateMax = wn;
    if (a0 > m.pMax) m.pMax = a0;
    if (a1 > m.qMax) m.qMax = a1;
    if (a2 > m.rMax) m.rMax = a2;
    const wr = next.rotorW;
    for (let i = 0; i < wr.length; i++) if (wr[i] > m.wMax[i]) m.wMax[i] = wr[i];
    const b1 = next.battStats, b0 = prev.battStats;
    if (b1 && b0) {
      const dOver = (b1.timeAboveContS - b0.timeAboveContS) + (b1.timeCurrentLimitS - b0.timeCurrentLimitS);
      if (dOver > 0) { m.overEp += dt; m.overT += dt; if (m.overEp > m.overEpMax) m.overEpMax = m.overEp; } else m.overEp = 0;
      if (b1.timeBelowCutoffS - b0.timeBelowCutoffS > 0) { m.cutEp += dt; if (m.cutEp > m.cutEpMax) m.cutEpMax = m.cutEp; } else m.cutEp = 0;
    }
    if (this.battery && Number.isFinite(next.battTempC)) {
      if (next.battTempC > m.tMax) m.tMax = next.battTempC;
      if (next.battTempC < m.tMin) m.tMin = next.battTempC;
    }
    const ps = m.ps;
    if (ps.servos.length) {
      let anyS = false, anyC = false;
      for (const x of ps.servos) {
        const a = next.servo[x.servo];
        if (a < x.min) x.min = a;
        if (a > x.max) x.max = a;
        if ((x.strikeBack != null && a < x.strikeBack) || (x.strikeFwd != null && a > x.strikeFwd)) { x.tStrike += dt; anyS = true; }
        if ((x.contactBack != null && a <= x.contactBack) || (x.contactFwd != null && a >= x.contactFwd)) { x.tContact += dt; anyC = true; }
      }
      if (anyS) ps.tStrike += dt;
      if (anyC) ps.tContact += dt;
    }
    return true;
  }

  /** Control-rate part of the monitor: commit the physics-step load factor, motor current peaks, rotor validity exposure. */
  _monitorTick(ev) {
    const m = this._mon, mode = this.flightMode;
    const air = !(ev.gear && ev.gear.touching) && mode !== 'ground' && mode !== 'landed';
    const p = m.pend;
    if (air && m.airPrev && p.lg > 0) {
      if (p.nzMax > m.nzMaxAir) m.nzMaxAir = p.nzMax;
      if (p.nzMin < m.nzMinAir) m.nzMinAir = p.nzMin;
      if (p.lg > m.lgMaxAir) m.lgMaxAir = p.lg;
    }
    p.nzMax = -Infinity; p.nzMin = Infinity; p.lg = 0;
    m.airPrev = air;
    const ro = ev.rotors;
    if (!ro) return;
    for (let i = 0; i < ro.length; i++) { const I = Math.abs(ro[i].I || 0); if (I > m.motorIMax[i]) m.motorIMax[i] = I; }
    this._rotorValidityTick(ev);
  }

  /** Air velocity (body axes) of the airframe origin O, where the plant evaluates the rotor hubs: v_O − w = v_cg − ω×c − ċ − w. */
  _airVelOrigin(ev) {
    const a = ev.airVelBody;
    const asm = this.plantModel.assemblies;
    if (!asm || !asm.length) return a;
    const s = this.state, mp = this.physics.massProperties(s.servo, s.servoRate), c = mp.cg, cd = mp.cgRate, w = s.omega;
    return [a[0] - (w[1] * c[2] - w[2] * c[1]) - cd[0], a[1] - (w[2] * c[0] - w[0] * c[2]) - cd[1], a[2] - (w[0] * c[1] - w[1] * c[0]) - cd[2]];
  }

  /**
   * Rotor-model validity exposure of this control tick (rotorAero validity fields, audit F10). The plant's evaluate() does
   * not return them, so the rotor evaluation is re-derived from the same inputs (Ω, hub air velocity incl. ω × r and the
   * hinge-rate term, axis, ρ, ground distance) and its thrust is checked against the plant's (mismatch > 1e-9 of
   * |T| + 0.1 % W ⇒ counted; summary.rotorValidity.verified = false). Exposure E_flag += Σ_i [flag_i] |T_i| / (m g) · Δt_ctrl.
   */
  _rotorValidityTick(ev) {
    const rv = this._mon.rv, ro = ev.rotors, s = this.state, L = RESULT_LIMITS;
    const W = this.plantModel.mass * G0, dtc = this.opts.dt * this.opts.ctrlEvery, w = s.omega;
    let air = null, anyBits = 0, tipAny = false, domainWs = 0, avgAny = false;
    const fr0 = (o, Wt) => Math.abs(o.T) / Wt;
    rv.evals++;
    for (let i = 0; i < ro.length; i++) {
      const o = ro[i];
      let flags = o.validFlags, tip = o.tipMach, x = o.vrsRatio, stall = o.stallFrac, rev = o.revFrac, tw = o.tableWeight, lh = o.lamH, muI = o.mu;
      // hub air speed / tip speed (|V|/ΩR = √(λc² + μ²)); unknown ⇒ ∞ (the stopped-blade test below then uses tableWeight alone)
      let vRatio = o.mu != null && o.lamC != null ? Math.hypot(o.mu, o.lamC) : Infinity;
      if (flags == null) {
        if (!air) air = this._airVelOrigin(ev);
        const r = this.plantModel.rotors[i], hub = o.hub;
        const vHub = [air[0] + (w[1] * hub[2] - w[2] * hub[1]), air[1] + (w[2] * hub[0] - w[0] * hub[2]), air[2] + (w[0] * hub[1] - w[1] * hub[0])];
        const ts = r.tiltServo, tRate = ts != null && ts >= 0 && s.servoRate ? s.servoRate[ts] || 0 : 0;
        if (tRate) {
          const k = r.hinge || [0, -1, 0], pv = r.pivot || r.hub, d = [hub[0] - pv[0], hub[1] - pv[1], hub[2] - pv[2]];
          vHub[0] += tRate * (k[1] * d[2] - k[2] * d[1]); vHub[1] += tRate * (k[2] * d[0] - k[0] * d[2]); vHub[2] += tRate * (k[0] * d[1] - k[1] * d[0]);
        }
        const a = rotorAero(r, o.Omega, vHub, o.axis, this.envNow.rho, o.groundDist);
        const err = Math.abs(a.T - o.T) / (Math.abs(o.T) + 1e-3 * W);
        if (err > rv.maxMismatchRel) rv.maxMismatchRel = err;
        if (!(err <= 1e-9)) rv.mismatch++;
        rv.reconstructed++;
        flags = a.validFlags; tip = a.tipMach; x = a.vrsRatio; stall = a.stallFrac; rev = a.revFrac; tw = a.tableWeight; vRatio = Math.hypot(a.mu, a.lamC);
        lh = a.lamH; muI = a.mu;
      }
      // time-averaged VRS condition (D-G1b): window sums over the last 20 (and 50) revolutions of this rotor
      const rr = this.plantModel.rotors[i], Rr = rr.R ?? rr.D / 2, Om = o.Omega > 0 ? o.Omega : 0;
      const vh = lh > 0 ? lh * Om * Rr : 0;
      const eI = lh > 0 && muI != null ? muI / lh : Infinity;
      const win = this._vrsAvgPush(rv.vrsAvg[i], vh > 0 ? (x || 0) * vh : 0, vh > 0 && muI != null ? muI * Om * Rr : 0, vh, (Om * dtc) / (2 * Math.PI));
      const avgOk = (k) => win[k].sh > 1e-9;
      const xa = avgOk(0) ? win[0].sc / win[0].sh : 0, ea = avgOk(0) ? win[0].sp / win[0].sh : Infinity;
      const xl = avgOk(1) ? win[1].sc / win[1].sh : 0, el = avgOk(1) ? win[1].sp / win[1].sh : Infinity;
      const avgVrs = lh > 0 && avgOk(0) && xa > VRS_BAND[0] && xa < VRS_BAND[1] && ea < 1.5;
      if (avgVrs) { rv.vrsAvgWs += fr0(o, W) * dtc; rv.vrsAvgByRotor[i] += fr0(o, W) * dtc; }
      if (lh > 0 && avgOk(1) && xl > VRS_BAND[0] && xl < VRS_BAND[1] && el < 1.5) rv.vrsAvgWsLong += fr0(o, W) * dtc;
      if (lh > 0 && avgOk(0) && xa > VRS_CORE[0] && xa < VRS_CORE[1] && ea < 1.5) rv.vrsCoreWs += fr0(o, W) * dtc;
      if (lh > 0 && x > VRS_CORE[0] && x < VRS_CORE[1] && eI < 1.5) rv.vrsCoreWsInst += fr0(o, W) * dtc;
      if (fr0(o, W) >= LOADED_ROTOR_FRAC && lh > 0) {
        if (x < rv.minDescentRatio) rv.minDescentRatio = x;
        if (avgOk(0) && xa < rv.minDescentRatioAvg) rv.minDescentRatioAvg = xa;
        if (avgVrs) avgAny = true;
      }
      const fr = Math.abs(o.T) / W, wsi = fr * dtc, loaded = fr >= LOADED_ROTOR_FRAC, wr = rv.wsRotor[i];
      for (const [k, bit] of VALIDITY_FLAGS) if (flags & bit) { rv.ws[k] += wsi; wr[k] += wsi; if (loaded) anyBits |= bit; }
      // share of offTable on the pure stopped-blade model of a stopped rotor: tableWeight 0 and tip speed below 10 % of the hub air
      // speed (the strip model neglects the blade rotation, so a slowly turning rotor on it stays an off-table extrapolation)
      if ((flags & VALID_OFF_TABLE) && tw === 0 && vRatio > 10) rv.wsStoppedBlade += wsi;
      const hiMach = tip > L.tipMachMax;
      if (hiMach) { rv.ws.tipMach += wsi; wr.tipMach += wsi; if (loaded) tipAny = true; }
      if (o.Omega > 0 && tip > rv.maxTipMach) rv.maxTipMach = tip;
      if (loaded) {
        if ((flags & VALID_VRS) && x < rv.minVrsRatio) rv.minVrsRatio = x;
        if (stall > rv.maxStallFrac) rv.maxStallFrac = stall;
        if (rev > rv.maxRevFrac) rv.maxRevFrac = rev;
      }
      // model-domain exposure by phase: the gated quantities (VRS time-averaged, D-G1b)
      if ((flags & (VALID_OFF_TABLE | VALID_NEG_THRUST)) || avgVrs || hiMach) domainWs += wsi;
    }
    if (avgAny) rv.vrsAvgTAny += dtc;
    for (const [k, bit] of VALIDITY_FLAGS) if (anyBits & bit) rv.tAny[k] += dtc;
    if (tipAny) rv.tAny.tipMach += dtc;
    if (domainWs > 0) { const ph = PHASE_OF_MODE[this.flightMode] || this.flightMode; rv.byPhase[ph] = (rv.byPhase[ph] || 0) + domainWs; }
  }

  _checkCrash(ev) {
    const s = this.state;
    const bad = !Number.isFinite(s.pos[2]) || !Number.isFinite(s.q[0]) || !Number.isFinite(s.vel[0]);
    if (bad) { this.crashed = true; this.crashReason = 'numerical divergence (NaN)'; }
    const touching = !!(ev.gear && ev.gear.touching);
    const vmag = vNorm(s.vel);
    const mode = this.flightMode;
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
        // first contact of the current landing item: touchdown position against the intended landing point
        const L = this._landing;
        if (L && !L.td) {
          L.td = { ...rec, pos: [s.pos[0], s.pos[1]] };
          L.posErrM = Math.hypot(s.pos[0] - L.target[0], s.pos[1] - L.target[1]);
        }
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
    if (!this.model.vtolType.startsWith('tail') && -s.pos[2] < 2 && up[2] > 0.3 && this.flightMode !== 'ground') {
      this.crashed = true; this.crashReason = 'inverted near ground';
    }
    if (this.crashed) this.events.push({ t: s.t, type: 'crash', reason: this.crashReason });
  }

  _trackPhase(ev) {
    const s = this.state;
    const name = PHASE_OF_MODE[this.flightMode] || this.flightMode;
    const P = ev.Pbus;
    if (!this.curPhase || this.curPhase.name !== name) {
      if (this.curPhase) this.phases.push(this._phaseRecord(this.curPhase));
      this._phaseCount[name] = (this._phaseCount[name] || 0) + 1;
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
   * En-route metrics at the control rate: lowest true CG height above ground in hover / transitions / FW (minAltAGL) and
   * the attitude deviation from the mode's nominal attitude while airborne (no gear contact) — see _attitudeDev.
   */
  _trackFlight(ev) {
    const s = this.state, mode = this.flightMode;
    if (mode === 'hover' || mode === 'front' || mode === 'fw' || mode === 'back') this.minAltAGL = Math.min(this.minAltAGL, -s.pos[2]);
    if (ev.gear && ev.gear.touching) return;
    if (!(mode === 'takeoff' || mode === 'hover' || mode === 'front' || mode === 'fw' || mode === 'back' || mode === 'land')) return;
    const [r, p] = this._attitudeDev(s.q, mode);
    const a = this.attDev, ph = PHASE_OF_MODE[mode] || mode;
    // multicopter modes: tilt-tracking error = angle between the actual and the commanded thrust axis (front / FW / back
    // tracking-error peaks are in summary.qcPeaks)
    const qSp = this.ctrl.status && this.ctrl.status.qSp;
    if (qSp && (mode === 'takeoff' || mode === 'hover' || mode === 'land')) {
      const ax = this.model.vtolType === 'tailsitter' ? [1, 0, 0] : [0, 0, -1];
      const u = qRotate(s.q, ax), v = qRotate(qSp, ax);
      const e = Math.acos(Math.max(-1, Math.min(1, u[0] * v[0] + u[1] * v[1] + u[2] * v[2]))) / DEG;
      if (e > a.mcTiltErr) a.mcTiltErr = e;
    }
    const b = a.byPhase[ph] || (a.byPhase[ph] = { rollDeg: 0, pitchDeg: 0 });
    const rd = Math.abs(r) / DEG, pd = Math.abs(p) / DEG;
    if (rd > b.rollDeg) b.rollDeg = rd;
    if (pd > b.pitchDeg) b.pitchDeg = pd;
    if (rd > a.roll) a.roll = rd;
    if (pd > a.pitch) a.pitch = pd;
  }

  /**
   * [roll, pitch] deviation (rad) from the nominal attitude of the current mode. Nominal = wings level, fuselage level for
   * every design and mode (ZYX Euler roll / pitch of the body), except the tailsitter: in take-off / hover / landing its
   * nominal is the nose-up multicopter frame (Euler roll / pitch of q ⊗ qy(90°)⁻¹, the controller's MC frame), in FW level
   * flight, and in the front / back transitions the controller's own pitch schedule — pitch deviation = elevation of body x
   * in the track plane minus the transition pitch setpoint (status.tsPitchDeg), roll = bank of the span (elevation of body y).
   * A commanded lean (hover in wind, FW turn) counts as deviation: it is an attitude excursion, not a tracking error.
   */
  _attitudeDev(q, mode) {
    if (this.model.vtolType !== 'tailsitter' || mode === 'fw') { const e = qToEuler(q); return [e[0], e[1]]; }
    if (mode === 'front' || mode === 'back') {
      const xb = qRotate(q, [1, 0, 0]), yb = qRotate(q, [0, 1, 0]);
      const d = this.ctrl.track && this.ctrl.track.dir;
      const th = d ? Math.atan2(-xb[2], xb[0] * d[0] + xb[1] * d[1]) : Math.atan2(-xb[2], Math.hypot(xb[0], xb[1]));
      const sp = this.ctrl.status && Number.isFinite(this.ctrl.status.tsPitchDeg) ? this.ctrl.status.tsPitchDeg * DEG : th;
      let dp = th - sp;
      dp = Math.atan2(Math.sin(dp), Math.cos(dp));
      return [Math.asin(Math.max(-1, Math.min(1, yb[2]))), dp];
    }
    const e = qToEuler(qMul(q, Q_TS_INV));
    return [e[0], e[1]];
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
    if (turbulenceW20(w.turbulence, w.meanSpeed || 0) > 0) return false;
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
      t: s.t, mode: this.flightMode, phase: PHASE_OF_MODE[this.flightMode] || this.flightMode, sub: this.ctrl.sub,
      pos: [...s.pos], vel: [...s.vel], q: [...s.q], euler: e.map((x) => x / DEG), omega: s.omega.map((x) => x / DEG),
      airspeed: ev.airspeed, groundspeed: Math.hypot(s.vel[0], s.vel[1]), alt: -s.pos[2], vz: -s.vel[2],
      alpha: ev.alpha / DEG, alphaWing: (ev.alphaWing ?? ev.alpha) / DEG, beta: ev.beta / DEG, nz: ev.nz,
      rotors: ev.rotors.map((r) => ({ rpm: (r.Omega * 60) / (2 * Math.PI), thrust: r.T, power: r.Pbus, current: r.I, duty: r.duty })),
      servos: Array.from(s.servo).map((x) => x / DEG), tiltDeg: st.tiltDeg || [],
      Pbus: ev.Pbus, Pavionics: this.model.avionicsPowerW || 0, Vbatt: ev.Vbatt, Ibatt: ev.Ibatt, soc: ev.soc, usedWh: s.usedJ / 3600,
      // battery thermal state and current rating (physics/model.js): battOverCurrent = above the continuous rating,
      // battPowerLimited = the bus protection is shedding motor load; battProtection = protection state of the last step
      // ('ok' | 'warning' | 'current-limiting' | 'voltage-limiting' | 'power-limiting' | 'regen-limited' | 'brownout');
      // socEc = electrochemical SoC of the conserved charge (soc = deliverable fraction at the pack temperature)
      battTempC: ev.battTempC, battIcell: ev.battIcell, battCurrentRatio: ev.battCurrentRatio,
      battOverCurrent: !!ev.battOverCurrent, battPowerLimited: !!ev.battPowerLimited,
      battProtection: ev.battProtection ?? 'ok', socEc: ev.socEc ?? ev.soc,
      wingLift: ev.wingLift, rotorLift: ev.rotorLift, wind: [...this.envNow.windNED], saturation: st.satFrac || 0,
      transition: st.chi ?? 0, rho: this.envNow.rho,
      ...(this.lastThermal ? { thermal: { winding: this.lastThermal.winding, stator: this.lastThermal.stator, esc: this.lastThermal.esc, battCore: this.lastThermal.battCore, battSurf: this.lastThermal.battSurf, bay: this.lastThermal.bay } } : {}),
    };
  }

  snapshot() {
    const ev = this.lastEval;
    return ev ? this._frame(ev) : null;
  }

  /**
   * Battery / electrical summary (physics audit F01/F02/F19/F29) from the plant state: protection events and electrical
   * extrema tracked by physics.step at RK4-stage resolution (state.battStats, physics/model.js), the RK4-integrated energy
   * accumulators and the final charge state. Currents are pack currents (A; cell = pack / P); voltages loaded terminal
   * voltages. limitsOk = no stage below the operating cutoff, no stage above the continuous discharge rating, no load
   * shedding and no brownout (a mission that violated a battery limit must not be read as an unqualified pass).
   */
  _batterySummary() {
    const s = this.state, b = this.battery, st = s.battStats;
    if (!b || !st) return null;
    const P = b.P || 1, S = b.S || 1;
    const T = Number.isFinite(s.battTempC) ? s.battTempC : this.env0.tempC;
    const capT = b.capacityAhAt ? b.capacityAhAt(T) : b.capacityAh;
    const ev = st.events;
    const shedWh = (s.shedJ || 0) / 3600;
    return {
      peakCurrentA: st.peakDischargeA, peakCellCurrentA: st.peakDischargeA / P, peakChargeCurrentA: st.peakChargeA,
      continuousCellA: b.maxCellA ?? null, enforcedCellA: b.maxCellPulseA ?? b.maxCellA ?? null,
      timeAboveContinuousS: st.timeAboveContS, timeAtCurrentLimitS: st.timeCurrentLimitS, timeVoltageLimitS: st.timeVoltageLimitS,
      timePowerLimitS: st.timePowerLimitS, timeRegenLimitedS: st.timeRegenLimitedS, timeBrownoutS: st.timeBrownoutS,
      minLoadedV: Number.isFinite(st.minLoadedV) ? st.minLoadedV : null, minLoadedCellV: Number.isFinite(st.minLoadedV) ? st.minLoadedV / S : null,
      cutoffCellV: b.cutoffPerCell ?? (b.cutoffV / S), timeBelowCutoffS: st.timeBelowCutoffS,
      // chargeUsedAh: drawn during the run; initial* = the start state (Simulator opts initialSoc / packTempC)
      chargeUsedAh: s.usedAh - (this._usedAh0 || 0), initialUsedAh: this._usedAh0 || 0, initialSocEc: b.nominalAh ? 1 - (this._usedAh0 || 0) / b.nominalAh : null,
      initialPackTempC: this.opts.packTempC != null ? this.opts.packTempC : this.env0.tempC,
      finalSocEc: b.nominalAh ? 1 - s.usedAh / b.nominalAh : null, finalSocDeliverable: capT ? 1 - s.usedAh / capT : null,
      terminalWh: s.usedJ / 3600, chemicalWh: (s.usedChemJ || 0) / 3600, ohmicLossWh: (s.ohmicJ || 0) / 3600,
      regenProducedWh: (s.regenEscJ || 0) / 3600, regenAcceptedWh: (s.regenAcceptedJ || 0) / 3600, regenDissipatedWh: (s.regenDissipatedJ || 0) / 3600,
      shedWh, maxShedW: st.maxPshedW, minShedFactor: st.minShedK,
      protectionEvents: { ...ev }, protectionState: st.state, brownout: !!st.flags.brownout || ev.brownout > 0,
      maxPowerBalanceResidualW: st.maxResidualW, maxPowerBalanceResidualRel: st.maxResidualRel, maxSolverIterations: st.maxIterations,
      packTempEndC: T,
      limitsOk: st.timeBelowCutoffS === 0 && st.timeAboveContS === 0 && shedWh <= 0 && ev.brownout === 0,
    };
  }

  /** Tilt-servo load statistics (audit F22) per tilt servo with a moving assembly, from state.servoStats (physics steps). */
  _servoLoadSummary() {
    const st = this.state.servoStats, ev = this.lastEval;
    if (!st || !ev || !ev.servoLoads || !ev.servoLoads.length) return [];
    return ev.servoLoads.map((r) => {
      const j = r.servo, stall = r.stallNm;
      return {
        servo: j, name: r.name, stallNm: stall, noLoadSpeedDegS: r.noLoadSpeed != null ? r.noLoadSpeed / DEG : null,
        peakHingeNm: st.peakHingeNm[j], peakStaticNm: st.peakStaticNm[j], peakTorqueFrac: st.peakTorqueFrac[j],
        staticTorqueFrac: stall > 0 ? st.peakStaticNm[j] / stall : null,
        timeSaturatedS: st.timeSaturatedS[j], timeOverloadS: st.timeOverloadS[j], energyJ: st.energyJ[j],
        peakPelecW: st.peakPelecW[j], peakPmechW: st.peakPmechW[j], peakRateDegS: st.peakRate[j] / DEG,
      };
    });
  }

  /**
   * Run diagnostics (see RUN DIAGNOSTICS AND RESULT STATUS above): integrity, physics-step extrema, limit exposure, rotor
   * validity exposure, tilt-servo loads, solver diagnostics and the numerical settings of the run (provenance; the scripts
   * add the code identity). `batt` = this._batterySummary().
   */
  _diagnostics(batt) {
    const m = this._mon, rv = m.rv, st = this.state, b = this.battery, bs = st.battStats;
    const fin = (x) => (Number.isFinite(x) ? x : null);
    const rotNames = this.plantModel.rotors.map((r) => r.name);
    const sl = this._servoLoadSummary();
    const worst = (k) => {
      let bi = -1, bv = 0;
      rv.wsRotor.forEach((x, i) => { if (x[k] > bv) { bv = x[k]; bi = i; } });
      return bi >= 0 ? { rotor: rotNames[bi], weightSeconds: bv } : null;
    };
    const tabs = [], seen = new Set();
    for (const r of this.plantModel.rotors) { const tb = r.table; if (tb && tb.diagnostics && !seen.has(tb)) { seen.add(tb); tabs.push(tb.diagnostics); } }
    const sum = (k) => tabs.reduce((a, d) => a + (d[k] || 0), 0);
    const wind = this.env0.wind || {};
    let mo = null;
    try { mo = JSON.parse(JSON.stringify(this.opts.missionOpts || {})); } catch { mo = null; }
    return {
      integrity: {
        ok: !m.fail, checkedSteps: m.steps, firstFailure: m.fail ? { ...m.fail } : null,
        checks: 'every physics step: every state component finite, |q| = 1, rotor speeds ≥ 0, servos inside their travel, no charge above full, physical pack temperature; every control tick: forces, moments, rotor loads, bus V / I / P finite',
      },
      extrema: {
        physicsStep: {
          maxNzAir: fin(m.nzMaxAir), minNzAir: fin(m.nzMinAir), maxLoadGAir: m.lgMaxAir > 0 ? m.lgMaxAir : null,
          maxNzAll: fin(m.nzMaxAll), minNzAll: fin(m.nzMinAll), maxLoadGAll: m.lgMaxAll > 0 ? m.lgMaxAll : null,
          maxBodyRateDegS: m.rateMax / DEG, maxRollRateDegS: m.pMax / DEG, maxPitchRateDegS: m.qMax / DEG, maxYawRateDegS: m.rMax / DEG,
          maxRotorRpm: Array.from(m.wMax, (x) => (x * 60) / (2 * Math.PI)), steps: m.steps,
        },
        controlRate: { maxNzAir: this.maxNzAir, minNzAir: this.minNzAir, maxLoadG: this.maxLoadG },
        peakPackCurrentA: bs ? bs.peakDischargeA : null, peakChargeCurrentA: bs ? bs.peakChargeA : null,
        peakCellCurrentA: bs && b ? bs.peakDischargeA / (b.P || 1) : null,
        peakMotorCurrentA: Array.from(m.motorIMax), rotorNames: rotNames,
      },
      limitExposure: {
        battery: b && bs ? {
          continuousCellA: b.maxCellA ?? null, enforcedCellA: b.maxCellPulseA ?? b.maxCellA ?? null,
          overCurrentEpisodeMaxS: m.overEpMax, overCurrentTimeS: m.overT, timeAboveContinuousS: bs.timeAboveContS, timeAtCurrentLimitS: bs.timeCurrentLimitS,
          voltageFloorS: bs.timeVoltageLimitS, minCellV: b.minCellV ?? null, minLoadedCellV: batt ? batt.minLoadedCellV : null,
          cutoffCellV: batt ? batt.cutoffCellV : null, cutoffEpisodeMaxS: m.cutEpMax, timeBelowCutoffS: bs.timeBelowCutoffS,
          packTempMaxC: fin(m.tMax), packTempMinC: fin(m.tMin), brownouts: bs.events ? bs.events.brownout : 0, timeBrownoutS: bs.timeBrownoutS,
          timePowerLimitS: bs.timePowerLimitS, shedWh: (st.shedJ || 0) / 3600,
        } : null,
        servo: {
          n: sl.length, overloadMaxS: sl.length ? Math.max(...sl.map((x) => x.timeOverloadS)) : 0, saturatedMaxS: sl.length ? Math.max(...sl.map((x) => x.timeSaturatedS)) : 0,
          maxStaticTorqueFrac: sl.length ? Math.max(...sl.map((x) => x.staticTorqueFrac ?? 0)) : null,
          worst: sl.length ? sl.reduce((a, x) => ((x.staticTorqueFrac ?? 0) > (a.staticTorqueFrac ?? 0) ? x : a)).name : null,
        },
        // tilt-range prop strike (physics steps): time with any tilt servo beyond its strike angle (disc clearance < marginM) /
        // contact angle (clearance ≤ 0), per servo with the flown angle range; must be 0 (resultChecks 'prop-strike')
        propStrike: {
          marginM: m.ps.marginM, timeBeyondStrikeS: m.ps.tStrike, timeBeyondContactS: m.ps.tContact,
          servos: m.ps.servos.map((x) => ({
            servo: x.servo, name: x.name, strikeBackDeg: x.strikeBackDeg, contactBackDeg: x.contactBackDeg, strikeFwdDeg: x.strikeFwdDeg, contactFwdDeg: x.contactFwdDeg,
            timeBeyondStrikeS: x.tStrike, timeBeyondContactS: x.tContact, minDeg: Number.isFinite(x.min) ? x.min / DEG : null, maxDeg: Number.isFinite(x.max) ? x.max / DEG : null,
          })),
        },
      },
      rotorValidity: {
        weightSeconds: { ...rv.ws }, timeAnyS: { ...rv.tAny }, domainWsByPhase: { ...rv.byPhase },
        // part of weightSeconds.offTable on the pure stopped-blade model of stopped rotors (tableWeight 0, tip speed < 10 % of the
        // hub air speed: parked lift rotors) — not counted by the rotor-off-table model-domain check (resultChecks)
        offTableStoppedBladeWs: rv.wsStoppedBlade,
        worstRotor: { offTable: worst('offTable'), vrs: worst('vrs'), negThrust: worst('negThrust'), tipMach: worst('tipMach') },
        maxTipMach: rv.maxTipMach, minVrsRatio: rv.minVrsRatio, maxStallFrac: rv.maxStallFrac, maxRevFrac: rv.maxRevFrac,
        // time-averaged VRS (D-G1b; the gated quantity, see VRS_WAKE_REVS): weight-seconds with the descent / edgewise ratios
        // averaged over the last 20 rotor revolutions inside VRS_BAND, the 50-revolution sensitivity, the minimum
        // descent ratio (instantaneous and averaged, loaded rotors) and the exposure inside the Johnson-type core boundary
        vrsAveraged: {
          weightSeconds: rv.vrsAvgWs, weightSecondsLongWindow: rv.vrsAvgWsLong, timeAnyS: rv.vrsAvgTAny,
          windowRevolutions: VRS_WAKE_REVS, longWindowRevolutions: VRS_WAKE_REVS_LONG, maxWindowS: VRS_AVG_MAX_S, band: [...VRS_BAND],
          minDescentRatio: rv.minDescentRatio, minDescentRatioAvg: rv.minDescentRatioAvg,
          coreBoundary: [...VRS_CORE], coreWeightSeconds: rv.vrsCoreWs, coreWeightSecondsInstant: rv.vrsCoreWsInst,
          worstRotor: (() => { let bi = -1, bv = 0; rv.vrsAvgByRotor.forEach((x, i) => { if (x > bv) { bv = x; bi = i; } }); return bi >= 0 ? { rotor: rotNames[bi], weightSeconds: bv } : null; })(),
          instantaneousWeightSeconds: rv.ws.vrs,
        },
        evaluations: rv.evals, reconstructed: rv.reconstructed, mismatches: rv.mismatch, maxMismatchRel: rv.maxMismatchRel, verified: rv.mismatch === 0,
        tipMachLimit: RESULT_LIMITS.tipMachMax, sampling: 'control rate', unit: 'weight-seconds: ∫ Σ_flagged |T_i| / (m g) dt',
      },
      servoLoads: sl,
      solver: {
        busMaxResidualRel: bs ? bs.maxResidualRel : null, busMaxResidualW: bs ? bs.maxResidualW : null, busMaxIterations: bs ? bs.maxIterations : null,
        rotorTables: tabs.length ? {
          tables: tabs.length, nodes: sum('nodes'), nodesMissTol: sum('nodesMissTol'), nodesUnbracketed: sum('nodesUnbracketed'),
          annuliFallbackFailed: sum('annuliFallbackFailed'), maxResidual: Math.max(...tabs.map((d) => d.maxResidual || 0)),
        } : null,
      },
      provenance: {
        schema: 'sky3-run-summary/2', integrator: 'RK4', dt: this.opts.dt, ctrlHz: this.ctrlHz, ctrlEvery: this.opts.ctrlEvery, logHz: this.opts.logHz,
        seed: this.opts.seed, windSeed: wind.seed ?? this.opts.seed, sensorProfile: this.sensorCfg.profile,
        env: { tempC: this.env0.tempC, elevation: this.env0.elevation ?? 0, windMeanSpeed: wind.meanSpeed ?? 0, windDirDeg: wind.meanDirDeg ?? 0, turbulence: wind.turbulence ?? 'none', gusts: (wind.gusts || []).length },
        initialSoc: this.opts.initialSoc ?? 1, packTempC: this.opts.packTempC ?? null,
        missionType: this.opts.missionType, missionOpts: mo, plantPerturbation: this.plantPerturbation ? { ...this.plantPerturbation } : null, faults: this.faultSpecs.length,
      },
    };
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
    const batt = this._batterySummary();
    const out = {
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
      // ---- campaign metrics
      missionType: this.opts.missionType,
      // time at mission completion, else the time the run stopped (crash / maxTime; then finished = false)
      missionTimeS: (() => { const e = this.events.find((x) => x.type === 'mission-complete'); return e ? e.t : this.state.t; })(),
      // quad-chute / abort events of the controller (front-transition-abort, fw-abort, back-transition-abort); a planned
      // go-around is a mission item, not counted
      quadChutes: this.events.filter((e) => QC_EVENTS.has(e.type)).length,
      quadChuteEvents: this.events.filter((e) => QC_EVENTS.has(e.type)).map((e) => ({ t: e.t, type: e.type, reason: e.reason ?? null, quadChute: e.quadChute ?? null })),
      // lowest true CG height above ground in hover / transitions / FW (null if never there)
      minAltAGL: Number.isFinite(this.minAltAGL) ? this.minAltAGL : null,
      // largest roll / pitch deviation from the mode's nominal attitude while airborne (see _attitudeDev), deg
      maxAttitudeDeg: Math.max(this.attDev.roll, this.attDev.pitch),
      attitudeDev: { maxRollDeg: this.attDev.roll, maxPitchDeg: this.attDev.pitch, mcTiltErrDeg: this.attDev.mcTiltErr, byPhase: JSON.parse(JSON.stringify(this.attDev.byPhase)) },
      energyByPhaseWh: ph.reduce((acc, p) => { acc[p.name] = (acc[p.name] || 0) + p.energyWh; return acc; }, {}),
      // battery / electrical bookkeeping at physics-step resolution (see _batterySummary)
      battery: batt,
      // run diagnostics (audit F29): integrity, physics-step extrema, limit exposure, rotor validity exposure (F10), tilt-servo
      // loads (F22), solver diagnostics, provenance; resultStatus below
      ...this._diagnostics(batt),
      // landings: every 'land' item with its intended point (targetSource 'mission' | 'goto' | 'land-start'), the first
      // gear contact (td: t, pos, vz, vh, speed, tiltDeg) and the horizontal miss distance posErrM (TRUE touchdown position vs
      // the intended point in the home frame, so it includes the navigation (GNSS) error); gotoDistM = distance the
      // multicopter reposition before the landing had to fly and gotoOvershootM its signed along-route part after a
      // cruise-to-point leg (+ = the back transition overshot the stop, − = it stopped short); backLeadM = the stopping lead the
      // leg used (stopLead), so backLeadM + gotoOvershootM is the lead that would have stopped this vehicle on the point
      landings: this.landings.map((L) => ({ ...L, target: [...L.target], td: L.td ? { ...L.td } : null })),
      touchdownPosErrM: (() => { for (let k = this.landings.length - 1; k >= 0; k--) if (this.landings[k].td) return this.landings[k].posErrM; return null; })(),
      touchdownPosErrMaxM: this.landings.some((L) => L.td) ? Math.max(...this.landings.filter((L) => L.td).map((L) => L.posErrM)) : null,
      // land detection (controller.js _landDetect, measured signals only) against the TRUE first gear contact of each landing:
      // tContactDetected = 'touchdown' (ground-contact stage), tLanded = 'land-detected' (motors may be cut), delayS = tLanded − true contact
      landDetection: this.landings.filter((L) => L.td).map((L) => {
        const after = (type) => { const e = this.events.find((x) => x.type === type && x.t >= L.tCmd && (type !== 'touchdown' || x.detected)); return e ? e.t : null; };
        const tc = after('touchdown'), tl = after('land-detected');
        return { tTrueContact: L.td.t, tContactDetected: tc, tLanded: tl, delayS: tl != null ? tl - L.td.t : null };
      }),
      // faults requested (src/sim/faults.js); tFail / phaseAtFail null when the trigger was never reached
      faults: this.faults.map((f) => {
        if (f.servo != null) {
          // servo faults: position at onset, the command at onset, the largest |command − achieved| since onset (deg)
          const r = this.servoRoles[f.servo], d = (x) => (x == null ? null : x / DEG);
          return {
            servo: f.servo, name: r.name, role: r.role, side: r.side, kind: f.kind, rateFrac: f.rateFrac ?? null, at: { ...f.at }, fired: f.fired, tFail: f.tFail,
            phaseAtFail: f.phaseAtFail, modeAtFail: f.modeAtFail, altAtFail: f.altAtFail, airspeedAtFail: f.airspeedAtFail,
            posAtFailDeg: d(f.posAtFail), cmdAtFailDeg: d(f.cmdAtFail), maxCmdErrDeg: f.fired ? f.maxCmdErr / DEG : null,
            ...(f.kind === 'servo-float' ? { floatRatio: f.floatRatio, floatTargetDeg: d(f.floatTarget) } : {}),
            ...(f.kind === 'servo-jam' ? { offsetDeg: d(f.offset ?? 0), jamPosDeg: d(f.jamPos ?? null) } : {}),
          };
        }
        const r = this.rotorRoles[f.rotor];
        return { rotor: f.rotor, name: r.name, role: r.role, side: r.side, kind: f.kind, thrustFrac: f.thrustFrac, at: { ...f.at }, fired: f.fired, tFail: f.tFail, phaseAtFail: f.phaseAtFail, modeAtFail: f.modeAtFail, altAtFail: f.altAtFail, airspeedAtFail: f.airspeedAtFail };
      }),
      events: this.events,
    };
    if (this.mapStats) {
      const { _outside, ...m } = this.mapStats;
      out.map = { name: this.map.name, home: this.map.geo.home, ...m };
    }
    if (this.external) out.control = 'external';
    if (this.thermal) { const th = this.thermal.summary(); if (th) { delete th.events; out.thermal = th; } }
    if (this.loads) out.loads = this.loads.summary();
    // simulator-level status ('ok' where evaluateRun would say 'pass': the mission criteria are not applied here)
    const rs = resultStatus(resultChecks(out));
    out.resultStatus = { status: rs.status === 'pass' ? 'ok' : rs.status, reasons: rs.reasons, missionCriteria: 'not applied (scripts/validate.js evaluateRun)' };
    return out;
  }
}

/** Headless mission run. */
export function runMission(model, opts = {}) {
  const sim = new Simulator(model, opts);
  sim.start();
  // default maxTime: 400 s, or for the plan mission types (delivery, inspection, …) 1.5 × the plan's time estimate + 300 s
  const type = sim.opts.missionType;
  const maxTime = opts.maxTime ?? (PLAN_MISSION_TYPES.includes(type) || type === 'custom' ? Math.max(400, 1.5 * estimateMissionTime(sim.mission.items, sim.opts.missionOpts) + 300) : 400);
  const chunk = 0.5;
  while (!sim.finished && !sim.crashed && sim.state.t < maxTime) sim.step(chunk);
  return { sim, log: sim.log, summary: sim.summary() };
}
