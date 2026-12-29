// SensorSuite: the raw sensors an autopilot sees (IMU, barometer, magnetometer, GNSS, airspeed, rangefinder), each
// at its own rate, on its own RNG stream, with mounting positions on the airframe, per-run calibration errors, slowly
// varying errors and white noise, plus scripted sensor faults. It is what the PX4 SITL bridge (src/px4/bridge.js)
// sends as HIL_SENSOR / HIL_GPS / DISTANCE_SENSOR, and what in-sim autonomy code can consume instead of the lumped
// navigation-error model of SensorModel (src/sim/simulator.js), which stays the input of the built-in controller.
//
// Usage:
//   const suite = new SensorSuite(model, { profile: 'realistic', seed: 1, home: { lat, lon, alt } });
//   const out = suite.sample(t, SensorSuite.truthFrom(state, ev, env));   // call at ≥ the fastest sensor rate
//   out.imu / out.baro / out.mag / out.gnss / out.airspeed / out.range   // null when that sensor did not update
//
// Profiles: 'ideal' (no errors, no latency; rates kept), 'realistic' (typical hobby/prosumer autopilot hardware:
// ICM-42688-class IMU, BMP388-class baro, mag on a GNSS mast, u-blox M9-class GNSS, MS4525-class pitot), 'degraded'
// (≈3× noise and biases, the mag next to the power wiring, poor GNSS sky view). Any field of any sensor can be
// overridden: { profile: 'realistic', imu: { gyroNoiseDensity: … }, gnss: { latencyS: 0.2 }, … }.
//
// Faults: [{ sensor: 'imu'|'baro'|'mag'|'gnss'|'airspeed'|'range', type, t0 = 0, t1 = Infinity, value, field }]
//   off      the sensor stops updating (GNSS: fix lost, 0 satellites)
//   stuck    output frozen at its value at t0
//   bias     add `value` (scalar, or a 3-vector for imu/mag; NED metres for gnss)
//   drift    add `value` × (t − t0) (same units per second)
//   scale    multiply by `value`
//   noise    add white noise of 1σ `value`
//   jamming  gnss only: noise and reported accuracy × value, fewer satellites
//   field    imu only: 'gyro' (default) or 'accel'

import { qRotate, qRotateInv } from '../core/math.js';
import { kvToKt } from '../physics/motor.js';
import { GeoReference, DEFAULT_HOME, magneticField } from './geo.js';
import { sensorRng, RateGate } from './noise.js';
import { ImuModel, IMU_DEFAULTS } from './imu.js';
import { BaroModel, BARO_DEFAULTS } from './baro.js';
import { MagModel, MAG_DEFAULTS } from './mag.js';
import { GnssModel, GNSS_DEFAULTS } from './gnss.js';
import { AirspeedModel, AIRSPEED_DEFAULTS, RangefinderModel, RANGE_DEFAULTS } from './airdata.js';

export const SENSOR_NAMES = ['imu', 'baro', 'mag', 'gnss', 'airspeed', 'range'];
export const FAULT_TYPES = ['off', 'stuck', 'bias', 'drift', 'scale', 'noise', 'jamming'];

const DEFAULTS = { imu: IMU_DEFAULTS, baro: BARO_DEFAULTS, mag: MAG_DEFAULTS, gnss: GNSS_DEFAULTS, airspeed: AIRSPEED_DEFAULTS, range: RANGE_DEFAULTS };

// error parameters per sensor and how the 'degraded' profile scales them ('ideal' zeroes them all)
const ERROR_KEYS = {
  imu: {
    accelNoiseDensity: 3, accelBiasTurnOn: 3, accelBiasInstability: 3, accelRandomWalk: 3, accelScaleSigma: 2, accelCrossSigma: 2, accelVibration: 3,
    gyroNoiseDensity: 3, gyroBiasTurnOn: 3, gyroBiasInstability: 3, gyroRandomWalk: 3, gyroScaleSigma: 2, gyroCrossSigma: 2, gyroVibration: 3,
    gyroGSensitivity: 1, accelLsb: 1, gyroLsb: 1,
  },
  baro: { noisePa: 3, driftPa: 2, offsetPa: 1, staticCp: 3, washPa: 4, lsbPa: 1, tempNoiseC: 2 },
  mag: { noiseGauss: 3, hardIronGauss: 3, softIronSigma: 3, motorGaussPerA: 6, battGaussPerA: 6, lsbGauss: 1 },
  gnss: { horizGM: 2.5, horizWhite: 3, vertGM: 2.5, vertWhite: 3, velNoise: 3, velNoiseV: 3, latencyS: 1.8 },
  airspeed: { noisePa: 3, offsetPa: 4, scaleSigma: 2.5, lsbPa: 1 },
  range: { noiseM: 3, noiseFrac: 3 },
};

/** Resolve the per-sensor configuration for a profile name and overrides. */
export function resolveSuiteConfig(opts = {}) {
  const profile = typeof opts === 'string' ? opts : opts.profile || 'realistic';
  const o = typeof opts === 'string' ? {} : opts;
  if (!['ideal', 'realistic', 'degraded'].includes(profile)) throw new Error(`SensorSuite: unknown profile '${profile}'`);
  const cfg = { profile };
  for (const s of SENSOR_NAMES) {
    const c = { ...DEFAULTS[s] };
    for (const [k, f] of Object.entries(ERROR_KEYS[s])) {
      if (profile === 'ideal') c[k] = Array.isArray(c[k]) ? c[k].map(() => 0) : 0;
      else if (profile === 'degraded') c[k] *= f;
    }
    if (profile === 'ideal' && s === 'baro') c.tempOffsetC = 0;
    if (profile === 'ideal' && s === 'imu') c.tempOffsetC = 0;
    if (profile === 'degraded' && s === 'gnss') c.satellites = 8;
    cfg[s] = { ...c, ...(o[s] || {}) };
  }
  cfg.range.enabled = !!(o.range && o.range.enabled !== false) || !!o.rangefinder;
  for (const s of SENSOR_NAMES) if (s !== 'range') cfg[s].enabled = !(o[s] && o[s].enabled === false);
  return cfg;
}

export class SensorSuite {
  /**
   * @param {object} model built vehicle (buildVehicle)
   * @param {object} [opts] { profile, seed, home, faults, gnssOutages, terrain: (n,e)=>z, imu|baro|mag|gnss|airspeed|range: {…} }
   */
  constructor(model, opts = {}) {
    this.model = model;
    this.opts = opts;
    this.cfg = resolveSuiteConfig(opts);
    this.seed = Number.isFinite(opts.seed) ? opts.seed : 1;
    this.geo = opts.geo instanceof GeoReference ? opts.geo : new GeoReference(opts.home || DEFAULT_HOME);
    this.terrain = typeof opts.terrain === 'function' ? opts.terrain : null;
    // faults: { sensor, type (or kind), t0?, t1?, field?, value? }; checked here, so a typo fails at construction and
    // not at t0 half-way through a run
    this.faults = (opts.faults || []).map((f) => {
      const g = { t0: 0, t1: Infinity, ...f, type: f.type ?? f.kind, sensor: f.sensor === 'rangefinder' ? 'range' : f.sensor };
      if (!SENSOR_NAMES.includes(g.sensor)) throw new Error(`SensorSuite: fault on unknown sensor '${f.sensor}' (sensors: ${SENSOR_NAMES.join(', ')})`);
      if (!FAULT_TYPES.includes(g.type)) throw new Error(`SensorSuite: unknown fault type '${g.type}' on ${g.sensor} (types: ${FAULT_TYPES.join(', ')})`);
      if (g.type === 'jamming' && g.sensor !== 'gnss') throw new Error('SensorSuite: jamming applies to gnss only');
      if (!(Number(g.t1) > Number(g.t0))) throw new Error(`SensorSuite: fault on ${g.sensor} needs t1 > t0`);
      return g;
    });
    this.gnssOutages = (opts.gnssOutages || []).map((g) => ({ t0: 0, t1: Infinity, ...g }));
    // default mounting: IMU in the avionics bay, mag and GNSS antenna on a mast above it, rangefinder under it
    const av = (model.components || []).find((c) => c.group === 'avionics');
    const base = av ? av.pos.slice() : [0, 0, 0];
    // a CAD part with a sensor role (src/vehicle/parts.js: role 'imu' | 'mag' | 'gnss' | 'rangefinder') pins that sensor
    const ROLE = { imu: 'imu', mag: 'mag', gnss: 'gnss', range: 'rangefinder' };
    const cadMount = (s) => (model.components || []).find((c) => c.role === ROLE[s]);
    const mount = (s, dz) => {
      if (opts[s] && opts[s].offset) return;
      const c = cadMount(s);
      this.cfg[s].offset = c ? c.pos.slice() : [base[0], base[1], base[2] + dz];
    };
    if (opts.mountAtAvionics !== false) { mount('imu', 0); mount('mag', -0.12); mount('gnss', -0.15); mount('range', 0.06); }
    this.reset();
  }

  reset() {
    const m = this.model, c = this.cfg, seed = this.seed;
    const Vnom = m.battery ? m.battery.S * 3.7 : 22.2;
    const OmRef = m.rotors.map((r) => 0.6 * 0.92 * Vnom / kvToKt(r.motor.Kv));
    this.OmRef = OmRef;
    this.imu = new ImuModel(c.imu, sensorRng(seed, 'imu'), OmRef);
    this.baro = new BaroModel(c.baro, sensorRng(seed, 'baro'));
    const batt = (m.components || []).find((x) => x.group === 'battery');
    this.mag = new MagModel(c.mag, sensorRng(seed, 'mag'), { rotorHubs: m.rotors.map((r) => r.hub), battPos: batt ? batt.pos : null });
    this.gnss = new GnssModel(c.gnss, sensorRng(seed, 'gnss'));
    this.airspeed = new AirspeedModel(c.airspeed, sensorRng(seed, 'airspeed'));
    this.range = new RangefinderModel(c.range, sensorRng(seed, 'range'));
    // one stream per fault, salted by what the fault is (not its position in the list), so adding a fault to one
    // sensor leaves every other sensor's and fault's noise unchanged
    const seen = new Map();
    this.faultRngs = this.faults.map((f) => {
      const key = `fault:${f.sensor}:${f.type}:${f.field || ''}:${f.t0}`, k = seen.get(key) || 0;
      seen.set(key, k + 1);
      return sensorRng(seed, `${key}:${k}`);
    });
    this.gates = Object.fromEntries(SENSOR_NAMES.map((s) => [s, new RateGate(c[s].enabled ? c[s].rateHz : 0)]));
    this.latest = Object.fromEntries(SENSOR_NAMES.map((s) => [s, null]));
    this._stuck = new Map();
    this._magCache = null;
  }

  /**
   * Truth record from the simulator state `s`, physics evaluation `ev` and environment `env` (the fields sample() uses).
   */
  static truthFrom(s, ev, env) {
    const rotors = ev.rotors || [];
    return {
      pos: s.pos, vel: s.vel, q: s.q, omega: s.omega, rotorW: s.rotorW,
      specificForce: ev.specificForce, omegaDot: ev.omegaDot, cgOffset: ev.cgOffset,
      airVelBody: ev.airVelBody, airspeed: ev.airspeed,
      motorCurrents: rotors.map((r) => (r && Number.isFinite(r.I) ? r.I : 0)), battCurrent: ev.Ibatt || 0,
      rho: env.rho, tempC: env.tempC,
    };
  }

  _earthField(pos) {
    // the WMM field varies over tens of km: recompute only when the vehicle moved > 500 m
    const mc = this._magCache;
    if (mc && Math.hypot(pos[0] - mc.p[0], pos[1] - mc.p[1]) < 500) return mc.f;
    const lla = this.geo.toLla(pos);
    const f = magneticField(lla.lat, lla.lon);
    this._magCache = { p: [pos[0], pos[1]], f };
    return f;
  }

  _worldAt(tr, offset) {
    const r = qRotate(tr.q, offset);
    return [tr.pos[0] + r[0], tr.pos[1] + r[1], tr.pos[2] + r[2]];
  }

  _active(sensor, t) { return this.faults.filter((f) => f.sensor === sensor && t >= f.t0 && t < f.t1); }

  /**
   * Sample every sensor that is due at time t. Call on a fixed tick at or above the fastest sensor rate (the IMU,
   * 250 Hz by default — the simulator's control rate).
   * @returns {{t:number, imu, baro, mag, gnss, airspeed, range}} each null when that sensor did not update this call
   */
  sample(t, tr) {
    const c = this.cfg, out = { t, imu: null, baro: null, mag: null, gnss: null, airspeed: null, range: null };
    const lvl = this.imu.vibrationLevel(tr.rotorW);
    for (const s of SENSOR_NAMES) {
      if (s === 'gnss' && c.gnss.enabled) {
        if (this.gates.gnss.due(t)) this._gnssEpoch(t, tr);
        let m = this.gnss.release(t);
        if (m) m = this._applyFaults('gnss', t, m);
        if (m) { out.gnss = m; this.latest.gnss = m; }
        continue;
      }
      if (!this.gates[s].due(t)) continue;
      let m = null;
      switch (s) {
        case 'imu': m = this.imu.sample(t, tr); break;
        case 'baro': {
          const p = this._worldAt(tr, c.baro.offset || c.imu.offset || [0, 0, 0]);
          m = this.baro.sample(t, { altAmsl: this.geo.alt0 - p[2], tempC: tr.tempC, rho: tr.rho, airspeed: tr.airspeed, rotorLevel: lvl });
          break;
        }
        case 'mag': m = this.mag.sample(t, { q: tr.q, earthNED: this._earthField(tr.pos).ned, motorCurrents: tr.motorCurrents, battCurrent: tr.battCurrent }, qRotateInv); break;
        case 'airspeed': m = this.airspeed.sample(t, tr); break;
        case 'range': {
          const off = c.range.offset;
          m = this.range.sample(t, { posNED: this._worldAt(tr, off), dirNED: qRotate(tr.q, [0, 0, 1]) }, this.terrain);
          break;
        }
        default: break;
      }
      if (m) m = this._applyFaults(s, t, m);
      if (m) { out[s] = m; this.latest[s] = m; }
    }
    return out;
  }

  _gnssEpoch(t, tr) {
    const off = this.cfg.gnss.offset, pA = this._worldAt(tr, off);
    const wr = [tr.omega[1] * off[2] - tr.omega[2] * off[1], tr.omega[2] * off[0] - tr.omega[0] * off[2], tr.omega[0] * off[1] - tr.omega[1] * off[0]];
    const vr = qRotate(tr.q, wr);
    let outage = false, jam = 1;
    for (const g of this.gnssOutages) if (t >= g.t0 && t < g.t1) { if (g.type === 'jamming') jam = Math.max(jam, g.factor || 3); else outage = true; }
    for (const f of this._active('gnss', t)) { if (f.type === 'off') outage = true; if (f.type === 'jamming') jam = Math.max(jam, f.value || 3); }
    this.gnss.sample(t, { posNED: pA, velNED: [tr.vel[0] + vr[0], tr.vel[1] + vr[1], tr.vel[2] + vr[2]], outage, jamming: jam }, this.geo);
  }

  _applyFaults(s, t, m) {
    const fs = this._active(s, t);
    if (!fs.length) return m;
    const fieldOf = (f) => (s === 'imu' ? f.field || 'gyro' : { baro: 'pressurePa', mag: 'field', gnss: 'posNED', airspeed: 'diffPressurePa', range: 'distance' }[s]);
    const apply = (x, fn, k) => (Array.isArray(x) ? x.map((v, i) => fn(v, Array.isArray(k) ? k[i] || 0 : k)) : fn(x, Array.isArray(k) ? k[0] : k));
    let o = { ...m };
    for (const f of fs) {
      const key = fieldOf(f);
      switch (f.type) {
        case 'off':
          if (s === 'gnss') { o = { ...o, fixType: 0, satellites: 0, eph: 99.99, epv: 99.99 }; break; }
          return null;
        case 'stuck': {
          const id = this.faults.indexOf(f);
          if (!this._stuck.has(id)) this._stuck.set(id, Array.isArray(o[key]) ? o[key].slice() : o[key]);
          o[key] = this._stuck.get(id);
          break;
        }
        case 'bias': o[key] = apply(o[key], (v, k) => v + k, f.value || 0); break;
        case 'drift': o[key] = apply(o[key], (v, k) => v + k * (t - f.t0), f.value || 0); break;
        case 'scale': o[key] = apply(o[key], (v, k) => v * k, f.value ?? 1); break;
        case 'noise': { const r = this.faultRngs[this.faults.indexOf(f)]; o[key] = apply(o[key], (v, k) => v + k * r.normal(), f.value || 0); break; }
        case 'jamming': break;   // handled in the GNSS model
        default: throw new Error(`SensorSuite: unknown fault type '${f.type}'`);
      }
      if (s === 'gnss' && key === 'posNED' && ['stuck', 'bias', 'drift', 'noise', 'scale'].includes(f.type)) {
        const lla = this.geo.toLla(o.posNED);
        o.lat = lla.lat; o.lon = lla.lon; o.alt = lla.alt;
      }
    }
    // a faulted rangefinder reading outside the sensor's range is not valid
    if (s === 'range') o.valid = Number.isFinite(o.distance) && o.distance >= o.minM && o.distance <= o.maxM;
    return o;
  }

  /** Mounting positions and per-run calibration errors (for the PX4 airframe's EKF2_*_POS_* and the truth log). */
  describe() {
    const c = this.cfg;
    return {
      profile: c.profile, seed: this.seed, home: this.geo.home,
      offsets: { imu: c.imu.offset, mag: c.mag.offset, gnss: c.gnss.offset, range: c.range.offset },
      imuBias: this.imu.bias, magHardIron: this.mag.hardIron, airspeedScale: this.airspeed.scale,
      earthField: this.geo.magneticField(),
    };
  }
}
