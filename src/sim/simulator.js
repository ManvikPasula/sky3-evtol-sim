// Simulator: fixed-step physics (500 Hz RK4) + flight controller (250 Hz) + environment + sensor model +
// mission sequencing + telemetry. Runs identically in Node (tests, trade study) and the browser (UI).
//
// SENSORS (SensorModel below): the controller never sees physics internals. Each control tick it gets
//   omega        rate gyro  = ω + white noise (density gyroNoiseDensity) + broadband vibration
//   specificForce accelerometer = F_aero+rotor+gear / m + white noise + vibration
//   rotorW       ESC RPM telemetry (rad/s) with relative noise
//   airspeed     pitot: body-x component of the true air velocity (incl. turbulence) + noise, 0 in reverse flow
//   windNED      nav-filter wind estimate ŵ: first-order lag (windEstTau) of the true wind — the controller does
//                not see instantaneous turbulence through it
//   airVelBody   nav-filter air-relative velocity Rᵀ(v_NED − ŵ)  ('ideal': all three are the true values)
//   pos, vel, q  navigation-filter output (taken as exact; GNSS/EKF errors are out of scope)
//   servo        servo position feedback; gear.touching = landing detector; Vbatt = pack voltage
// All of it is delayed by `delaySteps` controller samples (transport delay). Vibration amplitude scales
// with rotor speed squared (rotor imbalance force ∝ Ω²), normalised to Ω_ref = 0.6·Ω_max (≈ hover).
// Profiles: 'realistic' (default) and 'ideal' (no noise, no delay). Select with opts.sensors
// ('ideal' | 'realistic' | { ...overrides }) or, in Node, the environment variable SKY3_SENSORS.

import { G0, DEG, qFromEuler, qToEuler, vNorm, qRotate } from '../core/math.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { createWindModel } from '../core/wind.js';
import { createRng } from '../core/rng.js';
import { createPhysics } from '../physics/model.js';
import { createBattery } from '../physics/battery.js';
import { kvToKt } from '../physics/motor.js';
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

export class SensorModel {
  constructor(model, cfg, hz, seed = 1) {
    this.model = model;
    this.cfg = cfg;
    this.hz = hz;
    this.rng = createRng(((seed * 7919) ^ 0x5bd1e995) >>> 0);
    const Vnom = model.battery ? model.battery.S * 3.7 : 22.2;
    this.OmRef = model.rotors.map((r) => 0.6 * 0.92 * Vnom / kvToKt(r.motor.Kv));
    this.queue = [];
  }
  reset() { this.queue.length = 0; this.wEst = null; }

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
    const sf = ev.specificForce;
    const specificForce = sa > 0 ? [sf[0] + sa * rng.normal(), sf[1] + sa * rng.normal(), sf[2] + sa * rng.normal()] : [...sf];
    const rotorW = new Float64Array(nR);
    for (let i = 0; i < nR; i++) rotorW[i] = s.rotorW[i] > 0 ? Math.max(0, s.rotorW[i] * (1 + c.rpmNoise * (c.rpmNoise > 0 ? rng.normal() : 0))) : 0;
    const V = ev.airspeed;
    const nz = c.airspeedNoise > 0 ? c.airspeedNoise * rng.normal() : 0;
    let airVelBody, windNED, Vm;
    if (c.windEstTau > 0 || c.pitot) {
      // nav-filter wind estimate: first-order lag of the true wind (starts unknown = 0 on the ground)
      const wt = envNow.windNED || [0, 0, 0];
      if (!this.wEst) this.wEst = [0, 0, 0];
      const a = c.windEstTau > 0 ? Math.min(1, 1 / (this.hz * c.windEstTau)) : 1;
      for (let k = 0; k < 3; k++) this.wEst[k] += a * (wt[k] - this.wEst[k]);
      windNED = [...this.wEst];
      const rel = [s.vel[0] - windNED[0], s.vel[1] - windNED[1], s.vel[2] - windNED[2]];
      // body frame: R(q)ᵀ rel
      const qc = [s.q[0], -s.q[1], -s.q[2], -s.q[3]];
      airVelBody = qRotate(qc, rel);
      // pitot: true body-x flow component (incl. turbulence) + noise, no reverse-flow reading
      Vm = c.pitot ? Math.max(0, ev.airVelBody[0] + nz) : Math.max(0, V + nz);
    } else {
      Vm = Math.max(0, V + nz);
      const k = V > 1e-3 ? Vm / V : 0;
      airVelBody = V > 1e-3 ? [ev.airVelBody[0] * k, ev.airVelBody[1] * k, ev.airVelBody[2] * k] : [Vm, 0, 0];
      const aW = qRotate(s.q, airVelBody);
      windNED = [s.vel[0] - aW[0], s.vel[1] - aW[1], s.vel[2] - aW[2]];
    }
    const pkt = {
      t: s.t, pos: [...s.pos], vel: [...s.vel], q: [...s.q], omega, specificForce,
      airVelBody, airspeed: Vm, rotorW, servo: Float64Array.from(s.servo), rho: envNow.rho, windNED,
      gear: { touching: !!(ev.gear && ev.gear.touching) }, Vbatt: ev.Vbatt,
    };
    const d = c.delaySteps | 0;
    if (d <= 0) return pkt;
    this.queue.push(pkt);
    while (this.queue.length > d + 1) this.queue.shift();
    return this.queue[0];
  }
}

const PHASE_OF_MODE = { ground: 'ground', spinup: 'takeoff', takeoff: 'takeoff', hover: 'hover', front: 'front', fw: 'cruise', back: 'back', land: 'land', landed: 'landed' };
const STEADY_WIN = 2.0; // s, limit-cycle analysis window at the end of hover / cruise phases

export class Simulator {
  constructor(model, opts = {}) {
    this.model = model;
    this.opts = { dt: 0.002, ctrlEvery: 2, logHz: 50, seed: 1, missionType: 'transition-test', missionOpts: {}, ...opts };
    this.env0 = { ...DEFAULT_ENV, ...(opts.env || {}), wind: { ...DEFAULT_ENV.wind, ...((opts.env || {}).wind || {}) } };
    this.sensorCfg = resolveSensorConfig(opts.sensors);
    this.physics = createPhysics(model);
    this.ctrlHz = 1 / (this.opts.dt * this.opts.ctrlEvery);
    this.ctrl = new FlightController(model, this.physics, { rateHz: this.ctrlHz });
    this.reset();
  }

  setEnvironment(env) {
    this.env0 = { ...this.env0, ...env, wind: { ...this.env0.wind, ...(env.wind || {}) } };
    this._buildEnv();
  }

  setSensors(opt) {
    this.sensorCfg = resolveSensorConfig(opt);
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
      if (mode === 'hover') this.ctrl.command('front', { heading: this.ctrl._heading(this.state.q) });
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
    if (!it._issued) {
      it._issued = true;
      it._t0 = t;
      c.itemDone = false;
      const pos = this.state.pos;
      switch (it.type) {
        case 'takeoff': c.command('takeoff', { alt: it.alt }); break;
        case 'hover': c.command('hover'); it._hoverPos = [...pos]; break;
        case 'front-transition': c.command('front', { heading: it.heading ?? 0 }); break;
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
          const v = this.state.vel, sp = Math.hypot(v[0], v[1]) || 1;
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
      case 'front-transition': done = c.mode === 'fw'; if (c.mode === 'hover' && el > 1) done = true; break;
      case 'cruise': {
        const p = this.state.pos, s = it._startPos;
        const dist = Math.hypot(p[0] - s[0], p[1] - s[1]);
        if (it.returnHome) done = Math.hypot(p[0], p[1]) < Math.max(60, 4 * (it.speed || 18));
        else done = (it.duration != null && el >= it.duration) || (it.distance != null && dist >= it.distance);
        if (c.mode !== 'fw') done = true;
        break;
      }
      case 'loiter': done = el >= it.duration || c.mode !== 'fw'; break;
      case 'back-transition': done = c.mode === 'hover'; break;
      case 'goto': {
        const p = this.state.pos;
        done = (Math.hypot(p[0] - it.pos[0], p[1] - it.pos[1]) < 1.5 && vNorm(this.state.vel) < 0.6) || el > 60;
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
    if (!this.gustStats) this.gustStats = { n: 0, sumSq: 0, max: 0, altMax: 0, sumSqAlt: 0, yawMax: 0 };
    const g = this.gustStats;
    const e = Math.hypot(p[0] - h[0], p[1] - h[1]);
    const ea = Math.abs(p[2] - h[2]);
    g.n++; g.sumSq += e * e; g.max = Math.max(g.max, e); g.altMax = Math.max(g.altMax, ea); g.sumSqAlt += ea * ea;
  }

  // ------------------------------------------------------------------------------------------ stepping
  stepOnce() {
    if (this.crashed) return;
    const dt = this.opts.dt;
    const s = this.state;
    // environment
    // Dryden's V (T = L/V) is the speed through the frozen turbulence field, i.e. relative to the MEAN wind.
    // Using the total airspeed (which contains the turbulence itself) closes a positive feedback loop: the
    // shaping filters' output scales with 1/T for a given state, so a turbulence peak shortens T, which
    // raises the output, which raises V … (diverged to >100 m/s in a 10 m/s low-altitude hover).
    const h = Math.max(0, -s.pos[2]);
    const U = this.wind.meanAt ? this.wind.meanAt(h) : 0;
    const dTo = ((this.env0.wind.meanDirDeg ?? 0) + 180) * DEG;
    const vRel = Math.hypot(s.vel[0] - U * Math.cos(dTo), s.vel[1] - U * Math.sin(dTo), s.vel[2]);
    this.envNow.windNED = this.wind.sample(s.t, s.pos, Math.max(vRel, 1), dt);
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
        // power history at the control rate (steady-state mean over the last half of the phase)
        pHist: [],
        // ring buffers over the last STEADY_WIN seconds (limit-cycle metrics)
        ring: { N, k: 0, full: false, P: new Float64Array(N), W: Array.from({ length: nR }, () => new Float64Array(N)), S: Array.from({ length: nS }, () => new Float64Array(N)) },
      };
    }
    const c = this.curPhase;
    const e = qToEuler(s.q);
    c.altMin = Math.min(c.altMin, -s.pos[2]); c.altMax = Math.max(c.altMax, -s.pos[2]);
    c.peakPowerW = Math.max(c.peakPowerW, P); c.sumP += P; c.n++;
    c.pHist.push(P);
    c.maxPitch = Math.max(c.maxPitch, Math.abs(e[1])); c.maxRoll = Math.max(c.maxRoll, Math.abs(e[0]));
    // quaternion-based tilt metric (Euler roll/yaw are singular for a nose-up tailsitter): angle of the
    // hover thrust axis (body −z, or +x for a tailsitter) from the vertical
    const up = qRotate(s.q, this.model.vtolType === 'tailsitter' ? [1, 0, 0] : [0, 0, -1]);
    c.maxTiltDev = Math.max(c.maxTiltDev, Math.acos(Math.max(-1, Math.min(1, -up[2]))));
    if (ev.airspeed > 5) c.maxAlpha = Math.max(c.maxAlpha, ev.alphaWing ?? ev.alpha);
    c.vMax = Math.max(c.vMax, ev.airspeed);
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

  /** Phase summary record (pure: does not modify the running phase). */
  _phaseRecord(c) {
    const s = this.state;
    const dur = s.t - c.t0;
    const h = c.pHist;
    const half = h.slice(Math.floor(h.length / 2));
    return {
      name: c.name, t0: c.t0, t1: s.t, duration: dur,
      energyWh: (s.usedJ - c.J0) / 3600, avgPowerW: c.n ? c.sumP / c.n : 0, peakPowerW: c.peakPowerW,
      steadyPowerW: half.length ? half.reduce((a, b) => a + b, 0) / half.length : null,
      distance: Math.hypot(s.pos[0] - c.pos0[0], s.pos[1] - c.pos0[1]),
      altStart: c.alt0, altEnd: -s.pos[2], altMin: c.altMin, altMax: c.altMax, altLoss: c.alt0 - c.altMin, altGain: c.altMax - c.alt0,
      maxPitchDeg: c.maxPitch / DEG, maxRollDeg: c.maxRoll / DEG, maxTiltDeg: c.maxTiltDev / DEG, maxAlphaDeg: c.maxAlpha > -1e8 ? c.maxAlpha / DEG : null, vMax: c.vMax,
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
      front: front && { duration: front.duration, distance: front.distance, energyWh: front.energyWh, peakPowerW: front.peakPowerW, altLoss: front.altLoss, altGain: front.altGain, maxAlphaDeg: front.maxAlphaDeg },
      back: back && { duration: back.duration, distance: back.distance, energyWh: back.energyWh, peakPowerW: back.peakPowerW, altLoss: back.altLoss, altGain: back.altGain },
      cruiseAvgPowerW: wavg(cruise),
      hoverAvgPowerW: wavg(hover),
      cruiseSteadyPowerW: mainCruise ? mainCruise.steadyPowerW : null,
      hoverSteadyPowerW: firstHover ? firstHover.steadyPowerW : null,
      cruiseSteady: mainCruise ? mainCruise.steady : null,
      hoverSteady: firstHover ? firstHover.steady : null,
      touchdownVz: this.touchdownVz, touchdown: this.touchdown, touchdownWorst: this.touchdownWorst,
      maxNz: this.maxNz, minNz: this.minNz,
      maxNzAir: this.maxNzAir, minNzAir: this.minNzAir, maxLoadG: this.maxLoadG,
      gustHold: g ? { rmsM: Math.sqrt(g.sumSq / g.n), maxM: g.max, altMaxM: g.altMax, altRmsM: Math.sqrt(g.sumSqAlt / g.n) } : null,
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
