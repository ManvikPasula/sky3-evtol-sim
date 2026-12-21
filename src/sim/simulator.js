// Simulator: fixed-step physics (500 Hz RK4) + flight controller (250 Hz) + environment + mission
// sequencing + telemetry. Runs identically in Node (tests, trade study) and the browser (UI).

import { G0, DEG, qFromEuler, qToEuler, vNorm, qRotate } from '../core/math.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { createWindModel } from '../core/wind.js';
import { createPhysics } from '../physics/model.js';
import { createBattery } from '../physics/battery.js';
import { FlightController } from '../control/controller.js';
import { buildMission, MissionSequencer } from './mission.js';

export const DEFAULT_ENV = {
  tempC: 15, elevation: 0,
  wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'auto', gusts: [] },
};

const PHASE_OF_MODE = { ground: 'ground', spinup: 'takeoff', takeoff: 'takeoff', hover: 'hover', front: 'front', fw: 'cruise', back: 'back', land: 'land', landed: 'landed' };

export class Simulator {
  constructor(model, opts = {}) {
    this.model = model;
    this.opts = { dt: 0.002, ctrlEvery: 2, logHz: 50, seed: 1, missionType: 'transition-test', missionOpts: {}, ...opts };
    this.env0 = { ...DEFAULT_ENV, ...(opts.env || {}), wind: { ...DEFAULT_ENV.wind, ...((opts.env || {}).wind || {}) } };
    this.physics = createPhysics(model);
    this.ctrl = new FlightController(model, this.physics);
    this.reset();
  }

  setEnvironment(env) {
    this.env0 = { ...this.env0, ...env, wind: { ...this.env0.wind, ...(env.wind || {}) } };
    this._buildEnv();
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
    this.touchdownVz = null;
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
      if (mode === 'hover') this.ctrl.command('front', { heading: qToEuler(this.state.q)[2] });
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
  _sensors(ev) {
    const s = this.state;
    return {
      t: s.t, pos: s.pos, vel: s.vel, q: s.q, omega: s.omega, omegaDot: ev.omegaDot,
      specificForce: ev.specificForce, airVelBody: ev.airVelBody, airspeed: ev.airspeed,
      rotorW: s.rotorW, servo: s.servo, rho: this.envNow.rho, windNED: this.envNow.windNED,
      rotors: ev.rotors, rotorStates: ev.rotorStates, gear: ev.gear, Vbatt: ev.Vbatt, vDotNED: ev.vDotNED,
    };
  }

  stepOnce() {
    if (this.crashed) return;
    const dt = this.opts.dt;
    const s = this.state;
    // environment
    const airspeedGuess = this.lastEval ? this.lastEval.airspeed : 0;
    this.envNow.windNED = this.wind.sample(s.t, s.pos, Math.max(airspeedGuess, 1), dt);
    this.envNow.rho = atmosphereFromSurfaceTemp(this.env0.tempC, this.env0.elevation, Math.max(0, -s.pos[2])).rho;

    if (this.stepCount % this.opts.ctrlEvery === 0) {
      const ev = this.physics.evaluate(s, this.cmd, this.envNow);
      this.lastEval = ev;
      const sensors = this._sensors(ev);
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
    const touching = ev.gear && ev.gear.touching;
    const vmag = vNorm(s.vel);
    if (touching) {
      if (this.touchdownVz == null && this.ctrl.mode === 'land') this.touchdownVz = s.vel[2];
      // impact: fast ground contact outside landing, or excessive speed
      if (vmag > 4.5 || (this.ctrl.mode !== 'land' && this.ctrl.mode !== 'landed' && this.ctrl.mode !== 'ground' && this.ctrl.mode !== 'spinup' && this.ctrl.mode !== 'takeoff' && vmag > 2.5)) {
        this.crashed = true; this.crashReason = `ground impact at ${vmag.toFixed(1)} m/s in mode ${this.ctrl.mode}`;
      }
    }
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
      if (this.curPhase) this._closePhase();
      this.curPhase = { name, t0: s.t, J0: s.usedJ, Ah0: s.usedAh, pos0: [...s.pos], alt0: -s.pos[2], altMin: -s.pos[2], altMax: -s.pos[2], peakPowerW: 0, sumP: 0, n: 0, maxPitch: 0, maxRoll: 0, maxAlpha: -1e9, vMax: 0 };
    }
    const c = this.curPhase;
    const e = qToEuler(s.q);
    c.altMin = Math.min(c.altMin, -s.pos[2]); c.altMax = Math.max(c.altMax, -s.pos[2]);
    c.peakPowerW = Math.max(c.peakPowerW, P); c.sumP += P; c.n++;
    c.maxPitch = Math.max(c.maxPitch, Math.abs(e[1])); c.maxRoll = Math.max(c.maxRoll, Math.abs(e[0]));
    if (ev.airspeed > 5) c.maxAlpha = Math.max(c.maxAlpha, ev.alphaWing ?? ev.alpha);
    c.vMax = Math.max(c.vMax, ev.airspeed);
    if (!['ground', 'landed'].includes(name)) { this.maxNz = Math.max(this.maxNz, ev.nz); this.minNz = Math.min(this.minNz, ev.nz); }
  }

  _closePhase() {
    const c = this.curPhase, s = this.state;
    const dur = s.t - c.t0;
    this.phases.push({
      name: c.name, t0: c.t0, t1: s.t, duration: dur,
      energyWh: (s.usedJ - c.J0) / 3600, avgPowerW: c.n ? c.sumP / c.n : 0, peakPowerW: c.peakPowerW,
      distance: Math.hypot(s.pos[0] - c.pos0[0], s.pos[1] - c.pos0[1]),
      altStart: c.alt0, altEnd: -s.pos[2], altMin: c.altMin, altMax: c.altMax, altLoss: c.alt0 - c.altMin, altGain: c.altMax - c.alt0,
      maxPitchDeg: c.maxPitch / DEG, maxRollDeg: c.maxRoll / DEG, maxAlphaDeg: c.maxAlpha > -1e8 ? c.maxAlpha / DEG : null, vMax: c.vMax,
    });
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

  summary() {
    if (this.curPhase) { this._closePhase(); this.curPhase = null; }
    const ph = this.phases;
    const find = (n) => ph.filter((p) => p.name === n);
    const front = find('front')[0] || null, back = find('back')[0] || null;
    const cruise = find('cruise');
    const hover = find('hover');
    const totalWh = this.state.usedJ / 3600;
    const g = this.gustStats;
    return {
      model: this.model.id, crashed: this.crashed, crashReason: this.crashReason, finished: this.finished,
      simTime: this.state.t, totalWh, phases: ph,
      front: front && { duration: front.duration, distance: front.distance, energyWh: front.energyWh, peakPowerW: front.peakPowerW, altLoss: front.altLoss, altGain: front.altGain, maxAlphaDeg: front.maxAlphaDeg },
      back: back && { duration: back.duration, distance: back.distance, energyWh: back.energyWh, peakPowerW: back.peakPowerW, altLoss: back.altLoss, altGain: back.altGain },
      cruiseAvgPowerW: cruise.length ? cruise.reduce((a, p) => a + p.avgPowerW * p.duration, 0) / Math.max(1e-6, cruise.reduce((a, p) => a + p.duration, 0)) : null,
      hoverAvgPowerW: hover.length ? hover.reduce((a, p) => a + p.avgPowerW * p.duration, 0) / Math.max(1e-6, hover.reduce((a, p) => a + p.duration, 0)) : null,
      touchdownVz: this.touchdownVz, maxNz: this.maxNz, minNz: this.minNz,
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
