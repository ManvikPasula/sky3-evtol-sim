// PX4 SITL bridge (Node only): the sky3 simulator as a lockstep MAVLink HIL simulator for PX4's simulator_mavlink,
// the same interface jMAVSim and Gazebo Classic use.
//
// PX4 (simulator_mavlink) connects as a TCP client to port 4560 + instance; this bridge is the server. Every control tick
// (250 Hz by default) it sends HIL_SENSOR (IMU every tick; mag / baro / airspeed when those sensors updated), HIL_GPS on
// GNSS releases, DISTANCE_SENSOR when a rangefinder is enabled, and HIL_STATE_QUATERNION ground truth at `truthHz`. PX4
// sets its clock from HIL_SENSOR.time_usec (lockstep), runs its estimator / controllers / allocation, and answers with
// HIL_ACTUATOR_CONTROLS; once the first one has arrived the bridge waits for the answer to each tick before integrating
// the plant to the next tick, so the co-simulation is deterministic in simulated time and runs as fast as PX4 and the
// plant can go (`speed` = 0) or paced to a real-time factor (`speed` = 1 real time, 2 twice as fast, …).
//
// The actuator command for the interval [t_k, t_k+1) is the one PX4 computed from the sensors at t_k (no extra delay).
// Before the first actuator message (PX4 booting) the bridge streams sensors in real time with the vehicle at rest.

import net from 'node:net';
import { MavEncoder, MavParser, MAV } from './mavlink.js';
import { actuatorsToCommand, px4FrameTransform } from './airframe.js';
import { qMul, qRotate, vNorm } from '../core/math.js';

const S2 = Math.SQRT1_2;

export class Px4SitlBridge {
  /**
   * @param {import('../sim/simulator.js').Simulator} sim  constructed with { control: 'external', sensorSuite: … }
   * @param {object} cfg   px4Config(model)
   * @param {{port?:number, host?:string, speed?:number, truthHz?:number, actuatorTimeoutMs?:number, log?:(s:string)=>void,
   *          onTick?:(sim, pkt, cmd)=>void}} [opts]
   */
  constructor(sim, cfg, opts = {}) {
    if (!sim.external || !sim.suite) throw new Error('Px4SitlBridge: the simulator needs control: "external" and a sensorSuite');
    this.sim = sim;
    this.model = sim.model;
    this.cfg = cfg;
    this.opts = { port: 4560, host: '127.0.0.1', speed: 1, truthHz: 50, actuatorTimeoutMs: 5000, maxTimeouts: 3, ...opts };
    this.log = this.opts.log || (() => {});
    this.fr = px4FrameTransform(this.model);
    // q_wb(px4) = q_wb(sim) ⊗ q(sim body ← px4 body)
    this.qFrame = this.fr.name === 'tailsitter-mc' ? [S2, 0, -S2, 0] : null;
    this.enc = new MavEncoder({ sysid: 1, compid: 51 });
    this.parser = new MavParser();
    this.socket = null;
    this.server = null;
    this.actQueue = [];
    this._waiter = null;
    this.gotActuators = false;
    this.armed = false;
    this.lastControls = new Array(16).fill(0);
    this.stats = { ticks: 0, actuatorMsgs: 0, timeouts: 0, wallStart: 0, simStart: 0, statustext: [] };
    this.t0usec = 4000;   // PX4's clock must not start at 0
    this._nextTruth = 0;
    this.stopped = false;
  }

  /**
   * Listen and resolve once PX4 has connected (or the bridge is closed first). `this.listening` resolves as soon as the
   * port is bound and rejects if it cannot be (e.g. EADDRINUSE), so a launcher can bind before starting PX4.
   */
  listen() {
    let bound, failed;
    this.listening = new Promise((res, rej) => { bound = res; failed = rej; });
    this.listening.catch(() => {});
    return new Promise((resolve, reject) => {
      this._connectDone = resolve;
      this.server = net.createServer((sock) => {
        if (this.socket) { sock.destroy(); return; }
        sock.setNoDelay(true);
        this.socket = sock;
        this.log(`PX4 connected from ${sock.remoteAddress}:${sock.remotePort}`);
        sock.on('data', (d) => this._onData(d));
        sock.on('close', () => { this.log('PX4 disconnected'); this.socket = null; this.stopped = true; this._wake(); });
        sock.on('error', (e) => this.log(`socket error: ${e.message}`));
        resolve();
      });
      this.server.on('error', (e) => { failed(e); reject(e); });
      this.server.listen(this.opts.port, this.opts.host, () => { bound(); this.log(`waiting for PX4 on tcp://${this.opts.host}:${this.opts.port}`); });
    });
  }

  close() {
    this.stopped = true;
    this._wake();
    if (this._connectDone) { this._connectDone(); this._connectDone = null; }
    if (this.socket) this.socket.destroy();
    if (this.server) this.server.close();
  }

  _onData(d) {
    for (const m of this.parser.push(d)) {
      if (m.name === 'HIL_ACTUATOR_CONTROLS') {
        this.stats.actuatorMsgs++;
        this.gotActuators = true;
        this.armed = (m.msg.mode & MAV.MODE_FLAG_SAFETY_ARMED) !== 0;
        this.actQueue.push(m.msg);
        if (this._fresh(m.msg)) this._wake();
      } else if (m.name === 'STATUSTEXT') {
        this.stats.statustext.push({ t: this.sim.state.t, text: m.msg.text });
        this.log(`PX4: ${m.msg.text}`);
      }
    }
  }

  _wake() { if (this._waiter) { const w = this._waiter; this._waiter = null; w(); } }

  _send(name, msg) { if (this.socket) this.socket.write(this.enc.encode(name, msg)); }

  _usec(t) { return Math.round(t * 1e6) + this.t0usec; }

  // In lockstep PX4 stamps HIL_ACTUATOR_CONTROLS with the time_usec of the HIL_SENSOR it answers (measured on v1.18:
  // 7484 of 7485 replies exact), so a reply older than the last sensor packet is stale (late, or a duplicate) and must
  // not be paired with the current tick
  _fresh(msg) { return this.lastSentUsec == null || Number(msg.time_usec) >= this.lastSentUsec; }

  _sendSensors(pkt) {
    const t = this.sim.state.t, imu = pkt.imu, P = this.fr.toPx4;
    let fields = 0;
    const m = { time_usec: this._usec(t), id: 0 };
    if (imu) {
      const a = P(imu.accel), g = P(imu.gyro);
      m.xacc = a[0]; m.yacc = a[1]; m.zacc = a[2]; m.xgyro = g[0]; m.ygyro = g[1]; m.zgyro = g[2];
      fields |= MAV.HIL_ACCEL | MAV.HIL_GYRO;
    }
    if (pkt.mag) { const b = P(pkt.mag.field); m.xmag = b[0]; m.ymag = b[1]; m.zmag = b[2]; fields |= MAV.HIL_MAG; }
    if (pkt.baro) {
      m.abs_pressure = pkt.baro.pressurePa / 100; m.pressure_alt = pkt.baro.pressureAltM; m.temperature = pkt.baro.tempC;
      fields |= MAV.HIL_BARO;
    }
    if (pkt.airspeed) { m.diff_pressure = pkt.airspeed.diffPressurePa / 100; fields |= MAV.HIL_DIFF_PRESS; }
    m.fields_updated = fields;
    if (fields) { this._send('HIL_SENSOR', m); this.lastSentUsec = m.time_usec; }
    const g = pkt.gnss;
    if (g) {
      const v = g.velNED, gs = Math.hypot(v[0], v[1]);
      this._send('HIL_GPS', {
        time_usec: this._usec(t), lat: Math.round(g.lat * 1e7), lon: Math.round(g.lon * 1e7), alt: Math.round(g.alt * 1000),
        eph: Math.round(g.eph * 100), epv: Math.round(g.epv * 100), vel: Math.round(gs * 100),
        vn: Math.round(v[0] * 100), ve: Math.round(v[1] * 100), vd: Math.round(v[2] * 100),
        cog: Number.isFinite(g.cogDeg) ? Math.round(g.cogDeg * 100) : 65535, fix_type: g.fixType, satellites_visible: g.satellites, id: 0, yaw: 0,
      });
    }
    const r = pkt.range;
    if (r) {
      this._send('DISTANCE_SENSOR', {
        time_boot_ms: Math.round(t * 1000), min_distance: Math.round(r.minM * 100), max_distance: Math.round(r.maxM * 100),
        current_distance: r.valid ? Math.round(r.distance * 100) : Math.round(r.maxM * 100) + 1, type: MAV.DISTANCE_SENSOR_LASER,
        id: 0, orientation: MAV.SENSOR_ROTATION_PITCH_270, covariance: 0, signal_quality: r.valid ? 100 : 0,
      });
    }
    if (t + 1e-9 >= this._nextTruth) { this._nextTruth = t + 1 / this.opts.truthHz; this._sendTruth(); }
  }

  _sendTruth() {
    const s = this.sim.state, ev = this.sim.lastEval, geo = this.sim.suite.geo;
    const lla = geo.toLla(s.pos);
    const q = this.qFrame ? qMul(s.q, this.qFrame) : s.q;
    const w = this.fr.toPx4(s.omega);
    const f = ev ? this.fr.toPx4(ev.specificForce) : [0, 0, -9.80665];
    this._send('HIL_STATE_QUATERNION', {
      time_usec: this._usec(s.t), attitude_quaternion: q, rollspeed: w[0], pitchspeed: w[1], yawspeed: w[2],
      lat: Math.round(lla.lat * 1e7), lon: Math.round(lla.lon * 1e7), alt: Math.round(lla.alt * 1000),
      vx: Math.round(s.vel[0] * 100), vy: Math.round(s.vel[1] * 100), vz: Math.round(s.vel[2] * 100),
      ind_airspeed: Math.round((ev ? ev.airspeed : 0) * Math.sqrt((this.sim.envNow.rho || 1.225) / 1.225) * 100),
      true_airspeed: Math.round((ev ? ev.airspeed : 0) * 100),
      xacc: Math.round(f[0] / 9.80665 * 1000), yacc: Math.round(f[1] / 9.80665 * 1000), zacc: Math.round(f[2] / 9.80665 * 1000),
    });
  }

  _waitActuators(timeoutMs) {
    if (this.actQueue.some((a) => this._fresh(a)) || this.stopped) return Promise.resolve(true);
    return new Promise((resolve) => {
      const to = setTimeout(() => { this._waiter = null; resolve(false); }, timeoutMs);
      this._waiter = () => { clearTimeout(to); resolve(true); };
    });
  }

  _commandFromQueue() {
    // newest reply to the current tick; stale replies are dropped (on a timeout the previous controls are held)
    const fresh = this.actQueue.filter((a) => this._fresh(a));
    if (fresh.length) this.lastControls = fresh[fresh.length - 1].controls;
    else if (this.actQueue.length) this.stats.staleDropped = (this.stats.staleDropped || 0) + this.actQueue.length;
    this.actQueue.length = 0;
    return actuatorsToCommand(this.cfg, this.model, this.lastControls, this.armed, this.armed ? this.sim.state.servo : null);
  }

  /**
   * Run the co-simulation until `duration` simulated seconds, `until(sim)` returns true, the vehicle crashes or PX4
   * disconnects. Resolves with the bridge statistics.
   */
  async run({ duration = Infinity, until = null } = {}) {
    const sim = this.sim, speed = this.opts.speed;
    this.stats.wallStart = Date.now();
    this.stats.simStart = sim.state.t;
    let lastYield = Date.now();
    while (!this.stopped && sim.state.t < duration && !sim.crashed && !(until && until(sim))) {
      const pkt = sim.beginControlTick();
      if (!pkt) break;
      this._sendSensors(pkt);
      if (this.gotActuators) {
        const ok = await this._waitActuators(this.opts.actuatorTimeoutMs);
        if (!ok) {
          this.stats.timeouts++; this._consecTimeouts = (this._consecTimeouts || 0) + 1;
          this.log(`no HIL_ACTUATOR_CONTROLS within ${this.opts.actuatorTimeoutMs} ms at t=${sim.state.t.toFixed(3)} s`);
          if (this._consecTimeouts >= this.opts.maxTimeouts) {
            this.stats.aborted = `PX4 stalled: ${this._consecTimeouts} consecutive actuator timeouts`;
            this.log(this.stats.aborted); break;
          }
        } else this._consecTimeouts = 0;
      }
      const cmd = this._commandFromQueue();
      sim.endControlTick(cmd);
      this.stats.ticks++;
      if (this.opts.onTick) this.opts.onTick(sim, pkt, cmd);
      // pacing: real time before PX4's first actuator output (boot), the requested factor afterwards
      const factor = this.gotActuators ? speed : 1;
      if (factor > 0) {
        const ahead = (sim.state.t - this.stats.simStart) / factor * 1000 - (Date.now() - this.stats.wallStart);
        if (ahead > 1) await sleep(ahead);
      } else if (Date.now() - lastYield > 50) { lastYield = Date.now(); await sleep(0); }
      if (!this.gotActuators && factor <= 0) await sleep(0);
    }
    this.stats.wallS = (Date.now() - this.stats.wallStart) / 1000;
    this.stats.simS = sim.state.t - this.stats.simStart;
    this.stats.crashed = sim.crashed;
    this.stats.crashReason = sim.crashReason;
    return this.stats;
  }
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/** Distance and speed of the vehicle (truth) for progress printing. */
export function truthSummary(sim) {
  const s = sim.state;
  return { t: s.t, alt: -s.pos[2], n: s.pos[0], e: s.pos[1], speed: vNorm(s.vel), airspeed: sim.lastEval ? sim.lastEval.airspeed : 0, mode: sim.flightMode, up: qRotate(s.q, [0, 0, -1])[2] };
}
