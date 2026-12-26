// Minimal MAVLink ground-station / companion client over UDP (Node only): watch PX4's state, set parameters, upload a
// mission (and geofence), arm, switch to mission mode. Talks to PX4 SITL's onboard-API link (PX4 sends from UDP 14580 +
// instance to 14540 + instance, where this client listens). For interactive work QGroundControl connects to the
// regular GCS link (14550) at the same time.

import dgram from 'node:dgram';
import { MavEncoder, MavParser, MAV, PX4_MODE, px4CustomMode } from './mavlink.js';

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

export class MavClient {
  constructor({ port = 14540, remotePort = 14580, host = '127.0.0.1', sysid = 255, compid = 190, log = () => {} } = {}) {
    this.opts = { port, remotePort, host };
    this.enc = new MavEncoder({ sysid, compid });
    this.parser = new MavParser();
    this.log = log;
    this.state = { heartbeat: null, armed: false, customMode: 0, vtolState: 0, landedState: 0, missionSeq: -1, reached: [], statustext: [], params: {}, home: null, globalPos: null };
    this._handlers = new Set();
    this.target = { sysid: 1, compid: 1 };
  }

  open() {
    return new Promise((resolve, reject) => {
      this.sock = dgram.createSocket('udp4');
      this.sock.on('error', reject);
      this.sock.on('message', (buf, rinfo) => {
        if (!this.remote) this.remote = { address: rinfo.address, port: rinfo.port };
        for (const m of this.parser.push(buf)) this._onMsg(m);
      });
      this.sock.bind(this.opts.port, '0.0.0.0', () => {
        this._hb = setInterval(() => this.send('HEARTBEAT', { type: MAV.TYPE_GCS, autopilot: MAV.AUTOPILOT_INVALID, base_mode: 0, custom_mode: 0, system_status: 4, mavlink_version: 3 }), 1000);
        resolve();
      });
    });
  }

  close() { clearInterval(this._hb); if (this.sock) this.sock.close(); }

  send(name, msg) {
    const r = this.remote || { address: this.opts.host, port: this.opts.remotePort };
    this.sock.send(this.enc.encode(name, msg), r.port, r.address);
  }

  _onMsg(m) {
    const s = this.state, x = m.msg;
    switch (m.name) {
      case 'HEARTBEAT':
        if (x.autopilot === MAV.AUTOPILOT_PX4) {
          s.heartbeat = x; s.armed = (x.base_mode & MAV.MODE_FLAG_SAFETY_ARMED) !== 0; s.customMode = x.custom_mode;
          this.target = { sysid: m.sysid, compid: m.compid };
        }
        break;
      case 'EXTENDED_SYS_STATE': s.vtolState = x.vtol_state; s.landedState = x.landed_state; break;
      case 'MISSION_CURRENT': s.missionSeq = x.seq; break;
      case 'MISSION_ITEM_REACHED': if (s.reached[s.reached.length - 1] !== x.seq) s.reached.push(x.seq); break;
      case 'STATUSTEXT': s.statustext.push(x.text); this.log(`PX4: ${x.text}`); break;
      case 'PARAM_VALUE': s.params[x.param_id] = x.param_value; break;
      case 'HOME_POSITION': s.home = x; break;
      case 'GLOBAL_POSITION_INT': s.globalPos = x; break;
      default: break;
    }
    for (const h of [...this._handlers]) h(m);
  }

  /** Resolve with the first message for which fn(m) is truthy, or null on timeout. */
  waitFor(fn, timeoutMs = 5000) {
    return new Promise((resolve) => {
      const h = (m) => { if (fn(m)) { this._handlers.delete(h); clearTimeout(to); resolve(m); } };
      const to = setTimeout(() => { this._handlers.delete(h); resolve(null); }, timeoutMs);
      this._handlers.add(h);
    });
  }

  async waitHeartbeat(timeoutMs = 60000) {
    if (this.state.heartbeat) return true;
    return !!(await this.waitFor((m) => m.name === 'HEARTBEAT' && m.msg.autopilot === MAV.AUTOPILOT_PX4, timeoutMs));
  }

  async setParam(id, value, { int = Number.isInteger(value), retries = 3 } = {}) {
    for (let k = 0; k < retries; k++) {
      // PX4 transmits integer parameters bit-cast into the float field (MAV_PARAM_TYPE_INT32 = 6, REAL32 = 9)
      const pv = int ? new Float32Array(new Int32Array([value]).buffer)[0] : value;
      this.send('PARAM_SET', { target_system: this.target.sysid, target_component: this.target.compid, param_id: id, param_value: pv, param_type: int ? 6 : 9 });
      const r = await this.waitFor((m) => m.name === 'PARAM_VALUE' && m.msg.param_id === id, 1500);
      if (r) return true;
    }
    return false;
  }

  /** COMMAND_LONG with ack; resolves with the MAV_RESULT (or null on timeout). */
  async command(cmd, p = [], { retries = 3, timeoutMs = 1500 } = {}) {
    for (let k = 0; k < retries; k++) {
      this.send('COMMAND_LONG', {
        target_system: this.target.sysid, target_component: this.target.compid, command: cmd, confirmation: k,
        param1: p[0] ?? 0, param2: p[1] ?? 0, param3: p[2] ?? 0, param4: p[3] ?? 0, param5: p[4] ?? 0, param6: p[5] ?? 0, param7: p[6] ?? 0,
      });
      const r = await this.waitFor((m) => m.name === 'COMMAND_ACK' && m.msg.command === cmd, timeoutMs);
      if (r) return r.msg.result;
    }
    return null;
  }

  arm(force = false) { return this.command(MAV.CMD_COMPONENT_ARM_DISARM, [1, force ? 21196 : 0]); }
  disarm(force = false) { return this.command(MAV.CMD_COMPONENT_ARM_DISARM, [0, force ? 21196 : 0]); }
  setMode(main, sub = 0) { return this.command(MAV.CMD_DO_SET_MODE, [MAV.MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub]); }
  missionMode() { return this.setMode(PX4_MODE.AUTO, PX4_MODE.AUTO_MISSION); }
  startMission() { return this.command(MAV.CMD_MISSION_START, [0, 0]); }

  /**
   * Upload mission items: [{ command, frame?, param1..4?, lat, lon, alt, autocontinue? }] (lat/lon in degrees).
   * missionType 0 = mission, 1 = geofence, 2 = rally. Resolves with the MISSION_ACK type (0 = accepted) or null.
   */
  async uploadMission(items, missionType = MAV.MISSION_TYPE_MISSION, timeoutMs = 10000) {
    const t = this.target;
    const done = this.waitFor((m) => m.name === 'MISSION_ACK' && m.msg.mission_type === missionType, timeoutMs);
    const onReq = (m) => {
      if ((m.name !== 'MISSION_REQUEST_INT' && m.name !== 'MISSION_REQUEST') || m.msg.mission_type !== missionType) return;
      const seq = m.msg.seq, it = items[seq];
      if (!it) return;
      this.send('MISSION_ITEM_INT', {
        target_system: t.sysid, target_component: t.compid, seq, frame: it.frame ?? MAV.FRAME_GLOBAL_RELATIVE_ALT_INT,
        command: it.command, current: seq === 0 ? 1 : 0, autocontinue: it.autocontinue ?? 1,
        param1: it.param1 ?? 0, param2: it.param2 ?? 0, param3: it.param3 ?? 0, param4: it.param4 ?? NaN,
        x: Math.round((it.lat ?? 0) * 1e7), y: Math.round((it.lon ?? 0) * 1e7), z: it.alt ?? 0, mission_type: missionType,
      });
    };
    this._handlers.add(onReq);
    this.send('MISSION_COUNT', { target_system: t.sysid, target_component: t.compid, count: items.length, mission_type: missionType });
    const ack = await done;
    this._handlers.delete(onReq);
    return ack ? ack.msg.type : null;
  }

  isMissionMode() { return this.state.customMode === px4CustomMode(PX4_MODE.AUTO, PX4_MODE.AUTO_MISSION); }

  /** Poll until fn(state) or timeout (ms). */
  async until(fn, timeoutMs = 60000, everyMs = 100) {
    const t0 = Date.now();
    while (Date.now() - t0 < timeoutMs) { if (fn(this.state)) return true; await sleep(everyMs); }
    return false;
  }
}
