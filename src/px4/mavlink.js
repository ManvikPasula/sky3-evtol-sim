// Minimal MAVLink v2 codec (no dependencies; Node and browser): encode messages from plain objects, parse a byte
// stream into messages. Message layouts come from mavlinkDefs.js (generated from pymavlink). Parses v1 frames too.
// No signing (PX4 SITL does not require it).

import { MAVLINK_MESSAGES } from './mavlinkDefs.js';

const SIZES = { uint8_t: 1, int8_t: 1, char: 1, uint16_t: 2, int16_t: 2, uint32_t: 4, int32_t: 4, float: 4, uint64_t: 8, int64_t: 8, double: 8 };

export const MSG = {};           // name → { id, crcExtra, fields, len, name }
export const MSG_BY_ID = new Map();
for (const [name, [id, crcExtra, fields]] of Object.entries(MAVLINK_MESSAGES)) {
  let off = 0;
  const fl = fields.map(([f, type, n]) => { const r = { name: f, type, n, off, size: SIZES[type] }; off += SIZES[type] * Math.max(1, n); return r; });
  const def = { name, id, crcExtra, fields: fl, len: off };
  MSG[name] = def;
  MSG_BY_ID.set(id, def);
}

/** CRC-16/MCRF4XX (X.25) accumulate. */
export function crcAccumulate(b, crc) {
  let tmp = b ^ (crc & 0xff);
  tmp = (tmp ^ (tmp << 4)) & 0xff;
  return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff;
}
export function crc16(bytes, start, end, crc = 0xffff) {
  for (let i = start; i < end; i++) crc = crcAccumulate(bytes[i], crc);
  return crc;
}

function writeField(dv, off, type, v) {
  switch (type) {
    case 'uint8_t': dv.setUint8(off, v & 0xff); break;
    case 'int8_t': dv.setInt8(off, v); break;
    case 'char': dv.setUint8(off, v); break;
    case 'uint16_t': dv.setUint16(off, v & 0xffff, true); break;
    case 'int16_t': dv.setInt16(off, v, true); break;
    case 'uint32_t': dv.setUint32(off, v >>> 0, true); break;
    case 'int32_t': dv.setInt32(off, v | 0, true); break;
    case 'float': dv.setFloat32(off, v, true); break;
    case 'double': dv.setFloat64(off, v, true); break;
    case 'uint64_t': dv.setBigUint64(off, BigInt.asUintN(64, BigInt(typeof v === 'bigint' ? v : Math.round(v))), true); break;
    case 'int64_t': dv.setBigInt64(off, BigInt.asIntN(64, BigInt(typeof v === 'bigint' ? v : Math.round(v))), true); break;
    default: throw new Error(`mavlink: unknown type ${type}`);
  }
}
function readField(dv, off, type) {
  switch (type) {
    case 'uint8_t': case 'char': return dv.getUint8(off);
    case 'int8_t': return dv.getInt8(off);
    case 'uint16_t': return dv.getUint16(off, true);
    case 'int16_t': return dv.getInt16(off, true);
    case 'uint32_t': return dv.getUint32(off, true);
    case 'int32_t': return dv.getInt32(off, true);
    case 'float': return dv.getFloat32(off, true);
    case 'double': return dv.getFloat64(off, true);
    case 'uint64_t': return Number(dv.getBigUint64(off, true));
    case 'int64_t': return Number(dv.getBigInt64(off, true));
    default: throw new Error(`mavlink: unknown type ${type}`);
  }
}

const clampInt = (v, type) => {
  if (type === 'float' || type === 'double' || type.endsWith('64_t')) return v;
  const lim = { uint8_t: [0, 255], int8_t: [-128, 127], char: [0, 255], uint16_t: [0, 65535], int16_t: [-32768, 32767], uint32_t: [0, 4294967295], int32_t: [-2147483648, 2147483647] }[type];
  const r = Math.round(Number(v) || 0);
  return r < lim[0] ? lim[0] : r > lim[1] ? lim[1] : r;
};

/** Encode the payload of message `name` from object `obj` (missing fields = 0; char arrays from strings). */
export function encodePayload(name, obj = {}) {
  const def = MSG[name];
  if (!def) throw new Error(`mavlink: unknown message ${name}`);
  const buf = new Uint8Array(def.len), dv = new DataView(buf.buffer);
  for (const f of def.fields) {
    const v = obj[f.name];
    if (f.n > 0) {
      if (f.type === 'char') {
        const s = typeof v === 'string' ? v : '';
        for (let i = 0; i < Math.min(f.n, s.length); i++) buf[f.off + i] = s.charCodeAt(i) & 0xff;
      } else {
        const a = v || [];
        for (let i = 0; i < f.n; i++) writeField(dv, f.off + i * f.size, f.type, clampInt(a[i] ?? 0, f.type));
      }
    } else writeField(dv, f.off, f.type, clampInt(v ?? 0, f.type));
  }
  return buf;
}

/** Decode a payload (possibly zero-truncated, v2) into an object. */
export function decodePayload(def, payload) {
  const buf = new Uint8Array(def.len);
  buf.set(payload.subarray(0, Math.min(payload.length, def.len)));
  const dv = new DataView(buf.buffer), o = {};
  for (const f of def.fields) {
    if (f.n > 0) {
      if (f.type === 'char') {
        let s = '';
        for (let i = 0; i < f.n; i++) { const c = buf[f.off + i]; if (!c) break; s += String.fromCharCode(c); }
        o[f.name] = s;
      } else {
        const a = new Array(f.n);
        for (let i = 0; i < f.n; i++) a[i] = readField(dv, f.off + i * f.size, f.type);
        o[f.name] = a;
      }
    } else o[f.name] = readField(dv, f.off, f.type);
  }
  return o;
}

/** Stateful MAVLink v2 frame encoder (one per link: keeps the sequence number). */
export class MavEncoder {
  constructor({ sysid = 1, compid = 1 } = {}) { this.sysid = sysid; this.compid = compid; this.seq = 0; }
  encode(name, obj) {
    const def = MSG[name];
    let p = encodePayload(name, obj);
    let n = p.length;
    while (n > 1 && p[n - 1] === 0) n--;           // v2 payload zero truncation (at least 1 byte)
    p = p.subarray(0, n);
    const f = new Uint8Array(10 + n + 2);
    f[0] = 0xfd; f[1] = n; f[2] = 0; f[3] = 0; f[4] = this.seq; f[5] = this.sysid; f[6] = this.compid;
    f[7] = def.id & 0xff; f[8] = (def.id >> 8) & 0xff; f[9] = (def.id >> 16) & 0xff;
    f.set(p, 10);
    let crc = crc16(f, 1, 10 + n);
    crc = crcAccumulate(def.crcExtra, crc);
    f[10 + n] = crc & 0xff; f[11 + n] = crc >> 8;
    this.seq = (this.seq + 1) & 0xff;
    return f;
  }
}

/**
 * Incremental parser: push(bytes) → array of { name, id, sysid, compid, seq, msg }. Frames of unknown messages are
 * skipped (counted in `unknown`); bad CRCs are counted in `crcErrors` and resynchronised on the next start byte.
 */
export class MavParser {
  constructor() { this.buf = new Uint8Array(0); this.crcErrors = 0; this.unknown = 0; this.received = 0; }
  push(chunk) {
    const c = chunk instanceof Uint8Array ? chunk : new Uint8Array(chunk);
    const b = new Uint8Array(this.buf.length + c.length);
    b.set(this.buf); b.set(c, this.buf.length);
    const out = [];
    let i = 0;
    while (i < b.length) {
      const stx = b[i];
      if (stx !== 0xfd && stx !== 0xfe) { i++; continue; }
      const v2 = stx === 0xfd, hl = v2 ? 10 : 6;
      if (b.length - i < hl) break;
      const len = b[i + 1];
      const sigLen = v2 && (b[i + 2] & 0x01) ? 13 : 0;
      const total = hl + len + 2 + sigLen;
      if (b.length - i < total) break;
      const id = v2 ? b[i + 7] | (b[i + 8] << 8) | (b[i + 9] << 16) : b[i + 5];
      const def = MSG_BY_ID.get(id);
      if (!def) { this.unknown++; i += total; continue; }
      let crc = crc16(b, i + 1, i + hl + len);
      crc = crcAccumulate(def.crcExtra, crc);
      const got = b[i + hl + len] | (b[i + hl + len + 1] << 8);
      if (crc !== got) { this.crcErrors++; i++; continue; }
      const payload = b.subarray(i + hl, i + hl + len);
      out.push({ name: def.name, id, seq: b[i + (v2 ? 4 : 2)], sysid: b[i + (v2 ? 5 : 3)], compid: b[i + (v2 ? 6 : 4)], msg: decodePayload(def, payload) });
      this.received++;
      i += total;
    }
    this.buf = b.slice(i);
    return out;
  }
}

// ---- constants used by the bridge and the client (MAVLink common enums)
export const MAV = {
  TYPE_GCS: 6, TYPE_GENERIC: 0, TYPE_VTOL_TILTROTOR: 21, TYPE_VTOL_FIXEDROTOR: 22, TYPE_VTOL_TAILSITTER_QUADROTOR: 20,
  AUTOPILOT_INVALID: 8, AUTOPILOT_PX4: 12,
  MODE_FLAG_SAFETY_ARMED: 128, MODE_FLAG_CUSTOM_MODE_ENABLED: 1,
  CMD_NAV_WAYPOINT: 16, CMD_NAV_LOITER_UNLIM: 17, CMD_NAV_LOITER_TIME: 19, CMD_NAV_RETURN_TO_LAUNCH: 20, CMD_NAV_LAND: 21, CMD_NAV_TAKEOFF: 22,
  CMD_NAV_LOITER_TO_ALT: 31, CMD_NAV_VTOL_TAKEOFF: 84, CMD_NAV_VTOL_LAND: 85, CMD_DO_VTOL_TRANSITION: 3000, CMD_DO_CHANGE_SPEED: 178,
  CMD_DO_SET_MODE: 176, CMD_COMPONENT_ARM_DISARM: 400, CMD_MISSION_START: 300, CMD_SET_MESSAGE_INTERVAL: 511, CMD_DO_JUMP: 177,
  CMD_NAV_DELAY: 93, CMD_DO_SET_HOME: 179,
  FRAME_GLOBAL_RELATIVE_ALT_INT: 6, FRAME_GLOBAL_INT: 5, FRAME_MISSION: 2,
  MISSION_TYPE_MISSION: 0, MISSION_TYPE_FENCE: 1, MISSION_TYPE_RALLY: 2,
  CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION: 5001, CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION: 5002, CMD_NAV_FENCE_CIRCLE_INCLUSION: 5003,
  CMD_NAV_FENCE_CIRCLE_EXCLUSION: 5004,
  MISSION_ACCEPTED: 0,
  RESULT_ACCEPTED: 0,
  // HIL_SENSOR fields_updated bits
  HIL_ACCEL: 0b111, HIL_GYRO: 0b111000, HIL_MAG: 0b111000000, HIL_BARO: 0b1101000000000, HIL_DIFF_PRESS: 0b10000000000,
  DISTANCE_SENSOR_LASER: 0, SENSOR_ROTATION_PITCH_270: 25,
  VTOL_STATE_UNDEFINED: 0, VTOL_STATE_TRANSITION_TO_FW: 1, VTOL_STATE_TRANSITION_TO_MC: 2, VTOL_STATE_MC: 3, VTOL_STATE_FW: 4,
  LANDED_STATE_UNDEFINED: 0, LANDED_STATE_ON_GROUND: 1, LANDED_STATE_IN_AIR: 2, LANDED_STATE_TAKEOFF: 3, LANDED_STATE_LANDING: 4,
};

// PX4 custom modes (px4_custom_mode.h): main mode in byte 2, sub mode in byte 3 of custom_mode
export const PX4_MODE = {
  MANUAL: 1, ALTCTL: 2, POSCTL: 3, AUTO: 4, ACRO: 5, OFFBOARD: 6, STABILIZED: 7,
  AUTO_READY: 1, AUTO_TAKEOFF: 2, AUTO_LOITER: 3, AUTO_MISSION: 4, AUTO_RTL: 5, AUTO_LAND: 6,
};
export const px4CustomMode = (main, sub = 0) => ((main & 0xff) << 16) | ((sub & 0xff) << 24);
