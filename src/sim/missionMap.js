// Mission maps: a geo-referenced operating area for autonomy work — home position, terrain, obstacles, geofence, GNSS
// outage zones, environment and a waypoint mission in latitude / longitude — usable three ways:
//   1. the built-in controller flies it (toSimMission → Simulator mission 'custom'),
//   2. PX4 flies it over the SITL bridge (toMavlinkMission / toMavlinkFence → MavClient.uploadMission),
//   3. QGroundControl opens it (toQgcPlan → .plan file).
// While any of them flies, the Simulator (opts.missionMap) checks the true trajectory against the map: terrain impact
// and obstacle collisions end the run as crashes, geofence breaches and the closest approaches are recorded
// (summary().map), and the sensor suite's rangefinder sees the terrain and GNSS outages / jamming zones apply.
//
// MAP FILE (JSON; all fields optional except home):
// {
//   "format": "sky3-mission-map", "version": 1, "name": "…",
//   "home": { "lat": 37.4275, "lon": -122.1697, "alt": 30 },              take-off point, alt m AMSL (ground level)
//   "environment": { "tempC": 20, "wind": { "speed": 4, "dirDeg": 270, "turbulence": "light" } },   → Simulator env
//   "terrain": { "type": "flat" }
//            | { "type": "hills", "hills": [{ "lat", "lon" | "n", "e", "height": m, "radius": m }] }   Gaussian bumps
//            | { "type": "grid", "origin": { "n", "e" } | { "lat", "lon" }, "spacing": m, "heights": [[row north 0 …], …] }
//              (heights in m; row index = north, column = east; bilinear; outside the grid = edge value)
//              Terrain heights are taken relative to the ground at home (home is always at height 0).
//   "obstacles": [{ "name", "type": "cylinder", "lat", "lon" | "n", "e", "radius", "height" }
//               | { "name", "type": "box", "lat", "lon" | "n", "e", "size": [L_north, W_east, H], "yawDeg" }],
//   "geofence": { "polygon": [{ "lat", "lon" } | [n, e], …], "maxAltM": 120, "action": "rtl" },
//   "gnssOutages": [{ "t0", "t1", "type": "outage" | "jamming", "factor" }]          (simulated time, s)
//   "mission": { "cruiseSpeed": 17, "takeoffAlt": 25, "items": [
//       { "type": "takeoff", "alt" }, { "type": "waypoint", "lat", "lon" | "n", "e", "alt", "speed"? },
//       { "type": "loiter", "lat", "lon", "radius", "time" }, { "type": "land", "lat"?, "lon"? }, { "type": "rtl" } ] }
// }
// Positions may be given as lat/lon or as local n/e metres from home. Altitudes in mission items are metres above home.

import { GeoReference } from '../sensors/geo.js';
import { MAV } from '../px4/mavlink.js';

const MAP_KEYS = new Set(['format', 'version', 'name', 'description', 'notes', 'home', 'environment', 'terrain', 'obstacles', 'geofence', 'fence', 'gnssOutages', 'mission', 'cruiseSpeed', 'takeoffAlt', 'items']);
const DEG = Math.PI / 180;

export class MissionMap {
  constructor(json) {
    if (!json || typeof json !== 'object') throw new Error('MissionMap: expected an object');
    if (json.format && json.format !== 'sky3-mission-map') throw new Error(`MissionMap: unknown format '${json.format}'`);
    if (!json.home) throw new Error('MissionMap: home { lat, lon, alt } is required');
    if (!json || typeof json !== 'object' || Array.isArray(json)) throw new Error('MissionMap: expected a map object');
    this.json = json;
    // unknown top-level keys are reported (a typo such as "obstacle" would otherwise be ignored without a word)
    this.warnings = Object.keys(json).filter((k) => !MAP_KEYS.has(k)).map((k) => `unknown map key '${k}' ignored`);
    if (json.fence && json.geofence) throw new Error("MissionMap: give 'geofence' or its alias 'fence', not both");
    this.name = json.name || 'mission map';
    this.geo = new GeoReference(json.home);
    this.environment = json.environment || null;
    this._buildTerrain(json.terrain || { type: 'flat' });
    this.obstacles = (json.obstacles || []).map((o, i) => this._obstacle(o, i));
    const gf = json.geofence || json.fence;
    this.fence = gf ? {
      polygon: (gf.polygon || []).map((p) => this.ne(p)),
      maxAltM: gf.maxAltM ?? Infinity, action: gf.action || 'rtl',
    } : null;
    if (this.fence && !['none', 'warn', 'hold', 'rtl', 'terminate', 'land'].includes(this.fence.action)) throw new Error(`MissionMap: unknown geofence action '${this.fence.action}'`);
    if (this.fence && this.fence.polygon.length && this.fence.polygon.length < 3) throw new Error('MissionMap: geofence polygon needs ≥ 3 vertices');
    this.gnssOutages = (json.gnssOutages || []).map((g) => ({ t0: 0, t1: Infinity, ...g }));
    // mission: { cruiseSpeed, takeoffAlt, items } (or the same three keys at the top level)
    const m = json.mission || {};
    for (const k of ['cruiseSpeed', 'takeoffAlt', 'items']) if (json[k] !== undefined && m[k] !== undefined) throw new Error(`MissionMap: '${k}' given both at the top level and in 'mission'`);
    this.cruiseSpeed = m.cruiseSpeed ?? json.cruiseSpeed ?? 17;
    this.takeoffAlt = m.takeoffAlt ?? json.takeoffAlt ?? 25;
    if (!(this.cruiseSpeed > 0) || !(this.takeoffAlt > 0)) throw new Error('MissionMap: cruiseSpeed and takeoffAlt must be positive');
    this.items = (m.items || json.items || []).map((it) => this._item(it));
    // the plant's ground is flat at the home ground level (terrain only enters the clearance / crash checks and the
    // rangefinder), so a landing must be where the terrain is at that level
    for (const it of this.items) {
      if (it.type !== 'land' && it.type !== 'rtl') continue;
      const p = it.type === 'rtl' ? [0, 0] : it.ne;
      if (!p) continue;
      const h = this.terrainHeight(p[0], p[1]);
      if (Math.abs(h) > 0.5) throw new Error(`MissionMap: land point (${p[0].toFixed(0)}, ${p[1].toFixed(0)}) is ${h.toFixed(1)} m ${h > 0 ? 'above' : 'below'} the home ground; the simulated ground is flat at home level, so land where the terrain height is 0`);
    }
  }

  /** {lat, lon} | {n, e} | [n, e] → [n, e] (m). */
  ne(p) {
    if (Array.isArray(p)) return [Number(p[0]), Number(p[1])];
    if (Number.isFinite(p.lat) && Number.isFinite(p.lon)) return this.geo.project(p.lat, p.lon);
    if (Number.isFinite(p.n) && Number.isFinite(p.e)) return [p.n, p.e];
    throw new Error(`MissionMap: position needs lat/lon or n/e: ${JSON.stringify(p)}`);
  }

  latlon(ne) { const [lat, lon] = this.geo.reproject(ne[0], ne[1]); return { lat, lon }; }

  _buildTerrain(t) {
    this.terrain = t;
    let raw;
    switch (t.type || 'flat') {
      case 'flat': raw = () => 0; break;
      case 'hills': {
        const hills = (t.hills || []).map((h) => ({ c: this.ne(h), H: h.height || 0, r: Math.max(1, h.radius || 50) }));
        raw = (n, e) => { let z = 0; for (const h of hills) z += h.H * Math.exp(-(((n - h.c[0]) ** 2 + (e - h.c[1]) ** 2) / (h.r * h.r))); return z; };
        break;
      }
      case 'grid': {
        const H = t.heights, ds = t.spacing;
        if (!Array.isArray(H) || !H.length || !(ds > 0)) throw new Error('MissionMap: grid terrain needs heights[][] and spacing');
        if (!H.every((r) => Array.isArray(r) && r.length === H[0].length && r.length > 0 && r.every((v) => typeof v === 'number' && Number.isFinite(v)))) {
          throw new Error('MissionMap: grid terrain heights must be a rectangular array of finite numbers');
        }
        const o = t.origin ? this.ne(t.origin) : [0, 0];
        const nr = H.length, nc = H[0].length;
        raw = (n, e) => {
          const fi = Math.max(0, Math.min(nr - 1, (n - o[0]) / ds)), fj = Math.max(0, Math.min(nc - 1, (e - o[1]) / ds));
          // a single row or column interpolates linearly along the other direction
          if (nr === 1 && nc === 1) return H[0][0];
          if (nr === 1) { const j = Math.min(nc - 2, Math.floor(fj)), b = fj - j; return (1 - b) * H[0][j] + b * H[0][j + 1]; }
          if (nc === 1) { const i = Math.min(nr - 2, Math.floor(fi)), a = fi - i; return (1 - a) * H[i][0] + a * H[i + 1][0]; }
          const i = Math.min(nr - 2, Math.floor(fi)), j = Math.min(nc - 2, Math.floor(fj));
          const a = fi - i, b = fj - j;
          return (1 - a) * ((1 - b) * H[i][j] + b * H[i][j + 1]) + a * ((1 - b) * H[i + 1][j] + b * H[i + 1][j + 1]);
        };
        break;
      }
      default: throw new Error(`MissionMap: unknown terrain type '${t.type}'`);
    }
    const h0 = raw(0, 0);
    /** Terrain height above the home ground (m) at local n, e. */
    this.terrainHeight = (n, e) => raw(n, e) - h0;
    /** Terrain surface z in NED (m) — the rangefinder's ground function. */
    this.groundZ = (n, e) => -(raw(n, e) - h0);
    this.flat = (t.type || 'flat') === 'flat';
  }

  _obstacle(o, i) {
    const c = this.ne(o);
    const base = this.terrainHeight(c[0], c[1]);
    const name = o.name || `obstacle ${i + 1}`;
    const pos = (v, what) => { if (!(Number(v) > 0)) throw new Error(`MissionMap: ${name}: ${what} must be a positive number, got ${JSON.stringify(v)}`); return Number(v); };
    if ((o.type || 'cylinder') === 'cylinder') return { name, type: 'cylinder', c, r: pos(o.radius ?? 5, 'radius'), top: base + pos(o.height ?? 10, 'height'), base };
    if (o.type === 'box') {
      const [L, W, Hh] = (o.size || [10, 10, 10]).map((v, k) => pos(v, `size[${k}]`));
      return { name, type: 'box', c, L, W, top: base + Hh, base, yaw: (o.yawDeg || 0) * DEG };
    }
    throw new Error(`MissionMap: unknown obstacle type '${o.type}'`);
  }

  _item(it) {
    const out = { ...it };
    if (['waypoint', 'loiter', 'land'].includes(it.type) && (it.lat != null || it.n != null)) out.ne = this.ne(it);
    if (!['takeoff', 'waypoint', 'loiter', 'land', 'rtl'].includes(it.type)) throw new Error(`MissionMap: unknown mission item type '${it.type}'`);
    if (it.type === 'waypoint' && !out.ne) throw new Error('MissionMap: waypoint needs a position');
    return out;
  }

  /** Horizontal distance (m) from (n, e) to the obstacle's footprint (≤ 0 inside). */
  obstacleDistance(o, n, e) {
    if (o.type === 'cylinder') return Math.hypot(n - o.c[0], e - o.c[1]) - o.r;
    const dn = n - o.c[0], de = e - o.c[1], cy = Math.cos(o.yaw), sy = Math.sin(o.yaw);
    const x = Math.abs(cy * dn + sy * de) - o.L / 2, y = Math.abs(-sy * dn + cy * de) - o.W / 2;
    return x > 0 || y > 0 ? Math.hypot(Math.max(x, 0), Math.max(y, 0)) : Math.max(x, y);
  }

  insideFence(n, e) {
    if (!this.fence || !this.fence.polygon.length) return true;
    const P = this.fence.polygon;
    let inside = false;
    for (let i = 0, j = P.length - 1; i < P.length; j = i++) {
      const [ni, ei] = P[i], [nj, ej] = P[j];
      if ((ei > e) !== (ej > e) && n < ((nj - ni) * (e - ei)) / (ej - ei) + ni) inside = !inside;
    }
    return inside;
  }

  /** Simulator environment overrides from the map (env option). */
  simEnv() {
    const e = this.environment || {};
    const out = { elevation: this.geo.alt0 };
    if (Number.isFinite(e.tempC)) out.tempC = e.tempC;
    if (e.wind) {
      // { speed, dirDeg (FROM), turbulence, gusts } → the simulator's wind model options
      const w = e.wind, o = { ...w };
      if (Number.isFinite(w.speed)) { o.meanSpeed = w.speed; delete o.speed; }
      if (Number.isFinite(w.dirDeg)) { o.meanDirDeg = w.dirDeg; delete o.dirDeg; }
      out.wind = o;
    }
    return out;
  }

  /**
   * Mission items for the built-in controller (Simulator mission type 'custom'). Fixed-wing legs between waypoints;
   * a land item flies to its point, back-transitions at the vehicle's stopping distance, repositions and lands.
   */
  toSimMission() {
    const items = [], V0 = this.cruiseSpeed;
    let pos = [0, 0], inFw = false, hAlt = this.takeoffAlt;
    const ensureFw = (to) => {
      if (inFw) return;
      items.push({ type: 'front-transition', heading: Math.atan2(to[1] - pos[1], to[0] - pos[0]) });
      inFw = true;
    };
    const landAt = (p) => {
      if (inFw) {
        // approach at no more than the take-off height: a long vertical descent from cruise altitude spends time in
        // the rotors' vortex-ring regime (flagged as outside the model domain)
        hAlt = Math.min(hAlt, this.takeoffAlt);
        items.push({ type: 'cruise', speed: V0, from: pos, to: p, stopLead: 'auto', alt: hAlt });
        items.push({ type: 'back-transition' });
        inFw = false;
      }
      items.push({ type: 'goto', pos: p, timeout: 'auto' });
      items.push({ type: 'land', landAt: p });
      pos = p;
    };
    for (const it of this.items) {
      switch (it.type) {
        case 'takeoff': hAlt = it.alt ?? this.takeoffAlt; items.push({ type: 'takeoff', alt: hAlt }); break;
        case 'waypoint': {
          if (!items.length) items.push({ type: 'takeoff', alt: hAlt });
          ensureFw(it.ne);
          const h1 = it.alt ?? hAlt, dh = h1 - hAlt;
          // the built-in FW controller quad-chutes when the altitude setpoint is > 12 m above the aircraft (fwQcAltErr):
          // a climb is split into sub-legs that raise the setpoint ≤ 8 m each along the leg
          const k = dh > 8 ? Math.ceil(dh / 8) : 1;
          for (let j = 1; j <= k; j++) {
            const f = j / k, to = j === k ? it.ne : [pos[0] + (it.ne[0] - pos[0]) * (1 / (k - j + 1)), pos[1] + (it.ne[1] - pos[1]) * (1 / (k - j + 1))];
            items.push({ type: 'cruise', speed: it.speed ?? V0, from: pos, to, stopLead: 0, alt: hAlt + dh * (j === k ? 1 : f) });
            pos = to;
          }
          hAlt = h1;
          pos = it.ne;
          break;
        }
        case 'loiter': {
          const c = it.ne || pos;
          if (it.ne) { ensureFw(c); items.push({ type: 'cruise', speed: V0, from: pos, to: c, stopLead: it.radius || 80, alt: it.alt ?? hAlt }); pos = c; }
          items.push({ type: 'loiter', speed: V0, radius: it.radius || 80, duration: it.time || 60 });
          if (it.alt != null) hAlt = it.alt;   // the next leg starts from the loiter altitude
          break;
        }
        case 'land': landAt(it.ne || pos); break;
        case 'rtl': landAt([0, 0]); break;
        default: break;
      }
    }
    return items;
  }

  /** PX4 mission (MavClient.uploadMission items). */
  // Same conventions as toSimMission: an item without a position acts at the current one (the previous item's), a
  // mission without a take-off item gets one at the take-off altitude, and a landing approaches at no more than the
  // take-off altitude
  toMavlinkMission() {
    const out = [], first = this.items.find((x) => x.ne);
    let alt = this.takeoffAlt, cur = [0, 0];
    const ll = (ne) => this.latlon(ne);
    const takeoff = (a) => {
      const tgt = first ? ll(first.ne) : this.geo.home;
      out.push({ command: MAV.CMD_NAV_VTOL_TAKEOFF, lat: tgt.lat, lon: tgt.lon, alt: a });
      out.push({ command: MAV.CMD_DO_CHANGE_SPEED, frame: MAV.FRAME_MISSION, param1: 0, param2: this.cruiseSpeed, param3: -1 });
    };
    if (this.items.length && this.items[0].type !== 'takeoff') takeoff(alt);
    for (const it of this.items) {
      switch (it.type) {
        case 'takeoff': {
          alt = it.alt ?? this.takeoffAlt;
          takeoff(alt);
          break;
        }
        case 'waypoint': {
          alt = it.alt ?? alt;
          if (Number.isFinite(it.speed)) out.push({ command: MAV.CMD_DO_CHANGE_SPEED, frame: MAV.FRAME_MISSION, param1: 0, param2: it.speed, param3: -1 });
          const p = ll(it.ne);
          out.push({ command: MAV.CMD_NAV_WAYPOINT, param2: it.acceptRadius ?? 10, lat: p.lat, lon: p.lon, alt });
          cur = it.ne;
          break;
        }
        case 'loiter': {
          const c = it.ne || cur, p = ll(c);
          if (it.alt != null) alt = it.alt;
          out.push({ command: MAV.CMD_NAV_LOITER_TIME, param1: it.time || 60, param3: it.radius || 80, lat: p.lat, lon: p.lon, alt });
          cur = c;
          break;
        }
        case 'land': {
          const c = it.ne || cur, p = ll(c);
          out.push({ command: MAV.CMD_NAV_VTOL_LAND, lat: p.lat, lon: p.lon, alt: Math.min(alt, this.takeoffAlt) });
          cur = c;
          break;
        }
        case 'rtl': out.push({ command: MAV.CMD_NAV_RETURN_TO_LAUNCH, frame: MAV.FRAME_MISSION }); break;
        default: break;
      }
    }
    return out;
  }

  /** PX4 geofence (mission type 1): one inclusion polygon. */
  toMavlinkFence() {
    if (!this.fence || !this.fence.polygon.length) return [];
    const P = this.fence.polygon;
    return P.map((ne) => { const p = this.latlon(ne); return { command: MAV.CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, frame: MAV.FRAME_GLOBAL_INT, param1: P.length, lat: p.lat, lon: p.lon, alt: 0 }; });
  }

  /** PX4 parameters implied by the map (fence altitude and action). */
  px4Params() {
    const p = {};
    if (this.fence) {
      if (Number.isFinite(this.fence.maxAltM)) p.GF_MAX_VER_DIST = this.fence.maxAltM;
      p.GF_ACTION = { none: 0, warn: 1, hold: 2, rtl: 3, terminate: 4, land: 5 }[this.fence.action] ?? 3;
    }
    return p;
  }

  /** QGroundControl .plan (mission + geofence) for `vehicleType` (MAV_TYPE; 21 tiltrotor by default). */
  toQgcPlan(vehicleType = 21) {
    const items = this.toMavlinkMission().map((it, k) => ({
      type: 'SimpleItem', autoContinue: true, command: it.command, doJumpId: k + 1,
      frame: it.frame === MAV.FRAME_MISSION ? 2 : 3,
      params: [it.param1 ?? 0, it.param2 ?? 0, it.param3 ?? 0, it.param4 ?? null, it.lat ?? 0, it.lon ?? 0, it.alt ?? 0],
      ...(it.frame === MAV.FRAME_MISSION ? {} : { Altitude: it.alt ?? 0, AltitudeMode: 1, AMSLAltAboveTerrain: null }),
    }));
    const h = this.geo.home;
    return {
      fileType: 'Plan', version: 1, groundStation: 'QGroundControl',
      mission: { version: 2, firmwareType: 12, vehicleType, cruiseSpeed: this.cruiseSpeed, hoverSpeed: 5, plannedHomePosition: [h.lat, h.lon, h.alt], items },
      geoFence: {
        version: 2, circles: [],
        polygons: this.fence && this.fence.polygon.length ? [{ inclusion: true, version: 1, polygon: this.fence.polygon.map((ne) => { const p = this.latlon(ne); return [p.lat, p.lon]; }) }] : [],
      },
      rallyPoints: { version: 2, points: [] },
    };
  }
}

/** Load a map from parsed JSON (or a MissionMap). */
export function loadMissionMap(json) { return json instanceof MissionMap ? json : new MissionMap(json); }

/**
 * Per-control-tick map checks against the TRUE state. Returns { crash: reason | null } and updates `st`
 * (minTerrainClearanceM, minObstacleClearanceM, fenceBreaches, firstBreachT, maxAltAGL).
 * @param {number} vehRadius horizontal radius of the vehicle (half span), m
 * @param {number} cgHeight CG height above the gear when resting (m)
 */
export function mapCheck(map, s, touching, st, vehRadius, cgHeight) {
  const [n, e, z] = s.pos;
  const hT = map.terrainHeight(n, e), agl = -z - hT;
  st.maxAltAGL = Math.max(st.maxAltAGL, agl);
  let crash = null;
  if (!map.flat) {
    const clr = agl - cgHeight;
    if (!touching && hT > 0.5) st.minTerrainClearanceM = Math.min(st.minTerrainClearanceM, clr);   // over raised terrain only
    if (hT > 0.05 && clr < -0.05) crash = `terrain impact at ${(-z).toFixed(1)} m (terrain ${hT.toFixed(1)} m)`;
  }
  const h = -z;
  for (const o of map.obstacles) {
    const d = map.obstacleDistance(o, n, e) - vehRadius;
    const vert = h - cgHeight < o.top ? 0 : h - cgHeight - o.top;
    const clr = d > 0 ? (vert > 0 ? Math.hypot(d, vert) : d) : vert;
    st.minObstacleClearanceM = Math.min(st.minObstacleClearanceM, clr);
    if (!crash && d <= 0 && h - cgHeight < o.top) crash = `collision with ${o.name}`;
  }
  if (map.fence) {
    const out = !map.insideFence(n, e) || -z > map.fence.maxAltM;
    if (out && !st._outside) { st.fenceBreaches++; if (st.firstBreachT == null) st.firstBreachT = s.t; }
    st._outside = out;
  }
  return crash;
}

export function newMapStats() {
  return { minTerrainClearanceM: Infinity, minObstacleClearanceM: Infinity, fenceBreaches: 0, firstBreachT: null, maxAltAGL: 0, _outside: false };
}
