// Geodetic reference: local NED (the simulator's world frame, origin at the take-off point) ↔ latitude / longitude /
// altitude, and the Earth's magnetic field there.
//
// PROJECTION. Azimuthal equidistant projection on a sphere of radius 6 371 000 m, identical to PX4's MapProjection
// (src/lib/geo/geo.cpp project / reproject). Using PX4's own projection means a position the simulator reports as
// (lat, lon) projects back to the same local x/y inside PX4's EKF2 and navigator, so waypoint positions, geofence
// vertices and the ground-truth track agree between the simulator, PX4 and QGroundControl to well under a millimetre
// over a 10 km field. Altitude: AMSL = home altitude − z_NED (the sphere ignores the geoid; HIL_GPS reports the same value
// as MSL and ellipsoid altitude, as PX4's own simulators do).
//
// MAGNETIC FIELD. Bilinear interpolation in PX4's World Magnetic Model tables (wmmTables.js, generated from PX4 by
// scripts/gen-wmm-tables.py): declination, inclination and total intensity on a 10° grid, exactly as PX4's
// geo_mag_declination.cpp does it. The simulated magnetometer therefore reports the field PX4 expects at that location,
// so EKF2's declination lookup and the preflight "mag strength / inclination inconsistent" checks pass for a healthy
// sensor, and an injected disturbance fails them as it would on hardware.

import {
  WMM_SAMPLING_RES, WMM_MIN_LAT, WMM_MAX_LAT, WMM_MIN_LON, WMM_MAX_LON,
  WMM_DECLINATION_SCALE_TO_DEGREES, WMM_INCLINATION_SCALE_TO_DEGREES, WMM_TOTALINTENSITY_SCALE_TO_NANOTESLA,
  WMM_DECLINATION_TABLE, WMM_INCLINATION_TABLE, WMM_TOTALINTENSITY_TABLE,
} from './wmmTables.js';

export const EARTH_RADIUS_M = 6371000;
const D2R = Math.PI / 180, R2D = 180 / Math.PI;

/** Default home: Stanford University, Oval (37.4275 N, 122.1697 W, 30 m AMSL). */
export const DEFAULT_HOME = Object.freeze({ lat: 37.4275, lon: -122.1697, alt: 30 });

/**
 * A geodetic reference point (the NED origin). Methods convert between NED metres and lat/lon/alt.
 * @param {{lat:number, lon:number, alt?:number}} home degrees, degrees, metres AMSL
 */
export class GeoReference {
  constructor(home = DEFAULT_HOME) {
    if (!Number.isFinite(home.lat) || !Number.isFinite(home.lon)) throw new Error('GeoReference: home needs finite lat and lon');
    if (Math.abs(home.lat) > 90) throw new Error(`GeoReference: latitude ${home.lat} out of range`);
    this.lat0 = home.lat;
    this.lon0 = home.lon;
    this.alt0 = Number.isFinite(home.alt) ? home.alt : 0;
    this._lat0 = home.lat * D2R;
    this._lon0 = home.lon * D2R;
    this._sin0 = Math.sin(this._lat0);
    this._cos0 = Math.cos(this._lat0);
  }

  get home() { return { lat: this.lat0, lon: this.lon0, alt: this.alt0 }; }

  /** lat, lon (deg) → local north, east (m). PX4 MapProjection::project. */
  project(lat, lon) {
    const la = lat * D2R, lo = lon * D2R;
    const sinLa = Math.sin(la), cosLa = Math.cos(la), cosDl = Math.cos(lo - this._lon0);
    const arg = Math.max(-1, Math.min(1, this._sin0 * sinLa + this._cos0 * cosLa * cosDl));
    const c = Math.acos(arg);
    const k = Math.abs(c) > 0 ? c / Math.sin(c) : 1;
    return [
      k * (this._cos0 * sinLa - this._sin0 * cosLa * cosDl) * EARTH_RADIUS_M,
      k * cosLa * Math.sin(lo - this._lon0) * EARTH_RADIUS_M,
    ];
  }

  /** local north, east (m) → lat, lon (deg). PX4 MapProjection::reproject. */
  reproject(x, y) {
    const xr = x / EARTH_RADIUS_M, yr = y / EARTH_RADIUS_M;
    const c = Math.sqrt(xr * xr + yr * yr);
    if (!(Math.abs(c) > 0)) return [this.lat0, this.lon0];
    const sc = Math.sin(c), cc = Math.cos(c);
    const lat = Math.asin(cc * this._sin0 + (xr * sc * this._cos0) / c);
    const lon = this._lon0 + Math.atan2(yr * sc, c * this._cos0 * cc - xr * this._sin0 * sc);
    return [lat * R2D, wrapLon(lon * R2D)];
  }

  /** NED position (m) → { lat, lon, alt } (alt AMSL m). */
  toLla(ned) {
    const [lat, lon] = this.reproject(ned[0], ned[1]);
    return { lat, lon, alt: this.alt0 - ned[2] };
  }

  /** { lat, lon, alt? } → NED (m). alt is AMSL; without alt, z = 0 (home altitude). */
  toNed(p) {
    const [n, e] = this.project(p.lat, p.lon);
    return [n, e, Number.isFinite(p.alt) ? this.alt0 - p.alt : 0];
  }

  /** Earth magnetic field at the reference point (see magneticField). */
  magneticField() { return magneticField(this.lat0, this.lon0); }
}

export function wrapLon(lon) {
  let l = lon;
  while (l > 180) l -= 360;
  while (l < -180) l += 360;
  return l;
}

function wmmLookup(latDeg, lonDeg, table) {
  // PX4 geo_mag_declination.cpp get_table_data(), including its edge handling
  let lat = Math.max(WMM_MIN_LAT, Math.min(WMM_MAX_LAT, latDeg));
  let lon = lonDeg;
  if (lon > WMM_MAX_LON) lon -= 360;
  if (lon < WMM_MIN_LON) lon += 360;
  const res = WMM_SAMPLING_RES;
  let minLat = Math.floor(lat / res) * res, minLon = Math.floor(lon / res) * res;
  const idx = (v, mn, mx) => {
    const c = Math.max(mn, Math.min(mx - res, v));   // (table bounds − 1): bilinear needs index + 1
    return Math.round((c - mn) / res);
  };
  const iLat = idx(minLat, WMM_MIN_LAT, WMM_MAX_LAT), iLon = idx(minLon, WMM_MIN_LON, WMM_MAX_LON);
  minLat = WMM_MIN_LAT + iLat * res; minLon = WMM_MIN_LON + iLon * res;
  const sw = table[iLat][iLon], se = table[iLat][iLon + 1], ne = table[iLat + 1][iLon + 1], nw = table[iLat + 1][iLon];
  const latS = Math.max(0, Math.min(1, (lat - minLat) / res)), lonS = Math.max(0, Math.min(1, (lon - minLon) / res));
  const lo = lonS * (se - sw) + sw, hi = lonS * (ne - nw) + nw;
  return latS * (hi - lo) + lo;
}

/**
 * Earth magnetic field from PX4's WMM tables.
 * @returns {{declinationDeg:number, inclinationDeg:number, strengthGauss:number, ned:number[]}} ned in gauss
 */
export function magneticField(latDeg, lonDeg) {
  const dec = wmmLookup(latDeg, lonDeg, WMM_DECLINATION_TABLE) * WMM_DECLINATION_SCALE_TO_DEGREES;
  const inc = wmmLookup(latDeg, lonDeg, WMM_INCLINATION_TABLE) * WMM_INCLINATION_SCALE_TO_DEGREES;
  const nT = wmmLookup(latDeg, lonDeg, WMM_TOTALINTENSITY_TABLE) * WMM_TOTALINTENSITY_SCALE_TO_NANOTESLA;
  const F = nT * 1e-5;   // nT → gauss (1 G = 1e5 nT)
  const ci = Math.cos(inc * D2R), si = Math.sin(inc * D2R);
  return {
    declinationDeg: dec, inclinationDeg: inc, strengthGauss: F,
    ned: [F * ci * Math.cos(dec * D2R), F * ci * Math.sin(dec * D2R), F * si],
  };
}
