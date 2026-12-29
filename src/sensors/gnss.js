// GNSS receiver model (position, velocity, fix quality), output as PX4's HIL_GPS fields.
//
// Position error = Gauss–Markov (multipath / atmosphere, slowly varying) + white, separately horizontal (per axis) and
// vertical; velocity error white. The antenna sits at `offset` from the CG, so its position and velocity include the
// lever arm R·r and R·(ω × r). Measurements are taken on the receiver's epochs (rateHz) and released `latencyS` later,
// so the autopilot sees them delayed, as on hardware (PX4's EKF2_GPS_DELAY compensates ≈ 110 ms by default).
// Outages (from faults or the mission map's gnssOutages) drop the fix to 0 with no satellites; `jamming` scales the
// noise and the reported accuracy up. eph / epv are reported from the configured sigmas (HDOP·UERE-like), sats from
// `satellites` minus a slow random variation.

import { GaussMarkov, sensorRng } from './noise.js';

export const GNSS_DEFAULTS = {
  rateHz: 10,
  latencyS: 0.11,
  offset: [0, 0, -0.15],        // antenna relative to the CG, body FRD (m)
  horizGM: 0.7, horizTau: 60,   // m 1σ per axis, s
  horizWhite: 0.15,             // m 1σ per axis
  vertGM: 1.2, vertTau: 60,
  vertWhite: 0.25,
  velNoise: 0.05,               // m/s 1σ horizontal per axis
  velNoiseV: 0.08,              // m/s 1σ vertical
  satellites: 14,
  fixType: 3,                   // 3 = 3D fix (6 = RTK fixed: set the sigmas to cm level)
  coldStartS: 0,                // seconds without fix after power on
};

export class GnssModel {
  constructor(cfg, rng) {
    this.cfg = { ...GNSS_DEFAULTS, ...cfg };
    const c = this.cfg;
    this.rng = rng;
    this.gmN = new GaussMarkov(c.horizGM, c.horizTau, rng, 'stationary');
    this.gmE = new GaussMarkov(c.horizGM, c.horizTau, rng, 'stationary');
    this.gmD = new GaussMarkov(c.vertGM, c.vertTau, rng, 'stationary');
    this.satRng = sensorRng(rng.seed || 1, 'gnss-sats');
    this.queue = [];
    this.tLast = null;
    this.satOff = 0;
  }

  /**
   * Take an epoch at time t from the antenna truth (queued; see release).
   * @param {{posNED:number[], velNED:number[], outage?:boolean, jamming?:number}} tr antenna position / velocity
   */
  sample(t, tr, geo) {
    const c = this.cfg, r = this.rng;
    const dt = this.tLast === null ? 1 / c.rateHz : Math.max(0, t - this.tLast);
    this.tLast = t;
    const eN = this.gmN.step(dt), eE = this.gmE.step(dt), eD = this.gmD.step(dt);
    const nd = [r.normal(), r.normal(), r.normal(), r.normal(), r.normal(), r.normal()];
    if (this.satRng.next() < 0.02) this.satOff = Math.floor(this.satRng.next() * 4);
    const j = Math.max(1, tr.jamming || 1);
    const p = tr.posNED, v = tr.velNED;
    const pos = [p[0] + j * (eN + c.horizWhite * nd[0]), p[1] + j * (eE + c.horizWhite * nd[1]), p[2] + j * (eD + c.vertWhite * nd[2])];
    const vel = [v[0] + j * c.velNoise * nd[3], v[1] + j * c.velNoise * nd[4], v[2] + j * c.velNoiseV * nd[5]];
    const noFix = tr.outage || t < c.coldStartS;
    // without a fix the receiver has no new solution: report the last fixed one (zeros before the first fix), never
    // the true position, so code that ignores fixType cannot keep navigating on truth during an outage
    if (noFix) {
      const last = this.lastFix;
      pos.splice(0, 3, ...(last ? last.pos : [0, 0, 0]));
      vel.splice(0, 3, 0, 0, 0);
    } else this.lastFix = { pos: pos.slice() };
    const lla = geo.toLla(pos);
    const gs = Math.hypot(vel[0], vel[1]);
    const meas = {
      tEpoch: t, t: t + c.latencyS,
      lat: lla.lat, lon: lla.lon, alt: lla.alt, posNED: pos, velNED: vel,
      groundSpeed: gs, cogDeg: gs > 0.3 ? ((Math.atan2(vel[1], vel[0]) * 180 / Math.PI) + 360) % 360 : NaN,
      fixType: noFix ? 0 : c.fixType,
      satellites: noFix ? 0 : Math.max(4, c.satellites - this.satOff - (j > 1 ? Math.round(2 * j) : 0)),
      eph: noFix ? 99.99 : j * Math.hypot(c.horizGM, c.horizWhite) * 1.2,
      epv: noFix ? 99.99 : j * Math.hypot(c.vertGM, c.vertWhite) * 1.2,
      sAcc: noFix ? 9.99 : j * c.velNoise * 1.5,
    };
    this.queue.push(meas);
  }

  /** The newest measurement whose release time (epoch + latency) has come, or null; call every tick. */
  release(t) {
    let out = null;
    while (this.queue.length && this.queue[0].t <= t + 1e-9) out = this.queue.shift();
    return out;
  }
}
