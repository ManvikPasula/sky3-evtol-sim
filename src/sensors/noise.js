// Noise and error-process building blocks for the raw-sensor models (src/sensors/*.js).
//
// Every sensor owns its own RNG stream (createRng with a seed derived from the run seed and a per-sensor salt), and every
// sample draws the same number of normals in the same order whatever the state is, so two runs that differ in one
// decision keep common random numbers in every sensor (the same rule SensorModel.measure follows, audit G6).

import { createRng } from '../core/rng.js';

/** Derive a per-sensor RNG from a run seed and a salt string (FNV-1a of the salt mixed with the seed). */
export function sensorRng(seed, salt) {
  let h = 0x811c9dc5;
  for (let i = 0; i < salt.length; i++) { h ^= salt.charCodeAt(i); h = Math.imul(h, 0x01000193); }
  // integer seeds 1 … 2³²−1 map as before; 0, fractional and larger seeds get their own streams (they used to collapse
  // onto seed 1)
  const x = Number(seed) || 0, lo = x >>> 0, hi = Math.floor(x / 4294967296) >>> 0, fr = Math.floor((x - Math.floor(x)) * 4294967296) >>> 0;
  let s = lo;
  if (hi || fr) s = (Math.imul(lo ^ hi, 0x85ebca6b) ^ Math.imul(fr | 1, 0xc2b2ae35)) >>> 0;
  if (x === 0) s = 0x6a09e667;
  return createRng(((h ^ Math.imul(s || 1, 0x9e3779b1)) >>> 0) || 1);
}

/**
 * First-order Gauss–Markov process with stationary standard deviation `sigma` and correlation time `tau` (s).
 * tau = Infinity gives a random walk with increment density `sigma` per √s. Starts from its stationary law
 * (`start: 'stationary'`) or from zero.
 */
export class GaussMarkov {
  constructor(sigma, tau, rng, start = 'zero') {
    this.sigma = sigma || 0;
    this.tau = tau;
    this.rng = rng;
    this.x = start === 'stationary' && Number.isFinite(tau) && this.sigma > 0 ? this.sigma * rng.normal() : 0;
  }
  /** Advance by dt; always draws exactly one normal. */
  step(dt) {
    const n = this.rng.normal();
    if (!(this.sigma > 0) || !(dt > 0)) return this.x;
    if (!Number.isFinite(this.tau)) { this.x += this.sigma * Math.sqrt(dt) * n; return this.x; }
    const a = Math.exp(-dt / this.tau);
    this.x = a * this.x + this.sigma * Math.sqrt(1 - a * a) * n;
    return this.x;
  }
}

/** Three independent GaussMarkov axes. */
export class GaussMarkov3 {
  constructor(sigma, tau, rng, start = 'zero') {
    const s = Array.isArray(sigma) ? sigma : [sigma, sigma, sigma];
    this.ax = [0, 1, 2].map((k) => new GaussMarkov(s[k], tau, rng, start));
  }
  step(dt) { return this.ax.map((g) => g.step(dt)); }
  get value() { return this.ax.map((g) => g.x); }
}

/** Draw a fixed per-run constant vector ~ N(0, sigma²) per axis (turn-on bias, mounting error, …). */
export function drawVec(rng, sigma) {
  const s = Array.isArray(sigma) ? sigma : [sigma, sigma, sigma];
  return [s[0] * rng.normal(), s[1] * rng.normal(), s[2] * rng.normal()];
}

/** Small-angle misalignment / scale / cross-coupling matrix M = I + S, S_ii ~ N(0, scale²), S_ij ~ N(0, cross²). */
export function drawErrorMatrix(rng, scaleSigma, crossSigma) {
  const M = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    const n = rng.normal();
    M[i][j] += (i === j ? scaleSigma || 0 : crossSigma || 0) * n;
  }
  return M;
}

export const mulMV = (M, v) => [
  M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
  M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
  M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
];

/** Round to the nearest multiple of lsb (lsb ≤ 0 → unchanged). */
export const quantize = (x, lsb) => (lsb > 0 ? Math.round(x / lsb) * lsb : x);

/** Saturate to ±range (range ≤ 0 or non-finite → unchanged). */
export const saturate = (x, range) => (range > 0 && Number.isFinite(range) ? Math.max(-range, Math.min(range, x)) : x);

/**
 * Fixed-rate scheduler: `due(t)` is true once per period. The phase is the first call's time, so a sensor sampled on
 * control ticks fires on the tick at or after each nominal instant (no drift, no double fire).
 */
export class RateGate {
  constructor(hz) { this.period = hz > 0 ? 1 / hz : Infinity; this.next = null; }
  due(t) {
    if (!Number.isFinite(this.period)) return false;
    if (this.next === null) { this.next = t + this.period; return true; }
    if (t + 1e-9 < this.next) return false;
    this.next += this.period;
    if (this.next <= t) this.next = t + this.period;   // a long gap: resynchronise instead of firing repeatedly
    return true;
  }
  reset() { this.next = null; }
}
