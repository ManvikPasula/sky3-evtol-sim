import test from 'node:test';
import assert from 'node:assert/strict';
import { createRng } from '../src/core/rng.js';
import { isa, atmosphereFromSurfaceTemp } from '../src/core/atmosphere.js';
import { rk4Step, eulerStep } from '../src/core/integrator.js';
import { LowPass2, RateLimiter } from '../src/core/filters.js';
import { createWindModel, drydenParams } from '../src/core/wind.js';

test('rng is deterministic and normal() has unit variance', () => {
  const a = createRng(42), b = createRng(42);
  for (let i = 0; i < 10; i++) assert.equal(a.next(), b.next());
  const r = createRng(3);
  let s = 0, s2 = 0;
  const N = 200000;
  for (let i = 0; i < N; i++) { const x = r.normal(); s += x; s2 += x * x; }
  assert.ok(Math.abs(s / N) < 0.01);
  assert.ok(Math.abs(s2 / N - 1) < 0.02);
});

test('ISA sea level and temperature envelope', () => {
  const sl = isa(0, 0);
  assert.ok(Math.abs(sl.rho - 1.225) < 1e-3);
  assert.ok(Math.abs(sl.a - 340.3) < 0.2);
  const cold = atmosphereFromSurfaceTemp(-10, 0), hot = atmosphereFromSurfaceTemp(40, 0);
  // rho = p/(R T): -10C -> 1.341, +40C -> 1.127
  assert.ok(Math.abs(cold.rho - 1.341) < 0.003, `cold rho ${cold.rho}`);
  assert.ok(Math.abs(hot.rho - 1.127) < 0.003, `hot rho ${hot.rho}`);
  const field = atmosphereFromSurfaceTemp(15, 1500);
  // 15 C at 1500 m field is ISA+9.75 K: rho = 84556/(287.05*288.15) = 1.0223
  assert.ok(Math.abs(field.rho - 1.0223) < 0.003, `1500 m rho ${field.rho}`);
});

test('RK4 is 4th order on harmonic oscillator; Euler is 1st order', () => {
  const f = (t, x) => Float64Array.from([x[1], -x[0]]);
  const err = (step, dt) => {
    let x = Float64Array.from([1, 0]);
    const n = Math.round(2 * Math.PI / dt);
    for (let i = 0; i < n; i++) x = step(f, i * dt, x, dt);
    return Math.hypot(x[0] - Math.cos(n * dt), x[1] + Math.sin(n * dt));
  };
  const r = err(rk4Step, 0.02) / err(rk4Step, 0.01);
  assert.ok(r > 14 && r < 18, `rk4 ratio ${r}`);
  const e = err(eulerStep, 0.002) / err(eulerStep, 0.001);
  assert.ok(e > 1.8 && e < 2.2, `euler ratio ${e}`);
});

test('LowPass2 has unity DC gain and -3 dB at cutoff', () => {
  const fs = 250, fc = 25;
  const lp = new LowPass2(fc, fs, 0);
  let y = 0;
  for (let i = 0; i < 2000; i++) y = lp.update(1);
  assert.ok(Math.abs(y - 1) < 1e-9);
  const lp2 = new LowPass2(fc, fs, 0);
  let peak = 0;
  for (let i = 0; i < 5000; i++) {
    const out = lp2.update(Math.sin((2 * Math.PI * fc * i) / fs));
    if (i > 3000) peak = Math.max(peak, Math.abs(out));
  }
  assert.ok(Math.abs(peak - Math.SQRT1_2) < 0.03, `gain at fc ${peak}`);
  const rl = new RateLimiter(2, 0);
  assert.equal(rl.update(10, 0.5), 1);
});

test('Dryden turbulence matches target sigmas and mean wind direction', () => {
  const W = 6.5;
  const wm = createWindModel({ meanSpeed: W, meanDirDeg: 270, turbulence: 'auto', seed: 11 });
  const pos = [0, 0, -30];
  const p = drydenParams(30, W * Math.pow(30 / 6, 1 / 7) * 0 + W);
  const dt = 0.01, V = 18;
  const N = 400000;
  let m = [0, 0, 0], s2 = [0, 0, 0];
  const mean = wm.meanAt(30);
  for (let i = 0; i < N; i++) {
    const w = wm.sample(i * dt, pos, V, dt);
    // wind from the west (270) blows toward the east (+y)
    const d = [w[0], w[1] - mean, w[2]];
    for (let k = 0; k < 3; k++) { m[k] += d[k]; s2[k] += d[k] * d[k]; }
  }
  const sd = s2.map((x, k) => Math.sqrt(x / N - (m[k] / N) ** 2));
  // along-wind axis is y here; cross-wind is x
  assert.ok(Math.abs(sd[1] / p.su - 1) < 0.12, `sigma_u ${sd[1]} vs ${p.su}`);
  assert.ok(Math.abs(sd[0] / p.sv - 1) < 0.12, `sigma_v ${sd[0]} vs ${p.sv}`);
  assert.ok(Math.abs(sd[2] / p.sw - 1) < 0.12, `sigma_w ${sd[2]} vs ${p.sw}`);
  assert.ok(Math.abs(m[1] / N) < 0.15);
});

test('1-cosine gust peaks at amplitude mid-duration', () => {
  const wm = createWindModel({ meanSpeed: 0, turbulence: 'none', gusts: [{ tStart: 1, duration: 2, amplitude: 10, dirDeg: 0 }] });
  const w = wm.sample(2, [0, 0, -20], 10, 0.01);
  // gust from North blows toward South (-x)
  assert.ok(Math.abs(w[0] + 10) < 1e-9, `gust ${w}`);
  assert.ok(Math.abs(wm.sample(0.5, [0, 0, -20], 10, 0.01)[0]) < 1e-12);
});
