// Numerical verification (audit F04, F29 reproducibility): step-independent stochastic inputs, controller-rate option
// parsing, fresh / reset / worker reproducibility. The full step / resolution study is scripts/convergence.js
// (docs/verification/convergence.md).
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Worker } from 'node:worker_threads';
import { createWindModel, drydenParams, TURB_KNOT_DT } from '../src/core/wind.js';
import { Simulator } from '../src/sim/simulator.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';

const ENV_T = { tempC: 15, wind: { meanSpeed: 6.5, meanDirDeg: 180, turbulence: 'auto', gusts: [], seed: 13 } };

/** (tq, wind) series of a wind model sampled with step dt over [0, T) at a fixed position and speed. */
function series(dt, T, { seed = 21, V = 18, h = 20, gusts = [] } = {}) {
  const wm = createWindModel({ meanSpeed: 6.5, meanDirDeg: 30, turbulence: 'auto', gusts, seed });
  const out = [];
  const n = Math.round(T / dt);
  for (let i = 0; i < n; i++) { const t = i * dt; out.push([t + dt / 2, wm.sample(t, [0, 0, -h], V, dt, [V, 0, 0])]); }
  return out;
}

test('F04 wind: one turbulence realisation for every caller step (fixed-clock knots, midpoint sampling)', () => {
  // reference: 0.25 ms steps put 4 samples on every 1 ms knot segment, i.e. they define the piecewise-linear w(t) exactly
  const T = 3;
  const ref = series(0.00025, T);
  const seg = new Map();
  for (const [tq, w] of ref) { const k = Math.floor(tq / TURB_KNOT_DT + 1e-6); if (!seg.has(k)) seg.set(k, []); seg.get(k).push([tq, w]); }
  const at = (tq) => {
    const s = seg.get(Math.floor(tq / TURB_KNOT_DT + 1e-6));
    const [p, q] = [s[0], s[s.length - 1]];
    const f = (tq - p[0]) / (q[0] - p[0]);
    return [0, 1, 2].map((j) => p[1][j] + f * (q[1][j] - p[1][j]));
  };
  for (const dt of [0.0005, 0.001, 0.002, 0.004]) {
    let mx = 0;
    for (const [tq, w] of series(dt, T)) { const r = at(tq); for (let j = 0; j < 3; j++) mx = Math.max(mx, Math.abs(w[j] - r[j])); }
    assert.ok(mx < 1e-9, `dt ${dt * 1e3} ms: max |w − w_ref| ${mx}`);
  }
  // knots are shared bit for bit: 2 ms samples at the odd milliseconds, 4 ms ones at 2 mod 4 ms, 1 ms at the half ms
  const s2 = new Map(series(0.002, 1).map(([tq, w]) => [Math.round(tq * 1e6), w]));
  for (const [tq, w] of series(0.004, 1)) {
    const k = Math.round(tq * 1e6);
    if (s2.has(k)) assert.deepEqual(w, s2.get(k));
  }
  // 1-cos gust: the value at the step midpoint
  const g = { tStart: 1, duration: 2, amplitude: 10, dirDeg: 0 };
  const wg = createWindModel({ meanSpeed: 0, turbulence: 'none', gusts: [g] });
  for (const [t, dt] of [[1.5, 0.004], [2.3, 0.0005], [0.999, 0.002]]) {
    const v = -(g.amplitude / 2) * (1 - Math.cos((2 * Math.PI * (t + dt / 2 - g.tStart)) / g.duration));
    assert.ok(Math.abs(wg.sample(t, [0, 0, -20], 10, dt)[0] - (t + dt / 2 >= g.tStart ? v : 0)) < 1e-12);
  }
});

test('F04 wind: variance and PSD of the Dryden model are kept when sampled at 4 ms (on knots) and 0.5 ms (between knots)', () => {
  // one-sided PSDs of the unit-variance normalised outputs (T = L/V): u: 4T/(1 + (2πfT)²); v, w: 2T(1 + 3(2πfT)²)/(1 + (2πfT)²)²
  const V = 20, h = 20, W20 = 6.5;
  const p = drydenParams(h, W20);
  const theo = { u: (f, T) => (4 * T) / (1 + (2 * Math.PI * f * T) ** 2), w: (f, T) => { const x = (2 * Math.PI * f * T) ** 2; return (2 * T * (1 + 3 * x)) / (1 + x) ** 2; } };
  for (const dt of [0.004, 0.0005]) {
    const wm = createWindModel({ meanSpeed: 0, turbulence: W20, seed: 77 });
    const Tlen = 1280, n = Math.round(Tlen / dt);
    const u = new Float64Array(n), w = new Float64Array(n);
    for (let i = 0; i < n; i++) { const x = wm.sample(i * dt, [0, 0, -h], V, dt, [V, 0, 0]); u[i] = -x[0] / p.su; w[i] = x[2] / p.sw; }
    for (const [name, x, L] of [['u', u, p.Lu], ['w', w, p.Lw]]) {
      const T = L / V;
      let v = 0; for (let i = 0; i < n; i++) v += x[i] * x[i]; v /= n;
      assert.ok(Math.abs(Math.sqrt(v) - 1) < (name === 'u' ? 0.08 : 0.03), `dt ${dt * 1e3} ms σ_${name}/σ ${Math.sqrt(v).toFixed(3)}`);
      const nseg = Math.round(32 / dt), { f, P } = welch(x, nseg, 1 / dt);
      const fc = 1 / (2 * Math.PI * T);
      for (const [a, b] of [[0.5, 2], [2, 6], [6, 20], [20, 60]]) {
        const f0 = a * fc, f1 = Math.min(b * fc, 25);
        if (f0 >= f1 || f0 < 2 / 32) continue;
        let se = 0, st = 0;
        for (let k = 1; k < f.length; k++) if (f[k] >= f0 && f[k] < f1) { se += P[k]; st += theo[name](f[k], T); }
        assert.ok(st > 0 && Math.abs(se / st - 1) < 0.15, `dt ${dt * 1e3} ms ${name}: PSD band [${f0.toFixed(2)}, ${f1.toFixed(2)}] Hz ratio ${(se / st).toFixed(3)}`);
      }
    }
  }
});

/** Welch one-sided PSD (Hann, 50 % overlap), segment length rounded down to a power of two. */
function welch(x, nseg, fs) {
  let N = 1; while (N * 2 <= nseg) N *= 2;
  const win = new Float64Array(N); let s2 = 0;
  for (let i = 0; i < N; i++) { win[i] = 0.5 - 0.5 * Math.cos((2 * Math.PI * i) / N); s2 += win[i] * win[i]; }
  const P = new Float64Array(N / 2 + 1);
  let m = 0;
  const re = new Float64Array(N), im = new Float64Array(N);
  for (let s = 0; s + N <= x.length; s += N / 2) {
    for (let i = 0; i < N; i++) { re[i] = x[s + i] * win[i]; im[i] = 0; }
    fft(re, im);
    for (let k = 0; k <= N / 2; k++) P[k] += ((k === 0 || k === N / 2 ? 1 : 2) * (re[k] * re[k] + im[k] * im[k])) / (fs * s2);
    m++;
  }
  for (let k = 0; k < P.length; k++) P[k] /= m;
  return { f: Array.from({ length: N / 2 + 1 }, (_, k) => (k * fs) / N), P };
}
function fft(re, im) {
  const n = re.length;
  for (let i = 1, j = 0; i < n; i++) {
    let bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; }
  }
  for (let len = 2; len <= n; len <<= 1) {
    const a = (-2 * Math.PI) / len, wr = Math.cos(a), wi = Math.sin(a);
    for (let i = 0; i < n; i += len) {
      let cr = 1, ci = 0;
      for (let k = 0; k < len / 2; k++) {
        const ur = re[i + k], ui = im[i + k];
        const vr = re[i + k + len / 2] * cr - im[i + k + len / 2] * ci, vi = re[i + k + len / 2] * ci + im[i + k + len / 2] * cr;
        re[i + k] = ur + vr; im[i + k] = ui + vi; re[i + k + len / 2] = ur - vr; im[i + k + len / 2] = ui - vi;
        const t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
      }
    }
  }
}

test('F04 simulator: the turbulence a flying vehicle sees is the same function of time at 2 ms and 0.5 ms physics steps', () => {
  // reproducer: before the fixed-clock knots the two realisations were unrelated (RMS difference ≈ 1.3 m/s ≈ 2σ_w here)
  const run = (dt) => {
    const sim = new Simulator(buildVehicle(getPreset('tilt-2p2')), { dt, env: ENV_T, missionType: 'hover-gust', missionOpts: { hoverTime: 5 }, sensors: 'ideal', seed: 1 });
    sim.start();
    const out = [];
    while (sim.state.t < 4) { const t = sim.state.t; sim.stepOnce(); out.push([t + dt / 2, [...sim.envNow.windNED]]); }
    return out;
  };
  const fine = run(0.0005), coarse = run(0.002);
  // 0.5 ms samples sit at 0.25 and 0.75 ms of every knot segment: the segment line through them gives w(t) anywhere in it
  const seg = new Map();
  for (const [tq, w] of fine) { const k = Math.floor(tq / TURB_KNOT_DT + 1e-6); if (!seg.has(k)) seg.set(k, []); seg.get(k).push([tq, w]); }
  let se = 0, sw = 0, n = 0;
  for (const [tq, w] of coarse) {
    const s = seg.get(Math.floor(tq / TURB_KNOT_DT + 1e-6));
    if (!s || s.length < 2) continue;
    const f = (tq - s[0][0]) / (s[1][0] - s[0][0]);
    for (let j = 0; j < 3; j++) { const r = s[0][1][j] + f * (s[1][1][j] - s[0][1][j]); se += (w[j] - r) ** 2; }
    sw += w[2] ** 2; n++;
  }
  const rmsDiff = Math.sqrt(se / (3 * n)), rmsW = Math.sqrt(sw / n);
  assert.ok(rmsW > 0.2, `turbulence present (σ_w ${rmsW.toFixed(2)})`);
  assert.ok(rmsDiff < 0.01 * rmsW, `RMS difference ${rmsDiff.toExponential(2)} m/s vs σ_w ${rmsW.toFixed(3)} m/s`);
});

test('F04 simulator options: dt alone keeps the controller at 250 Hz; ctrlEvery / ctrlHz explicit; bad decimation throws', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const mk = (o) => new Simulator(model, { missionType: 'manual', ...o });
  const d = mk({});
  assert.equal(d.opts.dt, 0.002); assert.equal(d.opts.ctrlEvery, 2); assert.equal(d.ctrlHz, 250);
  for (const [dt, n] of [[0.004, 1], [0.001, 4], [0.0005, 8]]) {
    const s = mk({ dt });
    assert.equal(s.opts.ctrlEvery, n, `dt ${dt}`);
    assert.ok(Math.abs(s.ctrlHz - 250) < 1e-9);
  }
  assert.equal(mk({ dt: 0.001, ctrlEvery: 2 }).ctrlHz, 500, 'explicit ctrlEvery wins');
  assert.equal(mk({ dt: 0.001, ctrlHz: 500 }).opts.ctrlEvery, 2);
  assert.throws(() => mk({ dt: 0.003, ctrlHz: 250 }), /integer decimation/);
  assert.throws(() => mk({ dt: 0 }), /dt must be > 0/);
});

// --------------------------------------------------------------------------------------------- reproducibility
const REPRO = { env: { tempC: 15, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'auto', gusts: [], seed: 3 } }, missionType: 'hover-gust', missionOpts: { hoverTime: 1, takeoffAlt: 3 }, sensors: 'realistic', seed: 1 };
function flyKey(sim, tMax = 60) {
  sim.start();
  while (!sim.finished && !sim.crashed && sim.state.t < tMax) sim.step(0.5);
  return JSON.stringify({ t: sim.state.t, J: sim.state.usedJ, pos: sim.state.pos, q: sim.state.q, w: Array.from(sim.state.rotorW), fin: sim.finished });
}

test('F29 reproducibility: two fresh instances and a worker thread give bit-identical missions (worker-count independence)', async () => {
  const a = flyKey(new Simulator(buildVehicle(getPreset('tilt-2p2')), REPRO));
  const b = flyKey(new Simulator(buildVehicle(getPreset('tilt-2p2')), REPRO));   // warm module caches (rotor tables)
  assert.equal(a, b);
  const src = `
    import { parentPort, workerData } from 'node:worker_threads';
    const { Simulator } = await import(workerData.root + '/src/sim/simulator.js');
    const { buildVehicle } = await import(workerData.root + '/src/vehicle/builder.js');
    const { getPreset } = await import(workerData.root + '/src/vehicle/presets.js');
    const sim = new Simulator(buildVehicle(getPreset('tilt-2p2')), workerData.opts);
    sim.start();
    while (!sim.finished && !sim.crashed && sim.state.t < 60) sim.step(0.5);
    parentPort.postMessage(JSON.stringify({ t: sim.state.t, J: sim.state.usedJ, pos: sim.state.pos, q: sim.state.q, w: Array.from(sim.state.rotorW), fin: sim.finished }));`;
  const root = new URL('..', import.meta.url).href.replace(/\/$/, '');
  const c = await new Promise((resolve, reject) => {
    const w = new Worker(new URL(`data:text/javascript,${encodeURIComponent(src)}`), { workerData: { root, opts: REPRO } });
    w.once('message', (m) => { resolve(m); w.terminate(); });
    w.once('error', reject);
  });
  assert.equal(c, a);
});

// was a todo until simulator.js reset() rebuilt the controller and cleared _vf (audit F29); now a regular regression test
test('F29 reproducibility: reset() reproduces a fresh instance after a run that ended mid-flight', () => {
  // measured at f834703: the rerun after a reset in the back transition used 1.6 kJ (4 %) more than a fresh instance
  const model = buildVehicle(getPreset('tilt-2p2'));
  const opts = { ...REPRO, missionType: 'transition-test', missionOpts: { cruiseTime: 5, takeoffAlt: 15, hoverTime: 1 } };
  const fresh = flyKey(new Simulator(model, opts), 200);
  const s = new Simulator(model, opts);
  s.start();
  while (s.state.t < 22) s.step(0.5);   // interrupted in the back transition (UI reset button)
  s.reset();
  assert.equal(flyKey(s, 200), fresh);
});
