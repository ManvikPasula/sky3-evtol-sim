// Tests for the pure (DOM-free) parts of src/ui/plots.js: nice-number axis ticks (Heckbert 1990),
// the ring buffer used by the strip charts, min/max column decimation and phase banding.
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  niceNum, niceTicks, tickLabel, RingBuffer, visibleRange, minMaxBuckets, phaseSegments,
  phaseColor, colorWithAlpha, PHASE_COLORS,
} from '../src/ui/plots.js';

const isNice = (step) => {
  const e = Math.floor(Math.log10(step) + 1e-12);
  const f = step / 10 ** e;
  return [1, 2, 5, 10].some((n) => Math.abs(f - n) < 1e-9);
};

test('niceNum returns {1,2,5,10}·10^k and brackets the input', () => {
  for (const x of [0.0013, 0.37, 1, 1.4, 2.6, 7.2, 13, 99, 1234, 5e7]) {
    const up = niceNum(x, false);   // ceiling variant: ≥ x
    const rd = niceNum(x, true);    // rounding variant: within a factor 2 of x
    assert.ok(isNice(up), `ceil ${x} → ${up}`);
    assert.ok(isNice(rd), `round ${x} → ${rd}`);
    assert.ok(up >= x * (1 - 1e-12), `ceil ${x} → ${up} < x`);
    assert.ok(rd / x <= 2.01 && x / rd <= 2.01, `round ${x} → ${rd}`);
  }
  assert.equal(niceNum(0, true), 1);   // degenerate → 1
  assert.equal(niceNum(-3, true), 1);
});

test('niceTicks: loose labelling contract (covers range, nice step, ≤ maxTicks intervals)', () => {
  // published example (Heckbert, Graphics Gems I): range 105..543 with ~5 ticks → 100..600 step 100
  const h = niceTicks(105, 543, 5);
  assert.equal(h.step, 100);
  assert.equal(h.min, 100);
  assert.equal(h.max, 600);
  // randomised property test (deterministic LCG)
  let seed = 12345;
  const rnd = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
  for (let k = 0; k < 500; k++) {
    const a = (rnd() - 0.5) * 10 ** (rnd() * 8 - 3);
    const b = a + rnd() * 10 ** (rnd() * 8 - 3);
    const maxT = 2 + Math.floor(rnd() * 9);
    const r = niceTicks(a, b, maxT);
    assert.ok(r.min <= a + 1e-9 * Math.abs(a) && r.max >= b - 1e-9 * Math.abs(b), `cover ${a}..${b}`);
    assert.ok(isNice(r.step), `step ${r.step}`);
    const n = Math.round((r.max - r.min) / r.step);
    assert.ok(n <= maxT, `intervals ${n} > ${maxT}`);
    assert.equal(r.ticks.length, n + 1);
    // ticks are multiples of the step and evenly spaced
    for (let i = 1; i < r.ticks.length; i++) {
      assert.ok(Math.abs(r.ticks[i] - r.ticks[i - 1] - r.step) <= 1e-6 * r.step);
    }
    assert.ok(Math.abs(r.min / r.step - Math.round(r.min / r.step)) < 1e-6);
  }
});

test('niceTicks handles degenerate and swapped ranges', () => {
  const z = niceTicks(0, 0, 5);
  assert.ok(z.min < 0 && z.max > 0);
  const c = niceTicks(50, 50, 5);
  assert.ok(c.min <= 45 && c.max >= 55);
  const s = niceTicks(10, -10, 4);
  assert.ok(s.min <= -10 && s.max >= 10);
  const nan = niceTicks(NaN, 3, 4);
  assert.ok(Number.isFinite(nan.min) && Number.isFinite(nan.max));
});

test('tickLabel uses just enough decimals and never prints -0', () => {
  assert.equal(tickLabel(0.30000000000000004, 0.1), '0.3');
  assert.equal(tickLabel(-0.00001, 0.5), '0.0');
  assert.equal(tickLabel(1500, 500), '1500');
  assert.equal(tickLabel(0.025, 0.005), '0.025');
});

test('RingBuffer: push, wrap-around order, typed storage and monotonic reset', () => {
  const b = new RingBuffer(5, 2);
  for (let i = 0; i < 8; i++) b.push(i * 0.1, [i, -i], i < 4 ? 'hover' : 'cruise');
  assert.equal(b.length, 5);
  // oldest retained sample is #3
  assert.ok(Math.abs(b.time(0) - 0.3) < 1e-12);
  assert.equal(b.value(0, 0), 3);
  assert.equal(b.value(1, 4), -7);
  assert.equal(b.phase(0), 'hover');
  assert.equal(b.phase(4), 'cruise');
  assert.ok(Math.abs(b.lastTime() - 0.7) < 1e-12);
  // time going backwards (simulation reset) clears the buffer
  b.push(0, [1, 1], 'ground');
  assert.equal(b.length, 1);
  assert.equal(b.phase(0), 'ground');
  // missing / non-numeric values are NaN
  b.push(0.1, [undefined, 'x'], 'ground');
  assert.ok(Number.isNaN(b.value(0, 1)) && Number.isNaN(b.value(1, 1)));
});

test('RingBuffer lowerBound / nearest are correct binary searches across the wrap point', () => {
  const b = new RingBuffer(64, 1);
  for (let i = 0; i < 100; i++) b.push(i * 0.02, [i], '');
  // retained t = 0.72 .. 1.98
  assert.equal(b.lowerBound(-1), 0);
  assert.equal(b.lowerBound(10), b.length);
  for (let k = 0; k < 64; k++) {
    const t = b.time(k);
    assert.equal(b.lowerBound(t), k);
    assert.equal(b.lowerBound(t - 0.005), k);
    assert.equal(b.nearest(t + 0.009), k);
    if (k < 63) assert.equal(b.nearest(t + 0.011), k + 1);
  }
  assert.equal(new RingBuffer(4, 1).nearest(1), -1);
});

test('visibleRange returns the exact extrema of the samples in the window', () => {
  const b = new RingBuffer(1000, 2);
  for (let i = 0; i <= 500; i++) {
    const t = i * 0.02;
    b.push(t, [Math.sin(t), i === 250 ? NaN : 2 * Math.cos(t)], '');
  }
  const { min, max } = visibleRange(b, [0], 0, 10);
  assert.ok(Math.abs(max - 1) < 1e-3 && Math.abs(min + 1) < 1e-3);
  const r2 = visibleRange(b, [0, 1], 1, 2); // sin in [0.84,1], 2cos in [-0.83, 1.08]
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i <= 500; i++) {
    const t = i * 0.02;
    if (t < 1 - 1e-12 || t > 2 + 1e-12) continue;
    for (const v of [Math.sin(t), 2 * Math.cos(t)]) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  }
  assert.ok(Math.abs(r2.min - lo) < 1e-12 && Math.abs(r2.max - hi) < 1e-12);
});

test('minMaxBuckets preserves spikes, first/last values and per-column extrema (M4 envelope)', () => {
  const b = new RingBuffer(5000, 1);
  const N = 4000;
  for (let i = 0; i < N; i++) b.push(i * 0.01, [i === 1234 ? 50 : Math.sin(i * 0.01)], '');
  const cols = 100;
  const out = minMaxBuckets(b, 0, 0, (N - 1) * 0.01, cols);
  assert.equal(out.length, 4 * cols);
  // the single-sample spike must survive decimation
  let gmax = -Infinity;
  for (let c = 0; c < cols; c++) gmax = Math.max(gmax, out[4 * c + 1]);
  assert.equal(gmax, 50);
  // brute-force check of every bucket
  const span = (N - 1) * 0.01;
  const ref = Array.from({ length: cols }, () => ({ min: Infinity, max: -Infinity, first: NaN, last: NaN }));
  for (let i = 0; i < N; i++) {
    const t = b.time(i);
    let k = Math.floor(((t - 0) * cols) / span);
    if (k >= cols) k = cols - 1;
    const v = b.value(0, i);
    const r = ref[k];
    if (Number.isNaN(r.first)) r.first = v;
    r.last = v;
    r.min = Math.min(r.min, v);
    r.max = Math.max(r.max, v);
  }
  for (let c = 0; c < cols; c++) {
    assert.equal(out[4 * c], ref[c].min);
    assert.equal(out[4 * c + 1], ref[c].max);
    assert.equal(out[4 * c + 2], ref[c].first);
    assert.equal(out[4 * c + 3], ref[c].last);
  }
  // reuse of the output array and empty buckets → NaN
  const out2 = minMaxBuckets(b, 0, 100, 200, 10, out);
  assert.equal(out2, out);
  assert.ok(Number.isNaN(out2[0]));
});

test('phaseSegments: contiguous bands clipped to the window, boundaries at sample times', () => {
  const b = new RingBuffer(1000, 1);
  const phases = [['takeoff', 0, 5], ['hover', 5, 9], ['front', 9, 15], ['cruise', 15, 30]];
  for (let t = 0; t <= 30 + 1e-9; t += 0.5) {
    const ph = phases.find(([, a, z]) => t >= a && t < z)?.[0] ?? 'cruise';
    b.push(t, [0], ph);
  }
  const segs = phaseSegments(b, 7, 20);
  assert.deepEqual(segs.map((s) => s.phase), ['hover', 'front', 'cruise']);
  assert.equal(segs[0].t0, 7);
  assert.equal(segs[0].t1, 9);
  assert.equal(segs[1].t0, 9);
  assert.equal(segs[1].t1, 15);
  assert.equal(segs[2].t1, 20);
  // bands tile the window without gaps or overlaps
  for (let i = 1; i < segs.length; i++) assert.equal(segs[i].t0, segs[i - 1].t1);
});

test('phaseColor maps simulator modes/phases to the documented palette', () => {
  assert.equal(phaseColor('takeoff'), PHASE_COLORS.takeoff);
  assert.equal(phaseColor('hover'), PHASE_COLORS.hover);
  assert.equal(phaseColor('front'), PHASE_COLORS.front);
  assert.equal(phaseColor('front-transition'), PHASE_COLORS.front);
  assert.equal(phaseColor('cruise'), PHASE_COLORS.cruise);
  assert.equal(phaseColor('fw'), PHASE_COLORS.cruise);
  assert.equal(phaseColor('back'), PHASE_COLORS.back);
  assert.equal(phaseColor('land'), PHASE_COLORS.land);
  assert.equal(phaseColor('landed'), PHASE_COLORS.landed);
  assert.equal(phaseColor('ground'), PHASE_COLORS.landed);
  assert.equal(phaseColor('crash'), PHASE_COLORS.crash);
  assert.equal(phaseColor(''), PHASE_COLORS.other);
  assert.equal(phaseColor(undefined), PHASE_COLORS.other);
});

test('colorWithAlpha converts #rgb / #rrggbb and passes through other colour strings', () => {
  assert.equal(colorWithAlpha('#3b82f6', 0.5), 'rgba(59,130,246,0.5)');
  assert.equal(colorWithAlpha('#fff', 1), 'rgba(255,255,255,1)');
  assert.equal(colorWithAlpha('red', 0.2), 'red');
});
