// Tests for src/ui/autonomy.js (Autonomy view helpers, DOM-free): loop guard, compile errors with user line numbers,
// the templates flying headless on tilt-2p2 (raw-sensor hover hold ≥ 30 s; the built-in wrapper is bit-identical to the
// internal controller), the bundled map copy, the PX4 command line and run.json parsing.
//
// Run: node --test tests/ui-autonomy.test.js

import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator } from '../src/sim/simulator.js';
import { G0 } from '../src/core/math.js';
import {
  TEMPLATES, guardLoops, compileController, createAutonomyRun, px4Command, parseRunJson, hoverThrustSplit, BUILTIN_MAPS,
  mapBounds, parseFaults, frameFields,
} from '../src/ui/autonomy.js';
import { loadMissionMap } from '../src/sim/missionMap.js';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const quiet = { log() {}, warn() {}, error() {} };
let model = null;
const tilt = () => (model ||= buildVehicle(getPreset('tilt-2p2')));
const runTo = (run) => { while (run.step(1000) === 'running'); return run; };

test('guardLoops: guards while / for conditions and the while of do…while, leaves strings, comments and for…of alone', () => {
  const src = [
    'while (x < 3) x++;',
    'for (let i = 0; i < n; i++) {}',
    'for (;;) break;',
    'do { y--; } while (y > 0);',
    'const s = "while (true) {}"; // for (;;) {}',
    'for (const v of list) f(v);',
    'const r = /while (x)/;',
  ].join('\n');
  const g = guardLoops(src);
  assert.equal(g.split('\n').length, src.split('\n').length, 'line count unchanged');
  const L = g.split('\n');
  assert.equal(L[0], 'while (__guard() && (x < 3)) x++;');
  assert.equal(L[1], 'for (let i = 0; __guard() && ( i < n); i++) {}');
  assert.equal(L[2], 'for (; __guard();) break;');
  assert.equal(L[3], 'do { y--; } while (__guard() && (y > 0));');
  assert.equal(L[4], 'const s = "while (true) {}"; // for (;;) {}');
  assert.equal(L[5], 'for (const v of list) f(v);');
  assert.equal(L[6], 'const r = /while (x)/;');
  assert.doesNotThrow(() => new Function('__guard', 'let x = 0, n = 2, y = 2, list = [];const f = () => {};' + g));
});

test('a runaway loop in the controller ends the run with an error instead of hanging', () => {
  const code = 'function externalController(s, sim, dt) {\n  if (s.t > 0.1) { while (true) {} }\n  return null;\n}';
  const run = runTo(createAutonomyRun({ Simulator, model: tilt(), code, duration: 2, console: quiet, tickBudgetMs: 50 }));
  assert.equal(run.state, 'error');
  assert.match(run.error, /exceeded 50 ms|runaway/);
  assert.equal(run.errorLine, 2);
});

test('exceptions report the user-code line; a missing externalController is a compile error', () => {
  const code = ['let n = 0;', 'function externalController(s) {', '  n++;', '  if (n > 3) undefinedFunction();', '  return null;', '}'].join('\n');
  const run = runTo(createAutonomyRun({ Simulator, model: tilt(), code, duration: 1, console: quiet }));
  assert.equal(run.state, 'error');
  assert.match(run.error, /undefinedFunction/);
  assert.equal(run.errorLine, 4);
  assert.throws(() => compileController('function other() {}', { console: quiet }), /externalController/);
  assert.throws(() => compileController('function externalController( {', { console: quiet }), SyntaxError);
});

test('pass-through template: console captured, rotors stay stopped, no error', () => {
  const logs = [];
  const run = runTo(createAutonomyRun({ Simulator, model: tilt(), code: TEMPLATES.find((t) => t.id === 'pass').code, duration: 3, console: { log: (...a) => logs.push(a.join(' ')), warn() {}, error() {} }, channels: ['baro height (m)'] }));
  assert.equal(run.state, 'done');
  assert.equal(run.error, null);
  assert.ok(logs.some((l) => /^rotors:/.test(l)) && logs.some((l) => /^t = /.test(l)), logs.slice(0, 3).join(' | '));
  assert.ok(run.series.get('baro height (m)').v.length > 50 && run.series.get('baro height (m) (truth)').v.length > 50);
  assert.ok(run.series.get('accel z (m/s²)'), 'ctx.plot channel recorded');
  assert.ok(Math.hypot(...run.sim.state.vel) < 0.05 && run.sim.state.rotorW.every((w) => w < 1), "still on the pad");
});

test('raw-sensor hover template holds a hover on tilt-2p2 for 40 s (realistic sensors)', () => {
  const run = runTo(createAutonomyRun({ Simulator, model: tilt(), code: TEMPLATES.find((t) => t.id === 'hover').code, duration: 40, console: quiet }));
  assert.equal(run.state, 'done', run.error || '');
  assert.ok(!run.sim.crashed, run.sim.crashReason || '');
  assert.ok(run.sim.state.t >= 40 - 1e-6);
  const late = run.track.filter((p) => p[3] >= 10);   // 30 s of hover after the climb
  assert.ok(late.length > 600);
  for (const [n, e, h] of late) {
    assert.ok(h > 6 && h < 15, `height ${h.toFixed(2)} m`);
    assert.ok(Math.hypot(n, e) < 10, `position drift ${Math.hypot(n, e).toFixed(2)} m`);
  }
});

test('built-in wrapper returning ctx.builtin() unchanged is bit-identical to the internal controller', () => {
  const code = 'function externalController(s, sim, dt, ctx) { return ctx.builtin(); }';
  const run = runTo(createAutonomyRun({ Simulator, model: tilt(), code, duration: 25, console: quiet }));
  const ref = new Simulator(tilt(), { missionType: 'transition-test', seed: 1 });
  ref.start();
  while (ref.state.t < 25 - 1e-9 && !ref.crashed && !ref.finished) ref.step(0.02);
  assert.equal(run.state, 'done', run.error || '');
  assert.deepEqual(run.sim.state.pos, ref.state.pos);
  assert.equal(run.sim.log.length, ref.log.length);
  assert.deepEqual(run.sim.log.map((f) => f.phase), ref.log.map((f) => f.phase));
  assert.ok(TEMPLATES.find((t) => t.id === 'wrap').code.includes('ctx.builtin()'));
});

test('hoverThrustSplit balances the weight and the pitch moment about the CG', () => {
  const m = tilt();
  const T = hoverThrustSplit(m);
  const sum = T.reduce((a, b) => a + b, 0);
  const My = m.rotors.reduce((a, r, i) => a + r.hub[0] * T[i], 0);
  assert.ok(Math.abs(sum - m.mass * G0) < 1e-9 * sum);
  assert.ok(Math.abs(My) < 1e-9 * sum);
});

test('the bundled Stanford map is identical to maps/stanford-oval.json; mapBounds covers fence and track', () => {
  const file = JSON.parse(fs.readFileSync(path.join(root, 'maps/stanford-oval.json'), 'utf8'));
  assert.deepEqual(BUILTIN_MAPS['stanford-oval'], file);
  const map = loadMissionMap(file);
  const b = mapBounds(map, [[2000, 0, 10, 1]]);
  assert.ok(b.n0 < -700 && b.n1 > 2000 && b.e0 < -1600 && b.e1 > 900);
});

test('px4Command: preset, map, parts, options; parseRunJson / parseFaults', () => {
  const c = px4Command({ design: 'tilt-2p2@low-boom', mapFile: 'maps/stanford-oval.json', partsFile: 'my parts.json', thermal: true, loads: true, sensorProfile: 'ideal', seed: 3, duration: 600 });
  assert.equal(c, "node scripts/px4-sitl.js run tilt-2p2@low-boom --map maps/stanford-oval.json --launch --px4 <PX4-Autopilot> --auto --speed 0 --sensors ideal --seed 3 --duration 600 --parts 'my parts.json' --thermal --loads --out run.json");
  const r = parseRunJson({ stats: { simS: 2 }, summary: { crashed: false }, log: [{ t: 0, pos: [0, 0, -1], alt: 1, airspeed: 0 }, { t: 0.02, pos: [0.1, 0, -1.1], alt: 1.1, airspeed: 0.2 }] });
  assert.equal(r.source, 'px4');
  assert.equal(r.track.length, 2);
  assert.deepEqual(frameFields(r.frames), ['alt', 'airspeed']);
  assert.throws(() => parseRunJson({ summary: {} }), /no telemetry log/);
  assert.deepEqual(parseFaults(''), []);
  assert.deepEqual(parseFaults('[{"sensor":"gnss","type":"off","t0":1,"t1":2}]'), [{ sensor: 'gnss', type: 'off', t0: 1, t1: 2 }]);
  assert.throws(() => parseFaults('{"sensor":"gnss"}'), /array/);
});
