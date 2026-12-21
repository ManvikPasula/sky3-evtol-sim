// Tests for the DOM-free helpers of src/ui/panels.js: UI state → simulator options conversions
// (environment, mission), nominal pack energy and the compact tilt read-out.
//
// Run: node --test tests/ui-panels.test.js

import test from 'node:test';
import assert from 'node:assert/strict';
import { envForSim, missionForSim, nominalPackWh, tiltText, DEFAULT_UI_ENV, DEFAULT_UI_MISSION } from '../src/ui/panels.js';

test('envForSim: gust only when the amplitude is positive, fields passed through', () => {
  const e0 = envForSim(DEFAULT_UI_ENV);
  assert.deepEqual(e0.wind.gusts, [], 'zero-amplitude gust is dropped');
  assert.equal(e0.tempC, DEFAULT_UI_ENV.tempC);
  assert.equal(e0.elevation, DEFAULT_UI_ENV.elevation);
  const ui = { tempC: -10, elevation: 1500, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'moderate' }, gust: { amplitude: 3.5, tStart: 25, duration: 3, dirDeg: 90, vertical: 1 } };
  const e = envForSim(ui);
  assert.deepEqual(e, { tempC: -10, elevation: 1500, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'moderate', gusts: [{ tStart: 25, duration: 3, amplitude: 3.5, dirDeg: 90, vertical: true }] } });
});

test('missionForSim: heading degrees → radians, hover time only for the gust test, manual maps to a valid type', () => {
  const m = missionForSim({ ...DEFAULT_UI_MISSION, heading: 90 });
  assert.equal(m.missionType, 'transition-test');
  assert.ok(Math.abs(m.missionOpts.heading - Math.PI / 2) < 1e-15);
  assert.equal(m.missionOpts.hoverTime, undefined);
  assert.equal(m.missionOpts.takeoffAlt, DEFAULT_UI_MISSION.takeoffAlt);
  const g = missionForSim({ ...DEFAULT_UI_MISSION, type: 'hover-gust', hoverTime: 45 });
  assert.equal(g.missionType, 'hover-gust');
  assert.equal(g.missionOpts.hoverTime, 45);
  const man = missionForSim({ ...DEFAULT_UI_MISSION, type: 'manual' });
  assert.equal(man.missionType, 'transition-test');
  assert.equal(man.manual, true);
});

test('nominalPackWh: S·P·Ah·V_nom (3.6 V Li-ion, 3.7 V LiPo)', () => {
  // 6S4P Molicel P45B: 24 × 4.5 Ah × 3.6 V = 388.8 Wh (research 05: "389 Wh nominal")
  assert.ok(Math.abs(nominalPackWh({ S: 6, P: 4, cellAh: 4.5, chemistry: 'liion' }) - 388.8) < 1e-9);
  assert.ok(Math.abs(nominalPackWh({ S: 4, P: 1, cellAh: 5, chemistry: 'lipo' }) - 74) < 1e-9);
  assert.ok(Number.isNaN(nominalPackWh({ S: 6 })));
  assert.ok(Number.isNaN(nominalPackWh(null)));
});

test('tiltText: single value when servos agree within 1°, otherwise the range', () => {
  assert.equal(tiltText([90, 90.4]), '90');
  assert.equal(tiltText([0, 0, -8]), '-8…0');
  assert.equal(tiltText([45]), '45');
  assert.equal(tiltText([]), '\u2014');
  assert.equal(tiltText(null), '\u2014');
  assert.equal(tiltText([NaN, 30]), '30');
});
