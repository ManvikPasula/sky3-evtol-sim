// Audit G9: the F20 endurance-budget fields (landing T/W incl. moment-balanced, reserve, pack limits, budget status) and the
// trim status reach the trade study metrics, the requirement grading (SKY3-009a at the landing state as well as take-off)
// and scripts/physics-metrics.js. ≈ 4 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { checkRequirements } from '../src/analysis/requirements.js';
import { evaluatePreset } from '../src/analysis/tradestudy.js';

test('G9: SKY3-009a graded at take-off AND at the landing state (one row per id); budget status / reserve in SKY3-001', () => {
  const m = buildVehicle(getPreset('quadplane'));
  const base = { tw: 1.9, twBalanced: 1.7, twLanding: 1.72, twBalancedLanding: 1.55, twLandingMin: 1.45, landingSocEc: 0.31,
    enduranceMin: 50, enduranceStatus: 'complete', enduranceLimitsOk: false, enduranceViolations: ['above-continuous-rating'], reserveHoverMin: 3.2, reserveWh: 9.1 };
  const rows = checkRequirements(m, base);
  const ids = rows.map((r) => r.id);
  assert.equal(new Set(ids).size, ids.length, 'one row per requirement id');
  const t9 = rows.find((r) => r.id === 'SKY3-009a');
  // take-off passes, the landing state is below 1.8 → warn (off-reference state), value names both
  assert.equal(t9.status, 'warn');
  assert.match(t9.value, /^take-off 1\.90 .*; landing state 1\.72 \(moment-balanced 1\.55, worst temperature case 1\.45, SoC 31 %\)$/);
  assert.match(t9.note, /landing state .* 1\.72 < 1\.8/);
  // the landing state cannot rescue a take-off failure; a moment-balanced landing value < 1.3 fails
  assert.equal(checkRequirements(m, { ...base, tw: 1.79 }).find((r) => r.id === 'SKY3-009a').status, 'fail');
  assert.equal(checkRequirements(m, { ...base, twBalancedLanding: 1.25 }).find((r) => r.id === 'SKY3-009a').status, 'fail');
  assert.equal(checkRequirements(m, { ...base, twLanding: 1.81, twBalancedLanding: 1.7 }).find((r) => r.id === 'SKY3-009a').status, 'pass');
  // SKY3-001: pack limits violated on the budget → warn although 50 min ≥ 45; reserve and violation shown
  const b = rows.find((r) => r.id === 'SKY3-001');
  assert.equal(b.status, 'warn');
  assert.match(b.value, /above-continuous-rating/);
  assert.match(b.value, /3\.2 hover-min/);
  assert.match(b.note, /reserve 9\.1 Wh/);
  assert.equal(checkRequirements(m, { ...base, enduranceLimitsOk: true }).find((r) => r.id === 'SKY3-001').status, 'pass');
  // without the budget fields nothing extra is graded
  const plain = checkRequirements(m, { tw: 1.9, enduranceMin: 50 });
  assert.equal(plain.find((r) => r.id === 'SKY3-009a').value, '1.90');
  assert.ok(!/reserve/.test(plain.find((r) => r.id === 'SKY3-001').value));
});

test('G9: trade-study metrics carry the budget and trim-status fields; physics-metrics lists them', () => {
  const ev = evaluatePreset(getPreset('tilt-2p2'), {}, { quick: true, cache: false });
  const m = ev.metrics;
  assert.equal(m.enduranceStatus, 'complete');
  assert.equal(typeof m.enduranceLimitsOk, 'boolean');
  for (const k of ['twLanding', 'twBalancedLanding', 'twLandingMin', 'reserveHoverMin', 'reserveWh', 'landingSocEc']) assert.ok(Number.isFinite(m[k]), k);
  assert.ok(m.twLanding < m.tw, 'less thrust at the landing state than at take-off (charge drawn)');
  assert.ok(m.twLandingMin <= m.twLanding);
  assert.equal(m.hoverTrimStatus, 'feasible');
  assert.equal(m.cruiseTrimStatus, 'feasible');
  const src = fs.readFileSync(new URL('../scripts/physics-metrics.js', import.meta.url), 'utf8');
  for (const k of ['twLanding', 'twBalancedLanding', 'reserveHoverMin', 'enduranceLimitsOk', 'cruiseTrimStatus', 'flownLimitsOk', 'flownMaxPowerBalanceResidualRel']) assert.ok(src.includes(`'${k}'`) || src.includes(`row.${k}`), k);
});
