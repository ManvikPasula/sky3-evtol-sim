// Key design metrics for before/after comparisons of physics changes.
//   node scripts/physics-metrics.js [ids|main|all] [--fly] [--json out.json] [--compare base.json]
// main (default) = tilt-2p2, quadplane, tailsitter-quad. Trim metrics come from the quick trade-study evaluation
// (src/analysis/tradestudy.js evaluatePreset); --fly also flies a calm transition-test (mission sensors, seed 0) and
// records flown energy, steady powers and the physics cost per simulated second. --compare prints the change of every
// numeric field against an earlier --json file.
import fs from 'node:fs';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { evaluatePreset, MISSION_SENSORS } from '../src/analysis/tradestudy.js';
import { runMission } from '../src/sim/simulator.js';

const args = process.argv.slice(2);
const flag = (name) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : null; };
const sel = args.find((a, i) => !a.startsWith('--') && !(i > 0 && ['--json', '--compare'].includes(args[i - 1]))) || 'main';
const ids = sel === 'all' ? PRESETS.map((p) => p.id) : sel === 'main' ? ['tilt-2p2', 'quadplane', 'tailsitter-quad'] : sel.split(',');
const fly = !!flag('fly');

const KEYS = ['mtow', 'hoverW', 'cruiseW', 'cruiseV', 'vStall', 'missionEnergyWh', 'tw', 'twBalanced', 'twCold', 'twWorst',
  'enduranceMin', 'enduranceColdMin', 'enduranceColdWarmMin', 'staticMarginPct', 'cellA', 'cruiseWhPerKm',
  // F20 budget fields (G9): landing T/W (incl. moment-balanced, worst temperature case), reserve, pack limits, budget and trim status
  'twLanding', 'twBalancedLanding', 'twLandingMin', 'reserveHoverMin', 'reserveWh', 'landingSocEc'];
const STATUS_KEYS = ['enduranceStatus', 'enduranceLimitsOk', 'hoverTrimStatus', 'cruiseTrimStatus'];

const out = {};
for (const id of ids) {
  const params = getPreset(id);
  const t0 = Date.now();
  const ev = evaluatePreset(params, {}, { quick: true, cache: false });
  const m = { ...(ev.metrics || {}) };
  const d = buildVehicle(params).derived || {};
  m.hoverW = m.hoverPowerW; m.cruiseW = m.cruisePowerW; m.cellA = m.fullThrottleCellA;
  const sm = d.staticMargin ?? d.staticMarginEst;
  m.staticMarginPct = Number.isFinite(sm) ? 100 * sm : null;
  const row = {};
  for (const k of KEYS) row[k] = Number.isFinite(m[k]) ? m[k] : null;
  for (const k of STATUS_KEYS) row[k] = m[k] ?? null;
  row.trimWallS = (Date.now() - t0) / 1000;
  if (fly) {
    const model = buildVehicle(params);
    const t1 = Date.now();
    const { summary: s } = runMission(model, { env: { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } }, missionType: 'transition-test',
      sensors: { ...MISSION_SENSORS }, seed: 0, missionOpts: { cruiseSpeed: model.control?.cruiseSpeed, cruiseTime: 30 }, maxTime: 300 });
    const wall = (Date.now() - t1) / 1000;
    row.flownWh = s.totalWh; row.flownFinished = !!s.finished && !s.crashed;
    row.flownHoverSteadyW = s.hoverSteadyPowerW ?? null; row.flownCruiseSteadyW = s.cruiseSteadyPowerW ?? null;
    row.flownTouchdownVz = s.touchdownVz ?? null; row.flownSimS = s.simTime;
    // flown battery integrity / limits (summary.battery, F01/F02): pack limits respected, bus power-balance residual
    row.flownLimitsOk = s.battery ? s.battery.limitsOk ?? null : null;
    row.flownMaxPowerBalanceResidualRel = s.battery ? s.battery.maxPowerBalanceResidualRel ?? null : null;
    row.flownStatus = s.resultStatus ? s.resultStatus.status : null;
    row.wallPerSimS = s.simTime > 0 ? wall / s.simTime : null;
  }
  out[id] = row;
}

const fmt = (x) => (x == null ? '—' : Math.abs(x) >= 100 ? x.toFixed(1) : x.toFixed(3));
const base = flag('compare') ? JSON.parse(fs.readFileSync(flag('compare'), 'utf8')) : null;
for (const [id, row] of Object.entries(out)) {
  console.log(`\n${id}`);
  for (const [k, v] of Object.entries(row)) {
    if (typeof v !== 'number') { console.log(`  ${k.padEnd(22)} ${v}`); continue; }
    const b = base && base[id] && typeof base[id][k] === 'number' ? base[id][k] : null;
    const d = b != null && b !== 0 ? ` (was ${fmt(b)}, ${((100 * (v - b)) / Math.abs(b)).toFixed(2)} %)` : '';
    console.log(`  ${k.padEnd(22)} ${fmt(v)}${d}`);
  }
}
if (flag('json')) fs.writeFileSync(flag('json'), JSON.stringify(out, null, 2));
