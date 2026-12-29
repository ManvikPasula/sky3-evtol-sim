// Flown structural loads of one mission (src/analysis/flownLoads.js) against the preliminary sizing of
// src/analysis/structures.js. PRELIMINARY: simulator loads vs screening allowables, not structural substantiation.
//
//   node scripts/flown-loads.js [preset] [missionType] [--map maps/x.json] [--parts parts.json] [--wind 8] [--winddir 90]
//        [--turb light|moderate|severe|auto|none] [--gust 5] [--temp 15] [--seed 1] [--json] [--csv out.csv]
//        With --map, each of --temp / --wind / --winddir / --turb / --gust overrides only that part of the map's environment.
//
// Prints, per section (boom / pod-beam / tail-boom roots, the main-wing root): peak bending moment and when it happened,
// the allowable bending moment from the E11 limit cases, the flown margin of safety, peak torsion / shear, and the
// fatigue screen (rainflow DEL at m = 10 and 4, flights to failure); the airborne load-factor range against LC2, the
// peak gear load factor against LC3 and the peak gyroscopic moment. --csv writes the bending-moment histories.
import fs from 'node:fs';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission } from '../src/sim/simulator.js';
import { loadPartsFile } from './lib/partsFile.js';
import { envFromFlags } from './lib/envFlags.js';
import { loadMissionMap } from '../src/sim/missionMap.js';
import '../src/analysis/flownLoads.js';   // registers the simulator option `loads`

const args = process.argv.slice(2);
const VALUE_FLAGS = new Set(['--map', '--parts', '--temp', '--wind', '--winddir', '--turb', '--gust', '--seed', '--csv']);
const flag = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (VALUE_FLAGS.has(`--${name}`) ? args[i + 1] : true) : def; };
const pos = args.filter((a, i) => !a.startsWith('--') && !(i > 0 && VALUE_FLAGS.has(args[i - 1])));
const preset = pos[0] || 'tilt-2p2';
const mapFile = flag('map', null);
const missionMap = mapFile ? JSON.parse(fs.readFileSync(mapFile, 'utf8')) : null;
const missionType = missionMap ? undefined : pos[1] || 'delivery';
const partsFile = flag('parts', null);
const model = buildVehicle(partsFile ? { ...getPreset(preset), parts: loadPartsFile(partsFile) } : getPreset(preset));

const opts = { loads: { keepHistory: true }, seed: Number(flag('seed', 1)) };
if (missionMap) opts.missionMap = missionMap; else opts.missionType = missionType;
// only the flags given override the environment (with --map the map's own wind and temperature are kept otherwise)
const env = envFromFlags(flag, { mapWind: missionMap ? loadMissionMap(missionMap).environment?.wind || null : null, gustAt: 30 });
if (env) opts.env = env;
const wind = env?.wind?.meanSpeed ?? (missionMap ? loadMissionMap(missionMap).environment?.wind?.speed ?? 0 : 0);
const dir = env?.wind?.meanDirDeg ?? (missionMap ? loadMissionMap(missionMap).environment?.wind?.dirDeg ?? 90 : 90);
const gust = env?.wind?.gusts?.[0]?.amplitude ?? 0;
const t0 = Date.now();
const { summary, sim } = runMission(model, opts);
const L = summary.loads;
if (flag('json', false)) { console.log(JSON.stringify(L, null, 2)); process.exit(0); }

const f = (x, d = 1, w = 7) => (x == null || !Number.isFinite(x) ? '—' : x.toFixed(d)).padStart(w);
console.log(`${preset} ${missionMap ? `map ${missionMap.name || mapFile}` : missionType}${wind ? `, wind ${wind} m/s from ${dir}°` : ''}${gust ? `, gust ${gust} m/s` : ''} — sim ${summary.simTime.toFixed(0)} s in ${((Date.now() - t0) / 1000).toFixed(1)} s${summary.crashed ? `  CRASHED: ${summary.crashReason}` : ''}`);
console.log(L.label);
console.log('\nsection              peak M (N·m)   at t (s)  allow (N·m)    MoS   torsion  shear (N)   DEL10   DEL4  flights to fail   design case');
for (const s of L.sections) {
  const ftf = s.fatigue?.flightsToFailure;
  console.log(`  ${s.id.padEnd(18)} ${f(s.peakBendingNm, 2, 10)} ${f(s.t, 1, 10)} ${f(s.allowableNm, 1, 12)} ${f(s.mosFlown, 2, 7)} ${f(s.peakTorsionNm, 2, 9)} ${f(s.peakShearN, 1, 9)} ${f(s.fatigue?.DEL, 2, 8)} ${f(s.fatigue?.DEL4, 2, 6)} ${(ftf == null ? '∞' : ftf > 1e9 ? '>1e9' : String(ftf)).padStart(16)}   ${s.governingDesignCase || ''}`);
}
const g = L.governing;
console.log(`\ngoverning: ${g ? `${g.id}, flown MoS ${g.mosFlown.toFixed(2)} at t = ${g.t.toFixed(1)} s` : '—'} → ${L.pass ? 'all flown margins ≥ 0' : 'NEGATIVE flown margin'}`);
console.log(`airborne load factor ${L.loadFactor.airborneMin?.toFixed(2)} … ${L.loadFactor.airborneMax?.toFixed(2)} g (design LC2 n = ${L.loadFactor.designLC2?.toFixed(2)})`);
console.log(`gear: peak ${L.gear.peakNormalN.toFixed(0)} N at t = ${L.gear.t.toFixed(1)} s, landing factor ${L.gear.landingFactor.toFixed(2)} (design LC3 n_L = ${L.gear.designLC3?.toFixed(2)}, margin ${L.gear.mos?.toFixed(2)})`);
console.log(`gyroscopic moment peak ${L.gyroscopic.peakNm.toFixed(2)} N·m (${L.gyroscopic.rotor})`);

const csv = flag('csv', null);
if (csv) {
  const mon = sim.loads, P = mon.peak;
  const cols = [...mon.sections.map((s) => s.id), ...(mon.wing ? ['wing root flap'] : [])];
  const hists = [...P.sections.map((s) => s.hist), ...(mon.wing ? [P.wing.hist] : [])];
  const n = Math.min(...hists.map((h) => h.length));
  const dt = (sim.opts.dt * sim.opts.ctrlEvery);
  const rows = [];
  for (let i = 0; i < n; i += 5) rows.push([(mon.t0 + i * dt).toFixed(3), ...hists.map((h) => h[i].toFixed(3))].join(','));
  fs.writeFileSync(csv, [['t', ...cols.map((c) => `"${c} Mb"`)].join(','), ...rows].join('\n'));
  console.log(`wrote ${csv} (bending moments, N·m, 50 Hz)`);
}
