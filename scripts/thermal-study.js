// Thermal study: fly a mission with the thermal network (src/physics/thermal.js) and report motor, ESC, battery and
// bay temperatures against their limits.
//
//   node scripts/thermal-study.js [preset] [missionType] [--temp 35] [--sweep 15,25,35,45] [--hover 300]
//        [--map maps/x.json] [--parts parts.json] [--esc bay|slipstream] [--inlet 4] [--soak 50] [--trace 30]
//        [--csv out.csv] [--json]
//   --temp      ambient at the field (°C, default 25; a map's environment.tempC otherwise)
//   --sweep     several ambients, one run each: the peak temperatures per ambient (find the hot-day margin)
//   --hover     hover time of the 'hover-endurance' mission (s), the worst case for cooling (default mission)
//   --esc       ESC placement for every rotor: in the prop slipstream (default) or inside the fuselage bay
//   --inlet     bay cooling inlet area (cm², default 4)
//   --soak      initial temperature of every node (°C), e.g. a vehicle sitting in the sun before take-off
//   --trace     print the temperatures every N seconds
//   --csv       write the per-frame temperatures
import fs from 'node:fs';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission } from '../src/sim/simulator.js';
import { loadPartsFile } from '../src/vehicle/parts.js';

const args = process.argv.slice(2);
const VALUE_FLAGS = new Set(['--temp', '--sweep', '--hover', '--map', '--parts', '--esc', '--inlet', '--soak', '--trace', '--csv']);
const flag = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (VALUE_FLAGS.has(`--${name}`) ? args[i + 1] : true) : def; };
const pos = args.filter((a, i) => !a.startsWith('--') && !(i > 0 && VALUE_FLAGS.has(args[i - 1])));
const preset = pos[0] || 'tilt-2p2';
const mapFile = flag('map', null);
const missionMap = mapFile ? JSON.parse(fs.readFileSync(mapFile, 'utf8')) : null;
const missionType = missionMap ? undefined : pos[1] || 'hover-endurance';
const partsFile = flag('parts', null);
const params = partsFile ? { ...getPreset(preset), parts: loadPartsFile(partsFile) } : getPreset(preset);
const model = buildVehicle(params);

const thermalCfg = {};
if (flag('esc', null)) thermalCfg.esc = { placement: flag('esc') };
if (flag('inlet', null)) thermalCfg.bay = { inletArea: Number(flag('inlet')) * 1e-4 };
if (flag('soak', null)) thermalCfg.initialC = Number(flag('soak'));
const temps = flag('sweep', null) ? flag('sweep').split(',').map(Number) : [flag('temp', null) != null ? Number(flag('temp')) : missionMap?.environment?.tempC ?? 25];

const fmt = (x) => (x == null ? '—' : x.toFixed(1).padStart(6));
const results = [];
for (const tempC of temps) {
  const t0 = Date.now();
  const opts = { thermal: thermalCfg, env: { tempC } };
  if (missionMap) opts.missionMap = missionMap;
  else { opts.missionType = missionType; opts.missionOpts = { hoverTime: Number(flag('hover', 300)) }; }
  const { summary, log } = runMission(model, opts);
  const th = summary.thermal;
  const ev = summary.events.filter((e) => /^thermal-/.test(e.type));
  results.push({ tempC, summary, th, ev, log });
  if (flag('json', false)) continue;
  console.log(`\n=== ${preset} ${missionMap ? `map ${missionMap.name || mapFile}` : missionType} at ${tempC} °C — sim ${summary.simTime.toFixed(0)} s (${((Date.now() - t0) / 1000).toFixed(1)} s wall)${summary.crashed ? ` CRASHED: ${summary.crashReason}` : ''}`);
  const L = th.limits;
  console.log(`  node          peak °C (warn / limit)         per rotor`);
  const row = (name, arr, key) => console.log(`  ${name.padEnd(12)} ${fmt(Math.max(...arr.map((x) => x.maxC)))}  (${L[key][0]} / ${L[key][1]})`.padEnd(46) + arr.map((x) => `${x.rotor} ${x.maxC.toFixed(1)}`).join(', '));
  row('winding', th.winding, 'winding');
  row('stator', th.stator, 'stator');
  row('ESC', th.esc, 'esc');
  console.log(`  battery core ${fmt(th.battCore.maxC)}  (${L.battCore[0]} / ${L.battCore[1]})   surface ${th.battSurf.maxC.toFixed(1)}  bay air ${th.bay.maxC.toFixed(1)} (${L.bay[0]} / ${L.bay[1]})`);
  const hk = Object.entries(th.heatJ).map(([k, v]) => `${k} ${(v / 1000).toFixed(1)}`).join(', ');
  console.log(`  heat released (kJ): ${hk}`);
  if (Object.keys(th.timeOverLimitS).length) console.log(`  time over limit (s): ${Object.entries(th.timeOverLimitS).map(([k, v]) => `${k} ${v.toFixed(0)}`).join(', ')}`);
  console.log(`  events: ${ev.length ? ev.map((e) => `${e.t.toFixed(0)} s ${e.type.replace('thermal-', '')} ${e.node}${e.rotor ? ` (${e.rotor})` : ''} ${e.tempC} °C`).join('; ') : 'none'}`);
  const trace = Number(flag('trace', 0));
  if (trace > 0) {
    console.log('     t  mode      V   wind°C(max)  stator  ESC(max)  batt core  bay');
    let next = 0;
    for (const f of log) {
      if (f.t < next || !f.thermal) continue;
      next += trace;
      const T = f.thermal;
      console.log(`  ${f.t.toFixed(0).padStart(4)}  ${String(f.mode).padEnd(7)} ${f.airspeed.toFixed(1).padStart(5)} ${fmt(Math.max(...T.winding))}     ${fmt(Math.max(...T.stator))} ${fmt(Math.max(...T.esc))}   ${fmt(T.battCore)}  ${fmt(T.bay)}`);
    }
  }
}
if (temps.length > 1 && !flag('json', false)) {
  console.log('\nambient °C   winding  stator     ESC  batt core   bay   status');
  for (const r of results) {
    const th = r.th, mx = (a) => Math.max(...a.map((x) => x.maxC));
    const lim = r.ev.filter((e) => e.type === 'thermal-limit').map((e) => e.node);
    const warn = r.ev.filter((e) => e.type === 'thermal-warning').map((e) => e.node);
    console.log(`  ${String(r.tempC).padStart(6)}    ${fmt(mx(th.winding))}  ${fmt(mx(th.stator))}  ${fmt(mx(th.esc))}     ${fmt(th.battCore.maxC)}  ${fmt(th.bay.maxC)}   ${lim.length ? 'OVER LIMIT: ' + [...new Set(lim)].join(', ') : warn.length ? 'warning: ' + [...new Set(warn)].join(', ') : 'ok'}`);
  }
}
if (flag('json', false)) console.log(JSON.stringify(results.map((r) => ({ tempC: r.tempC, thermal: r.th, events: r.ev, crashed: r.summary.crashed })), null, 2));
const csv = flag('csv', null);
if (csv) {
  const r = results[results.length - 1];
  const n = model.rotors.length;
  const head = ['t', 'mode', 'airspeed', ...[...Array(n).keys()].flatMap((i) => [`winding${i}`, `stator${i}`, `esc${i}`]), 'battCore', 'battSurf', 'bay'];
  const rows = r.log.filter((f) => f.thermal).map((f) => [f.t.toFixed(2), f.mode, f.airspeed.toFixed(2), ...[...Array(n).keys()].flatMap((i) => [f.thermal.winding[i], f.thermal.stator[i], f.thermal.esc[i]].map((v) => v.toFixed(2))), f.thermal.battCore.toFixed(2), f.thermal.battSurf.toFixed(2), f.thermal.bay.toFixed(2)].join(','));
  fs.writeFileSync(csv, [head.join(','), ...rows].join('\n'));
  console.log(`wrote ${csv}`);
}
