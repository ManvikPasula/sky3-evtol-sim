// Headless mission runner:  node scripts/run-mission.js [presetId|all] [missionType] [--wind 6.5] [--winddir 90] [--temp 15]
//   [--cruise 18] [--sensors realistic|ideal] [--gust 3.5] [--csv out.csv] [--trace]
//   [--parts parts.json]  CAD / drone-com parts file (src/vehicle/parts.js; see scripts/parts.js)
//   [--map maps/x.json]   mission map: home, terrain, obstacles, geofence, wind and the mission (missionType 'custom').
//                         With a map, --temp / --wind / --winddir / --gust override only those fields of the map's
//                         environment; the positional mission, --cruise and --cruiseTime do not apply (the map has its
//                         own mission and speeds) and --maxTime defaults to 1200 s
// --winddir = direction the wind comes FROM (deg, 0 = north = head wind on the default northbound mission track);
// --gust = discrete 1-cos gust amplitude (m/s, 3 s at t = 25 s, from --winddir; default 3.5 for hover-gust in wind).
// For the full robustness matrix use scripts/validate.js.
import fs from 'node:fs';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission } from '../src/sim/simulator.js';
import { loadPartsFile } from './lib/partsFile.js';
import { envFromFlags } from './lib/envFlags.js';
import { loadMissionMap } from '../src/sim/missionMap.js';

const args = process.argv.slice(2);
const flag = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : def; };
const positional = args.filter((a, i) => !a.startsWith('--') && !(i > 0 && args[i - 1].startsWith('--') && !['--trace'].includes(args[i - 1])));
const partsFile = flag('parts', null);
const mapFile = flag('map', null);
const parts = partsFile ? loadPartsFile(partsFile) : null;
const missionMap = mapFile ? loadMissionMap(JSON.parse(fs.readFileSync(mapFile, 'utf8'))) : null;
if (missionMap) {
  for (const w of missionMap.warnings) console.log(`map: ${w}`);
  const ignored = [positional[1] && 'the positional mission', flag('cruise', null) && '--cruise', flag('cruiseTime', null) && '--cruiseTime'].filter(Boolean);
  if (ignored.length) console.log(`map: ${ignored.join(', ')} ignored (the map defines the mission)`);
}
const id = positional[0] || 'tilt-2p2';
const missionType = missionMap ? 'custom (map)' : positional[1] || 'transition-test';
const wind = Number(flag('wind', 0));
const temp = Number(flag('temp', 15));
const cruise = flag('cruise', null);
const csv = flag('csv', null);
const trace = !!flag('trace', false);
const windDir = Number(flag('winddir', 90));
const sensors = flag('sensors', undefined);
const gustAmp = flag('gust', null);

const ids = id === 'all' ? PRESETS.map((p) => p.id) : [id];
for (const pid of ids) {
  const params = parts ? { ...getPreset(pid), parts } : getPreset(pid);
  const model = buildVehicle(params);
  const t0 = Date.now();
  const amp = gustAmp != null ? Number(gustAmp) : wind > 0 && missionType === 'hover-gust' ? 3.5 : 0;
  const env = missionMap
    ? envFromFlags(flag, { mapWind: missionMap.environment?.wind || null })
    : { tempC: temp, wind: { meanSpeed: wind, meanDirDeg: windDir, turbulence: wind > 0 ? 'auto' : 'none', gusts: amp > 0 ? [{ tStart: 25, duration: 3, amplitude: amp, dirDeg: windDir }] : [] } };
  const opts = missionMap
    ? { missionMap, ...(env ? { env } : {}), maxTime: Number(flag('maxTime', 1200)) }
    : { env, missionType, missionOpts: { cruiseSpeed: cruise ? Number(cruise) : model.control?.cruiseSpeed, cruiseTime: Number(flag('cruiseTime', 30)) }, maxTime: Number(flag('maxTime', 300)) };
  const { summary, log } = runMission(model, { ...opts, sensors: typeof sensors === 'string' ? sensors : undefined });
  const wall = (Date.now() - t0) / 1000;
  console.log(`\n=== ${pid} (${model.name}) mass ${model.mass.toFixed(2)} kg — ${missionType} — sim ${summary.simTime.toFixed(1)} s in ${wall.toFixed(1)} s wall`);
  console.log(`finished=${summary.finished} crashed=${summary.crashed} ${summary.crashReason || ''} total ${summary.totalWh.toFixed(2)} Wh, touchdown vz ${summary.touchdownVz?.toFixed(2)} m/s, nz ${summary.minNz.toFixed(2)}..${summary.maxNz.toFixed(2)} (airborne ${summary.minNzAir.toFixed(2)}..${summary.maxNzAir.toFixed(2)}), sensors ${summary.sensors}`);
  if (summary.hoverSteadyPowerW != null || summary.cruiseSteadyPowerW != null) {
    const st = (x) => (x ? ` (σP ${(100 * x.powerStdFrac).toFixed(1)} %, RPM ripple ${(100 * x.rpmRipple).toFixed(2)} %, servo ripple ${x.servoRippleDeg.toFixed(2)}°)` : '');
    console.log(`  steady hover ${summary.hoverSteadyPowerW?.toFixed(0) ?? '—'} W${st(summary.hoverSteady)}, steady cruise ${summary.cruiseSteadyPowerW?.toFixed(0) ?? '—'} W${st(summary.cruiseSteady)}`);
  }
  for (const p of summary.phases) {
    console.log(`  ${p.name.padEnd(8)} t ${p.t0.toFixed(1).padStart(6)}–${p.t1.toFixed(1).padStart(6)}  E ${p.energyWh.toFixed(2).padStart(6)} Wh  Pavg ${p.avgPowerW.toFixed(0).padStart(5)} W  Ppk ${p.peakPowerW.toFixed(0).padStart(5)} W  dist ${p.distance.toFixed(0).padStart(4)} m  alt ${p.altStart.toFixed(1)}→${p.altEnd.toFixed(1)} (min ${p.altMin.toFixed(1)} max ${p.altMax.toFixed(1)})  pitch≤${p.maxPitchDeg.toFixed(0)}° roll≤${p.maxRollDeg.toFixed(0)}° Vmax ${p.vMax.toFixed(1)}`);
  }
  if (summary.map) {
    const m = summary.map, f = (v) => (Number.isFinite(v) ? v.toFixed(1) : '—');
    console.log(`  map: min terrain clearance ${f(m.minTerrainClearanceM)} m, min obstacle clearance ${f(m.minObstacleClearanceM)} m, fence breaches ${m.fenceBreaches}, max height above ground ${f(m.maxAltAGL)} m`);
  }
  if (summary.gustHold) console.log(`  gust hold: rms ${summary.gustHold.rmsM.toFixed(2)} m, max ${summary.gustHold.maxM.toFixed(2)} m, alt max ${summary.gustHold.altMaxM.toFixed(2)} m`);
  const ev = summary.events.filter((e) => !['mission-item-done'].includes(e.type)).map((e) => `${e.t.toFixed(1)}:${e.type}${e.to ? '→' + e.to : ''}${e.reason ? '(' + e.reason + ')' : ''}`);
  console.log('  events:', ev.join(' '));
  if (trace) {
    for (let i = 0; i < log.length; i += 25) {
      const f = log[i];
      console.log(`  t=${f.t.toFixed(1)} ${f.mode}/${f.sub} alt ${f.alt.toFixed(1)} V ${f.airspeed.toFixed(1)} gs ${f.groundspeed.toFixed(1)} vz ${f.vz.toFixed(2)} eul ${f.euler.map((x) => x.toFixed(1)).join(',')} chi ${f.transition.toFixed(2)} P ${f.Pbus.toFixed(0)} T [${f.rotors.map((r) => r.thrust.toFixed(1)).join(',')}] srv [${f.servos.map((x) => x.toFixed(0)).join(',')}] sat ${f.saturation.toFixed(2)} wingL ${f.wingLift.toFixed(0)}`);
    }
  }
  if (csv) {
    const header = 't,mode,alt,airspeed,groundspeed,vz,roll,pitch,yaw,alpha,Pbus,Vbatt,soc,usedWh,wingLift,rotorLift,transition';
    const rows = log.map((f) => [f.t, f.mode, f.alt, f.airspeed, f.groundspeed, f.vz, ...f.euler, f.alpha, f.Pbus, f.Vbatt, f.soc, f.usedWh, f.wingLift, f.rotorLift, f.transition].map((x) => (typeof x === 'number' ? x.toFixed(4) : x)).join(','));
    fs.writeFileSync(ids.length > 1 ? csv.replace('.csv', `-${pid}.csv`) : csv, [header, ...rows].join('\n'));
  }
}
