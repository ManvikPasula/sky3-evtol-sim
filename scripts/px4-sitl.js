#!/usr/bin/env node
// PX4 software-in-the-loop with the sky3 plant.
//
//   node scripts/px4-sitl.js airframe [preset] --px4 <PX4-Autopilot> [--id 22100] [--sensors realistic]
//        writes the generated airframe into <PX4>/build/px4_sitl_default/etc/init.d-posix/airframes/ (and prints it)
//   node scripts/px4-sitl.js run [preset] [--map maps/stanford-oval.json] [--sensors realistic|ideal|degraded]
//        [--speed 1|0] [--duration 900] [--port 4560] [--auto] [--launch --px4 <PX4-Autopilot>] [--out run.json]
//        [--parts parts.json] [--thermal] [--loads]
//        starts the lockstep bridge on TCP 4560 and waits for PX4. --launch starts PX4 itself (generated airframe,
//        instance 0, output in <PX4>/build/px4_sitl_default/sky3_instance/out.log). --auto uploads the map's mission and
//        geofence over MAVLink (UDP 14540), arms and starts it, and stops when PX4 has landed and disarmed.
//        Without --auto, fly it from QGroundControl (UDP 14550) or your own MAVLink / ROS 2 autonomy code.
//   node scripts/px4-sitl.js plan --map maps/x.json [--out x.plan]   QGroundControl plan of the map's mission + fence
//
// Speed: 1 = real time (default), 0 = as fast as PX4 and the plant can run (lockstep keeps them in sync).

import fs from 'node:fs';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator } from '../src/sim/simulator.js';
import { SensorSuite } from '../src/sensors/suite.js';
import { px4Config, px4AirframeFile } from '../src/px4/airframe.js';
import { Px4SitlBridge, truthSummary } from '../src/px4/bridge.js';
import { MavClient } from '../src/px4/client.js';
import { MAV } from '../src/px4/mavlink.js';
import { loadMissionMap } from '../src/sim/missionMap.js';

const args = process.argv.slice(2);
const flag = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : def; };
const VALUE_FLAGS = new Set(['--px4', '--id', '--sensors', '--map', '--speed', '--duration', '--port', '--out', '--parts', '--seed']);
const pos = args.filter((a, i) => !a.startsWith('--') && !(i > 0 && VALUE_FLAGS.has(args[i - 1])));
const cmd = pos[0] || 'help';
const presetId = pos[1] || 'tilt-2p2';
const log = (s) => console.log(`[sky3-px4] ${s}`);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function loadModel() {
  let params = getPreset(presetId);
  const partsFile = flag('parts', null);
  if (partsFile) {
    const { loadPartsFile } = await import('../src/vehicle/parts.js');
    params = { ...params, parts: loadPartsFile(partsFile) };
  }
  return buildVehicle(params);
}
function loadMap() {
  const f = flag('map', null);
  return f ? loadMissionMap(JSON.parse(fs.readFileSync(f, 'utf8'))) : null;
}
function px4Build() {
  const root = flag('px4', process.env.PX4_ROOT || null);
  if (!root) throw new Error('--px4 <PX4-Autopilot checkout> (or PX4_ROOT) is required');
  const build = path.join(root, 'build', 'px4_sitl_default');
  if (!fs.existsSync(path.join(build, 'bin', 'px4'))) throw new Error(`${build}/bin/px4 not found: build PX4 first (make px4_sitl_default)`);
  return build;
}

function writeAirframe(model, map) {
  const build = px4Build();
  const cfg = px4Config(model, { name: `sky3_${presetId.replace(/[^A-Za-z0-9]/g, '_')}` });
  const suite = new SensorSuite(model, { profile: flag('sensors', 'realistic'), home: map ? map.geo.home : undefined });
  const af = px4AirframeFile(cfg, { id: Number(flag('id', 22100)), sensors: suite.describe(), extra: map ? map.px4Params() : {} });
  const dir = path.join(build, 'etc', 'init.d-posix', 'airframes');
  for (const f of fs.readdirSync(dir)) if (f.startsWith(`${af.id}_`)) fs.unlinkSync(path.join(dir, f));
  fs.writeFileSync(path.join(dir, af.fileName), af.text, { mode: 0o755 });
  return { cfg, af, build, file: path.join(dir, af.fileName) };
}

async function autoMission(map, cfg) {
  const cl = new MavClient({ log: (s) => log(s) });
  await cl.open();
  if (!(await cl.waitHeartbeat(120000))) throw new Error('no PX4 heartbeat on UDP 14540');
  log('PX4 heartbeat received');
  // no RC in this setup: stick input off, no data-link-loss action from the API link
  const INT_PARAMS = new Set(['COM_RC_IN_MODE', 'NAV_DLL_ACT', 'GF_ACTION', 'NAV_RCL_ACT']);
  for (const [k, v] of Object.entries({ COM_RC_IN_MODE: 4, NAV_DLL_ACT: 0, ...(map ? map.px4Params() : {}) })) {
    if (!(await cl.setParam(k, v, { int: INT_PARAMS.has(k) }))) log(`could not set ${k}`);
  }
  if (map) {
    const fence = map.toMavlinkFence();
    if (fence.length) log(`geofence upload: ${(await cl.uploadMission(fence, MAV.MISSION_TYPE_FENCE)) === 0 ? 'accepted' : 'FAILED'}`);
    const items = map.toMavlinkMission();
    const ack = await cl.uploadMission(items, MAV.MISSION_TYPE_MISSION);
    log(`mission upload (${items.length} items): ${ack === 0 ? 'accepted' : `FAILED (${ack})`}`);
    if (ack !== 0) return cl;
  }
  // wait for the estimator to be ready (home position set)
  const t0 = Date.now();
  while (Date.now() - t0 < 180000) {
    if (cl.state.home || cl.state.statustext.some((s) => /home set|ready for takeoff/i.test(s))) break;
    await sleep(500);
  }
  await sleep(2000);
  for (let k = 0; k < 30; k++) {
    if (map) await cl.missionMode();
    const r = await cl.arm();
    if (r === MAV.RESULT_ACCEPTED) { log('armed'); break; }
    await sleep(2000);
  }
  if (map) log(`mission start: ${await cl.startMission()}`);
  return cl;
}

async function run() {
  const model = await loadModel();
  const map = loadMap();
  const speed = Number(flag('speed', 1));
  const duration = Number(flag('duration', 900));
  let px4 = null, cfg;
  if (flag('launch', false)) {
    const w = writeAirframe(model, map);
    cfg = w.cfg;
    const wd = path.join(w.build, 'sky3_instance');
    fs.mkdirSync(wd, { recursive: true });
    const out = fs.openSync(path.join(wd, 'out.log'), 'w');
    const env = { ...process.env, PX4_SYS_AUTOSTART: String(w.af.id), PX4_SIM_MODEL: cfg.name, PX4_SIMULATOR: 'sky3' };
    if (map) Object.assign(env, { PX4_HOME_LAT: String(map.geo.lat0), PX4_HOME_LON: String(map.geo.lon0), PX4_HOME_ALT: String(map.geo.alt0) });
    if (speed > 0 && speed !== 1) env.PX4_SIM_SPEED_FACTOR = String(speed);
    // remove stale parameters so the airframe defaults apply
    for (const f of ['parameters.bson', 'parameters_backup.bson']) { try { fs.unlinkSync(path.join(wd, f)); } catch { /* none */ } }
    px4 = spawn(path.join(w.build, 'bin', 'px4'), ['-i', '0', '-d', path.join(w.build, 'etc')], { cwd: wd, env, stdio: ['ignore', out, out] });
    log(`launched PX4 (pid ${px4.pid}), airframe ${w.af.fileName}, log ${path.join(wd, 'out.log')}`);
  } else cfg = px4Config(model, { name: `sky3_${presetId.replace(/[^A-Za-z0-9]/g, '_')}` });

  if (flag('loads', false)) await import('../src/analysis/flownLoads.js');   // registers the simulator option `loads`
  const sim = new Simulator(model, {
    control: 'external', missionType: 'manual', seed: Number(flag('seed', 1)),
    sensorSuite: { profile: flag('sensors', 'realistic') }, missionMap: map || undefined,
    ...(flag('thermal', false) ? { thermal: true } : {}),
    ...(flag('loads', false) ? { loads: true } : {}),
  });
  let lastPrint = 0;
  const bridge = new Px4SitlBridge(sim, cfg, {
    port: Number(flag('port', 4560)), speed, log,
    onTick: (s) => {
      if (s.state.t - lastPrint >= 5) {
        lastPrint = s.state.t;
        const u = truthSummary(s);
        log(`t=${u.t.toFixed(1)} alt=${u.alt.toFixed(1)} m n=${u.n.toFixed(0)} e=${u.e.toFixed(0)} V=${u.airspeed.toFixed(1)} m/s ${bridge.armed ? 'ARMED' : 'disarmed'} mode=${u.mode}`);
      }
    },
  });
  const cleanup = () => { bridge.close(); if (px4) px4.kill('SIGINT'); };
  process.on('SIGINT', () => { cleanup(); process.exit(130); });
  await bridge.listen();

  let client = null, flew = false, landedSince = null;
  if (flag('auto', false)) autoMission(map, cfg).then((c) => { client = c; }).catch((e) => log(`auto mission: ${e.message}`));
  const stats = await bridge.run({
    duration,
    until: (s) => {
      if (bridge.armed && -s.state.pos[2] > 3) flew = true;
      if (flew && !bridge.armed) { if (landedSince == null) landedSince = s.state.t; return s.state.t - landedSince > 2; }
      return false;
    },
  });
  const summary = sim.summary();
  log(`done: sim ${stats.simS.toFixed(1)} s in ${stats.wallS.toFixed(1)} s wall (${(stats.simS / Math.max(1e-3, stats.wallS)).toFixed(2)}× real time), ${stats.ticks} ticks, ${stats.actuatorMsgs} actuator msgs, ${stats.timeouts} timeouts`);
  log(`crashed=${summary.crashed} ${summary.crashReason || ''} flew=${flew} energy ${summary.totalWh.toFixed(1)} Wh${summary.map ? `, fence breaches ${summary.map.fenceBreaches}, min obstacle clearance ${summary.map.minObstacleClearanceM.toFixed(1)} m` : ''}`);
  if (summary.thermal) {
    const th = summary.thermal, mx = (a) => Math.max(...a.map((x) => x.maxC)).toFixed(1);
    log(`thermal peaks: winding ${mx(th.winding)} °C, stator ${mx(th.stator)} °C, ESC ${mx(th.esc)} °C, battery ${th.battCore.maxC} °C, bay ${th.bay.maxC} °C`);
  }
  if (summary.loads) {
    const g = summary.loads.governing;
    log(`flown loads: governing ${g ? `${g.id} MoS ${g.mosFlown.toFixed(2)} at t = ${g.t.toFixed(1)} s` : '—'}, landing factor ${summary.loads.gear.landingFactor.toFixed(2)}`);
  }
  const outFile = flag('out', null);
  if (outFile) {
    fs.writeFileSync(outFile, JSON.stringify({ stats, summary, reached: client ? client.state.reached : [], px4Text: stats.statustext, log: sim.log }, null, 0));
    log(`wrote ${outFile}`);
  }
  if (client) client.close();
  cleanup();
  process.exit(summary.crashed ? 2 : 0);
}

async function main() {
  if (cmd === 'airframe') {
    const model = await loadModel();
    const w = writeAirframe(model, loadMap());
    console.log(w.af.text);
    log(`wrote ${w.file}`);
    log(`start PX4 with:  cd ${w.build} && mkdir -p sky3_instance && cd sky3_instance && PX4_SYS_AUTOSTART=${w.af.id} PX4_SIMULATOR=sky3 ../bin/px4 -d ../etc`);
  } else if (cmd === 'run') await run();
  else if (cmd === 'plan') {
    const map = loadMap();
    if (!map) throw new Error('plan needs --map');
    const model = await loadModel();
    const plan = map.toQgcPlan(px4Config(model).mavType);
    const out = flag('out', null);
    if (out) { fs.writeFileSync(out, JSON.stringify(plan, null, 2)); log(`wrote ${out}`); } else console.log(JSON.stringify(plan, null, 2));
  } else {
    console.log(fs.readFileSync(new URL(import.meta.url)).toString().split('\n').slice(1, 17).map((l) => l.replace(/^\/\/ ?/, '')).join('\n'));
  }
}

main().catch((e) => { console.error(e.stack || e.message); process.exit(1); });
