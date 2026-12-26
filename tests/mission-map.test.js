import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { MissionMap, loadMissionMap } from '../src/sim/missionMap.js';
import { MAV } from '../src/px4/mavlink.js';
import { Simulator, runMission } from '../src/sim/simulator.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';

const example = JSON.parse(fs.readFileSync(new URL('../maps/stanford-oval.json', import.meta.url), 'utf8'));
const model = buildVehicle(getPreset('tilt-2p2'));
const home = { lat: 37.4275, lon: -122.1697, alt: 30 };

test('map: terrain is relative to the home ground; hills, grid interpolation', () => {
  const m = new MissionMap({ home, terrain: { type: 'hills', hills: [{ n: 500, e: 0, height: 40, radius: 100 }, { n: 0, e: 0, height: 5, radius: 1000 }] } });
  assert.equal(m.terrainHeight(0, 0), 0);
  assert.ok(Math.abs(m.terrainHeight(500, 0) - (40 + 5 * Math.exp(-0.25) - 5)) < 1e-9);
  assert.equal(m.groundZ(500, 0), -m.terrainHeight(500, 0));
  const g = new MissionMap({ home, terrain: { type: 'grid', origin: { n: -100, e: -100 }, spacing: 100, heights: [[0, 0, 0], [0, 10, 20], [0, 20, 40]] } });
  // home at grid (1,1) = 10 → relative 0
  assert.equal(g.terrainHeight(0, 0), 0);
  assert.ok(Math.abs(g.terrainHeight(50, 50) - (0.25 * (10 + 20 + 20 + 40) - 10)) < 1e-9);
  assert.equal(g.terrainHeight(1e4, 1e4), 30);   // outside: edge value
});

test('map: lat/lon and n/e positions agree; obstacles, fence, environment', () => {
  const m = loadMissionMap(example);
  const p = m.latlon([800, -900]);
  const back = m.ne(p);
  assert.ok(Math.hypot(back[0] - 800, back[1] + 900) < 1e-6);
  const mast = m.obstacles.find((o) => o.name === 'radio mast');
  assert.ok(Math.abs(m.obstacleDistance(mast, 450, 360) - 7) < 1e-9);
  const hangar = m.obstacles.find((o) => o.name === 'hangar');
  assert.ok(m.obstacleDistance(hangar, -60, 80) < 0);
  assert.ok(m.insideFence(0, 0) && !m.insideFence(2000, 0) && !m.insideFence(0, 1000));
  const env = m.simEnv();
  assert.equal(env.elevation, 30);
  assert.equal(env.wind.meanSpeed, 3);
  assert.equal(env.wind.meanDirDeg, 290);
});

test('map: PX4 mission, fence and QGC plan export', () => {
  const m = loadMissionMap(example);
  const items = m.toMavlinkMission();
  const cmds = items.map((x) => x.command);
  assert.equal(cmds[0], MAV.CMD_NAV_VTOL_TAKEOFF);
  assert.equal(cmds[cmds.length - 1], MAV.CMD_NAV_VTOL_LAND);
  assert.ok(cmds.includes(MAV.CMD_NAV_LOITER_TIME));
  assert.equal(cmds.filter((c) => c === MAV.CMD_NAV_WAYPOINT).length, 3);
  // PX4 rejects non-NaN/0 values in params it does not use (mavlink_command_params.hpp)
  assert.ok(!items[0].param2);
  const fence = m.toMavlinkFence();
  assert.equal(fence.length, 4);
  assert.ok(fence.every((f) => f.param1 === 4 && f.command === MAV.CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION));
  assert.deepEqual(m.px4Params(), { GF_MAX_VER_DIST: 120, GF_ACTION: 3 });
  const plan = m.toQgcPlan(21);
  assert.equal(plan.fileType, 'Plan');
  assert.equal(plan.mission.items.length, items.length);
  assert.deepEqual(plan.mission.plannedHomePosition, [home.lat, home.lon, home.alt]);
  assert.equal(plan.geoFence.polygons[0].polygon.length, 4);
});

test('map: sim mission splits FW climbs into ≤ 8 m setpoint steps and approaches at take-off height', () => {
  const items = loadMissionMap(example).toSimMission();
  let h = 25;
  for (const it of items) if (it.type === 'cruise') { assert.ok(it.alt - h <= 8 + 1e-9, `${h} → ${it.alt}`); h = it.alt; }
  const last = items.filter((x) => x.type === 'cruise').pop();
  assert.equal(last.alt, 25);
  assert.deepEqual(items.slice(-3).map((x) => x.type), ['back-transition', 'goto', 'land']);
});

test('map: an obstacle on the climb-out path ends the run as a collision', () => {
  const sim = new Simulator(model, {
    sensors: 'ideal',
    missionMap: {
      home, obstacles: [{ name: 'tower', type: 'cylinder', n: 150, e: 0, radius: 15, height: 80 }],
      mission: { takeoffAlt: 20, items: [{ type: 'takeoff', alt: 20 }, { type: 'waypoint', n: 600, e: 0, alt: 20 }, { type: 'land', n: 0, e: 0 }] },
    },
  });
  sim.start();
  while (!sim.crashed && !sim.finished && sim.state.t < 120) sim.step(0.5);
  assert.ok(sim.crashed);
  assert.match(sim.crashReason, /collision with tower/);
  assert.ok(sim.summary().map.minObstacleClearanceM <= 0);
});

test('map: terrain above the cruise altitude is a terrain impact; geofence breaches are counted', () => {
  const sim = new Simulator(model, {
    sensors: 'ideal', sensorSuite: { profile: 'ideal', rangefinder: true },
    missionMap: {
      home, terrain: { type: 'hills', hills: [{ n: 450, e: 0, height: 60, radius: 120 }] },
      geofence: { polygon: [[-100, -100], [300, -100], [300, 100], [-100, 100]], maxAltM: 100 },
      mission: { takeoffAlt: 20, items: [{ type: 'takeoff', alt: 20 }, { type: 'waypoint', n: 900, e: 0, alt: 20 }] },
    },
  });
  sim.start();
  let sawRange = false;
  while (!sim.crashed && !sim.finished && sim.state.t < 150) {
    sim.step(0.5);
    const r = sim.suite.latest.range;
    if (r && r.valid && sim.state.pos[0] > 300 && r.distance < 15) sawRange = true;
  }
  assert.ok(sim.crashed);
  assert.match(sim.crashReason, /terrain impact/);
  const s = sim.summary();
  assert.ok(s.map.fenceBreaches >= 1 && s.map.firstBreachT > 0);
  assert.ok(sim.events.some((e) => e.type === 'geofence-breach'));
  assert.ok(sawRange, 'the rangefinder sees the rising terrain');
});

test('map: the example map mission flies to completion with the built-in controller', () => {
  const { summary } = runMission(model, { missionMap: example, sensorSuite: 'realistic' });
  assert.ok(summary.finished && !summary.crashed, summary.crashReason || '');
  assert.equal(summary.map.fenceBreaches, 0);
  assert.ok(summary.map.minObstacleClearanceM > 20);
  assert.ok(summary.map.maxAltAGL > 80);
});
