// Campaign mission plans (src/sim/mission.js): plan structure, and every new type flown to completion in calm air by
// tilt-2p2, quadplane and tailsitter-quad (short legs / hovers, 15 m take-off altitude). The three designs fly in
// parallel worker threads (≈ 80 s of simulation CPU, ≈ 30 s wall on an idle 4-core machine).
import test from 'node:test';
import assert from 'node:assert/strict';
import { Worker } from 'node:worker_threads';
import { buildMission, MISSION_TYPES, PLAN_MISSION_TYPES, estimateMissionTime } from '../src/sim/mission.js';

const DESIGNS = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
const ALT = 15;
// tilt-2p2 (the main design) flies the two-leg delivery with ground time, the quadplane the two-station inspection; otherwise
// one leg / one station (the plan-structure test covers N legs / stations; this keeps the three workers balanced)
const PLANS = (id) => ({
  delivery: id === 'tilt-2p2' ? { legs: 2, legDistance: 300, groundTime: 1 } : { legs: 1, legDistance: 300 },
  inspection: id === 'quadplane' ? { stations: 2, legDistance: 250, stationHover: 2 } : { stations: 1, legDistance: 250, stationHover: 2 },
  'go-around': { cruiseTime: 3, goAroundTime: 3 },
  survey: { loiterTime: 12 },
  'hover-endurance': { hoverTime: 3 },
});

// ------------------------------------------------------------------------------------------------ worker runs
const url = (p) => new URL(p, import.meta.url).href;
const WORKER_SRC = `
const { parentPort, workerData } = require('node:worker_threads');
(async () => {
  const { runMission } = await import(workerData.urls.sim);
  const { getPreset } = await import(workerData.urls.presets);
  const { buildVehicle } = await import(workerData.urls.builder);
  const out = {};
  const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
  for (const [type, mo] of Object.entries(workerData.plans)) {
    const model = buildVehicle(getPreset(workerData.id));
    const missionOpts = { cruiseSpeed: model.control.cruiseSpeed, takeoffAlt: workerData.alt, ...mo };
    const { summary, log } = runMission(model, { env: CALM, missionType: type, missionOpts });
    // true position at the end of every hover item (station hover check)
    const hoverEnds = summary.events.filter((e) => e.type === 'mission-item-done' && e.item === 'hover').map((e) => {
      let best = log[0];
      for (const f of log) if (Math.abs(f.t - e.t) < Math.abs(best.t - e.t)) best = f;
      return { t: e.t, pos: best.pos };
    });
    out[type] = { summary, hoverEnds, missionOpts };
  }
  parentPort.postMessage(out);
})().catch((e) => parentPort.postMessage({ error: String((e && e.stack) || e) }));
`;
const urls = { sim: url('../src/sim/simulator.js'), presets: url('../src/vehicle/presets.js'), builder: url('../src/vehicle/builder.js') };
const runs = Object.fromEntries(DESIGNS.map((id) => [id, new Promise((resolve, reject) => {
  const w = new Worker(WORKER_SRC, { eval: true, workerData: { id, plans: PLANS(id), alt: ALT, urls } });
  w.once('message', (m) => { w.terminate(); if (m.error) reject(new Error(m.error)); else resolve(m); });
  w.once('error', reject);
})]));
// keep an unobserved rejection from crashing the runner before its test awaits it
for (const p of Object.values(runs)) p.catch(() => {});

// ------------------------------------------------------------------------------------------------ plan structure
test('MISSION_TYPES lists the new plan types; existing types unchanged', () => {
  for (const t of ['transition-test', 'hover-gust', 'circuit', 'endurance-sample', ...PLAN_MISSION_TYPES]) assert.ok(MISSION_TYPES[t], t);
  assert.deepEqual(PLAN_MISSION_TYPES, ['delivery', 'inspection', 'go-around', 'survey', 'hover-endurance']);
  assert.deepEqual(buildMission('transition-test', {}).map((i) => i.type), ['takeoff', 'hover', 'front-transition', 'cruise', 'back-transition', 'hover', 'land']);
  assert.deepEqual(buildMission('circuit', {}).map((i) => i.type), ['takeoff', 'hover', 'front-transition', 'cruise', 'loiter', 'cruise', 'back-transition', 'goto', 'land']);
});

test('plan structure: delivery legs along the heading with stops at k·legDistance, inspection stations and home leg, go-around, survey, hover-endurance', () => {
  const h = Math.PI / 2; // east
  const d = buildMission('delivery', { legs: 3, legDistance: 1000, groundTime: 30, heading: h, cruiseSpeed: 17, takeoffAlt: 25 });
  const lands = d.filter((i) => i.type === 'land');
  assert.equal(lands.length, 3);
  lands.forEach((l, k) => { assert.ok(Math.abs(l.landAt[0]) < 1e-9 && Math.abs(l.landAt[1] - 1000 * (k + 1)) < 1e-9, `stop ${k + 1}`); });
  assert.equal(d.filter((i) => i.type === 'wait').length, 2, 'ground time between legs only');
  assert.equal(d.filter((i) => i.type === 'takeoff').length, 3);
  assert.ok(d.filter((i) => i.type === 'takeoff').every((i) => i.alt === 25));
  const leg2 = d.filter((i) => i.type === 'cruise')[1];
  assert.ok(leg2.speed === 17 && Math.abs(leg2.from[1] - 1000) < 1e-9 && Math.abs(leg2.to[1] - 2000) < 1e-9 && leg2.stopLead === 'auto');
  assert.deepEqual(d.slice(0, 7).map((i) => i.type), ['takeoff', 'hover', 'front-transition', 'cruise', 'back-transition', 'goto', 'land']);
  assert.equal(d[1].duration, 3);
  // defaults: 3 legs × 3 km, no ground time
  const d0 = buildMission('delivery', {});
  assert.equal(d0.filter((i) => i.type === 'land').length, 3);
  assert.equal(d0.filter((i) => i.type === 'wait').length, 0);
  assert.equal(d0.filter((i) => i.type === 'land')[2].landAt[0], 9000);

  const ins = buildMission('inspection', { stations: 3, legDistance: 2000, stationHover: 120 });
  const holds = ins.filter((i) => i.type === 'hover');
  assert.equal(holds.length, 3);
  holds.forEach((hv, k) => { assert.equal(hv.duration, 120); assert.deepEqual(hv.pos, [2000 * (k + 1), 0]); });
  const fronts = ins.filter((i) => i.type === 'front-transition');
  assert.equal(fronts.length, 4);
  assert.ok(Math.abs(fronts[3].heading - Math.PI) < 1e-12, 'home leg flown back along the route');
  assert.deepEqual(ins[ins.length - 1], { type: 'land', landAt: [0, 0] });
  assert.equal(ins.filter((i) => i.type === 'cruise').pop().to.join(), '0,0');

  const ga = buildMission('go-around', { cruiseTime: 20 });
  assert.deepEqual(ga.map((i) => i.type), ['takeoff', 'front-transition', 'cruise', 'back-transition', 'hover', 'front-transition', 'cruise', 'back-transition', 'hover', 'land']);
  assert.equal(ga[2].duration, 20); assert.equal(ga[4].duration, 2); assert.equal(ga[6].duration, 30); assert.equal(ga[8].duration, 3);
  const sv = buildMission('survey', { cruiseSpeed: 19, loiterTime: 600 });
  assert.deepEqual(sv.map((i) => i.type), ['takeoff', 'front-transition', 'loiter', 'back-transition', 'land']);
  assert.ok(sv[2].radius === 120 && sv[2].duration === 600 && sv[2].speed === 19);
  const he = buildMission('hover-endurance', { hoverTime: 900 });
  assert.deepEqual(he.map((i) => i.type), ['takeoff', 'hover', 'land']);
  assert.equal(he[1].duration, 900);
  // time estimate: the default delivery is ≈ 9 km of cruise at 18 m/s plus 3 VTOL cycles
  const est = estimateMissionTime(d0, {});
  assert.ok(est > 9000 / 18 && est < 9000 / 18 + 600, `estimate ${est.toFixed(0)} s`);
});

// ------------------------------------------------------------------------------------------------ flown
const ok = (s, what) => {
  assert.ok(!s.crashed, `${what}: crashed (${s.crashReason})`);
  assert.ok(s.finished, `${what}: did not finish (t ${s.simTime.toFixed(0)} s)`);
  assert.equal(s.quadChutes, 0, `${what}: quad-chute in calm air ${JSON.stringify(s.quadChuteEvents)}`);
  assert.ok(s.touchdownWorst && s.touchdownWorst.vz <= 1.5 && s.touchdownWorst.speed <= 1.5, `${what}: touchdown ${JSON.stringify(s.touchdownWorst)}`);
  const ev = s.events.find((e) => e.type === 'mission-complete');
  assert.ok(ev && s.missionTimeS === ev.t, `${what}: missionTimeS`);
  const eSum = Object.values(s.energyByPhaseWh).reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(eSum - s.totalWh) < 1e-6, `${what}: phase energies ${eSum} vs total ${s.totalWh}`);
  assert.ok(s.minAltAGL > ALT - 5 && s.minAltAGL < ALT + 1, `${what}: minAltAGL ${s.minAltAGL}`);
  assert.ok(Number.isFinite(s.maxAttitudeDeg) && s.maxAttitudeDeg < 45, `${what}: maxAttitudeDeg ${s.maxAttitudeDeg}`);
  assert.ok(Number.isFinite(s.touchdownPosErrM), `${what}: touchdownPosErrM`);
  assert.deepEqual(s.faults, []);
};

for (const id of DESIGNS) {
  test(`${id}: delivery lands at every stop (touchdown within 5 m of k·legDistance)`, async () => {
    const { summary: s, missionOpts: o } = (await runs[id]).delivery;
    ok(s, 'delivery');
    assert.equal(s.landings.length, o.legs);
    s.landings.forEach((L, k) => {
      assert.equal(L.targetSource, 'mission');
      assert.ok(Math.abs(L.target[0] - o.legDistance * (k + 1)) < 1e-9 && Math.abs(L.target[1]) < 1e-9);
      assert.ok(L.td, `leg ${k + 1}: touched down`);
      assert.ok(L.posErrM < 5, `leg ${k + 1}: ${L.posErrM.toFixed(2)} m from the stop`);
      assert.ok(Number.isFinite(L.gotoOvershootM) && L.backLeadM > 20, `leg ${k + 1}: back-transition lead ${L.backLeadM} m, overshoot ${L.gotoOvershootM} m`);
      assert.ok(Math.abs(L.td.pos[0] - L.target[0]) < 5);
    });
    assert.equal(s.touchdownPosErrM, s.landings[s.landings.length - 1].posErrM);
    assert.ok(s.phases.filter((p) => p.name === 'cruise').length >= o.legs, 'a cruise phase per leg');
    if (o.legs > 1) assert.ok(s.phases.filter((p) => p.name === 'landed').length >= o.legs, 'landed between legs');
  });

  test(`${id}: inspection hovers on each station and lands back on the pad`, async () => {
    const { summary: s, hoverEnds, missionOpts: o } = (await runs[id]).inspection;
    ok(s, 'inspection');
    assert.equal(hoverEnds.length, o.stations);
    hoverEnds.forEach((hv, k) => {
      const d = Math.hypot(hv.pos[0] - o.legDistance * (k + 1), hv.pos[1]);
      assert.ok(d < 4, `station ${k + 1}: ${d.toFixed(2)} m from the station at the end of the hold`);
    });
    assert.equal(s.landings.length, 1);
    assert.deepEqual(s.landings[0].target, [0, 0]);
    assert.ok(s.touchdownPosErrM < 5, `home touchdown ${s.touchdownPosErrM.toFixed(2)} m from the pad`);
    assert.equal(s.phases.filter((p) => p.name === 'front').length, o.stations + 1);
  });

  test(`${id}: go-around flies two approaches (two front and two back transitions) and lands`, async () => {
    const { summary: s } = (await runs[id])['go-around'];
    ok(s, 'go-around');
    assert.equal(s.phases.filter((p) => p.name === 'front').length, 2);
    assert.equal(s.phases.filter((p) => p.name === 'back').length, 2);
    assert.equal(s.landings[0].targetSource, 'land-start');
    assert.ok(s.touchdownPosErrM < 5);
  });

  test(`${id}: survey loiters (banked FW circle) for the loiter time and lands`, async () => {
    const { summary: s, missionOpts: o } = (await runs[id]).survey;
    ok(s, 'survey');
    const fw = s.phases.filter((p) => p.name === 'cruise');
    assert.equal(fw.length, 1);
    assert.ok(fw[0].duration >= o.loiterTime - 0.5, `loiter ${fw[0].duration.toFixed(1)} s`);
    assert.ok(fw[0].maxRollDeg > 5, `banked ${fw[0].maxRollDeg.toFixed(1)}°`);
  });

  test(`${id}: hover-endurance holds over the pad and lands on it`, async () => {
    const { summary: s, missionOpts: o } = (await runs[id])['hover-endurance'];
    ok(s, 'hover-endurance');
    const hv = s.phases.filter((p) => p.name === 'hover');
    assert.ok(hv.length === 1 && hv[0].duration >= o.hoverTime);
    assert.deepEqual(s.landings[0].target, [0, 0]);
    assert.ok(s.touchdownPosErrM < 3, `${s.touchdownPosErrM.toFixed(2)} m from the pad`);
    assert.equal(s.energyByPhaseWh.front, undefined, 'no transition');
  });
}
