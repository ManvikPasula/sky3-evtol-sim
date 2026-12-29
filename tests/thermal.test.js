import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';
import { ThermalModel, hCylinder, hPlate, hNatural, airProps } from '../src/physics/thermal.js';
import { Simulator, runMission } from '../src/sim/simulator.js';

const model = buildVehicle(getPreset('tilt-2p2'));
const n = model.rotors.length;
const load = (o = {}) => ({
  airspeed: o.V ?? 0,
  rotors: Array.from({ length: n }, () => ({ Pcopper: o.Pcu ?? 8, Pnoload: o.Pnl ?? 15, Pesc: o.Pesc ?? 10, vi: o.vi ?? 7, Omega: o.Om ?? 500 })),
  elec: { Pohm: o.Pb ?? 12 },
});

test('convection correlations: magnitudes and trends', () => {
  const { k, mu } = airProps(25);
  assert.ok(Math.abs(k - 0.026) < 0.001 && Math.abs(mu - 1.83e-5) < 0.05e-5);
  // 56 mm cylinder at 10 m/s: Re ≈ 37 000, Hilpert Nu ≈ 115 ⇒ h ≈ 53 W/m²K
  const h = hCylinder(10, 0.056, 1.2, 25);
  assert.ok(h > 45 && h < 60, `${h}`);
  assert.ok(hCylinder(20, 0.056, 1.2, 25) > h && hCylinder(0, 0.056, 1.2, 25) === 0);
  assert.ok(hPlate(30, 1, 1.2, 25) > hPlate(5, 1, 1.2, 25));
  assert.ok(hNatural(30, 0.05) > 5 && hNatural(30, 0.05) < 10);
});

test('energy balance: an adiabatic network stores exactly the heat put in', () => {
  const th = new ThermalModel(model, {
    motor: { areaFactor: 0, kSlip: 0, kRot: 0, emissivity: 0 }, esc: { emissivity: 0, area: 1e-12 },
    battery: { insulatedFrac: 1 }, bay: { inletArea: 0 }, motors: Array.from({ length: n }, () => ({ area: 1e-12 })),
  });
  const ev = load({ Pcu: 0, Pnl: 0, Pesc: 10, Pb: 12 });
  // bay wall still exchanges (fuselage shell); the ESCs (slipstream, ~zero area) and the pack core + surface (fully
  // insulated) are adiabatic
  for (let i = 0; i < 250; i++) th.step(0.004, ev, 25, 1.2, { t: i * 0.004 });
  const s = th.snapshot();
  const E = th.escs[0];
  assert.ok(Math.abs(E.C * (s.esc[0] - 25) - 10) < 1e-3, `ESC stores ${E.C * (s.esc[0] - 25)} J`);
  const Eb = th.batt.Cc * (s.battCore - 25) + th.batt.Cs * (s.battSurf - 25);
  assert.ok(Math.abs(Eb - 12) < 1e-3, `pack stores ${Eb} J`);
  // copper heat: motor (winding + stator) energy = ∫ P_cu (1 + α (T − 25)) dt ≈ P_cu t at the start
  const th2 = new ThermalModel(model, { motor: { areaFactor: 0, kSlip: 0, kRot: 0, emissivity: 0 }, motors: Array.from({ length: n }, () => ({ area: 1e-12 })) });
  for (let i = 0; i < 250; i++) th2.step(0.004, load({ Pcu: 20, Pnl: 5 }), 25, 1.2);
  const M = th2.motors[0], s2 = th2.snapshot();
  const Em = M.Cw * (s2.winding[0] - 25) + M.Cs * (s2.stator[0] - 25);
  assert.ok(Math.abs(Em - 25) < 0.05, `motor stores ${Em} J`);
});

test('airflow cools: steady temperatures fall with airspeed and slipstream, rise with ambient', () => {
  const th = new ThermalModel(model);
  const still = th.steadyState(load({ V: 0, vi: 0.5, Om: 50 }), 25);
  const hover = th.steadyState(load({ V: 0, vi: 7 }), 25);
  const cruise = th.steadyState(load({ V: 20, vi: 2 }), 25);
  assert.ok(still.winding[0] > hover.winding[0] && hover.winding[0] > cruise.winding[0], `${still.winding[0]} ${hover.winding[0]} ${cruise.winding[0]}`);
  assert.ok(still.esc[0] > cruise.esc[0] && still.bay > cruise.bay && still.battCore > cruise.battCore);
  const hot = th.steadyState(load({ V: 0, vi: 7 }), 40);
  assert.ok(Math.abs(hot.winding[0] - hover.winding[0] - 15) < 3, 'rise above ambient roughly independent of ambient');
  // steady winding rise = total motor loss / total conductance to air (series/parallel network), within radiation
  assert.ok(Math.abs(hover.winding[0] - hover.stator[0]) < 10, "winding and stator are tightly coupled (G_ws)");
  assert.ok(th.T === null, 'steadyState leaves the network untouched');
});

test('CAD parts override motor / ESC / battery thermal geometry', () => {
  const name = model.rotors[0].name;
  const parts = { items: [
    { name: 'big motor', role: 'motor', rotor: name, mass: 0.4, pos: [0, 0, 0], shape: 'point', area: 0.03 },
    { name: 'ESC in fuselage', role: 'esc', rotor: name, group: 'avionics', mass: 0.06, pos: [0, 0, 0], shape: 'point', area: 0.01 },
  ] };
  const m2 = buildVehicle({ ...getPreset('tilt-2p2'), parts });
  const th = new ThermalModel(m2);
  assert.equal(th.motors[0].mass, 0.4);
  assert.equal(th.motors[0].Aext, 0.03);
  assert.equal(th.escs[0].placement, 'bay');
  assert.equal(th.escs[0].area, 0.01);
  assert.equal(th.escs[1].placement, 'slipstream');
  assert.ok(th.motors[0].Cw > new ThermalModel(model).motors[0].Cw);
});

test('simulator: thermal network flies with the mission, couples the pack and reports limits', () => {
  const { summary, log } = runMission(model, {
    missionType: 'hover-endurance', missionOpts: { hoverTime: 40 }, env: { tempC: 30 },
    thermal: { limits: { esc: [32, 34] } },
  });
  assert.ok(!summary.crashed);
  const th = summary.thermal;
  assert.ok(th && th.winding.length === n);
  assert.ok(th.winding.every((w) => w.maxC > 30.5) && th.battCore.maxC > 30);
  const f = log[log.length - 1];
  assert.ok(f.thermal && Math.abs(f.battTempC - f.thermal.battCore) < 0.05, 'plant pack temperature follows the network');
  const ev = summary.events.filter((e) => e.type === 'thermal-warning' || e.type === 'thermal-limit');
  assert.ok(ev.some((e) => e.type === 'thermal-limit' && /^esc/.test(e.node)));
  assert.equal(new Set(ev.map((e) => e.type + e.node)).size, ev.length, 'each event once per node');
  assert.ok(th.heatJ.copper > 0 && th.heatJ.esc > 0 && th.heatJ.batt > 0);
  // off by default
  const sim = new Simulator(model, { missionType: 'hover-endurance' });
  assert.equal(sim.thermal, null);
  // uncoupled: the plant keeps its own pack model
  const r2 = runMission(model, { missionType: 'hover-endurance', missionOpts: { hoverTime: 40 }, env: { tempC: 30 }, thermal: { couplePack: false } });
  const g = r2.log[r2.log.length - 1];
  assert.ok(Math.abs(g.battTempC - g.thermal.battCore) > 1e-6);
});

test('thermal: steady state of the slow pack, bad capacities, packTempC with coupling, cell-only pack heat, plate continuity', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const ev = { airspeed: 0, rotors: m.rotors.map(() => ({ Pcopper: 8, Pnoload: 15, Pesc: 10, vi: 10, Omega: 500 })), elec: { Pohm: 12 } };
  const th = new ThermalModel(m);
  const ss = th.steadyState(ev, 25, 1.2);
  assert.ok(ss.converged);
  // a long transient from cold lands on the same temperatures (the pack's time constant is hours)
  const tr = new ThermalModel(m);
  for (let k = 0; k < 2000; k++) tr.step(100, ev, 25, 1.2, { t: k * 100 });
  assert.ok(Math.abs(tr.T.bc - ss.battCore) < 0.05 && Math.abs(tr.T.bay - ss.bay) < 0.05, `${tr.T.bc} vs ${ss.battCore}`);
  // zero / NaN heat capacity is an error, not a hang
  assert.throws(() => new ThermalModel(m, { motors: [{ mass: 0 }] }), /heat capacity must be positive/);
  assert.throws(() => new ThermalModel(m, { escs: [{ mass: NaN }] }), /heat capacity must be positive/);
  // the pack starts at the plant's pack temperature (packTempC) when coupled too
  const sim = new Simulator(m, { missionType: 'hover-gust', thermal: true, packTempC: 45, maxTime: 0.2 });
  sim.start(); sim.step(0.1);
  assert.ok(Math.abs(sim.state.battTempC - 45) < 0.1, `${sim.state.battTempC}`);
  // pack heat = cell I²R: the wiring share of Pohm (I² · wiringR) stays out
  const t2 = new ThermalModel(m);
  t2.step(0.01, { ...ev, elec: { Pohm: 60, Ibatt: 40 } }, 25, 1.2);
  assert.ok(Math.abs(t2.last.Pbatt - (60 - 1600 * t2.wiringR)) < 1e-9);
  // the flat-plate correlation is continuous at the transition Reynolds number
  const mu = airProps(25).mu, Lp = 1, vAt = (Re) => (Re * mu) / (1.2 * Lp);
  const lo = hPlate(vAt(5e5 * 0.9999), Lp, 1.2, 25), hi = hPlate(vAt(5e5 * 1.0001), Lp, 1.2, 25);
  assert.ok(Math.abs(hi - lo) / lo < 0.01, `${lo} → ${hi}`);
});
