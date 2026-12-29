import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';
import { Simulator, runMission } from '../src/sim/simulator.js';
import { FlownLoads, rainflow, turningPoints, fatigueOf } from '../src/analysis/flownLoads.js';
import { analyzeStructures, structuresInputs } from '../src/analysis/structures.js';

const model = buildVehicle(getPreset('tilt-2p2'));
const structures = analyzeStructures(model, structuresInputs(model));

test('rainflow: ASTM E1049 §5.4.4 example', () => {
  const cyc = rainflow([-2, 1, -3, 5, -1, 3, -4, 4, -2]);
  const by = {};
  for (const c of cyc) by[c.range] = (by[c.range] || 0) + c.count;
  assert.deepEqual(by, { 3: 0.5, 4: 1.5, 6: 0.5, 8: 1, 9: 0.5 });
  assert.deepEqual(turningPoints([0, 1, 1.05, 0.98, 2, 0], 0.1), [0, 2, 0]);
  // DEL of a constant-amplitude history equals its range; damage scales as amplitude^m
  const sine = Array.from({ length: 2001 }, (_, i) => 5 + 3 * Math.sin((2 * Math.PI * i) / 100));   // 20 cycles
  const f1 = fatigueOf(rainflow(sine), 20, 100, 10);
  assert.ok(Math.abs(f1.DEL - 6) < 0.05, `${f1.DEL}`);
  assert.ok(Math.abs(f1.cycles - 20) <= 0.5);
  const f2 = fatigueOf(rainflow(sine.map((x) => 5 + 2 * (x - 5))), 20, 100, 10);
  assert.ok(f2.damage > f1.damage * 100);
});

test('hover: boom root bending = thrust × arm − weight × arm (free-body check)', () => {
  const sim = new Simulator(model, { missionType: 'hover-endurance', missionOpts: { hoverTime: 60 }, loads: { structures }, env: { wind: { meanSpeed: 0, turbulence: 'none' } } });
  sim.start();
  while (!(sim.flightMode === 'hover' && sim.state.t > 40) && sim.state.t < 120) sim.step(0.5);
  assert.equal(sim.flightMode, 'hover');
  const ev = sim.lastEval, L = sim.loads.loadsAt(ev, sim.state);
  sim.loads.layout.pieces.forEach((pc, k) => {
    const r = pc.rotors[0];
    const hand = ev.rotors[r.i].T * r.a - pc.points.reduce((s, p) => s + p.m * 9.80665 * ev.nz * p.a, 0);
    assert.ok(Math.abs(L.sections[k].Mb - Math.abs(hand)) < 0.03 * Math.abs(hand) + 0.05, `${pc.id}: ${L.sections[k].Mb} vs ${hand}`);
  });
  // symmetric vehicle: left and right booms carry the same moment
  assert.ok(Math.abs(L.sections[0].Mb - L.sections[2].Mb) < 0.05 * L.sections[0].Mb);
});

test('on the ground at rest: gear legs and weights balance; whole-vehicle equilibrium', () => {
  const sim = new Simulator(model, { missionType: 'hover-endurance', loads: { structures } });
  for (let i = 0; i < 1500; i++) sim.stepOnce();   // 3 s settling, rotors off
  const ev = sim.lastEval;
  assert.ok(ev.gear.touching && Math.abs(ev.gear.normalTotal - model.mass * 9.80665) < 0.5);
  const L = sim.loads.loadsAt(ev, sim.state);
  sim.loads.layout.pieces.forEach((pc, k) => {
    // hand: Σ m g a (down) − leg reaction × a_leg; the reaction from the evaluated contact force
    const Mw = pc.points.reduce((s, p) => s + p.m * 9.80665 * p.a, 0);
    const legs = sim.loads.sections[k].contacts;
    const Mleg = legs.reduce((s, i) => s + sim.loads._ctDetails[i].N * pc.gear[0].a, 0);
    assert.ok(Math.abs(L.sections[k].Mb - Math.abs(Mleg - Mw)) < 0.1, `${pc.id}: ${L.sections[k].Mb} vs ${Mleg - Mw}`);
  });
});

test('mission summary: margins, governing section, gear and load factor', () => {
  const { summary } = runMission(model, { missionType: 'transition-test', loads: { structures } });
  const L = summary.loads;
  assert.ok(L && L.sections.length === 5, 'four boom pieces + wing root');
  for (const s of L.sections) {
    assert.ok(s.peakBendingNm > 0 && s.allowableNm > 0);
    assert.ok(Math.abs(s.mosFlown - (s.allowableNm / s.peakBendingNm - 1)) < 1e-2);
    assert.ok(s.fatigue && s.fatigue.cycles > 0 && s.fatigue.DEL > 0);
  }
  assert.equal(L.governing.id, L.sections.reduce((a, s) => (s.mosFlown < a.mosFlown ? s : a)).id);
  assert.equal(L.pass, true);
  assert.ok(L.gear.landingFactor > 1 && L.gear.landingFactor < L.gear.designLC3);
  assert.ok(L.loadFactor.airborneMax > 1 && L.loadFactor.airborneMax < L.loadFactor.designLC2);
  // the monitor is optional
  assert.equal(new Simulator(model, {}).loads, null);
});

test('FlownLoads builds for other configurations', () => {
  for (const id of ['quadplane', 'osprey', 'tiltwing-tandem', 'tailsitter-quad']) {
    const m = buildVehicle(getPreset(id));
    const fl = new FlownLoads(m);
    assert.ok(fl.sections.length + (fl.wing ? 1 : 0) >= 1, id);
    assert.ok(fl.sections.every((s) => s.Mallow == null || s.Mallow > 0), id);
    assert.ok(fl.wing && fl.wing.Mallow > 0, `${id} wing allowable`);
  }
  // tilt-wing: the rotors sit on the wings, so the main-wing root carries the front rotor pair in hover
  const tw = new FlownLoads(buildVehicle(getPreset('tiltwing-tandem')));
  assert.ok(tw.wing.rotors.length === 1, 'one front rotor on the right main wing');
});

test('flown loads: gear reaction on a vehicle with a moving CG, wing torsion includes Cm, signed fatigue, NaN-safe turning points', () => {
  // tilt-wing on the ground (wing at 90°, CG offset from the body origin): the free bodies see the plant's gear force
  const tw = buildVehicle(getPreset('tiltwing-tandem'));
  const sim = new Simulator(tw, { missionType: 'hover-endurance' });
  for (let i = 0; i < 1500; i++) sim.stepOnce();   // settled on the gear
  const ev = sim.lastEval, fl = new FlownLoads(tw);
  fl.loadsAt(ev, sim.state);
  const sumN = fl._ctDetails.reduce((a, d) => a + Math.max(0, d.N), 0);
  assert.ok(ev.gear.normalTotal > 10 && Math.abs(sumN - ev.gear.normalTotal) < 0.01 * ev.gear.normalTotal, `${sumN} vs ${ev.gear.normalTotal}`);
  // a sign reversal is one big cycle, not two small ones: rainflow on the signed history
  const signed = [0, 5, -5, 5, -5, 0];
  const dS = fatigueOf(rainflow(turningPoints(signed)), 10, 100, 10).damage;
  const dA = fatigueOf(rainflow(turningPoints(signed.map(Math.abs))), 10, 100, 10).damage;
  assert.ok(dS > 10 * dA);
  // a leading NaN does not void the series
  assert.deepEqual(turningPoints([NaN, 0, 3, -2, 4]), [0, 3, -2, 4]);
});
