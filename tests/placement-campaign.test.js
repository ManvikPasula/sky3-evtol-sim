// Placement campaign (docs/placement-study/PLAN.md §4, E12): design set, CRN pairing, decision rules, projection / cuts,
// calibration, the uncertainty scope 'placement', the registry section and the driver's arguments. No flight is flown here.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as C from '../src/analysis/campaign.js';
import * as U from '../src/analysis/uncertainty.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { rotorRoles, servoRoles } from '../src/sim/faults.js';
import { PLACEMENT_IDS, PLACEMENT_SENSITIVITY_IDS } from '../src/vehicle/placements.js';
import { parseArgs, placementListText, placementVersionTag } from '../scripts/placement-campaign.js';
import { buildPlacementFigures } from '../scripts/campaign-report.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const full = (id) => `tilt-2p2@${id}`;
const rolesOf = (designs) => {
  const models = Object.fromEntries(designs.map((d) => [d, buildVehicle(getPreset(d))]));
  return { roles: Object.fromEntries(designs.map((d) => [d, rotorRoles(models[d])])), servoRoles: Object.fromEntries(designs.map((d) => [d, servoRoles(models[d])])) };
};
const ALL = [...C.PLACEMENT_DESIGNS, ...C.PLACEMENT_SENSITIVITY_DESIGNS];
const R = rolesOf(ALL);
const ctxOf = (o = {}) => C.makePlacementContext({ ...R, ...o });

test('design set: the 11 designs in plan order, ref first; ids, short names; the three-design set is untouched', () => {
  assert.equal(C.PLACEMENT_DESIGNS.length, 11);
  assert.deepEqual(C.PLACEMENT_DESIGNS, PLACEMENT_IDS.map(full));
  assert.equal(C.PLACEMENT_DESIGNS[0], C.PLACEMENT_REF_DESIGN);
  assert.equal(C.PLACEMENT_REF_DESIGN, 'tilt-2p2@ref');
  for (const id of [...PLACEMENT_IDS, ...PLACEMENT_SENSITIVITY_IDS]) { assert.equal(C.DESIGN_SHORT[full(id)], id); assert.ok(C.isPlacementDesign(full(id))); }
  assert.equal(C.placementDesignId('short-pods'), 'tilt-2p2@short-pods');
  assert.throws(() => C.placementDesignId('no-such-placement'), /unknown placement design/);
  assert.ok(!C.isPlacementDesign('tilt-2p2') && !C.isPlacementDesign('quadplane'));
  assert.deepEqual(C.DESIGNS, ['tilt-2p2', 'quadplane', 'tailsitter-quad']);
  // the ref is moved to the front whatever the order given
  const ctx = ctxOf({ designs: ['short-pods', 'ref'] });
  assert.deepEqual(ctx.designs, ['tilt-2p2@ref', 'tilt-2p2@short-pods']);
  assert.equal(ctx.ref, 'tilt-2p2@ref');
  assert.ok(ctx.versionTag.startsWith(C.PLACEMENT_CAMPAIGN_VERSION));
  assert.deepEqual(C.PLACEMENT_GROUP_IDS, ['P0', 'G1', 'G2', 'G5', 'G6', 'G7', 'G8', 'G9', 'G10', 'G11', 'G12', 'G14', 'S']);
});

test('three-design campaign untouched: no placement group, design or model modification leaks into it', () => {
  assert.ok(Object.keys(C.GROUPS).every((g) => /^G\d+$/.test(g)), 'P0 / S live only in P_GROUPS');
  for (const id of ['G1', 'G2', 'G5', 'G6', 'G7', 'G8', 'G9', 'G10', 'G11', 'G12']) assert.equal(Object.getPrototypeOf(C.P_GROUPS[id]), C.GROUPS[id], `placement ${id} derives from the campaign group`);
  assert.notEqual(C.P_GROUPS.G14, C.GROUPS.G14, 'placement G14 is its own 45-run group');
  const r = rolesOf(['tilt-2p2']);
  const ctx = C.makeContext({ designs: ['tilt-2p2'], groups: Object.keys(C.GROUPS), versionTag: 'test', ...r });
  const specs = C.expandAll(ctx);
  assert.ok(specs.length > 500);
  assert.ok(specs.every((s) => s.design === 'tilt-2p2' && !s.modelMod), 'no placement design or model modification');
  assert.ok(specs.every((s) => !('modelMod' in C.keyFields(s)) || C.keyFields(s).modelMod === undefined), 'keys of the three-design runs unchanged (modelMod absent)');
});

test('full expansion: per-design counts of the plan groups (G14 45 incl. the shared-tilt jam, G9 104, G12 96) and the sensitivities', () => {
  const ctx = ctxOf();
  const specs = C.expandPlacement(ctx);
  assert.equal(new Set(specs.map((s) => s.key)).size, specs.length, 'unique keys');
  const n = (g, d) => specs.filter((s) => s.group === g && s.design === d).length;
  for (const d of C.PLACEMENT_DESIGNS) {
    assert.equal(n('G14', d), 45, `${d} G14`);
    assert.equal(n('G9', d), 104, `${d} G9`);
    assert.equal(n('G12', d), 96, `${d} G12`);
    assert.equal(specs.filter((s) => s.group === 'G1' && s.design === d && s.method === 'flown').length, 9, `${d} G1 flown subset 1.0/1.5/2.0 kg × 3 seeds`);
  }
  // G12 covers hover, transition and cruise motor-out; G14 tilt jams use the shared servo on collective-shaft
  assert.ok(['fail hover', 'fail cruise'].every((c) => specs.some((s) => s.group === 'G12' && s.tags.cond === c)));
  const cs = specs.filter((s) => s.group === 'G14' && s.design === 'tilt-2p2@collective-shaft' && s.tags.part === 'tilt-jam');
  assert.equal(cs.length, 12);
  assert.ok(cs.every((s) => s.tags.name === 'tilt-tilt'), 'one shared tilt servo');
  assert.ok(specs.filter((s) => s.group === 'G14' && s.design === 'tilt-2p2@ref' && s.tags.part === 'tilt-jam').every((s) => s.tags.name === 'tilt-tilt-R'));
  // sensitivities: swirl on for ref and every tractor design (never swap-pusher), pusher wake only on swap-pusher, clip-0 pairs
  const S = specs.filter((s) => s.group === 'S');
  const swirlDesigns = new Set(S.filter((s) => s.tags.sens === 'swirl' && s.method === 'flown').map((s) => s.design));
  assert.deepEqual([...swirlDesigns].sort(), C.PLACEMENT_DESIGNS.filter((d) => d !== 'tilt-2p2@swap-pusher').sort());
  assert.ok(S.filter((s) => s.tags.sens === 'swirl' && s.method === 'flown').every((s) => s.modelForm?.['aero.slipstreamSwirl'] === true));
  assert.ok(S.filter((s) => s.tags.sens === 'pusher-wake').every((s) => s.design === 'tilt-2p2@swap-pusher'));
  const clip = C.P_GROUPS.S.expand(ctx).filter((s) => s.tags.sens === 'clip0');   // (a primary-form run can coincide with a G8 cell: deduplicated in the run list)
  assert.equal(clip.length, 12, 'calm + tail wind × 3 seeds × {primary, 0°}');
  assert.equal(clip.filter((s) => s.modelForm?.['rotors.tilt.tilt.min'] === 0).length, 6);
  assert.ok(S.some((s) => s.design === 'tilt-2p2@ref-asbuilt' && s.tags.base === 'G8'));
  // primary runs never carry a model-form switch or model modification
  assert.ok(specs.filter((s) => s.group !== 'S').every((s) => !s.modelForm && !s.modelMod));
});

test('common random numbers: every variant flies the same pairing keys, environments, missions and seeds as ref', () => {
  const ctx = ctxOf({ quick: true, designs: ['ref', 'short-pods', 'collective-shaft', 'swap-pusher'] });
  const specs = C.expandPlacement(ctx).filter((s) => s.group !== 'S' && s.group !== 'P0' && s.method === 'flown');
  const byDesign = (d) => new Map(specs.filter((s) => s.design === d).map((s) => [C.placementPairKey(s), s]));
  const ref = byDesign('tilt-2p2@ref');
  assert.ok(ref.size > 10);
  for (const v of ['tilt-2p2@short-pods', 'tilt-2p2@collective-shaft', 'tilt-2p2@swap-pusher']) {
    const m = byDesign(v);
    // G6 flies extra plan flights on the verifier (ref) only; everything else pairs one to one
    const refKeys = [...ref.keys()].filter((k) => !/"g":"G6"/.test(k) || m.has(k));
    assert.deepEqual([...m.keys()].sort(), refKeys.sort(), v);
    for (const [k, s] of m) {
      const r = ref.get(k);
      assert.equal(s.seed, r.seed);
      assert.equal(JSON.stringify(s.env), JSON.stringify(r.env), `${v} ${s.scenario}`);
      if (s.group !== 'G5' && s.group !== 'G6') assert.equal(JSON.stringify(s.mission?.type), JSON.stringify(r.mission?.type));
      assert.equal(JSON.stringify(s.faults ?? null).replace(/"servo":\d+/g, '').replace(/"rotor":\d+/g, ''), JSON.stringify(r.faults ?? null).replace(/"servo":\d+/g, '').replace(/"rotor":\d+/g, ''));
    }
  }
});

test('energy-class rule (§4.4): tie floor, small / better tiers, interval, inconclusive, pending', () => {
  const v = (o) => C.decidePlacementEnergy(o).verdict;
  assert.equal(v({ deltaPct: -0.5, intervalPct: [-0.8, -0.2] }), 'tie', 'below the 1 % floor even with a narrow interval');
  assert.equal(v({ deltaPct: -2, intervalPct: [-2.5, -1.5] }), 'small better');
  assert.equal(v({ deltaPct: 2, intervalPct: [1.5, 2.5] }), 'small worse');
  assert.equal(v({ deltaPct: 4, intervalPct: [3, 5] }), 'worse');
  assert.equal(v({ deltaPct: -4, intervalPct: [-5, -3] }), 'better');
  assert.equal(v({ deltaPct: 4, intervalPct: [3, 5], better: 'high' }), 'better', 'endurance: higher is better');
  assert.equal(v({ deltaPct: -4, intervalPct: [-6, 0.5] }), 'tie', 'interval includes zero');
  assert.equal(v({ deltaPct: -1.5, intervalPct: [0.2, 0.8] }), 'inconclusive', 'interval on the other side of Δ');
  assert.equal(v({ deltaPct: -2, intervalPct: [-2.5, -1.5], nominalPct: 0.5 }), 'inconclusive', 'flown and analytic disagree in sign');
  assert.equal(v({ deltaPct: -2, intervalPct: [-4, -3], nominalPct: -3.5 }), 'inconclusive', '> 1 pt apart');
  assert.equal(v({ deltaPct: -2, intervalPct: [-2.8, -1.6], nominalPct: -2.4 }), 'small better', '0.4 pt apart: consistent');
  assert.equal(v({ deltaPct: 0.3, intervalPct: [-0.1, 0.7], nominalPct: -0.4 }), 'tie', 'both inside the floor: the sign carries no information');
  assert.equal(v({ deltaPct: 0.4 }), 'tie', 'the floor alone makes a tie (no interval needed)');
  const p = C.decidePlacementEnergy({ deltaPct: -2.2 });
  assert.equal(p.verdict, 'pending');
  assert.equal(p.tierIfResolved, 'small better');
  assert.equal(v({ deltaPct: NaN }), 'n/a');
  assert.equal(C.PLACEMENT_RULES.tieFloorFrac, 0.01);
  assert.equal(C.PLACEMENT_RULES.smallMaxFrac, C.RULES.energyTieFrac);
});

test('rate, continuous and envelope rules reuse the campaign rules on the pair', () => {
  assert.equal(C.decidePlacementRate({ k: 0, n: 9 }, { k: 9, n: 9 }).verdict, 'better');
  assert.equal(C.decidePlacementRate({ k: 9, n: 9 }, { k: 0, n: 9 }).verdict, 'worse');
  assert.equal(C.decidePlacementRate({ k: 4, n: 9 }, { k: 5, n: 9 }).verdict, 'tie', 'overlapping Wilson intervals');
  assert.equal(C.decidePlacementRate({ k: 0, n: 0 }, { k: 1, n: 1 }).verdict, 'n/a');
  const w = C.wilson(4, 9);
  assert.ok(w.lo < 4 / 9 && w.hi > 4 / 9);
  const grid = [0, 3, 6, 8, 10, 12];
  assert.equal(C.decidePlacementEnvelope(6, 10, grid).verdict, 'better', '2 grid steps');
  assert.equal(C.decidePlacementEnvelope(10, 6, grid).verdict, 'worse');
  assert.equal(C.decidePlacementEnvelope(8, 10, grid, { 10: { k: 2, n: 3 } }, { 10: { k: 3, n: 3 } }).verdict, 'tie', 'one step, overlapping Wilson intervals');
  assert.equal(C.decidePlacementContinuous([1.0, 1.1, 1.05], [2.0, 2.1, 2.2], 'low').verdict, 'worse');
  assert.equal(C.decidePlacementContinuous([1.0, 1.1, 1.05], [1.05, 1.1, 1.0], 'low').verdict, 'tie');
});

test('paired-seed deltas match runs by pairing key (not by order) and count the unpaired', () => {
  const ctx = ctxOf({ designs: ['ref', 'short-pods'] });
  const g5 = C.expandPlacement({ ...ctx, groups: ['G5'] }).filter((s) => s.method === 'flown' && s.tags.V === 17);
  const ref = g5.filter((s) => s.design === ctx.ref), vr = g5.filter((s) => s.design !== ctx.ref);
  assert.equal(ref.length, 3);
  const P = { 0: 200, 5: 210, 9: 205 };
  for (const s of ref) ctx.results.set(s.key, { metrics: { cruiseW: P[s.seed], landed: true } });
  for (const s of vr) if (s.seed !== 9) ctx.results.set(s.key, { metrics: { cruiseW: P[s.seed] * 1.02 + (s.seed === 5 ? 1 : 0), landed: true } });
  const d = C.pairedDeltas(ctx, ref, [...vr].reverse(), (m) => m.cruiseW);
  assert.equal(d.n, 2);
  assert.equal(d.unpaired, 1, 'seed 9 of the variant has no result');
  assert.ok(Math.abs(d.meanDiff - (0.02 * 200 + 0.02 * 210 + 1) / 2) < 1e-9);
  assert.ok(Math.abs(d.deltaPct - (100 * d.meanDiff) / 205) < 1e-9);
  // a sensitivity flown under another group / tags pairs only through asPaired
  const sens = vr.map((s) => ({ ...s, group: 'S', tags: { ...s.tags, sens: 'pusher-wake', part: 'G5' }, modelMod: { pusherWakeLoss: 0.06 } }));
  assert.equal(C.pairedDeltas(ctx, ref, sens, (m) => m.cruiseW).n, 0);
  assert.equal(C.pairedDeltas(ctx, ref, C.asPaired(sens, { group: 'G5', tags: (t) => ({ part: 'flown', V: t.V }), modelMod: undefined }), (m) => m.cruiseW).n, 2);
});

test('§4.7 projection: cuts in the plan order until the run fits; cut filters; calibration from finished runs', () => {
  const ctx = ctxOf();
  const specs = C.expandPlacement(ctx);
  const cheap = C.placementProjection(specs, { coreSPerSimS: 0.02, setupS: 0.6 }, { extraCoreH: 1.6 });
  assert.equal(cheap.cuts.length, 0);
  assert.ok(cheap.fits);
  const dear = C.placementProjection(specs, { coreSPerSimS: 0.2, setupS: 0.6 }, { extraCoreH: 1.6 });
  assert.ok(dear.cuts.length >= 1);
  assert.deepEqual(dear.cuts, [1, 2, 3, 4, 5].slice(0, dear.cuts.length), 'in order');
  for (let i = 1; i < dear.steps.length; i++) assert.ok(dear.steps[i].coreH <= dear.steps[i - 1].coreH);
  const f3 = C.placementCutFilter(3), f5 = C.placementCutFilter(5), f1 = C.placementCutFilter(1);
  assert.ok(specs.filter(f3).every((s) => s.group === 'G9' && ![0, 90].includes(s.tags.dir)));
  assert.ok(specs.filter(f5).every((s) => s.group === 'G14' && s.tags.kind === 'slow ×0.25'));
  assert.equal(specs.filter((s) => s.group === 'G14' && s.design === ctx.ref).filter(f5).length, 9 + 6 - 3 * 0, 'surface slow (3 × 3) + tilt slow (2 × 3)');
  assert.ok(specs.filter(f1).every((s) => s.group === 'G11'));
  // never dropped: G5, G6, G8, G12 and the G14 jams
  for (const f of [1, 2, 3, 4, 5].map(C.placementCutFilter)) assert.ok(!specs.some((s) => f(s) && (['G5', 'G6', 'G8', 'G12'].includes(s.group) || (s.group === 'G14' && /jam/.test(s.tags.kind)))));
  // calibration: the reference's G8 group
  const cs = C.placementCalibrationSpecs(ctx);
  assert.equal(cs.length, C.P_GROUPS.G8.expand(ctx).filter((s) => s.design === ctx.ref).length);
  assert.ok(cs.every((s) => s.design === ctx.ref && s.group === 'G8'));
  cs.slice(0, 4).forEach((s) => ctx.results.set(s.key, { wallS: 0.6 + 100 * 0.1, metrics: { simTime: 100 } }));
  const cal = C.placementCalibration(ctx, cs);
  assert.equal(cal.runs, 4);
  assert.ok(Math.abs(cal.coreSPerSimS - 0.1) < 1e-9);
  assert.ok(Math.abs(cal.realTimeFactor - 100 / 10.6) < 1e-9);
  assert.equal(C.placementCalibration(ctxOf(), cs), null);
  const txt = placementListText(specs, ctx, 3, cal).text;
  assert.match(txt, /calibrated 0\.1000 core-s per sim-s/);
  assert.match(txt, /§4\.7 cut order/);
});

test('pusher-wake model modification acts on pusher rotors only and is part of the run key', () => {
  const m0 = buildVehicle(getPreset('tilt-2p2@swap-pusher'));
  const m1 = C.applyModelMod(buildVehicle(getPreset('tilt-2p2@swap-pusher')), { pusherWakeLoss: 0.06 });
  const pushers = m1.rotors.map((r, i) => (r.pusher && r.fwMode !== 'off' ? i : -1)).filter((i) => i >= 0);
  assert.ok(pushers.length === 2);
  assert.throws(() => C.applyModelMod(buildVehicle(getPreset('tilt-2p2@ref')), { pusherWakeLoss: 0.06 }), /no pusher rotor/);
  assert.throws(() => C.applyModelMod(m0, { other: 1 }), /unknown modelMod/);
  const ctx = ctxOf({ designs: ['ref', 'swap-pusher'] });
  const a = C.makeRun({ group: 'S', scenario: 'x', design: 'tilt-2p2@swap-pusher', method: 'trim', trim: { kind: 'evalModel' }, env: C.calmEnv() }, ctx.versionTag);
  const b = C.makeRun({ group: 'S', scenario: 'x', design: 'tilt-2p2@swap-pusher', method: 'trim', trim: { kind: 'evalModel' }, env: C.calmEnv(), modelMod: { pusherWakeLoss: 0.06 } }, ctx.versionTag);
  assert.notEqual(a.key, b.key);
});

test("uncertainty scope 'placement': shared / airframe draws common to all 11, placement entries per variant, E1 coefficient shared", () => {
  const plan = U.makePlan(C.PLACEMENT_DESIGNS.map((d) => getPreset(d)), {}, { scope: 'placement' });
  assert.equal(plan.scope, 'placement');
  assert.deepEqual(plan.ids, C.PLACEMENT_DESIGNS);
  const dimsOf = (entry) => plan.dims.filter((d) => d.entry === entry);
  assert.equal(dimsOf('drag.boomDownload').length, 1, 'one shared E1 dimension');
  assert.equal(dimsOf('drag.interferenceQ').length, 1, 'tilt-2p2 design entries keyed by the airframe');
  const pl = plan.dims.filter((d) => plan.registry.find((e) => e.id === d.entry).scope === 'placement');
  assert.ok(pl.length >= 10);
  assert.ok(pl.every((d) => d.designs.length === 1 && d.designs[0] !== 'tilt-2p2@ref'), 'the reference carries no placement input');
  const has = (entry, id) => pl.some((d) => d.entry === entry && d.designs[0] === full(id));
  assert.ok(has('placement.nacelleDrag', 'wingtip-tilt') && has('placement.harnessMass', 'wingtip-tilt') && has('placement.pusherWake', 'swap-pusher'));
  assert.ok(has('placement.cantError', 'canted-lift') && has('placement.cantError', 'collective-shaft') && has('placement.standInDrag', 'low-boom'));
  // pure geometry moves have no installation input; the E11 harness delta (F9, frozen hook) is their only placement entry
  assert.ok(!pl.some((d) => ['wide-booms', 'long-front-arm', 'short-pods', 'underslung-lift'].map(full).includes(d.designs[0]) && d.entry !== 'placement.harnessMass'), 'pure geometry moves have no installation input');
  assert.ok(['wide-booms', 'long-front-arm', 'short-pods'].every((id) => has('placement.harnessMass', id)) && !pl.some((d) => d.designs[0] === full('underslung-lift')), 'F9 harness inputs follow the frozen hooks');
  const u = U.latinHypercube(3, plan.dims.length, 26)[1];
  const vals = plan.designs.map((c) => U.drawValues(plan, c, u));
  for (const id of ['drag.interferenceQ', 'esc.eff', 'drag.boomDownload']) {
    const xs = vals.filter((v) => v.has(id)).map((v) => v.get(id));
    if (xs.length) assert.equal(new Set(xs).size, 1, `${id} common to every design in a draw`);
  }
  const sm = ['low-boom', 'swap-pusher', 'tailboom-bars'].map((id) => vals[C.PLACEMENT_DESIGNS.indexOf(full(id))].get('placement.structureMass'));
  assert.equal(new Set(sm).size, 3, 'structure-mass factors independent per variant');
  // the three-design plan is unchanged by the placement registry
  const p3 = U.makePlan(U.MAIN_DESIGNS.map((d) => getPreset(d)));
  assert.ok(!p3.dims.some((d) => d.entry.startsWith('placement.') || d.entry === 'drag.boomDownload'));
  assert.equal(p3.scope, null);
});

test('placement uncertainty reduction feeds the energy verdicts (interval + nominal)', () => {
  assert.equal(C.reducePlacementUncertainty(null), null);
  const study = { meta: { draws: 512, seed: 26 }, summary: { placement: { ref: 'tilt-2p2@ref', level: 0.9, pairs: [{ a: 'tilt-2p2@short-pods', b: 'tilt-2p2@ref', metrics: { hoverPowerW: { intervalPct: [-5.2, -4.1], nominalPct: -4.7, n: 512 } } }] } } };
  const u = C.reducePlacementUncertainty(study);
  assert.equal(u.N, 512);
  const ctx = ctxOf({ designs: ['ref', 'short-pods'], groups: ['P0'], uncertainty: u });
  const specs = C.expandPlacement(ctx);
  for (const s of specs) if (s.tags.part === 'trim-nominal') ctx.results.set(s.key, { metrics: { hoverW: s.design === ctx.ref ? 1150 : 1096, cruiseW: 222, missionEnergyWh: 188, enduranceMin: 50 } });
  const sum = C.aggregatePlacement(ctx);
  const hov = sum.pairs['tilt-2p2@short-pods'].primary.find((p) => p.id === 'hover');
  assert.ok(Math.abs(hov.deltaPct - 100 * (1096 / 1150 - 1)) < 1e-9);
  assert.equal(hov.verdict, 'better', '−4.7 %, interval excludes 0, nominal agrees');
  assert.equal(sum.pairs['tilt-2p2@short-pods'].primary.find((p) => p.id === 'endurance').verdict, 'tie');
  assert.match(C.renderPlacementSummaryMd(sum), /Scorecard/);
  // figures in the campaign style: the scorecard and the Δ panels exist with these data; absent data → figure skipped
  const figs = buildPlacementFigures(sum);
  assert.ok(figs['placement-scorecard'] && figs['placement-energy-deltas']);
  assert.ok(!figs['placement-structures-rubric'], 'no E11 results attached');
  for (const svg of Object.values(figs)) { assert.match(svg, /^<svg [^>]*viewBox/); assert.ok(!/NaN|undefined/.test(svg)); }
  assert.match(figs['placement-scorecard'], /short-pods/);
  // E11 results (scripts/structures.js schema): governing as-built MoS, rubric total, flags; figure and md table appear
  const e11 = (mos, total, fails) => ({ result: { summary: { minMoSBuilt: mos, governing: 'boom-R (front)', governingLC: 'LC5b', governingLabel: 'hand load', fails, failsMarginal: 0, whirlFlags: 0 } }, rubric: { total } });
  ctx.structures = { label: 'PRELIMINARY', designs: { ref: e11(-0.157, 50, 2), 'short-pods': e11(-0.064, 51.6, 3) }, source: 'test' };
  const st = C.structuresOf(ctx.structures, 'tilt-2p2@short-pods');
  assert.equal(st.governingMoS, -0.064);
  assert.equal(st.rubricScore, 51.6);
  assert.match(st.governingCase, /boom-R \(front\) \(LC5b: hand load\)/);
  assert.deepEqual(st.flags, ['3 member(s) MoS < 0 as built']);
  const sum2 = C.aggregatePlacement(ctx);
  assert.equal(sum2.structures.ref.governingMoS, -0.157);
  assert.match(C.renderPlacementSummaryMd(sum2), /## Structures and manufacturability/);
  const figs2 = buildPlacementFigures(sum2);
  assert.ok(figs2['placement-structures-rubric']);
  for (const svg of Object.values(figs2)) assert.ok(!/NaN|undefined/.test(svg));
});

test('cache version tag: placement prefix, the code hash and the executor hash', () => {
  const t = placementVersionTag();
  assert.match(t, /^placement-1-[0-9a-f]{12}-[0-9a-f]{8}$/);
  assert.equal(t.slice(-8), C.placementExecutorHash());
});

test('strike counts read the E4 log of every flown run (lowest flown tilt, strike angle, exposure)', () => {
  const ctx = ctxOf({ designs: ['ref'], quick: true, groups: ['G8'] });
  const [s] = C.expandPlacement(ctx);
  ctx.results.set(s.key, { metrics: { limitExposure: { propStrike: { timeBeyondStrikeS: 0.4, timeBeyondContactS: 0, servos: [{ minDeg: -16.5, strikeBackDeg: -16 }, { minDeg: -14, strikeBackDeg: -16 }] } } } });
  const c = C.strikeCounts(ctx, [s], ctx.ref);
  assert.equal(c.runs, 1);
  assert.equal(c.exposureRuns, 1);
  assert.equal(c.contactRuns, 0);
  assert.equal(c.minTiltDeg, -16.5);
  assert.equal(c.strikeBackDeg, -16);
});

test('registry section: every placement entry, idempotent replacement, present in docs/PARAMETER_REGISTRY.md', () => {
  const sec = U.placementRegistryMarkdown();
  for (const e of U.PLACEMENT_REGISTRY) assert.ok(sec.includes(`\`${e.id}\``), e.id);
  const doc = '# Registry\n\ntext\n';
  const once = U.withPlacementRegistrySection(doc, sec), twice = U.withPlacementRegistrySection(once, sec);
  assert.equal(once, twice);
  const reg = fs.readFileSync(path.join(ROOT, 'docs/PARAMETER_REGISTRY.md'), 'utf8');
  assert.ok(reg.includes(U.PLACEMENT_REGISTRY_MARKERS.begin) && reg.includes(U.PLACEMENT_REGISTRY_MARKERS.end));
  for (const e of U.PLACEMENT_REGISTRY) assert.ok(reg.includes(`\`${e.id}\``), `${e.id} in PARAMETER_REGISTRY.md`);
});

test('driver arguments: short design ids, quick output folder, cuts', () => {
  const o = parseArgs(['--designs', 'ref,short-pods', '--quick', '--workers', '0']);
  assert.deepEqual(o.designs, ['tilt-2p2@ref', 'tilt-2p2@short-pods']);
  assert.equal(o.workers, 0);
  assert.equal(o.out, path.join('docs/placement-study/campaign', 'quick'));
  assert.equal(o.outBase, 'docs/placement-study/campaign');
  assert.equal(parseArgs(['--quick', '--no-write']).out, 'docs/placement-study/campaign');
  assert.deepEqual(parseArgs(['--cuts', '1,3']).cuts, [1, 3]);
  assert.equal(parseArgs(['--cuts', 'auto']).cuts, 'auto');
  assert.throws(() => parseArgs(['--cuts', '9']), /unknown cut/);
  assert.throws(() => parseArgs(['--designs', 'nope']), /unknown placement design/);
  assert.throws(() => parseArgs(['--groups', 'G3']), /unknown placement group/);
});

// ---- PLAN D4 (lead decisions on rule clarifications and tooling): the generator's aggregation / decision code
/** A flown run that passes every criterion (mission pass, safe landing, hold < 2 m, completed energy) and fired its faults. */
const passM = (o = {}) => ({ status: 'pass', pass: true, missionPass: true, finished: true, crashed: false, outcome: 'safe landing', totalWh: 100, cruiseW: 220, gustCtrlMaxM: 0.5, faults: [{ fired: true }], reasons: [], ...o });
const failM = (o = {}) => passM({ status: 'mission-fail', pass: false, missionPass: false, outcome: 'loss', crashed: true, finished: false, ...o });
const fill = (ctx, specs, f = () => passM()) => { for (const s of specs) ctx.results.set(s.key, { metrics: f(s) }); };

test('D4 item 1: the G8 primary and the ref-asbuilt rows see every G8 cell, incl. the calm cells filed under G2 and the 6.5 m/s 90° cells under G1', () => {
  const ctx = ctxOf({ designs: ['ref', 'wide-booms'], groups: ['P0', 'G1', 'G2', 'G8', 'S'] });
  const uniq = C.expandPlacement(ctx), byG = C.expandPlacementByGroup(ctx);
  // the hazard: the de-duplicated list files the shared keys under their first group
  assert.equal(uniq.filter((s) => s.group === 'G8' && s.tags.w === 0).length, 0, 'calm G8 keys are first-labelled G2');
  assert.equal(uniq.filter((s) => s.group === 'G8' && s.tags.w === 6.5 && s.tags.dir === 90).length, 0, '6.5 m/s 90° G8 keys are first-labelled G1');
  const g8 = byG.filter((s) => s.group === 'G8');
  assert.equal(g8.length, C.P_GROUPS.G8.expand(ctx).length);
  assert.equal(g8.filter((s) => s.tags.w === 0).length, 2 * 3, 'calm cells: 2 designs × 3 seeds');
  assert.ok(byG.length > uniq.length, 'shared keys appear once per group');
  assert.throws(() => C.expandPlacementByGroup(ctx, ['G3']), /unknown placement group/);
  // every run passes, except the reference's calm G8 cells: only a calm-aware envelope sees the difference
  // (the S group's G6 basis runs are left without a result: their plan flights need real basis metrics to expand)
  const refCalm = new Set(g8.filter((s) => s.design === ctx.ref && s.tags.w === 0).map((s) => s.key));   // keys (their unique-list lines carry G2 tags)
  fill(ctx, [...uniq, ...C.P_GROUPS.S.expand(ctx)].filter((s) => s.tags.base !== 'G6'), (s) => (refCalm.has(s.key) ? failM() : passM()));
  const sum = C.aggregatePlacement(ctx);
  const p = sum.pairs['tilt-2p2@wide-booms'].primary.find((x) => x.id === 'g8');
  assert.equal(p.complete, true);
  assert.equal(p.ref, null, 'the reference fails its calm cells');
  assert.equal(p.var, 12, 'the variant passes the whole grid');
  assert.equal(p.verdict, 'better', 'more than 2 grid steps');
  // the ref-asbuilt link rows: the reference's G8 envelope comes from its own G8 list (calm cells included)
  const t = sum.groups.S.tables.find((x) => /ref-asbuilt/.test(x.title));
  const row = t.rows.find((r) => /^G8 envelope m\/s \(D-G1/.test(r[0]));
  assert.equal(row[1], '< 0', 'ref: calm cells read (and failed) — not a truncated grid');
  assert.equal(row[2], '12.0', 'ref-asbuilt: its own S-group G8 cells');
});

test('D4 item 4: G14 two-row agreement downgrades a "better" only (a "worse" stands); the exposure row is always shown', () => {
  assert.deepEqual(C.combineG14Verdict('better', 'tie', 2, 1), { verdict: 'tie', downgraded: true });
  assert.deepEqual(C.combineG14Verdict('better', 'worse', 2, 1), { verdict: 'tie', downgraded: true });
  assert.deepEqual(C.combineG14Verdict('better', 'better', 2, 1), { verdict: 'better', downgraded: false });
  assert.deepEqual(C.combineG14Verdict('better', 'tie', 2, 2), { verdict: 'better', downgraded: false }, 'same servo count: no second row needed');
  assert.deepEqual(C.combineG14Verdict('worse', 'tie', 2, 1), { verdict: 'worse', downgraded: false }, 'a penalty is never downgraded');
  assert.deepEqual(C.combineG14Verdict('worse', 'better', 2, 1), { verdict: 'worse', downgraded: false });
  assert.equal(C.g14ExposureVerdict({ n: 0 }, { n: 3 }), 'n/a');
  assert.equal(C.g14ExposureVerdict({ n: 12, lo: 0, hi: 0.49 }, { n: 12, lo: 0.76, hi: 1 }), 'worse');
  // through the aggregation: collective-shaft (1 tilt servo) loses every surface / slow case but survives every tilt jam →
  // pooled rate worse, exposure tie (1 × 0/12 lost vs 2 × 0/12 lost): the generator used to downgrade this to tie
  const ctx = ctxOf({ designs: ['ref', 'collective-shaft'], groups: ['P0', 'G14'] });
  const specs = C.expandPlacement(ctx);
  fill(ctx, specs, (s) => (s.group === 'G14' && s.design !== ctx.ref && s.tags.part !== 'tilt-jam' ? failM({ outcome: 'loss' }) : passM()));
  const row = C.aggregatePlacement(ctx).pairs['tilt-2p2@collective-shaft'].primary.find((x) => x.id === 'g14');
  assert.equal(row.exposure.verdict, 'tie');
  assert.equal(row.exposure.var.nTilt, 1);
  assert.equal(row.exposure.ref.nTilt, 2);
  assert.equal(row.verdict, 'worse');
  assert.ok(!row.g14Downgraded);
  assert.match(row.text, /tilt exposure .* \(N_tilt 1 vs 2; tie\)/);
  // mirror image: the variant wins the pooled rate but loses a tilt jam per seed → exposure not "better" → tie
  const ctx2 = ctxOf({ designs: ['ref', 'collective-shaft'], groups: ['P0', 'G14'] });
  fill(ctx2, specs, (s) => (s.group === 'G14' && s.design === ctx2.ref && s.tags.part !== 'tilt-jam' ? failM({ outcome: 'loss' }) : s.group === 'G14' && s.design !== ctx2.ref && s.tags.part === 'tilt-jam' && s.tags.at === 'hover +2 s' ? failM({ outcome: 'loss' }) : passM()));
  const row2 = C.aggregatePlacement(ctx2).pairs['tilt-2p2@collective-shaft'].primary.find((x) => x.id === 'g14');
  assert.equal(row2.verdict, 'tie');
  assert.equal(row2.g14Downgraded, true);
  assert.match(row2.text, /a "better" needs both rows to agree/);
});

test('D4 item 5: an envelope with a missing grid wind, direction or result is "n/a (incomplete)", primary and pairwise', () => {
  const ctx = ctxOf({ designs: ['ref', 'low-boom'], groups: ['P0', 'G8', 'G9'] });
  const specs = C.expandPlacement(ctx);
  const g8 = specs.filter((s) => s.group === 'G8');
  const v = 'tilt-2p2@low-boom';
  assert.equal(C.envelopeCompleteness(ctx, g8, ctx.ref, C.P_GROUPS.G8.grid(ctx).winds).complete, false, 'no result yet');
  fill(ctx, specs);
  const winds = C.P_GROUPS.G8.grid(ctx).winds;
  assert.deepEqual(C.envelopeCompleteness(ctx, g8, ctx.ref, winds), { complete: true, missingWinds: [], missingDirs: [], missingRuns: 0 });
  assert.deepEqual(C.envelopeCompleteness(ctx, g8, ctx.ref, [...winds, 14]).missingWinds, [14], 'a grid wind without a run');
  assert.deepEqual(C.envelopeCompleteness(ctx, g8.filter((s) => !(s.design === ctx.ref && s.tags.w === 8 && s.tags.dir === 135)), ctx.ref, winds).missingDirs, ['8/135'], 'a direction missing at one wind');
  let sum = C.aggregatePlacement(ctx);
  const na0 = sum.scorecard[v].counts['n/a'];
  assert.equal(sum.pairs[v].primary.find((x) => x.id === 'g8').verdict, 'tie', 'complete: decided');
  assert.equal(sum.pairs[v].primary.find((x) => x.id === 'g9').complete, true);
  // drop the variant's results at one direction of one wind (G8) and one calm cell (G9)
  for (const s of g8) if (s.design === v && s.tags.w === 10 && s.tags.dir === 45) ctx.results.delete(s.key);
  const g9calm = specs.find((s) => s.group === 'G9' && s.design === ctx.ref && s.tags.w === 0 && s.tags.A === 3.5);
  ctx.results.delete(g9calm.key);
  sum = C.aggregatePlacement(ctx);
  const p8 = sum.pairs[v].primary.find((x) => x.id === 'g8'), p9 = sum.pairs[v].primary.find((x) => x.id === 'g9');
  for (const p of [p8, p9]) {
    assert.equal(p.verdict, 'n/a');
    assert.equal(p.complete, false);
    assert.equal(p.ref, null);
    assert.equal(p.var, null);
    assert.match(p.text, /^n\/a \(incomplete\)/);
  }
  assert.match(p8.text, /low-boom: 3 run\(s\) without a result/);
  assert.match(p9.text, /ref: 1 run\(s\) without a result/);
  // the pairwise secondary envelope rows read the same
  const s8 = sum.pairs[v].secondary.find((x) => x.group === 'G8' && x.scenario === 'envelope');
  assert.equal(s8.verdict, 'n/a');
  assert.equal(s8.var, 'incomplete');
  assert.notEqual(s8.ref, 'incomplete');
  assert.equal(sum.pairs[v].secondary.find((x) => x.group === 'G9' && x.scenario === 'gust 3.5 envelope').verdict, 'n/a');
  assert.notEqual(sum.pairs[v].secondary.find((x) => x.group === 'G9' && x.scenario === 'gust 0 envelope').verdict, 'n/a', 'another gust is complete');
  assert.equal(sum.scorecard[v].counts['n/a'], na0 + 2, 'the two envelopes move from decided to n/a');
  assert.match(C.renderPlacementSummaryMd(sum), /n\/a \(incomplete\)/);
});

test('D4 items 2 and 3: energy precedence — inconclusive first, except both |Δ| and |nominal Δ| inside the floor (tie, flagged); interval on the other side of Δ → inconclusive', () => {
  const d = (o) => C.decidePlacementEnergy(o);
  const ex = d({ deltaPct: 0.4, intervalPct: [-0.2, 1.1], nominalPct: -0.5 });
  assert.equal(ex.verdict, 'tie');
  assert.equal(ex.floorExemption, true, 'the literal reading would be inconclusive (sign flip)');
  assert.match(ex.text, /floor exemption \(D4 item 2\)/);
  assert.equal(d({ deltaPct: 0.4, intervalPct: [-0.2, 1.1], nominalPct: 0.6 }).floorExemption, undefined, 'no disagreement: plain floor tie');
  assert.equal(d({ deltaPct: 0.4, intervalPct: [0.9, 2.1], nominalPct: 1.5 }).verdict, 'inconclusive', '|nominal| ≥ 1 %: the exemption does not apply (gap 1.1 pt)');
  assert.equal(d({ deltaPct: 0.5, intervalPct: [0.9, 2.1], nominalPct: 1.2 }).verdict, 'tie', 'gap 0.7 pt: no disagreement, floor tie');
  assert.equal(d({ deltaPct: -0.3, nominalPct: 0.2 }).verdict, 'tie', 'both inside the floor, sign flip');
  assert.equal(d({ deltaPct: 1.5, intervalPct: [-3, -0.5], nominalPct: 1.4 }).verdict, 'inconclusive', 'D4 item 3: interval excludes 0 on the other side of Δ');
  assert.equal(d({ deltaPct: -4, intervalPct: [0.2, 3], nominalPct: -3.5 }).verdict, 'inconclusive');
  assert.equal(d({ deltaPct: 4, intervalPct: [-6, 0.5], nominalPct: 3.6 }).verdict, 'tie', 'interval includes 0');
});

test('D4 items 6 and 7: requirements from the P0 statuses; flown energy rows keep every completed run and report its D-G1 flags', () => {
  const ctx = ctxOf({ designs: ['ref', 'tailboom-bars'], groups: ['P0', 'G5'] });
  const specs = C.expandPlacement(ctx);
  const v = 'tilt-2p2@tailboom-bars';
  const trim = (d) => ({ hoverW: 1150, cruiseW: 222, missionEnergyWh: 188, enduranceMin: 50, reqFail: d === ctx.ref ? ['SKY3-001'] : ['SKY3-001', 'SKY3-009'] });
  const P = { 0: 200, 5: 210, 9: 205 };
  fill(ctx, specs, (s) => {
    if (s.method === 'trim') return trim(s.design);
    const W = P[s.seed] * (s.design === v ? 1.02 : 1);
    // the variant's seed-5 flight has an operational-limit violation and a model-domain flag: still a completed flight
    if (s.design === v && s.seed === 5) return passM({ cruiseW: W, status: 'operational-limit-violation', reasons: [{ name: 'bank', category: 'operational-limit' }, { name: 'rotor-vrs', category: 'model-domain' }] });
    return passM({ cruiseW: W });
  });
  const sum = C.aggregatePlacement(ctx);
  assert.deepEqual(sum.pairs[v].newFails, ['SKY3-009'], 'item 6: P0 reqFail of the variant minus the reference');
  assert.match(sum.scorecard[v].flags[0], /SKY3-009 — disqualifying unless fixed/);
  const wh = sum.pairs[v].primary.find((x) => x.id === 'whkm');
  assert.equal(wh.paired.n, 3, 'item 7: the limit-violation flight stays in the mean');
  assert.ok(Math.abs(wh.deltaPct - 2) < 1e-9);
  assert.deepEqual(wh.runFlags, { runs: 6, invalid: 0, limitViolation: 1, modelDomain: 1 });
  assert.match(wh.source, /6 flights: 0 invalid, 1 limit-violation, 1 model-domain, all in the mean/);
  assert.deepEqual(C.energyRunFlags(ctx, [specs[0], specs[0], null]), { runs: 1, invalid: 0, limitViolation: 0, modelDomain: 0 }, 'duplicates counted once');
});
