// scripts/placement-performance/composite-analyse.mjs — aggregation of the EXPLORATORY §4.6 composite flights (PLAN
// §4.6, D5 item 4; never scored) with the repository's own placement aggregation (src/analysis/campaign.js
// aggregatePlacement, decidePlacementEnergy) in a temporary tree (lib.mjs compositeTree: the repository code +
// results/composite/registry.patch). Inputs: results/composite/results.jsonl (the flights and trims) and
// results/composite/uncertainty.json (the composites' own paired uncertainty run). Output: results/composite/summary.json.
// The classes it writes are orientation only, never a verdict. A few seconds.
//
//   node scripts/placement-performance/composite-analyse.mjs [--out FILE] [--root DIR] [--composite DIR]
//
// Without --out it writes FILE = results/composite/summary.json. --check compares the result with the existing
// summary.json (every field but "generated") and exits non-zero on a difference.
import fs from 'node:fs';
import path from 'node:path';
import { isDeepStrictEqual } from 'node:util';
import { argValue, studyPaths, readJSON, readJSONL, compositeTree, isMain } from './lib.mjs';
import { COMPOSITE_DESIGNS, COMPOSITE_SEEDS, COMPOSITE_GROUPS, COMPOSITE_TAG, P0_TAG } from './composite-fly.mjs';

/** The composite summary object (summary.json) from the records and the uncertainty run in compositeDir. */
export async function analyseComposites(treeUrl, compositeDir) {
  const C = await import(treeUrl('src/analysis/campaign.js'));
  const { loadRoles } = await import(treeUrl('scripts/campaign.js'));
  const designs = [...COMPOSITE_DESIGNS], SEEDS = [...COMPOSITE_SEEDS];
  const { roles, servoRoles } = await loadRoles(designs);
  const UF = path.join(compositeDir, 'uncertainty.json');
  const UNC = fs.existsSync(UF) ? readJSON(UF) : null;
  const unc = UNC && UNC.meta?.draws === 512 && !UNC.meta?.quick ? C.reducePlacementUncertainty(UNC) : null;
  const ctx = C.makePlacementContext({ designs, groups: [...COMPOSITE_GROUPS], seeds: SEEDS, versionTag: COMPOSITE_TAG, roles, servoRoles, cuts: [], uncertainty: unc });
  const rec = new Map(readJSONL(path.join(compositeDir, 'results.jsonl')).map((l) => [l.key, l]));
  // P0 records keep the key of the original composite P0 run (P0_TAG); a re-fly writes them under the composite tag
  const find = (s) => rec.get(s.key) ?? (s.group === 'P0' ? rec.get(C.runKey(s, P0_TAG)) : undefined);
  let filled = 0; const missing = [];
  for (let stage = 0; stage < 3; stage++) for (const s of C.expandPlacement(ctx)) {
    if (ctx.results.has(s.key)) continue;
    const c = find(s);
    if (c && c.metrics) { ctx.results.set(s.key, { metrics: c.metrics, wallS: c.wallS }); filled++; }
  }
  for (const s of C.expandPlacement(ctx)) if (!ctx.results.has(s.key) && !(s.group === 'G6')) missing.push(`${s.group} ${s.design} ${s.scenario}`);
  const S = C.aggregatePlacement(ctx);
  // G6: the 45-min reference plan re-seeded (seeds 1, 6, 11), read by the flight driver's keys
  const ver = C.expandPlacement(ctx).filter((s) => s.group === 'G6' && s.tags.part === 'verify' && s.tags.plan === 'reference');
  const g6 = {};
  for (const v of ver) for (const sd of SEEDS) {
    const spec = C.makeRun({ group: 'G6', scenario: `verify reference seed ${sd}`, design: v.design, method: 'flown', env: v.env, mission: v.mission, seed: sd, sensors: v.sensors, maxTime: v.maxTime, expectSimS: v.expectSimS, tags: { ...v.tags, seed: sd } }, COMPOSITE_TAG);
    const c = rec.get(spec.key);
    (g6[v.design] ||= {})[sd] = c ? { totalWh: c.metrics.finished ? c.metrics.totalWh : null, outcome: c.metrics.outcome, status: c.metrics.status } : null;
  }
  const out = { generated: new Date().toISOString(), seeds: SEEDS, designs, filled, missing: missing.length, missingList: missing.slice(0, 20), g6, uncertainty: unc ? { draws: UNC.meta.draws, seed: UNC.meta.seed, dims: UNC.meta.dims, dimsByScope: UNC.meta.dimsByScope, level: UNC.meta.level, generated: UNC.meta.generated, cpuSecondsPerDesignDraw: UNC.meta.cpuSecondsPerDesignDraw } : null, variants: {} };
  for (const v of designs.slice(1)) {
    const pr = S.pairs[v].primary.map((p) => ({ id: p.id, ref: p.ref, var: p.var, deltaPct: p.deltaPct, verdict: p.verdict, text: p.text, counts: p.counts ?? null, source: p.source, exposure: p.exposure ?? null }));
    const se = S.pairs[v].secondary.map((r) => ({ group: r.group, label: r.label ?? r.scenario, verdict: r.verdict, text: r.text ?? (r.reasons || []).join('; ') }));
    const m = (d) => Object.values(g6[d] || {}).map((x) => x?.totalWh).filter(Number.isFinite);
    const pairs = SEEDS.map((sd) => [g6['tilt-2p2@ref']?.[sd]?.totalWh, g6[v]?.[sd]?.totalWh]).filter(([a, b]) => Number.isFinite(a) && Number.isFinite(b));
    const g6d = pairs.map(([a, b]) => 100 * (b / a - 1));
    out.variants[v] = { secondaryFull: S.pairs[v].secondary.filter((r) => ['G12', 'G14', 'G8', 'G9'].includes(r.group) && r.verdict !== 'n/a'), primary: pr, secondaryDecided: se.filter((r) => r.verdict !== 'tie'), secondaryCounts: se.reduce((a, r) => ((a[r.verdict] = (a[r.verdict] || 0) + 1), a), {}),
      g6: { refMeanWh: m('tilt-2p2@ref').reduce((a, b) => a + b, 0) / Math.max(1, m('tilt-2p2@ref').length), varMeanWh: m(v).reduce((a, b) => a + b, 0) / Math.max(1, m(v).length), pairedDeltaPct: g6d, meanDeltaPct: g6d.length ? g6d.reduce((a, b) => a + b, 0) / g6d.length : null },
      strike: S.strike[v], scorecard: S.scorecard[v] };
    const ucm = (k) => unc?.placement?.pairs?.find((p) => p.a === v && p.b === designs[0])?.metrics?.[k] ?? null;
    const prim = (id) => pr.find((p) => p.id === id);
    const rowsE = [
      { id: 'mission', basis: 'flown G6 reference plan, mean of 3 paired seeds', deltaPct: out.variants[v].g6.meanDeltaPct, uc: 'missionEnergyWh', better: 'low' },
      { id: 'endurance', basis: 'trim (P0)', deltaPct: prim('endurance').deltaPct, uc: 'enduranceMin', better: 'high' },
      { id: 'whkm', basis: 'flown G5 17 m/s, 3 paired seeds', deltaPct: prim('whkm').deltaPct, uc: 'cruisePowerW', better: 'low' },
      { id: 'hover', basis: 'trim (P0)', deltaPct: prim('hover').deltaPct, uc: 'hoverPowerW', better: 'low' },
    ];
    out.variants[v].energyOrientation = rowsE.map((r) => { const u = ucm(r.uc); const d = C.decidePlacementEnergy({ deltaPct: r.deltaPct, intervalPct: u?.intervalPct ?? null, nominalPct: u?.nominalPct ?? null, better: r.better }); return { ...r, intervalPct: u?.intervalPct ?? null, interval95Pct: u?.interval95Pct ?? null, nominalPct: u?.nominalPct ?? null, medianPct: u?.medianPct ?? null, n: u?.n ?? null, infeasibleOrMissing: u?.infeasibleOrMissing ?? null, orientationClass: d.verdict, text: d.text }; });
    out.variants[v].extraUc = Object.fromEntries(['tw', 'twBalanced', 'twBalancedWorst', 'mtow'].map((k) => [k, ucm(k)]));
  }
  out.refStrike = S.strike['tilt-2p2@ref'];
  { const v0 = designs[1]; const pr0 = S.pairs[v0].primary; const g = (id) => pr0.find((p) => p.id === id);
    out.refFresh = { g6MeanWh: out.variants[v0].g6.refMeanWh, g6Wh: SEEDS.map((sd) => g6['tilt-2p2@ref']?.[sd]?.totalWh ?? null), whkm: g('whkm').ref, g8: g('g8').ref, g9: g('g9').ref, g12h: g('g12h').counts?.ref, g12c: g('g12c').counts?.ref, g14: g('g14').counts?.ref,
      g12pooled: S.pairs[v0].secondary.find((r) => /pooled/.test(r.label || '') && r.group === 'G12')?.ref ?? null }; }
  return out;
}

if (isMain(import.meta.url)) {
  const argv = process.argv.slice(2), P = studyPaths(argv);
  const tree = compositeTree(P.root, P.composite);
  let out;
  try { out = await analyseComposites(tree.url, P.composite); } finally { tree.remove(); }
  const file = argValue(argv, '--out', path.join(P.composite, 'summary.json'));
  if (argv.includes('--check')) {
    const old = readJSON(path.join(P.composite, 'summary.json'));
    const same = isDeepStrictEqual(JSON.parse(JSON.stringify({ ...out, generated: null })), { ...old, generated: null });
    console.log(same ? 'summary.json reproduced (every field but "generated")' : 'summary.json DIFFERS');
    process.exitCode = same ? 0 : 1;
  } else {
    fs.writeFileSync(file, JSON.stringify(out, null, 1));
    console.log(`wrote ${file}: ${out.filled} cells, ${out.missing} missing`);
  }
  for (const [v, x] of Object.entries(out.variants)) { console.log(v); for (const p of x.primary) console.log('  ', p.id, p.verdict, p.deltaPct != null ? p.deltaPct.toFixed(2) : '', (p.text || '').slice(0, 140)); console.log('   G6 3-seed', x.g6.meanDeltaPct?.toFixed(2), JSON.stringify(x.g6.pairedDeltaPct.map((d) => +d.toFixed(2)))); console.log('   secondary', JSON.stringify(x.secondaryCounts)); }
}
