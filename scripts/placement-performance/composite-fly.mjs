// scripts/placement-performance/composite-fly.mjs — flight driver of the EXPLORATORY §4.6 composites (PLAN §4.6, D5
// item 4; never scored): the reference and the two composites (cx-swap-under, cx-short-under) on fresh seeds [1, 6, 11]
// in the groups behind the nine primary rows — P0 trims, G5 (15 / 17 / 20 / 22 m/s flown + the trim speed sweep), the G6
// 45-min reference plan once per seed, G8, G9, G12 and G14 — through the repository executors in a temporary tree
// (lib.mjs compositeTree: the repository code + results/composite/registry.patch). Cache tag 'cx-explore-1'.
//
//   node scripts/placement-performance/composite-fly.mjs --list
//   node scripts/placement-performance/composite-fly.mjs --cache DIR [--workers 2] [--results FILE]
//   node scripts/placement-performance/composite-fly.mjs --cache DIR --assemble --results FILE [--p0-cache DIR]
//
// --list prints the run list and exits. Otherwise every run not yet in --cache DIR is flown on --workers worker processes
// (default 2, the study's CPU rule) and cached there; --results FILE then writes one results.jsonl line per run
// (src/analysis/campaign.js resultLine). --assemble only reads the cache. --p0-cache DIR also looks P0 records up under
// the P0 tag of the original composite run (P0_TAG below), whose lines keep that key. About 1.5 h of flight on 3 workers.
//
// The committed records (results/composite/results.jsonl) were flown this way, in two passes: the flights on 3 worker
// processes (the lead had asked for 2; no effect on any result, D5 item 4), then the 3 G5 trim-sweep cells, which the
// first driver skipped because it kept flown runs only, as trims (no flight). The P0 trims came from
// scripts/placement-campaign.js --groups P0 in the same tree. The composites fly swirl-off only, so the E10 fix (D5 item 1)
// does not touch them.
import fs from 'node:fs';
import path from 'node:path';
import { argValue, studyPaths, compositeTree, isMain } from './lib.mjs';

export const COMPOSITE_DESIGNS = Object.freeze(['tilt-2p2@ref', 'tilt-2p2@cx-swap-under', 'tilt-2p2@cx-short-under']);
export const COMPOSITE_SEEDS = Object.freeze([1, 6, 11]);
export const COMPOSITE_GROUPS = Object.freeze(['P0', 'G5', 'G6', 'G8', 'G9', 'G12', 'G14']);
export const COMPOSITE_TAG = 'cx-explore-1';
/** Cache tag of the original composite P0 run (scripts/placement-campaign.js in the composite tree at that time). */
export const P0_TAG = 'placement-1-90d13ef4c686-10d0fb22';

/** The G6 reference plan re-seeded: one verify flight per design and seed (the campaign flies G6 on seed 0 only). */
export function g6ReferenceSpecs(C, ctx) {
  const ver = C.expandPlacement(ctx).filter((s) => s.group === 'G6' && s.tags.part === 'verify' && s.tags.plan === 'reference');
  const out = [];
  for (const v of ver) for (const sd of COMPOSITE_SEEDS) out.push(C.makeRun({ group: 'G6', scenario: `verify reference seed ${sd}`, design: v.design, method: 'flown', env: v.env, mission: v.mission, seed: sd, sensors: v.sensors, maxTime: v.maxTime, expectSimS: v.expectSimS, tags: { ...v.tags, seed: sd } }, COMPOSITE_TAG));
  return out;
}

/** The composite run list (P0 trims, then every non-G6 spec of the expansion, then the re-seeded G6 reference plan). */
export async function compositeSpecs(treeUrl) {
  const C = await import(treeUrl('src/analysis/campaign.js'));
  const { loadRoles } = await import(treeUrl('scripts/campaign.js'));
  const { roles, servoRoles } = await loadRoles([...COMPOSITE_DESIGNS]);
  const ctx = C.makePlacementContext({ designs: [...COMPOSITE_DESIGNS], groups: [...COMPOSITE_GROUPS], seeds: [...COMPOSITE_SEEDS], versionTag: COMPOSITE_TAG, roles, servoRoles, cuts: [] });
  const all = C.expandPlacement(ctx);
  let specs = [...all.filter((s) => s.group === 'P0'), ...all.filter((s) => s.group !== 'P0' && s.group !== 'G6'), ...g6ReferenceSpecs(C, ctx)];
  const seen = new Set(); specs = specs.filter((s) => (seen.has(s.key) ? false : (seen.add(s.key), true)));
  return { C, ctx, specs };
}

if (isMain(import.meta.url)) {
  const argv = process.argv.slice(2), P = studyPaths(argv);
  const cache = argValue(argv, '--cache'), p0cache = argValue(argv, '--p0-cache'), file = argValue(argv, '--results');
  if (!argv.includes('--list') && !cache) throw new Error('--cache DIR is required (the run cache; flights are resumable)');
  const tree = compositeTree(P.root, P.composite);
  try {
    const { C, specs } = await compositeSpecs(tree.url);
    const { readCache, writeCache, runPool } = await import(tree.url('scripts/campaign.js'));
    const by = {}; for (const s of specs) { const k = `${s.group} ${s.design.split('@')[1]} ${s.method}`; by[k] = (by[k] || 0) + 1; }
    process.stderr.write(`runs ${specs.length}: ${JSON.stringify(by)}\nseeds: ${[...new Set(specs.map((s) => s.seed))].join(', ')}\n`);
    const lookup = (s) => {
      const c = readCache(cache, s.key);
      if (c) return { spec: s, c };
      if (s.group === 'P0' && p0cache) { const key = C.runKey(s, P0_TAG), c0 = readCache(p0cache, key); if (c0) return { spec: { ...s, key }, c: c0 }; }
      return null;
    };
    if (!argv.includes('--list')) fs.mkdirSync(cache, { recursive: true });
    if (!argv.includes('--list') && !argv.includes('--assemble')) {
      const workers = Number(argValue(argv, '--workers', 2));
      const todo = specs.filter((s) => !lookup(s));
      let n = 0; const t0 = Date.now();
      await runPool(todo, workers, (s, res) => {
        n++;
        if (res && res.error) { process.stderr.write(`ERROR ${s.group} ${s.design} ${s.scenario}: ${res.error.split('\n')[0]}\n`); fs.appendFileSync(path.join(cache, 'errors.log'), JSON.stringify({ key: s.key, error: res.error }) + '\n'); return; }
        writeCache(cache, s, res);
        if (n % 20 === 0) process.stderr.write(`[${n}/${todo.length}] ${((Date.now() - t0) / 60000).toFixed(1)} min\n`);
      });
      process.stderr.write(`flew ${n} runs in ${((Date.now() - t0) / 60000).toFixed(1)} min\n`);
    }
    if (!argv.includes('--list') && file) {
      const lines = []; let missing = 0;
      for (const s of specs) { const h = lookup(s); if (!h) { missing++; continue; } lines.push(JSON.stringify(C.resultLine(h.spec, { metrics: h.c.metrics, wallS: h.c.wallS }))); }
      fs.writeFileSync(file, lines.join('\n') + '\n');
      process.stderr.write(`wrote ${lines.length} lines to ${file} (${missing} runs not in the cache)\n`);
    }
  } finally { tree.remove(); }
}
