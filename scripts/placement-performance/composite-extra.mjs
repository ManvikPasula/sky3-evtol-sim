// scripts/placement-performance/composite-extra.mjs — extra read-outs of the exploratory §4.6 composites for
// results/performance.md §8 and figures/performance-composite.svg: G12 complete-motor-failure saves split by failed
// rotor role (tilt / lift), saturation of the remaining tilt servo at its back-tilt stop, and load-flagged runs and
// peak load factor in G8 / G9 / G12 / G14. "fresh" = the composite flights (ref + 2 composites, seeds 1 / 6 / 11,
// results/composite/results.jsonl); "campaign" = the atoms in the decision campaign (seeds 0 / 5 / 9). Read-only.
// Never scored.
//
//   node scripts/placement-performance/composite-extra.mjs [--out FILE] [--root DIR] [--composite DIR]
import fs from 'node:fs';
import path from 'node:path';
import { argValue, studyPaths, readJSONL, campaignResults, isMain } from './lib.mjs';

/** Back-tilt stop (deg) per design, as frozen by the F7 clip. */
export const TILT_STOP = Object.freeze({ ref: -15, 'cx-swap-under': -10, 'cx-short-under': -14, 'swap-pusher': -10, 'short-pods': -14, 'underslung-lift': -15 });

function g12(rows, d) {
  const o = { tiltFail: [0, 0], liftFail: [0, 0], byCond: {}, tiltSatAtStop: [0, 0] };
  for (const r of rows) {
    if (r.group !== 'G12' || r.design !== `tilt-2p2@${d}` || !r.tags.cond.startsWith('fail')) continue;
    const safe = r.outcome === 'safe landing' ? 1 : 0;
    const k = r.tags.role === 'tilt' ? 'tiltFail' : 'liftFail';
    o[k][0] += safe; o[k][1] += 1;
    const c = (o.byCond[r.tags.cond] ||= [0, 0]); c[0] += safe; c[1] += 1;
    if (r.tags.role === 'tilt') {
      const rem = r.metrics.limitExposure.propStrike.servos.filter((s) => s.name !== `tilt-${r.tags.name}`);
      o.tiltSatAtStop[1] += 1;
      o.tiltSatAtStop[0] += rem.some((s) => s.minDeg <= TILT_STOP[d] + 0.5) ? 1 : 0;
    }
  }
  return o;
}
function loads(rows, d, groups = ['G8', 'G9', 'G12', 'G14']) {
  const lf = {}; let mx = 0;
  for (const r of rows) {
    if (r.design !== `tilt-2p2@${d}` || !groups.includes(r.group) || r.method !== 'flown') continue;
    if ((r.limitViolations || []).some((x) => JSON.stringify(x).toLowerCase().includes('load'))) lf[r.group] = (lf[r.group] || 0) + 1;
    mx = Math.max(mx, (r.metrics || {}).maxLoadG || 0);
  }
  return { loadFlagRuns: lf, maxLoadG: +mx.toFixed(2) };
}

/** { fresh: { ref, cx-swap-under, cx-short-under }, campaign: { ref, swap-pusher, short-pods, underslung-lift } }. */
export function compositeExtra(compositeRows, campaignRows) {
  return {
    fresh: Object.fromEntries(['ref', 'cx-swap-under', 'cx-short-under'].map((d) => [d, { g12: g12(compositeRows, d), ...loads(compositeRows, d) }])),
    campaign: Object.fromEntries(['ref', 'swap-pusher', 'short-pods', 'underslung-lift'].map((d) => [d, { g12: g12(campaignRows, d), ...loads(campaignRows, d) }])),
  };
}

if (isMain(import.meta.url)) {
  const argv = process.argv.slice(2), P = studyPaths(argv);
  const out = compositeExtra(readJSONL(path.join(P.composite, 'results.jsonl')), campaignResults(P.root));
  const file = argValue(argv, '--out');
  if (file) fs.writeFileSync(file, JSON.stringify(out, null, 1));
  for (const [k, v] of Object.entries(out)) for (const [d, x] of Object.entries(v)) console.log(k, d, JSON.stringify(x.g12.tiltFail), JSON.stringify(x.g12.liftFail), JSON.stringify(x.g12.tiltSatAtStop), JSON.stringify(x.loadFlagRuns), x.maxLoadG);
}
