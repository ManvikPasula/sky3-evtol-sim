// scripts/placement-performance/authority.mjs — the P0 "authority margins" records of the placement campaign per design
// (hover roll / pitch / yaw fractions and collective g, cold low-SoC hover, end-of-conversion pitch-up, transition and
// airplane summaries, cruise modes, cruise motor-out) for results/performance.md §7 and the hypotheses. Read-only.
//
//   node scripts/placement-performance/authority.mjs [--out FILE] [--root DIR]
//
// Prints one line per design (authority, then the P0 "placement facts"); generate.mjs calls authorityMargins() itself.
import fs from 'node:fs';
import { argValue, studyPaths, campaignResults, isMain } from './lib.mjs';

/** { <placement id>: { hoverNominal, cold, eoc, summary, modes, motorOut } } from the P0 authority records. */
export function authorityMargins(results) {
  const out = {};
  for (const r of results.filter((x) => x.group === 'P0' && x.scenario.startsWith('authority'))) {
    const m = r.metrics, id = r.design.split('@')[1];
    const h = m.hoverNominal, s = m.summary;
    out[id] = { hoverNominal: h, cold: m.hoverColdLowSoc, eoc: m.endOfConversion, summary: { hover: s.hover, transition: s.transition, airplane: s.airplane }, modes: m.cruiseModes, motorOut: m.motorOut };
  }
  return out;
}

if (isMain(import.meta.url)) {
  const argv = process.argv.slice(2), P = studyPaths(argv);
  const L = campaignResults(P.root);
  const out = authorityMargins(L);
  const ref = out.ref.hoverNominal;
  const pc = (x, y) => (100 * (x / y - 1)).toFixed(1);
  for (const r of L.filter((x) => x.group === 'P0' && x.scenario.startsWith('authority'))) {
    const m = r.metrics, id = r.design.split('@')[1], h = m.hoverNominal, s = m.summary;
    console.log(id.padEnd(17), 'hov r/p/y', h.roll, h.pitch, h.yaw, 'coll', h.collectiveG, '| Δ% r/p/y', pc(h.roll, ref.roll), pc(h.pitch, ref.pitch), pc(h.yaw, ref.yaw),
      '| cold y', m.hoverColdLowSoc.yaw, 'coll', m.hoverColdLowSoc.collectiveG, '| EoC pUp', m.endOfConversion?.pitchUp, '| trans p', s.transition.pitch.fraction, s.transition.pitch.point, '| FW p', s.airplane.pitch.fraction, '| SP', m.cruiseModes?.[0]?.re, m.cruiseModes?.[0]?.im, '| MO', m.motorOut?.verdict, m.motorOut?.minFraction, m.motorOut?.axis);
  }
  for (const r of L.filter((x) => x.group === 'P0' && x.scenario.startsWith('placement facts'))) { const m = r.metrics; console.log(r.design.split('@')[1].padEnd(17), 'nTilt', m.nTiltServos, 'nServo', m.nServos, 'range', JSON.stringify(m.tiltRangeDeg), 'sfr', JSON.stringify(m.strikeFreeRange), 'TW', m.TW?.toFixed(3), 'TWb', m.TWbalanced?.toFixed(3), 'SM', m.staticMarginPct?.toFixed(2), 'ext', JSON.stringify(m.tiltExt?.[0])); }
  const file = argValue(argv, '--out');
  if (file) fs.writeFileSync(file, JSON.stringify(out, null, 1));
}
