#!/usr/bin/env node
// scripts/placement-carry-over.js — carry the swirl-off records of the placement run cache over to the current code tag
// (docs/placement-study/PLAN.md Deviations D5 item 1: the E10 swirl fix; D6 item 1: its fold-blend bound).
//
//   node scripts/placement-carry-over.js --from-tag <old tag> [--to-tag <new tag>] [--cache .campaign-cache/placement]
//                                        [--dry-run] [--report FILE]
//
// The placement cache key is hash(<version tag> | <key fields>) and the version tag hashes the run code's import closure
// (scripts/placement-campaign.js placementVersionTag). The E10 swirl fix (src/physics/rotor.js swirlCoef, src/physics/model.js)
// changes that closure, so every key changes although every changed executable line runs only with aero.slipstreamSwirl on.
// PLAN D5 item 1 therefore carries the swirl-off records over instead of re-flying 5,849 runs. D6 item 1 (the fold-blend
// bound on the same swirl term) changed the tag a second time; the swirl-off records are then carried again, directly from
// the tag they were flown under (--from-tag is that original tag, not the intermediate one):
//
//   - a record is taken only when it belongs to --from-tag: its key must equal hash(<from tag> | stableStringify(fields))
//     and its file name must be that key (any other record is left alone and counted);
//   - a record whose key fields switch the swirl on (C.isSwirlOnSpec: modelForm 'aero.slipstreamSwirl' true, or any other
//     key ending in slipstreamSwirl that is not false) is NEVER carried: the campaign driver flies it again;
//   - every other record is written under hash(<to tag> | same fields) with its metrics, wall time, group and scenario
//     unchanged and an explicit provenance { carriedFromTag, carriedFromKey, carriedBy: 'PLAN D5 item 1, D6 item 1' }.
//     The old record stays where it is. An existing record under the new key is never overwritten (a carried copy of the same source is
//     counted as done, anything else as present).
//
// The driver (scripts/placement-campaign.js) reads the provenance with the record; results.jsonl lines keep it and
// summary.json / summary.md count carried, re-flown and newly flown records (src/analysis/campaign.js recordProvenance).
// The paired uncertainty run (docs/placement-study/campaign/uncertainty.json) is not a cache record and carries no code tag:
// the aggregator reads it as it is, so it needs no carry-over (it is swirl off: PLAN §4.5).
// --dry-run counts without writing. --report FILE writes the counts and the list of excluded swirl-on records as JSON.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as C from '../src/analysis/campaign.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const SELF = fileURLToPath(import.meta.url);
const KEY_FILE = /^[0-9a-f]{28}\.json$/;

export function parseArgs(argv) {
  const o = { fromTag: null, toTag: null, cache: '.campaign-cache/placement', dryRun: false, report: null };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], next = () => { const v = argv[++i]; if (v == null) throw new Error(`${a} needs a value`); return v; };
    if (a === '--from-tag') o.fromTag = next();
    else if (a === '--to-tag') o.toTag = next();
    else if (a === '--cache') o.cache = next();
    else if (a === '--dry-run') o.dryRun = true;
    else if (a === '--report') o.report = next();
    else if (a === '--help' || a === '-h') o.help = true;
    else throw new Error(`unknown argument ${a}`);
  }
  return o;
}

/** Cache key of a record's key fields under a version tag (= C.runKey of the spec the fields came from). */
export const keyUnder = (tag, fields) => C.hashString(`${tag}|${C.stableStringify(fields)}`);

/**
 * Decision for one cache record (parsed JSON; fileName its file name or null): { action, newKey?, record? }.
 * action: 'invalid' (no key / fields / metrics), 'other-tag' (not a record of fromTag), 'swirl-on' (never carried),
 * 'carry' (record = the new-tag record to write).
 */
export function carryDecision(rec, fromTag, toTag, fileName = null) {
  if (!rec || typeof rec !== 'object' || !rec.key || !rec.fields || !rec.metrics) return { action: 'invalid' };
  if (keyUnder(fromTag, rec.fields) !== rec.key || (fileName != null && fileName !== `${rec.key}.json`)) return { action: 'other-tag' };
  if (C.isSwirlOnSpec(rec.fields)) return { action: 'swirl-on' };
  const newKey = keyUnder(toTag, rec.fields);
  return {
    action: 'carry', newKey,
    record: { key: newKey, fields: rec.fields, group: rec.group, scenario: rec.scenario, wallS: rec.wallS, metrics: rec.metrics, provenance: { carriedFromTag: fromTag, carriedFromKey: rec.key, carriedBy: C.PLACEMENT_CARRY_RULE } },
  };
}

/**
 * Carry the swirl-off records of fromTag in cacheDir over to toTag. Returns the counts and the excluded swirl-on records.
 * Writes nothing with dryRun. Atomic writes (temporary file + rename), as scripts/campaign.js writeCache.
 */
export function carryOver({ cacheDir, fromTag, toTag, dryRun = false }) {
  if (!fromTag || !toTag) throw new Error('carryOver needs fromTag and toTag');
  if (fromTag === toTag) throw new Error(`fromTag = toTag (${fromTag}): nothing to carry`);
  const out = { fromTag, toTag, cacheDir, dryRun, rule: C.PLACEMENT_CARRY_RULE, files: 0, ignoredFiles: 0, invalid: 0, otherTag: 0, fromTagRecords: 0, carried: 0, alreadyCarried: 0, presentUnderNewTag: 0, swirlOn: 0, byMethod: {}, swirlOnRecords: [] };
  for (const f of fs.readdirSync(cacheDir).sort()) {
    if (!KEY_FILE.test(f)) { out.ignoredFiles++; continue; }
    out.files++;
    let rec = null;
    try { rec = JSON.parse(fs.readFileSync(path.join(cacheDir, f), 'utf8')); } catch { rec = null; }
    const d = carryDecision(rec, fromTag, toTag, f);
    if (d.action === 'invalid') { out.invalid++; continue; }
    if (d.action === 'other-tag') { out.otherTag++; continue; }
    out.fromTagRecords++;
    const method = rec.fields.method ?? '?';
    const bm = (out.byMethod[method] ??= { fromTag: 0, carried: 0, swirlOn: 0 });
    bm.fromTag++;
    if (d.action === 'swirl-on') {
      out.swirlOn++; bm.swirlOn++;
      out.swirlOnRecords.push({ key: rec.key, newKey: keyUnder(toTag, rec.fields), group: rec.group ?? null, scenario: rec.scenario ?? null, design: rec.fields.design, method });
      continue;
    }
    const dest = path.join(cacheDir, `${d.newKey}.json`);
    if (fs.existsSync(dest)) {
      let cur = null;
      try { cur = JSON.parse(fs.readFileSync(dest, 'utf8')); } catch { cur = null; }
      if (cur && cur.metrics) {
        if (cur.provenance?.carriedFromKey === rec.key && cur.provenance?.carriedFromTag === fromTag) out.alreadyCarried++;
        else out.presentUnderNewTag++;
        continue;
      }
    }
    if (!dryRun) {
      const tmp = path.join(cacheDir, `${d.newKey}.json.${process.pid}.tmp`);
      fs.writeFileSync(tmp, JSON.stringify(d.record));
      fs.renameSync(tmp, dest);
    }
    out.carried++; bm.carried++;
  }
  return out;
}

export async function main(argv = process.argv.slice(2)) {
  const o = parseArgs(argv);
  if (o.help) {   // the header comment (every // line after the shebang)
    const L = fs.readFileSync(SELF, 'utf8').split('\n').slice(1), end = L.findIndex((l) => !l.startsWith('//'));
    console.log(L.slice(0, end < 0 ? L.length : end).map((l) => l.replace(/^\/\/ ?/, '')).join('\n'));
    return 0;
  }
  if (!o.fromTag) throw new Error('--from-tag is required (the cache tag the records were flown under)');
  if (!o.toTag) { const { placementVersionTag } = await import('./placement-campaign.js'); o.toTag = placementVersionTag(); }
  const cacheDir = path.resolve(ROOT, o.cache);
  const r = carryOver({ cacheDir, fromTag: o.fromTag, toTag: o.toTag, dryRun: o.dryRun });
  const bm = Object.entries(r.byMethod).map(([m, x]) => `${m}: ${x.fromTag} of the old tag, ${x.carried} carried, ${x.swirlOn} swirl-on excluded`).join('; ');
  console.log(`carry-over ${r.fromTag} → ${r.toTag} (${r.rule})${r.dryRun ? ' — DRY RUN, nothing written' : ''}`);
  console.log(`  cache ${path.relative(ROOT, cacheDir) || cacheDir}: ${r.files} record files (${r.ignoredFiles} other files ignored), ${r.invalid} invalid, ${r.otherTag} of other tags`);
  console.log(`  ${r.fromTagRecords} records of the old tag: ${r.carried} carried, ${r.alreadyCarried} already carried, ${r.presentUnderNewTag} already present under the new tag (kept), ${r.swirlOn} swirl-on excluded (to fly again)`);
  console.log(`  by method — ${bm}`);
  if (o.report) {
    const f = path.resolve(ROOT, o.report);
    fs.mkdirSync(path.dirname(f), { recursive: true });
    fs.writeFileSync(f, JSON.stringify({ ...r, cacheDir: path.relative(ROOT, cacheDir) || r.cacheDir }, null, 1) + '\n');
    console.log(`  wrote ${path.relative(ROOT, f)}`);
  }
  return 0;
}

if (process.argv[1] && path.resolve(process.argv[1]) === SELF) {
  main().then((code) => { process.exitCode = code; }).catch((e) => { console.error(e && e.message ? `error: ${e.message}` : e); process.exit(2); });
}
