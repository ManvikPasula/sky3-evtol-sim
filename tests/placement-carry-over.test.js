// PLAN D5 item 1 (E10 swirl fix) and D6 item 1 (its fold-blend bound): the carry-over of swirl-off cache records to the fixed code's tag
// (scripts/placement-carry-over.js) and the record provenance of the aggregation (src/analysis/campaign.js). No flight is flown.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import * as C from '../src/analysis/campaign.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { rotorRoles, servoRoles } from '../src/sim/faults.js';
import { carryOver, carryDecision, keyUnder, parseArgs } from '../scripts/placement-carry-over.js';

const OLD = 'placement-1-aaaaaaaaaaaa-00000000', NEW = 'placement-1-bbbbbbbbbbbb-00000000';
const ALL = [...C.PLACEMENT_DESIGNS, ...C.PLACEMENT_SENSITIVITY_DESIGNS];
const models = Object.fromEntries(ALL.map((d) => [d, buildVehicle(getPreset(d))]));
const R = { roles: Object.fromEntries(ALL.map((d) => [d, rotorRoles(models[d])])), servoRoles: Object.fromEntries(ALL.map((d) => [d, servoRoles(models[d])])) };
const ctxOf = (tag) => C.makePlacementContext({ ...R, versionTag: tag });
// the specs of the campaign under the old tag (stage 1: enough for every kind of record)
const SPECS = C.expandPlacement(ctxOf(OLD));
const S_SPECS = C.P_GROUPS.S.expand(ctxOf(OLD));
const record = (s, metrics = { pass: true, outcome: 'safe landing', x: s.key }) => ({ key: s.key, fields: JSON.parse(JSON.stringify(C.keyFields(s))), group: s.group, scenario: s.scenario, wallS: 1.5, metrics });

test('isSwirlOnSpec: every E10 swirl-on spec of the campaign, and only those', () => {
  const on = S_SPECS.filter((s) => s.tags.sens === 'swirl' && s.tags.swirl === 'on');
  assert.equal(on.filter((s) => s.method === 'flown').length, 32, '32 flown swirl-on cells (10 designs × 3 speeds + 2 G6 plans)');
  assert.equal(on.filter((s) => s.method === 'trim').length, 11, '11 swirl-on trims (10 designs + outer-wing-tilt)');
  for (const s of on) assert.ok(C.isSwirlOnSpec(s) && C.isSwirlOnSpec(C.keyFields(s)) && C.isSwirlOnSpec(record(s).fields), `${s.design} ${s.scenario}`);
  // the swirl-off baseline trim, the 0° clip, the pusher-wake loss, ref-asbuilt and every primary run are not swirl-on
  const off = S_SPECS.filter((s) => !(s.tags.sens === 'swirl' && s.tags.swirl === 'on'));
  assert.ok(off.some((s) => s.tags.sens === 'swirl' && s.tags.swirl === 'off'));
  assert.ok(off.some((s) => s.modelForm?.['rotors.tilt.tilt.min'] === 0) && off.some((s) => s.modelMod?.pusherWakeLoss > 0));
  for (const s of [...off, ...SPECS.filter((x) => x.group !== 'S')]) assert.ok(!C.isSwirlOnSpec(s) && !C.isSwirlOnSpec(record(s).fields), `${s.group} ${s.design} ${s.scenario}`);
  // conservative on other spellings; false / absent is off
  assert.ok(C.isSwirlOnSpec({ modelForm: { aero: { slipstreamSwirl: true } } }));
  assert.ok(C.isSwirlOnSpec({ variant: { params: { 'aero.slipstreamSwirl': 1 } } }));
  assert.ok(!C.isSwirlOnSpec({ modelForm: { 'aero.slipstreamSwirl': false } }) && !C.isSwirlOnSpec({}) && !C.isSwirlOnSpec(null));
});

test('carry-over: swirl-off records move to the new tag with provenance; a swirl-on record never does', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'carry-'));
  try {
    const pick = (f) => { const s = SPECS.find(f) ?? S_SPECS.find(f); assert.ok(s); return s; };
    const onFlown = pick((s) => C.isSwirlOnSpec(s) && s.method === 'flown');
    const onTrim = pick((s) => C.isSwirlOnSpec(s) && s.method === 'trim');
    const offTrim = pick((s) => s.tags.sens === 'swirl' && s.tags.swirl === 'off');
    const g8 = pick((s) => s.group === 'G8' && s.design === C.PLACEMENT_REF_DESIGN);
    const clip = pick((s) => s.modelForm?.['rotors.tilt.tilt.min'] === 0);
    const p0 = pick((s) => s.group === 'P0' && s.tags.part === 'margins');
    const kept = pick((s) => s.group === 'G12');
    const write = (rec, name = `${rec.key}.json`) => fs.writeFileSync(path.join(dir, name), JSON.stringify(rec));
    for (const s of [onFlown, onTrim, offTrim, g8, clip, p0, kept]) write(record(s));
    // a record of another tag, a run already flown under the new tag (kept), a temporary file, a broken file
    const other = C.makeRun({ group: 'G2', scenario: 'x', design: C.PLACEMENT_REF_DESIGN, method: 'trim', trim: { kind: 'design' } }, 'placement-1-cccccccccccc-00000000');
    write(record(other));
    const keptNew = { ...record(kept, { pass: false, outcome: 'flown under the new tag' }), key: keyUnder(NEW, record(kept).fields) };
    write(keptNew);
    fs.writeFileSync(path.join(dir, `${g8.key}.123.tmp.json`), '{}');
    fs.writeFileSync(path.join(dir, `${'f'.repeat(28)}.json`), '{ broken');

    const r = carryOver({ cacheDir: dir, fromTag: OLD, toTag: NEW });
    assert.equal(r.fromTagRecords, 7);
    assert.equal(r.swirlOn, 2);
    assert.equal(r.carried, 4, 'swirl-off trim, G8, clip-0, P0');
    assert.equal(r.presentUnderNewTag, 1, 'a record flown under the new tag is not overwritten');
    assert.equal(r.otherTag, 2, 'the other tag and the new-tag record itself');
    assert.equal(r.invalid, 1);
    assert.equal(r.ignoredFiles, 1);
    assert.deepEqual(r.swirlOnRecords.map((x) => x.key).sort(), [onFlown.key, onTrim.key].sort());
    // the swirl-on cells have no record under the new tag: the driver flies them again
    for (const s of [onFlown, onTrim]) assert.ok(!fs.existsSync(path.join(dir, `${C.runKey(s, NEW)}.json`)));
    // a carried record sits under the key the campaign computes with the new tag, identical apart from key and provenance
    for (const s of [offTrim, g8, clip, p0]) {
      const k = C.runKey(s, NEW);
      assert.equal(k, keyUnder(NEW, record(s).fields));
      const c = JSON.parse(fs.readFileSync(path.join(dir, `${k}.json`), 'utf8'));
      const { key, provenance, ...rest } = c;
      const { key: k0, ...rest0 } = record(s);
      assert.equal(key, k);
      assert.deepEqual(rest, rest0);
      assert.deepEqual(provenance, { carriedFromTag: OLD, carriedFromKey: s.key, carriedBy: 'PLAN D5 item 1, D6 item 1' });
      assert.ok(fs.existsSync(path.join(dir, `${s.key}.json`)), 'the old record stays');
    }
    assert.equal(JSON.parse(fs.readFileSync(path.join(dir, `${keptNew.key}.json`), 'utf8')).metrics.outcome, 'flown under the new tag');
    // idempotent; a dry run writes nothing
    const again = carryOver({ cacheDir: dir, fromTag: OLD, toTag: NEW });
    assert.equal(again.carried, 0);
    assert.equal(again.alreadyCarried, 4);
    const dryDir = fs.mkdtempSync(path.join(dir, 'dry-'));
    write(record(g8)); fs.copyFileSync(path.join(dir, `${g8.key}.json`), path.join(dryDir, `${g8.key}.json`));
    const dry = carryOver({ cacheDir: dryDir, fromTag: OLD, toTag: NEW, dryRun: true });
    assert.equal(dry.carried, 1);
    assert.deepEqual(fs.readdirSync(dryDir), [`${g8.key}.json`], 'a dry run writes nothing');
    assert.throws(() => carryOver({ cacheDir: dir, fromTag: OLD, toTag: OLD }), /nothing to carry/);
  } finally { fs.rmSync(dir, { recursive: true, force: true }); }
});

test('carryDecision never carries a swirl-on record, whatever else it holds', () => {
  for (const s of S_SPECS.filter((x) => C.isSwirlOnSpec(x))) {
    const d = carryDecision(record(s), OLD, NEW, `${s.key}.json`);
    assert.equal(d.action, 'swirl-on');
    assert.equal(d.record, undefined);
  }
  const s = SPECS.find((x) => x.group === 'G5' && x.method === 'flown');
  assert.equal(carryDecision(record(s), OLD, NEW, `${s.key}.json`).action, 'carry');
  assert.equal(carryDecision(record(s), OLD, NEW, 'wrong.json').action, 'other-tag');
  assert.equal(carryDecision({ ...record(s), metrics: null }, OLD, NEW).action, 'invalid');
  assert.deepEqual(parseArgs(['--from-tag', OLD, '--dry-run']), { fromTag: OLD, toTag: null, cache: '.campaign-cache/placement', dryRun: true, report: null });
  assert.throws(() => parseArgs(['--bogus']), /unknown argument/);
});

test('record provenance: resultLine keeps a carried record\'s provenance; the aggregation counts carried / re-flown / new', () => {
  const ctx = ctxOf(NEW);
  const specs = C.expandPlacement(ctx);
  const prov = { carriedFromTag: OLD, carriedFromKey: 'k', carriedBy: C.PLACEMENT_CARRY_RULE };
  const on = specs.filter((s) => C.isSwirlOnSpec(s));
  const off = specs.filter((s) => !C.isSwirlOnSpec(s));
  for (const s of off.slice(0, -2)) ctx.results.set(s.key, { metrics: { pass: true }, wallS: 1, cached: true, provenance: prov });
  ctx.results.set(off.at(-2).key, { metrics: { pass: true }, wallS: 1 });   // flown under the new tag (not carried)
  for (const s of on) ctx.results.set(s.key, { metrics: { pass: true }, wallS: 1 });
  const p = C.placementRecordProvenance(ctx, specs);
  assert.equal(p.carried.total, off.length - 2);
  assert.equal(p.swirlOnFlownUnderTag.total, on.length);
  assert.equal(p.swirlOnFlownUnderTag.flown, 32);
  assert.equal(p.otherFlownUnderTag.total, 1);
  assert.equal(p.missing.total, 1);
  assert.equal(p.swirlOnCarried, 0);
  assert.deepEqual(p.carriedFromTags, { [OLD]: off.length - 2 });
  assert.deepEqual(p.carriedBy, ['PLAN D5 item 1, D6 item 1']);
  const txt = C.recordProvenanceText(p);
  assert.match(txt, /carried over to placement-1-bbbbbbbbbbbb/);
  assert.match(txt, /No swirl-on run is carried/);
  // results.jsonl: carried lines keep the field, lines flown under the tag have none
  assert.deepEqual(C.resultLine(off[0], ctx.results.get(off[0].key)).provenance, prov);
  assert.ok(!('provenance' in C.resultLine(on[0], ctx.results.get(on[0].key))));
  // a swirl-on result with carried provenance is flagged
  ctx.results.set(on[0].key, { metrics: { pass: true }, provenance: prov });
  const bad = C.placementRecordProvenance(ctx, specs);
  assert.equal(bad.swirlOnCarried, 1);
  assert.match(C.recordProvenanceText(bad), /invalid/);
  // without any carried record every run counts as flown under the tag
  const fresh = ctxOf(NEW);
  for (const s of specs) fresh.results.set(s.key, { metrics: { pass: true } });
  assert.match(C.recordProvenanceText(C.placementRecordProvenance(fresh, specs)), /^Records: all /);
});
