// Flown loads vs the E11 limit cases (scripts/placement-flown-loads.js): record normalisation from the campaign results
// line and the run-cache record, JSONL / JSON reading, the 99.9th-percentile hinge basis without the sensitivity group,
// the load-factor / touchdown / gust / tilt-angle comparisons and the "rotor speeds not logged" statement. Synthetic
// fixtures only (no flown data).
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { quantile, landingFactor, FACTORS } from '../src/analysis/structures.js';
import { placementOf, normalizeRecord, readResults, readCache, campaignHingeSamples, campaignHingeBases, analyzeFlownLoads, renderFlownLoadsMd, stats, lcCapacity, sinkForFactor, EXCLUDED_GROUPS, SERVO_ETA } from '../scripts/placement-flown-loads.js';

const metrics = (o = {}) => ({
  crashed: false, finished: true, maxLoadG: 1.5, maxLoadGStep: 1.6, tdWorstVz: 0.6, tdWorstSpeed: 0.7, frontDur: 8, backDur: 6,
  attitude: { maxRollDeg: 10, maxPitchDeg: 8 }, gustTrueMaxM: null,
  servoLoads: [{ name: 'tilt-tilt-R', stallNm: 3.087, peakHingeNm: 0.8, peakStaticNm: 0.7, timeSaturatedS: 0, timeOverloadS: 0 }],
  limitExposure: { propStrike: { servos: [{ name: 'tilt-tilt-R', minDeg: -15, maxDeg: 90, timeBeyondStrikeS: 0, timeBeyondContactS: 0 }] } },
  phases: [{ name: 'hover', duration: 4 }],
  ...o,
});
const resultsLine = (design, group, m, extra = {}) => ({ group, scenario: `${group} case`, design, key: `${design}-${group}-${Math.random()}`, method: 'flown', mission: { type: 'transition-test', opts: { cruiseSpeed: 17 } }, metrics: m, ...extra });
const cacheRec = (design, group, m) => ({ key: `k-${design}-${group}`, fields: { design, method: 'flown', mission: { type: 'transition-test', opts: { cruiseSpeed: 22 } }, env: {}, seed: 0, faults: null }, group, scenario: `${group} case`, wallS: 1, metrics: m });
const S = {
  version: 'e11-x',
  designs: {
    ref: {
      inputs: { rpmBands: { rotors: [] } },
      result: { conditions: { n1: 2.1, n2: 4.6, nGustC: 3.0, nL: landingFactor(), VD: 45, vMaxLevel: 36 }, hinge: [{ servoName: 'tilt-tilt-R', analyticServoNm: 1.5, analyticServoPlanNm: 2.2, simPeakNm: 0.7, simRuns: 1 }], modes: [{ member: 'boom-R (front)', kind: 'bending', f: 22, resonance: null }] },
    },
  },
  openRisks: { tiltStrike: { ref: { contactBackDeg: -18.75 } } },
};

test('record normalisation: results line and cache record give the same fields; placement ids', () => {
  assert.equal(placementOf('tilt-2p2@wide-booms'), 'wide-booms');
  assert.equal(placementOf('tilt-2p2'), 'ref');
  const a = normalizeRecord(resultsLine('tilt-2p2@ref', 'G1', metrics()));
  const b = normalizeRecord(cacheRec('tilt-2p2@ref', 'G1', metrics()));
  for (const k of ['id', 'design', 'group', 'method']) assert.equal(a[k], b[k], k);
  assert.equal(a.source, 'results'); assert.equal(b.source, 'cache');
  assert.equal(b.mission.opts.cruiseSpeed, 22);
  assert.equal(normalizeRecord({ nothing: 1 }), null);
});

test('reading: JSONL, JSON array and a cache directory', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'flown-loads-'));
  try {
    const rows = [resultsLine('tilt-2p2@ref', 'G1', metrics()), resultsLine('tilt-2p2@ref', 'G8', metrics())];
    fs.writeFileSync(path.join(dir, 'r.jsonl'), rows.map((r) => JSON.stringify(r)).join('\n') + '\n');
    fs.writeFileSync(path.join(dir, 'r.json'), JSON.stringify(rows));
    assert.equal(readResults(path.join(dir, 'r.jsonl')).length, 2);
    assert.equal(readResults(path.join(dir, 'r.json')).length, 2);
    const cdir = path.join(dir, 'cache'); fs.mkdirSync(cdir);
    fs.writeFileSync(path.join(cdir, 'a.json'), JSON.stringify(cacheRec('tilt-2p2@ref', 'G1', metrics())));
    fs.writeFileSync(path.join(cdir, 'b.json'), '{"truncated');
    const c = readCache(cdir);
    assert.equal(c.length, 1); assert.equal(c.skipped, 1);
  } finally { fs.rmSync(dir, { recursive: true, force: true }); }
});

test('hinge basis: 99.9th percentile of the per-run peaks, sensitivity group excluded, trim runs ignored', () => {
  assert.deepEqual([...EXCLUDED_GROUPS], ['S']);
  const peaks = Array.from({ length: 50 }, (_, i) => 0.5 + 0.01 * i);
  const recs = [
    ...peaks.map((p) => normalizeRecord(resultsLine('tilt-2p2@ref', 'G8', metrics({ servoLoads: [{ name: 'tilt-tilt-R', stallNm: 3.087, peakHingeNm: -p, peakStaticNm: p, timeSaturatedS: 0, timeOverloadS: 0 }] })))),
    // a model-form sensitivity run with a non-physical spike: excluded from the basis, counted in the data-quality table
    normalizeRecord(resultsLine('tilt-2p2@ref', 'S', metrics({ servoLoads: [{ name: 'tilt-tilt-R', stallNm: 3.087, peakHingeNm: 300, peakStaticNm: 300 }] }), { scenario: 'swirl on: G5 17 m/s' })),
    normalizeRecord({ group: 'P0', design: 'tilt-2p2@ref', method: 'trim', metrics: { servoLoads: [{ name: 'tilt-tilt-R', peakHingeNm: 99 }] } }),
  ];
  const cs = campaignHingeSamples(recs, ['ref']);
  assert.equal(cs.runs, 50); assert.equal(cs.excludedRuns, 1);
  assert.equal(cs.samples.ref.length, 50);
  const R = analyzeFlownLoads(recs, S, { source: 'fixture', partial: true });
  const h = R.designs.ref.hinge[0];
  assert.equal(h.all.n, 50);
  const q = quantile(peaks, 0.999);
  assert.ok(Math.abs(h.all.q999 - q) < 1e-12 && h.all.max === Math.max(...peaks));
  assert.ok(Math.abs(h.mosQ999 - (3.087 / (FACTORS.fos * q) - 1)) < 1e-12);
  assert.ok(Math.abs(h.q999OverAnalytic - q / 1.5) < 1e-12);
  assert.equal(h.e11.preCampaignRuns, 1);
  assert.equal(R.coverage.excludedRuns, 1);
  assert.equal(R.excluded.ref.servoPeaksAboveStall, 1);
  assert.equal(R.excluded.ref.byScenario['swirl on'], 1);
  // PLAN §5.1 literal basis ("all flown runs") is reported alongside: the excluded run is kept there
  assert.equal(h.inclExcluded.n, 51);
  assert.equal(h.inclExcluded.max, 300);
  assert.ok(Math.abs(h.mosQ999InclExcluded - (3.087 / (FACTORS.fos * h.inclExcluded.q999) - 1)) < 1e-12);
});

test('load factor, touchdown, gusts, tilt angles, cruise speeds; rotor speeds reported as not logged', () => {
  const recs = [
    normalizeRecord(resultsLine('tilt-2p2@ref', 'G1', metrics({ maxLoadG: 2.0, tdWorstVz: 1.0 }))),
    normalizeRecord(resultsLine('tilt-2p2@ref', 'G9', metrics({ maxLoadG: 1.2, gustTrueMaxM: 1.4 }))),
    normalizeRecord(resultsLine('tilt-2p2@ref', 'G10', metrics({ maxLoadG: 2.8, tdWorstVz: 1.8 }))),
    normalizeRecord(resultsLine('tilt-2p2@ref', 'G5', metrics({}), { mission: { type: 'transition-test', opts: { cruiseSpeed: 25 } } })),
    // a crashed run: in the "all" statistics, not in the no-crash load factor or the touchdown sink rates
    normalizeRecord(resultsLine('tilt-2p2@ref', 'G12', metrics({ crashed: true, finished: false, maxLoadG: 6.0, tdWorstVz: 6.0, limitExposure: { propStrike: { servos: [{ name: 'tilt-tilt-R', minDeg: -19, maxDeg: 90, timeBeyondContactS: 0.2 }] } } }))),
  ];
  const R = analyzeFlownLoads(recs, S, { source: 'fixture', partial: true });
  const d = R.designs.ref;
  assert.equal(d.runs, 5); assert.equal(d.crashed, 1);
  assert.equal(d.loadFactor.noCrash.max, 2.8);
  assert.equal(d.loadFactor.all.max, 6.0);
  assert.equal(d.loadFactor.runsAbove25, 1);
  assert.equal(d.loadFactor.runsAboveN2, 0);
  assert.ok(Math.abs(d.loadFactor.maxOverN2 - 2.8 / 4.6) < 1e-12);
  assert.equal(d.touchdown.sinkRate.max, 1.8);
  assert.ok(Math.abs(d.touchdown.nAtMax - landingFactor(1.8)) < 1e-12);
  assert.equal(d.touchdown.runsAboveVDesign, 1);
  assert.equal(d.gusts.G9.runs, 1); assert.equal(d.gusts.G9.holdErrorMaxM, 1.4);
  assert.ok(Math.abs(d.gusts.G10.overNGustC - 2.8 / 3.0) < 1e-12);
  assert.equal(d.gusts.G8.runs, 0);
  const t = d.tilt['tilt-tilt-R'];
  assert.equal(t.minDeg, -19); assert.equal(t.runsBeyondContact, 1);
  assert.ok(Math.abs(t.marginToContactDeg - (-19 + 18.75)) < 1e-12);
  assert.equal(d.cruise.maxCruiseSpeedFlown, 25);
  assert.equal(d.rotorSpeeds.loggedPerPhase, false);
  assert.match(d.rotorSpeeds.note, /not logged/);
  const md = renderFlownLoadsMd(R);
  assert.match(md, /PARTIAL DATA: tooling test only/);
  assert.match(md, /PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION/);
  assert.match(md, /Rotor speeds per phase:\*\* not logged/);
  assert.equal(stats([]).n, 0);
});

test('D4 item 11 bases: deciding = all flown runs (group S kept), information = without S; both torques and the verdict', () => {
  const sl = (v) => [{ name: 'tilt-tilt-R', stallNm: 3.087, peakHingeNm: v, peakStaticNm: Math.abs(v), timeSaturatedS: 0, timeOverloadS: 0 }];
  // 50 runs between the hinge-referred and the rated torque ÷ 1.5 (3.087 / 1.5 = 2.058 … 3.43 / 1.5 = 2.287)
  const peaks = Array.from({ length: 50 }, (_, i) => 2.0 + 0.004 * i);
  const recs = [
    ...peaks.map((p, i) => normalizeRecord(resultsLine('tilt-2p2@ref', 'G8', metrics({ servoLoads: sl(-p) }), { status: i === 49 ? 'mission-fail' : 'pass', envLabel: 'wind 8 m/s', faults: [] }))),
    normalizeRecord(resultsLine('tilt-2p2@ref', 'S', metrics({ servoLoads: sl(300), maxLoadGStep: 400 }), { scenario: 'swirl on: G5 15 m/s', status: 'invalid-model-domain', envLabel: 'calm', variant: { swirl: true }, faults: [] })),
    normalizeRecord(resultsLine('tilt-2p2@ref', 'S', metrics({ servoLoads: sl(200) }), { scenario: 'swirl on: G6 reference plan', status: 'invalid-model-domain', envLabel: 'calm' })),
  ];
  // normalisation keeps status, environment label and variant (the driver table reads them)
  assert.equal(recs[50].status, 'invalid-model-domain'); assert.equal(recs[50].envLabel, 'calm'); assert.deepEqual(recs[50].variant, { swirl: true });
  const cb = normalizeRecord({ key: 'k', fields: { design: 'tilt-2p2@ref', method: 'flown', envLabel: 'calm', variant: { a: 1 } }, group: 'G1', metrics: { status: 'pass' } });
  assert.equal(cb.status, 'pass'); assert.equal(cb.envLabel, 'calm'); assert.deepEqual(cb.variant, { a: 1 });
  // the two bases for structures.js --campaign
  const B = campaignHingeBases(recs, ['ref']);
  assert.equal(B.deciding.runs, 52); assert.equal(B.deciding.excludedRuns, 0); assert.equal(B.deciding.samples.ref.length, 52);
  assert.equal(B.info.runs, 50); assert.equal(B.info.excludedRuns, 2); assert.equal(B.info.samples.ref.length, 50);
  const R = analyzeFlownLoads(recs, S, { source: 'fixture', partial: true });
  const h = R.designs.ref.hinge[0];
  // no structures.json decision servos in the fixture: rated = hinge-referred ÷ the sim model's linkage efficiency
  assert.equal(SERVO_ETA, 0.9);
  assert.ok(Math.abs(h.ratedNm - 3.087 / SERVO_ETA) < 1e-12);
  const qi = quantile(peaks, 0.999), qd = quantile([...peaks, 300, 200], 0.999);
  assert.equal(h.info.runs, 50); assert.equal(h.deciding.runs, 52);
  assert.ok(Math.abs(h.info.q999Nm - qi) < 1e-12 && Math.abs(h.deciding.q999Nm - qd) < 1e-12);
  assert.ok(qd > 200 && qd < 300, 'the deciding 99.9th interpolates between the two largest runs');
  const mos = (T, M) => T / (FACTORS.fos * M) - 1;
  assert.ok(Math.abs(h.info.mosHingeReferred - mos(3.087, qi)) < 1e-12 && Math.abs(h.info.mosRated - mos(3.087 / 0.9, qi)) < 1e-12);
  assert.ok(Math.abs(h.deciding.mosHingeReferred - mos(3.087, qd)) < 1e-12 && Math.abs(h.deciding.mosRated - mos(3.087 / 0.9, qd)) < 1e-12);
  assert.deepEqual(h.info.needsBiggerServo, { hingeReferred: true, rated: false });
  assert.deepEqual(h.deciding.needsBiggerServo, { hingeReferred: true, rated: true });
  // the rating that brings each MoS to 0
  assert.ok(Math.abs(mos(h.info.ratedNeededForHingeReferredNm * 0.9, qi)) < 1e-12);
  assert.ok(Math.abs(mos(h.info.ratedNeededForRatedNm, qi)) < 1e-12);
  // the runs that set each basis, with group, status and environment
  assert.deepEqual(h.deciding.drivers.slice(0, 2).map((q) => [q.peakNm, q.group, q.status, q.envLabel]), [[300, 'S', 'invalid-model-domain', 'calm'], [200, 'S', 'invalid-model-domain', 'calm']]);
  assert.equal(h.deciding.drivers[0].maxLoadGStep, 400); assert.equal(h.deciding.drivers[0].faulted, false);
  assert.deepEqual([h.info.drivers[0].group, h.info.drivers[0].status, h.info.drivers[0].envLabel], ['G8', 'mission-fail', 'wind 8 m/s']);
  const v = R.designs.ref.servoVerdict;
  assert.deepEqual(v.deciding.needsBiggerServo, { hingeReferred: true, rated: true });
  assert.deepEqual(v.info.needsBiggerServo, { hingeReferred: true, rated: false });
  // with structures.json decision servos the rated torque and the shared flag come from there
  const S2 = { ...S, decision: { ref: { servos: [{ servo: 'tilt-tilt-R', ratedNm: 6.86, shared: true }] } } };
  const h2 = analyzeFlownLoads(recs, S2, { source: 'fixture', partial: true }).designs.ref.hinge[0];
  assert.equal(h2.ratedNm, 6.86); assert.equal(h2.shared, true);
  assert.ok(Math.abs(h2.info.mosRated - mos(6.86, qi)) < 1e-12 && h2.info.needsBiggerServo.rated === false);
  const md = renderFlownLoadsMd(R);
  assert.match(md, /Deciding basis: all flown runs/);
  assert.match(md, /Information basis \(post-hoc\): without group S/);
});

test('as-built LC capacity scales with n (weakest member, wing root by LC) and the sink rate for a landing factor', () => {
  const Sd = { result: {
    pieces: [{ id: 'boom-R (front)', lcBuilt: [{ lc: 'LC2', mos: 0.40 }, { lc: 'LC3', mos: 0.10 }, { lc: 'LC5b', mos: -0.16 }] }, { id: 'stub', lcBuilt: [{ lc: 'LC3b', mos: 0.05 }] }],
    wing: { stations: [{ M: 100, mosBuilt: 0.20 }], rootByLC: { LC2: 100, LC3: 50, LC3b: 62.5 } },
  } };
  const c2 = lcCapacity(Sd, ['LC2'], 4.6);
  // the wing root at LC2 carries the station-0 moment: MoS 0.20 < the boom's 0.40
  assert.equal(c2.member, 'wing root (spar-cap bending)'); assert.ok(Math.abs(c2.mos - 0.20) < 1e-12);
  assert.ok(Math.abs(c2.nLimitCapacity - 4.6 * 1.2) < 1e-12 && Math.abs(c2.nUltCapacity - FACTORS.fos * 4.6 * 1.2) < 1e-12);
  const c3 = lcCapacity(Sd, ['LC3', 'LC3b'], 4.96);
  // wing root at LC3: (1.2 × 100 / 50) − 1 = 1.4; at LC3b: 1.2 × 100 / 62.5 − 1 = 0.92; the stub (0.05) governs
  assert.equal(c3.member, 'stub'); assert.equal(c3.lc, 'LC3b'); assert.ok(Math.abs(c3.mos - 0.05) < 1e-12);
  assert.equal(lcCapacity(null, ['LC2'], 4.6), null); assert.equal(lcCapacity(Sd, ['LC2'], 0), null);
  for (const v of [0.5, 1.5, 3.0]) assert.ok(Math.abs(sinkForFactor(landingFactor(v)) - v) < 1e-9, `sink ${v}`);
  assert.equal(sinkForFactor(1), 0);
});
