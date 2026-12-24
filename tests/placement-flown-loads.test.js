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
import { placementOf, normalizeRecord, readResults, readCache, campaignHingeSamples, analyzeFlownLoads, renderFlownLoadsMd, stats, EXCLUDED_GROUPS } from '../scripts/placement-flown-loads.js';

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
