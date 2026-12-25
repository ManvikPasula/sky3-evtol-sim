// Placement-study figure tooling (scripts/placement-figures.js): geometry views from the built geometry, the uncertainty
// chart, the data figures on SYNTHETIC result lines (no campaign data), the verdicts schema and the partial-data guard.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { mkdtempSync, writeFileSync, existsSync, readdirSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import {
  viewModel, viewBounds, commonFrame, viewport, renderView, figView, figViewsGrid, figStrike, circle3, discBasis,
  buildGeometryFigures, figUncertainty, UC_PRIMARY, partialInfo, envelopeOf, counts, pairedDelta, buildDataFigures,
  figG9, figG14, figG12, figScorecard, normalizeVerdicts, verdictsFromSummary, VERDICTS_SCHEMA, VERDICT_ORDER,
  PRIMARY_DESIGNS, REF, GEOMETRY_SCALE, main, parseArgs, g8Lines, wrapText,
} from '../scripts/placement-figures.js';
import { wilson, calmEnv, windEnv } from '../src/analysis/campaign.js';

/** Well-formed SVG: balanced tags, one root, no NaN / undefined / Infinity leaking into attributes or text. */
function checkSvg(svg, label = '') {
  assert.ok(svg.startsWith('<svg xmlns="http://www.w3.org/2000/svg"'), `${label}: root`);
  assert.ok(svg.trimEnd().endsWith('</svg>'), `${label}: end`);
  assert.doesNotMatch(svg, /NaN|undefined|Infinity/, `${label}: bad number`);
  const stack = [];
  for (const m of svg.matchAll(/<(\/?)([a-zA-Z][\w:-]*)\b[^>]*?(\/?)>/g)) {
    const [, close, name, self] = m;
    if (self) continue;
    if (close) assert.equal(stack.pop(), name, `${label}: unbalanced </${name}>`);
    else stack.push(name);
  }
  assert.equal(stack.length, 0, `${label}: unclosed ${stack.join(',')}`);
  const vb = /viewBox="0 0 ([\d.]+) ([\d.]+)"/.exec(svg);
  assert.ok(vb && Number(vb[1]) > 100 && Number(vb[2]) > 100, `${label}: viewBox`);
  return { w: Number(vb[1]), h: Number(vb[2]) };
}

// ---------------------------------------------------------------- geometry
test('disc basis is right-handed and circle3 lies on the disc', () => {
  for (const axis of [[0, 0, -1], [1, 0, 0], [0, 0.259, -0.966]]) {
    const { a, e1, e2 } = discBasis(axis);
    const c = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
    for (let k = 0; k < 3; k++) assert.ok(Math.abs(c[k] - a[k]) < 1e-12);
    for (const p of circle3([1, 2, 3], axis, 0.25, 24)) {
      const d = [p[0] - 1, p[1] - 2, p[2] - 3];
      assert.ok(Math.abs(Math.hypot(...d) - 0.25) < 1e-12);
      assert.ok(Math.abs(d[0] * a[0] + d[1] * a[1] + d[2] * a[2]) < 1e-12);
    }
  }
});

test('view model: datum frame, built rotors and servos, to-scale discs, common frame', () => {
  const ref = viewModel('ref'), wt = viewModel('wingtip-tilt');
  assert.equal(ref.id, REF);
  // datum = body + cgDatum: the CG sits at cgDatum, the wing root leading edge at x = c/4 ahead of the origin
  const m = ref.model;
  assert.deepEqual(ref.cg, m.cgDatum);
  const root = ref.shapes.find((s) => s.kind === 'panel' && s.group === 'wing');
  assert.ok(Math.abs(root.pts[0][0] - 0.25 * root.src.rootChord) < 1e-9, 'root LE at c/4 forward of the datum');
  // rotors: 2 tilt (servo −15…100°), 2 lift, radii from the model
  assert.equal(ref.rotors.filter((r) => r.role === 'tilt').length, 2);
  for (const r of ref.rotors) assert.equal(r.R, m.rotors[r.index].R);
  const tilt = ref.rotors.find((r) => r.role === 'tilt');
  assert.ok(Math.abs(tilt.servo.minDeg + 15) < 1e-9 && Math.abs(tilt.servo.maxDeg - 100) < 1e-9);
  // δ = 90° turns the hover axis (up) forward about the hinge
  const cr = tilt.pose(Math.PI / 2);
  assert.ok(cr.axis[0] > 0.999);
  // frame contains every design's bounds; the plan of a hover disc spans 2 R · S pixels
  const f = commonFrame([ref, wt]);
  for (const vm of [ref, wt]) { const b = viewBounds(vm); assert.ok(b.xMin >= f.xMin && b.xMax <= f.xMax && b.yMin >= f.yMin && b.yMax <= f.yMax && b.zMin >= f.zMin && b.zMax <= f.zMax); }
  assert.ok(Math.abs(f.yMin + f.yMax) < 1e-9, 'symmetric span');
  const vp = viewport('plan', f, GEOMETRY_SCALE, 10, 20);
  assert.equal(vp.X([f.xMax, 0, 0]), 10);
  assert.equal(vp.Y([0, f.yMax, 0]), 20);
  const xs = circle3(tilt.hub, tilt.axis, tilt.R, 360).map(vp.P);
  const w = Math.max(...xs.map((p) => p[0])) - Math.min(...xs.map((p) => p[0]));
  assert.ok(Math.abs(w - 2 * tilt.R * GEOMETRY_SCALE) < 0.01, `disc ${w} px`);
  // plan from above, nose left, right wing up: the right tilt rotor is above (smaller y) and the nose left of the tail
  const right = ref.rotors.find((r) => r.name === 'tilt-R'), lift = ref.rotors.find((r) => r.name === 'lift-R');
  assert.ok(vp.Y(right.hub) < vp.Y([0, 0, 0]) && vp.X(right.hub) < vp.X(lift.hub));
  const sv = renderView(ref, vp);
  assert.match(sv, /tilt-R 16×10/);
});

test('geometry figures: one size for every view, wingtip pods and cross-shaft drawn, saddles by the mesh rule', () => {
  const { figures, frame, vms } = buildGeometryFigures({ designs: [REF, 'tilt-2p2@wingtip-tilt', 'tilt-2p2@collective-shaft', 'tilt-2p2@low-boom', 'tilt-2p2@ref-asbuilt'], strike: false });
  const sizes = Object.entries(figures).filter(([n]) => n.startsWith('view-')).map(([n, s]) => JSON.stringify(checkSvg(s, n)));
  assert.equal(new Set(sizes).size, 1, 'same frame → same view size');
  assert.ok(figures['views-all'] && figures['views-sensitivities']);
  checkSvg(figures['views-all'], 'views-all');
  assert.match(figures['view-collective-shaft'], /1 tilt servo \(collective\)/);
  assert.match(figures['view-wingtip-tilt'], /hub x \+0\.\d+ y ±1\.250/);
  const lb = vms.find((v) => v.short === 'low-boom');
  assert.ok(lb.shapes.filter((s) => s.kind === 'saddle').length === 2 && lb.shapes.filter((s) => s.kind === 'post').length === 2, 'low-boom: 2 saddles, 2 posts');
  assert.equal(vms.find((v) => v.short === 'ref').shapes.filter((s) => s.kind === 'saddle' || s.kind === 'post').length, 0);
  // ref-asbuilt: the strike angle inside the −20° travel is drawn in its view
  assert.match(figures['view-ref-asbuilt'], /strike −16° \(E4 sweep\)|strike −16°, contact/);
  assert.ok(frame.xMax > 0.9 && frame.yMax >= 1.45);
});

test('ref-asbuilt strike figure: strike −16°, contact −18.75°, limit −20° (PLAN pre-registration facts)', () => {
  const vm = viewModel('ref-asbuilt');
  const f = figStrike(vm, { degs: [0, -10, -15, -16, -18.5, -19, -20] });
  checkSvg(f.svg, 'strike');
  assert.equal(f.strike, -16);
  assert.equal(f.contact, -18.75);
  assert.equal(f.limit, -20);
  const at = (d) => f.curve.find((c) => c.deg === d).clearance;
  assert.ok(at(0) > at(-10) && at(-10) > at(-15) && at(-15) > 0.01 && at(-16) < 0.01 && at(-19) <= 0, 'clearance falls with back-tilt');
  assert.match(f.svg, /strike −16°, contact −18\.75°/);
});

// ---------------------------------------------------------------- uncertainty
test('uncertainty chart: values from the paired study, intervals and level', () => {
  const study = { meta: { draws: 8, seed: 1, level: 0.9 }, summary: { placement: { ref: REF, level: 0.9, e1Dim: 3, pairs: [
    { a: 'tilt-2p2@wide-booms', b: REF, metrics: Object.fromEntries(UC_PRIMARY.map(([id]) => [id, { nominalPct: 1.25, medianPct: 1.3, intervalPct: [0.5, 2.25], interval95Pct: [0.25, 2.5] }])) },
    { a: 'tilt-2p2@short-pods', b: REF, metrics: { missionEnergyWh: { nominalPct: -0.4, medianPct: -0.3, intervalPct: [-1.5, 0.75], interval95Pct: [-2, 1] } } },
  ] } } };
  const svg = figUncertainty(study);
  checkSvg(svg, 'uncertainty');
  assert.match(svg, /\+1\.25 \[\+0\.50, \+2\.25\]/);
  assert.match(svg, /−0\.40 \[−1\.50, \+0\.75\]/);
  assert.match(svg, /no value/);
  assert.match(svg, /8 paired draws/);
  assert.equal(figUncertainty({}), null);
});

// ---------------------------------------------------------------- synthetic result lines (no campaign data)
const okM = (o = {}) => ({ status: 'pass', missionPass: true, pass: true, reasons: [], outcome: 'safe landing', crashed: false, finished: true, faults: [], ...o });
const failM = (o = {}) => ({ status: 'mission-fail', missionPass: false, pass: false, reasons: [{ category: 'mission', name: 'finished' }], outcome: 'loss of aircraft', crashed: true, finished: false, faults: [], ...o });
function synthLines() {
  const L = [];
  const add = (l) => L.push({ method: 'flown', seed: 0, variant: {}, modelForm: null, ...l });
  for (const d of PRIMARY_DESIGNS) {
    // G8: design i fails at dir 90 from wind index (3 + i % 4) on → envelope = the wind before
    const winds = [0, 3, 5, 6.5, 8, 10, 12], i = PRIMARY_DESIGNS.indexOf(d), brk = 3 + (i % 4);
    winds.forEach((w, wi) => { for (const dir of w === 0 ? [0] : [0, 45, 90, 135, 180]) for (const seed of [0, 5, 9]) add({ group: 'G8', design: d, seed, tags: { w, dir }, metrics: wi >= brk && dir === 90 && seed !== 9 ? failM() : okM() }); });
    // G9: hold error 0.2 · w (+ 0.1 per design index) at gust 3.5 → the limit (2 m) is crossed at 10 or 12 m/s
    for (const w of [0, 4, 6.5, 8, 10, 12]) for (const A of [0, 3.5, 6]) for (const dir of w === 0 && A === 0 ? [0] : [0, 90, 180]) for (const seed of [0, 5]) add({ group: 'G9', design: d, seed, tags: { w, A, dir }, metrics: okM({ gustCtrlMaxM: 0.2 * w + 0.1 * (i % 3) + 0.01 * seed }) });
    // G12: hover failures: k safe of 4
    for (const cond of ['fail hover', 'fail cruise']) for (let r = 0; r < 4; r++) add({ group: 'G12', design: d, tags: { cond, rotor: r, env: 'calm' }, metrics: (r < (cond === 'fail hover' ? 1 : 3) ? okM : failM)({ faults: [{ fired: true }] }) });
    add({ group: 'G12', design: d, tags: { cond: 'fail cruise', rotor: 9, env: 'w90' }, metrics: okM({ faults: [{ fired: false }] }) });   // never fired → left out
    // G14: tilt jams 3 of 4 safe, surfaces all safe
    for (let k = 0; k < 4; k++) add({ group: 'G14', design: d, tags: { part: 'tilt-jam', kind: 'jam', cond: `c${k}` }, metrics: (k < 3 ? okM : failM)({ faults: [{ fired: true }] }) });
    for (let k = 0; k < 3; k++) add({ group: 'G14', design: d, tags: { part: 'surface', kind: 'float', cond: `s${k}` }, metrics: okM({ faults: [{ fired: true }] }) });
  }
  add({ group: 'G9', design: REF, seed: 9, tags: { w: 4, A: 3.5, dir: 0 }, metrics: null });   // a missing run → partial
  return L;
}

test('envelope rule, counts and paired deltas on result lines', () => {
  const L = synthLines();
  const g8 = (d) => L.filter((l) => l.group === 'G8' && l.design === d);
  // design 0 (ref): break at wind index 3 (6.5 m/s) → envelope 5; design 1: break at index 4 → 6.5
  const ok = (m) => m.missionPass;
  assert.equal(envelopeOf(g8(PRIMARY_DESIGNS[0]), [0, 3, 5, 6.5, 8, 10, 12], ok).env, 5);
  assert.equal(envelopeOf(g8(PRIMARY_DESIGNS[1]), [0, 3, 5, 6.5, 8, 10, 12], ok).env, 6.5);
  assert.equal(envelopeOf([], [0, 3], ok).env, null);
  // 1/3 per cell is below 2/3 → fails; a later passing wind does not extend a broken envelope
  const mk = (w, k) => [0, 1, 2].map((s) => ({ tags: { w, dir: 0 }, metrics: { p: s < k } }));
  assert.equal(envelopeOf([...mk(0, 3), ...mk(3, 1), ...mk(5, 3)], [0, 3, 5], (m) => m.p).env, 0);
  assert.equal(envelopeOf([...mk(0, 3), ...mk(3, 2), ...mk(5, 3)], [0, 3, 5], (m) => m.p).env, 5);
  assert.deepEqual(counts([{ metrics: { a: 1 } }, { metrics: null }, { metrics: { a: 0 } }], (m) => m.a === 1), { k: 1, n: 2, missing: 1 });
  // pairing: same group, tags and seed; the mean difference over the ref mean
  const r = [{ group: 'G5', tags: { V: 17 }, seed: 0, metrics: { x: 100 } }, { group: 'G5', tags: { V: 17 }, seed: 5, metrics: { x: 120 } }];
  const v = [{ group: 'G5', tags: { V: 17 }, seed: 5, metrics: { x: 126 } }, { group: 'G5', tags: { V: 17 }, seed: 0, metrics: { x: 104 } }, { group: 'G5', tags: { V: 17 }, seed: 9, metrics: { x: 1 } }];
  const pd = pairedDelta(r, v, (m) => m.x);
  assert.equal(pd.n, 2);
  assert.ok(Math.abs(pd.deltaPct - 100 * (115 - 110) / 110) < 1e-9);
});

test('G8 grid completion: cells de-duplicated into another group are aliased by run content, absent cells marked missing', () => {
  const base = { method: 'flown', design: REF, variant: {}, mission: 'm', seed: 5, trim: null, maxTime: 600 };
  const g8 = [[3, 0], [3, 90]].map(([w, dir]) => ({ ...base, group: 'G8', key: `g8-${w}-${dir}`, env: windEnv(w, dir, { seed: 5 }), tags: { w, dir }, metrics: { ok: 1 } }));
  // the calm cell was listed once under G2 (same run content, other tags, other maxTime): it must come back as a G8 cell
  const g2 = { ...base, group: 'G2', key: 'g2-calm', env: calmEnv(), maxTime: 900, tags: { gr: 0, wind: 'calm' }, metrics: { ok: 2 } };
  // a different seed is a different run: never aliased
  const other = { ...g2, key: 'g2-seed', seed: 9 };
  const out = g8Lines([...g8, g2, other]);
  assert.equal(out.length, 3);
  const calm = out.find((l) => l.tags.w === 0);
  assert.equal(calm.key, 'g2-calm');
  assert.equal(calm.group, 'G8');
  assert.equal(calm.aliasOf, 'G2');
  assert.deepEqual(calm.metrics, { ok: 2 });
  assert.deepEqual(g8Lines(g8).find((l) => l.tags.w === 0).outcome, 'missing');
  assert.deepEqual(g8Lines([g2]), []);
});

test('data figures on synthetic lines: partial marker, G9 limiting wind, G12 / G14 Wilson counts and tilt exposure', () => {
  const L = synthLines();
  const pi = partialInfo(L);
  assert.equal(pi.partial, true);
  assert.equal(pi.missing, 1);
  const { figures, skipped } = buildDataFigures({ lines: L });
  for (const [n, s] of Object.entries(figures)) { checkSvg(s, n); assert.match(s, /PARTIAL DATA \(\d+\/\d+ runs\): test only/, n); }
  assert.ok(figures['g8-envelope-roses'] && figures['g9-hold'] && figures['g12-survival'] && figures['g14-survival']);
  assert.ok(skipped.includes('scorecard') && skipped.includes('g5-power-curves'));
  // G8: ref envelope 5 m/s
  assert.match(figures['g8-envelope-roses'], /envelope 5 m\/s/);
  // G9 at 3.5 m/s gust: ref hold 0.2 w (+0.01 seed) < 2 m up to 8 (2.0 at 10 fails) → limiting wind 8
  const g9 = figG9(L, null);
  assert.match(g9, /hold limiting wind 8 m\/s<\/text>/);
  assert.match(g9, /3\.5 m\/s gust/);
  // G12: hover 1/4, cruise 3/4 (the unfired run is left out, and counted in the note)
  const g12 = figG12(L, null);
  assert.match(g12, />1\/4</);
  assert.match(g12, />3\/4</);
  assert.match(g12, /left out \(11\)/);
  // G14: tilt exposure = N_tilt × (1 − 3/4): 0.50 for two servos, 0.25 for the collective shaft (one servo)
  const g14 = figG14(L, null);
  assert.match(g14, /0\.50 \(N 2\)/);
  assert.match(g14, /0\.25 \(N 1\)/);
  assert.match(g14, />6\/7</);   // pooled: tilt jams 3/4 + surfaces 3/3
  const w = wilson(3, 4);
  assert.ok(w.lo > 0.2 && w.hi < 1.0001);
});

// ---------------------------------------------------------------- verdicts
test('verdicts schema: validation, summary adapter, scorecard rendering', () => {
  const doc = { schema: VERDICTS_SCHEMA, ref: REF, columns: [{ id: 'mission', label: 'mission|Wh' }, { id: 'g8', label: 'G8|m/s' }],
    rows: [{ id: 'wide-booms', criterion: 'P', cells: { mission: { verdict: 'small worse', deltaPct: 1.5 }, g8: { verdict: 'inconclusive', label: '8 / 8' } }, flags: ['x'] }], notes: ['test note'] };
  const n = normalizeVerdicts(doc);
  assert.equal(n.rows[0].id, 'tilt-2p2@wide-booms');
  const svg = figScorecard(doc);
  checkSvg(svg, 'scorecard');
  assert.match(svg, /\+1\.5 %/);
  assert.match(svg, /8 \/ 8/);
  assert.match(svg, />\?</, 'inconclusive glyph');
  assert.match(svg, /test note/);
  assert.throws(() => normalizeVerdicts({ ...doc, schema: 'x' }), /schema/);
  assert.throws(() => normalizeVerdicts({ ...doc, rows: [{ id: 'a', cells: { nope: { verdict: 'tie' } } }] }), /unknown column/);
  assert.throws(() => normalizeVerdicts({ ...doc, rows: [{ id: 'a', cells: { mission: { verdict: 'winner' } } }] }), /unknown verdict/);
  assert.equal(VERDICT_ORDER.length, 9);
  // campaign summary.json → placement-verdicts/1
  const s = { ref: REF, primaryDefinitions: [{ id: 'mission', unit: 'Wh' }, { id: 'g12h', unit: '' }], pairs: { 'tilt-2p2@low-boom': { primary: [
    { id: 'mission', rule: 'energy', verdict: 'tie', deltaPct: 0.4, uncertainty: { intervalPct: [-1, 2] } },
    { id: 'g12h', rule: 'rate', verdict: 'tie', counts: { var: { k: 3, n: 16 }, ref: { k: 2, n: 16 } } }] } } };
  const a = verdictsFromSummary(s);
  assert.equal(a.schema, VERDICTS_SCHEMA);
  assert.equal(a.rows[0].cells.g12h.label, '3/16 · 2/16');
  assert.deepEqual(a.rows[0].cells.mission.intervalPct, [-1, 2]);
  assert.equal(normalizeVerdicts(s).rows.length, 1);
  checkSvg(figScorecard(s), 'scorecard from summary');
});

test('scorecard notes wrap to the figure width (a long verdicts note never runs off the edge)', () => {
  assert.deepEqual(wrapText('aa bb cc', 10, 1000), ['aa bb cc']);
  assert.deepEqual(wrapText('aaaa bbbb cccc', 10, 60), ['aaaa bbbb', 'cccc']);   // 9 chars × 5.5 px = 49.5 ≤ 60
  assert.deepEqual(wrapText('aaaa bbbb cccc', 10, 45), ['aaaa', 'bbbb', 'cccc']);
  assert.deepEqual(wrapText('', 10, 60), []);
  const long = Array.from({ length: 60 }, (_, i) => `word${i}`).join(' ');
  const doc = { schema: VERDICTS_SCHEMA, ref: REF, columns: [{ id: 'mission', label: 'mission|Wh' }],
    rows: [{ id: 'wide-booms', cells: { mission: { verdict: 'tie', deltaPct: 0.1 } } }], notes: [long, 'short note'] };
  const svg = figScorecard(doc);
  checkSvg(svg, 'scorecard long note');
  const W = Number(/viewBox="0 0 ([\d.]+) /.exec(svg)[1]);
  const noteLines = [...svg.matchAll(/<text x="16"[^>]*>([^<]*word[^<]*)<\/text>/g)].map((m) => m[1]);
  assert.ok(noteLines.length >= 2, 'the long note is wrapped');
  assert.equal(noteLines.join(' '), long, 'no word lost or reordered');
  for (const l of noteLines) assert.ok(16 + l.length * 11 * 0.55 <= W - 16 + 1e-9, `line fits: ${l.length} chars in ${W} px`);
  assert.match(svg, />short note</);
});

// ---------------------------------------------------------------- CLI
test('CLI: arguments and the partial-data guard (no data figures into the docs directory)', () => {
  assert.deepEqual(parseArgs(['--results', 'a', '--out', 'b', '--only', 'data,uncertainty', '--allow-partial']).only, ['data', 'uncertainty']);
  assert.throws(() => parseArgs(['--bogus']), /unknown argument/);
  const dir = mkdtempSync(join(tmpdir(), 'pfig-'));
  try {
    const file = join(dir, 'results.jsonl');
    writeFileSync(file, `${synthLines().map((l) => JSON.stringify(l)).join('\n')}\n`);
    const log = console.log, err = console.error;
    console.log = () => {}; console.error = () => {};
    let code;
    try { code = main(['--only', 'data', '--results', file]); } finally { console.log = log; console.error = err; }
    assert.equal(code, 2, 'partial data refused for the default output directory');
    const out = join(dir, 'out');
    console.log = () => {};
    try { code = main(['--only', 'data', '--results', file, '--out', out]); } finally { console.log = log; }
    assert.equal(code, 0);
    assert.ok(existsSync(join(out, 'g9-hold.svg')) && existsSync(join(out, 'g14-survival.svg')));
    assert.ok(!readdirSync(out).includes('scorecard.svg'), 'no verdicts → no scorecard');
  } finally { rmSync(dir, { recursive: true, force: true }); }
});
