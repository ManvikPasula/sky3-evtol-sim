// Tests for the motor-placement UI helpers (docs/placement-study/PLAN.md §6, extension E9): the registry view the
// browser uses, design resolution from the URL hash / storage / an import, the design-JSON round trip, the modified
// marker, trade-study entries, the selector options and the top-view thumbnails of the 11 study designs.
//
// Run: node --test tests/ui-placement.test.js

import test from 'node:test';
import assert from 'node:assert/strict';
import {
  makePlacementApi, resolveDesign, splitDesignId, designId, designDocument, designJSON, parseDesignImport,
  mergeImportedParams, compareEntry, diffCount, topViewSvg, criterionInfo, PLACEMENT_BASE,
} from '../src/ui/placementUi.js';
import { placementOptions } from '../src/ui/panels.js';
import * as placements from '../src/vehicle/placements.js';
import { getPreset, PRESETS } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { mockGetPreset, MOCK_PRESETS } from '../src/ui/mock.js';

const PRESET_IDS = PRESETS.map((p) => p.id);
const api = makePlacementApi(placements, getPreset);
const STUDY = ['ref', 'wingtip-tilt', 'wide-booms', 'long-front-arm', 'short-pods', 'underslung-lift', 'canted-lift', 'low-boom',
  'swap-pusher', 'tailboom-bars', 'collective-shaft'];

test('placement API: the 11 study designs in plan order, cards with name / criterion / why, sensitivity variants apart', () => {
  assert.ok(api, 'real registry + presets give an API');
  assert.equal(api.base, 'tilt-2p2');
  assert.equal(PLACEMENT_BASE, 'tilt-2p2');
  assert.deepEqual(api.primary, STUDY);
  const cards = api.cards(false);
  assert.equal(cards.length, 11);
  for (const c of cards) {
    assert.ok(c.name && typeof c.name === 'string', `${c.id}: name`);
    assert.ok(['—', 'P', 'M', 'P+M'].includes(c.criterion), `${c.id}: criterion ${c.criterion}`);
    assert.ok(c.why && c.why.length > 20, `${c.id}: one-line why`);
    assert.equal(c.kind, 'primary');
  }
  assert.equal(api.card('ref').criterion, '—');
  assert.ok(cards.filter((c) => c.criterion !== '—').every((c) => /P|M/.test(c.criterion)), 'every variant carries P / M / P+M');
  assert.ok(api.sensitivity.length >= 1 && api.sensitivity.every((id) => api.card(id).kind !== 'primary'));
  assert.equal(api.cards(true).length, 11 + api.sensitivity.length);
  assert.ok(api.has('low-boom') && !api.has('nope') && !api.has(undefined) && !api.has('toString'));
  const p = api.get('wingtip-tilt');
  assert.equal(p.placement, 'wingtip-tilt');
  assert.equal(p.config, getPreset('tilt-2p2').config);
  // criterion badge classes
  assert.equal(criterionInfo('P').cls, 'p');
  assert.equal(criterionInfo('P+M').cls, 'pm');
  assert.equal(criterionInfo('?').cls, 'ref');
});

test('placement API is null for the mock back-end and for unusable modules (mock fallback keeps working)', () => {
  assert.equal(makePlacementApi(null, getPreset), null);
  assert.equal(makePlacementApi(placements, null), null);
  assert.equal(makePlacementApi(placements, mockGetPreset), null, 'mock presets have no tilt-2p2@<id> designs');
  assert.equal(makePlacementApi({ PLACEMENTS: {} }, getPreset), null);
  // with no API a requested placement is dropped with a notice; the preset still loads
  const r = resolveDesign({ preset: MOCK_PRESETS[0].id, placement: 'low-boom' }, { presetIds: MOCK_PRESETS.map((q) => q.id), api: null });
  assert.equal(r.preset, MOCK_PRESETS[0].id);
  assert.equal(r.placement, null);
  assert.match(r.notice, /not available/);
});

test('resolveDesign: hash / storage requests', () => {
  const o = { presetIds: PRESET_IDS, api };
  assert.deepEqual(resolveDesign({ preset: 'tilt-2p2', placement: 'low-boom' }, o), { preset: 'tilt-2p2', placement: 'low-boom', notice: null });
  assert.deepEqual(resolveDesign({ preset: 'tilt-2p2@swap-pusher' }, o), { preset: 'tilt-2p2', placement: 'swap-pusher', notice: null });
  assert.deepEqual(resolveDesign({ preset: 'tilt-2p2' }, o), { preset: 'tilt-2p2', placement: null, notice: null });
  assert.deepEqual(resolveDesign({ preset: 'quadplane' }, o), { preset: 'quadplane', placement: null, notice: null });
  // placement alone implies tilt-2p2
  assert.deepEqual(resolveDesign({ placement: 'wide-booms' }, o), { preset: 'tilt-2p2', placement: 'wide-booms', notice: null });
  // unknown placement → the reference, with a notice
  const u = resolveDesign({ preset: 'tilt-2p2', placement: 'bogus' }, o);
  assert.equal(u.placement, 'ref');
  assert.match(u.notice, /Unknown motor placement 'bogus'/);
  // a placement on another preset is ignored
  const q = resolveDesign({ preset: 'quadplane', placement: 'low-boom' }, o);
  assert.equal(q.preset, 'quadplane');
  assert.equal(q.placement, null);
  assert.match(q.notice, /applies to tilt-2p2 only/);
  // unknown preset → null (the caller picks its default)
  assert.equal(resolveDesign({ preset: 'nope' }, o).preset, null);
  assert.deepEqual(splitDesignId('tilt-2p2@ref'), { base: 'tilt-2p2', placement: 'ref' });
  assert.deepEqual(splitDesignId('osprey'), { base: 'osprey', placement: null });
  assert.equal(designId('tilt-2p2', 'ref'), 'tilt-2p2@ref');
  assert.equal(designId('osprey', null), 'osprey');
});

test('design JSON: export → import round-trips every design byte-for-byte, edits and placement included', () => {
  const o = { presetIds: PRESET_IDS, configOf: (id) => PRESETS.find((p) => p.id === id)?.config, api };
  for (const id of [...STUDY, api.sensitivity[0]]) {
    const params = api.get(id);
    params.wing.span = +(params.wing.span + 0.1).toFixed(3); // an edit
    const text = designJSON(designDocument({ preset: 'tilt-2p2', placement: id, params }));
    const r = parseDesignImport(JSON.parse(text), o);
    assert.equal(r.preset, 'tilt-2p2', id);
    assert.equal(r.placement, id, id);
    assert.equal(r.notice, null, id);
    const merged = mergeImportedParams(api.get(r.placement), r.params);
    assert.equal(designJSON(designDocument({ preset: r.preset, placement: r.placement, params: merged })), text, `${id}: byte-identical`);
    assert.ok(diffCount(merged, api.get(id)) === 1, `${id}: exactly the one edit differs`);
  }
  // a plain preset: placement null
  const plain = designJSON(designDocument({ preset: 'osprey', params: getPreset('osprey') }));
  const rp = parseDesignImport(JSON.parse(plain), o);
  assert.equal(rp.preset, 'osprey');
  assert.equal(rp.placement, null);
  assert.equal(designJSON(designDocument({ preset: rp.preset, placement: rp.placement, params: mergeImportedParams(getPreset('osprey'), rp.params) })), plain);
});

test('design import: run export, bare params, partial params and invalid input', () => {
  const o = { presetIds: PRESET_IDS, configOf: (id) => PRESETS.find((p) => p.id === id)?.config, api };
  // top-bar run export { presetId, placement, params, … }
  const run = { app: 'x', preset: 'tilt-2p2', placement: 'canted-lift', presetId: 'tilt-2p2', params: api.get('canted-lift'), events: [] };
  assert.deepEqual(parseDesignImport(run, o).placement, 'canted-lift');
  // a bare params object carries params.placement
  const bare = api.get('short-pods');
  const rb = parseDesignImport(bare, o);
  assert.equal(rb.preset, 'tilt-2p2');
  assert.equal(rb.placement, 'short-pods');
  // renamed design matched by config
  const renamed = { ...getPreset('quadplane'), id: 'my-quad' };
  assert.equal(parseDesignImport(renamed, o).preset, 'quadplane');
  // a partial file is completed from the base
  const partial = { preset: 'tilt-2p2', placement: 'low-boom', params: { id: 'tilt-2p2', config: getPreset('tilt-2p2').config, wing: { ...api.get('low-boom').wing, span: 2.7 } } };
  const rq = parseDesignImport(partial, o);
  const m = mergeImportedParams(api.get(rq.placement), rq.params);
  assert.equal(m.wing.span, 2.7);
  assert.deepEqual(m.booms, api.get('low-boom').booms);
  assert.deepEqual(Object.keys(m).slice(0, 5), Object.keys(api.get('low-boom')).slice(0, 5), 'base key order kept');
  // an unknown placement in a file → reference with a notice
  const ru = parseDesignImport({ preset: 'tilt-2p2', placement: 'gone', params: getPreset('tilt-2p2') }, o);
  assert.equal(ru.placement, 'ref');
  assert.ok(ru.notice);
  assert.throws(() => parseDesignImport(null, o), /not a design/);
  assert.throws(() => parseDesignImport([1, 2], o), /not a design/);
  assert.throws(() => parseDesignImport({ params: { config: 'no-such-config' } }, o), /do not match any preset/);
});

test('diffCount: the modified marker counts changed leaves, ignores the editor unit round trip', () => {
  const a = api.get('wide-booms');
  assert.equal(diffCount(a, JSON.parse(JSON.stringify(a))), 0);
  const b = JSON.parse(JSON.stringify(a));
  b.wing.span = b.wing.span * (1 + 1e-12);
  assert.equal(diffCount(a, b), 0, 'unit round trip is not an edit');
  b.wing.span += 0.05;
  b.booms.y += 0.01;
  assert.equal(diffCount(a, b), 2);
  assert.equal(diffCount({ x: { y: 1 } }, { x: { y: 1 }, z: { a: 1, b: 2 } }), 2, 'a new object counts its leaves');
  assert.equal(diffCount({ a: [1, 2, 3] }, { a: [1, 2, 4] }), 1);
  assert.ok(diffCount(api.get('ref'), api.get('low-boom')) > 0, 'two placements differ');
});

test('compareEntry: unique trade-study ids, physics unchanged', () => {
  const e = compareEntry(api.get('long-front-arm'), 'long-front-arm', api.card('long-front-arm'));
  assert.equal(e.id, 'tilt-2p2@long-front-arm');
  assert.equal(e.name, api.card('long-front-arm').name);
  assert.equal(e.recommended, false);
  assert.equal(compareEntry(api.get('ref'), 'ref', api.card('ref')).recommended, !!api.get('ref').recommended);
  const m0 = buildVehicle(api.get('long-front-arm')), m1 = buildVehicle(e);
  assert.equal(m1.mass, m0.mass);
  assert.deepEqual(m1.rotors.map((r) => r.pos), m0.rotors.map((r) => r.pos));
});

test('placementOptions: plain preset, the 11 study designs with criterion tags, sensitivity group', () => {
  const opts = placementOptions(api);
  assert.equal(opts[0].value, '');
  const study = opts.find((o) => o.group && /Placement study/.test(o.group));
  assert.deepEqual(study.options.map((x) => x.value), STUDY);
  for (const x of study.options) {
    const c = api.card(x.value);
    assert.ok(x.title === c.why, `${x.value}: why in the tooltip`);
    if (c.criterion !== '—') assert.ok(x.label.includes(`[${c.criterion}]`), `${x.value}: '${x.label}'`);
  }
  const sens = opts.find((o) => o.group && /Sensitivity/.test(o.group));
  assert.deepEqual(sens.options.map((x) => x.value), api.sensitivity);
});

test('topViewSvg: every study design gives a top view with one disc per rotor; canted / tilted discs project', () => {
  const discs = (svg) => (svg.match(/<(circle|ellipse)[^>]*fill-opacity="0.22"/g) || []).length;
  for (const id of [...STUDY, ...api.sensitivity]) {
    const m = buildVehicle(api.get(id));
    const svg = topViewSvg(m, { width: 220, height: 150, title: id });
    assert.match(svg, /^<svg [^>]*viewBox="0 0 220 150"/, id);
    assert.ok(!/NaN|undefined|Infinity/.test(svg), `${id}: finite coordinates`);
    assert.equal(discs(svg), m.rotors.length, `${id}: ${m.rotors.length} rotor discs`);
    assert.ok(svg.includes(`<title>${id}</title>`));
  }
  // canted lift rotors project to ellipses, the reference's are circles
  const ell = (id) => (topViewSvg(buildVehicle(api.get(id))).match(/<ellipse/g) || []).length;
  assert.equal(ell('ref'), 0);
  assert.ok(ell('canted-lift') >= 2);
  // the cross-shaft fairing is drawn
  assert.ok(topViewSvg(buildVehicle(api.get('collective-shaft'))).includes('#a78bfa'));
  // a pusher is dashed
  assert.ok(/stroke-dasharray/.test(topViewSvg(buildVehicle(api.get('swap-pusher')))));
  // empty model → empty svg
  assert.match(topViewSvg({}), /<svg[^>]*><\/svg>/);
});
