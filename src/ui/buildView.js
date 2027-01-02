// Build view (SPEC §7.1): centre-of-mass editor, CAD upload and configuration suggestions for the current design.
//
// The view edits a drone-com document (src/ui/buildModel.js header: mm, g, x forward, y left, z up, origin = the sim
// datum) that starts as exportDroneCom(model) of the simulator's design, or as the document an earlier "Apply" stored in
// params.parts.droneCom. Everything drone-com does is here: live mass and 3-D CG with the offset from the thrust centre
// or a custom target; 3-D parts with the CG marker and its drop line; drag on the horizontal plane (Shift: vertical);
// a move / rotate gizmo with snapping (TransformControls, vendored three r160); numeric editing; per-part on/off; inertia
// about the CG with principal moments; mass breakdown; the minimum-movement optimizer; named saved configurations;
// JSON / CSV import and export (a Fusion 360 export through drone-com's script is a drone-com JSON); undo / redo; the
// keyboard shortcuts W move, E rotate, F fit, D duplicate-mirror, Del delete, Esc deselect, Ctrl+Z / Ctrl+Shift+Z.
//
// Simulator coupling:
//   * every change rebuilds the vehicle from the document (debounced, buildVehicle ≈ 50 ms) and shows massReport()
//     (src/analysis/suggest.js): mass, CG in mm and % MAC, static margin, neutral point, hover thrust per rotor, T/W,
//     inertia. The 3-D view marks the CG, the drone-com target, the simulator's CG target and the neutral point.
//   * "Apply to simulator" writes params.parts (docToParams): by default only the generated groups that differ from the
//     design (changedGroups), so the generator keeps the others and follows later parameter edits there; "whole design"
//     replaces every generated mass item (replaceGroups ['*']). The design then rebuilds through the app's normal path.
//   * the optimizer is optimizePlacement() on the document's parts (sim datum frame) with drone-com's per-part limits.
//   * suggestions are suggestChanges() for the simulator's design with a hover trim and, when there is one, the last
//     flight of that design (summary + log); move / param / mass options have Preview and Apply (undoable). They give
//     evidence and options; the choice stays with the team.
//   * CAD files: drone-com JSON, a bare parts array, sky3-parts, CSV, STL and OBJ (src/vehicle/mesh.js: exact mass
//     properties, display decimated to 20 000 triangles; the slow steps run in separate macrotasks behind a busy label).
//     A full design JSON goes to the app's importDesign. Files can be dropped anywhere on the page (main.js routes them).
// The `wiring + misc` item of a generated design sits at the CG of the other masses (builder): it is locked here.

import * as THREE from '../../vendor/three.module.min.js';
import { OrbitControls } from '../../vendor/OrbitControls.js';
import { TransformControls } from '../../vendor/TransformControls.js';
import * as P from './panels.js';
import * as B from './buildModel.js';
import { fmt } from './format.js';
import { exportDroneCom, partsFromJson, guessRole } from '../vehicle/parts.js';
import { parseMesh, meshMassProps, meshToParts, decimateForDisplay, guessUnits } from '../vehicle/mesh.js';
import { massReport, suggestionTargets, optimizePlacement, suggestChanges, applyChange } from '../analysis/suggest.js';
import { makeTrimContext, trimHover } from '../analysis/trim.js';

const h = P.h;
/** replaceChildren without the literal "null" text nodes it would make of null / false children. */
const fill = (el, ...kids) => el.replaceChildren(...kids.flat().filter((k) => k != null && k !== false));
const D2R = Math.PI / 180;
const DISPLAY_TRIS = 20000;
const ROLES = ['structure', 'battery', 'motor', 'esc', 'prop', 'avionics', 'imu', 'gnss', 'mag', 'rangefinder', 'radio', 'payload', 'servo', 'gear', 'wing', 'tail', 'fuselage', 'boom', 'wiring'];
const tick = () => new Promise((r) => setTimeout(r, 0));
const clone = (o) => JSON.parse(JSON.stringify(o));
const locked = (p) => p.group === 'wiringMisc';
const isDesignParam = (c) => c && c.param && !/^(thermal|sim|px4)\./.test(c.param) && !/^[A-Z0-9_]+$/.test(c.param);
const genParam = (c) => isDesignParam(c) && !/^parts\./.test(c.param);
const mm1 = (v) => fmt(v, 1);
const sevRank = { critical: 0, warn: 1, info: 2 };

function numIn(value, onCommit, { step = 'any', min = null, title = '', cls = '', disabled = false } = {}) {
  const el = h('input', { type: 'number', step, class: `bv-num ${cls}`, value: Number.isFinite(value) ? String(+(+value).toFixed(3)) : '', title, ...(min != null ? { min } : {}), disabled });
  el.addEventListener('change', () => { const v = Number.parseFloat(el.value); if (Number.isFinite(v)) onCommit(v); });
  el.addEventListener('keydown', (e) => { if (e.key === 'Enter') el.blur(); e.stopPropagation(); });
  return el;
}
const kv = (k, v, cls = '') => h('div', { class: `kv ${cls}` }, h('span', {}, k), h('b', {}, v));

export function createBuildView(root, ctx) {
  const S = {
    doc: null, base: null, baseKey: null, srcKey: null, dirty: false, sel: null, mode: 'translate', snap: 5, rsnap: 15,
    applyMode: 'auto', tab: P.store.get('buildTab', 'mass'), filter: '', showOff: true,
    model: null, report: null, buildErr: null, targets: null,
    opt: { target: 'sim', holdY: true, holdZ: false, cx: 0, cy: 0, cz: 0, result: null },
    sugg: null, suggNote: '', preview: null, active: false, meshGeo: new Map(), mem: {},
  };
  const hist = B.createHistory(300);
  let three = null;

  // ---------------------------------------------------------------------------------------- DOM skeleton
  const nameIn = h('input', { class: 'bv-docname', title: 'Document name', 'aria-label': 'Document name' });
  nameIn.addEventListener('change', () => { S.doc.name = nameIn.value.slice(0, 120); commit(); });
  nameIn.addEventListener('keydown', (e) => e.stopPropagation());
  const btnUndo = h('button', { class: 'btn small', title: 'Undo (Ctrl+Z)', onclick: () => undo() }, '↶');
  const btnRedo = h('button', { class: 'btn small', title: 'Redo (Ctrl+Shift+Z)', onclick: () => redo() }, '↷');
  const segMove = h('button', { class: 'seg active', title: 'Move gizmo (W)', onclick: () => setMode('translate') }, 'Move');
  const segRot = h('button', { class: 'seg', title: 'Rotate gizmo (E)', onclick: () => setMode('rotate') }, 'Rotate');
  const snapSel = h('select', { class: 'mini-select', title: 'Snap: move step (mm) / rotate step (°)' },
    [['0', 'no snap'], ['1', '1 mm · 5°'], ['5', '5 mm · 15°'], ['10', '10 mm · 15°'], ['25', '25 mm · 45°']].map(([v, l]) => h('option', { value: v }, l)));
  snapSel.value = String(S.snap);
  snapSel.addEventListener('change', () => { S.snap = Number(snapSel.value); S.rsnap = S.snap === 0 ? 0 : S.snap === 1 ? 5 : S.snap >= 25 ? 45 : 15; applySnap(); });
  const applySel = h('select', { class: 'mini-select', title: 'What "Apply" writes to the design' },
    h('option', { value: 'auto' }, 'changed groups'), h('option', { value: 'all' }, 'whole design (*)'));
  applySel.addEventListener('change', () => { S.applyMode = applySel.value; schedulePreview(); renderState(); });
  const stateChip = h('span', { class: 'badge bv-state' });
  const btnApply = h('button', { class: 'btn small primary', title: 'Write the document into the design (params.parts) and rebuild the simulator model', onclick: () => apply() }, 'Apply to simulator');
  const btnFly = h('button', { class: 'btn small', title: 'Apply, then open the Simulator and run the mission', onclick: () => { apply({ quiet: true }); ctx.fly(); } }, 'Apply & fly ▶');
  const bar = h('div', { class: 'bv-bar' },
    nameIn, h('div', { class: 'btn-group' }, btnUndo, btnRedo),
    h('div', { class: 'seg-group' }, segMove, segRot), snapSel,
    h('button', { class: 'btn small', title: 'Fit the view (F)', onclick: () => fit() }, 'Fit'),
    h('button', { class: 'btn small', title: 'Add a part', onclick: () => addPart() }, '+ Part'),
    h('button', { class: 'btn small', title: 'Import a CAD or parts file: STL, OBJ, drone-com JSON (incl. Fusion 360 exports), parts array, sky3-parts, CSV. You can also drop files anywhere on the page.', onclick: () => pickFile() }, 'Import…'),
    h('div', { class: 'grow' }), stateChip, h('label', { class: 'muted small bv-applylbl' }, 'Apply', applySel), btnApply, btnFly);
  const banner = h('div', { class: 'bv-banner', hidden: true });
  const listEl = h('div', { class: 'bv-list', role: 'listbox', 'aria-label': 'Parts' });
  const filterIn = h('input', { class: 'bv-filter', placeholder: 'Filter parts…', 'aria-label': 'Filter parts' });
  filterIn.addEventListener('input', () => { S.filter = filterIn.value.toLowerCase(); renderList(); });
  filterIn.addEventListener('keydown', (e) => e.stopPropagation());
  const editorEl = h('div', { class: 'bv-editor' });
  const left = h('aside', { class: 'bv-left' }, h('div', { class: 'panel-title' }, 'Parts', h('span', { class: 'grow' }), h('span', { class: 'muted small bv-count' })), filterIn, listEl, editorEl);
  const canvasHost = h('div', { class: 'bv-canvas', tabindex: '0', 'aria-label': '3-D parts view' });
  const liveEl = h('div', { class: 'bv-live mono' });
  const legend = h('div', { class: 'bv-legend small' },
    h('span', {}, h('i', { class: 'lg lg-cg' }), 'CG'), h('span', {}, h('i', { class: 'lg lg-tgt' }), 'target (drone-com)'),
    h('span', {}, h('i', { class: 'lg lg-sim' }), 'sim CG target'), h('span', {}, h('i', { class: 'lg lg-np' }), 'neutral point'), h('span', {}, h('i', { class: 'lg lg-ghost' }), 'preview'));
  const hint = h('div', { class: 'bv-hint small muted' }, 'Drag a part: horizontal plane (Shift: vertical) · W move · E rotate · F fit · D mirror copy · Del delete · Esc deselect');
  const busy = h('div', { class: 'bv-busy', hidden: true });
  const center = h('section', { class: 'bv-view' }, canvasHost, liveEl, legend, hint, busy);
  const tabs = [['mass', 'Mass & CG'], ['opt', 'Optimize'], ['sugg', 'Suggestions'], ['files', 'Files']];
  const tabBar = h('div', { class: 'side-tabs bv-tabs', role: 'tablist' }, tabs.map(([id, l]) => h('button', { class: 'stab', role: 'tab', 'data-btab': id, onclick: () => setTab(id) }, l)));
  const paneEl = h('div', { class: 'side-scroll bv-pane' });
  const right = h('aside', { class: 'bv-right' }, tabBar, paneEl);
  root.replaceChildren(bar, banner, h('div', { class: 'bv-body' }, left, center, right));

  // ---------------------------------------------------------------------------------------- document state
  const paramsNoParts = () => { const p = clone(ctx.getParams()); delete p.parts; return p; };
  function ensureBase() {
    const p = paramsNoParts();
    const k = JSON.stringify(p);
    if (k === S.baseKey && S.base) return;
    S.baseKey = k;
    try { S.base = B.docFromModel(ctx.buildVehicle(p), exportDroneCom); } catch (e) { S.base = null; console.warn('build view: generated design failed', e); }
  }
  function initFromSim({ generated = false } = {}) {
    const params = ctx.getParams();
    ensureBase();
    let doc = null;
    if (!generated && params.parts && params.parts.droneCom) doc = B.normDoc(params.parts.droneCom);
    else if (!generated) doc = B.docFromModel(ctx.getModel(), exportDroneCom);
    else doc = clone(S.base);
    doc.name = doc.name && doc.name !== 'Untitled drone' ? doc.name : (ctx.getModel()?.name || 'Design');
    S.srcKey = JSON.stringify(params);
    S.dirty = generated;
    setDoc(doc, { reset: true });
  }
  function setDoc(doc, { reset = false } = {}) {
    S.doc = doc;
    if (S.sel && !doc.components.some((p) => p.id === S.sel)) S.sel = null;
    if (reset) hist.reset(snap()); else if (hist.push(snap())) S.dirty = true;
    S.opt.result = null; S.preview = null;
    nameIn.value = doc.name;
    refreshAll();
    schedulePreview(0);
  }
  const snap = (extra = null) => JSON.stringify({ d: S.doc, ...(extra || {}) });
  function commit(extra = null) {
    if (hist.push(snap(extra))) S.dirty = true;
    S.opt.result = null; S.preview = null;
    refreshAll();
    schedulePreview();
  }
  function restore(s, dir) {
    const o = JSON.parse(s);
    S.doc = o.d;
    S.dirty = true;
    nameIn.value = S.doc.name;
    if (S.sel && !S.doc.components.some((p) => p.id === S.sel)) S.sel = null;
    S.opt.result = null; S.preview = null;
    refreshAll();
    schedulePreview(0);
    return dir;
  }
  function undo() {
    const cur = hist.current ? JSON.parse(hist.current) : null;
    const s = hist.undo();
    if (s === null) return;
    restore(s, -1);
    if (cur && cur.pb) { ctx.applyParams(cur.pb, 'Build view: undo'); S.srcKey = JSON.stringify(ctx.getParams()); S.dirty = false; renderState(); }
  }
  function redo() {
    const s = hist.redo();
    if (s === null) return;
    const o = JSON.parse(s);
    restore(s, 1);
    if (o.pa) { ctx.applyParams(o.pa, 'Build view: redo'); S.srcKey = JSON.stringify(ctx.getParams()); S.dirty = false; renderState(); }
  }
  const part = (id) => S.doc.components.find((p) => p.id === id) || null;
  const selPart = () => (S.sel ? part(S.sel) : null);

  /** Params with params.parts from the document in the current apply mode (null parts when nothing differs). */
  function paramsForDoc(doc = S.doc) {
    ensureBase();
    const p = paramsNoParts();
    if (S.applyMode === 'all' || !S.base) return B.docToParams(p, doc, partsFromJson);
    const groups = B.changedGroups(doc, S.base);
    const gen = B.docGroups(S.base);
    const added = doc.components.some((q) => q.on && q.mass > 0 && (!q.group || !gen.includes(q.group)));
    if (!groups.length && !added) return p;
    return B.docToParams(p, doc, partsFromJson, { groups, baseGroups: gen });
  }

  // ---------------------------------------------------------------------------------------- simulator preview build
  let previewTimer = null;
  function schedulePreview(ms = 150) {
    clearTimeout(previewTimer);
    previewTimer = setTimeout(runPreview, ms);
  }
  function runPreview() {
    if (!S.doc) return;
    try {
      const m = ctx.buildVehicle(paramsForDoc());
      S.model = m; S.buildErr = null;
      S.report = massReport(m);
      S.targets = suggestionTargets(m);
    } catch (e) { S.buildErr = String(e.message || e); S.model = null; S.report = null; }
    renderState();
    renderLive();
    if (S.tab === 'mass') renderPane();
    updateMarkers();
  }

  // ---------------------------------------------------------------------------------------- apply to the simulator
  function apply({ quiet = false } = {}) {
    if (!S.doc) return false;
    let params;
    try { params = paramsForDoc(); ctx.buildVehicle(params); } catch (e) { P.toast(`Cannot apply: ${e.message}`, 'error', 6000); return false; }
    const groups = params.parts ? params.parts.replaceGroups : [];
    ctx.applyParams(params, 'Build view');
    S.srcKey = JSON.stringify(ctx.getParams());
    S.dirty = false;
    renderState();
    if (!quiet) P.toast(params.parts ? `Applied: ${params.parts.items.length} parts (${groups.includes('*') ? 'whole design' : groups.length ? 'replacing ' + groups.join(', ') : 'added parts only'})` : 'Applied: the document matches the generated design (no CAD parts)', 'success', 3500);
    return true;
  }
  function removeCad() {
    const p = paramsNoParts();
    ctx.applyParams(p, 'Build view: CAD parts removed');
    initFromSim();
    P.toast('CAD parts removed: the design uses its generated mass model again', 'info');
  }

  // ---------------------------------------------------------------------------------------- rendering (panels)
  function refreshAll() { renderList(); renderEditor(); renderLive(); renderState(); renderPane(); syncObjects(); updateMarkers(); }

  function renderState() {
    if (!S.doc) return;
    const params = ctx.getParams();
    const fromSim = JSON.stringify(params) === S.srcKey;
    stateChip.textContent = S.dirty ? 'not applied' : fromSim ? 'in sync' : 'design changed';
    stateChip.className = `badge bv-state ${S.dirty ? 'badge-mod' : 'badge-cur'}`;
    btnUndo.disabled = !hist.canUndo; btnRedo.disabled = !hist.canRedo;
    const stale = !fromSim && S.dirty;
    banner.hidden = !stale;
    if (stale) {
      fill(banner, h('span', {}, 'The simulator design changed since this document was loaded, and the document has unapplied edits.'),
        h('button', { class: 'btn small', onclick: () => initFromSim() }, 'Reload from the simulator'),
        h('button', { class: 'btn small', onclick: () => { S.srcKey = JSON.stringify(ctx.getParams()); renderState(); } }, 'Keep editing'));
    }
  }

  function renderList() {
    if (!S.doc) return;
    const items = S.doc.components.filter((p) => !S.filter || `${p.name} ${p.group || ''} ${p.role || ''}`.toLowerCase().includes(S.filter));
    left.querySelector('.bv-count').textContent = `${S.doc.components.filter((p) => p.on).length}/${S.doc.components.length} on`;
    listEl.replaceChildren(...items.map((p) => {
      const cb = h('input', { type: 'checkbox', checked: p.on, title: 'Include this part', 'aria-label': `Include ${p.name}` });
      cb.addEventListener('click', (e) => e.stopPropagation());
      cb.addEventListener('change', () => { p.on = cb.checked; commit(); });
      return h('div', { class: `bv-row${p.id === S.sel ? ' sel' : ''}${p.on ? '' : ' off'}`, role: 'option', 'aria-selected': p.id === S.sel ? 'true' : 'false', 'data-id': p.id, onclick: () => select(p.id) },
        cb, h('i', { class: 'bv-sw', style: { background: p.color } }), h('span', { class: 'bv-nm', title: p.name }, p.name, p.mesh ? h('span', { class: 'bv-tag' }, 'mesh') : null, locked(p) ? h('span', { class: 'bv-tag' }, 'follows CG') : null),
        h('span', { class: 'bv-grp muted' }, p.group || p.role || ''), h('span', { class: 'bv-m mono' }, `${fmt(p.mass, p.mass < 100 ? 1 : 0)} g`));
    }));
  }

  function renderEditor() {
    const p = selPart();
    if (!p) { editorEl.replaceChildren(h('p', { class: 'muted small' }, 'Select a part in the list or the 3-D view to edit it.')); return; }
    const lock = locked(p);
    const tri = (key, unit, step) => h('div', { class: 'bv-tri' }, [0, 1, 2].map((k) => numIn(p[key][k], (v) => {
      const rot0 = p.rot.slice();
      p[key][k] = key === 'size' ? Math.max(0.1, v) : v;
      if (key === 'rot' && p.inertia) p.inertia = B.rotateTensor(p, rot0);
      commit();
    }, { step, title: `${key} ${'xyz'[k]} (${unit})`, disabled: lock && key === 'pos' })));
    const txt = (key, list = null) => {
      const el = list ? h('select', { class: 'mini-select' }, h('option', { value: '' }, '(none)'), list.map((r) => h('option', { value: r }, r))) : h('input', { class: 'bv-txt', value: p[key] || '' });
      el.value = p[key] || '';
      el.addEventListener('change', () => { if (el.value) p[key] = el.value; else delete p[key]; commit(); });
      el.addEventListener('keydown', (e) => e.stopPropagation());
      return el;
    };
    const shape = h('select', { class: 'mini-select', disabled: !!p.mesh }, B.SHAPES.map((s) => h('option', { value: s }, s)));
    shape.value = p.shape;
    shape.addEventListener('change', () => { p.shape = shape.value; commit(); });
    const color = h('input', { type: 'color', value: p.color, class: 'bv-color' });
    color.addEventListener('change', () => { p.color = color.value; commit(); });
    const thrust = h('input', { type: 'checkbox', checked: p.thrust });
    thrust.addEventListener('change', () => { p.thrust = thrust.checked; commit(); });
    fill(editorEl, 
      h('div', { class: 'panel-title' }, 'Selected part'),
      h('div', { class: 'bv-form' },
        h('label', {}, 'Name'), txt('name'),
        h('label', {}, 'Mass (g)'), numIn(p.mass, (v) => { p.mass = Math.max(0, v); commit(); }, { step: '1', min: 0 }),
        h('label', {}, 'Position (mm)'), tri('pos', 'mm', '1'),
        h('label', {}, 'Rotation (°)'), tri('rot', '°', '1'),
        h('label', {}, 'Shape'), shape,
        h('label', {}, 'Size (mm)'), tri('size', 'mm', '1'),
        h('label', {}, 'Role'), txt('role', ROLES),
        h('label', {}, 'Group'), txt('group', S.base ? B.docGroups(S.base) : []),
        h('label', {}, 'Colour'), h('div', { class: 'bv-inline' }, color, h('label', { class: 'muted small' }, thrust, ' motor (thrust centre)'))),
      p.inertia ? h('p', { class: 'muted small' }, 'CAD inertia tensor: turns with the part; shape and size are display only.') : null,
      p.mesh ? h('p', { class: 'muted small' }, `Mesh: ${p.mesh.file || ''} · ${p.mesh.triCount} triangles · ${p.mesh.model}${p.mesh.closed ? '' : ' (open: thin-shell mass model)'}`) : null,
      lock ? h('p', { class: 'muted small' }, 'The generated wiring item sits at the CG of the other masses (builder), so it is not moved here.') : null,
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn small', title: 'Duplicate mirrored left / right (D)', onclick: () => mirrorSel(), disabled: lock }, 'Mirror copy'),
        h('button', { class: 'btn small', title: 'Delete (Del)', onclick: () => deleteSel() }, 'Delete')));
  }

  function renderLive() {
    if (!S.doc) return;
    const { M, com } = B.massProps(S.doc.components);
    const t = B.targetPoint(S.doc);
    const off = com ? com.map((v, k) => v - t[k]) : null;
    liveEl.replaceChildren(...[
      h('div', {}, h('b', {}, `${fmt(M / 1000, 3)} kg`), ' · CG ', com ? `${mm1(com[0])}, ${mm1(com[1])}, ${mm1(com[2])} mm` : '—'),
      h('div', { class: 'muted' }, `Δ ${S.doc.target.mode === 'thrust' ? 'thrust centre' : 'target'}: `, off ? `${mm1(off[0])}, ${mm1(off[1])}, ${mm1(off[2])} mm (|${mm1(Math.hypot(...off))}|)` : '—'),
      S.report ? h('div', {}, `SM ${fmt(S.report.staticMargin * 100, 1)} % MAC · CG ${fmt(S.report.cgMacPct, 1)} % MAC · T/W ${fmt(S.report.TW, 2)}`) : S.buildErr ? h('div', { class: 'bad' }, 'build: ', S.buildErr) : null].filter(Boolean));
  }

  function setTab(id) {
    S.tab = id;
    P.store.set('buildTab', id);
    for (const b of tabBar.querySelectorAll('[data-btab]')) { const on = b.dataset.btab === id; b.classList.toggle('active', on); b.setAttribute('aria-selected', on ? 'true' : 'false'); }
    renderPane();
  }
  function renderPane() {
    if (!S.doc) return;
    for (const b of tabBar.querySelectorAll('[data-btab]')) b.classList.toggle('active', b.dataset.btab === S.tab);
    const st = paneEl.scrollTop;
    paneEl.replaceChildren(...(S.tab === 'mass' ? paneMass() : S.tab === 'opt' ? paneOpt() : S.tab === 'sugg' ? paneSugg() : paneFiles()).filter(Boolean));
    paneEl.scrollTop = st;
  }

  // ---- Mass & CG
  function paneMass() {
    const parts = S.doc.components;
    const { M, com } = B.massProps(parts);
    const t = B.targetPoint(S.doc);
    const tm = h('select', { class: 'mini-select' }, h('option', { value: 'thrust' }, 'thrust centre (motors)'), h('option', { value: 'custom' }, 'custom point'));
    tm.value = S.doc.target.mode;
    tm.addEventListener('change', () => { S.doc.target.mode = tm.value; commit(); });
    const out = [h('div', { class: 'panel' },
      h('div', { class: 'panel-title' }, 'Document (drone-com formulas)'),
      h('div', { class: 'kv-list' },
        kv('Mass', `${fmt(M, 1)} g`),
        kv('CG x, y, z', com ? `${mm1(com[0])}, ${mm1(com[1])}, ${mm1(com[2])} mm` : '—'),
        kv('Target', `${mm1(t[0])}, ${mm1(t[1])}, ${mm1(t[2])} mm`),
        kv('Offset CG − target', com ? `${mm1(com[0] - t[0])}, ${mm1(com[1] - t[1])}, ${mm1(com[2] - t[2])} mm` : '—')),
      h('div', { class: 'bv-form' }, h('label', {}, 'Target'), tm,
        ...(S.doc.target.mode === 'custom' ? [h('label', {}, 'Point (mm)'), h('div', { class: 'bv-tri' }, ['x', 'y', 'z'].map((a) => numIn(S.doc.target[a], (v) => { S.doc.target[a] = v; commit(); }, { step: '1' })))] : [])),
      h('p', { class: 'muted small' }, 'Frame: mm, x forward, y left, z up; origin = the simulator datum (front wing-root quarter chord).'))];
    const r = S.report;
    if (r) {
      const tg = S.targets || {};
      const sm = tg.staticMargin || {};
      const smCls = r.staticMargin >= (sm.min ?? 0.05) && r.staticMargin <= (sm.max ?? 0.25) ? 'good' : 'bad';
      out.push(h('div', { class: 'panel' },
        h('div', { class: 'panel-title' }, 'Simulator model of this document'),
        h('div', { class: 'kv-list' },
          kv('Mass', `${fmt(r.mass, 3)} kg`),
          kv('CG (datum, FRD)', `${mm1(r.cg[0] * 1000)}, ${mm1(r.cg[1] * 1000)}, ${mm1(r.cg[2] * 1000)} mm`),
          kv('CG', `${fmt(r.cgMacPct, 1)} % MAC${Number.isFinite(tg.cgMacPctTarget) ? ` (target ${fmt(tg.cgMacPctTarget, 1)} %)` : ''}`),
          kv('Static margin', `${fmt(r.staticMargin * 100, 1)} % MAC (${fmt((sm.min ?? 0.05) * 100, 0)}–${fmt((sm.max ?? 0.25) * 100, 0)} %)`, smCls),
          kv('Neutral point x', `${mm1(r.neutralPoint * 1000)} mm (datum)`),
          kv('T/W static', `${fmt(r.TW, 2)} (balanced ${fmt(r.TWbalanced, 2)})`),
          kv('Hover thrust imbalance', `${fmt(r.thrustImbalance * 100, 0)} % of the mean`),
          r.packaging ? kv('Packaging', r.packaging.ok ? 'ok' : r.packaging.issues.join('; '), r.packaging.ok ? 'good' : 'bad') : null),
        h('table', { class: 'data-table mini bv-rotors' },
          h('thead', {}, h('tr', {}, h('th', {}, 'Rotor'), h('th', {}, 'Hover N'), h('th', {}, '% static'), h('th', {}, 'Throttle'))),
          h('tbody', {}, r.rotors.map((ro) => h('tr', {}, h('td', {}, ro.name), h('td', {}, fmt(ro.hoverThrust, 1)), h('td', {}, ro.hoverThrustFrac == null ? '—' : fmt(ro.hoverThrustFrac * 100, 0)), h('td', {}, ro.hoverThrottle == null ? '—' : fmt(ro.hoverThrottle * 100, 0) + ' %'))))),
        h('p', { class: 'muted small' }, `Rebuilt from the document with apply mode "${S.applyMode === 'all' ? 'whole design' : 'changed groups'}". Throttle: static-line estimate.`)));
    } else if (S.buildErr) out.push(h('div', { class: 'panel' }, h('div', { class: 'panel-title' }, 'Simulator model'), h('p', { class: 'bad small' }, S.buildErr)));
    // inertia about the CG
    if (com && M > 0) {
      const I = B.inertiaTensor(parts, com).map((row) => row.map((v) => v * 1e-9));
      const ev = B.eigSym(I);
      const cell = (v) => h('td', { class: 'mono' }, fmt(v, 4));
      out.push(h('div', { class: 'panel' },
        h('div', { class: 'panel-title' }, 'Inertia about the CG (kg·m², document axes)'),
        h('table', { class: 'data-table mini bv-inertia' }, h('tbody', {}, I.map((row, i) => h('tr', {}, h('th', {}, 'xyz'[i]), row.map(cell))))),
        h('div', { class: 'kv-list' }, kv('Principal moments', ev.map((v) => fmt(v, 4)).join(' · ')),
          r ? kv('Simulator (body FRD)', `Ixx ${fmt(r.inertia[0][0], 4)} · Iyy ${fmt(r.inertia[1][1], 4)} · Izz ${fmt(r.inertia[2][2], 4)} · Ixz ${fmt(r.inertia[0][2], 4)}`) : null),
        h('p', { class: 'muted small' }, 'Products with one flipped axis (xy, xz) change sign between the document (z up) and the simulator body frame (z down).')));
      const br = B.breakdown(parts, 'group');
      out.push(h('div', { class: 'panel' }, h('div', { class: 'panel-title' }, 'Mass breakdown by group'),
        h('div', { class: 'bv-bars' }, br.map((b) => h('div', { class: 'bv-bar-row' }, h('span', { class: 'bv-bar-k' }, b.key), h('span', { class: 'bv-bar-t' }, h('i', { style: { width: `${(b.share * 100).toFixed(1)}%` } })), h('span', { class: 'bv-bar-v mono' }, `${fmt(b.mass, 0)} g · ${fmt(b.share * 100, 1)} %`))))));
    }
    return out;
  }

  // ---- Optimize
  function optComponents() {
    const follow = S.applyMode === 'auto';
    return S.doc.components.filter((p) => p.on && p.mass > 0).map((p) => ({ name: p.id, mass: p.mass / 1000, pos: B.docToSim(S.doc, p.pos), follow: follow && locked(p) }));
  }
  function optTarget() {
    const o = S.opt;
    let tgt = null;
    if (o.target === 'sim' && S.targets) tgt = S.targets.cgTarget.slice();
    else if (o.target === 'dronecom') tgt = B.docToSim(S.doc, B.targetPoint(S.doc));
    else if (o.target === 'custom') tgt = B.docToSim(S.doc, [o.cx, o.cy, o.cz]);
    if (!tgt) return null;
    return [tgt[0], o.holdY ? tgt[1] : null, o.holdZ ? tgt[2] : null];
  }
  function runOpt() {
    const tgt = optTarget();
    if (!tgt) { P.toast('No target: the simulator model is not built yet', 'warn'); return; }
    const mov = S.doc.components.filter((p) => p.on && p.mass > 0 && !locked(p) && p.opt.axes.some(Boolean));
    if (!mov.length) { P.toast('Mark at least one part as movable (or press "Typical movable parts")', 'warn'); return; }
    const o = S.doc.sky3?.origin || [0, 0, 0];
    const BIG = 1e4;
    const movable = mov.map((p) => {
      const min = [NaN, NaN, NaN], max = [NaN, NaN, NaN];
      for (let k = 0; k < 3; k++) {
        if (!p.opt.axes[k]) continue;
        const lo = p.opt.min[k] ?? -BIG, hi = p.opt.max[k] ?? BIG;
        const a = k === 0 ? (lo - o[0]) / 1000 : -(hi - o[k]) / 1000, b = k === 0 ? (hi - o[0]) / 1000 : -(lo - o[k]) / 1000;
        min[k] = a; max[k] = b;
      }
      return { name: p.id, min, max };
    });
    const weights = Object.fromEntries(mov.map((p) => [p.id, p.opt.cost]));
    try {
      const r = optimizePlacement(optComponents(), { movable, targetCg: tgt, weights, fixedMass: true });
      // reached = residual below 0.1 mm on every solved axis (feasibleAxes also flags round-off on an axis nothing can move)
      S.opt.result = { ...r, tgt, reached: r.residual.every((v) => Math.abs(v) < 1e-4) };
      S.preview = { kind: 'opt', moves: Object.entries(r.positions).map(([id, pos]) => ({ id, pos: B.simToDoc(S.doc, pos) })) };
    } catch (e) { P.toast(`Optimizer: ${e.message}`, 'error'); S.opt.result = null; }
    renderPane(); updateMarkers();
  }
  function applyOpt() {
    const r = S.opt.result;
    if (!r) return;
    for (const [id, pos] of Object.entries(r.positions)) { const p = part(id); if (p) p.pos = B.simToDoc(S.doc, pos).map(B.r2); }
    S.preview = null;
    commit();
    P.toast('Optimizer moves applied to the document (Apply to simulator to fly them)', 'success');
  }
  function typicalMovable() {
    for (const p of S.doc.components) {
      if (locked(p) || !p.on) continue;
      const r = p.role || guessRole(p.name);
      if (['battery', 'payload', 'avionics'].includes(r) || ['battery', 'payload', 'avionics'].includes(p.group)) {
        p.opt.axes = [true, false, false];
        p.opt.min = [B.r2(p.pos[0] - 60), null, null];
        p.opt.max = [B.r2(p.pos[0] + 60), null, null];
      }
    }
    commit();
  }
  function paneOpt() {
    const o = S.opt;
    const tsel = h('select', { class: 'mini-select' }, h('option', { value: 'sim' }, 'simulator CG target (static margin)'), h('option', { value: 'dronecom' }, 'drone-com target (Mass & CG tab)'), h('option', { value: 'custom' }, 'custom point'));
    tsel.value = o.target;
    tsel.addEventListener('change', () => { o.target = tsel.value; renderPane(); });
    const chk = (key, label) => { const c = h('input', { type: 'checkbox', checked: o[key] }); c.addEventListener('change', () => { o[key] = c.checked; }); return h('label', { class: 'small' }, c, ` ${label}`); };
    const tgt = optTarget();
    const rows = S.doc.components.filter((p) => p.on && p.mass > 0 && !locked(p)).sort((a, b) => b.mass - a.mass);
    const cell = (p, k, key) => {
      const el = h('input', { type: 'number', step: '1', class: 'bv-num tiny', value: p.opt[key][k] ?? '', placeholder: '∞', title: `${key} ${'xyz'[k]} (mm, absolute)`, disabled: !p.opt.axes[k] });
      el.addEventListener('change', () => { const v = el.value === '' ? null : Number(el.value); p.opt[key][k] = Number.isFinite(v) ? v : null; commit(); });
      el.addEventListener('keydown', (e) => e.stopPropagation());
      return el;
    };
    const out = [h('div', { class: 'panel' },
      h('div', { class: 'panel-title' }, 'Target'),
      h('div', { class: 'bv-form' }, h('label', {}, 'CG target'), tsel,
        ...(o.target === 'custom' ? [h('label', {}, 'Point (mm)'), h('div', { class: 'bv-tri' }, ['cx', 'cy', 'cz'].map((a) => numIn(o[a], (v) => { o[a] = v; }, { step: '1' })))] : [])),
      h('div', { class: 'btn-row' }, h('span', { class: 'muted small' }, 'Solve x, and also:'), chk('holdY', 'y'), chk('holdZ', 'z')),
      tgt ? h('p', { class: 'muted small' }, `Target (datum, FRD): x ${mm1(tgt[0] * 1000)} mm${tgt[1] != null ? `, y ${mm1(tgt[1] * 1000)}` : ''}${tgt[2] != null ? `, z ${mm1(tgt[2] * 1000)}` : ''}${o.target === 'sim' && S.targets ? ` (static margin ${fmt(S.targets.staticMargin.target * 100, 0)} % MAC)` : ''}`) : null),
    h('div', { class: 'panel' },
      h('div', { class: 'panel-title' }, 'Movable parts', h('span', { class: 'grow' }), h('button', { class: 'btn small', onclick: () => typicalMovable(), title: 'Battery, payload and avionics: x ± 60 mm' }, 'Typical movable parts')),
      h('div', { class: 'bv-opt-scroll' }, h('table', { class: 'data-table mini bv-opt' },
        h('thead', {}, h('tr', {}, h('th', {}, 'Part'), h('th', {}, 'x'), h('th', {}, 'y'), h('th', {}, 'z'), h('th', {}, 'limits (mm, absolute)'), h('th', {}, 'cost'))),
        h('tbody', {}, rows.map((p) => h('tr', { class: p.opt.axes.some(Boolean) ? 'on' : '' },
          h('td', { title: p.name }, p.name),
          [0, 1, 2].map((k) => { const c = h('input', { type: 'checkbox', checked: p.opt.axes[k], 'aria-label': `${p.name} may move along ${'xyz'[k]}` }); c.addEventListener('change', () => { p.opt.axes[k] = c.checked; commit(); }); return h('td', {}, c); }),
          h('td', {}, p.opt.axes.some(Boolean) ? [0, 1, 2].filter((k) => p.opt.axes[k]).map((k) => h('div', { class: 'bv-lim' }, h('span', { class: 'muted' }, 'xyz'[k]), cell(p, k, 'min'), '…', cell(p, k, 'max'))) : h('span', { class: 'muted small' }, 'fixed')),
          p.opt.axes.some(Boolean) ? h('td', {}, numIn(p.opt.cost, (v) => { p.opt.cost = Math.max(0.01, v); commit(); }, { step: '0.1', cls: 'tiny' })) : h('td', {})))))),
      h('p', { class: 'muted small' }, 'Minimises Σ cost·Δ² subject to the CG landing on the target and each part\'s limits (exact; drone-com\'s method, analysis/suggest.js). Parts are not checked for collisions: look at the preview.'),
      h('div', { class: 'btn-row' }, h('button', { class: 'btn small primary', onclick: () => runOpt() }, 'Solve'))),
    ];
    const r = o.result;
    if (r) {
      out.push(h('div', { class: 'panel' },
        h('div', { class: 'panel-title' }, 'Result', h('span', { class: `pill ${r.reached ? 'pass' : 'warn'}` }, r.reached ? 'reached' : 'limits hit')),
        h('table', { class: 'data-table mini' }, h('thead', {}, h('tr', {}, h('th', {}, 'Part'), h('th', {}, 'Δx'), h('th', {}, 'Δy'), h('th', {}, 'Δz'), h('th', {}, 'mm (document)'))),
          h('tbody', {}, r.moves.length ? r.moves.map((mv) => { const d = [mv.delta[0] * 1000, -mv.delta[1] * 1000, -mv.delta[2] * 1000]; return h('tr', {}, h('td', {}, part(mv.name)?.name || mv.name), d.map((v) => h('td', { class: 'mono' }, mm1(v))), h('td', {})); }) : [h('tr', {}, h('td', { colspan: 5, class: 'muted' }, 'No move needed'))])),
        h('div', { class: 'kv-list' }, kv('CG after (datum)', `${mm1(r.cg[0] * 1000)}, ${mm1(r.cg[1] * 1000)}, ${mm1(r.cg[2] * 1000)} mm`), kv('Residual', r.residual.map((v) => mm1(v * 1000)).join(', ') + ' mm')),
        h('div', { class: 'btn-row' },
          h('button', { class: 'btn small', onclick: () => { S.preview = S.preview ? null : { kind: 'opt', moves: Object.entries(r.positions).map(([id, pos]) => ({ id, pos: B.simToDoc(S.doc, pos) })) }; updateMarkers(); } }, 'Toggle preview'),
          h('button', { class: 'btn small primary', onclick: () => applyOpt(), disabled: !r.moves.length }, 'Apply to document'))));
    }
    return out;
  }

  // ---- Suggestions
  async function runSuggest({ useFlight = true } = {}) {
    const model = ctx.getModel();
    if (!model) return;
    S.suggNote = 'Analysing…';
    renderPane();
    await tick();
    let trim = null;
    try { trim = trimHover(makeTrimContext(model, ctx.getEnv())); } catch (e) { console.warn('build view: trim failed', e); }
    const fl = useFlight ? ctx.getFlight() : null;
    try {
      S.sugg = suggestChanges(model, { trim, summary: fl ? fl.summary : null, log: fl ? fl.log : null });
      S.suggNote = `${model.name || model.id}: ${fl ? `hover trim + ${fl.type} flight` : 'hover trim and mass model (no flight of this design yet: fly a mission for the flight, power, thermal and loads checks)'}`;
    } catch (e) { S.sugg = []; S.suggNote = `Suggestions failed: ${e.message}`; }
    S.suggFor = JSON.stringify(ctx.getParams());
    renderPane();
  }
  function changeText(c) {
    if (!c || c.kind === 'note') return '';
    const moves = c.moves || (c.kind === 'move' ? [c] : []);
    if (moves.length) return moves.map((m) => `${m.component || m.name}: ${m.delta ? m.delta.map((v) => `${v >= 0 ? '+' : ''}${(v * 1000).toFixed(0)}`).join(', ') + ' mm (FRD)' : ''}${m.from != null && m.to != null ? ` (${m.param} ${m.from} → ${m.to})` : ''}`).join('; ');
    const p = c.params ? Object.entries(c.params).map(([k, v]) => `${k} = ${JSON.stringify(v)}`).join(', ') : '';
    return `${c.component ? c.component + ': ' : ''}${c.param || ''}${c.from != null ? ` ${JSON.stringify(c.from)}` : ''}${c.to != null ? ` → ${JSON.stringify(c.to)}` : ''}${p ? ` (${p})` : ''}`;
  }
  function applicable(c) {
    if (!c) return false;
    if (c.kind === 'move') return (c.moves || [c]).every((m) => genParam(m) || S.doc.components.some((p) => p.name === (m.component || m.name)));
    if (c.kind === 'param' || c.kind === 'mass') return isDesignParam(c);
    return false;
  }
  function previewSugg(s) {
    const c = s.change;
    if (c.kind === 'move') {
      const moves = (c.moves || [c]).map((m) => {
        const p = S.doc.components.find((q) => q.name === (m.component || m.name));
        if (!p || !m.delta) return null;
        return { id: p.id, pos: [p.pos[0] + m.delta[0] * 1000, p.pos[1] - m.delta[1] * 1000, p.pos[2] - m.delta[2] * 1000] };
      }).filter(Boolean);
      S.preview = { kind: 'sugg', id: s.id, moves };
    } else {
      try {
        const m2 = ctx.buildVehicle(applyChange(ctx.getParams(), c));
        const rep = massReport(m2);
        S.preview = { kind: 'sugg', id: s.id, moves: [], text: `mass ${fmt(rep.mass, 3)} kg · CG ${fmt(rep.cgMacPct, 1)} % MAC · SM ${fmt(rep.staticMargin * 100, 1)} % · T/W ${fmt(rep.TW, 2)}${rep.packaging && !rep.packaging.ok ? ' · packaging: ' + rep.packaging.issues.join('; ') : ''}`, cg: B.simToDoc(S.doc, rep.cg) };
      } catch (e) { S.preview = { kind: 'sugg', id: s.id, moves: [], text: `rebuild failed: ${e.message}` }; }
    }
    renderPane(); updateMarkers();
  }
  function applySugg(s) {
    const c = s.change;
    const before = clone(ctx.getParams());
    // a generated item (param such as battery.x) moves through the design parameters while the document has no edits;
    // CAD parts (parts.items[i].pos) and anything else move in the document, which is then applied
    const viaDoc = c.kind === 'move' && (S.dirty || !(c.moves || [c]).every(genParam));
    if (viaDoc) {
      const doc0 = clone(S.doc);
      for (const m of c.moves || [c]) B.applyMove(S.doc, { component: m.component || m.name, delta: m.delta });
      let next;
      try { next = paramsForDoc(); ctx.buildVehicle(next); } catch (e) { S.doc = doc0; P.toast(`Cannot apply: ${e.message}`, 'error'); return; }
      ctx.applyParams(next, 'Build view suggestion');
      S.srcKey = JSON.stringify(ctx.getParams());
      hist.push(snap({ pb: before, pa: clone(ctx.getParams()) }));
      S.dirty = false;
      S.preview = null;
      refreshAll(); schedulePreview(0);
      P.toast(`Applied "${s.title}" (document + simulator; Ctrl+Z undoes it)`, 'success', 4000);
    } else {
      let next;
      try { next = applyChange(before, c); ctx.buildVehicle(next); } catch (e) { P.toast(`Cannot apply: ${e.message}`, 'error'); return; }
      ctx.applyParams(next, 'Build view suggestion');
      // the document follows the new design; the history entry restores the parameters on undo
      const params = ctx.getParams();
      ensureBase();
      const doc = params.parts && params.parts.droneCom ? B.normDoc(params.parts.droneCom) : B.docFromModel(ctx.getModel(), exportDroneCom);
      doc.name = S.doc.name;
      S.doc = doc;
      S.srcKey = JSON.stringify(params);
      hist.push(snap({ pb: before, pa: clone(params) }));
      S.dirty = false;
      S.preview = null;
      refreshAll(); schedulePreview(0);
      P.toast(`Applied "${s.title}" to the design (Ctrl+Z undoes it)`, 'success', 4000);
    }
    runSuggest({ useFlight: false });
  }
  function evidenceList(ev) {
    if (!ev || typeof ev !== 'object') return null;
    const val = (v) => (v == null ? '—' : typeof v === 'number' ? String(+v.toPrecision(4)) : Array.isArray(v) ? v.map((x) => (typeof x === 'number' ? +x.toPrecision(4) : JSON.stringify(x))).join(', ') : typeof v === 'object' ? Object.entries(v).map(([k, x]) => `${k} ${typeof x === 'number' ? +x.toPrecision(3) : JSON.stringify(x)}`).join(' · ') : String(v));
    return h('dl', { class: 'bv-ev' }, Object.entries(ev).flatMap(([k, v]) => [h('dt', {}, k), h('dd', {}, val(v))]));
  }
  function paneSugg() {
    const fl = ctx.getFlight();
    const out = [h('div', { class: 'panel' },
      h('div', { class: 'panel-title' }, 'Configuration suggestions'),
      h('p', { class: 'small' }, 'Checks of the simulator\'s current design against the targets (static margin, hover thrust balance, flight, power, endurance, thermal, loads, avionics mounting). Each item gives the evidence and options; it does not rank designs. The choice is the team\'s.'),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn small primary', onclick: () => runSuggest({ useFlight: true }) }, fl ? `Analyse (trim + last ${fl.type} flight)` : 'Analyse (trim)'),
        S.dirty ? h('span', { class: 'muted small' }, 'The document has unapplied edits: suggestions use the simulator design.') : null),
      S.suggNote ? h('p', { class: 'muted small' }, S.suggNote) : null)];
    if (S.sugg && S.suggFor && S.suggFor !== JSON.stringify(ctx.getParams())) out.push(h('p', { class: 'muted small bv-stale' }, 'The design changed since this analysis: press Analyse again.'));
    if (S.sugg && !S.sugg.length) out.push(h('p', { class: 'muted small' }, 'No findings.'));
    for (const s of S.sugg || []) {
      const c = s.change || {};
      const ex = s.expected;
      const can = applicable(c);
      const ct = changeText(c);
      const note = !can && c.kind !== 'note' && c.param ? (/^[A-Z0-9_]+$/.test(c.param) ? 'PX4 parameter: set it in the autopilot (copy below).' : /^thermal\./.test(c.param) ? 'Simulator thermal option (not a design parameter): see the Autonomy view\'s thermal toggle.' : c.kind === 'swap' ? 'A different part (swap): not a parameter change.' : '') : c.kind === 'swap' ? 'A different part (swap): not a parameter change.' : '';
      const pv = S.preview && S.preview.kind === 'sugg' && S.preview.id === s.id ? S.preview : null;
      out.push(h('div', { class: `panel bv-sg sev-${s.severity}`, 'data-sid': s.id },
        h('div', { class: 'bv-sg-head' }, h('span', { class: `pill ${s.severity === 'critical' ? 'fail' : s.severity === 'warn' ? 'warn' : 'na'}` }, s.severity), h('span', { class: 'muted small' }, s.area), h('b', {}, s.title)),
        h('p', { class: 'small' }, s.detail),
        ct ? h('div', { class: 'small mono bv-sg-change' }, ct) : null,
        ex ? h('div', { class: 'small' }, h('span', { class: `badge ${ex.verified ? 'badge-best' : 'badge-mod'}` }, ex.verified ? 'rebuilt and checked' : 'first-order estimate'), ' ',
          Object.entries(ex).filter(([k]) => k !== 'verified').map(([k, v]) => `${k} ${typeof v === 'number' ? +v.toPrecision(4) : Array.isArray(v) ? v.map((x) => (typeof x === 'number' ? +x.toPrecision(4) : x)).join(', ') : v}`).join(' · ')) : null,
        h('details', {}, h('summary', { class: 'small muted' }, 'Evidence'), evidenceList(s.evidence)),
        note ? h('p', { class: 'muted small' }, note) : null,
        pv && pv.text ? h('p', { class: 'small bv-pv' }, 'Preview: ', pv.text) : null,
        h('div', { class: 'btn-row' },
          can ? h('button', { class: 'btn small', onclick: () => { if (pv) { S.preview = null; renderPane(); updateMarkers(); } else previewSugg(s); } }, pv ? 'Hide preview' : 'Preview') : null,
          can ? h('button', { class: 'btn small primary', onclick: () => applySugg(s) }, 'Apply') : null,
          c.param && /^[A-Z0-9_]+$/.test(c.param) ? h('button', { class: 'btn small', onclick: () => copyText(`${c.param}_X ${c.to[0]}\n${c.param}_Y ${c.to[1]}\n${c.param}_Z ${c.to[2]}\n`) }, 'Copy PX4 values') : null)));
    }
    return out;
  }
  function copyText(t) {
    const done = () => P.toast('Copied', 'success', 1500);
    try { navigator.clipboard.writeText(t).then(done, () => P.showExportPanel('px4-params.txt', t)); } catch { P.showExportPanel('px4-params.txt', t); }
  }

  // ---- Files
  function configs() { const c = P.store.get('buildConfigs', null); return c && typeof c === 'object' ? c : S.mem; }
  function saveConfigs(c) { S.mem = c; P.store.set('buildConfigs', c); }
  function paneFiles() {
    const nm = h('input', { class: 'bv-txt', placeholder: 'Configuration name', value: S.doc.name });
    nm.addEventListener('keydown', (e) => e.stopPropagation());
    const cf = configs();
    const names = Object.keys(cf).sort();
    const stem = (S.doc.name || 'design').replace(/[^\w.-]+/g, '_');
    return [
      h('div', { class: 'panel' }, h('div', { class: 'panel-title' }, 'Saved configurations'),
        h('div', { class: 'btn-row' }, nm, h('button', { class: 'btn small', onclick: () => { const n = nm.value.trim(); if (!n) return; const c = configs(); c[n] = { doc: S.doc, savedAt: new Date().toISOString() }; saveConfigs(c); P.toast(`Saved "${n}"`, 'success', 1500); renderPane(); } }, 'Save')),
        names.length ? h('table', { class: 'data-table mini' }, h('tbody', {}, names.map((n) => h('tr', {}, h('td', {}, n), h('td', { class: 'muted small' }, (cf[n].savedAt || '').slice(0, 16).replace('T', ' ')),
          h('td', {}, h('button', { class: 'btn small', onclick: () => { setDoc(B.normDoc(cf[n].doc)); P.toast(`Loaded "${n}"`, 'info', 1500); } }, 'Load'), ' ',
            h('button', { class: 'btn small', onclick: () => { const c = configs(); delete c[n]; saveConfigs(c); renderPane(); } }, 'Delete')))))) : h('p', { class: 'muted small' }, 'None yet. Saved in this browser.')),
      h('div', { class: 'panel' }, h('div', { class: 'panel-title' }, 'Import'),
        h('div', { class: 'btn-row' }, h('button', { class: 'btn small primary', onclick: () => pickFile() }, 'Import file…')),
        h('p', { class: 'small muted' }, 'STL / OBJ (any CAD tool, Fusion 360 included): exact mass properties per object, then units, up axis, mass or density and role in a dialog. drone-com JSON (drone-com and its Fusion 360 script export this), a bare parts array, sky3-parts JSON and CSV. A full design JSON loads as a design. Drop files anywhere on the page.')),
      h('div', { class: 'panel' }, h('div', { class: 'panel-title' }, 'Export'),
        h('div', { class: 'btn-row' },
          h('button', { class: 'btn small', onclick: () => P.downloadText(`${stem}.drone-com.json`, JSON.stringify(exportDoc(), null, 2), 'application/json') }, 'drone-com JSON'),
          h('button', { class: 'btn small', onclick: () => P.downloadText(`${stem}.csv`, B.toCsv(S.doc), 'text/csv') }, 'CSV'),
          h('button', { class: 'btn small', title: 'params.parts of the current apply mode: for node scripts/parts.js and node scripts/px4-sitl.js run … --parts <file>', onclick: () => exportSky3() }, 'sky3-parts JSON')),
        h('p', { class: 'small muted' }, 'drone-com JSON opens in drone-com; sky3-parts is what the command-line tools read (--parts).')),
      h('div', { class: 'panel' }, h('div', { class: 'panel-title' }, 'Document'),
        h('div', { class: 'btn-row' },
          h('button', { class: 'btn small', onclick: () => initFromSim(), title: 'Discard edits and load the simulator design' }, 'Reload from simulator'),
          h('button', { class: 'btn small', onclick: () => initFromSim({ generated: true }), title: 'Start from the generated mass model (without CAD parts)' }, 'Start from generated design'),
          h('button', { class: 'btn small', disabled: !ctx.getParams().parts, onclick: () => removeCad(), title: 'Delete params.parts from the design' }, 'Remove CAD parts from the design'))),
    ];
  }
  function exportDoc() { const d = clone(S.doc); d.units = { length: 'mm', mass: 'g' }; return d; }
  function exportSky3() {
    const p = paramsForDoc();
    if (!p.parts) { P.toast('The document matches the generated design: nothing to export as parts', 'info'); return; }
    const { droneCom, ...parts } = p.parts;
    P.downloadText(`${(S.doc.name || 'design').replace(/[^\w.-]+/g, '_')}.sky3-parts.json`, JSON.stringify({ format: 'sky3-parts', ...parts }, null, 2), 'application/json');
  }

  // ---------------------------------------------------------------------------------------- part actions
  function select(id) {
    S.sel = id;
    renderList(); renderEditor(); attachGizmo(); updateMarkers();
    const row = listEl.querySelector(`[data-id="${id}"]`);
    row?.scrollIntoView({ block: 'nearest' });
  }
  function addPart() {
    const { com } = B.massProps(S.doc.components);
    const p = B.normPart({ name: `Part ${S.doc.components.length + 1}`, mass: 50, pos: com ? com.map(B.r2) : [0, 0, 0], size: [40, 30, 20] }, S.doc.components.length);
    S.doc.components.push(p);
    S.sel = p.id;
    commit();
    attachGizmo();
  }
  function mirrorSel() {
    const p = selPart();
    if (!p || locked(p)) return;
    const q = B.mirrorPart(p);
    if (S.meshGeo.has(p.id)) S.meshGeo.set(q.id, mirrorGeometry(S.meshGeo.get(p.id)));
    S.doc.components.push(q);
    S.sel = q.id;
    commit();
    attachGizmo();
  }
  function deleteSel() {
    const p = selPart();
    if (!p) return;
    S.doc.components = S.doc.components.filter((q) => q.id !== p.id);
    S.sel = null;
    commit();
    attachGizmo();
  }
  function setMode(m) {
    S.mode = m;
    segMove.classList.toggle('active', m === 'translate');
    segRot.classList.toggle('active', m === 'rotate');
    three?.tc.setMode(m);
    invalidate();
  }
  function applySnap() {
    if (!three) return;
    three.tc.setTranslationSnap(S.snap || null);
    three.tc.setRotationSnap(S.rsnap ? S.rsnap * D2R : null);
  }

  // ---------------------------------------------------------------------------------------- 3-D view
  const GEO = {};
  function initThree() {
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    canvasHost.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0b1018);
    const camera = new THREE.PerspectiveCamera(42, 1, 5, 80000);
    camera.up.set(0, 0, 1);
    camera.position.set(-1500, -1700, 1000);
    const hemi = new THREE.HemisphereLight(0xdfe8f5, 0x1a2230, 1.1);
    hemi.position.set(0, 0, 1);
    scene.add(hemi);
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(800, -1200, 2500);
    scene.add(sun);
    const grid = new THREE.GridHelper(4000, 40, 0x2a3646, 0x18202c);
    grid.rotation.x = Math.PI / 2;
    scene.add(grid);
    const axes = new THREE.AxesHelper(120);
    scene.add(axes);
    const partsGroup = new THREE.Group();
    scene.add(partsGroup);
    const markers = new THREE.Group();
    scene.add(markers);
    const ghosts = new THREE.Group();
    scene.add(ghosts);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = false;
    controls.addEventListener('change', invalidate);
    const tc = new TransformControls(camera, renderer.domElement);
    tc.setSize(0.8);
    tc.addEventListener('change', invalidate);
    let rot0 = null, inertia0 = null;
    tc.addEventListener('dragging-changed', (e) => {
      controls.enabled = !e.value;
      const p = selPart();
      if (e.value && p) { rot0 = p.rot.slice(); inertia0 = p.inertia ? clone(p.inertia) : null; }
      if (!e.value) commit();
    });
    tc.addEventListener('objectChange', () => {
      const p = selPart();
      const o = tc.object;
      if (!p || !o) return;
      p.pos = [o.position.x, o.position.y, o.position.z].map(B.r2);
      p.rot = [o.rotation.x, o.rotation.y, o.rotation.z].map((v) => +(v / D2R).toFixed(3) + 0);
      if (inertia0 && rot0) p.inertia = B.rotateTensor({ ...p, inertia: inertia0 }, rot0);
      liveDuringDrag();
    });
    scene.add(tc);
    GEO.box = new THREE.BoxGeometry(1, 1, 1);
    GEO.cylinder = new THREE.CylinderGeometry(0.5, 0.5, 1, 28).rotateX(Math.PI / 2);
    GEO.sphere = new THREE.SphereGeometry(0.5, 24, 16);
    three = { renderer, scene, camera, controls, tc, grid, axes, partsGroup, markers, ghosts, objs: new Map(), raycaster: new THREE.Raycaster() };
    applySnap();
    setMode(S.mode);
    // drag on a plane: capture phase on the host, so this runs before OrbitControls / TransformControls on the canvas
    canvasHost.addEventListener('pointerdown', onPointerDown, true);
    canvasHost.addEventListener('pointermove', onPointerMove);
    canvasHost.addEventListener('pointerup', onPointerUp);
    canvasHost.addEventListener('pointercancel', onPointerUp);
    if (typeof ResizeObserver !== 'undefined') new ResizeObserver(() => resize()).observe(canvasHost);
    resize();
    syncObjects();
    fit();
  }
  let renderQueued = false;
  function invalidate() {
    if (renderQueued || !three) return;
    renderQueued = true;
    requestAnimationFrame(() => { renderQueued = false; if (S.active && three) three.renderer.render(three.scene, three.camera); });
  }
  function resize() {
    if (!three) return;
    const w = Math.max(50, canvasHost.clientWidth), hh = Math.max(50, canvasHost.clientHeight);
    three.renderer.setSize(w, hh, false);
    three.renderer.domElement.style.width = '100%'; three.renderer.domElement.style.height = '100%';
    three.camera.aspect = w / hh;
    three.camera.updateProjectionMatrix();
    invalidate();
  }
  function makeMaterial(p, ghost = false) {
    const op = ghost ? 0.35 : p.on ? p.opacity : 0.14;
    return new THREE.MeshStandardMaterial({ color: ghost ? 0x7dd3fc : p.color, roughness: 0.65, metalness: 0.05, transparent: op < 1, opacity: op, depthWrite: op >= 1 });
  }
  function partMesh(p, ghost = false) {
    const geo = S.meshGeo.get(p.id);
    const mesh = new THREE.Mesh(geo || GEO[p.shape] || GEO.box, makeMaterial(p, ghost));
    if (!geo) mesh.scale.set(p.size[0], p.size[1], p.size[2]);
    mesh.userData.id = p.id;
    return mesh;
  }
  function syncObjects() {
    if (!three || !S.doc) return;
    const keep = new Set();
    for (const p of S.doc.components) {
      keep.add(p.id);
      const sig = JSON.stringify([p.shape, p.size, p.color, p.opacity, p.on, S.meshGeo.has(p.id)]);
      let o = three.objs.get(p.id);
      if (!o || o.sig !== sig) {
        if (o) { three.partsGroup.remove(o.g); o.mesh.material.dispose(); }
        const g = new THREE.Group();
        const mesh = partMesh(p);
        g.add(mesh);
        g.userData.id = p.id;
        three.partsGroup.add(g);
        o = { g, mesh, sig };
        three.objs.set(p.id, o);
      }
      o.g.position.set(p.pos[0], p.pos[1], p.pos[2]);
      o.g.rotation.set(p.rot[0] * D2R, p.rot[1] * D2R, p.rot[2] * D2R, 'XYZ');
      o.g.visible = p.on || S.showOff;
      o.mesh.material.emissive?.setHex(p.id === S.sel ? 0x1d4ed8 : 0x000000);
    }
    for (const [id, o] of three.objs) if (!keep.has(id)) { three.partsGroup.remove(o.g); o.mesh.material.dispose(); three.objs.delete(id); }
    const box = new THREE.Box3().setFromObject(three.partsGroup);
    if (!box.isEmpty()) { three.grid.position.set((box.min.x + box.max.x) / 2, (box.min.y + box.max.y) / 2, box.min.z - 5); }
    const o = S.doc.sky3?.origin || [0, 0, 0];
    three.axes.position.set(o[0], o[1], o[2]);
    attachGizmo();
    invalidate();
  }
  function attachGizmo() {
    if (!three) return;
    const p = selPart();
    const o = p && !locked(p) ? three.objs.get(p.id) : null;
    if (o) { if (three.tc.object !== o.g) three.tc.attach(o.g); } else three.tc.detach();
    for (const [id, ob] of three.objs) ob.mesh.material.emissive?.setHex(id === S.sel ? 0x1d4ed8 : 0x000000);
    invalidate();
  }
  function sceneSize() {
    const box = new THREE.Box3().setFromObject(three.partsGroup);
    return box.isEmpty() ? 1000 : box.getSize(new THREE.Vector3()).length();
  }
  function line(a, b, color) {
    const g = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(...a), new THREE.Vector3(...b)]);
    return new THREE.Line(g, new THREE.LineBasicMaterial({ color, depthTest: false, transparent: true }));
  }
  function marker(pos, color, r, kind = 'sphere') {
    const geo = kind === 'oct' ? new THREE.OctahedronGeometry(r) : kind === 'ring' ? new THREE.TorusGeometry(r, r * 0.18, 8, 32) : new THREE.SphereGeometry(r, 18, 12);
    const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.95, wireframe: kind === 'oct' }));
    m.position.set(...pos);
    m.renderOrder = 10;
    return m;
  }
  function clearGroup(g) {
    for (const c of [...g.children]) { g.remove(c); c.traverse?.((x) => { x.geometry?.dispose?.(); x.material?.dispose?.(); }); }
  }
  function updateMarkers() {
    if (!three || !S.doc) return;
    clearGroup(three.markers); clearGroup(three.ghosts);
    const size = sceneSize();
    const r = Math.max(6, size * 0.012);
    const gz = three.grid.position.z;
    const { com } = B.massProps(S.doc.components);
    if (com) {
      const m = new THREE.Group();
      m.add(marker(com, 0xfacc15, r));
      for (let k = 0; k < 3; k++) { const a = com.slice(), b = com.slice(); a[k] -= r * 3; b[k] += r * 3; m.add(line(a, b, 0xfacc15)); }
      m.add(line(com, [com[0], com[1], gz], 0xfacc15));
      const ring = marker([com[0], com[1], gz], 0xfacc15, r * 1.3, 'ring');
      m.add(ring);
      three.markers.add(m);
    }
    const t = B.targetPoint(S.doc);
    three.markers.add(marker(t, 0x22c55e, r * 1.1, 'oct'));
    if (S.report && S.targets) {
      const ct = B.simToDoc(S.doc, S.targets.cgTarget);
      three.markers.add(marker(ct, 0x38bdf8, r * 0.9, 'oct'));
      if (com) {
        const np = [S.report.neutralPoint * 1000 + (S.doc.sky3?.origin?.[0] || 0), S.doc.sky3?.origin?.[1] || 0, com[2]];
        three.markers.add(marker(np, 0xd946ef, r * 0.9, 'oct'));
        three.markers.add(line([np[0], np[1], gz], [np[0], np[1], com[2]], 0xd946ef));
      }
    }
    if (S.preview) {
      const moved = new Map((S.preview.moves || []).map((m) => [m.id, m.pos]));
      for (const [id, pos] of moved) {
        const p = part(id);
        if (!p) continue;
        const g = new THREE.Group();
        g.add(partMesh(p, true));
        g.position.set(...pos);
        g.rotation.set(p.rot[0] * D2R, p.rot[1] * D2R, p.rot[2] * D2R, 'XYZ');
        three.ghosts.add(g);
        three.ghosts.add(line(p.pos, pos, 0x7dd3fc));
      }
      let cg2 = S.preview.cg || null;
      if (!cg2 && moved.size) {
        const parts2 = S.doc.components.map((p) => (moved.has(p.id) ? { ...p, pos: moved.get(p.id) } : p));
        cg2 = B.massProps(parts2).com;
      }
      if (cg2) three.ghosts.add(marker(cg2, 0x7dd3fc, r * 0.8));
    }
    invalidate();
  }
  function fit() {
    if (!three) return;
    const box = new THREE.Box3().setFromObject(three.partsGroup);
    if (box.isEmpty()) return;
    const c = box.getCenter(new THREE.Vector3());
    const d = Math.max(300, box.getSize(new THREE.Vector3()).length());
    const dir = new THREE.Vector3().subVectors(three.camera.position, three.controls.target).normalize();
    if (dir.lengthSq() < 0.5) dir.set(-0.6, -0.65, 0.45).normalize();
    three.controls.target.copy(c);
    three.camera.position.copy(c).addScaledVector(dir, d * 0.95);
    three.camera.near = d / 200; three.camera.far = d * 50;
    three.camera.updateProjectionMatrix();
    three.controls.update();
    invalidate();
  }
  function mirrorGeometry(geo) {
    const g = geo.clone();
    const a = g.getAttribute('position');
    for (let i = 0; i < a.count; i++) a.setY(i, -a.getY(i));
    // flip the winding so the faces stay outward
    for (let i = 0; i < a.count; i += 3) { const y = [a.getX(i + 1), a.getY(i + 1), a.getZ(i + 1)]; a.setXYZ(i + 1, a.getX(i + 2), a.getY(i + 2), a.getZ(i + 2)); a.setXYZ(i + 2, ...y); }
    g.computeVertexNormals();
    return g;
  }

  // drag a part on the horizontal plane through its centre (Shift: the vertical plane facing the camera)
  let drag = null;
  function pointerNdc(e) {
    const r = three.renderer.domElement.getBoundingClientRect();
    return new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  }
  function onPointerDown(e) {
    if (!three || e.button !== 0 || three.tc.axis) return;
    three.raycaster.setFromCamera(pointerNdc(e), three.camera);
    const hits = three.raycaster.intersectObjects([...three.objs.values()].filter((o) => o.g.visible).map((o) => o.mesh), false);
    const hit = hits.find((x) => part(x.object.userData.id)?.on) || hits[0];
    drag = { x0: e.clientX, y0: e.clientY, id: null, moved: false };
    if (!hit) return;
    const p = part(hit.object.userData.id);
    if (!p) return;
    if (S.sel !== p.id) select(p.id);
    if (locked(p)) return;
    const n = e.shiftKey ? new THREE.Vector3().subVectors(three.camera.position, hit.point).setZ(0).normalize() : new THREE.Vector3(0, 0, 1);
    if (n.lengthSq() < 0.5) n.set(1, 0, 0);
    drag.id = p.id;
    drag.vertical = e.shiftKey;
    drag.plane = new THREE.Plane().setFromNormalAndCoplanarPoint(n, hit.point);
    drag.offset = new THREE.Vector3(p.pos[0], p.pos[1], p.pos[2]).sub(hit.point);
    drag.start = p.pos.slice();
    three.controls.enabled = false;
    canvasHost.setPointerCapture?.(e.pointerId);
    e.stopPropagation();
  }
  function onPointerMove(e) {
    if (!drag || !drag.id || !three) return;
    const p = part(drag.id);
    if (!p) return;
    three.raycaster.setFromCamera(pointerNdc(e), three.camera);
    const pt = new THREE.Vector3();
    if (!three.raycaster.ray.intersectPlane(drag.plane, pt)) return;
    pt.add(drag.offset);
    const sn = (v) => (S.snap ? Math.round(v / S.snap) * S.snap : B.r2(v));
    if (drag.vertical) p.pos = [drag.start[0], drag.start[1], sn(pt.z)];
    else p.pos = [sn(pt.x), sn(pt.y), drag.start[2]];
    drag.moved = true;
    const o = three.objs.get(p.id);
    o?.g.position.set(...p.pos);
    liveDuringDrag();
  }
  function onPointerUp(e) {
    if (!drag) return;
    const d = drag;
    drag = null;
    if (three) three.controls.enabled = true;
    canvasHost.releasePointerCapture?.(e.pointerId);
    if (d.id && d.moved) commit();
    else if (!d.id && Math.hypot(e.clientX - d.x0, e.clientY - d.y0) < 4 && !three?.tc.dragging && !three?.tc.axis) { S.sel = null; renderList(); renderEditor(); attachGizmo(); }
  }
  let dragTimer = 0;
  function liveDuringDrag() {
    renderLive();
    updateMarkers();
    const now = performance.now();
    if (now - dragTimer > 250) { dragTimer = now; schedulePreview(0); }
    const p = selPart();
    if (p) for (const inp of editorEl.querySelectorAll('.bv-tri')[0]?.querySelectorAll('input') || []) { const k = [...inp.parentNode.children].indexOf(inp); inp.value = String(p.pos[k]); }
  }

  // ---------------------------------------------------------------------------------------- import
  function pickFile() {
    const inp = h('input', { type: 'file', accept: '.stl,.obj,.json,.csv,.txt', multiple: true, style: { display: 'none' } });
    inp.addEventListener('change', async () => { const fs = [...(inp.files || [])]; inp.remove(); for (const f of fs) await importFile(f); });
    document.body.appendChild(inp);
    inp.click();
  }
  function setBusy(msg) { busy.hidden = !msg; busy.textContent = msg || ''; }
  async function importFile(file) {
    const kind = B.fileKind(file.name);
    try {
      if (kind === 'stl' || kind === 'obj') return await importMesh(file);
      if (kind === 'csv') return importCsv(file.name, await file.text());
      if (kind === 'json') return importJson(file.name, JSON.parse(await file.text()));
      P.toast(`${file.name}: unknown file type (STL, OBJ, JSON or CSV)`, 'warn');
    } catch (e) { setBusy(null); P.toast(`${file.name}: ${e.message}`, 'error', 6000); console.error(e); }
    return null;
  }
  function importJson(name, j) {
    const cls = B.classifyJson(j);
    if (cls === 'design') { ctx.importDesign(j); return 'design'; }
    if (cls === 'map' || cls === 'run') { ctx.toAutonomy(name, j); return cls; }
    let comps;
    let origin = [0, 0, 0];
    if (cls === 'sky3-parts') { comps = B.partsFromSky3(j, S.doc.sky3?.origin || [0, 0, 0]); origin = S.doc.sky3?.origin || [0, 0, 0]; }
    else if (cls === 'drone-com' || cls === 'parts') {
      const d = B.normDoc(j);
      comps = d.components;
      origin = (j.sky3 && Array.isArray(j.sky3.origin) && j.sky3.origin.length === 3) ? j.sky3.origin.map(Number) : [0, 0, 0];
      if (cls === 'drone-com') return partsDialog(name, comps, { origin, doc: d, wholeDoc: true });
    } else throw new Error('not a drone-com document, parts array, sky3-parts, design, mission map or PX4 run');
    return partsDialog(name, comps.map((p, i) => B.normPart(p, i)), { origin });
  }
  function importCsv(name, text) {
    return partsDialog(name, B.csvToParts(text).map((p, i) => B.normPart(p, i)), { origin: [0, 0, 0], csv: text });
  }
  function overlay(title, body, actions) {
    const acts = h('div', { class: 'btn-row bv-dialog-actions' });
    const ov = h('div', { class: 'overlay bv-overlay' }, h('div', { class: 'bv-dialog', role: 'dialog', 'aria-modal': 'true', 'aria-label': title },
      h('header', { class: 'gallery-head' }, h('h2', {}, title), h('button', { class: 'btn icon', 'aria-label': 'Close', onclick: () => ov.remove() }, '✕')),
      h('div', { class: 'bv-dialog-body' }, body), acts));
    acts.append(...actions(ov));
    ov.addEventListener('keydown', (e) => { e.stopPropagation(); if (e.key === 'Escape') ov.remove(); });
    document.body.appendChild(ov);
    return ov;
  }
  function groupSelect(def = '') {
    const gs = S.base ? B.docGroups(S.base) : B.docGroups(S.doc);
    const sel = h('select', { class: 'mini-select' }, h('option', { value: '' }, '(none: add)'), gs.map((g) => h('option', { value: g }, g)));
    sel.value = gs.includes(def) ? def : '';
    return sel;
  }
  /** Parts from JSON / CSV: replace the document or add the parts (positions moved from the file's origin to the document's). */
  function partsDialog(name, comps, { origin = [0, 0, 0], doc = null, wholeDoc = false, csv = null } = {}) {
    return new Promise((resolve) => {
      const mode = h('select', { class: 'mini-select' }, h('option', { value: 'add' }, 'add the parts'), h('option', { value: 'replace' }, 'replace the document'));
      mode.value = wholeDoc && comps.length > 8 ? 'replace' : 'add';
      const org = origin.slice();
      const units = h('select', { class: 'mini-select' }, ['mm', 'cm', 'm', 'in'].map((u) => h('option', { value: u }, u)));
      const rep = groupSelect();
      const M = comps.filter((p) => p.on).reduce((a, p) => a + p.mass, 0);
      const ov = overlay(`Import ${name}`, [
        h('p', { class: 'small' }, `${comps.length} parts, ${fmt(M, 1)} g.`),
        h('div', { class: 'bv-form' },
          h('label', {}, 'Mode'), mode,
          h('label', {}, 'Sim datum in the file (mm)'), h('div', { class: 'bv-tri' }, [0, 1, 2].map((k) => numIn(org[k], (v) => { org[k] = v; }, { step: '1' }))),
          ...(csv ? [h('label', {}, 'CSV length unit'), units] : []),
          h('label', {}, 'Replaces generated group'), rep),
        h('p', { class: 'muted small' }, 'Added parts with a group the generator has (battery, avionics, …) replace that group on Apply when it changed. "Replaces generated group" switches the document\'s parts of that group off and puts the new parts in it.'),
      ], (o) => [h('button', { class: 'btn', onclick: () => { o.remove(); resolve(null); } }, 'Cancel'), h('button', { class: 'btn primary', onclick: () => {
        let list = comps;
        if (csv && units.value !== 'mm') { const k = { cm: 10, m: 1000, in: 25.4 }[units.value]; list = B.csvToParts(csv, k).map((p, i) => B.normPart(p, i)); }
        const o0 = S.doc.sky3?.origin || [0, 0, 0];
        const shift = [0, 1, 2].map((k) => o0[k] - org[k]);
        list = list.map((p) => ({ ...p, pos: p.pos.map((v, k) => B.r2(v + shift[k])) }));
        if (mode.value === 'replace') {
          const d = doc ? clone(doc) : B.normDoc({ name, components: [] });
          d.components = list;
          d.sky3 = { ...(d.sky3 || {}), origin: o0 };
          d.name = d.name || name;
          setDoc(d);
        } else {
          if (rep.value) { for (const p of S.doc.components) if (p.group === rep.value) p.on = false; for (const p of list) p.group = rep.value; }
          S.doc.components.push(...list);
          commit();
        }
        o.remove();
        fit();
        P.toast(`Imported ${list.length} parts from ${name}: press Apply to simulator, then fly`, 'success', 4000);
        resolve(list.length);
      } }, 'Import')]);
      ov.querySelector('.bv-dialog .btn.primary')?.focus();
    });
  }
  /** STL / OBJ: parse, mass properties and display decimation in separate macrotasks, then the dialog. */
  async function importMesh(file) {
    setBusy(`Reading ${file.name}…`);
    await tick();
    const buf = await file.arrayBuffer();
    setBusy(`Parsing ${file.name} (${(buf.byteLength / 1048576).toFixed(1)} MB)…`);
    await tick();
    const parsed = parseMesh(buf, file.name);
    const objs = [];
    for (const [i, ob] of parsed.objects.entries()) {
      setBusy(`Mass properties ${i + 1}/${parsed.objects.length}: ${ob.name} (${ob.triCount.toLocaleString()} triangles)…`);
      await tick();
      const props = meshMassProps(ob.positions);
      objs.push({ ...ob, props, file: file.name });
    }
    for (const [i, ob] of objs.entries()) {
      setBusy(`Display mesh ${i + 1}/${objs.length}…`);
      await tick();
      ob.display = decimateForDisplay(ob.positions, Math.max(500, Math.floor(DISPLAY_TRIS / objs.length)));
    }
    setBusy(null);
    return meshDialog(file.name, parsed.format, objs);
  }
  function meshDialog(fileName, format, objs) {
    return new Promise((resolve) => {
      const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
      for (const o of objs) if (o.props.triCount) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], o.props.bbox.min[k]); hi[k] = Math.max(hi[k], o.props.bbox.max[k]); }
      const ext = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]);
      const g = guessUnits(ext);
      const units = h('select', { class: 'mini-select' }, ['mm', 'cm', 'm', 'in'].map((u) => h('option', { value: u }, u)));
      units.value = g.units;
      const up = h('select', { class: 'mini-select' }, h('option', { value: 'z' }, 'Z up'), h('option', { value: 'y' }, 'Y up'));
      const place = h('select', { class: 'mini-select' }, h('option', { value: 'centroid' }, 'centre of mass at the offset'), h('option', { value: 'cad' }, 'CAD coordinates (CAD origin = sim datum) + offset'));
      place.value = objs.length > 1 ? 'cad' : 'centroid';
      const { com } = B.massProps(S.doc.components);
      const off = objs.length > 1 ? [0, 0, 0] : (com || [0, 0, 0]).map((v) => Math.round(v));
      const dens = { v: 1250 };
      const roleOf = (n) => guessRole(n);
      // default: add the parts; replacing a generated group (switching its parts off) or the whole design is the user's choice
      const rep = groupSelect('');
      const mode = h('select', { class: 'mini-select', title: 'Add the mesh to the design, or let it replace every mass the simulator generated' },
        h('option', { value: 'add' }, 'add to the design'), h('option', { value: 'replace' }, 'replace everything in the simulator'));
      const modeHint = h('p', { class: 'muted small', hidden: true },
        'Replace everything: every part that did not come from a mesh is switched off (switch any back on in the parts list, e.g. the battery or motors if the mesh is only the airframe) and Apply switches to "whole design (*)", so the simulator uses only these masses; the generated wiring allowance is dropped. Wing, rotor and tail geometry for the aerodynamics still come from the design parameters. Place the mesh so the CAD origin lands on the sim datum (front wing-root quarter chord) with the offset. A single body is taken as uniform density: for a realistic CG and inertia export the bodies separately (several STLs, or one OBJ with several objects) and enter weighed masses.');
      const syncMode = () => {
        const r = mode.value === 'replace';
        rep.disabled = r; modeHint.hidden = !r;
        if (r && place.value !== 'cad') { place.value = 'cad'; for (let k = 0; k < 3; k++) { off[k] = 0; offIns[k].value = '0'; } }
      };
      mode.addEventListener('change', syncMode);
      const rows = objs.map((o) => {
        const mIn = h('input', { type: 'number', step: '0.1', min: '0', class: 'bv-num', placeholder: 'from density' });
        mIn.addEventListener('keydown', (e) => e.stopPropagation());
        const rSel = h('select', { class: 'mini-select' }, ROLES.map((r) => h('option', { value: r }, r)));
        rSel.value = ROLES.includes(roleOf(o.name)) ? roleOf(o.name) : 'structure';
        return { o, mIn, rSel };
      });
      const offIns = [0, 1, 2].map((k) => numIn(off[k], (v) => { off[k] = v; }, { step: '1' }));
      const info = h('p', { class: 'small' });
      const updInfo = () => {
        const s = { mm: 1, cm: 10, m: 1000, in: 25.4 }[units.value];
        info.textContent = `${format.toUpperCase()}, ${objs.length} object${objs.length > 1 ? 's' : ''}, ${objs.reduce((a, o) => a + o.triCount, 0).toLocaleString()} triangles; extent ${(ext * s).toFixed(1)} mm in ${units.value} (guess: ${g.reason}).`;
      };
      units.addEventListener('change', updInfo);
      updInfo();
      const ov = overlay(`Import mesh: ${fileName}`, [info,
        h('div', { class: 'bv-form' },
          h('label', {}, 'Units'), units, h('label', {}, 'Up axis'), up, h('label', {}, 'Placement'), place,
          h('label', {}, 'Offset (mm)'), h('div', { class: 'bv-tri' }, offIns),
          h('label', {}, 'Density (kg/m³)'), numIn(dens.v, (v) => { dens.v = Math.max(1, v); }, { step: '10', title: 'Used when no mass is entered (solid PLA ≈ 1240; printed parts with infill weigh less: weigh them)' }),
          h('label', {}, 'Mode'), mode,
          h('label', {}, 'Replaces generated group'), rep),
        modeHint,
        h('table', { class: 'data-table mini' }, h('thead', {}, h('tr', {}, h('th', {}, 'Object'), h('th', {}, 'Triangles'), h('th', {}, 'Model'), h('th', {}, 'Mass (g)'), h('th', {}, 'Role'))),
          h('tbody', {}, rows.map(({ o, mIn, rSel }) => h('tr', {}, h('td', {}, o.name), h('td', {}, o.triCount.toLocaleString()), h('td', { title: o.props.warnings.join('\n') }, o.props.closed ? 'solid' : 'shell (open mesh)'), h('td', {}, mIn), h('td', {}, rSel))))),
        h('p', { class: 'muted small' }, 'Mass: the weighed value when entered, else density × volume (open meshes: area × 2 mm wall). The inertia tensor comes from the mesh. The 3-D view draws at most 20 000 triangles.'),
      ], (ov2) => [h('button', { class: 'btn', onclick: () => { ov2.remove(); resolve(null); } }, 'Cancel'), h('button', { class: 'btn primary', onclick: () => {
        const masses = {};
        for (const r of rows) if (r.mIn.value !== '' && Number.isFinite(+r.mIn.value)) masses[r.o.name] = +r.mIn.value;
        let res;
        try { res = meshToParts(objs, { units: units.value, upAxis: up.value, masses, density: dens.v, file: fileName }); } catch (e) { P.toast(e.message, 'error'); return; }
        const shift = place.value === 'cad' ? off.slice() : off.map((v, k) => v - res.cg[k]);
        B.shiftParts(res.parts, shift);
        const added = [];
        res.parts.forEach((pp, i) => {
          const o = objs.find((x) => x.name === pp.name) || objs[i];
          const r = rows.find((x) => x.o === o);
          const np = B.normPart({ ...pp, role: r ? r.rSel.value : pp.role, color: '#9aa7b8', ...(rep.value ? { group: rep.value } : {}) }, S.doc.components.length + i);
          // display triangles in the part frame: same units / axes as meshToParts, minus the centroid (before the shift)
          const c0 = pp.pos.map((v, k) => v - shift[k]);
          const geo = new THREE.BufferGeometry();
          geo.setAttribute('position', new THREE.BufferAttribute(B.meshLocalPositions(o.display, { units: units.value, upAxis: up.value, center: c0 }), 3));
          geo.computeVertexNormals();
          S.meshGeo.set(np.id, geo);
          added.push(np);
        });
        const replaceAll = mode.value === 'replace';
        if (replaceAll) B.switchOffNonMesh(S.doc);
        else if (rep.value) for (const p of S.doc.components) if (p.group === rep.value) p.on = false;
        S.doc.components.push(...added);
        S.sel = added[0]?.id || S.sel;
        if (replaceAll && S.applyMode !== 'all') { S.applyMode = 'all'; applySel.value = 'all'; }
        commit();
        if (replaceAll) { renderState(); schedulePreview(0); }
        ov2.remove();
        fit();
        for (const w of res.warnings.filter((x) => !/units not given/.test(x)).slice(0, 3)) P.toast(w, 'warn', 6000);
        P.toast(replaceAll
          ? `Imported ${added.length} mesh part${added.length > 1 ? 's' : ''} (${fmt(res.totalMass, 1)} g) replacing the generated design (apply mode: whole design): check the mass and CG, then Apply to simulator`
          : `Imported ${added.length} mesh part${added.length > 1 ? 's' : ''} (${fmt(res.totalMass, 1)} g): press Apply to simulator, then fly`, 'success', 5500);
        resolve(added.length);
      } }, 'Import')]);
      ov.querySelector('.bv-dialog .btn.primary')?.focus();
    });
  }

  // ---------------------------------------------------------------------------------------- keyboard
  document.addEventListener('keydown', (e) => {
    if (!S.active || !S.doc) return;
    const t = e.target;
    if (t && (t.tagName === 'INPUT' || t.tagName === 'SELECT' || t.tagName === 'TEXTAREA' || t.isContentEditable)) return;
    if (document.querySelector('.overlay:not([hidden])')) return;
    const k = e.key.toLowerCase();
    if ((e.ctrlKey || e.metaKey) && k === 'z') { e.preventDefault(); if (e.shiftKey) redo(); else undo(); return; }
    if ((e.ctrlKey || e.metaKey) && k === 'y') { e.preventDefault(); redo(); return; }
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    if (k === 'w') setMode('translate');
    else if (k === 'e') setMode('rotate');
    else if (k === 'f') fit();
    else if (k === 'd') mirrorSel();
    else if (e.key === 'Delete' || e.key === 'Backspace') { e.preventDefault(); deleteSel(); }
    else if (e.key === 'Escape') { S.sel = null; S.preview = null; renderList(); renderEditor(); attachGizmo(); updateMarkers(); }
  });

  // ---------------------------------------------------------------------------------------- lifecycle
  function show() {
    S.active = true;
    root.hidden = false;
    if (!S.doc) initFromSim();
    else if (JSON.stringify(ctx.getParams()) !== S.srcKey && !S.dirty) initFromSim();
    else renderState();
    if (!three) initThree(); else { resize(); syncObjects(); updateMarkers(); }
    setTab(S.tab);
  }
  function hide() { S.active = false; }

  return {
    show, hide, resize, importFile, apply, fit, select, runSuggest, undo, redo,
    get doc() { return S.doc; }, get report() { return S.report; }, get suggestions() { return S.sugg; }, get dirty() { return S.dirty; }, get applyMode() { return S.applyMode; },
    /** Smoke test / console: move a part by name or id (mm, document frame) as a numeric edit would. */
    movePart(nameOrId, d) {
      const p = S.doc.components.find((q) => q.id === nameOrId || q.name === nameOrId);
      if (!p) return false;
      p.pos = p.pos.map((v, k) => B.r2(v + (d[k] || 0)));
      commit();
      return true;
    },
    /** Smoke test: screen point (client px) of a part's centre, for a real drag. */
    screenPoint(nameOrId) {
      const p = S.doc.components.find((q) => q.id === nameOrId || q.name === nameOrId);
      if (!p || !three) return null;
      const v = new THREE.Vector3(...p.pos).project(three.camera);
      const r = three.renderer.domElement.getBoundingClientRect();
      return { x: r.left + ((v.x + 1) / 2) * r.width, y: r.top + ((1 - v.y) / 2) * r.height };
    },
    liveText: () => liveEl.textContent,
  };
}
