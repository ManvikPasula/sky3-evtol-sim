// DOM panels of the Sky 3-1 simulator UI (browser only).
//
//   h(tag, attrs, ...children)                          tiny element factory
//   createPresetGallery(el, presets, { onSelect })      full preset cards (summary, pros/cons, examples, badge)
//   presetCard(preset, { current, onSelect })           one card element
//   createParamEditor(el, { schema, onChange, onImport }) schema-driven form (SPEC §3.2 PARAM_SCHEMA)
//   createDerivedPanel(el)                              live derived metrics from model.derived + mass breakdown
//   createEnvironmentPanel(el, { env, onChange })       temperature, elevation, wind, turbulence, gust
//   createMissionPanel(el, { mission, types, onChange })mission type + parameters
//   createReadouts(el)                                  live telemetry tiles
//   createPhaseTable(el)                                phase / energy table (rows from format.createPhaseAccumulator)
//   createEventLog(el)                                  incremental simulator events log
//   createChartDock(el, { onTab })                      tabbed strip charts fed with TelemetryFrames
//   downloadText(name, text, mime), pickTextFile(accept), toast(msg, level)
//
// Units: the simulator and the params are SI. Telemetry frames (src/sim/simulator.js _frame) carry
// angles in degrees and vz up-positive; the panels display them as such. Schema entries whose unit
// is rad / rad/s are edited in degrees (format.unitConversion) and written back in SI.
// Atmosphere numbers in the environment panel come from core/atmosphere.js (ISA with a temperature
// offset, SPEC §1.3); density altitude uses the ISA troposphere inverse
//   h_ρ = (T0/L)·(1 − (ρ/ρ0)^(1/(g/(R L) − 1))),  T0 = 288.15 K, L = 0.0065 K/m, g/(R L) = 5.2559.

import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { G0 } from '../core/math.js';
import {
  fmt, fmtSigned, fmtPower, fmtMass, fmtTime, fmtLoading, fmtHeading, fmtPercent, DASH, escapeHtml,
  unitConversion, decimalsForStep, roundToStep, getPath, setPath, humanizeKey, describeEvent, modeName,
} from './format.js';
import { createStripChart, phaseColor, PHASE_COLORS } from './plots.js';
import { criterionInfo } from './placementUi.js';

// ------------------------------------------------------------------------------------------
// DOM helpers

export function h(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v == null || v === false) continue;
    if (k === 'class') el.className = v;
    else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v);
    else if (k === 'dataset') Object.assign(el.dataset, v);
    else if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2).toLowerCase(), v);
    else if (k === 'html') el.innerHTML = v;
    else if (v === true) el.setAttribute(k, '');
    else el.setAttribute(k, String(v));
  }
  for (const c of children.flat(Infinity)) {
    if (c == null || c === false) continue;
    el.appendChild(c instanceof Node ? c : document.createTextNode(String(c)));
  }
  return el;
}

/** Set textContent only when it changed (avoids needless layout/paint at 10–20 Hz). */
function setText(el, s) { if (el.textContent !== s) el.textContent = s; }

const store = {
  get(k, d) { try { const v = localStorage.getItem(`sky3:${k}`); return v == null ? d : JSON.parse(v); } catch { return d; } },
  set(k, v) { try { localStorage.setItem(`sky3:${k}`, JSON.stringify(v)); } catch { /* private mode */ } },
};
export { store };

export function downloadText(filename, text, mime = 'text/plain') {
  // hosted builds (bundle.js --artifact) run in a sandbox that blocks downloads: show the text to copy instead
  if (globalThis.__SKY3_EXPORT_PANEL__) return showExportPanel(filename, text);
  const blob = new Blob([text], { type: `${mime};charset=utf-8` });
  const url = URL.createObjectURL(blob);
  const a = h('a', { href: url, download: filename });
  document.body.appendChild(a);
  a.click();
  setTimeout(() => { URL.revokeObjectURL(url); a.remove(); }, 1000);
}

/** Export fallback for sandboxed pages: an overlay with the text, a Copy button and Close (Esc). */
export function showExportPanel(filename, text) {
  document.querySelector('.export-overlay')?.remove();
  const status = h('span', { class: 'export-status', role: 'status' }, '');
  const area = h('textarea', { class: 'export-text', readonly: true, spellcheck: 'false', 'aria-label': `Contents of ${filename}` });
  area.value = text;
  const close = () => { overlay.remove(); document.removeEventListener('keydown', onKey, true); };
  const onKey = (e) => { if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); close(); } };
  const copy = async () => {
    try { await navigator.clipboard.writeText(text); status.textContent = 'Copied to the clipboard.'; }
    catch { area.focus(); area.select(); status.textContent = 'Copy blocked here: the text is selected, press Ctrl+C (Cmd+C on a Mac).'; }
  };
  const lines = text.split('\n').length;
  const overlay = h('div', { class: 'export-overlay', onclick: (e) => { if (e.target === overlay) close(); } },
    h('div', { class: 'export-panel', role: 'dialog', 'aria-modal': 'true', 'aria-label': `Export ${filename}` },
      h('div', { class: 'export-head' },
        h('strong', {}, filename),
        h('span', { class: 'muted' }, ` ${lines.toLocaleString()} lines, ${(text.length / 1024).toFixed(0)} KB`)),
      h('p', { class: 'muted' }, 'Downloads are blocked on this hosted page. Copy the text and paste it into a file with this name, or open dist/sky3-evtol-sim.html from the repository to download directly.'),
      area,
      h('div', { class: 'export-actions' },
        h('button', { class: 'btn primary', onclick: copy }, 'Copy'),
        h('button', { class: 'btn', onclick: close }, 'Close'),
        status)));
  document.body.appendChild(overlay);
  document.addEventListener('keydown', onKey, true);
  overlay.querySelector('.btn.primary').focus();
}

export function pickTextFile(accept = '.json,application/json') {
  return new Promise((resolve, reject) => {
    const inp = h('input', { type: 'file', accept, style: { display: 'none' } });
    inp.addEventListener('change', () => {
      const f = inp.files && inp.files[0];
      inp.remove();
      if (!f) return reject(new Error('no file'));
      f.text().then(resolve, reject);
    });
    document.body.appendChild(inp);
    inp.click();
  });
}

let toastHost = null;
export function toast(msg, level = 'info', ms = 3500) {
  if (!toastHost) { toastHost = h('div', { class: 'toast-host', role: 'status', 'aria-live': 'polite' }); document.body.appendChild(toastHost); }
  const t = h('div', { class: `toast toast-${level}` }, msg);
  toastHost.appendChild(t);
  requestAnimationFrame(() => t.classList.add('show'));
  setTimeout(() => { t.classList.remove('show'); setTimeout(() => t.remove(), 300); }, ms);
}

// ------------------------------------------------------------------------------------------
// Presets

const ACTUATOR_HINT = {
  'tilt-2p2': '4 motors · 2 tilt servos', osprey: '2 motors · 2 tilt nacelles', quadplane: '5 motors · no tilt',
  'tilt-tri': '3 motors · 3 tilt servos', 'tailsitter-quad': '4 motors · body pitch-over', 'tiltwing-tandem': '4 motors · 2 wing pivots',
  'tilt-quad': '4 motors · 4 tilt servos',
};

export function presetCard(p, { current = false, onSelect } = {}) {
  const list = (items, cls) => (items && items.length ? h('ul', { class: cls }, items.map((x) => h('li', {}, x))) : null);
  return h('article', { class: `preset-card${current ? ' current' : ''}${p.recommended ? ' recommended' : ''}`, tabindex: 0, dataset: { id: p.id },
    onclick: () => onSelect && onSelect(p.id),
    onkeydown: (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); onSelect && onSelect(p.id); } } },
  h('header', {},
    h('div', { class: 'preset-title' }, h('span', { class: 'preset-name' }, p.name || p.id),
      p.recommended ? h('span', { class: 'badge badge-rec', title: "Team's main design: the configuration with the lowest reference-mission energy in the configuration trade study (docs/TRADE_STUDY.md). Its motor-placement variants are compared separately (docs/MOTOR_PLACEMENT_STUDY.md). The final choice is the team's: see the Analysis tab for other weightings." }, 'Recommended') : null,
      current ? h('span', { class: 'badge badge-cur' }, 'Loaded') : null),
    h('div', { class: 'preset-meta' }, `${p.vtolType || ''}${ACTUATOR_HINT[p.config || p.id] ? ' · ' + ACTUATOR_HINT[p.config || p.id] : ''}`)),
  p.summary ? h('p', { class: 'preset-summary' }, p.summary) : null,
  h('div', { class: 'proscons' },
    h('div', {}, h('div', { class: 'pc-head pros' }, 'Pros'), list(p.pros, 'pros')),
    h('div', {}, h('div', { class: 'pc-head cons' }, 'Cons'), list(p.cons, 'cons'))),
  p.examples && p.examples.length ? h('div', { class: 'preset-examples' }, h('span', { class: 'muted' }, 'Examples: '), p.examples.join(', ')) : null);
}

/** Criterion badge of a motor-placement design (P / M / P+M / — for the reference). */
export function criterionBadge(c) {
  const info = criterionInfo(c);
  return h('span', { class: `badge badge-crit crit-${info.cls}`, title: info.title }, c === '—' ? 'ref' : c);
}

/**
 * One placement card (gallery section "tilt-2p2 motor placements"): top-view thumbnail from the builder geometry,
 * name, criterion badge, one-line why. card = placementUi card; thumb = SVG string or null; meta = short text.
 */
export function placementCard(card, { current = false, thumb = null, meta = '', onSelect } = {}) {
  const pick = () => onSelect && onSelect(card.id);
  return h('article', { class: `placement-card${current ? ' current' : ''}`, tabindex: 0, dataset: { placement: card.id },
    onclick: pick, onkeydown: (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); pick(); } } },
  h('div', { class: 'pl-thumb', 'aria-hidden': 'true', html: thumb || '' }),
  h('div', { class: 'pl-body' },
    h('div', { class: 'pl-title' }, h('span', { class: 'pl-name' }, card.name), criterionBadge(card.criterion), current ? h('span', { class: 'badge badge-cur' }, 'Loaded') : null),
    h('p', { class: 'pl-why' }, card.why),
    meta ? h('div', { class: 'pl-meta muted' }, meta) : null));
}

export function createPresetGallery(overlay, presets, { onSelect } = {}) {
  const grid = h('div', { class: 'gallery-grid' });
  const plGrid = h('div', { class: 'placement-grid' });
  const plHead = h('div', { class: 'gallery-sub' },
    h('h3', {}, 'tilt-2p2 motor placements'),
    h('p', { class: 'muted' }, 'The reference and the 10 variants of the motor-placement study (docs/placement-study/PLAN.md). Each loads its full parameter set as an editable starting point. P = chosen for flight / aerodynamic performance, M = for manufacturing, P+M = both. Top views are drawn from the builder geometry (hover pose; blue = tilting rotors, amber = fixed lift rotors, dashed = pusher).'));
  const plSection = h('section', { class: 'gallery-placements', hidden: true }, plHead, plGrid);
  let placements = null; // { cards, thumb(id), meta(id), onSelect(id) }
  const close = () => { overlay.hidden = true; };
  const panel = h('div', { class: 'gallery-panel', role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Configuration presets' },
    h('header', { class: 'gallery-head' },
      h('div', {}, h('h2', {}, 'Configuration presets'), h('p', { class: 'muted' }, 'Seven VTOL architectures sized for the Sky 3-1 requirements (2.4 m class, 1.5 kg payload, ≥ 45 min). Pick one to load it into the simulator; edit any parameter afterwards.')),
      h('button', { class: 'btn icon', title: 'Close (Esc)', 'aria-label': 'Close', onclick: close }, '✕')),
    grid, plSection);
  overlay.replaceChildren(panel);
  overlay.addEventListener('click', (e) => { if (e.target === overlay) close(); });
  overlay.addEventListener('keydown', (e) => { if (e.key === 'Escape') close(); });
  function renderPlacements(currentPlacement) {
    plSection.hidden = !placements || !placements.cards?.length;
    if (plSection.hidden) { plGrid.replaceChildren(); return; }
    plGrid.replaceChildren(...placements.cards.map((c) => {
      let thumb = null, meta = '';
      try { thumb = placements.thumb ? placements.thumb(c.id) : null; } catch { thumb = null; }
      try { meta = placements.meta ? placements.meta(c.id) : ''; } catch { meta = ''; }
      return placementCard(c, { current: c.id === currentPlacement, thumb, meta, onSelect: (id) => { close(); placements.onSelect && placements.onSelect(id); } });
    }));
  }
  return {
    /** currentId: preset id; currentPlacement: placement id of the loaded tilt-2p2 design (or null). */
    open(currentId, currentPlacement = null) {
      grid.replaceChildren(...presets.map((p) => presetCard(p, { current: p.id === currentId && !currentPlacement, onSelect: (id) => { close(); onSelect && onSelect(id); } })));
      renderPlacements(currentId === (placements?.base ?? 'tilt-2p2') ? currentPlacement : null);
      overlay.hidden = false;
      panel.scrollTop = 0;
      (panel.querySelector('.current') || grid.firstChild)?.focus({ preventScroll: true });
    },
    /** Scroll the placement section into view (opened from the placement panel). */
    showPlacements() { plSection.scrollIntoView?.({ block: 'start' }); plSection.querySelector('.current, .placement-card')?.focus({ preventScroll: true }); },
    close,
    setPresets(list) { presets = list; },
    setPlacements(p) { placements = p; },
  };
}

/**
 * The "Motor placement" panel of the Vehicle tab (tilt-2p2 only, PLAN §6): selector, the design's criterion badge, its
 * one-line why and summary, a top view of the CURRENT (possibly edited) model, the modified marker, "Reset to placement",
 * the list of all designs and the study-settings note.
 *   createPlacementPanel(el, { onSelect(id|null), onReset(), onCompare(), onBrowse() })
 *   .update({ api, preset, placement, modified (count), thumb (SVG string) })
 */
export function createPlacementPanel(el, { onSelect, onReset, onCompare, onBrowse } = {}) {
  const sel = h('select', { class: 'select placement-select-side', id: 'placement-select-side', 'aria-label': 'Motor placement' });
  sel.addEventListener('change', () => onSelect && onSelect(sel.value || null));
  const head = h('div', { class: 'pl-head' });
  const thumb = h('div', { class: 'pl-thumb-cur', 'aria-hidden': 'true' });
  const info = h('div', { class: 'pl-info' });
  const modBadge = h('span', { class: 'badge badge-mod', hidden: true, title: 'Parameters differ from the loaded placement (see the highlighted rows in Parameters)' }, 'modified');
  const resetBtn = h('button', { class: 'btn small', title: 'Restore every parameter of the loaded placement', onclick: () => onReset && onReset() }, '↺ Reset to placement');
  const compareBtn = h('button', { class: 'btn small', title: 'Open the Analysis tab with the 11 placement designs in the trade study', onclick: () => onCompare && onCompare() }, 'Compare placements');
  const browseBtn = h('button', { class: 'btn small', title: 'Placement cards with top views', onclick: () => onBrowse && onBrowse() }, 'Cards');
  const list = h('div', { class: 'pl-list', role: 'listbox', 'aria-label': 'Motor placement designs' });
  const more = h('details', { class: 'pl-more' }, h('summary', {}, 'All 11 designs'), list);
  const note = h('p', { class: 'pl-note muted small' });
  const facts = h('div', { class: 'pl-facts muted small' });
  el.replaceChildren(
    h('div', { class: 'panel-title' }, 'Motor placement', h('span', { class: 'grow' }), modBadge),
    sel, h('div', { class: 'pl-cur' }, thumb, h('div', { class: 'pl-side' }, info, facts)), head,
    h('div', { class: 'btn-row pl-actions' }, resetBtn, compareBtn, browseBtn), more, note);
  let lastKey = null;
  return {
    update({ api, preset, placement = null, modified = 0, thumb: svg = null, facts: factText = '' } = {}) {
      const show = !!api && preset === api.base;
      el.hidden = !show;
      if (!show) return;
      const key = `${placement}`;
      if (key !== lastKey || !sel.options.length) {
        lastKey = key;
        sel.replaceChildren(...placementOptions(api).map((o) => (o.group
          ? h('optgroup', { label: o.group }, o.options.map((x) => h('option', { value: x.value, title: x.title || '' }, x.label)))
          : h('option', { value: o.value, title: o.title || '' }, o.label))));
        sel.value = placement || '';
        const c = placement ? api.card(placement) : null;
        if (c) {
          info.replaceChildren(
            h('div', { class: 'pl-title' }, h('span', { class: 'pl-name' }, c.id === 'ref' ? 'Reference' : c.name), criterionBadge(c.criterion), c.kind !== 'primary' ? h('span', { class: 'badge', title: `Sensitivity variant of '${c.of}'${c.trimOnly ? ' (trim-only in the study)' : ''}` }, 'sensitivity') : null));
          head.replaceChildren(h('p', { class: 'pl-why' }, h('b', {}, 'Why: '), c.why), h('p', { class: 'pl-summary' }, h('b', {}, 'What changes: '), c.summary));
          note.textContent = 'Study settings on every placement design: segmented boom drag (E1, 0.05 m segments), the F7 strike-free tilt-servo range and the frozen CG / tail-volume rules. Compare a variant with the Reference, not with the plain preset. Every parameter stays editable.';
        } else {
          info.replaceChildren(h('div', { class: 'pl-title' }, h('span', { class: 'pl-name' }, 'Preset')));
          head.replaceChildren(h('p', { class: 'pl-summary muted' }, 'Plain tilt-2p2 preset, as in the configuration trade study. Pick a motor placement to load the study Reference or one of the 10 variants as an editable starting point.'));
          note.textContent = '';
        }
        list.replaceChildren(...api.cards(false).map((cd) => {
          const on = cd.id === placement;
          return h('button', { class: `pl-row${on ? ' on' : ''}`, role: 'option', 'aria-selected': on ? 'true' : 'false', dataset: { placement: cd.id }, title: cd.summary, onclick: () => onSelect && onSelect(cd.id) },
            h('span', { class: 'pl-row-top' }, h('span', { class: 'pl-name' }, cd.name), criterionBadge(cd.criterion)),
            h('span', { class: 'pl-row-why muted' }, cd.why));
        }));
      }
      facts.textContent = factText || '';
      thumb.innerHTML = svg || '';
      thumb.hidden = !svg;
      modBadge.hidden = !(modified > 0);
      modBadge.textContent = modified > 0 ? `modified · ${modified}` : 'modified';
      resetBtn.disabled = !(modified > 0);
      resetBtn.hidden = !placement; // the plain preset: the editor's "Reset to preset" does it
    },
  };
}

/** Options of the placement selectors: the plain preset, the 11 study designs, the sensitivity variants. */
export function placementOptions(api) {
  const label = (c) => `${c.id === 'ref' ? 'Reference (study baseline)' : c.name}${c.criterion && c.criterion !== '—' ? `  [${c.criterion}]` : ''}`;
  const out = [{ value: '', label: 'Preset (trade-study settings)', title: 'The plain tilt-2p2 preset of the configuration trade study' }];
  out.push({ group: 'Placement study (ref + 10 variants)', options: api.cards(false).map((c) => ({ value: c.id, label: label(c), title: c.why })) });
  if (api.sensitivity.length) out.push({ group: 'Sensitivity variants', options: api.sensitivity.map((id) => api.card(id)).map((c) => ({ value: c.id, label: c.name, title: c.summary })) });
  return out;
}

// ------------------------------------------------------------------------------------------
// Schema-driven parameter editor

function entryApplies(entry, params) {
  // a field whose value is missing/null in this design (e.g. tail.area on a tailless layout) is hidden:
  // editing it would create a sub-object the builder does not expect
  const v = getPath(params, entry.key);
  if (v === undefined || v === null) return false;
  if (!entry.configs || !entry.configs.length) return true;
  return entry.configs.includes(params.config) || entry.configs.includes(params.id) || entry.configs.includes(params.vtolType);
}

function optionList(entry) {
  return (entry.options || []).map((o) => (o !== null && typeof o === 'object' ? { value: o.value, label: o.label ?? String(o.value) } : { value: o, label: String(o) }));
}

function sameValue(a, b) {
  if (typeof a === 'number' && typeof b === 'number') return Math.abs(a - b) <= 1e-9 * Math.max(1, Math.abs(a), Math.abs(b));
  return a === b;
}

/**
 * createParamEditor(el, { schema, onChange(params, key), onImport(params) })
 *   .setParams(params, presetParams)  render for a (deep-copied) params object; presetParams marks modified fields
 *   .getParams()                      current params (the editor mutates its own copy)
 */
export function createParamEditor(el, { schema = [], onChange, onImport, onExport } = {}) {
  let params = {};
  let preset = {};
  const rows = new Map(); // key → { row, entry, refresh }
  const openGroups = new Set(store.get('openGroups', null) || []);
  let firstRender = !store.get('openGroups', null);
  let timer = null;
  let pendingKey = null;

  const search = h('input', { type: 'search', class: 'param-search', placeholder: 'Filter parameters…', 'aria-label': 'Filter parameters' });
  const modCount = h('span', { class: 'mod-count muted' });
  const resetBtn = h('button', { class: 'btn small param-reset-all', title: 'Restore every parameter to the loaded preset', onclick: () => resetAll() }, '↺ Reset to preset');
  const body = h('div', { class: 'param-groups' });
  const toolbar = h('div', { class: 'param-toolbar' },
    search,
    h('div', { class: 'btn-row' },
      resetBtn,
      h('button', { class: 'btn small', title: 'Load a design (JSON: preset, motor placement and parameters, or a parameters file)', onclick: () => doImport() }, 'Import'),
      h('button', { class: 'btn small', title: 'Download the design as JSON: { preset, placement, params }', onclick: () => (onExport ? onExport(params) : downloadText(`${params.id || 'design'}-params.json`, JSON.stringify(params, null, 2), 'application/json')) }, 'Export'),
      modCount));
  el.replaceChildren(toolbar, body);
  search.addEventListener('input', () => applyFilter());

  function emit(key) {
    pendingKey = key;
    clearTimeout(timer);
    timer = setTimeout(() => { timer = null; updateModified(); onChange && onChange(params, pendingKey); }, 160);
  }

  async function doImport() {
    try {
      const txt = await pickTextFile();
      const obj = JSON.parse(txt);
      if (!obj || typeof obj !== 'object' || Array.isArray(obj)) throw new Error('not a design / params object');
      // the whole object: a design document { preset, placement, params } carries the motor placement (main.js resolves it)
      onImport && onImport(obj);
    } catch (e) { if (e.message !== 'no file') toast(`Import failed: ${e.message}`, 'error'); }
  }

  function resetAll() {
    params = JSON.parse(JSON.stringify(preset));
    for (const r of rows.values()) r.refresh();
    updateModified();
    onChange && onChange(params, '*');
  }

  function makeRow(entry) {
    const conv = unitConversion(entry.unit);
    const isSel = entry.type === 'select' || (entry.options && entry.options.length);
    const isBool = entry.type === 'bool';
    const id = `p-${entry.key.replace(/[^a-z0-9]/gi, '-')}`;
    const resetBtn = h('button', { class: 'reset-one', title: 'Reset to preset value', 'aria-label': `Reset ${entry.label}` }, '↺');
    const label = h('label', { for: id, class: 'param-label', title: `${entry.help ? entry.help + '\n' : ''}${entry.key}` }, entry.label || entry.key,
      entry.help ? h('span', { class: 'help-dot', 'aria-hidden': 'true' }, 'i') : null);
    let input, slider = null, refresh;
    if (isBool) {
      input = h('input', { type: 'checkbox', id });
      input.addEventListener('change', () => { setPath(params, entry.key, input.checked); emit(entry.key); });
      refresh = () => { input.checked = !!getPath(params, entry.key); };
    } else if (isSel) {
      const opts = optionList(entry);
      input = h('select', { id, class: 'param-select' }, opts.map((o, i) => h('option', { value: String(i) }, o.label)));
      input.addEventListener('change', () => { setPath(params, entry.key, opts[Number(input.value)].value); emit(entry.key); });
      refresh = () => {
        const v = getPath(params, entry.key);
        let i = opts.findIndex((o) => sameValue(o.value, v) || String(o.value) === String(v));
        if (i < 0) i = 0;
        input.value = String(i);
      };
    } else {
      const has = (x) => typeof x === 'number' && Number.isFinite(x);
      const dmin = has(entry.min) ? conv.toDisplay(entry.min) : undefined;
      const dmax = has(entry.max) ? conv.toDisplay(entry.max) : undefined;
      const dstep = has(entry.step) ? conv.toDisplay(entry.step) : 'any';
      const dec = has(entry.step) ? decimalsForStep(dstep) : 3;
      input = h('input', { type: 'number', id, class: 'param-num', min: dmin, max: dmax, step: dstep === 'any' ? 'any' : roundToStep(dstep, dstep / 100) || 'any', inputmode: 'decimal' });
      if (dmin !== undefined && dmax !== undefined) {
        slider = h('input', { type: 'range', class: 'param-range', min: dmin, max: dmax, step: dstep === 'any' ? (dmax - dmin) / 200 : dstep, tabindex: -1, 'aria-hidden': 'true' });
        slider.addEventListener('input', () => {
          const dv = Number(slider.value);
          input.value = dv.toFixed(dec);
          setPath(params, entry.key, conv.fromDisplay(dv));
          row.classList.remove('invalid');
          emit(entry.key);
        });
      }
      const commit = () => {
        let dv = Number(input.value);
        if (input.value.trim() === '' || !Number.isFinite(dv)) { refresh(); return; }
        let clamped = false;
        if (dmin !== undefined && dv < dmin) { dv = dmin; clamped = true; }
        if (dmax !== undefined && dv > dmax) { dv = dmax; clamped = true; }
        if (clamped) { input.value = dv.toFixed(dec); row.classList.add('flash'); setTimeout(() => row.classList.remove('flash'), 600); }
        if (slider) slider.value = String(dv);
        setPath(params, entry.key, conv.fromDisplay(dv));
        emit(entry.key);
      };
      input.addEventListener('change', commit);
      input.addEventListener('keydown', (e) => { if (e.key === 'Enter') { e.preventDefault(); commit(); } });
      refresh = () => {
        const v = getPath(params, entry.key);
        if (typeof v === 'number' && Number.isFinite(v)) {
          const dv = conv.toDisplay(v);
          input.value = dv.toFixed(dec);
          if (slider) slider.value = String(dv);
          input.placeholder = '';
        } else { input.value = ''; input.placeholder = 'auto'; if (slider) slider.value = String(dmin ?? 0); }
      };
    }
    const unit = h('span', { class: 'param-unit' }, conv.label || '');
    const row = h('div', { class: `param-row${slider ? ' has-slider' : ''}`, dataset: { key: entry.key } },
      h('div', { class: 'param-line' }, label, resetBtn, input, unit), slider);
    resetBtn.addEventListener('click', () => {
      const pv = getPath(preset, entry.key);
      setPath(params, entry.key, pv === undefined ? undefined : JSON.parse(JSON.stringify(pv)));
      refresh();
      emit(entry.key);
    });
    return { row, entry, refresh, text: `${entry.label} ${entry.key} ${entry.help || ''} ${entry.group || ''}`.toLowerCase() };
  }

  function render() {
    rows.clear();
    const groups = new Map();
    for (const e of schema) {
      if (!entryApplies(e, params)) continue;
      const g = e.group || 'Other';
      if (!groups.has(g)) groups.set(g, []);
      groups.get(g).push(e);
    }
    const frag = [];
    let gi = 0;
    for (const [g, entries] of groups) {
      const det = h('details', { class: 'param-group', dataset: { group: g } });
      if (firstRender ? gi < 1 : openGroups.has(g)) det.open = true;
      det.addEventListener('toggle', () => {
        if (search.value) return;
        if (det.open) openGroups.add(g); else openGroups.delete(g);
        store.set('openGroups', [...openGroups]);
      });
      const badge = h('span', { class: 'group-mod', hidden: true });
      det.appendChild(h('summary', {}, h('span', { class: 'group-name' }, g), h('span', { class: 'group-count muted' }, String(entries.length)), badge));
      const inner = h('div', { class: 'param-group-body' });
      for (const e of entries) {
        const r = makeRow(e);
        rows.set(e.key, { ...r, group: det, badge });
        r.refresh();
        inner.appendChild(r.row);
      }
      det.appendChild(inner);
      frag.push(det);
      gi++;
    }
    if (firstRender) { firstRender = false; for (const [g] of groups) if (frag[0]?.dataset.group === g) openGroups.add(g); }
    if (!frag.length) frag.push(h('p', { class: 'muted pad' }, 'No editable parameters for this configuration.'));
    body.replaceChildren(...frag);
    updateModified();
    applyFilter();
  }

  function updateModified() {
    let n = 0;
    const perGroup = new Map();
    for (const [key, r] of rows) {
      const mod = !sameValue(getPath(params, key), getPath(preset, key));
      r.row.classList.toggle('modified', mod);
      if (mod) { n++; perGroup.set(r.badge, (perGroup.get(r.badge) || 0) + 1); }
    }
    for (const r of rows.values()) {
      const c = perGroup.get(r.badge) || 0;
      r.badge.hidden = c === 0;
      r.badge.textContent = c ? `${c} edited` : '';
    }
    modCount.textContent = n ? `${n} edited` : '';
  }

  function applyFilter() {
    const q = search.value.trim().toLowerCase();
    const groupsVisible = new Map();
    for (const r of rows.values()) {
      const vis = !q || r.text.includes(q);
      r.row.hidden = !vis;
      if (vis) groupsVisible.set(r.group, true);
    }
    for (const det of body.querySelectorAll('details.param-group')) {
      det.hidden = q ? !groupsVisible.get(det) : false;
      if (q) det.open = !!groupsVisible.get(det);
      else det.open = openGroups.has(det.dataset.group);
    }
  }

  return {
    setParams(p, presetParams) {
      params = JSON.parse(JSON.stringify(p));
      preset = JSON.parse(JSON.stringify(presetParams || p));
      render();
    },
    setSchema(s) { schema = s || []; render(); },
    getParams: () => params,
    /** Label / tooltip of the reset-all button ('Reset to placement' when a motor placement is loaded). */
    setResetLabel(text, title) { resetBtn.textContent = text; if (title) resetBtn.title = title; },
    /** Apply a pending (debounced) edit now, so an action taken right after an edit (Run, Step) sees it. */
    flush() { if (timer) { clearTimeout(timer); timer = null; updateModified(); onChange && onChange(params, pendingKey); } },
    get modifiedCount() { let n = 0; for (const [k] of rows) if (!sameValue(getPath(params, k), getPath(preset, k))) n++; return n; },
  };
}

// ------------------------------------------------------------------------------------------
// Derived metrics

const pick = (o, ...keys) => { for (const k of keys) { const v = getPath(o, k); if (v !== undefined && v !== null) return v; } return undefined; };
const finite = (x) => typeof x === 'number' && Number.isFinite(x);

/** Nominal pack energy (Wh) from a SPEC §2.4 battery spec: S·P·cellAh·V_nom (3.6 V Li-ion, 3.7 V LiPo). */
export function nominalPackWh(b) {
  if (!b || !finite(b.S) || !finite(b.P) || !finite(b.cellAh)) return NaN;
  return b.S * b.P * b.cellAh * (b.chemistry === 'lipo' ? 3.7 : 3.6);
}

export function createDerivedPanel(el) {
  const grid = h('div', { class: 'metric-grid' });
  const massBar = h('div', { class: 'mass-bar' });
  const massLegend = h('div', { class: 'mass-legend' });
  const transport = h('div', { class: 'transport' });
  const more = h('details', { class: 'more-derived' }, h('summary', {}, 'All derived values'));
  const moreBody = h('div', { class: 'kv-list' });
  more.appendChild(moreBody);
  el.replaceChildren(grid, h('div', { class: 'subhead' }, 'Mass breakdown'), massBar, massLegend, transport, more);

  const MASS_COLORS = ['#60a5fa', '#f59e0b', '#34d399', '#f472b6', '#a78bfa', '#22d3ee', '#f87171', '#a3e635', '#94a3b8'];

  function tile(label, value, status, title) {
    return h('div', { class: `metric ${status ? 'st-' + status : ''}`, title: title || '' }, h('div', { class: 'metric-label' }, label), h('div', { class: 'metric-value' }, value));
  }

  return {
    update(model) {
      if (!model) return;
      const d = model.derived || {};
      const W = model.mass * G0;
      const sm = pick(d, 'staticMargin', 'staticMarginEst');
      const cg = pick(d, 'cgPercentMAC', 'cgPctMAC', 'cgMAC', 'cgPercent');
      const tw = pick(d, 'TW', 'tw', 'thrustToWeight', 'thrustWeight');
      const twSag = pick(d, 'TWsag');
      const wl = pick(d, 'wingLoading');
      const dl = pick(d, 'diskLoading');
      const empty = pick(d, 'emptyMass');
      const wh = pick(d, 'batteryWh', 'nominalWh') ?? nominalPackWh(model.battery);
      const vs = pick(d, 'vStall', 'stallSpeed');
      const tiles = [
        tile('MTOW', fmtMass(model.mass), null, `Weight ${fmt(W, 0)} N`),
        tile('Empty mass', finite(empty) ? fmtMass(empty) : fmtMass(model.mass - (model.params?.mass?.payload ?? 0)), null, 'MTOW minus payload (incl. battery)'),
        tile('CG', finite(cg) ? `${fmt(cg, 1)} % MAC` : DASH, null, model.cgDatum ? `x = ${fmt(model.cgDatum[0] * 1000, 0)} mm from wing-root c/4` : ''),
        tile('Static margin', finite(sm) ? `${fmt(sm * 100, 1)} % MAC` : DASH, finite(sm) ? (sm >= 0.05 && sm <= 0.25 ? 'ok' : sm > 0 ? 'warn' : 'bad') : null, 'SKY3-007 target 5–25 % MAC'),
        tile('Wing loading', finite(wl) ? `${fmt(wl, 0)} N/m²` : DASH, null, finite(wl) ? fmtLoading(wl) : ''),
        tile('Static T/W (ideal)', finite(tw) ? fmt(tw, 2) : DASH, null, 'Design-time estimate: all lift-capable rotors at full throttle, mid-charge open-circuit voltage, no pack sag, nominal figure of merit. An upper bound: the requirement is graded on the sagged-pack value (next tile / Analysis tab).'),
        ...(finite(twSag) ? [tile('T/W est. (pack sag)', fmt(twSag, 2), null, 'Same, with the pack voltage sag at the full-throttle current (design-time estimate at a nominal figure of merit; it can differ from the graded value by several per cent either way, so it is not coloured pass/fail). SKY3-009 requires >= 1.8; the graded value is the BEMT-based "T/W (sagged pack)" in the Analysis tab, at the environment temperature.')] : []),
        tile('Disk loading', finite(dl) ? `${fmt(dl, 0)} N/m²` : DASH, null, finite(dl) ? fmtLoading(dl) : ''),
        tile('Battery', finite(wh) ? `${fmt(wh, 0)} Wh` : DASH, null, model.battery ? `${model.battery.S}S${model.battery.P}P ${model.battery.chemistry || ''}` : ''),
        tile('Span', model.ref ? `${fmt(model.ref.b, 2)} m` : DASH, null, model.ref ? `AR ${fmt(model.ref.AR, 1)}` : ''),
        tile('Wing area', model.ref ? `${fmt(model.ref.S, 3)} m²` : DASH, null, model.ref ? `MAC ${fmt(model.ref.c, 3)} m, AR ${fmt(model.ref.AR, 1)}` : ''),
        tile('Stall speed (clean wing)', finite(vs) ? `${fmt(vs, 1)} m/s` : DASH, null, 'From the wing airfoil CLmax only: MTOW, sea-level ISA, no rotor / slipstream effects. The Analysis tab shows V_s (trim), the lowest airspeed with a feasible whole-aircraft trim (typically lower with blown lift or higher with trim drag).'),
        tile('Aspect ratio', model.ref ? fmt(model.ref.AR, 1) : DASH, null, 'b² / S'),
      ];
      grid.replaceChildren(...tiles);

      // mass breakdown: the builder's derived.massBreakdown when present, else components summed by group
      const byGroup = new Map();
      if (d.massBreakdown && typeof d.massBreakdown === 'object') {
        for (const [g, m] of Object.entries(d.massBreakdown)) if (finite(m)) byGroup.set(g, m);
      } else {
        for (const c of model.components || []) { const g = c.group || c.name || 'other'; byGroup.set(g, (byGroup.get(g) || 0) + (Number(c.mass) || 0)); }
      }
      const entries = [...byGroup.entries()].filter(([, m]) => m > 0).sort((a, b) => b[1] - a[1]);
      const top = entries.slice(0, 8);
      const rest = entries.slice(8).reduce((a, [, m]) => a + m, 0);
      if (rest > 0) top.push(['other', rest]);
      const tot = top.reduce((a, [, m]) => a + m, 0) || 1;
      massBar.replaceChildren(...top.map(([g, m], i) => h('span', { style: { width: `${(100 * m) / tot}%`, background: MASS_COLORS[i % MASS_COLORS.length] }, title: `${humanizeKey(g)}: ${fmtMass(m)} (${fmt((100 * m) / tot, 1)} %)` })));
      massLegend.replaceChildren(...top.map(([g, m], i) => h('span', { class: 'ml' }, h('i', { style: { background: MASS_COLORS[i % MASS_COLORS.length] } }), `${humanizeKey(g)} ${fmtMass(m)}`)));

      const t = d.transport;
      if (t) {
        const txt = t.summary || t.note || (t.largest ? `largest: ${t.largest}` : '');
        transport.className = `transport ${t.ok ? 'ok' : 'bad'}`;
        const pieces = finite(t.pieces) && !/pieces/.test(txt) ? ` · ${t.pieces} pieces` : '';
        transport.replaceChildren(h('span', { class: 'pill' }, t.ok ? 'Fits trunk' : 'Does not fit'), h('span', {}, ` SKY3-014 · ${txt}${pieces}`));
      } else transport.replaceChildren();

      const shown = new Set(['staticMargin', 'staticMarginEst', 'cgPercentMAC', 'TW', 'tw', 'wingLoading', 'diskLoading', 'emptyMass', 'batteryWh', 'vStall', 'TWsag', 'transport', 'massBreakdown']);
      const kv = [];
      for (const [k, v] of Object.entries(d)) {
        if (shown.has(k)) continue;
        if (finite(v)) kv.push(h('div', { class: 'kv' }, h('span', {}, humanizeKey(k)), h('b', {}, Math.abs(v) >= 100 ? fmt(v, 0) : Math.abs(v) >= 1 ? fmt(v, 2) : fmt(v, 4))));
        else if (typeof v === 'boolean' || typeof v === 'string') kv.push(h('div', { class: 'kv' }, h('span', {}, humanizeKey(k)), h('b', {}, String(v))));
        else if (v && typeof v === 'object' && !Array.isArray(v)) {
          for (const [k2, v2] of Object.entries(v)) {
            if (finite(v2)) kv.push(h('div', { class: 'kv' }, h('span', {}, `${humanizeKey(k)} · ${humanizeKey(k2)}`), h('b', {}, fmt(v2, Math.abs(v2) >= 100 ? 0 : 3))));
            else if (typeof v2 === 'boolean') kv.push(h('div', { class: 'kv' }, h('span', {}, `${humanizeKey(k)} · ${humanizeKey(k2)}`), h('b', {}, String(v2))));
          }
        }
      }
      kv.push(h('div', { class: 'kv' }, h('span', {}, 'Rotors / servos'), h('b', {}, `${(model.rotors || []).length} / ${(model.servos || []).length}`)));
      if (model.inertia) kv.push(h('div', { class: 'kv' }, h('span', {}, 'Ixx / Iyy / Izz (kg·m²)'), h('b', {}, model.inertia.map((r, i) => fmt(r[i], 2)).join(' / '))));
      moreBody.replaceChildren(...kv);
    },
  };
}

// ------------------------------------------------------------------------------------------
// Environment

export const DEFAULT_UI_ENV = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 270, turbulence: 'none', gusts: [] }, gust: { amplitude: 0, tStart: 25, duration: 3, dirDeg: 270, vertical: false } };

/** UI environment state → simulator env (SPEC §1.4 wind model options). */
export function envForSim(ui) {
  const g = ui.gust || {};
  const gusts = g.amplitude > 0 ? [{ tStart: g.tStart, duration: g.duration, amplitude: g.amplitude, dirDeg: g.dirDeg, vertical: !!g.vertical }] : [];
  return { tempC: ui.tempC, elevation: ui.elevation, wind: { meanSpeed: ui.wind.meanSpeed, meanDirDeg: ui.wind.meanDirDeg, turbulence: ui.wind.turbulence, gusts } };
}

function densityAltitude(rho) {
  return (288.15 / 0.0065) * (1 - Math.pow(rho / 1.225, 1 / (5.2559 - 1)));
}

function fieldRow(label, input, unit, title) {
  return h('label', { class: 'field', title: title || '' }, h('span', { class: 'field-label' }, label), input, unit != null ? h('span', { class: 'field-unit' }, unit) : null);
}

function numSlider(value, min, max, step, onInput, dec = null, label = '') {
  const d = dec ?? decimalsForStep(step);
  const num = h('input', { type: 'number', class: 'param-num', min, max, step, value: Number(value).toFixed(d), 'aria-label': label || null });
  const rng = h('input', { type: 'range', class: 'param-range', min, max, step, value, 'aria-label': label ? `${label} (slider)` : null });
  rng.addEventListener('input', () => { num.value = Number(rng.value).toFixed(d); onInput(Number(rng.value)); });
  num.addEventListener('change', () => {
    let v = Number(num.value);
    if (!Number.isFinite(v)) v = Number(rng.value);
    v = Math.min(max, Math.max(min, v));
    num.value = v.toFixed(d); rng.value = String(v); onInput(v);
  });
  return { num, rng, set(v) { num.value = Number(v).toFixed(d); rng.value = String(v); } };
}

export function createEnvironmentPanel(el, { env, onChange } = {}) {
  const st = JSON.parse(JSON.stringify(env || DEFAULT_UI_ENV));
  let timer = null;
  const emit = () => { clearTimeout(timer); timer = setTimeout(() => { timer = null; onChange && onChange(st); }, 200); refreshInfo(); };
  const info = h('div', { class: 'env-info' });
  const ctl = {};
  const block = (label, key, min, max, step, unit, getset, title) => {
    const c = numSlider(getset.get(), min, max, step, (v) => { getset.set(v); emit(); }, null, label);
    ctl[key] = c;
    return h('div', { class: 'param-row has-slider', title: title || '' }, h('div', { class: 'param-line' }, h('span', { class: 'param-label' }, label), c.num, h('span', { class: 'param-unit' }, unit)), c.rng);
  };
  const turb = h('select', { class: 'param-select', 'aria-label': 'Turbulence' }, ['none', 'light', 'moderate', 'severe', 'auto'].map((v) => h('option', { value: v }, v === 'auto' ? 'auto (from wind)' : v)));
  turb.value = st.wind.turbulence ?? 'none';
  turb.addEventListener('change', () => { st.wind.turbulence = turb.value; emit(); });
  const vert = h('input', { type: 'checkbox' });
  vert.checked = !!st.gust.vertical;
  vert.addEventListener('change', () => { st.gust.vertical = vert.checked; emit(); });
  const compass = h('canvas', { class: 'compass', width: 56, height: 56, 'aria-hidden': 'true' });

  el.replaceChildren(
    h('div', { class: 'subhead' }, 'Atmosphere'),
    block('Field temperature', 'temp', -10, 40, 1, '°C', { get: () => st.tempC, set: (v) => { st.tempC = v; } }, 'SKY3-008: −10 … +40 °C'),
    block('Field elevation', 'elev', 0, 3000, 10, 'm', { get: () => st.elevation, set: (v) => { st.elevation = v; } }),
    info,
    h('div', { class: 'subhead' }, 'Wind'),
    h('div', { class: 'wind-row' },
      h('div', { class: 'grow' },
        block('Mean speed (6 m AGL)', 'ws', 0, 15, 0.5, 'm/s', { get: () => st.wind.meanSpeed, set: (v) => { st.wind.meanSpeed = v; } }, 'Mean wind at 6 m with a 1/7 power-law profile'),
        block('From direction', 'wd', 0, 359, 5, '°', { get: () => st.wind.meanDirDeg, set: (v) => { st.wind.meanDirDeg = v; } }, 'Meteorological convention: direction the wind blows FROM (0 = north)')),
      compass),
    h('div', { class: 'param-row' }, h('div', { class: 'param-line' }, h('span', { class: 'param-label', title: 'Dryden low-altitude turbulence (MIL-HDBK-1797)' }, 'Turbulence'), turb)),
    h('div', { class: 'subhead' }, 'Discrete gust (1 − cos)'),
    block('Amplitude', 'ga', 0, 10, 0.5, 'm/s', { get: () => st.gust.amplitude, set: (v) => { st.gust.amplitude = v; } }, '0 disables the gust'),
    block('Start time', 'gt', 0, 300, 1, 's', { get: () => st.gust.tStart, set: (v) => { st.gust.tStart = v; } }, 'Simulation time at which the gust begins'),
    block('Duration', 'gd', 0.5, 10, 0.5, 's', { get: () => st.gust.duration, set: (v) => { st.gust.duration = v; } }),
    block('Gust from', 'gdir', 0, 359, 5, '°', { get: () => st.gust.dirDeg, set: (v) => { st.gust.dirDeg = v; } }),
    h('div', { class: 'param-row' }, h('label', { class: 'param-line check' }, vert, h('span', { class: 'param-label' }, 'Vertical gust (up-draft)'))),
  );

  function drawCompass() {
    const c = compass.getContext('2d');
    const r = 24, cx = 28, cy = 28;
    c.clearRect(0, 0, 56, 56);
    c.strokeStyle = 'rgba(148,163,184,0.5)'; c.lineWidth = 1;
    c.beginPath(); c.arc(cx, cy, r, 0, Math.PI * 2); c.stroke();
    c.fillStyle = '#94a3b8'; c.font = '9px system-ui'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.fillText('N', cx, cy - r + 7);
    if (st.wind.meanSpeed > 0) {
      // arrow points where the wind blows TO (from-direction + 180°), screen: north up, east right
      const a = (st.wind.meanDirDeg + 180) * Math.PI / 180;
      const dx = Math.sin(a), dy = -Math.cos(a);
      const L = 8 + Math.min(1, st.wind.meanSpeed / 12) * 12;
      c.strokeStyle = '#38bdf8'; c.lineWidth = 2;
      c.beginPath(); c.moveTo(cx - dx * L, cy - dy * L); c.lineTo(cx + dx * L, cy + dy * L); c.stroke();
      c.beginPath();
      c.moveTo(cx + dx * L, cy + dy * L);
      c.lineTo(cx + dx * (L - 6) - dy * 4, cy + dy * (L - 6) + dx * 4);
      c.lineTo(cx + dx * (L - 6) + dy * 4, cy + dy * (L - 6) - dx * 4);
      c.closePath(); c.fillStyle = '#38bdf8'; c.fill();
    } else { c.fillText('calm', cx, cy + 2); }
  }

  function refreshInfo() {
    const a = atmosphereFromSurfaceTemp(st.tempC, st.elevation, 0);
    const sigma = a.rho / 1.225;
    info.replaceChildren(
      h('span', {}, 'ρ ', h('b', {}, `${fmt(a.rho, 3)} kg/m³`)),
      h('span', {}, 'σ ', h('b', {}, fmt(sigma, 3))),
      h('span', { title: 'Hover power scales with 1/√σ at constant thrust' }, 'P_hover ', h('b', {}, `×${fmt(1 / Math.sqrt(sigma), 3)}`)),
      h('span', {}, 'Density alt. ', h('b', {}, `${fmt(densityAltitude(a.rho), 0)} m`)));
    drawCompass();
  }
  refreshInfo();

  return {
    get: () => JSON.parse(JSON.stringify(st)),
    flush() { if (timer) { clearTimeout(timer); timer = null; onChange && onChange(st); } },
    set(e) {
      Object.assign(st, JSON.parse(JSON.stringify(e)));
      ctl.temp.set(st.tempC); ctl.elev.set(st.elevation); ctl.ws.set(st.wind.meanSpeed); ctl.wd.set(st.wind.meanDirDeg);
      ctl.ga.set(st.gust.amplitude); ctl.gt.set(st.gust.tStart); ctl.gd.set(st.gust.duration); ctl.gdir.set(st.gust.dirDeg);
      turb.value = st.wind.turbulence; vert.checked = !!st.gust.vertical;
      refreshInfo();
    },
  };
}

// ------------------------------------------------------------------------------------------
// Mission

export const DEFAULT_UI_MISSION = { type: 'transition-test', takeoffAlt: 30, cruiseSpeed: 18, cruiseTime: 40, hoverTime: 60, heading: 0 };

const MISSION_FALLBACK_TYPES = {
  'transition-test': 'Takeoff → hover → front transition → cruise → back transition → land',
  'hover-gust': 'Takeoff → position hold in wind and gusts (SKY3-009 gust-hold check) → land',
  circuit: 'Takeoff → transition → cruise out → loiter → cruise back → back transition → land at pad',
  'endurance-sample': 'Takeoff → transition → long cruise (use time acceleration)',
  manual: 'Fly it yourself: R take-off/climb, WASD, Q/E yaw, T transition, L land (wing-borne: A/D bank, W/S or R/F climb rate, Q/E rudder yaw)',
};
const MISSION_LABELS = {
  'transition-test': 'Transition test', 'hover-gust': 'Hover gust test', circuit: 'Circuit', 'endurance-sample': 'Endurance sample', manual: 'Manual flight',
  delivery: 'Delivery (multi-stop)', inspection: 'Inspection (stations)', 'go-around': 'Go-around', survey: 'Survey loiter', 'hover-endurance': 'Hover endurance',
};
// mission types whose plan uses the cruise airspeed and heading / the cruise duration / the hover duration (src/sim/mission.js)
const MISSION_USES = {
  cruise: ['transition-test', 'circuit', 'endurance-sample', 'delivery', 'inspection', 'go-around', 'survey'],
  cruiseTime: ['transition-test', 'circuit', 'endurance-sample', 'go-around'],
  hoverTime: ['hover-gust', 'hover-endurance'],
};

/** UI mission state → Simulator options { missionType, missionOpts } (src/sim/mission.js buildMission). */
export function missionForSim(m) {
  const missionOpts = { takeoffAlt: m.takeoffAlt, cruiseSpeed: m.cruiseSpeed, cruiseTime: m.cruiseTime, heading: (m.heading || 0) * Math.PI / 180 };
  if (MISSION_USES.hoverTime.includes(m.type)) missionOpts.hoverTime = m.hoverTime;
  // manual flight never starts the mission; the simulator still gets a valid type
  return { missionType: m.type === 'manual' ? 'transition-test' : m.type, missionOpts, manual: m.type === 'manual' };
}

export function createMissionPanel(el, { mission, types, onChange } = {}) {
  const st = { ...DEFAULT_UI_MISSION, ...(mission || {}) };
  const allTypes = { ...(types || {}), manual: MISSION_FALLBACK_TYPES.manual };
  for (const k of Object.keys(MISSION_FALLBACK_TYPES)) if (!allTypes[k]) allTypes[k] = MISSION_FALLBACK_TYPES[k];
  let timer = null;
  const emit = () => { clearTimeout(timer); timer = setTimeout(() => { timer = null; onChange && onChange({ ...st }); }, 200); };
  const radios = h('div', { class: 'mission-types', role: 'radiogroup' });
  const ctl = {};
  const block = (label, key, min, max, step, unit, title) => {
    const c = numSlider(st[key], min, max, step, (v) => { st[key] = v; emit(); updateExtra(); }, null, label);
    ctl[key] = c;
    return h('div', { class: 'param-row has-slider', title: title || '', dataset: { mkey: key } }, h('div', { class: 'param-line' }, h('span', { class: 'param-label' }, label), c.num, h('span', { class: 'param-unit' }, unit)), c.rng);
  };
  const kmh = h('span', { class: 'muted small' });
  const fields = h('div', {},
    block('Take-off altitude', 'takeoffAlt', 5, 120, 1, 'm AGL'),
    block('Cruise airspeed', 'cruiseSpeed', 12, 28, 0.5, 'm/s', 'Commanded fixed-wing airspeed (TECS)'),
    h('div', { class: 'hint', dataset: { mkey: 'cruiseSpeed' } }, kmh),
    block('Cruise duration', 'cruiseTime', 10, 900, 5, 's', 'Straight-and-level leg before the back transition'),
    block('Hover duration', 'hoverTime', 10, 600, 5, 's', 'Position-hold time of the gust test / hover-endurance mission'),
    block('Heading', 'heading', 0, 355, 5, '°', 'Departure course (0 = north)'));
  function updateExtra() {
    kmh.textContent = `= ${fmt(st.cruiseSpeed * 3.6, 0)} km/h`;
    const show = {
      takeoffAlt: st.type !== 'manual',
      cruiseSpeed: MISSION_USES.cruise.includes(st.type),
      cruiseTime: MISSION_USES.cruiseTime.includes(st.type),
      hoverTime: MISSION_USES.hoverTime.includes(st.type),
      heading: MISSION_USES.cruise.includes(st.type),
    };
    for (const n of fields.querySelectorAll('[data-mkey]')) n.hidden = !show[n.dataset.mkey];
  }
  function renderRadios() {
    radios.replaceChildren(...Object.entries(allTypes).map(([k, desc]) => {
      const inp = h('input', { type: 'radio', name: 'mission-type', value: k });
      inp.checked = st.type === k;
      inp.addEventListener('change', () => { if (inp.checked) { st.type = k; updateExtra(); emit(); } });
      return h('label', { class: `mission-opt${st.type === k ? ' sel' : ''}` }, inp, h('div', {}, h('div', { class: 'mo-name' }, MISSION_LABELS[k] || humanizeKey(k)), h('div', { class: 'mo-desc muted' }, desc)));
    }));
    radios.addEventListener('change', () => { for (const l of radios.querySelectorAll('.mission-opt')) l.classList.toggle('sel', l.querySelector('input').checked); });
  }
  renderRadios();
  updateExtra();
  el.replaceChildren(radios, fields,
    h('p', { class: 'muted small pad-t' }, 'Changing the mission or environment resets the simulation. Press Run Mission (or Space) to fly it.'));
  return {
    get: () => ({ ...st }),
    flush() { if (timer) { clearTimeout(timer); timer = null; onChange && onChange({ ...st }); } },
    set(m) { Object.assign(st, m); renderRadios(); for (const k of Object.keys(ctl)) ctl[k].set(st[k]); updateExtra(); },
  };
}

// ------------------------------------------------------------------------------------------
// Live readouts

/**
 * Compact tilt read-out for a narrow tile: one value when all tilt servos agree within 1°, otherwise
 * the range "min…max" (differential / yaw tilt). The full list is in the HUD and the tilt strip chart.
 */
export function tiltText(tiltDeg) {
  if (!tiltDeg || !tiltDeg.length) return DASH;
  let lo = Infinity, hi = -Infinity;
  for (const x of tiltDeg) { if (Number.isFinite(x)) { lo = Math.min(lo, x); hi = Math.max(hi, x); } }
  if (!Number.isFinite(lo)) return DASH;
  return hi - lo < 1 ? fmt((lo + hi) / 2, 0) : `${fmt(lo, 0)}…${fmt(hi, 0)}`;
}

export function createReadouts(el) {
  const T = {};
  const tile = (key, label, unit, cls = '', title = '') => {
    const v = h('span', { class: 'ro-val' }, DASH);
    const u = h('span', { class: 'ro-unit' }, unit);
    const box = h('div', { class: `ro ${cls}`, title }, h('div', { class: 'ro-label' }, label), h('div', { class: 'ro-line' }, v, u));
    T[key] = { v, u, box };
    return box;
  };
  const modeBadge = h('span', { class: 'mode-badge' }, '—');
  const subTxt = h('span', { class: 'muted small' });
  const clock = h('span', { class: 'clock' }, '0:00.0');
  const socBar = h('div', { class: 'soc-bar' }, h('span'));
  const satBar = h('div', { class: 'sat-bar', title: 'Control allocation saturation' }, h('span'));
  const liftBar = h('div', { class: 'lift-bar', title: 'Share of lift carried by the wing (blue) vs rotors (amber)' }, h('span'));
  el.replaceChildren(
    h('div', { class: 'ro-head' }, modeBadge, subTxt, h('span', { class: 'grow' }), clock),
    h('div', { class: 'ro-grid' },
      tile('alt', 'Altitude AGL', 'm'), tile('vz', 'Climb rate', 'm/s'), tile('tas', 'Airspeed', 'm/s'),
      tile('gs', 'Gnd speed', 'm/s'), tile('hdg', 'Heading', ''), tile('nz', 'Load factor', 'g', '', 'Specific force along the body z axis (n_z = -f_z / g), airborne: landing-gear contact forces are excluded. Body-z points down in FRD, so a tailsitter hovering nose-up reads about 0 g (its thrust axis is body x).'),
      tile('pitch', 'Pitch θ', '°'), tile('roll', 'Roll φ', '°'), tile('alpha', 'AoA α', '°'),
      tile('beta', 'Sideslip β', '°'), tile('chi', 'Transition', '%'), tile('tilt', 'Tilt', '°'),
      tile('pbus', 'Bus power', 'W', 'wide2'), tile('vbatt', 'Battery', 'V'),
      tile('ibatt', 'Current', 'A'), tile('used', 'Energy used', 'Wh'), tile('soc', 'SoC', '%'), tile('battT', 'Pack temp', '°C', '', 'Battery pack temperature (thermal model)'),
      tile('wind', 'Wind (from)', 'm/s', 'wide2'), tile('sat', 'Saturation', '%')),
    h('div', { class: 'ro-bars' },
      h('div', { class: 'bar-row' }, h('span', { class: 'bar-label' }, 'SoC'), socBar),
      h('div', { class: 'bar-row' }, h('span', { class: 'bar-label' }, 'Lift'), liftBar),
      h('div', { class: 'bar-row' }, h('span', { class: 'bar-label' }, 'Sat.'), satBar)));
  const set = (k, s) => setText(T[k].v, s);
  return {
    update(f) {
      if (!f) return;
      const col = phaseColor(f.phase || f.mode);
      setText(modeBadge, modeName(f.mode).toUpperCase());
      modeBadge.style.background = col;
      setText(subTxt, f.sub ? `· ${f.sub}` : '');
      setText(clock, fmtTime(f.t));
      set('alt', fmt(f.alt, 1));
      set('vz', fmtSigned(f.vz, 2));
      set('tas', fmt(f.airspeed, 1));
      set('gs', fmt(f.groundspeed, 1));
      // ZYX Euler roll / heading are degenerate near pitch ±90° (tailsitter hover): show dashes rather than noise
      const gimbal = !!f.euler && Math.abs(f.euler[1]) > GIMBAL_PITCH_DEG;
      set('hdg', f.euler && !gimbal ? fmtHeading(f.euler[2] * Math.PI / 180) : DASH);
      set('nz', fmt(f.nz, 2));
      set('pitch', f.euler ? fmtSigned(f.euler[1], 1) : DASH);
      set('roll', f.euler && !gimbal ? fmtSigned(f.euler[0], 1) : DASH);
      const aero = f.airspeed >= V_ALPHA_MIN;
      set('alpha', aero ? fmtSigned(f.alphaWing ?? f.alpha, 1) : DASH);
      set('beta', aero ? fmtSigned(f.beta, 1) : DASH);
      set('chi', fmt((f.transition ?? 0) * 100, 0));
      set('tilt', tiltText(f.tiltDeg));
      setText(T.pbus.v, f.Pbus >= 1000 ? fmt(f.Pbus / 1000, 2) : fmt(f.Pbus, 0));
      setText(T.pbus.u, f.Pbus >= 1000 ? 'kW' : 'W');
      set('vbatt', fmt(f.Vbatt, 1));
      set('ibatt', fmt(f.Ibatt, 1));
      set('used', fmt(f.usedWh, 1));
      set('soc', fmt((f.soc ?? 0) * 100, 1));
      // pack temperature: only shown when the simulator exposes it (battery thermal model)
      const bt = f.battTempC;
      T.battT.box.hidden = !Number.isFinite(bt);
      if (Number.isFinite(bt)) set('battT', fmt(bt, 1));
      const w = f.wind || [0, 0, 0];
      const ws = Math.hypot(w[0], w[1]);
      const from = (Math.atan2(-w[1], -w[0]) * 180 / Math.PI + 360) % 360;
      set('wind', ws > 0.05 ? `${fmt(ws, 1)} @ ${fmt(from, 0)}°` : '0.0');
      set('sat', fmt((f.saturation ?? 0) * 100, 0));
      const soc = Math.max(0, Math.min(1, f.soc ?? 0));
      const sb = socBar.firstChild;
      sb.style.width = `${soc * 100}%`;
      sb.style.background = soc > 0.4 ? '#22c55e' : soc > 0.2 ? '#f59e0b' : '#ef4444';
      const L = (f.wingLift || 0) + (f.rotorLift || 0);
      liftBar.firstChild.style.width = `${L > 1 ? (100 * Math.max(0, f.wingLift || 0)) / L : 0}%`;
      liftBar.classList.toggle('idle', !(L > 1)); // no lift (on the ground): neutral bar instead of "all rotor"
      satBar.firstChild.style.width = `${Math.max(0, Math.min(1, f.saturation || 0)) * 100}%`;
    },
  };
}

// ------------------------------------------------------------------------------------------
// Phase / energy table

export function createPhaseTable(el) {
  const tbody = h('tbody');
  const tfoot = h('tfoot');
  el.replaceChildren(h('table', { class: 'data-table phase-table' },
    h('thead', {}, h('tr', {}, [['Phase', ''], ['Time', 's'], ['Energy', 'Wh'], ['Avg P', 'W'], ['Peak P', 'W']].map(([c, u], i) =>
      h('th', { class: i ? 'num' : '' }, c, u ? h('span', { class: 'th-unit' }, u) : null)))),
    tbody, tfoot));
  let lastSig = null;
  return {
    update(rows) {
      const sig = rows.map((r) => `${r.name}${fmt(r.duration, 1)}${fmt(r.energyWh, 2)}`).join('|');
      if (sig === lastSig) return;
      lastSig = sig;
      const shown = rows.filter((r) => !(r.name === 'ground' && r.duration < 0.05));
      // distance and altitude change go in the row tooltip (the right sidebar is too narrow for 7 columns)
      tbody.replaceChildren(...shown.map((r, i) => h('tr', { class: i === shown.length - 1 ? 'live' : '',
        title: `${r.name}: distance ${fmt(r.distance, 0)} m · Δalt ${fmtSigned(r.altEnd - r.altStart, 1)} m (min ${fmt(r.altMin, 1)}, max ${fmt(r.altMax, 1)} m) · max |θ| ${fmt(r.maxPitchDeg, 1)}° · max |φ| ${fmt(r.maxRollDeg, 1)}° · v_max ${fmt(r.vMax, 1)} m/s` },
        h('td', {}, h('i', { class: 'dot', style: { background: phaseColor(r.name) } }), r.name),
        h('td', { class: 'num' }, fmt(r.duration, 1)),
        h('td', { class: 'num' }, fmt(r.energyWh, 2)),
        h('td', { class: 'num' }, fmt(r.avgPowerW, 0)),
        h('td', { class: 'num' }, fmt(r.peakPowerW, 0)))));
      if (!shown.length) tbody.replaceChildren(h('tr', {}, h('td', { colspan: 5, class: 'muted center' }, 'No flight data yet. Press Run Mission.')));
      const E = rows.reduce((a, r) => a + r.energyWh, 0);
      const D = rows.reduce((a, r) => a + r.distance, 0);
      const Tt = rows.reduce((a, r) => a + r.duration, 0);
      const Pk = rows.reduce((a, r) => Math.max(a, r.peakPowerW), 0);
      tfoot.replaceChildren(h('tr', { title: `total distance ${fmt(D, 0)} m` }, h('td', {}, 'Total'), h('td', { class: 'num' }, fmt(Tt, 1)), h('td', { class: 'num' }, fmt(E, 2)),
        h('td', { class: 'num' }, Tt > 0 ? fmt((E * 3600) / Tt, 0) : DASH), h('td', { class: 'num' }, fmt(Pk, 0))));
    },
    clear() { lastSig = null; this.update([]); }, // null: the signature of [] is '' and would be skipped as unchanged
  };
}

// ------------------------------------------------------------------------------------------
// Events log

export function createEventLog(el, { max = 400 } = {}) {
  const list = h('ol', { class: 'event-list', 'aria-live': 'polite' });
  el.replaceChildren(list);
  let n = 0;
  return {
    /** Append events[from..] ; returns the new consumed length. */
    sync(events, from) {
      for (let i = from; i < events.length; i++) {
        const e = events[i];
        if (e.type === 'mission-item-done') { n++; continue; }
        const d = describeEvent(e);
        const li = h('li', { class: `ev ev-${d.level}` }, h('span', { class: 'ev-t' }, fmtTime(e.t)), h('span', { class: 'ev-txt' }, d.text));
        list.insertBefore(li, list.firstChild);
        n++;
      }
      while (list.childNodes.length > max) list.removeChild(list.lastChild);
      return events.length;
    },
    note(text, level = 'info', t = null) {
      list.insertBefore(h('li', { class: `ev ev-${level}` }, h('span', { class: 'ev-t' }, t == null ? '' : fmtTime(t)), h('span', { class: 'ev-txt' }, text)), list.firstChild);
    },
    clear() { list.replaceChildren(); n = 0; },
    get count() { return n; },
  };
}

// ------------------------------------------------------------------------------------------
// Strip-chart dock

const PALETTE = ['#60a5fa', '#f472b6', '#34d399', '#fbbf24', '#a78bfa', '#f87171', '#22d3ee', '#a3e635'];

/** Chart definitions for a model. `get(frame, out)` fills `out` (array in series order). */
/** Airspeed below which α / β are not shown (m/s): q = ½ρV² < 10 Pa, so the angles are noise. */
export const V_ALPHA_MIN = 4;
/** |pitch| above which ZYX Euler roll/yaw are ill-conditioned (gimbal lock) and are not displayed. */
export const GIMBAL_PITCH_DEG = 85;

export function chartSpecs(model) {
  const rotors = model?.rotors || [];
  const servos = model?.servos || [];
  const tiltServos = servos.map((s, i) => ({ s, i })).filter(({ s }) => s.kind === 'tilt');
  const surf = servos.map((s, i) => ({ s, i })).filter(({ s }) => s.kind !== 'tilt');
  const W = (model?.mass || 0) * G0;
  // legend labels: rotor names as given ('tilt-R', 'lift-L'); tilt-servo names lose one redundant
  // 'tilt' prefix ('tilt-tilt-R' → 'tilt-R'); 'rotor ' prefixes are dropped
  const short = (n, i) => String(n || `#${i}`).replace(/^rotor\s+/i, '').slice(0, 12);
  const shortServo = (n, i) => short(String(n || `#${i}`).replace(/^tilt[\s-]+(?=\S)/i, ''), i);
  return [
    { id: 'alt', title: 'Altitude & climb rate', series: [{ key: 'alt', label: 'h', unit: 'm', color: PALETTE[0] }, { key: 'vz', label: 'ḣ', unit: 'm/s', color: PALETTE[3], axis: 'y2', width: 1.1 }],
      minSpan: 2, minSpan2: 1, get: (f, o) => { o[0] = f.alt; o[1] = f.vz; } },
    { id: 'speed', title: 'Airspeed & groundspeed', series: [{ key: 'tas', label: 'V', unit: 'm/s', color: PALETTE[0] }, { key: 'gs', label: 'GS', unit: 'm/s', color: PALETTE[2] }, { key: 'w', label: 'wind', unit: 'm/s', color: '#94a3b8', dash: [3, 3], width: 1 }],
      minSpan: 2, get: (f, o) => { o[0] = f.airspeed; o[1] = f.groundspeed; o[2] = f.wind ? Math.hypot(f.wind[0], f.wind[1]) : NaN; } },
    { id: 'att', title: 'Attitude & AoA', series: [{ key: 'th', label: 'θ', unit: '°', color: PALETTE[0] }, { key: 'ph', label: 'φ', unit: '°', color: PALETTE[1] }, { key: 'al', label: 'α', unit: '°', color: PALETTE[3] }],
      // α is undefined at low dynamic pressure (atan2 of tiny velocity components): masked below V_ALPHA_MIN
      minSpan: 4, get: (f, o) => { o[0] = f.euler ? f.euler[1] : NaN; o[1] = f.euler && Math.abs(f.euler[1]) <= GIMBAL_PITCH_DEG ? f.euler[0] : NaN; o[2] = f.airspeed >= V_ALPHA_MIN ? (f.alphaWing ?? f.alpha) : NaN; } },
    tiltServos.length
      ? { id: 'tilt', title: 'Tilt angles', series: [...tiltServos.map(({ s }, k) => ({ key: `t${k}`, label: shortServo(s.name, k), unit: '°', color: PALETTE[k % 8] })), { key: 'chi', label: 'χ', unit: '%', color: '#94a3b8', axis: 'y2', dash: [4, 3], width: 1 }],
        minSpan: 10, y2Range: [0, 100], get: (f, o) => { const sv = f.servos || []; tiltServos.forEach(({ i }, k) => { o[k] = sv[i]; }); o[tiltServos.length] = (f.transition ?? NaN) * 100; } }
      : { id: 'tilt', title: model?.vtolType === 'tailsitter' ? 'Body pitch (tailsitter transition)' : 'Transition progress', series: [{ key: 'chi', label: 'χ', unit: '%', color: PALETTE[0] }, { key: 'th', label: 'θ', unit: '°', color: PALETTE[3], axis: 'y2' }],
        minSpan: 10, yRange: [0, 100], get: (f, o) => { o[0] = (f.transition ?? NaN) * 100; o[1] = f.euler ? f.euler[1] : NaN; } },
    { id: 'rpm', title: 'Rotor speeds', series: rotors.map((r, k) => ({ key: `r${k}`, label: short(r.name, k), unit: 'rpm', color: PALETTE[k % 8], decimals: 0 })),
      minSpan: 200, get: (f, o) => { const rr = f.rotors || []; for (let k = 0; k < rotors.length; k++) o[k] = rr[k] ? rr[k].rpm : NaN; } },
    { id: 'power', title: 'Electrical power & SoC', series: [{ key: 'P', label: 'P', unit: 'W', color: '#e2e8f0', width: 1.8, decimals: 0 }, ...rotors.map((r, k) => ({ key: `p${k}`, label: short(r.name, k), unit: 'W', color: PALETTE[k % 8], width: 1, decimals: 0 })), { key: 'soc', label: 'SoC', unit: '%', color: '#22c55e', axis: 'y2', dash: [5, 3] }],
      minSpan: 100, minSpan2: 5, get: (f, o) => { o[0] = f.Pbus; const rr = f.rotors || []; for (let k = 0; k < rotors.length; k++) o[k + 1] = rr[k] ? rr[k].power : NaN; o[rotors.length + 1] = (f.soc ?? NaN) * 100; } },
    { id: 'lift', title: 'Lift share: wing vs rotors', series: [{ key: 'wl', label: 'wing', unit: 'N', color: PALETTE[0] }, { key: 'rl', label: 'rotors', unit: 'N', color: PALETTE[3] }, { key: 'W', label: 'W', unit: 'N', color: '#64748b', dash: [4, 4], width: 1 }],
      minSpan: 10, get: (f, o) => { o[0] = f.wingLift; o[1] = f.rotorLift; o[2] = W; } },
    { id: 'surf', title: 'Control surface deflections', series: surf.map(({ s }, k) => ({ key: `s${k}`, label: short(s.name, k), unit: '°', color: PALETTE[k % 8] })),
      minSpan: 4, get: (f, o) => { const sv = f.servos || []; surf.forEach(({ i }, k) => { o[k] = sv[i]; }); } },
  ];
}

const DOCK_TABS = [
  { id: 'flight', label: 'Flight', charts: ['alt', 'speed', 'att'] },
  { id: 'transition', label: 'Transition', charts: ['tilt', 'lift', 'surf'] },
  { id: 'power', label: 'Propulsion & power', charts: ['rpm', 'power'] },
  { id: 'all', label: 'All', charts: ['alt', 'speed', 'att', 'tilt', 'rpm', 'power', 'lift', 'surf'] },
];

export function createChartDock(el, { tabsEl, windowS = 60 } = {}) {
  const tabsHost = tabsEl || h('div', { class: 'dock-tabs' });
  const body = h('div', { class: 'dock-body' });
  if (!tabsEl) el.appendChild(tabsHost);
  el.appendChild(body);
  let tab = store.get('dockTab', 'flight');
  if (!DOCK_TABS.some((t) => t.id === tab)) tab = 'flight';
  let charts = [];      // { spec, chart, box, tmp }
  let win = windowS;
  const buttons = DOCK_TABS.map((t) => {
    const b = h('button', { class: `tab${t.id === tab ? ' active' : ''}`, role: 'tab', 'aria-selected': t.id === tab ? 'true' : 'false', onclick: () => setTab(t.id) }, t.label);
    b.dataset.tab = t.id;
    return b;
  });
  const winSel = h('select', { class: 'mini-select', title: 'Chart time window', 'aria-label': 'Chart time window' }, [30, 60, 120, 300].map((s) => h('option', { value: s }, s < 120 ? `${s} s` : `${s / 60} min`)));
  winSel.value = String(win);
  winSel.addEventListener('change', () => { win = Number(winSel.value); for (const c of charts) c.chart.setWindow(win); drawVisible(true); });
  tabsHost.replaceChildren(...buttons, h('span', { class: 'grow' }), h('span', { class: 'muted small' }, 'window'), winSel);

  function setTab(id) {
    tab = id;
    store.set('dockTab', id);
    for (const b of buttons) { const on = b.dataset.tab === id; b.classList.toggle('active', on); b.setAttribute('aria-selected', on ? 'true' : 'false'); }
    layout();
  }

  function layout() {
    const t = DOCK_TABS.find((x) => x.id === tab) || DOCK_TABS[0];
    body.className = `dock-body cols-${t.id === 'all' ? 4 : t.charts.length}`;
    body.replaceChildren(...t.charts.map((id) => charts.find((c) => c.spec.id === id)?.box).filter(Boolean));
    requestAnimationFrame(() => drawVisible(true));
  }

  function build(model) {
    for (const c of charts) c.chart.destroy?.();
    charts = chartSpecs(model).map((spec) => {
      const canvas = h('canvas', { class: 'strip' });
      const box = h('div', { class: 'chart-box' }, canvas);
      const chart = createStripChart(canvas, { title: spec.title, series: spec.series, window: win, yRange: spec.yRange, y2Range: spec.y2Range, minSpan: spec.minSpan, minSpan2: spec.minSpan2, capacity: Math.ceil(300 * 50 * 1.05) });
      return { spec, chart, box, tmp: new Array(spec.series.length).fill(NaN) };
    });
    layout();
  }

  function push(f) {
    for (const c of charts) {
      c.spec.get(f, c.tmp);
      c.chart.push(f.t, c.tmp, f.phase || f.mode);
    }
  }

  function drawVisible(force = false) {
    for (const c of charts) if (c.box.isConnected && (force || c.chart.dirty)) c.chart.draw();
  }

  return {
    build, push, drawVisible,
    clear() { for (const c of charts) c.chart.clear(); drawVisible(true); },
    resize() { drawVisible(true); },
    setTab,
    get tab() { return tab; },
  };
}

export { PHASE_COLORS, fmtPower, fmtPercent, escapeHtml };
