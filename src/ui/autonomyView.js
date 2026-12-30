// Autonomy view (SPEC §7.1, docs/AUTONOMY_SIM.md §3 and §5 "In the browser"): write or load an external controller,
// fly it in the browser against the raw sensor suite, and replay PX4 SITL runs.
//
//   Editor        styled textarea with line numbers; templates (src/ui/autonomy.js TEMPLATES): pass-through logger,
//                 raw-sensor hover hold, built-in controller wrapper; load / save a .js file (or drop it on the page).
//   Options       sensor profile, seed, duration, wind, sensor faults (JSON list), mission map (the bundled Stanford
//                 map or an uploaded sky3-mission-map JSON), thermal and flown-loads monitors, rangefinder, plot channels.
//   Run           createAutonomyRun (autonomy.js) in chunks of ~12 ms of wall time per animation frame, so the page stays
//                 responsive; console.log / ctx.log go to the console pane; an exception or a runaway loop stops the run
//                 with the user-code line number (a SyntaxError's line comes from a <script> probe, since new Function
//                 does not report it). Pages without 'unsafe-eval' (a strict CSP) cannot compile user code: the view says so.
//   Views         live 3-D (a second scene.js instance), 2-D top view of the map (geofence, obstacles, waypoints, the
//                 flown track) and plots of sensor channels against the truth; the final summary (crash, map clearances,
//                 geofence breaches, thermal, loads).
//   PX4           explains the lockstep SITL command line, builds `node scripts/px4-sitl.js run …` for the current design
//                 (parts and map files offered as downloads) and loads a px4-sitl.js `--out run.json` to replay its track,
//                 plots and summary.

import * as P from './panels.js';
import { fmt } from './format.js';
import {
  TEMPLATES, createAutonomyRun, px4Command, parseRunJson, frameFields, mapBounds, BUILTIN_MAPS, SENSOR_CHANNELS, parseFaults,
} from './autonomy.js';
import { loadMissionMap } from '../sim/missionMap.js';

const h = P.h;
/** replaceChildren without the literal "null" text nodes it would make of null / false children. */
const fill = (el, ...kids) => el.replaceChildren(...kids.flat().filter((k) => k != null && k !== false));
const SERIES_COLORS = ['#38bdf8', '#f59e0b', '#22c55e', '#e879f9', '#f87171', '#a3e635', '#fb923c', '#60a5fa'];
const DEFAULT_CHANNELS = ['baro height (m)', 'GNSS north (m)', 'gyro q (deg/s)'];

/** Line plot of named series ({ t: [], v: [] }) on a canvas (truth dashed). */
function drawPlot(canvas, series, { title = '', tMax = null } = {}) {
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const W = Math.max(50, canvas.clientWidth), H = Math.max(50, canvas.clientHeight);
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) { canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr); }
  const g = canvas.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  g.fillStyle = '#0b1018'; g.fillRect(0, 0, W, H);
  const L = 46, R = 8, T = 18, Bm = 20;
  let t0 = Infinity, t1 = -Infinity, v0 = Infinity, v1 = -Infinity;
  for (const s of series) for (let i = 0; i < s.t.length; i++) { const v = s.v[i]; if (!Number.isFinite(v)) continue; t0 = Math.min(t0, s.t[i]); t1 = Math.max(t1, s.t[i]); v0 = Math.min(v0, v); v1 = Math.max(v1, v); }
  g.fillStyle = '#8796ab'; g.font = '11px ui-sans-serif, system-ui, sans-serif';
  g.fillText(title, L, 12);
  if (!(t1 > t0)) { g.fillText('no data yet', L, H / 2); return; }
  if (tMax != null) t1 = Math.max(t1, tMax);
  if (v1 - v0 < 1e-6) { v0 -= 1; v1 += 1; }
  const pad = (v1 - v0) * 0.06; v0 -= pad; v1 += pad;
  const X = (t) => L + ((t - t0) / (t1 - t0)) * (W - L - R), Y = (v) => T + (1 - (v - v0) / (v1 - v0)) * (H - T - Bm);
  g.strokeStyle = '#1e2835'; g.lineWidth = 1;
  for (let k = 0; k <= 4; k++) { const y = T + (k / 4) * (H - T - Bm); g.beginPath(); g.moveTo(L, y); g.lineTo(W - R, y); g.stroke(); g.fillText(fmt(v1 - (k / 4) * (v1 - v0), Math.abs(v1 - v0) < 5 ? 2 : 1), 2, y + 4); }
  g.fillText(`${fmt(t0, 0)} s`, L, H - 5); g.fillText(`${fmt(t1, 0)} s`, W - R - 34, H - 5);
  series.forEach((s, j) => {
    g.strokeStyle = s.color || SERIES_COLORS[j % SERIES_COLORS.length];
    g.setLineDash(s.dash ? [4, 3] : []);
    g.lineWidth = s.dash ? 1 : 1.4;
    g.beginPath();
    const step = Math.max(1, Math.floor(s.t.length / (W * 1.5)));
    let pen = false;
    for (let i = 0; i < s.t.length; i += step) { const v = s.v[i]; if (!Number.isFinite(v)) { pen = false; continue; } const x = X(s.t[i]), y = Y(v); if (pen) g.lineTo(x, y); else { g.moveTo(x, y); pen = true; } }
    g.stroke();
  });
  g.setLineDash([]);
}

/** 2-D top view: north up, east right; fence, obstacles, mission items, home and the track ([n, e, h, t]). */
function drawMap(canvas, map, track, { replay = null } = {}) {
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const W = Math.max(50, canvas.clientWidth), H = Math.max(50, canvas.clientHeight);
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) { canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr); }
  const g = canvas.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.fillStyle = '#0b1018'; g.fillRect(0, 0, W, H);
  const b = mapBounds(map, track);
  const s = Math.min((W - 16) / (b.e1 - b.e0), (H - 16) / (b.n1 - b.n0));
  const cx = (b.e0 + b.e1) / 2, cn = (b.n0 + b.n1) / 2;
  const X = (e) => W / 2 + (e - cx) * s, Y = (n) => H / 2 - (n - cn) * s;
  // scale bar and grid
  const span = (b.e1 - b.e0);
  const step = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000].find((v) => v * s > 60) || 5000;
  g.strokeStyle = '#141c27'; g.lineWidth = 1;
  for (let e = Math.ceil(b.e0 / step) * step; e < b.e1; e += step) { g.beginPath(); g.moveTo(X(e), 0); g.lineTo(X(e), H); g.stroke(); }
  for (let n = Math.ceil(b.n0 / step) * step; n < b.n1; n += step) { g.beginPath(); g.moveTo(0, Y(n)); g.lineTo(W, Y(n)); g.stroke(); }
  g.fillStyle = '#8796ab'; g.font = '11px ui-sans-serif, system-ui, sans-serif';
  g.fillText(`grid ${step} m · N ↑ · ${fmt(span, 0)} m wide`, 6, H - 6);
  if (map) {
    if (map.fence && map.fence.polygon.length) {
      g.strokeStyle = '#ef4444'; g.setLineDash([6, 4]); g.lineWidth = 1.5;
      g.beginPath(); map.fence.polygon.forEach(([n, e], i) => (i ? g.lineTo(X(e), Y(n)) : g.moveTo(X(e), Y(n)))); g.closePath(); g.stroke(); g.setLineDash([]);
    }
    for (const o of map.obstacles || []) {
      g.fillStyle = 'rgba(245,158,11,.55)'; g.strokeStyle = '#f59e0b';
      if (o.type === 'cylinder') { g.beginPath(); g.arc(X(o.c[1]), Y(o.c[0]), Math.max(3, o.r * s), 0, 2 * Math.PI); g.fill(); g.stroke(); }
      else {
        g.save(); g.translate(X(o.c[1]), Y(o.c[0])); g.rotate(o.yaw || 0);
        const w = Math.max(3, o.W * s), l = Math.max(3, o.L * s);
        g.fillRect(-w / 2, -l / 2, w, l); g.strokeRect(-w / 2, -l / 2, w, l); g.restore();
      }
      g.fillStyle = '#fcd34d'; g.fillText(o.name, X(o.c[1]) + 6, Y(o.c[0]) - 4);
    }
    const wps = (map.items || []).filter((it) => it.ne);
    g.strokeStyle = '#64748b'; g.setLineDash([2, 3]); g.beginPath();
    [[0, 0], ...wps.map((it) => it.ne)].forEach(([n, e], i) => (i ? g.lineTo(X(e), Y(n)) : g.moveTo(X(e), Y(n)))); g.stroke(); g.setLineDash([]);
    wps.forEach((it, i) => {
      g.fillStyle = '#e2e8f0'; g.beginPath(); g.arc(X(it.ne[1]), Y(it.ne[0]), 3.5, 0, 2 * Math.PI); g.fill();
      if (it.type === 'loiter' && it.radius) { g.strokeStyle = '#94a3b8'; g.beginPath(); g.arc(X(it.ne[1]), Y(it.ne[0]), it.radius * s, 0, 2 * Math.PI); g.stroke(); }
      g.fillText(`${i + 1} ${it.type}`, X(it.ne[1]) + 5, Y(it.ne[0]) + 12);
    });
  }
  g.fillStyle = '#22c55e'; g.beginPath(); g.arc(X(0), Y(0), 4, 0, 2 * Math.PI); g.fill(); g.fillText('home', X(0) + 6, Y(0) + 4);
  if (track.length > 1) {
    g.strokeStyle = '#38bdf8'; g.lineWidth = 1.8; g.beginPath();
    const st = Math.max(1, Math.floor(track.length / 4000));
    for (let i = 0; i < track.length; i += st) { const p = track[i]; if (i) g.lineTo(X(p[1]), Y(p[0])); else g.moveTo(X(p[1]), Y(p[0])); }
    g.stroke();
    const p = replay != null ? track[Math.min(track.length - 1, replay)] : track[track.length - 1];
    g.fillStyle = '#facc15'; g.beginPath(); g.arc(X(p[1]), Y(p[0]), 4.5, 0, 2 * Math.PI); g.fill();
    g.fillText(`${fmt(p[2], 1)} m`, X(p[1]) + 7, Y(p[0]) - 6);
  }
}

/** Numeric leaves of a summary sub-object (one level of nesting), for compact display. */
function leaves(o, prefix = '', depth = 0, out = []) {
  if (!o || typeof o !== 'object' || out.length > 40) return out;
  for (const [k, v] of Object.entries(o)) {
    if (k === 'events' || k === 'history') continue;
    if (typeof v === 'number' && Number.isFinite(v)) out.push([prefix + k, +v.toPrecision(4)]);
    else if (typeof v === 'string' || typeof v === 'boolean') out.push([prefix + k, String(v)]);
    else if (v && typeof v === 'object' && !Array.isArray(v) && depth < 1) leaves(v, `${prefix}${k}.`, depth + 1, out);
  }
  return out;
}

export function createAutonomyView(root, ctx) {
  const S = {
    code: P.store.get('autonomyCode', null) ?? TEMPLATES[0].code, template: P.store.get('autonomyTemplate', 'pass'),
    profile: 'realistic', seed: 1, duration: 20, wind: 0, windDir: 270, turb: 'none', faults: '', mapId: 'none', maps: { ...BUILTIN_MAPS },
    thermal: false, loads: false, rangefinder: false, channels: DEFAULT_CHANNELS.slice(),
    run: null, raf: 0, lines: [], active: false, replay: null, replayIdx: 0, scene: null, sceneFailed: false, lastDraw: 0, mapObj: null,
  };

  // ---------------------------------------------------------------------------------------- editor
  const tplSel = h('select', { class: 'mini-select', title: 'Controller templates' }, TEMPLATES.map((t) => h('option', { value: t.id, title: t.description }, t.name)));
  tplSel.value = S.template;
  const btnTpl = h('button', { class: 'btn small', title: 'Replace the editor content with the template', onclick: () => loadTemplate(tplSel.value) }, 'Load');
  const btnLoad = h('button', { class: 'btn small', title: 'Open a .js controller file (or drop it on the page)', onclick: () => P.pickTextFile('.js,.mjs,text/javascript').then((t) => setCode(t, 'file')).catch(() => {}) }, 'Open .js');
  const btnSave = h('button', { class: 'btn small', onclick: () => P.downloadText('controller.js', ta.value, 'text/javascript') }, 'Save .js');
  const btnRun = h('button', { class: 'btn small primary', onclick: () => start() }, '▶ Run');
  const btnStop = h('button', { class: 'btn small', disabled: true, onclick: () => stop('stopped by the user') }, '■ Stop');
  const status = h('span', { class: 'muted small av-status' }, 'ready');
  const gutter = h('pre', { class: 'av-gutter', 'aria-hidden': 'true' });
  const ta = h('textarea', { class: 'av-code', spellcheck: 'false', autocomplete: 'off', autocapitalize: 'off', wrap: 'off', 'aria-label': 'Controller code' });
  ta.value = S.code;
  const errBox = h('div', { class: 'av-error', hidden: true, role: 'alert' });
  const conEl = h('pre', { class: 'av-console', 'aria-label': 'Console', tabindex: '0' });
  const editor = h('div', { class: 'av-editor' }, gutter, ta);
  const leftCol = h('section', { class: 'av-left' },
    h('div', { class: 'av-bar' }, tplSel, btnTpl, btnLoad, btnSave, h('div', { class: 'grow' }), btnRun, btnStop),
    h('div', { class: 'av-bar av-bar2' }, status),
    editor, errBox,
    h('div', { class: 'panel-title av-con-title' }, 'Console', h('span', { class: 'grow' }), h('button', { class: 'btn small', onclick: () => { S.lines = []; renderConsole(); } }, 'Clear')), conEl);
  const updGutter = () => {
    const n = ta.value.split('\n').length;
    const errL = S.markLine ?? null;
    let s = '';
    for (let i = 1; i <= n; i++) s += (i === errL ? '▶' : '') + i + '\n';
    gutter.textContent = s;
    gutter.scrollTop = ta.scrollTop;
  };
  ta.addEventListener('input', () => { S.code = ta.value; P.store.set('autonomyCode', ta.value); updGutter(); });
  ta.addEventListener('scroll', () => { gutter.scrollTop = ta.scrollTop; });
  ta.addEventListener('keydown', (e) => {
    e.stopPropagation();
    if (e.key === 'Tab') { e.preventDefault(); const a = ta.selectionStart, b = ta.selectionEnd; ta.setRangeText('  ', a, b, 'end'); ta.dispatchEvent(new Event('input')); }
    if ((e.ctrlKey || e.metaKey) && e.key === 'Enter') { e.preventDefault(); start(); }
  });
  function setCode(code, from = '') {
    ta.value = code; S.code = code; P.store.set('autonomyCode', code); S.synLine = null; S.markLine = null; errBox.hidden = true; updGutter();
    if (!S.run || S.run.state !== 'running') status.textContent = 'ready';
    if (from) P.toast(`Controller loaded${from === 'file' ? ' from file' : ''}`, 'info', 1500);
  }
  function loadTemplate(id) {
    const t = TEMPLATES.find((x) => x.id === id);
    if (!t) return;
    S.template = id; P.store.set('autonomyTemplate', id);
    if (tplSel.value !== id) tplSel.value = id;
    setCode(t.code);
    if (t.duration) { S.duration = t.duration; durIn.value = String(t.duration); }
  }
  function gotoLine(n) {
    const lines = ta.value.split('\n');
    const a = lines.slice(0, n - 1).join('\n').length + (n > 1 ? 1 : 0);
    ta.focus(); ta.setSelectionRange(a, a + (lines[n - 1] || '').length);
    ta.scrollTop = Math.max(0, (n - 4) * 17);
  }

  // ---------------------------------------------------------------------------------------- console
  let conQueued = false;
  function logLine(kind, args) {
    const txt = args.map((a) => (typeof a === 'string' ? a : (() => { try { return JSON.stringify(a, (k, v) => (v instanceof Float64Array || v instanceof Float32Array ? Array.from(v, (x) => +x.toPrecision(5)) : typeof v === 'number' ? +v.toPrecision(6) : v)); } catch { return String(a); } })())).join(' ');
    const t = S.run?.sim?.state?.t;
    S.lines.push({ kind, txt: `${Number.isFinite(t) ? `[${t.toFixed(2)}] ` : ''}${txt}` });
    if (S.lines.length > 2000) S.lines.splice(0, S.lines.length - 1500);
    if (!conQueued) { conQueued = true; requestAnimationFrame(() => { conQueued = false; renderConsole(); }); }
  }
  const sink = { log: (...a) => logLine('log', a), info: (...a) => logLine('log', a), warn: (...a) => logLine('warn', a), error: (...a) => logLine('error', a), debug: (...a) => logLine('log', a) };
  function renderConsole() {
    const atEnd = conEl.scrollTop + conEl.clientHeight >= conEl.scrollHeight - 20;
    conEl.replaceChildren(...S.lines.slice(-400).map((l) => h('div', { class: `av-l av-${l.kind}` }, l.txt)));
    if (atEnd) conEl.scrollTop = conEl.scrollHeight;
  }

  // ---------------------------------------------------------------------------------------- options
  const sel = (opts, val, on) => { const s = h('select', { class: 'mini-select' }, opts.map(([v, l]) => h('option', { value: v }, l))); s.value = val; s.addEventListener('change', () => on(s.value)); return s; };
  const num = (val, on, step = '1', title = '') => { const i = h('input', { type: 'number', class: 'bv-num', value: String(val), step, title }); i.addEventListener('change', () => { const v = Number(i.value); if (Number.isFinite(v)) on(v); }); i.addEventListener('keydown', (e) => e.stopPropagation()); return i; };
  const chk = (val, on, label, title = '') => { const c = h('input', { type: 'checkbox', checked: val }); c.addEventListener('change', () => on(c.checked)); return h('label', { class: 'small av-chk', title }, c, ` ${label}`); };
  const durIn = num(S.duration, (v) => { S.duration = Math.max(1, Math.min(3600, v)); }, '1', 'Simulated seconds');
  const mapSel = h('select', { class: 'mini-select' });
  const renderMapSel = () => { mapSel.replaceChildren(h('option', { value: 'none' }, 'none (transition-test pad)'), ...Object.keys(S.maps).map((k) => h('option', { value: k }, S.maps[k].name ? `${k}: ${S.maps[k].name}` : k))); mapSel.value = S.mapId; };
  mapSel.addEventListener('change', () => { setMap(mapSel.value); });
  renderMapSel();
  const faultsTa = h('textarea', { class: 'av-faults', rows: 2, spellcheck: 'false', placeholder: '[{"sensor":"gnss","type":"off","t0":10,"t1":20}]' });
  faultsTa.addEventListener('keydown', (e) => e.stopPropagation());
  faultsTa.addEventListener('change', () => { S.faults = faultsTa.value; });
  const chanBox = h('div', { class: 'av-chans' }, Object.keys(SENSOR_CHANNELS).map((c) => chk(S.channels.includes(c), (on) => { S.channels = on ? [...new Set([...S.channels, c])] : S.channels.filter((x) => x !== c); drawPlots(true); }, c)));
  const designEl = h('span', { class: 'mono small' });
  const opts = h('div', { class: 'panel av-opts' },
    h('div', { class: 'panel-title' }, 'Run options', h('span', { class: 'grow' }), designEl),
    h('div', { class: 'av-form' },
      h('label', {}, 'Sensors'), sel([['realistic', 'realistic'], ['degraded', 'degraded'], ['ideal', 'ideal']], S.profile, (v) => { S.profile = v; }),
      h('label', {}, 'Seed'), num(S.seed, (v) => { S.seed = Math.round(v); }),
      h('label', {}, 'Duration (s)'), durIn,
      h('label', {}, 'Wind (m/s, from °)'), h('div', { class: 'av-pair' }, num(S.wind, (v) => { S.wind = Math.max(0, v); }, '0.5'), num(S.windDir, (v) => { S.windDir = v; }, '10')),
      h('label', {}, 'Turbulence'), sel([['none', 'none'], ['light', 'light'], ['moderate', 'moderate'], ['severe', 'severe']], S.turb, (v) => { S.turb = v; }),
      h('label', {}, 'Mission map'), h('div', { class: 'av-pair' }, mapSel, h('button', { class: 'btn small', onclick: () => P.pickTextFile('.json,application/json').then((t) => addMap('upload', JSON.parse(t))).catch((e) => e && e.message !== 'no file' && P.toast(`Map: ${e.message}`, 'error')) }, 'Upload…')),
      h('label', {}, 'Sensor faults'), faultsTa,
      h('label', {}, 'Monitors'), h('div', { class: 'av-pair' }, chk(S.thermal, (v) => { S.thermal = v; }, 'thermal'), chk(S.loads, (v) => { S.loads = v; }, 'flown loads'), chk(S.rangefinder, (v) => { S.rangefinder = v; }, 'rangefinder'))),
    h('details', { class: 'av-chan-det' }, h('summary', { class: 'small muted' }, 'Plot channels (sensor vs truth)'), chanBox));

  // ---------------------------------------------------------------------------------------- views
  const view3d = h('div', { class: 'av-3d', 'aria-label': 'Live 3-D view' }, h('div', { class: 'av-3d-note muted small' }, '3-D view starts with the first run'));
  const mapCanvas = h('canvas', { class: 'av-map', 'aria-label': 'Top view' });
  const plotCanvas = h('canvas', { class: 'av-plot', 'aria-label': 'Sensor plots' });
  const sumEl = h('div', { class: 'panel av-summary', hidden: true });
  const px4El = h('div', { class: 'panel av-px4' });
  const rightCol = h('section', { class: 'av-right' }, opts,
    h('div', { class: 'av-views' }, view3d, mapCanvas), plotCanvas, sumEl, px4El);
  root.replaceChildren(h('div', { class: 'av-body' }, leftCol, rightCol));
  updGutter();

  function setMap(id) {
    S.mapId = id; mapSel.value = id;
    try { S.mapObj = id !== 'none' ? loadMissionMap(S.maps[id]) : null; } catch (e) { S.mapObj = null; P.toast(`Map: ${e.message}`, 'error', 6000); }
    drawMapNow(); renderPx4();
  }
  function addMap(name, json) {
    let key = (json.name ? String(json.name) : name).replace(/[^\w.-]+/g, '-').slice(0, 40) || 'map';
    if (BUILTIN_MAPS[key]) key = `${key}-upload`;
    loadMissionMap(json);   // validate first
    S.maps[key] = json;
    renderMapSel();
    setMap(key);
    P.toast(`Mission map "${json.name || key}" loaded`, 'success', 2000);
  }

  // ---------------------------------------------------------------------------------------- run
  /** SyntaxError line: compile the code inside a function in a <script> element and read the error event's line. */
  function syntaxLine(code) {
    return new Promise((resolve) => {
      let line = null;
      const onErr = (ev) => { if (ev.filename === '' || /sky3-probe/.test(ev.filename || '') || ev.lineno) { line = ev.lineno; ev.preventDefault(); } };
      window.addEventListener('error', onErr);
      const s = document.createElement('script');
      s.textContent = `function __sky3_probe__(){\n${code}\n}\n//# sourceURL=sky3-probe.js`;
      try { document.head.appendChild(s); } catch { /* CSP */ }
      s.remove();
      window.removeEventListener('error', onErr);
      resolve(line != null ? Math.max(1, line - 1) : null);
    });
  }
  async function start() {
    if (S.run && S.run.state === 'running') stop('restarted');
    const model = ctx.getModel(), Simulator = ctx.getSimulator();
    if (!model || !Simulator) { P.toast('The real simulator modules are not loaded', 'error'); return; }
    S.replay = null; S.synLine = null; S.markLine = null; errBox.hidden = true; sumEl.hidden = true;
    S.lines = []; renderConsole();
    let faults = [];
    try { faults = parseFaults(S.faults || faultsTa.value); } catch (e) { showError(`Sensor faults: ${e.message}`); return; }
    if (S.loads) { try { await import('../analysis/flownLoads.js'); } catch (e) { showError(`Flown loads unavailable: ${e.message}`); return; } }
    const env = S.wind > 0 || S.turb !== 'none' ? P.envForSim({ ...P.DEFAULT_UI_ENV, wind: { meanSpeed: S.wind, meanDirDeg: S.windDir, turbulence: S.turb, gusts: [] } }) : null;
    try {
      S.run = createAutonomyRun({
        Simulator, model, code: ta.value, sensorProfile: S.profile, faults, seed: S.seed, map: S.mapId !== 'none' ? S.maps[S.mapId] : null,
        env, thermal: S.thermal, loads: S.loads, rangefinder: S.rangefinder, duration: S.duration, console: sink, channels: S.channels,
      });
    } catch (e) {
      S.run = null;
      const isEval = /unsafe-eval|Content Security Policy|EvalError/i.test(String(e && e.message)) || (e && e.name === 'EvalError');
      if (isEval) { showError('This page blocks compiling code (a Content-Security-Policy without \'unsafe-eval\'). Open the simulator from npm start or the plain dist file to run controllers.'); return; }
      if (e instanceof SyntaxError) { S.synLine = await syntaxLine(ta.value); updGutter(); showError(`SyntaxError${S.synLine ? ` (line ${S.synLine})` : ''}: ${e.message}`, S.synLine); return; }
      showError(`${e.message}`, null);
      return;
    }
    if (S.run.state === 'error') { finish(); return; }
    ensure3d(model);
    btnRun.disabled = true; btnStop.disabled = false;
    status.textContent = 'running…';
    updGutter();
    const loop = () => {
      if (!S.run) return;
      const st = S.run.step(12);
      const now = performance.now();
      update3d();
      if (now - S.lastDraw > 200) { S.lastDraw = now; drawMapNow(); drawPlots(); renderStatus(); }
      if (st === 'running') S.raf = requestAnimationFrame(loop);
      else finish();
    };
    S.raf = requestAnimationFrame(loop);
  }
  function stop(reason) {
    if (!S.run) return;
    cancelAnimationFrame(S.raf);
    S.run.stop(reason);
    finish();
  }
  function renderStatus() {
    const r = S.run;
    if (!r) return;
    const t = r.sim.state.t, alt = -r.sim.state.pos[2];
    status.textContent = `${r.state} · t ${t.toFixed(1)} / ${S.duration} s · alt ${alt.toFixed(1)} m · mode ${r.sim.ctrl?.mode ?? r.sim.mode ?? ''} · tick ${r.tickMs.n ? (r.tickMs.sum / r.tickMs.n).toFixed(2) : '0'} ms avg, ${r.tickMs.max.toFixed(1)} max`;
  }
  function showError(msg, line = null) {
    S.markLine = line;
    updGutter();
    errBox.hidden = false;
    fill(errBox, h('b', {}, line ? `Line ${line}: ` : 'Error: '), msg, line ? h('button', { class: 'btn small', onclick: () => gotoLine(line) }, 'Go to line') : null);
    status.textContent = 'error';
    btnRun.disabled = false; btnStop.disabled = true;
  }
  function finish() {
    cancelAnimationFrame(S.raf);
    const r = S.run;
    btnRun.disabled = false; btnStop.disabled = true;
    if (!r) return;
    renderStatus();
    drawMapNow(); drawPlots(true); update3d();
    if (r.state === 'error') { showError(r.error, r.errorLine); updGutter(); if (r.errorStack) logLine('error', [r.errorStack.split('\n').slice(0, 3).join('\n')]); }
    renderSummary(r.summary(), r);
    status.textContent = `${r.state === 'error' ? 'error' : 'finished'} · t ${r.sim.state.t.toFixed(1)} s${r.sim.crashed ? ' · CRASH' : ''}${r.stopReason ? ` · ${r.stopReason}` : ''}`;
  }
  function renderSummary(s, r = null) {
    if (!s) { sumEl.hidden = true; return; }
    const kv = (k, v, cls = '') => h('div', { class: `kv ${cls}` }, h('span', {}, k), h('b', {}, v));
    const items = [
      kv('Outcome', s.crashed ? `CRASH: ${s.crashReason || ''}` : r && r.state === 'error' ? 'stopped by an error' : s.finished ? 'mission completed' : 'time limit / stopped', s.crashed ? 'bad' : 'good'),
      kv('Flight time', `${fmt(s.simTime ?? r?.sim?.state?.t, 1)} s`),
      Number.isFinite(s.totalWh) ? kv('Energy', `${fmt(s.totalWh, 2)} Wh`) : null,
      s.resultStatus ? kv('Simulator status', `${s.resultStatus.status}${s.resultStatus.reasons?.length ? ': ' + s.resultStatus.reasons.slice(0, 2).join('; ') : ''}`) : null,
    ];
    if (s.map) {
      const m = s.map;
      items.push(kv('Map', m.name || ''),
        kv('Min obstacle clearance', Number.isFinite(m.minObstacleClearanceM) ? `${fmt(m.minObstacleClearanceM, 1)} m` : '—'),
        kv('Min terrain clearance', Number.isFinite(m.minTerrainClearanceM) ? `${fmt(m.minTerrainClearanceM, 1)} m` : '— (not over raised terrain)'),
        kv('Geofence breaches', `${m.fenceBreaches}${m.firstBreachT != null ? ` (first at ${fmt(m.firstBreachT, 1)} s)` : ''}`, m.fenceBreaches ? 'bad' : 'good'),
        kv('Max altitude AGL', `${fmt(m.maxAltAGL, 1)} m`));
    }
    const sec = (title, o) => (o ? h('details', {}, h('summary', { class: 'small' }, title), h('div', { class: 'kv-list' }, leaves(o).map(([k, v]) => kv(k, String(v))))) : null);
    fill(sumEl, h('div', { class: 'panel-title' }, s.px4 ? 'PX4 run summary' : 'Run summary'), h('div', { class: 'kv-list' }, items.filter(Boolean)),
      sec('Thermal', s.thermal), sec('Flown loads', s.loads), s.stats ? sec('PX4 bridge statistics', s.stats) : null);
    sumEl.hidden = false;
  }

  // ---------------------------------------------------------------------------------------- 3-D, map, plots
  function ensure3d(model) {
    const sm = ctx.getSceneModule();
    if (S.sceneFailed || !sm || typeof sm.createScene !== 'function') return;
    try {
      if (!S.scene) { view3d.replaceChildren(); S.scene = sm.createScene(view3d, { camera: 'chase', toggles: { forces: false, trail: true, xray: false, wind: true } }); }
      if (S.sceneModel !== model) { S.scene.setModel?.(model); S.sceneModel = model; }
      S.scene.resetTrail?.();
      S.scene.resize?.();
    } catch (e) { console.warn('autonomy 3-D view unavailable', e); S.sceneFailed = true; S.scene = null; view3d.replaceChildren(h('div', { class: 'av-3d-note muted small' }, '3-D view unavailable (WebGL)')); }
  }
  function update3d() {
    if (!S.scene || !S.active) return;
    try {
      if (S.replay) { const f = S.replay.frames[S.replayIdx]; if (f) S.scene.update(null, f); }
      else if (S.run) S.scene.update(S.run.sim.state, S.run.sim.snapshot ? S.run.sim.snapshot() : null);
    } catch (e) { console.warn('autonomy 3-D update', e); }
  }
  function drawMapNow() {
    if (!S.active) return;
    const track = S.replay ? S.replay.track : S.run ? S.run.track : [];
    drawMap(mapCanvas, S.mapObj, track, { replay: S.replay ? Math.round((S.replayIdx / Math.max(1, S.replay.frames.length - 1)) * (S.replay.track.length - 1)) : null });
  }
  function drawPlots() {
    if (!S.active) return;
    if (S.replay) {
      const f = S.replay.field;
      const fr = S.replay.frames;
      const ser = [{ t: fr.map((x) => x.t), v: fr.map((x) => x[f]) }];
      drawPlot(plotCanvas, ser, { title: `PX4 run: ${f}` });
      return;
    }
    const r = S.run;
    if (!r) { drawPlot(plotCanvas, [], { title: 'Sensor channels vs truth (dashed)' }); return; }
    const ser = [];
    let j = 0;
    const names = [...S.channels, ...[...r.series.keys()].filter((k) => !SENSOR_CHANNELS[k] && !/\(truth\)$/.test(k))];
    for (const c of names) {
      const s = r.series.get(c), tr = r.series.get(`${c} (truth)`);
      const color = SERIES_COLORS[j++ % SERIES_COLORS.length];
      if (s) ser.push({ ...s, color });
      if (tr) ser.push({ ...tr, color, dash: true });
    }
    drawPlot(plotCanvas, ser, { title: `${names.join(' · ')} (truth dashed)` });
  }

  // ---------------------------------------------------------------------------------------- PX4
  function renderPx4() {
    const design = ctx.designId();
    const params = ctx.getParams();
    const parts = params && params.parts ? params.parts : null;
    const mapFile = S.mapId === 'none' ? null : BUILTIN_MAPS[S.mapId] ? `maps/${S.mapId}.json` : `${S.mapId}.json`;
    const cmd = px4Command({ design, mapFile, partsFile: parts ? 'parts.json' : null, sensorProfile: S.profile, seed: S.seed, duration: S.duration > 60 ? S.duration : null, thermal: S.thermal, loads: S.loads, rangefinder: S.rangefinder });
    const edited = ctx.isEdited();
    const fieldSel = S.replay ? h('select', { class: 'mini-select' }, frameFields(S.replay.frames).map((f) => h('option', { value: f }, f))) : null;
    if (fieldSel) { fieldSel.value = S.replay.field; fieldSel.addEventListener('change', () => { S.replay.field = fieldSel.value; drawPlots(); }); }
    const slider = S.replay ? h('input', { type: 'range', min: '0', max: String(S.replay.frames.length - 1), value: String(S.replayIdx), class: 'av-slider', 'aria-label': 'Replay time' }) : null;
    if (slider) slider.addEventListener('input', () => { S.replayIdx = Number(slider.value); update3d(); drawMapNow(); replayT.textContent = `t ${fmt(S.replay.frames[S.replayIdx]?.t, 1)} s`; });
    const replayT = h('span', { class: 'mono small' }, S.replay ? `t ${fmt(S.replay.frames[S.replayIdx]?.t, 1)} s` : '');
    fill(px4El, 
      h('div', { class: 'panel-title' }, 'PX4 SITL (lockstep, command line)'),
      h('p', { class: 'small' }, 'The browser runs your JavaScript controller. To fly the real PX4 autopilot against this simulator, run the lockstep SITL bridge from a terminal next to a PX4-Autopilot checkout (built for SITL). It exchanges MAVLink HIL messages with PX4 over TCP 4560 and writes a run file you can load here (docs/AUTONOMY_SIM.md §5).'),
      h('pre', { class: 'av-cmd mono' }, cmd),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn small', onclick: () => { try { navigator.clipboard.writeText(cmd).then(() => P.toast('Command copied', 'success', 1500), () => P.showExportPanel('px4-command.txt', cmd)); } catch { P.showExportPanel('px4-command.txt', cmd); } } }, 'Copy command'),
        parts ? h('button', { class: 'btn small', onclick: () => { const { droneCom, ...pp } = parts; P.downloadText('parts.json', JSON.stringify({ format: 'sky3-parts', ...pp }, null, 2), 'application/json'); } }, 'Download parts.json') : null,
        mapFile && !BUILTIN_MAPS[S.mapId] ? h('button', { class: 'btn small', onclick: () => P.downloadText(mapFile, JSON.stringify(S.maps[S.mapId], null, 2), 'application/json') }, `Download ${mapFile}`) : null,
        h('button', { class: 'btn small primary', onclick: () => P.pickTextFile('.json,application/json').then((t) => loadRun('run.json', JSON.parse(t))).catch((e) => e && e.message !== 'no file' && P.toast(`run.json: ${e.message}`, 'error')) }, 'Load run.json…')),
      edited ? h('p', { class: 'muted small' }, `px4-sitl.js takes a preset or placement id and --parts: parameter edits other than CAD parts are not passed. The command flies ${design}${parts ? ' with your parts' : ''}.`) : null,
      S.replay ? h('div', { class: 'av-replay' },
        h('div', { class: 'btn-row' }, h('b', { class: 'small' }, `Replay: ${S.replay.name}`), h('span', { class: 'muted small' }, `${S.replay.frames.length} frames · ${S.replay.source === 'px4' ? 'PX4 SITL' : 'app export'}${S.replay.reached?.length ? ` · reached ${S.replay.reached.length} items` : ''}`),
          h('span', { class: 'grow' }), h('label', { class: 'small muted' }, 'plot ', fieldSel), h('button', { class: 'btn small', onclick: () => { S.replay = null; renderPx4(); drawMapNow(); drawPlots(); sumEl.hidden = true; } }, 'Close replay')),
        h('div', { class: 'btn-row' }, slider, replayT),
        S.replay.px4Text ? h('details', {}, h('summary', { class: 'small' }, 'PX4 console output'), h('pre', { class: 'av-console' }, String(S.replay.px4Text).slice(-20000))) : null) : null,
    );
  }
  function loadRun(name, obj) {
    const r = parseRunJson(obj);
    const fields = frameFields(r.frames);
    S.replay = { ...r, name, field: fields.includes('alt') ? 'alt' : fields[0], };
    S.replayIdx = r.frames.length - 1;
    if (S.run && S.run.state === 'running') stop('replay loaded');
    const model = ctx.getModel();
    if (model) ensure3d(model);
    renderPx4(); drawMapNow(); drawPlots(); update3d();
    if (r.summary || r.stats) renderSummary({ ...(r.summary || {}), stats: r.stats, px4: r.source === 'px4' });
    P.toast(`Loaded ${name}: ${r.frames.length} frames`, 'success', 2000);
    return true;
  }

  // ---------------------------------------------------------------------------------------- lifecycle
  function show() {
    S.active = true;
    designEl.textContent = ctx.designId();
    if (S.mapObj === null && S.mapId !== 'none') setMap(S.mapId);
    renderPx4();
    requestAnimationFrame(() => { drawMapNow(); drawPlots(); S.scene?.resize?.(); update3d(); });
  }
  function hide() { S.active = false; }
  function resize() { if (!S.active) return; S.scene?.resize?.(); drawMapNow(); drawPlots(); }
  /** A dropped / opened file: .js → editor; map JSON → map; run JSON → replay. */
  async function openFile(name, content) {
    if (/\.m?js$/i.test(name)) { setCode(typeof content === 'string' ? content : await content.text(), 'file'); return 'js'; }
    const j = typeof content === 'string' ? JSON.parse(content) : content;
    if (j && (j.format === 'sky3-mission-map' || j.home)) { addMap(name.replace(/\.json$/i, ''), j); return 'map'; }
    if (j && (Array.isArray(j.log) || Array.isArray(j.frames))) { loadRun(name, j); return 'run'; }
    throw new Error('not a controller (.js), mission map or run.json');
  }

  return {
    show, hide, resize, openFile, start, stop, loadTemplate, setMap,
    get run() { return S.run; }, get lines() { return S.lines; }, get code() { return ta.value; }, set code(v) { setCode(v); },
    set duration(v) { S.duration = v; durIn.value = String(v); },
    get replay() { return S.replay; },
  };
}
