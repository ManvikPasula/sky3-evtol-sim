// Sky 3-1 eVTOL Transition Simulator: application wiring (browser entry point, loaded by index.html).
//
// Boot: the real modules are imported dynamically so the shell keeps working while they are being
// developed (each falls back independently and the top bar shows which back-end is live):
//   presets / schema / builder  ← src/vehicle/{presets,schema,builder}.js   (fallback: mock.js)
//   Simulator, MISSION_TYPES    ← src/sim/{simulator,mission}.js            (fallback: mock simulator)
//   createScene / createHud     ← src/ui/{scene,hud}.js                     (fallback: 2-D placeholder)
//
// Main loop (requestAnimationFrame): when running, the simulation is advanced by
//   Δt_sim = min(Δt_wall, 0.1 s) · speed
// in chunks of ≤ 50 ms of simulated time, with a wall-clock budget of ~24 ms per frame; if the
// physics cannot keep up the remainder is dropped (the sim runs slower than requested) and the
// top bar shows the achieved real-time factor (EMA). The simulator itself integrates with its fixed
// internal step (500 Hz RK4 for the real one), so the chunking does not change the physics.
// New 50 Hz telemetry frames are consumed incrementally (strip charts, phase/energy accumulator);
// scene + HUD update every animation frame, readouts at 10 Hz, charts redraw at 20 Hz, the phase
// table at 2 Hz. Simulator.summary() is called only once a mission has finished or crashed,
// because the real implementation closes its current phase as a side effect.
//
// Manual flight (Mode → Manual, or the "Manual flight" mission): sticks ∈ [−1, 1] are driven by
// the keyboard and slewed at 4 /s (return-to-centre 6 /s) for smooth inputs:
//   W/S pitch (hover: forward/back velocity, FW: speed), A/D roll (hover: lateral velocity,
//   FW: bank), Q/E yaw, R/F throttle (climb/descend; R on the ground commands take-off),
//   T transition toggle, L land, Space run/pause, 1/2/3 cameras, H help.

import {
  fmt, fmtTime, framesToCSV, parseHash, buildHash, hashString, createPhaseAccumulator, describeEvent, DASH,
} from './format.js';
import * as P from './panels.js';
import { createAnalysisView } from './analysisView.js';
import * as mock from './mock.js';
import { phaseColor } from './plots.js';

const $ = (sel) => document.querySelector(sel);
/** Display factor of the 3-D control-surface deflections (scene.SURFACE_EXAGGERATION when the 'surfx' toggle is on). */
const surfaceDisplayGain = () => (app.toggles.surfx ? (app.mods.scene?.SURFACE_EXAGGERATION ?? 3) : 1);
const SPEEDS = [0.25, 0.5, 1, 2, 4, 8, 16];
const CAMERAS = [['chase', 'Chase'], ['orbit', 'Orbit'], ['side', 'Side']];
const TOGGLES = [['hud', 'HUD'], ['forces', 'Forces'], ['trail', 'Trail'], ['xray', 'X-ray'], ['wind', 'Wind'],
  ['surfx', 'Surf \u00d73', 'Draw control-surface deflections 3\u00d7 larger in the 3-D view (display only; the HUD and charts show the true angles)']];

const app = {
  mods: {}, status: {},
  presets: [], schema: [], buildVehicle: null, Simulator: null, missionTypes: null, getPreset: null,
  presetId: null, presetParams: null, params: null, model: null, modelKind: 'mock',
  sim: null, simKind: 'mock', simError: null,
  env: P.store.get('env', P.DEFAULT_UI_ENV), mission: P.store.get('mission', P.DEFAULT_UI_MISSION),
  running: false, speed: P.store.get('speed', 1), uiMode: 'auto',
  toggles: { hud: true, forces: false, trail: true, xray: false, wind: true, surfx: false, ...P.store.get('toggles', {}) }, camera: P.store.get('camera', 'chase'),
  phaseAcc: createPhaseAccumulator(), logIndex: 0, eventIndex: 0, finishHandled: false, summary: null,
  missions: {}, view: 'sim', pendingStep: 0, rtFactor: 0,
  sticks: { roll: 0, pitch: 0, yaw: 0, throttle: 0 }, keys: new Set(),
  scene: null, hud: null, sceneKind: 'none',
};
window.sky3 = app; // handy for debugging from the console

// ------------------------------------------------------------------------------------------
// Module loading

// `load` is a thunk with a LITERAL import() so that scripts/bundle.js can inline the module into dist/*.html
async function tryImport(name, load) {
  try {
    const m = await load();
    app.status[name] = { ok: true };
    return m;
  } catch (e) {
    app.status[name] = { ok: false, reason: String((e && e.message) || e).split('\n')[0] };
    return null;
  }
}

async function loadModules() {
  const [presets, schema, builder, simulator, mission, scene, hud] = await Promise.all([
    tryImport('presets', () => import('../vehicle/presets.js')), tryImport('schema', () => import('../vehicle/schema.js')), tryImport('builder', () => import('../vehicle/builder.js')),
    tryImport('simulator', () => import('../sim/simulator.js')), tryImport('mission', () => import('../sim/mission.js')),
    tryImport('scene', () => import('./scene.js')), tryImport('hud', () => import('./hud.js')),
  ]);
  if (presets && Array.isArray(presets.PRESETS) && presets.PRESETS.length) {
    app.presets = presets.PRESETS;
    const find = (id) => JSON.parse(JSON.stringify(app.presets.find((p) => p.id === id) || app.presets.find((p) => p.recommended) || app.presets[0]));
    app.getPreset = (id) => {
      if (presets.getPreset && app.presets.some((p) => p.id === id)) { try { return presets.getPreset(id); } catch { /* fall through */ } }
      return find(id);
    };
    app.presetSource = 'real';
  } else {
    app.presets = mock.MOCK_PRESETS;
    app.getPreset = mock.mockGetPreset;
    app.presetSource = 'mock';
  }
  app.schemaFor = schema && typeof schema.schemaFor === 'function' && app.presetSource === 'real' ? schema.schemaFor : null;
  if (schema && Array.isArray(schema.PARAM_SCHEMA) && app.presetSource === 'real') app.schema = schema.PARAM_SCHEMA;
  else if (app.presetSource === 'real') { app.schema = mock.fallbackSchemaFor(app.presets); app.schemaSource = 'fallback'; }
  else app.schema = mock.MOCK_SCHEMA;
  app.buildVehicle = builder && app.presetSource === 'real' ? builder.buildVehicle : null;
  app.Simulator = simulator ? simulator.Simulator : null;
  app.missionTypes = mission ? mission.MISSION_TYPES : null;
  app.mods = { scene, hud };
}

// ------------------------------------------------------------------------------------------
// Model + simulator

function buildModel(params, { silent = false } = {}) {
  if (app.buildVehicle) {
    try {
      const t0 = performance.now();
      const model = app.buildVehicle(params);
      app.buildMs = performance.now() - t0;
      return { model, kind: 'real' };
    } catch (e) {
      console.error('buildVehicle failed', e);
      if (!silent) P.toast(`Vehicle builder error: ${e.message}`, 'error', 6000);
      return { model: null, kind: 'error', error: e };
    }
  }
  return { model: mock.mockBuildVehicle(params), kind: 'mock' };
}

function designKey() { return hashString(JSON.stringify({ p: app.params, e: P.envForSim(app.env) })); }

function createSim() {
  const env = P.envForSim(app.env);
  const { missionType, missionOpts } = P.missionForSim(app.mission);
  const opts = { env, missionType, missionOpts, seed: 1 };
  let sim = null;
  app.simError = null;
  if (app.Simulator && app.modelKind === 'real') {
    try { sim = new app.Simulator(app.model, opts); app.simKind = 'real'; } catch (e) {
      console.error('Simulator construction failed, using mock', e);
      app.simError = String(e.message || e);
    }
  }
  if (!sim) { sim = mock.createMockSimulator(app.model, opts); app.simKind = 'mock'; }
  app.sim = sim;
  app.running = false;
  app.finishHandled = false;
  app.summary = null;
  app.logIndex = 0;
  app.eventIndex = 0;
  app.phaseAcc.reset();
  app.pendingStep = 0;
  ui.charts?.clear();
  ui.events?.clear();
  ui.phases?.clear();
  ui.result && (ui.result.hidden = true);
  app.scene?.resetTrail?.();
  if (app.uiMode === 'manual') sim.setManual({ ...app.sticks });
  if (app.simError) ui.events?.note(`Real simulator unavailable (${app.simError}); using mock kinematics.`, 'warn');
  ui.events?.note(app.mission.type === 'manual'
    ? `${app.model.name || app.model.id}: manual flight. Press Run, then R to take off (H for keys).`
    : `${app.model.name || app.model.id}: ${app.mission.type} mission loaded. Press Run Mission.`, 'info', 0);
  updateStatusChips();
  updateButtons();
  consumeTelemetry(true);
}

function setModel(model, kind) {
  app.model = model;
  app.modelKind = kind;
  ui.derived.update(model);
  ui.charts.build(model);
  app.scene?.setModel?.(model);
  app.hud?.setModel?.(model);
  ui.presetBrief();
  createSim();
  analysis?.invalidate();
}

function loadPreset(id, { keepParams = null } = {}) {
  const p = app.getPreset(id);
  app.presetId = p.id;
  app.presetParams = p;
  app.params = keepParams ? JSON.parse(JSON.stringify(keepParams)) : JSON.parse(JSON.stringify(p));
  ui.presetSelect.value = p.id;
  if (app.schemaFor) { try { ui.editor.setSchema(app.schemaFor(app.params)); } catch (e) { console.warn('schemaFor failed, using the full schema', e); } }
  ui.editor.setParams(app.params, app.presetParams);
  let { model, kind } = buildModel(app.params);
  if (!model) { ({ model, kind } = { model: mock.mockBuildVehicle(app.params), kind: 'mock' }); }
  setModel(model, kind);
  P.store.set('preset', p.id);
  writeHash();
}

function onParamsChanged(params) {
  // the number inputs commit on Enter AND on the blur 'change' that follows: a commit without a change must not
  // rebuild the model (that would reset a mission the user has just started)
  if (app.params && JSON.stringify(params) === JSON.stringify(app.params)) return;
  app.params = JSON.parse(JSON.stringify(params));
  const { model, kind } = buildModel(app.params);
  if (!model) return; // keep the previous model; the toast explains the builder error
  const wasRunning = app.running || (app.sim && app.sim.missionStarted && !app.sim.finished);
  setModel(model, kind);
  if (wasRunning) P.toast('Design changed: simulation reset', 'info', 2000);
}

// ------------------------------------------------------------------------------------------
// UI construction

const ui = {};
let analysis = null;

function buildTopbar() {
  // preset selector
  const sel = $('#preset-select');
  sel.replaceChildren(...app.presets.map((p) => P.h('option', { value: p.id }, `${p.name || p.id}${p.recommended ? '  ★' : ''}`)));
  sel.addEventListener('change', () => loadPreset(sel.value));
  ui.presetSelect = sel;
  ui.gallery = P.createPresetGallery($('#gallery'), app.presets, { onSelect: (id) => loadPreset(id) });
  $('#btn-gallery').addEventListener('click', () => ui.gallery.open(app.presetId));

  // view tabs
  for (const b of document.querySelectorAll('.vtab[data-view]')) b.addEventListener('click', () => setView(b.dataset.view));

  // sim controls
  $('#btn-run').addEventListener('click', runMission);
  $('#btn-pause').addEventListener('click', () => { app.running = false; updateButtons(); });
  $('#btn-step').addEventListener('click', stepOnce);
  $('#btn-reset').addEventListener('click', () => { createSim(); });

  const sp = $('#speed');
  sp.replaceChildren(...SPEEDS.map((s) => P.h('option', { value: s }, `${s}×`)));
  if (!SPEEDS.includes(app.speed)) app.speed = 1;
  sp.value = String(app.speed);
  sp.addEventListener('change', () => { app.speed = Number(sp.value); P.store.set('speed', app.speed); });

  for (const b of document.querySelectorAll('[data-mode]')) b.addEventListener('click', () => setUiMode(b.dataset.mode));

  const cams = $('#cameras');
  cams.replaceChildren(...CAMERAS.map(([id, label], i) => P.h('button', { class: `seg${app.camera === id ? ' active' : ''}`, 'data-cam': id, title: `${label} camera (${i + 1})`, onclick: () => setCamera(id) }, label)));
  const tg = $('#toggles');
  tg.replaceChildren(...TOGGLES.map(([id, label, title]) => {
    const b = P.h('button', { class: `toggle${app.toggles[id] ? ' on' : ''}`, 'data-toggle': id, 'aria-pressed': app.toggles[id] ? 'true' : 'false', ...(title ? { title } : {}), onclick: () => {
      app.toggles[id] = !app.toggles[id];
      b.classList.toggle('on', app.toggles[id]);
      b.setAttribute('aria-pressed', app.toggles[id] ? 'true' : 'false');
      P.store.set('toggles', app.toggles);
      app.scene?.setToggles?.({ ...app.toggles });
      if (id === 'hud') app.hud?.setVisible?.(app.toggles.hud);
      if (id === 'surfx') app.hud?.setSurfaceExaggeration?.(surfaceDisplayGain());
    } }, label);
    return b;
  }));

  // export / help
  $('#btn-csv').addEventListener('click', exportCSV);
  $('#btn-json').addEventListener('click', exportJSON);
  $('#btn-help').addEventListener('click', () => { $('#help').hidden = false; $('#help .btn')?.focus(); });
  $('#help').addEventListener('click', (e) => { if (e.target.id === 'help' || e.target.closest('[data-close]')) $('#help').hidden = true; });
}

function buildSidebar() {
  // left tabs
  for (const b of document.querySelectorAll('[data-ltab]')) {
    b.addEventListener('click', () => {
      for (const x of document.querySelectorAll('[data-ltab]')) { const on = x === b; x.classList.toggle('active', on); x.setAttribute('aria-selected', on ? 'true' : 'false'); }
      for (const p of document.querySelectorAll('[data-lpane]')) p.hidden = p.dataset.lpane !== b.dataset.ltab;
      P.store.set('ltab', b.dataset.ltab);
    });
  }
  const lt = P.store.get('ltab', 'vehicle');
  document.querySelector(`[data-ltab="${lt}"]`)?.click();

  ui.presetBrief = () => {
    const p = app.presetParams;
    const host = $('#preset-brief');
    if (!p) return;
    host.replaceChildren(
      P.h('div', { class: 'brief-head' },
        P.h('div', {}, P.h('div', { class: 'brief-name' }, p.name || p.id, p.recommended ? P.h('span', { class: 'badge badge-rec', title: "Team's main design and the lowest reference-mission energy in the trade study (docs/TRADE_STUDY.md). The final choice is the team's: see the Analysis tab for other weightings." }, 'Recommended') : null),
          P.h('div', { class: 'muted small' }, `${p.vtolType || ''} · ${app.model?.rotors?.length ?? '?'} motors · ${app.model?.servos?.length ?? '?'} servos`)),
        P.h('button', { class: 'btn small', onclick: () => ui.gallery.open(app.presetId) }, 'All presets')),
      p.summary ? P.h('p', { class: 'brief-summary' }, p.summary) : null,
      P.h('details', { class: 'brief-more' }, P.h('summary', {}, 'Pros, cons & examples'), P.presetCard(p, { current: true })));
  };

  ui.derived = P.createDerivedPanel($('#derived'));
  ui.editor = P.createParamEditor($('#params'), {
    schema: app.schema,
    onChange: (params) => onParamsChanged(params),
    onImport: (obj) => {
      const match = app.presets.find((p) => p.id === obj.id) || app.presets.find((p) => p.config && p.config === obj.config);
      if (!match) { P.toast('Imported parameters do not match any preset configuration', 'error'); return; }
      loadPreset(match.id, { keepParams: { ...app.getPreset(match.id), ...obj } });
      P.toast(`Imported parameters (${match.name})`, 'success');
    },
  });
  ui.envPanel = P.createEnvironmentPanel($('#env'), { env: app.env, onChange: (e) => { app.env = e; P.store.set('env', e); createSim(); analysis?.invalidate(); } });
  ui.missionPanel = P.createMissionPanel($('#mission'), {
    mission: app.mission, types: app.missionTypes,
    onChange: (m) => {
      app.mission = m; P.store.set('mission', m);
      if (m.type === 'manual') setUiMode('manual', { quiet: true });
      createSim();
    },
  });

  ui.readouts = P.createReadouts($('#readouts'));
  ui.phases = P.createPhaseTable($('#phase-table'));
  ui.events = P.createEventLog($('#events'));
  ui.result = $('#result');
  ui.charts = P.createChartDock($('#dock'), { tabsEl: $('#dock-tabs') });

  $('#btn-collapse-left').addEventListener('click', () => {
    document.body.classList.toggle('left-collapsed');
    P.store.set('leftCollapsed', document.body.classList.contains('left-collapsed'));
    setTimeout(onResize, 220);
  });
  if (P.store.get('leftCollapsed', false)) document.body.classList.add('left-collapsed');

  // dock resize handle
  const handle = $('#dock-handle');
  const setDockH = (px) => document.documentElement.style.setProperty('--dock-h', `${px}px`);
  setDockH(P.store.get('dockH', 230));
  handle.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    handle.setPointerCapture(e.pointerId);
    const startY = e.clientY;
    const startH = $('#dock-wrap').getBoundingClientRect().height;
    const move = (ev) => {
      const hgt = Math.max(150, Math.min(window.innerHeight * 0.65, startH - (ev.clientY - startY)));
      setDockH(hgt);
      onResize();
    };
    const up = () => { handle.removeEventListener('pointermove', move); handle.removeEventListener('pointerup', up); P.store.set('dockH', $('#dock-wrap').getBoundingClientRect().height); };
    handle.addEventListener('pointermove', move);
    handle.addEventListener('pointerup', up);
  });
}

// ------------------------------------------------------------------------------------------
// Scene / HUD (other module) with graceful placeholder

async function setupScene() {
  const vp = $('#viewport');
  const hudEl = $('#hud');
  const sm = app.mods.scene;
  if (sm && typeof sm.createScene === 'function') {
    try {
      app.scene = sm.createScene(vp, { camera: app.camera, toggles: { ...app.toggles } });
      app.sceneKind = '3d';
    } catch (e) {
      console.error('createScene failed', e);
      app.status.scene = { ok: false, reason: String(e.message || e) };
    }
  }
  if (!app.scene) { app.scene = createFallbackView(vp); app.sceneKind = 'placeholder'; }
  try { app.scene.setToggles?.({ ...app.toggles }); app.scene.setCamera?.(app.camera); } catch (e) { console.warn(e); }
  const hm = app.mods.hud;
  if (hm && typeof hm.createHud === 'function') {
    try { app.hud = hm.createHud(hudEl); } catch (e) { console.error('createHud failed', e); app.status.hud = { ok: false, reason: String(e.message || e) }; }
  }
  if (!app.hud) app.hud = createFallbackHud(hudEl);
  app.hud.setVisible?.(app.toggles.hud !== false);
  app.hud.setSurfaceExaggeration?.(surfaceDisplayGain());
  if (app.model) app.hud.setModel?.(app.model);
}

/** 2-D top-down placeholder implementing the scene API (used until src/ui/scene.js exists). */
function createFallbackView(container) {
  const canvas = P.h('canvas', { class: 'fallback-canvas' });
  const note = P.h('div', { class: 'fallback-note' }, '3-D scene module not loaded: 2-D map view');
  container.append(canvas, note);
  let trail = [];
  let lastState = null, lastFrame = null;
  let toggles = {};
  let scaleM = 60;
  function draw() {
    const dpr = window.devicePixelRatio || 1;
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
    const c = canvas.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    const g = c.createLinearGradient(0, 0, 0, h);
    g.addColorStop(0, '#0b1220'); g.addColorStop(1, '#111827');
    c.fillStyle = g; c.fillRect(0, 0, w, h);
    const p = lastState?.pos || [0, 0, 0];
    // auto-scale so the trail fits (north up, east right)
    let ext = 40;
    for (const q of trail) ext = Math.max(ext, Math.abs(q[0] - p[0]) * 1.1, Math.abs(q[1] - p[1]) * 1.1);
    scaleM += (Math.min(ext, 2000) - scaleM) * 0.05;
    const s = (Math.min(w, h) * 0.45) / scaleM;
    const X = (e) => w / 2 + (e - p[1]) * s, Y = (n) => h / 2 - (n - p[0]) * s;
    // grid
    const step = [5, 10, 20, 50, 100, 200, 500, 1000].find((v) => v * s > 60) || 1000;
    c.strokeStyle = 'rgba(148,163,184,0.10)'; c.lineWidth = 1;
    for (let e = Math.floor((p[1] - w / s) / step) * step; e < p[1] + w / s; e += step) { c.beginPath(); c.moveTo(X(e), 0); c.lineTo(X(e), h); c.stroke(); }
    for (let n = Math.floor((p[0] - h / s) / step) * step; n < p[0] + h / s; n += step) { c.beginPath(); c.moveTo(0, Y(n)); c.lineTo(w, Y(n)); c.stroke(); }
    c.fillStyle = 'rgba(148,163,184,0.6)'; c.font = '11px system-ui'; c.fillText(`grid ${step} m`, 12, h - 12);
    // pad
    c.strokeStyle = 'rgba(250,204,21,0.7)'; c.beginPath(); c.arc(X(0), Y(0), Math.max(4, 3 * s), 0, Math.PI * 2); c.stroke();
    c.fillStyle = 'rgba(250,204,21,0.8)'; c.fillText('H', X(0) - 3, Y(0) + 4);
    // trail coloured by phase
    if (toggles.trail !== false) {
      c.lineWidth = 2;
      for (let i = 1; i < trail.length; i++) {
        c.strokeStyle = phaseColor(trail[i][3]);
        c.beginPath(); c.moveTo(X(trail[i - 1][1]), Y(trail[i - 1][0])); c.lineTo(X(trail[i][1]), Y(trail[i][0])); c.stroke();
      }
    }
    // aircraft
    const psi = lastFrame?.euler ? (lastFrame.euler[2] * Math.PI) / 180 : 0;
    c.save(); c.translate(X(p[1]), Y(p[0])); c.rotate(psi);
    c.fillStyle = '#e2e8f0'; c.beginPath(); c.moveTo(0, -14); c.lineTo(9, 10); c.lineTo(0, 5); c.lineTo(-9, 10); c.closePath(); c.fill();
    c.restore();
    // wind arrow
    if (toggles.wind !== false && lastFrame?.wind) {
      const wv = lastFrame.wind, ws = Math.hypot(wv[0], wv[1]);
      if (ws > 0.2) {
        const ux = wv[1] / ws, uy = -wv[0] / ws, L = 18 + 4 * Math.min(ws, 10);
        const x0 = w - 50, y0 = 50;
        c.strokeStyle = '#38bdf8'; c.lineWidth = 2;
        c.beginPath(); c.moveTo(x0 - ux * L / 2, y0 - uy * L / 2); c.lineTo(x0 + ux * L / 2, y0 + uy * L / 2); c.stroke();
        c.fillStyle = '#38bdf8'; c.fillText(`${ws.toFixed(1)} m/s`, x0 - 22, y0 + 34);
      }
    }
    // side altitude gauge
    const alt = lastFrame?.alt ?? 0;
    c.fillStyle = 'rgba(148,163,184,0.15)'; c.fillRect(w - 18, 80, 6, h - 160);
    const amax = Math.max(40, ...trail.map((q) => -q[2]));
    c.fillStyle = '#60a5fa'; c.fillRect(w - 18, 80 + (h - 160) * (1 - alt / amax), 6, 3);
  }
  return {
    setModel() { trail = []; },
    update(state, frame) {
      lastState = state; lastFrame = frame;
      if (state && frame) {
        const l = trail[trail.length - 1];
        if (!l || Math.hypot(state.pos[0] - l[0], state.pos[1] - l[1], state.pos[2] - l[2]) > 0.5) trail.push([state.pos[0], state.pos[1], state.pos[2], frame.phase]);
        if (trail.length > 6000) trail.splice(0, 1000);
      }
      draw();
    },
    setCamera() {}, setToggles(t) { toggles = { ...toggles, ...t }; draw(); },
    resetTrail() { trail = []; draw(); }, resize: draw,
  };
}

function createFallbackHud(el) {
  const box = P.h('div', { class: 'hud-fallback' });
  el.replaceChildren(box);
  return {
    update(f) {
      if (!f) return;
      box.textContent = `${(f.mode || '').toUpperCase()}   ALT ${fmt(f.alt, 1)} m   V ${fmt(f.airspeed, 1)} m/s   P ${fmt(f.Pbus, 0)} W`;
    },
  };
}

// ------------------------------------------------------------------------------------------
// Controls

/** Apply debounced parameter / environment / mission edits now (a click on Run blurs the edited input; its debounced
 *  commit would otherwise rebuild the sim ~0.2 s after the mission started and silently stop it). */
function flushPendingEdits() {
  ui.editor?.flush?.();
  ui.envPanel?.flush?.();
  ui.missionPanel?.flush?.();
}

function runMission() {
  flushPendingEdits();
  const sim = app.sim;
  if (!sim) return;
  if (sim.finished || sim.crashed) createSim();
  const s = app.sim;
  if (app.mission.type !== 'manual' && !s.missionStarted) {
    if (app.uiMode === 'manual') setUiMode('auto', { quiet: true });
    s.start();
  }
  app.running = true;
  updateButtons();
}

function stepOnce() {
  flushPendingEdits();
  if (!app.sim) return;
  if (app.sim.finished || app.sim.crashed) return;
  if (app.mission.type !== 'manual' && !app.sim.missionStarted && app.uiMode === 'auto') app.sim.start();
  app.running = false;
  app.pendingStep += 0.1;
  updateButtons();
}

function setUiMode(mode, { quiet = false } = {}) {
  app.uiMode = mode;
  for (const b of document.querySelectorAll('[data-mode]')) { const on = b.dataset.mode === mode; b.classList.toggle('active', on); b.setAttribute('aria-pressed', on ? 'true' : 'false'); }
  document.body.classList.toggle('manual', mode === 'manual');
  if (!app.sim) return;
  if (mode === 'manual') {
    app.sim.setManual({ ...app.sticks });
    if (app.sim.missionStarted) { app.sim.missionStarted = false; ui.events.note('Manual takeover: mission suspended', 'warn', app.sim.state?.t ?? 0); }
    if (!quiet) P.toast('Manual control: R take-off/climb · W/S A/D · Q/E yaw · T transition · L land', 'info', 5000);
  } else {
    app.sim.setManual(null);
    if (!quiet) P.toast('Auto: the flight controller holds position / course. Press Run Mission to (re)start the mission.', 'info', 4000);
  }
  updateButtons();
}

function setCamera(id) {
  app.camera = id;
  P.store.set('camera', id);
  for (const b of document.querySelectorAll('[data-cam]')) b.classList.toggle('active', b.dataset.cam === id);
  app.scene?.setCamera?.(id);
}

function setView(v) {
  app.view = v;
  for (const b of document.querySelectorAll('.vtab[data-view]')) { const on = b.dataset.view === v; b.classList.toggle('active', on); b.setAttribute('aria-selected', on ? 'true' : 'false'); }
  $('#view-sim').hidden = v !== 'sim';
  $('#view-analysis').hidden = v !== 'analysis';
  $('#toolbar').hidden = v !== 'sim';
  document.body.dataset.view = v;
  if (v === 'analysis') analysis?.show(); else { analysis?.hide(); requestAnimationFrame(onResize); }
  writeHash();
}

function updateButtons() {
  const s = app.sim;
  const started = s && (s.missionStarted || (s.state && s.state.t > 0));
  const done = s && (s.finished || s.crashed);
  const run = $('#btn-run');
  run.textContent = done ? '↻ Fly again' : app.running ? '● Running' : started ? '▶ Resume' : '▶ Run Mission';
  run.classList.toggle('running', app.running);
  $('#btn-pause').disabled = !app.running;
  $('#btn-step').disabled = !!done;
}

function updateBanner() {
  const failed = Object.entries(app.status).filter(([, v]) => !v.ok).map(([k, v]) => `${k} (${v.reason})`);
  if (app.simError) failed.push(`simulator (${app.simError})`);
  if (app.presetSource === 'mock') failed.push('vehicle presets');
  let b = $('#mock-banner');
  if (!failed.length) { b?.remove(); return; }
  if (!b) { b = P.h('div', { id: 'mock-banner', class: 'mock-banner', role: 'alert' }); document.body.prepend(b); }
  b.textContent = `Warning: running with MOCK fallback because real modules failed to load: ${failed.join('; ')}. Results are not physical.`;
}

function updateStatusChips() {
  updateBanner();
  const chip = $('#chip-physics');
  const real = app.simKind === 'real' && app.modelKind === 'real';
  chip.className = `chip ${real ? 'chip-ok' : 'chip-warn'}`;
  chip.textContent = real ? 'Physics: 6-DOF' : 'Physics: MOCK';
  const lines = Object.entries(app.status).map(([k, v]) => `${k}: ${v.ok ? 'loaded' : 'missing (' + v.reason + ')'}`);
  if (app.simError) lines.push(`simulator: ${app.simError}`);
  chip.title = `${real ? 'Full simulator: 500 Hz RK4 rigid body + rotors + battery, INDI controller.' : 'Mock kinematics (UI development fallback). The real modules are not available:'}\n${lines.join('\n')}`;
  const sc = $('#chip-scene');
  sc.className = `chip ${app.sceneKind === '3d' ? 'chip-ok' : 'chip-warn'}`;
  sc.textContent = app.sceneKind === '3d' ? 'Scene: 3-D' : 'Scene: 2-D';
  sc.title = app.status.scene?.ok ? 'three.js scene (src/ui/scene.js)' : `Placeholder: ${app.status.scene?.reason || ''}`;
}

// ------------------------------------------------------------------------------------------
// Keyboard (manual flight + shortcuts)

const KEYMAP = { KeyW: ['pitch', 1], KeyS: ['pitch', -1], KeyD: ['roll', 1], KeyA: ['roll', -1], KeyE: ['yaw', 1], KeyQ: ['yaw', -1], KeyR: ['throttle', 1], KeyF: ['throttle', -1] };

function isTyping(e) {
  const t = e.target;
  return t && (t.tagName === 'INPUT' || t.tagName === 'SELECT' || t.tagName === 'TEXTAREA' || t.isContentEditable);
}

function onKeyDown(e) {
  if (e.key === 'Escape') { $('#help').hidden = true; return; }
  if (isTyping(e) || e.ctrlKey || e.metaKey || e.altKey) return;
  if (app.view !== 'sim') return;
  if (KEYMAP[e.code]) {
    e.preventDefault();
    if (app.uiMode !== 'manual') setUiMode('manual');
    app.keys.add(e.code);
    if (e.code === 'KeyR' && !e.repeat) {
      const f = app.sim?.snapshot?.();
      if (f && (f.mode === 'ground' || f.mode === 'landed')) {
        if (app.sim.finished || app.sim.crashed) createSim();
        app.sim.command('takeoff', { alt: Math.min(app.mission.takeoffAlt || 15, 30) });
        app.running = true;
        ui.events.note('Manual take-off commanded', 'phase', f.t);
        updateButtons();
      }
    }
    return;
  }
  switch (e.code) {
    case 'Space': e.preventDefault(); if (app.running) { app.running = false; updateButtons(); } else if (app.uiMode === 'manual') { app.running = true; updateButtons(); } else runMission(); break;
    case 'KeyT': toggleTransition(); break;
    case 'KeyL':
      // the manual sticks override the controller's descent setpoint, so hand control back to the autopilot to land
      if (app.uiMode === 'manual') setUiMode('auto', { quiet: true });
      app.sim?.command('land'); ui.events.note('Land commanded (autopilot)', 'phase', app.sim?.state?.t ?? 0);
      if (app.sim && !app.running && !(app.sim.finished || app.sim.crashed)) { app.running = true; updateButtons(); }
      break;
    case 'Digit1': case 'Digit2': case 'Digit3': setCamera(CAMERAS[Number(e.code.slice(5)) - 1][0]); break;
    case 'KeyH': $('#help').hidden = !$('#help').hidden; break;
    default: break;
  }
}

/** T key: hover <-> fixed-wing. Simulator.command('transition') only knows mode 'hover', but in manual flight the
 *  controller stays in its 'takeoff' (climb) mode, so request the front transition explicitly from there. */
function toggleTransition() {
  const sim = app.sim;
  if (!sim) return;
  const mode = sim.ctrl?.mode ?? sim.snapshot?.()?.mode;
  const alt = -(sim.state?.pos?.[2] ?? 0);
  if (mode === 'takeoff' && alt > 3 && sim.ctrl?._heading) sim.command('front', { heading: sim.ctrl._heading(sim.state.q) });
  else if (mode === 'ground' || mode === 'landed' || mode === 'spinup' || mode === 'land') { ui.events.note('Transition needs the aircraft airborne in hover', 'warn', sim.state?.t ?? 0); return; }
  else sim.command('transition');
  ui.events.note('Transition toggle', 'phase', sim.state?.t ?? 0);
}

function onKeyUp(e) { app.keys.delete(e.code); }

function updateSticks(dt) {
  const target = { roll: 0, pitch: 0, yaw: 0, throttle: 0 };
  for (const k of app.keys) { const m = KEYMAP[k]; if (m) target[m[0]] += m[1]; }
  let changed = false;
  for (const ax of Object.keys(target)) {
    const tgt = Math.max(-1, Math.min(1, target[ax]));
    const cur = app.sticks[ax];
    const rate = Math.abs(tgt) > Math.abs(cur) || Math.sign(tgt) !== Math.sign(cur) ? 4 : 6;
    const nv = cur + Math.max(-rate * dt, Math.min(rate * dt, tgt - cur));
    if (nv !== cur) { app.sticks[ax] = Math.abs(nv) < 1e-3 ? 0 : nv; changed = true; }
  }
  if (app.uiMode === 'manual' && app.sim) {
    // Ground interlock (as on RC flight controllers): while the aircraft is still within 1 m of the pad the
    // roll / pitch / yaw sticks are not passed on, otherwise a forward-velocity command makes it skid along the
    // ground and "crash" at take-off. Throttle (climb) always passes through.
    const grounded = (-(app.sim.state?.pos?.[2] ?? -99)) < 1.0;
    app.sim.setManual(grounded ? { ...app.sticks, roll: 0, pitch: 0, yaw: 0 } : { ...app.sticks });
  }
  if (changed) renderSticks();
}

function renderSticks() {
  const s = app.sticks;
  const el = $('#sticks');
  if (!el) return;
  el.querySelector('.stick-l i').style.transform = `translate(${s.yaw * 14}px, ${-s.throttle * 14}px)`;
  el.querySelector('.stick-r i').style.transform = `translate(${s.roll * 14}px, ${-s.pitch * 14}px)`;
}

// ------------------------------------------------------------------------------------------
// Telemetry consumption + main loop

function consumeTelemetry(force = false) {
  const sim = app.sim;
  if (!sim) return;
  const log = sim.log;
  if (log.length < app.logIndex) { app.logIndex = 0; app.phaseAcc.reset(); ui.charts.clear(); }
  for (; app.logIndex < log.length; app.logIndex++) {
    const f = log[app.logIndex];
    ui.charts.push(f);
    app.phaseAcc.push(f);
  }
  if (force) { ui.phases.update(app.phaseAcc.rows()); ui.charts.drawVisible(true); }
}

function checkFinished() {
  const sim = app.sim;
  if (!sim || app.finishHandled || !(sim.finished || sim.crashed)) return;
  app.finishHandled = true;
  app.running = false;
  consumeTelemetry(true);
  app.eventIndex = ui.events.sync(sim.events, app.eventIndex);
  let summary = null;
  try { summary = sim.summary(); } catch (e) { console.error(e); }
  app.summary = summary;
  const type = P.missionForSim(app.mission).missionType;
  const key = designKey();
  app.missions[key] = { ...(app.missions[key] || {}), [type]: { summary, log: sim.log } };
  renderResult(summary);
  updateButtons();
  P.toast(sim.crashed ? `Crashed: ${sim.crashReason || summary?.crashReason || ''}` : 'Mission complete', sim.crashed ? 'error' : 'success', 4000);
  analysis?.missionsChanged();
}

function renderResult(s) {
  const el = ui.result;
  if (!s) { el.hidden = true; return; }
  const kv = (k, v, cls = '') => P.h('div', { class: `kv ${cls}` }, P.h('span', {}, k), P.h('b', {}, v));
  const td = s.touchdownVz;
  const items = [
    kv('Outcome', s.crashed ? `CRASH: ${s.crashReason || ''}` : s.finished ? 'completed' : 'incomplete', s.crashed ? 'bad' : 'good'),
    kv('Flight time', fmtTime(s.simTime)),
    kv('Energy', `${fmt(s.totalWh, 2)} Wh`),
  ];
  if (Number.isFinite(td)) items.push(kv('Touchdown', `${fmt(Math.abs(td), 2)} m/s`, Math.abs(td) <= 1.5 ? 'good' : 'bad'));
  if (Number.isFinite(s.maxNzAir)) {
    // airborne body-z load factor (gear contact excluded, like the live read-out and the SKY3-004 check); the
    // all-phase peak incl. the touchdown impulse is reported separately so it is not mistaken for a flight load
    items.push(kv('Load factor (airborne)', `${fmt(s.minNzAir, 2)} … ${fmt(s.maxNzAir, 2)} g`));
    if (Number.isFinite(s.maxNz) && s.maxNz > s.maxNzAir + 0.05) items.push(kv('Peak n_z incl. touchdown', `${fmt(s.maxNz, 2)} g`));
  } else if (Number.isFinite(s.maxNz)) items.push(kv('Load factor', `${fmt(s.minNz, 2)} … ${fmt(s.maxNz, 2)} g`));
  if (s.front) items.push(kv('Front transition', `${fmt(s.front.duration, 1)} s · ${fmt(s.front.energyWh, 2)} Wh · alt. loss ${fmt(Math.max(0, s.front.altLoss), 1)} m`));
  if (s.back) items.push(kv('Back transition', `${fmt(s.back.duration, 1)} s · ${fmt(s.back.energyWh, 2)} Wh`));
  if (Number.isFinite(s.cruiseAvgPowerW)) items.push(kv('Cruise power', `${fmt(s.cruiseAvgPowerW, 0)} W avg`));
  if (Number.isFinite(s.hoverAvgPowerW)) items.push(kv('Hover power', `${fmt(s.hoverAvgPowerW, 0)} W avg`));
  if (s.gustHold) items.push(kv('Gust hold', `max ${fmt(s.gustHold.maxM, 2)} m · rms ${fmt(s.gustHold.rmsM, 2)} m`, s.gustHold.maxM < 2 ? 'good' : 'bad'));
  el.replaceChildren(P.h('div', { class: 'panel-title' }, 'Mission result', app.simKind === 'mock' ? P.h('span', { class: 'badge' }, 'mock') : null), P.h('div', { class: 'kv-list' }, items));
  el.hidden = false;
}

let lastNow = 0;
let accRO = 0, accChart = 0, accPhase = 0, accEv = 0;

function frame(now) {
  const dtWall = Math.min(0.1, Math.max(0, (now - (lastNow || now)) / 1000));
  lastNow = now;
  const sim = app.sim;
  if (sim) {
    updateSticks(dtWall);
    let want = 0;
    if (app.running && !(sim.finished || sim.crashed)) want = dtWall * app.speed;
    if (app.pendingStep > 0) { want += app.pendingStep; app.pendingStep = 0; }
    if (want > 0) {
      const t0 = performance.now();
      const tSim0 = sim.state?.t ?? 0;
      while (want > 1e-9) {
        const h = Math.min(want, 0.05);
        try { sim.step(h); } catch (e) {
          console.error('Simulation step failed', e);
          app.running = false;
          P.toast(`Simulation error: ${e.message}`, 'error', 6000);
          break;
        }
        want -= h;
        if (sim.finished || sim.crashed) break;
        if (performance.now() - t0 > 24) break;
      }
      const adv = (sim.state?.t ?? 0) - tSim0;
      if (dtWall > 0 && app.running) app.rtFactor += ((adv / dtWall) - app.rtFactor) * 0.1;
      consumeTelemetry();
      checkFinished();
    }
    const snap = sim.snapshot ? sim.snapshot() : null;
    if (snap && app.view === 'sim') {
      try { app.scene?.update?.(sim.state, snap); } catch (e) { console.error('scene.update', e); app.scene = createFallbackView($('#viewport')); app.sceneKind = 'placeholder'; updateStatusChips(); }
      try { app.hud?.update?.(snap); } catch (e) { console.error('hud.update', e); }
    }
    accRO += dtWall; accChart += dtWall; accPhase += dtWall; accEv += dtWall;
    if (accRO >= 0.1 && snap) { accRO = 0; ui.readouts.update(snap); updateClock(snap); }
    if (accChart >= 0.05 && app.view === 'sim') { accChart = 0; ui.charts.drawVisible(); }
    if (accPhase >= 0.5) { accPhase = 0; ui.phases.update(app.phaseAcc.rows()); }
    if (accEv >= 0.1) { accEv = 0; app.eventIndex = ui.events.sync(sim.events, app.eventIndex); }
  }
  requestAnimationFrame(frame);
}

function updateClock(f) {
  const rt = app.running ? `${fmt(app.rtFactor, app.rtFactor < 10 ? 2 : 1)}× RT` : app.sim?.finished ? 'finished' : app.sim?.crashed ? 'crashed' : 'paused';
  const clock = $('#sim-clock');
  const txt = `t ${fmtTime(f.t)}`;
  if (clock.textContent !== txt) clock.textContent = txt;
  const r = $('#sim-rt');
  if (r.textContent !== rt) r.textContent = rt;
  r.classList.toggle('lagging', app.running && app.rtFactor < app.speed * 0.8);
}

// ------------------------------------------------------------------------------------------
// Export / URL

function exportCSV() {
  const sim = app.sim;
  if (!sim || !sim.log.length) { P.toast('No telemetry yet', 'warn'); return; }
  const type = P.missionForSim(app.mission).missionType;
  const comment = `Sky 3-1 eVTOL telemetry; design ${app.model.name || app.model.id} (${app.presetId}); mission ${type}; ${app.simKind === 'real' ? '6-DOF simulator' : 'MOCK kinematics'}; 50 Hz; SI units except euler/omega/alpha/beta/servos/tiltDeg in deg (deg/s); vz positive up; pos NED m; exported ${new Date().toISOString()}; battTempC pack temperature degC, battIcell per-cell current A, battCurrentRatio = battIcell / rated cell current, battOverCurrent / battPowerLimited 0/1 flags (columns present when the telemetry carries them)`;
  P.downloadText(`sky3-${app.presetId}-${type}-telemetry.csv`, framesToCSV(sim.log, { comment }), 'text/csv');
}

function exportJSON() {
  const sim = app.sim;
  const out = {
    app: 'Sky 3-1 eVTOL Transition Simulator', exportedAt: new Date().toISOString(),
    backend: { physics: app.simKind, model: app.modelKind },
    presetId: app.presetId, params: app.params,
    environment: P.envForSim(app.env), mission: P.missionForSim(app.mission),
    model: app.model ? { id: app.model.id, name: app.model.name, mass: app.model.mass, cgDatum: app.model.cgDatum, ref: app.model.ref, derived: app.model.derived, rotors: app.model.rotors?.length, servos: app.model.servos?.length } : null,
    summary: app.summary || (sim ? { live: true, simTime: sim.state?.t, phases: app.phaseAcc.rows() } : null),
    events: sim ? sim.events.map((e) => ({ ...e, text: describeEvent(e).text })) : [],
  };
  P.downloadText(`sky3-${app.presetId}-design.json`, JSON.stringify(out, (k, v) => (v instanceof Float64Array ? Array.from(v) : v), 2), 'application/json');
}

function writeHash() {
  const h = buildHash({ preset: app.presetId, view: app.view === 'analysis' ? 'analysis' : undefined });
  try { if (location.hash !== h) history.replaceState(null, '', h || location.pathname + location.search); } catch { /* sandboxed / opaque origin */ }
}

function onHashChange() {
  const hs = parseHash(location.hash);
  if (hs.preset && hs.preset !== app.presetId && app.presets.some((p) => p.id === hs.preset)) loadPreset(hs.preset);
  const v = hs.view === 'analysis' ? 'analysis' : 'sim';
  if (v !== app.view) setView(v);
}

function onResize() {
  app.scene?.resize?.();
  ui.charts?.resize();
  analysis?.resize();
}

// ------------------------------------------------------------------------------------------
// Boot

async function boot() {
  $('#boot-msg') && ($('#boot-msg').textContent = 'Loading modules…');
  await loadModules();
  buildTopbar();
  buildSidebar();
  await setupScene();
  analysis = createAnalysisView($('#view-analysis'), {
    getModel: () => app.model, getParams: () => app.params, getEnv: () => P.envForSim(app.env),
    getPresets: () => app.presets.map((p) => app.getPreset(p.id)), currentPresetId: () => app.presetId,
    isUnmodifiedPreset: () => JSON.stringify(app.params) === JSON.stringify(app.presetParams),
    designKey: () => designKey(),
    getMissions: () => {
      const m = { ...(app.missions[designKey()] || {}) };
      if (app.sim && app.sim.log.length > 50 && ['transition-test', 'circuit', 'endurance-sample'].includes(app.mission.type)) m.live = { log: app.sim.log };
      return m;
    },
    loadPreset: (id) => { loadPreset(id); setView('sim'); },
  });
  app.analysis = analysis; // debugging / smoke test: app.analysis.mode is 'worker' or 'inline'
  const hs = parseHash(location.hash);
  const initial = [hs.preset, P.store.get('preset', null), 'tilt-2p2'].find((id) => id && app.presets.some((p) => p.id === id)) || app.presets[0].id;
  if (app.mission.type === 'manual') setUiMode('manual', { quiet: true }); else setUiMode('auto', { quiet: true });
  loadPreset(initial);
  setCamera(app.camera);
  document.addEventListener('keydown', onKeyDown);
  document.addEventListener('keyup', onKeyUp);
  window.addEventListener('blur', () => app.keys.clear());
  window.addEventListener('hashchange', onHashChange);
  window.addEventListener('resize', onResize);
  if (typeof ResizeObserver !== 'undefined') new ResizeObserver(() => onResize()).observe($('#viewport'));
  setView(hs.view === 'analysis' ? 'analysis' : 'sim');
  $('#boot')?.remove();
  updateStatusChips();
  requestAnimationFrame(frame);
  if (app.presetSource === 'mock' || app.simKind === 'mock') {
    console.info('[sky3] running with mock back-end:', JSON.stringify(app.status));
  }
}

boot().catch((e) => {
  console.error(e);
  const b = $('#boot-msg');
  if (b) b.textContent = `Failed to start: ${e.message}`;
});

export { app, DASH };
