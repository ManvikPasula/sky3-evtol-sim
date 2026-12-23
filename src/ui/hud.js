// Head-up display overlay for the 3-D view (DOM + one canvas attitude indicator).
//
//   createHud(container, opts?) -> { update(snapshot), setModel(model), setSurfaceExaggeration(k), setVisible(on),
//                                    dispose(), element }
//
// `snapshot` is a TelemetryFrame (SPEC §5). Displayed quantities and how they are derived:
//   mode / phase pill        frame.phase (colour = coords.PHASE_PALETTE, same as the trail/charts), frame.mode
//   airspeed                 frame.airspeed [m/s] (+ km/h)
//   ground speed             frame.groundspeed, else √(v_N² + v_E²)
//   altitude                 frame.alt, else −pos_D (height above the z = 0 ground plane)
//   vertical speed           −vel_D (unambiguous; frame.vz only as a fallback because producers differ
//                            on its sign)
//   pitch / roll / heading   ZYX Euler angles of frame.q (unit-free, so no unit ambiguity); heading
//                            wrapped to 0…360°
//   AoA                      frame.alphaWing ?? frame.alpha, converted with the frame's detected angle
//                            unit (coords.frameAngleScale: the Simulator emits degrees, the UI mock radians)
//   tilt angle(s)            frame.tiltDeg [deg]
//   electrical power         frame.Pbus [W] (total bus incl. avionics)
//   battery                  frame.Vbatt [V], frame.soc (0…1; values > 1.5 treated as %), frame.usedWh
//   load factor              frame.nz [g] (= −f_z,body / g0)
//   wind                     frame.wind (NED air velocity): horizontal speed, direction it blows FROM
//                            (meteorological) = atan2(−w_E, −w_N), vertical component
//   transition / saturation  frame.transition (0…1), frame.saturation (0…1)
//   control surfaces         frame.servos[i] for every non-tilt servo of the model given to setModel(), in degrees
//                            (frame angle unit auto-detected), signed per SPEC §0: positive = trailing edge toward
//                            the surface's +z axis (down on wings / tails, right on a fin). The centre-zero bar is
//                            δ / δ_limit (servo max for δ > 0, |min| for δ < 0), amber at ≥ 90 % (saturated).
//                            setSurfaceExaggeration(k ≠ 1) labels the block when the 3-D view draws them k×.
// Attitude indicator: horizon rotated by −φ and shifted by θ·k (k = 2.2 px/deg at 116 px), pitch ladder
// every 5°/10°, roll scale (0, ±10, ±20, ±30, ±45, ±60°) with sky-pointer, fixed aircraft symbol.
// DOM text is only written when the formatted string changes; the canvas is redrawn only when the
// attitude changed by more than 0.05°.

import { qToEuler, RAD, clamp } from '../core/math.js';
import { frameAngleScale, phaseColorOf } from './coords.js';

const DASH = '\u2014';
const isNum = (x) => typeof x === 'number' && Number.isFinite(x);
function fx(x, d = 1) {
  if (!isNum(x)) return DASH;
  const s = x.toFixed(d);
  return /^-0(\.0+)?$/.test(s) ? s.slice(1) : s;
}
function fs(x, d = 1) { // signed
  if (!isNum(x)) return DASH;
  const s = fx(x, d);
  return x > 0 && s !== fx(0, d) ? `+${s}` : s;
}

function injectStyle() {
  if (typeof document === 'undefined' || document.getElementById('sky3-hud-style')) return;
  const st = document.createElement('style');
  st.id = 'sky3-hud-style';
  st.textContent = `
.sky3-hud { position:absolute; top:12px; left:12px; z-index:5; pointer-events:none; user-select:none; width:300px;
  font:500 12px/1.3 Inter, ui-sans-serif, system-ui, -apple-system, 'Segoe UI', Roboto, sans-serif; color:#e6edf3;
  background:rgba(13,17,23,0.74); border:1px solid rgba(240,246,252,0.10); border-radius:10px; padding:10px 12px 9px;
  box-shadow:0 8px 28px rgba(0,0,0,0.38); backdrop-filter:blur(8px); -webkit-backdrop-filter:blur(8px);
  font-variant-numeric:tabular-nums; }
.sky3-hud .h-top { display:flex; align-items:center; gap:8px; margin-bottom:8px; }
.sky3-hud .h-pill { padding:2px 8px; border-radius:999px; font-weight:700; font-size:11px; letter-spacing:0.06em; color:#0d1117;
  background:#94a3b8; text-transform:uppercase; }
.sky3-hud .h-mode { color:#8b949e; font-size:11px; text-transform:uppercase; letter-spacing:0.05em; flex:1; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
.sky3-hud .h-time { color:#c9d1d9; font-size:11px; }
.sky3-hud .h-main { display:flex; gap:10px; align-items:stretch; }
.sky3-hud .h-adi { display:flex; flex-direction:column; align-items:center; gap:3px; }
.sky3-hud canvas { width:116px; height:116px; display:block; }
.sky3-hud .h-hdg { font-size:11px; color:#c9d1d9; letter-spacing:0.04em; }
.sky3-hud .h-big { flex:1; display:flex; flex-direction:column; justify-content:space-between; }
.sky3-hud .h-row { display:flex; justify-content:space-between; align-items:baseline; gap:6px; }
.sky3-hud .h-lbl { color:#8b949e; font-size:10px; letter-spacing:0.08em; text-transform:uppercase; white-space:nowrap; }
.sky3-hud .h-val { font-weight:600; color:#f0f6fc; white-space:nowrap; }
.sky3-hud .h-big .h-val { font-size:17px; letter-spacing:-0.01em; }
.sky3-hud .h-u { color:#8b949e; font-weight:500; font-size:10px; margin-left:2px; }
.sky3-hud .h-sub { color:#8b949e; font-size:10px; text-align:right; margin-top:-2px; }
.sky3-hud .h-grid { display:grid; grid-template-columns:1fr 1fr; column-gap:14px; row-gap:3px; margin-top:8px; padding-top:7px;
  border-top:1px solid rgba(240,246,252,0.08); }
.sky3-hud .h-grid .h-val { font-size:12.5px; }
.sky3-hud .h-bar { height:4px; border-radius:2px; background:rgba(240,246,252,0.12); overflow:hidden; margin-top:2px; }
.sky3-hud .h-bar > i { display:block; height:100%; width:0%; background:#3fb950; border-radius:2px; transition:width 0.2s linear; }
.sky3-hud .h-foot { display:grid; grid-template-columns:1fr 1fr; column-gap:14px; margin-top:7px; }
.sky3-hud .h-arrow { display:inline-block; width:10px; margin-right:4px; text-align:center; color:#79c0ff; transform-origin:50% 55%; }
.sky3-hud .h-surf { margin-top:7px; padding-top:6px; border-top:1px solid rgba(240,246,252,0.08); }
.sky3-hud .h-surf[hidden] { display:none; }
.sky3-hud .h-surf-head { display:flex; justify-content:space-between; align-items:baseline; margin-bottom:3px; }
.sky3-hud .h-surf-x { color:#fbbf24; font-size:10px; font-weight:600; }
.sky3-hud .h-surf-grid { display:grid; grid-template-columns:1fr 1fr; column-gap:14px; row-gap:3px; }
.sky3-hud .h-sv { display:grid; grid-template-columns:minmax(0,1fr) 34px 44px; align-items:center; gap:5px; }
.sky3-hud .h-sv-n { color:#8b949e; font-size:10.5px; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
.sky3-hud .h-sv-b { position:relative; height:5px; border-radius:2px; background:rgba(240,246,252,0.12); overflow:hidden; }
.sky3-hud .h-sv-b::after { content:''; position:absolute; left:50%; top:0; bottom:0; width:1px; background:rgba(240,246,252,0.45); }
.sky3-hud .h-sv-b > i { position:absolute; top:0; bottom:0; left:50%; width:0; background:#79c0ff; }
.sky3-hud .h-sv-b > i.sat { background:#f59e0b; }
.sky3-hud .h-sv-v { text-align:right; font-weight:600; color:#f0f6fc; font-size:12px; white-space:nowrap; }
.sky3-hud.h-hidden { display:none; }`;
  document.head.appendChild(st);
}

const TEMPLATE = `
<div class="h-top"><span class="h-pill" data-k="pill">${DASH}</span><span class="h-mode" data-k="mode"></span><span class="h-time" data-k="time"></span></div>
<div class="h-main">
  <div class="h-adi"><canvas></canvas><div class="h-hdg">HDG <b data-k="hdgBig">${DASH}</b>°</div></div>
  <div class="h-big">
    <div><div class="h-row"><span class="h-lbl">Airspeed</span><span class="h-val"><span data-k="ias">${DASH}</span><span class="h-u">m/s</span></span></div>
      <div class="h-sub"><span data-k="kmh">${DASH}</span> km/h</div></div>
    <div class="h-row"><span class="h-lbl">Gnd spd</span><span class="h-val"><span data-k="gs">${DASH}</span><span class="h-u">m/s</span></span></div>
    <div class="h-row"><span class="h-lbl">Altitude</span><span class="h-val"><span data-k="alt">${DASH}</span><span class="h-u">m</span></span></div>
    <div class="h-row"><span class="h-lbl">V/S</span><span class="h-val"><span data-k="vs">${DASH}</span><span class="h-u">m/s</span></span></div>
  </div>
</div>
<div class="h-grid">
  <div class="h-row"><span class="h-lbl">Pitch</span><span class="h-val"><span data-k="pitch">${DASH}</span>°</span></div>
  <div class="h-row"><span class="h-lbl">Roll</span><span class="h-val"><span data-k="roll">${DASH}</span>°</span></div>
  <div class="h-row"><span class="h-lbl">AoA</span><span class="h-val"><span data-k="aoa">${DASH}</span>°</span></div>
  <div class="h-row"><span class="h-lbl">Tilt</span><span class="h-val"><span data-k="tilt">${DASH}</span>°</span></div>
  <div class="h-row" title="Body-z load factor n_z = -f_z/g (airborne; gear contact excluded). Body z points down, so a tailsitter hovering nose-up reads about 0 g."><span class="h-lbl">Load n<sub>z</sub></span><span class="h-val"><span data-k="nz">${DASH}</span><span class="h-u">g</span></span></div>
  <div class="h-row"><span class="h-lbl">Power</span><span class="h-val"><span data-k="pwr">${DASH}</span><span class="h-u" data-k="pwrU">W</span></span></div>
  <div class="h-row"><span class="h-lbl">Battery</span><span class="h-val"><span data-k="vb">${DASH}</span><span class="h-u">V</span></span></div>
  <div class="h-row"><span class="h-lbl">Energy</span><span class="h-val"><span data-k="wh">${DASH}</span><span class="h-u">Wh</span></span></div>
  <div><div class="h-row"><span class="h-lbl">SoC</span><span class="h-val"><span data-k="soc">${DASH}</span><span class="h-u">%</span></span></div>
    <div class="h-bar"><i data-k="socBar"></i></div></div>
  <div class="h-row"><span class="h-lbl">Wind</span><span class="h-val"><span class="h-arrow" data-k="windArrow">↑</span><span data-k="wind">${DASH}</span><span class="h-u">m/s</span> <span data-k="windDir" class="h-u"></span></span></div>
</div>
<div class="h-foot">
  <div><div class="h-row"><span class="h-lbl">Transition</span><span class="h-val"><span data-k="trans">${DASH}</span><span class="h-u">%</span></span></div><div class="h-bar"><i data-k="transBar" style="background:#f59e0b"></i></div></div>
  <div><div class="h-row"><span class="h-lbl">Alloc sat.</span><span class="h-val"><span data-k="sat">${DASH}</span><span class="h-u">%</span></span></div><div class="h-bar"><i data-k="satBar" style="background:#f85149"></i></div></div>
</div>
<div class="h-surf" hidden title="Control-surface deflections (servo position). Positive = trailing edge toward the surface's +z axis (down on wings and tails, right on a fin), SPEC §0. Bar: deflection / servo limit, amber when saturated.">
  <div class="h-surf-head"><span class="h-lbl">Control surfaces</span><span class="h-surf-x"></span></div>
  <div class="h-surf-grid"></div>
</div>`;

const SURF_WORDS = { aileron: 'Ail', elevator: 'Elev', rudder: 'Rud', ruddervator: 'RV', elevon: 'Elevon', flaperon: 'Flprn', flap: 'Flap', rear: 'Rear', front: 'Front', canard: 'Canard' };
/** Short HUD label for a servo name ('aileron-L' → 'Ail L', 'rear-flaperon-R' → 'Rear Flprn R'). */
export function surfaceLabel(name, i = 0) {
  const parts = String(name || `#${i}`).split(/[-_\s]+/).filter(Boolean);
  return parts.map((w) => SURF_WORDS[w.toLowerCase()] ?? w).join(' ');
}

/**
 * @param {HTMLElement} container positioned ancestor for the overlay (made relative if static)
 * @param {object} [opts] { angleUnit: 'auto'|'deg'|'rad' (unit of frame.alpha/euler/servos), className }
 */
export function createHud(container, opts = {}) {
  injectStyle();
  if (getComputedStyle(container).position === 'static') container.style.position = 'relative';
  const el = document.createElement('div');
  el.className = `sky3-hud${opts.className ? ` ${opts.className}` : ''}`;
  el.innerHTML = TEMPLATE;
  container.appendChild(el);
  const refs = {};
  el.querySelectorAll('[data-k]').forEach((n) => { refs[n.dataset.k] = n; });
  const cache = new Map();
  const set = (k, text) => {
    if (cache.get(k) === text) return;
    cache.set(k, text);
    refs[k].textContent = text;
  };
  const setStyle = (k, prop, val) => {
    const key = `${k}.${prop}`;
    if (cache.get(key) === val) return;
    cache.set(key, val);
    refs[k].style[prop] = val;
  };

  // ---- attitude indicator
  const cv = el.querySelector('canvas');
  const ctx = cv.getContext('2d');
  const SIZE = 116;
  let dpr = 0;
  let lastAtt = [NaN, NaN];
  function ensureCanvas() {
    const d = Math.min(typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1, 3);
    if (d !== dpr) { dpr = d; cv.width = Math.round(SIZE * d); cv.height = Math.round(SIZE * d); lastAtt = [NaN, NaN]; }
  }
  function drawAdi(phi, theta) {
    ensureCanvas();
    if (Math.abs(phi - lastAtt[0]) < 0.05 / RAD && Math.abs(theta - lastAtt[1]) < 0.05 / RAD) return;
    lastAtt = [phi, theta];
    const S = SIZE, c = S / 2, R = S / 2 - 1;
    const k = 2.2; // px per degree
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, S, S);
    ctx.save();
    ctx.beginPath(); ctx.arc(c, c, R, 0, Math.PI * 2); ctx.clip();
    if (!isNum(phi) || !isNum(theta)) {
      ctx.fillStyle = '#161b22'; ctx.fillRect(0, 0, S, S); ctx.restore(); return;
    }
    ctx.translate(c, c);
    ctx.rotate(-phi);
    const off = theta * RAD * k;
    ctx.translate(0, off);
    // sky / ground (oversized for any roll)
    const g1 = ctx.createLinearGradient(0, -S * 1.5, 0, 0);
    g1.addColorStop(0, '#0b3d91'); g1.addColorStop(1, '#3a8ee6');
    ctx.fillStyle = g1; ctx.fillRect(-S * 2, -S * 4, S * 4, S * 4);
    const g2 = ctx.createLinearGradient(0, 0, 0, S * 1.5);
    g2.addColorStop(0, '#8a5a2e'); g2.addColorStop(1, '#4a2f17');
    ctx.fillStyle = g2; ctx.fillRect(-S * 2, 0, S * 4, S * 4);
    ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(-S * 2, 0); ctx.lineTo(S * 2, 0); ctx.stroke();
    // pitch ladder
    ctx.lineWidth = 1;
    ctx.fillStyle = '#ffffff';
    ctx.font = '600 8px Inter, system-ui, sans-serif';
    ctx.textBaseline = 'middle';
    const th = theta * RAD;
    for (let p = -90; p <= 90; p += 5) {
      if (p === 0 || Math.abs(p - th) > 28) continue;
      const y = -p * k;
      const w = p % 10 === 0 ? 22 : 10;
      ctx.strokeStyle = 'rgba(255,255,255,0.9)';
      ctx.beginPath(); ctx.moveTo(-w, y); ctx.lineTo(w, y); ctx.stroke();
      if (p % 10 === 0) {
        ctx.textAlign = 'right'; ctx.fillText(String(Math.abs(p)), -w - 3, y);
        ctx.textAlign = 'left'; ctx.fillText(String(Math.abs(p)), w + 3, y);
      }
    }
    ctx.restore();
    // roll scale (fixed) + sky pointer (rotates)
    ctx.save();
    ctx.translate(c, c);
    ctx.strokeStyle = 'rgba(255,255,255,0.85)';
    ctx.lineWidth = 1.2;
    const rr = R - 4;
    for (const a of [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]) {
      const ang = (a - 90) * Math.PI / 180;
      const len = a % 30 === 0 ? 7 : 4;
      ctx.beginPath();
      ctx.moveTo(Math.cos(ang) * rr, Math.sin(ang) * rr);
      ctx.lineTo(Math.cos(ang) * (rr - len), Math.sin(ang) * (rr - len));
      ctx.stroke();
    }
    ctx.rotate(-phi);
    ctx.fillStyle = '#ffd166';
    ctx.beginPath(); ctx.moveTo(0, -rr + 8); ctx.lineTo(-4.5, -rr + 15); ctx.lineTo(4.5, -rr + 15); ctx.closePath(); ctx.fill();
    ctx.restore();
    // fixed aircraft symbol
    ctx.save();
    ctx.translate(c, c);
    ctx.strokeStyle = '#111'; ctx.lineWidth = 4.5; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    const sym = () => { ctx.beginPath(); ctx.moveTo(-30, 0); ctx.lineTo(-12, 0); ctx.lineTo(-6, 6); ctx.moveTo(30, 0); ctx.lineTo(12, 0); ctx.lineTo(6, 6); ctx.stroke(); };
    sym();
    ctx.strokeStyle = '#ffd166'; ctx.lineWidth = 2.5; sym();
    ctx.fillStyle = '#ffd166'; ctx.beginPath(); ctx.arc(0, 0, 2.4, 0, Math.PI * 2); ctx.fill();
    ctx.restore();
    // bezel
    ctx.save();
    ctx.strokeStyle = 'rgba(240,246,252,0.25)'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.arc(c, c, R, 0, Math.PI * 2); ctx.stroke();
    ctx.restore();
  }

  let angleScale = opts.angleUnit === 'rad' ? 1 : Math.PI / 180;
  drawAdi(NaN, NaN);

  // ---- control-surface block (built per model)
  const surfEl = el.querySelector('.h-surf');
  const surfGrid = el.querySelector('.h-surf-grid');
  const surfX = el.querySelector('.h-surf-x');
  let surfRows = []; // { i, lo, hi, v, bar, txt, w, sat }
  function setModel(model) {
    const sv = model?.servos || [];
    surfRows = [];
    const cells = [];
    sv.forEach((s, i) => {
      if (!s || s.kind === 'tilt') return;
      const n = document.createElement('span'); n.className = 'h-sv-n'; n.textContent = surfaceLabel(s.name, i); n.title = String(s.name || `#${i}`);
      const b = document.createElement('span'); b.className = 'h-sv-b'; const bar = document.createElement('i'); b.appendChild(bar);
      const v = document.createElement('span'); v.className = 'h-sv-v'; v.textContent = DASH;
      const cell = document.createElement('div'); cell.className = 'h-sv'; cell.dataset.servo = String(i); cell.append(n, b, v);
      cells.push(cell);
      surfRows.push({ i, lo: isNum(s.min) && s.min < 0 ? -s.min : NaN, hi: isNum(s.max) && s.max > 0 ? s.max : NaN, v, bar, txt: '', w: '', sat: false });
    });
    surfGrid.replaceChildren(...cells);
    surfEl.hidden = surfRows.length === 0;
  }
  function setSurfaceExaggeration(k) {
    surfX.textContent = isNum(k) && Math.abs(k - 1) > 1e-9 ? `3-D view \u00d7${fx(k, k % 1 ? 1 : 0)}` : '';
  }
  function updateSurfaces(f) {
    if (!surfRows.length) return;
    const sv = f && f.servos;
    for (const r of surfRows) {
      const a = sv && isNum(sv[r.i]) ? sv[r.i] * angleScale : NaN; // rad
      const txt = isNum(a) ? `${fs(a * RAD, 1)}\u00b0` : DASH;
      if (txt !== r.txt) { r.txt = txt; r.v.textContent = txt; }
      const lim = isNum(a) ? (a >= 0 ? r.hi : r.lo) : NaN;
      const u = isNum(lim) ? clamp(a / lim, -1, 1) : 0;
      const w = `${(Math.abs(u) * 50).toFixed(1)}%`, left = u >= 0 ? '50%' : `${(50 - Math.abs(u) * 50).toFixed(1)}%`;
      const key = `${left}|${w}`;
      if (key !== r.w) { r.w = key; r.bar.style.left = left; r.bar.style.width = w; }
      const sat = Math.abs(u) >= 0.9;
      if (sat !== r.sat) { r.sat = sat; r.bar.classList.toggle('sat', sat); }
    }
  }

  function update(f) {
    if (!f) {
      for (const k of Object.keys(refs)) if (!/Bar$|Arrow$|pwrU|windDir/.test(k)) set(k, DASH);
      drawAdi(NaN, NaN);
      updateSurfaces(null);
      return;
    }
    if (!opts.angleUnit || opts.angleUnit === 'auto') angleScale = frameAngleScale(f, angleScale);
    // header
    const phase = f.phase ?? f.mode ?? '';
    set('pill', String(phase || DASH));
    setStyle('pill', 'background', phaseColorOf(phase));
    set('mode', [f.mode && f.mode !== phase ? f.mode : null, f.sub || null].filter(Boolean).join(' · '));
    set('time', isNum(f.t) ? `t ${fx(f.t, 1)} s` : '');
    // attitude from the quaternion (unit-free)
    let phi = NaN, theta = NaN, psi = NaN;
    if (f.q) [phi, theta, psi] = qToEuler(f.q);
    else if (f.euler) [phi, theta, psi] = f.euler.map((a) => a * angleScale);
    drawAdi(phi, theta);
    const hdg = isNum(psi) ? ((psi * RAD) % 360 + 360) % 360 : NaN;
    const hdgTxt = isNum(hdg) ? String(Math.round(hdg) % 360).padStart(3, '0') : DASH;
    // ZYX roll / heading are degenerate at pitch ~±90° (tailsitter hover): show dashes instead of noise
    const gimbal = isNum(theta) && Math.abs(theta * RAD) > 85;
    set('hdgBig', gimbal ? DASH : hdgTxt);
    set('pitch', fs(theta * RAD, 1));
    set('roll', gimbal ? DASH : fs(phi * RAD, 1));
    // speeds / heights
    const v = f.vel;
    set('ias', fx(f.airspeed, 1));
    set('kmh', fx(f.airspeed * 3.6, 0));
    const gs = isNum(f.groundspeed) ? f.groundspeed : v ? Math.hypot(v[0], v[1]) : NaN;
    set('gs', fx(gs, 1));
    const alt = isNum(f.alt) ? f.alt : f.pos ? -f.pos[2] : NaN;
    set('alt', fx(alt, 1));
    const vs = v ? -v[2] : f.vz;
    set('vs', fs(vs, 1));
    // aero / config
    const a = isNum(f.alphaWing) ? f.alphaWing : f.alpha;
    // α is undefined at low airspeed (atan2 of tiny velocity components): masked below 4 m/s like the readouts
    set('aoa', fs(isNum(a) && !(f.airspeed < 4) ? a * angleScale * RAD : NaN, 1));
    const tilt = Array.isArray(f.tiltDeg) ? f.tiltDeg.filter(isNum) : [];
    set('tilt', tilt.length ? (tilt.every((x) => Math.abs(x - tilt[0]) < 0.5) ? fx(tilt[0], 0) : tilt.map((x) => fx(x, 0)).join('/')) : DASH);
    set('nz', fx(f.nz, 2));
    // power / battery
    const P = f.Pbus;
    if (isNum(P) && Math.abs(P) >= 1000) { set('pwr', fx(P / 1000, 2)); set('pwrU', 'kW'); } else { set('pwr', fx(P, 0)); set('pwrU', 'W'); }
    set('vb', fx(f.Vbatt, 1));
    set('wh', fx(f.usedWh, 1));
    let soc = f.soc;
    if (isNum(soc) && soc > 1.5) soc /= 100;
    set('soc', fx(isNum(soc) ? soc * 100 : NaN, 0));
    setStyle('socBar', 'width', `${clamp(isNum(soc) ? soc : 0, 0, 1) * 100}%`);
    setStyle('socBar', 'background', !isNum(soc) ? '#3fb950' : soc < 0.2 ? '#f85149' : soc < 0.35 ? '#d29922' : '#3fb950');
    // wind
    const w = f.wind;
    if (w && w.length >= 2) {
      const Vh = Math.hypot(w[0], w[1]);
      set('wind', fx(Vh, 1));
      const from = ((Math.atan2(-w[1], -w[0]) * RAD) % 360 + 360) % 360;
      set('windDir', Vh > 0.05 ? `${String(Math.round(from) % 360).padStart(3, '0')}°` : '');
      const to = Math.atan2(w[1], w[0]) * RAD; // arrow shows where the air goes, North up
      setStyle('windArrow', 'transform', `rotate(${Math.round(to)}deg)`);
      setStyle('windArrow', 'opacity', Vh > 0.05 ? '1' : '0.3');
    } else { set('wind', DASH); set('windDir', ''); }
    // transition / saturation
    const tr = f.transition;
    set('trans', fx(isNum(tr) ? tr * 100 : NaN, 0));
    setStyle('transBar', 'width', `${clamp(isNum(tr) ? tr : 0, 0, 1) * 100}%`);
    const sat = f.saturation;
    set('sat', fx(isNum(sat) ? sat * 100 : NaN, 0));
    setStyle('satBar', 'width', `${clamp(isNum(sat) ? sat : 0, 0, 1) * 100}%`);
    updateSurfaces(f);
  }

  return {
    update,
    setModel,
    setSurfaceExaggeration,
    element: el,
    setVisible(on) { el.classList.toggle('h-hidden', !on); },
    dispose() { el.remove(); },
  };
}
