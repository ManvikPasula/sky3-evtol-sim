// Autonomy-code testing in the browser (Autonomy view, SPEC §7.1): DOM-free helpers, run in Node by the tests.
//
//   TEMPLATES                                   controller templates (pass-through logger, raw-sensor hover hold,
//                                               built-in controller wrapper)
//   guardLoops(code)                            loop protection: `while (c)` → `while (__guard() && (c))`, the same for
//                                               `for (a; c; b)` and the `while` of do…while (same line numbers)
//   compileController(code, { console })        → { fn, init, lineOffset } or throws a SyntaxError with .userLine
//   userLineFromStack(err, offset)              line in the user's code that threw (or null)
//   createAutonomyRun(o)                        simulator under external control running the user code (see below)
//   px4Command(o)                               `node scripts/px4-sitl.js run …` for the current design, map and options
//   parseRunJson(obj)                           a px4-sitl.js `--out run.json` (or the app's run export) for replay / plots
//   SENSOR_CHANNELS, channelValue(name, …)      sensor-vs-truth channels for the plots
//   BUILTIN_MAPS                                maps bundled with the app (a copy of maps/stanford-oval.json; a test keeps
//                                               them identical)
//
// The user code is the team's own code running in their own browser, compiled with `new Function` (CSP 'unsafe-eval'
// pages cannot run it and say so). It must define `function externalController(sensors, sim, dt, ctx)` returning
// { rotorOmegaCmd, servoCmd, mode } (docs/AUTONOMY_SIM.md §3); an optional `function init(sim, ctx)` runs once. Top-level
// variables persist between ticks. `console.log` is captured (ctx.log too) and `ctx.plot(name, value)` adds a channel to
// the plots. Runaway loops are stopped by the loop guard (a tick may take at most `tickBudgetMs` of wall time) and
// exceptions end the run with the user-code line number.
//
// ctx: { model, dt, omegaForThrust(i, T) (rad/s for thrust T (N) of rotor i at rest, sea level, model.rotors order),
//        hoverThrust() (per-rotor thrust split that balances the weight and the pitch moment about the CG, N),
//        builtin() (the built-in mission + flight controller for this tick: { rotorOmegaCmd, servoCmd, mode }, copies),
//        plot(name, value), log(...), state (persistent object), truth() (ground truth: for plots only) }.
// The built-in controller under external control is reached through the simulator's own fields (sim.ctrl,
// sim._missionTick, sim.lastSensors); with the wrapper returning builtin() unchanged the run matches the internal
// controller (tests/ui-autonomy.test.js).

import { omegaForThrust } from '../physics/rotor.js';
import { G0 } from '../core/math.js';

// ------------------------------------------------------------------------------------------ templates

const T_PASS = `// Pass-through / logging template: shows the raw sensor packet and keeps the rotors stopped.
// sensors = { t, imu, baro, mag, gnss, airspeed, range }; a sensor that did not update this tick is null.
// Return { rotorOmegaCmd: [rad/s per rotor], servoCmd: [rad per servo] } in model.rotors / model.servos order.

let n = 0;

function init(sim, ctx) {
  console.log('rotors:', ctx.model.rotors.map((r) => r.name).join(', '));
  console.log('servos:', ctx.model.servos.map((s) => s.name).join(', '));
}

function externalController(sensors, sim, dt, ctx) {
  if (n++ % 250 === 0) {            // once per second (250 Hz control rate)
    console.log('t =', sensors.t.toFixed(2), 'imu', JSON.stringify(sensors.imu), 'baro', sensors.baro && sensors.baro.pressureAltM.toFixed(2));
    if (sensors.gnss) console.log('gnss fix', sensors.gnss.fixType, 'NED', sensors.gnss.posNED.map((v) => v.toFixed(2)).join(', '));
  }
  if (sensors.imu) ctx.plot('accel z (m/s²)', sensors.imu.accel[2]);
  return { rotorOmegaCmd: ctx.model.rotors.map(() => 0), servoCmd: ctx.model.servos.map((s) => s.init || 0) };
}
`;

const T_HOVER = `// Raw-sensor hover hold for a tilt-rotor with 2 front tilt rotors and 2 rear lift rotors (tilt-2p2 and similar).
// Uses only the raw sensors: IMU (attitude by a complementary filter), barometer (+ accelerometer) for height, the
// magnetometer for heading and GNSS for horizontal position. Climbs to TARGET_ALT and holds position and heading.
// It does NOT fly a transition: the tilt servos only trim yaw around the hover angle. A transition controller needs
// airspeed scheduling of tilt, surfaces and pitch; see src/control/controller.js for the built-in one.

const TARGET_ALT = 10;                // m above the take-off point
const KP_ALT = 1.2, KD_ALT = 1.8, KI_ALT = 0.35;
const KP_POS = 0.4, KD_POS = 0.9, MAX_TILT = 0.25;   // rad
const KP_ATT = 9, KD_ATT = 1.6;      // attitude → angular-acceleration command
const KP_YAW = 2.0, KD_YAW = 0.8;

const est = { roll: 0, pitch: 0, yaw: null, h: 0, vz: 0, h0: null, n: 0, e: 0, vn: 0, ve: 0, gnssOk: false, hold: null };
let iAlt = 0, rotors, servos, front, rear, tiltIdx, Tsplit, inertia, mass;

function init(sim, ctx) {
  const m = ctx.model;
  mass = m.mass; inertia = m.inertia;
  rotors = m.rotors; servos = m.servos;
  front = rotors.map((r, i) => i).filter((i) => rotors[i].hub[0] > 0);
  rear = rotors.map((r, i) => i).filter((i) => rotors[i].hub[0] <= 0);
  tiltIdx = servos.map((s, j) => j).filter((j) => servos[j].kind === 'tilt');
  Tsplit = ctx.hoverThrust();         // N per rotor: weight and pitch moment balanced
  console.log('hover thrust split (N):', Tsplit.map((v) => v.toFixed(1)).join(', '));
}

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));

function externalController(s, sim, dt, ctx) {
  // ---- attitude: gyro integration corrected towards the accelerometer's gravity direction (near-hover assumption)
  if (s.imu) {
    const [p, q, r] = s.imu.gyro, [ax, ay, az] = s.imu.accel;
    const sr = Math.sin(est.roll), cr = Math.cos(est.roll), tp = Math.tan(est.pitch);
    est.roll += (p + tp * (sr * q + cr * r)) * dt;                // Euler-angle kinematics
    est.pitch += (cr * q - sr * r) * dt;
    if (est.yaw !== null) est.yaw = wrap(est.yaw + (sr * q + cr * r) / Math.cos(est.pitch) * dt);
    const g = Math.hypot(ax, ay, az);
    // On a rotor-borne vehicle the accelerometer measures thrust / mass along the rotor axis whatever the tilt, so it
    // only levels the estimate slowly (and quickly while still standing on the pad, where it does see gravity).
    if (g > 7 && g < 12.5) {
      const k = est.h < 0.3 && s.t - (est.hold ? est.hold.t0 : s.t) < 1 ? 0.02 : 0.0008;
      est.roll += k * (Math.atan2(-ay, -az) - est.roll);
      est.pitch += k * (Math.atan2(ax, Math.hypot(ay, az)) - est.pitch);
    }
    // vertical channel: accelerometer (specific force → world down acceleration) + baro correction below
    const azW = -(-Math.sin(est.pitch) * ax + Math.sin(est.roll) * Math.cos(est.pitch) * ay + Math.cos(est.roll) * Math.cos(est.pitch) * az) - 9.80665;
    est.vz += azW * dt; est.h += est.vz * dt;
  }
  if (s.mag) {                        // tilt-compensated heading
    const [mx, my, mz] = s.mag.field, cr = Math.cos(est.roll), sr = Math.sin(est.roll), cp = Math.cos(est.pitch), sp = Math.sin(est.pitch);
    const xh = mx * cp + my * sr * sp + mz * cr * sp, yh = my * cr - mz * sr;
    const psi = Math.atan2(-yh, xh);
    est.yaw = est.yaw === null ? psi : wrap(est.yaw + 0.01 * wrap(psi - est.yaw));
  }
  if (s.baro) {
    if (est.h0 === null) est.h0 = s.baro.pressureAltM;
    const hb = s.baro.pressureAltM - est.h0;
    const eb = hb - est.h;            // second-order complementary filter: baro corrects height and climb rate
    est.h += 0.04 * eb; est.vz += 0.03 * eb;
  }
  if (s.gnss && s.gnss.fixType >= 3) {
    const [n, e] = s.gnss.posNED, [vn, ve] = s.gnss.velNED;
    if (!est.gnssOk) { est.n = n; est.e = e; est.gnssOk = true; }
    est.n += 0.3 * (n - est.n); est.e += 0.3 * (e - est.e); est.vn = vn; est.ve = ve;
  } else { est.n += est.vn * dt; est.e += est.ve * dt; }
  if (est.yaw === null) return null;  // wait for the first magnetometer sample
  if (!est.hold) est.hold = { n: est.n, e: est.e, yaw: est.yaw, t0: s.t };

  // ---- position → desired tilt (world N/E acceleration → body pitch / roll)
  const cy = Math.cos(est.yaw), sy = Math.sin(est.yaw);
  const airborne = est.h > 0.5;
  let rollSp = 0, pitchSp = 0;
  if (airborne && est.gnssOk) {
    const aN = KP_POS * (est.hold.n - est.n) - KD_POS * est.vn, aE = KP_POS * (est.hold.e - est.e) - KD_POS * est.ve;
    const aF = cy * aN + sy * aE, aR = -sy * aN + cy * aE;
    pitchSp = clamp(-aF / 9.81, -MAX_TILT, MAX_TILT);
    rollSp = clamp(aR / 9.81, -MAX_TILT, MAX_TILT);
  }
  // ---- height: ramp the setpoint, PID on the estimate → collective scale
  const hSp = Math.min(TARGET_ALT, Math.max(0, (s.t - est.hold.t0 - 1) * 1.5));
  const eh = hSp - est.h;
  if (airborne) iAlt = clamp(iAlt + eh * dt, -3, 3);
  const aZ = KP_ALT * eh - KD_ALT * est.vz + KI_ALT * iAlt;           // m/s² up
  const coll = clamp((9.81 + aZ) / 9.81 / (Math.cos(est.roll) * Math.cos(est.pitch)), 0.3, 1.6);

  // ---- attitude → moments (N·m); gyro rates for damping
  const [p, q, r] = s.imu ? s.imu.gyro : [0, 0, 0];
  const Mx = inertia[0][0] * (KP_ATT * (rollSp - est.roll) - KD_ATT * p);
  const My = inertia[1][1] * (KP_ATT * (pitchSp - est.pitch) - KD_ATT * q);
  const Mz = inertia[2][2] * (KP_YAW * wrap(est.hold.yaw - est.yaw) - KD_YAW * r);

  // ---- mixer: Mx = −Σ y_i T_i, My = Σ x_i T_i (body FRD, thrust along −z); yaw by differential tilt
  const xf = rotors[front[0]].hub[0], xr = rotors[rear[0]].hub[0];
  const T = Tsplit.map((t0) => t0 * coll);
  for (let i = 0; i < rotors.length; i++) {
    const [x, y] = rotors[i].hub;
    const isF = front.includes(i);
    T[i] += -Math.sign(y) * Mx / (2 * Math.abs(y) * 2);              // half of the roll moment per side pair
    T[i] += (isF ? 1 : -1) * My / (2 * (xf - xr));
  }
  const omega = T.map((t, i) => (s.t - est.hold.t0 < 0.5 ? 0 : ctx.omegaForThrust(i, Math.max(0.2, t))));
  const servo = servos.map((sv) => sv.init || 0);
  // right rotor tilted forward yaws the nose left: δ_R = −k·Mz, δ_L = +k·Mz
  const Tf = Math.max(1, T[front[0]]), arm = Math.abs(rotors[front[0]].hub[1]);
  const dTilt = clamp(Mz / (2 * Tf * arm), -0.15, 0.15);
  for (const j of tiltIdx) {
    const ri = servos[j].rotors && servos[j].rotors[0];
    const y = ri != null ? rotors[ri].hub[1] : 0;
    servo[j] = (servos[j].hoverAngle || 0) + (y > 0 ? -dTilt : dTilt);
  }
  ctx.plot('height estimate (m)', est.h);
  ctx.plot('height setpoint (m)', hSp);
  ctx.plot('roll estimate (deg)', est.roll * 57.3);
  ctx.plot('pitch estimate (deg)', est.pitch * 57.3);
  return { rotorOmegaCmd: omega, servoCmd: servo };   // flight mode: inferred by the simulator
}
`;

const T_WRAP = `// Built-in controller wrapper: ctx.builtin() runs the simulator's own mission sequencer and flight controller for
// this tick and returns its commands. Monitor them, or change them before they reach the actuators.
// Example: log the controller mode changes and limit the front rotors to 95 % of their commanded speed above 20 s.

let lastMode = null;

function externalController(sensors, sim, dt, ctx) {
  const cmd = ctx.builtin();          // { rotorOmegaCmd, servoCmd, mode }
  if (cmd.mode !== lastMode) { console.log('t =', sensors.t.toFixed(2), 'mode', lastMode, '→', cmd.mode); lastMode = cmd.mode; }
  ctx.plot('front rotor speed (rad/s)', cmd.rotorOmegaCmd[0]);
  // if (sensors.t > 20) cmd.rotorOmegaCmd[0] *= 0.95;   // uncomment to inject a degraded motor
  return cmd;
}
`;

export const TEMPLATES = [
  { id: 'pass', name: 'Pass-through / logging', description: 'Prints the raw sensor packet once a second; rotors stay stopped.', code: T_PASS },
  { id: 'hover', name: 'Raw-sensor hover hold (tilt-rotor)', description: 'Attitude, height, heading and position hold from IMU, baro, magnetometer and GNSS; no transition.', code: T_HOVER, duration: 40 },
  { id: 'wrap', name: 'Built-in controller wrapper', description: 'Runs the built-in mission and flight controller; your code monitors or changes its commands.', code: T_WRAP, duration: 120 },
];

// ------------------------------------------------------------------------------------------ loop guard

/**
 * Index ranges of code (not strings, comments, template text or regex literals) in `src`, as a per-character mask
 * (1 = code). A small tokenizer like scripts/lib/jsStrip.js.
 */
export function codeMask(src) {
  const n = src.length, mask = new Uint8Array(n);
  const isId = (c) => /[\w$]/.test(c);
  let i = 0, last = '', lastWord = '';
  const tpl = [];
  const KW = new Set(['return', 'typeof', 'instanceof', 'in', 'of', 'new', 'delete', 'void', 'throw', 'case', 'do', 'else', 'yield', 'await']);
  const tplText = () => { while (i < n) { const c = src[i]; if (c === '\\') { i += 2; continue; } if (c === '`') { i++; last = '`'; return; } if (c === '$' && src[i + 1] === '{') { i += 2; tpl.push(1); last = '{'; return; } i++; } };
  while (i < n) {
    const c = src[i];
    if (c === '/' && src[i + 1] === '/') { while (i < n && src[i] !== '\n') i++; continue; }
    if (c === '/' && src[i + 1] === '*') { const e = src.indexOf('*/', i + 2); i = e < 0 ? n : e + 2; continue; }
    if (c === '"' || c === "'") { i++; while (i < n && src[i] !== c && src[i] !== '\n') { if (src[i] === '\\') i++; i++; } i++; last = c; continue; }
    if (c === '`') { i++; tplText(); continue; }
    if (c === '/' && !(/[\w$)\]}"'`]/.test(last) && !KW.has(lastWord))) {
      i++; let cls = false;
      while (i < n && src[i] !== '\n') { const d = src[i]; if (d === '\\') { i += 2; continue; } if (cls) { if (d === ']') cls = false; } else if (d === '[') cls = true; else if (d === '/') break; i++; }
      i++; while (i < n && isId(src[i])) i++;
      last = ')'; lastWord = ''; continue;
    }
    mask[i] = 1;
    if (c === '{') tpl.push(0);
    else if (c === '}') { if (tpl.pop() === 1) { mask[i] = 0; i++; tplText(); continue; } }
    if (!/\s/.test(c)) {
      if (isId(c)) { let j = i; while (j < n && isId(src[j])) { mask[j] = 1; j++; } lastWord = src.slice(i, j); last = src[j - 1]; i = j; continue; }
      last = c; lastWord = '';
    }
    i++;
  }
  return mask;
}

/** Insert `__guard() &&` into the condition of every for (;;) / while loop. Line numbers are unchanged. */
export function guardLoops(src) {
  const mask = codeMask(src);
  const edits = [];   // [index, text]
  const re = /\b(for|while)\s*\(/g;
  let m;
  while ((m = re.exec(src))) {
    if (!mask[m.index] || (m.index > 0 && /[\w$.]/.test(src[m.index - 1]))) continue;
    const open = m.index + m[0].length - 1;
    // matching close paren (code characters only) and the top-level semicolons inside
    let depth = 0, close = -1;
    const semis = [];
    for (let k = open; k < src.length; k++) {
      if (!mask[k]) continue;
      const c = src[k];
      if (c === '(' || c === '[' || c === '{') depth++;
      else if (c === ')' || c === ']' || c === '}') { depth--; if (depth === 0) { close = k; break; } }
      else if (c === ';' && depth === 1) semis.push(k);
    }
    if (close < 0) continue;
    if (m[1] === 'while') { edits.push([open + 1, '__guard() && ('], [close, ')']); continue; }
    if (semis.length !== 2) continue;   // for…of / for…in: bounded by their iterable
    const cond = src.slice(semis[0] + 1, semis[1]);
    if (cond.trim()) edits.push([semis[0] + 1, ' __guard() && ('], [semis[1], ')']);
    else edits.push([semis[0] + 1, ' __guard()']);
  }
  edits.sort((a, b) => b[0] - a[0]);
  let out = src;
  for (const [k, t] of edits) out = out.slice(0, k) + t + out.slice(k);
  return out;
}

// ------------------------------------------------------------------------------------------ compile

let LINE_OFFSET = null;
/** Lines `new Function` adds before the body in this engine (V8: 2), measured once from a probe that throws. */
export function functionLineOffset() {
  if (LINE_OFFSET !== null) return LINE_OFFSET;
  try { new Function('throw new Error("probe")')(); } catch (e) { LINE_OFFSET = (userLineFromStack(e, 0) ?? 3) - 1; }
  return LINE_OFFSET;
}

/** User-code line (1-based) of the innermost frame of the compiled function in err.stack, or null. */
export function userLineFromStack(err, offset = functionLineOffset()) {
  const st = String((err && err.stack) || '');
  // V8: "at externalController (eval at …, <anonymous>:12:7)" / "<anonymous>:12:7"; Firefox: "Function:12:7";
  // with the sourceURL comment: "sky3-controller.js:12:7"
  const m = st.match(/sky3-controller\.js:(\d+):\d+/) || st.match(/<anonymous>:(\d+):\d+/) || st.match(/Function:(\d+):\d+/);
  if (!m) return null;
  const line = Number(m[1]) - offset;
  return line >= 1 ? line : null;
}

/**
 * Compile the user's controller. console: { log, warn, error } sink. Returns { fn, init, guardState }; a SyntaxError
 * propagates (the view finds its line with a <script> probe, browsers do not report it for new Function).
 */
export function compileController(code, { console: sink = globalThis.console, tickBudgetMs = 250 } = {}) {
  const guardState = { t0: 0, count: 0, budget: tickBudgetMs, now: () => (typeof performance !== 'undefined' ? performance.now() : Date.now()) };
  const __guard = () => {
    if ((++guardState.count & 1023) === 0 && guardState.now() - guardState.t0 > guardState.budget) {
      throw new Error(`controller tick exceeded ${guardState.budget} ms (runaway loop?)`);
    }
    return true;
  };
  const body = `${guardLoops(String(code))}\n;return { fn: typeof externalController === 'function' ? externalController : null, init: typeof init === 'function' ? init : null };\n//# sourceURL=sky3-controller.js`;
  const factory = new Function('console', '__guard', body);
  functionLineOffset();
  const r = factory(sink, __guard);
  if (!r.fn) throw new Error('the code must define function externalController(sensors, sim, dt, ctx)');
  return { ...r, guardState };
}

// ------------------------------------------------------------------------------------------ helpers for the user code

/** Per-rotor hover thrust (N) that balances weight and the pitch moment about the CG (two stations, front / rear). */
export function hoverThrustSplit(model) {
  const W = model.mass * G0, R = model.rotors;
  const up = R.map((r) => (r.axis ? -r.axis[2] : 1));
  const xs = R.map((r) => r.hub[0]);
  const fr = R.map((r, i) => i).filter((i) => xs[i] > 0), re = R.map((r, i) => i).filter((i) => xs[i] <= 0);
  if (!fr.length || !re.length) return R.map((r, i) => W / R.length / Math.max(0.2, up[i]));
  const xf = fr.reduce((a, i) => a + xs[i], 0) / fr.length, xr = re.reduce((a, i) => a + xs[i], 0) / re.length;
  const Ff = (W * -xr) / (xf - xr), Fr = W - Ff;
  return R.map((r, i) => (xs[i] > 0 ? Ff / fr.length : Fr / re.length) / Math.max(0.2, up[i]));
}

function builtinTick(sim, dt) {
  sim._missionTick(sim.state.t);
  const c = sim.ctrl.update(dt, sim.lastSensors);
  if (sim.ctrl.events.length) { sim.events.push(...sim.ctrl.events); sim.ctrl.events.length = 0; }
  return { rotorOmegaCmd: Float64Array.from(c.rotorOmegaCmd), servoCmd: Float64Array.from(c.servoCmd), mode: sim.ctrl.mode };
}

// ------------------------------------------------------------------------------------------ run

/** Sensor-vs-truth channels offered by the plots: [label, sensor reading, truth] from (suite packet, sim). */
export const SENSOR_CHANNELS = {
  'baro height (m)': [(s, c) => (s.baro ? s.baro.pressureAltM - c.baro0 : null), (st) => -st.pos[2]],
  'GNSS north (m)': [(s) => (s.gnss && s.gnss.fixType >= 3 ? s.gnss.posNED[0] : null), (st) => st.pos[0]],
  'GNSS east (m)': [(s) => (s.gnss && s.gnss.fixType >= 3 ? s.gnss.posNED[1] : null), (st) => st.pos[1]],
  'GNSS down (m)': [(s) => (s.gnss && s.gnss.fixType >= 3 ? s.gnss.posNED[2] : null), (st) => st.pos[2]],
  'gyro p (deg/s)': [(s) => (s.imu ? s.imu.gyro[0] * 57.29578 : null), (st) => st.omega[0] * 57.29578],
  'gyro q (deg/s)': [(s) => (s.imu ? s.imu.gyro[1] * 57.29578 : null), (st) => st.omega[1] * 57.29578],
  'gyro r (deg/s)': [(s) => (s.imu ? s.imu.gyro[2] * 57.29578 : null), (st) => st.omega[2] * 57.29578],
  'accel z (m/s²)': [(s) => (s.imu ? s.imu.accel[2] : null), null],
  'airspeed (m/s)': [(s) => (s.airspeed ? Math.sign(s.airspeed.diffPressurePa) * Math.sqrt(2 * Math.abs(s.airspeed.diffPressurePa) / 1.225) : null), (st, sim) => sim.lastEval?.airspeed ?? null],
  'rangefinder (m)': [(s) => (s.range && s.range.valid ? s.range.distance : null), (st) => -st.pos[2]],
};

/** Sensor-fault list from the editor's JSON text (validated by the simulator when the run starts). */
export function parseFaults(text) {
  const t = String(text || '').trim();
  if (!t) return [];
  const v = JSON.parse(t);
  if (!Array.isArray(v)) throw new Error('faults must be a JSON array, e.g. [{"sensor":"gnss","type":"off","t0":20,"t1":30}]');
  return v;
}

/**
 * Create a run. o = { Simulator, model, code, sensorProfile ('realistic'), faults ([]), seed (1), map (JSON or null),
 * wind ({ meanSpeed, meanDirDeg, turbulence } or null), thermal, loads (needs flownLoads imported), duration (s),
 * console ({log,warn,error}), tickBudgetMs, channels ([names of SENSOR_CHANNELS]) }.
 * Returns { sim, step(wallMs) → state, stop(reason), state: 'ready'|'running'|'done'|'error', error, errorLine, series,
 * track, summary() }.
 */
export function createAutonomyRun(o) {
  const out = { state: 'ready', error: null, errorLine: null, series: new Map(), track: [], tickMs: { max: 0, sum: 0, n: 0 } };
  const sink = o.console || globalThis.console;
  const compiled = compileController(o.code, { console: sink, tickBudgetMs: o.tickBudgetMs ?? 250 });
  const model = o.model;
  const omegaCache = new Map();
  const plotNow = new Map();
  let ctxRef = null;
  const ctx = {
    model, dt: 0, state: {},
    log: (...a) => sink.log(...a),
    plot: (name, v) => { if (Number.isFinite(v)) plotNow.set(String(name), v); },
    omegaForThrust: (i, T) => {
      const r = model.rotors[i];
      if (!r) throw new Error(`omegaForThrust: no rotor ${i}`);
      const key = `${i}:${Math.round(T * 1000)}`;
      let w = omegaCache.get(key);
      if (w === undefined) { w = omegaForThrust(r, T, [0, 0, 0], r.axis || [0, 0, -1], 1.225, r.omegaMax || Infinity); if (omegaCache.size < 50000) omegaCache.set(key, w); }
      return w;
    },
    hoverThrust: () => hoverThrustSplit(model),
    builtin: () => builtinTick(out.sim, ctx.dt),
    truth: () => out.sim.state,
  };
  ctxRef = ctx;
  const g = compiled.guardState;
  const latest = {};   // newest packet of every sensor (most are null on a given 250 Hz tick)
  const wrapped = (sensors, sim, dt) => {
    ctxRef.dt = dt;
    if (sensors) for (const k in sensors) if (sensors[k] != null) latest[k] = sensors[k];
    g.t0 = g.now(); g.count = 0;
    const r = compiled.fn(sensors, sim, dt, ctxRef);
    const ms = g.now() - g.t0;
    out.tickMs.max = Math.max(out.tickMs.max, ms); out.tickMs.sum += ms; out.tickMs.n++;
    if (ms > g.budget) throw new Error(`controller tick took ${ms.toFixed(0)} ms (budget ${g.budget} ms)`);
    return r;
  };
  const so = { profile: o.sensorProfile || 'realistic', seed: o.seed ?? 1, ...(o.faults && o.faults.length ? { faults: o.faults } : {}), ...(o.rangefinder ? { rangefinder: true } : {}) };
  const opts = {
    control: 'external', externalController: wrapped, sensorSuite: so, seed: o.seed ?? 1,
    ...(o.map ? { missionMap: o.map } : { missionType: o.missionType || 'transition-test', missionOpts: o.missionOpts || {} }),
    ...(o.env ? { env: o.env } : {}),
    ...(o.thermal ? { thermal: true } : {}), ...(o.loads ? { loads: true } : {}),
  };
  const sim = new o.Simulator(model, opts);
  out.sim = sim;
  sim.start();
  if (compiled.init) {
    try { g.t0 = g.now(); g.count = 0; compiled.init(sim, ctx); } catch (e) { fail(e); }
  }
  const duration = o.duration ?? 60;
  const chans = (o.channels || []).filter((c) => SENSOR_CHANNELS[c]);
  const chanCtx = { baro0: null };
  let lastSample = -1;
  function fail(e) {
    out.state = 'error';
    out.error = String((e && e.message) || e);
    out.errorLine = userLineFromStack(e);
    out.errorStack = String((e && e.stack) || '');
  }
  const push = (name, t, v) => { let s = out.series.get(name); if (!s) { s = { t: [], v: [] }; out.series.set(name, s); } s.t.push(t); s.v.push(v); };
  function sample() {
    const t = sim.state.t;
    if (t - lastSample < 0.04 - 1e-9) return;   // 25 Hz plot samples
    lastSample = t;
    const s = latest;
    if (chanCtx.baro0 === null && s.baro) chanCtx.baro0 = s.baro.pressureAltM - -sim.state.pos[2];
    for (const c of chans) {
      const [fs, ft] = SENSOR_CHANNELS[c];
      const v = fs(s, chanCtx);
      if (v != null && Number.isFinite(v)) push(`${c}`, t, v);
      if (ft) { const tv = ft(sim.state, sim); if (tv != null && Number.isFinite(tv)) push(`${c} (truth)`, t, tv); }
    }
    for (const [k, v] of plotNow) push(k, t, v);
    plotNow.clear();
    out.track.push([sim.state.pos[0], sim.state.pos[1], -sim.state.pos[2], t]);
  }
  /** Advance for at most wallMs of wall time (or simMax s of simulated time). */
  out.step = (wallMs = 20, simMax = Infinity) => {
    if (out.state === 'done' || out.state === 'error') return out.state;
    out.state = 'running';
    const t0 = g.now(), tStart = sim.state.t;
    try {
      while (g.now() - t0 < wallMs && sim.state.t - tStart < simMax) {
        sim.step(0.02);
        sample();
        if (sim.crashed || sim.finished || sim.state.t >= duration - 1e-9) { out.state = 'done'; break; }
      }
    } catch (e) { fail(e); }
    return out.state;
  };
  out.stop = (reason = 'stopped') => { if (out.state !== 'error') { out.state = 'done'; out.stopReason = reason; } };
  out.summary = () => { try { return sim.summary(); } catch (e) { return { error: String(e.message || e) }; } };
  out.ctx = ctx;
  return out;
}

// ------------------------------------------------------------------------------------------ PX4 command and replay

const shellQuote = (s) => (/^[\w@%+=:,./-]+$/.test(s) ? s : `'${String(s).replace(/'/g, "'\\''")}'`);

/**
 * The px4-sitl.js command line for the current design. o = { design ('tilt-2p2' or 'tilt-2p2@<placement>'), mapFile,
 * partsFile, sensorProfile, seed, duration, thermal, loads, rangefinder, auto (true), speed (0), px4 ('<PX4-Autopilot>') }.
 */
export function px4Command(o = {}) {
  const a = ['node', 'scripts/px4-sitl.js', 'run', o.design || 'tilt-2p2'];
  if (o.mapFile) a.push('--map', o.mapFile);
  a.push('--launch', '--px4', o.px4 || '<PX4-Autopilot>');
  if (o.auto !== false) a.push('--auto');
  a.push('--speed', String(o.speed ?? 0));
  if (o.sensorProfile && o.sensorProfile !== 'realistic') a.push('--sensors', o.sensorProfile);
  if (o.seed != null && o.seed !== 1) a.push('--seed', String(o.seed));
  if (o.duration) a.push('--duration', String(o.duration));
  if (o.partsFile) a.push('--parts', o.partsFile);
  if (o.thermal) a.push('--thermal');
  if (o.loads) a.push('--loads');
  if (o.rangefinder) a.push('--rangefinder');
  a.push('--out', o.out || 'run.json');
  return a.map((x) => (x.startsWith('<') ? x : shellQuote(x))).join(' ');
}

/** px4-sitl.js `--out run.json` ({ stats, summary, reached, px4Text, log }) → { frames, summary, stats, track, source }. */
export function parseRunJson(obj) {
  if (!obj || typeof obj !== 'object') throw new Error('run.json: expected a JSON object');
  const frames = Array.isArray(obj.log) ? obj.log : Array.isArray(obj.frames) ? obj.frames : null;
  if (!frames || !frames.length) throw new Error('run.json: no telemetry log (written by node scripts/px4-sitl.js run … --out run.json)');
  const track = [];
  for (const f of frames) {
    const p = f.pos || f.posNED;
    if (Array.isArray(p) && p.length === 3 && p.every(Number.isFinite)) track.push([p[0], p[1], Number.isFinite(f.alt) ? f.alt : -p[2], f.t]);
  }
  return { frames, summary: obj.summary || null, stats: obj.stats || null, reached: obj.reached || [], px4Text: obj.px4Text || null, track, source: obj.stats ? 'px4' : 'app' };
}

/** Numeric telemetry fields present in frames (for the replay plot selector). */
export function frameFields(frames) {
  const f = frames.find((x) => x && typeof x === 'object') || {};
  return Object.keys(f).filter((k) => typeof f[k] === 'number' && k !== 't');
}

/** Bounds { n0, n1, e0, e1 } (m) covering the map (fence, obstacles, mission) and a flown track, with a margin. */
export function mapBounds(map, track = []) {
  const ns = [0], es = [0];
  if (map) {
    for (const p of map.fence?.polygon || []) { ns.push(p[0]); es.push(p[1]); }
    for (const ob of map.obstacles || []) { ns.push(ob.c[0]); es.push(ob.c[1]); }
    for (const it of map.items || []) if (it.ne) { ns.push(it.ne[0]); es.push(it.ne[1]); }
  }
  for (const p of track) { ns.push(p[0]); es.push(p[1]); }
  let n0 = Math.min(...ns), n1 = Math.max(...ns), e0 = Math.min(...es), e1 = Math.max(...es);
  const pad = Math.max(10, 0.06 * Math.max(n1 - n0, e1 - e0));
  n0 -= pad; n1 += pad; e0 -= pad; e1 += pad;
  return { n0, n1, e0, e1 };
}

// ------------------------------------------------------------------------------------------ built-in maps

// identical to maps/stanford-oval.json (tests/ui-autonomy.test.js compares them)
export const BUILTIN_MAPS = {
  'stanford-oval': {
    format: 'sky3-mission-map', version: 1, name: 'Stanford foothills demo',
    description: 'Example operating area west of the Stanford campus: three-waypoint survey circuit with a loiter, terrain (two Gaussian hills), a radio mast and a building, an inclusion geofence with a 120 m ceiling, light wind and a 20 s GNSS outage. Coordinates and obstacles are illustrative, not surveyed.',
    home: { lat: 37.4275, lon: -122.1697, alt: 30 },
    environment: { tempC: 18, wind: { speed: 3, dirDeg: 290, turbulence: 'none' } },
    terrain: { type: 'hills', hills: [{ n: 900, e: -600, height: 45, radius: 250 }, { n: -300, e: -1200, height: 70, radius: 400 }] },
    obstacles: [
      { name: 'radio mast', type: 'cylinder', n: 450, e: 350, radius: 3, height: 40 },
      { name: 'hangar', type: 'box', n: -60, e: 80, size: [40, 25, 12], yawDeg: 20 },
    ],
    geofence: { polygon: [[-700, -1600], [1500, -1600], [1500, 900], [-700, 900]], maxAltM: 120, action: 'rtl' },
    gnssOutages: [{ t0: 400, t1: 420, type: 'outage' }],
    mission: {
      cruiseSpeed: 17, takeoffAlt: 25,
      items: [
        { type: 'takeoff', alt: 25 },
        { type: 'waypoint', n: 800, e: 0, alt: 60 },
        { type: 'waypoint', n: 800, e: -900, alt: 90 },
        { type: 'loiter', n: 300, e: -900, radius: 100, time: 60, alt: 90 },
        { type: 'waypoint', n: 0, e: -400, alt: 60 },
        { type: 'land', n: 0, e: 0 },
      ],
    },
  },
};
