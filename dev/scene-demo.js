// Stand-alone visual test bench for src/ui/scene.js, aircraftMesh.js and hud.js.
//
// Builds a hand-made VehicleModel subset (geometry.parts per SPEC §3.3 plus the few rotor/surface/
// servo fields the renderer reads) of a 2+2 tilt-rotor ("tilt-2p2"-like): fuselage, 2.4 m tapered
// wing in 3 panels with flaps + ailerons, twin booms, H-tail with elevator and twin rudders, two
// tilting front nacelles with props, two fixed rear lift props, 4-leg gear, battery/payload/avionics
// boxes. It then plays a scripted (kinematic, not simulated) mission: spin-up, climb, hover, front
// transition (tilt 0→90°, accelerate to 18 m/s, rear props stop), cruise with a 180° coordinated turn,
// back transition (flaps down, nose-up decel, tilt 90→0), hover, landing.
//
// URL parameters: t=<s> (start/fixed time), pause=1, cam=chase|side|top|orbit|free, speed=<x>,
//                 forces=1, xray=1, wash=1, trail=0, grid=0, frames=1 (feed TelemetryFrames only, no
//                 SimState), model=mock&preset=<id> (render the UI mock's geometry for that preset).
// window.__demo = { scene, hud, model, setTime(t), frameAt(t), ready } for automated screenshots.

import { createScene } from '../src/ui/scene.js';
import { createHud } from '../src/ui/hud.js';
import { DEG, G0, clamp, smoothstep, qFromEuler, qRotateInv } from '../src/core/math.js';

// ------------------------------------------------------------------------------------ sample model
export function makeDemoModel() {
  const parts = [];
  const add = (p) => { parts.push({ parent: null, servo: -1, ...p }); return p.id; };
  // servo indices
  const S_AIL_L = 0, S_AIL_R = 1, S_FLAP = 2, S_ELEV = 3, S_RUD = 4, S_TILT_L = 5, S_TILT_R = 6;
  const zW = -0.095, xLE = 0.10, cRoot = 0.30, cTip = 0.20, yJoint = 0.55, yTip = 1.2;

  add({ id: 'fuselage', type: 'fuselage', center: [-0.02, 0, 0], length: 1.15, width: 0.17, height: 0.19, noseFraction: 0.28 });
  // wing: centre panel (constant chord, spans the fuselage) + two tapered outer panels
  add({ id: 'wing-C', type: 'panel', rootLE: [xLE, -yJoint, zW], tipLE: [xLE, yJoint, zW], rootChord: cRoot, tipChord: cRoot, thickness: 0.13, normal: [0, 0, 1], surface: 0 });
  const sweep = 0.03, dihedral = 3 * DEG;
  for (const s of [-1, 1]) {
    const side = s < 0 ? 'L' : 'R';
    const rootLE = [xLE, s * yJoint, zW];
    const tipLE = [xLE - sweep, s * yTip, zW - Math.tan(dihedral) * (yTip - yJoint)];
    // zAxis ⊥ span: span ∝ [·, s·cosΓ, −sinΓ] (tip raised) ⇒ normal = [0, s·sinΓ, cosΓ]
    add({ id: `wing-${side}`, type: 'panel', rootLE, tipLE, rootChord: cRoot, tipChord: cTip, thickness: 0.12, normal: [0, s * Math.sin(dihedral), Math.cos(dihedral)], surface: s < 0 ? 1 : 2 });
    // aileron on 12–90 % of the outer panel, 26 % chord
    const at = (e) => [rootLE[0] + (tipLE[0] - rootLE[0]) * e, rootLE[1] + (tipLE[1] - rootLE[1]) * e, rootLE[2] + (tipLE[2] - rootLE[2]) * e];
    const cAt = (e) => cRoot + (cTip - cRoot) * e;
    const h0 = at(0.12), h1 = at(0.9);
    h0[0] -= 0.74 * cAt(0.12); h1[0] -= 0.74 * cAt(0.9);
    add({ id: `aileron-${side}`, type: 'flap', parent: `wing-${side}`, hingeRoot: h0, hingeTip: h1, rootChord: 0.26 * cAt(0.12), tipChord: 0.26 * cAt(0.9),
      normal: [0, s * Math.sin(dihedral), Math.cos(dihedral)], servo: s < 0 ? S_AIL_L : S_AIL_R });
    // inboard flap on the centre panel between fuselage and boom
    add({ id: `flap-${side}`, type: 'flap', parent: 'wing-C', hingeRoot: [xLE - 0.72 * cRoot, s * 0.12, zW], hingeTip: [xLE - 0.72 * cRoot, s * 0.5, zW],
      rootChord: 0.28 * cRoot, tipChord: 0.28 * cRoot, normal: [0, 0, 1], servo: S_FLAP });
  }
  // booms
  const xF = 0.62, xR = -1.34, zB = -0.05, rB = 0.016;
  for (const s of [-1, 1]) add({ id: `boom-${s < 0 ? 'L' : 'R'}`, type: 'boom', start: [xF - 0.02, s * yJoint, zB], end: [xR, s * yJoint, zB], radius: rB });
  // H-tail
  const xT = -1.12, cH = 0.21;
  add({ id: 'htail', type: 'panel', rootLE: [xT, -yJoint, zB - 0.01], tipLE: [xT, yJoint, zB - 0.01], rootChord: cH, tipChord: cH, thickness: 0.09, normal: [0, 0, 1], surface: 3 });
  add({ id: 'elevator', type: 'flap', parent: 'htail', hingeRoot: [xT - 0.68 * cH, -yJoint + 0.03, zB - 0.01], hingeTip: [xT - 0.68 * cH, yJoint - 0.03, zB - 0.01],
    rootChord: 0.32 * cH, tipChord: 0.32 * cH, normal: [0, 0, 1], servo: S_ELEV });
  for (const s of [-1, 1]) {
    const side = s < 0 ? 'L' : 'R';
    const rootLE = [xT + 0.02, s * yJoint, zB - 0.02], tipLE = [xT - 0.09, s * yJoint, zB - 0.33];
    add({ id: `fin-${side}`, type: 'panel', rootLE, tipLE, rootChord: 0.23, tipChord: 0.14, thickness: 0.09, normal: [0, 1, 0], surface: s < 0 ? 4 : 5 });
    const e0 = 0.08, e1 = 0.92;
    const at = (e) => [rootLE[0] + (tipLE[0] - rootLE[0]) * e, rootLE[1], rootLE[2] + (tipLE[2] - rootLE[2]) * e];
    const cAt = (e) => 0.23 + (0.14 - 0.23) * e;
    const h0 = at(e0), h1 = at(e1);
    h0[0] -= 0.65 * cAt(e0); h1[0] -= 0.65 * cAt(e1);
    add({ id: `rudder-${side}`, type: 'flap', parent: `fin-${side}`, hingeRoot: h0, hingeTip: h1, rootChord: 0.35 * cAt(e0), tipChord: 0.35 * cAt(e1), normal: [0, 1, 0], servo: S_RUD });
  }
  // rotors: 0 FL (tilt), 1 FR (tilt), 2 RL (lift), 3 RR (lift)
  const R = 0.2;
  const rotors = [];
  for (const s of [-1, 1]) {
    const side = s < 0 ? 'L' : 'R';
    const pivot = [xF, s * yJoint, zB];
    const hub = [xF, s * yJoint, zB - 0.12];
    const servo = s < 0 ? S_TILT_L : S_TILT_R;
    rotors.push({ name: `front-${side}`, role: 'tilt', R, D: 2 * R, blades: 2, spin: s < 0 ? -1 : 1, pitch: 0.24, hub, axis: [0, 0, -1], tiltServo: servo, pivot, hinge: [0, -1, 0],
      motor: { Kv: 380 }, blade: { chordRatio75: 0.09 } });
    add({ id: `nacelle-${side}`, type: 'nacelle', center: [xF, s * yJoint, zB - 0.055], axis: [0, 0, -1], length: 0.13, radius: 0.03, servo, pivot, hinge: [0, -1, 0] });
    add({ id: `prop-F${side}`, type: 'prop', parent: `nacelle-${side}`, rotor: rotors.length - 1, hub, axis: [0, 0, -1], radius: R, blades: 2, servo, pivot, hinge: [0, -1, 0] });
  }
  for (const s of [-1, 1]) {
    const side = s < 0 ? 'L' : 'R';
    const hub = [-0.8, s * yJoint, zB - 0.085];
    rotors.push({ name: `rear-${side}`, role: 'lift', R, D: 2 * R, blades: 2, spin: s < 0 ? 1 : -1, pitch: 0.2, hub, axis: [0, 0, -1], tiltServo: -1, motor: { Kv: 380 }, blade: { chordRatio75: 0.09 } });
    add({ id: `pod-R${side}`, type: 'nacelle', center: [-0.8, s * yJoint, zB - 0.035], axis: [0, 0, -1], length: 0.075, radius: 0.026 });
    add({ id: `prop-R${side}`, type: 'prop', rotor: rotors.length - 1, hub, axis: [0, 0, -1], radius: R, blades: 2 });
  }
  // gear: 4 legs under the booms
  add({ id: 'gear', type: 'gear', points: [[0.38, -yJoint, 0.2], [0.38, yJoint, 0.2], [-0.98, -yJoint, 0.2], [-0.98, yJoint, 0.2]],
    attach: [[0.38, -yJoint, zB], [0.38, yJoint, zB], [-0.98, -yJoint, zB], [-0.98, yJoint, zB]] });
  add({ id: 'battery', type: 'box', center: [0.17, 0, 0.02], size: [0.2, 0.1, 0.07], label: 'Battery 6S4P' });
  add({ id: 'payload', type: 'box', center: [-0.13, 0, 0.03], size: [0.28, 0.12, 0.09], label: 'Payload bay' });
  add({ id: 'avionics', type: 'box', center: [0.38, 0, -0.01], size: [0.12, 0.08, 0.05], label: 'Avionics' });

  const servos = [
    { name: 'aileron L', kind: 'surface' }, { name: 'aileron R', kind: 'surface' }, { name: 'flaps', kind: 'surface' },
    { name: 'elevator', kind: 'surface' }, { name: 'rudders', kind: 'surface' },
    { name: 'tilt L', kind: 'tilt', hoverAngle: 0, cruiseAngle: Math.PI / 2 }, { name: 'tilt R', kind: 'tilt', hoverAngle: 0, cruiseAngle: Math.PI / 2 },
  ];
  const af = { cl0: 0.35, clmax: 1.4 };
  const surfaces = [
    { name: 'wing C', group: 'wing', airfoil: af, flaps: [{ servo: S_FLAP, gain: 1 }] },
    { name: 'wing L', group: 'wing', airfoil: af, flaps: [{ servo: S_AIL_L, gain: 1 }] },
    { name: 'wing R', group: 'wing', airfoil: af, flaps: [{ servo: S_AIL_R, gain: 1 }] },
    { name: 'htail', group: 'htail', airfoil: { cl0: 0 }, flaps: [{ servo: S_ELEV, gain: 1 }] },
    { name: 'fin L', group: 'fin', airfoil: { cl0: 0 }, flaps: [{ servo: S_RUD, gain: 1 }] },
    { name: 'fin R', group: 'fin', airfoil: { cl0: 0 }, flaps: [{ servo: S_RUD, gain: 1 }] },
  ];
  return {
    id: 'demo-tilt-2p2', name: 'Demo 2+2 tilt-rotor', config: 'tilt-2p2', vtolType: 'tiltrotor',
    mass: 6.5, ref: { S: 0.62, b: 2 * yTip, c: 0.26, AR: 9.3 }, battery: { S: 6, P: 4 },
    rotors, servos, surfaces, geometry: { parts },
  };
}

// ------------------------------------------------------------------------------- scripted mission
const T_END = 62;
const bump = (a, b, c, d, t) => smoothstep(a, b, t) * (1 - smoothstep(c, d, t));
const W_HOVER = 560, W_CRUISE = 430;
const WIND_FROM = 250 * DEG, WIND_SPEED = 4.2;

function phaseAt(t) {
  if (t < 2) return 'ground';
  if (t < 8) return 'takeoff';
  if (t < 10) return 'hover';
  if (t < 20) return 'front';
  if (t < 36) return 'cruise';
  if (t < 46) return 'back';
  if (t < 50) return 'hover';
  if (t < 58.5) return 'land';
  return 'landed';
}
const MODE_OF = { ground: 'ground', takeoff: 'takeoff', hover: 'hover', front: 'front', cruise: 'fw', back: 'back', land: 'land', landed: 'landed' };

function profile(t, h0) {
  const tilt = 90 * DEG * (smoothstep(10, 18, t) * (1 - smoothstep(36, 44, t)));
  const V = 18 * smoothstep(10.5, 20, t) * (1 - smoothstep(36, 45.5, t));
  const h = h0 + 15 * smoothstep(2, 8, t) + 5 * smoothstep(12, 20, t) - 20 * smoothstep(50, 58.5, t);
  const psi = 10 * DEG + Math.PI * smoothstep(22, 34, t);
  const u = clamp((t - 22) / 12, 0, 1);
  const r = (Math.PI * 6 * u * (1 - u)) / 12; // dψ/dt
  const phi = Math.atan((V * r) / G0);
  const theta = -4 * DEG * bump(10, 12, 15, 17.5, t) + 3 * DEG * smoothstep(16, 20, t) * (1 - smoothstep(35, 38, t)) + 8 * DEG * bump(36.5, 39, 42, 45.5, t);
  return { tilt, V, h, psi, phi, theta, r };
}

function makeTrajectory(h0) {
  const dt = 0.01, n = Math.round(T_END / dt) + 1;
  const N = new Float64Array(n), E = new Float64Array(n);
  let x = 0, y = 0;
  for (let i = 0; i < n; i++) {
    const t = i * dt;
    N[i] = x; E[i] = y;
    const p = profile(t, h0);
    x += p.V * Math.cos(p.psi) * dt;
    y += p.V * Math.sin(p.psi) * dt;
  }
  return { dt, n, N, E };
}

export function createDemoClock(model, h0) {
  const traj = makeTrajectory(h0);
  const nR = model.rotors.length, nS = model.servos.length;
  const tailsitter = model.vtolType === 'tailsitter';
  const kT = (model.mass * G0 / 4) / (W_HOVER * W_HOVER);
  const kP = 470 / (W_HOVER ** 3);
  let usedWh = 0, lastT = 0;
  const wind = [-WIND_SPEED * Math.cos(WIND_FROM), -WIND_SPEED * Math.sin(WIND_FROM), 0];

  function frameAt(tIn, integrate = true) {
    const t = clamp(tIn, 0, T_END);
    const i = Math.min(traj.n - 2, Math.floor(t / traj.dt));
    const f = t / traj.dt - i;
    const pN = traj.N[i] + (traj.N[i + 1] - traj.N[i]) * f;
    const pE = traj.E[i] + (traj.E[i + 1] - traj.E[i]) * f;
    const p = profile(t, h0);
    const pPrev = profile(t - 0.02, h0);
    const vz = -(p.h - pPrev.h) / 0.02;
    const vel = [p.V * Math.cos(p.psi), p.V * Math.sin(p.psi), t > 0.02 ? vz : 0];
    // tail-sitters hover nose-up: pitch blends from 90° to the wing-borne profile with the transition
    const frac = p.tilt / (90 * DEG);
    const theta = tailsitter ? 90 * DEG * (1 - frac) + p.theta * frac : p.theta;
    const q = qFromEuler(p.phi, theta, p.psi);
    // gusty wind
    const g = 1 + 0.25 * Math.sin(0.9 * t) + 0.12 * Math.sin(2.7 * t + 1);
    const w = [wind[0] * g, wind[1] * g, 0.15 * Math.sin(1.3 * t)];
    const air = [vel[0] - w[0], vel[1] - w[1], vel[2] - w[2]];
    const airB = qRotateInv(q, air);
    const airspeed = Math.hypot(...air);
    const alpha = Math.atan2(airB[2], airB[0]);
    // actuators
    const spin = smoothstep(0.4, 2, t) * (1 - smoothstep(58.5, 61.5, t));
    const wiggle = 12 * Math.sin(3.1 * t);
    const wF = spin * (W_HOVER + (W_CRUISE - W_HOVER) * smoothstep(14, 20, t) * (1 - smoothstep(36, 42, t)) + 60 * bump(36, 38, 42, 46, t)) + wiggle * spin;
    const wR = spin * (W_HOVER * (1 - smoothstep(16.5, 19.5, t) * (1 - smoothstep(36, 38.5, t)))) - wiggle * spin * (t < 17 || t > 37 ? 1 : 0);
    const wPush = spin * W_CRUISE * smoothstep(12, 16, t) * (1 - smoothstep(38, 42, t));
    const rotorW = new Float64Array(nR);
    model.rotors.forEach((ro, k) => {
      const dither = (k % 2 ? -1 : 1) * 7 * Math.sin((4.1 + 0.6 * k) * t);
      const base = ro.role === 'lift' ? wR : ro.role === 'cruise' ? wPush : wF;
      rotorW[k] = Math.max(0, base + (base > 1 ? dither : 0));
    });
    const cruiseW = smoothstep(18, 21, t) * (1 - smoothstep(35, 37, t));
    const ail = 0.06 * Math.sin(1.1 * t) * cruiseW + 0.22 * bump(21.5, 23, 23.5, 25, t) - 0.22 * bump(31, 32.5, 33, 34.5, t);
    const servo = new Float64Array(nS);
    const flaps = 20 * DEG * (1 - smoothstep(14, 18, t)) * smoothstep(1, 3, t) + 25 * DEG * bump(36, 39, 50, 56, t);
    const elev = (-0.04 + 0.05 * Math.sin(0.7 * t)) * cruiseW - 0.12 * bump(36.5, 38, 41, 44, t);
    const rud = 0.07 * Math.sin(0.9 * t) * cruiseW;
    const tiltTrim = 0.03 * Math.sin(2.3 * t) * (1 - cruiseW) * spin; // differential tilt = hover yaw control
    const tiltIdx = [];
    model.servos.forEach((sv, k) => {
      const name = String(sv.name || '').toLowerCase();
      const side = /( l$|left|-l$| l |fl|rl)/.test(name) ? 1 : /( r$|right|-r$| r |fr|rr)/.test(name) ? -1 : 0;
      if (sv.kind === 'tilt') {
        const h = sv.hoverAngle ?? 0, c = sv.cruiseAngle ?? Math.PI / 2;
        servo[k] = h + (c - h) * frac + (name.includes('yaw') ? 0.15 * Math.sin(0.8 * t) * (1 - cruiseW) : side * tiltTrim);
        tiltIdx.push(k);
      } else if (name.includes('flap') && !name.includes('flaperon')) servo[k] = flaps;
      else if (/ail|elevon|flaperon/.test(name)) servo[k] = (side || 1) * ail + (name.includes('flaperon') ? flaps * 0.5 : 0) + (name.includes('elevon') ? elev : 0);
      else if (/ruddervator/.test(name)) servo[k] = elev + side * rud;
      else if (name.includes('elev')) servo[k] = elev;
      else if (name.includes('rud')) servo[k] = rud;
      else servo[k] = 0.05 * Math.sin(0.8 * t + k) * cruiseW;
    });
    const rotors = [];
    let P = 0;
    for (let k = 0; k < nR; k++) {
      const pk = kP * rotorW[k] ** 3;
      P += pk;
      rotors.push({ rpm: (rotorW[k] * 30) / Math.PI, thrust: kT * rotorW[k] ** 2, power: pk, current: pk / 23, duty: rotorW[k] / 750 });
    }
    P += 30;
    if (integrate) { if (t >= lastT) usedWh += (P * (t - lastT)) / 3600; else usedWh = 0; lastT = t; }
    const capWh = 6 * 4 * 4.5 * 3.6;
    const soc = clamp(1 - usedWh / capWh, 0, 1);
    const ph = phaseAt(t);
    const W = model.mass * G0;
    const wingLift = W * smoothstep(8, 17, p.V) * Math.cos(p.phi) / Math.max(Math.cos(p.phi), 0.3);
    return {
      state: { t, pos: [pN, pE, -p.h], vel, q, omega: [0, 0, p.r], rotorW, servo },
      frame: {
        t, mode: MODE_OF[ph], phase: ph, pos: [pN, pE, -p.h], vel, q, euler: [p.phi / DEG, theta / DEG, p.psi / DEG],
        airspeed, groundspeed: p.V, alt: p.h, vz: -vel[2], alpha: alpha / DEG, beta: 0, nz: 1 / Math.cos(p.phi),
        rotors, servos: Array.from(servo, (s) => s / DEG), tiltDeg: tiltIdx.map((k) => servo[k] / DEG),
        Pbus: P, Pavionics: 30, Vbatt: 6 * (3.55 + 0.6 * soc) - P * 0.0011, Ibatt: P / 23, soc, usedWh,
        wingLift, rotorLift: W - wingLift, wind: w, saturation: 0.04 + 0.3 * bump(15, 16, 17, 18.5, t), transition: p.tilt / (90 * DEG), rho: 1.225,
      },
    };
  }
  return { frameAt, T_END, reset() { usedWh = 0; lastT = 0; } };
}

// ------------------------------------------------------------------------------------------ main
async function main() {
  const qs = new URLSearchParams(location.search);
  const view = document.getElementById('view');
  let model = makeDemoModel();
  if (qs.get('model') === 'mock') {
    // robustness check against the UI mock's generated geometry (src/ui/mock.js, another module)
    const mock = await import('../src/ui/mock.js');
    model = mock.mockBuildVehicle(mock.mockGetPreset(qs.get('preset') || 'tilt-2p2'));
  }
  const framesOnly = qs.get('frames') === '1';
  const scene = createScene(view, { preserveDrawingBuffer: true, camera: qs.get('cam') || 'chase' });
  scene.setModel(model);
  const hud = createHud(view);
  const h0 = scene.aircraft.size.bottom + 0.005;
  const clock = createDemoClock(model, h0);
  const toggles = {
    forces: qs.get('forces') === '1', trail: qs.get('trail') !== '0', xray: qs.get('xray') === '1',
    wash: qs.get('wash') === '1', grid: qs.get('grid') !== '0',
  };
  scene.setToggles(toggles);
  let t = Number(qs.get('t') || 0);
  let playing = qs.get('pause') !== '1';
  const speed = Number(qs.get('speed') || 1);

  const scrub = document.getElementById('scrub');
  const tlabel = document.getElementById('tlabel');
  const playBtn = document.getElementById('play');
  const sync = () => {
    document.querySelectorAll('[data-cam]').forEach((b) => b.classList.toggle('on', b.dataset.cam === scene.cameraMode));
    const tg = scene.getToggles();
    document.querySelectorAll('[data-tog]').forEach((b) => b.classList.toggle('on', !!tg[b.dataset.tog]));
    playBtn.textContent = playing ? 'Pause' : 'Play';
  };
  document.querySelectorAll('[data-cam]').forEach((b) => b.addEventListener('click', () => { scene.setCamera(b.dataset.cam); sync(); }));
  document.querySelectorAll('[data-tog]').forEach((b) => b.addEventListener('click', () => {
    const k = b.dataset.tog; scene.setToggles({ [k]: !scene.getToggles()[k] }); sync();
  }));
  playBtn.addEventListener('click', () => { playing = !playing; sync(); });

  function apply(tt) {
    const { state, frame } = clock.frameAt(tt);
    scene.update(framesOnly ? null : state, frame);
    hud.update(frame);
    scrub.value = String(tt);
    tlabel.textContent = `${tt.toFixed(1)} s`;
  }
  /** Jump to time tt, replaying the path at 25 Hz so the trail is complete. */
  function setTime(tt) {
    scene.resetTrail();
    clock.reset();
    for (let s = 0; s < tt; s += 0.04) apply(s);
    t = tt;
    apply(t);
  }
  scrub.addEventListener('input', () => setTime(Number(scrub.value)));

  setTime(t);
  sync();
  let last = performance.now();
  function tick(now) {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (playing) {
      t += dt * speed;
      if (t > clock.T_END) { t = 0; clock.reset(); }
      apply(t);
    }
    requestAnimationFrame(tick);
  }
  requestAnimationFrame(tick);
  window.__demo = { scene, hud, model, setTime, frameAt: clock.frameAt, setPlaying(p) { playing = !!p; sync(); }, ready: true };
}

if (typeof document !== 'undefined') main();
