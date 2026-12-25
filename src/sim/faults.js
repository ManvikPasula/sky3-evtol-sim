// faults.js — plant-side motor / ESC / rotor faults for the Simulator (runMission opts.faults).
//
//   faults: [ { rotor: <index into model.rotors>, kind: 'fail' | 'degrade', thrustFrac: <0..1>,
//               at: { t: <s> } | { phase: 'takeoff'|'hover'|'front'|'cruise'|'back'|'land', after: <s>, occurrence?: <n> } } ]
//
// PLANT ONLY. The fault changes the physics copy of the rotor (Simulator.plantModel.rotors[i]); the controller keeps its
// nominal model and is not told. It sees the fault only through its sensors: the ESC RPM telemetry of the true rotor speed
// (a dead motor's rotor slows down / windmills), the IMU (the moment and force the rotor no longer makes) and the air data.
// No fault detection or fault-tolerant control is added: what happens is what the existing INDI + WLS allocation +
// quad-chute logic does with it.
//
// kind 'fail' (motor or ESC failure: the motor stops driving). The ESC bridge is open: the motor gets no drive and no
// braking current (I = 0; motor.js escGovernor free-wheel mode, rotor.escBrake = false, with the speed command held at 0 on the
// plant side), so the bus current and power of that motor drop to zero. The only motor torque left is the no-load loss
// −Kt·I0·sgn Ω (bearing friction + iron loss of the spinning magnets). The rotor then follows its own aerodynamics: it
// spins down against its aero torque in hover, windmills in an axial flow (pusher / tilted-forward prop in cruise: negative
// thrust, drag), and a folding prop folds once it has stopped in a forward axial flow (rotor.js). The body-diode clamp of
// the free-wheel mode (generator current into the bus once the back-EMF Ω·Kt exceeds V_bus) is kept; it needs a windmill
// speed above the full-voltage no-load speed and is not reached in practice. thrustFrac is ignored (0) for 'fail'.
//
// kind 'degrade' (damaged / partly lost blade area, e.g. a chipped or cracked prop): at a given rotor speed and inflow the
// rotor makes thrustFrac (= k) of its normal thrust AND aerodynamic torque — the rotor table's CT, CQ, CH (in-plane
// force), CM (hub moment) and the stopped-blade / folded-blade coefficients are all ×k (blade solidity ×k), and the induced
// inflow is recomputed from the scaled CT with the table's own momentum relation (rotor.js inducedInflow; ≈ ×√k in hover),
// so the wake and slipstream are consistent. The motor and ESC are healthy: the governor still holds the commanded speed,
// so the controller can win part of the thrust back by commanding more speed (its INDI loop sees the missing acceleration)
// until the motor saturates. Because the torque is ×k too, the full-voltage speed rises, so the maximum thrust is
// MORE than k × the nominal maximum (e.g. k = 0.5 ⇒ ≈ 0.6–0.7 of the nominal static maximum for the preset rotors).
//
// TRIGGER: at.t fires at the first physics step (2 ms) with t ≥ at.t. at.phase fires once the vehicle has been in that
// phase for at.after seconds (default 0) — in the first occurrence of the phase that lasts that long, or only in the n-th
// occurrence when at.occurrence = n (1-based; e.g. the second hover of a delivery). Phase names are the Simulator's
// (controller mode → phase: takeoff, hover, front, cruise (= fw), back, land). Each fault fires at most once.
//
// SERVO / ACTUATOR FAULTS (audit F28, F22): { servo: <index into model.servos>, kind, at } with the same trigger as above.
// PLANT ONLY, like the rotor faults: the fault replaces the plant copy of the servo record (Simulator.plantModel.servos[j];
// physics/model.js stepServos reads it every step) and, for 'servo-float', the command the plant servo receives. The
// controller is not told: it keeps its nominal servo model and sees the fault only through the servo position feedback
// (sensor packet .servo = achieved position) and the IMU / air data.
//   'servo-jam'   the output shaft freezes at its position at onset (stripped gear / seized linkage / servo electronics
//                 holding the last pulse): plant min = max = that position, rate 0 — the achieved position no longer follows
//                 the command at all. Optional offset (rad, default 0; placement-study E6): the jam position is the onset
//                 position + offset, clamped to the servo travel (an off-trim jam, e.g. a servo hard-over by a few degrees
//                 before it seizes); the step to it is instantaneous. A shared (collective) tilt servo drives every rotor
//                 mapped to it, so its jam freezes all of their hinges.
//   'servo-slow'  rate limit × rateFrac (k, 0 < k ≤ 1): low supply voltage, an overloaded or worn gear train, a servo running
//                 into its current limit. Only the slew-rate limit is scaled; the small-signal lag τ and the travel are kept,
//                 so small corrections are unaffected and large moves (a 90° nacelle tilt, a full-throw aileron) are slow.
//   'servo-float' control-surface linkage disconnected (or an unpowered, back-drivable servo): the surface trails at its
//                 zero-hinge-moment angle. Hinge-moment estimate for an unbalanced plain flap, C_h = C_hα·α + C_hδ·δ = 0
//                 ⇒ δ_float = −(C_hα/C_hδ)·α_local with the floating ratio r = C_hα/C_hδ (floatRatio, default 0.5: plain
//                 flaps of 25–35 % chord without aerodynamic balance have r ≈ 0.3–0.7 in hinge-moment data, e.g. NACA
//                 TR-868 / DATCOM; the free-elevator factor 1 − τ r ≈ 0.7–0.9 of stability texts is the same quantity).
//                 α_local = q·A-weighted angle of attack of the strips the flap covers, from the plant's own strip
//                 evaluation (rotor slipstream, downwash and the vehicle's rates included), δ = gain·servo per flap. Below a
//                 strip dynamic pressure of floatMinQ (15 Pa ≈ 5 m/s) the aerodynamic hinge moment cannot overcome linkage
//                 friction and the surface weight, and the surface stays where it was. The surface then follows the target
//                 with the servo's own lag τ (a free surface at speed is aerodynamically stiff: its natural frequency is far
//                 above the rigid-body modes) and stops at the travel limits. Flutter of a free surface is NOT modelled.
//                 Surface servos only: model.js computes the torque a tilt servo must apply to DRIVE its assembly (F22:
//                 thrust line vs pivot, nacelle weight, gyroscopic and aero moments), but a FREE (floating) tilt assembly
//                 would need its own pivot dynamics, which are not modelled, so 'servo-float' on a tilt servo is rejected.

import { inducedInflow, buildRotorTable } from '../physics/rotor.js';

export const ROTOR_FAULT_KINDS = ['fail', 'degrade'];
export const SERVO_FAULT_KINDS = ['servo-jam', 'servo-slow', 'servo-float'];
export const FAULT_KINDS = [...ROTOR_FAULT_KINDS, ...SERVO_FAULT_KINDS];
export const SERVO_ROLES = ['tilt', 'wing-tilt', 'aileron', 'elevator', 'elevon', 'rudder', 'flap', 'flaperon', 'ruddervator', 'other'];
const FLOAT_RATIO = 0.5, FLOAT_MIN_Q = 15;
export const FAULT_PHASES = ['takeoff', 'hover', 'front', 'cruise', 'back', 'land'];

const SIDE_EPS = 0.02; // m: |y| below this is on the centre line

/**
 * Role of every rotor of a built vehicle model: [{ index, name, role, side, x, y }].
 *   role: 'liftcruise' for every rotor of a tailsitter (the same rotors lift in hover and propel in cruise), else the
 *         builder's role — 'tilt' (tilting rotor or rotor on a tilting wing: tilt-2p2 front, Osprey, tilt-quad, tilt-wing),
 *         'lift' (fixed lift rotor: tilt-2p2 rear, quadplane 4, tilt-tri rear yaw-tilt rotor), 'cruise' (quadplane pusher).
 *   side: 'right' (body y > 2 cm), 'left' (y < −2 cm) or 'center'; x, y: hub position in body axes (m, from the CG).
 */
export function rotorRoles(model) {
  const tail = model.vtolType === 'tailsitter';
  return model.rotors.map((r, index) => {
    const hub = r.hub || [0, 0, 0];
    let role;
    if (tail) role = 'liftcruise';
    else if (r.role === 'tilt' || r.role === 'lift' || r.role === 'cruise') role = r.role;
    else if (r.tiltServo != null && r.tiltServo >= 0) role = 'tilt';
    else if (r.fwMode === 'thrust' && Math.abs((r.axis || [0, 0, -1])[0]) > 0.7) role = 'cruise';
    else role = 'lift';
    const y = hub[1];
    return { index, name: r.name, role, side: y > SIDE_EPS ? 'right' : y < -SIDE_EPS ? 'left' : 'center', x: hub[0], y };
  });
}

/**
 * Role of every servo of a built vehicle model: [{ index, name, kind, role, side, label, y, rotors, surfaces }].
 *   role: 'tilt' (rotor tilt: tilt-2p2 / Osprey / tilt-quad nacelles, tilt-tri rear yaw tilt), 'wing-tilt' (a tilt servo that
 *         also turns lifting surfaces: tilt-wing), and for control surfaces the builder's label — 'aileron', 'elevator',
 *         'rudder', 'elevon', 'flap', 'flaperon' (aileron + flap on one surface), 'ruddervator' (V-tail elevator + rudder) —
 *         or, without a label, from the surface groups it deflects (wing: aileron if one-sided else flap; htail: elevator;
 *         fin: rudder; vtail: ruddervator); else 'other'.
 *   side: 'right' (mean body y of what it moves > 2 cm), 'left' (< −2 cm) or 'center' (a single elevator driving both tail
 *         halves, a wing tilt carrying both rotors); y: that mean (m). rotors / surfaces: names of the parts it moves.
 */
export function servoRoles(model) {
  const surfs = model.surfaces || [];
  return model.servos.map((sv, index) => {
    const rotors = (sv.rotors || []).filter((i) => model.rotors[i]).map((i) => model.rotors[i]);
    // surfaces it deflects as a flap (authoritative for the aero) or turns (tilt-wing)
    const flapped = [], ys = [];
    surfs.forEach((sf, k) => {
      for (const fl of sf.flaps || []) {
        if (fl.servo !== index) continue;
        if (!flapped.includes(sf)) flapped.push(sf);
        for (const i of fl.strips || []) if (sf.strips && sf.strips[i]) ys.push(sf.strips[i].pos[1]);
      }
      if (sf.tiltServo === index && !flapped.includes(sf)) flapped.push(sf);
    });
    const tilted = surfs.filter((sf) => sf.tiltServo === index);
    let role;
    if (sv.kind === 'tilt') role = tilted.some((sf) => sf.group === 'wing' || sf.group === 'rearwing') ? 'wing-tilt' : 'tilt';
    else if (SERVO_ROLES.includes(sv.label) && sv.label !== 'tilt' && sv.label !== 'wing-tilt') role = sv.label;
    else {
      const g = new Set(flapped.map((sf) => sf.group));
      const yMean = ys.length ? ys.reduce((a, b) => a + b, 0) / ys.length : 0;
      if (g.has('wing') || g.has('rearwing')) role = Math.abs(yMean) > SIDE_EPS ? 'aileron' : 'flap';
      else if (g.has('htail')) role = 'elevator';
      else if (g.has('fin')) role = 'rudder';
      else if (g.has('vtail')) role = 'ruddervator';
      else role = 'other';
    }
    const yList = sv.kind === 'tilt' && rotors.length ? rotors.map((r) => (r.hub || [0, 0, 0])[1]) : ys;
    const y = yList.length ? yList.reduce((a, b) => a + b, 0) / yList.length : 0;
    return {
      index, name: sv.name, kind: sv.kind, role, label: sv.label ?? null,
      side: y > SIDE_EPS ? 'right' : y < -SIDE_EPS ? 'left' : 'center', y,
      rotors: rotors.map((r) => r.name), surfaces: flapped.map((sf) => sf.name),
    };
  });
}

/** Validate and normalise opts.faults (throws on a malformed entry so a campaign typo cannot pass silently). */
export function normalizeFaults(faults, model) {
  if (faults == null) return [];
  if (!Array.isArray(faults)) throw new Error('faults must be an array');
  const nR = model.rotors.length, nS = model.servos.length;
  return faults.map((f, n) => {
    const where = `faults[${n}]`;
    if (!f || typeof f !== 'object') throw new Error(`${where}: not an object`);
    const at = normalizeTrigger(f.at, where);
    if (f.servo != null) {
      // servo / actuator fault
      if (f.rotor != null) throw new Error(`${where}: give either rotor or servo, not both`);
      const servo = f.servo;
      if (!Number.isInteger(servo) || servo < 0 || servo >= nS) throw new Error(`${where}: servo must be an index 0..${nS - 1}`);
      const kind = f.kind ?? 'servo-jam';
      if (!SERVO_FAULT_KINDS.includes(kind)) throw new Error(`${where}: servo fault kind must be one of ${SERVO_FAULT_KINDS.join(', ')}`);
      const out = { servo, kind, at };
      if (f.offset != null) {
        if (kind !== 'servo-jam') throw new Error(`${where}: offset applies to 'servo-jam' only`);
        if (!Number.isFinite(f.offset)) throw new Error(`${where}: 'servo-jam' offset must be a finite angle (rad)`);
        if (f.offset !== 0) out.offset = f.offset;
      }
      if (kind === 'servo-slow') {
        const k = f.rateFrac;
        if (!(Number.isFinite(k) && k > 0 && k <= 1)) throw new Error(`${where}: 'servo-slow' needs rateFrac in (0, 1]`);
        out.rateFrac = k;
      }
      if (kind === 'servo-float') {
        if (model.servos[servo].kind === 'tilt') throw new Error(`${where}: 'servo-float' is modelled for control surfaces only (no free tilt-assembly pivot dynamics)`);
        const r = f.floatRatio ?? FLOAT_RATIO, q = f.floatMinQ ?? FLOAT_MIN_Q;
        if (!(Number.isFinite(r) && r >= 0 && r <= 2)) throw new Error(`${where}: floatRatio must be in [0, 2]`);
        if (!(Number.isFinite(q) && q >= 0)) throw new Error(`${where}: floatMinQ must be ≥ 0 Pa`);
        out.floatRatio = r; out.floatMinQ = q;
      }
      return out;
    }
    const rotor = f.rotor;
    if (!Number.isInteger(rotor) || rotor < 0 || rotor >= nR) throw new Error(`${where}: rotor must be an index 0..${nR - 1} (or give servo)`);
    const kind = f.kind ?? 'fail';
    if (!ROTOR_FAULT_KINDS.includes(kind)) throw new Error(`${where}: kind must be 'fail' or 'degrade'`);
    let thrustFrac = kind === 'fail' ? 0 : f.thrustFrac;
    if (kind === 'degrade' && !(Number.isFinite(thrustFrac) && thrustFrac >= 0 && thrustFrac <= 1)) throw new Error(`${where}: 'degrade' needs thrustFrac in [0, 1]`);
    return { rotor, kind, thrustFrac, at };
  });
}

function normalizeTrigger(a0, where) {
  const a = a0 || {};
  if (a.t != null) {
    if (!Number.isFinite(a.t) || a.t < 0) throw new Error(`${where}: at.t must be a time ≥ 0 s`);
    return { t: a.t };
  }
  if (a.phase != null) {
    if (!FAULT_PHASES.includes(a.phase)) throw new Error(`${where}: at.phase must be one of ${FAULT_PHASES.join(', ')}`);
    const after = a.after ?? 0;
    if (!Number.isFinite(after) || after < 0) throw new Error(`${where}: at.after must be ≥ 0 s`);
    const at = { phase: a.phase, after };
    if (a.occurrence != null) {
      if (!Number.isInteger(a.occurrence) || a.occurrence < 1) throw new Error(`${where}: at.occurrence must be an integer ≥ 1`);
      at.occurrence = a.occurrence;
    }
    return at;
  }
  throw new Error(`${where}: at must be { t } or { phase, after }`);
}

/**
 * Rotor table of a rotor whose blade area is ×k (see header, kind 'degrade'): CT, CQ, CH, CM and the stopped / folded
 * blade coefficients ×k, induced inflow from the scaled CT (rotor.js inducedInflow, the relation the table was built with).
 */
export function degradedRotorTable(tb, k) {
  const N = tb.CT.length, nM = tb.nMu;
  const CT = Float64Array.from(tb.CT, (x) => x * k);
  const LI = new Float64Array(N);
  for (let idx = 0; idx < N; idx++) LI[idx] = inducedInflow(tb.lam[Math.floor(idx / nM)], tb.mu[idx % nM], CT[idx]);
  const st = tb.stopped || {};
  const stopped = {};
  for (const key of Object.keys(st)) stopped[key] = Number.isFinite(st[key]) ? st[key] * k : st[key];
  const CT0 = tb.CT0 * k, CQ0 = tb.CQ0 * k;
  return {
    ...tb, CT, LI,
    CQ: Float64Array.from(tb.CQ, (x) => x * k), CH: Float64Array.from(tb.CH, (x) => x * k), CM: Float64Array.from(tb.CM, (x) => x * k),
    CT0, CQ0, FM0: CT0 > 0 && CQ0 > 0 ? Math.pow(CT0, 1.5) / (Math.SQRT2 * CQ0) : 0,
    sigma: tb.sigma * k, stopped, key: `${tb.key}|blade×${k}`,
  };
}

/** New plant rotor record with the fault applied on top of `rotor` (the record is not modified). */
export function faultedRotor(rotor, fault) {
  if (fault.kind === 'fail') return { ...rotor, escBrake: false, faultState: 'failed' };
  const tb = rotor.table || buildRotorTable(rotor);
  return { ...rotor, table: degradedRotorTable(tb, fault.thrustFrac), faultState: `degraded×${fault.thrustFrac}` };
}

/**
 * New plant servo record with a servo fault applied (the record is not modified). `pos` = achieved position at onset (rad).
 * 'servo-jam': travel limits collapsed onto pos (+ fault.offset, clamped to the servo travel) and rate 0 (stepServos clamps
 * the output to [min, max]: frozen exactly); 'servo-slow': rate × rateFrac; 'servo-float': unchanged record (the Simulator
 * drives its command, see floatServoTarget).
 */
export function faultedServo(servo, fault, pos) {
  if (fault.kind === 'servo-jam') {
    if (!fault.offset) return { ...servo, min: pos, max: pos, rate: 0, faultState: 'jammed' };
    const lo = Number.isFinite(servo.min) ? servo.min : -Infinity, hi = Number.isFinite(servo.max) ? servo.max : Infinity;
    const q = Math.min(hi, Math.max(lo, pos + fault.offset));
    return { ...servo, min: q, max: q, rate: 0, faultState: 'jammed', jamPos: q };
  }
  if (fault.kind === 'servo-slow') return { ...servo, rate: (servo.rate ?? 5) * fault.rateFrac, faultState: `slow×${fault.rateFrac}` };
  return { ...servo, faultState: 'floating' };
}

/**
 * Zero-hinge-moment ("floating") servo position of control-surface servo j (see header, 'servo-float'): −r·ᾱ/gain over the
 * flap strips it drives, q·A-weighted, from the plant evaluation `ev` (ev.surfaces[k].strips[i].{alpha, q}, same order as
 * model.surfaces). Returns null when the strip dynamic pressure is below minQ (friction holds the surface) or the servo
 * drives no flap; otherwise the target clamped to the servo travel.
 */
export function floatServoTarget(model, j, ev, ratio = FLOAT_RATIO, minQ = FLOAT_MIN_Q) {
  if (!ev || !ev.surfaces) return null;
  let num = 0, den = 0, area = 0;
  model.surfaces.forEach((sf, k) => {
    const out = ev.surfaces[k];
    if (!out || !out.strips) return;
    for (const fl of sf.flaps || []) {
      if (fl.servo !== j) continue;
      const g = fl.gain === undefined ? 1 : fl.gain;
      if (!g) continue;
      for (const i of fl.strips || []) {
        const d = out.strips[i], st = sf.strips[i];
        if (!d || !st || !Number.isFinite(d.alpha)) continue;
        const w = (d.q || 0) * st.area;
        num += (w * -ratio * d.alpha) / g; den += w; area += st.area;
      }
    }
  });
  if (!(area > 0) || den / area < minQ) return null;
  const sv = model.servos[j];
  return Math.min(sv.max, Math.max(sv.min, num / den));
}
