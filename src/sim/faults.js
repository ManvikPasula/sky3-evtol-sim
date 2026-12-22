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

import { inducedInflow, buildRotorTable } from '../physics/rotor.js';

export const FAULT_KINDS = ['fail', 'degrade'];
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

/** Validate and normalise opts.faults (throws on a malformed entry so a campaign typo cannot pass silently). */
export function normalizeFaults(faults, model) {
  if (faults == null) return [];
  if (!Array.isArray(faults)) throw new Error('faults must be an array');
  const nR = model.rotors.length;
  return faults.map((f, n) => {
    const where = `faults[${n}]`;
    if (!f || typeof f !== 'object') throw new Error(`${where}: not an object`);
    const rotor = f.rotor;
    if (!Number.isInteger(rotor) || rotor < 0 || rotor >= nR) throw new Error(`${where}: rotor must be an index 0..${nR - 1}`);
    const kind = f.kind ?? 'fail';
    if (!FAULT_KINDS.includes(kind)) throw new Error(`${where}: kind must be 'fail' or 'degrade'`);
    let thrustFrac = kind === 'fail' ? 0 : f.thrustFrac;
    if (kind === 'degrade' && !(Number.isFinite(thrustFrac) && thrustFrac >= 0 && thrustFrac <= 1)) throw new Error(`${where}: 'degrade' needs thrustFrac in [0, 1]`);
    const a = f.at || {};
    let at;
    if (a.t != null) {
      if (!Number.isFinite(a.t) || a.t < 0) throw new Error(`${where}: at.t must be a time ≥ 0 s`);
      at = { t: a.t };
    } else if (a.phase != null) {
      if (!FAULT_PHASES.includes(a.phase)) throw new Error(`${where}: at.phase must be one of ${FAULT_PHASES.join(', ')}`);
      const after = a.after ?? 0;
      if (!Number.isFinite(after) || after < 0) throw new Error(`${where}: at.after must be ≥ 0 s`);
      at = { phase: a.phase, after };
      if (a.occurrence != null) {
        if (!Number.isInteger(a.occurrence) || a.occurrence < 1) throw new Error(`${where}: at.occurrence must be an integer ≥ 1`);
        at.occurrence = a.occurrence;
      }
    } else throw new Error(`${where}: at must be { t } or { phase, after }`);
    return { rotor, kind, thrustFrac, at };
  });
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
