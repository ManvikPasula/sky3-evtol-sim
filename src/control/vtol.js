// VTOL transition helpers: default parameters and tilt schedules.
//
// Transition logic follows PX4 (tiltrotor.cpp / standard.cpp / tailsitter.cpp, v1.15) adapted to an
// INDI + WLS inner loop (see docs/research/03-vtol-control-transition.md):
//  * Tilt-rotor front transition: P1 tilts to tiltP1 at tiltRate while accelerating at accelFront with
//    the fuselage held at pitchFront; once airspeed ≥ vBlend the tilt follows the corridor schedule
//    χ(V); at V ≥ vTrans (and t ≥ minTime) P2 tilts to cruise over p2Dur while rear (fwMode 'off')
//    rotors are ramped out of the allocation. Fixed-wing mode starts when tilt reaches cruise.
//  * Standard (quadplane): the pusher accelerates (Fx row), lift rotors hold altitude; FW at vTrans,
//    lift rotors ramp out over liftRampDown while still available for moments ("Q-assist").
//  * Tailsitter: attitude setpoint pitched from 90° to the FW pitch at tailsitterPitchRate; FW when
//    pitch ≤ fw + 25° and V ≥ vTrans.
//  * Tilt-wing: wing tilt follows the corridor schedule χ(V) (rate limited), FW when χ = 1.
//  * Back transition: tilt back at 1/btTiltDur, lift rotors re-enabled, deceleration target decelBack
//    via the PX4 decel→pitch integrator (θ ∈ [0, pitchBackMax]); hover when groundspeed < vHover.

import { interp1, clamp, DEG } from '../core/math.js';

export const DEFAULT_TRANSITION = {
  vBlend: 11, vTrans: 15, tiltP1: 0.4, tiltRate: 0.5 /*fraction per s*/, p2Dur: 0.8,
  tiltSchedule: null, accelFront: 2.0, pitchFront: 2 * DEG, minTime: 2.0, frontTimeout: 25,
  decelBack: 2.0, decelI: 0.15, pitchBackMax: 17 * DEG, vHover: 4.0, backTimeout: 20, btTiltDur: 1.8,
  liftRampDown: 1.5, tailsitterPitchRate: 25 * DEG, tailsitterFwPitch: 6 * DEG, tailsitterBackRate: 30 * DEG,
  altLossAbort: 15, minAltitude: 8,
  frontPitchRateDeg: 6, // fuselage pitch setpoint slew from the hover attitude to pitchFront at front-transition start
  fwQcAltErr: 12, // FW quad-chute: altitude more than this below the FW altitude setpoint → back transition
};

export const DEFAULT_CONTROL = {
  mcRateBW: [12, 12, 6], mcAttBW: [5, 5, 2.5], fwRateBW: [9, 9, 5], fwAttBW: [4, 4, 0],
  rateMaxDeg: [200, 200, 90],
  posKp: [0.9, 1.2], velKp: [1.8, 3.0], velKi: [0.4, 0.8], velMaxH: 6, velUp: 2.5, velDown: 1.5,
  // INDI feedback filter (gyro → ω̇, RPM-thrust, servo state): 10 Hz is ≥ 4× the ~2 Hz bandwidth of the
  // 18–20″ rotors, so the synchronised-filter delay costs little, while the derivative of gyro vibration
  // noise (∝ f_c^1.5) is 3.7× lower than at 25 Hz. Force channels (external-force estimate) use a slower
  // 3 Hz pair — still above the ~1 Hz position/velocity loops. Transition tilts may move ±tiltAuthDeg
  // about their schedule for control.
  accMaxH: 3.5, accMaxV: 4, tiltMaxDeg: 30, indiCutoffHz: 10, indiForceCutoffHz: 3, tiltAuthDeg: 35,
  airTau: 0.1, tecsVdotTau: 0.4,
  cruiseSpeed: 18, rollMaxDeg: 30, pitchMinDeg: -15, pitchMaxDeg: 20, landDescent: 1.0, landFinalDescent: 0.6,
  takeoffClimb: 2.0, yawWeight: 0.4,
};

/**
 * Default corridor-centre schedule (fraction of hover→cruise tilt vs airspeed) built from vBlend and
 * vTrans when the preset gives none: most of the tilt happens in the last few m/s before wing-borne
 * speed (research §6.1 table).
 */
export function defaultTiltSchedule(tr) {
  const vb = tr.vBlend, vt = tr.vTrans;
  return [
    [0, tr.tiltP1 ?? 0.4],
    [vb, tr.tiltP1 ?? 0.4],
    [vb + 0.6 * (vt - vb), Math.max(tr.tiltP1 ?? 0.4, 0.6)],
    [vt, 0.85],
    [vt + 2, 1.0],
  ];
}

export function scheduleFraction(schedule, V) {
  const xs = schedule.map((p) => p[0]), ys = schedule.map((p) => p[1]);
  return clamp(interp1(xs, ys, V), 0, 1);
}
