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
  // ATTITUDE / RATE QUAD-CHUTE (front transition, FW, back transition → multicopter mode; controller.js _qcMonitor).
  // PX4 VT_FW_QC_P / VT_FW_QC_R are absolute pitch/roll limits (user-set, default off); ArduPilot's Q_ASSIST_ANGLE
  // (default 30°, Q_ASSIST_DELAY 0.5 s) is an attitude-ERROR trigger. Pitch and bank are the elevations of body x and
  // body y (type-independent, no Euler singularity for a nose-up tailsitter); errors are against the attitude setpoint.
  // Thresholds were fixed from that practice before the matrix was run, then checked against the normal-flight peaks of
  // the calm/hot/cold runs of every preset (front/FW/back, realistic sensors). First check (before the nav-error model):
  // pitch error ≤ 10.5°, bank error ≤ 13.2° and |bank| ≤ 12° (tilt-tri back-transition roll oscillation at ≈ V_s),
  // |ω| ≤ 84°/s (same event). Final matrix (nav errors, TECS airspeed filter): pitch error ≤ 11.3° (tilt-wing back,
  // tailsitter FW entry 10.5°), bank error ≤ 7.7°, |bank| ≤ 6.0°, |ω| ≤ 60°/s (tailsitter pitch-over); no quad-chute in
  // any calm/hot/cold/gust run. Margins ≥ 2.7× pitch error, ≥ 2.3× bank error, ≥ 5× bank, ≥ 1.4× rate.
  // Those matrix missions fly straight lines only. Manoeuvres (integration review): a manual full roll-stick reversal
  // in FW is a 2·rollMax bank-error STEP flown at 120–150°/s; with the bare tests every preset quad-chuted on it (bank
  // error > 30° for 0.25 s; |ω| > 120°/s for 0.1 s). Hence (controller _qcMonitor): an error counts only while it is not
  // recovering at the rate a rate-limited response needs, the rate guard only while the motion INCREASES the attitude
  // error (a tumble), and the absolute bank limit stays ≥ qcRollMarginDeg above control.rollMaxDeg. Thresholds unchanged.
  qcPitchErrDeg: 30, qcRollErrDeg: 30, qcRollDeg: 60, qcAttTime: 0.25, // attitude conditions, persistence (s)
  qcRollMarginDeg: 30, // absolute bank limit = max(qcRollDeg, rollMaxDeg + this) (default 30° bank envelope → 60°)
  qcRecoverRateDeg: 30, // an error shrinking at ≥ this (or on course back under its threshold) is recovering, not a departure
  qcRateDeg: 120, qcRateTime: 0.1, // |ω| guard (while the attitude error grows): a tumble shows 150–250°/s
  // TURBULENCE-AWARE BACK TRANSITION (controller.js _turbUpdate / _turbMargin). The wing-borne part of the back
  // transition flies the wing at α_stall − 3° (α protections), and the nav AoA cannot see vertical gusts. A vertical
  // gust w_g adds Δα = w_g / V, so the protected limit is lowered by turbAlphaK σ_ŵ / V (≤ turbAlphaMaxDeg), with σ_ŵ
  // the vertical-gust intensity measured in FW flight from the wing's lift response (high-pass of the lift-based AoA,
  // τ turbHpTau, variance over turbVarTau). k = 2 (2σ, ≈ 2.3 % one-sided exceedance of a Gaussian gust), chosen before
  // the matrix was run. A lower α limit means the wing carries less at a given speed, i.e. the rotors take the weight at
  // a higher speed (in 6.5 m/s 'auto' Dryden turbulence at 30 m, σ_w ≈ 0.65 m/s: ≈ 5.4° at 14 m/s → hand-over at
  // ≈ 1.3 V_s instead of ≈ 1.1 V_s). Measured σ_ŵ in the matrix: 0.40–0.60 m/s in the 6.5 m/s wind cases, 0.05–0.15 m/s
  // in calm air (estimator floor: sensor noise, TECS settling — a conservative ≤ 1° residual margin). Applied to the 'standard' and 'tiltrotor' types only
  // (rotor lift independent of the wing attitude; see controller _turbMargin for why it hurts tailsitters / tilt-wings).
  // A/B (wind0/90/180 × seeds 0/5/9/13, realistic sensors, those five presets): 3 back-stall failures removed, none added;
  // back-transition energy +3…+23 % (+0.03…+0.16 Wh per transition; quadplane the largest: its lift rotors take more of
  // the weight earlier).
  turbAlphaK: 2, turbAlphaMaxDeg: 5, turbHpTau: 4, turbVarTau: 10,
  // COMMITTED-TO-ROTORS on altitude loss: the wing protections of the back transition (tilt-wing tilt hold, α pitch
  // ceiling) are released for the rest of the transition once the aircraft has sunk backSinkRelease below the hold
  // altitude — the wing is then not carrying the aircraft, and holding it wing-borne only blocks the rotors (tilt-wing,
  // 6.5 m/s head wind: wing stalled at 1.1–1.3 V_s in a −23° descent, tilt frozen at χ = 0.87 by the hold, the α ceiling
  // pinned at −6°, rotors at idle → 28 m altitude loss into the ground). Same 1.0 m as the tailsitter (tsAlphaProtSink).
  backSinkRelease: 1.0,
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
