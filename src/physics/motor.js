// motor.js — brushless DC motor + RPM-governing ESC (SPEC §2.3).
//
// MOTOR: standard three-constant model (Drela, "QPROP formulation"; research 01 §4.1):
//     Kt = Ke = 60 / (2π Kv)                [N m/A = V s/rad]
//     I  = (V_applied − Ω·Kt) / Rm          clamped to the ESC phase-current limits [−I_brake, Imax]
//     Qm = Kt (I − I0·sgn Ω)                (I0 = no-load current: friction + iron loss, only when spinning)
//     P_elec = V_applied·I,  P_shaft = Qm·Ω,  η_m = P_shaft / P_elec < 1
// The sign function of the friction term is regularised linearly over |Ω| < 2 rad/s (≈ 20 rpm) so the
// derivative stays bounded for the RK4 integrator; elsewhere it is exactly sgn(Ω).
// Neglected: winding inductance (L/R ≈ 0.1–0.5 ms ≪ dt; the ESC's current regulator hides it), Rm/Kt temperature drift,
// speed-dependent I0.
//
// ESC = current-regulated 3-phase bridge (synchronous rectification / FOC class: BLHeli_32 "damped light", AM32,
// T-Motor Flame/Alpha). It applies a DC-equivalent voltage V = duty·V_bus and limits the phase current to
// I ∈ [−I_brake, Imax], with Imax = motor.Imax and I_brake = rotor.escBrakeImax ?? motor.ImaxBrake ?? motor.Imax (FOC ESCs
// limit both directions symmetrically). Voltage range: V ∈ [0, V_bus] (2-quadrant: motoring and braking), or
// V ∈ [−V_bus, V_bus] with rotor.escBrake === 'hold' (vector control can oppose the back-EMF: zero-speed / position hold,
// as needed to index stopped lift props).
//
// GOVERNOR (closed-loop RPM command, research 01 §4.5 mode 2). Model-inversion form of SPEC's feed-forward +
// proportional law:
//     I_req = Q_load/Kt + I0 + J(Ω_cmd − Ω)/(Kt τ_d),   V = Ω·Kt + I_req·Rm   (clamped as above)
// which, while unsaturated, yields exactly first-order speed dynamics J Ω̇ = J (Ω_cmd − Ω)/τ_d (the feed-forward
// cancels the instantaneous aerodynamic load and friction). duty = |V|/Vbus. τ_d = rotor.escTau if given, else the motor's
// own electromechanical time constant τ_e = J·Rm/Kt² clamped to [20, 120] ms (≈ 25–30 ms for an 18″ prop on an
// MN501-class motor, ≈ 60–70 ms for 26–28″; research 01 §4.4 quotes 30–40 ms and 60–100 ms). Current and voltage
// saturation make large steps slew-limited.
//
// BRAKING. A decelerating or commanded-stop (Ω_cmd ≤ 0) rotor is braked by the same current loop toward Ω = 0
// ("active braking", default). With V ≥ 0 the braking current is bounded by
//     I ≥ max(−I_brake, −Ω·Kt/Rm)
// i.e. by the ESC current limit at speed and by the winding resistance (phase short, V = 0) at low speed, where the
// braking torque Kt²Ω/Rm vanishes with Ω. While V > 0 the generated power V·|I| flows back to the bus (regeneration);
// at V = 0 it is all dissipated in the windings. A windmilling prop can therefore be stopped iff Kt·min(I_brake,
// ΩKt/Rm) − Kt·I0 exceeds the windmilling torque at every Ω below the windmill speed: e.g. an 18×8 folding prop on an
// MN501-S KV300 (Kt 0.032, Rm 45 mΩ, 40 A) in 26 m/s axial flow needs ≤ 0.85 N m (peak at Ω ≈ 300 rad/s) against
// 1.27 N m available; near Ω = 0 the folding blades remove the windmilling torque (rotor.js), so the rotor stops and
// folds (tests/motor.test.js). (Before: braking current clamped to −0.3·Imax = 0.38 N m ⇒ no stop above ≈ 18 m/s.)
// rotor.escBrake: undefined/true/'active' = current-regulated braking (default); 'hold' = also V < 0 (holds Ω = 0
// against a windmilling torque, drawing I²R from the bus); 'short' = passive brake-on-stop (Ω_cmd ≤ 0 ⇒ duty 0, phases
// shorted: I = −ΩKt/Rm, no regulation, no regeneration); false = free-wheel (switches open, I = 0 until the back-EMF
// exceeds the bus, then the body diodes clamp the terminals to ±Vbus: generator current into the bus).
//
// POWER: P_bus = V·I/η_ESC when the bridge draws power (V·I > 0) and V·I·η_ESC when it returns power (V·I < 0,
// regenerative braking or diode rectification): the pack is charged, usedAh/usedJ decrease. P_bus = 0 for a phase short.

import { clamp } from '../core/math.js';
import { estimateRotorInertia } from './rotor.js';

export const kvToKt = (Kv) => 60 / (2 * Math.PI * Kv); // N·m/A (= V·s/rad)

const OMEGA_FRICTION_EPS = 2; // rad/s, regularisation of sgn(Ω) in the friction term
const TAU_MIN = 0.02, TAU_MAX = 0.12;

/** ESC braking (generator) current limit of a motor record (A, > 0). */
export function brakeCurrentLimit(motor, rotor) {
  const v = (rotor && rotor.escBrakeImax) ?? motor.ImaxBrake ?? motor.Imax;
  return v > 0 ? v : Infinity;
}

/**
 * Phase (DC-equivalent) motor current for applied voltage and speed, clamped to the ESC phase-current limits
 * [−I_brake, Imax] (I_brake = motor.ImaxBrake ?? motor.Imax).
 */
export function motorCurrent(motor, Vapplied, Omega, Ibrake = brakeCurrentLimit(motor)) {
  const Kt = kvToKt(motor.Kv);
  const Imax = motor.Imax ?? Infinity;
  const I = (Vapplied - Omega * Kt) / motor.Rm;
  return I > Imax ? Imax : I < -Ibrake ? -Ibrake : I;
}

/** Shaft torque delivered by the motor (N m). */
export function motorTorque(motor, I, Omega) {
  const Kt = kvToKt(motor.Kv);
  const I0 = motor.I0 ?? 0;
  const sg = clamp(Omega / OMEGA_FRICTION_EPS, -1, 1);
  return Kt * (I - I0 * sg);
}

/** Rotor + bell polar inertia (kg m²), falling back to an estimate from the diameter. */
export function rotorInertia(rotor) {
  return rotor.J > 0 ? rotor.J : estimateRotorInertia(rotor.D ?? 2 * rotor.R, rotor.blades ?? 2);
}

/** Electromechanical time constant τ_e = J·Rm/Kt² (s). */
export function motorTimeConstant(rotor) {
  const Kt = kvToKt(rotor.motor.Kv);
  return (rotorInertia(rotor) * rotor.motor.Rm) / (Kt * Kt);
}

/** Closed-loop speed time constant used by the governor (s). */
export function governorTau(rotor) {
  if (rotor.escTau > 0) return rotor.escTau;
  return clamp(motorTimeConstant(rotor), TAU_MIN, TAU_MAX);
}

/**
 * RPM-governing ESC. Returns { duty ∈ [0,1], Vapplied, braking, Ibrake }.
 * @param rotor    Rotor with motor { Kv, Rm, I0, Imax, ImaxBrake? }, inertia J, optional escBrake / escBrakeImax / escTau
 * @param OmegaCmd commanded rotor speed (rad/s); ≤ 0 commands a braked stop
 * @param Omega    measured rotor speed (rad/s)
 * @param Vbus     DC bus (battery terminal) voltage (V)
 * @param Qload    current aerodynamic load torque (N m, ≥ 0 when absorbing power, < 0 windmilling)
 */
export function escGovernor(rotor, OmegaCmd, Omega, Vbus, Qload) {
  const m = rotor.motor;
  const Kt = kvToKt(m.Kv), Rm = m.Rm, I0 = m.I0 ?? 0;
  const Ib = brakeCurrentLimit(m, rotor);
  if (!(Vbus > 0)) return { duty: 0, Vapplied: 0, braking: true, Ibrake: Ib };
  const mode = rotor.escBrake;
  const stop = !(OmegaCmd > 0);
  if (stop && mode === false) {
    // free-wheel: all switches open; the terminals float at the back-EMF (I = 0) until it exceeds the bus,
    // then the body diodes clamp them to ±Vbus (generator current into the bus).
    const Vt = clamp(Omega * Kt, -Vbus, Vbus);
    return { duty: Math.abs(Vt) / Vbus, Vapplied: Vt, braking: false, Ibrake: Ib };
  }
  if (stop && mode === 'short') return { duty: 0, Vapplied: 0, braking: true, Ibrake: Ib };
  const J = rotorInertia(rotor);
  const tau = governorTau(rotor);
  const target = stop ? 0 : OmegaCmd;
  const sg = clamp(Omega / OMEGA_FRICTION_EPS, -1, 1);
  let Ireq = (Qload || 0) / Kt + I0 * sg + (J * (target - Omega)) / (Kt * tau);
  const Imax = m.Imax ?? Infinity;
  if (Ireq > Imax) Ireq = Imax; else if (Ireq < -Ib) Ireq = -Ib;
  const Vmin = mode === 'hold' ? -Vbus : 0;
  const V = clamp(Omega * Kt + Ireq * Rm, Vmin, Vbus);
  return { duty: Math.abs(V) / Vbus, Vapplied: V, braking: stop || Ireq < 0, Ibrake: Ib };
}

/**
 * Battery-side electrical power of one motor+ESC (W): V·I/η when drawing power, V·I·η when regenerating (< 0).
 * η_ESC is clamped to (0, 1].
 */
export function motorElectricalPower(I, Vapplied, escEff = 0.95) {
  const P = Vapplied * I;
  const e = escEff > 0 && escEff < 1 ? escEff : 1;
  return P > 0 ? P / e : P * e;
}

/** Rotor angular acceleration (rad/s²). */
export function omegaDot(rotor, Qm, Qaero) {
  return (Qm - Qaero) / rotorInertia(rotor);
}

/**
 * Steady-state motor operating point at applied voltage V and speed Ω:
 * { I, Qm, Pelec, Pshaft, eta } (eta = shaft/electrical, 0 when not motoring).
 */
export function motorOperatingPoint(motor, Vapplied, Omega) {
  const I = motorCurrent(motor, Vapplied, Omega);
  const Qm = motorTorque(motor, I, Omega);
  const Pelec = Vapplied * I;
  const Pshaft = Qm * Omega;
  return { I, Qm, Pelec, Pshaft, eta: Pelec > 0 && Pshaft > 0 ? Pshaft / Pelec : 0 };
}
