// motor.js — brushless DC motor + RPM-governing ESC (SPEC §2.3).
//
// MOTOR: standard three-constant model (Drela, "QPROP formulation"; research 01 §4.1):
//     Kt = Ke = 60 / (2π Kv)                [N m/A = V s/rad]
//     I  = (V_applied − Ω·Kt) / Rm          clamped to [−0.3·Imax, Imax] (ESC current limit; SPEC)
//     Qm = Kt (I − I0·sgn Ω)                (I0 = no-load current: friction + iron loss, only when spinning)
//     P_elec = V_applied·I,  P_shaft = Qm·Ω,  η_m = P_shaft / P_elec < 1
// The sign function of the friction term is regularised linearly over |Ω| < 2 rad/s (≈ 20 rpm) so the
// derivative stays bounded for the RK4 integrator; elsewhere it is exactly sgn(Ω).
// Neglected: winding inductance (L/R ≈ 0.1–0.5 ms ≪ dt), Rm/Kt temperature drift, speed-dependent I0.
//
// ESC GOVERNOR (closed-loop RPM command, research 01 §4.5 mode 2). Model-inversion form of SPEC's
// feed-forward + proportional law:
//     V = Ω_cmd·Kt + (Q_load/Kt + I0)·Rm + Kp·Kt·(Ω_cmd − Ω),     Kp = τ_e/τ_d − 1,   τ_e = J·Rm/Kt²
// which, while unsaturated, yields exactly first-order speed dynamics J Ω̇ = J (Ω_cmd − Ω)/τ_d (the
// feed-forward cancels the instantaneous aerodynamic load and friction). duty = clamp(V/Vbus, 0, 1).
// τ_d = rotor.escTau if given, else the motor's own electromechanical time constant τ_e clamped to
// [20, 120] ms (≈ 25–30 ms for an 18″ prop on an MN501-class motor, ≈ 60–70 ms for 26–28″; research 01
// §4.4 quotes 30–40 ms and 60–100 ms). Current and duty saturation make large steps slew-limited.
// OmegaCmd ≤ 0 ⇒ duty 0 with the low-side switches closed (active braking / "brake on stop"): the motor
// becomes a shorted generator, I = −Ω·Kt/Rm (clamped to −0.3·Imax by motorCurrent), so a commanded stop
// decelerates the rotor within a few tenths of a second instead of coasting on aerodynamic drag alone.
// rotor.escBrake === false selects a free-wheeling ESC instead (switches open, I = 0 while |Ω·Kt| < Vbus):
// the rotor then coasts down on aerodynamic drag and friction only (research 01 §4.4: τ_down ≈ 0.3 s).
//
// POWER: P_bus = V_applied·I/η_ESC for motoring current; braking/regenerated energy is dissipated in the
// windings and ESC (no regeneration into the pack), so P_bus = 0 for I ≤ 0.

import { clamp } from '../core/math.js';
import { estimateRotorInertia } from './rotor.js';

export const kvToKt = (Kv) => 60 / (2 * Math.PI * Kv); // N·m/A (= V·s/rad)

const OMEGA_FRICTION_EPS = 2; // rad/s, regularisation of sgn(Ω) in the friction term
const TAU_MIN = 0.02, TAU_MAX = 0.12;

/** Phase (DC-equivalent) motor current for applied voltage and speed. */
export function motorCurrent(motor, Vapplied, Omega) {
  const Kt = kvToKt(motor.Kv);
  const Imax = motor.Imax ?? Infinity;
  const I = (Vapplied - Omega * Kt) / motor.Rm;
  return clamp(I, -0.3 * Imax, Imax);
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
 * RPM-governing ESC. Returns { duty ∈ [0,1], Vapplied, braking }.
 * @param rotor    Rotor with motor { Kv, Rm, I0, Imax } and inertia J
 * @param OmegaCmd commanded rotor speed (rad/s); ≤ 0 commands a braked stop
 * @param Omega    measured rotor speed (rad/s)
 * @param Vbus     DC bus (battery terminal) voltage (V)
 * @param Qload    current aerodynamic load torque (N m)
 */
export function escGovernor(rotor, OmegaCmd, Omega, Vbus, Qload) {
  const m = rotor.motor;
  const Kt = kvToKt(m.Kv), Rm = m.Rm, I0 = m.I0 ?? 0;
  if (!(OmegaCmd > 0) || !(Vbus > 0)) {
    if (rotor.escBrake === false && Vbus > 0) {
      // free-wheel: all switches open; the terminals float at the back-EMF (I = 0) until it exceeds the bus,
      // then the body diodes clamp them to ±Vbus (generator current into the bus).
      const Vt = clamp(Omega * Kt, -Vbus, Vbus);
      return { duty: Math.abs(Vt) / Vbus, Vapplied: Vt, braking: false };
    }
    return { duty: 0, Vapplied: 0, braking: true };
  }
  const J = rotorInertia(rotor);
  const tau = governorTau(rotor);
  const sg = clamp(Omega / OMEGA_FRICTION_EPS, -1, 1);
  let Ireq = (Qload || 0) / Kt + I0 * sg + (J * (OmegaCmd - Omega)) / (Kt * tau);
  const Imax = m.Imax ?? Infinity;
  if (Ireq > Imax) Ireq = Imax; else if (Ireq < -0.3 * Imax) Ireq = -0.3 * Imax;
  const V = Omega * Kt + Ireq * Rm;
  const duty = clamp(V / Vbus, 0, 1);
  return { duty, Vapplied: duty * Vbus, braking: false };
}

/** Battery-side electrical power drawn by one motor+ESC (W). No regeneration. η_ESC is clamped to (0, 1]. */
export function motorElectricalPower(I, Vapplied, escEff = 0.95) {
  return I > 0 && Vapplied > 0 ? (Vapplied * I) / (escEff > 0 && escEff < 1 ? escEff : 1) : 0;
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
