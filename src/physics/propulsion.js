// Motor + propeller operating-point helpers (steady state).
//
// Full-throttle equilibrium: the ESC applies the full bus voltage V; the motor speed settles where motor
// torque equals propeller torque:  Kt·(min((V − Ω·Kt)/Rm, Imax) − I0) = Q_aero(Ω).  Solved by bisection.

import { rotorAero } from './rotor.js';
import { kvToKt, motorElectricalPower } from './motor.js';

export function fullThrottleOmega(rotor, Vbus, rho, vRelHub = [0, 0, 0], axis = rotor.axis) {
  const Kt = kvToKt(rotor.motor.Kv);
  const Rm = rotor.motor.Rm, I0 = rotor.motor.I0 ?? 0, Imax = rotor.motor.Imax ?? 1e9;
  const f = (Om) => {
    const I = Math.min((Vbus - Om * Kt) / Rm, Imax);
    return Kt * (I - I0) - rotorAero(rotor, Om, vRelHub, axis, rho).Q;
  };
  let lo = 0, hi = Vbus / Kt;
  if (f(lo) <= 0) return 0;
  for (let i = 0; i < 40; i++) {
    const mid = 0.5 * (lo + hi);
    if (f(mid) > 0) lo = mid; else hi = mid;
  }
  return 0.5 * (lo + hi);
}

/**
 * Steady-state electrical operating point for a rotor held at Omega (torque balance Kt·(I − I0) = Q_aero).
 * A windmilling rotor (Q_aero < −Kt·I0) needs generator current I < 0; like the simulator (motor.js
 * motorElectricalPower) the ESC then regenerates: Pel = V·I·η_ESC < 0 while V > 0 (0 for a phase short).
 * V and I are the motor-side (phase, DC-equivalent) values; Pel is battery-side. Bus-voltage and current limits
 * are not applied (see fullThrottleOmega).
 */
export function operatingPoint(rotor, Omega, rho, vRelHub = [0, 0, 0], axis = rotor.axis) {
  const Kt = kvToKt(rotor.motor.Kv);
  const a = rotorAero(rotor, Omega, vRelHub, axis, rho);
  const I = a.Q / Kt + (Omega > 0 ? rotor.motor.I0 ?? 0 : 0);
  const V = Omega * Kt + I * rotor.motor.Rm;
  const Pel = motorElectricalPower(I, Math.max(V, 0), rotor.escEff > 0 ? rotor.escEff : 0.95);
  return { T: a.T, Q: a.Q, I, V, Pel, Pmech: a.Pmech, eta: Pel > 0 && a.Pmech > 0 ? a.Pmech / Pel : 0 };
}
