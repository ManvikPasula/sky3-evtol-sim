// Motor + propeller operating-point helpers (steady state).
//
// Full-throttle equilibrium: the ESC applies the full bus voltage V; the motor speed settles where motor
// torque equals propeller torque:  Kt·(min((V − Ω·Kt)/Rm, Imax) − I0) = Q_aero(Ω).  Solved by bisection.

import { rotorAero } from './rotor.js';
import { kvToKt, motorElectricalPower, escBusPower } from './motor.js';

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

// ------------------------------------------------------------------------------------------ electrical network (F01)
//
// SIMULTANEOUS BUS SOLVE (physics audit F01). Network: pack = OCV E in series with R (cells + wiring) → DC bus at V →
// n ESC/motor loads (motor.escPrepare records: their bus power P_i(V, k) depends on V only through the duty saturation)
// + a hotel load P_hot (avionics, constant power). At a fixed rotor state the bus voltage is the root of
//     g(V) = V − E + R·I_bus(V) = 0,   I_bus(V) = (Σ P_i(V, 1) + P_hot) / V
// on the admissible range [V_lo, V_hi]:
//     V_lo = max(E/2, V_min, E − R·I_dis,max)   E/2 = the source's maximum-power point (below it a constant-power load sits on
//            the unstable branch: never a physical operating point); V_min = absolute cell-voltage floor (S·2.5 V);
//            E − R·I_dis,max = the enforced discharge current limit (battery.limitsAt)
//     V_hi = max(E, min(E + R·I_chg,max, V_max))   charge acceptance (current limit, charge-voltage ceiling; = E for a full pack)
// g is increasing on that range (constant-power loads: g' = 1 − R·P/V² > 0 above the maximum-power point; a duty-saturated
// motor adds R(2V − e)/(R_m η)/V-type positive terms), so the root is unique. Outcomes:
//   'ok'       g(V_lo) ≤ 0 ≤ g(V_hi): the root, found by two constant-power quadratic steps (exact when no ESC changes its
//              saturation state) and, if that does not meet |g| ≤ 1e-9·E, a bracketed Brent solve (guaranteed).
//   'limited'  g(V_lo) > 0: the loads ask for more than the pack may deliver (current limit, voltage floor or max power) →
//              LOAD SHEDDING: V = V_lo and the motoring ESC current commands are scaled by the common factor k ∈ [0, 1] that
//              makes the loads draw exactly V_lo(E − V_lo)/R (Illinois regula falsi on k; braking ESCs and the hotel load are
//              not shed). limit = 'current' | 'voltage' | 'power' names the active bound.
//   'regen-limited'  g(V_hi) < 0: the loads return more power than the pack may accept → V = V_hi, the pack takes
//              V_hi·(V_hi − E)/R and the surplus P_dump ≥ 0 is dissipated in the ESCs / windings (braking torque unchanged).
//   'brownout' not powered (latched BMS disconnect, model.js), or the hotel load alone cannot be served above V_lo: no current,
//              every bridge open, nothing delivered.
// Power bookkeeping (out): P_req = Σ P_i(V, 1) + P_hot (what the loads ask at the final voltage), P_load = Σ P_i(V, k) + P_hot
// (delivered), P_shed = P_req − P_load ≥ 0, P_term = V·I (pack terminals, < 0 when charging), P_chem = E·I = P_term + P_ohm,
// P_ohm = I²R, P_dump; residualW = P_term − P_load − P_dump (the bus power balance; ≈ 1e-9 relative when 'ok').
// No hidden state: a solve depends only on its arguments (no warm start), so evaluation order and resets cannot change it.

const BUS_TOL = 1e-9;

function busLoad(preps, n, V, k, Phot) {
  let s = Phot;
  for (let i = 0; i < n; i++) s += escBusPower(preps[i], V, k, true);
  return s;
}

/** Brent root of f on [a, b] with f(a)·f(b) ≤ 0 (fa, fb given); returns { x, fx, it }. */
function brentRoot(f, a, b, fa, fb, tol, maxIt = 60) {
  if (Math.abs(fa) < Math.abs(fb)) { [a, b] = [b, a]; [fa, fb] = [fb, fa]; }
  let c = a, fc = fa, d = b - a, mflag = true, it = 0;
  for (; it < maxIt; it++) {
    if (fb === 0 || Math.abs(b - a) < 1e-15 * Math.max(1, Math.abs(b))) break;
    let s;
    if (fa !== fc && fb !== fc) s = (a * fb * fc) / ((fa - fb) * (fa - fc)) + (b * fa * fc) / ((fb - fa) * (fb - fc)) + (c * fa * fb) / ((fc - fa) * (fc - fb));
    else s = b - (fb * (b - a)) / (fb - fa);
    const lo = (3 * a + b) / 4;
    if (!((s > Math.min(lo, b) && s < Math.max(lo, b))) || (mflag && Math.abs(s - b) >= Math.abs(b - c) / 2) || (!mflag && Math.abs(s - b) >= Math.abs(c - d) / 2)) { s = 0.5 * (a + b); mflag = true; } else mflag = false;
    const fs = f(s);
    d = c; c = b; fc = fb;
    if (fa * fs < 0) { b = s; fb = fs; } else { a = s; fa = fs; }
    if (Math.abs(fa) < Math.abs(fb)) { [a, b] = [b, a]; [fa, fb] = [fb, fa]; }
    if (Math.abs(fb) <= tol) { it++; break; }
  }
  return { x: b, fx: fb, it };
}

/**
 * Solve the pack/bus/ESC network (header above). preps: motor.escPrepare records (n used); net: { E, R, Photel, Vmin = 0,
 * IdisMax = ∞, IchgMax = ∞, Vmax = ∞, powered = true }. Writes into and returns `out`: { status, limit, V, I, k, powered,
 * Preq, Pload, Pshed, Phot, Pterm, Pchem, Pohm, Pdump, residualW, residualRel, gV, iterations, Vlo, Vhi }.
 */
export function solveBus(preps, n, net, out = {}) {
  const E = net.E, Phot = net.Photel || 0;
  const R = net.R > 0 ? net.R : 0;
  const IdisMax = net.IdisMax >= 0 ? net.IdisMax : Infinity, IchgMax = net.IchgMax >= 0 ? net.IchgMax : Infinity;
  const Vmin = net.Vmin > 0 ? net.Vmin : 0, Vmax = net.Vmax > 0 ? net.Vmax : Infinity;
  out.limit = null; out.k = 1; out.Pdump = 0; out.iterations = 0; out.powered = net.powered !== false; out.R = R; out.E = E;
  if (!out.powered || !(E > 0)) {
    out.powered = false; out.Vlo = out.Vhi = E;
    return finishBus(out, 'brownout', Math.max(E, 0), 0, 0, 0, busLoad(preps, n, Math.max(E, 1e-6), 1, Phot), 0, Phot);
  }
  if (!(R > 1e-12)) {
    // ideal (stiff) source: V = E, current limits by shedding / dumping
    out.Vlo = out.Vhi = E;
    const P1 = busLoad(preps, n, E, 1, Phot);
    if (P1 > E * IdisMax) {
      const r = shedFactor(preps, n, E, Phot, E * IdisMax);
      if (!r) return finishBus(out, 'brownout', E, 0, 0, 0, P1, 0, Phot);
      out.limit = 'current'; out.iterations = r.it;
      return finishBus(out, 'limited', E, r.P / E, r.k, r.P, P1, 0, Phot);
    }
    if (P1 < -E * IchgMax) { out.limit = 'charge-current'; return finishBus(out, 'regen-limited', E, -IchgMax, 1, P1, P1, -E * IchgMax - P1, Phot); }
    return finishBus(out, 'ok', E, P1 / E, 1, P1, P1, 0, Phot);
  }
  // admissible range (no load evaluation needed)
  let Vlo = 0.5 * E, limit = 'power';
  if (Vmin > Vlo) { Vlo = Vmin; limit = 'voltage'; }
  const Vi = E - R * IdisMax;
  if (Vi > Vlo) { Vlo = Vi; limit = 'current'; }
  if (Vlo > E) Vlo = E;   // no discharge allowed (exhausted / OCV below the floor)
  const Vhi = Math.max(E, Math.min(E + R * IchgMax, Vmax));
  out.Vlo = Vlo; out.Vhi = Vhi;
  const tolV = BUS_TOL * E;
  // fast path: constant-power quadratic steps; a point inside [Vlo, Vhi] with g ≈ 0 is THE root (g is monotone there),
  // and every limit is then satisfied (V ≥ Vlo ⇔ I ≤ I_dis,max and V ≥ V_min; V ≤ Vhi ⇔ charge limits)
  let it = 0, x = NaN, Px = NaN, fx = NaN;
  {
    let P = busLoad(preps, n, E, 1, Phot);
    for (let k = 0; k < 2; k++) {
      const d = E * E - 4 * R * P;
      if (!(d > 0)) break;
      const xq = 0.5 * (E + Math.sqrt(d));
      if (xq < Vlo || xq > Vhi) break;
      const Pq = busLoad(preps, n, xq, 1, Phot), fq = xq - E + (R * Pq) / xq;
      it++;
      if (!(Math.abs(fq) >= Math.abs(fx))) { x = xq; Px = Pq; fx = fq; }
      if (Math.abs(fq) <= tolV) break;
      P = Pq;
    }
    if (Math.abs(fx) <= tolV) { out.iterations = it; return finishBus(out, 'ok', x, (E - x) / R, 1, Px, Px, 0, Phot); }
  }
  // bounds
  const PlLo = busLoad(preps, n, Vlo, 1, Phot);
  const gLo = Vlo - E + (R * PlLo) / Vlo;
  if (gLo > tolV) {
    // load shedding at the floor
    const r = shedFactor(preps, n, Vlo, Phot, (Vlo * (E - Vlo)) / R);
    if (!r) return finishBus(out, 'brownout', E, 0, 0, 0, PlLo, 0, Phot);
    out.limit = limit; out.iterations = it + r.it;
    return finishBus(out, 'limited', Vlo, (E - Vlo) / R, r.k, r.P, PlLo, 0, Phot);
  }
  const PlHi = Vhi === Vlo ? PlLo : busLoad(preps, n, Vhi, 1, Phot);
  const gHi = Vhi - E + (R * PlHi) / Vhi;
  if (gHi < -tolV) {
    // more regeneration than the pack accepts: clamp at the ceiling, dissipate the surplus
    const I = (E - Vhi) / R;
    out.limit = Vhi >= Vmax - 1e-12 ? 'charge-voltage' : 'charge-current'; out.iterations = it;
    return finishBus(out, 'regen-limited', Vhi, I, 1, PlHi, PlHi, Vhi * I - PlHi, Phot);
  }
  if (Math.abs(gLo) <= tolV) return finishBus(out, 'ok', Vlo, (E - Vlo) / R, 1, PlLo, PlLo, 0, Phot);
  if (Math.abs(gHi) <= tolV) return finishBus(out, 'ok', Vhi, (E - Vhi) / R, 1, PlHi, PlHi, 0, Phot);
  // bracketed Brent on [Vlo, Vhi], tightened with the fast-path point when it lies inside
  let a = Vlo, fa = gLo, b = Vhi, fb = gHi;
  if (x > Vlo && x < Vhi && Number.isFinite(fx)) { if (fx < 0) { a = x; fa = fx; } else { b = x; fb = fx; } }
  const r = brentRoot((V) => V - E + (R * busLoad(preps, n, V, 1, Phot)) / V, a, b, fa, fb, tolV);
  out.iterations = it + r.it;
  x = r.x; Px = busLoad(preps, n, x, 1, Phot);
  // I from the network equation at the final voltage (the power-balance residual reports how well g = 0 was met)
  return finishBus(out, 'ok', x, (E - x) / R, 1, Px, Px, 0, Phot);
}

function finishBus(out, status, V, I, k, Pload, Preq, Pdump, Phot) {
  const R = out.R, E = out.E;
  out.status = status; out.V = V; out.I = I; out.k = k;
  out.Pload = Pload; out.Preq = Preq; out.Pshed = Math.max(0, Preq - Pload); out.Phot = status === 'brownout' ? 0 : Phot;
  out.Pterm = V * I; out.Pohm = I * I * R; out.Pchem = E * I; out.Pdump = Pdump;
  out.residualW = out.Pterm - Pload - Pdump;
  out.residualRel = Math.abs(out.residualW) / Math.max(1, Math.abs(out.Pterm), Math.abs(Pload));
  out.gV = V - E + R * I;
  return out;
}

/** Common motoring-command scale k ∈ [0, 1] with busLoad(V, k) = Pa (monotone in k); null if even k = 0 exceeds Pa. */
function shedFactor(preps, n, V, Phot, Pa) {
  const tol = 1e-9 * Math.max(1, Math.abs(Pa));
  let a = 0, fa = busLoad(preps, n, V, 0, Phot) - Pa;
  if (fa > tol) return null;
  let b = 1, fb = busLoad(preps, n, V, 1, Phot) - Pa;
  if (fb <= tol) return { k: 1, P: fb + Pa, it: 0 };
  if (Math.abs(fa) <= tol) return { k: 0, P: fa + Pa, it: 0 };
  let side = 0, it = 0, k = 0, fk = fa;
  for (; it < 80; it++) {
    k = (a * fb - b * fa) / (fb - fa);
    if (!(k > a && k < b)) k = 0.5 * (a + b);
    fk = busLoad(preps, n, V, k, Phot) - Pa;
    if (Math.abs(fk) <= tol || b - a < 1e-14) break;
    if (fk > 0) { b = k; fb = fk; if (side === -1) fa *= 0.5; side = -1; } else { a = k; fa = fk; if (side === 1) fb *= 0.5; side = 1; }
  }
  // never exceed the available power: take the feasible side of the bracket if the last iterate is above
  if (fk > tol) { k = a; fk = busLoad(preps, n, V, a, Phot) - Pa; }
  return { k, P: fk + Pa, it: it + 1 };
}

