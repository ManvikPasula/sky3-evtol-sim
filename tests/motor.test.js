// Tests for src/physics/motor.js — BLDC three-constant model, RPM-governing ESC, braking.
// References: research 01 §4.1–4.5 (T-Motor listings [S], independent motor-model check [B]).
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  kvToKt, motorCurrent, motorTorque, escGovernor, motorElectricalPower, omegaDot, motorOperatingPoint,
  motorTimeConstant, governorTau, rotorInertia, brakeCurrentLimit,
} from '../src/physics/motor.js';
import { rotorAero, defaultBladeGeometry } from '../src/physics/rotor.js';

const IN = 0.0254, RPM = (2 * Math.PI) / 60, G0 = 9.80665, RHO = 1.225;

// Motors: research 01 §4.2 / presets.js (Kv [rpm/V], Rm [Ω], I0 [A], Imax [A] = ESC current limit)
const MN501_240 = { Kv: 240, Rm: 0.085, I0: 0.6, Imax: 40 };
const MN601_170 = { Kv: 170, Rm: 0.115, I0: 0.5, Imax: 40 };
const U7_280 = { Kv: 280, Rm: 0.071, I0: 0.5, Imax: 35 };
const MN501_300 = { Kv: 300, Rm: 0.045, I0: 1.0, Imax: 40 };
const MN501_360 = { Kv: 360, Rm: 0.031, I0: 1.2, Imax: 45 };
const U8_190 = { Kv: 190, Rm: 0.048, I0: 1.0, Imax: 50 };

function rotor(Din, Pin, style, motor, J) {
  const D = Din * IN, pitch = Pin * IN;
  return {
    name: `${Din}x${Pin} ${style}`, D, R: D / 2, pitch, blades: 2, spin: 1, hub: [0, 0, 0], axis: [0, 0, -1],
    tiltServo: -1, blade: defaultBladeGeometry(D, pitch, 2, style), motor, J,
  };
}
const ZERO = [0, 0, 0];
const Qaero = (r, Om) => rotorAero(r, Om, ZERO, r.axis, RHO).Q;

/** Steady state of motor + prop at fixed applied voltage (bisection on Qm − Qaero, monotone in Ω). */
function steady(r, V) {
  let lo = 0, hi = r.motor.Kv * V * RPM;
  for (let i = 0; i < 80; i++) {
    const Om = 0.5 * (lo + hi);
    const I = motorCurrent(r.motor, V, Om);
    if (motorTorque(r.motor, I, Om) > Qaero(r, Om)) lo = Om; else hi = Om;
  }
  const Om = 0.5 * (lo + hi), I = motorCurrent(r.motor, V, Om), a = rotorAero(r, Om, ZERO, r.axis, RHO);
  return { Om, rpm: Om / RPM, I, T: a.T, kgf: a.T / G0, Pel: V * I, etaM: (a.Q * Om) / (V * I) };
}

/**
 * RK4 integration of rotor speed exactly as src/physics/model.js does it: the ESC governor, motor current
 * and the aerodynamic load are all evaluated inside the derivative (every RK4 stage).
 */
function simulate(r, Om0, cmd, { Vbus = 24, dt = 0.0005, tEnd = 1, aero = true, onStep } = {}) {
  const f = (Om, t) => {
    const Q = aero ? Qaero(r, Om) : 0;
    const esc = escGovernor(r, cmd(t), Om, Vbus, Q);
    const I = motorCurrent(r.motor, esc.Vapplied, Om);
    const Qm = motorTorque(r.motor, I, Om);
    return { d: omegaDot(r, Qm, Q), esc, I };
  };
  let Om = Om0;
  const trace = [];
  for (let t = 0; t < tEnd - 1e-12; t += dt) {
    const k1 = f(Om, t);
    const k2 = f(Om + 0.5 * dt * k1.d, t + 0.5 * dt);
    const k3 = f(Om + 0.5 * dt * k2.d, t + 0.5 * dt);
    const k4 = f(Om + dt * k3.d, t + dt);
    trace.push({ t, Om, duty: k1.esc.duty, I: k1.I, braking: k1.esc.braking, Vapplied: k1.esc.Vapplied });
    if (onStep) onStep(t, Om, k1);
    Om += (dt / 6) * (k1.d + 2 * k2.d + 2 * k3.d + k4.d);
  }
  trace.push({ t: tEnd, Om });
  return trace;
}
const crossTime = (trace, pred) => { for (const p of trace) if (pred(p.Om)) return p.t; return Infinity; };

// ---------------------------------------------------------------------------------------------------------
test('Kt = 60/(2π·Kv), SI torque and back-EMF constants are equal', () => {
  assert.ok(Math.abs(kvToKt(240) - 0.0397887) < 1e-6);
  for (const Kv of [100, 170, 300, 550]) assert.ok(Math.abs(kvToKt(Kv) * Kv * RPM - 1) < 1e-12);
});

test('no-load speed ≈ Kv·V, stall current V/Rm, ESC current-limit clamp', () => {
  for (const m of [MN501_240, MN601_170, MN501_360]) {
    for (const V of [12, 24, 48]) {
      // no-load: Qm = 0 ⇔ I = I0 ⇒ Ω = (V − I0·Rm)/Kt; within 1 % of Kv·V for these motors
      const Om0 = (V - m.I0 * m.Rm) * m.Kv * RPM;
      const I = motorCurrent(m, V, Om0);
      assert.ok(Math.abs(I - m.I0) < 1e-9 && Math.abs(motorTorque(m, I, Om0)) < 1e-12);
      assert.ok(Math.abs(Om0 / (m.Kv * V * RPM) - 1) < 0.01);
      // stall: I = V/Rm (unclamped motor)
      const free = { ...m, Imax: undefined };
      assert.ok(Math.abs(motorCurrent(free, V, 0) - V / m.Rm) < 1e-9);
      // ESC limit: [−Ibrake, Imax], Ibrake defaults to Imax (the phase-current limit is symmetric);
      // a phase short at speed (V = 0) drives −Ω·Kt/Rm, far beyond the limit here
      assert.equal(motorCurrent(m, V, 0), m.Imax);
      assert.ok((Om0 * kvToKt(m.Kv)) / m.Rm > m.Imax);
      assert.equal(motorCurrent(m, 0, Om0), -m.Imax);
      assert.equal(motorCurrent({ ...m, ImaxBrake: 12 }, 0, Om0), -12);
      assert.equal(motorCurrent(m, 0, Om0, 7), -7);
      // at low speed the short-circuit current is winding-resistance limited (no clamp)
      const OmLow = (0.2 * m.Imax * m.Rm) / kvToKt(m.Kv);
      assert.ok(Math.abs(motorCurrent(m, 0, OmLow) + 0.2 * m.Imax) < 1e-9);
    }
  }
  // brake-limit precedence: rotor.escBrakeImax > motor.ImaxBrake > motor.Imax; unlimited motor → ∞
  {
    const m = { ...MN501_300, ImaxBrake: 30 };
    assert.equal(brakeCurrentLimit(MN501_300), 40);
    assert.equal(brakeCurrentLimit(m), 30);
    assert.equal(brakeCurrentLimit(m, { escBrakeImax: 20 }), 20);
    assert.equal(brakeCurrentLimit({ Kv: 300, Rm: 0.05 }), Infinity);
    // ESC brake modes at a commanded stop, 18×8 rotor windmilling at 300 rpm (aerodynamic torque drives it,
    // Q < 0): the governor asks for more braking than the back-EMF can push through the windings
    const r = { ...rotor(18, 8, 'carbon', MN501_300, 8.3e-4) };
    const Kt = kvToKt(300), Om = 300 * RPM, Q = -0.5;
    // default two-quadrant (synchronous-rectifier) braking: terminal voltage floors at 0 ⇒ phase short,
    // I = −Ω·Kt/Rm (resistance-limited, below the ESC limit), torque Kt²Ω/Rm; nothing drawn from the bus
    assert.ok((Om * Kt) / r.motor.Rm < 40);
    const e2 = escGovernor(r, 0, Om, 24, Q);
    assert.ok(e2.braking && e2.Vapplied === 0 && e2.Ibrake === 40);
    const I2 = motorCurrent(r.motor, e2.Vapplied, Om, e2.Ibrake);
    assert.ok(Math.abs(I2 + (Om * Kt) / r.motor.Rm) < 1e-9);
    assert.ok(motorElectricalPower(I2, e2.Vapplied) === 0);
    // 'short' ESC: same phase short, at any speed
    const es = escGovernor({ ...r, escBrake: 'short' }, 0, 5000 * RPM, 24, Q);
    assert.ok(es.braking && es.Vapplied === 0 && es.duty === 0);
    // four-quadrant 'hold' ESC: may reverse the terminal voltage to reach the brake-current limit at low
    // speed (plugging) — that costs battery power
    const e4 = escGovernor({ ...r, escBrake: 'hold' }, 0, Om, 24, Q);
    const I4 = motorCurrent(r.motor, e4.Vapplied, Om, e4.Ibrake);
    assert.ok(e4.Vapplied < 0 && I4 < I2 && I4 >= -40 - 1e-9);
    assert.ok(motorElectricalPower(I4, e4.Vapplied) > 0);
    // free-wheel ESC: terminals float at the back-EMF (I = 0) until it exceeds the bus voltage
    const ef = escGovernor({ ...r, escBrake: false }, 0, Om, 24, Q);
    assert.ok(!ef.braking && Math.abs(motorCurrent(r.motor, ef.Vapplied, Om)) < 1e-12);
    // per-rotor ESC brake limit reaches the governor
    const eb = escGovernor({ ...r, escBrakeImax: 15 }, 0, 6000 * RPM, 24, Q);
    assert.equal(eb.Ibrake, 15);
    assert.equal(motorCurrent(r.motor, eb.Vapplied, 6000 * RPM, eb.Ibrake), -15);
  }
  // spin-up from rest with no load to steady state: integrates to the no-load speed
  const r = { motor: { ...MN501_240, Imax: 1e9 }, J: 1e-4 };
  let Om = 0;
  for (let k = 0; k < 20000; k++) Om += 1e-4 * omegaDot(r, motorTorque(r.motor, motorCurrent(r.motor, 24, Om), Om), 0);
  assert.ok(Math.abs(Om - (24 - 0.6 * 0.085) * 240 * RPM) < 0.01);
  // friction term vanishes at rest and is regularised (no chatter): continuous through Ω = 0
  assert.equal(motorTorque(MN501_240, 0, 0), 0);
  assert.ok(Math.abs(motorTorque(MN501_240, 0, 0.01) + kvToKt(240) * 0.6 * 0.005) < 1e-12);
});

test('efficiency < 1 everywhere; analytic optimum η* = (1 − √(I0·Rm/V))²; power balance', () => {
  for (const m of [MN501_240, MN501_300, U7_280, U8_190]) {
    const free = { ...m, Imax: undefined };
    const Kt = kvToKt(m.Kv);
    for (const V of [12, 24, 44]) {
      let etaMax = 0;
      for (let k = 1; k < 4000; k++) {
        const Om = (k / 4000) * m.Kv * V * RPM;
        const op = motorOperatingPoint(free, V, Om);
        assert.ok(op.eta < 1 && op.eta >= 0);
        etaMax = Math.max(etaMax, op.eta);
        // V·I = Qm·Ω + I²Rm + Kt·I0·Ω (shaft + copper + no-load losses), exact for Ω > 2 rad/s
        if (Om > 2) assert.ok(Math.abs(op.Pelec - (op.Pshaft + op.I * op.I * m.Rm + Kt * m.I0 * Om)) < 1e-9 * Math.max(1, op.Pelec));
      }
      // η(I) = (1 − I0/I)(1 − I·Rm/V) ⇒ max at I* = √(I0·V/Rm)
      const etaStar = (1 - Math.sqrt((m.I0 * m.Rm) / V)) ** 2;
      assert.ok(Math.abs(etaMax - etaStar) < 2e-4, `${m.Kv} ${V} V: ${etaMax} vs ${etaStar}`);
      assert.ok(etaStar > 0.8 && etaStar < 0.97);
    }
  }
});

test('motor + prop static points vs manufacturer data (±15 %), research 01 §4.3', () => {
  const rows = [];
  // MN501-S KV240 + T-Motor 20×6 carbon, 6S (24 V), 100 % duty: [S] max thrust ≈ 4.1 kgf, ~25 A peak
  const a = steady(rotor(20, 6, 'carbon', MN501_240, 7e-4), 24);
  rows.push(`MN501-S 240 + CF20x6 @24 V: ${a.rpm.toFixed(0)} rpm, ${a.kgf.toFixed(2)} kgf (ref 4.1), ${a.I.toFixed(1)} A (ref ~25), ${a.Pel.toFixed(0)} W, η_m ${a.etaM.toFixed(3)}`);
  assert.ok(Math.abs(a.kgf / 4.1 - 1) <= 0.15);
  assert.ok(Math.abs(a.I / 25 - 1) <= 0.15);
  assert.ok(Math.abs(a.rpm / 5210 - 1) <= 0.05, 'research [B] motor-model check 5210 rpm');
  // MN601-S KV170 + 22×6.6 carbon, 12S at 75 % duty (36 V): [S] 6.6 kgf max at ≤ 30 A / 1500 W
  const b = steady(rotor(22, 6.6, 'carbon', MN601_170, 1.3e-3), 36);
  rows.push(`MN601-S 170 + CF22x6.6 @36 V: ${b.rpm.toFixed(0)} rpm, ${b.kgf.toFixed(2)} kgf (ref 6.6), ${b.I.toFixed(1)} A (ref 30), ${b.Pel.toFixed(0)} W (≤ 1500)`);
  assert.ok(Math.abs(b.kgf / 6.6 - 1) <= 0.15);
  assert.ok(Math.abs(b.I / 30 - 1) <= 0.15 && b.Pel <= 1500);
  // U7 V2 KV280 + CF18×6.1, 6S at 70 % duty (16.8 V): [S] "2 kg/arm best efficiency"; research [B] 239 W
  const c = steady(rotor(18, 6.1, 'carbon', U7_280, 5.7e-4), 16.8);
  rows.push(`U7 280 + CF18x6.1 @16.8 V: ${c.rpm.toFixed(0)} rpm, ${c.kgf.toFixed(2)} kgf (ref 2.0), ${c.Pel.toFixed(0)} W (ref [B] 239), η_m ${c.etaM.toFixed(3)}`);
  assert.ok(Math.abs(c.kgf / 2.0 - 1) <= 0.15);
  assert.ok(Math.abs(c.Pel / 239 - 1) <= 0.15);
  // research requirement: motor efficiency at hover-class loads 0.85–0.90 (±0.03 model tolerance)
  for (const p of [a, c]) assert.ok(p.etaM > 0.82 && p.etaM < 0.93, `η_m ${p.etaM}`);
  console.log('  ' + rows.join('\n  '));
});

test('ESC governor: small step is first-order with τ ∈ [20, 120] ms (15–18″ props), = governorTau', () => {
  const cases = [
    rotor(18, 8, 'carbon', MN501_300, 8.3e-4), // tilt rotor class (presets '18x8 folding' + MN501-S KV300)
    rotor(18, 6.1, 'carbon', MN501_360, 5.7e-4), // lift rotor class
    rotor(16, 10, 'carbon', MN501_360, 6.0e-4),
    rotor(15, 8, 'apcE', MN501_360, undefined), // J from estimateRotorInertia
  ];
  for (const r of cases) {
    const tauE = motorTimeConstant(r), tau = governorTau(r);
    assert.ok(tau >= 0.02 && tau <= 0.12 && Math.abs(tau - Math.min(Math.max(tauE, 0.02), 0.12)) < 1e-15);
    for (const dt of [0.0005, 0.002]) {
      const Om0 = 4000 * RPM, Om1 = 4200 * RPM; // +5 % step from a hover-like speed, 6S bus
      // settle at Om0 first (governor holds it exactly), then step
      const tr = simulate(r, Om0, (t) => (t < 0.05 ? Om0 : Om1), { dt, tEnd: 0.05 + 6 * tau });
      const t63 = crossTime(tr, (Om) => Om >= Om0 + 0.632 * (Om1 - Om0)) - 0.05;
      const t95 = crossTime(tr, (Om) => Om >= Om0 + 0.95 * (Om1 - Om0)) - 0.05;
      const peak = Math.max(...tr.map((p) => p.Om));
      const final = tr[tr.length - 1].Om;
      assert.ok(Math.abs(tr.find((p) => p.t >= 0.04).Om - Om0) < 1e-9, 'holds the commanded speed exactly');
      // first-order: t63 = τ, t95 = 3τ (to one integration step), no overshoot
      assert.ok(Math.abs(t63 - tau) <= dt + 0.01 * tau, `${r.name} dt=${dt}: t63 ${t63} vs τ ${tau}`);
      assert.ok(Math.abs(t95 - 3 * tau) <= dt + 0.02 * tau);
      assert.ok(peak <= Om1 * (1 + 1e-6) && Math.abs(final - Om1) < 0.01 * (Om1 - Om0));
      assert.ok(t63 >= 0.02 && t63 <= 0.12, `τ ${t63} outside 20–120 ms`);
      assert.ok(tr.every((p) => p.duty === undefined || (p.duty >= 0 && p.duty <= 1)));
    }
    console.log(`  ${r.name}: J ${rotorInertia(r).toExponential(2)} kg m², τ_e ${(tauE * 1000).toFixed(1)} ms, governor τ ${(tau * 1000).toFixed(1)} ms`);
  }
  // explicit escTau overrides
  const r = { ...cases[0], escTau: 0.05 };
  assert.equal(governorTau(r), 0.05);
  const tr = simulate(r, 400, () => 420, { tEnd: 0.4 });
  assert.ok(Math.abs(crossTime(tr, (Om) => Om >= 400 + 0.632 * 20) - 0.05) < 0.001);
  // larger props: 26×12 on U8 II KV190 lands in the 60–100 ms class (research 01 §4.4)
  const big = rotor(26, 12, 'carbon', U8_190, 3.5e-3);
  assert.ok(governorTau(big) > 0.05 && governorTau(big) <= 0.12, `26″ τ ${governorTau(big)}`);
});

test('ESC governor: large steps saturate (duty ≤ 1, |I| ≤ limits) and still converge', () => {
  const r = rotor(18, 8, 'carbon', MN501_300, 8.3e-4);
  const OmMax = steady(r, 24).Om; // full-throttle speed
  // hover → beyond full throttle: saturates (ESC current limit / 100 % duty), converges to the full-throttle speed
  const tr = simulate(r, 3500 * RPM, () => 1.3 * OmMax, { tEnd: 2 });
  assert.ok(tr.every((p) => p.duty === undefined || p.duty <= 1));
  assert.ok(tr.every((p) => p.I === undefined || p.I <= r.motor.Imax + 1e-9));
  assert.ok(Math.abs(tr[tr.length - 1].Om - OmMax) < 0.005 * OmMax);
  assert.ok(tr.some((p) => p.duty === 1 || p.I >= r.motor.Imax - 1e-9), 'saturation reached');
  // large decrease: regenerative current limited to −Ibrake (= Imax by default), converges, no undershoot
  const tr2 = simulate(r, 0.95 * OmMax, () => 0.4 * OmMax, { tEnd: 2 });
  assert.ok(tr2.every((p) => p.I === undefined || p.I >= -brakeCurrentLimit(r.motor, r) - 1e-9));
  assert.ok(tr2.some((p) => p.I !== undefined && p.I < -0.5 * r.motor.Imax), 'regenerative braking used');
  assert.ok(Math.abs(tr2[tr2.length - 1].Om - 0.4 * OmMax) < 0.005 * OmMax);
  assert.ok(Math.min(...tr2.map((p) => p.Om)) > 0.4 * OmMax * (1 - 1e-3));
  // low bus voltage: governor cannot exceed what the bus allows
  const tr3 = simulate(r, 3000 * RPM, () => 6000 * RPM, { Vbus: 15, tEnd: 2 });
  assert.ok(Math.abs(tr3[tr3.length - 1].Om - steady(r, 15).Om) < 0.005 * OmMax);
});

test('commanded stop: active braking decelerates in < 1 s; free-wheel ESC coasts slower', () => {
  const rows = [];
  const lift18 = rotor(18, 6.1, 'carbon', MN501_360, 5.7e-4);
  const tilt18 = rotor(18, 8, 'carbon', MN501_300, 8.3e-4);
  for (const r of [lift18, tilt18]) {
    const Om0 = 5000 * RPM;
    let sawBrake = false, maxP = -Infinity, eRegen = 0;
    const dtS = 0.0005;
    const tr = simulate(r, Om0, () => 0, {
      tEnd: 2, dt: dtS,
      onStep: (t, Om, k) => {
        sawBrake ||= k.esc.braking;
        const P = motorElectricalPower(k.I, k.esc.Vapplied, 0.95);
        maxP = Math.max(maxP, P);
        eRegen -= P * dtS;
        assert.ok(k.I <= 1e-12 && k.I >= -brakeCurrentLimit(r.motor, r) - 1e-9, 'braking current: generator, ESC-limited');
      },
    });
    const tBrake = crossTime(tr, (Om) => Om < 0.05 * Om0);
    // without aerodynamic load: exact energy bookkeeping over the stop,
    //   ½JΩ0² − ½JΩ² = ∫(−V·I) + ∫I²Rm + ∫Kt·I0·sgn(Ω)·Ω   (bus energy + copper + friction)
    const J = rotorInertia(r), Kt = kvToKt(r.motor.Kv);
    let eBus = 0, eCu = 0, eFr = 0;
    const trNoAero = simulate(r, Om0, () => 0, {
      tEnd: 3, aero: false, dt: dtS,
      onStep: (t, Om, k) => {
        eBus -= k.esc.Vapplied * k.I * dtS;
        eCu += k.I * k.I * r.motor.Rm * dtS;
        eFr += Kt * r.motor.I0 * Math.min(1, Math.max(-1, Om / 2)) * Om * dtS;
      },
    });
    const tBrakeNoAero = crossTime(trNoAero, (Om) => Om < 0.05 * Om0);
    const OmEnd = trNoAero[trNoAero.length - 1].Om;
    const dKE = 0.5 * J * (Om0 * Om0 - OmEnd * OmEnd);
    assert.ok(Math.abs(eBus + eCu + eFr - dKE) < 0.01 * dKE, `brake energy balance ${eBus + eCu + eFr} vs ${dKE}`);
    assert.ok(eBus > 0.3 * dKE, 'most of the rotor energy is regenerated into the bus at full brake current');
    // with aero load the propeller drag takes part of it; recovered energy ≤ η·½JΩ0²
    assert.ok(eRegen > 0 && eRegen < 0.95 * 0.5 * J * Om0 * Om0);
    const coast = { ...r, escBrake: false };
    const trCoast = simulate(coast, Om0, () => 0, { tEnd: 5 });
    const tCoast = crossTime(trCoast, (Om) => Om < 0.05 * Om0);
    const tCoastHalf = crossTime(trCoast, (Om) => Om < 0.5 * Om0);
    rows.push(`${r.name} from 5000 rpm to 5 %: braked ${tBrake.toFixed(2)} s (motor only ${tBrakeNoAero.toFixed(2)} s), ` +
      `free-wheel ${tCoast.toFixed(2)} s (half speed ${tCoastHalf.toFixed(2)} s)`);
    assert.ok(sawBrake && maxP <= 1e-12, 'no battery power drawn while braking (regeneration ≤ 0)');
    assert.ok(tBrake < 1.0, `braked stop ${tBrake} s`);
    assert.ok(tCoast > 1.5 * tBrake, 'coasting is markedly slower than braking');
    assert.ok(tCoastHalf > 0.1 && tCoastHalf < 0.6, 'aero-drag coast-down τ_down ≈ 0.3 s class (research 01 §4.4)');
    assert.ok(Math.min(...tr.map((p) => p.Om)) > -1e-6, 'braking does not reverse the rotor');
    assert.ok(trCoast.every((p) => p.Om >= -1e-6));
  }
  // large 26″ rotor (U8 II KV190) also stops within ~1 s with aerodynamic help
  const big = rotor(26, 12, 'carbon', U8_190, 3.5e-3);
  const tb = crossTime(simulate(big, 3500 * RPM, () => 0, { tEnd: 3 }), (Om) => Om < 0.05 * 3500 * RPM);
  rows.push(`${big.name} from 3500 rpm to 5 %: braked ${tb.toFixed(2)} s`);
  assert.ok(tb < 1.3, `26″ braked stop ${tb} s`);
  // a stopped rotor stays stopped (no creep): Ω = 0, cmd 0, still air
  const tr0 = simulate(lift18, 0, () => 0, { tEnd: 0.2 });
  assert.ok(tr0.every((p) => p.Om === 0));
  console.log('  ' + rows.join('\n  '));
});

test('electrical power: battery-side, ESC efficiency both ways, regeneration negative', () => {
  assert.ok(Math.abs(motorElectricalPower(10, 20, 0.95) - 200 / 0.95) < 1e-12);
  assert.equal(motorElectricalPower(10, 20, 0), 200);
  assert.ok(Math.abs(motorElectricalPower(10, 20) - 200 / 0.95) < 1e-12, 'default η_ESC = 0.95');
  // generator current into the bus: the battery receives η·|V·I| (ESC losses on the way back)
  assert.ok(Math.abs(motorElectricalPower(-5, 20, 0.95) + 95) < 1e-12);
  assert.ok(motorElectricalPower(5, 0, 0.95) === 0, 'phase short: no bus power');
  // round trip through the ESC never creates energy
  assert.ok(-motorElectricalPower(-5, 20, 0.95) < motorElectricalPower(5, 20, 0.95));
  // omegaDot: J falls back to the diameter-based estimate when not given
  const r = { motor: MN501_300, J: 1e-3 };
  assert.equal(omegaDot(r, 0.5, 0.2), 300);
  const rEst = { motor: MN501_300, D: 18 * IN, blades: 2 };
  assert.ok(rotorInertia(rEst) > 4e-4 && rotorInertia(rEst) < 9e-4);
  // governor guards: Vbus ≤ 0 / NaN ⇒ dead bus, phase short (V = 0); NaN command ⇒ treated as a stop
  // (regulated braking: generator current, never drive) — never NaN
  for (const [cmd, V] of [[400, 0], [400, NaN]]) {
    const e = escGovernor({ ...r, R: 0.2 }, cmd, 300, V, 0.2);
    assert.equal(e.duty, 0);
    assert.equal(e.Vapplied, 0);
    assert.ok(e.braking);
  }
  const eN = escGovernor({ ...r, R: 0.2 }, NaN, 300, 24, 0.2);
  assert.ok(eN.braking && Number.isFinite(eN.duty) && Number.isFinite(eN.Vapplied));
  assert.ok(motorCurrent(MN501_300, eN.Vapplied, 300, eN.Ibrake) <= 0);
});
