// Tests for src/physics/propulsion.js (steady-state motor + prop helpers) and end-to-end energy bookkeeping of
// the rotor → motor → ESC chain exactly as src/physics/model.js integrates it (research 01 §7 test 8).
import test from 'node:test';
import assert from 'node:assert/strict';
import { fullThrottleOmega, operatingPoint } from '../src/physics/propulsion.js';
import { kvToKt, motorCurrent, motorTorque, escGovernor, motorElectricalPower, omegaDot } from '../src/physics/motor.js';
import { rotorAero, defaultBladeGeometry } from '../src/physics/rotor.js';

const IN = 0.0254, RPM = (2 * Math.PI) / 60, RHO = 1.225;
// tilt-2p2 propulsion (presets.js): 16×10 folding on MN501-S KV360 (front tilt), 20×6.5 on MN501-S KV300 (rear lift)
const MN501_360 = { Kv: 360, Rm: 0.031, I0: 1.2, Imax: 45 };
const MN501_300 = { Kv: 300, Rm: 0.045, I0: 1.0, Imax: 40 };
function rotor(Din, Pin, motor, J, axis = [0, 0, -1], extra = {}) {
  const D = Din * IN, pitch = Pin * IN;
  return {
    name: `${Din}x${Pin}`, D, R: D / 2, pitch, blades: 2, spin: 1, hub: [0, 0, 0], axis, tiltServo: -1,
    blade: defaultBladeGeometry(D, pitch, 2, 'carbon'), motor, J, escEff: 0.95, ...extra,
  };
}
const FRONT = rotor(16, 10, MN501_360, 6.0e-4);
const REAR = rotor(20, 6.5, MN501_300, 9.1e-4);

/** Independent full-duty equilibrium: bisection on motor torque − aero torque using motor.js primitives. */
function fullDutyEquilibrium(r, V, v = [0, 0, 0], axis = r.axis) {
  let lo = 0, hi = r.motor.Kv * V * RPM;
  for (let i = 0; i < 80; i++) {
    const Om = 0.5 * (lo + hi);
    const Qm = motorTorque(r.motor, motorCurrent(r.motor, V, Om), Om);
    if (Qm > rotorAero(r, Om, v, axis, RHO).Q) lo = Om; else hi = Om;
  }
  return 0.5 * (lo + hi);
}

test('fullThrottleOmega = motor/prop equilibrium at 100 % duty incl. the ESC current limit (static and in flight)', () => {
  for (const r of [FRONT, REAR]) {
    for (const V of [18, 22.2, 25.2]) {
      const a = fullThrottleOmega(r, V, RHO), b = fullDutyEquilibrium(r, V);
      assert.ok(Math.abs(a / b - 1) < 1e-6, `${r.name} @${V} V: ${a} vs ${b}`);
    }
  }
  // the 16×10 on 6S is current-limited at full throttle (back-EMF margin would allow ≈ 100 A)
  const Om = fullThrottleOmega(FRONT, 22.2, RHO);
  const Iraw = (22.2 - Om * kvToKt(360)) / 0.031;
  assert.ok(Iraw > MN501_360.Imax, `unclamped current ${Iraw.toFixed(0)} A > Imax`);
  // forward flight (pusher pose, 17 m/s): the prop unloads, so the full-throttle speed rises
  const P = { ...FRONT, axis: [1, 0, 0] };
  const Om17 = fullThrottleOmega(P, 22.2, RHO, [17, 0, 0], [1, 0, 0]);
  assert.ok(Om17 > fullThrottleOmega(P, 22.2, RHO, [0, 0, 0], [1, 0, 0]));
  assert.ok(Math.abs(Om17 / fullDutyEquilibrium(P, 22.2, [17, 0, 0], [1, 0, 0]) - 1) < 1e-6);
});

test('operatingPoint: torque and power balance; windmilling rotor draws no battery power', () => {
  for (const r of [FRONT, REAR]) {
    const Kt = kvToKt(r.motor.Kv);
    for (const rpm of [2500, 4000, 5500]) {
      const Om = rpm * RPM;
      const op = operatingPoint(r, Om, RHO);
      assert.ok(Math.abs(Kt * (op.I - r.motor.I0) - op.Q) < 1e-12, 'Kt·(I − I0) = Q_aero');
      const VI = op.V * op.I;
      assert.ok(Math.abs(VI - (op.Q * Om + op.I * op.I * r.motor.Rm + Kt * r.motor.I0 * Om)) < 1e-9 * VI, 'V·I = P_shaft + I²R + Kt·I0·Ω');
      assert.ok(Math.abs(op.Pel - VI / 0.95) < 1e-9 * VI && op.eta > 0.75 && op.eta < 0.95, `η ${op.eta}`);
    }
  }
  // pusher at 17 m/s and low rpm: beyond the zero-torque advance ratio the prop is a turbine (Q < 0)
  const P = { ...REAR, axis: [1, 0, 0] };
  const op = operatingPoint(P, 1500 * RPM, RHO, [17, 0, 0], [1, 0, 0]);
  assert.ok(op.Q < -kvToKt(300) * 1.0, `windmill torque ${op.Q}`);
  assert.ok(op.I < 0, 'generator current needed to hold the speed');
  assert.equal(op.Pel, 0, 'no regeneration and no bogus power draw (was: I clamped to I0 ⇒ Pel > 0, torque unbalanced)');
  // η_ESC is clamped to ≤ 1 (an η > 1 input must not create energy)
  const hi = operatingPoint({ ...REAR, escEff: 1.2 }, 4000 * RPM, RHO);
  assert.ok(Math.abs(hi.Pel - hi.V * hi.I) < 1e-9 * hi.Pel);
  assert.ok(Math.abs(motorElectricalPower(10, 20, 1.2) - 200) < 1e-12);
});

test('energy conservation through governor → motor → rotor (model.js pipeline): balance to < 0.5 %', () => {
  // Motor side (signed):  ∫V·I dt = ∫Q_aero·Ω dt + ΔE_kin + ∫(I²Rm + Kt·I0·sgnΩ·Ω) dt
  // Battery side:         ∫P_bus·η_ESC dt = ∫max(V·I, 0) dt  (braking energy is dissipated, never regenerated)
  for (const r of [FRONT, REAR]) {
    const Kt = kvToKt(r.motor.Kv), Vbus = 22.2;
    const cmd = (t) => (t < 0.6 ? 4500 * RPM : t < 1.2 ? 3800 * RPM : 5200 * RPM); // spin-up, step down, step up
    const f = (Om, t) => {
      const Q = rotorAero(r, Om, [0, 0, 0], r.axis, RHO).Q;
      const esc = escGovernor(r, cmd(t), Om, Vbus, Q);
      const I = motorCurrent(r.motor, esc.Vapplied, Om);
      const Qm = motorTorque(r.motor, I, Om);
      return { d: omegaDot(r, Qm, Q), Pbus: motorElectricalPower(I, esc.Vapplied, r.escEff), VI: esc.Vapplied * I,
        VIpos: Math.max(0, esc.Vapplied * I), Paero: Q * Om, Ploss: I * I * r.motor.Rm + Kt * r.motor.I0 * Math.min(1, Om / 2) * Om };
    };
    const dt = 2e-4, E = { Pbus: 0, VI: 0, VIpos: 0, Paero: 0, Ploss: 0 };
    let Om = 0;
    for (let t = 0; t < 1.8 - 1e-12; t += dt) {
      const k1 = f(Om, t), k2 = f(Om + 0.5 * dt * k1.d, t + 0.5 * dt), k3 = f(Om + 0.5 * dt * k2.d, t + 0.5 * dt), k4 = f(Om + dt * k3.d, t + dt);
      for (const key of Object.keys(E)) E[key] += (dt * (k1[key] + 2 * k2[key] + 2 * k3[key] + k4[key])) / 6;
      Om += (dt * (k1.d + 2 * k2.d + 2 * k3.d + k4.d)) / 6;
    }
    const Ekin = 0.5 * r.J * Om * Om;
    const rhs = E.Paero + Ekin + E.Ploss;
    assert.ok(Math.abs(E.VI / rhs - 1) < 0.005, `${r.name}: ∫V·I ${E.VI.toFixed(2)} J vs shaft+kinetic+losses ${rhs.toFixed(2)} J`);
    assert.ok(Math.abs(E.Pbus * r.escEff / E.VIpos - 1) < 1e-9, 'bus energy = motoring energy / η_ESC');
    assert.ok(E.VIpos > E.VI, 'the step down exercised the (non-regenerative) braking path');
    assert.ok(Math.abs(Om / (5200 * RPM) - 1) < 0.01, 'tracked the final command');
  }
});

test('steady governor operating point equals the operatingPoint helper (controller and plant agree)', () => {
  for (const r of [FRONT, REAR]) {
    const OmCmd = 4300 * RPM, Vbus = 22.2;
    let Om = OmCmd * 0.9;
    for (let k = 0; k < 4000; k++) {
      const Q = rotorAero(r, Om, [0, 0, 0], r.axis, RHO).Q;
      const esc = escGovernor(r, OmCmd, Om, Vbus, Q);
      Om += 2.5e-4 * omegaDot(r, motorTorque(r.motor, motorCurrent(r.motor, esc.Vapplied, Om), Om), Q);
    }
    const Q = rotorAero(r, Om, [0, 0, 0], r.axis, RHO).Q;
    const esc = escGovernor(r, OmCmd, Om, Vbus, Q);
    const I = motorCurrent(r.motor, esc.Vapplied, Om);
    const P = motorElectricalPower(I, esc.Vapplied, r.escEff);
    const op = operatingPoint(r, Om, RHO);
    assert.ok(Math.abs(Om / OmCmd - 1) < 1e-6);
    assert.ok(Math.abs(P / op.Pel - 1) < 1e-6 && Math.abs(I / op.I - 1) < 1e-6, `${r.name}: ${P} W vs ${op.Pel} W`);
  }
});
