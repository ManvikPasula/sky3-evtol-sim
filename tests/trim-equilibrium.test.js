// Physics audit F03: trim establishes rotor torque balance and electrical consistency with the SAME simultaneous
// pack/bus/ESC solve the simulator integrates (propulsion.solveBus via physics.evaluate), reports normalised residuals,
// the violated constraints and a convergence status that separates "no solution found" from "infeasible".
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { makeTrimContext, trimHover, fwTrim, trimAt, evaluateTrim } from '../src/analysis/trim.js';

const MAIN = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
const models = Object.fromEntries(MAIN.map((id) => [id, buildVehicle(getPreset(id))]));

/** Integrate the plant from the trim state for 1 s with frozen inputs (commands = the trim's own rotor speeds / servos). */
function frozenDrift(ctx, tr, seconds = 1, dt = 0.002) {
  const { physics, env } = ctx;
  const { state } = evaluateTrim(ctx, tr);
  const cmd = { rotorOmegaCmd: Float64Array.from(state.rotorW), servoCmd: Float64Array.from(state.servo) };
  const w0 = Float64Array.from(state.rotorW);
  let s = state;
  for (let k = 0; k < Math.round(seconds / dt); k++) s = physics.step(s, cmd, env, dt);
  return { w0, w1: s.rotorW, state0: state, state1: s };
}

for (const id of MAIN) {
  test(`${id}: hover and cruise trims hold rotor speed within 0.1 % over 1 s of frozen inputs (running rotors)`, () => {
    const m = models[id];
    for (const soc of [0.6, 0.15]) {
      const ctx = makeTrimContext(m, { tempC: 15, soc });
      for (const [name, tr] of [['hover', trimHover(ctx)], ['cruise', fwTrim(ctx, m.control.cruiseSpeed)]]) {
        assert.ok(tr.feasible && tr.status === 'feasible', `${id} ${name} soc ${soc}: ${tr.status} ${tr.statusReason}`);
        // reported equilibrium: running rotors |Ω̇|/Ω ≤ 1e-3 1/s, bus solved without protection, power balance closed
        assert.ok(tr.torqueBalanced && tr.residuals.rotor <= 1e-3, `${id} ${name}: rotor residual ${tr.residuals.rotor}`);
        assert.ok(tr.electricalOk && tr.elec.status === 'ok' && tr.residuals.power <= 1e-6);
        assert.ok(tr.residuals.force <= 3e-3 && tr.residuals.moment <= 3e-3);
        assert.deepEqual(tr.violations, []);
        assert.ok(tr.elec.Vbus >= tr.elec.Vcut && tr.elec.Ibatt <= tr.elec.IdisCont);
        const { w0, w1 } = frozenDrift(ctx, tr);
        let maxRel = 0;
        for (let i = 0; i < w0.length; i++) {
          if (w0[i] > 1) maxRel = Math.max(maxRel, Math.abs(w1[i] - w0[i]) / w0[i]);
          else assert.ok(w1[i] < 0.01 * ctx.OmMax[i], `${id} ${name}: stopped rotor ${i} spun up to ${w1[i]} rad/s`);
        }
        assert.ok(maxRel < 1e-3, `${id} ${name} soc ${soc}: rotor-speed drift ${(100 * maxRel).toFixed(4)} % in 1 s`);
      }
    }
  });
}

test('trim bus voltage IS the plant bus solve at the trim point (no separate sag estimate, no lagged state)', () => {
  for (const id of MAIN) {
    const m = models[id];
    const ctx = makeTrimContext(m, { tempC: 15, soc: 0.3 });
    const tr = trimHover(ctx);
    const { ev } = evaluateTrim(ctx, tr);
    assert.ok(Math.abs(tr.VbusLoaded - ev.Vbatt) < 1e-6, `${id}: trim ${tr.VbusLoaded} V vs plant ${ev.Vbatt} V`);
    // duty is measured against the solved (loaded) bus voltage: V_applied = duty · V_bus for every running rotor
    for (const r of ev.rotors) if (r.Omega > 1) assert.ok(Math.abs(r.V - r.duty * ev.Vbatt) < 1e-9);
    // electrical record of the trim point: requested = delivered, P_term = V·I, chemical = terminal + ohmic
    const e = tr.elec;
    assert.ok(Math.abs(e.Pterm - e.Vbus * e.Ibatt) < 1e-9 * Math.max(1, e.Pterm) && Math.abs(e.Pchem - e.Pterm - e.Pohm) < 1e-9 * e.Pchem && e.Pshed === 0);
  }
});

test('low-SoC / cold hover the pack cannot serve is INFEASIBLE with the electrical constraint named (was reported feasible)', () => {
  // f834703: tilt-2p2 and tailsitter-quad hover at −10 °C / 8 % SoC were 'feasible' at a trim bus voltage of 14.6 / 16.5 V
  // while the plant's own evaluation of the same state sat at the pack's maximum-power point (9.94 V, powerLimited) —
  // trim and plant disagreed by 4.7 V and the reported 887 W was the battery-side cap, not the hover power.
  for (const id of MAIN) {
    const ctx = makeTrimContext(models[id], { tempC: -10, soc: 0.08 });
    const h = trimHover(ctx);
    assert.equal(h.feasible, false);
    assert.equal(h.status, 'infeasible', `${id}: ${h.status} ${h.statusReason}`);
    const names = h.violations.map((v) => v.name);
    assert.ok(names.includes('bus-limited') && names.includes('loaded-cutoff'), `${id}: ${names}`);
    assert.ok(h.elec.status === 'limited' && h.elec.Pshed > 0 && h.elec.Vbus >= 15 - 1e-9, 'shed at the absolute cell-voltage floor (2.5 V/cell)');
  }
  // hot, nearly empty pack: hover is deliverable but below the operating cutoff → infeasible (loaded-cutoff), not shed
  const hot = trimHover(makeTrimContext(models['tilt-2p2'], { tempC: 40, soc: 0.05 }));
  assert.equal(hot.status, 'infeasible');
  assert.deepEqual(hot.violations.map((v) => v.name), ['loaded-cutoff']);
  assert.equal(hot.elec.status, 'ok');
});

test('"no solution found" is distinguished from "infeasible"', () => {
  const m = models['tilt-2p2'];
  const ctx = makeTrimContext(m, { tempC: 15, soc: 0.6 });
  // the solver stopped early (iteration budget) at a point with no bound active: a solver failure, not infeasibility
  const r = trimAt(ctx, { V: 17, mode: 'fw', chi: 1, iterations: 1 });
  assert.equal(r.converged, false);
  assert.equal(r.status, 'not-converged');
  assert.match(r.statusReason, /no solution found/);
  assert.ok(r.residuals.force > 3e-3, 'residual reported');
  // given the iterations it converges and is feasible
  const ok = trimAt(ctx, { V: 17, mode: 'fw', chi: 1 });
  assert.equal(ok.status, 'feasible');
  assert.ok(ok.solver && ok.solver.bus.includes('solveBus'));
});

test('stopped rotors are unilateral constraints: a cruise trim with parked lift rotors is balanced', () => {
  // tilt-2p2 / quadplane cruise: lift rotors stopped (Ω = 0); the plant clamps their decelerating Ω̇ at 0 (the stop / ESC
  // hold reacts it) and only a windmilling spin-up tendency would count against the trim
  for (const id of ['tilt-2p2', 'quadplane']) {
    const ctx = makeTrimContext(models[id], { tempC: 15, soc: 0.6 });
    const c = fwTrim(ctx, models[id].control.cruiseSpeed);
    const stopped = c.rpm.map((x, i) => [x, i]).filter(([x]) => x < 1).map(([, i]) => i);
    assert.ok(stopped.length >= 2, `${id}: parked rotors ${stopped}`);
    for (const i of stopped) assert.ok(c.rotorOmegaDot[i] >= 0 && c.rotorResidual[i] <= 1e-2, `${id} rotor ${i}: ${c.rotorOmegaDot[i]}`);
  }
});
