// Trim robustness near stall (audit G14 / F03) and the rotor-table kink at hover (audit G15).
//   G14: fresh-Jacobian restarts + projected steepest descent before "no descent", lowest-power feasible branch rule with the
//        distinct branches reported (fwTrim near stall, bestTrimAt, powerCurve with continuation of every family). Evidence:
//        quadplane P(V) under ±0.2 K ambient perturbations — before: 11 m/s jumped 405 → 235 W (and one infeasible point)
//        between neighbouring temperatures; after: every grid speed within ≈ 1 %. tilt-2p2 / tailsitter-quad over 0–16 m/s
//        within 5 % (isolated corridor speeds keep near-equal genuine equilibria, see the test).
//   G15: CT / CQ / induced inflow even in μ (interpolated in μ² in the first cell), CH / CM odd (linear in the velocity
//        vector); downwash angle faded out smoothly below 2 m/s (undefined at zero airspeed). Evidence: hover time-domain
//        checks of the authority screen (before: tilt-2p2 Δu 37 % / Δv 100 % / Δw 40 %, quadplane Δu 35 %; after ≤ 10 %;
//        the tailsitter's axial body-x case is amplitude-limited: 3.5 % at 0.05 m/s).
// ≈ 30 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { makeTrimContext, fwTrim, trimAt, trimBranches, trimHover } from '../src/analysis/trim.js';
import { powerCurve } from '../src/analysis/performance.js';
import { rotorAero } from '../src/physics/rotor.js';
import { authorityContext, makePoint, linearize, openLoopModes, timeDomainCheck, TD_CASES } from '../src/analysis/authority.js';

const models = {};
const model = (id) => models[id] || (models[id] = buildVehicle(getPreset(id)));

test('G15: rotor loads near hover — thrust and torque even (∝ V²), H-force odd (∝ V) in the edgewise speed', () => {
  for (const id of ['tilt-2p2', 'quadplane']) {
    const r = model(id).rotors[0];
    const Om = 500, axis = [0, 0, -1];
    const at = (v) => rotorAero(r, Om, [v, 0, 0], axis, 1.225);
    const a0 = at(0), a1 = at(0.1), a2 = at(0.2);
    const dT1 = a1.T - a0.T, dT2 = a2.T - a0.T, dQ1 = a1.Q - a0.Q, dQ2 = a2.Q - a0.Q;
    assert.ok(a1.mu < 0.015 && a2.mu < 0.015, 'inside the first μ cell');
    // even: doubling V quadruples the change (linear-in-μ interpolation doubled it: the kink at hover)
    assert.ok(Math.abs(dT2 / dT1 - 4) < 0.05, `${id}: ΔT(0.2)/ΔT(0.1) = ${dT2 / dT1}`);
    assert.ok(Math.abs(dQ2 / dQ1 - 4) < 0.05, `${id}: ΔQ ratio ${dQ2 / dQ1}`);
    // slope at hover → 0: |ΔT| at 0.1 m/s is tiny relative to the thrust
    assert.ok(Math.abs(dT1) < 1e-4 * a0.T, `${id}: ΔT(0.1 m/s) = ${dT1} N`);
    // odd vector quantity: the H-force is linear in V (vanishes at 0, doubles with V, opposes the in-plane velocity)
    assert.equal(at(0).Hvec[0], 0);
    assert.ok(Math.abs(a2.H / a1.H - 2) < 0.02, `${id}: H ratio ${a2.H / a1.H}`);
    assert.ok(a1.Hvec[0] < 0 && at(-0.1).Hvec[0] > 0, 'H opposes the in-plane velocity on both sides');
    assert.ok(Math.abs(at(-0.1).T - a1.T) < 1e-12, 'thrust symmetric in ±V');
  }
});

for (const id of ['tilt-2p2', 'quadplane', 'tailsitter-quad']) {
  test(`G15: ${id} hover — edgewise, heave and yaw time-domain checks agree with the plant; hover modes identified`, () => {
    const actx = authorityContext(model(id), { tempC: 15, soc: 0.6 });
    const h = trimHover(actx.ctx, { tiltRange: actx.tiltBand });
    assert.ok(h.converged);
    const P = makePoint(actx, h, { label: 'hover', kind: 'hover', mode: 'all', V: 0, chi: 0, accel: 0 });
    const lin = linearize(P);
    // the screen's hover set (Δw, Δr, Δu, Δv). The tailsitter hovers nose-up: its body x is the rotor axis, so Δu is its axial
    // (climb) case, linear only for small amplitudes (physical nonlinearity: 3.5 % at 0.05 m/s, 25 % at 0.2 m/s) — checked at 0.05
    for (const [dx, T] of TD_CASES.hover) {
      const axialTs = id === 'tailsitter-quad' && dx.u != null;
      const r = timeDomainCheck(P, lin, axialTs ? { u: 0.05 } : dx, { T });
      assert.ok(r.relErrMax < 0.12, `${JSON.stringify(axialTs ? { u: 0.05 } : dx)}: linear vs nonlinear ${r.relErrMax}`);
    }
    const md = openLoopModes(P, lin, { regime: 'hover' });
    const all = [...md.longitudinal, ...md.lateral];
    assert.ok(all.length >= 4 && all.every((x) => Number.isFinite(x.re)), JSON.stringify(all));
    // a stable real longitudinal root (heave subsidence; on the tilt-2p2 it is labelled pitch–surge: the wing/tail couple it)
    assert.ok(md.longitudinal.some((x) => x.stable && !x.oscillatory), JSON.stringify(md.longitudinal));
    // the hover pitch–surge and roll–sway oscillations / divergences (classic unstable hover modes of an unaugmented multirotor)
    assert.ok(md.longitudinal.some((x) => x.oscillatory && x.re > 0) && [...md.lateral].some((x) => x.re > 0));
  });
}

test('G14: quadplane P(V) under ±0.2 K ambient perturbations — no branch jumps, every point feasible, branches reported', () => {
  const m = model('quadplane');
  const curves = [-0.2, -0.1, 0, 0.1, 0.2].map((dT) => {
    const env = { tempC: 15 + dT };
    return powerCurve(m, env, { ctx: makeTrimContext(m, env), vMax: 13 });
  });
  const grid = (pc) => pc.points.filter((p) => !p.extra);
  const n = grid(curves[0]).length;
  for (let k = 0; k < n; k++) {
    const pts = curves.map((pc) => grid(pc)[k]);
    assert.ok(pts.every((p) => p.feasible), `V = ${pts[0].V}: every perturbed curve feasible`);
    const P = pts.map((p) => p.Pbus);
    const spread = (Math.max(...P) - Math.min(...P)) / Math.min(...P);
    assert.ok(spread < 0.03, `V = ${pts[0].V} m/s: P spread ${(100 * spread).toFixed(1)} % (${P.map((x) => x.toFixed(0)).join(', ')} W)`);
    for (const p of pts) {
      assert.ok(Array.isArray(p.branches) && p.branches.length >= 1, 'branch report');
      assert.ok(Math.min(...p.branches.map((b) => b.Pbus)) <= p.Pbus + 1e-9, 'the curve never takes a costlier branch than the cheapest found (beyond the 1 % cruise preference)');
      assert.ok(p.Pbus <= 1.0101 * Math.min(...p.branches.map((b) => b.Pbus)));
    }
  }
  const vs = curves.map((pc) => pc.vStall);
  assert.ok(Math.max(...vs) - Math.min(...vs) <= 0.15, `stall speed ${vs.join(', ')}`);
});

// the main design and the third compared design over the whole speed range (incl. the onset-of-wing-borne corridor). The
// tolerance is 5 %, not 3 %: at isolated corridor speeds (tilt-2p2 9 m/s) the actuator redundancy leaves several genuine
// equilibria within a few % of each other, and ±0.2 K picks a different one (11-temperature sweep: ≤ 3.8 %; before the
// G14 repair: 11.5 % at 10 m/s on the tilt-2p2, 86 % on the tilt-quad).
for (const id of ['tilt-2p2', 'tailsitter-quad']) {
  test(`G14: ${id} P(V) under ±0.2 K ambient perturbations — every point feasible, spread < 5 %`, () => {
    const m = model(id);
    const curves = [-0.2, 0, 0.2].map((dT) => {
      const env = { tempC: 15 + dT };
      return powerCurve(m, env, { ctx: makeTrimContext(m, env), vMax: 16 });
    });
    const grid = (pc) => pc.points.filter((p) => !p.extra);
    const n = grid(curves[0]).length;
    assert.ok(curves.every((pc) => grid(pc).length === n));
    for (let k = 0; k < n; k++) {
      const pts = curves.map((pc) => grid(pc)[k]);
      assert.ok(pts.every((p) => p.feasible), `${id} V = ${pts[0].V}: every perturbed curve feasible`);
      const P = pts.map((p) => p.Pbus);
      const spread = (Math.max(...P) - Math.min(...P)) / Math.min(...P);
      assert.ok(spread < 0.05, `${id} V = ${pts[0].V} m/s: P spread ${(100 * spread).toFixed(1)} % (${P.map((x) => x.toFixed(0)).join(', ')} W)`);
    }
  });
}

test('G14: fwTrim near stall — lowest-power feasible solution of the multistart, distinct branches listed; solver counters', () => {
  const m = model('quadplane');
  const P = [];
  for (const dT of [-0.2, 0, 0.2]) {
    const ctx = makeTrimContext(m, { tempC: 15 + dT });
    const r = fwTrim(ctx, 12);
    assert.ok(r.feasible, `12 m/s FW trim feasible at dT ${dT}`);
    assert.ok(Array.isArray(r.branches) && r.branches.length >= 1);
    assert.ok(Math.abs(r.branches[0].Pbus - r.Pbus) < 1e-9, 'returned = cheapest branch');
    assert.ok(Number.isInteger(r.solver.restarts) && Number.isInteger(r.solver.sdSteps));
    P.push(r.Pbus);
  }
  assert.ok((Math.max(...P) - Math.min(...P)) / Math.min(...P) < 0.01, `near-stall FW power under ±0.2 K: ${P.map((x) => x.toFixed(1))}`);
  // well above the stall the first feasible start is returned (unique trim), branches has that one entry
  const fast = fwTrim(makeTrimContext(m, { tempC: 15 }), 20);
  assert.ok(fast.feasible && fast.branches.length === 1);
  // tolerances are unchanged: a converged trim meets |ΣF| ≤ 1e-3 W
  const ctx = makeTrimContext(m, { tempC: 15 });
  const t = trimAt(ctx, { V: 18, chi: 1, mode: 'fw' });
  assert.ok(t.converged && t.residuals.force < 1e-3 + 1e-12);
  // branch merging rule
  const br = trimBranches([{ feasible: true, Pbus: 100, theta: 0.1 }, { feasible: true, Pbus: 100.5, theta: 0.2 }, { feasible: true, Pbus: 120, theta: 0.3 }, { feasible: false, Pbus: 50 }]);
  assert.deepEqual(br.map((b) => b.Pbus), [100, 120]);
});
