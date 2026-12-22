// Tests for src/analysis (trim.js, performance.js, tradestudy.js, requirements.js).
// Analytic checks: momentum-theory hover bound, energy conservation in cruise (P ≥ D·V), drag-polar
// consistency and the location of the power-curve minimum, charge-based endurance arithmetic against the
// closed-form E/P budget, static T/W equilibrium, scoring invariants, requirement grading.
import test from 'node:test';
import assert from 'node:assert/strict';
import { G0, DEG, qFromEuler, qRotateInv } from '../src/core/math.js';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { rotorAero, rotorAxisAndHub } from '../src/physics/rotor.js';
import { kvToKt } from '../src/physics/motor.js';
import { fullThrottleOmega } from '../src/physics/propulsion.js';
import {
  makeTrimContext, trimHover, fwTrim, bestTrimAt, trimAt, fwPitchGuess, vtolCandidates, fullThrottleOmegaAt, saggedBusVoltage,
} from '../src/analysis/trim.js';
import {
  powerCurve, enduranceEstimate, enduranceStudy, staticThrustToWeight, transitionEnergyEstimate, windHoverCheck, transitionCorridor,
  enduranceBudget, hoverEfficiency, verticalPowerDelta, missionEnergy, REFERENCE_MISSION, packThermalModel, enduranceThermal, coldEnduranceStudy,
} from '../src/analysis/performance.js';
import {
  scoreDesigns, DEFAULT_WEIGHTS, CRITERIA, evaluatePreset, hardFailures, normaliseCriterion, clearEvaluationCache,
  WEIGHT_PROFILES, effectiveWeights, criterionScores, rankRobustness, dirichletSample, kendallTau, perturbMetrics, sensitivityStudy,
  SENSITIVITY_CASES, gustMetrics, deepFreeze, gustHoldWorst, GUST_SEEDS, flownTransitionEnergy, efficiencyAttribution,
} from '../src/analysis/tradestudy.js';
import * as BATTERY from '../src/physics/battery.js';
import { createRng } from '../src/core/rng.js';
import { checkRequirements, gustLoadFactor } from '../src/analysis/requirements.js';

const models = new Map();
const ctxs = new Map();
const curves = new Map();
const M = (id) => { if (!models.has(id)) models.set(id, buildVehicle(getPreset(id))); return models.get(id); };
const C = (id) => { if (!ctxs.has(id)) ctxs.set(id, makeTrimContext(M(id), {})); return ctxs.get(id); };
const PC = (id) => { if (!curves.has(id)) curves.set(id, powerCurve(M(id), {}, { ctx: C(id), vMax: 26 })); return curves.get(id); };

// ------------------------------------------------------------------------------------------------ trim

test('hover trim: equilibrium, and momentum theory bounds the electrical power (P ≥ Σ T^1.5/√(2ρA))', () => {
  for (const { id } of PRESETS) {
    const m = M(id), ctx = C(id);
    const h = trimHover(ctx);
    assert.ok(h.feasible, `${id}: hover infeasible`);
    assert.ok(h.residualN < 3e-3 * ctx.W && h.residualNm < 3e-3 * ctx.W * ctx.Lref, `${id}: residual ${h.residualN}`);
    // rotors must carry (at least) the weight
    const Tsum = h.thrust.reduce((a, t) => a + Math.max(0, t), 0);
    assert.ok(Tsum >= ctx.W * (1 - 3e-3), `${id}: ΣT ${Tsum} < W ${ctx.W}`);
    let Pideal = 0;
    h.thrust.forEach((t, i) => { if (t > 0) Pideal += t ** 1.5 / Math.sqrt(2 * ctx.rho * ctx.A[i]); });
    const Pshaft = h.Pbus - (m.avionicsPowerW || 0);
    const FM = Pideal / Pshaft;   // electrical figure of merit (includes motor/ESC losses)
    assert.ok(FM < 0.85, `${id}: electrical FM ${FM.toFixed(3)} violates the momentum bound with FM_max 0.85`);
    assert.ok(FM > 0.3, `${id}: electrical FM ${FM.toFixed(3)} implausibly low`);
  }
});

test('trim handles each vtolType: tailsitter pitch, stopped/folded cruise rotors, Osprey nacelles, tilt-wing', () => {
  // tailsitter: hover nose-up (θ ≈ 90°), wing-borne flight with the body (and rotor axes) roughly level
  const ts = C('tailsitter-quad');
  const h = trimHover(ts);
  assert.ok(Math.abs(h.theta / DEG - 90) < 5, `tailsitter hover θ ${h.theta / DEG}`);
  const fts = fwTrim(ts, 18);
  assert.ok(fts.feasible, 'tailsitter FW trim at 18 m/s');
  assert.ok(Math.abs(fts.theta / DEG) < 15, `tailsitter FW θ ${fts.theta / DEG}`);
  // fwMode 'off' rotors are stopped in cruise (quadplane lift rotors, tilt-2p2 rear lift rotors)
  for (const id of ['quadplane', 'tilt-2p2', 'tiltwing-tandem']) {
    const m = M(id), r = fwTrim(C(id), 17);
    assert.ok(r.feasible, `${id}: FW 17 m/s infeasible`);
    m.rotors.forEach((rot, i) => { if (rot.fwMode === 'off') assert.equal(r.rpm[i], 0, `${id}: ${rot.name} should be stopped`); });
  }
  // tilt-wing: in cruise the wing tilt servos sit at their cruise angle; mid-transition the tilt changes the wing aero
  const tw = M('tiltwing-tandem'), twc = C('tiltwing-tandem');
  const f = fwTrim(twc, 17);
  tw.servos.forEach((s, j) => { if (s.kind === 'tilt') assert.ok(Math.abs(f.servo[j] - (s.cruiseAngle ?? 0)) < 1e-9); });
  // Osprey: hover needs a small body pitch with nacelle trim (collective tilt couples Fx and My)
  const o = trimHover(C('osprey'));
  assert.ok(o.feasible && Math.abs(o.theta / DEG) < 10, `osprey hover θ ${o.theta / DEG}`);
  // best trim at transition speed returns a labelled, feasible state
  const b = bestTrimAt(C('tilt-2p2'), 8);
  assert.ok(b.best && b.best.feasible && b.best.modeLabel === 'transition');
});

test('rotor limit = full-throttle thrust at the ACTUAL inflow and the SAGGED bus voltage (what ESC and controller apply)', () => {
  // fast secant solver ≡ propulsion.fullThrottleOmega (bisection) over random inflows and bus voltages
  const tq = M('tilt-quad');
  let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  for (let k = 0; k < 200; k++) {
    const r = tq.rotors[k % tq.rotors.length];
    const d = [rnd() - 0.5, rnd() - 0.5, rnd() - 0.5], n = Math.hypot(...d), V = 30 * rnd();
    const v = d.map((x) => (x / n) * V), Vb = 15 + 15 * rnd();
    const a = fullThrottleOmega(r, Vb, 1.2, v, r.axis), b = fullThrottleOmegaAt(r, Vb, 1.2, v, r.axis, 300 + 600 * rnd());
    assert.ok(Math.abs(a - b) <= 1e-6 * a, `full-throttle speed ${b} vs ${a}`);
  }
  // Osprey airplane mode at 26 m/s: a fixed-pitch prop unloads with advance ratio and spins faster at full
  // throttle; with the static rpm (old limit) its thrust was −1.3 N and the trim reported "no trim"
  const m = M('osprey'), ctx = C('osprey');
  const f = fwTrim(ctx, 26);
  assert.ok(f.feasible, `osprey FW 26 m/s infeasible (margin ${f.thrustMargin})`);
  assert.ok(Math.abs(f.VbusLoaded - saggedBusVoltage(ctx, f.Pbus)) < 1e-3 && f.VbusLoaded < ctx.Vbus, 'bus voltage sagged at the trim current');
  const E = ctx.Vbus, R = ctx.Rpack, I = (E - f.VbusLoaded) / R;
  assert.ok(Math.abs(f.VbusLoaded * I - f.Pbus) < 1e-6 * f.Pbus, 'P = V·I with V = OCV − R·I');
  const air = qRotateInv(qFromEuler(0, f.theta, 0), [26, 0, 0]);
  m.rotors.forEach((r, i) => {
    const { axis } = rotorAxisAndHub(r, f.servo);
    const Om = fullThrottleOmega(r, f.VbusLoaded, ctx.rho, air, axis);
    const Tm = rotorAero(r, Om, air, axis, ctx.rho).T;
    assert.ok(Math.abs(f.Tmax[i] - Tm) < 1e-4 * Tm, `${r.name}: Tmax ${f.Tmax[i]} vs ${Tm}`);
    assert.ok(f.rpmMax[i] > ctx.OmMax[i] * 60 / (2 * Math.PI) * 1.2, 'full-throttle rpm rises with advance ratio');
  });
  // sag lowers the hover thrust margin where the most-loaded rotor is voltage-limited at full throttle
  // (tilt-tri tail rotor; many motors here are current-limited, Kt·(Imax − I0) = Q, where V does not matter)
  const noSag = trimHover(makeTrimContext(M('tilt-tri'), { sag: false })), sag = trimHover(C('tilt-tri'));
  assert.ok(Math.abs(noSag.Pbus - sag.Pbus) < 1e-3 * sag.Pbus, 'power does not depend on the bus voltage (ESC model; solver tolerance)');
  assert.ok(sag.thrustMargin < noSag.thrustMargin - 0.02, `hover margin ${sag.thrustMargin} vs ${noSag.thrustMargin} without sag`);
});

test('cold-start fixed-wing trims converge above stall (no abort at the thrust-only first iteration)', () => {
  // the first iteration of a cold start moves thrust only; it used to keep an unlimited thrust step on every
  // trust-region retry and abort with stopped rotors (82 of 238 cold FW starts, both starts for the Osprey
  // at 12–13 m/s)
  const vs = { 'tilt-2p2': 11.6, osprey: 10.4, quadplane: 11.6, 'tilt-tri': 11.3, 'tailsitter-quad': 13.3, 'tiltwing-tandem': 10.7, 'tilt-quad': 11.6 };
  for (const { id } of PRESETS) {
    const ctx = C(id);
    for (let V = Math.ceil(vs[id]) + 1; V <= 26; V += 2) {
      const th = fwPitchGuess(ctx, V);
      const starts = V >= Math.ceil(vs[id]) + 2 ? [th, th + 4 * DEG] : [th];
      for (const t of starts) {
        const r = trimAt(ctx, { V, chi: 1, mode: 'fw', theta: t, iterations: 14 });
        assert.ok(r.feasible, `${id}: cold FW trim at ${V} m/s from θ0 ${(t / DEG).toFixed(1)}° failed (it ${r.iterations}, |ΣF|/W ${(r.residualN / ctx.W).toExponential(1)})`);
      }
    }
  }
  const o = trimAt(C('osprey'), { V: 12.5, chi: 1, mode: 'fw', theta: fwPitchGuess(C('osprey'), 12.5) });
  assert.ok(o.feasible && o.iterations > 0 && o.thrust.every((t) => t > 1), 'osprey 12.5 m/s cold trim');
});

// ------------------------------------------------------------------------------------------------ power curve

test('P(V) 0…26 m/s for all presets: hover > transition > bucket > rising, continuous within each branch', () => {
  for (const { id } of PRESETS) {
    const pc = PC(id);
    const g = pc.points.filter((p) => !p.extra);
    const step = g[1].V - g[0].V;
    assert.ok(Number.isFinite(pc.pHover), `${id}: no hover point`);
    assert.ok(Number.isFinite(pc.vStall) && pc.vStall > 7 && pc.vStall < 16, `${id}: vStall ${pc.vStall}`);
    // every grid speed up to the max FW speed trims
    for (const p of g) if (p.V <= pc.vMaxFw) assert.ok(p.feasible, `${id}: infeasible at ${p.V} m/s`);
    // hover is the most expensive steady state below stall (≤ 3 % numerical/flow-interaction margin)
    for (const p of g) if (p.V < pc.vStall) assert.ok(p.Pbus <= 1.03 * pc.pHover, `${id}: P(${p.V}) ${p.Pbus} > hover ${pc.pHover}`);
    // bucket on/near the wing-borne branch, well below hover power
    const pmin = g.filter((p) => p.feasible).reduce((a, p) => (p.Pbus < a.Pbus ? p : a));
    assert.ok(pmin.V >= pc.vStall - 1.5 * step, `${id}: minimum at ${pmin.V} m/s below stall ${pc.vStall}`);
    assert.ok(pmin.Pbus < 0.35 * pc.pHover, `${id}: bucket ${pmin.Pbus} vs hover ${pc.pHover}`);
    // rising above the minimum-power speed (fixed-wing branch, 1 % tolerance)
    const fw = g.filter((p) => Number.isFinite(p.pFw) && p.V >= pc.vMinPower);
    for (let i = 1; i < fw.length; i++) assert.ok(fw[i].pFw >= 0.99 * fw[i - 1].pFw, `${id}: FW power falls ${fw[i - 1].V}→${fw[i].V}`);
    assert.ok(fw[fw.length - 1].pFw > 1.5 * pc.pMinPower, `${id}: no rise towards vMax`);
    // continuity: no step larger than 0.3·P_hover except ONE step where the wing-borne branch begins:
    // the cheapest configuration switches branch there (mode change or nacelle fraction χ jumps by
    // ≥ 0.5), at a speed near the stall speed (a near-airplane configuration can trim slightly below
    // V_stall because the tilted rotors carry part of the weight: ≥ 0.85·V_stall)
    let onsetJumps = 0;
    for (let i = 1; i < g.length; i++) {
      if (!g[i].feasible || !g[i - 1].feasible) continue;
      if (Math.abs(g[i].Pbus - g[i - 1].Pbus) <= 0.3 * pc.pHover) continue;
      const branchSwitch = g[i].mode !== g[i - 1].mode || Math.abs((g[i].chi ?? 0) - (g[i - 1].chi ?? 0)) >= 0.5;
      const nearOnset = branchSwitch && g[i].V >= 0.85 * pc.vStall && g[i - 1].V <= pc.vStall + 1.5 * step;
      assert.ok(nearOnset, `${id}: jump ${g[i - 1].V}→${g[i].V}: ${g[i - 1].Pbus.toFixed(0)}→${g[i].Pbus.toFixed(0)} W (stall ${pc.vStall.toFixed(2)})`);
      onsetJumps++;
    }
    assert.ok(onsetJumps <= 1, `${id}: ${onsetJumps} discontinuities in P(V)`);
    // constrained speeds
    assert.ok(pc.vBestEnduranceConstrained >= 1.25 * pc.vStall - 1e-9, `${id}: constrained vBe below 1.25 Vs`);
    assert.ok(pc.vBestRangeConstrained >= pc.vBestEnduranceConstrained - 1e-9);
    assert.ok(pc.vBestRange >= pc.vBestEndurance - 1e-9, `${id}: V_br < V_be`);
    // SPEC semantics: V_be / V_br are the exact minima of P and P/V of the wing-borne (fixed-wing
    // configuration) power — also at speeds where a transition configuration is the cheaper `best`
    const fwp = pc.points.filter((p) => Number.isFinite(p.pFw));
    assert.equal(pc.pAtVbe, Math.min(...fwp.map((p) => p.pFw)));
    assert.equal(pc.vBestRange, fwp.reduce((a, p) => (p.pFw / p.V < a.pFw / a.V ? p : a)).V);
    // the wing-borne branch has no holes between the stall speed and its maximum speed
    for (const p of g) if (p.V >= pc.vStall && p.V <= pc.vMaxFw) assert.ok(Number.isFinite(p.pFw), `${id}: no fixed-wing trim at ${p.V} m/s (stall ${pc.vStall.toFixed(2)})`);
    assert.ok(Number.isFinite(pc.pCruise), `${id}: no cruise power at ${pc.cruiseV} m/s`);
    // inserted points let consumers look power up at the exact speeds
    for (const v of [pc.vStall, pc.vBestEndurance, pc.vBestEnduranceConstrained, pc.vBestRange, pc.vBestRangeConstrained, pc.cruiseV]) assert.ok(pc.points.some((p) => p.V === v && Number.isFinite(p.Pbus)), `${id}: no point at ${v}`);
  }
});

test('P(V) is the minimum over configurations; the drag polar is fitted to the cruise configuration', () => {
  for (const { id } of PRESETS) {
    const m = M(id), ctx = C(id), pc = PC(id);
    // at the design cruise speed the curve is no worse than any hover/transition candidate (the old skip of
    // VTOL candidates above 1.35·Vs returned airplane mode for the Osprey: 292 W vs 246 W partly converted)
    const V = pc.cruiseV, p = pc.points.find((q) => q.V === V && !q.extra) || pc.points.find((q) => q.V === V);
    const vt = vtolCandidates(ctx, V).filter((c) => c.feasible).map((c) => c.Pbus);
    if (vt.length) assert.ok(p.Pbus <= 1.03 * Math.min(...vt), `${id}: P(${V}) ${p.Pbus.toFixed(0)} W > transition candidate ${Math.min(...vt).toFixed(0)} W`);
    assert.ok(p.Pbus <= p.pFw + 1e-9);
    // polar: the least-squares fit of C_D = C_D0 + k C_L² to the cruise-configuration drag of the grid points
    // (dragFw / rotorLiftFw, which are cruise-configuration trims: checked against fwTrim) — the old fit used
    // the point's best trim, i.e. tilted nacelles for the Osprey (Oswald e 0.81 instead of 0.77)
    const fit = pc.points.filter((x) => !x.extra && Number.isFinite(x.pFw) && x.V >= 1.1 * pc.vStall);
    const xs = [], ys = [];
    for (const q of fit) {
      const qd = 0.5 * ctx.rho * q.V * q.V * m.ref.S;
      xs.push(((ctx.W - q.rotorLiftFw) / qd) ** 2); ys.push(q.dragFw / qd);
      if (q.V % 5 === 0) {   // cruise configuration (warm-started trims are unique only to within redundant-surface drift)
        const f = fwTrim(ctx, q.V);
        assert.ok(Math.abs(q.dragFw / f.dragN - 1) < 0.05 && Math.abs(q.pFw / f.Pbus - 1) < 0.01, `${id} ${q.V} m/s: dragFw ${q.dragFw} vs fwTrim ${f.dragN}`);
      }
    }
    const mx = xs.reduce((a, x) => a + x, 0) / xs.length, my = ys.reduce((a, y) => a + y, 0) / ys.length;
    let sxy = 0, sxx = 0;
    xs.forEach((x, i) => { sxy += (x - mx) * (ys[i] - my); sxx += (x - mx) ** 2; });
    const k = sxy / sxx, CD0 = my - k * mx;
    assert.equal(xs.length, pc.polar.nPoints, `${id}: fit points`);
    assert.ok(Math.abs(CD0 / pc.polar.CD0 - 1) < 1e-9 && Math.abs(k / pc.polar.k - 1) < 1e-9, `${id}: polar CD0 ${pc.polar.CD0.toFixed(5)} k ${pc.polar.k.toFixed(5)} vs cruise-configuration fit ${CD0.toFixed(5)} ${k.toFixed(5)}`);
  }
});

test('cruise energy balance: P_shaft ≥ D·V, propulsive efficiency plausible, drag polar consistent', () => {
  for (const { id } of PRESETS) {
    const m = M(id), pc = PC(id);
    for (const p of pc.points.filter((q) => q.mode === 'fw')) {
      const shaft = p.Pbus - (m.avionicsPowerW || 0);
      assert.ok(shaft >= p.dragN * p.V, `${id} ${p.V}: electrical ${shaft} < D·V ${p.dragN * p.V}`);
      assert.ok(p.etaPropulsive > 0.25 && p.etaPropulsive < 0.9, `${id} ${p.V}: η ${p.etaPropulsive}`);
    }
    const pol = pc.polar;
    assert.ok(pol, `${id}: no polar fit`);
    assert.ok(pol.e > 0.6 && pol.e < 1.0, `${id}: Oswald e ${pol.e}`);
    assert.ok(Math.abs(pol.CD0 / m.derived.CD0 - 1) < 0.25, `${id}: fitted CD0 ${pol.CD0} vs builder ${m.derived.CD0}`);
    // closed-form polar speeds: V_md = √(2W/ρS)·(k/CD0)^¼, V_mp = V_md/3^¼
    const ctx = C(id);
    const vmd = Math.sqrt((2 * ctx.W) / (ctx.rho * m.ref.S)) * (pol.k / pol.CD0) ** 0.25;
    assert.ok(Math.abs(vmd - pol.vMinDrag) < 1e-9 && Math.abs(pol.vMinPowerPolar - vmd / 3 ** 0.25) < 1e-9);
  }
  // The electrical minimum-power speed minimises D·V/η: d ln(DV)/dV = d ln η/dV there. Below the minimum-drag
  // speed in any case; where the cruise-configuration propulsive efficiency rises with V, not (much) below the
  // aerodynamic minimum-power speed of the polar; where η falls with V (under-pitched props: Osprey η 0.50 →
  // 0.40) the minimum moves down, bounded only by the stall limit. (The parabolic polar is crude near stall,
  // hence the 1 m/s allowance.)
  for (const id of ['tilt-2p2', 'quadplane', 'tilt-tri', 'tilt-quad', 'tailsitter-quad', 'osprey']) {
    const m = M(id), pc = PC(id), pol = pc.polar, ctx = C(id);
    const eta = (V) => { const f = fwTrim(ctx, V); return f.propPowerW / (f.Pbus - (m.avionicsPowerW || 0)); };
    const vmpA = pol.vMinPowerPolar, rising = eta(pol.vMinDrag) > eta(Math.max(vmpA, pc.vStall + 0.5));
    const lo = rising ? Math.max(vmpA, pc.vStall) - 1.0 : pc.vStall - 1e-9, hi = pol.vMinDrag + 0.5;
    assert.ok(pc.vMinPower >= lo && pc.vMinPower <= hi, `${id}: Vmp ${pc.vMinPower} outside [${lo.toFixed(2)}, ${hi.toFixed(2)}] (η ${rising ? 'rising' : 'falling'} with V)`);
  }
});

// ------------------------------------------------------------------------------------------------ endurance

function idealBattery(V0 = 24, capAh = 20) {
  return {
    capacityAh: capAh, cutoffV: 18, nominalWh: V0 * capAh, usableWh: V0 * capAh, maxCurrent: 500, capacityFactorT: 1, resistanceFactorT: 1,
    packOCV: () => V0, packR: () => 0, terminalVoltage: () => V0, socAtCutoff: () => 0,
  };
}

test('endurance arithmetic: ideal pack reproduces the closed-form E/P budget', () => {
  const m = M('tilt-2p2');
  const ctx = { ...C('tilt-2p2'), battery: idealBattery() };
  const Ph = 1100, Pc = 220, Etr = 3, hover = 90, res = 0.2;
  const e = enduranceEstimate(m, {}, { ctx, cruiseV: 17, pHover: Ph, pCruise: Pc, transitionEnergyWh: Etr, hoverTimeS: hover, reserveFrac: res });
  const E = 24 * 20;
  const cruiseWh = (1 - res) * E - (Ph * hover) / 3600 - Etr;
  assert.ok(e.feasible);
  assert.ok(Math.abs(e.cruiseMinutes - (cruiseWh / Pc) * 60) < 0.002 * e.cruiseMinutes, `${e.cruiseMinutes} vs ${(cruiseWh / Pc) * 60}`);
  assert.ok(Math.abs(e.rangeKm - (e.cruiseMinutes * 60 * 17) / 1000) < 1e-9);
  const b = e.budget;
  assert.ok(Math.abs(b.hoverWh + b.transitionWh + b.cruiseWh + b.reserveWh - E) < 0.005 * E, 'budget must add up to the usable energy');
  assert.ok(Math.abs(b.reserveWh - res * E) < 0.005 * E);
  assert.ok(Math.abs(e.totalMinutes - (hover / 60 + (Etr / Ph) * 60 + e.cruiseMinutes)) < 1e-6);
});

test('endurance with the real pack: sag, cold and reserve reduce it; usable energy bounded by the label', () => {
  const m = M('tilt-2p2'), pc = PC('tilt-2p2');
  const base = { ctx: C('tilt-2p2'), cruiseV: 17, pHover: pc.pHover, pCruise: pc.pCruise, transitionEnergyWh: 3 };
  const e = enduranceEstimate(m, {}, base);
  assert.ok(e.feasible && e.cruiseMinutes > 45);
  assert.ok(e.usableWh < e.nominalWh && e.usableWh > 0.7 * e.nominalWh, `usable ${e.usableWh} of ${e.nominalWh}`);
  // landing-hover cutoff: the current at the cutoff voltage is exactly P/V_cut
  assert.ok(e.battery.socCut > 0 && e.battery.socCut < e.battery.socReserve);
  const r30 = enduranceEstimate(m, {}, { ...base, reserveFrac: 0.3 });
  assert.ok(r30.cruiseMinutes < e.cruiseMinutes);
  const p2 = enduranceEstimate(m, {}, { ...base, pCruise: 2 * pc.pCruise });
  assert.ok(p2.cruiseMinutes < 0.5 * e.cruiseMinutes, 'doubling the power more than halves cruise time (sag)');
  const st = enduranceStudy(m, {}, { cruiseV: 17, ctx: C('tilt-2p2'), pHover: pc.pHover, pCruise: pc.pCruise, transitionEnergyWh: 3 });
  const byT = Object.fromEntries(st.cases.map((c) => [c.tempC, c]));
  assert.ok(byT[-10].cruiseMinutes < byT[15].cruiseMinutes && byT[15].cruiseMinutes < byT[40].cruiseMinutes);
  assert.ok(Math.abs(byT[15].cruiseMinutes - e.cruiseMinutes) < 1e-9);
  assert.ok(byT[-10].hoverPowerW < byT[40].hoverPowerW, 'denser cold air needs less hover power');
});

test('transition energy estimate integrates the power curve and is the right order of magnitude', () => {
  for (const id of ['tilt-2p2', 'quadplane']) {
    const m = M(id), pc = PC(id);
    const t = transitionEnergyEstimate(m, pc);
    // bounded by hover power over the transition time (front also pays the kinetic energy)
    assert.ok(t.frontWh > 0 && t.backWh > 0);
    assert.ok(t.backWh <= (pc.pHover * t.backS) / 3600 + 1e-9);
    assert.ok(t.frontWh <= (pc.pHover * t.frontS) / 3600 + (0.5 * m.mass * t.vTrans ** 2) / t.etaPropulsive / 3600 + t.accelToCruiseWh + 1e-9);
    // the front transition is booked to the cruise speed: + ½ m (V_c² − V_trans²) / η_cruise (airplane-mode acceleration)
    const etaC = pc.cruise.propPowerW / (pc.pCruise - m.avionicsPowerW);
    assert.ok(pc.cruiseV > t.vTrans && Math.abs(t.accelToCruiseWh - (0.5 * m.mass * (pc.cruiseV ** 2 - t.vTrans ** 2)) / etaC / 3600) < 1e-9, `${id}: accel ${t.accelToCruiseWh}`);
    assert.ok(t.accelToCruiseWh > 0.05 && t.accelToCruiseWh < 0.4);
    assert.ok(t.totalWh > 1 && t.totalWh < 8, `${id}: ${t.totalWh} Wh`);
  }
});

// ------------------------------------------------------------------------------------------------ T/W, wind

test('static T/W: motor/prop torque equilibrium at the sagged bus voltage', () => {
  const m = M('tilt-2p2'), ctx = C('tilt-2p2');
  const r = staticThrustToWeight(m, {}, { ctx });
  const bat = ctx.battery;
  assert.ok(r.tw < r.twNoSag, 'sag lowers T/W');
  assert.ok(Math.abs(r.Vbus - (bat.packOCV(0.5) - r.Ibus * bat.packR(0.5))) < 2e-3, 'bus voltage fixed point');
  assert.ok(Math.abs(r.totalN / (m.mass * G0) - r.tw) < 1e-12);
  // torque balance of each hover rotor at the reported bus voltage (full throttle)
  m.rotors.forEach((rot, i) => {
    if (rot.role === 'cruise') return;
    const T = r.perRotorN[i];
    const a0 = rotorAero(rot, 1, [0, 0, 0], rot.axis, ctx.rho);
    const Om = Math.sqrt(T / a0.T);   // static thrust ∝ Ω²
    const Q = rotorAero(rot, Om, [0, 0, 0], rot.axis, ctx.rho).Q;
    const Kt = kvToKt(rot.motor.Kv);
    const I = Math.min((r.Vbus - Om * Kt) / rot.motor.Rm, rot.motor.Imax ?? 1e9);
    assert.ok(Math.abs(Kt * (I - (rot.motor.I0 ?? 0)) - Q) < 0.02 * Q, `${rot.name}: torque imbalance`);
  });
  const cold = staticThrustToWeight(m, { tempC: -10 }), hot = staticThrustToWeight(m, { tempC: 40 });
  assert.ok(cold.tw < r.tw, 'cold pack sag dominates the density gain');
  assert.ok(cold.cellCurrentA > 0 && r.maxCellA === 45);
  assert.ok(hot.rho < cold.rho);
});

test('steady 10 m/s wind hover check reports both orientations', () => {
  const w = windHoverCheck(M('tilt-2p2'), {}, { ctx: C('tilt-2p2') });
  assert.ok(w.head && w.side);
  assert.ok(w.ok && w.head.feasible && w.side.feasible);
  assert.ok(Math.abs(w.side.phiDeg) > 3 && Math.abs(w.side.phiDeg) <= w.tiltMaxDeg + 1e-9, 'leans into a side wind');
  // a nose-up tailsitter cannot take 10 m/s on its belly within the lean limit, but can with the wind along the span
  const t = windHoverCheck(M('tailsitter-quad'), {}, { ctx: C('tailsitter-quad') });
  assert.ok(t.side.feasible && t.ok);
});

test('transition corridor keeps the [iTilt][iV] layout', () => {
  const c = transitionCorridor(M('tilt-2p2'), {}, { ctx: C('tilt-2p2'), vGrid: [0, 6, 12], tiltGrid: [0, 0.5, 1] });
  assert.equal(c.feasible.length, 3);
  assert.equal(c.feasible[0].length, 3);
  assert.equal(c.tiltDeg.length, 3);
  assert.ok(c.feasible[0][0], 'hover at χ = 0');
  assert.ok(!c.feasible[2][0], 'no hover with the rotors in cruise position');
});

// ------------------------------------------------------------------------------------------------ trade study

const R = (id, m) => ({ id, name: id, metrics: { enduranceMin: 60, hoverPowerW: 1100, transitionEnergyWh: 3, gustHoldErrM: 1, complexityIndex: 8, mtow: 8, transportScore: 1, transportOk: true, tw: 1.9, ...m } });

test('scoring invariants', () => {
  const rs = [R('a'), R('b', { hoverPowerW: 1000, enduranceMin: 70 }), R('c', { mtow: 9, complexityIndex: 12 })];
  const s1 = scoreDesigns(rs, DEFAULT_WEIGHTS);
  // bounds, ranks
  for (const s of s1) {
    assert.ok(s.score >= 0 && s.score <= 100);
    for (const v of Object.values(s.breakdown)) assert.ok(v >= 0 && v <= 1);
    const sum = Object.values(s.contributions).reduce((a, x) => a + x, 0);
    assert.ok(Math.abs(sum - s.score) < 1e-9, 'contributions add up to the score');
  }
  assert.deepEqual(s1.map((s) => s.rank), [1, 2, 3]);
  // weight scale invariance
  const w3 = Object.fromEntries(Object.entries(DEFAULT_WEIGHTS).map(([k, v]) => [k, 3 * v]));
  const s3 = scoreDesigns(rs, w3);
  for (const s of s1) assert.ok(Math.abs(s.score - s3.find((x) => x.id === s.id).score) < 1e-9);
  // dominance: b is at least as good as a everywhere and strictly better somewhere
  const sa = s1.find((s) => s.id === 'a').score, sb = s1.find((s) => s.id === 'b').score, sc = s1.find((s) => s.id === 'c').score;
  assert.ok(sb > sa && sa > sc);
  // relative scaling keeps proportions and is unaffected by adding a worse design
  const two = scoreDesigns([R('a'), R('b', { hoverPowerW: 1000 })], { hoverPower: 1 });
  assert.ok(Math.abs(two.find((s) => s.id === 'a').breakdown.hoverPower - 1000 / 1100) < 1e-12);
  const three = scoreDesigns([R('a'), R('b', { hoverPowerW: 1000 }), R('z', { hoverPowerW: 2000 })], { hoverPower: 1 });
  assert.ok(Math.abs(three.find((s) => s.id === 'a').breakdown.hoverPower - 1000 / 1100) < 1e-12);
  // threshold normalisation: 45 min → 0, 90 min → 1, linear between; below 45 → hard fail
  assert.equal(normaliseCriterion(CRITERIA.endurance, 45), 0);
  assert.equal(normaliseCriterion(CRITERIA.endurance, 90), 1);
  assert.ok(Math.abs(normaliseCriterion(CRITERIA.endurance, 67.5) - 0.5) < 1e-12);
  // gust hold: logarithmic tolerance, goal 0.25 m → 1, fail limit 4 m → 0, each halving of the error +0.25
  assert.equal(normaliseCriterion(CRITERIA.gustHold, 4.5), 0);
  assert.equal(normaliseCriterion(CRITERIA.gustHold, 4), 0);
  assert.equal(normaliseCriterion(CRITERIA.gustHold, 0.25), 1);
  assert.equal(normaliseCriterion(CRITERIA.gustHold, 0.1), 1);
  for (const [x, v] of [[0.5, 0.75], [1, 0.5], [2, 0.25]]) assert.ok(Math.abs(normaliseCriterion(CRITERIA.gustHold, x) - v) < 1e-12, `gust ${x} m → ${v}`);
  assert.equal(normaliseCriterion(CRITERIA.gustHold, 0.3, null, { failed: true }), 0, 'a crash scores 0');
  assert.ok(normaliseCriterion(CRITERIA.gustHold, 0.31) - normaliseCriterion(CRITERIA.gustHold, 0.55) > 0.15, 'the 0.3–0.6 m spread of the presets is visible');
  assert.equal(normaliseCriterion(CRITERIA.transport, 0), 0);
});

test('hard requirement failures are flagged, not folded into the score, and rank last', () => {
  const rs = [R('ok'), R('short', { enduranceMin: 44, hoverPowerW: 900 }), R('weak', { tw: 1.7 }), R('box', { transportOk: false, transportScore: 0 })];
  const s = scoreDesigns(rs, DEFAULT_WEIGHTS);
  const by = Object.fromEntries(s.map((x) => [x.id, x]));
  assert.ok(by.ok.feasible && by.ok.rank === 1);
  assert.deepEqual(by.short.hardFails.map((h) => h.id), ['SKY3-001']);
  assert.equal(by.short.breakdown.endurance, 0);
  assert.deepEqual(by.weak.hardFails.map((h) => h.id), ['SKY3-009']);
  assert.deepEqual(by.box.hardFails.map((h) => h.id), ['SKY3-014']);
  for (const id of ['short', 'weak', 'box']) assert.ok(!by[id].feasible && by[id].rank > 1);
  // 'ignore' ranks by score alone; scores identical in both modes
  const s2 = scoreDesigns(rs, DEFAULT_WEIGHTS, { hardFailMode: 'ignore' });
  for (const x of s2) assert.ok(Math.abs(x.score - by[x.id].score) < 1e-12);
  // flight-load and gust checks
  assert.deepEqual(hardFailures({ maxNz: 2.6 }).map((h) => h.id), ['SKY3-004']);
  assert.deepEqual(hardFailures({ gustOk: false, gustHoldErrM: 0.5 }).map((h) => h.id), ['SKY3-009']);
  assert.deepEqual(hardFailures({ touchdownVz: -1.6 }).map((h) => h.id), ['SKY3-020']);
  // geometry requirements that requirements.js grades 'fail' are hard fails here too
  assert.deepEqual(hardFailures({ staticMargin: -0.02 }).map((h) => h.id), ['SKY3-007']);
  assert.deepEqual(hardFailures({ hoverBalanceOk: false }).map((h) => h.id), ['SKY3-007']);
  assert.deepEqual(hardFailures({ propClearanceOk: false }).map((h) => h.id), ['SKY3-012']);
  assert.deepEqual(hardFailures({ payloadBayOk: false }).map((h) => h.id), ['SKY3-019']);
  assert.deepEqual(hardFailures({ staticMargin: 0.1, hoverBalanceOk: true, propClearanceOk: true, payloadBayOk: true }), []);
  const mq = M('quadplane'), bad = { ...mq, derived: { ...mq.derived, hoverShares: [30, 30, -5, -5, 0] } };
  assert.equal(checkRequirements(bad, {}, null).find((x) => x.id === 'SKY3-007').status, 'fail', 'requirements.js agrees');
});

test('criteria without data are excluded instead of deflating every score', () => {
  const rs = [R('a', { gustHoldErrM: undefined }), R('b', { gustHoldErrM: undefined, hoverPowerW: 1000 })];
  const s = scoreDesigns(rs, DEFAULT_WEIGHTS);
  const { gustHold, ...rest } = DEFAULT_WEIGHTS;
  const s2 = scoreDesigns(rs, rest);
  assert.ok(s[0].excluded.includes('gustHold'));
  for (const x of s) assert.ok(Math.abs(x.score - s2.find((y) => y.id === x.id).score) < 1e-9);
  // a design missing a value that others have scores 0 on it
  const s3 = scoreDesigns([R('a'), R('b', { gustHoldErrM: undefined })], { gustHold: 1 });
  assert.equal(s3.find((x) => x.id === 'b').breakdown.gustHold, 0);
  assert.deepEqual(s3.find((x) => x.id === 'b').missing, ['gustHold']);
});

test('quick evaluatePreset: trim-only metrics in < 3 s, cached', () => {
  clearEvaluationCache();
  const t0 = Date.now();
  const r = evaluatePreset(getPreset('quadplane'), {}, { missions: false, gust: false });
  const ms = Date.now() - t0;
  assert.ok(r.quick && ms < 3000, `quick evaluation took ${ms} ms`);
  for (const k of ['mtow', 'emptyMass', 'hoverPowerW', 'cruisePowerW', 'vBestEndurance', 'enduranceMin', 'transitionEnergyWh', 'actuatorCount', 'motorCount', 'servoCount', 'transportOk', 'tw', 'twCold', 'twHot', 'enduranceColdMin', 'enduranceHotMin', 'windOk',
    'missionEnergyWh', 'batteryMarginPct', 'cruiseWhPerKm', 'bestRangeWhPerKm', 'hoverFM', 'diskLoadingNm2', 'enduranceColdWarmMin', 'enduranceColdIsoMin', 'enduranceNominalThermalMin', 'packTempHotMaxC', 'windMarginWorst', 'twBalancedWorst', 'cruiseBestPowerW']) {
    assert.ok(r.metrics[k] !== undefined && r.metrics[k] !== null, `metric ${k} missing`);
  }
  assert.equal(r.metrics.transitionEnergySource, 'estimate');
  assert.equal(r.metrics.missionEnergySource, 'estimate');
  assert.equal(r.metrics.gustHoldErrM, undefined, 'no gust missions in the quick study');
  assert.equal(r.mission, null);
  // the cold-corner ordering: isothermal ≤ cold-soaked with self-heating ≤ pre-warmed
  assert.ok(r.metrics.enduranceColdIsoMin <= r.metrics.enduranceColdMin + 1e-9 && r.metrics.enduranceColdMin <= r.metrics.enduranceColdWarmMin + 1e-9);
  // Wh/km consistent with cruise power and speed
  assert.ok(Math.abs(r.metrics.cruiseWhPerKm - r.metrics.cruisePowerW / (3.6 * r.metrics.cruiseV)) < 1e-12);
  // the result is the basis of a structured-clone transfer (worker → main thread)
  assert.doesNotThrow(() => structuredClone(r));
  const t1 = Date.now();
  assert.equal(evaluatePreset(getPreset('quadplane'), {}, { missions: false, gust: false }), r);
  assert.ok(Date.now() - t1 < 50);
  // cached results are shared: deep-frozen, so a caller cannot corrupt what the next caller gets
  assert.ok(Object.isFrozen(r) && Object.isFrozen(r.metrics) && Object.isFrozen(r.powerCurve.points[0]) && Object.isFrozen(r.basis.missionSegments[0]));
  assert.throws(() => { r.metrics.mtow = 1; }, TypeError);
  assert.throws(() => { r.powerCurve.points.push({}); }, TypeError);
  const copy = structuredClone(r);
  copy.metrics.mtow = 1;
  assert.notEqual(evaluatePreset(getPreset('quadplane'), {}, { missions: false, gust: false }).metrics.mtow, 1);
  // a non-cached evaluation is the caller's own (mutable) object
  assert.ok(!Object.isFrozen(evaluatePreset(getPreset('quadplane'), {}, { quick: true, cache: false })));
  // requirement checks on the full metric set
  const req = checkRequirements(M('quadplane'), r.metrics, null);
  const ids = req.map((x) => x.id);
  assert.deepEqual(ids, [...ids].sort());
  assert.equal(new Set(ids).size, ids.length);
  for (const x of req) assert.ok(['pass', 'warn', 'fail', 'n/a'].includes(x.status));
  for (const id of ['SKY3-001', 'SKY3-004', 'SKY3-007', 'SKY3-008', 'SKY3-009a', 'SKY3-014', 'SKY3-017', 'SKY3-019']) assert.notEqual(req.find((x) => x.id === id).status, 'n/a', id);
});

// ------------------------------------------------------------------------------------------------ requirements

test('requirement grading uses the SKY3 numbers', () => {
  const m = M('tilt-2p2');
  const st = (metrics, mission = null, id) => checkRequirements(m, metrics, mission).find((x) => x.id === id).status;
  assert.equal(st({ enduranceMin: 44.9 }, null, 'SKY3-001'), 'fail');
  assert.equal(st({ enduranceMin: 50, enduranceColdMin: 40, enduranceHotMin: 55 }, null, 'SKY3-001'), 'warn');
  assert.equal(st({ enduranceMin: 50, enduranceColdMin: 46, enduranceHotMin: 55 }, null, 'SKY3-001'), 'pass');
  assert.equal(st({ tw: 1.79 }, null, 'SKY3-009a'), 'fail');
  assert.equal(st({ tw: 1.81 }, null, 'SKY3-009a'), 'pass');
  assert.equal(st({ gustHoldErrM: 1.9, gustOk: true }, null, 'SKY3-009b'), 'pass');
  assert.equal(st({ gustHoldErrM: 3, gustOk: true }, null, 'SKY3-009b'), 'warn');
  assert.equal(st({ gustHoldErrM: 4.1, gustOk: true }, null, 'SKY3-009b'), 'fail');
  assert.equal(st({ windOk: false }, null, 'SKY3-009b'), 'fail');
  assert.equal(st({}, { touchdownVz: -1.49, maxNz: 1.2, maxNzAir: 1.2 }, 'SKY3-020'), 'pass');
  assert.equal(st({}, { touchdownVz: -1.51, maxNz: 1.2 }, 'SKY3-020'), 'fail');
  assert.equal(st({}, { maxNz: 3.1, maxNzAir: 1.4, minNzAir: 0.6, maxLoadG: 1.5 }, 'SKY3-004'), 'pass', 'gear contact is not a flight load');
  assert.equal(st({}, { maxNz: 2.7, maxNzAir: 2.7 }, 'SKY3-004'), 'fail');
  assert.equal(st({ twCold: 1.5, twHot: 2.0 }, null, 'SKY3-008'), 'warn');
  // gust load factor: Pratt–Walker, capped by the stall-limited (V/Vs)²
  const g = gustLoadFactor(m, 17, 10);
  assert.ok(Math.abs(g.n - Math.min(g.nGust, g.nStall)) < 1e-12);
  assert.ok(Math.abs(g.nStall - (17 / m.derived.vStall) ** 2) < 1e-12);
  assert.ok(Math.abs(g.vA - m.derived.vStall * Math.sqrt(2.5)) < 1e-12);
  const W = m.mass * G0, S = m.ref.S;
  const dn = (g.Kg * 1.225 * 10 * 17 * g.a) / (2 * W / S);
  assert.ok(Math.abs(g.nGust - 1 - dn) < 1e-12);
});

// ------------------------------------------------------------------------------------------------ power efficiency

test('hover efficiency: momentum-theory ideal power, electrical FM, disk loading; vertical-rate power increments', () => {
  for (const id of ['tilt-2p2', 'osprey', 'quadplane']) {
    const m = M(id), ctx = C(id), pc = PC(id);
    const h = pc.points[0];
    const he = hoverEfficiency(m, ctx, h);
    let Pid = 0;
    h.thrust.forEach((t, i) => { if (t > 0) Pid += t ** 1.5 / Math.sqrt(2 * ctx.rho * Math.PI * m.rotors[i].R ** 2); });
    assert.ok(Math.abs(he.idealW - Pid) < 1e-9 * Pid, `${id}: ideal power`);
    assert.ok(Math.abs(he.FM - Pid / (h.Pbus - m.avionicsPowerW)) < 1e-12);
    assert.ok(he.FM > 0.35 && he.FM < 0.75, `${id}: electrical FM ${he.FM}`);
    const A = m.rotors.filter((r) => r.role !== 'cruise').reduce((a, r) => a + Math.PI * r.R * r.R, 0);
    assert.ok(Math.abs(he.diskLoadingNm2 - (m.mass * G0) / A) < 1e-9);
    // ideal induced velocity ≈ √(DL / 2ρ) for an even thrust distribution
    assert.ok(Math.abs(he.vhEff / Math.sqrt(he.diskLoadingNm2 / (2 * ctx.rho)) - 1) < 0.15, `${id}: v_h`);
    // vertical climb / descent: exact momentum relation per rotor, and the small-rate limit ΔP ≈ W·v/(2·FM)
    const one = { thrust: [80], vh: [8], FM: 0.5 };
    assert.ok(Math.abs(verticalPowerDelta(one, 2) - (80 * (1 + Math.sqrt(1 + 64) - 8)) / 0.5) < 1e-9);
    assert.ok(Math.abs(verticalPowerDelta(one, -1) - (80 * (-0.5 + Math.sqrt(0.25 + 64) - 8)) / 0.5) < 1e-9);
    const dP = verticalPowerDelta(he, 0.2), W = h.thrust.reduce((a, t) => a + Math.max(0, t), 0);
    assert.ok(Math.abs(dP / ((W * 0.2) / (2 * he.FM)) - 1) < 0.02, `${id}: small-rate limit`);
    assert.ok(verticalPowerDelta(he, 2) > 0 && verticalPowerDelta(he, -1) < 0);
  }
});

test('reference-mission energy: segment arithmetic (estimate path), flown overrides, battery margin', () => {
  const m = M('tilt-2p2'), ctx = C('tilt-2p2'), pc = PC('tilt-2p2');
  const he = hoverEfficiency(m, ctx, pc.points[0]);
  const tr = transitionEnergyEstimate(m, pc);
  const Ph = pc.pHover, Pc = pc.pCruise, R = REFERENCE_MISSION, c = m.control;
  const me = missionEnergy(m, { pHover: Ph, pCruise: Pc, cruiseV: pc.cruiseV, hoverEff: he, transition: tr, availableWh: 250 });
  const seg = Object.fromEntries(me.segments.map((s) => [s.id, s]));
  assert.deepEqual(me.segments.map((s) => s.id), ['takeoff', 'holdTakeoff', 'front', 'cruise', 'back', 'holdLanding', 'land']);
  assert.ok(Math.abs(seg.cruise.wh - (Pc * R.cruiseMin * 60) / 3600) < 1e-9, '45 min at the trimmed cruise power');
  assert.ok(Math.abs(seg.holdTakeoff.wh - (Ph * R.holdAfterTakeoffS) / 3600) < 1e-12);
  const tC = R.climbAltM / c.takeoffClimb;
  assert.ok(Math.abs(seg.takeoff.wh - (Ph * R.spinupS + (Ph + verticalPowerDelta(he, c.takeoffClimb)) * tC) / 3600) < 1e-9);
  const t1 = (R.climbAltM - R.finalDescentAltM) / c.landDescent, t2 = R.finalDescentAltM / c.landFinalDescent;
  assert.ok(Math.abs(seg.land.s - (t1 + t2)) < 1e-9 && seg.land.wh < (Ph * (t1 + t2)) / 3600, 'descent below hover power');
  assert.equal(seg.front.wh, tr.frontWh);
  assert.equal(seg.back.wh, tr.backWh);
  assert.ok(Math.abs(me.totalWh - me.segments.reduce((a, s) => a + s.wh, 0)) < 1e-9);
  assert.ok(Math.abs(me.vtolWh + me.cruiseWh - me.totalWh) < 1e-9);
  assert.equal(me.source, 'estimate');
  assert.ok(Math.abs(me.batteryMarginPct - 100 * (250 / me.totalWh - 1)) < 1e-9);
  assert.ok(Math.abs(me.cruiseWhPerKm - Pc / (3.6 * pc.cruiseV)) < 1e-12);
  // flown summary: flown take-off / holds / transitions / landing replace the estimates, cruise = flown cruise
  // (incl. the acceleration to cruise speed) + trimmed power for the rest of the 45 min
  const ph = (name, energyWh, duration, altStart = 30, altEnd = 30) => ({ name, energyWh, duration, altStart, altEnd });
  const flown = {
    finished: true, crashed: false, front: { energyWh: 2.1 }, back: { energyWh: 0.8 },
    phases: [ph('ground', 0.01, 0.5, 0, 0), ph('takeoff', 5.7, 17.4, 0.2, 29.9), ph('hover', 1.2, 4), ph('front', 2.1, 7.7), ph('cruise', 1.9, 30), ph('back', 0.8, 6.6), ph('hover', 1.3, 4.2), ph('land', 9.4, 32.3, 30.0, 0.2), ph('landed', 0.08, 1.4, 0.2, 0.2)],
  };
  const mf = missionEnergy(m, { pHover: Ph, pCruise: Pc, cruiseV: pc.cruiseV, hoverEff: he, transition: tr, flown });
  const sf = Object.fromEntries(mf.segments.map((s) => [s.id, s]));
  assert.equal(sf.takeoff.wh, 5.7); assert.equal(sf.front.wh, 2.1); assert.equal(sf.back.wh, 0.8); assert.equal(sf.land.wh, 9.4);
  assert.ok(Math.abs(sf.holdLanding.wh - ((1.3 * 3600) / 4.2) * (4 / 3600)) < 1e-12, 'hold = flown mean hover power × hold time');
  assert.ok(Math.abs(sf.cruise.wh - (1.9 + (Pc * (2700 - 30)) / 3600)) < 1e-9);
  assert.equal(mf.source, 'flown');
  assert.ok(Math.abs(mf.totalWh - (5.7 + 1.2 + 2.1 + sf.cruise.wh + 0.8 + sf.holdLanding.wh + 9.4)) < 1e-9, 'ground / landed phases excluded');
  // a crashed or unfinished mission is not used
  for (const bad of [{ ...flown, crashed: true }, { ...flown, finished: false }, { ...flown, back: null }]) assert.equal(missionEnergy(m, { pHover: Ph, pCruise: Pc, hoverEff: he, transition: tr, flown: bad }).source, 'estimate');
  // missing inputs → no number, never a guess
  assert.equal(missionEnergy(m, { pHover: Ph, pCruise: null }).totalWh, null);
  assert.equal(missionEnergy(m, { pHover: Ph, pCruise: Pc, hoverEff: he, transition: {} }).totalWh, null);
});

test('battery margin ≥ 0 ⟺ 45 min of cruise fit after the same VTOL energy (ideal pack: exact)', () => {
  const m = M('quadplane'), ctx = C('quadplane'), pc = PC('quadplane');
  const he = hoverEfficiency(m, ctx, pc.points[0]), tr = transitionEnergyEstimate(m, pc);
  const bat = idealBattery(24, 12);
  for (const Pc of [pc.pCruise, 330, 380]) {
    // endurance budget whose VTOL segments carry exactly the mission's VTOL energy (as equivalent hover time)
    const me0 = missionEnergy(m, { pHover: pc.pHover, pCruise: Pc, hoverEff: he, transition: tr });
    const e = enduranceBudget(bat, { cruiseV: 17, pHover: pc.pHover, pCruise: Pc, hoverTimeS: (me0.vtolWh * 3600) / pc.pHover, transitionEnergyWh: 0 });
    const me = missionEnergy(m, { pHover: pc.pHover, pCruise: Pc, hoverEff: he, transition: tr, availableWh: e.availableWh });
    assert.ok(Math.abs(e.availableWh - 0.8 * 24 * 12) < 1e-6, 'available = usable above the 20 % reserve');
    assert.ok(Math.abs((e.cruiseMinutes - 45) * (Pc / 60) - (e.availableWh - me.totalWh)) < 1e-3, `P_c ${Pc}: (t − 45 min)·P = E_avail − E_mission`);
    assert.equal(me.batteryMarginPct >= 0, e.cruiseMinutes >= 45);
  }
});

test('Osprey labelling: partial-conversion cruise is labelled, endurance uses airplane mode', () => {
  const pc = PC('osprey'), ctx = C('osprey');
  const conv = pc.points.filter((p) => p.mode === 'conversion');
  assert.ok(conv.length > 0, 'Osprey has conversion points');
  for (const p of conv) {
    assert.ok(Number.isFinite(p.pFw) && p.Pbus < p.pFw, `${p.V} m/s: conversion only where a cheaper partial tilt beats a FEASIBLE airplane-mode trim`);
    assert.ok(p.V >= pc.vStall - 1e-9);
  }
  for (const p of pc.points.filter((q) => q.mode === 'transition')) assert.ok(!Number.isFinite(p.pFw), `${p.V} m/s: 'transition' only without a feasible cruise-configuration trim`);
  assert.equal(pc.cruise.mode, 'fw');
  const f = fwTrim(ctx, pc.cruiseV);
  assert.ok(Math.abs(pc.pCruise - f.Pbus) < 0.01 * f.Pbus, 'pCruise = airplane-mode trim (what the controller flies)');
  assert.equal(pc.cruiseBest.mode, 'conversion');
  assert.ok(pc.cruiseBest.Pbus < pc.pCruise && Math.abs(pc.cruiseBest.savingW - (pc.pCruise - pc.cruiseBest.Pbus)) < 1e-9);
  // designs whose airplane mode is the cheapest report it as their best configuration
  assert.equal(PC('tilt-2p2').cruiseBest.mode, 'fw');
});

test('tailsitter: lean-back past vertical is searched (wind on the back), wind check reports the face', () => {
  const ctx = C('tailsitter-quad');
  // 7 m/s on the back needs ≈ 119° — the old 100° bound clipped it
  const r = trimAt(ctx, { V: 7, chi: 0, mode: 'all', airDir: '-x', theta: 100 * DEG, iterations: 16 });
  assert.ok(r.feasible && r.theta / DEG > 105 && r.airDir === '-x', `lean-back trim θ ${r.theta / DEG}`);
  // mirror image of the belly case: the lean from vertical is similar on both faces
  const b = trimAt(ctx, { V: 7, chi: 0, mode: 'all', theta: 80 * DEG, iterations: 16 });
  assert.ok(b.feasible && Math.abs((r.theta / DEG - 90) - (90 - b.theta / DEG)) < 10);
  const w = windHoverCheck(M('tailsitter-quad'), {}, { ctx });
  assert.ok(['belly', 'back'].includes(w.head.face));
  assert.equal(windHoverCheck(M('tilt-2p2'), {}, { ctx: C('tilt-2p2') }).head.face, 'nose');
  // worst-orientation margin: 0 where an orientation has no trim (weathervaning needed), else the smaller one
  assert.equal(w.worstMargin, w.head.feasible && w.side.feasible ? Math.min(w.head.thrustMargin, w.side.thrustMargin) : 0);
  const w2 = windHoverCheck(M('tilt-2p2'), {}, { ctx: C('tilt-2p2') });
  assert.ok(Math.abs(w2.worstMargin - Math.min(w2.head.thrustMargin, w2.side.thrustMargin)) < 1e-12 && w2.bestMargin >= w2.worstMargin);
});

// ------------------------------------------------------------------------------------------------ pack thermal

test('pack thermal model: lumped ODE (analytic decay and steady state), physics API used when present', () => {
  const spec = M('tilt-2p2').battery;
  const th = packThermalModel(spec, { heatCapJK: 1800, hAWK: 0.6 });
  // no current: exponential relaxation to ambient with τ = C/hA (RK4 vs analytic)
  let T = 20; const Ta = -10, dt = 5;
  for (let t = 0; t < 3600; t += dt) {
    const k1 = th.rate(T, 0, Ta), k2 = th.rate(T + 0.5 * dt * k1, 0, Ta), k3 = th.rate(T + 0.5 * dt * k2, 0, Ta), k4 = th.rate(T + dt * k3, 0, Ta);
    T += (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
  }
  assert.ok(Math.abs(T - (Ta + 30 * Math.exp(-3600 / th.tauS))) < 1e-6, `decay ${T}`);
  // heating at ambient: dT/dt = I²·(S/P)·R_cell(T, SoC)/C
  const I = 50, Rc = spec.cellR0 * BATTERY.resistanceFactor(-10) * BATTERY.socResistanceFactor(0.5);
  assert.ok(Math.abs(th.rate(-10, I, -10, 0.5) - (I * I * (spec.S / spec.P) * Rc) / 1800) < 1e-12);
  // steady state: I²R(T*) = hA (T* − T_amb) (bisection on the rate)
  let lo = -10, hi = 60;
  for (let k = 0; k < 60; k++) { const mid = 0.5 * (lo + hi); if (th.rate(mid, 20, -10) > 0) lo = mid; else hi = mid; }
  const Ts = 0.5 * (lo + hi), Rs = spec.cellR0 * BATTERY.resistanceFactor(Ts) * BATTERY.socResistanceFactor(0.5);
  assert.ok(Math.abs(400 * (spec.S / spec.P) * Rs - 0.6 * (Ts + 10)) < 1e-6);
  // feature detection: battery.js packThermal / packTempRate are used when exported
  const live = packThermalModel(spec);
  if (typeof BATTERY.packTempRate === 'function') {
    assert.match(live.source, /battery\.js/);
    assert.equal(live.rate(-5, 40, -10, 0.4), BATTERY.packTempRate(-5, 40, -10, spec, 0.4));
    assert.equal(live.heatCapJK, BATTERY.packThermal(spec).heatCapJK);
  } else assert.match(live.source, /local/);
});

test('endurance with self-heating: reduces to the isothermal estimate, and orders soaked < pre-warmed', () => {
  for (const id of ['tilt-2p2', 'osprey']) {
    const m = M(id), pc = PC(id);
    const base = { cruiseV: pc.cruiseV, pHover: pc.pHover, pCruise: pc.pCruise, transitionEnergyWh: 3 };
    const iso = enduranceEstimate(m, {}, { ...base, ctx: C(id) });
    // a pack with (practically) infinite heat capacity stays at ambient: the isothermal estimate is reproduced
    const pinned = enduranceThermal(m, {}, { ...base, thermal: { heatCapJK: 1e15, hAWK: 1 } });
    assert.ok(Math.abs(pinned.cruiseMinutes / iso.cruiseMinutes - 1) < 2e-3, `${id}: pinned ${pinned.cruiseMinutes} vs isothermal ${iso.cruiseMinutes}`);
    // with self-heating at 15 °C the pack warms and lasts longer (lower resistance at the landing cutoff)
    const th = enduranceThermal(m, {}, base);
    assert.ok(th.cruiseMinutes > iso.cruiseMinutes && th.packTempLandC > 15 && th.packTempMaxC >= th.packTempLandC - 1e-9);
    // cold corner
    // (no pHover/pCruise: the study trims the vehicle in the cold, denser air itself)
    const cold = coldEnduranceStudy(m, {}, { cruiseV: pc.cruiseV, transitionEnergyWh: 3 });
    assert.ok(cold.isothermal.cruiseMinutes < cold.soaked.cruiseMinutes, `${id}: self-heating helps a cold-soaked pack`);
    assert.ok(cold.soaked.cruiseMinutes < cold.prewarmed.cruiseMinutes, `${id}: pre-warming helps`);
    assert.ok(cold.soaked.packTempLandC > -10 && cold.soaked.packTempMinC >= -10 - 1e-9, 'a cold-soaked pack only warms');
    assert.ok(cold.prewarmed.packTempLandC < 20 && cold.prewarmed.packTempLandC > -10, 'a pre-warmed pack cools towards (self-heated) ambient');
    assert.ok(cold.soaked.cruiseMinutes < th.cruiseMinutes, 'still below the 15 °C value');
    // the powers are those of the cold, denser air
    assert.ok(cold.soaked.hoverPowerW < pc.pHover);
  }
});

// ------------------------------------------------------------------------------------------------ profiles & robustness

test('weight profiles: balanced = DEFAULT_WEIGHTS, weights sum to 1 and name existing criteria; proxy substitution', () => {
  assert.deepEqual({ ...WEIGHT_PROFILES.balanced.weights }, DEFAULT_WEIGHTS);
  for (const k of ['balanced', 'efficiency', 'robustness', 'simplicity']) {
    const p = WEIGHT_PROFILES[k];
    assert.ok(p.label && p.description, k);
    const s = Object.values(p.weights).reduce((a, x) => a + x, 0);
    assert.ok(Math.abs(s - 1) < 1e-9, `${k}: Σw ${s}`);
    for (const c of Object.keys(p.weights)) assert.ok(CRITERIA[c], `${k}: unknown criterion ${c}`);
  }
  assert.ok(Object.isFrozen(WEIGHT_PROFILES.efficiency.weights));
  const e = WEIGHT_PROFILES.efficiency.weights;
  assert.ok(e.missionEnergy > 0.5 * Object.values(e).reduce((a, x) => a + x, 0) - 1e-9, 'mission energy dominant');
  // quick study (no gust missions): the gust-hold weight goes to the steady-wind margin
  const rs = [R('a', { gustHoldErrM: undefined, windMarginWorst: 0.3 }), R('b', { gustHoldErrM: undefined, windMarginWorst: 0.1 })];
  const s1 = scoreDesigns(rs, { gustHold: 0.35, mass: 0.65 });
  const s2 = scoreDesigns(rs, { windMargin: 0.35, mass: 0.65 });
  assert.deepEqual(s1[0].substituted, [{ from: 'gustHold', to: 'windMargin', weight: 0.35 }]);
  for (const x of s1) assert.ok(Math.abs(x.score - s2.find((y) => y.id === x.id).score) < 1e-9);
  // with flown gust data the criterion is used directly
  const s3 = scoreDesigns([R('a', { windMarginWorst: 0.3 }), R('b', { windMarginWorst: 0.1 })], { gustHold: 1 });
  assert.deepEqual(s3[0].substituted, []);
  const { w } = effectiveWeights({ gustHold: 1, transport: 0 }, criterionScores(rs).info);
  assert.deepEqual(w, { windMargin: 1 });
  // new criteria normalise on their requirement scales
  assert.equal(normaliseCriterion(CRITERIA.twMargin, 1.3), 0);
  assert.equal(normaliseCriterion(CRITERIA.twMargin, 1.8), 1);
  assert.equal(normaliseCriterion(CRITERIA.windMargin, 0.2), 0.5);
  assert.equal(normaliseCriterion(CRITERIA.enduranceCold, 45), 0);
  assert.ok(Math.abs(normaliseCriterion(CRITERIA.missionEnergy, 220, 200) - 200 / 220) < 1e-12);
});

test('cold-weather and gust hard-fail policy (SKY3-008 / 009) and requirement grading agree', () => {
  assert.deepEqual(hardFailures({ enduranceColdWarmMin: 44, enduranceColdMin: 38 }).map((h) => h.id), ['SKY3-008'], 'pre-warmed < 45 min → fail');
  assert.deepEqual(hardFailures({ enduranceColdWarmMin: 50, enduranceColdMin: 40 }), [], 'only cold-soaked < 45 → not a hard fail');
  assert.deepEqual(hardFailures({ twBalancedWorst: 1.25 }).map((h) => h.id), ['SKY3-008']);
  assert.deepEqual(hardFailures({ gustHoldErrM: 35.9, gustOk: true, gustHoldWorstDirDeg: 0 }).map((h) => h.id), ['SKY3-009']);
  const m = M('tilt-2p2');
  const st = (metrics) => checkRequirements(m, metrics, null).find((x) => x.id === 'SKY3-008');
  assert.equal(st({ enduranceColdMin: 40, enduranceColdWarmMin: 44 }).status, 'fail');
  const w = st({ enduranceColdMin: 40, enduranceColdWarmMin: 50 });
  assert.equal(w.status, 'warn');
  assert.match(w.note, /heated box/);
  assert.equal(st({ enduranceColdMin: 50, enduranceColdWarmMin: 55 }).status, 'pass');
  assert.equal(st({ enduranceColdMin: 50, enduranceColdWarmMin: 55, packTempHotMaxC: 63 }).status, 'warn', 'pack over 60 °C at 40 °C ambient');
  const r1 = checkRequirements(m, { enduranceMin: 60, missionEnergyWh: 190, batteryMarginPct: 40, missionEnergySource: 'flown' }, null).find((x) => x.id === 'SKY3-001');
  assert.match(r1.note, /190 Wh/);
  // the worse gust direction is graded
  const g = gustMetrics([{ dir: 90, s: { crashed: false, gustHold: { maxM: 0.3, rmsM: 0.1 } } }, { dir: 0, s: { crashed: false, gustHold: { maxM: 35.9, rmsM: 12 } } }]);
  assert.deepEqual([g.gustHoldSideM, g.gustHoldHeadM, g.gustHoldErrM, g.gustHoldWorstDirDeg, g.gustHoldRmsM, g.gustOk], [0.3, 35.9, 35.9, 0, 12, true]);
  assert.equal(checkRequirements(m, g, null).find((x) => x.id === 'SKY3-009b').status, 'fail');
  assert.equal(gustMetrics([{ dir: 90, s: { crashed: true, gustHold: null } }, { dir: 0, s: { crashed: false, gustHold: { maxM: 0.2 } } }]).gustOk, false);
  assert.equal(gustMetrics([{ dir: 90, s: { crashed: false, gustHold: null } }]).gustHoldErrM, null);
});

test('multi-seed gust metrics: the seed mean is scored, the worst run is graded and hard-failed', () => {
  // Osprey-like spread over the four validation seeds (one realisation ranked on luck: 3.07 m vs 0.72–1.05 m)
  const run = (dir, seed, maxM) => ({ dir, seed, s: { crashed: false, gustHold: { maxM, rmsM: maxM / 3 } } });
  const side = [3.07, 1.05, 0.78, 0.72], head = [0.43, 0.34, 0.45, 0.46];
  const g = gustMetrics(GUST_SEEDS.flatMap((K, i) => [run(90, K, side[i]), run(0, K, head[i])]));
  const mean = (a) => a.reduce((u, v) => u + v, 0) / a.length;
  assert.ok(Math.abs(g.gustHoldSideM - mean(side)) < 1e-12 && Math.abs(g.gustHoldHeadM - mean(head)) < 1e-12);
  assert.equal(g.gustHoldSideMaxM, 3.07); assert.equal(g.gustHoldHeadMaxM, 0.46);
  assert.ok(Math.abs(g.gustHoldErrM - mean(side)) < 1e-12, 'scored: worse direction of the seed means');
  assert.equal(g.gustHoldWorstDirDeg, 90); assert.equal(g.gustHoldMaxM, 3.07); assert.equal(g.gustSeeds, 4); assert.equal(g.gustOk, true);
  assert.ok(Math.abs(g.gustHoldRmsM - mean(side) / 3) < 1e-12);
  const m = M('osprey');
  const r = checkRequirements(m, g, null).find((x) => x.id === 'SKY3-009b');
  assert.equal(r.status, 'warn', 'graded on the worst run (3.07 m), not on the 1.4 m mean');
  assert.match(r.value, /worst of 4 seeds/);
  assert.ok(Math.abs(normaliseCriterion(CRITERIA.gustHold, g.gustHoldErrM) - Math.log(4 / mean(side)) / Math.log(16)) < 1e-12, 'score on the mean');
  assert.deepEqual(hardFailures(g), []);
  const bad = gustMetrics([run(90, 0, 0.5), run(90, 5, 4.6), run(0, 0, 0.3), run(0, 5, 0.4)]);
  assert.ok(bad.gustHoldErrM < 4);
  assert.deepEqual(hardFailures(bad).map((h) => [h.id, h.metric, h.value]), [['SKY3-009', 'gustHoldMaxM', 4.6]], 'one run > 4 m is a hard fail');
  // the graded figure is the worst KNOWN run: a single flown mission (gustHoldErrM only, as the UI sets it) counts too
  assert.equal(gustHoldWorst({ gustHoldErrM: 5 }), 5);
  assert.equal(gustHoldWorst({ gustHoldErrM: 0.4, gustHoldMaxM: 2.35 }), 2.35);
  assert.equal(checkRequirements(M('tailsitter-quad'), { gustHoldErrM: 0.4, gustHoldMaxM: 2.35, gustOk: true }, null).find((x) => x.id === 'SKY3-009b').status, 'warn');
  assert.equal(gustHoldWorst({}), null);
  // one run per direction: mean = max = the run (unchanged single-seed behaviour)
  const one = gustMetrics([run(90, 0, 0.6), run(0, 0, 0.2)]);
  assert.deepEqual([one.gustHoldErrM, one.gustHoldMaxM, one.gustHoldSideMaxM, one.gustSeeds], [0.6, 0.6, 0.6, 1]);
});

test('flown transition energy is booked to steady cruise speed (acceleration flown in the first cruise phase)', () => {
  const ph = (name, energyWh, duration) => ({ name, energyWh, duration });
  const s = { front: { energyWh: 2.0 }, back: { energyWh: 0.7 }, phases: [ph('takeoff', 5.6, 17), ph('hover', 1.3, 4.5), ph('front', 2.0, 6), ph('cruise', 2.0, 30), ph('back', 0.7, 7), ph('hover', 1.2, 4), ph('land', 9.3, 32)] };
  const t = flownTransitionEnergy(s, 220);
  assert.ok(Math.abs(t.accelWh - (2.0 - (220 * 30) / 3600)) < 1e-12);
  assert.ok(Math.abs(t.totalWh - (2.0 + 0.7 + t.accelWh)) < 1e-12);
  assert.deepEqual([t.frontWh, t.backWh], [2.0, 0.7]);
  // no cruise phase / no trim power: the phases alone; no back transition: no total
  assert.equal(flownTransitionEnergy({ ...s, phases: [] }, 220).totalWh, 2.7);
  assert.equal(flownTransitionEnergy(s, null).accelWh, null);
  assert.equal(flownTransitionEnergy({ ...s, back: null }, 220).totalWh, null);
  // the reference-mission energy is unaffected (it adds every flown phase): same total with either booking
  const m = M('tilt-2p2'), pc = PC('tilt-2p2');
  const me = missionEnergy(m, { pHover: pc.pHover, pCruise: 220, hoverEff: hoverEfficiency(m, C('tilt-2p2'), pc.points[0]), transition: transitionEnergyEstimate(m, pc), flown: { ...s, finished: true, crashed: false } });
  const seg = Object.fromEntries(me.segments.map((x) => [x.id, x.wh]));
  assert.ok(Math.abs(seg.front + seg.back + seg.cruise - (t.totalWh + (220 * 2700) / 3600)) < 1e-9, 'front + back + 45 min cruise = booked transition energy + steady cruise');
});

test('efficiency attribution: rank 1 vs the lowest-energy design in break-even hover time and transitions', () => {
  const mk = (id, missionEnergyWh, hoverPowerW, transitionEnergyWh, enduranceMin, extra = {}) => ({ id, name: id, metrics: { missionEnergyWh, hoverPowerW, transitionEnergyWh, enduranceMin, ...extra } });
  // light, cheap-hovering A vs B with 4 % less mission energy (the tailsitter / tilt-2p2 pattern)
  const rs = [mk('A', 192, 958, 2.4, 64.8), mk('B', 184, 1094, 2.9, 67.2)];
  const sc = scoreDesigns(rs, WEIGHT_PROFILES.efficiency.weights);
  assert.equal(sc[0].id, 'A', 'double-counted hover / transition criteria outweigh the 4 % energy difference');
  const e = efficiencyAttribution(rs, sc);
  assert.equal(e.top, 'A'); assert.equal(e.lowestEnergy, 'B'); assert.equal(e.same, false);
  assert.ok(Math.abs(e.breakEvenHoverS - (8 * 3600) / 136) < 1e-9 && Math.abs(e.breakEvenTransitionPairs - 8 / 0.5) < 1e-9);
  assert.ok(Math.abs(e.energyGapPct - (100 * 8) / 184) < 1e-12);
  const sumDiff = Object.values(e.contributionDiff).reduce((a, v) => a + v, 0);
  assert.ok(Math.abs(sumDiff - (e.topScore - e.lowestEnergyScore)) < 1e-9, 'contributions add up to the score difference');
  assert.ok(e.contributionDiff.missionEnergy < 0 && e.contributionDiff.hoverPower > 0 && e.contributionDiff.transitionEnergy > 0);
  // the lowest-energy design is taken among the feasible ones; same = true when rank 1 is it
  const rs2 = [mk('A', 192, 958, 2.4, 64.8), mk('B', 184, 1094, 2.9, 67.2, { tw: 1.6 })];
  const e2 = efficiencyAttribution(rs2, scoreDesigns(rs2, WEIGHT_PROFILES.efficiency.weights));
  assert.equal(e2.lowestEnergy, 'A'); assert.equal(e2.same, true);
  assert.equal(efficiencyAttribution(rs.slice(0, 1), sc), null);
});

test('battery sensitivity case works for a pack spec without cellAh (chemistry default) — no NaN endurance', () => {
  const m0 = { enduranceMin: 60 };
  const basis = { tempC: 15, avionicsW: 30, hoverTimeS: 90, reserveFrac: 0.2, transitionWh: 3, missionSegments: [{ id: 'cruise', wh: 160, s: 2700 }, { id: 'takeoff', wh: 6, s: 17 }],
    hover: { Pbus: 1100, idealW: 560, FM: 0.52 }, cruise: { V: 17, Pbus: 220, propPowerW: 120, D0N: 4 } };
  const spec = { chemistry: 'liion', S: 6, P: 4, cellR0: 0.015, cellMass: 0.07, cutoffPerCell: 3, maxCellA: 45 };
  const a = perturbMetrics(m0, { ...basis, batterySpec: spec }, { kind: 'battery', f: 0.1 });
  const b = perturbMetrics(m0, { ...basis, batterySpec: { ...spec, cellAh: BATTERY.CHEMISTRY.liion.cellAh } }, { kind: 'battery', f: 0.1 });
  assert.ok(Number.isFinite(a.enduranceMin) && a.enduranceMin > 0 && Math.abs(a.enduranceMin - b.enduranceMin) < 1e-9);
});

test('SKY3-008 moment-balanced T/W: worst of field and both corners (as the hard-fail check)', () => {
  const m = M('tilt-2p2');
  const st = (x) => checkRequirements(m, x, null).find((r) => r.id === 'SKY3-008').status;
  // field T/W is the lowest: 1.25 × 1.7 / 1.7 = 1.25 < 1.3 → fail (the corners alone would give 1.25 × 1.9 / 1.7 = 1.40)
  assert.equal(st({ twCold: 1.9, twHot: 1.95, tw: 1.7, twBalanced: 1.25 }), 'fail');
  assert.deepEqual(hardFailures({ twBalancedWorst: (1.25 * 1.7) / 1.7 }).map((h) => h.id), ['SKY3-008']);
  // the trade study's twBalancedWorst is used when present
  assert.equal(st({ twCold: 1.9, twHot: 1.95, tw: 1.9, twBalanced: 1.6, twBalancedWorst: 1.2 }), 'fail');
  assert.equal(st({ twCold: 1.9, twHot: 1.95, tw: 1.9, twBalanced: 1.6, twBalancedWorst: 1.6 }), 'pass');
});

test('Dirichlet sampler: moments of the uniform simplex and of a concentrated profile', () => {
  const rng = createRng(7);
  const N = 20000;
  for (const alpha of [{ a: 1, b: 1, c: 1, d: 1 }, { a: 20, b: 8, c: 6, d: 6 }, { a: 0.4, b: 0.6, c: 2 }]) {
    const a0 = Object.values(alpha).reduce((x, y) => x + y, 0);
    const sum = {}, sq = {};
    for (let i = 0; i < N; i++) {
      const w = dirichletSample(rng, alpha);
      const tot = Object.values(w).reduce((x, y) => x + y, 0);
      assert.ok(Math.abs(tot - 1) < 1e-12 && Object.values(w).every((x) => x >= 0));
      for (const k of Object.keys(alpha)) { sum[k] = (sum[k] || 0) + w[k]; sq[k] = (sq[k] || 0) + w[k] * w[k]; }
    }
    for (const [k, a] of Object.entries(alpha)) {
      const mean = sum[k] / N, v = sq[k] / N - mean * mean;
      const em = a / a0, ev = (a * (a0 - a)) / (a0 * a0 * (a0 + 1));
      assert.ok(Math.abs(mean - em) < 4 * Math.sqrt(ev / N) + 1e-3, `${JSON.stringify(alpha)} ${k}: mean ${mean} vs ${em}`);
      assert.ok(Math.abs(v / ev - 1) < 0.08, `${k}: var ${v} vs ${ev}`);
    }
  }
});

test('rank robustness: dominance gives certainty, symmetry gives a coin flip, hard fails never win in rank mode', () => {
  const base = { enduranceMin: 60, hoverPowerW: 1100, transitionEnergyWh: 3, gustHoldErrM: 1, complexityIndex: 8, mtow: 8, transportScore: 1, transportOk: true, tw: 1.9, missionEnergyWh: 200, enduranceColdMin: 50, windMarginWorst: 0.2, twBalancedWorst: 1.5 };
  const better = Object.fromEntries(Object.entries(base).map(([k, v]) => [k, k === 'transportScore' || k === 'transportOk' ? v : CRITERIA[Object.keys(CRITERIA).find((c) => CRITERIA[c].key === k)]?.better === 'high' ? v * 1.1 : v * 0.9]));
  const dom = [{ id: 'top', name: 'top', metrics: better }, { id: 'x', name: 'x', metrics: base }, { id: 'y', name: 'y', metrics: { ...base, mtow: 9 } }];
  const rr = rankRobustness(dom, { samples: 300, seed: 3 });
  for (const sc of rr.schemes) {
    assert.equal(sc.modes.rank.pFirst.top, 1, `${sc.id}`);
    const sf = Object.values(sc.modes.rank.pFirst).reduce((a, x) => a + x, 0), s3 = Object.values(sc.modes.rank.pTop3).reduce((a, x) => a + x, 0);
    assert.ok(Math.abs(sf - 1) < 1e-12 && Math.abs(s3 - 3) < 1e-12);
    assert.equal(sc.modes.rank.meanRank.top, 1);
  }
  // two designs, each best on one of two criteria by the same ratio: uniform weights → P(first) ≈ 0.5
  const sym = [{ id: 'A', name: 'A', metrics: { hoverPowerW: 1000, mtow: 9 } }, { id: 'B', name: 'B', metrics: { hoverPowerW: 1125, mtow: 8 } }];
  const r2 = rankRobustness(sym, { samples: 6000, seed: 5, profiles: { p: { label: 'p', weights: { hoverPower: 0.5, mass: 0.5 } } } });
  const u = r2.schemes.find((s) => s.id === 'uniform');
  assert.ok(Math.abs(u.modes.rank.pFirst.A - 0.5) < 0.03, `P(A first) ${u.modes.rank.pFirst.A}`);
  // an infeasible design (T/W < 1.8) that wins on score never ranks first in 'rank' mode
  const hf = [{ id: 'fast', name: 'fast', metrics: { ...better, tw: 1.7 } }, { id: 'ok', name: 'ok', metrics: base }];
  const r3 = rankRobustness(hf, { samples: 200 });
  for (const sc of r3.schemes) { assert.equal(sc.modes.rank.pFirst.fast, 0); assert.equal(sc.modes.ignore.pFirst.fast, 1); }
  assert.equal(r3.feasible.fast, false);
  assert.equal(kendallTau(['a', 'b', 'c'], ['a', 'b', 'c']), 1);
  assert.equal(kendallTau(['a', 'b', 'c'], ['c', 'b', 'a']), -1);
});

test('sensitivity: perturbations are first-order exact and the baseline is reproduced', () => {
  clearEvaluationCache();
  const rs = ['tilt-2p2', 'quadplane', 'osprey'].map((id) => evaluatePreset(getPreset(id), {}, { quick: true }));
  for (const r of rs) {
    const b = r.basis, m0 = r.metrics;
    const same = perturbMetrics(m0, b, {});
    assert.ok(Math.abs(same.enduranceMin - m0.enduranceMin) < 1e-9 && Math.abs(same.missionEnergyWh - m0.missionEnergyWh) < 1e-9 && Math.abs(same.batteryMarginPct - m0.batteryMarginPct) < 1e-9, `${r.id}: baseline reproduced`);
    const eta = b.cruise.propPowerW / (b.cruise.Pbus - b.avionicsW);
    const cd = perturbMetrics(m0, b, { kind: 'cd0', f: 0.15 });
    assert.ok(Math.abs(cd.cruisePowerW - m0.cruisePowerW - (0.15 * b.cruise.D0N * b.cruise.V) / eta) < 1e-9);
    assert.ok(Math.abs(cd.missionEnergyWh - m0.missionEnergyWh - ((cd.cruisePowerW - m0.cruisePowerW) * 2700) / 3600) < 1e-9);
    assert.ok(cd.enduranceMin < m0.enduranceMin);
    const bt = perturbMetrics(m0, b, { kind: 'battery', f: 0.1 });
    assert.equal(bt.missionEnergyWh, m0.missionEnergyWh);
    assert.ok(bt.enduranceMin > m0.enduranceMin && bt.batteryMarginPct > m0.batteryMarginPct);
    const ht = perturbMetrics(m0, b, { kind: 'hotel', dW: 15 });
    const dur = b.missionSegments.reduce((a, s) => a + s.s, 0);
    assert.ok(Math.abs(ht.missionEnergyWh - m0.missionEnergyWh - (15 * dur) / 3600) < 1e-9, 'hotel power × mission duration');
    const fm = perturbMetrics(m0, b, { kind: 'fm', d: 0.05 });
    assert.ok(Math.abs(fm.hoverPowerW - (b.avionicsW + b.hover.idealW / (b.hover.FM + 0.05))) < 1e-9 && fm.hoverPowerW < m0.hoverPowerW);
    const et = perturbMetrics(m0, b, { kind: 'etaCruise', d: -0.05 });
    assert.ok(Math.abs(et.cruisePowerW - (b.avionicsW + b.cruise.propPowerW / (eta - 0.05))) < 1e-9);
  }
  const ss = sensitivityStudy(rs);
  assert.deepEqual(ss.cases.map((c) => c.id), SENSITIVITY_CASES.map((c) => c.id));
  for (const c of ss.cases) {
    assert.equal(c.changed, c.order.join() !== ss.baseline.order.join());
    assert.ok(c.tau >= -1 && c.tau <= 1);
    assert.equal(Object.keys(c.ranks).length, rs.length);
  }
  // a no-op case leaves the order unchanged
  const noop = sensitivityStudy(rs, { cases: [{ id: 'noop', label: 'noop', kind: 'none' }] });
  assert.equal(noop.cases[0].changed, false);
  assert.equal(noop.cases[0].tau, 1);
  // deepFreeze leaves typed arrays alone
  const o = deepFreeze({ a: new Float64Array(2), b: { c: [1] } });
  assert.ok(Object.isFrozen(o.b.c) && !Object.isFrozen(o.a));
});

// ------------------------------------------------------------------------------------------------ report script

test('scripts/trade-study.js: study assembly and report are plain data, consistent with the scoring', async () => {
  const ts = await import('../scripts/trade-study.js');
  const ids = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
  const results = ids.map((id) => {
    const r = evaluatePreset(getPreset(id), {}, { quick: true });
    const cps = ts.coldPackSensitivity(M(id), r);
    // hA × 1 reproduces the evaluated cold study; weaker cooling keeps the self-heated pack warmer → longer endurance
    assert.deepEqual(cps.cases.map((c) => c.hAFactor), ts.HA_FACTORS);
    assert.ok(Math.abs(cps.cases[0].soakedMin - r.metrics.enduranceColdMin) < 0.05 && Math.abs(cps.cases[0].prewarmedMin - r.metrics.enduranceColdWarmMin) < 0.05, `${id}: hA×1 ${cps.cases[0].soakedMin} vs ${r.metrics.enduranceColdMin}`);
    for (let i = 1; i < cps.cases.length; i++) {
      assert.ok(cps.cases[i].soakedMin > cps.cases[i - 1].soakedMin && cps.cases[i].prewarmedMin > cps.cases[i - 1].prewarmedMin, `${id}: hA×${cps.cases[i].hAFactor}`);
      assert.ok(cps.cases[i].soakedMin < cps.cases[i].prewarmedMin);
    }
    return ts.slimResult(r, checkRequirements(M(id), r.metrics, r.mission), { coldSensitivity: cps });
  });
  const study = ts.assembleStudy(results, { quick: true, samples: 300 });
  // JSON-safe (no NaN / Infinity / typed arrays) and round-trips unchanged
  assert.deepEqual(JSON.parse(JSON.stringify(study)), study);
  assert.deepEqual(study.designs.map((d) => d.id), ids);
  for (const d of study.designs) {
    assert.deepEqual(d.hardFails, hardFailures(d.metrics));
    assert.ok(d.requirements.some((q) => q.id === 'SKY3-001'));
    assert.ok(d.basis && d.missionEnergy.segments.length === 7);
  }
  // per-profile scores equal a direct scoreDesigns call
  for (const k of Object.keys(WEIGHT_PROFILES)) {
    const direct = scoreDesigns(results, WEIGHT_PROFILES[k].weights);
    assert.deepEqual(study.scores[k].rank.map((x) => [x.id, x.score]), direct.map((x) => [x.id, x.score]));
  }
  assert.equal(study.rankRobustness.samples, 300);
  for (const sc of study.rankRobustness.schemes) {
    const s = Object.values(sc.modes.rank.pFirst).reduce((a, p) => a + p, 0);
    assert.ok(Math.abs(s - 1) < 1e-9, `${sc.id}: ΣP(#1) = ${s}`);
  }
  // the factual summary names the lowest-mission-energy design
  const lo = study.designs.reduce((a, d) => (d.metrics.missionEnergyWh < a.metrics.missionEnergyWh ? d : a));
  assert.match(study.summary[0], new RegExp(`lowest ${lo.id} `));
  // efficiency attribution = efficiencyAttribution on the efficiency ranking, rendered in the report
  assert.deepEqual(study.efficiencyAttribution, JSON.parse(JSON.stringify(efficiencyAttribution(study.designs, study.scores.efficiency.rank))));
  // validation cross-reference (docs/validation/robustness-seeds.json, when present): pass counts per preset
  const val = ts.loadValidationSummary(ids);
  if (val) {
    for (const id of ids) if (val.rows[id]) for (const k of ['wind0', 'wind90', 'wind180', 'wind', 'all']) assert.ok(val.rows[id][k][0] <= val.rows[id][k][1]);
    const mdv = ts.buildMarkdown(ts.assembleStudy(results, { quick: true, samples: 100, validation: val }));
    assert.ok(mdv.includes('## Cross-reference: closed-loop validation sweep (not scored)'));
  }
  assert.equal(ts.loadValidationSummary(ids, '/nonexistent/robustness-seeds.json'), null);
  const md = ts.buildMarkdown(study);
  assert.ok(md.includes('Cold corner (−10 °C) vs pack cooling'));
  assert.ok(md.includes(study.efficiencyAttribution.same ? 'is also the lowest-energy feasible design' : '**Efficiency profile vs energy.**'));
  for (const h of ['## Summary (factual)', '## Power efficiency', '## Requirement compliance', '## Scores and ranks per weight profile', '## Rank robustness', '## Sensitivity']) assert.ok(md.includes(h), h);
  for (const id of ids) assert.ok(md.includes(`| ${id} |`), id);
  assert.ok(!/NaN|undefined|Infinity/.test(md), 'no unformatted numbers in the report');
});
