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
  vtolCandidateSpecs, pitchScanTrim, evaluateTrim,
} from '../src/analysis/trim.js';
import {
  powerCurve, enduranceEstimate, enduranceStudy, staticThrustToWeight, transitionEnergyEstimate, windHoverCheck, transitionCorridor,
  enduranceBudget, hoverEfficiency, verticalPowerDelta, missionEnergy, REFERENCE_MISSION, packThermalModel, enduranceThermal, coldEnduranceStudy,
  TRANSITION_BUMP_TOL, conversionCruiseStudy, nacelleOrientedModel, trimEnergyBreakdown,
} from '../src/analysis/performance.js';
import {
  scoreDesigns, DEFAULT_WEIGHTS, CRITERIA, evaluatePreset, hardFailures, normaliseCriterion, clearEvaluationCache,
  WEIGHT_PROFILES, effectiveWeights, criterionScores, rankRobustness, dirichletSample, kendallTau, perturbMetrics, sensitivityStudy,
  SENSITIVITY_CASES, gustMetrics, deepFreeze, gustHoldWorst, GUST_SEEDS, flownTransitionEnergy, efficiencyAttribution,
  efficiencyExposure, windTransitionRobustness, conversionCruiseVariant, propMatchingCheck,
  conversionFlightApplies, MISSION_SENSORS, CONVERSION_FLOWN_CRUISE_S,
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
      // a tailsitter / sideways family has no nacelle fraction (χ ≡ 0): its configuration family is the pitch-attitude band
      // (trim.js keys ts<θ> / sd<θ>, ± 12° each), so a family change with a pitch jump of at least one half band is its
      // branch switch (G14: the robust trim finds the wing-borne ts6 branch at 13 m/s, 0.99·V_s, where it used to miss it)
      const famSwitch = /^(ts|sd)/.test(g[i].key ?? '') && g[i].key !== g[i - 1].key && Math.abs(g[i].thetaDeg - g[i - 1].thetaDeg) >= 12;
      const branchSwitch = g[i].mode !== g[i - 1].mode || Math.abs((g[i].chi ?? 0) - (g[i - 1].chi ?? 0)) >= 0.5 || famSwitch;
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
  // bus voltage = the simultaneous pack/load root at the conserved charge drawn (physics audit F01/F19: OCV from the
  // electrochemical SoC of usedAh = (1 − soc)·C_del(T), R at the pack temperature and the deliverable SoC)
  assert.ok(Math.abs(r.usedAh - 0.5 * bat.capacityAhAt(r.packTempC)) < 1e-12 && r.limit === null && r.shedK === 1);
  assert.ok(Math.abs(r.Vbus - (bat.ocvQ(r.usedAh) - r.Ibus * bat.packRQ(r.usedAh, r.packTempC))) < 2e-3, 'bus voltage fixed point');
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

test('gust metrics: the CONTROLLER hold error (nav estimate) is scored, the TRUE drift is graded', () => {
  // true = controller error + a GNSS/EKF drift common to all designs; the score must follow the controller error
  const run = (dir, seed, ctrl, drift) => ({ dir, seed, s: { crashed: false, gustHold: { maxM: ctrl + drift, rmsM: (ctrl + drift) / 3, ctrlMaxM: ctrl, ctrlRmsM: ctrl / 3 } } });
  const g = gustMetrics([run(90, 0, 0.30, 0.45), run(90, 5, 0.40, 0.40), run(0, 0, 0.20, 0.50), run(0, 5, 0.60, 0.10)]);
  assert.ok(Math.abs(g.gustHoldCtrlSideM - 0.35) < 1e-12 && Math.abs(g.gustHoldCtrlHeadM - 0.40) < 1e-12);
  assert.ok(Math.abs(g.gustHoldErrM - 0.40) < 1e-12, 'scored: worse direction of the controller seed means (head-on)');
  assert.equal(g.gustHoldWorstDirDeg, 0);
  assert.ok(Math.abs(g.gustHoldSideM - 0.775) < 1e-12 && Math.abs(g.gustHoldTrueErrM - 0.775) < 1e-12, 'true seed means reported (side is worse)');
  assert.ok(Math.abs(g.gustHoldMaxM - 0.80) < 1e-12, 'graded: worst TRUE run');
  assert.ok(Math.abs(g.gustHoldCtrlMaxM - 0.60) < 1e-12);
  const r = checkRequirements(M('quadplane'), g, null).find((x) => x.id === 'SKY3-009b');
  assert.equal(r.status, 'pass'); assert.match(r.value, /controller hold error/);
  // summaries without ctrlMaxM (older runs / ideal profile) fall back to the true error
  const old = gustMetrics([{ dir: 90, s: { crashed: false, gustHold: { maxM: 0.7, rmsM: 0.2 } } }]);
  assert.equal(old.gustHoldErrM, 0.7);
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

test('efficiency profile = mission energy + cold endurance (no double counting); attribution and exposure arithmetic', () => {
  const mk = (id, missionEnergyWh, hoverPowerW, transitionEnergyWh, enduranceMin, extra = {}) => ({ id, name: id, metrics: { missionEnergyWh, hoverPowerW, transitionEnergyWh, enduranceMin, ...extra } });
  assert.deepEqual({ ...WEIGHT_PROFILES.efficiency.weights }, { missionEnergy: 0.75, enduranceCold: 0.25 }, 'lead decision: hover / transition are inside the mission energy');
  // light, cheap-hovering A vs B with 4 % less mission energy (the tailsitter / tilt-2p2 pattern): the efficiency
  // profile now ranks the lower-energy design first (the old profile, scoring hover and transition again, did not)
  const rs = [mk('A', 192, 958, 2.4, 64.8), mk('B', 184, 1094, 2.9, 67.2)];
  const sc = scoreDesigns(rs, WEIGHT_PROFILES.efficiency.weights);
  assert.equal(sc[0].id, 'B');
  const e0 = efficiencyAttribution(rs, sc);
  assert.equal(e0.same, true); assert.equal(e0.top, 'B');
  // attribution under weights that DO double count (the old profile, explicit): break-evens and contributions
  const old = { missionEnergy: 0.5, endurance: 0.2, hoverPower: 0.15, transitionEnergy: 0.15 };
  const sco = scoreDesigns(rs, old);
  assert.equal(sco[0].id, 'A', 'double-counted hover / transition criteria outweigh the 4 % energy difference');
  const e = efficiencyAttribution(rs, sco);
  assert.equal(e.top, 'A'); assert.equal(e.lowestEnergy, 'B'); assert.equal(e.same, false);
  assert.ok(Math.abs(e.breakEvenHoverS - (8 * 3600) / 136) < 1e-9 && Math.abs(e.breakEvenTransitionPairs - 8 / 0.5) < 1e-9);
  assert.ok(Math.abs(e.energyGapPct - (100 * 8) / 184) < 1e-12);
  const sumDiff = Object.values(e.contributionDiff).reduce((a, v) => a + v, 0);
  assert.ok(Math.abs(sumDiff - (e.topScore - e.lowestEnergyScore)) < 1e-9, 'contributions add up to the score difference');
  assert.ok(e.contributionDiff.missionEnergy < 0 && e.contributionDiff.hoverPower > 0 && e.contributionDiff.transitionEnergy > 0);
  // the lowest-energy design is taken among the feasible ones; same = true when rank 1 is it
  const rs2 = [mk('A', 192, 958, 2.4, 64.8), mk('B', 184, 1094, 2.9, 67.2, { tw: 1.6 })];
  const e2 = efficiencyAttribution(rs2, scoreDesigns(rs2, old));
  assert.equal(e2.lowestEnergy, 'A'); assert.equal(e2.same, true);
  assert.equal(efficiencyAttribution(rs.slice(0, 1), sc), null);
  // exposure (unscored): E + P_hover·h/60 and E + n·E_tr, break-even only where the higher-energy design is cheaper
  const rs3 = [...rs, mk('C', 200, 1200, 3.5, 60)];
  const x = efficiencyExposure(rs3);
  assert.deepEqual(x.designs.map((d) => d.id), ['B', 'A', 'C']);
  assert.deepEqual(x.top, ['B', 'A', 'C']);
  for (const d of x.designs) {
    x.hoverMin.forEach((h, i) => assert.ok(Math.abs(d.vsHoverWh[i] - (d.missionEnergyWh + (d.hoverPowerW * h) / 60)) < 1e-12));
    x.transitionPairs.forEach((n, i) => assert.ok(Math.abs(d.vsTransitionsWh[i] - (d.missionEnergyWh + n * d.transitionEnergyWh)) < 1e-12));
  }
  const ab = x.pairs.find((p) => p.low === 'B' && p.high === 'A');
  assert.ok(Math.abs(ab.energyGapWh - 8) < 1e-12 && Math.abs(ab.breakEvenHoverMin - (60 * 8) / 136) < 1e-9 && Math.abs(ab.breakEvenTransitionPairs - 16) < 1e-9);
  const bc = x.pairs.find((p) => p.low === 'B' && p.high === 'C');
  assert.equal(bc.breakEvenHoverMin, null, 'C hovers at higher power: never catches up on hover');
  assert.equal(bc.breakEvenTransitionPairs, null);
  // at the break-even the two energies are equal
  const EA = 192 + (958 * ab.breakEvenHoverMin) / 60, EB = 184 + (1094 * ab.breakEvenHoverMin) / 60;
  assert.ok(Math.abs(EA - EB) < 1e-9);
  // hard-failed designs are kept in the table but not among the break-even pairs
  const x2 = efficiencyExposure([...rs, mk('D', 150, 500, 1, 70, { tw: 1.2 })]);
  assert.equal(x2.designs[0].id, 'D'); assert.equal(x2.designs[0].feasible, false);
  assert.ok(!x2.top.includes('D'));
  assert.equal(efficiencyExposure(rs.slice(0, 1)), null);
});

test('transitionRobustness: pass fraction of the wind-transition runs, complete only when every design has runs', () => {
  const runs = [
    ...[0, 1, 2].flatMap((sd) => ['wind0', 'wind90', 'wind180'].map((c) => ({ preset: 'a', case: c, seed: sd, pass: !(c === 'wind90' && sd === 1) }))),
    ...['wind0', 'wind90', 'wind180', 'gust'].map((c) => ({ preset: 'b', case: c, seed: 0, pass: c !== 'wind180' })),
    { preset: 'b', case: 'calm', seed: 0, pass: false },
    { preset: 'c', case: 'gust', seed: 0, pass: true },
  ];
  const r = windTransitionRobustness(runs, ['a', 'b']);
  assert.deepEqual(r.rows.a, { passed: 8, n: 9, fraction: 8 / 9 });
  assert.deepEqual(r.rows.b, { passed: 2, n: 3, fraction: 2 / 3 }, 'only the steady-wind transition cases count');
  assert.equal(r.complete, true);
  const r2 = windTransitionRobustness(runs, ['a', 'b', 'c']);
  assert.equal(r2.complete, false); assert.equal(r2.rows.c, undefined, 'no wind runs: no value (never zero-filled)');
  assert.equal(normaliseCriterion(CRITERIA.transitionRobustness, 0.5), 0.5);
  assert.equal(CRITERIA.transitionRobustness.source, 'validation');
  // robustness profile: the criterion is dropped from the weight sum when no design has it
  const R2 = (id, m) => ({ id, name: id, metrics: { gustHoldErrM: 0.5, twBalancedWorst: 1.6, windMarginWorst: 0.2, enduranceColdMin: 60, ...m } });
  const without = scoreDesigns([R2('a', {}), R2('b', {})], WEIGHT_PROFILES.robustness.weights);
  assert.ok(without[0].excluded.includes('transitionRobustness'));
  const withIt = scoreDesigns([R2('a', { transitionRobustness: 1 }), R2('b', { transitionRobustness: 0.5 })], WEIGHT_PROFILES.robustness.weights);
  assert.equal(withIt[0].id, 'a');
  assert.ok(Math.abs(withIt[0].score - withIt[1].score - 100 * 0.25 * 0.5) < 1e-9, 'weight 0.25 on the pass fraction');
  for (const k of ['balanced', 'efficiency', 'simplicity']) assert.equal(WEIGHT_PROFILES[k].weights.transitionRobustness, undefined, k);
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
    // the −10 °C cold-soaked / pre-warmed endurance is re-run from basis.cold and reproduces the cold study exactly
    assert.ok(b.cold && Math.abs(same.enduranceColdMin - m0.enduranceColdMin) < 1e-9 && Math.abs(same.enduranceColdWarmMin - m0.enduranceColdWarmMin) < 1e-9, `${r.id}: cold baseline reproduced`);
    const cc = perturbMetrics(m0, b, { kind: 'cd0', f: 0.15 });
    assert.ok(cc.enduranceColdMin < m0.enduranceColdMin && cc.enduranceColdWarmMin < m0.enduranceColdWarmMin, `${r.id}: more drag → shorter cold endurance`);
    // cruiseSaving (conversion-cruise variant): cruise power − dW, mission energy − dW × cruise time, cold endurance up
    const sv = perturbMetrics(m0, b, { kind: 'cruiseSaving', dW: 20 });
    const tCr = b.missionSegments.find((x) => x.id === 'cruise').s;
    assert.ok(Math.abs(sv.cruisePowerW - (m0.cruisePowerW - 20)) < 1e-9 && Math.abs(sv.missionEnergyWh - (m0.missionEnergyWh - (20 * tCr) / 3600)) < 1e-9);
    assert.ok(sv.enduranceColdWarmMin > m0.enduranceColdWarmMin && sv.enduranceMin > m0.enduranceMin);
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

// ------------------------------------------------------------------------------------------------ conversion cruise / power-curve quality

test('conversion-cruise audit: exact energy identities, no slipstream credit, nacelle correction, variant arithmetic', () => {
  const m = M('osprey'), ctx = C('osprey');
  const cs = conversionCruiseStudy(m, {}, { speeds: [17], ctx });
  assert.ok(cs.applicable && cs.rows.length === 1 && cs.design === cs.rows[0]);
  assert.equal(cs.flownByController, Number.isFinite(m.control?.cruiseTiltDeg));
  const r = cs.design;
  assert.ok(Number.isFinite(r.fwW) && Number.isFinite(r.convW) && Math.abs(r.savingW - (r.fwW - r.convW)) < 1e-9);
  assert.equal(r.kind, r.shortOfCruiseDeg >= 5 ? 'conversion' : 'retrim');
  for (const [lab, b] of [['fw', r.fw], ['conv', r.conv]]) {
    // P_bus = Σ P_shaft + motor/ESC losses + avionics; P_shaft = rotor F·v + rotor loss (identities of the evaluated plant)
    assert.ok(Math.abs(b.PbusW - b.PmechW - b.elecLossW - b.avionicsW) < 1e-9, lab);
    assert.ok(Math.abs(b.PmechW - b.rotorUsefulW - b.rotorLossW) < 1e-9, lab);
    assert.ok(b.elecLossW > 0 && b.airframeDragW > 0, lab);
    // steady level flight: rotor F·v = airframe drag power, up to the trim residual × V
    assert.ok(Math.abs(b.balanceW) <= b.residualN * b.V + 1e-6, `${lab}: balance ${b.balanceW} W, residual ${b.residualN} N`);
    // every thrusting rotor dissipates at least its ideal (momentum-theory) induced power
    for (const q of b.rotors) if (q.T > 0.5) assert.ok(q.inducedW >= 0 && q.inducedW <= q.lossW + 1e-9, `${lab}: rotor loss ${q.lossW} < ideal induced ${q.inducedW}`);
    // the strip model must not credit the rotor slipstream with an induced-drag reduction: its wing induced drag stays
    // at or above (90 % of) the Trefftz-plane value of the same total lift (audit of the conversion saving)
    assert.ok(b.wingInducedLocalW >= 0.9 * b.wingInducedTrefftzW, `${lab}: wing induced ${b.wingInducedLocalW} vs Trefftz ${b.wingInducedTrefftzW}`);
    // textbook cross-check (no rotor tables): per rotor and summed, [lo, hi] ordered, and the operating points sit in
    // the fully used table grid
    assert.ok(b.rotorLossCheck && b.rotorLossCheck.closedFormLoW > 0 && b.rotorLossCheck.closedFormHiW >= b.rotorLossCheck.closedFormLoW, lab);
    for (const q of b.rotors) if (q.T > 0.5 && q.rpm > 1) assert.ok(q.closedFormLossW[1] >= q.closedFormLossW[0] && q.inTableGrid === true && q.jZeroThrust > 0, `${lab}: rotor check fields`);
  }
  // airplane mode (axial flow, the regime of the prop tables' validation): table loss within 25 % of the textbook
  // estimate; and the model must not credit the conversion with MORE rotor-loss saving than the textbook estimate
  // (+10 %): the rotor tables do not inflate the saving
  const ca = r.fw.rotorLossCheck, cb = r.conv.rotorLossCheck;
  assert.ok(Math.abs(ca.modelW / ca.closedFormLoW - 1) < 0.25, `airplane-mode rotor loss ${ca.modelW} vs textbook ${ca.closedFormLoW}`);
  if (r.kind === 'conversion') assert.ok(ca.modelW - cb.modelW <= 1.1 * Math.max(ca.closedFormLoW - cb.closedFormLoW, ca.closedFormHiW - cb.closedFormHiW), 'rotor-loss saving vs textbook');
  // the re-evaluated trim is the converged one: same bus power as the trim result
  const fw = fwTrim(ctx, 17);
  assert.ok(Math.abs(evaluateTrim(ctx, fw).ev.Pbus - fw.Pbus) < 1e-9 && Math.abs(trimEnergyBreakdown(ctx, fw).PbusW - r.fwW) < 1e-6 * r.fwW);
  // decomposition of the difference closes to the trim residuals
  const d = r.delta;
  assert.ok(Math.abs(d.residualW) <= (r.fw.residualN + r.conv.residualN) * 17 + 1e-6);
  assert.ok(Math.abs(d.PbusW + r.savingW) < 1e-9);
  // nacelle drag (audit F05): the builder attaches the tilting nacelle bodies to their tilt assembly and the plant
  // rotates their drag with the tilt, so there is no analysis-side correction any more (nacelleOrientedModel → null,
  // the row's nacelle fields equal the plain trims; the tilted-nacelle drag itself is tested in moving-geometry).
  // The legacy path (hand-built model, unattached nacelle in cruise orientation) still rotates: unchanged in airplane
  // mode, axial ↔ cross swapped at the hover tilt.
  const cruise = m.servos.map((sv) => (sv.kind === 'tilt' ? sv.cruiseAngle ?? 0 : 0)), hover = m.servos.map((sv) => (sv.kind === 'tilt' ? sv.hoverAngle ?? 0 : 0));
  const nac = m.bodies.findIndex((b) => b.name.startsWith('nacelle '));
  assert.ok(m.bodies[nac].tiltServo >= 0 && m.bodies[nac].hinge, 'nacelle drag body attached to its tilt assembly');
  assert.equal(nacelleOrientedModel(m, cruise), null, 'plant orients attached nacelles: no correction');
  assert.equal(cs.nacelleCorrection, 'plant');
  const md = { ...m, bodies: m.bodies.map((b) => (b.tiltServo >= 0 ? { ...b, tiltServo: -1, CdA: [b.CdA[2], b.CdA[1], b.CdA[0]] } : b)) };
  const mc = nacelleOrientedModel(md, cruise), mh = nacelleOrientedModel(md, hover);
  md.bodies[nac].CdA.forEach((x, k) => assert.ok(Math.abs(mc.bodies[nac].CdA[k] - x) < 1e-9));
  assert.ok(Math.abs(mh.bodies[nac].CdA[2] - md.bodies[nac].CdA[0]) < 1e-9 && Math.abs(mh.bodies[nac].CdA[0] - md.bodies[nac].CdA[2]) < 1e-9);
  assert.equal(nacelleOrientedModel(M('quadplane'), M('quadplane').servos.map(() => 0)), null, 'no tilting nacelles');
  if (r.savingW > 0.5 && r.kind === 'conversion') {
    assert.ok(r.fwNacelleW === r.fwW && r.convNacelleW === r.convW && r.savingNacelleW === r.savingW, 'nacelle drag already in the plant');
  }
  const q = conversionCruiseStudy(M('quadplane'), {}, { speeds: [17], ctx: C('quadplane') });
  assert.equal(q.applicable, false); assert.equal(q.rows.length, 0); assert.ok(q.reason);
  // variant: mission energy − ΔP × cruise time, hard fails re-evaluated with the cheaper cruise power
  clearEvaluationCache();
  const ev = evaluatePreset(getPreset('osprey'), {}, { quick: true });
  const dO = { id: 'osprey', name: 'Osprey', metrics: ev.metrics, basis: ev.basis, missionEnergy: { cruiseMin: REFERENCE_MISSION.cruiseMin }, conversionCruise: cs };
  const dX = { id: 'x', name: 'x', metrics: { missionEnergyWh: ev.metrics.missionEnergyWh - 30 }, conversionCruise: q };
  const v = conversionCruiseVariant([dO, dX]);
  const ro = v.rows.find((x) => x.id === 'osprey'), rx = v.rows.find((x) => x.id === 'x');
  const dP = r.savingW > 0.5 ? r.savingW : 0, dPn = r.savingNacelleW > 0.5 ? r.savingNacelleW : 0;
  assert.ok(Math.abs(ro.variantWh - (ev.metrics.missionEnergyWh - (dP * REFERENCE_MISSION.cruiseMin) / 60)) < 1e-6);
  assert.ok(Math.abs(ro.variantNacelleWh - (ev.metrics.missionEnergyWh - (dPn * REFERENCE_MISSION.cruiseMin) / 60)) < 1e-6);
  if (dP > 0) assert.ok(ro.variant.enduranceColdWarmMin > ev.metrics.enduranceColdWarmMin);
  assert.deepEqual(ro.variant.hardFails, hardFailures(perturbMetrics(ev.metrics, ev.basis, { kind: 'cruiseSaving', dW: dP })).map((h) => h.id));
  assert.equal(rx.variantWh, rx.missionWh); assert.equal(rx.applicable, false);
  assert.deepEqual(v.variantOrder, v.rows.filter((x) => x.variant.feasible).sort((a, b) => a.variantWh - b.variantWh).map((x) => x.id));
  assert.deepEqual(v.baselineOrder, v.rows.filter((x) => x.feasible).sort((a, b) => a.missionWh - b.missionWh).map((x) => x.id));
  assert.equal(conversionCruiseVariant([{ id: 'a', name: 'a', metrics: {} }]), null);
  assert.equal(v.variantFlownOrder, null, 'no flown check attached: no flown order');
  // flown check (flyConversionCruise output, synthetic numbers here): flown saving → variantFlown via the same
  // perturbMetrics path; a flight that aborted is reported but never used as a saving
  assert.equal(conversionFlightApplies(cs, m.vtolType), r.kind === 'conversion' && r.savingW > 0.5);
  assert.equal(conversionFlightApplies(q, 'standard'), false);
  const run = (W, Wh, extra = {}) => ({ ok: true, aborts: [], cruiseMeanPowerW: W, cruiseSteadyPowerW: W - 1, missionWh: Wh, tiltServoDeg: 34, airspeed: 17, ...extra });
  const fl = { tiltDeg: r.shortOfCruiseDeg, fw: run(r.fwW - 3, 240), conv: run(r.fwW - 3 - 70, 190), savingW: 70, savingPct: (100 * 70) / (r.fwW - 3), missionSavingWh: 50 };
  const vF = conversionCruiseVariant([{ ...dO, conversionFlown: fl }, dX]);
  const rf = vF.rows.find((x) => x.id === 'osprey').flown;
  assert.ok(rf.ok && rf.savingW === 70 && rf.fwMissionWh === 240 && rf.convMissionWh === 190 && rf.convTrimW === r.convW);
  assert.ok(rf.fwFlownW === r.fwW - 3 && rf.convFlownW === r.fwW - 73 && rf.fwSteadyW === r.fwW - 4, 'flown W = mean cruise power, steady beside it');
  assert.ok(Math.abs(rf.variantFlownWh - (ev.metrics.missionEnergyWh - (70 * REFERENCE_MISSION.cruiseMin) / 60)) < 1e-6);
  assert.deepEqual(rf.variantFlown.hardFails, hardFailures(perturbMetrics(ev.metrics, ev.basis, { kind: 'cruiseSaving', dW: 70 })).map((h) => h.id));
  assert.ok(Array.isArray(vF.variantFlownOrder) && vF.variantFlownOrder.length > 0);
  const vA = conversionCruiseVariant([{ ...dO, conversionFlown: { ...fl, conv: run(200, 190, { ok: false, aborts: ['fw-abort(roll-error)'] }) } }, dX]);
  const ra = vA.rows.find((x) => x.id === 'osprey').flown;
  assert.ok(!ra.ok && ra.savingW === null && ra.variantFlown === null && ra.aborts.includes('fw-abort(roll-error)'));
  // flown energy missions: realistic sensors without the pitot calibration draw (expected-value energy)
  assert.equal(MISSION_SENSORS.airspeedScaleSigma, 0);
  assert.ok(CONVERSION_FLOWN_CRUISE_S >= 60, 'steady-power window needs ≥ 60 s of cruise');
});

test('prop-pitch matching check: ×1 reproduces the preset, only the thrust props change, no thrust props → null', () => {
  clearEvaluationCache();
  const params = getPreset('tilt-2p2');
  const ev = evaluatePreset(params, {}, { quick: true });
  const x = propMatchingCheck(params, {}, { factors: [1, 1.25], cruiseV: ev.metrics.cruiseV, missionSegments: ev.basis.missionSegments });
  assert.deepEqual(x.groups.map((g) => g.id), Object.keys(params.rotors).filter((k) => params.rotors[k].fwMode === 'thrust'));
  const r0 = x.rows[0], r1 = x.rows[1];
  const ctx = C('tilt-2p2');
  assert.ok(Math.abs(r0.hoverW - trimHover(ctx).Pbus) < 1e-6 && Math.abs(r0.cruiseW - fwTrim(ctx, ev.metrics.cruiseV).Pbus) < 1e-6, '×1 = the preset');
  assert.ok(Math.abs(r0.missionWhEst - ev.metrics.missionEnergyWh) < 1e-6, '×1 reproduces the mission energy');
  assert.ok(Math.abs(r1.pitchIn - 1.25 * r0.pitchIn) < 1e-9 && r0.cheapestW <= r0.cruiseW + 1e-9 && typeof r0.twOk === 'boolean');
  // first-order mission energy: cruise segment × cruise ratio, every other segment × hover ratio
  const segs = ev.basis.missionSegments;
  const e1 = segs.reduce((a, s) => a + s.wh * (s.id === 'cruise' ? r1.cruiseW / r0.cruiseW : r1.hoverW / r0.hoverW), 0);
  assert.ok(Math.abs(r1.missionWhEst - e1) < 1e-9);
  assert.equal(getPreset('tilt-2p2').rotors.tilt.prop.pitch, params.rotors.tilt.prop.pitch, 'the preset is not mutated');
  const none = structuredClone(params);
  for (const g of Object.values(none.rotors)) g.fwMode = 'off';
  assert.equal(propMatchingCheck(none, {}), null);
});

test('P(V) transition branch: no spurious local maxima (every bump > TRANSITION_BUMP_TOL is confirmed by exhaustive search)', () => {
  // Definition (fixed before looking at the repaired curves): a grid point on the hover/transition/conversion branch
  // that exceeds BOTH neighbours by more than TRANSITION_BUMP_TOL is spurious if a feasible trim cheaper by more than
  // TRANSITION_BUMP_TOL exists at that speed. "Exhaustive" = trim.pitchScanTrim (fixed-pitch trims evenly over the
  // pitch window + free-pitch polish) of every standard and refined candidate family. The repair pass may only lower
  // points (it never smooths): P_repaired ≤ P_forward-sweep everywhere.
  for (const { id } of PRESETS) {
    const ctx = C(id), pc = PC(id);
    const g = pc.points.filter((p) => !p.extra);
    const raw = powerCurve(M(id), {}, { ctx, vMax: 26, repair: false }).points.filter((p) => !p.extra);
    for (const p of g) {
      const q = raw.find((x) => x.V === p.V);
      if (q && q.feasible) assert.ok(p.feasible && p.Pbus <= q.Pbus + 1e-9, `${id} ${p.V} m/s: repaired ${p.Pbus} > forward sweep ${q.Pbus}`);
    }
    for (let i = 1; i < g.length - 1; i++) {
      const p = g[i];
      if (!p.feasible || p.mode === 'fw' || p.V < 1 || !g[i - 1].feasible || !g[i + 1].feasible) continue;
      if (!(p.Pbus > (1 + TRANSITION_BUMP_TOL) * Math.max(g[i - 1].Pbus, g[i + 1].Pbus))) continue;
      let best = Infinity;
      for (const refine of [false, true]) {
        for (const { o } of vtolCandidateSpecs(ctx, p.V, { refine })) {
          const t = pitchScanTrim(ctx, p.V, o, { n: 9 });
          if (t && t.Pbus < best) best = t.Pbus;
        }
      }
      assert.ok(!(best < (1 - TRANSITION_BUMP_TOL) * p.Pbus), `${id} ${p.V} m/s: spurious local maximum ${p.Pbus.toFixed(0)} W (neighbours ${g[i - 1].Pbus.toFixed(0)} / ${g[i + 1].Pbus.toFixed(0)} W), a ${best.toFixed(0)} W trim exists`);
    }
  }
  // the two artefacts that motivated the repair pass (optimizer non-convergence at 9 m/s) are gone
  for (const id of ['tilt-2p2', 'tilt-quad']) {
    const g = PC(id).points.filter((p) => !p.extra && p.feasible);
    for (let i = 1; i < g.length - 1; i++) if (g[i].mode !== 'fw' && g[i].V >= 1) assert.ok(g[i].Pbus <= (1 + TRANSITION_BUMP_TOL) * Math.max(g[i - 1].Pbus, g[i + 1].Pbus), `${id} ${g[i].V} m/s: bump ${g[i].Pbus.toFixed(0)} W`);
  }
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
    const sv = ts.assembleStudy(results, { quick: true, samples: 100, validation: val });
    const mdv = ts.buildMarkdown(sv);
    assert.ok(mdv.includes('## Closed-loop validation sweep'));
    // transitionRobustness attached to every design or to none (never zero-filled)
    const has = sv.designs.filter((d) => Number.isFinite(d.metrics.transitionRobustness)).length;
    assert.ok(has === 0 || has === ids.length);
    assert.equal(sv.meta.transitionRobustnessScored, has === ids.length);
    assert.equal(mdv.includes('(wind-transition pass fraction scored as transitionRobustness)'), has === ids.length);
  }
  // synthetic sweep covering all / not all designs
  const mkRuns = (list) => list.flatMap((id, k) => ['wind0', 'wind90', 'wind180'].map((c, j) => ({ preset: id, case: c, seed: 0, pass: (j + k) % 3 !== 0 })));
  const valAll = { file: 'x.json', generated: '2026-12-22', seeds: [0], rows: {}, robustness: windTransitionRobustness(mkRuns(ids), ids) };
  const sAll = ts.assembleStudy(results, { quick: true, samples: 100, validation: valAll });
  for (const d of sAll.designs) assert.equal(d.metrics.transitionRobustness, valAll.robustness.rows[d.id].fraction);
  assert.ok(!sAll.scores.robustness.rank[0].excluded.includes('transitionRobustness'));
  const valPart = { ...valAll, robustness: windTransitionRobustness(mkRuns(ids.slice(1)), ids) };
  const sPart = ts.assembleStudy(results, { quick: true, samples: 100, validation: valPart });
  for (const d of sPart.designs) assert.equal(d.metrics.transitionRobustness, undefined);
  assert.ok(sPart.scores.robustness.rank[0].excluded.includes('transitionRobustness') && sPart.meta.transitionRobustnessScored === false && sPart.meta.transitionRobustnessNote);
  assert.equal(ts.loadValidationSummary(ids, '/nonexistent/robustness-seeds.json'), null);
  const md = ts.buildMarkdown(study);
  assert.ok(md.includes('Cold corner (−10 °C) vs pack cooling'));
  assert.ok(md.includes('**Pack cooling assumption.**') && md.includes('3–10 W/(m²·K)') && md.includes('10–30 W/(m²·K)'));
  // unscored exposure section: tables for every design, consistent with efficiencyExposure
  assert.ok(md.includes('### Hover / transition exposure (unscored sensitivity)'));
  assert.deepEqual(study.exposure, JSON.parse(JSON.stringify(efficiencyExposure(study.designs))));
  // no conversion-cruise studies attached → no variant section
  assert.equal(study.conversion, null);
  assert.ok(!md.includes('### Conversion-cruise variant'));
  assert.ok(md.includes(study.efficiencyAttribution.same ? 'is also the lowest-energy feasible design' : '**Efficiency profile vs energy.**'));
  for (const h of ['## Summary (factual)', '## Power efficiency', '## Requirement compliance', '## Scores and ranks per weight profile', '## Rank robustness', '## Sensitivity']) assert.ok(md.includes(h), h);
  for (const id of ids) assert.ok(md.includes(`| ${id} |`), id);
  assert.ok(!/NaN|undefined|Infinity/.test(md), 'no unformatted numbers in the report');
  // conversion-cruise variant (unscored): rendered with the audit when studies are attached
  const ro = evaluatePreset(getPreset('osprey'), {}, { quick: true });
  const cc = conversionCruiseStudy(M('osprey'), {}, { speeds: [16, 17], ctx: C('osprey') });
  const sl = ts.slimConversion(cc);
  assert.ok(sl.design.fw && sl.design.delta && sl.rows.every((r) => r.fw === undefined && r.delta === undefined), 'breakdown kept only for the design speed');
  const pmO = propMatchingCheck(getPreset('osprey'), {}, { factors: [1, 1.5], cruiseV: ro.metrics.cruiseV, missionSegments: ro.basis.missionSegments });
  const withConv = [...results.map((r) => ({ ...r, conversionCruise: ts.slimConversion(conversionCruiseStudy(M(r.id), {}, { speeds: [17], ctx: C(r.id) })) })),
    ts.slimResult(ro, checkRequirements(M('osprey'), ro.metrics, ro.mission), { conversionCruise: cc, propMatch: pmO })];
  const sc = ts.assembleStudy(withConv, { quick: true, samples: 100 });
  assert.deepEqual(JSON.parse(JSON.stringify(sc)), sc);
  assert.deepEqual(sc.conversion, JSON.parse(JSON.stringify(conversionCruiseVariant(sc.designs))));
  const mdc = ts.buildMarkdown(sc);
  assert.ok(mdc.includes('### Conversion-cruise variant (unscored)'));
  assert.ok(sc.summary.some((x) => x.startsWith('Unscored conversion-cruise variant')));
  if (sc.conversion.rows.find((r) => r.id === 'osprey').kind === 'conversion') assert.ok(mdc.includes('**Physics audit verdict.**'));
  assert.ok(!/NaN|undefined|Infinity/.test(mdc), 'no unformatted numbers in the conversion section');
  // prop-pitch matching (unscored): section + summary sentence when a design carries the check
  assert.ok(mdc.includes('### Prop-pitch matching (unscored)') && sc.summary.some((x) => x.startsWith('Prop-pitch matching (unscored')));
  assert.ok(!md.includes('### Prop-pitch matching'), 'no section without checks');
  // the variant is unscored: identical scores with and without it
  for (const k of Object.keys(WEIGHT_PROFILES)) assert.deepEqual(sc.scores[k].rank.map((x) => [x.id, x.score]), scoreDesigns(sc.designs, WEIGHT_PROFILES[k].weights).map((x) => [x.id, x.score]));
});
