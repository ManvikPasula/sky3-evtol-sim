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
} from '../src/analysis/performance.js';
import {
  scoreDesigns, DEFAULT_WEIGHTS, CRITERIA, evaluatePreset, hardFailures, normaliseCriterion, clearEvaluationCache,
} from '../src/analysis/tradestudy.js';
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
    // continuity: no step larger than 0.3·P_hover except where the wing-borne branch begins
    for (let i = 1; i < g.length; i++) {
      if (!g[i].feasible || !g[i - 1].feasible) continue;
      const nearOnset = g[i - 1].V >= pc.vStall - 1.5 * step && g[i].V <= pc.vStall + 1.5 * step;
      if (!nearOnset) assert.ok(Math.abs(g[i].Pbus - g[i - 1].Pbus) <= 0.3 * pc.pHover, `${id}: jump ${g[i - 1].V}→${g[i].V}: ${g[i - 1].Pbus.toFixed(0)}→${g[i].Pbus.toFixed(0)} W`);
    }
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
    assert.ok(t.frontWh <= (pc.pHover * t.frontS) / 3600 + (0.5 * m.mass * t.vTrans ** 2) / t.etaPropulsive / 3600 + 1e-9);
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
  assert.equal(normaliseCriterion(CRITERIA.gustHold, 4.5), 0);
  assert.equal(normaliseCriterion(CRITERIA.gustHold, 0.5), 1);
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
  for (const k of ['mtow', 'emptyMass', 'hoverPowerW', 'cruisePowerW', 'vBestEndurance', 'enduranceMin', 'transitionEnergyWh', 'actuatorCount', 'motorCount', 'servoCount', 'transportOk', 'tw', 'twCold', 'twHot', 'enduranceColdMin', 'enduranceHotMin', 'windOk']) {
    assert.ok(r.metrics[k] !== undefined && r.metrics[k] !== null, `metric ${k} missing`);
  }
  assert.equal(r.metrics.transitionEnergySource, 'estimate');
  assert.equal(r.mission, null);
  const t1 = Date.now();
  assert.equal(evaluatePreset(getPreset('quadplane'), {}, { missions: false, gust: false }), r);
  assert.ok(Date.now() - t1 < 50);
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
