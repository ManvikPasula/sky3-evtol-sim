// Performance analysis: power-required curve from hover through transition to wing-borne cruise,
// best-endurance / best-range speeds, endurance & range estimate, transition corridor, static T/W.

import { G0, DEG } from '../core/math.js';
import { rotorAero } from '../physics/rotor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { makeTrimContext, bestTrimAt, trimAt, trimHover } from './trim.js';

export function powerCurve(model, env = {}, { vMax = 28, step = 1, ctx: ctxIn } = {}) {
  const ctx = ctxIn || makeTrimContext(model, env);
  const points = [];
  for (let V = 0; V <= vMax + 1e-9; V += step) {
    const { best } = bestTrimAt(ctx, V);
    if (best) {
      const tilts = model.servos.map((s, j) => (s.kind === 'tilt' ? best.servo[j] / DEG : null)).filter((x) => x != null);
      points.push({
        V, Pbus: best.Pbus, mode: best.modeLabel, chi: best.chi, tiltDeg: tilts.length ? tilts[0] : null,
        alphaDeg: best.alphaWing / DEG, thetaDeg: best.theta / DEG, feasible: true,
        wingLift: best.wingLift, rotorLift: best.rotorLift, thrust: best.thrust, rpm: best.rpm,
      });
    } else {
      points.push({ V, Pbus: null, mode: 'infeasible', feasible: false });
    }
  }
  const fw = points.filter((p) => p.feasible && p.mode === 'fw');
  let vBestEndurance = null, vBestRange = null, pAtVbe = null;
  if (fw.length) {
    let be = fw[0], br = fw[0];
    for (const p of fw) {
      if (p.Pbus < be.Pbus) be = p;
      if (p.Pbus / p.V < br.Pbus / br.V) br = p;
    }
    vBestEndurance = be.V; pAtVbe = be.Pbus; vBestRange = br.V;
  }
  const hover = points.find((p) => p.V === 0);
  return {
    points, vBestEndurance, vBestRange, pAtVbe, pHover: hover?.feasible ? hover.Pbus : null,
    vStall: fw.length ? fw[0].V : null, vMaxFw: fw.length ? fw[fw.length - 1].V : null,
  };
}

/** Level-flight FW trim at a given speed (null if infeasible). */
export function cruiseTrim(model, env, V, ctxIn) {
  const ctx = ctxIn || makeTrimContext(model, env);
  let best = null;
  const chi = model.vtolType === 'tailsitter' || model.vtolType === 'standard' ? (model.vtolType === 'standard' ? 1 : 0) : 1;
  for (const td of [-3, -1, 1, 3, 5, 7, 9, 11]) {
    const theta = (model.vtolType === 'tailsitter' ? td : td) * DEG;
    const r = trimAt(ctx, { V, chi, theta, mode: 'fw' });
    if (r.feasible && (!best || r.Pbus < best.Pbus)) best = r;
  }
  return best;
}

export function enduranceEstimate(model, env = {}, { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, ctx: ctxIn, pHover, pCruise } = {}) {
  const ctx = ctxIn || makeTrimContext(model, env);
  const usableWh = ctx.battery ? ctx.battery.usableWh : 0;
  const ph = pHover ?? trimHover(ctx).Pbus;
  const cr = pCruise != null ? { Pbus: pCruise } : cruiseTrim(model, env, cruiseV, ctx);
  if (!cr) return { cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, usableWh, budget: null, feasible: false };
  const hoverWh = (ph * hoverTimeS) / 3600;
  const reserveWh = usableWh * reserveFrac;
  const cruiseWh = Math.max(0, usableWh - reserveWh - hoverWh - transitionEnergyWh);
  const cruiseMinutes = (cruiseWh / cr.Pbus) * 60;
  return {
    feasible: true, cruiseMinutes, totalMinutes: cruiseMinutes + hoverTimeS / 60, rangeKm: (cruiseMinutes * 60 * cruiseV) / 1000,
    usableWh, cruisePowerW: cr.Pbus, hoverPowerW: ph,
    budget: { hoverWh, transitionWh: transitionEnergyWh, cruiseWh, reserveWh },
  };
}

export function transitionCorridor(model, env = {}, { vGrid, tiltGrid, ctx: ctxIn } = {}) {
  const ctx = ctxIn || makeTrimContext(model, env);
  const v = vGrid || [0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22];
  const chis = tiltGrid || [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
  const feasible = [], power = [];
  const thetas = [-4, 0, 4, 8, 12].map((d) => d * DEG);
  for (const chi of chis) {
    const fr = [], pr = [];
    for (const V of v) {
      let best = null;
      for (const th of thetas) {
        const r = trimAt(ctx, { V, chi, theta: th, mode: chi >= 1 && V > 8 ? 'fw' : 'all', iterations: 6 });
        if (r.feasible && (!best || r.Pbus < best.Pbus)) best = r;
      }
      fr.push(!!best);
      pr.push(best ? best.Pbus : null);
    }
    feasible.push(fr);
    power.push(pr);
  }
  // report tilt as degrees of the first transition tilt servo
  const ts = model.servos.find((s) => s.kind === 'tilt' && (s.hoverAngle ?? 0) !== (s.cruiseAngle ?? 0));
  const tiltDeg = chis.map((c) => (ts ? (ts.hoverAngle + c * (ts.cruiseAngle - ts.hoverAngle)) / DEG : c * 90));
  return { v, chi: chis, tiltDeg, feasible, power };
}

/** Static thrust-to-weight at a state of charge (default mid-charge) and temperature. */
export function staticThrustToWeight(model, env = {}, { soc = 0.5, ctx: ctxIn } = {}) {
  const ctx = ctxIn || makeTrimContext(model, env);
  const Vbus = ctx.battery ? ctx.battery.terminalVoltage(soc, 0) : 22.2;
  let T = 0;
  const per = model.rotors.map((r) => {
    const Om = fullThrottleOmega(r, Vbus, ctx.rho);
    return rotorAero(r, Om, [0, 0, 0], r.axis, ctx.rho).T;
  });
  // only rotors that can point upward in hover count
  model.rotors.forEach((r, i) => { if (r.role !== 'cruise') T += per[i]; });
  return { tw: T / (model.mass * G0), perRotorN: per, totalN: T };
}
