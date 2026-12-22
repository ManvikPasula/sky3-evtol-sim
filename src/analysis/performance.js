// Performance analysis built on the full-model trim (trim.js): power-required curve from hover through
// transition to wing-borne cruise, stall / best-endurance / best-range speeds, drag-polar fit, transition
// energy, charge-based endurance (temperature aware), static thrust-to-weight with pack sag, steady-wind
// hover authority, and the (V, tilt) transition corridor.
//
// CONVENTIONS
//   Power is electrical bus power (motor + ESC model at the trimmed operating point) including avionics.
//   Every number comes from physics.evaluate() through trim.js — the same plant the simulator integrates —
//   so trim and flown steady states agree (cross-check in tests/analysis.test.js and the lead's report).
//   Speeds are true airspeed in m/s at the ctx atmosphere (env.tempC, env.elevation).
//
// SPEED DEFINITIONS
//   vStall         lowest airspeed with a FEASIBLE fixed-wing (cruise-configuration) trim, found by bisection
//                  (≈ 0.06 m/s) below the first feasible grid speed. fwLimit says what fails just below it
//                  ('stall' = wing past CLmax, 'surface' = pitch trim runs out of elevator, 'thrust', …).
//   vStallAero     CLmax-based estimate from the builder (sea-level ρ), for reference.
//   vBestEndurance (= vMinPower) airspeed of minimum fixed-wing power (parabolic refinement of the grid
//                  minimum, re-trimmed; SPEC §6 semantics: the minimum over the wing-borne points).
//   vBestEnduranceConstrained  max(vMinPower, 1.25·vStall): the minimum-power speed is often within a few %
//                  of the stall speed for these wing loadings, which is not a usable operating point in 6.5 m/s
//                  mean wind with gusts; 1.25·Vs is the usual manoeuvre/gust margin (vbeConstraintActive).
//   vBestRange     minimum P/V on the fixed-wing branch (no wind); vBestRangeConstrained ≥ 1.25·vStall.
//   cruiseV        the design cruise speed control.cruiseSpeed (17–18 m/s): SKY3-001 is evaluated there.
//
// POWER-CURVE MODE LABELS (points[].mode, from trim.bestTrimAt): 'hover' | 'transition' (rotor-borne or rotor-
//   assisted, no feasible cruise-configuration trim at that speed) | 'conversion' (a hover/transition
//   configuration — tilted rotors, lift rotors running — is cheaper than the FEASIBLE cruise configuration:
//   partially converted wing-borne flight, e.g. Osprey nacelles ≈ 16° from vertical up to 26 m/s) | 'fw'.
//   pCruise / cruise and therefore endurance and mission energy are ALWAYS the cruise-configuration (airplane-
//   mode) trim at the design cruise speed: that is what the controller flies (flown steady cruise agrees within
//   0.1 %). cruiseBest reports the cheapest configuration at that speed for information (a controller that
//   cruised partially converted would save the difference).
//
// ENDURANCE (enduranceEstimate) — charge-based, to the cutoff voltage (see the function header).
//   Isothermal: the pack sits at the ambient temperature for the whole flight. That is conservative (self-
//   heating lowers the resistance) and is the definition used for SKY3-001 at the field temperature: it does
//   not depend on the uncertain pack heat-transfer coefficient (research range 3×). At 15 °C self-heating adds
//   ≈ 3 % (tilt-2p2) to 5 % (Osprey, higher current) of cruise time (pack ≈ 19–21 °C at landing; the trade
//   study reports it as enduranceNominalThermalMin). In the cold it is essential (isothermal −10 °C: Osprey
//   19 min, with self-heating 42 min): enduranceThermal integrates a lumped pack thermal model (I²R − hA·ΔT)
//   and coldEnduranceStudy reports a COLD-SOAKED (pack starts at ambient) and a PRE-WARMED (pack starts at
//   +20 °C) case.
//
// MISSION ENERGY (missionEnergy) — energy of the SKY3 reference mission (REFERENCE_MISSION: VTOL take-off and
//   climb to 30 m, 4 s hold, front transition, 45 min wing-borne cruise at the design cruise speed, back
//   transition, 4 s hold, descent and landing), flown segment energies when a transition-test summary is given,
//   momentum-theory / power-curve estimates otherwise. With the energy available above the 20 % reserve this
//   gives the battery margin. Hover figure of merit, disk loading and Wh/km are reported for context.
//
// COST. powerCurve ≈ 0.2–0.8 s per preset in Node (27 airspeeds, warm-started trims); everything in this
// file is synchronous. In the browser call it from a module Web Worker (src/ui/analysisView.js does), or use
// the onPoint callback / tradestudy.evaluateAllAsync to report progress between presets.

import { G0, DEG, clamp } from '../core/math.js';
import { rotorAero } from '../physics/rotor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { kvToKt } from '../physics/motor.js';
import * as BATTERY from '../physics/battery.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { makeTrimContext, bestTrimAt, trimAt, trimHover, fwTrim } from './trim.js';

const { createBattery } = BATTERY;

export const VBE_STALL_MARGIN = 1.25;   // best-endurance / best-range speeds are constrained to ≥ 1.25·Vs

const getCtx = (model, env, ctx) => (ctx && ctx.model === model ? ctx : makeTrimContext(model, env));

/** Index of the servo reported as "tilt" (first transition tilt, else first tilt servo, else −1). */
function tiltIndex(ctx) {
  if (ctx.transTilts.length) return ctx.transTilts[0];
  return ctx.model.servos.findIndex((s) => s.kind === 'tilt');
}

function pointFrom(ctx, V, b, res, extra) {
  const avW = ctx.model.avionicsPowerW || 0;
  const tj = tiltIndex(ctx);
  const shaft = b.Pbus - avW;
  return {
    V, Pbus: b.Pbus, mode: b.modeLabel || (b.mode === 'fw' ? 'fw' : V < 0.5 ? 'hover' : 'transition'), key: b.key ?? (b.mode === 'fw' ? 'fw' : null),
    chi: b.chi, tiltDeg: tj >= 0 ? b.servo[tj] / DEG : null,
    alphaDeg: Number.isFinite(b.alphaWing) ? b.alphaWing / DEG : null, thetaDeg: b.theta / DEG, feasible: true,
    wingLift: b.wingLift, rotorLift: b.rotorLift, wingLiftFrac: b.wingLift / ctx.W, thrust: b.thrust, rpm: b.rpm,
    pFw: res ? (res.fw ? res.fw.Pbus : null) : b.mode === 'fw' ? b.Pbus : null,
    pVtol: res ? (res.vtol ? res.vtol.Pbus : null) : null,
    dragN: b.dragN, propPowerW: b.propPowerW,
    // airframe drag and rotor lift of the fixed-wing (cruise-configuration) trim at this speed, whichever
    // configuration is the point's best (the drag polar is fitted to these)
    dragFw: res ? (res.fw ? res.fw.dragN : null) : b.mode === 'fw' ? b.dragN : null,
    rotorLiftFw: res ? (res.fw ? res.fw.rotorLift : null) : b.mode === 'fw' ? b.rotorLift : null,
    etaPropulsive: V > 1 && shaft > 1 && b.propPowerW > 0 ? b.propPowerW / shaft : null,
    thrustMargin: b.thrustMargin, extra: !!extra,
  };
}

function insertPoint(points, p) {
  const k = points.findIndex((q) => Math.abs(q.V - p.V) < 1e-6);
  if (k >= 0) return points[k];
  let i = points.findIndex((q) => q.V > p.V);
  if (i < 0) i = points.length;
  points.splice(i, 0, p);
  return p;
}

/** Vertex of the parabola through three equally spaced points (x1 = middle), clamped to [x0, x2]. */
function parabolaMin(x0, y0, x1, y1, x2, y2) {
  const h = x1 - x0, den = y0 - 2 * y1 + y2;
  if (!(den > 1e-12)) return x1;
  return clamp(x1 + (h * (y0 - y2)) / (2 * den), x0, x2);
}

/**
 * Power-required curve P(V), 0 … vMax, minimum-power feasible trim at each airspeed (trim.bestTrimAt:
 * fixed-wing configuration vs the hover/transition candidates of the vtolType), warm-started from the
 * neighbouring speed. Also: trim stall speed, constrained best-endurance / best-range speeds, power at the
 * design cruise speed and a least-squares drag-polar fit of the fixed-wing points.
 * opts: { vMax = 26, step = 1, ctx, onPoint(point, i) }
 * Points at vStall, vMinPower, the constrained speeds, vBestRange and cruiseV are inserted into `points`
 * (flag extra: true) so that consumers can look the power up at those exact speeds.
 */
export function powerCurve(model, env = {}, opts = {}) {
  const t0 = Date.now();
  const ctx = getCtx(model, env, opts.ctx);
  const vMax = opts.vMax ?? 26, step = opts.step ?? 1;
  const points = [], fwTrims = [];
  const warm = {};
  const n = Math.floor(vMax / step + 1e-9);
  let vtolWinning = true;   // keep evaluating hover/transition configurations until the wing-borne one wins
  for (let k = 0; k <= n; k++) {
    const V = Math.round(k * step * 1e6) / 1e6;
    const res = bestTrimAt(ctx, V, { warm, vtolWinning });
    vtolWinning = !!res.best && res.best.modeLabel !== 'fw';
    for (const c of res.candidates) if (c.feasible) warm[c.key] = c.warm;
    let p;
    if (res.best) p = pointFrom(ctx, V, res.best, res);
    else p = { V, Pbus: null, mode: 'infeasible', feasible: false, pFw: null, pVtol: null };
    points.push(p);
    fwTrims.push(res.fw || null);
    if (opts.onPoint) opts.onPoint(p, k);
  }
  const grid = points.slice();
  const out = {
    points, pHover: grid[0]?.feasible ? grid[0].Pbus : null,
    vStall: null, vStallAero: model.derived?.vStall ?? null, fwLimit: null,
    vMinPower: null, pMinPower: null, vBestEndurance: null, pAtVbe: null, vBestRange: null, pAtVbr: null,
    vBestEnduranceConstrained: null, pAtVbeConstrained: null, vBestRangeConstrained: null, pAtVbrConstrained: null, vbeConstraintActive: false, vMaxFw: null, cruiseV: model.control?.cruiseSpeed ?? 17, pCruise: null, cruise: null, cruiseBest: null,
    polar: null, avionicsW: model.avionicsPowerW || 0, ms: 0,
  };

  // ---- fixed-wing branch
  let fwIdx = grid.map((p, i) => (Number.isFinite(p.pFw) ? i : -1)).filter((i) => i >= 0);
  if (fwIdx.length) {
    out.vMaxFw = grid[fwIdx[fwIdx.length - 1]].V;
    // stall (minimum FW trim) speed by bisection below the first feasible grid speed
    // (bracket first: warm-started from the feasible side, a speed that failed on the grid can trim; such a
    // grid speed is filled in, so the wing-borne branch has no hole that the upward sweep left)
    const i0 = fwIdx[0];
    let hi = grid[i0].V, hiTrim = fwTrims[i0], loTrim = null, lo = hi;
    const vFloorSearch = 0.5 * (out.vStallAero || hi);
    for (let k = 0; k < 6; k++) {
      lo = Math.max(vFloorSearch, hi - step);
      if (lo >= hi - 1e-9) break;
      const r = fwTrim(ctx, lo, { warm: hiTrim.warm });
      if (r && r.feasible) {
        hi = lo; hiTrim = r;
        const gi = grid.findIndex((p) => Math.abs(p.V - lo) < 1e-6);
        if (gi >= 0 && !fwTrims[gi]) {
          r.modeLabel = 'fw'; r.key = 'fw';
          fwTrims[gi] = r;
          const old = grid[gi];
          // same selection rule as bestTrimAt: the wing-borne trim wins within 1 %
          const np = !old.feasible || r.Pbus <= 1.01 * old.Pbus ? pointFrom(ctx, lo, r, null) : old;
          np.pFw = r.Pbus; np.pVtol = old.feasible ? (old.pVtol ?? null) : null;
          np.dragFw = r.dragN; np.rotorLiftFw = r.rotorLift;
          grid[gi] = np; points[points.indexOf(old)] = np;
        }
      } else { loTrim = r; break; }
    }
    fwIdx = grid.map((p, i) => (Number.isFinite(p.pFw) ? i : -1)).filter((i) => i >= 0);
    for (let it = 0; it < 4 && loTrim && hi - lo > 0.05; it++) {
      const m = 0.5 * (lo + hi);
      const r = fwTrim(ctx, m, { warm: hiTrim.warm });
      if (r && r.feasible) { hi = m; hiTrim = r; } else { lo = m; loTrim = r; }
    }
    out.vStall = hi;
    out.fwLimit = !loTrim ? null : loTrim.stalled ? 'stall' : loTrim.satSurface ? 'surface' : loTrim.satRotor ? 'thrust' : !loTrim.converged ? 'no-trim' : 'other';
    hiTrim.modeLabel = 'fw';
    insertPoint(points, pointFrom(ctx, hi, hiTrim, null, true));

    const fwAt = (V, warmFrom) => {
      const r = fwTrim(ctx, V, { warm: warmFrom?.warm });
      if (r && r.feasible) { r.modeLabel = 'fw'; return r; }
      return null;
    };
    const nearestFw = (V) => {
      let best = null;
      for (const i of fwIdx) if (!best || Math.abs(grid[i].V - V) < Math.abs(grid[best].V - V)) best = i;
      return best == null ? null : fwTrims[best];
    };
    const contiguous = (i) => fwIdx.includes(i - 1) && fwIdx.includes(i + 1);
    const vFloor = VBE_STALL_MARGIN * out.vStall;

    // minimum power
    let iMin = fwIdx[0];
    for (const i of fwIdx) if (grid[i].pFw < grid[iMin].pFw) iMin = i;
    let vmp = grid[iMin].V, tmp = fwTrims[iMin];
    if (contiguous(iMin)) {
      const v = parabolaMin(grid[iMin - 1].V, grid[iMin - 1].pFw, grid[iMin].V, grid[iMin].pFw, grid[iMin + 1].V, grid[iMin + 1].pFw);
      if (Math.abs(v - vmp) > 1e-3) { const r = fwAt(v, tmp); if (r && r.Pbus < tmp.Pbus) { vmp = v; tmp = r; } }
    } else if (iMin === fwIdx[0] && hiTrim.Pbus < tmp.Pbus) { vmp = out.vStall; tmp = hiTrim; }
    out.vMinPower = vmp; out.pMinPower = tmp.Pbus;
    insertPoint(points, pointFrom(ctx, vmp, tmp, null, true));

    // best endurance: the unconstrained minimum-power speed (SPEC §6 / UI semantics) and the operational
    // value constrained to ≥ 1.25·Vs
    if (vmp >= vFloor) { out.vBestEnduranceConstrained = vmp; out.pAtVbeConstrained = tmp.Pbus; }
    else {
      const r = fwAt(vFloor, nearestFw(vFloor));
      if (r) { out.vBestEnduranceConstrained = vFloor; out.pAtVbeConstrained = r.Pbus; out.vbeConstraintActive = true; insertPoint(points, pointFrom(ctx, vFloor, r, null, true)); }
    }

    // best range: minimum P/V on the FW branch (refined), and the value constrained to ≥ 1.25·Vs
    {
      const q = (i) => grid[i].pFw / grid[i].V;
      let iR = fwIdx[0];
      for (const i of fwIdx) if (q(i) < q(iR)) iR = i;
      let vbr = grid[iR].V, tbr = fwTrims[iR];
      if (contiguous(iR)) {
        const v = parabolaMin(grid[iR - 1].V, q(iR - 1), grid[iR].V, q(iR), grid[iR + 1].V, q(iR + 1));
        if (Math.abs(v - vbr) > 1e-3) { const r = fwAt(v, tbr); if (r && r.Pbus / v < tbr.Pbus / vbr) { vbr = v; tbr = r; } }
      } else if (iR === fwIdx[0] && hiTrim.Pbus / out.vStall < tbr.Pbus / vbr) { vbr = out.vStall; tbr = hiTrim; }
      insertPoint(points, pointFrom(ctx, vbr, tbr, null, true));
      if (vbr >= vFloor) { out.vBestRangeConstrained = vbr; out.pAtVbrConstrained = tbr.Pbus; }
      else if (out.vbeConstraintActive) { out.vBestRangeConstrained = vFloor; out.pAtVbrConstrained = out.pAtVbeConstrained; }
      else {
        const r = fwAt(vFloor, nearestFw(vFloor));
        if (r) { out.vBestRangeConstrained = vFloor; out.pAtVbrConstrained = r.Pbus; insertPoint(points, pointFrom(ctx, vFloor, r, null, true)); }
      }
    }

    // design cruise speed
    const vc = out.cruiseV;
    const rc = fwAt(vc, nearestFw(vc));
    if (rc) {
      out.pCruise = rc.Pbus;
      out.cruise = { V: vc, Pbus: rc.Pbus, mode: 'fw', thetaDeg: rc.theta / DEG, alphaDeg: rc.alphaWing / DEG, thrust: rc.thrust, rpm: rc.rpm, dragN: rc.dragN, propPowerW: rc.propPowerW, thrustMargin: rc.thrustMargin, servoDeg: rc.servo.map((x) => x / DEG) };
      // cheapest configuration at the design speed (information only: endurance uses airplane mode, see header)
      const g = grid.find((p) => Math.abs(p.V - vc) < 1e-6 && p.feasible);
      const best = g && g.Pbus < rc.Pbus ? g : null;
      out.cruiseBest = best
        ? { V: vc, Pbus: best.Pbus, mode: best.mode, chi: best.chi ?? null, tiltDeg: best.tiltDeg ?? null, savingW: rc.Pbus - best.Pbus }
        : { V: vc, Pbus: rc.Pbus, mode: 'fw', chi: null, tiltDeg: null, savingW: 0 };
      insertPoint(points, pointFrom(ctx, vc, rc, null, true));
    }

    // unconstrained V_be / V_br as the exact minima of the WING-BORNE (fixed-wing configuration) power pFw
    // over the returned points — including speeds where a hover/transition configuration is cheaper and is
    // the point's `best` (the old filter on mode === 'fw' skipped those: Osprey V_be came out at the stall
    // speed although P_fw(12 m/s) is lower)
    const fwPts = points.filter((p) => Number.isFinite(p.pFw));
    const be = fwPts.reduce((x, p) => (p.pFw < x.pFw ? p : x));
    const br = fwPts.reduce((x, p) => (p.pFw / p.V < x.pFw / x.V ? p : x));
    out.vBestEndurance = be.V; out.pAtVbe = be.pFw;
    out.vMinPower = be.V; out.pMinPower = be.pFw;
    out.vBestRange = br.V; out.pAtVbr = br.pFw;

    // drag polar fit on the FW grid points well above stall: C_D = C_D0 + k C_L², from the fixed-wing
    // (cruise-configuration) trims themselves — not from the point's best trim, which can be a transition
    // configuration with other nacelle drag and rotor lift
    const S = model.ref?.S, b = model.ref?.b;
    const pts = fwIdx.map((i) => grid[i]).filter((p) => p.V >= 1.1 * out.vStall && Number.isFinite(p.dragFw));
    if (S > 0 && pts.length >= 3) {
      const xs = [], ys = [];
      for (const p of pts) {
        const q = 0.5 * ctx.rho * p.V * p.V * S;
        xs.push(((ctx.W - (p.rotorLiftFw || 0)) / q) ** 2);
        ys.push(p.dragFw / q);
      }
      const mx = xs.reduce((a, x) => a + x, 0) / xs.length, my = ys.reduce((a, y) => a + y, 0) / ys.length;
      let sxy = 0, sxx = 0;
      for (let i = 0; i < xs.length; i++) { sxy += (xs[i] - mx) * (ys[i] - my); sxx += (xs[i] - mx) ** 2; }
      const k = sxx > 0 ? sxy / sxx : NaN, CD0 = my - k * mx;
      if (k > 0 && CD0 > 0) {
        const AR = b > 0 ? (b * b) / S : NaN;
        const vRef = Math.sqrt((2 * ctx.W) / (ctx.rho * S));
        const vMinDrag = vRef * (k / CD0) ** 0.25;
        out.polar = { CD0, k, e: Number.isFinite(AR) ? 1 / (Math.PI * AR * k) : null, AR, LDmax: 1 / (2 * Math.sqrt(CD0 * k)), vMinDrag, vMinPowerPolar: vMinDrag / 3 ** 0.25, nPoints: pts.length };
      }
    }
  }
  out.ms = Date.now() - t0;
  return out;
}

/** Level-flight fixed-wing trim at V (null if infeasible). */
export function cruiseTrim(model, env, V, ctxIn) {
  const ctx = getCtx(model, env, ctxIn);
  const r = fwTrim(ctx, V);
  return r && r.feasible ? r : null;
}

/**
 * Transition energy (Wh) from the steady power curve, both directions.
 *   front: 0 → vTrans at a = transition.accelFront:  E = ∫ P(V)/a dV + ½ m vTrans² / η_p + P(vTrans)·p2Dur
 *          (the kinetic-energy term is the extra propulsive work for the acceleration, η_p from the curve)
 *          + the acceleration on from vTrans to the cruise speed in airplane mode, ½ m (V_c² − vTrans²) / η_c
 *          (η_c = thrust power / shaft power of the cruise trim): every design ends in the same state (steady
 *          cruise), as the flown figure does (tradestudy: front phase + the first cruise phase's excess over the
 *          trimmed cruise power) and as the reference mission needs (its cruise segment is steady power × time).
 *   back:  cruiseV → 0 at a = transition.decelBack:  E = ∫ P(V)/a dV  (steady power at each speed: an upper
 *          bound, the deceleration thrust is supplied partly by drag; no regeneration)
 * pc: powerCurve() result.
 */
export function transitionEnergyEstimate(model, pc) {
  const tr = model.transition || {};
  const pts = (pc?.points || []).filter((p) => p.feasible && !p.extra && Number.isFinite(p.Pbus));
  if (pts.length < 2) return { frontWh: null, backWh: null, totalWh: null, method: 'unavailable' };
  const P = (V) => {
    if (V <= pts[0].V) return pts[0].Pbus;
    for (let i = 1; i < pts.length; i++) if (V <= pts[i].V) { const a = pts[i - 1], b = pts[i]; return a.Pbus + ((b.Pbus - a.Pbus) * (V - a.V)) / (b.V - a.V); }
    return pts[pts.length - 1].Pbus;
  };
  const integ = (v1) => { const nn = 60; let s = 0; for (let i = 0; i < nn; i++) { const v = ((i + 0.5) * v1) / nn; s += P(v); } return (s * v1) / nn; };
  const vT = tr.vTrans ?? (pc.vStall ? 1.2 * pc.vStall : 15);
  const vC = pc.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  const aF = tr.accelFront ?? 2, aB = tr.decelBack ?? 2;
  const near = pts.reduce((a, p) => (Math.abs(p.V - vT) < Math.abs(a.V - vT) ? p : a));
  const eta = clamp(Number.isFinite(near.etaPropulsive) ? near.etaPropulsive : 0.6, 0.3, 0.9);
  const shaftC = (pc.pCruise ?? NaN) - (model.avionicsPowerW || 0);
  const etaC = clamp(Number.isFinite(pc.cruise?.propPowerW) && shaftC > 1 ? pc.cruise.propPowerW / shaftC : eta, 0.3, 0.9);
  const accelJ = vC > vT ? (0.5 * model.mass * (vC * vC - vT * vT)) / etaC : 0;
  const frontJ = integ(vT) / aF + (0.5 * model.mass * vT * vT) / eta + P(vT) * (tr.p2Dur ?? 1) + accelJ;
  const backJ = integ(vC) / aB;
  return { frontWh: frontJ / 3600, backWh: backJ / 3600, totalWh: (frontJ + backJ) / 3600, frontS: vT / aF + (tr.p2Dur ?? 1), backS: vC / aB, vTrans: vT, etaPropulsive: eta, accelToCruiseWh: accelJ / 3600, etaCruise: etaC, method: 'power-curve integral' };
}

/** Pack current (A) that delivers bus power P at state of charge soc (P = (OCV − I·R)·I); NaN if impossible. */
function packCurrent(bat, soc, P) {
  const E = bat.packOCV(soc), R = bat.packR(soc);
  const disc = E * E - 4 * R * P;
  if (disc < 0) return NaN;
  return R > 1e-12 ? (E - Math.sqrt(disc)) / (2 * R) : P / E;
}

/**
 * Endurance & range estimate — CHARGE-BASED to the cutoff voltage, at the battery temperature of the ctx.
 * Mission: hover hoverTimeS/2 → front transition → cruise at cruiseV → back transition → hover hoverTimeS/2,
 * landing with a reserve. Transition energy is flown as an equivalent time at hover power (similar current).
 *   1. Landing cutoff: at the cutoff point the terminal voltage equals V_cut, so the landing-hover current is
 *      exactly I_cut = P_hover / V_cut and the end-of-discharge state of charge is s_cut = socAtCutoff(I_cut)
 *      (the high hover current at low SoC and, when cold, high resistance is what ends the flight — not the
 *      1C rating the battery's nominal usableWh refers to).
 *   2. Reserve: reserveFrac of the usable charge between soc0 and s_cut stays in the pack after landing.
 *   3. Each phase draws I(s) = packCurrent(P, s) (pack OCV(s) and R(s, T) with sag) and is integrated in SoC.
 *   cruiseMinutes = time between the end of the front transition and the start of the back transition.
 *   usableWh = energy delivered along this profile from soc0 to s_cut (incl. the reserve).
 *   availableWh = energy delivered above the reserve (hover + transitions + cruise) = usableWh − reserveWh.
 * opts: { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, soc0 = 1, ctx, pHover, pCruise,
 *         battery (a battery.js helper to use instead of the ctx's) }
 */
export function enduranceEstimate(model, env = {}, opts = {}) {
  const ctx = getCtx(model, env, opts.ctx);
  const bat = opts.battery || ctx.battery;
  const fail = (reason, extra = {}) => ({ feasible: false, reason, cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, usableWh: bat ? bat.usableWh : 0, availableWh: 0, budget: null, tempC: ctx.tempC, cruiseV: opts.cruiseV, ...extra });
  if (!bat) return fail('no battery');
  const ph = opts.pHover ?? trimHover(ctx).Pbus;
  let pc = opts.pCruise;
  if (pc == null) { const r = cruiseTrim(model, env, opts.cruiseV, ctx); pc = r ? r.Pbus : null; }
  if (!Number.isFinite(ph)) return fail('no hover trim');
  if (!Number.isFinite(pc)) return fail(`no fixed-wing trim at ${opts.cruiseV} m/s`, { hoverPowerW: ph });
  return enduranceBudget(bat, { ...opts, pHover: ph, pCruise: pc, tempC: ctx.tempC });
}

/**
 * Core of enduranceEstimate for a given battery helper (createBattery(spec, T)) and given powers — no trim,
 * no model: usable from plain data (sensitivity study, worker results). Same method and result as above.
 * opts: { cruiseV, pHover, pCruise, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, soc0 = 1, tempC }
 */
export function enduranceBudget(bat, opts = {}) {
  const { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, soc0 = 1 } = opts;
  const ph = opts.pHover, pc = opts.pCruise;
  const tempC = opts.tempC ?? bat?.tempC;
  const fail = (reason, extra = {}) => ({ feasible: false, reason, cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, usableWh: bat ? bat.usableWh : 0, availableWh: 0, budget: null, tempC, cruiseV, ...extra });
  if (!bat) return fail('no battery');
  if (!Number.isFinite(ph)) return fail('no hover power');
  if (!Number.isFinite(pc)) return fail('no cruise power', { hoverPowerW: ph });
  const cap = bat.capacityAh, Vcut = bat.cutoffV;
  const Icut = ph / Vcut;
  const sCut = bat.socAtCutoff(Icut);
  if (sCut >= soc0) return fail('hover current exceeds what the pack can deliver above cutoff', { hoverPowerW: ph, cruisePowerW: pc });
  const sRes = sCut + reserveFrac * (soc0 - sCut);
  // integrate a constant-power phase over time t from soc s; returns { s, ok }
  const drainTime = (s, P, t) => {
    const nn = Math.max(4, Math.ceil(t / 5));
    const dt = t / nn;
    for (let i = 0; i < nn; i++) {
      const I1 = packCurrent(bat, s, P);
      const I2 = packCurrent(bat, s - (I1 * dt) / 3600 / cap, P);
      if (!Number.isFinite(I1) || !Number.isFinite(I2)) return { s, ok: false };
      s -= ((0.5 * (I1 + I2)) * dt) / 3600 / cap;
    }
    return { s, ok: true };
  };
  const tTr = Number.isFinite(transitionEnergyWh) && transitionEnergyWh > 0 ? (transitionEnergyWh * 3600) / ph : 0;   // both ways
  const tH = hoverTimeS / 2;
  // take-off segment
  let a = drainTime(soc0, ph, tH + tTr / 2);
  if (!a.ok) return fail('take-off segment exceeds the pack', { hoverPowerW: ph, cruisePowerW: pc });
  const sCruise0 = a.s;
  // landing segment (back transition + hover) must end at ≥ sRes: find its start SoC by fixed point
  let sLand = sRes;
  for (let it = 0; it < 4; it++) {
    const d = drainTime(sLand, ph, tH + tTr / 2);
    sLand += sRes - d.s;
  }
  const dSoc = sCruise0 - sLand;
  // cruise: integrate in SoC
  let tCr = 0;
  if (dSoc > 0) {
    const nn = 200, h = dSoc / nn;
    for (let i = 0; i < nn; i++) {
      const s = sCruise0 - (i + 0.5) * h;
      const I = packCurrent(bat, s, pc);
      if (!Number.isFinite(I)) break;
      tCr += (h * cap * 3600) / I;
    }
  }
  // energy delivered along the profile (bus side) and the reserve energy left at the landing current
  const reserveWh = (() => {
    const nn = 50, h = (sRes - sCut) / nn;
    let e = 0;
    for (let i = 0; i < nn; i++) { const s = sCut + (i + 0.5) * h; const I = packCurrent(bat, s, ph); e += Number.isFinite(I) ? bat.terminalVoltage(s, I) * h * cap : 0; }
    return e;
  })();
  const hoverWh = (ph * hoverTimeS) / 3600, transitionWh = (ph * tTr) / 3600, cruiseWh = (pc * tCr) / 3600;
  const Ih0 = packCurrent(bat, soc0, ph), Ihend = packCurrent(bat, sRes, ph);
  return {
    feasible: tCr > 0, reason: tCr > 0 ? null : 'no energy left for cruise after hover, transitions and reserve',
    method: 'charge to cutoff at the landing-hover current, sag and temperature included',
    cruiseMinutes: tCr / 60, totalMinutes: (hoverTimeS + tTr + tCr) / 60, rangeKm: (tCr * cruiseV) / 1000,
    usableWh: hoverWh + transitionWh + cruiseWh + reserveWh, availableWh: hoverWh + transitionWh + cruiseWh, usableWh1C: bat.usableWh, nominalWh: bat.nominalWh,
    cruisePowerW: pc, hoverPowerW: ph, cruiseV, tempC,
    budget: { hoverWh, transitionWh, cruiseWh, reserveWh },
    battery: {
      capacityAh: cap, capacityFactor: bat.capacityFactorT, resistanceFactor: bat.resistanceFactorT, cutoffV: Vcut,
      socCut: sCut, socReserve: sRes, socCruiseStart: sCruise0, socCruiseEnd: sLand,
      hoverCurrentStartA: Ih0, hoverCurrentEndA: Ihend, cruiseCurrentA: packCurrent(bat, 0.5 * (sCruise0 + sLand), pc),
      maxCurrentA: bat.maxCurrent, hoverCurrentOk: Ihend <= bat.maxCurrent,
    },
  };
}

/**
 * Endurance over the SKY3-008 temperature envelope at one cruise speed: a fresh trim context per temperature
 * (air density → hover/cruise power; battery capacity and resistance → cutoff), same mission otherwise.
 * opts: { temps = [env.tempC ?? 15, −10, 40], cruiseV, hoverTimeS, reserveFrac, transitionEnergyWh (at the
 *         first temperature; scaled with hover power), ctx (for the first temperature), pHover, pCruise }
 */
export function enduranceStudy(model, env = {}, opts = {}) {
  const t0 = env.tempC ?? 15;
  const temps = opts.temps || [t0, -10, 40];
  const cruiseV = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  let pHoverRef = null;
  const cases = temps.map((tempC, i) => {
    const ctx = i === 0 && opts.ctx && opts.ctx.tempC === tempC ? opts.ctx : makeTrimContext(model, { ...env, tempC });
    const ph = i === 0 && opts.pHover != null ? opts.pHover : trimHover(ctx).Pbus;
    let pc = i === 0 && opts.pCruise != null ? opts.pCruise : null;
    if (pc == null) { const r = cruiseTrim(model, env, cruiseV, ctx); pc = r ? r.Pbus : null; }
    if (i === 0) pHoverRef = ph;
    const eTr = Number.isFinite(opts.transitionEnergyWh) && pHoverRef > 0 ? (opts.transitionEnergyWh * ph) / pHoverRef : 0;
    const e = enduranceEstimate(model, { ...env, tempC }, { cruiseV, hoverTimeS: opts.hoverTimeS, reserveFrac: opts.reserveFrac, transitionEnergyWh: eTr, ctx, pHover: ph, pCruise: pc ?? undefined });
    return { tempC, rho: ctx.rho, ...e };
  });
  const worst = cases.reduce((a, c) => (c.cruiseMinutes < a.cruiseMinutes ? c : a), cases[0]);
  return { cruiseV, cases, worst, nominal: cases[0] };
}

// ------------------------------------------------------------------------------------ hover efficiency

/**
 * Hover efficiency figures (context for the power comparison) from a hover trim point { Pbus, thrust[] }:
 *   v_h,i   = √(T_i / (2ρA_i))                       ideal induced velocity of rotor i (momentum theory)
 *   P_ideal = Σ T_i v_h,i                            ideal (uniform-inflow) induced power
 *   FM_el   = P_ideal / (P_hover − P_avionics)       ELECTRICAL figure of merit = rotor FM × motor × ESC
 *             efficiency (≈ 0.5–0.6 here; a rotor-only FM would be ≈ 0.65–0.75)
 *   DL      = W / ΣA over hover-capable rotors (role ≠ 'cruise'), N/m²;  power loading W / P_hover, N/kW.
 * The ideal hover power grows like √DL, so disk loading explains most of the hover-power differences.
 */
export function hoverEfficiency(model, ctx, hover) {
  const T = Array.from(hover?.thrust || []);
  const rho = ctx?.rho ?? 1.225, avW = model.avionicsPowerW || 0;
  const W = model.mass * G0;
  let Pid = 0, Tsum = 0;
  const vh = T.map((t, i) => {
    const r = model.rotors[i];
    if (!r || !(t > 0)) return 0;
    const v = Math.sqrt(t / (2 * rho * Math.PI * r.R * r.R));
    Pid += t * v; Tsum += t;
    return v;
  });
  const A = model.rotors.reduce((a, r) => a + (r.role !== 'cruise' ? Math.PI * r.R * r.R : 0), 0);
  const shaft = (hover?.Pbus ?? NaN) - avW;
  return {
    idealW: Pid, FM: shaft > 0 && Pid > 0 ? Pid / shaft : null, diskAreaM2: A, diskLoadingNm2: A > 0 ? W / A : null,
    vhEff: Tsum > 0 ? Pid / Tsum : null, powerLoadingNkW: hover?.Pbus > 0 ? W / (hover.Pbus / 1000) : null,
    thrust: T, vh, rho, avionicsW: avW,
  };
}

/**
 * Electrical power change (W) of a vertical climb (vc > 0) or descent (vc < 0) relative to hover, momentum
 * theory per rotor: ΔP_ideal = Σ T_i [vc/2 + √(vc²/4 + v_h,i²) − v_h,i] (climb; descent in the normal working
 * state, valid for |vc| ≲ 0.3 v_h — far below the vortex-ring onset at these 0.6–1 m/s descent rates and
 * v_h ≈ 7–10 m/s), converted to electrical power at the hover electrical figure of merit (ΔP_ideal / FM_el:
 * slightly conservative for the climb, the profile power does not change). For small rates ΔP ≈ W·vc / (2 FM_el).
 */
export function verticalPowerDelta(he, vc) {
  if (!he || !he.thrust) return 0;
  let d = 0;
  he.thrust.forEach((t, i) => { if (t > 0) d += t * (vc / 2 + Math.sqrt((vc * vc) / 4 + he.vh[i] ** 2) - he.vh[i]); });
  return he.FM > 0 ? d / he.FM : d;
}

// -------------------------------------------------------------------------------- reference mission

/**
 * SKY3 reference mission (the primary power-efficiency figure): VTOL take-off and climb to climbAltM, hold,
 * front transition, cruiseMin of wing-borne cruise at the design cruise speed (SKY3-001: 45 min), back
 * transition, hold, descent and landing; calm air, field temperature. It is the transition-test mission the
 * trade study flies (take-off 30 m, 4 s holds) with the cruise stretched to 45 min, so flown and estimated
 * segment energies refer to the same profile. reserveFrac: SKY3-001 landing reserve (20 % of usable charge).
 * finalDescentAltM / spinupS mirror the controller (final descent below 4 m at control.landFinalDescent) and
 * the spin-up / climb-rate ramp of the flown take-off (≈ 2 s).
 */
export const REFERENCE_MISSION = Object.freeze({
  label: 'SKY3 reference mission', climbAltM: 30, holdAfterTakeoffS: 4, cruiseMin: 45, holdBeforeLandingS: 4,
  reserveFrac: 0.2, spinupS: 2, finalDescentAltM: 4,
});

/**
 * Energy of the reference mission (Wh, at the bus incl. avionics).
 * opts: { pHover, pCruise, cruiseV, hoverEff (hoverEfficiency()), transition (transitionEnergyEstimate()),
 *         flown (transition-test Simulator.summary()), availableWh (energy above the reserve, e.g.
 *         enduranceEstimate().availableWh), mission (overrides of REFERENCE_MISSION) }
 * Segments and their sources:
 *   takeoff   flown 'takeoff' phase (spin-up + climb) if it ended within 1.5 m of climbAltM; else
 *             P_h·spinupS + (P_h + ΔP_climb)·h / control.takeoffClimb  (ΔP from verticalPowerDelta)
 *   holds     flown mean hover power × hold time (first / last flown hover phase); else P_h × hold time
 *   front/back  flown transition energies; else transitionEnergyEstimate (power-curve integral)
 *   cruise    flown cruise phases (incl. the acceleration to cruise speed) + P_cruise × the rest of cruiseMin
 *             (P_cruise = trimmed airplane-mode power at the design speed; the flown steady cruise agrees
 *             within 0.1 %); else P_cruise × cruiseMin
 *   land      flown 'land' phase if it started within 1.5 m of climbAltM; else (P_h + ΔP_desc)·t at
 *             control.landDescent down to finalDescentAltM, then control.landFinalDescent
 * A flown summary is used only if the mission finished without a crash and flew both transitions.
 * batteryMarginPct = 100·(availableWh / totalWh − 1): > 0 means the pack covers the reference mission with the
 * reserve intact. Returns { totalWh, vtolWh, cruiseWh, segments[{ id, label, wh, s, source }], source
 * ('flown' | 'estimate' | 'mixed'), cruiseWhPerKm, availableWh, batteryMarginPct, reference }.
 */
export function missionEnergy(model, opts = {}) {
  const M = { ...REFERENCE_MISSION, ...(opts.mission || {}) };
  const ph = opts.pHover, pc = opts.pCruise;
  const V = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  if (!Number.isFinite(ph) || !Number.isFinite(pc)) return { totalWh: null, reason: !Number.isFinite(ph) ? 'no hover power' : 'no cruise power', segments: [], reference: M };
  const c = model.control || {};
  const he = opts.hoverEff || null;
  const vClimb = c.takeoffClimb ?? 2, vDesc = c.landDescent ?? 1, vFinal = c.landFinalDescent ?? 0.6;
  const tr = opts.transition || {};
  const seg = {};
  const put = (id, label, wh, s, source) => { seg[id] = { id, label, wh, s, source }; };
  // --- estimates
  {
    const tClimb = M.climbAltM / vClimb;
    put('takeoff', `take-off + climb to ${M.climbAltM} m`, (ph * M.spinupS + (ph + verticalPowerDelta(he, vClimb)) * tClimb) / 3600, M.spinupS + tClimb, 'estimate');
    put('holdTakeoff', 'hover hold after climb', (ph * M.holdAfterTakeoffS) / 3600, M.holdAfterTakeoffS, 'estimate');
    put('front', 'front transition', Number.isFinite(tr.frontWh) ? tr.frontWh : null, tr.frontS ?? null, 'estimate');
    put('cruise', `cruise ${M.cruiseMin} min at ${V} m/s`, (pc * M.cruiseMin * 60) / 3600, M.cruiseMin * 60, 'estimate');
    put('back', 'back transition', Number.isFinite(tr.backWh) ? tr.backWh : null, tr.backS ?? null, 'estimate');
    put('holdLanding', 'hover hold before descent', (ph * M.holdBeforeLandingS) / 3600, M.holdBeforeLandingS, 'estimate');
    const hf = Math.min(M.finalDescentAltM, M.climbAltM), t1 = (M.climbAltM - hf) / vDesc, t2 = hf / vFinal;
    put('land', 'descent + landing', ((ph + verticalPowerDelta(he, -vDesc)) * t1 + (ph + verticalPowerDelta(he, -vFinal)) * t2) / 3600, t1 + t2, 'estimate');
  }
  // --- flown overrides
  const f = opts.flown;
  let flownUsed = false;
  if (f && f.finished && !f.crashed && f.front && f.back && Array.isArray(f.phases)) {
    const ph_ = f.phases;
    const of = (n) => ph_.filter((p) => p.name === n);
    const sumE = (l) => l.reduce((a, p) => a + p.energyWh, 0), sumT = (l) => l.reduce((a, p) => a + p.duration, 0);
    const to = of('takeoff'), hv = of('hover'), fr = of('front'), cr = of('cruise'), bk = of('back'), ld = of('land');
    if (to.length && Math.abs(to[to.length - 1].altEnd - M.climbAltM) < 1.5) { put('takeoff', seg.takeoff.label, sumE(to), sumT(to), 'flown'); flownUsed = true; }
    const meanP = (p) => (p && p.duration > 0.5 ? (p.energyWh * 3600) / p.duration : null);
    const h1 = meanP(hv[0]), h2 = meanP(hv[hv.length - 1]);
    if (Number.isFinite(h1)) put('holdTakeoff', seg.holdTakeoff.label, (h1 * M.holdAfterTakeoffS) / 3600, M.holdAfterTakeoffS, 'flown');
    if (Number.isFinite(h2) && hv.length > 1) put('holdLanding', seg.holdLanding.label, (h2 * M.holdBeforeLandingS) / 3600, M.holdBeforeLandingS, 'flown');
    if (fr.length) { put('front', seg.front.label, sumE(fr), sumT(fr), 'flown'); flownUsed = true; }
    if (bk.length) { put('back', seg.back.label, sumE(bk), sumT(bk), 'flown'); flownUsed = true; }
    const tc = sumT(cr), tReq = M.cruiseMin * 60;
    if (cr.length && tc < tReq) put('cruise', seg.cruise.label, sumE(cr) + (pc * (tReq - tc)) / 3600, tReq, 'flown + trim');
    if (ld.length && Math.abs(ld[0].altStart - M.climbAltM) < 1.5) { put('land', seg.land.label, sumE(ld), sumT(ld), 'flown'); flownUsed = true; }
  }
  const segments = ['takeoff', 'holdTakeoff', 'front', 'cruise', 'back', 'holdLanding', 'land'].map((k) => seg[k]);
  const missing = segments.filter((s) => !Number.isFinite(s.wh));
  const totalWh = missing.length ? null : segments.reduce((a, s) => a + s.wh, 0);
  const cruiseWh = seg.cruise.wh;
  const srcs = new Set(segments.filter((s) => s.id !== 'cruise').map((s) => (s.source === 'estimate' ? 'estimate' : 'flown')));
  const avail = opts.availableWh;
  return {
    totalWh, cruiseWh, vtolWh: Number.isFinite(totalWh) ? totalWh - cruiseWh : null, cruiseV: V, cruiseMin: M.cruiseMin,
    segments, source: srcs.size === 1 ? [...srcs][0] : 'mixed', flownUsed,
    cruiseWhPerKm: pc / (3.6 * V),
    availableWh: Number.isFinite(avail) ? avail : null,
    batteryMarginPct: Number.isFinite(avail) && totalWh > 0 ? 100 * (avail / totalWh - 1) : null,
    missing: missing.map((s) => s.id), reference: M,
  };
}

// ------------------------------------------------------------------------------- pack thermal model

/**
 * Lumped pack thermal model defaults (research 01 §5.3): C = n_cells · m_cell · c_p with c_p = 1050 J/(kg·K)
 * (cells only: holders/wrap/BMS add a few % — neglected), hA = n_cells · 0.02 W/K (insulated pack inside the
 * fuselage; research range 0.01–0.03 W/K per cell; constant: forced convection inside the bay is not modelled).
 */
export const PACK_THERMAL_DEFAULTS = Object.freeze({ cpCellJkgK: 1050, hACellWK: 0.02 });

/**
 * Pack thermal model  C dT/dt = I² R_cells(T, SoC) − hA (T − T_amb)   (entropic heat neglected; the wiring
 * resistance heats the leads, not the cells, and is excluded).
 * Uses battery.js packThermal(spec) → { heatCapJK, hAWK } and packTempRate(T, I, T_amb, spec, soc) → dT/dt when the
 * physics module exports them (feature-detected), else the same lumped model implemented here with
 * PACK_THERMAL_DEFAULTS and R_cell = cellR0 · resistanceFactor(T) · socResistanceFactor(SoC) (battery.js).
 * override { heatCapJK, hAWK } forces the local model with those parameters (tests, sensitivity).
 * Returns { source, heatCapJK, hAWK, tauS, rate(T, I, T_amb, soc) → K/s }.
 */
export function packThermalModel(spec, override = null) {
  const api = typeof BATTERY.packThermal === 'function' && typeof BATTERY.packTempRate === 'function';
  const S = spec.S ?? 6, P = spec.P ?? 1, n = S * P;
  const chem = BATTERY.CHEMISTRY?.[spec.chemistry] ? spec.chemistry : 'liion';
  const C = BATTERY.CHEMISTRY?.[chem] || {};
  if (api && !override) {
    const p = BATTERY.packThermal(spec);
    return { source: 'physics/battery.js packThermal/packTempRate', heatCapJK: p.heatCapJK, hAWK: p.hAWK, tauS: p.heatCapJK / p.hAWK, rate: (T, I, Ta, soc) => BATTERY.packTempRate(T, I, Ta, spec, soc) };
  }
  const cellAh = spec.cellAh ?? C.cellAh ?? 4.5;
  const cellMass = spec.cellMass ?? C.cellMass ?? (C.cellMassPerAh ?? 0.0206) * cellAh;
  const heatCapJK = override?.heatCapJK ?? n * cellMass * PACK_THERMAL_DEFAULTS.cpCellJkgK;
  const hAWK = override?.hAWK ?? n * PACK_THERMAL_DEFAULTS.hACellWK;
  const R25 = spec.cellR0 ?? C.cellR0 ?? 0.012, B = spec.arrheniusB ?? 2000;
  const rate = (T, I, Ta, soc = 0.5) => {
    const Rc = R25 * BATTERY.resistanceFactor(T, B) * BATTERY.socResistanceFactor(soc);
    return (I * I * (S / P) * Rc - hAWK * (T - Ta)) / heatCapJK;
  };
  return { source: override ? 'local lumped model (override)' : 'local lumped model (performance.js; battery.js exports no packThermal)', heatCapJK, hAWK, tauS: heatCapJK / hAWK, rate };
}

/**
 * Battery helper at an arbitrary pack temperature: createBattery(spec, T) on a 0.5 °C grid (cached), linear
 * interpolation of capacity, OCV and resistance between the two neighbours. SoC is tracked as used charge:
 * SoC = 1 − usedAh / capacityAh(T) (as the simulator does), so capacity "returns" as the pack warms.
 */
function thermalBattery(spec) {
  const H = 0.5, cache = new Map();
  const get = (k) => { let b = cache.get(k); if (!b) { b = createBattery(spec, k * H); cache.set(k, b); } return b; };
  return (T) => {
    const x = T / H, k = Math.floor(x), w = x - k, a = get(k), b = get(k + 1);
    return {
      tempC: T, capacityAh: a.capacityAh + w * (b.capacityAh - a.capacityAh), cutoffV: a.cutoffV, maxCurrent: a.maxCurrent,
      packOCV: (s) => a.packOCV(s) + w * (b.packOCV(s) - a.packOCV(s)),
      packR: (s) => a.packR(s) + w * (b.packR(s) - a.packR(s)),
    };
  };
}

/** SoC at which the loaded voltage at current I reaches the cutoff (bisection on a thermalBattery state). */
function socAtCutoffOf(b, I) {
  const Vc = b.cutoffV, v = (s) => b.packOCV(s) - I * b.packR(s);
  if (v(1) <= Vc) return 1;
  if (v(0) >= Vc) return 0;
  let lo = 0, hi = 1;
  for (let it = 0; it < 50; it++) { const m = 0.5 * (lo + hi); if (v(m) > Vc) hi = m; else lo = m; }
  return 0.5 * (lo + hi);
}

/**
 * Endurance with pack self-heating (same mission and reserve rule as enduranceEstimate, transitions as
 * equivalent hover time): time-marches used charge and pack temperature (Heun, 1 s in hover, opts.dtCruise =
 * 5 s in cruise) with the battery's capacity and resistance at the CURRENT pack temperature and the lumped
 * thermal model (packThermalModel), ambient = env.tempC (air density of the powers given / trimmed there).
 * The cruise ends at the latest time from which the landing segment still ends with SoC ≥ s_cut + reserveFrac·
 * (1 − s_cut), s_cut = cutoff SoC at the landing-hover current P_h/V_cut AT THE LANDING PACK TEMPERATURE, and
 * the loaded voltage never drops below the cutoff on the way.
 * opts: { cruiseV, pHover, pCruise, transitionEnergyWh = 0, hoverTimeS = 90, reserveFrac = 0.2,
 *         packTempC0 (default ambient), thermal (override { heatCapJK, hAWK }), dtCruise = 5, ctx, batterySpec }
 * Returns { feasible, reason, cruiseMinutes, totalMinutes, rangeKm, ambientC, packTempStartC, packTempLandC (at
 * the start of the landing segment), packTempEndC, packTempMaxC, packTempMinC, socEnd, socCut, thermal: { source,
 * heatCapJK, hAWK, tauS }, hoverPowerW, cruisePowerW }.
 */
export function enduranceThermal(model, env = {}, opts = {}) {
  const Ta = env.tempC ?? 15;
  const spec = opts.batterySpec || model.battery;
  const cruiseV = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  const { hoverTimeS = 90, reserveFrac = 0.2, transitionEnergyWh = 0 } = opts;
  let ph = opts.pHover, pc = opts.pCruise;
  if (!Number.isFinite(ph) || !Number.isFinite(pc)) {
    const ctx = opts.ctx && opts.ctx.model === model && opts.ctx.tempC === Ta ? opts.ctx : makeTrimContext(model, env);
    if (!Number.isFinite(ph)) ph = trimHover(ctx).Pbus;
    if (!Number.isFinite(pc)) { const r = cruiseTrim(model, env, cruiseV, ctx); pc = r ? r.Pbus : NaN; }
  }
  const T0 = opts.packTempC0 ?? Ta;
  const th = spec ? packThermalModel(spec, opts.thermal || null) : null;
  const base = { feasible: false, cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, ambientC: Ta, packTempStartC: T0, cruiseV, hoverPowerW: ph, cruisePowerW: pc, thermal: th && { source: th.source, heatCapJK: th.heatCapJK, hAWK: th.hAWK, tauS: th.tauS } };
  if (!spec) return { ...base, reason: 'no battery' };
  if (!Number.isFinite(ph) || !Number.isFinite(pc)) return { ...base, reason: !Number.isFinite(ph) ? 'no hover trim' : `no fixed-wing trim at ${cruiseV} m/s` };
  const batAt = thermalBattery(spec);
  const Vcut = batAt(T0).cutoffV;
  const dtC = opts.dtCruise ?? 5;
  const deriv = (q, T, P) => {
    const b = batAt(T), soc = 1 - q / b.capacityAh;
    const I = packCurrent(b, soc, P);
    return { I, V: b.packOCV(soc) - I * b.packR(soc), dq: I / 3600, dT: Number.isFinite(I) ? th.rate(T, I, Ta, soc) : NaN };
  };
  // one Heun step; null if the pack cannot deliver P or the loaded voltage is below the cutoff
  const step = (s, P, dt) => {
    const a = deriv(s.q, s.T, P);
    if (!Number.isFinite(a.I) || a.V < Vcut - 1e-9) return null;
    const b = deriv(s.q + a.dq * dt, s.T + a.dT * dt, P);
    if (!Number.isFinite(b.I) || b.V < Vcut - 1e-9) return null;
    const T = s.T + 0.5 * (a.dT + b.dT) * dt;
    return { q: s.q + 0.5 * (a.dq + b.dq) * dt, T, t: s.t + dt, Tmax: Math.max(s.Tmax, T), Tmin: Math.min(s.Tmin, T) };
  };
  const run = (s, P, t, dt) => {
    if (!(t > 0)) return s;
    const n = Math.max(1, Math.ceil(t / dt - 1e-9)), h = t / n;
    for (let i = 0; i < n && s; i++) s = step(s, P, h);
    return s;
  };
  const tTr = transitionEnergyWh > 0 ? (transitionEnergyWh * 3600) / ph : 0;
  const tSeg = hoverTimeS / 2 + tTr / 2;
  const s0 = { q: 0, T: T0, t: 0, Tmax: T0, Tmin: T0 };
  const sC0 = run(s0, ph, tSeg, 1);
  if (!sC0) return { ...base, reason: 'take-off segment: the pack cannot deliver the hover power above the cutoff voltage' };
  const land = (s) => {
    const e = run(s, ph, tSeg, 1);
    if (!e) return { margin: -1, e: null };
    const b = batAt(e.T), sCut = socAtCutoffOf(b, ph / Vcut), soc = 1 - e.q / b.capacityAh;
    return { margin: soc - (sCut + reserveFrac * (1 - sCut)), e, sCut, soc };
  };
  // cruise states every dtC until the cutoff (or 6 h)
  const states = [sC0];
  for (let s = sC0; s && s.t - sC0.t < 6 * 3600;) {
    s = step(s, pc, dtC);
    if (!s) break;
    states.push(s);
    if (states.length % 12 === 0 && land(s).margin < -0.05) break;   // well past the end (margin falls monotonically)
  }
  if (land(sC0).margin < 0) return { ...base, reason: 'no energy left for cruise after hover, transitions and reserve', packTempMaxC: sC0.Tmax };
  let lo = 0, hi = states.length - 1;
  if (land(states[hi]).margin >= 0) lo = hi;
  else while (hi - lo > 1) { const m = (lo + hi) >> 1; if (land(states[m]).margin >= 0) lo = m; else hi = m; }
  // refine within the last cruise step
  let sEnd = states[lo];
  if (lo < states.length - 1) {
    let a = 0, b = dtC;
    for (let it = 0; it < 18; it++) {
      const m = 0.5 * (a + b), s = step(states[lo], pc, m);
      if (s && land(s).margin >= 0) a = m; else b = m;
    }
    if (a > 0) sEnd = step(states[lo], pc, a) || states[lo];
  }
  const L = land(sEnd);
  const tCr = sEnd.t - sC0.t;
  const fin = L.e || sEnd;
  return {
    ...base, feasible: tCr > 0, reason: tCr > 0 ? null : 'no energy left for cruise after hover, transitions and reserve',
    cruiseMinutes: tCr / 60, totalMinutes: (hoverTimeS + tTr + tCr) / 60, rangeKm: (tCr * cruiseV) / 1000,
    packTempLandC: sEnd.T, packTempEndC: fin.T, packTempMaxC: fin.Tmax, packTempMinC: fin.Tmin, socEnd: L.soc ?? null, socCut: L.sCut ?? null,
  };
}

/**
 * Cold-weather endurance at the SKY3-008 corner (default −10 °C air): cold-soaked pack (starts at ambient), pre-
 * warmed pack (starts at prewarmC = +20 °C: kept in a heated / insulated box until take-off), both with self-
 * heating (enduranceThermal), and the isothermal lower bound (pack at ambient throughout: enduranceBudget).
 * Powers at the cold air density: pass pHover / pCruise from a trim at that temperature (enduranceStudy's case)
 * or they are trimmed here. transitionEnergyWh: at that temperature.
 * opts: { tempC = −10, prewarmC = 20, cruiseV, pHover, pCruise, transitionEnergyWh, hoverTimeS, reserveFrac, thermal }
 */
export function coldEnduranceStudy(model, env = {}, opts = {}) {
  const tempC = opts.tempC ?? -10, prewarmC = opts.prewarmC ?? 20;
  const e2 = { ...env, tempC };
  const cruiseV = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  let ph = opts.pHover, pc = opts.pCruise;
  if (!Number.isFinite(ph) || !Number.isFinite(pc)) {
    const ctx = makeTrimContext(model, e2);
    if (!Number.isFinite(ph)) ph = trimHover(ctx).Pbus;
    if (!Number.isFinite(pc)) { const r = cruiseTrim(model, e2, cruiseV, ctx); pc = r ? r.Pbus : NaN; }
  }
  const base = { cruiseV, pHover: ph, pCruise: pc, transitionEnergyWh: opts.transitionEnergyWh ?? 0, hoverTimeS: opts.hoverTimeS, reserveFrac: opts.reserveFrac, thermal: opts.thermal };
  const soaked = enduranceThermal(model, e2, { ...base, packTempC0: tempC });
  const prewarmed = enduranceThermal(model, e2, { ...base, packTempC0: prewarmC });
  const isothermal = model.battery ? enduranceBudget(createBattery(model.battery, tempC), { ...base, tempC }) : null;
  return { tempC, prewarmC, soaked, prewarmed, isothermal, thermal: soaked.thermal };
}

/** Light thermal context (density + battery) when no trim context is given. */
function thermal(model, env, ctx) {
  if (ctx) return ctx;
  const tempC = env.tempC ?? 15;
  const atmo = atmosphereFromSurfaceTemp(tempC, env.elevation ?? 0, env.heightAGL ?? 30);
  return { model, rho: atmo.rho, tempC, battery: model.battery ? createBattery(model.battery, tempC) : null, W: model.mass * G0 };
}

/**
 * Static thrust-to-weight (SKY3-009): every hover-capable rotor (role ≠ 'cruise') at full throttle, from
 * the motor/propeller torque equilibrium at the bus voltage (propulsion.fullThrottleOmega: Kt·(min((V −
 * ΩKt)/Rm, Imax) − I0) = Q_BEMT(Ω), static, ρ of the environment), with the pack sag at the resulting bus
 * current solved as a fixed point V = OCV(soc) − I_bus R_pack(soc, T). Mid-charge (soc 0.5) by default.
 * twBalanced = min_i T_i / T_hover,i with the builder's moment-balanced hover shares (first rotor to saturate).
 * Returns { tw (with sag), twNoSag, twBalanced, perRotorN, totalN, Vbus, Ibus, cellCurrentA, maxCellA,
 *           currentLimitOk, motorCurrentLimited, soc, tempC, rho }.
 */
export function staticThrustToWeight(model, env = {}, opts = {}) {
  const c = thermal(model, env, opts.ctx);
  const soc = opts.soc ?? 0.5;
  const bat = c.battery;
  const W = model.mass * G0;
  const use = model.rotors.map((r) => r.role !== 'cruise');
  const avW = model.avionicsPowerW || 0;
  const OCV = bat ? bat.packOCV(soc) : 22.2, R = bat ? bat.packR(soc) : 0;
  const solve = (V) => {
    let I = 0, Tsum = 0, limited = false;
    const per = model.rotors.map((r, i) => {
      if (!use[i]) return 0;
      const Om = fullThrottleOmega(r, V, c.rho);
      const Kt = kvToKt(r.motor.Kv);
      const Im = Math.min((V - Om * Kt) / r.motor.Rm, r.motor.Imax ?? 1e9);
      if (r.motor.Imax && (V - Om * Kt) / r.motor.Rm >= r.motor.Imax) limited = true;
      I += Math.max(0, Im) / Math.min(1, r.escEff > 0 ? r.escEff : 0.95);
      const T = rotorAero(r, Om, [0, 0, 0], r.axis, c.rho).T;
      Tsum += T;
      return T;
    });
    return { per, Tsum, I: I + avW / Math.max(1, V), limited };
  };
  const noSag = solve(OCV);
  let V = OCV, s = noSag;
  if (opts.sag !== false && R > 0) {
    for (let it = 0; it < 40; it++) {
      const Vn = Math.max(0.3 * OCV, OCV - s.I * R);
      if (Math.abs(Vn - V) < 1e-4) { V = Vn; break; }
      V = 0.5 * (V + Vn);
      s = solve(V);
    }
    s = solve(V);
  }
  const shares = model.derived?.hoverShares;
  let bal = Infinity;
  if (shares) shares.forEach((sh, i) => { if (use[i] && sh > 1e-3 * W) bal = Math.min(bal, s.per[i] / sh); });
  const maxCellA = bat ? bat.maxCurrent / bat.P : null;
  return {
    tw: s.Tsum / W, twNoSag: noSag.Tsum / W, twBalanced: Number.isFinite(bal) ? bal : null,
    perRotorN: s.per, totalN: s.Tsum, Vbus: V, VbusNoSag: OCV, Ibus: s.I, cellCurrentA: bat ? s.I / bat.P : null, maxCellA,
    currentLimitOk: bat ? s.I <= bat.maxCurrent : null, motorCurrentLimited: s.limited, soc, tempC: c.tempC, rho: c.rho,
  };
}

/**
 * Steady-wind hover authority (SKY3-008/009 "hold hover in 10 m/s gusts"): trim at zero ground speed in a
 * steady wind of V m/s (aerodynamically the same as steady flight at V), with the attitude limited to the
 * controller's multicopter lean limit control.tiltMaxDeg around the hover attitude.
 *   head: wind on the nose. Hover/transition configurations are allowed (χ candidates for tilt-rotors and
 *         tilt-wings — a tilt-wing must tilt its wing into the wind, its hover pose is broadside to it —,
 *         pusher for the quadplane, pitch-over for the tailsitter), all rotors available.
 *         Nose-up tailsitter: the wind on the belly (lean forward, θ < 90°) and on the BACK (upper surface:
 *         lean back past vertical, θ > 90°, trimmed with the relative wind from −x) are both searched and the
 *         better one is reported (head.face 'belly' | 'back'; other types 'nose').
 *   side: wind from the right (world y) in the hover configuration: lean by roll φ (tailsitter: about body
 *         z, ψ_b; for a nose-up tailsitter this is wind along the span, its best orientation).
 * ok = the aircraft can hold in at least one orientation (it can yaw to it); allDirOk = in both.
 * worstMargin = min over the two orientations of the thrust margin (1 − max T_i/T_max,i), 0 for an orientation
 * without a trim (the aircraft must then weathervane); bestMargin = max over the feasible ones (null if none).
 * The steady trim is a necessary condition — the flown hover-gust mission measures the dynamic hold.
 */
export function windHoverCheck(model, env = {}, opts = {}) {
  const ctx = getCtx(model, env, opts.ctx);
  const V = opts.V ?? 10;
  const tm = (model.control?.tiltMaxDeg ?? 30) * DEG;
  const type = model.vtolType;
  const ts = type === 'tailsitter';
  const th0 = ts ? 90 * DEG : 0;
  const thR = [th0 - tm, th0 + tm];
  const better = (a, r) => !a || (r.feasible && (!a.feasible || r.Pbus < a.Pbus)) || (!a.feasible && !r.feasible && r.residualN < a.residualN);
  const summ = (r) => r && {
    feasible: r.feasible, Pbus: r.Pbus, chi: r.chi, thetaDeg: r.theta / DEG, phiDeg: r.phi / DEG, psiBDeg: r.psiB / DEG, thrustMargin: r.thrustMargin, face: r.face ?? null,
    satRotor: r.satRotor, satSurface: r.satSurface, converged: r.converged, thrust: r.thrust, servoDeg: r.servo.map((x) => x / DEG),
  };
  let head = null;
  const chis = ctx.transTilts.length ? (type === 'tiltwing' ? [0, 0.25, 0.5] : [0, 1 / 6, 1 / 3, 1 / 2]) : [0];
  const thetas = ts ? [th0 - 10 * DEG, th0 - 25 * DEG] : [-4 * DEG, 6 * DEG];
  for (const chi of chis) {
    for (const t of thetas) {
      const r = trimAt(ctx, { V, chi, mode: 'all', theta: t, thetaRange: thR, iterations: 16 });
      r.face = ts ? 'belly' : 'nose';
      if (better(head, r)) head = r;
      if (r.feasible) break;
    }
  }
  if (ts) {
    // wind on the back of the nose-up tailsitter: lean back past vertical (θ0 = 100°, 115°)
    for (const t of [th0 + 10 * DEG, th0 + 25 * DEG]) {
      const r = trimAt(ctx, { V, chi: 0, mode: 'all', airDir: '-x', theta: t, thetaRange: thR, iterations: 16 });
      r.face = 'back';
      if (better(head, r)) head = r;
      if (r.feasible) break;
    }
  }
  const sideOpts = ts ? { freePsiB: true, psiBRange: [-tm, tm], psiB: -8 * DEG } : { freePhi: true, phiRange: [-tm, tm], phi: -8 * DEG };
  const side = trimAt(ctx, { V, chi: 0, mode: 'all', airDir: 'y', theta: th0, thetaRange: thR, iterations: 16, ...sideOpts });
  const mg = (r) => (r && r.feasible ? Math.max(0, r.thrustMargin) : 0);
  const feas = [head, side].filter((r) => r && r.feasible);
  return {
    V, tiltMaxDeg: tm / DEG, head: summ(head), side: summ(side), ok: feas.length > 0, allDirOk: !!(head?.feasible && side?.feasible),
    worstMargin: Math.min(mg(head), mg(side)), bestMargin: feas.length ? Math.max(...feas.map(mg)) : null,
  };
}

/**
 * Transition corridor: feasibility and power of steady level trim over a (V, χ) grid (χ = transition
 * tilt fraction, all rotors available, tilts allocatable ±20° around the schedule, θ free in the same window
 * the power curve uses). Layout feasible[iTilt][iV], power[iTilt][iV] (W or null), theta[iTilt][iV] (deg).
 * Designs without a transition tilt (quadplane, tailsitter) have identical rows: one row is computed and
 * replicated. opts: { vGrid, tiltGrid, ctx }
 */
export function transitionCorridor(model, env = {}, opts = {}) {
  const ctx = getCtx(model, env, opts.ctx);
  const v = opts.vGrid || [0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22];
  const chis = opts.tiltGrid || [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
  const type = model.vtolType;
  const ts = type === 'tailsitter';
  const thetaRange = ts ? undefined : type === 'tiltwing' ? undefined : type === 'standard' ? [-8 * DEG, 16 * DEG] : [-6 * DEG, 10 * DEG];
  const base = (V, chi) => ({ V, chi, mode: 'all', theta: ts ? (V < 8 ? 80 : 20) * DEG : 2 * DEG, thetaRange, iterations: 12 });
  const row = (chi) => {
    const cells = [];
    let warm = null;
    for (const V of v) {
      const b0 = base(V, chi);
      let r = trimAt(ctx, { ...b0, warm });
      if (!r.feasible && warm) { const c2 = trimAt(ctx, b0); if (c2.feasible || c2.residualN < r.residualN) r = c2; }
      if (!r.feasible && ts) { const c3 = trimAt(ctx, { ...b0, theta: (V < 8 ? 45 : 60) * DEG }); if (c3.feasible) r = c3; }
      cells.push(r);
      warm = r.feasible ? r.warm : null;
    }
    return cells;
  };
  const noTilt = ctx.transTilts.length === 0;
  const grid = noTilt ? [row(0)] : chis.map((chi) => row(chi));
  // second pass: an infeasible cell next to a feasible one is retried warm-started from that neighbour
  // (the forward sweep restarts cold after a gap, and a cold start can miss a feasible trim)
  for (let i = 0; i < grid.length; i++) {
    for (let j = v.length - 1; j >= 0; j--) {
      if (grid[i][j].feasible) continue;
      const nb = [[i, j + 1], [i - 1, j], [i + 1, j], [i, j - 1]].filter(([a, b]) => a >= 0 && a < grid.length && b >= 0 && b < v.length && grid[a][b].feasible);
      for (const [a, b] of nb) {
        const r = trimAt(ctx, { ...base(v[j], noTilt ? 0 : chis[i]), warm: grid[a][b].warm });
        if (r.feasible) { grid[i][j] = r; break; }
      }
    }
  }
  const feasible = [], power = [], theta = [];
  for (let i = 0; i < chis.length; i++) {
    const cells = grid[noTilt ? 0 : i];
    feasible.push(cells.map((r) => r.feasible));
    power.push(cells.map((r) => (r.feasible ? r.Pbus : null)));
    theta.push(cells.map((r) => (r.feasible ? r.theta / DEG : null)));
  }
  const tj = tiltIndex(ctx);
  const s = tj >= 0 ? model.servos[tj] : null;
  const tiltDeg = chis.map((c) => (s && !noTilt ? ((s.hoverAngle ?? 0) + c * ((s.cruiseAngle ?? s.hoverAngle ?? 0) - (s.hoverAngle ?? 0))) / DEG : c * 90));
  return { v, chi: chis, tiltDeg, feasible, power, theta, rowsIdentical: noTilt };
}
