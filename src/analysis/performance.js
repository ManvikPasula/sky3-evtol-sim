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
// ENDURANCE (enduranceEstimate) — charge-based, to the cutoff voltage (see the function header).
//
// COST. powerCurve ≈ 0.2–0.8 s per preset in Node (27 airspeeds, warm-started trims); everything in this
// file is synchronous. In the browser call it from a module Web Worker (src/ui/analysisView.js does), or use
// the onPoint callback / tradestudy.evaluateAllAsync to report progress between presets.

import { G0, DEG, clamp } from '../core/math.js';
import { rotorAero } from '../physics/rotor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { kvToKt } from '../physics/motor.js';
import { createBattery } from '../physics/battery.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { makeTrimContext, bestTrimAt, trimAt, trimHover, fwTrim } from './trim.js';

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
    vBestEnduranceConstrained: null, pAtVbeConstrained: null, vBestRangeConstrained: null, pAtVbrConstrained: null, vbeConstraintActive: false, vMaxFw: null, cruiseV: model.control?.cruiseSpeed ?? 17, pCruise: null, cruise: null,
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
      out.cruise = { V: vc, Pbus: rc.Pbus, thetaDeg: rc.theta / DEG, alphaDeg: rc.alphaWing / DEG, thrust: rc.thrust, rpm: rc.rpm, dragN: rc.dragN, propPowerW: rc.propPowerW, thrustMargin: rc.thrustMargin, servoDeg: rc.servo.map((x) => x / DEG) };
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
  const frontJ = integ(vT) / aF + (0.5 * model.mass * vT * vT) / eta + P(vT) * (tr.p2Dur ?? 1);
  const backJ = integ(vC) / aB;
  return { frontWh: frontJ / 3600, backWh: backJ / 3600, totalWh: (frontJ + backJ) / 3600, frontS: vT / aF + (tr.p2Dur ?? 1), backS: vC / aB, vTrans: vT, etaPropulsive: eta, method: 'power-curve integral' };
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
 * opts: { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, soc0 = 1, ctx, pHover, pCruise }
 */
export function enduranceEstimate(model, env = {}, opts = {}) {
  const { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, soc0 = 1 } = opts;
  const ctx = getCtx(model, env, opts.ctx);
  const bat = ctx.battery;
  const fail = (reason, extra = {}) => ({ feasible: false, reason, cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, usableWh: bat ? bat.usableWh : 0, budget: null, tempC: ctx.tempC, cruiseV, ...extra });
  if (!bat) return fail('no battery');
  const ph = opts.pHover ?? trimHover(ctx).Pbus;
  let pc = opts.pCruise;
  if (pc == null) { const r = cruiseTrim(model, env, cruiseV, ctx); pc = r ? r.Pbus : null; }
  if (!Number.isFinite(ph)) return fail('no hover trim');
  if (!Number.isFinite(pc)) return fail(`no fixed-wing trim at ${cruiseV} m/s`, { hoverPowerW: ph });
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
    usableWh: hoverWh + transitionWh + cruiseWh + reserveWh, usableWh1C: bat.usableWh, nominalWh: bat.nominalWh,
    cruisePowerW: pc, hoverPowerW: ph, cruiseV, tempC: ctx.tempC,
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
 *   side: wind from the right (world y) in the hover configuration: lean by roll φ (tailsitter: about body
 *         z, ψ_b; for a nose-up tailsitter this is wind along the span, its best orientation).
 * ok = the aircraft can hold in at least one orientation (it can yaw to it); allDirOk = in both.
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
    feasible: r.feasible, Pbus: r.Pbus, chi: r.chi, thetaDeg: r.theta / DEG, phiDeg: r.phi / DEG, psiBDeg: r.psiB / DEG, thrustMargin: r.thrustMargin,
    satRotor: r.satRotor, satSurface: r.satSurface, converged: r.converged, thrust: r.thrust, servoDeg: r.servo.map((x) => x / DEG),
  };
  let head = null;
  const chis = ctx.transTilts.length ? (type === 'tiltwing' ? [0, 0.25, 0.5] : [0, 1 / 6, 1 / 3, 1 / 2]) : [0];
  const thetas = ts ? [th0 - 10 * DEG, th0 - 25 * DEG] : [-4 * DEG, 6 * DEG];
  for (const chi of chis) {
    for (const t of thetas) {
      const r = trimAt(ctx, { V, chi, mode: 'all', theta: t, thetaRange: thR, iterations: 16 });
      if (better(head, r)) head = r;
      if (r.feasible) break;
    }
  }
  const sideOpts = ts ? { freePsiB: true, psiBRange: [-tm, tm], psiB: -8 * DEG } : { freePhi: true, phiRange: [-tm, tm], phi: -8 * DEG };
  const side = trimAt(ctx, { V, chi: 0, mode: 'all', airDir: 'y', theta: th0, thetaRange: thR, iterations: 16, ...sideOpts });
  return { V, tiltMaxDeg: tm / DEG, head: summ(head), side: summ(side), ok: !!(head?.feasible || side?.feasible), allDirOk: !!(head?.feasible && side?.feasible) };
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
