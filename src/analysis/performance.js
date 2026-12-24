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
//   partially converted wing-borne flight, e.g. Osprey nacelles ≈ 30–34° from vertical at 14–22 m/s; audited in
//   conversionCruiseStudy, see CONVERSION-CRUISE AUDIT below) | 'fw'.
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
// CONVERSION-CRUISE AUDIT (conversionCruiseStudy, trimEnergyBreakdown) — why a partially converted tilt-rotor can
//   need less power than airplane mode, checked term by term. For a converged level trim ΣP_shaft = D_airframe·V +
//   rotor losses (ΣF_rotor·v is the airframe drag power; rotor loss = P_shaft − F_rotor·v = induced + profile incl.
//   the H-force work) and P_bus = ΣP_shaft + motor/ESC losses + avionics. Osprey at 17 m/s (Dec 2026): airplane mode
//   292 W — the two 26×12 props (P/D 0.46) need only 2.9 N each, so they turn at J = 0.57, close to their zero-thrust
//   advance ratio (≈ 0.61), CT/σ = 0.012, η = 0.46: 113 W of the 213 W shaft power is blade profile loss (ideal
//   momentum-theory efficiency at that disk loading: 0.99). With the nacelles ≈ 34° from vertical the disks meet the
//   flow at 58° incidence and carry 19 % of the weight plus the thrust at 1760 instead of 2690 rpm (CT/σ 0.075,
//   μ 0.24): rotor profile loss −63 W, rotor induced +7 W, wing induced drag −14 W (wing lift 80 %), motor/ESC −14 W
//   → 208 W. Cross-checks of the rotor part without the rotor.js tables: (1) a blade-element calculation written from
//   scratch (same blade geometry and section coefficients, own solver, uniform Glauert inflow, azimuth averaged)
//   reproduces the table shaft powers within 1 % in axial flow and 5–6 % in the oblique case (tables higher);
//   (2) the textbook estimate κT·v_i + σc̄_d/8·ρA(ΩR)³·F(λ)·(1 + 3 … 4.65 μ²) (closedFormRotorLoss, computed live in
//   trimEnergyBreakdown.rotorLossCheck) gives rotor losses 124 W (airplane) and 45–49 W (conversion) vs the model's
//   114 / 58 W: the textbook saving (−75 … −79 W) is LARGER than the model's (−56 W). The wing's local-q induced drag
//   equals the Trefftz-plane value (no slipstream credit); both rotor operating points lie inside the fully used
//   table grid; the H-force is included. Mechanism check (tradestudy.propMatchingCheck): with only the prop pitch
//   raised 12 → 18 in, the airplane-mode power falls 292 → 211 W while the cheapest converted trim stays 202–209 W —
//   partial conversion recovers the loss of a prop pitched for hover (what a cruise-biased or variable-pitch prop
//   would also do); with this motor more pitch costs T/W (1.88 → 1.72 at 14 in, < 1.8). The nacelle drag bodies are attached to their tilt
//   assembly in the plant (drag tensor and position rotate with the tilt; audit F05), which replaced the earlier
//   analysis-only re-trim (it had lowered the Osprey saving from 28 % to ≈ 24 % at 17 m/s). Not modelled at all: 1P blade
//   and hub loads of rigid fixed-pitch props at μ ≈ 0.24 / 58° incidence (loads, fatigue, noise — not power) and
//   rotor–wing interference on the rotor inflow. The other tilting designs gain nothing (tilt-2p2, tilt-tri,
//   tilt-quad ≤ 0.3 %: their cruise props are sized for cruise) or 1–3 % (tiltwing-tandem at 14–17 m/s: a few degrees
//   of wing incidence let the fuselage fly level and rebalance the tandem lift — incidence trim, not conversion).
//
// COST. powerCurve ≈ 0.2–0.8 s per preset in Node (27 airspeeds, warm-started trims); everything in this
// file is synchronous. In the browser call it from a module Web Worker (src/ui/analysisView.js does), or use
// the onPoint callback / tradestudy.evaluateAllAsync to report progress between presets.

import { G0, DEG, clamp, qRotate } from '../core/math.js';
import { rotorAero, rotorAxisAndHub } from '../physics/rotor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { kvToKt } from '../physics/motor.js';
import * as BATTERY from '../physics/battery.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { makeTrimContext, bestTrimAt, trimAt, trimHover, fwTrim, vtolCandidates, vtolCandidateSpecs, vtolCandidateOptions, pitchScanTrim, evaluateTrim } from './trim.js';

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
    alphaDeg: Number.isFinite(b.alphaWing) ? b.alphaWing / DEG : null, thetaDeg: b.theta / DEG, feasible: true, status: b.status ?? 'feasible',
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

/** Relative tolerance above which a grid point that is more expensive than BOTH neighbours counts as a spurious
 *  local maximum of the minimum-power curve on the rotor-borne / transition branch (repairTransitionBranch). */
export const TRANSITION_BUMP_TOL = 0.03;

/**
 * Repair pass over the hover/transition (rotor-borne or rotor-assisted) branch of the power curve, after the
 * forward sweep. The forward sweep warm-starts each candidate family (χ for tilt-rotors / tilt-wings, starting pitch
 * for tailsitters / quadplanes) only from the next SLOWER speed; where the Gauss–Newton trim fails to converge in a
 * family (rotor wakes sweeping across discrete wing/tail strips make the residual non-smooth: e.g. tilt-2p2 χ = ⅓ at
 * 9 m/s stops at 1.1 N residual, tilt-quad χ = ⅙ at 9 m/s at 0.45 N) the minimum over the remaining families jumps
 * to a much more expensive configuration (tilt-2p2: 533 W at 9 m/s between 455 W at 8 and 264 W at 10 m/s; tilt-quad
 * 944 W between 571 and 593 W) — an optimizer artefact, not a property of the aircraft. The pass:
 *   0. onset corridor (0.65·V_s … V_s + 1.5 step, G14): half-step families trimmed cold, and a downward-speed continuation
 *      of the next faster speed's cheapest solution into its own and the neighbouring families (see the code comment);
 *   1. continuation: at every grid speed where VTOL candidates were evaluated, re-trim the cheapest VTOL
 *      configuration of each neighbouring speed (same family, warm-started from that neighbour's solution), the
 *      faster neighbour first (backward sweep), repeated while anything improves (≤ 2 passes);
 *   2. refinement: where a point is still more expensive than both neighbours by > TRANSITION_BUMP_TOL, the half-
 *      step family members (vtolCandidateSpecs refine) are trimmed too, cold and from the neighbours' solutions.
 * Every accepted point is an ordinary converged, feasible trim of the full model at that speed (same feasibility
 * rules, same fixed-wing-wins-within-1 % selection as bestTrimAt): the pass can only find a cheaper genuine trim, it
 * never smooths or interpolates. Mutates points / vtolBest in place. Cost ≈ 2 trims per transition speed, ≈ 6–11 more
 * per onset-corridor speed (+ ≈ 6 per remaining bump); the power curve takes ≈ 30–70 % longer than with the bump-only rule.
 */
function repairTransitionBranch(ctx, points, fwTrims, vtolBest, evaluated, vtolAll = points.map(() => [])) {
  const n = points.length;
  const tried = points.map(() => new Set());
  const set = (k, r) => {
    const cur = vtolBest[k];
    if (r.feasible) vtolAll[k].push(r);
    if (!r.feasible || (cur && r.Pbus >= cur.Pbus - 1e-9)) return false;
    const V = points[k].V, fw = fwTrims[k];
    r.modeLabel = V < 0.5 ? 'hover' : fw ? 'conversion' : 'transition';
    vtolBest[k] = r;
    const best = fw && fw.Pbus <= 1.01 * r.Pbus ? fw : r;
    points[k] = pointFrom(ctx, V, best, { fw, vtol: r });
    return true;
  };
  const attempt = (k, key, warm, tag) => {
    const sig = `${key}|${tag}`;
    if (tried[k].has(sig)) return false;
    tried[k].add(sig);
    const V = points[k].V;
    const o = vtolCandidateOptions(ctx, V, key);
    if (!o) return false;
    const r = trimAt(ctx, { V, mode: 'all', warm, iterations: 14, ...o });
    r.key = key;
    return set(k, r);
  };
  const seedTag = (j, c = vtolBest[j]) => `${j}:${c.key}:${c.Pbus.toFixed(6)}`;
  // ONSET CORRIDOR (G14): at the evaluated speeds in [0.65·V_s,est, V_s,est + 1.5 step], where the rotor-borne and the
  // wing-assisted equilibria coexist, two fixed-rule multistarts run in addition to the continuation below (before, the
  // half-step families were tried only at a bump, so whether the cheaper branch was found depended on whether a
  // neighbouring point happened to stall the solver: tilt-2p2 10 m/s 410 ↔ 457 W, tilt-quad 10 m/s 310 ↔ 576 W and
  // osprey 10 m/s 188 ↔ 213 W under ±0.2 K ambient perturbations):
  //   a. the half-step family members trimmed cold at every corridor speed;
  //   b. a backward (downward-speed) continuation of the cheapest solution of the next faster speed into its own and the
  //      neighbouring families (±2 steps on the combined standard / half-step grid of χ or starting pitch): the wing-borne
  //      branch is followed down towards its stall fold, where a family's tilt or pitch window can end the branch.
  const vsEst = ctx.model.derived?.vStall ?? 12, stepV = n > 1 ? points[1].V - points[0].V : 1;
  const inCorridor = (k) => evaluated[k] && points[k].V >= 0.65 * vsEst && points[k].V <= vsEst + 1.5 * stepV;
  for (let k = 1; k < n; k++) {
    if (!inCorridor(k)) continue;
    for (const { key } of vtolCandidateSpecs(ctx, points[k].V, { refine: true })) attempt(k, key, null, 'cold');
  }
  const famKeys = (V) => {
    const sp = [...vtolCandidateSpecs(ctx, V), ...vtolCandidateSpecs(ctx, V, { refine: true })];
    const par = (x) => (Number.isFinite(x.o.chi) && x.o.chi > 0 ? x.o.chi : 0) * 1e3 + (x.o.theta ?? 0);   // χ, else starting pitch
    return sp.sort((a, b) => par(a) - par(b)).map((x) => x.key);
  };
  for (let k = n - 1; k >= 1; k--) {
    if (!inCorridor(k) || k + 1 >= n || !vtolBest[k + 1]) continue;
    const sd = vtolBest[k + 1], keys = famKeys(points[k].V), i0 = keys.indexOf(sd.key);
    const near = i0 < 0 ? keys : keys.slice(Math.max(0, i0 - 2), i0 + 3);
    for (const key of near) attempt(k, key, sd.warm, seedTag(k + 1, sd));
  }
  // continuation from the neighbouring speeds: in the onset corridor EVERY feasible configuration family of the
  // neighbours (not only their cheapest), so that a family whose cold start at this speed stopped on a costlier solution,
  // or did not converge, is still followed along its branch (G14: tilt-2p2 χ = ½ at 9–10 m/s, 450 W from the neighbour's
  // solution vs 494–505 W cold); elsewhere (hover / slow transition, one smooth branch) the neighbours' cheapest
  // configuration, as before
  for (let pass = 0; pass < 3; pass++) {
    let changed = false;
    for (let k = n - 1; k >= 1; k--) {
      if (!evaluated[k]) continue;
      const all = inCorridor(k);
      for (const j of [k + 1, k - 1]) {
        if (j < 1 || j >= n || !vtolBest[j]) continue;
        const fams = new Map();
        for (const c of all ? [vtolBest[j], ...vtolAll[j]] : [vtolBest[j]]) if (c && c.feasible && c.key && (!fams.has(c.key) || c.Pbus < fams.get(c.key).Pbus)) fams.set(c.key, c);
        for (const c of fams.values()) if (attempt(k, c.key, c.warm, seedTag(j, c))) changed = true;
      }
    }
    if (!changed) break;
  }
  const P = (k) => (points[k] && points[k].feasible ? points[k].Pbus : Infinity);
  for (let k = 1; k < n - 1; k++) {
    if (!evaluated[k] || !points[k].feasible || points[k].mode === 'fw') continue;
    const nb = Math.max(P(k - 1), P(k + 1));
    if (!(Number.isFinite(nb) && P(k) > (1 + TRANSITION_BUMP_TOL) * nb)) continue;
    for (const { key } of vtolCandidateSpecs(ctx, points[k].V, { refine: true })) {
      attempt(k, key, null, 'cold');
      for (const j of [k - 1, k + 1]) if (j >= 1 && vtolBest[j]) attempt(k, key, vtolBest[j].warm, seedTag(j));
    }
    if (!(P(k) > (1 + TRANSITION_BUMP_TOL) * Math.max(P(k - 1), P(k + 1)))) continue;
    // still a bump: fixed-pitch scan of the neighbours' cheapest families (trim.pitchScanTrim)
    for (const j of [k - 1, k + 1]) {
      const s = j >= 1 ? vtolBest[j] : null;
      if (!s || tried[k].has(`scan|${s.key}`)) continue;
      tried[k].add(`scan|${s.key}`);
      const o = vtolCandidateOptions(ctx, points[k].V, s.key);
      const r = o ? pitchScanTrim(ctx, points[k].V, o, { warm: s.warm }) : null;
      if (r) { r.key = s.key; set(k, r); }
    }
  }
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
  const vtolBest = [], vtolEval = [], vtolAll = [];
  for (let k = 0; k <= n; k++) {
    const V = Math.round(k * step * 1e6) / 1e6;
    const res = bestTrimAt(ctx, V, { warm, vtolWinning });
    vtolWinning = !!res.best && res.best.modeLabel !== 'fw';
    for (const c of res.candidates) if (c.feasible) warm[c.key] = c.warm;
    let p;
    if (res.best) p = pointFrom(ctx, V, res.best, res);
    else {
      // trim status of the infeasible point (G9): 'not-converged' when every configuration failed without an active bound
      const cs = res.candidates.filter(Boolean);
      const st = cs.length && cs.every((c) => c.status === 'not-converged') ? 'not-converged' : 'infeasible';
      p = { V, Pbus: null, mode: 'infeasible', feasible: false, status: st, statusReasons: cs.map((c) => `${c.key ?? c.mode}: ${c.statusReason ?? c.status}`), pFw: null, pVtol: null };
    }
    points.push(p);
    fwTrims.push(res.fw || null);
    vtolBest.push(res.vtol || null);
    vtolEval.push(res.candidates.some((c) => c.key !== 'fw'));
    vtolAll.push(res.candidates.filter((c) => c.key !== 'fw' && c.feasible));
    if (opts.onPoint) opts.onPoint(p, k);
  }
  if (opts.repair !== false) repairTransitionBranch(ctx, points, fwTrims, vtolBest, vtolEval, vtolAll);
  // branch report (G14): the distinct feasible trims found at each grid speed (configuration families and the cruise
  // configuration; solutions within 2 % of power merged), cheapest first — the curve takes the cheapest (same rule as
  // bestTrimAt: the cruise configuration wins within 1 %); several entries mean the speed has several equilibrium branches
  for (let k = 0; k < points.length; k++) {
    const sols = [...(vtolAll[k] || []), ...(fwTrims[k] ? [fwTrims[k]] : [])].filter((r) => r && r.feasible).sort((a, b) => a.Pbus - b.Pbus);
    const br = [];
    for (const r of sols) if (!br.some((b) => Math.abs(b.Pbus - r.Pbus) <= 0.02 * Math.min(b.Pbus, r.Pbus))) br.push({ key: r.key ?? (r.mode === 'fw' ? 'fw' : null), Pbus: r.Pbus });
    points[k].branches = br;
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
      out.cruise = { V: vc, Pbus: rc.Pbus, mode: 'fw', status: rc.status ?? 'feasible', thetaDeg: rc.theta / DEG, alphaDeg: rc.alphaWing / DEG, thrust: rc.thrust, rpm: rc.rpm, dragN: rc.dragN, propPowerW: rc.propPowerW, thrustMargin: rc.thrustMargin, servoDeg: rc.servo.map((x) => x / DEG) };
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

// ------------------------------------------------------------------------------------------ pack budget engine (F20)
//
// Every endurance budget in this file (enduranceBudget / enduranceEstimate = isothermal pack, enduranceThermal = self-
// heating pack) integrates the SAME pack model and operating limits as the simulator's plant (physics audit F02/F19/F20):
//   state  q = conserved charge drawn (Ah; the plant's usedAh) and the pack temperature T (°C; fixed when isothermal);
//   pack   E = battery.ocvQ(q) (OCV from the electrochemical SoC), R = battery.packRQ(q, T), limits = battery.limitsAt(q, T);
//   load   a constant BUS power P (trimmed electrical power incl. avionics); the pack current is the upper (stable) root
//          of P = (E − I·R)·I — the plant's solveBus at an unsaturated point, where the governor ESCs draw constant power.
// FEASIBILITY AT EVERY INTEGRATION STAGE (classical RK4 on (q, T); 1 s steps in hover, 5 s in cruise): the power must be
//   deliverable (E² ≥ 4RP), the deliverable charge not exhausted, the loaded voltage ≥ the OPERATING cutoff V_cut and the
//   pack current ≤ the ENFORCED discharge limit I_dis,max(q, T) (temperature-derated above 60 °C, battery.limitsAt). A
//   stage that violates one ends the segment: the crossing is located by bisection of the failing step (event-handled
//   cutoff, |Δt| ≤ 1e-7 s), not at a step boundary. Operation above the CONTINUOUS rating (possible only below an
//   explicit pulse rating) and pack temperatures above 60 °C (start of the derating) are flagged (limitsOk = false).
// RESERVE (reserveFrac, default 0.2 = SKY3-001) is a CHARGE reserve: at touchdown the charge still deliverable above the
//   operating cutoff while hovering at the landing-hover power P_h at the touchdown pack temperature T_td (frozen),
//       Q_res = q_cut − q_td,   q_cut = battery.chargeAtCutoff(P_h / V_cut, T_td)
//   (at the cutoff point V = V_cut, so the constant-power hover current there is P_h / V_cut), must be ≥ reserveFrac × the
//   mission's usable charge Q_use = q_cut − q_0 (q_0 = charge drawn at take-off). The same reserve is reported as energy
//   (reserveWh = P_h × the hover time it buys, bus side) and as hover minutes (reserve.hoverMinutes, integrated at T_td
//   to the cutoff event). It is neither a 20 % energy nor a 20 % time reserve (those differ: the loaded voltage is lowest
//   at the end); reserve.energyFracOfUsable gives the energy share for requirements phrased that way.
// STATUS: 'complete' (all segments flown within the limits, reserve met, cruise > 0) | 'infeasible' (reason names the
//   segment — take-off, cruise, landing, reserve — and the violated limit) | 'partial' (cruise stopped at the 6 h cap, or
//   the transition energy was not available and is missing from the budget). feasible ⇔ status 'complete'.
// LANDING STATE (landing): charge drawn, SoC (electrochemical / deliverable), pack temperature, hover current and loaded
//   voltage at touchdown; enduranceEstimate / enduranceThermal add the static T/W at that state (staticThrustToWeight,
//   same pack state and limits) — the propulsion capability left for a go-around or a gusty landing.
const BUDGET_DT_HOVER = 1, BUDGET_DT_CRUISE = 5, BUDGET_MAX_CRUISE_S = 6 * 3600, BUDGET_DERATE_C = 60;
const RK4_W = [1 / 6, 1 / 3, 1 / 3, 1 / 6];

/**
 * Pack view in conserved-charge form (battery.js API). A helper without that API (tests' ideal pack, legacy one-SoC
 * objects) is read as SoC = 1 − q / capacityAh with the cutoff voltage (and the reported maxCurrent) as its only limits.
 * heat(T, I, T_amb, q, socDel) → dT/dt, or null (isothermal).
 */
function packView(bat, heat = null) {
  if (bat && typeof bat.ocvQ === 'function' && typeof bat.limitsAt === 'function') {
    const buf = {};
    return {
      qApi: true, cutoffV: bat.cutoffV, capAt: (T) => bat.capacityAhAt(T), nominalAh: bat.nominalAh,
      E: (q) => bat.ocvQ(q), R: (q, T) => bat.packRQ(q, T), limits: (q, T) => bat.limitsAt(q, T, buf),
      qCut: (I, T) => bat.chargeAtCutoff(I, T), heat,
    };
  }
  const cap = bat.capacityAh, sOf = (q) => clamp(1 - q / cap, 0, 1);
  const L = { IdisCont: bat.maxCurrent > 0 ? bat.maxCurrent : Infinity, IdisMax: Infinity, Vcut: bat.cutoffV, exhausted: false, socDel: 1 };
  return {
    qApi: false, cutoffV: bat.cutoffV, capAt: () => cap, nominalAh: cap,
    E: (q) => bat.packOCV(sOf(q)), R: (q) => bat.packR(sOf(q)),
    limits: (q) => { L.exhausted = q >= cap; L.socDel = 1 - q / cap; return L; },
    qCut: (I) => (1 - bat.socAtCutoff(I)) * cap, heat: null,
  };
}

/** Constant-power operating point at (q, T) into pt { I, V, L }; returns null (feasible) or the violated limit. */
function packPoint(pv, q, T, P, pt) {
  const L = pv.limits(q, T), E = pv.E(q), R = pv.R(q, T);
  pt.L = L; pt.I = NaN; pt.V = NaN;
  if (L.exhausted) return 'exhausted';
  let I;
  if (R > 1e-12) {
    const d = E * E - 4 * R * P;
    if (!(d >= 0)) return 'power';
    I = (E - Math.sqrt(d)) / (2 * R);
  } else if (E > 0) I = P / E;
  else return 'power';
  pt.I = I; pt.V = E - I * R;
  if (pt.V < L.Vcut - 1e-9) return 'cutoff';
  if (I > L.IdisMax * (1 + 1e-9)) return 'current-limit';
  return null;
}

const budgetState = (q, T, t = 0) => ({ q, T, t, Imax: 0, Vmin: Infinity, Tmax: T, Tmin: T, tAboveCont: 0, tDerated: 0 });

/**
 * One classical RK4 step of (q, T) at constant bus power P over h. Every stage is checked (packPoint); returns the new
 * state (path statistics carried forward) or the name of the first violated limit.
 */
function budgetRk4(pv, s, P, h, Ta, heatOn, pt) {
  const k = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
  const c = [0, 0.5, 0.5, 1];
  let q = s.q, T = s.T;
  for (let j = 0; j < 4; j++) {
    if (j > 0) { q = s.q + c[j] * h * k[j - 1][0]; T = s.T + c[j] * h * k[j - 1][1]; }
    const why = packPoint(pv, q, T, P, pt);
    if (why) return why;
    k[j][0] = pt.I / 3600;
    k[j][1] = heatOn && pv.heat ? pv.heat(T, pt.I, Ta, q, pt.L.socDel) : 0;
    k[j][2] = pt.I; k[j][3] = pt.V;
    k[j].above = pt.I > pt.L.IdisCont * (1 + 1e-9);
  }
  const n = { q: s.q + (h / 6) * (k[0][0] + 2 * k[1][0] + 2 * k[2][0] + k[3][0]), T: s.T + (h / 6) * (k[0][1] + 2 * k[1][1] + 2 * k[2][1] + k[3][1]), t: s.t + h,
    Imax: s.Imax, Vmin: s.Vmin, Tmax: s.Tmax, Tmin: s.Tmin, tAboveCont: s.tAboveCont, tDerated: s.tDerated };
  for (let j = 0; j < 4; j++) {
    if (k[j][2] > n.Imax) n.Imax = k[j][2];
    if (k[j][3] < n.Vmin) n.Vmin = k[j][3];
    if (k[j].above) n.tAboveCont += RK4_W[j] * h;
  }
  if (n.T > n.Tmax) n.Tmax = n.T;
  if (n.T < n.Tmin) n.Tmin = n.T;
  if (Math.max(s.T, n.T) > BUDGET_DERATE_C) n.tDerated += h;
  return n;
}

/**
 * Constant bus power P for duration t (steps ≤ dt) from state s. Returns { s, ok, why }: on a violated limit the segment
 * ends at the located event (largest feasible partial step, bisection to 1e-7 s), s = the state there.
 */
function budgetSegment(pv, s, P, t, dt, Ta, heatOn, pt) {
  if (!(t > 0)) return { s, ok: true, why: null };
  const n = Math.max(1, Math.ceil(t / dt - 1e-9)), h = t / n;
  for (let i = 0; i < n; i++) {
    const r = budgetRk4(pv, s, P, h, Ta, heatOn, pt);
    if (typeof r === 'string') {
      let a = 0, b = h, sa = s;
      for (let it = 0; it < 48 && b - a > 1e-7; it++) {
        const m = 0.5 * (a + b), rm = budgetRk4(pv, s, P, m, Ta, heatOn, pt);
        if (typeof rm === 'string') b = m; else { a = m; sa = rm; }
      }
      return { s: sa, ok: false, why: r };
    }
    s = r;
  }
  return { s, ok: true, why: null };
}

/**
 * Reduced-order mission budget on a pack view (header above): take-off segment (hover hoverTimeS/2 + half the transition
 * energy as equivalent hover time at P_h) → cruise at P_c → landing segment (same as take-off), cruise as long as the
 * landing still ends with the charge reserve. o: { pHover, pCruise, hoverTimeS = 90, transitionEnergyWh = 0,
 * reserveFrac = 0.2, q0 = 0, T0, Ta, heatOn, dtCruise = 5 }.
 */
function packMissionBudget(pv, o) {
  const ph = o.pHover, pc = o.pCruise, hoverTimeS = o.hoverTimeS ?? 90, reserveFrac = o.reserveFrac ?? 0.2;
  const trOk = Number.isFinite(o.transitionEnergyWh);
  const tTr = trOk && o.transitionEnergyWh > 0 ? (o.transitionEnergyWh * 3600) / ph : 0;
  const tSeg = hoverTimeS / 2 + tTr / 2, dtC = o.dtCruise ?? BUDGET_DT_CRUISE;
  const q0 = o.q0 ?? 0, Ta = o.Ta, heatOn = !!o.heatOn, pt = {};
  const Vcut = pv.cutoffV;
  const out = { status: 'infeasible', reason: null, segment: null, limit: null, tTr, tSeg, q0, tCr: 0, sC0: null, sEnd: null, sTd: null, cruiseEndedBy: null };
  const s0 = budgetState(q0, o.T0);
  const fail = (segment, limit, reason, extra = {}) => Object.assign(out, { status: 'infeasible', segment, limit, reason, ...extra });
  {
    const p0 = packPoint(pv, q0, o.T0, ph, pt);
    if (p0) return fail('take-off', p0, `take-off: the pack cannot deliver the hover power within its limits (${p0})`);
  }
  const A = budgetSegment(pv, s0, ph, tSeg, BUDGET_DT_HOVER, Ta, heatOn, pt);
  if (!A.ok) return fail('take-off', A.why, `take-off segment: ${A.why} after ${A.s.t.toFixed(1)} s`, { sTd: A.s });
  const sC0 = A.s;
  out.sC0 = sC0;
  // landing from a cruise-end state: touchdown state and the reserve margin (Ah; ≥ 0 ⇔ reserve met)
  const land = (s) => {
    const L = budgetSegment(pv, s, ph, tSeg, BUDGET_DT_HOVER, Ta, heatOn, pt);
    if (!L.ok) return { ok: false, margin: -Infinity, why: L.why, s: L.s };
    const qc = pv.qCut(ph / Vcut, L.s.T);
    const need = reserveFrac * (qc - q0);
    return { ok: true, margin: qc - L.s.q - need, s: L.s, qCut: qc, need };
  };
  const L0 = land(sC0);
  if (!L0.ok) return fail('landing', L0.why, `landing segment: ${L0.why} even without cruise`, { sTd: L0.s });
  if (L0.margin < 0) return fail('reserve', 'reserve', 'no energy left for cruise after hover, transitions and reserve', { sTd: L0.s, qCut: L0.qCut, needQ: L0.need });
  // cruise states every dtC until a limit event, the 6 h cap or (checked once a minute) well past the end
  const states = [sC0];
  let cruiseWhy = null;
  for (let s = sC0; s.t - sC0.t < BUDGET_MAX_CRUISE_S;) {
    const r = budgetSegment(pv, s, pc, dtC, dtC, Ta, heatOn, pt);
    if (r.s !== s) states.push(r.s);
    if (!r.ok) { cruiseWhy = r.why; break; }
    s = r.s;
    if (states.length % 12 === 0 && land(s).margin < 0) break;
  }
  let lo = 0, hi = states.length - 1, Lend;
  if ((Lend = land(states[hi])).margin >= 0) lo = hi;
  else {
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (land(states[m]).margin >= 0) lo = m; else hi = m; }
    Lend = null;
  }
  let sEnd = states[lo];
  if (lo < states.length - 1) {
    // refine inside the last cruise step: largest partial step whose landing still meets the reserve
    // (Illinois regula falsi on the smooth margin, bisection while the landing itself is infeasible; |Δt| ≤ 1e-9 s)
    const hMax = states[lo + 1].t - states[lo].t;
    const mAt = (h) => { const r = budgetRk4(pv, states[lo], pc, h, Ta, heatOn, pt); return typeof r === 'string' ? { m: -Infinity, s: null } : { m: land(r).margin, s: r }; };
    let a = 0, b = hMax, fa = land(sEnd).margin, fb = mAt(hMax).m, sa = sEnd, side = 0;
    for (let it = 0; it < 60 && b - a > 1e-9; it++) {
      let m = Number.isFinite(fb) && fa - fb > 0 ? a + (fa * (b - a)) / (fa - fb) : 0.5 * (a + b);
      if (!(m > a && m < b)) m = 0.5 * (a + b);
      const r = mAt(m);
      if (r.m >= 0) { a = m; fa = r.m; sa = r.s; if (side === 1) fb *= 0.5; side = 1; if (fa <= 1e-12) break; } else { b = m; fb = r.m; if (side === -1) fa *= 0.5; side = -1; }
    }
    sEnd = sa;
    out.cruiseEndedBy = 'reserve';
  } else out.cruiseEndedBy = cruiseWhy ? `cruise ${cruiseWhy}` : 'cruise cap';
  const L = Lend && sEnd === states[hi] ? Lend : land(sEnd);
  out.sEnd = sEnd; out.sTd = L.s; out.qCut = L.qCut; out.needQ = L.need; out.reserveQ = L.qCut - L.s.q;
  out.tCr = sEnd.t - sC0.t;
  // reserve as hover time at the frozen touchdown temperature, to the first limit event (normally the cutoff)
  const R = budgetSegment(pv, budgetState(L.s.q, L.s.T), ph, 4 * 3600, BUDGET_DT_HOVER, Ta, false, pt);
  out.tRes = R.s.t; out.reserveEndedBy = R.ok ? 'cap' : R.why;
  const pTd = {}; packPoint(pv, L.s.q, L.s.T, ph, pTd);
  out.hoverAtTd = { I: pTd.I, V: pTd.V };
  if (!(out.tCr > 0)) return fail('reserve', 'reserve', 'no energy left for cruise after hover, transitions and reserve');
  if (out.cruiseEndedBy === 'cruise cap') { out.status = 'partial'; out.reason = `cruise stopped at the ${BUDGET_MAX_CRUISE_S / 3600} h integration cap`; }
  else if (!trOk) { out.status = 'partial'; out.reason = 'transition energy not available: missing from the budget'; }
  else { out.status = 'complete'; out.reason = null; }
  if (cruiseWhy && out.cruiseEndedBy !== 'reserve') out.reason = (out.reason ? out.reason + '; ' : '') + `cruise ended by the ${cruiseWhy} limit before the reserve`;
  return out;
}

/** Plain-data result fields shared by the isothermal and thermal budgets (pack state at touchdown, reserve, extrema). */
function budgetReport(pv, bat, core, ph, pc, hoverTimeS, reserveFrac) {
  const td = core.sTd, capTd = pv.capAt(td.T);
  const nomAh = pv.nominalAh || capTd;
  const P = bat && bat.P > 0 ? bat.P : 1, S = bat && bat.S > 0 ? bat.S : 1;
  const stats = td;
  const L = pv.limits(td.q, td.T);
  const IdisCont = L.IdisCont;
  const violations = [];
  if (stats.tAboveCont > 0) violations.push({ name: 'above-continuous-rating', timeS: stats.tAboveCont, peakA: stats.Imax, limitA: IdisCont });
  if (stats.tDerated > 0) violations.push({ name: 'pack-temperature-derating', timeS: stats.tDerated, maxC: stats.Tmax, limitC: BUDGET_DERATE_C });
  const reserveWh = (ph * (core.tRes || 0)) / 3600;
  const usableQ = core.qCut - core.q0;
  return {
    status: core.status, limitsOk: violations.length === 0, violations, cruiseEndedBy: core.cruiseEndedBy,
    reserve: {
      definition: 'charge deliverable above the operating cutoff at the landing-hover power and the touchdown pack temperature, ≥ reserveFrac × the usable charge',
      fraction: reserveFrac, chargeAh: core.reserveQ, requiredAh: core.needQ, usableChargeAh: usableQ, hoverMinutes: (core.tRes || 0) / 60, energyWh: reserveWh,
      energyFracOfUsable: null, endedBy: core.reserveEndedBy,
    },
    landing: {
      usedAh: td.q, socEc: 1 - td.q / nomAh, socDeliverable: 1 - td.q / capTd, packTempC: td.T,
      hoverCurrentA: core.hoverAtTd?.I ?? null, hoverCellCurrentA: Number.isFinite(core.hoverAtTd?.I) ? core.hoverAtTd.I / P : null,
      hoverLoadedV: core.hoverAtTd?.V ?? null, hoverLoadedCellV: Number.isFinite(core.hoverAtTd?.V) ? core.hoverAtTd.V / S : null,
      tw: null, twBalanced: null,
    },
    peaks: { peakCurrentA: stats.Imax, peakCellCurrentA: stats.Imax / P, minLoadedV: Number.isFinite(stats.Vmin) ? stats.Vmin : null,
      minLoadedCellV: Number.isFinite(stats.Vmin) ? stats.Vmin / S : null, continuousLimitA: IdisCont, timeAboveContinuousS: stats.tAboveCont,
      packTempMaxC: stats.Tmax, packTempMinC: stats.Tmin, timeDeratedS: stats.tDerated },
  };
}

/** Static T/W at a budget's touchdown state (opts.model with rotors only; null otherwise). */
function landingThrustToWeight(model, env, res, opts) {
  if (!res || !res.landing || !model || !Array.isArray(model.rotors) || !model.rotors.length || opts.landingTW === false) return;
  try {
    const t = staticThrustToWeight(model, env, { ctx: opts.ctx, battery: opts.battery, usedAh: res.landing.usedAh, packTempC: res.landing.packTempC });
    res.landing.tw = t.tw; res.landing.twBalanced = t.twBalanced; res.landing.twLimit = t.limit; res.landing.twVbus = t.Vbus; res.landing.twCellCurrentA = t.cellCurrentA;
  } catch { /* T/W at landing is informational */ }
}

/**
 * Endurance & range estimate — conserved-charge budget to the operating cutoff with the plant's pack model and limits
 * (pack budget engine above), isothermal at the battery temperature of the ctx (pack = ambient for the whole flight:
 * conservative; enduranceThermal adds self-heating).
 * Mission: hover hoverTimeS/2 → front transition → cruise at cruiseV → back transition → hover hoverTimeS/2, landing with
 * the charge reserve (engine header: RESERVE). Transition energy is flown as an equivalent time at hover power (similar
 * current; flown-vs-budget comparison in the lead's F20 report).
 *   cruiseMinutes = time between the end of the front transition and the start of the back transition.
 *   availableWh = bus energy of hover + transitions + cruise; usableWh = availableWh + reserveWh (bus energy the reserve
 *   charge delivers at the landing-hover power).
 *   status / limitsOk / violations / reserve / landing (incl. the static T/W at the touchdown state) / peaks: engine header.
 * opts: { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, soc0 = 1, ctx, pHover, pCruise,
 *         battery (a battery.js helper to use instead of the ctx's), landingTW (false: skip the landing T/W) }
 */
export function enduranceEstimate(model, env = {}, opts = {}) {
  const ctx = getCtx(model, env, opts.ctx);
  const bat = opts.battery || ctx.battery;
  const fail = (reason, extra = {}) => ({ feasible: false, status: 'infeasible', reason, cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, usableWh: bat ? bat.usableWh : 0, availableWh: 0, budget: null, tempC: ctx.tempC, cruiseV: opts.cruiseV, ...extra });
  if (!bat) return fail('no battery');
  const ph = opts.pHover ?? trimHover(ctx).Pbus;
  let pc = opts.pCruise;
  if (pc == null) { const r = cruiseTrim(model, env, opts.cruiseV, ctx); pc = r ? r.Pbus : null; }
  if (!Number.isFinite(ph)) return fail('no hover trim');
  if (!Number.isFinite(pc)) return fail(`no fixed-wing trim at ${opts.cruiseV} m/s`, { hoverPowerW: ph });
  const res = enduranceBudget(bat, { ...opts, pHover: ph, pCruise: pc, tempC: ctx.tempC });
  landingThrustToWeight(model, { ...env, tempC: ctx.tempC }, res, { ...opts, ctx, battery: bat });
  return res;
}

/**
 * Core of enduranceEstimate for a given battery helper (createBattery(spec, T)) and given powers — no trim, no model:
 * usable from plain data (sensitivity study, worker results). Isothermal at opts.tempC (default the helper's
 * construction temperature). Same method and result fields as enduranceEstimate (no landing T/W: it needs the model).
 * opts: { cruiseV, pHover, pCruise, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2, soc0 = 1, tempC, dtCruise }
 */
export function enduranceBudget(bat, opts = {}) {
  const { cruiseV, hoverTimeS = 90, reserveFrac = 0.2, soc0 = 1 } = opts;
  const transitionEnergyWh = opts.transitionEnergyWh === undefined ? 0 : opts.transitionEnergyWh;
  const ph = opts.pHover, pc = opts.pCruise;
  const tempC = opts.tempC ?? bat?.tempC;
  const fail = (reason, extra = {}) => ({ feasible: false, status: 'infeasible', reason, cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, usableWh: bat ? bat.usableWh : 0, availableWh: 0, budget: null, tempC, cruiseV, ...extra });
  if (!bat) return fail('no battery');
  if (!Number.isFinite(ph)) return fail('no hover power');
  if (!Number.isFinite(pc)) return fail('no cruise power', { hoverPowerW: ph });
  const pv = packView(bat);
  const T = Number.isFinite(tempC) ? tempC : 25;
  const capT = pv.capAt(T);
  const core = packMissionBudget(pv, { pHover: ph, pCruise: pc, hoverTimeS, transitionEnergyWh, reserveFrac, q0: (1 - soc0) * capT, T0: T, Ta: T, heatOn: false, dtCruise: opts.dtCruise });
  if (core.status === 'infeasible') {
    return fail(core.reason, { hoverPowerW: ph, cruisePowerW: pc, segment: core.segment, limit: core.limit, method: 'conserved-charge RK4 budget (plant pack model and limits), isothermal' });
  }
  const tCr = core.tCr, tTr = core.tTr;
  const rep = budgetReport(pv, bat, core, ph, pc, hoverTimeS, reserveFrac);
  const hoverWh = (ph * hoverTimeS) / 3600, transitionWh = (ph * tTr) / 3600, cruiseWh = (pc * tCr) / 3600, reserveWh = rep.reserve.energyWh;
  const usableWh = hoverWh + transitionWh + cruiseWh + reserveWh;
  rep.reserve.energyFracOfUsable = usableWh > 0 ? reserveWh / usableWh : null;
  const pI = {}, sMid = 0.5 * (core.sC0.q + core.sEnd.q);
  packPoint(pv, sMid, T, pc, pI);
  const pI0 = {}; packPoint(pv, core.q0, T, ph, pI0);
  const qRes = core.qCut - core.needQ;
  return {
    feasible: core.status === 'complete', reason: core.reason,
    method: 'conserved-charge RK4 budget to the loaded cutoff at the landing-hover current (plant pack model and limits), isothermal',
    cruiseMinutes: tCr / 60, totalMinutes: (hoverTimeS + tTr + tCr) / 60, rangeKm: (tCr * cruiseV) / 1000,
    usableWh, availableWh: hoverWh + transitionWh + cruiseWh, usableWh1C: bat.usableWh, nominalWh: bat.nominalWh,
    cruisePowerW: pc, hoverPowerW: ph, cruiseV, tempC,
    budget: { hoverWh, transitionWh, cruiseWh, reserveWh },
    battery: {
      capacityAh: capT, capacityFactor: bat.capacityFactorT, resistanceFactor: bat.resistanceFactorT, cutoffV: pv.cutoffV,
      socCut: 1 - core.qCut / capT, socReserve: 1 - qRes / capT, socCruiseStart: 1 - core.sC0.q / capT, socCruiseEnd: 1 - core.sEnd.q / capT,
      hoverCurrentStartA: pI0.I, hoverCurrentEndA: rep.landing.hoverCurrentA, cruiseCurrentA: pI.I,
      maxCurrentA: bat.maxCurrent, hoverCurrentOk: !(rep.peaks.peakCurrentA > bat.maxCurrent),
    },
    ...rep,
  };
}

/**
 * Pack state along an arbitrary constant-power profile (a representative mission power time series: take-off, holds,
 * transitions, turns, landing …) with the budget engine above — the plant's pack model, limits and event handling, with
 * or without self-heating. segments: [{ P (bus W, ≥ 0), durationS, label? }]. opts: { tempC (ambient, default the
 * helper's), packTempC0 (default ambient), heating = true, thermal (override { heatCapJK, hAWK }), q0 = 0, dt = 1 }.
 * Returns { ok, status ('complete' | 'infeasible'), reason, segments: [{ label, P, durationS, flownS, endUsedAh,
 * endPackTempC, ok, limit }], usedAh, energyWh (bus), packTempEndC, peaks, landing (state after the last segment) }.
 * Used to compare the reduced-order budget with a flown mission (F20) and to budget missions that are not the
 * hover–cruise–hover reference profile.
 */
export function missionProfileBudget(bat, segments, opts = {}) {
  const Ta = opts.tempC ?? bat?.tempC ?? 25;
  const T0 = opts.packTempC0 ?? Ta;
  const heating = opts.heating !== false;
  let heat = null;
  if (heating && bat && bat.spec) {
    const th = packThermalModel(bat.spec, opts.thermal || null);
    heat = !opts.thermal && typeof bat.tempRateQ === 'function' ? (T, I, Tamb, q) => bat.tempRateQ(T, I, Tamb, q) : (T, I, Tamb, q, socDel) => th.rate(T, I, Tamb, clamp(socDel, 0, 1));
  }
  const pv = packView(bat, heat);
  const pt = {};
  let s = budgetState(opts.q0 ?? 0, T0);
  const segOut = [];
  let energyJ = 0, ok = true, reason = null;
  for (const g of segments || []) {
    const P = Math.max(0, g.P), d = Math.max(0, g.durationS);
    const t0 = s.t;
    const r = budgetSegment(pv, s, P, d, opts.dt ?? BUDGET_DT_HOVER, Ta, !!heat, pt);
    energyJ += P * (r.s.t - t0);
    s = r.s;
    segOut.push({ label: g.label ?? null, P, durationS: d, flownS: s.t - t0, endUsedAh: s.q, endPackTempC: s.T, ok: r.ok, limit: r.why });
    if (!r.ok) { ok = false; reason = `${g.label ?? 'segment'}: ${r.why} after ${(s.t - t0).toFixed(1)} of ${d.toFixed(1)} s`; break; }
  }
  const P0 = bat && bat.P > 0 ? bat.P : 1, S0 = bat && bat.S > 0 ? bat.S : 1;
  const cap = pv.capAt(s.T);
  return {
    ok, status: ok ? 'complete' : 'infeasible', reason, segments: segOut, usedAh: s.q, energyWh: energyJ / 3600, packTempEndC: s.T,
    peaks: { peakCurrentA: s.Imax, peakCellCurrentA: s.Imax / P0, minLoadedV: Number.isFinite(s.Vmin) ? s.Vmin : null, minLoadedCellV: Number.isFinite(s.Vmin) ? s.Vmin / S0 : null,
      timeAboveContinuousS: s.tAboveCont, packTempMaxC: s.Tmax, packTempMinC: s.Tmin, timeDeratedS: s.tDerated },
    landing: { usedAh: s.q, socEc: 1 - s.q / (pv.nominalAh || cap), socDeliverable: 1 - s.q / cap, packTempC: s.T },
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
 * Endurance with pack self-heating (same mission, reserve rule, limits and status as enduranceEstimate — pack budget
 * engine above): RK4 on the conserved charge drawn and the pack temperature (1 s steps in hover, opts.dtCruise = 5 s in
 * cruise), the pack at its CURRENT temperature (deliverable capacity, resistance and limits from battery.js; the OCV from
 * the conserved charge, so warming never changes it) and the lumped thermal model (packThermalModel; battery.tempRateQ
 * when no override is given — the plant's own heat equation), ambient = env.tempC (air density of the powers given /
 * trimmed there). The cruise ends at the latest time from which the landing segment still ends with the charge reserve at
 * the TOUCHDOWN pack temperature, every stage within the limits.
 * opts: { cruiseV, pHover, pCruise, transitionEnergyWh = 0, hoverTimeS = 90, reserveFrac = 0.2,
 *         packTempC0 (default ambient), thermal (override { heatCapJK, hAWK }), dtCruise = 5, ctx, batterySpec, landingTW }
 * Returns { feasible, status, reason, cruiseMinutes, totalMinutes, rangeKm, ambientC, packTempStartC, packTempLandC (at
 * the start of the landing segment), packTempEndC (touchdown), packTempMaxC, packTempMinC, socEnd, socCut (deliverable
 * fractions at the touchdown temperature), thermal: { source, heatCapJK, hAWK, tauS }, hoverPowerW, cruisePowerW,
 * limitsOk, violations, reserve, landing (incl. T/W at touchdown), peaks }.
 */
export function enduranceThermal(model, env = {}, opts = {}) {
  const Ta = env.tempC ?? 15;
  const spec = opts.batterySpec || model.battery;
  const cruiseV = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  const { hoverTimeS = 90, reserveFrac = 0.2 } = opts;
  const transitionEnergyWh = opts.transitionEnergyWh === undefined ? 0 : opts.transitionEnergyWh;
  let ph = opts.pHover, pc = opts.pCruise;
  if (!Number.isFinite(ph) || !Number.isFinite(pc)) {
    const ctx = opts.ctx && opts.ctx.model === model && opts.ctx.tempC === Ta ? opts.ctx : makeTrimContext(model, env);
    if (!Number.isFinite(ph)) ph = trimHover(ctx).Pbus;
    if (!Number.isFinite(pc)) { const r = cruiseTrim(model, env, cruiseV, ctx); pc = r ? r.Pbus : NaN; }
  }
  const T0 = opts.packTempC0 ?? Ta;
  const th = spec ? packThermalModel(spec, opts.thermal || null) : null;
  const base = { feasible: false, status: 'infeasible', cruiseMinutes: 0, totalMinutes: 0, rangeKm: 0, ambientC: Ta, packTempStartC: T0, cruiseV, hoverPowerW: ph, cruisePowerW: pc, thermal: th && { source: th.source, heatCapJK: th.heatCapJK, hAWK: th.hAWK, tauS: th.tauS } };
  if (!spec) return { ...base, reason: 'no battery' };
  if (!Number.isFinite(ph) || !Number.isFinite(pc)) return { ...base, reason: !Number.isFinite(ph) ? 'no hover trim' : `no fixed-wing trim at ${cruiseV} m/s` };
  const bat = createBattery(spec, Ta);
  const heat = !opts.thermal && typeof bat.tempRateQ === 'function'
    ? (T, I, Tamb, q) => bat.tempRateQ(T, I, Tamb, q)
    : (T, I, Tamb, q, socDel) => th.rate(T, I, Tamb, clamp(socDel, 0, 1));
  const pv = packView(bat, heat);
  const core = packMissionBudget(pv, { pHover: ph, pCruise: pc, hoverTimeS, transitionEnergyWh, reserveFrac, q0: 0, T0, Ta, heatOn: true, dtCruise: opts.dtCruise });
  if (core.status === 'infeasible') {
    const s = core.sTd || core.sC0;
    return { ...base, reason: core.reason, segment: core.segment, limit: core.limit, packTempMaxC: s ? s.Tmax : T0 };
  }
  const rep = budgetReport(pv, bat, core, ph, pc, hoverTimeS, reserveFrac);
  const reserveWh = rep.reserve.energyWh, tCr = core.tCr, tTr = core.tTr;
  const usableWh = (ph * (hoverTimeS + tTr) + pc * tCr) / 3600 + reserveWh;
  rep.reserve.energyFracOfUsable = usableWh > 0 ? reserveWh / usableWh : null;
  const td = core.sTd, capTd = pv.capAt(td.T);
  const res = {
    ...base, feasible: core.status === 'complete', status: core.status, reason: core.reason,
    cruiseMinutes: tCr / 60, totalMinutes: (hoverTimeS + tTr + tCr) / 60, rangeKm: (tCr * cruiseV) / 1000,
    packTempLandC: core.sEnd.T, packTempEndC: td.T, packTempMaxC: td.Tmax, packTempMinC: td.Tmin,
    socEnd: 1 - td.q / capTd, socCut: 1 - core.qCut / capTd, usableWh, availableWh: usableWh - reserveWh,
    ...rep,
  };
  landingThrustToWeight(model, env, res, opts);
  return res;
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
 * Static thrust-to-weight (SKY3-009): every hover-capable rotor (role ≠ 'cruise') at full throttle — the motor/propeller
 * torque equilibrium at duty 1 (propulsion.fullThrottleOmega: Kt·(min((V − ΩKt)/Rm, k·Imax) − I0) = Q_BEMT(Ω), static,
 * ρ of the environment) — with the bus voltage solved simultaneously with these loads as the plant does (physics audit
 * F01/F02; propulsion.solveBus): V is the root of V − E + R·I_bus(V) = 0 on [max(E/2, V_min), E], I_bus = (Σ V_t,i·I_i/η_ESC
 * + P_avionics)/V, E = ocvQ(q), R = packRQ(q, T_pack). If the pack current at that root exceeds the ENFORCED discharge
 * limit (battery.limitsAt I_dis,max), or no root exists above the admissible floor, the protection holds the pack at the
 * limit and sheds load like the plant: V = max(E − R·I_dis,max, E/2, V_min) and the motoring current commands are scaled
 * by the common factor k ∈ [0, 1] that makes the loads draw what the pack delivers there; tw is the thrust at that limited
 * point (limit = 'current' | 'voltage' | 'power'; twUnlimited = the unprotected value, null without a root).
 * Pack state: opts.usedAh (conserved charge drawn), else the deliverable fraction opts.soc (default 0.5, mid-charge) at
 * the pack temperature opts.packTempC (default the ambient env.tempC): q = (1 − soc)·C_del(T). The OCV follows the
 * conserved charge (F19). belowCutoff = the loaded full-throttle voltage is below the operating cutoff (warning).
 * twBalanced = min_i T_i / T_hover,i with the builder's moment-balanced hover shares (first rotor to saturate).
 * opts: { ctx, soc, usedAh, packTempC, battery (helper to use instead of the ctx's), sag (false: stiff bus at the OCV) }
 * Returns { tw, twNoSag, twBalanced, twUnlimited, perRotorN, totalN, Vbus, VbusNoSag, Ibus, cellCurrentA, maxCellA,
 *           currentLimitOk (≤ continuous rating), motorCurrentLimited, limit, shedK, IdisCont, IdisMax, belowCutoff,
 *           usedAh, socEc, soc, packTempC, tempC, rho }.
 */
export function staticThrustToWeight(model, env = {}, opts = {}) {
  const c = thermal(model, env, opts.ctx);
  const bat = opts.battery || c.battery;
  const W = model.mass * G0;
  const use = model.rotors.map((r) => r.role !== 'cruise');
  const avW = model.avionicsPowerW || 0;
  const Tp = Number.isFinite(opts.packTempC) ? opts.packTempC : c.tempC;
  const qApi = !!(bat && typeof bat.ocvQ === 'function' && typeof bat.limitsAt === 'function');
  let soc = opts.soc ?? 0.5, usedAh = 0, E = 22.2, R = 0, lim = null, socEc = soc;
  if (bat && qApi) {
    const cap = bat.capacityAhAt(Tp);
    usedAh = Number.isFinite(opts.usedAh) ? opts.usedAh : (1 - soc) * cap;
    soc = 1 - usedAh / cap; socEc = 1 - usedAh / bat.nominalAh;
    E = bat.ocvQ(usedAh); R = bat.packRQ(usedAh, Tp); lim = bat.limitsAt(usedAh, Tp, {});
  } else if (bat) {
    if (Number.isFinite(opts.usedAh)) soc = clamp(1 - opts.usedAh / bat.capacityAh, 0, 1);
    usedAh = (1 - soc) * bat.capacityAh; socEc = soc; E = bat.packOCV(soc); R = bat.packR(soc);
  }
  if (opts.sag === false) R = 0;
  const IdisMax = lim ? lim.IdisMax : Infinity, IdisCont = lim ? lim.IdisCont : bat ? bat.maxCurrent : Infinity;
  const Vfloor = Math.max(0.5 * E, lim ? lim.Vmin : 0);
  // full-throttle operating points at bus voltage V with the motoring current commands scaled by k (plant ESC semantics:
  // I = min((V − e)/Rm, k·Imax), V_t = min(V, e + I·Rm), bus power V_t·I/η)
  const rot = model.rotors.map((r) => ({ ...r, motor: { ...r.motor } }));
  const solve = (V, k = 1) => {
    let Pb = avW, Tsum = 0, limited = false;
    const per = model.rotors.map((r, i) => {
      if (!use[i]) return 0;
      const Imax = r.motor.Imax ?? 1e9;
      rot[i].motor.Imax = k * Imax;
      const Om = fullThrottleOmega(rot[i], V, c.rho);
      const Kt = kvToKt(r.motor.Kv), e = Om * Kt;
      const Iv = (V - e) / r.motor.Rm;
      const Im = Math.min(Iv, k * Imax);
      if (Iv >= k * Imax) limited = true;
      const Vt = Math.min(V, e + Im * r.motor.Rm), Pm = Vt * Im;
      const ee = r.escEff ?? 0.95, eta = ee > 0 && ee < 1 ? ee : 1;
      Pb += Pm > 0 ? Pm / eta : Pm * eta;
      const T = rotorAero(r, Om, [0, 0, 0], r.axis, c.rho).T;
      Tsum += T;
      return T;
    });
    return { per, Tsum, P: Pb, I: Pb / Math.max(1e-9, V), limited, k };
  };
  // Illinois (regula falsi) root of a monotone increasing f on [a, b] with f(a) ≤ 0 ≤ f(b)
  const root = (f, a, b, fa, fb, tol) => {
    let side = 0, x = a, fx = fa;
    for (let it = 0; it < 80; it++) {
      x = fb !== fa ? (a * fb - b * fa) / (fb - fa) : 0.5 * (a + b);
      if (!(x > Math.min(a, b) && x < Math.max(a, b))) x = 0.5 * (a + b);
      fx = f(x);
      if (Math.abs(fx) <= tol || Math.abs(b - a) < 1e-12) break;
      if (fx > 0) { b = x; fb = fx; if (side === -1) fa *= 0.5; side = -1; } else { a = x; fa = fx; if (side === 1) fb *= 0.5; side = 1; }
    }
    return x;
  };
  const noSag = solve(E);
  let V = E, s = noSag, limit = null, twUnlimited = null;
  if (bat && R > 1e-12) {
    const g = (v) => v - E + R * solve(v).I;
    const gLo = g(Vfloor), gHi = R * noSag.I;
    if (gLo <= 0) { V = root(g, Vfloor, E, gLo, gHi, 1e-7 * E); s = solve(V); }
    else s = null;   // no admissible root: the loads ask for more than the pack can deliver above the floor
  }
  if (bat && (!s || s.I > IdisMax * (1 + 1e-9))) {
    // protection: pack held at its limit, motoring commands shed by a common factor k (plant solveBus semantics)
    twUnlimited = s ? s.Tsum / W : null;
    let Vl = R > 1e-12 ? E - R * IdisMax : E;
    limit = 'current';
    if (!(Vl >= Vfloor)) { Vl = Vfloor; limit = lim && lim.Vmin >= 0.5 * E ? 'voltage' : 'power'; }
    const Pa = R > 1e-12 ? (Vl * (E - Vl)) / R : E * IdisMax;
    const h = (k) => solve(Vl, k).P - Pa;
    const h0 = h(0), h1 = h(1);
    const k = h0 >= 0 ? 0 : h1 <= 0 ? 1 : root(h, 0, 1, h0, h1, 1e-9 * Math.max(1, Pa));
    V = Vl; s = solve(Vl, k);
  }
  const shares = model.derived?.hoverShares;
  let bal = Infinity;
  if (shares) shares.forEach((sh, i) => { if (use[i] && sh > 1e-3 * W) bal = Math.min(bal, s.per[i] / sh); });
  const maxCellA = bat ? bat.maxCurrent / bat.P : null;
  return {
    tw: s.Tsum / W, twNoSag: noSag.Tsum / W, twBalanced: Number.isFinite(bal) ? bal : null, twUnlimited: limit ? twUnlimited : s.Tsum / W,
    perRotorN: s.per, totalN: s.Tsum, Vbus: V, VbusNoSag: E, Ibus: s.I, cellCurrentA: bat ? s.I / bat.P : null, maxCellA,
    currentLimitOk: bat ? s.I <= IdisCont * (1 + 1e-9) : null, motorCurrentLimited: s.limited, limit, shedK: s.k,
    IdisCont, IdisMax, belowCutoff: bat ? V < bat.cutoffV : false,
    usedAh, socEc, soc, packTempC: Tp, tempC: c.tempC, rho: c.rho,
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

// ------------------------------------------------------------------------------- conversion-cruise audit

/** Airspeeds of conversionCruiseStudy (m/s); the design cruise speed is always added. */
export const CONVERSION_STUDY_SPEEDS = Object.freeze([14, 16, 18, 20, 22]);
/** A trim counts as partially converted when its transition tilt is at least this far from airplane mode (deg). */
export const CONVERSION_MIN_TILT_DEG = 5;

const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const WING_GROUPS = ['wing', 'rearwing', 'canard'];

/** Ideal (uniform-inflow, κ = 1) Glauert induced velocity of a disk of area A at thrust T and inflow (Vax, Vip). */
function glauertInduced(T, rho, A, Vax, Vip) {
  if (!(T > 1e-6)) return 0;
  // f(v) = 2ρA v √(Vip² + (Vax + v)²) − T is increasing on [max(0, −Vax), ∞): bisection
  let lo = Math.max(0, -Vax), hi = lo + Math.sqrt(T / (2 * rho * A)) + 1;
  while (2 * rho * A * hi * Math.hypot(Vip, Vax + hi) < T) hi *= 2;
  for (let k = 0; k < 60; k++) {
    const m = 0.5 * (lo + hi);
    if (2 * rho * A * m * Math.hypot(Vip, Vax + m) < T) lo = m; else hi = m;
  }
  return 0.5 * (lo + hi);
}

/** 4∫₀¹ x²√(x² + λ²) dx (closed form; = 1 at λ = 0): axial-inflow factor of the blade-section profile power. */
function axialProfileFactor(lam) {
  const a2 = lam * lam, s = Math.sqrt(1 + a2);
  return 4 * ((2 + a2) * s / 8 - (lam > 1e-9 ? ((a2 * a2) / 8) * Math.log((1 + s) / lam) : 0));
}

/**
 * Textbook rotor-loss estimate written independently of the rotor.js BEMT tables (audit cross-check): momentum
 * theory plus a mean blade profile drag,
 *   loss ≈ κ·T·v_i + (σ c̄_d / 8)·ρA(ΩR)³·F(λ)·(1 + k μ²),   c̄_l = 6 CT/σ,  c̄_d = cd0 + cd2 (c̄_l − clCdMin)²,
 * v_i = uniform Glauert induced velocity at (V_ax, V_ip), F(λ) = axialProfileFactor(V_ax/ΩR) (section speed in axial
 * flow), k = 3 / κ = 1 (lo: torque + H-force work of uniform drag) … k = 4.65 / κ = 1.2 (hi: Bramwell radial-flow
 * term, non-uniform inflow). Uses only the blade's section coefficients and geometry. Returns [lo, hi] (W) or null
 * for a rotor that is not turning or carries < 0.5 N.
 */
function closedFormRotorLoss(ro, T, Om, Vax, Vip, rho) {
  const R = ro.R ?? ro.D / 2, A = Math.PI * R * R, bl = ro.blade || {};
  const OR = Om * R;
  if (!(T > 0.5) || !(OR > 1)) return null;
  const sigma = ((ro.blades ?? 2) * (bl.chordRatio75 ?? 0.1)) / Math.PI;
  const cl = (6 * T) / (rho * A * OR * OR * sigma);
  const cd = (bl.cd0 ?? 0.02) + (bl.cd2 ?? 0.05) * (cl - (bl.clCdMin ?? 0.3)) ** 2;
  const mu = Vip / OR, P0 = ((sigma * cd) / 8) * rho * A * OR ** 3 * axialProfileFactor(Math.max(0, Vax) / OR);
  const Pi = T * glauertInduced(T, rho, A, Vax, Vip);
  return [Pi + P0 * (1 + 3 * mu * mu), 1.2 * Pi + P0 * (1 + 4.65 * mu * mu)];
}

/**
 * Energy audit of a converged level-flight trim `tr` (trimAt result; ctx = its trim context). Exact identities of
 * the evaluated plant: P_bus = ΣP_shaft + motor/ESC losses + avionics; ΣP_shaft = ΣF_rotor·v + rotor losses, and in
 * steady level flight ΣF_rotor·v = airframe drag power −(ΣF_surfaces + F_bodies)·v (gravity does no work), up to the
 * trim residual (balanceW). Rotor loss = P_shaft − F_rotor·v is everything the rotor dissipates: induced (wake kinetic
 * energy) + blade profile loss incl. the work of the H-force; inducedW is the ideal uniform-inflow Glauert value
 * T·v_i at the trim inflow (κ = 1, a lower bound), profileOtherW the rest. Wing groups: inducedLocalW = Σ strips
 * q_loc S C_L²/(πeA)·V (what the strip model charges, with the LOCAL dynamic pressure incl. rotor wash) vs
 * inducedTrefftzW = L²/(q∞ π b² e)·V of the group's total lift (b² = AR·S): local < Trefftz would mean the slipstream
 * is credited with an induced-drag reduction. Per rotor: J = V_ax/(nD), μ = V_ip/(ΩR), CT/σ (σ = N_b c₇₅/(πR)), disk
 * incidence atan2(V_ip, V_ax) (90° = edgewise), propulsive efficiency F·v/P_shaft, |M_hub| (rigid-rotor hub moment).
 * closedFormLossW (per rotor) / rotorLossCheck (sum over the thrusting rotors, vs the model's loss of the same rotors):
 * the textbook momentum + mean-profile-drag estimate closedFormRotorLoss — independent of the rotor.js tables.
 * lamC = V_ax/(ΩR), inTableGrid (operating point inside the fully-used rotor table grid, no edge blending),
 * jZeroThrust = π·λ_zero of the rotor table (axial-flow zero-thrust advance ratio of the fixed-pitch prop).
 */
export function trimEnergyBreakdown(ctx, tr) {
  const { model, rho, W } = ctx;
  const { ev, q, residualN } = evaluateTrim(ctx, tr);
  const v = ev.airVelBody, V = Math.hypot(v[0], v[1], v[2]);
  const avW = model.avionicsPowerW || 0;
  const Fr = [0, 0, 0];
  let Pmech = 0, use = 0, loss = 0, ind = 0;
  const chk = { modelW: 0, lo: 0, hi: 0 };   // thrusting rotors: model loss vs closedFormRotorLoss [lo, hi]
  const rotors = ev.rotors.map((r, i) => {
    const ro = model.rotors[i];
    const R = ro.R ?? ro.D / 2, A = Math.PI * R * R;
    Fr[0] += r.F[0]; Fr[1] += r.F[1]; Fr[2] += r.F[2];
    const Vax = dot3(v, r.axis);
    const Vip = Math.hypot(v[0] - Vax * r.axis[0], v[1] - Vax * r.axis[1], v[2] - Vax * r.axis[2]);
    const useful = dot3(r.F, v), lossI = r.Pmech - useful;
    const inducedW = r.T * glauertInduced(r.T, rho, A, Vax, Vip);
    const Om = r.Omega, n = Om / (2 * Math.PI);
    const sigma = ((ro.blades ?? 2) * (ro.blade?.chordRatio75 ?? 0.1)) / Math.PI;
    Pmech += r.Pmech; use += useful; loss += lossI; ind += inducedW;
    const cf = closedFormRotorLoss(ro, r.T, Om, Vax, Vip, rho);
    if (cf) { chk.modelW += lossI; chk.lo += cf[0]; chk.hi += cf[1]; }
    return {
      T: r.T, H: Math.hypot(...(r.H || [0, 0, 0])), rpm: (Om * 60) / (2 * Math.PI), incidenceDeg: Math.atan2(Vip, Vax) / DEG,
      J: n > 0 ? Vax / (n * 2 * R) : null, mu: Om > 0 ? Vip / (Om * R) : null,
      CTsigma: Om > 0 ? r.T / (rho * A * (Om * R) ** 2) / sigma : null,
      PbusW: r.Pbus, PmechW: r.Pmech, usefulW: useful, lossW: lossI, inducedW, profileOtherW: lossI - inducedW,
      propEff: r.Pmech > 1 ? useful / r.Pmech : null, MhubNm: Math.hypot(...(r.Mhub || [0, 0, 0])),
      closedFormLossW: cf,
      // operating point vs the rotor table (grid metadata only): inside the fully-used grid, and the zero-thrust
      // advance ratio J₀ = π·λ_zero (static-μ column) — J/J₀ → 1 means a fixed-pitch prop near zero thrust
      lamC: Om > 0 ? Vax / (Om * R) : null,
      inTableGrid: ro.table && Om > 0 ? Vax / (Om * R) >= ro.table.lamLoFull && Vax / (Om * R) <= ro.table.lamHiFull && Vip / (Om * R) <= ro.table.muHiFull : null,
      jZeroThrust: ro.table && Number.isFinite(ro.table.lamZero) ? Math.PI * ro.table.lamZero : null,
    };
  });
  const Fs = [0, 0, 0];
  const dragW = {};
  const groups = {};
  const qInf = 0.5 * rho * V * V;
  ev.surfaces.forEach((s, k) => {
    Fs[0] += s.F[0]; Fs[1] += s.F[1]; Fs[2] += s.F[2];
    dragW[s.group] = (dragW[s.group] || 0) - dot3(s.F, v);
    if (!WING_GROUPS.includes(s.group)) return;
    const surf = model.surfaces[k];
    const g = groups[s.group] || (groups[s.group] = { liftN: 0, areaM2: 0, AR: surf.AR, e: surf.e, inducedLocalW: 0, inducedTrefftzW: null });
    g.liftN += -qRotate(q, s.F)[2];
    const kInd = surf.AR > 0 && surf.e > 0 ? 1 / (Math.PI * surf.e * surf.AR) : 0;
    (s.strips || []).forEach((d, j) => {
      const area = surf.strips[j].area;
      g.areaM2 += area;
      g.inducedLocalW += d.q * area * d.CL * d.CL * kInd * (1 - (d.sigma || 0)) * V;
    });
  });
  let wingIndLocal = 0, wingIndTrefftz = 0;
  for (const g of Object.values(groups)) {
    const b2 = g.AR * g.areaM2;
    g.inducedTrefftzW = qInf > 0 && b2 > 0 && g.e > 0 ? ((g.liftN * g.liftN) / (qInf * Math.PI * b2 * g.e)) * V : null;
    wingIndLocal += g.inducedLocalW; wingIndTrefftz += g.inducedTrefftzW ?? 0;
  }
  const gF = ev.gear?.F || [0, 0, 0];
  const Fb = [0, 1, 2].map((k) => ev.Fbody[k] - Fr[k] - Fs[k] - gF[k]);
  dragW.body = -dot3(Fb, v);
  const airframeDragW = Object.values(dragW).reduce((a, x) => a + x, 0);
  return {
    V, PbusW: ev.Pbus, avionicsW: avW, PmechW: Pmech, elecLossW: ev.Pbus - avW - Pmech,
    rotorUsefulW: use, rotorLossW: loss, rotorInducedW: ind, rotorProfileOtherW: loss - ind,
    airframeDragW, dragW, wingInducedLocalW: wingIndLocal, wingInducedTrefftzW: wingIndTrefftz, wingGroups: groups,
    wingLiftShare: ev.wingLift / W, rotorLiftShare: ev.rotorLift / W,
    propulsiveEff: Pmech > 1 ? use / Pmech : null, balanceW: use - airframeDragW, residualN, rotors,
    rotorLossCheck: chk.modelW > 0 ? { modelW: chk.modelW, closedFormLoW: chk.lo, closedFormHiW: chk.hi } : null,
  };
}

/**
 * RETIRED as a correction (audit F05): the builder now attaches every tilting nacelle drag body to its tilt assembly
 * (body.tiltServo / pivot / hinge, CdA in the local axes of the δ = 0 pose) and the plant (aero.bodyDragForces, used by
 * the time-domain model, every trim and this file alike) rotates its drag tensor and moves its position with the tilt.
 * Re-trimming with a rotated CdA on top would count the orientation twice, so this returns null for such models (no
 * correction needed). Kept for hand-built models whose 'nacelle <rotor name>' bodies are NOT pose-attached (cruise-
 * orientation CdA along body x): copy of `model` with CdA_k = CdA_axial·a_k² + CdA_cross,k·(1 − a_k²) (diagonal of
 * the rotated drag tensor; a = rotor axis at servo positions `servo`). Also null when there are no tilting nacelles.
 */
export function nacelleOrientedModel(model, servo) {
  let n = 0;
  const bodies = model.bodies.map((b) => {
    if (b.tiltServo >= 0) return b;   // pose-attached: the plant orients it
    const ri = model.rotors.findIndex((r) => r.tiltServo >= 0 && b.name === `nacelle ${r.name}`);
    if (ri < 0) return b;
    n++;
    const { axis } = rotorAxisAndHub(model.rotors[ri], servo);
    const ax = b.CdA[0];
    return { ...b, CdA: [0, 1, 2].map((k) => ax * axis[k] * axis[k] + (k === 0 ? b.CdA[2] : b.CdA[k]) * (1 - axis[k] * axis[k])) };
  });
  return n ? { ...model, bodies } : null;
}

/** Fixed-point re-trim of `tr` (family `key`) with the nacelle drag rotated to its own tilt (≤ 3 passes). */
function nacelleCorrectedTrim(model, env, V, tr, o) {
  let cur = tr;
  for (let it = 0; it < 3; it++) {
    const mc = nacelleOrientedModel(model, cur.servo);
    if (!mc) return null;
    const c = makeTrimContext(mc, env);
    const r = o ? trimAt(c, { V, mode: 'all', iterations: 16, ...o, warm: cur.warm }) : fwTrim(c, V, { warm: cur.warm });
    if (!r || !r.feasible) return it ? cur : null;
    const moved = Math.max(...r.servo.map((x, j) => Math.abs(x - cur.servo[j])));
    cur = r;
    if (moved < 0.1 * DEG) break;
  }
  return cur;
}

/**
 * Partial-conversion cruise audit for tilting designs (tilt-rotor / tilt-wing with a transition tilt): at each speed
 * of opts.speeds (default CONVERSION_STUDY_SPEEDS + the design cruise speed) the airplane-mode trim (fwTrim) vs the
 * cheapest hover/transition-configuration trim (all vtolCandidates families, then a fixed-pitch scan of the winning
 * family, trim.pitchScanTrim), both full-model trims with the same feasibility rules. Each row: powers, saving,
 * configuration (kind 'conversion' | 'retrim', servo tilt, degrees short of airplane mode, pitch, rotor lift share,
 * thrust margin), the
 * trimEnergyBreakdown of both trims and the decomposition of the bus-power difference
 *   delta = { PbusW, elecLossW, wingInducedW, airframeOtherW, rotorInducedW, rotorProfileOtherW, residualW }
 * (conv − fw; residualW closes the sum: trim residual × V). Nacelle drag: the plant orients pose-attached nacelle
 * bodies with the tilt, so for builder models out.nacelleCorrection = 'plant' and the row's fwNacelleW / convNacelleW /
 * savingNacelleW / savingNacellePct / tiltNacelleDeg (rows with a saving > 0.5 W) equal the plain values (fields kept
 * for the trade-study variant API); only a hand-built model with unattached nacelle bodies still gets the legacy
 * re-trim with the CdA rotated (nacelleOrientedModel; out.nacelleCorrection = true). The controller flies airplane mode (unless the model's control block
 * offers cruiseTiltDeg: flownByController), so nothing here enters endurance, mission energy or the scores: the trade
 * study reports it as an UNSCORED variant. opts: { speeds, cruiseV, scan = true, breakdown = true,
 * nacelleCorrection = true, ctx }. Cost ≈ 0.3–0.6 s per speed.
 */
export function conversionCruiseStudy(model, env = {}, opts = {}) {
  const t0 = Date.now();
  const ctx = getCtx(model, env, opts.ctx);
  const type = model.vtolType || 'tiltrotor';
  const cruiseV = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  const applicable = type !== 'tailsitter' && type !== 'standard' && ctx.transTilts.length > 0;
  const out = {
    applicable, vtolType: type, cruiseV, flownByController: Number.isFinite(model.control?.cruiseTiltDeg),
    nacelleCorrection: opts.nacelleCorrection === false ? false : nacelleOrientedModel(model, model.servos.map(() => 0)) ? true : 'plant',
    rows: [], design: null, best: null, ms: 0,
  };
  if (!applicable) {
    out.reason = type === 'tailsitter' ? 'tailsitter: no tilting rotors (body pitch is the transition variable)'
      : type === 'standard' ? 'lift + cruise rotors: no tilting rotors' : 'no transition tilt';
    out.ms = Date.now() - t0;
    return out;
  }
  const speeds = [...new Set([...(opts.speeds || CONVERSION_STUDY_SPEEDS), cruiseV])].sort((a, b) => a - b);
  const tj = tiltIndex(ctx), ts = model.servos[tj];
  const fin = (x) => (Number.isFinite(x) ? x : null);
  for (const V of speeds) {
    const fw0 = fwTrim(ctx, V);
    const fw = fw0 && fw0.feasible ? fw0 : null;
    let conv = null;
    for (const c of vtolCandidates(ctx, V)) if (c.feasible && (!conv || c.Pbus < conv.Pbus)) conv = c;
    if (conv && opts.scan !== false) {
      const o = vtolCandidateOptions(ctx, V, conv.key);
      const s = o ? pitchScanTrim(ctx, V, o, { warm: conv.warm }) : null;
      if (s && s.Pbus < conv.Pbus) { s.key = conv.key; conv = s; }
    }
    const row = {
      V, fwW: fin(fw?.Pbus), convW: fin(conv?.Pbus), key: conv?.key ?? null,
      savingW: fw && conv ? fw.Pbus - conv.Pbus : null, savingPct: fw && conv ? (100 * (fw.Pbus - conv.Pbus)) / fw.Pbus : null,
      tiltDeg: conv ? conv.servo[tj] / DEG : null,
      shortOfCruiseDeg: conv ? Math.abs(conv.servo[tj] - (ts.cruiseAngle ?? ts.hoverAngle ?? 0)) / DEG : null,
      thetaDeg: conv ? conv.theta / DEG : null, fwThetaDeg: fw ? fw.theta / DEG : null,
      // 'conversion': rotors tilted ≥ CONVERSION_MIN_TILT_DEG away from airplane mode; 'retrim': the cheapest VTOL-family
      // trim sits in the airplane-mode configuration (only pitch / flaps / idle lift rotors differ: trim redundancy,
      // not conversion — e.g. tiltwing-tandem's tandem lift split by flaperons)
      kind: conv ? (Math.abs(conv.servo[tj] - (ts.cruiseAngle ?? ts.hoverAngle ?? 0)) >= CONVERSION_MIN_TILT_DEG * DEG ? 'conversion' : 'retrim') : null,
      rotorLiftShare: conv ? conv.rotorLift / ctx.W : null, thrustMargin: conv ? conv.thrustMargin : null,
      fwThrustMargin: fw ? fw.thrustMargin : null,
    };
    if (opts.breakdown !== false) {
      row.fw = fw ? trimEnergyBreakdown(ctx, fw) : null;
      row.conv = conv ? trimEnergyBreakdown(ctx, conv) : null;
      if (row.fw && row.conv) {
        const a = row.fw, b = row.conv;
        const d = {
          PbusW: b.PbusW - a.PbusW, elecLossW: b.elecLossW - a.elecLossW,
          wingInducedW: b.wingInducedLocalW - a.wingInducedLocalW,
          airframeOtherW: (b.airframeDragW - b.wingInducedLocalW) - (a.airframeDragW - a.wingInducedLocalW),
          rotorInducedW: b.rotorInducedW - a.rotorInducedW, rotorProfileOtherW: b.rotorProfileOtherW - a.rotorProfileOtherW,
        };
        d.residualW = d.PbusW - d.elecLossW - d.wingInducedW - d.airframeOtherW - d.rotorInducedW - d.rotorProfileOtherW;
        row.delta = d;
      }
    }
    if (out.nacelleCorrection === 'plant' && fw && conv && row.savingW > 0.5) {
      // the plant already carries the tilted-nacelle drag: the "corrected" values are the trims themselves
      row.fwNacelleW = row.fwW; row.convNacelleW = row.convW; row.savingNacelleW = row.savingW;
      row.savingNacellePct = row.savingPct; row.tiltNacelleDeg = row.tiltDeg;
    } else if (out.nacelleCorrection && fw && conv && row.savingW > 0.5) {
      const o = vtolCandidateOptions(ctx, V, String(conv.key).replace(/\*$/, ''));
      const fc = nacelleCorrectedTrim(model, env, V, fw, null);
      const cc = o ? nacelleCorrectedTrim(model, env, V, conv, o) : null;
      row.fwNacelleW = fin(fc?.Pbus); row.convNacelleW = fin(cc?.Pbus);
      row.savingNacelleW = fc && cc ? fc.Pbus - cc.Pbus : null;
      row.savingNacellePct = fc && cc ? (100 * (fc.Pbus - cc.Pbus)) / fc.Pbus : null;
      row.tiltNacelleDeg = cc ? cc.servo[tj] / DEG : null;
    }
    out.rows.push(row);
  }
  out.design = out.rows.find((r) => Math.abs(r.V - cruiseV) < 1e-9) || null;
  for (const r of out.rows) if (Number.isFinite(r.savingPct) && (!out.best || r.savingPct > out.best.savingPct)) out.best = r;
  out.ms = Date.now() - t0;
  return out;
}
