// Configuration trade study: evaluate every preset with the same physics, missions and environment,
// then score with user-adjustable weights, check how robust the ranking is to the weights and to key
// physical assumptions.
//
// EVALUATION (evaluatePreset)
//   quick  (opts.quick, or missions === false && gust === false — what the UI's "Quick study" sends):
//          trim-only metrics — power curve, stall / best-endurance speeds, power at the design cruise speed,
//          charge-based endurance at the field temperature, −10 °C (cold-soaked and pre-warmed pack with self-
//          heating, plus the isothermal bound) and 40 °C, static T/W with pack sag (field, hot, cold), steady
//          10 m/s wind hover authority in both orientations, transition and reference-mission energy estimated
//          from the power curve / momentum theory, hover FM and disk loading. ≈ 0.5–1.5 s per preset in Node.
//   full   (default): additionally flies the transition-test mission (flown take-off, transition, landing
//          energies → reference-mission energy; peak power, touchdown speed, load factor) and the hover-gust
//          mission from the side (90°) AND head-on (0°) — the same two scenarios as scripts/validate.js
//          'gust' / 'gust0' — for each turbulence seed offset in opts.gustSeeds (default [0], one realisation, ≈ 20 s
//          per preset: what the UI's full study runs; scripts/trade-study.js flies GUST_SEEDS = 0, 5, 9, 13 — the
//          validate.js --seeds offsets — ≈ 40 s per preset: one realisation is a single sample of a quantity
//          that spreads up to 6× between seeds, see gustMetrics).
//   Results are cached per (params, env, mode) in a small in-memory LRU (clearEvaluationCache()). A cached
//   result is DEEP-FROZEN (it is shared by every caller that asks for the same evaluation): copy it
//   (structuredClone) before modifying it.
//   Everything is synchronous: in a browser run it in a module Web Worker (src/ui/analysisView.js does) or
//   use evaluateAllAsync(), which yields to the event loop between presets and can be aborted.
//
// POWER EFFICIENCY (the team's stated priority). The primary figure is missionEnergyWh: energy of the SKY3
//   reference mission (performance.REFERENCE_MISSION: take-off and climb to 30 m, 4 s hold, front transition,
//   45 min cruise at the design cruise speed, back transition, 4 s hold, descent and landing; flown segment
//   energies in the full study, estimates in the quick one). batteryMarginPct = energy available above the
//   20 % reserve / missionEnergyWh − 1. Context: cruiseWhPerKm (P_cruise / 3.6 V), bestRangeWhPerKm (at
//   V_br ≥ 1.25 V_s), hoverFM (electrical figure of merit), diskLoadingNm2, cruiseBestPowerW (cheapest trimmed
//   configuration at the design speed; Osprey partial conversion — not flown by the presets, endurance uses airplane mode).
//
// COLD-WEATHER POLICY (SKY3-001 within the SKY3-008 envelope, −10 °C):
//   pre-warmed pack (+20 °C at take-off, −10 °C air, self-heating) < 45 min  → HARD FAIL (SKY3-008): not
//        achievable at the cold corner by any procedure short of a bigger pack.
//   cold-soaked pack (−10 °C at take-off, self-heating) < 45 min, pre-warmed ≥ 45 → WARN (requirements.js), with
//        the operational mitigation: keep packs in an insulated, heated box until take-off (≥ 20 °C), never fly
//        a cold-soaked pack on the full mission.
//   nominal (field temperature, isothermal) < 45 min → HARD FAIL (SKY3-001). 40 °C < 45 min → WARN; peak pack
//        temperature in the 40 °C mission > 60 °C (Li-ion discharge limit) → WARN.
//   enduranceColdMin is the cold-soaked value (the robustness criterion enduranceCold uses it).
//
// SCORING (scoreDesigns) — per criterion c a normalised score s_c ∈ [0, 1], then
//          score = 100 · Σ_c w_c s_c / Σ_c w_c        (sum over criteria with data for at least one design)
//   Normalisation depends on whether a requirement exists (CRITERIA[c].norm):
//   'threshold'  requirement minimum T and stretch goal G (higher is better):
//                s = clamp((x − T)/(G − T), 0, 1) (endurance: T = 45 min SKY3-001, G = 90 min; T/W: T = 1.8
//                SKY3-009, G = 2.4; worst-corner moment-balanced T/W: T = 1.3 (SKY3-008 fail limit), G = 1.8;
//                10 m/s wind thrust margin: T = 0, G = 0.4).
//   'tolerance'  lower is better with a tolerance L and a goal g: s = clamp((L − x)/(L − g), 0, 1).
//   'logTolerance' the same on a logarithmic scale: s = clamp(ln(L/x) / ln(L/g), 0, 1). Gust hold: L = 4 m (the
//                SKY3-009b fail limit), g = 0.25 m: 0.25 m → 1, 0.5 m → 0.75, 1 m → 0.5, 2 m → 0.25, 4 m → 0.
//                x = gustHoldErrM: the worse direction of the seed-MEAN max CONTROLLER hold error (on the
//                navigation estimate: the design-dependent part, without the GNSS drift common to all designs;
//                gustMetrics); the worst single TRUE run (gustHoldMaxM) is what SKY3-009b grades and the > 4 m hard
//                fail uses.
//                Hold errors spread over an order of magnitude (0.15–0.6 m for most designs, 36 m for the
//                tilt-wing head-on), and halving the error is worth the same at any level; the old linear
//                scale with g = 0.5 m saturated at 1.0 for every design.
//   'passfail'   s = 1 if the requirement is met, else 0 and a HARD FAIL (transport, SKY3-014).
//   'relative'   no requirement: ratio to the best design, s = x_best / x (lower is better) or x / x_best
//                (higher is better). Unlike min–max this keeps proportions: a design that needs 5 % more
//                mission energy than the best scores 0.95, not 0, and adding/removing a design does not
//                rescale the others' differences into the full 0…1 range.
//   A design without a value for a criterion that others have scores 0 there (listed in `missing`); criteria
//   without data for any design are dropped from the weight sum (listed in `excluded`) — except that a
//   criterion with a `proxy` hands its weight to the proxy when only the proxy has data (gustHold → windMargin:
//   the quick study flies no gust missions, its gust-robustness figure is the steady-wind hover margin; listed
//   in `substituted`).
//   HARD FAILS are not folded into the score: each result carries hardFails [{ id, metric, value, limit,
//   text }] and feasible = (none). With opts.hardFailMode = 'rank' (default) feasible designs rank ahead of
//   infeasible ones (scores unchanged); 'ignore' ranks by score only. Hard-fail checks use every metric
//   present: SKY3-001 endurance, 002 transition mission, 004 load factor, 007 static margin ≤ 0 or CG outside
//   the hover thrust polygon, 008 cold endurance with a pre-warmed pack and the worst-corner moment-balanced
//   T/W < 1.3, 009a T/W, 009b gust hold (worst direction) and steady 10 m/s wind authority, 012 prop
//   clearance, 014 transport, 017 payload, 019 payload footprint, 020 touchdown — the conditions
//   requirements.js grades 'fail'.
//   Per-criterion raw values, normalised scores and weighted contributions are returned (raw, breakdown,
//   contributions). DEFAULT_WEIGHTS (SPEC §6) is a plain object: pass any weights. WEIGHT_PROFILES holds
//   named weight sets (balanced = DEFAULT_WEIGHTS, efficiency, robustness, simplicity).
//   transitionRobustness is NOT computed here: it is the pass fraction of the steady-wind transition missions
//   (wind from 0°/90°/180°, all seeds) of the closed-loop validation sweep (scripts/validate.js --seeds →
//   docs/validation/robustness-seeds.json), attached by scripts/trade-study.js when that file covers every
//   design (windTransitionRobustness); otherwise no design has it and it drops out of every weight sum.
//
// HOVER / TRANSITION EXPOSURE (efficiencyExposure, UNSCORED): the reference mission contains ≈ 1 min of hover and
//   one transition pair; real operations may add hover (wind holds, aborted landings) or transitions (go-arounds).
//   Each design's mission energy is reported for +0/1/2/4/6 min of hover and +0/1/2/4 transition pairs, with the
//   break-even amounts between the lowest-energy designs. These quantities are already inside missionEnergy, so
//   they are a sensitivity, not a criterion (scoring them again double-counts them).
//
// CONVERSION-CRUISE VARIANT (conversionCruiseVariant, UNSCORED): every preset cruises in airplane mode, and
//   endurance / mission energy / scores use that. For tilting designs performance.conversionCruiseStudy (attached by
//   scripts/trade-study.js as result.conversionCruise) trims the cheapest hover/transition-configuration alternative
//   at 14–22 m/s and audits the power difference term by term (performance.js header, CONVERSION-CRUISE AUDIT). The
//   variant reports the reference-mission energy each design would need if it cruised at its design speed in that
//   configuration — trim-estimated, with and without the nacelle-drag correction — and the energy order it implies.
//   FLOWN CHECK (flyConversionCruise, full study only): for every design whose design-speed optimum is a genuine
//   partial conversion, the controller's opt-in partial-conversion cruise (control.cruiseTiltDeg = the trimmed optimum's
//   tilt back from airplane mode; off in every preset: custom flight software beyond stock PX4/ArduPilot FW mode,
//   SKY3-005) flies the transition-test mission, and airplane mode flies it with the same seed and sensors: flown steady
//   cruise power and flown reference-mission energy of both, against the trim figures. It is information for the
//   decision makers, not a criterion.
//
// FLOWN MISSIONS use the realistic sensor profile without the pitot calibration (scale) error (MISSION_SENSORS): the
//   reference-mission energy is an expected value, and one draw of a zero-mean calibration error (2 % 1σ; +2.6 % for the
//   default seed) would make every design fly its flown segments ≈ 2.6 % slow. The validation matrix keeps the draws
//   (robustness); the hover-gust missions keep the validate.js sensor set so that they reproduce it run for run.
//
// PROP-PITCH MATCHING (propMatchingCheck, UNSCORED): every design rebuilt with only the pitch of its airplane-mode
//   thrust props scaled (PROP_PITCH_FACTORS) and re-trimmed — hover / airplane-mode / cheapest-configuration power,
//   static T/W and a first-order mission energy. It tests the mechanism behind a partial-conversion saving (a prop
//   pitched for hover runs near its zero-thrust advance ratio in airplane mode) and shows how much of each design's
//   mission energy is prop selection rather than configuration. The scores use the presets' props as they are.
//
// RANK ROBUSTNESS (rankRobustness): Monte-Carlo over weight vectors — uniform on the simplex of all profile
//   criteria (Dirichlet(1, …, 1)) and Dirichlet concentrated around each profile (α_c = κ·w_c/Σw, κ = 40:
//   each weight varies by about ±√(w(1−w)/κ) ≈ ±0.05–0.08) → probability each design ranks #1 and in the top 3,
//   mean rank; with hard fails ranked last ('rank') and on the score alone ('ignore').
//
// SENSITIVITY (sensitivityStudy): one-at-a-time perturbations of physical assumptions applied to every design
//   (SENSITIVITY_CASES: C_D0 ±15 %, battery specific energy ±10 %, cruise propulsive efficiency ±0.05, hover
//   figure of merit ±0.05, hotel power +15 W, and two operating-point variants), first-order recomputation of
//   cruise / hover power, mission energy, field endurance and the −10 °C (cold-soaked / pre-warmed, self-heating)
//   endurance from each result's `basis` (perturbMetrics, method in its header) and re-ranking under the
//   efficiency profile.

import { G0 } from '../core/math.js';
import { createRng } from '../core/rng.js';
import { createBattery, CHEMISTRY } from '../physics/battery.js';
import { buildVehicle } from '../vehicle/builder.js';
import { runMission } from '../sim/simulator.js';
import { makeTrimContext, bestTrimAt, trimHover, fwTrim } from './trim.js';
import {
  powerCurve, enduranceStudy, enduranceEstimate, enduranceBudget, staticThrustToWeight, windHoverCheck, transitionEnergyEstimate,
  hoverEfficiency, missionEnergy, coldEnduranceStudy, enduranceThermal, cruiseTrim, REFERENCE_MISSION,
} from './performance.js';

export const DEFAULT_WEIGHTS = {
  endurance: 0.30, hoverPower: 0.10, transitionEnergy: 0.10, gustHold: 0.15, complexity: 0.15, mass: 0.10, transport: 0.10,
};

export const REQ = {
  enduranceMin: 45,        // SKY3-001, min of fixed-wing cruise after VTOL segments and 20 % reserve
  tw: 1.8,                 // SKY3-009
  twBalancedMin: 1.3,      // SKY3-008: worst-corner moment-balanced T/W (< 30 % control headroom → fail)
  gustHoldFailM: 4,        // SKY3-009b: hover hold error that counts as a failure (2 m = pass target)
  gustHoldTargetM: 2,
  gustHoldGoalM: 0.25,     // scoring goal (logTolerance)
  touchdownVz: 1.5,        // SKY3-020
  loadFactor: 2.5,         // SKY3-004 limit load (×1.5 → 3.75 ultimate)
  payloadKg: 1.5,          // SKY3-017
  windHoverMs: 10,         // SKY3-008/009 gusts to 10 m/s
  coldC: -10, hotC: 40,    // SKY3-008 envelope
  prewarmC: 20,            // cold-weather procedure: pack kept at ≥ 20 °C until take-off
  packTempMaxC: 60,        // Li-ion cell discharge temperature limit (Molicel P45B: −40 … 60 °C)
};

export const CRITERIA = {
  endurance: { label: 'Cruise endurance', key: 'enduranceMin', better: 'high', unit: 'min', norm: 'threshold', threshold: REQ.enduranceMin, goal: 90, req: 'SKY3-001' },
  hoverPower: { label: 'Hover power', key: 'hoverPowerW', better: 'low', unit: 'W', norm: 'relative' },
  transitionEnergy: { label: 'Transition energy (both ways)', key: 'transitionEnergyWh', better: 'low', unit: 'Wh', norm: 'relative' },
  gustHold: { label: 'Hover gust hold, controller error (worst of side / head-on)', key: 'gustHoldErrM', better: 'low', unit: 'm', norm: 'logTolerance', limit: REQ.gustHoldFailM, goal: REQ.gustHoldGoalM, req: 'SKY3-009', proxy: 'windMargin' },
  complexity: { label: 'Mechanical complexity', key: 'complexityIndex', better: 'low', unit: '', norm: 'relative' },
  mass: { label: 'Takeoff mass', key: 'mtow', better: 'low', unit: 'kg', norm: 'relative' },
  transport: { label: 'Sedan-trunk transport', key: 'transportScore', better: 'high', unit: '', norm: 'passfail', req: 'SKY3-014' },
  thrustToWeight: { label: 'Static thrust-to-weight', key: 'tw', better: 'high', unit: '', norm: 'threshold', threshold: REQ.tw, goal: 2.4, req: 'SKY3-009' },
  missionEnergy: { label: 'Reference-mission energy', key: 'missionEnergyWh', better: 'low', unit: 'Wh', norm: 'relative' },
  enduranceCold: { label: 'Endurance at −10 °C (cold-soaked pack)', key: 'enduranceColdMin', better: 'high', unit: 'min', norm: 'threshold', threshold: REQ.enduranceMin, goal: 90, req: 'SKY3-001/008' },
  windMargin: { label: '10 m/s wind hover thrust margin (worst orientation)', key: 'windMarginWorst', better: 'high', unit: '', norm: 'threshold', threshold: 0, goal: 0.4, req: 'SKY3-009' },
  twMargin: { label: 'Moment-balanced T/W, worst temperature corner', key: 'twBalancedWorst', better: 'high', unit: '', norm: 'threshold', threshold: REQ.twBalancedMin, goal: REQ.tw, req: 'SKY3-008/009' },
  // pass fraction of the closed-loop validation sweep's steady-wind transition missions (6.5 m/s + turbulence,
  // wind from 0°/90°/180°, every seed): s = fraction passed (every failed run costs the same). Attached by
  // scripts/trade-study.js from docs/validation/robustness-seeds.json (windTransitionRobustness), never computed here.
  transitionRobustness: { label: 'Wind-transition pass fraction (closed-loop validation sweep)', key: 'transitionRobustness', better: 'high', unit: '', norm: 'threshold', threshold: 0, goal: 1, req: 'SKY3-002', source: 'validation' },
};

/**
 * Named weight profiles (UI selector; rankRobustness samples around each). Weights sum to 1.
 *   balanced     SPEC §6 default weights (unchanged).
 *   efficiency   the team's priority: reference-mission energy (0.75) and the cold-soaked −10 °C endurance (0.25:
 *                the energy margin at the requirement's cold corner, SKY3-001 within SKY3-008). Hover power and
 *                transition energy are NOT criteria here: both are already inside missionEnergy (the reference
 *                mission flies ≈ 1 min of hover and one transition pair), so weighting them again counted them twice
 *                (the old profile, 0.50 / 0.20 endurance / 0.15 hover / 0.15 transition, ranked a design with 4.8 %
 *                more mission energy first). Exposure to extra hover / transitions is reported, unscored, by
 *                efficiencyExposure. (Lead decision on structural grounds, before results.)
 *   robustness   gust hold worst direction (0.25), wind-transition pass fraction of the closed-loop validation sweep
 *                (0.25; dropped from the weight sum when the sweep file is unavailable), worst-corner moment-balanced
 *                T/W (0.20), 10 m/s wind margin worst orientation (0.15), cold-soaked −10 °C endurance (0.15).
 *   simplicity   mechanical complexity (0.50), take-off mass (0.25), transport (0.25).
 */
export const WEIGHT_PROFILES = deepFreeze({
  balanced: { label: 'Balanced (SPEC §6)', description: 'Default weights: endurance, hover/transition power, gust hold, complexity, mass, transport.', weights: { ...DEFAULT_WEIGHTS } },
  efficiency: {
    label: 'Power efficiency', description: 'Reference-mission energy (take-off, hover holds, both transitions, 45 min cruise, landing) and the cold-soaked −10 °C endurance (energy margin at the cold corner). Hover and transition energy are inside the mission energy; extra-hover / extra-transition exposure is reported separately, unscored.',
    weights: { missionEnergy: 0.75, enduranceCold: 0.25 },
  },
  robustness: {
    label: 'Robustness', description: 'Gust hold (worst of side / head-on), wind-transition pass fraction (closed-loop validation sweep, when available), worst-corner T/W headroom, 10 m/s wind margin in the worst orientation, cold-soaked endurance at −10 °C.',
    weights: { gustHold: 0.25, transitionRobustness: 0.25, twMargin: 0.20, windMargin: 0.15, enduranceCold: 0.15 },
  },
  simplicity: { label: 'Simplicity', description: 'Mechanical complexity (actuators, tilt mechanisms), take-off mass, sedan-trunk transport.', weights: { complexity: 0.50, mass: 0.25, transport: 0.25 } },
});

/** Complexity index: motors + 1.5 per tilt mechanism (+0.5 per heavy wing pivot) + 0.25 per surface servo. */
export function complexityIndex(model) {
  const tilts = model.servos.filter((s) => s.kind === 'tilt');
  const wingPivots = model.surfaces.filter((s) => s.tiltServo >= 0).map((s) => s.tiltServo);
  const heavy = new Set(wingPivots).size;
  const surf = model.servos.filter((s) => s.kind === 'surface').length;
  return model.rotors.length + 1.5 * tilts.length + 0.5 * heavy + 0.25 * surf;
}

// ------------------------------------------------------------------------------------------ cache
const CACHE_MAX = 32;
const cache = new Map();
export function clearEvaluationCache() { cache.clear(); }
function cacheGet(k) { if (!cache.has(k)) return null; const v = cache.get(k); cache.delete(k); cache.set(k, v); return v; }
function cachePut(k, v) { cache.set(k, v); while (cache.size > CACHE_MAX) cache.delete(cache.keys().next().value); }

/** Recursively freeze plain objects/arrays (typed arrays cannot be frozen and are skipped). Returns o. */
export function deepFreeze(o) {
  if (!o || typeof o !== 'object' || Object.isFrozen(o) || ArrayBuffer.isView(o)) return o;
  for (const k of Object.keys(o)) deepFreeze(o[k]);
  return Object.freeze(o);
}

const fin = (x) => (Number.isFinite(x) ? x : null);
/** x.toFixed(d), with more decimals while the rounded value would not show that x is below `lim`. */
const below = (x, lim, d = 1) => { let s = x.toFixed(d); while (d < 4 && x < lim && parseFloat(s) >= lim) s = x.toFixed(++d); return s; };

/**
 * Hover-gust scenario of scripts/validate.js ('gust' from 90°, wind seed 3; 'gust0' from 0°, wind seed 4) at seed
 * offset K: wind (Dryden) seed + K and simulator (sensor-noise) seed 1 + K — validate.js --seeds K uses the same
 * offsets, so K = 0, 5, 9, 13 reproduce docs/validation/robustness-seeds.* run for run.
 */
function gustEnv(env, dirDeg, opts, K = 0) {
  const seed = (dirDeg === 90 ? 3 : dirDeg === 0 ? 4 : 5) + K;
  return { ...env, wind: { meanSpeed: opts.gustWind ?? 6.5, meanDirDeg: dirDeg, turbulence: 'auto', gusts: [{ tStart: 25, duration: 3, amplitude: opts.gustAmp ?? 3.5, dirDeg }], seed } };
}

/** Turbulence seed offsets of the hover-gust missions in the documented trade study (= validate.js --seeds). */
export const GUST_SEEDS = Object.freeze([0, 5, 9, 13]);

/**
 * Sensor option of the flown energy missions (transition-test; flyConversionCruise): the realistic profile (or the
 * SKY3_SENSORS profile) without the pitot calibration scale error — see the header, FLOWN MISSIONS.
 */
export const MISSION_SENSORS = Object.freeze({ airspeedScaleSigma: 0 });

/**
 * Gust-hold metrics from hover-gust runs [{ dir (deg the gust comes from), seed (offset, default 0), s
 * (Simulator.summary()) }], any number of turbulence realisations (seeds) per direction. The max horizontal hold
 * error of ONE run is a single sample of a random variable: over the validation seeds it spreads up to 6× (e.g.
 * tailsitter head-on 0.37 … 2.35 m, Osprey side 0.72 … 3.07 m), so a ranking on one realisation is luck.
 * Two error measures per run (Simulator.summary().gustHold):
 *   TRUE error (maxM)        the aircraft's real horizontal drift; with the realistic sensor profile it includes the
 *                            GNSS/EKF position drift (Gauss–Markov, ≈ 0.4–0.5 m over the hold, the same statistics
 *                            for every design). The requirement is about where the aircraft really is, so SKY3-009b
 *                            GRADES and the > 4 m hard fail use the worst TRUE run.
 *   CONTROLLER error (ctrlMaxM) the hold error on the controller's own navigation estimate: the design-dependent part
 *                            (airframe + control law + wind response). It is the SCORED figure, because a common
 *                            additive drift only adds noise to a comparison between designs (with it, five designs
 *                            sat within 0.72–0.78 m). Falls back to the true error for summaries without ctrlMaxM.
 *   gustHoldSideM / gustHoldHeadM   seed-mean of the TRUE max error, gust from 90° / 0°
 *   gustHoldSideMaxM / …HeadMaxM    worst TRUE run of that direction
 *   gustHoldMaxM      worst TRUE run over all directions and seeds — GRADED (SKY3-009b) and hard-failed (> 4 m)
 *   gustHoldTrueErrM  worse direction of the TRUE seed means (reported)
 *   gustHoldCtrlSideM / gustHoldCtrlHeadM / gustHoldCtrlMaxM  the same for the CONTROLLER error
 *   gustHoldErrM      worse direction of the CONTROLLER seed means — the SCORED figure
 *   gustHoldWorstDirDeg (direction of gustHoldErrM), gustHoldRmsM (worse direction, seed-mean TRUE RMS), gustSeeds
 *   (runs per direction), gustOk = no run crashed. All null unless every run produced a hold record. With one run
 *   per direction mean = max and the figures are those of that run.
 */
export function gustMetrics(runs) {
  const dirs = [...new Set(runs.map((x) => x.dir))];
  const ok = runs.length > 0 && runs.every((x) => Number.isFinite(x.s?.gustHold?.maxM));
  const ctrl = (x) => { const g = x.s?.gustHold; return Number.isFinite(g?.ctrlMaxM) ? g.ctrlMaxM : g?.maxM; };
  const mean = (a) => (a.length && a.every(Number.isFinite) ? a.reduce((u, v) => u + v, 0) / a.length : null);
  const per = Object.fromEntries(dirs.map((d) => {
    const rs = runs.filter((x) => x.dir === d);
    const e = rs.map((x) => x.s?.gustHold?.maxM), r = rs.map((x) => x.s?.gustHold?.rmsM), ec = rs.map(ctrl);
    return [d, {
      mean: mean(e), max: e.every(Number.isFinite) ? Math.max(...e) : null, rms: mean(r), n: rs.length,
      cMean: mean(ec), cMax: ec.every(Number.isFinite) ? Math.max(...ec) : null,
    }];
  }));
  let worstDir = null, worstTrue = null;
  if (ok) for (const d of dirs) {
    if (worstDir == null || per[d].cMean > per[worstDir].cMean) worstDir = d;
    if (worstTrue == null || per[d].mean > per[worstTrue].mean) worstTrue = d;
  }
  return {
    gustHoldSideM: per[90]?.mean ?? null, gustHoldHeadM: per[0]?.mean ?? null,
    gustHoldSideMaxM: per[90]?.max ?? null, gustHoldHeadMaxM: per[0]?.max ?? null,
    gustHoldTrueErrM: ok ? per[worstTrue].mean : null,
    gustHoldCtrlSideM: per[90]?.cMean ?? null, gustHoldCtrlHeadM: per[0]?.cMean ?? null,
    gustHoldCtrlMaxM: ok ? Math.max(...dirs.map((d) => per[d].cMax)) : null,
    gustHoldErrM: ok ? per[worstDir].cMean : null, gustHoldWorstDirDeg: ok ? worstDir : null,
    gustHoldMaxM: ok ? Math.max(...dirs.map((d) => per[d].max)) : null,
    gustHoldRmsM: ok ? Math.max(...dirs.map((d) => per[d].rms).filter(Number.isFinite)) : null,
    gustSeeds: dirs.length ? Math.min(...dirs.map((d) => per[d].n)) : 0,
    gustOk: runs.every((x) => !x.s?.crashed),
  };
}

/** Worst known hover-gust hold error of a metrics object (graded / hard-failed figure): max of the worst run and
 *  the scored seed-mean (a caller may set only gustHoldErrM, e.g. from one flown hover-gust mission). */
export function gustHoldWorst(m = {}) {
  const v = [m.gustHoldMaxM, m.gustHoldErrM].filter(Number.isFinite);
  return v.length ? Math.max(...v) : null;
}

/** Steady-wind transition cases of the closed-loop validation sweep (scripts/validate.js): 6.5 m/s + turbulence. */
export const WIND_TRANSITION_CASES = Object.freeze(['wind0', 'wind90', 'wind180']);

/**
 * transitionRobustness criterion from the closed-loop validation sweep: per design, the fraction of its steady-wind
 * transition runs (WIND_TRANSITION_CASES, every seed in the file) that passed validate.js's criteria.
 * runs: the sweep's `results` array ([{ preset, case, seed, pass }]); ids: the evaluated designs.
 * Returns { rows: { id: { passed, n, fraction } }, complete } — complete = every id has at least one wind run. The
 * criterion is only meaningful for the whole set: callers attach it to NO design unless complete (a design without
 * runs would otherwise score 0 on it), and it is then dropped from every weight sum (effectiveWeights).
 */
export function windTransitionRobustness(runs, ids) {
  const rows = {};
  for (const id of ids || []) {
    const rs = (runs || []).filter((r) => r && r.preset === id && WIND_TRANSITION_CASES.includes(r.case));
    if (!rs.length) continue;
    const passed = rs.filter((r) => r.pass === true).length;
    rows[id] = { passed, n: rs.length, fraction: passed / rs.length };
  }
  return { rows, complete: (ids || []).length > 0 && (ids || []).every((id) => rows[id]) };
}

/**
 * Evaluate one preset.
 * opts: { quick, missions = true, gust = true, vMax = 26, step = 1, cruiseV (default control.cruiseSpeed),
 *         cruiseTime = 30 (s, transition-test), gustWind = 6.5, gustAmp = 3.5, gustDirs = [90, 0],
 *         temps = [−10, 40], cache = true }
 * Returns { id, name, config, recommended, quick, metrics, powerCurve, endurance, enduranceStudy, coldStudy,
 *           hotThermal, tw, windHover, hoverEff, transitionEstimate, missionEnergy, mission, gust, gustHead,
 *           basis, ms }. Metrics keys follow SPEC §6 plus extras. Cached results are deep-frozen.
 */
export function evaluatePreset(params, env = {}, opts = {}) {
  const quick = opts.quick ?? (opts.missions === false && opts.gust === false);
  const doMission = !quick && opts.missions !== false;
  const doGust = !quick && opts.gust !== false;
  const key = JSON.stringify([params, env, quick, doMission, doGust, opts.vMax, opts.step, opts.cruiseV, opts.cruiseTime, opts.gustWind, opts.gustAmp, opts.gustDirs, opts.gustSeeds, opts.temps]);
  if (opts.cache !== false) { const c = cacheGet(key); if (c) return c; }
  const t0 = Date.now();
  const model = buildVehicle(params);
  const ctx = makeTrimContext(model, env);
  const pc = powerCurve(model, env, { vMax: opts.vMax ?? 26, step: opts.step ?? 1, ctx });
  const tField = env.tempC ?? 15;
  const temps = opts.temps || [REQ.coldC, REQ.hotC];
  const tw = staticThrustToWeight(model, env, { ctx });
  const twT = temps.map((t) => staticThrustToWeight(model, { ...env, tempC: t }));
  const wind = windHoverCheck(model, env, { ctx, V: REQ.windHoverMs });
  const trEst = transitionEnergyEstimate(model, pc);
  const he = pc.points[0]?.feasible ? hoverEfficiency(model, ctx, pc.points[0]) : null;
  const cruiseV = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  const d = model.derived || {};
  const payload = params.mass?.payload ?? model.params?.mass?.payload ?? null;
  const metrics = {
    mtow: model.mass,
    emptyMass: model.mass - (payload ?? 0),
    payloadKg: payload,
    hoverPowerW: fin(pc.pHover),
    cruiseV, cruisePowerW: fin(pc.pCruise),
    vStall: fin(pc.vStall), vStallAero: fin(pc.vStallAero), fwLimit: pc.fwLimit,
    vMinPower: fin(pc.vMinPower), pMinPowerW: fin(pc.pMinPower),
    vBestEndurance: fin(pc.vBestEndurance), pAtVbeW: fin(pc.pAtVbe), vBestRange: fin(pc.vBestRange), vMaxFw: fin(pc.vMaxFw),
    vBestEnduranceConstrained: fin(pc.vBestEnduranceConstrained), pAtVbeConstrainedW: fin(pc.pAtVbeConstrained), vBestRangeConstrained: fin(pc.vBestRangeConstrained),
    LDmax: pc.polar ? pc.polar.LDmax : null, CD0: pc.polar ? pc.polar.CD0 : null, oswald: pc.polar ? pc.polar.e : null,
    // power-efficiency context
    cruiseWhPerKm: Number.isFinite(pc.pCruise) ? pc.pCruise / (3.6 * cruiseV) : null,
    bestRangeWhPerKm: Number.isFinite(pc.pAtVbrConstrained) && pc.vBestRangeConstrained > 0 ? pc.pAtVbrConstrained / (3.6 * pc.vBestRangeConstrained) : null,
    cruiseBestPowerW: fin(pc.cruiseBest?.Pbus), cruiseBestMode: pc.cruiseBest?.mode ?? null, cruiseBestSavingW: fin(pc.cruiseBest?.savingW),
    hoverFM: fin(he?.FM), hoverIdealW: fin(he?.idealW), diskLoadingNm2: fin(he?.diskLoadingNm2), hoverPowerLoadingNkW: fin(he?.powerLoadingNkW),
    tw: fin(tw.tw), twNoSag: fin(tw.twNoSag), twBalanced: fin(tw.twBalanced),
    // trim status of the hover and design-cruise points (feasible / infeasible / not-converged; G9)
    hoverTrimStatus: pc.points?.find((p) => p.V === 0)?.status ?? (Number.isFinite(pc.pHover) ? 'feasible' : 'infeasible'),
    cruiseTrimStatus: pc.cruise?.status ?? (Number.isFinite(pc.pCruise) ? 'feasible' : 'infeasible'),
    fullThrottleCurrentA: fin(tw.Ibus), fullThrottleCellA: fin(tw.cellCurrentA), maxCellA: fin(tw.maxCellA), currentLimitOk: tw.currentLimitOk,
    windOk: wind.ok, windAllDirOk: wind.allDirOk, windHeadOk: !!wind.head?.feasible, windSideOk: !!wind.side?.feasible,
    windHeadMargin: wind.head?.feasible ? wind.head.thrustMargin : null, windSideMargin: wind.side?.feasible ? wind.side.thrustMargin : null,
    windMarginWorst: fin(wind.worstMargin), windMarginBest: fin(wind.bestMargin), windHeadFace: wind.head?.face ?? null,
    motorCount: model.rotors.length,
    servoCount: model.servos.length,
    tiltCount: model.servos.filter((s) => s.kind === 'tilt').length,
    actuatorCount: model.rotors.length + model.servos.length,
    complexityIndex: complexityIndex(model),
    transportOk: d.transport?.ok ?? null,
    transportScore: d.transport ? (d.transport.ok ? 1 : 0) : null,
    payloadBayOk: d.payloadBay ? d.payloadBay.length >= 0.3 && d.payloadBay.width >= 0.2 : null,
    propClearanceOk: d.propClearance ? !!d.propClearance.ok : null,
    staticMargin: d.staticMargin ?? d.staticMarginEst ?? null,
    hoverBalanceOk: Array.isArray(d.hoverShares) ? d.hoverShares.every((s) => s >= -1e-6) : null,
    usableWh: ctx.battery?.usableWh ?? null,
    transitionEnergyEstWh: fin(trEst.totalWh),
  };
  temps.forEach((t, i) => {
    if (t === REQ.coldC) metrics.twCold = fin(twT[i].tw);
    else if (t === REQ.hotC) metrics.twHot = fin(twT[i].tw);
    metrics[`tw_${t}C`] = fin(twT[i].tw);
  });
  // worst-corner moment-balanced T/W (first rotor to saturate; scales with the static T/W of the same rotor set)
  {
    const all = [tw.tw, ...twT.map((x) => x.tw)].filter(Number.isFinite);
    metrics.twWorst = all.length ? Math.min(...all) : null;
    metrics.twBalancedWorst = Number.isFinite(tw.twBalanced) && tw.tw > 0 && metrics.twWorst != null ? (tw.twBalanced * metrics.twWorst) / tw.tw : null;
  }
  let mission = null, gust = null, gustHead = null;
  if (doMission) {
    const r = runMission(model, { env, missionType: 'transition-test', sensors: { ...MISSION_SENSORS }, missionOpts: { cruiseSpeed: cruiseV, cruiseTime: opts.cruiseTime ?? 30 }, maxTime: 300 });
    const s = r.summary;
    mission = s;
    metrics.missionOk = !s.crashed && s.finished && !!s.front && !!s.back;
    const fte = flownTransitionEnergy(s, pc.pCruise);
    metrics.frontEnergyWh = fte.frontWh;
    metrics.frontAccelWh = fte.accelWh;
    metrics.backEnergyWh = fte.backWh;
    metrics.transitionEnergyFlownWh = fte.totalWh;
    metrics.frontDuration = s.front?.duration ?? null;
    metrics.frontAltLoss = s.front?.altLoss ?? null;
    metrics.peakPowerW = s.phases.length ? Math.max(...s.phases.map((p) => p.peakPowerW)) : null;
    metrics.touchdownVz = s.touchdownVz;
    // flight loads exclude gear contact (SKY3-004 is a flight-load limit; the landing impulse is a gear load)
    metrics.maxNz = s.maxNzAir ?? s.maxNz;
    metrics.minNz = s.minNzAir ?? s.minNz;
    metrics.maxLoadG = s.maxLoadG ?? null;
    metrics.maxNzWithGround = s.maxNz;
    metrics.missionHoverPowerW = s.hoverSteadyPowerW ?? null;
    metrics.missionCruisePowerW = s.cruiseSteadyPowerW ?? null;
  }
  let gustRuns = null;
  if (doGust) {
    const dirs = opts.gustDirs || [90, 0];
    const seeds = opts.gustSeeds?.length ? opts.gustSeeds : [0];
    const runs = [];
    for (const K of seeds) for (const dir of dirs) runs.push({ dir, seed: K, s: runMission(model, { env: gustEnv(env, dir, opts, K), missionType: 'hover-gust', missionOpts: { hoverTime: 40 }, maxTime: 150, seed: 1 + K }).summary });
    const side = runs.find((x) => x.dir === 90) || runs[0], head = runs.find((x) => x.dir === 0) || null;
    gust = side ? side.s : null;   // seed-offset-0 summaries (UI / back-compat); every run is in gustRuns
    gustHead = head && head !== side ? head.s : null;
    gustRuns = runs.map((x) => ({ dir: x.dir, seed: x.seed, crashed: !!x.s?.crashed, maxM: x.s?.gustHold?.maxM ?? null, ctrlMaxM: x.s?.gustHold?.ctrlMaxM ?? null, rmsM: x.s?.gustHold?.rmsM ?? null, altMaxM: x.s?.gustHold?.altMaxM ?? null }));
    Object.assign(metrics, gustMetrics(runs));
  }
  // transition energy for the budget and the criterion: flown when available, else the curve estimate
  const flown = metrics.transitionEnergyFlownWh;
  metrics.transitionEnergyWh = Number.isFinite(flown) ? flown : metrics.transitionEnergyEstWh;
  metrics.transitionEnergySource = Number.isFinite(flown) ? 'flown' : Number.isFinite(metrics.transitionEnergyEstWh) ? 'estimate' : null;
  const eTr = Number.isFinite(metrics.transitionEnergyWh) ? metrics.transitionEnergyWh : 0;
  const es = enduranceStudy(model, env, { temps: [tField, ...temps], cruiseV, ctx, pHover: pc.pHover ?? undefined, pCruise: pc.pCruise ?? undefined, transitionEnergyWh: eTr });
  const nom = es.nominal;
  metrics.enduranceMin = nom.feasible ? nom.cruiseMinutes : 0;
  // F20 budget fields (audit G9): budget status (complete / infeasible / partial), pack limits along the profile, the charge
  // reserve (hover minutes / energy at touchdown) and the landing state with the static T/W there (SKY3-009a at landing)
  metrics.enduranceStatus = nom.status ?? null;
  metrics.enduranceLimitsOk = nom.limitsOk ?? null;
  metrics.enduranceViolations = Array.isArray(nom.violations) ? nom.violations.map((v) => v.name) : [];
  metrics.reserveHoverMin = fin(nom.reserve?.hoverMinutes);
  metrics.reserveWh = fin(nom.reserve?.energyWh);
  metrics.landingSocEc = fin(nom.landing?.socEc);
  metrics.landingPackTempC = fin(nom.landing?.packTempC);
  metrics.twLanding = fin(nom.landing?.tw);
  metrics.twBalancedLanding = fin(nom.landing?.twBalanced);
  {
    const lt = es.cases.map((c) => c.landing?.tw).filter(Number.isFinite);
    metrics.twLandingMin = lt.length ? Math.min(...lt) : null;   // worst over the temperature cases of the study
  }
  metrics.enduranceTotalMin = nom.totalMinutes;
  metrics.rangeKm = nom.rangeKm;
  metrics.usableProfileWh = nom.usableWh;
  metrics.availableWh = fin(nom.availableWh);
  es.cases.slice(1).forEach((c) => {
    const v = c.feasible ? c.cruiseMinutes : 0;
    if (c.tempC === REQ.hotC) metrics.enduranceHotMin = v;
    metrics[`endurance_${c.tempC}C_Min`] = v;   // isothermal (pack at ambient throughout)
  });
  metrics.enduranceWorstMin = Math.min(...es.cases.map((c) => (c.feasible ? c.cruiseMinutes : 0)));
  // cold corner with pack self-heating: cold-soaked / pre-warmed (powers at the cold air density from the study)
  let coldStudy = null, hotThermal = null;
  // nominal with self-heating (context: the isothermal enduranceMin above is the conservative SKY3-001 figure)
  if (model.battery && nom.feasible) {
    const tn = enduranceThermal(model, env, { cruiseV, pHover: pc.pHover, pCruise: pc.pCruise, transitionEnergyWh: eTr });
    metrics.enduranceNominalThermalMin = tn.feasible ? tn.cruiseMinutes : 0;
  }
  const caseAt = (t) => es.cases.find((c) => c.tempC === t);
  const pHref = pc.pHover;
  const trAt = (c) => (Number.isFinite(c?.hoverPowerW) && pHref > 0 ? (eTr * c.hoverPowerW) / pHref : eTr);
  let coldBasis = null;
  if (temps.includes(REQ.coldC) && model.battery) {
    const c = caseAt(REQ.coldC);
    coldStudy = coldEnduranceStudy(model, env, { tempC: REQ.coldC, prewarmC: REQ.prewarmC, cruiseV, pHover: c?.hoverPowerW, pCruise: c?.cruisePowerW, transitionEnergyWh: trAt(c) });
    // cold operating points for the sensitivity study (perturbMetrics re-runs the cold endurance from these):
    // the same inputs as the cold study, plus the airplane-mode power at V_be,c and the cheapest configuration's
    // power at the design speed, both trimmed at the cold air density
    const coldEnv = { ...env, tempC: REQ.coldC };
    let cctx = null;
    const cold = () => (cctx ||= makeTrimContext(model, coldEnv));
    const vbeC = Number.isFinite(pc.vBestEnduranceConstrained) ? cruiseTrim(model, coldEnv, pc.vBestEnduranceConstrained, cold()) : null;
    let bestC = null;
    if (pc.cruiseBest && pc.cruiseBest.mode !== 'fw' && pc.cruiseBest.savingW > 0.5) { const b = bestTrimAt(cold(), cruiseV, { allVtol: true }); bestC = b.best ? b.best.Pbus : null; }
    coldBasis = {
      tempC: REQ.coldC, prewarmC: REQ.prewarmC, pHover: fin(c?.hoverPowerW), pCruise: fin(c?.cruisePowerW), transitionWh: fin(trAt(c)),
      rhoRatio: Number.isFinite(c?.rho) && ctx.rho > 0 ? c.rho / ctx.rho : null, vbePbus: fin(vbeC?.Pbus), bestPbus: fin(bestC),
    };
    const v = (e) => (e && e.feasible ? e.cruiseMinutes : 0);
    metrics.enduranceColdMin = v(coldStudy.soaked);
    metrics.enduranceColdWarmMin = v(coldStudy.prewarmed);
    metrics.enduranceColdIsoMin = coldStudy.isothermal ? v(coldStudy.isothermal) : null;
    metrics.packTempColdLandC = fin(coldStudy.soaked.packTempLandC);
    metrics.packTempColdWarmLandC = fin(coldStudy.prewarmed.packTempLandC);
    metrics.thermalModel = coldStudy.thermal?.source ?? null;
  }
  if (temps.includes(REQ.hotC) && model.battery) {
    const c = caseAt(REQ.hotC);
    hotThermal = enduranceThermal(model, { ...env, tempC: REQ.hotC }, { cruiseV, pHover: c?.hoverPowerW, pCruise: c?.cruisePowerW, transitionEnergyWh: trAt(c) });
    metrics.packTempHotMaxC = fin(hotThermal.packTempMaxC);
  }
  // maximum endurance at the best-endurance speed constrained to ≥ 1.25·Vs
  const ebe = Number.isFinite(pc.vBestEnduranceConstrained)
    ? enduranceEstimate(model, env, { cruiseV: pc.vBestEnduranceConstrained, ctx, pHover: pc.pHover ?? undefined, pCruise: pc.pAtVbeConstrained ?? undefined, transitionEnergyWh: eTr })
    : null;
  metrics.enduranceAtVbeMin = ebe && ebe.feasible ? ebe.cruiseMinutes : null;
  // reference-mission energy (flown segments when the transition-test mission was flown) and battery margin
  const me = missionEnergy(model, { pHover: pc.pHover, pCruise: pc.pCruise, cruiseV, hoverEff: he, transition: trEst, flown: mission, availableWh: nom.availableWh });
  metrics.missionEnergyWh = fin(me.totalWh);
  metrics.missionVtolWh = fin(me.vtolWh);
  metrics.missionCruiseWh = fin(me.cruiseWh);
  metrics.missionEnergySource = me.totalWh != null ? me.source : null;
  metrics.batteryMarginPct = fin(me.batteryMarginPct);
  // plain-data basis for the sensitivity study (structured-clone safe: survives worker transfer)
  const basis = {
    tempC: tField, avionicsW: model.avionicsPowerW || 0, batterySpec: model.battery ? { ...model.battery } : null, hoverTimeS: 90, reserveFrac: REFERENCE_MISSION.reserveFrac,
    hover: { Pbus: fin(pc.pHover), idealW: fin(he?.idealW), FM: fin(he?.FM) },
    cruise: {
      V: cruiseV, Pbus: fin(pc.pCruise), propPowerW: fin(pc.cruise?.propPowerW), dragN: fin(pc.cruise?.dragN),
      D0N: pc.polar && model.ref?.S ? 0.5 * ctx.rho * cruiseV * cruiseV * model.ref.S * pc.polar.CD0 : null,
    },
    vbe: { V: fin(pc.vBestEnduranceConstrained), Pbus: fin(pc.pAtVbeConstrained) },
    cruiseBest: pc.cruiseBest ? { ...pc.cruiseBest } : null,
    transitionWh: eTr,
    cold: coldBasis,
    missionSegments: me.segments.map((s) => ({ id: s.id, wh: s.wh, s: s.s, source: s.source })),
  };
  const result = {
    id: params.id, name: params.name, config: params.config, recommended: !!params.recommended, quick,
    metrics, powerCurve: pc, endurance: nom, enduranceStudy: es, coldStudy, hotThermal, enduranceAtVbe: ebe, tw: { field: tw, temps: twT.map((x, i) => ({ tempC: temps[i], ...x })) },
    windHover: wind, hoverEff: he, transitionEstimate: trEst, missionEnergy: me, mission, gust, gustHead, gustRuns, basis, ms: Date.now() - t0,
  };
  if (opts.cache !== false) { deepFreeze(result); cachePut(key, result); }
  return result;
}

/**
 * Flown transition energy (Wh) from a transition-test Simulator.summary(), booked to the same end state for every
 * design. The 'front' phase ends where the controller hands over to fixed-wing mode, at a design-dependent airspeed
 * (≈ 14–17 m/s); the rest of the acceleration to the cruise speed is flown in the first 'cruise' phase. So:
 *   totalWh = front phase + accelWh + back phase,  accelWh = first cruise phase energy − P_cruise,trim × its duration
 * (≈ 0.06–0.17 Wh for a 30 s cruise; signed: it also carries the small flown-vs-trim cruise power difference over
 * that phase). Before this, designs that hand over early looked cheaper in the transitionEnergy criterion; the
 * reference-mission energy was not affected (it adds every flown phase). Returns { frontWh, backWh, accelWh, totalWh }
 * (null where not available; accelWh null → 0 in the total).
 */
export function flownTransitionEnergy(summary, pCruise) {
  const fe = summary?.front?.energyWh, be = summary?.back?.energyWh;
  const cr1 = (summary?.phases || []).find((p) => p.name === 'cruise');
  const accel = cr1 && Number.isFinite(pCruise) && Number.isFinite(cr1.energyWh) && Number.isFinite(cr1.duration) ? cr1.energyWh - (pCruise * cr1.duration) / 3600 : null;
  return {
    frontWh: fin(fe), backWh: fin(be), accelWh: fin(accel),
    totalWh: Number.isFinite(fe) && Number.isFinite(be) ? fe + be + (Number.isFinite(accel) ? accel : 0) : null,
  };
}

function safeEvaluate(p, env, opts) {
  try {
    return evaluatePreset(p, env, opts);
  } catch (e) {
    return { id: p.id, name: p.name, error: String((e && e.stack) || e), metrics: {} };
  }
}

/** Evaluate a list of presets (synchronous). opts as evaluatePreset plus onProgress(i, n, id). */
export function evaluateAll(presetParamsList, env = {}, opts = {}) {
  return presetParamsList.map((p, i) => {
    if (opts.onProgress) opts.onProgress(i, presetParamsList.length, p.id);
    return safeEvaluate(p, env, opts);
  });
}

/**
 * Async variant for UI threads: yields to the event loop before each preset (so progress can render and a
 * cancel click can land) and stops early when opts.signal (AbortSignal) is aborted. Each preset is still one
 * synchronous block of ≈ 0.5–1.5 s (quick) / ≈ 20 s (full); for a responsive page use a Web Worker.
 */
export async function evaluateAllAsync(presetParamsList, env = {}, opts = {}) {
  const out = [];
  for (let i = 0; i < presetParamsList.length; i++) {
    if (opts.signal?.aborted) break;
    if (opts.onProgress) opts.onProgress(i, presetParamsList.length, presetParamsList[i].id);
    await new Promise((r) => setTimeout(r, 0));
    const r = safeEvaluate(presetParamsList[i], env, opts);
    out.push(r);
    if (opts.onResult) opts.onResult(r, i);
  }
  return out;
}

/** Hard-requirement failures visible in a metrics object (only metrics that were evaluated count). */
export function hardFailures(m = {}) {
  const f = [];
  const add = (id, metric, value, limit, text) => f.push({ id, metric, value, limit, text });
  if (Number.isFinite(m.enduranceMin) && m.enduranceMin < REQ.enduranceMin) add('SKY3-001', 'enduranceMin', m.enduranceMin, REQ.enduranceMin, `endurance ${below(m.enduranceMin, REQ.enduranceMin)} min < ${REQ.enduranceMin} min`);
  if (m.missionOk === false) add('SKY3-002', 'missionOk', false, true, 'transition mission failed or crashed');
  const nFlight = Math.max(m.maxNz ?? -Infinity, m.maxLoadG ?? -Infinity, Number.isFinite(m.minNz) ? -m.minNz : -Infinity);
  if (Number.isFinite(nFlight) && nFlight > REQ.loadFactor) add('SKY3-004', 'maxNz', nFlight, REQ.loadFactor, `flight load ${nFlight.toFixed(2)} g > ${REQ.loadFactor} g`);
  if (Number.isFinite(m.staticMargin) && m.staticMargin <= 0) add('SKY3-007', 'staticMargin', m.staticMargin, 0, `static margin ${(m.staticMargin * 100).toFixed(0)} % MAC ≤ 0 (unstable in fixed-wing flight)`);
  if (m.hoverBalanceOk === false) add('SKY3-007', 'hoverBalanceOk', false, true, 'CG outside the hover thrust polygon (a rotor would need negative thrust)');
  if (Number.isFinite(m.enduranceColdWarmMin) && m.enduranceColdWarmMin < REQ.enduranceMin) add('SKY3-008', 'enduranceColdWarmMin', m.enduranceColdWarmMin, REQ.enduranceMin, `endurance at ${String(REQ.coldC).replace("-", "−")} °C ${below(m.enduranceColdWarmMin, REQ.enduranceMin)} min < ${REQ.enduranceMin} min even with a pre-warmed (+${REQ.prewarmC} °C) pack`);
  if (Number.isFinite(m.twBalancedWorst) && m.twBalancedWorst < REQ.twBalancedMin) add('SKY3-008', 'twBalancedWorst', m.twBalancedWorst, REQ.twBalancedMin, `moment-balanced T/W at the worst temperature corner ${below(m.twBalancedWorst, REQ.twBalancedMin, 2)} < ${REQ.twBalancedMin} (< 30 % control headroom in hover)`);
  if (Number.isFinite(m.tw) && m.tw < REQ.tw) add('SKY3-009', 'tw', m.tw, REQ.tw, `T/W ${below(m.tw, REQ.tw, 2)} < ${REQ.tw}`);
  const gw = gustHoldWorst(m);
  if (m.gustOk === false) add('SKY3-009', 'gustOk', false, true, 'crashed in a hover-gust test');
  else if (Number.isFinite(gw) && gw > REQ.gustHoldFailM) add('SKY3-009', Number.isFinite(m.gustHoldMaxM) && m.gustHoldMaxM >= gw ? 'gustHoldMaxM' : 'gustHoldErrM', gw, REQ.gustHoldFailM, `gust hold ${gw.toFixed(1)} m > ${REQ.gustHoldFailM} m${m.gustSeeds > 1 ? ` (worst of ${m.gustSeeds} turbulence seeds)` : m.gustHoldWorstDirDeg != null ? ` (gust from ${m.gustHoldWorstDirDeg}°)` : ''}`);
  if (m.windOk === false) add('SKY3-009', 'windOk', false, true, `no steady hover trim in ${REQ.windHoverMs} m/s wind in any orientation`);
  if (m.propClearanceOk === false) add('SKY3-012', 'propClearanceOk', false, true, 'propeller clearance to structure or ground ≤ 0');
  if (m.transportOk === false) add('SKY3-014', 'transportOk', false, true, 'does not fit the sedan trunk');
  if (Number.isFinite(m.payloadKg) && m.payloadKg < REQ.payloadKg) add('SKY3-017', 'payloadKg', m.payloadKg, REQ.payloadKg, `payload ${m.payloadKg} kg < ${REQ.payloadKg} kg`);
  if (m.payloadBayOk === false) add('SKY3-019', 'payloadBayOk', false, true, 'payload bay smaller than 300 × 200 mm');
  if (Number.isFinite(m.touchdownVz) && Math.abs(m.touchdownVz) > REQ.touchdownVz) add('SKY3-020', 'touchdownVz', Math.abs(m.touchdownVz), REQ.touchdownVz, `touchdown ${Math.abs(m.touchdownVz).toFixed(2)} m/s > ${REQ.touchdownVz} m/s`);
  return f;
}

/** Normalised score of one raw value for criterion def given the best value in the set (see header). */
export function normaliseCriterion(def, x, best, extra = {}) {
  if (!Number.isFinite(x)) return 0;
  switch (def.norm) {
    case 'threshold': return Math.max(0, Math.min(1, (x - def.threshold) / (def.goal - def.threshold)));
    case 'tolerance': return extra.failed ? 0 : Math.max(0, Math.min(1, (def.limit - x) / (def.limit - def.goal)));
    case 'logTolerance':
      if (extra.failed) return 0;
      if (x <= def.goal) return 1;
      if (x >= def.limit) return 0;
      return Math.log(def.limit / x) / Math.log(def.limit / def.goal);
    case 'passfail': return x >= 0.5 ? 1 : 0;
    default:
      if (!Number.isFinite(best) || best <= 0 || x <= 0) return 0;
      return def.better === 'high' ? Math.min(1, x / best) : Math.min(1, best / x);
  }
}

/**
 * Weight-independent part of the scoring: normalised score of every design on every criterion (`S[d][c]`),
 * per-criterion data availability and best value, hard fails. scoreDesigns and rankRobustness share it.
 */
export function criterionScores(results, criteria = CRITERIA) {
  const valid = (results || []).filter((r) => r && r.metrics && !r.error);
  const info = {};
  for (const c of Object.keys(criteria)) {
    const def = criteria[c];
    const vals = valid.map((r) => r.metrics[def.key]).filter((x) => Number.isFinite(x));
    info[c] = { has: vals.length > 0, best: vals.length ? (def.better === 'high' ? Math.max(...vals) : Math.min(...vals)) : null };
  }
  const S = valid.map((r) => {
    const row = {};
    for (const c of Object.keys(criteria)) row[c] = normaliseCriterion(criteria[c], r.metrics[criteria[c].key], info[c].best, { failed: c === 'gustHold' && r.metrics.gustOk === false });
    return row;
  });
  const hard = valid.map((r) => hardFailures(r.metrics));
  return { valid, info, S, hard };
}

/**
 * Weights actually used for a result set: criteria without data for any design are dropped, unless the
 * criterion has a `proxy` with data, which then receives its weight (see header). Returns
 * { w: { c: weight > 0 }, excluded: [c], substituted: [{ from, to, weight }] }.
 */
export function effectiveWeights(weights, info, criteria = CRITERIA) {
  const w = {}, excluded = [], substituted = [];
  for (const [c, x] of Object.entries(weights || {})) {
    if (!(x > 0) || !criteria[c]) continue;
    if (info[c]?.has) { w[c] = (w[c] || 0) + x; continue; }
    const p = criteria[c].proxy;
    if (p && criteria[p] && info[p]?.has) { w[p] = (w[p] || 0) + x; substituted.push({ from: c, to: p, weight: x }); } else excluded.push(c);
  }
  return { w, excluded, substituted };
}

/**
 * Score designs (see the header for the method).
 * results: [{ id, name, metrics }]; weights: { criterion: w ≥ 0 }; opts: { hardFailMode: 'rank'|'ignore', criteria }
 * Returns [{ id, name, score 0..100, rank, breakdown {c: 0..1}, raw {c: x}, contributions {c: points},
 *            hardFails [], feasible, missing [], excluded [], substituted [] }] sorted by rank.
 */
export function scoreDesigns(results, weights = DEFAULT_WEIGHTS, opts = {}) {
  const criteria = opts.criteria || CRITERIA;
  const cs = criterionScores(results, criteria);
  const { w, excluded, substituted } = effectiveWeights(weights, cs.info, criteria);
  const used = Object.keys(w);
  const wsum = used.reduce((a, c) => a + w[c], 0) || 1;
  const scored = cs.valid.map((r, i) => {
    const m = r.metrics;
    const breakdown = {}, raw = {}, contributions = {}, missing = [];
    let s = 0;
    for (const c of used) {
      const x = m[criteria[c].key];
      raw[c] = Number.isFinite(x) ? x : null;
      if (!Number.isFinite(x)) missing.push(c);
      const n = cs.S[i][c];
      breakdown[c] = n;
      contributions[c] = (100 * w[c] * n) / wsum;
      s += w[c] * n;
    }
    for (const c of [...excluded, ...substituted.map((x) => x.from)]) { breakdown[c] = 0; raw[c] = null; contributions[c] = 0; }
    const hardFails = cs.hard[i];
    return { id: r.id, name: r.name, score: (100 * s) / wsum, breakdown, raw, contributions, hardFails, feasible: hardFails.length === 0, missing, excluded: excluded.slice(), substituted: substituted.map((x) => ({ ...x })) };
  });
  const byRank = opts.hardFailMode === 'ignore' ? (a, b) => b.score - a.score : (a, b) => (b.feasible - a.feasible) || (b.score - a.score);
  scored.sort(byRank);
  scored.forEach((x, i) => (x.rank = i + 1));
  return scored;
}

// ------------------------------------------------------------------------------------- rank robustness

/** Gamma(a, 1) variate (Marsaglia–Tsang 2000; a < 1 via Gamma(a + 1)·U^(1/a)). */
function gammaSample(rng, a) {
  if (a < 1) { const u = Math.max(rng.next(), 1e-300); return gammaSample(rng, a + 1) * Math.pow(u, 1 / a); }
  const d = a - 1 / 3, c = 1 / Math.sqrt(9 * d);
  for (;;) {
    let x, v;
    do { x = rng.normal(); v = 1 + c * x; } while (v <= 0);
    v = v * v * v;
    const u = rng.next();
    if (u < 1 - 0.0331 * x * x * x * x) return d * v;
    if (Math.log(Math.max(u, 1e-300)) < 0.5 * x * x + d * (1 - v + Math.log(v))) return d * v;
  }
}

/** One Dirichlet(α) sample (normalised Gamma variates). alpha: { key: α > 0 } → { key: w }, Σw = 1. */
export function dirichletSample(rng, alpha) {
  const out = {};
  let s = 0;
  for (const [k, a] of Object.entries(alpha)) { const g = gammaSample(rng, a); out[k] = g; s += g; }
  for (const k of Object.keys(out)) out[k] = s > 0 ? out[k] / s : 1 / Object.keys(out).length;
  return out;
}

/**
 * Monte-Carlo rank robustness (see header).
 * opts: { samples = 4000, seed = 12345, concentration κ = 40, profiles = WEIGHT_PROFILES, criteria = CRITERIA,
 *         uniformCriteria (default: every criterion of every profile, after proxy substitution, with data),
 *         hardFailModes = ['rank', 'ignore'] }
 * Returns { ids, names, samples, concentration, seed, uniformCriteria, schemes: [{ id, label, modes: { rank:
 *   { pFirst {id: p}, pTop3 {id: p}, meanRank {id: r} }, ignore: {…} } }] }.
 */
export function rankRobustness(results, opts = {}) {
  const criteria = opts.criteria || CRITERIA;
  const profiles = opts.profiles || WEIGHT_PROFILES;
  const n = opts.samples ?? 4000, kappa = opts.concentration ?? 40;
  const rng = createRng(opts.seed ?? 12345);
  const modes = opts.hardFailModes || ['rank', 'ignore'];
  const cs = criterionScores(results, criteria);
  const nd = cs.valid.length;
  const ids = cs.valid.map((r) => r.id), names = cs.valid.map((r) => r.name);
  const feas = cs.hard.map((h) => h.length === 0);
  let uni = opts.uniformCriteria;
  if (!uni) {
    const all = {};
    for (const p of Object.values(profiles)) for (const [c, w] of Object.entries(p.weights)) if (w > 0) all[c] = 1;
    uni = Object.keys(effectiveWeights(all, cs.info, criteria).w);
  }
  const schemes = [{ id: 'uniform', label: `uniform on the simplex (${uni.length} criteria)`, alpha: Object.fromEntries(uni.map((c) => [c, 1])) }];
  for (const [k, p] of Object.entries(profiles)) {
    const ws = Object.entries(p.weights).filter(([, w]) => w > 0);
    const tot = ws.reduce((a, [, w]) => a + w, 0);
    schemes.push({ id: k, label: `Dirichlet around '${p.label}' (κ = ${kappa})`, alpha: Object.fromEntries(ws.map(([c, w]) => [c, (kappa * w) / tot])) });
  }
  const out = [];
  const score = new Float64Array(nd);
  const order = Array.from({ length: nd }, (_, i) => i);
  for (const sc of schemes) {
    const acc = Object.fromEntries(modes.map((m) => [m, { first: new Float64Array(nd), top3: new Float64Array(nd), rank: new Float64Array(nd) }]));
    for (let k = 0; k < n; k++) {
      const wSample = dirichletSample(rng, sc.alpha);
      const { w } = effectiveWeights(wSample, cs.info, criteria);
      const keys = Object.keys(w);
      const ws = keys.reduce((a, c) => a + w[c], 0) || 1;
      for (let d = 0; d < nd; d++) { let s = 0; for (const c of keys) s += w[c] * cs.S[d][c]; score[d] = s / ws; }
      for (const m of modes) {
        order.sort(m === 'ignore' ? (a, b) => score[b] - score[a] : (a, b) => (feas[b] - feas[a]) || (score[b] - score[a]));
        const A = acc[m];
        order.forEach((d, r) => { if (r === 0) A.first[d]++; if (r < 3) A.top3[d]++; A.rank[d] += r + 1; });
      }
    }
    const res = {};
    for (const m of modes) {
      const A = acc[m];
      res[m] = {
        pFirst: Object.fromEntries(ids.map((id, d) => [id, A.first[d] / n])),
        pTop3: Object.fromEntries(ids.map((id, d) => [id, A.top3[d] / n])),
        meanRank: Object.fromEntries(ids.map((id, d) => [id, A.rank[d] / n])),
      };
    }
    out.push({ id: sc.id, label: sc.label, alpha: sc.alpha, modes: res });
  }
  return { ids, names, feasible: Object.fromEntries(ids.map((id, d) => [id, feas[d]])), samples: n, concentration: kappa, seed: opts.seed ?? 12345, uniformCriteria: uni, schemes: out };
}

// ----------------------------------------------------------------------------------------- sensitivity

/**
 * One-at-a-time sensitivity cases (applied to every design; perturbMetrics implements each kind).
 * kind 'physics' rows perturb an assumption of the model; 'operating' rows change how the aircraft is flown.
 */
export const SENSITIVITY_CASES = Object.freeze([
  { id: 'cd0+15', label: 'C_D0 +15 % (all designs)', type: 'physics', kind: 'cd0', f: 0.15 },
  { id: 'cd0-15', label: 'C_D0 −15 % (all designs)', type: 'physics', kind: 'cd0', f: -0.15 },
  { id: 'batt+10', label: 'Battery specific energy +10 % (same mass)', type: 'physics', kind: 'battery', f: 0.10 },
  { id: 'batt-10', label: 'Battery specific energy −10 % (same mass)', type: 'physics', kind: 'battery', f: -0.10 },
  { id: 'etaCr+05', label: 'Cruise propulsive efficiency +0.05', type: 'physics', kind: 'etaCruise', d: 0.05 },
  { id: 'etaCr-05', label: 'Cruise propulsive efficiency −0.05', type: 'physics', kind: 'etaCruise', d: -0.05 },
  { id: 'fm+05', label: 'Hover figure of merit +0.05', type: 'physics', kind: 'fm', d: 0.05 },
  { id: 'fm-05', label: 'Hover figure of merit −0.05', type: 'physics', kind: 'fm', d: -0.05 },
  { id: 'hotel+15', label: 'Hotel power +15 W (e.g. Jetson "Super" mode)', type: 'physics', kind: 'hotel', dW: 15 },
  { id: 'vbe', label: 'Cruise at V_be,c (≥ 1.25 V_s) instead of the design speed', type: 'operating', kind: 'speed' },
  { id: 'bestConfig', label: 'Cruise in the cheapest trimmed configuration (Osprey: partial conversion; opt-in control.cruiseTiltDeg, off in the presets)', type: 'operating', kind: 'bestConfig' },
]);

/**
 * First-order perturbed metrics of one evaluated design (plain data: metrics + basis; no model needed).
 *   cd0        ΔP_cruise = f·D0·V / η, D0 = ½ρV²S·C_D0 (fitted polar) at the design speed, η = propPower /
 *              (P_cruise − P_avionics) (electrical → thrust power at the cruise point, held constant).
 *   battery    cell capacity × (1 + f) at the same mass: endurance and available energy re-computed
 *              (enduranceBudget); mission energy unchanged (same MTOW).
 *   etaCruise  P_cruise' = P_av + propPower / (η + d).
 *   fm         P_hover' = P_av + P_ideal / (FM_el + d); every VTOL segment of the reference mission and the
 *              transition energy scale by P_hover'/P_hover (they are rotor-borne to first order).
 *   hotel      +dW on hover and cruise power and on every mission segment (dW × its duration).
 *   speed      cruise at V_be,c with its trimmed power (endurance and mission cruise at that speed).
 *   bestConfig cruise at the cheapest trimmed configuration's power at the design speed (pc.cruiseBest).
 *   cruiseSaving  P_cruise − dW (pc.dW: the trimmed saving of an alternative cruise configuration at the design
 *              speed, conversionCruiseVariant); the cold cruise shaft power is scaled by the same ratio
 *              (P − P_av)·(P_cruise − dW − P_av)/(P_cruise − P_av).
 * Endurance is always re-computed with enduranceBudget on the same battery model as the baseline, so the
 * baseline itself is reproduced exactly with an empty perturbation.
 * Cold corner (basis.cold, from the evaluated cold study: −10 °C hover / cruise power and transition energy at the
 * cold air density): the same perturbation is applied to the cold operating point — cd0: ΔP × ρ_cold/ρ (parasite
 * drag ∝ ρ at the same true airspeed); etaCruise / fm: P_shaft × η/(η + d) resp. FM/(FM + d) (the same relations
 * as above, written on the shaft power); hotel: +dW; speed / bestConfig: the cold trims at V_be,c and of the
 * cheapest configuration stored in the basis — and enduranceColdMin / enduranceColdWarmMin are re-run with
 * enduranceThermal (cold-soaked / pre-warmed pack, self-heating) exactly as coldEnduranceStudy does.
 * Returns a new metrics object.
 */
export function perturbMetrics(metrics, basis, pc = {}) {
  const m = { ...metrics };
  const b = basis;
  if (!b || !Number.isFinite(b.cruise?.Pbus) || !Number.isFinite(b.hover?.Pbus)) return m;
  const av = b.avionicsW || 0;
  let Pc = b.cruise.Pbus, Ph = b.hover.Pbus, V = b.cruise.V;
  let segs = (b.missionSegments || []).map((s) => ({ ...s }));
  let eTr = b.transitionWh ?? 0;
  let spec = b.batterySpec;
  const cb = b.cold && Number.isFinite(b.cold.pHover) && Number.isFinite(b.cold.pCruise) ? b.cold : null;
  let PcC = cb?.pCruise, PhC = cb?.pHover, eTrC = cb?.transitionWh ?? 0;
  const eta = Number.isFinite(b.cruise.propPowerW) && Pc - av > 0 ? b.cruise.propPowerW / (Pc - av) : null;
  const vtolScale = (k) => { segs = segs.map((s) => (s.id === 'cruise' ? s : { ...s, wh: s.wh * k })); eTr *= k; };
  const setCruise = (P) => { segs = segs.map((s) => (s.id === 'cruise' && Number.isFinite(s.wh) ? { ...s, wh: s.wh + ((P - Pc) * s.s) / 3600 } : s)); Pc = P; };
  switch (pc.kind) {
    case 'cd0': if (Number.isFinite(b.cruise.D0N) && eta > 0) { const dP = (pc.f * b.cruise.D0N * V) / eta; setCruise(Pc + dP); if (cb) PcC += dP * (cb.rhoRatio ?? 1); } break;
    case 'battery': if (spec) spec = { ...spec, cellAh: (spec.cellAh ?? CHEMISTRY[spec.chemistry]?.cellAh ?? CHEMISTRY.liion.cellAh) * (1 + pc.f) }; break;   // spec without cellAh: chemistry default (battery.js)
    case 'etaCruise': if (eta > 0) { setCruise(av + b.cruise.propPowerW / (eta + pc.d)); if (cb) PcC = av + ((PcC - av) * eta) / (eta + pc.d); } break;
    case 'fm': if (b.hover.FM > 0 && Number.isFinite(b.hover.idealW)) {
      const Ph2 = av + b.hover.idealW / (b.hover.FM + pc.d); vtolScale(Ph2 / Ph); Ph = Ph2;
      if (cb) { const PhC2 = av + ((PhC - av) * b.hover.FM) / (b.hover.FM + pc.d); eTrC *= PhC2 / PhC; PhC = PhC2; }
    } break;
    case 'hotel': {
      const tTr = segs.filter((s) => s.id === 'front' || s.id === 'back').reduce((a, s) => a + (s.s || 0), 0);
      segs = segs.map((s) => (s.id === 'cruise' ? s : { ...s, wh: s.wh + (pc.dW * (s.s || 0)) / 3600 }));
      setCruise(Pc + pc.dW);
      Ph += pc.dW;
      eTr += (pc.dW * tTr) / 3600;
      if (cb) { PcC += pc.dW; PhC += pc.dW; eTrC += (pc.dW * tTr) / 3600; }
      break;
    }
    case 'speed': if (Number.isFinite(b.vbe?.Pbus) && b.vbe.V > 0) { setCruise(b.vbe.Pbus); V = b.vbe.V; if (cb) PcC = Number.isFinite(cb.vbePbus) ? cb.vbePbus : NaN; } break;
    case 'bestConfig': if (Number.isFinite(b.cruiseBest?.Pbus)) { setCruise(b.cruiseBest.Pbus); if (cb && b.cruiseBest.mode !== 'fw' && b.cruiseBest.savingW > 0.5) PcC = Number.isFinite(cb.bestPbus) ? cb.bestPbus : NaN; } break;
    case 'cruiseSaving': if (Number.isFinite(pc.dW) && Pc - av > 0) { const k = (Pc - pc.dW - av) / (Pc - av); setCruise(Pc - pc.dW); if (cb) PcC = av + (PcC - av) * k; } break;
    default: break;
  }
  if (cb && spec) {
    const o = { cruiseV: V, pHover: PhC, pCruise: PcC, transitionEnergyWh: eTrC };
    const pm = { battery: spec };   // enduranceThermal needs only the pack spec when the powers are given
    const v = (e) => (e && e.feasible ? e.cruiseMinutes : 0);
    if (Number.isFinite(PcC) && Number.isFinite(PhC)) {
      m.enduranceColdMin = v(enduranceThermal(pm, { tempC: cb.tempC }, { ...o, packTempC0: cb.tempC }));
      m.enduranceColdWarmMin = v(enduranceThermal(pm, { tempC: cb.tempC }, { ...o, packTempC0: cb.prewarmC }));
    } else { m.enduranceColdMin = null; m.enduranceColdWarmMin = null; }
  }
  m.cruisePowerW = Pc; m.hoverPowerW = Ph; m.cruiseV = V;
  m.transitionEnergyWh = eTr;
  const tot = segs.length && segs.every((s) => Number.isFinite(s.wh)) ? segs.reduce((a, s) => a + s.wh, 0) : null;
  m.missionEnergyWh = tot;
  if (spec) {
    const e = enduranceBudget(createBattery(spec, b.tempC), { cruiseV: V, pHover: Ph, pCruise: Pc, transitionEnergyWh: eTr, hoverTimeS: b.hoverTimeS, reserveFrac: b.reserveFrac });
    m.enduranceMin = e.feasible ? e.cruiseMinutes : 0;
    m.availableWh = e.availableWh;
    m.batteryMarginPct = tot > 0 ? 100 * (e.availableWh / tot - 1) : null;
  }
  m.cruiseWhPerKm = Pc / (3.6 * V);
  return m;
}

/** Kendall rank correlation of two orderings of the same ids (1 = identical, −1 = reversed). */
export function kendallTau(a, b) {
  const pos = new Map(b.map((id, i) => [id, i]));
  let c = 0, d = 0;
  for (let i = 0; i < a.length; i++) for (let j = i + 1; j < a.length; j++) { const s = pos.get(a[i]) - pos.get(a[j]); if (s < 0) c++; else if (s > 0) d++; }
  const n = c + d;
  return n ? (c - d) / n : 1;
}

/**
 * One-at-a-time sensitivity of a ranking (default: the efficiency profile, ranked on score alone so that the
 * effect of each assumption on the efficiency ORDER is isolated; each row also names the best FEASIBLE design).
 * opts: { weights = WEIGHT_PROFILES.efficiency.weights, cases = SENSITIVITY_CASES, hardFailMode = 'ignore' }
 * Returns { weights, baseline: { order, scores, metrics }, cases: [{ id, label, type, order, ranks {id: r},
 *   scores {id}, missionEnergyWh {id}, enduranceMin {id}, best, bestFeasible, changed, tau }] }.
 */
export function sensitivityStudy(results, opts = {}) {
  const weights = opts.weights || WEIGHT_PROFILES.efficiency.weights;
  const cases = opts.cases || SENSITIVITY_CASES;
  const mode = opts.hardFailMode || 'ignore';
  const valid = (results || []).filter((r) => r && r.metrics && !r.error);
  const run = (pc) => {
    const rs = valid.map((r) => ({ id: r.id, name: r.name, metrics: pc ? perturbMetrics(r.metrics, r.basis, pc) : perturbMetrics(r.metrics, r.basis, {}) }));
    const s = scoreDesigns(rs, weights, { hardFailMode: mode });
    const feasibleBest = s.filter((x) => x.feasible).sort((a, b) => b.score - a.score)[0];
    return {
      order: s.map((x) => x.id), ranks: Object.fromEntries(s.map((x) => [x.id, x.rank])), scores: Object.fromEntries(s.map((x) => [x.id, x.score])),
      feasible: Object.fromEntries(s.map((x) => [x.id, x.feasible])),
      missionEnergyWh: Object.fromEntries(rs.map((r) => [r.id, r.metrics.missionEnergyWh])), enduranceMin: Object.fromEntries(rs.map((r) => [r.id, r.metrics.enduranceMin])),
      batteryMarginPct: Object.fromEntries(rs.map((r) => [r.id, r.metrics.batteryMarginPct])),
      best: s[0]?.id ?? null, bestFeasible: feasibleBest?.id ?? null,
    };
  };
  const baseline = run(null);
  return {
    weights: { ...weights }, hardFailMode: mode, baseline,
    cases: cases.map((pc) => { const r = run(pc); return { id: pc.id, label: pc.label, type: pc.type, ...r, changed: r.order.join() !== baseline.order.join(), tau: kendallTau(baseline.order, r.order) }; }),
  };
}

/** Extra hover minutes and extra transition pairs per mission tabulated by efficiencyExposure. */
export const EXPOSURE_HOVER_MIN = Object.freeze([0, 1, 2, 4, 6]);
export const EXPOSURE_TRANSITION_PAIRS = Object.freeze([0, 1, 2, 4]);

/**
 * Hover / transition exposure of the reference-mission energy — an UNSCORED sensitivity (see header): hover power
 * and transition energy are already inside missionEnergy, the question here is how the energy ORDER changes when
 * operations add hover time (wind holds, aborted landings) or transitions (go-arounds) beyond the reference
 * mission's ≈ 1 min of hover and one transition pair.
 *   E(h) = E_mission + P_hover · h            (h extra minutes of hover; P_hover = trimmed hover power, field temp.)
 *   E(n) = E_mission + n · E_transition       (n extra front + back transition pairs; E_transition = transitionEnergyWh:
 *                                               flown when available, booked to steady cruise speed)
 * Break-even between two of the `top` designs L (lower mission energy) and H: the extra hover time / number of
 * extra transition pairs at which they need the same energy, ΔE / (P_hover,L − P_hover,H) resp.
 * ΔE / (E_tr,L − E_tr,H); null ('never') when H hovers / transitions at no lower cost than L.
 * top = the opts.top (default 3) lowest-mission-energy designs among those without a hard failure (all designs if
 * fewer than two are feasible). opts: { hoverMin, transitionPairs, top, feasible: Set of ids (default: no hard
 * failure by hardFailures) }.
 * Returns { hoverMin, transitionPairs, designs: [{ id, name, feasible, missionEnergyWh, hoverPowerW,
 *   transitionEnergyWh, vsHoverWh[], vsTransitionsWh[] }] sorted by mission energy, top: [id], pairs: [{ low, high,
 *   energyGapWh, breakEvenHoverMin, breakEvenTransitionPairs }] }, or null with fewer than two usable designs.
 */
export function efficiencyExposure(results, opts = {}) {
  const hoverMin = opts.hoverMin || EXPOSURE_HOVER_MIN, pairsN = opts.transitionPairs || EXPOSURE_TRANSITION_PAIRS;
  const ok = (results || []).filter((r) => r && r.metrics && !r.error && Number.isFinite(r.metrics.missionEnergyWh) && Number.isFinite(r.metrics.hoverPowerW) && Number.isFinite(r.metrics.transitionEnergyWh));
  if (ok.length < 2) return null;
  const feas = opts.feasible || new Set(ok.filter((r) => hardFailures(r.metrics).length === 0).map((r) => r.id));
  const designs = ok.map((r) => {
    const m = r.metrics;
    return {
      id: r.id, name: r.name, feasible: feas.has(r.id), missionEnergyWh: m.missionEnergyWh, hoverPowerW: m.hoverPowerW, transitionEnergyWh: m.transitionEnergyWh,
      vsHoverWh: hoverMin.map((h) => m.missionEnergyWh + (m.hoverPowerW * h) / 60),
      vsTransitionsWh: pairsN.map((n) => m.missionEnergyWh + n * m.transitionEnergyWh),
    };
  }).sort((a, b) => a.missionEnergyWh - b.missionEnergyWh);
  const pool = designs.filter((d) => d.feasible).length >= 2 ? designs.filter((d) => d.feasible) : designs;
  const top = pool.slice(0, Math.max(2, opts.top ?? 3));
  const pairs = [];
  for (let i = 0; i < top.length; i++) {
    for (let j = i + 1; j < top.length; j++) {
      const L = top[i], H = top[j], dE = H.missionEnergyWh - L.missionEnergyWh;
      const dPh = L.hoverPowerW - H.hoverPowerW, dTr = L.transitionEnergyWh - H.transitionEnergyWh;
      pairs.push({
        low: L.id, high: H.id, energyGapWh: dE,
        breakEvenHoverMin: dE >= 0 && dPh > 0 ? (60 * dE) / dPh : null,
        breakEvenTransitionPairs: dE >= 0 && dTr > 0 ? dE / dTr : null,
      });
    }
  }
  return { hoverMin: [...hoverMin], transitionPairs: [...pairsN], designs, top: top.map((d) => d.id), pairs };
}

/**
 * Why a profile's rank 1 (default: the efficiency profile, hard fails ranked last) differs from the design with the
 * lowest reference-mission energy among the feasible designs, in physical terms (with the efficiency profile of
 * missionEnergy + enduranceCold this happens only when the cold-corner endurance outweighs the energy difference):
 *   contributionDiff[c]  score points of criterion c, rank 1 minus lowest-energy design (scoreDesigns contributions)
 *   breakEvenHoverS      extra hover time per mission at which the two need the same energy:
 *                        ΔE_mission / (P_hover,low − P_hover,top)  (null unless rank 1 hovers cheaper)
 *   breakEvenTransitionPairs  extra front + back transition pairs per mission for the same:
 *                        ΔE_mission / (E_trans,low − E_trans,top)  (null unless rank 1 transitions cheaper)
 * Returns null when fewer than two designs have a mission energy; same = true when rank 1 IS the lowest-energy design.
 * scored: scoreDesigns(results, weights) output; results: the evaluated designs (metrics).
 */
export function efficiencyAttribution(results, scored) {
  const valid = (results || []).filter((r) => r && r.metrics && !r.error && Number.isFinite(r.metrics.missionEnergyWh));
  if (valid.length < 2 || !scored?.length) return null;
  const top = scored[0];
  const feas = new Set(scored.filter((s) => s.feasible).map((s) => s.id));
  const pool = valid.filter((r) => feas.has(r.id));
  const low = (pool.length ? pool : valid).reduce((a, r) => (r.metrics.missionEnergyWh < a.metrics.missionEnergyWh ? r : a));
  const mt = valid.find((r) => r.id === top.id)?.metrics, ml = low.metrics;
  if (!mt) return null;
  const sl = scored.find((s) => s.id === low.id);
  const dE = mt.missionEnergyWh - ml.missionEnergyWh;
  const dPh = ml.hoverPowerW - mt.hoverPowerW, dTr = ml.transitionEnergyWh - mt.transitionEnergyWh;
  const contributionDiff = {};
  for (const c of Object.keys(top.contributions || {})) contributionDiff[c] = (top.contributions[c] ?? 0) - (sl?.contributions?.[c] ?? 0);
  return {
    top: top.id, topScore: top.score, lowestEnergy: low.id, lowestEnergyScore: sl?.score ?? null, same: top.id === low.id,
    missionEnergyTopWh: mt.missionEnergyWh, missionEnergyLowWh: ml.missionEnergyWh, energyGapWh: dE, energyGapPct: 100 * (dE / ml.missionEnergyWh),
    hoverPowerTopW: mt.hoverPowerW, hoverPowerLowW: ml.hoverPowerW, transitionTopWh: mt.transitionEnergyWh, transitionLowWh: ml.transitionEnergyWh,
    contributionDiff,
    breakEvenHoverS: dE > 0 && dPh > 0 ? (dE * 3600) / dPh : null,
    breakEvenTransitionPairs: dE > 0 && dTr > 0 ? dE / dTr : null,
  };
}

/** Below this power difference (W) the cheapest trimmed configuration counts as "no change" (trim tolerance). */
export const CONVERSION_SAVING_MIN_W = 0.5;

/**
 * Cruise duration (s) of the flown conversion-cruise check: the reference mission's full cruise, so that the flown
 * mission energy needs no extrapolation (a short cruise measures the power at the start-of-mission state of charge:
 * Osprey airplane mode 288.5 W in a 90 s cruise vs 292.0 W averaged over 45 min, trim 291.8 W). scripts/trade-study.js
 * --conversion-cruise-s shortens it for quick iterations (≥ 60 s: tilt slew + steady-power window).
 */
export const CONVERSION_FLOWN_CRUISE_S = REFERENCE_MISSION.cruiseMin * 60;

/**
 * Should the conversion-cruise variant of a design be flown (flyConversionCruise)? Rule fixed before any flown result:
 * its conversionCruiseStudy design-speed optimum is a genuine partial conversion (kind 'conversion': transition tilt ≥
 * CONVERSION_MIN_TILT_DEG away from airplane mode) that saves more than CONVERSION_SAVING_MIN_W, and the controller's
 * cruiseTiltDeg option applies to the design (tilt-rotor / tilt-wing).
 */
export function conversionFlightApplies(cc, vtolType) {
  const d = cc?.applicable ? cc.design : null;
  return !!(d && d.kind === 'conversion' && d.savingW > CONVERSION_SAVING_MIN_W && Number.isFinite(d.shortOfCruiseDeg) && (vtolType === 'tiltrotor' || vtolType === 'tiltwing'));
}

/**
 * Flown check of the conversion-cruise variant (UNSCORED; header): the transition-test mission (take-off, hover,
 * front transition, cruise, back transition, hover, landing) flown twice with the same seed and MISSION_SENSORS and a
 * cruise of opts.cruiseTime (default CONVERSION_FLOWN_CRUISE_S = the reference mission's 45 min) at the design speed —
 * airplane mode (the preset) and the controller's opt-in partial-conversion cruise, control.cruiseTiltDeg = opts.tiltDeg
 * (degrees of transition tilt back from airplane mode; the script passes the trimmed optimum's shortOfCruiseDeg). Per
 * run: ok (finished, no crash, both transitions, no abort event); cruise energy and its mean power over all cruise
 * phases (incl. the acceleration after the hand-over and the tilt slew); the steady cruise power of the second half of
 * the main cruise phase (Simulator steady-power metric) with the mean flown tilt-servo angle and airspeed over that
 * window; flown front / back transition energy; and the reference-mission energy of the run (performance.missionEnergy
 * flown segments: take-off, holds at their flown mean power × the reference hold time, transitions, landing; cruise =
 * the flown cruise energy, a cruise shorter / longer than the reference cruise extended / trimmed at the flown steady
 * power). opts: { tiltDeg, cruiseV, cruiseTime, pHover, hoverEff, maxTime = cruiseTime + 400 }.
 * Returns { tiltDeg, cruiseV, cruiseTimeS, fw: run, conv: run, savingW (mean cruise power fw − conv), savingPct,
 *   missionSavingWh } — ≈ 2 × 8 s for a 90 s cruise, ≈ 2 × 3 min for the 45 min default.
 */
export function flyConversionCruise(params, env = {}, opts = {}) {
  const V = opts.cruiseV ?? params?.control?.cruiseSpeed ?? 17;
  const ct = opts.cruiseTime ?? CONVERSION_FLOWN_CRUISE_S;
  const tReq = REFERENCE_MISSION.cruiseMin * 60;
  const fly = (tiltDeg) => {
    const p = structuredClone(params);
    p.control = { ...(p.control || {}) };
    if (tiltDeg != null) p.control.cruiseTiltDeg = tiltDeg; else delete p.control.cruiseTiltDeg;
    const model = buildVehicle(p);
    const { summary: s, log } = runMission(model, { env, missionType: 'transition-test', sensors: { ...MISSION_SENSORS }, missionOpts: { cruiseSpeed: V, cruiseTime: ct }, maxTime: opts.maxTime ?? ct + 400 });
    const aborts = (s.events || []).filter((e) => /abort/.test(e.type)).map((e) => `${e.type}${e.reason ? `(${e.reason})` : ''}`);
    const ok = !!(s.finished && !s.crashed && s.front && s.back && !aborts.length);
    const crs = (s.phases || []).filter((x) => x.name === 'cruise');
    const cr = crs.length ? crs.reduce((a, x) => (x.duration > a.duration ? x : a)) : null;
    const win = cr ? log.filter((f) => f.t >= cr.t0 + cr.duration / 2 && f.t <= cr.t1) : [];
    const mean = (fn) => (win.length ? win.reduce((a, f) => a + fn(f), 0) / win.length : null);
    const crWh = crs.reduce((a, x) => a + x.energyWh, 0), crS = crs.reduce((a, x) => a + x.duration, 0);
    const pc = s.cruiseSteadyPowerW;
    let missionWh = null, source = null;
    if (ok && Number.isFinite(pc) && crS > 0) {
      const me = missionEnergy(model, { pHover: opts.pHover, pCruise: pc, cruiseV: V, hoverEff: opts.hoverEff ?? null, flown: s });
      // cruise = flown cruise energy, extended (or trimmed) to the reference cruise time at the flown steady power
      const cruiseWh = crWh + (pc * (tReq - crS)) / 3600;
      const other = me.segments.filter((x) => x.id !== 'cruise');
      if (other.every((x) => Number.isFinite(x.wh))) { missionWh = other.reduce((a, x) => a + x.wh, 0) + cruiseWh; source = me.source; }
    }
    return {
      tiltDeg: tiltDeg ?? 0, ok, finished: !!s.finished, crashed: !!s.crashed, aborts,
      cruiseWh: fin(crWh), cruiseS: fin(crS), cruiseMeanPowerW: crS > 0 ? fin((crWh * 3600) / crS) : null,
      cruiseSteadyPowerW: fin(pc), cruiseSteadyPowerRawW: fin(s.cruiseSteadyPowerRawW),
      tiltServoDeg: fin(mean((f) => (f.tiltDeg && f.tiltDeg.length ? f.tiltDeg[0] : NaN))), airspeed: fin(mean((f) => f.airspeed)),
      frontWh: fin(s.front?.energyWh), backWh: fin(s.back?.energyWh),
      missionWh: fin(missionWh), missionSource: source,
    };
  };
  const fw = fly(null), conv = fly(opts.tiltDeg);
  const dP = Number.isFinite(fw.cruiseMeanPowerW) && Number.isFinite(conv.cruiseMeanPowerW) ? fw.cruiseMeanPowerW - conv.cruiseMeanPowerW : null;
  return {
    tiltDeg: opts.tiltDeg, cruiseV: V, cruiseTimeS: ct, fw, conv,
    savingW: fin(dP), savingPct: Number.isFinite(dP) && fw.cruiseMeanPowerW > 0 ? (100 * dP) / fw.cruiseMeanPowerW : null,
    missionSavingWh: Number.isFinite(fw.missionWh) && Number.isFinite(conv.missionWh) ? fw.missionWh - conv.missionWh : null,
  };
}

/**
 * UNSCORED conversion-cruise variant of the reference-mission energy (see header). For each design with a
 * conversionCruise study (performance.conversionCruiseStudy, attached by the trade-study script):
 *   ΔP      = P_airplane − P_cheapest at the design cruise speed (design row of the study; 0 if ≤ CONVERSION_SAVING_MIN_W
 *             or the study is not applicable — tailsitter / lift+cruise designs)
 *   variant = perturbMetrics(metrics, basis, { kind: 'cruiseSaving', dW: ΔP }): the cruise segment of the reference
 *             mission at the cheaper power (E_var = E_mission − ΔP·cruiseMin/60; the front transition stays booked to
 *             airplane mode, which slightly overstates E_var for a converted cruise), field endurance and battery
 *             margin, and the −10 °C cold-soaked / pre-warmed endurance with the cold cruise shaft power scaled by the
 *             same ratio — then hardFailures() of those metrics (cruise power decides SKY3-001 and the SKY3-008 cold
 *             endurance verdict, so a design's hard-fail status can change in the variant)
 *   nacelle = the same with the saving re-trimmed with the nacelle drag rotated with the tilt (savingNacelleW; the
 *             physics keeps the cruise-orientation nacelle CdA)
 *   flown   = (designs with d.conversionFlown, flyConversionCruise) the flown check: mean flown cruise power of
 *             airplane mode and of the partial conversion vs their trims, flown saving, the reference-mission energy of
 *             both flown runs, and variantFlown = the variant with the FLOWN saving (perturbMetrics 'cruiseSaving',
 *             hard fails re-evaluated as above)
 * Orders by mission energy: of the designs without a hard failure in the baseline / in the variant / in the nacelle-
 * corrected variant / in the variant with the flown saving where flown (feasible = no hard failure; baseline hard
 * fails from d.hardFails, else hardFailures(metrics)).
 * Returns { rows: [{ id, name, feasible, applicable, reason, kind, flownByController, cruiseV, tiltDeg,
 *   shortOfCruiseDeg, rotorLiftShare, fwW, bestW, savingW, savingPct, savingNacelleW, savingNacellePct, missionWh,
 *   cruiseMin, variantWh, variantNacelleWh, variant: { feasible, hardFails[id], enduranceMin, enduranceColdMin,
 *   enduranceColdWarmMin, batteryMarginPct }, variantNacelle: {…}, flown: null | { tiltDeg, ok, cruiseTimeS, fwTrimW,
 *   convTrimW, fwFlownW / convFlownW (mean flown cruise power), fwSteadyW, convSteadyW, savingW, savingPct, fwMissionWh,
 *   convMissionWh, missionSavingWh, tiltServoDeg, airspeed,
 *   aborts, variantFlownWh, variantFlown: {…} }, speeds: [{ V, kind, savingW, savingPct, savingNacellePct }] }],
 *   baselineOrder, variantOrder, variantNacelleOrder, variantFlownOrder, changed, changedNacelle, changedFlown } or
 *   null when no design has a study.
 */
export function conversionCruiseVariant(designs) {
  const ok = (designs || []).filter((d) => d && !d.error && d.metrics);
  if (!ok.some((d) => d.conversionCruise)) return null;
  const rows = ok.map((d) => {
    const cc = d.conversionCruise, m = d.metrics;
    const hf0 = d.hardFails ?? hardFailures(m);
    const dr = cc?.applicable ? cc.design : null;
    const cruiseMin = d.missionEnergy?.cruiseMin ?? REFERENCE_MISSION.cruiseMin;
    const sv = (x) => (Number.isFinite(x) && x > CONVERSION_SAVING_MIN_W ? x : 0);
    const dP = sv(dr?.savingW);
    const dPn = Number.isFinite(dr?.savingNacelleW) ? sv(dr.savingNacelleW) : dP;
    const vary = (dW) => {
      const pm = dW > 0 && d.basis ? perturbMetrics(m, d.basis, { kind: 'cruiseSaving', dW }) : m;
      const hf = dW > 0 && d.basis ? hardFailures(pm) : hf0;
      return {
        missionWh: Number.isFinite(pm.missionEnergyWh) ? pm.missionEnergyWh : null, feasible: hf.length === 0, hardFails: hf.map((h) => h.id),
        enduranceMin: pm.enduranceMin ?? null, enduranceColdMin: pm.enduranceColdMin ?? null, enduranceColdWarmMin: pm.enduranceColdWarmMin ?? null,
        batteryMarginPct: pm.batteryMarginPct ?? null,
      };
    };
    const v = vary(dP), vn = vary(dPn);
    const fl = d.conversionFlown;
    let flown = null;
    if (fl && fl.fw && fl.conv) {
      const ok = !!(fl.fw.ok && fl.conv.ok);
      const dF = ok && Number.isFinite(fl.savingW) ? fl.savingW : null;
      const vf = Number.isFinite(dF) ? vary(Math.max(0, dF)) : null;
      flown = {
        tiltDeg: fl.tiltDeg ?? null, ok, fwTrimW: dr?.fwW ?? null, convTrimW: dr?.convW ?? null,
        cruiseTimeS: fl.cruiseTimeS ?? null, fwFlownW: fl.fw.cruiseMeanPowerW ?? null, convFlownW: fl.conv.cruiseMeanPowerW ?? null,
        fwSteadyW: fl.fw.cruiseSteadyPowerW ?? null, convSteadyW: fl.conv.cruiseSteadyPowerW ?? null, savingW: dF, savingPct: ok ? fl.savingPct ?? null : null,
        fwMissionWh: fl.fw.missionWh ?? null, convMissionWh: fl.conv.missionWh ?? null, missionSavingWh: ok ? fl.missionSavingWh ?? null : null,
        tiltServoDeg: fl.conv.tiltServoDeg ?? null, airspeed: fl.conv.airspeed ?? null, aborts: [...(fl.fw.aborts || []), ...(fl.conv.aborts || [])],
        variantFlownWh: vf ? vf.missionWh : null, variantFlown: vf,
      };
    }
    return {
      id: d.id, name: d.name, feasible: hf0.length === 0, applicable: !!cc?.applicable, reason: cc?.reason ?? (cc ? null : 'no study'), kind: dr?.kind ?? null,
      flownByController: !!cc?.flownByController, cruiseV: cc?.cruiseV ?? m.cruiseV ?? null,
      tiltDeg: dr?.tiltDeg ?? null, shortOfCruiseDeg: dr?.shortOfCruiseDeg ?? null, rotorLiftShare: dr?.rotorLiftShare ?? null,
      fwW: dr?.fwW ?? null, bestW: dr ? (dP > 0 ? dr.convW : dr.fwW) : null,
      savingW: dP, savingPct: dr?.fwW > 0 ? (100 * dP) / dr.fwW : 0,
      savingNacelleW: dPn, savingNacellePct: dr?.fwNacelleW > 0 ? (100 * dPn) / dr.fwNacelleW : dr?.fwW > 0 ? (100 * dPn) / dr.fwW : 0,
      missionWh: Number.isFinite(m.missionEnergyWh) ? m.missionEnergyWh : null, cruiseMin,
      variantWh: v.missionWh, variantNacelleWh: vn.missionWh, variant: v, variantNacelle: vn, flown,
      speeds: (cc?.rows || []).map((r) => ({ V: r.V, kind: r.kind ?? null, savingW: r.savingW ?? null, savingPct: r.savingPct ?? null, savingNacellePct: r.savingNacellePct ?? null })),
    };
  });
  const order = (val, feas) => rows.filter((r) => feas(r) && Number.isFinite(val(r))).sort((a, b) => val(a) - val(b)).map((r) => r.id);
  const baselineOrder = order((r) => r.missionWh, (r) => r.feasible);
  const variantOrder = order((r) => r.variantWh, (r) => r.variant.feasible);
  const variantNacelleOrder = order((r) => r.variantNacelleWh, (r) => r.variantNacelle.feasible);
  // flown saving where the variant was flown (and flown cleanly), the trim variant elsewhere
  const fv = (r) => (r.flown?.variantFlown ? r.flown.variantFlown : r.variant);
  const variantFlownOrder = rows.some((r) => r.flown) ? order((r) => fv(r).missionWh, (r) => fv(r).feasible) : null;
  const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);
  return {
    rows, baselineOrder, variantOrder, variantNacelleOrder, variantFlownOrder,
    changed: !same(baselineOrder, variantOrder), changedNacelle: !same(baselineOrder, variantNacelleOrder), changedFlown: variantFlownOrder ? !same(baselineOrder, variantFlownOrder) : false,
  };
}

/** Pitch factors of propMatchingCheck (×1 = the preset; for a 12-in pitch: 12, 14, 16, 18 in). */
export const PROP_PITCH_FACTORS = Object.freeze([1, 7 / 6, 4 / 3, 3 / 2]);
/** conversionCruiseVariant rows with a partial-conversion saving of at least this (% of airplane mode) get a propMatchingCheck. */
export const PROP_MATCH_MIN_SAVING_PCT = 5;

/**
 * Prop-matching check behind a partial-conversion saving (UNSCORED; audit of the conversion-cruise variant): is the
 * airplane-mode penalty a property of the configuration or of the fixed prop pitch? The same design is rebuilt with
 * the pitch of its airplane-mode thrust props (rotor groups with fwMode 'thrust') × each factor — nothing else
 * changes (diameter, motor, mass) — and re-trimmed: hover power (trimHover), airplane-mode power at the design speed
 * (fwTrim), the cheapest trimmed configuration at that speed (bestTrimAt allVtol: airplane mode or partial conversion)
 * and the static T/W at the field temperature (SKY3-009 ≥ REQ.tw: more pitch at the same motor costs static thrust).
 * missionWhEst scales the reference-mission segments of the preset (opts.missionSegments, basis.missionSegments):
 * cruise by the airplane-mode power ratio, every other segment by the hover power ratio (first order; the ×1 row
 * reproduces the preset's mission energy). Returns { groups: [{ id, prop, pitchIn }], cruiseV, rows: [{ factor,
 * pitchIn, hoverW, cruiseW, cheapestW, cheapestMode, tw, twOk, missionWhEst }] } or null when the design has no
 * airplane-mode thrust props. opts: { factors = PROP_PITCH_FACTORS, cruiseV, missionSegments }. Cost ≈ 0.3 s per factor.
 */
export function propMatchingCheck(params, env = {}, opts = {}) {
  const groups = Object.entries(params?.rotors || {}).filter(([, g]) => g && g.fwMode === 'thrust' && g.prop && g.prop.pitch > 0).map(([id]) => id);
  if (!groups.length) return null;
  const V = opts.cruiseV ?? params.control?.cruiseSpeed ?? 17;
  const segs = opts.missionSegments || null;
  const rows = [];
  for (const k of opts.factors || PROP_PITCH_FACTORS) {
    const p = structuredClone(params);
    for (const id of groups) p.rotors[id].prop.pitch *= k;
    const m = buildVehicle(p);
    const ctx = makeTrimContext(m, env);
    const h = trimHover(ctx), fw = fwTrim(ctx, V), b = bestTrimAt(ctx, V, { allVtol: true });
    const tw = staticThrustToWeight(m, env, { ctx });
    rows.push({
      factor: k, pitchIn: p.rotors[groups[0]].prop.pitch / 0.0254, hoverW: fin(h?.feasible ? h.Pbus : null), cruiseW: fin(fw?.feasible ? fw.Pbus : null),
      cheapestW: fin(b.best?.Pbus), cheapestMode: b.best?.modeLabel ?? null, tw: fin(tw.tw), twOk: Number.isFinite(tw.tw) ? tw.tw >= REQ.tw : null, missionWhEst: null,
    });
  }
  const r0 = rows.find((r) => r.factor === 1);
  if (segs && r0 && r0.hoverW > 0 && r0.cruiseW > 0 && segs.every((s) => Number.isFinite(s.wh))) {
    for (const r of rows) {
      if (!(r.hoverW > 0 && r.cruiseW > 0)) continue;
      r.missionWhEst = segs.reduce((a, s) => a + s.wh * (s.id === 'cruise' ? r.cruiseW / r0.cruiseW : r.hoverW / r0.hoverW), 0);
    }
  }
  return { groups: groups.map((id) => ({ id, prop: params.rotors[id].prop.name ?? null, pitchIn: params.rotors[id].prop.pitch / 0.0254 })), cruiseV: V, rows };
}

export { G0, REFERENCE_MISSION };
