# Tailsitter controller-sensitivity probe — RE-RUN ON THE AUDITED PHYSICS (NOT SCORED)

> **Status: current** (probe-2, flown 2026-12-24 on the campaign-3 code; not scored). Summarised in [DESIGN_COMPARISON_UPDATED_PHYSICS.md §3.15](../DESIGN_COMPARISON_UPDATED_PHYSICS.md#315-the-tailsitter-probe-not-scored). Re-run with `node scripts/campaign-probe.js --workers 3 --out docs/campaign-updated` after the campaign; it needs `results.jsonl` and fills only the generated block below.

**This is a re-run.** The probe of `docs/campaign/probe.md` (probe-1, campaign code campaign-2, 2026-12-22) is flown
again, unchanged in its candidates, cells, seeds and rules, against the campaign-3 records in
`docs/campaign-updated/results.jsonl`, i.e. on the physics after the physics audit (coupled bus / motor solve, battery
limits, rotor-model domain, flap-aware stall, …). The question is the same: how much of the tailsitter's robustness
deficit in the G8 transition-in-wind cells is controller strategy / tuning rather than configuration — and whether the
answer survives the physics changes.

**Status.** Unscored side study. Nothing here changes a campaign result: `docs/campaign-updated/results.jsonl` and
`summary.*`, the controller, the physics, `scripts/validate.js` and `src/analysis/campaign.js` are untouched by it. Only
existing per-preset parameters are varied; no code changes. Reproduce with
`node scripts/campaign-probe.js --workers 3 --out docs/campaign-updated` after the campaign run (cache:
`.campaign-cache/probe/`, git-ignored). Raw results: `docs/campaign-updated/probe.json`.

## 0. Re-run declaration (written before any probe flight on the audited physics)

- **Same pre-registration.** Candidates S1–S6, the 63 selection cells per setting (G8 tailsitter cells at calm and
  3 / 5 / 6.5 / 8 m/s × 5 directions × seeds **0 / 5 / 9**), the selection rule, the Wilson-interval improvement rule,
  the fresh confirmation seeds **17 / 23**, the energy flights, the exploratory S5 high-wind block and the diagnostic
  cases are copied unchanged from `docs/campaign/probe.md` §1 (below, verbatim). They are **not** re-chosen on the new
  physics: a re-chosen set would be selected on the data it is tested on.
- **The diagnosis in §1.1 describes the OLD physics** (campaign-2 numbers: speeds, loads, pass counts, climb-away
  counts). It explains why these candidates were chosen; it is not a claim about the audited physics. Whether its
  mechanisms still operate is answered by the generated tables (§2.3 failure anatomy, §2.8 telemetry), not assumed.
- **Declared changes, all made before any flight:**
  1. **Scoring = the campaign's D-G1 rule** (lead decision): success = the `scripts/validate.js` mission criteria AND
     no operational-limit violation (battery current / voltage / charge, servo overload, prop strike, structural load)
     AND no numerical / solver failure; DOMAIN-only runs are scored on the mission criteria. On records without limit
     categories this equals the old `pass`. The G9 heading table (§3) uses the same gating on its hold rule.
  2. The campaign's G8 now flies six seeds (0/5/9 + 101/211/307) and G9 four (0/5/101/401). The probe keeps its
     pre-registered selection seeds 0/5/9; the baseline is the campaign-3 record of those cells. §3 uses all four G9
     seeds; its envelope rule stays ≥ 2/3 of the seeds (with 4 seeds: 3/4) at every wind up to the envelope.
  3. Seeds 17 and 23 are still unused by the campaign (campaign-3 G8 seeds were chosen to avoid them) and by the
     validation (0/5/9/13).
  4. Probe version probe-2 (part of every probe cache key); the campaign code version tag also changes, so nothing is
     reused from the original probe's cache.
- **Reading the result.** A setting that improved the tailsitter on the old physics and does not on the new one (or the
  reverse) is a result about the physics change, reported as such; the configuration comparison itself stays the
  scored campaign's.

## 1. Pre-registration (copied verbatim from `docs/campaign/probe.md`; written before any candidate was flown on the original physics)

### 1.1 Diagnosis that motivates the candidates (nominal tailsitter, campaign seeds)

**(a) Back transition at 3–8 m/s.** The tailsitter branch of `controller._backOut` decelerates wing-borne with an
angle-of-attack ceiling (α ≤ α_stall − 3°) while V ≥ 1.05 V_s, and releases the ceiling (pitch-up at
`tailsitterBackRate` 30°/s, rotors take the weight) only below 1.05 V_s or once the aircraft has sunk
`tsAlphaProtSink` = 1.0 m below the entry altitude.

- *The capped wing cannot hold 1 g below ≈ 1.2 V_s.* The reflexed MH45 flying wing has C_L,max ≈ 0.90
  (V_s = 13.78 m/s at 7.32 kg); at the ceiling (α_wing ≈ 8–9°) it makes C_L ≈ 0.6, i.e. 1 g at ≈ 16.8 m/s
  (1.22 V_s). The controller's own comment says the same. So the aircraft sinks during the wing-borne phase, and in
  most failing runs the release comes from the **sink trigger**, not from the speed: 6.5 m/s from 135° seed 0 —
  release at 16.5 m/s (1.20 V_s) after 2.2 s with the airspeed stuck at 16.3–17.2 m/s; 6.5 m/s from 45° seed 0 —
  2.5 s at 1.03–1.06 V_s, where the 1.05 V_s condition is not latched and the ceiling switches off and on with the
  turbulence, then the sink release.
- *The rotor take-over after the release is slow.* With the 30°/s pitch-up the rotors carry < 30 % of the weight for
  the first ≈ 1 s (135°/0: T/W 0.16 → 0.57 between 0.9 and 1.2 s after the release; 45°/0: rotors above 0.5 W only
  1.5 s after it), while the wing goes through the stall at 1.1–1.2 V_s still carrying 0.7–1.0 W. That is the
  `back-stall` failure (stall load = stalled fraction × wing share of the weight at V ≥ 1.1 V_s: 0.87 in 135°/0), and
  the extra 1–2.4 m of sink after the release is the `back-alt-loss` failure (45°/0: 3.38 m).
- *Balloon* (6.5 m/s from 90° seed 9: +3.3 m then −3.1 m): the pitch-up at the start of the back transition at
  1.31 V_s (wing α up to ≈ 12°) zooms the aircraft before the ceiling bites; it then sinks through the same
  release/stall sequence.
- Every failing 6.5 m/s run landed safely. Of the 12 failures, 8 fail **only** the back-stall check (section 2 counts
  this for every setting).

Classification: mainly **controller strategy** (an α-protected wing-borne deceleration on a wing whose protected C_L
cannot hold 1 g near the hand-over speed, a sink-triggered release, a 30°/s pitch-up), with a **configuration**
contribution (low C_L,max reflexed flying wing, thrust axis = chord, so the rotors carry nothing until the body has
pitched up) and a **scoring-criterion** contribution (the back-stall check was written for wing-borne decelerations;
a tailsitter's pitch-up stalls the wing by design — the hazard it stands for, an asymmetric wing drop, is not modelled
explicitly, so the check is a proxy).

**(b) Climb-aways at 8–12 m/s** (G8: 22 runs, G9: 21 runs; e.g. G8 8 m/s from 180° seed 0 reached 2,046 m).
During the take-off climb and hover the weathervane is off, so the tailsitter hovers at the mission heading with its
wing broadside to a head or tail wind. To hold position it leans into the wind and is pinned at the
`tiltMaxWindDeg` = 50° lean cap (body-x elevation 39.5–40°). The broadside wing is then a kite at |α| ≈ 25–40°
(positive α in a head wind; negative α with the belly facing up, i.e. inverted, in a tail wind — both give upward lift)
and lifts 0.45–0.55 W; the rotors are **not** at idle (total thrust 0.65–0.70 W, 2,800–4,600 rpm), because the INDI
force channel sets the thrust magnitude from the full desired force, horizontal component included: the thrust holds
the horizontal position (ground speed < 1 m/s) and the vertical surplus climbs at ≈ 2 m/s. The take-off never completes
(|v_z| > 0.4 m/s), and the controller has no way out: no heading change before a back transition, no lean beyond the
cap, horizontal hold before altitude. Edge-on (wind along the span) the wing lifts ≈ 0: G8 10 m/s from 90° seed 5
took off normally (wing lift −0.05…+0.07 W). A steady equilibrium with the whole-wing polar of the controller
(mean wind at 30 m, fins and rotor-wing interaction ignored) needs a lean of 28° / 40° / 56° / 67° at 6.5 / 8 / 10 /
12 m/s (G8 reference-height winds; head and tail wind alike), so with the 50° cap there is no equilibrium at 10 m/s
and above, and only a marginal one at 8 m/s.

Classification: **controller strategy** (fixed heading in the take-off and hover, lean cap, horizontal-priority thrust)
acting on a real **configuration** load (≈ 0.5 W of kite lift on a broadside wing in a 10 m/s head or tail wind).

### 1.2 Candidate settings (at most six; existing per-preset parameters only)

| id | setting (preset value → probe value) | why (diagnosis item) |
|---|---|---|
| S1 `rate60` | `transition.tailsitterBackRate` 30 → 60 °/s | (a) faster pitch-up after the release: rotors take the weight sooner, shorter stall at speed, less sink after the release. Risk: more balloon. |
| S2 `sink0.3` | `control.tsAlphaProtSink` 1.0 → 0.3 m | (a) release after 0.3 m of sink instead of 1 m: less sink before the pitch-up (alt-loss failures). Risk: pitch-up at a higher speed, more stall at speed. |
| S3 `sink0.3+rate60` | S1 + S2 | (a) early and fast pitch-up (with S1, S2 and the baseline a 2 × 2 factorial). |
| S4 `flare` | `tsAlphaProtSink` 0 + `tailsitterBackRate` 60 °/s | (a) α protection released at the first dip below the entry altitude: an immediate pitch-up flare as in PX4's tailsitter back transition, rotors take the weight at once. Tests whether the α-protected wing-borne deceleration itself is the problem. Expected: lower altitude loss, higher back-stall loads. |
| S5 `lean65` | `control.tiltMaxWindDeg` 50 → 65° | (b) lets the hover reach the 40° (8 m/s) and 56° (10 m/s) equilibrium leans; also moves the back-to-hover hand-over pitch (90° − (cap − 5°)) from 45° to 30° and gives margin to the hover leans at 6.5 m/s (the 50° cap was reached in 7 of the 15 G8 6.5 m/s runs). |
| S6 `combo` | S3 + S5 | both mechanisms together. |

Not chosen: `decelBack` (the wing-borne phase is limited by the α ceiling, not by the deceleration command),
`vHover` (moves where the final rotor-borne deceleration is booked, back vs hover phase, rather than how it is
flown), `tailsitterPitchRate` (front transitions do not fail), `cruiseSpeed` (the back transition starts at
1.25–1.31 V_s either way), `tiltMaxDeg` (not the hover-in-wind lean limit of the tailsitter). Settings with no
existing parameter (the 3° α margin, the 1.05 V_s release, a latched release, a weathervane during take-off) would
need code changes and are out of scope.

### 1.3 Method, selection and decision rules

- **Cells** = the G8 tailsitter cells, built by `src/analysis/campaign.js` `GROUPS.G8.expand` (identical environment,
  turbulence seeds, mission, sensor profile, simulator seed and maxTime): calm × 3 seeds, and 3 / 5 / 6.5 / 8 m/s ×
  from 0 / 45 / 90 / 135 / 180° × seeds 0 / 5 / 9 — 63 runs per setting. The setting is applied to the preset
  parameters before `buildVehicle`; the run is otherwise the campaign's `executeFlown`. **Scoring** = `flownMetrics`
  with `scripts/validate.js evaluateRun`, exactly as G8.
- **Baseline** = the scored campaign runs, read from `results.jsonl` by their cache keys (re-derived: calm 3/3,
  3 m/s 12/15, 5 m/s 10/15, 6.5 m/s 3/15, 8 m/s 2/15). Five baseline cells are re-flown with the probe executor as a
  reproducibility check.
- **Selection of the best setting:** most passes over calm + 3 + 5 + 6.5 m/s (n = 48); ties → more passes at 8 m/s →
  fewer losses of aircraft over the 63 runs → earlier in the list.
- **"Improves on the baseline"** only if the 95 % Wilson interval of the pooled ≤ 6.5 m/s pass rate does not overlap
  the baseline's (the campaign's rate rule). Per-wind rates are shown with their intervals.
- **Confirmation:** the best setting **and** the unmodified tailsitter fly the same cells on two fresh seeds, 17 and
  23 (never used: the campaign used 0/5/9, the validation 0/5/9/13), 42 runs each. Reported separately; the selection
  on seeds 0/5/9 is optimistic, the fresh-seed comparison is not.
- **Energy:** the best setting flies the G6 basis-A flight (calm transition-test, energy sensors, seed 0) and the G6
  reference-plan verification flight (transition-test with a 2,700 s cruise), compared with the campaign's flown values
  for the nominal tailsitter. The completed-run mission energy per wind is reported for every setting.
- **Not scored:** a failure-anatomy table (which checks fail) for every setting, incl. how many runs fail only the
  back-stall check.
- **Heading (section 3):** from the existing G9 records, no new flights. Pre-declared orientations: tilt-2p2 and
  quadplane head-on (0°: nose into the wind), tailsitter edge-on (90°: wind along the span, the heading its own
  weathervane logic picks). Envelope rule as G9 (≥ 2/3 of the seeds — with 2 seeds, 2/2 — hold < 2 m controller
  error, finished, no crash, at every wind up to it). Best-of-three per cell is shown as an optimistic bound.

<!-- probe:generated:start -->
## 2. Results (generated by `node scripts/campaign-probe.js`, probe probe-2, campaign code campaign-3-ff53b23bee4c, 2026-12-24)

### 2.1 Reproducibility check (baseline cells re-flown with the probe executor)

| cell | campaign (results.jsonl) | probe re-flight | identical (pass, totalWh, backAltLoss, backAltGain, backStallLoad, tdWorstSpeed, maxLoadG, failures) |
|---|---|---|---|
| 0 m/s from 0° s0 | pass 20.7761 Wh | pass 20.7761 Wh | yes |
| 3 m/s from 0° s5 | pass 19.2286 Wh | pass 19.2286 Wh | yes |
| 5 m/s from 45° s5 | FAIL back-stall 19.0700 Wh | FAIL back-stall 19.0700 Wh | yes |
| 6.5 m/s from 135° s0 | pass 20.7495 Wh | pass 20.7495 Wh | yes |
| 8 m/s from 90° s9 | FAIL back-stall 19.2437 Wh | FAIL back-stall 19.2437 Wh | yes |

### 2.2 Probe table — passes per wind (D-G1: validate.js mission criteria and no operational-limit violation; G8 cells, seeds 0/5/9), 95 % Wilson interval

| setting | calm | 3 m/s | 5 m/s | 6.5 m/s | 8 m/s | **≤ 6.5 m/s total** | vs baseline (≤ 6.5) | losses of aircraft / 63 | energy Wh at 6.5 m/s (completed runs) |
|---|---|---|---|---|---|---|---|---|---|
| base campaign (scored) | 3/3 [44–100 %] | 14/15 [70–99 %] | 8/15 [30–75 %] | 6/15 [20–64 %] | 2/15 [4–38 %] | **31/48 [50–77 %]** | — | 2 | 19.3 (14) |
| S1 rate60 | 3/3 [44–100 %] | 15/15 [80–100 %] | 8/15 [30–75 %] | 5/15 [15–58 %] | 1/15 [1–30 %] | **31/48 [50–77 %]** | overlaps (not distinguishable) | 5 | 19.2 (14) |
| S2 sink0.3 | 3/3 [44–100 %] | 12/15 [55–93 %] | 5/15 [15–58 %] | 2/15 [4–38 %] | 1/15 [1–30 %] | **22/48 [33–60 %]** | overlaps (not distinguishable) | 4 | 19.2 (14) |
| S3 sink0.3+rate60 | 3/3 [44–100 %] | 13/15 [62–96 %] | 4/15 [11–52 %] | 1/15 [1–30 %] | 1/15 [1–30 %] | **21/48 [31–58 %]** | overlaps (not distinguishable) | 4 | 19.2 (14) |
| S4 flare | 1/3 [6–79 %] | 3/15 [7–45 %] | 2/15 [4–38 %] | 0/15 [0–20 %] | 0/15 [0–20 %] | **6/48 [6–25 %]** | **worse, disjoint** | 4 | 19.2 (14) |
| S5 lean65 ★ | 3/3 [44–100 %] | 14/15 [70–99 %] | 8/15 [30–75 %] | 6/15 [20–64 %] | 1/15 [1–30 %] | **31/48 [50–77 %]** | overlaps (not distinguishable) | 2 | 19.3 (14) |
| S6 combo | 3/3 [44–100 %] | 13/15 [62–96 %] | 4/15 [11–52 %] | 2/15 [4–38 %] | 1/15 [1–30 %] | **22/48 [33–60 %]** | overlaps (not distinguishable) | 1 | 19.2 (14) |

★ = best by the pre-registered rule (most passes ≤ 6.5 m/s, then 8 m/s, then fewer losses, then list order): **S5 lean65**.

### 2.3 Failure anatomy, all 63 cells per setting (not scored)

| setting | pass | back-stall only | other: rotor-vrs (+back-stall) | back-balloon + back-stall | climb-away (not finished) | other: transitions (+back-alt-loss+back-balloon+back-stall) | back-alt-loss + back-stall | other: touchdown-tilt (+back-stall) | other: speed-margin+transitions (+back-alt-loss+back-balloon+back-stall) | back-alt-loss + back-balloon + back-stall | not finished | back-balloon only | back-alt-loss only | other: touchdown-tilt | other: load+rotor-vrs (+back-alt-loss+back-balloon) | other: load+rotor-vrs (+back-alt-loss+back-balloon+back-stall) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base campaign (scored) | 33 | 20 | 1 | 1 | 2 | 1 | 1 | 0 | 1 | 1 | 0 | 1 | 1 | 0 | 0 | 0 |
| S1 rate60 | 32 | 19 | 2 | 2 | 2 | 1 | 1 | 1 | 1 | 0 | 1 | 0 | 0 | 1 | 0 | 0 |
| S2 sink0.3 | 23 | 26 | 4 | 1 | 2 | 1 | 1 | 2 | 1 | 1 | 0 | 1 | 0 | 0 | 0 | 0 |
| S3 sink0.3+rate60 | 22 | 30 | 2 | 2 | 2 | 1 | 1 | 1 | 1 | 0 | 1 | 0 | 0 | 0 | 0 | 0 |
| S4 flare | 6 | 45 | 4 | 2 | 2 | 1 | 0 | 1 | 1 | 0 | 1 | 0 | 0 | 0 | 0 | 0 |
| S5 lean65 | 32 | 19 | 1 | 1 | 0 | 1 | 2 | 1 | 0 | 2 | 0 | 1 | 1 | 1 | 1 | 0 |
| S6 combo | 23 | 32 | 3 | 2 | 0 | 1 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 1 |

**Criterion sensitivity (NOT SCORED — the scored rates above keep the check):** passes if the back-stall check alone were set aside, and what the back-stall-only runs look like otherwise.

| setting | back-stall-only runs | of which safe landings | quad-chutes / aborts in them | max stall load | max load g | 6.5 m/s: scored → without back-stall | ≤ 6.5 m/s: scored → without back-stall | 8 m/s: scored → without back-stall |
|---|---|---|---|---|---|---|---|---|
| base campaign (scored) | 20 | 20 | 0 | 0.85 | 2.47 | 6/15 → 13/15 | 31/48 → 44/48 | 2/15 → 9/15 |
| S1 rate60 | 19 | 19 | 0 | 0.81 | 2.47 | 5/15 → 13/15 | 31/48 → 45/48 | 1/15 → 6/15 |
| S2 sink0.3 | 26 | 26 | 0 | 0.86 | 2.47 | 2/15 → 11/15 | 22/48 → 43/48 | 1/15 → 6/15 |
| S3 sink0.3+rate60 | 30 | 30 | 0 | 0.85 | 2.47 | 1/15 → 12/15 | 21/48 → 44/48 | 1/15 → 8/15 |
| S4 flare | 45 | 45 | 0 | 0.87 | 2.47 | 0/15 → 12/15 | 6/48 → 42/48 | 0/15 → 9/15 |
| S5 lean65 | 19 | 19 | 0 | 0.85 | 2.47 | 6/15 → 13/15 | 31/48 → 44/48 | 1/15 → 7/15 |
| S6 combo | 32 | 32 | 0 | 0.85 | 2.47 | 2/15 → 12/15 | 22/48 → 44/48 | 1/15 → 11/15 |

The back-stall check (max over V ≥ 1.1 V_s of stalled wing fraction × wing share of the weight ≤ 0.25) stands for the hazard of a wing that stalls while it still carries the aircraft at speed: roll-off / wing drop, which a strip model with symmetric stall does not reliably produce. A tailsitter pitch-up passes the wing through the stall by design; whether that is acceptable on the real aircraft is a flight-test question, not one this simulator can settle.

### 2.4 Passes by wind direction: baseline → S5 lean65

| wind m/s | 0° | 45° | 90° | 135° | 180° |
|---|---|---|---|---|---|
| 3 | 3/3 → 3/3 | 3/3 → 3/3 | 2/3 → 2/3 | 3/3 → 3/3 | 3/3 → 3/3 |
| 5 | 2/3 → 2/3 | 2/3 → 2/3 | 0/3 → 0/3 | 1/3 → 1/3 | 3/3 → 3/3 |
| 6.5 | 1/3 → 1/3 | 1/3 → 1/3 | 0/3 → 0/3 | 1/3 → 1/3 | 3/3 → 3/3 |
| 8 | 2/3 → 0/3 | 0/3 → 0/3 | 0/3 → 0/3 | 0/3 → 0/3 | 0/3 → 1/3 |

Paired cells (same wind, direction, seed): 1 pass only with S5 and 2 only unmodified (≤ 6.5 m/s: 0 and 0).

### 2.5 Confirmation on fresh seeds 17 and 23 (not used in the selection)

| setting | calm | 3 m/s | 5 m/s | 6.5 m/s | 8 m/s | ≤ 6.5 m/s total | losses / 42 |
|---|---|---|---|---|---|---|---|
| unmodified tailsitter | 2/2 [34–100 %] | 8/10 [49–94 %] | 2/10 [6–51 %] | 2/10 [6–51 %] | 2/10 [6–51 %] | 14/32 [28–61 %] | 1 |
| S5 lean65 | 2/2 [34–100 %] | 8/10 [49–94 %] | 2/10 [6–51 %] | 2/10 [6–51 %] | 2/10 [6–51 %] | 14/32 [28–61 %] | 1 |

Paired cells (same wind, direction, seed): 0 pass only with S5, 0 pass only unmodified. ≤ 6.5 m/s intervals overlap (not distinguishable at this n).

### 2.6 Energy of S5 lean65 (calm, energy sensors, seed 0) vs the campaign's nominal tailsitter

| flight | nominal Wh (campaign) | S5 Wh | Δ | back-transition Wh nominal → probe | pass (D-G1) nominal / probe |
|---|---|---|---|---|---|
| basis A: transition-test at design speed | 20.18 | 20.18 | +0.00 % | 0.719 → 0.719 | pass / pass |
| verify reference | 195.91 | 195.91 | +0.00 % | 0.687 → 0.687 | pass / pass |

### 2.7 Exploratory (decided after the selection results): S5 lean65 at 10 and 12 m/s

| wind m/s | setting | passes | climb-aways | losses of aircraft | safe landings | failure classes |
|---|---|---|---|---|---|---|
| 10 | campaign (scored) | 0/15 | 5 | 10 | 5 | other: load (+back-balloon) 1; other: touchdown-tilt 1; climb-away (not finished) 5; other: touchdown-tilt (+back-alt-loss+back-stall) 1; other: front-alt-loss (+back-stall) 1; other: touchdown-tilt+front-balloon (+back-balloon+back-stall) 1; back-stall only 2; other: touchdown-tilt+load (+back-alt-loss+back-balloon+back-stall) 1; back-alt-loss + back-balloon + back-stall 1; other: touchdown-tilt (+back-alt-loss+back-balloon+back-stall) 1 |
| 10 | S5 lean65 | 0/15 | 6 | 6 | 9 | climb-away (not finished) 6; back-alt-loss + back-stall 1; other: front-alt-loss (+back-alt-loss+back-stall) 1; other: front-alt-loss (+back-stall) 1; back-stall only 2; back-balloon + back-stall 2; back-alt-loss + back-balloon + back-stall 1; other: load+rotor-vrs (+back-balloon) 1 |
| 12 | campaign (scored) | 0/15 | 7 | 13 | 2 | climb-away (not finished) 7; other: front-alt-loss (+back-stall) 1; loss: ground impact in mode hover 1; other: load+front-balloon+transitions (+back-alt-loss+back-balloon+back-stall) 1; other: touchdown+touchdown-tilt (+back-balloon+back-stall) 1; other: touchdown-tilt (+back-alt-loss+back-balloon+back-stall) 1; other: touchdown-tilt (+back-balloon+back-stall) 1; loss: ground impact in mode takeoff 2 |
| 12 | S5 lean65 | 0/15 | 8 | 13 | 2 | climb-away (not finished) 8; other: touchdown-tilt+front-balloon (+back-balloon+back-stall) 1; not finished 1; back-balloon + back-stall 1; loss: ground impact in mode land 1; other: speed-margin (+back-balloon+back-stall) 1; loss: ground impact in mode takeoff 2 |

### 2.8 Diagnostic telemetry (10 Hz re-flights)

**Back transition** (V_s = 13.78 m/s; "ceiling" = the α ≤ α_stall − 3° pitch ceiling active above 1.05 V_s):

| cell | setting | V/V_s at start | ceiling active s (re-engaged ×) | min V/V_s under ceiling | sink release at s (V/V_s, drop m) | rotors ≥ 0.5 W after release s | max wing α at ≥ 1.1 V_s ° | back alt loss / gain m | stall load | back s |
|---|---|---|---|---|---|---|---|---|---|---|
| 6.5 m/s from 135° s0 | nominal | 1.31 | 4.0 (0) | 1.02 | none | — | 14.7 | 0.88 / 0.65 | 0.23 | 7.2 |
| 6.5 m/s from 135° s0 | S5 | 1.31 | 4.0 (0) | 1.02 | none | — | 14.7 | 0.88 / 0.65 | 0.23 | 7.2 |
| 6.5 m/s from 135° s0 | S4 | 1.31 | 0.0 (0) | — | 0.0 (1.31, 0.00) | 4.8 | 27.6 | 0.23 / 0.52 | 0.83 | 6.0 |
| 6.5 m/s from 45° s0 | nominal | 1.28 | 7.9 (0) | 1.03 | 7.9 (1.03, 0.93) | 1.4 | 13.8 | 1.50 / 1.13 | 0.13 | 9.9 |
| 6.5 m/s from 45° s0 | S5 | 1.28 | 7.9 (0) | 1.03 | 7.9 (1.03, 0.93) | 1.4 | 13.8 | 1.50 / 1.13 | 0.13 | 9.9 |
| 6.5 m/s from 45° s0 | S4 | 1.28 | 4.2 (0) | 1.08 | 4.2 (1.07, -0.08) | — | 21.9 | 0.00 / 1.12 | 0.84 | 6.5 |
| 6.5 m/s from 90° s9 | nominal | 1.28 | 1.6 (0) | 1.21 | 1.6 (1.23, 0.89) | 3.3 | 18.2 | 1.53 / 0.57 | 0.64 | 5.8 |
| 6.5 m/s from 90° s9 | S5 | 1.28 | 1.6 (0) | 1.21 | 1.6 (1.23, 0.89) | 3.3 | 18.2 | 1.53 / 0.57 | 0.64 | 5.8 |
| 6.5 m/s from 90° s9 | S4 | 1.28 | 0.0 (0) | — | 0.0 (1.28, 0.00) | 3.4 | 22.9 | 0.31 / 0.53 | 0.81 | 5.7 |

**Take-off climb and hover before the front transition** (samples above 10 m; lean cap = control.tiltMaxWindDeg):

| cell | setting | orientation to the wind | take-off complete at s | max alt m | time at the lean cap | wing lift / W | thrust / W | rotor vertical / W | min rotor rpm | climb rate above target m/s |
|---|---|---|---|---|---|---|---|---|---|---|
| 8 m/s from 180° s0 | nominal | back-on | 17.1 | 33 | 88 % (cap 50°) | 0.46 | 0.68 | 0.47 | 2339 | — |
| 8 m/s from 180° s0 | S5 | back-on | 18.0 | 39 | 2 % (cap 65°) | 0.43 | 0.72 | 0.51 | 1861 | — |
| 10 m/s from 0° s5 | nominal | belly-on | 20.7 | 39 | 53 % (cap 50°) | 0.42 | 0.69 | 0.51 | 2052 | — |
| 10 m/s from 0° s5 | S5 | belly-on | 17.3 | 32 | 2 % (cap 65°) | 0.46 | 0.66 | 0.47 | 1955 | — |
| 10 m/s from 90° s5 | nominal | edge-on | 17.0 | 40 | 11 % (cap 50°) | 0.06 | 0.84 | 0.73 | 582 | — |
| 10 m/s from 90° s5 | S5 | edge-on | 17.0 | 30 | 5 % (cap 65°) | 0.05 | 0.83 | 0.71 | 521 | — |

## 3. Heading approximation from the existing G9 records (no new flights)

G9 hover-gust flights hold a fixed heading (no weathervane during the take-off and the hold). Wind from 0° = onto the nose of tilt-2p2 / quadplane and onto the BELLY of the tailsitter (broadside); 90° = from the side (tailsitter: along the span, edge-on); 180° = from behind (tailsitter: onto its back, broadside). Success = finished, no crash, controller hold error < 2 m; k/n pooled over gusts 0 / 3.5 / 6 m/s and seeds 0 / 5 / 101 / 401.

| design | wind m/s | from 0° | from 90° | from 180° |
|---|---|---|---|---|
| tilt-2p2 | 0 | 12/12 head | 8/8 cross | 8/8 tail |
| tilt-2p2 | 4 | 12/12 head | 12/12 cross | 12/12 tail |
| tilt-2p2 | 6.5 | 12/12 head | 12/12 cross | 12/12 tail |
| tilt-2p2 | 8 | 12/12 head | 10/12 cross | 10/12 tail |
| tilt-2p2 | 10 | 12/12 head | 3/12 cross | 5/12 tail |
| tilt-2p2 | 12 | 12/12 head | 0/12 cross | 0/12 tail |
| quadplane | 0 | 12/12 head | 8/8 cross | 8/8 tail |
| quadplane | 4 | 12/12 head | 12/12 cross | 12/12 tail |
| quadplane | 6.5 | 12/12 head | 12/12 cross | 12/12 tail |
| quadplane | 8 | 12/12 head | 12/12 cross | 12/12 tail |
| quadplane | 10 | 12/12 head | 12/12 cross | 5/12 tail |
| quadplane | 12 | 9/12 head | 10/12 cross | 0/12 tail |
| tailsitter | 0 | 12/12 belly-on | 8/8 edge-on | 8/8 back-on |
| tailsitter | 4 | 12/12 belly-on | 12/12 edge-on | 12/12 back-on |
| tailsitter | 6.5 | 8/12 belly-on | 12/12 edge-on | 7/12 back-on |
| tailsitter | 8 | 5/12 belly-on | 12/12 edge-on | 1/12 back-on |
| tailsitter | 10 | 0/12 belly-on | 6/12 edge-on | 0/12 back-on |
| tailsitter | 12 | 0/12 belly-on | 3/12 edge-on | 0/12 back-on |

**Hold envelope** (largest wind with ≥ 2/3 of the seeds — with 4 seeds 3/4 — holding < 2 m at every wind up to it), per gust amplitude:

| design | pre-declared orientation | gust 0: campaign (all 3 directions) | gust 0: pre-declared orientation | gust 0: best of 3 | gust 3.5: campaign (all 3 directions) | gust 3.5: pre-declared orientation | gust 3.5: best of 3 | gust 6: campaign (all 3 directions) | gust 6: pre-declared orientation | gust 6: best of 3 |
|---|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0° (head) | 8 | 12 | 12 | 8 | 12 | 12 | 6.5 | 12 | 12 |
| quadplane | 0° (head) | 10 | 12 | 12 | 8 | 12 | 12 | 8 | 12 | 12 |
| tailsitter | 90° (edge-on) | 6.5 | 8 | 8 | 6.5 | 8 | 8 | 4 | 8 | 8 |

APPROXIMATION: this assumes the aircraft can turn to and hold that orientation (a weathervane / heading-optimised hover that this controller does not have in the take-off and hover hold) and that its take-off climb in that orientation behaves like the G9 run flown from that direction. "Best of 3" picks the best direction per cell after the fact (optimistic, n = 4 per cell).

Climb-aways in the campaign records (not finished, no crash, and a take-off / hover phase ending above 60 m): G8 tailsitter-quad: 27, G9 tailsitter-quad: 42.

<!-- probe:generated:end -->

## 4. Interpretation (hand-written from the generated tables above, after the re-run)

Compared with the original probe (`docs/campaign/probe.md` §4, campaign-2 physics). Climb-away counts by seed and the
altitudes reached were counted from `results.jsonl` with the §3 definition (`climbAway` in `scripts/campaign-probe.js`).

### 4.1 Classification

| finding | evidence (audited physics) | class |
|---|---|---|
| **Back-transition altitude loss** (`back-alt-loss`) | Only **1** baseline run fails on this check alone (original: 8), and 5 of the 30 baseline failures include it at all. Under the α ceiling the wing now slows to 1.02–1.03 V_s in two of the three diagnostic cells (original: no lower than ≈ 1.2 V_s). Back altitude loss is 0.88 and 1.50 m. The audited aerodynamics changed this (`CHANGES.md` §3.1, tailsitter back-stall). No tuning did. S1 (60°/s pitch-up), the original best setting, has nothing left to fix: 31/48, the same as the baseline, with 5 instead of 2 aircraft lost out of 63. | **resolved by the physics change**: it no longer decides the result. The original S1 gain does not carry over, and that is a result about the physics. |
| **Back-transition stall at speed** (`back-stall`) | Still the main failure. **20** of the 30 baseline failures fail only this check (original: 17 of 35). All 20 landed safely, with no quad-chute and no abort. Setting the check aside (not scored) would give 31/48 → 44/48 passes at ≤ 6.5 m/s and 6/15 → 13/15 at 6.5 m/s. No setting reduces it: 19 runs fail only this check with S1 and with S5, 26 with S2, 30 with S3, 32 with S6 and 45 with S4. Telemetry: when the ceiling holds until ≈ 1.02 V_s the stall load is 0.13–0.23 (passes). In the 90° crosswind cell the sink release fires after 1.6 s at 1.23 V_s and the pitch-up stalls the wing at a load of 0.64. The immediate flare (S4) stalls it at 0.81–0.84 and is **worse with disjoint intervals** (6/48). Crosswind from 90° is the worst direction (0/3 at 5, 6.5 and 8 m/s). | **configuration**: a reflexed flying wing with thrust along the chord, so the rotors lift nothing until the body pitches up. **Controller strategy**: the sink-triggered release fires above V_s in a crosswind. **Scoring criterion**: a tailsitter pitch-up stalls the wing by design. Whether the stall-through is acceptable is a flight-test question. |
| **Balloon** (`back-balloon`) | 1 baseline run fails on this check alone, and 4 include it alongside other checks. It does not decide the result at ≤ 6.5 m/s. In the exploratory 10–12 m/s block it appears in most failures. | **controller strategy** (pitch-up on entry); not deciding at the campaign's operating winds |
| **Climb-away** (tailsitter only) | G8: 27 runs over 6 seeds. On the original seeds 0/5/9 there are **14** (2 / 5 / 7 at 8 / 10 / 12 m/s), against 22 (4 / 9 / 9) in campaign-2. G9: 42 runs over 4 seeds. On the original seeds 0/5 there are **27** (15 at 10 m/s, 12 at 12 m/s), against 21. Climb-aways peak at a median of 1.75 km (G8) and 1.4 km (G9), with a maximum of 3.6 km. S5 (65° lean cap) removes the 8 m/s climb-aways in the selection cells (2 → 0). At 10 and 12 m/s they stay: 5 → 6 and 7 → 8. Telemetry: with the wing broadside, wing kite lift is 0.42–0.46 W (original: 0.54–0.57) and the lean sits at the 50° cap for 53–88 % of the climb (2 % with S5). Edge-on, wing lift is 0.05–0.06 W. The three diagnostic cells no longer climb away (maximum 30–40 m; original: 1.7–2.0 km). Other cells at the same winds still do. | **controller strategy** (no weathervane before the first back transition, the lean cap, horizontal hold before altitude) acting on a real **configuration** load. Unchanged from the original: a parameter fixes it at 8 m/s, but 10–12 m/s needs a heading strategy (a code change that was not tested). |

### 4.2 How much is tuning?

- **No existing-parameter setting improves the tailsitter on the audited physics.**
  - The rule's best setting, S5 (lean cap 65°), equals the baseline: 31/48 at ≤ 6.5 m/s on the selection seeds and 14/32
    against 14/32 on the fresh seeds. No paired cell at ≤ 6.5 m/s differs.
  - At 8 m/s the paired cells go 1 : 2 against S5.
  - In the back transition S5 is bit-identical to the nominal settings (§2.8). The lean cap only acts in a windy
    take-off and hover.
  - In the original probe S1 gained 28 → 35 (not established). That gain came from altitude-loss failures that the
    audited physics no longer produces.
- **Energy is not traded:** S5 changes the reference-plan energy and the basis-A energy by +0.00 %.
- **Tailsitter vs the other two at 6.5 m/s.**
  - The tailsitter passes 6/15 on the selection seeds and 2/10 on the fresh seeds, 8/25 (32 %) pooled. The original
    probe had 4/25.
  - On the mission criteria, campaign-3 G8 at 6.5 m/s gives tilt-2p2 30/30 and quadplane 30/30. In 28 and 29 of those
    runs the landing sets the VRS model-domain flag, though, so the row reads **not established (model domain)**. Counting
    DOMAIN-only runs as failures gives 2/30 and 1/30, against the tailsitter's 6/30.
  - The tailsitter's mission-criteria gap is large and its mechanisms are understood (above). Whether the other two would
    keep their 30/30 outside the rotor model's validated domain is an open model question, not a tailsitter result
    (sanity audit in `README.md`).
- **What tuning cannot reach** with existing parameters:
  - the stall-at-speed check, the only failed check in 20 of the 30 baseline failures;
  - the climb-aways at 10–12 m/s.

  Both depend on controller strategy: the α margin, a release latched near V_s instead of the sink trigger, the flare,
  and a weathervane. Only code changes could test these.
- **Hover hold, heading approximation (§3):**
  - Turned edge-on, the tailsitter's G9 hold envelope would be 8 m/s at every gust amplitude, instead of 6.5 / 6.5 / 4.
  - Head-on, tilt-2p2 and quadplane would reach 12 / 12 / 12 m/s. Their campaign values are 8 / 8 / 6.5 and 10 / 8 / 8.
  - The gap stays two grid steps against both at every gust level, so the ranking does not change.
  - The original probe had 12 / 10 / 10 for tilt-2p2. This is an approximation: no aircraft was flown with a weathervane
    in the take-off and hold.

### 4.3 Not established by this probe

- S5 was not re-flown in G1, G7, G10, G11, G12 or G9. S1 + S5 was not flown.
- Controller changes that might matter more than any parameter were out of scope:
  - a release latched at ≈ 1.02–1.05 V_s instead of the sink trigger in a crosswind;
  - a smaller α margin;
  - a high-α deceleration assisted by the rotors;
  - a weathervane to edge-on before take-off.
- The probe cannot say how tilt-2p2 and quadplane would score at 6.5 m/s if the vortex-ring regime of their landings were
  modelled beyond the momentum-theory domain. That is a question about the rotor model (campaign `README.md`, sanity
  audit), not about the tailsitter's controller.
- The selection used 63 runs per setting and the confirmation 42. Differences of ± 3 passes are within the noise. The
  baseline went 28 → 31/48 on the selection seeds but 16 → 14/32 on the fresh seeds.

### 4.4 Suggested text for the design-comparison report

An unscored probe (docs/campaign-updated/probe.md) re-flew the tailsitter's G8 cells on the audited physics with the same
six pre-registered settings of existing tuning parameters. None of them improved it. The best by the rule, a 65° hover
lean limit, matched the unmodified aircraft exactly: 31/48 passes at 6.5 m/s or less, and 14/32 on fresh seeds, at
unchanged energy. The faster pitch-up that had helped on the earlier physics no longer helped, because the audited
aerodynamics already removed most of the altitude-loss failures it had fixed.

Two thirds of the remaining failures fail only the "stall at speed" check in the back transition, and every one of them
landed safely. A quick flare makes this worse. In a crosswind the sink-triggered release pitches up at ≈ 1.2 V_s.
This part of the gap depends on the configuration, on the release logic and on how strictly a stall-through flare is
judged, which only flight tests can settle.

Climb-aways while hovering broadside to a 10–12 m/s wind remain. A larger lean limit does not remove them, so they need
a heading strategy. With the wing turned edge-on, the G9 records give an 8 m/s hold envelope. Heading-optimised tilt-2p2
and quadplane reach 12 m/s, so the ranking holds.

Separately, the 6.5 m/s G8 comparison is not established: most tilt-2p2 and quadplane landings in wind enter the
vortex-ring gate of the rotor model. None of this was re-run across payload, temperature, turbulence, mismatch or failure
cases.
