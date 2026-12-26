# Tailsitter controller-sensitivity probe (NOT SCORED)

> **Status: historical record** (probe-1, campaign-2 code, 2026-12-22), flown on the pre-audit physics. Superseded by the re-run on the audited physics, [campaign-updated/probe.md](../campaign-updated/probe.md). Reproducible only on commit `0e6c1bb`; see [README.md](README.md).

**Question.** How much of the tailsitter's robustness deficit in the campaign (G8 transition mission: 3/15 passes at the
6.5 m/s operations wind; climb-aways at 8–12 m/s in G8 and G9) comes from this simulator's controller strategy and
tuning, and how much from the configuration itself?

**Status.** Unscored side study. Nothing here changes a campaign result: `docs/campaign/results.jsonl` and `summary.*`,
the controller, the physics, `scripts/validate.js` and `src/analysis/campaign.js` are untouched. Only existing
per-preset parameters (fields a team would set on its own aircraft) are varied; no code changes. Reproduce with
`node scripts/campaign-probe.js --workers 3` (cache: `.campaign-cache/probe/`, git-ignored). Raw results:
`docs/campaign/probe.json`.

## 1. Pre-registration (written before any candidate setting was flown)

Sections 1.1–1.3 were written after the diagnostic re-flights of the **nominal** tailsitter (G8 cells re-flown with
telemetry; the probe executor reproduces the cached campaign metrics bit-for-bit, e.g. 6.5 m/s from 135° seed 0:
back-stall load 0.8746, energy 21.3227 Wh in both), and before any candidate setting below was flown.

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
## 2. Results (generated by `node scripts/campaign-probe.js`, probe probe-1, campaign code campaign-2-f0467c611aab, 2026-12-22)

### 2.1 Reproducibility check (baseline cells re-flown with the probe executor)

| cell | campaign (results.jsonl) | probe re-flight | identical (pass, totalWh, backAltLoss, backAltGain, backStallLoad, tdWorstSpeed, maxLoadG, failures) |
|---|---|---|---|
| 0 m/s from 0° s0 | pass 19.9938 Wh | pass 19.9938 Wh | yes |
| 3 m/s from 0° s5 | FAIL back-alt-loss 18.7784 Wh | FAIL back-alt-loss 18.7784 Wh | yes |
| 5 m/s from 45° s5 | FAIL back-stall 18.3272 Wh | FAIL back-stall 18.3272 Wh | yes |
| 6.5 m/s from 135° s0 | FAIL back-stall 21.3227 Wh | FAIL back-stall 21.3227 Wh | yes |
| 8 m/s from 90° s9 | FAIL back-alt-loss+back-balloon+back-stall 19.7335 Wh | FAIL back-alt-loss+back-balloon+back-stall 19.7335 Wh | yes |

### 2.2 Probe table — passes per wind (validate.js criteria, G8 cells, seeds 0/5/9), 95 % Wilson interval

| setting | calm | 3 m/s | 5 m/s | 6.5 m/s | 8 m/s | **≤ 6.5 m/s total** | vs baseline (≤ 6.5) | losses of aircraft / 63 | energy Wh at 6.5 m/s (completed runs) |
|---|---|---|---|---|---|---|---|---|---|
| base campaign (scored) | 3/3 [44–100 %] | 12/15 [55–93 %] | 10/15 [42–85 %] | 3/15 [7–45 %] | 2/15 [4–38 %] | **28/48 [44–71 %]** | — | 4 | 18.9 (15) |
| S1 rate60 ★ | 3/3 [44–100 %] | 15/15 [80–100 %] | 12/15 [55–93 %] | 5/15 [15–58 %] | 1/15 [1–30 %] | **35/48 [59–83 %]** | overlaps (not distinguishable) | 4 | 18.8 (15) |
| S2 sink0.3 | 3/3 [44–100 %] | 13/15 [62–96 %] | 7/15 [25–70 %] | 2/15 [4–38 %] | 1/15 [1–30 %] | **25/48 [38–66 %]** | overlaps (not distinguishable) | 4 | 18.7 (15) |
| S3 sink0.3+rate60 | 3/3 [44–100 %] | 14/15 [70–99 %] | 6/15 [20–64 %] | 4/15 [11–52 %] | 0/15 [0–20 %] | **27/48 [42–69 %]** | overlaps (not distinguishable) | 4 | 18.8 (15) |
| S4 flare | 0/3 [0–56 %] | 5/15 [15–58 %] | 2/15 [4–38 %] | 0/15 [0–20 %] | 0/15 [0–20 %] | **7/48 [7–27 %]** | **worse, disjoint** | 4 | 18.7 (15) |
| S5 lean65 | 3/3 [44–100 %] | 12/15 [55–93 %] | 10/15 [42–85 %] | 4/15 [11–52 %] | 1/15 [1–30 %] | **29/48 [46–73 %]** | overlaps (not distinguishable) | 0 | 18.9 (15) |
| S6 combo | 3/3 [44–100 %] | 14/15 [70–99 %] | 6/15 [20–64 %] | 3/15 [7–45 %] | 0/15 [0–20 %] | **26/48 [40–67 %]** | overlaps (not distinguishable) | 0 | 18.8 (15) |

★ = best by the pre-registered rule (most passes ≤ 6.5 m/s, then 8 m/s, then fewer losses, then list order): **S1 rate60**.

### 2.3 Failure anatomy, all 63 cells per setting (not scored)

| setting | pass | back-stall only | climb-away (not finished) | back-balloon + back-stall | back-alt-loss only | back-alt-loss + back-stall | back-alt-loss + back-balloon + back-stall |
|---|---|---|---|---|---|---|---|
| base campaign (scored) | 30 | 17 | 4 | 0 | 8 | 1 | 3 |
| S1 rate60 | 36 | 17 | 4 | 3 | 0 | 2 | 1 |
| S2 sink0.3 | 26 | 28 | 4 | 4 | 0 | 1 | 0 |
| S3 sink0.3+rate60 | 27 | 28 | 4 | 3 | 0 | 1 | 0 |
| S4 flare | 7 | 48 | 4 | 4 | 0 | 0 | 0 |
| S5 lean65 | 30 | 18 | 0 | 0 | 8 | 3 | 4 |
| S6 combo | 26 | 33 | 0 | 3 | 0 | 1 | 0 |

**Criterion sensitivity (NOT SCORED — the scored rates above keep the check):** passes if the back-stall check alone were set aside, and what the back-stall-only runs look like otherwise.

| setting | back-stall-only runs | of which safe landings | quad-chutes / aborts in them | max stall load | max load g | 6.5 m/s: scored → without back-stall | ≤ 6.5 m/s: scored → without back-stall | 8 m/s: scored → without back-stall |
|---|---|---|---|---|---|---|---|---|
| base campaign (scored) | 17 | 17 | 0 | 0.92 | 2.06 | 3/15 → 11/15 | 28/48 → 39/48 | 2/15 → 8/15 |
| S1 rate60 | 17 | 17 | 0 | 0.91 | 2.06 | 5/15 → 12/15 | 35/48 → 45/48 | 1/15 → 8/15 |
| S2 sink0.3 | 28 | 28 | 0 | 0.92 | 2.06 | 2/15 → 12/15 | 25/48 → 45/48 | 1/15 → 9/15 |
| S3 sink0.3+rate60 | 28 | 28 | 0 | 0.91 | 2.06 | 4/15 → 13/15 | 27/48 → 46/48 | 0/15 → 9/15 |
| S4 flare | 48 | 48 | 0 | 0.91 | 2.06 | 0/15 → 13/15 | 7/48 → 46/48 | 0/15 → 9/15 |
| S5 lean65 | 18 | 18 | 0 | 0.92 | 2.06 | 4/15 → 11/15 | 29/48 → 39/48 | 1/15 → 9/15 |
| S6 combo | 33 | 33 | 0 | 0.93 | 2.06 | 3/15 → 13/15 | 26/48 → 46/48 | 0/15 → 13/15 |

The back-stall check (max over V ≥ 1.1 V_s of stalled wing fraction × wing share of the weight ≤ 0.25) stands for the hazard of a wing that stalls while it still carries the aircraft at speed: roll-off / wing drop, which a strip model with symmetric stall does not reliably produce. A tailsitter pitch-up passes the wing through the stall by design; whether that is acceptable on the real aircraft is a flight-test question, not one this simulator can settle.

### 2.4 Passes by wind direction: baseline → S1 rate60

| wind m/s | 0° | 45° | 90° | 135° | 180° |
|---|---|---|---|---|---|
| 3 | 2/3 → 3/3 | 3/3 → 3/3 | 2/3 → 3/3 | 2/3 → 3/3 | 3/3 → 3/3 |
| 5 | 3/3 → 3/3 | 1/3 → 2/3 | 1/3 → 2/3 | 3/3 → 3/3 | 2/3 → 2/3 |
| 6.5 | 1/3 → 1/3 | 1/3 → 2/3 | 0/3 → 1/3 | 0/3 → 0/3 | 1/3 → 1/3 |
| 8 | 1/3 → 1/3 | 0/3 → 0/3 | 0/3 → 0/3 | 1/3 → 0/3 | 0/3 → 0/3 |

Paired cells (same wind, direction, seed): 7 pass only with S1 and 1 only unmodified (≤ 6.5 m/s: 7 and 0).

### 2.5 Confirmation on fresh seeds 17 and 23 (not used in the selection)

| setting | calm | 3 m/s | 5 m/s | 6.5 m/s | 8 m/s | ≤ 6.5 m/s total | losses / 42 |
|---|---|---|---|---|---|---|---|
| unmodified tailsitter | 2/2 [34–100 %] | 10/10 [72–100 %] | 3/10 [11–60 %] | 1/10 [2–40 %] | 0/10 [0–28 %] | 16/32 [34–66 %] | 0 |
| S1 rate60 | 2/2 [34–100 %] | 10/10 [72–100 %] | 5/10 [24–76 %] | 2/10 [6–51 %] | 0/10 [0–28 %] | 19/32 [42–74 %] | 0 |

Paired cells (same wind, direction, seed): 3 pass only with S1, 0 pass only unmodified. ≤ 6.5 m/s intervals overlap (not distinguishable at this n).

### 2.6 Energy of S1 rate60 (calm, energy sensors, seed 0) vs the campaign's nominal tailsitter

| flight | nominal Wh (campaign) | S1 Wh | Δ | back-transition Wh nominal → probe | validate.js pass nominal / probe |
|---|---|---|---|---|---|
| basis A: transition-test at design speed | 19.66 | 19.70 | +0.22 % | 0.674 → 0.683 | pass / pass |
| verify reference | 192.80 | 192.84 | +0.02 % | 0.668 → 0.680 | pass / pass |

### 2.7 Exploratory (decided after the selection results): S5 lean65 at 10 and 12 m/s

| wind m/s | setting | passes | climb-aways | losses of aircraft | safe landings | failure classes |
|---|---|---|---|---|---|---|
| 10 | campaign (scored) | 0/15 | 9 | 10 | 5 | climb-away (not finished) 9; back-alt-loss + back-stall 1; other: touchdown-tilt (+back-alt-loss+back-balloon+back-stall) 1; back-balloon + back-stall 4 |
| 10 | S5 lean65 | 0/15 | 7 | 9 | 6 | other: load (+back-stall) 1; back-stall only 1; climb-away (not finished) 7; back-alt-loss + back-stall 1; other: touchdown-tilt (+back-alt-loss+back-balloon+back-stall) 1; back-balloon + back-stall 2; back-alt-loss + back-balloon + back-stall 1; other: touchdown-tilt (+back-balloon+back-stall) 1 |
| 12 | campaign (scored) | 0/15 | 9 | 15 | 0 | climb-away (not finished) 9; other: touchdown-tilt (+back-stall) 2; other: touchdown-tilt (+back-alt-loss+back-balloon+back-stall) 1; loss: ground impact in mode takeoff 3 |
| 12 | S5 lean65 | 0/15 | 7 | 12 | 3 | climb-away (not finished) 7; other: touchdown-tilt+front-balloon (+back-stall) 1; back-alt-loss + back-balloon + back-stall 3; other: touchdown-tilt+load (+back-stall) 1; loss: ground impact in mode takeoff 3 |

### 2.8 Diagnostic telemetry (10 Hz re-flights)

**Back transition** (V_s = 13.78 m/s; "ceiling" = the α ≤ α_stall − 3° pitch ceiling active above 1.05 V_s):

| cell | setting | V/V_s at start | ceiling active s (re-engaged ×) | min V/V_s under ceiling | sink release at s (V/V_s, drop m) | rotors ≥ 0.5 W after release s | max wing α at ≥ 1.1 V_s ° | back alt loss / gain m | stall load | back s |
|---|---|---|---|---|---|---|---|---|---|---|
| 6.5 m/s from 135° s0 | nominal | 1.25 | 2.2 (0) | 1.18 | 2.2 (1.20, 0.91) | 3.0 | 28.8 | 1.54 / 0.57 | 0.87 | 10.0 |
| 6.5 m/s from 135° s0 | S1 | 1.25 | 2.3 (0) | 1.18 | 2.3 (1.20, 0.93) | 0.9 | 36.5 | 1.57 / 0.49 | 0.87 | 10.1 |
| 6.5 m/s from 135° s0 | S4 | 1.25 | 1.1 (0) | 1.18 | 1.1 (1.24, -0.05) | 3.7 | 26.6 | 0.27 / 0.52 | 0.87 | 9.9 |
| 6.5 m/s from 45° s0 | nominal | 1.24 | 6.6 (1) | 1.01 | 6.7 (1.05, 0.85) | 1.5 | 12.2 | 3.38 / 0.55 | 0.11 | 9.0 |
| 6.5 m/s from 45° s0 | S1 | 1.24 | 6.5 (1) | 1.03 | 6.7 (1.05, 0.89) | 0.9 | 12.3 | 2.71 / 0.55 | 0.12 | 8.1 |
| 6.5 m/s from 45° s0 | S4 | 1.24 | 0.0 (0) | — | 0.0 (1.24, 0.00) | — | 28.3 | 0.39 / 0.55 | 0.86 | 3.8 |
| 6.5 m/s from 90° s9 | nominal | 1.33 | 6.1 (0) | 1.08 | 6.1 (1.07, 0.92) | 1.4 | 17.9 | 3.13 / 3.31 | 0.78 | 11.2 |
| 6.5 m/s from 90° s9 | S1 | 1.33 | 6.1 (0) | 1.08 | 6.1 (1.07, 1.01) | 0.9 | 18.0 | 2.51 / 3.31 | 0.79 | 9.7 |
| 6.5 m/s from 90° s9 | S4 | 1.33 | 5.2 (0) | 1.08 | 5.2 (1.08, -0.13) | 0.9 | 25.6 | 0.92 / 3.31 | 0.89 | 8.4 |

**Take-off climb and hover before the front transition** (samples above 10 m; lean cap = control.tiltMaxWindDeg):

| cell | setting | orientation to the wind | take-off complete at s | max alt m | time at the lean cap | wing lift / W | thrust / W | rotor vertical / W | min rotor rpm | climb rate above target m/s |
|---|---|---|---|---|---|---|---|---|---|---|
| 8 m/s from 180° s0 | nominal | back-on | never | 2045 | 97 % (cap 50°) | 0.54 | 0.66 | 0.44 | 2134 | 7.18 |
| 8 m/s from 180° s0 | S5 | back-on | 17.8 | 32 | 2 % (cap 65°) | 0.50 | 0.64 | 0.43 | 1758 | — |
| 10 m/s from 0° s5 | nominal | belly-on | never | 1737 | 100 % (cap 50°) | 0.57 | 0.60 | 0.41 | 2765 | 6.01 |
| 10 m/s from 0° s5 | S5 | belly-on | 17.3 | 36 | 0 % (cap 65°) | 0.48 | 0.65 | 0.45 | 2525 | — |
| 10 m/s from 90° s5 | nominal | edge-on | 17.2 | 48 | 0 % (cap 50°) | 0.04 | 0.85 | 0.75 | 2238 | — |
| 10 m/s from 90° s5 | S5 | edge-on | 17.2 | 48 | 0 % (cap 65°) | 0.04 | 0.85 | 0.75 | 2238 | — |

## 3. Heading approximation from the existing G9 records (no new flights)

G9 hover-gust flights hold a fixed heading (no weathervane during the take-off and the hold). Wind from 0° = onto the nose of tilt-2p2 / quadplane and onto the BELLY of the tailsitter (broadside); 90° = from the side (tailsitter: along the span, edge-on); 180° = from behind (tailsitter: onto its back, broadside). Success = finished, no crash, controller hold error < 2 m; k/n pooled over gusts 0 / 3.5 / 6 m/s and seeds 0 / 5.

| design | wind m/s | from 0° | from 90° | from 180° |
|---|---|---|---|---|
| tilt-2p2 | 0 | 6/6 head | 4/4 cross | 4/4 tail |
| tilt-2p2 | 4 | 6/6 head | 6/6 cross | 6/6 tail |
| tilt-2p2 | 6.5 | 6/6 head | 6/6 cross | 6/6 tail |
| tilt-2p2 | 8 | 6/6 head | 5/6 cross | 6/6 tail |
| tilt-2p2 | 10 | 6/6 head | 0/6 cross | 3/6 tail |
| tilt-2p2 | 12 | 4/6 head | 0/6 cross | 0/6 tail |
| quadplane | 0 | 6/6 head | 4/4 cross | 4/4 tail |
| quadplane | 4 | 6/6 head | 6/6 cross | 6/6 tail |
| quadplane | 6.5 | 6/6 head | 6/6 cross | 6/6 tail |
| quadplane | 8 | 6/6 head | 6/6 cross | 6/6 tail |
| quadplane | 10 | 6/6 head | 6/6 cross | 3/6 tail |
| quadplane | 12 | 6/6 head | 3/6 cross | 1/6 tail |
| tailsitter | 0 | 6/6 belly-on | 4/4 edge-on | 4/4 back-on |
| tailsitter | 4 | 6/6 belly-on | 6/6 edge-on | 6/6 back-on |
| tailsitter | 6.5 | 5/6 belly-on | 6/6 edge-on | 3/6 back-on |
| tailsitter | 8 | 0/6 belly-on | 6/6 edge-on | 0/6 back-on |
| tailsitter | 10 | 0/6 belly-on | 3/6 edge-on | 0/6 back-on |
| tailsitter | 12 | 0/6 belly-on | 2/6 edge-on | 0/6 back-on |

**Hold envelope** (largest wind with ≥ 2/3 of the seeds — 2/2 — holding < 2 m at every wind up to it), per gust amplitude:

| design | pre-declared orientation | gust 0: campaign (all 3 directions) | gust 0: pre-declared orientation | gust 0: best of 3 | gust 3.5: campaign (all 3 directions) | gust 3.5: pre-declared orientation | gust 3.5: best of 3 | gust 6: campaign (all 3 directions) | gust 6: pre-declared orientation | gust 6: best of 3 |
|---|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0° (head) | 8 | 12 | 12 | 8 | 10 | 10 | 6.5 | 10 | 10 |
| quadplane | 0° (head) | 10 | 12 | 12 | 8 | 12 | 12 | 8 | 12 | 12 |
| tailsitter | 90° (edge-on) | 6.5 | 8 | 8 | 4 | 8 | 8 | 4 | 8 | 8 |

APPROXIMATION: this assumes the aircraft can turn to and hold that orientation (a weathervane / heading-optimised hover that this controller does not have in the take-off and hover hold) and that its take-off climb in that orientation behaves like the G9 run flown from that direction. "Best of 3" picks the best direction per cell after the fact (optimistic, n = 2 per cell).

Climb-aways in the campaign records (not finished, no crash, and a take-off / hover phase ending above 60 m): G8 tailsitter-quad: 22, G9 tailsitter-quad: 21.

<!-- probe:generated:end -->

## 4. Interpretation (hand-written from the generated tables above)

### 4.1 Classification

| finding | evidence | class |
|---|---|---|
| **Back-transition altitude loss** (`back-alt-loss`, 8 baseline runs fail only this check, 3–8 m/s) | The α-capped wing sinks until the 1 m sink release (logged in 27 of the 29 finished failing runs at 3–8 m/s, and in 14 of the 27 passing ones); then the 30°/s pitch-up takes 1.4–3.0 s to put half the weight on the rotors. At 60°/s (S1) this is 0.9 s: back altitude loss 3.38 → 2.71 m and 3.13 → 2.51 m in the diagnostic cases, and **alt-loss-only failures 8 → 0**. | **controller tuning**: fixed by an existing parameter |
| **Back-transition stall at speed** (`back-stall`, 17 baseline runs fail only this check; 8 of the 12 failures at 6.5 m/s) | No tested setting reduces it: 17 (S1), 18 (S5), 28 (S2), 28 (S3), 33 (S6), 48 (S4) back-stall-only runs. The capped wing cannot slow below ≈ 1.2 V_s while carrying 1 g, so the pitch-up starts at 1.05–1.24 V_s and the wing stalls while still carrying 0.7–1.0 W (stall load 0.78–0.89 in 7 of the 9 back-transition diagnostic flights, with or without S1; the two exceptions, 45°/0 nominal and S1, released at 1.05 V_s and failed on altitude loss instead). The PX4-style immediate flare (S4) removes the altitude loss (0.27–0.92 m) but fails the stall-at-speed check in 52 of its 59 finished runs (7/48 pass ≤ 6.5 m/s). All back-stall-only runs landed safely, with no quad-chute or abort. | **configuration** (low-C_L,max reflexed flying wing; thrust along the chord, so the rotors lift nothing until the body pitches up) **+ scoring criterion** (the check was written for wing-borne decelerations; a tailsitter's pitch-up stalls the wing by design). With the check set aside (not scored), 6.5 m/s passes would be 11/15 (baseline) and 12/15 (S1). Whether the stall-through is acceptable is a flight-test question (wing drop of a swept wing is not well represented by the strip model). |
| **Balloon** (`back-balloon`; 3 baseline runs ≤ 8 m/s, always together with alt-loss and stall) | The pitch-up at the start of the back transition at 1.31–1.33 V_s zooms the aircraft ≈ 3.3 m before the ceiling bites (6.5 m/s from 90° seed 9: +3.31 m with the nominal, S1 and S4 settings alike, i.e. the tested parameters do not act on it). At higher winds the back-transition balloon grows in a crosswind: up to 16.6 m at 10 m/s and 89.6 m at 12 m/s (campaign runs from 90°). | **controller strategy** (entry pitch-up before the α ceiling; no parameter); the 3 m limit is strict for a tailsitter flare but rarely the deciding check at ≤ 6.5 m/s |
| **Climb-away** (G8: 22 runs, G9: 21 runs; all tailsitter) | Fixed heading with the wing broadside to a head or tail wind, lean pinned at the 50° cap (97–100 % of the climb), wing kite lift 0.54–0.57 W, thrust 0.60–0.66 W (no rotor at idle), climbing 6.0–7.2 m/s on average above the target, to 1,737–2,045 m (diagnostic cases). With the cap at 65° (S5) the 8 m/s climb-aways go 4 → 0 (take-off completes at 17.3–17.8 s in the diagnostic cases), but at 10 m/s 9 → 7 and at 12 m/s 9 → 7 remain; edge-on (wind along the span) the wing lift is 0.04 W and the take-off completes. | **controller strategy** (no weathervane before the first back transition, lean cap, horizontal hold before altitude) acting on a real **configuration** load (≈ 0.5 W of kite lift on a broadside wing) — partly fixable by a parameter at 8 m/s; at 10–12 m/s it needs a heading strategy (code change, untested here) |

### 4.2 How much is tuning?

- **Transition mission at ≤ 6.5 m/s:** the best existing-parameter setting (S1, `tailsitterBackRate` 60°/s) moves the
  tailsitter from 28/48 to 35/48 passes on the campaign seeds (6.5 m/s: 3/15 → 5/15) and from 16/32 to 19/32 on two
  fresh seeds (6.5 m/s: 1/10 → 2/10). Paired cells favour S1 7 : 1 (selection) and 3 : 0 (fresh seeds), so the
  direction is consistent and the mechanism understood, but by the campaign's rate rule (disjoint 95 % Wilson
  intervals) the gain is **not established** at these sample sizes. Pooled over both seed sets the 6.5 m/s rate is
  7/25 (28 %) with S1 vs 4/25 (16 %) unmodified — still far below tilt-2p2 and quadplane (15/15 each in G8).
- **Energy is not traded:** S1 changes the reference-plan energy by +0.02 % (192.80 → 192.84 Wh) and the basis-A flight
  by +0.22 %.
- **What tuning cannot reach** with existing parameters: the back-stall check (the only failed check in 11 of the 20 baseline failures and
  10 of the 13 S1 failures at ≤ 6.5 m/s) and the climb-aways at 10–12 m/s. Both depend on controller strategy (α margin, release logic, flare,
  weathervane) that only code changes could test.
- **Hover hold, heading approximation (section 3):** turned edge-on, the tailsitter's G9 hold envelope would be 8 m/s at
  every gust amplitude instead of 6.5 / 4 / 4. Heading-optimised (head-on) tilt-2p2 and quadplane would reach
  12 / 10 / 10 and 12 / 12 / 12 m/s, so the gap stays 2 grid steps against the quadplane at every gust level and
  1–2 steps against tilt-2p2 (1 step with a 3.5 or 6 m/s gust); the ranking does not change. This is an
  approximation (no aircraft was flown with a weathervane in the take-off and hold).

### 4.3 Not established by this probe

- S1 and S5 were not re-flown in G1 (payload), G7 (temperature / elevation), G10 (turbulence), G11 (mismatch and
  sensors), G12 (rotor failure) or G9 (hover hold); the combination S1 + S5 was not flown (S6 included sink 0.3 m, which
  costs passes at 5 m/s).
- Controller changes that might matter more than any parameter (a latched release at 1.05 V_s, a smaller α margin, a
  rotor-assisted high-α deceleration, a weathervane to edge-on before take-off) were out of scope.
- The selection used 63 runs per setting and the confirmation 42; differences of ± 3 passes are within the noise.

### 4.4 Suggested text for the design-comparison report

An unscored probe (docs/campaign/probe.md) re-flew the tailsitter's G8 cells with six pre-registered settings of
existing tuning parameters. The best one, a faster back-transition pitch-up (60°/s instead of 30°/s), raised the passes
at 6.5 m/s or less from 28/48 to 35/48 (16/32 → 19/32 on fresh seeds) at unchanged energy (+0.02 % on the reference
plan): a consistent but statistically unproven gain that removes the altitude-loss failures and leaves the tailsitter
far below tilt-2p2 and quadplane (6.5 m/s: 7/25 pooled vs 15/15). Most remaining failures fail only the "stall at speed"
check in the back transition; no tested setting avoids it, because the protected reflexed wing cannot carry the aircraft
below ≈ 1.2 V_s and a quick flare stalls it at speed, so this part of the gap depends on the configuration and on how
strictly a stall-through flare is judged, which only flight tests can settle. The climb-aways are a controller-strategy
effect of hovering broadside to the wind: a larger lean limit removes them at 8 m/s but not at 10–12 m/s, and with the
wing turned edge-on the G9 records give the tailsitter an 8 m/s hold envelope instead of 4–6.5 m/s — but heading-optimised
tilt-2p2 and quadplane reach 10–12 m/s, so the ranking holds. None of this was re-run across payload, temperature,
turbulence, mismatch or failure cases.
