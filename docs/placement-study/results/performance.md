# Placement study: performance audit and analysis

> **Simulator results, preliminary (audit F27).** Verdicts are the pre-registered §4.4 rules with the D4 clarifications, as computed in results/verdicts.json; this report audits the data behind them, explains each variant from the model and checks every §3.4 hypothesis. Nothing here re-scores a verdict. The §4.6 composite is **exploratory, not pre-registered**, and never scored.

Sources: docs/placement-study/campaign/results.jsonl (5849 lines, version tag placement-1-9808d15b1863-10d0fb22); results/verdicts.json (generated 2026-12-25T00:56:06.749Z, final campaign); results/gear-sensitivity.json; manufacturability.json and structures.md §12 (rubric and structural read-out, E11 run with the final flown data); the campaign's own trim and analysis tools (src/analysis/trim.js, performance.js, uncertainty.js, authority margins from the P0 runs) for the mechanisms. Companion file: results/hypotheses.md (every §3.4 item).

## 0. Bottom line

- **The data are clean.** 5849 result lines, 0 duplicate keys, 0 error lines, 0 solver or numerical failures, 0 missing cells (5846 expected unique specs; the 3 extra lines are the reference's stage-2 G6 verify plans). Common random numbers hold: 5160 variant/reference pairs, 0 spec mismatches. **Strike exposure is 0 in every clipped primary design** (min flown tilt −15° / −14° / −10° / −28° by design, as clipped), so there is no clip bug. `ref-asbuilt` (−20°, not clipped) spends 1161 s beyond the −16° strike angle in 214 of 233 runs.
- **One invalid data set:** the 32 flown E10 swirl-on runs (sensitivity group S) are non-physical (17 runs over 10 g, peaks 3947 g at the physics step, attitude to 109° in calm flights). The flown swirl sensitivity is not usable; the trim-level swirl result stands. The cause is under investigation by the lead; this report does not diagnose it (§1.5, proposal P1).
- **Energy.** Better: `short-pods` hover −5.27 % (all of it from the 18x11 prop; the placement's own x-shift part is a tie, F1) and `swap-pusher` hover −4.12 % (−2.57 pt from 0.145 kg less mass, −1.48 pt from less download). Small better: `underslung-lift` hover −1.02 % (fragile: 0.02 pt over the 1 % floor). Worse: `collective-shaft` (+4.9 % mission, +9.7 % hover) and `wingtip-tilt` (+3.4 % mission, +7.4 % hover). Small worse: `low-boom` on all four energy rows (+1.7…1.9 %), `canted-lift` hover +1.1 %. The rest tie. `swap-pusher`'s cruise and mission savings (−1.8 / −2.0 %) are ties: the 90 % interval includes 0, and a 3 % installed pusher-wake loss alone erases them.
- **Flight.** Every G8 / G9 envelope and G12 rate is a tie. `swap-pusher`'s G14 safe rate (34/45 vs 44/45) is "not established (model domain)"; 9 of its 11 G14 failures are load exceedances (2.5–2.9 g) with a safe landing. It is also the only variant with a decided secondary difference: calm back-transition altitude loss **worse** (0.586 vs 0.319 m), which the clip-0 sensitivity attributes to using back-tilt on the rear pair. It has 2.8× as many load-flagged runs (|n| > 2.5 g) as the reference (59 vs 21; G9 18 vs 4, G14 10 vs 1).
- **Requirements:** `wingtip-tilt` and `collective-shaft` newly fail SKY3-009a (hover T/W ≥ 1.8: 1.741 and 1.778 vs 1.829), so both are **disqualifying unless fixed**. No other variant moves a requirement to fail.
- **Hypotheses (§3.4, 56 items):** 43 confirmed, 11 refuted, 2 inconclusive (results/hypotheses.md). Refuted selection claims: `swap-pusher` cruise / mission small better (SW-1, interval includes 0), `long-front-arm` balanced T/W better (LA-1, tie), and three manufacturability claims (SW-7, TB-3, CS-6).
- **§4.6 composite rule: met** (exploratory, never scored). Qualifying atoms are `swap-pusher`, `underslung-lift` and (literal reading) `short-pods`; `swap-pusher` + the underslung front lift pair is compatible under every reading. Flown on fresh seeds [1, 6, 11] with a fresh-seed reference and their own paired uncertainty run: `cx-swap-under` hover −4.65 % [−5.85, −3.32], mission −2.10 % [−1.97, +1.84], Wh/km −1.83 % [−1.57, +2.72]; `cx-short-under` hover −6.17 % [−9.22, −3.08], mission +0.68 %, Wh/km +1.46 %. Energy is the atoms summed (the underslung pair adds 0.5–0.9 pt of hover saving and nothing else); every flight primary row ties; both lose most of the reference's motor-failure recoveries (pooled G12 safe 5/96 vs 25/96 and 3/96 vs 25/96), a deficit inherited from `swap-pusher` and `short-pods` (§8).
- **Gear drag:** no verdict class changes at 0.005 m² (bare legs); at 0.0121 m² (drawn legs, unfaired) two `wingtip-tilt` classes soften by one step (§9).

## 1. Sanity audit (before any conclusion)

### 1.1 Coverage, duplicates and errors

| group | ref | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft | sensitivity designs |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P0 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | — |
| G1 | 16 | 16 | 16 | 16 | 16 | 16 | 16 | 16 | 16 | 16 | 16 | — |
| G2 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | — |
| G5 | 13 | 13 | 13 | 13 | 13 | 13 | 13 | 13 | 13 | 13 | 13 | — |
| G6 | 11 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | — |
| G7 | 40 | 40 | 40 | 40 | 40 | 40 | 40 | 40 | 40 | 40 | 40 | — |
| G8 | 93 | 93 | 93 | 93 | 93 | 93 | 93 | 93 | 93 | 93 | 93 | — |
| G9 | 104 | 104 | 104 | 104 | 104 | 104 | 104 | 104 | 104 | 104 | 104 | — |
| G10 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | 24 | — |
| G11 | 52 | 52 | 52 | 52 | 52 | 52 | 52 | 52 | 52 | 52 | 52 | — |
| G12 | 96 | 96 | 96 | 96 | 96 | 96 | 96 | 96 | 96 | 96 | 96 | — |
| G14 | 45 | 45 | 45 | 45 | 45 | 45 | 45 | 45 | 45 | 45 | 45 | — |
| S | 5 | 5 | 4 | 4 | 4 | 4 | 4 | 4 | 28 | 4 | 4 | ref-asbuilt 236, outer-wing-tilt 5, wide-booms-cs110 3, short-pods-16x10 3, prop-18x11-x070 3, canted-lift-5 3, canted-lift-8 3, canted-lift-12 3, swap-pusher-b 3 |

Lines 5849: 437 trim + 5412 flown. Duplicate keys 0, error lines 0, missing cells 0 of 5846 expected unique specs. The 3 lines beyond the expansion (G6 ref verify survey, G6 ref verify max-range, G6 ref verify hover-only) are the reference's stage-2 G6 verify plans, whose options depend on the basis results, so a pre-run expansion cannot list them: expected, not an error. In G6 the reference flies the whole mission set (9 verify plans: reference, short-hop, delivery, inspection, survey, dash, go-around, max-range, hover-only) and each variant only the reference plan (D4 item 12), so only the reference plan is paired; 3 of the reference's plans are the stage-2 extra lines. The table counts each group's own run list, so a cell shared between groups (the G8 calm and 6.5 m/s cells, the G6 basis runs) is counted in each. The campaign log reports 0 executor errors. Status counts over all lines: trim 437, invalid-model-domain 2816, pass 1818, operational-limit-violation 104, mission-fail 674; no solver-nonconvergence or numerical-failure status anywhere.

### 1.2 Status counts per design and group (flown runs)

Cell = pass / mission-fail / invalid-model-domain / operational-limit-violation. Every model-domain reason in the data is rotor-VRS (2816 reason entries, the D-G1 flag): G1 transition tests and most G14 fault runs are model-domain for every design alike, which is why those rows are decided with the D4 item 2 "not established" test.

| design | G1 | G2 | G5 | G6 | G7 | G8 | G9 | G10 | G11 | G12 | G14 | S |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 7/0/5/0 | 5/0/13/2 | 25/4/58/0 | 65/9/30/0 | 4/0/20/0 | 25/0/24/0 | 16/37/43/0 | 0/5/40/0 | 0/2/2/0 |
| `wingtip-tilt` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 6/1/11/2 | 31/7/49/0 | 63/11/30/0 | 4/0/20/0 | 25/0/24/0 | 16/34/46/0 | 0/8/37/0 | 0/1/3/0 |
| `wide-booms` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 6/0/12/2 | 24/7/56/0 | 64/9/31/0 | 4/1/19/0 | 25/0/24/0 | 16/36/44/0 | 0/3/42/0 | 1/1/1/0 |
| `long-front-arm` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 6/0/12/2 | 29/2/56/0 | 60/9/35/0 | 4/1/19/0 | 25/0/24/0 | 16/32/48/0 | 0/3/42/0 | 0/2/1/0 |
| `short-pods` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 5/0/13/2 | 25/8/54/0 | 60/16/28/0 | 4/1/19/0 | 25/0/24/0 | 16/28/52/0 | 0/4/41/0 | 0/2/1/0 |
| `underslung-lift` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 8/0/11/1 | 24/7/56/0 | 62/11/31/0 | 5/0/19/0 | 25/0/24/0 | 16/36/44/0 | 0/5/40/0 | 2/1/0/0 |
| `canted-lift` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 6/0/12/2 | 20/6/61/0 | 53/12/39/0 | 4/0/20/0 | 25/0/24/0 | 16/34/46/0 | 0/1/44/0 | 1/1/1/0 |
| `low-boom` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 3/0/16/1 | 21/5/61/0 | 67/12/25/0 | 5/0/19/0 | 25/0/24/0 | 16/23/57/0 | 0/4/41/0 | 1/2/0/0 |
| `swap-pusher` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 8/0/10/2 | 22/8/57/0 | 65/23/16/0 | 4/0/20/0 | 24/0/25/0 | 15/39/42/0 | 1/3/41/0 | 18/0/6/0 |
| `tailboom-bars` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 6/1/12/1 | 24/4/59/0 | 61/8/35/0 | 4/0/20/0 | 25/0/24/0 | 16/35/45/0 | 0/6/39/0 | 3/0/0/0 |
| `collective-shaft` | 0/0/9/0 | 9/0/6/0 | 12/0/0/0 | 4/0/0/0 | 7/0/11/2 | 23/8/56/0 | 52/11/41/0 | 3/2/19/0 | 25/0/24/0 | 13/48/35/0 | 0/9/36/0 | 0/1/2/0 |
| ref-asbuilt | — | — | — | — | — | — | — | — | — | — | — | 16/24/108/85 |

**Faults that never fired (excluded by the campaign rule, a fault that never fired measures nothing):** 12 G12 runs, all `long-front-arm` in the 6.5 m/s 90° crosswind on seed 5 (cruise and back failures and the cruise 50 % degrade, every rotor). In each, airplane mode aborted on roll error 3.2 s after entry (fw-abort at 39.0 s) and the aircraft landed safely before the fault (armed 10 s into cruise) fired. Its G12 cruise and back rows therefore have n = 12 instead of 16. The abort itself is a flight event of this design in that crosswind (the G8 envelope still ties).

Operational limits: the G7 battery-voltage floor at −10 °C trips for several designs alike (a design-independent cold-pack limit); every other limit flag is a load exceedance (|n| > 2.5 g). Runs with a load flag, counted whatever their final status (a model-domain flag outranks it in the status column), primary groups: swap-pusher 59, tailboom-bars 29, ref 21, wingtip-tilt 21, wide-booms 21, long-front-arm 30, short-pods 16, underslung-lift 20, canted-lift 19, low-boom 18, collective-shaft 26.

### 1.3 Strike exposure in the flown runs (F7 clip check)

| design | runs with tilt log | min flown tilt ° | runs beyond the strike angle | runs in contact | s beyond strike |
| --- | --- | --- | --- | --- | --- |
| ref | 477 / 477 | -15 | 0 | 0 | 0.0 |
| `wingtip-tilt` | 469 / 469 | -15 | 0 | 0 | 0.0 |
| `wide-booms` | 468 / 468 | -15 | 0 | 0 | 0.0 |
| `long-front-arm` | 468 / 468 | -15 | 0 | 0 | 0.0 |
| `short-pods` | 468 / 468 | -14 | 0 | 0 | 0.0 |
| `underslung-lift` | 468 / 468 | -15 | 0 | 0 | 0.0 |
| `canted-lift` | 468 / 468 | -15 | 0 | 0 | 0.0 |
| `low-boom` | 468 / 468 | -28 | 0 | 0 | 0.0 |
| `swap-pusher` | 489 / 489 | -10 | 0 | 0 | 0.0 |
| `tailboom-bars` | 468 / 468 | -15 | 0 | 0 | 0.0 |
| `collective-shaft` | 468 / 468 | -15 | 0 | 0 | 0.0 |
| ref-asbuilt | 233 / 233 | -20 | 214 | 213 | 1160.9 |

Run counts are every flown run of the design, group S included (swirl-on, pusher-wake and clip-0 sensitivity runs); the primary groups alone are 473 reference runs and 465 per variant (verdicts.md, requirements table), with the same zero counts and the same minimum tilts.

**0 in every clipped primary design:** no clip bug, nothing to report or re-fly. `ref-asbuilt` (as-built −20° back-tilt, sensitivity only) is beyond the strike angle in 214 runs (G8 93, G9 86, G12 31, G6 4); §5.1.

### 1.4 Common random numbers

5160 variant/reference run pairs checked field by field (environment, seed, mission, sensors, max time, variant, faults): 0 mismatches. The only pair-set differences are in G6, where the reference flies 8 more mission plans than any variant (5 in the expansion, 3 stage-2 lines; no variant counterpart, never paired). Seeds as flown match D4 item 12: G1 [0, 5, 9], G2 [0, 5, 9], G5 [0, 5, 9], G6 [0], G7 [0, 5], G8 [0, 5, 9], G9 [0, 5], G10 [0, 5, 9], G11 [0, 5, 9], G12 [0, 5], G14 [0, 5, 9]. Wind / gust and navigation errors use their own seeded streams, so they are exactly common; sensor noise draws from a shared stream whose consumption depends on the run length, so it is common only approximately once two runs diverge (a known property of the executor, not a defect; it is the same for every pair).

### 1.5 Physically implausible values

- Primary runs: 0 non-finite values, 0 negative or implausible energies, no run over 10 g. Two recovered attitude excursions beyond 90° (G9 wide-booms hover 10 m/s + gust 3.5 from 180° s5: 159° safe landing; G10 swap-pusher turbulence severe from 90° s5: 97° safe landing): real controller recoveries in severe conditions, kept. Counting the runs that ended in loss of aircraft, 29 primary runs exceed 90°: the other 27 are the crash itself (25 G12 motor-failure runs, 1 G8 `short-pods` 12 m/s from 180° seed 5 at 173°, 1 G14 `wingtip-tilt` back tilt jam seed 9 at 102°), not an implausible value.
- **Swirl-on runs (E10 model form, group S): not usable.** 32 runs (G5 15 / 17 / 22 m/s for the reference and every tractor variant, i.e. all designs but `swap-pusher`, and the G6 reference plan for ref and `wingtip-tilt`, seed 0), every one calm and fault-free: only 8 pass, against 32 of 32 for the same cells with swirl off; 17 exceed 10 g (16 at the physics step; 1, `short-pods` G5 17 m/s, only at the control rate: 44.7 g there, 7.5 g at the step), the peak is 3947 g (556 g at the control rate) and attitude reaches 109°. Outcomes: safe landing/mission-fail 13, safe landing/invalid-model-domain 10, safe landing/pass 8, loss of aircraft/invalid-model-domain 1. The flown hinge moments of the same runs (per-run peaks up to 3679 N·m, structures.md §8) show the same. The trim-level swirl estimate of the same model form is well-behaved (§5.2). **Cause: under investigation by the lead** (a separate diagnosis of the E10 implementation); this audit records the data-validity finding only and does not root-cause it. **Consequence:** the flown swirl-on cells of verdicts.json are null where the run failed, and where a value exists it comes from the passing subset of a non-physical run set, so it is not a sensitivity either; only the trim-level swirl result is usable (§5.2). Proposal P1 (§12).
- Load flags (|n| > 2.5 g; runs counted whatever their final status) are concentrated in `swap-pusher` (G1 2, G8 13, G9 18, G10 9, G11 3, G12 4, G14 10; ref G8 6, G9 4, G10 7, G12 3, G14 1). The G9 head-wind case shows the mechanism (§7.8): hover 10 m/s + gust 0 from 0° s0 2.76 g; hover 10 m/s + gust 3.5 from 0° s0 2.76 g; hover 10 m/s + gust 3.5 from 180° s0 2.79 g; hover 10 m/s + gust 6 from 0° s0 2.77 g. results/flown-loads.md §2 (another product of this study) gives the same picture from the full basis: `swap-pusher` 99.9th-percentile load factor 5.67 g vs 3.40 g for the reference.

### 1.6 Reference against the updated three-design campaign

The placement reference was matched cell by cell to the tilt-2p2 runs of docs/campaign-updated/results.jsonl (same group, scenario, environment, seed): 467 cells (35 trim, 432 flown).

| quantity | cells | mean Δ % | range % | explanation |
| --- | --- | --- | --- | --- |
| MTOW, T/W, balanced T/W, static margin | 32 | 0.00 | 0.00 | identical mass model and geometry |
| hover power (trim) | 34 | +2.89 | +2.84 … +2.92 | E1 boom download segment (boomDragSegment 0.05) in the study base; the three-design campaign had no boom download |
| cruise power (trim) | 32 | −0.15 | −0.16 … −0.13 | same E1 segmentation of the boom drag |
| reference-mission energy (trim) | 32 | +0.22 | +0.13 … +0.27 | hover share of the mission × +2.9 % |
| endurance (trim) | 32 | −1.61 | −7.56 … −0.45 | hover reserve priced at the higher hover power; largest where the reserve is a big share (cold / hot packs) |
| stall speed | 34 | −0.19 | −0.57 … +0.53 | trim tolerance |
| flown total energy | 371 | +2.91 | −13.06 … +25.52 | hover share × +2.9 % on average; the spread is trajectory divergence in gusty and failure runs (chaotic, not a bias) |

Status agreement 405 / 432, outcome agreement 421 / 432; pass counts per group agree within 2 runs (G9 65 vs 63, G7 mission 18 vs 17, G12 mission 31 vs 30). The three-design tilt-2p2 already flew with a −15° minimum tilt and 0 strike exposure, so the F7 clip is not a difference. **The reference reproduces the earlier campaign up to the documented E1 change.**

## 2. Primary verdicts

Energy rows: flown Δ (variant − reference over the paired seeds, % of the reference) with the paired 90 % interval (uncertainty LHS, D4) and the class; hover power and endurance are P0 trim values (§4.4). Reference: mission 188.40 Wh (G6 reference plan, seed 0), endurance 65.34 min, cruise 3.635 Wh/km (G5 17 m/s, seeds 0/5/9), hover 1149.7 W. Bold = a class other than tie.

| variant | mission energy Δ % [90 %] → class | endurance Δ % [90 %] → class | cruise Wh/km Δ % [90 %] → class | hover power Δ % [90 %] → class |
| --- | --- | --- | --- | --- |
| `wingtip-tilt` | +3.37 [+0.74, +9.51] → **worse** | −4.94 [−11.62, −2.02] → **worse** | +2.92 [+0.05, +9.51] → **small worse** | +7.39 [+5.98, +10.17] → **worse** |
| `wide-booms` | +0.16 [+0.04, +0.27] → tie | −0.29 [−0.46, −0.14] → tie | +0.11 [−0.02, +0.20] → tie | +0.69 [+0.48, +0.90] → tie |
| `long-front-arm` | +0.31 [+0.18, +0.43] → tie | −0.43 [−0.63, −0.24] → tie | +0.29 [+0.16, +0.41] → tie | +0.47 [+0.05, +0.88] → tie |
| `short-pods` | +0.73 [−5.26, +6.39] → tie | +0.01 [−6.24, +7.37] → tie | +1.45 [−5.34, +7.98] → tie | −5.27 [−8.21, −2.33] → **better** |
| `underslung-lift` | −0.08 [−0.13, −0.01] → tie | +0.25 [+0.12, +0.43] → tie | +0.03 [+0.02, +0.06] → tie | −1.02 [−1.56, −0.61] → **small better** |
| `canted-lift` | +0.16 [+0.10, +0.16] → tie | −0.33 [−0.45, −0.25] → tie | −0.00 [+0.00, +0.00] → tie | +1.13 [+0.92, +1.37] → **small worse** |
| `low-boom` | +1.76 [+1.12, +3.29] → **small worse** | −2.24 [−3.93, −1.57] → **small worse** | +1.69 [+1.03, +3.44] → **small worse** | +1.87 [+1.58, +2.33] → **small worse** |
| `swap-pusher` | −2.00 [−1.91, +1.95] → tie | +3.16 [−1.56, +3.00] → tie | −1.83 [−1.55, +2.72] → tie | −4.12 [−5.07, −2.93] → **better** |
| `tailboom-bars` | −0.00 [−0.11, +0.20] → tie | +0.12 [−0.19, +0.32] → tie | +0.10 [+0.01, +0.26] → tie | −0.76 [−1.29, −0.09] → tie |
| `collective-shaft` | +4.91 [+3.58, +8.08] → **worse** | −6.86 [−11.17, −5.14] → **worse** | +4.30 [+2.96, +7.60] → **worse** | +9.70 [+8.07, +14.08] → **worse** |

| variant | G8 wind envelope | G9 hold envelope | G12 hover motor-out safe | G12 cruise motor-out safe | G14 servo-fault safe | scorecard (9 rows) |
| --- | --- | --- | --- | --- | --- | --- |
| `wingtip-tilt` | 8 vs 8 m/s → tie | 8 vs 6.5 m/s → tie | 0/16 vs 1/16 → tie | 6/16 vs 5/16 → tie | 38/45 vs 44/45 → tie | 3 worse, 1 small worse, 5 tie |
| `wide-booms` | 10 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 0/16 vs 1/16 → tie | 6/16 vs 5/16 → tie | 41/45 vs 44/45 → tie | 9 tie |
| `long-front-arm` | 10 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 6/16 vs 1/16 → tie | 2/12 vs 5/16 → tie | 42/45 vs 44/45 → tie | 9 tie |
| `short-pods` | 8 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 0/16 vs 1/16 → tie | 0/16 vs 5/16 → tie | 45/45 vs 44/45 → tie | 8 tie, 1 better |
| `underslung-lift` | 8 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 1/16 vs 1/16 → tie | 5/16 vs 5/16 → tie | 44/45 vs 44/45 → tie | 8 tie, 1 small better |
| `canted-lift` | 8 vs 8 m/s → tie | 8 vs 6.5 m/s → tie | 0/16 vs 1/16 → tie | 0/16 vs 5/16 → tie | 44/45 vs 44/45 → tie | 8 tie, 1 small worse |
| `low-boom` | 8 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 2/16 vs 1/16 → tie | 7/16 vs 5/16 → tie | 45/45 vs 44/45 → tie | 4 small worse, 5 tie |
| `swap-pusher` | 10 vs 8 m/s → tie | 8 vs 6.5 m/s → tie | 0/16 vs 1/16 → tie | 2/16 vs 5/16 → tie | 34/45 vs 44/45 → **not established (model domain)** | 7 tie, 1 better, 1 not established (model domain) |
| `tailboom-bars` | 8 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 2/16 vs 1/16 → tie | 3/16 vs 5/16 → tie | 44/45 vs 44/45 → tie | 9 tie |
| `collective-shaft` | 10 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 0/16 vs 1/16 → tie | 0/16 vs 5/16 → tie | 37/45 vs 44/45 → tie | 4 worse, 5 tie |

Notes. (a) `short-pods` hover "better" is credited to the 18x11 prop (§2.2 #4, F1): the trim decomposition gives prop −4.85 %, x-shift with the 18x11 −0.44 %, x-shift with the 16x10 +0.21 % (§5.6); the placement's own part is a tie. (b) `canted-lift` Wh/km and `tailboom-bars` mission are ties by the D4 item 2 floor exemption (|Δ| < 1 % with an interval that touches the opposite side); the literal §4.4 text would call them inconclusive (verdicts.md lists both). (c) The flown energy rows carry 0 invalid / limit / domain-flagged runs for every variant. (d) `swap-pusher` G14 is "not established": the Wilson intervals are disjoint (34/45 vs 44/45), but counting the DOMAIN-only runs as failures makes it a tie (D4 item 2), so no direction is claimed. (e) `swap-pusher`'s cruise, mission and endurance intervals sit on one side of the flown Δ ([−1.91, +1.95] around −2.00 %): the uncertainty study's pusher-wake input can only add power, so the base model's no-loss value is at the favourable end of the distribution.

## 3. Secondary rows

Every secondary row of every variant (66 × 10). T = tie, W = worse, NE = not established (model domain: the D-G1 rotor-VRS flag changes the call). No other class occurs.

| group | row | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| G1 | payload 1 kg, transition test | T | T | T | T | T | T | T | T | T | T |
| G1 | payload 1.5 kg, transition test | T | T | T | T | T | T | T | T | T | T |
| G1 | payload 2 kg, transition test | T | T | T | T | T | T | T | T | T | T |
| G2 | empty mass +0 % | T | T | T | T | T | T | T | T | T | T |
| G2 | empty mass +15 % | T | T | T | T | T | T | T | T | T | T |
| G2 | empty mass +30 % | T | T | T | T | T | T | T | T | T | T |
| G5 | 15 m/s, transition test (60 s cruise) calm | T | T | T | T | T | T | T | T | T | T |
| G5 | 17 m/s, transition test (60 s cruise) calm | T | T | T | T | T | T | T | T | T | T |
| G5 | 20 m/s, transition test (60 s cruise) calm | T | T | T | T | T | T | T | T | T | T |
| G5 | 22 m/s, transition test (60 s cruise) calm | T | T | T | T | T | T | T | T | T | T |
| G7 | -10 °C 0 m, transition test | T | T | T | T | T | T | T | T | T | T |
| G7 | 40 °C 0 m, transition test | T | T | T | T | T | T | T | T | T | T |
| G7 | 15 °C 2000 m, transition test | T | T | T | T | T | T | T | T | T | T |
| G7 | 40 °C 2000 m, transition test | T | T | T | T | T | T | T | T | T | T |
| G7 | 40 °C 3000 m, transition test | T | T | T | T | T | T | T | T | T | T |
| G8 | 0 m/s, all directions × seeds | T | T | T | T | T | T | T | T | T | T |
| G8 | 3 m/s, all directions × seeds | T | T | T | T | T | T | T | T | T | T |
| G8 | 5 m/s, all directions × seeds | T | T | T | T | T | T | T | T | T | T |
| G8 | 6.5 m/s, all directions × seeds | T | T | T | T | T | T | T | T | T | T |
| G8 | 8 m/s, all directions × seeds | T | T | T | T | T | T | T | T | T | T |
| G8 | 10 m/s, all directions × seeds | T | T | T | T | T | T | T | T | T | T |
| G8 | 12 m/s, all directions × seeds | T | T | T | T | T | T | T | T | T | T |
| G8 | wind envelope (≥ 2/3 from every direction) | T | T | T | T | T | T | T | T | T | T |
| G8 | 6.5 m/s: worst transition altitude loss | NE | NE | NE | NE | NE | NE | NE | NE | NE | NE |
| G8 | 10 m/s: worst transition altitude loss | T | T | T | T | T | T | T | T | T | T |
| G8 | 6.5 m/s: worst touchdown speed (SKY3-020) | NE | NE | NE | NE | NE | NE | NE | NE | NE | NE |
| G8 | calm: back-transition altitude loss | T | T | T | T | T | T | T | **W** | T | T |
| G8 | calm: back-transition time | T | T | T | T | T | T | T | T | T | T |
| G8 | 6.5 m/s: back-transition altitude loss | NE | NE | NE | NE | NE | NE | NE | NE | NE | NE |
| G8 | 6.5 m/s: back-transition time | NE | NE | NE | NE | NE | NE | NE | NE | NE | NE |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | T | T | T | T | T | T | T | T | T | T |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | T | T | T | T | T | T | T | T | T | T |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | T | T | T | T | T | T | T | T | T | T |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded) | T | T | T | T | T | T | T | T | T | T |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded) | T | T | T | T | T | T | T | T | T | T |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded) | T | T | T | T | T | T | T | T | T | T |
| G9 | hold < 2 m (controller), all conditions | T | T | T | T | T | T | T | T | T | T |
| G10 | turbulence none | T | T | T | T | T | T | T | T | T | T |
| G10 | turbulence none: worst transition altitude loss | T | T | T | T | T | T | T | T | T | T |
| G10 | turbulence light | T | T | T | T | T | T | T | T | T | T |
| G10 | turbulence light: worst transition altitude loss | NE | NE | NE | NE | NE | NE | NE | NE | NE | NE |
| G10 | turbulence moderate | T | T | T | T | T | T | T | T | T | T |
| G10 | turbulence moderate: worst transition altitude loss | NE | NE | NE | NE | NE | NE | NE | NE | NE | NE |
| G10 | turbulence severe | T | T | T | T | T | T | T | T | T | T |
| G10 | turbulence severe: worst transition altitude loss | NE | NE | NE | NE | NE | NE | NE | NE | NE | NE |
| G11 | plant mass+15% | T | T | T | T | T | T | T | T | T | T |
| G11 | plant thrust−8% | T | T | T | T | T | T | T | T | T | T |
| G11 | plant CG 3 cm fwd | T | T | T | T | T | T | T | T | T | T |
| G11 | plant CG 3 cm aft | T | T | T | T | T | T | T | T | T | T |
| G11 | plant inertia+20% | T | T | T | T | T | T | T | T | T | T |
| G11 | plant inertia−20% | T | T | T | T | T | T | T | T | T | T |
| G11 | all plant perturbations pooled | T | T | T | T | T | T | T | T | T | T |
| G11 | sensors ideal | T | T | T | T | T | T | T | T | T | T |
| G11 | sensors realistic | T | T | T | T | T | T | T | T | T | T |
| G11 | sensors degraded | T | T | T | T | T | T | T | T | T | T |
| G12 | fail hover: every rotor × env × seeds | T | T | T | T | T | T | T | T | T | T |
| G12 | fail front: every rotor × env × seeds | T | T | T | T | T | T | T | T | T | T |
| G12 | fail cruise: every rotor × env × seeds | T | T | T | T | T | T | T | T | T | T |
| G12 | fail back: every rotor × env × seeds | T | T | T | T | T | T | T | T | T | T |
| G12 | degrade 50% hover: every rotor × env × seeds | T | T | T | T | T | T | T | T | T | T |
| G12 | degrade 50% cruise: every rotor × env × seeds | T | T | T | T | T | T | T | T | T | T |
| G12 | motor failure, all phases pooled | T | T | T | NE | T | NE | T | NE | T | NE |
| G14 | all placement G14 cases pooled | T | T | T | T | T | T | T | NE | T | T |
| G14 | surface cases | T | T | T | T | T | T | T | T | T | T |
| G14 | tilt-jam cases | NE | T | T | T | T | T | T | T | T | NE |
| G14 | tilt-slow cases | T | T | T | T | T | T | T | T | T | T |

**The one decided difference:** `swap-pusher` G8 calm back-transition altitude loss, **worse** (0.586 vs 0.319 (46 % worse; spreads [0.477, 0.726] vs [0.224, 0.475] disjoint)). The clip-0 sensitivity (rear pair limited to 0°, no back-tilt) lowers it by 0.27 m in calm air, i.e. to the reference's level, at +0.68 s back-transition time: the extra loss comes from using back-tilt on the rear (pusher) pair.

**Always not established (every variant):** the four G8 6.5 m/s continuous rows (worst transition altitude loss, worst touchdown speed, back-transition altitude loss and time) and the three G10 light / moderate / severe worst-altitude-loss rows. In these cells the reference itself has rotor-VRS-flagged runs, so counting them as failures changes every comparison: the model cannot decide them (PLAN §7.1 limit: no rotor–rotor or descent-wake physics beyond the VRS flag).

Further not-established rows (variant-specific):

| variant | row | variant vs reference | reason |
| --- | --- | --- | --- |
| `wingtip-tilt` | G14 tilt-jam cases | 6/12 vs 12/12 | 6/12 vs 12/12: Wilson [25 %, 75 %] vs [76 %, 100 %] disjoint; DOMAIN-only runs as failures → tie |
| `short-pods` | G12 motor failure, all phases pooled | 1/64 vs 15/64 | 1/64 vs 15/64: Wilson [0 %, 8 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| `canted-lift` | G12 motor failure, all phases pooled | 0/64 vs 15/64 | 0/64 vs 15/64: Wilson [0 %, 6 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| `swap-pusher` | G12 motor failure, all phases pooled | 3/64 vs 15/64 | 3/64 vs 15/64: Wilson [2 %, 13 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| `swap-pusher` | G14 all placement G14 cases pooled | 34/45 vs 44/45 | 34/45 vs 44/45: Wilson [61 %, 86 %] vs [88 %, 100 %] disjoint; DOMAIN-only runs as failures → tie |
| `collective-shaft` | G12 motor failure, all phases pooled | 0/64 vs 15/64 | 0/64 vs 15/64: Wilson [0 %, 6 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| `collective-shaft` | G14 tilt-jam cases | 6/12 vs 12/12 | 6/12 vs 12/12: Wilson [25 %, 75 %] vs [76 %, 100 %] disjoint; DOMAIN-only runs as failures → tie |

The pooled G12 complete-motor-failure row separates four designs from the reference (`short-pods` 1/64, `canted-lift` 0/64, `swap-pusher` 3/64, `collective-shaft` 0/64 vs 15/64, Wilson disjoint), but no single phase does (n = 16 each), and counting the rotor-VRS-flagged runs as failures closes the gap: the direction is suggestive only. With four rotors and no spare, a complete motor failure is survived only where the remaining three can still trim: the reference's 15 survivals are all tilt-rotor failures (15 of its 32 tilt-rotor failures, 0 of its 32 lift-rotor failures; by phase hover 1, front 4, cruise 5, back 5 of 16), and the four separated designs keep 0–3 of them (mechanism for `swap-pusher` and `short-pods`: §8).

Extra rows (reported, not in the 9-row scorecard): T/W, moment-balanced T/W at the design point and at the worst corner, G12 cruise front-motor-out and G14 transition-phase tilt jams.

| variant | T/W (ref 1.829) | balanced T/W | balanced T/W, worst corner | G12 cruise front motor-out | G14 transition tilt jam |
| --- | --- | --- | --- | --- | --- |
| `wingtip-tilt` | 1.741 (−4.79 % [−6.08, −3.94]) → **worse** | 1.623 (−4.82 % [−6.72, −3.62]) → **worse** | 1.313 (−4.82 % [−6.72, −3.62]) → **worse** | 0/8 vs 5/8 → tie | 3/6 vs 6/6 → tie |
| `wide-booms` | 1.820 (−0.47 % [−0.62, −0.33]) → tie | 1.697 (−0.48 % [−0.60, −0.35]) → tie | 1.373 (−0.48 % [−0.60, −0.35]) → tie | 6/8 vs 5/8 → tie | 6/6 vs 6/6 → tie |
| `long-front-arm` | 1.815 (−0.77 % [−0.87, −0.67]) → tie | 1.806 (+5.88 % [−0.52, +7.33]) → tie | 1.461 (+5.88 % [−0.52, +7.33]) → tie | 2/6 vs 5/8 → tie | 6/6 vs 6/6 → tie |
| `short-pods` | 1.992 (+8.92 % [+5.89, +10.28]) → **better** | 1.925 (+12.91 % [+6.24, +18.78]) → **better** | 1.479 (+7.18 % [+3.00, +15.20]) → **better** | 0/8 vs 5/8 → tie | 6/6 vs 6/6 → tie |
| `underslung-lift` | 1.829 (+0.00 % [+0.00, +0.00]) → tie | 1.705 (+0.00 % [+0.00, +0.00]) → tie | 1.380 (+0.00 % [+0.00, +0.00]) → tie | 5/8 vs 5/8 → tie | 6/6 vs 6/6 → tie |
| `canted-lift` | 1.829 (+0.00 % [+0.00, +0.00]) → tie | 1.705 (−0.00 % [−0.00, +0.00]) → tie | 1.380 (−0.00 % [−0.00, +0.00]) → tie | 0/8 vs 5/8 → tie | 6/6 vs 6/6 → tie |
| `low-boom` | 1.807 (−1.18 % [−1.47, −0.99]) → **small worse** | 1.685 (−1.18 % [−1.62, −0.92]) → **small worse** | 1.363 (−1.18 % [−1.62, −0.92]) → **small worse** | 7/8 vs 5/8 → tie | 6/6 vs 6/6 → tie |
| `swap-pusher` | 1.862 (+1.81 % [+1.32, +2.13]) → **small better** | 1.760 (+3.23 % [−2.11, +8.41]) → tie | 1.424 (+3.23 % [−2.11, +8.41]) → tie | 2/8 vs 5/8 → tie | 3/6 vs 6/6 → tie |
| `tailboom-bars` | 1.828 (−0.01 % [−0.44, +0.26]) → tie | 1.705 (−0.01 % [−0.18, +0.19]) → tie | 1.379 (−0.01 % [−0.18, +0.19]) → tie | 3/8 vs 5/8 → tie | 6/6 vs 6/6 → tie |
| `collective-shaft` | 1.778 (−2.75 % [−3.79, −2.04]) → **small worse** | 1.649 (−3.30 % [−5.82, −1.65]) → **worse** | 1.334 (−3.30 % [−5.82, −1.65]) → **worse** | 0/8 vs 5/8 → tie | 3/6 vs 6/6 → tie |

## 4. Requirement flags

| variant | status | new fails | variant warnings | T/W (SKY3-009a needs ≥ 1.8) |
| --- | --- | --- | --- | --- |
| `wingtip-tilt` | **disqualifying unless fixed** | SKY3-009a | SKY3-008 | 1.741 |
| `wide-booms` | no requirement moves to fail | — | SKY3-008, SKY3-009a | 1.820 |
| `long-front-arm` | no requirement moves to fail | — | SKY3-008, SKY3-009a | 1.815 |
| `short-pods` | no requirement moves to fail | — | SKY3-008 | 1.992 |
| `underslung-lift` | no requirement moves to fail | — | SKY3-008, SKY3-009a | 1.829 |
| `canted-lift` | no requirement moves to fail | — | SKY3-008, SKY3-009a | 1.829 |
| `low-boom` | no requirement moves to fail | — | SKY3-008, SKY3-009a | 1.807 |
| `swap-pusher` | no requirement moves to fail | — | SKY3-008, SKY3-009a | 1.862 |
| `tailboom-bars` | no requirement moves to fail | — | SKY3-008, SKY3-009a | 1.828 |
| `collective-shaft` | **disqualifying unless fixed** | SKY3-009a | SKY3-008 | 1.778 |

The reference passes every requirement and warns on SKY3-008 and SKY3-009a. SKY3-009a is the hover collective margin (T/W ≥ 1.8, ≥ 0.8 g): `wingtip-tilt` (+0.41 kg, same motors) and `collective-shaft` (+0.23 kg and the shared-tilt cants) drop below it. `short-pods` clears the SKY3-009a warning the reference carries: the 18x11 front props raise T/W to 1.992.

## 5. Sensitivities (reported separately, never scored)

### 5.1 `ref-asbuilt` and the strike finding

| quantity | ref (clipped −15°) | ref-asbuilt (−20°) |
| --- | --- | --- |
| G8 wind envelope (strike counted as a failure) | 8 m/s | none (fails at every wind) |
| G8 wind envelope, strike not counted | 8 m/s | 8 m/s |
| G9 hold envelope | 6.5 m/s | 0 m/s |
| G12 motor failure, hover | 1/16 | 0/16 |
| G12 50 % degrade, hover | 15/16 | 1/16 |
| G6 reference-plan energy | 188.40 Wh | 188.39 Wh |
| runs beyond the −16° strike angle / in contact | 0 / 0 of 473 | 214 / 213 of 233 |
| time beyond strike / contact | 0 s | 1161 s / 897 s |

The as-built −20° back-tilt puts the front props into the booms in 92 % of the flown runs (every G8 back transition). The energy is unchanged, so the F7 clip costs nothing in energy; without the clip the hover-hold and 50 %-degrade results collapse because the controller uses the full back-tilt and the props strike. That collapse is the strike count itself, not lost aircraft: all 18 G9 runs at 4 m/s and all 16 hover 50 %-degrade runs land safely, and they fail on the prop-strike limit (alone in the G9 runs; 15 of the 16 degrade runs carry it); the hover motor failures are lost in both designs (0/16 vs 1/16). The flown flights treat contact as a logged event, not as damage: every as-built number other than the strike count is optimistic.

### 5.2 E10 slipstream swirl

| design | own swirl effect on cruise power % | Δ cruise vs ref, swirl off % | Δ cruise vs ref, swirl on in both % | shrink pt | flown G5 / G6 swirl-on |
| --- | --- | --- | --- | --- | --- |
| ref | −1.83 | +0.00 | +0.00 | — | not usable (§1.5) |
| `wingtip-tilt` | −3.79 | +2.92 | +0.86 | +2.06 | not usable (§1.5) |
| `outer-wing-tilt` | −1.61 | +2.67 | +2.90 | −0.23 | not flown |
| `wide-booms` | −2.09 | +0.10 | −0.16 | +0.26 | not usable (§1.5) |

Trim level: the tip props of `wingtip-tilt` recover 3.79 % of cruise power from swirl against 1.83 % for the boom props, so the cruise penalty shrinks from +2.92 % to +0.86 % (WT-1 aero claim: ≥ 1.5 pt, met at trim level). `outer-wing-tilt` (pods at y 1.05 m, disc inside the tip) gains nothing (+2.67 → +2.90 %). The model-form caveat of PLAN §7.1 applies (a lifting-line swirl estimate, no wake ingestion), and there is no valid flown check.

### 5.3 Pusher wake (`swap-pusher`)

| installed pusher loss L | cruise power W | Δ vs L = 0 % | Δ vs ref % | mission energy Wh | endurance min |
| --- | --- | --- | --- | --- | --- |
| 0 % | 218.1 | +0.00 | −1.83 | 184.3 | 67.41 |
| 3 % | 223.2 | +2.35 | +0.47 | 188.2 | 65.83 |
| 6 % | 228.7 | +4.85 | +2.93 | 192.3 | 64.23 |

Flown (6 % loss, the only level flown: G5 15 / 17 / 20 / 22 m/s on seeds 0 / 5 / 9 and the G6 reference plan, as the campaign plan flies it; PLAN §4.2 names no level): G5 cruise power +5.10 % against the no-loss flights (12 pairs), Wh/km +2.93 % against the reference (3 pairs, matching the 6 % trim row), G6 reference plan +2.23 % against the reference. **A 3 % installed loss, at the low end for a pusher behind a wing and booms, turns the −1.8 % cruise saving into a +0.5 % penalty (trim; 3 % was not flown); 6 % makes it +2.9 % (trim and flown alike).** The base model has no wake ingestion (PLAN §7.1), so `swap-pusher`'s cruise point estimate is an upper bound on its benefit.

### 5.4 Clip-0 (`swap-pusher` rear pair without back-tilt)

| wind | pass primary / clip-0 | back-transition altitude loss Δ m | back-transition time Δ s | back-transition energy Δ Wh | worst touchdown speed Δ m/s |
| --- | --- | --- | --- | --- | --- |
| calm | 3/3 / 3/3 | −0.27 | +0.68 | −0.11 | −0.01 |
| w180 | 3/3 / 3/3 | −0.07 | +0.43 | −0.33 | −0.13 |

Mean paired differences clip-0 − primary over 3 seeds. Without back-tilt the calm altitude loss falls by 0.27 m (the whole excess over the reference) and the transition takes 0.7 s longer.

### 5.5 Trim-only sensitivity designs

| design | of | MTOW kg | hover Δ vs ref % | cruise Δ vs ref % | mission Δ vs ref % | vs its primary: hover / cruise / mission % | balanced T/W | hover yaw fraction | strike-free range ° |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `outer-wing-tilt` | wingtip-tilt | 8.495 | +6.34 | +2.67 | +3.08 | −0.98 / −0.24 / −0.32 | 1.634 | 2.571 | [-15,100] |
| `wide-booms-cs110` | wide-booms | 8.212 | +1.23 | +0.56 | +0.61 | +0.53 / +0.46 / +0.45 | 1.691 | 1.506 | [-15,100] |
| `short-pods-16x10` | short-pods | 8.081 | +0.21 | −0.28 | −0.23 | +5.78 / −1.73 / −0.95 | 1.566 | 1.172 | [-15,100] |
| `prop-18x11-x070` | short-pods | 8.154 | −4.85 | +1.82 | +1.08 | +0.44 / +0.34 / +0.34 | 1.775 | 1.115 | [-14,100] |
| `canted-lift-5` | canted-lift | 8.143 | +0.27 | +0.00 | +0.03 | −0.86 / −0.00 / −0.10 | 1.705 | 0.977 | [-15,100] |
| `canted-lift-8` | canted-lift | 8.143 | +0.71 | +0.00 | +0.08 | −0.42 / −0.00 / −0.05 | 1.705 | 1.072 | [-15,100] |
| `canted-lift-12` | canted-lift | 8.143 | +1.66 | +0.00 | +0.18 | +0.52 / +0.00 / +0.06 | 1.705 | 1.180 | [-15,100] |
| `swap-pusher-b` | swap-pusher | 8.040 | −2.77 | −1.48 | −1.69 | +1.40 / +0.36 / +0.46 | 1.652 | 1.361 | [-10,100] |

- **Cant 5 / 8 / 12°** (`canted-lift` is 10°): hover cost grows as 1 − cos(cant) on the rear pair (+0.27 / +0.71 / +1.66 %), cruise is unchanged (lift rotors stopped), and the hover yaw fraction rises only from 0.977 at 5° through 1.072 at 8° and 1.129 at 10° (`canted-lift`) to 1.180 at 12°, against 1.122 for the reference. With the F7 clip, hover yaw is limited by the tilt-pair's back-tilt range, not by the lift-pair cant (CL-1).
- **wide-booms-cs110** (110 mm boom section): +0.45 % mission against `wide-booms`: the wider boom spacing does not need the heavier section to stay a tie.
- **short-pods-16x10 / prop-18x11-x070** isolate F1: the 18x11 prop alone at the reference position gives hover −4.85 %, cruise +1.82 %; the short pod with the reference prop gives +0.21 / −0.28 %. The prop trades hover for cruise (larger, lower-pitch disc: lower disc loading, lower cruise propulsive efficiency 0.689 vs 0.712).
- **outer-wing-tilt** (pods on the outer wing at y 1.05 m, disc inside the tip): +6.34 % hover, +2.67 % cruise: about 1 pt better than the tip in hover (−0.98 %), only 0.24 pt in cruise, the same mechanism (pod beams and mass).
- **swap-pusher-b** (alternative swap geometry): −2.77 / −1.48 / −1.69 %: the same direction as `swap-pusher`, about 1.3 pt smaller in hover (less mass credit).
- **wingtip-tilt-fin** (WT-5 fix): wingtip-tilt-fin (WT-5 fix, trim only) has no registry entry and was not run (PLAN D2 10.4): WT-5 is reported without it.

### 5.6 F1 decomposition of `short-pods`

| part | hover % | cruise % | mission % |
| --- | --- | --- | --- |
| prop effect (prop-18x11-x070 vs ref) | −4.85 | +1.82 | +1.08 |
| placement effect (short-pods vs prop-18x11-x070) | −0.44 | −0.34 | −0.34 |
| x-shift with the reference prop (short-pods-16x10 vs ref) | +0.21 | −0.28 | −0.23 |

## 6. Hypotheses (§3.4)

56 items: **43 confirmed, 11 refuted, 2 inconclusive.** Rule: a hypothesis is confirmed when its §4.4 class (or, for a value-only item, the measured value) is on the stated side and the stated size bound holds on the measured Δ (D4 item 8); refuted when either fails; inconclusive when a deciding row is not established or not flown. Full evidence rows: results/hypotheses.md.

| id | variant | outcome | size check (D4 item 8) |
| --- | --- | --- | --- |
| WT-1 | `wingtip-tilt` | confirmed | met: both classes on the stated side (+2.92 % small worse, +3.37 % worse; screening +2.6 / +3.1 %) |
| WT-2 | `wingtip-tilt` | confirmed | met (+7.39 % vs +7.4 %) |
| WT-3 | `wingtip-tilt` | confirmed | met (tie is inside "better or tie"; ×2.52 vs ×2.5); yaw acceleration not computed |
| WT-4 | `wingtip-tilt` | confirmed | met |
| WT-5 | `wingtip-tilt` | confirmed | met (tie is inside "worse or tie"; point estimate 0/8 vs 5/8 on the stated side) |
| WT-6 | `wingtip-tilt` | confirmed | met (0.709 g < 0.8 g; below the screening 0.77 g) |
| WT-7 | `wingtip-tilt` | confirmed | met (×2.17; whirl flagged; twist 2.08° also trips the > 2° flag) |
| WT-8 | `wingtip-tilt` | confirmed | met (Δ −17.7) |
| WB-1 | `wide-booms` | confirmed | met (value-only: +34.5 / +11.1 %) |
| WB-2 | `wide-booms` | confirmed | met |
| WB-3 | `wide-booms` | confirmed | met: every |Δ| < 1 % (0.16 / 0.69 / 0.11 %) and every class tie |
| WB-4 | `wide-booms` | confirmed | met |
| WB-5 | `wide-booms` | **refuted** | not met for bending (falls −18 %); torsion rises |
| LA-1 | `long-front-arm` | **refuted** | not met: +5.88 % is on the stated side but the paired interval includes 0, so the rule calls tie |
| LA-2 | `long-front-arm` | confirmed | met |
| LA-3 | `long-front-arm` | confirmed | met |
| LA-4 | `long-front-arm` | confirmed | met (direction; two-sided part reported) |
| LA-5 | `long-front-arm` | confirmed | met (clamp bending +16.0 % vs +16 %; f1 −20.4 % vs −20 %) |
| SP-1 | `short-pods` | confirmed | met (−5.27 % vs −5.0 %; x-shift part |Δ| < 1 % = tie) |
| SP-2 | `short-pods` | **refuted** | not met for cruise: +1.45 % is on the stated side but the paired interval includes 0, so the rule calls tie (D4 item 8) |
| SP-3 | `short-pods` | confirmed | met for both rule rows (+8.9 %, +7.2 %); the SKY3-009a warning is not reproduced |
| SP-4 | `short-pods` | confirmed | two-sided: any decided class is consistent |
| SP-5 | `short-pods` | **inconclusive** | calm rows met (tie); 6.5 m/s rows undecided |
| SP-6 | `short-pods` | confirmed | met |
| SP-7 | `short-pods` | confirmed | met (not worse) |
| UL-1 | `underslung-lift` | confirmed | met (−1.02 % with the interval [−1.56, −0.61] %: small better) |
| UL-2 | `underslung-lift` | confirmed | met |
| UL-3 | `underslung-lift` | confirmed | met |
| CL-1 | `canted-lift` | confirmed | direction met (+0.62 %); the stated size (+11 %) is not reproduced (18× smaller); yaw acceleration not computed |
| CL-2 | `canted-lift` | confirmed | met (+1.13 %, +0.16 %) |
| CL-3 | `canted-lift` | confirmed | met (tie) |
| CL-4 | `canted-lift` | confirmed | met |
| LB-1 | `low-boom` | confirmed | met (13°) |
| LB-2 | `low-boom` | confirmed | met (+1.87 / +1.69 / +1.76 %) |
| LB-3 | `low-boom` | confirmed | met |
| LB-4 | `low-boom` | **refuted** | not met: no whirl or 1P flag |
| LB-5 | `low-boom` | **inconclusive** | calm rows and envelope tie; 6.5 m/s rows undecided |
| LB-6 | `low-boom` | confirmed | met (+0.71, tie) |
| SW-1 | `swap-pusher` | **refuted** | not met: the point values are on the stated side, but every interval includes 0 (tie) |
| SW-2 | `swap-pusher` | **refuted** | not met: −4.12 % is "better", not the stated "small better" |
| SW-3 | `swap-pusher` | confirmed | met (direction; pitch smaller than stated) |
| SW-4 | `swap-pusher` | confirmed | met (+3.24 pt) |
| SW-5 | `swap-pusher` | confirmed | two-sided: decided rows are consistent; one row undecided |
| SW-6 | `swap-pusher` | **refuted** | not met nominally (flag only under a perturbation) |
| SW-7 | `swap-pusher` | **refuted** | not met |
| TB-1 | `tailboom-bars` | confirmed | met (hover −0.76 %, mission −0.00 % tie via the D4 item 2 floor exemption) |
| TB-2 | `tailboom-bars` | confirmed | met |
| TB-3 | `tailboom-bars` | **refuted** | not met |
| TB-4 | `tailboom-bars` | confirmed | met |
| TB-5 | `tailboom-bars` | confirmed | met |
| CS-1 | `collective-shaft` | confirmed | met |
| CS-2 | `collective-shaft` | confirmed | met (+9.70 %, +4.91 %: larger than screened, after the D2 shaft re-size Ø16 × 3) |
| CS-3 | `collective-shaft` | **refuted** | not met: roll unchanged, yaw +37 % (wrong direction) |
| CS-4 | `collective-shaft` | confirmed | met by the rule (tie); the point estimate (3/6 vs 6/6) is on the opposite side |
| CS-5 | `collective-shaft` | confirmed | met |
| CS-6 | `collective-shaft` | **refuted** | not met (worse by 11.7) |

Against the verdict tool's own read-out (verdicts.json; it decides 13 structural / rubric items by deferring to §5 and reads value-only items by direction): **SW-5** (tool inconclusive, here confirmed): the tool reads only the 6.5 m/s back-transition row, which is not established; the calm row is decided (worse) and the envelope ties, and a two-sided item has no direction to refute, so it is confirmed with the calm "worse" reported as a finding (§3). Every other item agrees.

## 7. Mechanisms per variant (why each behaves as it does)

### 7.0 Method

All numbers are from the study's own model (scratch run of src/analysis/trim.js, performance.js and uncertainty.js on the frozen registry; the P0 authority margins of the campaign). Two exact decompositions:

- **Hover** (calm 15 °C trim): rotor power P = P_ideal / FM_el with P_ideal = Σ T_i^1.5 / √(2ρA_i). So ln(P/P_ref) = 1.5 ln(W/W_ref) [**mass**] + 1.5 ln((F_z/W)/ref) [**download** on booms, pods and body; the wing carries none in the model] + 1.5 ln((ΣT/F_z)/ref) [**cant / tilt cosine**] − 0.5 ln(A/A_ref) [**disc area**] + ln(k/k_ref) [**thrust split** across unequal discs, k = P_ideal√A / ΣT^1.5] − ln(FM_el/ref) [**rotor figure of merit**]. Each log term is scaled to % of the reference bus power (avionics 30 W unchanged); the log identity is exact (residual < 0.01 pt).
- **Cruise** (17 m/s trim): bus power = avionics + b·ΣD_kV with b = bus watts per drag watt (propulsive × electrical efficiency). ΔP = Σ_k ΔD_kV·b_ref [**drag items**] + Δb·ΣD_kV [**propulsion chain**], exact.

| design | hover Δ % | mass | download | cant / tilt cosine | disc area | thrust split | rotor FM | mass Δ % | ΣT/W | download % W | disc area m² | front thrust share % | disc loading N/m² |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | 1149.7 W |  |  |  |  |  |  | 8.143 kg | 1.0226 | 2.24 | 0.6648 | 42.0 | 120.1 |
| `wingtip-tilt` | +7.39 | +7.44 | +0.05 | −0.03 | +0.00 | +0.03 | −0.10 | +5.03 | 1.0227 | 2.27 | 0.6648 | 42.1 | 126.2 |
| `wide-booms` | +0.69 | +0.70 | +0.01 | −0.02 | +0.00 | +0.02 | −0.02 | +0.47 | 1.0225 | 2.24 | 0.6648 | 42.0 | 120.7 |
| `long-front-arm` | +0.47 | +1.13 | +0.02 | −0.04 | +0.00 | −0.09 | −0.54 | +0.77 | 1.0225 | 2.25 | 0.6648 | 38.9 | 121.0 |
| `short-pods` | −5.27 | −0.90 | −0.21 | −0.04 | −4.66 | −0.07 | +0.62 | −0.63 | 1.0208 | 2.08 | 0.7337 | 46.0 | 108.2 |
| `underslung-lift` | −1.02 | +0.00 | −1.12 | −0.02 | +0.00 | +0.05 | +0.08 | +0.00 | 1.0146 | 1.45 | 0.6648 | 42.4 | 120.1 |
| `canted-lift` | +1.13 | +0.00 | −0.01 | +1.26 | +0.00 | −0.00 | −0.11 | +0.00 | 1.0314 | 2.23 | 0.6648 | 41.5 | 120.1 |
| `low-boom` | +1.87 | +1.75 | +0.14 | −0.02 | +0.00 | +0.03 | −0.02 | +1.19 | 1.0234 | 2.33 | 0.6648 | 42.1 | 121.5 |
| `swap-pusher` | −4.12 | −2.57 | −1.48 | −0.07 | +0.00 | +0.03 | −0.02 | −1.78 | 1.0116 | 1.18 | 0.6648 | 58.5 | 118.0 |
| `tailboom-bars` | −0.76 | +0.02 | −0.86 | −0.04 | +0.00 | +0.07 | +0.06 | +0.01 | 1.0162 | 1.63 | 0.6648 | 42.3 | 120.1 |
| `collective-shaft` | +9.70 | +4.27 | +2.17 | +3.38 | +0.00 | +0.04 | −0.16 | +2.83 | 1.0603 | 3.69 | 0.6648 | 41.9 | 123.5 |
| `cx-swap-under` (exploratory) | −4.65 | −2.57 | −2.08 | −0.05 | +0.00 | +0.02 | +0.02 | −1.78 | 1.0075 | 0.76 | 0.6648 | 58.3 | 118.0 |
| `cx-short-under` (exploratory) | −6.17 | −0.90 | −1.23 | −0.03 | −4.65 | −0.06 | +0.71 | −0.63 | 1.0135 | 1.35 | 0.7337 | 46.4 | 108.2 |

| design | cruise Δ % | wing lift-dependent | wing profile | booms, pods, stopped rotors | fuselage, gear, misc | tail | cross-shaft fairing | propulsion chain b | b (bus W / drag W) | prop efficiency | wing lift share |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | 222.2 W |  |  |  |  |  |  |  | 1.7088 | 0.7116 | 0.9978 |
| `wingtip-tilt` | +2.92 | +2.84 | −0.52 | +1.17 | +0.18 | −0.05 | +0.00 | −0.70 | 1.6956 | 0.7149 | 0.9899 |
| `wide-booms` | +0.10 | +0.25 | −0.02 | −0.02 | +0.01 | −0.10 | +0.00 | −0.03 | 1.7083 | 0.7117 | 0.9972 |
| `long-front-arm` | +0.28 | +0.34 | +0.02 | −0.03 | +0.02 | +0.01 | +0.00 | −0.07 | 1.7074 | 0.7120 | 0.9963 |
| `short-pods` | +1.48 | −0.22 | −0.15 | −0.12 | +0.00 | +0.05 | +0.00 | +1.90 | 1.7466 | 0.6879 | 0.9980 |
| `underslung-lift` | +0.04 | +0.08 | +0.00 | +0.01 | +0.00 | −0.05 | +0.00 | −0.01 | 1.7086 | 0.7116 | 0.9993 |
| `canted-lift` | +0.00 | +0.00 | +0.00 | −0.01 | +0.00 | +0.01 | +0.00 | +0.00 | 1.7088 | 0.7117 | 0.9979 |
| `low-boom` | +1.70 | +0.62 | +0.04 | +0.06 | +1.41 | −0.04 | +0.00 | −0.41 | 1.7009 | 0.7140 | 0.9975 |
| `swap-pusher` | −1.83 | −0.92 | −0.98 | −0.93 | +0.02 | +0.53 | +0.00 | +0.45 | 1.7180 | 0.7086 | 0.9837 |
| `tailboom-bars` | +0.11 | +0.00 | +0.00 | +0.21 | +0.00 | −0.08 | +0.00 | −0.03 | 1.7083 | 0.7118 | 0.9978 |
| `collective-shaft` | +4.31 | +0.98 | +0.02 | +0.22 | +0.04 | +0.11 | +3.95 | −1.03 | 1.6897 | 0.7174 | 0.9888 |
| `cx-swap-under` (exploratory) | −1.81 | −0.85 | −0.98 | −0.92 | +0.02 | +0.48 | +0.00 | +0.45 | 1.7179 | 0.7086 | 0.9852 |
| `cx-short-under` (exploratory) | +1.52 | −0.13 | −0.15 | −0.11 | +0.00 | +0.01 | +0.00 | +1.89 | 1.7464 | 0.6880 | 0.9995 |

| design | hover roll / pitch / yaw authority Δ % | collective g (floor 0.8) | end-of-conversion pitch-up fraction | cruise motor-out | Ixx / Iyy / Izz kg·m² | static margin % MAC |
| --- | --- | --- | --- | --- | --- | --- |
| ref | 4.417 / 4.369 / 1.122 (fractions) | 0.796 | 0.593 | continue (1.016) | 0.870 / 1.160 / 1.975 | 15.31 |
| `wingtip-tilt` | −6.3 / +2.2 / +152.0 | 0.709 | 1.176 | convert | 2.351 / 1.203 / 3.489 | 15.29 |
| `wide-booms` | +11.1 / +0.1 / +34.5 | 0.788 | 0.845 | continue (1.033) | 1.159 / 1.156 / 2.260 | 18.71 |
| `long-front-arm` | −5.8 / −7.3 / −4.1 | 0.835 | 0.711 | marginal (0.975) | 0.875 / 1.339 / 2.159 | 15.10 |
| `short-pods` | +2.2 / +9.5 / +3.5 | 0.994 | 0.700 | continue (1.043) | 0.866 / 1.023 / 1.833 | 15.10 |
| `underslung-lift` | +3.9 / +0.3 / +1.3 | 0.804 | 0.621 | marginal (0.993) | 0.867 / 1.157 / 1.975 | 15.74 |
| `canted-lift` | +11.3 / +1.1 / +0.6 | 0.793 | 0.594 | continue (1.017) | 0.870 / 1.160 / 1.975 | 15.31 |
| `low-boom` | +1.8 / −0.0 / +15.4 | 0.772 | 0.590 | marginal (0.980) | 0.873 / 1.183 / 2.005 | 15.72 |
| `swap-pusher` | +3.4 / +14.2 / +21.7 | 0.858 | 3.933 | continue (1.010) | 0.824 / 1.005 / 1.780 | 18.55 |
| `tailboom-bars` | +2.4 / +1.8 / +10.2 | 0.801 | 0.583 | continue (1.018) | 0.844 / 1.157 / 1.944 | 15.33 |
| `collective-shaft` | +0.3 / +0.7 / +36.8 | 0.687 | 0.574 | continue (1.024) | 0.863 / 1.338 / 2.144 | 15.37 |

![Hover power decomposition per variant](../figures/performance-hover-mechanism.svg)

![Cruise power decomposition per variant](../figures/performance-cruise-mechanism.svg)

### 7.1 `wingtip-tilt`

**Hover +7.39 % is mass:** +0.410 kg (nacelle beams, wing factor 1.115, +0.125 kg harness) gives +7.44 pt at the same discs; download, cosine and FM are unchanged (< 0.1 pt). **Cruise +2.92 %:** wing lift-dependent drag +2.84 pt (∝ W², +10 % from the mass), pod beams +1.17 pt; a better propulsion chain (b 1.6956: the props work at a higher, more efficient loading) returns −0.70 pt. Swirl recovery at the tip (5.2) would cut the cruise penalty to +0.86 %, conditional on the E10 model. **Flight:** the tip pods give hover yaw ×2.52 (thrust vectoring on a 1.25 m arm) and end-of-conversion pitch-up 1.18 vs 0.59, but roll inertia ×2.70 and a cruise motor-out with no feasible continue trim (verdict 'convert'): G12 cruise front-motor-out 0/8 vs 5/8. A tilt jam on one tip pod leaves a thrust-vector asymmetry on a 1.25 m arm that the lift rotors (0.41 m) must counter (×3.05 lever ratio): G14 tilt-jam 6/12 vs 12/12 (not established). T/W 1.741 < 1.8 fails SKY3-009a. **Confidence:** high for hover and the mass-driven cruise part (mass model and momentum theory); the swirl credit is model-form-limited (PLAN §7.1: no swirl in the base model); the motor-out and jam results follow from the moment arms and are robust in direction.

### 7.2 `wide-booms`

Booms moved outboard, y 0.41 → 0.55 m (net +0.038 kg including +0.044 kg harness): hover +0.69 % is the mass term (+0.70 pt); cruise +0.10 % (wing induced +0.25 pt, tail −0.10 pt). The wider rotor track raises hover roll authority +11.1 % and yaw +34.5 % (more tilt-vectoring arm), at Ixx 1.159 vs 0.870. Static margin 18.71 % (F3 tail re-fit). In flight the extra authority shows as a G8 point envelope of 10 vs 8 m/s, a tie under the one-step rule. **Confidence:** high; nothing here depends on unmodelled physics.

### 7.3 `long-front-arm`

Front tilt pivots 0.10 m further forward (x 0.70 → 0.80 m; +0.063 kg with the longer harness and tube): the CG rule moves the battery aft (x −0.186 → −0.245 m), the front pair's moment arm grows and its hover share falls to 38.9 % (ref 42.0 %), so more of the weight is carried by the larger rear discs: thrust split −0.09 pt and FM −0.54 pt offset the mass +1.13 pt (hover +0.47 %). The same shift raises the moment-balanced T/W +5.88 % in the nominal model, but the paired interval (CG and mass uncertainty) includes 0. Pitch authority −7.3 %, Iyy +15.4 %; the cruise motor-out trim is marginal (0.975). **Confidence:** high for energy; the T/W gain is real in the nominal model but small against the CG uncertainty.

### 7.4 `short-pods`

**Hover −5.27 %: disc area.** The 18x11 front props add 10.4 % disc area (−4.66 pt) and shift the split to the front (46.0 %; split −0.07 pt, FM +0.62 pt); the shorter pods save 0.052 kg (−0.90 pt). The front rotors turn at 3624 rpm vs 4379. **Cruise +1.48 %: the prop.** Drag items fall slightly (−0.22 / −0.15 pt wing) but the larger prop is less efficient at the cruise loading (η 0.688 vs 0.712, rotor loss 48.4 vs 43.5 W): chain +1.90 pt. F1 isolates the two: prop −4.85 % hover / +1.82 % cruise, placement −0.44 / −0.34 %. T/W +8.9 % and the balanced worst corner +7.2 % (better) are also the prop. **Confidence:** the hover gain is momentum theory plus a prop table (moderate: the 18x11 table is a scaled table, which the wide Wh/km interval [−5.3, +8.0] % reflects).

### 7.5 `underslung-lift`

Rear lift motors hang inverted under the boom (hub z −0.06 → +0.10 m, prop below the boom): the boom segments under the rear discs leave the modelled wake, so download (boom and body, 1.78 → 1.16 N) falls from 2.24 % to 1.45 % of W (−1.12 pt): hover −1.02 %. Nothing else changes (same mass, cruise +0.04 %: lift rotors stopped). The interval [−1.56, −0.61] % straddles the 1 % floor, so "small better" holds on the point estimate by 0.02 pt. Cost: ground clearance 150 mm vs 310 mm, and the cruise motor-out trim becomes marginal (0.993). **Confidence:** low to moderate. The download model is a segment-wise momentum-wake estimate with no rotor–airframe interaction (PLAN §7.1); a 0.8 pt effect is within that model's form error.

### 7.6 `canted-lift`

Rear lift rotors canted 10° in the torque-aiding sense (§3.3 rule): ΣT/F_z rises by 1/cos(10°) on 58 % of the thrust (+1.26 pt), hover +1.13 %; the cant set 5 / 8 / 12° scales as 1 − cos. Cruise is unchanged (+0.00 %). The cant adds hover roll authority +11.3 % (the canted thrust line passes further from the CG) but yaw only +0.6 %: with the F7 clip, hover yaw is limited by the tilt pair's back-tilt range (the same −15° as the reference), not by the lift-pair cant, so the design's selection reason does not appear. **Confidence:** high (geometry).

### 7.7 `low-boom`

Booms 50 mm lower on wing saddles, tilt posts 50 mm taller (+0.097 kg: saddles 0.05 kg, posts, harness; saddle drag +0.0006 m²): hover +1.87 % = mass +1.75 pt + download +0.14 pt (1.88 vs 1.78 N); cruise +1.70 % = gear / saddle +1.41 pt + wing induced +0.62 pt. What it buys, 13° more strike-free back-tilt (−28°), is used in flight (min flown tilt −28°, 0 strike) but changes no flown row: calm back-transition time and altitude loss tie, and the 6.5 m/s rows are not established. **Confidence:** high for the energy; the "more back-tilt helps" claim is not resolved by these runs.

### 7.8 `swap-pusher`

Tilt pair moved aft as pushers (x −0.62), lift pair forward (x 0.42), rear legs moved (D2). **Hover −4.12 %:** 0.145 kg less mass (shorter harness and tubes, E11 credit −0.112 kg) −2.57 pt, boom and body download 1.78 → 0.93 N (2.24 → 1.18 % of W) −1.48 pt. **Cruise −1.83 %:** the wing no longer sits in tractor wash: wing profile −0.98 pt and induced −0.92 pt (less mass), booms / pods / stopped rotors −0.93 pt (twin booms shortened, central tail boom); the propulsion chain is slightly worse (+0.45 pt) and the conventional tail costs more (+0.53 pt, wing lift share 0.984). **None of the cruise saving survives an installed pusher-wake loss of 3 %** (5.3), which the base model does not have (PLAN §7.1: no wake ingestion). **Flight:** hover pitch authority +14.2 %, yaw +21.7 %, end-of-conversion pitch-up 3.93 vs 0.59, but only −10° back-tilt (strike limit of the rear pushers). Where the hold needs more, the rear pair saturates at −10° and the controller takes the rest in body pitch: G9 head wind 10–12 m/s, seed 0: tilt pinned at −10° (ref −15°), pitch 28–32° (ref 20–30°), peak 2.76–3.43 g (ref 1.77–2.16 g). That is the likely source of its 2.8× load-flagged runs and of 9 of the 11 G14 failures (2.5–2.9 g, safe landing, mostly seed 5 in the 90° crosswind), and the back-tilt use on the rear pair is the source of the extra calm back-transition altitude loss (clip-0, 5.4). **Confidence:** hover high; cruise moderate and optimistic (no wake ingestion); the load mechanism is inferred from run-level peaks and tilt / attitude extremes, since the runs keep no per-phase load log.

### 7.9 `tailboom-bars`

The twin booms end at the rear rotors and a conventional tail on one central tail boom replaces the H-tail: the boom segments behind the rear discs are gone, so boom and body download falls 1.78 → 1.30 N (2.24 → 1.63 % of W, −0.86 pt): hover −0.76 %, inside the 1 % tie band. Cruise +0.11 % (booms / bars +0.21 pt, tail −0.08 pt). Hover yaw +10.2 %. Every flight row ties; G12 has more load flags (14 runs vs 3), not traced further (no per-phase load log). **Confidence:** high for energy.

### 7.10 `collective-shaft`

One servo tilts both pods through a cross-shaft; to keep yaw control with a shared tilt the design cants the rear rotors 15° and the front 6°. **Hover +9.70 %:** mass +0.230 kg (+4.27 pt), cant cosine +3.38 pt, download 3.69 % of W (3.03 vs 1.78 N: the shaft-fairing segments in the rotor wakes; +2.17 pt). **Cruise +4.31 %:** the shaft fairing +3.95 pt (8.69 W bus), mass-driven induced drag +0.98 pt. The cants give yaw authority +36.8 % (not the −4 % screened, which came from an approximation that also removed collective tilt) and leave roll unchanged. A jam of the shared servo freezes both pods (common mode): G14 tilt-jam 6/12 vs 12/12, rate-weighted exposure 0.50 vs 0 (N_tilt 1 vs 2, from all 12 jam runs of each: tie). The pooled tilt-jam row is not established (Wilson intervals disjoint, a tie with the DOMAIN-only runs counted as failures) and the per-phase rows tie at n = 6. T/W 1.778 < 1.8 fails SKY3-009a. **Confidence:** high for energy (mass, cosine, a drawn fairing); the jam result is a direct consequence of the shared actuator.

### 7.11 Model-form limits and confidence (PLAN §7.1)

| limit (PLAN §7.1) | affected variants | effect on the conclusions |
| --- | --- | --- |
| no swirl in the base model (E10 is a trim-level sensitivity; the flown swirl-on runs are not usable, cause under investigation) | `wingtip-tilt`, `outer-wing-tilt`, every tractor | WT-1 aero claim rests on the trim estimate only; every tractor design is equally penalised, so primary Δs are not biased by it except for the tip (−2.06 pt). |
| no wake ingestion | `swap-pusher` | its cruise saving is an upper bound; 3 % installed loss already reverses it. |
| no rotor–rotor or rotor–airframe interaction beyond the E1 boom / body segment download and the VRS flag; the wing carries no hover download in the model (surface download 0 N for every design) | `underslung-lift`, `tailboom-bars`, `swap-pusher`, `low-boom`, `collective-shaft` | download changes of 0.6–1.5 % of W carry the hover Δs of these designs; their size is model-form-limited (the 1 % floor decision of `underslung-lift` especially), and any wing download, which would differ between tractor-over-wing and swapped layouts, is missing. The VRS flag makes 7 G8 / G10 rows undecidable for every design. |
| stopped-rotor slipstream omission | all (stopped lift rotors in cruise) | common to every design; no differential effect except where the lift pair moves (`swap-pusher` front lift pair ahead of the wing: its stopped-rotor drag sits in clean air in the model). |
| stand-ins for unmodelled hardware (harness, tubes, shaft fairing, saddle; E11 hooks) | `wingtip-tilt`, `swap-pusher`, `collective-shaft`, `low-boom` | mass and drag stand-ins drive most of their Δs; `swap-pusher`'s −0.112 kg E11 credit is worth about 2.1 pt of its 4.1 pt hover gain. |
| whirl screen servo-stiffness caveat | `wingtip-tilt`, `collective-shaft` (flagged) | structural, not flown; no performance row depends on it. |
| quick trim vs flown | hover power, endurance, T/W rows | these rows are trim values by rule; flown hover energy agrees in sign (G5 / G6 flown energies follow the trims within the paired spread). |
| no structural dynamics in flight (rigid body) | all | flown load factors are rigid-body; structures.md sizes with them only as information. |

## 8. Composite rule (§4.6) — exploratory, not pre-registered

| atom | "better" / "small better" primary rows | "worse" primary rows | qualifies |
| --- | --- | --- | --- |
| `wingtip-tilt` | — | mission, endurance, hover | no |
| `wide-booms` | — | — | no |
| `long-front-arm` | — | — | no |
| `short-pods` | hover | — | yes |
| `underslung-lift` | hover | — | yes |
| `canted-lift` | — | — | no |
| `low-boom` | — | — | no |
| `swap-pusher` | hover | — | yes |
| `tailboom-bars` | — | — | no |
| `collective-shaft` | — | mission, endurance, whkm, hover | no |

Rule text: "at least two geometrically compatible atoms each show 'better' or 'small better' on a primary metric; neither atom shows 'worse' on any primary metric." Qualifying: `short-pods`, `underslung-lift`, `swap-pusher`. `swap-pusher`'s G14 "not established" is not "worse" (no direction is claimed under D4 item 2). `short-pods` qualifies on the literal row; under F1 its placement part is a tie, so it qualifies only on the literal reading.

Compatibility (each pair checked for geometry, not assumed):

| pair | compatible | why |
| --- | --- | --- |
| `swap-pusher` + `underslung-lift` | yes | the lift pair moves forward (x 0.42) in the swap; the underslung offset (z +0.10, pusher-side mount below the boom) applies to the moved lift pair. Built as `cx-swap-under`. |
| `short-pods` + `underslung-lift` | yes (literal reading only) | front pods shortened (x 0.59, 18x11) and rear lift pair underslung: separate members. Built as `cx-short-under`. |
| `swap-pusher` + `short-pods` | no | both redefine the front rotor station: the swap puts the lift pair where the short pods would put the tilt pods. |

Both composites were built in a scratch copy of the registry (two entries of kind "composite"; hooks = the atoms' summed E11 hooks, frozen rules = the parent atoms' solvePlacementRules results, both reproduced) and passed the builder checks: prop clearance (structure 48 / 68 mm, ground 150 mm, rotor–rotor 312 mm), packaging, strike-free tilt range −10…100° and −14…100°, no SKY3 requirement fails. **P0 trims (exploratory):**

| quantity | ref | cx-swap-under | Δ % | cx-short-under | Δ % |
| --- | --- | --- | --- | --- | --- |
| MTOW kg | 8.143 | 7.998 | −1.78 | 8.091 | −0.63 |
| hover power W | 1149.7 | 1096.2 | −4.65 | 1078.7 | −6.17 |
| cruise power W | 222.15 | 218.13 | −1.81 | 225.52 | +1.51 |
| reference-mission energy Wh (trim) | 188.34 | 184.20 | −2.20 | 189.61 | +0.67 |
| endurance min | 65.34 | 67.50 | +3.30 | 65.48 | +0.21 |
| T/W | 1.829 | 1.862 | +1.81 | 1.992 | +8.92 |
| balanced T/W | 1.705 | 1.760 | +3.23 | 1.925 | +12.91 |
| static margin % MAC | 15.31 | 18.98 | +3.68 pt | 15.54 | +0.23 pt |
| requirement warnings | SKY3-008, SKY3-009a | SKY3-008, SKY3-009a |  | SKY3-008 |  |

Additivity: `cx-swap-under` hover −4.65 % against −4.12 % (swap) + −1.02 % (underslung) = −5.13 %: less than additive, because the swap already removed most of the front download (1.18 → 0.76 % of W). `cx-short-under` −6.17 % against −6.28 % summed: additive.

**Flown on fresh seeds [1, 6, 11]** with the reference flown again on the same seeds for pairing (common random numbers within the composite run), through the repository executors in a scratch copy of the tree: G5 at 15 / 17 / 20 / 22 m/s, the G6 45-min reference plan once per seed, G8, G9, G12 and G14 on their own grids (the groups behind the nine primary rows); 1362 cells, 0 missing, 0 executor errors. The 3 G5 trim-sweep cells the flight driver had skipped (it kept flown specs only) were computed afterwards as trims, so nothing in the flights changed. Strike exposure 0 / 0 runs for both composites (min flown tilt −10° / −14°, as clipped). **Exploratory, never scored.**

**Paired uncertainty for the composites.** The energy intervals come from the composites' own paired run (the repository's --uncertainty-run in the scratch tree: ref + both composites, 512 draws, seed 26, 50 dimensions = 21 shared, 13 component, 12 design, 4 placement; the placement-scope inputs are the atoms' own: harness mass for both, structure mass and the pusher-wake loss for `cx-swap-under`). It is a separate Latin hypercube from the decision run (different dimension count), so its intervals pair the composites with this run's reference only. The class shown for a composite is what the repository's §4.4 function (decidePlacementEnergy, with D4 items 2 and 3) gives on these numbers, in italics: **orientation only, not a verdict**. The atoms' columns are the decided campaign verdicts (seeds 0 / 5 / 9, results/verdicts.json).

| row | `swap-pusher` (atom) | `underslung-lift` (atom) | `cx-swap-under` (exploratory) | `short-pods` (atom) | `cx-short-under` (exploratory) |
| --- | --- | --- | --- | --- | --- |
| reference-mission energy Δ % [90 %] (flown G6 plan) | −2.00 [−1.91, +1.95] → tie | −0.08 [−0.13, −0.01] → tie | −2.10 [−1.97, +1.84] → tie | +0.73 [−5.26, +6.39] → tie | +0.68 [−5.34, +6.33] → tie |
| endurance Δ % [90 %] (trim) | +3.16 [−1.56, +3.00] → tie | +0.25 [+0.12, +0.43] → tie | +3.30 [−1.38, +3.14] → tie | +0.01 [−6.24, +7.37] → tie | +0.21 [−6.11, +7.68] → tie |
| cruise Wh/km Δ % [90 %] (flown G5 17 m/s) | −1.83 [−1.55, +2.72] → tie | +0.03 [+0.02, +0.06] → tie | −1.83 [−1.57, +2.72] → tie | +1.45 [−5.34, +7.98] → tie | +1.46 [−5.29, +8.06] → tie |
| hover power Δ % [90 %] (trim) | −4.12 [−5.07, −2.93] → **better** | −1.02 [−1.56, −0.61] → **small better** | −4.65 [−5.85, −3.32] → *better* | −5.27 [−8.21, −2.33] → **better** | −6.17 [−9.22, −3.08] → *better* |
| G8 wind envelope | 10 vs 8 m/s → tie | 8 vs 8 m/s → tie | 8 vs 10 m/s → tie | 8 vs 8 m/s → tie | 10 vs 10 m/s → tie |
| G9 hold envelope | 8 vs 6.5 m/s → tie | 6.5 vs 6.5 m/s → tie | 8 vs 8 m/s → tie | 6.5 vs 6.5 m/s → tie | 6.5 vs 8 m/s → tie |
| G12 hover motor-out safe | 0/16 vs 1/16 → tie | 1/16 vs 1/16 → tie | 0/24 vs 3/24 → tie | 0/16 vs 1/16 → tie | 0/24 vs 3/24 → tie |
| G12 cruise motor-out safe | 2/16 vs 5/16 → tie | 5/16 vs 5/16 → tie | 1/24 vs 8/24 → tie | 0/16 vs 5/16 → tie | 1/24 vs 8/24 → tie |
| G14 servo-fault safe | 34/45 vs 44/45 → **not established (model domain)** | 44/45 vs 44/45 → tie | 41/45 vs 44/45 → tie | 45/45 vs 44/45 → tie | 44/45 vs 44/45 → tie |
| G12 motor failure, all phases pooled (secondary) | 3/64 vs 15/64 (0 vs 4 with DOMAIN-only as failures) → **not established (model domain)** | 13/64 vs 15/64 (5 vs 4 with DOMAIN-only as failures) → tie | 5/96 vs 25/96 (0 vs 10 with DOMAIN-only as failures) → *worse* | 1/64 vs 15/64 (1 vs 4 with DOMAIN-only as failures) → **not established (model domain)** | 3/96 vs 25/96 (1 vs 10 with DOMAIN-only as failures) → *worse* |

![Exploratory composites against their atoms](../figures/performance-composite.svg)

Seed check of the reference (fresh seeds against the campaign's): G6 reference plan 188.09 Wh (187.94 / 188.31 / 188.02) vs 188.40 Wh (seed 0); Wh/km 3.6215 vs 3.635; G8 envelope 10 vs 8 m/s; G9 8 vs 6.5 m/s; G12 hover 3/24 vs 1/16, cruise 8/24 vs 5/16, pooled motor failure 25/96 (10 if DOMAIN-only fail) vs 15/64 (4 if DOMAIN-only fail); G14 44/45 vs 44/45. Energy reproduces within 0.2 %; both envelopes move up one grid step with the seeds, which is the seed scatter the ≥ 2-step envelope rule allows for.

**What the composites show.**

- **Energy is additive** to ≤ 0.11 pt on every flown and trim row except one, `cx-swap-under` hover (+0.48 pt): `cx-swap-under` mission −2.10 % against −2.08 % for the atoms summed, Wh/km −1.83 vs −1.80 %, endurance +3.30 vs +3.40 %; hover −4.65 vs −5.13 %, less than additive because the swap has already taken most of the download off the front booms (1.18 → 0.76 % of W, §7 table). `cx-short-under`: mission +0.68 vs +0.65 %, Wh/km +1.46 vs +1.48 %, hover −6.17 vs −6.28 %. The flown seed spread of every composite energy Δ is below 0.05 pt (G6: −2.13 / −2.09 / −2.09 % and +0.68 / +0.68 / +0.69 %), so the confidence is set by the model inputs, not by the seeds.
- **`cx-swap-under` is `swap-pusher` with 0.54 pt more hover saving.** Its hover gain is robust (interval [−5.85, −3.32] %); its cruise and mission savings are not distinguishable from 0 (intervals [−1.57, +2.72] and [−1.97, +1.84] %), for the same reason as the atom's: the pusher-wake input can only add cruise power and the base model has none (§5.3). Its endurance interval [−1.38, +3.14] % includes 0 as well. In flight it keeps the atom's load signature (load-flagged runs in G8 / G9 16 / 16 vs 6 / 3 for the fresh-seed reference; peak 3.71 vs 2.81 g; the atom: 13 / 18 vs 6 / 4), while its G14 is 41/45 vs 44/45 on these seeds (the atom: 34/45 vs 44/45 on seeds 0 / 5 / 9).
- **`cx-short-under` is `short-pods` with 0.90 pt more hover saving**: hover [−9.22, −3.08] %, every other energy row a tie, and the 18x11 prop's cruise penalty carried over (Wh/km +1.46 %; F1: the hover gain is the prop's, not the placement's).
- **Both composites lose most of the reference's motor-failure recoveries (pooled G12 5/96 vs 25/96 (0 vs 10 with DOMAIN-only as failures) and 3/96 vs 25/96 (1 vs 10 with DOMAIN-only as failures); "worse" holds with the DOMAIN-only runs counted as failures).** The per-phase primary rows stay ties (n = 24 each), but every pooled reading separates. This is inherited, not created: the atoms show the same deficit on seeds 0 / 5 / 9 (`swap-pusher` 3/32 and `short-pods` 1/32 tilt-rotor failures survived against the reference's 15/32; decided "not established (model domain)" there, because 11 of the reference's 15 saves carry the rotor-VRS flag), while `underslung-lift` alone keeps them (13/32). In the reference, in both composites and in their atoms, every save is a tilt-rotor failure; a lift-rotor failure is never survived (0/48 for the fresh-seed reference and for each composite, 0/32 for each in the campaign). The reference survives a tilt-rotor failure in 25/48 fresh-seed runs, `cx-swap-under` in 5/48, `cx-short-under` in 3/48. Mechanism (inferred, not traced: the runs keep no per-phase log): the recovery is a three-rotor descent (after a back-transition when the failure comes in forward flight) in which the remaining tilt rotor vectors against the unbalanced rotor torque, and that servo reaches its back-tilt stop (within 0.5°; 36, 47 and 35 runs exactly at the stop) in 45/48, 48/48 and 46/48 of these runs, so it is authority-limited in every design; saturation alone does not separate saves from losses (23 of the reference's 25 saves are saturated too). The swap's stop is −10° (yaw vector sin 10°/sin 15° = 0.67 of the reference's); the short pods' remaining front rotor has to carry its end's whole share in the static three-rotor balance (46.0 vs 42.0 % of W) at 10 % more torque per unit thrust (Q/T 30.6 vs 27.7 mm, the 18x11 at 3624 rpm). The failure modes differ: `cx-swap-under` mostly roll-error aborts and impacts in the landing descent, `cx-short-under` mostly impacts during the back-transition.

**Confidence.** High that the composites behave as their atoms summed in energy (model-internal additivity, seed spread < 0.05 pt). Hover gains: as robust as the atoms' (momentum theory plus the download model, which carries the underslung increment and is model-form-limited, PLAN §7.1). Cruise / mission: `cx-swap-under`'s saving is an upper bound (no wake ingestion). The G12 deficit is the most solid flight finding of the composite runs (four designs on two seed sets: the two atoms on seeds 0 / 5, the two composites on 1 / 6 / 11; robust to the DOMAIN test for the composites), but its cause is inferred. Neither composite has its own E11 hooks, structural check or rubric score, so the manufacturability side is the atoms' (manufacturability.md); the underslung lift pair adds its ground-clearance cost (150 vs 310 mm) to either. **Neither composite improves on its better atom by more than its added hover saving (0.54 and 0.90 pt), and both carry the atom's motor-failure deficit.**

## 9. Gear drag check (results/gear-sensitivity.md)

The builder's gear drag area 0.0025 m² is a faired-leg budget (D4 item 9). Re-deciding every energy class with the gear at the bare-leg value 0.005 m² and the drawn-leg value 0.0121 m² (every design carries the same legs):

| level | largest Δ shift | class changes (shifted-interval approximation) | after re-evaluating the decision-relevant interval end |
| --- | --- | --- | --- |
| B: 0.005 m² (four bare 10 mm legs) | 0.174 pt | `wingtip-tilt` Wh/km small worse → tie | **none**: re-evaluated interval [+0.013, +9.387] % stays small worse |
| C: 0.0121 m² (drawn legs, unfaired) | 0.569 pt | `wingtip-tilt` Wh/km small worse → tie; mission worse → small worse | `wingtip-tilt` Wh/km → tie ([−0.130, +9.014] %); mission → small worse ([+0.488, +8.997] %) |

**No verdict class changes at 0.005 m².** The wingtip-tilt Wh/km class survives by 0.013 pt at the interval end, so it is fragile. At the drawn-leg value the gear dilutes every Δ and two wingtip-tilt classes soften by one step; no class changes direction, and no other variant moves.

## 10. Data gaps

- wingtip-tilt-fin (the WT-5 motor-out fix) has no registry entry and was not run: the cost of fixing the wingtip motor-out yaw is unknown.
- The flown E10 swirl-on runs are non-physical (cause under investigation by the lead), so the swirl sensitivity has no flown value (trim only); if the E10 implementation is corrected, the 32 swirl-on cells (and the D4 item 11 hinge basis they set) would need re-flying.
- The reference-mission energy row (G6) is flown on one seed per design (D4 item 12): its interval comes from the uncertainty study, not from seed scatter.
- The runs keep run-level load peaks only; there is no per-phase load log, so the swap-pusher load mechanism (tilt saturation → body pitch) is inferred from peaks and tilt / attitude extremes, not traced.
- Seven G8 / G10 continuous rows are not established for every variant (rotor-VRS model domain): back-transition and turbulence altitude-loss claims cannot be decided by this model.
- The structural and rubric values quoted in the hypotheses come from structures.md / manufacturability.json as of this run (E11 with the final flown data); a later regeneration could move them.
- The composite E11 hooks are the atoms' hooks summed, not re-derived by an E11 run on the composite geometry; the composites have no structural or rubric check.
- The composites were flown in G5, G6 (reference plan), G8, G9, G12 and G14 only (the primary groups); G1, G2, G7, G10 and G11 were not flown for them. Their energy intervals come from a separate paired run (ref + 2 composites), not from the decision run.
- The G12 motor-failure mechanism (why the swap and the 18x11 front props lose the reference's tilt-rotor-failure recoveries) is inferred from end-of-run servo extremes and failure modes; there is no per-phase log to trace it.
- G14 has n = 6 per jam phase: 3/6 vs 6/6 cannot be resolved, so the shared-servo and tip-pod jam penalties stay "tie" or "not established".
- G12 has n = 16 per failure phase: the pooled complete-motor-failure gap of four designs (0–3/64 vs 15/64) is not resolved per phase and is not established when the rotor-VRS runs count as failures.

## 11. Figures (new, from this report)

- docs/placement-study/figures/performance-composite.svg: the two exploratory §4.6 composites against their atoms: energy Δ with the paired 90 % interval (small multiples) and the G12 tilt-rotor-failure recoveries with 95 % Wilson intervals; never scored.
- docs/placement-study/figures/performance-hover-mechanism.svg: hover power decomposition per variant (mass, download, cant / tilt cosine, disc area, thrust split, rotor FM), % of the reference bus power, with the two exploratory composites.
- docs/placement-study/figures/performance-cruise-mechanism.svg: cruise power decomposition per variant (drag items at the reference chain factor, propulsion chain), % of the reference bus power, with the two exploratory composites.

Existing figures used for cross-checks, not changed: figures/energy-deltas.svg, uncertainty-deltas.svg, g8-envelope-roses.svg, g9-hold.svg, g12-survival.svg, g14-survival.svg, strike-exposure.svg, ref-asbuilt-strike.svg.

## 12. Changes made, and post-hoc proposals

**No repository script was changed.** The audit found no bug in the placement scripts that affects a result: every check above passed, and the verdicts were taken as computed. The composites were built, flown and given a paired uncertainty run in a scratch copy of src/ and scripts/ (two registry entries of kind "composite", their frozen rules and one line in DESIGN_SHORT), never in the repository; nothing in the campaign cache was re-flown. The composite aggregation first reported 3 missing cells: the G5 trim speed sweep of ref and both composites, which the flight driver had skipped because it kept flown specs only (a gap of the scratch driver, not a key mismatch). They were computed as trims in the scratch tree (no flight) and the aggregation re-run: 0 missing.

Post-hoc proposals (not applied; each shown both ways):

| id | proposal (post-hoc) | as pre-registered + D4 | if adopted |
| --- | --- | --- | --- |
| P1 (shared with the structures analysis) | Leave the E10 swirl-on model-form runs (group S, 32 flown runs) out of every flown basis, the D4 item 11 hinge-moment basis included, until the cause of the non-physical runs is resolved; keep the other group S runs (pusher-wake, clip-0, ref-asbuilt). | Primary performance verdicts unaffected (group S is never scored); the flown swirl-on cells of verdicts.json are null or not usable (§1.5). SKY3-003 on the D4 item 11 deciding basis (all flown runs, group S kept): a bigger tilt servo is needed for 11 of 11 designs against the hinge-referred torque (passes: none) and 10 of 11 against the rated torque (passes: `swap-pusher`); for 8 designs the deciding value (16–2088 N·m per pod, 265 N·m shared) is set by calm, fault-free swirl-on runs and sizes no servo (rated torque "needed" up to 3480 N·m; structures.md §0 and §8). | Primary performance verdicts unchanged. SKY3-003 equals the information basis without group S, because the S runs that are not swirl-on never set a maximum (structures.md §8): a bigger servo is needed for 9 of 11 designs against the hinge-referred torque (passes: `canted-lift`, `low-boom`) and 7 of 11 against the rated torque (passes: `underslung-lift`, `canted-lift`, `low-boom`, `swap-pusher`); rated torque needed at most 6.49 N·m per pod (`wingtip-tilt`) and 9.40 N·m for the shared servo of `collective-shaft`; `underslung-lift` drops from 2.74 to 2.18 N·m, `swap-pusher` and `tailboom-bars` do not move. |
| P2 | A factor-2 size band for value-only hypotheses with a point size: confirmed only if the measured value is within ×0.5…×2 of the stated size. | CL-1 confirmed on direction (yaw +0.62 % vs +11 % stated). Totals 43 / 11 / 2. | CL-1 refuted (18× smaller than stated); every other value-only item stays (WB-1, WB-2, LA-3, SW-3, SW-4, TB-5 are within ×2). Totals 42 / 12 / 2. |

P1 is one proposal shared with the structures analysis (its hinge-basis proposal; structures.md §0 and §8 give both bases side by side); it is listed here once, with its performance side. The structures analysis' other post-hoc items (the cross-shaft wind-up on a flown bound, re-sizing from the flown peaks) touch no performance row.
