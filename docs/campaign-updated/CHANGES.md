# Campaign-3 vs campaign-2: what changed in the design comparison, and why

> **Status:** as-run record (2026-12-24), current. It explains why the verdicts of the historical [DESIGN_COMPARISON_REPORT.md](../DESIGN_COMPARISON_REPORT.md) changed in [DESIGN_COMPARISON_UPDATED_PHYSICS.md](../DESIGN_COMPARISON_UPDATED_PHYSICS.md). The attribution runs were made in scratch copies of the tree that are not in the repository; §1 lists exactly how each copy differed from the code.

This file compares every pre-registered decision row of the previous campaign (`docs/campaign/summary.json`,
campaign-2, code tag `campaign-2-f0467c611aab`, physics at commit f834703) with the re-run on the audited physics
(`docs/campaign-updated/summary.json`, campaign-3, code tag `campaign-3-ff53b23bee4c`). For every row whose outcome
changed it separates the three kinds of cause the audit response asked for: **physics / control fixes**, the
**best-estimate parameter set** (lead decision D-G2) and the **scoring rule** (D-G1 / D-G1b). It adds a fourth, the
**appended seeds** (G8 3 → 6 seeds, G9 2 → 4), because the published campaign-3 numbers include them.

Outcome notation: `t2p2` = tilt-2p2, `qp` = quadplane, `ts` = tailsitter-quad; `tie(…)` = statistically tied best
under the pre-registered rule; `n.e.` = not established (model domain): the decision changes when the DOMAIN-only
runs are counted as failures instead of passes (D-G1), so the row is not counted. The decision rules themselves are
unchanged (Wilson intervals for rates, 3 % floor for energy, 25 % + disjoint spreads for continuous metrics, envelope
rule with a 2-grid-step margin).

## 1. Method: a four-step chain of re-scored and re-flown campaigns

Each step changes one thing; the outcome of a row is compared step by step.

| label | physics / control | parameter set | scoring rule | seeds (G8 / G9) | how it was produced |
|---|---|---|---|---|---|
| **old** | campaign-2 (f834703) | old builder nominal | mission criteria alone | 0/5/9 / 0/5 | `docs/campaign/` as published |
| **D** | audited (this tree) | **old builder nominal** | mission criteria alone | 0/5/9 / 0/5 | **re-flown**: 1,613 runs, the exact campaign-2 grid (G1–G13, joint draws off) |
| **B** | audited | best estimate (D-G2) | mission criteria alone | 0/5/9 / 0/5 | re-scored from the campaign-3 cache, no new flights |
| **C** | audited | best estimate | **D-G1** | 0/5/9 / 0/5 | re-scored from the campaign-3 cache |
| **new** | audited | best estimate | D-G1 | 0/5/9/101/211/307 / 0/5/101/401 | campaign-3 as published |
| A (check) | audited | best estimate | mission criteria alone | 6 / 4 seeds | re-scored; isolates the seed extension under the old rule |

- **old → D = physics / control fixes**, **D → B = parameter set**, **B → C = scoring rule**, **C → new = more
  seeds**. The decomposition is sequential, so a row that depends on two changes at once is attributed to the step
  where its outcome actually moved (both steps are listed when it moved twice).
- **D is a re-flight, not a re-score.** It ran the current tree with the old parameter values in a source copy
  (a scratch copy outside the repository, `rescore/D-oldparam`, cache `cache-oldparam`; 1,613 runs, 0 errors,
  wall 35 min on 2 workers after a 1-worker start; code tag `campaign-3-1c925f01aa24`). Its grid is the campaign-2 grid
  run for run (campaign-2 also had 1,613 runs). Its source differs from `src/` **only** in:
  1. `src/vehicle/presets.js`: MN501-S KV300 R_m 0.063 → 0.045 Ω and KV360 0.045 → 0.031 Ω; `WING_MAIN.e` 0.87 → 0.80
     (tilt-2p2, quadplane, tilt-tri, tilt-quad); Osprey wing e 0.87 → 0.82; tailsitter wing e 0.91 → 0.78; battery x
     back to the pre-re-balance values (tilt-2p2 −0.1859 → −0.185, quadplane 0.1491 → 0.15, Osprey 0.1499 → 0.15,
     tilt-tri 0.1291 → 0.13, tilt-quad 0.1588 → 0.16 m). These are exactly the D-G2 changes of
     `docs/PARAMETER_SET.md` §2 / §6 (the Osprey, tilt-tri and tilt-quad lines do not affect the three compared designs).
  2. `src/vehicle/builder.js`: `BODY_CF_LAMINAR_A` 0 → 1742 (the pre-D-G2 transitional body skin friction).
  3. `src/analysis/campaign.js` (excluded from the code tag, scoring and grid only): G8 seeds 0/5/9 and G9 seeds 0/5;
     `dg1Ok` = mission criteria alone; `robustDecision` always returns the primary decision (no DOMAIN check; edited
     after the flights, re-scored from the cache); `G11_JOINT.lhsN` 0 (the joint draws are new in campaign-3).
  4. `scripts/campaign.js` and `scripts/validate.js` are identical to the tree.

  Check: with this copy the nominal trim reproduces the old builder nominal to within the physics fixes (tilt-2p2
  hover 1,092 W vs 1,094 W in campaign-2, cruise 218.2 vs 217.7 W, endurance 67.5 vs 67.1 min; quadplane 1,040 / 1,040 W,
  224.3 / 224.0 W; tailsitter 958 / 958 W, 233.8 / 233.1 W). The parameter set then moves them to 1,117 / 1,060 / 980 W
  hover and 222.5 / 226.9 / 236.7 W cruise.
- **B, C, A** are copies of the tree (`rescore/B-oldrule-oldseeds`, `C-newrule-oldseeds`, `A-oldrule`) that change only
  `src/analysis/campaign.js` (seed lists; `dg1Ok` and `robustDecision` for the old rule). That file is excluded from
  the code tag, so every run comes from the campaign-3 cache (0 executed in each).
- **The old rule** is campaign-2's: success = the `validate.js` mission criteria (which include the 2.5 g load check),
  no operational-limit gate, no model-domain concept. Value rows include every run that meets the criterion.

## 2. Scoreboard over the 144 campaign-2 rows

| stage | what it adds | tilt-2p2 W / T | quadplane W / T | tailsitter W / T | not established |
|---|---|---|---|---|---|
| old | campaign-2 as published (old physics, old parameters, mission-only rule, G8 3 / G9 2 seeds) | 5 / 120 | 0 / 112 | 16 / 55 | 0 |
| D | audited physics and control, OLD parameter set, old rule, old seeds | 4 / 122 | 3 / 116 | 14 / 65 | 0 |
| B | + best-estimate parameter set (D-G2) | 2 / 120 | 3 / 119 | 16 / 71 | 0 |
| C | + D-G1 scoring with the DOMAIN both-ways check | 1 / 98 | 0 / 97 | 16 / 63 | 26 |
| new | + the appended seeds (G8 6, G9 4): campaign-3 as published | 2 / 102 | 0 / 101 | 15 / 66 | 22 |

W = rows won, T = rows tied for best. Rows are not weighted; read the group tables. Check A (old rule, 6 / 4 seeds):
2 / 120, 3 / 119, 16 / 72: under the old rule the seed extension alone changes 1 tie.

**Campaign-3 as published, all rows** (156 rows: the 144 above plus 12 new decision rows; 11 reported rows not
scored): tilt-2p2 **2 W / 107 T**, quadplane **0 W / 106 T**, tailsitter **15 W / 71 T**, **29 rows not established**
(model domain), 127 decided. No energy-class win is robust to the parameter-uncertainty study (0 "unc.-robust" wins
for any design).

**What moved, in one paragraph.** tilt-2p2 lost three of its five wins: G2 +30 % growth energy (physics; margin 3.4 →
1.7 %), G3 6S6P (parameter set; 4.0 → 2.8 %) and G5 best endurance (parameter set; 5.0 → 2.3 %); it keeps G5 13 m/s
(6.3 → 3.8 %) and G8 12 m/s (a fragile rate win, see the table). The tailsitter lost G6 inspection (physics; 3.7 →
2.1 %) and G7 −10 °C / 0 °C-3000 m endurance (physics: the F19 battery fix removed an artefact that penalised the
two heavier-hover designs in the cold) and gained G5 19 m/s and best range (parameter set: its Oswald e moved most). It
now ties tilt-2p2 and the quadplane on eight flown pass-rate rows where it trailed (physics, one row partly the
parameter set: its back transition passes the stall-at-speed check far more often). The scoring rule turns 26 rows into "not established", almost all
because tilt-2p2 and quadplane runs in wind carry a time-averaged VRS flag that the tailsitter's runs do not (§3.3).

## 3. Causes

### 3.1 Physics / control fixes (old → D): 28 row changes

- **Cold endurance (G7 −10 °C 0 m, 0 °C 3000 m; tailsitter win → tie).** F19 (conserved-charge battery semantics):
  campaign-2 read the open-circuit voltage from the temperature-derated deliverable SoC, so a cold pack behaved as if
  partly discharged. The electrical engineer's before/after numbers for the −10 °C isothermal endurance (45.88 → 51.95,
  47.73 → 53.58, 49.84 → 53.13 min for tilt-2p2 / quadplane / tailsitter) match the D run (52.07 / 53.57 / 52.94 min).
  The artefact cost tilt-2p2 and the quadplane 6 min and the tailsitter 3 min, so the old 4.2 % tailsitter win was an
  artefact. The tailsitter's wins at −10 °C and 1,000–3,000 m (6.5–18.6 %) survive: there tilt-2p2 and the quadplane fall
  below the 45-min requirement (34.7–44.6 and 39.0–49.4 min) while the tailsitter keeps 46.3–52.6 min.
- **Tailsitter flown pass rates (G1 1.5 kg, G2 +15 % / +30 %, G4 span +0.3 m, G7 15 °C / 40 °C 2000 m, G10 moderate;
  "tie(qp,t2p2)" → "tie of three").** In these 44 tailsitter cells (the G2 growth-0 cells are the G1 1.5 kg runs) campaign-2 had
  7 passes and campaign-3 has 22 (calm 5 → 16 of 16, wind 2 → 6 of 28); 16 runs went fail → pass, 13 of them old
  `back-stall`-only failures, and 1 went pass → fail. The calm back-transition stall load (median over the 40 calm G1/G2/G4/G7 tailsitter runs) fell from 0.269 to
  0.151 at the old parameter set (D), so this is physics, not parameters. Re-flights of the same 44 cells on the current
  tree with model-form switches (scratch script `toggle.mjs`, not in the repository):

  | switch (current tree) | calm passes / 16 | wind passes / 28 |
  |---|---|---|
  | none (campaign-3) | 16 | 6 |
  | dynamic stall off | 13 | 2 |
  | flap-aware stall window off | 16 | 5 |
  | both off (F15 transition aerodynamics removed) | 11 | 2 |
  | legacy single-allocation wing-borne control (`control.fwDiffThrust: 'on'`) | 16 | 4 |
  | campaign-2 | 5 | 2 |

  F15 (dynamic stall + flap-aware stall) therefore explains all four wind gains and 5 of the 11 calm gains; the
  cruise-surface policy does not explain the calm gains. The other 6 calm gains come from audited physics / control
  changes that have no switch (candidates: the D6 controller model update for F07, the coupled electrics F01, the
  trim equilibrium F03); they are **not isolated** further. The back-stall check code (`validate.js`, `maxStallLoadAtVs`) is
  unchanged since f834703; its input, the wing separation, now comes from the dynamic-separation states (F15).
- **Composed / flown energies (G2 +30 %, G5 14 / 15 m/s, G6 short-hop / delivery / inspection / max-range / max-range
  cold).** Plan and Wh/km values move by ≤ 1 % (e.g. G6 inspection tailsitter 176.1 → 177.7 Wh, G2 +30 % quadplane
  212.2 → 210.9 Wh), which carries margins that sat at 2.3–3.7 % across the 3 % floor. Small shifts, not a change in
  the physics ranking: every one of these rows was within 1.4 points of the floor in campaign-2.
- **Wind and gust flights (G8 5 m/s, G8 12 m/s, G9 gust 3.5 / 6 envelopes, G9 hold all, G10 rows, G11 sensors
  degraded, G8 6.5 m/s energy).** The audited flights in wind differ by new turbulence histories (F04: same seeds,
  different gust time series), the measured-signal wind estimate (F24, with the D-G7 reset handling) and F15. Under the
  old rule the quadplane's hold envelope grows from 8 to 10 m/s (G9 gust 3.5 and 6: quadplane wins at D) and the
  tailsitter drops from 67 to 53 % at 5 m/s. The transition-test energy in wind rises for tilt-2p2 and the quadplane
  (20.2 → 21.5 and 19.3 → 20.5 Wh at 6.5 m/s) but not for the tailsitter (18.9 → 18.8 Wh); the validation engineer
  traced the front-transition part of this to F24 (truth-lag estimate gives the old values). The G10 calm altitude loss
  of the tailsitter falls from 2.05 to 0.67 m (F15; the F15 report gives 2.33 → 0.99 m in the validation case). These
  wind-flight changes are attributed to the group of fixes; individual fixes were not toggled (F04 has no switch).

### 3.2 Parameter set (D → B): 21 row changes

The D-G2 changes act on all three designs by one rule (`docs/PARAMETER_SET.md`), but not equally:
- **Oswald e**: tailsitter 0.78 → 0.91 (+0.13), main wing 0.80 → 0.87 (+0.07, tilt-2p2 and quadplane). The tailsitter
  gains most in cruise.
- **MN501-S winding resistance**: KV360 31 → 45 mΩ (all four tilt-2p2 motors, the quadplane's lift motors), KV300 45 →
  63 mΩ (all four tailsitter motors). Hover power +2.3 / +1.9 / +2.3 % (1,092 → 1,117, 1,040 → 1,060, 958 → 980 W);
  tilt-2p2 also cruises on MN501-S motors, the quadplane on its unchanged AT3520 pusher.
- **Fully turbulent body skin friction**: +6–8 W cruise on every design.

Net trim cruise power: +4.3 / +2.6 / +2.9 W (tilt-2p2 / quadplane / tailsitter). Consequences: the tailsitter gains
the high-speed Wh/km and best-range rows (G5 19 m/s 2.5 → 3.5 %, best range 2.6 → 3.3 %); tilt-2p2 loses its G3 6S6P
and G5 best-endurance leads; the quadplane enters ties at 25–40 °C and altitude (G7); the tailsitter closes its
endurance gap and joins the G7 ties (0 °C, 15 °C 1000 m, 25 °C, 40 °C rows). Flown rows: tailsitter G4 span −0.3 m 17 →
33 %; G8 12 m/s tilt-2p2 53 % vs quadplane 7 % (win, later fragile); G11 sensors degraded tilt-2p2 67 → 100 %.
The two wins it creates sit within 0.5 points of the 3 % floor (3.5 %, 3.3 %), and no energy-class win is robust to
the uncertainty study (paired 90 % intervals of mission energy and endurance all include zero; `docs/uncertainty/README.md`).

### 3.3 Scoring rule (B → C): 26 row changes, all to "not established"

D-G1 adds two things: operational-limit violations fail a run, and every decision is re-taken with DOMAIN-only runs
as failures. The second does almost all of the work:
- **What the DOMAIN flag is.** Every DOMAIN flag in campaign-3 is the time-averaged VRS gate (`rotor-vrs`), except one
  tailsitter `rotor-neg-thrust`. It flags 515 of 997 flown tilt-2p2 runs, 426 of 941 quadplane runs and 33 of 845
  tailsitter runs. In runs tagged with a wind direction it flags 236/262 (tilt-2p2), 212/238 (quadplane) and 1/190
  (tailsitter); in calm runs 38/239, 3/215 and 7/167.
- **Why the flags fall on the winged hoverers (diagnostic re-flights, steady 6.5 m/s head wind, no turbulence,
  transition-test, landing descent above 3 m;
  scratch script `landrot.mjs`, not in the repository):**

  | design | body pitch in the descent | rotor thrust / weight (sum) | 20-rev descent ratio per rotor | edgewise ratio μ/λh | VRS weight-seconds (gate 1.0) |
  |---|---|---|---|---|---|
  | tilt-2p2 | 0.5° | 0.63 | −0.18 … −0.23 | 1.15–1.48 | 2.01 |
  | quadplane | 0.5° | 0.64 | −0.18 … −0.24 | 1.18–1.50 | 1.65 |
  | tailsitter | 81° (leans 9° into the wind) | 0.99 | +0.01 | 1.07–1.15 | 0.00 |

  In a head wind the descending tilt-2p2 and quadplane are partly wing-borne: the 1.1 m/s descent in a 6.5 m/s wind
  puts the level wing at a high angle of attack, the wing carries about a third of the weight, the rotors unload and
  their induced velocity v_h falls, so the same descent rate is a larger fraction of v_h (−0.18 to −0.24, at the
  −0.25 onset of the modelled band) while the edgewise ratio stays under the band's 1.5 cut-off. Turbulence pushes
  the 20-revolution average across the onset for seconds at a time. The tailsitter leans its rotor axes into the wind,
  which puts the wind through its discs from above (climb-like inflow), and its rotors carry the whole weight. All
  three designs have similar disk loading (109–122 N/m²; descent ratio −0.14 to −0.15 at 1 m/s in calm air), so disk
  loading is not the reason.
- **How strong the flag is.** It is a model-domain flag: the rotor model switches to the empirical (Leishman) inflow
  curve inside the band, so power and thrust there carry low confidence. The flagged runs sit at the band edge, not in
  the vortex-ring core: Johnson-core exposure (descent ratio −0.45 … −1.5, 20-rev average) exceeds 1 weight-second in
  only 28 tilt-2p2, 20 quadplane and 4 tailsitter runs, and the time-averaged and instantaneous exposures are almost
  equal in the steady-wind cases (the flag is sustained, not a gust spike). G15's VRS-window table re-scores every
  G8/G9 run at 50 revolutions and instantaneous. D-G1's both-ways check is exactly what turns these rows into "not
  established": the evidence does not rank the designs once the low-confidence runs are set aside.
- **Operational limits.** Under D-G1, 43 tilt-2p2, 67 quadplane and 37 tailsitter flown runs have a limit violation.
  Most are the 2.5 g structural load in 10–12 m/s wind (quadplane 21 G8 + 23 G9 runs; airborne specific force, gear
  contact excluded) and the battery voltage floor / cut-off in the cold and low-charge cases (G7, G16). The load check
  was already a mission criterion in campaign-2, so it does not change rows by itself. Six tilt-2p2 runs at airframe
  scale ×0.85 strike a prop on the tilt (G4: 0/6 under D-G1, 6/6 under the old rule).

### 3.4 More seeds (C → new): 6 row changes

With 6 G8 seeds and 4 G9 seeds, four rows that were "not established" on the old seeds become established ties
(G8 10 m/s, G8 6.5 m/s touchdown, G9 gust 3.5 envelope, G9 6.5 + 3.5 hold), G8 12 m/s goes back to tilt-2p2
(60 / 13 / 0 %), and G8 6.5 m/s energy (tailsitter win on 3 seeds) becomes not established.

## 4. Every changed row

Values are t2p2 / qp / ts: pass rates in %, energies in Wh, Wh/km or min, envelopes in m/s, altitude loss and hold
error in m. "Changed at" lists the steps where the outcome moved. Rows that moved and came back are included.

| group | row (rule) | old: outcome (t2p2/qp/ts) | D | B | C | new: outcome (t2p2/qp/ts) | changed at | cause and evidence |
|---|---|---|---|---|---|---|---|---|
| G1 | payload 0 kg flown (rate) | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (100/100/0 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tilt-2p2, quadplane, tailsitter)) |
| G1 | payload 1.5 kg flown (rate) | tie(qp,t2p2) (100/100/42 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (100/100/58 %) | physics/control | tailsitter back transition passes the stall-at-speed check more often (see §3.1); F15 transition aerodynamics explains part, the rest is not isolated; tailsitter 42 → 58 % |
| G1 | payload 2.5 kg flown (rate) | tie(qp,t2p2) (100/100/50 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (100/100/50 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tailsitter, tilt-2p2, quadplane)) |
| G1 | payload 3 kg flown (rate) | tie(qp,t2p2) (100/100/33 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (100/100/17 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tilt-2p2, quadplane, tailsitter)) |
| G2 | growth +30 % (energy) | t2p2 (205.2/212.2/213.6; 3.4 %) | tie(qp,t2p2) | tie(qp,t2p2) | tie(qp,t2p2) | tie(qp,t2p2) (208.4/212.0/215.5) | physics/control | physics: composed quadplane energy −1.3 Wh at +30 % growth (old 212.2 → D 210.9 Wh); tilt-2p2 lead 3.4 → 2.7 % (D) → 1.7 % (new), under the 3 % floor |
| G2 | growth +15 % flown (rate) | tie(qp,t2p2) (100/100/17 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (100/100/50 %) | physics/control | tailsitter back transition passes the stall-at-speed check more often (see §3.1); F15 transition aerodynamics explains part, the rest is not isolated; tailsitter 17 → 50 % |
| G2 | growth +30 % flown (rate) | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (100/100/50 %) | physics/control | tailsitter back transition passes the stall-at-speed check more often (see §3.1); F15 transition aerodynamics explains part, the rest is not isolated; tailsitter 0 → 50 % |
| G3 | 6S6P (energy) | t2p2 (100.8/96.9/94.7; 4.0 %) | t2p2 | tie(qp,t2p2) | tie(qp,t2p2) | tie(qp,t2p2) (99.3/96.6/94.2) | parameter set | parameter set: MN501-S R_m raises tilt-2p2 power, Oswald e 0.80 → 0.87 helps the quadplane more; tilt-2p2 lead 4.0 → 2.8 % |
| G4 | scale ×0.85 flown (rate) | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (0/100/17 %) | scoring rule | D-G1: tilt-2p2 at scale ×0.85 strikes a prop on the tilt (operational limit; 6/6 runs) and the quadplane rows are DOMAIN-only; D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (quadplane, tailsitter, tilt-2p2)) |
| G4 | span -0.3 m flown (rate) | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (100/100/33 %) | parameter set | tailsitter 0 → 17 % (physics, as G1 1.5 kg) → 33 % (parameter set) |
| G4 | span +0.3 m flown (rate) | tie(qp,t2p2) (100/100/17 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (100/100/50 %) | physics/control | tailsitter back transition passes the stall-at-speed check more often (see §3.1); F15 transition aerodynamics explains part, the rest is not isolated; tailsitter 17 → 50 % |
| G5 | 14 m/s (energy) | tie(t2p2,ts) (3.55/3.72/3.65) | t2p2 | tie(t2p2,ts) | tie(t2p2,ts) | tie(t2p2,ts) (3.57/3.67/3.59) | physics/control, parameter set | physics: tilt-2p2 wins at D (Wh/km 3.56 vs 3.66); parameter set: tailsitter e 0.78 → 0.91 brings it back within 3 % (0.7 %) |
| G5 | 15 m/s (energy) | tie(t2p2,ts) (3.5/3.63/3.54) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (3.53/3.6/3.5) | physics/control | physics: quadplane joins the tie (all three within 3 %; 3.53/3.60/3.50 new) |
| G5 | 19 m/s (energy) | tie(t2p2,ts) (3.79/3.89/3.7) | tie(t2p2,ts) | ts | ts | ts (3.91/3.98/3.78; 3.5 %) | parameter set | parameter set: tailsitter e 0.78 → 0.91 (largest induced-drag cut) vs tilt-2p2 MN501-S R_m 31 → 45 mΩ on its cruise (tilt) motors; tailsitter lead 2.5 → 3.5 % |
| G5 | best endurance (energy) | t2p2 (81.3/77.4/73.9; 5.0 %) | t2p2 | tie(qp,t2p2) | tie(qp,t2p2) | tie(qp,t2p2) (80.7/78.9/72.6) | parameter set | parameter set: quadplane +1.5 min (e 0.80 → 0.87), tilt-2p2 −0.6 min (R_m); lead 5.0 → 2.3 % |
| G5 | best range (energy) | tie(t2p2,ts) (69.9/68.4/71.7) | tie(t2p2,ts) | ts | ts | ts (69.2/68.9/71.5; 3.3 %) | parameter set | parameter set: as 19 m/s; tailsitter lead 2.6 → 3.3 % |
| G6 | short-hop (energy) | tie(qp,ts) (77.4/76.5/74.8) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (78.9/77.7/76.8) | physics/control | physics: flown segment energies move ≤ 1 %; margin 2.3 → 1.2 %, tilt-2p2 now within 3 % |
| G6 | delivery (energy) | tie(qp,ts) (105.4/103.8/101.4) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (107.4/105.4/104.3) | physics/control | physics: as short-hop; margin 2.4 → 1.1 % |
| G6 | inspection (energy) | ts (187.7/182.6/176.1; 3.7 %) | tie(qp,ts) | tie(qp,ts) | tie(qp,ts) | tie(qp,ts) (191.3/185.7/181.8) | physics/control | physics: tailsitter composed energy 176.1 → 177.7 Wh (D); lead over the quadplane 3.7 → 2.6 % (D) → 2.1 % (new) |
| G6 | max-range (energy) | tie(t2p2,ts) (74.0/72.2/74.8) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (73.2/72.6/73.9) | physics/control | physics: quadplane joins (all within 1.0 %) |
| G6 | max-range cold (energy) | tie(t2p2,ts) (62.7/61.7/63.9) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (63.5/63.3/64.0) | physics/control | physics: quadplane joins (all within 0.7 %) |
| G7 | -10 °C 0 m (energy) | ts (45.9/47.8/49.8; 4.2 %) | tie(qp,t2p2,ts) | tie(qp,ts) | tie(qp,ts) | tie(qp,ts) (48.4/51.8/51.5) | physics/control, parameter set | physics F19 (OCV read from charge drawn, not from the temperature-derated SoC): −10 °C iso endurance 45.9/47.8/49.8 → 52.1/53.6/52.9 min (D) removes the tailsitter win; parameter set then puts tilt-2p2 just outside 3 % (48.4/51.8/51.5) |
| G7 | 0 °C 0 m (energy) | tie(qp,t2p2) (60.0/59.3/58.1) | tie(qp,t2p2) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (59.3/59.2/57.7) | parameter set | parameter set: tailsitter e gain closes its endurance gap (0.1 % now) |
| G7 | 0 °C 3000 m (energy) | ts (55.2/56.2/58.5; 4.1 %) | tie(qp,t2p2,ts) | tie(qp,ts) | tie(qp,ts) | tie(qp,ts) (57.1/58.7/59.9) | physics/control, parameter set | physics F19 as −10 °C (55.2/56.2/58.5 → 58.8/59.1/59.7); parameter set: tilt-2p2 drops to 57.1 (R_m) |
| G7 | 15 °C 1000 m (energy) | tie(qp,t2p2) (67.8/66.7/65.6) | tie(qp,t2p2) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (66.8/66.4/65.2) | parameter set | parameter set: tailsitter e gain (margin 1.7 → 0.6 %) |
| G7 | 25 °C 1000 m (energy) | tie(qp,t2p2) (71.4/70.1/69.0) | tie(qp,t2p2) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (70.0/69.4/68.3) | parameter set | parameter set: tailsitter e gain (1.8 → 0.8 %) |
| G7 | 25 °C 2000 m (energy) | tie(qp,t2p2,ts) (70.8/69.3/68.9) | tie(qp,t2p2) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (70.0/69.1/68.9) | physics/control, parameter set | physics drops the tailsitter (D), parameter set brings it back (1.2 %) |
| G7 | 25 °C 3000 m (energy) | tie(t2p2,ts) (69.3/67.1/67.6) | tie(t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (68.8/67.5/68.3) | parameter set | parameter set: quadplane within 3 % (2.5 → 0.7 %) |
| G7 | 40 °C 1000 m (energy) | tie(qp,t2p2) (75.0/73.4/72.3) | tie(qp,t2p2) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (73.3/72.5/71.5) | parameter set | parameter set: tailsitter within 3 % (2.1 → 1.1 %) |
| G7 | 40 °C 2000 m (energy) | tie(qp,t2p2) (74.1/72.2/71.9) | tie(qp,t2p2) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (73.0/71.8/71.8) | parameter set | parameter set: tailsitter within 3 % (2.7 → 1.6 %) |
| G7 | 40 °C 3000 m (energy) | tie(t2p2,ts) (72.1/69.5/70.2) | tie(t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (71.3/69.7/70.7) | parameter set | parameter set: quadplane within 3 % (2.7 → 0.9 %) |
| G7 | 15 °C 2000 m flown (rate) | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (75/100/50 %) | physics/control | tailsitter back transition passes the stall-at-speed check more often (see §3.1); F15 transition aerodynamics explains part, the rest is not isolated; tailsitter 0 → 50 % |
| G7 | 40 °C 2000 m flown (rate) | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (75/100/75 %) | physics/control | tailsitter back transition passes the stall-at-speed check more often (see §3.1); F15 transition aerodynamics explains part, the rest is not isolated; tailsitter 0 → 75 % |
| G8 | 5 m/s (rate) | tie(qp,t2p2,ts) (100/100/67 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (100/100/47 %) | physics/control, scoring rule | physics: tailsitter 67 → 53 % (wind flights: new turbulence histories F04, measured wind estimate F24) drops it from the tie; then D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tailsitter, quadplane, tilt-2p2)) |
| G8 | 6.5 m/s (rate) | tie(qp,t2p2) (100/100/20 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (100/100/30 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tailsitter, tilt-2p2, quadplane)) |
| G8 | 8 m/s (rate) | tie(qp,t2p2) (93/100/13 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (97/93/10 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (quadplane, tilt-2p2, tailsitter)) |
| G8 | 10 m/s (rate) | tie(qp,t2p2) (93/80/0 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | tie(qp,t2p2) (83/53/0 %) | scoring rule, more seeds | scoring rule: n.e. on seeds 0/5/9; 6 seeds: established tie (83/53/0 %) |
| G8 | 12 m/s (rate) | t2p2 (67/13/0 %) | tie(qp,t2p2) | t2p2 | n.e. | t2p2 (60/13/0 %) | physics/control, parameter set, scoring rule, more seeds | physics tie (60/20/0 %), parameter set tilt-2p2 (53/7/0), scoring rule n.e., 6 seeds tilt-2p2 again (60/13/0); the win is fragile |
| G8 | envelope (envelope) | tie(qp,t2p2) (10.0/10.0/3) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (8/8/3) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tailsitter, tilt-2p2, quadplane)) |
| G8 | 6.5 m/s alt loss (continuous) | tie(qp,t2p2,ts) (0.319/0.204/2.12) | tie(qp,t2p2,ts) | tie(qp,t2p2) | n.e. | n.e. (0.288/0.2/2.21) | parameter set, scoring rule | parameter set drops the tailsitter (alt loss 1.5 m vs 0.33/0.19 m, spreads disjoint); scoring rule: n.e. (value row without DOMAIN runs) |
| G8 | 6.5 m/s touchdown (continuous) | tie(qp,t2p2,ts) (0.623/0.586/0.609) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | n.e. | tie(qp,t2p2,ts) (0.624/0.594/0.608) | scoring rule, more seeds | scoring rule n.e. on 3 seeds; 6 seeds: established tie |
| G8 | 6.5 m/s energy (energy) | tie(qp,ts) (20.2/19.3/18.9) | ts | ts | ts | n.e. (22.0/20.8/19.8) | physics/control, more seeds | physics: F24 measured wind estimate raises tilt-2p2 / quadplane transition energy in wind (20.2 → 21.5, 19.3 → 20.5 Wh), tailsitter 18.9 → 18.8 Wh; 6 seeds: n.e. (value row without DOMAIN runs) |
| G9 | gust 0 envelope (envelope) | tie(qp,t2p2) (8/10.0/6.5) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (8/10.0/6.5) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tailsitter, tilt-2p2)) |
| G9 | gust 3.5 envelope (envelope) | tie(qp,t2p2) (8/8/4) | qp | qp | n.e. | tie(qp,t2p2,ts) (8/8/6.5) | physics/control, scoring rule, more seeds | physics: quadplane hold envelope 8 → 10 m/s (D) → win; scoring rule n.e. on 2 seeds; 4 seeds: established tie of all three (8/8/6.5 m/s, the envelope rule needs 2 grid steps; 4/4/4 m/s with DOMAIN-only runs as failures) |
| G9 | gust 6 envelope (envelope) | tie(qp,t2p2) (6.5/8/4) | qp | qp | n.e. | n.e. (6.5/8/4) | physics/control, scoring rule | physics: quadplane envelope 8 → 10 m/s (win); scoring rule n.e. |
| G9 | 6.5+3.5 hold (continuous) | tie(qp,t2p2,ts) (0.334/0.34/1) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | n.e. | tie(qp,t2p2,ts) (0.482/0.37/1.18) | scoring rule, more seeds | scoring rule n.e. on 2 seeds; 4 seeds: established tie |
| G9 | 6.5+6 hold (continuous) | tie(qp,t2p2) (0.52/0.398/2.38) | tie(qp,t2p2) | tie(qp,t2p2,ts) | n.e. | n.e. (0.533/0.498/2.49) | parameter set, scoring rule | parameter set: quadplane mean hold error 0.44 → 0.53 m, tailsitter tie; scoring rule n.e. |
| G9 | hold all (rate) | tie(qp,t2p2) (77/89/55 %) | qp | qp | n.e. | n.e. (79/88/57 %) | physics/control, scoring rule | physics: quadplane 89 → 94 % (D) wins; scoring rule: n.e. (load limit at 10–12 m/s and DOMAIN runs) |
| G10 | none alt loss (continuous) | tie(qp,t2p2) (0.191/0.0778/2.05) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (0.291/0.0999/0.665) | physics/control | physics F15: tailsitter calm back altitude loss 2.05 → 0.67 m (F15 report: 2.33 → 0.99 m) |
| G10 | light (rate) | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (100/100/17 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tailsitter, tilt-2p2, quadplane)) |
| G10 | light alt loss (continuous) | tie(qp,t2p2) (0.232/0.294/2.15) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | n.e. | n.e. (0.367/0.205/1.52) | physics/control, scoring rule | physics: tailsitter 2.15 → 1.74 m joins the tie; scoring rule n.e. |
| G10 | moderate (rate) | tie(qp,t2p2) (67/83/0 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) (67/83/17 %) | physics/control | physics: tailsitter 0 → 17 % (1/6; wind gain explained by F15) |
| G10 | moderate alt loss (continuous) | tie(qp,t2p2) (0.593/0.447/3.16) | tie(qp,t2p2) | tie(qp,t2p2,ts) | n.e. | n.e. (0.575/0.424/8.89) | parameter set, scoring rule | parameter set: spreads overlap → tie of three; scoring rule n.e. |
| G10 | severe alt loss (continuous) | tie(qp,t2p2) (0.915/0.621/4.42) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | n.e. | n.e. (0.695/1.4/8.23) | physics/control, scoring rule | physics: tie of three; scoring rule n.e. |
| G11 | all mismatch (rate) | tie(qp,t2p2) (100/100/50 %) | tie(qp,t2p2) | tie(qp,t2p2) | n.e. | n.e. (97/100/44 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tie (tilt-2p2, quadplane, tailsitter)) |
| G11 | sensors degraded (rate) | tie(qp,t2p2) (83/67/0 %) | tie(qp,t2p2,ts) | tie(qp,t2p2) | n.e. | n.e. (100/67/17 %) | physics/control, parameter set, scoring rule | physics: tailsitter 0 → 17 % (tie of three); parameter set: tilt-2p2 67 → 100 %; scoring rule n.e. |
| G12 | degrade 50% hover (rate) | tie(qp,t2p2,ts) (81/85/100 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | n.e. | n.e. (88/95/100 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tailsitter) |
| G12 | degrade 50% cruise (rate) | tie(qp,t2p2,ts) (81/65/100 %) | tie(qp,t2p2,ts) | tie(qp,t2p2,ts) | n.e. | n.e. (100/100/100 %) | scoring rule | D-G1 both-ways rule: with the DOMAIN-only runs (time-averaged VRS gate, D-G1b) counted as failures the decision changes (as failures: tailsitter) |

## 5. Rows new in campaign-3 (no campaign-2 counterpart)

| group | row | metric | outcome (t2p2/qp/ts) |
|---|---|---|---|
| G11 | joint draws calm | pass rate (D-G1: mission criteria, no operational-limit violation) | tie(qp,t2p2,ts) (100/100/100 %) |
| G11 | joint draws w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | n.e. (DOMAIN-only as failures: tie (tailsitter, tilt-2p2, quadplane)) (100/92/17 %) |
| G11 | joint draws all | pass rate (D-G1: mission criteria, no operational-limit violation) | n.e. (DOMAIN-only as failures: tie (tailsitter, tilt-2p2, quadplane)) (100/96/58 %) |
| G14 | servo jam front | safe-landing rate (D-G1) | n.e. (DOMAIN-only as failures: tie (tailsitter, quadplane)) (92/96/83 %) |
| G14 | servo jam cruise | safe-landing rate (D-G1) | tie(qp,t2p2,ts) (100/88/80 %) |
| G14 | servo jam back | safe-landing rate (D-G1) | tie(qp,t2p2,ts) (100/100/100 %) |
| G14 | servo slow ×0.25 front | safe-landing rate (D-G1) | n.e. (DOMAIN-only as failures: tailsitter) (97/100/100 %) |
| G14 | servo slow ×0.25 cruise | safe-landing rate (D-G1) | n.e. (DOMAIN-only as failures: tailsitter) (100/100/100 %) |
| G14 | servo slow ×0.25 back | safe-landing rate (D-G1) | n.e. (DOMAIN-only as failures: tailsitter) (100/100/100 %) |
| G14 | all servo faults | safe-landing rate (D-G1) | n.e. (DOMAIN-only as failures: tailsitter) (98/97/94 %) |
| G16 | SoC 0.25, pack 15 °C | pass rate (D-G1: mission criteria, no operational-limit violation) | tie(qp,t2p2,ts) (67/83/50 %) |
| G16 | SoC 0.25, cold-soaked −10 °C | pass rate (D-G1: mission criteria, no operational-limit violation) | tie(qp,t2p2,ts) (0/0/0 %) |
| G17 | landing T/W | moment-balanced T/W at landing | reported (1.63/1.65/1.61) |
| G17 | reserve | reserve | reported (3.14/3.34/3.66) |
| G17 | hover yaw | yaw authority fraction | reported (1.12/0.609/6) |
| G17 | +15 % mass collective | collective margin | reported (0.589/0.572/0.556) |
| G17 | end-of-conversion pitch | pitch authority fraction | reported (0.629/—/—) |
| G17 | transition worst axis | authority fraction | reported (0.629/0.095/0.544) |
| G17 | speed–pitch divergence | time to double | reported (—/—/0.555) |
| G17 | battery-limit exposure | share of flown runs | reported (0.01/0.00956/0.0071) |
| G17 | VRS exposure | share of flown runs | reported (0.517/0.453/0.0391) |
| G17 | tilt-servo load | static torque fraction | reported (0.805/—/—) |
| G17 | servo-fault outcomes | share of fault runs | reported (0.981/0.972/0.938) |

## 6. Limits of this attribution

- **Order dependence.** The chain changes one thing at a time in a fixed order (physics, parameters, rule, seeds). A
  row whose outcome needs two changes together is attributed to the step where it moved; the other order could move
  it at a different step. The A check shows that the seed extension matters little under the old rule (1 tie).
- **Physics is attributed as a group.** Only the F15 switches, the wind estimator and the wing-borne allocation policy
  can be toggled; F01/F03/F04/F07/F19/F24 and the controller model updates cannot. Where a single fix is named, the
  evidence is either a toggle re-flight (§3.1 table) or an engineer's before/after number that matches the D run
  (F19). Six of the tailsitter's calm back-transition gains are not isolated.
- **D keeps the new grid machinery.** D flies the campaign-2 grid through the campaign-3 code (status gating, cache
  keys, G6 reference flights with identical plan definitions). Its rows are scored with the old rule, so the gating
  does not enter its outcomes.
- **Seed effects.** At 2–3 seeds per cell many rate rows sit near the Wilson-overlap boundary; a single run can move a
  tie. The appended seeds were chosen before the run (`README.md`).

## 7. Appendix: all 144 campaign-2 rows, old vs new

| group | row | rule | old: outcome (t2p2/qp/ts; winning margin) | new: outcome (t2p2/qp/ts; winning margin) | same |
|---|---|---|---|---|---|
| G1 | payload 0 kg | energy | tie(qp,t2p2) (164.4/166.4/175.2) | tie(qp,t2p2) (169.1/169.7/179.4) | yes |
| G1 | payload 0.5 kg | energy | tie(qp,t2p2) (170.4/172.9/180.3) | tie(qp,t2p2) (174.9/176.0/184.3) | yes |
| G1 | payload 1 kg | energy | tie(qp,t2p2) (176.9/180.0/186.4) | tie(qp,t2p2) (181.2/182.8/190.1) | yes |
| G1 | payload 1.5 kg | energy | tie(qp,t2p2) (184.0/187.7/193.6) | tie(qp,t2p2) (188.0/190.2/196.7) | yes |
| G1 | payload 2 kg | energy | tie(qp,t2p2) (191.6/196.0/201.9) | tie(qp,t2p2) (195.3/198.1/204.5) | yes |
| G1 | payload 2.5 kg | energy | tie(qp,t2p2) (199.8/204.9/211.3) | tie(qp,t2p2) (203.2/206.6/213.2) | yes |
| G1 | payload 3 kg | energy | tie(qp,t2p2) (208.6/214.5/228.2) | tie(qp,t2p2) (211.7/214.3/228.2) | yes |
| G1 | payload 0 kg flown | rate | tie(qp,t2p2) (100/100/0 %) | n.e. (100/100/0 %) | **no** |
| G1 | payload 1.5 kg flown | rate | tie(qp,t2p2) (100/100/42 %) | tie(qp,t2p2,ts) (100/100/58 %) | **no** |
| G1 | payload 2.5 kg flown | rate | tie(qp,t2p2) (100/100/50 %) | n.e. (100/100/50 %) | **no** |
| G1 | payload 3 kg flown | rate | tie(qp,t2p2) (100/100/33 %) | n.e. (100/100/17 %) | **no** |
| G2 | growth +0 % | energy | tie(qp,t2p2) (184.0/187.7/193.6) | tie(qp,t2p2) (188.0/190.2/196.7) | yes |
| G2 | growth +5 % | energy | tie(qp,t2p2) (187.2/191.4/196.7) | tie(qp,t2p2) (191.1/193.7/199.7) | yes |
| G2 | growth +10 % | energy | tie(qp,t2p2) (190.7/195.3/199.9) | tie(qp,t2p2) (194.4/197.4/202.8) | yes |
| G2 | growth +15 % | energy | tie(qp,t2p2) (194.1/199.3/203.2) | tie(qp,t2p2) (197.7/201.2/205.8) | yes |
| G2 | growth +20 % | energy | tie(qp,t2p2) (197.7/203.4/206.7) | tie(qp,t2p2) (201.2/205.2/209.0) | yes |
| G2 | growth +30 % | energy | t2p2 (205.2/212.2/213.6; 3.4 %) | tie(qp,t2p2) (208.4/212.0/215.5) | **no** |
| G2 | growth +0 % flown | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G2 | growth +15 % flown | rate | tie(qp,t2p2) (100/100/17 %) | tie(qp,t2p2,ts) (100/100/50 %) | **no** |
| G2 | growth +30 % flown | rate | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2,ts) (100/100/50 %) | **no** |
| G3 | 6S3P | energy | tie(qp,t2p2,ts) (48.6/48.5/47.6) | tie(qp,t2p2,ts) (47.4/47.8/46.7) | yes |
| G3 | 6S4P | energy | tie(qp,t2p2) (67.1/66.1/64.6) | tie(qp,t2p2) (65.8/65.4/63.7) | yes |
| G3 | 6S5P | energy | tie(qp,t2p2) (84.5/82.2/80.3) | tie(qp,t2p2) (83.1/81.7/79.5) | yes |
| G3 | 6S6P | energy | t2p2 (100.8/96.9/94.7; 4.0 %) | tie(qp,t2p2) (99.3/96.6/94.2) | **no** |
| G3 | 6S3P flown | rate | tie(qp,t2p2,ts) (100/100/100 %) | tie(qp,t2p2,ts) (100/100/100 %) | yes |
| G3 | 6S6P flown | rate | tie(qp,t2p2,ts) (100/100/33 %) | tie(qp,t2p2,ts) (100/100/100 %) | yes |
| G4 | scale ×0.85 | energy | tie(qp,t2p2) (181.5/185.4/191.2) | tie(qp,t2p2) (184.4/186.5/192.2) | yes |
| G4 | scale ×0.92 | energy | tie(qp,t2p2) (181.7/185.0/191.4) | tie(qp,t2p2) (185.1/186.1/193.5) | yes |
| G4 | scale ×1 | energy | tie(qp,t2p2) (184.0/187.7/193.6) | tie(qp,t2p2) (188.0/190.2/196.7) | yes |
| G4 | scale ×1.08 | energy | tie(qp,t2p2) (188.1/192.5/197.5) | tie(qp,t2p2) (192.5/195.7/201.7) | yes |
| G4 | scale ×1.15 | energy | tie(qp,t2p2) (192.9/198.2/202.1) | tie(qp,t2p2) (197.8/201.9/207.2) | yes |
| G4 | span -0.3 m | energy | tie(qp,t2p2) (190.8/196.2/203.2) | tie(qp,t2p2) (194.2/197.9/204.8) | yes |
| G4 | span -0.15 m | energy | tie(qp,t2p2) (186.9/191.3/197.4) | tie(qp,t2p2) (190.6/193.5/200.0) | yes |
| G4 | span +0 m | energy | tie(qp,t2p2) (184.0/187.7/193.6) | tie(qp,t2p2) (188.0/190.2/196.7) | yes |
| G4 | span +0.15 m | energy | tie(qp,t2p2) (181.7/184.8/191.3) | tie(qp,t2p2) (186.0/187.7/194.8) | yes |
| G4 | span +0.3 m | energy | tie(qp,t2p2) (180.1/182.7/189.6) | tie(qp,t2p2) (184.5/185.8/193.6) | yes |
| G4 | scale ×0.85 flown | rate | tie(qp,t2p2) (100/100/0 %) | n.e. (0/100/17 %) | **no** |
| G4 | scale ×1.15 flown | rate | tie(qp,t2p2,ts) (100/100/67 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G4 | span -0.3 m flown | rate | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2,ts) (100/100/33 %) | **no** |
| G4 | span +0.3 m flown | rate | tie(qp,t2p2) (100/100/17 %) | tie(qp,t2p2,ts) (100/100/50 %) | **no** |
| G5 | 13 m/s | energy | t2p2 (3.69/3.93/4.05; 6.3 %) | t2p2 (3.69/3.83/—; 3.8 %) | yes |
| G5 | 14 m/s | energy | tie(t2p2,ts) (3.55/3.72/3.65) | tie(t2p2,ts) (3.57/3.67/3.59) | yes |
| G5 | 15 m/s | energy | tie(t2p2,ts) (3.5/3.63/3.54) | tie(qp,t2p2,ts) (3.53/3.6/3.5) | **no** |
| G5 | 16 m/s | energy | tie(t2p2,ts) (3.5/3.61/3.51) | tie(t2p2,ts) (3.56/3.64/3.5) | yes |
| G5 | 17 m/s | energy | tie(t2p2,ts) (3.56/3.66/3.53) | tie(t2p2,ts) (3.64/3.71/3.56) | yes |
| G5 | 18 m/s | energy | tie(t2p2,ts) (3.66/3.75/3.6) | tie(t2p2,ts) (3.76/3.82/3.65) | yes |
| G5 | 19 m/s | energy | tie(t2p2,ts) (3.79/3.89/3.7) | ts (3.91/3.98/3.78; 3.5 %) | **no** |
| G5 | 20 m/s | energy | ts (3.96/4.06/3.83; 3.2 %) | ts (4.1/4.17/3.94; 4.0 %) | yes |
| G5 | 21 m/s | energy | ts (4.15/4.26/3.99; 3.9 %) | ts (4.31/4.39/4.12; 4.6 %) | yes |
| G5 | 22 m/s | energy | ts (4.37/4.49/4.18; 4.6 %) | ts (4.55/4.64/4.33; 5.1 %) | yes |
| G5 | 23 m/s | energy | ts (4.61/4.74/4.38; 5.3 %) | ts (4.81/4.91/4.56; 5.6 %) | yes |
| G5 | 24 m/s | energy | ts (4.88/5.02/4.6; 5.9 %) | ts (5.1/5.21/4.81; 6.1 %) | yes |
| G5 | best endurance | energy | t2p2 (81.3/77.4/73.9; 5.0 %) | tie(qp,t2p2) (80.7/78.9/72.6) | **no** |
| G5 | best range | energy | tie(t2p2,ts) (69.9/68.4/71.7) | ts (69.2/68.9/71.5; 3.3 %) | **no** |
| G5 | 15 m/s flown | rate | tie(qp,t2p2,ts) (100/100/100 %) | tie(qp,t2p2,ts) (100/100/100 %) | yes |
| G5 | 17 m/s flown | rate | tie(qp,t2p2,ts) (100/100/100 %) | tie(qp,t2p2,ts) (100/100/100 %) | yes |
| G5 | 20 m/s flown | rate | tie(qp,t2p2,ts) (100/100/100 %) | tie(qp,t2p2,ts) (100/100/100 %) | yes |
| G5 | 22 m/s flown | rate | tie(qp,t2p2,ts) (100/100/0 %) | tie(qp,t2p2,ts) (100/100/0 %) | yes |
| G6 | reference | energy | tie(qp,t2p2) (183.9/187.8/192.6) | tie(qp,t2p2) (187.8/190.3/195.7) | yes |
| G6 | short-hop | energy | tie(qp,ts) (77.4/76.5/74.8) | tie(qp,t2p2,ts) (78.9/77.7/76.8) | **no** |
| G6 | delivery | energy | tie(qp,ts) (105.4/103.8/101.4) | tie(qp,t2p2,ts) (107.4/105.4/104.3) | **no** |
| G6 | inspection | energy | ts (187.7/182.6/176.1; 3.7 %) | tie(qp,ts) (191.3/185.7/181.8) | **no** |
| G6 | survey | energy | tie(qp,t2p2) (216.2/222.3/247.4) | tie(qp,t2p2) (218.8/221.4/250.0) | yes |
| G6 | dash | energy | ts (193.8/197.9/183.9; 5.4 %) | ts (201.3/204.0/190.3; 5.8 %) | yes |
| G6 | go-around | energy | tie(qp,t2p2) (187.9/191.9/196.3) | tie(qp,t2p2) (191.8/194.4/199.6) | yes |
| G6 | max-range | energy | tie(t2p2,ts) (74.0/72.2/74.8) | tie(qp,t2p2,ts) (73.2/72.6/73.9) | **no** |
| G6 | max-range cold | energy | tie(t2p2,ts) (62.7/61.7/63.9) | tie(qp,t2p2,ts) (63.5/63.3/64.0) | **no** |
| G6 | hover-only | energy | ts (14.6/15.4/16.9; 9.8 %) | ts (14.2/15.0/16.2; 8.1 %) | yes |
| G6 | hover-only cold | energy | ts (14.3/15.0/16.4; 9.5 %) | ts (14.0/14.8/15.9; 7.9 %) | yes |
| G7 | -10 °C 0 m | energy | ts (45.9/47.8/49.8; 4.2 %) | tie(qp,ts) (48.4/51.8/51.5) | **no** |
| G7 | -10 °C 1000 m | energy | ts (42.1/45.8/48.8; 6.5 %) | ts (44.6/49.4/52.6; 6.5 %) | yes |
| G7 | -10 °C 2000 m | energy | ts (37.4/41.1/46.9; 14.1 %) | ts (40.1/44.5/51.2; 15.1 %) | yes |
| G7 | -10 °C 3000 m | energy | ts (31.8/35.5/42.5; 19.5 %) | ts (34.7/39.0/46.3; 18.6 %) | yes |
| G7 | 0 °C 0 m | energy | tie(qp,t2p2) (60.0/59.3/58.1) | tie(qp,t2p2,ts) (59.3/59.2/57.7) | **no** |
| G7 | 0 °C 1000 m | energy | tie(qp,t2p2,ts) (60.4/60.0/59.2) | tie(qp,t2p2,ts) (60.2/60.2/59.2) | yes |
| G7 | 0 °C 2000 m | energy | tie(qp,t2p2,ts) (58.7/59.4/59.4) | tie(qp,t2p2,ts) (60.0/60.2/60.0) | yes |
| G7 | 0 °C 3000 m | energy | ts (55.2/56.2/58.5; 4.1 %) | tie(qp,ts) (57.1/58.7/59.9) | **no** |
| G7 | 15 °C 0 m | energy | tie(qp,t2p2) (67.1/66.1/64.6) | tie(qp,t2p2) (65.8/65.4/63.7) | yes |
| G7 | 15 °C 1000 m | energy | tie(qp,t2p2) (67.8/66.7/65.6) | tie(qp,t2p2,ts) (66.8/66.4/65.2) | **no** |
| G7 | 15 °C 2000 m | energy | tie(qp,t2p2,ts) (67.5/66.2/65.7) | tie(qp,t2p2,ts) (66.9/66.3/66.0) | yes |
| G7 | 15 °C 3000 m | energy | tie(qp,t2p2,ts) (66.1/64.4/64.7) | tie(qp,t2p2,ts) (65.9/65.0/65.7) | yes |
| G7 | 25 °C 0 m | energy | tie(qp,t2p2) (70.8/69.7/68.2) | tie(qp,t2p2) (69.1/68.6/66.9) | yes |
| G7 | 25 °C 1000 m | energy | tie(qp,t2p2) (71.4/70.1/69.0) | tie(qp,t2p2,ts) (70.0/69.4/68.3) | **no** |
| G7 | 25 °C 2000 m | energy | tie(qp,t2p2,ts) (70.8/69.3/68.9) | tie(qp,t2p2,ts) (70.0/69.1/68.9) | yes |
| G7 | 25 °C 3000 m | energy | tie(t2p2,ts) (69.3/67.1/67.6) | tie(qp,t2p2,ts) (68.8/67.5/68.3) | **no** |
| G7 | 40 °C 0 m | energy | tie(qp,t2p2) (74.7/73.4/71.7) | tie(qp,t2p2) (72.6/72.0/70.2) | yes |
| G7 | 40 °C 1000 m | energy | tie(qp,t2p2) (75.0/73.4/72.3) | tie(qp,t2p2,ts) (73.3/72.5/71.5) | **no** |
| G7 | 40 °C 2000 m | energy | tie(qp,t2p2) (74.1/72.2/71.9) | tie(qp,t2p2,ts) (73.0/71.8/71.8) | **no** |
| G7 | 40 °C 3000 m | energy | tie(t2p2,ts) (72.1/69.5/70.2) | tie(qp,t2p2,ts) (71.3/69.7/70.7) | **no** |
| G7 | -10 °C 0 m flown | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (50/50/50 %) | yes |
| G7 | 40 °C 0 m flown | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G7 | 15 °C 2000 m flown | rate | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2,ts) (75/100/50 %) | **no** |
| G7 | 40 °C 2000 m flown | rate | tie(qp,t2p2) (100/100/0 %) | tie(qp,t2p2,ts) (75/100/75 %) | **no** |
| G7 | 40 °C 3000 m flown | rate | tie(qp,t2p2,ts) (100/100/25 %) | tie(qp,t2p2,ts) (75/100/50 %) | yes |
| G8 | 0 m/s | rate | tie(qp,t2p2,ts) (100/100/100 %) | tie(qp,t2p2,ts) (100/100/100 %) | yes |
| G8 | 3 m/s | rate | tie(qp,t2p2,ts) (100/100/80 %) | tie(qp,t2p2,ts) (100/100/93 %) | yes |
| G8 | 5 m/s | rate | tie(qp,t2p2,ts) (100/100/67 %) | n.e. (100/100/47 %) | **no** |
| G8 | 6.5 m/s | rate | tie(qp,t2p2) (100/100/20 %) | n.e. (100/100/30 %) | **no** |
| G8 | 8 m/s | rate | tie(qp,t2p2) (93/100/13 %) | n.e. (97/93/10 %) | **no** |
| G8 | 10 m/s | rate | tie(qp,t2p2) (93/80/0 %) | tie(qp,t2p2) (83/53/0 %) | yes |
| G8 | 12 m/s | rate | t2p2 (67/13/0 %) | t2p2 (60/13/0 %) | yes |
| G8 | envelope | envelope | tie(qp,t2p2) (10.0/10.0/3) | n.e. (8/8/3) | **no** |
| G8 | 6.5 m/s alt loss | continuous | tie(qp,t2p2,ts) (0.319/0.204/2.12) | n.e. (0.288/0.2/2.21) | **no** |
| G8 | 10 m/s alt loss | continuous | tie(qp,t2p2,ts) (0.289/0.339/2.11) | tie(qp,t2p2,ts) (0.257/0.285/2.8) | yes |
| G8 | 6.5 m/s touchdown | continuous | tie(qp,t2p2,ts) (0.623/0.586/0.609) | tie(qp,t2p2,ts) (0.624/0.594/0.608) | yes |
| G8 | 6.5 m/s energy | energy | tie(qp,ts) (20.2/19.3/18.9) | n.e. (22.0/20.8/19.8) | **no** |
| G9 | gust 0 envelope | envelope | tie(qp,t2p2) (8/10.0/6.5) | n.e. (8/10.0/6.5) | **no** |
| G9 | gust 3.5 envelope | envelope | tie(qp,t2p2) (8/8/4) | tie(qp,t2p2,ts) (8/8/6.5) | **no** |
| G9 | gust 6 envelope | envelope | tie(qp,t2p2) (6.5/8/4) | n.e. (6.5/8/4) | **no** |
| G9 | 6.5+3.5 hold | continuous | tie(qp,t2p2,ts) (0.334/0.34/1) | tie(qp,t2p2,ts) (0.482/0.37/1.18) | yes |
| G9 | 10+3.5 hold | continuous | tie(qp,t2p2,ts) (6.61/1.34/63.0) | tie(qp,t2p2,ts) (7.54/0.907/34.3) | yes |
| G9 | 6.5+6 hold | continuous | tie(qp,t2p2) (0.52/0.398/2.38) | n.e. (0.533/0.498/2.49) | **no** |
| G9 | hold all | rate | tie(qp,t2p2) (77/89/55 %) | n.e. (79/88/57 %) | **no** |
| G10 | none | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/83 %) | yes |
| G10 | none alt loss | continuous | tie(qp,t2p2) (0.191/0.0778/2.05) | tie(qp,t2p2,ts) (0.291/0.0999/0.665) | **no** |
| G10 | light | rate | tie(qp,t2p2) (100/100/0 %) | n.e. (100/100/17 %) | **no** |
| G10 | light alt loss | continuous | tie(qp,t2p2) (0.232/0.294/2.15) | n.e. (0.367/0.205/1.52) | **no** |
| G10 | moderate | rate | tie(qp,t2p2) (67/83/0 %) | tie(qp,t2p2,ts) (67/83/17 %) | **no** |
| G10 | moderate alt loss | continuous | tie(qp,t2p2) (0.593/0.447/3.16) | n.e. (0.575/0.424/8.89) | **no** |
| G10 | severe | rate | tie(qp,t2p2,ts) (0/17/0 %) | tie(qp,t2p2,ts) (0/0/0 %) | yes |
| G10 | severe alt loss | continuous | tie(qp,t2p2) (0.915/0.621/4.42) | n.e. (0.695/1.4/8.23) | **no** |
| G11 | mass+15% | rate | tie(qp,t2p2,ts) (100/100/67 %) | tie(qp,t2p2,ts) (83/100/33 %) | yes |
| G11 | thrust−8% | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G11 | CG 3 cm fwd | rate | tie(qp,t2p2,ts) (100/100/33 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G11 | CG 3 cm aft | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/33 %) | yes |
| G11 | inertia+20% | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G11 | inertia−20% | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G11 | all mismatch | rate | tie(qp,t2p2) (100/100/50 %) | n.e. (97/100/44 %) | **no** |
| G11 | sensors ideal | rate | tie(qp,t2p2,ts) (100/100/25 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G11 | sensors realistic | rate | tie(qp,t2p2,ts) (100/100/50 %) | tie(qp,t2p2,ts) (100/100/50 %) | yes |
| G11 | sensors degraded | rate | tie(qp,t2p2) (83/67/0 %) | n.e. (100/67/17 %) | **no** |
| G12 | fail hover | rate | tie(qp,t2p2,ts) (12/20/0 %) | tie(qp,t2p2,ts) (6/20/0 %) | yes |
| G12 | fail front | rate | tie(qp,t2p2,ts) (6/20/0 %) | tie(qp,t2p2,ts) (25/20/0 %) | yes |
| G12 | fail cruise | rate | tie(qp,t2p2,ts) (19/20/0 %) | tie(qp,t2p2,ts) (25/20/0 %) | yes |
| G12 | fail back | rate | tie(qp,t2p2,ts) (12/20/0 %) | tie(qp,t2p2,ts) (31/20/0 %) | yes |
| G12 | degrade 50% hover | rate | tie(qp,t2p2,ts) (81/85/100 %) | n.e. (88/95/100 %) | **no** |
| G12 | degrade 50% cruise | rate | tie(qp,t2p2,ts) (81/65/100 %) | n.e. (100/100/100 %) | **no** |
| G12 | all motor failures | rate | tie(qp,t2p2) (12/20/0 %) | tie(qp,t2p2) (22/20/0 %) | yes |
| G13 | -10 °C cold-soaked | energy | tie(qp,t2p2) (58.3/57.7/56.4) | tie(qp,t2p2) (58.0/57.7/56.2) | yes |
| G13 | -10 °C pre-warmed +20 °C | energy | tie(qp,t2p2) (60.6/59.9/58.5) | tie(qp,t2p2) (59.8/59.6/57.9) | yes |
| G13 | 0 °C cold-soaked | energy | tie(qp,t2p2) (63.2/62.3/60.7) | tie(qp,t2p2) (62.1/61.8/60.1) | yes |
| G13 | 0 °C pre-warmed +20 °C | energy | tie(qp,t2p2) (64.3/63.3/61.8) | tie(qp,t2p2) (63.1/62.8/61.0) | yes |
| G13 | 40 °C hover ΔT | energy | ts (5.83/5.26/4.46; 17.9 %) | ts (6.06/5.46/4.66; 17.1 %) | yes |
| G13 | 40 °C hover flown | energy | ts (6.7/6.1/5.21; 17.2 %) | ts (6.98/6.32/5.42; 16.7 %) | yes |
