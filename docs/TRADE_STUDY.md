# Sky 3-1 configuration trade study

> **Status: current** (as of 2026-12-25, code `4fc7756`). Covers the **seven presets** only: one set of physics, missions and environment for all, scored under four weight profiles, with the SKY3 requirement checks. Results generated 2026-12-24 on the audited physics. Code changes since then (the motor-placement study) are switched off for the presets, so the numbers stand; see [Reproducing](#reproducing) before you re-run it. The motor-placement variants of tilt-2p2 are compared in [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md), and the wide-coverage comparison of the three main designs is [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md).

This explains how the seven presets were compared, what came out, and what the team still has to decide. All numbers are from [trade-study/results.md](trade-study/results.md) / `results.json` and [validation/](validation/) unless a line says otherwise.

**Corrected physics (December 2026).** Every number below was regenerated after the physics-audit fixes (findings F01–F29 of [PHYSICS_AUDIT.md](PHYSICS_AUDIT.md), see [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md)), the gap fixes decided after the integration review (D-G1 scoring, D-G1b time-averaged VRS gate, D-G7 estimator resets, D-G17 tilt-wing stall reference, prop-strike-free tilt ranges) and on the single best-estimate parameter set of [PARAMETER_SET.md](PARAMETER_SET.md) (D-G2). [Old vs new](#old-vs-new-corrected-physics) lists every change of more than 1 % against the previous study (commit dd254aa, the physics audited at f834703) with its cause. The design-level input uncertainty is in [uncertainty/](uncertainty/README.md): read the decision guide together with it.

Short names used below: tilt-2p2, quadplane, tailsitter (`tailsitter-quad`), tilt-quad, tilt-tri, Osprey, tilt-wing (`tiltwing-tandem`). **HF** = hard requirement failure.

- [Method](#method)
- [Results](#results)
- [Old vs new (corrected physics)](#old-vs-new-corrected-physics)
- [Compliance matrix](#compliance-matrix)
- [Sensitivity and rank robustness](#sensitivity-and-rank-robustness)
- [Extra hover and transitions](#extra-hover-and-transition-exposure-unscored)
- [Partial-conversion cruise](#partial-conversion-cruise-variant-unscored)
- [Cold corner](#cold-corner)
- [Decision guide](#decision-guide)

## Method

### Common ground

| Item | Same for every design |
|---|---|
| Physics and controller code | one 6-DOF model, one controller (per-preset gains and schedules where the airframe needs them); in airplane mode every design flies on its control surfaces, with differential thrust only where the surfaces are too weak (`control.fwDiffThrust: 'auto'`, [verification/cruise-control.md](verification/cruise-control.md)) |
| Pack | 24 Molicel P45B cells (6S4P; Osprey 8S3P) |
| Payload | 1.5 kg |
| Environment | 15 °C field, calm, for energy figures; wind and temperature cases as stated |
| Avionics | 30 W hotel load |
| Parameters | the single best-estimate set of [PARAMETER_SET.md](PARAMETER_SET.md) (D-G2); input uncertainty in [uncertainty/](uncertainty/README.md) |

- **Trim** is solved against the full simulation model, not a separate simplified formula set.
- **Flown missions**: a transition-test mission (take-off to 30 m, 4 s hold, front transition, 30 s cruise, back transition, 4 s hold, landing) and hover-gust missions (40 s position hold in 6.5 m/s mean wind + Dryden turbulence + a 3.5 m/s, 3 s discrete gust, from 90° and 0°, turbulence seeds 0, 5, 9, 13). These are the same scenarios as the `gust` / `gust0` cases of `scripts/validate.js`.
- Flown energy missions use the realistic sensor model **without** the pitot scale error. One random draw of a zero-mean calibration error would make every design fly about 2.6 % slow. The validation matrix keeps the draws.

### Reference mission

`E_mission` = take-off and climb to 30 m + 4 s hold + front transition + **45 min cruise at the design cruise speed** (17 m/s; tailsitter 18 m/s) + back transition + 4 s hold + descent and landing. Calm air, field temperature.

VTOL segments are flown. Cruise is the trimmed cruise power extended to 45 min.

`battery margin = (energy available above the 20 % reserve / E_mission) − 1`

**Endurance** is a different figure: cruise minutes at design speed after 90 s of hover and both transitions, keeping a 20 % reserve. The SKY3-001 figure holds the pack at the field temperature; the −10 °C figures use the lumped pack thermal model (self-heating).

### Criteria and normalisation

Each criterion gives a score `s` from 0 to 1. Then `score = 100 · Σ w·s / Σ w`.

| Criterion | Normalisation | s = 0 | s = 1 |
|---|---|---|---|
| missionEnergy | relative: `best / x` | — | best design |
| hoverPower, transitionEnergy, complexity, mass | relative: `best / x` | — | best design |
| endurance, enduranceCold | threshold | 45 min | 90 min |
| twMargin (moment-balanced T/W, worst temperature) | threshold | 1.3 | 1.8 |
| windMargin (10 m/s wind hover thrust margin, worst orientation) | threshold | 0 | 0.4 |
| gustHold (controller hold error on its own navigation estimate; worse of side / head-on, mean of 4 seeds) | log scale | 4 m | 0.25 m |
| transitionRobustness (D-G1 pass fraction of the closed-loop sweep's transitions in wind from 0°/90°/180°) | threshold | 0 | 1 |
| transport | pass / fail | does not fit | fits |

Relative scoring keeps proportions: 5 % more energy scores about 0.95, not 0.

Log scale for gust hold: `s = ln(4 m / x) / ln(4 m / 0.25 m)`, so 0.5 m scores 0.75, 1 m 0.5 and 2 m 0.25. The scored value excludes the GNSS/EKF position drift of the realistic sensor model (about 0.4 to 0.5 m, with the same statistics for every design), which would otherwise hide the differences between designs. SKY3-009b grading and the > 4 m hard fail use the worst **true** position error of any single run, drift included.

transitionRobustness comes from `docs/validation/robustness-seeds.json`, written by `scripts/validate.js --seeds`, not from the study's own missions. It is scored only when that file was generated by the current code (its recorded code hash matches); otherwise it drops out of every weight sum and the results say so. Runs are counted by lead decision D-G1: a run passes on its pre-registered mission criteria; an operational-limit or load-factor violation is never a pass; a run whose only flag is the rotor model domain (DOMAIN only, e.g. the time-averaged VRS gate of D-G1b) is scored on its mission criteria. The results also give the strict count (DOMAIN-only runs as fails) and re-score the robustness profile with it; a verdict that changes is reported as not established.

Complexity index = `rotors + 1.5·tilt servos + 0.5·tilting wings + 0.25·surface servos`.

### Weight profiles

| Profile | Weights | Rationale |
|---|---|---|
| **efficiency** | missionEnergy 0.75, enduranceCold 0.25 | the team's stated priority, see below |
| balanced | endurance 0.30, gustHold 0.15, complexity 0.15, hoverPower 0.10, transitionEnergy 0.10, mass 0.10, transport 0.10 | default weights from the specification |
| robustness | gustHold 0.25, transitionRobustness 0.25, twMargin 0.20, windMargin 0.15, enduranceCold 0.15 | can it cope with wind, cold and disturbances |
| simplicity | complexity 0.50, mass 0.25, transport 0.25 | build and maintenance effort |

**Why efficiency is mission energy plus cold endurance.** Mission energy already contains the hover time and both transitions, in the proportion the mission flies them. Adding hover power or transition energy as separate criteria would count them twice. Cold-soaked endurance adds the energy margin at the requirement's cold corner, which mission energy at 15 °C does not show. Extra hover or go-arounds are reported separately and not scored.

The weights are a choice. [Rank robustness](#sensitivity-and-rank-robustness) shows how much the winner depends on them.

### Hard-fail rules

A design with any hard failure ranks behind all designs without one. Its score is unchanged.

| Requirement | Hard fail when |
|---|---|
| SKY3-001 | field-temperature endurance < 45 min |
| SKY3-002 | transition mission fails or crashes |
| SKY3-004 | flight load > 2.5 g |
| SKY3-007 | static margin ≤ 0, or CG outside the hover thrust polygon |
| SKY3-008 | −10 °C endurance < 45 min even with a pre-warmed (+20 °C) pack, or moment-balanced T/W at the worst temperature < 1.3 |
| SKY3-009 | static T/W < 1.8; true gust-hold error > 4 m in any run, or a crash; no steady hover trim in 10 m/s wind in any orientation |
| SKY3-012, 014, 017, 019 | prop clearance, trunk transport, payload, payload footprint not met |
| SKY3-020 | touchdown > 1.5 m/s |

## Results

### Power efficiency

| Design | MTOW kg | Mission Wh | vs best | VTOL Wh | Cruise Wh | Cruise W | Hover W | Transition Wh | Battery margin |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | 8.14 | 187.6 | — | 20.7 | 167 | 222 | 1117 | 2.91 | +47 % |
| quadplane (HF) | 8.16 | 190.2 | +1.4 % | 19.8 | 170 | 227 | 1060 | 2.94 | +46 % |
| tailsitter (HF) | 7.32 | 195.6 | +4.3 % | 17.9 | 178 | 237 | 980 | 2.56 | +43 % |
| tilt-quad (HF) | 8.63 | 208.3 | +11 % | 23.7 | 185 | 246 | 1259 | 3.74 | +30 % |
| tilt-tri (HF) | 8.07 | 225.4 | +20 % | 21.7 | 204 | 271 | 1165 | 3.13 | +21 % |
| Osprey (HF) | 8.08 | 247.6 | +32 % | 25.6 | 222 | 296 | 1370 | 4.01 | +8 % |
| tilt-wing (HF) | 8.47 | 252.3 | +34 % | 23.9 | 228 | 304 | 1121 | 6.21 | +8 % |

Cruise is about 89 to 91 % of mission energy, so cruise power decides the order.

**Two sets of mission-energy numbers.** This table is the full study: the take-off, transitions and landing are flown. The quick, trim-only study (`--quick`, also used by [PARAMETER_SET.md](PARAMETER_SET.md), the [uncertainty study](uncertainty/README.md) and the summary of [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md)) estimates those segments from the power curve and gives 188.0 / 190.2 / 196.7 Wh for tilt-2p2 / quadplane / tailsitter. The two differ by up to 1.1 Wh (0.6 %) and give the same order.

The study re-flies the full 45-minute mission for the top three on every run (`--spot-checks`): tilt-2p2 187.9 Wh, quadplane 190.4 Wh and tailsitter 195.8 Wh, within 0.11 % of the table. Flown steady cruise matched the trim to 0.1 W (222.5 / 226.9 / 236.7 W).

### Endurance, authority and disturbance rejection

| Design | Endurance 15 °C min | −10 °C soaked / pre-warmed | Static T/W | Balanced T/W worst | 10 m/s wind margin | Gust hold, controller m (scored) | True drift, worst run m (graded) | Wind transitions (D-G1) | Complexity |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | 65.9 | 58.0 / 59.9 | 1.83 | 1.38 | 0.11 | 0.54 | 0.93 | 12/12 (strict 0/12) | 8.0 |
| quadplane | 65.4 | 57.7 / 59.6 | 1.76 | 1.47 | 0.05 | 0.47 | 0.80 | 12/12 (strict 0/12) | 6.0 |
| tailsitter | 63.9 | 56.3 / 58.1 | 1.77 | 1.46 | 0.00 | 2.11 | 4.08 | 5/12 | 4.5 |
| tilt-quad | 57.3 | 50.8 / 52.8 | 1.66 | 1.35 | 0.03 | 0.36 | 0.80 | 12/12 (strict 0/12) | 11.0 |
| tilt-tri | 53.1 | 47.0 / 48.8 | 1.73 | 1.21 | 0.40 | 0.36 | 0.79 | 10/12 (strict 0/12) | 8.5 |
| Osprey | 46.4 | 40.8 / 42.8 | 1.88 | 1.56 | 0.31 | 1.14 | 2.53 | 8/12 (strict 0/12) | 6.5 |
| tilt-wing | 47.1 | 42.9 / 44.6 | 1.86 | 1.48 | 0.18 | 0.60 | 0.87 | 1/12 | 9.0 |

**Reading gust hold.** "Controller" is the scored value: the maximum hold error measured on the aircraft's own navigation estimate, in the worse of the side-on and head-on directions, averaged over the four turbulence seeds. "True drift" is the real position error, which adds the simulated GNSS/EKF drift. SKY3-009b grades the worst single true run against a 2 m target and a 4 m fail limit. Five designs are within 0.36 to 0.60 m on the controller metric. Do not read much into differences of a few centimetres between them: there are only four seeds. The tailsitter (2.11 m head-on, wing broadside to the wind; its four head-on runs gave 1.08, 4.08, 0.83 and 2.41 m of true drift) and the Osprey (1.14 m side-on) stand apart.

**Wind transitions** (closed-loop sweep `docs/validation/robustness-seeds.json`, generated 2026-12-24T01:05:09.958Z, seeds 0, 5, 9, 13: 6.5 m/s steady wind plus turbulence from 0°, 90° and 180°, 12 runs per design). The sweep was generated by the current code (code hash c8c0c18b45ad3be6), so the D-G1 pass fraction is scored as transitionRobustness in the robustness profile. 54 runs are DOMAIN only: they meet every mission criterion, and their only flag is the time-averaged VRS gate (rotor-vrs, D-G1b). "strict" counts them as fails, which would leave tilt-2p2, quadplane, tilt-quad, tilt-tri and Osprey at 0/12. D-G1 both-ways check: with the strict count, rank 1 of the robustness profile is tilt-2p2 with hard fails last (the verdict stands) and tilt-tri on score alone, against tilt-tri with the D-G1 count (stands).

### Scores and ranks (HF ranked last)

| Design | balanced | efficiency | robustness | simplicity |
|---|---:|---:|---:|---:|
| tilt-2p2 | **69.7 (1)** | **82.2 (1)** | **54.5 (1)** | **75.6 (1)** |
| quadplane (HF) | 73.4 (2) | 81.1 (2) | 57.4 (3) | 84.9 (3) |
| tailsitter (HF) | 71.1 (3) | 78.3 (3) | 26.2 (7) | 100.0 (2) |
| tilt-quad (HF) | 60.4 (5) | 70.8 (4) | 51.5 (4) | 66.7 (7) |
| tilt-tri (HF) | 62.1 (4) | 63.5 (5) | 58.3 (2) | 74.1 (5) |
| Osprey (HF) | 50.7 (6) | 56.8 (6) | 49.9 (5) | 82.3 (4) |
| tilt-wing (HF) | 50.7 (7) | 55.8 (7) | 32.9 (6) | 71.6 (6) |

- tilt-2p2 is the only design without a hard failure, so it ranks first in every profile. That is a statement about hard fails, not about scores.
- On score alone (hard fails ignored) the profile leaders are: balanced quadplane 73.4 (next tailsitter 71.1); efficiency tilt-2p2 82.2 (next quadplane 81.1); robustness tilt-tri 58.3 (next quadplane 57.4); simplicity tailsitter 100.0 (next quadplane 84.9).
- The quadplane and tailsitter hard fails are a 2.4 % and a 1.7 % shortfall in static T/W, plus one 4.08 m gust run for the tailsitter. The uncertainty study gives P(T/W ≥ 1.8 at 15 °C) = 59 % for tilt-2p2, 36 % for the quadplane and 39 % for the tailsitter, and the T/W differences between the three are not resolved (quadplane − tilt-2p2: 90 % interval −0.166 to +0.027). Read the HF column as "as sized, with best-estimate inputs", not as a settled ranking.

## Old vs new (corrected physics)

The previous study (generated 22 Dec 2026, committed in dd254aa; the physics the audit reviewed) against this one. The changes have two sources:

1. **Parameter set (D-G2, [PARAMETER_SET.md](PARAMETER_SET.md)):** MN501-S winding resistance from the per-variant listing (KV300 45 → 63 mΩ, KV360 31 → 45 mΩ; used by tilt-2p2, quadplane and tailsitter); Oswald e from the lifting-line check (main wing 0.80 → 0.87, Osprey 0.82 → 0.87, tailsitter 0.78 → 0.91, tilt-wing kept at 0.80); fully turbulent skin friction on pod, booms and pylons; and the battery moved along x so that each preset keeps its previous static margin.
2. **Physics and controller code:** the audit fixes F01–F29 and the gap decisions (D-G1, D-G1b, D-G7, D-G17, strike-free tilt ranges).

**How the change was split.** The quick study (trim only) was run twice on the new code: once in a scratch copy with the old parameter values restored, once on the current tree. Their difference is the parameter share; the rest of the total change is the code share. The split applies to trim-based numbers. Flown numbers (transitions, gust hold, touchdown) are not split.

### Key numbers, old → new

| Design | Hover W | Cruise W | Mission Wh | Endurance 15 °C min | −10 °C soaked / pre-warmed min | Static T/W | Balanced T/W worst | Static margin % | V_s m/s | Transition Wh |
|---|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 1094 → 1117 | 217.7 → 222.5 | 183.7 → 187.6 | 67.2 → 65.9 | 58.4 / 60.7 → 58.0 / 59.9 | 1.895 → 1.829 | 1.40 → 1.38 | 14.4 → 15.3 | 11.31 → 11.38 | 2.87 → 2.91 |
| quadplane | 1040 → 1060 | 224.0 → 226.9 | 187.6 → 190.2 | 66.1 → 65.4 | 57.7 / 59.9 → 57.7 / 59.6 | 1.809 → 1.756 | 1.48 → 1.47 | 14.0 → 14.0 | 11.63 → 11.56 | 2.95 → 2.94 |
| tailsitter | 958 → 980 | 233.1 → 236.7 | 192.4 → 195.6 | 64.8 → 63.9 | 56.5 / 58.7 → 56.3 / 58.1 | 1.835 → 1.770 | 1.47 → 1.46 | 7.2 → 7.2 | 12.94 → 13.13 | 2.46 → 2.56 |
| tilt-quad | 1264 → 1259 | 243.1 → 246.0 | 206.8 → 208.3 | 57.4 → 57.3 | 49.4 / 52.6 → 50.8 / 52.8 | 1.650 → 1.656 | 1.32 → 1.35 | 14.9 → 14.9 | 11.56 → 11.81 | 4.14 → 3.74 |
| tilt-tri | 1169 → 1165 | 260.1 → 271.4 | 217.1 → 225.4 | 55.0 → 53.1 | 48.0 / 50.2 → 47.0 / 48.8 | 1.720 → 1.726 | 1.19 → 1.21 | 15.6 → 16.8 | 11.56 → 11.44 | 3.23 → 3.13 |
| Osprey | 1373 → 1370 | 291.8 → 295.9 | 244.4 → 247.6 | 46.8 → 46.4 | 40.1 / 42.9 → 40.8 / 42.8 | 1.878 → 1.878 | 1.54 → 1.56 | 13.5 → 18.9 | 10.56 → 11.63 | 3.80 → 4.01 |
| tilt-wing | 1126 → 1121 | 299.2 → 304.5 | 247.6 → 252.3 | 47.8 → 47.1 | 42.9 / 44.98 → 42.9 / 44.6 | 1.855 → 1.861 | 1.47 → 1.48 | 19.3 → 19.3 | 10.25 → 11.44 | 5.25 → 6.21 |

### Change in %, split as total (parameter share / code share)

| Design | Hover W | Cruise W | Mission Wh | Endurance 15 °C | −10 °C soaked | Static T/W |
|---|---|---|---|---|---|---|
| tilt-2p2 | +2.1 (+2.3 / −0.2) | +2.2 (+1.9 / +0.2) | +2.1 (+2.0 / +0.2) | −2.0 (−2.6 / +0.5) | −0.7 (−2.9 / +2.2) | −3.5 (−3.8 / +0.3) |
| quadplane | +1.9 (+1.9 / 0.0) | +1.3 (+1.2 / +0.2) | +1.4 (+1.2 / +0.1) | −1.1 (−1.6 / +0.6) | +0.2 (−2.0 / +2.2) | −2.9 (−3.2 / +0.3) |
| tailsitter | +2.3 (+2.3 / 0.0) | +1.5 (+1.3 / +0.3) | +1.7 (+1.4 / +0.3) | −1.4 (−1.8 / +0.4) | −0.4 (−2.3 / +2.0) | −3.5 (−3.9 / +0.3) |
| tilt-quad | −0.4 (0.0 / −0.4) | +1.2 (+0.9 / +0.3) | +0.7 (+0.8 / 0.0) | −0.2 (−0.9 / +0.7) | +2.7 (−1.2 / +4.0) | +0.3 (0.0 / +0.3) |
| tilt-tri | −0.3 (0.0 / −0.3) | +4.3 (+1.1 / +3.3) | +3.8 (+0.9 / +2.9) | −3.5 (−1.0 / −2.5) | −2.1 (−1.2 / −0.9) | +0.3 (0.0 / +0.3) |
| Osprey | −0.2 (0.0 / −0.2) | +1.4 (+0.7 / +0.6) | +1.3 (+0.7 / +0.6) | −0.8 (−0.7 / 0.0) | +1.9 (−0.9 / +2.8) | 0.0 (0.0 / 0.0) |
| tilt-wing | −0.4 (0.0 / −0.4) | +1.8 (+1.6 / +0.1) | +1.9 (+1.5 / +0.4) | −1.4 (−1.6 / +0.3) | −0.2 (−1.7 / +1.5) | +0.3 (0.0 / +0.3) |

Shares are rounded separately, so they may not add up to the total in the last digit.

### Causes of the changes above 1 %

**From the parameter set:**

- **MN501-S winding resistance** (tilt-2p2, quadplane, tailsitter). More copper loss: hover power +1.9 to +2.3 %; less full-throttle rpm: static T/W −3.2 to −3.9 %; cold endurance −2.0 to −2.9 %; 10 m/s wind-hover margin tilt-2p2 0.14 → 0.11, quadplane 0.10 → 0.05. This moves SKY3-009a from pass to **hard fail** for the quadplane (1.809 → 1.756) and the tailsitter (1.835 → 1.770), and from pass to warn for tilt-2p2 (take-off 1.83 still passes; the landing state, 1.75, does not).
- **Oswald e and fully turbulent body friction** act against each other in cruise. The net parameter share of cruise power is +0.7 to +1.9 %. The tilt-wing gets the friction penalty without the e credit (no applicable lifting-line check for a tandem wing): +1.6 %.
- **Battery re-balance** keeps every static margin at its previous value by construction (rule 4 of PARAMETER_SET.md), so the static-margin changes below are code.

**From the code:**

- **Moving CG and assembly inertia (F07).** Static margin is now evaluated at the cruise-pose CG: tilt-2p2 14.4 → 15.3 %, Osprey 13.5 → 18.9 %, tilt-tri 15.6 → 16.8 %.
- **Nacelle drag turns with the tilt (F05).** tilt-tri cruise +3.3 % (its stopped, vertical rear lift nacelle is now broadside to the flow), and with it mission energy +2.9 %, endurance −2.5 % and battery margin 24.9 → 21.0 %. Osprey cruise +0.6 %.
- **Flap-dependent stall window (F15), with the flap-aware controller stall reference (D-G17).** Stall speed Osprey 10.56 → 11.63 m/s (+10 %, together with the F07 cruise-pose CG), tilt-wing 10.25 → 11.44 m/s (+11.6 %), tilt-quad +1.6 %, tailsitter +1.0 %.
- **Battery limits, charge semantics and the endurance budget (F02, F19, F20).** Cold-soaked endurance code share +1.5 to +4.0 % (all designs except tilt-tri). The worst-temperature-corner T/W, which comes from the same battery model, has a code share of about +1.9 % for tilt-tri, tilt-quad, quadplane and tailsitter.
- **Transitions (flown).** tilt-wing 5.25 → 6.21 Wh (+18 %): the back transition now takes 17.9 s and 3.25 Wh instead of 2.40 Wh, flown with the flap-aware stall reference. tilt-quad 4.14 → 3.74 Wh (−9.6 %): back transition 1.13 → 0.80 Wh within the prop-strike-free tilt range. Osprey +5.7 %, tailsitter +4.0 %, tilt-tri −3.1 %. Peak load factor in the tilt-wing and tailsitter missions rose to 1.70 g (from 1.40 and 1.63 g), within the 2.5 g limit.
- **Gust hold (flown).** Tailsitter controller error 1.45 → 2.11 m and worst true run 2.25 → 4.08 m, which makes SKY3-009b a **hard fail**. The turbulence and sensor streams per seed were redrawn (F04, G6: fixed draw order) and the estimator now resets the PX4 way (F24, D-G7), so a single seed's value is not comparable across the change; the four-seed mean is. tilt-2p2 controller error 0.45 → 0.54 m, quadplane 0.42 → 0.47 m, Osprey 1.34 → 1.14 m (worst run 3.02 → 2.53 m).
- **tilt-wing 10 m/s wind-hover margin** 0.23 → 0.18 (code; not isolated further).
- **Wind transitions (closed-loop sweep, regenerated 24 Dec on the current code, D-G1 count).** tilt-2p2, quadplane and tilt-quad 12/12 as before; tilt-tri 12/12 → 10/12 (two wind-90° runs exceed the 2.5 g load limit); Osprey 9/12 → 8/12 (all four wind-180° runs fail the back-transition criteria); tailsitter 3/12 → 5/12; tilt-wing 6/12 → 1/12 (back-transition stall in 11 of 12 runs, the F15 / D-G17 result). The old counts are from the 22 Dec sweep, which predates provenance recording and was counted strictly; there were no DOMAIN-only runs in it, so the counting rule does not explain these changes.

**Verdict changes:** quadplane SKY3-009a pass → fail; tailsitter SKY3-009a pass → fail and SKY3-009b warn → fail; tilt-2p2 and tilt-wing SKY3-009a pass → warn. With the quadplane and tailsitter now hard fails, tilt-2p2 ranks first in every profile, where before the quadplane led balanced and robustness and the tailsitter led simplicity. The order on mission energy is unchanged (tilt-2p2, quadplane, tailsitter), but the gap between the first two shrank from 3.9 to 2.5 Wh.

## Compliance matrix

| Requirement | tilt-2p2 | quadplane | tailsitter | tilt-quad | tilt-tri | Osprey | tilt-wing |
|---|---|---|---|---|---|---|---|
| 001 ≥ 45 min fixed-wing | pass | pass | pass | pass | pass | warn | warn |
| 002 autonomous transition | pass | pass | pass | pass | pass | pass | pass |
| 004 flight loads ±2.5 g | pass | pass | pass | pass | pass | pass | pass |
| 007 CG / stability | pass | pass | pass | pass | pass | pass | pass |
| 008 −10 to +40 °C, gusts 10 m/s | warn | warn | warn | warn | **FAIL** | **FAIL** | **FAIL** |
| 009a T/W ≥ 1.8 | warn | **FAIL** | **FAIL** | **FAIL** | **FAIL** | pass | warn |
| 009b hover in gusts | pass | pass | **FAIL** | pass | pass | warn | pass |
| 012 prop clearance | pass | pass | pass | pass | pass | pass | pass |
| 014 trunk transport | pass | pass | pass | pass | pass | pass | pass |
| 016 autonomous + manual | pass | pass | pass | pass | pass | pass | pass |
| 017 payload 1.5 kg | pass | pass | pass | pass | pass | pass | pass |
| 019 payload footprint | pass | pass | pass | pass | pass | pass | pass |
| 020 touchdown ≤ 1.5 m/s | pass | pass | pass | pass | pass | pass | pass |

SKY3-003, 005, 006, 010, 011, 013, 015 and 018 cannot be evaluated in a flight-physics simulation. 016 passes only in the sense that the simulator has both modes. 002 refers to the study's calm mission; wind results are in the wind-transition column above.

How closely the grades follow the team's requirements document (Rev 1; some numbers there are still provisional):

- **001** asks for 45 min of fixed-wing flight "in gusts up to 6.5 m/s". The grade uses calm-air endurance at the field temperature. The extra energy of cruising in wind is not in the grade. The flown campaign covers wind energy only through its G8 transition missions ([DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md)).
- **004** grades the flown peak load factor and the 10 m/s gust load against ±2.5 g. It is not a structural check; the preliminary structures screening of the placement study is separate ([placement-study/structures.md](placement-study/structures.md)).
- **020** grades the touchdown speed only. Payload ground clearance at full gear deflection and the 0.1 % damage probability are not modelled.
- The thresholds themselves (45 min, T/W 1.8, ±2.5 g, −10 to +40 °C, 10 m/s gusts, 1.5 kg payload, 300 × 200 mm bay, 1.5 m/s touchdown) are written in more than one place: `REQ` near the top of `src/analysis/tradestudy.js` (hard fails and scoring), literal numbers inside `checkRequirements` in `src/analysis/requirements.js` (the grades), and `TRUNK` in `src/vehicle/builder.js` (the sedan-trunk check). If the team revises the document, change every place.

Why the failures happen:

| Design | Reason |
|---|---|
| quadplane | 009a: static T/W 1.76 at take-off (landing state 1.67) |
| tailsitter | 009a: static T/W 1.77 (landing state 1.68); 009b: one head-on gust run drifted 4.08 m (> 4 m fail limit), seed mean head-on 2.10 m |
| Osprey | 008: 42.8 min at −10 °C with a pre-warmed pack |
| tilt-tri | 008: moment-balanced T/W 1.21 at the worst corner (single rear rotor saturates first); 009a: T/W 1.73 |
| tilt-wing | 008: 44.6 min against 45 min. **Marginal**: it flips with less pack cooling (below) or the small cruise re-trim found by the conversion study (45.3 min) |
| tilt-quad | 009a: T/W 1.66 |

The warnings on tilt-2p2 and the tilt-wing are the landing-state T/W (1.75 and 1.78 at 32 % SoC). Every design's T/W is below 1.8 at −10 °C (1.37 to 1.56), which is why SKY3-008 is at best a warning.

These are properties of the presets as sized. A different motor, prop or pack could change them. For the three main designs, the mass margin to T/W 1.8 (first order, static thrust fixed, `Δm = m·(T/W ÷ 1.8 − 1)`) is +0.13 kg for tilt-2p2, and −0.20 kg (quadplane) and −0.12 kg (tailsitter): those two must lose mass or gain thrust to pass.

## Sensitivity and rank robustness

### One-at-a-time physical assumptions

Mission energy (Wh), first-order recomputation applied to every design.

| Case | tilt-2p2 | quadplane | tailsitter | Osprey | Lowest energy |
|---|---:|---:|---:|---:|---|
| baseline | 188 | 190 | 196 | 248 | tilt-2p2 (quadplane +1.3 %) |
| C_D0 +15 % | 202 | 206 | 211 | 266 | tilt-2p2 (+1.6 %) |
| C_D0 −15 % | 173 | 175 | 180 | 229 | tilt-2p2 (+1.1 %) |
| battery specific energy +10 % / −10 % | 188 | 190 | 196 | 248 | tilt-2p2 (margin changes, energy does not) |
| cruise efficiency η +0.05 | 176 | 178 | 183 | 224 | tilt-2p2 (+1.2 %) |
| cruise efficiency η −0.05 | 202 | 205 | 211 | 278 | tilt-2p2 (+1.5 %) |
| hover figure of merit +0.05 | 186 | 189 | 194 | 245 | tilt-2p2 (+1.5 %) |
| hover figure of merit −0.05 | 190 | 192 | 197 | 250 | tilt-2p2 (+1.2 %) |
| hotel power +15 W | 199 | 202 | 207 | 259 | tilt-2p2 (+1.3 %) |
| cruise at best-endurance speed (≥ 1.25 V_s) | 157 | 161 | 174 | 197 | tilt-2p2 (+2.7 %) |
| cheapest trimmed configuration (Osprey converts) | 188 | 190 | 196 | 196 | tilt-2p2 (+1.3 %) |

Ignoring hard fails, tilt-2p2 keeps efficiency rank 1 in 11 of 11 perturbations (minimum Kendall τ 0.81, in the last row, where the converted Osprey moves from sixth to fourth).

Here η is the cruise electrical-to-thrust efficiency `η = D·V / (P_cruise − P_avionics)`, i.e. prop × motor × ESC (tilt-2p2 0.558, quadplane 0.555), not the prop alone. The ±0.05 is an absolute change in η.

These cases shift all designs together. They do **not** cover an error that affects one design only, such as wrong data for one prop. The scale of such an error, derived from the rows above:

| An error on one design only that would close the 2.5 Wh tilt-2p2 / quadplane gap | Size |
|---|---|
| C_D0 of tilt-2p2 too low (14.8 Wh per 15 %) | about +2.6 % |
| C_D0 of quadplane too high (15.4 Wh per 15 %) | about −2.5 % |
| cruise η of tilt-2p2 too high (14.3 Wh per 0.05) | about −0.009 (1.6 % of 0.558) |

None of the props has measured data in this model, and the airframe drag is not measured either. The [uncertainty study](uncertainty/README.md) does this properly, with 81 design-specific input dimensions and paired draws: quadplane − tilt-2p2 mission energy +2.2 Wh, 90 % interval −17.5 to +24.5 Wh; tailsitter − tilt-2p2 +8.8 Wh (−11.2 to +29.4); P(rank 1 on mission energy) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15. **The top three are not separated by mission energy.** The only differences it resolves are hover power (the tailsitter needs 137 W less than tilt-2p2, interval −240 to −42 W), stall speed (tilt-2p2 and quadplane lower than the tailsitter) and take-off mass (the tailsitter about 0.83 kg lighter).

### Prop-pitch matching (unscored)

Only the pitch of the airplane-mode thrust props changed; T/W ≥ 1.8 kept; first-order energy.

| Design | as preset Wh | best allowed pitch | Wh |
|---|---:|---|---:|
| tilt-2p2 | 188 | ×1.17 | 180 |
| tilt-wing | 252 | ×1.33 | 223 |
| Osprey | 248 | ×1.00 | 248 |
| quadplane, tailsitter, tilt-tri, tilt-quad | 190, 196, 225, 208 | none: T/W is already below 1.8 as preset | — |

Prop selection moves energy by more than the 1.4 % between the top two: tilt-2p2 gains 7 Wh at ×1.17 pitch. Without the T/W limit, the tailsitter would reach 185 Wh at ×1.17 (T/W 1.75) and the quadplane 187 Wh (T/W 1.76).

### Rank robustness to weights

4000 random weight vectors per scheme, HF ranked last. Probability of rank 1.

| Design | uniform over all 12 criteria | around balanced | around efficiency | around robustness | around simplicity |
|---|---:|---:|---:|---:|---:|
| tilt-2p2 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| quadplane | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| tailsitter | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |

With six of the seven designs hard-failing, this table is fixed by the hard fails. On score alone (hard fails ignored), the probability of rank 1 is:

| Design | uniform over all 12 criteria | around balanced | around efficiency | around robustness | around simplicity |
|---|---:|---:|---:|---:|---:|
| tilt-2p2 | 0.03 | 0.00 | 1.00 | 0.00 | 0.00 |
| quadplane | 0.61 | 0.73 | 0.00 | 0.47 | 0.00 |
| tailsitter | 0.13 | 0.27 | 0.00 | 0.00 | 1.00 |
| tilt-tri | 0.22 | 0.00 | 0.00 | 0.52 | 0.00 |
| Osprey | 0.01 | 0.00 | 0.00 | 0.01 | 0.00 |

**Read this as:** with the hard fails as graded, tilt-2p2 is the only candidate. If the quadplane and tailsitter T/W shortfalls (2.4 % and 1.7 %) are fixed by a motor or prop change, the weights decide: efficiency favours tilt-2p2, simplicity the tailsitter, uniform and balanced weights mostly the quadplane, and the robustness weights split between tilt-tri (which fails SKY3-008 and SKY3-009 on more than T/W) and the quadplane. The uniform scheme covers 12 criteria.

## Extra hover and transition exposure (unscored)

The reference mission has about 1 minute of hover and one transition pair. Real operations add wind holds, aborted landings and go-arounds.

| Design | +0 min hover | +2 min | +4 min | +6 min |
|---|---:|---:|---:|---:|
| tilt-2p2 | 187.6 | 224.9 | 262.1 | 299.4 |
| quadplane | 190.2 | 225.5 | 260.8 | 296.1 |
| tailsitter | 195.6 | 228.3 | 260.9 | 293.6 |

| Design | +0 transition pairs | +2 pairs | +4 pairs |
|---|---:|---:|---:|
| tilt-2p2 | 187.6 | 193.5 | 199.3 |
| quadplane | 190.2 | 196.0 | 201.9 |
| tailsitter | 195.6 | 200.7 | 205.8 |

Break-even against tilt-2p2:

| Design | Extra hover | Extra transition pairs |
|---|---|---|
| quadplane | 2.6 min | never |
| tailsitter | 3.5 min | 22.8 |

The tailsitter also catches the quadplane after 4.1 min of extra hover (14.4 extra transition pairs). So if your missions routinely add more than about 2.6 to 3.5 minutes of hover to the reference profile, the energy order changes.

## Partial-conversion cruise variant (unscored)

Every preset cruises in airplane mode. For tilting designs the study also searched for a cheaper wing-borne trim with rotors partly tilted.

| Design | Result at design speed |
|---|---|
| Osprey | tilt servo 35° (55° short of airplane mode), rotors carry 20 % of the weight: −71.0 W (−24.0 %). The plant now turns the nacelle drag with the tilt (F05), so the old "nacelle-corrected" case is already included |
| tilt-wing | re-trim only (no conversion): −5.1 W, 252 → 249 Wh; −10 °C pre-warmed 45.3 min |
| tilt-2p2, tilt-tri, tilt-quad | no gain at the design speed |
| quadplane, tailsitter | not applicable |

| Osprey | airplane mode | converted (trim) | converted (flown, 45 min) |
|---|---:|---:|---:|
| cruise W | 296 | 225 | 226.0 |
| mission Wh | 248 | 194 | 195.2 |
| −10 °C pre-warmed min | 42.8 | 55.1 | — |

**Cause.** The Osprey's 26×12 props are pitched for hover, so in airplane mode they run near zero thrust (J 0.57 against a zero-thrust J₀ ≈ 0.61; prop efficiency `F·v / P_shaft` = 0.47). Partly tilted, they carry more load at lower rpm (1808 against 2697 rpm), and the rotor profile loss drops by 61 W. A cruise-biased or variable-pitch prop would recover the same loss. More fixed pitch is not an option with this motor: the next pitch step (×1.17) already drops static T/W to 1.72, below 1.8.

**Uncertainty.** About 10 W of the saving is post-stall blade section data (about 20 % of the converted rotor's blade elements are stalled or in reverse flow). **The converted Osprey (195.2 Wh flown) is now 7.6 Wh worse than tilt-2p2.** Before the corrections it was 1.0 Wh better; nacelle drag that turns with the tilt and the new parameter set closed that.

**What flying it would take:**

- Custom flight software: partial-conversion cruise is not stock PX4 or ArduPilot fixed-wing mode (SKY3-005). In the simulator it is the opt-in `control.cruiseTiltDeg`, an advanced, unscored parameter shown in the editor for the tilt designs (default 0 = airplane mode).
- Rotor hub moment 1.30 N·m against 0.07 N·m in airplane mode; blade fatigue and vibration are not modelled.
- Hover power stays at 1370 W.
- It was flown in calm air only.

## Cold corner

**Policy** at −10 °C (SKY3-001 inside the SKY3-008 envelope):

| Condition | Grade | Action |
|---|---|---|
| pre-warmed pack (+20 °C at take-off) < 45 min | hard fail | no procedure fixes it |
| only the cold-soaked pack < 45 min | warn | keep packs in an insulated, heated box until take-off |

No design is in the second row. Osprey and tilt-wing are in the first.

### Pack cooling assumption (hA)

The lumped thermal model uses `h ≈ 15 W/(m²·K)` on the bare cell block (tilt-2p2: hA ≈ 0.93 W/K, time constant about 32 min, the same order as the mission). Less cooling means a warmer pack and longer cold endurance.

Cruise minutes, cold-soaked / pre-warmed:

| Design | hA ×1 (default) | hA ×0.5 (enclosed bay) | hA ×0.25 (insulated) |
|---|---|---|---|
| tilt-2p2 | 58.0 / 59.9 | 59.1 / 62.6 | 59.9 / 64.8 |
| quadplane | 57.7 / 59.6 | 58.8 / 62.2 | 59.6 / 64.3 |
| tailsitter | 56.3 / 58.1 | 57.4 / 60.6 | 58.1 / 62.6 |
| tilt-quad | 50.8 / 52.8 | 51.9 / 55.3 | 52.7 / 57.2 |
| tilt-tri | 47.0 / 48.8 | 47.9 / 51.0 | 48.5 / 52.5 |
| Osprey | 40.8 / **42.8** | 41.9 / 44.8 | 42.6 / 46.3 |
| tilt-wing | 42.9 / **44.6** | 43.6 / 46.5 | 44.2 / 47.9 |

The Osprey and tilt-wing hard fails therefore depend on an unmeasured number: the tilt-wing passes with an enclosed bay, the Osprey only with an insulated pack. The default is on the pessimistic side and was not changed to move a verdict. A measured cool-down curve would settle it. At +40 °C the direction reverses (less cooling, hotter pack); with the default the peak pack temperatures are 42.8 to 44.5 °C, below the cells' 60 °C discharge limit.

## Decision guide

The study does not choose for you. Work through these.

| If the team's priority is... | Look at | Because |
|---|---|---|
| lowest energy on the reference mission | tilt-2p2 | 187.6 Wh and the only design without a hard fail; but its 1.4 % lead is far inside the input uncertainty (P(rank 1) 0.50) |
| fewest mechanisms to build and repair | quadplane | +1.4 % energy, no tilts, 12/12 wind transitions; fails T/W ≥ 1.8 by 0.04 as sized (needs 0.20 kg less mass or more thrust) |
| fewest actuators, mass and hover power | tailsitter | the only resolved advantages in the uncertainty study (hover −137 W, mass −0.83 kg); +4.3 % energy, T/W 1.77, one 4.08 m gust run, 5/12 wind transitions |
| long hover per mission | quadplane or tailsitter | cheaper hover overtakes after 2.6 to 3.5 minutes extra |
| Osprey-style airframe | only with a variable-pitch prop, a different motor and prop, or custom partial-conversion software | as configured it fails SKY3-008; converted it still uses 7.6 Wh more than tilt-2p2 |

Questions to answer before committing:

1. Is a 1.4 % energy gap (2.5 Wh) worth two tilt mechanisms? It is smaller than the prop-selection effect (7 Wh for tilt-2p2) and about the size of a 2.5 % drag error on one design.
2. How much hover do real missions have?
3. Can you hold the mass budget? At T/W ≥ 1.8, tilt-2p2 may grow by about 0.13 kg; the quadplane must lose 0.20 kg and the tailsitter 0.12 kg (or gain the equivalent thrust).
4. Do you accept T/W below 1.8 at −10 °C (all designs), or must the requirement be met across the temperature range?
5. How much custom flight software will the team maintain?
6. Is the landing gear faired? The energy comparison with the tailsitter holds only for faired gear: the tilt-2p2 / tailsitter break-even is at a gear drag area of 0.0053 m², the quadplane / tailsitter one at 0.0042 m², and bare round legs are about 0.005 m² ([PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md), `drag.gear`).

Measure first: thrust and current on the real motor/prop/pack (the MN501-S winding resistance alone moved three T/W verdicts); forward-flight prop efficiency; built mass; cold pack resistance and cool-down; airframe drag from flight logs.

### Limits of this study

- No bench or flight data from team hardware. Prop performance comes from blade-element tables with assumed geometry and section data.
- Presets are hand-sized; none was optimised. The comparison is between these seven builds, not the best possible version of each concept.
- Wind-transition and gust results reflect this simulator's controller, with four turbulence seeds.
- The one-at-a-time sensitivities are first-order and applied to all designs together; the design-specific input uncertainty is in [uncertainty/](uncertainty/README.md) and leaves the energy order of the top three unresolved.
- Numerical convergence of the flown numbers is in [verification/convergence.md](verification/convergence.md) (energy within 0.15 % at the 2 ms step), control authority in [verification/control-authority.md](verification/control-authority.md).

See the [README limitations](../README.md#known-limitations) and [PHYSICS.md §14](PHYSICS.md#14-fidelity-and-limitations) for model simplifications.

## Reproducing

```sh
node scripts/validate.js                      # seed-0 matrix, rewrites docs/validation/mission-matrix.*
node scripts/validate.js --seeds 0,5,9,13     # rewrites docs/validation/robustness-seeds.*
node scripts/trade-study.js --workers 2       # reads robustness-seeds.json, rewrites docs/trade-study/results.*
```

Run them in that order after any change to the controller or physics, then update the numbers in this file and the README by hand. A sweep generated by other code is not scored (`--allow-stale-validation` overrides, and the results then say so). The full trade study took 674 s on 2 workers (869 s when another 2-worker job shared the machine) (code hash 5daf201306a6b202, generated 2026-12-24T01:16:40.415Z).

**Before you re-run it at `4fc7756`.** `node scripts/validate.js --check` reports the sweep as stale, because the motor-placement study edited files the sweep's code hash covers (the edits are switched off for the presets and the sweep still reproduces: [VALIDATION.md](VALIDATION.md#freshness-at-4fc7756)). A re-run of `trade-study.js` now would therefore drop `transitionRobustness` from the robustness profile. Regenerate the sweep first, as above, or pass `--allow-stale-validation`.

Other useful forms (flags from the header of `scripts/trade-study.js`; `--help` prints the first part of that header, and an unknown flag stops the script with an error):

```sh
node scripts/trade-study.js --quick --no-write             # trim-only metrics, a few seconds per preset; prints the summary, writes nothing
node scripts/trade-study.js --presets tilt-2p2,quadplane   # a subset (only the seven preset ids are accepted)
node scripts/trade-study.js --out <folder>                 # write results.md / results.json somewhere else
node scripts/trade-study.js --spot-checks none             # skip the three 45-min flown spot checks (about 3–4 min each)
```

**In the browser.** The Analysis tab runs the same code (`src/analysis/tradestudy.js` in a Web Worker): *Quick study (static)* or *Full study (fly missions)* with 1 or 4 gust seeds, live weight sliders, and a design-set selector for the presets, the 11 motor-placement designs (`tilt-2p2@<id>`) or both. The browser ranks placements with the trade-study weights, not with the placement study's pre-registered rules.

**Where the method lives in the code.** `src/analysis/tradestudy.js` (header: evaluation, normalisations, `WEIGHT_PROFILES`, `CRITERIA`, hard-fail policy in `hardFailures`, rank robustness, sensitivity cases; `CRITERIA` also defines `thrustToWeight`, which no profile weights because T/W enters as a hard fail), `src/analysis/requirements.js` (`checkRequirements`: the SKY3-001 … SKY3-020 grades), `src/analysis/performance.js` (power curve, endurance, reference mission, cold-soak model) and `src/analysis/trim.js` (trim against the full model). Tests: `tests/analysis.test.js`, `tests/g9-budget-fields.test.js`, `tests/trim-*.test.js`.
