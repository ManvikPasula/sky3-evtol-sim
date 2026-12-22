# Sky 3-1 configuration trade study

This explains how the seven presets were compared, what came out, and what the team still has to decide. All numbers are from [trade-study/results.md](trade-study/results.md) / `results.json` and [validation/](validation/) unless a line says otherwise.

Short names used below: tilt-2p2, quadplane, tailsitter (`tailsitter-quad`), tilt-quad, tilt-tri, Osprey, tilt-wing (`tiltwing-tandem`). **HF** = hard requirement failure.

- [Method](#method)
- [Results](#results)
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
| Physics and controller code | one 6-DOF model, one controller (per-preset gains and schedules where the airframe needs them) |
| Pack | 24 Molicel P45B cells (6S4P; Osprey 8S3P) |
| Payload | 1.5 kg |
| Environment | 15 °C field, calm, for energy figures; wind and temperature cases as stated |
| Avionics | 30 W hotel load |

- **Trim** is solved against the full simulation model, not a separate simplified formula set.
- **Flown missions**: a transition-test mission (take-off to 30 m, 4 s hold, front transition, 30 s cruise, back transition, 4 s hold, landing) and hover-gust missions (40 s position hold in 6.5 m/s mean wind + Dryden turbulence + 3.5 m/s discrete gust, from 90° and 0°, turbulence seeds 0, 5, 9, 13).
- Flown energy missions use the realistic sensor model **without** the pitot scale error. One random draw of a zero-mean calibration error would make every design fly about 2.6 % slow. The validation matrix keeps the draws.

### Reference mission

`E_mission` = take-off and climb to 30 m + 4 s hold + front transition + **45 min cruise at the design cruise speed** (17 m/s; tailsitter 18 m/s) + back transition + 4 s hold + descent and landing. Calm air, field temperature.

VTOL segments are flown. Cruise is the trimmed cruise power extended to 45 min.

`battery margin = (energy available above the 20 % reserve / E_mission) − 1`

**Endurance** is a different figure: cruise minutes at design speed after 90 s of hover and both transitions, keeping a 20 % reserve.

### Criteria and normalisation

Each criterion gives a score `s` from 0 to 1. Then `score = 100 · Σ w·s / Σ w`.

| Criterion | Normalisation | s = 0 | s = 1 |
|---|---|---|---|
| missionEnergy | relative: `best / x` | — | best design |
| hoverPower, transitionEnergy, complexity, mass | relative: `best / x` | — | best design |
| endurance, enduranceCold | threshold | 45 min | 90 min |
| twMargin (moment-balanced T/W, worst temperature) | threshold | 1.3 | 1.8 |
| windMargin (10 m/s wind hover thrust margin, worst orientation) | threshold | 0 | 0.4 |
| gustHold (worse direction, mean of 4 seeds) | log scale | 4 m | 0.25 m |
| transitionRobustness (pass fraction, wind 0°/90°/180°) | threshold | 0 | 1 |
| transport | pass / fail | does not fit | fits |

Relative scoring keeps proportions: 5 % more energy scores about 0.95, not 0.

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
| SKY3-009 | static T/W < 1.8; gust hold > 4 m or crash; no steady trim in 10 m/s wind |
| SKY3-012, 014, 017, 019 | prop clearance, trunk transport, payload, payload footprint not met |
| SKY3-020 | touchdown > 1.5 m/s |

## Results

### Power efficiency

| Design | MTOW kg | Mission Wh | vs best | VTOL Wh | Cruise Wh | Cruise W | Hover W | Transition Wh | Battery margin |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | 8.14 | 183.7 | — | 20.3 | 163 | 218 | 1094 | 2.87 | +49 % |
| quadplane | 8.16 | 187.6 | +2.1 % | 19.5 | 168 | 224 | 1040 | 2.95 | +47 % |
| tailsitter | 7.32 | 192.4 | +4.7 % | 17.4 | 175 | 233 | 958 | 2.46 | +45 % |
| tilt-quad (HF) | 8.63 | 206.8 | +13 % | 24.3 | 182 | 243 | 1264 | 4.14 | +30 % |
| tilt-tri (HF) | 8.07 | 217.1 | +18 % | 21.9 | 195 | 260 | 1169 | 3.23 | +25 % |
| Osprey (HF) | 8.08 | 244.4 | +33 % | 25.5 | 219 | 292 | 1373 | 3.80 | +9 % |
| tilt-wing (HF) | 8.47 | 247.6 | +35 % | 23.1 | 224 | 299 | 1126 | 5.25 | +10 % |

Cruise is about 88 to 91 % of mission energy, so cruise power decides the order.

Full 45-minute flown missions (a dated spot check recorded in the study, not re-run each time) gave tilt-2p2 183.9 Wh, quadplane 187.9 Wh and Osprey 244.6 Wh, within 0.13 % of the study.

### Endurance, authority and disturbance rejection

| Design | Endurance 15 °C min | −10 °C soaked / pre-warmed | Static T/W | Balanced T/W worst | 10 m/s wind margin | Gust hold mean (worst run) m | Wind transitions | Complexity |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | 67.2 | 58.4 / 60.7 | 1.89 | 1.40 | 0.14 | 0.76 (0.93) | 12/12 | 8.0 |
| quadplane | 66.1 | 57.7 / 59.9 | 1.81 | 1.48 | 0.10 | 0.72 (0.87) | 12/12 | 6.0 |
| tailsitter | 64.8 | 56.5 / 58.7 | 1.84 | 1.47 | 0.00 | 1.50 (2.25) | 3/12 | 4.5 |
| tilt-quad | 57.4 | 49.4 / 52.6 | 1.65 | 1.32 | 0.03 | 0.73 (0.90) | 12/12 | 11.0 |
| tilt-tri | 55.0 | 48.0 / 50.2 | 1.72 | 1.19 | 0.40 | 0.72 (0.91) | 12/12 | 8.5 |
| Osprey | 46.8 | 40.1 / 42.9 | 1.88 | 1.54 | 0.31 | 1.47 (3.02) | 9/12 | 6.5 |
| tilt-wing | 47.8 | 42.9 / 44.98 | 1.85 | 1.47 | 0.23 | 0.78 (0.91) | 6/12 | 9.0 |

**Reading gust hold.** It includes the simulated navigation position error, which is common to all designs and hides small differences. In a seed-0 check with ideal sensors (`node scripts/validate.js all --cases gust,gust0 --sensors ideal --no-write`), the worse-direction error was 0.35 to 0.59 m for every design except the Osprey (3.04 m). Do not read anything into a few centimetres between the designs near 0.7 to 0.8 m.

### Scores and ranks (HF ranked last)

| Design | balanced | efficiency | robustness | simplicity |
|---|---:|---:|---:|---:|
| tilt-2p2 | 68.6 (3) | **82.4 (1)** | 53.7 (2) | 75.6 (3) |
| quadplane | 71.1 (2) | 80.5 (2) | **55.8 (1)** | 84.9 (2) |
| tailsitter | **73.5 (1)** | 78.0 (3) | 25.6 (3) | **100.0 (1)** |
| tilt-quad (HF) | 55.6 (5) | 69.1 (4) | 43.9 (6) | 66.7 (7) |
| tilt-tri (HF) | 58.8 (4) | 65.1 (5) | 56.3 (4) | 74.1 (5) |
| Osprey (HF) | 49.5 (7) | 56.4 (6) | 48.9 (5) | 82.3 (4) |
| tilt-wing (HF) | 50.0 (6) | 55.6 (7) | 42.6 (7) | 71.6 (6) |

On score alone, tilt-tri would lead the robustness profile (56.3), but it fails SKY3-008 and SKY3-009.

## Compliance matrix

| Requirement | tilt-2p2 | quadplane | tailsitter | tilt-quad | tilt-tri | Osprey | tilt-wing |
|---|---|---|---|---|---|---|---|
| 001 ≥ 45 min fixed-wing | pass | pass | pass | pass | pass | warn | warn |
| 002 autonomous transition | pass | pass | pass | pass | pass | pass | pass |
| 004 flight loads ±2.5 g | pass | pass | pass | pass | pass | pass | pass |
| 007 CG / stability | pass | pass | pass | pass | pass | pass | pass |
| 008 −10 to +40 °C, gusts 10 m/s | warn | warn | warn | warn | **FAIL** | **FAIL** | **FAIL** |
| 009a T/W ≥ 1.8 | pass | pass | pass | **FAIL** | **FAIL** | pass | pass |
| 009b hover in gusts | pass | pass | warn | pass | pass | warn | pass |
| 012 prop clearance | pass | pass | pass | pass | pass | pass | pass |
| 014 trunk transport | pass | pass | pass | pass | pass | pass | pass |
| 016 autonomous + manual | pass | pass | pass | pass | pass | pass | pass |
| 017 payload 1.5 kg | pass | pass | pass | pass | pass | pass | pass |
| 019 payload footprint | pass | pass | pass | pass | pass | pass | pass |
| 020 touchdown ≤ 1.5 m/s | pass | pass | pass | pass | pass | pass | pass |

SKY3-003, 005, 006, 010, 011, 013, 015 and 018 cannot be evaluated in a flight-physics simulation. 016 passes only in the sense that the simulator has both modes. 002 refers to the study's calm mission; wind results are in the pass fraction above.

Why the failures happen:

| Design | Reason |
|---|---|
| Osprey | 008: 42.9 min at −10 °C with a pre-warmed pack |
| tilt-tri | 008: moment-balanced T/W 1.19 (single rear rotor saturates first); 009a: T/W 1.72 |
| tilt-wing | 008: 44.98 min against 45 min. **Marginal**: it flips with less pack cooling (below) or a small cruise re-trim |
| tilt-quad | 009a: T/W 1.65 |

These are properties of the presets as sized. A different motor, prop or pack could change them.

## Sensitivity and rank robustness

### One-at-a-time physical assumptions

Mission energy (Wh), first-order recomputation applied to every design.

| Case | tilt-2p2 | quadplane | tailsitter | Osprey | Best feasible (efficiency score) |
|---|---:|---:|---:|---:|---|
| baseline | 184 | 188 | 192 | 244 | tilt-2p2 |
| C_D0 +15 % | 197 | 202 | 206 | 261 | tilt-2p2 |
| C_D0 −15 % | 170 | 173 | 179 | 227 | tilt-2p2 |
| battery specific energy +10 % / −10 % | 184 | 188 | 192 | 244 | tilt-2p2 (margin changes, energy does not) |
| cruise propulsive efficiency +0.05 | 172 | 176 | 180 | 221 | tilt-2p2 |
| cruise propulsive efficiency −0.05 | 197 | 202 | 207 | 274 | tilt-2p2 |
| hover figure of merit +0.05 | 182 | 186 | 191 | 242 | tilt-2p2 |
| hover figure of merit −0.05 | 186 | 189 | 194 | 247 | tilt-2p2 |
| hotel power +15 W | 195 | 199 | 204 | 256 | tilt-2p2 |
| cruise at best-endurance speed (≥ 1.25 V_s) | 156 | 163 | 171 | 178 | tilt-2p2 |
| cheapest trimmed configuration (Osprey converts) | 184 | 188 | 192 | 182 | tilt-2p2 by score; **Osprey has the lowest energy** |

tilt-2p2 keeps efficiency rank 1 in 11 of 11 perturbations (minimum Kendall τ 0.71, in the last row).

These shift all designs together. They do **not** cover an error that affects one design only, such as wrong data for one prop.

### Prop-pitch matching (unscored)

Only the pitch of the airplane-mode thrust props changed; T/W ≥ 1.8 kept; first-order energy.

| Design | as preset Wh | best allowed pitch | Wh |
|---|---:|---|---:|
| tilt-2p2 | 184 | ×1.33 | 173 |
| tailsitter | 192 | ×1.17 | 182 |
| quadplane | 188 | ×1.33 | 183 |
| tilt-wing | 248 | ×1.17 | 229 |
| Osprey | 244 | ×1.00 | 244 |
| tilt-tri, tilt-quad | 217, 207 | no pitch keeps T/W ≥ 1.8 | — |

Prop selection moves energy by more than the 2 % between the top two. With matched pitch the order becomes tilt-2p2, tailsitter, quadplane.

### Rank robustness to weights

4000 random weight vectors per scheme, HF ranked last. Probability of rank 1.

| Design | uniform over all 12 criteria | around balanced | around efficiency | around robustness | around simplicity |
|---|---:|---:|---:|---:|---:|
| tilt-2p2 | 0.17 | 0.00 | 1.00 | 0.04 | 0.00 |
| quadplane | 0.68 | 0.16 | 0.00 | 0.96 | 0.00 |
| tailsitter | 0.16 | 0.84 | 0.00 | 0.00 | 1.00 |

The four HF designs have probability 0 in this table. tilt-2p2 and quadplane are in the top three in every sample.

**Read this as:** tilt-2p2 wins if efficiency is what matters. It does not win under most other priorities.

## Extra hover and transition exposure (unscored)

The reference mission has about 1 minute of hover and one transition pair. Real operations add wind holds, aborted landings and go-arounds.

| Design | +0 min hover | +2 min | +4 min | +6 min |
|---|---:|---:|---:|---:|
| tilt-2p2 | 183.7 | 220.2 | 256.7 | 293.1 |
| quadplane | 187.6 | 222.3 | 256.9 | 291.6 |
| tailsitter | 192.4 | 224.3 | 256.2 | 288.2 |

| Design | +0 transition pairs | +2 pairs | +4 pairs |
|---|---:|---:|---:|
| tilt-2p2 | 183.7 | 189.4 | 195.2 |
| quadplane | 187.6 | 193.5 | 199.4 |
| tailsitter | 192.4 | 197.3 | 202.2 |

Break-even against tilt-2p2:

| Design | Extra hover | Extra transition pairs |
|---|---|---|
| quadplane | 4.3 min | never |
| tailsitter | 3.8 min | 21.5 |

If your missions routinely hover for more than about 4 minutes in total beyond the reference profile, the efficiency order changes.

## Partial-conversion cruise variant (unscored)

Every preset cruises in airplane mode. For tilting designs the study also searched for a cheaper wing-borne trim with rotors partly tilted.

| Design | Result at design speed |
|---|---|
| Osprey | nacelles 56° short of airplane mode, rotors carry 19 % of weight: −83.8 W (−28.7 %); −69.0 W (−23.6 %) if nacelle drag rotates with tilt |
| tilt-wing | re-trim only (no conversion): −4.9 W, 248 → 244 Wh; −10 °C pre-warmed 45.7 min |
| tilt-2p2, tilt-tri, tilt-quad | no gain |
| quadplane, tailsitter | not applicable |

| Osprey | airplane mode | converted (trim) | converted, nacelle-corrected | converted (flown, 45 min) |
|---|---:|---:|---:|---:|
| cruise W | 292 | 208 | — | 209 |
| mission Wh | 244 | 182 | 193 | 182.7 |
| −10 °C pre-warmed min | 42.9 | 57.6 | 54.5 | — |

**Cause.** The Osprey's props are pitched for hover, so in airplane mode they run near zero thrust (propulsive efficiency 0.46). Tilting them loads the rotors more and turns them slower. A cruise-biased or variable-pitch prop would recover the same loss, but more fixed pitch with this motor drops T/W below 1.8 above 12 in.

**Uncertainty.** The study attributes about 10 W of the saving to post-stall blade section data (about 20 % of blade elements are stalled or reversed). Over 45 minutes that is about 7.5 Wh, on top of the 11 Wh nacelle correction. So the advantage over tilt-2p2 is not established.

**What flying it would take:**

- Custom flight software: partial-conversion cruise is not stock PX4 or ArduPilot fixed-wing mode (SKY3-005). The simulator's opt-in `control.cruiseTiltDeg` is not in the parameter editor.
- Rotor hub moment 1.27 N·m against 0.07 N·m in airplane mode; blade fatigue and vibration are not modelled.
- Hover power stays at 1373 W.
- It was flown in calm air only. The Osprey's airplane-mode configuration already fails some tailwind and CG-mismatch transitions.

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
| tilt-2p2 | 58.4 / 60.7 | 59.8 / 63.8 | 60.7 / 66.3 |
| quadplane | 57.7 / 59.9 | 59.0 / 62.8 | 59.8 / 65.2 |
| tailsitter | 56.5 / 58.7 | 57.8 / 61.5 | 58.6 / 63.7 |
| tilt-quad | 49.4 / 52.6 | 51.4 / 55.5 | 52.4 / 57.7 |
| tilt-tri | 48.0 / 50.2 | 49.1 / 52.8 | 49.9 / 54.7 |
| Osprey | 40.1 / **42.9** | 41.8 / 45.2 | 42.6 / 46.9 |
| tilt-wing | 42.9 / **44.98** | 43.9 / 47.1 | 44.5 / 48.7 |

The Osprey and tilt-wing hard fails therefore depend on an unmeasured number. The default is on the pessimistic side and was not changed to move a verdict. A measured cool-down curve would settle it. At +40 °C the direction reverses (less cooling, hotter pack); with the default the peak pack temperatures are 43 to 44 °C.

## Decision guide

The study does not choose for you. Work through these.

| If the team's priority is... | Look at | Because |
|---|---|---|
| lowest energy on the reference mission | tilt-2p2 | 183.7 Wh, first in every perturbation |
| fewest mechanisms to build and repair, with good wind results | quadplane | +2.1 % energy, 60/60 runs, no tilts |
| fewest actuators, mass and hover power | tailsitter | +4.7 % energy, but 3/12 wind transitions |
| long hover per mission | quadplane or tailsitter | cheaper hover overtakes after about 4 minutes extra |
| Osprey-style airframe | only with a cruise-matched or variable-pitch prop, or custom partial-conversion software | as configured it fails SKY3-008 |

Questions to answer before committing:

1. Is a 2 % energy gap (3.9 Wh) worth two tilt mechanisms? It is smaller than the prop-selection effect.
2. How much hover do real missions have?
3. Can you hold the mass budget? To first order, T/W ≥ 1.8 allows about 0.4 kg of growth for tilt-2p2, 0.14 kg for the tailsitter and 0.04 kg for the quadplane.
4. Do you accept T/W below 1.8 at −10 °C (all designs), or must the requirement be met across the temperature range?
5. How much custom flight software will the team maintain?

Measure first: thrust and current on the real motor/prop/pack; forward-flight prop efficiency; built mass; cold pack resistance and cool-down; airframe drag from flight logs.

### Limits of this study

- No bench or flight data from team hardware. Prop performance comes from blade-element tables with assumed geometry and section data.
- Presets are hand-sized; none was optimised. The comparison is between these seven builds, not the best possible version of each concept.
- Wind-transition and gust results reflect this simulator's controller, with four turbulence seeds.
- Sensitivities are first-order and one at a time.

See the [README limitations](../README.md#known-limitations) for model simplifications.

## Reproducing

```sh
node scripts/validate.js                      # seed-0 matrix, rewrites docs/validation/mission-matrix.*
node scripts/validate.js --seeds 0,5,9,13     # rewrites docs/validation/robustness-seeds.*
node scripts/trade-study.js                   # reads robustness-seeds.json, rewrites docs/trade-study/results.*
```

Run them in that order after any change to the controller or physics, then update the numbers in this file and the README by hand.
