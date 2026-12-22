# Configuration trade study — results

Generated 2026-12-22T01:55:46.906Z by `node scripts/trade-study.js` (FULL: flown transition-test mission and hover-gust missions from 90° and 0°); field temperature 15 °C, 7 presets, 127 s wall time on 4 worker(s). Method: header of `src/analysis/tradestudy.js`; requirement grading: `src/analysis/requirements.js`. All numbers: `results.json`.

## Summary (factual)

- Reference-mission energy (45 min cruise at each design's cruise speed + VTOL segments): lowest tilt-2p2 184 Wh, highest tiltwing-tandem 247 Wh (+35 %). Order: tilt-2p2 184, quadplane 188, tailsitter-quad 192, tilt-quad 207, tilt-tri 217, osprey 245, tiltwing-tandem 247.
- Segment energies: flown (flown = transition-test mission segments with the cruise extended to 45 min at the trimmed cruise power; estimated = momentum theory and the power curve).
- Battery margin over the reference mission (energy above the 20 % reserve / mission energy − 1): tilt-2p2 +49 %, quadplane +47 %, tailsitter-quad +45 %, tilt-quad +30 %, tilt-tri +25 %, tiltwing-tandem +10 %, osprey +9 %; positive for all.
- Hard requirement failures: osprey (SKY3-008: endurance at −10 °C 42.9 min < 45 min even with a pre-warmed (+20 °C) pack); tilt-tri (SKY3-008: moment-balanced T/W at the worst temperature corner 1.19 < 1.3 (< 30 % control headroom in hover); SKY3-009: T/W 1.72 < 1.8); tilt-quad (SKY3-009: T/W 1.65 < 1.8).
- Rank 1 per weight profile (hard fails ranked last): balanced quadplane (74.8), efficiency tailsitter-quad (86.5), robustness quadplane (50.1), simplicity tailsitter-quad (100.0).
- The efficiency profile's rank 1 (tailsitter-quad, 86.5) is not the lowest-energy feasible design: tilt-2p2 needs 183.7 Wh for the reference mission vs 192.4 Wh (−4.8 %). Score points tailsitter-quad minus tilt-2p2: transitionEnergy +2.2, hoverPower +1.9, endurance −1.1, missionEnergy −2.3; hover power and transition energy are also inside the mission energy (counted twice). tailsitter-quad would need less energy only with ≥ 232 s (3.9 min) of extra hover per mission (hover 958 vs 1094 W) or ≥ 20 extra transition pairs (2.47 vs 2.90 Wh each).
- P(rank 1) with weights uniform on the simplex (4000 samples, hard fails last): quadplane 0.51, tailsitter-quad 0.36, tilt-2p2 0.12, tiltwing-tandem 0.01.
- P(rank 1) with weights sampled around the efficiency profile (4000 samples, hard fails last): tailsitter-quad 0.71, tilt-2p2 0.29.
- Efficiency-profile score order (hard fails ignored): tailsitter-quad > tilt-2p2 > quadplane > tilt-tri > tilt-quad > osprey > tiltwing-tandem. Rank 1 (tailsitter-quad) unchanged in 10 of 11 one-at-a-time perturbations; changed by vbe → tilt-2p2; min Kendall τ 0.81.
- Hover gust hold, worse of side / head-on, mean over 4 turbulence seeds (worst single run in brackets) (target 2 m, fail 4 m): tilt-tri 0.28 m (0.37), tilt-quad 0.29 m (0.34), quadplane 0.36 m (0.59), tilt-2p2 0.40 m (0.49), tiltwing-tandem 0.56 m (0.60), tailsitter-quad 1.35 m (2.35), osprey 1.40 m (3.07).
- Steady 10 m/s wind hover thrust margin, worst orientation: tilt-tri 0.40, osprey 0.31, tiltwing-tandem 0.23, tilt-2p2 0.14, quadplane 0.10, tilt-quad 0.03, tailsitter-quad 0.00.
- At −10 °C: below 45 min even with a pre-warmed pack: osprey 42.9 min; below 45 min only when cold-soaked: tiltwing-tandem 42.9 min.
- The −10 °C pre-warmed verdict (SKY3-008, 45 min) depends on the pack cooling assumption for osprey (hA ×1: 42.9 min, hA ×0.5: 45.2 min, hA ×0.25: 46.9 min).

## Power efficiency

Reference mission (SKY3 reference mission): take-off and climb to 30 m, 4 s hold, front transition, 45 min cruise at the design cruise speed, back transition, 4 s hold, descent and landing. Battery margin = energy available above the 20 % reserve (to the cutoff at the landing-hover current) / mission energy − 1.

| Design | MTOW kg | Mission Wh | source | Margin % | VTOL Wh | Cruise Wh | V cr m/s | P cr W | Wh/km | Wh/km @V_br | P hover W | FM_el | DL N/m² | Transition Wh | Best-config cruise |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 8.14 | 184 | flown | +49 | 20.3 | 163 | 17.0 | 218 | 3.56 | 3.49 | 1094 | 0.53 | 120 | 2.90 (flown) | airplane mode |
| osprey | 8.08 | 245 | flown | +9 | 25.7 | 219 | 17.0 | 292 | 4.77 | 4.28 | 1373 | 0.54 | 116 | 3.85 (flown) | conversion 209 W (−83 W, not flown) |
| quadplane | 8.16 | 188 | flown | +47 | 19.4 | 168 | 17.0 | 224 | 3.66 | 3.61 | 1040 | 0.56 | 122 | 2.95 (flown) | airplane mode |
| tilt-tri | 8.07 | 217 | flown | +25 | 21.8 | 195 | 17.0 | 260 | 4.25 | 4.05 | 1169 | 0.53 | 130 | 3.24 (flown) | airplane mode |
| tailsitter-quad | 7.32 | 192 | flown | +45 | 17.5 | 175 | 18.0 | 233 | 3.60 | 3.51 | 958 | 0.52 | 109 | 2.47 (flown) | airplane mode |
| tiltwing-tandem | 8.47 | 247 | flown | +10 | 22.9 | 224 | 17.0 | 299 | 4.89 | 4.86 | 1126 | 0.52 | 113 | 5.15 (flown) | airplane mode |
| tilt-quad | 8.63 | 207 | flown | +30 | 24.2 | 182 | 17.0 | 243 | 3.97 | 3.91 | 1264 | 0.50 | 129 | 4.11 (flown) | airplane mode |

"Best-config cruise": cheapest trimmed configuration at the design speed. "conversion" = Osprey-style partial nacelle tilt on the wing-borne branch; the controller flies (and endurance / mission energy use) airplane mode. Transition Wh = front + back transition, booked to steady cruise speed (the acceleration from the fixed-wing hand-over to the cruise speed included).

**Efficiency profile vs energy.** The efficiency profile's rank 1 (tailsitter-quad, 86.5) is not the lowest-energy feasible design: tilt-2p2 needs 183.7 Wh for the reference mission vs 192.4 Wh (−4.8 %). Score points tailsitter-quad minus tilt-2p2: transitionEnergy +2.2, hoverPower +1.9, endurance −1.1, missionEnergy −2.3; hover power and transition energy are also inside the mission energy (counted twice). tailsitter-quad would need less energy only with ≥ 232 s (3.9 min) of extra hover per mission (hover 958 vs 1094 W) or ≥ 20 extra transition pairs (2.47 vs 2.90 Wh each).

Reference-mission energy by segment (Wh; source per segment in results.json):

| Design | takeoff | holdTakeoff | front | cruise | back | holdLanding | land | total |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 5.66 | 1.21 | 2.15 | 163 | 0.68 | 1.24 | 9.35 | 184 |
| osprey | 7.15 | 1.52 | 2.87 | 219 | 0.92 | 1.55 | 11.68 | 245 |
| quadplane | 5.45 | 1.15 | 2.19 | 168 | 0.58 | 1.18 | 8.84 | 188 |
| tilt-tri | 6.05 | 1.29 | 2.42 | 195 | 0.75 | 1.32 | 9.98 | 217 |
| tailsitter-quad | 4.65 | 1.07 | 1.69 | 175 | 0.68 | 1.10 | 8.30 | 192 |
| tiltwing-tandem | 5.64 | 1.25 | 2.67 | 224 | 2.36 | 1.25 | 9.71 | 247 |
| tilt-quad | 6.42 | 1.40 | 2.91 | 182 | 1.10 | 1.53 | 10.86 | 207 |

## Endurance, authority and gust metrics

| Design | Endur. 15 °C min | self-heat min | −10 °C soaked | pre-warmed | isothermal | 40 °C | pack max °C (40 °C) | T/W | T/W worst | bal. T/W worst | wind margin worst | head face | gust side m | gust head m | gust worst run m | complexity | transport |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 67.2 | 68.7 | 58.4 | 60.7 | 45.9 | 74.8 | 43 | 1.89 | 1.52 | 1.40 | 0.14 | nose | 0.40 | 0.18 | 0.49 | 8.00 | yes |
| osprey | 46.8 | 48.7 | 40.1 | 42.9 | 19.5 | 53.7 | 44 | 1.88 | 1.54 | 1.54 | 0.31 | nose | 1.40 | 0.42 | 3.07 | 6.50 | yes |
| quadplane | 66.1 | 67.6 | 57.6 | 59.9 | 47.8 | 73.4 | 43 | 1.81 | 1.50 | 1.48 | 0.10 | nose | 0.36 | 0.17 | 0.59 | 6.00 | yes |
| tilt-tri | 55.0 | 56.7 | 48.0 | 50.2 | 32.5 | 62.1 | 44 | 1.72 | 1.41 | 1.19 | 0.40 | nose | 0.28 | 0.16 | 0.37 | 8.50 | yes |
| tailsitter-quad | 64.8 | 66.2 | 56.5 | 58.7 | 50.0 | 72.0 | 43 | 1.84 | 1.54 | 1.47 | 0.00 | belly | 0.43 | 1.35 | 2.35 | 4.50 | yes |
| tiltwing-tandem | 47.8 | 49.4 | 42.9 | 45.0 | 31.0 | 52.9 | 44 | 1.85 | 1.48 | 1.47 | 0.23 | nose | 0.30 | 0.56 | 0.60 | 9.00 | yes |
| tilt-quad | 57.4 | 59.3 | 49.4 | 52.6 | 28.7 | 64.3 | 44 | 1.65 | 1.34 | 1.32 | 0.03 | nose | 0.29 | 0.15 | 0.34 | 11.00 | yes |

Gust side / head: hover-gust max horizontal hold error (40 s in 6.5 m/s mean wind + Dryden + 3.5 m/s gust from 90° / 0°), MEAN over 4 turbulence seed offsets (0, 5, 9, 13; = validate.js --seeds); "worst run" = worst single run over both directions and seeds (graded by SKY3-009b).

Endurance = minutes of cruise at the design speed after 90 s hover (stand-in for take-off, climb and landing) and both transitions, with the 20 % reserve (isothermal pack at the field temperature: the SKY3-001 figure). "self-heat": the same with the lumped pack thermal model. −10 °C: cold-soaked pack (starts at −10 °C) and pre-warmed pack (+20 °C at take-off) with self-heating; "isothermal" = pack held at −10 °C (lower bound). Thermal model: physics/battery.js packThermal/packTempRate.

Cold corner (−10 °C) vs pack cooling — cruise minutes cold-soaked / pre-warmed for the pack's convective conductance hA × factor (×1 = model default, 0.93 W/K for tilt-2p2; ×0.5 ≈ pack enclosed in the fuselage; ×0.25 ≈ insulated):

| Design | hA ×1 | hA ×0.5 | hA ×0.25 |
| :--- | ---: | ---: | ---: |
| tilt-2p2 | 58.4 / 60.7 | 59.8 / 63.8 | 60.7 / 66.3 |
| osprey | 40.1 / 42.9 | 41.8 / 45.2 | 42.6 / 46.9 |
| quadplane | 57.6 / 59.9 | 59.0 / 62.8 | 59.8 / 65.2 |
| tilt-tri | 48.0 / 50.2 | 49.1 / 52.8 | 49.9 / 54.7 |
| tailsitter-quad | 56.5 / 58.7 | 57.8 / 61.5 | 58.6 / 63.7 |
| tiltwing-tandem | 42.9 / 45.0 | 43.9 / 47.2 | 44.5 / 48.7 |
| tilt-quad | 49.4 / 52.6 | 51.4 / 55.6 | 52.4 / 57.7 |

| Design | mission ok | front s | front alt loss m | back s | touchdown m/s | max n_z air | peak W |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | yes | 7.7 | 0.05 | 7.3 | 0.57 | 1.39 | 2724 |
| osprey | yes | 10.4 | 0.02 | 8.7 | 0.57 | 1.35 | 2478 |
| quadplane | yes | 6.1 | 0.02 | 7.3 | 0.55 | 1.40 | 2926 |
| tilt-tri | yes | 7.8 | 0.03 | 7.2 | 0.57 | 1.38 | 2659 |
| tailsitter-quad | yes | 5.8 | 0.04 | 7.7 | 0.58 | 1.60 | 2342 |
| tiltwing-tandem | yes | 9.1 | 0.21 | 14.0 | 0.58 | 1.39 | 3252 |
| tilt-quad | yes | 8.0 | 0.01 | 6.5 | 0.56 | 1.39 | 3562 |

## Requirement compliance

| Requirement |  | tilt-2p2 | osprey | quadplane | tilt-tri | tailsitter-quad | tiltwing-tandem | tilt-quad |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| SKY3-001 | ≥ 45 min sustained fixed-wing flight | PASS | WARN | PASS | PASS | PASS | WARN | PASS |
| SKY3-002 | Autonomous VTOL → FW → VTOL transition | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-003 | Servo sizing for hinge loads | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-004 | Flight loads within ±2.5 g (×1.5 FoS → 3.75 g ultimate) | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-005 | Avionics bay / PX4 + companion | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-006 | Power distribution & protection | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-007 | CG within stability limits (FW static margin, hover balance) | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-008 | Operation −10 … +40 °C, gusts to 10 m/s | WARN | FAIL | WARN | FAIL | WARN | WARN | WARN |
| SKY3-009a | VTOL thrust-to-weight ≥ 1.8 | PASS | PASS | PASS | FAIL | PASS | PASS | FAIL |
| SKY3-009b | Hold hover in gusts (10 m/s) | PASS | WARN | PASS | PASS | WARN | PASS | PASS |
| SKY3-010 | Battery management | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-011 | Arming / kill interlock | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-012 | Prop clearance to structure & ground | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-013 | 7.5 min turnaround | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-014 | Fits sedan trunk (995×515 opening, 1065×945 floor) | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-015 | 7.5 min assembly | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-016 | Autonomous + manual control | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-017 | Payload up to 1.5 kg | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-018 | 5 min sensor swap | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-019 | Payload footprint ≥ 300 × 200 mm | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-020 | Touchdown ≤ 1.5 m/s | PASS | PASS | PASS | PASS | PASS | PASS | PASS |

Non-passing items (value / target):

- **tilt-2p2**: SKY3-008 WARN — T/W −10 °C 1.52 / 40 °C 2.01; endurance −10 °C 58.4 min cold-soaked / 60.7 min pre-warmed; peak pack temperature at 40 °C 42.9 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope)
- **osprey**: SKY3-001 WARN — 46.8 min (−10 °C 40.1, 40 °C 53.7) (target ≥ 45 min); SKY3-008 FAIL — T/W −10 °C 1.54 / 40 °C 1.88; endurance −10 °C 40.1 min cold-soaked / 42.9 min pre-warmed; peak pack temperature at 40 °C 44.5 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009b WARN — 3.07 m max drift (worst of 4 seeds × 2 directions; seed mean side 1.40 m / head-on 0.42 m, worst side 3.07 m / head-on 0.46 m); steady 10 m/s trim in all orientations (target < 2 m (fail > 4 m))
- **quadplane**: SKY3-008 WARN — T/W −10 °C 1.50 / 40 °C 1.95; endurance −10 °C 57.6 min cold-soaked / 59.9 min pre-warmed; peak pack temperature at 40 °C 42.8 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope)
- **tilt-tri**: SKY3-008 FAIL — T/W −10 °C 1.41 / 40 °C 1.87; endurance −10 °C 48.0 min cold-soaked / 50.2 min pre-warmed; peak pack temperature at 40 °C 43.6 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — 1.72 (moment-balanced 1.45, full-throttle cell current 35.9 A of 45 A) (target ≥ 1.8)
- **tailsitter-quad**: SKY3-008 WARN — T/W −10 °C 1.54 / 40 °C 1.96; endurance −10 °C 56.5 min cold-soaked / 58.7 min pre-warmed; peak pack temperature at 40 °C 42.7 °C; 10 m/s wind hover weathervaned only (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009b WARN — 2.35 m max drift (worst of 4 seeds × 2 directions; seed mean side 0.43 m / head-on 1.35 m, worst side 0.49 m / head-on 2.35 m); steady 10 m/s trim only when weathervaned (target < 2 m (fail > 4 m))
- **tiltwing-tandem**: SKY3-001 WARN — 47.8 min (−10 °C 42.9, 40 °C 52.9) (target ≥ 45 min); SKY3-008 WARN — T/W −10 °C 1.48 / 40 °C 2.05; endurance −10 °C 42.9 min cold-soaked / 45.0 min pre-warmed; peak pack temperature at 40 °C 44.1 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope)
- **tilt-quad**: SKY3-008 WARN — T/W −10 °C 1.34 / 40 °C 1.80; endurance −10 °C 49.4 min cold-soaked / 52.6 min pre-warmed; peak pack temperature at 40 °C 43.7 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — 1.65 (moment-balanced 1.62, full-throttle cell current 37.1 A of 45 A) (target ≥ 1.8)

Hard failures used for ranking (tradestudy.js hardFailures; designs with any rank behind all feasible ones):

- **tilt-2p2**: none
- **osprey**: SKY3-008 endurance at −10 °C 42.9 min < 45 min even with a pre-warmed (+20 °C) pack
- **quadplane**: none
- **tilt-tri**: SKY3-008 moment-balanced T/W at the worst temperature corner 1.19 < 1.3 (< 30 % control headroom in hover); SKY3-009 T/W 1.72 < 1.8
- **tailsitter-quad**: none
- **tiltwing-tandem**: none
- **tilt-quad**: SKY3-009 T/W 1.65 < 1.8

## Scores and ranks per weight profile

| Design | balanced score (rank) | efficiency score (rank) | robustness score (rank) | simplicity score (rank) | balanced rank, score only | efficiency rank, score only | robustness rank, score only | simplicity rank, score only |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 72.0 (3) | 85.8 (2) | 47.1 (2) | 75.6 (3) | 3 | 2 | 3 | 4 |
| osprey | 49.7 (7, HF) | 58.4 (7, HF) | 40.6 (6, HF) | 82.3 (5, HF) | 7 | 6 | 5 | 3 |
| quadplane | 74.8 (1) | 84.7 (3) | 50.1 (1) | 84.9 (2) | 1 | 3 | 2 | 2 |
| tilt-tri | 63.8 (5, HF) | 70.5 (5, HF) | 54.5 (5, HF) | 74.1 (6, HF) | 4 | 4 | 1 | 5 |
| tailsitter-quad | 74.1 (2) | 86.5 (1) | 27.1 (4) | 100.0 (1) | 2 | 1 | 7 | 1 |
| tiltwing-tandem | 51.9 (4) | 58.3 (4) | 44.8 (3) | 71.6 (4) | 6 | 7 | 4 | 6 |
| tilt-quad | 60.6 (6, HF) | 70.3 (6, HF) | 37.6 (7, HF) | 66.7 (7, HF) | 5 | 5 | 6 | 7 |

HF = hard requirement failure (ranked last in the first set of columns). Profiles: **balanced** endurance 0.3, hoverPower 0.1, transitionEnergy 0.1, gustHold 0.15, complexity 0.15, mass 0.1, transport 0.1; **efficiency** missionEnergy 0.5, endurance 0.2, hoverPower 0.15, transitionEnergy 0.15; **robustness** gustHold 0.35, twMargin 0.25, windMargin 0.2, enduranceCold 0.2; **simplicity** complexity 0.5, mass 0.25, transport 0.25.

Per-criterion normalised scores (0…1) used by the profiles:

| Design | endurance | hoverPower | transitionEnergy | gustHold | complexity | mass | transport | missionEnergy | twMargin | windMargin | enduranceCold |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.49 | 0.88 | 0.85 | 0.83 | 0.56 | 0.90 | 1.00 | 1.00 | 0.20 | 0.35 | 0.30 |
| osprey | 0.04 | 0.70 | 0.64 | 0.38 | 0.69 | 0.91 | 1.00 | 0.75 | 0.48 | 0.78 | 0.00 |
| quadplane | 0.47 | 0.92 | 0.84 | 0.86 | 0.75 | 0.90 | 1.00 | 0.98 | 0.36 | 0.26 | 0.28 |
| tilt-tri | 0.22 | 0.82 | 0.76 | 0.95 | 0.53 | 0.91 | 1.00 | 0.85 | 0.00 | 0.99 | 0.07 |
| tailsitter-quad | 0.44 | 1.00 | 1.00 | 0.39 | 1.00 | 1.00 | 1.00 | 0.95 | 0.33 | 0.00 | 0.26 |
| tiltwing-tandem | 0.06 | 0.85 | 0.48 | 0.71 | 0.50 | 0.86 | 1.00 | 0.74 | 0.35 | 0.57 | 0.00 |
| tilt-quad | 0.28 | 0.76 | 0.60 | 0.94 | 0.41 | 0.85 | 1.00 | 0.89 | 0.04 | 0.08 | 0.10 |

Criteria: endurance = Cruise endurance (enduranceMin, threshold 45 → 90); hoverPower = Hover power (hoverPowerW, relative); transitionEnergy = Transition energy (both ways) (transitionEnergyWh, relative); gustHold = Hover gust hold (worst of side / head-on) (gustHoldErrM, logTolerance 4 → 0.25 m); complexity = Mechanical complexity (complexityIndex, relative); mass = Takeoff mass (mtow, relative); transport = Sedan-trunk transport (transportScore, passfail); missionEnergy = Reference-mission energy (missionEnergyWh, relative); twMargin = Moment-balanced T/W, worst temperature corner (twBalancedWorst, threshold 1.3 → 1.8); windMargin = 10 m/s wind hover thrust margin (worst orientation) (windMarginWorst, threshold 0 → 0.4); enduranceCold = Endurance at −10 °C (cold-soaked pack) (enduranceColdMin, threshold 45 → 90).

## Rank robustness (Monte-Carlo over weights)

4000 weight vectors per scheme (seed 12345): uniform on the simplex of 11 criteria (endurance, hoverPower, transitionEnergy, gustHold, complexity, mass, transport, missionEnergy, twMargin, windMargin, enduranceCold), and Dirichlet around each profile (κ = 40). P1 = probability of rank 1, P3 = of a top-3 rank, R̄ = mean rank.

Hard fails ranked last:

| Design | uniform P1 / P3 / R̄ | balanced P1 / P3 / R̄ | efficiency P1 / P3 / R̄ | robustness P1 / P3 / R̄ | simplicity P1 / P3 / R̄ |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.12 / 0.99 / 2.4 | 0.00 / 1.00 / 2.7 | 0.29 / 1.00 / 1.7 | 0.01 / 1.00 / 2.2 | 0.00 / 1.00 / 3.0 |
| osprey (HF) | 0.00 / 0.00 / 6.2 | 0.00 / 0.00 / 7.0 | 0.00 / 0.00 / 7.0 | 0.00 / 0.00 / 6.3 | 0.00 / 0.00 / 5.0 |
| quadplane | 0.51 / 1.00 / 1.5 | 0.57 / 1.00 / 1.4 | 0.00 / 1.00 / 3.0 | 0.94 / 1.00 / 1.1 | 0.00 / 1.00 / 2.0 |
| tilt-tri (HF) | 0.00 / 0.00 / 5.2 | 0.00 / 0.00 / 5.0 | 0.00 / 0.00 / 5.5 | 0.00 / 0.00 / 5.0 | 0.00 / 0.00 / 6.0 |
| tailsitter-quad | 0.36 / 0.89 / 2.2 | 0.43 / 1.00 / 1.9 | 0.71 / 1.00 / 1.3 | 0.00 / 0.00 / 4.0 | 1.00 / 1.00 / 1.0 |
| tiltwing-tandem | 0.01 / 0.11 / 3.9 | 0.00 / 0.00 / 4.0 | 0.00 / 0.00 / 4.0 | 0.05 / 1.00 / 2.7 | 0.00 / 0.00 / 4.0 |
| tilt-quad (HF) | 0.00 / 0.00 / 6.6 | 0.00 / 0.00 / 6.0 | 0.00 / 0.00 / 5.5 | 0.00 / 0.00 / 6.6 | 0.00 / 0.00 / 7.0 |

Score only (hard fails ignored):

| Design | uniform P1 / P3 / R̄ | balanced P1 / P3 / R̄ | efficiency P1 / P3 / R̄ | robustness P1 / P3 / R̄ | simplicity P1 / P3 / R̄ |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.04 / 0.86 / 2.8 | 0.00 / 1.00 / 2.7 | 0.29 / 1.00 / 1.7 | 0.00 / 0.77 / 3.3 | 0.00 / 0.00 / 4.0 |
| osprey (HF) | 0.01 / 0.12 / 5.1 | 0.00 / 0.00 / 6.8 | 0.00 / 0.00 / 6.5 | 0.00 / 0.10 / 5.0 | 0.00 / 1.00 / 3.0 |
| quadplane | 0.38 / 0.96 / 1.8 | 0.57 / 1.00 / 1.4 | 0.00 / 1.00 / 3.0 | 0.24 / 0.95 / 1.9 | 0.00 / 1.00 / 2.0 |
| tilt-tri (HF) | 0.21 / 0.38 / 3.3 | 0.00 / 0.03 / 4.0 | 0.00 / 0.00 / 4.5 | 0.76 / 0.98 / 1.3 | 0.00 / 0.00 / 5.0 |
| tailsitter-quad | 0.35 / 0.67 / 2.8 | 0.43 / 0.97 / 1.9 | 0.71 / 1.00 / 1.3 | 0.00 / 0.00 / 7.0 | 1.00 / 1.00 / 1.0 |
| tiltwing-tandem | 0.00 / 0.01 / 5.9 | 0.00 / 0.00 / 6.2 | 0.00 / 0.00 / 6.5 | 0.00 / 0.19 / 3.9 | 0.00 / 0.00 / 6.0 |
| tilt-quad (HF) | 0.00 / 0.00 / 6.2 | 0.00 / 0.00 / 5.0 | 0.00 / 0.00 / 4.5 | 0.00 / 0.00 / 5.6 | 0.00 / 0.00 / 7.0 |

## Sensitivity of the efficiency ranking to physical assumptions

One-at-a-time perturbations applied to every design (first-order recomputation from each design's trimmed operating points; method: perturbMetrics in tradestudy.js). Ranked by the efficiency-profile score alone (hard fails ignored, so the effect on the efficiency ORDER is isolated); "best feasible" = highest-scoring design without a hard failure.

| Case | type | order | best feasible | τ | changed | lowest mission energy |
| :--- | :--- | :--- | :--- | ---: | :--- | :--- |
| baseline |  | tailsitter-quad > tilt-2p2 > quadplane > tilt-tri > tilt-quad > osprey > tiltwing-tandem | tailsitter-quad | 1.00 |  | tilt-2p2 (next quadplane +2.1 %) |
| C_D0 +15 % (all designs) | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tailsitter-quad | 0.90 | yes | tilt-2p2 (next quadplane +2.3 %) |
| C_D0 −15 % (all designs) | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-tri > tilt-quad > osprey > tiltwing-tandem | tailsitter-quad | 1.00 |  | tilt-2p2 (next quadplane +1.9 %) |
| Battery specific energy +10 % (same mass) | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tailsitter-quad | 0.90 | yes | tilt-2p2 (next quadplane +2.1 %) |
| Battery specific energy −10 % (same mass) | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-tri > tilt-quad > osprey > tiltwing-tandem | tailsitter-quad | 1.00 |  | tilt-2p2 (next quadplane +2.1 %) |
| Cruise propulsive efficiency +0.05 | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-tri > tilt-quad > osprey > tiltwing-tandem | tailsitter-quad | 1.00 |  | tilt-2p2 (next quadplane +1.9 %) |
| Cruise propulsive efficiency −0.05 | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-quad > tilt-tri > tiltwing-tandem > osprey | tailsitter-quad | 0.81 | yes | tilt-2p2 (next quadplane +2.3 %) |
| Hover figure of merit +0.05 | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tailsitter-quad | 0.90 | yes | tilt-2p2 (next quadplane +2.2 %) |
| Hover figure of merit −0.05 | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-tri > tilt-quad > tiltwing-tandem > osprey | tailsitter-quad | 0.90 | yes | tilt-2p2 (next quadplane +2.0 %) |
| Hotel power +15 W (e.g. Jetson "Super" mode) | physics | tailsitter-quad > tilt-2p2 > quadplane > tilt-tri > tilt-quad > osprey > tiltwing-tandem | tailsitter-quad | 1.00 |  | tilt-2p2 (next quadplane +2.0 %) |
| Cruise at V_be,c (≥ 1.25 V_s) instead of the design speed | operating | tilt-2p2 > tailsitter-quad > quadplane > tilt-tri > tilt-quad > osprey > tiltwing-tandem | tilt-2p2 | 0.90 | yes | tilt-2p2 (next quadplane +5.0 %) |
| Cruise in the cheapest trimmed configuration (Osprey: partial conversion; NOT flown by the controller) | operating | tailsitter-quad > tilt-2p2 > quadplane > osprey > tilt-tri > tilt-quad > tiltwing-tandem | tailsitter-quad | 0.81 | yes | osprey (next tilt-2p2 +0.7 %) |

Reference-mission energy (Wh) / battery margin (%) per case:

| Case | tilt-2p2 | osprey | quadplane | tilt-tri | tailsitter-quad | tiltwing-tandem | tilt-quad |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| baseline | 184 / +49 | 245 / +9 | 188 / +47 | 217 / +25 | 192 / +45 | 247 / +10 | 207 / +30 |
| cd0+15 | 197 / +39 | 262 / +1 | 202 / +36 | 234 / +16 | 206 / +35 | 262 / +4 | 221 / +21 |
| cd0-15 | 170 / +61 | 228 / +17 | 173 / +59 | 200 / +35 | 179 / +56 | 233 / +17 | 192 / +40 |
| batt+10 | 184 / +64 | 245 / +20 | 188 / +62 | 217 / +38 | 192 / +59 | 247 / +21 | 207 / +43 |
| batt-10 | 184 / +34 | 245 / −2 | 188 / +32 | 217 / +12 | 192 / +30 | 247 / −1 | 207 / +17 |
| etaCr+05 | 172 / +59 | 222 / +20 | 176 / +57 | 199 / +36 | 180 / +55 | 228 / +19 | 193 / +39 |
| etaCr-05 | 197 / +39 | 275 / −3 | 202 / +36 | 239 / +13 | 207 / +34 | 271 / +0 | 223 / +20 |
| fm+05 | 182 / +52 | 242 / +11 | 186 / +50 | 215 / +27 | 191 / +47 | 245 / +12 | 205 / +33 |
| fm-05 | 186 / +46 | 247 / +6 | 189 / +44 | 219 / +22 | 194 / +42 | 250 / +7 | 209 / +26 |
| hotel+15 | 195 / +40 | 256 / +3 | 199 / +38 | 229 / +18 | 204 / +36 | 259 / +5 | 218 / +23 |
| vbe | 155 / +77 | 178 / +50 | 163 / +69 | 180 / +51 | 171 / +63 | 207 / +32 | 179 / +50 |
| bestConfig | 184 / +49 | 182 / +46 | 188 / +47 | 217 / +25 | 192 / +45 | 247 / +10 | 207 / +30 |

## Cross-reference: closed-loop validation sweep (not scored)

From `docs/validation/robustness-seeds.json` (generated 2026-12-22T01:35:14.591Z, seeds 0, 5, 9, 13): passed runs / runs. The study's own missions are calm transitions and hover gusts; transition missions in 6.5 m/s steady wind with turbulence (wind from 0° / 90° / 180°) are not part of the scores.

| Design | wind 0° | wind 90° | wind 180° | all wind | all cases |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 4/4 | 4/4 | 3/4 | 11/12 | 59/60 |
| osprey | 4/4 | 3/4 | 0/4 | 7/12 | 50/60 |
| quadplane | 4/4 | 4/4 | 3/4 | 11/12 | 59/60 |
| tilt-tri | 4/4 | 4/4 | 3/4 | 11/12 | 59/60 |
| tailsitter-quad | 2/4 | 1/4 | 2/4 | 5/12 | 53/60 |
| tiltwing-tandem | 1/4 | 3/4 | 4/4 | 8/12 | 56/60 |
| tilt-quad | 4/4 | 4/4 | 3/4 | 11/12 | 59/60 |

## Notes

- Cold-weather policy (tradestudy.js header): pre-warmed pack below 45 min at −10 °C → hard fail SKY3-008; cold-soaked only → warn (keep packs in an insulated, heated box until take-off).
- Gust criterion: worse of the side (90°) and head-on (0°) hover-gust hold errors, each the mean over 4 turbulence seeds (SKY3-009b grades the worst run); log scale from 4 m (score 0) to 0.25 m (score 1).
- Sensitivity cases: cd0+15, cd0-15, batt+10, batt-10, etaCr+05, etaCr-05, fm+05, fm-05, hotel+15, vbe, bestConfig.

