# Configuration trade study — results

Generated 2026-12-22T08:24:11.109Z by `node scripts/trade-study.js` (FULL: flown transition-test mission and hover-gust missions from 90° and 0°); field temperature 15 °C, 7 presets, 412 s wall time on 4 worker(s). Method: header of `src/analysis/tradestudy.js`; requirement grading: `src/analysis/requirements.js`. All numbers: `results.json`.

## Summary (factual)

- Reference-mission energy (45 min cruise at each design's cruise speed + VTOL segments): lowest tilt-2p2 184 Wh, highest tiltwing-tandem 248 Wh (+35 %). Order: tilt-2p2 184, quadplane 188, tailsitter-quad 192, tilt-quad 207, tilt-tri 217, osprey 244, tiltwing-tandem 248.
- Segment energies: flown (flown = transition-test mission segments with the cruise extended to 45 min at the trimmed cruise power; estimated = momentum theory and the power curve).
- Battery margin over the reference mission (energy above the 20 % reserve / mission energy − 1): tilt-2p2 +49 %, quadplane +47 %, tailsitter-quad +45 %, tilt-quad +30 %, tilt-tri +25 %, tiltwing-tandem +10 %, osprey +9 %; positive for all.
- Hard requirement failures: osprey (SKY3-008: endurance at −10 °C 42.9 min < 45 min even with a pre-warmed (+20 °C) pack); tilt-tri (SKY3-008: moment-balanced T/W at the worst temperature corner 1.19 < 1.3 (< 30 % control headroom in hover); SKY3-009: T/W 1.72 < 1.8); tiltwing-tandem (SKY3-008: endurance at −10 °C 44.98 min < 45 min even with a pre-warmed (+20 °C) pack); tilt-quad (SKY3-009: T/W 1.65 < 1.8).
- Rank 1 per weight profile (hard fails ranked last): balanced quadplane (74.1), efficiency tilt-2p2 (82.4), robustness quadplane (60.7), simplicity tailsitter-quad (100.0).
- Hover / transition exposure (unscored; both are already inside the mission energy): quadplane (+3.9 Wh) catches up with tilt-2p2 after 4.3 min of extra hover / never on extra transitions; tailsitter-quad (+8.7 Wh) catches up with tilt-2p2 after 3.8 min of extra hover / 21.5 extra transition pairs; tailsitter-quad (+4.7 Wh) catches up with quadplane after 3.5 min of extra hover / 9.8 extra transition pairs.
- Unscored conversion-cruise variant (cheapest trimmed configuration at the design speed instead of airplane mode; every preset cruises in airplane mode, the controller's partial-conversion cruise control.cruiseTiltDeg is opt-in): osprey −83.8 W (−28.7 %; −23.6 % with the tilted-nacelle drag the physics omits) by partial conversion (tilt servo 34°, 56° short of airplane mode; rotors carry 19 % of the weight) → mission energy 244 → 182 Wh (193 Wh nacelle-corrected); its hard failure SKY3-008 disappears (−10 °C pre-warmed endurance 42.9 → 57.6 min, nacelle-corrected 54.5 min); tiltwing-tandem −4.9 W (−1.7 %) by re-trimming the airplane-mode configuration (pitch / flaps; no conversion) → mission energy 248 → 244 Wh; its hard failure SKY3-008 disappears (−10 °C pre-warmed endurance 44.98 → 45.7 min, nacelle-corrected 45.7 min); no gain: tilt-2p2, tilt-tri, tilt-quad; not applicable: quadplane, tailsitter-quad. Flown check: osprey flown with control.cruiseTiltDeg 56° (tilt servo 34°): mean cruise power 292 → 209 W (trim 292 → 208 W), flown reference-mission energy 244.6 → 182.7 Wh (trim estimate 244.4 → 181.6 Wh). Mission-energy order of the designs without a hard failure: baseline tilt-2p2 < quadplane < tailsitter-quad; variant osprey < tilt-2p2 < quadplane < tailsitter-quad < tiltwing-tandem; nacelle-corrected tilt-2p2 < quadplane < tailsitter-quad < osprey < tiltwing-tandem.
- Prop-pitch matching (unscored; only the pitch of the airplane-mode thrust props changed, T/W ≥ 1.8 kept; first-order mission energy): tilt-2p2 184 → 173 Wh (pitch ×1.33), osprey 244 → 244 Wh (pitch ×1.00), quadplane 188 → 183 Wh (pitch ×1.33), tilt-tri 217 → — (no pitch with T/W ≥ 1.8), tailsitter-quad 192 → 182 Wh (pitch ×1.17), tiltwing-tandem 248 → 229 Wh (pitch ×1.17), tilt-quad 207 → — (no pitch with T/W ≥ 1.8). Order of the designs without a hard failure at their best such pitch: tilt-2p2 < tailsitter-quad < quadplane.
- P(rank 1) with weights uniform on the simplex (4000 samples, hard fails last): quadplane 0.72, tilt-2p2 0.16, tailsitter-quad 0.12.
- P(rank 1) with weights sampled around the efficiency profile (4000 samples, hard fails last): tilt-2p2 1.00.
- Efficiency-profile score order (hard fails ignored): tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem. Rank 1 (tilt-2p2) unchanged in 11 of 11 one-at-a-time perturbations; min Kendall τ 0.71.
- Hover gust hold, controller error on its navigation estimate (scored), worse of side / head-on, mean over 4 turbulence seeds; true drift incl. GNSS/EKF position error (graded by SKY3-009b: target 2 m, fail 4 m), worst single run in brackets: tilt-quad 0.37 m (0.90), tilt-tri 0.37 m (0.91), quadplane 0.42 m (0.87), tilt-2p2 0.45 m (0.93), tiltwing-tandem 0.60 m (0.91), osprey 1.34 m (3.02), tailsitter-quad 1.45 m (2.25).
- Steady 10 m/s wind hover thrust margin, worst orientation: tilt-tri 0.40, osprey 0.31, tiltwing-tandem 0.23, tilt-2p2 0.14, quadplane 0.10, tilt-quad 0.03, tailsitter-quad 0.00.
- Wind-transition pass fraction (closed-loop validation sweep, 6.5 m/s + turbulence from 0° / 90° / 180°, all seeds; scored as transitionRobustness in the robustness profile only): tilt-2p2 1.00 (12/12), quadplane 1.00 (12/12), tilt-tri 1.00 (12/12), tilt-quad 1.00 (12/12), osprey 0.75 (9/12), tiltwing-tandem 0.50 (6/12), tailsitter-quad 0.25 (3/12).
- At −10 °C: below 45 min even with a pre-warmed pack: osprey 42.9 min, tiltwing-tandem 44.98 min; below 45 min only when cold-soaked: none.
- The −10 °C pre-warmed verdict (SKY3-008, 45 min) depends on the pack cooling assumption for osprey (hA ×1: 42.9 min, hA ×0.5: 45.2 min, hA ×0.25: 46.9 min); tiltwing-tandem (hA ×1: 44.98 min, hA ×0.5: 47.1 min, hA ×0.25: 48.7 min).

## Power efficiency

Reference mission (SKY3 reference mission): take-off and climb to 30 m, 4 s hold, front transition, 45 min cruise at the design cruise speed, back transition, 4 s hold, descent and landing. Battery margin = energy available above the 20 % reserve (to the cutoff at the landing-hover current) / mission energy − 1.

| Design | MTOW kg | Mission Wh | source | Margin % | VTOL Wh | Cruise Wh | V cr m/s | P cr W | Wh/km | Wh/km @V_br | P hover W | FM_el | DL N/m² | Transition Wh | Best-config cruise |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 8.14 | 184 | flown | +49 | 20.3 | 163 | 17.0 | 218 | 3.56 | 3.49 | 1094 | 0.53 | 120 | 2.87 (flown) | airplane mode |
| osprey | 8.08 | 244 | flown | +9 | 25.5 | 219 | 17.0 | 292 | 4.77 | 4.28 | 1373 | 0.54 | 116 | 3.80 (flown) | conversion 209 W (−83 W, not in the preset) |
| quadplane | 8.16 | 188 | flown | +47 | 19.5 | 168 | 17.0 | 224 | 3.66 | 3.61 | 1040 | 0.56 | 122 | 2.95 (flown) | airplane mode |
| tilt-tri | 8.07 | 217 | flown | +25 | 21.9 | 195 | 17.0 | 260 | 4.25 | 4.05 | 1169 | 0.53 | 130 | 3.23 (flown) | airplane mode |
| tailsitter-quad | 7.32 | 192 | flown | +45 | 17.4 | 175 | 18.0 | 233 | 3.60 | 3.51 | 958 | 0.52 | 109 | 2.46 (flown) | airplane mode |
| tiltwing-tandem | 8.47 | 248 | flown | +10 | 23.1 | 224 | 17.0 | 299 | 4.89 | 4.86 | 1126 | 0.52 | 113 | 5.25 (flown) | airplane mode |
| tilt-quad | 8.63 | 207 | flown | +30 | 24.3 | 182 | 17.0 | 243 | 3.97 | 3.91 | 1264 | 0.50 | 129 | 4.14 (flown) | airplane mode |

"Best-config cruise": cheapest trimmed configuration at the design speed. "conversion" = Osprey-style partial nacelle tilt on the wing-borne branch; the presets fly (and endurance / mission energy use) airplane mode (partial conversion: opt-in control.cruiseTiltDeg, flown check in the conversion-cruise section). Transition Wh = front + back transition, booked to steady cruise speed (the acceleration from the fixed-wing hand-over to the cruise speed included).

The efficiency profile's rank 1 (tilt-2p2) is also the lowest-energy feasible design.

### Hover / transition exposure (unscored sensitivity)

Hover power and transition energy are already inside the reference-mission energy (≈ 1 min of hover and one transition pair), so they are not scored again (the efficiency profile is missionEnergy 0.75, enduranceCold 0.25). The tables show how the mission energy grows if operations add hover time (wind holds, aborted landings; at the trimmed field hover power) or transition pairs (go-arounds; at the flown front + back transition energy). Designs ordered by reference-mission energy; HF = hard requirement failure.

| Design | P hover W | +0 min hover Wh | +1 min hover Wh | +2 min hover Wh | +4 min hover Wh | +6 min hover Wh |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 1094 | 183.7 | 202.0 | 220.2 | 256.7 | 293.1 |
| quadplane | 1040 | 187.6 | 205.0 | 222.3 | 256.9 | 291.6 |
| tailsitter-quad | 958 | 192.4 | 208.3 | 224.3 | 256.2 | 288.2 |
| tilt-quad (HF) | 1264 | 206.8 | 227.8 | 248.9 | 291.0 | 333.2 |
| tilt-tri (HF) | 1169 | 217.1 | 236.5 | 256.0 | 295.0 | 334.0 |
| osprey (HF) | 1373 | 244.4 | 267.3 | 290.2 | 335.9 | 381.7 |
| tiltwing-tandem (HF) | 1126 | 247.6 | 266.4 | 285.1 | 322.7 | 360.2 |

| Design | E transition pair Wh | +0 pairs Wh | +1 pairs Wh | +2 pairs Wh | +4 pairs Wh |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 2.87 | 183.7 | 186.6 | 189.4 | 195.2 |
| quadplane | 2.95 | 187.6 | 190.6 | 193.5 | 199.4 |
| tailsitter-quad | 2.46 | 192.4 | 194.8 | 197.3 | 202.2 |
| tilt-quad (HF) | 4.14 | 206.8 | 210.9 | 215.0 | 223.3 |
| tilt-tri (HF) | 3.23 | 217.1 | 220.3 | 223.5 | 230.0 |
| osprey (HF) | 3.80 | 244.4 | 248.2 | 252.0 | 259.6 |
| tiltwing-tandem (HF) | 5.25 | 247.6 | 252.9 | 258.1 | 268.6 |

Break-even between the 3 lowest-energy feasible designs (tilt-2p2, quadplane, tailsitter-quad): quadplane vs tilt-2p2 (+3.9 Wh): 4.3 min extra hover, never on transitions; tailsitter-quad vs tilt-2p2 (+8.7 Wh): 3.8 min extra hover, 21.5 extra transition pairs; tailsitter-quad vs quadplane (+4.7 Wh): 3.5 min extra hover, 9.8 extra transition pairs.

Flown 45-min spot check (dated record of the final review, not re-run by this script; FLOWN_SPOT_CHECKS in scripts/trade-study.js): complete transition-test missions with a 2700 s cruise give tilt-2p2 183.9 Wh (the study's sensors) vs 183.7 Wh here at the time (+0.10 %), tilt-2p2 183.7 Wh (ideal sensors) vs 183.7 Wh here at the time (−0.02 %), quadplane 187.9 Wh (the study's sensors) vs 187.6 Wh here at the time (+0.13 %), quadplane 187.5 Wh (ideal sensors) vs 187.6 Wh here at the time (−0.06 %), osprey 244.6 Wh (the study's sensors) vs 244.4 Wh here at the time (+0.09 %).

### Conversion-cruise variant (unscored)

For every tilting design `performance.conversionCruiseStudy` trims, at 14–22 m/s and the design speed, airplane mode against the cheapest hover/transition-configuration trim (all candidate tilt families, then a fixed-pitch scan of the winner; same full-model physics and feasibility rules). "conversion" = rotors tilted ≥ 5° away from airplane mode; "re-trim" = the cheapest trim is the airplane-mode configuration itself with other pitch / flap settings. Every preset cruises in airplane mode (the controller's partial-conversion cruise, control.cruiseTiltDeg, is opt-in), so this does NOT enter endurance, mission energy or any score: variant mission energy = reference-mission energy − ΔP × 45 min (trim estimate). "nacelle drag rotated" re-trims both configurations with each motor nacelle's drag area turned with its rotor (the physics keeps the cruise-orientation nacelle CdA at every tilt, which flatters a tilted nacelle).

| Design | config at V_c | P airplane W | P cheapest W | saving | saving, nacelle drag rotated | Mission Wh | variant Wh | variant, nacelle-corr. Wh | −10 °C pre-warmed min: baseline / variant / nacelle-corr. |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | airplane mode | 217.7 | 217.7 | — | — | 184 | 184 | 184 | 60.7 / 60.7 / 60.7 |
| osprey | conversion, tilt servo 34° (56° short), rotor lift 19 % | 291.8 | 208.0 | −83.8 W (−28.7 %) | −69.0 W (−23.6 %) | 244 (HF SKY3-008) | 182 | 193 | 42.9 / 57.6 / 54.5 |
| quadplane | n/a (lift + cruise rotors: no tilting rotors) | — | — | — | — | 188 | 188 | 188 | 59.9 / 59.9 / 59.9 |
| tilt-tri | airplane mode | 260.1 | 260.1 | — | — | 217 (HF SKY3-008, SKY3-009) | 217 (HF SKY3-008, SKY3-009) | 217 (HF SKY3-008, SKY3-009) | 50.2 / 50.2 / 50.2 |
| tailsitter-quad | n/a (tailsitter: no tilting rotors (body pitch is the transition variable)) | — | — | — | — | 192 | 192 | 192 | 58.7 / 58.7 / 58.7 |
| tiltwing-tandem | re-trim (airplane configuration) | 299.2 | 294.2 | −4.9 W (−1.7 %) | — | 248 (HF SKY3-008) | 244 | 244 | 44.98 / 45.7 / 45.7 |
| tilt-quad | airplane mode | 243.1 | 243.1 | — | — | 207 (HF SKY3-009) | 207 (HF SKY3-009) | 207 (HF SKY3-009) | 52.6 / 52.6 / 52.6 |

HF = hard requirement failure of that column's metrics. The variant re-evaluates the hard failures with the cheaper cruise power (perturbMetrics 'cruiseSaving': field endurance, battery margin and the −10 °C cold-soaked / pre-warmed endurance with the cold cruise shaft power scaled by the same ratio), because cruise power decides SKY3-001 and the SKY3-008 cold verdict.

**Flown check** (tradestudy.flyConversionCruise; designs whose design-speed optimum is a genuine partial conversion): the transition-test mission flown twice with the same seed and sensors (realistic, no pitot scale error) and the full 45 min cruise at the design speed — airplane mode (the preset) and the controller's opt-in partial-conversion cruise with control.cruiseTiltDeg = the trimmed optimum's tilt back from airplane mode. Flown W = mean power over all cruise phases (incl. the acceleration after the hand-over and the tilt slew). Flown mission Wh = flown take-off, holds, transitions, landing and cruise; compare it with "Mission Wh" (airplane mode) and "variant Wh" (trim estimate) above. "variant, flown saving" = the reference-mission energy with the flown instead of the trimmed cruise saving (hard fails re-evaluated).

| Design | cruiseTiltDeg | flown tilt servo ° | airplane W trim / flown | conversion W trim / flown | saving W trim / flown | flown mission Wh airplane / conversion | variant Wh trim / flown saving | clean flight |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| osprey | 56.0 | 34.0 | 291.8 / 292.0 | 208.0 / 209.5 | 83.8 / 82.5 | 244.6 / 182.7 | 181.6 / 182.5 | yes |

Saving of the cheapest trimmed configuration vs airplane mode by airspeed (% of the airplane-mode power; in brackets with the nacelle drag rotated; r = re-trim of the airplane configuration, — = airplane mode is cheapest):

| Design | 14 m/s | 16 m/s | 17 m/s | 18 m/s | 20 m/s | 22 m/s |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | — | — | — | — | 0.3 r | — |
| osprey | 22.3 (17.8) | 27.0 (22.5) | 28.7 (23.6) | 30.0 (24.8) | 31.9 (26.2) | 32.5 (26.6) |
| tilt-tri | — | — | — | — | 0.2 r | — |
| tiltwing-tandem | 3.0 r | — | 1.7 r | 2.0 r | 0.8 r | — |
| tilt-quad | — | — | — | — | — | — |

**osprey at 17 m/s — where the 84 W come from** (bus power = shaft power + motor/ESC losses + avionics; shaft power = airframe drag power + rotor losses; rotor loss = shaft power − rotor force · velocity = induced + profile incl. H-force work; induced = ideal uniform-inflow Glauert T·v_i):

| Term (W) | airplane mode | conversion | Δ |
| :--- | ---: | ---: | ---: |
| bus power | 291.8 | 208.0 | −83.8 |
| motor + ESC losses | 48.4 | 34.7 | −13.7 |
| wing induced drag power (strip model, local q) | 41.0 | 26.7 | −14.3 |
|   same, Trefftz-plane check L²/(q∞πb²e)·V | 41.2 | 26.2 | −15.0 |
| other airframe drag power (profile, tails, body) | 58.0 | 58.6 | +0.6 |
| rotor induced (ideal) | 1.2 | 8.2 | +7.0 |
| rotor profile + other losses | 113.3 | 49.9 | −63.4 |
| closure (trim residual × V) | 0.00 | 0.00 | −0.00 |

Rotor operating points (identical rotors merged) — airplane mode: T 2.9 N, 2694 rpm, disk incidence 2°, J 0.57, μ 0.01, CT/σ 0.012, F·v/P_shaft 0.46, |M_hub| 0.07 N·m; conversion: T 7.7 N, 1756 rpm, disk incidence 58°, J 0.47, μ 0.24, CT/σ 0.075, F·v/P_shaft 0.59, |M_hub| 1.27 N·m. Lift shares in conversion: wing 80 %, rotors 19 %.

**Physics audit verdict.** The saving is genuine within the model and has a physical cause — prop matching — not a numerical one. In airplane mode the osprey's fixed-pitch props need only 2.9 N each, so they turn close to their zero-thrust advance ratio (J = 0.57 vs J₀ ≈ 0.61, CT/σ = 0.012): propulsive efficiency 0.46, rotor profile loss 113 W of 213 W shaft power while the ideal momentum-theory loss is only 1.2 W. Partially converted, the disks meet the flow at 58° incidence (axial inflow 0.15 instead of 0.18 of the tip speed), carry 19 % of the weight plus the thrust at 1756 instead of 2694 rpm (CT/σ 0.075, μ 0.24): rotor profile loss −63 W (∝ Ω³), induced +7 W, wing induced drag −14 W (smaller wing C_L), motor/ESC −14 W. Checks: the energy balance closes (0.00 W); the strip model's wing induced drag matches the Trefftz-plane value of the same lift (26.7 vs 26.2 W in conversion: no slipstream credit); the H-force (1.86 N per rotor) and its work are included; both rotor operating points lie inside the fully used rotor-table grid (λc 0.18 / 0.15, μ 0.01 / 0.24; no edge blending); a textbook momentum + mean-profile-drag estimate computed from the blade section data without the rotor tables (κT·v_i + σc̄_d/8·ρA(ΩR)³·F(λ)·(1 + 3 … 4.65 μ²), performance.js closedFormRotorLoss) gives rotor losses of 124 W in airplane mode and 45–49 W in conversion vs the model's 114 and 58 W: a rotor-loss change of −79 … −75 W vs the model's −56 W — the rotor tables do not inflate the saving; a separate blade-element calculation written from scratch for this audit (Dec 2026; same blade geometry and section coefficients, own solver, uniform Glauert inflow, azimuth-averaged) agreed with the table shaft powers within ≈ 1 % in axial flow and ≈ 5–6 % in the oblique case, the tables being higher; a second blade-element/momentum code written independently in the final review (Dec 2026; annular Glauert momentum with Prandtl tip loss, and a uniform-disk variant; 60 radial × 48 azimuth stations; the rotors re-solved at the trimmed thrust, axial and in-plane inflow) reproduces the airplane-mode propulsive efficiency (0.46–0.47 vs 0.46) and, with the same section polar, the rotor-loss change of the conversion (−57.6 / −56.5 W vs the model's −56.4 W); with a cruder post-stall section model (lift capped, +0.3 drag) the change is −47 … −48 W: ≈ 20 % of the converted rotor's blade elements (retreating side, inboard) are stalled or in reverse flow, a regime without validated section data, so ≈ 10 W (≈ 12 %) of the saving is section-model uncertainty. Prop-matching check (same aircraft, only the pitch of its thrust props changed; table below): from 12 to 18 in pitch the airplane-mode power falls from 292 to 211 W while the cheapest trimmed configuration stays at 202–209 W — the conversion saving recovers the loss of a prop pitched for hover, which is what a cruise-biased fixed pitch or a variable-pitch prop would also recover; the price of more pitch is hover power (1373 → 1671 W) and static thrust (T/W 1.88 → 1.44, below 1.8 from 14 in). What the physics does not contain: the tilted-nacelle drag (corrected column above: the saving shrinks to 23.6 %), the 1P blade and hub loads of a rigid fixed-pitch rotor at μ ≈ 0.24 and 58° incidence (|M_hub| above; fatigue, vibration and noise — not power), rotor–wing interference on the rotor inflow, and a controller that flies it.

Mission-energy order of the designs without a hard failure — baseline: tilt-2p2 < quadplane < tailsitter-quad; variant: osprey < tilt-2p2 < quadplane < tailsitter-quad < tiltwing-tandem; nacelle-corrected variant: tilt-2p2 < quadplane < tailsitter-quad < osprey < tiltwing-tandem; variant with the flown saving: osprey < tilt-2p2 < quadplane < tailsitter-quad < tiltwing-tandem. Unscored: the scores use airplane-mode cruise, which is what the presets fly.

### Prop-pitch matching (unscored)

Each design rebuilt with only the pitch of its airplane-mode thrust props × factor (diameter, motor, mass unchanged; tradestudy.propMatchingCheck) and re-trimmed. Cells: ≈ mission Wh (cruise segment scaled by the airplane-mode power ratio, the other segments by the hover power ratio) / airplane-mode cruise W / T/W; ✗ = T/W < 1.8 (SKY3-009). The presets' pitches are hand-picked, so this shows how much of each design's mission energy is prop selection rather than configuration; the scores use the presets as they are.

| Design | thrust props (P/D) | pitch ×1.00 | pitch ×1.17 | pitch ×1.33 | pitch ×1.50 | lowest ≈ mission Wh with T/W ≥ 1.8 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 16×10 carbon folding (cruise-biased tilt) (0.63) | 184 / 218 / 1.89 | 176 / 207 / 1.87 | 173 / 200 / 1.83 | 171 / 196 / 1.76 ✗ | 173 at ×1.33 (−11 Wh) |
| osprey | 26×12 carbon folding (wingtip tilt) (0.46) | 244 / 292 / 1.88 | 216 / 253 / 1.72 ✗ | 200 / 228 / 1.57 ✗ | 190 / 211 / 1.44 ✗ | 244 at ×1.00 (+0 Wh) |
| quadplane | 14×8.5 APC E (pusher) (0.61) | 188 / 224 / 1.81 | 184 / 219 / 1.81 | 183 / 218 / 1.81 | 183 / 218 / 1.81 | 183 at ×1.33 (−5 Wh) |
| tilt-tri | 20×10 carbon folding (cruise-biased) (0.50) | 217 / 260 / 1.72 ✗ | 199 / 236 / 1.71 ✗ | 189 / 220 / 1.60 ✗ | 182 / 209 / 1.50 ✗ | none |
| tailsitter-quad | 18×11 carbon folding (cruise-biased) (0.61) | 192 / 233 / 1.84 | 182 / 219 / 1.81 | 177 / 209 / 1.74 ✗ | 174 / 204 / 1.64 ✗ | 182 at ×1.17 (−10 Wh) |
| tiltwing-tandem | 20×10 carbon folding (cruise-biased) (0.50) | 248 / 299 / 1.85 | 229 / 274 / 1.85 | 219 / 258 / 1.79 ✗ | 212 / 248 / 1.69 ✗ | 229 at ×1.17 (−18 Wh) |
| tilt-quad | 18×11 carbon folding (cruise-biased) (0.61) | 207 / 243 / 1.65 ✗ | 197 / 229 / 1.63 ✗ | 192 / 220 / 1.58 ✗ | 190 / 213 / 1.51 ✗ | none |

Reference-mission energy by segment (Wh; source per segment in results.json):

| Design | takeoff | holdTakeoff | front | cruise | back | holdLanding | land | total |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 5.83 | 1.22 | 2.13 | 163 | 0.66 | 1.24 | 9.26 | 184 |
| osprey | 7.21 | 1.53 | 2.89 | 219 | 0.84 | 1.55 | 11.44 | 244 |
| quadplane | 5.62 | 1.16 | 2.19 | 168 | 0.59 | 1.19 | 8.74 | 188 |
| tilt-tri | 6.22 | 1.30 | 2.42 | 195 | 0.73 | 1.32 | 9.88 | 217 |
| tailsitter-quad | 4.76 | 1.07 | 1.68 | 175 | 0.67 | 1.09 | 8.12 | 192 |
| tiltwing-tandem | 5.71 | 1.26 | 2.74 | 224 | 2.40 | 1.32 | 9.68 | 248 |
| tilt-quad | 6.62 | 1.40 | 2.90 | 182 | 1.13 | 1.53 | 10.74 | 207 |

## Endurance, authority and gust metrics

| Design | Endur. 15 °C min | self-heat min | −10 °C soaked | pre-warmed | isothermal | 40 °C | pack max °C (40 °C) | T/W | T/W worst | bal. T/W worst | wind margin worst | head face | gust ctrl side m | gust ctrl head m | gust true side m | gust true head m | gust true worst run m | complexity | transport |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 67.2 | 68.7 | 58.4 | 60.7 | 46.0 | 74.8 | 43 | 1.89 | 1.52 | 1.40 | 0.14 | nose | 0.45 | 0.32 | 0.76 | 0.72 | 0.93 | 8.00 | yes |
| osprey | 46.8 | 48.7 | 40.1 | 42.9 | 19.6 | 53.7 | 44 | 1.88 | 1.54 | 1.54 | 0.31 | nose | 1.34 | 0.47 | 1.47 | 0.76 | 3.02 | 6.50 | yes |
| quadplane | 66.1 | 67.6 | 57.7 | 59.9 | 47.8 | 73.4 | 43 | 1.81 | 1.50 | 1.48 | 0.10 | nose | 0.42 | 0.32 | 0.72 | 0.72 | 0.87 | 6.00 | yes |
| tilt-tri | 55.0 | 56.7 | 48.0 | 50.2 | 32.5 | 62.1 | 44 | 1.72 | 1.41 | 1.19 | 0.40 | nose | 0.37 | 0.34 | 0.72 | 0.71 | 0.91 | 8.50 | yes |
| tailsitter-quad | 64.8 | 66.2 | 56.5 | 58.7 | 50.0 | 72.0 | 43 | 1.84 | 1.54 | 1.47 | 0.00 | belly | 0.50 | 1.45 | 0.83 | 1.50 | 2.25 | 4.50 | yes |
| tiltwing-tandem | 47.8 | 49.4 | 42.9 | 44.98 | 31.0 | 52.9 | 44 | 1.85 | 1.48 | 1.47 | 0.23 | nose | 0.37 | 0.60 | 0.78 | 0.78 | 0.91 | 9.00 | yes |
| tilt-quad | 57.4 | 59.2 | 49.4 | 52.6 | 28.7 | 64.3 | 44 | 1.65 | 1.34 | 1.32 | 0.03 | nose | 0.37 | 0.30 | 0.73 | 0.71 | 0.90 | 11.00 | yes |

Gust side / head: hover-gust max horizontal hold error (40 s in 6.5 m/s mean wind + Dryden + 3.5 m/s gust from 90° / 0°), MEAN over 4 turbulence seed offsets (0, 5, 9, 13; = validate.js --seeds). "ctrl" = the controller's hold error on its own navigation estimate (design-dependent part; SCORED). "true" = real position error, which adds the GNSS/EKF position drift of the realistic sensor profile (≈ 0.4–0.5 m, the same statistics for every design); "true worst run" = worst single run over both directions and seeds (GRADED by SKY3-009b, > 4 m = hard fail).

Endurance = minutes of cruise at the design speed after 90 s hover (stand-in for take-off, climb and landing) and both transitions, with the 20 % reserve (isothermal pack at the field temperature: the SKY3-001 figure). "self-heat": the same with the lumped pack thermal model. −10 °C: cold-soaked pack (starts at −10 °C) and pre-warmed pack (+20 °C at take-off) with self-heating; "isothermal" = pack held at −10 °C (lower bound). Thermal model: physics/battery.js packThermal/packTempRate.

Cold corner (−10 °C) vs pack cooling — cruise minutes cold-soaked / pre-warmed for the pack's convective conductance hA × factor (×1 = model default, 0.93 W/K for tilt-2p2; ×0.5 ≈ pack enclosed in the fuselage; ×0.25 ≈ insulated):

| Design | hA ×1 | hA ×0.5 | hA ×0.25 |
| :--- | ---: | ---: | ---: |
| tilt-2p2 | 58.4 / 60.7 | 59.8 / 63.8 | 60.7 / 66.3 |
| osprey | 40.1 / 42.9 | 41.8 / 45.2 | 42.6 / 46.9 |
| quadplane | 57.7 / 59.9 | 59.0 / 62.8 | 59.8 / 65.2 |
| tilt-tri | 48.0 / 50.2 | 49.1 / 52.8 | 49.9 / 54.7 |
| tailsitter-quad | 56.5 / 58.7 | 57.8 / 61.5 | 58.6 / 63.7 |
| tiltwing-tandem | 42.9 / 44.98 | 43.9 / 47.1 | 44.5 / 48.7 |
| tilt-quad | 49.4 / 52.6 | 51.4 / 55.5 | 52.4 / 57.7 |

**Pack cooling assumption.** The lumped pack model (physics/battery.js packThermal/packTempRate) uses h ≈ 15 W/(m²·K) on the bare outer surface of the cell block (tilt-2p2: A ≈ 0.062 m², hA ≈ 0.93 W/K, heat capacity ≈ 1.78 kJ/K, time constant C/hA ≈ 32 min — the same order as the mission, so the assumption matters). Plausible range for a pack inside a fuselage bay: natural convection in still bay air h ≈ 3–10 W/(m²·K) (pack 10–30 K above the bay air; a wrap, foam or a closed bay lowers it), light ram-air flow through the bay (≈ 1–5 m/s over the pack) h ≈ 10–30 W/(m²·K). The default sits in the ventilated range, i.e. on the cold (pessimistic) side for the −10 °C verdict: more cooling keeps the pack colder, its resistance higher and the cutoff earlier. hA ×0.5 (h ≈ 7.5) ≈ an enclosed, unventilated bay; ×0.25 (h ≈ 3.8) ≈ an insulated pack. For the 40 °C peak pack temperature the direction reverses (less cooling → hotter pack). The default is not changed to move any verdict: the SKY3-008 grades and hard fails use hA ×1, and the summary names every design whose pre-warmed verdict changes within ×1 … ×0.25. A bay that is sealed for the cold season (or an insulating pack sleeve) is the operational lever; a measured cool-down curve of the real pack in its bay would replace this assumption.

| Design | mission ok | front s | front alt loss m | back s | touchdown m/s | max n_z air | peak W |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | yes | 7.7 | 0.13 | 7.4 | 0.56 | 1.38 | 2649 |
| osprey | yes | 10.4 | 0.12 | 8.7 | 0.56 | 1.33 | 2479 |
| quadplane | yes | 6.0 | 0.09 | 7.5 | 0.51 | 1.39 | 2861 |
| tilt-tri | yes | 7.8 | 0.10 | 7.2 | 0.56 | 1.40 | 2732 |
| tailsitter-quad | yes | 5.7 | 0.08 | 7.6 | 0.52 | 1.63 | 2245 |
| tiltwing-tandem | yes | 9.0 | 0.39 | 13.8 | 0.56 | 1.40 | 2465 |
| tilt-quad | yes | 8.0 | 0.13 | 6.5 | 0.55 | 1.39 | 3592 |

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
| SKY3-008 | Operation −10 … +40 °C, gusts to 10 m/s | WARN | FAIL | WARN | FAIL | WARN | FAIL | WARN |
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
- **osprey**: SKY3-001 WARN — 46.8 min (−10 °C 40.1, 40 °C 53.7) (target ≥ 45 min); SKY3-008 FAIL — T/W −10 °C 1.54 / 40 °C 1.88; endurance −10 °C 40.1 min cold-soaked / 42.9 min pre-warmed; peak pack temperature at 40 °C 44.5 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009b WARN — 3.02 m max drift (worst of 4 seeds × 2 directions; seed mean side 1.47 m / head-on 0.76 m, worst side 3.02 m / head-on 0.81 m); controller hold error on its nav estimate 1.34 m (seed mean, worse direction; scored); steady 10 m/s trim in all orientations (target < 2 m (fail > 4 m))
- **quadplane**: SKY3-008 WARN — T/W −10 °C 1.50 / 40 °C 1.95; endurance −10 °C 57.7 min cold-soaked / 59.9 min pre-warmed; peak pack temperature at 40 °C 42.8 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope)
- **tilt-tri**: SKY3-008 FAIL — T/W −10 °C 1.41 / 40 °C 1.87; endurance −10 °C 48.0 min cold-soaked / 50.2 min pre-warmed; peak pack temperature at 40 °C 43.6 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — 1.72 (moment-balanced 1.45, full-throttle cell current 35.9 A of 45 A) (target ≥ 1.8)
- **tailsitter-quad**: SKY3-008 WARN — T/W −10 °C 1.54 / 40 °C 1.96; endurance −10 °C 56.5 min cold-soaked / 58.7 min pre-warmed; peak pack temperature at 40 °C 42.7 °C; 10 m/s wind hover weathervaned only (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009b WARN — 2.25 m max drift (worst of 4 seeds × 2 directions; seed mean side 0.83 m / head-on 1.50 m, worst side 1.05 m / head-on 2.25 m); controller hold error on its nav estimate 1.45 m (seed mean, worse direction; scored); steady 10 m/s trim only when weathervaned (target < 2 m (fail > 4 m))
- **tiltwing-tandem**: SKY3-001 WARN — 47.8 min (−10 °C 42.9, 40 °C 52.9) (target ≥ 45 min); SKY3-008 FAIL — T/W −10 °C 1.48 / 40 °C 2.05; endurance −10 °C 42.9 min cold-soaked / 44.98 min pre-warmed; peak pack temperature at 40 °C 44.1 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope)
- **tilt-quad**: SKY3-008 WARN — T/W −10 °C 1.34 / 40 °C 1.80; endurance −10 °C 49.4 min cold-soaked / 52.6 min pre-warmed; peak pack temperature at 40 °C 43.7 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — 1.65 (moment-balanced 1.62, full-throttle cell current 37.1 A of 45 A) (target ≥ 1.8)

Hard failures used for ranking (tradestudy.js hardFailures; designs with any rank behind all feasible ones):

- **tilt-2p2**: none
- **osprey**: SKY3-008 endurance at −10 °C 42.9 min < 45 min even with a pre-warmed (+20 °C) pack
- **quadplane**: none
- **tilt-tri**: SKY3-008 moment-balanced T/W at the worst temperature corner 1.19 < 1.3 (< 30 % control headroom in hover); SKY3-009 T/W 1.72 < 1.8
- **tailsitter-quad**: none
- **tiltwing-tandem**: SKY3-008 endurance at −10 °C 44.98 min < 45 min even with a pre-warmed (+20 °C) pack
- **tilt-quad**: SKY3-009 T/W 1.65 < 1.8

## Scores and ranks per weight profile

| Design | balanced score (rank) | efficiency score (rank) | robustness score (rank) | simplicity score (rank) | balanced rank, score only | efficiency rank, score only | robustness rank, score only | simplicity rank, score only |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 71.4 (3) | 82.4 (1) | 58.4 (2) | 75.6 (3) | 3 | 1 | 3 | 4 |
| osprey | 50.0 (7, HF) | 56.4 (6, HF) | 49.8 (6, HF) | 82.3 (4, HF) | 7 | 6 | 5 | 3 |
| quadplane | 74.1 (1) | 80.5 (2) | 60.7 (1) | 84.9 (2) | 1 | 2 | 2 | 2 |
| tilt-tri | 62.4 (4, HF) | 65.1 (5, HF) | 62.3 (4, HF) | 74.1 (5, HF) | 4 | 5 | 1 | 5 |
| tailsitter-quad | 73.7 (2) | 78.0 (3) | 25.8 (3) | 100.0 (1) | 2 | 3 | 7 | 1 |
| tiltwing-tandem | 51.5 (6, HF) | 55.6 (7, HF) | 45.0 (7, HF) | 71.6 (6, HF) | 6 | 7 | 6 | 6 |
| tilt-quad | 59.3 (5, HF) | 69.1 (4, HF) | 49.9 (5, HF) | 66.7 (7, HF) | 5 | 4 | 4 | 7 |

HF = hard requirement failure (ranked last in the first set of columns). Profiles: **balanced** endurance 0.3, hoverPower 0.1, transitionEnergy 0.1, gustHold 0.15, complexity 0.15, mass 0.1, transport 0.1; **efficiency** missionEnergy 0.75, enduranceCold 0.25; **robustness** gustHold 0.25, transitionRobustness 0.25, twMargin 0.2, windMargin 0.15, enduranceCold 0.15; **simplicity** complexity 0.5, mass 0.25, transport 0.25.

Per-criterion normalised scores (0…1) used by the profiles:

| Design | endurance | hoverPower | transitionEnergy | gustHold | complexity | mass | transport | missionEnergy | enduranceCold | transitionRobustness | twMargin | windMargin |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.49 | 0.88 | 0.86 | 0.79 | 0.56 | 0.90 | 1.00 | 1.00 | 0.30 | 1.00 | 0.20 | 0.35 |
| osprey | 0.04 | 0.70 | 0.65 | 0.40 | 0.69 | 0.91 | 1.00 | 0.75 | 0.00 | 0.75 | 0.48 | 0.78 |
| quadplane | 0.47 | 0.92 | 0.84 | 0.82 | 0.75 | 0.90 | 1.00 | 0.98 | 0.28 | 1.00 | 0.36 | 0.26 |
| tilt-tri | 0.22 | 0.82 | 0.76 | 0.86 | 0.53 | 0.91 | 1.00 | 0.85 | 0.07 | 1.00 | 0.00 | 0.99 |
| tailsitter-quad | 0.44 | 1.00 | 1.00 | 0.36 | 1.00 | 1.00 | 1.00 | 0.96 | 0.26 | 0.25 | 0.33 | 0.00 |
| tiltwing-tandem | 0.06 | 0.85 | 0.47 | 0.68 | 0.50 | 0.86 | 1.00 | 0.74 | 0.00 | 0.50 | 0.35 | 0.57 |
| tilt-quad | 0.28 | 0.76 | 0.59 | 0.86 | 0.41 | 0.85 | 1.00 | 0.89 | 0.10 | 1.00 | 0.04 | 0.08 |

Criteria: endurance = Cruise endurance (enduranceMin, threshold 45 → 90); hoverPower = Hover power (hoverPowerW, relative); transitionEnergy = Transition energy (both ways) (transitionEnergyWh, relative); gustHold = Hover gust hold, controller error (worst of side / head-on) (gustHoldErrM, logTolerance 4 → 0.25 m); complexity = Mechanical complexity (complexityIndex, relative); mass = Takeoff mass (mtow, relative); transport = Sedan-trunk transport (transportScore, passfail); missionEnergy = Reference-mission energy (missionEnergyWh, relative); enduranceCold = Endurance at −10 °C (cold-soaked pack) (enduranceColdMin, threshold 45 → 90); transitionRobustness = Wind-transition pass fraction (closed-loop validation sweep) (transitionRobustness, threshold 0 → 1; from the closed-loop validation sweep, docs/validation/robustness-seeds.json generated 2026-12-22T05:46:46.136Z); twMargin = Moment-balanced T/W, worst temperature corner (twBalancedWorst, threshold 1.3 → 1.8); windMargin = 10 m/s wind hover thrust margin (worst orientation) (windMarginWorst, threshold 0 → 0.4).

## Rank robustness (Monte-Carlo over weights)

4000 weight vectors per scheme (seed 12345): uniform on the simplex of 12 criteria (endurance, hoverPower, transitionEnergy, gustHold, complexity, mass, transport, missionEnergy, enduranceCold, transitionRobustness, twMargin, windMargin), and Dirichlet around each profile (κ = 40). P1 = probability of rank 1, P3 = of a top-3 rank, R̄ = mean rank.

Hard fails ranked last:

| Design | uniform P1 / P3 / R̄ | balanced P1 / P3 / R̄ | efficiency P1 / P3 / R̄ | robustness P1 / P3 / R̄ | simplicity P1 / P3 / R̄ |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.16 / 1.00 / 2.1 | 0.00 / 1.00 / 2.7 | 1.00 / 1.00 / 1.0 | 0.03 / 1.00 / 2.0 | 0.00 / 1.00 / 3.0 |
| osprey (HF) | 0.00 / 0.00 / 5.4 | 0.00 / 0.00 / 6.7 | 0.00 / 0.00 / 6.0 | 0.00 / 0.00 / 5.6 | 0.00 / 0.00 / 4.0 |
| quadplane | 0.72 / 1.00 / 1.3 | 0.54 / 1.00 / 1.5 | 0.00 / 1.00 / 2.0 | 0.97 / 1.00 / 1.0 | 0.00 / 1.00 / 2.0 |
| tilt-tri (HF) | 0.00 / 0.00 / 4.2 | 0.00 / 0.00 / 4.0 | 0.00 / 0.00 / 5.0 | 0.00 / 0.00 / 4.0 | 0.00 / 0.00 / 5.0 |
| tailsitter-quad | 0.12 / 1.00 / 2.6 | 0.46 / 1.00 / 1.8 | 0.00 / 1.00 / 3.0 | 0.00 / 1.00 / 3.0 | 1.00 / 1.00 / 1.0 |
| tiltwing-tandem (HF) | 0.00 / 0.00 / 6.5 | 0.00 / 0.00 / 6.3 | 0.00 / 0.00 / 7.0 | 0.00 / 0.00 / 6.7 | 0.00 / 0.00 / 6.0 |
| tilt-quad (HF) | 0.00 / 0.00 / 5.9 | 0.00 / 0.00 / 5.0 | 0.00 / 0.00 / 4.0 | 0.00 / 0.00 / 5.7 | 0.00 / 0.00 / 7.0 |

Score only (hard fails ignored):

| Design | uniform P1 / P3 / R̄ | balanced P1 / P3 / R̄ | efficiency P1 / P3 / R̄ | robustness P1 / P3 / R̄ | simplicity P1 / P3 / R̄ |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.07 / 0.93 / 2.4 | 0.00 / 1.00 / 2.7 | 1.00 / 1.00 / 1.0 | 0.00 / 0.96 / 2.8 | 0.00 / 0.00 / 4.0 |
| osprey (HF) | 0.01 / 0.10 / 5.0 | 0.00 / 0.00 / 6.7 | 0.00 / 0.00 / 6.0 | 0.00 / 0.05 / 4.5 | 0.00 / 1.00 / 3.0 |
| quadplane | 0.60 / 0.97 / 1.6 | 0.54 / 1.00 / 1.5 | 0.00 / 1.00 / 2.0 | 0.40 / 1.00 / 1.6 | 0.00 / 1.00 / 2.0 |
| tilt-tri (HF) | 0.20 / 0.55 / 3.1 | 0.00 / 0.01 / 4.0 | 0.00 / 0.00 / 5.0 | 0.60 / 0.99 / 1.6 | 0.00 / 0.00 / 5.0 |
| tailsitter-quad | 0.12 / 0.44 / 3.9 | 0.46 / 0.99 / 1.8 | 0.00 / 1.00 / 3.0 | 0.00 / 0.00 / 7.0 | 1.00 / 1.00 / 1.0 |
| tiltwing-tandem (HF) | 0.00 / 0.00 / 6.3 | 0.00 / 0.00 / 6.3 | 0.00 / 0.00 / 7.0 | 0.00 / 0.00 / 5.7 | 0.00 / 0.00 / 6.0 |
| tilt-quad (HF) | 0.00 / 0.00 / 5.7 | 0.00 / 0.00 / 5.0 | 0.00 / 0.00 / 4.0 | 0.00 / 0.00 / 4.7 | 0.00 / 0.00 / 7.0 |

## Sensitivity of the efficiency ranking to physical assumptions

One-at-a-time perturbations applied to every design (first-order recomputation from each design's trimmed operating points; method: perturbMetrics in tradestudy.js). Ranked by the efficiency-profile score alone (hard fails ignored, so the effect on the efficiency ORDER is isolated); "best feasible" = highest-scoring design without a hard failure.

| Case | type | order | best feasible | τ | changed | lowest mission energy |
| :--- | :--- | :--- | :--- | ---: | :--- | :--- |
| baseline |  | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.1 %) |
| C_D0 +15 % (all designs) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.3 %) |
| C_D0 −15 % (all designs) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.9 %) |
| Battery specific energy +10 % (same mass) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > tiltwing-tandem > osprey | tilt-2p2 | 0.90 | yes | tilt-2p2 (next quadplane +2.1 %) |
| Battery specific energy −10 % (same mass) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.1 %) |
| Cruise propulsive efficiency +0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.0 %) |
| Cruise propulsive efficiency −0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > tiltwing-tandem > osprey | tilt-2p2 | 0.90 | yes | tilt-2p2 (next quadplane +2.3 %) |
| Hover figure of merit +0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.2 %) |
| Hover figure of merit −0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.0 %) |
| Hotel power +15 W (e.g. Jetson "Super" mode) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.0 %) |
| Cruise at V_be,c (≥ 1.25 V_s) instead of the design speed | operating | tilt-2p2 > quadplane > tailsitter-quad > tilt-tri > tilt-quad > osprey > tiltwing-tandem | tilt-2p2 | 0.90 | yes | tilt-2p2 (next quadplane +5.0 %) |
| Cruise in the cheapest trimmed configuration (Osprey: partial conversion; opt-in control.cruiseTiltDeg, off in the presets) | operating | tilt-2p2 > quadplane > osprey > tailsitter-quad > tilt-quad > tilt-tri > tiltwing-tandem | tilt-2p2 | 0.71 | yes | osprey (next tilt-2p2 +0.8 %) |

Reference-mission energy (Wh) / battery margin (%) per case:

| Case | tilt-2p2 | osprey | quadplane | tilt-tri | tailsitter-quad | tiltwing-tandem | tilt-quad |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| baseline | 184 / +49 | 244 / +9 | 188 / +47 | 217 / +25 | 192 / +45 | 248 / +10 | 207 / +30 |
| cd0+15 | 197 / +39 | 261 / +2 | 202 / +36 | 234 / +16 | 206 / +35 | 262 / +4 | 222 / +21 |
| cd0-15 | 170 / +61 | 227 / +17 | 173 / +59 | 201 / +35 | 179 / +56 | 233 / +17 | 192 / +40 |
| batt+10 | 184 / +64 | 244 / +20 | 188 / +62 | 217 / +37 | 192 / +59 | 248 / +21 | 207 / +43 |
| batt-10 | 184 / +34 | 244 / −2 | 188 / +32 | 217 / +12 | 192 / +30 | 248 / −1 | 207 / +17 |
| etaCr+05 | 172 / +59 | 221 / +20 | 176 / +57 | 199 / +36 | 180 / +55 | 229 / +19 | 193 / +39 |
| etaCr-05 | 197 / +39 | 274 / −3 | 202 / +36 | 239 / +13 | 207 / +34 | 271 / +0 | 223 / +20 |
| fm+05 | 182 / +52 | 242 / +11 | 186 / +50 | 215 / +27 | 191 / +47 | 246 / +12 | 205 / +33 |
| fm-05 | 186 / +46 | 247 / +6 | 189 / +44 | 219 / +22 | 194 / +42 | 250 / +7 | 209 / +26 |
| hotel+15 | 195 / +40 | 256 / +4 | 199 / +38 | 229 / +18 | 204 / +36 | 259 / +5 | 218 / +23 |
| vbe | 156 / +77 | 178 / +50 | 163 / +69 | 180 / +51 | 171 / +63 | 207 / +32 | 179 / +50 |
| bestConfig | 184 / +49 | 182 / +47 | 188 / +47 | 217 / +25 | 192 / +45 | 248 / +10 | 207 / +30 |

## Closed-loop validation sweep (wind-transition pass fraction scored as transitionRobustness)

From `docs/validation/robustness-seeds.json` (generated 2026-12-22T05:46:46.136Z, seeds 0, 5, 9, 13; written by `node scripts/validate.js --seeds …`, NOT by this study): passed runs / runs. The study's own missions are calm transitions and hover gusts. The pass fraction of the transition missions in 6.5 m/s steady wind with turbulence (wind from 0° / 90° / 180°, all seeds) is the criterion transitionRobustness (robustness profile weight 0.25, no weight in balanced / efficiency / simplicity). It reflects the controller and simulator as of the sweep's generation date: re-run the sweep after controller changes before relying on it.

| Design | wind 0° | wind 90° | wind 180° | all wind | transitionRobustness | all cases |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 4/4 | 4/4 | 4/4 | 12/12 | 1.00 | 60/60 |
| osprey | 4/4 | 4/4 | 1/4 | 9/12 | 0.75 | 49/60 |
| quadplane | 4/4 | 4/4 | 4/4 | 12/12 | 1.00 | 60/60 |
| tilt-tri | 4/4 | 4/4 | 4/4 | 12/12 | 1.00 | 60/60 |
| tailsitter-quad | 1/4 | 0/4 | 2/4 | 3/12 | 0.25 | 49/60 |
| tiltwing-tandem | 1/4 | 3/4 | 2/4 | 6/12 | 0.50 | 53/60 |
| tilt-quad | 4/4 | 4/4 | 4/4 | 12/12 | 1.00 | 60/60 |

## Notes

- Cold-weather policy (tradestudy.js header): pre-warmed pack below 45 min at −10 °C → hard fail SKY3-008; cold-soaked only → warn (keep packs in an insulated, heated box until take-off).
- Gust criterion: worse of the side (90°) and head-on (0°) hover-gust CONTROLLER hold errors (on the navigation estimate, so the GNSS drift common to all designs does not mask the differences; SKY3-009b grades the true drift), each the mean over 4 turbulence seeds (SKY3-009b grades the worst run); log scale from 4 m (score 0) to 0.25 m (score 1).
- Sensitivity cases: cd0+15, cd0-15, batt+10, batt-10, etaCr+05, etaCr-05, fm+05, fm-05, hotel+15, vbe, bestConfig.
- Unscored sections (information for the decision, no weight in any profile): hover / transition exposure (already inside the mission energy — scoring it again would double-count it), the conversion-cruise variant (not flown by the presets: endurance, mission energy and scores use airplane-mode cruise; its flown check uses the opt-in control.cruiseTiltDeg) and the prop-pitch matching check (the presets' hand-picked props are what is scored).
- transitionRobustness comes from the closed-loop validation sweep file, not from this study's missions; it is scored (robustness profile only).

