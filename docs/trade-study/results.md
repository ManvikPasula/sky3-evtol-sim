# Configuration trade study — results

> **Generated file** (`node scripts/trade-study.js`; do not edit by hand). Status: current for the seven presets as of 2026-12-25 (code `4fc7756`): later code changes are switched off for the presets. Explanation, method and decision guide: [TRADE_STUDY.md](../TRADE_STUDY.md).

Provenance: git 19ed725a21bd + uncommitted changes in 16 of its files, code hash 5daf201306a6b202 (import closure of scripts/trade-study.js, 32 files), node v22.23.5, dt 0.002, ctrlHz 250, seeds 0,5,9,13; command `node scripts/trade-study.js --workers 2`.

Generated 2026-12-24T01:16:40.415Z by `node scripts/trade-study.js` (FULL: flown transition-test mission and hover-gust missions from 90° and 0°); field temperature 15 °C, 7 presets, 674 s wall time on 2 worker(s). Method: header of `src/analysis/tradestudy.js`; requirement grading: `src/analysis/requirements.js`. All numbers: `results.json`.

## Summary (factual)

- Reference-mission energy (45 min cruise at each design's cruise speed + VTOL segments): lowest tilt-2p2 188 Wh, highest tiltwing-tandem 252 Wh (+34 %). Order: tilt-2p2 188, quadplane 190, tailsitter-quad 196, tilt-quad 208, tilt-tri 225, osprey 248, tiltwing-tandem 252.
- Segment energies: flown (flown = transition-test mission segments with the cruise extended to 45 min at the trimmed cruise power; estimated = momentum theory and the power curve).
- Battery margin over the reference mission (energy above the 20 % reserve / mission energy − 1): tilt-2p2 +47 %, quadplane +46 %, tailsitter-quad +43 %, tilt-quad +30 %, tilt-tri +21 %, tiltwing-tandem +8 %, osprey +8 %; positive for all.
- Hard requirement failures: osprey (SKY3-008: endurance at −10 °C 42.8 min < 45 min even with a pre-warmed (+20 °C) pack); quadplane (SKY3-009: T/W 1.76 < 1.8); tilt-tri (SKY3-008: moment-balanced T/W at the worst temperature corner 1.21 < 1.3 (< 30 % control headroom in hover); SKY3-009: T/W 1.73 < 1.8); tailsitter-quad (SKY3-009: T/W 1.77 < 1.8; SKY3-009: gust hold 4.1 m > 4 m (worst of 4 turbulence seeds)); tiltwing-tandem (SKY3-008: endurance at −10 °C 44.6 min < 45 min even with a pre-warmed (+20 °C) pack); tilt-quad (SKY3-009: T/W 1.66 < 1.8).
- Rank 1 per weight profile (hard fails ranked last): balanced tilt-2p2 (69.7), efficiency tilt-2p2 (82.2), robustness tilt-2p2 (54.5), simplicity tilt-2p2 (75.6).
- Hover / transition exposure (unscored; both are already inside the mission energy): quadplane (+2.5 Wh) catches up with tilt-2p2 after 2.6 min of extra hover / never on extra transitions; tailsitter-quad (+7.9 Wh) catches up with tilt-2p2 after 3.5 min of extra hover / 22.8 extra transition pairs; tailsitter-quad (+5.4 Wh) catches up with quadplane after 4.1 min of extra hover / 14.4 extra transition pairs.
- Unscored conversion-cruise variant (cheapest trimmed configuration at the design speed instead of airplane mode; every preset cruises in airplane mode, the controller's partial-conversion cruise control.cruiseTiltDeg is opt-in): osprey −71.0 W (−24.0 %) by partial conversion (tilt servo 35°, 55° short of airplane mode; rotors carry 20 % of the weight) → mission energy 248 → 194 Wh; its hard failure SKY3-008 disappears (−10 °C pre-warmed endurance 42.8 → 55.1 min); tiltwing-tandem −5.1 W (−1.7 %) by re-trimming the airplane-mode configuration (pitch / flaps; no conversion) → mission energy 252 → 249 Wh; its hard failure SKY3-008 disappears (−10 °C pre-warmed endurance 44.6 → 45.3 min); no gain: tilt-2p2, tilt-tri, tilt-quad; not applicable: quadplane, tailsitter-quad. Flown check: osprey flown with control.cruiseTiltDeg 55° (tilt servo 35°): mean cruise power 296 → 226 W (trim 296 → 225 W), flown reference-mission energy 247.7 → 195.2 Wh (trim estimate 247.6 → 194.3 Wh). Mission-energy order of the designs without a hard failure: baseline tilt-2p2; variant tilt-2p2 < osprey < tiltwing-tandem.
- Prop-pitch matching (unscored; only the pitch of the airplane-mode thrust props changed, T/W ≥ 1.8 kept; first-order mission energy): tilt-2p2 188 → 180 Wh (pitch ×1.17), osprey 248 → 248 Wh (pitch ×1.00), quadplane 190 → — (no pitch with T/W ≥ 1.8), tilt-tri 225 → — (no pitch with T/W ≥ 1.8), tailsitter-quad 196 → — (no pitch with T/W ≥ 1.8), tiltwing-tandem 252 → 223 Wh (pitch ×1.33), tilt-quad 208 → — (no pitch with T/W ≥ 1.8).
- P(rank 1) with weights uniform on the simplex (4000 samples, hard fails last): tilt-2p2 1.00.
- P(rank 1) with weights sampled around the efficiency profile (4000 samples, hard fails last): tilt-2p2 1.00.
- Efficiency-profile score order (hard fails ignored): tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem. Rank 1 (tilt-2p2) unchanged in 11 of 11 one-at-a-time perturbations; min Kendall τ 0.81.
- Hover gust hold, controller error on its navigation estimate (scored), worse of side / head-on, mean over 4 turbulence seeds; true drift incl. GNSS/EKF position error (graded by SKY3-009b: target 2 m, fail 4 m), worst single run in brackets: tilt-tri 0.36 m (0.79), tilt-quad 0.36 m (0.80), quadplane 0.47 m (0.80), tilt-2p2 0.54 m (0.93), tiltwing-tandem 0.60 m (0.87), osprey 1.14 m (2.53), tailsitter-quad 2.11 m (4.08).
- Steady 10 m/s wind hover thrust margin, worst orientation: tilt-tri 0.40, osprey 0.31, tiltwing-tandem 0.18, tilt-2p2 0.11, quadplane 0.05, tilt-quad 0.03, tailsitter-quad 0.00.
- Wind-transition pass fraction (closed-loop validation sweep, 6.5 m/s + turbulence from 0° / 90° / 180°, all seeds; scored as transitionRobustness in the robustness profile only): tilt-2p2 1.00 (12/12), quadplane 1.00 (12/12), tilt-quad 1.00 (12/12), tilt-tri 0.83 (10/12), osprey 0.67 (8/12), tailsitter-quad 0.42 (5/12), tiltwing-tandem 0.08 (1/12).
- At −10 °C: below 45 min even with a pre-warmed pack: osprey 42.8 min, tiltwing-tandem 44.6 min; below 45 min only when cold-soaked: none.
- The −10 °C pre-warmed verdict (SKY3-008, 45 min) depends on the pack cooling assumption for osprey (hA ×1: 42.8 min, hA ×0.5: 44.8 min, hA ×0.25: 46.3 min); tiltwing-tandem (hA ×1: 44.6 min, hA ×0.5: 46.5 min, hA ×0.25: 47.9 min).

## Power efficiency

Reference mission (SKY3 reference mission): take-off and climb to 30 m, 4 s hold, front transition, 45 min cruise at the design cruise speed, back transition, 4 s hold, descent and landing. Battery margin = energy available above the 20 % reserve (to the cutoff at the landing-hover current) / mission energy − 1.

| Design | MTOW kg | Mission Wh | source | Margin % | VTOL Wh | Cruise Wh | V cr m/s | P cr W | Wh/km | Wh/km @V_br | P hover W | FM_el | DL N/m² | Transition Wh | Best-config cruise |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 8.14 | 188 | flown | +47 | 20.7 | 167 | 17.0 | 222 | 3.64 | 3.53 | 1117 | 0.52 | 120 | 2.91 (flown) | airplane mode |
| osprey | 8.08 | 248 | flown | +8 | 25.6 | 222 | 17.0 | 296 | 4.83 | 4.38 | 1370 | 0.54 | 116 | 4.01 (flown) | conversion 227 W (−69 W, not in the preset) |
| quadplane | 8.16 | 190 | flown | +46 | 19.8 | 170 | 17.0 | 227 | 3.71 | 3.60 | 1060 | 0.55 | 122 | 2.94 (flown) | airplane mode |
| tilt-tri | 8.07 | 225 | flown | +21 | 21.7 | 204 | 17.0 | 271 | 4.44 | 4.14 | 1165 | 0.53 | 130 | 3.13 (flown) | airplane mode |
| tailsitter-quad | 7.32 | 196 | flown | +43 | 17.9 | 178 | 18.0 | 237 | 3.65 | 3.52 | 980 | 0.51 | 109 | 2.56 (flown) | airplane mode |
| tiltwing-tandem | 8.47 | 252 | flown | +8 | 23.9 | 228 | 17.0 | 304 | 4.98 | 4.94 | 1121 | 0.52 | 113 | 6.21 (flown) | airplane mode |
| tilt-quad | 8.63 | 208 | flown | +30 | 23.7 | 185 | 17.0 | 246 | 4.02 | 3.92 | 1259 | 0.50 | 129 | 3.74 (flown) | airplane mode |

"Best-config cruise": cheapest trimmed configuration at the design speed. "conversion" = Osprey-style partial nacelle tilt on the wing-borne branch; the presets fly (and endurance / mission energy use) airplane mode (partial conversion: opt-in control.cruiseTiltDeg, flown check in the conversion-cruise section). Transition Wh = front + back transition, booked to steady cruise speed (the acceleration from the fixed-wing hand-over to the cruise speed included).

The efficiency profile's rank 1 (tilt-2p2) is also the lowest-energy feasible design.

### Hover / transition exposure (unscored sensitivity)

Hover power and transition energy are already inside the reference-mission energy (≈ 1 min of hover and one transition pair), so they are not scored again (the efficiency profile is missionEnergy 0.75, enduranceCold 0.25). The tables show how the mission energy grows if operations add hover time (wind holds, aborted landings; at the trimmed field hover power) or transition pairs (go-arounds; at the flown front + back transition energy). Designs ordered by reference-mission energy; HF = hard requirement failure.

| Design | P hover W | +0 min hover Wh | +1 min hover Wh | +2 min hover Wh | +4 min hover Wh | +6 min hover Wh |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 1117 | 187.6 | 206.3 | 224.9 | 262.1 | 299.4 |
| quadplane (HF) | 1060 | 190.2 | 207.8 | 225.5 | 260.8 | 296.1 |
| tailsitter-quad (HF) | 980 | 195.6 | 211.9 | 228.3 | 260.9 | 293.6 |
| tilt-quad (HF) | 1259 | 208.3 | 229.3 | 250.3 | 292.2 | 334.2 |
| tilt-tri (HF) | 1165 | 225.4 | 244.8 | 264.2 | 303.1 | 341.9 |
| osprey (HF) | 1370 | 247.6 | 270.4 | 293.3 | 338.9 | 384.6 |
| tiltwing-tandem (HF) | 1121 | 252.3 | 271.0 | 289.7 | 327.1 | 364.5 |

| Design | E transition pair Wh | +0 pairs Wh | +1 pairs Wh | +2 pairs Wh | +4 pairs Wh |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 2.91 | 187.6 | 190.6 | 193.5 | 199.3 |
| quadplane (HF) | 2.94 | 190.2 | 193.1 | 196.0 | 201.9 |
| tailsitter-quad (HF) | 2.56 | 195.6 | 198.2 | 200.7 | 205.8 |
| tilt-quad (HF) | 3.74 | 208.3 | 212.1 | 215.8 | 223.3 |
| tilt-tri (HF) | 3.13 | 225.4 | 228.5 | 231.7 | 237.9 |
| osprey (HF) | 4.01 | 247.6 | 251.6 | 255.6 | 263.7 |
| tiltwing-tandem (HF) | 6.21 | 252.3 | 258.6 | 264.8 | 277.2 |

Break-even between the 3 lowest-energy feasible designs (tilt-2p2, quadplane, tailsitter-quad): quadplane vs tilt-2p2 (+2.5 Wh): 2.6 min extra hover, never on transitions; tailsitter-quad vs tilt-2p2 (+7.9 Wh): 3.5 min extra hover, 22.8 extra transition pairs; tailsitter-quad vs quadplane (+5.4 Wh): 4.1 min extra hover, 14.4 extra transition pairs.

Flown 45-min spot check (re-flown by this run, `--spot-checks`; seed 0, the study's sensors, airplane mode): the transition-test mission with the full 45-min cruise gives tilt-2p2 187.9 Wh flown vs 187.6 Wh in this study (+0.11 %; flown steady cruise 222.5 W vs trim 222.5 W), quadplane 190.4 Wh flown vs 190.2 Wh in this study (+0.11 %; flown steady cruise 226.9 W vs trim 226.9 W), tailsitter-quad 195.8 Wh flown vs 195.6 Wh in this study (+0.09 %; flown steady cruise 236.7 W vs trim 236.7 W). The previous physics' dated record (FLOWN_SPOT_CHECKS, Dec 2026, commit f834703 era) is kept in scripts/trade-study.js for reference.

### Conversion-cruise variant (unscored)

For every tilting design `performance.conversionCruiseStudy` trims, at 14–22 m/s and the design speed, airplane mode against the cheapest hover/transition-configuration trim (all candidate tilt families, then a fixed-pitch scan of the winner; same full-model physics and feasibility rules). "conversion" = rotors tilted ≥ 5° away from airplane mode; "re-trim" = the cheapest trim is the airplane-mode configuration itself with other pitch / flap settings. Every preset cruises in airplane mode (the controller's partial-conversion cruise, control.cruiseTiltDeg, is opt-in), so this does NOT enter endurance, mission energy or any score: variant mission energy = reference-mission energy − ΔP × 45 min (trim estimate). "nacelle drag rotated" columns equal the plain ones: the plant moves and turns every tilting nacelle's drag body with its tilt assembly (audit F05), so the trims already carry the tilted-nacelle drag.

| Design | config at V_c | P airplane W | P cheapest W | saving | saving, nacelle drag rotated | Mission Wh | variant Wh | variant, nacelle-corr. Wh | −10 °C pre-warmed min: baseline / variant / nacelle-corr. |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | airplane mode | 222.5 | 222.5 | — | — | 188 | 188 | 188 | 59.9 / 59.9 / 59.9 |
| osprey | conversion, tilt servo 35° (55° short), rotor lift 20 % | 295.9 | 224.8 | −71.0 W (−24.0 %) | −71.0 W (−24.0 %) | 248 (HF SKY3-008) | 194 | 194 | 42.8 / 55.1 / 55.1 |
| quadplane | n/a (lift + cruise rotors: no tilting rotors) | — | — | — | — | 190 (HF SKY3-009) | 190 (HF SKY3-009) | 190 (HF SKY3-009) | 59.6 / 59.6 / 59.6 |
| tilt-tri | airplane mode | 271.4 | 271.4 | — | — | 225 (HF SKY3-008, SKY3-009) | 225 (HF SKY3-008, SKY3-009) | 225 (HF SKY3-008, SKY3-009) | 48.8 / 48.8 / 48.8 |
| tailsitter-quad | n/a (tailsitter: no tilting rotors (body pitch is the transition variable)) | — | — | — | — | 196 (HF SKY3-009, SKY3-009) | 196 (HF SKY3-009, SKY3-009) | 196 (HF SKY3-009, SKY3-009) | 58.1 / 58.1 / 58.1 |
| tiltwing-tandem | re-trim (airplane configuration) | 304.5 | 299.4 | −5.1 W (−1.7 %) | — | 252 (HF SKY3-008) | 249 | 249 | 44.6 / 45.3 / 45.3 |
| tilt-quad | airplane mode | 246.0 | 246.0 | — | — | 208 (HF SKY3-009) | 208 (HF SKY3-009) | 208 (HF SKY3-009) | 52.8 / 52.8 / 52.8 |

HF = hard requirement failure of that column's metrics. The variant re-evaluates the hard failures with the cheaper cruise power (perturbMetrics 'cruiseSaving': field endurance, battery margin and the −10 °C cold-soaked / pre-warmed endurance with the cold cruise shaft power scaled by the same ratio), because cruise power decides SKY3-001 and the SKY3-008 cold verdict.

**Flown check** (tradestudy.flyConversionCruise; designs whose design-speed optimum is a genuine partial conversion): the transition-test mission flown twice with the same seed and sensors (realistic, no pitot scale error) and the full 45 min cruise at the design speed — airplane mode (the preset) and the controller's opt-in partial-conversion cruise with control.cruiseTiltDeg = the trimmed optimum's tilt back from airplane mode. Flown W = mean power over all cruise phases (incl. the acceleration after the hand-over and the tilt slew). Flown mission Wh = flown take-off, holds, transitions, landing and cruise; compare it with "Mission Wh" (airplane mode) and "variant Wh" (trim estimate) above. "variant, flown saving" = the reference-mission energy with the flown instead of the trimmed cruise saving (hard fails re-evaluated).

| Design | cruiseTiltDeg | flown tilt servo ° | airplane W trim / flown | conversion W trim / flown | saving W trim / flown | flown mission Wh airplane / conversion | variant Wh trim / flown saving | clean flight |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| osprey | 55.3 | 34.7 | 295.9 / 295.9 | 224.8 / 226.0 | 71.0 / 69.9 | 247.7 / 195.2 | 194.3 / 195.2 | yes |

Saving of the cheapest trimmed configuration vs airplane mode by airspeed (% of the airplane-mode power; in brackets with the nacelle drag rotated; r = re-trim of the airplane configuration, — = airplane mode is cheapest):

| Design | 14 m/s | 16 m/s | 17 m/s | 18 m/s | 20 m/s | 22 m/s |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | — | — | — | — | 0.2 r | — |
| osprey | 18.4 (18.4) | 22.6 (22.6) | 24.0 (24.0) | 24.8 (24.8) | 26.5 (26.5) | 27.0 (27.0) |
| tilt-tri | — | — | — | — | 0.2 r | — |
| tiltwing-tandem | 3.0 r | — | 1.7 r | 2.0 r | 0.8 r | — |
| tilt-quad | — | — | — | — | — | — |

**osprey at 17 m/s — where the 71 W come from** (bus power = shaft power + motor/ESC losses + avionics; shaft power = airframe drag power + rotor losses; rotor loss = shaft power − rotor force · velocity = induced + profile incl. H-force work; induced = ideal uniform-inflow Glauert T·v_i):

| Term (W) | airplane mode | conversion | Δ |
| :--- | ---: | ---: | ---: |
| bus power | 295.9 | 224.8 | −71.0 |
| motor + ESC losses | 48.9 | 37.1 | −11.8 |
| wing induced drag power (strip model, local q) | 39.7 | 24.8 | −14.9 |
|   same, Trefftz-plane check L²/(q∞πb²e)·V | 40.0 | 24.4 | −15.6 |
| other airframe drag power (profile, tails, body) | 61.7 | 70.4 | +8.6 |
| rotor induced (ideal) | 1.2 | 9.2 | +7.9 |
| rotor profile + other losses | 114.3 | 53.5 | −60.9 |
| closure (trim residual × V) | 0.00 | 0.00 | −0.00 |

Rotor operating points (identical rotors merged) — airplane mode: T 3.0 N, 2697 rpm, disk incidence 2°, J 0.57, μ 0.01, CT/σ 0.012, F·v/P_shaft 0.47, |M_hub| 0.07 N·m; conversion: T 8.1 N, 1808 rpm, disk incidence 57°, J 0.46, μ 0.23, CT/σ 0.074, F·v/P_shaft 0.60, |M_hub| 1.30 N·m. Lift shares in conversion: wing 80 %, rotors 20 %.

**Physics audit verdict.** The saving is genuine within the model and has a physical cause — prop matching — not a numerical one. In airplane mode the osprey's fixed-pitch props need only 3.0 N each, so they turn close to their zero-thrust advance ratio (J = 0.57 vs J₀ ≈ 0.61, CT/σ = 0.012): propulsive efficiency 0.47, rotor profile loss 114 W of 217 W shaft power while the ideal momentum-theory loss is only 1.2 W. Partially converted, the disks meet the flow at 57° incidence (axial inflow 0.15 instead of 0.18 of the tip speed), carry 20 % of the weight plus the thrust at 1808 instead of 2697 rpm (CT/σ 0.074, μ 0.23): rotor profile loss −61 W (∝ Ω³), induced +8 W, wing induced drag −15 W (smaller wing C_L), motor/ESC −12 W. Checks: the energy balance closes (0.00 W); the strip model's wing induced drag matches the Trefftz-plane value of the same lift (24.8 vs 24.4 W in conversion: no slipstream credit); the H-force (1.91 N per rotor) and its work are included; both rotor operating points lie inside the fully used rotor-table grid (λc 0.18 / 0.15, μ 0.01 / 0.23; no edge blending); a textbook momentum + mean-profile-drag estimate computed from the blade section data without the rotor tables (κT·v_i + σc̄_d/8·ρA(ΩR)³·F(λ)·(1 + 3 … 4.65 μ²), performance.js closedFormRotorLoss) gives rotor losses of 124 W in airplane mode and 49–53 W in conversion vs the model's 116 and 63 W: a rotor-loss change of −76 … −71 W vs the model's −53 W — the rotor tables do not inflate the saving; a separate blade-element calculation written from scratch for this audit (Dec 2026; same blade geometry and section coefficients, own solver, uniform Glauert inflow, azimuth-averaged) agreed with the table shaft powers within ≈ 1 % in axial flow and ≈ 5–6 % in the oblique case, the tables being higher; a second blade-element/momentum code written independently in the final review (Dec 2026; annular Glauert momentum with Prandtl tip loss, and a uniform-disk variant; 60 radial × 48 azimuth stations; the rotors re-solved at the trimmed thrust, axial and in-plane inflow) reproduces the airplane-mode propulsive efficiency (0.46–0.47 vs 0.46) and, with the same section polar, the rotor-loss change of the conversion (−57.6 / −56.5 W vs the model's −56.4 W); with a cruder post-stall section model (lift capped, +0.3 drag) the change is −47 … −48 W: ≈ 20 % of the converted rotor's blade elements (retreating side, inboard) are stalled or in reverse flow, a regime without validated section data, so ≈ 10 W (≈ 12 %) of the saving is section-model uncertainty. Prop-matching check (same aircraft, only the pitch of its thrust props changed; table below): from 12 to 18 in pitch the airplane-mode power falls from 296 to 216 W while the cheapest trimmed configuration stays at 213–227 W — the conversion saving recovers the loss of a prop pitched for hover, which is what a cruise-biased fixed pitch or a variable-pitch prop would also recover; the price of more pitch is hover power (1370 → 1667 W) and static thrust (T/W 1.88 → 1.44, below 1.8 from 14 in). What the physics does not contain: the tilted-nacelle drag (corrected column above: the saving shrinks to 24.0 %), the 1P blade and hub loads of a rigid fixed-pitch rotor at μ ≈ 0.23 and 57° incidence (|M_hub| above; fatigue, vibration and noise — not power), rotor–wing interference on the rotor inflow, and a controller that flies it.

Mission-energy order of the designs without a hard failure — baseline: tilt-2p2; variant: tilt-2p2 < osprey < tiltwing-tandem; nacelle-corrected variant: tilt-2p2 < osprey < tiltwing-tandem; variant with the flown saving: tilt-2p2 < osprey < tiltwing-tandem. Unscored: the scores use airplane-mode cruise, which is what the presets fly.

### Prop-pitch matching (unscored)

Each design rebuilt with only the pitch of its airplane-mode thrust props × factor (diameter, motor, mass unchanged; tradestudy.propMatchingCheck) and re-trimmed. Cells: ≈ mission Wh (cruise segment scaled by the airplane-mode power ratio, the other segments by the hover power ratio) / airplane-mode cruise W / T/W; ✗ = T/W < 1.8 (SKY3-009). The presets' pitches are hand-picked, so this shows how much of each design's mission energy is prop selection rather than configuration; the scores use the presets as they are.

| Design | thrust props (P/D) | pitch ×1.00 | pitch ×1.17 | pitch ×1.33 | pitch ×1.50 | lowest ≈ mission Wh with T/W ≥ 1.8 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 16×10 carbon folding (cruise-biased tilt) (0.63) | 188 / 222 / 1.83 | 180 / 212 / 1.81 | 177 / 205 / 1.76 ✗ | 176 / 201 / 1.70 ✗ | 180 at ×1.17 (−7 Wh) |
| osprey | 26×12 carbon folding (wingtip tilt) (0.46) | 248 / 296 / 1.88 | 220 / 257 / 1.72 ✗ | 203 / 232 / 1.57 ✗ | 193 / 216 / 1.44 ✗ | 248 at ×1.00 (+0 Wh) |
| quadplane | 14×8.5 APC E (pusher) (0.61) | 190 / 227 / 1.76 ✗ | 187 / 222 / 1.76 ✗ | 185 / 221 / 1.76 ✗ | 186 / 221 / 1.76 ✗ | none |
| tilt-tri | 20×10 carbon folding (cruise-biased) (0.50) | 225 / 271 / 1.73 ✗ | 208 / 247 / 1.71 ✗ | 197 / 231 / 1.62 ✗ | 190 / 220 / 1.53 ✗ | none |
| tailsitter-quad | 18×11 carbon folding (cruise-biased) (0.61) | 196 / 237 / 1.77 ✗ | 185 / 222 / 1.75 ✗ | 180 / 213 / 1.70 ✗ | 178 / 208 / 1.61 ✗ | none |
| tiltwing-tandem | 20×10 carbon folding (cruise-biased) (0.50) | 252 / 304 / 1.86 | 234 / 279 / 1.86 | 223 / 263 / 1.80 | 217 / 253 / 1.72 ✗ | 223 at ×1.33 (−29 Wh) |
| tilt-quad | 18×11 carbon folding (cruise-biased) (0.61) | 208 / 246 / 1.66 ✗ | 198 / 231 / 1.63 ✗ | 193 / 222 / 1.58 ✗ | 191 / 216 / 1.52 ✗ | none |

Reference-mission energy by segment (Wh; source per segment in results.json):

| Design | takeoff | holdTakeoff | front | cruise | back | holdLanding | land | total |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 5.96 | 1.24 | 2.18 | 167 | 0.65 | 1.26 | 9.43 | 188 |
| osprey | 7.20 | 1.53 | 3.06 | 222 | 0.90 | 1.54 | 11.41 | 248 |
| quadplane | 5.73 | 1.18 | 2.20 | 170 | 0.56 | 1.21 | 8.93 | 190 |
| tilt-tri | 6.20 | 1.30 | 2.40 | 204 | 0.64 | 1.31 | 9.86 | 225 |
| tailsitter-quad | 4.89 | 1.10 | 1.72 | 178 | 0.72 | 1.14 | 8.37 | 196 |
| tiltwing-tandem | 5.64 | 1.25 | 2.83 | 228 | 3.25 | 1.25 | 9.65 | 252 |
| tilt-quad | 6.59 | 1.40 | 2.82 | 185 | 0.80 | 1.42 | 10.69 | 208 |

## Endurance, authority and gust metrics

| Design | Endur. 15 °C min | self-heat min | −10 °C soaked | pre-warmed | isothermal | 40 °C | pack max °C (40 °C) | T/W | T/W worst | bal. T/W worst | wind margin worst | head face | gust ctrl side m | gust ctrl head m | gust true side m | gust true head m | gust true worst run m | complexity | transport |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 65.9 | 67.2 | 58.0 | 59.9 | 48.5 | 72.7 | 43 | 1.83 | 1.48 | 1.38 | 0.11 | nose | 0.54 | 0.31 | 0.82 | 0.68 | 0.93 | 8.00 | yes |
| osprey | 46.4 | 48.2 | 40.8 | 42.8 | 22.4 | 52.8 | 44 | 1.88 | 1.56 | 1.56 | 0.31 | nose | 1.14 | 0.96 | 1.29 | 1.12 | 2.53 | 6.50 | yes |
| quadplane | 65.4 | 66.7 | 57.7 | 59.6 | 51.8 | 72.0 | 43 | 1.76 | 1.49 | 1.47 | 0.05 | nose | 0.47 | 0.31 | 0.73 | 0.70 | 0.80 | 6.00 | yes |
| tilt-tri | 53.1 | 54.6 | 47.0 | 48.8 | 35.6 | 59.4 | 44 | 1.73 | 1.44 | 1.21 | 0.40 | nose | 0.36 | 0.32 | 0.70 | 0.68 | 0.79 | 8.50 | yes |
| tailsitter-quad | 63.9 | 65.1 | 56.3 | 58.1 | 51.7 | 70.5 | 43 | 1.77 | 1.52 | 1.46 | 0.00 | belly | 0.50 | 2.11 | 0.85 | 2.10 | 4.08 | 4.50 | yes |
| tiltwing-tandem | 47.1 | 48.5 | 42.9 | 44.6 | 34.6 | 51.6 | 44 | 1.86 | 1.48 | 1.48 | 0.18 | nose | 0.40 | 0.60 | 0.75 | 0.74 | 0.87 | 9.00 | yes |
| tilt-quad | 57.3 | 58.9 | 50.8 | 52.8 | 32.9 | 63.6 | 44 | 1.66 | 1.37 | 1.35 | 0.03 | nose | 0.36 | 0.30 | 0.71 | 0.67 | 0.80 | 11.00 | yes |

Gust side / head: hover-gust max horizontal hold error (40 s in 6.5 m/s mean wind + Dryden + 3.5 m/s gust from 90° / 0°), MEAN over 4 turbulence seed offsets (0, 5, 9, 13; = validate.js --seeds). "ctrl" = the controller's hold error on its own navigation estimate (design-dependent part; SCORED). "true" = real position error, which adds the GNSS/EKF position drift of the realistic sensor profile (≈ 0.4–0.5 m, the same statistics for every design); "true worst run" = worst single run over both directions and seeds (GRADED by SKY3-009b, > 4 m = hard fail).

Endurance = minutes of cruise at the design speed after 90 s hover (stand-in for take-off, climb and landing) and both transitions, with the 20 % reserve (isothermal pack at the field temperature: the SKY3-001 figure). "self-heat": the same with the lumped pack thermal model. −10 °C: cold-soaked pack (starts at −10 °C) and pre-warmed pack (+20 °C at take-off) with self-heating; "isothermal" = pack held at −10 °C (lower bound). Thermal model: physics/battery.js packThermal/packTempRate.

Cold corner (−10 °C) vs pack cooling — cruise minutes cold-soaked / pre-warmed for the pack's convective conductance hA × factor (×1 = model default, 0.93 W/K for tilt-2p2; ×0.5 ≈ pack enclosed in the fuselage; ×0.25 ≈ insulated):

| Design | hA ×1 | hA ×0.5 | hA ×0.25 |
| :--- | ---: | ---: | ---: |
| tilt-2p2 | 58.0 / 59.9 | 59.1 / 62.6 | 59.9 / 64.8 |
| osprey | 40.8 / 42.8 | 41.9 / 44.8 | 42.6 / 46.3 |
| quadplane | 57.7 / 59.6 | 58.8 / 62.2 | 59.6 / 64.3 |
| tilt-tri | 47.0 / 48.8 | 47.9 / 51.0 | 48.5 / 52.5 |
| tailsitter-quad | 56.3 / 58.1 | 57.4 / 60.6 | 58.1 / 62.6 |
| tiltwing-tandem | 42.9 / 44.6 | 43.6 / 46.5 | 44.2 / 47.9 |
| tilt-quad | 50.8 / 52.8 | 51.9 / 55.3 | 52.7 / 57.2 |

**Pack cooling assumption.** The lumped pack model (physics/battery.js packThermal/packTempRate) uses h ≈ 15 W/(m²·K) on the bare outer surface of the cell block (tilt-2p2: A ≈ 0.062 m², hA ≈ 0.93 W/K, heat capacity ≈ 1.78 kJ/K, time constant C/hA ≈ 32 min — the same order as the mission, so the assumption matters). Plausible range for a pack inside a fuselage bay: natural convection in still bay air h ≈ 3–10 W/(m²·K) (pack 10–30 K above the bay air; a wrap, foam or a closed bay lowers it), light ram-air flow through the bay (≈ 1–5 m/s over the pack) h ≈ 10–30 W/(m²·K). The default sits in the ventilated range, i.e. on the cold (pessimistic) side for the −10 °C verdict: more cooling keeps the pack colder, its resistance higher and the cutoff earlier. hA ×0.5 (h ≈ 7.5) ≈ an enclosed, unventilated bay; ×0.25 (h ≈ 3.8) ≈ an insulated pack. For the 40 °C peak pack temperature the direction reverses (less cooling → hotter pack). The default is not changed to move any verdict: the SKY3-008 grades and hard fails use hA ×1, and the summary names every design whose pre-warmed verdict changes within ×1 … ×0.25. A bay that is sealed for the cold season (or an insulating pack sleeve) is the operational lever; a measured cool-down curve of the real pack in its bay would replace this assumption.

| Design | mission ok | front s | front alt loss m | back s | touchdown m/s | max n_z air | peak W |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | yes | 7.6 | 0.14 | 7.6 | 0.56 | 1.38 | 2759 |
| osprey | yes | 10.5 | 0.10 | 8.7 | 0.57 | 1.34 | 2489 |
| quadplane | yes | 6.0 | 0.08 | 7.6 | 0.54 | 1.38 | 2986 |
| tilt-tri | yes | 7.7 | 0.10 | 7.4 | 0.55 | 1.38 | 2698 |
| tailsitter-quad | yes | 5.7 | 0.13 | 8.6 | 0.54 | 1.70 | 2313 |
| tiltwing-tandem | yes | 9.1 | 0.34 | 17.9 | 0.54 | 1.70 | 2577 |
| tilt-quad | yes | 8.0 | 0.14 | 6.7 | 0.52 | 1.39 | 3348 |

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
| SKY3-009a | VTOL thrust-to-weight ≥ 1.8 | WARN | PASS | FAIL | FAIL | FAIL | WARN | FAIL |
| SKY3-009b | Hold hover in gusts (10 m/s) | PASS | WARN | PASS | PASS | FAIL | PASS | PASS |
| SKY3-010 | Battery management | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-011 | Arming / kill interlock | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-012 | Prop clearance to structure & ground (incl. tilt range) | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-013 | 7.5 min turnaround | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-014 | Fits sedan trunk (995×515 opening, 1065×945 floor) | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-015 | 7.5 min assembly | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-016 | Autonomous + manual control | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-017 | Payload up to 1.5 kg | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-018 | 5 min sensor swap | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| SKY3-019 | Payload footprint ≥ 300 × 200 mm | PASS | PASS | PASS | PASS | PASS | PASS | PASS |
| SKY3-020 | Touchdown ≤ 1.5 m/s | PASS | PASS | PASS | PASS | PASS | PASS | PASS |

Non-passing items (value / target):

- **tilt-2p2**: SKY3-008 WARN — T/W −10 °C 1.48 / 40 °C 1.97; endurance −10 °C 58.0 min cold-soaked / 59.9 min pre-warmed; peak pack temperature at 40 °C 43.0 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a WARN — take-off 1.83 (moment-balanced 1.71, full-throttle cell current 39.2 A of 45 A); landing state 1.75 (moment-balanced 1.63, worst temperature case 1.42, SoC 32 %) (target ≥ 1.8)
- **osprey**: SKY3-001 WARN — 46.4 min (−10 °C 40.8, 40 °C 52.8); reserve 2.5 hover-min (target ≥ 45 min); SKY3-008 FAIL — T/W −10 °C 1.56 / 40 °C 1.88; endurance −10 °C 40.8 min cold-soaked / 42.8 min pre-warmed; peak pack temperature at 40 °C 44.5 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009b WARN — 2.53 m max drift (worst of 4 seeds × 2 directions; seed mean side 1.29 m / head-on 1.12 m, worst side 2.53 m / head-on 2.01 m); controller hold error on its nav estimate 1.14 m (seed mean, worse direction; scored); steady 10 m/s trim in all orientations (target < 2 m (fail > 4 m))
- **quadplane**: SKY3-008 WARN — T/W −10 °C 1.49 / 40 °C 1.88; endurance −10 °C 57.7 min cold-soaked / 59.6 min pre-warmed; peak pack temperature at 40 °C 42.9 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — take-off 1.76 (moment-balanced 1.74, full-throttle cell current 33.3 A of 45 A); landing state 1.67 (moment-balanced 1.65, worst temperature case 1.43, SoC 32 %) (target ≥ 1.8)
- **tilt-tri**: SKY3-008 FAIL — T/W −10 °C 1.44 / 40 °C 1.87; endurance −10 °C 47.0 min cold-soaked / 48.8 min pre-warmed; peak pack temperature at 40 °C 43.7 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — take-off 1.73 (moment-balanced 1.46, full-throttle cell current 36.0 A of 45 A); landing state 1.65 (moment-balanced 1.39, worst temperature case 1.41, SoC 32 %) (target ≥ 1.8)
- **tailsitter-quad**: SKY3-008 WARN — T/W −10 °C 1.52 / 40 °C 1.88; endurance −10 °C 56.3 min cold-soaked / 58.1 min pre-warmed; peak pack temperature at 40 °C 42.8 °C; 10 m/s wind hover weathervaned only (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — take-off 1.77 (moment-balanced 1.70, full-throttle cell current 31.1 A of 45 A); landing state 1.68 (moment-balanced 1.61, worst temperature case 1.46, SoC 31 %) (target ≥ 1.8); SKY3-009b FAIL — 4.08 m max drift (worst of 4 seeds × 2 directions; seed mean side 0.85 m / head-on 2.10 m, worst side 0.96 m / head-on 4.08 m); controller hold error on its nav estimate 2.11 m (seed mean, worse direction; scored); steady 10 m/s trim only when weathervaned (target < 2 m (fail > 4 m))
- **tiltwing-tandem**: SKY3-001 WARN — 47.1 min (−10 °C 42.9, 40 °C 51.6); reserve 3.1 hover-min (target ≥ 45 min); SKY3-008 FAIL — T/W −10 °C 1.48 / 40 °C 2.05; endurance −10 °C 42.9 min cold-soaked / 44.6 min pre-warmed; peak pack temperature at 40 °C 44.2 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a WARN — take-off 1.86 (moment-balanced 1.85, full-throttle cell current 40.7 A of 45 A); landing state 1.78 (moment-balanced 1.77, worst temperature case 1.43, SoC 32 %) (target ≥ 1.8)
- **tilt-quad**: SKY3-008 WARN — T/W −10 °C 1.37 / 40 °C 1.80; endurance −10 °C 50.8 min cold-soaked / 52.8 min pre-warmed; peak pack temperature at 40 °C 43.7 °C; 10 m/s wind hover all orientations (target T/W ≥ 1.8 and hover authority across the envelope); SKY3-009a FAIL — take-off 1.66 (moment-balanced 1.63, full-throttle cell current 37.2 A of 45 A); landing state 1.58 (moment-balanced 1.56, worst temperature case 1.38, SoC 33 %) (target ≥ 1.8)

Hard failures used for ranking (tradestudy.js hardFailures; designs with any rank behind all feasible ones):

- **tilt-2p2**: none
- **osprey**: SKY3-008 endurance at −10 °C 42.8 min < 45 min even with a pre-warmed (+20 °C) pack
- **quadplane**: SKY3-009 T/W 1.76 < 1.8
- **tilt-tri**: SKY3-008 moment-balanced T/W at the worst temperature corner 1.21 < 1.3 (< 30 % control headroom in hover); SKY3-009 T/W 1.73 < 1.8
- **tailsitter-quad**: SKY3-009 T/W 1.77 < 1.8; SKY3-009 gust hold 4.1 m > 4 m (worst of 4 turbulence seeds)
- **tiltwing-tandem**: SKY3-008 endurance at −10 °C 44.6 min < 45 min even with a pre-warmed (+20 °C) pack
- **tilt-quad**: SKY3-009 T/W 1.66 < 1.8

## Scores and ranks per weight profile

| Design | balanced score (rank) | efficiency score (rank) | robustness score (rank) | simplicity score (rank) | balanced rank, score only | efficiency rank, score only | robustness rank, score only | simplicity rank, score only |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 69.7 (1) | 82.2 (1) | 54.5 (1) | 75.6 (1) | 3 | 1 | 3 | 4 |
| osprey | 50.7 (6, HF) | 56.8 (6, HF) | 49.9 (5, HF) | 82.3 (4, HF) | 6 | 6 | 5 | 3 |
| quadplane | 73.4 (2, HF) | 81.1 (2, HF) | 57.4 (3, HF) | 84.9 (3, HF) | 1 | 2 | 2 | 2 |
| tilt-tri | 62.1 (4, HF) | 63.5 (5, HF) | 58.3 (2, HF) | 74.1 (5, HF) | 4 | 5 | 1 | 5 |
| tailsitter-quad | 71.1 (3, HF) | 78.3 (3, HF) | 26.2 (7, HF) | 100.0 (2, HF) | 2 | 3 | 7 | 1 |
| tiltwing-tandem | 50.7 (7, HF) | 55.8 (7, HF) | 32.9 (6, HF) | 71.6 (6, HF) | 7 | 7 | 6 | 6 |
| tilt-quad | 60.4 (5, HF) | 70.8 (4, HF) | 51.5 (4, HF) | 66.7 (7, HF) | 5 | 4 | 4 | 7 |

HF = hard requirement failure (ranked last in the first set of columns). Profiles: **balanced** endurance 0.3, hoverPower 0.1, transitionEnergy 0.1, gustHold 0.15, complexity 0.15, mass 0.1, transport 0.1; **efficiency** missionEnergy 0.75, enduranceCold 0.25; **robustness** gustHold 0.25, transitionRobustness 0.25, twMargin 0.2, windMargin 0.15, enduranceCold 0.15; **simplicity** complexity 0.5, mass 0.25, transport 0.25.

Per-criterion normalised scores (0…1) used by the profiles:

| Design | endurance | hoverPower | transitionEnergy | gustHold | complexity | mass | transport | missionEnergy | enduranceCold | transitionRobustness | twMargin | windMargin |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.46 | 0.88 | 0.88 | 0.72 | 0.56 | 0.90 | 1.00 | 1.00 | 0.29 | 1.00 | 0.16 | 0.27 |
| osprey | 0.03 | 0.72 | 0.64 | 0.45 | 0.69 | 0.91 | 1.00 | 0.76 | 0.00 | 0.67 | 0.51 | 0.78 |
| quadplane | 0.45 | 0.92 | 0.87 | 0.77 | 0.75 | 0.90 | 1.00 | 0.99 | 0.28 | 1.00 | 0.34 | 0.13 |
| tilt-tri | 0.18 | 0.84 | 0.82 | 0.87 | 0.53 | 0.91 | 1.00 | 0.83 | 0.04 | 0.83 | 0.00 | 1.00 |
| tailsitter-quad | 0.42 | 1.00 | 1.00 | 0.23 | 1.00 | 1.00 | 1.00 | 0.96 | 0.25 | 0.42 | 0.31 | 0.00 |
| tiltwing-tandem | 0.05 | 0.87 | 0.41 | 0.69 | 0.50 | 0.86 | 1.00 | 0.74 | 0.00 | 0.08 | 0.35 | 0.44 |
| tilt-quad | 0.27 | 0.78 | 0.68 | 0.87 | 0.41 | 0.85 | 1.00 | 0.90 | 0.13 | 1.00 | 0.09 | 0.07 |

Criteria: endurance = Cruise endurance (enduranceMin, threshold 45 → 90); hoverPower = Hover power (hoverPowerW, relative); transitionEnergy = Transition energy (both ways) (transitionEnergyWh, relative); gustHold = Hover gust hold, controller error (worst of side / head-on) (gustHoldErrM, logTolerance 4 → 0.25 m); complexity = Mechanical complexity (complexityIndex, relative); mass = Takeoff mass (mtow, relative); transport = Sedan-trunk transport (transportScore, passfail); missionEnergy = Reference-mission energy (missionEnergyWh, relative); enduranceCold = Endurance at −10 °C (cold-soaked pack) (enduranceColdMin, threshold 45 → 90); transitionRobustness = Wind-transition pass fraction (closed-loop validation sweep) (transitionRobustness, threshold 0 → 1; from the closed-loop validation sweep, docs/validation/robustness-seeds.json generated 2026-12-24T01:05:09.958Z); twMargin = Moment-balanced T/W, worst temperature corner (twBalancedWorst, threshold 1.3 → 1.8); windMargin = 10 m/s wind hover thrust margin (worst orientation) (windMarginWorst, threshold 0 → 0.4).

## Rank robustness (Monte-Carlo over weights)

4000 weight vectors per scheme (seed 12345): uniform on the simplex of 12 criteria (endurance, hoverPower, transitionEnergy, gustHold, complexity, mass, transport, missionEnergy, enduranceCold, transitionRobustness, twMargin, windMargin), and Dirichlet around each profile (κ = 40). P1 = probability of rank 1, P3 = of a top-3 rank, R̄ = mean rank.

Hard fails ranked last:

| Design | uniform P1 / P3 / R̄ | balanced P1 / P3 / R̄ | efficiency P1 / P3 / R̄ | robustness P1 / P3 / R̄ | simplicity P1 / P3 / R̄ |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 1.00 / 1.00 / 1.0 | 1.00 / 1.00 / 1.0 | 1.00 / 1.00 / 1.0 | 1.00 / 1.00 / 1.0 | 1.00 / 1.00 / 1.0 |
| osprey (HF) | 0.00 / 0.12 / 5.0 | 0.00 / 0.00 / 6.5 | 0.00 / 0.00 / 6.0 | 0.00 / 0.14 / 4.5 | 0.00 / 0.00 / 4.0 |
| quadplane (HF) | 0.00 / 0.91 / 2.5 | 0.00 / 1.00 / 2.3 | 0.00 / 1.00 / 2.0 | 0.00 / 0.90 / 2.6 | 0.00 / 1.00 / 3.0 |
| tilt-tri (HF) | 0.00 / 0.46 / 3.6 | 0.00 / 0.05 / 4.1 | 0.00 / 0.00 / 5.0 | 0.00 / 0.86 / 2.6 | 0.00 / 0.00 / 5.0 |
| tailsitter-quad (HF) | 0.00 / 0.45 / 4.0 | 0.00 / 0.95 / 2.8 | 0.00 / 1.00 / 3.0 | 0.00 / 0.00 / 6.9 | 0.00 / 1.00 / 2.0 |
| tiltwing-tandem (HF) | 0.00 / 0.00 / 6.7 | 0.00 / 0.00 / 6.5 | 0.00 / 0.00 / 7.0 | 0.00 / 0.00 / 6.1 | 0.00 / 0.00 / 6.0 |
| tilt-quad (HF) | 0.00 / 0.06 / 5.2 | 0.00 / 0.01 / 4.9 | 0.00 / 0.00 / 4.0 | 0.00 / 0.10 / 4.3 | 0.00 / 0.00 / 7.0 |

Score only (hard fails ignored):

| Design | uniform P1 / P3 / R̄ | balanced P1 / P3 / R̄ | efficiency P1 / P3 / R̄ | robustness P1 / P3 / R̄ | simplicity P1 / P3 / R̄ |
| :--- | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 0.03 / 0.88 / 2.6 | 0.00 / 1.00 / 2.6 | 1.00 / 1.00 / 1.0 | 0.00 / 0.77 / 3.0 | 0.00 / 0.00 / 4.0 |
| osprey (HF) | 0.01 / 0.16 / 4.8 | 0.00 / 0.00 / 6.5 | 0.00 / 0.00 / 6.0 | 0.01 / 0.22 / 4.3 | 0.00 / 1.00 / 3.0 |
| quadplane (HF) | 0.61 / 0.95 / 1.6 | 0.73 / 1.00 / 1.3 | 0.00 / 1.00 / 2.0 | 0.47 / 0.98 / 1.7 | 0.00 / 1.00 / 2.0 |
| tilt-tri (HF) | 0.22 / 0.48 / 3.3 | 0.00 / 0.05 / 4.1 | 0.00 / 0.00 / 5.0 | 0.52 / 0.88 / 1.9 | 0.00 / 0.00 / 5.0 |
| tailsitter-quad (HF) | 0.13 / 0.47 / 3.7 | 0.27 / 0.95 / 2.2 | 0.00 / 1.00 / 3.0 | 0.00 / 0.00 / 6.9 | 1.00 / 1.00 / 1.0 |
| tiltwing-tandem (HF) | 0.00 / 0.00 / 6.7 | 0.00 / 0.00 / 6.5 | 0.00 / 0.00 / 7.0 | 0.00 / 0.00 / 6.1 | 0.00 / 0.00 / 6.0 |
| tilt-quad (HF) | 0.00 / 0.07 / 5.2 | 0.00 / 0.01 / 4.9 | 0.00 / 0.00 / 4.0 | 0.00 / 0.14 / 4.2 | 0.00 / 0.00 / 7.0 |

## Sensitivity of the efficiency ranking to physical assumptions

One-at-a-time perturbations applied to every design (first-order recomputation from each design's trimmed operating points; method: perturbMetrics in tradestudy.js). Ranked by the efficiency-profile score alone (hard fails ignored, so the effect on the efficiency ORDER is isolated); "best feasible" = highest-scoring design without a hard failure.

| Case | type | order | best feasible | τ | changed | lowest mission energy |
| :--- | :--- | :--- | :--- | ---: | :--- | :--- |
| baseline |  | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.3 %) |
| C_D0 +15 % (all designs) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.6 %) |
| C_D0 −15 % (all designs) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.1 %) |
| Battery specific energy +10 % (same mass) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > tiltwing-tandem > osprey | tilt-2p2 | 0.90 | yes | tilt-2p2 (next quadplane +1.3 %) |
| Battery specific energy −10 % (same mass) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.3 %) |
| Cruise propulsive efficiency +0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.2 %) |
| Cruise propulsive efficiency −0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > tiltwing-tandem > osprey | tilt-2p2 | 0.90 | yes | tilt-2p2 (next quadplane +1.5 %) |
| Hover figure of merit +0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.5 %) |
| Hover figure of merit −0.05 | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.2 %) |
| Hotel power +15 W (e.g. Jetson "Super" mode) | physics | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +1.3 %) |
| Cruise at V_be,c (≥ 1.25 V_s) instead of the design speed | operating | tilt-2p2 > quadplane > tailsitter-quad > tilt-quad > tilt-tri > osprey > tiltwing-tandem | tilt-2p2 | 1.00 |  | tilt-2p2 (next quadplane +2.7 %) |
| Cruise in the cheapest trimmed configuration (Osprey: partial conversion; opt-in control.cruiseTiltDeg, off in the presets) | operating | tilt-2p2 > quadplane > tailsitter-quad > osprey > tilt-quad > tilt-tri > tiltwing-tandem | tilt-2p2 | 0.81 | yes | tilt-2p2 (next quadplane +1.3 %) |

Reference-mission energy (Wh) / battery margin (%) per case:

| Case | tilt-2p2 | osprey | quadplane | tilt-tri | tailsitter-quad | tiltwing-tandem | tilt-quad |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| baseline | 188 / +47 | 248 / +8 | 190 / +46 | 225 / +21 | 196 / +43 | 252 / +8 | 208 / +30 |
| cd0+15 | 202 / +36 | 266 / +0 | 206 / +35 | 244 / +12 | 211 / +32 | 267 / +2 | 224 / +20 |
| cd0-15 | 173 / +59 | 229 / +17 | 175 / +59 | 207 / +32 | 180 / +55 | 237 / +15 | 193 / +40 |
| batt+10 | 188 / +61 | 248 / +19 | 190 / +60 | 225 / +33 | 196 / +57 | 252 / +19 | 208 / +43 |
| batt-10 | 188 / +32 | 248 / −3 | 190 / +31 | 225 / +9 | 196 / +28 | 252 / −3 | 208 / +16 |
| etaCr+05 | 176 / +57 | 224 / +19 | 178 / +56 | 207 / +32 | 183 / +53 | 233 / +17 | 194 / +39 |
| etaCr-05 | 202 / +36 | 278 / −4 | 205 / +35 | 248 / +10 | 211 / +32 | 276 / −1 | 225 / +20 |
| fm+05 | 186 / +50 | 245 / +10 | 189 / +48 | 224 / +23 | 194 / +45 | 250 / +10 | 206 / +33 |
| fm-05 | 190 / +43 | 250 / +5 | 192 / +42 | 228 / +18 | 197 / +40 | 255 / +6 | 211 / +26 |
| hotel+15 | 199 / +38 | 259 / +3 | 202 / +37 | 237 / +15 | 207 / +34 | 264 / +3 | 220 / +22 |
| vbe | 157 / +75 | 197 / +36 | 161 / +72 | 181 / +51 | 174 / +61 | 219 / +25 | 180 / +50 |
| bestConfig | 188 / +47 | 196 / +37 | 190 / +46 | 225 / +21 | 196 / +43 | 252 / +8 | 208 / +30 |

## Closed-loop validation sweep (wind-transition pass fraction scored as transitionRobustness)

Sweep code identity: FRESH (code hash c8c0c18b45ad3be6 = current code).

From `docs/validation/robustness-seeds.json` (generated 2026-12-24T01:05:09.958Z, seeds 0, 5, 9, 13; written by `node scripts/validate.js --seeds …`, NOT by this study): passed runs / runs. The study's own missions are calm transitions and hover gusts. The pass fraction of the transition missions in 6.5 m/s steady wind with turbulence (wind from 0° / 90° / 180°, all seeds) is the criterion transitionRobustness (robustness profile weight 0.25, no weight in balanced / efficiency / simplicity). It reflects the controller and simulator as of the sweep's generation date: re-run the sweep after controller changes before relying on it.

Counting rule (lead decision D-G1, src/sim/simulator.js scoreRun): a run passes on its pre-registered mission criteria with no operational-limit or load-factor violation and a valid solution; a DOMAIN-only run (mission criteria met, only a rotor-model-domain flag such as the time-averaged VRS gate, D-G1b) is scored on its mission criteria. "strict" counts the DOMAIN-only runs as fails; a verdict that depends on the transition pass fraction stands only if it holds both ways.

| Design | wind 0° | wind 90° | wind 180° | all wind | all wind, strict | transitionRobustness | all cases | all cases, strict |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tilt-2p2 | 4/4 | 4/4 | 4/4 | 12/12 | 0/12 | 1.00 | 57/60 | 39/60 |
| osprey | 4/4 | 4/4 | 0/4 | 8/12 | 0/12 | 0.67 | 48/60 | 32/60 |
| quadplane | 4/4 | 4/4 | 4/4 | 12/12 | 0/12 | 1.00 | 57/60 | 39/60 |
| tilt-tri | 4/4 | 2/4 | 4/4 | 10/12 | 0/12 | 0.83 | 58/60 | 42/60 |
| tailsitter-quad | 1/4 | 0/4 | 4/4 | 5/12 | 5/12 | 0.42 | 49/60 | 49/60 |
| tiltwing-tandem | 1/4 | 0/4 | 0/4 | 1/12 | 1/12 | 0.08 | 9/60 | 9/60 |
| tilt-quad | 4/4 | 4/4 | 4/4 | 12/12 | 0/12 | 1.00 | 56/60 | 38/60 |

D-G1 both-ways check (robustness profile re-scored with the strict transition pass fraction): rank 1 with hard fails last tilt-2p2 → tilt-2p2 (verdict stands); score only tilt-tri → tilt-tri (stands). Strict robustness scores: tilt-tri 37.5, osprey 33.3, tiltwing-tandem 32.9, quadplane 32.4, tilt-2p2 29.5, tilt-quad 26.5, tailsitter-quad 26.2. The rank-robustness Monte-Carlo uses the D-G1 count.

## Notes

- Cold-weather policy (tradestudy.js header): pre-warmed pack below 45 min at −10 °C → hard fail SKY3-008; cold-soaked only → warn (keep packs in an insulated, heated box until take-off).
- Gust criterion: worse of the side (90°) and head-on (0°) hover-gust CONTROLLER hold errors (on the navigation estimate, so the GNSS drift common to all designs does not mask the differences; SKY3-009b grades the true drift), each the mean over 4 turbulence seeds (SKY3-009b grades the worst run); log scale from 4 m (score 0) to 0.25 m (score 1).
- Sensitivity cases: cd0+15, cd0-15, batt+10, batt-10, etaCr+05, etaCr-05, fm+05, fm-05, hotel+15, vbe, bestConfig.
- Unscored sections (information for the decision, no weight in any profile): hover / transition exposure (already inside the mission energy — scoring it again would double-count it), the conversion-cruise variant (not flown by the presets: endurance, mission energy and scores use airplane-mode cruise; its flown check uses the opt-in control.cruiseTiltDeg) and the prop-pitch matching check (the presets' hand-picked props are what is scored).
- transitionRobustness comes from the closed-loop validation sweep file, not from this study's missions; it is scored (robustness profile only).

