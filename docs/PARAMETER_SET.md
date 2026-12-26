# Parameter set: one best estimate for every design (decision record D-G2)

> **Status: decision record, values current** (as of 2026-12-25, code `4fc7756`). Written 2026-12-23 on code `19ed725` plus the uncommitted working tree of that day, then reviewed (§11). The decision text is kept as written. The §3 best-estimate numbers were re-run on `4fc7756` and reproduce to the printed digit (tilt-2p2: cruise 222.5 W, hover 1117 W, mission energy 188.0 Wh, endurance 65.8 min, static T/W 1.829, static margin 15.31 %; quadplane and tailsitter-quad and all battery positions also match). The values now live in [src/vehicle/presets.js](../src/vehicle/presets.js) and [src/vehicle/builder.js](../src/vehicle/builder.js); their ranges in [PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md) (generated from `src/analysis/uncertainty.js`). The §10 follow-ups have a status line each. The §9 and §11.5 golden-test failure is resolved: the seed-0 spot check in `tests/integration.test.js` passes on `4fc7756`.
>
> **Later additions not covered here.** The motor-placement study added the placement designs `tilt-2p2@<id>` ([SPEC.md](SPEC.md) §3.4, [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md)) and the `PLACEMENT_REGISTRY` uncertainty entries (the "Placement study scope" section of the registry). Its study-wide settings (segmented boom drag, explicit neutral switches) apply only to those designs, not to the seven presets of this record. Where the frames, parameter paths and how to add a parameter are explained: [SPEC.md](SPEC.md) §0 and §3.

This record documents the move from the old builder nominal values to a single **best-estimate parameter set** that every preset is evaluated at. It answers audit G2: the old uncertainty registry was one-sided, so "the registry medians" and "the builder nominal" described two different aircraft.

- **Owner of the values:** `src/vehicle/presets.js` (numeric parameter values only), `src/vehicle/builder.js` (default numbers), `src/analysis/uncertainty.js` (registry), `docs/PARAMETER_REGISTRY.md` (generated).
- **Code basis for every number below:** HEAD `19ed725` plus the uncommitted working tree of 2026-12-23. The "old" columns come from the **same** code with the old parameter values restored in a scratch copy, so every difference shown is caused by the parameter set alone. Trim and quick-path numbers use `analysis/uncertainty.js evaluateModel`, which reproduces `tradestudy.evaluatePreset` quick exactly (test-pinned). Flown numbers use the calm `transition-test` mission (seed 0, 30 s cruise).
- **Reviewed** (adversarial review of D-G2, §11): one decision changed (MN501-S winding resistance: the per-variant listing, KV300 63 mΩ / KV360 45 mΩ, replaces the R ∝ Kv⁻² scaling from KV240), two arithmetic slips in this text corrected, and one design condition added (landing-gear drag of the tilt-2p2 and the quadplane, §11.3). **§2, §3, §4.1, §7 and the requirement status in §11.2 show the final set after the review.** §5 (single-change effects) and §8 are the parameter engineer's record on the code of that time; the review's R_m step is given separately in §11.2.
- **Evidence status:** no Sky 3-1 hardware data exist (no weighed parts, no drag, motor, prop or pack measurements). Sources are textbooks, the repository research notes, the F14 lifting-line verification, and manufacturer or reseller listings. Fetching web pages directly was blocked in this environment, so listings are cited from web-search result summaries with their URLs. Where those listings conflict, the conflict is stated and the item goes on the bench-test list (audit §6).

## 1. The rule (applied to every design and preset)

1. **Each registry entry whose median differed from the builder value was reviewed on its evidence.**
   - **Backed by a cited source or data:** the builder value moves to what the source supports, and the registry is re-centred on the new value.
   - **Judgement without data:** the builder value stays. The registry range is re-centred on it with the **same width**:
     - uniform: same width;
     - log-uniform: same log width;
     - triangular: shifted so that the median equals the builder value;
     - for entries whose builder value moved (pod, booms): the same width in absolute terms.
2. **Finite-wing calibration adopted** (Oswald e from the F14 lifting-line check):
   - main wing 0.87;
   - Osprey wing 0.87 (e_cal 0.868);
   - tailsitter flying wing 0.91.
   - The tandem tiltwing has no applicable single-wing check and keeps 0.80.
3. **Same rule for every preset that has the item.** A change to a shared part (WING_MAIN, a motor entry, the body drag rule) reaches every preset that uses it.
4. **CG re-balance rule (one rule for all presets):**
   - Only the battery moves along body x, until the cruise-pose static margin (builder `derived.staticMargin`, F07) equals the preset's previous value.
   - The solution is a secant iteration, rounded to 0.1 mm; the residual after rounding is ≤ 0.004 pt.
   - No other mass moves.
   - No wing, prop, motor or pack is re-sized; that would be a redesign.
5. **`ops.extraHover` stays out of the design point.** It is an operations scenario that cannot be centred on 0 s. It is now `sampled: false`: it stays in the registry table and is reported as a separate sensitivity (`makePlan` `opts.only` / `opts.includeUnsampled` adds it). The default study has 81 dimensions instead of 82.

## 2. What changed in the builder values

| Item | Old | New | Presets | Evidence class |
|---|---|---|---|---|
| Oswald e, main wing (`WING_MAIN.e`) | 0.80 | **0.87** | tilt-2p2, quadplane, tilt-tri, tilt-quad | data: F14 lifting line e_cal 0.873 / 0.872 (K_v 0.38), bracket 0.82–0.92 |
| Oswald e, Osprey wing | 0.82 | **0.87** | osprey | data: e_cal 0.868 |
| Oswald e, tailsitter flying wing | 0.78 | **0.91** | tailsitter-quad | data: e_cal 0.914 |
| Oswald e, tandem tiltwing | 0.80 | 0.80 (kept) | tiltwing-tandem | no applicable check (tandem; F14 tool excludes it) |
| Body skin friction (`builder.js skinFriction`, pod, booms, pylons) | transitional C_f = 0.074 Re^−0.2 − 1742/Re (≈ 43 % laminar run on the 1 m pod) | **fully turbulent** C_f = 0.074 Re^−0.2 (`BODY_CF_LAMINAR_A = 0`) | all | source: Raymer §12.5.3 |
| MN501-S KV360 R_m | 31.0 mΩ | **45.0 mΩ** (review §11.2; the engineer's step was 37.8 mΩ) | tilt-2p2 (all 4), quadplane (lift) | listings: per-variant table (Electric Wingman) 45 mΩ; agrees with KV300 63 mΩ under R ∝ Kv⁻² (43.8) |
| MN501-S KV300 R_m | 45.0 mΩ | **63.0 mΩ** (review §11.2; the engineer's step was 54.4 mΩ) | tailsitter-quad (all 4) | listings: Electric Wingman, Aerokart, HeliEngadin, UpgradeRC 63 mΩ |
| MN505-S KV320 R_m | 38 mΩ | 38 mΩ (kept) | tilt-tri, tilt-quad, tiltwing | listing 38 mΩ (DrUAV) agrees with KV260 58 mΩ (research 01 §4.2: RCDrone listing, LigPower V505 data sheet) × (260/320)² = 38.3. Two reseller listings give 28 mΩ for KV320 (e.g. https://www.ligpower.com/product/mn505-s-kv320-motor-navigator-type.html), which is inconsistent with the KV260 value under Kv⁻²; flagged for the bench. |
| AT3520 KV550 R_m, U8 II KV190 R_m | 31 / 48 mΩ | kept | quadplane cruise, osprey | AT3520 31 mΩ is the manufacturer value repeated by most sellers; no conflicting U8 II listing found |
| Battery pack overhead | 0.10 | 0.10 (kept; registry re-centred) | all | data support the builder: vendor 6S4P P45B ≈ 1834 g vs 24 × 70 g × 1.10 = 1848 g |
| Battery x (CG re-balance) | see §6 | see §6 | 5 of 7 | rule 4 |

Body drag areas after the change (axial CdA, ratio new/old):
- **Pods:** FUSE_MAIN pod 0.00248 → 0.00370 m² (×1.49); tailsitter pod 0.00236 → 0.00402 m² (×1.70); tiltwing pod 0.00251 → 0.00368 m² (×1.47).
- **Booms:** tilt-2p2 ×1.22; quadplane ×1.24; tilt-tri ×1.51 (side booms) and ×1.37 (tail boom); tilt-quad ×1.34 and ×1.44; Osprey tail boom ×1.48.
- **Tailsitter pylons:** ×1.01, unchanged within rounding.

Cruise split of the C_f change, pod / booms:
- tilt-2p2 +5.0 / +1.3 W;
- quadplane +6.2 / +1.4 W;
- tailsitter +7.7 / +0.1 W.

## 3. The new best estimate

Main designs (FINAL best estimate after the review, with the old builder nominal in brackets):

| Metric | tilt-2p2 | quadplane | tailsitter-quad |
|---|---|---|---|
| Cruise P_bus (W) | 222.5 (218.2) | 226.9 (224.3) | 236.7 (233.8) |
| Hover P (W) | 1117 (1092) | 1060 (1040) | 980 (958) |
| Mission energy (Wh) | 188.0 (184.3) | 190.2 (187.9) | 196.7 (194.1) |
| Endurance (min) | 65.8 (67.5) | 65.4 (66.5) | 63.7 (64.9) |
| MTOW (kg) | 8.143 (8.143) | 8.160 (8.160) | 7.318 (7.318) |
| Static T/W, 15 °C, with sag | 1.829 (1.901) | 1.756 (1.815) | 1.770 (1.841) |
| Moment-balanced static T/W | 1.705 (1.754) | 1.737 (1.796) | 1.696 (1.752) |
| Static margin (%) | 15.31 (15.30) | 13.95 (13.95) | 7.18 (7.18) |
| V_s (m/s) | 11.38 (11.38) | 11.56 (11.56) | 13.13 (13.06) |

All presets, old → new (final; only the three MN501-S presets changed in the review):

| Preset | Cruise P (W) | Hover P (W) | Mission E (Wh) | Endurance (min) | MTOW (kg) | Static T/W | Static margin (%) | V_s (m/s) | Battery x (m) |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 218.2 → 222.5 | 1092 → 1117 | 184.3 → 188.0 | 67.5 → 65.8 | 8.143 → 8.143 | 1.901 → 1.829 | 15.30 → 15.31 | 11.38 → 11.38 | −0.1850 → −0.1859 |
| osprey | 293.7 → 295.9 | 1370 → 1370 | 246.7 → 248.3 | 46.7 → 46.4 | 8.077 → 8.077 | 1.878 → 1.878 | 18.86 → 18.86 | 11.63 → 11.63 | 0.1500 → 0.1499 |
| quadplane | 224.3 → 226.9 | 1040 → 1060 | 187.9 → 190.2 | 66.5 → 65.4 | 8.160 → 8.160 | 1.815 → 1.756 | 13.95 → 13.95 | 11.56 → 11.56 | 0.1500 → 0.1491 |
| tilt-tri | 268.7 → 271.4 | 1165 → 1165 | 223.8 → 225.8 | 53.6 → 53.0 | 8.069 → 8.069 | 1.726 → 1.726 | 16.80 → 16.80 | 11.38 → 11.44 | 0.1300 → 0.1291 |
| tailsitter-quad | 233.8 → 236.7 | 958 → 980 | 194.1 → 196.7 | 64.9 → 63.7 | 7.318 → 7.318 | 1.841 → 1.770 | 7.18 → 7.18 | 13.06 → 13.13 | −0.0650 → −0.0650 |
| tiltwing-tandem | 299.6 → 304.5 | 1121 → 1121 | 248.4 → 252.1 | 48.0 → 47.2 | 8.470 → 8.470 | 1.861 → 1.861 | 19.27 → 19.27 | 11.44 → 11.44 | −0.5500 → −0.5500 |
| tilt-quad | 243.8 → 246.0 | 1259 → 1259 | 206.7 → 208.3 | 57.8 → 57.3 | 8.628 → 8.628 | 1.656 → 1.656 | 14.87 → 14.87 | 11.75 → 11.81 | 0.1600 → 0.1588 |

How to read the V_s column: the stall-speed search resolves 1/16 m/s. A change of ±0.06 m/s is one search step and comes from the re-trim, not from C_Lmax, which is unchanged.

## 4. Decision table (every registry entry)

**How to read this table**
- Old median: the median of the old registry distribution, as a factor on the builder value unless a unit is given.
- Effect on the best estimate:
  - For an adopted entry, the effect is in §5.1.
  - For a re-centred entry, it is **none**: the builder value, and therefore all eight metrics, are unchanged.
- §5.2 gives, for every re-centred entry, what moving the builder to the old median would have done (the "declined shift").

### 4.1 Adopted: the builder value moves (source or data)

| Entry | Old builder value | Old registry (median) | Decision | Source | New registry |
|---|---|---|---|---|---|
| `wing.e` | 0.80 main, 0.82 Osprey, 0.78 tailsitter | Tri(0.800, 0.873, 0.918) median 0.866; Tri(0.800, 0.872, 0.916) 0.865; Tri(0.780, 0.914, 0.944) 0.884 (review: was printed as 0.906) | **Adopt** e_cal, rounded: 0.87 / 0.87 (Osprey) / 0.91. Tiltwing kept at 0.80. | F14 lifting-line verification, `docs/verification/lifting-line.md`: Weissinger extended lifting line + Kroo fuselage factor + viscous K_v 0.38. The old 0.80 is Raymer's whole-aircraft correlation (≈ 0.785 at A = 8.95), which double-counts the tail and fuselage lift-dependent drag that the model carries separately. | Tri(0.807, 0.873, 0.918), Tri(0.805, 0.872, 0.916), Tri(0.879, 0.914, 0.944). The lower end is the classical lifting line; medians 0.8675 / 0.866 / 0.913 (review: was printed as 0.912) against builder 0.87 / 0.87 / 0.91. |
| `drag.podExcrescence` (source-backed part) | fuselage CdA_x 0.00248 m², transitional C_f | U[1, 2.2], median 1.6 (≈ 0.0040 m²) | **Adopt fully turbulent C_f** → 0.00370 m² (×1.49, i.e. 93 % of the old median). The residual (non-circular section pressure drag, hatch seams, payload window) is judgement and is re-centred. | Raymer, *Aircraft Design* §12.5.3: most aircraft fuselages are fully turbulent; 20–35 % laminar fuselage flow only for a carefully designed composite airframe such as the GP180 (search summary of the Raymer text: https://soaneemrana.com/onewebmedia/AIRCRAFT%20DESIGN%20;%20A%20Conceptual%20Approach%20BY%20DANIEL%20P%20RAYMER.pdf). Scholz, HAW Hamburg, *Aircraft Design* ch. 13: https://www.fzt.haw-hamburg.de/pers/Scholz/HOOU/AircraftDesign_13_Drag.pdf. Residual, direction only: Götten et al., J. Aircraft 2020, doi 10.2514/1.C036032 (https://arc.aiaa.org/doi/10.2514/1.C036032). | U[0.6, 1.4] on the new value: same absolute width 0.0030 m². Absolute range 0.0022–0.0052 m², against the old 0.0025–0.0055 m². |
| `drag.booms` (source-backed part) | C_f·1.1·πdL ×1.10 + 0.0001 m², transitional C_f | U[0.8, 1.5], median 1.15 | **Adopt fully turbulent C_f** (×1.22 tilt-2p2, ×1.24 quadplane; motor clamps and cable exits trip transition). Residual (clamps, end caps) re-centred. | As the pod (Raymer §12.5.3). | U[0.71, 1.29]: same absolute width. |
| `motor.Rm` (MN501-S values) | KV360 31 mΩ, KV300 45 mΩ | U[0.95, 1.3], median 1.125 | **Final (review §11.2): adopt the per-variant listing, KV300 63 mΩ, KV360 45 mΩ.** The engineer's decision (R ∝ Kv⁻² from KV240 85 mΩ: KV300 54.4, KV360 37.8 mΩ) is kept as a sensitivity row in §7. The temperature/tolerance band is re-centred. | KV240 85 mΩ: T-Motor store (https://store.tmotor.com/product/mn501-s-kv240-motor-navigator-type.html), Electric Wingman (https://www.electricwingman.com/t-motor-mn501-s), UpgradeRC (https://upgraderc.be/en/collections/motors-voor-drones/products/mn501-s-kv240-kv300-kv360-brushless-motor), research 01 §4.2. The KV300/KV360 listings conflict: T-Motor store 45 mΩ on both the KV300 and KV360 pages, which is physically impossible for one stator with two windings (https://store.tmotor.com/product/mn501-s-kv300-motor-navigator-type.html, https://store.tmotor.com/product/mn501-s-kv360-motor-navigator-type.html); Electric Wingman 63 / 45; HeliEngadin 63 for the set (https://www.heliengadin.com/products/tmotor-mn501-s-ip45-multirotor-fixed-wing-uav-motor-kv240-kv300-kv360). Same-stator windings scale as N² / A ∝ Kv⁻². The old builder values already followed this rule (research 05: KV360 "scaled from KV300 [M]") but anchored it on the conflicting 45 mΩ KV300 listing. D-G2 keeps the rule and anchors it on the consistently listed KV240 value. | U[0.825, 1.175] on the new values (spans the Kv⁻²-from-KV240 alternative). Bench item: 4-wire R_m of each motor. |

### 4.2 Kept: the data support the builder value

| Entry | Old builder value | Old registry (median) | Decision | Source | New registry |
|---|---|---|---|---|---|
| `mass.batteryOverhead` | 0.10 | U[0.10, 0.18], median 0.14 | **Keep 0.10**; re-centre. The research +12–18 % is an estimate [M]; a vendor-built pack is within 1 % of the builder. | Vendor 6S4P P45B pack ≈ 1834 g (https://fioparts.com/products/molicel-p45b-6s-li-ion-battery-pack), i.e. +9.2 % over 24 × 70 g. Molicel P45B data sheet, 70 g maximum (https://www.molicel.com/wp-content/uploads/INR21700P45B_1.2_Product-Data-Sheet-of-INR-21700-P45B-80109.pdf). | U[0.06, 0.14] |

### 4.3 Judgement only: builder unchanged, registry re-centred (same width)

| Entry | Builder value (unchanged) | Old registry (median) | New registry | Why judgement |
|---|---|---|---|---|
| `drag.nacelles` | hub 0.0012 m², nacelle 0.35·A + 0.0003 m² | U[0.8, 1.7] (1.25) | U[0.55, 1.45] | Research 02 §5 guide is an engineering estimate [M/C], no test data. |
| `drag.interferenceQ` | 1.0 nacelles/hubs, 1.10 booms/fuselage | U[1, 1.3] (1.15) per design | U[0.85, 1.15] | Raymer §12.5.5 Q = 1.0 for nacelles > 1 diameter from the wing (all here ≥ 5 D), so the builder matches the textbook. Which class a long boom or pylon belongs to is judgement. |
| `drag.gear` | skids 0.0025 m², tailsitter 0.0005 m² | U[0.8, 2] (1.4) | U[0.4, 1.6] | Gear geometry not specified; guide estimate. |
| `drag.misc` | 0.0015 m² | U[0.7, 1.6] (1.15) | U[0.55, 1.45] | Guide estimate. |
| `drag.miscDesign` | 1 | U[1, 1.3] (1.15) per design | U[0.85, 1.15] | Assumed. |
| `rotor.stoppedIndexing` | 1 (random azimuth) | Tri(0.6, 1, 2.5) (1.306) | Tri(0.294, 0.694, 2.194) | Guide estimates, no test data. |
| `rotor.foldedCdA` | 3.6e-4 m² per 18″ prop | logU[0.6, 2] (1.095) | logU[0.548, 1.826] | Flat-plate estimate. |
| `aero.finish` | smooth-model c_d0 | U[1, 1.2] (1.1) | U[0.9, 1.1] | No team data on as-built finish. |
| `aero.airfoilCd0` | SD7062 0.011, MH45 0.0095, NACA 0009 0.011 | SD7062 U[0.91, 1.09] (1.0); NACA 0009 U[0.90, 1.15] (1.025); MH45 U[0.84, 1.05] (0.945) | SD7062 unchanged; NACA 0009 U[0.875, 1.125]; MH45 U[0.895, 1.105] | Research 02 ranges; no primary polar cited for MH45 / NACA 0009. |
| `wing.eInstall` | 1 | U[0.96, 1] (0.98) | U[0.98, 1.02] | Assumed (junctions can also raise e). |
| `wing.clmax` | clmaxFactor 0.92 / 0.90 | main U[0.92, 1.05] (0.985); tailsitter U[0.92, 1.081] (1.0) | main U[0.935, 1.065]; tailsitter U[0.919, 1.081] | Lifting line agrees with the main wing (0.920). The bracket is ±8 % 2-D c_l,max judgement. |
| `hover.installation` | 1 | 2p2 U[0.98, 1.05]; quad U[0.98, 1.06]; ts U[0.99, 1.03] | 2p2 U[0.965, 1.035]; quad U[0.96, 1.04]; ts U[0.98, 1.02] | Download formula estimates (research 02 §6.2 [C]), not measured; the model computes download itself. |
| `motor.I0` | presets I_0 | logU[0.7, 1.5] (1.025) | logU[0.683, 1.464] | Listings conflict (0.9 / 1.1 / 1.4 A at 15 or 18 V); no measurement. |
| `esc.eff` | 0.95 | U[0.92, 0.97] (0.945) | U[0.925, 0.975] | Research estimate [M], no ESC map. |
| `avionics.power` | 30 W | U[25, 40] (32.5 W) | U[22.5, 37.5] | Assumed BEC/servo adders. |
| `mass.structureShared` | STRUCTURE densities | U[0.95, 1.25] (1.10) | U[0.85, 1.15] | No built article. "First builds come out heavy" is not quantified for this construction. |
| `mass.structureDesign` | 1 | U[0.95, 1.1] (1.025) | U[0.925, 1.075] | Assumed. |
| `mass.tiltHardware` | 81 g servo + 70 g per tilt unit | U[0.9, 1.6] (1.25) | U[0.65, 1.35] | No BOM. |
| `mass.avionics` | 0.554 kg | U[0.95, 1.2] (1.075) | U[0.875, 1.125] | Assumed. |
| `mass.wiringFrac` | 0.04 | U[0.03, 0.06] (0.045) | U[0.025, 0.055] | Assumed. |
| `mass.miscFrac` | 0.02 | U[0.015, 0.04] (0.0275) | U[0.0075, 0.0325] | Assumed. |
| `battery.cellAh` | 4.5 Ah | U[4.35, 4.6] (4.475) | U[4.375, 4.625] | 4.5 Ah typical (4.3 minimum); lot spread assumed. |
| `battery.cellR0` | 15 mΩ | U[0.011, 0.018] (14.5 mΩ) | U[0.0115, 0.0185] | DCR new 12 mΩ, data-sheet maximum < 15 mΩ; ageing assumed. |
| `battery.arrheniusB` | 2000 K | U[1500, 3000] (2250 K) | U[1250, 2750] | No total-DCR temperature data. |
| `battery.coldCapacity` | 0.90 (battery.js) | Tri(0.86, 0.91, 0.95) (0.907) | Tri(0.853, 0.903, 0.943) (median 0.900) | Research 0.93 vs data-sheet 0.85 including sag; no cell test. |
| `battery.wiringR` | 3 mΩ | U[2, 5] mΩ (3.5) | U[1.5, 4.5] mΩ | Assumed. |
| `transition.energy` | estimate | U[0.8, 1.4] (1.1) | U[0.7, 1.3] | No flown-vs-estimate comparison on the current physics. |
| `ops.extraHover` | 0 s | U[0, 60] s (30 s), sampled | U[0, 60] s, **not sampled** (sensitivity only) | One-sided operations scenario; lead decision. |

### 4.4 Already centred: no change

`drag.buildup`, `drag.fuselageShape`, `rotor.stoppedModel`, `prop.bemtHover`, `prop.bemtCruise`, `prop.typeHover`, `prop.typeCruise`, `cg.x`, `battery.packHA`. Each of these has median = builder value.

## 5. Effects

### 5.1 Adopted changes: single-change, combined, and combined + CG re-balance (all presets)

*Review note:* the "MN501-S R_m (Kv⁻²)" rows and the "NEW best estimate" rows of this table are the parameter engineer's set (KV360 37.8 / KV300 54.4 mΩ). The review's further step to the listed values (45 / 63 mΩ) is in §11.2; the final best estimate is in §3 and §7.

Each change is applied alone to the old parameter set, then all three together, then all three with the battery re-balanced. The last block is the new best estimate.

| Change | Design | Δ cruise P (W) | Δ hover P (W) | Δ mission E (Wh) | Δ endurance (min) | Δ MTOW (g) | Δ static T/W | Δ static margin (pt) | Δ V_s (m/s) |
|---|---|---|---|---|---|---|---|---|---|
| Oswald e | tilt-2p2 | −4.1 | 0.0 | −3.07 | +1.31 | 0 | 0.000 | +0.08 | 0.000 |
| Oswald e | quadplane | −5.0 | 0.0 | −3.79 | +1.55 | 0 | 0.000 | +0.08 | 0.000 |
| Oswald e | tailsitter-quad | −7.2 | 0.0 | −5.43 | +2.10 | 0 | 0.000 | 0.00 | +0.063 |
| Oswald e | osprey | −3.1 | 0.0 | −2.35 | +0.51 | 0 | 0.000 | +0.01 | −0.063 |
| Oswald e | tilt-tri | −4.0 | 0.0 | −3.03 | +0.83 | 0 | 0.000 | +0.08 | +0.063 |
| Oswald e | tilt-quad | −4.6 | 0.0 | −3.49 | +1.14 | 0 | 0.000 | +0.10 | −0.063 |
| Oswald e | tiltwing-tandem | 0.0 | 0.0 | 0.00 | 0.00 | 0 | 0.000 | 0.00 | 0.000 |
| Fully turbulent body C_f | tilt-2p2 | +6.4 | 0.0 | +4.82 | −1.95 | 0 | 0.000 | 0.00 | 0.000 |
| Fully turbulent body C_f | quadplane | +7.6 | 0.0 | +5.75 | −2.23 | 0 | 0.000 | 0.00 | 0.000 |
| Fully turbulent body C_f | tailsitter-quad | +7.8 | 0.0 | +5.84 | −2.12 | 0 | 0.000 | 0.00 | −0.063 |
| Fully turbulent body C_f | osprey | +5.3 | 0.0 | +4.00 | −0.85 | 0 | 0.000 | 0.00 | −0.188 |
| Fully turbulent body C_f | tilt-tri | +6.8 | 0.0 | +5.11 | −1.35 | 0 | 0.000 | 0.00 | 0.000 |
| Fully turbulent body C_f | tilt-quad | +6.8 | 0.0 | +5.15 | −1.61 | 0 | 0.000 | 0.00 | 0.000 |
| Fully turbulent body C_f | tiltwing-tandem | +4.9 | 0.0 | +3.66 | −0.78 | 0 | 0.000 | 0.00 | 0.000 |
| MN501-S R_m (Kv⁻²) | tilt-2p2 | +0.9 | +12.4 | +0.94 | −0.50 | 0 | −0.036 | 0.00 | 0.000 |
| MN501-S R_m (Kv⁻²) | quadplane | 0.0 | +9.7 | +0.17 | −0.15 | 0 | −0.029 | 0.00 | 0.000 |
| MN501-S R_m (Kv⁻²) | tailsitter-quad | +1.3 | +11.4 | +1.17 | −0.54 | 0 | −0.038 | 0.00 | 0.000 |
| MN501-S R_m (Kv⁻²) | other four presets | 0.0 | 0.0 | 0.00 | 0.00 | 0 | 0.000 | 0.00 | 0.000 |
| All three, before re-balance | tilt-2p2 | +3.2 | +12.4 | +2.64 | −1.19 | 0 | −0.036 | +0.08 | −0.063 |
| All three, before re-balance | quadplane | +2.6 | +9.7 | +2.13 | −0.93 | 0 | −0.029 | +0.08 | 0.000 |
| All three, before re-balance | tailsitter-quad | +1.8 | +11.4 | +1.53 | −0.67 | 0 | −0.038 | 0.00 | +0.063 |
| **NEW best estimate** (with re-balance) | tilt-2p2 | +3.2 | +12.4 | +2.63 | −1.19 | 0 | −0.036 | 0.00 | 0.000 |
| **NEW best estimate** | quadplane | +2.6 | +9.7 | +2.12 | −0.93 | 0 | −0.029 | 0.00 | 0.000 |
| **NEW best estimate** | tailsitter-quad | +1.8 | +11.4 | +1.53 | −0.67 | 0 | −0.038 | 0.00 | +0.063 |
| **NEW best estimate** | osprey | +2.2 | 0.0 | +1.63 | −0.35 | 0 | 0.000 | 0.00 | −0.063 |
| **NEW best estimate** | tilt-tri | +2.7 | 0.0 | +2.05 | −0.55 | 0 | 0.000 | 0.00 | +0.063 |
| **NEW best estimate** | tilt-quad | +2.2 | −0.1 | +1.62 | −0.52 | 0 | 0.000 | 0.00 | +0.063 |
| **NEW best estimate** | tiltwing-tandem | +4.9 | 0.0 | +3.66 | −0.78 | 0 | 0.000 | 0.00 | 0.000 |

The adopted items roughly cancel in cruise for the WING_MAIN designs: e saves 4–5 W and the turbulent bodies cost 6–8 W. For the tailsitter they nearly cancel (−7.2 vs +7.8 W). The tiltwing gets the drag increase without the e credit, because the e calibration does not apply to its tandem wings. The MN501-S resistance costs 10–12 W in hover and 0.03–0.04 in static T/W.

### 5.2 Declined shifts (what each judgement entry's old median would have done)

The table moves one entry at a time to its OLD-registry median, with all other entries at the old builder values. These shifts are **not** in the best estimate. Figures are given as tilt-2p2 / quadplane / tailsitter-quad. Entries with no effect on any metric are omitted. MTOW, static margin and V_s are unaffected by the drag and propulsion entries.

| Entry | Δ cruise P (W) | Δ hover P (W) | Δ mission E (Wh) | Δ endurance (min) | Δ MTOW (g) | Δ static T/W |
|---|---|---|---|---|---|---|
| `drag.podExcrescence` (old ×1.6; adopted part ×1.49 is in §5.1) | +6.1 / +7.5 / +6.6 | 0 / 0 / 0 | +4.61 / +5.67 / +4.95 | −1.87 / −2.20 / −1.81 | 0 | 0 |
| `drag.booms` | +0.9 / +0.9 / +1.7 | 0 / 0 / +0.4 | +0.68 / +0.64 / +1.29 | −0.28 / −0.26 / −0.48 | 0 | 0 |
| `drag.nacelles` | +5.2 / +8.1 / +5.7 | +0.8 / +0.8 / +0.6 | +3.96 / +6.09 / +4.26 | −1.62 / −2.36 / −1.57 | 0 | 0 |
| `drag.interferenceQ` | +4.0 / +5.7 / +5.1 | +0.5 / +0.5 / +0.7 | +3.03 / +4.28 / +3.84 | −1.25 / −1.68 / −1.42 | 0 | 0 |
| `drag.gear` | +4.1 / +5.1 / +0.9 | 0 | +3.11 / +3.82 / +0.70 | −1.28 / −1.50 / −0.26 | 0 | 0 |
| `drag.misc` | +0.9 / +1.1 / +1.0 | 0 | +0.71 / +0.86 / +0.79 | −0.29 / −0.34 / −0.29 | 0 | 0 |
| `drag.miscDesign` | +0.9 / +1.1 / +1.0 | 0 | +0.71 / +0.86 / +0.79 | −0.29 / −0.34 / −0.29 | 0 | 0 |
| `rotor.stoppedIndexing` | +2.0 / +4.3 / 0 | 0 | +1.51 / +3.21 / 0 | −0.63 / −1.26 / 0 | 0 | 0 |
| `rotor.foldedCdA` | 0 / 0 / +0.3 | 0 | 0 / 0 / +0.25 | 0 / 0 / −0.09 | 0 | 0 |
| `aero.finish` | +4.0 / +4.8 / +3.7 | 0 / 0 / +0.1 | +3.02 / +3.59 / +2.76 | −1.24 / −1.41 / −1.02 | 0 | 0 |
| `aero.airfoilCd0` | +0.2 / +0.2 / −1.5 | 0 | +0.14 / +0.17 / −1.14 | −0.06 / −0.07 / +0.43 | 0 | 0 |
| `wing.e` (old Tri median; the adopted e is in §5.1) | −3.9 / −4.7 / −6.0 | 0 | −2.89 / −3.51 / −4.51 | +1.23 / +1.44 / +1.74 | 0 | 0 |
| `wing.eInstall` | +1.0 / +1.3 / +1.0 | 0 | +0.79 / +0.96 / +0.78 | −0.33 / −0.38 / −0.29 | 0 | 0 |
| `hover.installation` | 0 | +15.8 / +19.7 / +9.2 | +0.30 / +0.35 / +0.17 | −0.26 / −0.31 / −0.15 | 0 | −0.012 / −0.014 / −0.007 |
| `motor.Rm` (old band median ×1.125 on the old values) | +0.5 / +1.3 / +0.8 | +7.1 / +5.5 / +6.8 | +0.54 / +1.09 / +0.70 | −0.28 / −0.48 / −0.32 | 0 | −0.021 / −0.017 / −0.023 |
| `motor.I0` | +0.7 / +0.4 / +0.6 | +1.6 / +1.7 / +1.4 | +0.56 / +0.35 / +0.51 | −0.25 / −0.16 / −0.21 | 0 | −0.001 |
| `esc.eff` | +1.0 / +1.0 / +1.1 | +5.6 / +5.3 / +4.9 | +0.85 / +0.87 / +0.90 | −0.40 / −0.39 / −0.38 | 0 | −0.004 / −0.003 / −0.003 |
| `avionics.power` | +2.5 | +2.5 | +1.93 | −0.82 / −0.78 / −0.74 | 0 | −0.001 |
| `mass.structureShared` | +2.7 / +3.5 / +2.7 | +41.5 / +40.8 / +32.3 | +2.83 / +3.38 / +2.68 | −1.53 / −1.67 / −1.27 | +220 / +225 / +173 | −0.050 / −0.049 / −0.042 |
| `mass.structureDesign` | +0.7 / +0.9 / +0.7 | +10.3 / +10.1 / +8.0 | +0.70 / +0.84 / +0.66 | −0.38 / −0.42 / −0.32 | +55 / +56 / +43 | −0.013 / −0.012 / −0.011 |
| `mass.tiltHardware` | +1.5 / 0 / 0 | +17.2 / 0 / 0 | +1.41 / 0 / 0 | −0.73 / 0 / 0 | +80 / 0 / 0 | −0.019 / 0 / 0 |
| `mass.avionics` | +0.7 / +0.8 / +0.8 | +9.0 / +7.9 / +8.2 | +0.72 / +0.76 / +0.74 | −0.37 / −0.37 / −0.35 | +44 | −0.010 / −0.010 / −0.011 |
| `mass.wiringFrac` | +0.6 / +0.7 / +0.6 | +8.3 / +7.9 / +7.3 | +0.60 / +0.67 / +0.61 | −0.32 / −0.34 / −0.29 | +44 / +44 / +39 | −0.010 |
| `mass.miscFrac` | +0.8 / +1.0 / +0.9 | +12.5 / +11.8 / +11.0 | +0.88 / +1.02 / +0.92 | −0.47 / −0.51 / −0.44 | +65 / +66 / +59 | −0.015 / −0.014 / −0.015 |
| `mass.batteryOverhead` | +0.8 / +1.2 / +1.2 | +13.3 / +12.9 / +13.3 | +0.90 / +1.16 / +1.14 | −0.49 / −0.57 / −0.54 | +71 | −0.017 / −0.016 / −0.018 |
| `battery.cellAh` | 0 | 0 | 0 | −0.42 / −0.41 / −0.40 | 0 | 0 |
| `battery.cellR0` | 0 | 0 | 0 | +0.31 / +0.30 / +0.29 | 0 | +0.021 / +0.018 / +0.017 |
| `battery.arrheniusB` | 0 | 0 | 0 | −0.28 / −0.26 / −0.25 | 0 | −0.018 / −0.015 / −0.015 |
| `battery.wiringR` | 0 | 0 | 0 | −0.12 / −0.12 / −0.11 | 0 | −0.011 / −0.009 / −0.009 |
| `ops.extraHover` (30 s) | 0 | 0 | +9.10 / +8.66 / +7.98 | −2.66 / −2.45 / −2.15 | 0 | 0 |
| `transition.energy` | 0 | 0 | +0.31 / +0.29 / +0.34 | −0.09 / −0.08 / −0.09 | 0 | 0 |

## 6. CG re-balance

**Rule:** move the battery along body x until the cruise-pose static margin equals the preset's previous value. The battery is the only mass moved.

Only the Oswald e change moves the neutral point: the builder's NP estimate contains the wing's dC_D/dα term. It raised the static margin by +0.08 to +0.10 pt on the WING_MAIN designs and by +0.01 pt on the Osprey. Drag bodies and motor resistance do not move the NP. The tailsitter's static margin did not move with e (Δ < 0.0001 pt), so its battery stays where it was.

| Preset | Battery x old → new (m) | Shift (mm) | Static margin old → new (%) |
|---|---|---|---|
| tilt-2p2 | −0.1850 → −0.1859 | −0.9 | 15.30 → 15.31 |
| osprey | 0.1500 → 0.1499 | −0.1 | 18.86 → 18.86 |
| quadplane | 0.1500 → 0.1491 | −0.9 | 13.95 → 13.95 |
| tilt-tri | 0.1300 → 0.1291 | −0.9 | 16.80 → 16.80 |
| tailsitter-quad | −0.0650 (unchanged) | 0 | 7.18 → 7.18 |
| tiltwing-tandem | −0.5500 (unchanged) | 0 | 19.27 → 19.27 |
| tilt-quad | 0.1600 → 0.1588 | −1.2 | 14.87 → 14.87 |

## 7. Parameter-set sensitivity (main designs) — final, after the review

The parameter sets compared (every row recomputed by the review's independent script, §11.4):
- **Old builder nominal.**
- **Engineer's best estimate** (the D-G2 set before the review: MN501-S R_m ∝ Kv⁻² from KV240). Kept as a parameter-set sensitivity row for the one decision the review changed.
- **FINAL best estimate** (after the review: MN501-S listed R_m).
- **All old-registry medians**, with and without the 30 s extra hover. The old study sampled the extra hover, so its median included 30 s.
- **All new-registry medians (final).** These differ from the best estimate only through the asymmetric calibration distributions (wing.e medians 0.8675 / 0.866 / 0.913 vs 0.87 / 0.87 / 0.91).
- **New-registry medians with the 30 s extra-hover sensitivity added.**
- **Landing-gear condition (§11.3):** the final set with the tilt-2p2's and quadplane's default skid gear at 0.005 m² (four bare Ø10 mm legs, the registry's own estimate) and at 0.0121 m² (the builder's drawn legs, Ø12 mm × 0.23 m, unfaired). The tailsitter's fin-tip pads are unchanged.

Rankings list the best design first; the bracket gives each other design's gap to the best.

**Mission energy (Wh)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 184.3 | 187.9 | 194.1 | tilt-2p2 > quadplane (+1.9 %) > tailsitter (+5.3 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 187.0 | 190.0 | 195.7 | tilt-2p2 > quadplane (+1.6 %) > tailsitter (+4.7 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 188.0 | 190.2 | 196.7 | tilt-2p2 > quadplane (+1.2 %) > tailsitter (+4.7 %) |
| All old-registry medians (no extra hover) | 217.9 | 230.0 | 221.3 | tilt-2p2 > tailsitter (+1.5 %) > quadplane (+5.5 %) |
| All old-registry medians (+30 s hover, as the old study sampled it) | 228.3 | 239.8 | 230.2 | tilt-2p2 > tailsitter (+0.8 %) > quadplane (+5.0 %) |
| All new-registry medians (final) | 188.1 | 190.4 | 196.6 | tilt-2p2 > quadplane (+1.2 %) > tailsitter (+4.5 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 197.4 | 199.2 | 204.8 | tilt-2p2 > quadplane (+0.9 %) > tailsitter (+3.8 %) |
| Final + default skid gear ×2 (0.005 m²: four bare Ø10 mm legs, registry note) | 195.9 | 199.8 | 196.7 | tilt-2p2 > tailsitter (+0.4 %) > quadplane (+2.0 %) |
| Final + default skid gear as drawn, unfaired (4 × Ø12 mm × 0.23 m: 0.0121 m²) | 219.2 | 228.3 | 196.7 | tailsitter > tilt-2p2 (+11.4 %) > quadplane (+16.0 %) |


**Endurance (min)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 67.5 | 66.5 | 64.9 | tilt-2p2 > quadplane (−1.5 %) > tailsitter (−3.9 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 66.3 | 65.6 | 64.2 | tilt-2p2 > quadplane (−1.1 %) > tailsitter (−3.2 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 65.8 | 65.4 | 63.7 | tilt-2p2 > quadplane (−0.6 %) > tailsitter (−3.2 %) |
| All old-registry medians (no extra hover) | 54.1 | 51.5 | 54.7 | tailsitter > tilt-2p2 (−1.1 %) > quadplane (−5.9 %) |
| All old-registry medians (+30 s hover, as the old study sampled it) | 51.5 | 49.2 | 52.6 | tailsitter > tilt-2p2 (−2.1 %) > quadplane (−6.4 %) |
| All new-registry medians (final) | 65.7 | 65.3 | 63.7 | tilt-2p2 > quadplane (−0.6 %) > tailsitter (−3.0 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 63.1 | 62.9 | 61.6 | tilt-2p2 > quadplane (−0.3 %) > tailsitter (−2.4 %) |
| Final + default skid gear ×2 (0.005 m²: four bare Ø10 mm legs, registry note) | 62.7 | 61.9 | 63.7 | tailsitter > tilt-2p2 (−1.5 %) > quadplane (−2.9 %) |
| Final + default skid gear as drawn, unfaired (4 × Ø12 mm × 0.23 m: 0.0121 m²) | 55.3 | 53.3 | 63.7 | tailsitter > tilt-2p2 (−13.2 %) > quadplane (−16.4 %) |


**Cruise P_bus (W)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 218.2 | 224.3 | 233.8 | tilt-2p2 > quadplane (+2.8 %) > tailsitter (+7.1 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 221.4 | 226.9 | 235.5 | tilt-2p2 > quadplane (+2.5 %) > tailsitter (+6.4 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 222.5 | 226.9 | 236.7 | tilt-2p2 > quadplane (+2.0 %) > tailsitter (+6.4 %) |
| All old-registry medians (no extra hover) | 258.6 | 276.6 | 266.5 | tilt-2p2 > tailsitter (+3.1 %) > quadplane (+6.9 %) |
| All new-registry medians (final) | 222.6 | 227.2 | 236.6 | tilt-2p2 > quadplane (+2.1 %) > tailsitter (+6.3 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 222.6 | 227.2 | 236.6 | tilt-2p2 > quadplane (+2.1 %) > tailsitter (+6.3 %) |
| Final + default skid gear ×2 (0.005 m²: four bare Ø10 mm legs, registry note) | 233.1 | 239.7 | 236.7 | tilt-2p2 > tailsitter (+1.6 %) > quadplane (+2.8 %) |
| Final + default skid gear as drawn, unfaired (4 × Ø12 mm × 0.23 m: 0.0121 m²) | 264.1 | 277.6 | 236.7 | tailsitter > tilt-2p2 (+11.6 %) > quadplane (+17.3 %) |


**Hover P (W)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 1092 | 1040 | 958 | tailsitter > quadplane (+8.5 %) > tilt-2p2 (+14.0 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 1104 | 1049 | 970 | tailsitter > quadplane (+8.2 %) > tilt-2p2 (+13.9 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 1117 | 1060 | 980 | tailsitter > quadplane (+8.1 %) > tilt-2p2 (+14.0 %) |
| All old-registry medians (no extra hover) | 1246 | 1174 | 1071 | tailsitter > quadplane (+9.7 %) > tilt-2p2 (+16.4 %) |
| All new-registry medians (final) | 1117 | 1060 | 980 | tailsitter > quadplane (+8.1 %) > tilt-2p2 (+14.0 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 1117 | 1060 | 980 | tailsitter > quadplane (+8.1 %) > tilt-2p2 (+14.0 %) |


**MTOW (kg)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 8.143 | 8.160 | 7.318 | tailsitter > tilt-2p2 (+11.3 %) > quadplane (+11.5 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 8.143 | 8.160 | 7.318 | tailsitter > tilt-2p2 (+11.3 %) > quadplane (+11.5 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 8.143 | 8.160 | 7.318 | tailsitter > tilt-2p2 (+11.3 %) > quadplane (+11.5 %) |
| All old-registry medians (no extra hover) | 8.735 | 8.678 | 7.757 | tailsitter > quadplane (+11.9 %) > tilt-2p2 (+12.6 %) |
| All new-registry medians (final) | 8.143 | 8.160 | 7.318 | tailsitter > tilt-2p2 (+11.3 %) > quadplane (+11.5 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 8.143 | 8.160 | 7.318 | tailsitter > tilt-2p2 (+11.3 %) > quadplane (+11.5 %) |


**Static T/W (15 °C, with sag)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 1.901 | 1.815 | 1.841 | tilt-2p2 > tailsitter (−3.1 %) > quadplane (−4.5 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 1.865 | 1.786 | 1.804 | tilt-2p2 > tailsitter (−3.3 %) > quadplane (−4.3 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 1.829 | 1.756 | 1.770 | tilt-2p2 > tailsitter (−3.2 %) > quadplane (−4.0 %) |
| All old-registry medians (no extra hover) | 1.729 | 1.668 | 1.699 | tilt-2p2 > tailsitter (−1.7 %) > quadplane (−3.6 %) |
| All new-registry medians (final) | 1.829 | 1.756 | 1.770 | tilt-2p2 > tailsitter (−3.2 %) > quadplane (−4.0 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 1.829 | 1.756 | 1.770 | tilt-2p2 > tailsitter (−3.2 %) > quadplane (−4.0 %) |


**Moment-balanced static T/W**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 1.754 | 1.796 | 1.752 | quadplane > tilt-2p2 (−2.4 %) > tailsitter (−2.5 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 1.730 | 1.767 | 1.723 | quadplane > tilt-2p2 (−2.1 %) > tailsitter (−2.5 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 1.705 | 1.737 | 1.696 | quadplane > tilt-2p2 (−1.8 %) > tailsitter (−2.4 %) |
| All old-registry medians (no extra hover) | 1.591 | 1.649 | 1.621 | quadplane > tailsitter (−1.7 %) > tilt-2p2 (−3.5 %) |
| All new-registry medians (final) | 1.705 | 1.737 | 1.696 | quadplane > tilt-2p2 (−1.8 %) > tailsitter (−2.4 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 1.705 | 1.737 | 1.696 | quadplane > tilt-2p2 (−1.8 %) > tailsitter (−2.4 %) |


**V_s (m/s)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking (best first) |
|---|---|---|---|---|
| Old builder nominal | 11.38 | 11.56 | 13.06 | tilt-2p2 > quadplane (+1.6 %) > tailsitter (+14.8 %) |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 11.38 | 11.56 | 13.13 | tilt-2p2 > quadplane (+1.6 %) > tailsitter (+15.4 %) |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 11.38 | 11.56 | 13.13 | tilt-2p2 > quadplane (+1.6 %) > tailsitter (+15.4 %) |
| All old-registry medians (no extra hover) | 11.81 | 11.88 | 13.38 | tilt-2p2 > quadplane (+0.5 %) > tailsitter (+13.2 %) |
| All new-registry medians (final) | 11.38 | 11.56 | 13.13 | tilt-2p2 > quadplane (+1.6 %) > tailsitter (+15.4 %) |
| New-registry medians + 30 s extra hover (sensitivity) | 11.38 | 11.56 | 13.13 | tilt-2p2 > quadplane (+1.6 %) > tailsitter (+15.4 %) |


**Static margin (%)**

| Parameter set | tilt-2p2 | quadplane | tailsitter | Ranking |
|---|---|---|---|---|
| Old builder nominal | 15.30 | 13.95 | 7.18 | — |
| Engineer's best estimate (MN501-S R_m ∝ Kv⁻² from KV240: 54.4 / 37.8 mΩ) | 15.31 | 13.95 | 7.18 | — |
| **FINAL best estimate** (MN501-S listed R_m 63 / 45 mΩ) | 15.31 | 13.95 | 7.18 | — |
| All old-registry medians (no extra hover) | 16.71 | 14.09 | 7.26 | — |
| All new-registry medians (final) | 15.30 | 13.95 | 7.18 | — |
| New-registry medians + 30 s extra hover (sensitivity) | 15.30 | 13.95 | 7.18 | — |

### What the sensitivity says

- **Old nominal, the engineer's set, the final best estimate and the new medians agree.** They give the same order for every metric. Mission energy and endurance: tilt-2p2, then quadplane, then tailsitter. Hover power and MTOW: tailsitter best. Static T/W: tilt-2p2 best; moment-balanced T/W: quadplane best. The review's R_m change moves the three designs by +0.2 to +1.1 Wh and −0.030 to −0.036 in static T/W and changes no ranking.
- **The old all-medians set is the outlier.** It put the quadplane last and the tailsitter second on energy, and the tailsitter first on endurance. It did so because its one-sided judgement entries added 27–42 Wh (tilt-2p2 +33.6, quadplane +42.1, tailsitter +27.1 Wh, without the extra hover). They penalised each design by how many judgement-scaled drag items it carries. The quadplane carries four stopped props, five nacelles/hubs and the skid gear, so it took the most. The tailsitter has integrated gear and no stopped props, so it took the least.
- **The tilt-2p2 vs quadplane energy gap is smaller than the declined drag shifts.** The final gap is 2.2 Wh (1.2 %). The declined drag and finish shifts together favour the tilt-2p2 over the quadplane by ≈ 7.9 Wh:
  - nacelles +2.1 Wh;
  - stopped-prop indexing +1.7 Wh;
  - interference +1.3 Wh;
  - pod +1.1 Wh;
  - gear +0.7 Wh;
  - finish +0.6 Wh;
  - misc +0.3 Wh;
  - junction e +0.2 Wh.

  The declined tilt-hardware mass shift goes the other way, favouring the quadplane by 1.4 Wh. **That ranking is not settled.** It cannot be settled from the simulation alone. It needs the drag measurements of audit §6: a tunnel or glide test of the pod, nacelles, stopped and indexed props, and gear. The landing gear does not decide this pair (both carry the same gear).
- **The tailsitter's deficit holds against the registry, not against the gear specification.** Its 8.8 Wh (4.7 %) energy deficit to the tilt-2p2 is larger than any single declined shift (the largest in its favour is the gear, at 2.4 Wh) and than all declined shifts in its favour together (7.3 Wh: gear 2.4, stopped-prop indexing 1.5, tilt hardware 1.4, airfoil c_d0 1.3, finish 0.3, and smaller items). **But the default skid gear of the tilt-2p2 and the quadplane is a faired-gear drag budget, not a specified gear** (§11.3): with four bare Ø10 mm legs (0.005 m²) the tilt-2p2 leads the tailsitter by only 0.8 Wh (0.4 %) and the quadplane falls behind it; with the drawn legs unfaired (0.0121 m²) the tailsitter is best by 11 %. Break-even gear CdA: 0.0053 m² (tilt-2p2 = tailsitter) and 0.0042 m² (quadplane = tailsitter). The energy verdict against the tailsitter therefore holds **on the condition that the tilt-2p2's and quadplane's gear is faired or otherwise kept at ≈ 0.0025 m²**, and the comparison report must state that condition.
- **Extra hover changes the gaps but not the order.** 30 s of extra hover narrows them because the tailsitter has the lowest hover power, but the ranking stays the same.

## 8. Requirement changes and the calm transition-test

*Review note:* this section is the parameter engineer's record (their set, on the code of that time, before the landing-state grading of SKY3-009a was added by the gap-fixing work). The final status after the review, re-run on the current code, is in §11.2: **tailsitter-quad SKY3-009a is now fail** (take-off T/W 1.77), tilt-2p2 SKY3-009a is warn (landing-state T/W 1.75), quadplane SKY3-009a stays fail.

Every preset still builds and trims. In the quick path all seven are feasible. `checkRequirements` was run with the flown mission.

| Preset | pass / warn / fail / n.a. (old → new) | Changed | Not passing now |
|---|---|---|---|
| tilt-2p2 | 11 / 1 / 0 / 9 → 11 / 1 / 0 / 9 | none | SKY3-008 warn |
| osprey | 10 / 1 / 1 / 9 → 10 / 1 / 1 / 9 | none | SKY3-001 warn, SKY3-008 fail |
| quadplane | 11 / 1 / 0 / 9 → 10 / 1 / 1 / 9 | **SKY3-009a pass → fail** | SKY3-008 warn, SKY3-009a fail |
| tilt-tri | 10 / 0 / 2 / 9 → 10 / 0 / 2 / 9 | none | SKY3-008 fail, SKY3-009a fail |
| tailsitter-quad | 11 / 1 / 0 / 9 → 11 / 1 / 0 / 9 | none | SKY3-008 warn |
| tiltwing-tandem | 10 / 2 / 0 / 9 → 10 / 1 / 1 / 9 | **SKY3-008 warn → fail** | SKY3-001 warn, SKY3-008 fail |
| tilt-quad | 10 / 1 / 1 / 9 → 10 / 1 / 1 / 9 | none | SKY3-008 warn, SKY3-009a fail |

Design findings. These are results, and nothing was tuned to recover them.
- **quadplane, SKY3-009a (static T/W ≥ 1.8 at the field temperature with pack sag):**
  - static T/W 1.81 → 1.79; moment-balanced 1.80 → 1.77.
  - Cause: the MN501-S KV360 resistance (−0.029 in T/W).
  - Its margin over the requirement was 0.015 before the change.
- **tailsitter-quad, SKY3-009a:** still passes at 1.804, with a margin of 0.004.
- **tiltwing-tandem, SKY3-008 (cold policy):**
  - −10 °C pre-warmed endurance 45.4 → 44.7 min, below 45, so fail (cold-soaked 43.7 → 42.9 min).
  - Cause: the fully turbulent pod (+4.9 W cruise) without an e credit.
- **Already failing before the change:** Osprey SKY3-008 fail, tilt-tri SKY3-008 + SKY3-009a fail, tilt-quad SKY3-009a fail. Their values moved by ≤ 0.6 min.

Calm `transition-test` flight (all seven presets, seed 0, 30 s cruise):

| Preset | Finished / status (old → new) | Mission energy flown (Wh) | Steady hover P (W) | Steady cruise P (W) | Touchdown v_z (m/s) | Max n_z |
|---|---|---|---|---|---|---|
| tilt-2p2 | yes ok → yes ok | 22.03 → 22.29 | 1101 → 1113 | 218.8 → 222.0 | 0.60 → 0.61 | 1.38 → 1.38 |
| osprey | yes ok → yes ok | 28.66 → 28.67 | 1380 → 1380 | 290.5 → 292.7 | 0.45 → 0.46 | 1.30 → 1.30 |
| quadplane | yes ok → yes ok | 21.39 → 21.57 | 1050 → 1059 | 224.4 → 227.0 | 0.60 → 0.60 | 1.37 → 1.41 |
| tilt-tri | yes ok → yes ok | 23.84 → 23.86 | 1173 → 1173 | 269.0 → 271.8 | 0.62 → 0.62 | 1.36 → 1.36 |
| tailsitter-quad | yes ok → yes ok | 19.56 → 19.77 | 972 → 983 | 237.1 → 238.9 | 0.59 → 0.59 | 1.63 → 1.64 |
| tiltwing-tandem | yes ok → yes ok | 26.80 → 26.70 | 1133 → 1133 | 299.1 → 303.9 | 0.62 → 0.64 | 1.61 → 1.60 |
| tilt-quad | yes ok → yes ok | 25.78 → 25.80 | 1268 → 1268 | 244.5 → 246.7 | 0.60 → 0.61 | 1.34 → 1.34 |

The flown steady powers move as the trimmed ones do:
- flown cruise +1.8 to +4.8 W against trimmed +1.8 to +4.9 W;
- flown hover +9 to +12 W on the MN501-S designs.

## 9. Tests

- **Full suite** (`node --test --test-concurrency=2 tests/**/*.test.js`) after the value changes: 555 tests, 549 pass, 6 fail.
  - **Caused by this change, test fixed:**
    - `tests/control-cruise.test.js` "partial-conversion cruise … Osprey at 60°": 222.6 → 226.7 W, above the 195–225 W band.
    - Explained entirely by the parameter set: turbulent body C_f +6.5 W, Oswald e 0.82 → 0.87 −2.4 W at this 17 m/s partial-conversion point. Each was measured alone on the same code.
    - Fix: the band moved +5 W to 200–230 W and the title now reads "≈ 225 W instead of ≈ 295 W".
  - **Not caused by this change** (each reproduced with the old parameter values on the same working tree):
    - `tests/aero.test.js` #15 and #25 (downwash) and `tests/unsteady-aero.test.js` "downwash lag": fail identically with the old values. They come from the in-progress `src/physics/aero.js` change.
    - `tests/analysis.test.js` "P(V) … continuous" (tailsitter jump at 12→13 m/s):
      - with the old values on the working tree the 13 m/s point is already 251 W (723 → 251 W jump, still failing);
      - on HEAD the jump is 723 → 704 W;
      - so it comes from the in-progress trim/performance change.
    - `validate.js` seed-0 golden spot check: fails on HEAD as well (pre-existing; needs a golden regeneration).
- **After the fix and the `motor.I0` re-centring:** `tests/control-cruise.test.js` and `tests/uncertainty.test.js` pass 20/20. The uncertainty tests cover:
  - plan dimension scopes;
  - zero perturbation reproducing `tradestudy.evaluatePreset`;
  - the drag budget closing;
  - the extra-hover operations entry, which passes `extraHoverS` explicitly and is unaffected by `sampled: false`.
- `docs/PARAMETER_REGISTRY.md` regenerated (`node scripts/uncertainty-study.js --registry-only`): 42 entries, 81 dimensions (20 shared, 34 design, 27 component).

## 10. Follow-ups

**Generated documents that still show the old values** (owners regenerate them):

> **Status 2026-12-25:** all four items below are done. DRAG_BUDGET.md shows the fuselage at 0.00370 m²; verification/lifting-line.md shows e (model) 0.87 / 0.91; the uncertainty-study outputs use 81 dimensions; the PHYSICS.md motor table shows 0.063 / 0.045 Ω.

- `docs/DRAG_BUDGET.md` (`scripts/drag-budget.js`): fuselage 0.0025 → 0.0037 m².
- `docs/verification/lifting-line.md`: the "e (model)" column still shows 0.80 / 0.82 / 0.78. Its recommendation is now applied.
- The uncertainty-study outputs under `docs/uncertainty/`: 82 → 81 dimensions, with the old registry.
- `docs/PHYSICS.md` motor table (MN501-S KV300 0.045 Ω, KV360 0.031 Ω): now 0.063 / 0.045 Ω (review §11.2).

**Design specification needed (review §11.3):** the landing gear of the tilt-2p2 and the quadplane must be specified as faired (≈ 0.0025 m², e.g. streamlined struts or short skids). Bare round legs reverse the tailsitter energy comparison.
*Status 2026-12-25: open (a team decision). The condition is carried in [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) §1.4, but the gear itself is still not specified.*

**Bench items that would replace judgement with data** (audit §6):
- 4-wire R_m and the I_0(ω) curve of the MN501-S KV300/KV360 and MN505-S KV320 (the listings conflict; the final values 63 / 45 / 38 mΩ rest on the per-variant tables, §11.2);
- a pack weighing (overhead) and a pack DCR temperature sweep;
- a BOM weighing (structure, avionics, wiring, tilt hardware);
- a glide-polar or tunnel measurement of e and of the pod, nacelle, stopped/indexed-prop and gear drag. These drag items decide the tilt-2p2 vs quadplane energy ranking (§7).

**Tiltwing e:** the tandem tiltwing's e has no applicable check. A two-wing lifting-line calibration would close it.
*Status 2026-12-25: open; both tiltwing wings still use e = 0.80.*

## 11. Review (adversarial review of D-G2)

**Scope.** Every decision of §1–§6 was challenged:
- the cited sources were re-checked (web search; direct page fetches were blocked in this environment as well, so listings are cited from search-result text, and where search summaries disagreed only values that two or more results agree on are used);
- the rule was checked against every preset that has the item (grep of `presets.js`);
- every re-centred registry range was recomputed by hand from the HEAD registry;
- the parameter-set sensitivity was recomputed with an independent script (own parameter edits, own median arithmetic, own restoration of the transitional skin friction for the old bodies; only `uncertainty.evaluateModel`, the shared quick-path evaluator, is common), §11.4.

### 11.1 Verdict per decision

| Decision | Challenge | Verdict |
|---|---|---|
| Oswald e 0.87 (main wing, Osprey) / 0.91 (tailsitter); tiltwing 0.80 | (a) Is e_cal circular in the model's own e? (b) Does the viscous term double count? (c) Is 0.80 really Raymer's whole-aircraft correlation? (d) Same rounding and same presets? | **Holds.** (a) e_cal does not depend on the e setting: 0.8731 with e = 0.80 and 0.8731 with e = 0.87 (tilt-2p2); tailsitter 0.9136 / 0.9145. (b) The strip model's c_d0 is constant, so its e must carry the viscous lift-dependent drag. For cambered low-Re sections whose c_d0 is quoted in the drag bucket near the cruise c_l, K_v = 0.38 if anything double counts part of it, which would push e up: the adopted value is not optimistic. (c) Raymer's straight-wing correlation e = 1.78(1 − 0.045 A^0.68) − 0.64 gives 0.784 at A = 8.95 (recomputed), a fit to whole aircraft, as stated. (d) Both wings are rounded down to two decimals (0.873 → 0.87, 0.914 → 0.91). Applied to all four WING_MAIN presets and the Osprey; the tiltwing exclusion is stated and only costs the tiltwing. Registry triangles re-derived; the tailsitter median is 0.913 (§4.1 printed 0.912: corrected). |
| Fully turbulent body skin friction | Does Raymer say it, and does it apply at Re_L ≈ 10⁶ and to this build quality? | **Holds, caveat recorded.** Raymer §12.5.3 says what is quoted (search text of the book and of OpenVSP's parasite-drag page: most aircraft have virtually no laminar flow on the fuselage; a carefully built composite airframe such as the GP180 keeps about 20–35 %); Scholz ch. 13 says the same. The statement is made for full-scale Reynolds numbers; at Re_L ≈ 0.9–1.2·10⁶ a smooth, faired pod could hold a longer laminar run. For a 3-D-printed or hand-laid pod the admissible roughness at 17 m/s is about 0.1 mm (Re_k ≈ 120), the size of print layer lines and hatch steps, so early transition is the likely state. The registry's lower end (×0.6, 0.0022 m²) still spans the old transitional value (0.0025 m²). One constant acts on every body; the ×1.49 / ×1.70 ratios are reproduced (the tailsitter pod is shorter, Re_L 8.9·10⁵, so the transitional formula had given it more laminar run). |
| MN501-S R_m ∝ Kv⁻² from KV240 85 mΩ (KV300 54.4, KV360 37.8 mΩ) | Do the listings say this? Which listings agree with each other? | **Changed** → KV300 **63 mΩ**, KV360 **45 mΩ** (§11.2). |
| MN505-S 38 mΩ, AT3520 31 mΩ, U8 II 48 mΩ kept | Same rule | **Holds.** MN505-S KV320 listings: 38 mΩ (DrUAV and a second reseller) and 28 mΩ (T-Motor store, LigPower). KV260 58 mΩ × (260/320)² = 38.3 agrees with 38, not with 28. Only secondary presets use it. |
| Battery overhead 0.10 kept | Does the vendor listing say 1834 g? | **Holds.** Fioparts' Molicel P45B 6S pack page lists the 6S4P (24 cells, 18 Ah) at ≈ 1834 g; the P45B data sheet gives 70 g maximum per cell. |
| CG re-balance (battery only, back to the previous static margin) | One rule for all? Anything re-sized? | **Holds.** Static margins recomputed: 15.31 / 13.95 / 7.18 % (old 15.30 / 13.95 / 7.18). The presets diff changes only e, R_m, battery x (and the gap-fixing work's tilt limits); no wing, prop, motor or pack is re-sized. R_m does not move the neutral point, so the review's change needs no re-balance (static margin unchanged to 0.0001 pt). |
| Registry re-centring (30 entries) | Recompute every range | **Holds.** All reproduced from the HEAD registry: uniform same width, log-uniform same log width, triangular shifted to median = builder value. Two notes: (1) `rotor.stoppedIndexing` Tri(0.294, 0.694, 2.194) puts its lower end below the research guide's indexed value (≈ 0.6×) but above the strip model's own limit for blades parked streamwise (cross-flow principle: only skin friction, ≈ 0.2–0.3×), so it is not unphysical. (2) `drag.gear`'s upper end (0.004 m²) is below the bare round-leg estimate its own justification quotes (0.005 m²), a consequence of the same-width rule (§11.3). |
| Old-registry median of the tailsitter e | Arithmetic | **Text corrected.** Tri(0.780, 0.914, 0.944) has median 0.884, not 0.906 (§4.1). The computed old-median results always used the correct value (reproduced in §11.4). |
| Parameter-set sensitivity table | Independent recomputation | **Reproduced.** All six rows of the engineer's table match to the printed digit, every metric (one rounding tie: tailsitter old-medians 221.25 Wh). |
| "The tailsitter's deficit holds up" (§7) | Is there a plausible, unassessed design choice in the tailsitter's favour that exceeds the deficit? | **Conditional.** It holds against the registry's declined shifts, not against the landing-gear specification (§11.3). §7 rewritten. |
| `wing.clmax` kept for the tailsitter although the same F14 check gives 0.927 vs builder 0.90 | Asymmetric use of the F14 calibration? | **Holds.** The 3 % difference is inside the ±8 % 2-D c_l,max uncertainty at Re ≈ 3·10⁵, the F14 report recommends no change, and the lead decision adopts only e. It would lower the tailsitter's V_s by ≈ 1.5 %; noted, not adopted. |

### 11.2 MN501-S winding resistance: changed

**Evidence** (web-search result text; listing pages could not be fetched):
- Electric Wingman's MN501-S page gives a per-variant table: KV240 85 mΩ, KV300 63 mΩ, KV360 45 mΩ. Found in two independent searches (one without the numbers in the query), and by the parameter engineer.
- KV300 63 mΩ also appears on the Aerokart (300KV), HeliEngadin and UpgradeRC listings.
- The T-Motor store shows 45 mΩ on its KV300 page. The parameter engineer found the same 45 mΩ on its KV360 page, which cannot be right for two windings of one stator; search summaries disagree on what the KV360 store page shows.
- KV240 85 mΩ: T-Motor store KV240 page and Electric Wingman.

**The test that refutes the anchor.** Apply the engineer's own physics rule (same stator: R ∝ Kv⁻²) to the listings:
- The two windings that fly agree with each other: 63 × (300/360)² = 43.8 mΩ against 45 listed (3 %).
- KV240 85 mΩ agrees with neither: the pair predicts ≈ 100 mΩ for KV240, and 85 mΩ scaled gives 54.4 / 37.8 mΩ, 16–19 % below both listings.
- Anchoring on the unused KV240 winding therefore replaced two mutually consistent listings of the motors that fly with values that match no listing. The only datum that conflicts with the table, the store's 45 mΩ on the KV300 page, is explained by a duplicated page.

**Rule** (one rule for every motor family, written into the `MOTORS` comment in `presets.js`): each winding takes its own listed value where two listed windings of the same stator agree under R ∝ Kv⁻² within 10 %; a listing that agrees with no other winding is treated as a copy error.
- MN501-S: KV300 63 mΩ, KV360 45 mΩ.
- MN505-S: KV320 38 mΩ (unchanged).
- Registry `motor.Rm`: U[0.825, 1.175] (same width), now on the listed values. It spans the Kv⁻²-from-KV240 alternative (0.86× / 0.84×), not the duplicated-page reading (KV360 31 mΩ). Bench item unchanged: 4-wire R_m.

**Effect** (on the parameter engineer's set, same code, quick path):

| Design | Δ cruise P (W) | Δ hover P (W) | Δ mission E (Wh) | Δ endurance (min) | Δ static T/W | Δ moment-balanced T/W |
|---|---|---|---|---|---|---|
| tilt-2p2 | +1.0 | +13.2 | +1.01 | −0.52 | −0.036 | −0.025 |
| quadplane | 0.0 | +10.3 | +0.18 | −0.16 | −0.030 | −0.029 |
| tailsitter-quad | +1.2 | +10.4 | +1.08 | −0.49 | −0.033 | −0.026 |

Old builder nominal → final, all D-G2 items together: tilt-2p2 hover +25.6 W, static T/W −0.072; quadplane +20.0 W, −0.059; tailsitter +21.8 W, −0.071.

**Requirements** (`checkRequirements` with the calm `transition-test` flight, current code, engineer's set → final):
- **tailsitter-quad SKY3-009a warn → fail:** take-off T/W 1.80 → 1.77, below 1.8 (landing state 1.71 → 1.68, moment-balanced 1.64 → 1.61).
- tilt-2p2 SKY3-009a stays warn: take-off 1.87 → 1.83 (≥ 1.8); landing state 1.78 → 1.75 (< 1.8).
- quadplane SKY3-009a stays fail: take-off 1.79 → 1.76.
- SKY3-008 stays warn for all three; −10 °C cold-soaked endurance −0.2 to −0.5 min.
- Counts (pass / warn / fail / n.a.): tilt-2p2 10/2/0/9 (unchanged), quadplane 10/1/1/9 (unchanged), tailsitter-quad 10/2/0/9 → 10/1/1/9. The other four presets do not use MN501-S motors; their current status: osprey 10/1/1/9, tilt-tri 10/0/2/9, tiltwing-tandem 9/2/1/9, tilt-quad 10/1/1/9.

**Calm `transition-test` flights** (seed 0, 30 s cruise), engineer's set → final: all three status ok.

| Design | Mission energy flown (Wh) | Steady hover P (W) | Steady cruise P (W) | Touchdown v_z (m/s) | Max n_z |
|---|---|---|---|---|---|
| tilt-2p2 | 22.29 → 22.55 | 1113 → 1126 | 222.1 → 223.1 | 0.60 → 0.60 | 1.38 → 1.35 |
| quadplane | 21.57 → 21.74 | 1059 → 1069 | 227.0 → 227.0 | 0.60 → 0.60 | 1.41 → 1.39 |
| tailsitter-quad | 19.77 → 19.97 | 983 → 992 | 238.9 → 240.1 | 0.59 → 0.60 | 1.64 → 1.65 |

### 11.3 Landing-gear drag: a design condition, not a value change

**What the builder value is.** The default skid gear of the tilt-2p2 and the quadplane (0.0025 m²) is a drag budget: research 05 §2.2 gives 0.0040 m² for gear + antennas + payload window + cooling, and the builder carries 0.0025 + 0.0015 m². It is not an estimate of a specified gear: the gear geometry is not specified. The builder's own 3-D geometry draws four Ø12 mm legs 0.23 m long (boom to ground); unfaired, as cross-flow cylinders (C_D ≈ 1.1 at Re_d ≈ 1.4·10⁴, Hoerner), they would be 0.0121 m², 4.9× the budget. The tailsitter lands on its fin-tip pads (0.0005 m²); its fins are modelled surfaces.

**Why it is not changed.** Under the D-G2 rule (judgement → builder value stays, same width) the value and the registry width stay. The value is a design choice, and the review must not widen a judgement range on its own.

**Its leverage on the comparison** (final set, quick path; tailsitter unchanged):

| Default skid-gear CdA | tilt-2p2 (Wh) | quadplane (Wh) | tailsitter (Wh) | Energy ranking |
|---|---|---|---|---|
| 0.0025 m² (budget; best estimate) | 188.0 | 190.2 | 196.7 | tilt-2p2 > quadplane (+1.2 %) > tailsitter (+4.7 %) |
| 0.0050 m² (four bare Ø10 mm legs, 0.11 m) | 195.9 | 199.8 | 196.7 | tilt-2p2 > tailsitter (+0.4 %) > quadplane (+2.0 %) |
| 0.0121 m² (the drawn legs, unfaired) | 219.2 | 228.3 | 196.7 | tailsitter > tilt-2p2 (+11.4 %) > quadplane (+16.0 %) |

- Break-even (linear in CdA, checked at the third point): tilt-2p2 = tailsitter at 0.0053 m² (2.1× the budget); quadplane = tailsitter at 0.0042 m² (1.7×), just above the registry's upper end (0.004 m²).
- The tilt-2p2 vs quadplane order does not depend on it (same gear).
- **Consequence:** the energy and endurance verdicts against the tailsitter hold only if the gear of the tilt-2p2 and the quadplane is faired or otherwise kept at ≈ 0.0025 m² (streamlined struts with C_D ≈ 0.2 on the frontal area, or short skids). This has to be a stated design requirement, and the comparison report must carry the condition. The `drag.gear` registry justification now says so.
- **For the lead:** the same-width rule moved the registry's upper end below bare round legs. Widening it is a lead decision.

### 11.4 Independent recomputation

Script: an independent scratch script written for the review, with its own output files. Neither is kept in the repository; the table below is the record.

| Row | Engineer (§7 before the review) | Review script |
|---|---|---|
| Old builder nominal, mission E (Wh) | 184.3 / 187.9 / 194.1 | 184.33 / 187.88 / 194.14 |
| Engineer's best estimate | 187.0 / 190.0 / 195.7 | 186.97 / 190.00 / 195.67 |
| All old-registry medians (no extra hover) | 217.9 / 230.0 / 221.2 | 217.94 / 230.02 / 221.25 |
| All old-registry medians (+30 s) | 228.3 / 239.8 / 230.2 | 228.33 / 239.80 / 230.17 |
| All new-registry medians | 187.1 / 190.2 / 195.6 | 187.07 / 190.21 / 195.56 |
| New-registry medians + 30 s | 196.3 / 199.0 / 203.6 | 196.28 / 198.95 / 203.64 |

Cruise and hover power, MTOW, static and moment-balanced T/W, V_s, endurance and static margin match as well. The final rows are in §7.

### 11.5 Tests run by the review

- Full suite after the R_m change (`node --test --test-concurrency=2 "tests/**/*.test.js"`): 578 tests, 577 pass, 1 fail. The failure is `validate.js seed-0 spot check … reproduces docs/validation/mission-matrix.json exactly` (#232), the golden test that the gap-fixing work already reported failing until the lead regenerates the matrix.
- `tests/uncertainty.test.js` after the registry text changes: 16/16 pass.
- `node scripts/uncertainty-study.js --registry-only`: `docs/PARAMETER_REGISTRY.md` regenerated (42 entries, 81 dimensions).
