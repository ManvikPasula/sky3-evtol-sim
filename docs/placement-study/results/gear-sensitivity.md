# Gear-CdA sensitivity of the placement verdicts (steady state, no flights)

Generated 2026-12-24T23:01:10.469Z by `nice -n 10 node scripts/placement-gear-sensitivity.js` (no verdicts file: trim Δ used for the flown metrics, provisional); uncertainty `docs/placement-study/campaign/uncertainty.json`.

**What the 0.0025 m² is.** The builder's default skid-gear drag area (0.0025 m² axial; [0.0025, 0.002, 0.001] m² body x / y / z) is a **faired-leg budget**. The legs as drawn are about 0.0121 m² unfaired; four bare 10 mm legs are about 0.005 m². Every placement design carries the same legs (low-boom adds a +0.0006 m² saddle stand-in, swap-pusher moves the rear legs aft, wingtip-tilt carries its front legs on the extended rear booms, collective-shaft's fairing is a separate cross-shaft body), so the gear drag largely cancels in the paired Δ; a larger common drag only dilutes each percentage. The uncertainty study already varies the gear drag ×0.4…×1.6 as one component draw shared by all designs (`drag.gear`, key "default skids").

Method: `trimDesignMetrics` (the campaign's own P0 trim: quick `evaluatePreset`, calm 15 °C, trim kind design) with `gear.CdA` set as a model form, for the reference and every variant at A = model value (faired legs, 0.0025 m²); B = four bare 10 mm legs (0.005 m², all axes ×2); C = drawn legs unfaired (0.0121 m², all axes ×4.84). The legs part scales; the low-boom saddle increment is kept. A verdict class is re-decided with the §4.4 energy rule (`decideEnergyClass` of scripts/placement-verdicts.js) after shifting Δ, the paired 90 % interval and the nominal Δ by the level's Δ shift.

Hover power does not depend on the gear drag in this model (the gear body has no hover-download term; every hover shift is exactly 0), so only cruise power, Wh/km, mission energy and endurance move. The paired study's `drag.gear` draw (×0.4…×1.6, shared by all designs) already spans part of this range around level A.

## Trimmed values per level

| design | gear CdA x (A / B / C) m² | hover W A | cruise W A | mission Wh A | endurance min A | hover W B | cruise W B | mission Wh B | endurance min B | hover W C | cruise W C | mission Wh C | endurance min C |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ref | 0.0025 / 0.0050 / 0.0121 | 1149.7 | 222.2 | 188.3 | 65.34 | 1149.7 | 232.7 | 196.3 | 62.33 | 1149.7 | 263.5 | 219.4 | 54.95 |
| wingtip-tilt | 0.0025 / 0.0050 / 0.0121 | 1234.6 | 228.6 | 194.8 | 62.11 | 1234.6 | 239.2 | 202.7 | 59.32 | 1234.6 | 269.8 | 225.7 | 52.49 |
| wide-booms | 0.0025 / 0.0050 / 0.0121 | 1157.6 | 222.4 | 188.6 | 65.15 | 1157.6 | 233.0 | 196.6 | 62.15 | 1157.6 | 263.6 | 219.6 | 54.81 |
| long-front-arm | 0.0025 / 0.0050 / 0.0121 | 1155.0 | 222.8 | 188.9 | 65.06 | 1155.0 | 233.4 | 196.9 | 62.07 | 1155.0 | 264.0 | 219.9 | 54.75 |
| short-pods | 0.0025 / 0.0050 / 0.0121 | 1089.1 | 225.4 | 189.7 | 65.35 | 1089.1 | 235.8 | 197.5 | 62.44 | 1089.1 | 265.9 | 220.1 | 55.26 |
| underslung-lift | 0.0025 / 0.0050 / 0.0121 | 1138.0 | 222.2 | 188.2 | 65.50 | 1138.0 | 232.8 | 196.2 | 62.48 | 1138.0 | 263.6 | 219.2 | 55.08 |
| canted-lift | 0.0025 / 0.0050 / 0.0121 | 1162.7 | 222.2 | 188.6 | 65.13 | 1162.7 | 232.7 | 196.5 | 62.12 | 1162.7 | 263.5 | 219.6 | 54.77 |
| low-boom | 0.0031 / 0.0056 / 0.0127 | 1171.2 | 225.9 | 191.6 | 63.88 | 1171.2 | 236.6 | 199.6 | 60.96 | 1171.2 | 267.3 | 222.7 | 53.84 |
| swap-pusher | 0.0025 / 0.0050 / 0.0121 | 1102.3 | 218.1 | 184.3 | 67.41 | 1102.3 | 228.5 | 192.1 | 64.30 | 1102.3 | 258.8 | 214.8 | 56.66 |
| tailboom-bars | 0.0025 / 0.0050 / 0.0121 | 1141.0 | 222.4 | 188.4 | 65.42 | 1141.0 | 233.0 | 196.3 | 62.40 | 1141.0 | 263.7 | 219.4 | 55.01 |
| collective-shaft | 0.0025 / 0.0050 / 0.0121 | 1261.1 | 231.7 | 197.6 | 60.86 | 1261.1 | 242.5 | 205.7 | 58.11 | 1261.1 | 273.4 | 228.9 | 51.44 |

## Δ to the reference per level and the shift from level A

| variant | metric | Δ A | Δ B | Δ C | shift B pt | shift C pt |
|---|---|---|---|---|---|---|
| wingtip-tilt | hover | +7.39 % | +7.39 % | +7.39 % | 0.000 | 0.000 |
| wingtip-tilt | whkm | +2.92 % | +2.79 % | +2.42 % | -0.127 | -0.499 |
| wingtip-tilt | mission | +3.41 % | +3.28 % | +2.89 % | -0.131 | -0.518 |
| wingtip-tilt | endurance | -4.94 % | -4.83 % | -4.48 % | 0.116 | 0.463 |
| wide-booms | hover | +0.69 % | +0.69 % | +0.69 % | 0.000 | 0.000 |
| wide-booms | whkm | +0.10 % | +0.09 % | +0.06 % | -0.010 | -0.039 |
| wide-booms | mission | +0.16 % | +0.15 % | +0.11 % | -0.010 | -0.046 |
| wide-booms | endurance | -0.29 % | -0.28 % | -0.25 % | 0.009 | 0.043 |
| long-front-arm | hover | +0.47 % | +0.47 % | +0.47 % | 0.000 | 0.000 |
| long-front-arm | whkm | +0.28 % | +0.26 % | +0.21 % | -0.020 | -0.075 |
| long-front-arm | mission | +0.31 % | +0.29 % | +0.24 % | -0.016 | -0.068 |
| long-front-arm | endurance | -0.43 % | -0.41 % | -0.35 % | 0.018 | 0.072 |
| short-pods | hover | -5.27 % | -5.27 % | -5.27 % | 0.000 | 0.000 |
| short-pods | whkm | +1.48 % | +1.30 % | +0.91 % | -0.174 | -0.565 |
| short-pods | mission | +0.73 % | +0.61 % | +0.32 % | -0.123 | -0.408 |
| short-pods | endurance | +0.01 % | +0.18 % | +0.58 % | 0.172 | 0.569 |
| underslung-lift | hover | -1.02 % | -1.02 % | -1.02 % | 0.000 | 0.000 |
| underslung-lift | whkm | +0.04 % | +0.04 % | +0.04 % | -0.000 | -0.001 |
| underslung-lift | mission | -0.07 % | -0.06 % | -0.05 % | 0.005 | 0.014 |
| underslung-lift | endurance | +0.25 % | +0.25 % | +0.25 % | -0.001 | 0.001 |
| canted-lift | hover | +1.13 % | +1.13 % | +1.13 % | 0.000 | 0.000 |
| canted-lift | whkm | +0.00 % | +0.00 % | +0.00 % | -0.000 | -0.000 |
| canted-lift | mission | +0.13 % | +0.12 % | +0.11 % | -0.004 | -0.018 |
| canted-lift | endurance | -0.33 % | -0.33 % | -0.33 % | -0.001 | 0.000 |
| low-boom | hover | +1.87 % | +1.87 % | +1.87 % | 0.000 | 0.000 |
| low-boom | whkm | +1.70 % | +1.64 % | +1.47 % | -0.055 | -0.225 |
| low-boom | mission | +1.72 % | +1.68 % | +1.52 % | -0.048 | -0.204 |
| low-boom | endurance | -2.24 % | -2.19 % | -2.02 % | 0.051 | 0.213 |
| swap-pusher | hover | -4.12 % | -4.12 % | -4.12 % | 0.000 | 0.000 |
| swap-pusher | whkm | -1.83 % | -1.83 % | -1.78 % | 0.005 | 0.057 |
| swap-pusher | mission | -2.14 % | -2.13 % | -2.06 % | 0.012 | 0.084 |
| swap-pusher | endurance | +3.16 % | +3.16 % | +3.11 % | 0.000 | -0.045 |
| tailboom-bars | hover | -0.76 % | -0.76 % | -0.76 % | 0.000 | 0.000 |
| tailboom-bars | whkm | +0.10 % | +0.10 % | +0.09 % | -0.002 | -0.010 |
| tailboom-bars | mission | +0.01 % | +0.01 % | +0.01 % | 0.004 | 0.007 |
| tailboom-bars | endurance | +0.12 % | +0.12 % | +0.12 % | 0.000 | 0.008 |
| collective-shaft | hover | +9.70 % | +9.70 % | +9.70 % | 0.000 | 0.000 |
| collective-shaft | whkm | +4.31 % | +4.19 % | +3.78 % | -0.120 | -0.534 |
| collective-shaft | mission | +4.90 % | +4.77 % | +4.34 % | -0.129 | -0.562 |
| collective-shaft | endurance | -6.86 % | -6.76 % | -6.39 % | 0.105 | 0.474 |

## §4.4 class at each level (Δ basis, interval and nominal shifted by the level's shift)

| variant | metric | Δ basis | Δ at A | 90 % interval at A | nominal at A | class A | class B | class C | changes at | floor-first reading: changes at |
|---|---|---|---|---|---|---|---|---|---|---|
| wingtip-tilt | hover | trim Δ (the verdict basis) | +7.39 % | [+5.98 %, +10.17 %] | +7.39 % | worse | worse | worse | none | none |
| wingtip-tilt | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +2.92 % | [+0.05 %, +9.51 %] | +2.92 % | small worse | tie (re-evaluated tail: small worse) | tie (re-evaluated tail: tie) | B (not after the tail check), C (confirmed by the tail check) | B, C |
| wingtip-tilt | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +3.41 % | [+0.74 %, +9.51 %] | +3.41 % | worse | worse | small worse (re-evaluated tail: small worse) | C (confirmed by the tail check) | C |
| wingtip-tilt | endurance | trim Δ (the verdict basis) | -4.94 % | [-11.62 %, -2.02 %] | -4.94 % | worse | worse | worse | none | none |
| wide-booms | hover | trim Δ (the verdict basis) | +0.69 % | [+0.48 %, +0.90 %] | +0.69 % | tie | tie | tie | none | none |
| wide-booms | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.10 % | [-0.02 %, +0.20 %] | +0.10 % | tie | tie | tie | none | none |
| wide-booms | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.16 % | [+0.04 %, +0.27 %] | +0.16 % | tie | tie | tie | none | none |
| wide-booms | endurance | trim Δ (the verdict basis) | -0.29 % | [-0.46 %, -0.14 %] | -0.29 % | tie | tie | tie | none | none |
| long-front-arm | hover | trim Δ (the verdict basis) | +0.47 % | [+0.05 %, +0.88 %] | +0.47 % | tie | tie | tie | none | none |
| long-front-arm | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.28 % | [+0.16 %, +0.41 %] | +0.28 % | tie | tie | tie | none | none |
| long-front-arm | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.31 % | [+0.18 %, +0.43 %] | +0.31 % | tie | tie | tie | none | none |
| long-front-arm | endurance | trim Δ (the verdict basis) | -0.43 % | [-0.63 %, -0.24 %] | -0.43 % | tie | tie | tie | none | none |
| short-pods | hover | trim Δ (the verdict basis) | -5.27 % | [-8.21 %, -2.33 %] | -5.27 % | better | better | better | none | none |
| short-pods | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +1.48 % | [-5.34 %, +7.98 %] | +1.48 % | tie | tie | tie | none | none |
| short-pods | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.73 % | [-5.26 %, +6.39 %] | +0.73 % | tie | tie | tie | none | none |
| short-pods | endurance | trim Δ (the verdict basis) | +0.01 % | [-6.24 %, +7.37 %] | +0.01 % | tie | tie | tie | none | none |
| underslung-lift | hover | trim Δ (the verdict basis) | -1.02 % | [-1.56 %, -0.61 %] | -1.02 % | small better | small better | small better | none | none |
| underslung-lift | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.04 % | [+0.02 %, +0.06 %] | +0.04 % | tie | tie | tie | none | none |
| underslung-lift | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | -0.07 % | [-0.13 %, -0.01 %] | -0.07 % | tie | tie | tie | none | none |
| underslung-lift | endurance | trim Δ (the verdict basis) | +0.25 % | [+0.12 %, +0.43 %] | +0.25 % | tie | tie | tie | none | none |
| canted-lift | hover | trim Δ (the verdict basis) | +1.13 % | [+0.92 %, +1.37 %] | +1.13 % | small worse | small worse | small worse | none | none |
| canted-lift | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.00 % | [+0.00 %, +0.00 %] | +0.00 % | tie | tie | tie | none | none |
| canted-lift | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.13 % | [+0.10 %, +0.16 %] | +0.13 % | tie | tie | tie | none | none |
| canted-lift | endurance | trim Δ (the verdict basis) | -0.33 % | [-0.45 %, -0.25 %] | -0.33 % | tie | tie | tie | none | none |
| low-boom | hover | trim Δ (the verdict basis) | +1.87 % | [+1.58 %, +2.33 %] | +1.87 % | small worse | small worse | small worse | none | none |
| low-boom | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +1.70 % | [+1.03 %, +3.44 %] | +1.70 % | small worse | small worse | small worse | none | none |
| low-boom | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +1.72 % | [+1.12 %, +3.29 %] | +1.72 % | small worse | small worse | small worse | none | none |
| low-boom | endurance | trim Δ (the verdict basis) | -2.24 % | [-3.93 %, -1.57 %] | -2.24 % | small worse | small worse | small worse | none | none |
| swap-pusher | hover | trim Δ (the verdict basis) | -4.12 % | [-5.07 %, -2.93 %] | -4.12 % | better | better | better | none | none |
| swap-pusher | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | -1.83 % | [-1.55 %, +2.72 %] | -1.83 % | tie | tie | tie | none | none |
| swap-pusher | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | -2.14 % | [-1.91 %, +1.95 %] | -2.14 % | tie | tie | tie | none | none |
| swap-pusher | endurance | trim Δ (the verdict basis) | +3.16 % | [-1.56 %, +3.00 %] | +3.16 % | tie | tie | tie | none | none |
| tailboom-bars | hover | trim Δ (the verdict basis) | -0.76 % | [-1.29 %, -0.09 %] | -0.76 % | tie | tie | tie | none | none |
| tailboom-bars | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.10 % | [+0.01 %, +0.26 %] | +0.10 % | tie | tie | tie | none | none |
| tailboom-bars | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +0.01 % | [-0.11 %, +0.20 %] | +0.01 % | tie | tie | tie | none | none |
| tailboom-bars | endurance | trim Δ (the verdict basis) | +0.12 % | [-0.19 %, +0.32 %] | +0.12 % | tie | tie | tie | none | none |
| collective-shaft | hover | trim Δ (the verdict basis) | +9.70 % | [+8.07 %, +14.08 %] | +9.70 % | worse | worse | worse | none | none |
| collective-shaft | whkm | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +4.31 % | [+2.96 %, +7.60 %] | +4.31 % | worse | worse | worse | none | none |
| collective-shaft | mission | trim Δ (PROVISIONAL: the verdict uses the flown Δ) | +4.90 % | [+3.58 %, +8.08 %] | +4.90 % | worse | worse | worse | none | none |
| collective-shaft | endurance | trim Δ (the verdict basis) | -6.86 % | [-11.17 %, -5.14 %] | -6.86 % | worse | worse | worse | none | none |

## Tail check of the shifted interval (uncertainty draws re-evaluated at the level)

The class table shifts the whole paired interval by the nominal Δ shift. Where a class changes, the draws that set the interval end nearer zero were re-evaluated for the reference and the variant at that level with the same LHS rows (the 11-design plan rebuilt with every design's gear at the level: the same 65 dimensions), and that end re-derived.

| variant | level | metric | interval end | end at A | end at level (re-evaluated tail) | end at level (shifted) | shift in the tail: mean [min, max] pt | draws re-evaluated |
|---|---|---|---|---|---|---|---|---|
| wingtip-tilt | B | cruisePowerW | lower (5 %) | +0.054 % | +0.013 % | -0.073 % | -0.052 [-0.124, 0.005] | 60 |
| wingtip-tilt | C | cruisePowerW | lower (5 %) | +0.054 % | -0.130 % | -0.445 % | -0.178 [-0.412, 0.030] | 62 |
| wingtip-tilt | C | missionEnergyWh | lower (5 %) | +0.743 % | +0.488 % | +0.225 % | -0.264 [-0.517, -0.056] | 62 |

## Summary

- Largest shift of any Δ: 0.174 pt at level B (0.005 m²), 0.569 pt at level C (0.0121 m²).
- Level B (0.005 m²), shifted-interval approximation: wingtip-tilt whkm small worse → tie. After re-evaluating the decision-relevant tail: no class change.
- Level C (0.0121 m²), shifted-interval approximation: wingtip-tilt whkm small worse → tie; wingtip-tilt mission worse → small worse. After re-evaluating the decision-relevant tail: wingtip-tilt whkm small worse → tie (trim Δ (PROVISIONAL: the verdict uses the flown Δ)); wingtip-tilt mission worse → small worse (trim Δ (PROVISIONAL: the verdict uses the flown Δ)).
- Tail check wingtip-tilt whkm at level B: re-evaluated interval [+0.013 %, +9.387 %] → small worse (shifted-interval approximation: tie).
- Tail check wingtip-tilt whkm at level C: re-evaluated interval [-0.130 %, +9.014 %] → tie (shifted-interval approximation: tie).
- Tail check wingtip-tilt mission at level C: re-evaluated interval [+0.488 %, +8.997 %] → small worse (shifted-interval approximation: small worse).
- Mission-energy and Wh/km classes here use the trim Δ in place of the flown Δ: provisional until re-run with --verdicts on the final campaign verdicts (a re-run only re-reads the trims; no flights).

