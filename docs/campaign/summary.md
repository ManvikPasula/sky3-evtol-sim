# Design-comparison campaign — summary

Designs: tilt-2p2, quadplane, tailsitter (tilt-2p2 = main). Code version tag: `campaign-2-f0467c611aab`. Generated 2026-12-22T11:45:08.239Z.

Decision rules (fixed before any result was looked at, docs/campaign/README.md): pass / success rates — a design wins only if its 95 % Wilson interval does not overlap the runner-up's, else tie; energy / power / endurance / range — win only if better by > 3 %, else tie; continuous robustness (hold error, altitude loss, touchdown speed) — win only if > 25 % better AND the seed spreads [min–max] do not overlap; envelopes — win if ≥ 2 grid steps higher, or 1 step with disjoint Wilson intervals at the runner-up's first failing point.

## Scoreboard (rows won / tied, all groups)

| group | tilt-2p2 | quadplane | tailsitter | decided rows | runs |
|---|---|---|---|---|---|
| G1 Payload (fixed hardware) | 0 / 11 | 0 / 11 | 0 / 0 | 11 | 165/165 |
| G2 Empty-mass growth | 1 / 8 | 0 / 8 | 0 / 1 | 9 | 72/72 |
| G3 Battery pack size | 1 / 5 | 0 / 5 | 0 / 3 | 6 | 30/30 |
| G4 Airframe size | 0 / 14 | 0 / 14 | 0 / 1 | 14 | 102/102 |
| G5 Cruise speed | 2 / 11 | 0 / 4 | 5 / 11 | 18 | 39/39 |
| G6 Mission plans | 0 / 5 | 0 / 5 | 4 / 4 | 11 | 23/23 |
| G7 Temperature and elevation | 0 / 20 | 0 / 18 | 5 / 10 | 25 | 120/120 |
| G8 Wind envelope (transition mission) | 1 / 10 | 0 / 11 | 0 / 7 | 12 | 279/279 |
| G9 Hover position hold in wind and gusts | 0 / 7 | 0 / 7 | 0 / 2 | 7 | 312/312 |
| G10 Turbulence intensity | 0 / 8 | 0 / 8 | 0 / 2 | 8 | 72/72 |
| G11 Model mismatch and sensor quality | 0 / 10 | 0 / 10 | 0 / 8 | 10 | 156/156 |
| G12 Single rotor failure | 0 / 7 | 0 / 7 | 0 / 6 | 7 | 312/312 |
| G13 Battery temperature | 0 / 4 | 0 / 4 | 2 / 0 | 6 | 6/6 |
| **all** | **5 / 120** | **0 / 112** | **16 / 55** | 144 | 1688 |

Wins count rows where one design is decisively better; ties count rows where the design is among the statistically tied best. Rows differ in importance — read the group tables.

## G1 — Payload (fixed hardware)

**Question.** How does each design cope with less or more payload than the 1.5 kg design point, on the same motors, props and pack?

**Method.** trim: quick evaluatePreset (power curve, endurance with sag and temperature, graded static T/W with pack sag, full-throttle cell current, 10 m/s wind hover trim, reference-mission energy with estimated transitions) and checkRequirements; flown: transition-test (30 s cruise), validate.js pass criteria

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| payload 0 kg (trim) | reference-mission energy (Wh) ↓ | 164.4 (margin 73 %, T/W 2.36) | 166.4 (margin 72 %, T/W 2.25) | 175.2 (margin 65 %, T/W 2.35) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 |
| payload 0.5 kg (trim) | reference-mission energy (Wh) ↓ | 170.4 (margin 65 %, T/W 2.18) | 172.9 (margin 63 %, T/W 2.08) | 180.3 (margin 58 %, T/W 2.15) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.5 % than quadplane (rule > 3 %) | 1/1/1 |
| payload 1 kg (trim) | reference-mission energy (Wh) ↓ | 176.9 (margin 57 %, T/W 2.03) | 180.0 (margin 55 %, T/W 1.93) | 186.4 (margin 51 %, T/W 1.98) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.7 % than quadplane (rule > 3 %) | 1/1/1 |
| payload 1.5 kg (trim) | reference-mission energy (Wh) ↓ | 184.0 (margin 49 %, T/W 1.89) | 187.7 (margin 47 %, T/W 1.81) | 193.6 (margin 44 %, T/W 1.84) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.0 % than quadplane (rule > 3 %) | 1/1/1 |
| payload 2 kg (trim) | reference-mission energy (Wh) ↓ | 191.6 (margin 41 %, T/W 1.78) | 196.0 (margin 39 %, T/W 1.70) | 201.9 (margin 36 %, T/W 1.71) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.3 % than quadplane (rule > 3 %) | 1/1/1 |
| payload 2.5 kg (trim) | reference-mission energy (Wh) ↓ | 199.8 (margin 34 %, T/W 1.68) | 204.9 (margin 31 %, T/W 1.60) | 211.3 (margin 28 %, T/W 1.60) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.5 % than quadplane (rule > 3 %) | 1/1/1 |
| payload 3 kg (trim) | reference-mission energy (Wh) ↓ | 208.6 (margin 26 %, T/W 1.58) | 214.5 (margin 24 %, T/W 1.51) | 228.2 (margin 17 %, T/W 1.51) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.8 % than quadplane (rule > 3 %) | 1/1/1 |
| payload 0 kg, transition-test, 4 env × 3 seeds | pass rate (validate.js criteria) ↑ | 12/12 | 12/12 | 0/12 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) | 12/12/12 |
| payload 1.5 kg, transition-test, 4 env × 3 seeds | pass rate (validate.js criteria) ↑ | 12/12 | 12/12 | 5/12 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) | 12/12/12 |
| payload 2.5 kg, transition-test, 4 env × 3 seeds | pass rate (validate.js criteria) ↑ | 12/12 | 12/12 | 6/12 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) | 12/12/12 |
| payload 3 kg, transition-test, 4 env × 3 seeds | pass rate (validate.js criteria) ↑ | 12/12 | 12/12 | 4/12 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) | 12/12/12 |

- payload 0 kg (trim): quadplane: fails SKY3-008, SKY3-009b
- payload 0.5 kg (trim): quadplane: fails SKY3-008, SKY3-009b
- payload 2 kg (trim): tilt-2p2: fails SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- payload 2.5 kg (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-008, SKY3-009a; tailsitter: fails SKY3-008, SKY3-009a
- payload 3 kg (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-008, SKY3-009a; tailsitter: fails SKY3-007, SKY3-008, SKY3-009a

**G1 trim detail (SKY3-017 fails by construction below 1.5 kg and is not listed in the row notes)**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 kg | tilt-2p2 | 6.55 | 801 | 199 | 2.36 | 40.5/45 | 79.0 | 164.4 | 73 | 10.1 | 0.26 | SKY3-017 |
| 0.5 kg | tilt-2p2 | 7.08 | 895 | 205 | 2.18 | 40.5/45 | 75.1 | 170.4 | 65 | 10.6 | 0.22 | SKY3-017 |
| 1 kg | tilt-2p2 | 7.61 | 993 | 211 | 2.03 | 40.5/45 | 71.1 | 176.9 | 57 | 11.1 | 0.18 | SKY3-017 |
| 1.5 kg | tilt-2p2 | 8.14 | 1094 | 218 | 1.89 | 40.5/45 | 67.1 | 184.0 | 49 | 11.3 | 0.14 | — |
| 2 kg | tilt-2p2 | 8.67 | 1199 | 225 | 1.78 ✗ | 40.5/45 | 63.2 | 191.6 | 41 | 11.6 | 0.08 | SKY3-009a |
| 2.5 kg | tilt-2p2 | 9.21 | 1308 | 233 | 1.68 ✗ | 40.5/45 | 59.3 | 199.8 | 34 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | tilt-2p2 | 9.74 | 1420 | 242 | 1.58 ✗ | 40.5/45 | 55.3 | 208.6 | 26 | 12.2 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | quadplane | 6.56 | 767 | 203 | 2.25 | 34.3/45 | 78.4 | 166.4 | 72 | 10.5 | no trim | SKY3-008 SKY3-009b SKY3-017 |
| 0.5 kg | quadplane | 7.10 | 855 | 209 | 2.08 | 34.3/45 | 74.2 | 172.9 | 63 | 10.5 | no trim | SKY3-008 SKY3-009b SKY3-017 |
| 1 kg | quadplane | 7.63 | 945 | 216 | 1.93 | 34.3/45 | 70.1 | 180.0 | 55 | 11.1 | 0.13 | SKY3-017 |
| 1.5 kg | quadplane | 8.16 | 1040 | 224 | 1.81 | 34.3/45 | 66.1 | 187.7 | 47 | 11.6 | 0.10 | — |
| 2 kg | quadplane | 8.69 | 1137 | 233 | 1.70 ✗ | 34.3/45 | 62.1 | 196.0 | 39 | 12.1 | 0.08 | SKY3-009a |
| 2.5 kg | quadplane | 9.22 | 1237 | 242 | 1.60 ✗ | 34.3/45 | 58.2 | 204.9 | 31 | 12.3 | 0.06 | SKY3-008 SKY3-009a |
| 3 kg | quadplane | 9.76 | 1341 | 252 | 1.51 ✗ | 34.3/45 | 54.3 | 214.5 | 24 | 12.6 | 0.03 | SKY3-008 SKY3-009a |
| 0 kg | tailsitter | 5.72 | 678 | 216 | 2.35 | 32.2/45 | 75.0 | 175.2 | 65 | 13.1 | 0.00 | SKY3-017 |
| 0.5 kg | tailsitter | 6.25 | 768 | 220 | 2.15 | 32.2/45 | 71.8 | 180.3 | 58 | 13.2 | 0.00 | SKY3-017 |
| 1 kg | tailsitter | 6.79 | 861 | 226 | 1.98 | 32.2/45 | 68.3 | 186.4 | 51 | 13.1 | 0.00 | SKY3-017 |
| 1.5 kg | tailsitter | 7.32 | 958 | 233 | 1.84 | 32.2/45 | 64.6 | 193.6 | 44 | 12.9 | 0.00 | — |
| 2 kg | tailsitter | 7.85 | 1059 | 242 | 1.71 ✗ | 32.2/45 | 60.8 | 201.9 | 36 | 12.8 | 0.00 | SKY3-009a |
| 2.5 kg | tailsitter | 8.38 | 1163 | 251 | 1.60 ✗ | 32.2/45 | 56.8 | 211.3 | 28 | 12.9 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | tailsitter | 8.91 | 1271 | 271 | 1.51 ✗ | 32.2/45 | 51.2 | 228.2 | 17 | 14.7 | 0.00 | SKY3-007 SKY3-008 SKY3-009a |

**G1 flown passes by environment**

| payload | environment | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|---|
| 0 kg | calm | 3/3 | 3/3 | 0/3 |
| 0 kg | 6.5 m/s head (0°) | 3/3 | 3/3 | 0/3 |
| 0 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 |
| 0 kg | 6.5 m/s tail (180°) | 3/3 | 3/3 | 0/3 |
| 1.5 kg | calm | 3/3 | 3/3 | 3/3 |
| 1.5 kg | 6.5 m/s head (0°) | 3/3 | 3/3 | 1/3 |
| 1.5 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 |
| 1.5 kg | 6.5 m/s tail (180°) | 3/3 | 3/3 | 1/3 |
| 2.5 kg | calm | 3/3 | 3/3 | 3/3 |
| 2.5 kg | 6.5 m/s head (0°) | 3/3 | 3/3 | 2/3 |
| 2.5 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 |
| 2.5 kg | 6.5 m/s tail (180°) | 3/3 | 3/3 | 1/3 |
| 3 kg | calm | 3/3 | 3/3 | 1/3 |
| 3 kg | 6.5 m/s head (0°) | 3/3 | 3/3 | 2/3 |
| 3 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 1/3 |
| 3 kg | 6.5 m/s tail (180°) | 3/3 | 3/3 | 0/3 |

## G2 — Empty-mass growth

**Question.** How sensitive is each design to the airframe coming out heavier than estimated?

**Method.** airframe mass (MTOW − payload − battery) grown by g as a point mass at the nominal CG (builder ballast at the fuselage reference height; wiring/misc fraction grows with it; iterated to hit g exactly); trim metrics as G1; flown transition-test calm + 6.5 m/s from 90°

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| empty mass +0 % (trim) | reference-mission energy (Wh) ↓ | 184.0 (margin 49 %, T/W 1.89) | 187.7 (margin 47 %, T/W 1.81) | 193.6 (margin 44 %, T/W 1.84) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.0 % than quadplane (rule > 3 %) | 1/1/1 |
| empty mass +5 % (trim) | reference-mission energy (Wh) ↓ | 187.2 (margin 46 %, T/W 1.84) | 191.4 (margin 43 %, T/W 1.76) | 196.7 (margin 41 %, T/W 1.79) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.2 % than quadplane (rule > 3 %) | 1/1/1 |
| empty mass +10 % (trim) | reference-mission energy (Wh) ↓ | 190.7 (margin 42 %, T/W 1.79) | 195.3 (margin 40 %, T/W 1.71) | 199.9 (margin 38 %, T/W 1.74) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.4 % than quadplane (rule > 3 %) | 1/1/1 |
| empty mass +15 % (trim) | reference-mission energy (Wh) ↓ | 194.1 (margin 39 %, T/W 1.74) | 199.3 (margin 36 %, T/W 1.66) | 203.2 (margin 35 %, T/W 1.70) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.7 % than quadplane (rule > 3 %) | 1/1/1 |
| empty mass +20 % (trim) | reference-mission energy (Wh) ↓ | 197.7 (margin 36 %, T/W 1.70) | 203.4 (margin 33 %, T/W 1.62) | 206.7 (margin 32 %, T/W 1.66) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.9 % than quadplane (rule > 3 %) | 1/1/1 |
| empty mass +30 % (trim) | reference-mission energy (Wh) ↓ | 205.2 (margin 29 %, T/W 1.61) | 212.2 (margin 26 %, T/W 1.54) | 213.6 (margin 27 %, T/W 1.58) | tilt-2p2 | tilt-2p2 better by 3.4 % than quadplane (rule > 3 %) | 1/1/1 |
| empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 1/6 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 0/6 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |

- empty mass +5 % (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +10 % (trim): tilt-2p2: fails SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +15 % (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +20 % (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +30 % (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-008, SKY3-009a; tailsitter: fails SKY3-008, SKY3-009a

**G2 trim detail**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| +0 % | tilt-2p2 | 8.14 | 1094 | 218 | 1.89 | 40.5/45 | 67.1 | 184.0 | 49 | 11.3 | 0.14 | — |
| +5 % | tilt-2p2 | 8.38 | 1140 | 221 | 1.84 | 40.5/45 | 65.4 | 187.2 | 46 | 11.6 | 0.12 | — |
| +10 % | tilt-2p2 | 8.62 | 1188 | 224 | 1.79 ✗ | 40.5/45 | 63.7 | 190.7 | 42 | 11.6 | 0.10 | SKY3-009a |
| +15 % | tilt-2p2 | 8.86 | 1235 | 228 | 1.74 ✗ | 40.5/45 | 62.0 | 194.1 | 39 | 11.9 | 0.07 | SKY3-008 SKY3-009a |
| +20 % | tilt-2p2 | 9.10 | 1284 | 231 | 1.70 ✗ | 40.5/45 | 60.2 | 197.7 | 36 | 12.1 | 0.04 | SKY3-008 SKY3-009a |
| +30 % | tilt-2p2 | 9.58 | 1382 | 239 | 1.61 ✗ | 40.5/45 | 56.8 | 205.2 | 29 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | quadplane | 8.16 | 1040 | 224 | 1.81 | 34.3/45 | 66.1 | 187.7 | 47 | 11.6 | 0.10 | — |
| +5 % | quadplane | 8.40 | 1083 | 228 | 1.76 ✗ | 34.3/45 | 64.3 | 191.4 | 43 | 11.8 | 0.09 | SKY3-009a |
| +10 % | quadplane | 8.64 | 1127 | 232 | 1.71 ✗ | 34.3/45 | 62.4 | 195.3 | 40 | 12.1 | 0.08 | SKY3-009a |
| +15 % | quadplane | 8.88 | 1172 | 236 | 1.66 ✗ | 34.3/45 | 60.7 | 199.3 | 36 | 12.3 | 0.07 | SKY3-009a |
| +20 % | quadplane | 9.12 | 1218 | 240 | 1.62 ✗ | 34.3/45 | 58.9 | 203.4 | 33 | 12.1 | 0.00 | SKY3-009a |
| +30 % | quadplane | 9.60 | 1311 | 250 | 1.54 ✗ | 34.3/45 | 55.3 | 212.2 | 26 | 12.5 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | tailsitter | 7.32 | 958 | 233 | 1.84 | 32.2/45 | 64.6 | 193.6 | 44 | 12.9 | 0.00 | — |
| +5 % | tailsitter | 7.52 | 995 | 236 | 1.79 ✗ | 32.2/45 | 63.1 | 196.7 | 41 | 13.1 | 0.00 | SKY3-009a |
| +10 % | tailsitter | 7.71 | 1033 | 240 | 1.74 ✗ | 32.2/45 | 61.7 | 199.9 | 38 | 13.3 | 0.00 | SKY3-009a |
| +15 % | tailsitter | 7.91 | 1071 | 243 | 1.70 ✗ | 32.2/45 | 60.2 | 203.2 | 35 | 13.5 | 0.00 | SKY3-009a |
| +20 % | tailsitter | 8.11 | 1110 | 246 | 1.66 ✗ | 32.2/45 | 58.8 | 206.7 | 32 | 13.6 | 0.00 | SKY3-009a |
| +30 % | tailsitter | 8.51 | 1189 | 254 | 1.58 ✗ | 32.2/45 | 56.0 | 213.6 | 27 | 14.0 | 0.00 | SKY3-008 SKY3-009a |

## G3 — Battery pack size

**Question.** Which pack does each design need, and what does a bigger or smaller pack do to endurance, CG and stability?

**Method.** same P45B cells, 6S3P … 6S6P, battery position fixed (CG moves with the pack mass); trim metrics as G1 plus cold endurance (cold-soaked / pre-warmed, coldEnduranceStudy); flown transition-test calm at 3P and 6P

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| 6S3P pack (trim) | cruise endurance 15 °C (min) ↑ | 48.6 (MTOW 7.65 kg, SM 18 %) | 48.5 (MTOW 7.67 kg, SM 10 %) | 47.6 (MTOW 6.83 kg, SM 6 %) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 0.1 % than quadplane (rule > 3 %) | 1/1/1 |
| 6S4P pack (trim) | cruise endurance 15 °C (min) ↑ | 67.1 (MTOW 8.14 kg, SM 14 %) | 66.1 (MTOW 8.16 kg, SM 14 %) | 64.6 (MTOW 7.32 kg, SM 7 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.6 % than quadplane (rule > 3 %) | 1/1/1 |
| 6S5P pack (trim) | cruise endurance 15 °C (min) ↑ | 84.5 (MTOW 8.63 kg, SM 11 %) | 82.2 (MTOW 8.65 kg, SM 18 %) | 80.3 (MTOW 7.81 kg, SM 8 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.8 % than quadplane (rule > 3 %) | 1/1/1 |
| 6S6P pack (trim) | cruise endurance 15 °C (min) ↑ | 100.8 (MTOW 9.13 kg, SM 9 %) | 96.9 (MTOW 9.14 kg, SM 22 %) | 94.7 (MTOW 8.30 kg, SM 9 %) | tilt-2p2 | tilt-2p2 better by 4.0 % than quadplane (rule > 3 %) | 1/1/1 |
| 6S3P transition-test calm | pass rate (validate.js criteria) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |
| 6S6P transition-test calm | pass rate (validate.js criteria) ↑ | 3/3 | 3/3 | 1/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |

**G3 pack detail**

| pack | design | MTOW kg | pack Wh | CG shift cm (+fwd) | static margin % MAC | packaging | T/W | endurance 15 °C | −10 °C soaked | −10 °C pre-warmed | ref. mission Wh | margin % | fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 6S3P | tilt-2p2 | 7.65 | 292 | 1.1 | 17.8 | ✓ | 1.82 | 48.6 | 41.6 | 44.6 | 178.1 | 12 | SKY3-008 |
| 6S4P | tilt-2p2 | 8.14 | 389 | 0.0 | 14.4 | ✓ | 1.89 | 67.1 | 58.3 | 60.6 | 184.0 | 49 | — |
| 6S5P | tilt-2p2 | 8.63 | 486 | -1.0 | 11.4 | ✓ | 1.87 | 84.5 | 73.2 | 75.6 | 190.4 | 83 | — |
| 6S6P | tilt-2p2 | 9.13 | 583 | -1.8 | 8.8 | ✓ | 1.81 | 100.8 | 87.2 | 89.5 | 197.2 | 115 | — |
| 6S3P | quadplane | 7.67 | 292 | -1.1 | 9.5 | ✓ | 1.76 | 48.5 | 42.4 | 44.5 | 180.0 | 12 | SKY3-008 SKY3-009a |
| 6S4P | quadplane | 8.16 | 389 | 0.0 | 14.0 | ✓ | 1.81 | 66.1 | 57.6 | 59.8 | 187.7 | 47 | — |
| 6S5P | quadplane | 8.65 | 486 | 1.0 | 17.9 | ✓ | 1.81 | 82.2 | 71.5 | 73.9 | 195.9 | 79 | — |
| 6S6P | quadplane | 9.14 | 583 | 1.9 | 21.5 | ✓ | 1.79 | 96.9 | 84.2 | 86.5 | 204.9 | 108 | SKY3-009a |
| 6S3P | tailsitter | 6.83 | 292 | -0.4 | 6.1 | ✓ | 1.81 | 47.6 | 41.9 | 43.7 | 186.2 | 9 | SKY3-008 |
| 6S4P | tailsitter | 7.32 | 389 | 0.0 | 7.2 | ✓ | 1.84 | 64.6 | 56.4 | 58.5 | 193.6 | 44 | — |
| 6S5P | tailsitter | 7.81 | 486 | 0.3 | 8.1 | ✓ | 1.82 | 80.3 | 69.7 | 72.1 | 201.8 | 75 | — |
| 6S6P | tailsitter | 8.30 | 583 | 0.6 | 8.9 | ✓ | 1.78 | 94.7 | 82.1 | 84.4 | 210.5 | 103 | SKY3-009a |

**G3 smallest pack meeting 45 min cruise with 20 % reserve**

| design | 15 °C | −10 °C cold-soaked | −10 °C pre-warmed (+20 °C) |
|---|---|---|---|
| tilt-2p2 | 6S3P (48.6 min) | 6S4P (58.3 min) | 6S4P (60.6 min) |
| quadplane | 6S3P (48.5 min) | 6S4P (57.6 min) | 6S4P (59.8 min) |
| tailsitter | 6S3P (47.6 min) | 6S4P (56.4 min) | 6S4P (58.5 min) |

## G4 — Airframe size

**Question.** How do the designs respond to a geometrically smaller / larger airframe, or only a shorter / longer wing, on the same propulsion?

**Method.** geometric scale k of wing, tail, fuselage, booms, rotor and gear positions (scaleAirframe: lengths ×k, tail areas ×k², structural masses from the builder's densities; motors, props, pod offsets, tube diameters, payload bay / battery / avionics boxes fixed); span-only sweep (outer panels longer / shorter, chords fixed); trim metrics + SKY3-012 prop clearance + SKY3-014 transport + internal packaging; flown transition-test calm + 6.5 m/s 90° at the extremes

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| scale ×0.85 (trim) | reference-mission energy (Wh) ↓ | 181.5 (V_s 12.8, T/W 2.01) | 185.4 (V_s 13.3, T/W 1.92) | 191.2 (V_s 14.8, T/W 1.94) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.1 % than quadplane (rule > 3 %) | 1/1/1 |
| scale ×0.92 (trim) | reference-mission energy (Wh) ↓ | 181.7 (V_s 12.1, T/W 1.96) | 185.0 (V_s 12.6, T/W 1.87) | 191.4 (V_s 13.9, T/W 1.89) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.8 % than quadplane (rule > 3 %) | 1/1/1 |
| scale ×1 (trim) | reference-mission energy (Wh) ↓ | 184.0 (V_s 11.3, T/W 1.89) | 187.7 (V_s 11.6, T/W 1.81) | 193.6 (V_s 12.9, T/W 1.84) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.0 % than quadplane (rule > 3 %) | 1/1/1 |
| scale ×1.08 (trim) | reference-mission energy (Wh) ↓ | 188.1 (V_s 10.8, T/W 1.83) | 192.5 (V_s 11.1, T/W 1.75) | 197.5 (V_s 12.1, T/W 1.78) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.4 % than quadplane (rule > 3 %) | 1/1/1 |
| scale ×1.15 (trim) | reference-mission energy (Wh) ↓ | 192.9 (V_s 10.6, T/W 1.78) | 198.2 (V_s 10.5, T/W 1.70) | 202.1 (V_s 11.5, T/W 1.73) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.8 % than quadplane (rule > 3 %) | 1/1/1 |
| span -0.3 m (trim) | reference-mission energy (Wh) ↓ | 190.8 (V_s 11.8, T/W 1.92) | 196.2 (V_s 12.1, T/W 1.83) | 203.2 (V_s 13.3, T/W 1.87) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.8 % than quadplane (rule > 3 %) | 1/1/1 |
| span -0.15 m (trim) | reference-mission energy (Wh) ↓ | 186.9 (V_s 11.6, T/W 1.91) | 191.3 (V_s 12.1, T/W 1.82) | 197.4 (V_s 12.8, T/W 1.85) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.4 % than quadplane (rule > 3 %) | 1/1/1 |
| span +0 m (trim) | reference-mission energy (Wh) ↓ | 184.0 (V_s 11.3, T/W 1.89) | 187.7 (V_s 11.6, T/W 1.81) | 193.6 (V_s 12.9, T/W 1.84) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.0 % than quadplane (rule > 3 %) | 1/1/1 |
| span +0.15 m (trim) | reference-mission energy (Wh) ↓ | 181.7 (V_s 11.2, T/W 1.88) | 184.8 (V_s 11.3, T/W 1.80) | 191.3 (V_s 13.1, T/W 1.82) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.7 % than quadplane (rule > 3 %) | 1/1/1 |
| span +0.3 m (trim) | reference-mission energy (Wh) ↓ | 180.1 (V_s 11.1, T/W 1.87) | 182.7 (V_s 11.1, T/W 1.79) | 189.6 (V_s 13.3, T/W 1.80) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.4 % than quadplane (rule > 3 %) | 1/1/1 |
| scale ×0.85, transition-test calm + 6.5 m/s 90° | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 0/6 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| scale ×1.15, transition-test calm + 6.5 m/s 90° | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 4/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| span -0.3 m, transition-test calm + 6.5 m/s 90° | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 0/6 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| span +0.3 m, transition-test calm + 6.5 m/s 90° | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 1/6 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |

- scale ×0.85 (trim): tilt-2p2: packaging ✗; quadplane: fails SKY3-012; quadplane: packaging ✗; tailsitter: packaging ✗
- scale ×0.92 (trim): tilt-2p2: packaging ✗; quadplane: fails SKY3-012; quadplane: packaging ✗; tailsitter: packaging ✗
- scale ×1.08 (trim): quadplane: fails SKY3-008, SKY3-009a, SKY3-009b, SKY3-014; tailsitter: fails SKY3-009a
- scale ×1.15 (trim): tilt-2p2: fails SKY3-009a; quadplane: fails SKY3-008, SKY3-009a, SKY3-009b, SKY3-014; tailsitter: fails SKY3-009a, SKY3-014
- span +0.15 m (trim): quadplane: fails SKY3-009a
- span +0.3 m (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-014

**G4 geometry checks**

| variant | design | MTOW kg | span m | wing m² | V_s m/s | SM % MAC | prop clearance (struct / ground / rotor mm) | SKY3-012 | SKY3-014 transport | packaging | endurance min | fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale ×0.85 | tilt-2p2 | 7.67 | 2.13 | 0.505 | 12.8 | 17.4 | 24 / 263 / 189 | ✓ | ✓ | ✗ payload bay outside fuselage (y); payload bay overlaps battery | 69.0 | — |
| scale ×0.92 | tilt-2p2 | 7.88 | 2.30 | 0.592 | 12.1 | 16.0 | 37 / 285 / 246 | ✓ | ✓ | ✗ payload bay outside fuselage (z); payload bay overlaps battery | 68.5 | — |
| scale ×1 | tilt-2p2 | 8.14 | 2.50 | 0.699 | 11.3 | 14.4 | 56 / 310 / 312 | ✓ | ✓ | ✓ | 67.1 | — |
| scale ×1.08 | tilt-2p2 | 8.42 | 2.70 | 0.815 | 10.8 | 12.9 | 74 / 335 / 378 | ✓ | ✓ | ✓ | 65.0 | — |
| scale ×1.15 | tilt-2p2 | 8.68 | 2.88 | 0.924 | 10.6 | 11.6 | 80 / 356 / 435 | ✓ | ✓ | ✓ | 62.7 | SKY3-009a |
| span -0.3 m | tilt-2p2 | 8.04 | 2.20 | 0.619 | 11.8 | 16.3 | 53 / 310 / 312 | ✓ | ✓ | ✓ | 64.6 | — |
| span -0.15 m | tilt-2p2 | 8.09 | 2.35 | 0.659 | 11.6 | 15.3 | 54 / 310 / 312 | ✓ | ✓ | ✓ | 66.0 | — |
| span +0 m | tilt-2p2 | 8.14 | 2.50 | 0.699 | 11.3 | 14.4 | 56 / 310 / 312 | ✓ | ✓ | ✓ | 67.1 | — |
| span +0.15 m | tilt-2p2 | 8.20 | 2.65 | 0.739 | 11.2 | 13.6 | 59 / 310 / 312 | ✓ | ✓ | ✓ | 68.0 | — |
| span +0.3 m | tilt-2p2 | 8.25 | 2.80 | 0.778 | 11.1 | 12.8 | 59 / 310 / 312 | ✓ | ✓ | ✓ | 68.6 | — |
| scale ×0.85 | quadplane | 7.70 | 2.13 | 0.505 | 13.3 | 18.0 | 26 / 26 / 15 | ✗ | ✓ | ✗ payload bay outside fuselage (y); payload bay overlaps battery | 67.4 | SKY3-012 |
| scale ×0.92 | quadplane | 7.91 | 2.30 | 0.592 | 12.6 | 16.0 | 40 / 43 / 17 | ✗ | ✓ | ✗ payload bay outside fuselage (z) | 67.6 | SKY3-012 |
| scale ×1 | quadplane | 8.16 | 2.50 | 0.699 | 11.6 | 14.0 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 66.1 | — |
| scale ×1.08 | quadplane | 8.43 | 2.70 | 0.815 | 11.1 | 12.1 | 54 / 81 / 79 | ✓ | ✗ fuselage 1154×356 mm does not fit the 1065×945 floor | ✓ | 63.8 | SKY3-008 SKY3-009a SKY3-009b SKY3-014 |
| scale ×1.15 | quadplane | 8.69 | 2.88 | 0.924 | 10.5 | 10.6 | 57 / 98 / 108 | ✓ | ✗ fuselage 1228×356 mm does not fit the 1065×945 floor | ✓ | 61.3 | SKY3-008 SKY3-009a SKY3-009b SKY3-014 |
| span -0.3 m | quadplane | 8.05 | 2.20 | 0.619 | 12.1 | 16.6 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 63.0 | — |
| span -0.15 m | quadplane | 8.11 | 2.35 | 0.659 | 12.1 | 15.2 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 64.8 | — |
| span +0 m | quadplane | 8.16 | 2.50 | 0.699 | 11.6 | 14.0 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 66.1 | — |
| span +0.15 m | quadplane | 8.21 | 2.65 | 0.739 | 11.3 | 12.8 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 67.2 | SKY3-009a |
| span +0.3 m | quadplane | 8.27 | 2.80 | 0.778 | 11.1 | 11.8 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 68.0 | SKY3-009a |
| scale ×0.85 | tailsitter | 6.93 | 1.78 | 0.496 | 14.8 | 8.0 | 61 / 400 / 53 | ✓ | ✓ | ✗ avionics outside fuselage (x); payload bay overlaps battery; battery overlaps avionics | 66.2 | — |
| scale ×0.92 | tailsitter | 7.10 | 1.93 | 0.581 | 13.9 | 7.7 | 65 / 432 / 95 | ✓ | ✓ | ✗ payload bay overlaps battery | 65.8 | — |
| scale ×1 | tailsitter | 7.32 | 2.10 | 0.687 | 12.9 | 7.2 | 68 / 470 / 143 | ✓ | ✓ | ✓ | 64.6 | — |
| scale ×1.08 | tailsitter | 7.55 | 2.27 | 0.801 | 12.1 | 6.6 | 68 / 508 / 191 | ✓ | ✓ | ✓ | 62.8 | SKY3-009a |
| scale ×1.15 | tailsitter | 7.76 | 2.42 | 0.908 | 11.5 | 6.1 | 70 / 541 / 233 | ✓ | ✗ wing panel 1/3 1070×649 mm does not fit the 1065×945 floor; wing panel 3/3 1070×649 mm does not fit the 1065×945 floor | ✓ | 60.8 | SKY3-009a SKY3-014 |
| span -0.3 m | tailsitter | 7.19 | 1.80 | 0.592 | 13.3 | 1.6 | 69 / 470 / 143 | ✓ | ✓ | ✓ | 61.4 | — |
| span -0.15 m | tailsitter | 7.26 | 1.95 | 0.639 | 12.8 | 4.4 | 68 / 470 / 143 | ✓ | ✓ | ✓ | 63.3 | — |
| span +0 m | tailsitter | 7.32 | 2.10 | 0.687 | 12.9 | 7.2 | 68 / 470 / 143 | ✓ | ✓ | ✓ | 64.6 | — |
| span +0.15 m | tailsitter | 7.38 | 2.25 | 0.734 | 13.1 | 9.9 | 67 / 470 / 143 | ✓ | ✓ | ✓ | 65.4 | — |
| span +0.3 m | tailsitter | 7.44 | 2.40 | 0.781 | 13.3 | 12.5 | 67 / 470 / 143 | ✓ | ✗ wing panel 1/3 1080×613 mm does not fit the 1065×945 floor; wing panel 3/3 1080×613 mm does not fit the 1065×945 floor | ✓ | 65.9 | SKY3-014 |

**G4 trim detail**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale ×0.85 | tilt-2p2 | 7.67 | 1008 | 216 | 2.01 | 40.5/45 | 69.0 | 181.5 | 53 | 12.8 | 0.22 | — |
| scale ×0.92 | tilt-2p2 | 7.88 | 1046 | 216 | 1.96 | 40.5/45 | 68.5 | 181.7 | 52 | 12.1 | 0.18 | — |
| scale ×1 | tilt-2p2 | 8.14 | 1094 | 218 | 1.89 | 40.5/45 | 67.1 | 184.0 | 49 | 11.3 | 0.14 | — |
| scale ×1.08 | tilt-2p2 | 8.42 | 1147 | 222 | 1.83 | 40.5/45 | 65.0 | 188.1 | 45 | 10.8 | 0.09 | — |
| scale ×1.15 | tilt-2p2 | 8.68 | 1197 | 227 | 1.78 ✗ | 40.5/45 | 62.7 | 192.9 | 40 | 10.6 | 0.02 | SKY3-009a |
| span -0.3 m | tilt-2p2 | 8.04 | 1074 | 227 | 1.92 | 40.5/45 | 64.6 | 190.8 | 44 | 11.8 | 0.15 | — |
| span -0.15 m | tilt-2p2 | 8.09 | 1084 | 222 | 1.91 | 40.5/45 | 66.0 | 186.9 | 47 | 11.6 | 0.15 | — |
| span +0 m | tilt-2p2 | 8.14 | 1094 | 218 | 1.89 | 40.5/45 | 67.1 | 184.0 | 49 | 11.3 | 0.14 | — |
| span +0.15 m | tilt-2p2 | 8.20 | 1105 | 215 | 1.88 | 40.5/45 | 68.0 | 181.7 | 51 | 11.2 | 0.14 | — |
| span +0.3 m | tilt-2p2 | 8.25 | 1114 | 212 | 1.87 | 40.5/45 | 68.6 | 180.1 | 52 | 11.1 | 0.13 | — |
| scale ×0.85 | quadplane | 7.70 | 995 | 222 | 1.92 | 34.3/45 | 67.4 | 185.4 | 50 | 13.3 | 0.00 | SKY3-012 |
| scale ×0.92 | quadplane | 7.91 | 997 | 221 | 1.87 | 34.3/45 | 67.6 | 185.0 | 50 | 12.6 | 0.22 | SKY3-012 |
| scale ×1 | quadplane | 8.16 | 1040 | 224 | 1.81 | 34.3/45 | 66.1 | 187.7 | 47 | 11.6 | 0.10 | — |
| scale ×1.08 | quadplane | 8.43 | 1089 | 229 | 1.75 ✗ | 34.3/45 | 63.8 | 192.5 | 42 | 11.1 | no trim | SKY3-008 SKY3-009a SKY3-009b SKY3-014 |
| scale ×1.15 | quadplane | 8.69 | 1137 | 236 | 1.70 ✗ | 34.3/45 | 61.3 | 198.2 | 37 | 10.5 | no trim | SKY3-008 SKY3-009a SKY3-009b SKY3-014 |
| span -0.3 m | quadplane | 8.05 | 1021 | 236 | 1.83 | 34.3/45 | 63.0 | 196.2 | 41 | 12.1 | 0.11 | — |
| span -0.15 m | quadplane | 8.11 | 1030 | 229 | 1.82 | 34.3/45 | 64.8 | 191.3 | 44 | 12.1 | 0.11 | — |
| span +0 m | quadplane | 8.16 | 1040 | 224 | 1.81 | 34.3/45 | 66.1 | 187.7 | 47 | 11.6 | 0.10 | — |
| span +0.15 m | quadplane | 8.21 | 1049 | 220 | 1.80 ✗ | 34.3/45 | 67.2 | 184.8 | 49 | 11.3 | 0.10 | SKY3-009a |
| span +0.3 m | quadplane | 8.27 | 1059 | 217 | 1.79 ✗ | 34.3/45 | 68.0 | 182.7 | 51 | 11.1 | 0.10 | SKY3-009a |
| scale ×0.85 | tailsitter | 6.93 | 887 | 231 | 1.94 | 32.2/45 | 66.2 | 191.2 | 47 | 14.8 | 0.00 | — |
| scale ×0.92 | tailsitter | 7.10 | 919 | 231 | 1.89 | 32.2/45 | 65.8 | 191.4 | 46 | 13.9 | 0.00 | — |
| scale ×1 | tailsitter | 7.32 | 958 | 233 | 1.84 | 32.2/45 | 64.6 | 193.6 | 44 | 12.9 | 0.00 | — |
| scale ×1.08 | tailsitter | 7.55 | 1001 | 237 | 1.78 ✗ | 32.2/45 | 62.8 | 197.5 | 40 | 12.1 | 0.00 | SKY3-009a |
| scale ×1.15 | tailsitter | 7.76 | 1041 | 243 | 1.73 ✗ | 32.2/45 | 60.8 | 202.1 | 36 | 11.5 | 0.00 | SKY3-009a SKY3-014 |
| span -0.3 m | tailsitter | 7.19 | 935 | 246 | 1.87 | 32.2/45 | 61.4 | 203.2 | 37 | 13.3 | 0.00 | — |
| span -0.15 m | tailsitter | 7.26 | 946 | 238 | 1.85 | 32.2/45 | 63.3 | 197.4 | 41 | 12.8 | 0.00 | — |
| span +0 m | tailsitter | 7.32 | 958 | 233 | 1.84 | 32.2/45 | 64.6 | 193.6 | 44 | 12.9 | 0.00 | — |
| span +0.15 m | tailsitter | 7.38 | 970 | 230 | 1.82 | 32.2/45 | 65.4 | 191.3 | 45 | 13.1 | 0.00 | — |
| span +0.3 m | tailsitter | 7.44 | 982 | 227 | 1.80 | 32.2/45 | 65.9 | 189.6 | 46 | 13.3 | 0.00 | SKY3-014 |

## G5 — Cruise speed

**Question.** Which design is cheapest per km at each cruise speed, and where are the best-range / best-endurance speeds?

**Method.** trim: airplane-mode power over 13 … 24 m/s (powerCurve), Wh/km = P/(3.6 V), endurance and range with the estimated VTOL segments and 20 % reserve; best speeds constrained to ≥ 1.25 V_s; flown: transition-test with a 60 s cruise at 15/17/20/22 m/s, calm, energy sensors (no pitot calibration error), energy-corrected steady cruise power vs trim

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| 13 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.69 (173 W, 85 min, 66 km) | 3.93 (184 W, 81 min, 63 km) | 4.05 (189 W, 80 min, 62 km) | tilt-2p2 | tilt-2p2 better by 6.3 % than quadplane (rule > 3 %) | 1/1/1 |
| 14 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.55 (179 W, 82 min, 69 km) | 3.72 (188 W, 79 min, 66 km) | 3.65 (184 W, 82 min, 69 km) | tie (tilt-2p2, tailsitter) | tilt-2p2 better by 2.9 % than tailsitter-quad (rule > 3 %) | 1/1/1 |
| 15 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.50 (189 W, 77 min, 70 km) | 3.63 (196 W, 76 min, 68 km) | 3.54 (191 W, 79 min, 71 km) | tie (tilt-2p2, tailsitter) | tilt-2p2 better by 1.1 % than tailsitter-quad (rule > 3 %) | 1/1/1 |
| 16 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.50 (202 W, 73 min, 70 km) | 3.61 (208 W, 71 min, 68 km) | 3.51 (202 W, 75 min, 72 km) | tie (tilt-2p2, tailsitter) | tilt-2p2 better by 0.1 % than tailsitter-quad (rule > 3 %) | 1/1/1 |
| 17 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.56 (218 W, 67 min, 68 km) | 3.66 (224 W, 66 min, 67 km) | 3.53 (216 W, 70 min, 71 km) | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 0.8 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 18 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.66 (237 W, 62 min, 67 km) | 3.75 (243 W, 61 min, 66 km) | 3.60 (233 W, 65 min, 70 km) | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 1.6 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 19 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.79 (259 W, 56 min, 64 km) | 3.89 (266 W, 55 min, 63 km) | 3.70 (253 W, 59 min, 68 km) | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 2.5 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 20 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.96 (285 W, 51 min, 61 km) | 4.06 (292 W, 50 min, 60 km) | 3.83 (276 W, 54 min, 65 km) | tailsitter | tailsitter-quad better by 3.2 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 21 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.15 (314 W, 46 min, 58 km) | 4.26 (322 W, 46 min, 58 km) | 3.99 (302 W, 50 min, 63 km) | tailsitter | tailsitter-quad better by 3.9 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 22 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.37 (346 W, 42 min, 55 km) | 4.49 (355 W, 41 min, 55 km) | 4.18 (331 W, 45 min, 60 km) | tailsitter | tailsitter-quad better by 4.6 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 23 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.61 (382 W, 38 min, 52 km) | 4.74 (393 W, 37 min, 51 km) | 4.38 (363 W, 41 min, 57 km) | tailsitter | tailsitter-quad better by 5.3 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 24 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.88 (421 W, 34 min, 49 km) | 5.02 (434 W, 34 min, 49 km) | 4.60 (398 W, 37 min, 54 km) | tailsitter | tailsitter-quad better by 5.9 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| maximum endurance at V_be (trim) | cruise endurance at V_be (min) ↑ | 81.3 | 77.4 | 73.9 | tilt-2p2 | tilt-2p2 better by 5.0 % than quadplane (rule > 3 %) | 1/1/1 |
| maximum range at V_br (trim) | range at V_br (km) ↑ | 69.9 | 68.4 | 71.7 | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 2.6 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (validate.js criteria) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |
| 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (validate.js criteria) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |
| 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (validate.js criteria) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |
| 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (validate.js criteria) ↑ | 3/3 | 3/3 | 0/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |

**G5 best speeds (trim; constrained to ≥ 1.25 V_s of the trim power curve)**

| design | V_s m/s (trim) | V_be m/s | P(V_be) W | endurance at V_be min | V_br m/s | Wh/km at V_br | range at V_br km | unconstrained V_be / V_br | controller floor m/s (1.25 V_s,ctrl) |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 11.3 | 14.1 | 180 | 81.3 | 15.5 | 3.49 | 70 | 12.0 / 15.5 | 15.4 |
| quadplane | 11.6 | 14.5 | 192 | 77.4 | 15.8 | 3.61 | 68 | 13.0 / 15.8 | 15.4 |
| tailsitter | 12.9 | 16.2 | 204 | 73.9 | 16.2 | 3.51 | 72 | 13.9 / 16.0 | 17.3 |

Controller floor: the fixed-wing airspeed-setpoint floor of each design's autopilot (1.25 × the builder's V_s, which is above the trim power curve's V_s; + 1.5 σ_V of turbulence / sensor noise in flight). A commanded speed below it is flown at the floor (see the flown table); trim speeds below it are airframe capability the autopilot as configured does not use.

**G5 flown energy-corrected steady cruise power vs trim at the flown airspeed**

| commanded speed | tilt-2p2: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | quadplane: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | tailsitter: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) |
|---|---|---|---|
| 15 m/s | 15.37 m/s, 194 W (194, 0.4 %) | 15.38 m/s, 201 W (201, 0.2 %) | 17.26 m/s, 222 W (220, 0.6 %) |
| 17 m/s | 16.93 m/s, 218 W (217, 0.8 %) | 16.94 m/s, 224 W (223, 0.4 %) | 17.26 m/s, 222 W (220, 0.6 %) |
| 20 m/s | 19.92 m/s, 285 W (283, 0.8 %) | 19.94 m/s, 292 W (291, 0.5 %) | 19.92 m/s, 276 W (274, 0.6 %) |
| 22 m/s | 21.91 m/s, 346 W (343, 0.8 %) | 21.92 m/s, 356 W (353, 0.8 %) | 21.92 m/s, 331 W (328, 0.7 %) |

Flown airspeed = minimum of the 0.5 s-filtered airspeed over the steady window (last half of the cruise, the window of the steady power); it is within ≈ 0.1 m/s below the window mean. A commanded speed below the controller floor is flown at the floor (+ 1.5 σ_V): "15 m/s" is ≈ 15.4–15.5 m/s for tilt-2p2 / quadplane and ≈ 17.3–17.4 m/s for the tailsitter (its 15 and 17 m/s runs are the same flight).

## G6 — Mission plans

**Question.** Which design needs the least energy for each kind of mission, which missions are feasible with the 20 % reserve (15 °C, −10 °C cold-soaked), and at how much extra hover / transitions / distance does the energy ranking flip?

**Method.** composed energy: per-design segment energies from flown calm missions (basis A transition-test at the design speed and at 22 m/s: take-off, hover power, front transition to steady cruise, back transition, landing; basis B one delivery leg: station capture after the back transition) + trimmed airplane-mode / loiter power at the plan speed (loiter: coordinated-turn induced-drag increase), summed item by item over buildMission's plan; verified against full flown plans (every plan on tilt-2p2, the reference plan on all three); feasibility with the battery model (sag, temperature; −10 °C pack cold-soaked with self-heating, cold powers trimmed at −10 °C)

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| reference: 45 min cruise at design speed | plan energy (composed) (Wh) ↓ | 183.9 (46 min; 15 °C ✓ +52 %; −10 °C ✓ +30 %) | 187.8 (46 min; 15 °C ✓ +49 %; −10 °C ✓ +29 %) | 192.6 (46 min; 15 °C ✓ +47 %; −10 °C ✓ +27 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.1 % than quadplane (rule > 3 %) | 1/1/1 |
| short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) ↓ | 77.4 (12 min; 15 °C ✓ +261 %; −10 °C ✓ +225 %) | 76.5 (12 min; 15 °C ✓ +267 %; −10 °C ✓ +230 %) | 74.8 (12 min; 15 °C ✓ +279 %; −10 °C ✓ +241 %) | tie (tailsitter, quadplane) | tailsitter-quad better by 2.3 % than quadplane (rule > 3 %) | 1/1/1 |
| delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) ↓ | 105.4 (15 min; 15 °C ✓ +166 %; −10 °C ✓ +142 %) | 103.8 (15 min; 15 °C ✓ +171 %; −10 °C ✓ +146 %) | 101.4 (15 min; 15 °C ✓ +180 %; −10 °C ✓ +154 %) | tie (tailsitter, quadplane) | tailsitter-quad better by 2.4 % than quadplane (rule > 3 %) | 1/1/1 |
| inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) ↓ | 187.7 (20 min; 15 °C ✓ +50 %; −10 °C ✓ +41 %) | 182.6 (20 min; 15 °C ✓ +55 %; −10 °C ✓ +45 %) | 176.1 (19 min; 15 °C ✓ +62 %; −10 °C ✓ +51 %) | tailsitter | tailsitter-quad better by 3.7 % than quadplane (rule > 3 %) | 1/1/1 |
| survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) ↓ | 216.2 (61 min; 15 °C ✓ +29 %; −10 °C ✓ +11 %) | 222.3 (61 min; 15 °C ✓ +26 %; −10 °C ✓ +9 %) | 247.4 (61 min; 15 °C ✓ +14 %; −10 °C ✗ -1 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.8 % than quadplane (rule > 3 %) | 1/1/1 |
| high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) ↓ | 193.8 (31 min; 15 °C ✓ +45 %; −10 °C ✓ +24 %) | 197.9 (31 min; 15 °C ✓ +42 %; −10 °C ✓ +22 %) | 183.9 (31 min; 15 °C ✓ +54 %; −10 °C ✓ +33 %) ⚠ basis A22 flight failed validate.js (back-balloon) | tailsitter | tailsitter-quad better by 5.4 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| go-around: reference + one aborted landing | plan energy (composed) (Wh) ↓ | 187.9 (47 min; 15 °C ✓ +49 %; −10 °C ✓ +28 %) | 191.9 (47 min; 15 °C ✓ +46 %; −10 °C ✓ +26 %) | 196.3 (47 min; 15 °C ✓ +44 %; −10 °C ✓ +24 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.2 % than quadplane (rule > 3 %) | 1/1/1 |
| max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) ↑ | 74.0 km at 15.5 m/s (trim V_br 15.5) | 72.2 km at 15.8 m/s (trim V_br 15.8) | 74.8 km at 17.3 m/s (trim V_br 16.2) | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 1.1 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) ↑ | 62.7 | 61.7 | 63.9 | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 1.8 % than tilt-2p2 (rule > 3 %) | 1/1/1 |
| hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) ↑ | 14.6 | 15.4 | 16.9 | tailsitter | tailsitter-quad better by 9.8 % than quadplane (rule > 3 %) | 1/1/1 |
| hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) ↑ | 14.3 | 15.0 | 16.4 | tailsitter | tailsitter-quad better by 9.5 % than quadplane (rule > 3 %) | 1/1/1 |

**G6 composed plan energies and feasibility (20 % reserve)**

| plan | design | energy Wh | time min | VTOL share | counts (TO/front/back/land) | 15 °C | −10 °C cold-soaked | notes |
|---|---|---|---|---|---|---|---|---|
| reference | tilt-2p2 | 183.9 | 46.2 | 11 % | 1/1/1/1 | ✓ +52 % | ✓ +30 % | — |
| reference | quadplane | 187.8 | 46.2 | 11 % | 1/1/1/1 | ✓ +49 % | ✓ +29 % | — |
| reference | tailsitter | 192.6 | 46.2 | 9 % | 1/1/1/1 | ✓ +47 % | ✓ +27 % | — |
| short-hop | tilt-2p2 | 77.4 | 12.1 | 55 % | 2/2/2/2 | ✓ +261 % | ✓ +225 % | — |
| short-hop | quadplane | 76.5 | 12.1 | 53 % | 2/2/2/2 | ✓ +267 % | ✓ +230 % | — |
| short-hop | tailsitter | 74.8 | 11.7 | 53 % | 2/2/2/2 | ✓ +279 % | ✓ +241 % | — |
| delivery | tilt-2p2 | 105.4 | 15.3 | 61 % | 3/3/3/3 | ✓ +166 % | ✓ +142 % | — |
| delivery | quadplane | 103.8 | 15.2 | 59 % | 3/3/3/3 | ✓ +171 % | ✓ +146 % | — |
| delivery | tailsitter | 101.4 | 14.8 | 59 % | 3/3/3/3 | ✓ +180 % | ✓ +154 % | — |
| inspection | tilt-2p2 | 187.7 | 19.7 | 78 % | 1/4/4/1 | ✓ +50 % | ✓ +41 % | — |
| inspection | quadplane | 182.6 | 19.5 | 77 % | 1/4/4/1 | ✓ +55 % | ✓ +45 % | — |
| inspection | tailsitter | 176.1 | 19.3 | 76 % | 1/4/4/1 | ✓ +62 % | ✓ +51 % | — |
| survey | tilt-2p2 | 216.2 | 61.1 | 8 % | 1/1/1/1 | ✓ +29 % | ✓ +11 % | — |
| survey | quadplane | 222.3 | 61.1 | 8 % | 1/1/1/1 | ✓ +26 % | ✓ +9 % | — |
| survey | tailsitter | 247.4 | 61.1 | 6 % | 1/1/1/1 | ✓ +14 % | ✗ -1 % | — |
| dash | tilt-2p2 | 193.8 | 31.3 | 11 % | 1/1/1/1 | ✓ +45 % | ✓ +24 % | — |
| dash | quadplane | 197.9 | 31.3 | 10 % | 1/1/1/1 | ✓ +42 % | ✓ +22 % | — |
| dash | tailsitter | 183.9 | 31.3 | 10 % | 1/1/1/1 | ✓ +54 % | ✓ +33 % | basis A22 flight failed validate.js (back-balloon) |
| go-around | tilt-2p2 | 187.9 | 47.0 | 12 % | 1/2/2/1 | ✓ +49 % | ✓ +28 % | — |
| go-around | quadplane | 191.9 | 46.9 | 12 % | 1/2/2/1 | ✓ +46 % | ✓ +26 % | — |
| go-around | tailsitter | 196.3 | 46.9 | 10 % | 1/2/2/1 | ✓ +44 % | ✓ +24 % | — |
| max-range | tilt-2p2 | 278.8 | 80.7 | 7 % | 1/1/1/1 | ✓ +0 % | ✗ -14 % | — |
| max-range | quadplane | 280.0 | 77.2 | 7 % | 1/1/1/1 | ✓ +0 % | ✗ -13 % | — |
| max-range | tailsitter | 282.7 | 73.2 | 6 % | 1/1/1/1 | ✓ +0 % | ✗ -14 % | — |
| hover-only | tilt-2p2 | 282.4 | 15.4 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -2 % | — |
| hover-only | quadplane | 284.3 | 16.2 | 100 % | 1/0/0/1 | ✓ +0 % | ✗ -2 % | — |
| hover-only | tailsitter | 286.1 | 17.7 | 100 % | 1/0/0/1 | ✓ +0 % | ✗ -2 % | — |

**G6 segment energies (flown basis, calm 15 °C, energy sensors, seed 0)**

| design | take-off Wh (s) | hover W | front Wh (to steady cruise) | back Wh | station capture Wh (s) | landing Wh (s) | cruise W at V_d | Wh/km at V_d | front / back distance m |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 5.83 (18.0) | 1106 | 2.20 | 0.66 | 2.24 (7.3) | 9.32 (33.4) | 217.7 | 3.56 | 55 / 90 |
| quadplane | 5.62 (18.0) | 1056 | 2.36 | 0.59 | 1.97 (6.4) | 8.80 (33.4) | 224.0 | 3.66 | 41 / 88 |
| tailsitter | 4.76 (17.2) | 974 | 1.79 | 0.67 | 3.48 (13.2) | 8.18 (32.4) | 233.1 | 3.60 | 42 / 114 |

**G6 verification: composed vs full flown plan (flag > 2 %)**

| plan | design | composed Wh | flown Wh | error % | composed / flown min | within tolerance |
|---|---|---|---|---|---|---|
| reference | tilt-2p2 | 183.9 | 184.1 | -0.10 | 46.2 / 46.3 | ✓ |
| short-hop | tilt-2p2 | 77.4 | 77.6 | -0.26 | 12.1 / 12.1 | ✓ |
| delivery | tilt-2p2 | 105.4 | 103.9 | 1.43 | 15.3 / 15.1 | ✓ |
| inspection | tilt-2p2 | 187.7 | 187.2 | 0.26 | 19.7 / 19.7 | ✓ |
| survey | tilt-2p2 | 216.2 | 217.3 | -0.50 | 61.1 / 61.1 | ✓ |
| dash | tilt-2p2 | 193.8 | 193.9 | -0.06 | 31.3 / 31.3 | ✓ |
| go-around | tilt-2p2 | 187.9 | 187.4 | 0.24 | 47.0 / 46.9 | ✓ |
| max-range | tilt-2p2 | 278.8 | 278.1 | 0.26 | 80.7 / 80.7 | ✓ |
| hover-only | tilt-2p2 | 282.4 | 279.8 | 0.93 | 15.4 / 15.4 | ✓ |
| reference | quadplane | 187.8 | 188.1 | -0.14 | 46.2 / 46.2 | ✓ |
| reference | tailsitter | 192.6 | 192.8 | -0.12 | 46.2 / 46.2 | ✓ |

**G6 crossovers: where the energy order of two designs flips (linear in the added quantity)**

| added quantity | pair | crossover | order |
|---|---|---|---|
| extra hover minutes on the reference plan | quadplane ↔ tailsitter | 3.44 min | quadplane cheaper below, tailsitter above |
| extra hover minutes on the reference plan | tilt-2p2 ↔ tailsitter | 3.92 min | tilt-2p2 cheaper below, tailsitter above |
| extra hover minutes on the reference plan | tilt-2p2 ↔ quadplane | 4.71 min | tilt-2p2 cheaper below, quadplane above |
| extra transition pairs on the reference plan | quadplane ↔ tailsitter | 9.55 pairs | quadplane cheaper below, tailsitter above |
| extra transition pairs on the reference plan | tilt-2p2 ↔ tailsitter | 20.5 pairs | tilt-2p2 cheaper below, tailsitter above |
| cruise distance after the reference VTOL segments | tilt-2p2 ↔ quadplane | 7.53 km | quadplane cheaper below, tilt-2p2 above |
| cruise distance after the reference VTOL segments | tilt-2p2 ↔ tailsitter | 72.9 km | tailsitter cheaper below, tilt-2p2 above |

Slopes: hover minute = P_H/60; transition pair = E_front + E_back + P_H × gate wait; cruise distance = P_cruise(V_d)/(3.6 V_d) from zero cruise. Ranges: ≤ 120 min, ≤ 200 pairs, ≤ 1000 km.

## G7 — Temperature and elevation

**Question.** How do hot / cold / high conditions change power, thrust margin, endurance and pack temperature, and does every design still fly?

**Method.** trim: quick evaluatePreset at ISA density for the surface temperature and elevation; endurance with the pack isothermal at ambient (the trade study's estimate — G13 has the self-heating thermal model); peak pack temperature over a full-endurance mission (enduranceThermal); flown: transition-test at the corners, calm + 6.5 m/s 90°

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| -10 °C, 0 m (trim) | cruise endurance (min) ↑ | 45.9 (hover 1050 W, T/W 1.52) | 47.8 (hover 997 W, T/W 1.50) | 49.8 (hover 919 W, T/W 1.54) | tailsitter | tailsitter-quad better by 4.2 % than quadplane (rule > 3 %) | 1/1/1 |
| -10 °C, 1000 m (trim) | cruise endurance (min) ↑ | 42.1 (hover 1109 W, T/W 1.43) | 45.8 (hover 1054 W, T/W 1.41) | 48.8 (hover 971 W, T/W 1.45) | tailsitter | tailsitter-quad better by 6.5 % than quadplane (rule > 3 %) | 1/1/1 |
| -10 °C, 2000 m (trim) | cruise endurance (min) ↑ | 37.4 (hover 1174 W, T/W 1.35) | 41.1 (hover 1116 W, T/W 1.32) | 46.9 (hover 1027 W, T/W 1.35) | tailsitter | tailsitter-quad better by 14.1 % than quadplane (rule > 3 %) | 1/1/1 |
| -10 °C, 3000 m (trim) | cruise endurance (min) ↑ | 31.8 (hover 1245 W, T/W 1.27) | 35.5 (hover 1184 W, T/W 1.23) | 42.5 (hover 1088 W, T/W 1.26) | tailsitter | tailsitter-quad better by 19.5 % than quadplane (rule > 3 %) | 1/1/1 |
| 0 °C, 0 m (trim) | cruise endurance (min) ↑ | 60.0 (hover 1068 W, T/W 1.69) | 59.3 (hover 1014 W, T/W 1.64) | 58.1 (hover 935 W, T/W 1.68) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.0 % than quadplane (rule > 3 %) | 1/1/1 |
| 0 °C, 1000 m (trim) | cruise endurance (min) ↑ | 60.4 (hover 1128 W, T/W 1.59) | 60.0 (hover 1072 W, T/W 1.54) | 59.2 (hover 988 W, T/W 1.57) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 0.7 % than quadplane (rule > 3 %) | 1/1/1 |
| 0 °C, 2000 m (trim) | cruise endurance (min) ↑ | 58.7 (hover 1195 W, T/W 1.49) | 59.4 (hover 1136 W, T/W 1.43) | 59.4 (hover 1045 W, T/W 1.46) | tie (tailsitter, quadplane, tilt-2p2) | tailsitter-quad better by 0.1 % than quadplane (rule > 3 %) | 1/1/1 |
| 0 °C, 3000 m (trim) | cruise endurance (min) ↑ | 55.2 (hover 1266 W, T/W 1.39) | 56.2 (hover 1204 W, T/W 1.32) | 58.5 (hover 1107 W, T/W 1.35) | tailsitter | tailsitter-quad better by 4.1 % than quadplane (rule > 3 %) | 1/1/1 |
| 15 °C, 0 m (trim) | cruise endurance (min) ↑ | 67.1 (hover 1094 W, T/W 1.89) | 66.1 (hover 1040 W, T/W 1.81) | 64.6 (hover 958 W, T/W 1.84) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.6 % than quadplane (rule > 3 %) | 1/1/1 |
| 15 °C, 1000 m (trim) | cruise endurance (min) ↑ | 67.8 (hover 1157 W, T/W 1.77) | 66.7 (hover 1099 W, T/W 1.68) | 65.6 (hover 1012 W, T/W 1.70) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.7 % than quadplane (rule > 3 %) | 1/1/1 |
| 15 °C, 2000 m (trim) | cruise endurance (min) ↑ | 67.5 (hover 1224 W, T/W 1.64) | 66.2 (hover 1164 W, T/W 1.55) | 65.7 (hover 1071 W, T/W 1.57) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 2.0 % than quadplane (rule > 3 %) | 1/1/1 |
| 15 °C, 3000 m (trim) | cruise endurance (min) ↑ | 66.1 (hover 1298 W, T/W 1.52) | 64.4 (hover 1235 W, T/W 1.42) | 64.7 (hover 1135 W, T/W 1.44) | tie (tilt-2p2, tailsitter, quadplane) | tilt-2p2 better by 2.2 % than tailsitter-quad (rule > 3 %) | 1/1/1 |
| 25 °C, 0 m (trim) | cruise endurance (min) ↑ | 70.8 (hover 1112 W, T/W 1.96) | 69.7 (hover 1056 W, T/W 1.88) | 68.2 (hover 973 W, T/W 1.90) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.6 % than quadplane (rule > 3 %) | 1/1/1 |
| 25 °C, 1000 m (trim) | cruise endurance (min) ↑ | 71.4 (hover 1175 W, T/W 1.85) | 70.1 (hover 1117 W, T/W 1.74) | 69.0 (hover 1028 W, T/W 1.76) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.8 % than quadplane (rule > 3 %) | 1/1/1 |
| 25 °C, 2000 m (trim) | cruise endurance (min) ↑ | 70.8 (hover 1244 W, T/W 1.71) | 69.3 (hover 1183 W, T/W 1.60) | 68.9 (hover 1088 W, T/W 1.62) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 2.3 % than quadplane (rule > 3 %) | 1/1/1 |
| 25 °C, 3000 m (trim) | cruise endurance (min) ↑ | 69.3 (hover 1319 W, T/W 1.58) | 67.1 (hover 1255 W, T/W 1.46) | 67.6 (hover 1153 W, T/W 1.48) | tie (tilt-2p2, tailsitter) | tilt-2p2 better by 2.5 % than tailsitter-quad (rule > 3 %) | 1/1/1 |
| 40 °C, 0 m (trim) | cruise endurance (min) ↑ | 74.7 (hover 1137 W, T/W 2.01) | 73.4 (hover 1081 W, T/W 1.95) | 71.7 (hover 995 W, T/W 1.96) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.9 % than quadplane (rule > 3 %) | 1/1/1 |
| 40 °C, 1000 m (trim) | cruise endurance (min) ↑ | 75.0 (hover 1202 W, T/W 1.93) | 73.4 (hover 1143 W, T/W 1.79) | 72.3 (hover 1051 W, T/W 1.80) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.1 % than quadplane (rule > 3 %) | 1/1/1 |
| 40 °C, 2000 m (trim) | cruise endurance (min) ↑ | 74.1 (hover 1273 W, T/W 1.78) | 72.2 (hover 1211 W, T/W 1.64) | 71.9 (hover 1113 W, T/W 1.65) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.7 % than quadplane (rule > 3 %) | 1/1/1 |
| 40 °C, 3000 m (trim) | cruise endurance (min) ↑ | 72.1 (hover 1349 W, T/W 1.63) | 69.5 (hover 1284 W, T/W 1.49) | 70.2 (hover 1180 W, T/W 1.50) | tie (tilt-2p2, tailsitter) | tilt-2p2 better by 2.7 % than tailsitter-quad (rule > 3 %) | 1/1/1 |
| -10 °C 0 m, transition-test calm + w90 | pass rate (validate.js criteria) ↑ | 4/4 | 4/4 | 2/4 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |
| 40 °C 0 m, transition-test calm + w90 | pass rate (validate.js criteria) ↑ | 4/4 | 4/4 | 2/4 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |
| 15 °C 2000 m, transition-test calm + w90 | pass rate (validate.js criteria) ↑ | 4/4 | 4/4 | 0/4 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |
| 40 °C 2000 m, transition-test calm + w90 | pass rate (validate.js criteria) ↑ | 4/4 | 4/4 | 0/4 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |
| 40 °C 3000 m, transition-test calm + w90 | pass rate (validate.js criteria) ↑ | 4/4 | 4/4 | 1/4 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |

- -10 °C, 0 m (trim): tilt-2p2: T/W 1.52 < 1.8; quadplane: T/W 1.50 < 1.8; tailsitter: T/W 1.54 < 1.8
- -10 °C, 1000 m (trim): tilt-2p2: T/W 1.43 < 1.8; quadplane: T/W 1.41 < 1.8; tailsitter: T/W 1.45 < 1.8
- -10 °C, 2000 m (trim): tilt-2p2: T/W 1.35 < 1.8; quadplane: T/W 1.32 < 1.8; tailsitter: T/W 1.35 < 1.8
- -10 °C, 3000 m (trim): tilt-2p2: T/W 1.27 < 1.8; quadplane: T/W 1.23 < 1.8; tailsitter: T/W 1.26 < 1.8
- 0 °C, 0 m (trim): tilt-2p2: T/W 1.69 < 1.8; quadplane: T/W 1.64 < 1.8; tailsitter: T/W 1.68 < 1.8
- 0 °C, 1000 m (trim): tilt-2p2: T/W 1.59 < 1.8; quadplane: T/W 1.54 < 1.8; tailsitter: T/W 1.57 < 1.8
- 0 °C, 2000 m (trim): tilt-2p2: T/W 1.49 < 1.8; quadplane: T/W 1.43 < 1.8; tailsitter: T/W 1.46 < 1.8
- 0 °C, 3000 m (trim): tilt-2p2: T/W 1.39 < 1.8; quadplane: T/W 1.32 < 1.8; tailsitter: T/W 1.35 < 1.8
- 15 °C, 1000 m (trim): tilt-2p2: T/W 1.77 < 1.8; quadplane: T/W 1.68 < 1.8; tailsitter: T/W 1.70 < 1.8
- 15 °C, 2000 m (trim): tilt-2p2: T/W 1.64 < 1.8; quadplane: T/W 1.55 < 1.8; tailsitter: T/W 1.57 < 1.8
- 15 °C, 3000 m (trim): tilt-2p2: T/W 1.52 < 1.8; quadplane: T/W 1.42 < 1.8; tailsitter: T/W 1.44 < 1.8
- 25 °C, 1000 m (trim): quadplane: T/W 1.74 < 1.8; tailsitter: T/W 1.76 < 1.8
- 25 °C, 2000 m (trim): tilt-2p2: T/W 1.71 < 1.8; quadplane: T/W 1.60 < 1.8; tailsitter: T/W 1.62 < 1.8
- 25 °C, 3000 m (trim): tilt-2p2: T/W 1.58 < 1.8; quadplane: T/W 1.46 < 1.8; tailsitter: T/W 1.48 < 1.8
- 40 °C, 1000 m (trim): quadplane: T/W 1.79 < 1.8
- 40 °C, 2000 m (trim): tilt-2p2: T/W 1.78 < 1.8; quadplane: T/W 1.64 < 1.8; tailsitter: T/W 1.65 < 1.8
- 40 °C, 3000 m (trim): tilt-2p2: T/W 1.63 < 1.8; quadplane: T/W 1.49 < 1.8; tailsitter: T/W 1.50 < 1.8

**G7 trim detail**

| condition | design | hover W | cruise W | T/W | cell A / rating | endurance min | ref. mission Wh | margin % | peak pack °C (full-endurance mission) | V_s m/s | fails |
|---|---|---|---|---|---|---|---|---|---|---|---|
| -10 °C 0 m | tilt-2p2 | 1050 | 224 | 1.52 ✗ | 32.8/45 | 45.9 | 187.7 | 7 | -1.2 | 11.1 | SKY3-009a |
| -10 °C 1000 m | tilt-2p2 | 1109 | 216 | 1.43 ✗ | 31.2/45 | 42.1 | 183.1 | -0 | -0.9 | 12.0 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | tilt-2p2 | 1174 | 211 | 1.35 ✗ | 29.4/45 | 37.4 | 180.7 | -9 | -0.4 | 12.1 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | tilt-2p2 | 1245 | 209 | 1.27 ✗ | 27.7/45 | 31.8 | 180.8 | -19 | 0.2 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | tilt-2p2 | 1068 | 221 | 1.69 ✗ | 36.4/45 | 60.0 | 186.0 | 35 | 6.9 | 10.8 | SKY3-009a |
| 0 °C 1000 m | tilt-2p2 | 1128 | 214 | 1.59 ✗ | 34.3/45 | 60.4 | 182.1 | 36 | 7.1 | 11.6 | SKY3-009a |
| 0 °C 2000 m | tilt-2p2 | 1195 | 210 | 1.49 ✗ | 32.2/45 | 58.7 | 180.5 | 33 | 7.5 | 13.0 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | tilt-2p2 | 1266 | 209 | 1.39 ✗ | 30.1/45 | 55.2 | 181.1 | 26 | 8.0 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | tilt-2p2 | 1094 | 218 | 1.89 | 40.5/45 | 67.1 | 184.0 | 49 | 19.8 | 11.3 | — |
| 15 °C 1000 m | tilt-2p2 | 1157 | 212 | 1.77 ✗ | 37.9/45 | 67.8 | 181.1 | 50 | 20.0 | 12.1 | SKY3-009a |
| 15 °C 2000 m | tilt-2p2 | 1224 | 210 | 1.64 ✗ | 35.3/45 | 67.5 | 180.6 | 50 | 20.3 | 12.7 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | tilt-2p2 | 1298 | 210 | 1.52 ✗ | 32.8/45 | 66.1 | 182.1 | 47 | 20.7 | 13.6 | SKY3-008 SKY3-009a |
| 25 °C 0 m | tilt-2p2 | 1112 | 216 | 1.96 | 41.9/45 | 70.8 | 183.0 | 56 | 28.9 | 11.6 | — |
| 25 °C 1000 m | tilt-2p2 | 1175 | 211 | 1.85 | 39.6/45 | 71.4 | 180.7 | 57 | 29.0 | 12.1 | — |
| 25 °C 2000 m | tilt-2p2 | 1244 | 209 | 1.71 ✗ | 36.8/45 | 70.8 | 180.8 | 56 | 29.3 | 13.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | tilt-2p2 | 1319 | 210 | 1.58 ✗ | 34.0/45 | 69.3 | 183.1 | 53 | 29.6 | 13.7 | SKY3-008 SKY3-009a |
| 40 °C 0 m | tilt-2p2 | 1137 | 214 | 2.01 | 42.9/45 | 74.7 | 181.7 | 64 | 42.9 | 11.9 | — |
| 40 °C 1000 m | tilt-2p2 | 1202 | 210 | 1.93 | 41.2/45 | 75.0 | 180.5 | 64 | 43.0 | 12.6 | — |
| 40 °C 2000 m | tilt-2p2 | 1273 | 209 | 1.78 ✗ | 38.1/45 | 74.1 | 181.4 | 62 | 43.2 | 13.3 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | tilt-2p2 | 1349 | 212 | 1.63 ✗ | 35.0/45 | 72.1 | 184.7 | 58 | 43.5 | 14.1 | SKY3-008 SKY3-009a |
| -10 °C 0 m | quadplane | 997 | 230 | 1.50 ✗ | 28.7/45 | 47.8 | 191.5 | 10 | -1.4 | 11.2 | SKY3-009a |
| -10 °C 1000 m | quadplane | 1054 | 222 | 1.41 ✗ | 27.1/45 | 45.8 | 186.7 | 7 | -1.2 | 11.5 | SKY3-009a |
| -10 °C 2000 m | quadplane | 1116 | 218 | 1.32 ✗ | 25.5/45 | 41.1 | 184.6 | -2 | -0.8 | 12.6 | SKY3-001 SKY3-009a |
| -10 °C 3000 m | quadplane | 1184 | 217 | 1.23 ✗ | 23.8/45 | 35.5 | 185.4 | -13 | -0.2 | 13.4 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | quadplane | 1014 | 227 | 1.64 ✗ | 31.4/45 | 59.3 | 189.7 | 33 | 6.7 | 11.3 | SKY3-009a |
| 0 °C 1000 m | quadplane | 1072 | 221 | 1.54 ✗ | 29.4/45 | 60.0 | 185.8 | 35 | 6.9 | 12.1 | SKY3-009a |
| 0 °C 2000 m | quadplane | 1136 | 217 | 1.43 ✗ | 27.4/45 | 59.4 | 184.5 | 34 | 7.2 | 12.7 | SKY3-009a |
| 0 °C 3000 m | quadplane | 1204 | 218 | 1.32 ✗ | 25.5/45 | 56.2 | 186.2 | 28 | 7.7 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | quadplane | 1040 | 224 | 1.81 | 34.3/45 | 66.1 | 187.7 | 47 | 19.7 | 11.6 | — |
| 15 °C 1000 m | quadplane | 1099 | 219 | 1.68 ✗ | 31.9/45 | 66.7 | 184.9 | 48 | 19.9 | 12.2 | SKY3-009a |
| 15 °C 2000 m | quadplane | 1164 | 217 | 1.55 ✗ | 29.5/45 | 66.2 | 184.9 | 47 | 20.1 | 13.3 | SKY3-009a |
| 15 °C 3000 m | quadplane | 1235 | 219 | 1.42 ✗ | 27.3/45 | 64.4 | 187.9 | 43 | 20.5 | 14.1 | SKY3-008 SKY3-009a |
| 25 °C 0 m | quadplane | 1056 | 222 | 1.88 | 35.6/45 | 69.7 | 186.6 | 54 | 28.8 | 11.8 | — |
| 25 °C 1000 m | quadplane | 1117 | 218 | 1.74 ✗ | 33.0/45 | 70.1 | 184.6 | 55 | 28.9 | 12.6 | SKY3-009a |
| 25 °C 2000 m | quadplane | 1183 | 217 | 1.60 ✗ | 30.4/45 | 69.3 | 185.4 | 53 | 29.2 | 13.3 | SKY3-009a |
| 25 °C 3000 m | quadplane | 1255 | 220 | 1.46 ✗ | 27.9/45 | 67.1 | 189.2 | 49 | 29.5 | 14.1 | SKY3-008 SKY3-009a |
| 40 °C 0 m | quadplane | 1081 | 220 | 1.95 | 36.8/45 | 73.4 | 185.4 | 61 | 42.8 | 12.1 | — |
| 40 °C 1000 m | quadplane | 1143 | 217 | 1.79 ✗ | 33.9/45 | 73.4 | 184.5 | 61 | 42.9 | 13.1 | SKY3-009a |
| 40 °C 2000 m | quadplane | 1211 | 218 | 1.64 ✗ | 31.1/45 | 72.2 | 186.5 | 59 | 43.1 | 13.6 | SKY3-009a |
| 40 °C 3000 m | quadplane | 1284 | 222 | 1.49 ✗ | 28.4/45 | 69.5 | 191.6 | 53 | 43.4 | 14.4 | SKY3-008 SKY3-009a |
| -10 °C 0 m | tailsitter | 919 | 240 | 1.54 ✗ | 27.3/45 | 49.8 | 198.1 | 14 | -1.6 | 12.4 | SKY3-009a |
| -10 °C 1000 m | tailsitter | 971 | 231 | 1.45 ✗ | 25.8/45 | 48.8 | 192.5 | 12 | -1.5 | 13.1 | SKY3-009a |
| -10 °C 2000 m | tailsitter | 1027 | 225 | 1.35 ✗ | 24.2/45 | 46.9 | 189.1 | 9 | -1.2 | 14.0 | SKY3-008 SKY3-009a |
| -10 °C 3000 m | tailsitter | 1088 | 222 | 1.26 ✗ | 22.6/45 | 42.5 | 188.2 | 0 | -0.8 | 14.9 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | tailsitter | 935 | 237 | 1.68 ✗ | 29.7/45 | 58.1 | 196.2 | 31 | 6.5 | 12.6 | SKY3-009a |
| 0 °C 1000 m | tailsitter | 988 | 229 | 1.57 ✗ | 27.8/45 | 59.2 | 191.2 | 33 | 6.6 | 13.4 | SKY3-009a |
| 0 °C 2000 m | tailsitter | 1045 | 224 | 1.46 ✗ | 26.0/45 | 59.4 | 188.5 | 34 | 6.9 | 14.3 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | tailsitter | 1107 | 222 | 1.35 ✗ | 24.1/45 | 58.5 | 188.5 | 32 | 7.2 | 15.2 | SKY3-008 SKY3-009a |
| 15 °C 0 m | tailsitter | 958 | 233 | 1.84 | 32.2/45 | 64.6 | 193.6 | 44 | 19.6 | 12.9 | — |
| 15 °C 1000 m | tailsitter | 1012 | 226 | 1.70 ✗ | 30.0/45 | 65.6 | 189.8 | 46 | 19.7 | 13.8 | SKY3-009a |
| 15 °C 2000 m | tailsitter | 1071 | 223 | 1.57 ✗ | 27.8/45 | 65.7 | 188.2 | 46 | 19.9 | 14.6 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | tailsitter | 1135 | 222 | 1.44 ✗ | 25.6/45 | 64.7 | 189.4 | 44 | 20.2 | 15.6 | SKY3-008 SKY3-009a |
| 25 °C 0 m | tailsitter | 973 | 231 | 1.90 | 33.3/45 | 68.2 | 192.3 | 51 | 28.7 | 13.2 | — |
| 25 °C 1000 m | tailsitter | 1028 | 225 | 1.76 ✗ | 30.9/45 | 69.0 | 189.1 | 52 | 28.8 | 14.0 | SKY3-009a |
| 25 °C 2000 m | tailsitter | 1088 | 222 | 1.62 ✗ | 28.5/45 | 68.9 | 188.2 | 52 | 29.0 | 14.9 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | tailsitter | 1153 | 223 | 1.48 ✗ | 26.2/45 | 67.6 | 190.2 | 50 | 29.2 | 15.9 | SKY3-008 SKY3-009a |
| 40 °C 0 m | tailsitter | 995 | 228 | 1.96 | 34.3/45 | 71.7 | 190.8 | 58 | 42.7 | 13.5 | — |
| 40 °C 1000 m | tailsitter | 1051 | 224 | 1.80 | 31.7/45 | 72.3 | 188.4 | 59 | 42.8 | 14.4 | — |
| 40 °C 2000 m | tailsitter | 1113 | 222 | 1.65 ✗ | 29.1/45 | 71.9 | 188.6 | 58 | 43.0 | 15.3 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | tailsitter | 1180 | 225 | 1.50 ✗ | 26.6/45 | 70.2 | 191.9 | 55 | 43.2 | 16.3 | SKY3-008 SKY3-009a |

**G7 flown corners**

| condition | design | passes | mean energy Wh (completed runs) | steady hover W (calm / w90) | max alt loss m | peak pack °C | failures |
|---|---|---|---|---|---|---|---|
| -10 °C 0 m | tilt-2p2 | 4/4 | 20.6 (4) | 1052 / 1364 | 0.43 | -4.1 | — |
| -10 °C 0 m | quadplane | 4/4 | 20.3 (4) | 998 / 1303 | 0.48 | -3.6 | — |
| -10 °C 0 m | tailsitter | 2/4 | 18.8 (4) | 926 / 842 | 2.06 | -6.3 | back-stall, back-balloon |
| 40 °C 0 m | tilt-2p2 | 4/4 | 21.9 (4) | 1141 / 1422 | 0.80 | 41.5 | — |
| 40 °C 0 m | quadplane | 4/4 | 21.1 (4) | 1088 / 1266 | 0.32 | 41.5 | — |
| 40 °C 0 m | tailsitter | 2/4 | 20.2 (4) | 1005 / 913 | 2.98 | 41.2 | back-stall |
| 15 °C 2000 m | tilt-2p2 | 4/4 | 23.7 (4) | 1228 / 1502 | 1.12 | 18.2 | — |
| 15 °C 2000 m | quadplane | 4/4 | 22.6 (4) | 1177 / 1271 | 0.29 | 18.1 | — |
| 15 °C 2000 m | tailsitter | 0/4 | 22.2 (4) | 1085 / 989 | 3.12 | 17.5 | back-stall, back-alt-loss |
| 40 °C 2000 m | tilt-2p2 | 4/4 | 24.8 (4) | 1277 / 1552 | 0.40 | 41.9 | — |
| 40 °C 2000 m | quadplane | 4/4 | 23.5 (4) | 1221 / 1292 | 0.30 | 41.8 | — |
| 40 °C 2000 m | tailsitter | 0/4 | 23.3 (4) | 1131 / 1034 | 3.93 | 41.6 | back-stall, back-alt-loss |
| 40 °C 3000 m | tilt-2p2 | 4/4 | 26.7 (4) | 1354 / 1637 | 0.53 | 42.2 | — |
| 40 °C 3000 m | quadplane | 4/4 | 25.3 (4) | 1304 / 1332 | 0.34 | 42.1 | — |
| 40 °C 3000 m | tailsitter | 1/4 | 25.1 (4) | 1207 / 1108 | 2.84 | 41.8 | back-stall |

## G8 — Wind envelope (transition mission)

**Question.** Up to which mean wind does each design complete the transition mission from every direction, and how heading-sensitive is it?

**Method.** transition-test (30 s cruise at the design speed) with mean wind from 0/45/90/135/180°, Dryden turbulence 'auto' (MIL-HDBK-1797 intensity from the mean wind), seeds 0/5/9 (common random numbers); validate.js pass criteria

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| 0 m/s, calm × 3 seeds | pass rate (validate.js criteria) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |
| 3 m/s, 5 directions × 3 seeds | pass rate (validate.js criteria) ↑ | 15/15 | 15/15 | 12/15 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) | 15/15/15 |
| 5 m/s, 5 directions × 3 seeds | pass rate (validate.js criteria) ↑ | 15/15 | 15/15 | 10/15 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) | 15/15/15 |
| 6.5 m/s, 5 directions × 3 seeds | pass rate (validate.js criteria) ↑ | 15/15 | 15/15 | 3/15 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) | 15/15/15 |
| 8 m/s, 5 directions × 3 seeds | pass rate (validate.js criteria) ↑ | 14/15 | 15/15 | 2/15 | tie (quadplane, tilt-2p2) | 100 % vs 93 % (95 % CI [80 %, 100 %] vs [70 %, 99 %], overlap) | 15/15/15 |
| 10 m/s, 5 directions × 3 seeds | pass rate (validate.js criteria) ↑ | 14/15 | 12/15 | 0/15 | tie (tilt-2p2, quadplane) | 93 % vs 80 % (95 % CI [70 %, 99 %] vs [55 %, 93 %], overlap) | 15/15/15 |
| 12 m/s, 5 directions × 3 seeds | pass rate (validate.js criteria) ↑ | 10/15 | 2/15 | 0/15 | tilt-2p2 | 67 % vs 13 % (95 % CI [42 %, 85 %] vs [4 %, 38 %], disjoint) | 15/15/15 |
| wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) ↑ | 10 | 10 | 3 | tie (tilt-2p2, quadplane) | 10 vs 10 m/s (0 grid steps) | 93/93/93 |
| 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) ↓ | 0.32 [0.04–0.73] | 0.20 [0.00–0.52] | 2.12 [0.14–5.43] | tie (quadplane, tilt-2p2, tailsitter) | 0.20 vs 0.32 (36 % better; spreads [0.00, 0.52] vs [0.04, 0.73] overlap) | 15/15/15 |
| 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) ↓ | 0.29 [0.00–0.80] | 0.34 [0.02–1.18] | 2.11 [0.04–3.37] | tie (tilt-2p2, quadplane, tailsitter) | 0.29 vs 0.34 (15 % better; spreads [0.00, 0.80] vs [0.02, 1.18] overlap) | 15/15/7 |
| 6.5 m/s: worst touchdown speed | touchdown speed (m/s) ↓ | 0.62 [0.45–0.83] | 0.59 [0.45–0.85] | 0.61 [0.52–0.72] | tie (quadplane, tailsitter, tilt-2p2) | 0.59 vs 0.61 (4 % better; spreads [0.45, 0.85] vs [0.52, 0.72] overlap) | 15/15/15 |
| 6.5 m/s: mission energy (mean over the completed runs, directions × seeds) | transition-test energy (Wh) ↓ | 20.2 (15/15 completed) | 19.3 (15/15 completed) | 18.9 (15/15 completed) | tie (tailsitter, quadplane) | tailsitter-quad better by 2.3 % than quadplane (rule > 3 %) | 1/1/1 |

**G8 passes by wind and direction**

| design | wind m/s | 0° | 45° | 90° | 135° | 180° | worst direction |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0 | 3/3 | · | · | · | · | 0° |
| tilt-2p2 | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| tilt-2p2 | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| tilt-2p2 | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| tilt-2p2 | 8 | 3/3 | 3/3 | 3/3 | 2/3 | 3/3 | 135° |
| tilt-2p2 | 10 | 3/3 | 3/3 | 2/3 | 3/3 | 3/3 | 90° |
| tilt-2p2 | 12 | 3/3 | 2/3 | 1/3 | 2/3 | 2/3 | 90° |
| quadplane | 0 | 3/3 | · | · | · | · | 0° |
| quadplane | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| quadplane | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| quadplane | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| quadplane | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| quadplane | 10 | 2/3 | 2/3 | 3/3 | 3/3 | 2/3 | 0° |
| quadplane | 12 | 0/3 | 0/3 | 1/3 | 1/3 | 0/3 | 0° |
| tailsitter | 0 | 3/3 | · | · | · | · | 0° |
| tailsitter | 3 | 2/3 | 3/3 | 2/3 | 2/3 | 3/3 | 0° |
| tailsitter | 5 | 3/3 | 1/3 | 1/3 | 3/3 | 2/3 | 45° |
| tailsitter | 6.5 | 1/3 | 1/3 | 0/3 | 0/3 | 1/3 | 90° |
| tailsitter | 8 | 1/3 | 0/3 | 0/3 | 1/3 | 0/3 | 45° |
| tailsitter | 10 | 0/3 | 0/3 | 0/3 | 0/3 | 0/3 | 0° |
| tailsitter | 12 | 0/3 | 0/3 | 0/3 | 0/3 | 0/3 | 0° |

**G8 mean metrics by wind (all directions and seeds)**

| design | wind m/s | energy Wh (completed runs) | front + back s | max alt loss m | td speed m/s | td pos err m | max load g | quad-chutes | crashes |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0 | 22.0 | 15.0 | 0.41 | 0.66 | 1.28 | 1.40 | 0 | 0 |
| tilt-2p2 | 3 | 21.2 | 14.9 | 0.45 | 0.72 | 1.26 | 1.41 | 0 | 0 |
| tilt-2p2 | 5 | 20.5 | 14.5 | 0.60 | 0.77 | 1.26 | 1.58 | 0 | 0 |
| tilt-2p2 | 6.5 | 20.2 | 14.2 | 0.73 | 0.83 | 1.22 | 1.77 | 0 | 0 |
| tilt-2p2 | 8 | 21.5 | 14.1 | 0.92 | 0.83 | 1.22 | 1.78 | 0 | 0 |
| tilt-2p2 | 10 | 29.7 | 14.9 | 0.80 | 1.23 | 1.67 | 2.51 | 0 | 0 |
| tilt-2p2 | 12 | 48.1 | 13.1 | 1.56 | 3.95 | 1.77 | 2.68 | 0 | 1 |
| quadplane | 0 | 21.2 | 13.4 | 0.35 | 0.60 | 1.31 | 1.41 | 0 | 0 |
| quadplane | 3 | 20.6 | 13.3 | 0.45 | 0.72 | 1.29 | 1.56 | 0 | 0 |
| quadplane | 5 | 19.2 | 13.0 | 0.46 | 0.75 | 1.26 | 1.55 | 0 | 0 |
| quadplane | 6.5 | 19.3 | 12.6 | 0.52 | 0.85 | 1.24 | 1.67 | 0 | 0 |
| quadplane | 8 | 21.7 | 11.4 | 1.52 | 0.74 | 1.27 | 1.67 | 0 | 0 |
| quadplane | 10 | 26.3 | 12.1 | 1.18 | 0.88 | 1.24 | 2.50 | 1 | 0 |
| quadplane | 12 | 30.7 | 12.4 | 2.39 | 1.31 | 1.88 | 2.70 | 6 | 0 |
| tailsitter | 0 | 19.6 | 13.6 | 1.56 | 0.61 | 2.27 | 1.63 | 0 | 0 |
| tailsitter | 3 | 19.3 | 14.2 | 3.34 | 0.69 | 1.34 | 1.78 | 0 | 0 |
| tailsitter | 5 | 19.0 | 14.1 | 3.98 | 0.67 | 1.34 | 1.98 | 0 | 0 |
| tailsitter | 6.5 | 18.9 | 14.1 | 5.43 | 0.72 | 1.28 | 2.05 | 0 | 0 |
| tailsitter | 8 | 19.9 | 13.7 | 3.82 | 0.77 | 1.27 | 2.19 | 0 | 0 |
| tailsitter | 10 | 22.2 | 15.2 | 3.37 | 0.74 | 1.01 | 2.30 | 0 | 0 |
| tailsitter | 12 | 36.5 | 10.4 | 7.97 | 1.09 | 4.89 | 2.20 | 1 | 3 |

**G8 heading sensitivity (per-direction means)**

| design | wind m/s | energy range Wh | energy spread | alt-loss range m | worst alt-loss direction |
|---|---|---|---|---|---|
| tilt-2p2 | 3 | 20.1–22.6 | 12 % | 0.17–0.33 | 180° |
| tilt-2p2 | 5 | 18.3–23.1 | 26 % | 0.13–0.40 | 180° |
| tilt-2p2 | 6.5 | 16.8–24.0 | 43 % | 0.14–0.43 | 180° |
| tilt-2p2 | 8 | 16.4–27.3 | 66 % | 0.09–0.55 | 135° |
| tilt-2p2 | 10 | 17.1–51.3 | 200 % | 0.14–0.53 | 135° |
| tilt-2p2 | 12 | 19.3–110.7 | 475 % | 0.19–1.06 | 180° |
| quadplane | 3 | 19.2–22.9 | 19 % | 0.09–0.28 | 180° |
| quadplane | 5 | 16.9–22.3 | 32 % | 0.02–0.31 | 180° |
| quadplane | 6.5 | 15.9–23.6 | 48 % | 0.05–0.39 | 180° |
| quadplane | 8 | 15.6–27.3 | 75 % | 0.07–0.67 | 90° |
| quadplane | 10 | 16.4–37.2 | 127 % | 0.09–0.71 | 90° |
| quadplane | 12 | 19.4–45.2 | 132 % | 0.11–0.95 | 45° |
| tailsitter | 3 | 18.8–19.7 | 5 % | 1.04–2.16 | 135° |
| tailsitter | 5 | 18.0–19.8 | 10 % | 1.47–2.73 | 90° |
| tailsitter | 6.5 | 17.3–20.4 | 18 % | 0.95–2.79 | 180° |
| tailsitter | 8 | 17.6–21.0 | 19 % | 1.75–3.56 | 90° |
| tailsitter | 10 | 18.1–23.2 | 28 % | 2.15–3.21 | 45° |
| tailsitter | 12 | 36.5–36.5 | 0 % | 4.15–4.15 | 90° |

**G8 instant back hand-over (not scored)**

| design | condition | instant hand-overs | failing only on the (null) back-transition checks | following hover-phase alt loss / gain m (worst) | pass: scored → if the hover excursion < 3 m stood in (back-stall unmeasurable) |
|---|---|---|---|---|---|
| quadplane | 10 m/s from 0° | 1/3 | 1 | 0.3 / 0.7 | 2/3 → 3/3 |
| quadplane | 10 m/s from 45° | 1/3 | 1 | 1.3 / 0.0 | 2/3 → 3/3 |
| quadplane | 12 m/s from 0° | 3/3 | 3 | 1.8 / 2.7 | 0/3 → 3/3 |
| quadplane | 12 m/s from 45° | 1/3 | 1 | 0.3 / 0.1 | 0/3 → 1/3 |
| quadplane | 12 m/s from 90° | 1/3 | 1 | 2.0 / 0.3 | 1/3 → 2/3 |

No back phase exists when the hover loop takes over in the step the back transition starts (ground speed already below vHover in a head wind of about the cruise airspeed). validate.js then scores back-alt-loss, back-balloon, back-stall and transitions on null metrics. The scored pass rates above keep that rule; this table only shows how many failures depend on it.

## G9 — Hover position hold in wind and gusts

**Question.** How well does each design hold position in hover with mean wind plus a discrete gust, and up to which wind does it stay within 2 m?

**Method.** hover-gust mission (40 s hover hold, validate.js gust case) with mean wind from 0/90/180°, Dryden 'auto', a 1-cosine gust of 0 / 3.5 / 6 m/s at t = 25 s for 3 s from the wind direction; seeds 0/5; hold error over the hold = controller (navigation estimate vs the hold point, design-dependent) and true (adds the GNSS/EKF drift)

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) ↑ | 8 | 10 | 6.5 | tie (quadplane, tilt-2p2) | 10 vs 8 m/s (1 grid step) | 32/32/32 |
| max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) ↑ | 8 | 8 | 4 | tie (tilt-2p2, quadplane) | 8 vs 8 m/s (0 grid steps) | 36/36/36 |
| max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) ↑ | 6.5 | 8 | 4 | tie (quadplane, tilt-2p2) | 8 vs 6.5 m/s (1 grid step) | 36/36/36 |
| 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) ↓ | 0.33 [0.23–0.51] | 0.34 [0.24–0.57] | 1.00 [0.37–2.07] | tie (tilt-2p2, quadplane, tailsitter) | 0.33 vs 0.34 (2 % better; spreads [0.23, 0.51] vs [0.24, 0.57] overlap) | 6/6/6 |
| 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) ↓ | 6.61 [0.32–29.63] | 1.34 [0.35–3.22] | 62.99 [0.52–185.55] | tie (quadplane, tilt-2p2, tailsitter) | 1.34 vs 6.61 (80 % better; spreads [0.35, 3.22] vs [0.32, 29.63] overlap) | 6/6/3 |
| 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) ↓ | 0.52 [0.23–1.23] | 0.40 [0.23–0.71] | 2.38 [0.77–4.35] | tie (quadplane, tilt-2p2) | 0.40 vs 0.52 (23 % better; spreads [0.23, 0.71] vs [0.23, 1.23] overlap) | 6/6/6 |
| hold < 2 m (controller), all conditions | hold success rate ↑ | 80/104 | 93/104 | 57/104 | tie (quadplane, tilt-2p2) | 89 % vs 77 % (95 % CI [82 %, 94 %] vs [68 %, 84 %], overlap) | 104/104/104 |

**G9 controller hold error, mean of max over the hold (m) [worst]**

| design | wind m/s | gust 0 | gust 3.5 | gust 6 |
|---|---|---|---|---|
| tilt-2p2 | 0 | 0.27 [0.29] | 0.27 [0.29] | 0.27 [0.29] |
| tilt-2p2 | 4 | 0.27 [0.31] | 0.28 [0.33] | 0.38 [0.64] |
| tilt-2p2 | 6.5 | 0.30 [0.35] | 0.33 [0.51] | 0.52 [1.23] |
| tilt-2p2 | 8 | 0.35 [0.43] | 0.56 [1.56] | 1.51 [5.94] |
| tilt-2p2 | 10 | 5.61 [24.75] | 6.61 [29.63] | 11.87 [59.53] |
| tilt-2p2 | 12 | 47.79 [197.52] ✗1 crash | 31.67 [133.21] ✗1 crash | 37.63 [133.76] ✗1 crash |
| quadplane | 0 | 0.27 [0.31] | 0.27 [0.31] | 0.28 [0.31] |
| quadplane | 4 | 0.27 [0.31] | 0.27 [0.31] | 0.35 [0.49] |
| quadplane | 6.5 | 0.29 [0.35] | 0.34 [0.57] | 0.40 [0.71] |
| quadplane | 8 | 0.34 [0.47] | 0.41 [0.70] | 0.47 [0.78] |
| quadplane | 10 | 1.03 [2.00] | 1.34 [3.22] | 1.25 [2.69] |
| quadplane | 12 | 2.30 [6.25] | 2.02 [4.02] | 2.86 [5.66] |
| tailsitter | 0 | 0.28 [0.30] | 0.28 [0.30] | 0.50 [0.59] |
| tailsitter | 4 | 0.29 [0.34] | 0.50 [0.56] | 0.91 [1.24] |
| tailsitter | 6.5 | 0.46 [0.99] | 1.00 [2.07] | 2.38 [4.35] |
| tailsitter | 8 | 13.13 [34.58] | 16.42 [42.64] | 18.84 [48.37] |
| tailsitter | 10 | 45.69 [133.66] | 62.99 [185.55] | 65.31 [190.57] |
| tailsitter | 12 | 16.38 [31.53] ✗1 crash | 19.36 [37.27] ✗1 crash | 22.50 [42.94] ✗1 crash |

**G9 true hold error (m), max tilt in hover (deg) and mean hover power (W), means**

| design | wind m/s | gust 0: true / tilt / W | gust 3.5: true / tilt / W | gust 6: true / tilt / W |
|---|---|---|---|---|
| tilt-2p2 | 0 | 0.61 / 1.2 / 1093 | 0.61 / 2.2 / 1092 | 0.63 / 4.6 / 1091 |
| tilt-2p2 | 4 | 0.61 / 4.3 / 1077 | 0.64 / 8.0 / 1080 | 0.72 / 12.5 / 1084 |
| tilt-2p2 | 6.5 | 0.65 / 10.2 / 1143 | 0.69 / 13.7 / 1151 | 0.88 / 15.3 / 1162 |
| tilt-2p2 | 8 | 0.72 / 14.8 / 1252 | 0.93 / 16.3 / 1267 | 1.75 / 17.9 / 1277 |
| tilt-2p2 | 10 | 5.68 / 25.9 / 1541 | 6.69 / 26.0 / 1637 | 11.93 / 25.3 / 1655 |
| tilt-2p2 | 12 | 47.74 / 38.2 / 1799 | 31.73 / 34.2 / 1817 | 37.67 / 33.0 / 1839 |
| quadplane | 0 | 0.60 / 1.1 / 1041 | 0.61 / 2.1 / 1040 | 0.63 / 4.4 / 1040 |
| quadplane | 4 | 0.61 / 4.2 / 1006 | 0.64 / 7.6 / 1008 | 0.69 / 11.9 / 1015 |
| quadplane | 6.5 | 0.63 / 9.5 / 1056 | 0.66 / 13.1 / 1065 | 0.75 / 15.9 / 1073 |
| quadplane | 8 | 0.67 / 13.3 / 1190 | 0.77 / 15.9 / 1193 | 0.80 / 21.0 / 1230 |
| quadplane | 10 | 1.33 / 32.4 / 1403 | 1.49 / 32.9 / 1426 | 1.48 / 33.7 / 1429 |
| quadplane | 12 | 2.46 / 41.7 / 1587 | 2.21 / 42.6 / 1614 | 2.99 / 42.9 / 1653 |
| tailsitter | 0 | 0.61 / 1.2 / 963 | 0.64 / 7.6 / 962 | 0.75 / 20.2 / 963 |
| tailsitter | 4 | 0.64 / 18.1 / 962 | 0.74 / 34.3 / 959 | 1.08 / 43.0 / 957 |
| tailsitter | 6.5 | 0.72 / 38.7 / 870 | 1.24 / 44.3 / 868 | 2.53 / 48.6 / 867 |
| tailsitter | 8 | 13.24 / 44.0 / 862 | 16.53 / 47.7 / 866 | 18.97 / 50.2 / 871 |
| tailsitter | 10 | 45.98 / 50.1 / 925 | 63.31 / 50.8 / 908 | 65.58 / 51.8 / 913 |
| tailsitter | 12 | 16.80 / 44.0 / 929 | 19.78 / 44.1 / 937 | 22.76 / 43.9 / 948 |

**G9 max wind for < 2 m hold (≥ 2/3 of seeds from every direction)**

| gust | hold measure | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|---|
| 0 m/s | controller | 8 m/s | 10 m/s | 6.5 m/s |
| 0 m/s | true | 8 m/s | 8 m/s | 6.5 m/s |
| 3.5 m/s | controller | 8 m/s | 8 m/s | 4 m/s |
| 3.5 m/s | true | 8 m/s | 8 m/s | 4 m/s |
| 6 m/s | controller | 6.5 m/s | 8 m/s | 4 m/s |
| 6 m/s | true | 6.5 m/s | 8 m/s | 4 m/s |

## G10 — Turbulence intensity

**Question.** How does turbulence intensity at the operations wind affect transition-mission success and altitude keeping?

**Method.** transition-test at 6.5 m/s mean wind from 0° and 90° with Dryden turbulence none / light / moderate / severe (MIL-HDBK-1797 W20 = 15 / 30 / 45 kt), seeds 0/5/9; validate.js pass criteria

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| turbulence none, 2 dir × 3 seeds | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| turbulence none: worst transition altitude loss | transition altitude loss (m) ↓ | 0.19 [0.00–0.45] | 0.08 [0.00–0.26] | 2.05 [0.68–3.42] | tie (quadplane, tilt-2p2) | 0.08 vs 0.19 (59 % better; spreads [0.00, 0.26] vs [0.00, 0.45] overlap) | 6/6/6 |
| turbulence light, 2 dir × 3 seeds | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 0/6 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| turbulence light: worst transition altitude loss | transition altitude loss (m) ↓ | 0.23 [0.10–0.37] | 0.29 [0.07–0.84] | 2.15 [0.49–4.29] | tie (tilt-2p2, quadplane) | 0.23 vs 0.29 (21 % better; spreads [0.10, 0.37] vs [0.07, 0.84] overlap) | 6/6/6 |
| turbulence moderate, 2 dir × 3 seeds | pass rate (validate.js criteria) ↑ | 4/6 | 5/6 | 0/6 | tie (quadplane, tilt-2p2) | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) | 6/6/6 |
| turbulence moderate: worst transition altitude loss | transition altitude loss (m) ↓ | 0.59 [0.43–0.96] | 0.45 [0.11–0.81] | 3.16 [1.14–6.58] | tie (quadplane, tilt-2p2) | 0.45 vs 0.59 (25 % better; spreads [0.11, 0.81] vs [0.43, 0.96] overlap) | 6/6/6 |
| turbulence severe, 2 dir × 3 seeds | pass rate (validate.js criteria) ↑ | 0/6 | 1/6 | 0/6 | tie (quadplane, tilt-2p2, tailsitter) | 17 % vs 0 % (95 % CI [3 %, 56 %] vs [0 %, 39 %], overlap) | 6/6/6 |
| turbulence severe: worst transition altitude loss | transition altitude loss (m) ↓ | 0.91 [0.37–1.64] | 0.62 [0.09–0.98] | 4.42 [1.37–11.57] | tie (quadplane, tilt-2p2) | 0.62 vs 0.91 (32 % better; spreads [0.09, 0.98] vs [0.37, 1.64] overlap) | 6/6/6 |

**G10 metrics by turbulence level (means; worst in brackets)**

| design | level | passes | alt loss m | td speed m/s | max load g | quad-chutes | failures |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | none | 6/6 | 0.19 [0.45] | 0.56 [0.64] | 1.39 | 0 | — |
| tilt-2p2 | light | 6/6 | 0.23 [0.37] | 0.57 [0.74] | 1.64 | 0 | — |
| tilt-2p2 | moderate | 4/6 | 0.59 [0.96] | 0.93 [1.76] | 2.27 | 0 | back-stall, touchdown, touchdown-tilt |
| tilt-2p2 | severe | 0/6 | 0.91 [1.64] | 1.19 [2.42] | 2.87 | 0 | touchdown-tilt, load, back-balloon, finished, touchdown, back-stall |
| quadplane | none | 6/6 | 0.08 [0.26] | 0.56 [0.62] | 1.41 | 0 | — |
| quadplane | light | 6/6 | 0.29 [0.84] | 0.59 [0.77] | 1.79 | 0 | — |
| quadplane | moderate | 5/6 | 0.45 [0.81] | 0.61 [0.76] | 2.18 | 0 | back-balloon, back-stall |
| quadplane | severe | 1/6 | 0.62 [0.98] | 0.75 [0.97] | 3.07 | 0 | load, back-balloon, back-stall, front-balloon |
| tailsitter | none | 3/6 | 2.05 [3.42] | 0.57 [0.65] | 1.79 | 0 | back-alt-loss, back-stall |
| tailsitter | light | 0/6 | 2.15 [4.29] | 0.56 [0.61] | 2.07 | 0 | back-stall, back-alt-loss, back-balloon |
| tailsitter | moderate | 0/6 | 3.16 [6.58] | 0.75 [0.88] | 2.58 | 0 | back-stall, load, back-alt-loss, back-balloon |
| tailsitter | severe | 0/6 | 4.42 [11.57] | 0.86 [1.25] | 2.70 | 0 | back-alt-loss, back-stall, load, speed-margin, back-balloon |

## G11 — Model mismatch and sensor quality

**Question.** Does each design still fly when the real aircraft differs from the controller's model, or with worse sensors?

**Method.** plant perturbations of validate.js's mismatch cases (controller keeps the nominal model; realistic sensors) and sensor profiles ideal / realistic / degraded on the nominal plant; each calm (60 s cruise, steady-flight limit-cycle checks as validate.js) and 6.5 m/s from 90° (30 s cruise); seeds 0/5/9 (ideal sensors in calm air are deterministic: one run)

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| plant mass+15% (calm + w90) | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 4/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant thrust−8% (calm + w90) | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant CG 3 cm fwd (calm + w90) | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 2/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant CG 3 cm aft (calm + w90) | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant inertia+20% (calm + w90) | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant inertia−20% (calm + w90) | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| all plant perturbations pooled | pass rate (validate.js criteria) ↑ | 36/36 | 36/36 | 18/36 | tie (tilt-2p2, quadplane) | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) | 36/36/36 |
| sensors ideal (calm + w90) | pass rate (validate.js criteria) ↑ | 4/4 | 4/4 | 1/4 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |
| sensors realistic (calm + w90) | pass rate (validate.js criteria) ↑ | 6/6 | 6/6 | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| sensors degraded (calm + w90) | pass rate (validate.js criteria) ↑ | 5/6 | 4/6 | 0/6 | tie (tilt-2p2, quadplane) | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) | 6/6/6 |

**G11 passes and failing checks**

| case | environment | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|---|
| mass+15% | calm | 3/3 | 3/3 | 3/3 |
| mass+15% | 6.5 m/s cross (90°) | 3/3 | 3/3 | 1/3 (back-stall) |
| thrust−8% | calm | 3/3 | 3/3 | 3/3 |
| thrust−8% | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-alt-loss, back-stall) |
| CG 3 cm fwd | calm | 3/3 | 3/3 | 2/3 (back-alt-loss) |
| CG 3 cm fwd | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-stall, back-balloon) |
| CG 3 cm aft | calm | 3/3 | 3/3 | 3/3 |
| CG 3 cm aft | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-balloon, back-stall) |
| inertia+20% | calm | 3/3 | 3/3 | 3/3 |
| inertia+20% | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-alt-loss, back-stall) |
| inertia−20% | calm | 3/3 | 3/3 | 3/3 |
| inertia−20% | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-alt-loss, back-stall) |
| sensors ideal | calm | 1/1 | 1/1 | 1/1 |
| sensors ideal | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-stall, back-alt-loss) |
| sensors realistic | calm | 3/3 | 3/3 | 3/3 |
| sensors realistic | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-alt-loss, back-stall, back-balloon) |
| sensors degraded | calm | 2/3 (hover-power-std) | 1/3 (hover-power-std) | 0/3 (back-alt-loss, hover-power-std) |
| sensors degraded | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 (back-alt-loss, back-balloon, back-stall) |

## G12 — Single rotor failure

**Question.** What happens when one motor fails (or one prop loses half its blade area) in each flight phase? NOTE: no design has fault detection or fault-tolerant control; this measures the inherent tolerance of airframe + INDI/WLS allocation + quad-chute logic.

**Method.** transition-test (10 s hover so the hover fault fires 5 s into it, 30 s cruise) with a plant-only fault (src/sim/faults.js) on EVERY rotor in turn (each distinct role / side / position), at hover +5 s, front transition +2 s, cruise +10 s, back transition +2 s; 50 % blade-area degradation at hover and cruise; calm and 6.5 m/s from 90°; seeds 0/5; outcome: safe landing (landed — mission end or quad-chute landing — with touchdown ≤ 1.5 m/s and upright ≤ 15°), hard landing (landed upright faster), loss of aircraft (crash, tip-over or not landed)

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| fail hover: every rotor × 2 env × 2 seeds | safe-landing rate ↑ | 2/16 | 4/20 | 0/16 | tie (quadplane, tilt-2p2, tailsitter) | 20 % vs 13 % (95 % CI [8 %, 42 %] vs [3 %, 36 %], overlap) | 16/20/16 |
| fail front: every rotor × 2 env × 2 seeds | safe-landing rate ↑ | 1/16 | 4/20 | 0/16 | tie (quadplane, tilt-2p2, tailsitter) | 20 % vs 6 % (95 % CI [8 %, 42 %] vs [1 %, 28 %], overlap) | 16/20/16 |
| fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate ↑ | 3/16 | 4/20 | 0/16 | tie (quadplane, tilt-2p2, tailsitter) | 20 % vs 19 % (95 % CI [8 %, 42 %] vs [7 %, 43 %], overlap) | 16/20/16 |
| fail back: every rotor × 2 env × 2 seeds | safe-landing rate ↑ | 2/16 | 4/20 | 0/16 | tie (quadplane, tilt-2p2, tailsitter) | 20 % vs 13 % (95 % CI [8 %, 42 %] vs [3 %, 36 %], overlap) | 16/20/16 |
| degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate ↑ | 13/16 | 17/20 | 16/16 | tie (tailsitter, quadplane, tilt-2p2) | 100 % vs 85 % (95 % CI [81 %, 100 %] vs [64 %, 95 %], overlap) | 16/20/16 |
| degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate ↑ | 13/16 | 13/20 | 16/16 | tie (tailsitter, tilt-2p2, quadplane) | 100 % vs 81 % (95 % CI [81 %, 100 %] vs [57 %, 93 %], overlap) | 16/20/16 |
| motor failure, all phases pooled | safe-landing rate ↑ | 8/64 | 16/80 | 0/64 | tie (quadplane, tilt-2p2) | 20 % vs 13 % (95 % CI [13 %, 30 %] vs [6 %, 23 %], overlap) | 64/80/64 |

**G12 outcomes per rotor (safe / hard / loss)**

| design | rotor | fail hover | fail front | fail cruise | fail back | degrade 50% hover | degrade 50% cruise |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0 tilt-R (tilt right) | 1/0/3 | 0/0/4 | 2/0/2 | 1/0/3 | 3/0/1 | 3/0/1 |
| tilt-2p2 | 1 tilt-L (tilt left) | 1/0/3 | 1/0/3 | 1/0/3 | 1/0/3 | 2/0/2 | 2/0/2 |
| tilt-2p2 | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tilt-2p2 | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| quadplane | 0 liftFront-R (lift right) | 0/1/3 | 0/1/3 | 0/1/3 | 0/1/3 | 4/0/0 | 3/0/1 |
| quadplane | 1 liftFront-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| quadplane | 2 liftRear-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 3/0/1 | 0/0/4 |
| quadplane | 3 liftRear-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 2/0/2 | 2/0/2 |
| quadplane | 4 cruise-C (cruise center) | 4/0/0 | 4/0/0 | 4/0/0 | 4/0/0 | 4/0/0 | 4/0/0 |
| tailsitter | 0 upper-R (liftcruise right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailsitter | 1 upper-L (liftcruise left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailsitter | 2 lower-R (liftcruise right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailsitter | 3 lower-L (liftcruise left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |

**G12 consequences (means over landed runs; crash reasons)**

| design | condition | safe / hard / loss | min height AGL m (mean) | td speed m/s | max attitude deg | quad-chutes | crash reasons |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | fail hover | 2/0/14 | 2.6 | 0.57 | 35 | 9 | ground impact at 13.6 m/s in mode land; ground impact at 14.1 m/s in mode back; ground impact at 11.2 m/s in mode hover; ground impact at 11.5 m/s in mode land; ground impact at 14.3 m/s in mode land; ground impact at 15.2 m/s in mode land; ground impact at 6.9 m/s in mode hover; ground impact at 6.7 m/s in mode hover; ground impact at 6.2 m/s in mode hover; ground impact at 7.1 m/s in mode hover; ground impact at 7.0 m/s in mode hover; ground impact at 6.6 m/s in mode hover; ground impact at 7.7 m/s in mode hover; ground impact at 9.8 m/s in mode hover |
| tilt-2p2 | fail front | 1/0/15 | 1.6 | 0.69 | 37 | 14 | ground impact at 11.3 m/s in mode hover; ground impact at 12.9 m/s in mode hover; ground impact at 10.9 m/s in mode hover; ground impact at 8.8 m/s in mode back; ground impact at 12.6 m/s in mode hover; ground impact at 13.6 m/s in mode hover; ground impact at 14.5 m/s in mode hover; ground impact at 8.2 m/s in mode hover; ground impact at 6.5 m/s in mode hover; ground impact at 6.4 m/s in mode land; ground impact at 6.6 m/s in mode hover; ground impact at 6.9 m/s in mode hover; ground impact at 8.3 m/s in mode hover; ground impact at 11.5 m/s in mode back; ground impact at 11.7 m/s in mode back |
| tilt-2p2 | fail cruise | 3/0/13 | 3.9 | 0.61 | 30 | 9 | ground impact at 9.8 m/s in mode back; unplanned ground contact at 4.2 m/s in mode hover; ground impact at 11.6 m/s in mode hover; ground impact at 14.4 m/s in mode land; ground impact at 12.7 m/s in mode hover; ground impact at 8.8 m/s in mode hover; ground impact at 6.9 m/s in mode hover; ground impact at 5.6 m/s in mode land; ground impact at 4.8 m/s in mode hover; ground impact at 5.8 m/s in mode hover; ground impact at 7.9 m/s in mode hover; ground impact at 11.6 m/s in mode back |
| tilt-2p2 | fail back | 2/0/14 | 3.3 | 0.53 | 33 | 4 | ground impact at 14.4 m/s in mode back; ground impact at 13.7 m/s in mode back; ground impact at 10.7 m/s in mode back; ground impact at 13.6 m/s in mode hover; ground impact at 13.5 m/s in mode land; ground impact at 13.4 m/s in mode back; ground impact at 7.0 m/s in mode hover; ground impact at 6.5 m/s in mode hover; ground impact at 5.3 m/s in mode land; ground impact at 9.6 m/s in mode hover; ground impact at 6.6 m/s in mode hover; ground impact at 7.2 m/s in mode hover; ground impact at 11.6 m/s in mode back; ground impact at 11.8 m/s in mode back |
| tilt-2p2 | degrade 50% hover | 13/0/3 | 29.0 | 0.67 | 22 | 0 | inverted near ground |
| tilt-2p2 | degrade 50% cruise | 13/0/3 | 28.9 | 0.68 | 22 | 0 | inverted near ground |
| quadplane | fail hover | 4/1/15 | 5.7 | 1.13 | 34 | 9 | ground impact at 14.6 m/s in mode hover; ground impact at 14.9 m/s in mode hover; ground impact at 10.8 m/s in mode hover; ground impact at 14.8 m/s in mode hover; ground impact at 16.4 m/s in mode hover; ground impact at 13.4 m/s in mode hover; ground impact at 10.6 m/s in mode hover; ground impact at 10.4 m/s in mode hover; ground impact at 11.3 m/s in mode hover; ground impact at 11.4 m/s in mode hover; ground impact at 10.5 m/s in mode hover; ground impact at 10.3 m/s in mode hover; ground impact at 12.8 m/s in mode hover; ground impact at 11.0 m/s in mode hover |
| quadplane | fail front | 4/1/15 | 6.3 | 1.13 | 34 | 18 | ground impact at 16.4 m/s in mode hover; ground impact at 16.7 m/s in mode hover; ground impact at 11.5 m/s in mode hover; ground impact at 16.3 m/s in mode hover; ground impact at 7.3 m/s in mode back; ground impact at 11.4 m/s in mode back; ground impact at 8.3 m/s in mode hover; ground impact at 9.1 m/s in mode hover; ground impact at 8.9 m/s in mode hover; ground impact at 9.3 m/s in mode hover; ground impact at 12.4 m/s in mode land; ground impact at 8.6 m/s in mode back |
| quadplane | fail cruise | 4/1/15 | 5.3 | 1.19 | 32 | 13 | ground impact at 15.9 m/s in mode hover; ground impact at 15.5 m/s in mode hover; ground impact at 11.0 m/s in mode hover; ground impact at 15.4 m/s in mode hover; ground impact at 14.5 m/s in mode hover; ground impact at 9.6 m/s in mode land; ground impact at 13.4 m/s in mode back; ground impact at 10.3 m/s in mode hover; ground impact at 9.9 m/s in mode hover; ground impact at 9.4 m/s in mode hover; ground impact at 8.8 m/s in mode hover; ground impact at 9.3 m/s in mode hover; ground impact at 8.6 m/s in mode hover; ground impact at 12.4 m/s in mode hover; ground impact at 8.6 m/s in mode back |
| quadplane | fail back | 4/1/15 | 8.2 | 1.25 | 31 | 8 | ground impact at 16.0 m/s in mode hover; ground impact at 15.4 m/s in mode hover; ground impact at 11.2 m/s in mode hover; ground impact at 14.5 m/s in mode hover; ground impact at 16.9 m/s in mode hover; ground impact at 9.9 m/s in mode land; ground impact at 17.1 m/s in mode back; ground impact at 9.2 m/s in mode hover; ground impact at 10.2 m/s in mode hover; ground impact at 8.7 m/s in mode hover; ground impact at 9.4 m/s in mode hover; ground impact at 9.0 m/s in mode hover; ground impact at 12.5 m/s in mode land; ground impact at 8.7 m/s in mode back |
| quadplane | degrade 50% hover | 17/0/3 | 29.1 | 0.63 | 22 | 0 | inverted near ground |
| quadplane | degrade 50% cruise | 13/0/7 | 28.9 | 0.65 | 21 | 0 | inverted near ground |
| tailsitter | fail hover | 0/0/16 | 0.2 | — | 167 | 0 | ground impact at 19.8 m/s in mode hover; ground impact at 21.0 m/s in mode hover; ground impact at 19.5 m/s in mode hover; ground impact at 17.8 m/s in mode hover; ground impact at 13.3 m/s in mode hover; ground impact at 13.7 m/s in mode hover; ground impact at 15.7 m/s in mode hover; ground impact at 16.1 m/s in mode hover; ground impact at 20.2 m/s in mode hover; ground impact at 21.5 m/s in mode hover; ground impact at 20.8 m/s in mode hover; ground impact at 20.4 m/s in mode hover; ground impact at 16.2 m/s in mode hover; ground impact at 14.8 m/s in mode hover |
| tailsitter | fail front | 0/0/16 | 0.2 | — | 175 | 16 | ground impact at 14.0 m/s in mode hover; ground impact at 13.9 m/s in mode hover; ground impact at 17.5 m/s in mode hover; ground impact at 19.3 m/s in mode hover; ground impact at 14.1 m/s in mode hover; ground impact at 14.7 m/s in mode hover; ground impact at 14.5 m/s in mode hover; ground impact at 12.6 m/s in mode hover; ground impact at 12.5 m/s in mode hover; ground impact at 17.6 m/s in mode hover; ground impact at 17.7 m/s in mode hover; ground impact at 14.4 m/s in mode hover; ground impact at 13.4 m/s in mode hover |
| tailsitter | fail cruise | 0/0/16 | 0.2 | — | 178 | 14 | ground impact at 10.7 m/s in mode hover; ground impact at 12.1 m/s in mode hover; ground impact at 20.1 m/s in mode hover; ground impact at 18.7 m/s in mode hover; ground impact at 16.7 m/s in mode hover; ground impact at 12.9 m/s in mode hover; ground impact at 16.8 m/s in mode hover; ground impact at 15.0 m/s in mode hover; ground impact at 11.6 m/s in mode hover; ground impact at 12.0 m/s in mode hover; ground impact at 14.6 m/s in mode hover; ground impact at 16.1 m/s in mode hover; ground impact at 12.8 m/s in mode hover; ground impact at 14.1 m/s in mode hover; ground impact at 14.2 m/s in mode hover |
| tailsitter | fail back | 0/0/16 | 0.3 | — | 179 | 8 | ground impact at 16.7 m/s in mode hover; ground impact at 17.3 m/s in mode hover; ground impact at 19.2 m/s in mode hover; ground impact at 16.0 m/s in mode hover; ground impact at 17.1 m/s in mode hover; ground impact at 15.7 m/s in mode hover; ground impact at 15.8 m/s in mode hover; ground impact at 12.0 m/s in mode hover; ground impact at 11.6 m/s in mode hover; ground impact at 12.6 m/s in mode hover; ground impact at 19.7 m/s in mode hover; ground impact at 21.5 m/s in mode back |
| tailsitter | degrade 50% hover | 16/0/0 | 27.6 | 0.66 | 25 | 0 | — |
| tailsitter | degrade 50% cruise | 16/0/0 | 27.6 | 0.65 | 25 | 0 | — |

**G12 sensitivity (not scored): safe-landing rate if post-touchdown spin-down tip-overs (simulator landed-mode artefact) counted as safe landings**

| condition | tilt-2p2: scored → adjusted (spin-down tip-overs) | quadplane: scored → adjusted (spin-down tip-overs) | tailsitter: scored → adjusted (spin-down tip-overs) |
|---|---|---|---|
| fail hover | 2/16 → 2/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| fail front | 1/16 → 1/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| fail cruise | 3/16 → 3/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| fail back | 2/16 → 2/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| degrade 50% hover | 13/16 → 16/16 (3) | 17/20 → 20/20 (3) | 16/16 → 16/16 (0) |
| degrade 50% cruise | 13/16 → 16/16 (3) | 13/20 → 20/20 (7) | 16/16 → 16/16 (0) |

Spin-down tip-over = crash "inverted near ground" < 3 s after a touchdown whose first contact was soft (≤ 1.5 m/s) and upright (≤ 15°). Re-flown examples with an immediate cut to idle at land detection (PX4 / ArduPilot behaviour) stay upright (max tilt < 1°). The deciding rows above keep the pre-registered outcome classes.

- every fault fired (no run excluded)
- Rates weight every rotor equally (a design with more rotors has more failure cases); the quadplane pusher is one of its five rotors.

## G13 — Battery temperature

**Question.** How much does cold-soaking vs pre-warming the pack cost, and how hot does the pack get hovering in heat?

**Method.** trim: coldEnduranceStudy at −10 and 0 °C (pack cold-soaked at ambient vs pre-warmed to +20 °C, lumped thermal model with self-heating; isothermal for reference); constant-power 5-min hover at 40 °C from full charge (lumped thermal model); flown: hover-endurance 300 s at 40 °C calm (energy sensors), peak simulated pack temperature

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| -10 °C, pack cold-soaked (trim) | cruise endurance (min) ↑ | 58.3 | 57.7 | 56.4 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 |
| -10 °C, pack pre-warmed +20 °C (trim) | cruise endurance (min) ↑ | 60.6 | 59.9 | 58.5 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.3 % than quadplane (rule > 3 %) | 1/1/1 |
| 0 °C, pack cold-soaked (trim) | cruise endurance (min) ↑ | 63.2 | 62.3 | 60.7 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.5 % than quadplane (rule > 3 %) | 1/1/1 |
| 0 °C, pack pre-warmed +20 °C (trim) | cruise endurance (min) ↑ | 64.3 | 63.3 | 61.8 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.5 % than quadplane (rule > 3 %) | 1/1/1 |
| 5-min hover at 40 °C: pack temperature rise (trim) | pack temperature rise (K) ↓ | +5.8 K (peak 45.8 °C, 1137 W) | +5.3 K (peak 45.3 °C, 1081 W) | +4.5 K (peak 44.5 °C, 995 W) | tailsitter | tailsitter-quad better by 17.9 % than quadplane (rule > 3 %) | 1/1/1 |
| 5-min hover at 40 °C: flown pack temperature rise | pack temperature rise (flown) (K) ↓ | 6.7 | 6.1 | 5.2 | tailsitter | tailsitter-quad better by 17.2 % than quadplane (rule > 3 %) | 1/1/1 |

**G13 cold endurance (min) and pack temperature at landing (°C)**

| design | -10 °C soaked | -10 °C pre-warmed | -10 °C isothermal | 0 °C soaked | 0 °C pre-warmed | 0 °C isothermal |
|---|---|---|---|---|---|---|
| tilt-2p2 | 58.3 (land -5 °C) | 60.6 (land -2 °C) | 45.9 | 63.2 (land 4 °C) | 64.3 (land 6 °C) | 60.0 |
| quadplane | 57.7 (land -5 °C) | 59.9 (land -1 °C) | 47.8 | 62.3 (land 4 °C) | 63.3 (land 6 °C) | 59.3 |
| tailsitter | 56.4 (land -4 °C) | 58.5 (land -1 °C) | 49.8 | 60.7 (land 4 °C) | 61.8 (land 7 °C) | 58.1 |

**G13 hot hover (40 °C, 5 min)**

| design | hover W (trim) | trim ΔT K / peak °C | flown peak °C | flown hover W |
|---|---|---|---|---|
| tilt-2p2 | 1137 | 5.8 / 45.8 | 46.7 | 1137 |
| quadplane | 1081 | 5.3 / 45.3 | 46.1 | 1085 |
| tailsitter | 995 | 4.5 / 44.5 | 45.2 | 1003 |
