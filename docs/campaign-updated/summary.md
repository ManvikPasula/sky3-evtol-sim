# Design-comparison campaign (updated physics) — summary

Designs: tilt-2p2, quadplane, tailsitter (tilt-2p2 = main). Code version tag: `campaign-3-ff53b23bee4c`. Generated 2026-12-24T08:23:27.472Z.

Provenance: git d51dd7e90c26, code hash 4db333620b73ab93 (import closure of scripts/campaign.js), node v22.23.5, dt 0.002 s, controller 250 Hz, seeds per group (G8 0/5/9/101/211/307, G9 0/5/101/401, others 0/5/9; quick: first seed); command `node scripts/campaign.js --workers 3 --out docs/campaign-updated`.

Result status of the flown runs (validate.js evaluateRun status, precedence numerical > solver > model domain > mission > operational limit > pass; "D-G1 pass" = mission criteria and no operational-limit violation, DOMAIN-only included): tilt-2p2 pass 405, limit 8, fail 69, domain 515 of 997 (mission criteria 851, D-G1 pass 836, DOMAIN-only 431, limit violation 43); quadplane pass 390, limit 6, fail 119, domain 426 of 941 (mission criteria 773, D-G1 pass 764, DOMAIN-only 374, limit violation 67); tailsitter pass 348, limit 3, fail 460, domain 34 of 845 (mission criteria 365, D-G1 pass 362, DOMAIN-only 14, limit violation 37).

Scoring: D-G1: success = the row criterion (mission criteria / hold < 2 m / safe landing) AND no operational-limit violation (battery over-current, voltage floor, cutoff, temperature, brownout; servo overload; tilt prop strike; structural load factor) AND no numerical / solver failure; DOMAIN-only runs (a rotor-model-domain flag is the only problem) are scored on the criterion, and every decision is re-taken with them counted as failures (value rows: left out) — a row whose decision changes reads "not established (model domain)" and is excluded from the scoreboard. VRS gate (D-G1b): descent ratio time-averaged over 20 rotor revolutions (50 revolutions = sensitivity; instantaneous, minimum descent ratio and Johnson-core exposure = diagnostics).

Decision rules (fixed before any result was looked at, docs/campaign/README.md; unchanged in campaign-3): pass / success rates — a design wins only if its 95 % Wilson interval does not overlap the runner-up's, else tie; energy / power / endurance / range — win only if better by > 3 %, else tie (the uncertainty study's paired interval and P(rank 1) are attached, audit F26); continuous robustness (hold error, altitude loss, touchdown speed) — win only if > 25 % better AND the seed spreads [min–max] do not overlap; envelopes — win if ≥ 2 grid steps higher, or 1 step with disjoint Wilson intervals at the runner-up's first failing point.

Uncertainty study: 512 draws, 2026-12-23T17:04:19.608Z; nominal metrics agree with this campaign's nominal trim (≤ 0.5 %).

## Scoreboard (rows won / tied, all groups)

| group | tilt-2p2 | quadplane | tailsitter | decided rows | not established (model domain) | reported (not scored) | runs |
|---|---|---|---|---|---|---|---|
| G1 Payload (fixed hardware) | 0 / 8 (0 unc.-robust) | 0 / 8 (0 unc.-robust) | 0 / 1 (0 unc.-robust) | 8 | 3 | 0 | 165/165 |
| G2 Empty-mass growth | 0 / 9 (0 unc.-robust) | 0 / 9 (0 unc.-robust) | 0 / 3 (0 unc.-robust) | 9 | 0 | 0 | 72/72 |
| G3 Battery pack size | 0 / 6 (0 unc.-robust) | 0 / 6 (0 unc.-robust) | 0 / 3 (0 unc.-robust) | 6 | 0 | 0 | 30/30 |
| G4 Airframe size | 0 / 13 (0 unc.-robust) | 0 / 13 (0 unc.-robust) | 0 / 3 (0 unc.-robust) | 13 | 1 | 0 | 102/102 |
| G5 Cruise speed | 1 / 10 (0 unc.-robust) | 0 / 6 (0 unc.-robust) | 7 / 9 (0 unc.-robust) | 18 | 0 | 0 | 39/39 |
| G6 Mission plans | 0 / 7 (0 unc.-robust) | 0 / 8 (0 unc.-robust) | 3 / 5 (0 unc.-robust) | 11 | 0 | 0 | 26/26 |
| G7 Temperature and elevation | 0 / 20 (0 unc.-robust) | 0 / 22 (0 unc.-robust) | 3 / 19 (0 unc.-robust) | 25 | 0 | 0 | 120/120 |
| G8 Wind envelope (transition mission) | 1 / 5 (0 unc.-robust) | 0 / 5 (0 unc.-robust) | 0 / 4 (0 unc.-robust) | 6 | 6 | 0 | 558/558 |
| G9 Hover position hold in wind and gusts | 0 / 3 (0 unc.-robust) | 0 / 3 (0 unc.-robust) | 0 / 3 (0 unc.-robust) | 3 | 4 | 0 | 624/624 |
| G10 Turbulence intensity | 0 / 4 (0 unc.-robust) | 0 / 4 (0 unc.-robust) | 0 / 4 (0 unc.-robust) | 4 | 4 | 0 | 72/72 |
| G11 Model mismatch and sensor quality | 0 / 9 (0 unc.-robust) | 0 / 9 (0 unc.-robust) | 0 / 9 (0 unc.-robust) | 9 | 4 | 0 | 228/228 |
| G12 Single rotor failure | 0 / 5 (0 unc.-robust) | 0 / 5 (0 unc.-robust) | 0 / 4 (0 unc.-robust) | 5 | 2 | 0 | 312/312 |
| G13 Battery temperature | 0 / 4 (0 unc.-robust) | 0 / 4 (0 unc.-robust) | 2 / 0 (0 unc.-robust) | 6 | 0 | 0 | 6/6 |
| G14 Servo faults | 0 / 2 (0 unc.-robust) | 0 / 2 (0 unc.-robust) | 0 / 2 (0 unc.-robust) | 2 | 5 | 0 | 432/432 |
| G15 Model-form sensitivity (not scored) | 0 / 0 (0 unc.-robust) | 0 / 0 (0 unc.-robust) | 0 / 0 (0 unc.-robust) | 0 | 0 | 0 | 231/231 |
| G16 Low-charge, cold-soaked landing | 0 / 2 (0 unc.-robust) | 0 / 2 (0 unc.-robust) | 0 / 2 (0 unc.-robust) | 2 | 0 | 0 | 36/36 |
| G17 Reported margins (not scored) | 0 / 0 (0 unc.-robust) | 0 / 0 (0 unc.-robust) | 0 / 0 (0 unc.-robust) | 0 | 0 | 11 | 6/6 |
| **all** | **2 / 107** (0 unc.-robust) | **0 / 106** (0 unc.-robust) | **15 / 71** (0 unc.-robust) | 127 | 29 | 11 | 3059 |

Wins count rows where one design is decisively better; ties count rows where the design is among the statistically tied best; rows whose decision depends on how DOMAIN-only runs are counted are listed as not established and not counted. "unc.-robust": energy-class wins whose paired 90 % interval of the uncertainty study excludes zero against every other design. Rows differ in importance — read the group tables.

## G1 — Payload (fixed hardware)

**Question.** How does each design cope with less or more payload than the 1.5 kg design point, on the same motors, props and pack?

**Method.** trim: quick evaluatePreset (power curve, endurance with sag and temperature, graded static T/W with pack sag, full-throttle cell current, 10 m/s wind hover trim, reference-mission energy with estimated transitions) and checkRequirements; flown: transition-test (30 s cruise), D-G1 scoring (validate.js mission criteria AND no operational-limit violation)

Result status of the flown runs: tilt-2p2 pass 12, domain 36 (DOMAIN-only 36); quadplane pass 12, domain 36 (DOMAIN-only 36); tailsitter pass 15, fail 32, domain 1.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| payload 0 kg (trim) | reference-mission energy (Wh) ↓ | 169.1 (margin 69 %, T/W 2.27) | 169.7 (margin 69 %, T/W 2.18) | 179.4 (margin 62 %, T/W 2.26) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.4 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| payload 0.5 kg (trim) | reference-mission energy (Wh) ↓ | 174.9 (margin 61 %, T/W 2.10) | 176.0 (margin 61 %, T/W 2.02) | 184.3 (margin 56 %, T/W 2.07) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.6 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| payload 1 kg (trim) | reference-mission energy (Wh) ↓ | 181.2 (margin 54 %, T/W 1.96) | 182.8 (margin 53 %, T/W 1.88) | 190.1 (margin 49 %, T/W 1.91) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.9 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| payload 1.5 kg (trim) | reference-mission energy (Wh) ↓ | 188.0 (margin 46 %, T/W 1.83) | 190.2 (margin 46 %, T/W 1.76) | 196.7 (margin 42 %, T/W 1.77) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh; P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| payload 2 kg (trim) | reference-mission energy (Wh) ↓ | 195.3 (margin 39 %, T/W 1.72) | 198.1 (margin 38 %, T/W 1.65) | 204.5 (margin 35 %, T/W 1.65) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.4 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| payload 2.5 kg (trim) | reference-mission energy (Wh) ↓ | 203.2 (margin 32 %, T/W 1.62) | 206.6 (margin 31 %, T/W 1.55) | 213.2 (margin 28 %, T/W 1.55) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.7 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| payload 3 kg (trim) | reference-mission energy (Wh) ↓ | 211.7 (margin 24 %, T/W 1.53) | 214.3 (margin 24 %, T/W 1.47) | 228.2 (margin 17 %, T/W 1.45) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| payload 0 kg, transition-test, 4 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 12/12 (3 if DOMAIN-only fail) | 12/12 (3 if DOMAIN-only fail) | 0/12 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap)); as failures → tie (tilt-2p2, quadplane, tailsitter) (25 % vs 25 % (95 % CI [9 %, 53 %] vs [9 %, 53 %], overlap)) | 12/12/12 |  |
| payload 1.5 kg, transition-test, 4 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 12/12 (3 if DOMAIN-only fail) | 12/12 (3 if DOMAIN-only fail) | 7/12 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) | 12/12/12 |  |
| payload 2.5 kg, transition-test, 4 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 12/12 (3 if DOMAIN-only fail) | 12/12 (3 if DOMAIN-only fail) | 6/12 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap)); as failures → tie (tailsitter, tilt-2p2, quadplane) (50 % vs 25 % (95 % CI [25 %, 75 %] vs [9 %, 53 %], overlap)) | 12/12/12 |  |
| payload 3 kg, transition-test, 4 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 12/12 (3 if DOMAIN-only fail) | 12/12 (3 if DOMAIN-only fail) | 2/12 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap)); as failures → tie (tilt-2p2, quadplane, tailsitter) (25 % vs 25 % (95 % CI [9 %, 53 %] vs [9 %, 53 %], overlap)) | 12/12/12 |  |

- payload 1.5 kg (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- payload 2 kg (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- payload 2.5 kg (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-008, SKY3-009a; tailsitter: fails SKY3-008, SKY3-009a
- payload 3 kg (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-008, SKY3-009a; tailsitter: fails SKY3-007, SKY3-008, SKY3-009a

**G1 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| payload 0 kg, transition-test, 4 env × 3 seeds | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 9, inst 9); max 4.29 Ws avg / 4.42 inst / 0.89 core; min x̄ -3.04 | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 9, inst 9); max 5.51 Ws avg / 5.73 inst / 0.88 core; min x̄ -3.35 | fail 11, domain 1; limits: load 3; domain: rotor-vrs 1; VRS gate 1/12 (50-rev 0, inst 1); max 1.03 Ws avg / 1.08 inst / 0.00 core; min x̄ -0.59 |
| payload 1.5 kg, transition-test, 4 env × 3 seeds | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 9, inst 9); max 4.78 Ws avg / 4.94 inst / 0.63 core; min x̄ -3.08 | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 9, inst 9); max 5.34 Ws avg / 5.50 inst / 0.73 core; min x̄ -3.31 | pass 7, fail 5; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.46 Ws avg / 0.57 inst / 0.09 core; min x̄ -0.52 |
| payload 2.5 kg, transition-test, 4 env × 3 seeds | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 9, inst 9); max 4.12 Ws avg / 4.15 inst / 0.50 core; min x̄ -3.07 | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 9, inst 9); max 5.01 Ws avg / 5.14 inst / 0.72 core; min x̄ -3.33 | pass 6, fail 6; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.62 Ws avg / 0.59 inst / 0.07 core; min x̄ -0.50 |
| payload 3 kg, transition-test, 4 env × 3 seeds | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 9, inst 9); max 3.52 Ws avg / 3.65 inst / 0.47 core; min x̄ -3.09 | pass 3, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/12 (50-rev 8, inst 9); max 4.91 Ws avg / 5.13 inst / 0.76 core; min x̄ -3.31 | pass 2, fail 10; limits: load 1; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.42 Ws avg / 0.44 inst / 0.16 core; min x̄ -0.69 |

**G1 trim detail (SKY3-017 fails by construction below 1.5 kg and is not listed in the row notes)**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 kg | tilt-2p2 | 6.55 | 817 | 205 | 2.27 | 39.2/45 | 77.0 | 169.1 | 69 | 10.1 | 0.26 | SKY3-017 |
| 0.5 kg | tilt-2p2 | 7.08 | 913 | 210 | 2.10 | 39.2/45 | 73.3 | 174.9 | 61 | 10.6 | 0.22 | SKY3-017 |
| 1 kg | tilt-2p2 | 7.61 | 1013 | 216 | 1.96 | 39.2/45 | 69.5 | 181.2 | 54 | 11.0 | 0.18 | SKY3-017 |
| 1.5 kg | tilt-2p2 | 8.14 | 1117 | 222 | 1.83 | 39.2/45 | 65.8 | 188.0 | 46 | 11.4 | 0.11 | — |
| 2 kg | tilt-2p2 | 8.67 | 1225 | 230 | 1.72 ✗ | 39.2/45 | 62.0 | 195.3 | 39 | 11.7 | 0.03 | SKY3-008 SKY3-009a |
| 2.5 kg | tilt-2p2 | 9.21 | 1337 | 237 | 1.62 ✗ | 39.2/45 | 58.2 | 203.2 | 32 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | tilt-2p2 | 9.74 | 1452 | 246 | 1.53 ✗ | 39.2/45 | 54.5 | 211.7 | 24 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | quadplane | 6.56 | 781 | 207 | 2.18 | 33.3/45 | 77.1 | 169.7 | 69 | 10.4 | 0.00 | SKY3-017 |
| 0.5 kg | quadplane | 7.10 | 870 | 213 | 2.02 | 33.3/45 | 73.2 | 176.0 | 61 | 10.8 | 0.00 | SKY3-017 |
| 1 kg | quadplane | 7.63 | 963 | 220 | 1.88 | 33.3/45 | 69.3 | 182.8 | 53 | 11.2 | 0.09 | SKY3-017 |
| 1.5 kg | quadplane | 8.16 | 1060 | 227 | 1.76 ✗ | 33.3/45 | 65.4 | 190.2 | 46 | 11.6 | 0.05 | SKY3-009a |
| 2 kg | quadplane | 8.69 | 1159 | 235 | 1.65 ✗ | 33.3/45 | 61.6 | 198.1 | 38 | 11.9 | 0.03 | SKY3-009a |
| 2.5 kg | quadplane | 9.22 | 1263 | 244 | 1.55 ✗ | 33.3/45 | 57.8 | 206.6 | 31 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | quadplane | 9.76 | 1369 | 251 | 1.47 ✗ | 33.3/45 | 54.5 | 214.3 | 24 | 12.6 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | tailsitter | 5.72 | 692 | 221 | 2.26 | 31.1/45 | 73.6 | 179.4 | 62 | 13.2 | 0.00 | SKY3-017 |
| 0.5 kg | tailsitter | 6.25 | 784 | 225 | 2.07 | 31.1/45 | 70.5 | 184.3 | 56 | 13.1 | 0.00 | SKY3-017 |
| 1 kg | tailsitter | 6.79 | 880 | 230 | 1.91 | 31.1/45 | 67.1 | 190.1 | 49 | 13.1 | 0.00 | SKY3-017 |
| 1.5 kg | tailsitter | 7.32 | 980 | 237 | 1.77 ✗ | 31.1/45 | 63.7 | 196.7 | 42 | 13.1 | 0.00 | SKY3-009a |
| 2 kg | tailsitter | 7.85 | 1084 | 244 | 1.65 ✗ | 31.1/45 | 60.1 | 204.5 | 35 | 13.2 | 0.00 | SKY3-009a |
| 2.5 kg | tailsitter | 8.38 | 1192 | 253 | 1.55 ✗ | 31.1/45 | 56.4 | 213.2 | 28 | 13.4 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | tailsitter | 8.91 | 1303 | 270 | 1.45 ✗ | 31.1/45 | 51.3 | 228.2 | 17 | 14.6 | 0.00 | SKY3-007 SKY3-008 SKY3-009a |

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
| 1.5 kg | 6.5 m/s tail (180°) | 3/3 | 3/3 | 3/3 |
| 2.5 kg | calm | 3/3 | 3/3 | 3/3 |
| 2.5 kg | 6.5 m/s head (0°) | 3/3 | 3/3 | 2/3 |
| 2.5 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 |
| 2.5 kg | 6.5 m/s tail (180°) | 3/3 | 3/3 | 1/3 |
| 3 kg | calm | 3/3 | 3/3 | 1/3 |
| 3 kg | 6.5 m/s head (0°) | 3/3 | 3/3 | 1/3 |
| 3 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 0/3 |
| 3 kg | 6.5 m/s tail (180°) | 3/3 | 3/3 | 0/3 |

## G2 — Empty-mass growth

**Question.** How sensitive is each design to the airframe coming out heavier than estimated?

**Method.** airframe mass (MTOW − payload − battery) grown by g as a point mass at the nominal CG (builder ballast at the fuselage reference height; wiring/misc fraction grows with it; iterated to hit g exactly); trim metrics as G1; flown transition-test calm + 6.5 m/s from 90°

Result status of the flown runs: tilt-2p2 pass 9, domain 9 (DOMAIN-only 9); quadplane pass 9, domain 9 (DOMAIN-only 9); tailsitter pass 9, fail 9.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| empty mass +0 % (trim) | reference-mission energy (Wh) ↓ | 188.0 (margin 46 %, T/W 1.83) | 190.2 (margin 46 %, T/W 1.76) | 196.7 (margin 42 %, T/W 1.77) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh; P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| empty mass +5 % (trim) | reference-mission energy (Wh) ↓ | 191.1 (margin 43 %, T/W 1.78) | 193.7 (margin 42 %, T/W 1.71) | 199.7 (margin 39 %, T/W 1.72) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.4 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| empty mass +10 % (trim) | reference-mission energy (Wh) ↓ | 194.4 (margin 40 %, T/W 1.73) | 197.4 (margin 39 %, T/W 1.66) | 202.8 (margin 36 %, T/W 1.68) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.6 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| empty mass +15 % (trim) | reference-mission energy (Wh) ↓ | 197.7 (margin 37 %, T/W 1.68) | 201.2 (margin 35 %, T/W 1.61) | 205.8 (margin 34 %, T/W 1.64) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.8 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| empty mass +20 % (trim) | reference-mission energy (Wh) ↓ | 201.2 (margin 33 %, T/W 1.64) | 205.2 (margin 32 %, T/W 1.57) | 209.0 (margin 31 %, T/W 1.60) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.0 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| empty mass +30 % (trim) | reference-mission energy (Wh) ↓ | 208.4 (margin 27 %, T/W 1.55) | 212.0 (margin 26 %, T/W 1.49) | 215.5 (margin 26 %, T/W 1.52) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.7 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |  |
| empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |  |
| empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |  |

- empty mass +0 % (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +5 % (trim): tilt-2p2: fails SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +10 % (trim): tilt-2p2: fails SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +15 % (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +20 % (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- empty mass +30 % (trim): tilt-2p2: fails SKY3-008, SKY3-009a; quadplane: fails SKY3-008, SKY3-009a; tailsitter: fails SKY3-008, SKY3-009a

**G2 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| empty +0 %, transition-test calm + 6.5 m/s 90° | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.13 Ws avg / 3.30 inst / 0.32 core; min x̄ -3.08 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.36 Ws avg / 3.58 inst / 0.04 core; min x̄ -1.23 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.42 Ws avg / 0.46 inst / 0.00 core; min x̄ -0.48 |
| empty +15 %, transition-test calm + 6.5 m/s 90° | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 2.62 Ws avg / 2.94 inst / 0.32 core; min x̄ -3.08 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.01 Ws avg / 3.23 inst / 0.05 core; min x̄ -1.22 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.36 Ws avg / 0.40 inst / 0.00 core; min x̄ -0.46 |
| empty +30 %, transition-test calm + 6.5 m/s 90° | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.01 Ws avg / 3.41 inst / 0.34 core; min x̄ -3.08 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 2, inst 3); max 3.00 Ws avg / 3.16 inst / 0.02 core; min x̄ -1.30 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.23 Ws avg / 0.30 inst / 0.00 core; min x̄ -0.45 |

**G2 trim detail**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| +0 % | tilt-2p2 | 8.14 | 1117 | 222 | 1.83 | 39.2/45 | 65.8 | 188.0 | 46 | 11.4 | 0.11 | — |
| +5 % | tilt-2p2 | 8.38 | 1165 | 225 | 1.78 ✗ | 39.2/45 | 64.1 | 191.1 | 43 | 11.5 | 0.08 | SKY3-009a |
| +10 % | tilt-2p2 | 8.62 | 1213 | 229 | 1.73 ✗ | 39.2/45 | 62.5 | 194.4 | 40 | 11.7 | 0.05 | SKY3-009a |
| +15 % | tilt-2p2 | 8.86 | 1262 | 232 | 1.68 ✗ | 39.2/45 | 60.8 | 197.7 | 37 | 11.8 | 0.00 | SKY3-008 SKY3-009a |
| +20 % | tilt-2p2 | 9.10 | 1312 | 235 | 1.64 ✗ | 39.2/45 | 59.1 | 201.2 | 33 | 12.0 | 0.00 | SKY3-008 SKY3-009a |
| +30 % | tilt-2p2 | 9.58 | 1414 | 242 | 1.55 ✗ | 39.2/45 | 55.8 | 208.4 | 27 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | quadplane | 8.16 | 1060 | 227 | 1.76 ✗ | 33.3/45 | 65.4 | 190.2 | 46 | 11.6 | 0.05 | SKY3-009a |
| +5 % | quadplane | 8.40 | 1104 | 231 | 1.71 ✗ | 33.3/45 | 63.7 | 193.7 | 42 | 11.6 | 0.04 | SKY3-009a |
| +10 % | quadplane | 8.64 | 1150 | 234 | 1.66 ✗ | 33.3/45 | 61.9 | 197.4 | 39 | 11.9 | 0.03 | SKY3-009a |
| +15 % | quadplane | 8.88 | 1196 | 238 | 1.61 ✗ | 33.3/45 | 60.2 | 201.2 | 35 | 12.1 | 0.00 | SKY3-009a |
| +20 % | quadplane | 9.12 | 1242 | 242 | 1.57 ✗ | 33.3/45 | 58.4 | 205.2 | 32 | 12.2 | 0.00 | SKY3-009a |
| +30 % | quadplane | 9.60 | 1338 | 249 | 1.49 ✗ | 33.3/45 | 55.5 | 212.0 | 26 | 12.6 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | tailsitter | 7.32 | 980 | 237 | 1.77 ✗ | 31.1/45 | 63.7 | 196.7 | 42 | 13.1 | 0.00 | SKY3-009a |
| +5 % | tailsitter | 7.52 | 1018 | 240 | 1.72 ✗ | 31.1/45 | 62.3 | 199.7 | 39 | 13.3 | 0.00 | SKY3-009a |
| +10 % | tailsitter | 7.71 | 1057 | 243 | 1.68 ✗ | 31.1/45 | 60.9 | 202.8 | 36 | 13.4 | 0.00 | SKY3-009a |
| +15 % | tailsitter | 7.91 | 1097 | 246 | 1.64 ✗ | 31.1/45 | 59.6 | 205.8 | 34 | 13.6 | 0.00 | SKY3-009a |
| +20 % | tailsitter | 8.11 | 1136 | 249 | 1.60 ✗ | 31.1/45 | 58.2 | 209.0 | 31 | 13.8 | 0.00 | SKY3-009a |
| +30 % | tailsitter | 8.51 | 1218 | 255 | 1.52 ✗ | 31.1/45 | 55.5 | 215.5 | 26 | 14.1 | 0.00 | SKY3-008 SKY3-009a |

## G3 — Battery pack size

**Question.** Which pack does each design need, and what does a bigger or smaller pack do to endurance, CG and stability?

**Method.** same P45B cells, 6S3P … 6S6P, battery position fixed (CG moves with the pack mass); trim metrics as G1 plus cold endurance (cold-soaked / pre-warmed, coldEnduranceStudy); flown transition-test calm at 3P and 6P

Result status of the flown runs: tilt-2p2 pass 6; quadplane pass 6; tailsitter pass 6.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| 6S3P pack (trim) | cruise endurance 15 °C (min) ↑ | 47.4 (MTOW 7.65 kg, SM 19 %) | 47.8 (MTOW 7.67 kg, SM 10 %) | 46.7 (MTOW 6.83 kg, SM 6 %) | tie (quadplane, tilt-2p2, tailsitter) | quadplane better by 0.8 % than tilt-2p2 (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired quadplane−tilt-2p2 [-8.5, 7.9] (inconclusive); quadplane−tailsitter [-7.1, 10.5] (inconclusive) |
| 6S4P pack (trim) | cruise endurance 15 °C (min) ↑ | 65.8 (MTOW 8.14 kg, SM 15 %) | 65.4 (MTOW 8.16 kg, SM 14 %) | 63.7 (MTOW 7.32 kg, SM 7 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.6 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 6S5P pack (trim) | cruise endurance 15 °C (min) ↑ | 83.1 (MTOW 8.63 kg, SM 12 %) | 81.7 (MTOW 8.65 kg, SM 18 %) | 79.5 (MTOW 7.81 kg, SM 8 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.7 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 6S6P pack (trim) | cruise endurance 15 °C (min) ↑ | 99.3 (MTOW 9.13 kg, SM 10 %) | 96.6 (MTOW 9.14 kg, SM 22 %) | 94.2 (MTOW 8.30 kg, SM 9 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.8 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 6S3P transition-test calm | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |  |
| 6S6P transition-test calm | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |  |

**G3 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| 6S3P transition-test calm | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.85 Ws avg / 0.88 inst / 0.31 core; min x̄ -3.07 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.64 Ws avg / 0.66 inst / 0.02 core; min x̄ -1.19 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.43 Ws avg / 0.48 inst / 0.00 core; min x̄ -0.31 |
| 6S6P transition-test calm | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.92 Ws avg / 0.94 inst / 0.33 core; min x̄ -3.10 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.74 Ws avg / 0.80 inst / 0.01 core; min x̄ -1.15 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.20 Ws avg / 0.28 inst / 0.00 core; min x̄ -0.29 |

**G3 pack detail**

| pack | design | MTOW kg | pack Wh | CG shift cm (+fwd) | static margin % MAC | packaging | T/W | endurance 15 °C | −10 °C soaked | −10 °C pre-warmed | ref. mission Wh | margin % | fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 6S3P | tilt-2p2 | 7.65 | 292 | 1.1 | 18.8 | ✓ | 1.71 | 47.4 | 41.9 | 43.8 | 182.3 | 10 | SKY3-008 SKY3-009a |
| 6S4P | tilt-2p2 | 8.14 | 389 | 0.0 | 15.3 | ✓ | 1.83 | 65.8 | 57.9 | 59.8 | 188.0 | 46 | — |
| 6S5P | tilt-2p2 | 8.63 | 486 | -1.0 | 12.3 | ✓ | 1.84 | 83.1 | 72.9 | 74.9 | 194.1 | 80 | — |
| 6S6P | tilt-2p2 | 9.13 | 583 | -1.8 | 9.6 | ✓ | 1.78 | 99.3 | 87.1 | 89.0 | 200.8 | 112 | SKY3-009a |
| 6S3P | quadplane | 7.67 | 292 | -1.1 | 9.5 | ✓ | 1.71 | 47.8 | 42.4 | 44.1 | 183.0 | 10 | SKY3-008 SKY3-009a |
| 6S4P | quadplane | 8.16 | 389 | 0.0 | 14.0 | ✓ | 1.76 | 65.4 | 57.7 | 59.6 | 190.2 | 46 | SKY3-009a |
| 6S5P | quadplane | 8.65 | 486 | 1.0 | 17.9 | ✓ | 1.76 | 81.7 | 71.9 | 73.9 | 198.0 | 78 | SKY3-009a |
| 6S6P | quadplane | 9.14 | 583 | 1.9 | 21.5 | ✓ | 1.73 | 96.6 | 85.0 | 86.9 | 206.4 | 107 | SKY3-009a |
| 6S3P | tailsitter | 6.83 | 292 | -0.4 | 6.1 | ✓ | 1.75 | 46.7 | 41.5 | 43.1 | 189.8 | 8 | SKY3-008 SKY3-009a |
| 6S4P | tailsitter | 7.32 | 389 | 0.0 | 7.2 | ✓ | 1.77 | 63.7 | 56.2 | 57.9 | 196.7 | 42 | SKY3-009a |
| 6S5P | tailsitter | 7.81 | 486 | 0.3 | 8.1 | ✓ | 1.75 | 79.5 | 69.8 | 71.8 | 204.4 | 73 | SKY3-009a |
| 6S6P | tailsitter | 8.30 | 583 | 0.6 | 8.9 | ✓ | 1.71 | 94.2 | 82.6 | 84.5 | 212.5 | 102 | SKY3-009a |

**G3 smallest pack meeting 45 min cruise with 20 % reserve**

| design | 15 °C | −10 °C cold-soaked | −10 °C pre-warmed (+20 °C) |
|---|---|---|---|
| tilt-2p2 | 6S3P (47.4 min) | 6S4P (57.9 min) | 6S4P (59.8 min) |
| quadplane | 6S3P (47.8 min) | 6S4P (57.7 min) | 6S4P (59.6 min) |
| tailsitter | 6S3P (46.7 min) | 6S4P (56.2 min) | 6S4P (57.9 min) |

## G4 — Airframe size

**Question.** How do the designs respond to a geometrically smaller / larger airframe, or only a shorter / longer wing, on the same propulsion?

**Method.** geometric scale k of wing, tail, fuselage, booms, rotor and gear positions (scaleAirframe: lengths ×k, tail areas ×k², structural masses from the builder's densities; motors, props, pod offsets, tube diameters, payload bay / battery / avionics boxes fixed); span-only sweep (outer panels longer / shorter, chords fixed); trim metrics + SKY3-012 prop clearance + SKY3-014 transport + internal packaging; flown transition-test calm + 6.5 m/s 90° at the extremes

Result status of the flown runs: tilt-2p2 pass 9, limit 3, domain 12 (DOMAIN-only 9); quadplane pass 12, domain 12 (DOMAIN-only 12); tailsitter pass 9, fail 15.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| scale ×0.85 (trim) | reference-mission energy (Wh) ↓ | 184.4 (V_s 13.0, T/W 1.94) | 186.5 (V_s 13.2, T/W 1.86) | 192.2 (V_s 15.0, T/W 1.87) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.1 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| scale ×0.92 (trim) | reference-mission energy (Wh) ↓ | 185.1 (V_s 12.1, T/W 1.89) | 186.1 (V_s 12.4, T/W 1.81) | 193.5 (V_s 14.1, T/W 1.82) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.5 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| scale ×1 (trim) | reference-mission energy (Wh) ↓ | 188.0 (V_s 11.4, T/W 1.83) | 190.2 (V_s 11.6, T/W 1.76) | 196.7 (V_s 13.1, T/W 1.77) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh; P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| scale ×1.08 (trim) | reference-mission energy (Wh) ↓ | 192.5 (V_s 10.8, T/W 1.77) | 195.7 (V_s 10.9, T/W 1.70) | 201.7 (V_s 12.3, T/W 1.72) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.6 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| scale ×1.15 (trim) | reference-mission energy (Wh) ↓ | 197.8 (V_s 10.3, T/W 1.72) | 201.9 (V_s 10.3, T/W 1.65) | 207.2 (V_s 11.7, T/W 1.67) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.1 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| span -0.3 m (trim) | reference-mission energy (Wh) ↓ | 194.2 (V_s 12.0, T/W 1.85) | 197.9 (V_s 12.1, T/W 1.78) | 204.8 (V_s 13.4, T/W 1.80) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.9 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| span -0.15 m (trim) | reference-mission energy (Wh) ↓ | 190.6 (V_s 11.7, T/W 1.84) | 193.5 (V_s 11.8, T/W 1.77) | 200.0 (V_s 13.1, T/W 1.79) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.5 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| span +0 m (trim) | reference-mission energy (Wh) ↓ | 188.0 (V_s 11.4, T/W 1.83) | 190.2 (V_s 11.6, T/W 1.76) | 196.7 (V_s 13.1, T/W 1.77) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh; P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| span +0.15 m (trim) | reference-mission energy (Wh) ↓ | 186.0 (V_s 11.1, T/W 1.82) | 187.7 (V_s 11.2, T/W 1.74) | 194.8 (V_s 13.1, T/W 1.76) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.9 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| span +0.3 m (trim) | reference-mission energy (Wh) ↓ | 184.5 (V_s 10.9, T/W 1.81) | 185.8 (V_s 11.1, T/W 1.73) | 193.6 (V_s 13.1, T/W 1.74) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.7 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| scale ×0.85, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 0/6 | 6/6 (3 if DOMAIN-only fail) | 1/6 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → quadplane (100 % vs 17 % (95 % CI [61 %, 100 %] vs [3 %, 56 %], disjoint)); as failures → tie (quadplane, tailsitter, tilt-2p2) (50 % vs 17 % (95 % CI [19 %, 81 %] vs [3 %, 56 %], overlap)) | 6/6/6 |  |
| scale ×1.15, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |  |
| span -0.3 m, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 2/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |  |
| span +0.3 m, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |  |

- scale ×0.85 (trim): tilt-2p2: fails SKY3-012; tilt-2p2: packaging ✗; quadplane: fails SKY3-012; quadplane: packaging ✗; tailsitter: packaging ✗
- scale ×0.92 (trim): tilt-2p2: fails SKY3-012; tilt-2p2: packaging ✗; quadplane: fails SKY3-012; quadplane: packaging ✗; tailsitter: packaging ✗
- scale ×1 (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- scale ×1.08 (trim): tilt-2p2: fails SKY3-009a; quadplane: fails SKY3-009a, SKY3-014; tailsitter: fails SKY3-009a
- scale ×1.15 (trim): tilt-2p2: fails SKY3-009a; quadplane: fails SKY3-008, SKY3-009a, SKY3-009b, SKY3-014; tailsitter: fails SKY3-009a, SKY3-014
- span -0.3 m (trim): quadplane: fails SKY3-009a
- span -0.15 m (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- span +0 m (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- span +0.15 m (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a
- span +0.3 m (trim): quadplane: fails SKY3-009a; tailsitter: fails SKY3-009a, SKY3-014

**G4 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| scale ×0.85, transition-test calm + 6.5 m/s 90° | limit 3, domain 3; limits: prop-strike 6; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 4); max 3.03 Ws avg / 3.56 inst / 0.37 core; min x̄ -3.09 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.42 Ws avg / 3.73 inst / 0.02 core; min x̄ -1.30 | pass 1, fail 5; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.53 Ws avg / 0.57 inst / 0.00 core; min x̄ -0.49 |
| scale ×1.15, transition-test calm + 6.5 m/s 90° | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 2.94 Ws avg / 3.05 inst / 0.33 core; min x̄ -2.99 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.21 Ws avg / 3.13 inst / 0.36 core; min x̄ -1.45 | pass 3, fail 3; limits: load 1; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.23 Ws avg / 0.33 inst / 0.00 core; min x̄ -0.47 |
| span -0.3 m, transition-test calm + 6.5 m/s 90° | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 2.97 Ws avg / 3.26 inst / 0.32 core; min x̄ -3.09 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.26 Ws avg / 3.48 inst / 0.08 core; min x̄ -1.41 | pass 2, fail 4; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.41 Ws avg / 0.45 inst / 0.00 core; min x̄ -0.48 |
| span +0.3 m, transition-test calm + 6.5 m/s 90° | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.07 Ws avg / 3.29 inst / 0.29 core; min x̄ -3.04 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.49 Ws avg / 3.63 inst / 0.06 core; min x̄ -1.27 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.28 Ws avg / 0.37 inst / 0.00 core; min x̄ -0.48 |

**G4 geometry checks**

| variant | design | MTOW kg | span m | wing m² | V_s m/s | SM % MAC | prop clearance (struct / ground / rotor mm) | SKY3-012 | SKY3-014 transport | packaging | endurance min | fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale ×0.85 | tilt-2p2 | 7.67 | 2.13 | 0.505 | 13.0 | 18.6 | 24 / 263 / 189 | ✗ | ✓ | ✗ payload bay outside fuselage (y); payload bay overlaps battery | 68.0 | SKY3-012 |
| scale ×0.92 | tilt-2p2 | 7.88 | 2.30 | 0.592 | 12.1 | 17.0 | 37 / 285 / 246 | ✗ | ✓ | ✗ payload bay outside fuselage (z); payload bay overlaps battery | 67.4 | SKY3-012 |
| scale ×1 | tilt-2p2 | 8.14 | 2.50 | 0.699 | 11.4 | 15.3 | 56 / 310 / 312 | ✓ | ✓ | ✓ | 65.8 | — |
| scale ×1.08 | tilt-2p2 | 8.42 | 2.70 | 0.815 | 10.8 | 13.7 | 74 / 335 / 378 | ✓ | ✓ | ✓ | 63.5 | SKY3-009a |
| scale ×1.15 | tilt-2p2 | 8.68 | 2.88 | 0.924 | 10.3 | 12.3 | 80 / 356 / 435 | ✓ | ✓ | ✓ | 61.1 | SKY3-009a |
| span -0.3 m | tilt-2p2 | 8.04 | 2.20 | 0.619 | 12.0 | 17.2 | 53 / 310 / 312 | ✓ | ✓ | ✓ | 63.6 | — |
| span -0.15 m | tilt-2p2 | 8.09 | 2.35 | 0.659 | 11.7 | 16.2 | 54 / 310 / 312 | ✓ | ✓ | ✓ | 64.8 | — |
| span +0 m | tilt-2p2 | 8.14 | 2.50 | 0.699 | 11.4 | 15.3 | 56 / 310 / 312 | ✓ | ✓ | ✓ | 65.8 | — |
| span +0.15 m | tilt-2p2 | 8.20 | 2.65 | 0.739 | 11.1 | 14.5 | 59 / 310 / 312 | ✓ | ✓ | ✓ | 66.5 | — |
| span +0.3 m | tilt-2p2 | 8.25 | 2.80 | 0.778 | 10.9 | 13.7 | 59 / 310 / 312 | ✓ | ✓ | ✓ | 67.0 | — |
| scale ×0.85 | quadplane | 7.70 | 2.13 | 0.505 | 13.2 | 18.0 | 26 / 26 / 15 | ✗ | ✓ | ✗ payload bay outside fuselage (y); payload bay overlaps battery | 67.3 | SKY3-012 |
| scale ×0.92 | quadplane | 7.91 | 2.30 | 0.592 | 12.4 | 16.0 | 40 / 43 / 17 | ✗ | ✓ | ✗ payload bay outside fuselage (z); payload bay overlaps battery | 67.4 | SKY3-012 |
| scale ×1 | quadplane | 8.16 | 2.50 | 0.699 | 11.6 | 14.0 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 65.4 | SKY3-009a |
| scale ×1.08 | quadplane | 8.43 | 2.70 | 0.815 | 10.9 | 12.1 | 54 / 81 / 79 | ✓ | ✗ fuselage 1154×356 mm does not fit the 1065×945 floor | ✓ | 62.9 | SKY3-009a SKY3-014 |
| scale ×1.15 | quadplane | 8.69 | 2.88 | 0.924 | 10.3 | 10.5 | 57 / 98 / 108 | ✓ | ✗ fuselage 1228×356 mm does not fit the 1065×945 floor | ✓ | 60.3 | SKY3-008 SKY3-009a SKY3-009b SKY3-014 |
| span -0.3 m | quadplane | 8.05 | 2.20 | 0.619 | 12.1 | 16.6 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 62.7 | SKY3-009a |
| span -0.15 m | quadplane | 8.11 | 2.35 | 0.659 | 11.8 | 15.2 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 64.2 | SKY3-009a |
| span +0 m | quadplane | 8.16 | 2.50 | 0.699 | 11.6 | 14.0 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 65.4 | SKY3-009a |
| span +0.15 m | quadplane | 8.21 | 2.65 | 0.739 | 11.2 | 12.8 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 66.3 | SKY3-009a |
| span +0.3 m | quadplane | 8.27 | 2.80 | 0.778 | 11.1 | 11.7 | 50 / 62 / 46 | ✓ | ✓ | ✓ | 67.0 | SKY3-009a |
| scale ×0.85 | tailsitter | 6.93 | 1.78 | 0.496 | 15.0 | 8.0 | 61 / 400 / 53 | ✓ | ✓ | ✗ avionics outside fuselage (x); payload bay overlaps battery; battery overlaps avionics | 66.1 | — |
| scale ×0.92 | tailsitter | 7.10 | 1.93 | 0.581 | 14.1 | 7.7 | 65 / 432 / 95 | ✓ | ✓ | ✗ payload bay overlaps battery | 65.3 | — |
| scale ×1 | tailsitter | 7.32 | 2.10 | 0.687 | 13.1 | 7.2 | 68 / 470 / 143 | ✓ | ✓ | ✓ | 63.7 | SKY3-009a |
| scale ×1.08 | tailsitter | 7.55 | 2.27 | 0.801 | 12.3 | 6.6 | 68 / 508 / 191 | ✓ | ✓ | ✓ | 61.6 | SKY3-009a |
| scale ×1.15 | tailsitter | 7.76 | 2.42 | 0.908 | 11.7 | 6.1 | 70 / 541 / 233 | ✓ | ✗ wing panel 1/3 1070×649 mm does not fit the 1065×945 floor; wing panel 3/3 1070×649 mm does not fit the 1065×945 floor | ✓ | 59.4 | SKY3-009a SKY3-014 |
| span -0.3 m | tailsitter | 7.19 | 1.80 | 0.592 | 13.4 | 1.6 | 69 / 470 / 143 | ✓ | ✓ | ✓ | 61.1 | — |
| span -0.15 m | tailsitter | 7.26 | 1.95 | 0.639 | 13.1 | 4.4 | 68 / 470 / 143 | ✓ | ✓ | ✓ | 62.7 | SKY3-009a |
| span +0 m | tailsitter | 7.32 | 2.10 | 0.687 | 13.1 | 7.2 | 68 / 470 / 143 | ✓ | ✓ | ✓ | 63.7 | SKY3-009a |
| span +0.15 m | tailsitter | 7.38 | 2.25 | 0.734 | 13.1 | 9.9 | 67 / 470 / 143 | ✓ | ✓ | ✓ | 64.3 | SKY3-009a |
| span +0.3 m | tailsitter | 7.44 | 2.40 | 0.781 | 13.1 | 12.5 | 67 / 470 / 143 | ✓ | ✗ wing panel 1/3 1080×613 mm does not fit the 1065×945 floor; wing panel 3/3 1080×613 mm does not fit the 1065×945 floor | ✓ | 64.7 | SKY3-009a SKY3-014 |

**G4 trim detail**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| scale ×0.85 | tilt-2p2 | 7.67 | 1028 | 220 | 1.94 | 39.2/45 | 68.0 | 184.4 | 51 | 13.0 | 0.21 | SKY3-012 |
| scale ×0.92 | tilt-2p2 | 7.88 | 1068 | 220 | 1.89 | 39.2/45 | 67.4 | 185.1 | 49 | 12.1 | 0.16 | SKY3-012 |
| scale ×1 | tilt-2p2 | 8.14 | 1117 | 222 | 1.83 | 39.2/45 | 65.8 | 188.0 | 46 | 11.4 | 0.11 | — |
| scale ×1.08 | tilt-2p2 | 8.42 | 1172 | 227 | 1.77 ✗ | 39.2/45 | 63.5 | 192.5 | 42 | 10.8 | 0.04 | SKY3-009a |
| scale ×1.15 | tilt-2p2 | 8.68 | 1223 | 233 | 1.72 ✗ | 39.2/45 | 61.1 | 197.8 | 37 | 10.3 | 0.00 | SKY3-009a |
| span -0.3 m | tilt-2p2 | 8.04 | 1097 | 231 | 1.85 | 39.2/45 | 63.6 | 194.2 | 42 | 12.0 | 0.12 | — |
| span -0.15 m | tilt-2p2 | 8.09 | 1107 | 226 | 1.84 | 39.2/45 | 64.8 | 190.6 | 44 | 11.7 | 0.12 | — |
| span +0 m | tilt-2p2 | 8.14 | 1117 | 222 | 1.83 | 39.2/45 | 65.8 | 188.0 | 46 | 11.4 | 0.11 | — |
| span +0.15 m | tilt-2p2 | 8.20 | 1128 | 220 | 1.82 | 39.2/45 | 66.5 | 186.0 | 48 | 11.1 | 0.10 | — |
| span +0.3 m | tilt-2p2 | 8.25 | 1138 | 217 | 1.81 | 39.2/45 | 67.0 | 184.5 | 49 | 10.9 | 0.09 | — |
| scale ×0.85 | quadplane | 7.70 | 1014 | 223 | 1.86 | 33.3/45 | 67.3 | 186.5 | 49 | 13.2 | 0.25 | SKY3-012 |
| scale ×0.92 | quadplane | 7.91 | 1016 | 222 | 1.81 | 33.3/45 | 67.4 | 186.1 | 50 | 12.4 | 0.18 | SKY3-012 |
| scale ×1 | quadplane | 8.16 | 1060 | 227 | 1.76 ✗ | 33.3/45 | 65.4 | 190.2 | 46 | 11.6 | 0.05 | SKY3-009a |
| scale ×1.08 | quadplane | 8.43 | 1111 | 233 | 1.70 ✗ | 33.3/45 | 62.9 | 195.7 | 41 | 10.9 | 0.00 | SKY3-009a SKY3-014 |
| scale ×1.15 | quadplane | 8.69 | 1159 | 240 | 1.65 ✗ | 33.3/45 | 60.3 | 201.9 | 35 | 10.3 | no trim | SKY3-008 SKY3-009a SKY3-009b SKY3-014 |
| span -0.3 m | quadplane | 8.05 | 1040 | 238 | 1.78 ✗ | 33.3/45 | 62.7 | 197.9 | 40 | 12.1 | 0.06 | SKY3-009a |
| span -0.15 m | quadplane | 8.11 | 1050 | 232 | 1.77 ✗ | 33.3/45 | 64.2 | 193.5 | 43 | 11.8 | 0.06 | SKY3-009a |
| span +0 m | quadplane | 8.16 | 1060 | 227 | 1.76 ✗ | 33.3/45 | 65.4 | 190.2 | 46 | 11.6 | 0.05 | SKY3-009a |
| span +0.15 m | quadplane | 8.21 | 1069 | 223 | 1.74 ✗ | 33.3/45 | 66.3 | 187.7 | 47 | 11.2 | 0.05 | SKY3-009a |
| span +0.3 m | quadplane | 8.27 | 1079 | 221 | 1.73 ✗ | 33.3/45 | 67.0 | 185.8 | 49 | 11.1 | 0.05 | SKY3-009a |
| scale ×0.85 | tailsitter | 6.93 | 907 | 232 | 1.87 | 31.1/45 | 66.1 | 192.2 | 47 | 15.0 | 0.00 | — |
| scale ×0.92 | tailsitter | 7.10 | 939 | 233 | 1.82 | 31.1/45 | 65.3 | 193.5 | 45 | 14.1 | 0.00 | — |
| scale ×1 | tailsitter | 7.32 | 980 | 237 | 1.77 ✗ | 31.1/45 | 63.7 | 196.7 | 42 | 13.1 | 0.00 | SKY3-009a |
| scale ×1.08 | tailsitter | 7.55 | 1024 | 242 | 1.72 ✗ | 31.1/45 | 61.6 | 201.7 | 38 | 12.3 | 0.00 | SKY3-009a |
| scale ×1.15 | tailsitter | 7.76 | 1065 | 249 | 1.67 ✗ | 31.1/45 | 59.4 | 207.2 | 33 | 11.7 | 0.00 | SKY3-009a SKY3-014 |
| span -0.3 m | tailsitter | 7.19 | 956 | 248 | 1.80 | 31.1/45 | 61.1 | 204.8 | 37 | 13.4 | 0.00 | — |
| span -0.15 m | tailsitter | 7.26 | 968 | 241 | 1.79 ✗ | 31.1/45 | 62.7 | 200.0 | 40 | 13.1 | 0.00 | SKY3-009a |
| span +0 m | tailsitter | 7.32 | 980 | 237 | 1.77 ✗ | 31.1/45 | 63.7 | 196.7 | 42 | 13.1 | 0.00 | SKY3-009a |
| span +0.15 m | tailsitter | 7.38 | 992 | 234 | 1.76 ✗ | 31.1/45 | 64.3 | 194.8 | 43 | 13.1 | 0.00 | SKY3-009a |
| span +0.3 m | tailsitter | 7.44 | 1004 | 232 | 1.74 ✗ | 31.1/45 | 64.7 | 193.6 | 44 | 13.1 | 0.00 | SKY3-009a SKY3-014 |

## G5 — Cruise speed

**Question.** Which design is cheapest per km at each cruise speed, and where are the best-range / best-endurance speeds?

**Method.** trim: airplane-mode power over 13 … 24 m/s (powerCurve), Wh/km = P/(3.6 V), endurance and range with the estimated VTOL segments and 20 % reserve; best speeds constrained to ≥ 1.25 V_s; flown: transition-test with a 60 s cruise at 15/17/20/22 m/s, calm, energy sensors (no pitot calibration error), energy-corrected steady cruise power vs trim

Result status of the flown runs: tilt-2p2 pass 12; quadplane pass 12; tailsitter pass 9, fail 3.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| 13 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.69 (173 W, 85 min, 66 km) | 3.83 (179 W, 83 min, 65 km) | below stall (V/V_s 0.99) | tilt-2p2 | tilt-2p2 better by 3.8 % than quadplane (rule > 3 %) | 1/1/0 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tilt-2p2−quadplane [-33.6, 20.5] (inconclusive); tilt-2p2−tailsitter [-40.2, 11.1] (inconclusive) |
| 14 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.57 (180 W, 82 min, 69 km) | 3.67 (185 W, 80 min, 67 km) | 3.59 (181 W, 84 min, 70 km) | tie (tilt-2p2, tailsitter) | tilt-2p2 better by 0.7 % than tailsitter-quad (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tilt-2p2−quadplane [-33.6, 20.5] (inconclusive); tilt-2p2−tailsitter [-40.2, 11.1] (inconclusive) |
| 15 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.53 (191 W, 77 min, 69 km) | 3.60 (194 W, 76 min, 69 km) | 3.50 (189 W, 80 min, 72 km) | tie (tailsitter, tilt-2p2, quadplane) | tailsitter-quad better by 0.9 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 16 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.56 (205 W, 71 min, 69 km) | 3.64 (210 W, 71 min, 68 km) | 3.50 (202 W, 75 min, 72 km) | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 1.5 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 17 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.64 (222 W, 66 min, 67 km) | 3.71 (227 W, 65 min, 67 km) | 3.56 (218 W, 69 min, 71 km) | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 2.1 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 18 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.76 (243 W, 60 min, 65 km) | 3.82 (248 W, 60 min, 65 km) | 3.65 (237 W, 64 min, 69 km) | tie (tailsitter, tilt-2p2) | tailsitter-quad better by 2.8 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 19 m/s (trim) | cruise energy per km (Wh/km) ↓ | 3.91 (268 W, 55 min, 62 km) | 3.98 (272 W, 54 min, 62 km) | 3.78 (259 W, 58 min, 66 km) | tailsitter | tailsitter-quad better by 3.5 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 20 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.10 (295 W, 49 min, 59 km) | 4.17 (300 W, 49 min, 59 km) | 3.94 (283 W, 53 min, 64 km) | tailsitter | tailsitter-quad better by 4.0 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 21 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.31 (326 W, 45 min, 56 km) | 4.39 (332 W, 44 min, 56 km) | 4.12 (312 W, 48 min, 61 km) | tailsitter | tailsitter-quad better by 4.6 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 22 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.55 (360 W, 40 min, 53 km) | 4.64 (367 W, 40 min, 53 km) | 4.33 (343 W, 44 min, 58 km) | tailsitter | tailsitter-quad better by 5.1 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 23 m/s (trim) | cruise energy per km (Wh/km) ↓ | 4.81 (399 W, 36 min, 50 km) | 4.91 (407 W, 36 min, 50 km) | 4.56 (377 W, 40 min, 55 km) | tailsitter | tailsitter-quad better by 5.6 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 24 m/s (trim) | cruise energy per km (Wh/km) ↓ | 5.10 (441 W, 33 min, 47 km) | 5.21 (450 W, 32 min, 47 km) | 4.81 (415 W, 36 min, 52 km) | tailsitter | tailsitter-quad better by 6.1 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| maximum endurance at V_be (trim) | cruise endurance at V_be (min) ↑ | 80.7 | 78.9 | 72.6 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 2.3 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| maximum range at V_br (trim) | range at V_br (km) ↑ | 69.2 | 68.9 | 71.5 | tailsitter | tailsitter-quad better by 3.3 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |  |
| 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |  |
| 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/3 | 3/3 | 3/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |  |
| 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/3 | 3/3 | 0/3 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) | 3/3/3 |  |

- 13 m/s (trim): no value for tailsitter (infeasible, no trim, or run missing): excluded from the decision

**G5 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| 15 m/s commanded, transition-test (60 s cruise) calm | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.84 Ws avg / 0.86 inst / 0.30 core; min x̄ -3.03 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.61 Ws avg / 0.64 inst / 0.05 core; min x̄ -1.28 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.41 Ws avg / 0.45 inst / 0.00 core; min x̄ -0.30 |
| 17 m/s commanded, transition-test (60 s cruise) calm | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.85 Ws avg / 0.87 inst / 0.30 core; min x̄ -3.05 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.61 Ws avg / 0.65 inst / 0.01 core; min x̄ -1.26 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.41 Ws avg / 0.45 inst / 0.00 core; min x̄ -0.30 |
| 20 m/s commanded, transition-test (60 s cruise) calm | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.88 Ws avg / 0.91 inst / 0.32 core; min x̄ -3.07 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.60 Ws avg / 0.64 inst / 0.05 core; min x̄ -1.21 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.37 Ws avg / 0.43 inst / 0.00 core; min x̄ -0.32 |
| 22 m/s commanded, transition-test (60 s cruise) calm | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.88 Ws avg / 0.90 inst / 0.32 core; min x̄ -3.09 | pass 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.65 Ws avg / 0.67 inst / 0.01 core; min x̄ -1.21 | fail 3; limits: none; domain: none; VRS gate 0/3 (50-rev 0, inst 0); max 0.42 Ws avg / 0.50 inst / 0.00 core; min x̄ -0.30 |

**G5 best speeds (trim; constrained to ≥ 1.25 V_s of the trim power curve)**

| design | V_s m/s (trim) | V_be m/s | P(V_be) W | endurance at V_be min | V_br m/s | Wh/km at V_br | range at V_br km | unconstrained V_be / V_br | controller floor m/s (1.25 V_s,ctrl) |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 11.4 | 14.2 | 182 | 80.7 | 15.1 | 3.53 | 69 | 12.0 / 15.1 | 15.4 |
| quadplane | 11.6 | 14.5 | 189 | 78.9 | 15.2 | 3.60 | 69 | 13.0 / 15.2 | 15.4 |
| tailsitter | 13.1 | 16.4 | 208 | 72.6 | 16.4 | 3.52 | 71 | 14.0 / 15.5 | 17.3 |

Controller floor: the fixed-wing airspeed-setpoint floor of each design's autopilot (1.25 × the builder's V_s, which is above the trim power curve's V_s; + 1.5 σ_V of turbulence / sensor noise in flight). A commanded speed below it is flown at the floor (see the flown table); trim speeds below it are airframe capability the autopilot as configured does not use.

**G5 flown energy-corrected steady cruise power vs trim at the flown airspeed**

| commanded speed | tilt-2p2: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | quadplane: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | tailsitter: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) |
|---|---|---|---|
| 15 m/s | 15.35 m/s, 197 W (196, 0.5 %) | 15.38 m/s, 202 W (200, 0.7 %) | 17.26 m/s, 224 W (223, 0.7 %) |
| 17 m/s | 16.93 m/s, 223 W (221, 0.7 %) | 16.95 m/s, 227 W (226, 0.4 %) | 17.26 m/s, 224 W (223, 0.7 %) |
| 20 m/s | 19.92 m/s, 295 W (293, 0.8 %) | 19.94 m/s, 300 W (299, 0.6 %) | 19.93 m/s, 284 W (282, 0.6 %) |
| 22 m/s | 21.91 m/s, 360 W (357, 0.8 %) | 21.93 m/s, 368 W (365, 0.8 %) | 21.93 m/s, 343 W (341, 0.7 %) |

Flown airspeed = minimum of the 0.5 s-filtered airspeed over the steady window (last half of the cruise, the window of the steady power); it is within ≈ 0.1 m/s below the window mean. A commanded speed below the controller floor is flown at the floor (+ 1.5 σ_V): "15 m/s" is ≈ 15.4–15.5 m/s for tilt-2p2 / quadplane and ≈ 17.3–17.4 m/s for the tailsitter (its 15 and 17 m/s runs are the same flight).

## G6 — Mission plans

**Question.** Which design needs the least energy for each kind of mission, which missions are feasible with the 20 % reserve (15 °C, −10 °C cold-soaked), and at how much extra hover / transitions / distance does the energy ranking flip?

**Method.** composed energy: per-design segment energies from flown calm missions (basis A transition-test at the design speed and at 22 m/s: take-off, hover power, front transition to steady cruise, back transition, landing; basis B one delivery leg: station capture after the back transition) + trimmed airplane-mode / loiter power at the plan speed (loiter: coordinated-turn induced-drag increase), summed item by item over buildMission's plan; verified against full flown plans (every plan on tilt-2p2, the reference plan on all three); feasibility with the battery model (sag, temperature; −10 °C pack cold-soaked with self-heating, cold powers trimmed at −10 °C)

Result status of the flown runs: tilt-2p2 pass 7, domain 5 (DOMAIN-only 5); quadplane pass 4; tailsitter pass 3, fail 1.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| reference: 45 min cruise at design speed | plan energy (composed) (Wh) ↓ | 187.8 (46 min; 15 °C ✓ +49 %; −10 °C ✓ +30 %) | 190.3 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 195.7 (46 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.3 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) ↓ | 78.9 (12 min; 15 °C ✓ +255 %; −10 °C ✓ +223 %) | 77.7 (12 min; 15 °C ✓ +262 %; −10 °C ✓ +230 %) | 76.8 (12 min; 15 °C ✓ +269 %; −10 °C ✓ +236 %) | tie (tailsitter, quadplane, tilt-2p2) | tailsitter-quad better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tailsitter−tilt-2p2 [-11.2, 29.4] (inconclusive); tailsitter−quadplane [-17.2, 27.8] (inconclusive) |
| delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) ↓ | 107.4 (15 min; 15 °C ✓ +161 %; −10 °C ✓ +140 %) | 105.4 (15 min; 15 °C ✓ +167 %; −10 °C ✓ +146 %) | 104.3 (15 min; 15 °C ✓ +172 %; −10 °C ✓ +150 %) | tie (tailsitter, quadplane, tilt-2p2) | tailsitter-quad better by 1.1 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tailsitter−tilt-2p2 [-11.2, 29.4] (inconclusive); tailsitter−quadplane [-17.2, 27.8] (inconclusive) |
| inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) ↓ | 191.3 (20 min; 15 °C ✓ +47 %; −10 °C ✓ +39 %) | 185.7 (20 min; 15 °C ✓ +52 %; −10 °C ✓ +44 %) | 181.8 (19 min; 15 °C ✓ +56 %; −10 °C ✓ +48 %) | tie (tailsitter, quadplane) | tailsitter-quad better by 2.1 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tailsitter−tilt-2p2 [-11.2, 29.4] (inconclusive); tailsitter−quadplane [-17.2, 27.8] (inconclusive) |
| survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) ↓ | 218.8 (61 min; 15 °C ✓ +28 %; −10 °C ✓ +12 %) | 221.4 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +12 %) | 250.0 (61 min; 15 °C ✓ +13 %; −10 °C ✗ -1 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) ↓ | 201.3 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 204.0 (31 min; 15 °C ✓ +38 %; −10 °C ✓ +19 %) | 190.3 (31 min; 15 °C ✓ +49 %; −10 °C ✓ +29 %) ⚠ basis A22 flight failed validate.js (load, back-balloon, back-stall) | tailsitter | tailsitter-quad better by 5.8 % than tilt-2p2 (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tailsitter−tilt-2p2 [-11.2, 29.4] (inconclusive); tailsitter−quadplane [-17.2, 27.8] (inconclusive) |
| go-around: reference + one aborted landing | plan energy (composed) (Wh) ↓ | 191.8 (47 min; 15 °C ✓ +46 %; −10 °C ✓ +27 %) | 194.4 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +27 %) | 199.6 (47 min; 15 °C ✓ +42 %; −10 °C ✓ +24 %) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 1.4 % than quadplane (rule > 3 %) | 1/1/1 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tilt-2p2−quadplane [-24.5, 17.5] (inconclusive); tilt-2p2−tailsitter [-29.4, 11.2] (inconclusive) |
| max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) ↑ | 73.2 km at 15.4 m/s (trim V_br 15.1) | 72.6 km at 15.4 m/s (trim V_br 15.2) | 73.9 km at 17.3 m/s (trim V_br 16.4) | tie (tailsitter, tilt-2p2, quadplane) | tailsitter-quad better by 1.0 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) ↑ | 63.5 | 63.3 | 64.0 | tie (tailsitter, tilt-2p2, quadplane) | tailsitter-quad better by 0.7 % than tilt-2p2 (rule > 3 %) | 1/1/1 | cruisePowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.55, quadplane 0.33, tailsitter 0.12; 90 % paired tailsitter−tilt-2p2 [-11.1, 40.2] (inconclusive); tailsitter−quadplane [-21.3, 37.7] (inconclusive) |
| hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) ↑ | 14.2 | 15.0 | 16.2 | tailsitter | tailsitter-quad better by 8.1 % than quadplane (rule > 3 %) | 1/1/1 | hoverPowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.00, quadplane 0.09, tailsitter 0.91; 90 % paired tailsitter−tilt-2p2 [-239.6, -41.7] (tailsitter better); tailsitter−quadplane [-184.5, 19.5] (inconclusive) |
| hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) ↑ | 14.0 | 14.8 | 15.9 | tailsitter | tailsitter-quad better by 7.9 % than quadplane (rule > 3 %) | 1/1/1 | hoverPowerW (proxy: nominal designs); P(rank 1) tilt-2p2 0.00, quadplane 0.09, tailsitter 0.91; 90 % paired tailsitter−tilt-2p2 [-239.6, -41.7] (tailsitter better); tailsitter−quadplane [-184.5, 19.5] (inconclusive) |

**G6 composed plan energies and feasibility (20 % reserve)**

| plan | design | energy Wh | time min | VTOL share | counts (TO/front/back/land) | 15 °C | −10 °C cold-soaked | notes |
|---|---|---|---|---|---|---|---|---|
| reference | tilt-2p2 | 187.8 | 46.2 | 11 % | 1/1/1/1 | ✓ +49 % | ✓ +30 % | — |
| reference | quadplane | 190.3 | 46.2 | 11 % | 1/1/1/1 | ✓ +48 % | ✓ +29 % | — |
| reference | tailsitter | 195.7 | 46.2 | 9 % | 1/1/1/1 | ✓ +45 % | ✓ +26 % | — |
| short-hop | tilt-2p2 | 78.9 | 12.1 | 55 % | 2/2/2/2 | ✓ +255 % | ✓ +223 % | — |
| short-hop | quadplane | 77.7 | 12.1 | 53 % | 2/2/2/2 | ✓ +262 % | ✓ +230 % | — |
| short-hop | tailsitter | 76.8 | 11.8 | 54 % | 2/2/2/2 | ✓ +269 % | ✓ +236 % | — |
| delivery | tilt-2p2 | 107.4 | 15.3 | 61 % | 3/3/3/3 | ✓ +161 % | ✓ +140 % | — |
| delivery | quadplane | 105.4 | 15.2 | 59 % | 3/3/3/3 | ✓ +167 % | ✓ +146 % | — |
| delivery | tailsitter | 104.3 | 14.9 | 59 % | 3/3/3/3 | ✓ +172 % | ✓ +150 % | — |
| inspection | tilt-2p2 | 191.3 | 19.7 | 78 % | 1/4/4/1 | ✓ +47 % | ✓ +39 % | — |
| inspection | quadplane | 185.7 | 19.6 | 77 % | 1/4/4/1 | ✓ +52 % | ✓ +44 % | — |
| inspection | tailsitter | 181.8 | 19.4 | 77 % | 1/4/4/1 | ✓ +56 % | ✓ +48 % | — |
| survey | tilt-2p2 | 218.8 | 61.1 | 8 % | 1/1/1/1 | ✓ +28 % | ✓ +12 % | — |
| survey | quadplane | 221.4 | 61.1 | 8 % | 1/1/1/1 | ✓ +27 % | ✓ +12 % | — |
| survey | tailsitter | 250.0 | 61.1 | 6 % | 1/1/1/1 | ✓ +13 % | ✗ -1 % | — |
| dash | tilt-2p2 | 201.3 | 31.3 | 10 % | 1/1/1/1 | ✓ +39 % | ✓ +20 % | — |
| dash | quadplane | 204.0 | 31.3 | 10 % | 1/1/1/1 | ✓ +38 % | ✓ +19 % | — |
| dash | tailsitter | 190.3 | 31.3 | 10 % | 1/1/1/1 | ✓ +49 % | ✓ +29 % | basis A22 flight failed validate.js (load, back-balloon, back-stall) |
| go-around | tilt-2p2 | 191.8 | 47.0 | 12 % | 1/2/2/1 | ✓ +46 % | ✓ +27 % | — |
| go-around | quadplane | 194.4 | 46.9 | 11 % | 1/2/2/1 | ✓ +45 % | ✓ +27 % | — |
| go-around | tailsitter | 199.6 | 46.9 | 10 % | 1/2/2/1 | ✓ +42 % | ✓ +24 % | — |
| max-range | tilt-2p2 | 279.5 | 80.4 | 7 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | quadplane | 281.0 | 79.7 | 7 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | tailsitter | 282.9 | 72.4 | 6 % | 1/1/1/1 | ✓ +0 % | ✗ -13 % | — |
| hover-only | tilt-2p2 | 281.3 | 15.0 | 100 % | 1/0/0/1 | ✓ +0 % | ✗ -1 % | — |
| hover-only | quadplane | 283.4 | 15.9 | 100 % | 1/0/0/1 | ✓ +0 % | ✗ -2 % | — |
| hover-only | tailsitter | 284.2 | 17.0 | 100 % | 1/0/0/1 | ✓ +0 % | ✗ -1 % | — |

**G6 segment energies (flown basis, calm 15 °C, energy sensors, seed 0)**

| design | take-off Wh (s) | hover W | front Wh (to steady cruise) | back Wh | station capture Wh (s) | landing Wh (s) | cruise W at V_d | Wh/km at V_d | front / back distance m |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 5.96 (18.0) | 1126 | 2.26 | 0.65 | 2.30 (7.3) | 9.43 (33.2) | 222.5 | 3.64 | 55 / 93 |
| quadplane | 5.73 (18.0) | 1075 | 2.37 | 0.56 | 2.08 (6.6) | 8.93 (33.3) | 226.9 | 3.71 | 41 / 90 |
| tailsitter | 4.89 (17.3) | 1005 | 1.84 | 0.72 | 3.77 (13.9) | 8.37 (32.9) | 236.7 | 3.65 | 41 / 128 |

**G6 verification: composed vs full flown plan (flag > 2 %)**

| plan | design | composed Wh | flown Wh | error % | composed / flown min | within tolerance |
|---|---|---|---|---|---|---|
| reference | tilt-2p2 | 187.8 | 188.0 | -0.11 | 46.2 / 46.2 | ✓ |
| short-hop | tilt-2p2 | 78.9 | 79.3 | -0.60 | 12.1 / 12.1 | ✓ |
| delivery | tilt-2p2 | 107.4 | 106.1 | 1.19 | 15.3 / 15.1 | ✓ |
| inspection | tilt-2p2 | 191.3 | 191.4 | -0.04 | 19.7 / 19.7 | ✓ |
| survey | tilt-2p2 | 218.8 | 220.0 | -0.55 | 61.1 / 61.1 | ✓ |
| dash | tilt-2p2 | 201.3 | 201.4 | -0.05 | 31.3 / 31.3 | ✓ |
| go-around | tilt-2p2 | 191.8 | 191.4 | 0.21 | 47.0 / 46.9 | ✓ |
| max-range | tilt-2p2 | 279.5 | 278.7 | 0.26 | 80.4 / 80.3 | ✓ |
| hover-only | tilt-2p2 | 281.3 | 278.8 | 0.87 | 15.0 / 15.0 | ✓ |
| reference | quadplane | 190.3 | 190.5 | -0.11 | 46.2 / 46.2 | ✓ |
| reference | tailsitter | 195.7 | 195.9 | -0.09 | 46.2 / 46.2 | ✓ |

**G6 reference mission (45 min cruise at the design speed): trim estimate vs composed vs FLOWN**

| design | trim estimate Wh (source) | composed Wh | flown Wh (status) | trim vs flown % | composed vs flown % |
|---|---|---|---|---|---|
| tilt-2p2 | 188.0 (estimate) | 187.8 | 188.0 (pass) | -0.03 | -0.11 |
| quadplane | 190.2 (estimate) | 190.3 | 190.5 (pass) | -0.19 | -0.11 |
| tailsitter | 196.7 (estimate) | 195.7 | 195.9 (pass) | 0.43 | -0.09 |

The trim estimate is the reference-mission energy of the trade study (tradestudy.evaluatePreset quick path: power curve, estimated transitions, 20 % reserve not included in the energy); the flown value is the full 45-min reference plan flown by this campaign (energy sensors, calm, seed 0). This replaces the stored flown spot checks the trim-vs-flown claim used to rest on (audit G12).

**G6 crossovers: where the energy order of two designs flips (linear in the added quantity)**

| added quantity | pair | crossover | order |
|---|---|---|---|
| extra hover minutes on the reference plan | tilt-2p2 ↔ quadplane | 2.95 min | tilt-2p2 cheaper below, quadplane above |
| extra hover minutes on the reference plan | tilt-2p2 ↔ tailsitter | 3.94 min | tilt-2p2 cheaper below, tailsitter above |
| extra hover minutes on the reference plan | quadplane ↔ tailsitter | 4.66 min | quadplane cheaper below, tailsitter above |
| extra transition pairs on the reference plan | quadplane ↔ tailsitter | 14.0 pairs | quadplane cheaper below, tailsitter above |
| extra transition pairs on the reference plan | tilt-2p2 ↔ tailsitter | 21.6 pairs | tilt-2p2 cheaper below, tailsitter above |
| cruise distance after the reference VTOL segments | tilt-2p2 ↔ quadplane | 11.2 km | quadplane cheaper below, tilt-2p2 above |
| cruise distance after the reference VTOL segments | tilt-2p2 ↔ tailsitter | 154.4 km | tailsitter cheaper below, tilt-2p2 above |

Slopes: hover minute = P_H/60; transition pair = E_front + E_back + P_H × gate wait; cruise distance = P_cruise(V_d)/(3.6 V_d) from zero cruise. Ranges: ≤ 120 min, ≤ 200 pairs, ≤ 1000 km.

## G7 — Temperature and elevation

**Question.** How do hot / cold / high conditions change power, thrust margin, endurance and pack temperature, and does every design still fly?

**Method.** trim: quick evaluatePreset at ISA density for the surface temperature and elevation; endurance with the pack isothermal at ambient (the trade study's estimate — G13 has the self-heating thermal model); peak pack temperature over a full-endurance mission (enduranceThermal); flown: transition-test at the corners, calm + 6.5 m/s 90°

Result status of the flown runs: tilt-2p2 pass 5, limit 2, domain 13 (DOMAIN-only 10); quadplane pass 8, limit 2, domain 10 (DOMAIN-only 10); tailsitter pass 11, fail 9.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| -10 °C, 0 m (trim) | cruise endurance (min) ↑ | 48.4 (hover 1073 W, T/W 1.48) | 51.8 (hover 1017 W, T/W 1.49) | 51.5 (hover 941 W, T/W 1.52) | tie (quadplane, tailsitter) | quadplane better by 0.7 % than tailsitter-quad (rule > 3 %) | 1/1/1 | enduranceIsoColdMin; P(rank 1) —; 90 % paired quadplane−tilt-2p2 — (no study pair); quadplane−tailsitter — (no study pair) |
| -10 °C, 1000 m (trim) | cruise endurance (min) ↑ | 44.6 (hover 1132 W, T/W 1.42) | 49.4 (hover 1074 W, T/W 1.40) | 52.6 (hover 993 W, T/W 1.43) | tailsitter | tailsitter-quad better by 6.5 % than quadplane (rule > 3 %) | 1/1/1 | enduranceIsoColdMin (proxy: nominal designs); P(rank 1) —; 90 % paired tailsitter−tilt-2p2 — (no study pair); tailsitter−quadplane — (no study pair) |
| -10 °C, 2000 m (trim) | cruise endurance (min) ↑ | 40.1 (hover 1197 W, T/W 1.34) | 44.5 (hover 1136 W, T/W 1.31) | 51.2 (hover 1049 W, T/W 1.34) | tailsitter | tailsitter-quad better by 15.1 % than quadplane (rule > 3 %) | 1/1/1 | enduranceIsoColdMin (proxy: nominal designs); P(rank 1) —; 90 % paired tailsitter−tilt-2p2 — (no study pair); tailsitter−quadplane — (no study pair) |
| -10 °C, 3000 m (trim) | cruise endurance (min) ↑ | 34.7 (hover 1267 W, T/W 1.26) | 39.0 (hover 1203 W, T/W 1.22) | 46.3 (hover 1110 W, T/W 1.25) | tailsitter | tailsitter-quad better by 18.6 % than quadplane (rule > 3 %) | 1/1/1 | enduranceIsoColdMin (proxy: nominal designs); P(rank 1) —; 90 % paired tailsitter−tilt-2p2 — (no study pair); tailsitter−quadplane — (no study pair) |
| 0 °C, 0 m (trim) | cruise endurance (min) ↑ | 59.3 (hover 1091 W, T/W 1.65) | 59.2 (hover 1034 W, T/W 1.61) | 57.7 (hover 957 W, T/W 1.64) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 0.1 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 0 °C, 1000 m (trim) | cruise endurance (min) ↑ | 60.2 (hover 1151 W, T/W 1.55) | 60.2 (hover 1092 W, T/W 1.51) | 59.2 (hover 1010 W, T/W 1.53) | tie (quadplane, tilt-2p2, tailsitter) | quadplane better by 0.0 % than tilt-2p2 (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired quadplane−tilt-2p2 [-8.5, 7.9] (inconclusive); quadplane−tailsitter [-7.1, 10.5] (inconclusive) |
| 0 °C, 2000 m (trim) | cruise endurance (min) ↑ | 60.0 (hover 1217 W, T/W 1.46) | 60.2 (hover 1155 W, T/W 1.41) | 60.0 (hover 1067 W, T/W 1.43) | tie (quadplane, tailsitter, tilt-2p2) | quadplane better by 0.3 % than tailsitter-quad (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired quadplane−tilt-2p2 [-8.5, 7.9] (inconclusive); quadplane−tailsitter [-7.1, 10.5] (inconclusive) |
| 0 °C, 3000 m (trim) | cruise endurance (min) ↑ | 57.1 (hover 1289 W, T/W 1.36) | 58.7 (hover 1224 W, T/W 1.30) | 59.9 (hover 1129 W, T/W 1.33) | tie (tailsitter, quadplane) | tailsitter-quad better by 1.9 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tailsitter−tilt-2p2 [-10.2, 6.0] (inconclusive); tailsitter−quadplane [-10.5, 7.1] (inconclusive) |
| 15 °C, 0 m (trim) | cruise endurance (min) ↑ | 65.8 (hover 1117 W, T/W 1.83) | 65.4 (hover 1060 W, T/W 1.76) | 63.7 (hover 980 W, T/W 1.77) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.6 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin; P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 15 °C, 1000 m (trim) | cruise endurance (min) ↑ | 66.8 (hover 1180 W, T/W 1.71) | 66.4 (hover 1119 W, T/W 1.63) | 65.2 (hover 1034 W, T/W 1.65) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 0.6 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 15 °C, 2000 m (trim) | cruise endurance (min) ↑ | 66.9 (hover 1247 W, T/W 1.59) | 66.3 (hover 1184 W, T/W 1.51) | 66.0 (hover 1093 W, T/W 1.52) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 0.9 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 15 °C, 3000 m (trim) | cruise endurance (min) ↑ | 65.9 (hover 1321 W, T/W 1.48) | 65.0 (hover 1255 W, T/W 1.39) | 65.7 (hover 1157 W, T/W 1.40) | tie (tilt-2p2, tailsitter, quadplane) | tilt-2p2 better by 0.4 % than tailsitter-quad (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 25 °C, 0 m (trim) | cruise endurance (min) ↑ | 69.1 (hover 1135 W, T/W 1.91) | 68.6 (hover 1076 W, T/W 1.82) | 66.9 (hover 995 W, T/W 1.83) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.7 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 25 °C, 1000 m (trim) | cruise endurance (min) ↑ | 70.0 (hover 1198 W, T/W 1.78) | 69.4 (hover 1137 W, T/W 1.68) | 68.3 (hover 1050 W, T/W 1.69) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 0.8 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 25 °C, 2000 m (trim) | cruise endurance (min) ↑ | 70.0 (hover 1267 W, T/W 1.65) | 69.1 (hover 1203 W, T/W 1.55) | 68.9 (hover 1110 W, T/W 1.56) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 1.2 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 25 °C, 3000 m (trim) | cruise endurance (min) ↑ | 68.8 (hover 1342 W, T/W 1.52) | 67.5 (hover 1275 W, T/W 1.42) | 68.3 (hover 1175 W, T/W 1.43) | tie (tilt-2p2, tailsitter, quadplane) | tilt-2p2 better by 0.7 % than tailsitter-quad (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 40 °C, 0 m (trim) | cruise endurance (min) ↑ | 72.6 (hover 1160 W, T/W 1.97) | 72.0 (hover 1101 W, T/W 1.88) | 70.2 (hover 1017 W, T/W 1.88) | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.9 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 40 °C, 1000 m (trim) | cruise endurance (min) ↑ | 73.3 (hover 1225 W, T/W 1.85) | 72.5 (hover 1163 W, T/W 1.73) | 71.5 (hover 1073 W, T/W 1.73) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 1.1 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 40 °C, 2000 m (trim) | cruise endurance (min) ↑ | 73.0 (hover 1295 W, T/W 1.71) | 71.8 (hover 1231 W, T/W 1.58) | 71.8 (hover 1135 W, T/W 1.59) | tie (tilt-2p2, quadplane, tailsitter) | tilt-2p2 better by 1.6 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 40 °C, 3000 m (trim) | cruise endurance (min) ↑ | 71.3 (hover 1372 W, T/W 1.57) | 69.7 (hover 1304 W, T/W 1.44) | 70.7 (hover 1201 W, T/W 1.45) | tie (tilt-2p2, tailsitter, quadplane) | tilt-2p2 better by 0.9 % than tailsitter-quad (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 2/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | 2/4 | tie (tilt-2p2, quadplane, tailsitter) | 50 % vs 50 % (95 % CI [15 %, 85 %] vs [15 %, 85 %], overlap) | 4/4/4 |  |
| 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | 2/4 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |  |
| 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | 2/4 | tie (quadplane, tilt-2p2, tailsitter) | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) | 4/4/4 |  |
| 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/4 (1 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | 3/4 | tie (quadplane, tilt-2p2, tailsitter) | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) | 4/4/4 |  |
| 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 3/4 (0 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | 2/4 | tie (quadplane, tilt-2p2, tailsitter) | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) | 4/4/4 |  |

- -10 °C, 0 m (trim): tilt-2p2: T/W 1.48 < 1.8; quadplane: T/W 1.49 < 1.8; tailsitter: T/W 1.52 < 1.8
- -10 °C, 1000 m (trim): tilt-2p2: T/W 1.42 < 1.8; quadplane: T/W 1.40 < 1.8; tailsitter: T/W 1.43 < 1.8
- -10 °C, 2000 m (trim): tilt-2p2: T/W 1.34 < 1.8; quadplane: T/W 1.31 < 1.8; tailsitter: T/W 1.34 < 1.8
- -10 °C, 3000 m (trim): tilt-2p2: T/W 1.26 < 1.8; quadplane: T/W 1.22 < 1.8; tailsitter: T/W 1.25 < 1.8
- 0 °C, 0 m (trim): tilt-2p2: T/W 1.65 < 1.8; quadplane: T/W 1.61 < 1.8; tailsitter: T/W 1.64 < 1.8
- 0 °C, 1000 m (trim): tilt-2p2: T/W 1.55 < 1.8; quadplane: T/W 1.51 < 1.8; tailsitter: T/W 1.53 < 1.8
- 0 °C, 2000 m (trim): tilt-2p2: T/W 1.46 < 1.8; quadplane: T/W 1.41 < 1.8; tailsitter: T/W 1.43 < 1.8
- 0 °C, 3000 m (trim): tilt-2p2: T/W 1.36 < 1.8; quadplane: T/W 1.30 < 1.8; tailsitter: T/W 1.33 < 1.8
- 15 °C, 0 m (trim): quadplane: T/W 1.76 < 1.8; tailsitter: T/W 1.77 < 1.8
- 15 °C, 1000 m (trim): tilt-2p2: T/W 1.71 < 1.8; quadplane: T/W 1.63 < 1.8; tailsitter: T/W 1.65 < 1.8
- 15 °C, 2000 m (trim): tilt-2p2: T/W 1.59 < 1.8; quadplane: T/W 1.51 < 1.8; tailsitter: T/W 1.52 < 1.8
- 15 °C, 3000 m (trim): tilt-2p2: T/W 1.48 < 1.8; quadplane: T/W 1.39 < 1.8; tailsitter: T/W 1.40 < 1.8
- 25 °C, 1000 m (trim): tilt-2p2: T/W 1.78 < 1.8; quadplane: T/W 1.68 < 1.8; tailsitter: T/W 1.69 < 1.8
- 25 °C, 2000 m (trim): tilt-2p2: T/W 1.65 < 1.8; quadplane: T/W 1.55 < 1.8; tailsitter: T/W 1.56 < 1.8
- 25 °C, 3000 m (trim): tilt-2p2: T/W 1.52 < 1.8; quadplane: T/W 1.42 < 1.8; tailsitter: T/W 1.43 < 1.8
- 40 °C, 1000 m (trim): quadplane: T/W 1.73 < 1.8; tailsitter: T/W 1.73 < 1.8
- 40 °C, 2000 m (trim): tilt-2p2: T/W 1.71 < 1.8; quadplane: T/W 1.58 < 1.8; tailsitter: T/W 1.59 < 1.8
- 40 °C, 3000 m (trim): tilt-2p2: T/W 1.57 < 1.8; quadplane: T/W 1.44 < 1.8; tailsitter: T/W 1.45 < 1.8

**G7 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| -10 °C 0 m, transition-test calm + w90 | limit 2, domain 2 (DOMAIN-only 2); limits: batt-voltage-floor 2; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 2); max 3.17 Ws avg / 3.50 inst / 0.56 core; min x̄ -3.00 | limit 2, domain 2 (DOMAIN-only 2); limits: batt-voltage-floor 2; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 2); max 3.77 Ws avg / 3.82 inst / 0.09 core; min x̄ -1.37 | pass 2, fail 2; limits: none; domain: none; VRS gate 0/4 (50-rev 0, inst 0); max 0.32 Ws avg / 0.40 inst / 0.00 core; min x̄ -0.50 |
| 40 °C 0 m, transition-test calm + w90 | pass 2, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 2); max 2.70 Ws avg / 3.00 inst / 0.31 core; min x̄ -3.01 | pass 2, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 2); max 3.41 Ws avg / 3.69 inst / 0.05 core; min x̄ -1.20 | pass 2, fail 2; limits: none; domain: none; VRS gate 0/4 (50-rev 0, inst 0); max 0.17 Ws avg / 0.22 inst / 0.00 core; min x̄ -0.46 |
| 15 °C 2000 m, transition-test calm + w90 | pass 2, domain 2 (DOMAIN-only 1); limits: none; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 2); max 2.08 Ws avg / 2.15 inst / 0.33 core; min x̄ -3.01 | pass 2, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 2); max 2.73 Ws avg / 2.87 inst / 0.03 core; min x̄ -1.32 | pass 2, fail 2; limits: none; domain: none; VRS gate 0/4 (50-rev 0, inst 0); max 0.11 Ws avg / 0.25 inst / 0.00 core; min x̄ -0.43 |
| 40 °C 2000 m, transition-test calm + w90 | pass 1, domain 3 (DOMAIN-only 2); limits: none; domain: rotor-vrs 3; VRS gate 3/4 (50-rev 2, inst 3); max 1.89 Ws avg / 2.02 inst / 0.35 core; min x̄ -3.02 | pass 2, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 2); max 2.32 Ws avg / 2.41 inst / 0.04 core; min x̄ -1.30 | pass 3, fail 1; limits: none; domain: none; VRS gate 0/4 (50-rev 0, inst 0); max 0.10 Ws avg / 0.22 inst / 0.00 core; min x̄ -0.41 |
| 40 °C 3000 m, transition-test calm + w90 | domain 4 (DOMAIN-only 3); limits: none; domain: rotor-vrs 4; VRS gate 4/4 (50-rev 3, inst 4); max 2.70 Ws avg / 2.82 inst / 0.37 core; min x̄ -3.02 | pass 2, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 1, inst 3); max 2.04 Ws avg / 2.10 inst / 0.01 core; min x̄ -1.34 | pass 2, fail 2; limits: none; domain: none; VRS gate 0/4 (50-rev 0, inst 0); max 0.12 Ws avg / 0.16 inst / 0.00 core; min x̄ -0.39 |

**G7 trim detail**

| condition | design | hover W | cruise W | T/W | cell A / rating | endurance min | ref. mission Wh | margin % | peak pack °C (full-endurance mission) | V_s m/s | fails |
|---|---|---|---|---|---|---|---|---|---|---|---|
| -10 °C 0 m | tilt-2p2 | 1073 | 230 | 1.48 ✗ | 31.5/45 | 48.4 | 192.5 | 12 | -0.9 | 10.9 | SKY3-009a |
| -10 °C 1000 m | tilt-2p2 | 1132 | 221 | 1.42 ✗ | 30.9/45 | 44.6 | 186.8 | 5 | -0.6 | 11.5 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | tilt-2p2 | 1197 | 214 | 1.34 ✗ | 29.2/45 | 40.1 | 183.4 | -4 | -0.2 | 12.3 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | tilt-2p2 | 1267 | 211 | 1.26 ✗ | 27.5/45 | 34.7 | 182.3 | -14 | 0.4 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | tilt-2p2 | 1091 | 227 | 1.65 ✗ | 35.5/45 | 59.3 | 190.5 | 33 | 7.1 | 11.1 | SKY3-009a |
| 0 °C 1000 m | tilt-2p2 | 1151 | 218 | 1.55 ✗ | 33.6/45 | 60.2 | 185.5 | 35 | 7.3 | 11.8 | SKY3-009a |
| 0 °C 2000 m | tilt-2p2 | 1217 | 213 | 1.46 ✗ | 31.6/45 | 60.0 | 182.8 | 35 | 7.7 | 12.5 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | tilt-2p2 | 1289 | 211 | 1.36 ✗ | 29.6/45 | 57.1 | 182.5 | 30 | 8.2 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | tilt-2p2 | 1117 | 222 | 1.83 | 39.2/45 | 65.8 | 188.0 | 46 | 20.0 | 11.4 | — |
| 15 °C 1000 m | tilt-2p2 | 1180 | 216 | 1.71 ✗ | 36.7/45 | 66.8 | 184.0 | 48 | 20.2 | 12.1 | SKY3-009a |
| 15 °C 2000 m | tilt-2p2 | 1247 | 212 | 1.59 ✗ | 34.3/45 | 66.9 | 182.4 | 48 | 20.4 | 12.8 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | tilt-2p2 | 1321 | 211 | 1.48 ✗ | 31.9/45 | 65.9 | 183.1 | 47 | 20.8 | 13.6 | SKY3-008 SKY3-009a |
| 25 °C 0 m | tilt-2p2 | 1135 | 220 | 1.91 | 40.9/45 | 69.1 | 186.6 | 53 | 29.0 | 11.6 | — |
| 25 °C 1000 m | tilt-2p2 | 1198 | 214 | 1.78 ✗ | 38.2/45 | 70.0 | 183.3 | 55 | 29.2 | 12.3 | SKY3-009a |
| 25 °C 2000 m | tilt-2p2 | 1267 | 211 | 1.65 ✗ | 35.5/45 | 70.0 | 182.3 | 54 | 29.4 | 13.0 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | tilt-2p2 | 1342 | 211 | 1.52 ✗ | 32.9/45 | 68.8 | 183.8 | 52 | 29.7 | 13.9 | SKY3-008 SKY3-009a |
| 40 °C 0 m | tilt-2p2 | 1160 | 217 | 1.97 | 41.7/45 | 72.6 | 185.0 | 60 | 43.0 | 11.8 | — |
| 40 °C 1000 m | tilt-2p2 | 1225 | 213 | 1.85 | 39.7/45 | 73.3 | 182.7 | 61 | 43.1 | 12.6 | — |
| 40 °C 2000 m | tilt-2p2 | 1295 | 211 | 1.71 ✗ | 36.7/45 | 73.0 | 182.6 | 60 | 43.3 | 13.4 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | tilt-2p2 | 1372 | 212 | 1.57 ✗ | 33.8/45 | 71.3 | 185.2 | 57 | 43.6 | 14.3 | SKY3-008 SKY3-009a |
| -10 °C 0 m | quadplane | 1017 | 234 | 1.49 ✗ | 28.5/45 | 51.8 | 194.8 | 18 | -1.2 | 11.1 | SKY3-009a |
| -10 °C 1000 m | quadplane | 1074 | 225 | 1.40 ✗ | 26.9/45 | 49.4 | 189.0 | 14 | -1.0 | 11.6 | SKY3-009a |
| -10 °C 2000 m | quadplane | 1136 | 219 | 1.31 ✗ | 25.3/45 | 44.5 | 185.7 | 4 | -0.6 | 12.4 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | quadplane | 1203 | 217 | 1.22 ✗ | 23.7/45 | 39.0 | 185.3 | -6 | -0.0 | 13.3 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | quadplane | 1034 | 231 | 1.61 ✗ | 30.8/45 | 59.2 | 192.7 | 33 | 6.9 | 11.1 | SKY3-009a |
| 0 °C 1000 m | quadplane | 1092 | 223 | 1.51 ✗ | 28.9/45 | 60.2 | 187.7 | 35 | 7.0 | 11.8 | SKY3-009a |
| 0 °C 2000 m | quadplane | 1155 | 218 | 1.41 ✗ | 27.0/45 | 60.2 | 185.3 | 35 | 7.3 | 12.7 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | quadplane | 1224 | 217 | 1.30 ✗ | 25.2/45 | 58.7 | 185.7 | 33 | 7.8 | 13.6 | SKY3-008 SKY3-009a |
| 15 °C 0 m | quadplane | 1060 | 227 | 1.76 ✗ | 33.3/45 | 65.4 | 190.2 | 46 | 19.8 | 11.6 | SKY3-009a |
| 15 °C 1000 m | quadplane | 1119 | 220 | 1.63 ✗ | 31.1/45 | 66.4 | 186.3 | 48 | 20.0 | 12.3 | SKY3-009a |
| 15 °C 2000 m | quadplane | 1184 | 217 | 1.51 ✗ | 28.8/45 | 66.3 | 185.1 | 47 | 20.2 | 13.1 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | quadplane | 1255 | 217 | 1.39 ✗ | 26.6/45 | 65.0 | 186.8 | 45 | 20.6 | 13.8 | SKY3-008 SKY3-009a |
| 25 °C 0 m | quadplane | 1076 | 225 | 1.82 | 34.4/45 | 68.6 | 188.8 | 52 | 28.9 | 11.8 | — |
| 25 °C 1000 m | quadplane | 1137 | 219 | 1.68 ✗ | 32.0/45 | 69.4 | 185.7 | 53 | 29.0 | 12.5 | SKY3-009a |
| 25 °C 2000 m | quadplane | 1203 | 217 | 1.55 ✗ | 29.5/45 | 69.1 | 185.3 | 53 | 29.2 | 13.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | quadplane | 1275 | 218 | 1.42 ✗ | 27.2/45 | 67.5 | 187.9 | 50 | 29.6 | 14.0 | SKY3-008 SKY3-009a |
| 40 °C 0 m | quadplane | 1101 | 222 | 1.88 | 35.5/45 | 72.0 | 187.2 | 58 | 42.9 | 12.1 | — |
| 40 °C 1000 m | quadplane | 1163 | 218 | 1.73 ✗ | 32.8/45 | 72.5 | 185.2 | 59 | 43.0 | 12.8 | SKY3-009a |
| 40 °C 2000 m | quadplane | 1231 | 217 | 1.58 ✗ | 30.1/45 | 71.8 | 185.9 | 58 | 43.2 | 13.6 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | quadplane | 1304 | 220 | 1.44 ✗ | 27.6/45 | 69.7 | 190.0 | 54 | 43.4 | 14.5 | SKY3-008 SKY3-009a |
| -10 °C 0 m | tailsitter | 941 | 245 | 1.52 ✗ | 27.0/45 | 51.5 | 202.4 | 17 | -1.3 | 12.5 | SKY3-009a |
| -10 °C 1000 m | tailsitter | 993 | 234 | 1.43 ✗ | 25.5/45 | 52.6 | 195.2 | 20 | -1.3 | 13.3 | SKY3-009a |
| -10 °C 2000 m | tailsitter | 1049 | 226 | 1.34 ✗ | 24.0/45 | 51.2 | 190.4 | 17 | -1.1 | 14.1 | SKY3-008 SKY3-009a |
| -10 °C 3000 m | tailsitter | 1110 | 221 | 1.25 ✗ | 22.5/45 | 46.3 | 187.9 | 8 | -0.6 | 15.1 | SKY3-008 SKY3-009a |
| 0 °C 0 m | tailsitter | 957 | 242 | 1.64 ✗ | 28.9/45 | 57.7 | 199.9 | 30 | 6.8 | 12.8 | SKY3-009a |
| 0 °C 1000 m | tailsitter | 1010 | 232 | 1.53 ✗ | 27.2/45 | 59.2 | 193.6 | 33 | 6.8 | 13.6 | SKY3-009a |
| 0 °C 2000 m | tailsitter | 1067 | 224 | 1.43 ✗ | 25.4/45 | 60.0 | 189.3 | 35 | 7.0 | 14.4 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | tailsitter | 1129 | 220 | 1.33 ✗ | 23.7/45 | 59.9 | 187.5 | 34 | 7.3 | 15.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | tailsitter | 980 | 237 | 1.77 ✗ | 31.1/45 | 63.7 | 196.7 | 42 | 19.8 | 13.1 | SKY3-009a |
| 15 °C 1000 m | tailsitter | 1034 | 228 | 1.65 ✗ | 29.0/45 | 65.2 | 191.5 | 45 | 19.8 | 13.9 | SKY3-009a |
| 15 °C 2000 m | tailsitter | 1093 | 222 | 1.52 ✗ | 27.0/45 | 66.0 | 188.3 | 46 | 20.0 | 14.8 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | tailsitter | 1157 | 220 | 1.40 ✗ | 24.9/45 | 65.7 | 187.7 | 46 | 20.2 | 15.8 | SKY3-008 SKY3-009a |
| 25 °C 0 m | tailsitter | 995 | 234 | 1.83 | 32.0/45 | 66.9 | 195.0 | 48 | 28.8 | 13.3 | — |
| 25 °C 1000 m | tailsitter | 1050 | 226 | 1.69 ✗ | 29.8/45 | 68.3 | 190.3 | 51 | 28.9 | 14.2 | SKY3-009a |
| 25 °C 2000 m | tailsitter | 1110 | 221 | 1.56 ✗ | 27.5/45 | 68.9 | 188.0 | 52 | 29.0 | 15.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | tailsitter | 1175 | 220 | 1.43 ✗ | 25.4/45 | 68.3 | 188.1 | 51 | 29.2 | 16.0 | SKY3-008 SKY3-009a |
| 40 °C 0 m | tailsitter | 1017 | 230 | 1.88 | 32.8/45 | 70.2 | 192.9 | 55 | 42.8 | 13.7 | — |
| 40 °C 1000 m | tailsitter | 1073 | 224 | 1.73 ✗ | 30.4/45 | 71.5 | 189.1 | 57 | 42.9 | 14.5 | SKY3-009a |
| 40 °C 2000 m | tailsitter | 1135 | 220 | 1.59 ✗ | 28.0/45 | 71.8 | 187.5 | 58 | 43.0 | 15.4 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | tailsitter | 1201 | 220 | 1.45 ✗ | 25.7/45 | 70.7 | 189.2 | 56 | 43.2 | 16.4 | SKY3-008 SKY3-009a |

**G7 flown corners**

| condition | design | passes | mean energy Wh (completed runs) | steady hover W (calm / w90) | max alt loss m | peak pack °C | failures |
|---|---|---|---|---|---|---|---|
| -10 °C 0 m | tilt-2p2 | 2/4 | 22.0 (4) | 1077 / 1487 | 0.58 | -2.4 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | quadplane | 2/4 | 20.3 (4) | 1021 / 1408 | 0.57 | -4.1 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | tailsitter | 2/4 | 19.2 (4) | 948 / 890 | 3.59 | -6.1 | back-alt-loss, back-balloon, back-stall |
| 40 °C 0 m | tilt-2p2 | 4/4 | 23.7 (4) | 1165 / 1532 | 0.53 | 42.1 | rotor-vrs |
| 40 °C 0 m | quadplane | 4/4 | 22.1 (4) | 1106 / 1363 | 0.51 | 41.9 | rotor-vrs |
| 40 °C 0 m | tailsitter | 2/4 | 20.5 (4) | 1027 / 960 | 2.12 | 41.2 | back-balloon, back-stall |
| 15 °C 2000 m | tilt-2p2 | 3/4 | 25.5 (3) | 1252 / 1602 | 0.57 | 19.1 | back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs |
| 15 °C 2000 m | quadplane | 4/4 | 23.5 (4) | 1192 / 1363 | 0.56 | 18.4 | rotor-vrs |
| 15 °C 2000 m | tailsitter | 2/4 | 22.5 (4) | 1107 / 1035 | 2.73 | 17.6 | back-stall |
| 40 °C 2000 m | tilt-2p2 | 3/4 | 26.6 (3) | 1301 / 1646 | 0.65 | 42.4 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 2000 m | quadplane | 4/4 | 24.6 (4) | 1240 / 1375 | 0.48 | 42.0 | rotor-vrs |
| 40 °C 2000 m | tailsitter | 3/4 | 23.6 (4) | 1152 / 1078 | 2.33 | 41.6 | back-stall |
| 40 °C 3000 m | tilt-2p2 | 3/4 | 28.1 (3) | 1379 / 1726 | 0.91 | 42.5 | rotor-vrs, speed-margin, transitions |
| 40 °C 3000 m | quadplane | 4/4 | 26.0 (4) | 1317 / 1407 | 0.36 | 42.2 | rotor-vrs |
| 40 °C 3000 m | tailsitter | 2/4 | 25.4 (3) | 1226 / 1150 | 2.28 | 41.8 | back-alt-loss, back-balloon, back-stall, speed-margin, transitions |

## G8 — Wind envelope (transition mission)

**Question.** Up to which mean wind does each design complete the transition mission from every direction, and how heading-sensitive is it?

**Method.** transition-test (30 s cruise at the design speed) with mean wind from 0/45/90/135/180°, Dryden turbulence 'auto' (MIL-HDBK-1797 intensity from the mean wind), seeds 0/5/9 + 101/211/307 (campaign-3: 6 seeds, appended; common random numbers); D-G1 scoring (validate.js mission criteria, no operational-limit violation; DOMAIN-only runs scored on the mission criteria, every decision re-taken with them as failures)

Result status of the flown runs: tilt-2p2 pass 67, fail 8, domain 111 (DOMAIN-only 101); quadplane pass 51, fail 36, domain 99 (DOMAIN-only 93); tailsitter pass 53, fail 121, domain 12 (DOMAIN-only 7).

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| 0 m/s, calm × 6 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 | 6/6 | 6/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |  |
| 3 m/s, 5 directions × 6 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 30/30 (21 if DOMAIN-only fail) | 30/30 (21 if DOMAIN-only fail) | 28/30 (26 if DOMAIN-only fail) | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [89 %, 100 %] vs [89 %, 100 %], overlap) | 30/30/30 |  |
| 5 m/s, 5 directions × 6 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 30/30 (2 if DOMAIN-only fail) | 30/30 (3 if DOMAIN-only fail) | 14/30 (12 if DOMAIN-only fail) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 100 % (95 % CI [89 %, 100 %] vs [89 %, 100 %], overlap)); as failures → tie (tailsitter, quadplane) (40 % vs 10 % (95 % CI [25 %, 58 %] vs [3 %, 26 %], overlap)) | 30/30/30 |  |
| 6.5 m/s, 5 directions × 6 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 30/30 (2 if DOMAIN-only fail) | 30/30 (1 if DOMAIN-only fail) | 9/30 (6 if DOMAIN-only fail) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 100 % (95 % CI [89 %, 100 %] vs [89 %, 100 %], overlap)); as failures → tie (tailsitter, tilt-2p2, quadplane) (20 % vs 7 % (95 % CI [10 %, 37 %] vs [2 %, 21 %], overlap)) | 30/30/30 |  |
| 8 m/s, 5 directions × 6 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 29/30 (6 if DOMAIN-only fail) | 28/30 (7 if DOMAIN-only fail) | 3/30 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (97 % vs 93 % (95 % CI [83 %, 99 %] vs [79 %, 98 %], overlap)); as failures → tie (quadplane, tilt-2p2, tailsitter) (23 % vs 20 % (95 % CI [12 %, 41 %] vs [10 %, 37 %], overlap)) | 30/30/30 |  |
| 10 m/s, 5 directions × 6 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 25/30 (16 if DOMAIN-only fail) | 16/30 (9 if DOMAIN-only fail) | 0/30 | tie (tilt-2p2, quadplane) | 83 % vs 53 % (95 % CI [66 %, 93 %] vs [36 %, 70 %], overlap) | 30/30/30 |  |
| 12 m/s, 5 directions × 6 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 18/30 (14 if DOMAIN-only fail) | 4/30 | 0/30 | tilt-2p2 | 60 % vs 13 % (95 % CI [42 %, 75 %] vs [5 %, 30 %], disjoint) | 30/30/30 |  |
| wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) ↑ | 8 (0 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | 3 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (8 vs 8 m/s (0 grid steps)); as failures → tie (tailsitter, tilt-2p2, quadplane) (3 vs 0 m/s (1 grid step)) | 186/186/186 |  |
| 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) ↓ | 0.29 [0.08–0.71] (28 DOMAIN-flagged) | 0.20 [0.01–0.58] (29 DOMAIN-flagged) | 2.21 [0.34–16.78] (4 DOMAIN-flagged) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2, tailsitter) (0.20 vs 0.29 (31 % better; spreads [0.01, 0.58] vs [0.08, 0.71] overlap)); as failures → tie (quadplane, tilt-2p2) (0.11 vs 0.12 (14 % better; spreads [0.11, 0.11] vs [0.12, 0.12] disjoint)) | 30/30/30 |  |
| 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) ↓ | 0.26 [0.00–0.85] (13 DOMAIN-flagged) | 0.29 [0.00–0.86] (9 DOMAIN-flagged) | 2.80 [0.00–8.49] (1 DOMAIN-flagged) | tie (tilt-2p2, quadplane, tailsitter) | 0.26 vs 0.29 (10 % better; spreads [0.00, 0.85] vs [0.00, 0.86] overlap) | 30/29/23 |  |
| 6.5 m/s: worst touchdown speed | touchdown speed (m/s) ↓ | 0.62 [0.43–0.94] (28 DOMAIN-flagged) | 0.59 [0.34–0.78] (29 DOMAIN-flagged) | 0.61 [0.44–0.81] (4 DOMAIN-flagged) | tie (quadplane, tailsitter, tilt-2p2) | 0.59 vs 0.61 (2 % better; spreads [0.34, 0.78] vs [0.44, 0.81] overlap) | 30/30/30 |  |
| 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) ↓ | 22.0 (30/30) [20.1 w/o DOMAIN-flagged] | 20.8 (30/30) [19.3 w/o DOMAIN-flagged] | 19.8 (28/30) [19.6 w/o DOMAIN-flagged] | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tailsitter (tailsitter-quad better by 4.9 % than quadplane (rule > 3 %)); as failures → tie (quadplane, tailsitter) (quadplane better by 1.6 % than tailsitter-quad (rule > 3 %)) | 30/30/28 | missionEnergyWh (proxy: nominal designs); P(rank 1) tilt-2p2 0.50, quadplane 0.36, tailsitter 0.15; 90 % paired tailsitter−tilt-2p2 [-11.2, 29.4] (inconclusive); tailsitter−quadplane [-17.2, 27.8] (inconclusive) |

**G8 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| 0 m/s, calm × 6 seeds | pass 6; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.87 Ws avg / 0.89 inst / 0.32 core; min x̄ -3.08 | pass 6; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.71 Ws avg / 0.73 inst / 0.03 core; min x̄ -1.23 | pass 6; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.42 Ws avg / 0.46 inst / 0.00 core; min x̄ -0.31 |
| 3 m/s, 5 directions × 6 seeds | pass 21, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/30 (50-rev 8, inst 10); max 2.70 Ws avg / 2.73 inst / 0.41 core; min x̄ -3.02 | pass 21, domain 9 (DOMAIN-only 9); limits: none; domain: rotor-vrs 9; VRS gate 9/30 (50-rev 7, inst 9); max 1.50 Ws avg / 1.58 inst / 0.17 core; min x̄ -2.38 | pass 26, fail 2, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/30 (50-rev 1, inst 5); max 1.64 Ws avg / 1.62 inst / 0.28 core; min x̄ -0.61 |
| 5 m/s, 5 directions × 6 seeds | pass 2, domain 28 (DOMAIN-only 28); limits: none; domain: rotor-vrs 28; VRS gate 28/30 (50-rev 26, inst 29); max 5.68 Ws avg / 5.84 inst / 0.76 core; min x̄ -2.93 | pass 3, domain 27 (DOMAIN-only 27); limits: none; domain: rotor-vrs 27; VRS gate 27/30 (50-rev 26, inst 28); max 6.69 Ws avg / 6.66 inst / 0.50 core; min x̄ -3.08 | pass 12, fail 15, domain 3 (DOMAIN-only 2); limits: load 1; domain: rotor-vrs 3; VRS gate 3/30 (50-rev 2, inst 3); max 3.30 Ws avg / 3.84 inst / 0.10 core; min x̄ -0.50 |
| 6.5 m/s, 5 directions × 6 seeds | pass 2, domain 28 (DOMAIN-only 28); limits: none; domain: rotor-vrs 28; VRS gate 28/30 (50-rev 28, inst 29); max 6.62 Ws avg / 6.79 inst / 0.94 core; min x̄ -2.87 | pass 1, domain 29 (DOMAIN-only 29); limits: none; domain: rotor-vrs 29; VRS gate 29/30 (50-rev 27, inst 29); max 6.66 Ws avg / 6.82 inst / 0.73 core; min x̄ -3.31 | pass 6, fail 20, domain 4 (DOMAIN-only 3); limits: load 2; domain: rotor-vrs 4; VRS gate 4/30 (50-rev 2, inst 5); max 2.34 Ws avg / 3.02 inst / 0.09 core; min x̄ -0.60 |
| 8 m/s, 5 directions × 6 seeds | pass 6, domain 24 (DOMAIN-only 23); limits: load 1; domain: rotor-vrs 24; VRS gate 24/30 (50-rev 23, inst 24); max 7.84 Ws avg / 7.66 inst / 1.29 core; min x̄ -2.70 | pass 7, fail 1, domain 22 (DOMAIN-only 21); limits: load 1; domain: rotor-vrs 22; VRS gate 22/30 (50-rev 22, inst 23); max 7.19 Ws avg / 7.22 inst / 0.98 core; min x̄ -3.34 | pass 3, fail 25, domain 2; limits: load 2; domain: rotor-vrs 2; VRS gate 2/30 (50-rev 1, inst 3); max 1.65 Ws avg / 2.00 inst / 0.36 core; min x̄ -0.78 |
| 10 m/s, 5 directions × 6 seeds | pass 16, fail 1, domain 13 (DOMAIN-only 9); limits: load 3; domain: rotor-vrs 13; VRS gate 13/30 (50-rev 12, inst 16); max 7.93 Ws avg / 8.52 inst / 1.71 core; min x̄ -2.89 | pass 9, fail 12, domain 9 (DOMAIN-only 7); limits: load 2; domain: rotor-vrs 9; VRS gate 9/30 (50-rev 8, inst 11); max 3.76 Ws avg / 4.20 inst / 1.07 core; min x̄ -2.57 | fail 29, domain 1; limits: load 3; domain: rotor-vrs 1; VRS gate 1/30 (50-rev 1, inst 3); max 1.48 Ws avg / 2.87 inst / 0.43 core; min x̄ -1.03 |
| 12 m/s, 5 directions × 6 seeds | pass 14, fail 7, domain 9 (DOMAIN-only 4); limits: load 7; domain: rotor-vrs 9; VRS gate 9/30 (50-rev 9, inst 11); max 14.34 Ws avg / 16.29 inst / 1.77 core; min x̄ -2.79 | pass 4, fail 23, domain 3; limits: load 18; domain: rotor-vrs 3; VRS gate 3/30 (50-rev 3, inst 4); max 2.29 Ws avg / 2.77 inst / 1.04 core; min x̄ -1.77 | fail 30; limits: load 4; domain: none; VRS gate 0/30 (50-rev 0, inst 0); max 0.32 Ws avg / 0.32 inst / 0.01 core; min x̄ -1.24 |

**G8 passes by wind and direction**

| design | wind m/s | 0° | 45° | 90° | 135° | 180° | worst direction |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0 | 6/6 | · | · | · | · | 0° |
| tilt-2p2 | 3 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 0° |
| tilt-2p2 | 5 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 0° |
| tilt-2p2 | 6.5 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 0° |
| tilt-2p2 | 8 | 6/6 | 6/6 | 6/6 | 5/6 | 6/6 | 135° |
| tilt-2p2 | 10 | 6/6 | 6/6 | 5/6 | 3/6 | 5/6 | 135° |
| tilt-2p2 | 12 | 6/6 | 4/6 | 3/6 | 3/6 | 2/6 | 180° |
| quadplane | 0 | 6/6 | · | · | · | · | 0° |
| quadplane | 3 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 0° |
| quadplane | 5 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 0° |
| quadplane | 6.5 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 0° |
| quadplane | 8 | 6/6 | 6/6 | 6/6 | 5/6 | 5/6 | 135° |
| quadplane | 10 | 2/6 | 3/6 | 4/6 | 6/6 | 1/6 | 180° |
| quadplane | 12 | 0/6 | 2/6 | 2/6 | 0/6 | 0/6 | 0° |
| tailsitter | 0 | 6/6 | · | · | · | · | 0° |
| tailsitter | 3 | 6/6 | 6/6 | 4/6 | 6/6 | 6/6 | 90° |
| tailsitter | 5 | 4/6 | 2/6 | 0/6 | 2/6 | 6/6 | 90° |
| tailsitter | 6.5 | 1/6 | 1/6 | 0/6 | 2/6 | 5/6 | 90° |
| tailsitter | 8 | 2/6 | 0/6 | 0/6 | 0/6 | 1/6 | 45° |
| tailsitter | 10 | 0/6 | 0/6 | 0/6 | 0/6 | 0/6 | 0° |
| tailsitter | 12 | 0/6 | 0/6 | 0/6 | 0/6 | 0/6 | 0° |

**G8 mean metrics by wind (all directions and seeds)**

| design | wind m/s | energy Wh (completed runs) | front + back s | max alt loss m | td speed m/s | td pos err m | max load g | quad-chutes | crashes |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0 | 22.5 | 15.1 | 0.47 | 0.65 | 1.06 | 1.39 | 0 | 0 |
| tilt-2p2 | 3 | 22.1 | 14.8 | 0.48 | 0.72 | 1.07 | 1.67 | 0 | 0 |
| tilt-2p2 | 5 | 21.8 | 14.3 | 0.66 | 0.83 | 1.03 | 2.23 | 0 | 0 |
| tilt-2p2 | 6.5 | 22.0 | 14.0 | 0.71 | 0.94 | 1.02 | 2.28 | 0 | 0 |
| tilt-2p2 | 8 | 23.2 | 14.0 | 0.50 | 0.93 | 2.06 | 3.49 | 1 | 0 |
| tilt-2p2 | 10 | 32.1 | 15.2 | 0.85 | 1.11 | 3.70 | 3.53 | 2 | 0 |
| tilt-2p2 | 12 | 35.6 | 13.7 | 1.64 | 1.21 | 3.22 | 3.56 | 4 | 2 |
| quadplane | 0 | 21.6 | 13.4 | 0.39 | 0.62 | 1.06 | 1.42 | 0 | 0 |
| quadplane | 3 | 21.5 | 13.2 | 0.48 | 0.73 | 1.03 | 1.53 | 0 | 0 |
| quadplane | 5 | 20.6 | 12.9 | 0.49 | 0.70 | 1.03 | 1.84 | 0 | 0 |
| quadplane | 6.5 | 20.8 | 12.6 | 0.58 | 0.78 | 1.02 | 1.70 | 0 | 0 |
| quadplane | 8 | 22.2 | 11.8 | 0.68 | 0.96 | 1.23 | 2.55 | 1 | 1 |
| quadplane | 10 | 25.1 | 12.2 | 0.86 | 1.00 | 0.99 | 2.74 | 5 | 1 |
| quadplane | 12 | 29.1 | 10.5 | 2.31 | 1.33 | 0.90 | 3.50 | 9 | 1 |
| tailsitter | 0 | 20.3 | 17.5 | 2.15 | 0.67 | 1.91 | 1.74 | 0 | 0 |
| tailsitter | 3 | 20.0 | 17.4 | 3.08 | 0.74 | 1.39 | 1.92 | 0 | 0 |
| tailsitter | 5 | 19.9 | 16.5 | 15.82 | 0.80 | 1.87 | 3.79 | 0 | 0 |
| tailsitter | 6.5 | 19.8 | 16.4 | 16.78 | 0.81 | 3.59 | 5.12 | 2 | 0 |
| tailsitter | 8 | 21.3 | 15.5 | 17.06 | 0.90 | 3.31 | 4.55 | 1 | 0 |
| tailsitter | 10 | 26.8 | 17.1 | 8.49 | 1.55 | 1.04 | 2.92 | 1 | 0 |
| tailsitter | 12 | 53.4 | 15.3 | 38.60 | 2.59 | 13.12 | 3.56 | 8 | 6 |

**G8 heading sensitivity (per-direction means)**

| design | wind m/s | energy range Wh | energy spread | alt-loss range m | worst alt-loss direction |
|---|---|---|---|---|---|
| tilt-2p2 | 3 | 20.6–23.4 | 14 % | 0.19–0.26 | 180° |
| tilt-2p2 | 5 | 19.0–23.9 | 26 % | 0.20–0.40 | 180° |
| tilt-2p2 | 6.5 | 17.9–24.6 | 37 % | 0.18–0.45 | 90° |
| tilt-2p2 | 8 | 17.2–28.3 | 65 % | 0.16–0.32 | 90° |
| tilt-2p2 | 10 | 17.7–58.9 | 233 % | 0.14–0.45 | 180° |
| tilt-2p2 | 12 | 19.7–66.6 | 238 % | 0.13–0.78 | 135° |
| quadplane | 3 | 19.7–23.4 | 19 % | 0.13–0.22 | 180° |
| quadplane | 5 | 17.9–23.0 | 29 % | 0.11–0.26 | 180° |
| quadplane | 6.5 | 16.7–23.9 | 44 % | 0.12–0.27 | 90° |
| quadplane | 8 | 16.0–27.9 | 74 % | 0.07–0.32 | 90° |
| quadplane | 10 | 16.5–40.7 | 147 % | 0.07–0.44 | 135° |
| quadplane | 12 | 19.6–55.0 | 181 % | 0.04–1.38 | 135° |
| tailsitter | 3 | 19.5–20.4 | 5 % | 0.83–1.56 | 90° |
| tailsitter | 5 | 19.3–20.7 | 7 % | 0.76–3.75 | 0° |
| tailsitter | 6.5 | 18.9–20.9 | 10 % | 1.33–4.38 | 0° |
| tailsitter | 8 | 18.8–24.7 | 31 % | 1.34–4.31 | 0° |
| tailsitter | 10 | 22.3–32.6 | 46 % | 1.31–3.56 | 90° |
| tailsitter | 12 | 43.3–71.9 | 66 % | 2.32–6.54 | 45° |

**G8 instant back hand-over (not scored)**

| design | condition | instant hand-overs | failing only on the (null) back-transition checks | following hover-phase alt loss / gain m (worst) | pass: scored → if the hover excursion < 3 m stood in (back-stall unmeasurable) |
|---|---|---|---|---|---|
| quadplane | 10 m/s from 0° | 4/6 | 4 | 0.3 / 6.3 | 2/6 → 4/6 |
| quadplane | 10 m/s from 45° | 3/6 | 3 | 0.5 / 2.4 | 3/6 → 6/6 |
| quadplane | 12 m/s from 0° | 6/6 | 4 | 3.0 / 3.7 | 0/6 → 3/6 |
| quadplane | 12 m/s from 45° | 4/6 | 2 | 6.5 / 0.3 | 2/6 → 4/6 |
| quadplane | 12 m/s from 90° | 2/6 | 0 | 4.5 / 0.3 | 2/6 → 2/6 |
| quadplane | 12 m/s from 135° | 1/6 | 0 | 0.1 / 0.3 | 0/6 → 0/6 |

No back phase exists when the hover loop takes over in the step the back transition starts (ground speed already below vHover in a head wind of about the cruise airspeed). validate.js then scores back-alt-loss, back-balloon, back-stall and transitions on null metrics. The scored pass rates above keep that rule; this table only shows how many failures depend on it.

## G9 — Hover position hold in wind and gusts

**Question.** How well does each design hold position in hover with mean wind plus a discrete gust, and up to which wind does it stay within 2 m?

**Method.** hover-gust mission (40 s hover hold, validate.js gust case) with mean wind from 0/90/180°, Dryden 'auto', a 1-cosine gust of 0 / 3.5 / 6 m/s at t = 25 s for 3 s from the wind direction; seeds 0/5 + 101/401 (campaign-3: 4 seeds, appended); hold error over the hold = controller (navigation estimate vs the hold point, design-dependent) and true (adds the GNSS/EKF drift); D-G1: hold success = hold < 2 m (not crashed, finished) AND no operational-limit violation, DOMAIN-only both ways

Result status of the flown runs: tilt-2p2 pass 120, fail 15, domain 73 (DOMAIN-only 50); quadplane pass 130, fail 20, domain 58 (DOMAIN-only 55); tailsitter pass 120, fail 82, domain 6 (DOMAIN-only 6).

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) ↑ | 8 (4 if DOMAIN-only fail) | 10 (4 if DOMAIN-only fail) | 6.5 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2) (10 vs 8 m/s (1 grid step)); as failures → tie (tailsitter, tilt-2p2, quadplane) (6.5 vs 4 m/s (1 grid step)) | 64/64/64 |
| max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) ↑ | 8 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie (tilt-2p2, quadplane, tailsitter) | 8 vs 8 m/s (0 grid steps) | 72/72/72 |
| max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) ↑ | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | 4 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2) (8 vs 6.5 m/s (1 grid step)); as failures → tie (tilt-2p2, quadplane, tailsitter) (4 vs 4 m/s (0 grid steps)) | 72/72/72 |
| 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) ↓ | 0.48 [0.24–1.15] (6 DOMAIN-flagged) | 0.37 [0.26–0.78] (8 DOMAIN-flagged) | 1.18 [0.40–4.11] (1 DOMAIN-flagged) | tie (quadplane, tilt-2p2, tailsitter) | 0.37 vs 0.48 (23 % better; spreads [0.26, 0.78] vs [0.24, 1.15] overlap) | 12/12/12 |
| 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) ↓ | 7.54 [0.30–55.44] (6 DOMAIN-flagged) | 0.91 [0.30–1.86] (3 DOMAIN-flagged) | 34.30 [0.64–120.77] | tie (quadplane, tilt-2p2, tailsitter) | 0.91 vs 7.54 (88 % better; spreads [0.30, 1.86] vs [0.30, 55.44] overlap) | 12/12/8 |
| 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) ↓ | 0.53 [0.24–1.20] (6 DOMAIN-flagged) | 0.50 [0.26–1.20] (9 DOMAIN-flagged) | 2.49 [0.70–6.84] (1 DOMAIN-flagged) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2, tailsitter) (0.50 vs 0.53 (7 % better; spreads [0.26, 1.20] vs [0.24, 1.20] overlap)); as failures → tie (quadplane, tilt-2p2) (0.43 vs 0.57 (24 % better; spreads [0.31, 0.66] vs [0.24, 1.05] overlap)) | 12/12/12 |
| hold < 2 m (controller), all conditions | hold success rate (D-G1) ↑ | 164/208 (118 if DOMAIN-only fail) | 184/208 (129 if DOMAIN-only fail) | 118/208 (113 if DOMAIN-only fail) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2) (88 % vs 79 % (95 % CI [83 %, 92 %] vs [73 %, 84 %], overlap)); as failures → tie (quadplane, tilt-2p2, tailsitter) (62 % vs 57 % (95 % CI [55 %, 68 %] vs [50 %, 63 %], overlap)) | 208/208/208 |

**G9 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| hold < 2 m (controller), all conditions | pass 120, fail 15, domain 73 (DOMAIN-only 50); limits: load 1; domain: rotor-vrs 73; VRS gate 73/208 (50-rev 65, inst 77); max 10.73 Ws avg / 11.42 inst / 1.37 core; min x̄ -2.49 | pass 130, fail 20, domain 58 (DOMAIN-only 55); limits: load 23; domain: rotor-vrs 58; VRS gate 58/208 (50-rev 46, inst 64); max 3.34 Ws avg / 3.47 inst / 0.85 core; min x̄ -1.51 | pass 120, fail 82, domain 6 (DOMAIN-only 6); limits: none; domain: rotor-vrs 6; VRS gate 6/208 (50-rev 6, inst 7); max 1.77 Ws avg / 1.74 inst / 0.12 core; min x̄ -1.71 |

**G9 controller hold error, mean of max over the hold (m) [worst]**

| design | wind m/s | gust 0 | gust 3.5 | gust 6 |
|---|---|---|---|---|
| tilt-2p2 | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.30 [0.39] |
| tilt-2p2 | 4 | 0.28 [0.33] | 0.30 [0.43] | 0.38 [0.72] |
| tilt-2p2 | 6.5 | 0.31 [0.37] | 0.48 [1.15] | 0.53 [1.20] |
| tilt-2p2 | 8 | 0.70 [1.80] | 0.94 [4.38] | 1.33 [4.69] |
| tilt-2p2 | 10 | 8.24 [50.46] | 7.54 [55.44] | 8.27 [57.63] |
| tilt-2p2 | 12 | 45.34 [207.06] ✗2 crash | 41.51 [206.69] ✗3 crash | 45.66 [209.77] ✗1 crash |
| quadplane | 0 | 0.27 [0.29] | 0.28 [0.30] | 0.29 [0.39] |
| quadplane | 4 | 0.27 [0.30] | 0.29 [0.41] | 0.34 [0.61] |
| quadplane | 6.5 | 0.29 [0.35] | 0.37 [0.78] | 0.50 [1.20] |
| quadplane | 8 | 0.38 [0.62] | 0.47 [0.82] | 0.59 [0.99] |
| quadplane | 10 | 0.86 [1.86] | 0.91 [1.86] | 1.20 [3.74] |
| quadplane | 12 | 1.62 [4.82] | 1.75 [6.92] | 2.60 [7.82] |
| tailsitter | 0 | 0.29 [0.32] | 0.31 [0.40] | 0.53 [0.71] |
| tailsitter | 4 | 0.30 [0.36] | 0.54 [0.69] | 0.98 [1.64] |
| tailsitter | 6.5 | 0.43 [1.24] | 1.18 [4.11] | 2.49 [6.84] |
| tailsitter | 8 | 9.22 [41.74] | 11.31 [48.87] | 13.33 [53.74] |
| tailsitter | 10 | 44.25 [153.06] | 34.30 [120.77] | 37.71 [131.05] |
| tailsitter | 12 | 81.88 [291.55] | 32.11 [102.94] ✗1 crash | 126.20 [497.65] ✗1 crash |

**G9 true hold error (m), max tilt in hover (deg) and mean hover power (W), means**

| design | wind m/s | gust 0: true / tilt / W | gust 3.5: true / tilt / W | gust 6: true / tilt / W |
|---|---|---|---|---|
| tilt-2p2 | 0 | 0.77 / 1.3 / 1117 | 0.77 / 2.4 / 1116 | 0.78 / 4.8 / 1115 |
| tilt-2p2 | 4 | 0.78 / 4.3 / 1115 | 0.79 / 7.6 / 1117 | 0.83 / 11.8 / 1122 |
| tilt-2p2 | 6.5 | 0.81 / 9.7 / 1186 | 0.87 / 13.5 / 1205 | 0.91 / 15.6 / 1209 |
| tilt-2p2 | 8 | 1.03 / 16.6 / 1311 | 1.28 / 18.8 / 1326 | 1.60 / 22.9 / 1333 |
| tilt-2p2 | 10 | 8.48 / 27.5 / 1667 | 7.64 / 27.2 / 1651 | 8.44 / 27.7 / 1640 |
| tilt-2p2 | 12 | 45.52 / 34.9 / 1945 | 41.64 / 32.6 / 1895 | 45.74 / 35.5 / 1899 |
| quadplane | 0 | 0.77 / 1.3 / 1061 | 0.77 / 2.3 / 1061 | 0.78 / 4.6 / 1060 |
| quadplane | 4 | 0.78 / 4.2 / 1031 | 0.79 / 7.2 / 1032 | 0.81 / 11.1 / 1038 |
| quadplane | 6.5 | 0.80 / 9.1 / 1092 | 0.82 / 12.2 / 1099 | 0.94 / 17.4 / 1108 |
| quadplane | 8 | 0.87 / 16.0 / 1254 | 0.90 / 18.8 / 1257 | 0.99 / 22.9 / 1265 |
| quadplane | 10 | 1.21 / 36.0 / 1399 | 1.18 / 35.5 / 1410 | 1.41 / 38.0 / 1417 |
| quadplane | 12 | 1.80 / 42.4 / 1586 | 2.04 / 41.5 / 1588 | 2.72 / 43.6 / 1613 |
| tailsitter | 0 | 0.78 / 1.4 / 984 | 0.79 / 7.6 / 984 | 0.85 / 20.4 / 984 |
| tailsitter | 4 | 0.79 / 16.5 / 992 | 0.84 / 33.3 / 990 | 1.15 / 42.2 / 989 |
| tailsitter | 6.5 | 0.85 / 36.3 / 912 | 1.42 / 42.3 / 909 | 2.64 / 47.9 / 908 |
| tailsitter | 8 | 9.51 / 43.1 / 886 | 11.55 / 46.4 / 884 | 13.46 / 49.8 / 890 |
| tailsitter | 10 | 44.50 / 52.1 / 932 | 34.48 / 53.0 / 950 | 37.82 / 55.2 / 955 |
| tailsitter | 12 | 81.70 / 53.4 / 996 | 31.84 / 54.5 / 1070 | 125.94 / 53.5 / 1011 |

**G9 max wind for < 2 m hold (≥ 2/3 of seeds from every direction)**

| gust | hold measure | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|---|
| 0 m/s | controller | 8 m/s | 10 m/s | 6.5 m/s |
| 0 m/s | true | 8 m/s | 10 m/s | 6.5 m/s |
| 3.5 m/s | controller | 8 m/s | 8 m/s | 6.5 m/s |
| 3.5 m/s | true | 8 m/s | 8 m/s | 6.5 m/s |
| 6 m/s | controller | 6.5 m/s | 8 m/s | 4 m/s |
| 6 m/s | true | 6.5 m/s | 8 m/s | 4 m/s |

## G10 — Turbulence intensity

**Question.** How does turbulence intensity at the operations wind affect transition-mission success and altitude keeping?

**Method.** transition-test at 6.5 m/s mean wind from 0° and 90° with Dryden turbulence none / light / moderate / severe (MIL-HDBK-1797 W20 = 15 / 30 / 45 kt), seeds 0/5/9; D-G1 scoring (validate.js mission criteria AND no operational-limit violation)

Result status of the flown runs: tilt-2p2 pass 4, domain 20 (DOMAIN-only 12); quadplane pass 4, domain 20 (DOMAIN-only 13); tailsitter pass 6, fail 10, domain 8 (DOMAIN-only 1).

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | 5/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| turbulence none: worst transition altitude loss | transition altitude loss (m) ↓ | 0.29 [0.00–0.56] (2 DOMAIN-flagged) | 0.10 [0.00–0.36] (2 DOMAIN-flagged) | 0.67 [0.00–2.46] | tie (quadplane, tilt-2p2, tailsitter) | 0.10 vs 0.29 (66 % better; spreads [0.00, 0.36] vs [0.00, 0.56] overlap) | 6/6/6 |
| turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | 1/6 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap)); as failures → tie (tailsitter, tilt-2p2, quadplane) (17 % vs 0 % (95 % CI [3 %, 56 %] vs [0 %, 39 %], overlap)) | 6/6/6 |
| turbulence light: worst transition altitude loss | transition altitude loss (m) ↓ | 0.37 [0.13–0.70] (6 DOMAIN-flagged) | 0.21 [0.11–0.58] (6 DOMAIN-flagged) | 1.52 [0.56–2.14] | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2, tailsitter) (0.21 vs 0.37 (44 % better; spreads [0.11, 0.58] vs [0.13, 0.70] overlap)); as failures → tailsitter (only tailsitter-quad has samples) | 6/6/6 |
| turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 4/6 (0 if DOMAIN-only fail) | 5/6 (0 if DOMAIN-only fail) | 1/6 (0 if DOMAIN-only fail) | tie (quadplane, tilt-2p2, tailsitter) | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) | 6/6/6 |
| turbulence moderate: worst transition altitude loss | transition altitude loss (m) ↓ | 0.57 [0.13–1.15] (6 DOMAIN-flagged) | 0.42 [0.19–0.77] (6 DOMAIN-flagged) | 8.89 [0.73–25.16] (3 DOMAIN-flagged) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2, tailsitter) (0.42 vs 0.57 (26 % better; spreads [0.19, 0.77] vs [0.13, 1.15] overlap)); as failures → tailsitter (only tailsitter-quad has samples) | 6/6/6 |
| turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 0/6 | 0/6 | 0/6 | tie (tilt-2p2, quadplane, tailsitter) | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) | 6/6/6 |
| turbulence severe: worst transition altitude loss | transition altitude loss (m) ↓ | 0.70 [0.11–1.57] (6 DOMAIN-flagged) | 1.40 [0.00–7.24] (6 DOMAIN-flagged) | 8.23 [0.86–20.90] (5 DOMAIN-flagged) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane, tailsitter) (0.70 vs 1.40 (50 % better; spreads [0.11, 1.57] vs [0.00, 7.24] overlap)); as failures → tailsitter (only tailsitter-quad has samples) | 6/6/6 |

**G10 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| turbulence none, 2 dir × 3 seeds | pass 4, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/6 (50-rev 1, inst 2); max 2.01 Ws avg / 2.02 inst / 0.15 core; min x̄ -2.98 | pass 4, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/6 (50-rev 1, inst 2); max 1.65 Ws avg / 1.73 inst / 0.13 core; min x̄ -1.31 | pass 5, fail 1; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.00 Ws avg / 0.00 inst / 0.00 core; min x̄ -0.06 |
| turbulence light, 2 dir × 3 seeds | domain 6 (DOMAIN-only 6); limits: none; domain: rotor-vrs 6; VRS gate 6/6 (50-rev 6, inst 6); max 4.79 Ws avg / 5.00 inst / 0.74 core; min x̄ -2.21 | domain 6 (DOMAIN-only 6); limits: none; domain: rotor-vrs 6; VRS gate 6/6 (50-rev 6, inst 6); max 6.03 Ws avg / 6.35 inst / 0.87 core; min x̄ -1.42 | pass 1, fail 5; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.49 Ws avg / 0.93 inst / 0.00 core; min x̄ -0.61 |
| turbulence moderate, 2 dir × 3 seeds | domain 6 (DOMAIN-only 4); limits: load 2; domain: rotor-vrs 6; VRS gate 6/6 (50-rev 6, inst 6); max 9.82 Ws avg / 9.87 inst / 2.81 core; min x̄ -2.66 | domain 6 (DOMAIN-only 5); limits: load 1; domain: rotor-vrs 6; VRS gate 6/6 (50-rev 6, inst 6); max 10.45 Ws avg / 10.14 inst / 3.10 core; min x̄ -2.50 | fail 3, domain 3 (DOMAIN-only 1); limits: load 3; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 4); max 4.96 Ws avg / 6.06 inst / 0.81 core; min x̄ -1.22 |
| turbulence severe, 2 dir × 3 seeds | domain 6; limits: load 6; domain: rotor-vrs 6; VRS gate 6/6 (50-rev 6, inst 6); max 7.35 Ws avg / 8.08 inst / 3.75 core; min x̄ -2.75 | domain 6; limits: load 6; domain: rotor-vrs 6; VRS gate 6/6 (50-rev 6, inst 6); max 11.54 Ws avg / 11.91 inst / 5.27 core; min x̄ -2.74 | fail 1, domain 5; limits: load 4; domain: rotor-vrs 4, rotor-neg-thrust 1; VRS gate 4/6 (50-rev 4, inst 4); max 35.79 Ws avg / 40.41 inst / 4.21 core; min x̄ -1.86 |

**G10 metrics by turbulence level (means; worst in brackets)**

| design | level | passes | alt loss m | td speed m/s | max load g | quad-chutes | failures |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | none | 6/6 | 0.29 [0.56] | 0.56 [0.65] | 2.07 | 0 | rotor-vrs |
| tilt-2p2 | light | 6/6 | 0.37 [0.70] | 0.61 [0.84] | 2.31 | 0 | rotor-vrs |
| tilt-2p2 | moderate | 4/6 | 0.57 [1.15] | 0.65 [1.23] | 3.48 | 1 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, transitions |
| tilt-2p2 | severe | 0/6 | 0.70 [1.57] | 1.00 [2.41] | 4.09 | 2 | touchdown, touchdown-tilt, load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs, speed-margin |
| quadplane | none | 6/6 | 0.10 [0.36] | 0.55 [0.60] | 1.50 | 0 | rotor-vrs |
| quadplane | light | 6/6 | 0.21 [0.58] | 0.54 [0.65] | 1.82 | 0 | rotor-vrs |
| quadplane | moderate | 5/6 | 0.42 [0.77] | 0.66 [0.88] | 2.75 | 1 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| quadplane | severe | 0/6 | 1.40 [7.24] | 1.08 [1.64] | 3.04 | 3 | load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs, touchdown-tilt, front-balloon, touchdown, speed-margin |
| tailsitter | none | 5/6 | 0.67 [2.46] | 0.59 [0.62] | 1.84 | 0 | back-stall |
| tailsitter | light | 1/6 | 1.52 [2.14] | 0.66 [0.82] | 2.10 | 0 | back-stall, back-balloon |
| tailsitter | moderate | 1/6 | 8.89 [25.16] | 0.70 [0.96] | 3.31 | 3 | load, back-alt-loss, back-balloon, rotor-vrs, back-stall, speed-margin, transitions, finished, touchdown, touchdown-tilt |
| tailsitter | severe | 0/6 | 8.23 [20.90] | 1.02 [1.47] | 3.71 | 3 | load, back-alt-loss, back-balloon, back-stall, rotor-vrs, touchdown-tilt, finished, touchdown, transitions, speed-margin, rotor-neg-thrust |

## G11 — Model mismatch and sensor quality

**Question.** Does each design still fly when the real aircraft differs from the controller's model, or with worse sensors?

**Method.** plant perturbations of validate.js's mismatch cases (controller keeps the nominal model; realistic sensors) and sensor profiles ideal / realistic / degraded on the nominal plant; each calm (60 s cruise, steady-flight limit-cycle checks as validate.js) and 6.5 m/s from 90° (30 s cruise); seeds 0/5/9 (ideal sensors in calm air are deterministic: one run). campaign-3 JOINT DRAWS: 12 paired Latin-hypercube draws of every flight-acting entry of the uncertainty registry (src/analysis/uncertainty.js: drag, airfoil / wing, rotor and propeller, motor, ESC, avionics power, mass, CG and battery entries; the eval-stage entries are not flown), the SAME draw (u row) for every design (shared parameters take the same value, component parameters the same value wherever that component is used), flown as the plant while the controller keeps the nominal model (IMU at the nominal CG); draw i uses seed i in every design (common random numbers); calm (60 s cruise, steady checks) and 6.5 m/s from 90°

Result status of the flown runs: tilt-2p2 pass 37, domain 39 (DOMAIN-only 38); quadplane pass 36, fail 2, domain 38 (DOMAIN-only 37); tailsitter pass 36, fail 39, domain 1.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 5/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 2/6 | tie (quadplane, tilt-2p2, tailsitter) | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) | 6/6/6 |
| plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 2/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 35/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | 16/36 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2) (100 % vs 97 % (95 % CI [90 %, 100 %] vs [86 %, 100 %], overlap)); as failures → tie (tilt-2p2, quadplane, tailsitter) (50 % vs 50 % (95 % CI [34 %, 66 %] vs [34 %, 66 %], overlap)) | 36/36/36 |
| sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 4/4 (1 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | 2/4 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) | 4/4/4 |
| sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | 3/6 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) | 6/6/6 |
| sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 6/6 (3 if DOMAIN-only fail) | 4/6 (1 if DOMAIN-only fail) | 1/6 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 67 % (95 % CI [61 %, 100 %] vs [30 %, 90 %], overlap)); as failures → tie (tilt-2p2, quadplane, tailsitter) (50 % vs 17 % (95 % CI [19 %, 81 %] vs [3 %, 56 %], overlap)) | 6/6/6 |
| joint registry draws (12 paired LHS draws), calm | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 12/12 | 12/12 | 12/12 | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) | 12/12/12 |
| joint registry draws (12 paired LHS draws), 6.5 m/s cross (90°) | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 12/12 (0 if DOMAIN-only fail) | 11/12 (0 if DOMAIN-only fail) | 2/12 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 92 % (95 % CI [76 %, 100 %] vs [65 %, 99 %], overlap)); as failures → tie (tailsitter, tilt-2p2, quadplane) (17 % vs 0 % (95 % CI [5 %, 45 %] vs [0 %, 24 %], overlap)) | 12/12/12 |
| joint registry draws, calm + crosswind pooled | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 24/24 (12 if DOMAIN-only fail) | 23/24 (12 if DOMAIN-only fail) | 14/24 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane) (100 % vs 96 % (95 % CI [86 %, 100 %] vs [80 %, 99 %], overlap)); as failures → tie (tailsitter, tilt-2p2, quadplane) (58 % vs 50 % (95 % CI [39 %, 76 %] vs [31 %, 69 %], overlap)) | 24/24/24 |

**G11 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| plant mass+15% (calm + w90) | pass 3, domain 3 (DOMAIN-only 2); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 2.30 Ws avg / 2.43 inst / 0.32 core; min x̄ -2.98 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.15 Ws avg / 3.32 inst / 0.07 core; min x̄ -1.27 | pass 2, fail 4; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.24 Ws avg / 0.29 inst / 0.00 core; min x̄ -0.46 |
| plant thrust−8% (calm + w90) | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.23 Ws avg / 3.39 inst / 0.31 core; min x̄ -3.18 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.55 Ws avg / 3.78 inst / 0.09 core; min x̄ -1.32 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.36 Ws avg / 0.39 inst / 0.00 core; min x̄ -0.49 |
| plant CG 3 cm fwd (calm + w90) | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.10 Ws avg / 3.34 inst / 0.32 core; min x̄ -3.03 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.44 Ws avg / 3.60 inst / 0.05 core; min x̄ -1.28 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.15 Ws avg / 0.24 inst / 0.00 core; min x̄ -0.48 |
| plant CG 3 cm aft (calm + w90) | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.19 Ws avg / 3.51 inst / 0.30 core; min x̄ -3.06 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.54 Ws avg / 3.79 inst / 0.07 core; min x̄ -1.28 | pass 2, fail 4; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.21 Ws avg / 0.28 inst / 0.00 core; min x̄ -0.48 |
| plant inertia+20% (calm + w90) | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.08 Ws avg / 3.30 inst / 0.31 core; min x̄ -3.05 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.35 Ws avg / 3.54 inst / 0.04 core; min x̄ -1.27 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.33 Ws avg / 0.36 inst / 0.00 core; min x̄ -0.48 |
| plant inertia−20% (calm + w90) | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.11 Ws avg / 3.30 inst / 0.31 core; min x̄ -3.06 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.41 Ws avg / 3.62 inst / 0.04 core; min x̄ -1.25 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.21 Ws avg / 0.25 inst / 0.00 core; min x̄ -0.48 |
| all plant perturbations pooled | pass 18, domain 18 (DOMAIN-only 17); limits: none; domain: rotor-vrs 18; VRS gate 18/36 (50-rev 18, inst 18); max 3.23 Ws avg / 3.51 inst / 0.32 core; min x̄ -3.18 | pass 18, domain 18 (DOMAIN-only 18); limits: none; domain: rotor-vrs 18; VRS gate 18/36 (50-rev 18, inst 18); max 3.55 Ws avg / 3.79 inst / 0.09 core; min x̄ -1.32 | pass 16, fail 20; limits: none; domain: none; VRS gate 0/36 (50-rev 0, inst 0); max 0.36 Ws avg / 0.39 inst / 0.00 core; min x̄ -0.49 |
| sensors ideal (calm + w90) | pass 1, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/4 (50-rev 3, inst 3); max 3.79 Ws avg / 3.87 inst / 0.29 core; min x̄ -3.05 | pass 2, domain 2 (DOMAIN-only 2); limits: none; domain: rotor-vrs 2; VRS gate 2/4 (50-rev 2, inst 3); max 4.12 Ws avg / 4.22 inst / 0.04 core; min x̄ -1.29 | pass 2, fail 2; limits: none; domain: none; VRS gate 0/4 (50-rev 0, inst 0); max 0.08 Ws avg / 0.30 inst / 0.00 core; min x̄ -0.50 |
| sensors realistic (calm + w90) | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.13 Ws avg / 3.30 inst / 0.31 core; min x̄ -3.06 | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.36 Ws avg / 3.58 inst / 0.04 core; min x̄ -1.26 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.23 Ws avg / 0.32 inst / 0.00 core; min x̄ -0.48 |
| sensors degraded (calm + w90) | pass 3, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 4); max 3.78 Ws avg / 3.74 inst / 0.42 core; min x̄ -3.03 | pass 1, fail 2, domain 3 (DOMAIN-only 3); limits: none; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.29 Ws avg / 3.41 inst / 0.10 core; min x̄ -1.26 | pass 1, fail 4, domain 1; limits: load 1; domain: rotor-vrs 1; VRS gate 1/6 (50-rev 1, inst 1); max 2.20 Ws avg / 2.21 inst / 0.00 core; min x̄ -0.48 |
| joint registry draws (12 paired LHS draws), calm | pass 12; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.88 Ws avg / 0.90 inst / 0.32 core; min x̄ -3.13 | pass 12; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.67 Ws avg / 0.69 inst / 0.09 core; min x̄ -1.31 | pass 12; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.44 Ws avg / 0.50 inst / 0.00 core; min x̄ -0.31 |
| joint registry draws (12 paired LHS draws), 6.5 m/s cross (90°) | domain 12 (DOMAIN-only 12); limits: none; domain: rotor-vrs 12; VRS gate 12/12 (50-rev 12, inst 12); max 6.74 Ws avg / 6.53 inst / 0.61 core; min x̄ -2.86 | domain 12 (DOMAIN-only 11); limits: none; domain: rotor-vrs 12; VRS gate 12/12 (50-rev 12, inst 12); max 5.73 Ws avg / 5.82 inst / 0.94 core; min x̄ -2.61 | pass 2, fail 10; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.33 Ws avg / 0.61 inst / 0.00 core; min x̄ -0.53 |
| joint registry draws, calm + crosswind pooled | pass 12, domain 12 (DOMAIN-only 12); limits: none; domain: rotor-vrs 12; VRS gate 12/24 (50-rev 12, inst 12); max 6.74 Ws avg / 6.53 inst / 0.61 core; min x̄ -3.13 | pass 12, domain 12 (DOMAIN-only 11); limits: none; domain: rotor-vrs 12; VRS gate 12/24 (50-rev 12, inst 12); max 5.73 Ws avg / 5.82 inst / 0.94 core; min x̄ -2.61 | pass 14, fail 10; limits: none; domain: none; VRS gate 0/24 (50-rev 0, inst 0); max 0.44 Ws avg / 0.61 inst / 0.00 core; min x̄ -0.53 |

**G11 joint registry draws: paired outcome per draw (D-G1; plant mass Δ % / CG shift cm in brackets)**

| draw | environment | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|---|
| 0 | calm | pass (3.7 % / 0.1 cm) | pass (5.4 % / -0.2 cm) | pass (0.8 % / -0.7 cm) |
| 0 | 6.5 m/s cross (90°) | pass (3.7 % / 0.1 cm) | fail: back-alt-loss, speed-margin, transitions (5.4 % / -0.2 cm) | fail: back-balloon (0.8 % / -0.7 cm) |
| 1 | calm | pass (-1.9 % / -0.7 cm) | pass (-1.0 % / 1.2 cm) | pass (-1.4 % / 1.0 cm) |
| 1 | 6.5 m/s cross (90°) | pass (-1.9 % / -0.7 cm) | pass (-1.0 % / 1.2 cm) | fail: back-stall (-1.4 % / 1.0 cm) |
| 2 | calm | pass (1.8 % / -1.6 cm) | pass (5.6 % / -1.1 cm) | pass (4.4 % / 0.7 cm) |
| 2 | 6.5 m/s cross (90°) | pass (1.8 % / -1.6 cm) | pass (5.6 % / -1.1 cm) | fail: back-stall (4.4 % / 0.7 cm) |
| 3 | calm | pass (-0.6 % / -0.4 cm) | pass (-2.4 % / -1.0 cm) | pass (0.8 % / 0.2 cm) |
| 3 | 6.5 m/s cross (90°) | pass (-0.6 % / -0.4 cm) | pass (-2.4 % / -1.0 cm) | fail: back-balloon, back-stall (0.8 % / 0.2 cm) |
| 4 | calm | pass (-1.2 % / -0.0 cm) | pass (-5.0 % / 0.2 cm) | pass (-3.9 % / -0.7 cm) |
| 4 | 6.5 m/s cross (90°) | pass (-1.2 % / -0.0 cm) | pass (-5.0 % / 0.2 cm) | pass (-3.9 % / -0.7 cm) |
| 5 | calm | pass (-4.1 % / 0.7 cm) | pass (-0.4 % / 1.1 cm) | pass (-0.7 % / -0.2 cm) |
| 5 | 6.5 m/s cross (90°) | pass (-4.1 % / 0.7 cm) | pass (-0.4 % / 1.1 cm) | fail: back-stall (-0.7 % / -0.2 cm) |
| 6 | calm | pass (3.8 % / 1.1 cm) | pass (6.1 % / -0.7 cm) | pass (3.0 % / -0.8 cm) |
| 6 | 6.5 m/s cross (90°) | pass (3.8 % / 1.1 cm) | pass (6.1 % / -0.7 cm) | fail: back-stall (3.0 % / -0.8 cm) |
| 7 | calm | pass (-0.2 % / 0.3 cm) | pass (-2.1 % / 0.2 cm) | pass (-2.3 % / -1.0 cm) |
| 7 | 6.5 m/s cross (90°) | pass (-0.2 % / 0.3 cm) | pass (-2.1 % / 0.2 cm) | fail: back-balloon (-2.3 % / -1.0 cm) |
| 8 | calm | pass (-2.4 % / 0.6 cm) | pass (-1.3 % / 0.1 cm) | pass (2.1 % / -0.0 cm) |
| 8 | 6.5 m/s cross (90°) | pass (-2.4 % / 0.6 cm) | pass (-1.3 % / 0.1 cm) | fail: back-alt-loss (2.1 % / -0.0 cm) |
| 9 | calm | pass (-3.4 % / 2.0 cm) | pass (-5.4 % / 0.9 cm) | pass (-3.2 % / 0.5 cm) |
| 9 | 6.5 m/s cross (90°) | pass (-3.4 % / 2.0 cm) | pass (-5.4 % / 0.9 cm) | pass (-3.2 % / 0.5 cm) |
| 10 | calm | pass (2.4 % / -1.1 cm) | pass (1.2 % / -0.9 cm) | pass (1.9 % / 0.7 cm) |
| 10 | 6.5 m/s cross (90°) | pass (2.4 % / -1.1 cm) | pass (1.2 % / -0.9 cm) | fail: back-balloon, back-stall (1.9 % / 0.7 cm) |
| 11 | calm | pass (0.3 % / -0.4 cm) | pass (-1.6 % / 0.4 cm) | pass (-2.1 % / 0.4 cm) |
| 11 | 6.5 m/s cross (90°) | pass (0.3 % / -0.4 cm) | pass (-1.6 % / 0.4 cm) | fail: back-alt-loss, back-balloon, back-stall (-2.1 % / 0.4 cm) |

Each draw perturbs every flight-acting registry entry at once (uncertainty.js makePlan without the eval-stage entries; Latin hypercube, lhsSeed 3101); the controller keeps the nominal model. A draw that one design passes and another fails is a paired difference of the design (same parameter draw, same seed).

**G11 passes and failing checks**

| case | environment | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|---|
| mass+15% | calm | 3/3 | 3/3 | 2/3 (back-stall) |
| mass+15% | 6.5 m/s cross (90°) | 2/3 (back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-balloon, back-alt-loss, back-stall, speed-margin, transitions) |
| thrust−8% | calm | 3/3 | 3/3 | 3/3 |
| thrust−8% | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-alt-loss, back-balloon, back-stall) |
| CG 3 cm fwd | calm | 3/3 | 3/3 | 3/3 |
| CG 3 cm fwd | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-stall) |
| CG 3 cm aft | calm | 3/3 | 3/3 | 2/3 (back-stall) |
| CG 3 cm aft | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-balloon, back-alt-loss, back-stall, transitions) |
| inertia+20% | calm | 3/3 | 3/3 | 3/3 |
| inertia+20% | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-balloon, back-alt-loss, back-stall, transitions) |
| inertia−20% | calm | 3/3 | 3/3 | 3/3 |
| inertia−20% | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-balloon, back-stall, back-alt-loss, transitions) |
| sensors ideal | calm | 1/1 | 1/1 | 1/1 |
| sensors ideal | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 1/3 (back-stall) |
| sensors realistic | calm | 3/3 | 3/3 | 3/3 |
| sensors realistic | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-alt-loss, back-balloon, back-stall, transitions) |
| sensors degraded | calm | 3/3 | 1/3 (hover-power-std) | 1/3 (load, rotor-vrs, hover-power-std) |
| sensors degraded | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 0/3 (back-alt-loss, back-balloon, back-stall) |
| joint draws | calm | 12/12 | 12/12 | 12/12 |
| joint draws | 6.5 m/s cross (90°) | 12/12 (rotor-vrs) | 11/12 (back-alt-loss, speed-margin, transitions, rotor-vrs) | 2/12 (back-balloon, back-stall, back-alt-loss) |

## G12 — Single rotor failure

**Question.** What happens when one motor fails (or one prop loses half its blade area) in each flight phase? NOTE: no design has fault detection or fault-tolerant control; this measures the inherent tolerance of airframe + INDI/WLS allocation + quad-chute logic.

**Method.** transition-test (10 s hover so the hover fault fires 5 s into it, 30 s cruise) with a plant-only fault (src/sim/faults.js) on EVERY rotor in turn (each distinct role / side / position), at hover +5 s, front transition +2 s, cruise +10 s, back transition +2 s; 50 % blade-area degradation at hover and cruise; calm and 6.5 m/s from 90°; seeds 0/5; outcome: safe landing (landed — mission end or quad-chute landing — with touchdown ≤ 1.5 m/s and upright ≤ 15°), hard landing (landed upright faster), loss of aircraft (crash, tip-over or not landed). campaign-3: the audited cruise policy is in effect (control.fwDiffThrust 'auto': control surfaces first, differential thrust of a running mirror pair only as the stage-2 effector when the surfaces saturate); D-G1: success = safe landing AND no operational-limit violation AND no numerical / solver failure (DOMAIN-only both ways); the outcome classes alone are reported next to it

Result status of the flown runs: tilt-2p2 pass 16, fail 44, domain 36 (DOMAIN-only 14); quadplane pass 23, fail 56, domain 41 (DOMAIN-only 19); tailsitter pass 20, fail 76.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) ↑ | 1/16 | 4/20 (2 if DOMAIN-only fail) | 0/16 | tie (quadplane, tilt-2p2, tailsitter) | 20 % vs 6 % (95 % CI [8 %, 42 %] vs [1 %, 28 %], overlap) | 16/20/16 |
| fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) ↑ | 4/16 (0 if DOMAIN-only fail) | 4/20 (2 if DOMAIN-only fail) | 0/16 | tie (tilt-2p2, quadplane, tailsitter) | 25 % vs 20 % (95 % CI [10 %, 49 %] vs [8 %, 42 %], overlap) | 16/20/16 |
| fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) ↑ | 4/16 (3 if DOMAIN-only fail) | 4/20 (3 if DOMAIN-only fail) | 0/16 | tie (tilt-2p2, quadplane, tailsitter) | 25 % vs 20 % (95 % CI [10 %, 49 %] vs [8 %, 42 %], overlap) | 16/20/16 |
| fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) ↑ | 5/16 (0 if DOMAIN-only fail) | 4/20 (2 if DOMAIN-only fail) | 0/16 | tie (tilt-2p2, quadplane, tailsitter) | 31 % vs 20 % (95 % CI [14 %, 56 %] vs [8 %, 42 %], overlap) | 16/20/16 |
| degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) ↑ | 14/16 (8 if DOMAIN-only fail) | 19/20 (11 if DOMAIN-only fail) | 16/16 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tailsitter, quadplane, tilt-2p2) (100 % vs 95 % (95 % CI [81 %, 100 %] vs [76 %, 99 %], overlap)); as failures → tailsitter (100 % vs 55 % (95 % CI [81 %, 100 %] vs [34 %, 74 %], disjoint)) | 16/20/16 |
| degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) ↑ | 16/16 (8 if DOMAIN-only fail) | 20/20 (10 if DOMAIN-only fail) | 16/16 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2, tailsitter) (100 % vs 100 % (95 % CI [84 %, 100 %] vs [81 %, 100 %], overlap)); as failures → tailsitter (100 % vs 50 % (95 % CI [81 %, 100 %] vs [30 %, 70 %], disjoint)) | 16/20/16 |
| motor failure, all phases pooled | safe-landing rate (D-G1) ↑ | 14/64 (4 if DOMAIN-only fail) | 16/80 (9 if DOMAIN-only fail) | 0/64 | tie (tilt-2p2, quadplane) | 22 % vs 20 % (95 % CI [14 %, 33 %] vs [13 %, 30 %], overlap) | 64/80/64 |

**G12 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| fail hover: every rotor × 2 env × 2 seeds | fail 11, domain 5; limits: load 1; domain: rotor-vrs 5; VRS gate 5/16 (50-rev 5, inst 7); max 2.82 Ws avg / 2.88 inst / 2.57 core; min x̄ -3.43 | fail 15, domain 5; limits: load 1; domain: rotor-vrs 5; VRS gate 5/20 (50-rev 4, inst 5); max 3.09 Ws avg / 3.14 inst / 2.22 core; min x̄ -2.65 | fail 16; limits: load 3; domain: none; VRS gate 0/16 (50-rev 0, inst 0); max 0.23 Ws avg / 0.44 inst / 0.15 core; min x̄ -1.98 |
| fail front: every rotor × 2 env × 2 seeds | fail 12, domain 4; limits: none; domain: rotor-vrs 4; VRS gate 4/16 (50-rev 3, inst 4); max 2.09 Ws avg / 1.85 inst / 0.45 core; min x̄ -3.18 | fail 14, domain 6; limits: load 1; domain: rotor-vrs 6; VRS gate 6/20 (50-rev 6, inst 7); max 3.06 Ws avg / 3.37 inst / 2.04 core; min x̄ -3.48 | fail 16; limits: none; domain: none; VRS gate 0/16 (50-rev 0, inst 0); max 0.76 Ws avg / 0.83 inst / 0.73 core; min x̄ -2.15 |
| fail cruise: every rotor × 2 env × 2 seeds | fail 13, domain 3; limits: none; domain: rotor-vrs 3; VRS gate 3/16 (50-rev 1, inst 5); max 1.49 Ws avg / 1.58 inst / 1.40 core; min x̄ -3.32 | fail 15, domain 5; limits: none; domain: rotor-vrs 5; VRS gate 5/20 (50-rev 4, inst 6); max 2.81 Ws avg / 2.91 inst / 2.05 core; min x̄ -3.42 | fail 16; limits: none; domain: none; VRS gate 0/16 (50-rev 0, inst 0); max 0.71 Ws avg / 0.81 inst / 0.62 core; min x̄ -2.11 |
| fail back: every rotor × 2 env × 2 seeds | fail 8, domain 8; limits: none; domain: rotor-vrs 8; VRS gate 8/16 (50-rev 7, inst 8); max 2.16 Ws avg / 2.55 inst / 1.76 core; min x̄ -3.43 | pass 2, fail 12, domain 6 (DOMAIN-only 2); limits: none; domain: rotor-vrs 6; VRS gate 6/20 (50-rev 5, inst 6); max 4.74 Ws avg / 4.57 inst / 1.14 core; min x̄ -2.86 | fail 16; limits: none; domain: none; VRS gate 0/16 (50-rev 0, inst 0); max 0.36 Ws avg / 0.39 inst / 0.19 core; min x̄ -2.03 |
| degrade 50% hover: every rotor × 2 env × 2 seeds | pass 8, domain 8 (DOMAIN-only 6); limits: load 2; domain: rotor-vrs 8; VRS gate 8/16 (50-rev 8, inst 8); max 5.21 Ws avg / 5.12 inst / 0.64 core; min x̄ -4.11 | pass 11, domain 9 (DOMAIN-only 7); limits: load 1; domain: rotor-vrs 9; VRS gate 9/20 (50-rev 9, inst 10); max 7.05 Ws avg / 7.20 inst / 0.56 core; min x̄ -1.72 | pass 10, fail 6; limits: none; domain: none; VRS gate 0/16 (50-rev 0, inst 0); max 0.61 Ws avg / 0.61 inst / 0.00 core; min x̄ -0.48 |
| degrade 50% cruise: every rotor × 2 env × 2 seeds | pass 8, domain 8 (DOMAIN-only 8); limits: none; domain: rotor-vrs 8; VRS gate 8/16 (50-rev 8, inst 8); max 5.15 Ws avg / 5.08 inst / 0.64 core; min x̄ -4.11 | pass 10, domain 10 (DOMAIN-only 10); limits: none; domain: rotor-vrs 10; VRS gate 10/20 (50-rev 10, inst 10); max 4.81 Ws avg / 4.65 inst / 0.59 core; min x̄ -1.81 | pass 10, fail 6; limits: none; domain: none; VRS gate 0/16 (50-rev 0, inst 0); max 0.61 Ws avg / 0.63 inst / 0.00 core; min x̄ -0.48 |
| motor failure, all phases pooled | fail 44, domain 20; limits: load 1; domain: rotor-vrs 20; VRS gate 20/64 (50-rev 16, inst 24); max 2.82 Ws avg / 2.88 inst / 2.57 core; min x̄ -3.43 | pass 2, fail 56, domain 22 (DOMAIN-only 2); limits: load 2; domain: rotor-vrs 22; VRS gate 22/80 (50-rev 19, inst 24); max 4.74 Ws avg / 4.57 inst / 2.22 core; min x̄ -3.48 | fail 64; limits: load 3; domain: none; VRS gate 0/64 (50-rev 0, inst 0); max 0.76 Ws avg / 0.83 inst / 0.73 core; min x̄ -2.15 |

**G12 safe-landing rate: D-G1 (no operational-limit violation) vs outcome class alone (campaign-2 definition)**

| condition | tilt-2p2: D-G1 / outcome only (limit violations) | quadplane: D-G1 / outcome only (limit violations) | tailsitter: D-G1 / outcome only (limit violations) |
|---|---|---|---|
| fail hover | 1/16 / 1/16 | 4/20 / 4/20 | 0/16 / 0/16 |
| fail front | 4/16 / 4/16 | 4/20 / 4/20 | 0/16 / 0/16 |
| fail cruise | 4/16 / 4/16 | 4/20 / 4/20 | 0/16 / 0/16 |
| fail back | 5/16 / 5/16 | 4/20 / 4/20 | 0/16 / 0/16 |
| degrade 50% hover | 14/16 / 16/16 (load ×2) | 19/20 / 20/20 (load ×1) | 16/16 / 16/16 |
| degrade 50% cruise | 16/16 / 16/16 | 20/20 / 20/20 | 16/16 / 16/16 |

**G12 cruise motor failure: continue wing-borne vs convert (fwDiffThrust auto; counts over rotors × environments × seeds)**

| design | rotor role | continued | abort / early conversion | quad-chute | crash in airplane mode | safe landings (D-G1) |
|---|---|---|---|---|---|---|
| tilt-2p2 | tilt | 0 | 5 | 0 | 3 | 4/8 |
| tilt-2p2 | lift | 0 | 0 | 0 | 8 | 0/8 |
| quadplane | lift | 0 | 9 | 0 | 7 | 0/16 |
| quadplane | cruise | 0 | 4 | 0 | 0 | 4/4 |
| tailsitter | liftcruise | 0 | 11 | 0 | 5 | 0/16 |

Classification from the run events: a quad-chute event, any other abort (early back transition), a crash while wing-borne, else the mission continued to its planned back transition. The quadplane pusher is its only cruise thrust: its failure leaves no thrust (authority.js motor-out: not applicable).

**G12 outcomes per rotor (safe / hard / loss)**

| design | rotor | fail hover | fail front | fail cruise | fail back | degrade 50% hover | degrade 50% cruise |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0 tilt-R (tilt right) | 0/0/4 | 3/0/1 | 2/0/2 | 2/0/2 | 4/0/0 | 4/0/0 |
| tilt-2p2 | 1 tilt-L (tilt left) | 1/0/3 | 1/0/3 | 2/0/2 | 3/0/1 | 4/0/0 | 4/0/0 |
| tilt-2p2 | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tilt-2p2 | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| quadplane | 0 liftFront-R (lift right) | 0/0/4 | 0/2/2 | 0/1/3 | 0/1/3 | 4/0/0 | 4/0/0 |
| quadplane | 1 liftFront-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| quadplane | 2 liftRear-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| quadplane | 3 liftRear-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| quadplane | 4 cruise-C (cruise center) | 4/0/0 | 4/0/0 | 4/0/0 | 4/0/0 | 4/0/0 | 4/0/0 |
| tailsitter | 0 upper-R (liftcruise right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailsitter | 1 upper-L (liftcruise left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailsitter | 2 lower-R (liftcruise right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailsitter | 3 lower-L (liftcruise left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |

**G12 consequences (means over landed runs; crash reasons)**

| design | condition | safe / hard / loss | min height AGL m (mean) | td speed m/s | max attitude deg | quad-chutes | crash reasons |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | fail hover | 1/0/15 | 2.3 | 0.71 | 34 | 9 | ground impact at 12.7 m/s in mode land; ground impact at 13.0 m/s in mode land; ground impact at 10.7 m/s in mode back; ground impact at 7.6 m/s in mode hover; ground impact at 12.8 m/s in mode land; ground impact at 12.9 m/s in mode land; ground impact at 15.8 m/s in mode land; ground impact at 5.6 m/s in mode hover; ground impact at 5.3 m/s in mode hover; ground impact at 12.5 m/s in mode hover; ground impact at 5.4 m/s in mode hover; ground impact at 10.3 m/s in mode hover; ground impact at 8.9 m/s in mode hover |
| tilt-2p2 | fail front | 4/0/12 | 5.0 | 0.69 | 37 | 14 | unplanned ground contact at 3.8 m/s in mode hover; ground impact at 12.5 m/s in mode back; ground impact at 15.1 m/s in mode back; ground impact at 17.6 m/s in mode land; ground impact at 8.3 m/s in mode hover; ground impact at 8.2 m/s in mode hover; ground impact at 13.1 m/s in mode hover; ground impact at 11.1 m/s in mode hover; ground impact at 8.4 m/s in mode hover; ground impact at 10.5 m/s in mode back; ground impact at 11.3 m/s in mode back |
| tilt-2p2 | fail cruise | 4/0/12 | 4.3 | 0.59 | 32 | 5 | ground impact at 9.7 m/s in mode back; ground impact at 13.2 m/s in mode back; ground impact at 12.6 m/s in mode back; ground impact at 14.1 m/s in mode hover; ground impact at 9.0 m/s in mode hover; ground impact at 7.1 m/s in mode hover; ground impact at 6.0 m/s in mode land; ground impact at 10.9 m/s in mode hover; ground impact at 12.5 m/s in mode back; ground impact at 10.3 m/s in mode back |
| tilt-2p2 | fail back | 5/0/11 | 5.7 | 0.60 | 37 | 8 | ground impact at 14.2 m/s in mode hover; ground impact at 9.1 m/s in mode back; ground impact at 14.6 m/s in mode back; ground impact at 8.9 m/s in mode hover; ground impact at 6.2 m/s in mode land; ground impact at 7.2 m/s in mode land; ground impact at 12.0 m/s in mode hover; ground impact at 6.7 m/s in mode land; ground impact at 8.4 m/s in mode hover; ground impact at 12.9 m/s in mode back; ground impact at 11.0 m/s in mode back |
| tilt-2p2 | degrade 50% hover | 16/0/0 | 28.4 | 0.62 | 23 | 0 | — |
| tilt-2p2 | degrade 50% cruise | 16/0/0 | 28.6 | 0.61 | 22 | 0 | — |
| quadplane | fail hover | 4/0/16 | 5.8 | 0.58 | 40 | 9 | ground impact at 15.4 m/s in mode hover; ground impact at 14.6 m/s in mode hover; ground impact at 8.2 m/s in mode hover; ground impact at 11.0 m/s in mode hover; ground impact at 14.5 m/s in mode hover; ground impact at 15.1 m/s in mode hover; ground impact at 13.7 m/s in mode hover; ground impact at 13.6 m/s in mode hover; ground impact at 10.4 m/s in mode hover; ground impact at 10.5 m/s in mode hover; ground impact at 7.2 m/s in mode hover; ground impact at 10.6 m/s in mode hover; ground impact at 12.4 m/s in mode hover; ground impact at 9.9 m/s in mode hover |
| quadplane | fail front | 4/2/14 | 8.2 | 1.61 | 38 | 21 | ground impact at 12.7 m/s in mode land; ground impact at 10.2 m/s in mode land; ground impact at 12.8 m/s in mode hover; ground impact at 14.4 m/s in mode land; ground impact at 11.4 m/s in mode land; ground impact at 14.6 m/s in mode land; ground impact at 9.8 m/s in mode hover; ground impact at 8.8 m/s in mode hover; ground impact at 10.7 m/s in mode land; ground impact at 9.6 m/s in mode land; ground impact at 9.3 m/s in mode hover; ground impact at 11.1 m/s in mode land; ground impact at 9.6 m/s in mode back |
| quadplane | fail cruise | 4/1/15 | 7.7 | 1.57 | 33 | 13 | ground impact at 14.6 m/s in mode land; ground impact at 12.2 m/s in mode land; ground impact at 13.5 m/s in mode hover; ground impact at 14.1 m/s in mode land; ground impact at 9.2 m/s in mode land; ground impact at 12.6 m/s in mode land; ground impact at 9.1 m/s in mode hover; ground impact at 9.3 m/s in mode hover; ground impact at 7.7 m/s in mode land; ground impact at 8.5 m/s in mode hover; ground impact at 10.4 m/s in mode hover; ground impact at 9.0 m/s in mode hover; ground impact at 11.5 m/s in mode land; ground impact at 9.6 m/s in mode back |
| quadplane | fail back | 4/1/15 | 10.1 | 1.56 | 33 | 11 | ground impact at 10.8 m/s in mode land; ground impact at 13.4 m/s in mode land; ground impact at 13.4 m/s in mode hover; ground impact at 12.7 m/s in mode land; ground impact at 9.9 m/s in mode land; ground impact at 12.1 m/s in mode land; ground impact at 9.7 m/s in mode hover; ground impact at 9.3 m/s in mode hover; ground impact at 7.4 m/s in mode land; ground impact at 8.0 m/s in mode hover; ground impact at 10.0 m/s in mode hover; ground impact at 9.9 m/s in mode hover; ground impact at 11.2 m/s in mode land; ground impact at 11.9 m/s in mode land |
| quadplane | degrade 50% hover | 20/0/0 | 29.1 | 0.66 | 23 | 1 | — |
| quadplane | degrade 50% cruise | 20/0/0 | 29.1 | 0.60 | 21 | 0 | — |
| tailsitter | fail hover | 0/0/16 | 0.2 | — | 173 | 0 | ground impact at 20.6 m/s in mode hover; ground impact at 20.3 m/s in mode hover; ground impact at 12.4 m/s in mode hover; ground impact at 15.7 m/s in mode hover; ground impact at 20.4 m/s in mode hover; ground impact at 20.1 m/s in mode hover; ground impact at 14.7 m/s in mode hover; ground impact at 15.6 m/s in mode hover; ground impact at 20.0 m/s in mode hover; ground impact at 17.7 m/s in mode hover; ground impact at 19.8 m/s in mode hover; ground impact at 16.8 m/s in mode hover |
| tailsitter | fail front | 0/0/16 | 0.2 | — | 176 | 16 | ground impact at 14.5 m/s in mode hover; ground impact at 13.7 m/s in mode hover; ground impact at 18.4 m/s in mode hover; ground impact at 15.0 m/s in mode hover; ground impact at 14.9 m/s in mode hover; ground impact at 14.7 m/s in mode hover; ground impact at 12.9 m/s in mode hover; ground impact at 14.0 m/s in mode hover; ground impact at 15.5 m/s in mode hover; ground impact at 20.3 m/s in mode hover; ground impact at 13.8 m/s in mode hover; ground impact at 16.9 m/s in mode hover; ground impact at 16.2 m/s in mode hover |
| tailsitter | fail cruise | 0/0/16 | 0.3 | — | 180 | 12 | ground impact at 14.7 m/s in mode hover; ground impact at 14.9 m/s in mode hover; ground impact at 19.7 m/s in mode hover; ground impact at 18.6 m/s in mode hover; ground impact at 15.1 m/s in mode hover; ground impact at 13.7 m/s in mode hover; ground impact at 15.9 m/s in mode hover; ground impact at 14.4 m/s in mode hover; ground impact at 13.1 m/s in mode hover; ground impact at 13.6 m/s in mode hover; ground impact at 13.0 m/s in mode hover; ground impact at 13.4 m/s in mode hover; ground impact at 13.9 m/s in mode hover; ground impact at 13.3 m/s in mode hover; ground impact at 14.5 m/s in mode hover; ground impact at 16.9 m/s in mode hover |
| tailsitter | fail back | 0/0/16 | 0.4 | — | 179 | 11 | ground impact at 14.3 m/s in mode hover; ground impact at 14.9 m/s in mode hover; ground impact at 19.9 m/s in mode hover; ground impact at 18.4 m/s in mode hover; ground impact at 16.2 m/s in mode hover; ground impact at 16.3 m/s in mode hover; ground impact at 15.7 m/s in mode hover; ground impact at 12.1 m/s in mode hover; ground impact at 12.5 m/s in mode hover; ground impact at 14.2 m/s in mode hover; ground impact at 13.5 m/s in mode hover; ground impact at 12.3 m/s in mode hover; ground impact at 12.7 m/s in mode hover; ground impact at 19.5 m/s in mode hover |
| tailsitter | degrade 50% hover | 16/0/0 | 27.5 | 0.67 | 29 | 3 | — |
| tailsitter | degrade 50% cruise | 16/0/0 | 27.6 | 0.67 | 29 | 0 | — |

**G12 sensitivity (not scored): safe-landing rate if post-touchdown spin-down tip-overs (simulator landed-mode artefact) counted as safe landings**

| condition | tilt-2p2: scored → adjusted (spin-down tip-overs) | quadplane: scored → adjusted (spin-down tip-overs) | tailsitter: scored → adjusted (spin-down tip-overs) |
|---|---|---|---|
| fail hover | 1/16 → 1/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| fail front | 4/16 → 4/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| fail cruise | 4/16 → 4/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| fail back | 5/16 → 5/16 (0) | 4/20 → 4/20 (0) | 0/16 → 0/16 (0) |
| degrade 50% hover | 16/16 → 16/16 (0) | 20/20 → 20/20 (0) | 16/16 → 16/16 (0) |
| degrade 50% cruise | 16/16 → 16/16 (0) | 20/20 → 20/20 (0) | 16/16 → 16/16 (0) |

Spin-down tip-over = crash "inverted near ground" < 3 s after a touchdown whose first contact was soft (≤ 1.5 m/s) and upright (≤ 15°). Re-flown examples with an immediate cut to idle at land detection (PX4 / ArduPilot behaviour) stay upright (max tilt < 1°). The deciding rows above keep the pre-registered outcome classes.

- every fault fired (no run excluded)
- cruise policy in effect (control.fwDiffThrust): tilt-2p2 auto, quadplane auto, tailsitter auto
- Rates weight every rotor equally (a design with more rotors has more failure cases); the quadplane pusher is one of its five rotors.

## G13 — Battery temperature

**Question.** How much does cold-soaking vs pre-warming the pack cost, and how hot does the pack get hovering in heat?

**Method.** trim: coldEnduranceStudy at −10 and 0 °C (pack cold-soaked at ambient vs pre-warmed to +20 °C, lumped thermal model with self-heating; isothermal for reference); constant-power 5-min hover at 40 °C from full charge (lumped thermal model); flown: hover-endurance 300 s at 40 °C calm (energy sensors), peak simulated pack temperature

Result status of the flown runs: tilt-2p2 pass 1; quadplane pass 1; tailsitter pass 1.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs | uncertainty study |
|---|---|---|---|---|---|---|---|---|
| -10 °C, pack cold-soaked (trim) | cruise endurance (min) ↑ | 58.0 | 57.7 | 56.2 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.4 % than quadplane (rule > 3 %) | 1/1/1 | enduranceColdMin; P(rank 1) tilt-2p2 0.36, quadplane 0.38, tailsitter 0.25; 90 % paired tilt-2p2−quadplane [-8.5, 7.3] (inconclusive); tilt-2p2−tailsitter [-7.4, 8.6] (inconclusive) |
| -10 °C, pack pre-warmed +20 °C (trim) | cruise endurance (min) ↑ | 59.8 | 59.6 | 57.9 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.4 % than quadplane (rule > 3 %) | 1/1/1 | enduranceIsoColdMin (proxy: nominal designs); P(rank 1) —; 90 % paired tilt-2p2−quadplane — (no study pair); tilt-2p2−tailsitter — (no study pair) |
| 0 °C, pack cold-soaked (trim) | cruise endurance (min) ↑ | 62.1 | 61.8 | 60.1 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.5 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 0 °C, pack pre-warmed +20 °C (trim) | cruise endurance (min) ↑ | 63.1 | 62.8 | 61.0 | tie (tilt-2p2, quadplane) | tilt-2p2 better by 0.5 % than quadplane (rule > 3 %) | 1/1/1 | enduranceMin (proxy: nominal designs); P(rank 1) tilt-2p2 0.41, quadplane 0.38, tailsitter 0.22; 90 % paired tilt-2p2−quadplane [-7.9, 8.5] (inconclusive); tilt-2p2−tailsitter [-6.0, 10.2] (inconclusive) |
| 5-min hover at 40 °C: pack temperature rise (trim) | pack temperature rise (K) ↓ | +6.1 K (peak 46.1 °C, 1160 W) | +5.5 K (peak 45.5 °C, 1101 W) | +4.7 K (peak 44.7 °C, 1017 W) | tailsitter | tailsitter-quad better by 17.1 % than quadplane (rule > 3 %) | 1/1/1 | no counterpart in the uncertainty study |
| 5-min hover at 40 °C: flown pack temperature rise | pack temperature rise (flown) (K) ↓ | 7.0 | 6.3 | 5.4 | tailsitter | tailsitter-quad better by 16.7 % than quadplane (rule > 3 %) | 1/1/1 | no counterpart in the uncertainty study |

**G13 cold endurance (min) and pack temperature at landing (°C)**

| design | -10 °C soaked | -10 °C pre-warmed | -10 °C isothermal | 0 °C soaked | 0 °C pre-warmed | 0 °C isothermal |
|---|---|---|---|---|---|---|
| tilt-2p2 | 58.0 (land -5 °C) | 59.8 (land -1 °C) | 48.4 | 62.1 (land 4 °C) | 63.1 (land 6 °C) | 59.3 |
| quadplane | 57.7 (land -5 °C) | 59.6 (land -1 °C) | 51.8 | 61.8 (land 4 °C) | 62.8 (land 6 °C) | 59.2 |
| tailsitter | 56.2 (land -4 °C) | 57.9 (land -1 °C) | 51.5 | 60.1 (land 4 °C) | 61.0 (land 7 °C) | 57.7 |

**G13 hot hover (40 °C, 5 min)**

| design | hover W (trim) | trim ΔT K / peak °C | flown peak °C | flown hover W |
|---|---|---|---|---|
| tilt-2p2 | 1160 | 6.1 / 46.1 | 47.0 | 1160 |
| quadplane | 1101 | 5.5 / 45.5 | 46.3 | 1104 |
| tailsitter | 1017 | 4.7 / 44.7 | 45.4 | 1023 |

## G14 — Servo faults

**Question.** What happens when a control-surface or tilt servo jams near its trim position or slows down, in the front transition, in cruise and in the back transition? No design has servo-fault detection: this measures the inherent tolerance of airframe + allocation (control surfaces, differential thrust as the stage-2 effector) + quad-chute logic.

**Method.** transition-test (30 s cruise) with a plant-only servo fault (src/sim/faults.js, audit F28) on EVERY aileron, elevator / elevon / ruddervator, rudder and tilt servo in turn: servo-jam (output frozen at its position when the fault fires: the trim deflection in cruise, the scheduled position in a transition) and servo-slow (slew-rate limit × 0.25), injected 2 s into the front transition, 10 s into the cruise and 2 s into the back transition; calm and 6.5 m/s from 90°; seeds 0/5/9 (common random numbers); D-G1 success = safe landing AND no operational-limit violation; mission completion (D-G1 pass) reported

Result status of the flown runs: tilt-2p2 pass 85, fail 2, domain 129 (DOMAIN-only 120); quadplane pass 69, fail 5, domain 70 (DOMAIN-only 60); tailsitter pass 22, fail 44, domain 6.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| servo jam front: every servo × 2 env × 3 seeds | safe-landing rate (D-G1) ↑ | 33/36 (9 if DOMAIN-only fail) | 23/24 (14 if DOMAIN-only fail) | 10/12 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tilt-2p2, tailsitter) (96 % vs 92 % (95 % CI [80 %, 99 %] vs [78 %, 97 %], overlap)); as failures → tie (tailsitter, quadplane) (83 % vs 58 % (95 % CI [55 %, 95 %] vs [39 %, 76 %], overlap)) | 36/24/12 |
| servo jam cruise: every servo × 2 env × 3 seeds | safe-landing rate (D-G1) ↑ | 36/36 (11 if DOMAIN-only fail) | 21/24 (12 if DOMAIN-only fail) | 8/10 (4 if DOMAIN-only fail) | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 88 % (95 % CI [90 %, 100 %] vs [69 %, 96 %], overlap) | 36/24/10 |
| servo jam back: every servo × 2 env × 3 seeds | safe-landing rate (D-G1) ↑ | 36/36 (12 if DOMAIN-only fail) | 24/24 (12 if DOMAIN-only fail) | 10/10 (8 if DOMAIN-only fail) | tie (tilt-2p2, quadplane, tailsitter) | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [86 %, 100 %], overlap) | 36/24/10 |
| servo slow ×0.25 front: every servo × 2 env × 3 seeds | safe-landing rate (D-G1) ↑ | 35/36 (18 if DOMAIN-only fail) | 24/24 (12 if DOMAIN-only fail) | 12/12 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (quadplane, tailsitter, tilt-2p2) (100 % vs 100 % (95 % CI [86 %, 100 %] vs [76 %, 100 %], overlap)); as failures → tailsitter (100 % vs 50 % (95 % CI [76 %, 100 %] vs [34 %, 66 %], disjoint)) | 36/24/12 |
| servo slow ×0.25 cruise: every servo × 2 env × 3 seeds | safe-landing rate (D-G1) ↑ | 36/36 (18 if DOMAIN-only fail) | 24/24 (12 if DOMAIN-only fail) | 10/10 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane, tailsitter) (100 % vs 100 % (95 % CI [90 %, 100 %] vs [86 %, 100 %], overlap)); as failures → tailsitter (100 % vs 50 % (95 % CI [72 %, 100 %] vs [34 %, 66 %], disjoint)) | 36/24/10 |
| servo slow ×0.25 back: every servo × 2 env × 3 seeds | safe-landing rate (D-G1) ↑ | 36/36 (18 if DOMAIN-only fail) | 24/24 (12 if DOMAIN-only fail) | 10/10 | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane, tailsitter) (100 % vs 100 % (95 % CI [90 %, 100 %] vs [86 %, 100 %], overlap)); as failures → tailsitter (100 % vs 50 % (95 % CI [72 %, 100 %] vs [34 %, 66 %], disjoint)) | 36/24/10 |
| servo faults, all kinds and phases pooled | safe-landing rate (D-G1) ↑ | 212/216 (86 if DOMAIN-only fail) | 140/144 (74 if DOMAIN-only fail) | 60/64 (54 if DOMAIN-only fail) | not established (model domain) | not established (model domain): DOMAIN-only runs as passes → tie (tilt-2p2, quadplane, tailsitter) (98 % vs 97 % (95 % CI [95 %, 99 %] vs [93 %, 99 %], overlap)); as failures → tailsitter (84 % vs 51 % (95 % CI [74 %, 91 %] vs [43 %, 59 %], disjoint)) | 216/144/64 |

**G14 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| servo jam front: every servo × 2 env × 3 seeds | pass 9, fail 1, domain 26 (DOMAIN-only 21); limits: load 3; domain: rotor-vrs 26; VRS gate 26/36 (50-rev 25, inst 27); max 3.53 Ws avg / 3.61 inst / 0.70 core; min x̄ -3.00 | pass 9, fail 5, domain 10 (DOMAIN-only 6); limits: load 1; domain: rotor-vrs 10; VRS gate 10/24 (50-rev 10, inst 11); max 3.92 Ws avg / 3.98 inst / 0.51 core; min x̄ -2.51 | fail 12; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.93 Ws avg / 0.95 inst / 0.00 core; min x̄ -0.71 |
| servo jam cruise: every servo × 2 env × 3 seeds | pass 11, domain 25 (DOMAIN-only 23); limits: none; domain: rotor-vrs 25; VRS gate 25/36 (50-rev 24, inst 25); max 3.81 Ws avg / 3.83 inst / 0.55 core; min x̄ -3.00 | pass 12, domain 12 (DOMAIN-only 8); limits: load 3; domain: rotor-vrs 12; VRS gate 12/24 (50-rev 12, inst 12); max 3.61 Ws avg / 3.71 inst / 0.25 core; min x̄ -1.61 | fail 6, domain 4; limits: load 2; domain: rotor-vrs 4; VRS gate 4/10 (50-rev 4, inst 4); max 2.28 Ws avg / 2.31 inst / 0.00 core; min x̄ -0.48 |
| servo jam back: every servo × 2 env × 3 seeds | pass 11, fail 1, domain 24 (DOMAIN-only 23); limits: none; domain: rotor-vrs 24; VRS gate 24/36 (50-rev 23, inst 25); max 3.69 Ws avg / 3.61 inst / 0.66 core; min x̄ -3.08 | pass 12, domain 12 (DOMAIN-only 10); limits: none; domain: rotor-vrs 12; VRS gate 12/24 (50-rev 12, inst 12); max 3.43 Ws avg / 3.62 inst / 0.10 core; min x̄ -1.41 | pass 3, fail 5, domain 2; limits: none; domain: rotor-vrs 2; VRS gate 2/10 (50-rev 2, inst 2); max 2.28 Ws avg / 2.32 inst / 0.00 core; min x̄ -0.48 |
| servo slow ×0.25 front: every servo × 2 env × 3 seeds | pass 18, domain 18 (DOMAIN-only 17); limits: load 1; domain: rotor-vrs 18; VRS gate 18/36 (50-rev 18, inst 18); max 3.31 Ws avg / 3.55 inst / 0.32 core; min x̄ -3.09 | pass 12, domain 12 (DOMAIN-only 12); limits: none; domain: rotor-vrs 12; VRS gate 12/24 (50-rev 12, inst 12); max 3.36 Ws avg / 3.58 inst / 0.04 core; min x̄ -1.24 | pass 7, fail 5; limits: none; domain: none; VRS gate 0/12 (50-rev 0, inst 0); max 0.42 Ws avg / 0.46 inst / 0.00 core; min x̄ -0.55 |
| servo slow ×0.25 cruise: every servo × 2 env × 3 seeds | pass 18, domain 18 (DOMAIN-only 18); limits: none; domain: rotor-vrs 18; VRS gate 18/36 (50-rev 18, inst 18); max 3.15 Ws avg / 3.36 inst / 0.32 core; min x̄ -3.09 | pass 12, domain 12 (DOMAIN-only 12); limits: none; domain: rotor-vrs 12; VRS gate 12/24 (50-rev 12, inst 12); max 3.36 Ws avg / 3.59 inst / 0.04 core; min x̄ -1.24 | pass 6, fail 4; limits: none; domain: none; VRS gate 0/10 (50-rev 0, inst 0); max 0.42 Ws avg / 0.46 inst / 0.00 core; min x̄ -0.48 |
| servo slow ×0.25 back: every servo × 2 env × 3 seeds | pass 18, domain 18 (DOMAIN-only 18); limits: none; domain: rotor-vrs 18; VRS gate 18/36 (50-rev 18, inst 18); max 3.23 Ws avg / 3.33 inst / 0.32 core; min x̄ -3.09 | pass 12, domain 12 (DOMAIN-only 12); limits: none; domain: rotor-vrs 12; VRS gate 12/24 (50-rev 12, inst 12); max 3.36 Ws avg / 3.59 inst / 0.04 core; min x̄ -1.23 | pass 6, fail 4; limits: none; domain: none; VRS gate 0/10 (50-rev 0, inst 0); max 0.42 Ws avg / 0.46 inst / 0.00 core; min x̄ -0.48 |
| servo faults, all kinds and phases pooled | pass 85, fail 2, domain 129 (DOMAIN-only 120); limits: load 4; domain: rotor-vrs 129; VRS gate 129/216 (50-rev 126, inst 131); max 3.81 Ws avg / 3.83 inst / 0.70 core; min x̄ -3.09 | pass 69, fail 5, domain 70 (DOMAIN-only 60); limits: load 4; domain: rotor-vrs 70; VRS gate 70/144 (50-rev 70, inst 71); max 3.92 Ws avg / 3.98 inst / 0.51 core; min x̄ -2.51 | pass 22, fail 36, domain 6; limits: load 2; domain: rotor-vrs 6; VRS gate 6/64 (50-rev 6, inst 6); max 2.28 Ws avg / 2.32 inst / 0.00 core; min x̄ -0.71 |

**G14 outcomes per servo (safe / hard / loss; D-G1 mission passes in brackets)**

| design | servo | jam front | jam cruise | jam back | slow ×0.25 front | slow ×0.25 cruise | slow ×0.25 back |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | 0 aileron-L (aileron) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| tilt-2p2 | 1 aileron-R (aileron) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| tilt-2p2 | 2 elevator (elevator) | 6/0/0 (0) | 6/0/0 (4) | 6/0/0 (4) | 6/0/0 (5) | 6/0/0 (6) | 6/0/0 (6) |
| tilt-2p2 | 3 rudder (rudder) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| tilt-2p2 | 4 tilt-tilt-R (tilt) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| tilt-2p2 | 5 tilt-tilt-L (tilt) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| quadplane | 0 aileron-L (aileron) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| quadplane | 1 aileron-R (aileron) | 6/0/0 (4) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| quadplane | 2 ruddervator-L (ruddervator) | 6/0/0 (1) | 6/0/0 (3) | 6/0/0 (5) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| quadplane | 3 ruddervator-R (ruddervator) | 6/0/0 (4) | 6/0/0 (5) | 6/0/0 (5) | 6/0/0 (6) | 6/0/0 (6) | 6/0/0 (6) |
| tailsitter | 0 elevon-L (elevon) | 5/0/1 (0) | 4/0/1 (0) | 5/0/0 (2) | 6/0/0 (4) | 5/0/0 (3) | 5/0/0 (3) |
| tailsitter | 1 elevon-R (elevon) | 5/0/1 (0) | 5/0/0 (0) | 5/0/0 (1) | 6/0/0 (3) | 5/0/0 (3) | 5/0/0 (3) |

**G14 consequences per condition (means; crash reasons)**

| design | condition | safe / hard / loss | D-G1 safe | mission passes (D-G1) | max attitude deg | max alt loss m | quad-chutes | limit violations | crash reasons |
|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | jam front | 36/0/0 | 33/36 | 30/36 | 25 | 0.71 | 6 | load | — |
| tilt-2p2 | jam cruise | 36/0/0 | 36/36 | 34/36 | 25 | 0.99 | 2 | — | — |
| tilt-2p2 | jam back | 36/0/0 | 36/36 | 34/36 | 25 | 0.67 | 0 | — | — |
| tilt-2p2 | slow ×0.25 front | 36/0/0 | 35/36 | 35/36 | 25 | 0.59 | 0 | load | — |
| tilt-2p2 | slow ×0.25 cruise | 36/0/0 | 36/36 | 36/36 | 24 | 0.66 | 0 | — | — |
| tilt-2p2 | slow ×0.25 back | 36/0/0 | 36/36 | 36/36 | 24 | 0.65 | 0 | — | — |
| quadplane | jam front | 24/0/0 | 23/24 | 15/24 | 27 | 3.55 | 4 | load | — |
| quadplane | jam cruise | 24/0/0 | 21/24 | 20/24 | 23 | 4.17 | 0 | load | — |
| quadplane | jam back | 24/0/0 | 24/24 | 22/24 | 21 | 0.55 | 0 | — | — |
| quadplane | slow ×0.25 front | 24/0/0 | 24/24 | 24/24 | 22 | 0.47 | 0 | — | — |
| quadplane | slow ×0.25 cruise | 24/0/0 | 24/24 | 24/24 | 21 | 0.48 | 0 | — | — |
| quadplane | slow ×0.25 back | 24/0/0 | 24/24 | 24/24 | 21 | 0.52 | 0 | — | — |
| tailsitter | jam front | 10/0/2 | 10/12 | 0/12 | 57 | 16.82 | 13 | — | ground impact at 16.0 m/s in mode back; ground impact at 15.1 m/s in mode back |
| tailsitter | jam cruise | 9/0/1 | 8/10 | 0/10 | 78 | 0.97 | 10 | load | ground impact at 20.4 m/s in mode hover |
| tailsitter | jam back | 10/0/0 | 10/10 | 3/10 | 39 | 5.11 | 3 | — | — |
| tailsitter | slow ×0.25 front | 12/0/0 | 12/12 | 7/12 | 29 | 6.43 | 2 | — | — |
| tailsitter | slow ×0.25 cruise | 10/0/0 | 10/10 | 6/10 | 22 | 1.68 | 0 | — | — |
| tailsitter | slow ×0.25 back | 10/0/0 | 10/10 | 6/10 | 22 | 1.67 | 0 | — | — |

- fault never fired in 8 run(s), excluded: tailsitter jam cruise servo 0 (elevon-L) w90 seed 0; tailsitter jam back servo 0 (elevon-L) w90 seed 0; tailsitter slow ×0.25 cruise servo 0 (elevon-L) w90 seed 0; tailsitter slow ×0.25 back servo 0 (elevon-L) w90 seed 0; tailsitter jam cruise servo 1 (elevon-R) w90 seed 0; tailsitter jam back servo 1 (elevon-R) w90 seed 0; tailsitter slow ×0.25 cruise servo 1 (elevon-R) w90 seed 0; tailsitter slow ×0.25 back servo 1 (elevon-R) w90 seed 0
- Rates weight every servo equally (tilt-2p2 has 6 servos: 2 ailerons, elevator, rudder, 2 tilt; quadplane 4: 2 ailerons, 2 ruddervators; tailsitter 2 elevons): a design with fewer servos has fewer, individually more critical, failure cases.

## G15 — Model-form sensitivity (not scored)

**Question.** Would a different, defensible model form change a ranking? Dynamic stall, tail downwash lag and the flap-aware stall window switched off, the wind estimator replaced by the privileged truth-lag form (crosswind cells), and the VRS gate window (20 → 50 revolutions, re-scored).

**Method.** reduced G8 grid (calm and 6.5 m/s from 0/90/180°, seeds 0/5/9) and G9 grid (6.5 m/s + 3.5 m/s gust from 0/90/180°, seeds 0/5) re-flown with one model-form switch at a time (params.aero dynamicStall / downwashLag / flapStall = false on the vehicle as built; sensors windEstimator 'truth-lag' only in the 90° crosswind cells); baselines are the identical G8 / G9 runs; VRS-gate window re-scored on every G8 / G9 run without new flights. Reported as sensitivity: no row is scored

Result status of the flown runs: tilt-2p2 pass 24, domain 53 (DOMAIN-only 53); quadplane pass 21, domain 56 (DOMAIN-only 56); tailsitter pass 47, fail 30.

**G15 dynamic stall off: baseline → switched (D-G1 counts; reported, not scored)**

| cells | design | D-G1 successes | energy (completed) / controller hold error (mean) | max alt loss m (mean) | cell-family decision (Wilson rule) |
|---|---|---|---|---|---|
| transition (G8 cells) | tilt-2p2 | 12/12 → 12/12 | 22.0 → 22.0 Wh (0.1 %) | 0.36 → 0.34 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane) (CHANGES) |
| transition (G8 cells) | quadplane | 12/12 → 12/12 | 20.8 → 20.8 Wh (0.0 %) | 0.20 → 0.20 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane) (CHANGES) |
| transition (G8 cells) | tailsitter | 7/12 → 5/12 | 19.3 → 19.4 Wh (0.7 %) | 1.19 → 1.43 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane) (CHANGES) |
| hover hold (G9 cells) | tilt-2p2 | 6/6 → 6/6 | 0.39 → 0.38 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | quadplane | 6/6 → 6/6 | 0.37 → 0.37 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | tailsitter | 4/6 → 4/6 | 1.71 → 1.71 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |

**G15 downwash lag off: baseline → switched (D-G1 counts; reported, not scored)**

| cells | design | D-G1 successes | energy (completed) / controller hold error (mean) | max alt loss m (mean) | cell-family decision (Wilson rule) |
|---|---|---|---|---|---|
| transition (G8 cells) | tilt-2p2 | 12/12 → 12/12 | 22.0 → 22.0 Wh (0.0 %) | 0.36 → 0.35 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| transition (G8 cells) | quadplane | 12/12 → 12/12 | 20.8 → 20.8 Wh (0.1 %) | 0.20 → 0.20 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| transition (G8 cells) | tailsitter | 7/12 → 7/12 | 19.3 → 19.3 Wh (0.0 %) | 1.19 → 1.19 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | tilt-2p2 | 6/6 → 6/6 | 0.39 → 0.39 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | quadplane | 6/6 → 6/6 | 0.37 → 0.37 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | tailsitter | 4/6 → 4/6 | 1.71 → 1.71 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |

**G15 flap-aware stall window off: baseline → switched (D-G1 counts; reported, not scored)**

| cells | design | D-G1 successes | energy (completed) / controller hold error (mean) | max alt loss m (mean) | cell-family decision (Wilson rule) |
|---|---|---|---|---|---|
| transition (G8 cells) | tilt-2p2 | 12/12 → 12/12 | 22.0 → 22.0 Wh (0.1 %) | 0.36 → 0.35 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane) (CHANGES) |
| transition (G8 cells) | quadplane | 12/12 → 12/12 | 20.8 → 20.8 Wh (0.0 %) | 0.20 → 0.19 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane) (CHANGES) |
| transition (G8 cells) | tailsitter | 7/12 → 6/12 | 19.3 → 19.3 Wh (0.1 %) | 1.19 → 1.29 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane) (CHANGES) |
| hover hold (G9 cells) | tilt-2p2 | 6/6 → 6/6 | 0.39 → 0.39 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | quadplane | 6/6 → 6/6 | 0.37 → 0.37 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | tailsitter | 4/6 → 4/6 | 1.71 → 1.71 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |

**G15 wind estimator truth-lag: baseline → switched (D-G1 counts; reported, not scored)**

| cells | design | D-G1 successes | energy (completed) / controller hold error (mean) | max alt loss m (mean) | cell-family decision (Wilson rule) |
|---|---|---|---|---|---|
| transition (G8 cells) | tilt-2p2 | 3/3 → 3/3 | 23.2 → 21.1 Wh (-9.1 %) | 0.46 → 0.36 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| transition (G8 cells) | quadplane | 3/3 → 3/3 | 21.1 → 19.9 Wh (-5.5 %) | 0.21 → 0.23 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| transition (G8 cells) | tailsitter | 0/3 → 0/3 | 18.9 → 19.1 Wh (1.0 %) | 1.29 → 3.14 | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | tilt-2p2 | 2/2 → 2/2 | 0.50 → 0.37 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | quadplane | 2/2 → 2/2 | 0.52 → 0.37 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |
| hover hold (G9 cells) | tailsitter | 2/2 → 2/2 | 0.48 → 0.47 m | — | tie (tilt-2p2, quadplane, tailsitter) → tie (tilt-2p2, quadplane, tailsitter) (same) |

**G15 VRS gate window: successes primary (DOMAIN ignored) / strict with the gated 20-rev average / strict with the 50-rev average / strict with the instantaneous flag**

| runs | tilt-2p2 | quadplane | tailsitter | pooled decision (Wilson) in the same order |
|---|---|---|---|---|
| G8 transition (all cells) | 168 / 67 / 71 / 60 of 186 | 144 / 51 / 56 / 48 of 186 | 60 / 53 / 55 / 50 of 186 | tilt-2p2 / tie (tilt-2p2, tailsitter, quadplane) / tie (tilt-2p2, quadplane, tailsitter) / tie (tilt-2p2, tailsitter, quadplane) |
| G9 hover hold (all cells) | 164 / 118 / 120 / 114 of 208 | 184 / 129 / 138 / 125 of 208 | 118 / 113 / 113 / 112 of 208 | tie (quadplane, tilt-2p2) / tie (quadplane, tilt-2p2, tailsitter) / tie (quadplane, tilt-2p2, tailsitter) / tie (quadplane, tilt-2p2, tailsitter) |

Strict = a DOMAIN flag fails the run (the D-G1 robustness side). The gate (D-G1b) is the 20-revolution time-averaged descent ratio; the 50-revolution window and the instantaneous flag are the pre-registered sensitivity / diagnostic.

- Model-form switches apply to the vehicle as built (plant and the controller's model alike, as a params.aero setting would); the wind-estimator switch replaces the measured-signal estimator by a first-order lag of the TRUE wind (privileged information, audit F24) in the 90° crosswind cells only (lead decision D-G7).

## G16 — Low-charge, cold-soaked landing

**Question.** Can each design still fly its back transition and landing from a nearly empty pack (25 % charge), warm and cold-soaked at −10 °C, in calm air and in the operations crosswind, without a battery protection event?

**Method.** transition-test (30 s cruise at the design speed) started at 25 % electrochemical state of charge (Simulator initialSoc 0.25: back transition and landing at ≈ 20–23 %), pack at 15 °C (15 °C day) or cold-soaked at −10 °C on a −10 °C day; calm and 6.5 m/s from 90°; seeds 0/5/9; D-G1 scoring: battery protection events (cutoff, voltage floor, over-current, brownout, temperature) are operational-limit violations

Result status of the flown runs: tilt-2p2 pass 3, limit 3, domain 6 (DOMAIN-only 1); quadplane pass 3, limit 4, domain 5 (DOMAIN-only 2); tailsitter pass 3, limit 3, fail 6.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| SoC 0.25, pack 15 °C: transition-test, calm + w90 × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 4/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | 3/6 | tie (quadplane, tilt-2p2, tailsitter) | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) | 6/6/6 |
| SoC 0.25, cold-soaked −10 °C: transition-test, calm + w90 × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) ↑ | 0/6 | 0/6 | 0/6 | tie (tilt-2p2, quadplane, tailsitter) | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) | 6/6/6 |

**G16 status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**

| row | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| SoC 0.25, pack 15 °C: transition-test, calm + w90 × 3 seeds | pass 3, domain 3 (DOMAIN-only 1); limits: batt-cutoff 2; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.21 Ws avg / 3.38 inst / 0.32 core; min x̄ -3.08 | pass 3, domain 3 (DOMAIN-only 2); limits: batt-cutoff 1; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 2, inst 3); max 3.16 Ws avg / 3.46 inst / 0.25 core; min x̄ -1.25 | pass 3, fail 3; limits: none; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.48 Ws avg / 0.56 inst / 0.00 core; min x̄ -0.48 |
| SoC 0.25, cold-soaked −10 °C: transition-test, calm + w90 × 3 seeds | limit 3, domain 3; limits: batt-voltage-floor 6, batt-cutoff 6; domain: rotor-vrs 3; VRS gate 3/6 (50-rev 3, inst 3); max 3.34 Ws avg / 3.51 inst / 0.60 core; min x̄ -3.07 | limit 4, domain 2; limits: batt-voltage-floor 6, batt-cutoff 6; domain: rotor-vrs 2; VRS gate 2/6 (50-rev 2, inst 3); max 5.30 Ws avg / 5.34 inst / 0.24 core; min x̄ -1.15 | limit 3, fail 3; limits: batt-voltage-floor 6, batt-cutoff 6; domain: none; VRS gate 0/6 (50-rev 0, inst 0); max 0.46 Ws avg / 0.50 inst / 0.00 core; min x̄ -0.50 |

**G16 battery state and protection (per case and environment)**

| design | case | environment | D-G1 passes | min loaded cell V (cutoff) | voltage-floor s (max) | below cutoff s (max) | final SoC (min) | pack °C at end | limit violations | mission failures |
|---|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | SoC 0.25, pack 15 °C | calm | 3/3 | 2.58 (3.00) | 0.00 | 0.41 | 0.184 | 18.4 | — | — |
| tilt-2p2 | SoC 0.25, pack 15 °C | 6.5 m/s cross (90°) | 1/3 | 2.64 (3.00) | 0.00 | 6.29 | 0.181 | 19.4 | batt-cutoff | — |
| tilt-2p2 | SoC 0.25, cold-soaked −10 °C | calm | 0/3 | 2.50 (3.00) | 1.51 | 63.43 | 0.178 | -1.1 | batt-voltage-floor, batt-cutoff | — |
| tilt-2p2 | SoC 0.25, cold-soaked −10 °C | 6.5 m/s cross (90°) | 0/3 | 2.50 (3.00) | 18.80 | 37.27 | 0.181 | -0.5 | batt-voltage-floor, batt-cutoff | — |
| quadplane | SoC 0.25, pack 15 °C | calm | 3/3 | 2.59 (3.00) | 0.00 | 0.36 | 0.186 | 18.2 | — | — |
| quadplane | SoC 0.25, pack 15 °C | 6.5 m/s cross (90°) | 2/3 | 2.78 (3.00) | 0.00 | 2.60 | 0.181 | 18.7 | batt-cutoff | — |
| quadplane | SoC 0.25, cold-soaked −10 °C | calm | 0/3 | 2.50 (3.00) | 2.82 | 62.60 | 0.181 | -1.7 | batt-voltage-floor, batt-cutoff | — |
| quadplane | SoC 0.25, cold-soaked −10 °C | 6.5 m/s cross (90°) | 0/3 | 2.50 (3.00) | 11.57 | 41.77 | 0.178 | -0.5 | batt-voltage-floor, batt-cutoff | — |
| tailsitter | SoC 0.25, pack 15 °C | calm | 3/3 | 2.77 (3.00) | 0.00 | 0.28 | 0.191 | 17.6 | — | — |
| tailsitter | SoC 0.25, pack 15 °C | 6.5 m/s cross (90°) | 0/3 | 2.73 (3.00) | 0.00 | 0.36 | 0.197 | 17.3 | — | back-alt-loss, back-balloon, back-stall, transitions |
| tailsitter | SoC 0.25, cold-soaked −10 °C | calm | 0/3 | 2.50 (3.00) | 0.64 | 61.77 | 0.186 | -3.2 | batt-voltage-floor, batt-cutoff | — |
| tailsitter | SoC 0.25, cold-soaked −10 °C | 6.5 m/s cross (90°) | 0/3 | 2.50 (3.00) | 0.86 | 52.74 | 0.192 | -4.1 | batt-voltage-floor, batt-cutoff | back-balloon, back-stall, back-alt-loss, transitions |

## G17 — Reported margins (not scored)

**Question.** Pre-registered reported quantities of the audit (no new flights): landing-state thrust margin, endurance feasibility and reserve, battery-limit exposure, control-authority fractions, the tailsitter speed–pitch divergence, tilt-servo hinge loads and servo-fault outcomes.

**Method.** trim: quick evaluatePreset of the nominal design (landing-state T/W plain and moment-balanced, endurance status / limitsOk / violations, reserve in hover minutes) and designAuthority (available ÷ required moment per axis and collective margin over hover, the transition corridor and the airplane envelope; linearised cruise modes; cruise motor-out trim); flown: limit, VRS and tilt-servo load exposure over every flown run of the campaign, servo-fault outcomes of G14

Result status of the flown runs: tilt-2p2 —; quadplane —; tailsitter —.

| scenario | deciding metric | tilt-2p2 | quadplane | tailsitter | winner | margin / rule | n runs |
|---|---|---|---|---|---|---|---|
| landing-state T/W (end of the endurance study: reserve charge, landing pack temperature), moment-balanced | moment-balanced T/W at landing ↑ | 1.63 (plain 1.75; worst corner 1.42) | 1.65 (plain 1.67; worst corner 1.43) | 1.61 (plain 1.68; worst corner 1.46) | reported (not scored) | reported, not scored | 1/1/1 |
| endurance reserve in hover minutes (20 % reserve at landing) | reserve (hover-min) ↑ | 3.1 min (58 Wh; endurance complete, limits ✓) | 3.3 min (59 Wh; endurance complete, limits ✓) | 3.7 min (60 Wh; endurance complete, limits ✓) | reported (not scored) | reported, not scored | 1/1/1 |
| hover yaw authority (available ÷ required, nominal hover) | yaw authority fraction ↑ | 1.12 (roll 4.52, pitch 4.38) | 0.61 (roll 6.12, pitch 6.14) | 6.00 (roll 1.30, pitch 2.60) | reported (not scored) | reported, not scored | 1/1/1 |
| +15 % mass hover: collective margin | collective margin (g) ↑ | 0.59 g (min axis 1.23) | 0.57 g (min axis 0.63) | 0.56 g (min axis 0.98) | reported (not scored) | reported, not scored | 1/1/1 |
| end of conversion (P2 end): nose-up pitch authority | pitch authority fraction ↑ | 0.63 (P2 end 14.5 m/s) | no P2 point (not a tilt conversion) | no P2 point (not a tilt conversion) | reported (not scored) | reported, not scored | 1/0/0 |
| transition corridor: worst axis (available ÷ required) | authority fraction ↑ | pitch 0.63 at P2 end 14.5 m/s (1 point-axes < 1) | roll 0.10 at front 14.5 m/s (1 point-axes < 1) | roll 0.54 at front 7 m/s (9 point-axes < 1) | reported (not scored) | reported, not scored | 1/1/1 |
| cruise (design speed) speed–pitch divergence: time to double | time to double (s) ↑ | none (all cruise modes stable) | none (all cruise modes stable) | 0.56 s (σ 1.25 1/s) | reported (not scored) | reported, not scored | 0/0/1 |
| flown runs with a battery protection / limit violation (all groups) | share of flown runs ↓ | 10/997 (batt-voltage-floor 8, batt-cutoff 8) | 9/941 (batt-voltage-floor 8, batt-cutoff 7) | 6/845 (batt-voltage-floor 6, batt-cutoff 6) | reported (not scored) | reported, not scored | 1/1/1 |
| flown runs over the time-averaged VRS gate (D-G1b, all groups) | share of flown runs ↓ | 515/997 (max 14.34 Ws avg, 16.29 instantaneous; 490 over at 50 rev) | 426/941 (max 11.54 Ws avg, 11.91 instantaneous; 399 over at 50 rev) | 33/845 (max 35.79 Ws avg, 40.41 instantaneous; 27 over at 50 rev) | reported (not scored) | reported, not scored | 1/1/1 |
| tilt-servo peak static hinge moment ÷ stall torque (all flown runs) | static torque fraction ↓ | 0.81 (tilt-tilt-R; peak 0.81, overload max 0.00 s, saturated max 0.00 s) | no tilt servo | no tilt servo | reported (not scored) | reported, not scored | 1/0/0 |
| servo faults (G14): safe landing without a limit violation | share of fault runs ↑ | 212/216 (safe/hard/loss 216/0/0) | 140/144 (safe/hard/loss 144/0/0) | 60/64 (safe/hard/loss 61/0/3) | reported (not scored) | reported, not scored | 1/1/1 |

**G17 control authority (available ÷ required moment; ≥ 1 sufficient) and collective margin**

| design | hover nominal roll / pitch / yaw | hover +15 % mass roll / pitch / yaw, collective g | hover −10 °C SoC 0.2 yaw, collective g | end of conversion pitch up / down | transition worst | airplane worst | cruise motor-out |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | 4.52 / 4.38 / 1.12 | 4.45 / 4.71 / 1.23, 0.59 | 0.98, 0.33 | 0.63 / 3.73 | pitch 0.63 (P2 end 14.5 m/s) | pitch 0.94 (FW 16 m/s) | tilt-R: trim ✓, continue, min axis 1.01 |
| quadplane | 6.12 / 6.14 / 0.61 | 6.31 / 6.16 / 0.63, 0.57 | 0.45, 0.37 | — | roll 0.10 (front 14.5 m/s) | pitch 1.08 (FW 15 m/s) | n/a (no running mirror pair in cruise (single centre-line cruise rotor): a motor failure leaves no thrust) |
| tailsitter | 1.30 / 2.60 / 6.00 | 0.98 / 2.68 / 5.93, 0.56 | 4.50, 0.39 | — | roll 0.54 (front 7 m/s) | pitch 1.49 (cruise 0.9 Vc (16.2 m/s)) | lower-R: trim ✗, convert |

src/analysis/authority.js designAuthority on the nominal model (15 °C sea level; the −10 °C / SoC 0.2 hover point is the cold low-charge corner). Fractions below 1 mean the axis cannot produce the required moment at that point with the configured allocation.

**G17 cruise longitudinal modes at the design speed (linearised)**

| design | modes |
|---|---|
| tilt-2p2 | short period: -4.44 ± 4.72i; phugoid: -0.13 ± 0.67i |
| quadplane | short period: -4.88 ± 5.32i; phugoid: -0.09 ± 0.63i |
| tailsitter | short period: -3.39 ± 7.10i; short period (real): -1.63; speed–pitch divergence: 1.25 UNSTABLE (doubles in 0.56 s) |

**G17 landing-state thrust margin and endurance feasibility (quick evaluatePreset, nominal design)**

| design | static T/W / balanced | landing T/W / balanced | landing T/W worst corner | endurance min | status | limitsOk | violations | reserve hover-min (Wh) | landing SoC / pack °C | hover / cruise trim |
|---|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 1.83 / 1.71 | 1.75 / 1.63 | 1.42 | 65.8 | complete | ✓ | — | 3.1 (58) | 0.321 / 15.0 | feasible / feasible |
| quadplane | 1.76 / 1.74 | 1.67 / 1.65 | 1.43 | 65.4 | complete | ✓ | — | 3.3 (59) | 0.316 / 15.0 | feasible / feasible |
| tailsitter | 1.77 / 1.70 | 1.68 / 1.61 | 1.46 | 63.7 | complete | ✓ | — | 3.7 (60) | 0.310 / 15.0 | feasible / feasible |

- campaign-wide exposure rows: 2783 flown runs of the selected groups (G17 itself flies nothing).
