# Placement campaign tables (placement-1-242c3ad855c7-10d0fb22)

## P0 — Design point, authority and placement facts (analytic)

*What does each placement do at the design point before anything is flown?*

Method: quick evaluatePreset + requirement checks (trim kind design, calm 15 °C), designAuthority (hover nominal / −10 °C / +15 % mass, transition corridor incl. the P2 end, airplane envelope, cruise motor-out), builder facts (E4 tilt sweep and strike-free range, servo counts, F9 / F11 hooks)

**P0 design point (trim, calm 15 °C)**

| design | MTOW kg | hover W | cruise W | T/W | balanced T/W | landing T/W | endurance min | ref. mission Wh | V_s m/s | SM % MAC | fails / warns |
|---|---|---|---|---|---|---|---|---|---|---|---|
| ref | 8.143 | 1150 | 222.2 | 1.829 | 1.705 | 1.746 | 65.3 | 188.3 | 11.31 | 15.3 | — / SKY3-008 SKY3-009a |
| wingtip-tilt | 8.553 | 1235 | 228.6 | 1.741 | 1.623 | 1.665 | 62.1 | 194.8 | 11.94 | 15.3 | SKY3-009a / SKY3-008 |
| wide-booms | 8.181 | 1158 | 222.4 | 1.820 | 1.697 | 1.738 | 65.2 | 188.6 | 11.44 | 18.7 | — / SKY3-008 SKY3-009a |
| long-front-arm | 8.206 | 1155 | 222.8 | 1.815 | 1.806 | 1.733 | 65.1 | 188.9 | 11.50 | 15.1 | — / SKY3-008 SKY3-009a |
| short-pods | 8.091 | 1089 | 225.4 | 1.992 | 1.925 | 1.904 | 65.3 | 189.7 | 11.31 | 15.1 | — / SKY3-008 |
| underslung-lift | 8.143 | 1138 | 222.2 | 1.829 | 1.705 | 1.746 | 65.5 | 188.2 | 11.38 | 15.7 | — / SKY3-008 SKY3-009a |
| canted-lift | 8.143 | 1163 | 222.2 | 1.829 | 1.705 | 1.747 | 65.1 | 188.6 | 11.31 | 15.3 | — / SKY3-008 SKY3-009a |
| low-boom | 8.240 | 1171 | 225.9 | 1.807 | 1.685 | 1.726 | 63.9 | 191.6 | 11.44 | 15.7 | — / SKY3-008 SKY3-009a |
| swap-pusher | 7.998 | 1102 | 218.1 | 1.862 | 1.760 | 1.777 | 67.4 | 184.3 | 11.69 | 18.6 | — / SKY3-008 SKY3-009a |
| tailboom-bars | 8.144 | 1141 | 222.4 | 1.828 | 1.705 | 1.746 | 65.4 | 188.4 | 11.31 | 15.3 | — / SKY3-008 SKY3-009a |
| collective-shaft | 8.373 | 1261 | 231.7 | 1.778 | 1.649 | 1.702 | 60.9 | 197.6 | 11.44 | 15.4 | SKY3-009a / SKY3-008 |

**P0 authority (designAuthority; available ÷ required moment, min over the case)**

| design | hover roll / pitch / yaw | +15 % mass collective g | P2 end pitch up / down | transition worst axis | airplane worst axis | cruise motor-out |
|---|---|---|---|---|---|---|
| ref | 4.42 / 4.37 / 1.12 | 0.56 | 0.59 / 3.99 | pitch 0.59 | pitch 0.94 | continue (tilt-R) |
| wingtip-tilt | 4.14 / 4.47 / 2.83 | 0.49 | 1.18 / 4.74 | pitch 1.18 | pitch 0.94 | convert (tilt-R) |
| wide-booms | 4.91 / 4.37 / 1.51 | 0.56 | 0.84 / 4.73 | pitch 0.84 | pitch 1.09 | continue (tilt-R) |
| long-front-arm | 4.16 / 4.05 / 1.08 | 0.60 | 0.71 / 3.75 | pitch 0.71 | pitch 0.93 | marginal (tilt-R) |
| short-pods | 4.51 / 4.78 / 1.16 | 0.73 | 0.70 / 4.94 | pitch 0.70 | pitch 0.97 | continue (tilt-R) |
| underslung-lift | 4.59 / 4.38 / 1.14 | 0.57 | 0.62 / 4.48 | pitch 0.62 | pitch 0.93 | marginal (tilt-R) |
| canted-lift | 4.91 / 4.42 / 1.13 | 0.56 | 0.59 / 4.72 | pitch 0.59 | pitch 0.94 | continue (tilt-R) |
| low-boom | 4.50 / 4.37 / 1.29 | 0.54 | 0.59 / 4.46 | pitch 0.59 | pitch 0.92 | marginal (tilt-R) |
| swap-pusher | 4.57 / 4.99 / 1.37 | 0.62 | 3.93 / 2.58 | yaw 2.32 | pitch 1.09 | continue (tilt-R) |
| tailboom-bars | 4.52 / 4.45 / 1.24 | 0.57 | 0.58 / 5.38 | pitch 0.58 | pitch 0.97 | continue (tilt-R) |
| collective-shaft | 4.43 / 4.40 / 1.53 | 0.47 | 0.57 / 4.71 | pitch 0.57 | pitch 1.06 | continue (tilt-R) |

**P0 placement facts (builder; E4 sweep, F7 clip)**

| design | servos (tilt) | tilt range deg | strike-free range deg | tilt sweep ok | min disc clearance mm | transport | wing factor | harness Δ kg | tube Δ kg |
|---|---|---|---|---|---|---|---|---|---|
| ref | 6 (2) | -15…100 | -15…100 | ✓ | 13.2 | ✓ | 1.000 | 0.000 | 0.000 |
| wingtip-tilt | 6 (2) | -15…100 | -15…100 | ✓ | 13.2 | ✓ | 1.115 | 0.125 | 0.000 |
| wide-booms | 6 (2) | -15…100 | -15…100 | ✓ | 13.2 | ✓ | 1.000 | 0.044 | 0.000 |
| long-front-arm | 6 (2) | -15…100 | -15…100 | ✓ | 13.2 | ✓ | 1.000 | 0.029 | 0.011 |
| short-pods | 6 (2) | -14…100 | -14…100 | ✓ | 10.7 | ✓ | 1.000 | -0.025 | -0.012 |
| underslung-lift | 6 (2) | -15…100 | -15…100 | ✓ | 13.2 | ✓ | 1.000 | 0.000 | 0.000 |
| canted-lift | 6 (2) | -15…100 | -15…100 | ✓ | 13.2 | ✓ | 1.000 | 0.000 | 0.000 |
| low-boom | 6 (2) | -28…95 | -28…95 | ✓ | 10.6 | ✓ | 1.000 | 0.012 | 0.000 |
| swap-pusher | 6 (2) | -10…100 | -10…100 | ✓ | 10.2 | ✓ | 1.000 | -0.042 | -0.070 |
| tailboom-bars | 6 (2) | -15…100 | -15…100 | ✓ | 13.2 | ✓ | 1.000 | -0.015 | 0.000 |
| collective-shaft | 5 (1) | -15…100 | -15…100 | ✓ | 13.1 | ✓ | 1.000 | -0.003 | 0.000 |

## G1 — Payload (analytic in full; flown subset 1.0 / 1.5 / 2.0 kg × CRN seeds, 6.5 m/s crosswind)

*How does each design cope with less or more payload than the 1.5 kg design point, on the same motors, props and pack?*

Method: trim: quick evaluatePreset (power curve, endurance with sag and temperature, graded static T/W with pack sag, full-throttle cell current, 10 m/s wind hover trim, reference-mission energy with estimated transitions) and checkRequirements; flown: transition-test (30 s cruise), D-G1 scoring (validate.js mission criteria AND no operational-limit violation)

**G1 trim detail (SKY3-017 fails by construction below 1.5 kg and is not listed in the row notes)**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 kg | ref | 6.55 | 840 | 205 | 2.27 | 39.2/45 | 76.7 | 169.3 | 68 | 10.1 | 0.24 | SKY3-017 |
| 0.5 kg | ref | 7.08 | 939 | 210 | 2.10 | 39.2/45 | 72.9 | 175.1 | 61 | 10.6 | 0.20 | SKY3-017 |
| 1 kg | ref | 7.61 | 1042 | 216 | 1.96 | 39.2/45 | 69.1 | 181.5 | 53 | 11.0 | 0.15 | SKY3-017 |
| 1.5 kg | ref | 8.14 | 1150 | 222 | 1.83 | 39.2/45 | 65.3 | 188.3 | 45 | 11.3 | 0.08 | — |
| 2 kg | ref | 8.67 | 1261 | 229 | 1.72 ✗ | 39.2/45 | 61.5 | 195.7 | 38 | 11.8 | 0.00 | SKY3-008 SKY3-009a |
| 2.5 kg | ref | 9.21 | 1376 | 237 | 1.62 ✗ | 39.2/45 | 57.7 | 203.7 | 31 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | ref | 9.74 | 1494 | 245 | 1.53 ✗ | 39.2/45 | 53.9 | 212.2 | 23 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | wingtip-tilt | 6.96 | 916 | 210 | 2.14 | 39.2/45 | 73.3 | 174.8 | 61 | 10.8 | 0.24 | SKY3-017 |
| 0.5 kg | wingtip-tilt | 7.49 | 1018 | 216 | 1.99 | 39.2/45 | 69.6 | 180.9 | 54 | 11.2 | 0.24 | SKY3-017 |
| 1 kg | wingtip-tilt | 8.02 | 1124 | 222 | 1.86 | 39.2/45 | 65.9 | 187.6 | 46 | 11.6 | 0.24 | SKY3-017 |
| 1.5 kg | wingtip-tilt | 8.55 | 1235 | 229 | 1.74 ✗ | 39.2/45 | 62.1 | 194.8 | 39 | 11.9 | 0.24 | SKY3-009a |
| 2 kg | wingtip-tilt | 9.08 | 1349 | 236 | 1.64 ✗ | 39.2/45 | 58.4 | 202.5 | 32 | 12.4 | 0.24 | SKY3-008 SKY3-009a |
| 2.5 kg | wingtip-tilt | 9.62 | 1466 | 244 | 1.55 ✗ | 39.2/45 | 54.6 | 210.7 | 25 | 12.8 | 0.23 | SKY3-008 SKY3-009a |
| 3 kg | wingtip-tilt | 10.15 | 1588 | 253 | 1.47 ✗ | 39.2/45 | 50.8 | 219.5 | 18 | 13.1 | 0.22 | SKY3-008 SKY3-009a |
| 0 kg | wide-booms | 6.59 | 847 | 205 | 2.26 | 39.2/45 | 76.5 | 169.6 | 68 | 10.1 | 0.23 | SKY3-017 |
| 0.5 kg | wide-booms | 7.12 | 946 | 210 | 2.09 | 39.2/45 | 72.7 | 175.4 | 60 | 10.6 | 0.19 | SKY3-017 |
| 1 kg | wide-booms | 7.65 | 1050 | 216 | 1.95 | 39.2/45 | 68.9 | 181.8 | 53 | 11.1 | 0.15 | SKY3-017 |
| 1.5 kg | wide-booms | 8.18 | 1158 | 222 | 1.82 | 39.2/45 | 65.2 | 188.6 | 45 | 11.4 | 0.08 | — |
| 2 kg | wide-booms | 8.71 | 1269 | 229 | 1.71 ✗ | 39.2/45 | 61.3 | 196.1 | 38 | 11.8 | 0.00 | SKY3-008 SKY3-009a |
| 2.5 kg | wide-booms | 9.25 | 1384 | 237 | 1.61 ✗ | 39.2/45 | 57.5 | 204.0 | 30 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | wide-booms | 9.78 | 1503 | 245 | 1.52 ✗ | 39.2/45 | 53.7 | 212.5 | 23 | 12.6 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | long-front-arm | 6.61 | 847 | 205 | 2.25 | 39.2/45 | 76.4 | 169.9 | 68 | 10.3 | 0.23 | SKY3-017 |
| 0.5 kg | long-front-arm | 7.14 | 946 | 210 | 2.08 | 39.2/45 | 72.6 | 175.7 | 60 | 10.7 | 0.19 | SKY3-017 |
| 1 kg | long-front-arm | 7.67 | 1048 | 216 | 1.94 | 39.2/45 | 68.8 | 182.0 | 52 | 11.1 | 0.15 | SKY3-017 |
| 1.5 kg | long-front-arm | 8.21 | 1155 | 223 | 1.81 | 39.2/45 | 65.1 | 188.9 | 45 | 11.5 | 0.11 | — |
| 2 kg | long-front-arm | 8.74 | 1265 | 230 | 1.70 ✗ | 39.2/45 | 61.3 | 196.3 | 38 | 11.9 | 0.07 | SKY3-009a |
| 2.5 kg | long-front-arm | 9.27 | 1379 | 238 | 1.61 ✗ | 39.2/45 | 57.5 | 204.3 | 30 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | long-front-arm | 9.80 | 1497 | 246 | 1.52 ✗ | 39.2/45 | 53.7 | 212.8 | 23 | 12.6 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | short-pods | 6.50 | 792 | 208 | 2.48 | 44.8/45 | 76.4 | 170.9 | 68 | 10.1 | 0.19 | SKY3-017 |
| 0.5 kg | short-pods | 7.03 | 887 | 213 | 2.29 | 44.8/45 | 72.7 | 176.7 | 60 | 10.6 | 0.12 | SKY3-017 |
| 1 kg | short-pods | 7.56 | 986 | 219 | 2.13 | 44.8/45 | 69.0 | 182.9 | 53 | 10.9 | 0.06 | SKY3-017 |
| 1.5 kg | short-pods | 8.09 | 1089 | 225 | 1.99 | 44.8/45 | 65.3 | 189.7 | 45 | 11.3 | 0.00 | — |
| 2 kg | short-pods | 8.62 | 1196 | 232 | 1.87 | 44.8/45 | 61.7 | 196.9 | 38 | 11.8 | 0.00 | — |
| 2.5 kg | short-pods | 9.16 | 1306 | 240 | 1.76 ✗ | 44.8/45 | 58.0 | 204.7 | 31 | 12.1 | 0.00 | SKY3-009a |
| 3 kg | short-pods | 9.69 | 1421 | 248 | 1.66 ✗ | 44.8/45 | 54.4 | 213.0 | 24 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | underslung-lift | 6.55 | 831 | 205 | 2.27 | 39.2/45 | 76.8 | 169.2 | 69 | 10.1 | 0.25 | SKY3-017 |
| 0.5 kg | underslung-lift | 7.08 | 929 | 210 | 2.10 | 39.2/45 | 73.1 | 175.0 | 61 | 10.6 | 0.21 | SKY3-017 |
| 1 kg | underslung-lift | 7.61 | 1032 | 216 | 1.96 | 39.2/45 | 69.3 | 181.4 | 53 | 11.0 | 0.16 | SKY3-017 |
| 1.5 kg | underslung-lift | 8.14 | 1138 | 222 | 1.83 | 39.2/45 | 65.5 | 188.2 | 46 | 11.4 | 0.09 | — |
| 2 kg | underslung-lift | 8.67 | 1248 | 229 | 1.72 ✗ | 39.2/45 | 61.7 | 195.6 | 38 | 11.7 | 0.00 | SKY3-008 SKY3-009a |
| 2.5 kg | underslung-lift | 9.21 | 1362 | 237 | 1.62 ✗ | 39.2/45 | 57.9 | 203.6 | 31 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | underslung-lift | 9.74 | 1479 | 245 | 1.53 ✗ | 39.2/45 | 54.2 | 211.9 | 24 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | canted-lift | 6.55 | 850 | 205 | 2.27 | 39.2/45 | 76.5 | 169.5 | 68 | 10.1 | 0.21 | SKY3-017 |
| 0.5 kg | canted-lift | 7.08 | 950 | 210 | 2.10 | 39.2/45 | 72.7 | 175.3 | 60 | 10.6 | 0.17 | SKY3-017 |
| 1 kg | canted-lift | 7.61 | 1054 | 216 | 1.96 | 39.2/45 | 68.9 | 181.7 | 53 | 11.0 | 0.13 | SKY3-017 |
| 1.5 kg | canted-lift | 8.14 | 1163 | 222 | 1.83 | 39.2/45 | 65.1 | 188.6 | 45 | 11.3 | 0.10 | — |
| 2 kg | canted-lift | 8.67 | 1275 | 229 | 1.72 ✗ | 39.2/45 | 61.3 | 196.0 | 38 | 11.8 | 0.07 | SKY3-008 SKY3-009a |
| 2.5 kg | canted-lift | 9.21 | 1391 | 237 | 1.62 ✗ | 39.2/45 | 57.5 | 204.0 | 30 | 12.1 | 0.05 | SKY3-008 SKY3-009a |
| 3 kg | canted-lift | 9.74 | 1511 | 245 | 1.53 ✗ | 39.2/45 | 53.6 | 212.5 | 23 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | low-boom | 6.64 | 859 | 208 | 2.24 | 39.2/45 | 75.1 | 172.2 | 65 | 10.2 | 0.23 | SKY3-017 |
| 0.5 kg | low-boom | 7.18 | 959 | 213 | 2.07 | 39.2/45 | 71.3 | 178.2 | 57 | 10.6 | 0.19 | SKY3-017 |
| 1 kg | low-boom | 7.71 | 1063 | 219 | 1.93 | 39.2/45 | 67.6 | 184.6 | 50 | 11.0 | 0.15 | SKY3-017 |
| 1.5 kg | low-boom | 8.24 | 1171 | 226 | 1.81 | 39.2/45 | 63.9 | 191.6 | 43 | 11.4 | 0.07 | — |
| 2 kg | low-boom | 8.77 | 1283 | 233 | 1.70 ✗ | 39.2/45 | 60.1 | 199.1 | 35 | 11.8 | 0.00 | SKY3-008 SKY3-009a |
| 2.5 kg | low-boom | 9.30 | 1399 | 241 | 1.60 ✗ | 39.2/45 | 56.4 | 207.2 | 28 | 12.2 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | low-boom | 9.84 | 1518 | 249 | 1.51 ✗ | 39.2/45 | 52.6 | 215.8 | 21 | 12.6 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | swap-pusher | 6.40 | 803 | 202 | 2.33 | 39.2/45 | 78.6 | 166.4 | 72 | 10.5 | 0.20 | SKY3-017 |
| 0.5 kg | swap-pusher | 6.93 | 899 | 207 | 2.15 | 39.2/45 | 74.8 | 172.0 | 64 | 10.9 | 0.14 | SKY3-017 |
| 1 kg | swap-pusher | 7.47 | 999 | 212 | 1.99 | 39.2/45 | 71.1 | 177.9 | 57 | 11.3 | 0.09 | SKY3-017 |
| 1.5 kg | swap-pusher | 8.00 | 1102 | 218 | 1.86 | 39.2/45 | 67.4 | 184.3 | 50 | 11.7 | 0.02 | — |
| 2 kg | swap-pusher | 8.53 | 1210 | 225 | 1.75 ✗ | 39.2/45 | 63.7 | 191.2 | 42 | 12.1 | 0.00 | SKY3-009a |
| 2.5 kg | swap-pusher | 9.06 | 1320 | 232 | 1.64 ✗ | 39.2/45 | 60.0 | 198.5 | 35 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | swap-pusher | 9.59 | 1435 | 239 | 1.55 ✗ | 39.2/45 | 56.3 | 206.4 | 28 | 12.8 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | tailboom-bars | 6.55 | 833 | 205 | 2.27 | 39.2/45 | 76.7 | 169.4 | 68 | 10.1 | 0.26 | SKY3-017 |
| 0.5 kg | tailboom-bars | 7.08 | 932 | 210 | 2.10 | 39.2/45 | 73.0 | 175.2 | 61 | 10.6 | 0.22 | SKY3-017 |
| 1 kg | tailboom-bars | 7.61 | 1034 | 216 | 1.96 | 39.2/45 | 69.2 | 181.5 | 53 | 10.9 | 0.17 | SKY3-017 |
| 1.5 kg | tailboom-bars | 8.14 | 1141 | 222 | 1.83 | 39.2/45 | 65.4 | 188.4 | 46 | 11.3 | 0.10 | — |
| 2 kg | tailboom-bars | 8.68 | 1251 | 229 | 1.72 ✗ | 39.2/45 | 61.6 | 195.7 | 38 | 11.8 | 0.00 | SKY3-008 SKY3-009a |
| 2.5 kg | tailboom-bars | 9.21 | 1365 | 237 | 1.62 ✗ | 39.2/45 | 57.8 | 203.7 | 31 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| 3 kg | tailboom-bars | 9.74 | 1483 | 245 | 1.53 ✗ | 39.2/45 | 54.0 | 212.2 | 24 | 12.5 | 0.00 | SKY3-008 SKY3-009a |
| 0 kg | collective-shaft | 6.78 | 928 | 214 | 2.20 | 39.2/45 | 71.8 | 177.6 | 58 | 10.2 | 0.28 | SKY3-017 |
| 0.5 kg | collective-shaft | 7.31 | 1035 | 219 | 2.04 | 39.2/45 | 68.2 | 183.7 | 51 | 10.6 | 0.25 | SKY3-017 |
| 1 kg | collective-shaft | 7.84 | 1146 | 225 | 1.90 | 39.2/45 | 64.6 | 190.4 | 44 | 11.0 | 0.22 | SKY3-017 |
| 1.5 kg | collective-shaft | 8.37 | 1261 | 232 | 1.78 ✗ | 39.2/45 | 60.9 | 197.6 | 37 | 11.4 | 0.19 | SKY3-009a |
| 2 kg | collective-shaft | 8.91 | 1380 | 239 | 1.67 ✗ | 39.2/45 | 57.1 | 205.3 | 30 | 11.8 | 0.16 | SKY3-008 SKY3-009a |
| 2.5 kg | collective-shaft | 9.44 | 1503 | 247 | 1.58 ✗ | 39.2/45 | 53.4 | 213.6 | 22 | 12.2 | 0.13 | SKY3-008 SKY3-009a |
| 3 kg | collective-shaft | 9.97 | 1630 | 256 | 1.49 ✗ | 39.2/45 | 49.5 | 222.5 | 15 | 12.6 | 0.10 | SKY3-008 SKY3-009a |

**G1 flown passes by environment**

| payload | environment | ref | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 2/3 | 3/3 | 3/3 |
| 1.5 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 2/3 | 3/3 | 3/3 |
| 2 kg | 6.5 m/s cross (90°) | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |

## G2 — Empty-mass growth

*How sensitive is each design to the airframe coming out heavier than estimated?*

Method: airframe mass (MTOW − payload − battery) grown by g as a point mass at the nominal CG (builder ballast at the fuselage reference height; wiring/misc fraction grows with it; iterated to hit g exactly); trim metrics as G1; flown transition-test calm + 6.5 m/s from 90°

**G2 trim detail**

| scenario | design | MTOW kg | hover W | cruise W | T/W | cell A / rating | endurance 15 °C min | ref. mission Wh | battery margin % | V_s m/s | 10 m/s wind margin | requirement fails |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| +0 % | ref | 8.14 | 1150 | 222 | 1.83 | 39.2/45 | 65.3 | 188.3 | 45 | 11.3 | 0.08 | — |
| +5 % | ref | 8.38 | 1199 | 225 | 1.78 ✗ | 39.2/45 | 63.7 | 191.5 | 42 | 11.5 | 0.05 | SKY3-009a |
| +10 % | ref | 8.62 | 1249 | 228 | 1.73 ✗ | 39.2/45 | 62.0 | 194.8 | 39 | 11.6 | 0.02 | SKY3-009a |
| +15 % | ref | 8.86 | 1299 | 231 | 1.68 ✗ | 39.2/45 | 60.3 | 198.1 | 36 | 11.8 | 0.00 | SKY3-008 SKY3-009a |
| +20 % | ref | 9.10 | 1350 | 235 | 1.64 ✗ | 39.2/45 | 58.6 | 201.6 | 32 | 11.9 | 0.00 | SKY3-008 SKY3-009a |
| +30 % | ref | 9.58 | 1455 | 242 | 1.55 ✗ | 39.2/45 | 55.3 | 208.9 | 26 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | wingtip-tilt | 8.55 | 1235 | 229 | 1.74 ✗ | 39.2/45 | 62.1 | 194.8 | 39 | 11.9 | 0.24 | SKY3-009a |
| +5 % | wingtip-tilt | 8.81 | 1289 | 232 | 1.69 ✗ | 39.2/45 | 60.3 | 198.4 | 36 | 12.1 | 0.24 | SKY3-008 SKY3-009a |
| +10 % | wingtip-tilt | 9.07 | 1345 | 236 | 1.64 ✗ | 39.2/45 | 58.5 | 202.1 | 32 | 12.3 | 0.23 | SKY3-008 SKY3-009a |
| +15 % | wingtip-tilt | 9.33 | 1401 | 239 | 1.60 ✗ | 39.2/45 | 56.7 | 205.9 | 29 | 12.4 | 0.23 | SKY3-008 SKY3-009a |
| +20 % | wingtip-tilt | 9.59 | 1459 | 243 | 1.55 ✗ | 39.2/45 | 55.0 | 209.9 | 25 | 12.6 | 0.22 | SKY3-008 SKY3-009a |
| +30 % | wingtip-tilt | 10.11 | 1576 | 251 | 1.47 ✗ | 39.2/45 | 51.3 | 218.2 | 19 | 12.9 | 0.21 | SKY3-008 SKY3-009a |
| +0 % | wide-booms | 8.18 | 1158 | 222 | 1.82 | 39.2/45 | 65.2 | 188.6 | 45 | 11.4 | 0.08 | — |
| +5 % | wide-booms | 8.42 | 1207 | 225 | 1.77 ✗ | 39.2/45 | 63.4 | 191.9 | 42 | 11.6 | 0.05 | SKY3-009a |
| +10 % | wide-booms | 8.66 | 1258 | 229 | 1.72 ✗ | 39.2/45 | 61.8 | 195.2 | 38 | 11.7 | 0.02 | SKY3-008 SKY3-009a |
| +15 % | wide-booms | 8.91 | 1309 | 232 | 1.67 ✗ | 39.2/45 | 60.1 | 198.6 | 35 | 11.9 | 0.00 | SKY3-008 SKY3-009a |
| +20 % | wide-booms | 9.15 | 1360 | 235 | 1.63 ✗ | 39.2/45 | 58.4 | 202.1 | 32 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| +30 % | wide-booms | 9.63 | 1466 | 242 | 1.55 ✗ | 39.2/45 | 55.0 | 209.5 | 26 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | long-front-arm | 8.21 | 1155 | 223 | 1.81 | 39.2/45 | 65.1 | 188.9 | 45 | 11.5 | 0.11 | — |
| +5 % | long-front-arm | 8.45 | 1205 | 226 | 1.76 ✗ | 39.2/45 | 63.4 | 192.1 | 42 | 11.7 | 0.09 | SKY3-009a |
| +10 % | long-front-arm | 8.69 | 1255 | 229 | 1.71 ✗ | 39.2/45 | 61.7 | 195.5 | 38 | 11.8 | 0.07 | SKY3-009a |
| +15 % | long-front-arm | 8.93 | 1306 | 232 | 1.67 ✗ | 39.2/45 | 60.0 | 198.9 | 35 | 11.9 | 0.05 | SKY3-009a |
| +20 % | long-front-arm | 9.18 | 1358 | 236 | 1.62 ✗ | 39.2/45 | 58.3 | 202.4 | 32 | 12.2 | 0.03 | SKY3-009a |
| +30 % | long-front-arm | 9.66 | 1464 | 243 | 1.54 ✗ | 39.2/45 | 54.9 | 209.9 | 25 | 12.5 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | short-pods | 8.09 | 1089 | 225 | 1.99 | 44.8/45 | 65.3 | 189.7 | 45 | 11.3 | 0.00 | — |
| +5 % | short-pods | 8.33 | 1136 | 228 | 1.94 | 44.8/45 | 63.8 | 192.7 | 42 | 11.5 | 0.00 | — |
| +10 % | short-pods | 8.57 | 1183 | 231 | 1.88 | 44.8/45 | 62.2 | 195.9 | 39 | 11.7 | 0.00 | — |
| +15 % | short-pods | 8.80 | 1231 | 234 | 1.83 | 44.8/45 | 60.6 | 199.1 | 36 | 11.8 | 0.00 | — |
| +20 % | short-pods | 9.04 | 1279 | 237 | 1.78 ✗ | 44.8/45 | 59.0 | 202.4 | 33 | 12.0 | 0.00 | SKY3-009a |
| +30 % | short-pods | 9.51 | 1378 | 244 | 1.69 ✗ | 44.8/45 | 55.9 | 209.3 | 27 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | underslung-lift | 8.14 | 1138 | 222 | 1.83 | 39.2/45 | 65.5 | 188.2 | 46 | 11.4 | 0.09 | — |
| +5 % | underslung-lift | 8.38 | 1187 | 225 | 1.78 ✗ | 39.2/45 | 63.8 | 191.4 | 42 | 11.5 | 0.06 | SKY3-009a |
| +10 % | underslung-lift | 8.62 | 1236 | 228 | 1.73 ✗ | 39.2/45 | 62.2 | 194.6 | 39 | 11.7 | 0.03 | SKY3-009a |
| +15 % | underslung-lift | 8.86 | 1286 | 232 | 1.68 ✗ | 39.2/45 | 60.5 | 198.0 | 36 | 11.9 | 0.00 | SKY3-008 SKY3-009a |
| +20 % | underslung-lift | 9.10 | 1337 | 235 | 1.64 ✗ | 39.2/45 | 58.8 | 201.5 | 33 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| +30 % | underslung-lift | 9.58 | 1440 | 242 | 1.55 ✗ | 39.2/45 | 55.5 | 208.7 | 26 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | canted-lift | 8.14 | 1163 | 222 | 1.83 | 39.2/45 | 65.1 | 188.6 | 45 | 11.3 | 0.10 | — |
| +5 % | canted-lift | 8.38 | 1212 | 225 | 1.78 ✗ | 39.2/45 | 63.4 | 191.8 | 42 | 11.6 | 0.09 | SKY3-009a |
| +10 % | canted-lift | 8.62 | 1263 | 228 | 1.73 ✗ | 39.2/45 | 61.8 | 195.0 | 38 | 11.6 | 0.08 | SKY3-009a |
| +15 % | canted-lift | 8.86 | 1314 | 231 | 1.68 ✗ | 39.2/45 | 60.1 | 198.4 | 35 | 11.8 | 0.07 | SKY3-008 SKY3-009a |
| +20 % | canted-lift | 9.10 | 1366 | 235 | 1.64 ✗ | 39.2/45 | 58.4 | 201.9 | 32 | 11.9 | 0.05 | SKY3-008 SKY3-009a |
| +30 % | canted-lift | 9.58 | 1472 | 242 | 1.55 ✗ | 39.2/45 | 55.0 | 209.2 | 26 | 12.3 | 0.03 | SKY3-008 SKY3-009a |
| +0 % | low-boom | 8.24 | 1171 | 226 | 1.81 | 39.2/45 | 63.9 | 191.6 | 43 | 11.4 | 0.07 | — |
| +5 % | low-boom | 8.48 | 1222 | 229 | 1.75 ✗ | 39.2/45 | 62.2 | 194.9 | 39 | 11.6 | 0.04 | SKY3-009a |
| +10 % | low-boom | 8.73 | 1273 | 232 | 1.71 ✗ | 39.2/45 | 60.5 | 198.3 | 36 | 11.8 | 0.00 | SKY3-008 SKY3-009a |
| +15 % | low-boom | 8.97 | 1325 | 236 | 1.66 ✗ | 39.2/45 | 58.8 | 201.8 | 33 | 11.9 | 0.00 | SKY3-008 SKY3-009a |
| +20 % | low-boom | 9.22 | 1378 | 239 | 1.62 ✗ | 39.2/45 | 57.2 | 205.4 | 30 | 12.1 | 0.00 | SKY3-008 SKY3-009a |
| +30 % | low-boom | 9.71 | 1485 | 246 | 1.53 ✗ | 39.2/45 | 53.8 | 213.0 | 23 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | swap-pusher | 8.00 | 1102 | 218 | 1.86 | 39.2/45 | 67.4 | 184.3 | 50 | 11.7 | 0.02 | — |
| +5 % | swap-pusher | 8.23 | 1149 | 221 | 1.81 | 39.2/45 | 65.8 | 187.3 | 46 | 11.9 | 0.00 | — |
| +10 % | swap-pusher | 8.46 | 1196 | 224 | 1.76 ✗ | 39.2/45 | 64.1 | 190.3 | 43 | 12.1 | 0.00 | SKY3-009a |
| +15 % | swap-pusher | 8.70 | 1243 | 227 | 1.71 ✗ | 39.2/45 | 62.5 | 193.4 | 40 | 12.2 | 0.00 | SKY3-009a |
| +20 % | swap-pusher | 8.93 | 1292 | 230 | 1.67 ✗ | 39.2/45 | 60.9 | 196.7 | 37 | 12.4 | 0.00 | SKY3-008 SKY3-009a |
| +30 % | swap-pusher | 9.39 | 1391 | 236 | 1.59 ✗ | 39.2/45 | 57.7 | 203.4 | 31 | 12.7 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | tailboom-bars | 8.14 | 1141 | 222 | 1.83 | 39.2/45 | 65.4 | 188.4 | 46 | 11.3 | 0.10 | — |
| +5 % | tailboom-bars | 8.38 | 1190 | 225 | 1.78 ✗ | 39.2/45 | 63.7 | 191.5 | 42 | 11.6 | 0.06 | SKY3-009a |
| +10 % | tailboom-bars | 8.62 | 1239 | 228 | 1.73 ✗ | 39.2/45 | 62.1 | 194.8 | 39 | 11.7 | 0.03 | SKY3-009a |
| +15 % | tailboom-bars | 8.86 | 1289 | 232 | 1.68 ✗ | 39.2/45 | 60.4 | 198.1 | 36 | 11.9 | 0.00 | SKY3-008 SKY3-009a |
| +20 % | tailboom-bars | 9.10 | 1340 | 235 | 1.64 ✗ | 39.2/45 | 58.7 | 201.6 | 33 | 12.0 | 0.00 | SKY3-008 SKY3-009a |
| +30 % | tailboom-bars | 9.58 | 1444 | 242 | 1.55 ✗ | 39.2/45 | 55.4 | 208.9 | 26 | 12.3 | 0.00 | SKY3-008 SKY3-009a |
| +0 % | collective-shaft | 8.37 | 1261 | 232 | 1.78 ✗ | 39.2/45 | 60.9 | 197.6 | 37 | 11.4 | 0.19 | SKY3-009a |
| +5 % | collective-shaft | 8.62 | 1316 | 235 | 1.73 ✗ | 39.2/45 | 59.1 | 201.1 | 33 | 11.6 | 0.18 | SKY3-008 SKY3-009a |
| +10 % | collective-shaft | 8.88 | 1372 | 238 | 1.68 ✗ | 39.2/45 | 57.4 | 204.6 | 30 | 11.8 | 0.16 | SKY3-008 SKY3-009a |
| +15 % | collective-shaft | 9.13 | 1429 | 242 | 1.63 ✗ | 39.2/45 | 55.7 | 208.4 | 27 | 11.9 | 0.15 | SKY3-008 SKY3-009a |
| +20 % | collective-shaft | 9.38 | 1487 | 246 | 1.59 ✗ | 39.2/45 | 54.0 | 212.2 | 24 | 12.1 | 0.13 | SKY3-008 SKY3-009a |
| +30 % | collective-shaft | 9.88 | 1605 | 253 | 1.51 ✗ | 39.2/45 | 50.4 | 220.3 | 17 | 12.4 | 0.11 | SKY3-008 SKY3-009a |

## G5 — Cruise speed

*Which design is cheapest per km at each cruise speed, and where are the best-range / best-endurance speeds?*

Method: trim: airplane-mode power over 13 … 24 m/s (powerCurve), Wh/km = P/(3.6 V), endurance and range with the estimated VTOL segments and 20 % reserve; best speeds constrained to ≥ 1.25 V_s; flown: transition-test with a 60 s cruise at 15/17/20/22 m/s, calm, energy sensors (no pitot calibration error), energy-corrected steady cruise power vs trim

**G5 best speeds (trim; constrained to ≥ 1.25 V_s of the trim power curve)**

| design | V_s m/s (trim) | V_be m/s | P(V_be) W | endurance at V_be min | V_br m/s | Wh/km at V_br | range at V_br km | unconstrained V_be / V_br | controller floor m/s (1.25 V_s,ctrl) |
|---|---|---|---|---|---|---|---|---|---|
| ref | 11.3 | 14.1 | 181 | 80.5 | 15.1 | 3.53 | 69 | 12.0 / 15.1 | 15.4 |
| wingtip-tilt | 11.9 | 14.9 | 196 | 72.5 | 15.3 | 3.65 | 65 | 13.0 / 15.3 | 15.7 |
| wide-booms | 11.4 | 14.3 | 183 | 79.4 | 15.1 | 3.54 | 68 | 12.0 / 15.1 | 15.4 |
| long-front-arm | 11.5 | 14.4 | 184 | 79.0 | 15.1 | 3.54 | 68 | 12.0 / 15.1 | 15.4 |
| short-pods | 11.3 | 14.1 | 180 | 81.9 | 14.7 | 3.53 | 70 | 12.0 / 14.7 | 15.3 |
| underslung-lift | 11.4 | 14.2 | 181 | 80.6 | 15.0 | 3.52 | 69 | 12.0 / 15.0 | 15.4 |
| canted-lift | 11.3 | 14.1 | 181 | 80.2 | 15.1 | 3.53 | 69 | 12.0 / 15.1 | 15.4 |
| low-boom | 11.4 | 14.3 | 186 | 78.0 | 15.0 | 3.59 | 67 | 12.0 / 15.0 | 15.5 |
| swap-pusher | 11.7 | 14.6 | 181 | 81.3 | 14.9 | 3.45 | 71 | 12.0 / 14.9 | 15.2 |
| tailboom-bars | 11.3 | 14.1 | 181 | 80.6 | 15.1 | 3.53 | 69 | 12.0 / 15.1 | 15.4 |
| collective-shaft | 11.4 | 14.3 | 190 | 74.3 | 15.0 | 3.68 | 64 | 12.0 / 15.0 | 15.6 |

Controller floor: the fixed-wing airspeed-setpoint floor of each design's autopilot (1.25 × the builder's V_s, which is above the trim power curve's V_s; + 1.5 σ_V of turbulence / sensor noise in flight). A commanded speed below it is flown at the floor (see the flown table); trim speeds below it are airframe capability the autopilot as configured does not use.

**G5 flown energy-corrected steady cruise power vs trim at the flown airspeed**

| commanded speed | ref: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | wingtip-tilt: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | wide-booms: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | long-front-arm: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | short-pods: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | underslung-lift: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | canted-lift: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | low-boom: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | swap-pusher: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | tailboom-bars: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) | collective-shaft: flown m/s (steady-window min), flown W (trim W at that speed, Δ %) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 15 m/s | 15.35 m/s, 196 W (195, 0.5 %) | 15.73 m/s, 209 W (208, 0.6 %) | 15.39 m/s, 197 W (196, 0.6 %) | 15.41 m/s, 198 W (197, 0.5 %) | 15.30 m/s, 197 W (196, 0.6 %) | 15.35 m/s, 196 W (195, 0.6 %) | 15.35 m/s, 196 W (195, 0.5 %) | 15.44 m/s, 201 W (200, 0.6 %) | 15.21 m/s, 190 W (189, 0.6 %) | 15.35 m/s, 197 W (196, 0.5 %) | 15.56 m/s, 208 W (207, 0.5 %) |
| 17 m/s | 16.93 m/s, 222 W (221, 0.7 %) | 16.93 m/s, 229 W (227, 0.7 %) | 16.93 m/s, 223 W (221, 0.7 %) | 16.93 m/s, 223 W (222, 0.7 %) | 16.94 m/s, 226 W (224, 0.7 %) | 16.93 m/s, 223 W (221, 0.7 %) | 16.93 m/s, 222 W (221, 0.7 %) | 16.93 m/s, 226 W (225, 0.7 %) | 16.93 m/s, 218 W (217, 0.7 %) | 16.93 m/s, 223 W (221, 0.7 %) | 16.93 m/s, 232 W (230, 0.7 %) |
| 20 m/s | 19.92 m/s, 295 W (292, 0.8 %) | 19.92 m/s, 301 W (299, 0.7 %) | 19.92 m/s, 294 W (292, 0.8 %) | 19.92 m/s, 295 W (293, 0.8 %) | 19.93 m/s, 302 W (300, 0.8 %) | 19.92 m/s, 295 W (292, 0.8 %) | 19.92 m/s, 295 W (292, 0.8 %) | 19.92 m/s, 300 W (297, 0.8 %) | 19.92 m/s, 290 W (288, 0.8 %) | 19.92 m/s, 295 W (293, 0.8 %) | 19.92 m/s, 308 W (306, 0.8 %) |
| 22 m/s | 21.91 m/s, 360 W (357, 0.8 %) | 21.91 m/s, 367 W (364, 0.8 %) | 21.91 m/s, 359 W (356, 0.8 %) | 21.91 m/s, 360 W (357, 0.8 %) | 21.92 m/s, 372 W (369, 0.8 %) | 21.91 m/s, 360 W (357, 0.8 %) | 21.91 m/s, 360 W (357, 0.8 %) | 21.91 m/s, 366 W (363, 0.8 %) | 21.91 m/s, 354 W (351, 0.8 %) | 21.91 m/s, 360 W (357, 0.8 %) | 21.91 m/s, 377 W (374, 0.8 %) |

Flown airspeed = minimum of the 0.5 s-filtered airspeed over the steady window (last half of the cruise, the window of the steady power); it is within ≈ 0.1 m/s below the window mean. A commanded speed below the controller floor is flown at the floor (+ 1.5 σ_V): "15 m/s" is ≈ 15.4–15.5 m/s for tilt-2p2 / quadplane and ≈ 17.3–17.4 m/s for the tailsitter (its 15 and 17 m/s runs are the same flight).

## G6 — Mission plans

*Which design needs the least energy for each kind of mission, which missions are feasible with the 20 % reserve (15 °C, −10 °C cold-soaked), and at how much extra hover / transitions / distance does the energy ranking flip?*

Method: composed energy: per-design segment energies from flown calm missions (basis A transition-test at the design speed and at 22 m/s: take-off, hover power, front transition to steady cruise, back transition, landing; basis B one delivery leg: station capture after the back transition) + trimmed airplane-mode / loiter power at the plan speed (loiter: coordinated-turn induced-drag increase), summed item by item over buildMission's plan; verified against full flown plans (every plan on tilt-2p2, the reference plan on all three); feasibility with the battery model (sag, temperature; −10 °C pack cold-soaked with self-heating, cold powers trimmed at −10 °C)

**G6 composed plan energies and feasibility (20 % reserve)**

| plan | design | energy Wh | time min | VTOL share | counts (TO/front/back/land) | 15 °C | −10 °C cold-soaked | notes |
|---|---|---|---|---|---|---|---|---|
| reference | ref | 188.2 | 46.2 | 11 % | 1/1/1/1 | ✓ +48 % | ✓ +29 % | — |
| reference | wingtip-tilt | 194.5 | 46.2 | 12 % | 1/1/1/1 | ✓ +42 % | ✓ +23 % | — |
| reference | wide-booms | 188.5 | 46.2 | 12 % | 1/1/1/1 | ✓ +48 % | ✓ +29 % | — |
| reference | long-front-arm | 188.8 | 46.2 | 11 % | 1/1/1/1 | ✓ +48 % | ✓ +28 % | — |
| reference | short-pods | 189.6 | 46.2 | 11 % | 1/1/1/1 | ✓ +48 % | ✓ +29 % | — |
| reference | underslung-lift | 188.0 | 46.2 | 11 % | 1/1/1/1 | ✓ +49 % | ✓ +29 % | — |
| reference | canted-lift | 188.5 | 46.2 | 12 % | 1/1/1/1 | ✓ +48 % | ✓ +28 % | — |
| reference | low-boom | 191.5 | 46.2 | 12 % | 1/1/1/1 | ✓ +45 % | ✓ +26 % | — |
| reference | swap-pusher | 184.4 | 46.2 | 11 % | 1/1/1/1 | ✓ +52 % | ✓ +32 % | — |
| reference | tailboom-bars | 188.2 | 46.2 | 11 % | 1/1/1/1 | ✓ +48 % | ✓ +29 % | — |
| reference | collective-shaft | 197.4 | 46.2 | 12 % | 1/1/1/1 | ✓ +40 % | ✓ +20 % | — |
| short-hop | ref | 80.0 | 12.1 | 56 % | 2/2/2/2 | ✓ +249 % | ✓ +217 % | — |
| short-hop | wingtip-tilt | 84.0 | 12.1 | 57 % | 2/2/2/2 | ✓ +230 % | ✓ +200 % | — |
| short-hop | wide-booms | 80.5 | 12.1 | 56 % | 2/2/2/2 | ✓ +247 % | ✓ +216 % | — |
| short-hop | long-front-arm | 80.4 | 12.1 | 56 % | 2/2/2/2 | ✓ +247 % | ✓ +216 % | — |
| short-hop | short-pods | 78.4 | 12.1 | 54 % | 2/2/2/2 | ✓ +258 % | ✓ +225 % | — |
| short-hop | underslung-lift | 79.6 | 12.1 | 56 % | 2/2/2/2 | ✓ +251 % | ✓ +220 % | — |
| short-hop | canted-lift | 80.6 | 12.1 | 56 % | 2/2/2/2 | ✓ +246 % | ✓ +215 % | — |
| short-hop | low-boom | 80.7 | 12.1 | 55 % | 2/2/2/2 | ✓ +245 % | ✓ +214 % | — |
| short-hop | swap-pusher | 77.0 | 12.1 | 55 % | 2/2/2/2 | ✓ +264 % | ✓ +231 % | — |
| short-hop | tailboom-bars | 79.7 | 12.1 | 56 % | 2/2/2/2 | ✓ +250 % | ✓ +219 % | — |
| short-hop | collective-shaft | 85.7 | 12.1 | 57 % | 2/2/2/2 | ✓ +223 % | ✓ +193 % | — |
| delivery | ref | 109.2 | 15.3 | 61 % | 3/3/3/3 | ✓ +156 % | ✓ +135 % | — |
| delivery | wingtip-tilt | 114.8 | 15.3 | 62 % | 3/3/3/3 | ✓ +142 % | ✓ +123 % | — |
| delivery | wide-booms | 109.8 | 15.3 | 62 % | 3/3/3/3 | ✓ +154 % | ✓ +134 % | — |
| delivery | long-front-arm | 109.7 | 15.3 | 61 % | 3/3/3/3 | ✓ +155 % | ✓ +134 % | — |
| delivery | short-pods | 106.6 | 15.3 | 60 % | 3/3/3/3 | ✓ +164 % | ✓ +142 % | — |
| delivery | underslung-lift | 108.5 | 15.3 | 61 % | 3/3/3/3 | ✓ +158 % | ✓ +137 % | — |
| delivery | canted-lift | 110.1 | 15.3 | 62 % | 3/3/3/3 | ✓ +154 % | ✓ +133 % | — |
| delivery | low-boom | 109.9 | 15.1 | 61 % | 3/3/3/3 | ✓ +154 % | ✓ +133 % | — |
| delivery | swap-pusher | 104.9 | 15.2 | 61 % | 3/3/3/3 | ✓ +167 % | ✓ +146 % | — |
| delivery | tailboom-bars | 108.7 | 15.3 | 61 % | 3/3/3/3 | ✓ +157 % | ✓ +137 % | — |
| delivery | collective-shaft | 117.2 | 15.2 | 62 % | 3/3/3/3 | ✓ +136 % | ✓ +118 % | — |
| inspection | ref | 195.5 | 19.7 | 79 % | 1/4/4/1 | ✓ +43 % | ✓ +36 % | — |
| inspection | wingtip-tilt | 207.6 | 19.6 | 79 % | 1/4/4/1 | ✓ +34 % | ✓ +27 % | — |
| inspection | wide-booms | 196.7 | 19.7 | 79 % | 1/4/4/1 | ✓ +42 % | ✓ +35 % | — |
| inspection | long-front-arm | 196.5 | 19.7 | 79 % | 1/4/4/1 | ✓ +42 % | ✓ +35 % | — |
| inspection | short-pods | 188.3 | 19.7 | 78 % | 1/4/4/1 | ✓ +49 % | ✓ +41 % | — |
| inspection | underslung-lift | 194.0 | 19.7 | 78 % | 1/4/4/1 | ✓ +44 % | ✓ +37 % | — |
| inspection | canted-lift | 197.5 | 19.7 | 79 % | 1/4/4/1 | ✓ +41 % | ✓ +34 % | — |
| inspection | low-boom | 197.5 | 19.5 | 79 % | 1/4/4/1 | ✓ +41 % | ✓ +34 % | — |
| inspection | swap-pusher | 188.4 | 19.5 | 78 % | 1/4/4/1 | ✓ +49 % | ✓ +41 % | — |
| inspection | tailboom-bars | 194.3 | 19.7 | 79 % | 1/4/4/1 | ✓ +44 % | ✓ +37 % | — |
| inspection | collective-shaft | 212.0 | 19.6 | 79 % | 1/4/4/1 | ✓ +31 % | ✓ +25 % | — |
| survey | ref | 219.0 | 61.1 | 9 % | 1/1/1/1 | ✓ +27 % | ✓ +11 % | — |
| survey | wingtip-tilt | 233.4 | 61.1 | 9 % | 1/1/1/1 | ✓ +19 % | ✓ +2 % | — |
| survey | wide-booms | 221.1 | 61.1 | 9 % | 1/1/1/1 | ✓ +26 % | ✓ +10 % | — |
| survey | long-front-arm | 221.4 | 61.1 | 9 % | 1/1/1/1 | ✓ +26 % | ✓ +10 % | — |
| survey | short-pods | 219.3 | 61.1 | 8 % | 1/1/1/1 | ✓ +28 % | ✓ +12 % | — |
| survey | underslung-lift | 218.8 | 61.1 | 9 % | 1/1/1/1 | ✓ +28 % | ✓ +12 % | — |
| survey | canted-lift | 219.3 | 61.1 | 9 % | 1/1/1/1 | ✓ +27 % | ✓ +11 % | — |
| survey | low-boom | 224.5 | 61.1 | 9 % | 1/1/1/1 | ✓ +24 % | ✓ +8 % | — |
| survey | swap-pusher | 212.5 | 61.1 | 9 % | 1/1/1/1 | ✓ +32 % | ✓ +15 % | — |
| survey | tailboom-bars | 219.1 | 61.1 | 9 % | 1/1/1/1 | ✓ +27 % | ✓ +11 % | — |
| survey | collective-shaft | 234.3 | 61.1 | 9 % | 1/1/1/1 | ✓ +18 % | ✗ -0 % | — |
| dash | ref | 201.6 | 31.3 | 11 % | 1/1/1/1 | ✓ +39 % | ✓ +20 % | — |
| dash | wingtip-tilt | 206.7 | 31.3 | 11 % | 1/1/1/1 | ✓ +34 % | ✓ +16 % | — |
| dash | wide-booms | 201.4 | 31.3 | 11 % | 1/1/1/1 | ✓ +39 % | ✓ +20 % | — |
| dash | long-front-arm | 202.0 | 31.3 | 11 % | 1/1/1/1 | ✓ +38 % | ✓ +20 % | — |
| dash | short-pods | 206.6 | 31.3 | 10 % | 1/1/1/1 | ✓ +36 % | ✓ +18 % | — |
| dash | underslung-lift | 201.5 | 31.3 | 11 % | 1/1/1/1 | ✓ +39 % | ✓ +20 % | — |
| dash | canted-lift | 202.0 | 31.3 | 11 % | 1/1/1/1 | ✓ +38 % | ✓ +19 % | — |
| dash | low-boom | 205.2 | 31.3 | 11 % | 1/1/1/1 | ✓ +36 % | ✓ +18 % | — |
| dash | swap-pusher | 198.0 | 31.3 | 11 % | 1/1/1/1 | ✓ +42 % | ✓ +22 % | — |
| dash | tailboom-bars | 201.7 | 31.3 | 11 % | 1/1/1/1 | ✓ +39 % | ✓ +20 % | — |
| dash | collective-shaft | 212.5 | 31.3 | 11 % | 1/1/1/1 | ✓ +30 % | ✓ +12 % | — |
| go-around | ref | 192.2 | 47.0 | 12 % | 1/2/2/1 | ✓ +45 % | ✓ +26 % | — |
| go-around | wingtip-tilt | 198.7 | 47.0 | 13 % | 1/2/2/1 | ✓ +39 % | ✓ +21 % | — |
| go-around | wide-booms | 192.5 | 47.0 | 12 % | 1/2/2/1 | ✓ +45 % | ✓ +26 % | — |
| go-around | long-front-arm | 192.8 | 47.0 | 12 % | 1/2/2/1 | ✓ +45 % | ✓ +26 % | — |
| go-around | short-pods | 193.7 | 47.0 | 12 % | 1/2/2/1 | ✓ +45 % | ✓ +26 % | — |
| go-around | underslung-lift | 192.1 | 47.0 | 12 % | 1/2/2/1 | ✓ +45 % | ✓ +27 % | — |
| go-around | canted-lift | 192.6 | 47.0 | 13 % | 1/2/2/1 | ✓ +45 % | ✓ +26 % | — |
| go-around | low-boom | 195.6 | 46.9 | 12 % | 1/2/2/1 | ✓ +42 % | ✓ +24 % | — |
| go-around | swap-pusher | 188.4 | 46.9 | 12 % | 1/2/2/1 | ✓ +49 % | ✓ +29 % | — |
| go-around | tailboom-bars | 192.2 | 47.0 | 12 % | 1/2/2/1 | ✓ +45 % | ✓ +27 % | — |
| go-around | collective-shaft | 201.7 | 47.0 | 13 % | 1/2/2/1 | ✓ +37 % | ✓ +18 % | — |
| max-range | ref | 278.6 | 80.1 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | wingtip-tilt | 276.2 | 74.7 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -13 % | — |
| max-range | wide-booms | 278.2 | 79.7 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | long-front-arm | 278.6 | 79.7 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | short-pods | 280.1 | 81.1 | 7 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | underslung-lift | 278.8 | 80.2 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | canted-lift | 278.3 | 79.9 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -13 % | — |
| max-range | low-boom | 278.2 | 77.9 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -13 % | — |
| max-range | swap-pusher | 279.7 | 83.6 | 7 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | tailboom-bars | 278.6 | 80.1 | 8 % | 1/1/1/1 | ✓ +0 % | ✗ -12 % | — |
| max-range | collective-shaft | 275.5 | 74.2 | 9 % | 1/1/1/1 | ✓ +0 % | ✗ -15 % | — |
| hover-only | ref | 279.7 | 14.5 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -1 % | — |
| hover-only | wingtip-tilt | 276.5 | 13.4 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -0 % | — |
| hover-only | wide-booms | 278.4 | 14.4 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -0 % | — |
| hover-only | long-front-arm | 281.1 | 14.5 | 100 % | 1/0/0/1 | ✓ +0 % | ✗ -1 % | — |
| hover-only | short-pods | 280.3 | 15.4 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -1 % | — |
| hover-only | underslung-lift | 280.0 | 14.7 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -1 % | — |
| hover-only | canted-lift | 279.7 | 14.4 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -1 % | — |
| hover-only | low-boom | 278.6 | 14.2 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -1 % | — |
| hover-only | swap-pusher | 280.2 | 15.0 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -1 % | — |
| hover-only | tailboom-bars | 280.8 | 14.7 | 100 % | 1/0/0/1 | ✓ +0 % | ✗ -1 % | — |
| hover-only | collective-shaft | 275.6 | 13.0 | 100 % | 1/0/0/1 | ✓ +1 % | ✗ -0 % | — |

**G6 segment energies (flown basis, calm 15 °C, energy sensors, seed 0)**

| design | take-off Wh (s) | hover W | front Wh (to steady cruise) | back Wh | station capture Wh (s) | landing Wh (s) | cruise W at V_d | Wh/km at V_d | front / back distance m |
|---|---|---|---|---|---|---|---|---|---|
| ref | 6.16 (18.0) | 1159 | 2.31 | 0.67 | 2.37 (7.3) | 9.69 (33.2) | 222.2 | 3.63 | 55 / 92 |
| wingtip-tilt | 6.56 (17.9) | 1246 | 2.41 | 0.70 | 2.46 (7.1) | 10.43 (33.4) | 228.6 | 3.74 | 55 / 91 |
| wide-booms | 6.20 (18.0) | 1166 | 2.32 | 0.66 | 2.43 (7.5) | 9.76 (33.2) | 222.4 | 3.63 | 55 / 92 |
| long-front-arm | 6.20 (18.0) | 1164 | 2.33 | 0.67 | 2.40 (7.4) | 9.73 (33.1) | 222.8 | 3.64 | 55 / 92 |
| short-pods | 5.85 (18.0) | 1098 | 2.29 | 0.63 | 2.22 (7.3) | 9.19 (33.3) | 225.4 | 3.68 | 55 / 90 |
| underslung-lift | 6.08 (18.0) | 1146 | 2.31 | 0.66 | 2.34 (7.3) | 9.59 (33.2) | 222.2 | 3.63 | 55 / 93 |
| canted-lift | 6.23 (18.0) | 1172 | 2.39 | 0.66 | 2.40 (7.4) | 9.80 (33.2) | 222.2 | 3.63 | 55 / 92 |
| low-boom | 6.28 (18.1) | 1181 | 2.37 | 0.70 | 1.94 (5.9) | 9.90 (33.0) | 225.9 | 3.69 | 55 / 83 |
| swap-pusher | 5.92 (18.0) | 1122 | 2.10 | 0.83 | 1.89 (6.0) | 9.31 (33.1) | 218.1 | 3.56 | 55 / 85 |
| tailboom-bars | 6.10 (18.0) | 1150 | 2.29 | 0.65 | 2.35 (7.3) | 9.62 (33.1) | 222.4 | 3.63 | 55 / 93 |
| collective-shaft | 6.76 (18.0) | 1273 | 2.52 | 0.70 | 2.53 (7.1) | 10.62 (32.8) | 231.7 | 3.79 | 55 / 90 |

**G6 verification: composed vs full flown plan (flag > 2 %)**

| plan | design | composed Wh | flown Wh | error % | composed / flown min | within tolerance |
|---|---|---|---|---|---|---|
| reference | ref | 188.2 | 188.4 | -0.11 | 46.2 / 46.2 | ✓ |
| short-hop | ref | 80.0 | 80.5 | -0.62 | 12.1 / 12.1 | ✓ |
| delivery | ref | 109.2 | 107.9 | 1.16 | 15.3 / 15.1 | ✓ |
| inspection | ref | 195.5 | 195.6 | -0.03 | 19.7 / 19.7 | ✓ |
| survey | ref | 219.0 | 220.3 | -0.56 | 61.1 / 61.1 | ✓ |
| dash | ref | 201.6 | 201.7 | -0.05 | 31.3 / 31.3 | ✓ |
| go-around | ref | 192.2 | 191.8 | 0.22 | 47.0 / 46.9 | ✓ |
| max-range | ref | 278.6 | 277.8 | 0.27 | 80.1 / 80.0 | ✓ |
| hover-only | ref | 279.7 | 278.3 | 0.53 | 14.5 / 14.5 | ✓ |
| reference | wingtip-tilt | 194.5 | 194.8 | -0.11 | 46.2 / 46.2 | ✓ |
| reference | wide-booms | 188.5 | 188.7 | -0.11 | 46.2 / 46.2 | ✓ |
| reference | long-front-arm | 188.8 | 189.0 | -0.11 | 46.2 / 46.2 | ✓ |
| reference | short-pods | 189.6 | 189.8 | -0.08 | 46.2 / 46.2 | ✓ |
| reference | underslung-lift | 188.0 | 188.2 | -0.11 | 46.2 / 46.2 | ✓ |
| reference | canted-lift | 188.5 | 188.7 | -0.11 | 46.2 / 46.2 | ✓ |
| reference | low-boom | 191.5 | 191.7 | -0.12 | 46.2 / 46.2 | ✓ |
| reference | swap-pusher | 184.4 | 184.6 | -0.14 | 46.2 / 46.2 | ✓ |
| reference | tailboom-bars | 188.2 | 188.4 | -0.11 | 46.2 / 46.2 | ✓ |
| reference | collective-shaft | 197.4 | 197.6 | -0.11 | 46.2 / 46.2 | ✓ |

**G6 reference mission (45 min cruise at the design speed): trim estimate vs composed vs FLOWN**

| design | trim estimate Wh (source) | composed Wh | flown Wh (status) | trim vs flown % | composed vs flown % |
|---|---|---|---|---|---|
| ref | 188.3 (estimate) | 188.2 | 188.4 (pass) | -0.03 | -0.11 |
| wingtip-tilt | 194.8 (estimate) | 194.5 | 194.8 (pass) | 0.00 | -0.11 |
| wide-booms | 188.6 (estimate) | 188.5 | 188.7 (pass) | -0.04 | -0.11 |
| long-front-arm | 188.9 (estimate) | 188.8 | 189.0 (pass) | -0.03 | -0.11 |
| short-pods | 189.7 (estimate) | 189.6 | 189.8 (pass) | -0.03 | -0.08 |
| underslung-lift | 188.2 (estimate) | 188.0 | 188.2 (pass) | -0.02 | -0.11 |
| canted-lift | 188.6 (estimate) | 188.5 | 188.7 (pass) | -0.06 | -0.11 |
| low-boom | 191.6 (estimate) | 191.5 | 191.7 (pass) | -0.07 | -0.12 |
| swap-pusher | 184.3 (estimate) | 184.4 | 184.6 (pass) | -0.18 | -0.14 |
| tailboom-bars | 188.4 (estimate) | 188.2 | 188.4 (pass) | -0.02 | -0.11 |
| collective-shaft | 197.6 (estimate) | 197.4 | 197.6 (pass) | -0.04 | -0.11 |

The trim estimate is the reference-mission energy of the trade study (tradestudy.evaluatePreset quick path: power curve, estimated transitions, 20 % reserve not included in the energy); the flown value is the full 45-min reference plan flown by this campaign (energy sensors, calm, seed 0). This replaces the stored flown spot checks the trim-vs-flown claim used to rest on (audit G12).

**G6 crossovers: where the energy order of two designs flips (linear in the added quantity)**

| added quantity | pair | crossover | order |
|---|---|---|---|
| extra hover minutes on the reference plan | wide-booms ↔ canted-lift | 0.19 min | canted-lift cheaper below, wide-booms above |
| extra hover minutes on the reference plan | long-front-arm ↔ short-pods | 0.77 min | long-front-arm cheaper below, short-pods above |
| extra hover minutes on the reference plan | short-pods ↔ canted-lift | 0.93 min | canted-lift cheaper below, short-pods above |
| extra hover minutes on the reference plan | wide-booms ↔ short-pods | 0.99 min | wide-booms cheaper below, short-pods above |
| extra hover minutes on the reference plan | ref ↔ short-pods | 1.42 min | ref cheaper below, short-pods above |
| extra hover minutes on the reference plan | short-pods ↔ tailboom-bars | 1.67 min | tailboom-bars cheaper below, short-pods above |
| extra hover minutes on the reference plan | short-pods ↔ underslung-lift | 1.96 min | underslung-lift cheaper below, short-pods above |
| extra hover minutes on the reference plan | long-front-arm ↔ canted-lift | 2.30 min | canted-lift cheaper below, long-front-arm above |
| extra hover minutes on the reference plan | wide-booms ↔ long-front-arm | 7.88 min | wide-booms cheaper below, long-front-arm above |
| extra hover minutes on the reference plan | short-pods ↔ swap-pusher | 12.8 min | swap-pusher cheaper below, short-pods above |
| extra transition pairs on the reference plan | wide-booms ↔ canted-lift | 0.24 pairs | canted-lift cheaper below, wide-booms above |
| extra transition pairs on the reference plan | long-front-arm ↔ canted-lift | 5.06 pairs | canted-lift cheaper below, long-front-arm above |
| extra transition pairs on the reference plan | underslung-lift ↔ tailboom-bars | 5.17 pairs | underslung-lift cheaper below, tailboom-bars above |
| extra transition pairs on the reference plan | short-pods ↔ canted-lift | 7.66 pairs | canted-lift cheaper below, short-pods above |
| extra transition pairs on the reference plan | long-front-arm ↔ short-pods | 9.30 pairs | long-front-arm cheaper below, short-pods above |
| extra transition pairs on the reference plan | wide-booms ↔ short-pods | 14.3 pairs | wide-booms cheaper below, short-pods above |
| extra transition pairs on the reference plan | ref ↔ short-pods | 20.2 pairs | ref cheaper below, short-pods above |
| extra transition pairs on the reference plan | short-pods ↔ underslung-lift | 24.2 pairs | underslung-lift cheaper below, short-pods above |
| extra transition pairs on the reference plan | short-pods ↔ tailboom-bars | 37.6 pairs | tailboom-bars cheaper below, short-pods above |
| cruise distance after the reference VTOL segments | short-pods ↔ swap-pusher | 2.21 km | short-pods cheaper below, swap-pusher above |
| cruise distance after the reference VTOL segments | wide-booms ↔ long-front-arm | 3.80 km | long-front-arm cheaper below, wide-booms above |
| cruise distance after the reference VTOL segments | short-pods ↔ underslung-lift | 15.5 km | short-pods cheaper below, underslung-lift above |
| cruise distance after the reference VTOL segments | short-pods ↔ tailboom-bars | 16.8 km | short-pods cheaper below, tailboom-bars above |
| cruise distance after the reference VTOL segments | long-front-arm ↔ canted-lift | 17.0 km | long-front-arm cheaper below, canted-lift above |
| cruise distance after the reference VTOL segments | ref ↔ short-pods | 19.0 km | short-pods cheaper below, ref above |
| cruise distance after the reference VTOL segments | wide-booms ↔ short-pods | 23.2 km | short-pods cheaper below, wide-booms above |
| cruise distance after the reference VTOL segments | short-pods ↔ canted-lift | 24.4 km | short-pods cheaper below, canted-lift above |
| cruise distance after the reference VTOL segments | long-front-arm ↔ short-pods | 26.2 km | short-pods cheaper below, long-front-arm above |
| cruise distance after the reference VTOL segments | wide-booms ↔ canted-lift | 41.1 km | wide-booms cheaper below, canted-lift above |
| cruise distance after the reference VTOL segments | ref ↔ tailboom-bars | 48.0 km | tailboom-bars cheaper below, ref above |
| cruise distance after the reference VTOL segments | canted-lift ↔ tailboom-bars | 126.0 km | tailboom-bars cheaper below, canted-lift above |
| cruise distance after the reference VTOL segments | ref ↔ underslung-lift | 148.4 km | underslung-lift cheaper below, ref above |
| cruise distance after the reference VTOL segments | underslung-lift ↔ canted-lift | 368.1 km | underslung-lift cheaper below, canted-lift above |

Slopes: hover minute = P_H/60; transition pair = E_front + E_back + P_H × gate wait; cruise distance = P_cruise(V_d)/(3.6 V_d) from zero cruise. Ranges: ≤ 120 min, ≤ 200 pairs, ≤ 1000 km.

## G7 — Temperature and elevation

*How do hot / cold / high conditions change power, thrust margin, endurance and pack temperature, and does every design still fly?*

Method: trim: quick evaluatePreset at ISA density for the surface temperature and elevation; endurance with the pack isothermal at ambient (the trade study's estimate — G13 has the self-heating thermal model); peak pack temperature over a full-endurance mission (enduranceThermal); flown: transition-test at the corners, calm + 6.5 m/s 90°

**G7 trim detail**

| condition | design | hover W | cruise W | T/W | cell A / rating | endurance min | ref. mission Wh | margin % | peak pack °C (full-endurance mission) | V_s m/s | fails |
|---|---|---|---|---|---|---|---|---|---|---|---|
| -10 °C 0 m | ref | 1104 | 229 | 1.48 ✗ | 31.5/45 | 45.5 | 192.9 | 6 | -0.6 | 10.8 | SKY3-009a |
| -10 °C 1000 m | ref | 1165 | 220 | 1.42 ✗ | 30.9/45 | 41.7 | 187.2 | -1 | -0.3 | 11.5 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | ref | 1231 | 214 | 1.34 ✗ | 29.2/45 | 37.0 | 183.8 | -9 | 0.2 | 12.2 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | ref | 1304 | 211 | 1.26 ✗ | 27.5/45 | 32.4 | 182.8 | -18 | 0.8 | 13.0 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | ref | 1122 | 226 | 1.65 ✗ | 35.5/45 | 58.7 | 190.9 | 32 | 7.3 | 11.1 | SKY3-009a |
| 0 °C 1000 m | ref | 1185 | 218 | 1.55 ✗ | 33.6/45 | 59.5 | 185.9 | 34 | 7.5 | 11.7 | SKY3-009a |
| 0 °C 2000 m | ref | 1252 | 213 | 1.46 ✗ | 31.6/45 | 58.6 | 183.2 | 32 | 7.9 | 12.4 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | ref | 1326 | 210 | 1.36 ✗ | 29.6/45 | 55.1 | 183.0 | 26 | 8.5 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | ref | 1150 | 222 | 1.83 | 39.2/45 | 65.3 | 188.3 | 45 | 20.1 | 11.3 | — |
| 15 °C 1000 m | ref | 1214 | 215 | 1.71 ✗ | 36.7/45 | 66.4 | 184.4 | 47 | 20.3 | 12.1 | SKY3-009a |
| 15 °C 2000 m | ref | 1283 | 211 | 1.59 ✗ | 34.3/45 | 66.4 | 182.8 | 47 | 20.6 | 12.8 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | ref | 1359 | 210 | 1.48 ✗ | 31.9/45 | 65.4 | 183.6 | 45 | 21.0 | 13.6 | SKY3-008 SKY3-009a |
| 25 °C 0 m | ref | 1167 | 220 | 1.91 | 40.9/45 | 68.7 | 187.0 | 52 | 29.1 | 11.5 | — |
| 25 °C 1000 m | ref | 1232 | 214 | 1.78 ✗ | 38.2/45 | 69.6 | 183.7 | 54 | 29.3 | 12.3 | SKY3-009a |
| 25 °C 2000 m | ref | 1303 | 211 | 1.65 ✗ | 35.5/45 | 69.5 | 182.8 | 53 | 29.6 | 13.0 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | ref | 1380 | 211 | 1.52 ✗ | 32.9/45 | 68.3 | 184.3 | 51 | 29.9 | 13.9 | SKY3-008 SKY3-009a |
| 40 °C 0 m | ref | 1194 | 217 | 1.97 | 41.7/45 | 72.3 | 185.4 | 59 | 43.1 | 11.8 | — |
| 40 °C 1000 m | ref | 1260 | 212 | 1.85 | 39.7/45 | 73.0 | 183.1 | 60 | 43.2 | 12.6 | — |
| 40 °C 2000 m | ref | 1333 | 210 | 1.71 ✗ | 36.7/45 | 72.6 | 183.1 | 59 | 43.4 | 13.3 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | ref | 1412 | 212 | 1.57 ✗ | 33.8/45 | 70.9 | 185.7 | 56 | 43.7 | 14.3 | SKY3-008 SKY3-009a |
| -10 °C 0 m | wingtip-tilt | 1185 | 236 | 1.41 ✗ | 31.5/45 | 37.3 | 199.0 | -10 | 0.3 | 11.4 | SKY3-001 SKY3-009a |
| -10 °C 1000 m | wingtip-tilt | 1251 | 227 | 1.35 ✗ | 30.9/45 | 33.3 | 193.7 | -17 | 0.7 | 12.1 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 2000 m | wingtip-tilt | 1322 | 221 | 1.28 ✗ | 29.2/45 | 29.7 | 190.9 | -23 | 1.3 | 12.9 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | wingtip-tilt | 1400 | 218 | 1.20 ✗ | 27.5/45 | 25.1 | 190.4 | -31 | 2.0 | 13.7 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | wingtip-tilt | 1205 | 232 | 1.57 ✗ | 35.5/45 | 55.3 | 197.1 | 26 | 8.0 | 11.7 | SKY3-009a |
| 0 °C 1000 m | wingtip-tilt | 1272 | 225 | 1.48 ✗ | 33.6/45 | 54.4 | 192.6 | 24 | 8.4 | 12.3 | SKY3-008 SKY3-009a |
| 0 °C 2000 m | wingtip-tilt | 1345 | 220 | 1.39 ✗ | 31.6/45 | 51.7 | 190.5 | 19 | 8.9 | 13.1 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | wingtip-tilt | 1424 | 218 | 1.30 ✗ | 29.6/45 | 46.0 | 190.8 | 9 | 9.5 | 13.9 | SKY3-008 SKY3-009a |
| 15 °C 0 m | wingtip-tilt | 1235 | 229 | 1.74 ✗ | 39.2/45 | 62.1 | 194.8 | 39 | 20.7 | 11.9 | SKY3-009a |
| 15 °C 1000 m | wingtip-tilt | 1303 | 222 | 1.63 ✗ | 36.7/45 | 62.8 | 191.3 | 40 | 20.9 | 12.6 | SKY3-008 SKY3-009a |
| 15 °C 2000 m | wingtip-tilt | 1378 | 219 | 1.52 ✗ | 34.3/45 | 62.5 | 190.3 | 40 | 21.3 | 13.4 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | wingtip-tilt | 1459 | 219 | 1.40 ✗ | 31.9/45 | 61.1 | 191.8 | 37 | 21.8 | 14.4 | SKY3-008 SKY3-009a |
| 25 °C 0 m | wingtip-tilt | 1254 | 227 | 1.82 | 40.9/45 | 65.4 | 193.5 | 45 | 29.6 | 12.1 | — |
| 25 °C 1000 m | wingtip-tilt | 1324 | 221 | 1.70 ✗ | 38.2/45 | 65.9 | 190.8 | 47 | 29.8 | 12.9 | SKY3-008 SKY3-009a |
| 25 °C 2000 m | wingtip-tilt | 1400 | 218 | 1.57 ✗ | 35.5/45 | 65.5 | 190.4 | 46 | 30.1 | 13.7 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | wingtip-tilt | 1482 | 219 | 1.45 ✗ | 32.9/45 | 64.0 | 192.8 | 43 | 30.5 | 14.6 | SKY3-008 SKY3-009a |
| 40 °C 0 m | wingtip-tilt | 1282 | 224 | 1.88 | 41.7/45 | 68.9 | 192.1 | 52 | 43.4 | 12.5 | — |
| 40 °C 1000 m | wingtip-tilt | 1353 | 220 | 1.77 ✗ | 39.7/45 | 69.1 | 190.4 | 53 | 43.6 | 13.2 | SKY3-008 SKY3-009a |
| 40 °C 2000 m | wingtip-tilt | 1431 | 218 | 1.63 ✗ | 36.7/45 | 68.4 | 191.0 | 51 | 43.8 | 14.0 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | wingtip-tilt | 1516 | 221 | 1.49 ✗ | 33.8/45 | 66.3 | 194.8 | 47 | 44.2 | 14.9 | SKY3-008 SKY3-009a |
| -10 °C 0 m | wide-booms | 1111 | 230 | 1.47 ✗ | 31.5/45 | 44.8 | 193.1 | 5 | -0.5 | 10.9 | SKY3-001 SKY3-009a |
| -10 °C 1000 m | wide-booms | 1173 | 220 | 1.41 ✗ | 30.9/45 | 41.0 | 187.5 | -2 | -0.2 | 11.5 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | wide-booms | 1240 | 214 | 1.33 ✗ | 29.2/45 | 36.2 | 184.2 | -11 | 0.2 | 12.4 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | wide-booms | 1313 | 211 | 1.25 ✗ | 27.5/45 | 31.7 | 183.4 | -19 | 0.9 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | wide-booms | 1130 | 226 | 1.64 ✗ | 35.5/45 | 58.5 | 191.1 | 32 | 7.4 | 11.1 | SKY3-009a |
| 0 °C 1000 m | wide-booms | 1193 | 218 | 1.55 ✗ | 33.6/45 | 59.2 | 186.2 | 34 | 7.6 | 11.8 | SKY3-009a |
| 0 °C 2000 m | wide-booms | 1261 | 213 | 1.45 ✗ | 31.6/45 | 58.0 | 183.7 | 31 | 8.0 | 12.6 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | wide-booms | 1335 | 211 | 1.36 ✗ | 29.6/45 | 54.5 | 183.6 | 25 | 8.6 | 13.4 | SKY3-008 SKY3-009a |
| 15 °C 0 m | wide-booms | 1158 | 222 | 1.82 | 39.2/45 | 65.2 | 188.6 | 45 | 20.2 | 11.4 | — |
| 15 °C 1000 m | wide-booms | 1222 | 216 | 1.70 ✗ | 36.7/45 | 66.1 | 184.8 | 47 | 20.4 | 12.1 | SKY3-009a |
| 15 °C 2000 m | wide-booms | 1292 | 212 | 1.58 ✗ | 34.3/45 | 66.1 | 183.4 | 47 | 20.7 | 12.9 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | wide-booms | 1368 | 211 | 1.47 ✗ | 31.9/45 | 65.0 | 184.3 | 45 | 21.1 | 13.6 | SKY3-008 SKY3-009a |
| 25 °C 0 m | wide-booms | 1176 | 220 | 1.90 | 40.9/45 | 68.5 | 187.3 | 52 | 29.2 | 11.6 | — |
| 25 °C 1000 m | wide-booms | 1241 | 214 | 1.77 ✗ | 38.2/45 | 69.3 | 184.2 | 53 | 29.3 | 12.3 | SKY3-009a |
| 25 °C 2000 m | wide-booms | 1312 | 211 | 1.64 ✗ | 35.5/45 | 69.2 | 183.4 | 53 | 29.6 | 13.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | wide-booms | 1390 | 211 | 1.52 ✗ | 32.9/45 | 67.9 | 185.0 | 50 | 30.0 | 13.9 | SKY3-008 SKY3-009a |
| 40 °C 0 m | wide-booms | 1202 | 217 | 1.96 | 41.7/45 | 72.0 | 185.8 | 59 | 43.1 | 11.9 | — |
| 40 °C 1000 m | wide-booms | 1269 | 213 | 1.85 | 39.7/45 | 72.7 | 183.6 | 60 | 43.2 | 12.6 | — |
| 40 °C 2000 m | wide-booms | 1342 | 211 | 1.70 ✗ | 36.7/45 | 72.2 | 183.7 | 59 | 43.4 | 13.4 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | wide-booms | 1421 | 212 | 1.56 ✗ | 33.8/45 | 70.4 | 186.5 | 55 | 43.7 | 14.3 | SKY3-008 SKY3-009a |
| -10 °C 0 m | long-front-arm | 1109 | 230 | 1.47 ✗ | 31.5/45 | 44.9 | 193.4 | 5 | -0.6 | 11.0 | SKY3-001 SKY3-009a |
| -10 °C 1000 m | long-front-arm | 1170 | 221 | 1.41 ✗ | 30.9/45 | 41.2 | 187.8 | -2 | -0.3 | 11.6 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | long-front-arm | 1237 | 215 | 1.33 ✗ | 29.2/45 | 36.4 | 184.5 | -11 | 0.2 | 12.4 | SKY3-001 SKY3-009a |
| -10 °C 3000 m | long-front-arm | 1310 | 212 | 1.25 ✗ | 27.5/45 | 31.9 | 183.6 | -19 | 0.9 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | long-front-arm | 1128 | 227 | 1.64 ✗ | 35.5/45 | 58.4 | 191.4 | 32 | 7.4 | 11.2 | SKY3-009a |
| 0 °C 1000 m | long-front-arm | 1190 | 219 | 1.54 ✗ | 33.6/45 | 59.2 | 186.5 | 33 | 7.6 | 11.9 | SKY3-009a |
| 0 °C 2000 m | long-front-arm | 1258 | 213 | 1.45 ✗ | 31.6/45 | 58.0 | 183.9 | 31 | 8.0 | 12.6 | SKY3-009a |
| 0 °C 3000 m | long-front-arm | 1332 | 211 | 1.35 ✗ | 29.6/45 | 54.5 | 183.8 | 25 | 8.6 | 13.4 | SKY3-008 SKY3-009a |
| 15 °C 0 m | long-front-arm | 1155 | 223 | 1.81 | 39.2/45 | 65.1 | 188.9 | 45 | 20.2 | 11.5 | — |
| 15 °C 1000 m | long-front-arm | 1219 | 216 | 1.70 ✗ | 36.7/45 | 66.0 | 185.1 | 47 | 20.4 | 12.2 | SKY3-009a |
| 15 °C 2000 m | long-front-arm | 1289 | 212 | 1.58 ✗ | 34.3/45 | 66.0 | 183.6 | 47 | 20.7 | 12.9 | SKY3-009a |
| 15 °C 3000 m | long-front-arm | 1365 | 211 | 1.46 ✗ | 31.9/45 | 64.9 | 184.5 | 45 | 21.1 | 13.8 | SKY3-008 SKY3-009a |
| 25 °C 0 m | long-front-arm | 1173 | 221 | 1.90 | 40.9/45 | 68.4 | 187.6 | 51 | 29.2 | 11.7 | — |
| 25 °C 1000 m | long-front-arm | 1238 | 215 | 1.77 ✗ | 38.2/45 | 69.2 | 184.4 | 53 | 29.3 | 12.4 | SKY3-009a |
| 25 °C 2000 m | long-front-arm | 1309 | 212 | 1.64 ✗ | 35.5/45 | 69.1 | 183.6 | 53 | 29.6 | 13.2 | SKY3-009a |
| 25 °C 3000 m | long-front-arm | 1386 | 212 | 1.51 ✗ | 32.9/45 | 67.8 | 185.2 | 50 | 29.9 | 14.1 | SKY3-008 SKY3-009a |
| 40 °C 0 m | long-front-arm | 1199 | 218 | 1.96 | 41.7/45 | 72.0 | 186.0 | 58 | 43.1 | 12.0 | — |
| 40 °C 1000 m | long-front-arm | 1266 | 213 | 1.84 | 39.7/45 | 72.6 | 183.8 | 59 | 43.2 | 12.7 | — |
| 40 °C 2000 m | long-front-arm | 1339 | 211 | 1.70 ✗ | 36.7/45 | 72.1 | 183.9 | 58 | 43.4 | 13.6 | SKY3-009a |
| 40 °C 3000 m | long-front-arm | 1418 | 213 | 1.56 ✗ | 33.8/45 | 70.4 | 186.7 | 55 | 43.7 | 14.4 | SKY3-008 SKY3-009a |
| -10 °C 0 m | short-pods | 1046 | 234 | 1.53 ✗ | 31.5/45 | 50.1 | 195.0 | 15 | -1.0 | 10.8 | SKY3-009a |
| -10 °C 1000 m | short-pods | 1103 | 223 | 1.48 ✗ | 31.5/45 | 46.9 | 188.3 | 9 | -0.8 | 11.4 | SKY3-009a |
| -10 °C 2000 m | short-pods | 1165 | 215 | 1.42 ✗ | 31.5/45 | 42.6 | 183.7 | 1 | -0.4 | 12.2 | SKY3-001 SKY3-009a |
| -10 °C 3000 m | short-pods | 1233 | 211 | 1.36 ✗ | 31.2/45 | 37.4 | 181.5 | -9 | 0.1 | 13.0 | SKY3-001 SKY3-009a |
| 0 °C 0 m | short-pods | 1064 | 230 | 1.77 ✗ | 40.1/45 | 58.8 | 192.7 | 32 | 7.0 | 11.1 | SKY3-009a |
| 0 °C 1000 m | short-pods | 1122 | 220 | 1.68 ✗ | 38.1/45 | 60.3 | 186.6 | 35 | 7.2 | 11.8 | SKY3-009a |
| 0 °C 2000 m | short-pods | 1185 | 214 | 1.58 ✗ | 36.0/45 | 60.7 | 182.8 | 36 | 7.5 | 12.4 | SKY3-009a |
| 0 °C 3000 m | short-pods | 1254 | 210 | 1.49 ✗ | 33.9/45 | 59.2 | 181.4 | 34 | 7.9 | 13.2 | SKY3-009a |
| 15 °C 0 m | short-pods | 1089 | 225 | 1.99 | 44.8/45 | 65.3 | 189.7 | 45 | 19.9 | 11.3 | — |
| 15 °C 1000 m | short-pods | 1149 | 217 | 1.87 | 42.3/45 | 66.9 | 184.6 | 48 | 20.1 | 12.1 | — |
| 15 °C 2000 m | short-pods | 1214 | 212 | 1.76 ✗ | 39.8/45 | 67.5 | 181.9 | 50 | 20.3 | 12.8 | SKY3-009a |
| 15 °C 3000 m | short-pods | 1285 | 209 | 1.64 ✗ | 37.2/45 | 66.9 | 181.6 | 48 | 20.6 | 13.6 | SKY3-009a |
| 25 °C 0 m | short-pods | 1106 | 223 | 2.06 | 45.0/45 | 68.7 | 188.0 | 52 | 29.0 | 11.6 | — |
| 25 °C 1000 m | short-pods | 1167 | 215 | 1.97 | 44.4/45 | 70.1 | 183.6 | 55 | 29.1 | 12.3 | — |
| 25 °C 2000 m | short-pods | 1233 | 211 | 1.84 | 41.6/45 | 70.6 | 181.5 | 56 | 29.3 | 13.0 | — |
| 25 °C 3000 m | short-pods | 1305 | 209 | 1.71 ✗ | 38.7/45 | 69.8 | 182.0 | 54 | 29.5 | 13.9 | SKY3-009a |
| 40 °C 0 m | short-pods | 1130 | 219 | 2.12 | 45.0/45 | 72.4 | 185.9 | 59 | 42.9 | 11.8 | — |
| 40 °C 1000 m | short-pods | 1192 | 213 | 2.04 | 45.0/45 | 73.6 | 182.5 | 62 | 43.0 | 12.6 | — |
| 40 °C 2000 m | short-pods | 1260 | 210 | 1.93 | 43.4/45 | 73.8 | 181.4 | 62 | 43.2 | 13.3 | — |
| 40 °C 3000 m | short-pods | 1334 | 210 | 1.78 ✗ | 40.2/45 | 72.7 | 182.9 | 59 | 43.4 | 14.3 | SKY3-009a |
| -10 °C 0 m | underslung-lift | 1093 | 229 | 1.48 ✗ | 31.5/45 | 46.6 | 192.7 | 8 | -0.7 | 10.9 | SKY3-009a |
| -10 °C 1000 m | underslung-lift | 1153 | 220 | 1.42 ✗ | 30.9/45 | 42.7 | 187.0 | 1 | -0.4 | 11.5 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | underslung-lift | 1219 | 214 | 1.34 ✗ | 29.2/45 | 38.1 | 183.6 | -7 | 0.0 | 12.3 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | underslung-lift | 1290 | 210 | 1.26 ✗ | 27.5/45 | 33.3 | 182.2 | -16 | 0.7 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | underslung-lift | 1111 | 226 | 1.65 ✗ | 35.5/45 | 58.9 | 190.7 | 33 | 7.2 | 11.1 | SKY3-009a |
| 0 °C 1000 m | underslung-lift | 1173 | 218 | 1.55 ✗ | 33.6/45 | 59.8 | 185.7 | 35 | 7.5 | 11.8 | SKY3-009a |
| 0 °C 2000 m | underslung-lift | 1240 | 213 | 1.46 ✗ | 31.6/45 | 59.3 | 182.9 | 34 | 7.8 | 12.5 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | underslung-lift | 1313 | 210 | 1.36 ✗ | 29.6/45 | 56.0 | 182.3 | 28 | 8.4 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | underslung-lift | 1138 | 222 | 1.83 | 39.2/45 | 65.5 | 188.2 | 46 | 20.1 | 11.4 | — |
| 15 °C 1000 m | underslung-lift | 1201 | 215 | 1.71 ✗ | 36.7/45 | 66.5 | 184.3 | 48 | 20.3 | 12.1 | SKY3-009a |
| 15 °C 2000 m | underslung-lift | 1270 | 211 | 1.59 ✗ | 34.3/45 | 66.7 | 182.4 | 48 | 20.5 | 12.9 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | underslung-lift | 1345 | 210 | 1.48 ✗ | 31.9/45 | 65.8 | 182.9 | 46 | 20.9 | 13.7 | SKY3-008 SKY3-009a |
| 25 °C 0 m | underslung-lift | 1156 | 220 | 1.91 | 40.9/45 | 68.8 | 186.8 | 52 | 29.1 | 11.6 | — |
| 25 °C 1000 m | underslung-lift | 1220 | 214 | 1.78 ✗ | 38.2/45 | 69.7 | 183.6 | 54 | 29.3 | 12.3 | SKY3-009a |
| 25 °C 2000 m | underslung-lift | 1290 | 210 | 1.65 ✗ | 35.5/45 | 69.8 | 182.2 | 54 | 29.5 | 13.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | underslung-lift | 1366 | 210 | 1.52 ✗ | 32.9/45 | 68.7 | 183.6 | 52 | 29.8 | 13.9 | SKY3-008 SKY3-009a |
| 40 °C 0 m | underslung-lift | 1181 | 217 | 1.97 | 41.7/45 | 72.4 | 185.2 | 59 | 43.0 | 11.9 | — |
| 40 °C 1000 m | underslung-lift | 1247 | 212 | 1.85 | 39.7/45 | 73.2 | 182.8 | 61 | 43.2 | 12.6 | — |
| 40 °C 2000 m | underslung-lift | 1319 | 210 | 1.71 ✗ | 36.7/45 | 73.0 | 182.3 | 60 | 43.4 | 13.4 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | underslung-lift | 1397 | 211 | 1.57 ✗ | 33.8/45 | 71.3 | 185.0 | 57 | 43.6 | 14.3 | SKY3-008 SKY3-009a |
| -10 °C 0 m | canted-lift | 1116 | 229 | 1.48 ✗ | 31.5/45 | 44.3 | 193.1 | 4 | -0.5 | 10.8 | SKY3-001 SKY3-009a |
| -10 °C 1000 m | canted-lift | 1178 | 220 | 1.42 ✗ | 30.9/45 | 40.6 | 187.4 | -3 | -0.2 | 11.6 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | canted-lift | 1245 | 214 | 1.34 ✗ | 29.2/45 | 35.8 | 184.0 | -12 | 0.3 | 12.2 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | canted-lift | 1318 | 211 | 1.26 ✗ | 27.5/45 | 31.4 | 183.1 | -20 | 0.9 | 13.0 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | canted-lift | 1135 | 226 | 1.65 ✗ | 35.5/45 | 58.4 | 191.1 | 32 | 7.4 | 11.1 | SKY3-009a |
| 0 °C 1000 m | canted-lift | 1198 | 218 | 1.55 ✗ | 33.6/45 | 59.2 | 186.1 | 33 | 7.6 | 11.7 | SKY3-009a |
| 0 °C 2000 m | canted-lift | 1266 | 213 | 1.46 ✗ | 31.6/45 | 57.8 | 183.5 | 31 | 8.0 | 12.4 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | canted-lift | 1341 | 210 | 1.36 ✗ | 29.6/45 | 54.3 | 183.3 | 24 | 8.6 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | canted-lift | 1163 | 222 | 1.83 | 39.2/45 | 65.1 | 188.6 | 45 | 20.2 | 11.3 | — |
| 15 °C 1000 m | canted-lift | 1227 | 215 | 1.71 ✗ | 36.7/45 | 66.1 | 184.7 | 47 | 20.4 | 12.1 | SKY3-009a |
| 15 °C 2000 m | canted-lift | 1298 | 211 | 1.59 ✗ | 34.3/45 | 66.1 | 183.1 | 47 | 20.7 | 12.8 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | canted-lift | 1374 | 210 | 1.48 ✗ | 31.9/45 | 65.1 | 183.9 | 45 | 21.1 | 13.6 | SKY3-008 SKY3-009a |
| 25 °C 0 m | canted-lift | 1181 | 220 | 1.91 | 40.9/45 | 68.5 | 187.2 | 52 | 29.2 | 11.5 | — |
| 25 °C 1000 m | canted-lift | 1246 | 214 | 1.78 ✗ | 38.2/45 | 69.4 | 184.0 | 53 | 29.4 | 12.3 | SKY3-009a |
| 25 °C 2000 m | canted-lift | 1318 | 211 | 1.65 ✗ | 35.5/45 | 69.2 | 183.1 | 53 | 29.6 | 13.0 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | canted-lift | 1396 | 211 | 1.52 ✗ | 32.9/45 | 68.0 | 184.6 | 51 | 30.0 | 13.8 | SKY3-008 SKY3-009a |
| 40 °C 0 m | canted-lift | 1207 | 217 | 1.97 | 41.7/45 | 72.1 | 185.6 | 59 | 43.1 | 11.8 | — |
| 40 °C 1000 m | canted-lift | 1275 | 212 | 1.85 | 39.7/45 | 72.8 | 183.3 | 60 | 43.2 | 12.5 | — |
| 40 °C 2000 m | canted-lift | 1348 | 210 | 1.71 ✗ | 36.7/45 | 72.3 | 183.3 | 59 | 43.4 | 13.3 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | canted-lift | 1428 | 212 | 1.57 ✗ | 33.8/45 | 70.6 | 186.0 | 55 | 43.7 | 14.3 | SKY3-008 SKY3-009a |
| -10 °C 0 m | low-boom | 1124 | 233 | 1.46 ✗ | 31.5/45 | 42.8 | 196.2 | 1 | -0.3 | 10.9 | SKY3-001 SKY3-009a |
| -10 °C 1000 m | low-boom | 1187 | 224 | 1.40 ✗ | 30.9/45 | 39.2 | 190.4 | -6 | -0.0 | 11.6 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | low-boom | 1254 | 218 | 1.32 ✗ | 29.2/45 | 34.5 | 187.0 | -14 | 0.5 | 12.4 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | low-boom | 1328 | 214 | 1.24 ✗ | 27.5/45 | 30.3 | 186.1 | -22 | 1.2 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | low-boom | 1143 | 230 | 1.63 ✗ | 35.5/45 | 57.3 | 194.1 | 29 | 7.6 | 11.1 | SKY3-009a |
| 0 °C 1000 m | low-boom | 1207 | 222 | 1.54 ✗ | 33.6/45 | 57.9 | 189.1 | 31 | 7.8 | 11.8 | SKY3-009a |
| 0 °C 2000 m | low-boom | 1276 | 216 | 1.44 ✗ | 31.6/45 | 56.3 | 186.5 | 28 | 8.2 | 12.6 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | low-boom | 1351 | 214 | 1.35 ✗ | 29.6/45 | 52.8 | 186.3 | 21 | 8.8 | 13.4 | SKY3-008 SKY3-009a |
| 15 °C 0 m | low-boom | 1171 | 226 | 1.81 | 39.2/45 | 63.9 | 191.6 | 43 | 20.3 | 11.4 | — |
| 15 °C 1000 m | low-boom | 1236 | 219 | 1.69 ✗ | 36.7/45 | 64.8 | 187.7 | 44 | 20.5 | 12.1 | SKY3-009a |
| 15 °C 2000 m | low-boom | 1307 | 215 | 1.57 ✗ | 34.3/45 | 64.8 | 186.1 | 44 | 20.8 | 12.9 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | low-boom | 1384 | 214 | 1.46 ✗ | 31.9/45 | 63.7 | 187.0 | 42 | 21.3 | 13.8 | SKY3-008 SKY3-009a |
| 25 °C 0 m | low-boom | 1189 | 224 | 1.89 | 40.9/45 | 67.2 | 190.2 | 49 | 29.3 | 11.6 | — |
| 25 °C 1000 m | low-boom | 1256 | 218 | 1.76 ✗ | 38.2/45 | 68.0 | 187.0 | 51 | 29.5 | 12.4 | SKY3-009a |
| 25 °C 2000 m | low-boom | 1328 | 214 | 1.63 ✗ | 35.5/45 | 67.9 | 186.1 | 50 | 29.7 | 13.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | low-boom | 1406 | 214 | 1.51 ✗ | 32.9/45 | 66.6 | 187.7 | 48 | 30.1 | 14.0 | SKY3-008 SKY3-009a |
| 40 °C 0 m | low-boom | 1216 | 221 | 1.95 | 41.7/45 | 70.7 | 188.6 | 56 | 43.2 | 11.9 | — |
| 40 °C 1000 m | low-boom | 1284 | 216 | 1.83 | 39.7/45 | 71.3 | 186.4 | 57 | 43.3 | 12.6 | — |
| 40 °C 2000 m | low-boom | 1358 | 214 | 1.69 ✗ | 36.7/45 | 70.9 | 186.4 | 56 | 43.5 | 13.4 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | low-boom | 1438 | 215 | 1.55 ✗ | 33.8/45 | 69.2 | 189.2 | 53 | 43.8 | 14.3 | SKY3-008 SKY3-009a |
| -10 °C 0 m | swap-pusher | 1058 | 225 | 1.51 ✗ | 31.5/45 | 50.8 | 189.0 | 17 | -1.1 | 11.2 | SKY3-009a |
| -10 °C 1000 m | swap-pusher | 1117 | 216 | 1.45 ✗ | 30.9/45 | 47.1 | 183.1 | 10 | -0.9 | 11.9 | SKY3-009a |
| -10 °C 2000 m | swap-pusher | 1181 | 209 | 1.36 ✗ | 29.2/45 | 42.5 | 179.3 | 1 | -0.5 | 12.6 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | swap-pusher | 1250 | 206 | 1.28 ✗ | 27.5/45 | 36.8 | 177.9 | -9 | 0.1 | 13.4 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | swap-pusher | 1076 | 222 | 1.68 ✗ | 35.5/45 | 60.8 | 186.9 | 36 | 6.9 | 11.4 | SKY3-009a |
| 0 °C 1000 m | swap-pusher | 1136 | 214 | 1.58 ✗ | 33.6/45 | 61.9 | 181.7 | 39 | 7.1 | 12.1 | SKY3-009a |
| 0 °C 2000 m | swap-pusher | 1201 | 208 | 1.48 ✗ | 31.6/45 | 62.0 | 178.6 | 39 | 7.4 | 12.9 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | swap-pusher | 1271 | 205 | 1.39 ✗ | 29.6/45 | 59.7 | 177.9 | 35 | 7.9 | 13.6 | SKY3-008 SKY3-009a |
| 15 °C 0 m | swap-pusher | 1102 | 218 | 1.86 | 39.2/45 | 67.4 | 184.3 | 50 | 19.9 | 11.7 | — |
| 15 °C 1000 m | swap-pusher | 1164 | 211 | 1.74 ✗ | 36.7/45 | 68.7 | 180.1 | 52 | 20.0 | 12.4 | SKY3-009a |
| 15 °C 2000 m | swap-pusher | 1230 | 206 | 1.62 ✗ | 34.3/45 | 69.0 | 178.1 | 52 | 20.2 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | swap-pusher | 1303 | 205 | 1.50 ✗ | 31.9/45 | 68.2 | 178.3 | 51 | 20.6 | 14.1 | SKY3-008 SKY3-009a |
| 25 °C 0 m | swap-pusher | 1119 | 216 | 1.95 | 40.9/45 | 70.8 | 182.9 | 56 | 28.9 | 11.9 | — |
| 25 °C 1000 m | swap-pusher | 1182 | 209 | 1.81 | 38.2/45 | 71.9 | 179.3 | 58 | 29.0 | 12.6 | — |
| 25 °C 2000 m | swap-pusher | 1250 | 206 | 1.68 ✗ | 35.5/45 | 72.1 | 177.9 | 58 | 29.2 | 13.4 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | swap-pusher | 1323 | 205 | 1.55 ✗ | 32.9/45 | 71.2 | 178.8 | 57 | 29.5 | 14.3 | SKY3-008 SKY3-009a |
| 40 °C 0 m | swap-pusher | 1144 | 213 | 2.01 | 41.7/45 | 74.5 | 181.1 | 63 | 42.9 | 12.2 | — |
| 40 °C 1000 m | swap-pusher | 1208 | 208 | 1.89 | 39.7/45 | 75.4 | 178.4 | 65 | 43.0 | 13.0 | — |
| 40 °C 2000 m | swap-pusher | 1278 | 205 | 1.74 ✗ | 36.7/45 | 75.3 | 177.9 | 65 | 43.2 | 13.8 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | swap-pusher | 1354 | 205 | 1.60 ✗ | 33.8/45 | 73.9 | 179.9 | 62 | 43.4 | 14.7 | SKY3-008 SKY3-009a |
| -10 °C 0 m | tailboom-bars | 1095 | 230 | 1.48 ✗ | 31.5/45 | 46.3 | 192.9 | 8 | -0.7 | 10.9 | SKY3-009a |
| -10 °C 1000 m | tailboom-bars | 1156 | 220 | 1.42 ✗ | 30.9/45 | 42.5 | 187.2 | 1 | -0.4 | 11.6 | SKY3-001 SKY3-009a |
| -10 °C 2000 m | tailboom-bars | 1222 | 214 | 1.34 ✗ | 29.2/45 | 37.8 | 183.8 | -8 | 0.1 | 12.3 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | tailboom-bars | 1294 | 211 | 1.26 ✗ | 27.5/45 | 33.0 | 182.7 | -17 | 0.7 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | tailboom-bars | 1114 | 226 | 1.65 ✗ | 35.5/45 | 58.8 | 190.9 | 33 | 7.3 | 11.1 | SKY3-009a |
| 0 °C 1000 m | tailboom-bars | 1176 | 218 | 1.55 ✗ | 33.6/45 | 59.7 | 185.9 | 34 | 7.5 | 11.7 | SKY3-009a |
| 0 °C 2000 m | tailboom-bars | 1243 | 213 | 1.46 ✗ | 31.6/45 | 59.0 | 183.2 | 33 | 7.9 | 12.5 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | tailboom-bars | 1316 | 210 | 1.36 ✗ | 29.6/45 | 55.6 | 182.9 | 27 | 8.4 | 13.3 | SKY3-008 SKY3-009a |
| 15 °C 0 m | tailboom-bars | 1141 | 222 | 1.83 | 39.2/45 | 65.4 | 188.4 | 46 | 20.1 | 11.3 | — |
| 15 °C 1000 m | tailboom-bars | 1204 | 215 | 1.71 ✗ | 36.7/45 | 66.5 | 184.4 | 48 | 20.3 | 12.1 | SKY3-009a |
| 15 °C 2000 m | tailboom-bars | 1273 | 211 | 1.59 ✗ | 34.3/45 | 66.5 | 182.8 | 48 | 20.6 | 12.8 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | tailboom-bars | 1349 | 210 | 1.48 ✗ | 31.9/45 | 65.5 | 183.5 | 46 | 21.0 | 13.7 | SKY3-008 SKY3-009a |
| 25 °C 0 m | tailboom-bars | 1159 | 220 | 1.91 | 40.9/45 | 68.7 | 187.0 | 52 | 29.1 | 11.5 | — |
| 25 °C 1000 m | tailboom-bars | 1223 | 214 | 1.78 ✗ | 38.2/45 | 69.7 | 183.7 | 54 | 29.3 | 12.3 | SKY3-009a |
| 25 °C 2000 m | tailboom-bars | 1293 | 211 | 1.65 ✗ | 35.5/45 | 69.6 | 182.7 | 54 | 29.5 | 13.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | tailboom-bars | 1370 | 211 | 1.52 ✗ | 32.9/45 | 68.4 | 184.2 | 51 | 29.9 | 13.9 | SKY3-008 SKY3-009a |
| 40 °C 0 m | tailboom-bars | 1185 | 217 | 1.97 | 41.7/45 | 72.3 | 185.3 | 59 | 43.0 | 11.9 | — |
| 40 °C 1000 m | tailboom-bars | 1251 | 212 | 1.85 | 39.7/45 | 73.0 | 183.0 | 60 | 43.2 | 12.6 | — |
| 40 °C 2000 m | tailboom-bars | 1323 | 210 | 1.71 ✗ | 36.7/45 | 72.7 | 183.0 | 59 | 43.4 | 13.3 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | tailboom-bars | 1401 | 212 | 1.57 ✗ | 33.8/45 | 71.0 | 185.6 | 56 | 43.6 | 14.3 | SKY3-008 SKY3-009a |
| -10 °C 0 m | collective-shaft | 1211 | 239 | 1.44 ✗ | 31.5/45 | 34.7 | 202.2 | -15 | 0.7 | 10.9 | SKY3-001 SKY3-009a |
| -10 °C 1000 m | collective-shaft | 1278 | 230 | 1.38 ✗ | 30.9/45 | 31.3 | 196.4 | -21 | 1.0 | 11.6 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 2000 m | collective-shaft | 1351 | 223 | 1.30 ✗ | 29.2/45 | 27.7 | 193.0 | -27 | 1.6 | 12.3 | SKY3-001 SKY3-008 SKY3-009a |
| -10 °C 3000 m | collective-shaft | 1430 | 220 | 1.22 ✗ | 27.5/45 | 23.1 | 192.0 | -35 | 2.4 | 13.1 | SKY3-001 SKY3-008 SKY3-009a |
| 0 °C 0 m | collective-shaft | 1231 | 236 | 1.60 ✗ | 35.5/45 | 53.7 | 200.2 | 23 | 8.3 | 11.1 | SKY3-009a |
| 0 °C 1000 m | collective-shaft | 1299 | 227 | 1.51 ✗ | 33.6/45 | 52.3 | 195.0 | 20 | 8.6 | 11.8 | SKY3-008 SKY3-009a |
| 0 °C 2000 m | collective-shaft | 1374 | 222 | 1.42 ✗ | 31.6/45 | 49.3 | 192.4 | 15 | 9.1 | 12.6 | SKY3-008 SKY3-009a |
| 0 °C 3000 m | collective-shaft | 1455 | 219 | 1.32 ✗ | 29.6/45 | 43.3 | 192.3 | 4 | 9.8 | 13.4 | SKY3-001 SKY3-008 SKY3-009a |
| 15 °C 0 m | collective-shaft | 1261 | 232 | 1.78 ✗ | 39.2/45 | 60.9 | 197.6 | 37 | 20.9 | 11.4 | SKY3-009a |
| 15 °C 1000 m | collective-shaft | 1331 | 225 | 1.66 ✗ | 36.7/45 | 61.7 | 193.6 | 38 | 21.1 | 12.1 | SKY3-008 SKY3-009a |
| 15 °C 2000 m | collective-shaft | 1408 | 220 | 1.55 ✗ | 34.3/45 | 61.5 | 192.0 | 38 | 21.5 | 12.9 | SKY3-008 SKY3-009a |
| 15 °C 3000 m | collective-shaft | 1491 | 220 | 1.43 ✗ | 31.9/45 | 60.3 | 193.2 | 36 | 22.0 | 13.7 | SKY3-008 SKY3-009a |
| 25 °C 0 m | collective-shaft | 1281 | 229 | 1.86 | 40.9/45 | 64.1 | 196.2 | 43 | 29.7 | 11.6 | — |
| 25 °C 1000 m | collective-shaft | 1352 | 223 | 1.73 ✗ | 38.2/45 | 64.9 | 192.9 | 45 | 29.9 | 12.3 | SKY3-008 SKY3-009a |
| 25 °C 2000 m | collective-shaft | 1430 | 220 | 1.61 ✗ | 35.5/45 | 64.7 | 192.0 | 44 | 30.3 | 13.1 | SKY3-008 SKY3-009a |
| 25 °C 3000 m | collective-shaft | 1514 | 220 | 1.48 ✗ | 32.9/45 | 63.3 | 194.0 | 42 | 30.7 | 13.9 | SKY3-008 SKY3-009a |
| 40 °C 0 m | collective-shaft | 1309 | 226 | 1.92 | 41.7/45 | 67.7 | 194.5 | 50 | 43.5 | 11.9 | — |
| 40 °C 1000 m | collective-shaft | 1382 | 221 | 1.80 | 39.7/45 | 68.2 | 192.3 | 51 | 43.7 | 12.6 | SKY3-008 |
| 40 °C 2000 m | collective-shaft | 1462 | 219 | 1.66 ✗ | 36.7/45 | 67.6 | 192.4 | 50 | 43.9 | 13.4 | SKY3-008 SKY3-009a |
| 40 °C 3000 m | collective-shaft | 1549 | 221 | 1.53 ✗ | 33.8/45 | 65.7 | 195.7 | 46 | 44.3 | 14.3 | SKY3-008 SKY3-009a |

**G7 flown corners**

| condition | design | passes | mean energy Wh (completed runs) | steady hover W (calm / w90) | max alt loss m | peak pack °C | failures |
|---|---|---|---|---|---|---|---|
| -10 °C 0 m | ref | 2/4 | 22.5 (4) | 1107 / 1538 | 0.54 | -2.0 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | wingtip-tilt | 1/4 | 23.4 (4) | 1189 / 1502 | 0.54 | -2.0 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | wide-booms | 2/4 | 22.7 (4) | 1115 / 1546 | 0.58 | -1.8 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | long-front-arm | 2/4 | 22.5 (4) | 1113 / 1511 | 0.53 | -2.1 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | short-pods | 2/4 | 21.6 (4) | 1049 / 1479 | 0.52 | -2.9 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | underslung-lift | 3/4 | 22.4 (4) | 1097 / 1521 | 0.53 | -2.1 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | canted-lift | 2/4 | 22.3 (4) | 1120 / 1471 | 0.52 | -2.4 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | low-boom | 3/4 | 22.9 (4) | 1128 / 1561 | 0.53 | -1.9 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | swap-pusher | 1/4 | 22.0 (4) | 1062 / 1553 | 0.73 | -2.2 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | tailboom-bars | 3/4 | 22.3 (4) | 1099 / 1504 | 0.53 | -2.1 | batt-voltage-floor, rotor-vrs |
| -10 °C 0 m | collective-shaft | 2/4 | 23.2 (4) | 1215 / 1417 | 0.54 | -2.8 | batt-voltage-floor, rotor-vrs |
| 40 °C 0 m | ref | 4/4 | 24.5 (4) | 1198 / 1584 | 0.77 | 42.3 | rotor-vrs |
| 40 °C 0 m | wingtip-tilt | 4/4 | 25.3 (4) | 1286 / 1577 | 0.52 | 42.2 | rotor-vrs |
| 40 °C 0 m | wide-booms | 3/4 | 24.7 (3) | 1206 / 1595 | 0.58 | 42.2 | back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs |
| 40 °C 0 m | long-front-arm | 4/4 | 24.3 (4) | 1203 / 1553 | 0.59 | 42.2 | rotor-vrs |
| 40 °C 0 m | short-pods | 4/4 | 23.0 (4) | 1134 / 1533 | 0.77 | 42.0 | rotor-vrs |
| 40 °C 0 m | underslung-lift | 4/4 | 24.2 (4) | 1186 / 1567 | 0.51 | 42.2 | rotor-vrs |
| 40 °C 0 m | canted-lift | 4/4 | 23.6 (4) | 1212 / 1460 | 0.55 | 42.0 | rotor-vrs |
| 40 °C 0 m | low-boom | 3/4 | 25.0 (3) | 1220 / 1610 | 0.71 | 42.3 | back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs |
| 40 °C 0 m | swap-pusher | 4/4 | 23.7 (4) | 1148 / 1591 | 0.72 | 42.2 | rotor-vrs |
| 40 °C 0 m | tailboom-bars | 4/4 | 24.0 (4) | 1189 / 1556 | 0.50 | 42.1 | rotor-vrs |
| 40 °C 0 m | collective-shaft | 4/4 | 24.9 (4) | 1315 / 1443 | 0.53 | 42.0 | rotor-vrs |
| 15 °C 2000 m | ref | 4/4 | 25.9 (4) | 1288 / 1654 | 0.55 | 19.4 | rotor-vrs |
| 15 °C 2000 m | wingtip-tilt | 4/4 | 27.2 (4) | 1383 / 1666 | 0.52 | 19.4 | rotor-vrs |
| 15 °C 2000 m | wide-booms | 4/4 | 26.0 (4) | 1297 / 1667 | 0.57 | 19.3 | rotor-vrs |
| 15 °C 2000 m | long-front-arm | 4/4 | 26.0 (4) | 1294 / 1619 | 0.54 | 19.3 | rotor-vrs |
| 15 °C 2000 m | short-pods | 4/4 | 24.7 (4) | 1218 / 1602 | 0.62 | 18.9 | rotor-vrs |
| 15 °C 2000 m | underslung-lift | 4/4 | 25.7 (4) | 1276 / 1637 | 0.52 | 19.3 | rotor-vrs |
| 15 °C 2000 m | canted-lift | 3/4 | 25.3 (3) | 1303 / 1470 | 0.46 | 18.6 | rotor-vrs, back-alt-loss, back-balloon, back-stall, transitions |
| 15 °C 2000 m | low-boom | 4/4 | 26.4 (4) | 1312 / 1684 | 0.63 | 19.5 | rotor-vrs |
| 15 °C 2000 m | swap-pusher | 4/4 | 25.2 (4) | 1235 / 1653 | 0.82 | 19.3 | rotor-vrs |
| 15 °C 2000 m | tailboom-bars | 4/4 | 25.5 (4) | 1278 / 1630 | 0.56 | 19.1 | rotor-vrs |
| 15 °C 2000 m | collective-shaft | 4/4 | 26.9 (4) | 1414 / 1493 | 0.57 | 19.2 | rotor-vrs |
| 40 °C 2000 m | ref | 3/4 | 27.3 (3) | 1338 / 1699 | 0.58 | 42.5 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 2000 m | wingtip-tilt | 3/4 | 28.2 (3) | 1437 / 1719 | 0.43 | 42.4 | rotor-vrs, back-alt-loss, back-balloon, back-stall, transitions |
| 40 °C 2000 m | wide-booms | 4/4 | 27.0 (4) | 1347 / 1713 | 0.56 | 42.4 | rotor-vrs |
| 40 °C 2000 m | long-front-arm | 3/4 | 27.3 (3) | 1344 / 1663 | 0.55 | 42.5 | back-alt-loss, back-balloon, back-stall, speed-margin, transitions, rotor-vrs |
| 40 °C 2000 m | short-pods | 4/4 | 25.6 (4) | 1265 / 1646 | 0.67 | 42.2 | rotor-vrs |
| 40 °C 2000 m | underslung-lift | 3/4 | 27.1 (3) | 1326 / 1682 | 0.55 | 42.5 | back-alt-loss, back-balloon, back-stall, speed-margin, transitions, rotor-vrs |
| 40 °C 2000 m | canted-lift | 4/4 | 26.3 (4) | 1354 / 1488 | 0.56 | 42.1 | rotor-vrs |
| 40 °C 2000 m | low-boom | 3/4 | 27.9 (3) | 1363 / 1731 | 0.57 | 42.6 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 2000 m | swap-pusher | 4/4 | 26.3 (4) | 1283 / 1694 | 0.75 | 42.5 | rotor-vrs |
| 40 °C 2000 m | tailboom-bars | 4/4 | 26.7 (4) | 1328 / 1677 | 0.61 | 42.4 | rotor-vrs |
| 40 °C 2000 m | collective-shaft | 3/4 | 28.9 (3) | 1469 / 1528 | 0.57 | 42.5 | back-alt-loss, back-balloon, back-stall, speed-margin, transitions, rotor-vrs |
| 40 °C 3000 m | ref | 3/4 | 28.9 (3) | 1418 / 1779 | 0.61 | 42.7 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 3000 m | wingtip-tilt | 3/4 | 30.7 (3) | 1522 / 1804 | 17.39 | 42.8 | rotor-vrs, finished, touchdown, touchdown-tilt, back-alt-loss, back-stall, speed-margin, transitions |
| 40 °C 3000 m | wide-booms | 4/4 | 28.7 (4) | 1427 / 1793 | 0.58 | 42.7 | rotor-vrs |
| 40 °C 3000 m | long-front-arm | 2/4 | 28.9 (2) | 1424 / 1740 | 0.52 | 42.5 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 3000 m | short-pods | 3/4 | 27.5 (3) | 1339 / 1723 | 0.75 | 42.4 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 3000 m | underslung-lift | 3/4 | 28.7 (3) | 1405 / 1763 | 0.59 | 42.6 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 3000 m | canted-lift | 4/4 | 28.2 (4) | 1435 / 1530 | 0.59 | 42.4 | rotor-vrs |
| 40 °C 3000 m | low-boom | 3/4 | 29.7 (3) | 1444 / 1810 | 0.76 | 42.8 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |
| 40 °C 3000 m | swap-pusher | 4/4 | 27.7 (4) | 1359 / 1763 | 0.91 | 42.5 | rotor-vrs |
| 40 °C 3000 m | tailboom-bars | 2/4 | 28.5 (2) | 1407 / 1757 | 0.61 | 42.5 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions, load |
| 40 °C 3000 m | collective-shaft | 3/4 | 30.7 (3) | 1557 / 1592 | 0.54 | 42.9 | rotor-vrs, back-alt-loss, back-balloon, back-stall, speed-margin, transitions |

## G8 — Wind envelope (transition mission)

*Up to which mean wind does each design complete the transition mission from every direction, and how heading-sensitive is it?*

Method: transition-test (30 s cruise at the design speed) with mean wind from 0/45/90/135/180°, Dryden turbulence 'auto' (MIL-HDBK-1797 intensity from the mean wind), seeds 0/5/9 + 101/211/307 (campaign-3: 6 seeds, appended; common random numbers); D-G1 scoring (validate.js mission criteria, no operational-limit violation; DOMAIN-only runs scored on the mission criteria, every decision re-taken with them as failures)

**G8 passes by wind and direction**

| design | wind m/s | 0° | 45° | 90° | 135° | 180° | worst direction |
|---|---|---|---|---|---|---|---|
| ref | 0 | 3/3 | · | · | · | · | 0° |
| ref | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| ref | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| ref | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| ref | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| ref | 10 | 3/3 | 3/3 | 1/3 | 2/3 | 3/3 | 90° |
| ref | 12 | 3/3 | 3/3 | 0/3 | 3/3 | 0/3 | 90° |
| wingtip-tilt | 0 | 3/3 | · | · | · | · | 0° |
| wingtip-tilt | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| wingtip-tilt | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| wingtip-tilt | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| wingtip-tilt | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| wingtip-tilt | 10 | 3/3 | 2/3 | 3/3 | 1/3 | 3/3 | 135° |
| wingtip-tilt | 12 | 2/3 | 3/3 | 2/3 | 0/3 | 1/3 | 135° |
| wide-booms | 0 | 3/3 | · | · | · | · | 0° |
| wide-booms | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| wide-booms | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| wide-booms | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| wide-booms | 8 | 3/3 | 3/3 | 2/3 | 2/3 | 3/3 | 90° |
| wide-booms | 10 | 3/3 | 2/3 | 3/3 | 2/3 | 2/3 | 45° |
| wide-booms | 12 | 2/3 | 1/3 | 2/3 | 0/3 | 0/3 | 135° |
| long-front-arm | 0 | 3/3 | · | · | · | · | 0° |
| long-front-arm | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| long-front-arm | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| long-front-arm | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| long-front-arm | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| long-front-arm | 10 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| long-front-arm | 12 | 3/3 | 3/3 | 3/3 | 2/3 | 0/3 | 180° |
| short-pods | 0 | 3/3 | · | · | · | · | 0° |
| short-pods | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| short-pods | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| short-pods | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| short-pods | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| short-pods | 10 | 3/3 | 3/3 | 1/3 | 3/3 | 1/3 | 90° |
| short-pods | 12 | 2/3 | 2/3 | 2/3 | 3/3 | 0/3 | 180° |
| underslung-lift | 0 | 3/3 | · | · | · | · | 0° |
| underslung-lift | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| underslung-lift | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| underslung-lift | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| underslung-lift | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| underslung-lift | 10 | 3/3 | 3/3 | 1/3 | 2/3 | 3/3 | 90° |
| underslung-lift | 12 | 3/3 | 1/3 | 1/3 | 1/3 | 0/3 | 180° |
| canted-lift | 0 | 3/3 | · | · | · | · | 0° |
| canted-lift | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| canted-lift | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| canted-lift | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| canted-lift | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| canted-lift | 10 | 3/3 | 3/3 | 2/3 | 1/3 | 3/3 | 135° |
| canted-lift | 12 | 2/3 | 2/3 | 1/3 | 1/3 | 1/3 | 90° |
| low-boom | 0 | 3/3 | · | · | · | · | 0° |
| low-boom | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| low-boom | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| low-boom | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| low-boom | 8 | 3/3 | 3/3 | 2/3 | 3/3 | 3/3 | 90° |
| low-boom | 10 | 3/3 | 3/3 | 2/3 | 1/3 | 3/3 | 135° |
| low-boom | 12 | 3/3 | 1/3 | 1/3 | 1/3 | 0/3 | 180° |
| swap-pusher | 0 | 3/3 | · | · | · | · | 0° |
| swap-pusher | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| swap-pusher | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| swap-pusher | 6.5 | 3/3 | 3/3 | 2/3 | 3/3 | 3/3 | 90° |
| swap-pusher | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| swap-pusher | 10 | 2/3 | 2/3 | 3/3 | 2/3 | 3/3 | 0° |
| swap-pusher | 12 | 1/3 | 1/3 | 1/3 | 1/3 | 1/3 | 0° |
| tailboom-bars | 0 | 3/3 | · | · | · | · | 0° |
| tailboom-bars | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| tailboom-bars | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| tailboom-bars | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| tailboom-bars | 8 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| tailboom-bars | 10 | 3/3 | 3/3 | 2/3 | 1/3 | 3/3 | 135° |
| tailboom-bars | 12 | 3/3 | 1/3 | 3/3 | 1/3 | 1/3 | 45° |
| collective-shaft | 0 | 3/3 | · | · | · | · | 0° |
| collective-shaft | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| collective-shaft | 5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| collective-shaft | 6.5 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0° |
| collective-shaft | 8 | 3/3 | 3/3 | 3/3 | 2/3 | 3/3 | 135° |
| collective-shaft | 10 | 3/3 | 3/3 | 2/3 | 3/3 | 2/3 | 90° |
| collective-shaft | 12 | 2/3 | 3/3 | 1/3 | 1/3 | 0/3 | 180° |

**G8 mean metrics by wind (all directions and seeds)**

| design | wind m/s | energy Wh (completed runs) | front + back s | max alt loss m | td speed m/s | td pos err m | max load g | quad-chutes | crashes |
|---|---|---|---|---|---|---|---|---|---|
| ref | 0 | 23.0 | 15.2 | 0.47 | 0.66 | 1.28 | 1.39 | 0 | 0 |
| ref | 3 | 22.6 | 14.9 | 0.48 | 0.75 | 1.26 | 1.66 | 0 | 0 |
| ref | 5 | 22.5 | 14.4 | 0.55 | 0.84 | 1.23 | 2.27 | 0 | 0 |
| ref | 6.5 | 22.6 | 14.1 | 0.71 | 0.93 | 1.22 | 2.27 | 0 | 0 |
| ref | 8 | 25.1 | 14.2 | 0.63 | 0.79 | 1.20 | 2.23 | 0 | 0 |
| ref | 10 | 37.3 | 16.1 | 0.55 | 1.25 | 1.08 | 3.01 | 0 | 0 |
| ref | 12 | 42.6 | 14.4 | 0.93 | 1.35 | 1.66 | 3.18 | 1 | 2 |
| wingtip-tilt | 0 | 24.5 | 15.1 | 0.46 | 0.63 | 1.28 | 1.39 | 0 | 0 |
| wingtip-tilt | 3 | 23.9 | 14.8 | 0.45 | 0.74 | 1.26 | 1.59 | 0 | 0 |
| wingtip-tilt | 5 | 23.4 | 14.4 | 0.52 | 0.85 | 1.23 | 2.10 | 0 | 0 |
| wingtip-tilt | 6.5 | 23.2 | 14.1 | 0.51 | 0.80 | 1.21 | 2.18 | 0 | 0 |
| wingtip-tilt | 8 | 24.9 | 14.2 | 0.45 | 0.80 | 1.20 | 2.34 | 0 | 0 |
| wingtip-tilt | 10 | 30.9 | 15.9 | 0.75 | 0.89 | 1.21 | 2.70 | 0 | 0 |
| wingtip-tilt | 12 | 34.5 | 14.6 | 0.70 | 1.09 | 6.32 | 2.66 | 1 | 2 |
| wide-booms | 0 | 23.1 | 15.3 | 0.46 | 0.67 | 1.27 | 1.40 | 0 | 0 |
| wide-booms | 3 | 22.7 | 14.9 | 0.46 | 0.73 | 1.26 | 1.70 | 0 | 0 |
| wide-booms | 5 | 22.5 | 14.4 | 0.54 | 0.83 | 1.23 | 2.25 | 0 | 0 |
| wide-booms | 6.5 | 22.6 | 14.2 | 0.67 | 0.79 | 1.21 | 2.26 | 0 | 0 |
| wide-booms | 8 | 25.3 | 14.3 | 0.54 | 0.76 | 1.58 | 2.52 | 1 | 0 |
| wide-booms | 10 | 29.7 | 15.2 | 1.07 | 0.93 | 2.05 | 2.97 | 1 | 0 |
| wide-booms | 12 | 38.9 | 13.1 | 1.87 | 1.24 | 1.55 | 3.47 | 2 | 1 |
| long-front-arm | 0 | 23.1 | 15.2 | 0.48 | 0.67 | 1.27 | 1.38 | 0 | 0 |
| long-front-arm | 3 | 22.6 | 14.9 | 0.46 | 0.74 | 1.26 | 1.64 | 0 | 0 |
| long-front-arm | 5 | 22.4 | 14.4 | 0.83 | 0.85 | 1.23 | 2.25 | 0 | 0 |
| long-front-arm | 6.5 | 22.5 | 14.2 | 0.82 | 0.81 | 1.21 | 2.35 | 0 | 0 |
| long-front-arm | 8 | 26.2 | 14.6 | 0.72 | 0.80 | 1.20 | 2.42 | 0 | 0 |
| long-front-arm | 10 | 37.1 | 16.0 | 0.88 | 1.02 | 1.35 | 2.32 | 0 | 0 |
| long-front-arm | 12 | 42.7 | 13.1 | 2.39 | 1.39 | 1.22 | 2.68 | 0 | 3 |
| short-pods | 0 | 22.0 | 15.2 | 0.49 | 0.65 | 1.27 | 1.45 | 0 | 0 |
| short-pods | 3 | 21.7 | 14.9 | 0.50 | 0.74 | 1.26 | 1.86 | 0 | 0 |
| short-pods | 5 | 21.5 | 14.4 | 0.53 | 0.85 | 1.22 | 2.28 | 0 | 0 |
| short-pods | 6.5 | 21.5 | 14.1 | 0.80 | 0.92 | 1.20 | 2.36 | 0 | 0 |
| short-pods | 8 | 23.3 | 14.2 | 0.60 | 0.85 | 1.20 | 2.42 | 0 | 0 |
| short-pods | 10 | 29.8 | 15.4 | 0.62 | 1.10 | 6.79 | 3.32 | 1 | 1 |
| short-pods | 12 | 35.5 | 14.6 | 3.90 | 0.93 | 1.29 | 2.74 | 0 | 3 |
| underslung-lift | 0 | 22.7 | 15.2 | 0.49 | 0.65 | 1.28 | 1.38 | 0 | 0 |
| underslung-lift | 3 | 22.4 | 14.9 | 0.48 | 0.71 | 1.26 | 1.67 | 0 | 0 |
| underslung-lift | 5 | 22.3 | 14.4 | 0.54 | 0.80 | 1.22 | 2.23 | 0 | 0 |
| underslung-lift | 6.5 | 22.6 | 14.1 | 0.84 | 0.92 | 1.21 | 2.26 | 0 | 0 |
| underslung-lift | 8 | 24.9 | 14.4 | 0.56 | 1.00 | 1.15 | 2.46 | 0 | 0 |
| underslung-lift | 10 | 37.2 | 16.6 | 0.82 | 1.15 | 1.34 | 2.96 | 0 | 0 |
| underslung-lift | 12 | 36.8 | 14.0 | 1.61 | 1.11 | 1.66 | 2.95 | 1 | 2 |
| canted-lift | 0 | 23.2 | 15.2 | 0.48 | 0.66 | 1.28 | 1.39 | 0 | 0 |
| canted-lift | 3 | 22.8 | 14.9 | 0.49 | 0.74 | 1.26 | 1.72 | 0 | 0 |
| canted-lift | 5 | 21.9 | 14.4 | 0.50 | 0.81 | 1.23 | 2.16 | 0 | 0 |
| canted-lift | 6.5 | 21.9 | 14.1 | 0.61 | 0.95 | 1.21 | 2.30 | 0 | 0 |
| canted-lift | 8 | 24.5 | 14.5 | 0.57 | 1.05 | 1.20 | 2.42 | 0 | 0 |
| canted-lift | 10 | 37.7 | 16.3 | 1.43 | 1.03 | 1.31 | 2.63 | 0 | 0 |
| canted-lift | 12 | 49.8 | 16.7 | 0.90 | 1.36 | 3.50 | 3.57 | 1 | 1 |
| low-boom | 0 | 23.4 | 14.4 | 0.47 | 0.62 | 1.31 | 1.39 | 0 | 0 |
| low-boom | 3 | 23.2 | 14.3 | 0.58 | 0.71 | 1.26 | 1.66 | 0 | 0 |
| low-boom | 5 | 22.9 | 14.1 | 0.64 | 0.74 | 1.23 | 2.20 | 0 | 0 |
| low-boom | 6.5 | 23.0 | 14.0 | 0.76 | 0.88 | 1.21 | 2.30 | 0 | 0 |
| low-boom | 8 | 24.7 | 14.1 | 0.60 | 0.86 | 1.18 | 2.56 | 0 | 0 |
| low-boom | 10 | 37.1 | 16.3 | 1.44 | 1.22 | 1.41 | 2.89 | 0 | 0 |
| low-boom | 12 | 40.9 | 13.5 | 0.88 | 1.54 | 5.10 | 3.50 | 3 | 1 |
| swap-pusher | 0 | 22.2 | 14.7 | 0.73 | 0.62 | 1.30 | 1.38 | 0 | 0 |
| swap-pusher | 3 | 22.0 | 14.5 | 0.69 | 0.72 | 1.26 | 1.42 | 0 | 0 |
| swap-pusher | 5 | 21.9 | 14.2 | 0.81 | 0.74 | 1.22 | 1.78 | 0 | 0 |
| swap-pusher | 6.5 | 22.3 | 13.9 | 0.74 | 0.86 | 1.20 | 2.67 | 0 | 0 |
| swap-pusher | 8 | 23.2 | 14.0 | 0.77 | 0.84 | 1.20 | 2.08 | 0 | 0 |
| swap-pusher | 10 | 27.4 | 13.5 | 2.98 | 1.07 | 3.58 | 3.51 | 1 | 0 |
| swap-pusher | 12 | 35.6 | 15.6 | 2.65 | 1.67 | 2.41 | 3.86 | 1 | 0 |
| tailboom-bars | 0 | 22.8 | 15.2 | 0.47 | 0.66 | 1.28 | 1.39 | 0 | 0 |
| tailboom-bars | 3 | 22.3 | 14.9 | 0.49 | 0.74 | 1.26 | 1.66 | 0 | 0 |
| tailboom-bars | 5 | 22.0 | 14.4 | 0.56 | 0.84 | 1.23 | 2.23 | 0 | 0 |
| tailboom-bars | 6.5 | 22.2 | 14.1 | 0.65 | 0.96 | 1.21 | 2.28 | 0 | 0 |
| tailboom-bars | 8 | 24.4 | 14.1 | 0.96 | 0.83 | 1.20 | 2.33 | 0 | 0 |
| tailboom-bars | 10 | 36.0 | 15.5 | 1.27 | 0.99 | 1.10 | 2.80 | 0 | 0 |
| tailboom-bars | 12 | 42.1 | 13.4 | 1.35 | 1.08 | 1.14 | 2.62 | 1 | 2 |
| collective-shaft | 0 | 25.0 | 15.1 | 0.48 | 0.64 | 1.29 | 1.40 | 0 | 0 |
| collective-shaft | 3 | 24.6 | 14.8 | 0.47 | 0.73 | 1.26 | 1.56 | 0 | 0 |
| collective-shaft | 5 | 23.5 | 14.3 | 0.53 | 0.80 | 1.23 | 2.32 | 0 | 0 |
| collective-shaft | 6.5 | 23.1 | 13.9 | 0.52 | 0.77 | 1.21 | 2.28 | 0 | 0 |
| collective-shaft | 8 | 25.1 | 13.1 | 1.01 | 0.95 | 1.14 | 2.21 | 1 | 0 |
| collective-shaft | 10 | 33.3 | 13.5 | 0.97 | 0.98 | 1.18 | 2.93 | 2 | 0 |
| collective-shaft | 12 | 43.8 | 11.2 | 3.61 | 1.33 | 1.29 | 3.30 | 4 | 0 |

**G8 heading sensitivity (per-direction means)**

| design | wind m/s | energy range Wh | energy spread | alt-loss range m | worst alt-loss direction |
|---|---|---|---|---|---|
| ref | 3 | 21.1–24.0 | 14 % | 0.16–0.34 | 180° |
| ref | 5 | 19.4–24.8 | 27 % | 0.17–0.44 | 90° |
| ref | 6.5 | 18.3–25.4 | 39 % | 0.09–0.44 | 180° |
| ref | 8 | 17.3–31.6 | 83 % | 0.14–0.43 | 135° |
| ref | 10 | 17.8–65.5 | 269 % | 0.12–0.47 | 135° |
| ref | 12 | 19.7–74.3 | 277 % | 0.16–0.78 | 135° |
| wingtip-tilt | 3 | 22.4–25.3 | 13 % | 0.18–0.32 | 180° |
| wingtip-tilt | 5 | 20.6–25.9 | 26 % | 0.09–0.33 | 180° |
| wingtip-tilt | 6.5 | 19.2–26.6 | 39 % | 0.06–0.33 | 180° |
| wingtip-tilt | 8 | 18.1–30.7 | 69 % | 0.12–0.35 | 180° |
| wingtip-tilt | 10 | 18.4–45.5 | 148 % | 0.12–0.46 | 135° |
| wingtip-tilt | 12 | 20.5–51.2 | 150 % | 0.17–0.51 | 135° |
| wide-booms | 3 | 21.2–24.1 | 14 % | 0.16–0.33 | 180° |
| wide-booms | 5 | 19.5–24.7 | 26 % | 0.17–0.37 | 90° |
| wide-booms | 6.5 | 18.3–25.3 | 38 % | 0.08–0.45 | 180° |
| wide-booms | 8 | 17.5–32.6 | 87 % | 0.12–0.34 | 90° |
| wide-booms | 10 | 17.4–43.7 | 151 % | 0.11–0.61 | 180° |
| wide-booms | 12 | 19.6–69.4 | 255 % | 0.13–1.28 | 135° |
| long-front-arm | 3 | 21.1–24.0 | 13 % | 0.17–0.34 | 180° |
| long-front-arm | 5 | 19.5–24.6 | 26 % | 0.17–0.45 | 135° |
| long-front-arm | 6.5 | 18.3–25.3 | 38 % | 0.10–0.51 | 180° |
| long-front-arm | 8 | 17.3–38.8 | 124 % | 0.13–0.42 | 135° |
| long-front-arm | 10 | 17.4–67.8 | 290 % | 0.18–0.54 | 135° |
| long-front-arm | 12 | 19.6–74.7 | 280 % | 0.19–0.95 | 45° |
| short-pods | 3 | 20.1–23.2 | 15 % | 0.17–0.36 | 180° |
| short-pods | 5 | 18.6–23.8 | 28 % | 0.22–0.46 | 90° |
| short-pods | 6.5 | 17.5–24.3 | 39 % | 0.13–0.56 | 90° |
| short-pods | 8 | 16.8–28.6 | 71 % | 0.14–0.34 | 90° |
| short-pods | 10 | 17.6–44.4 | 152 % | 0.15–0.43 | 90° |
| short-pods | 12 | 19.0–47.9 | 152 % | 0.14–1.32 | 45° |
| underslung-lift | 3 | 20.9–23.8 | 14 % | 0.16–0.34 | 180° |
| underslung-lift | 5 | 19.3–24.5 | 27 % | 0.18–0.42 | 90° |
| underslung-lift | 6.5 | 18.3–25.3 | 39 % | 0.09–0.48 | 135° |
| underslung-lift | 8 | 17.4–32.2 | 85 % | 0.13–0.32 | 90° |
| underslung-lift | 10 | 17.6–65.7 | 273 % | 0.11–0.57 | 180° |
| underslung-lift | 12 | 20.0–51.6 | 158 % | 0.15–0.87 | 135° |
| canted-lift | 3 | 21.3–24.1 | 13 % | 0.17–0.34 | 180° |
| canted-lift | 5 | 19.5–24.3 | 25 % | 0.13–0.37 | 180° |
| canted-lift | 6.5 | 18.1–25.1 | 38 % | 0.11–0.43 | 180° |
| canted-lift | 8 | 17.2–33.6 | 95 % | 0.16–0.37 | 180° |
| canted-lift | 10 | 17.9–70.1 | 292 % | 0.13–0.64 | 90° |
| canted-lift | 12 | 19.8–89.6 | 352 % | 0.19–0.77 | 180° |
| low-boom | 3 | 21.6–24.7 | 14 % | 0.23–0.35 | 135° |
| low-boom | 5 | 19.9–25.3 | 27 % | 0.18–0.47 | 90° |
| low-boom | 6.5 | 18.7–25.8 | 38 % | 0.10–0.47 | 90° |
| low-boom | 8 | 17.8–32.1 | 80 % | 0.19–0.44 | 135° |
| low-boom | 10 | 18.1–65.1 | 260 % | 0.17–0.92 | 180° |
| low-boom | 12 | 19.8–79.1 | 299 % | 0.15–0.51 | 90° |
| swap-pusher | 3 | 20.4–23.7 | 16 % | 0.28–0.62 | 180° |
| swap-pusher | 5 | 18.7–24.4 | 31 % | 0.13–0.67 | 180° |
| swap-pusher | 6.5 | 17.6–25.4 | 44 % | 0.14–0.55 | 180° |
| swap-pusher | 8 | 16.6–27.5 | 66 % | 0.16–0.54 | 180° |
| swap-pusher | 10 | 17.2–34.5 | 100 % | 0.08–1.36 | 45° |
| swap-pusher | 12 | 19.6–48.8 | 149 % | 0.02–1.35 | 180° |
| tailboom-bars | 3 | 20.9–23.7 | 14 % | 0.19–0.33 | 180° |
| tailboom-bars | 5 | 19.2–24.2 | 26 % | 0.23–0.42 | 90° |
| tailboom-bars | 6.5 | 17.9–25.0 | 39 % | 0.13–0.51 | 90° |
| tailboom-bars | 8 | 17.2–30.4 | 77 % | 0.18–0.52 | 180° |
| tailboom-bars | 10 | 17.7–62.6 | 254 % | 0.12–0.94 | 135° |
| tailboom-bars | 12 | 19.6–119.1 | 508 % | 0.14–1.08 | 135° |
| collective-shaft | 3 | 23.0–25.9 | 13 % | 0.20–0.33 | 180° |
| collective-shaft | 5 | 21.1–25.8 | 22 % | 0.12–0.34 | 180° |
| collective-shaft | 6.5 | 19.6–26.5 | 35 % | 0.13–0.38 | 180° |
| collective-shaft | 8 | 18.5–32.4 | 75 % | 0.14–0.49 | 45° |
| collective-shaft | 10 | 19.1–45.4 | 137 % | 0.30–0.48 | 90° |
| collective-shaft | 12 | 21.4–72.8 | 240 % | 0.19–2.31 | 90° |

## G9 — Hover position hold in wind and gusts

*How well does each design hold position in hover with mean wind plus a discrete gust, and up to which wind does it stay within 2 m?*

Method: hover-gust mission (40 s hover hold, validate.js gust case) with mean wind from 0/90/180°, Dryden 'auto', a 1-cosine gust of 0 / 3.5 / 6 m/s at t = 25 s for 3 s from the wind direction; seeds 0/5 + 101/401 (campaign-3: 4 seeds, appended); hold error over the hold = controller (navigation estimate vs the hold point, design-dependent) and true (adds the GNSS/EKF drift); D-G1: hold success = hold < 2 m (not crashed, finished) AND no operational-limit violation, DOMAIN-only both ways

**G9 controller hold error, mean of max over the hold (m) [worst]**

| design | wind m/s | gust 0 | gust 3.5 | gust 6 |
|---|---|---|---|---|
| ref | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.31] |
| ref | 4 | 0.28 [0.33] | 0.28 [0.33] | 0.36 [0.63] |
| ref | 6.5 | 0.31 [0.37] | 0.38 [0.66] | 0.51 [1.09] |
| ref | 8 | 0.75 [2.03] | 0.87 [2.62] | 1.17 [3.11] |
| ref | 10 | 10.78 [56.24] | 13.53 [61.05] | 11.94 [65.01] |
| ref | 12 | 42.42 [209.84] ✗1 crash | 49.83 [213.78] ✗2 crash | 49.25 [219.18] ✗1 crash |
| wingtip-tilt | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.31] |
| wingtip-tilt | 4 | 0.28 [0.33] | 0.28 [0.33] | 0.34 [0.51] |
| wingtip-tilt | 6.5 | 0.29 [0.37] | 0.30 [0.41] | 0.51 [1.42] |
| wingtip-tilt | 8 | 0.33 [0.47] | 0.52 [1.55] | 1.97 [6.17] |
| wingtip-tilt | 10 | 29.01 [87.10] | 31.55 [94.46] | 33.40 [97.33] |
| wingtip-tilt | 12 | 77.14 [166.14] | 80.28 [171.89] | 82.61 [176.68] |
| wide-booms | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.31] |
| wide-booms | 4 | 0.28 [0.32] | 0.28 [0.32] | 0.35 [0.55] |
| wide-booms | 6.5 | 0.30 [0.36] | 0.32 [0.45] | 0.51 [1.26] |
| wide-booms | 8 | 0.41 [0.67] | 0.80 [2.00] | 0.95 [3.51] |
| wide-booms | 10 | 13.60 [44.76] | 17.36 [68.05] | 15.54 [52.12] |
| wide-booms | 12 | 39.12 [156.97] ✗2 crash | 37.70 [162.99] ✗1 crash | 40.27 [169.35] ✗2 crash |
| long-front-arm | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.31] |
| long-front-arm | 4 | 0.28 [0.33] | 0.28 [0.33] | 0.35 [0.59] |
| long-front-arm | 6.5 | 0.31 [0.37] | 0.35 [0.49] | 0.54 [1.35] |
| long-front-arm | 8 | 0.68 [1.59] | 0.85 [2.62] | 1.18 [3.03] |
| long-front-arm | 10 | 11.08 [43.29] | 10.44 [50.10] ✗1 crash | 11.05 [54.12] |
| long-front-arm | 12 | 34.00 [179.59] | 35.15 [185.70] | 41.87 [191.20] ✗1 crash |
| short-pods | 0 | 0.28 [0.30] | 0.28 [0.30] | 0.28 [0.30] |
| short-pods | 4 | 0.28 [0.33] | 0.28 [0.33] | 0.36 [0.60] |
| short-pods | 6.5 | 0.31 [0.38] | 0.38 [0.65] | 0.50 [0.99] |
| short-pods | 8 | 0.54 [1.01] | 0.83 [2.34] | 1.30 [3.62] |
| short-pods | 10 | 10.29 [49.11] | 11.02 [55.32] | 11.07 [53.74] |
| short-pods | 12 | 41.47 [157.81] ✗2 crash | 41.17 [156.61] ✗2 crash | 44.19 [168.71] ✗2 crash |
| underslung-lift | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.28 [0.31] |
| underslung-lift | 4 | 0.28 [0.33] | 0.28 [0.33] | 0.36 [0.62] |
| underslung-lift | 6.5 | 0.31 [0.37] | 0.36 [0.54] | 0.50 [1.03] |
| underslung-lift | 8 | 0.73 [1.79] | 1.19 [4.53] | 1.61 [5.77] |
| underslung-lift | 10 | 10.93 [51.53] | 10.88 [57.24] | 12.11 [62.57] |
| underslung-lift | 12 | 45.23 [181.38] ✗1 crash | 44.86 [185.97] ✗1 crash | 48.90 [188.84] ✗2 crash |
| canted-lift | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.32] |
| canted-lift | 4 | 0.30 [0.33] | 0.30 [0.35] | 0.37 [0.54] |
| canted-lift | 6.5 | 0.34 [0.41] | 0.36 [0.46] | 0.50 [1.14] |
| canted-lift | 8 | 0.49 [0.63] | 0.60 [1.28] | 1.51 [4.66] |
| canted-lift | 10 | 6.09 [26.82] | 7.61 [31.50] | 7.65 [31.41] |
| canted-lift | 12 | 37.60 [160.98] ✗1 crash | 42.89 [164.97] ✗1 crash | 42.02 [165.79] ✗1 crash |
| low-boom | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.31] |
| low-boom | 4 | 0.28 [0.33] | 0.28 [0.33] | 0.37 [0.65] |
| low-boom | 6.5 | 0.31 [0.36] | 0.35 [0.48] | 0.54 [1.26] |
| low-boom | 8 | 0.44 [0.80] | 0.75 [2.20] | 0.91 [2.68] |
| low-boom | 10 | 9.86 [44.62] | 10.96 [47.59] | 13.61 [51.40] |
| low-boom | 12 | 33.87 [151.59] ✗2 crash | 33.25 [148.95] ✗2 crash | 33.58 [152.97] ✗1 crash |
| swap-pusher | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.31] |
| swap-pusher | 4 | 0.28 [0.32] | 0.29 [0.35] | 0.37 [0.70] |
| swap-pusher | 6.5 | 0.34 [0.52] | 0.35 [0.46] | 0.56 [1.30] |
| swap-pusher | 8 | 0.38 [0.47] | 0.55 [0.96] | 0.76 [1.51] |
| swap-pusher | 10 | 5.86 [28.99] | 6.92 [31.21] | 6.61 [25.68] |
| swap-pusher | 12 | 25.27 [130.78] | 23.43 [120.22] | 16.40 [78.20] |
| tailboom-bars | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.28 [0.31] |
| tailboom-bars | 4 | 0.28 [0.32] | 0.28 [0.32] | 0.34 [0.51] |
| tailboom-bars | 6.5 | 0.30 [0.36] | 0.32 [0.43] | 0.49 [1.11] |
| tailboom-bars | 8 | 0.77 [2.13] | 1.05 [3.85] | 1.37 [4.05] |
| tailboom-bars | 10 | 3.87 [11.58] | 4.99 [14.24] | 5.16 [14.44] |
| tailboom-bars | 12 | 30.33 [138.01] | 32.10 [143.64] ✗2 crash | 33.04 [147.27] ✗1 crash |
| collective-shaft | 0 | 0.28 [0.31] | 0.28 [0.31] | 0.29 [0.31] |
| collective-shaft | 4 | 0.29 [0.32] | 0.29 [0.33] | 0.36 [0.53] |
| collective-shaft | 6.5 | 0.32 [0.38] | 0.35 [0.54] | 0.44 [0.91] |
| collective-shaft | 8 | 1.47 [5.14] | 1.47 [5.14] | 1.53 [5.14] |
| collective-shaft | 10 | 2.61 [7.73] | 2.34 [7.84] | 3.10 [7.81] |
| collective-shaft | 12 | 4.63 [13.05] ✗1 crash | 4.03 [8.16] ✗1 crash | 2.97 [5.78] ✗1 crash |

**G9 true hold error (m), max tilt in hover (deg) and mean hover power (W), means**

| design | wind m/s | gust 0: true / tilt / W | gust 3.5: true / tilt / W | gust 6: true / tilt / W |
|---|---|---|---|---|
| ref | 0 | 0.61 / 1.1 / 1148 | 0.61 / 2.5 / 1147 | 0.63 / 4.9 / 1147 |
| ref | 4 | 0.61 / 4.4 / 1141 | 0.63 / 7.5 / 1142 | 0.71 / 11.5 / 1147 |
| ref | 6.5 | 0.62 / 10.0 / 1220 | 0.71 / 12.8 / 1225 | 0.84 / 15.5 / 1233 |
| ref | 8 | 0.98 / 18.2 / 1345 | 1.16 / 20.7 / 1363 | 1.48 / 25.0 / 1359 |
| ref | 10 | 10.94 / 26.7 / 1697 | 13.64 / 26.1 / 1686 | 12.10 / 24.7 / 1560 |
| ref | 12 | 42.50 / 31.5 / 1930 | 49.95 / 34.2 / 1878 | 49.35 / 36.4 / 1915 |
| wingtip-tilt | 0 | 0.61 / 1.1 / 1233 | 0.61 / 2.5 / 1232 | 0.63 / 4.9 / 1231 |
| wingtip-tilt | 4 | 0.61 / 4.4 / 1202 | 0.63 / 7.4 / 1202 | 0.69 / 11.3 / 1202 |
| wingtip-tilt | 6.5 | 0.62 / 9.6 / 1250 | 0.66 / 12.4 / 1255 | 0.88 / 14.9 / 1259 |
| wingtip-tilt | 8 | 0.63 / 17.0 / 1333 | 0.87 / 17.3 / 1344 | 2.28 / 19.4 / 1401 |
| wingtip-tilt | 10 | 29.18 / 26.5 / 1925 | 31.77 / 26.5 / 1932 | 33.59 / 26.8 / 1938 |
| wingtip-tilt | 12 | 77.05 / 31.2 / 2053 | 80.19 / 31.0 / 2070 | 82.52 / 31.0 / 2078 |
| wide-booms | 0 | 0.61 / 1.1 / 1156 | 0.61 / 2.5 / 1155 | 0.63 / 4.9 / 1154 |
| wide-booms | 4 | 0.61 / 4.4 / 1145 | 0.63 / 7.4 / 1148 | 0.70 / 11.3 / 1152 |
| wide-booms | 6.5 | 0.62 / 9.8 / 1225 | 0.66 / 12.2 / 1232 | 0.86 / 14.6 / 1239 |
| wide-booms | 8 | 0.65 / 17.4 / 1333 | 1.12 / 18.0 / 1363 | 1.26 / 19.5 / 1350 |
| wide-booms | 10 | 13.69 / 34.0 / 1850 | 17.51 / 38.7 / 1823 | 15.72 / 34.0 / 1830 |
| wide-booms | 12 | 39.21 / 30.5 / 1888 | 37.76 / 28.0 / 2029 | 40.44 / 28.1 / 1943 |
| long-front-arm | 0 | 0.61 / 1.1 / 1154 | 0.61 / 2.5 / 1153 | 0.63 / 4.9 / 1152 |
| long-front-arm | 4 | 0.61 / 4.4 / 1136 | 0.63 / 7.5 / 1137 | 0.70 / 11.5 / 1142 |
| long-front-arm | 6.5 | 0.62 / 10.0 / 1205 | 0.69 / 12.2 / 1211 | 0.87 / 14.9 / 1218 |
| long-front-arm | 8 | 0.95 / 18.2 / 1321 | 1.18 / 21.5 / 1349 | 1.52 / 24.3 / 1349 |
| long-front-arm | 10 | 11.26 / 26.4 / 1718 | 10.65 / 29.7 / 1615 | 11.18 / 26.8 / 1563 |
| long-front-arm | 12 | 34.12 / 29.9 / 1925 | 35.20 / 29.4 / 1962 | 42.03 / 30.2 / 1888 |
| short-pods | 0 | 0.60 / 1.1 / 1088 | 0.61 / 2.5 / 1087 | 0.63 / 5.0 / 1086 |
| short-pods | 4 | 0.61 / 4.4 / 1077 | 0.63 / 7.6 / 1079 | 0.70 / 11.6 / 1083 |
| short-pods | 6.5 | 0.62 / 10.1 / 1157 | 0.71 / 12.7 / 1163 | 0.84 / 18.0 / 1172 |
| short-pods | 8 | 0.77 / 17.4 / 1254 | 1.14 / 21.0 / 1283 | 1.61 / 24.6 / 1275 |
| short-pods | 10 | 10.52 / 29.4 / 1649 | 11.13 / 26.8 / 1576 | 11.29 / 27.6 / 1644 |
| short-pods | 12 | 41.54 / 33.9 / 1683 | 41.24 / 34.0 / 1708 | 44.27 / 34.2 / 1720 |
| underslung-lift | 0 | 0.61 / 1.2 / 1137 | 0.61 / 2.5 / 1136 | 0.63 / 4.9 / 1135 |
| underslung-lift | 4 | 0.61 / 4.4 / 1123 | 0.63 / 7.4 / 1126 | 0.70 / 11.4 / 1131 |
| underslung-lift | 6.5 | 0.62 / 9.9 / 1212 | 0.69 / 12.6 / 1217 | 0.83 / 15.5 / 1225 |
| underslung-lift | 8 | 0.97 / 17.9 / 1336 | 1.52 / 20.8 / 1362 | 1.95 / 25.7 / 1353 |
| underslung-lift | 10 | 11.25 / 26.5 / 1683 | 11.08 / 26.8 / 1720 | 12.32 / 27.1 / 1688 |
| underslung-lift | 12 | 45.31 / 29.4 / 1875 | 44.91 / 30.7 / 1894 | 49.05 / 31.1 / 1763 |
| canted-lift | 0 | 0.61 / 1.1 / 1162 | 0.61 / 2.4 / 1161 | 0.64 / 4.6 / 1159 |
| canted-lift | 4 | 0.61 / 3.9 / 1096 | 0.63 / 6.6 / 1096 | 0.67 / 10.2 / 1100 |
| canted-lift | 6.5 | 0.62 / 8.2 / 1143 | 0.69 / 11.3 / 1150 | 0.86 / 14.2 / 1159 |
| canted-lift | 8 | 0.67 / 16.2 / 1255 | 0.88 / 16.8 / 1268 | 1.79 / 23.0 / 1284 |
| canted-lift | 10 | 6.25 / 25.9 / 1650 | 7.80 / 23.0 / 1500 | 7.87 / 22.9 / 1524 |
| canted-lift | 12 | 37.62 / 30.3 / 1886 | 43.04 / 29.9 / 1913 | 42.08 / 31.3 / 1915 |
| low-boom | 0 | 0.61 / 1.2 / 1170 | 0.61 / 2.5 / 1169 | 0.63 / 4.9 / 1168 |
| low-boom | 4 | 0.61 / 4.4 / 1161 | 0.63 / 7.4 / 1163 | 0.71 / 11.4 / 1167 |
| low-boom | 6.5 | 0.62 / 9.9 / 1238 | 0.67 / 12.3 / 1244 | 0.87 / 15.0 / 1251 |
| low-boom | 8 | 0.68 / 17.6 / 1345 | 1.02 / 17.8 / 1354 | 1.18 / 20.0 / 1366 |
| low-boom | 10 | 9.94 / 33.3 / 1696 | 11.05 / 34.9 / 1690 | 13.85 / 34.4 / 1665 |
| low-boom | 12 | 34.00 / 31.1 / 1926 | 33.36 / 36.5 / 1931 | 33.80 / 30.7 / 1953 |
| swap-pusher | 0 | 0.61 / 1.1 / 1101 | 0.61 / 2.4 / 1100 | 0.63 / 4.8 / 1100 |
| swap-pusher | 4 | 0.61 / 4.2 / 1112 | 0.65 / 7.6 / 1114 | 0.74 / 11.9 / 1119 |
| swap-pusher | 6.5 | 0.63 / 10.2 / 1213 | 0.69 / 13.1 / 1220 | 0.88 / 16.7 / 1229 |
| swap-pusher | 8 | 0.65 / 15.4 / 1343 | 0.87 / 18.1 / 1356 | 1.08 / 23.3 / 1362 |
| swap-pusher | 10 | 6.05 / 28.5 / 1615 | 7.11 / 31.8 / 1622 | 6.76 / 32.9 / 1632 |
| swap-pusher | 12 | 25.40 / 33.6 / 1862 | 23.47 / 36.4 / 1920 | 16.50 / 33.1 / 1944 |
| tailboom-bars | 0 | 0.61 / 1.2 / 1140 | 0.61 / 2.5 / 1138 | 0.63 / 4.8 / 1138 |
| tailboom-bars | 4 | 0.61 / 4.3 / 1104 | 0.63 / 7.1 / 1106 | 0.69 / 11.1 / 1111 |
| tailboom-bars | 6.5 | 0.62 / 9.5 / 1191 | 0.66 / 11.9 / 1197 | 0.83 / 14.4 / 1204 |
| tailboom-bars | 8 | 1.02 / 17.7 / 1321 | 1.35 / 19.4 / 1341 | 1.71 / 24.5 / 1328 |
| tailboom-bars | 10 | 4.11 / 26.7 / 1709 | 5.18 / 25.1 / 1677 | 5.21 / 26.6 / 1566 |
| tailboom-bars | 12 | 30.40 / 31.8 / 1967 | 32.20 / 34.8 / 1913 | 33.12 / 35.4 / 2006 |
| collective-shaft | 0 | 0.61 / 1.2 / 1261 | 0.61 / 2.5 / 1260 | 0.64 / 4.7 / 1258 |
| collective-shaft | 4 | 0.61 / 4.2 / 1189 | 0.63 / 7.1 / 1188 | 0.67 / 10.8 / 1191 |
| collective-shaft | 6.5 | 0.62 / 9.0 / 1202 | 0.68 / 12.2 / 1210 | 0.80 / 14.3 / 1218 |
| collective-shaft | 8 | 1.69 / 27.9 / 1379 | 1.72 / 28.1 / 1388 | 1.72 / 30.0 / 1405 |
| collective-shaft | 10 | 2.75 / 35.7 / 1616 | 2.45 / 32.5 / 1612 | 3.26 / 37.0 / 1657 |
| collective-shaft | 12 | 4.76 / 44.3 / 1866 | 4.18 / 45.1 / 1920 | 3.02 / 41.9 / 1943 |

**G9 max wind for < 2 m hold (≥ 2/3 of seeds from every direction)**

| gust | hold measure | ref | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 m/s | controller | 6.5 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 6.5 m/s | 6.5 m/s |
| 0 m/s | true | 6.5 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 8 m/s | 6.5 m/s | 6.5 m/s |
| 3.5 m/s | controller | 6.5 m/s | 8 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 8 m/s | 6.5 m/s | 8 m/s | 6.5 m/s | 6.5 m/s |
| 3.5 m/s | true | 6.5 m/s | 8 m/s | 8 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 8 m/s | 6.5 m/s | 8 m/s | 6.5 m/s | 6.5 m/s |
| 6 m/s | controller | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 8 m/s | 6.5 m/s | 6.5 m/s |
| 6 m/s | true | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 6.5 m/s | 8 m/s | 6.5 m/s | 6.5 m/s |

## G10 — Turbulence intensity

*How does turbulence intensity at the operations wind affect transition-mission success and altitude keeping?*

Method: transition-test at 6.5 m/s mean wind from 0° and 90° with Dryden turbulence none / light / moderate / severe (MIL-HDBK-1797 W20 = 15 / 30 / 45 kt), seeds 0/5/9; D-G1 scoring (validate.js mission criteria AND no operational-limit violation)

**G10 metrics by turbulence level (means; worst in brackets)**

| design | level | passes | alt loss m | td speed m/s | max load g | quad-chutes | failures |
|---|---|---|---|---|---|---|---|
| ref | none | 6/6 | 0.27 [0.54] | 0.56 [0.65] | 2.09 | 0 | rotor-vrs |
| ref | light | 6/6 | 0.31 [0.63] | 0.60 [0.78] | 2.32 | 0 | rotor-vrs |
| ref | moderate | 5/6 | 0.70 [1.32] | 0.61 [0.79] | 3.09 | 0 | rotor-vrs, load |
| ref | severe | 0/6 | 0.73 [1.77] | 1.08 [2.11] | 3.41 | 2 | load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs, touchdown, speed-margin |
| wingtip-tilt | none | 6/6 | 0.11 [0.40] | 0.56 [0.64] | 1.96 | 0 | rotor-vrs |
| wingtip-tilt | light | 6/6 | 0.28 [0.51] | 0.60 [0.78] | 2.22 | 0 | rotor-vrs |
| wingtip-tilt | moderate | 4/6 | 0.79 [2.20] | 0.64 [0.91] | 2.69 | 1 | rotor-vrs, load, transitions |
| wingtip-tilt | severe | 0/6 | 0.45 [1.15] | 1.68 [5.11] | 3.68 | 2 | finished, touchdown, touchdown-tilt, load, rotor-vrs, back-alt-loss, back-balloon, back-stall, transitions, speed-margin |
| wide-booms | none | 6/6 | 0.17 [0.39] | 0.55 [0.64] | 2.00 | 0 | rotor-vrs |
| wide-booms | light | 6/6 | 0.28 [0.54] | 0.59 [0.80] | 2.43 | 0 | rotor-vrs |
| wide-booms | moderate | 4/6 | 0.81 [1.45] | 0.72 [1.44] | 2.94 | 0 | rotor-vrs, load |
| wide-booms | severe | 0/6 | 0.96 [3.45] | 1.26 [3.30] | 3.60 | 3 | touchdown, touchdown-tilt, load, back-balloon, rotor-vrs, back-alt-loss, back-stall, transitions, speed-margin |
| long-front-arm | none | 6/6 | 0.21 [0.46] | 0.56 [0.65] | 2.10 | 0 | rotor-vrs |
| long-front-arm | light | 5/6 | 0.30 [0.61] | 0.58 [0.79] | 2.49 | 0 | rotor-vrs, load |
| long-front-arm | moderate | 2/6 | 0.58 [1.13] | 0.68 [0.87] | 3.44 | 2 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, transitions |
| long-front-arm | severe | 0/6 | 1.03 [2.13] | 1.55 [3.67] | 3.97 | 2 | touchdown, touchdown-tilt, load, back-balloon, rotor-vrs, back-alt-loss, back-stall, transitions, front-balloon, speed-margin |
| short-pods | none | 6/6 | 0.28 [0.52] | 0.56 [0.63] | 2.03 | 0 | rotor-vrs |
| short-pods | light | 6/6 | 0.35 [0.71] | 0.57 [0.78] | 2.13 | 0 | rotor-vrs |
| short-pods | moderate | 4/6 | 0.56 [1.20] | 0.62 [0.88] | 3.89 | 1 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, transitions |
| short-pods | severe | 0/6 | 0.94 [2.23] | 1.05 [1.89] | 4.05 | 3 | load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs, touchdown, touchdown-tilt |
| underslung-lift | none | 6/6 | 0.26 [0.53] | 0.55 [0.64] | 2.06 | 0 | rotor-vrs |
| underslung-lift | light | 6/6 | 0.30 [0.61] | 0.60 [0.80] | 2.30 | 0 | rotor-vrs |
| underslung-lift | moderate | 4/6 | 0.83 [2.11] | 0.54 [0.81] | 3.26 | 0 | rotor-vrs, load |
| underslung-lift | severe | 0/6 | 0.96 [1.69] | 0.86 [1.69] | 3.58 | 3 | touchdown, touchdown-tilt, load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs, speed-margin |
| canted-lift | none | 6/6 | 0.13 [0.39] | 0.55 [0.64] | 2.02 | 0 | rotor-vrs |
| canted-lift | light | 6/6 | 0.29 [0.57] | 0.59 [0.86] | 2.29 | 0 | rotor-vrs |
| canted-lift | moderate | 4/6 | 0.72 [1.31] | 0.65 [0.74] | 3.92 | 1 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, transitions |
| canted-lift | severe | 0/6 | 0.37 [0.72] | 0.64 [1.27] | 3.72 | 3 | load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs |
| low-boom | none | 6/6 | 0.26 [0.55] | 0.56 [0.64] | 2.03 | 0 | rotor-vrs |
| low-boom | light | 5/6 | 0.29 [0.60] | 0.66 [0.90] | 2.51 | 1 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, transitions |
| low-boom | moderate | 4/6 | 0.56 [0.91] | 0.56 [0.94] | 3.02 | 0 | rotor-vrs, load |
| low-boom | severe | 0/6 | 0.78 [2.06] | 1.15 [2.37] | 3.62 | 3 | touchdown, touchdown-tilt, load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs |
| swap-pusher | none | 6/6 | 0.11 [0.40] | 0.55 [0.62] | 1.61 | 0 | rotor-vrs |
| swap-pusher | light | 5/6 | 0.28 [0.73] | 0.68 [0.98] | 2.64 | 0 | rotor-vrs, load |
| swap-pusher | moderate | 3/6 | 0.65 [1.64] | 0.54 [0.76] | 3.13 | 1 | rotor-vrs, load, back-balloon, back-alt-loss, back-stall, transitions |
| swap-pusher | severe | 0/6 | 0.84 [2.26] | 0.87 [1.20] | 6.58 | 5 | load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs, front-balloon |
| tailboom-bars | none | 6/6 | 0.27 [0.55] | 0.56 [0.64] | 2.13 | 0 | rotor-vrs |
| tailboom-bars | light | 6/6 | 0.31 [0.66] | 0.59 [0.90] | 2.28 | 0 | rotor-vrs |
| tailboom-bars | moderate | 4/6 | 0.79 [1.30] | 0.57 [0.77] | 3.77 | 1 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, transitions |
| tailboom-bars | severe | 0/6 | 0.75 [1.40] | 1.44 [3.21] | 3.95 | 2 | touchdown, load, back-alt-loss, back-balloon, back-stall, transitions, rotor-vrs, front-balloon, touchdown-tilt |
| collective-shaft | none | 6/6 | 0.23 [0.40] | 0.55 [0.65] | 2.12 | 0 | rotor-vrs |
| collective-shaft | light | 6/6 | 0.28 [0.56] | 0.62 [0.84] | 1.85 | 0 | rotor-vrs |
| collective-shaft | moderate | 4/6 | 0.79 [1.49] | 0.61 [0.76] | 3.93 | 1 | rotor-vrs, load, back-alt-loss, back-balloon, back-stall, transitions |
| collective-shaft | severe | 0/6 | 0.65 [1.53] | 0.95 [1.61] | 3.72 | 1 | load, back-balloon, rotor-vrs, back-alt-loss, back-stall, transitions, touchdown-tilt, finished, touchdown, front-alt-loss, front-balloon, speed-margin |

## G11 — Model mismatch and sensor quality (no joint registry draws: they are defined on the three-design plan)

*Does each design still fly when the real aircraft differs from the controller's model, or with worse sensors?*

Method: plant perturbations of validate.js's mismatch cases (controller keeps the nominal model; realistic sensors) and sensor profiles ideal / realistic / degraded on the nominal plant; each calm (60 s cruise, steady-flight limit-cycle checks as validate.js) and 6.5 m/s from 90° (30 s cruise); seeds 0/5/9 (ideal sensors in calm air are deterministic: one run). campaign-3 JOINT DRAWS: 12 paired Latin-hypercube draws of every flight-acting entry of the uncertainty registry (src/analysis/uncertainty.js: drag, airfoil / wing, rotor and propeller, motor, ESC, avionics power, mass, CG and battery entries; the eval-stage entries are not flown), the SAME draw (u row) for every design (shared parameters take the same value, component parameters the same value wherever that component is used), flown as the plant while the controller keeps the nominal model (IMU at the nominal CG); draw i uses seed i in every design (common random numbers); calm (60 s cruise, steady checks) and 6.5 m/s from 90°

**G11 joint registry draws: paired outcome per draw (D-G1; plant mass Δ % / CG shift cm in brackets)**

| draw | environment | ref | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft |
|---|---|---|---|---|---|---|---|---|---|---|---|---|

Each draw perturbs every flight-acting registry entry at once (uncertainty.js makePlan without the eval-stage entries; Latin hypercube, lhsSeed 3101); the controller keeps the nominal model. A draw that one design passes and another fails is a paired difference of the design (same parameter draw, same seed).

**G11 passes and failing checks**

| case | environment | ref | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| mass+15% | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 (rotor-vrs) | 3/3 | 3/3 |
| mass+15% | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 2/3 (back-alt-loss, back-balloon, back-stall, speed-margin, transitions, rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| thrust−8% | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| thrust−8% | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| CG 3 cm fwd | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| CG 3 cm fwd | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| CG 3 cm aft | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| CG 3 cm aft | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 2/3 (rotor-vrs, load) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| inertia+20% | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| inertia+20% | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 2/3 (rotor-vrs, load) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| inertia−20% | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| inertia−20% | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 2/3 (rotor-vrs, load) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| sensors ideal | calm | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 |
| sensors ideal | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| sensors realistic | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| sensors realistic | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 2/3 (rotor-vrs, load) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |
| sensors degraded | calm | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| sensors degraded | 6.5 m/s cross (90°) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) | 3/3 (rotor-vrs) |

## G12 — Single rotor failure

*What happens when one motor fails (or one prop loses half its blade area) in each flight phase? NOTE: no design has fault detection or fault-tolerant control; this measures the inherent tolerance of airframe + INDI/WLS allocation + quad-chute logic.*

Method: transition-test (10 s hover so the hover fault fires 5 s into it, 30 s cruise) with a plant-only fault (src/sim/faults.js) on EVERY rotor in turn (each distinct role / side / position), at hover +5 s, front transition +2 s, cruise +10 s, back transition +2 s; 50 % blade-area degradation at hover and cruise; calm and 6.5 m/s from 90°; seeds 0/5; outcome: safe landing (landed — mission end or quad-chute landing — with touchdown ≤ 1.5 m/s and upright ≤ 15°), hard landing (landed upright faster), loss of aircraft (crash, tip-over or not landed). campaign-3: the audited cruise policy is in effect (control.fwDiffThrust 'auto': control surfaces first, differential thrust of a running mirror pair only as the stage-2 effector when the surfaces saturate); D-G1: success = safe landing AND no operational-limit violation AND no numerical / solver failure (DOMAIN-only both ways); the outcome classes alone are reported next to it

**G12 safe-landing rate: D-G1 (no operational-limit violation) vs outcome class alone (campaign-2 definition)**

| condition | ref: D-G1 / outcome only (limit violations) | wingtip-tilt: D-G1 / outcome only (limit violations) | wide-booms: D-G1 / outcome only (limit violations) | long-front-arm: D-G1 / outcome only (limit violations) | short-pods: D-G1 / outcome only (limit violations) | underslung-lift: D-G1 / outcome only (limit violations) | canted-lift: D-G1 / outcome only (limit violations) | low-boom: D-G1 / outcome only (limit violations) | swap-pusher: D-G1 / outcome only (limit violations) | tailboom-bars: D-G1 / outcome only (limit violations) | collective-shaft: D-G1 / outcome only (limit violations) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| fail hover | 1/16 / 1/16 | 0/16 / 0/16 | 0/16 / 0/16 | 6/16 / 6/16 | 0/16 / 0/16 | 1/16 / 1/16 | 0/16 / 0/16 | 2/16 / 2/16 | 0/16 / 0/16 | 2/16 / 2/16 | 0/16 / 0/16 |
| fail front | 4/16 / 4/16 | 6/16 / 6/16 | 2/16 / 3/16 (load ×1) | 2/16 / 3/16 (load ×1) | 1/16 / 1/16 | 2/16 / 2/16 | 0/16 / 0/16 | 4/16 / 4/16 | 0/16 / 0/16 | 6/16 / 6/16 | 0/16 / 0/16 |
| fail cruise | 5/16 / 5/16 | 6/16 / 6/16 | 6/16 / 6/16 | 2/12 / 2/12 | 0/16 / 0/16 | 5/16 / 5/16 | 0/16 / 0/16 | 7/16 / 7/16 | 2/16 / 2/16 | 3/16 / 4/16 (load ×1) | 0/16 / 0/16 |
| fail back | 5/16 / 5/16 | 7/16 / 7/16 | 6/16 / 6/16 | 3/12 / 3/12 | 0/16 / 0/16 | 5/16 / 5/16 | 0/16 / 0/16 | 5/16 / 5/16 | 1/16 / 1/16 | 5/16 / 6/16 (load ×1) | 0/16 / 0/16 |
| degrade 50% hover | 15/16 / 16/16 (load ×1) | 16/16 / 16/16 | 16/16 / 16/16 | 15/16 / 16/16 (load ×1) | 16/16 / 16/16 | 15/16 / 16/16 (load ×1) | 16/16 / 16/16 | 16/16 / 16/16 | 16/16 / 16/16 | 14/16 / 16/16 (load ×2) | 14/16 / 14/16 |
| degrade 50% cruise | 16/16 / 16/16 | 16/16 / 16/16 | 16/16 / 16/16 | 12/12 / 12/12 | 16/16 / 16/16 | 16/16 / 16/16 | 16/16 / 16/16 | 16/16 / 16/16 | 16/16 / 16/16 | 12/16 / 16/16 (load ×4) | 15/16 / 15/16 |

**G12 cruise motor failure: continue wing-borne vs convert (fwDiffThrust auto; counts over rotors × environments × seeds)**

| design | rotor role | continued | abort / early conversion | quad-chute | crash in airplane mode | safe landings (D-G1) |
|---|---|---|---|---|---|---|
| ref | tilt | 0 | 6 | 0 | 2 | 5/8 |
| ref | lift | 0 | 1 | 0 | 7 | 0/8 |
| wingtip-tilt | tilt | 0 | 8 | 0 | 0 | 0/8 |
| wingtip-tilt | lift | 7 | 0 | 0 | 1 | 6/8 |
| wide-booms | tilt | 0 | 6 | 0 | 2 | 6/8 |
| wide-booms | lift | 0 | 5 | 0 | 3 | 0/8 |
| long-front-arm | tilt | 0 | 3 | 0 | 3 | 2/6 |
| long-front-arm | lift | 0 | 0 | 0 | 6 | 0/6 |
| short-pods | tilt | 1 | 2 | 0 | 5 | 0/8 |
| short-pods | lift | 1 | 1 | 0 | 6 | 0/8 |
| underslung-lift | tilt | 1 | 4 | 0 | 3 | 5/8 |
| underslung-lift | lift | 1 | 0 | 0 | 7 | 0/8 |
| canted-lift | tilt | 0 | 6 | 0 | 2 | 0/8 |
| canted-lift | lift | 0 | 3 | 0 | 5 | 0/8 |
| low-boom | tilt | 1 | 6 | 0 | 1 | 7/8 |
| low-boom | lift | 0 | 2 | 0 | 6 | 0/8 |
| swap-pusher | tilt | 0 | 6 | 0 | 2 | 2/8 |
| swap-pusher | lift | 0 | 8 | 0 | 0 | 0/8 |
| tailboom-bars | tilt | 0 | 5 | 0 | 3 | 3/8 |
| tailboom-bars | lift | 0 | 2 | 0 | 6 | 0/8 |
| collective-shaft | tilt | 0 | 2 | 0 | 6 | 0/8 |
| collective-shaft | lift | 0 | 1 | 0 | 7 | 0/8 |

Classification from the run events: a quad-chute event, any other abort (early back transition), a crash while wing-borne, else the mission continued to its planned back transition. The quadplane pusher is its only cruise thrust: its failure leaves no thrust (authority.js motor-out: not applicable).

**G12 outcomes per rotor (safe / hard / loss)**

| design | rotor | fail hover | fail front | fail cruise | fail back | degrade 50% hover | degrade 50% cruise |
|---|---|---|---|---|---|---|---|
| ref | 0 tilt-R (tilt right) | 0/0/4 | 2/1/1 | 1/0/3 | 2/0/2 | 4/0/0 | 4/0/0 |
| ref | 1 tilt-L (tilt left) | 1/0/3 | 2/0/2 | 4/0/0 | 3/0/1 | 4/0/0 | 4/0/0 |
| ref | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| ref | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| wingtip-tilt | 0 tilt-R (tilt right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| wingtip-tilt | 1 tilt-L (tilt left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| wingtip-tilt | 2 lift-R (lift right) | 0/0/4 | 3/1/0 | 3/1/0 | 4/0/0 | 4/0/0 | 4/0/0 |
| wingtip-tilt | 3 lift-L (lift left) | 0/0/4 | 3/0/1 | 3/0/1 | 3/0/1 | 4/0/0 | 4/0/0 |
| wide-booms | 0 tilt-R (tilt right) | 0/0/4 | 0/0/4 | 2/0/2 | 2/0/2 | 4/0/0 | 4/0/0 |
| wide-booms | 1 tilt-L (tilt left) | 0/0/4 | 3/0/1 | 4/0/0 | 4/0/0 | 4/0/0 | 4/0/0 |
| wide-booms | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| wide-booms | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| long-front-arm | 0 tilt-R (tilt right) | 2/0/2 | 1/0/3 | 1/0/2 | 2/0/1 | 4/0/0 | 3/0/0 |
| long-front-arm | 1 tilt-L (tilt left) | 4/0/0 | 2/0/2 | 1/0/2 | 1/0/2 | 4/0/0 | 3/0/0 |
| long-front-arm | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/3 | 0/0/3 | 4/0/0 | 3/0/0 |
| long-front-arm | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/3 | 0/0/3 | 4/0/0 | 3/0/0 |
| short-pods | 0 tilt-R (tilt right) | 0/0/4 | 0/1/3 | 0/1/3 | 0/0/4 | 4/0/0 | 4/0/0 |
| short-pods | 1 tilt-L (tilt left) | 0/0/4 | 1/2/1 | 0/0/4 | 0/1/3 | 4/0/0 | 4/0/0 |
| short-pods | 2 lift-R (lift right) | 0/0/4 | 0/1/3 | 0/1/3 | 0/1/3 | 4/0/0 | 4/0/0 |
| short-pods | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| underslung-lift | 0 tilt-R (tilt right) | 0/0/4 | 1/0/3 | 1/0/3 | 2/0/2 | 4/0/0 | 4/0/0 |
| underslung-lift | 1 tilt-L (tilt left) | 1/0/3 | 1/0/3 | 4/0/0 | 3/0/1 | 4/0/0 | 4/0/0 |
| underslung-lift | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/1/3 | 0/0/4 | 4/0/0 | 4/0/0 |
| underslung-lift | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| canted-lift | 0 tilt-R (tilt right) | 0/1/3 | 0/1/3 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| canted-lift | 1 tilt-L (tilt left) | 0/0/4 | 0/0/4 | 0/1/3 | 0/0/4 | 4/0/0 | 4/0/0 |
| canted-lift | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| canted-lift | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| low-boom | 0 tilt-R (tilt right) | 2/0/2 | 2/0/2 | 3/0/1 | 3/0/1 | 4/0/0 | 4/0/0 |
| low-boom | 1 tilt-L (tilt left) | 0/0/4 | 2/0/2 | 4/0/0 | 2/0/2 | 4/0/0 | 4/0/0 |
| low-boom | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| low-boom | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| swap-pusher | 0 tilt-R (tilt right) | 0/0/4 | 0/0/4 | 0/1/3 | 1/0/3 | 4/0/0 | 4/0/0 |
| swap-pusher | 1 tilt-L (tilt left) | 0/0/4 | 0/0/4 | 2/0/2 | 0/0/4 | 4/0/0 | 4/0/0 |
| swap-pusher | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| swap-pusher | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailboom-bars | 0 tilt-R (tilt right) | 1/0/3 | 3/0/1 | 1/0/3 | 2/0/2 | 4/0/0 | 4/0/0 |
| tailboom-bars | 1 tilt-L (tilt left) | 1/0/3 | 3/0/1 | 3/0/1 | 4/0/0 | 4/0/0 | 4/0/0 |
| tailboom-bars | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| tailboom-bars | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| collective-shaft | 0 tilt-R (tilt right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/1/3 | 4/0/0 | 4/0/0 |
| collective-shaft | 1 tilt-L (tilt left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 4/0/0 |
| collective-shaft | 2 lift-R (lift right) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 4/0/0 | 3/0/1 |
| collective-shaft | 3 lift-L (lift left) | 0/0/4 | 0/0/4 | 0/0/4 | 0/0/4 | 2/0/2 | 4/0/0 |

**G12 consequences (means over landed runs; crash reasons)**

| design | condition | safe / hard / loss | min height AGL m (mean) | td speed m/s | max attitude deg | quad-chutes | crash reasons |
|---|---|---|---|---|---|---|---|
| ref | fail hover | 1/0/15 | 2.5 | 0.63 | 34 | 8 | ground impact at 13.8 m/s in mode land; ground impact at 13.2 m/s in mode land; ground impact at 4.9 m/s in mode back; ground impact at 7.7 m/s in mode hover; ground impact at 13.9 m/s in mode land; ground impact at 18.0 m/s in mode land; ground impact at 5.4 m/s in mode hover; ground impact at 5.3 m/s in mode hover; ground impact at 7.8 m/s in mode hover; ground impact at 13.4 m/s in mode hover; ground impact at 5.5 m/s in mode hover; ground impact at 8.5 m/s in mode hover; ground impact at 9.3 m/s in mode hover |
| ref | fail front | 4/1/11 | 4.1 | 0.97 | 36 | 14 | ground impact at 12.6 m/s in mode back; ground impact at 13.2 m/s in mode back; ground impact at 16.7 m/s in mode hover; ground impact at 8.2 m/s in mode hover; ground impact at 8.1 m/s in mode hover; ground impact at 12.9 m/s in mode hover; ground impact at 10.7 m/s in mode hover; ground impact at 10.6 m/s in mode back; ground impact at 11.6 m/s in mode back |
| ref | fail cruise | 5/0/11 | 4.8 | 0.56 | 35 | 7 | ground impact at 11.3 m/s in mode hover; ground impact at 9.4 m/s in mode back; ground impact at 12.3 m/s in mode back; ground impact at 7.6 m/s in mode hover; ground impact at 7.1 m/s in mode hover; ground impact at 7.0 m/s in mode land; ground impact at 11.4 m/s in mode hover; ground impact at 8.8 m/s in mode hover; ground impact at 6.9 m/s in mode hover; ground impact at 12.4 m/s in mode back; ground impact at 10.7 m/s in mode back |
| ref | fail back | 5/0/11 | 6.3 | 0.61 | 37 | 7 | ground impact at 14.6 m/s in mode back; ground impact at 12.2 m/s in mode back; ground impact at 14.5 m/s in mode back; ground impact at 6.9 m/s in mode hover; ground impact at 6.1 m/s in mode land; ground impact at 7.0 m/s in mode land; ground impact at 11.2 m/s in mode hover; ground impact at 6.7 m/s in mode land; ground impact at 8.6 m/s in mode hover; ground impact at 12.1 m/s in mode back; ground impact at 10.7 m/s in mode back |
| ref | degrade 50% hover | 16/0/0 | 28.3 | 0.62 | 22 | 0 | — |
| ref | degrade 50% cruise | 16/0/0 | 28.5 | 0.62 | 22 | 0 | — |
| wingtip-tilt | fail hover | 0/0/16 | 0.4 | — | 49 | 7 | ground impact at 15.1 m/s in mode hover; ground impact at 15.3 m/s in mode hover; ground impact at 15.8 m/s in mode hover; ground impact at 14.7 m/s in mode hover; ground impact at 15.0 m/s in mode hover; ground impact at 17.3 m/s in mode hover; ground impact at 17.4 m/s in mode hover; ground impact at 8.4 m/s in mode hover; ground impact at 8.7 m/s in mode hover; unplanned ground contact at 2.0 m/s in mode hover; ground impact at 4.7 m/s in mode hover; ground impact at 10.2 m/s in mode back; ground impact at 10.4 m/s in mode hover |
| wingtip-tilt | fail front | 6/1/9 | 6.5 | 1.12 | 43 | 9 | ground impact at 19.0 m/s in mode hover; ground impact at 19.2 m/s in mode hover; ground impact at 7.6 m/s in mode hover; ground impact at 8.8 m/s in mode hover; ground impact at 19.3 m/s in mode hover; ground impact at 17.5 m/s in mode hover; ground impact at 18.3 m/s in mode hover; ground impact at 6.1 m/s in mode hover |
| wingtip-tilt | fail cruise | 6/1/9 | 6.3 | 1.11 | 97 | 8 | ground impact at 13.2 m/s in mode hover; ground impact at 14.3 m/s in mode hover; ground impact at 15.3 m/s in mode hover; ground impact at 13.9 m/s in mode hover; ground impact at 14.2 m/s in mode hover; ground impact at 13.6 m/s in mode hover; ground impact at 21.4 m/s in mode hover; ground impact at 20.9 m/s in mode hover; unplanned ground contact at 4.3 m/s in mode hover |
| wingtip-tilt | fail back | 7/0/9 | 8.7 | 1.00 | 31 | 5 | ground impact at 13.5 m/s in mode back; ground impact at 13.9 m/s in mode back; ground impact at 7.8 m/s in mode hover; ground impact at 12.0 m/s in mode hover; ground impact at 13.8 m/s in mode back; ground impact at 12.2 m/s in mode land; ground impact at 11.5 m/s in mode land; ground impact at 5.5 m/s in mode hover |
| wingtip-tilt | degrade 50% hover | 16/0/0 | 28.3 | 0.62 | 25 | 0 | — |
| wingtip-tilt | degrade 50% cruise | 16/0/0 | 28.6 | 0.63 | 22 | 0 | — |
| wide-booms | fail hover | 0/0/16 | 1.1 | — | 43 | 8 | ground impact at 12.3 m/s in mode land; ground impact at 11.4 m/s in mode land; ground impact at 12.0 m/s in mode back; ground impact at 11.3 m/s in mode land; ground impact at 12.2 m/s in mode land; ground impact at 17.2 m/s in mode hover; ground impact at 11.8 m/s in mode land; ground impact at 5.0 m/s in mode hover; ground impact at 6.7 m/s in mode hover; ground impact at 8.6 m/s in mode hover; ground impact at 7.7 m/s in mode hover; ground impact at 7.8 m/s in mode hover |
| wide-booms | fail front | 3/0/13 | 1.9 | 0.67 | 48 | 21 | ground impact at 10.6 m/s in mode hover; ground impact at 13.9 m/s in mode hover; ground impact at 16.7 m/s in mode hover; ground impact at 5.3 m/s in mode land; ground impact at 12.6 m/s in mode hover; ground impact at 9.5 m/s in mode hover; ground impact at 8.1 m/s in mode hover; ground impact at 4.7 m/s in mode land; ground impact at 10.5 m/s in mode land; ground impact at 8.5 m/s in mode back; ground impact at 8.2 m/s in mode hover; ground impact at 10.1 m/s in mode back; ground impact at 11.4 m/s in mode back |
| wide-booms | fail cruise | 6/0/10 | 9.4 | 0.65 | 37 | 11 | ground impact at 9.6 m/s in mode back; ground impact at 10.6 m/s in mode back; ground impact at 6.2 m/s in mode land; ground impact at 7.3 m/s in mode land; ground impact at 5.1 m/s in mode land; ground impact at 5.5 m/s in mode hover; ground impact at 8.7 m/s in mode land; ground impact at 5.9 m/s in mode land; ground impact at 13.2 m/s in mode back; ground impact at 8.6 m/s in mode land |
| wide-booms | fail back | 6/0/10 | 5.2 | 0.66 | 32 | 7 | ground impact at 7.8 m/s in mode hover; ground impact at 9.2 m/s in mode back; ground impact at 6.9 m/s in mode hover; ground impact at 6.4 m/s in mode land; ground impact at 7.7 m/s in mode land; ground impact at 7.6 m/s in mode hover; ground impact at 6.3 m/s in mode hover; ground impact at 7.3 m/s in mode hover; ground impact at 12.9 m/s in mode back; ground impact at 10.4 m/s in mode back |
| wide-booms | degrade 50% hover | 16/0/0 | 28.5 | 0.61 | 22 | 0 | — |
| wide-booms | degrade 50% cruise | 16/0/0 | 28.8 | 0.62 | 22 | 0 | — |
| long-front-arm | fail hover | 6/0/10 | 7.6 | 0.60 | 29 | 7 | ground impact at 9.7 m/s in mode back; ground impact at 12.9 m/s in mode back; ground impact at 7.3 m/s in mode hover; ground impact at 6.9 m/s in mode hover; ground impact at 9.5 m/s in mode hover; ground impact at 9.0 m/s in mode hover; ground impact at 7.1 m/s in mode hover; ground impact at 9.2 m/s in mode hover; ground impact at 8.4 m/s in mode hover |
| long-front-arm | fail front | 3/0/13 | 0.9 | 0.69 | 35 | 13 | ground impact at 12.6 m/s in mode back; ground impact at 14.8 m/s in mode back; ground impact at 6.4 m/s in mode hover; ground impact at 12.9 m/s in mode back; ground impact at 10.7 m/s in mode back; ground impact at 8.6 m/s in mode hover; ground impact at 8.5 m/s in mode hover; ground impact at 12.2 m/s in mode hover; ground impact at 11.1 m/s in mode hover; ground impact at 8.4 m/s in mode hover; ground impact at 10.4 m/s in mode back; ground impact at 11.3 m/s in mode back |
| long-front-arm | fail cruise | 2/0/10 | 3.5 | 0.56 | 27 | 3 | ground impact at 10.2 m/s in mode back; ground impact at 11.0 m/s in mode back; ground impact at 11.0 m/s in mode hover; ground impact at 11.7 m/s in mode back; ground impact at 8.9 m/s in mode hover; ground impact at 7.4 m/s in mode hover; ground impact at 7.3 m/s in mode land; ground impact at 9.4 m/s in mode hover; ground impact at 9.2 m/s in mode hover; ground impact at 12.8 m/s in mode back |
| long-front-arm | fail back | 3/0/9 | 4.4 | 0.54 | 30 | 4 | ground impact at 11.5 m/s in mode back; ground impact at 14.4 m/s in mode back; ground impact at 8.9 m/s in mode back; ground impact at 7.3 m/s in mode hover; ground impact at 9.1 m/s in mode land; ground impact at 7.2 m/s in mode land; ground impact at 8.6 m/s in mode land; ground impact at 12.4 m/s in mode back |
| long-front-arm | degrade 50% hover | 16/0/0 | 28.4 | 0.63 | 24 | 0 | — |
| long-front-arm | degrade 50% cruise | 12/0/0 | 28.5 | 0.63 | 22 | 0 | — |
| short-pods | fail hover | 0/0/16 | 1.1 | — | 27 | 4 | ground impact at 11.1 m/s in mode land; ground impact at 14.2 m/s in mode back; ground impact at 14.3 m/s in mode back; ground impact at 15.5 m/s in mode back; ground impact at 13.7 m/s in mode back; ground impact at 14.5 m/s in mode back; ground impact at 20.1 m/s in mode back; ground impact at 12.4 m/s in mode back; ground impact at 6.9 m/s in mode hover; ground impact at 10.3 m/s in mode hover; unplanned ground contact at 4.1 m/s in mode hover; ground impact at 6.8 m/s in mode hover; ground impact at 6.6 m/s in mode hover; ground impact at 7.6 m/s in mode hover; ground impact at 6.5 m/s in mode hover |
| short-pods | fail front | 1/4/11 | 7.0 | 2.84 | 43 | 17 | ground impact at 12.8 m/s in mode back; ground impact at 12.2 m/s in mode hover; ground impact at 5.1 m/s in mode land; ground impact at 12.6 m/s in mode hover; ground impact at 6.4 m/s in mode hover; ground impact at 8.7 m/s in mode land; ground impact at 7.4 m/s in mode land; ground impact at 8.5 m/s in mode land; ground impact at 4.7 m/s in mode land; ground impact at 7.4 m/s in mode hover; ground impact at 10.7 m/s in mode back |
| short-pods | fail cruise | 0/2/14 | 6.3 | 3.22 | 32 | 3 | ground impact at 13.9 m/s in mode back; ground impact at 12.9 m/s in mode back; ground impact at 13.2 m/s in mode back; ground impact at 10.0 m/s in mode land; ground impact at 10.6 m/s in mode back; ground impact at 11.6 m/s in mode back; ground impact at 6.5 m/s in mode hover; ground impact at 6.4 m/s in mode land; ground impact at 6.4 m/s in mode hover; ground impact at 6.1 m/s in mode land |
| short-pods | fail back | 0/2/14 | 5.6 | 2.12 | 34 | 5 | ground impact at 11.5 m/s in mode back; ground impact at 12.1 m/s in mode land; ground impact at 5.2 m/s in mode land; ground impact at 8.2 m/s in mode back; ground impact at 5.6 m/s in mode land; ground impact at 9.2 m/s in mode back; ground impact at 9.0 m/s in mode hover; ground impact at 6.2 m/s in mode hover; ground impact at 6.0 m/s in mode land; inverted near ground; ground impact at 7.1 m/s in mode hover; ground impact at 12.6 m/s in mode back; ground impact at 10.0 m/s in mode back |
| short-pods | degrade 50% hover | 16/0/0 | 28.7 | 0.65 | 22 | 0 | — |
| short-pods | degrade 50% cruise | 16/0/0 | 28.5 | 0.65 | 22 | 0 | — |
| underslung-lift | fail hover | 1/0/15 | 2.5 | 0.63 | 35 | 8 | ground impact at 12.7 m/s in mode land; ground impact at 13.1 m/s in mode land; ground impact at 11.4 m/s in mode back; ground impact at 12.3 m/s in mode back; ground impact at 13.7 m/s in mode land; ground impact at 13.8 m/s in mode land; ground impact at 16.4 m/s in mode land; ground impact at 5.7 m/s in mode hover; ground impact at 5.5 m/s in mode hover; ground impact at 5.6 m/s in mode hover; ground impact at 15.5 m/s in mode hover; ground impact at 5.8 m/s in mode hover; ground impact at 8.5 m/s in mode hover; ground impact at 7.3 m/s in mode hover |
| underslung-lift | fail front | 2/0/14 | 3.0 | 1.68 | 39 | 19 | ground impact at 14.5 m/s in mode hover; ground impact at 8.2 m/s in mode hover; ground impact at 8.6 m/s in mode land; ground impact at 12.2 m/s in mode back; ground impact at 13.1 m/s in mode back; ground impact at 20.1 m/s in mode hover; ground impact at 9.4 m/s in mode hover; ground impact at 8.1 m/s in mode hover; ground impact at 12.5 m/s in mode hover; ground impact at 8.8 m/s in mode hover; ground impact at 8.5 m/s in mode hover; ground impact at 10.0 m/s in mode back; ground impact at 11.6 m/s in mode back |
| underslung-lift | fail cruise | 5/1/10 | 5.6 | 1.19 | 31 | 4 | ground impact at 13.5 m/s in mode back; ground impact at 11.3 m/s in mode back; ground impact at 12.0 m/s in mode back; ground impact at 8.0 m/s in mode hover; ground impact at 8.3 m/s in mode hover; ground impact at 5.6 m/s in mode hover; ground impact at 9.1 m/s in mode hover; ground impact at 7.1 m/s in mode hover; ground impact at 12.5 m/s in mode back; ground impact at 10.4 m/s in mode back |
| underslung-lift | fail back | 5/0/11 | 5.9 | 0.61 | 35 | 9 | ground impact at 13.1 m/s in mode hover; ground impact at 7.0 m/s in mode back; ground impact at 12.1 m/s in mode hover; ground impact at 6.9 m/s in mode hover; ground impact at 6.2 m/s in mode land; ground impact at 5.1 m/s in mode land; ground impact at 9.5 m/s in mode hover; ground impact at 6.5 m/s in mode land; ground impact at 7.6 m/s in mode hover; ground impact at 12.7 m/s in mode back; ground impact at 6.8 m/s in mode land |
| underslung-lift | degrade 50% hover | 16/0/0 | 28.3 | 0.61 | 22 | 0 | — |
| underslung-lift | degrade 50% cruise | 16/0/0 | 28.5 | 0.63 | 22 | 0 | — |
| canted-lift | fail hover | 0/1/15 | 2.3 | 3.72 | 32 | 8 | ground impact at 6.3 m/s in mode land; ground impact at 10.4 m/s in mode back; ground impact at 10.6 m/s in mode hover; ground impact at 12.2 m/s in mode land; ground impact at 6.6 m/s in mode land; ground impact at 14.4 m/s in mode hover; ground impact at 9.2 m/s in mode hover; ground impact at 9.5 m/s in mode hover; ground impact at 10.4 m/s in mode hover; ground impact at 9.6 m/s in mode hover; ground impact at 9.3 m/s in mode hover; ground impact at 6.1 m/s in mode hover; ground impact at 7.5 m/s in mode hover; ground impact at 8.0 m/s in mode hover |
| canted-lift | fail front | 0/1/15 | 6.1 | 4.43 | 38 | 13 | ground impact at 5.6 m/s in mode land; ground impact at 14.1 m/s in mode land; ground impact at 10.5 m/s in mode hover; ground impact at 15.3 m/s in mode land; ground impact at 13.1 m/s in mode back; ground impact at 8.6 m/s in mode land; ground impact at 6.3 m/s in mode land; ground impact at 7.8 m/s in mode hover; ground impact at 8.2 m/s in mode hover; ground impact at 11.0 m/s in mode land; ground impact at 11.2 m/s in mode hover; ground impact at 7.9 m/s in mode hover; ground impact at 7.5 m/s in mode hover; ground impact at 10.2 m/s in mode back; ground impact at 11.5 m/s in mode back |
| canted-lift | fail cruise | 0/1/15 | 7.8 | 4.46 | 33 | 9 | ground impact at 6.6 m/s in mode land; ground impact at 6.3 m/s in mode land; ground impact at 7.7 m/s in mode land; ground impact at 9.7 m/s in mode back; ground impact at 5.9 m/s in mode land; ground impact at 4.7 m/s in mode land; ground impact at 6.9 m/s in mode land; ground impact at 5.6 m/s in mode land; ground impact at 7.7 m/s in mode hover; ground impact at 8.2 m/s in mode land; ground impact at 10.5 m/s in mode hover; ground impact at 7.1 m/s in mode land; ground impact at 7.9 m/s in mode hover; ground impact at 12.6 m/s in mode land |
| canted-lift | fail back | 0/0/16 | 8.1 | — | 37 | 9 | ground impact at 7.2 m/s in mode land; ground impact at 6.4 m/s in mode land; ground impact at 7.4 m/s in mode land; ground impact at 11.4 m/s in mode back; ground impact at 6.1 m/s in mode land; ground impact at 5.6 m/s in mode land; ground impact at 5.5 m/s in mode land; ground impact at 5.8 m/s in mode land; ground impact at 7.5 m/s in mode hover; ground impact at 7.2 m/s in mode hover; ground impact at 7.0 m/s in mode land; ground impact at 13.2 m/s in mode hover; ground impact at 7.1 m/s in mode land; ground impact at 7.0 m/s in mode hover; ground impact at 12.3 m/s in mode land; ground impact at 8.0 m/s in mode land |
| canted-lift | degrade 50% hover | 16/0/0 | 28.7 | 0.64 | 22 | 0 | — |
| canted-lift | degrade 50% cruise | 16/0/0 | 28.6 | 0.64 | 22 | 0 | — |
| low-boom | fail hover | 2/0/14 | 3.1 | 0.62 | 35 | 8 | ground impact at 10.7 m/s in mode land; ground impact at 7.1 m/s in mode back; ground impact at 10.9 m/s in mode land; ground impact at 10.6 m/s in mode land; ground impact at 9.7 m/s in mode land; ground impact at 9.8 m/s in mode land; ground impact at 6.3 m/s in mode hover; ground impact at 6.9 m/s in mode hover; ground impact at 12.2 m/s in mode hover; ground impact at 10.2 m/s in mode hover; ground impact at 6.7 m/s in mode hover; ground impact at 6.4 m/s in mode hover; ground impact at 7.9 m/s in mode hover; ground impact at 7.6 m/s in mode hover |
| low-boom | fail front | 4/0/12 | 4.7 | 0.52 | 39 | 15 | ground impact at 12.6 m/s in mode back; ground impact at 8.5 m/s in mode hover; ground impact at 13.3 m/s in mode back; ground impact at 13.6 m/s in mode back; ground impact at 9.5 m/s in mode hover; ground impact at 8.0 m/s in mode hover; ground impact at 13.1 m/s in mode hover; unplanned ground contact at 4.4 m/s in mode hover; ground impact at 8.6 m/s in mode hover; ground impact at 9.2 m/s in mode hover; ground impact at 10.2 m/s in mode back; ground impact at 11.6 m/s in mode back |
| low-boom | fail cruise | 7/0/9 | 6.8 | 0.68 | 32 | 8 | ground impact at 13.1 m/s in mode back; ground impact at 8.5 m/s in mode hover; ground impact at 7.3 m/s in mode hover; ground impact at 7.9 m/s in mode land; ground impact at 9.3 m/s in mode hover; ground impact at 6.2 m/s in mode hover; ground impact at 7.0 m/s in mode land; ground impact at 12.2 m/s in mode back; ground impact at 9.2 m/s in mode land |
| low-boom | fail back | 5/0/11 | 8.1 | 0.59 | 32 | 7 | ground impact at 11.8 m/s in mode back; ground impact at 8.0 m/s in mode hover; ground impact at 12.9 m/s in mode hover; ground impact at 7.5 m/s in mode hover; ground impact at 6.4 m/s in mode land; ground impact at 6.8 m/s in mode land; ground impact at 9.3 m/s in mode hover; ground impact at 5.5 m/s in mode land; ground impact at 12.1 m/s in mode back; ground impact at 10.9 m/s in mode back |
| low-boom | degrade 50% hover | 16/0/0 | 28.3 | 0.61 | 22 | 0 | — |
| low-boom | degrade 50% cruise | 16/0/0 | 28.6 | 0.59 | 22 | 0 | — |
| swap-pusher | fail hover | 0/0/16 | 1.7 | — | 48 | 6 | ground impact at 9.2 m/s in mode land; ground impact at 8.8 m/s in mode land; ground impact at 6.4 m/s in mode hover; ground impact at 6.5 m/s in mode hover; ground impact at 8.6 m/s in mode land; ground impact at 8.2 m/s in mode land; ground impact at 6.9 m/s in mode land; ground impact at 7.6 m/s in mode land; ground impact at 11.1 m/s in mode hover; ground impact at 12.7 m/s in mode hover; ground impact at 9.6 m/s in mode hover; ground impact at 10.1 m/s in mode hover; ground impact at 12.6 m/s in mode hover; ground impact at 10.5 m/s in mode hover; ground impact at 16.8 m/s in mode hover; ground impact at 25.9 m/s in mode hover |
| swap-pusher | fail front | 0/0/16 | 2.1 | 2.88 | 59 | 19 | ground impact at 9.6 m/s in mode hover; ground impact at 9.7 m/s in mode hover; ground impact at 4.8 m/s in mode land; ground impact at 9.6 m/s in mode land; ground impact at 9.8 m/s in mode hover; ground impact at 7.9 m/s in mode hover; ground impact at 8.8 m/s in mode land; ground impact at 10.3 m/s in mode hover; ground impact at 11.8 m/s in mode hover; ground impact at 10.5 m/s in mode back; ground impact at 12.4 m/s in mode hover; ground impact at 13.9 m/s in mode hover; ground impact at 25.1 m/s in mode hover |
| swap-pusher | fail cruise | 2/1/13 | 3.4 | 1.58 | 56 | 14 | ground impact at 7.5 m/s in mode land; ground impact at 12.3 m/s in mode land; ground impact at 9.5 m/s in mode hover; ground impact at 8.0 m/s in mode land; ground impact at 7.8 m/s in mode land; ground impact at 16.3 m/s in mode hover; ground impact at 15.3 m/s in mode hover; ground impact at 7.9 m/s in mode hover; ground impact at 8.7 m/s in mode hover; ground impact at 16.0 m/s in mode hover; ground impact at 19.3 m/s in mode hover; ground impact at 10.2 m/s in mode hover; ground impact at 19.3 m/s in mode land |
| swap-pusher | fail back | 1/0/15 | 4.0 | 1.91 | 61 | 9 | ground impact at 9.5 m/s in mode hover; ground impact at 9.3 m/s in mode hover; ground impact at 9.2 m/s in mode hover; ground impact at 9.1 m/s in mode hover; ground impact at 9.4 m/s in mode hover; ground impact at 8.1 m/s in mode hover; ground impact at 15.2 m/s in mode hover; ground impact at 14.9 m/s in mode hover; ground impact at 18.7 m/s in mode land; ground impact at 7.7 m/s in mode land; ground impact at 15.0 m/s in mode hover; ground impact at 15.7 m/s in mode hover; ground impact at 11.8 m/s in mode hover; ground impact at 11.9 m/s in mode land |
| swap-pusher | degrade 50% hover | 16/0/0 | 29.1 | 0.63 | 23 | 0 | — |
| swap-pusher | degrade 50% cruise | 16/0/0 | 29.1 | 0.63 | 22 | 0 | — |
| tailboom-bars | fail hover | 2/0/14 | 3.1 | 0.71 | 33 | 7 | ground impact at 12.3 m/s in mode land; ground impact at 12.6 m/s in mode back; ground impact at 11.6 m/s in mode land; ground impact at 12.4 m/s in mode land; ground impact at 16.5 m/s in mode hover; ground impact at 5.9 m/s in mode hover; ground impact at 8.7 m/s in mode hover; ground impact at 15.7 m/s in mode hover; ground impact at 6.1 m/s in mode hover; ground impact at 5.7 m/s in mode hover; ground impact at 8.3 m/s in mode hover; ground impact at 9.4 m/s in mode hover |
| tailboom-bars | fail front | 6/0/10 | 3.5 | 0.71 | 50 | 18 | ground impact at 11.7 m/s in mode hover; ground impact at 14.3 m/s in mode hover; ground impact at 8.3 m/s in mode hover; ground impact at 8.2 m/s in mode hover; ground impact at 12.9 m/s in mode hover; ground impact at 6.8 m/s in mode land; ground impact at 8.4 m/s in mode hover; ground impact at 10.7 m/s in mode back; ground impact at 11.6 m/s in mode back |
| tailboom-bars | fail cruise | 4/0/12 | 5.4 | 0.62 | 33 | 7 | ground impact at 13.3 m/s in mode back; ground impact at 12.8 m/s in mode hover; ground impact at 10.1 m/s in mode back; ground impact at 7.0 m/s in mode hover; ground impact at 6.9 m/s in mode hover; ground impact at 6.1 m/s in mode land; ground impact at 8.2 m/s in mode hover; ground impact at 8.7 m/s in mode land; ground impact at 7.1 m/s in mode hover; ground impact at 12.9 m/s in mode back; ground impact at 8.8 m/s in mode land |
| tailboom-bars | fail back | 6/0/10 | 6.0 | 0.62 | 37 | 9 | ground impact at 10.4 m/s in mode back; ground impact at 10.6 m/s in mode back; ground impact at 7.1 m/s in mode hover; ground impact at 6.5 m/s in mode land; ground impact at 7.8 m/s in mode land; ground impact at 7.6 m/s in mode hover; ground impact at 7.0 m/s in mode land; ground impact at 7.7 m/s in mode hover; ground impact at 13.2 m/s in mode back; ground impact at 9.7 m/s in mode land |
| tailboom-bars | degrade 50% hover | 16/0/0 | 28.4 | 0.65 | 26 | 2 | — |
| tailboom-bars | degrade 50% cruise | 16/0/0 | 28.7 | 0.63 | 26 | 0 | — |
| collective-shaft | fail hover | 0/0/16 | 0.3 | — | 33 | 1 | ground impact at 11.8 m/s in mode hover; ground impact at 11.4 m/s in mode hover; ground impact at 8.0 m/s in mode back; ground impact at 9.1 m/s in mode hover; ground impact at 10.7 m/s in mode hover; ground impact at 12.6 m/s in mode hover; ground impact at 9.9 m/s in mode hover; ground impact at 10.0 m/s in mode hover; ground impact at 11.3 m/s in mode hover; ground impact at 7.9 m/s in mode hover; ground impact at 9.8 m/s in mode hover; ground impact at 10.3 m/s in mode hover |
| collective-shaft | fail front | 0/0/16 | 0.5 | — | 44 | 15 | ground impact at 10.9 m/s in mode hover; ground impact at 12.7 m/s in mode back; ground impact at 13.6 m/s in mode back; ground impact at 10.8 m/s in mode hover; ground impact at 11.1 m/s in mode hover; ground impact at 10.4 m/s in mode land; ground impact at 13.9 m/s in mode back; ground impact at 8.6 m/s in mode hover; ground impact at 11.2 m/s in mode hover; ground impact at 8.3 m/s in mode hover; ground impact at 8.7 m/s in mode hover; ground impact at 9.4 m/s in mode hover; ground impact at 12.3 m/s in mode back |
| collective-shaft | fail cruise | 0/0/16 | 1.2 | 3.44 | 32 | 3 | ground impact at 12.8 m/s in mode back; ground impact at 13.1 m/s in mode back; ground impact at 8.9 m/s in mode hover; ground impact at 12.7 m/s in mode back; ground impact at 12.2 m/s in mode back; ground impact at 8.6 m/s in mode back; ground impact at 11.7 m/s in mode back; ground impact at 9.3 m/s in mode hover; ground impact at 9.0 m/s in mode hover; ground impact at 10.8 m/s in mode hover; ground impact at 10.4 m/s in mode hover; ground impact at 9.6 m/s in mode hover; ground impact at 9.4 m/s in mode hover; ground impact at 8.9 m/s in mode land |
| collective-shaft | fail back | 0/1/15 | 1.3 | 3.06 | 33 | 4 | ground impact at 11.3 m/s in mode back; ground impact at 12.9 m/s in mode back; ground impact at 11.1 m/s in mode back; ground impact at 11.0 m/s in mode back; ground impact at 11.5 m/s in mode back; ground impact at 7.8 m/s in mode back; ground impact at 8.9 m/s in mode hover; ground impact at 9.6 m/s in mode hover; ground impact at 9.3 m/s in mode hover; ground impact at 9.8 m/s in mode hover; ground impact at 10.4 m/s in mode land; ground impact at 7.7 m/s in mode hover |
| collective-shaft | degrade 50% hover | 14/0/2 | 28.8 | 0.69 | 25 | 0 | — |
| collective-shaft | degrade 50% cruise | 15/0/1 | 29.0 | 0.72 | 23 | 0 | — |

**G12 sensitivity (not scored): safe-landing rate if post-touchdown spin-down tip-overs (simulator landed-mode artefact) counted as safe landings**

| condition | ref: scored → adjusted (spin-down tip-overs) | wingtip-tilt: scored → adjusted (spin-down tip-overs) | wide-booms: scored → adjusted (spin-down tip-overs) | long-front-arm: scored → adjusted (spin-down tip-overs) | short-pods: scored → adjusted (spin-down tip-overs) | underslung-lift: scored → adjusted (spin-down tip-overs) | canted-lift: scored → adjusted (spin-down tip-overs) | low-boom: scored → adjusted (spin-down tip-overs) | swap-pusher: scored → adjusted (spin-down tip-overs) | tailboom-bars: scored → adjusted (spin-down tip-overs) | collective-shaft: scored → adjusted (spin-down tip-overs) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| fail hover | 1/16 → 1/16 (0) | 0/16 → 0/16 (0) | 0/16 → 0/16 (0) | 6/16 → 6/16 (0) | 0/16 → 0/16 (0) | 1/16 → 1/16 (0) | 0/16 → 0/16 (0) | 2/16 → 2/16 (0) | 0/16 → 0/16 (0) | 2/16 → 2/16 (0) | 0/16 → 0/16 (0) |
| fail front | 4/16 → 4/16 (0) | 6/16 → 6/16 (0) | 3/16 → 3/16 (0) | 3/16 → 3/16 (0) | 1/16 → 1/16 (0) | 2/16 → 2/16 (0) | 0/16 → 0/16 (0) | 4/16 → 4/16 (0) | 0/16 → 0/16 (0) | 6/16 → 6/16 (0) | 0/16 → 0/16 (0) |
| fail cruise | 5/16 → 5/16 (0) | 6/16 → 6/16 (0) | 6/16 → 6/16 (0) | 2/12 → 2/12 (0) | 0/16 → 0/16 (0) | 5/16 → 5/16 (0) | 0/16 → 0/16 (0) | 7/16 → 7/16 (0) | 2/16 → 2/16 (0) | 4/16 → 4/16 (0) | 0/16 → 0/16 (0) |
| fail back | 5/16 → 5/16 (0) | 7/16 → 7/16 (0) | 6/16 → 6/16 (0) | 3/12 → 3/12 (0) | 0/16 → 0/16 (0) | 5/16 → 5/16 (0) | 0/16 → 0/16 (0) | 5/16 → 5/16 (0) | 1/16 → 1/16 (0) | 6/16 → 6/16 (0) | 0/16 → 0/16 (0) |
| degrade 50% hover | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 14/16 → 14/16 (0) |
| degrade 50% cruise | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 12/12 → 12/12 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 16/16 → 16/16 (0) | 15/16 → 15/16 (0) |

Spin-down tip-over = crash "inverted near ground" < 3 s after a touchdown whose first contact was soft (≤ 1.5 m/s) and upright (≤ 15°). Re-flown examples with an immediate cut to idle at land detection (PX4 / ArduPilot behaviour) stay upright (max tilt < 1°). The deciding rows above keep the pre-registered outcome classes.

- fault never fired in 12 run(s), excluded: long-front-arm fail cruise rotor 0 (tilt right) w90 seed 5; long-front-arm fail back rotor 0 (tilt right) w90 seed 5; long-front-arm degrade 50% cruise rotor 0 (tilt right) w90 seed 5; long-front-arm fail cruise rotor 1 (tilt left) w90 seed 5; long-front-arm fail back rotor 1 (tilt left) w90 seed 5; long-front-arm degrade 50% cruise rotor 1 (tilt left) w90 seed 5; long-front-arm fail cruise rotor 2 (lift right) w90 seed 5; long-front-arm fail back rotor 2 (lift right) w90 seed 5; long-front-arm degrade 50% cruise rotor 2 (lift right) w90 seed 5; long-front-arm fail cruise rotor 3 (lift left) w90 seed 5; long-front-arm fail back rotor 3 (lift left) w90 seed 5; long-front-arm degrade 50% cruise rotor 3 (lift left) w90 seed 5
- cruise policy in effect (control.fwDiffThrust): ref auto, wingtip-tilt auto, wide-booms auto, long-front-arm auto, short-pods auto, underslung-lift auto, canted-lift auto, low-boom auto, swap-pusher auto, tailboom-bars auto, collective-shaft auto
- Rates weight every rotor equally (a design with more rotors has more failure cases); the quadplane pusher is one of its five rotors.

## G14 — Servo faults (placement G14)

*Does the placement change the tolerance of a control-surface or tilt-servo fault (jam with +5° offset, slow, float)? No design has servo-fault detection.*

Method: transition-test (30 s cruise), 6.5 m/s crosswind (90°, Dryden auto), CRN seeds 0/5/9: aileron-L, elevator and rudder × {servo-jam offset +5°, servo-slow ×0.25, servo-float} at cruise +10 s, the mission continues (27 runs); tilt servo-R (collective-shaft: the shared servo, both pods) servo-jam at hover +2 s, front +0.5 s, cruise +10 s, back +0.5 s (12 runs); tilt servo-slow ×0.25 at the start of the front and back transitions (6 runs). D-G1 success = safe landing AND no operational-limit violation. Rate-weighted tilt exposure = N_tilt servos × (1 − per-jam survival).

**G14 (placement) outcomes per case (safe / hard / loss; D-G1 safe in brackets)**

| case | ref | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft |
|---|---|---|---|---|---|---|---|---|---|---|---|
| surface aileron-L jam +5° | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) |
| surface aileron-L slow ×0.25 | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (3) |
| surface aileron-L float | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) |
| surface elevator jam +5° | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (0) | 3/0/0 (0) | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (3) | 2/0/1 (0) | 3/0/0 (2) | 3/0/0 (1) |
| surface elevator slow ×0.25 | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) |
| surface elevator float | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) |
| surface rudder jam +5° | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) |
| surface rudder slow ×0.25 | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (3) |
| surface rudder float | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) |
| tilt jam hover +2 s | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) |
| tilt jam front +0.5 s | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (3) |
| tilt jam cruise +10 s | 3/0/0 (3) | 0/0/3 (0) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 2/0/1 (2) | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (3) | 0/0/3 (0) |
| tilt jam back +0.5 s | 3/0/0 (3) | 0/0/3 (0) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 2/0/1 (1) | 3/0/0 (3) | 0/0/3 (0) |
| tilt slow front start | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (3) |
| tilt slow back start | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (3) | 3/0/0 (2) | 3/0/0 (3) | 3/0/0 (3) |

**G14 (placement) rate-weighted tilt-loss exposure (same per-servo fault rate)**

| design | tilt servos | jam survival (D-G1 safe) | 95 % Wilson | exposure N × (1 − survival) | exposure interval |
|---|---|---|---|---|---|
| ref | 2 | 12/12 | [76 %, 100 %] | 0.00 | [0.00, 0.49] |
| wingtip-tilt | 2 | 6/12 | [25 %, 75 %] | 1.00 | [0.51, 1.49] |
| wide-booms | 2 | 12/12 | [76 %, 100 %] | 0.00 | [0.00, 0.49] |
| long-front-arm | 2 | 12/12 | [76 %, 100 %] | 0.00 | [0.00, 0.49] |
| short-pods | 2 | 12/12 | [76 %, 100 %] | 0.00 | [0.00, 0.49] |
| underslung-lift | 2 | 12/12 | [76 %, 100 %] | 0.00 | [0.00, 0.49] |
| canted-lift | 2 | 11/12 | [65 %, 99 %] | 0.17 | [0.03, 0.71] |
| low-boom | 2 | 12/12 | [76 %, 100 %] | 0.00 | [0.00, 0.49] |
| swap-pusher | 2 | 8/12 | [39 %, 86 %] | 0.67 | [0.28, 1.22] |
| tailboom-bars | 2 | 12/12 | [76 %, 100 %] | 0.00 | [0.00, 0.49] |
| collective-shaft | 1 | 6/12 | [25 %, 75 %] | 0.50 | [0.25, 0.75] |

- every fault fired (no run excluded)

## Pairwise secondary rows (every campaign row re-decided on {ref, variant})

### wingtip-tilt

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 174.8 (margin 61 %, T/W 2.14) | pending | Δ +3.22 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 180.9 (margin 54 %, T/W 1.99) | pending | Δ +3.30 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 187.6 (margin 46 %, T/W 1.86) | pending | Δ +3.36 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 194.8 (margin 39 %, T/W 1.74) | worse | Δ +3.41 %, interval [+0.74 %, +9.51 %]: > 3 % and the interval excludes 0 |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 202.5 (margin 32 %, T/W 1.64) | pending | Δ +3.45 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 210.7 (margin 25 %, T/W 1.55) | pending | Δ +3.45 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 219.5 (margin 18 %, T/W 1.47) | pending | Δ +3.46 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 194.8 (margin 39 %, T/W 1.74) | worse | Δ +3.41 %, interval [+0.74 %, +9.51 %]: > 3 % and the interval excludes 0 |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 198.4 (margin 36 %, T/W 1.69) | pending | Δ +3.58 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 202.1 (margin 32 %, T/W 1.64) | pending | Δ +3.75 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 205.9 (margin 29 %, T/W 1.60) | pending | Δ +3.93 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 209.9 (margin 25 %, T/W 1.55) | pending | Δ +4.10 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 218.2 (margin 19 %, T/W 1.47) | pending | Δ +4.43 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.86 (181 W, 79 min, 62 km) | pending | Δ +4.74 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.70 (187 W, 76 min, 64 km) | pending | Δ +3.99 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.65 (197 W, 72 min, 65 km) | pending | Δ +3.56 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.67 (211 W, 67 min, 65 km) | pending | Δ +3.25 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.74 (229 W, 62 min, 63 km) | pending | Δ +2.92 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.85 (249 W, 57 min, 61 km) | pending | Δ +2.64 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 4.00 (274 W, 52 min, 59 km) | pending | Δ +2.41 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.18 (301 W, 47 min, 56 km) | pending | Δ +2.27 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.39 (332 W, 42 min, 54 km) | pending | Δ +2.11 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.63 (367 W, 38 min, 51 km) | pending | Δ +1.97 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.90 (405 W, 35 min, 48 km) | pending | Δ +1.86 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.18 (448 W, 31 min, 45 km) | pending | Δ +1.77 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 72.5 | pending | Δ -9.93 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 64.9 | pending | Δ -5.53 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 194.5 (46 min; 15 °C ✓ +42 %; −10 °C ✓ +23 %) | pending | Δ +3.37 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 84.0 (12 min; 15 °C ✓ +230 %; −10 °C ✓ +200 %) | pending | Δ +4.93 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 114.8 (15 min; 15 °C ✓ +142 %; −10 °C ✓ +123 %) | pending | Δ +5.13 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 207.6 (20 min; 15 °C ✓ +34 %; −10 °C ✓ +27 %) | pending | Δ +6.17 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 233.4 (61 min; 15 °C ✓ +19 %; −10 °C ✓ +2 %) | pending | Δ +6.55 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 206.7 (31 min; 15 °C ✓ +34 %; −10 °C ✓ +16 %) | pending | Δ +2.50 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 198.7 (47 min; 15 °C ✓ +39 %; −10 °C ✓ +21 %) | pending | Δ +3.37 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 69.4 km at 15.7 m/s (trim V_br 15.3) | pending | Δ -4.86 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 59.1 | pending | Δ -6.26 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 12.7 | pending | Δ -8.06 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 12.5 | pending | Δ -8.03 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 37.3 (hover 1185 W, T/W 1.41) | pending | Δ -18.02 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 33.3 (hover 1251 W, T/W 1.35) | pending | Δ -20.23 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 29.7 (hover 1322 W, T/W 1.28) | pending | Δ -19.76 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 25.1 (hover 1400 W, T/W 1.20) | pending | Δ -22.50 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 55.3 (hover 1205 W, T/W 1.57) | pending | Δ -5.86 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 54.4 (hover 1272 W, T/W 1.48) | pending | Δ -8.68 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 51.7 (hover 1345 W, T/W 1.39) | pending | Δ -11.78 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 46.0 (hover 1424 W, T/W 1.30) | pending | Δ -16.50 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 62.1 (hover 1235 W, T/W 1.74) | worse | Δ -4.94 %, interval [-11.62 %, -2.02 %]: > 3 % and the interval excludes 0 |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 62.8 (hover 1303 W, T/W 1.63) | pending | Δ -5.42 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 62.5 (hover 1378 W, T/W 1.52) | pending | Δ -5.91 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 61.1 (hover 1459 W, T/W 1.40) | pending | Δ -6.52 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 65.4 (hover 1254 W, T/W 1.82) | pending | Δ -4.82 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 65.9 (hover 1324 W, T/W 1.70) | pending | Δ -5.26 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 65.5 (hover 1400 W, T/W 1.57) | pending | Δ -5.69 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 64.0 (hover 1482 W, T/W 1.45) | pending | Δ -6.28 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 68.9 (hover 1282 W, T/W 1.88) | pending | Δ -4.70 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 69.1 (hover 1353 W, T/W 1.77) | pending | Δ -5.24 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 68.4 (hover 1431 W, T/W 1.63) | pending | Δ -5.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 66.3 (hover 1516 W, T/W 1.49) | pending | Δ -6.37 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 1/4 (0 if DOMAIN-only fail) | tie | 50 % vs 25 % (95 % CI [15 %, 85 %] vs [5 %, 70 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 3/4 (1 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 3/4 (1 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (10 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 15/15 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 12/15 (8 if DOMAIN-only fail) | tie | 80 % vs 80 % (95 % CI [55 %, 93 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 8/15 (7 if DOMAIN-only fail) | tie | 60 % vs 53 % (95 % CI [36 %, 80 %] vs [30 %, 75 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 8 m/s (0 grid steps) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.21 [0.03–0.51] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (wingtip-tilt, ref) (0.21 vs 0.30 (30 % better; spreads [0.03, 0.51] vs [0.08, 0.71] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.27 [0.00–0.75] (6 DOMAIN-flagged) | tie | 0.27 vs 0.27 (0 % better; spreads [0.00, 0.55] vs [0.00, 0.75] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.61 [0.40–0.80] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (wingtip-tilt, ref) (0.61 vs 0.62 (3 % better; spreads [0.40, 0.80] vs [0.46, 0.93] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 23.2 (15/15) [— w/o DOMAIN-flagged] | pending | Δ +2.59 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.30 [0.25–0.41] (3 DOMAIN-flagged) | tie | 0.30 vs 0.38 (21 % better; spreads [0.25, 0.41] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 31.55 [0.32–94.46] (3 DOMAIN-flagged) | tie | 13.53 vs 31.55 (57 % better; spreads [0.31, 61.05] vs [0.32, 94.46] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.51 [0.25–1.42] (3 DOMAIN-flagged) | tie | 0.51 vs 0.51 (0 % better; spreads [0.25, 1.42] vs [0.24, 1.09] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 81/104 (63 if DOMAIN-only fail) | tie | 78 % vs 78 % (95 % CI [69 %, 85 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.11 [0.00–0.40] (2 DOMAIN-flagged) | tie | 0.11 vs 0.27 (60 % better; spreads [0.00, 0.40] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.28 [0.15–0.51] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (wingtip-tilt, ref) (0.28 vs 0.31 (11 % better; spreads [0.15, 0.51] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.79 [0.27–2.20] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, wingtip-tilt) (0.70 vs 0.79 (12 % better; spreads [0.27, 1.32] vs [0.27, 2.20] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.45 [0.16–1.15] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (wingtip-tilt, ref) (0.45 vs 0.73 (38 % better; spreads [0.16, 1.15] vs [0.11, 1.77] overlap)); as failures → n/a (no samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 35/36 (18 if DOMAIN-only fail) | tie | 100 % vs 97 % (95 % CI [90 %, 100 %] vs [86 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 0/16 | tie | 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 6/16 (0 if DOMAIN-only fail) | tie | 38 % vs 25 % (95 % CI [18 %, 61 %] vs [10 %, 49 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 6/16 (0 if DOMAIN-only fail) | tie | 38 % vs 31 % (95 % CI [18 %, 61 %] vs [14 %, 56 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 7/16 (0 if DOMAIN-only fail) | tie | 44 % vs 31 % (95 % CI [23 %, 67 %] vs [14 %, 56 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 94 % (95 % CI [81 %, 100 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [81 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 19/64 (0 if DOMAIN-only fail) | tie | 30 % vs 23 % (95 % CI [20 %, 42 %] vs [15 %, 35 %], overlap) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 38/45 (3 if DOMAIN-only fail) | tie | 98 % vs 84 % (95 % CI [88 %, 100 %] vs [71 %, 92 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 26/27 (1 if DOMAIN-only fail) | tie | 96 % vs 96 % (95 % CI [82 %, 99 %] vs [82 %, 99 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 6/12 (2 if DOMAIN-only fail) | not established | not established (model domain): DOMAIN-only runs as passes → ref (100 % vs 50 % (95 % CI [76 %, 100 %] vs [25 %, 75 %], disjoint)); as failures → tie (wingtip-tilt, ref) (17 % vs 8 % (95 % CI [5 %, 45 %] vs [1 %, 35 %], overlap)) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### wide-booms

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 169.6 (margin 68 %, T/W 2.26) | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 175.4 (margin 60 %, T/W 2.09) | tie | Δ +0.17 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 181.8 (margin 53 %, T/W 1.95) | tie | Δ +0.16 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.6 (margin 45 %, T/W 1.82) | tie | Δ +0.16 %, interval [+0.04 %, +0.27 %]: \|Δ\| < 1 % (floor) |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 196.1 (margin 38 %, T/W 1.71) | tie | Δ +0.17 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 204.0 (margin 30 %, T/W 1.61) | tie | Δ +0.14 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 212.5 (margin 23 %, T/W 1.52) | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.6 (margin 45 %, T/W 1.82) | tie | Δ +0.16 %, interval [+0.04 %, +0.27 %]: \|Δ\| < 1 % (floor) |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 191.9 (margin 42 %, T/W 1.77) | tie | Δ +0.19 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 195.2 (margin 38 %, T/W 1.72) | tie | Δ +0.21 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 198.6 (margin 35 %, T/W 1.67) | tie | Δ +0.24 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 202.1 (margin 32 %, T/W 1.63) | tie | Δ +0.26 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 209.5 (margin 26 %, T/W 1.55) | tie | Δ +0.29 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.70 (173 W, 84 min, 65 km) | tie | Δ +0.45 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.57 (180 W, 81 min, 68 km) | tie | Δ +0.34 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.54 (191 W, 76 min, 68 km) | tie | Δ +0.25 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.56 (205 W, 71 min, 68 km) | tie | Δ +0.17 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.63 (222 W, 65 min, 66 km) | tie | Δ +0.10 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.75 (243 W, 60 min, 64 km) | tie | Δ +0.03 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.90 (267 W, 54 min, 62 km) | tie | Δ -0.03 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.09 (294 W, 49 min, 59 km) | tie | Δ -0.09 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.30 (325 W, 44 min, 56 km) | tie | Δ -0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.53 (359 W, 40 min, 53 km) | tie | Δ -0.21 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.79 (397 W, 36 min, 50 km) | tie | Δ -0.25 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.08 (439 W, 33 min, 47 km) | tie | Δ -0.30 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 79.4 | pending | Δ -1.36 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 68.4 | tie | Δ -0.44 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 188.5 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | tie | Δ +0.16 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 80.5 (12 min; 15 °C ✓ +247 %; −10 °C ✓ +216 %) | tie | Δ +0.53 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 109.8 (15 min; 15 °C ✓ +154 %; −10 °C ✓ +134 %) | tie | Δ +0.57 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 196.7 (20 min; 15 °C ✓ +42 %; −10 °C ✓ +35 %) | tie | Δ +0.63 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 221.1 (61 min; 15 °C ✓ +26 %; −10 °C ✓ +10 %) | tie | Δ +0.95 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 201.4 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | tie | Δ -0.10 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 192.5 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | tie | Δ +0.16 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 72.7 km at 15.4 m/s (trim V_br 15.1) | tie | Δ -0.35 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 62.8 | tie | Δ -0.37 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 13.7 | tie | Δ -0.79 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 13.4 | tie | Δ -0.77 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 44.8 (hover 1111 W, T/W 1.47) | pending | Δ -1.64 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 41.0 (hover 1173 W, T/W 1.41) | pending | Δ -1.77 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 36.2 (hover 1240 W, T/W 1.33) | pending | Δ -2.22 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 31.7 (hover 1313 W, T/W 1.25) | pending | Δ -2.07 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 58.5 (hover 1130 W, T/W 1.64) | tie | Δ -0.33 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 59.2 (hover 1193 W, T/W 1.55) | tie | Δ -0.49 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 58.0 (hover 1261 W, T/W 1.45) | pending | Δ -1.01 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 54.5 (hover 1335 W, T/W 1.36) | pending | Δ -1.19 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 65.2 (hover 1158 W, T/W 1.82) | tie | Δ -0.29 %, interval [-0.46 %, -0.14 %]: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 66.1 (hover 1222 W, T/W 1.70) | tie | Δ -0.38 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 66.1 (hover 1292 W, T/W 1.58) | tie | Δ -0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 65.0 (hover 1368 W, T/W 1.47) | tie | Δ -0.57 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 68.5 (hover 1176 W, T/W 1.90) | tie | Δ -0.30 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 69.3 (hover 1241 W, T/W 1.77) | tie | Δ -0.37 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 69.2 (hover 1312 W, T/W 1.64) | tie | Δ -0.47 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 67.9 (hover 1390 W, T/W 1.52) | tie | Δ -0.58 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 72.0 (hover 1202 W, T/W 1.96) | tie | Δ -0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 72.7 (hover 1269 W, T/W 1.85) | tie | Δ -0.39 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 72.2 (hover 1342 W, T/W 1.70) | tie | Δ -0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 70.4 (hover 1421 W, T/W 1.56) | tie | Δ -0.58 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | tie | 50 % vs 50 % (95 % CI [15 %, 85 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 3/4 (2 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (9 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 13/15 (3 if DOMAIN-only fail) | tie | 100 % vs 87 % (95 % CI [80 %, 100 %] vs [62 %, 96 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 12/15 (7 if DOMAIN-only fail) | tie | 80 % vs 80 % (95 % CI [55 %, 93 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 5/15 (4 if DOMAIN-only fail) | tie | 60 % vs 33 % (95 % CI [36 %, 80 %] vs [15 %, 58 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 10 (0 if DOMAIN-only fail) | tie | 10 vs 8 m/s (1 grid step) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.25 [0.05–0.67] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (wide-booms, ref) (0.25 vs 0.30 (17 % better; spreads [0.05, 0.67] vs [0.08, 0.71] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.33 [0.03–1.07] (7 DOMAIN-flagged) | tie | 0.27 vs 0.33 (19 % better; spreads [0.00, 0.55] vs [0.03, 1.07] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.61 [0.45–0.79] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (wide-booms, ref) (0.61 vs 0.62 (1 % better; spreads [0.45, 0.79] vs [0.46, 0.93] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 22.6 (15/15) [— w/o DOMAIN-flagged] | tie | Δ +0.09 %, interval no interval: \|Δ\| < 1 % (floor) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.32 [0.23–0.45] (3 DOMAIN-flagged) | tie | 0.32 vs 0.38 (17 % better; spreads [0.23, 0.45] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 17.36 [0.31–68.05] (3 DOMAIN-flagged) | tie | 13.53 vs 17.36 (22 % better; spreads [0.31, 61.05] vs [0.31, 68.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.51 [0.23–1.26] (3 DOMAIN-flagged) | tie | 0.51 vs 0.51 (0 % better; spreads [0.23, 1.26] vs [0.24, 1.09] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 81/104 (63 if DOMAIN-only fail) | tie | 78 % vs 78 % (95 % CI [69 %, 85 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.17 [0.00–0.39] (2 DOMAIN-flagged) | tie | 0.17 vs 0.27 (38 % better; spreads [0.00, 0.39] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.28 [0.10–0.54] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (wide-booms, ref) (0.28 vs 0.31 (12 % better; spreads [0.10, 0.54] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.81 [0.27–1.45] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, wide-booms) (0.70 vs 0.81 (14 % better; spreads [0.27, 1.32] vs [0.27, 1.45] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.96 [0.29–3.45] (5 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, wide-booms) (0.73 vs 0.96 (24 % better; spreads [0.11, 1.77] vs [0.29, 3.45] overlap)); as failures → wide-booms (only tilt-2p2@wide-booms has samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 0/16 | tie | 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 2/16 | tie | 25 % vs 13 % (95 % CI [10 %, 49 %] vs [3 %, 36 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 6/16 (4 if DOMAIN-only fail) | tie | 38 % vs 31 % (95 % CI [18 %, 61 %] vs [14 %, 56 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 6/16 (1 if DOMAIN-only fail) | tie | 38 % vs 31 % (95 % CI [18 %, 61 %] vs [14 %, 56 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 94 % (95 % CI [81 %, 100 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [81 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 14/64 (7 if DOMAIN-only fail) | tie | 23 % vs 22 % (95 % CI [15 %, 35 %] vs [14 %, 33 %], overlap) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 41/45 (2 if DOMAIN-only fail) | tie | 98 % vs 91 % (95 % CI [88 %, 100 %] vs [79 %, 96 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 23/27 (0 if DOMAIN-only fail) | tie | 96 % vs 85 % (95 % CI [82 %, 99 %] vs [68 %, 94 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 12/12 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### long-front-arm

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 169.9 (margin 68 %, T/W 2.25) | tie | Δ +0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 175.7 (margin 60 %, T/W 2.08) | tie | Δ +0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 182.0 (margin 52 %, T/W 1.94) | tie | Δ +0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.9 (margin 45 %, T/W 1.81) | tie | Δ +0.31 %, interval [+0.18 %, +0.43 %]: \|Δ\| < 1 % (floor) |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 196.3 (margin 38 %, T/W 1.70) | tie | Δ +0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 204.3 (margin 30 %, T/W 1.61) | tie | Δ +0.28 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 212.8 (margin 23 %, T/W 1.52) | tie | Δ +0.29 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.9 (margin 45 %, T/W 1.81) | tie | Δ +0.31 %, interval [+0.18 %, +0.43 %]: \|Δ\| < 1 % (floor) |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 192.1 (margin 42 %, T/W 1.76) | tie | Δ +0.33 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 195.5 (margin 38 %, T/W 1.71) | tie | Δ +0.36 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 198.9 (margin 35 %, T/W 1.67) | tie | Δ +0.38 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 202.4 (margin 32 %, T/W 1.62) | tie | Δ +0.40 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 209.9 (margin 25 %, T/W 1.54) | tie | Δ +0.44 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.70 (173 W, 84 min, 65 km) | tie | Δ +0.58 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.58 (180 W, 81 min, 68 km) | tie | Δ +0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.54 (191 W, 76 min, 68 km) | tie | Δ +0.40 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.56 (205 W, 71 min, 68 km) | tie | Δ +0.34 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.64 (223 W, 65 min, 66 km) | tie | Δ +0.28 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.76 (244 W, 59 min, 64 km) | tie | Δ +0.24 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.91 (268 W, 54 min, 62 km) | tie | Δ +0.21 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.10 (295 W, 49 min, 59 km) | tie | Δ +0.18 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.31 (326 W, 44 min, 56 km) | tie | Δ +0.16 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.55 (360 W, 40 min, 53 km) | tie | Δ +0.14 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.81 (398 W, 36 min, 50 km) | tie | Δ +0.13 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.10 (441 W, 32 min, 47 km) | tie | Δ +0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 79.0 | pending | Δ -1.89 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 68.4 | tie | Δ -0.55 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 188.8 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +28 %) | tie | Δ +0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 80.4 (12 min; 15 °C ✓ +247 %; −10 °C ✓ +216 %) | tie | Δ +0.47 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 109.7 (15 min; 15 °C ✓ +155 %; −10 °C ✓ +134 %) | tie | Δ +0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 196.5 (20 min; 15 °C ✓ +42 %; −10 °C ✓ +35 %) | tie | Δ +0.51 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 221.4 (61 min; 15 °C ✓ +26 %; −10 °C ✓ +10 %) | pending | Δ +1.08 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 202.0 (31 min; 15 °C ✓ +38 %; −10 °C ✓ +20 %) | tie | Δ +0.19 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 192.8 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | tie | Δ +0.32 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 72.6 km at 15.4 m/s (trim V_br 15.1) | tie | Δ -0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 62.8 | tie | Δ -0.47 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 13.7 | tie | Δ -0.58 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 13.5 | tie | Δ -0.58 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 44.9 (hover 1109 W, T/W 1.47) | pending | Δ -1.35 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 41.2 (hover 1170 W, T/W 1.41) | pending | Δ -1.42 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 36.4 (hover 1237 W, T/W 1.33) | pending | Δ -1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 31.9 (hover 1310 W, T/W 1.25) | pending | Δ -1.62 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 58.4 (hover 1128 W, T/W 1.64) | tie | Δ -0.45 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 59.2 (hover 1190 W, T/W 1.54) | tie | Δ -0.55 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 58.0 (hover 1258 W, T/W 1.45) | tie | Δ -0.92 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 54.5 (hover 1332 W, T/W 1.35) | pending | Δ -1.04 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 65.1 (hover 1155 W, T/W 1.81) | tie | Δ -0.43 %, interval [-0.63 %, -0.24 %]: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 66.0 (hover 1219 W, T/W 1.70) | tie | Δ -0.49 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 66.0 (hover 1289 W, T/W 1.58) | tie | Δ -0.57 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 64.9 (hover 1365 W, T/W 1.46) | tie | Δ -0.64 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 68.4 (hover 1173 W, T/W 1.90) | tie | Δ -0.42 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 69.2 (hover 1238 W, T/W 1.77) | tie | Δ -0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 69.1 (hover 1309 W, T/W 1.64) | tie | Δ -0.56 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 67.8 (hover 1386 W, T/W 1.51) | tie | Δ -0.65 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 72.0 (hover 1199 W, T/W 1.96) | tie | Δ -0.43 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 72.6 (hover 1266 W, T/W 1.84) | tie | Δ -0.50 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 72.1 (hover 1339 W, T/W 1.70) | tie | Δ -0.58 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 70.4 (hover 1418 W, T/W 1.56) | tie | Δ -0.68 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | tie | 50 % vs 50 % (95 % CI [15 %, 85 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 3/4 (2 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | tie | 75 % vs 50 % (95 % CI [30 %, 95 %] vs [15 %, 85 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (9 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 15/15 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 15/15 (8 if DOMAIN-only fail) | tie | 100 % vs 80 % (95 % CI [80 %, 100 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 11/15 (8 if DOMAIN-only fail) | tie | 73 % vs 60 % (95 % CI [48 %, 89 %] vs [36 %, 80 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 10 (0 if DOMAIN-only fail) | tie | 10 vs 8 m/s (1 grid step) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.32 [0.09–0.82] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, long-front-arm) (0.30 vs 0.32 (5 % better; spreads [0.08, 0.71] vs [0.09, 0.82] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.34 [0.04–0.88] (7 DOMAIN-flagged) | tie | 0.27 vs 0.34 (21 % better; spreads [0.00, 0.55] vs [0.04, 0.88] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.60 [0.38–0.81] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (long-front-arm, ref) (0.60 vs 0.62 (5 % better; spreads [0.38, 0.81] vs [0.46, 0.93] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 22.5 (15/15) [— w/o DOMAIN-flagged] | tie | Δ -0.35 %, interval no interval: \|Δ\| < 1 % (floor) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.35 [0.24–0.49] (3 DOMAIN-flagged) | tie | 0.35 vs 0.38 (8 % better; spreads [0.24, 0.49] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 10.91 [0.31–50.10] (2 DOMAIN-flagged) | tie | 10.91 vs 13.53 (19 % better; spreads [0.31, 50.10] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.54 [0.24–1.35] (3 DOMAIN-flagged) | tie | 0.51 vs 0.54 (7 % better; spreads [0.24, 1.09] vs [0.24, 1.35] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 82/104 (58 if DOMAIN-only fail) | tie | 79 % vs 78 % (95 % CI [70 %, 86 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.21 [0.00–0.46] (2 DOMAIN-flagged) | tie | 0.21 vs 0.27 (22 % better; spreads [0.00, 0.46] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 5/6 (0 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.30 [0.11–0.61] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (long-front-arm, ref) (0.30 vs 0.31 (3 % better; spreads [0.11, 0.61] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 2/6 (0 if DOMAIN-only fail) | tie | 83 % vs 33 % (95 % CI [44 %, 97 %] vs [10 %, 70 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.58 [0.24–1.13] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (long-front-arm, ref) (0.58 vs 0.70 (17 % better; spreads [0.24, 1.13] vs [0.27, 1.32] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 1.03 [0.35–2.13] (5 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, long-front-arm) (0.73 vs 1.03 (29 % better; spreads [0.11, 1.77] vs [0.35, 2.13] overlap)); as failures → long-front-arm (only tilt-2p2@long-front-arm has samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 6/16 (0 if DOMAIN-only fail) | tie | 38 % vs 6 % (95 % CI [18 %, 61 %] vs [1 %, 28 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 2/16 (1 if DOMAIN-only fail) | tie | 25 % vs 13 % (95 % CI [10 %, 49 %] vs [3 %, 36 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 2/12 (0 if DOMAIN-only fail) | tie | 31 % vs 17 % (95 % CI [14 %, 56 %] vs [5 %, 45 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 3/12 (0 if DOMAIN-only fail) | tie | 31 % vs 25 % (95 % CI [14 %, 56 %] vs [9 %, 53 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 15/16 (8 if DOMAIN-only fail) | tie | 94 % vs 94 % (95 % CI [72 %, 99 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 12/12 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [76 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 13/56 (1 if DOMAIN-only fail) | tie | 23 % vs 23 % (95 % CI [15 %, 35 %] vs [14 %, 36 %], overlap) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 42/45 (2 if DOMAIN-only fail) | tie | 98 % vs 93 % (95 % CI [88 %, 100 %] vs [82 %, 98 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 24/27 (1 if DOMAIN-only fail) | tie | 96 % vs 89 % (95 % CI [82 %, 99 %] vs [72 %, 96 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 12/12 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### short-pods

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 170.9 (margin 68 %, T/W 2.48) | tie | Δ +0.95 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 176.7 (margin 60 %, T/W 2.29) | tie | Δ +0.88 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 182.9 (margin 53 %, T/W 2.13) | tie | Δ +0.81 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 189.7 (margin 45 %, T/W 1.99) | tie | Δ +0.73 %, interval [-5.26 %, +6.39 %]: \|Δ\| < 1 % (floor) |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 196.9 (margin 38 %, T/W 1.87) | tie | Δ +0.61 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 204.7 (margin 31 %, T/W 1.76) | tie | Δ +0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 213.0 (margin 24 %, T/W 1.66) | tie | Δ +0.38 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 189.7 (margin 45 %, T/W 1.99) | tie | Δ +0.73 %, interval [-5.26 %, +6.39 %]: \|Δ\| < 1 % (floor) |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 192.7 (margin 42 %, T/W 1.94) | tie | Δ +0.64 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 195.9 (margin 39 %, T/W 1.88) | tie | Δ +0.56 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 199.1 (margin 36 %, T/W 1.83) | tie | Δ +0.47 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 202.4 (margin 33 %, T/W 1.78) | tie | Δ +0.38 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 209.3 (margin 27 %, T/W 1.69) | tie | Δ +0.19 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.64 (170 W, 87 min, 68 km) | pending | Δ -1.11 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.55 (179 W, 83 min, 69 km) | tie | Δ -0.32 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.53 (191 W, 77 min, 70 km) | tie | Δ +0.22 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.58 (206 W, 71 min, 69 km) | tie | Δ +0.88 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.68 (225 W, 65 min, 67 km) | pending | Δ +1.48 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.82 (248 W, 59 min, 64 km) | pending | Δ +1.89 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.99 (273 W, 54 min, 61 km) | pending | Δ +2.25 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.20 (302 W, 48 min, 58 km) | pending | Δ +2.65 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.43 (335 W, 44 min, 55 km) | pending | Δ +3.01 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.69 (372 W, 39 min, 52 km) | pending | Δ +3.33 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.98 (412 W, 35 min, 49 km) | pending | Δ +3.61 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.29 (457 W, 32 min, 46 km) | pending | Δ +3.87 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 81.9 | pending | Δ +1.75 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 69.7 | pending | Δ +1.39 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 189.6 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | tie | Δ +0.76 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 78.4 (12 min; 15 °C ✓ +258 %; −10 °C ✓ +225 %) | pending | Δ -2.05 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 106.6 (15 min; 15 °C ✓ +164 %; −10 °C ✓ +142 %) | pending | Δ -2.41 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 188.3 (20 min; 15 °C ✓ +49 %; −10 °C ✓ +41 %) | pending | Δ -3.66 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 219.3 (61 min; 15 °C ✓ +28 %; −10 °C ✓ +12 %) | tie | Δ +0.10 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 206.6 (31 min; 15 °C ✓ +36 %; −10 °C ✓ +18 %) | pending | Δ +2.46 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 193.7 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | tie | Δ +0.75 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 73.4 km at 15.3 m/s (trim V_br 14.7) | tie | Δ +0.65 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 63.5 | tie | Δ +0.71 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 14.6 | pending | Δ +6.39 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 14.4 | pending | Δ +6.23 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 50.1 (hover 1046 W, T/W 1.53) | pending | Δ +9.94 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 46.9 (hover 1103 W, T/W 1.48) | pending | Δ +12.26 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 42.6 (hover 1165 W, T/W 1.42) | pending | Δ +15.05 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 37.4 (hover 1233 W, T/W 1.36) | pending | Δ +15.47 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 58.8 (hover 1064 W, T/W 1.77) | tie | Δ +0.25 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 60.3 (hover 1122 W, T/W 1.68) | pending | Δ +1.21 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 60.7 (hover 1185 W, T/W 1.58) | pending | Δ +3.66 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 59.2 (hover 1254 W, T/W 1.49) | pending | Δ +7.41 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 65.3 (hover 1089 W, T/W 1.99) | tie | Δ +0.01 %, interval [-6.24 %, +7.37 %]: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 66.9 (hover 1149 W, T/W 1.87) | tie | Δ +0.78 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 67.5 (hover 1214 W, T/W 1.76) | pending | Δ +1.61 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 66.9 (hover 1285 W, T/W 1.64) | pending | Δ +2.37 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 68.7 (hover 1106 W, T/W 2.06) | tie | Δ +0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 70.1 (hover 1167 W, T/W 1.97) | tie | Δ +0.82 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 70.6 (hover 1233 W, T/W 1.84) | pending | Δ +1.59 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 69.8 (hover 1305 W, T/W 1.71) | pending | Δ +2.30 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 72.4 (hover 1130 W, T/W 2.12) | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 73.6 (hover 1192 W, T/W 2.04) | tie | Δ +0.90 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 73.8 (hover 1260 W, T/W 1.93) | pending | Δ +1.67 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 72.7 (hover 1334 W, T/W 1.78) | pending | Δ +2.56 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | tie | 50 % vs 50 % (95 % CI [15 %, 85 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 3/4 (0 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (6 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 15/15 (5 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 11/15 (6 if DOMAIN-only fail) | tie | 80 % vs 73 % (95 % CI [55 %, 93 %] vs [48 %, 89 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 9/15 (8 if DOMAIN-only fail) | tie | 60 % vs 60 % (95 % CI [36 %, 80 %] vs [36 %, 80 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 8 m/s (0 grid steps) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.32 [0.09–0.80] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, short-pods) (0.30 vs 0.32 (7 % better; spreads [0.08, 0.71] vs [0.09, 0.80] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.31 [0.03–0.62] (6 DOMAIN-flagged) | tie | 0.27 vs 0.31 (12 % better; spreads [0.00, 0.55] vs [0.03, 0.62] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.63 [0.41–0.92] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, short-pods) (0.62 vs 0.63 (1 % better; spreads [0.46, 0.93] vs [0.41, 0.92] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 21.5 (15/15) [— w/o DOMAIN-flagged] | pending | Δ -4.87 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.38 [0.25–0.65] (4 DOMAIN-flagged) | tie | 0.38 vs 0.38 (1 % better; spreads [0.25, 0.65] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 11.02 [0.32–55.32] (2 DOMAIN-flagged) | tie | 11.02 vs 13.53 (19 % better; spreads [0.32, 55.32] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.50 [0.25–0.99] (3 DOMAIN-flagged) | tie | 0.50 vs 0.51 (1 % better; spreads [0.25, 0.99] vs [0.24, 1.09] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 82/104 (57 if DOMAIN-only fail) | tie | 79 % vs 78 % (95 % CI [70 %, 86 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.28 [0.00–0.52] (2 DOMAIN-flagged) | tie | 0.27 vs 0.28 (1 % better; spreads [0.00, 0.54] vs [0.00, 0.52] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.35 [0.12–0.71] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, short-pods) (0.31 vs 0.35 (12 % better; spreads [0.10, 0.63] vs [0.12, 0.71] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.56 [0.07–1.20] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (short-pods, ref) (0.56 vs 0.70 (19 % better; spreads [0.07, 1.20] vs [0.27, 1.32] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.94 [0.11–2.23] (5 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, short-pods) (0.73 vs 0.94 (23 % better; spreads [0.11, 1.77] vs [0.11, 2.23] overlap)); as failures → short-pods (only tilt-2p2@short-pods has samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 0/16 | tie | 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 1/16 | tie | 25 % vs 6 % (95 % CI [10 %, 49 %] vs [1 %, 28 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 0/16 | tie | 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 0/16 | tie | 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 94 % (95 % CI [81 %, 100 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [81 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 1/64 | not established | not established (model domain): DOMAIN-only runs as passes → ref (23 % vs 2 % (95 % CI [15 %, 35 %] vs [0 %, 8 %], disjoint)); as failures → tie (ref, short-pods) (6 % vs 2 % (95 % CI [2 %, 15 %] vs [0 %, 8 %], overlap)) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 45/45 (4 if DOMAIN-only fail) | tie | 100 % vs 98 % (95 % CI [92 %, 100 %] vs [88 %, 100 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 27/27 (2 if DOMAIN-only fail) | tie | 100 % vs 96 % (95 % CI [88 %, 100 %] vs [82 %, 99 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 12/12 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### underslung-lift

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 169.2 (margin 69 %, T/W 2.27) | tie | Δ -0.06 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 175.0 (margin 61 %, T/W 2.10) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 181.4 (margin 53 %, T/W 1.96) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.2 (margin 46 %, T/W 1.83) | tie | Δ -0.07 %, interval [-0.13 %, -0.01 %]: \|Δ\| < 1 % (floor) |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 195.6 (margin 38 %, T/W 1.72) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 203.6 (margin 31 %, T/W 1.62) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 211.9 (margin 24 %, T/W 1.53) | tie | Δ -0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.2 (margin 46 %, T/W 1.83) | tie | Δ -0.07 %, interval [-0.13 %, -0.01 %]: \|Δ\| < 1 % (floor) |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 191.4 (margin 42 %, T/W 1.78) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 194.6 (margin 39 %, T/W 1.73) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 198.0 (margin 36 %, T/W 1.68) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 201.5 (margin 33 %, T/W 1.64) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 208.7 (margin 26 %, T/W 1.55) | tie | Δ -0.11 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.67 (172 W, 85 min, 66 km) | tie | Δ -0.30 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.55 (179 W, 82 min, 69 km) | tie | Δ -0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.52 (190 W, 77 min, 69 km) | tie | Δ -0.19 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.55 (205 W, 71 min, 68 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.63 (222 W, 66 min, 67 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.75 (243 W, 60 min, 65 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.91 (267 W, 54 min, 62 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.09 (295 W, 49 min, 59 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.31 (325 W, 44 min, 56 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.54 (360 W, 40 min, 53 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.81 (398 W, 36 min, 50 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.09 (440 W, 33 min, 47 km) | tie | Δ +0.04 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 80.6 | tie | Δ +0.18 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 69.1 | tie | Δ +0.48 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 188.0 (46 min; 15 °C ✓ +49 %; −10 °C ✓ +29 %) | tie | Δ -0.08 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 79.6 (12 min; 15 °C ✓ +251 %; −10 °C ✓ +220 %) | tie | Δ -0.55 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 108.5 (15 min; 15 °C ✓ +158 %; −10 °C ✓ +137 %) | tie | Δ -0.61 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 194.0 (20 min; 15 °C ✓ +44 %; −10 °C ✓ +37 %) | tie | Δ -0.78 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 218.8 (61 min; 15 °C ✓ +28 %; −10 °C ✓ +12 %) | tie | Δ -0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 201.5 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | tie | Δ -0.08 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 192.1 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +27 %) | tie | Δ -0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 73.1 km at 15.4 m/s (trim V_br 15.0) | tie | Δ +0.26 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 63.2 | tie | Δ +0.28 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 13.9 | pending | Δ +1.23 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 13.7 | pending | Δ +1.21 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 46.6 (hover 1093 W, T/W 1.48) | pending | Δ +2.30 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 42.7 (hover 1153 W, T/W 1.42) | pending | Δ +2.37 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 38.1 (hover 1219 W, T/W 1.34) | pending | Δ +2.97 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 33.3 (hover 1290 W, T/W 1.26) | pending | Δ +2.88 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 58.9 (hover 1111 W, T/W 1.65) | tie | Δ +0.34 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 59.8 (hover 1173 W, T/W 1.55) | tie | Δ +0.44 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 59.3 (hover 1240 W, T/W 1.46) | pending | Δ +1.21 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 56.0 (hover 1313 W, T/W 1.36) | pending | Δ +1.66 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 65.5 (hover 1138 W, T/W 1.83) | tie | Δ +0.25 %, interval [+0.12 %, +0.43 %]: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 66.5 (hover 1201 W, T/W 1.71) | tie | Δ +0.26 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 66.7 (hover 1270 W, T/W 1.59) | tie | Δ +0.50 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 65.8 (hover 1345 W, T/W 1.48) | tie | Δ +0.69 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 68.8 (hover 1156 W, T/W 1.91) | tie | Δ +0.22 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 69.7 (hover 1220 W, T/W 1.78) | tie | Δ +0.25 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 69.8 (hover 1290 W, T/W 1.65) | tie | Δ +0.54 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 68.7 (hover 1366 W, T/W 1.52) | tie | Δ +0.64 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 72.4 (hover 1181 W, T/W 1.97) | tie | Δ +0.18 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 73.2 (hover 1247 W, T/W 1.85) | tie | Δ +0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 73.0 (hover 1319 W, T/W 1.71) | tie | Δ +0.60 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 71.3 (hover 1397 W, T/W 1.57) | tie | Δ +0.61 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 3/4 (1 if DOMAIN-only fail) | tie | 75 % vs 50 % (95 % CI [30 %, 95 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 3/4 (2 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 3/4 (1 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (9 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 15/15 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 12/15 (6 if DOMAIN-only fail) | tie | 80 % vs 80 % (95 % CI [55 %, 93 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 6/15 (4 if DOMAIN-only fail) | tie | 60 % vs 40 % (95 % CI [36 %, 80 %] vs [20 %, 64 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 8 m/s (0 grid steps) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.33 [0.08–0.84] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, underslung-lift) (0.30 vs 0.33 (9 % better; spreads [0.08, 0.71] vs [0.08, 0.84] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.36 [0.04–0.82] (7 DOMAIN-flagged) | tie | 0.27 vs 0.36 (25 % better; spreads [0.00, 0.55] vs [0.04, 0.82] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.62 [0.43–0.92] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (underslung-lift, ref) (0.62 vs 0.62 (1 % better; spreads [0.43, 0.92] vs [0.46, 0.93] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 22.6 (15/15) [— w/o DOMAIN-flagged] | tie | Δ -0.25 %, interval no interval: \|Δ\| < 1 % (floor) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.36 [0.24–0.54] (3 DOMAIN-flagged) | tie | 0.36 vs 0.38 (5 % better; spreads [0.24, 0.54] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 10.88 [0.31–57.24] (3 DOMAIN-flagged) | tie | 10.88 vs 13.53 (20 % better; spreads [0.31, 57.24] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.50 [0.24–1.03] (3 DOMAIN-flagged) | tie | 0.50 vs 0.51 (2 % better; spreads [0.24, 1.03] vs [0.24, 1.09] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 79/104 (60 if DOMAIN-only fail) | tie | 78 % vs 76 % (95 % CI [69 %, 85 %] vs [67 %, 83 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (5 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.26 [0.00–0.53] (1 DOMAIN-flagged) | tie | 0.26 vs 0.27 (3 % better; spreads [0.00, 0.53] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.30 [0.12–0.61] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (underslung-lift, ref) (0.30 vs 0.31 (3 % better; spreads [0.12, 0.61] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.83 [0.27–2.11] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, underslung-lift) (0.70 vs 0.83 (16 % better; spreads [0.27, 1.32] vs [0.27, 2.11] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.96 [0.11–1.69] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, underslung-lift) (0.73 vs 0.96 (24 % better; spreads [0.11, 1.77] vs [0.11, 1.69] overlap)); as failures → n/a (no samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 1/16 (0 if DOMAIN-only fail) | tie | 6 % vs 6 % (95 % CI [1 %, 28 %] vs [1 %, 28 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 2/16 (1 if DOMAIN-only fail) | tie | 25 % vs 13 % (95 % CI [10 %, 49 %] vs [3 %, 36 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 5/16 (2 if DOMAIN-only fail) | tie | 31 % vs 31 % (95 % CI [14 %, 56 %] vs [14 %, 56 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 5/16 (2 if DOMAIN-only fail) | tie | 31 % vs 31 % (95 % CI [14 %, 56 %] vs [14 %, 56 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 15/16 (8 if DOMAIN-only fail) | tie | 94 % vs 94 % (95 % CI [72 %, 99 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [81 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 13/64 (5 if DOMAIN-only fail) | tie | 23 % vs 20 % (95 % CI [15 %, 35 %] vs [12 %, 32 %], overlap) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 44/45 (4 if DOMAIN-only fail) | tie | 98 % vs 98 % (95 % CI [88 %, 100 %] vs [88 %, 100 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 26/27 (3 if DOMAIN-only fail) | tie | 96 % vs 96 % (95 % CI [82 %, 99 %] vs [82 %, 99 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 12/12 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### canted-lift

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 169.5 (margin 68 %, T/W 2.27) | tie | Δ +0.11 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 175.3 (margin 60 %, T/W 2.10) | tie | Δ +0.11 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 181.7 (margin 53 %, T/W 1.96) | tie | Δ +0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.6 (margin 45 %, T/W 1.83) | tie | Δ +0.13 %, interval [+0.10 %, +0.16 %]: \|Δ\| < 1 % (floor) |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 196.0 (margin 38 %, T/W 1.72) | tie | Δ +0.13 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 204.0 (margin 30 %, T/W 1.62) | tie | Δ +0.14 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 212.5 (margin 23 %, T/W 1.53) | tie | Δ +0.14 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.6 (margin 45 %, T/W 1.83) | tie | Δ +0.13 %, interval [+0.10 %, +0.16 %]: \|Δ\| < 1 % (floor) |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 191.8 (margin 42 %, T/W 1.78) | tie | Δ +0.13 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 195.0 (margin 38 %, T/W 1.73) | tie | Δ +0.13 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 198.4 (margin 35 %, T/W 1.68) | tie | Δ +0.13 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 201.9 (margin 32 %, T/W 1.64) | tie | Δ +0.14 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 209.2 (margin 26 %, T/W 1.55) | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.68 (172 W, 84 min, 66 km) | tie | Δ -0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.56 (179 W, 81 min, 68 km) | tie | Δ -0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.53 (190 W, 76 min, 69 km) | tie | Δ -0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.55 (205 W, 71 min, 68 km) | tie | Δ +0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.63 (222 W, 65 min, 66 km) | tie | Δ +0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.75 (243 W, 59 min, 64 km) | tie | Δ +0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.91 (267 W, 54 min, 62 km) | tie | Δ +0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.09 (295 W, 49 min, 59 km) | tie | Δ +0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.30 (325 W, 44 min, 56 km) | tie | Δ +0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.54 (360 W, 40 min, 53 km) | tie | Δ +0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.81 (398 W, 36 min, 50 km) | tie | Δ +0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.09 (440 W, 32 min, 47 km) | tie | Δ +0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 80.2 | tie | Δ -0.32 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 68.5 | tie | Δ -0.32 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 188.5 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +28 %) | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 80.6 (12 min; 15 °C ✓ +246 %; −10 °C ✓ +215 %) | tie | Δ +0.75 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 110.1 (15 min; 15 °C ✓ +154 %; −10 °C ✓ +133 %) | tie | Δ +0.82 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 197.5 (20 min; 15 °C ✓ +41 %; −10 °C ✓ +34 %) | pending | Δ +1.01 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 219.3 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | tie | Δ +0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 202.0 (31 min; 15 °C ✓ +38 %; −10 °C ✓ +19 %) | tie | Δ +0.16 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 192.6 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | tie | Δ +0.19 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 72.7 km at 15.4 m/s (trim V_br 15.1) | tie | Δ -0.25 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 62.8 | tie | Δ -0.38 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 13.6 | pending | Δ -1.33 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 13.4 | pending | Δ -1.31 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 44.3 (hover 1116 W, T/W 1.48) | pending | Δ -2.63 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 40.6 (hover 1178 W, T/W 1.42) | pending | Δ -2.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 35.8 (hover 1245 W, T/W 1.34) | pending | Δ -3.38 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 31.4 (hover 1318 W, T/W 1.26) | pending | Δ -2.97 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 58.4 (hover 1135 W, T/W 1.65) | tie | Δ -0.45 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 59.2 (hover 1198 W, T/W 1.55) | tie | Δ -0.58 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 57.8 (hover 1266 W, T/W 1.46) | pending | Δ -1.32 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 54.3 (hover 1341 W, T/W 1.36) | pending | Δ -1.51 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 65.1 (hover 1163 W, T/W 1.83) | tie | Δ -0.33 %, interval [-0.45 %, -0.25 %]: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 66.1 (hover 1227 W, T/W 1.71) | tie | Δ -0.35 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 66.1 (hover 1298 W, T/W 1.59) | tie | Δ -0.37 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 65.1 (hover 1374 W, T/W 1.48) | tie | Δ -0.40 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 68.5 (hover 1181 W, T/W 1.91) | tie | Δ -0.30 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 69.4 (hover 1246 W, T/W 1.78) | tie | Δ -0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 69.2 (hover 1318 W, T/W 1.65) | tie | Δ -0.33 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 68.0 (hover 1396 W, T/W 1.52) | tie | Δ -0.35 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 72.1 (hover 1207 W, T/W 1.97) | tie | Δ -0.26 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 72.8 (hover 1275 W, T/W 1.85) | tie | Δ -0.27 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 72.3 (hover 1348 W, T/W 1.71) | tie | Δ -0.31 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 70.6 (hover 1428 W, T/W 1.57) | tie | Δ -0.32 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | tie | 50 % vs 50 % (95 % CI [15 %, 85 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 3/4 (2 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (7 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 15/15 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 12/15 (7 if DOMAIN-only fail) | tie | 80 % vs 80 % (95 % CI [55 %, 93 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 7/15 (4 if DOMAIN-only fail) | tie | 60 % vs 47 % (95 % CI [36 %, 80 %] vs [25 %, 70 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 8 m/s (0 grid steps) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.27 [0.09–0.61] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (canted-lift, ref) (0.27 vs 0.30 (11 % better; spreads [0.09, 0.61] vs [0.08, 0.71] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.40 [0.04–1.43] (7 DOMAIN-flagged) | tie | 0.27 vs 0.40 (32 % better; spreads [0.00, 0.55] vs [0.04, 1.43] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.64 [0.46–0.95] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, canted-lift) (0.62 vs 0.64 (2 % better; spreads [0.46, 0.93] vs [0.46, 0.95] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 21.9 (15/15) [— w/o DOMAIN-flagged] | pending | Δ -3.03 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.36 [0.31–0.46] (4 DOMAIN-flagged) | tie | 0.36 vs 0.38 (7 % better; spreads [0.31, 0.46] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 7.61 [0.48–31.50] (3 DOMAIN-flagged) | tie | 7.61 vs 13.53 (44 % better; spreads [0.48, 31.50] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.50 [0.32–1.14] (4 DOMAIN-flagged) | tie | 0.50 vs 0.51 (1 % better; spreads [0.32, 1.14] vs [0.24, 1.09] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 84/104 (52 if DOMAIN-only fail) | tie | 81 % vs 78 % (95 % CI [72 %, 87 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.13 [0.00–0.39] (2 DOMAIN-flagged) | tie | 0.13 vs 0.27 (54 % better; spreads [0.00, 0.39] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.29 [0.13–0.57] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (canted-lift, ref) (0.29 vs 0.31 (7 % better; spreads [0.13, 0.57] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.72 [0.25–1.31] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, canted-lift) (0.70 vs 0.72 (3 % better; spreads [0.27, 1.32] vs [0.25, 1.31] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.37 [0.00–0.72] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (canted-lift, ref) (0.37 vs 0.73 (50 % better; spreads [0.00, 0.72] vs [0.11, 1.77] overlap)); as failures → n/a (no samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 0/16 | tie | 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 0/16 | tie | 25 % vs 0 % (95 % CI [10 %, 49 %] vs [0 %, 19 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 0/16 | tie | 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 0/16 | tie | 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 94 % (95 % CI [81 %, 100 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [81 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 0/64 | not established | not established (model domain): DOMAIN-only runs as passes → ref (23 % vs 0 % (95 % CI [15 %, 35 %] vs [0 %, 6 %], disjoint)); as failures → tie (ref, canted-lift) (6 % vs 0 % (95 % CI [2 %, 15 %] vs [0 %, 6 %], overlap)) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 44/45 (1 if DOMAIN-only fail) | tie | 98 % vs 98 % (95 % CI [88 %, 100 %] vs [88 %, 100 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 27/27 (1 if DOMAIN-only fail) | tie | 100 % vs 96 % (95 % CI [88 %, 100 %] vs [82 %, 99 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 11/12 (0 if DOMAIN-only fail) | tie | 100 % vs 92 % (95 % CI [76 %, 100 %] vs [65 %, 99 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### low-boom

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 172.2 (margin 65 %, T/W 2.24) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 178.2 (margin 57 %, T/W 2.07) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 184.6 (margin 50 %, T/W 1.93) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 191.6 (margin 43 %, T/W 1.81) | small worse | Δ +1.72 %, interval [+1.12 %, +3.29 %]: 1–3 % and the interval excludes 0 |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 199.1 (margin 35 %, T/W 1.70) | pending | Δ +1.73 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 207.2 (margin 28 %, T/W 1.60) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 215.8 (margin 21 %, T/W 1.51) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 191.6 (margin 43 %, T/W 1.81) | small worse | Δ +1.72 %, interval [+1.12 %, +3.29 %]: 1–3 % and the interval excludes 0 |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 194.9 (margin 39 %, T/W 1.75) | pending | Δ +1.76 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 198.3 (margin 36 %, T/W 1.71) | pending | Δ +1.79 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 201.8 (margin 33 %, T/W 1.66) | pending | Δ +1.83 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 205.4 (margin 30 %, T/W 1.62) | pending | Δ +1.86 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 213.0 (margin 23 %, T/W 1.53) | pending | Δ +1.93 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.75 (175 W, 83 min, 64 km) | pending | Δ +1.78 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.62 (183 W, 79 min, 67 km) | pending | Δ +1.76 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.59 (194 W, 75 min, 67 km) | pending | Δ +1.73 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.61 (208 W, 69 min, 67 km) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.69 (226 W, 64 min, 65 km) | pending | Δ +1.70 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.81 (247 W, 58 min, 63 km) | pending | Δ +1.68 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.97 (272 W, 53 min, 60 km) | pending | Δ +1.68 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.16 (300 W, 48 min, 58 km) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.38 (331 W, 43 min, 55 km) | pending | Δ +1.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.62 (366 W, 39 min, 52 km) | pending | Δ +1.73 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.89 (405 W, 35 min, 49 km) | pending | Δ +1.74 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.18 (448 W, 32 min, 46 km) | pending | Δ +1.75 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 78.0 | pending | Δ -3.13 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 67.2 | pending | Δ -2.26 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 191.5 (46 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | pending | Δ +1.75 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 80.7 (12 min; 15 °C ✓ +245 %; −10 °C ✓ +214 %) | tie | Δ +0.78 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 109.9 (15 min; 15 °C ✓ +154 %; −10 °C ✓ +133 %) | tie | Δ +0.69 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 197.5 (20 min; 15 °C ✓ +41 %; −10 °C ✓ +34 %) | pending | Δ +1.00 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 224.5 (61 min; 15 °C ✓ +24 %; −10 °C ✓ +8 %) | pending | Δ +2.48 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 205.2 (31 min; 15 °C ✓ +36 %; −10 °C ✓ +18 %) | pending | Δ +1.77 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 195.6 (47 min; 15 °C ✓ +42 %; −10 °C ✓ +24 %) | pending | Δ +1.77 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 71.3 km at 15.5 m/s (trim V_br 15.0) | pending | Δ -2.17 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 61.6 | pending | Δ -2.36 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 13.5 | pending | Δ -2.19 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 13.3 | pending | Δ -2.17 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 42.8 (hover 1124 W, T/W 1.46) | pending | Δ -5.99 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 39.2 (hover 1187 W, T/W 1.40) | pending | Δ -6.16 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 34.5 (hover 1254 W, T/W 1.32) | pending | Δ -6.95 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 30.3 (hover 1328 W, T/W 1.24) | pending | Δ -6.65 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 57.3 (hover 1143 W, T/W 1.63) | pending | Δ -2.44 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 57.9 (hover 1207 W, T/W 1.54) | pending | Δ -2.70 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 56.3 (hover 1276 W, T/W 1.44) | pending | Δ -3.93 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 52.8 (hover 1351 W, T/W 1.35) | pending | Δ -4.27 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 63.9 (hover 1171 W, T/W 1.81) | small worse | Δ -2.24 %, interval [-3.93 %, -1.57 %]: 1–3 % and the interval excludes 0 |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 64.8 (hover 1236 W, T/W 1.69) | pending | Δ -2.31 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 64.8 (hover 1307 W, T/W 1.57) | pending | Δ -2.39 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 63.7 (hover 1384 W, T/W 1.46) | pending | Δ -2.47 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 67.2 (hover 1189 W, T/W 1.89) | pending | Δ -2.19 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 68.0 (hover 1256 W, T/W 1.76) | pending | Δ -2.26 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 67.9 (hover 1328 W, T/W 1.63) | pending | Δ -2.31 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 66.6 (hover 1406 W, T/W 1.51) | pending | Δ -2.39 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 70.7 (hover 1216 W, T/W 1.95) | pending | Δ -2.14 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 71.3 (hover 1284 W, T/W 1.83) | pending | Δ -2.21 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 70.9 (hover 1358 W, T/W 1.69) | pending | Δ -2.30 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 69.2 (hover 1438 W, T/W 1.55) | pending | Δ -2.37 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 3/4 (1 if DOMAIN-only fail) | tie | 75 % vs 50 % (95 % CI [30 %, 95 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 3/4 (2 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 3/4 (0 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 3/4 (0 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (7 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 14/15 (1 if DOMAIN-only fail) | tie | 100 % vs 93 % (95 % CI [80 %, 100 %] vs [70 %, 99 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 12/15 (6 if DOMAIN-only fail) | tie | 80 % vs 80 % (95 % CI [55 %, 93 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 6/15 | tie | 60 % vs 40 % (95 % CI [36 %, 80 %] vs [20 %, 64 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 8 m/s (0 grid steps) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.29 [0.08–0.76] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (low-boom, ref) (0.29 vs 0.30 (2 % better; spreads [0.08, 0.76] vs [0.08, 0.71] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.43 [0.04–1.44] (7 DOMAIN-flagged) | tie | 0.27 vs 0.43 (38 % better; spreads [0.00, 0.55] vs [0.04, 1.44] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.59 [0.31–0.88] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (low-boom, ref) (0.59 vs 0.62 (5 % better; spreads [0.31, 0.88] vs [0.46, 0.93] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 23.0 (15/15) [— w/o DOMAIN-flagged] | pending | Δ +1.73 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (4 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.35 [0.24–0.48] (3 DOMAIN-flagged) | tie | 0.35 vs 0.38 (9 % better; spreads [0.24, 0.48] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 10.96 [0.31–47.59] (3 DOMAIN-flagged) | tie | 10.96 vs 13.53 (19 % better; spreads [0.31, 47.59] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.54 [0.24–1.26] (2 DOMAIN-flagged) | tie | 0.51 vs 0.54 (6 % better; spreads [0.24, 1.09] vs [0.24, 1.26] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 82/104 (65 if DOMAIN-only fail) | tie | 79 % vs 78 % (95 % CI [70 %, 86 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (5 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.26 [0.00–0.55] (1 DOMAIN-flagged) | tie | 0.26 vs 0.27 (3 % better; spreads [0.00, 0.55] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 5/6 (0 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.29 [0.12–0.60] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (low-boom, ref) (0.29 vs 0.31 (6 % better; spreads [0.12, 0.60] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.56 [0.26–0.91] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (low-boom, ref) (0.56 vs 0.70 (20 % better; spreads [0.26, 0.91] vs [0.27, 1.32] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.78 [0.11–2.06] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, low-boom) (0.73 vs 0.78 (7 % better; spreads [0.11, 1.77] vs [0.11, 2.06] overlap)); as failures → n/a (no samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 2/16 (0 if DOMAIN-only fail) | tie | 13 % vs 6 % (95 % CI [3 %, 36 %] vs [1 %, 28 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 4/16 (0 if DOMAIN-only fail) | tie | 25 % vs 25 % (95 % CI [10 %, 49 %] vs [10 %, 49 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 7/16 (0 if DOMAIN-only fail) | tie | 44 % vs 31 % (95 % CI [23 %, 67 %] vs [14 %, 56 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 5/16 (0 if DOMAIN-only fail) | tie | 31 % vs 31 % (95 % CI [14 %, 56 %] vs [14 %, 56 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 94 % (95 % CI [81 %, 100 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [81 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 18/64 (0 if DOMAIN-only fail) | tie | 28 % vs 23 % (95 % CI [19 %, 40 %] vs [15 %, 35 %], overlap) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 45/45 (4 if DOMAIN-only fail) | tie | 100 % vs 98 % (95 % CI [92 %, 100 %] vs [88 %, 100 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 27/27 (3 if DOMAIN-only fail) | tie | 100 % vs 96 % (95 % CI [88 %, 100 %] vs [82 %, 99 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 12/12 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### swap-pusher

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 166.4 (margin 72 %, T/W 2.33) | pending | Δ -1.71 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 172.0 (margin 64 %, T/W 2.15) | pending | Δ -1.81 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 177.9 (margin 57 %, T/W 1.99) | pending | Δ -1.98 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 184.3 (margin 50 %, T/W 1.86) | tie | Δ -2.14 %, interval [-1.91 %, +1.95 %]: interval includes 0 |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 191.2 (margin 42 %, T/W 1.75) | pending | Δ -2.32 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 198.5 (margin 35 %, T/W 1.64) | pending | Δ -2.54 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 206.4 (margin 28 %, T/W 1.55) | pending | Δ -2.75 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 2/3 (0 if DOMAIN-only fail) | tie | 100 % vs 67 % (95 % CI [44 %, 100 %] vs [21 %, 94 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 2/3 (0 if DOMAIN-only fail) | tie | 100 % vs 67 % (95 % CI [44 %, 100 %] vs [21 %, 94 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 184.3 (margin 50 %, T/W 1.86) | tie | Δ -2.14 %, interval [-1.91 %, +1.95 %]: interval includes 0 |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 187.3 (margin 46 %, T/W 1.81) | pending | Δ -2.22 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 190.3 (margin 43 %, T/W 1.76) | pending | Δ -2.29 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 193.4 (margin 40 %, T/W 1.71) | pending | Δ -2.38 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 196.7 (margin 37 %, T/W 1.67) | pending | Δ -2.47 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 203.4 (margin 31 %, T/W 1.59) | pending | Δ -2.66 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.57 (167 W, 88 min, 69 km) | pending | Δ -3.04 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.47 (175 W, 84 min, 71 km) | pending | Δ -2.63 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.45 (186 W, 79 min, 71 km) | pending | Δ -2.29 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.48 (200 W, 73 min, 70 km) | pending | Δ -2.02 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.56 (218 W, 67 min, 69 km) | pending | Δ -1.83 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.69 (239 W, 61 min, 66 km) | pending | Δ -1.71 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.84 (263 W, 56 min, 64 km) | pending | Δ -1.68 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.02 (290 W, 51 min, 61 km) | pending | Δ -1.65 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.23 (320 W, 46 min, 58 km) | pending | Δ -1.64 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.47 (354 W, 41 min, 54 km) | pending | Δ -1.64 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.73 (391 W, 37 min, 51 km) | pending | Δ -1.66 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.01 (433 W, 34 min, 48 km) | pending | Δ -1.69 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 81.3 | tie | Δ +0.94 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 71.3 | pending | Δ +3.66 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 184.4 (46 min; 15 °C ✓ +52 %; −10 °C ✓ +32 %) | pending | Δ -2.02 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 77.0 (12 min; 15 °C ✓ +264 %; −10 °C ✓ +231 %) | pending | Δ -3.77 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 104.9 (15 min; 15 °C ✓ +167 %; −10 °C ✓ +146 %) | pending | Δ -3.96 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 188.4 (20 min; 15 °C ✓ +49 %; −10 °C ✓ +41 %) | pending | Δ -3.65 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 212.5 (61 min; 15 °C ✓ +32 %; −10 °C ✓ +15 %) | pending | Δ -2.99 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 198.0 (31 min; 15 °C ✓ +42 %; −10 °C ✓ +22 %) | pending | Δ -1.81 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 188.4 (47 min; 15 °C ✓ +49 %; −10 °C ✓ +29 %) | pending | Δ -2.01 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 75.1 km at 15.2 m/s (trim V_br 14.9) | pending | Δ +3.03 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 65.1 | pending | Δ +3.21 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 14.3 | pending | Δ +3.78 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 14.0 | pending | Δ +3.72 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 50.8 (hover 1058 W, T/W 1.51) | pending | Δ +11.55 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 47.1 (hover 1117 W, T/W 1.45) | pending | Δ +12.81 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 42.5 (hover 1181 W, T/W 1.36) | pending | Δ +14.81 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 36.8 (hover 1250 W, T/W 1.28) | pending | Δ +13.66 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 60.8 (hover 1076 W, T/W 1.68) | pending | Δ +3.50 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 61.9 (hover 1136 W, T/W 1.58) | pending | Δ +3.99 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 62.0 (hover 1201 W, T/W 1.48) | pending | Δ +5.89 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 59.7 (hover 1271 W, T/W 1.39) | pending | Δ +8.31 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 67.4 (hover 1102 W, T/W 1.86) | tie | Δ +3.16 %, interval [-1.56 %, +3.00 %]: interval includes 0 |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 68.7 (hover 1164 W, T/W 1.74) | pending | Δ +3.46 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 69.0 (hover 1230 W, T/W 1.62) | pending | Δ +3.86 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 68.2 (hover 1303 W, T/W 1.50) | pending | Δ +4.32 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 70.8 (hover 1119 W, T/W 1.95) | pending | Δ +3.10 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 71.9 (hover 1182 W, T/W 1.81) | pending | Δ +3.41 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 72.1 (hover 1250 W, T/W 1.68) | pending | Δ +3.76 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 71.2 (hover 1323 W, T/W 1.55) | pending | Δ +4.24 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 74.5 (hover 1144 W, T/W 2.01) | pending | Δ +3.02 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 75.4 (hover 1208 W, T/W 1.89) | pending | Δ +3.36 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 75.3 (hover 1278 W, T/W 1.74) | pending | Δ +3.80 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 73.9 (hover 1354 W, T/W 1.60) | pending | Δ +4.33 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: better) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 1/4 (0 if DOMAIN-only fail) | tie | 50 % vs 25 % (95 % CI [15 %, 85 %] vs [5 %, 70 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (9 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 14/15 (0 if DOMAIN-only fail) | tie | 100 % vs 93 % (95 % CI [80 %, 100 %] vs [70 %, 99 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 15/15 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 12/15 (8 if DOMAIN-only fail) | tie | 80 % vs 80 % (95 % CI [55 %, 93 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 5/15 (3 if DOMAIN-only fail) | tie | 60 % vs 33 % (95 % CI [36 %, 80 %] vs [15 %, 58 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 10 (0 if DOMAIN-only fail) | tie | 10 vs 8 m/s (1 grid step) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.30 [0.06–0.74] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, swap-pusher) (0.30 vs 0.30 (1 % better; spreads [0.08, 0.71] vs [0.06, 0.74] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.54 [0.00–2.98] (6 DOMAIN-flagged) | tie | 0.27 vs 0.54 (50 % better; spreads [0.00, 0.55] vs [0.00, 2.98] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.63 [0.47–0.86] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, swap-pusher) (0.62 vs 0.63 (1 % better; spreads [0.46, 0.93] vs [0.47, 0.86] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 22.3 (15/15) [— w/o DOMAIN-flagged] | pending | Δ -1.61 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 8 (4 if DOMAIN-only fail) | tie | 8 vs 6.5 m/s (1 grid step) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.35 [0.27–0.46] (3 DOMAIN-flagged) | tie | 0.35 vs 0.38 (9 % better; spreads [0.27, 0.46] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 6.92 [0.34–31.21] | tie | 6.92 vs 13.53 (49 % better; spreads [0.34, 31.21] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.56 [0.27–1.30] (3 DOMAIN-flagged) | tie | 0.51 vs 0.56 (9 % better; spreads [0.24, 1.09] vs [0.27, 1.30] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 80/104 (65 if DOMAIN-only fail) | tie | 78 % vs 77 % (95 % CI [69 %, 85 %] vs [68 %, 84 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.11 [0.00–0.40] (2 DOMAIN-flagged) | tie | 0.11 vs 0.27 (59 % better; spreads [0.00, 0.40] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 5/6 (0 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.28 [0.13–0.73] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (swap-pusher, ref) (0.28 vs 0.31 (9 % better; spreads [0.13, 0.73] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 3/6 (0 if DOMAIN-only fail) | tie | 83 % vs 50 % (95 % CI [44 %, 97 %] vs [19 %, 81 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.65 [0.08–1.64] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (swap-pusher, ref) (0.65 vs 0.70 (6 % better; spreads [0.08, 1.64] vs [0.27, 1.32] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.84 [0.00–2.26] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, swap-pusher) (0.73 vs 0.84 (13 % better; spreads [0.11, 1.77] vs [0.00, 2.26] overlap)); as failures → n/a (no samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 33/36 (17 if DOMAIN-only fail) | tie | 100 % vs 92 % (95 % CI [90 %, 100 %] vs [78 %, 97 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 0/16 | tie | 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 0/16 | tie | 25 % vs 0 % (95 % CI [10 %, 49 %] vs [0 %, 19 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 2/16 (0 if DOMAIN-only fail) | tie | 31 % vs 13 % (95 % CI [14 %, 56 %] vs [3 %, 36 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 1/16 (0 if DOMAIN-only fail) | tie | 31 % vs 6 % (95 % CI [14 %, 56 %] vs [1 %, 28 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 16/16 (8 if DOMAIN-only fail) | tie | 100 % vs 94 % (95 % CI [81 %, 100 %] vs [72 %, 99 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 16/16 (7 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [81 %, 100 %] vs [81 %, 100 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 3/64 (0 if DOMAIN-only fail) | not established | not established (model domain): DOMAIN-only runs as passes → ref (23 % vs 5 % (95 % CI [15 %, 35 %] vs [2 %, 13 %], disjoint)); as failures → tie (ref, swap-pusher) (6 % vs 0 % (95 % CI [2 %, 15 %] vs [0 %, 6 %], overlap)) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 34/45 (1 if DOMAIN-only fail) | not established | not established (model domain): DOMAIN-only runs as passes → ref (98 % vs 76 % (95 % CI [88 %, 100 %] vs [61 %, 86 %], disjoint)); as failures → tie (ref, swap-pusher) (9 % vs 2 % (95 % CI [4 %, 21 %] vs [0 %, 12 %], overlap)) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 22/27 (0 if DOMAIN-only fail) | tie | 96 % vs 81 % (95 % CI [82 %, 99 %] vs [63 %, 92 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 8/12 (1 if DOMAIN-only fail) | tie | 100 % vs 67 % (95 % CI [76 %, 100 %] vs [39 %, 86 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 100 % vs 67 % (95 % CI [61 %, 100 %] vs [30 %, 90 %], overlap) |

### tailboom-bars

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 169.4 (margin 68 %, T/W 2.27) | tie | Δ +0.03 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 175.2 (margin 61 %, T/W 2.10) | tie | Δ +0.02 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 181.5 (margin 53 %, T/W 1.96) | tie | Δ +0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.4 (margin 46 %, T/W 1.83) | tie | Δ +0.01 %, interval [-0.11 %, +0.20 %]: \|Δ\| < 1 % (floor) |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 195.7 (margin 38 %, T/W 1.72) | tie | Δ -0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 203.7 (margin 31 %, T/W 1.62) | tie | Δ -0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 212.2 (margin 24 %, T/W 1.53) | tie | Δ -0.02 %, interval no interval: \|Δ\| < 1 % (floor) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 188.4 (margin 46 %, T/W 1.83) | tie | Δ +0.01 %, interval [-0.11 %, +0.20 %]: \|Δ\| < 1 % (floor) |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 191.5 (margin 42 %, T/W 1.78) | tie | Δ +0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 194.8 (margin 39 %, T/W 1.73) | tie | Δ -0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 198.1 (margin 36 %, T/W 1.68) | tie | Δ -0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 201.6 (margin 33 %, T/W 1.64) | tie | Δ -0.01 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 208.9 (margin 26 %, T/W 1.55) | tie | Δ -0.02 %, interval no interval: \|Δ\| < 1 % (floor) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 5/6 (3 if DOMAIN-only fail) | tie | 100 % vs 83 % (95 % CI [61 %, 100 %] vs [44 %, 97 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.68 (172 W, 85 min, 66 km) | tie | Δ +0.03 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.56 (180 W, 81 min, 68 km) | tie | Δ +0.05 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.53 (191 W, 76 min, 69 km) | tie | Δ +0.08 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.56 (205 W, 71 min, 68 km) | tie | Δ +0.09 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.63 (222 W, 65 min, 67 km) | tie | Δ +0.10 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.75 (243 W, 60 min, 65 km) | tie | Δ +0.11 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 3.91 (267 W, 54 min, 62 km) | tie | Δ +0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.10 (295 W, 49 min, 59 km) | tie | Δ +0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.31 (326 W, 44 min, 56 km) | tie | Δ +0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.55 (360 W, 40 min, 53 km) | tie | Δ +0.11 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 4.81 (398 W, 36 min, 50 km) | tie | Δ +0.11 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.10 (440 W, 33 min, 47 km) | tie | Δ +0.10 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 80.6 | tie | Δ +0.16 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 68.8 | tie | Δ +0.14 %, interval no interval: \|Δ\| < 1 % (floor) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | tie | Δ -0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 79.7 (12 min; 15 °C ✓ +250 %; −10 °C ✓ +219 %) | tie | Δ -0.41 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 108.7 (15 min; 15 °C ✓ +157 %; −10 °C ✓ +137 %) | tie | Δ -0.46 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 194.3 (20 min; 15 °C ✓ +44 %; −10 °C ✓ +37 %) | tie | Δ -0.59 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 219.1 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | tie | Δ +0.00 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 201.7 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | tie | Δ +0.02 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +27 %) | tie | Δ -0.02 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 73.0 km at 15.4 m/s (trim V_br 15.1) | tie | Δ +0.08 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 63.1 | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 13.9 | tie | Δ +0.90 %, interval no interval: \|Δ\| < 1 % (floor) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 13.7 | tie | Δ +0.89 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 46.3 (hover 1095 W, T/W 1.48) | pending | Δ +1.64 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 42.5 (hover 1156 W, T/W 1.42) | pending | Δ +1.71 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 37.8 (hover 1222 W, T/W 1.34) | pending | Δ +2.16 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 33.0 (hover 1294 W, T/W 1.26) | pending | Δ +1.91 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 58.8 (hover 1114 W, T/W 1.65) | tie | Δ +0.18 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 59.7 (hover 1176 W, T/W 1.55) | tie | Δ +0.27 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 59.0 (hover 1243 W, T/W 1.46) | tie | Δ +0.79 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 55.6 (hover 1316 W, T/W 1.36) | tie | Δ +0.94 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 65.4 (hover 1141 W, T/W 1.83) | tie | Δ +0.12 %, interval [-0.19 %, +0.32 %]: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 66.5 (hover 1204 W, T/W 1.71) | tie | Δ +0.14 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 66.5 (hover 1273 W, T/W 1.59) | tie | Δ +0.17 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 65.5 (hover 1349 W, T/W 1.48) | tie | Δ +0.22 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 68.7 (hover 1159 W, T/W 1.91) | tie | Δ +0.10 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 69.7 (hover 1223 W, T/W 1.78) | tie | Δ +0.12 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 69.6 (hover 1293 W, T/W 1.65) | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 68.4 (hover 1370 W, T/W 1.52) | tie | Δ +0.19 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 72.3 (hover 1185 W, T/W 1.97) | tie | Δ +0.07 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 73.0 (hover 1251 W, T/W 1.85) | tie | Δ +0.10 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 72.7 (hover 1323 W, T/W 1.71) | tie | Δ +0.15 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 71.0 (hover 1401 W, T/W 1.57) | tie | Δ +0.19 %, interval no interval: \|Δ\| < 1 % (floor) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 3/4 (1 if DOMAIN-only fail) | tie | 75 % vs 50 % (95 % CI [30 %, 95 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [51 %, 100 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | tie | 75 % vs 50 % (95 % CI [30 %, 95 %] vs [15 %, 85 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (8 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 15/15 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 12/15 (7 if DOMAIN-only fail) | tie | 80 % vs 80 % (95 % CI [55 %, 93 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 9/15 (6 if DOMAIN-only fail) | tie | 60 % vs 60 % (95 % CI [36 %, 80 %] vs [36 %, 80 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 8 (0 if DOMAIN-only fail) | tie | 8 vs 8 m/s (0 grid steps) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.31 [0.08–0.65] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, tailboom-bars) (0.30 vs 0.31 (2 % better; spreads [0.08, 0.71] vs [0.08, 0.65] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.38 [0.00–1.27] (7 DOMAIN-flagged) | tie | 0.27 vs 0.38 (28 % better; spreads [0.00, 0.55] vs [0.00, 1.27] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.62 [0.44–0.96] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (tailboom-bars, ref) (0.62 vs 0.62 (1 % better; spreads [0.44, 0.96] vs [0.46, 0.93] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 22.2 (15/15) [— w/o DOMAIN-flagged] | pending | Δ -1.96 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small better) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.32 [0.24–0.43] (3 DOMAIN-flagged) | tie | 0.32 vs 0.38 (15 % better; spreads [0.24, 0.43] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 4.99 [0.30–14.24] (3 DOMAIN-flagged) | tie | 4.99 vs 13.53 (63 % better; spreads [0.30, 14.24] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.49 [0.24–1.11] (3 DOMAIN-flagged) | tie | 0.49 vs 0.51 (4 % better; spreads [0.24, 1.11] vs [0.24, 1.09] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 81/104 (58 if DOMAIN-only fail) | tie | 78 % vs 78 % (95 % CI [69 %, 85 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (4 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.27 [0.00–0.55] (2 DOMAIN-flagged) | tie | 0.27 vs 0.27 (3 % better; spreads [0.00, 0.55] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.31 [0.10–0.66] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (tailboom-bars, ref) (0.31 vs 0.31 (1 % better; spreads [0.10, 0.66] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.79 [0.28–1.30] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, tailboom-bars) (0.70 vs 0.79 (12 % better; spreads [0.27, 1.32] vs [0.28, 1.30] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.75 [0.11–1.40] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, tailboom-bars) (0.73 vs 0.75 (3 % better; spreads [0.11, 1.77] vs [0.11, 1.40] overlap)); as failures → n/a (no samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 2/16 (0 if DOMAIN-only fail) | tie | 13 % vs 6 % (95 % CI [3 %, 36 %] vs [1 %, 28 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 6/16 (3 if DOMAIN-only fail) | tie | 38 % vs 25 % (95 % CI [18 %, 61 %] vs [10 %, 49 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 3/16 (2 if DOMAIN-only fail) | tie | 31 % vs 19 % (95 % CI [14 %, 56 %] vs [7 %, 43 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 5/16 (1 if DOMAIN-only fail) | tie | 31 % vs 31 % (95 % CI [14 %, 56 %] vs [14 %, 56 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 14/16 (8 if DOMAIN-only fail) | tie | 94 % vs 88 % (95 % CI [72 %, 99 %] vs [64 %, 97 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 12/16 (8 if DOMAIN-only fail) | tie | 100 % vs 75 % (95 % CI [81 %, 100 %] vs [51 %, 90 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 16/64 (6 if DOMAIN-only fail) | tie | 25 % vs 23 % (95 % CI [16 %, 37 %] vs [15 %, 35 %], overlap) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 44/45 (6 if DOMAIN-only fail) | tie | 98 % vs 98 % (95 % CI [88 %, 100 %] vs [88 %, 100 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 26/27 (4 if DOMAIN-only fail) | tie | 96 % vs 96 % (95 % CI [82 %, 99 %] vs [82 %, 99 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 12/12 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [76 %, 100 %] vs [76 %, 100 %], overlap) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

### collective-shaft

| group | row | metric | ref | variant | verdict | rule text |
|---|---|---|---|---|---|---|
| G1 | payload 0 kg (trim) | reference-mission energy (Wh) | 169.3 (margin 68 %, T/W 2.27) | 177.6 (margin 58 %, T/W 2.20) | pending | Δ +4.92 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 0.5 kg (trim) | reference-mission energy (Wh) | 175.1 (margin 61 %, T/W 2.10) | 183.7 (margin 51 %, T/W 2.04) | pending | Δ +4.91 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 1 kg (trim) | reference-mission energy (Wh) | 181.5 (margin 53 %, T/W 1.96) | 190.4 (margin 44 %, T/W 1.90) | pending | Δ +4.90 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 1.5 kg (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 197.6 (margin 37 %, T/W 1.78) | worse | Δ +4.90 %, interval [+3.58 %, +8.08 %]: > 3 % and the interval excludes 0 |
| G1 | payload 2 kg (trim) | reference-mission energy (Wh) | 195.7 (margin 38 %, T/W 1.72) | 205.3 (margin 30 %, T/W 1.67) | pending | Δ +4.89 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 2.5 kg (trim) | reference-mission energy (Wh) | 203.7 (margin 31 %, T/W 1.62) | 213.6 (margin 22 %, T/W 1.58) | pending | Δ +4.88 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 3 kg (trim) | reference-mission energy (Wh) | 212.2 (margin 23 %, T/W 1.53) | 222.5 (margin 15 %, T/W 1.49) | pending | Δ +4.86 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G1 | payload 1 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 1.5 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G1 | payload 2 kg, transition-test, 1 env × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 (0 if DOMAIN-only fail) | 3/3 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G2 | empty mass +0 % (trim) | reference-mission energy (Wh) | 188.3 (margin 45 %, T/W 1.83) | 197.6 (margin 37 %, T/W 1.78) | worse | Δ +4.90 %, interval [+3.58 %, +8.08 %]: > 3 % and the interval excludes 0 |
| G2 | empty mass +5 % (trim) | reference-mission energy (Wh) | 191.5 (margin 42 %, T/W 1.78) | 201.1 (margin 33 %, T/W 1.73) | pending | Δ +4.99 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +10 % (trim) | reference-mission energy (Wh) | 194.8 (margin 39 %, T/W 1.73) | 204.6 (margin 30 %, T/W 1.68) | pending | Δ +5.07 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +15 % (trim) | reference-mission energy (Wh) | 198.1 (margin 36 %, T/W 1.68) | 208.4 (margin 27 %, T/W 1.63) | pending | Δ +5.16 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +20 % (trim) | reference-mission energy (Wh) | 201.6 (margin 32 %, T/W 1.64) | 212.2 (margin 24 %, T/W 1.59) | pending | Δ +5.26 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty mass +30 % (trim) | reference-mission energy (Wh) | 208.9 (margin 26 %, T/W 1.55) | 220.3 (margin 17 %, T/W 1.51) | pending | Δ +5.44 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G2 | empty +0 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +15 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G2 | empty +30 %, transition-test calm + 6.5 m/s 90° | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G5 | 13 m/s (trim) | cruise energy per km (Wh/km) | 3.68 (172 W, 84 min, 66 km) | 3.85 (180 W, 78 min, 61 km) | pending | Δ +4.59 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 14 m/s (trim) | cruise energy per km (Wh/km) | 3.56 (179 W, 81 min, 68 km) | 3.72 (187 W, 75 min, 63 km) | pending | Δ +4.40 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 15 m/s (trim) | cruise energy per km (Wh/km) | 3.53 (190 W, 76 min, 69 km) | 3.68 (199 W, 71 min, 64 km) | pending | Δ +4.25 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 16 m/s (trim) | cruise energy per km (Wh/km) | 3.55 (205 W, 71 min, 68 km) | 3.71 (213 W, 66 min, 64 km) | pending | Δ +4.31 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 17 m/s (trim) | cruise energy per km (Wh/km) | 3.63 (222 W, 65 min, 67 km) | 3.79 (232 W, 61 min, 62 km) | pending | Δ +4.31 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 18 m/s (trim) | cruise energy per km (Wh/km) | 3.75 (243 W, 60 min, 64 km) | 3.91 (254 W, 56 min, 60 km) | pending | Δ +4.35 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 19 m/s (trim) | cruise energy per km (Wh/km) | 3.91 (267 W, 54 min, 62 km) | 4.08 (279 W, 50 min, 57 km) | pending | Δ +4.43 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 20 m/s (trim) | cruise energy per km (Wh/km) | 4.09 (295 W, 49 min, 59 km) | 4.28 (308 W, 46 min, 55 km) | pending | Δ +4.59 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 21 m/s (trim) | cruise energy per km (Wh/km) | 4.30 (325 W, 44 min, 56 km) | 4.51 (341 W, 41 min, 52 km) | pending | Δ +4.76 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 22 m/s (trim) | cruise energy per km (Wh/km) | 4.54 (360 W, 40 min, 53 km) | 4.76 (377 W, 37 min, 49 km) | pending | Δ +4.89 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 23 m/s (trim) | cruise energy per km (Wh/km) | 4.81 (398 W, 36 min, 50 km) | 5.05 (418 W, 33 min, 46 km) | pending | Δ +5.00 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 24 m/s (trim) | cruise energy per km (Wh/km) | 5.09 (440 W, 33 min, 47 km) | 5.35 (463 W, 30 min, 43 km) | pending | Δ +5.12 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | maximum endurance at V_be (trim) | cruise endurance at V_be (min) | 80.5 | 74.3 | pending | Δ -7.68 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | maximum range at V_br (trim) | range at V_br (km) | 68.7 | 64.1 | pending | Δ -6.80 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G5 | 15 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 17 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 20 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G5 | 22 m/s commanded, transition-test (60 s cruise) calm | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G6 | reference: 45 min cruise at design speed | plan energy (composed) (Wh) | 188.2 (46 min; 15 °C ✓ +48 %; −10 °C ✓ +29 %) | 197.4 (46 min; 15 °C ✓ +40 %; −10 °C ✓ +20 %) | pending | Δ +4.90 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | short hop: 2 × 5 km with a landing | plan energy (composed) (Wh) | 80.0 (12 min; 15 °C ✓ +249 %; −10 °C ✓ +217 %) | 85.7 (12 min; 15 °C ✓ +223 %; −10 °C ✓ +193 %) | pending | Δ +7.05 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | delivery: 3 legs × 4 km, landing at each stop | plan energy (composed) (Wh) | 109.2 (15 min; 15 °C ✓ +156 %; −10 °C ✓ +135 %) | 117.2 (15 min; 15 °C ✓ +136 %; −10 °C ✓ +118 %) | pending | Δ +7.32 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | inspection: 3 stations × 120 s hover, 2 km legs, cruise home | plan energy (composed) (Wh) | 195.5 (20 min; 15 °C ✓ +43 %; −10 °C ✓ +36 %) | 212.0 (20 min; 15 °C ✓ +31 %; −10 °C ✓ +25 %) | pending | Δ +8.45 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | survey: 60 min loiter (r 120 m) at V_be, ≥ the controller's turn floor | plan energy (composed) (Wh) | 219.0 (61 min; 15 °C ✓ +27 %; −10 °C ✓ +11 %) | 234.3 (61 min; 15 °C ✓ +18 %; −10 °C ✗ -0 %) | pending | Δ +6.96 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | high-speed dash: 30 min at 22 m/s | plan energy (composed) (Wh) | 201.6 (31 min; 15 °C ✓ +39 %; −10 °C ✓ +20 %) | 212.5 (31 min; 15 °C ✓ +30 %; −10 °C ✓ +12 %) | pending | Δ +5.37 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | go-around: reference + one aborted landing | plan energy (composed) (Wh) | 192.2 (47 min; 15 °C ✓ +45 %; −10 °C ✓ +26 %) | 201.7 (47 min; 15 °C ✓ +37 %; −10 °C ✓ +18 %) | pending | Δ +4.93 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (15 °C) | range (km) | 72.9 km at 15.4 m/s (trim V_br 15.1) | 68.5 km at 15.6 m/s (trim V_br 15.0) | pending | Δ -6.10 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | max range: cruise at V_br (≥ the controller's floor) to the 20 % reserve (−10 °C cold-soaked) | range (km) | 63.1 | 57.5 | pending | Δ -8.89 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | hover-only: hover to the 20 % reserve (15 °C) | hover endurance (min) | 13.8 | 12.3 | pending | Δ -10.40 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G6 | hover-only: hover to the 20 % reserve (−10 °C cold-soaked) | hover endurance (min) | 13.5 | 12.1 | pending | Δ -10.35 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 0 m (trim) | cruise endurance (min) | 45.5 (hover 1104 W, T/W 1.48) | 34.7 (hover 1211 W, T/W 1.44) | pending | Δ -23.76 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 1000 m (trim) | cruise endurance (min) | 41.7 (hover 1165 W, T/W 1.42) | 31.3 (hover 1278 W, T/W 1.38) | pending | Δ -25.07 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 2000 m (trim) | cruise endurance (min) | 37.0 (hover 1231 W, T/W 1.34) | 27.7 (hover 1351 W, T/W 1.30) | pending | Δ -25.29 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C, 3000 m (trim) | cruise endurance (min) | 32.4 (hover 1304 W, T/W 1.26) | 23.1 (hover 1430 W, T/W 1.22) | pending | Δ -28.88 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 0 m (trim) | cruise endurance (min) | 58.7 (hover 1122 W, T/W 1.65) | 53.7 (hover 1231 W, T/W 1.60) | pending | Δ -8.56 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 1000 m (trim) | cruise endurance (min) | 59.5 (hover 1185 W, T/W 1.55) | 52.3 (hover 1299 W, T/W 1.51) | pending | Δ -12.09 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 2000 m (trim) | cruise endurance (min) | 58.6 (hover 1252 W, T/W 1.46) | 49.3 (hover 1374 W, T/W 1.42) | pending | Δ -15.87 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 0 °C, 3000 m (trim) | cruise endurance (min) | 55.1 (hover 1326 W, T/W 1.36) | 43.3 (hover 1455 W, T/W 1.32) | pending | Δ -21.41 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 15 °C, 0 m (trim) | cruise endurance (min) | 65.3 (hover 1150 W, T/W 1.83) | 60.9 (hover 1261 W, T/W 1.78) | worse | Δ -6.86 %, interval [-11.17 %, -5.14 %]: > 3 % and the interval excludes 0 |
| G7 | 15 °C, 1000 m (trim) | cruise endurance (min) | 66.4 (hover 1214 W, T/W 1.71) | 61.7 (hover 1331 W, T/W 1.66) | pending | Δ -7.09 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 15 °C, 2000 m (trim) | cruise endurance (min) | 66.4 (hover 1283 W, T/W 1.59) | 61.5 (hover 1408 W, T/W 1.55) | pending | Δ -7.31 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 15 °C, 3000 m (trim) | cruise endurance (min) | 65.4 (hover 1359 W, T/W 1.48) | 60.3 (hover 1491 W, T/W 1.43) | pending | Δ -7.77 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 0 m (trim) | cruise endurance (min) | 68.7 (hover 1167 W, T/W 1.91) | 64.1 (hover 1281 W, T/W 1.86) | pending | Δ -6.59 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 1000 m (trim) | cruise endurance (min) | 69.6 (hover 1232 W, T/W 1.78) | 64.9 (hover 1352 W, T/W 1.73) | pending | Δ -6.77 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 2000 m (trim) | cruise endurance (min) | 69.5 (hover 1303 W, T/W 1.65) | 64.7 (hover 1430 W, T/W 1.61) | pending | Δ -6.92 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 25 °C, 3000 m (trim) | cruise endurance (min) | 68.3 (hover 1380 W, T/W 1.52) | 63.3 (hover 1514 W, T/W 1.48) | pending | Δ -7.30 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 0 m (trim) | cruise endurance (min) | 72.3 (hover 1194 W, T/W 1.97) | 67.7 (hover 1309 W, T/W 1.92) | pending | Δ -6.29 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 1000 m (trim) | cruise endurance (min) | 73.0 (hover 1260 W, T/W 1.85) | 68.2 (hover 1382 W, T/W 1.80) | pending | Δ -6.56 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 2000 m (trim) | cruise endurance (min) | 72.6 (hover 1333 W, T/W 1.71) | 67.6 (hover 1462 W, T/W 1.66) | pending | Δ -6.83 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | 40 °C, 3000 m (trim) | cruise endurance (min) | 70.9 (hover 1412 W, T/W 1.57) | 65.7 (hover 1549 W, T/W 1.53) | pending | Δ -7.20 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: worse) |
| G7 | -10 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 2/4 (0 if DOMAIN-only fail) | 2/4 (0 if DOMAIN-only fail) | tie | 50 % vs 50 % (95 % CI [15 %, 85 %] vs [15 %, 85 %], overlap) |
| G7 | 40 °C 0 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 15 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (2 if DOMAIN-only fail) | 4/4 (2 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G7 | 40 °C 2000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (1 if DOMAIN-only fail) | 3/4 (2 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G7 | 40 °C 3000 m, transition-test calm + w90 | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/4 (0 if DOMAIN-only fail) | 3/4 (1 if DOMAIN-only fail) | tie | 75 % vs 75 % (95 % CI [30 %, 95 %] vs [30 %, 95 %], overlap) |
| G8 | 0 m/s, calm × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 3/3 | 3/3 | tie | 100 % vs 100 % (95 % CI [44 %, 100 %] vs [44 %, 100 %], overlap) |
| G8 | 3 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (9 if DOMAIN-only fail) | 15/15 (6 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (1 if DOMAIN-only fail) | 15/15 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 6.5 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (0 if DOMAIN-only fail) | 15/15 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [80 %, 100 %] vs [80 %, 100 %], overlap) |
| G8 | 8 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 15/15 (3 if DOMAIN-only fail) | 14/15 (3 if DOMAIN-only fail) | tie | 100 % vs 93 % (95 % CI [80 %, 100 %] vs [70 %, 99 %], overlap) |
| G8 | 10 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 12/15 (5 if DOMAIN-only fail) | 13/15 (7 if DOMAIN-only fail) | tie | 87 % vs 80 % (95 % CI [62 %, 96 %] vs [55 %, 93 %], overlap) |
| G8 | 12 m/s, 5 directions × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 9/15 (7 if DOMAIN-only fail) | 7/15 (6 if DOMAIN-only fail) | tie | 60 % vs 47 % (95 % CI [36 %, 80 %] vs [25 %, 70 %], overlap) |
| G8 | wind envelope (≥ 2/3 pass from every direction) | max mean wind (m/s) | 8 (0 if DOMAIN-only fail) | 10 (0 if DOMAIN-only fail) | tie | 10 vs 8 m/s (1 grid step) |
| G8 | 6.5 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.30 [0.08–0.71] (15 DOMAIN-flagged) | 0.27 [0.07–0.52] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (collective-shaft, ref) (0.27 vs 0.30 (9 % better; spreads [0.07, 0.52] vs [0.08, 0.71] overlap)); as failures → n/a (no samples) |
| G8 | 10 m/s: worst transition altitude loss (per run) | transition altitude loss (m) | 0.27 [0.00–0.55] (8 DOMAIN-flagged) | 0.38 [0.05–0.97] (6 DOMAIN-flagged) | tie | 0.27 vs 0.38 (29 % better; spreads [0.00, 0.55] vs [0.05, 0.97] overlap) |
| G8 | 6.5 m/s: worst touchdown speed | touchdown speed (m/s) | 0.62 [0.46–0.93] (15 DOMAIN-flagged) | 0.60 [0.45–0.77] (15 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (collective-shaft, ref) (0.60 vs 0.62 (3 % better; spreads [0.45, 0.77] vs [0.46, 0.93] overlap)); as failures → n/a (no samples) |
| G8 | 6.5 m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets) | transition-test energy (Wh) | 22.6 (15/15) [— w/o DOMAIN-flagged] | 23.1 (15/15) [— w/o DOMAIN-flagged] | pending | Δ +2.34 %, interval no interval: no paired uncertainty interval yet (tier if it excludes 0: small worse) |
| G9 | max wind for < 2 m controller hold, gust 0 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 3.5 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | max wind for < 2 m controller hold, gust 6 m/s | max mean wind (m/s) | 6.5 (4 if DOMAIN-only fail) | 6.5 (0 if DOMAIN-only fail) | tie | 6.5 vs 6.5 m/s (0 grid steps) |
| G9 | 6.5 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.38 [0.24–0.66] (3 DOMAIN-flagged) | 0.35 [0.28–0.54] (5 DOMAIN-flagged) | tie | 0.35 vs 0.38 (10 % better; spreads [0.28, 0.54] vs [0.24, 0.66] overlap) |
| G9 | 10 m/s + 3.5 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 13.53 [0.31–61.05] (3 DOMAIN-flagged) | 2.34 [0.41–7.84] (1 DOMAIN-flagged) | tie | 2.34 vs 13.53 (83 % better; spreads [0.41, 7.84] vs [0.31, 61.05] overlap) |
| G9 | 6.5 m/s + 6 m/s gust: controller hold error (crashed runs excluded — see the hold-success row) | controller hold error (max) (m) | 0.51 [0.24–1.09] (3 DOMAIN-flagged) | 0.44 [0.29–0.91] (5 DOMAIN-flagged) | tie | 0.44 vs 0.51 (13 % better; spreads [0.29, 0.91] vs [0.24, 1.09] overlap) |
| G9 | hold < 2 m (controller), all conditions | hold success rate (D-G1) | 81/104 (60 if DOMAIN-only fail) | 81/104 (47 if DOMAIN-only fail) | tie | 78 % vs 78 % (95 % CI [69 %, 85 %] vs [69 %, 85 %], overlap) |
| G10 | turbulence none, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (4 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence none: worst transition altitude loss | transition altitude loss (m) | 0.27 [0.00–0.54] (2 DOMAIN-flagged) | 0.23 [0.09–0.40] (3 DOMAIN-flagged) | tie | 0.23 vs 0.27 (16 % better; spreads [0.09, 0.40] vs [0.00, 0.54] overlap) |
| G10 | turbulence light, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G10 | turbulence light: worst transition altitude loss | transition altitude loss (m) | 0.31 [0.10–0.63] (6 DOMAIN-flagged) | 0.28 [0.11–0.56] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (collective-shaft, ref) (0.28 vs 0.31 (12 % better; spreads [0.11, 0.56] vs [0.10, 0.63] overlap)); as failures → n/a (no samples) |
| G10 | turbulence moderate, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 5/6 (0 if DOMAIN-only fail) | 4/6 (0 if DOMAIN-only fail) | tie | 83 % vs 67 % (95 % CI [44 %, 97 %] vs [30 %, 90 %], overlap) |
| G10 | turbulence moderate: worst transition altitude loss | transition altitude loss (m) | 0.70 [0.27–1.32] (6 DOMAIN-flagged) | 0.79 [0.37–1.49] (6 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (ref, collective-shaft) (0.70 vs 0.79 (12 % better; spreads [0.27, 1.32] vs [0.37, 1.49] overlap)); as failures → n/a (no samples) |
| G10 | turbulence severe, 2 dir × 3 seeds | pass rate (D-G1: mission criteria, no operational-limit violation) | 0/6 | 0/6 | tie | 0 % vs 0 % (95 % CI [0 %, 39 %] vs [0 %, 39 %], overlap) |
| G10 | turbulence severe: worst transition altitude loss | transition altitude loss (m) | 0.73 [0.11–1.77] (6 DOMAIN-flagged) | 0.65 [0.23–1.53] (4 DOMAIN-flagged) | not established | not established (model domain): DOMAIN-only runs as passes → tie (collective-shaft, ref) (0.65 vs 0.73 (11 % better; spreads [0.23, 1.53] vs [0.11, 1.77] overlap)); as failures → collective-shaft (only tilt-2p2@collective-shaft has samples) |
| G11 | plant mass+15% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant thrust−8% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm fwd (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant CG 3 cm aft (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia+20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | plant inertia−20% (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | all plant perturbations pooled | pass rate (D-G1: mission criteria, no operational-limit violation) | 36/36 (18 if DOMAIN-only fail) | 36/36 (18 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [90 %, 100 %] vs [90 %, 100 %], overlap) |
| G11 | sensors ideal (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 4/4 (1 if DOMAIN-only fail) | 4/4 (1 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [51 %, 100 %] vs [51 %, 100 %], overlap) |
| G11 | sensors realistic (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G11 | sensors degraded (calm + w90) | pass rate (D-G1: mission criteria, no operational-limit violation) | 6/6 (3 if DOMAIN-only fail) | 6/6 (3 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |
| G12 | fail hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 1/16 (0 if DOMAIN-only fail) | 0/16 | tie | 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 | fail front: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 4/16 (0 if DOMAIN-only fail) | 0/16 | tie | 25 % vs 0 % (95 % CI [10 %, 49 %] vs [0 %, 19 %], overlap) |
| G12 | fail cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (4 if DOMAIN-only fail) | 0/16 | tie | 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G12 | fail back: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 5/16 (0 if DOMAIN-only fail) | 0/16 | tie | 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G12 | degrade 50% hover: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 15/16 (8 if DOMAIN-only fail) | 14/16 (6 if DOMAIN-only fail) | tie | 94 % vs 88 % (95 % CI [72 %, 99 %] vs [64 %, 97 %], overlap) |
| G12 | degrade 50% cruise: every rotor × 2 env × 2 seeds | safe-landing rate (D-G1) | 16/16 (8 if DOMAIN-only fail) | 15/16 (7 if DOMAIN-only fail) | tie | 100 % vs 94 % (95 % CI [81 %, 100 %] vs [72 %, 99 %], overlap) |
| G12 | motor failure, all phases pooled | safe-landing rate (D-G1) | 15/64 (4 if DOMAIN-only fail) | 0/64 | not established | not established (model domain): DOMAIN-only runs as passes → ref (23 % vs 0 % (95 % CI [15 %, 35 %] vs [0 %, 6 %], disjoint)); as failures → tie (ref, collective-shaft) (6 % vs 0 % (95 % CI [2 %, 15 %] vs [0 %, 6 %], overlap)) |
| G14 | all placement G14 cases pooled | safe-landing rate (D-G1) | 44/45 (4 if DOMAIN-only fail) | 37/45 (3 if DOMAIN-only fail) | tie | 98 % vs 82 % (95 % CI [88 %, 100 %] vs [69 %, 91 %], overlap) |
| G14 | surface cases | safe-landing rate (D-G1) | 26/27 (3 if DOMAIN-only fail) | 25/27 (1 if DOMAIN-only fail) | tie | 96 % vs 93 % (95 % CI [82 %, 99 %] vs [77 %, 98 %], overlap) |
| G14 | tilt-jam cases | safe-landing rate (D-G1) | 12/12 (1 if DOMAIN-only fail) | 6/12 (2 if DOMAIN-only fail) | not established | not established (model domain): DOMAIN-only runs as passes → ref (100 % vs 50 % (95 % CI [76 %, 100 %] vs [25 %, 75 %], disjoint)); as failures → tie (collective-shaft, ref) (17 % vs 8 % (95 % CI [5 %, 45 %] vs [1 %, 35 %], overlap)) |
| G14 | tilt-slow cases | safe-landing rate (D-G1) | 6/6 (0 if DOMAIN-only fail) | 6/6 (0 if DOMAIN-only fail) | tie | 100 % vs 100 % (95 % CI [61 %, 100 %] vs [61 %, 100 %], overlap) |

