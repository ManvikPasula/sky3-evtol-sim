# Placement campaign — tilt-2p2 motor placement (placement-1-0ae9802759b9-10d0fb22)

Designs: ref, wingtip-tilt, wide-booms, long-front-arm, short-pods, underslung-lift, canted-lift, low-boom, swap-pusher, tailboom-bars, collective-shaft (reference ref). Seeds: CRN 0/5/9 (G8 0/5/9, G9 0/5, G7 / G12 0/5). Cuts: none.

Rules (PLAN §4.4): energy class tie if |Δ| < 1 % or the 90 % paired interval includes 0; small 1–3 %; better / worse > 3 %; inconclusive when the flown and the uncertainty-nominal Δ disagree in sign or by > 1 pt; rates: disjoint 95 % Wilson intervals; continuous: > 25 % and disjoint spreads; envelopes: decideEnvelope. No aggregate winner.

Records (5849 unique runs): 5806 (5380 flown, 426 trim) carried over to placement-1-0ae9802759b9-10d0fb22 (5806 from placement-1-9808d15b1863-10d0fb22; PLAN D5 item 1, D6 item 1: swirl-off records, which the fixed code reproduces bit for bit — results/swirl-fix.md), 43 (32 flown, 11 trim) E10 swirl-on runs re-flown under this tag (never carried), 0 (0 flown, 0 trim) other runs newly flown under this tag. No swirl-on run is carried. Carried lines in results.jsonl keep their provenance (carriedFromTag, carriedFromKey, carriedBy) and the wall time of the run that produced them.

## Scorecard (primary metrics, each variant vs ref)

| variant | better | small better | tie | small worse | worse | inconclusive | pending | not established | n/a | flags | governing MoS | rubric |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| wingtip-tilt | 0 | 0 | 5 | 1 | 3 | 0 | 0 | 0 | 0 | requirement(s) move to fail: SKY3-009a — disqualifying unless fixed | -0.60 | 32 |
| wide-booms | 0 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 | — | -0.37 | 42 |
| long-front-arm | 0 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 | — | -0.26 | 48 |
| short-pods | 1 | 0 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | — | -0.06 | 52 |
| underslung-lift | 0 | 1 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | — | -0.16 | 48 |
| canted-lift | 0 | 0 | 8 | 1 | 0 | 0 | 0 | 0 | 0 | — | -0.16 | 47 |
| low-boom | 0 | 0 | 5 | 4 | 0 | 0 | 0 | 0 | 0 | — | -0.20 | 47 |
| swap-pusher | 1 | 0 | 7 | 0 | 0 | 0 | 0 | 1 | 0 | — | -0.07 | 51 |
| tailboom-bars | 0 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 | — | -0.16 | 51 |
| collective-shaft | 0 | 0 | 5 | 0 | 4 | 0 | 0 | 0 | 0 | requirement(s) move to fail: SKY3-009a — disqualifying unless fixed | -0.16 | 38 |

## Structures and manufacturability (E11, PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27); source docs/placement-study/structures.json)

| design | governing MoS (as built) | governing member / load case | rubric (of 100; ref 50 by construction) | structural flags |
|---|---|---|---|---|
| ref | -0.157 | boom-R (front) (LC5b: hand load at tilt-R mount) | 50.0 | 2 member(s) MoS < 0 as built |
| wingtip-tilt | -0.602 | wing shear web y=1.25 (LC5b: hand load at tilt-R mount) | 32.3 | 4 member(s) MoS < 0 as built; 2 whirl flutter; 3 deflection |
| wide-booms | -0.368 | wing shear web y=0.55 (LC5b: hand load at tilt-R mount) | 41.8 | 3 member(s) MoS < 0 as built |
| long-front-arm | -0.261 | boom-R (front) (LC5b: hand load at tilt-R mount) | 48.3 | 3 member(s) MoS < 0 as built |
| short-pods | -0.062 | wing spar cap y=0.45 (LC2: manoeuvre / gust n = 4.93) | 51.6 | 3 member(s) MoS < 0 as built (2 within 2 %) |
| underslung-lift | -0.157 | boom-R (front) (LC5b: hand load at tilt-R mount) | 48.1 | 3 member(s) MoS < 0 as built (1 within 2 %) |
| canted-lift | -0.157 | boom-R (front) (LC5b: hand load at tilt-R mount) | 46.9 | 3 member(s) MoS < 0 as built (1 within 2 %) |
| low-boom | -0.204 | boom-R (front) (LC5b: hand load at tilt-R mount) | 46.6 | 3 member(s) MoS < 0 as built (1 within 2 %) |
| swap-pusher | -0.066 | wing spar cap y=0.00 (LC2: manoeuvre / gust n = 4.69) | 51.2 | 1 member(s) MoS < 0 as built |
| tailboom-bars | -0.157 | boom-R (front) (LC5b: hand load at tilt-R mount) | 50.9 | 3 member(s) MoS < 0 as built; 1 resonance |
| collective-shaft | -0.157 | boom-R (front) (LC5b: hand load at tilt-R mount) | 38.3 | 3 member(s) MoS < 0 as built (1 within 2 %); 2 whirl flutter |

## Primary metrics

| metric | wingtip-tilt | wide-booms | long-front-arm | short-pods | underslung-lift | canted-lift | low-boom | swap-pusher | tailboom-bars | collective-shaft |
|---|---|---|---|---|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | worse +3.37 % | tie +0.16 % | tie +0.31 % | tie +0.73 % | tie -0.08 % | tie +0.16 % | small worse +1.76 % | tie -2.00 % | tie -0.00 % | worse +4.91 % |
| Endurance 15 °C (SKY3-001, trim) | worse -4.94 % | tie -0.29 % | tie -0.43 % | tie +0.01 % | tie +0.25 % | tie -0.33 % | small worse -2.24 % | tie +3.16 % | tie +0.12 % | worse -6.86 % |
| Cruise Wh/km at the design speed (G5, flown) | small worse +2.92 % | tie +0.11 % | tie +0.29 % | tie +1.45 % | tie +0.03 % | tie -0.00 % | small worse +1.69 % | tie -1.83 % | tie +0.10 % | worse +4.30 % |
| Hover power, steady (trim) | worse +7.39 % | tie +0.69 % | tie +0.47 % | better -5.27 % | small better -1.02 % | small worse +1.13 % | small worse +1.87 % | better -4.12 % | tie -0.76 % | worse +9.70 % |
| G8 wind envelope (transition mission) | tie 8 vs 8 | tie 10 vs 8 | tie 10 vs 8 | tie 8 vs 8 | tie 8 vs 8 | tie 8 vs 8 | tie 8 vs 8 | tie 10 vs 8 | tie 8 vs 8 | tie 10 vs 8 |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | tie 8 vs 6.5 | tie 6.5 vs 6.5 | tie 6.5 vs 6.5 | tie 6.5 vs 6.5 | tie 6.5 vs 6.5 | tie 8 vs 6.5 | tie 6.5 vs 6.5 | tie 8 vs 6.5 | tie 6.5 vs 6.5 | tie 6.5 vs 6.5 |
| G12 safe rate, motor failure in hover | tie 0 vs 6 % | tie 0 vs 6 % | tie 38 vs 6 % | tie 0 vs 6 % | tie 6 vs 6 % | tie 0 vs 6 % | tie 13 vs 6 % | tie 0 vs 6 % | tie 13 vs 6 % | tie 0 vs 6 % |
| G12 safe rate, motor failure in cruise | tie 38 vs 31 % | tie 38 vs 31 % | tie 17 vs 31 % | tie 0 vs 31 % | tie 31 vs 31 % | tie 0 vs 31 % | tie 44 vs 31 % | tie 13 vs 31 % | tie 19 vs 31 % | tie 0 vs 31 % |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | tie 84 vs 98 % | tie 91 vs 98 % | tie 93 vs 98 % | tie 100 vs 98 % | tie 98 vs 98 % | tie 98 vs 98 % | tie 100 vs 98 % | not established 76 vs 98 % | tie 98 vs 98 % | tie 82 vs 98 % |

### wingtip-tilt vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 194.8 | +3.37 % | worse | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +3.37 %, interval [+0.74 %, +9.51 %], nominal +3.41 %: > 3 % and the interval excludes 0 |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 62.1 | -4.94 % | worse | trim; Δ -4.94 %, interval [-11.62 %, -2.02 %], nominal -4.94 %: > 3 % and the interval excludes 0 |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.741 | +2.92 % | small worse | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.106…0.107 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +2.92 %, interval [+0.05 %, +9.51 %], nominal +2.92 %: 1–3 % and the interval excludes 0 |
| Hover power, steady (trim) | 1149.7 | 1234.6 | +7.39 % | worse | trim; Δ +7.39 %, interval [+5.98 %, +10.17 %], nominal +7.39 %: > 3 % and the interval excludes 0 |
| G8 wind envelope (transition mission) | 8.0 | 8.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 8 vs 8 m/s (0 grid steps) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 8.0 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 8 vs 6.5 m/s (1 grid step) |
| G12 safe rate, motor failure in hover | 6 % | 0 % | — | tie | flown; 0/16 vs 1/16: 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 38 % | — | tie | flown; 6/16 vs 5/16: 38 % vs 31 % (95 % CI [18 %, 61 %] vs [14 %, 56 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 84 % | — | tie | flown; 38/45 vs 44/45: 98 % vs 84 % (95 % CI [88 %, 100 %] vs [71 %, 92 %], overlap); tilt exposure 1.00 vs 0.00 (N_tilt 2 vs 2; worse) |

**Disqualifying unless fixed:** SKY3-009a move to fail.

### wide-booms vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 188.7 | +0.16 % | tie | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.16 %, interval [+0.04 %, +0.27 %], nominal +0.16 %: \|Δ\| < 1 % (floor) |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 65.2 | -0.29 % | tie | trim; Δ -0.29 %, interval [-0.46 %, -0.14 %], nominal -0.29 %: \|Δ\| < 1 % (floor) |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.639 | +0.11 % | tie | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.004…0.004 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.11 %, interval [-0.02 %, +0.20 %], nominal +0.10 %: \|Δ\| < 1 % (floor) |
| Hover power, steady (trim) | 1149.7 | 1157.6 | +0.69 % | tie | trim; Δ +0.69 %, interval [+0.48 %, +0.90 %], nominal +0.69 %: \|Δ\| < 1 % (floor) |
| G8 wind envelope (transition mission) | 8.0 | 10.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 10 vs 8 m/s (1 grid step) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 6.5 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 6.5 vs 6.5 m/s (0 grid steps) |
| G12 safe rate, motor failure in hover | 6 % | 0 % | — | tie | flown; 0/16 vs 1/16: 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 38 % | — | tie | flown; 6/16 vs 5/16: 38 % vs 31 % (95 % CI [18 %, 61 %] vs [14 %, 56 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 91 % | — | tie | flown; 41/45 vs 44/45: 98 % vs 91 % (95 % CI [88 %, 100 %] vs [79 %, 96 %], overlap); tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2; tie) |

### long-front-arm vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 189.0 | +0.31 % | tie | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.31 %, interval [+0.18 %, +0.43 %], nominal +0.31 %: \|Δ\| < 1 % (floor) |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 65.1 | -0.43 % | tie | trim; Δ -0.43 %, interval [-0.63 %, -0.24 %], nominal -0.43 %: \|Δ\| < 1 % (floor) |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.646 | +0.29 % | tie | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.010…0.011 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.29 %, interval [+0.16 %, +0.41 %], nominal +0.28 %: \|Δ\| < 1 % (floor) |
| Hover power, steady (trim) | 1149.7 | 1155.0 | +0.47 % | tie | trim; Δ +0.47 %, interval [+0.05 %, +0.88 %], nominal +0.47 %: \|Δ\| < 1 % (floor) |
| G8 wind envelope (transition mission) | 8.0 | 10.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 10 vs 8 m/s (1 grid step) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 6.5 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 6.5 vs 6.5 m/s (0 grid steps) |
| G12 safe rate, motor failure in hover | 6 % | 38 % | — | tie | flown; 6/16 vs 1/16: 38 % vs 6 % (95 % CI [18 %, 61 %] vs [1 %, 28 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 17 % | — | tie | flown; 2/12 vs 5/16: 31 % vs 17 % (95 % CI [14 %, 56 %] vs [5 %, 45 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 93 % | — | tie | flown; 42/45 vs 44/45: 98 % vs 93 % (95 % CI [88 %, 100 %] vs [82 %, 98 %], overlap); tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2; tie) |

### short-pods vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 189.8 | +0.73 % | tie | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.73 %, interval [-5.26 %, +6.39 %], nominal +0.73 %: \|Δ\| < 1 % (floor) |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 65.3 | +0.01 % | tie | trim; Δ +0.01 %, interval [-6.24 %, +7.37 %], nominal +0.01 %: \|Δ\| < 1 % (floor) |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.688 | +1.45 % | tie | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.052…0.053 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +1.45 %, interval [-5.34 %, +7.98 %], nominal +1.48 %: interval includes 0 |
| Hover power, steady (trim) | 1149.7 | 1089.1 | -5.27 % | better | trim; Δ -5.27 %, interval [-8.21 %, -2.33 %], nominal -5.27 %: > 3 % and the interval excludes 0 |
| G8 wind envelope (transition mission) | 8.0 | 8.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 8 vs 8 m/s (0 grid steps) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 6.5 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 6.5 vs 6.5 m/s (0 grid steps) |
| G12 safe rate, motor failure in hover | 6 % | 0 % | — | tie | flown; 0/16 vs 1/16: 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 0 % | — | tie | flown; 0/16 vs 5/16: 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 100 % | — | tie | flown; 45/45 vs 44/45: 100 % vs 98 % (95 % CI [92 %, 100 %] vs [88 %, 100 %], overlap); tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2; tie) |

### underslung-lift vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 188.2 | -0.08 % | tie | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ -0.08 %, interval [-0.13 %, -0.01 %], nominal -0.07 %: \|Δ\| < 1 % (floor) |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 65.5 | +0.25 % | tie | trim; Δ +0.25 %, interval [+0.12 %, +0.43 %], nominal +0.25 %: \|Δ\| < 1 % (floor) |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.636 | +0.03 % | tie | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.001…0.001 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.03 %, interval [+0.02 %, +0.06 %], nominal +0.04 %: \|Δ\| < 1 % (floor) |
| Hover power, steady (trim) | 1149.7 | 1138.0 | -1.02 % | small better | trim; Δ -1.02 %, interval [-1.56 %, -0.61 %], nominal -1.02 %: 1–3 % and the interval excludes 0 |
| G8 wind envelope (transition mission) | 8.0 | 8.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 8 vs 8 m/s (0 grid steps) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 6.5 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 6.5 vs 6.5 m/s (0 grid steps) |
| G12 safe rate, motor failure in hover | 6 % | 6 % | — | tie | flown; 1/16 vs 1/16: 6 % vs 6 % (95 % CI [1 %, 28 %] vs [1 %, 28 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 31 % | — | tie | flown; 5/16 vs 5/16: 31 % vs 31 % (95 % CI [14 %, 56 %] vs [14 %, 56 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 98 % | — | tie | flown; 44/45 vs 44/45: 98 % vs 98 % (95 % CI [88 %, 100 %] vs [88 %, 100 %], overlap); tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2; tie) |

### canted-lift vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 188.7 | +0.16 % | tie | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.16 %, interval [+0.10 %, +0.16 %], nominal +0.13 %: \|Δ\| < 1 % (floor) |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 65.1 | -0.33 % | tie | trim; Δ -0.33 %, interval [-0.45 %, -0.25 %], nominal -0.33 %: \|Δ\| < 1 % (floor) |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.635 | -0.00 % | tie | flown (G5 17 m/s, 3 paired seeds; spread of Δ -0.000…0.000 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ -0.00 %, interval [+0.00 %, +0.00 %], nominal +0.00 %: \|Δ\| < 1 % (floor); floor exemption (D4 item 2): \|Δ\| and \|nominal Δ\| both < 1 %, literal reading inconclusive |
| Hover power, steady (trim) | 1149.7 | 1162.7 | +1.13 % | small worse | trim; Δ +1.13 %, interval [+0.92 %, +1.37 %], nominal +1.13 %: 1–3 % and the interval excludes 0 |
| G8 wind envelope (transition mission) | 8.0 | 8.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 8 vs 8 m/s (0 grid steps) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 8.0 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 8 vs 6.5 m/s (1 grid step) |
| G12 safe rate, motor failure in hover | 6 % | 0 % | — | tie | flown; 0/16 vs 1/16: 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 0 % | — | tie | flown; 0/16 vs 5/16: 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 98 % | — | tie | flown; 44/45 vs 44/45: 98 % vs 98 % (95 % CI [88 %, 100 %] vs [88 %, 100 %], overlap); tilt exposure 0.17 vs 0.00 (N_tilt 2 vs 2; tie) |

### low-boom vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 191.7 | +1.76 % | small worse | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +1.76 %, interval [+1.12 %, +3.29 %], nominal +1.72 %: 1–3 % and the interval excludes 0 |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 63.9 | -2.24 % | small worse | trim; Δ -2.24 %, interval [-3.93 %, -1.57 %], nominal -2.24 %: 1–3 % and the interval excludes 0 |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.697 | +1.69 % | small worse | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.062…0.062 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +1.69 %, interval [+1.03 %, +3.44 %], nominal +1.70 %: 1–3 % and the interval excludes 0 |
| Hover power, steady (trim) | 1149.7 | 1171.2 | +1.87 % | small worse | trim; Δ +1.87 %, interval [+1.58 %, +2.33 %], nominal +1.87 %: 1–3 % and the interval excludes 0 |
| G8 wind envelope (transition mission) | 8.0 | 8.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 8 vs 8 m/s (0 grid steps) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 6.5 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 6.5 vs 6.5 m/s (0 grid steps) |
| G12 safe rate, motor failure in hover | 6 % | 13 % | — | tie | flown; 2/16 vs 1/16: 13 % vs 6 % (95 % CI [3 %, 36 %] vs [1 %, 28 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 44 % | — | tie | flown; 7/16 vs 5/16: 44 % vs 31 % (95 % CI [23 %, 67 %] vs [14 %, 56 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 100 % | — | tie | flown; 45/45 vs 44/45: 100 % vs 98 % (95 % CI [92 %, 100 %] vs [88 %, 100 %], overlap); tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2; tie) |

### swap-pusher vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 184.6 | -2.00 % | tie | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ -2.00 %, interval [-1.91 %, +1.95 %], nominal -2.14 %: interval includes 0 |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 67.4 | +3.16 % | tie | trim; Δ +3.16 %, interval [-1.56 %, +3.00 %], nominal +3.16 %: interval includes 0 |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.569 | -1.83 % | tie | flown (G5 17 m/s, 3 paired seeds; spread of Δ -0.067…-0.066 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ -1.83 %, interval [-1.55 %, +2.72 %], nominal -1.83 %: interval includes 0 |
| Hover power, steady (trim) | 1149.7 | 1102.3 | -4.12 % | better | trim; Δ -4.12 %, interval [-5.07 %, -2.93 %], nominal -4.12 %: > 3 % and the interval excludes 0 |
| G8 wind envelope (transition mission) | 8.0 | 10.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 10 vs 8 m/s (1 grid step) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 8.0 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 8 vs 6.5 m/s (1 grid step) |
| G12 safe rate, motor failure in hover | 6 % | 0 % | — | tie | flown; 0/16 vs 1/16: 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 13 % | — | tie | flown; 2/16 vs 5/16: 31 % vs 13 % (95 % CI [14 %, 56 %] vs [3 %, 36 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 76 % | — | not established | flown; not established (model domain): 98 % vs 76 % (95 % CI [88 %, 100 %] vs [61 %, 86 %], disjoint) vs 9 % vs 2 % (95 % CI [4 %, 21 %] vs [0 %, 12 %], overlap); tilt exposure 0.67 vs 0.00 (N_tilt 2 vs 2; tie) |

### tailboom-bars vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 188.4 | -0.00 % | tie | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ -0.00 %, interval [-0.11 %, +0.20 %], nominal +0.01 %: \|Δ\| < 1 % (floor); floor exemption (D4 item 2): \|Δ\| and \|nominal Δ\| both < 1 %, literal reading inconclusive |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 65.4 | +0.12 % | tie | trim; Δ +0.12 %, interval [-0.19 %, +0.32 %], nominal +0.12 %: \|Δ\| < 1 % (floor) |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.639 | +0.10 % | tie | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.004…0.004 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +0.10 %, interval [+0.01 %, +0.26 %], nominal +0.10 %: \|Δ\| < 1 % (floor) |
| Hover power, steady (trim) | 1149.7 | 1141.0 | -0.76 % | tie | trim; Δ -0.76 %, interval [-1.29 %, -0.09 %], nominal -0.76 %: \|Δ\| < 1 % (floor) |
| G8 wind envelope (transition mission) | 8.0 | 8.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 8 vs 8 m/s (0 grid steps) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 6.5 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 6.5 vs 6.5 m/s (0 grid steps) |
| G12 safe rate, motor failure in hover | 6 % | 13 % | — | tie | flown; 2/16 vs 1/16: 13 % vs 6 % (95 % CI [3 %, 36 %] vs [1 %, 28 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 19 % | — | tie | flown; 3/16 vs 5/16: 31 % vs 19 % (95 % CI [14 %, 56 %] vs [7 %, 43 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 98 % | — | tie | flown; 44/45 vs 44/45: 98 % vs 98 % (95 % CI [88 %, 100 %] vs [88 %, 100 %], overlap); tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2; tie) |

### collective-shaft vs ref

| metric | ref | variant | Δ | verdict | basis |
|---|---|---|---|---|---|
| Reference-mission energy (G6, flown 45-min plan, 15 °C) | 188.4 | 197.6 | +4.91 % | worse | flown (G6 reference plan, seed 0; 2 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +4.91 %, interval [+3.58 %, +8.08 %], nominal +4.90 %: > 3 % and the interval excludes 0 |
| Endurance 15 °C (SKY3-001, trim) | 65.3 | 60.9 | -6.86 % | worse | trim; Δ -6.86 %, interval [-11.17 %, -5.14 %], nominal -6.86 %: > 3 % and the interval excludes 0 |
| Cruise Wh/km at the design speed (G5, flown) | 3.635 | 3.792 | +4.30 % | worse | flown (G5 17 m/s, 3 paired seeds; spread of Δ 0.156…0.157 Wh/km; 6 flights: 0 invalid, 0 limit-violation, 0 model-domain, all in the mean); Δ +4.30 %, interval [+2.96 %, +7.60 %], nominal +4.31 %: > 3 % and the interval excludes 0 |
| Hover power, steady (trim) | 1149.7 | 1261.1 | +9.70 % | worse | trim; Δ +9.70 %, interval [+8.07 %, +14.08 %], nominal +9.70 %: > 3 % and the interval excludes 0 |
| G8 wind envelope (transition mission) | 8.0 | 10.0 | — | tie | flown (0/3/5/6.5/8/10/12 m/s × 5 dir × 3 seeds); 10 vs 8 m/s (1 grid step) |
| G9 hover-hold limiting wind (< 2 m controller hold, 3.5 m/s gust; SKY3-009b) | 6.5 | 6.5 | — | tie | flown (0/4/6.5/8/10/12 m/s × 3 dir × 2 seeds); 6.5 vs 6.5 m/s (0 grid steps) |
| G12 safe rate, motor failure in hover | 6 % | 0 % | — | tie | flown; 0/16 vs 1/16: 6 % vs 0 % (95 % CI [1 %, 28 %] vs [0 %, 19 %], overlap) |
| G12 safe rate, motor failure in cruise | 31 % | 0 % | — | tie | flown; 0/16 vs 5/16: 31 % vs 0 % (95 % CI [14 %, 56 %] vs [0 %, 19 %], overlap) |
| G14 safe rate (all servo-fault cases pooled; rate-weighted tilt exposure must agree) | 98 % | 82 % | — | tie | flown; 37/45 vs 44/45: 98 % vs 82 % (95 % CI [88 %, 100 %] vs [69 %, 91 %], overlap); tilt exposure 0.50 vs 0.00 (N_tilt 1 vs 2; tie) |

**Disqualifying unless fixed:** SKY3-009a move to fail.

## Strike exposure and contact (every flown run; must be 0 in the primary runs)

| design | flown runs (with E4 log) | tilt travel deg | lowest flown tilt deg | strike / contact angle deg (design, E4 extended) | runs beyond the strike angle | time s | runs beyond the contact angle | time s | examples |
|---|---|---|---|---|---|---|---|---|---|
| ref | 473 (473) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| wingtip-tilt | 465 (465) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| wide-booms | 465 (465) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| long-front-arm | 465 (465) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| short-pods | 465 (465) | -14…100 | -14.0 | -14.5 / -17.0 | 0 | 0.00 | 0 | 0.00 | — |
| underslung-lift | 465 (465) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| canted-lift | 465 (465) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| low-boom | 465 (465) | -28…95 | -28.0 | -30.0 / -33.0 | 0 | 0.00 | 0 | 0.00 | — |
| swap-pusher | 465 (465) | -10…100 | -10.0 | -10.5 / -13.5 | 0 | 0.00 | 0 | 0.00 | — |
| tailboom-bars | 465 (465) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| collective-shaft | 465 (465) | -15…100 | -15.0 | -16.0 / -19.0 | 0 | 0.00 | 0 | 0.00 | — |
| ref-asbuilt | 233 (233) | -20…100 | -20.0 | -16.0 / -19.0 | 214 | 1160.92 | 213 | 897.36 | S wind 0 m/s from 0° seed 0: 5.45 s; S wind 0 m/s from 0° seed 5: 5.17 s; S wind 0 m/s from 0° seed 9: 5.61 s; S wind 3 m/s from 0° seed 0: 3.24 s; S wind 3 m/s from 0° seed 5: 3.58 s; S wind 3 m/s from 0° seed 9: 4.11 s; S wind 3 m/s from 45° seed 0: 4.08 s; S wind 3 m/s from 45° seed 5: 4.75 s |

## Sensitivities (reported, not scored)

**Sensitivity ref-asbuilt (tilt.min −20°, unclipped) vs ref (clipped −15°): results, not scored**

| quantity | ref | ref-asbuilt |
|---|---|---|
| G8 envelope m/s (D-G1: a prop strike fails the run) | 8.0 | < 0 |
| G8 envelope m/s (prop-strike limit not counted) | 8.0 | 8.0 |
| G9 hold envelope (gust 3.5) m/s | 6.5 | 0.0 |
| G9 hold envelope (gust 3.5) m/s, prop-strike limit not counted | 6.5 | 8.0 |
| G12 fail hover safe | 1/16 | 0/16 |
| G12 degrade 50% hover safe | 15/16 | 1/16 |
| G6 reference plan Wh (flown) | 188.4 | 188.4 |
| strike-exposure runs (time beyond the 10 mm strike angle) | 0/473 (0.00 s) | 214/233 (1160.92 s) |
| contact runs (time beyond the contact angle) | 0/473 (0.00 s) | 213/233 (897.36 s) |

F7 link sensitivity: the as-built reference flies the updated campaign's tilt range; its strike-exposure and contact counts are RESULTS (in the primary runs they must be 0 by the clip).

**Sensitivity E10 swirl (on for the reference and every tractor design together): cruise power Δ to ref, % (off → on)**

| design | of | own swirl effect on trim cruise W % | trim Δ to ref, swirl off | trim Δ to ref, swirl on | flown G5 Δ to ref by speed (off → on) |
|---|---|---|---|---|---|
| ref | — | -1.83 | 0.00 | 0.00 | 15: 0.00 → 0.00; 17: 0.00 → 0.00; 22: 0.00 → 0.00 |
| wingtip-tilt | — | -3.79 | 2.92 | 0.86 | 15: 6.29 → 3.85; 17: 2.91 → 0.85; 22: 1.96 → 0.87 |
| wide-booms | — | -2.09 | 0.10 | -0.16 | 15: 0.51 → 0.29; 17: 0.11 → -0.16; 22: -0.20 → -0.33 |
| long-front-arm | — | -1.82 | 0.28 | 0.29 | 15: 0.82 → 0.80; 17: 0.29 → 0.28; 22: 0.15 → 0.14 |
| short-pods | — | -1.39 | 1.48 | 1.93 | 15: 0.15 → 0.65; 17: 1.46 → 1.92; 22: 3.33 → 3.83 |
| underslung-lift | — | -1.83 | 0.04 | 0.04 | 15: -0.05 → -0.05; 17: 0.03 → 0.03; 22: 0.03 → 0.03 |
| canted-lift | — | -1.83 | 0.00 | 0.00 | 15: -0.02 → -0.02; 17: -0.00 → -0.00; 22: 0.00 → 0.00 |
| low-boom | — | -1.87 | 1.70 | 1.66 | 15: 2.40 → 2.37; 17: 1.70 → 1.66; 22: 1.73 → 1.69 |
| tailboom-bars | — | -1.83 | 0.10 | 0.10 | 15: 0.10 → 0.08; 17: 0.11 → 0.10; 22: 0.11 → 0.11 |
| collective-shaft | — | -1.93 | 4.31 | 4.20 | 15: 5.92 → 5.88; 17: 4.32 → 4.22; 22: 4.88 → 4.79 |
| outer-wing-tilt | wingtip-tilt | -1.61 | 2.67 | 2.90 | trim only |

Swirl is a model-form sensitivity (aero.slipstreamSwirl, E10), not in the primary runs or the uncertainty study. The pusher design (swap-pusher) is excluded: its rotors sit behind the wing. Cross-check with the Weissinger estimate and the literature in the report.

**Sensitivity pusher-wake loss on swap-pusher (η_p × (1 − L)); flown at L = 6 %**

| L | cruise W (trim) | ref. mission Wh | endurance min | cruise W Δ % |
|---|---|---|---|---|
| 0 % | 218.1 | 184.3 | 67.4 | 0.00 |
| 3 % | 223.2 | 188.2 | 65.8 | 2.35 |
| 6 % | 228.7 | 192.3 | 64.2 | 4.85 |

Flown G5 steady cruise power with the loss vs without (paired seeds, all speeds): 5.10 % (12 pairs). Δ to ref at 17 m/s with the loss: 2.93 % (3 pairs).

**Sensitivity swap-pusher back-tilt: 0° clip (as found, D1-2) vs the primary −10° (rear gear legs moved), transition test**

| environment | quantity | primary −10° | 0° clip | paired Δ (0° − primary) |
|---|---|---|---|---|
| calm | pass (D-G1, mission criteria) | 3/3 | 3/3 | — |
| calm | lowest flown tilt angle deg | -10.0 | 0.0 | — |
| calm | back-transition altitude loss m | 0.46 | 0.18 | -0.27 (3 pairs; -0.34…-0.19) |
| calm | back-transition duration s | 7.09 | 7.77 | 0.68 (3 pairs; 0.60…0.78) |
| calm | back-transition energy Wh | 0.84 | 0.73 | -0.11 (3 pairs; -0.11…-0.10) |
| calm | worst touchdown speed m/s | 0.63 | 0.62 | -0.01 (3 pairs; -0.04…0.01) |
| calm | max attitude deg | 20.19 | 19.73 | -0.46 (3 pairs; -0.54…-0.30) |
| 6.5 m/s tail (180°) | pass (D-G1, mission criteria) | 3/3 | 3/3 | — |
| 6.5 m/s tail (180°) | lowest flown tilt angle deg | -10.0 | 0.0 | — |
| 6.5 m/s tail (180°) | back-transition altitude loss m | 0.32 | 0.25 | -0.07 (3 pairs; -0.18…0.13) |
| 6.5 m/s tail (180°) | back-transition duration s | 10.76 | 11.19 | 0.43 (3 pairs; 0.12…0.67) |
| 6.5 m/s tail (180°) | back-transition energy Wh | 2.67 | 2.34 | -0.33 (3 pairs; -0.53…-0.02) |
| 6.5 m/s tail (180°) | worst touchdown speed m/s | 0.61 | 0.48 | -0.13 (3 pairs; -0.20…-0.02) |
| 6.5 m/s tail (180°) | max attitude deg | 21.43 | 21.95 | 0.52 (3 pairs; -0.64…1.50) |

Lead decision 2026-12-24 on deviation D1-2: the pre-registered −10° is restored by moving the rear gear legs (F8; same mass and drag budget); the 0° clip is flown only here, as a one-off, to quantify what thrust-vector braking in the back transition is worth. Reported, not scored.

**Trim-only sensitivities vs their primary design (Δ % in brackets; the primary's value in brackets for T/W and yaw)**

| design | of | MTOW kg | hover W | cruise W | ref. mission Wh | balanced T/W | hover yaw authority | strike-free tilt deg | transport |
|---|---|---|---|---|---|---|---|---|---|
| outer-wing-tilt | wingtip-tilt | 8.495 | 1223 (-0.98 %) | 228.1 (-0.24 %) | 194.1 (-0.32 %) | 1.634 (1.623) | 2.57 (2.83) | -15…100 | ✓ |
| wide-booms-cs110 | wide-booms | 8.212 | 1164 (0.53 %) | 223.4 (0.46 %) | 189.5 (0.45 %) | 1.691 (1.697) | 1.51 (1.51) | -15…100 | ✓ |
| short-pods-16x10 | short-pods | 8.081 | 1152 (5.78 %) | 221.5 (-1.73 %) | 187.9 (-0.95 %) | 1.566 (1.925) | 1.17 (1.16) | -15…100 | ✓ |
| prop-18x11-x070 | short-pods | 8.154 | 1094 (0.44 %) | 226.2 (0.34 %) | 190.4 (0.34 %) | 1.775 (1.925) | 1.11 (1.16) | -14…100 | ✓ |
| canted-lift-5 | canted-lift | 8.143 | 1153 (-0.86 %) | 222.2 (-0.00 %) | 188.4 (-0.10 %) | 1.705 (1.705) | 0.98 (1.13) | -15…100 | ✓ |
| canted-lift-8 | canted-lift | 8.143 | 1158 (-0.42 %) | 222.2 (-0.00 %) | 188.5 (-0.05 %) | 1.705 (1.705) | 1.07 (1.13) | -15…100 | ✓ |
| canted-lift-12 | canted-lift | 8.143 | 1169 (0.52 %) | 222.2 (0.00 %) | 188.7 (0.06 %) | 1.705 (1.705) | 1.18 (1.13) | -15…100 | ✓ |
| swap-pusher-b | swap-pusher | 8.040 | 1118 (1.40 %) | 218.9 (0.36 %) | 185.2 (0.46 %) | 1.652 (1.760) | 1.36 (1.37) | -10…100 | ✓ |

- wingtip-tilt-fin (WT-5, trim only) has no registry entry in src/vehicle/placements.js: not run.

Per-group detail tables and the pairwise secondary rows: tables.md. Figures: figures/.
