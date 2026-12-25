# Placement verdicts — independent re-derivation of PLAN.md §4.4 (final campaign)

Generated 2026-12-25T19:37:00.716Z by `node scripts/placement-verdicts.js` from `docs/placement-study/campaign/results.jsonl` (5849 lines; 5849 expected run keys, 0 without a result) and `docs/placement-study/campaign/uncertainty.json`. Summary diffed: `docs/placement-study/campaign/summary.json`.

Written from the PLAN text (§4.4, with the lead's rule clarifications PLAN D4 items 1–8, recorded before any final verdict was read), independent of the summary generator's decision functions (rule map in verdicts.json `ruleMap`). Energy rows show the flown (or trim) Δ and the paired 90 % interval of the uncertainty study side by side.

Run membership: every group's own run list (`P_GROUPS[g].expand`) is joined to results.jsonl by run key, so a run shared between groups counts in each of them. results.jsonl lists a shared run once, under the first group that expanded it: G8's calm cells appear under G2 (growth +0 % flown) and its 6.5 m/s 90° nominal cells under G1, so a filter on the line's own group would lose them. The generator does the same since the D4 item 1 fix (expandPlacementByGroup).

verdicts.json carries the `placement-verdicts/1` scorecard document at the top level (schema, ref, partial, title, subtitle, columns, rows, notes) for scripts/placement-figures.js, and the full detail under meta, plan, ruleMap, variants, refStrike, hypotheses, sensitivities, uncertaintyCrossCheck and diff.

## Scorecard (primary metrics, each variant vs ref)

| variant | better | small better | tie | small worse | worse | inconclusive | not established (model domain) | no interval | n/a | flags |
|---|---|---|---|---|---|---|---|---|---|---|
| wingtip-tilt | 0 | 0 | 5 | 1 | 3 | 0 | 0 | 0 | 0 | requirement(s) move to fail: SKY3-009a — disqualifying unless fixed |
| wide-booms | 0 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 | — |
| long-front-arm | 0 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 | — |
| short-pods | 1 | 0 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | — |
| underslung-lift | 0 | 1 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | — |
| canted-lift | 0 | 0 | 8 (7 literal) | 1 | 0 | 0 (1 literal) | 0 | 0 | 0 | — |
| low-boom | 0 | 0 | 5 | 4 | 0 | 0 | 0 | 0 | 0 | — |
| swap-pusher | 1 | 0 | 7 | 0 | 0 | 0 | 1 | 0 | 0 | — |
| tailboom-bars | 0 | 0 | 9 (8 literal) | 0 | 0 | 0 (1 literal) | 0 | 0 | 0 | — |
| collective-shaft | 0 | 0 | 5 | 0 | 4 | 0 | 0 | 0 | 0 | requirement(s) move to fail: SKY3-009a — disqualifying unless fixed |

## Primary metrics: verdict, Δ and the paired 90 % interval

"verdict" applies §4.4 with PLAN D4 (inconclusive before the 1 % floor, except when both |Δ| and |nominal Δ| are below 1 %, a tie: item 2; an interval that excludes 0 on the other side of Δ is inconclusive: item 3). "literal" is the §4.4 text read without those two clarifications; the rows where it differs are listed below the table. Envelope "n/a (incomplete)": a grid wind, direction or result is missing (item 5).

| variant | metric | ref | variant | Δ | 90 % interval | nominal Δ | verdict | literal | basis |
|---|---|---|---|---|---|---|---|---|---|
| wingtip-tilt | mission | 188.4 | 194.8 | +3.37 % | [+0.74 %, +9.51 %] | +3.41 % | worse | worse | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| > 3 % and the interval excludes 0 |
| wingtip-tilt | endurance | 65.3 | 62.1 | -4.94 % | [-11.62 %, -2.02 %] | -4.94 % | worse | worse | trim (P0); \|Δ\| > 3 % and the interval excludes 0 |
| wingtip-tilt | whkm | 3.635 | 3.741 | +2.92 % | [+0.05 %, +9.51 %] | +2.92 % | small worse | small worse | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes 0 |
| wingtip-tilt | hover | 1149.7 | 1234.6 | +7.39 % | [+5.98 %, +10.17 %] | +7.39 % | worse | worse | trim (P0); \|Δ\| > 3 % and the interval excludes 0 |
| wingtip-tilt | g8 | 8 | 8 | — | — | — | tie | — | envelope; 8 vs 8 m/s (0 steps) |
| wingtip-tilt | g9 | 6.5 | 8 | — | — | — | tie | — | envelope; 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| wingtip-tilt | g12h | 1/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| wingtip-tilt | g12c | 5/16 | 6/16 | — | — | — | tie | — | rate; 6/16 vs 5/16: Wilson [18 %, 61 %] vs [14 %, 56 %] overlap |
| wingtip-tilt | g14 | 44/45 | 38/45 | — | — | — | tie | — | rate; tilt exposure 1.00 vs 0.00 (N_tilt 2 vs 2): worse; 38/45 vs 44/45: Wilson [71 %, 92 %] vs [88 %, 100 %] overlap; exposure worse |
| wide-booms | mission | 188.4 | 188.7 | +0.16 % | [+0.04 %, +0.27 %] | +0.16 % | tie | tie | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.16 % < 1 % (floor) |
| wide-booms | endurance | 65.3 | 65.2 | -0.29 % | [-0.46 %, -0.14 %] | -0.29 % | tie | tie | trim (P0); \|Δ\| 0.29 % < 1 % (floor) |
| wide-booms | whkm | 3.635 | 3.639 | +0.11 % | [-0.02 %, +0.20 %] | +0.10 % | tie | tie | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.11 % < 1 % (floor) |
| wide-booms | hover | 1149.7 | 1157.6 | +0.69 % | [+0.48 %, +0.90 %] | +0.69 % | tie | tie | trim (P0); \|Δ\| 0.69 % < 1 % (floor) |
| wide-booms | g8 | 8 | 10 | — | — | — | tie | — | envelope; 10 vs 8 m/s (1 step); pooled at 10 m/s 12/15 vs 12/15 (Wilson overlap) |
| wide-booms | g9 | 6.5 | 6.5 | — | — | — | tie | — | envelope; 6.5 vs 6.5 m/s (0 steps) |
| wide-booms | g12h | 1/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| wide-booms | g12c | 5/16 | 6/16 | — | — | — | tie | — | rate; 6/16 vs 5/16: Wilson [18 %, 61 %] vs [14 %, 56 %] overlap |
| wide-booms | g14 | 44/45 | 41/45 | — | — | — | tie | — | rate; tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2): tie; 41/45 vs 44/45: Wilson [79 %, 96 %] vs [88 %, 100 %] overlap; exposure tie |
| long-front-arm | mission | 188.4 | 189.0 | +0.31 % | [+0.18 %, +0.43 %] | +0.31 % | tie | tie | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.31 % < 1 % (floor) |
| long-front-arm | endurance | 65.3 | 65.1 | -0.43 % | [-0.63 %, -0.24 %] | -0.43 % | tie | tie | trim (P0); \|Δ\| 0.43 % < 1 % (floor) |
| long-front-arm | whkm | 3.635 | 3.646 | +0.29 % | [+0.16 %, +0.41 %] | +0.28 % | tie | tie | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.29 % < 1 % (floor) |
| long-front-arm | hover | 1149.7 | 1155.0 | +0.47 % | [+0.05 %, +0.88 %] | +0.47 % | tie | tie | trim (P0); \|Δ\| 0.47 % < 1 % (floor) |
| long-front-arm | g8 | 8 | 10 | — | — | — | tie | — | envelope; 10 vs 8 m/s (1 step); pooled at 10 m/s 15/15 vs 12/15 (Wilson overlap) |
| long-front-arm | g9 | 6.5 | 6.5 | — | — | — | tie | — | envelope; 6.5 vs 6.5 m/s (0 steps) |
| long-front-arm | g12h | 1/16 | 6/16 | — | — | — | tie | — | rate; 6/16 vs 1/16: Wilson [18 %, 61 %] vs [1 %, 28 %] overlap |
| long-front-arm | g12c | 5/16 | 2/12 | — | — | — | tie | — | rate; 2/12 vs 5/16: Wilson [5 %, 45 %] vs [14 %, 56 %] overlap |
| long-front-arm | g14 | 44/45 | 42/45 | — | — | — | tie | — | rate; tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2): tie; 42/45 vs 44/45: Wilson [82 %, 98 %] vs [88 %, 100 %] overlap; exposure tie |
| short-pods | mission | 188.4 | 189.8 | +0.73 % | [-5.26 %, +6.39 %] | +0.73 % | tie | tie | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.73 % < 1 % (floor) |
| short-pods | endurance | 65.3 | 65.3 | +0.01 % | [-6.24 %, +7.37 %] | +0.01 % | tie | tie | trim (P0); \|Δ\| 0.01 % < 1 % (floor) |
| short-pods | whkm | 3.635 | 3.688 | +1.45 % | [-5.34 %, +7.98 %] | +1.48 % | tie | tie | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); interval [-5.34 %, +7.98 %] includes 0 |
| short-pods | hover | 1149.7 | 1089.1 | -5.27 % | [-8.21 %, -2.33 %] | -5.27 % | better | better | trim (P0); \|Δ\| > 3 % and the interval excludes 0 |
| short-pods | g8 | 8 | 8 | — | — | — | tie | — | envelope; 8 vs 8 m/s (0 steps) |
| short-pods | g9 | 6.5 | 6.5 | — | — | — | tie | — | envelope; 6.5 vs 6.5 m/s (0 steps) |
| short-pods | g12h | 1/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| short-pods | g12c | 5/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| short-pods | g14 | 44/45 | 45/45 | — | — | — | tie | — | rate; tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2): tie; 45/45 vs 44/45: Wilson [92 %, 100 %] vs [88 %, 100 %] overlap; exposure tie |
| underslung-lift | mission | 188.4 | 188.2 | -0.08 % | [-0.13 %, -0.01 %] | -0.07 % | tie | tie | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.08 % < 1 % (floor) |
| underslung-lift | endurance | 65.3 | 65.5 | +0.25 % | [+0.12 %, +0.43 %] | +0.25 % | tie | tie | trim (P0); \|Δ\| 0.25 % < 1 % (floor) |
| underslung-lift | whkm | 3.635 | 3.636 | +0.03 % | [+0.02 %, +0.06 %] | +0.04 % | tie | tie | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.03 % < 1 % (floor) |
| underslung-lift | hover | 1149.7 | 1138.0 | -1.02 % | [-1.56 %, -0.61 %] | -1.02 % | small better | small better | trim (P0); 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes 0 |
| underslung-lift | g8 | 8 | 8 | — | — | — | tie | — | envelope; 8 vs 8 m/s (0 steps) |
| underslung-lift | g9 | 6.5 | 6.5 | — | — | — | tie | — | envelope; 6.5 vs 6.5 m/s (0 steps) |
| underslung-lift | g12h | 1/16 | 1/16 | — | — | — | tie | — | rate; 1/16 vs 1/16: Wilson [1 %, 28 %] vs [1 %, 28 %] overlap |
| underslung-lift | g12c | 5/16 | 5/16 | — | — | — | tie | — | rate; 5/16 vs 5/16: Wilson [14 %, 56 %] vs [14 %, 56 %] overlap |
| underslung-lift | g14 | 44/45 | 44/45 | — | — | — | tie | — | rate; tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2): tie; 44/45 vs 44/45: Wilson [88 %, 100 %] vs [88 %, 100 %] overlap; exposure tie |
| canted-lift | mission | 188.4 | 188.7 | +0.16 % | [+0.10 %, +0.16 %] | +0.13 % | tie | tie | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.16 % < 1 % (floor) |
| canted-lift | endurance | 65.3 | 65.1 | -0.33 % | [-0.45 %, -0.25 %] | -0.33 % | tie | tie | trim (P0); \|Δ\| 0.33 % < 1 % (floor) |
| canted-lift | whkm | 3.635 | 3.635 | -0.00 % | [+0.00 %, +0.00 %] | +0.00 % | tie | inconclusive | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.00 % < 1 % (floor); floor exemption (D4 item 2): \|Δ\| and \|nominal Δ\| +0.00 % both < 1 %, literal reading inconclusive |
| canted-lift | hover | 1149.7 | 1162.7 | +1.13 % | [+0.92 %, +1.37 %] | +1.13 % | small worse | small worse | trim (P0); 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes 0 |
| canted-lift | g8 | 8 | 8 | — | — | — | tie | — | envelope; 8 vs 8 m/s (0 steps) |
| canted-lift | g9 | 6.5 | 8 | — | — | — | tie | — | envelope; 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| canted-lift | g12h | 1/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| canted-lift | g12c | 5/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| canted-lift | g14 | 44/45 | 44/45 | — | — | — | tie | — | rate; tilt exposure 0.17 vs 0.00 (N_tilt 2 vs 2): tie; 44/45 vs 44/45: Wilson [88 %, 100 %] vs [88 %, 100 %] overlap; exposure tie |
| low-boom | mission | 188.4 | 191.7 | +1.76 % | [+1.12 %, +3.29 %] | +1.72 % | small worse | small worse | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes 0 |
| low-boom | endurance | 65.3 | 63.9 | -2.24 % | [-3.93 %, -1.57 %] | -2.24 % | small worse | small worse | trim (P0); 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes 0 |
| low-boom | whkm | 3.635 | 3.697 | +1.69 % | [+1.03 %, +3.44 %] | +1.70 % | small worse | small worse | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes 0 |
| low-boom | hover | 1149.7 | 1171.2 | +1.87 % | [+1.58 %, +2.33 %] | +1.87 % | small worse | small worse | trim (P0); 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes 0 |
| low-boom | g8 | 8 | 8 | — | — | — | tie | — | envelope; 8 vs 8 m/s (0 steps) |
| low-boom | g9 | 6.5 | 6.5 | — | — | — | tie | — | envelope; 6.5 vs 6.5 m/s (0 steps) |
| low-boom | g12h | 1/16 | 2/16 | — | — | — | tie | — | rate; 2/16 vs 1/16: Wilson [3 %, 36 %] vs [1 %, 28 %] overlap |
| low-boom | g12c | 5/16 | 7/16 | — | — | — | tie | — | rate; 7/16 vs 5/16: Wilson [23 %, 67 %] vs [14 %, 56 %] overlap |
| low-boom | g14 | 44/45 | 45/45 | — | — | — | tie | — | rate; tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2): tie; 45/45 vs 44/45: Wilson [92 %, 100 %] vs [88 %, 100 %] overlap; exposure tie |
| swap-pusher | mission | 188.4 | 184.6 | -2.00 % | [-1.91 %, +1.95 %] | -2.14 % | tie | tie | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); interval [-1.91 %, +1.95 %] includes 0 |
| swap-pusher | endurance | 65.3 | 67.4 | +3.16 % | [-1.56 %, +3.00 %] | +3.16 % | tie | tie | trim (P0); interval [-1.56 %, +3.00 %] includes 0 |
| swap-pusher | whkm | 3.635 | 3.569 | -1.83 % | [-1.55 %, +2.72 %] | -1.83 % | tie | tie | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); interval [-1.55 %, +2.72 %] includes 0 |
| swap-pusher | hover | 1149.7 | 1102.3 | -4.12 % | [-5.07 %, -2.93 %] | -4.12 % | better | better | trim (P0); \|Δ\| > 3 % and the interval excludes 0 |
| swap-pusher | g8 | 8 | 10 | — | — | — | tie | — | envelope; 10 vs 8 m/s (1 step); pooled at 10 m/s 12/15 vs 12/15 (Wilson overlap) |
| swap-pusher | g9 | 6.5 | 8 | — | — | — | tie | — | envelope; 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| swap-pusher | g12h | 1/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| swap-pusher | g12c | 5/16 | 2/16 | — | — | — | tie | — | rate; 2/16 vs 5/16: Wilson [3 %, 36 %] vs [14 %, 56 %] overlap |
| swap-pusher | g14 | 44/45 | 34/45 | — | — | — | not established (model domain) | — | rate; tilt exposure 0.67 vs 0.00 (N_tilt 2 vs 2): tie; 34/45 vs 44/45: Wilson [61 %, 86 %] vs [88 %, 100 %] disjoint; DOMAIN-only runs as failures → tie |
| tailboom-bars | mission | 188.4 | 188.4 | -0.00 % | [-0.11 %, +0.20 %] | +0.01 % | tie | inconclusive | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.00 % < 1 % (floor); floor exemption (D4 item 2): \|Δ\| and \|nominal Δ\| +0.01 % both < 1 %, literal reading inconclusive |
| tailboom-bars | endurance | 65.3 | 65.4 | +0.12 % | [-0.19 %, +0.32 %] | +0.12 % | tie | tie | trim (P0); \|Δ\| 0.12 % < 1 % (floor) |
| tailboom-bars | whkm | 3.635 | 3.639 | +0.10 % | [+0.01 %, +0.26 %] | +0.10 % | tie | tie | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| 0.10 % < 1 % (floor) |
| tailboom-bars | hover | 1149.7 | 1141.0 | -0.76 % | [-1.29 %, -0.09 %] | -0.76 % | tie | tie | trim (P0); \|Δ\| 0.76 % < 1 % (floor) |
| tailboom-bars | g8 | 8 | 8 | — | — | — | tie | — | envelope; 8 vs 8 m/s (0 steps) |
| tailboom-bars | g9 | 6.5 | 6.5 | — | — | — | tie | — | envelope; 6.5 vs 6.5 m/s (0 steps) |
| tailboom-bars | g12h | 1/16 | 2/16 | — | — | — | tie | — | rate; 2/16 vs 1/16: Wilson [3 %, 36 %] vs [1 %, 28 %] overlap |
| tailboom-bars | g12c | 5/16 | 3/16 | — | — | — | tie | — | rate; 3/16 vs 5/16: Wilson [7 %, 43 %] vs [14 %, 56 %] overlap |
| tailboom-bars | g14 | 44/45 | 44/45 | — | — | — | tie | — | rate; tilt exposure 0.00 vs 0.00 (N_tilt 2 vs 2): tie; 44/45 vs 44/45: Wilson [88 %, 100 %] vs [88 %, 100 %] overlap; exposure tie |
| collective-shaft | mission | 188.4 | 197.6 | +4.91 % | [+3.58 %, +8.08 %] | +4.90 % | worse | worse | flown (G6 reference plan, seed 0); 2 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| > 3 % and the interval excludes 0 |
| collective-shaft | endurance | 65.3 | 60.9 | -6.86 % | [-11.17 %, -5.14 %] | -6.86 % | worse | worse | trim (P0); \|Δ\| > 3 % and the interval excludes 0 |
| collective-shaft | whkm | 3.635 | 3.792 | +4.30 % | [+2.96 %, +7.60 %] | +4.31 % | worse | worse | flown (G5 17 m/s, 3 paired seeds); 6 flights: 0 invalid, 0 limit-violation, 0 model-domain (all in the mean, D4 item 7); \|Δ\| > 3 % and the interval excludes 0 |
| collective-shaft | hover | 1149.7 | 1261.1 | +9.70 % | [+8.07 %, +14.08 %] | +9.70 % | worse | worse | trim (P0); \|Δ\| > 3 % and the interval excludes 0 |
| collective-shaft | g8 | 8 | 10 | — | — | — | tie | — | envelope; 10 vs 8 m/s (1 step); pooled at 10 m/s 13/15 vs 12/15 (Wilson overlap) |
| collective-shaft | g9 | 6.5 | 6.5 | — | — | — | tie | — | envelope; 6.5 vs 6.5 m/s (0 steps) |
| collective-shaft | g12h | 1/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| collective-shaft | g12c | 5/16 | 0/16 | — | — | — | tie | — | rate; 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| collective-shaft | g14 | 44/45 | 37/45 | — | — | — | tie | — | rate; tilt exposure 0.50 vs 0.00 (N_tilt 1 vs 2): tie; 37/45 vs 44/45: Wilson [69 %, 91 %] vs [88 %, 100 %] overlap; exposure tie |

**Rows where a D4 energy clarification applies (item 2 floor exemption, item 3 opposite-side interval), with the literal §4.4 reading.**

| variant | row | Δ | nominal Δ | 90 % interval | D4 item | verdict (D4) | literal §4.4 |
|---|---|---|---|---|---|---|---|
| canted-lift | whkm | -0.0024 % | +0.0022 % | [+0.00 %, +0.00 %] | item 2: floor exemption | tie | inconclusive |
| tailboom-bars | mission | -0.0024 % | +0.0059 % | [-0.11 %, +0.20 %] | item 2: floor exemption | tie | inconclusive |

## Requirements and strike exposure

| variant | requirement status | new fails | warns | flown primary runs | strike-exposure runs | contact runs | lowest flown tilt ° |
|---|---|---|---|---|---|---|---|
| wingtip-tilt | disqualifying unless fixed | SKY3-009a | SKY3-008 | 465 | 0 | 0 | -15.0 |
| wide-booms | no requirement moves to fail | — | SKY3-008, SKY3-009a | 465 | 0 | 0 | -15.0 |
| long-front-arm | no requirement moves to fail | — | SKY3-008, SKY3-009a | 465 | 0 | 0 | -15.0 |
| short-pods | no requirement moves to fail | — | SKY3-008 | 465 | 0 | 0 | -14.0 |
| underslung-lift | no requirement moves to fail | — | SKY3-008, SKY3-009a | 465 | 0 | 0 | -15.0 |
| canted-lift | no requirement moves to fail | — | SKY3-008, SKY3-009a | 465 | 0 | 0 | -15.0 |
| low-boom | no requirement moves to fail | — | SKY3-008, SKY3-009a | 465 | 0 | 0 | -28.0 |
| swap-pusher | no requirement moves to fail | — | SKY3-008, SKY3-009a | 465 | 0 | 0 | -10.0 |
| tailboom-bars | no requirement moves to fail | — | SKY3-008, SKY3-009a | 465 | 0 | 0 | -15.0 |
| collective-shaft | disqualifying unless fixed | SKY3-009a | SKY3-008 | 465 | 0 | 0 | -15.0 |

Reference: 473 flown primary runs, 0 strike-exposure runs, 0 contact runs (must be 0, F7).

## Secondary rows (pass rates, envelopes, continuous)

### wingtip-tilt

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 1/4 | 2/4 | tie | 1/4 vs 2/4: Wilson [5 %, 70 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 12/15 | 12/15 | tie | 12/15 vs 12/15: Wilson [55 %, 93 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 8/15 | 9/15 | tie | 8/15 vs 9/15: Wilson [30 %, 75 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 8 | 8 | tie | 8 vs 8 m/s (0 steps) |
| G8 | 6.5 m/s alt loss | continuous | 0.212 | 0.301 | not established (model domain) | 0.212 vs 0.301 (30 % better; spreads [0.026, 0.511] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.270 | 0.268 | tie | 0.270 vs 0.268 (0 % worse; spreads [0.000, 0.749] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.606 | 0.624 | not established (model domain) | 0.606 vs 0.624 (3 % better; spreads [0.402, 0.800] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.296 | 0.319 | tie | 0.296 vs 0.319 (7 % better; spreads [0.201, 0.461] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.480 | 7.604 | tie | 7.480 vs 7.604 (2 % better; spreads [7.260, 7.728] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.198 | 0.259 | not established (model domain) | 0.198 vs 0.259 (23 % better; spreads [0.005, 0.511] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.838 | 6.835 | not established (model domain) | 6.838 vs 6.835 (0 % worse; spreads [2.936, 11.384] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.301 | 0.384 | tie | 0.301 vs 0.384 (21 % better; spreads [0.252, 0.409] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 31.548 | 13.527 | tie | 31.548 vs 13.527 (57 % worse; spreads [0.318, 94.458] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.505 | 0.508 | tie | 0.505 vs 0.508 (0 % better; spreads [0.252, 1.421] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 81/104 | 81/104 | tie | 81/104 vs 81/104: Wilson [69 %, 85 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.109 | 0.274 | tie | 0.109 vs 0.274 (60 % better; spreads [0.000, 0.398] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.277 | 0.313 | not established (model domain) | 0.277 vs 0.313 (11 % better; spreads [0.154, 0.511] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.792 | 0.697 | not established (model domain) | 0.792 vs 0.697 (12 % worse; spreads [0.273, 2.204] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.453 | 0.730 | not established (model domain) | 0.453 vs 0.730 (38 % better; spreads [0.162, 1.153] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 35/36 | 36/36 | tie | 35/36 vs 36/36: Wilson [86 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 0/16 | 1/16 | tie | 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 6/16 | 4/16 | tie | 6/16 vs 4/16: Wilson [18 %, 61 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 6/16 | 5/16 | tie | 6/16 vs 5/16: Wilson [18 %, 61 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 7/16 | 5/16 | tie | 7/16 vs 5/16: Wilson [23 %, 67 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 16/16 | 15/16 | tie | 16/16 vs 15/16: Wilson [81 %, 100 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 16/16 | 16/16 | tie | 16/16 vs 16/16: Wilson [81 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 19/64 | 15/64 | tie | 19/64 vs 15/64: Wilson [20 %, 42 %] vs [15 %, 35 %] overlap |
| G14 | servo faults pooled | rate | 38/45 | 44/45 | tie | 38/45 vs 44/45: Wilson [71 %, 92 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 26/27 | 26/27 | tie | 26/27 vs 26/27: Wilson [82 %, 99 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 6/12 | 12/12 | not established (model domain) | 6/12 vs 12/12: Wilson [25 %, 75 %] vs [76 %, 100 %] disjoint; DOMAIN-only runs as failures → tie |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### wide-booms

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 2/4 | 2/4 | tie | 2/4 vs 2/4: Wilson [15 %, 85 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 3/4 | 4/4 | tie | 3/4 vs 4/4: Wilson [30 %, 95 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 13/15 | 15/15 | tie | 13/15 vs 15/15: Wilson [62 %, 96 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 12/15 | 12/15 | tie | 12/15 vs 12/15: Wilson [55 %, 93 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 5/15 | 9/15 | tie | 5/15 vs 9/15: Wilson [15 %, 58 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 10 | 8 | tie | 10 vs 8 m/s (1 step); pooled at 10 m/s 12/15 vs 12/15 (Wilson overlap) |
| G8 | 6.5 m/s alt loss | continuous | 0.250 | 0.301 | not established (model domain) | 0.250 vs 0.301 (17 % better; spreads [0.052, 0.666] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.330 | 0.268 | tie | 0.330 vs 0.268 (19 % worse; spreads [0.033, 1.072] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.615 | 0.624 | not established (model domain) | 0.615 vs 0.624 (1 % better; spreads [0.445, 0.793] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.312 | 0.319 | tie | 0.312 vs 0.319 (2 % better; spreads [0.224, 0.462] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.619 | 7.604 | tie | 7.619 vs 7.604 (0 % worse; spreads [7.384, 7.912] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.232 | 0.259 | not established (model domain) | 0.232 vs 0.259 (11 % better; spreads [0.005, 0.666] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.877 | 6.835 | not established (model domain) | 6.877 vs 6.835 (1 % worse; spreads [2.968, 11.408] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.320 | 0.384 | tie | 0.320 vs 0.384 (17 % better; spreads [0.233, 0.447] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 17.359 | 13.527 | tie | 17.359 vs 13.527 (22 % worse; spreads [0.315, 68.047] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.506 | 0.508 | tie | 0.506 vs 0.508 (0 % better; spreads [0.233, 1.265] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 81/104 | 81/104 | tie | 81/104 vs 81/104: Wilson [69 %, 85 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.170 | 0.274 | tie | 0.170 vs 0.274 (38 % better; spreads [0.000, 0.392] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.277 | 0.313 | not established (model domain) | 0.277 vs 0.313 (12 % better; spreads [0.102, 0.540] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.814 | 0.697 | not established (model domain) | 0.814 vs 0.697 (14 % worse; spreads [0.271, 1.449] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.958 | 0.730 | not established (model domain) | 0.958 vs 0.730 (24 % worse; spreads [0.291, 3.453] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 0/16 | 1/16 | tie | 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 2/16 | 4/16 | tie | 2/16 vs 4/16: Wilson [3 %, 36 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 6/16 | 5/16 | tie | 6/16 vs 5/16: Wilson [18 %, 61 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 6/16 | 5/16 | tie | 6/16 vs 5/16: Wilson [18 %, 61 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 16/16 | 15/16 | tie | 16/16 vs 15/16: Wilson [81 %, 100 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 16/16 | 16/16 | tie | 16/16 vs 16/16: Wilson [81 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 14/64 | 15/64 | tie | 14/64 vs 15/64: Wilson [14 %, 33 %] vs [15 %, 35 %] overlap |
| G14 | servo faults pooled | rate | 41/45 | 44/45 | tie | 41/45 vs 44/45: Wilson [79 %, 96 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 23/27 | 26/27 | tie | 23/27 vs 26/27: Wilson [68 %, 94 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 12/12 | 12/12 | tie | 12/12 vs 12/12: Wilson [76 %, 100 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### long-front-arm

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 2/4 | 2/4 | tie | 2/4 vs 2/4: Wilson [15 %, 85 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 2/4 | 3/4 | tie | 2/4 vs 3/4: Wilson [15 %, 85 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 15/15 | 12/15 | tie | 15/15 vs 12/15: Wilson [80 %, 100 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 11/15 | 9/15 | tie | 11/15 vs 9/15: Wilson [48 %, 89 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 10 | 8 | tie | 10 vs 8 m/s (1 step); pooled at 10 m/s 15/15 vs 12/15 (Wilson overlap) |
| G8 | 6.5 m/s alt loss | continuous | 0.316 | 0.301 | not established (model domain) | 0.316 vs 0.301 (5 % worse; spreads [0.089, 0.822] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.339 | 0.268 | tie | 0.339 vs 0.268 (21 % worse; spreads [0.041, 0.876] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.595 | 0.624 | not established (model domain) | 0.595 vs 0.624 (5 % better; spreads [0.379, 0.813] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.318 | 0.319 | tie | 0.318 vs 0.319 (0 % better; spreads [0.221, 0.479] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.611 | 7.604 | tie | 7.611 vs 7.604 (0 % worse; spreads [7.368, 7.892] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.274 | 0.259 | not established (model domain) | 0.274 vs 0.259 (6 % worse; spreads [0.000, 0.822] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.905 | 6.835 | not established (model domain) | 6.905 vs 6.835 (1 % worse; spreads [3.020, 11.544] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.351 | 0.384 | tie | 0.351 vs 0.384 (8 % better; spreads [0.244, 0.490] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 10.911 | 13.527 | tie | 10.911 vs 13.527 (19 % better; spreads [0.312, 50.099] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.543 | 0.508 | tie | 0.543 vs 0.508 (7 % worse; spreads [0.244, 1.349] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 82/104 | 81/104 | tie | 82/104 vs 81/104: Wilson [70 %, 86 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.212 | 0.274 | tie | 0.212 vs 0.274 (22 % better; spreads [0.000, 0.455] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.305 | 0.313 | not established (model domain) | 0.305 vs 0.313 (3 % better; spreads [0.107, 0.609] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 2/6 | 5/6 | tie | 2/6 vs 5/6: Wilson [10 %, 70 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.581 | 0.697 | not established (model domain) | 0.581 vs 0.697 (17 % better; spreads [0.245, 1.130] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 1.033 | 0.730 | not established (model domain) | 1.033 vs 0.730 (29 % worse; spreads [0.353, 2.135] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 6/16 | 1/16 | tie | 6/16 vs 1/16: Wilson [18 %, 61 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 2/16 | 4/16 | tie | 2/16 vs 4/16: Wilson [3 %, 36 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 2/12 | 5/16 | tie | 2/12 vs 5/16: Wilson [5 %, 45 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 3/12 | 5/16 | tie | 3/12 vs 5/16: Wilson [9 %, 53 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 15/16 | 15/16 | tie | 15/16 vs 15/16: Wilson [72 %, 99 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 12/12 | 16/16 | tie | 12/12 vs 16/16: Wilson [76 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 13/56 | 15/64 | tie | 13/56 vs 15/64: Wilson [14 %, 36 %] vs [15 %, 35 %] overlap |
| G14 | servo faults pooled | rate | 42/45 | 44/45 | tie | 42/45 vs 44/45: Wilson [82 %, 98 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 24/27 | 26/27 | tie | 24/27 vs 26/27: Wilson [72 %, 96 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 12/12 | 12/12 | tie | 12/12 vs 12/12: Wilson [76 %, 100 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### short-pods

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 2/4 | 2/4 | tie | 2/4 vs 2/4: Wilson [15 %, 85 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 11/15 | 12/15 | tie | 11/15 vs 12/15: Wilson [48 %, 89 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 9/15 | 9/15 | tie | 9/15 vs 9/15: Wilson [36 %, 80 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 8 | 8 | tie | 8 vs 8 m/s (0 steps) |
| G8 | 6.5 m/s alt loss | continuous | 0.323 | 0.301 | not established (model domain) | 0.323 vs 0.301 (7 % worse; spreads [0.090, 0.803] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.305 | 0.268 | tie | 0.305 vs 0.268 (12 % worse; spreads [0.028, 0.624] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.632 | 0.624 | not established (model domain) | 0.632 vs 0.624 (1 % worse; spreads [0.407, 0.922] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.335 | 0.319 | tie | 0.335 vs 0.319 (5 % worse; spreads [0.249, 0.492] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.576 | 7.604 | tie | 7.576 vs 7.604 (0 % better; spreads [7.396, 7.800] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.235 | 0.259 | not established (model domain) | 0.235 vs 0.259 (9 % better; spreads [0.000, 0.562] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.843 | 6.835 | not established (model domain) | 6.843 vs 6.835 (0 % worse; spreads [3.024, 11.376] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.382 | 0.384 | tie | 0.382 vs 0.384 (1 % better; spreads [0.248, 0.652] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 11.020 | 13.527 | tie | 11.020 vs 13.527 (19 % better; spreads [0.322, 55.319] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.502 | 0.508 | tie | 0.502 vs 0.508 (1 % better; spreads [0.248, 0.987] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 82/104 | 81/104 | tie | 82/104 vs 81/104: Wilson [70 %, 86 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.276 | 0.274 | tie | 0.276 vs 0.274 (1 % worse; spreads [0.000, 0.519] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.354 | 0.313 | not established (model domain) | 0.354 vs 0.313 (12 % worse; spreads [0.120, 0.711] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.562 | 0.697 | not established (model domain) | 0.562 vs 0.697 (19 % better; spreads [0.075, 1.195] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.945 | 0.730 | not established (model domain) | 0.945 vs 0.730 (23 % worse; spreads [0.115, 2.226] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 0/16 | 1/16 | tie | 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 1/16 | 4/16 | tie | 1/16 vs 4/16: Wilson [1 %, 28 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 0/16 | 5/16 | tie | 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 0/16 | 5/16 | tie | 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 16/16 | 15/16 | tie | 16/16 vs 15/16: Wilson [81 %, 100 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 16/16 | 16/16 | tie | 16/16 vs 16/16: Wilson [81 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 1/64 | 15/64 | not established (model domain) | 1/64 vs 15/64: Wilson [0 %, 8 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| G14 | servo faults pooled | rate | 45/45 | 44/45 | tie | 45/45 vs 44/45: Wilson [92 %, 100 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 27/27 | 26/27 | tie | 27/27 vs 26/27: Wilson [88 %, 100 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 12/12 | 12/12 | tie | 12/12 vs 12/12: Wilson [76 %, 100 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### underslung-lift

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 3/4 | 2/4 | tie | 3/4 vs 2/4: Wilson [30 %, 95 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 12/15 | 12/15 | tie | 12/15 vs 12/15: Wilson [55 %, 93 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 6/15 | 9/15 | tie | 6/15 vs 9/15: Wilson [20 %, 64 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 8 | 8 | tie | 8 vs 8 m/s (0 steps) |
| G8 | 6.5 m/s alt loss | continuous | 0.331 | 0.301 | not established (model domain) | 0.331 vs 0.301 (9 % worse; spreads [0.076, 0.845] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.356 | 0.268 | tie | 0.356 vs 0.268 (25 % worse; spreads [0.035, 0.823] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.620 | 0.624 | not established (model domain) | 0.620 vs 0.624 (1 % better; spreads [0.428, 0.918] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.320 | 0.319 | tie | 0.320 vs 0.319 (1 % worse; spreads [0.222, 0.486] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.584 | 7.604 | tie | 7.584 vs 7.604 (0 % better; spreads [7.356, 7.868] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.282 | 0.259 | not established (model domain) | 0.282 vs 0.259 (8 % worse; spreads [0.000, 0.845] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.821 | 6.835 | not established (model domain) | 6.821 vs 6.835 (0 % better; spreads [2.980, 11.408] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.364 | 0.384 | tie | 0.364 vs 0.384 (5 % better; spreads [0.241, 0.536] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 10.881 | 13.527 | tie | 10.881 vs 13.527 (20 % better; spreads [0.310, 57.237] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.496 | 0.508 | tie | 0.496 vs 0.508 (2 % better; spreads [0.241, 1.028] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 79/104 | 81/104 | tie | 79/104 vs 81/104: Wilson [67 %, 83 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.265 | 0.274 | tie | 0.265 vs 0.274 (3 % better; spreads [0.000, 0.530] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.304 | 0.313 | not established (model domain) | 0.304 vs 0.313 (3 % better; spreads [0.122, 0.614] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.832 | 0.697 | not established (model domain) | 0.832 vs 0.697 (16 % worse; spreads [0.269, 2.114] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.962 | 0.730 | not established (model domain) | 0.962 vs 0.730 (24 % worse; spreads [0.114, 1.686] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 1/16 | 1/16 | tie | 1/16 vs 1/16: Wilson [1 %, 28 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 2/16 | 4/16 | tie | 2/16 vs 4/16: Wilson [3 %, 36 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 5/16 | 5/16 | tie | 5/16 vs 5/16: Wilson [14 %, 56 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 5/16 | 5/16 | tie | 5/16 vs 5/16: Wilson [14 %, 56 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 15/16 | 15/16 | tie | 15/16 vs 15/16: Wilson [72 %, 99 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 16/16 | 16/16 | tie | 16/16 vs 16/16: Wilson [81 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 13/64 | 15/64 | tie | 13/64 vs 15/64: Wilson [12 %, 32 %] vs [15 %, 35 %] overlap |
| G14 | servo faults pooled | rate | 44/45 | 44/45 | tie | 44/45 vs 44/45: Wilson [88 %, 100 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 26/27 | 26/27 | tie | 26/27 vs 26/27: Wilson [82 %, 99 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 12/12 | 12/12 | tie | 12/12 vs 12/12: Wilson [76 %, 100 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### canted-lift

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 2/4 | 2/4 | tie | 2/4 vs 2/4: Wilson [15 %, 85 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 3/4 | 4/4 | tie | 3/4 vs 4/4: Wilson [30 %, 95 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 12/15 | 12/15 | tie | 12/15 vs 12/15: Wilson [55 %, 93 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 7/15 | 9/15 | tie | 7/15 vs 9/15: Wilson [25 %, 70 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 8 | 8 | tie | 8 vs 8 m/s (0 steps) |
| G8 | 6.5 m/s alt loss | continuous | 0.268 | 0.301 | not established (model domain) | 0.268 vs 0.301 (11 % better; spreads [0.087, 0.606] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.397 | 0.268 | tie | 0.397 vs 0.268 (32 % worse; spreads [0.045, 1.432] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.638 | 0.624 | not established (model domain) | 0.638 vs 0.624 (2 % worse; spreads [0.462, 0.952] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.323 | 0.319 | tie | 0.323 vs 0.319 (1 % worse; spreads [0.226, 0.484] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.580 | 7.604 | tie | 7.580 vs 7.604 (0 % better; spreads [7.352, 7.852] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.239 | 0.259 | not established (model domain) | 0.239 vs 0.259 (8 % better; spreads [0.000, 0.606] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.770 | 6.835 | not established (model domain) | 6.770 vs 6.835 (1 % better; spreads [2.924, 11.400] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.356 | 0.384 | tie | 0.356 vs 0.384 (7 % better; spreads [0.311, 0.457] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 7.608 | 13.527 | tie | 7.608 vs 13.527 (44 % better; spreads [0.479, 31.504] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.503 | 0.508 | tie | 0.503 vs 0.508 (1 % better; spreads [0.320, 1.140] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 84/104 | 81/104 | tie | 84/104 vs 81/104: Wilson [72 %, 87 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.127 | 0.274 | tie | 0.127 vs 0.274 (54 % better; spreads [0.000, 0.386] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.291 | 0.313 | not established (model domain) | 0.291 vs 0.313 (7 % better; spreads [0.131, 0.569] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.718 | 0.697 | not established (model domain) | 0.718 vs 0.697 (3 % worse; spreads [0.247, 1.315] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.368 | 0.730 | not established (model domain) | 0.368 vs 0.730 (50 % better; spreads [0.000, 0.722] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 0/16 | 1/16 | tie | 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 0/16 | 4/16 | tie | 0/16 vs 4/16: Wilson [0 %, 19 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 0/16 | 5/16 | tie | 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 0/16 | 5/16 | tie | 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 16/16 | 15/16 | tie | 16/16 vs 15/16: Wilson [81 %, 100 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 16/16 | 16/16 | tie | 16/16 vs 16/16: Wilson [81 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 0/64 | 15/64 | not established (model domain) | 0/64 vs 15/64: Wilson [0 %, 6 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| G14 | servo faults pooled | rate | 44/45 | 44/45 | tie | 44/45 vs 44/45: Wilson [88 %, 100 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 27/27 | 26/27 | tie | 27/27 vs 26/27: Wilson [88 %, 100 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 11/12 | 12/12 | tie | 11/12 vs 12/12: Wilson [65 %, 99 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### low-boom

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 3/4 | 2/4 | tie | 3/4 vs 2/4: Wilson [30 %, 95 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 3/4 | 4/4 | tie | 3/4 vs 4/4: Wilson [30 %, 95 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 14/15 | 15/15 | tie | 14/15 vs 15/15: Wilson [70 %, 99 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 12/15 | 12/15 | tie | 12/15 vs 12/15: Wilson [55 %, 93 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 6/15 | 9/15 | tie | 6/15 vs 9/15: Wilson [20 %, 64 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 8 | 8 | tie | 8 vs 8 m/s (0 steps) |
| G8 | 6.5 m/s alt loss | continuous | 0.294 | 0.301 | not established (model domain) | 0.294 vs 0.301 (2 % better; spreads [0.082, 0.757] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.431 | 0.268 | tie | 0.431 vs 0.268 (38 % worse; spreads [0.037, 1.444] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.595 | 0.624 | not established (model domain) | 0.595 vs 0.624 (5 % better; spreads [0.309, 0.877] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.303 | 0.319 | tie | 0.303 vs 0.319 (5 % better; spreads [0.211, 0.470] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 6.811 | 7.604 | tie | 6.811 vs 7.604 (10 % better; spreads [6.600, 6.956] vs [7.360, 7.904] disjoint) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.239 | 0.259 | not established (model domain) | 0.239 vs 0.259 (8 % better; spreads [0.000, 0.570] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.645 | 6.835 | not established (model domain) | 6.645 vs 6.835 (3 % better; spreads [2.896, 11.484] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.349 | 0.384 | tie | 0.349 vs 0.384 (9 % better; spreads [0.238, 0.484] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 10.961 | 13.527 | tie | 10.961 vs 13.527 (19 % better; spreads [0.309, 47.588] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.538 | 0.508 | tie | 0.538 vs 0.508 (6 % worse; spreads [0.238, 1.261] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 82/104 | 81/104 | tie | 82/104 vs 81/104: Wilson [70 %, 86 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.265 | 0.274 | tie | 0.265 vs 0.274 (3 % better; spreads [0.000, 0.548] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.293 | 0.313 | not established (model domain) | 0.293 vs 0.313 (6 % better; spreads [0.121, 0.595] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.559 | 0.697 | not established (model domain) | 0.559 vs 0.697 (20 % better; spreads [0.262, 0.906] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.782 | 0.730 | not established (model domain) | 0.782 vs 0.730 (7 % worse; spreads [0.109, 2.055] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 2/16 | 1/16 | tie | 2/16 vs 1/16: Wilson [3 %, 36 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 4/16 | 4/16 | tie | 4/16 vs 4/16: Wilson [10 %, 49 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 7/16 | 5/16 | tie | 7/16 vs 5/16: Wilson [23 %, 67 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 5/16 | 5/16 | tie | 5/16 vs 5/16: Wilson [14 %, 56 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 16/16 | 15/16 | tie | 16/16 vs 15/16: Wilson [81 %, 100 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 16/16 | 16/16 | tie | 16/16 vs 16/16: Wilson [81 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 18/64 | 15/64 | tie | 18/64 vs 15/64: Wilson [19 %, 40 %] vs [15 %, 35 %] overlap |
| G14 | servo faults pooled | rate | 45/45 | 44/45 | tie | 45/45 vs 44/45: Wilson [92 %, 100 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 27/27 | 26/27 | tie | 27/27 vs 26/27: Wilson [88 %, 100 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 12/12 | 12/12 | tie | 12/12 vs 12/12: Wilson [76 %, 100 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### swap-pusher

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 2/3 | 3/3 | tie | 2/3 vs 3/3: Wilson [21 %, 94 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 2/3 | 3/3 | tie | 2/3 vs 3/3: Wilson [21 %, 94 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 1/4 | 2/4 | tie | 1/4 vs 2/4: Wilson [5 %, 70 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 14/15 | 15/15 | tie | 14/15 vs 15/15: Wilson [70 %, 99 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 12/15 | 12/15 | tie | 12/15 vs 12/15: Wilson [55 %, 93 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 5/15 | 9/15 | tie | 5/15 vs 9/15: Wilson [15 %, 58 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 10 | 8 | tie | 10 vs 8 m/s (1 step); pooled at 10 m/s 12/15 vs 12/15 (Wilson overlap) |
| G8 | 6.5 m/s alt loss | continuous | 0.303 | 0.301 | not established (model domain) | 0.303 vs 0.301 (1 % worse; spreads [0.062, 0.741] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.539 | 0.268 | tie | 0.539 vs 0.268 (50 % worse; spreads [0.000, 2.976] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.632 | 0.624 | not established (model domain) | 0.632 vs 0.624 (1 % worse; spreads [0.468, 0.860] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.586 | 0.319 | worse | 0.586 vs 0.319 (46 % worse; spreads [0.477, 0.726] vs [0.224, 0.475] disjoint) |
| G8 | 0 m/s back time (tool row) | continuous | 7.092 | 7.604 | tie | 7.092 vs 7.604 (7 % better; spreads [6.852, 7.240] vs [7.360, 7.904] disjoint) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.288 | 0.259 | not established (model domain) | 0.288 vs 0.259 (10 % worse; spreads [0.004, 0.741] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.660 | 6.835 | not established (model domain) | 6.660 vs 6.835 (3 % better; spreads [2.932, 11.476] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 3.5 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 5/6 (Wilson overlap) |
| G9 | gust 6 envelope | envelope | 8 | 6.5 | tie | 8 vs 6.5 m/s (1 step); pooled at 8 m/s 6/6 vs 4/6 (Wilson overlap) |
| G9 | 6.5+3.5 hold | continuous | 0.351 | 0.384 | tie | 0.351 vs 0.384 (9 % better; spreads [0.266, 0.461] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 6.921 | 13.527 | tie | 6.921 vs 13.527 (49 % better; spreads [0.336, 31.207] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.559 | 0.508 | tie | 0.559 vs 0.508 (9 % worse; spreads [0.266, 1.299] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 80/104 | 81/104 | tie | 80/104 vs 81/104: Wilson [68 %, 84 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.112 | 0.274 | tie | 0.112 vs 0.274 (59 % better; spreads [0.000, 0.400] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.285 | 0.313 | not established (model domain) | 0.285 vs 0.313 (9 % better; spreads [0.131, 0.732] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 3/6 | 5/6 | tie | 3/6 vs 5/6: Wilson [19 %, 81 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.651 | 0.697 | not established (model domain) | 0.651 vs 0.697 (6 % better; spreads [0.079, 1.636] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.836 | 0.730 | not established (model domain) | 0.836 vs 0.730 (13 % worse; spreads [0.000, 2.257] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 33/36 | 36/36 | tie | 33/36 vs 36/36: Wilson [78 %, 97 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 0/16 | 1/16 | tie | 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 0/16 | 4/16 | tie | 0/16 vs 4/16: Wilson [0 %, 19 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 2/16 | 5/16 | tie | 2/16 vs 5/16: Wilson [3 %, 36 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 1/16 | 5/16 | tie | 1/16 vs 5/16: Wilson [1 %, 28 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 16/16 | 15/16 | tie | 16/16 vs 15/16: Wilson [81 %, 100 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 16/16 | 16/16 | tie | 16/16 vs 16/16: Wilson [81 %, 100 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 3/64 | 15/64 | not established (model domain) | 3/64 vs 15/64: Wilson [2 %, 13 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| G14 | servo faults pooled | rate | 34/45 | 44/45 | not established (model domain) | 34/45 vs 44/45: Wilson [61 %, 86 %] vs [88 %, 100 %] disjoint; DOMAIN-only runs as failures → tie |
| G14 | servo surface | rate | 22/27 | 26/27 | tie | 22/27 vs 26/27: Wilson [63 %, 92 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 8/12 | 12/12 | tie | 8/12 vs 12/12: Wilson [39 %, 86 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 4/6 | 6/6 | tie | 4/6 vs 6/6: Wilson [30 %, 90 %] vs [61 %, 100 %] overlap |

### tailboom-bars

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 5/6 | 6/6 | tie | 5/6 vs 6/6: Wilson [44 %, 97 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 3/4 | 2/4 | tie | 3/4 vs 2/4: Wilson [30 %, 95 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 4/4 | 3/4 | tie | 4/4 vs 3/4: Wilson [51 %, 100 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 2/4 | 3/4 | tie | 2/4 vs 3/4: Wilson [15 %, 85 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 12/15 | 12/15 | tie | 12/15 vs 12/15: Wilson [55 %, 93 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 9/15 | 9/15 | tie | 9/15 vs 9/15: Wilson [36 %, 80 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 8 | 8 | tie | 8 vs 8 m/s (0 steps) |
| G8 | 6.5 m/s alt loss | continuous | 0.306 | 0.301 | not established (model domain) | 0.306 vs 0.301 (2 % worse; spreads [0.084, 0.647] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.375 | 0.268 | tie | 0.375 vs 0.268 (28 % worse; spreads [0.000, 1.266] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.618 | 0.624 | not established (model domain) | 0.618 vs 0.624 (1 % better; spreads [0.437, 0.956] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.317 | 0.319 | tie | 0.317 vs 0.319 (0 % better; spreads [0.227, 0.470] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.604 | 7.604 | tie | 7.604 vs 7.604 (0 % worse; spreads [7.352, 7.912] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.259 | 0.259 | not established (model domain) | 0.259 vs 0.259 (0 % worse; spreads [0.000, 0.647] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.793 | 6.835 | not established (model domain) | 6.793 vs 6.835 (1 % better; spreads [2.968, 11.400] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 3.5 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.325 | 0.384 | tie | 0.325 vs 0.384 (15 % better; spreads [0.241, 0.434] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 4.994 | 13.527 | tie | 4.994 vs 13.527 (63 % better; spreads [0.302, 14.241] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.489 | 0.508 | tie | 0.489 vs 0.508 (4 % better; spreads [0.241, 1.106] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 81/104 | 81/104 | tie | 81/104 vs 81/104: Wilson [69 %, 85 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.267 | 0.274 | tie | 0.267 vs 0.274 (3 % better; spreads [0.000, 0.545] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.308 | 0.313 | not established (model domain) | 0.308 vs 0.313 (1 % better; spreads [0.100, 0.658] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.790 | 0.697 | not established (model domain) | 0.790 vs 0.697 (12 % worse; spreads [0.276, 1.302] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.752 | 0.730 | not established (model domain) | 0.752 vs 0.730 (3 % worse; spreads [0.111, 1.404] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 2/16 | 1/16 | tie | 2/16 vs 1/16: Wilson [3 %, 36 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 6/16 | 4/16 | tie | 6/16 vs 4/16: Wilson [18 %, 61 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 3/16 | 5/16 | tie | 3/16 vs 5/16: Wilson [7 %, 43 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 5/16 | 5/16 | tie | 5/16 vs 5/16: Wilson [14 %, 56 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 14/16 | 15/16 | tie | 14/16 vs 15/16: Wilson [64 %, 97 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 12/16 | 16/16 | tie | 12/16 vs 16/16: Wilson [51 %, 90 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 16/64 | 15/64 | tie | 16/64 vs 15/64: Wilson [16 %, 37 %] vs [15 %, 35 %] overlap |
| G14 | servo faults pooled | rate | 44/45 | 44/45 | tie | 44/45 vs 44/45: Wilson [88 %, 100 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 26/27 | 26/27 | tie | 26/27 vs 26/27: Wilson [82 %, 99 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 12/12 | 12/12 | tie | 12/12 vs 12/12: Wilson [76 %, 100 %] vs [76 %, 100 %] overlap |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

### collective-shaft

| group | row | rule | variant | ref | verdict | detail |
|---|---|---|---|---|---|---|
| G1 | payload 1 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 1.5 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G1 | payload 2 kg flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G2 | growth +0 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +15 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G2 | growth +30 % flown | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G5 | 15 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 17 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 20 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G5 | 22 m/s flown | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G7 | -10 °C 0 m flown | rate | 2/4 | 2/4 | tie | 2/4 vs 2/4: Wilson [15 %, 85 %] vs [15 %, 85 %] overlap |
| G7 | 40 °C 0 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 15 °C 2000 m flown | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G7 | 40 °C 2000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G7 | 40 °C 3000 m flown | rate | 3/4 | 3/4 | tie | 3/4 vs 3/4: Wilson [30 %, 95 %] vs [30 %, 95 %] overlap |
| G8 | 0 m/s | rate | 3/3 | 3/3 | tie | 3/3 vs 3/3: Wilson [44 %, 100 %] vs [44 %, 100 %] overlap |
| G8 | 3 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 6.5 m/s | rate | 15/15 | 15/15 | tie | 15/15 vs 15/15: Wilson [80 %, 100 %] vs [80 %, 100 %] overlap |
| G8 | 8 m/s | rate | 14/15 | 15/15 | tie | 14/15 vs 15/15: Wilson [70 %, 99 %] vs [80 %, 100 %] overlap |
| G8 | 10 m/s | rate | 13/15 | 12/15 | tie | 13/15 vs 12/15: Wilson [62 %, 96 %] vs [55 %, 93 %] overlap |
| G8 | 12 m/s | rate | 7/15 | 9/15 | tie | 7/15 vs 9/15: Wilson [25 %, 70 %] vs [36 %, 80 %] overlap |
| G8 | envelope | envelope | 10 | 8 | tie | 10 vs 8 m/s (1 step); pooled at 10 m/s 13/15 vs 12/15 (Wilson overlap) |
| G8 | 6.5 m/s alt loss | continuous | 0.275 | 0.301 | not established (model domain) | 0.275 vs 0.301 (9 % better; spreads [0.067, 0.517] vs [0.075, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 10 m/s alt loss | continuous | 0.379 | 0.268 | tie | 0.379 vs 0.268 (29 % worse; spreads [0.047, 0.967] vs [0.000, 0.552] overlap) |
| G8 | 6.5 m/s touchdown | continuous | 0.605 | 0.624 | not established (model domain) | 0.605 vs 0.624 (3 % better; spreads [0.449, 0.771] vs [0.455, 0.928] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 0 m/s back alt loss (tool row) | continuous | 0.312 | 0.319 | tie | 0.312 vs 0.319 (2 % better; spreads [0.209, 0.480] vs [0.224, 0.475] overlap) |
| G8 | 0 m/s back time (tool row) | continuous | 7.459 | 7.604 | tie | 7.459 vs 7.604 (2 % better; spreads [7.220, 7.724] vs [7.360, 7.904] overlap) |
| G8 | 6.5 m/s back alt loss (tool row) | continuous | 0.215 | 0.259 | not established (model domain) | 0.215 vs 0.259 (17 % better; spreads [0.000, 0.517] vs [0.000, 0.709] overlap); DOMAIN-only runs as failures → n/a |
| G8 | 6.5 m/s back time (tool row) | continuous | 6.785 | 6.835 | not established (model domain) | 6.785 vs 6.835 (1 % better; spreads [2.952, 11.412] vs [2.968, 11.392] overlap); DOMAIN-only runs as failures → n/a |
| G9 | gust 0 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 3.5 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | gust 6 envelope | envelope | 6.5 | 6.5 | tie | 6.5 vs 6.5 m/s (0 steps) |
| G9 | 6.5+3.5 hold | continuous | 0.346 | 0.384 | tie | 0.346 vs 0.384 (10 % better; spreads [0.284, 0.542] vs [0.241, 0.655] overlap) |
| G9 | 10+3.5 hold | continuous | 2.336 | 13.527 | tie | 2.336 vs 13.527 (83 % better; spreads [0.411, 7.835] vs [0.309, 61.055] overlap) |
| G9 | 6.5+6 hold | continuous | 0.439 | 0.508 | tie | 0.439 vs 0.508 (13 % better; spreads [0.294, 0.914] vs [0.241, 1.088] overlap) |
| G9 | hold all | rate | 81/104 | 81/104 | tie | 81/104 vs 81/104: Wilson [69 %, 85 %] vs [69 %, 85 %] overlap |
| G10 | none | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | none alt loss | continuous | 0.229 | 0.274 | tie | 0.229 vs 0.274 (16 % better; spreads [0.092, 0.404] vs [0.000, 0.544] overlap) |
| G10 | light | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G10 | light alt loss | continuous | 0.277 | 0.313 | not established (model domain) | 0.277 vs 0.313 (12 % better; spreads [0.109, 0.565] vs [0.103, 0.626] overlap); DOMAIN-only runs as failures → n/a |
| G10 | moderate | rate | 4/6 | 5/6 | tie | 4/6 vs 5/6: Wilson [30 %, 90 %] vs [44 %, 97 %] overlap |
| G10 | moderate alt loss | continuous | 0.795 | 0.697 | not established (model domain) | 0.795 vs 0.697 (12 % worse; spreads [0.370, 1.486] vs [0.267, 1.325] overlap); DOMAIN-only runs as failures → n/a |
| G10 | severe | rate | 0/6 | 0/6 | tie | 0/6 vs 0/6: Wilson [0 %, 39 %] vs [0 %, 39 %] overlap |
| G10 | severe alt loss | continuous | 0.652 | 0.730 | not established (model domain) | 0.652 vs 0.730 (11 % better; spreads [0.230, 1.526] vs [0.110, 1.767] overlap); DOMAIN-only runs as failures → n/a |
| G11 | mass+15% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | thrust−8% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm fwd | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | CG 3 cm aft | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia+20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | inertia−20% | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | all mismatch | rate | 36/36 | 36/36 | tie | 36/36 vs 36/36: Wilson [90 %, 100 %] vs [90 %, 100 %] overlap |
| G11 | sensors ideal | rate | 4/4 | 4/4 | tie | 4/4 vs 4/4: Wilson [51 %, 100 %] vs [51 %, 100 %] overlap |
| G11 | sensors realistic | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G11 | sensors degraded | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |
| G12 | fail hover | rate | 0/16 | 1/16 | tie | 0/16 vs 1/16: Wilson [0 %, 19 %] vs [1 %, 28 %] overlap |
| G12 | fail front | rate | 0/16 | 4/16 | tie | 0/16 vs 4/16: Wilson [0 %, 19 %] vs [10 %, 49 %] overlap |
| G12 | fail cruise | rate | 0/16 | 5/16 | tie | 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| G12 | fail back | rate | 0/16 | 5/16 | tie | 0/16 vs 5/16: Wilson [0 %, 19 %] vs [14 %, 56 %] overlap |
| G12 | degrade 50% hover | rate | 14/16 | 15/16 | tie | 14/16 vs 15/16: Wilson [64 %, 97 %] vs [72 %, 99 %] overlap |
| G12 | degrade 50% cruise | rate | 15/16 | 16/16 | tie | 15/16 vs 16/16: Wilson [72 %, 99 %] vs [81 %, 100 %] overlap |
| G12 | all motor failures | rate | 0/64 | 15/64 | not established (model domain) | 0/64 vs 15/64: Wilson [0 %, 6 %] vs [15 %, 35 %] disjoint; DOMAIN-only runs as failures → tie |
| G14 | servo faults pooled | rate | 37/45 | 44/45 | tie | 37/45 vs 44/45: Wilson [69 %, 91 %] vs [88 %, 100 %] overlap |
| G14 | servo surface | rate | 25/27 | 26/27 | tie | 25/27 vs 26/27: Wilson [77 %, 98 %] vs [82 %, 99 %] overlap |
| G14 | servo tilt-jam | rate | 6/12 | 12/12 | not established (model domain) | 6/12 vs 12/12: Wilson [25 %, 75 %] vs [76 %, 100 %] disjoint; DOMAIN-only runs as failures → tie |
| G14 | servo tilt-slow | rate | 6/6 | 6/6 | tie | 6/6 vs 6/6: Wilson [61 %, 100 %] vs [61 %, 100 %] overlap |

## Hypotheses (§3.4)

| id | variant | hypothesis | deciding rows (verdict; accepted) | outcome |
|---|---|---|---|---|
| WT-1 | wingtip-tilt | cruise power at 17 m/s and reference-mission energy: small worse or worse (base model); the swirl claim is a sensitivity, never a primary verdict | primary whkm: small worse (+2.92 %); {small worse, worse} · primary mission: worse (+3.37 %); {small worse, worse} | confirmed |
| WT-2 | wingtip-tilt | hover power worse by > 3 % | primary hover: worse (+7.39 %); {worse} | confirmed |
| WT-3 | wingtip-tilt | G9 hover-hold limiting wind ≥ the reference (better or tie); hover yaw authority ×2.5 (value-only) | primary g9: tie; {better, tie} · value-only: {"yawAuthorityRatio":2.5205,"expected":2.5} | confirmed |
| WT-4 | wingtip-tilt | G8 wind envelope tie or worse | primary g8: tie; {tie, worse} | confirmed |
| WT-5 | wingtip-tilt | G12 cruise FRONT-motor-out survival ≤ the reference (worse or tie); rudder / motor-out ratio 0.79 (value-only) | G12 fail cruise, tilt rotors only: tie; {worse, tie} · value-only: {"motorOut":{"applicable":true,"rotorName":"tilt-R","verdict":"convert","reason":null,"trimFeasible":false,"minFraction":null,"axis":null,"fwPolicy":null}} | confirmed |
| WT-6 | wingtip-tilt | hover collective authority below the 0.8 g floor → flagged "limited" | value-only: {"collectiveG":0.709,"floor":0.8} | value-only: direction consistent |
| WT-7 | wingtip-tilt | wing-root bending ×2, tip twist, whirl-flutter flag | structures (§5.3, §4.4 Structures) | decided by the §5 structures / rubric report |
| WT-8 | wingtip-tilt | manufacturability worse by ≥ 5 points | rubric (§5.6, §4.4 Manufacturability) | decided by the §5 structures / rubric report |
| WB-1 | wide-booms | hover yaw authority +34 %, roll +11 % | value-only: {"yawPct":34.492,"rollPct":11.0935} | value-only: direction consistent |
| WB-2 | wide-booms | static margin +3.4 pt (F3 tail confound) | value-only: {"smPt":3.4004} | value-only: direction consistent |
| WB-3 | wide-booms | energy, hover and cruise a tie (\|Δ\| < 1 %) | primary mission: tie (+0.16 %); {tie}; size \|Δ\| < 1 % met · primary hover: tie (+0.69 %); {tie}; size \|Δ\| < 1 % met · primary whkm: tie (+0.11 %); {tie}; size \|Δ\| < 1 % met | confirmed |
| WB-4 | wide-booms | G9 hold ≥ the reference; G12 cruise motor-out a tie | primary g9: tie; {better, tie} · primary g12c: tie; {tie} | confirmed |
| WB-5 | wide-booms | wing root-joint moment rises; transport 3 layers / 440 mm passes | structures (§5.5) + transport (P0: 10 pieces, longest tail assembly 1100×200×183 mm; 3 layer(s), 440 mm stack) | decided by the §5 structures / rubric report |
| LA-1 | long-front-arm | moment-balanced T/W +7.8 % (better), worst corner +0.11 (better) | balanced T/W (trim, energy rule): tie (+5.88 %); {better} · balanced worst corner T/W (trim, energy rule): tie (+5.88 %); {better} | refuted |
| LA-2 | long-front-arm | energy a tie | primary mission: tie (+0.31 %); {tie} | confirmed |
| LA-3 | long-front-arm | hover pitch authority −7 % | value-only: {"pitchPct":-7.3472} | value-only: direction consistent |
| LA-4 | long-front-arm | G7 hot/high balanced T/W margin improves (trim, value-only); G12 hover motor-out two-sided (reported) | primary g12h: tie; {better, tie, worse} · value-only: {"g7HotHighTwBalancedPct":7.233,"ref":1.449532503240652,"var":1.5543776403064185} | confirmed; value-only: direction consistent |
| LA-5 | long-front-arm | front cantilever bending +16 %, f1 −20 % | structures | decided by the §5 structures / rubric report |
| SP-1 | short-pods | hover power better by > 3 % (attributed to the 18x11 prop; the placement is credited only with the x-shift part: tie or small worse) | primary hover: better (-5.27 %); {better} · value-only: {"propPartHoverPct":-4.8497,"xShiftPartHoverPct":-0.4376,"expectedXShift":"tie or small worse (trim only, no paired interval: value-only)"} | confirmed; value-only: x-shift part consistent (tie or small worse by size) |
| SP-2 | short-pods | cruise power small worse; reference-mission energy a tie | primary whkm: tie (+1.45 %); {small worse} · primary mission: tie (+0.73 %); {tie} | refuted |
| SP-3 | short-pods | T/W +7 % (better), balanced worst corner +0.17 (better); SKY3-009a warn | T/W (trim, energy rule): better (+8.92 %); {better} · balanced worst corner (trim, energy rule): better (+7.18 %); {better} · value-only: {"reqWarn":["SKY3-008"]} | confirmed |
| SP-4 | short-pods | G9 side-wind hold flagged (two-sided; side-wind hover trim infeasible in screening) | primary g9: tie; {better, tie, worse} · value-only: {"windOk":true,"windSideMargin":null} | confirmed |
| SP-5 | short-pods | back-transition time and altitude loss a tie (−14° clip) | G8 0 m/s back time: tie; {tie} · G8 0 m/s back alt loss: tie; {tie} · G8 6.5 m/s back time: not established (model domain); {tie} · G8 6.5 m/s back alt loss: not established (model domain); {tie} | inconclusive |
| SP-6 | short-pods | front boom f1 +33 %, bending reserve 2.7 → 3.5 (better) | structures | decided by the §5 structures / rubric report |
| SP-7 | short-pods | rubric tie or better (M claim with SP-6) | rubric | decided by the §5 structures / rubric report |
| UL-1 | underslung-lift | hover power tie or small better (P claim confirmed only on "small better") | primary hover: small better (-1.02 %); {tie, small better} · P claim: confirmed | confirmed |
| UL-2 | underslung-lift | mission energy a tie | primary mission: tie (-0.08 %); {tie} | confirmed |
| UL-3 | underslung-lift | ground clearance 310 → 150 mm (still > 50 mm) | value-only: {"groundMm":149.99999999999997,"refGroundMm":310} | value-only: direction consistent |
| CL-1 | canted-lift | hover yaw authority +11 % (rate-limited yaw acceleration +41 %: not computed by the campaign) | value-only: {"yawPct":0.6239,"note":"D1 item 3: with the F7 clip the yaw fraction is limited by the back-tilt range"} | value-only: direction consistent |
| CL-2 | canted-lift | hover power small worse (if the interval excludes 0); mission a tie | primary hover: small worse (+1.13 %); {small worse} · primary mission: tie (+0.16 %); {tie} | confirmed |
| CL-3 | canted-lift | G12 hover motor-out survival ≥ the reference (better or tie) | primary g12h: tie; {better, tie} | confirmed |
| CL-4 | canted-lift | two mirrored wedges; ground clearance 266 mm | value-only: {"groundMm":265.89336287259965} | value-only: direction consistent |
| LB-1 | low-boom | strike-free range −28…95°, 13° more back-tilt than the clipped reference | value-only: {"strikeFreeRange":[-28,95],"refStrikeFreeRange":[-15,100],"moreBackTiltDeg":13,"expectedDeg":13} | value-only: direction consistent |
| LB-2 | low-boom | hover, cruise and mission energy small worse (+1.7 % each) | primary hover: small worse (+1.87 %); {small worse} · primary whkm: small worse (+1.69 %); {small worse} · primary mission: small worse (+1.76 %); {small worse} | confirmed |
| LB-3 | low-boom | cruise-pose prop-to-boom clearance 18 mm (> 15 mm) | value-only: {"clearanceStructMm":17.50000000000003} | value-only: direction consistent |
| LB-4 | low-boom | taller posts: whirl screen / 1P flag; transport 3 layers 330 mm; ground clearance 260 mm | structures + P0 (transport 10 pieces, longest fuselage 1000×220×180 mm; 3 layer(s), 330 mm stack) | decided by the §5 structures / rubric report |
| LB-5 | low-boom | back-transition time and altitude loss tie or small better vs the clipped reference; G8 envelope a tie (P claim confirmed only if LB-5 or the G8 envelope calls a difference) | G8 0 m/s back time: tie; {tie, better} · G8 0 m/s back alt loss: tie; {tie, better} · G8 6.5 m/s back time: not established (model domain); {tie, better} · G8 6.5 m/s back alt loss: not established (model domain); {tie, better} · primary g8: tie; {tie, better} · P claim: undecided | inconclusive |
| LB-6 | low-boom | rubric criterion 9 better (+0.8), total a tie | rubric | decided by the §5 structures / rubric report |
| SW-1 | swap-pusher | cruise power, mission energy small better and endurance small better; the interval includes the pusher-wake input | primary whkm: tie (-1.83 %); {small better} · primary mission: tie (-2.00 %); {small better} · primary endurance: tie (+3.16 %); {small better} | refuted |
| SW-2 | swap-pusher | hover power small better (−2.1 %) | primary hover: better (-4.12 %); {small better} | refuted |
| SW-3 | swap-pusher | hover yaw authority +23 %, pitch +20 % | value-only: {"yawPct":21.7469,"pitchPct":14.2367} | value-only: direction consistent |
| SW-4 | swap-pusher | static margin +3.7 pt | value-only: {"smPt":3.2443} | value-only: direction consistent |
| SW-5 | swap-pusher | G8 envelope and back-transition altitude loss two-sided (reported) | primary g8: tie; {better, tie, worse} · G8 6.5 m/s back alt loss: not established (model domain); {better, tie, worse} | inconclusive |
| SW-6 | swap-pusher | ground clearance 170 mm, front-stub resonance flag, transport 11 pieces / 344 mm | structures + P0 (ground 170 mm, transport 11 pieces, longest fuselage 1000×220×180 mm; 2 layer(s), 344 mm stack) | decided by the §5 structures / rubric report |
| SW-7 | swap-pusher | rubric better by ≥ 5 points (M claim) | rubric | decided by the §5 structures / rubric report |
| TB-1 | tailboom-bars | energy a tie (hover −0.5 %) | primary mission: tie (-0.00 %); {tie} · primary hover: tie (-0.76 %); {tie} | confirmed |
| TB-2 | tailboom-bars | static margin a tie (15.4 %) | value-only: {"smPt":0.0274} | reported |
| TB-3 | tailboom-bars | rubric better by ≥ 5 points | rubric | decided by the §5 structures / rubric report |
| TB-4 | tailboom-bars | rear-stub resonance flag | structures | decided by the §5 structures / rubric report |
| TB-5 | tailboom-bars | hover yaw authority +10 % | value-only: {"yawPct":10.1604} | value-only: direction consistent |
| CS-1 | collective-shaft | tilt actuators 2 → 1 | value-only: {"nTiltServos":1,"ref":2} | value-only: direction consistent |
| CS-2 | collective-shaft | hover power worse (> 3 %), mission energy worse | primary hover: worse (+9.70 %); {worse} · primary mission: worse (+4.91 %); {worse} | confirmed |
| CS-3 | collective-shaft | hover roll authority −21 %, yaw −4 % | value-only: {"rollPct":0.3396,"yawPct":36.8093} | value-only: direction NOT consistent |
| CS-4 | collective-shaft | G14 tilt-servo jams: transition-phase survival per jam ≥ the reference (better or tie); rate-weighted exposure reported | G14 tilt jam, front / back phases: tie; {better, tie} · value-only: {"exposure":{"ref":{"nTilt":2,"k":12,"n":12,"exposure":0,"lo":0,"hi":0.4850015149984852},"var":{"nTilt":1,"k":6,"n":12,"exposure":0.5,"lo":0.2537781703934222,"hi":0.7462218296065778},"verdict":"tie"}} | confirmed |
| CS-6 | collective-shaft | rubric better by ≥ 5 points (the selection claim) | rubric | decided by the §5 structures / rubric report |
| CS-5 | collective-shaft | G9 hold a tie or worse | primary g9: tie; {tie, worse} | confirmed |

## Sensitivities (reported, not scored)

**ref-asbuilt (tilt.min −20°) vs ref (−15°).** G8 envelope 8 vs < m/s (prop-strike limit not counted: 8 vs 8); G9 hold envelope 6.5 vs 0 m/s; G12 fail hover safe 1/16 vs 0/16; G6 reference plan 188.4 vs 188.4 Wh; as-built strike-exposure runs 214/233, contact runs 213.

**E10 swirl (on for ref and every tractor design together).**

| design | own swirl effect on trim cruise W | trim Δ to ref, off | trim Δ to ref, on | flown G5 Δ to ref by speed (off → on) |
|---|---|---|---|---|
| outer-wing-tilt | -1.61 % | +2.67 % | +2.90 % | 15: — → —; 17: — → —; 22: — → — |
| ref | -1.83 % | +0.00 % | +0.00 % | 15: +0.00 % → +0.00 %; 17: +0.00 % → +0.00 %; 22: +0.00 % → +0.00 % |
| wingtip-tilt | -3.79 % | +2.92 % | +0.86 % | 15: +6.29 % → +3.85 %; 17: +2.91 % → +0.85 %; 22: +1.96 % → +0.87 % |
| wide-booms | -2.09 % | +0.10 % | -0.16 % | 15: +0.51 % → +0.29 %; 17: +0.11 % → -0.16 %; 22: -0.20 % → -0.33 % |
| long-front-arm | -1.82 % | +0.28 % | +0.29 % | 15: +0.82 % → +0.80 %; 17: +0.29 % → +0.28 %; 22: +0.15 % → +0.14 % |
| short-pods | -1.39 % | +1.48 % | +1.93 % | 15: +0.15 % → +0.65 %; 17: +1.46 % → +1.92 %; 22: +3.33 % → +3.83 % |
| underslung-lift | -1.83 % | +0.04 % | +0.04 % | 15: -0.05 % → -0.05 %; 17: +0.03 % → +0.03 %; 22: +0.03 % → +0.03 % |
| canted-lift | -1.83 % | +0.00 % | +0.00 % | 15: -0.02 % → -0.02 %; 17: -0.00 % → -0.00 %; 22: +0.00 % → +0.00 % |
| low-boom | -1.87 % | +1.70 % | +1.66 % | 15: +2.40 % → +2.37 %; 17: +1.70 % → +1.66 %; 22: +1.73 % → +1.69 % |
| tailboom-bars | -1.83 % | +0.10 % | +0.10 % | 15: +0.10 % → +0.08 %; 17: +0.11 % → +0.10 %; 22: +0.11 % → +0.11 % |
| collective-shaft | -1.93 % | +4.31 % | +4.20 % | 15: +5.92 % → +5.88 %; 17: +4.32 % → +4.22 %; 22: +4.88 % → +4.79 % |

WT-1 aero claim (shrink ≥ 1.5 pt): trim 2.06 pt; flown 15 m/s 2.44 pt, 17 m/s 2.06 pt, 22 m/s 1.09 pt (conditional on the swirl model, never a primary verdict).

**Pusher-wake loss on swap-pusher.** Trim: L 0 %: cruise 218.1 W (+0.00 %); L 3 %: cruise 223.2 W (+2.35 %); L 6 %: cruise 228.7 W (+4.85 %). Flown G5 with the 6 % loss vs without: +5.10 % (12 pairs); Wh/km at 17 m/s vs ref with the loss: +2.93 % (3 pairs); G6 reference plan with the loss vs ref: +2.23 %.

**swap-pusher back-tilt: 0° clip vs the primary −10° (paired Δ = 0° − primary).**

| env | pass −10° | pass 0° | back alt loss m | back time s | back Wh | touchdown m/s |
|---|---|---|---|---|---|---|
| calm | 3/3 | 3/3 | -0.2723 (3) | 0.6813 (3) | -0.1069 (3) | -0.0108 (3) |
| w180 | 3/3 | 3/3 | -0.0694 (3) | 0.4307 (3) | -0.3317 (3) | -0.1276 (3) |

**Trim-only sensitivities.**

| design | of | MTOW kg | hover Δ vs primary / ref | cruise Δ vs primary / ref | mission Δ vs primary / ref | balanced T/W | hover yaw | strike-free range | transport |
|---|---|---|---|---|---|---|---|---|---|
| outer-wing-tilt | wingtip-tilt | 8.495 | -0.98 % / +6.34 % | -0.24 % / +2.67 % | -0.32 % / +3.08 % | 1.634 | 2.57 | -15…100 | ok |
| wide-booms-cs110 | wide-booms | 8.212 | +0.53 % / +1.23 % | +0.46 % / +0.56 % | +0.45 % / +0.61 % | 1.691 | 1.51 | -15…100 | ok |
| short-pods-16x10 | short-pods | 8.081 | +5.78 % / +0.21 % | -1.73 % / -0.28 % | -0.95 % / -0.23 % | 1.566 | 1.17 | -15…100 | ok |
| prop-18x11-x070 | short-pods | 8.154 | +0.44 % / -4.85 % | +0.34 % / +1.82 % | +0.34 % / +1.08 % | 1.775 | 1.11 | -14…100 | ok |
| canted-lift-5 | canted-lift | 8.143 | -0.86 % / +0.27 % | -0.00 % / +0.00 % | -0.10 % / +0.03 % | 1.705 | 0.98 | -15…100 | ok |
| canted-lift-8 | canted-lift | 8.143 | -0.42 % / +0.71 % | -0.00 % / +0.00 % | -0.05 % / +0.08 % | 1.705 | 1.07 | -15…100 | ok |
| canted-lift-12 | canted-lift | 8.143 | +0.52 % / +1.66 % | +0.00 % / +0.00 % | +0.06 % / +0.18 % | 1.705 | 1.18 | -15…100 | ok |
| swap-pusher-b | swap-pusher | 8.040 | +1.40 % / -2.77 % | +0.36 % / -1.48 % | +0.46 % / -1.69 % | 1.652 | 1.36 | -10…100 | ok |

**short-pods decomposition (F1).** Prop effect (18x11 at x 0.70 vs ref): hover -4.85 %, cruise +1.82 %, mission +1.08 %. Placement effect (short-pods vs 18x11 at x 0.70): hover -0.44 %, cruise -0.34 %, mission -0.34 %. x 0.59 with the 16x10 vs ref: hover +0.21 %, cruise -0.28 %, mission -0.23 %.

- wingtip-tilt-fin (WT-5 fix, trim only) has no registry entry and was not run (PLAN D2 10.4): WT-5 is reported without it.
- Sensitivities are reported, never scored (PLAN §4.2).

## Diff against the generator's summary.json

720 rows compared, 720 agree, 0 disagree; 0 tool rows without a summary row, 0 summary rows (non-energy) without a tool row; 0 primary Δ values differ numerically.

- energy-class secondary rows (G1 / G2 / G5 / G6 / G7 trim tables, G8 6.5 m/s flown energy) are not re-derived: the uncertainty study gives intervals only at the design point, so they cannot be completed under §4.4 beyond the 1 % floor

## Uncertainty cross-check

Intervals re-derived from the raw draws for 70 (pair, metric) cells; largest difference to the stored summary 0.000000 pt; infeasible draw-designs 0; draws without a result for the pair 0.

