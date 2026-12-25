# Placement study: pre-registered hypotheses against the results

> Simulator results, preliminary (audit F27). Every §3.4 item of PLAN.md, judged on the flown campaign and the paired uncertainty run (results/verdicts.json) with the D4 rule clarifications; structural and rubric items on structures.md / manufacturability.json (E11 with the final flown data).

**56 items: 42 confirmed, 11 refuted, 3 inconclusive.**

Rule (§3.4, §4.4, D4 item 8): confirmed = the §4.4 class (or the measured value, for a value-only item) is on the stated side **and** the stated size bound holds on the measured Δ; refuted = either fails; inconclusive = a deciding row is not established (model domain) or was not flown. A two-sided item (no stated direction) is confirmed by any decided class when every deciding row is decided, and inconclusive when a deciding row is not established: SW-5's deciding row "G8 6.5 m/s back-transition altitude loss" is not established (model domain), so it is counted inconclusive and reported as "two-sided: findings reported", as the verdict tool counts it, while SP-4 and LA-4, whose rows are all decided, are confirmed (PLAN D5 item 3, clarified by D6 item 3). Size is checked on the measured value, not on the screening value. The verdict tool's own outcome is listed for comparison.

## Summary

| variant | items | outcomes |
| --- | --- | --- |
| `wingtip-tilt` | WT-1, WT-2, WT-3, WT-4, WT-5, WT-6, WT-7, WT-8 | 8 confirmed |
| `wide-booms` | WB-1, WB-2, WB-3, WB-4, WB-5 | 4 confirmed, 1 refuted |
| `long-front-arm` | LA-1, LA-2, LA-3, LA-4, LA-5 | 1 refuted, 4 confirmed |
| `short-pods` | SP-1, SP-2, SP-3, SP-4, SP-5, SP-6, SP-7 | 5 confirmed, 1 refuted, 1 inconclusive |
| `underslung-lift` | UL-1, UL-2, UL-3 | 3 confirmed |
| `canted-lift` | CL-1, CL-2, CL-3, CL-4 | 4 confirmed |
| `low-boom` | LB-1, LB-2, LB-3, LB-4, LB-5, LB-6 | 4 confirmed, 1 refuted, 1 inconclusive |
| `swap-pusher` | SW-1, SW-2, SW-3, SW-4, SW-5, SW-6, SW-7 | 4 refuted, 2 confirmed, 1 inconclusive |
| `tailboom-bars` | TB-1, TB-2, TB-3, TB-4, TB-5 | 4 confirmed, 1 refuted |
| `collective-shaft` | CS-1, CS-2, CS-3, CS-4, CS-5, CS-6 | 4 confirmed, 2 refuted |

| id | outcome | verdict tool | size check (D4 item 8) |
| --- | --- | --- | --- |
| WT-1 | confirmed | confirmed | met: both classes on the stated side (+2.92 % small worse, +3.37 % worse; screening +2.6 / +3.1 %) |
| WT-2 | confirmed | confirmed | met (+7.39 % vs +7.4 %) |
| WT-3 | confirmed | confirmed | met (tie is inside "better or tie"; ×2.52 vs ×2.5); yaw acceleration not computed |
| WT-4 | confirmed | confirmed | met |
| WT-5 | confirmed | confirmed | met (tie is inside "worse or tie"; point estimate 0/8 vs 5/8 on the stated side) |
| WT-6 | confirmed | confirmed | met (0.709 g < 0.8 g; below the screening 0.77 g) |
| WT-7 | confirmed | deferred to §5 | met (×2.17; whirl flagged; twist 2.08° also trips the > 2° flag) |
| WT-8 | confirmed | deferred to §5 | met (Δ −17.7) |
| WB-1 | confirmed | confirmed | met (value-only: +34.5 / +11.1 %) |
| WB-2 | confirmed | confirmed | met |
| WB-3 | confirmed | confirmed | met: every |Δ| < 1 % (0.16 / 0.69 / 0.11 %) and every class tie |
| WB-4 | confirmed | confirmed | met |
| WB-5 | **refuted** | deferred to §5 | not met for bending (falls −18 %); torsion rises |
| LA-1 | **refuted** | refuted | not met: +5.88 % is on the stated side but the paired interval includes 0, so the rule calls tie |
| LA-2 | confirmed | confirmed | met |
| LA-3 | confirmed | confirmed | met |
| LA-4 | confirmed | confirmed | met (direction; two-sided part reported) |
| LA-5 | confirmed | deferred to §5 | met (clamp bending +16.0 % vs +16 %; f1 −20.4 % vs −20 %) |
| SP-1 | confirmed | confirmed | met (−5.27 % vs −5.0 %; x-shift part |Δ| < 1 % = tie) |
| SP-2 | **refuted** | refuted | not met for cruise: +1.45 % is on the stated side but the paired interval includes 0, so the rule calls tie (D4 item 8) |
| SP-3 | confirmed | confirmed | met for both rule rows (+8.9 %, +7.2 %); the SKY3-009a warning is not reproduced |
| SP-4 | confirmed | confirmed | two-sided: any decided class is consistent |
| SP-5 | **inconclusive** | inconclusive | calm rows met (tie); 6.5 m/s rows undecided |
| SP-6 | confirmed | deferred to §5 | met |
| SP-7 | confirmed | deferred to §5 | met (not worse) |
| UL-1 | confirmed | confirmed | met (−1.02 % with the interval [−1.56, −0.61] %: small better) |
| UL-2 | confirmed | confirmed | met |
| UL-3 | confirmed | confirmed | met |
| CL-1 | confirmed | confirmed | direction met (+0.62 %); the stated size (+11 %) is not reproduced (18× smaller); yaw acceleration not computed |
| CL-2 | confirmed | confirmed | met (+1.13 %, +0.16 %) |
| CL-3 | confirmed | confirmed | met (tie) |
| CL-4 | confirmed | confirmed | met |
| LB-1 | confirmed | confirmed | met (13°) |
| LB-2 | confirmed | confirmed | met (+1.87 / +1.69 / +1.76 %) |
| LB-3 | confirmed | confirmed | met |
| LB-4 | **refuted** | deferred to §5 | not met: no whirl or 1P flag |
| LB-5 | **inconclusive** | inconclusive | calm rows and envelope tie; 6.5 m/s rows undecided |
| LB-6 | confirmed | deferred to §5 | met (+0.71, tie) |
| SW-1 | **refuted** | refuted | not met: the point values are on the stated side, but every interval includes 0 (tie) |
| SW-2 | **refuted** | refuted | not met: −4.12 % is "better", not the stated "small better" |
| SW-3 | confirmed | confirmed | met (direction; pitch smaller than stated) |
| SW-4 | confirmed | confirmed | met (+3.24 pt) |
| SW-5 | **inconclusive** | inconclusive | two-sided: findings reported |
| SW-6 | **refuted** | deferred to §5 | not met nominally (flag only under a perturbation) |
| SW-7 | **refuted** | deferred to §5 | not met |
| TB-1 | confirmed | confirmed | met (hover −0.76 %, mission −0.00 % tie via the D4 item 2 floor exemption) |
| TB-2 | confirmed | reported only | met |
| TB-3 | **refuted** | deferred to §5 | not met |
| TB-4 | confirmed | deferred to §5 | met |
| TB-5 | confirmed | confirmed | met |
| CS-1 | confirmed | confirmed | met |
| CS-2 | confirmed | confirmed | met (+9.70 %, +4.91 %: larger than screened, after the D2 shaft re-size Ø16 × 3) |
| CS-3 | **refuted** | refuted | not met: roll unchanged, yaw +37 % (wrong direction) |
| CS-4 | confirmed | confirmed | met by the rule (tie); the point estimate (3/6 vs 6/6) is on the opposite side |
| CS-5 | confirmed | confirmed | met |
| CS-6 | **refuted** | deferred to §5 | not met (worse by 11.7) |

## `wingtip-tilt`

### WT-1: confirmed

- **Pre-registered claim:** cruise (Wh/km) and reference-mission energy small worse or worse; aero claim: with E10 in both, Δ cruise shrinks by ≥ 1.5 pt (sensitivity, never primary)
- **Evidence:** whkm +2.92 % [+0.05, +9.51] % → small worse; mission +3.37 % [+0.74, +9.51] % → worse; E10 trim: Δ cruise +2.92 % → +0.86 % with swirl in both (shrink 2.06 pt); E10 flown (G5, seeds 0 / 5 / 9): Δ cruise 15 m/s +6.29 → +3.85 %, 17 m/s +2.91 → +0.85 %, 22 m/s +1.96 → +0.87 % (shrink 2.44 / 2.06 / 1.09 pt)
- **Size check:** met: both classes on the stated side (+2.92 % small worse, +3.37 % worse; screening +2.6 / +3.1 %)
- **Note:** The aero claim holds at trim level (2.06 pt ≥ 1.5 pt) and flown at the 17 m/s cruise point (2.06 pt; 2.44 pt at 15 m/s, 1.09 pt at 22 m/s), conditional on the E10 swirl model (PLAN §7.1). The flown check comes from the swirl-on cells re-flown after the E10 implementation fix (PLAN D5 item 1, results/swirl-fix.md); as first flown they were non-physical, and no flown check existed.
- **Verdict tool:** confirmed

### WT-2: confirmed

- **Pre-registered claim:** hover power worse by > 3 % (+7.4 %)
- **Evidence:** hover +7.39 % [+5.98, +10.17] % → worse
- **Size check:** met (+7.39 % vs +7.4 %)
- **Verdict tool:** confirmed

### WT-3: confirmed

- **Pre-registered claim:** G9 hover-hold limiting wind ≥ the reference; hover yaw authority ×2.5
- **Evidence:** g9 8 vs 6.5 m/s → tie; hover yaw authority 2.828 vs 1.122 (×2.52); rate-limited yaw acceleration (+40 % in the claim) not computed: no P0 field
- **Size check:** met (tie is inside "better or tie"; ×2.52 vs ×2.5); yaw acceleration not computed
- **Verdict tool:** confirmed

### WT-4: confirmed

- **Pre-registered claim:** G8 wind envelope tie or worse; roll inertia ×2.7
- **Evidence:** g8 8 vs 8 m/s → tie; Ixx 2.351 vs 0.870 kg·m² (×2.70)
- **Size check:** met
- **Verdict tool:** confirmed

### WT-5: confirmed

- **Pre-registered claim:** G12 cruise front-motor-out survival ≤ the reference; rudder / motor-out ratio 0.79; fin-fix sensitivity wingtip-tilt-fin
- **Evidence:** g12cFront 0/8 vs 5/8 → tie; g12c 6/16 vs 5/16 → tie; P0 cruise motor-out: verdict 'convert' (no feasible continue trim; ref 'continue', min fraction 1.016)
- **Size check:** met (tie is inside "worse or tie"; point estimate 0/8 vs 5/8 on the stated side)
- **Note:** The fin part (wingtip-tilt-fin) was never run (no registry entry, PLAN D2 10.4): what fixing the motor-out yaw costs is untested.
- **Verdict tool:** confirmed

### WT-6: confirmed

- **Pre-registered claim:** hover collective authority below the 0.8 g floor → flagged "limited" (0.77–0.79 g)
- **Evidence:** collective 0.709 g vs ref 0.796 g (floor 0.8 g)
- **Size check:** met (0.709 g < 0.8 g; below the screening 0.77 g)
- **Note:** The reference itself sits below the floor (0.796 g), so the flag does not separate the two designs; the wingtip value is 11 % lower.
- **Verdict tool:** value-only: direction consistent

### WT-7: confirmed

- **Pre-registered claim:** wing-root hover bending ≈ ×2, tip twist ≈ 1.8°, whirl-flutter estimate < 1.5 V_D → flagged
- **Evidence:** structures §12: root M (LC1) 40.4 vs 18.6 N·m (×2.17); tip twist 2.08°; V_wf 45.6 m/s < 1.5 V_D 67.4 m/s
- **Size check:** met (×2.17; whirl flagged; twist 2.08° also trips the > 2° flag)
- **Verdict tool:** decided by the §5 structures / rubric report

### WT-8: confirmed

- **Pre-registered claim:** manufacturability worse by ≥ 5 points
- **Evidence:** rubric 32.3 vs 50.0 (Δ −17.7)
- **Size check:** met (Δ −17.7)
- **Verdict tool:** decided by the §5 structures / rubric report

## `wide-booms`

### WB-1: confirmed

- **Pre-registered claim:** hover yaw authority +34 %, roll +11 %
- **Evidence:** yaw +34.5 %, roll +11.1 %
- **Size check:** met (value-only: +34.5 / +11.1 %)
- **Verdict tool:** value-only: direction consistent

### WB-2: confirmed

- **Pre-registered claim:** static margin +3.4 pt (F3 tail confound)
- **Evidence:** SM 18.71 vs 15.31 % (+3.40 pt)
- **Size check:** met
- **Verdict tool:** value-only: direction consistent

### WB-3: confirmed

- **Pre-registered claim:** energy, hover and cruise a tie (|Δ| < 1 %)
- **Evidence:** mission +0.16 % [+0.04, +0.27] % → tie; hover +0.69 % [+0.48, +0.90] % → tie; whkm +0.11 % [−0.02, +0.20] % → tie
- **Size check:** met: every |Δ| < 1 % (0.16 / 0.69 / 0.11 %) and every class tie
- **Verdict tool:** confirmed

### WB-4: confirmed

- **Pre-registered claim:** G9 hold ≥ the reference; G12 cruise motor-out a tie
- **Evidence:** g9 6.5 vs 6.5 m/s → tie; g12c 6/16 vs 5/16 → tie
- **Size check:** met
- **Verdict tool:** confirmed

### WB-5: refuted

- **Pre-registered claim:** wing root-joint moment rises (boom 150 mm outboard of the joint); transport 3 layers / 440 mm passes
- **Evidence:** structures §12: joint bending 33.2 vs 40.6 N·m (−18 %); joint torsion 70.0 vs 3.8 N·m (LC5b hand load now crosses the joint); joint MoS +0.70 vs +0.39; 3 layers / 440 mm
- **Size check:** not met for bending (falls −18 %); torsion rises
- **Note:** Refuted as worded for the bending moment, and the joint margin is higher, not lower. Torsion at the joint does rise ×18 and the governing wing item moves to the shear web outboard of the joint (MoS −0.37, D-E11-17 conservative envelope). The transport part is confirmed.
- **Verdict tool:** decided by the §5 structures / rubric report

## `long-front-arm`

### LA-1: refuted

- **Pre-registered claim:** moment-balanced T/W +7.8 % (better), worst corner +0.11 (better)
- **Evidence:** twBalanced +5.88 % [−0.52, +7.33] % → tie; worst corner 1.461 vs 1.380 (+0.081) → tie
- **Size check:** not met: +5.88 % is on the stated side but the paired interval includes 0, so the rule calls tie
- **Note:** The balanced T/W gain is real in the nominal model (+5.9 %, +0.081 at the worst corner) but not resolved against the CG / mass uncertainty of the paired study.
- **Verdict tool:** refuted

### LA-2: confirmed

- **Pre-registered claim:** energy a tie
- **Evidence:** mission +0.31 % [+0.18, +0.43] % → tie; hover +0.47 % [+0.05, +0.88] % → tie; whkm +0.29 % [+0.16, +0.41] % → tie
- **Size check:** met
- **Verdict tool:** confirmed

### LA-3: confirmed

- **Pre-registered claim:** hover pitch authority −7 % (Iyy +15 %)
- **Evidence:** pitch −7.3 %; Iyy 1.339 vs 1.160 (+15.4 %)
- **Size check:** met
- **Verdict tool:** value-only: direction consistent

### LA-4: confirmed

- **Pre-registered claim:** G7 hot/high balanced T/W margin improves; G12 hover motor-out two-sided
- **Evidence:** G7 40 °C / 3000 m balanced T/W +7.2 % (trim, value-only); g12h 6/16 vs 1/16 → tie
- **Size check:** met (direction; two-sided part reported)
- **Verdict tool:** confirmed

### LA-5: confirmed

- **Pre-registered claim:** front cantilever bending at the clamp +16 %; first bending frequency −20 %
- **Evidence:** structures.json: front-boom clamp bending moment, LC1 hover at max static thrust, 19.25 vs 16.60 N·m (+16.0 %); structures §12: f1 17.5 vs 22.0 Hz (−20.4 %, robust); as built 15.0 vs 18.8 Hz; tilt-arm MoS −0.26 vs −0.16
- **Size check:** met (clamp bending +16.0 % vs +16 %; f1 −20.4 % vs −20 %)
- **Verdict tool:** decided by the §5 structures / rubric report

## `short-pods`

### SP-1: confirmed

- **Pre-registered claim:** hover power better by > 3 %, attributed to the 18x11 prop; the placement (x-shift) part tie or small worse
- **Evidence:** hover −5.27 % [−8.21, −2.33] % → better; decomposition (trim): prop part −4.85 %, x-shift part with the 18x11 −0.44 %, x-shift with the 16x10 +0.21 %
- **Size check:** met (−5.27 % vs −5.0 %; x-shift part |Δ| < 1 % = tie)
- **Note:** The design verdict row reads "better"; per §2.2 #4 / F1 the placement is credited only with the x-shift part, which is a tie.
- **Verdict tool:** confirmed

### SP-2: refuted

- **Pre-registered claim:** cruise power small worse (+1.4 %); reference-mission energy a tie
- **Evidence:** whkm +1.45 % [−5.34, +7.98] % → tie; mission +0.73 % [−5.26, +6.39] % → tie; trim cruise +1.48 %
- **Size check:** not met for cruise: +1.45 % is on the stated side but the paired interval includes 0, so the rule calls tie (D4 item 8)
- **Note:** The mission part (tie) holds. The wide interval comes from the 18x11 prop-table uncertainty (component draw).
- **Verdict tool:** refuted

### SP-3: confirmed

- **Pre-registered claim:** T/W +7 % (better), balanced worst corner +0.17 (better); cell current 45 A (SKY3-009a warn)
- **Evidence:** tw +8.92 % [+5.89, +10.28] % → better; twBalancedWorst +7.18 % [+3.00, +15.20] % → better; P0 requirement warnings: ["SKY3-008"] (the reference also warns SKY3-009a)
- **Size check:** met for both rule rows (+8.9 %, +7.2 %); the SKY3-009a warning is not reproduced
- **Note:** The value-only part (a SKY3-009a cell-current warning) did not appear. The 18x11 prop draws less cell current in hover, so short-pods clears the warning that the reference carries.
- **Verdict tool:** confirmed

### SP-4: confirmed

- **Pre-registered claim:** G9 side-wind hold flagged (two-sided)
- **Evidence:** g9 6.5 vs 6.5 m/s → tie; P0 windOk true (the 10 m/s side-wind hover trim is feasible on this tree)
- **Size check:** two-sided: any decided class is consistent
- **Note:** The screening premise (an infeasible side-wind trim) did not hold, and nothing flown differs.
- **Verdict tool:** confirmed

### SP-5: inconclusive

- **Pre-registered claim:** back-transition time and altitude loss a tie (−14° clip)
- **Evidence:** G8 calm: back-transition time: tie (7.576 vs 7.604 (0 % better; spreads [7.396, 7.800] vs [7.360, 7.904] overlap)); G8 calm: back-transition altitude loss: tie (0.335 vs 0.319 (5 % worse; spreads [0.249, 0.492] vs [0.224, 0.475] overlap)); G8 6.5 m/s: back-transition time: not established (model domain) (6.843 vs 6.835 (0 % worse; spreads [3.024, 11.376] vs [2.968, 11.392] overlap)); G8 6.5 m/s: back-transition altitude loss: not established (model domain) (0.235 vs 0.259 (9 % better; spreads [0.000, 0.562] vs [0.000, 0.709] overlap))
- **Size check:** calm rows met (tie); 6.5 m/s rows undecided
- **Note:** The 6.5 m/s rows are "not established (model domain)" for every design: rotor-VRS-flagged runs change the decision when counted as failures.
- **Verdict tool:** inconclusive

### SP-6: confirmed

- **Pre-registered claim:** front boom f1 +33 %, bending reserve 2.7 → 3.5; both orderings robust ("better")
- **Evidence:** structures §12: f1 29.4 vs 22.0 Hz (+33.6 %, robust); tilt-arm MoS −0.01 vs −0.16 (RF 0.99 vs 0.84, robust)
- **Size check:** met
- **Verdict tool:** decided by the §5 structures / rubric report

### SP-7: confirmed

- **Pre-registered claim:** rubric tie or better (M claim confirmed with SP-6 better)
- **Evidence:** rubric 51.6 vs 50.0 (Δ +1.6: tie)
- **Size check:** met (not worse)
- **Note:** M claim of #4: confirmed (SP-6 better and SP-7 not worse).
- **Verdict tool:** decided by the §5 structures / rubric report

## `underslung-lift`

### UL-1: confirmed

- **Pre-registered claim:** hover power −1.0 % (download 2.19 → 1.43 %): tie or small better; P claim only on small better
- **Evidence:** hover −1.02 % [−1.56, −0.61] % → small better; trim download 2.24 → 1.45 % of W
- **Size check:** met (−1.02 % with the interval [−1.56, −0.61] %: small better)
- **Note:** P claim confirmed, by 0.016 pt over the 1 % floor (nominal −1.02 %). The interval crosses the floor, so the class is fragile.
- **Verdict tool:** confirmed

### UL-2: confirmed

- **Pre-registered claim:** mission energy a tie
- **Evidence:** mission −0.08 % [−0.13, −0.01] % → tie
- **Size check:** met
- **Verdict tool:** confirmed

### UL-3: confirmed

- **Pre-registered claim:** ground clearance 310 → 150 mm (> 50 mm); crash / rough-field rubric item worse
- **Evidence:** ground 150 mm vs 310 mm; rubric criterion 9 3.40 vs 5.00
- **Size check:** met
- **Verdict tool:** value-only: direction consistent

## `canted-lift`

### CL-1: confirmed

- **Pre-registered claim:** hover yaw authority +11 %; rate-limited yaw accel +41 %
- **Evidence:** yaw +0.62 % (fraction 1.129 vs 1.122); cant 5 / 8 / 12° trims: yaw 0.977 / 1.072 / 1.180
- **Size check:** direction met (+0.62 %); the stated size (+11 %) is not reproduced (18× smaller); yaw acceleration not computed
- **Note:** Confirmed on the literal "stated side" reading only (§4.4 size for value-only items; the tool reads it the same way). With the F7 clip the hover yaw fraction is limited by the back-tilt range (D1 item 3), not by the cant, so the selection reason of #6 (yaw authority) is not borne out. Post-hoc proposal P2 (performance.md §12) would mark it refuted.
- **Verdict tool:** value-only: direction consistent

### CL-2: confirmed

- **Pre-registered claim:** hover power +1.1 % (small worse if the interval excludes 0); mission +0.1 % (tie)
- **Evidence:** hover +1.13 % [+0.92, +1.37] % → small worse; mission +0.16 % [+0.10, +0.16] % → tie
- **Size check:** met (+1.13 %, +0.16 %)
- **Verdict tool:** confirmed

### CL-3: confirmed

- **Pre-registered claim:** G12 hover motor-out survival ≥ the reference
- **Evidence:** g12h 0/16 vs 1/16 → tie
- **Size check:** met (tie)
- **Verdict tool:** confirmed

### CL-4: confirmed

- **Pre-registered claim:** two mirrored wedge parts; ground clearance 266 mm
- **Evidence:** ground 266 mm; structures §12: 2 × cant wedge (mirrored pair)
- **Size check:** met
- **Verdict tool:** value-only: direction consistent

## `low-boom`

### LB-1: confirmed

- **Pre-registered claim:** strike-free range −28…95°, 13° more back-tilt than the clipped reference
- **Evidence:** strike-free [-28,95] vs [-15,100]; min flown tilt −28° (0 strike exposure)
- **Size check:** met (13°)
- **Verdict tool:** value-only: direction consistent

### LB-2: confirmed

- **Pre-registered claim:** hover, cruise and mission energy small worse (+1.7 % each)
- **Evidence:** hover +1.87 % [+1.58, +2.33] % → small worse; whkm +1.69 % [+1.03, +3.44] % → small worse; mission +1.76 % [+1.12, +3.29] % → small worse
- **Size check:** met (+1.87 / +1.69 / +1.76 %)
- **Verdict tool:** confirmed

### LB-3: confirmed

- **Pre-registered claim:** cruise-pose prop-to-boom clearance 18 mm (> 15 mm)
- **Evidence:** 17.5 mm
- **Size check:** met
- **Verdict tool:** value-only: direction consistent

### LB-4: refuted

- **Pre-registered claim:** taller posts → whirl-screen and 1P flags; 3 layers / 330 mm; ground 260 mm
- **Evidence:** structures §12: post K 14098 vs arm 986 N·m/rad; V_wf 82.8 m/s; resonance flags 0; 3 layers / 330 mm; ground 260 mm
- **Size check:** not met: no whirl or 1P flag
- **Note:** The Al post is far stiffer than the boom, so it does not soften the pod mount. The transport and ground-clearance parts are confirmed.
- **Verdict tool:** decided by the §5 structures / rubric report

### LB-5: inconclusive

- **Pre-registered claim:** back-transition time and altitude loss tie or small better; G8 envelope tie (P claim confirmed only if one of them calls a difference)
- **Evidence:** G8 calm: back-transition time: tie (6.811 vs 7.604 (10 % better; spreads [6.600, 6.956] vs [7.360, 7.904] disjoint)); G8 calm: back-transition altitude loss: tie (0.303 vs 0.319 (5 % better; spreads [0.211, 0.470] vs [0.224, 0.475] overlap)); G8 6.5 m/s: back-transition time: not established (model domain) (6.645 vs 6.835 (3 % better; spreads [2.896, 11.484] vs [2.968, 11.392] overlap)); g8 8 vs 8 m/s → tie
- **Size check:** calm rows and envelope tie; 6.5 m/s rows undecided
- **Note:** The P claim of #7 is not confirmed: no row calls a difference, and the only rows that could are "not established (model domain)".
- **Verdict tool:** inconclusive

### LB-6: confirmed

- **Pre-registered claim:** rubric criterion 9 better (+0.8); rubric total a tie
- **Evidence:** criterion 9 5.71 vs 5.00; total 46.6 vs 50.0 (Δ −3.4)
- **Size check:** met (+0.71, tie)
- **Note:** M claim of #7 (LB-1 with criterion 9): confirmed.
- **Verdict tool:** decided by the §5 structures / rubric report

## `swap-pusher`

### SW-1: refuted

- **Pre-registered claim:** cruise −1.4 %, mission −1.5 %, endurance +2 %: small better, confirmed only if the interval (with the pusher-wake input) excludes 0
- **Evidence:** whkm −1.83 % [−1.55, +2.72] % → tie; mission −2.00 % [−1.91, +1.95] % → tie; endurance +3.16 % [−1.56, +3.00] % → tie; pusher-wake trims: cruise +2.35 % (3 % loss), +4.85 % (6 %)
- **Size check:** not met: the point values are on the stated side, but every interval includes 0 (tie)
- **Note:** A 3 % installed pusher-wake loss alone turns the −1.8 % cruise saving into +0.5 % against the reference.
- **Verdict tool:** refuted

### SW-2: refuted

- **Pre-registered claim:** hover power small better (−2.1 %; download 1.17 %)
- **Evidence:** hover −4.12 % [−5.07, −2.93] % → better; trim download 1.18 % of W; mass −1.78 %
- **Size check:** not met: −4.12 % is "better", not the stated "small better"
- **Note:** Refuted on size only; the direction holds. The D2 re-screen with the E11 mass credit (tube −0.070 kg, harness −0.042 kg) had already moved the expectation to −4.1 % after pre-registration, but §3.4 was not updated.
- **Verdict tool:** refuted

### SW-3: confirmed

- **Pre-registered claim:** hover yaw authority +23 %, pitch +20 %
- **Evidence:** yaw +21.7 %, pitch +14.2 %
- **Size check:** met (direction; pitch smaller than stated)
- **Verdict tool:** value-only: direction consistent

### SW-4: confirmed

- **Pre-registered claim:** static margin +3.7 pt
- **Evidence:** SM 18.55 vs 15.31 % (+3.24 pt)
- **Size check:** met (+3.24 pt)
- **Verdict tool:** value-only: direction consistent

### SW-5: inconclusive

- **Pre-registered claim:** G8 envelope and back-transition altitude loss two-sided (no direction)
- **Evidence:** g8 10 vs 8 m/s → tie; G8 calm: back-transition altitude loss: worse (0.586 vs 0.319 (46 % worse; spreads [0.477, 0.726] vs [0.224, 0.475] disjoint)); G8 6.5 m/s: back-transition altitude loss: not established (model domain) (0.288 vs 0.259 (10 % worse; spreads [0.004, 0.741] vs [0.000, 0.709] overlap))
- **Size check:** two-sided: findings reported
- **Note:** A two-sided item is confirmed by any decided class when every deciding row is decided, and inconclusive when a deciding row is not established. SW-5's deciding row "G8 6.5 m/s back-transition altitude loss" is not established (model domain), so SW-5 is counted inconclusive in the tallies, as the verdict tool counts it, and reported as "two-sided: findings reported"; SP-4 and LA-4, two-sided items whose rows are all decided, are confirmed (PLAN D5 item 3, clarified by D6 item 3; post-hoc). Findings: the calm back-transition altitude loss is decided "worse" (0.586 vs 0.319 m; performance.md §3, attributed to back-tilt on the rear pair by the clip-0 sensitivity, §5.4); the G8 envelope is a tie; the 6.5 m/s row is not established (model domain).
- **Verdict tool:** inconclusive

### SW-6: refuted

- **Pre-registered claim:** ground 170 mm; front lift stub ≈ 57 Hz within 15 % of the hover 1P → resonance flag; 11 pieces / 344 mm
- **Evidence:** structures §12: front stub 55.3 Hz vs lift hover 1P 66.2 Hz → no nominal flag (1.7 % below the band edge; flagged at tube stiffness ×1.2: marginal); 11 pieces / 344 mm; ground 170 mm
- **Size check:** not met nominally (flag only under a perturbation)
- **Note:** Refuted for the nominal flag but marginal: the flag appears under the ±20 % tube perturbation. The clearance and transport parts are confirmed.
- **Verdict tool:** decided by the §5 structures / rubric report

### SW-7: refuted

- **Pre-registered claim:** rubric better by ≥ 5 points (M claim)
- **Evidence:** rubric 51.2 vs 50.0 (Δ +1.2: tie, not robust in sign)
- **Size check:** not met
- **Note:** M claim of #8 refuted.
- **Verdict tool:** decided by the §5 structures / rubric report

## `tailboom-bars`

### TB-1: confirmed

- **Pre-registered claim:** energy a tie (hover −0.5 %, download 2.19 → 1.60 %)
- **Evidence:** mission −0.00 % [−0.11, +0.20] % → tie; hover −0.76 % [−1.29, −0.09] % → tie; trim download 2.24 → 1.63 % of W
- **Size check:** met (hover −0.76 %, mission −0.00 % tie via the D4 item 2 floor exemption)
- **Verdict tool:** confirmed

### TB-2: confirmed

- **Pre-registered claim:** static margin a tie (15.4 %)
- **Evidence:** SM 15.33 vs 15.31 % (+0.02 pt)
- **Size check:** met
- **Verdict tool:** reported

### TB-3: refuted

- **Pre-registered claim:** manufacturability better by ≥ 5 points
- **Evidence:** rubric 50.9 vs 50.0 (Δ +0.9: tie)
- **Size check:** not met
- **Note:** M selection claim of #9 refuted.
- **Verdict tool:** decided by the §5 structures / rubric report

### TB-4: confirmed

- **Pre-registered claim:** rear rotor stub ≈ 68 Hz in the 1P band → resonance flag
- **Evidence:** structures §12: rear stub 66.2 Hz (1P of lift-R) → flagged
- **Size check:** met
- **Verdict tool:** decided by the §5 structures / rubric report

### TB-5: confirmed

- **Pre-registered claim:** hover yaw authority +10 %
- **Evidence:** yaw +10.2 %
- **Size check:** met
- **Verdict tool:** value-only: direction consistent

## `collective-shaft`

### CS-1: confirmed

- **Pre-registered claim:** tilt actuators 2 → 1, calibrations 2 → 1
- **Evidence:** tilt servos 1 vs 2
- **Size check:** met
- **Verdict tool:** value-only: direction consistent

### CS-2: confirmed

- **Pre-registered claim:** hover power worse (+5.0 %, > 3 %), mission energy worse (+3.2 %)
- **Evidence:** hover +9.70 % [+8.07, +14.08] % → worse; mission +4.91 % [+3.58, +8.08] % → worse; whkm +4.30 % [+2.96, +7.60] % → worse
- **Size check:** met (+9.70 %, +4.91 %: larger than screened, after the D2 shaft re-size Ø16 × 3)
- **Verdict tool:** confirmed

### CS-3: refuted

- **Pre-registered claim:** hover roll authority −21 %, yaw −4 %
- **Evidence:** roll +0.3 %, yaw +36.8 %
- **Size check:** not met: roll unchanged, yaw +37 % (wrong direction)
- **Note:** The 15° rear and 6° front cants add thrust-vectored yaw. Roll comes from differential thrust, which the shared tilt does not change. The −21 % came from the allocate:false screening approximation, which also removed collective tilt.
- **Verdict tool:** value-only: direction NOT consistent

### CS-4: confirmed

- **Pre-registered claim:** G14 tilt jams: transition-phase survival per jam ≥ the reference; rate-weighted exposure N_tilt × (1 − survival) reported
- **Evidence:** g14TransitionJam 3/6 vs 6/6 → tie; exposure 0.50 vs 0.00 (N_tilt 1 vs 2) → tie; G14 tilt-jam cases: not established (model domain) (6/12 vs 12/12: Wilson [25 %, 75 %] vs [76 %, 100 %] disjoint)
- **Size check:** met by the rule (tie); the point estimate (3/6 vs 6/6) is on the opposite side
- **Note:** Confirmed only because 6 runs per design cannot resolve 3/6 against 6/6. Over all four jam phases the shared jam loses 6 of 12 runs against none for the reference (the cruise and back jams are common-mode: both pods freeze). That row is "not established (model domain)", and the rate-weighted exposure is 0.50 vs 0.
- **Verdict tool:** confirmed

### CS-5: confirmed

- **Pre-registered claim:** G9 hold a tie or worse
- **Evidence:** g9 6.5 vs 6.5 m/s → tie
- **Size check:** met
- **Verdict tool:** confirmed

### CS-6: refuted

- **Pre-registered claim:** rubric better by ≥ 5 points (the selection claim)
- **Evidence:** rubric 38.3 vs 50.0 (Δ −11.7: worse)
- **Size check:** not met (worse by 11.7)
- **Note:** #10's reason for selection is refuted. The rubric is worse, not better.
- **Verdict tool:** decided by the §5 structures / rubric report

## Post-hoc proposal affecting this table (not applied)

P2 (performance.md §12): a factor-2 size band for value-only items would refute CL-1 (yaw +0.62 % against the stated +11 %). Totals as pre-registered: 42 / 11 / 3; with P2: 41 / 12 / 3.
