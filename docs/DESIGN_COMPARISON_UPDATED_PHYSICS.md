# Sky 3-1 design comparison on the corrected physics: tilt-2p2, quadplane, tailsitter-quad

> **Status: current** comparison of the three main designs (as of 2026-12-25, code `4fc7756`; campaign flown 2026-12-24). It supersedes the first comparison, [DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md). A separate study of where to put the four motors of the tilt-2p2 is in [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md). *Erratum 2026-12-26:* the tilt-2p2 paragraph below said "the tailsitter needs 11 % less energy" with unfaired legs; the energies (219.2 against 196.7 Wh, table in section 1.3) mean tilt-2p2 needs 11.4 % more, i.e. the tailsitter needs 10.3 % less. The sentence is corrected; no other result changed.

**Tilt-2p2 (main design: two front tilt rotors, two rear lift rotors).** Pros: the lowest nominal mission energy (188.0 Wh against 190.2 / 196.7 Wh) and the highest static thrust-to-weight (T/W 1.83), which makes it the only design without a hard requirement failure (SKY3-009a is a warning: 1.75 at the landing state). It cruises on its control surfaces, and a jammed tilt servo did not stop a single mission. Cons: two tilt mechanisms; the highest hover power (1117 W), so the shortest hover-only time (14.2 min); short nose-up pitch authority at the end of conversion (0.63 of the requirement); and the loss of the aircraft on any rear-rotor failure (0 safe landings in 32). Its energy lead is inside the parameter uncertainty and, against the tailsitter, holds **only if its skid gear is faired** (about 0.0025 m² drag area): with the drawn legs unfaired, tilt-2p2 needs 11 % more energy than the tailsitter (the tailsitter needs 10 % less). Its landings in wind sit at the edge of the rotor model's vortex-ring region, so most wind comparisons are "not established (model domain)".

**Quadplane (four fixed lift rotors plus a separate pusher).** Pros: no tilting parts, so it is the simplest to build, tune and repair, with the most mature autopilot support; the best hover hold in wind (10 m/s without a gust, against 8 / 6.5 m/s; not established) and the best moment-balanced T/W (1.74); and a pusher failure is harmless (16 of 16 landed safely). Its energy ties tilt-2p2 at the design point and across payload, mass growth, pack and airframe size; tilt-2p2 is ahead only in 13–14 m/s cruise, and the quadplane is more than 3 % ahead of tilt-2p2 on hover-only time and on the isothermal-pack −10 °C endurance rows (where the tailsitter is best or tied best; with the self-heating pack they tie). Cons: static T/W 1.76 fails SKY3-009a, and a coarser pusher pitch (the only prop change the sweep tried) cannot fix it; hover yaw authority is 0.61 of the requirement (0.45 cold and at low charge); it exceeded the 2.5 g load limit most often (58 runs, mostly in 10–12 m/s wind); and any lift-rotor failure lost the aircraft. The landing-gear condition is tighter than for tilt-2p2: it matches the tailsitter's mission energy at a gear drag area of 0.0042 m², only 1.7 times the budget.

**Tailsitter-quad (four-rotor flying wing that hovers nose-up).** Pros: no booms, tail or tilt mechanisms and only two servos; it is 0.83–0.84 kg lighter, has the lowest hover power (980 W; the one power difference to tilt-2p2 that survives the uncertainty study) and the least drag at high speed (3.5–6.1 % less energy per km at 19–24 m/s). The audited physics made its back transition pass far more often (22 instead of 7 passes in 44 comparable cells; the corrected stall aerodynamics explain 9 of the 15 gains), and its landings rarely trip the vortex-ring gate. Cons: it fails most transitions in wind on its own mission criteria (9 of 30 at 6.5 m/s against 30 of 30 for the other two) and fails two hard requirements (static T/W 1.77; one gust-hold run drifted 4.08 m against the 4 m limit). In cruise it has an unstable speed–pitch mode (doubling time 0.56 s) and needs differential thrust for yaw; no motor failure was survivable (0 of 64); and its static margin is narrow (7.2 %) and negative at 3 kg payload. Its 4.7 % energy deficit at the design point is inside the parameter uncertainty and reverses if the other two fly with unfaired gear.

---

## 1. Scope and caveats

**What was run.** Campaign-3 re-flew the design comparison on the audited physics. It has 2,924 run records (2,921 first-stage runs and 3 flown mission plans, 0 errors) in 17 scenario groups (G1–G17), scored on 156 pre-registered decision rows plus 11 reported (not scored) rows. Seeds: G8 0 / 5 / 9 / 101 / 211 / 307, G9 0 / 5 / 101 / 401, every other flown group 0 / 5 / 9. Wall time 2 h 23 min 41 s on 3 workers (7.12 CPU-hours). Code-version tag `campaign-3-ff53b23bee4c`; the results were generated on git `d51dd7e` plus the uncommitted campaign-3 files, and the code is published in commit `c907801`. Report date 2026-12-24. A separate attribution chain (a 1,613-run re-flight of the old grid with the old parameters, plus three re-scorings) separates the causes of every changed row ([campaign-updated/CHANGES.md](campaign-updated/CHANGES.md)).

**How to read it.** Values are listed **tilt-2p2 / quadplane / tailsitter** unless stated. The vocabulary is the previous report's:
- **decisive**: the pre-registered rule separates the designs (rates: non-overlapping 95 % Wilson intervals; energy, power, endurance and range: more than 3 %; continuous robustness metrics: more than 25 % and disjoint seed spreads; envelopes: 2 grid steps, or 1 step with disjoint intervals), and under D-G1 the decision holds both ways;
- **tie**: the rule cannot separate them;
- **not established (model domain)**: the decision changes when the runs whose only problem is the rotor-model-domain flag are counted as failures instead of passes (lead decision D-G1, section 1.5).

Source numbers are in [campaign-updated/summary.md](campaign-updated/summary.md), [campaign-updated/tables.md](campaign-updated/tables.md), the trade study ([trade-study/results.md](trade-study/results.md)), the uncertainty study ([uncertainty/results.md](uncertainty/results.md)) and the parameter set ([PARAMETER_SET.md](PARAMETER_SET.md)). Section 6 explains the method.

### 1.1 What changed in the simulator, and why it matters

The independent physics audit ([PHYSICS_AUDIT.md](PHYSICS_AUDIT.md)) listed 29 findings; the response ([PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md)) fixed or bounded them. The changes that move this comparison:

| change (audit finding) | what it does | effect on the comparison |
|---|---|---|
| Coupled pack / bus / ESC solve (F01) and battery limits (F02) | power at full throttle comes from one consistent electrical solution; over-current, voltage floor and cutoff are enforced | T/W and cold-weather limits are now physical; battery-limit violations fail a run |
| Conserved-charge battery semantics (F19) | the open-circuit voltage follows the charge drawn, not a temperature-derated state of charge | removed a cold-pack artefact that cost tilt-2p2 and the quadplane about 6 min and the tailsitter 3 min at −10 °C; the tailsitter's old −10 °C win was this artefact |
| Rotor tables, validity flags and the vortex-ring (VRS) exposure gate (F10, F13, F29) | refined blade-element tables; runs outside the rotor model's validated domain are flagged DOMAIN | about half of the tilt-2p2 and quadplane runs carry the VRS flag, almost all from landings in wind (section 1.5) |
| Dynamic stall, flap-dependent stall and downwash lag (F15; constants uncalibrated) | the wing separates and recovers with lag, and flaps or elevons shift the stall angle | the tailsitter's back transition passes the stall-at-speed check far more often |
| Moving CG, inertia and assembly momentum (F07); nacelle drag pose (F05) | tilting parts move the CG and carry angular momentum; nacelle drag turns with the nacelle | tilt-2p2 static margin 14.4 → 15.3 %; small power changes |
| Measured-signal wind estimator (F24) with PX4-style reset handling (D-G7) | the controller no longer sees the true wind | crosswind front transitions cost more energy for tilt-2p2 and the quadplane |
| Loaded tilt servos (F22), servo faults (F28), authority screening (F16) | hinge moments load the servos; servo jams and slow-downs can be injected; attainable moments are checked against requirements | new groups G14 and G17 |
| Cruise control on surfaces (`control.fwDiffThrust: 'auto'`) | in airplane mode the surfaces make the moments; differential thrust only where it is the only or the better effector | see section 3.11 |
| Flap-aware stall reference for the tiltwing (D-G17) | the controller's stall margin follows the plant's flap-dependent stall | tiltwing only; not part of this comparison |

**Why it matters.** The physics and control fixes alone (old parameters, old scoring) changed 28 of the 144 old decision rows. They did not change the calm-air energy order. What moves the picture most is the parameter set the comparison runs at (section 1.2) and how flight results are scored (section 1.5). The fixes also cost speed: physics wall time per simulated second rose by 30–48 % in the review; after a result-preserving speed-up it is 89 / 66 / 65 ms against 70 / 57 / 58 ms on the old code (results bit-identical).

### 1.2 The best-estimate parameter set and its large effect on absolute numbers

Lead decision D-G2 replaced the builder's nominal values with one best-estimate set for every design ([PARAMETER_SET.md](PARAMETER_SET.md)):
- Oswald efficiency of the main wing 0.80 → 0.87 (tilt-2p2, quadplane) and of the tailsitter wing 0.78 → 0.91, from an independent lifting-line calculation;
- fully turbulent skin friction on the fuselage pods (pod drag area ×1.49; tailsitter pod ×1.70);
- MN501-S winding resistance from the per-variant listing: KV360 31 → 45 mΩ (all tilt-2p2 motors, the quadplane's lift motors), KV300 45 → 63 mΩ (all tailsitter motors);
- battery CG re-balanced by moving the pack (no re-sizing).

At the design point (1.5 kg payload, 6S4P, 15 °C, sea level), old value in brackets:

| metric | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| hover power (W) | 1117 (1092) | 1060 (1040) | 980 (958) |
| cruise power (W) | 222.5 (218.2) | 226.9 (224.3) | 236.7 (233.8) |
| reference-mission energy (Wh) | 188.0 (184.3) | 190.2 (187.9) | 196.7 (194.1) |
| endurance, SKY3-001 (min) | 65.8 (67.5) | 65.4 (66.5) | 63.7 (64.9) |
| static T/W | 1.829 (1.901) | 1.756 (1.815) | 1.770 (1.841) |
| moment-balanced static T/W | 1.705 (1.754) | 1.737 (1.796) | 1.696 (1.752) |
| MTOW (kg) | 8.143 | 8.160 | 7.318 |
| static margin (% MAC) | 15.31 | 13.95 | 7.18 |
| stall speed (m/s) | 11.38 | 11.56 | 13.13 |

The parameter set lowers static T/W by 0.06–0.07, through the higher winding resistance, and puts the quadplane and the tailsitter below the 1.8 requirement. The evidence behind the set is preliminary: the parameter engineer could read web-search summaries only (direct downloads were blocked), and every changed value still needs a bench or flight measurement (section 4).

### 1.3 Parameter-set sensitivity: which conclusions depend on it

Reference-mission energy (Wh) and SKY3-001 endurance (min) for the parameter sets the review compared ([PARAMETER_SET.md](PARAMETER_SET.md) §7):

| parameter set | energy, Wh | energy order (gap to best) | endurance, min | endurance order |
|---|---|---|---|---|
| old builder nominal | 184.3 / 187.9 / 194.1 | tilt-2p2 > quadplane (+1.9 %) > tailsitter (+5.3 %) | 67.5 / 66.5 / 64.9 | tilt-2p2 > quadplane > tailsitter |
| engineer's set (before the review) | 187.0 / 190.0 / 195.7 | tilt-2p2 > quadplane (+1.6 %) > tailsitter (+4.7 %) | 66.3 / 65.6 / 64.2 | same |
| **final best estimate (used here)** | **188.0 / 190.2 / 196.7** | tilt-2p2 > quadplane (+1.2 %) > tailsitter (+4.7 %) | **65.8 / 65.4 / 63.7** | same |
| all old-registry medians | 217.9 / 230.0 / 221.3 | tilt-2p2 > tailsitter (+1.5 %) > quadplane (+5.5 %) | 54.1 / 51.5 / 54.7 | tailsitter > tilt-2p2 > quadplane |
| all new-registry medians | 188.1 / 190.4 / 196.6 | tilt-2p2 > quadplane (+1.2 %) > tailsitter (+4.5 %) | 65.7 / 65.3 / 63.7 | tilt-2p2 > quadplane > tailsitter |
| new medians + 30 s extra hover | 197.4 / 199.2 / 204.8 | tilt-2p2 > quadplane (+0.9 %) > tailsitter (+3.8 %) | 63.1 / 62.9 / 61.6 | same |
| final + skid gear 0.005 m² (four bare Ø10 mm legs) | 195.9 / 199.8 / 196.7 | tilt-2p2 > tailsitter (+0.4 %) > quadplane (+2.0 %) | 62.7 / 61.9 / 63.7 | tailsitter > tilt-2p2 > quadplane |
| final + skid gear 0.0121 m² (drawn legs, unfaired) | 219.2 / 228.3 / 196.7 | tailsitter > tilt-2p2 (+11.4 %) > quadplane (+16.0 %) | 55.3 / 53.3 / 63.7 | tailsitter > tilt-2p2 > quadplane |

What depends on the parameter set:
- **Absolute endurance and energy.** Endurance moves by more than 11 min between plausible sets (65.8 against 54.1 min for tilt-2p2). Every set still clears the 45-min requirement (SKY3-001) at 15 °C.
- **Thrust margins.** The SKY3-009a verdicts (section 2.3) follow the winding resistance.
- **The tilt-2p2 against quadplane energy order is not settled.** The engineer's declined parameter shifts favour tilt-2p2 by about 7.9 Wh, the tilt hardware mass favours the quadplane by 1.4 Wh, and the nominal gap is 2.2 Wh. Only drag measurements of the pod, nacelles, stopped and indexed props and gear can settle it. The landing gear does not decide this pair, because both carry the same gear.
- **The tailsitter's energy deficit depends on the gear** (section 1.4). It is larger than every declined shift in its favour (8.8 Wh against 7.3 Wh together), but not larger than the gear uncertainty.
- **What does not depend on it:** the tailsitter's lower hover power and mass, and its higher stall speed. The flown robustness rankings depend on it only a little: the parameter set changed 21 rows, 15 of them energy rows within a few points of the 3 % floor, but also 6 flown or continuous rows (G4 span −0.3 m, G8 12 m/s, where tilt-2p2's rate win first appeared, G8 6.5 m/s altitude loss, G9 6.5 m/s + 6 m/s gust hold, G10 moderate-turbulence altitude loss, G11 degraded sensors; [campaign-updated/CHANGES.md](campaign-updated/CHANGES.md)).

### 1.4 Landing-gear drag: a design condition for every energy conclusion against the tailsitter

![Landing-gear drag and reference-mission energy](campaign-updated/figures/gear-drag-sensitivity.svg)

*Figure added for this report (not produced by the campaign script); data from [PARAMETER_SET.md](PARAMETER_SET.md) §11.3.*

The default skid gear of tilt-2p2 and the quadplane (0.0025 m² drag area) is a drag **budget**, not a specified gear. The builder's own 3-D geometry draws four Ø12 mm legs 0.23 m long; unfaired, these would be 0.0121 m², 4.9 times the budget. The tailsitter lands on its fin-tip pads (0.0005 m²) and is unaffected.

- At the budget: 188.0 / 190.2 / 196.7 Wh, tailsitter last (+4.7 %).
- With four bare Ø10 mm legs (0.005 m²): 195.9 / 199.8 / 196.7 Wh. tilt-2p2 leads the tailsitter by only 0.4 %, and the quadplane falls behind the tailsitter.
- With the drawn legs unfaired (0.0121 m²): 219.2 / 228.3 / 196.7 Wh. The tailsitter is best by 11.4 % (tilt-2p2) and 16.0 % (quadplane); its endurance is 63.7 min against 55.3 / 53.3 min.
- Break-even: tilt-2p2 equals the tailsitter at 0.0053 m² (2.1 times the budget), the quadplane at 0.0042 m² (1.7 times, just above the uncertainty registry's top value of 0.004 m²).

**Consequence:** every energy, endurance, range or Wh/km conclusion in this report that puts tilt-2p2 or the quadplane ahead of the tailsitter holds only if their landing gear is faired or otherwise kept at about 0.0025 m² (for example streamlined struts or short skids). The team should treat that as a design requirement. This report marks the affected rows with "(gear condition)".

### 1.5 Scoring: lead decisions D-G1 and D-G1b

**D-G1.** A flown run succeeds when it meets its pre-registered criterion (the `validate.js` mission criteria, a hold within 2 m, or a safe landing) **and** has no operational-limit violation (battery over-current, voltage floor, cutoff, temperature, brown-out; servo overload; tilt prop strike; the 2.5 g structural load factor) **and** no numerical or solver failure. A run whose only problem is a rotor-model-domain flag (**DOMAIN-only**) is scored on its criterion. Every decision is then taken twice, with the DOMAIN-only runs counted as passes and as failures. If the two readings differ, the row reads **not established (model domain)** and is left out of the scoreboard. Status counts, operational-limit exposure and VRS exposure are reported rows.

**D-G1b (the VRS gate).** A rotor is flagged when its descent ratio, time-averaged over 20 rotor revolutions (at most 2 s), stays inside the modelled vortex-ring band for more than 1 weight-second; 20 revolutions is the wake build-up time in the cited sources (Stack, Caradonna and Savas, JAHS 50(3), 2005; Johnson, NASA/TP-2005-213477). The 50-revolution average is a sensitivity; the instantaneous exposure and the Johnson-core exposure (descent ratio −0.45 to −1.5) are diagnostics. The landing descent stays at 1 m/s for every design.

![Flown runs by result status](campaign-updated/figures/run-status.svg)

*Figure added for this report; data from [campaign-updated/summary.md](campaign-updated/summary.md) (header) and the sanity audit in [campaign-updated/README.md](campaign-updated/README.md).*

| design | flown | pass | operational limit | mission fail | model domain (DOMAIN-only) | mission criteria met | D-G1 pass | runs with any limit violation |
|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 997 | 405 | 8 | 69 | 515 (431) | 851 | 836 | 43 |
| quadplane | 941 | 390 | 6 | 119 | 426 (374) | 773 | 764 | 67 |
| tailsitter | 845 | 348 | 3 | 460 | 34 (14) | 365 | 362 | 37 |

The status column shows the highest-precedence reason only; a run with a domain flag and a limit violation reads "model domain" and still fails D-G1.

**What the VRS flag means here.** Every DOMAIN flag but one (a tailsitter negative-thrust flag) is the VRS gate. Counting every flown run with a non-zero mean wind, 472 of 687 tilt-2p2 runs, 423 of 663 quadplane runs and only 27 of 615 tailsitter runs have the model-domain status; in still air 43 of 310, 3 of 278 and 7 of 230 (counted from `results.jsonl`). Re-flights of the landing in a steady 6.5 m/s head wind show why:

| design | body pitch in the descent | rotor thrust / weight | 20-rev descent ratio per rotor | edgewise ratio μ/λh | VRS weight-seconds (gate 1.0) |
|---|---|---|---|---|---|
| tilt-2p2 | 0.5° | 0.63 | −0.18 … −0.23 | 1.15–1.48 | 2.01 |
| quadplane | 0.5° | 0.64 | −0.18 … −0.24 | 1.18–1.50 | 1.65 |
| tailsitter | 81° (leans 9° into the wind) | 0.99 | +0.01 | 1.07–1.15 | 0.00 |

In a head wind the level wing of tilt-2p2 and the quadplane carries about a third of the weight during the descent. The rotors unload, their induced velocity falls, and the same 1 m/s descent becomes a larger fraction of it, right at the onset of the modelled band. The tailsitter leans its rotor axes into the wind, which gives climb-like inflow, and its rotors carry the whole weight. Disk loading is similar for all three (109–122 N/m²), so it is not the reason.

**How strong the flag is.** The flagged runs sit at the edge of the band, not in the vortex-ring core: Johnson-core exposure above 1 weight-second occurs in only 28 / 20 / 4 runs. Inside the band the rotor model switches to an empirical inflow curve, so power and thrust there carry low confidence; the flag does not say that the aircraft would have crashed. The gate's edgewise cut-off (μ/λh 1.5) is on the conservative side of published boundaries. The answer is a validated VRS model or a landing-profile study, not a looser gate (campaign [README](campaign-updated/README.md)). All 29 not-established rows come from this gate.

### 1.6 Still no hardware validation, and other limits that remain

- **No bench or flight data from team hardware.** Every number is a simulator output flown by this project's own controller (not PX4 or ArduPilot). Prop maps, motor constants, drag build-up and masses are estimates.
- **Preliminary parameter evidence** (section 1.2): web-search summaries only.
- **F15 constants are uncalibrated.** Dynamic stall and flap-dependent stall decide part of the tailsitter's improvement (section 3.13).
- **Multiple trim equilibria in the transition-onset corridor.** Trim now restarts from several points and returns the lowest-power feasible solution, but isolated onset-corridor speeds keep genuine multiple equilibria: a ±0.2 K ambient sweep moves trim power by 3.8 % (tilt-2p2 at 9 m/s), 4.3 % (Osprey at 10 m/s) and 5.7 % (tilt-quad at 11 m/s), and the cheapest branch found is not guaranteed to be the global optimum ([verification/convergence.md](verification/convergence.md)).
- **Numerical items left open** in the convergence study: peak electrical transients do not converge monotonically with the time step (quadplane hover-gust bus voltage −0.34 V and peak current +7.8 % at 1 ms; tailsitter maximum rpm ±2.9 %), and the tailsitter's gear contact gives spurious body rates. Energies converge to within 0.15 % at the 2 ms step.
- **Not modelled:** structural strength and aeroelasticity (F27), rotor–rotor and rotor–wing interference beyond a registry range (F12), dynamic inflow (F13), fault detection and fault-tolerant control, a weathervane hover mode.
- **Landing descent rate fixed at 1 m/s.** A slower or angled descent might take tilt-2p2 and the quadplane out of the VRS band; that was not flown.

### 1.7 Uncertainty study in one paragraph

512 Latin-hypercube draws over 81 parameter dimensions, centred on the best-estimate set, with shared inputs paired across designs ([uncertainty/results.md](uncertainty/results.md)). **Every pairwise difference in reference-mission energy, endurance (15 °C and −10 °C) and cruise power is inconclusive** (the 90 % interval includes zero). Only three kinds of difference are resolved, all involving the tailsitter: its lower hover power against tilt-2p2 (−137 W, 90 % interval [−240, −42] W), its lower take-off mass (0.83–0.84 kg less than either), and its higher stall speed (+1.75 and +1.56 m/s). A 256-draw replicate on seed 27 gives the same 27 verdicts. Section 4 has the details.

---
## 2. Bottom line

![Winner by scenario row](campaign-updated/figures/winner-matrix.svg)

**Scoreboard over all 156 decision rows:** tilt-2p2 **2 wins / 107 ties**, quadplane **0 / 106**, tailsitter **15 / 71**, **29 rows not established (model domain)**, 127 decided, plus 11 reported rows that are not scored. No energy-type win survives the uncertainty study for any design ("unc.-robust" wins: 0 / 0 / 0). The tailsitter's 15 wins are in fast cruise and range (G5, 7 rows), three mission-plan rows (G6: the 22 m/s dash, and hover-only time warm and cold), cold flight at altitude (G7, 3 rows) and pack heating (G13, 2 rows). The 2 tilt-2p2 wins are 13 m/s cruise (G5) and the transition success rate in 12 m/s wind (G8). Rows are not weighted, so read the findings and the group tables, not the totals.

### 2.1 Most significant findings

**1. The energy order is unchanged, but no energy difference is established, and the tailsitter comparison depends on the landing gear.**
- Evidence: reference mission 188.0 / 190.2 / 196.7 Wh; endurance 65.8 / 65.4 / 63.7 min. Paired 90 % intervals of the uncertainty study: quadplane − tilt-2p2 +2.2 Wh [−17.5, +24.5], tailsitter − tilt-2p2 +8.8 Wh [−11.2, +29.4], tailsitter − quadplane +6.6 Wh [−17.2, +27.8]. P(rank 1) on energy: 50 / 36 / 15 %.
- In the campaign, tilt-2p2 and the quadplane tie on every payload, mass-growth, battery and airframe-size energy row (0.4–2.8 % apart). The tailsitter is outside the 3 % band on most of those rows (3.4–7.8 % behind on payload and mass growth), which the rule counts against it, but its deficit is inside the uncertainty interval.
- (gear condition) With unfaired gear legs on tilt-2p2 and the quadplane, the tailsitter has the lowest energy (section 1.4).
- **Confidence: low** for any energy or endurance ranking. All three meet the 45-min endurance requirement with large margin in every parameter set tried.

**2. Three differences survive the uncertainty: the tailsitter hovers on less power, is lighter, and has a higher stall speed.**
- Evidence: hover power −137 W against tilt-2p2 [−240, −42] (P(rank 1) for hover 0 / 9 / 91 %); take-off mass −0.825 kg [−1.116, −0.541] and −0.842 kg against the quadplane; stall speed +1.75 m/s [+1.06, +2.50] and +1.56 m/s against the quadplane.
- What follows from them: hover-only time 14.2 / 15.0 / 16.2 min (tailsitter decisive, 8.1 %); the hover-heavy inspection plan is a tailsitter-quadplane tie; at 13 m/s the tailsitter cannot cruise (below its stall speed) and tilt-2p2 wins by 3.8 %; at 19–24 m/s the tailsitter needs 3.5–6.1 % less energy per km.
- **Confidence: high** for hover power, mass and stall speed; **medium** for the cruise-speed wins, which sit 0.5–3 points above the 3 % floor and are not robust to the uncertainty.

**3. Only tilt-2p2 meets the hard requirements at the design point, and only just.**
- Evidence ([trade-study/results.md](trade-study/results.md), [TRADE_STUDY.md](TRADE_STUDY.md)): SKY3-009a (static T/W ≥ 1.8) is a warning for tilt-2p2 (1.83 at take-off, 1.75 at the landing state) and a hard fail for the quadplane (1.76) and the tailsitter (1.77). The tailsitter also fails SKY3-009b (one gust-hold run drifted 4.08 m against the 4 m limit). Requirement counts (pass / warn / fail / not evaluable): 11 / 2 / 0 / 8, 11 / 1 / 1 / 8, 10 / 1 / 2 / 8.
- The cause is the higher, per-variant listed MN501-S winding resistance (section 1.2). The uncertainty study gives P(T/W ≥ 1.8 at 15 °C) = 59 / 36 / 39 % and only 5 / 2 / 4 % at the worst temperature corner. A prop-pitch sweep, which only made the airplane-mode thrust props coarser (×1.00–×1.50), finds a tilt-2p2 pitch (×1.17) with T/W 1.81 at 180 Wh. It cannot help the quadplane, whose swept prop is the pusher (no hover thrust; T/W stays 1.76), and coarser pitch lowers the tailsitter's T/W (1.77 → 1.61). Finer pitch, other lift props and other motors were not studied.
- **Confidence: medium.** The verdicts hinge on motor resistance and prop data that a bench test (audit item 2) would settle.

**4. In wind, the tailsitter is the weakest design on its own mission criteria, but the comparison is "not established (model domain)" at 5–8 m/s.**
- Evidence (G8, six seeds): at 6.5 m/s the mission criteria are met in 30/30, 30/30 and 9/30 runs. Most tilt-2p2 and quadplane landings in wind enter the time-averaged VRS gate; counting those runs as failures gives 2/30, 1/30 and 6/30. Pooled over 0–6.5 m/s: 96/96, 96/96 and 57/96 D-G1 passes; 31, 31 and 50 of 96 with DOMAIN-only runs as failures.
- Established rows: at 10 m/s tilt-2p2 and the quadplane tie (25/30, 16/30) and the tailsitter passes none; at 12 m/s tilt-2p2 wins (18/30, 4/30, 0/30; fragile across the attribution steps). The tailsitter climbed away (kept climbing while trying to hover, up to 3.6 km) in 27 G8 and 42 G9 runs at 8–12 m/s.
- The tailsitter's failures are understood: 20 of its 30 probe-baseline failures fail only the stall-at-speed check of the back transition and all of them landed safely; no existing tuning parameter helps (section 3.15).
- **Confidence:** the tailsitter's weakness in wind is consistent across G8–G11, G14, G16 and the probe. Whether tilt-2p2 and the quadplane keep their landing success in wind outside the rotor model's validated domain is open. Settling it needs a validated VRS model or a landing-profile study (section 4).

**5. Motor failures: the tailsitter never survives one, tilt-2p2 survives some tilt-rotor failures, and the quadplane survives pusher failures only.**
- Evidence (G12, D-G1 safe landings): pooled 14/64, 16/80 and 0/64 (tilt-2p2 and quadplane tie). All 14 tilt-2p2 safe landings followed a tilt-rotor failure (0 of 32 rear lift-rotor failures). All 16 quadplane safe landings followed a pusher failure (16 of 16); none of its 64 lift-rotor failures. The tailsitter lost the aircraft in all 64 failures.
- In cruise, the trim says tilt-2p2 could continue on one tilt rotor (minimum authority 1.01), but in closed loop none of the 8 cases continued: 5 aborted to hover, 3 crashed while wing-borne, and 4 landed safely. With 50 % blade-area loss every design landed, but load-limit exceedances leave tilt-2p2 and the quadplane at 14/16 and 19/20 D-G1 passes in hover (rows not established by the gate).
- None of the designs has fault detection or fault-tolerant control in this simulator, so these numbers describe inherent tolerance only. **Confidence: medium.**

**6. Servo faults are mostly survivable, but the tailsitter's two elevons are single points for completing a mission.**
- Evidence (G14): safe landings 212/216, 140/144 and 60/64 pooled (not established by the gate; jams in cruise and in the back transition are ties). A tailsitter elevon jam in the front transition gave 0 of 12 mission passes, 2 losses and 16.8 m altitude loss. A tilt-2p2 elevator jam in the front transition landed safely in all 6 runs but completed none of the missions. Quadplane ruddervator jams in the front transition completed 5 of 12 missions.
- **Confidence: medium.** Only freezes near trim and slow-downs were injected, not hard-over failures.

**7. A cold, nearly empty pack cannot fly the landing, for any design.**
- Evidence (G16): from 25 % charge with the pack cold-soaked at −10 °C, 0/6 for all three. Every design reached the 2.50 V cell floor and spent 37–63 s below the 3.0 V cutoff. With a 15 °C pack: 4/6, 5/6, 3/6 (tie of three). Cold-soaked endurance from full (self-heating pack): 58.0 / 57.7 / 56.2 min (tie of tilt-2p2 and the quadplane).
- This is a physical result, not a design difference: the team needs a pre-warming or a higher landing-reserve rule for cold operations. **Confidence: medium** (lumped pack thermal model, no measured pack data).

**8. Cruise control: tilt-2p2 and the quadplane fly cruise on their surfaces; the tailsitter needs differential thrust for yaw.**
- Evidence ([verification/cruise-control.md](verification/cruise-control.md)): with the surfaces-first policy, the surfaces of tilt-2p2 and the quadplane make 99–100 % of the moments in cruise, turns, climbs and crosswind. The tailsitter has no rudder: its yaw always comes from differential thrust (surface share of yaw 9 / 50 / 5 / 8 % in cruise / turn / climb / crosswind).
- Consequence: a tailsitter motor failure in cruise also removes most of its yaw control; its trim cannot hold cruise on three motors. It also has an unstable speed–pitch mode in cruise that doubles in 0.56 s, so it relies on active control at all times. **Confidence: high** for the allocation result (a structural property), medium for the closed-loop consequences.

**9. Static authority screening flags specific weak points for each design** (G17; instantaneous available ÷ required moment, a screening, not a flight result):
- quadplane hover yaw 0.61, and 0.45 at −10 °C and low charge; roll 0.10 at the end of the front transition (14.5 m/s, a single corridor point);
- tilt-2p2 nose-up pitch 0.63 at the end of conversion (14.5 m/s); airplane-mode pitch 0.94 at 16 m/s; cold low-charge hover yaw 0.98;
- tailsitter roll 0.54 at 7 m/s in the front transition (9 corridor point-axes below 1); roll 0.98 at +15 % mass.

All calm 15 °C missions of the nominal tilt-2p2 and quadplane with realistic sensors still passed, so these mark where a gust would saturate the controls, not certain failures. **Confidence: low to medium** (no SIL/HIL data, back transition not screened).

### 2.2 Best design by scenario

"(gear condition)" marks rows that put tilt-2p2 or the quadplane ahead of the tailsitter on energy and hold only with faired gear (section 1.4). "Inside uncertainty" means that the paired 90 % interval of the uncertainty study includes zero.

| scenario | best design (verdict) | key numbers (t2p2 / qp / ts) | caveat |
|---|---|---|---|
| Reference mission at the design point | tie tilt-2p2, quadplane | 188.0 / 190.2 / 196.7 Wh | gear condition; inside uncertainty |
| Heavier payload (0–3 kg), mass growth (+0–30 %) | tie tilt-2p2, quadplane (energy) | 1.5 kg: 188.0 / 190.2 / 196.7 Wh; +30 %: 208.4 / 212.0 / 215.5 Wh | gear condition; tailsitter static margin −1.8 % at 3 kg |
| Endurance with larger packs (6S4P–6S6P) | tie tilt-2p2, quadplane | 6S6P: 99.3 / 96.6 / 94.2 min | gear condition; inside uncertainty |
| Slow cruise, 13 m/s | **tilt-2p2 (decisive, 3.8 %)** | 3.69 / 3.83 Wh/km / below stall | not robust to the uncertainty |
| Cruise 14–18 m/s, best endurance | tie (tilt-2p2 with tailsitter or quadplane) | 15 m/s: 3.53 / 3.60 / 3.50 Wh/km | — |
| Fast cruise 19–24 m/s, best range | **tailsitter (decisive, 3.3–6.1 %)** | 24 m/s: 5.10 / 5.21 / 4.81 Wh/km; range 69.2 / 68.9 / 71.5 km | not robust to the uncertainty; tailsitter failed its flown 22 m/s check |
| Short hops, delivery, maximum range | tie of three | delivery 107.4 / 105.4 / 104.3 Wh | — |
| Hover-heavy work (inspection) | tie tailsitter, quadplane | 191.3 / 185.7 / 181.8 Wh | — |
| Hover-only time | **tailsitter (decisive, 8.1 %)** | 14.2 / 15.0 / 16.2 min | resolved by the uncertainty study (hover power) |
| Cold day at altitude (−10 °C, 1000–3000 m) | **tailsitter (decisive)** | 3000 m: 34.7 / 39.0 / 46.3 min | isothermal pack, a lower bound |
| Cold day at sea level, hot days | ties | −10 °C soaked 58.0 / 57.7 / 56.2 min | — |
| Pack heating in hover at 40 °C | **tailsitter (decisive)** | ΔT 6.1 / 5.5 / 4.7 K | small absolute values |
| Transitions at the design point (1.5 kg; calm and 6.5 m/s from 0 / 90 / 180°, G1) | tie of three | 12/12, 12/12, 7/12 | — |
| Transitions in wind, 5–8 m/s | not established (model domain) | 6.5 m/s: 30/30, 30/30, 9/30 (2, 1, 6 with DOMAIN-only as failures) | VRS gate |
| Transitions in wind, 10 m/s | tie tilt-2p2, quadplane | 25/30, 16/30, 0/30 | — |
| Transitions in wind, 12 m/s | **tilt-2p2 (decisive, fragile)** | 18/30, 4/30, 0/30 | moved at every attribution step |
| Hover hold in wind | tie of three (gust-3.5 envelope; hold error at 6.5 and 10 m/s with a 3.5 m/s gust); the other envelopes, the 6 m/s-gust hold error and the pooled hold rate not established | envelope 8 / 8 / 6.5 m/s | VRS gate |
| Turbulence | pass rates: none, moderate and severe tie (severe 0/6 for all), light not established; altitude loss with turbulence not established | moderate 4/6, 5/6, 1/6 | VRS gate |
| Model mismatch, sensors | single mismatches: tie; all mismatches, degraded sensors, joint draws in crosswind: not established | all mismatch 35/36, 36/36, 16/36 | VRS gate |
| Motor failure | tie tilt-2p2, quadplane | 14/64, 16/80, 0/64 safe | no fault-tolerant control modelled |
| Servo faults | jams in cruise and back transition: tie; others not established | pooled 212/216, 140/144, 60/64 | no hard-over failures |
| Low-charge landing | tie (warm 4/6, 5/6, 3/6; cold 0/6 for all) | — | a cold-operations rule is needed |

### 2.3 Team requirements at the design point

1.5 kg payload, 6S4P pack, 15 °C, sea level unless stated; from [trade-study/results.md](trade-study/results.md) and the campaign (G7, G17). The trade-study endurances differ from the campaign trim values used elsewhere in this report by up to 0.2 min (65.9 / 65.4 / 63.9 against 65.8 / 65.4 / 63.7 min).

| requirement | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| SKY3-001 endurance ≥ 45 min (15 °C) | pass, 65.9 min | pass, 65.4 min | pass, 63.9 min |
| SKY3-001 at −10 °C, cold-soaked / pre-warmed pack | 58.0 / 59.9 min | 57.7 / 59.6 min | 56.3 / 58.1 min |
| SKY3-002 autonomous transition (calm) | pass | pass | pass |
| SKY3-004 flight loads within ±2.5 g (calm) | pass (max n_z 1.38) | pass (1.38) | pass (1.70) |
| SKY3-007 CG and stability | pass (static margin 15.3 %) | pass (14.0 %) | pass (7.2 %; −1.8 % at 3 kg payload) |
| SKY3-008 −10 to +40 °C, gusts to 10 m/s | warn (T/W at −10 °C 1.48) | warn (1.49) | warn (1.52) |
| **SKY3-009a static T/W ≥ 1.8** | **warn**: 1.83 take-off, 1.75 landing (moment-balanced 1.71 / 1.63; worst corner 1.42); cell current 39.2 A of 45 A | **FAIL**: 1.76 (balanced 1.74); landing 1.67 / 1.65 / 1.43 | **FAIL**: 1.77 (balanced 1.70); landing 1.68 / 1.61 / 1.46 |
| **SKY3-009b hover in gusts** (worst true drift; fail > 4 m) | pass, 0.93 m | pass, 0.80 m | **FAIL**, 4.08 m (head-on seed mean 2.10 m) |
| SKY3-012 prop clearance, SKY3-014 trunk transport | pass | pass | pass |
| SKY3-016, 017, 019, 020 (modes, payload, footprint, touchdown ≤ 1.5 m/s) | pass (touchdown 0.56 m/s) | pass (0.54 m/s) | pass (0.54 m/s) |
| Counts: pass / warn / fail / not evaluable | 11 / 2 / 0 / 8 | 11 / 1 / 1 / 8 | 10 / 1 / 2 / 8 |

The eight requirements that cannot be evaluated in a flight-physics simulator (SKY3-003, 005, 006, 010, 011, 013, 015, 018) are the same for every design. Two further facts belong next to this table: the landing gear of tilt-2p2 and the quadplane should be specified at about 0.0025 m² drag area (section 1.4), and the landing reserve at the design point is 3.1 / 3.3 / 3.7 hover-minutes (58 / 59 / 60 Wh; landing charge 32 / 32 / 31 %).

### 2.4 Decision guide (the choice stays with the team)

- **If meeting the written requirements with the current motors matters most:** tilt-2p2 is the only design without a hard fail, but its T/W margin is thin (1.75 at landing; 59 % chance of T/W ≥ 1.8 over the parameter uncertainty). Plan a motor and prop bench test (audit item 2) before freezing the propulsion of any design. The quadplane and the tailsitter need more lift thrust: the prop-pitch sweep (coarser airplane-mode props only) does not provide it, so they need other lift props or larger motors, which this study did not model.
- **If build simplicity, tuning effort and repairability matter most:** the quadplane has no tilting parts, the most mature autopilot support and the best hover hold (not established). Accept its 009a fail (or resize the lift motors), its weak hover yaw authority (0.61) and the loss of the aircraft on any lift-rotor failure.
- **If hover time or high-speed cruise matter most:** the tailsitter's lower hover power is a real advantage that survives the uncertainty; its lower drag at 19–24 m/s wins those rows by 3.5–6.1 % but does not survive the uncertainty. Before choosing it, the team would need to solve its back transition in wind (only 9 of 30 at 6.5 m/s), add a heading strategy against climb-aways, accept no motor-out tolerance and an unstable pitch mode, and fix its two hard requirement fails.
- **If flying in wind is the deciding requirement:** the simulator cannot rank the designs yet at 5–8 m/s. Run the landing-profile study (descent rate and approach attitude in wind) or obtain a validated VRS model first. On the mission criteria, tilt-2p2 and the quadplane are clearly ahead.
- **If tolerance of a rotor failure is a requirement:** none of the three meets it with the current controllers. tilt-2p2 survives some tilt-rotor failures and the quadplane survives pusher failures; both would need fault-tolerant control, and the tailsitter would need a different rotor layout.
- **Whatever the choice:** fair the landing gear of tilt-2p2 or the quadplane, write a cold-weather pre-warming or reserve rule, and measure drag and motor constants before trusting any energy difference below about 10 %.

### 2.5 What changed since the previous report

The previous report ([DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md)) ran on the pre-audit physics and the builder's nominal parameters. Causes are from the attribution chain in [campaign-updated/CHANGES.md](campaign-updated/CHANGES.md): physics and control fixes (28 row changes), the parameter set (21), the D-G1 scoring rule (26, all to "not established") and the extra seeds (6).

| what | previous report | now | cause |
|---|---|---|---|
| Scoreboard (wins / ties) | 5 / 120, 0 / 112, 16 / 55 over 144 rows | 2 / 107, 0 / 106, 15 / 71 over 156 rows; 29 not established | all four steps; see the rows below |
| Reference-mission energy (Wh) | 184.0 / 187.7 / 193.6 | 188.0 / 190.2 / 196.7 | mostly the parameter set (winding resistance, body friction); order unchanged |
| Endurance (min) | 67.1 / 66.1 / 64.6 | 65.8 / 65.4 / 63.7 | parameter set |
| Static T/W | 1.89 / 1.81 / 1.84 | 1.83 / 1.76 / 1.77 | parameter set (MN501-S winding resistance); quadplane and tailsitter now fail SKY3-009a |
| tilt-2p2 G2 +30 % growth energy | tilt-2p2 win (3.4 %) | tie tilt-2p2, quadplane (1.7 %) | physics (composed quadplane energy −1.3 Wh) |
| tilt-2p2 G3 6S6P endurance | tilt-2p2 win (4.0 %) | tie tilt-2p2, quadplane (2.8 %) | parameter set |
| tilt-2p2 G5 best endurance | tilt-2p2 win (5.0 %) | tie tilt-2p2, quadplane (2.3 %) | parameter set (quadplane e 0.80 → 0.87; tilt-2p2 winding resistance) |
| tilt-2p2 G5 13 m/s | tilt-2p2 win (6.3 %) | tilt-2p2 win (3.8 %) | held |
| tilt-2p2 G8 12 m/s wind | tilt-2p2 win | tilt-2p2 win (60 / 13 / 0 %) | held, but moved at every step (physics tie, parameter set win, rule not established, seeds win) |
| tailsitter G6 inspection | tailsitter win (3.7 %) | tie tailsitter, quadplane (2.1 %) | physics |
| tailsitter G7 −10 °C sea level, 0 °C 3000 m | tailsitter wins | tie quadplane, tailsitter | physics F19 removed the tailsitter wins (the old cold-pack artefact cost tilt-2p2 and the quadplane 6 min and the tailsitter 3 min); the parameter set then put tilt-2p2 just outside the 3 % band |
| tailsitter G5 19 m/s, best range | ties | tailsitter wins (3.5 %, 3.3 %) | parameter set (tailsitter e 0.78 → 0.91) |
| tailsitter flown pass rates in 8 rows (G1 1.5 kg, G2, G4, G7, G10) | tilt-2p2, quadplane ahead | tie of three; 22 instead of 7 passes in 44 cells | physics: F15 dynamic and flap stall explain all 4 wind gains and 5 of 11 calm gains; 6 not isolated |
| G5 15 m/s; G6 short hop, delivery, maximum range (warm and cold) | ties of two | ties of three | physics: flown segment energies moved by 1 % or less and brought the third design inside the 3 % band |
| G7: seven endurance rows (0 °C sea level; 15 °C 1000 m; 25 °C 1000 and 3000 m; 40 °C 1000–3000 m) | ties of two | ties of three | parameter set (tailsitter e gain; quadplane within 3 % at altitude) |
| G10 altitude loss without turbulence | tie tilt-2p2, quadplane | tie of three (tailsitter 2.05 → 0.67 m) | physics F15 |
| G9 hold rate over all conditions, G9 gust-6 envelope | ties | not established (no longer the quadplane wins they were after the physics step) | physics made the quadplane win (hold rate 89 → 94 %, gust-6 envelope 8 → 10 m/s at that step); the D-G1 rule (load limit at 10–12 m/s and VRS runs) then made them not established |
| G8 wind envelope | tie, 10 / 10 / 3 m/s | not established, 8 / 8 / 3 m/s | D-G1 rule (VRS gate) |
| G9 hold envelope with 3.5 m/s gusts | tie tilt-2p2, quadplane (8 / 8 / 4 m/s) | tie of three (8 / 8 / 6.5 m/s) | physics made it a quadplane win (8 → 10 m/s), the rule made it not established, the extra seeds an established tie of three |
| G8 6.5 m/s energy | tie quadplane, tailsitter | not established (22.0 / 20.8 / 19.8 Wh) | physics F24 (measured wind estimate) raised tilt-2p2 and quadplane energy; seeds |
| G8 10 m/s, 6.5 m/s touchdown; G9 gust-3.5 envelope, 6.5 + 3.5 hold | ties | ties again after "not established" on the old seeds | extra seeds |
| 26 rows in wind, faults, payload and turbulence | mostly ties | not established (model domain) at the scoring step; 22 of them remain so after the extra seeds, and 7 of the 12 new rows are also not established (29 in all) | D-G1 both-ways check with the VRS gate |
| Motor failure, pooled safe landings | 8/64, 16/80, 0/64 | 14/64, 16/80, 0/64 | verdict unchanged (tie of tilt-2p2 and quadplane), so CHANGES.md does not attribute the tilt-2p2 count change |
| Hover-only time (min) | 14.6 / 15.4 / 16.9 | 14.2 / 15.0 / 16.2 | mostly the parameter set (hover power +1.9 to +2.3 %); physics not separated |

New since the previous report: servo faults (G14), model-form sensitivity (G15), low-charge and cold landings (G16), the reported margins (G17), twelve joint-perturbation draws (G11), six G8 seeds and four G9 seeds, the uncertainty study and the gear-drag condition.

---
## 3. Results by scenario family

Each subsection gives the question, the main numbers and the verdict. Full tables, including the status, limit and VRS exposure next to every rate row, are in [campaign-updated/summary.md](campaign-updated/summary.md). Flown rates are D-G1 passes; "(n if DOMAIN-only fail)" gives the count with DOMAIN-only runs as failures.

### 3.1 Payload, mass growth, battery size, airframe size (G1–G4)

![Payload sweep](campaign-updated/figures/payload-sweep.svg)

**Payload (G1).** From 0 to 3 kg, reference-mission energy rises by 14.2 Wh per kg for tilt-2p2 and 14.9 Wh/kg for the quadplane. The tailsitter rises by 13.5 Wh/kg up to 2.5 kg and then by 15.1 Wh for the last 0.5 kg.

| payload | energy, Wh (t2p2 / qp / ts) | static T/W | flown D-G1 passes |
|---|---|---|---|
| 0 kg | 169.1 / 169.7 / 179.4 | — | 12/12, 12/12, 0/12: not established |
| 1.5 kg (design point) | 188.0 / 190.2 / 196.7 | 1.83 / 1.76 / 1.77 | 12/12, 12/12, 7/12: tie of three |
| 2.0 kg | 195.3 / 198.1 / 204.5 | 1.72 / 1.65 / 1.65 | — |
| 2.5 kg | 203.2 / 206.6 / 213.2 | — | 6/12 for the tailsitter: not established |
| 3.0 kg | 211.7 / 214.3 / 228.2 | 1.53 / 1.47 / 1.45 | 2/12 for the tailsitter: not established |

- tilt-2p2 and the quadplane tie on energy at every payload (0.4–1.7 % apart). The tailsitter is 4.7–7.8 % above the best of them (gear condition).
- At 3 kg the tailsitter's static margin is −1.8 % (SKY3-007 fails): its CG range cannot take that payload.
- The flown 0, 2.5 and 3 kg rows are not established: with DOMAIN-only runs as failures, tilt-2p2 and the quadplane drop to 3/12 at 3 kg.

![Mass growth](campaign-updated/figures/mass-growth.svg)

**Empty-mass growth (G2).** Energy (Wh) at +0 / +10 / +20 / +30 %: tilt-2p2 188.0 / 194.4 / 201.2 / 208.4, quadplane 190.2 / 197.4 / 205.2 / 212.0, tailsitter 196.7 / 202.8 / 209.0 / 215.5. tilt-2p2 and the quadplane tie at every level (1.2–2.0 % apart); the tailsitter's gap shrinks from 4.7 % to 3.4 %, because its lighter structure grows by fewer kilograms. Static T/W at +5 %: 1.78 / 1.71 / 1.72, so 5 % growth already puts tilt-2p2 below 1.8. Flown: 6/6, 6/6, 3/6 at each flown level (+0, +15, +30 %; tie of three).

![Battery size](campaign-updated/figures/battery-size.svg)

**Battery size (G3).** Endurance (min): 6S3P 47.4 / 47.8 / 46.7 (tie of three); 6S4P 65.8 / 65.4 / 63.7; 6S5P 83.1 / 81.7 / 79.5; 6S6P 99.3 / 96.6 / 94.2 (6S4P–6S6P: ties of tilt-2p2 and the quadplane). 6S4P is the smallest pack that meets the 45-min requirement at −10 °C for all three. A larger pack moves the CG: static margin at 6S6P 9.6 / 21.5 / 8.9 %. All flown checks passed (3/3).

![Airframe scale](campaign-updated/figures/airframe-scale.svg)

**Airframe size (G4).** Energy (Wh): scale ×0.85 184.4 / 186.5 / 192.2; ×1.15 197.8 / 201.9 / 207.2; span −0.3 m 194.2 / 197.9 / 204.8; span +0.3 m 184.5 / 185.8 / 193.6. All are ties of tilt-2p2 and the quadplane. Flown: at ×0.85 tilt-2p2 strikes a prop on the tilt (0/6, an operational-limit violation), the quadplane 6/6 and the tailsitter 1/6, so the row is not established; ×1.15 and span ±0.3 m are ties of three. Geometry checks: tilt-2p2 and the quadplane fail prop clearance (SKY3-012) at ×0.85 and ×0.92, and all three fail the internal packaging check there (the fixed payload bay and battery no longer fit); the quadplane fuselage no longer fits the trunk (SKY3-014) from ×1.08 (1154 mm); the tailsitter fails SKY3-014 at ×1.15 and at span +0.3 m, and its static margin falls to 1.6 % at span −0.3 m.

![Flown off-design variants](campaign-updated/figures/variant-pass-rates.svg)

**Verdict.** Sizing does not separate tilt-2p2 and the quadplane. The tailsitter costs more energy at every size (inside the uncertainty, gear condition), passes fewer flown checks, and has the tightest CG range.

### 3.2 Cruise speed (G5)

![Cruise speed](campaign-updated/figures/cruise-speed.svg)

| speed | Wh/km (t2p2 / qp / ts) | verdict |
|---|---|---|
| 13 m/s | 3.69 / 3.83 / below stall | **tilt-2p2 by 3.8 %** |
| 14 m/s | 3.57 / 3.67 / 3.59 | tie tilt-2p2, tailsitter |
| 15 m/s | 3.53 / 3.60 / 3.50 | tie of three |
| 16–18 m/s | — | ties of tilt-2p2 and tailsitter |
| 19 m/s | 3.91 / 3.98 / 3.78 | **tailsitter by 3.5 %** |
| 20 m/s | 4.10 / 4.17 / 3.94 | **tailsitter** |
| 22 m/s | 4.55 / 4.64 / 4.33 | **tailsitter** |
| 24 m/s | 5.10 / 5.21 / 4.81 | **tailsitter by 6.1 %** |

- Best endurance 80.7 / 78.9 / 72.6 min (tie of tilt-2p2 and quadplane, 2.3 %); best range 69.2 / 68.9 / 71.5 km (tailsitter by 3.3 %).
- Characteristic speeds (m/s): stall 11.4 / 11.6 / 13.1; best endurance 14.2 / 14.5 / 16.4; best range 15.1 / 15.2 / 16.4; controller minimum cruise speed 15.4 / 15.4 / 17.3.
- Flown checks at 15, 17 and 20 m/s: 3/3 for all. At 22 m/s: 3/3, 3/3, 0/3 (the tailsitter fails the flown check at the speed where it wins on trim energy).

**Verdict.** The low-drag tailsitter is best above 19 m/s and for range; tilt-2p2 is best at 13 m/s, where the tailsitter cannot fly. None of these wins is robust to the uncertainty study.

### 3.3 Mission plans (G6)

![Mission plans](campaign-updated/figures/mission-plans.svg)

| plan | energy, Wh (t2p2 / qp / ts) | verdict |
|---|---|---|
| reference | 187.8 / 190.3 / 195.7 | tie tilt-2p2, quadplane (gear condition) |
| short hop | 78.9 / 77.7 / 76.8 | tie of three |
| delivery | 107.4 / 105.4 / 104.3 | tie of three |
| inspection (3 stations × 120 s hover) | 191.3 / 185.7 / 181.8 | tie tailsitter, quadplane (2.1 %) |
| survey | 218.8 / 221.4 / 250.0 | tie tilt-2p2, quadplane; the tailsitter misses the −10 °C reserve by 1 % |
| dash | 201.3 / 204.0 / 190.3 | tailsitter, but flagged: the 22 m/s flight it is based on failed (load, back balloon, back stall) |
| go-around (reference plus one aborted landing) | 191.8 / 194.4 / 199.6 | tie tilt-2p2, quadplane (gear condition) |
| maximum range | 73.2 / 72.6 / 73.9 km (cold 63.5 / 63.3 / 64.0 km) | tie of three |
| hover only | 14.2 / 15.0 / 16.2 min (cold 14.0 / 14.8 / 15.9 min) | **tailsitter by 8.1 %** |

![Range and hover-only endurance](campaign-updated/figures/range-and-hover.svg)

- Segment costs: take-off 5.96 / 5.73 / 4.89 Wh; hover 1126 / 1075 / 1005 W; front transition 2.26 / 2.37 / 1.84 Wh; back transition 0.65 / 0.56 / 0.72 Wh.
- The composed plans agree with the eleven full flown plans (every plan on tilt-2p2, the reference plan on all three) within −0.6 to +1.2 %; trim against the flown reference mission −0.03 / −0.19 / +0.43 %.

![Hover crossover](campaign-updated/figures/hover-crossover.svg)

**Crossovers** (where the cheapest design changes, starting from the reference mission):
- extra hover: 2.95 min (tilt-2p2 ↔ quadplane), 3.94 min (tilt-2p2 ↔ tailsitter), 4.66 min (quadplane ↔ tailsitter);
- extra transition pairs: 14.0 (quadplane ↔ tailsitter), 21.6 (tilt-2p2 ↔ tailsitter);
- cruise distance: 11.2 km (tilt-2p2 ↔ quadplane; the quadplane is cheaper below it), 154.4 km (tilt-2p2 ↔ tailsitter).

**Verdict.** The more a mission hovers, the better the tailsitter and the quadplane look: about 3 extra minutes of hover make the quadplane cheaper than tilt-2p2, and about 4 minutes the tailsitter. All G6 plans were flown in still air (data gap: no plan energy in steady wind).

### 3.4 Temperature, elevation and battery temperature (G7, G13)

![Endurance by temperature and elevation](campaign-updated/figures/atmosphere-endurance.svg)

**G7 endurance** (isothermal pack: the pack stays at ambient temperature, a lower bound in the cold):

| condition | endurance, min (t2p2 / qp / ts) | verdict |
|---|---|---|
| −10 °C, 0 m | 48.4 / 51.8 / 51.5 | tie quadplane, tailsitter |
| −10 °C, 1000 / 2000 / 3000 m | tilt-2p2 44.6 / 40.1 / 34.7; quadplane 49.4 / 44.5 / 39.0; tailsitter 52.6 / 51.2 / 46.3 | **tailsitter** (3 rows) |
| 0 °C, 0 m | 59.3 / 59.2 / 57.7 | tie of three |
| 0 °C, 3000 m | 57.1 / 58.7 / 59.9 | tie tailsitter, quadplane |
| 15 °C, 0 m | 65.8 / 65.4 / 63.7 | tie tilt-2p2, quadplane |
| 40 °C, 0 m | 72.6 / 72.0 / 70.2 | tie tilt-2p2, quadplane |

- In the cold at altitude, tilt-2p2 falls below the 45-min requirement from 1000 m and the quadplane from 2000 m, on this lower-bound pack model. The tailsitter's lower hover power is what keeps it above. The self-heating pack model (G13 below) gives 4.7–9.5 min more at −10 °C and sea level; it was not run at altitude (data gap).
- T/W at −10 °C, sea level: 1.48 / 1.49 / 1.52, below 1.8 for all three (SKY3-008 warning).

![T/W by temperature and elevation](campaign-updated/figures/atmosphere-thrust-to-weight.svg)

- Flown corners: −10 °C 2/4 each (tilt-2p2 and the quadplane hit the battery voltage floor); 40 °C 0 m 4/4, 4/4, 2/4; 15 °C 2000 m 3/4, 4/4, 2/4; 40 °C 2000 m 3/4, 4/4, 3/4; 40 °C 3000 m 3/4, 4/4, 2/4 (all ties).

**G13 battery temperature** (lumped thermal model with self-heating): −10 °C cold-soaked endurance 58.0 / 57.7 / 56.2 min, pre-warmed to 20 °C 59.8 / 59.6 / 57.9 min, 0 °C soaked 62.1 / 61.8 / 60.1 min (ties of tilt-2p2 and the quadplane). Hovering at 40 °C, the pack warms by 6.1 / 5.5 / 4.7 K in 5 min, and the flown peak is 47.0 / 46.3 / 45.4 °C (tailsitter wins both rows; lower hover current). The trade study's pack-cooling sensitivity for tilt-2p2 (cooling coefficient ×1 / ×0.5 / ×0.25: soaked 58.0 / 59.1 / 59.9 min, pre-warmed 59.9 / 62.6 / 64.8 min) shows that insulating the pack is worth up to about 5 min.

**Verdict.** At sea level no design wins: every row is a tie, although at −10 °C on the isothermal pack tilt-2p2 is 7 % behind the tied quadplane and tailsitter. Cold flying at altitude favours the tailsitter, on a conservative pack model.

### 3.5 Transitions in wind, with extended seeds (G8)

![Transition mission in wind](campaign-updated/figures/wind-transition.svg)

The transition mission was flown in steady wind from five directions with six seeds (0 / 5 / 9 / 101 / 211 / 307).

| wind | tilt-2p2 | quadplane | tailsitter | verdict |
|---|---|---|---|---|
| 0 m/s | 6/6 | 6/6 | 6/6 | tie |
| 3 m/s | 30/30 (21) | 30/30 (21) | 28/30 (26) | tie |
| 5 m/s | 30/30 (2) | 30/30 (3) | 14/30 (12) | not established |
| 6.5 m/s | 30/30 (2) | 30/30 (1) | 9/30 (6) | not established |
| 8 m/s | 29/30 (6) | 28/30 (7) | 3/30 (3) | not established |
| 10 m/s | 25/30 (16) | 16/30 (9) | 0/30 | tie tilt-2p2, quadplane |
| 12 m/s | 18/30 (14) | 4/30 (4) | 0/30 | **tilt-2p2** |

- Envelope (highest wind with a pass rate the rule accepts): 8 / 8 / 3 m/s; with DOMAIN-only runs as failures 0 / 0 / 3 m/s: not established.
- At 6.5 m/s: altitude loss 0.29 / 0.20 / 2.21 m (not established); touchdown speed 0.62 / 0.59 / 0.61 m/s (tie); energy 22.0 / 20.8 / 19.8 Wh (not established; without the flagged runs 20.1 / 19.3 / 19.6 Wh).
- The tailsitter's 6.5 m/s passes by direction 0 / 45 / 90 / 135 / 180°: 1 / 1 / 0 / 2 / 5 of 6. A crosswind is its worst case. Peak load factor at 6.5 m/s, mean over the runs (worst run): 1.82 (2.28) / 1.55 (1.70) / 2.04 (5.12) g. Crashes at 12 m/s: 2 / 1 / 6; losses of the aircraft (crashes, climb-aways and tip-overs at touchdown): 2 / 2 / 25.
- Runs with the model-domain (VRS) status among the G8 runs in wind: 102 / 90 / 12 of 171 (counted from `results.jsonl`).
- Operational limits concentrate here: the quadplane exceeded 2.5 g in 21 G8 runs (20 of them at 10–12 m/s, one at 8 m/s) and in 23 G9 runs (all at 10–12 m/s); the tailsitter climbed away in 27 G8 runs.

**Verdict.** On the mission criteria, tilt-2p2 and the quadplane complete transitions in wind up to 8 m/s almost every time, and the tailsitter does not. The scored verdict is "not established (model domain)" at 5–8 m/s, because almost every tilt-2p2 and quadplane landing in wind sits at the edge of the modelled vortex-ring band (section 1.5). Where the evidence is clean (10 and 12 m/s), tilt-2p2 is at least as good as the quadplane and the tailsitter fails.

### 3.6 Hover hold in wind and gusts (G9)

![Hover hold error against wind](campaign-updated/figures/hover-hold-wind.svg)

40 s holds in steady wind plus Dryden turbulence and a discrete gust, four seeds (0 / 5 / 101 / 401).

- Hold envelope (highest wind with a hold under 2 m): no gust 8 / 10 / 6.5 m/s (not established); 3.5 m/s gust 8 / 8 / 6.5 m/s (tie of three; 4 / 4 / 4 m/s with DOMAIN-only runs as failures); 6 m/s gust 6.5 / 8 / 4 m/s (not established).
- Controller hold error: 6.5 m/s + 3.5 m/s gust 0.48 / 0.37 / 1.18 m (tie); 10 m/s + 3.5 m/s gust 7.54 / 0.91 / 34.30 m (tie, because the seed spreads overlap); 6.5 m/s + 6 m/s gust 0.53 / 0.50 / 2.49 m (not established).
- Holds under 2 m over all conditions: 164 / 184 / 118 of 208 (118 / 129 / 113 with DOMAIN-only runs as failures; not established).
- Hover power at 10 m/s wind, no gust: 1667 / 1399 / 932 W (means over all runs, including runs that did not hold position: mean hold error 8.2 / 0.9 / 44 m, and the tailsitter's climb-aways). The tailsitter leans into the wind and its wing generates lift; tilt-2p2 pays the most.
- The tailsitter hovers broadside to the wind at a fixed heading. The probe's heading approximation (no new flights) gives it an 8 m/s envelope edge-on at every gust level, against 12 m/s for head-on tilt-2p2 and quadplane, so the ranking holds (section 3.15).

**Verdict.** The quadplane holds best and the tailsitter worst, but only the 3.5 m/s-gust rows are established (the envelope and the hold errors at 6.5 and 10 m/s), and all three are ties.

### 3.7 Turbulence (G10)

![Transition success by turbulence](campaign-updated/figures/turbulence-success.svg)

Transition mission in 6.5 m/s wind at four Dryden intensities: none 6/6, 6/6, 5/6 (tailsitter altitude loss 0.67 m; tie); light 6/6, 6/6, 1/6 (not established); moderate 4/6, 5/6, 1/6 (tie); severe 0/6 for all (tie). The tailsitter's altitude loss without turbulence fell from 2.05 to 0.67 m with the corrected stall aerodynamics (F15).

### 3.8 Model mismatch, sensors and joint perturbations (G11)

![Robustness to mismatch and sensors](campaign-updated/figures/robustness-mismatch.svg)

- **Single mismatches** (the plant differs from the controller's model by +15 % mass, −8 % thrust, CG 3 cm forward or aft, or ±20 % inertia): every row is a tie; the tailsitter passes 2–3 of 6: it fails every crosswind run (18 of 18) and one calm run each at +15 % mass and CG 3 cm aft.
- **All plant perturbations pooled:** 35/36, 36/36, 16/36 (not established).
- **Sensors:** ideal 4/4, 4/4, 2/4 and realistic 6/6, 6/6, 3/6 (ties); degraded 6/6, 4/6, 1/6 (not established).
- **Joint draws** (12 paired Latin-hypercube draws of the parameter registry, new in campaign-3): calm 12/12 for all three; 6.5 m/s crosswind 12/12, 11/12, 2/12, but 0, 0 and 2 with DOMAIN-only runs as failures (every tilt-2p2 and quadplane crosswind draw is flagged); pooled 24/24, 23/24, 14/24 (not established).

**Verdict.** In calm air, combined parameter errors break none of the designs. In crosswind, the picture is the same as G8: the tailsitter fails its back transition, and the other two land in the VRS-gated region. Twelve draws are few (data gap).

### 3.9 Motor failure across flight phases (G12), with the cruise-control policy

![Rotor failure outcomes](campaign-updated/figures/rotor-failure-outcomes.svg)

One motor stopped (or one prop with half its blade area) at hover +5 s, front transition +2 s, cruise +10 s and back transition +2 s, on every rotor in turn, calm and 6.5 m/s crosswind, two seeds. No design has fault detection or fault-tolerant control; the quad-chute logic and the normal allocation are all there is.

| condition | tilt-2p2 | quadplane | tailsitter | verdict |
|---|---|---|---|---|
| motor fails in hover | 1/16 | 4/20 | 0/16 | tie |
| in the front transition | 4/16 (0) | 4/20 (2) | 0/16 | tie |
| in cruise | 4/16 (3) | 4/20 (3) | 0/16 | tie |
| in the back transition | 5/16 (0) | 4/20 (2) | 0/16 | tie |
| half blade area, hover | 14/16 (8) | 19/20 (11) | 16/16 | not established |
| half blade area, cruise | 16/16 (8) | 20/20 (10) | 16/16 | not established |
| all motor failures pooled | 14/64 (4) | 16/80 (9) | 0/64 | tie tilt-2p2, quadplane |

- **Which rotors are survivable:** all tilt-2p2 safe landings came from a tilt-rotor failure (14 of 32); a rear lift-rotor failure lost the aircraft every time (0 of 32). Every quadplane safe landing came from a pusher failure (16 of 16 in all phases); every lift-rotor failure ended in a loss or a hard landing (0 of 64 safe). The tailsitter lost the aircraft in all 64 cases, mostly in a ground impact at 12–21 m/s.
- **Cruise motor failure under the surfaces-first policy** (`control.fwDiffThrust: 'auto'`):

| design | failed rotor | continued in cruise | aborted to hover | crashed wing-borne | safe landings |
|---|---|---|---|---|---|
| tilt-2p2 | tilt rotor | 0 | 5 | 3 | 4/8 |
| tilt-2p2 | rear lift rotor | 0 | 0 | 8 | 0/8 |
| quadplane | lift rotor | 0 | 9 | 7 | 0/16 |
| quadplane | pusher | 0 | 4 | 0 | 4/4 |
| tailsitter | any | 0 | 11 | 5 | 0/16 |

- The trim says tilt-2p2 can keep cruising on one tilt rotor (239 W, bank −7.8°, sideslip −7.7°, rudder use 7 %, weakest axis pitch 1.01), and a single calm re-flight in the cruise-control verification did stay wing-borne for 25 s (rudder 8.5° of 25°, sideslip 8.7° rms, 276 W). In the campaign's closed-loop runs, though, the mode logic aborts or crashes first. The tailsitter's trim cannot hold cruise on three motors; its calm re-flight aborted at 49.2 s on a pitch error and crashed in hover mode at 14.0 m/s.
- Spin-down tip-overs after a soft touchdown (a simulator landed-mode artefact) change no count.

**Verdict.** A lift-rotor failure is fatal for every design. tilt-2p2 and the quadplane each have one kind of rotor whose loss is survivable; the tailsitter has none. Fault-tolerant allocation was not modelled and could change the tilt-2p2 numbers most, because its trim shows that continued cruise is possible.

### 3.10 Servo faults (G14)

![Servo fault outcomes](campaign-updated/figures/servo-fault-outcomes.svg)

Every control-surface and tilt servo frozen at its position when the fault fires (jam) or slowed to a quarter of its rate (slow), in the front transition, cruise and back transition, calm and 6.5 m/s crosswind, three seeds. tilt-2p2 has 6 servos (2 ailerons, elevator, rudder, 2 tilt), the quadplane 4 (2 ailerons, 2 ruddervators), the tailsitter 2 (elevons); fewer servos means fewer but individually more critical cases.

| fault | tilt-2p2 | quadplane | tailsitter | verdict |
|---|---|---|---|---|
| jam, front transition | 33/36 (9) | 23/24 (14) | 10/12 | not established |
| jam, cruise | 36/36 (11) | 21/24 (12) | 8/10 (4) | tie |
| jam, back transition | 36/36 (12) | 24/24 (12) | 10/10 (8) | tie |
| slow ×0.25, front / cruise / back | 35/36, 36/36, 36/36 | 24/24 each | 12/12, 10/10, 10/10 | not established |
| all servo faults | 212/216 (86) | 140/144 (74) | 60/64 (54) | not established |

- **Mission completion is where they differ.** A tailsitter elevon jam in the front transition gave 0 of 12 mission passes, 13 quad-chutes, 2 losses and up to 16.8 m altitude loss; in cruise 0 of 10 mission passes and 1 loss. The tailsitter lost 3 aircraft in 64 servo faults; tilt-2p2 and the quadplane lost none.
- A tilt-2p2 elevator jam in the front transition landed safely in 6 of 6 runs but completed no mission; a jammed tilt servo did not stop the mission (6 of 6 completed in every phase). A quadplane ruddervator jam in the front transition completed 5 of 12 missions; jams in cruise cost it up to 4.17 m of altitude.
- Missions completed after a servo fault (D-G1 passes, DOMAIN-only runs counted as passes): 205 of 216 (95 % interval 91–97 %), 129 of 144 (84–94 %) and 22 of 64 (24–47 %): tilt-2p2 and the quadplane tie, the tailsitter is behind. With DOMAIN-only runs as failures: 85 of 216, 69 of 144 and 22 of 64, a tie of three. Mission completion is therefore "not established (model domain)" (a reported count, not a scored row).
- In 8 tailsitter runs the fault never fired (the run ended first); they are excluded.

**Verdict.** All three usually land after a servo fault. On mission completion tilt-2p2 (whose only critical servo is the elevator) and the quadplane are ahead of the tailsitter on the mission criteria, but that comparison is not established (model domain); the tailsitter's elevons are single points of failure for completing a mission (0 of 12 and 0 of 10 missions after a jam in the front transition and in cruise, counts that the model-domain flag cannot change). Hard-over failures (a servo driven to full deflection) were not injected (data gap).

### 3.11 Cruise control on surfaces: how much each design relies on differential thrust

The audited cruise policy (`control.fwDiffThrust: 'auto'`) makes the control surfaces the primary effectors in airplane mode. Differential thrust of a mirror rotor pair is engaged only on axes the surfaces cannot serve (a structural test on the surface authority) and as a backup when the surfaces saturate ([verification/cruise-control.md](verification/cruise-control.md), [verification/control-authority.md](verification/control-authority.md)).

| measure | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| surface share of the moments (cruise, turn, climb, crosswind) | 99–100 % | 99–100 % | pitch 100 %; **yaw 9 / 50 / 5 / 8 %**, the rest from differential thrust |
| differential thrust stage engaged in the flown windows | never (0.00) | never (0.00) | yaw, always (1.00) |
| cruise authority at 17 m/s, surfaces alone (roll / pitch / yaw) | 5.19 / 1.08 / 0.89 | 6.54 / 1.47 / 1.18 | 8.57 / 1.50 / **0.00** (no rudder) |
| cruise authority with the policy | 5.19 / 1.08 / 0.89 (differential thrust kept as a yaw backup) | 6.54 / 1.47 / 1.18 | 8.57 / 1.50 / 1.90 |
| power cost of the policy against the old allocation | −0.36 to +0.25 % in normal flight (all designs) | | |
| motor out in cruise (trim) | continue (weakest axis pitch 1.01) | not applicable (one pusher) | no feasible trim; converts to hover |

What it means:
- tilt-2p2 and the quadplane are conventional airplanes in cruise. Their props only provide thrust, so a motor problem does not take away control, and the flown power matches the trim (the steady-state power metric agrees within +0.3 % and +0.04 %). tilt-2p2's rudder gives 0.89 of the yaw requirement (manoeuvre floor plus gust) at 17 m/s, so the policy keeps differential thrust as a yaw backup for saturation; it never engaged in the verification flights, including the 6.5 m/s turbulent crosswind.
- The tailsitter steers yaw only with its props. Any propulsion fault or thrust saturation in cruise is also a yaw-control fault, which is why it has no motor-out cruise mode. Together with its unstable speed–pitch mode (doubling in 0.56 s), this makes its cruise depend on all four motors and the controller at all times. Its flown power matches trim within +1.4 %.
- Trim against flown cruise power at the design speed: 223.6 vs 219.1 W (−2.03 %), 228.0 vs 220.4 W (−3.32 %), 239.7 vs 230.4 W (−3.88 %); the difference is the TECS speed controller settling, not a model error.

### 3.12 Low-charge and cold landings (G16)

Back transition and landing from 25 % charge (about 20–23 % at the back transition), calm and 6.5 m/s crosswind, three seeds.

| case | tilt-2p2 | quadplane | tailsitter | verdict |
|---|---|---|---|---|
| pack 15 °C | 4/6 (3) | 5/6 (3) | 3/6 | tie |
| pack cold-soaked at −10 °C | 0/6 | 0/6 | 0/6 | tie |

- With a warm pack, the battery cutoff fired briefly in the crosswind cells (tilt-2p2 2 runs, quadplane 1; 2.6–6.3 s). The tailsitter's 3 crosswind failures are its usual back-transition failures; it has no battery event.
- With the cold pack, every design hit the 2.50 V loaded-cell floor and stayed below the 3.0 V cutoff for up to 63.43 / 62.60 / 61.77 s (calm) and 37.27 / 41.77 / 52.74 s (crosswind). The pack only warmed to between −4 and −0.5 °C.

**Verdict.** This does not separate the designs; it sets an operating rule. A cold-soaked pack at 25 % charge cannot supply landing power for any of them. The team should require a pre-warmed pack or a higher landing reserve in cold weather.

### 3.13 Model-form sensitivity (G15, not scored)

![Model-form sensitivity](campaign-updated/figures/model-form-sensitivity.svg)

One model switch at a time on reduced G8 and G9 grids:

| switch | effect |
|---|---|
| dynamic stall off | tailsitter transitions 7/12 → 5/12; the cell decision changes from a tie of three to a tie of tilt-2p2 and the quadplane |
| flap-aware stall off | tailsitter 7/12 → 6/12; same change of decision |
| tail downwash lag off | no change |
| wind estimator replaced by a lag of the true wind (crosswind cells) | transition energy −9.1 / −5.5 / +1.0 %; passes unchanged |

VRS gate window (D-G1b) re-scored over every G8 and G9 run (successes: primary, with DOMAIN ignored / strict 20-rev / strict 50-rev / strict instantaneous):

| runs | tilt-2p2 | quadplane | tailsitter | pooled decision |
|---|---|---|---|---|
| G8, of 186 | 168 / 67 / 71 / 60 | 144 / 51 / 56 / 48 | 60 / 53 / 55 / 50 | tilt-2p2 on the primary count; tie of three on every strict count |
| G9, of 208 | 164 / 118 / 120 / 114 | 184 / 129 / 138 / 125 | 118 / 113 / 113 / 112 | tie quadplane, tilt-2p2 on the primary count; tie of three on every strict count |

**Reading.**
- The tailsitter's improvement depends partly on the uncalibrated F15 stall model, so the tailsitter's flown pass rates carry that uncertainty.
- The measured wind estimator costs tilt-2p2 and the quadplane energy in crosswind transitions but does not change any pass.
- The VRS result does not depend on the window length: 50 revolutions and the instantaneous flag give the same picture as 20 revolutions.

### 3.14 The new decision metrics (G17, reported, not scored)

| metric | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| static T/W / moment-balanced | 1.83 / 1.71 | 1.76 / 1.74 | 1.77 / 1.70 |
| landing-state T/W, plain / balanced / worst corner | 1.75 / 1.63 / 1.42 | 1.67 / 1.65 / 1.43 | 1.68 / 1.61 / 1.46 |
| landing reserve, hover-min (Wh); landing charge | 3.1 (58); 0.321 | 3.3 (59); 0.316 | 3.7 (60); 0.310 |
| hover authority roll / pitch / yaw | 4.52 / 4.38 / **1.12** | 6.12 / 6.14 / **0.61** | **1.30** / 2.60 / 6.00 |
| +15 % mass: collective margin; weakest axis | 0.59 g; yaw 1.23 | 0.57 g; yaw 0.63 | 0.56 g; roll 0.98 |
| −10 °C, low charge: collective margin; weakest axis | 0.33 g; yaw 0.98 | 0.37 g; yaw 0.45 | 0.39 g; roll 1.09 |
| end of conversion, nose-up pitch | 0.63 (14.5 m/s) | — | — |
| transition corridor, worst axis | pitch 0.63 at 14.5 m/s (1 point-axis below 1) | roll 0.10 at 14.5 m/s (front; 1 below 1) | roll 0.54 at 7 m/s (front; 9 below 1) |
| airplane envelope, worst axis | pitch 0.94 at 16 m/s | pitch 1.08 at 15 m/s | pitch 1.49 at 16.2 m/s |
| cruise modes (open loop) | short period −4.44 ± 4.72i, stable; slow spiral divergence (doubles in 5.9 s) | short period −4.88 ± 5.32i, stable; slow spiral divergence (doubles in 5.9 s) | speed–pitch divergence +1.25 1/s, doubles in 0.56 s; slow spiral divergence (doubles in 5.9 s) |
| tilt-servo peak hinge moment ÷ stall torque | 0.81, no overload | — | — |
| runs with a battery limit violation | 10 / 997 | 9 / 941 | 6 / 845 |
| runs over the VRS gate (max weight-seconds) | 515 / 997 (14.34) | 426 / 941 (11.54) | 33 / 845 (35.79) |
| status counts pass / limit / fail / domain | 405 / 8 / 69 / 515 | 390 / 6 / 119 / 426 | 348 / 3 / 460 / 34 |

How to use these numbers:
- **Landing T/W** is the honest thrust margin: at the end of the mission, on a partly discharged pack, with the rotors trimmed for moment balance. All three are between 1.61 and 1.65, and between 1.42 and 1.46 at the worst temperature corner.
- **Authority fractions below 1** show where the controller could saturate. The quadplane's hover yaw (from differential rotor torque and the lift-rotor cant) is below the requirement even in nominal hover. tilt-2p2's pitch at the end of conversion and in airplane mode at 16 m/s are short. The tailsitter's front-transition roll is short over a wide speed range.
- **Hinge loads:** the tilt servo of tilt-2p2 peaks at 81 % of its stall torque. That is enough margin in simulation, but it should be measured (audit item 7).
- **Battery-limit exposure** is small for every design (1 % of runs or less), all from cold and low-charge cases.
- **VRS exposure** is the main reliability caveat for tilt-2p2 and the quadplane (section 1.5). Of the tailsitter's 33 flagged runs, 18 are in the tail-quartering and tail-wind cells (135° and 180°) of G8 and G9, 7 in moderate or severe turbulence in G10, 6 are calm elevon jams in G14, and one each is in G1 (6.5 m/s head wind) and G11 (calm) (counted from `results.jsonl`).

### 3.15 The tailsitter probe (not scored)

The unscored probe ([campaign-updated/probe.md](campaign-updated/probe.md)) re-flew the tailsitter's G8 cells on the audited physics with the same six pre-registered settings of existing tuning parameters. **None of them improved it.**
- The best setting by the rule, a 65° hover lean limit, matched the unmodified aircraft exactly: 31/48 passes at 6.5 m/s or less, 14/32 on fresh seeds, at unchanged energy (+0.00 %).
- The faster pitch-up that helped on the old physics no longer helps, because the audited aerodynamics already removed most of the altitude-loss failures it fixed. An immediate flare is worse (6/48, disjoint interval).
- 20 of the 30 remaining failures fail only the stall-at-speed check of the back transition, and all 20 landed safely. Setting that check aside (not scored) would give 44/48 at ≤ 6.5 m/s and 13/15 at 6.5 m/s. This part of the gap depends on the configuration, on the release logic and on how strictly a stall-through is judged; only flight tests can settle it.
- Climb-aways while hovering broadside to a 10–12 m/s wind remain, and a larger lean limit does not remove them, so they need a heading strategy (a weathervane mode, not modelled).
- With the wing turned edge-on, the G9 records give the tailsitter an 8 m/s hold envelope at every gust level; head-on tilt-2p2 and quadplane reach 12 m/s, so the ranking holds.

---
## 4. Uncertainty-aware ranking

![Probability of ranking first and paired intervals](campaign-updated/figures/uncertainty-rank.svg)

**Setup** ([uncertainty/results.md](uncertainty/results.md)): 512 Latin-hypercube draws (seed 26) over 81 input dimensions (20 shared by all designs, 34 design-specific, 27 component), centred on the best-estimate set; 0 infeasible draws; 985 s on 2 workers; git `19ed725` plus uncommitted changes, code hash `fdbed056424e935e`. Shared inputs take the same value for every design in a draw, so the pairwise differences are paired. A replicate with 256 draws on seed 27 gives the same verdict on all 27 comparisons.

**Per-design spread** (median [90 % interval]):

| metric | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| reference-mission energy (Wh) | 189.2 [169.0, 214.0] | 191.2 [167.3, 222.8] | 197.1 [176.4, 224.2] |
| endurance at 15 °C (min) | 65.3 [55.6, 75.0] | 65.0 [54.4, 76.7] | 64.1 [54.2, 73.2] |

Each design's own 90 % band is 45–56 Wh wide, five to six times the largest nominal gap between designs (8.8 Wh).

**Pairwise differences** (nominal value; 90 % interval of the paired difference; verdict):

| metric | quadplane − tilt-2p2 | tailsitter − tilt-2p2 | tailsitter − quadplane |
|---|---|---|---|
| reference-mission energy (Wh) | +2.2 [−17.5, +24.5]; inconclusive (P > 0: 60 %) | +8.8 [−11.2, +29.4]; inconclusive (76 %) | +6.6 [−17.2, +27.8]; inconclusive (67 %) |
| endurance at 15 °C (min) | −0.4 [−8.5, +7.9]; inconclusive | −2.1 [−10.2, +6.0]; inconclusive | −1.7 [−10.5, +7.1]; inconclusive |
| endurance at −10 °C, cold-soaked (min) | −0.2 [−7.3, +8.5]; inconclusive | −1.8 [−8.6, +7.4]; inconclusive | −1.6 [−9.8, +6.9]; inconclusive |
| cruise power at the design speed (W) | +4.4 [−20.5, +33.6]; inconclusive | +14.2 [−11.1, +40.2]; inconclusive | +9.8 [−21.3, +37.7]; inconclusive |
| hover power (W) | −58 [−155, +39]; inconclusive | **−137 [−240, −42]; tailsitter better** | −80 [−184, +19]; inconclusive |
| static T/W | −0.073 [−0.166, +0.027]; inconclusive | −0.058 [−0.164, +0.052]; inconclusive | +0.014 [−0.091, +0.121]; inconclusive |
| moment-balanced worst-corner T/W | +0.091 [−0.034, +0.195]; inconclusive | +0.077 [−0.060, +0.207]; inconclusive | −0.014 [−0.099, +0.090]; inconclusive |
| stall speed (m/s) | +0.19 [−0.06, +0.44]; inconclusive | **+1.75 [+1.06, +2.50]; tilt-2p2 better** | **+1.56 [+0.81, +2.31]; quadplane better** |
| take-off mass (kg) | +0.017 [−0.273, +0.318]; inconclusive | **−0.825 [−1.116, −0.541]; tailsitter lighter** | **−0.842 [−1.134, −0.578]; tailsitter lighter** |

**Probability of ranking first** (P(rank 1)):

| metric | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| reference-mission energy | 50 % | 36 % | 15 % |
| endurance at 15 °C | 41 % | 38 % | 22 % |
| endurance at −10 °C, cold-soaked | 36 % | 38 % | 25 % |
| cruise power | 55 % | 33 % | 12 % |
| hover power | 0 % | 9 % | 91 % |

**Probability that a requirement is met** (conditional on the model): SKY3-001 at 15 °C 100 % for all three, cold-soaked at −10 °C 97 / 96 / 99 %; static T/W ≥ 1.8 at 15 °C 59 / 36 / 39 %, at the worst corner 5 / 2 / 4 %; moment-balanced worst-corner T/W ≥ 1.3 63 / 79 / 83 %.

**Said plainly: which differences are inside the uncertainty.**
- Every energy, endurance and cruise-power difference between the three designs is inside the uncertainty: the 2.2 Wh (1.2 %) between tilt-2p2 and the quadplane, the 8.8 Wh (4.7 %) between tilt-2p2 and the tailsitter, and the 6.6 Wh (3.5 %) between the quadplane and the tailsitter. The same holds for the 0.4–2.1 min endurance differences.
- The campaign's energy-type wins (G5 13 m/s for tilt-2p2; G5 19–24 m/s, best range, G6 hover-only and dash, G7 cold at altitude for the tailsitter) pass the 3 % rule at the best-estimate point, but none of them is "unc.-robust": none has a paired interval that excludes zero against both other designs.
- Resolved: the tailsitter's lower hover power (against tilt-2p2), its lower mass, and its higher stall speed. P(rank 1) for hover power is 91 % for the tailsitter.

**What drives the energy differences** (rank-regression on the draws): the cruise prop of each design (pusher 14×8.5, tilt 16×10, tailsitter 18×11), the MN501-S and AT3520 no-load current, the quadplane's stopped-rotor indexing drag, gear drag and the wing–boom and nacelle interference factor. For hover power: the hover installation loss and the structural mass of tilt-2p2. Model-form gaps that were **not** sampled: propeller slipstream on the wing, dynamic stall (only a ±30 % band on transition energy), fuselage lift, and the controller and estimator.

**Which rankings are inconclusive, and what measurement would settle them.** The experiment numbers refer to the audit's experimental validation campaign ([PHYSICS_AUDIT.md §6](PHYSICS_AUDIT.md#6-experimental-validation-campaign)).

| open question | why it is open | what would settle it | audit experiment |
|---|---|---|---|
| tilt-2p2 vs quadplane on energy, endurance and cruise power | 2.2 Wh nominal gap; cruise prop and motor no-load current dominate; declined parameter shifts worth 7.9 Wh | cruise-prop data (C_T, C_P against advance ratio); 4-wire winding resistance and I₀(ω) of the motors; drag of the pod, nacelles, stopped and indexed lift props | 2, 3, 4 |
| tailsitter vs the other two on energy | 8.8 Wh nominal gap against tilt-2p2; gear drag alone can reverse it | specify and fair the gear (a design decision), then measure installed drag; glide or tunnel test of the Oswald factor and profile drag | 4, 6 |
| SKY3-009a thrust margin for all three | depends on winding resistance, pack resistance and mass | propulsion bench (thrust, current, voltage at full throttle); pack resistance; weighed parts | 1, 2, 5 |
| cold-weather endurance and low-charge landing | lumped pack thermal model; cooling coefficient worth up to 5 min | pack discharge and thermal tests in the cold, pulse and cutoff behaviour | 5 |
| transitions and hover hold in wind (all "not established (model domain)" rows) | tilt-2p2 and quadplane landings in wind sit at the edge of the modelled vortex-ring band | a VRS-capable inflow model validated in that region (descending-rotor tests), or a simulated landing-profile study (descent rate and approach attitude in wind) followed by incremental flight tests; not a looser gate | 4, 9 |
| tailsitter back transition | stall-at-speed check and uncalibrated F15 dynamic-stall constants decide it | wing stall and flap-effect data; incremental flight of the back transition | 6, 9 |
| authority shortfalls (quadplane hover yaw, tilt-2p2 end-of-conversion pitch, tailsitter transition roll) and tilt-servo loads | static screening only | SIL/HIL of the controller with real actuators; hinge-load and servo bench tests | 7, 8 |
| motor-failure tolerance | no fault detection or fault-tolerant control modelled | implement fault-tolerant allocation, then SIL/HIL fault injection | 8 |

---

## 5. Coverage map

What was flown or computed, per group (runs counted as in the scoreboard; "decided / not established / reported" are decision rows):

| group | what it covers | runs | rows decided / not established / reported |
|---|---|---|---|
| G1 payload | 0–3 kg on fixed hardware; trim and flown | 165 | 8 / 3 / 0 |
| G2 mass growth | +0 to +30 % empty mass | 72 | 9 / 0 / 0 |
| G3 battery size | 6S3P–6S6P, mild and cold | 30 | 6 / 0 / 0 |
| G4 airframe size | scale ×0.85–×1.15, span ±0.3 m, clearance and transport checks | 102 | 13 / 1 / 0 |
| G5 cruise speed | 13–24 m/s, Wh/km, best speeds; flown at 15–22 m/s | 39 | 18 / 0 / 0 |
| G6 mission plans | 9 composed plans; 11 full plans flown for verification (every plan on tilt-2p2, the reference on all three); crossovers | 26 | 11 / 0 / 0 |
| G7 temperature and elevation | −10 to 40 °C, 0–3000 m | 120 | 25 / 0 / 0 |
| G8 wind transitions | 0–12 m/s × 5 directions × 6 seeds | 558 | 6 / 6 / 0 |
| G9 hover hold | 0–12 m/s × 3 directions × gusts 0 / 3.5 / 6 m/s × 4 seeds | 624 | 3 / 4 / 0 |
| G10 turbulence | none to severe at 6.5 m/s | 72 | 4 / 4 / 0 |
| G11 mismatch and sensors | 6 plant mismatches, 3 sensor profiles, 12 joint draws | 228 | 9 / 4 / 0 |
| G12 rotor failure | every rotor × 4 phases, half blade area × 2 phases | 312 | 5 / 2 / 0 |
| G13 battery temperature | cold-soaked vs pre-warmed; hot hover | 6 | 6 / 0 / 0 |
| G14 servo faults | every servo × jam / slow × 3 phases | 432 | 2 / 5 / 0 |
| G15 model-form sensitivity | 3 aerodynamic switches, wind estimator, VRS window (not scored) | 231 | 0 / 0 / 0 |
| G16 low charge and cold | 25 % charge, pack 15 °C or −10 °C | 36 | 2 / 0 / 0 |
| G17 reported margins | landing T/W, reserve, authority, modes, exposure (not scored) | 6 | 0 / 0 / 11 |
| **all** | | **3,059** | **127 / 29 / 11** |

Separate studies used here: the trade study (requirement compliance, prop-pitch sweep, wind-transition sweep, gust hold), the uncertainty study (512 draws), the cruise-control verification, the authority screening, the parameter-set review (including the gear sweep) and the unscored tailsitter probe.

**Not run** (each could change a conclusion):

| gap | why it matters |
|---|---|
| fault-tolerant control and fault detection | motor-out results (G12) describe inherent tolerance only; tilt-2p2's trim shows that continued cruise is possible |
| a weathervane hover mode for the tailsitter | its climb-aways and broadside hover hold come from a fixed heading |
| a different tailsitter back-transition strategy (release latched near stall speed, rotor-assisted high-α deceleration) | decides most of its wind failures; needs code changes |
| landing-profile study in wind (descent rate, approach attitude) | could take tilt-2p2 and quadplane landings out of the VRS band and settle the "not established" rows |
| hard-over servo failures | G14 froze servos near trim or slowed them |
| GNSS loss, battery cell failure, icing and rain | not modelled |
| structural strength, flexibility and vibration (audit F27) | the load limit is a fixed 2.5 g check, with no structural model |
| wind shear | not modelled |
| PX4 or ArduPilot in the loop (SITL) | every result uses this project's controller |
| mission-plan energy in steady wind | all G6 plans were flown in still air |
| resized propulsion for SKY3-009a | the quadplane and the tailsitter fail it with their current motors and props |
| cold endurance with the self-heating pack at altitude | G7 at altitude uses the isothermal lower bound |
| cost, manufacturing and maintenance | outside the flight simulator |

---

## 6. Method, limitations and reproduction

### 6.1 Method

- **Simulator.** Rigid-body flight dynamics with moving parts (tilting rotors and nacelles move the CG and carry angular momentum), blade-element rotor tables with validity flags and a time-averaged VRS gate, a coupled pack–bus–ESC–motor electrical solution with battery limits, a lumped battery thermal model, wing aerodynamics with dynamic and flap-dependent stall and downwash lag, Dryden turbulence and discrete gusts, a realistic sensor and estimator model with a measured-signal wind estimate and PX4-style reset handling. Time step 0.002 s; controller at 250 Hz. Energy converges to within 0.15 % at that step ([verification/convergence.md](verification/convergence.md)).
- **Controller.** This project's own controller: INDI rate control with weighted-least-squares allocation, a VTOL mode manager with quad-chute logic, TECS in airplane mode, and the surfaces-first cruise allocation. It is not PX4 or ArduPilot, and no design has fault detection or fault-tolerant control.
- **Designs.** The three presets as built, at the best-estimate parameter set (D-G2), with no per-design tuning for this comparison.
- **Scenarios and seeds.** As in the coverage map. Seeds are common random numbers across designs (the same turbulence and sensor streams per seed). G8 has six seeds and G9 four; the extra seeds were fixed before the run.
- **Decision rules** (fixed before any result was looked at, unchanged since the previous report): rates are decisive only if the 95 % Wilson intervals do not overlap; energy, power, endurance and range need more than 3 %; continuous robustness metrics (hold error, altitude loss, touchdown speed) need more than 25 % and disjoint seed spreads; envelopes need 2 grid steps, or 1 step with disjoint intervals at the runner-up's first failing point. D-G1 and D-G1b as in section 1.5. Energy-type rows carry the uncertainty study's paired interval and P(rank 1).
- **Attribution.** The changes against the previous report come from a four-step chain (physics re-flight, parameter set, scoring rule, seeds), each changing one thing in a fixed order ([campaign-updated/CHANGES.md](campaign-updated/CHANGES.md)). Physics is attributed as a group; the order of steps can matter.

### 6.2 Limitations

- No hardware validation; preliminary parameter evidence from web-search summaries (section 1.6).
- The VRS gate makes 29 rows "not established"; the gate is conservative by design, and the underlying rotor model is empirical in that region.
- Uncalibrated F15 stall constants; multiple trim equilibria in the transition-onset corridor; non-monotone convergence of peak electrical transients; spurious tailsitter gear-contact body rates.
- Only 2–6 seeds per cell: a single run can move a tie, so treat rates near the Wilson boundary as fragile (G8 12 m/s is the example).
- Twelve joint draws in G11 are few; the uncertainty study covers parameters, not model form.
- Composed mission energies use flown calm segments; wind and turbulence energy enter only through G8.
- The G7 cold endurance at altitude uses the isothermal pack (a lower bound); G13 has the self-heating model at sea level only.
- The trade study and the campaign give slightly different hover crossover times (about 2.6 min against 2.95 min between tilt-2p2 and the quadplane), because the trade study uses trimmed hover power and the campaign uses flown segment power.

### 6.3 Reproduction

Code version: commit `c907801` (this report, the campaign-3 code and its results). The campaign results were generated on git `d51dd7e` plus the uncommitted campaign-3 files, code-version tag `campaign-3-ff53b23bee4c`, code hash `4db333620b73ab93`, Node v22.23.5. The trade study, uncertainty study, cruise-control and authority runs were made on git `19ed725` plus uncommitted changes (code hashes in each file).

On later code (the motor-placement study, from commit `812be87`) the campaign's code-version tag is different, so `scripts/campaign.js` flies every run again instead of reading a cache; `scripts/campaign-report.js` still reproduces `figures/` and `tables.md` exactly from the committed results ([campaign-updated/README.md](campaign-updated/README.md#reproducing-on-todays-code)).

```sh
# design-comparison campaign (about 2 h 23 min on 3 workers)
node scripts/campaign.js --list --workers 3 --out docs/campaign-updated   # expansion and runtime estimate, runs nothing
node scripts/campaign.js --workers 3 --out docs/campaign-updated          # full campaign (resumable)
node scripts/campaign-report.js --in docs/campaign-updated                # figures/ and tables.md
node scripts/campaign-probe.js --workers 3 --out docs/campaign-updated    # unscored tailsitter probe
node scripts/campaign.js --quick --no-write --out docs/campaign-updated   # smoke test

# supporting studies
node scripts/trade-study.js --workers 2                                   # docs/trade-study/results.md
node scripts/uncertainty-study.js --draws 512 --workers 2                 # docs/uncertainty/results.md
node scripts/uncertainty-study.js --draws 256 --seed 27 --workers 2 --out <scratch-folder>   # seed replicate
node scripts/physics-metrics.js all                                       # parameter-set and physics metrics
node scripts/fw-control-check.js all --workers 2 --compare on --out docs/verification   # cruise-control verification
node scripts/authority.js                                                 # control-authority screening
```

The two figures added for this report, `campaign-updated/figures/gear-drag-sensitivity.svg` and `campaign-updated/figures/run-status.svg`, were drawn by a small one-off generator in the same style as the campaign figures, with the data copied from [PARAMETER_SET.md](PARAMETER_SET.md) §11.3 and the header of [campaign-updated/summary.md](campaign-updated/summary.md). The wind / still-air split of the model-domain runs (section 1.5) and the G8 and tailsitter domain counts (sections 3.5 and 3.14) were counted directly from `docs/campaign-updated/results.jsonl` (a run is "in wind" when its mean wind speed is above zero).

**Source documents:** [campaign-updated/summary.md](campaign-updated/summary.md), [campaign-updated/tables.md](campaign-updated/tables.md), [campaign-updated/README.md](campaign-updated/README.md), [campaign-updated/CHANGES.md](campaign-updated/CHANGES.md), [campaign-updated/probe.md](campaign-updated/probe.md), [PARAMETER_SET.md](PARAMETER_SET.md), [uncertainty/results.md](uncertainty/results.md), [trade-study/results.md](trade-study/results.md), [TRADE_STUDY.md](TRADE_STUDY.md), [verification/cruise-control.md](verification/cruise-control.md), [verification/control-authority.md](verification/control-authority.md), [verification/convergence.md](verification/convergence.md), [PHYSICS_AUDIT.md](PHYSICS_AUDIT.md), [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md), and the previous report [DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md).
