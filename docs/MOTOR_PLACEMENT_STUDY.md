# Sky 3-1 motor-placement study: ten ways to place the four motors of the tilt-2p2

**Status: DRAFT, results pending.** This version holds only the parts that do not depend on the flown results: the request, the ten configurations and why each was chosen, the prop-strike geometry, how to test every variant in the browser simulator, and the method. Every flown result, structural result and manufacturability score is a marked placeholder (`<!-- RESULTS:… -->`) until the study campaign finishes. Numbers labelled **"screening estimate, before flights"** come from quick trims in the pre-registration ([placement-study/PLAN.md](placement-study/PLAN.md)); they motivated the hypotheses and are **not** study results.

The main design is the **tilt-2p2**: two front tilt rotors (they tilt from hover to cruise) and two rear lift rotors (they stop in cruise), on twin booms with an H-tail. The study keeps those four motors, their props, the battery, the payload and the controller, and moves the motors around. Each of the ten placements was chosen because it should either fly better (**P**) or be easier and more robust to build (**M**); two were chosen for both (**P+M**). Every placement is compared pairwise with the same reference airframe. There is **no overall winner**: the report gives a scorecard per variant and the team decides (PLAN §4.4).

---

## At a glance

<!-- RESULTS:at-a-glance
One line per variant that answers the user's question directly: does this placement improve flight / aerodynamic
performance, or make manufacturing easier or more robust, and at what cost? Use the §4.4 verdict vocabulary, the
structural flags (§5) and the rubric verdict (§6). Name the selection claim (P / M / P+M) and say whether it was
confirmed, refuted or left inconclusive (§7). No aggregate winner, no ranking by totals.
-->

*Pending the study campaign.*

---

## 1. Request, scope and caveats

### 1.1 The request, in the user's words

> "After finishing the fixes and the second version of the original design comparison, please run another design comparison. This should focus on the 2p2 plane design where you evaluate different versions of the motor placement on the plane. For example, one where the front motors are on the wingtips or other rearrangements of how the motors are placed. Please choose around 10 different motor placement configurations. Choose a placement configuration if you believe the design will improve flight and aerodynamic performance OR it will make manufacturing more robust and easier. A placement config doesn't have to fulfil both to be chosen, just one is fine. In the design comparison review, include analysis on the manufacturability and structural robustness of each configuration design alongside performance results"

> "make sure that these variants are included in the simulator browser as well so that we can test each of the 10 ourselves, make it so if the 2p2 tiltrotor design is selected it allows for further customization of a preset design to use"

A later request applies to every aircraft, including these variants:

> "also for all the aircraft, remember that alongside these motors there will also be surfaces such as ailerons rudder and elevator to control the aircraft in cruise mode as if it is just flying normally. please make sure that this consideration is implemented."

and its revision: "wait you dont need to add a rudder in every design. in fact, i think the way it is implemeted already is good. make sure it is surfaces only in cruise or whatever is most optimal for a movement/manuever/etc."

How the study answers each part:

| part of the request | where it is answered |
|---|---|
| about 10 placement configurations of the tilt-2p2, each chosen for performance or for manufacturing | section 2 (selection rule, reasons, screening) |
| performance results | sections 3, 4 and 7 |
| structural robustness of each configuration | section 5 |
| manufacturability of each configuration | section 6 |
| every variant testable in the browser simulator, as an editable starting point | section 9 (click paths and URLs checked in the running app) |
| surfaces fly the aircraft in cruise | every variant keeps the tilt-2p2 ailerons, elevator and rudder and the surfaces-first cruise allocation (PLAN §3.2 F4; section 1.4) |

### 1.2 What the study is, and what it is not

- **A simulation study.** Every result comes from this project's 6-DOF simulator and controller. Nothing has been built or flown, and no number replaces a bench or flight test.
- **Pre-registered.** The selection, the parameter changes, the fairness rules, the hypotheses, the decision rules, the structural method and the manufacturability rubric weights were fixed in [placement-study/PLAN.md](placement-study/PLAN.md) on 2026-12-23, before any study flight. Changes made later are listed there as Deviations D1–D3 (section 10.6).
- **Pairwise against one reference.** Each variant is compared with `ref` only (not with other variants), on common random numbers (the same wind, gust and navigation-error realisations per seed).
- **No aggregate winner.** Rows are not weighted or summed. A placement that "wins" on energy and "loses" on manufacturability is reported as exactly that.
- **One controller for all.** No variant gets its own gains, limits or mission logic (F5). The controller's internal model is each variant's own built model, as for every preset. A placement that would need retuning shows up here as a weakness, not as a tuned result.
- **No fault-tolerant control.** Motor and servo faults are injected in the plant only; the controller is not told. G12 and G14 therefore measure inherent tolerance, as in the earlier comparisons.

### 1.3 What "the reference" is

The reference `ref` (`tilt-2p2@ref`) is the current tilt-2p2 preset with three study-wide settings that every one of the 11 designs carries (PLAN §3.1, `src/vehicle/placements.js`):

1. **Segmented boom drag (extension E1), 0.05 m segments.** Booms, rotor bars, pod beams, the tail boom and the cross-shaft are split into short drag bodies so that only the parts inside a rotor wash see it. The plain preset lumps each boom into one body; that lumped body would put a whole half-boom under a rear disc in some variants (a 4.3 % hover download artefact for `wingtip-tilt` in screening, PLAN §2.4).
2. **Strike-free tilt range (rule F7).** The front tilt servos are limited to −15°…100° instead of the preset's −20°…100°, because at −20° the reference's own front props hit its booms (section 8).
3. **Explicit neutral values** of the new placement switches (mount, cant, pusher, shared tilt, tail boom, swirl off). They equal the builder defaults and change nothing in the model; they exist so the browser editor can show them.

Because of setting 1, the reference's absolute numbers differ from the tilt-2p2 of [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md): hover power 1150 W against 1117 W with lumped drag (+2.9 %), cruise power 222.2 W against 222.5 W (PLAN D1 item 10, D2 item 7). Compare a variant with `ref`, never with the plain preset or with the numbers of the earlier report.

`ref-asbuilt` is the same reference with the unclipped −20° servo limit. It is flown as a link sensitivity (section 8), not as a primary design.

**Reference geometry** (PLAN §1.3; `src/vehicle/presets.js`):

| item | reference value |
|---|---|
| wing | span 2.50 m; chord 0.31 m root / 0.22 m tip; centre panel 0.80 m (3 panels); dihedral 2°; incidence 2°; ailerons 0.44–0.92 of the semi-span, 25 % chord, ±20° |
| fuselage | nose at x 0.55 m, length 1.0 m |
| booms | 2 × Ø25 mm at y ±0.41 m, z 0.02 m, from the front pivot to the H-tail |
| tail | twin-boom H-tail at x −1.00 m; area 0.105 m², span = 2 × booms.y; fin area 0.064 m², fin height 0.20 m; tail efficiency η 0.95; elevator and rudder |
| front pair (tilt) | on the boom fronts, pivot x 0.70 m, hub z −0.06 m; 16x10 folding prop on an MN501-S KV360, tractor; tilt hinge in pitch, pivot offset 0.05 m; cruise at 90°, 90°/s; used by the hover allocation |
| rear pair (lift) | on the booms, x −0.54 m, hub z −0.06 m; 20x6.5 lift prop on an MN501-S KV360; stopped in cruise |
| pack, payload, avionics | 6S4P P45B at x −0.1859 m; payload 1.5 kg at x 0.06 m; avionics at x 0.36 m |
| landing gear | skid legs at x 0.30 / −0.40 m, z 0.25 m; drag area 0.0025 m² (section 1.5) |
| servos | 6: aileron L, aileron R, elevator, rudder (both rudders on one servo), tilt L, tilt R |

The x axis points forward from the datum, y to the right, z down (so a positive z is lower).

### 1.4 Control surfaces on every variant

Every variant keeps the tilt-2p2 ailerons, elevator and rudder, and in wing-borne cruise it flies on them under the same surfaces-first allocation as the reference (differential thrust only as a secondary stage; PLAN §1.1 and F4). Surfaces change only where the geometry forces it:

- `wide-booms`: the H-tail spans 2 × 0.55 = 1.10 m at the same area (0.105 m²), so its chord drops to about 95 mm (F3).
- `swap-pusher` and `tailboom-bars`: the booms no longer reach the tail, so a conventional tail sits on a central tail boom. Its area (0.1108 m²), span (0.842 m) and fin area (0.0629 m²) keep the reference's tail volumes with a 0.90 tail efficiency for the fuselage wake (rule R-TAIL, F3). The twin fins become one central fin with one rudder on the same single rudder servo, so the servo count is unchanged. Chord fractions and deflection limits are unchanged (F4).
- `wingtip-tilt`: the aileron span (0.44–0.92 of the semi-span) is unchanged, so the wingtip pods sit outboard of the ailerons (F4).

### 1.5 Landing-gear drag: every design flies a faired-leg budget

All 11 designs carry the preset's skid-gear drag area of **0.0025 m²** (`gear.CdA`, frontal). This is a **budget for faired legs**, not the drawn gear. The builder's 3-D geometry draws four Ø12 mm legs 0.23 m long; unfaired, they would be about 0.0121 m² (4.9 times the budget). Four bare Ø10 mm legs would be about 0.005 m² ([DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) §1.4; [PARAMETER_SET.md](PARAMETER_SET.md) §11.3; PLAN D1 item 8).

Drag booked on top of the budget: `low-boom`'s wing-to-boom saddles (+0.0006 m², a stand-in on the gear drag), `collective-shaft`'s cross-shaft fairing (its own drag body), and nothing for `wingtip-tilt`'s front legs, which are the same legs on extended rear booms (D1 item 8).

**Why this matters less here than in the three-design comparison.** Every placement difference is paired against a reference that carries the same gear budget, so most of the gear drag cancels in the difference. It does not cancel completely: a variant with a different mass or cruise power reacts slightly differently to extra drag, and every absolute energy and endurance number moves with the gear (in the earlier report, tilt-2p2's reference-mission energy rose from 188.0 Wh at the budget to 195.9 Wh at 0.005 m² and 219.2 Wh at 0.0121 m²).

<!-- RESULTS:gear-sensitivity
Steady-state sensitivity of each variant − ref Δ (mission energy, cruise Wh/km, endurance) at gear CdA 0.0025 /
0.005 / 0.0121 m² (verdict task). State whether any verdict tier changes.
-->

*Gear-drag sensitivity of the placement differences: pending.*

### 1.6 Structures and manufacturability are preliminary

The structural numbers (section 5) are **preliminary sizing and screening** under audit finding F27: Euler–Bernoulli beams, thin-wall torsion, handbook material values and the builder geometry, applied identically to every design (PLAN §5). They are good for comparing placements with each other; they do not clear any part for flight. The manufacturability rubric (section 6) uses proxies generated by fixed rules from the builder geometry and a generated parts list, with weights fixed before any flight.

### 1.7 Screening numbers, partial data and model gaps

- **Screening numbers** in sections 2 and 7 come from quick trims on a copied tree (PLAN Appendix A, 2026-12-23) and from the re-screen of the frozen designs on this tree (PLAN D2 item 7, 2026-12-24). They are labelled "screening estimate, before flights" wherever they appear.
- **No conclusion in this draft uses partial campaign data.** The campaign was still running when this draft was written.
- **Physics not in the primary runs:** propeller swirl on the wing, rotor–rotor wake interaction in transition, and pusher wake ingestion. Swirl and pusher-wake loss are flown as sensitivities (section 10.5). The direction each omission biases the comparison is listed in section 10.5.

---

## 2. The ten configurations

### 2.1 How they were chosen

Three design lenses (aero-first, manufacturing-first, control/safety-first) proposed 21 candidates. Each was built on a copied tree, checked for prop clearance, packaging and trunk transport, and screened with quick trims (PLAN Appendix A). A candidate was selected when it met three conditions (PLAN §2.1):

1. **Rule.** It is expected to improve flight or aerodynamic performance, **or** to make manufacturing more robust or easier. One of the two is enough.
2. **Coverage.** Together the selection covers the design space: front and rear stations, wingtip / wing / boom mounts, which pair tilts, tractor and pusher, vertical offset, cant, lateral spacing, boom and tail-boom layout, and the number of tilt actuators.
3. **Representability.** The simulator can represent it faithfully, or the extension it needs is small (the extensions E1–E12 of PLAN §2.4, all now in the code).

Every selected variant keeps the 2+2 architecture: four MN501-S KV360 motors, 16x10 folding props on the tilting pair and 20x6.5 lift props on the fixed pair. The two exceptions are forced and stated: `short-pods` needs 18x11 front props (section 2.6), and `swap-pusher` turns its tilting 16x10 props into pusher-handed blades.

| # | id | name | criterion | what changes | flown tilt range (F7) | proposed by |
|---:|---|---|---|---|---|---|
| 0 | `ref` | tilt-2p2 reference | — | nothing (study-wide settings only) | −15°…100° | — |
| 1 | `wingtip-tilt` | Wingtip front tilt pods | P | front tilt pods move to the wingtips (y 1.25 m) on pod beams | −15°…100° | aero, ctrl, mfg |
| 2 | `wide-booms` | Wide booms | P | booms, both rotor pairs and the tail ends move from y 0.41 to 0.55 m | −15°…100° | aero, ctrl |
| 3 | `long-front-arm` | Long front arm | P | front pivots move forward from x 0.70 to 0.80 m | −15°…100° | aero |
| 4 | `short-pods` | Close-coupled front pods | M | front pivots move aft to x 0.59 m, with 18x11 front props (forced) | −14°…100° | mfg |
| 5 | `underslung-lift` | Under-slung rear lift rotors | P | rear motors hang inverted under the boom (hub 80 mm below the boom axis) | −15°…100° | aero |
| 6 | `canted-lift` | Canted rear lift rotors | P | rear lift rotors canted 10° in the torque-aiding sense | −15°…100° | ctrl (aero screened 5° / 8°) |
| 7 | `low-boom` | Low booms, strike-free tilt | P+M | booms 50 mm lower on saddles; tilt range −28°…95° without a strike | −28°…95° | ctrl |
| 8 | `swap-pusher` | Swapped pairs: front fixed lift, rear pusher tilt | P+M | the tilting pair moves to the rear as pushers, the lift pair to the front; conventional tail on a central tail boom | −10°…100° | mfg, ctrl |
| 9 | `tailboom-bars` | Rotor bars + central tail boom | M | booms end at the rear rotors; conventional tail on one central tail boom | −15°…100° | mfg |
| 10 | `collective-shaft` | Collective tilt cross-shaft | M | one servo drives both front pods through a cross-shaft; rear cant 15°, front cant 6° | −15°…100° | mfg |

*Sources: PLAN §2.2 and §3.1; frozen values in `src/vehicle/placements.js`; flown tilt ranges from the E4 sweep (PLAN D2 item 6). Criteria: five performance-led (#1, #2, #3, #5, #6), three manufacturing-led (#4, #9, #10), two both (#7, #8). #4 was relabelled from P+M to M in the pre-flight review, because its performance gain comes from the forced prop change.*

![Top and side views of the 11 designs](placement-study/figures/views-all.svg)

*Figure 2.1: the reference and the ten variants side by side, drawn from the builder geometry. Per-design views are in each subsection below.*

**What every variant also gets (fairness rules, PLAN §3.2; full table in section 10.2).** The same payload, pack, motors and props (F1); the cruise-pose centre of gravity put back at the reference station, 30.05 % of the mean aerodynamic chord, by moving the battery (rule R-CG, F2); the reference tail volumes (R-TAIL, F3); the same controller (F5); the strike-free tilt range (F7); a wing-mass factor, harness-mass change and tube-wall change from the same structural re-sizing rule applied to every design (F9, F11). Printing every parameter difference against `ref`: `node scripts/placement-deltas.js all`.

### 2.2 Screening estimate, before flights: all designs at a glance

Quick trims of the frozen designs at 15 °C with segmented drag (PLAN D2 item 7). Δ is against `ref`. **Screening estimate, before flights; not study results.**

| id | MTOW kg | static margin % | hover W (Δ %) | cruise W at 17 m/s (Δ %) | ref. mission Wh (Δ %) | endurance min | static T/W | balanced T/W, worst corner | transport (pieces, layers, stack) |
|---|---:|---:|---|---|---|---:|---:|---:|---|
| `ref` | 8.143 | 15.3 | 1150 | 222.2 | 188.3 | 65.3 | 1.829 | 1.380 | 10, 2, 270 mm |
| `wingtip-tilt` | 8.553 | 15.3 | 1235 (+7.4) | 228.6 (+2.9) | 194.8 (+3.4) | 62.1 | 1.741 | 1.313 | 10, 4, 426 mm |
| `wide-booms` | 8.181 | 18.7 | 1158 (+0.7) | 222.4 (+0.1) | 188.6 (+0.2) | 65.2 | 1.820 | 1.373 | 10, 3, 440 mm |
| `long-front-arm` | 8.206 | 15.1 | 1155 (+0.5) | 222.8 (+0.3) | 188.9 (+0.3) | 65.1 | 1.815 | 1.461 | 10, 2, 270 mm |
| `short-pods` | 8.091 | 15.1 | 1089 (−5.3) | 225.4 (+1.5) | 189.7 (+0.7) | 65.3 | 1.992 | 1.479 | 10, 2, 270 mm |
| `underslung-lift` | 8.143 | 15.7 | 1138 (−1.0) | 222.2 (0.0) | 188.2 (−0.1) | 65.5 | 1.829 | 1.380 | 10, 2, 270 mm |
| `canted-lift` | 8.143 | 15.3 | 1163 (+1.1) | 222.2 (0.0) | 188.6 (+0.1) | 65.1 | 1.829 | 1.380 | 10, 2, 270 mm |
| `low-boom` | 8.240 | 15.7 | 1171 (+1.9) | 225.9 (+1.7) | 191.6 (+1.7) | 63.9 | 1.807 | 1.363 | 10, 3, 330 mm |
| `swap-pusher` | 7.998 | 18.6 | 1102 (−4.1) | 218.1 (−1.8) | 184.3 (−2.1) | 67.4 | 1.862 | 1.424 | 11, 2, 344 mm |
| `tailboom-bars` | 8.144 | 15.3 | 1141 (−0.8) | 222.4 (+0.1) | 188.4 (0.0) | 65.4 | 1.828 | 1.379 | 11, 2, 344 mm |
| `collective-shaft` | 8.373 | 15.4 | 1261 (+9.7) | 231.7 (+4.3) | 197.6 (+4.9) | 60.9 | 1.778 | 1.334 | 10, 3, 342 mm |

One screening fact that the requirement check of the study (section 3) has to confirm or not: the static thrust-to-weight of `wingtip-tilt` (1.741) and `collective-shaft` (1.778) is below the 1.8 of requirement SKY3-009a ("VTOL thrust-to-weight ≥ 1.8"; a take-off value below 1.8 is graded "fail" in `src/analysis/requirements.js`, which the decision rules would flag "disqualifying unless fixed"). The app's quick trade study already tags both designs "1 hard fail" for this (section 9.5). The reference itself has only 0.029 of margin (1.829).

### 2.3 #0 `ref`: the reference

![Top and side views of ref](placement-study/figures/view-ref.svg)

*Figure 2.2: `ref`, the current tilt-2p2 with the study-wide settings (section 1.3).*

Its geometry is the table in section 1.3. Screening (D2): MTOW 8.143 kg, cruise-pose CG 30.05 % MAC, static margin 15.3 %, stall speed 11.31 m/s (trim) / 12.26 m/s (builder), minimum prop-disc clearance over the flown tilt range 13.2 mm, static tip-over angles 55.6° forward / 60.5° back / 62.1° lateral.

### 2.4 #1 `wingtip-tilt`: wingtip front tilt pods (P)

![Top and side views of wingtip-tilt](placement-study/figures/view-wingtip-tilt.svg)

*Figure 2.3: `wingtip-tilt`.*

**What changes** (PLAN §3.1; D1 items 6–7; D2 item 1):
- The front tilt pods move from the boom fronts to the wingtips: mount `wingtip` (y = span / 2 = 1.25 m), pivot x 0.70 m (unchanged), hub z −0.094 m (the same hub height above the tip chord as the reference hub above its boom).
- Each pod sits on a **pod beam** (extension E2): a Ø25 mm tube from 20 mm ahead of the pivot to the local quarter chord, its axis 30 mm below the pivot. It gets mass, drag, clearance checks and transport like a boom.
- Spin sense unchanged (`spinRight +1`): inboard blade up in cruise, turning against the tip vortex.
- The rear booms are extended forward to x 0.32 m (extension E3) so they still carry the front gear legs; the gear footprint is unchanged (F8).
- Booked from the structural re-sizing: wing-mass factor **1.115** (pre-registered 1.15; recorded in D2 because it differs by more than 0.03), harness **+0.125 kg** at x −0.01 m (about 1.7 m more power wiring and 1.7 m more servo wiring by the fixed routing rule).
- Battery moved to x −0.2012 m (R-CG). Ailerons unchanged, so the pods sit outboard of them.

**Why it was chosen (P).** It is the user's own example. Tractor rotors at the tip turning against the tip vortex are the classic aerodynamic argument: the swirl partly cancels the tip vortex, which lowers induced drag. The pod rotation sense was checked to be the beneficial one. The geometry limits the effect: the disc diameter is 0.16 of the span, only the inboard half of the disc lies ahead of the wing, and the disc sits about 1.7 diameters ahead of the leading edge. **The simulator's base model has no swirl**, so the benefit can only show in the swirl sensitivity, which is switched on for the reference and every tractor design together (F10). The hover yaw arm is about three times the reference's.

**Screening estimate, before flights** (Appendix A review row; D2 item 7):
- Mass +0.41 kg (MTOW 8.553 kg); hover power +7.4 %; cruise +2.9 %; reference mission +3.4 %; endurance 62.1 min against 65.3 min.
- Hover yaw authority fraction 2.98 against 1.16 (above 1 means the available yaw moment exceeds the requirement); roll inertia 2.37 against 0.87 kg·m².
- Hover collective authority **0.77 g**, below the 0.8 g floor ("limited").
- In cruise, full rudder gives only **0.79** of the yaw moment needed after one tilt motor fails (reference 2.49).
- Swirl sensitivity on the frozen tree (D1 item 4): swirl lowers cruise power by 3.75 % for `wingtip-tilt` and 1.83 % for `ref` in the simulator (2.51 % and 0.61 % in a lifting-line cross-check), so it narrows the difference by about 1.9 points.
- Transport: 4 layers, 426 mm stack (reference 2 layers, 270 mm); the pods ride on the transport-critical outer wing panels.
- Structural screening (manufacturing lens): wing-root hover bending moment about twice the reference's, tip twist about 1.8° at hover maximum thrust, whirl-flutter estimate about 42 m/s, which would be flagged.

**Pre-registered hypotheses:** WT-1 to WT-8 (section 7). One planned sensitivity, a larger fin that fixes the cruise motor-out yaw shortfall (`wingtip-tilt-fin`), was not built, so WT-5's cost part is untested (D2 item 10.4).

### 2.5 #2 `wide-booms`: wide booms (P)

![Top and side views of wide-booms](placement-study/figures/view-wide-booms.svg)

*Figure 2.4: `wide-booms`.*

**What changes** (PLAN §3.1; D2 item 1):
- Booms move outward from y 0.41 to 0.55 m. Both rotor pairs, the fins and the H-tail ends move with them; the H-tail span becomes 1.10 m at the same area (0.105 m², chord about 95 mm).
- The reference wing panel cuts are kept (0.80 m centre panel), so each boom now sits 150 mm outboard of the panel joint and the outer-panel root joint carries the boom loads. The alternative cut is the sensitivity `wide-booms-cs110` (section 2.14).
- Harness +0.044 kg at x −0.08 m; battery at x −0.1879 m.

**Why it was chosen (P).** Larger roll and yaw arms for hover, where yaw is the weakest axis (reference yaw authority fraction 1.16). The rear discs also move further from the fuselage (inner disc edge to fuselage side 46 → 186 mm), a blockage benefit the model does not represent and that is not scored. The higher static margin comes from the wider, higher-aspect-ratio tail (a confound of rule F3) and is not counted as a benefit.

**Screening estimate, before flights:** hover yaw authority 1.56 (+34 %) and roll 4.91 (+11 %) (Appendix A); static margin 18.7 % against 15.3 %; hover +0.7 %, cruise +0.1 %, mission +0.2 % once its harness is booked (D2; Appendix A, without the harness, had hover −0.1 %); cruise rudder-to-motor-out ratio 1.87 (still above 1); lateral tip-over angle 68.5° against 62.1°; transport 3 layers, 440 mm.

**Pre-registered hypotheses:** WB-1 to WB-5.

### 2.6 #3 `long-front-arm`: long front arm (P)

![Top and side views of long-front-arm](placement-study/figures/view-long-front-arm.svg)

*Figure 2.5: `long-front-arm`.*

**What changes:** front tilt pivots move forward from x 0.70 to 0.80 m. Harness +0.029 kg at x 0.31 m; tube walls +0.011 kg (F11 re-sizing against the reference, booked as mass only at the CG station, D2 item 1); battery at x −0.2450 m.

**Why it was chosen (P).** Moving the front rotors forward moves the hover thrust centre forward, closer to the centre of gravity. The rotors then share the weight more evenly, which raises the moment-balanced thrust margin (the thrust available while still holding pitch trim; SKY3-008).

**Screening estimate, before flights:** moment-balanced T/W 1.890 against 1.754 (+7.8 %) and worst temperature corner 1.497 against 1.389 in Appendix A; 1.806 / 1.461 against 1.705 / 1.380 on the frozen tree (D2). Energy a tie (mission +0.3 %). Hover pitch authority −7 % (pitch inertia +15 %). Manufacturing-lens estimate: front cantilever bending at the clamp +16 %, first bending frequency −20 % (about 18.9 → 15 Hz).

**Pre-registered hypotheses:** LA-1 to LA-5.

### 2.7 #4 `short-pods`: close-coupled front pods (M)

![Top and side views of short-pods](placement-study/figures/view-short-pods.svg)

*Figure 2.6: `short-pods`.*

**What changes:**
- Front tilt pivots move aft from x 0.70 to 0.59 m, with **18x11 folding front props**.
- The prop change is **forced**: with the 16x10 at x 0.59 m the worst-corner moment-balanced T/W is 1.270, below the 1.3 limit of SKY3-008 (F1; 1.267 on the frozen tree). Its own effect is reported separately and not credited to the placement (decomposition designs `short-pods-16x10` and `prop-18x11-x070`, section 2.14).
- The battery alone cannot restore the CG inside the fuselage, so the payload bay moves from x 0.06 to 0.085 m and the battery goes to x −0.1462 m (F2).
- Harness −0.025 kg, tube walls −0.012 kg.
- Flown tilt range −14°…100°: the larger prop reaches the boom earlier (10 mm clearance at −14.5°, contact at −17.0°).

**Why it was chosen (M).** Shorter, stiffer front cantilevers, less boom tube and less wiring. The performance gain screened for it comes from the larger prop, which is why the review relabelled it from P+M to M.

**Screening estimate, before flights:** hover −5.3 % (D2), of which the prop alone gives −4.8 % and the aft shift alone +0.2 % (decomposition rows, D2; Appendix A: −5.2 % and +1.0 %); cruise +1.5 %; mission +0.7 %; static T/W 1.992; worst-corner balanced T/W 1.479; cell current 45 A against 40.6 A (SKY3-009a warning, Appendix A notes); the 10 m/s side-wind hover trim was infeasible in Appendix A screening; minimum disc clearance over the flown range 10.7 mm. Manufacturing-lens estimate: front cantilever 18 % shorter (0.512 m), first bending frequency +33 % (18.9 → 25.2 Hz).

**Pre-registered hypotheses:** SP-1 to SP-7. The M claim is confirmed only if the stiffness ordering (SP-6) is "better" and the rubric (SP-7) is not "worse".

### 2.8 #5 `underslung-lift`: under-slung rear lift rotors (P)

![Top and side views of underslung-lift](placement-study/figures/view-underslung-lift.svg)

*Figure 2.7: `underslung-lift`.*

**What changes:** the rear motors hang inverted under the boom, hub z −0.06 → +0.10 m (80 mm below the boom axis, prop below the boom). The `pusher` flag only draws the motor on the other side of the prop; it has no physics effect. The rotation seen from above is unchanged, so the inverted motors take opposite-hand 20x6.5 blades. No CG change; the flipped mounts are the same parts (not booked, below 0.1 % of MTOW, F9).

**Why it was chosen (P).** With the prop below the boom, the boom sits in the slower inflow above the disc instead of in the fast wake below it, so it pushes down on the aircraft less in hover (download).

**Screening estimate, before flights:** hover download 2.19 → 1.43 % of thrust and hover power −1.0 % (Appendix A; D2 −1.0 %), visible only with segmented drag. That sits exactly on the 1 % tie floor, so the expected verdict is "tie or small better". Ground clearance of the rear props 310 → 150 mm (still above the 50 mm minimum). Tip-over angles slightly larger than the reference's (56.8° / 61.6° / 63.2°).

**Pre-registered hypotheses:** UL-1 to UL-3.

### 2.9 #6 `canted-lift`: canted rear lift rotors (P)

![Top and side views of canted-lift](placement-study/figures/view-canted-lift.svg)

*Figure 2.8: `canted-lift`.*

**What changes:** the rear lift rotors are canted 10° in the torque-aiding sense (the tilted thrust adds a yaw moment in the same direction as the motor torque reaction). The angle was chosen by a fixed rule (PLAN §3.3): the smallest of 5° / 8° / 10° / 12° with a hover yaw authority fraction of at least 1.25, rate-limited yaw acceleration at least 30 % above the reference, and a feasible 10 m/s side-wind hover trim. The rule was re-run on this tree before flights and kept 10° (D1 item 3).

**Why it was chosen (P).** Yaw authority from thrust vectoring, for about 1 % hover power; yaw is the weakest hover axis.

**Screening estimate, before flights:** hover yaw authority 1.29 against 1.16 (+11 %), rate-limited yaw acceleration 3.17 against 2.25 rad/s² (+41 %), hover +1.1 %, mission +0.1 % (Appendix A; D2 hover +1.1 %); ground clearance 266 mm. **Caveat found before flights (D1 item 3):** with the strike-free tilt range (−15°), hover yaw is limited by the front pods' back-tilt, and the yaw fraction is 1.122 for `ref` and 1.129 for 10° of cant; no cant angle then meets the 1.25 condition. The yaw hypothesis is read against the clipped reference.

**Pre-registered hypotheses:** CL-1 to CL-4.

### 2.10 #7 `low-boom`: low booms, strike-free tilt (P+M)

![Top and side views of low-boom](placement-study/figures/view-low-boom.svg)

*Figure 2.9: `low-boom`.*

**What changes:**
- The booms are 50 mm lower (z 0.02 → 0.07 m), hung from the wing on saddles.
- The tilt range becomes −28°…95° (servo limits), all of it strike-free: 10 mm clearance at −30° and 95.5°, contact at −32.75° and 103.25°.
- The rear motors move down with the boom (hub z −0.01 m) so they keep the reference's 80 mm post; ground clearance 260 mm.
- Hardware the builder does not model is booked by fixed stand-ins (F9): two saddles +0.05 kg at x 0.0 m, their faired drag +0.0006 m², 50 mm taller tilt posts +0.015 kg per side.
- Harness +0.012 kg; battery at x −0.1996 m.

**Why it was chosen (P+M).** The reference's prop strike (section 8) can be removed for free in software by clipping the servo travel to −15°, which every other design does. `low-boom` tests whether a large strike-free back-tilt range obtained by geometry is worth lower booms. P: more back-tilt for braking in the back transition and for gust rejection. M: a ≥ 10 mm strike margin over the whole servo travel, so a servo overshoot or a mis-rigged linkage cannot reach the boom, which a software clip cannot guarantee. Costs: saddles, taller tilt posts, one more transport layer.

**Screening estimate, before flights:** 13° more strike-free back-tilt than the clipped reference; 18.75° of geometric margin beyond its own servo limit against 3.75° for the as-built reference; hover +1.9 %, cruise +1.7 %, mission +1.7 % with the stand-ins (D2); cruise-pose prop-to-boom clearance 18 mm (above the 15 mm minimum, tight); minimum disc clearance over the flown range 10.6 mm; transport 3 layers, 330 mm. In the review's flown check the calm back transition took 6.7 s against 7.3 s for the clipped reference (a tie under the 25 % rule).

**Pre-registered hypotheses:** LB-1 to LB-6.

### 2.11 #8 `swap-pusher`: swapped pairs, front fixed lift, rear pusher tilt (P+M)

![Top and side views of swap-pusher](placement-study/figures/view-swap-pusher.svg)

*Figure 2.10: `swap-pusher`.*

**What changes:**
- The **tilting pair moves to the rear as pushers**: x −0.62 m, hub z 0.08 m, pivot offset −0.05 m (mirrored), spin sense −1, servo limit −10° (pusher strike limit), 100° maximum.
- The **fixed lift pair moves to the front**: x 0.42 m, hub z −0.06 m, spin sense +1 (the spin pattern by position is unchanged).
- A conventional tail at x −1.00 m on a central Ø25 mm tail boom replaces the H-tail: area 0.1108 m², span 0.842 m, fin area 0.0629 m², fin height 0.28 m, tail efficiency 0.90 (R-TAIL).
- The rear gear legs move 5 mm forward (x −0.400 → −0.395 m) so that the pusher disc keeps 10 mm from the leg over −10°…100°. This was a lead decision before flights (D2 item 2): the alternative was a 0° servo limit, which is now flown as a sensitivity (section 8). The leg station becomes a build-tolerance item: 1 mm further aft costs about 1 mm of clearance and the margin is 0.2 mm.
- Battery at x +0.2105 m, ahead of the payload bay, which moves to x −0.025 m. **No packaging-feasible position restores the CG exactly**, so the closest feasible CG is kept (the F2 fallback): 1.11 mm aft of the reference station (30.44 % against 30.05 % MAC), static margin 18.6 % (D2 item 4).
- Harness −0.042 kg; tube walls −0.070 kg. The tube credit is the F11 difference: the reference's own front booms need a 1.0 → 1.5 mm wall step under the landing case LC5b that this layout does not, booked as mass only at the CG station (D2 item 1).

**Why it was chosen (P+M).** It **changes which pair tilts**. The cruise props sit behind the wing, the tilt mechanisms are protected behind the wing in a nose-over, and the front lift motors sit on short stiff stubs. In the model, the cruise saving comes from removing the tractor slipstream from the booms, hubs and wing, plus a shift of lift to the tail; it is not a propulsive-efficiency effect (Appendix A decomposition). The real pusher's loss from ingesting the wing and boom wake is not modelled; it is carried as a 0–6 % efficiency-loss input in the uncertainty study and as a 6 % flown sensitivity.

**Screening estimate, before flights** (D2 unless noted): MTOW 7.998 kg; hover −4.1 %, cruise −1.8 %, mission −2.1 %, endurance 67.4 min. Part of this advantage is a structural **mass credit** (tube −0.070 kg, harness −0.042 kg) rather than aerodynamics; the comparison with `tailboom-bars` (same tail, no credit) separates the two. Hover yaw authority 1.43 (+23 %) and pitch 5.24 (+20 %) (Appendix A); ground clearance 170 mm; transport 11 pieces, 344 mm. In the pre-study flown check (D2 item 8) its calm back transition took 6.8 s (reference 7.3 s) with 0.62 m altitude loss, the largest of the 11 (reference 0.24 m; limit 3 m). Manufacturing-lens estimate: the front lift stub's first mode (about 57 Hz) lies within 15 % of the hover rotor frequency (about 67 Hz).

**Pre-registered hypotheses:** SW-1 to SW-7. SW-1's cruise claim counts only if the uncertainty interval including the pusher-wake loss excludes zero.

### 2.12 #9 `tailboom-bars`: rotor bars and a central tail boom (M)

![Top and side views of tailboom-bars](placement-study/figures/view-tailboom-bars.svg)

*Figure 2.11: `tailboom-bars`.*

**What changes:** the booms end at the rear rotors ("rotor bars"), and the same conventional tail as `swap-pusher` (area 0.1108 m², span 0.842 m, fin area 0.0629 m², fin height 0.28 m, η 0.90) sits on one central Ø25 mm tail boom. One central fin and rudder on the existing single rudder servo. Harness −0.015 kg (shorter servo runs to the central tail); battery at x −0.2022 m.

**Why it was chosen (M).** The tail becomes a single removable module, the two rotor bars are identical straight tubes, and the tail can be swapped without touching the rotor booms. It also isolates the tail-boom part of the `swap-pusher` change.

**Screening estimate, before flights:** hover −0.8 % (download 2.19 → 1.60 %), cruise +0.1 %, mission 0.0 % (D2; Appendix A hover −0.5 %); static margin 15.3 %; hover yaw authority 1.28 (+10 %, Appendix A); transport 11 pieces, 344 mm. Manufacturing-lens estimate: the rear rotor stub's first mode (about 68 Hz) falls in the hover rotor-frequency band.

**Pre-registered hypotheses:** TB-1 to TB-5.

### 2.13 #10 `collective-shaft`: collective tilt cross-shaft (M)

![Top and side views of collective-shaft](placement-study/figures/view-collective-shaft.svg)

*Figure 2.12: `collective-shaft`.*

**What changes:**
- **One servo drives both front pods** through a cross-shaft (extension E5). The two pods can only tilt together; the hover allocation still uses the shared servo for collective tilt. Servos: 5 instead of 6.
- The shaft runs between the pivots at x 0.70 m, 0.15 m ahead of the fuselage nose, inside a 60 mm-chord fairing.
- Before flights the shaft was re-sized (D2 item 3): the planned Ø12 × 1 mm shaft twisted 2.5° between the two pods under the hinge moments of the counter-rotating rotors, against a 0.5° limit. The smallest passing shaft is **Ø16 × 3.0 mm roll-wrapped carbon** (0.49°), +0.116 kg; the fairing grows from 15 to 20 mm thick (cruise drag area 0.0012 → 0.0016 m²).
- Shaft assembly as booked (D1 item 5): tube, 4 bearings, 2 cranks, a field coupling (the front boom halves are separate transport pieces) and the fairing, minus one servo, plus a 0.030 kg larger servo for the doubled hinge moment: +0.104 kg net before the re-size. The shaft fairing also carries hover download.
- Cants recover hover yaw lost with differential tilt: rear lift rotors 15°, front pods 6°. The front cant persists in cruise as ±6° toe.
- Harness −0.003 kg; battery at x −0.2692 m.

**Why it was chosen (M).** One tilt actuator and one tilt calibration fewer, and the tilt is mechanically symmetric, so an asymmetric tilt failure cannot happen. The plan marks the claim **contestable**: the shaft adds 4 bearings, 2 cranks, a field coupling with a rigging step, a fairing and 4 cant wedges, and a crash-exposed mechanism ahead of the nose. CS-6 tests the manufacturing claim itself.

**Screening estimate, before flights** (D2): MTOW 8.373 kg; hover +9.7 %, cruise +4.3 %, mission +4.9 %, endurance 60.9 min; static T/W 1.778 (below 1.8). The hover penalty is now outside the plan's expected "+5.0 % + up to 2.7 %" bound; the excess is the structural mass that the pre-registered wind-up check requires. Hover roll authority −21 % (3.48 against 4.42, Appendix A review row); transport 3 layers, 342 mm. In the pre-study flown check (D2 item 8) it used the most energy of the 11 in a calm transition test.

**Pre-registered hypotheses:** CS-1 to CS-6. G14 tilt-jam survival is read both per jam and weighted by the number of tilt servos (1 against 2).

### 2.14 Sensitivity designs (not part of the ten)

These designs answer specific "what if" questions about one variant. They are not scored against the reference.

| id | belongs to | what changes | question it answers | how it is used |
|---|---|---|---|---|
| `ref-asbuilt` | `ref` | servo limit −20° (unclipped) | how much did the as-built reference rely on the strike range? links to the earlier campaign | flown: G8, G9, G12 hover cases, G6 reference plan; strike counts reported (section 8) |
| `outer-wing-tilt` | #1 | pods on the outer wing (mount `wing`, y 1.05 m, disc inside the tip); wing factor 1.084, harness +0.096 kg | tip position against outboard mounting | trim; swirl off / on trims |
| `wide-booms-cs110` | #2 | plus a 1.10 m centre panel (boom at the panel joint); wing factor 1.013 | the wing-cut choice: joint loads against trunk stack (4 layers, 506 mm against the 515 mm limit) | trim, structures, transport |
| `short-pods-16x10` | #4 | x 0.59 m with the reference 16x10 prop | the placement part of #4 (fails SKY3-008 balance at 1.267) | trim |
| `prop-18x11-x070` | #4 | 18x11 prop at the reference x 0.70 m | the prop part of #4 | trim |
| `canted-lift-5`, `-8`, `-12` | #6 | 5°, 8°, 12° cant | the cant-angle trend | trim |
| `swap-pusher-b` | #8 | lift x 0.50 m, pusher x −0.66 m, z 0.09 m (the rejected stations) | station sensitivity | trim |

Model-form sensitivities, flown on the primary designs: **swirl on** (extension E10) for the reference and every tractor design together, never for one design alone (trim plus G5 at 15 / 17 / 22 m/s, and the G6 reference plan for `ref` and `wingtip-tilt`); **pusher-wake loss** of 6 % on `swap-pusher` (trim at 3 % and 6 %, G5 and the G6 reference plan flown at 6 %); and **`swap-pusher` with a 0° tilt limit** against its primary −10° (transition test in calm air and a 6.5 m/s tail wind, common seeds).

### 2.15 Candidates that were not selected

| candidate | decision | main reason (PLAN §2.3) |
|---|---|---|
| fuselage-mounted front tilt pair (nose cross-beam, y ±0.25 m) | rejected | hover yaw authority 0.58 (insufficient); 10 m/s side-wind hover trim infeasible; transport fails (the fuselage piece with rotors is 1170 × 906 mm) |
| front / rear swap with large tilting pusher props (18x11 to 20x13) | rejected | hover collective authority 0.54–0.64 g (< 0.8 g); its cruise gain is a prop-pitch effect |
| `tip-quad`: all four rotors at the wingtips | rejected (bounding case) | +0.39 kg, hover +6 %, collective 0.78 g, cruise motor-out rudder ratio 0.76 |
| `common-modules`: one 18x11 prop on all four rotors | rejected | its benefit is a prop-commonality change (hover +6.9 %); recommended as a separate prop study |
| `coax-lift`: coaxial rear lift pairs | rejected (out of scope) | 6 motors breaks the 2+2 architecture; the strongest motor-out signal in screening, passed to the team as a separate redundancy study |
| `yaw-vane-lift`: rear lift rotors on ±15° roll hinges | rejected | +2 actuators, +0.26 kg aft, about +9 % cruise power; dominated by #2, #6 and #1 for yaw |
| leading-edge pods at x 0.36 m | rejected | balance forces 18–20 inch front props; duplicates #4 with worse strike exposure |
| thrust line through the CG; inboard-down rotation; narrow booms | rejected | −0.2 W (undetectable); a spin choice with a +4.9 W swirl penalty; discs overlap the fuselage |
| composites (wide + long arm + under-slung; wide + low booms; wingtip + under-slung) | rejected as composites | their parts are tested one at a time; a composite may be built afterwards under the post-hoc rule (PLAN §4.6) |
| near-duplicates (outer-wing pods, mid-span pods, other wingtip and swap stations, 5° / 8° cant) | merged | kept as sensitivities where useful (section 2.14) |

---

## 3. Bottom line

<!-- RESULTS:scorecard
Scorecard per variant (PLAN §4.4): counts of better / small better / tie / small worse / worse / inconclusive /
not established across the 8 primary metrics, the requirement flags ("disqualifying unless fixed"), the structural
flags and governing margin, the rubric score and verdict, and the trade-offs in words. Figure from
placement-study/campaign/figures/. No aggregate winner; rows are not weighted.
-->

*Scorecard: pending.*

<!-- RESULTS:decision-guide
"If X matters most, consider …" bullets for the team, in the style of DESIGN_COMPARISON_UPDATED_PHYSICS.md §2.4,
each tied to the verdicts above. Include what to measure before freezing a placement.
-->

*Decision guide: pending.*

---

## 4. Performance results

Each subsection compares every variant with `ref` under the pre-registered rules (section 10.3). Δ is variant − reference in % of the reference unless stated.

### 4.1 Energy and endurance (G6 reference mission, endurance, G1 payload, G2 mass growth)

*Decided by:* reference-mission energy at 15 °C and SKY3-001 endurance (primary metrics 1 and 2), with the energy tiers and the paired 90 % uncertainty interval; payload and mass-growth rows are secondary.

<!-- RESULTS:energy -->
*Pending.*

### 4.2 Hover power

*Decided by:* steady hover power (primary metric 4; trim value with the paired interval). For `short-pods`, the prop and placement parts are shown separately (decomposition designs).

<!-- RESULTS:hover -->
*Pending.*

### 4.3 Cruise and speed sweep (G5)

*Decided by:* cruise Wh/km at the design speed of 17 m/s (primary metric 3); best-range and best-endurance speeds are secondary. Swirl-on and pusher-wake results are reported here as sensitivities, never as primary verdicts.

<!-- RESULTS:cruise -->
*Pending.*

### 4.4 Transitions in wind: the G8 envelope

*Decided by:* the G8 wind-envelope limit (primary metric 5; envelope rule) and, as secondary rows, back-transition altitude loss and touchdown speed (continuous rule).

<!-- RESULTS:envelopes -->
*Pending.*

### 4.5 Hover hold in wind and gusts (G9)

*Decided by:* the G9 hover-hold limiting wind for a 2 m hold (primary metric 6, SKY3-009b; envelope rule).

<!-- RESULTS:hold -->
*Pending.*

### 4.6 Motor failures (G12)

*Decided by:* G12 safe-landing rates, separately for hover and cruise (primary metric 7; Wilson rule), read together with the static one-motor-out trim from P0.

<!-- RESULTS:motor-failures -->
*Pending.*

### 4.7 Servo faults (G14)

*Decided by:* the G14 safe rate (primary metric 8; Wilson rule). For `collective-shaft`, tilt-jam survival is shown per jam and rate-weighted (number of tilt servos × (1 − survival)); a "better" needs both rows to agree.

<!-- RESULTS:servo-faults -->
*Pending.*

### 4.8 Hot, cold and high (G7)

*Decided by:* secondary rows: static and moment-balanced T/W, endurance and pack temperature at the temperature and altitude corners.

<!-- RESULTS:hot-cold -->
*Pending.*

### 4.9 Mission plans (G6)

*Decided by:* secondary rows: the mission-plan feasibility table (reference, delivery, survey, hover-heavy, maximum range at 15 °C and −10 °C) and the composed-against-flown check.

<!-- RESULTS:mission-plans -->
*Pending.*

### 4.10 Turbulence and model mismatch (G10, G11)

*Decided by:* secondary pass-rate rows (Wilson rule) and altitude keeping (continuous rule).

<!-- RESULTS:robustness -->
*Pending.*

### 4.11 Sensitivities (reported, not scored)

Swirl on for the reference and every tractor design; pusher-wake loss on `swap-pusher`; `swap-pusher` at 0° against −10° back-tilt; the cant, decomposition and station trims.

<!-- RESULTS:sensitivities -->
*Pending.*

---

## 5. Structural robustness

<!-- RESULTS:structures
Per variant (PLAN §5.5): minimum margin of safety with its governing load case and member; numbers of fails,
resonance, control-coupling and whirl flags; maximum deflection ratio; boom / spar mass change; tilt-hinge moment
against the servo rating; landing exposure of cantilevered masses (Σ m·L). Verdicts by the §4.4 structures rule
(ordering must survive ±20 % material, ±50 % servo / hinge stiffness and ±50 % D-box GJ perturbations; flags "robust"
only if they trigger at both ends). wide-booms shown with both wing cuts. Shared caveat: the servo-in-series whirl
value (section 10.5). Source: docs/placement-study/structures.md / .json.
-->

*Pending (preliminary sizing, audit F27; method in PLAN §5 and section 1.6).*

---

## 6. Manufacturability

<!-- RESULTS:manufacturability
Rubric score per variant (11 criteria, weights fixed in PLAN §5.6, reference = 50 of 100), the criterion breakdown,
the verdict (≥ 5 points and robust to all 22 one-at-a-time ±50 % weight perturbations), and the qualitative points
behind the numbers (parts, joints, tilt mechanisms, wiring, field assembly time, transport, crash / prop-strike
exposure, repairability, cost). Source: the structures agent's rubric output (docs/placement-study/structures.md /
.json now; a separate manufacturability.md / .json is in preparation).
-->

*Pending.* How it is scored: each of 11 criteria (unique parts, identical / mirrored modules, joints, tilt mechanisms, wiring length, precision interfaces, field assembly time, transport, crash / prop-strike exposure, field repairability, cost) is scored 0–10 with the reference at 5, using linear anchors fixed before flights; the weights sum to 100, so the reference scores 50 (PLAN §5.6).

---

## 7. Hypotheses

Every hypothesis of PLAN §3.4, with its pre-registered statement (screening values in brackets are the plan's, before flights) and the metric and rule that decide it. A hypothesis is **confirmed** when the measured value falls on the stated side and the stated decision rule calls it, **refuted** when it does not, and **inconclusive** when the rule cannot decide (PLAN §4.4). Energy-type rule = the tiers of section 10.3 with the paired 90 % interval; "trim Δ" = a metric without a flown value, decided on its trim value with the interval.

<!-- RESULTS:hypotheses — fill the Outcome column (confirmed / refuted / inconclusive, with the measured value). -->

| id | pre-registered statement | deciding metric and rule | outcome |
|---|---|---|---|
| WT-1 | Cruise power at 17 m/s in the base model **worse by about 2.6 %** (+2.0 % without the harness); reference-mission energy +3.1 %: "small worse or worse". Aero claim: with swirl on in **both** #1 and ref, the cruise Δ shrinks by **≥ 1.5 pt**, to about a tie (conditional, never primary) | G5 cruise Wh/km and G6 mission energy, energy tiers; S: swirl-on Δ against swirl-off Δ | *pending* |
| WT-2 | Hover power **worse by > 3 %** (+7.4 %) | hover power, trim Δ, energy tiers | *pending* |
| WT-3 | Hover yaw authority ×2.5 (1.16 → 2.96), rate-limited yaw acceleration +40 %; G9 hold limiting wind **≥ ref** | P0 authority; G9 envelope | *pending* |
| WT-4 | Roll inertia ×2.7 (0.87 → 2.37 kg·m²); G8 envelope **tie or worse** | G8 envelope | *pending* |
| WT-5 | G12 cruise front-motor-out survival **≤ ref** (full rudder 0.79 of the one-motor-out yaw demand, ref 2.49). Fin-fix cost sensitivity not run (D2 10.4) | G12 cruise rate, Wilson; P0 rudder / motor-out ratio | *pending* |
| WT-6 | Hover collective authority 0.77 g with the harness stand-in (0.79 g without), below the 0.8 g floor: **flagged "limited"** | P0 collective authority | *pending* |
| WT-7 | Wing-root hover bending about ×2 (21 → 43 N·m), tip twist about 1.8°; whirl estimate (about 42 m/s, structure only) below 1.5 × V_D: **flagged** | E11 LC1 moments, twist ≤ 2°, whirl screen; structures rule | *pending* |
| WT-8 | Manufacturability **worse by ≥ 5 points** (about 1.5 m more power wiring, nacelles on transport-critical panels, 4-layer 426 mm stack; no front boom halves and joints 9 → 7 count the other way) | rubric, ≥ 5 points and robust | *pending* |
| WB-1 | Hover yaw authority **+34 %** (1.16 → 1.56), roll +11 % | P0 authority | *pending* |
| WB-2 | Static margin **+3.4 pt** (15.3 → 18.7 %), attributed to the higher-aspect-ratio tail (F3 confound) | P0 static margin | *pending* |
| WB-3 | Energy, hover and cruise a **tie** (\|Δ\| < 1 %) | G6, hover, G5; energy tiers | *pending* |
| WB-4 | G9 hold **≥ ref**; G12 cruise motor-out a **tie** (rudder ratio 2.49 → 1.87, still > 1) | G9 envelope; G12 cruise rate; P0 ratio | *pending* |
| WB-5 | Wing root-joint moment **rises** (boom 150 mm outboard of the joint); transport 3 layers, 440 mm, still passes | E11 joint moment (with `wide-booms-cs110`); transport check | *pending* |
| LA-1 | Moment-balanced T/W **+7.8 %** (1.754 → 1.890); worst corner **+0.11** (1.389 → 1.497) | P0 balanced T/W, trim Δ | *pending* |
| LA-2 | Energy a **tie** | G6, endurance, G5; energy tiers | *pending* |
| LA-3 | Hover pitch authority **−7 %** (pitch inertia +15 %) | P0 authority | *pending* |
| LA-4 | G7 hot/high moment-balanced T/W margin **improves**; G12 hover motor-out two-sided | G7 margins (secondary); G12 hover rate | *pending* |
| LA-5 | Front cantilever bending at the clamp **+16 %**; first bending frequency **−20 %** (about 18.9 → 15 Hz) | E11; structures rule | *pending* |
| SP-1 | Hover power **better by > 3 %** (−5.0 %), **attributed to the 18x11 prop** (prop alone −5.2 %, shift alone +1.0 %); the placement is credited only with the shift ("tie or small worse") | hover power, trim Δ; decomposition trims | *pending* |
| SP-2 | Cruise +1.4 % (**small worse**); reference mission +0.7 % (**tie**) | G5, G6; energy tiers | *pending* |
| SP-3 | T/W **+7 %** (2.04); balanced worst corner **+0.17** (1.55); cell current 45 A (SKY3-009a warning) | P0 T/W, trim Δ; requirement status | *pending* |
| SP-4 | 10 m/s side-wind hover trim infeasible in screening: G9 side-wind hold **flagged** (two-sided) | G9; P0 side-wind trim | *pending* |
| SP-5 | 10 mm strike −16° → −14.5° (contact −17.0°); flies −14°; back-transition time and altitude loss a **tie** | continuous rule (back-transition time, altitude loss) | *pending* |
| SP-6 | Front cantilever −18 % (0.512 m); first bending frequency **+33 %** (18.9 → 25.2 Hz); bending reserve 2.7 → 3.5; both orderings survive the structures sensitivity: **"better"** | E11; structures rule | *pending* |
| SP-7 | Selection claim (M): rubric **tie or better**. The M claim is confirmed if SP-6 is "better" and SP-7 is not "worse"; otherwise refuted | rubric | *pending* |
| UL-1 | Hover download 2.19 → 1.43 % of thrust; hover **−1.0 %**, on the 1 % floor: **"tie or small better"**; the P claim is confirmed only on "small better" | hover power, trim Δ (shared E1 coefficient; correlation reported) | *pending* |
| UL-2 | Mission energy a **tie** | G6; energy tiers | *pending* |
| UL-3 | Ground clearance 310 → 150 mm (still > 50 mm); crash / rough-field prop-strike rubric item **worse** | rubric criterion 9 | *pending* |
| CL-1 | Hover yaw authority **+11 %** (1.16 → 1.29); rate-limited yaw acceleration **+41 %** (2.25 → 3.17 rad/s²). Read against the clipped reference (D1 item 3: 1.122 → 1.129) | P0 authority | *pending* |
| CL-2 | Hover **+1.1 %** ("small worse" if the interval excludes zero); mission +0.1 % (**tie**) | hover trim Δ; G6; energy tiers | *pending* |
| CL-3 | G12 hover motor-out survival **≥ ref** (screening flights 4/16 against 2/16, indicative only) | G12 hover rate, Wilson | *pending* |
| CL-4 | Two mirrored wedge parts; ground clearance 266 mm | rubric part graph; P0 clearance | *pending* |
| LB-1 | Strike-free **−28°…95°** (10 mm at −30° and 95.5°; contact −32.75° and 103.25°): **13° more** strike-free back-tilt than the clipped reference; 18.75° margin beyond its own servo limit against 3.75° for the as-built reference. Flown strike counts carry no hypothesis (0 by construction) | E4 sweep (P0 placement facts) | *pending* |
| LB-2 | Energy **small worse**: hover, cruise and mission each about +1.7 % with the stand-ins (+0.4 % hover without) | hover, G5, G6; energy tiers | *pending* |
| LB-3 | Cruise-pose prop-to-boom clearance 18 mm (above the 15 mm minimum, tight) | builder clearance | *pending* |
| LB-4 | 50 mm taller tilt posts: **flagged** for the whirl screen and rotor-frequency proximity; transport 3 layers, 330 mm; ground clearance 260 mm | E11 whirl and modes; transport check | *pending* |
| LB-5 | P claim: back-transition time and altitude loss **tie or small better** against the clipped reference (6.7 s against 7.3 s calm in screening); G8 envelope a **tie**; the P claim is confirmed only if LB-5 or G8 calls a difference | continuous rule; G8 envelope | *pending* |
| LB-6 | M claim: rubric criterion 9 **better** (+0.8: back-tilt +1.3, 50 mm less ground clearance −0.5); rubric total a **tie**. The M claim rests on LB-1 together with criterion 9 | rubric criterion 9 and total | *pending* |
| SW-1 | Cruise **−1.4 %**, mission **−1.5 %**, endurance +2 %: "small better"; confirmed only if the interval **including the pusher-wake loss** excludes zero | G5, G6, endurance; energy tiers; pusher-wake sensitivity | *pending* |
| SW-2 | Hover **−2.1 %** (download 1.17 %) | hover, trim Δ | *pending* |
| SW-3 | Hover yaw authority **+23 %** (1.43), pitch **+20 %** | P0 authority | *pending* |
| SW-4 | Static margin **+3.7 pt** (19.0 %; 18.6 % after the F2 fallback, D2) | P0 static margin | *pending* |
| SW-5 | G8 envelope and back-transition altitude loss **two-sided** (no direction predicted) | G8 envelope; continuous rule | *pending* |
| SW-6 | Ground clearance 170 mm; front lift stub first mode about 57 Hz within 15 % of the hover rotor frequency (about 67 Hz): **flagged**; tilt mechanisms behind the wing; transport 11 pieces, 344 mm | E11 modes; P0 clearance; transport | *pending* |
| SW-7 | M claim: rubric **better by ≥ 5 points** (short stiff stubs, protected tilt mechanisms, one tail module; against: +1 transport piece, −10° limit, 170 mm clearance) | rubric | *pending* |
| TB-1 | Energy a **tie** (hover −0.5 %, download 2.19 → 1.60 %) | G6, hover, G5; energy tiers | *pending* |
| TB-2 | Static margin a **tie** (15.4 %) | P0 static margin | *pending* |
| TB-3 | Manufacturability **better by ≥ 5 points** (one tail module, identical straight rotor bars, tail swappable without touching the rotor booms) | rubric | *pending* |
| TB-4 | Rear rotor stub first mode (about 68 Hz) in the rotor-frequency band: **flagged** | E11 modes | *pending* |
| TB-5 | Hover yaw authority **+10 %** (1.28) | P0 authority | *pending* |
| CS-1 | Tilt actuators **2 → 1**; tilt calibrations 2 → 1 | P0 servo count; parts list | *pending* |
| CS-2 | Hover **+5.0 %**, cruise +2.9 %, mission **+3.2 %** ("worse"); with the shaft download (+0.5 to +2.7 % hover) hover **worse** (> 3 %) | hover, G5, G6; energy tiers | *pending* |
| CS-3 | Hover roll authority **−21 %** (4.42 → 3.49), yaw −4 % | P0 authority | *pending* |
| CS-4 | G14 tilt-servo jams: transition-phase survival **per jam ≥ ref**; also rate-weighted (N_tilt servos × (1 − survival), N = 1 against 2); shaft, coupling and bearings listed as series failure modes, not rated | G14 tilt-jam rates, Wilson; both rows must agree | *pending* |
| CS-5 | G9 hold **tie or worse** | G9 envelope | *pending* |
| CS-6 | Selection claim (M): rubric **better by ≥ 5 points**; a tie or worse refutes #10's reason for selection | rubric | *pending* |

*56 hypotheses: WT 8, WB 5, LA 5, SP 7, UL 3, CL 4, LB 6, SW 7, TB 5, CS 6. Source: PLAN §3.4, with D1 item 3 (CL-1 baseline), D2 item 4 (SW-4) and D2 item 10.4 (WT-5) noted where they change how a hypothesis is read.*

---

## 8. The prop-strike finding

### 8.1 What was found

While screening the candidates, a sweep of the prop-to-structure clearance over the **whole tilt range** (extension E4) showed that **the reference's front props hit its own booms when tilted back**. Tilting a front pod back (negative tilt, nose of the nacelle up) swings the lower part of the disc toward the boom below and behind the hub:

- 10 mm clearance is lost at **−16°**, and the disc touches the boom (clearance ≤ 0) at **−18.75°**, both inside the as-built servo limit of −20° (PLAN §1.3, Appendix A; 0.25° steps).
- At the −20° limit the overlap was −5 mm in the first screening (PLAN §1.3) and −1.4 mm in the E4 sweep of the frozen design (`ref-asbuilt`, PLAN D2 item 7; the sweep includes the gear legs).
- The builder's own check missed it, because `propClearance` tests only the hover and cruise poses (0° and 90°).

**It is not only geometry: the controller uses that range.** In the pre-registration review the as-built reference flew the transition-test mission (PLAN §1.3, Appendix A):

| wind | time with the front tilt beyond the contact angle (−18.75°) | lowest tilt |
|---|---:|---:|
| calm | 4.7 s | −20.0° |
| 6.5 m/s tail wind | 2.0 s | −20.0° |
| 6.5 m/s head wind | ≥ 0.1 s | −19.9° |

Both front tilt servos went to −20.0° in **every back transition**, with the props turning at 400–4000 rpm, and again for about 0.6 s at touchdown. On the real aircraft that is a prop strike in every back transition.

### 8.2 How the strike-free limit was set (rule F7)

Two simple ways to score this were rejected: counting a strike as a failure would fail almost every transition of 9 of the 11 designs, and ignoring it would credit those designs with a manoeuvre the hardware cannot fly, which biases the comparison against `low-boom` (PLAN §3.2 F7). The rule instead:

- **Every design flies its strike-free servo range**: the largest whole-degree range inside its own servo limits with at least 10 mm of clearance to booms, pod beams, the cross-shaft, surfaces and gear legs (E4 `strikeFreeRange`). It is a servo-limit setting applied by one rule to all designs; no placement changes.
- Strike exposure (tilt beyond the 10 mm angle) and contact (beyond the contact angle) are logged in every flown run. Both must be 0 in the primary runs; a non-zero count would be a clip bug.
- With the clip at −15° the reference still completed the calm, 6.5 m/s head-wind and 6.5 m/s tail-wind transition tests in screening, with a back transition of 7.3 s against 7.2 s calm and energy within 1 % (Appendix A).

### 8.3 Which designs are clipped, and to what

| design(s) | 10 mm strike angle (back) | contact angle (back) | servo limit before the clip | flown range (F7) | minimum disc clearance in the flown range |
|---|---:|---:|---|---|---:|
| `ref`, `wingtip-tilt` (pod beam), `wide-booms`, `long-front-arm`, `underslung-lift`, `canted-lift`, `tailboom-bars`, `collective-shaft` | −16.0° | −18.75° | −20°…100° | **−15°…100°** | 13.2 mm (13.1 mm `collective-shaft`) |
| `short-pods` (and `prop-18x11-x070`): larger 18x11 prop | −14.5° | −17.0° | −20°…100° | **−14°…100°** | 10.7 mm |
| `low-boom`: booms 50 mm lower | −30.0° (forward 95.5°) | −32.75° (forward 103.25°) | −28°…95° (design range) | −28°…95° (no clip) | 10.6 mm |
| `swap-pusher`: pusher disc against the rear gear leg | 10.2 mm at −10° with the legs at x −0.395 m | −13.5° with the legs at x −0.400 m | −10°…100° (pre-registered pusher limit) | **−10°…100°** | 10.2 mm |
| `ref-asbuilt` (link sensitivity) | −16.0° | −18.75° | −20°…100° | −20°…100° (unclipped on purpose) | −1.4 mm |

*Sources: Appendix A strike table (0.25° sweep); PLAN D1 item 2, D2 items 2, 6 and 7. For `swap-pusher` the E4 sweep with the gear legs first gave a 0° clip (the rear leg was 10.8 mm from the pusher disc in the hover pose and the margin fell below 10 mm from −1°). The lead kept the pre-registered −10° and moved the rear legs 5 mm forward (D2 item 2); the 0° clip is flown as a sensitivity. The builder's static clearance check (≥ 15 mm in the hover and cruise poses) still ignores gear legs; with them, `swap-pusher` would read 10.8 mm. The E4 sweep, which includes them, is the binding check (D2 item 12).*

**Pre-study flown check (D2 item 8).** Every primary design flew the validation transition test (seed 0, realistic sensors) in calm air and in a 6.5 m/s crosswind. Strike and contact exposure were 0 in every run, and the lowest flown tilt equalled each design's clip (−15°, −14°, −28°, −10°), so the clip is both used and respected.

### 8.4 What the team can take from the geometry now

- The as-built tilt-2p2 needs its front tilt travel limited to about −15° in firmware **and** a mechanical check on the real aircraft, because the 10 mm margin at −15° is small against servo overshoot, linkage play and boom deflection.
- The alternative is geometric clearance, as in `low-boom` (booms 50 mm lower; 18.75° of margin beyond its servo limit). Whether the extra back-tilt is worth the saddles, the taller posts and the extra transport layer is what LB-1, LB-5 and LB-6 decide.

### 8.5 Results

<!-- RESULTS:strike
(a) primary runs: strike / contact counts (must be 0) from summary.md "Strike exposure and contact";
(b) ref-asbuilt: strike-exposure runs and time beyond the strike and contact angles (results, not 0 by design), and
    its paired comparison with ref on G8, G9, G12 hover and the G6 reference plan: how much the as-built reference
    relied on the strike range. Note the scoring: under D-G1 a tilt prop strike is an operational-limit violation, so
    a ref-asbuilt run with a strike fails (summary row "G8 envelope m/s (D-G1: a prop strike fails the run)");
(c) swap-pusher 0° against −10° back-tilt (transition test calm + 6.5 m/s tail wind, CRN seeds).
-->

*Pending.*

---

## 9. Testing each variant in the browser simulator

Everything in this section was checked in the running app (`node scripts/serve.js` and Chromium through Playwright, 2026-12-24) on this branch. The screenshots below were taken in that session.

### 9.1 Start the app

```sh
node scripts/serve.js 8080        # or: npm start; then open http://localhost:8080/
```

The single-file build (`node scripts/bundle.js` → `dist/sky3-evtol-sim.html`) is built from the same sources, so it has the same placement selector (the bundle was not rebuilt or re-checked for this draft). On first load the app opens the main design, **2+2 tilt-rotor (MAIN) ★**, with the URL hash `#preset=tilt-2p2`.

### 9.2 Load a motor placement

1. In the top bar, the **Design** dropdown shows **2+2 tilt-rotor (MAIN) ★**. If another configuration is loaded, pick that entry again.
2. While the tilt-2p2 is loaded, a second dropdown, **Motor placement**, appears to the right of the Design dropdown, and a **Motor placement** panel appears in the left sidebar (Vehicle tab) under the design summary. Both offer the same list:
   - **Preset (trade-study settings)**: the plain tilt-2p2 preset of the configuration comparison. It is *not* the study reference (lumped boom drag, −20° tilt limit).
   - Group **Placement study (ref + 10 variants)**: *Reference (study baseline)*, *Wingtip front tilt pods [P]*, *Wide booms [P]*, *Long front arm [P]*, *Close-coupled front pods [M]*, *Under-slung rear lift rotors [P]*, *Canted rear lift rotors [P]*, *Low booms, strike-free tilt [P+M]*, *Swapped pairs: front fixed lift, rear pusher tilt [P+M]*, *Rotor bars + central tail boom [M]*, *Collective tilt cross-shaft [M]*.
   - Group **Sensitivity variants**: the ten designs of section 2.14 (*Reference as built (tilt.min −20°)*, *Outer-wing tilt pods*, *Wide booms, 1.10 m centre section*, the two decompositions, the three cant angles and *Swapped pairs, alternative stations*).
3. Pick a design. Its full parameter set (including the frozen CG and tail results and the strike-free tilt range) loads into the Parameters panel, the 3-D view rebuilds, and the URL hash becomes `#preset=tilt-2p2&placement=<id>`.

The panel then shows the design's name and criterion badge (P, M, P+M or ref), a top view of the current model, its mass, motor and servo count and static margin, the **Why** and **What changes** text from the registry, the buttons **↺ Reset to placement**, **Compare placements** and **Cards**, and an expandable **All 11 designs** list (click a row to load that design).

![The Motor placement selector and panel in the browser simulator](placement-study/figures/ui-placement-selector.png)

*Figure 9.1: `wingtip-tilt` loaded. Top bar: Design = 2+2 tilt-rotor (MAIN), Motor placement = Wingtip front tilt pods [P]. Left: the Motor placement panel with the top view, the why / what-changes text and the All 11 designs list. Screenshot from the running app, 1440 × 900 at 2× scale.*

All 11 study designs loaded through the top-bar dropdown in the checked session, each built with the real physics model (no mock fallback) and trimmed in hover and in cruise at 17 m/s (`sky3.trimCheck(17)` in the browser console). What the app showed:

| placement id | URL hash | MTOW shown, kg | servos | tilt range, deg | tail | hover / cruise trim |
|---|---|---:|---|---|---|---|
| `ref` | `#preset=tilt-2p2&placement=ref` | 8.143 | 4 surfaces + 2 tilt | −15…100 | H | both feasible |
| `wingtip-tilt` | `…&placement=wingtip-tilt` | 8.553 | 4 + 2 | −15…100 | H | both feasible |
| `wide-booms` | `…&placement=wide-booms` | 8.181 | 4 + 2 | −15…100 | H | both feasible |
| `long-front-arm` | `…&placement=long-front-arm` | 8.206 | 4 + 2 | −15…100 | H | both feasible |
| `short-pods` | `…&placement=short-pods` | 8.091 | 4 + 2 | −14…100 | H | both feasible |
| `underslung-lift` | `…&placement=underslung-lift` | 8.143 | 4 + 2 | −15…100 | H | both feasible |
| `canted-lift` | `…&placement=canted-lift` | 8.143 | 4 + 2 | −15…100 | H | both feasible |
| `low-boom` | `…&placement=low-boom` | 8.240 | 4 + 2 | −28…95 | H | both feasible |
| `swap-pusher` | `…&placement=swap-pusher` | 7.998 | 4 + 2 | −10…100 | conventional | both feasible |
| `tailboom-bars` | `…&placement=tailboom-bars` | 8.144 | 4 + 2 | −15…100 | conventional | both feasible |
| `collective-shaft` | `…&placement=collective-shaft` | 8.373 | 4 + **1** | −15…100 | H | both feasible |

The masses equal the frozen registry (section 2.2), and the app's quick-trim hover and cruise powers equal the D2 screening values. No console error or page error occurred in any of the checks.

### 9.3 Edit a placement: it is a starting point, not a locked design

Every parameter stays editable after a placement is loaded.

1. In the **Parameters** panel (left sidebar, Vehicle tab), type in **Filter parameters…**, for example `boom`.
2. Change a value and press Enter (or leave the field). Checked example: `wide-booms`, **Boom lateral position** (`booms.y`) 0.55 → 0.60 m. The model rebuilt at once (roll inertia rose from 1.16 to 1.28 kg·m²), the panel badge read **modified · 1**, and a **modified** chip appeared next to the top-bar Motor placement dropdown. The placement stayed selected and the reset button read **↺ Reset to placement**.
3. **↺ Reset to placement** (Motor placement panel) restores every parameter of the loaded variant (toast "Parameters reset to the loaded placement"; checked: `booms.y` back to 0.55 m, chip gone).

The placement-specific parameters are in the editor too: `rotors.<group>.mount` (boom / wing / wingtip), `.cant` (−15° to +15°), `.pusher`, `.podBeam.diameter` and `.dz`, `rotors.tilt.tilt.shared` and the `crossShaft` fields, `rotors.<group>.tilt.min` / `max`, `booms.y`, `booms.z`, `booms.xFront`, `tail.type` (H / conventional), `tail.span`, `tailBoom.enabled`, `mass.harnessDelta`, `structure.boomDragSegment` and `aero.slipstreamSwirl` (src/vehicle/schema.js, extension E8). So a team member can, for example, try a 12° cant, a 45 mm lower boom or a bare cross-shaft on top of any variant.

**Note:** an edited design is not in the URL. The hash carries only the preset and the placement (checked: after the edit above it still read `#preset=tilt-2p2&placement=wide-booms`). To share an edited design, use the design JSON (section 9.6).

### 9.4 Fly it

Press **▶ Run Mission** (or Space). The default mission is the transition test (take-off, hover, front transition, cruise, back transition, hover, landing); the **Mission** tab selects others, and the **Environment** tab sets wind, gusts, turbulence and temperature. The speed selector runs the simulation at up to 16× real time. Checked: `swap-pusher` and `collective-shaft` both completed the transition-test mission at 16× (status ok, no crash), with the phase table and the mission result card filled. These browser flights use the app's default sensors and settings and are not study data.

### 9.5 Compare the placements

- **Compare placements** (Motor placement panel) opens the **Analysis & Trade Study** tab with the design set **tilt-2p2 placements (11)**. The set dropdown in the trade study also offers **7 configurations** and **configurations + placements (18)**. The hash gains `&view=analysis`.
- The quick study fills one row per design with MTOW, reference-mission energy, hover power, cruise power, endurance, transition energy, actuators (for example "4M + 6S": 4 motors, 6 servos; `collective-shaft` "4M + 5S") and transport, each with its Δ % against the Reference underneath. It took about 40 s on the test machine (with the campaign using three of its four cores). Its trim-level values equal the screening values of section 2.2.
- **How to read it:** the score and the **Best** badge are the app's generic trade-study weighting (the criteria sliders on the left; the badge's tooltip reads "Rank 1 under the current weights (hard fails ranked last)"). The table's own subtitle says the rank "uses the trade-study weights on the left, not the placement study's pre-registered evaluation". They are **not** this study's verdicts, which never add rows into one winner. The **Rec.** badge on the reference marks the team's main design (a preset flag), not a result. The **1 hard fail** tags on `wingtip-tilt` and `collective-shaft` read "SKY3-009: T/W 1.74 < 1.8" and "SKY3-009: T/W 1.78 < 1.8" (static thrust-to-weight below the requirement, the screening fact of section 2.2). As the app notes under the table, transition energy, peak power and gust hold need flown missions: transition energy is an estimate from the power curve, and peak power and gust hold stay empty.
- The **grid button** next to the Design dropdown opens the gallery; its **tilt-2p2 placements** section has 11 cards with top views, and clicking a card loads that placement (checked: *Low booms, strike-free tilt*). **Cards** in the panel opens the same section.

![The placement set in the trade study](placement-study/figures/ui-placement-compare.png)

*Figure 9.2: Analysis & Trade Study with the "tilt-2p2 placements (11)" set: quick-trim values and Δ % against the reference for each design. The score and the "Best" badge come from the app's adjustable weights, not from this study's decision rules. Screenshot from the running app, 1440 × 900 at 2× scale.*

### 9.6 Share a design: URL hash and design JSON

**URL hash examples** (each opened in a fresh page and checked):

| URL hash | what loads |
|---|---|
| `#preset=tilt-2p2&placement=low-boom` | `low-boom` |
| `#placement=canted-lift` | tilt-2p2 with `canted-lift`; the hash is rewritten to `#preset=tilt-2p2&placement=canted-lift` |
| `#preset=tilt-2p2@collective-shaft` | `collective-shaft` (hash rewritten to the long form) |
| `#preset=tilt-2p2&placement=ref-asbuilt` | the `ref-asbuilt` sensitivity (tilt limit −20°) |
| `#preset=tilt-2p2&placement=low-boom&view=analysis` | `low-boom`, opened on the Analysis tab |
| `#preset=tilt-2p2&placement=does-not-exist` | the Reference, with the notice "Unknown motor placement 'does-not-exist': loaded the reference placement instead." |
| `#preset=quadplane&placement=low-boom` | the quadplane; notice "Motor placement 'low-boom' applies to tilt-2p2 only; ignored." |
| `#preset=tilt-2p2` | the plain preset (trade-study settings), not the study reference |

For example, `http://localhost:8080/#preset=tilt-2p2&placement=swap-pusher` opens the swapped-pairs design directly. Changing the hash in an open page switches the design, and a reload keeps it (checked with `tailboom-bars`).

**Design JSON round trip** (checked):

1. In the Parameters panel, **Export** downloads `sky3-tilt-2p2-<placement>-design.json`, a document `{ preset, placement, params }` with the complete parameter set, edits included. Checked with `swap-pusher` after changing **Fin height** 0.28 → 0.30 m: an 8,911-byte file with `preset: "tilt-2p2"`, `placement: "swap-pusher"`.
2. **Import** (same panel) opens a file picker. Checked: with the Reference loaded, importing that file restored `swap-pusher`, the edited fin height and the **modified** marker, set the hash to `#preset=tilt-2p2&placement=swap-pusher`, and showed "Imported design (2+2 tilt-rotor (MAIN) · Swapped pairs: front fixed lift, rear pusher tilt)". Exporting again gave a **byte-identical** file.
3. A file whose `placement` is unknown loads the Reference with the notice "Unknown motor placement '…': loaded the reference placement instead."

The top-bar **⤓ JSON** button is a different export (the run summary with parameters, environment, mission and events); it also records the preset and placement.

### 9.7 What the app does not do

- The app does not run the study campaign or apply its decision rules. Its quick study is trim-level; the flown, paired verdicts are in sections 3–7.
- Placement designs exist only for the tilt-2p2. With a back-end where the real vehicle modules cannot load (the mock fallback), the selector is hidden and a placement in the URL is ignored with a notice (src/ui/placementUi.js `resolveDesign`; not re-checked in this session).

---

## 10. Method, limitations, deviations and reproduction

### 10.1 Designs, seeds and scenario groups (PLAN §4.1–4.2)

**Designs.** 11 primary designs, `tilt-2p2@<id>` for the ids of section 2, `ref` first. Each is built by `getPreset('tilt-2p2@<id>')`: the current tilt-2p2 preset, the study-wide settings, the variant's deltas and the frozen rule results (`src/vehicle/placements.js`). The sensitivity designs of section 2.14 are flown or trimmed only where stated.

**Seeds and common random numbers.** The same seed gives the same turbulence, gust and navigation-error realisations for every design, because these have their own seeded streams. Sensor noise draws from a shared stream whose number of draws depends on the flight state, so its realisations are only approximately common (PLAN §4.1). Seeds as flown by the campaign:

| groups | seeds |
|---|---|
| G1, G2, G5, G8, G10, G11, G14, S | 0, 5, 9 |
| G7, G9, G12 | 0, 5 |
| G6 (mission-plan basis and verification flights) | 0 |

PLAN §4.1 names seeds [0, 5, 9] for all flown groups; the campaign flies G7, G9 and G12 on [0, 5] (the seed sets that give the run counts of PLAN §4.2: G9 104, G12 96, G7 40) and G6 on seed 0.

**Groups and runs per design** (the campaign listing before flight, `--cuts none`; flown + trim):

| group | content | runs per design | plan §4.2 |
|---|---|---|---|
| P0 | design-point trim, authority margins and placement facts (E4 sweep, servo counts, hooks) | 3 trims | analytic |
| G1 | payload: analytic points plus the reference mission flown at 1.0 / 1.5 / 2.0 kg in a 6.5 m/s crosswind | 9 flown + 6 trims | 9 flown + analytic |
| G2 | empty-mass growth | 15 flown + 5 trims | 17 |
| G5 | cruise-speed sweep (Wh/km, best-range and best-endurance speeds) | 12 flown + 1 trim | 13 |
| G6 | mission plans composed from flown basis segments; verification flights of the reference plan (the reference also verifies 5 more plans) | 4 flown + 1 trim (`ref`: 9 + 1) | 10 |
| G7 | hot / cold / high corners | 20 flown + 20 trims | 40 |
| G8 | wind envelope, transition mission, every direction | 87 flown | 81 |
| G9 | hover position hold, mean wind and discrete gust | 104 flown | 104 |
| G10 | turbulence intensity | 24 flown | 24 |
| G11 | model mismatch and sensor quality (no joint registry draws) | 49 flown | 49 |
| G12 | single motor failure (fail and 50 % blade degrade) in hover, front transition, cruise and back transition | 96 flown | 96 |
| G14 | servo faults: aileron-L, elevator and rudder jam (+5° offset), slow-down (25 % rate) and float in cruise; tilt-servo jam in hover / front / cruise / back; tilt slow-down in both transitions | 45 flown | 45 |
| S | sensitivities (section 2.14) | 330 runs in total (289 flown) | ≈ 290 |

Totals: **5,846 runs listed (5,409 flown, 437 trims)**; 465 flown runs per variant and 470 for `ref` outside S (plan ≈ 494). G3, G4 and G13 are dropped (pack and airframe identical by F1). Later campaign stages can add flown mission plans; the final count is in the campaign summary.

<!-- RESULTS:run-count — final runs (flown / cached / errors) and wall time from placement-study/campaign/summary.json. -->

### 10.2 Fairness rules F1–F11 (PLAN §3.2)

| rule | what it fixes | how it is applied |
|---|---|---|
| F1 same hardware | 1.5 kg payload, 6S4P P45B pack, four MN501-S KV360; 16x10 folding on the tilting pair, 20x6.5 lift on the fixed pair | exceptions: `short-pods` 18x11 front props (forced by SKY3-008; prop effect reported separately); `swap-pusher` pusher-handed 16x10 |
| F2 R-CG | cruise-pose CG back at the reference station (30.05 % MAC) | battery moved along x; if packaging fails, the payload bay moves in 5 mm steps; avionics fixed; if nothing works, the closest feasible CG is kept and the static margin reported (`swap-pusher`, 1.11 mm aft). Static margin and hover CG offset are outcomes |
| F3 R-TAIL | tail volumes | twin-boom H-tails keep the reference tail (span = 2 × booms.y); conventional tails keep the arm (x −1.00 m), use η 0.90 and scale area and fin area to equal η·V_H = 0.505 and V_V = 0.0372, aspect ratio kept |
| F4 surfaces | ailerons, elevator and rudder on every variant, surfaces-first in cruise | single central fin and rudder on the same servo in #8 and #9; aileron span unchanged in #1 |
| F5 no per-variant tuning | gains, allocation weights, limits, quad-chute thresholds and mission logic identical | gains are bandwidths; the INDI inner loop uses each variant's own inertia, so equal gains mean equal nominal closed-loop bandwidths |
| F6 transition parameters | tilt rate 90°/s, τ 0.05 s, cruise 90°, transition speeds (`vBlend` 11, `vTrans` 14.5 m/s) | exceptions: `low-boom` −28°…95°, `swap-pusher` −10° and mirrored pivot offset, `collective-shaft` no differential tilt. Speeds would be scaled if a builder stall speed moved > 3 %; none did (−0.9 % to +2.4 %, D2 item 5) |
| F7 strike-free servo range | every design flies its E4 strike-free range | section 8; strike and contact counts logged, must be 0 |
| F8 gear | footprint x 0.30 / −0.40 m, z 0.25 m | #1 front legs on 0.22 m boom stubs (mass booked); #8 rear legs 5 mm forward (D2 item 2) |
| F9 mass rules | builder rules; stand-ins for unmodelled hardware | stand-ins: #7 saddles and posts; #10 shaft assembly (now the real E5 masses); harness length difference booked at 0.06 kg per metre (servo runs 0.012 kg/m, D2 item 9); items below 0.1 % of MTOW not booked |
| F10 identical model fidelity | E1 segmented drag on all 11; no swirl, rotor–rotor or wake-ingestion physics in the primary runs | swirl only as a sensitivity on the reference and every tractor design together; known omissions and their direction in section 10.5 |
| F11 uniform structural sizing | spar caps and joints for factor of safety 1.5; tube walls stepped in 0.5 mm where the margin is negative | mass differences to the reference re-sized by the same rule, booked before flight: wing factor (#1 1.115), tube walls (#3 +0.011, #4 −0.012, #8 −0.070 kg) |

### 10.3 Metrics and decision vocabulary (PLAN §4.3–4.4)

**Primary metrics** (they carry the performance verdicts):

1. reference-mission energy, G6 at 15 °C;
2. endurance at 15 °C (SKY3-001);
3. cruise Wh/km at the design speed, G5;
4. hover power, steady;
5. G8 wind-envelope limit;
6. G9 hover-hold limiting wind (2 m, SKY3-009b);
7. G12 safe rate, separately for hover and for cruise;
8. G14 safe rate.

**Secondary metrics:** the G6 mission feasibility table, G7 margins, G10 success rate and altitude keeping, G11 robustness counts, touchdown speed (SKY3-020), back-transition altitude loss, strike-exposure and contact counts, servo hinge moments, requirement statuses (SKY3-001 to 020), and the P0 checks (static motor-out trimmability, pitch fraction at the end of conversion, cruise rudder-to-motor-out ratio, CG range, transition power, aileron roll power).

**Decision rules, each variant against `ref`, paired** (quoted from PLAN §4.4):

- **Energy, power, endurance, range.** "**Δ** is the flown common-random-number mean difference (variant − ref over the paired seeds), in % of the reference. For a metric with no flown value (hover power, T/W), Δ is the trim value." "The **interval** is the 90 % interval of the paired difference from the placement uncertainty study."
  - "**Tie**" when "|Δ| < 1 % (a practical floor …) *or* the interval includes zero."
  - "**Small**" (direction stated) when "1 % ≤ |Δ| ≤ 3 % and the interval excludes zero."
  - "**Better** / **worse**" when "|Δ| > 3 % … and the interval excludes zero."
  - "**Inconclusive**" when "the flown Δ and the uncertainty study's nominal Δ disagree in sign, or differ by more than 1 percentage point." The campaign code also calls a result inconclusive when the interval excludes zero on the other side of Δ, and does not apply the sign test when both values are inside the 1 % floor (`decidePlacementEnergy`, src/analysis/campaign.js).
- **Pass rates** (G8 cells, G10, G11, G12, G14): "a difference is called only when the 95 % Wilson intervals … of the pooled group counts are disjoint."
- **Continuous quantities** (hold error, altitude loss, touchdown speed): "a difference needs > 25 % *and* disjoint seed spreads."
- **Envelopes** (G8; G9 against the 2 m limit): "success means ≥ 2/3 of seeds in *every* direction at every wind up to the limit." A difference needs "≥ 2 grid steps, or 1 step with disjoint 95 % Wilson intervals of the pooled pass counts at the first wind the lower design fails. A single grid step without that is a tie."
- **Requirements:** "any SKY3 status that moves to `fail` is flagged **'disqualifying unless fixed'**."
- **Hypotheses:** "each H-item … is marked **confirmed**, **refuted** or **inconclusive** against its stated metric, direction and size."
- **Structures:** "a 'better/worse' claim needs the ordering of the governing margin of safety (or frequency, or whirl speed) to hold under every one-at-a-time perturbation: ±20 % on each material class's properties, ±50 % on the servo / hinge stiffness and ±50 % on the D-box GJ." A flag is "robust" only if it triggers at both ends.
- **Manufacturability:** "a difference needs ≥ 5 rubric points out of 100 *and* must survive the one-at-a-time ±50 % weight perturbation" (22 perturbations).
- **No aggregate winner:** "The report gives a scorecard per variant … The team decides."

**Two more verdict labels appear in the campaign output.** "**Pending**" means that |Δ| is at least 1 % but the paired uncertainty interval was not attached yet (the uncertainty run is now complete, so no final verdict should read pending). "**Not established (model domain)**" marks a flown pass-rate or envelope verdict that changes when the runs whose only problem is the rotor model's vortex-ring domain flag are counted as failures instead of passes. This is the D-G1 scoring of the updated-physics campaign ([DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) §1.5), reused by the placement code. PLAN §4.4 does not name this label; it comes with the reused campaign scoring. Under the same scoring a tilt prop strike counts as an operational-limit violation, so a `ref-asbuilt` run with a strike fails.

**Reading G12 and G14.** Rotor faults are plant-only, with no detection or re-allocation, so G12 measures inherent tolerance and is read together with the static one-motor-out trim. No placement is called better on flown motor-out unless the Wilson rule calls it. G14 tilt jams inject one fault per run (survival per jam); `collective-shaft` has one tilt servo against two, so the scorecard also gives the rate-weighted tilt-loss exposure, N_tilt servos × (1 − survival) (PLAN §4.3).

### 10.4 Uncertainty (PLAN §4.5; D3 item 1)

A paired Latin-hypercube study propagates parameter uncertainty into every variant − reference difference: **512 draws, seed 26, 65 dimensions** (21 shared, 13 component, 12 design, 19 placement), 2.38 core-s per design-draw, 3 h 44 min wall on one worker ([placement-study/campaign/uncertainty.md](placement-study/campaign/uncertainty.md); complete).

- **Shared and component inputs** (atmosphere, battery, motor, prop and controller-model inputs) take one draw value for all 11 designs, because the hardware is identical. **Design-scope inputs** of the tilt-2p2 also take one value per draw, because the airframe is the same.
- **Placement-scope inputs** are drawn independently per variant: nacelle / pod-beam drag factor 0.5–2.0 (#1); structural-mass factor 0.8–1.3 of new or changed structure; stand-in drag factor 0.5–2.0 (#7 saddles, #10 fairing); harness-mass factor 0.7–1.3; pusher-wake cruise propeller-efficiency loss 0–6 % (#8); cant installation error ±1° (#6, #10).
- **The boom download coefficient (±30 %) is shared**, because the same physics acts on every boom, bar and pod beam (review change). Its correlation with each Δ is reported.
- **Swirl** is not in the uncertainty run; it is a separate on / off model-form sensitivity.
- **`short-pods`' 18x11 prop (D3 item 1).** The prop's model-form inputs are shared, but its blade-shape inputs are drawn per prop type, because a generic blade geometry has a different error for each product. This widens `short-pods`' cruise interval by 3–6 points, which is real uncertainty about the 18x11 choice; the `short-pods-16x10` sensitivity isolates the geometry.
- Output: the 90 % interval of each variant − ref difference for every primary energy, power and endurance metric, and for T/W, balanced T/W, stall speed and MTOW. Infeasible draws are counted, never dropped.

### 10.5 Limitations

From PLAN §7.1 and §3.2 F10, with the direction each one biases the comparison where it is known:

- **Preliminary structures (audit F27).** Beam and thin-wall screening of the builder geometry with handbook materials; no measured geometry, coupons, joint proofs or modal tests. The structures report lists what must be measured first.
- **No swirl, rotor–rotor or wake-ingestion physics in the primary runs.**
  - Swirl on the wing would help the tip-mounted tractors of `wingtip-tilt` most; it enters only as a sensitivity (section 4.11).
  - Rotor–rotor wake interaction in transition is not modelled. The rear rotors ingest the front wakes in the reference and most variants but not in `wingtip-tilt`, so the omission qualitatively favours `wingtip-tilt` and `wide-booms` in transition.
  - `swap-pusher`'s pushers ingest the wing wake, the boom, the stopped front lift rotor and nacelle; this is carried only as the 0–6 % efficiency-loss input and the 6 % flown sensitivity.
- **Stopped-rotor slipstream omission.** A stopped rotor's blade drag uses the free stream, not the slipstream it sits in. For the reference and every in-line tractor design this understates cruise drag by about 0.4 % (wake factor about 0.55 at 6.4 rotor radii), so `wingtip-tilt` and `swap-pusher`, which do not have it, are slightly disadvantaged.
- **Stand-ins for unmodelled hardware.** `low-boom`'s saddles and taller posts (mass and drag) and the harness deltas are fixed estimates, with their uncertainty in the placement-scope inputs.
- **Whirl-flutter screen.** It is an order-of-magnitude, comparative screen (simplified Reed / Houbolt form) using structural stiffness only. With the tilt servo and hinge compliance in series (pre-registered 20 N·m/rad), every design falls to about 12 m/s, because the servo dominates the stiffness. That value would flag all 11 designs equally, so it is reported once as a shared risk: **the team needs a bench measurement of the tilt-servo holding stiffness.**
- **Quick-trim against flown.** Hover power and T/W have no flown value; their Δ is the trim value with the paired interval. Screening numbers are never study results.
- **Rigid body.** No aeroelastic tip twist or pod-mount flexibility in flight (relevant to `wingtip-tilt`, `low-boom`, `collective-shaft`); these appear only in the static structural checks and the whirl screen.
- **Landing gear** at the faired budget of 0.0025 m² for every design (section 1.5).
- **Controller.** This project's INDI / WLS controller with surfaces-first cruise allocation, not PX4 or ArduPilot; one set of gains for all designs (F5); no fault detection or fault-tolerant control.
- **Few seeds.** 2–3 seeds per cell; a single run can move a tie, so rates near the Wilson boundary are fragile.
- **Untested or dropped pieces.** The `wingtip-tilt-fin` sensitivity was not built, so WT-5's cost part is untested (D2 item 10.4); G11's joint registry draws were dropped (defined only on the three-design plan, D2 item 10.3).
- **Builder static clearance check** ignores gear legs; the E4 sweep, which includes them, is the binding check (D2 item 12). `swap-pusher`'s rear gear-leg station is a 0.2 mm build-tolerance item.
- **Parameters.** The best-estimate parameter set of the updated-physics comparison, with its preliminary evidence ([PARAMETER_SET.md](PARAMETER_SET.md)); no hardware validation.

### 10.6 Deviations and pre-flight review changes (summary)

The full text is in [placement-study/PLAN.md](placement-study/PLAN.md) ("Review changes" and "Deviations"). All of these were made **before any study flight**.

**Adversarial review (2026-12-23), 23 changes.** The main ones: F7 rewritten (every design flies its strike-free range; `ref-asbuilt` becomes a link sensitivity) after flown checks showed the reference driving its front props into the booms; stand-ins booked for unmodelled hardware (#7 saddles and posts, #10 shaft mass, #1 harness) and a uniform structural re-sizing rule (new F11); the swirl sensitivity made symmetric (reference and every tractor design together); `short-pods` relabelled from P+M to M; rubric hypotheses added for every M and P+M variant; a 1 % practical tie floor and an "inconclusive" rule added, the envelope rule aligned with the campaign code, and the boom download coefficient shared across designs; the CPU budget re-based on measured run times; the whirl screen and rubric anchors fixed as formulas.

**D1, E7 freeze (2026-12-24).** Extensions E1–E3, E5, E6, E8 and E10 landed with the placement registry. R-CG, R-TAIL and the F7 clip were re-run and frozen. `swap-pusher` first clipped at 0° because the sweep now includes gear legs (resolved in D2). The cant rule kept 10°, with the note that no cant meets the yaw condition once the tilt range is clipped. Swirl implementation choices and their lifting-line cross-check. `collective-shaft` modelled with the real E5 shaft (hover download booked; the `allocate:false` approximation dropped). The gear drag recorded as a faired-leg budget. The `wing.centerSpan` schema range widened to 1.2 m. Re-screen of the frozen designs.

**D2, integration freeze (2026-12-24).** The structural hooks frozen (wing factor, harness, tube walls; `wingtip-tilt` 1.115 against the pre-registered 1.15). `swap-pusher` rear gear legs moved 5 mm forward to keep its −10° limit (lead decision); the 0° clip becomes a sensitivity. `collective-shaft`'s shaft re-sized to Ø16 × 3.0 mm (lead decision). R-CG re-frozen, with `swap-pusher` on the F2 fallback (1.11 mm aft). F6 check (no speed scaling). Pre-study flown check: all 11 completed the transition test; strike and contact counts 0. The structures engineer's 12 method interpretations. Campaign implementation notes (G8 87 runs per design, cut 3 adapted to 3 G9 headings, G11 joint draws dropped, `wingtip-tilt-fin` not run, uncertainty cost 2.5 core-s per design-draw). A servo-jam logging fix with no dynamics change.

**D3, lead decisions before the flights (2026-12-24).** No change to the uncertainty scope for `short-pods`' prop (section 10.4). Run order: calibration first, then the full campaign with the uncertainty run beside it; the code committed on branch `placement-study` before the first study flight. **Calibration: no cuts** (section 10.7).

### 10.7 CPU budget and calibration (PLAN §4.7; D3 item 3)

- **Plan budget:** 3 core-h per design, 33 core-h for the 11, with a calibration step before any variant flies and a fixed cut order (G11 sensor items, G7 corners, G9 headings, G2 flown runs, G14 slow-servo cases) if the projection exceeds it.
- **Calibration** (`docs/placement-study/campaign/calibration.json`): the reference's G8 group, 93 runs at 10.3 s per run, 0.0900 core-s per simulated second (10.5 × real time; 1.04 × the static estimator), load average 2.9 on 4 cores.
- **Projection:** 16.9 core-h of runs + 5.1 core-h for the uncertainty run + 0.1 for structures = **22.1 core-h** against 33. **No cut was needed**; the campaign runs with `--cuts none`.
- **As run:** the campaign listed **5,846 runs (5,409 flown)**. A first start flew 101 runs and was stopped; the restart queued the remaining **5,652** (the 93 calibration runs and those 101 came from the result cache; both starts carry the same code-version tag, `placement-1-9808d15b1863-10d0fb22`). The uncertainty run took 3 h 44 min on one worker beside it.

<!-- RESULTS:cpu — final campaign wall time and core-hours from summary.json. -->

### 10.8 Reproduction

**Code version.** The study flights run on the code frozen on branch `placement-study` at `fd4365a` (code-version tag `placement-1-9808d15b1863-10d0fb22`, Node v22.23.5). The later merge `d95fe8a` (main's updated-physics comparison) changed only report, figure and probe scripts, none of the run code, so the cache tag is unchanged.

```sh
# designs and geometry (fast)
node scripts/placement-deltas.js all                         # every design's parameter differences vs tilt-2p2@ref (builds nothing)
node scripts/placement-deltas.js all --vs-preset             # ... vs the raw tilt-2p2 preset (shows the study-wide settings)
node --test tests/placements.test.js tests/builder-placement.test.js tests/structures.test.js tests/ui-placement.test.js

# structures and rubric (E11, preliminary)
node scripts/structures.js                                   # docs/placement-study/structures.json and structures.md

# campaign, in the §4.7 order (resumable; cache .campaign-cache/placement)
node scripts/placement-campaign.js --list --workers 3        # expansion, run counts and cost projection; runs nothing
node scripts/placement-campaign.js --calibrate --workers 3   # reference G8 only -> campaign/calibration.json
node scripts/placement-campaign.js --cuts none --workers 3   # full campaign -> results.jsonl, summary.json/md, tables.md, figures/
node scripts/placement-campaign.js --uncertainty-run --workers 1   # paired LHS, 512 draws, seed 26 -> uncertainty.json/md
node scripts/placement-campaign.js --registry                # placement section of docs/PARAMETER_REGISTRY.md
node scripts/campaign-report.js --placement                  # figures/ and tables.md again from campaign/summary.json
node scripts/placement-campaign.js --quick --no-write        # smoke test (prints, writes nothing)

# browser
node scripts/serve.js 8080                                   # then open http://localhost:8080/#preset=tilt-2p2&placement=ref
node scripts/ui-smoke.js                                     # end-to-end browser smoke test incl. the placement selector
node scripts/bundle.js                                       # single-file build dist/sky3-evtol-sim.html

# this report
node scripts/md-to-pdf.js docs/MOTOR_PLACEMENT_STUDY.md
```

How each command was checked for this draft (the campaign was running, so nothing that flies or writes study outputs was started):

| command | check |
|---|---|
| `placement-deltas.js all` | run; prints the deltas of section 2 |
| `placement-campaign.js` (all forms above, plus `--designs`, `--groups`, `--help`) | flags parsed by the script's own `parseArgs` (imported, not executed); an unknown flag is rejected. Not run |
| `placement-campaign.js` run list | the spec expansion (`makePlacementContext` + `expandPlacement`, as `main()` does) gives 5,846 runs, 5,409 flown, matching `calibration.json` |
| `campaign-report.js --placement` | flag and input (`summary.json`) read from the source; not run |
| `structures.js` | exists; flags `--ids`, `--flights`, `--flights-file`, `--campaign`, `--no-fixed-point`, `--no-write` read from the source; not run (structures work in progress) |
| `tests/ui-placement.test.js` | run: 9 of 9 pass. The other listed test files exist; not run during the campaign |
| `serve.js` | run on a free port for the browser checks of section 9 |
| `ui-smoke.js`, `bundle.js` | exist; flags (`--bundle`; `--out`, `--strip`, `--artifact`) read from the source; not run |
| `md-to-pdf.js` | run on this draft (output to a scratch folder) |

**Source documents:** [placement-study/PLAN.md](placement-study/PLAN.md) (pre-registration, Appendix A screening, Deviations D1–D3), `src/vehicle/placements.js` (frozen designs), [placement-study/structures.md](placement-study/structures.md), [placement-study/campaign/uncertainty.md](placement-study/campaign/uncertainty.md), `docs/placement-study/campaign/calibration.json`, and, once the campaign finishes, `docs/placement-study/campaign/summary.md`, `tables.md` and `figures/`. Earlier reports: [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) and [DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md).
