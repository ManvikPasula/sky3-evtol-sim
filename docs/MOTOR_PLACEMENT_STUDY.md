# Sky 3-1 motor-placement study: ten ways to place the four motors of the tilt-2p2

**Status: final, 2026-12-25.** Every result is in: the flown campaign (5,849 runs), the paired uncertainty study, the preliminary structures and manufacturability reports, and the performance analysis. The study found a defect in the simulator's optional propeller-swirl model. It was fixed, a review of the fix tightened it once more, and the affected cells were flown again; every swirl result in this report comes from the re-flown cells (section 4.12). Numbers labelled **"screening estimate, before flights"** come from quick trims in the pre-registration ([placement-study/PLAN.md](placement-study/PLAN.md)); they motivated the hypotheses and are **not** study results. The structural numbers are preliminary sizing, not clearance to fly (section 1.6). The study code and data were merged into `main` in commit 4fc7756; [placement-study/README.md](placement-study/README.md) maps every study file and explains how to regenerate it.

The main design is the **tilt-2p2**: two front tilt rotors (they tilt from hover to cruise) and two rear lift rotors (they stop in cruise), on twin booms with an H-tail. The study keeps those four motors, their props, the battery, the payload and the controller, and moves the motors around. Each of the ten placements was chosen because it should either fly better (**P**) or be easier and more robust to build (**M**); two were chosen for both (**P+M**). Every placement is compared pairwise with the same reference airframe. There is **no overall winner**: the report gives a scorecard per variant and the team decides (PLAN §4.4).

---

## At a glance

**The short answer.** No placement is better than the reference on both performance and manufacturing. Two placements cut hover power clearly: `short-pods` (−5.3 %, all of it from its larger front props) and `swap-pusher` (−4.1 %). None is decided better on mission energy, cruise energy, endurance, wind envelopes or fault tolerance. No placement scores decidedly better on manufacturability. Three score decidedly worse: `wingtip-tilt`, `wide-booms` and `collective-shaft`. The user's own example, wingtip tilt pods, costs energy, structure and build effort in this model.

How to read the list: each variant is compared with the reference `ref` on its own. The verdict words (**tie**, **small better / small worse** for 1–3 %, **better / worse** for more than 3 %, **not established**) are the pre-registered rules of section 10.3. "Not established" means the rule's answer changes when runs that hit the edge of the rotor model's validity are counted as failures. **T/W** is the static thrust-to-weight ratio in hover. **MoS** is the structural margin of safety, where a negative value as built means the part needs a thicker wall. The **rubric** is the manufacturability score, with the reference at 50 of 100. The list ranks nothing; the team weighs the rows (PLAN §4.4).

- **#1 `wingtip-tilt` (chosen for performance): no gain; costs on every axis.**
  - *Performance:* mission energy +3.4 % (worse), hover power +7.4 % (worse) and endurance −4.9 % (worse). Most of this comes from 0.41 kg of extra mass.
  - *Requirement:* static T/W 1.741, below the 1.8 of SKY3-009a, so it is **disqualifying unless fixed**.
  - *The aerodynamic argument:* with propeller swirl modelled on both aircraft, the cruise penalty shrinks from +2.9 % to +0.9 %, but it never turns into a gain.
  - *Structure:* the weakest wing of the set (MoS −0.60 as built). It is flagged for whirl flutter, a prop–wing vibration instability, at 45.6 m/s against 84.5 m/s for `ref`. Its pods misalign by 2.63° against a 1.5° limit.
  - *Manufacturing:* rubric 32.3, worse.
  - *Worth considering:* not as modelled here.
- **#2 `wide-booms` (performance): flies like the reference; harder to build.**
  - *Performance:* every scorecard row ties (energy within +0.7 %). Hover yaw authority rises by 34.5 % on paper, with no flown benefit.
  - *Structure:* the boom loads now cross a wing-panel joint (MoS −0.37, worse).
  - *Manufacturing:* rubric 41.8, worse. It needs 6 more connector pairs, 90 s more assembly and 3 transport layers instead of 2.
  - *Worth considering:* only if hover yaw margin becomes the limiting problem.
- **#3 `long-front-arm` (performance): ties everywhere; its claim was refuted.**
  - *Performance:* the expected thrust-balance gain (+5.9 % moment-balanced T/W) falls inside the uncertainty, so it is a tie.
  - *Structure:* softer front arms (first bending mode 17.5 Hz against 22.0 Hz) and boom MoS −0.26 (worse).
  - *Manufacturing:* rubric 48.3, tie.
  - *Worth considering:* only if the built aircraft ends up tail-heavy.
- **#4 `short-pods` (manufacturing): the manufacturing claim is confirmed; it has the best hover, but from the props.**
  - *Performance:* hover power −5.3 % (better) and T/W 1.992 (better). It is the only design that clears the reference's SKY3-009a warning. Both gains come from the larger 18x11 front props that this placement forces; moving the pods aft alone changes hover by only +0.2 %. Cruise +1.5 % is a tie.
  - *Structure:* stiffer front arms (29.4 Hz, better), but a robustly lower whirl speed (77.8 against 84.5 m/s, from the larger props).
  - *Manufacturing:* rubric 51.6, tie.
  - *Costs:* the smallest margin between prop and boom (2.75°). It also loses most of the reference's survivable motor failures (1 of 64 against 15 of 64; not established).
  - *Worth considering:* for hover-heavy missions, after a bench test of the 18x11 prop.
- **#5 `underslung-lift` (performance): a small, cheap hover gain.**
  - *Performance:* hover power −1.02 % (small better). It clears the 1 % threshold by only 0.02 points, so the result is fragile. Every other row ties.
  - *Structure and manufacturing:* the same parts. Structure equals the reference; rubric 48.1, tie.
  - *Cost:* the rear props sit 150 mm above the ground instead of 310 mm.
  - *Worth considering:* as an add-on to another placement, if the team flies from smooth ground.
- **#6 `canted-lift` (performance): the yaw gain it was chosen for does not appear.**
  - *Performance:* with the front tilt travel clipped to avoid prop strikes, hover yaw is limited by the front pods, so the 10° cant adds only +0.6 % yaw authority (+11 % in screening). It costs +1.13 % hover power (small worse).
  - *Structure:* equal to the reference.
  - *Manufacturing:* rubric 46.9, tie. The cant wedges are a ±0.5° precision part.
  - *Worth considering:* not in this form.
- **#7 `low-boom` (performance and manufacturing): a geometric guard against prop strikes, at a small energy cost.**
  - *What it buys:* 13° more back-tilt without a strike, guaranteed by geometry rather than software. It has the largest margin to prop–boom contact (4.75°).
  - *Performance:* small worse on all four energy rows (+1.7 to +1.9 %). The flown benefit (back transition, wind envelope) is not shown; every row ties.
  - *Structure:* boom MoS −0.20 (worse).
  - *Manufacturing:* rubric 46.6, tie. The manufacturing claim is confirmed.
  - *Worth considering:* if the team wants a mechanical rather than a software guarantee against prop strikes.
- **#8 `swap-pusher` (performance and manufacturing): lighter, with a better hover; its cruise saving is only a tie, and it pitches hard in wind.**
  - *Performance:* hover power −4.12 % (better), from 0.145 kg less mass and less boom download (the downward push of the rotor wash on the structure below it). Cruise −1.8 % and endurance +3.2 % are ties. A 3 % loss from the pusher props ingesting the wing wake, which the model leaves out, would cancel the cruise saving.
  - *Flight:* it has the study's one decided flight difference: it loses more height in a calm back transition (0.586 m against 0.319 m, worse). It has 59 runs above 2.5 g against 21 for the reference, and its servo-fault rate is not established.
  - *Structure:* the stiffest arms (38.7 Hz) and the best whirl margin (90.8 m/s), both better.
  - *Manufacturing:* rubric 51.2, a tie whose sign is not robust. The manufacturing claim is refuted.
  - *Worth considering:* for hover-heavy missions, after a pusher-wake test and a look at its pitch behaviour in strong wind.
- **#9 `tailboom-bars` (manufacturing): ties everywhere; the manufacturing claim is refuted.**
  - *Performance:* every row ties (hover −0.76 %).
  - *Manufacturing:* rubric 50.9, tie.
  - *Structure:* one new flag. The rear rotor bar resonates with the lift-rotor speed (66.2 Hz), so it must be tap-tested and detuned.
  - *Worth considering:* as a tail-module choice made on other grounds.
- **#10 `collective-shaft` (manufacturing): the manufacturing claim is refuted, and it costs energy.**
  - *Manufacturing:* one tilt servo instead of two, but the shaft, 4 bearings, the coupling and 4 cant wedges give rubric 38.3 (worse).
  - *Performance:* mission +4.9 %, hover +9.7 % and endurance −6.9 %, all worse. T/W 1.778 is below 1.8, so it is **disqualifying unless fixed**.
  - *Structure:* robust whirl flag (35.2 m/s, below the 44.6 m/s design dive speed).
  - *Faults:* a jammed shared servo freezes both pods (6 of 12 jam runs survived against 12 of 12; not established).
  - *Worth considering:* no.

**Common to every design, the reference included:**

- a mechanical tilt stop at the flown servo limit;
- a bench measurement of the tilt-servo holding stiffness;
- a larger tilt servo for 9 of the 11 designs;
- quicker field assembly: the reference needs 11.5 min (690 s) and no variant needs less, against the 7.5 min of SKY3-015.

Two exploratory combinations, flown but **never scored**, show that the energy gains add up. They also inherit the losses in motor-failure tolerance (section 3).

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
- **Pre-registered.** The selection, the parameter changes, the fairness rules, the hypotheses, the decision rules, the structural method and the manufacturability rubric weights were fixed in [placement-study/PLAN.md](placement-study/PLAN.md) on 2026-12-23, before any study flight. Changes made later are listed there as Deviations D1–D6 (section 10.6). D1–D3 were made before any study flight. D4 was made during the flights, before any final result was read. D5 and D6 were made after the final results were read, and every item in them is marked post-hoc.
- **Pairwise against one reference.** Each variant is compared with `ref` only (not with other variants), on common random numbers (the same wind, gust and navigation-error realisations per seed).
- **No aggregate winner.** Rows are not weighted or summed. A placement that "wins" on energy and "loses" on manufacturability is reported as exactly that.
- **One controller for all.** No variant gets its own gains, limits or mission logic (F5). The controller's internal model is each variant's own built model, as for every preset. A placement that would need retuning shows up here as a weakness, not as a tuned result.
- **No fault-tolerant control.** Motor and servo faults are injected in the plant only; the controller is not told. G12 and G14 therefore measure inherent tolerance, as in the earlier comparisons.

### 1.3 What "the reference" is

The reference `ref` (`tilt-2p2@ref`) is the current tilt-2p2 preset with three study-wide settings that every one of the 11 designs carries (PLAN §3.1, `src/vehicle/placements.js`):

1. **Segmented boom drag (extension E1), 0.05 m segments.** Booms, rotor bars, pod beams, the tail boom and the cross-shaft are split into short drag bodies so that only the parts inside a rotor wash see it. The plain preset lumps each boom into one body; that lumped body would put a whole half-boom under a rear disc in some variants (a 4.3 % hover download artefact for `wingtip-tilt` in screening, PLAN §2.4).
2. **Strike-free tilt range (rule F7).** Every design flies the strike-free part of its servo travel. For `ref` the front tilt servos are limited to −15°…100° instead of the as-built −20°…100°, because at −20° the reference's own front props hit its booms (section 8). The current tilt-2p2 preset already carries this −15° limit, so for `ref` this setting adds nothing to the preset.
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

**Gear-drag sensitivity of the placement differences** ([placement-study/results/gear-sensitivity.md](placement-study/results/gear-sensitivity.md); steady-state trims, no flights; PLAN D4 item 9). Every design was trimmed again with the gear at 0.005 m² (bare legs) and at 0.0121 m² (drawn legs, unfaired), and every energy verdict was decided again with the shifted Δ.

- **At 0.005 m², no verdict changes.** The largest shift of any variant − ref Δ is 0.174 percentage points (pt). The closest call is `wingtip-tilt`'s cruise Wh/km: its interval becomes [+0.013, +9.387] %, so "small worse" survives by 0.013 pt.
- **At 0.0121 m², two `wingtip-tilt` verdicts soften by one step.** The largest shift is 0.569 pt. Cruise Wh/km becomes a tie (interval [−0.130, +9.014] %), and mission energy becomes "small worse" (interval [+0.488, +8.997] %). No verdict changes direction, and no other variant moves.
- **Hover power** does not depend on gear drag in this model.
- **Absolute values do move.** At 0.0025 / 0.005 / 0.0121 m² the reference cruises at 222.2 / 232.7 / 263.5 W. Its reference-mission energy is 188.3 / 196.3 / 219.4 Wh, and its endurance 65.34 / 62.33 / 54.95 min. Faired legs are therefore worth about 4.2 % of mission energy against bare legs and 16.5 % against the drawn legs on the reference (4.1–4.3 % and 15.8–16.6 % across the designs).

### 1.6 Structures and manufacturability are preliminary

The structural numbers (section 5) are **preliminary sizing and screening** under audit finding F27: Euler–Bernoulli beams, thin-wall torsion, handbook material values and the builder geometry, applied identically to every design (PLAN §5). They are good for comparing placements with each other; they do not clear any part for flight. The manufacturability rubric (section 6) uses proxies generated by fixed rules from the builder geometry and a generated parts list, with weights fixed before any flight.

### 1.7 Screening numbers, partial data and model gaps

- **Screening numbers** in sections 2 and 7 come from quick trims on a copied tree (PLAN Appendix A, 2026-12-23) and from the re-screen of the frozen designs on this tree (PLAN D2 item 7, 2026-12-24). They are labelled "screening estimate, before flights" wherever they appear.
- **Every conclusion uses the complete campaign** (section 10.1). The D4 rule clarifications were made while it flew, without reading any flown result (section 10.6).
- **Physics not in the primary runs:** propeller swirl on the wing, rotor–rotor wake interaction in transition, and pusher wake ingestion. Swirl and pusher-wake loss are flown as sensitivities (sections 4.11 and 4.12). The swirl model first flew with an implementation defect. The study found it, it was fixed, a review of the fix added one more bound, and the swirl cells were flown again (section 4.12). The direction in which each omission biases the comparison is listed in section 10.5.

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
- Flown tilt range −14°…100°: the larger prop reaches the boom earlier. Screening put the 10 mm clearance at −14.5° and contact at −17.0°; the sweep of the frozen design gives −14.25° and −16.75°.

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

### 3.1 Scorecard (PLAN §4.4)

The scorecard has nine primary rows: the eight primary metrics of section 10.3, with G12 split into hover and cruise.

- **Energy cells** give Δ in % of `ref` and the verdict (sections 4.1–4.3).
- **Flight cells** give the variant's value and the verdict (sections 4.4–4.7).
- **Counts** run better / small better / tie / small worse / worse / not established. No row is inconclusive.
- **Structure** gives the governing margin of safety as built (before the uniform re-sizing rule F11 thickens every failing member) and its ordering against `ref` (section 5).
- **Tilt servo** gives the margin of the most loaded tilt servo against the flown 99.9th-percentile hinge moment with a factor of safety of 1.5. It is measured against the torque that reaches the hinge through the linkage and against the bare rated torque (section 5.2).
- **Rubric** gives the manufacturability score out of 100 (`ref` 50) and its verdict (section 6).

Rows are not weighted and nothing is summed.

| design (claim) | mission energy · endurance · cruise Wh/km · hover power | G8 · G9 envelope (m/s); G12 hover · cruise safe; G14 safe | counts | requirements (static) | structure: MoS as built (ordering); flags | tilt servo MoS (hinge / rated) | rubric (verdict) |
|---|---|---|---|---|---|---|---|
| `ref` | 188.40 Wh · 65.34 min · 3.635 Wh/km · 1,149.7 W | 8 · 6.5; 1/16 · 5/16; 44/45 | — | warnings SKY3-008, SKY3-009a (T/W 1.829) | −0.16, front boom at the tilt mount, hand load (LC5b); none | −0.19 / −0.10 | 50.0 |
| `wingtip-tilt` (P) | +3.37 **worse** · −4.94 **worse** · +2.92 **small worse** · +7.39 **worse** | 8 · 8; 0/16 · 6/16; 38/45: all tie | 0 / 0 / 5 / 1 / 3 / 0 | **SKY3-009a fails (T/W 1.741): disqualifying unless fixed** | −0.60, wing shear web at the pod (**worse**); whirl (robust), deflection (robust), twist (not robust) | −0.47 / −0.41 | 32.3 (**worse**) |
| `wide-booms` (P) | +0.16 · −0.29 · +0.11 · +0.69: all tie | 10 · 6.5; 0/16 · 6/16; 41/45: all tie | 0 / 0 / 9 / 0 / 0 / 0 | as `ref` | −0.37, wing shear web at the boom (**worse**); none | −0.23 / −0.14 | 41.8 (**worse**) |
| `long-front-arm` (P) | +0.31 · −0.43 · +0.29 · +0.47: all tie | 10 · 6.5; 6/16 · 2/12; 42/45: all tie | 0 / 0 / 9 / 0 / 0 / 0 | as `ref` | −0.26, front boom (**worse**); none | −0.16 / −0.07 | 48.3 (tie) |
| `short-pods` (M) | +0.73 tie · +0.01 tie · +1.45 tie · −5.27 **better** | 8 · 6.5; 0/16 · 0/16; 45/45: all tie | 1 / 0 / 8 / 0 / 0 / 0 | clears the SKY3-009a warning (T/W 1.992) | −0.06, wing spar cap (better, not robust); tilt arm better (robust) | −0.19 / −0.10 | 51.6 (tie) |
| `underslung-lift` (P) | −0.08 tie · +0.25 tie · +0.03 tie · −1.02 **small better** | 8 · 6.5; 1/16 · 5/16; 44/45: all tie | 0 / 1 / 8 / 0 / 0 / 0 | as `ref` | −0.16 (equal); none | −0.06 / +0.05 | 48.1 (tie) |
| `canted-lift` (P) | +0.16 tie · −0.33 tie · −0.00 tie · +1.13 **small worse** | 8 · 8; 0/16 · 0/16; 44/45: all tie | 0 / 0 / 8 / 1 / 0 / 0 | as `ref` | −0.16 (equal); none | +0.05 / +0.17 | 46.9 (tie) |
| `low-boom` (P+M) | +1.76 · −2.24 · +1.69 · +1.87: all **small worse** | 8 · 6.5; 2/16 · 7/16; 45/45: all tie | 0 / 0 / 5 / 4 / 0 / 0 | as `ref` | −0.20, front boom (**worse**); none | +0.01 / +0.12 | 46.6 (tie) |
| `swap-pusher` (P+M) | −2.00 tie · +3.16 tie · −1.83 tie · −4.12 **better** | 10 · 8; 0/16 · 2/16: tie; 34/45 **not established** | 1 / 0 / 7 / 0 / 0 / 1 | as `ref` | −0.07, wing spar cap (better, not robust); tilt arm and whirl better (robust) | −0.07 / +0.04 | 51.2 (tie; sign not robust) |
| `tailboom-bars` (M) | −0.00 · +0.12 · +0.10 · −0.76: all tie | 8 · 6.5; 2/16 · 3/16; 44/45: all tie | 0 / 0 / 9 / 0 / 0 / 0 | as `ref` | −0.16 (equal); resonance (robust) | −0.30 / −0.22 | 50.9 (tie) |
| `collective-shaft` (M) | +4.91 · −6.86 · +4.30 · +9.70: all **worse** | 10 · 6.5; 0/16 · 0/16; 37/45: all tie | 0 / 0 / 5 / 0 / 4 / 0 | **SKY3-009a fails (T/W 1.778): disqualifying unless fixed** | −0.16 (equal); whirl (robust); shaft wind-up passes nominally (0.49° against 0.5°, not robust) | −0.27 / −0.19 (shared servo) | 38.3 (**worse**) |

*Sources: [placement-study/campaign/summary.md](placement-study/campaign/summary.md) (verdicts, re-derived independently in [placement-study/results/verdicts.md](placement-study/results/verdicts.md): 720 of 720 rows agree), [placement-study/structures.md](placement-study/structures.md) §0.1 and §8, and [placement-study/manufacturability.md](placement-study/manufacturability.md) §1.*

**How the table reads:**

- **The flight cells** show the G8 and G9 limiting winds, and G12 and G14 as safe landings out of the runs flown. Every G8 and G9 difference is one grid step, which the envelope rule calls a tie.
- **`long-front-arm`'s G12 cruise cell** has 12 runs, not 16. In 4 runs the aircraft had already left wing-borne flight and landed before the fault fired (section 4.6).
- **A tilt-servo margin below 0** means the fitted 3.43 N·m servo (6.86 N·m for the shared servo) is too small at a factor of safety of 1.5.
- **The worse margins of `wingtip-tilt`, `wide-booms`, `long-front-arm` and `low-boom`** are a mass cost after the F11 re-sizing, not a flight restriction.

![Placement scorecard: every variant against the reference](placement-study/figures/scorecard.svg)

*Figure 3.1: the nine primary verdicts per variant, with the SKY3-009a requirement flag. Each cell is coloured by its verdict; the structural margins and the rubric are in the table above.*

**Secondary rows (66 per variant, section 4).** Only one is decided: `swap-pusher` loses more height in a calm back transition (0.586 m against 0.319 m, worse). Every other secondary row ties or is not established.

**What the hypotheses say about the selection reasons (section 7).** The 56 pre-registered hypotheses came out 42 confirmed, 11 refuted and 3 inconclusive. For each variant's reason for selection:

| variant (claim) | the reason it was chosen | outcome |
|---|---|---|
| `wingtip-tilt` (P) | swirl recovery at the tip | confirmed in the swirl sensitivity only: the penalty shrinks by 2.06 pt but stays a penalty (WT-1) |
| `wide-booms` (P) | hover yaw and roll arms | confirmed on paper (yaw +34.5 %, WB-1); no flown benefit |
| `long-front-arm` (P) | moment-balanced thrust | refuted (LA-1: tie) |
| `short-pods` (M) | stiffer, shorter arms | confirmed (SP-6 better, SP-7 not worse) |
| `underslung-lift` (P) | less hover download | confirmed, fragile (UL-1: small better by 0.02 pt over the floor) |
| `canted-lift` (P) | hover yaw authority | confirmed on direction only (+0.6 % against +11 %, CL-1) |
| `low-boom` (P+M) | P: flown use of more back-tilt; M: strike margin | P inconclusive (LB-5); M confirmed (LB-1, LB-6) |
| `swap-pusher` (P+M) | P: cruise and mission; M: rubric | P refuted (SW-1: tie); M refuted (SW-7: tie) |
| `tailboom-bars` (M) | rubric | refuted (TB-3: tie) |
| `collective-shaft` (M) | rubric | refuted (CS-6: worse) |

### 3.2 Decision guide (the choice stays with the team)

- **If hover power or hover-heavy missions matter most:** look at `short-pods` (hover −5.27 %) or `swap-pusher` (hover −4.12 %). Both are decided better.
  - `short-pods`' gain belongs to its 18x11 front props. The same props at the reference station trim at −4.85 % hover power (a trim-only sensitivity), so bench-test the 18x11 before freezing the station.
  - On the reference mission plan, `short-pods` uses less energy than `ref` once more than 1.42 min of extra hover is added (G6 crossover).
  - Both keep far fewer of the reference's survivable motor failures (section 4.6). If motor-out tolerance matters too, that is the price.
- **If cruise energy, range or endurance matter most:** no placement is decided better.
  - `swap-pusher`'s −1.83 % Wh/km and +3.16 % endurance are ties. An installed pusher-wake loss of 3 % erases the Wh/km gain (+0.47 % against `ref`) and cuts the endurance gain to +0.75 % (65.83 against 65.34 min, trim). Measure that loss first, for example with a thrust test of a pusher prop behind a wing section.
  - Avoid `collective-shaft` and `wingtip-tilt` (worse) and `low-boom` (small worse).
- **If meeting the written requirements matters most:** keep the reference or a tie variant. `wingtip-tilt` and `collective-shaft` fail SKY3-009a (T/W below 1.8) and are disqualifying unless fixed. `short-pods` is the only design that clears the reference's SKY3-009a warning.
- **If build effort and repairability matter most:** no placement is decided better than the reference.
  - `short-pods` (51.6), `swap-pusher` (51.2) and `tailboom-bars` (50.9) tie.
  - `wingtip-tilt` (32.3), `collective-shaft` (38.3) and `wide-booms` (41.8) are robustly worse.
  - The largest build gain available is common to all designs: quick-release tube joints would save about 150 s and bring the reference from 11.5 to 9.0 min of field assembly (manufacturability.md §2).
- **If structural robustness matters most:** `short-pods` and `swap-pusher` have robustly stiffer tilt arms (first bending mode 29.4 and 38.7 Hz against 22.0 Hz), and `swap-pusher` has the best whirl margin; `short-pods`' whirl speed is robustly lower (77.8 against 84.5 m/s). Avoid `wingtip-tilt` and `collective-shaft` (robust whirl-flutter flags). With `tailboom-bars`, plan to tap-test and detune the rear bars.
- **If protection against prop strikes matters most:** `low-boom` buys 13° more strike-free back-tilt by geometry, and the largest margin to contact (4.75° against 3.75°). It costs 1.7–1.9 % energy. Any other design relies on a software clip plus a mechanical stop (section 8.5).
- **If tolerance of a motor failure matters most:** no placement improves it.
  - The reference survives 15 of its 64 complete motor failures, all of them failures of a tilt rotor.
  - `short-pods`, `canted-lift`, `swap-pusher` and `collective-shaft` keep 0 to 3 of them (not established).
  - Any design would need fault-tolerant control.

**Which changes combine.** The pre-registered composite rule (PLAN §4.6) was met. Two compatible combinations were flown on fresh seeds as an **exploratory check that is never scored**. They appear in no verdict and have no structural check or rubric score of their own ([placement-study/results/composite/README.md](placement-study/results/composite/README.md); performance.md §8; PLAN D5 item 4).

| exploratory composite (never scored) | hover power | mission energy | cruise Wh/km | pooled motor-failure safe landings |
|---|---|---|---|---|
| `cx-swap-under` = `swap-pusher` + under-slung front lift rotors | −4.65 % [−5.85, −3.32] | −2.10 % [−1.97, +1.84] | −1.83 % [−1.57, +2.72] | 5/96 against 25/96 for `ref` |
| `cx-short-under` = `short-pods` + under-slung rear lift rotors | −6.17 % [−9.22, −3.08] | +0.68 % [−5.34, +6.33] | +1.46 % [−5.29, +8.06] | 3/96 against 25/96 |

- **Energy adds up.** Within 0.11 pt, the composites equal the sum of their parts, except `cx-swap-under`'s hover. That saving is 0.48 pt smaller than the sum, because the swap has already removed most of the download that under-slinging removes.
- **The motor-failure deficit carries over** from `swap-pusher` and `short-pods`.
- **Every primary flight row ties.**
- **Not combinable:** `swap-pusher` and `short-pods`, because both redefine the front rotor station.
- **Combining is a small step.** Under-slinging the lift rotors is a cheap add-on worth about 0.5–0.9 pt of hover power on top of either design, at the cost of ground clearance: on `underslung-lift` the lowest prop comes down to 150 mm, against 310 mm on `ref` and `short-pods` and 170 mm on `swap-pusher` (the composites were not measured).

**What to build or measure first, whatever the choice:**

1. **The tilt units.** Fit a mechanical tilt stop at the flown servo minimum. Measure the tilt-servo holding stiffness and backlash on the bench. At the assumed 20 N·m/rad, the flown hinge moments would close the margin to prop–boom contact on every design (section 5.2). The whirl-flutter estimate with the servo in series is also only 10.1–12.1 m/s on every design.
2. **A larger tilt servo.** The reference needs about 4.3 N·m rated against the fitted 3.43 N·m. About 6.5 N·m per pod covers every design.
3. **A front-boom clamp proof test** with the re-sized 1.5 mm wall. The hand load at the tilt mount governs the reference structure.
4. **Faired gear legs** that meet the 0.0025 m² budget (section 1.5).
5. **Before choosing `short-pods`:** a thrust and power bench test of the 18x11 prop. Its cruise uncertainty interval spans −5.3 % to +8.0 %.
6. **Before choosing `swap-pusher`:**
   - a pusher-wake loss test;
   - a check of the rear gear-leg station, which has 0.2 mm of tolerance;
   - a tap test of the front lift stub (55.3 Hz, 1.7 % below the lift-rotor speed band);
   - flown checks of its pitch attitude in strong hover wind (section 4.5).

The per-design measurement lists are in [placement-study/structures.md](placement-study/structures.md) §0.3.

---

## 4. Performance results

Each subsection compares every variant with `ref` under the pre-registered rules (section 10.3). Δ is variant − reference in % of the reference unless stated.

### 4.1 Energy and endurance (G6 reference mission, endurance, G1 payload, G2 mass growth)

*Decided by:* reference-mission energy at 15 °C and SKY3-001 endurance (primary metrics 1 and 2), with the energy tiers and the paired 90 % uncertainty interval; payload and mass-growth rows are secondary.

| design | mission energy, Wh | Δ % [90 % interval] → verdict | endurance, min | Δ % [90 % interval] → verdict |
|---|---:|---|---:|---|
| `ref` | 188.40 | — | 65.34 | — |
| `wingtip-tilt` | 194.75 | +3.37 [+0.74, +9.51] → **worse** | 62.11 | −4.94 [−11.62, −2.02] → **worse** |
| `wide-booms` | 188.71 | +0.16 [+0.04, +0.27] → tie | 65.15 | −0.29 [−0.46, −0.14] → tie |
| `long-front-arm` | 188.98 | +0.31 [+0.18, +0.43] → tie | 65.06 | −0.43 [−0.63, −0.24] → tie |
| `short-pods` | 189.77 | +0.73 [−5.26, +6.39] → tie | 65.35 | +0.01 [−6.24, +7.37] → tie |
| `underslung-lift` | 188.25 | −0.08 [−0.13, −0.01] → tie | 65.50 | +0.25 [+0.12, +0.43] → tie |
| `canted-lift` | 188.69 | +0.16 [+0.10, +0.16] → tie | 65.13 | −0.33 [−0.45, −0.25] → tie |
| `low-boom` | 191.72 | +1.76 [+1.12, +3.29] → **small worse** | 63.88 | −2.24 [−3.93, −1.57] → **small worse** |
| `swap-pusher` | 184.64 | −2.00 [−1.91, +1.95] → tie | 67.41 | +3.16 [−1.56, +3.00] → tie |
| `tailboom-bars` | 188.40 | −0.00 [−0.11, +0.20] → tie | 65.42 | +0.12 [−0.19, +0.32] → tie |
| `collective-shaft` | 197.64 | +4.91 [+3.58, +8.08] → **worse** | 60.86 | −6.86 [−11.17, −5.14] → **worse** |

*Mission energy: the flown 45-min reference plan (G6, seed 0, calm 15 °C). Endurance: trim at 15 °C (SKY3-001). The interval is the 90 % interval of the paired difference from the uncertainty study (512 draws).*

- **`swap-pusher`'s interval lies on the unfavourable side of its own Δ** (for example −2.00 % against [−1.91, +1.95] % for mission energy, and +3.16 % against [−1.56, +3.00] % for endurance). The uncertainty study draws the 0–6 % pusher-wake loss, which can only add power, so the interval includes zero and the rule calls a tie.
- **Two rows sit inside the 1 % floor on both the flown and the nominal value** (`tailboom-bars` mission, `canted-lift` cruise). They are ties by the D4 item 2 exemption; the literal text would call them inconclusive.
- **No flown energy row contains a failed, limit-violating or model-domain run.**

![Energy and power deltas with the paired uncertainty](placement-study/figures/energy-deltas.svg)

*Figure 4.1: Δ against `ref` for mission energy, endurance, cruise Wh/km and hover power, with the paired 90 % intervals. The 1 % floor and the 3 % "better / worse" line are marked.*

**Why (mechanisms, [placement-study/results/performance.md](placement-study/results/performance.md) §7).** Mission energy follows cruise power, because the 45-min plan is about 89 % cruise.

- **Worse: mass and drag.**
  - `collective-shaft`: the shaft fairing alone adds 3.95 pt of cruise power, and the design carries 0.230 kg more mass.
  - `wingtip-tilt`: 0.41 kg of pod beams, a heavier wing and longer wiring raise the wing's lift-dependent drag (+2.84 pt) and add beam drag (+1.17 pt).
  - `low-boom`: the saddles and taller posts add mass and drag (+1.41 pt from the saddle and gear drag).
- **`swap-pusher`'s saving comes from taking the tractor slipstream off the wing and booms, plus 0.145 kg less mass.** It is not a propeller-efficiency gain, and it disappears with a 3 % pusher-wake loss (section 4.11).
- **Payload and empty-mass growth (G1, G2):** all 6 secondary rows tie for every variant.

### 4.2 Hover power

*Decided by:* steady hover power (primary metric 4; trim value with the paired interval). For `short-pods`, the prop and placement parts are shown separately (decomposition designs).

| design | hover power, W | Δ % [90 % interval] → verdict | main cause (pt of the reference's hover power) |
|---|---:|---|---|
| `ref` | 1,149.7 | — | — |
| `wingtip-tilt` | 1,234.6 | +7.39 [+5.98, +10.17] → **worse** | mass +7.44 (+0.410 kg) |
| `wide-booms` | 1,157.6 | +0.69 [+0.48, +0.90] → tie | mass +0.70 |
| `long-front-arm` | 1,155.0 | +0.47 [+0.05, +0.88] → tie | mass +1.13, offset by more thrust on the larger rear discs |
| `short-pods` | 1,089.1 | −5.27 [−8.21, −2.33] → **better** | disc area of the 18x11 props −4.66; less mass −0.90 |
| `underslung-lift` | 1,138.0 | −1.02 [−1.56, −0.61] → **small better** | download 2.24 → 1.45 % of weight, −1.12 |
| `canted-lift` | 1,162.7 | +1.13 [+0.92, +1.37] → **small worse** | cant cosine loss +1.26 |
| `low-boom` | 1,171.2 | +1.87 [+1.58, +2.33] → **small worse** | mass +1.75 |
| `swap-pusher` | 1,102.3 | −4.12 [−5.07, −2.93] → **better** | mass −2.57 (−0.145 kg); download −1.48 |
| `tailboom-bars` | 1,141.0 | −0.76 [−1.29, −0.09] → tie | download −0.86 |
| `collective-shaft` | 1,261.1 | +9.70 [+8.07, +14.08] → **worse** | mass +4.27; cant cosine +3.38; shaft download +2.17 |

**Download** is the downward push of the rotor wash on the booms and body underneath. It is 2.24 % of the weight for `ref`.

**The `short-pods` decomposition** (trim-only designs, F1):

| design | prop | station | hover Δ vs ref |
|---|---|---|---|
| the 18x11 prop alone | 18x11 | x 0.70 m | −4.85 % |
| the aft shift alone | 16x10 | x 0.59 m | +0.21 % (it also fails the SKY3-008 balance: worst-corner balanced T/W 1.267 < 1.3) |
| the shift with the 18x11 | 18x11 | x 0.59 m | −0.44 % (`short-pods` against the prop alone) |

So the placement itself is credited only with a tie. The aft shift is needed only to keep the moment balance with the bigger prop.

- **`underslung-lift` is "small better" by 0.02 pt** over the 1 % floor, and its interval crosses the floor, so the class is fragile. Its download model is a segment-wise momentum-wake estimate, and a 0.8 pt effect is inside that model's form error.

![Why hover power changes: decomposition per variant](placement-study/figures/performance-hover-mechanism.svg)

*Figure 4.2: hover power change per variant, split into mass, download, cant or tilt cosine, disc area, thrust split and rotor figure of merit, in % of the reference's hover power.*

### 4.3 Cruise and speed sweep (G5)

*Decided by:* cruise Wh/km at the design speed of 17 m/s (primary metric 3); best-range and best-endurance speeds are secondary. Swirl-on and pusher-wake results are reported as sensitivities, never as primary verdicts (sections 4.11 and 4.12).

| design | cruise, Wh/km | Δ % [90 % interval] → verdict | best-range speed, m/s (Wh/km) | main cause (pt of the reference's cruise power) |
|---|---:|---|---|---|
| `ref` | 3.635 | — | 15.1 (3.53) | — |
| `wingtip-tilt` | 3.741 | +2.92 [+0.05, +9.51] → **small worse** | 15.3 (3.65) | wing lift-dependent drag +2.84; pod beams +1.17; propulsion −0.70 |
| `wide-booms` | 3.639 | +0.11 [−0.02, +0.20] → tie | 15.1 (3.54) | — |
| `long-front-arm` | 3.646 | +0.29 [+0.16, +0.41] → tie | 15.1 (3.54) | — |
| `short-pods` | 3.688 | +1.45 [−5.34, +7.98] → tie | 14.7 (3.53) | the 18x11 prop is less efficient at cruise loading (η 0.688 against 0.712): +1.90 |
| `underslung-lift` | 3.636 | +0.03 [+0.02, +0.06] → tie | 15.0 (3.52) | — |
| `canted-lift` | 3.635 | −0.00 [+0.00, +0.00] → tie | 15.1 (3.53) | — (lift rotors stopped in cruise) |
| `low-boom` | 3.697 | +1.69 [+1.03, +3.44] → **small worse** | 15.0 (3.59) | saddle and gear drag +1.41; wing lift-dependent drag +0.62 |
| `swap-pusher` | 3.569 | −1.83 [−1.55, +2.72] → tie | 14.9 (3.45) | no tractor slipstream on the wing (profile −0.98) and booms (−0.93); less mass (induced −0.92); tail +0.53; propulsion +0.45 |
| `tailboom-bars` | 3.639 | +0.10 [+0.01, +0.26] → tie | 15.1 (3.53) | — |
| `collective-shaft` | 3.792 | +4.30 [+2.96, +7.60] → **worse** | 15.0 (3.68) | shaft fairing +3.95; mass-driven induced drag +0.98 |

*Cruise Wh/km is flown in G5 at 17 m/s on seeds 0, 5 and 9. The best-range speeds come from the trim power curve, limited to at least 1.25 × the stall speed. They lie below the autopilot's airspeed floor of about 15.2–15.7 m/s.*

- **The flown speed sweep (15, 17, 20 and 22 m/s) passes in every cell.** All four secondary pass rows tie for every variant.
- **Flown and trimmed cruise power agree within 0.5–0.8 %** at every speed.
- **`short-pods`' wide interval** comes from the uncertainty of the 18x11 prop's blade shape. That uncertainty is drawn per prop type (D3 item 1).

![Cruise power curves of every variant against the reference](placement-study/figures/g5-power-curves.svg)

*Figure 4.3: cruise power against airspeed (G5) for every variant and the reference.*

![Why cruise power changes: decomposition per variant](placement-study/figures/performance-cruise-mechanism.svg)

*Figure 4.4: cruise power change per variant, split into drag items and the propulsion chain, in % of the reference's cruise power.*

### 4.4 Transitions in wind: the G8 envelope

*Decided by:* the G8 wind-envelope limit (primary metric 5; envelope rule) and, as secondary rows, back-transition altitude loss and touchdown speed (continuous rule).

The G8 envelope is the highest wind in which the transition-test mission (take-off, hover, front transition, cruise, back transition, landing) succeeds in at least 2 of 3 seeds from **every** wind direction. The grid runs 0, 3, 5, 6.5, 8, 10 and 12 m/s.

| design | G8 envelope, m/s | verdict | calm back transition: time, s · altitude loss, m |
|---|---:|---|---|
| `ref` | 8 | — | 7.60 · 0.319 |
| `wide-booms`, `long-front-arm`, `collective-shaft` | 10 | tie (one grid step) | ties |
| `swap-pusher` | 10 | tie (one grid step) | time tie · **0.586, worse** |
| `wingtip-tilt`, `short-pods`, `underslung-lift`, `canted-lift`, `low-boom`, `tailboom-bars` | 8 | tie | ties (for example `low-boom` 6.81 s · 0.303 m, `short-pods` 7.58 s · 0.335 m) |

- **No envelope difference is decided.** A one-step difference counts only if the pooled pass counts at the first failing wind have disjoint 95 % Wilson intervals, and none do. The per-wind pass-rate rows (0–12 m/s) all tie as well.
- **The one decided secondary difference of the study** is `swap-pusher`'s calm back-transition altitude loss: 0.586 m against 0.319 m (84 % more; the rule's relative difference, (worse − better)/worse, is 46 %, above its 25 % threshold, and the seed spreads [0.477, 0.726] and [0.224, 0.475] m are disjoint).
  - *Mechanism:* its tilting pair is at the rear, and braking with rear back-tilt pitches the aircraft and costs height.
  - *Evidence:* the 0° clip sensitivity removes 0.27 m of it at +0.68 s of back-transition time (section 8.5).
  - *Scale:* both values are far inside the 3 m limit.
- **Every 6.5 m/s continuous row is not established for every variant.** These rows are the worst transition altitude loss, the worst touchdown speed, and the back-transition altitude loss and time. In these cells the reference itself has runs flagged at the vortex-ring edge of the rotor model, so counting them as failures changes every comparison. The model cannot decide them.
- **`low-boom`'s extra back-tilt is used in flight but changes no flown row.** Its minimum flown tilt is −28°, with 0 strike exposure. Its calm back transition is 10 % shorter (6.81 s against 7.60 s, disjoint spreads), which is below the 25 % the rule needs.

![Wind envelope roses for the transition mission](placement-study/figures/g8-envelope-roses.svg)

*Figure 4.5: G8 pass fraction by wind speed and direction for every design.*

### 4.5 Hover hold in wind and gusts (G9)

*Decided by:* the G9 hover-hold limiting wind for a 2 m hold (primary metric 6, SKY3-009b; envelope rule).

The hold limit is the highest mean wind, with a 3.5 m/s discrete gust on top, at which the controller keeps the aircraft within 2 m in at least two thirds of the seeds from every direction. G9 flies seeds 0 and 5, so both seeds must hold.

| design | G9 hold limit, m/s | verdict |
|---|---:|---|
| `ref` | 6.5 | — |
| `wingtip-tilt`, `canted-lift`, `swap-pusher` | 8 | tie (one grid step) |
| every other variant | 6.5 | tie |

- **No hold difference is decided.** The three hold-error rows (6.5 m/s with a 3.5 m/s gust, 10 m/s with a 3.5 m/s gust, and 6.5 m/s with a 6 m/s gust) also tie for every variant.
- **`wingtip-tilt`'s hover yaw authority** (2.83 against 1.12, a factor of 2.52, from thrust vectoring on a 1.25 m arm) shows here only as a one-step tie.
- **`swap-pusher` holds position by pitching the whole aircraft.** It has 18 load-flagged G9 runs (|n| > 2.5 g) against 4 for the reference.
  - In head winds of 10–12 m/s (seed 0) its rear tilt pair sits on its −10° stop, against −15° for the reference, so the controller takes the rest in body pitch.
  - Pitch reaches 28–32° (reference 20–30°), and the peak load factor 2.76–3.43 g (reference 1.77–2.16 g).
  - This mechanism is inferred from run-level peaks and attitude extremes. The runs keep no per-phase load log.

![Hover hold in wind with a 3.5 m/s gust](placement-study/figures/g9-hold.svg)

*Figure 4.6: G9 controller hold error against mean wind, 3.5 m/s gust, for every design; the 2 m limit is marked.*

### 4.6 Motor failures (G12)

*Decided by:* G12 safe-landing rates, separately for hover and cruise (primary metric 7; Wilson rule), read together with the static one-motor-out trim from P0.

Each G12 run fails one motor completely, or degrades one blade set to 50 %, in hover, front transition, cruise or back transition. Every rotor is failed in turn, in two environments and on seeds 0 and 5. The controller is not told (no fault detection), so these rates measure inherent tolerance.

| design | complete failure in hover, safe | in cruise, safe | all four phases pooled, safe | verdict |
|---|---:|---:|---:|---|
| `ref` | 1/16 | 5/16 | 15/64 | — |
| `wingtip-tilt` | 0/16 | 6/16 | 19/64 | primary rows tie; front motor out in cruise 0/8 against 5/8 (tie) |
| `wide-booms` | 0/16 | 6/16 | 14/64 | tie |
| `long-front-arm` | 6/16 | 2/12 | 13/56 | tie |
| `short-pods` | 0/16 | 0/16 | 1/64 | primary rows tie; pooled **not established** |
| `underslung-lift` | 1/16 | 5/16 | 13/64 | tie |
| `canted-lift` | 0/16 | 0/16 | 0/64 | primary rows tie; pooled **not established** |
| `low-boom` | 2/16 | 7/16 | 18/64 | tie |
| `swap-pusher` | 0/16 | 2/16 | 3/64 | primary rows tie; pooled **not established** |
| `tailboom-bars` | 2/16 | 3/16 | 16/64 | tie |
| `collective-shaft` | 0/16 | 0/16 | 0/64 | primary rows tie; pooled **not established** |

*Pooled: the four complete-failure phases, 16 runs each (56 for `long-front-arm`). All per-phase rows and the 50 %-degrade rows tie for every variant.*

**What the reference survives.** All 15 of its saves follow the failure of a **tilt** rotor: 1 in hover, 4 in the front transition, 5 in cruise and 5 in the back transition. Every other design except `wingtip-tilt` also survives only tilt-rotor failures. `wingtip-tilt` is the mirror image: all 19 of its saves follow a lift-rotor failure (6 in the front transition, 6 in cruise, 7 in the back transition), and it survives none of its 32 tilt-rotor failures. A complete motor failure is survived only where the three remaining rotors can still trim.

**Why four designs lose most of those saves.** The pooled rate separates `short-pods`, `canted-lift`, `swap-pusher` and `collective-shaft` from `ref`: their Wilson intervals are disjoint. The verdict flips when the vortex-ring-flagged runs count as failures, so it is not established. The recovery is a three-rotor descent in which the remaining tilt rotor vectors its thrust against the unbalanced motor torque, and it is limited by that rotor's back-tilt stop.

- **`swap-pusher`:** its stop is −10°, which gives 0.67 of the reference's yaw vector (sin 10° / sin 15°).
- **`short-pods`:** the remaining front rotor must carry 46.0 % of the weight (against 42.0 %) at 10 % more torque per unit thrust.
- **`collective-shaft`:** its pods cannot tilt differentially at all.

This mechanism is inferred from end-of-run servo extremes, not traced (performance.md §7–§8).

**Static one-motor-out check (P0).**

- **`wingtip-tilt`** has no feasible trim to continue on the wing after a front motor fails in cruise. The P0 verdict is "convert": it must go back to hover. Its flown cruise front-motor-out survival is 0/8 against 5/8, a tie at this sample size.
- **`long-front-arm`'s cruise row** has 12 runs, because in 4 runs (6.5 m/s crosswind at 90°, seed 5) wing-borne flight aborted on roll error and the aircraft landed before the fault fired. A fault that never fires measures nothing, so those runs are left out.

![Motor failure: safe-landing rate per phase](placement-study/figures/g12-survival.svg)

*Figure 4.7: G12 safe-landing rate per failure phase with 95 % Wilson intervals.*

### 4.7 Servo faults (G14)

*Decided by:* the G14 safe rate (primary metric 8; Wilson rule). For `collective-shaft`, tilt-jam survival is shown per jam and rate-weighted (number of tilt servos × (1 − survival)); a "better" needs both rows to agree.

G14 has 45 runs per design, flown without telling the controller:

- jams (+5° offset), slow-downs (25 % rate) and floats of the left aileron, the elevator and the rudder in cruise;
- tilt-servo jams in hover, front transition, cruise and back transition;
- tilt slow-downs in both transitions.

| design | G14 safe, all cases | verdict | tilt-jam runs safe | note |
|---|---:|---|---:|---|
| `ref` | 44/45 | — | 12/12 | — |
| `wingtip-tilt` | 38/45 | tie | 6/12 (**not established**) | a jammed tip pod leaves a thrust-vector asymmetry on a 1.25 m arm, which the lift rotors (0.41 m) must counter: a lever ratio of 3.05 |
| `wide-booms` | 41/45 | tie | 12/12 | — |
| `long-front-arm` | 42/45 | tie | 12/12 | — |
| `short-pods` | 45/45 | tie | 12/12 | — |
| `underslung-lift` | 44/45 | tie | 12/12 | — |
| `canted-lift` | 44/45 | tie | 11/12 | — |
| `low-boom` | 45/45 | tie | 12/12 | — |
| `swap-pusher` | 34/45 | **not established** | 8/12 | 9 of its 11 failures are load exceedances of 2.5–2.9 g that end in a safe landing, 7 of them on seed 5 (every G14 run flies the 6.5 m/s 90° crosswind) |
| `tailboom-bars` | 44/45 | tie | 12/12 | — |
| `collective-shaft` | 37/45 | tie | 6/12 (**not established**) | one shared servo: a cruise or back-transition jam freezes both pods (common mode) |

- **`swap-pusher`'s G14 row is not established.** The Wilson intervals (61–86 % against 88–100 %) are disjoint, but counting the vortex-ring-flagged runs as failures closes the gap. Its failures are almost all load-limit violations (|n| > 2.5 g), probably from the same tilt-stop-and-pitch mechanism as in G9 (inferred, section 4.5).
- **`collective-shaft` is also read rate-weighted** (PLAN §4.3), because it has one tilt servo instead of two. The tilt-loss exposure, the number of tilt servos × (1 − survival), is 0.50 against 0.00, and the transition-phase jams survive 3/6 against 6/6. Both rows tie at this sample size, so CS-4 is confirmed only because 6 runs cannot resolve 3/6 against 6/6.
- **The surface-fault and tilt-slow rows tie for every variant.** Every design keeps the reference's ailerons, elevator and rudder.

![Servo faults: safe-landing rate per fault family](placement-study/figures/g14-survival.svg)

*Figure 4.8: G14 safe-landing rate per fault family with 95 % Wilson intervals.*

### 4.8 Hot, cold and high (G7)

*Decided by:* secondary rows: static and moment-balanced T/W, endurance and pack temperature at the temperature and altitude corners.

**The flown corners decide nothing.** The transition test is flown at −10 °C, 40 °C, 15 °C / 2000 m, 40 °C / 2000 m and 40 °C / 3000 m, on seeds 0 and 5. All five pass-rate rows tie for every variant. The trim values at the two hardest corners show where the margins are:

| design | −10 °C, sea level (pack cold-soaked): endurance, min · T/W | 40 °C, 3000 m: T/W · peak pack temperature, °C |
|---|---|---|
| `ref` | 45.5 · 1.48 | 1.57 · 43.7 |
| `wingtip-tilt` | **37.3** · 1.41 | 1.49 · 44.2 |
| `wide-booms` | **44.8** · 1.47 | 1.56 · 43.7 |
| `long-front-arm` | **44.9** · 1.47 | 1.56 · 43.7 |
| `short-pods` | 50.1 · 1.53 | 1.78 · 43.4 |
| `underslung-lift` | 46.6 · 1.48 | 1.57 · 43.6 |
| `canted-lift` | **44.3** · 1.48 | 1.57 · 43.7 |
| `low-boom` | **42.8** · 1.46 | 1.55 · 43.8 |
| `swap-pusher` | 50.8 · 1.51 | 1.60 · 43.4 |
| `tailboom-bars` | 46.3 · 1.48 | 1.57 · 43.6 |
| `collective-shaft` | **34.7** · 1.44 | 1.53 · 44.3 |

*Bold: below the 45 min of SKY3-001 at that corner. Every T/W in the table is below the 1.8 of SKY3-009a, the reference's included. Source: [placement-study/campaign/tables.md](placement-study/campaign/tables.md) (G7 trim detail).*

- **The reference's cold endurance has only 0.5 min of margin.** Its 45.5 min is 1.1 % above the 45 min requirement. Six variants fall below it, even `wide-booms`, whose endurance at 15 °C ties (−0.29 %). `swap-pusher` (50.8 min) and `short-pods` (50.1 min) gain about 5 min.
- **No design reaches T/W 1.8 at the two corners in the table.** `short-pods` comes closest at 40 °C / 3000 m (1.78), thanks to its larger props. At 40 °C / 2000 m and 25 °C / 2000 m it reaches 1.93 and 1.84, the only design above 1.8 at 2000 m.
- **These corner values are information only.** Requirement verdicts use the design-point statuses (D4 item 6).
- **`long-front-arm`'s moment-balanced T/W at 40 °C / 3000 m is +7.2 %** (LA-4), a value-only row.

![Hot, cold and high: endurance, T/W and flown corners](placement-study/figures/g7-hot-cold.svg)

*Figure 4.9: G7 endurance and T/W at the temperature and altitude corners, with the flown corner passes.*

### 4.9 Mission plans (G6)

*Decided by:* secondary rows: the mission-plan feasibility table (reference, delivery, survey, hover-heavy, maximum range at 15 °C and −10 °C) and the composed-against-flown check.

Each mission plan is composed from flown basis segments of each design: take-off, hover, transitions and landing from flown calm missions, plus trimmed cruise or loiter power at the plan speed. Feasibility is checked with a 20 % reserve.

- **At 15 °C, every plan is feasible for every design.** The plans are reference, short hop, delivery, inspection, survey, dash, go-around, maximum range and hover-only. The maximum-range and hover-only plans are sized to the pack, so they leave about 0–1 % margin.
- **At −10 °C with a cold-soaked pack:**
  - maximum range and hover-only fail for every design, the reference included;
  - the survey plan fails for `collective-shaft` only (margin −0 %, against +11 % for `ref`);
  - the reference plan stays feasible for every design.
- **Composed against flown.** Every composed plan matches its full flown plan within 2 %. The reference's nine plans fall between −0.62 % and +1.16 %, and every variant's reference plan between −0.08 % and −0.14 %.
- **Where the energy order flips** (G6 crossovers; linear in the added quantity):
  - `short-pods` uses less energy than `ref` on the reference plan once more than 1.42 min of hover is added, or more than 20.2 extra transition pairs;
  - with the reference VTOL segments, `short-pods` is cheaper than `ref` only when the cruise after them is shorter than 19.0 km; above that `ref` is cheaper, as on the reference plan itself;
  - `swap-pusher` stays cheaper than `short-pods` up to 12.8 min of extra hover.

The full feasibility table, segment energies and crossovers are in [placement-study/campaign/tables.md](placement-study/campaign/tables.md) (G6).

### 4.10 Turbulence and model mismatch (G10, G11)

*Decided by:* secondary pass-rate rows (Wilson rule) and altitude keeping (continuous rule).

- **G10 turbulence** (none, light, moderate, severe; seeds 0, 5 and 9): every pass-rate row ties for every variant. The worst-transition altitude-loss rows are **not established** for light, moderate and severe turbulence and for every variant. As in G8 at 6.5 m/s, the reference itself has vortex-ring-flagged runs there, and the model cannot decide them.
  - In one severe-turbulence run, `swap-pusher` reached a load factor of 6.58 g, a run flagged invalid for the model domain (section 5.3).
- **G11 model mismatch and sensors:** the controller flies a model that is wrong by +15 % mass, −8 % thrust, the CG 3 cm forward or aft, or ±20 % inertia, and with ideal, realistic or degraded sensors. All 10 rows tie for every variant. The joint registry draws of the three-design campaign were dropped, because they are defined only on that plan (D2 item 10.3).

### 4.11 Sensitivities (reported, not scored)

Swirl on for the reference and every tractor design; pusher-wake loss on `swap-pusher`; `swap-pusher` at 0° against −10° back-tilt; the cant, decomposition and station trims.

None of these rows is scored. Section 8.5 covers the `ref-asbuilt` link and the `swap-pusher` 0° clip. Section 1.5 covers the gear drag, and section 4.12 the swirl.

**Pusher-wake loss on `swap-pusher`.** A real pusher prop works in the wake of the wing, booms and stopped front rotors and loses efficiency, which the base model leaves out.

| installed pusher-wake loss | cruise power, W (trim) | Δ to `ref` |
|---|---:|---:|
| 0 % (base model) | 218.1 | −1.83 % |
| 3 % | 223.2 | +0.47 % |
| 6 % | 228.7 | +2.93 % |

Flown at 6 %, the G5 cruise power is 5.10 % above the same design flown without the loss (12 paired cells), and the G6 reference plan uses 2.23 % more energy than `ref`. **A 3 % loss is enough to remove the whole cruise saving.** The loss input acts on cruise propeller efficiency only, so the hover result does not change.

**Trim-only sensitivity designs** (performance.md §5.5):

| design | question | result (Δ against `ref` unless stated) |
|---|---|---|
| `short-pods-16x10` | the aft shift alone | hover +0.21 %, cruise −0.28 %; fails the SKY3-008 balance (worst-corner balanced T/W 1.267 < 1.3) |
| `prop-18x11-x070` | the 18x11 prop alone | hover −4.85 %, cruise +1.82 % |
| `canted-lift-5`, `-8`, `-12` | the cant trend | hover +0.27 / +0.71 / +1.66 %; hover yaw fraction 0.977 / 1.072 / 1.180 (10°: 1.129; `ref` 1.122) |
| `outer-wing-tilt` | pods inboard of the tip | hover +6.34 %, cruise +2.67 % (close to `wingtip-tilt`) |
| `wide-booms-cs110` | boom at the panel joint | mission +0.45 % against `wide-booms`; rubric 46.5; 4 transport layers, 506 mm (limit 515 mm); governing MoS −0.31 |
| `swap-pusher-b` | the rejected swap stations | hover −2.77 %, cruise −1.48 %, mission −1.69 % (smaller gains than `swap-pusher`) |

The hover yaw fraction is the available hover yaw moment divided by the moment required. The `wingtip-tilt-fin` sensitivity, a larger fin for the cruise motor-out yaw, was not built, so what it would cost to fix that shortfall is unknown (D2 item 10.4).

![Paired uncertainty: energy and power of every variant](placement-study/figures/uncertainty-deltas.svg)

*Figure 4.10: the paired 90 % intervals of every energy and power difference from the uncertainty study (512 draws). The secondary metrics (cold endurance, T/W, balanced T/W, mass) are in [uncertainty-deltas-secondary.svg](placement-study/figures/uncertainty-deltas-secondary.svg).*

### 4.12 The E10 swirl defect: found by the study, fixed in the simulator

**What it was.** Extension E10 adds the swirl of a propeller slipstream to the surfaces behind it, as an optional model-form sensitivity (`aero.slipstreamSwirl`, off in every primary run).

- *The definition (PLAN §3.1):* the swirl is scaled by the free-stream speed U = V + 2v_i, where v_i is the rotor's induced velocity.
- *The defect:* the code (`swirlCoef` in `src/physics/rotor.js`) divided by the axial inflow through the disc instead. For a lift rotor spinning up edgewise in the back transition, that inflow is close to zero, so the swirl velocity diverged. In a reproduced reference run it reached 5,595 m/s at the rotor and 1,535 m/s at the fin.
- *The fix:* the code now implements the definition as written. It is identical to the old expression for axial, non-descending inflow, and it has a regression test (`tests/swirl-transition.test.js`).

**What it affected.**

- **Only the 32 flown swirl-on runs of sensitivity group S.** As first flown, only 8 of them passed. Peaks reached 3,947 g at the physics step, attitudes 109° and tilt-hinge moments 3,679 N·m.
- **Through those runs, the pre-registered hinge-servo basis** (all flown runs, group S included). For eight designs it briefly read 16–2,088 N·m per pod (265 N·m on the shared servo of `collective-shaft`), and for `underslung-lift` 2.55 and 2.74 N·m; this is superseded (section 5.2).
- **No primary run.** Every changed line of code runs only with swirl on.
- **The browser app, when the user switched swirl on.** Before the fix, the transition test with swirl on crashed with 178.5 g at the physics step. The rebuilt single-file app now flies it normally: 1.36 g and at most 19.5° attitude with the Reference, and 1.45 g and at most 19.7° with `short-pods` and its folding 18x11 props.

**How it was handled (PLAN D5 item 1, post-hoc).** The fix changes the code-version tag, so no cached run could be reused automatically. Instead of re-flying 5,849 runs (about 6 h), the study did three things:

1. It proved that the fix cannot reach a swirl-off run.
2. It re-flew 60 swirl-off cells with the fixed code (43 flown and 17 trims). All 60 were bit-identical to the campaign records, with 0 differences in 13,295 metric values.
3. It carried the 5,806 swirl-off records over to the new tag with their provenance, and flew only the 43 swirl-on cells (32 flown and 11 trims) again. D5 item 1 had said 12 trims; D6 item 2 corrects this to 11. The twelfth trim of the swirl pair is the swirl-off `outer-wing-tilt` baseline, which the fix cannot reach, so it was carried.

All 32 re-flown runs pass with a safe landing (peak 1.72 g, attitude at most 19.9°). Every primary, secondary and hypothesis outcome, every member margin, stiffness ordering and structural flag, and every rubric score is identical to the version before the fix. Only the swirl rows changed (the swirl sensitivity, and WT-1's flown swirl check, which now exists) and the tilt-servo hinge basis: its deciding 99.9th percentile is now 1.76–3.89 N·m per pod, and a bigger servo is needed for 9 instead of 11 of the 11 designs against the hinge-referred torque and for 7 instead of 10 against the rated torque (section 5.2; [placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md) §9–§10).

**A second bound, added after a review of the fix (PLAN D6 item 1, post-hoc).** An adversarial review of the fix tested the swirl on 300,800 rotor states: the three rotor types of the study, rotor speeds of 0.5–800 rad/s, airspeeds of 0–36 m/s, every inflow angle, and heights down to 0.3 rotor radii above the ground.

- *What it found:* with the D5 fix the swirl stayed below the free-stream speed U in every state but one corner. That corner is a folding tilt prop (16x10 or 18x11) turning slower than its fold speed, at 8–16 rad/s, in almost still air (about 0.01 m/s). There the swirl reached 3.43 × U, which is still at most 0.37 m/s.
- *Why:* below its fold speed the model blends an unfolded and a folded rotor. It scaled the unfolded torque and the induced velocity by the same factor. The swirl therefore kept the torque-to-inflow ratio of the unfolded rotor while the slipstream it is measured against shrank, so the swirl grew relative to that slipstream as the blades folded.
- *The fix:* for a folding prop, the swirl is now that of the unfolded rotor, weighted by how far the blades are unfolded; folded blades add no swirl. The worst ratio over the whole sweep is then 0.937 × U. A new regression test (`tests/swirl-fold.test.js`) fails without the fix and passes with it.
- *Why it changed no flown result:* the folding blades never folded while the swirl was on in any flown cell. In flight the worst ratio was 0.19 × U and the largest swirl 4.18 m/s, far from the corner. As with D5, every new line of code runs only with swirl on. The swirl-off records were therefore carried a second time, directly from the tag they were flown under, and the 43 swirl-on cells were flown again. All 43 came back identical to the D5 re-fly in every metric (9,832 values), so no row of the study changed.
- *Code tags:* the campaign was flown under `placement-1-9808d15b1863-10d0fb22`. The D5 fix gave the intermediate tag `placement-1-242c3ad855c7-10d0fb22`, which is now superseded. Every final record carries the final tag `placement-1-0ae9802759b9-10d0fb22` (swirl-fix.md §13).

**The corrected swirl sensitivity** (swirl on in the reference and every tractor design together; Δ is cruise power against `ref`, swirl off → on):

| design | own swirl effect on trim cruise power | trim Δ, off → on | flown Δ at 15 / 17 / 22 m/s, off → on |
|---|---:|---|---|
| `ref` | −1.83 % | — | — |
| `wingtip-tilt` | −3.79 % | +2.92 → **+0.86 %** | +6.29 → +3.85 · +2.91 → **+0.85** · +1.96 → +0.87 % |
| `outer-wing-tilt` | −1.61 % | +2.67 → +2.90 % | trim only |
| `wide-booms` | −2.09 % | +0.10 → −0.16 % | +0.51 → +0.29 · +0.11 → −0.16 · −0.20 → −0.33 % |
| `short-pods` | −1.39 % | +1.48 → +1.93 % | +0.15 → +0.65 · +1.46 → +1.92 · +3.33 → +3.83 % |
| `collective-shaft` | −1.93 % | +4.31 → +4.20 % | +5.92 → +5.88 · +4.32 → +4.22 · +4.88 → +4.79 % |
| `long-front-arm`, `underslung-lift`, `canted-lift`, `low-boom`, `tailboom-bars` | −1.82 to −1.87 % | shifts of 0.04 pt or less | shifts of 0.04 pt or less |

- **`wingtip-tilt` gains most from swirl,** as its selection argument predicted: its tip pods turn against the tip vortex. With swirl on in both designs, its cruise penalty at the 17 m/s design speed shrinks by 2.06 pt, from +2.91 % to +0.85 % flown. That meets WT-1's "≥ 1.5 pt" aero claim, conditional on the swirl model. The shrink is 2.44 pt at 15 m/s and 1.09 pt at 22 m/s.
- **On the G6 reference plan, its energy penalty falls from +3.37 % to +1.57 %.** The reference uses 185.33 Wh and `wingtip-tilt` 188.23 Wh. Swirl narrows the gap; it does not reverse it.
- **Moving the pods inboard of the tip (`outer-wing-tilt`) loses the benefit:** its Δ grows by 0.23 pt.
- **`short-pods` gains less from swirl than `ref`.** Its larger, slower 18x11 props swirl less, so its Δ grows by 0.45 pt.
- **`swap-pusher` is not in this sensitivity,** because its cruise props are pushers behind the wing.

---

## 5. Structural robustness

**Preliminary sizing, not structural substantiation (audit F27; section 1.6).** Every design gets the same beam and thin-wall checks of its builder geometry, with handbook materials and a factor of safety of 1.5 (PLAN §5). The checks rank the designs; they clear nothing for flight. Source: [placement-study/structures.md](placement-study/structures.md) (and `structures.json`), [placement-study/results/flown-loads.md](placement-study/results/flown-loads.md).

**Load cases used below:**

- **LC1:** hover at maximum static thrust.
- **LC2:** the gust and manoeuvre case, n = 4.63 from the Pratt gust formula at the design dive speed V_D = 45.1 m/s.
- **LC5b:** a 100 N + 50 N hand load at the tilt mount, as in ground handling.
- **LC6:** the tilt-hinge moment.

**Decision rule:** a design is "better" or "worse" only if the ordering of its governing margin against `ref` holds under all 12 one-at-a-time perturbations (±20 % per material class, ±50 % servo and hinge stiffness, ±50 % wing-box torsional stiffness). A flag is "robust" only if it triggers at both ends of every perturbation.

### 5.1 Margins, stiffness and flags per variant

| design | governing member (load case), as built | MoS as built → ordering | members failing as built | tilt-arm first mode, Hz | whirl speed, m/s | flags | cantilevered mass × arm Σ m·L, kg·m | added mass: wing / tubes, kg |
|---|---|---|---:|---:|---:|---|---:|---|
| `ref` | front boom at the clamp (LC5b) | −0.16 | 2 | 22.0 | 84.5 | none | 0.662 | — |
| `wingtip-tilt` | wing shear web at the pod, y 1.25 m (LC5b) | −0.60 → **worse** (robust) | 4 | 21.1 (softer, robust) | **45.6** (worse, robust) | **whirl (robust)**, deflection (robust), tip twist 2.08° (not robust); disc misalignment 2.63° against 1.5° | 2.045 | +0.101 / +0.002 |
| `wide-booms` | wing shear web at the boom, y 0.55 m (LC5b) | −0.37 → **worse** (robust) | 3 | 21.8 | 84.3 | none | 0.679 | +0.004 / 0.000 |
| `long-front-arm` | front boom at the clamp (LC5b) | −0.26 → **worse** (robust) | 3 | **17.5** (softer, robust) | 78.6 (worse, robust) | none | 0.741 | +0.003 / +0.011 |
| `short-pods` | wing spar cap, y 0.45 m (LC2) | −0.06 → better (not robust); tilt arm **better** (robust) | 3 (2 within 2 % of zero) | **29.4** (stiffer, robust) | 77.8 (worse, robust) | none nominally (77.8 m/s against its own 1.5 V_D of 73.0 m/s); whirl under tube stiffness × 0.8 | 0.579 | −0.003 / −0.012 |
| `underslung-lift` | front boom at the clamp (LC5b) | −0.16 → equal | 3 (1 within 2 %) | 22.0 | 84.5 | none | 0.662 | 0 / 0 |
| `canted-lift` | front boom at the clamp (LC5b) | −0.16 → equal | 3 (1 within 2 %) | 22.0 | 84.5 | none | 0.662 | 0 / 0 |
| `low-boom` | front boom at the clamp (LC5b) | −0.20 → **worse** (robust) | 3 (1 within 2 %) | 21.6 | 82.8 (worse, robust) | none nominally; deflection under tube stiffness × 0.8 | 0.674 | 0 / 0 |
| `swap-pusher` | wing spar cap, y 0.00 m (LC2) | −0.07 → better (not robust); tilt arm **better** (robust) | 1 | **38.7** (stiffer, robust) | **90.8** (better, robust) | none nominally; front lift stub at 55.3 Hz, 1.7 % below the lift-rotor speed band (inside it under tube stiffness × 1.2) | 0.577 | −0.002 / −0.070 |
| `tailboom-bars` | front boom at the clamp (LC5b) | −0.16 → equal | 3 | 22.0 | 84.5 | **resonance (robust):** rear bar at 66.2 Hz, on the lift rotor's hover rotation frequency | 0.726 | +0.001 / 0.000 |
| `collective-shaft` | front boom at the clamp (LC5b) | −0.16 → equal | 3 (1 within 2 %) | 19.5 (softer, robust) | **35.2** (worse, robust) | **whirl (robust)**, below V_D 44.6 m/s; shaft wind-up 0.49° against 0.5° (pass, not robust) | 0.750 | 0 / 0 (shaft booked in D2) |

*"As built" is before the uniform re-sizing rule F11. Every failing member is then thickened to MoS ≥ 0 and its mass booked before flight, so a negative margin here is a mass cost, not a flight restriction. Whirl flag: structure-only whirl-flutter speed below 1.5 V_D or below 0.75 × the reference's. Resonance flag: a mode within ±15 % of a rotor's once- or twice-per-revolution frequency between hover and maximum rpm. A frequency or whirl ordering is labelled where it holds under every perturbation and differs from the reference's by at least 2 %. "None nominally" names a flag that appears only under one perturbation. `wide-booms-cs110`, which cuts the wing at the boom, governs at −0.31.*

![Structural margins per placement](placement-study/figures/structures-margins.svg)

*Figure 5.1: governing margin of safety as built per placement, with the perturbation range. Preliminary sizing (audit F27).*

**Per variant, in short:**

- **`wingtip-tilt`: the weakest structure.**
  - Wing-root bending in hover is 2.17 times the reference's (40.4 against 18.6 N·m).
  - The wing twists enough that the elastic disc misalignment alone (2.63°) uses more than the whole 1.5° budget, leaving −1.13° for rigging.
  - The wing torsion makes the pods soft in pitch, so the whirl estimate drops to 45.6 m/s.
  - It needs a real whirl analysis and a ground vibration test before any high-speed flight.
- **`wide-booms` and `long-front-arm`: robustly worse margins.** The wide booms load the wing-panel joint in torsion (3.8 → 70.0 N·m). The long arms are 20 % softer, and their whirl speed is 7 % lower (78.6 m/s).
- **`short-pods` and `swap-pusher`: shorter, stiffer arms.** Their tilt arms order robustly better. Their governing wing margin is better but not robustly.
  - `swap-pusher`'s whirl speed is robustly higher (90.8 against 84.5 m/s). `short-pods`' is robustly lower (77.8 m/s; the 18x11 prop alone lowers it by 16 %, `prop-18x11-x070`), and a 20 % softer tube takes it below its own 1.5 V_D (73.0 m/s).
  - `swap-pusher`'s front lift stub sits just outside the lift-rotor speed band. A 20 % stiffer tube (× 1.2) brings it in, so tap-test it.
- **`low-boom`: robustly worse on the boom.** The 50 mm taller aluminium posts are far stiffer than the boom (14,098 against 986 N·m/rad), so they do not soften the pod. Its whirl speed is robustly 2 % lower (82.8 m/s), and a 20 % softer tube triggers the deflection flag.
- **`tailboom-bars`: margins equal the reference's, plus a new resonance.** The short rear bar resonates with the lift rotor in hover. It must be tap-tested with motor and prop fitted, and detuned if needed.
- **`collective-shaft`: margins equal, but a robust whirl flag, and its shaft wind-up passes only nominally.** A 20 % softer laminate fails the 0.5° limit, and any crank or coupling backlash adds directly. Measure the shaft's torsional stiffness and backlash.
- **`underslung-lift` and `canted-lift`: equal to the reference.** Their changes are at the lift motors, which no governing case reaches.

![Mode placement against rotor 1P / 2P per placement](placement-study/figures/structures-frequencies.svg)

*Figure 5.2: structural modes against the rotors' once- and twice-per-revolution bands per placement.*

**A shared whirl caveat.** The whirl numbers above use structural stiffness only. With the pre-registered tilt-servo holding stiffness (20 N·m/rad) in series, every design falls to 10.1–12.1 m/s, because the servo dominates. That would flag all 11 designs equally, so it is reported once as a shared risk: **measure the tilt-servo holding stiffness on the bench.**

### 5.2 Tilt servos, hinge moments and the required tilt stop (SKY3-003; D4 items 10–11, D5 item 2, D6 item 4)

**The basis.** SKY3-003 asks for a factor of safety of 1.5 on servo torque. The pre-registered load is the 99.9th percentile of the per-run peak hinge moment over **all** flown runs, group S included (PLAN §5.1 LC6, D4 item 11). It is checked against two torques:

- the torque that reaches the hinge through the linkage ("hinge-referred": rated × 0.9, so 3.43 → 3.09 N·m for the fitted servo and 6.86 → 6.17 N·m for the shared servo of `collective-shaft`);
- the bare rated torque.

On the fixed campaign, the information basis without group S gives the same answer for every servo, within 0.01 N·m. So the pre-registered basis decides, as registered (D5 item 2).

| design | worst tilt servo, flown 99.9th percentile, N·m | MoS, hinge-referred / rated | rated torque needed (hinge-referred check), N·m | bigger servo needed? |
|---|---:|---|---:|---|
| `ref` | 2.55 | −0.19 / −0.10 | 4.26 | yes / yes |
| `wingtip-tilt` | 3.89 | −0.47 / −0.41 | 6.48 | yes / yes |
| `wide-booms` | 2.67 | −0.23 / −0.14 | 4.45 | yes / yes |
| `long-front-arm` | 2.45 | −0.16 / −0.07 | 4.08 | yes / yes |
| `short-pods` | 2.53 | −0.19 / −0.10 | 4.22 | yes / yes |
| `underslung-lift` | 2.18 | −0.06 / +0.05 | 3.63 | yes / no |
| `canted-lift` | 1.95 | +0.05 / +0.17 | 3.25 | no / no |
| `low-boom` | 2.04 | +0.01 / +0.12 | 3.40 | no / no |
| `swap-pusher` | 2.20 | −0.07 / +0.04 | 3.67 | yes / no |
| `tailboom-bars` | 2.93 | −0.30 / −0.22 | 4.89 | yes / yes |
| `collective-shaft` (shared servo) | 5.63 | −0.27 / −0.19 | 9.38 | yes / yes |

- **A bigger tilt servo is needed** for 9 of 11 designs against the hinge-referred torque, and for 7 of 11 against the rated torque. About 6.5 N·m rated per pod (9.4 N·m for the shared servo) covers every design.
- **The percentile is set by rare, violent runs.** With about 470 runs per servo, the 99.9th percentile interpolates between the two largest per-run peaks, so 42 runs set it for the 21 tilt servos. They are G12 motor failures (19), G8 strong-wind transitions (9), G9 gust holds (8), G10 turbulence (4) and G14 tilt jams (2), and 25 of the 42 ended in a crash.
- **A basis that leaves out crashed runs is not adopted (PLAN D6 item 4).** It would depart from the registered basis and hide the loads of flights that go wrong. The crash share is reported as a limitation (section 10.5). For information only, on the basis without group S ([placement-study/results/flown-loads.md](placement-study/results/flown-loads.md) §1.2): the 99.9th percentiles are 1.77–3.89 N·m per pod and 5.64 N·m on the shared servo with the crashed runs, and 1.74–2.34 N·m and 2.77 N·m without them.
- **Before the swirl fix, this basis read 16–2,088 N·m per pod** (265 N·m on the shared servo): "11 of 11" against the hinge-referred torque and "10 of 11" against the rated torque. That was an artefact of the defect and is superseded (section 4.12).
- **The rubric does not see the cost of a larger servo.** Its fixed price list counts a tilt servo at €60 whatever its torque.

![Flown tilt-servo hinge moments per placement](placement-study/figures/structures-hinge.svg)

*Figure 5.3: flown tilt-servo hinge moments per placement against the servo torque with a factor of safety of 1.5.*

**A mechanical tilt stop is required on every design.** At the flown servo minimum, the prop disc is still 2.75–4.75° of tilt away from touching the boom:

- 3.75° for `ref` and most variants;
- 2.75° for `short-pods`;
- 3.25° for `swap-pusher`;
- 4.75° for `low-boom`.

With the pre-registered servo holding stiffness of 20 N·m/rad and no stop, a hinge moment of 0.96–1.66 N·m closes that gap. The flown per-run peak hinge moments without group S have a median of 0.95–1.04 N·m and a 99.9th percentile of 1.77–3.89 N·m per pod. Per pod servo, 1–81 % of the runs peak above the closing moment at the pre-registered stiffness, and 79–100 % at half of it; the most are on `short-pods`, which has the smallest angular margin. (The shared servo of `collective-shaft` logs the sum over both pods, 88 % and 100 %, which overstates the moment per pod.) So the moments the servo holds in flight would close the margin on every design. The fix is a machined stop at the flown servo minimum on every tilt unit, plus a bench measurement of the holding stiffness and backlash (structures.md §0.2). The flown tilt angle never went past the clip in any run, but that is no evidence of safety: the simulated servo clamps its angle even when it is back-driven.

### 5.3 Flown loads against the load cases

- **Load factor.** Across all flown runs that did not crash (with or without group S), the peak airborne load factor stays at 0.74–0.89 of the LC2 design load for every design except `swap-pusher`. `swap-pusher` reached 6.58 g once, 1.40 × LC2, in a severe-turbulence G10 run that the rotor model flagged as outside its domain. That is below the 7.03 g ultimate load, but just above the as-built wing-root allowable (6.57 g). Re-sizing from flown peaks is not part of the plan (D5 item 5).
- **Hard landings.** 33 flown touchdowns without a crash were faster than the 1.5 m/s design sink rate: 17 without any fault, in strong wind, gusts or severe turbulence, and 16 after a motor failure. The fastest was 4.24 m/s (`underslung-lift`). `short-pods` had the most (9, 8 of them after a motor failure); `wingtip-tilt` had none. They re-size nothing. The built aircraft needs a **hard-landing inspection rule** (D5 item 5): after any touchdown above 1.5 m/s, inspect the boom clamps, gear-leg attachments, wing root and tilt-unit fittings.

**What must be measured first** is listed per design in [placement-study/structures.md](placement-study/structures.md) §0.3. Common items: the front-boom clamp proof test with the re-sized 1.5 mm wall, the tilt stop and the servo holding stiffness, and a wing static test. Design-specific items include `wingtip-tilt`'s wing torsional stiffness and whirl analysis, `tailboom-bars`' rear-bar tap test, `collective-shaft`'s shaft torsion and backlash, and `swap-pusher`'s rear gear-leg station.

---

## 6. Manufacturability

**How it is scored (PLAN §5.6).**

- *Criteria:* there are 11, each scored 0–10 with the reference at 5, by linear anchors fixed before any flight. They are: unique parts, identical / mirrored modules, joints, tilt mechanisms, wiring length, precision interfaces, field assembly time, transport, crash and prop-strike exposure, field repairability, and cost.
- *Weights:* they sum to 100, so the reference scores 50.
- *Verdict:* a variant is "better" or "worse" only if it differs by at least 5 points **and** the sign survives all 22 one-at-a-time weight perturbations (each weight × 1.5 and × 0.5).
- *Proxies:* every proxy is a geometry or parts-list count, generated by the same rule for every design. No flown data enter the rubric.

Source: [placement-study/manufacturability.md](placement-study/manufacturability.md).

| design | score | Δ (range over the 22 perturbations) | verdict | criteria that move most (score − 5) |
|---|---:|---|---|---|
| `ref` | 50.0 | — | — | — |
| `wingtip-tilt` | 32.3 | −17.7 (−19.5 … −15.7) | **worse** | crash / prop-strike exposure −5.0; wiring −5.0; precision interfaces −4.0; cost −1.9 |
| `wide-booms` | 41.8 | −8.2 (−9.2 … −7.1) | **worse** | field assembly time −3.0; wiring −2.8; precision interfaces −2.0 |
| `long-front-arm` | 48.3 | −1.7 (−2.0 … −1.4) | tie | wiring −1.3; crash exposure −0.6 |
| `short-pods` | 51.6 | +1.6 (+1.3 … +1.9) | tie | wiring +1.2; crash exposure +0.5 |
| `underslung-lift` | 48.1 | −1.9 (−2.7 … −1.0) | tie | crash exposure −1.6 (ground clearance 150 mm) |
| `canted-lift` | 46.9 | −3.1 (−3.7 … −2.4) | tie | precision interfaces −2.0; unique parts −0.8 |
| `low-boom` | 46.6 | −3.4 (−4.1 … −2.8) | tie | cost −1.2; joints −1.0; transport −1.0; crash exposure +0.7 |
| `swap-pusher` | 51.2 | +1.2 (−0.1 … +2.4) | tie (sign not robust) | wiring +4.3; crash exposure −1.3; cost +0.7 |
| `tailboom-bars` | 50.9 | +0.9 (0.0 … +1.8) | tie | wiring +3.1; crash exposure −0.5 |
| `collective-shaft` | 38.3 | −11.7 (−13.2 … −10.1) | **worse** | precision interfaces −5.0; unique parts −3.8; crash exposure −2.3; wiring +3.2 |

![Manufacturability rubric per placement](placement-study/figures/manufacturing-rubric.svg)

*Figure 6.1: rubric score Δ against the reference, with the range over the 22 weight perturbations; the ±5-point threshold is marked.*

**What is behind the numbers** (manufacturability.md §3–§5):

- **`wingtip-tilt` (worse).**
  - The pod beams are bonded into the foam-core outer panels through machined sockets. Each bonded insert needs a proof test.
  - The two tilt axes sit 2.50 m apart on separate panels, so their alignment stacks through two panel joints.
  - Wiring grows by 3.4 m and crosses the panel joints.
  - It needs 4 transport layers (426 mm).
  - In a wing-down landing the prop strikes first. A strike on a pod beam means a new outer panel.
- **`wide-booms` (worse).** The booms sit 150 mm outboard of the panel joint, so the boom loads cross that joint. It becomes a loaded precision interface. There are 16 connector pairs instead of 10, assembly takes 780 s instead of 690 s, and the 1.10 m tail needs a third transport layer.
- **`long-front-arm` (tie).** The same parts with 100 mm longer front booms. It has a longer harness and more mass on cantilevers.
- **`short-pods` (tie).** The same part count with 110 mm shorter front booms and a shorter harness. Only the strike-free back-tilt (14°) and the smallest margin to contact count against it.
- **`underslung-lift` (tie).** The same part list. The props are the first thing to touch grass or stones, and the aircraft cannot stand on rough ground with props fitted.
- **`canted-lift` (tie).** Two mirrored cant wedges. Each carries full motor thrust and is a ±0.5° interface, so it should be machined, not 3-D printed.
- **`low-boom` (tie).** Two machined saddles, taller tilt posts, 4 more joints and a third transport layer. In exchange it gets the largest geometric strike margin.
- **`swap-pusher` (tie, sign not robust).**
  - It has the shortest harness (−2.2 m) and protected tilt mechanisms behind the wing.
  - On the other side: an 11th transport piece, 170 mm ground clearance and only 10° of back-tilt.
  - The rear gear-leg station is a build-tolerance item: about 1 mm of clearance per mm of leg position.
- **`tailboom-bars` (tie).** One removable tail module and a shorter harness (−1.5 m). The rear bars need a tap test against the lift-rotor speed.
- **`collective-shaft` (worse).**
  - One servo fewer, but 4 bearing seats that must be line-bored coaxial over 0.81 m.
  - Two cranks, a field coupling with a rigging check at every assembly, 2 fairing halves and 4 cant wedges.
  - The shaft is crash-exposed ahead of the nose, and a bent shaft grounds both pods.
  - Its precision-interface score is 0 and its unique-parts score 1.25 (of 10).

**Three manufacturing items the flown data add for every design** (manufacturability.md §1.1; not scored by the fixed rubric):

1. a larger tilt servo (section 5.2);
2. a machined tilt stop on every tilt axis (one on the shared crank of `collective-shaft`);
3. a hard-landing inspection rule.

**Field assembly against SKY3-015.** With the fixed standard times, the reference needs 690 s (11.5 min) against 7.5 min, and no variant needs less: 6 bolted joints, 6 actuator checks and 10 connector pairs. Quick-release tube joints would save about 150 s on every design and bring the reference to 9.0 min.

![Manufacturability criterion scores per placement](placement-study/figures/manufacturing-criteria.svg)

*Figure 6.2: the 11 criterion scores per placement (reference = 5).*

---

## 7. Hypotheses

Every hypothesis of PLAN §3.4, with its pre-registered statement (screening values in brackets are the plan's, before flights) and the metric and rule that decide it. A hypothesis is **confirmed** when the measured value falls on the stated side and the stated decision rule calls it, **refuted** when it does not, and **inconclusive** when the rule cannot decide (PLAN §4.4). Energy-type rule = the tiers of section 10.3 with the paired 90 % interval; "trim Δ" = a metric without a flown value, decided on its trim value with the interval.

**Result: 42 confirmed, 11 refuted, 3 inconclusive** ([placement-study/results/hypotheses.md](placement-study/results/hypotheses.md)). Each outcome gives the measured value against `ref`. A stated size such as "|Δ| < 1 %" is checked on the measured value as well as on the class (D4 item 8).

| id | pre-registered statement | deciding metric and rule | outcome |
|---|---|---|---|
| WT-1 | Cruise power at 17 m/s in the base model **worse by about 2.6 %** (+2.0 % without the harness); reference-mission energy +3.1 %: "small worse or worse". Aero claim: with swirl on in **both** #1 and ref, the cruise Δ shrinks by **≥ 1.5 pt**, to about a tie (conditional, never primary) | G5 cruise Wh/km and G6 mission energy, energy tiers; S: swirl-on Δ against swirl-off Δ | **confirmed**: Wh/km +2.92 % small worse, mission +3.37 % worse. Aero claim (conditional on E10): the 17 m/s cruise Δ shrinks by 2.06 pt (trim and flown), to +0.85 % |
| WT-2 | Hover power **worse by > 3 %** (+7.4 %) | hover power, trim Δ, energy tiers | **confirmed**: +7.39 % [+5.98, +10.17], worse |
| WT-3 | Hover yaw authority ×2.5 (1.16 → 2.96), rate-limited yaw acceleration +40 %; G9 hold limiting wind **≥ ref** | P0 authority; G9 envelope | **confirmed**: yaw fraction 2.83 against 1.12 (×2.52); G9 8 against 6.5 m/s, tie. Yaw acceleration not computed |
| WT-4 | Roll inertia ×2.7 (0.87 → 2.37 kg·m²); G8 envelope **tie or worse** | G8 envelope | **confirmed**: roll inertia 2.35 against 0.87 kg·m² (×2.70); G8 8 against 8 m/s, tie |
| WT-5 | G12 cruise front-motor-out survival **≤ ref** (full rudder 0.79 of the one-motor-out yaw demand, ref 2.49). Fin-fix cost sensitivity not run (D2 10.4) | G12 cruise rate, Wilson; P0 rudder / motor-out ratio | **confirmed**: cruise front motor-out 0/8 against 5/8, tie; P0 has no continue trim ("convert"). Fin cost untested |
| WT-6 | Hover collective authority 0.77 g with the harness stand-in (0.79 g without), below the 0.8 g floor: **flagged "limited"** | P0 collective authority | **confirmed**: 0.709 g < 0.8 g. The reference is itself at 0.796 g, so the flag does not separate the two |
| WT-7 | Wing-root hover bending about ×2 (21 → 43 N·m), tip twist about 1.8°; whirl estimate (about 42 m/s, structure only) below 1.5 × V_D: **flagged** | E11 LC1 moments, twist ≤ 2°, whirl screen; structures rule | **confirmed**: root bending 40.4 against 18.6 N·m (×2.17), tip twist 2.08°, whirl 45.6 m/s < 1.5 V_D (67.4 m/s), flagged |
| WT-8 | Manufacturability **worse by ≥ 5 points** (about 1.5 m more power wiring, nacelles on transport-critical panels, 4-layer 426 mm stack; no front boom halves and joints 9 → 7 count the other way) | rubric, ≥ 5 points and robust | **confirmed**: 32.3 against 50 (−17.7), worse |
| WB-1 | Hover yaw authority **+34 %** (1.16 → 1.56), roll +11 % | P0 authority | **confirmed**: yaw +34.5 %, roll +11.1 % |
| WB-2 | Static margin **+3.4 pt** (15.3 → 18.7 %), attributed to the higher-aspect-ratio tail (F3 confound) | P0 static margin | **confirmed**: 18.71 against 15.31 % (+3.40 pt) |
| WB-3 | Energy, hover and cruise a **tie** (\|Δ\| < 1 %) | G6, hover, G5; energy tiers | **confirmed**: mission +0.16 %, hover +0.69 %, Wh/km +0.11 %, all tie |
| WB-4 | G9 hold **≥ ref**; G12 cruise motor-out a **tie** (rudder ratio 2.49 → 1.87, still > 1) | G9 envelope; G12 cruise rate; P0 ratio | **confirmed**: G9 6.5 against 6.5 m/s; G12 cruise 6/16 against 5/16; both tie |
| WB-5 | Wing root-joint moment **rises** (boom 150 mm outboard of the joint); transport 3 layers, 440 mm, still passes | E11 joint moment (with `wide-booms-cs110`); transport check | **refuted**: joint bending falls 18 % (33.2 against 40.6 N·m) and its margin rises (+0.70 against +0.39); joint torsion rises (70.0 against 3.8 N·m). Transport part confirmed (3 layers, 440 mm) |
| LA-1 | Moment-balanced T/W **+7.8 %** (1.754 → 1.890); worst corner **+0.11** (1.389 → 1.497) | P0 balanced T/W, trim Δ | **refuted**: +5.88 % [−0.52, +7.33] and worst corner +0.081 (1.461 against 1.380), both tie |
| LA-2 | Energy a **tie** | G6, endurance, G5; energy tiers | **confirmed**: mission +0.31 %, Wh/km +0.29 %, endurance −0.43 %, all tie |
| LA-3 | Hover pitch authority **−7 %** (pitch inertia +15 %) | P0 authority | **confirmed**: pitch −7.3 %; pitch inertia +15.4 % |
| LA-4 | G7 hot/high moment-balanced T/W margin **improves**; G12 hover motor-out two-sided | G7 margins (secondary); G12 hover rate | **confirmed**: 40 °C / 3000 m balanced T/W +7.2 % (value only); G12 hover 6/16 against 1/16, tie |
| LA-5 | Front cantilever bending at the clamp **+16 %**; first bending frequency **−20 %** (about 18.9 → 15 Hz) | E11; structures rule | **confirmed**: clamp bending +16.0 % (19.25 against 16.60 N·m); first mode −20.4 % (17.5 against 22.0 Hz), robust |
| SP-1 | Hover power **better by > 3 %** (−5.0 %), **attributed to the 18x11 prop** (prop alone −5.2 %, shift alone +1.0 %); the placement is credited only with the shift ("tie or small worse") | hover power, trim Δ; decomposition trims | **confirmed**: hover −5.27 % [−8.21, −2.33], better; prop alone −4.85 %, shift with the 16x10 +0.21 % (tie) |
| SP-2 | Cruise +1.4 % (**small worse**); reference mission +0.7 % (**tie**) | G5, G6; energy tiers | **refuted**: Wh/km +1.45 % [−5.34, +7.98] is a tie, not small worse. The mission part (+0.73 %, tie) holds |
| SP-3 | T/W **+7 %** (2.04); balanced worst corner **+0.17** (1.55); cell current 45 A (SKY3-009a warning) | P0 T/W, trim Δ; requirement status | **confirmed** for both rule rows: T/W +8.92 %, worst-corner balanced T/W +7.18 %, both better. The SKY3-009a warning is not reproduced: the 18x11 clears it |
| SP-4 | 10 m/s side-wind hover trim infeasible in screening: G9 side-wind hold **flagged** (two-sided) | G9; P0 side-wind trim | **confirmed** (two-sided): G9 6.5 against 6.5 m/s, tie; the 10 m/s side-wind trim is feasible on this tree |
| SP-5 | 10 mm strike −16° → −14.5° (contact −17.0°); flies −14°; back-transition time and altitude loss a **tie** | continuous rule (back-transition time, altitude loss) | **inconclusive**: calm back-transition time and altitude loss tie (7.58 against 7.60 s; 0.335 against 0.319 m); the 6.5 m/s rows are not established |
| SP-6 | Front cantilever −18 % (0.512 m); first bending frequency **+33 %** (18.9 → 25.2 Hz); bending reserve 2.7 → 3.5; both orderings survive the structures sensitivity: **"better"** | E11; structures rule | **confirmed**: first mode 29.4 against 22.0 Hz (+33.6 %), tilt-arm margin better, both robust |
| SP-7 | Selection claim (M): rubric **tie or better**. The M claim is confirmed if SP-6 is "better" and SP-7 is not "worse"; otherwise refuted | rubric | **confirmed**: 51.6 (+1.6), tie, so not worse. With SP-6, the M claim of #4 is confirmed |
| UL-1 | Hover download 2.19 → 1.43 % of thrust; hover **−1.0 %**, on the 1 % floor: **"tie or small better"**; the P claim is confirmed only on "small better" | hover power, trim Δ (shared E1 coefficient; correlation reported) | **confirmed**: −1.02 % [−1.56, −0.61], small better, by 0.02 pt over the floor (fragile); download 2.24 → 1.45 % of weight |
| UL-2 | Mission energy a **tie** | G6; energy tiers | **confirmed**: −0.08 %, tie |
| UL-3 | Ground clearance 310 → 150 mm (still > 50 mm); crash / rough-field prop-strike rubric item **worse** | rubric criterion 9 | **confirmed**: ground clearance 150 mm; criterion 9 scores 3.40 against 5.00 |
| CL-1 | Hover yaw authority **+11 %** (1.16 → 1.29); rate-limited yaw acceleration **+41 %** (2.25 → 3.17 rad/s²). Read against the clipped reference (D1 item 3: 1.122 → 1.129) | P0 authority | **confirmed on direction only**: yaw fraction 1.129 against 1.122 (+0.62 %, about 18 times smaller than stated); yaw acceleration not computed |
| CL-2 | Hover **+1.1 %** ("small worse" if the interval excludes zero); mission +0.1 % (**tie**) | hover trim Δ; G6; energy tiers | **confirmed**: hover +1.13 % [+0.92, +1.37], small worse; mission +0.16 %, tie |
| CL-3 | G12 hover motor-out survival **≥ ref** (screening flights 4/16 against 2/16, indicative only) | G12 hover rate, Wilson | **confirmed**: 0/16 against 1/16, tie |
| CL-4 | Two mirrored wedge parts; ground clearance 266 mm | rubric part graph; P0 clearance | **confirmed**: two mirrored wedges; ground clearance 266 mm |
| LB-1 | Strike-free **−28°…95°** (10 mm at −30° and 95.5°; contact −32.75° and 103.25°): **13° more** strike-free back-tilt than the clipped reference; 18.75° margin beyond its own servo limit against 3.75° for the as-built reference. Flown strike counts carry no hypothesis (0 by construction) | E4 sweep (P0 placement facts) | **confirmed**: strike-free −28°…95°, 13° more; flown down to −28° with 0 strike exposure |
| LB-2 | Energy **small worse**: hover, cruise and mission each about +1.7 % with the stand-ins (+0.4 % hover without) | hover, G5, G6; energy tiers | **confirmed**: hover +1.87 %, Wh/km +1.69 %, mission +1.76 %, all small worse |
| LB-3 | Cruise-pose prop-to-boom clearance 18 mm (above the 15 mm minimum, tight) | builder clearance | **confirmed**: 17.5 mm |
| LB-4 | 50 mm taller tilt posts: **flagged** for the whirl screen and rotor-frequency proximity; transport 3 layers, 330 mm; ground clearance 260 mm | E11 whirl and modes; transport check | **refuted**: no whirl or rotor-frequency flag (whirl 82.8 m/s; the aluminium post is far stiffer than the boom). Transport (3 layers, 330 mm) and 260 mm clearance confirmed |
| LB-5 | P claim: back-transition time and altitude loss **tie or small better** against the clipped reference (6.7 s against 7.3 s calm in screening); G8 envelope a **tie**; the P claim is confirmed only if LB-5 or G8 calls a difference | continuous rule; G8 envelope | **inconclusive**: calm rows tie (6.81 against 7.60 s, −10 %; 0.303 against 0.319 m); G8 8 against 8 m/s, tie; the 6.5 m/s rows are not established. The P claim of #7 is not shown |
| LB-6 | M claim: rubric criterion 9 **better** (+0.8: back-tilt +1.3, 50 mm less ground clearance −0.5); rubric total a **tie**. The M claim rests on LB-1 together with criterion 9 | rubric criterion 9 and total | **confirmed**: criterion 9 scores 5.71 against 5.00; total 46.6 (−3.4), tie. With LB-1, the M claim of #7 is confirmed |
| SW-1 | Cruise **−1.4 %**, mission **−1.5 %**, endurance +2 %: "small better"; confirmed only if the interval **including the pusher-wake loss** excludes zero | G5, G6, endurance; energy tiers; pusher-wake sensitivity | **refuted**: Wh/km −1.83 %, mission −2.00 %, endurance +3.16 %, all tie (every interval includes 0); a 3 % pusher-wake loss alone turns the cruise saving into +0.47 % |
| SW-2 | Hover **−2.1 %** (download 1.17 %) | hover, trim Δ | **refuted on size**: −4.12 % [−5.07, −2.93] is better, not the stated small better; the direction holds |
| SW-3 | Hover yaw authority **+23 %** (1.43), pitch **+20 %** | P0 authority | **confirmed**: yaw +21.7 %, pitch +14.2 % |
| SW-4 | Static margin **+3.7 pt** (19.0 %; 18.6 % after the F2 fallback, D2) | P0 static margin | **confirmed**: 18.55 against 15.31 % (+3.24 pt) |
| SW-5 | G8 envelope and back-transition altitude loss **two-sided** (no direction predicted) | G8 envelope; continuous rule | **inconclusive** (two-sided): its deciding row, the 6.5 m/s back-transition altitude loss in G8, is not established (model domain; D5 item 3 as clarified by D6 item 3). Findings: G8 10 against 8 m/s, tie; calm back-transition altitude loss 0.586 against 0.319 m, worse |
| SW-6 | Ground clearance 170 mm; front lift stub first mode about 57 Hz within 15 % of the hover rotor frequency (about 67 Hz): **flagged**; tilt mechanisms behind the wing; transport 11 pieces, 344 mm | E11 modes; P0 clearance; transport | **refuted** for the flag: front stub at 55.3 Hz, 1.7 % below the band edge (flagged only with tube stiffness × 1.2). Clearance and transport parts confirmed |
| SW-7 | M claim: rubric **better by ≥ 5 points** (short stiff stubs, protected tilt mechanisms, one tail module; against: +1 transport piece, −10° limit, 170 mm clearance) | rubric | **refuted**: 51.2 (+1.2), tie, and the sign is not robust |
| TB-1 | Energy a **tie** (hover −0.5 %, download 2.19 → 1.60 %) | G6, hover, G5; energy tiers | **confirmed**: hover −0.76 %, mission −0.00 % (D4 item 2 floor exemption), Wh/km +0.10 %, all tie |
| TB-2 | Static margin a **tie** (15.4 %) | P0 static margin | **confirmed**: 15.33 against 15.31 % |
| TB-3 | Manufacturability **better by ≥ 5 points** (one tail module, identical straight rotor bars, tail swappable without touching the rotor booms) | rubric | **refuted**: 50.9 (+0.9), tie |
| TB-4 | Rear rotor stub first mode (about 68 Hz) in the rotor-frequency band: **flagged** | E11 modes | **confirmed**: rear stub at 66.2 Hz, on the lift rotor's hover 1P, robust flag |
| TB-5 | Hover yaw authority **+10 %** (1.28) | P0 authority | **confirmed**: yaw +10.2 % |
| CS-1 | Tilt actuators **2 → 1**; tilt calibrations 2 → 1 | P0 servo count; parts list | **confirmed**: 1 tilt servo against 2 |
| CS-2 | Hover **+5.0 %**, cruise +2.9 %, mission **+3.2 %** ("worse"); with the shaft download (+0.5 to +2.7 % hover) hover **worse** (> 3 %) | hover, G5, G6; energy tiers | **confirmed**: hover +9.70 %, mission +4.91 %, Wh/km +4.30 %, all worse (larger than screened, after the D2 shaft re-size) |
| CS-3 | Hover roll authority **−21 %** (4.42 → 3.49), yaw −4 % | P0 authority | **refuted**: roll +0.3 % (unchanged), yaw +36.8 % (opposite sign); the cants add thrust-vectored yaw |
| CS-4 | G14 tilt-servo jams: transition-phase survival **per jam ≥ ref**; also rate-weighted (N_tilt servos × (1 − survival), N = 1 against 2); shaft, coupling and bearings listed as series failure modes, not rated | G14 tilt-jam rates, Wilson; both rows must agree | **confirmed by the rule only**: transition jams 3/6 against 6/6 and exposure 0.50 against 0.00, both tie; all four jam phases 6/12 against 12/12, not established |
| CS-5 | G9 hold **tie or worse** | G9 envelope | **confirmed**: 6.5 against 6.5 m/s, tie |
| CS-6 | Selection claim (M): rubric **better by ≥ 5 points**; a tie or worse refutes #10's reason for selection | rubric | **refuted**: 38.3 (−11.7), worse. #10's reason for selection fails |

*56 hypotheses: WT 8, WB 5, LA 5, SP 7, UL 3, CL 4, LB 6, SW 7, TB 5, CS 6. Source: PLAN §3.4, with D1 item 3 (CL-1 baseline), D2 item 4 (SW-4), D2 item 10.4 (WT-5), and D5 item 3 with D6 item 3 (SW-5) noted where they change how a hypothesis is read. The outcomes are taken by scripts/placement-performance/hypotheses.mjs from the verdict, structures and rubric files; the independent verdict tool agrees on every rule-decided item.*

**Reading the outcomes.**

- **The refuted items are mostly selection reasons.** Five fall that way: `long-front-arm`'s balance gain (LA-1), `swap-pusher`'s cruise saving (SW-1), and the manufacturing claims of `swap-pusher`, `tailboom-bars` and `collective-shaft` (SW-7, TB-3, CS-6). The other six refuted items are side predictions. Three missed on size or sign (SP-2, SW-2, CS-3), and three were structural predictions that did not hold (WB-5's rising joint bending moment and the flags of LB-4 and SW-6).
- **Two-sided items** (SP-4, LA-4's motor-out part, SW-5) predict no direction. Under the verdict tool's counting rule (PLAN §3.4 and D4 item 8), such an item is confirmed by any decided class when every deciding row is decided, and inconclusive when a deciding row is not established (PLAN D6 item 3). SP-4 and LA-4 have all their rows decided, so they are confirmed. SW-5 has an undecided row, so it is inconclusive. Its one decided row, `swap-pusher`'s larger height loss in a calm back transition, is reported as a finding.
- **One analysis proposal is open and not applied** (performance.md §12, marked post-hoc). A factor-2 size band for value-only hypotheses would refute CL-1, which is 18 times smaller than stated, and give 41 confirmed, 12 refuted and 3 inconclusive. It changes no other item.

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
| `short-pods` (and `prop-18x11-x070`): larger 18x11 prop | −14.5° (frozen design −14.25°) | −17.0° (frozen design −16.75°) | −20°…100° | **−14°…100°** | 10.7 mm |
| `low-boom`: booms 50 mm lower | −30.0° (forward 95.5°) | −32.75° (forward 103.25°) | −28°…95° (design range) | −28°…95° (no clip) | 10.6 mm |
| `swap-pusher`: pusher disc against the rear gear leg | 10.2 mm at −10° with the legs at x −0.395 m | −13.25° (boom, frozen design; the first sweep, legs at x −0.400 m, gave −13.5°) | −10°…100° (pre-registered pusher limit) | **−10°…100°** | 10.2 mm |
| `ref-asbuilt` (link sensitivity) | −16.0° | −18.75° | −20°…100° | −20°…100° (unclipped on purpose) | −1.4 mm |

*Sources: Appendix A strike table (0.25° sweep); PLAN D1 item 2, D2 items 2, 6 and 7. For `swap-pusher` the E4 sweep with the gear legs first gave a 0° clip (the rear leg was 10.8 mm from the pusher disc in the hover pose and the margin fell below 10 mm from −1°). The lead kept the pre-registered −10° and moved the rear legs 5 mm forward (D2 item 2); the 0° clip is flown as a sensitivity. The builder's static clearance check (≥ 15 mm in the hover and cruise poses) still ignores gear legs; with them, `swap-pusher` would read 10.8 mm. The E4 sweep, which includes them, is the binding check (D2 item 12).*

**Pre-study flown check (D2 item 8).** Every primary design flew the validation transition test (seed 0, realistic sensors) in calm air and in a 6.5 m/s crosswind. Strike and contact exposure were 0 in every run, and the lowest flown tilt equalled each design's clip (−15°, −14°, −28°, −10°), so the clip is both used and respected.

### 8.4 What the team can take from the geometry now

- The as-built tilt-2p2 needs its front tilt travel limited to about −15° in firmware **and** a mechanical check on the real aircraft, because the 10 mm margin at −15° is small against servo overshoot, linkage play and boom deflection.
- The alternative is geometric clearance, as in `low-boom` (booms 50 mm lower; 18.75° of margin beyond its servo limit). Whether the extra back-tilt is worth the saddles, the taller posts and the extra transport layer is what LB-1, LB-5 and LB-6 decide.

### 8.5 Results

**(a) The clip holds in every primary run.** Across all flown runs of the 11 primary designs, 0 runs went beyond the 10 mm strike angle and 0 reached contact. The lowest flown tilt equals each design's clip: −15°, −14° (`short-pods`), −28° (`low-boom`) and −10° (`swap-pusher`). So there is no clip bug, and the clip is used.

**(b) How much the as-built reference relied on the strike range (`ref-asbuilt`, servo limit −20°).** This is a link sensitivity, flown on G8, G9, the G12 hover cases and the G6 reference plan.

- **Strike and contact were routine.** 214 of its 233 flown runs went past the −16° strike angle, for 1,160.9 s in total: G8 93 runs, G9 86, G12 31 and G6 4. 213 runs reached contact (−18.75°), for 897.4 s.
- **Under the D-G1 scoring a prop strike fails the run,** so the comparison is shown both ways:

| row | `ref` (clipped −15°) | `ref-asbuilt`, a strike fails the run | `ref-asbuilt`, strikes ignored |
|---|---|---|---|
| G8 envelope | 8 m/s | below 0 m/s: it fails even in calm air | 8 m/s |
| G9 hold limit | 6.5 m/s | 0 m/s | 8 m/s |
| G12 complete motor failure in hover | 1/16 | 0/16 | — |
| G12 50 % blade degrade in hover | 15/16 | 1/16 | — |
| G6 reference plan | 188.40 Wh | 188.39 Wh | — |

- **Every one of its 18 G9 runs at 4 m/s, and all 16 hover-degrade runs, landed safely.** The 18 G9 runs fail only on the prop-strike limit. Of the 16 degrade runs, 14 fail only on it (6 of them also outside the rotor-model domain), one also exceeds a load limit, and one has no limit violation but is outside the model domain.
- **Ignoring strikes, the as-built range buys at most one grid step in G9 and no energy.** The clip to −15° therefore costs the reference nothing that the rules can see, and it removes a strike from almost every flight.

![Prop strike of the as-built reference](placement-study/figures/ref-asbuilt-strike.svg)

*Figure 8.1: the as-built reference's front pod in side view at hover, at the F7 clip (−15°), at the strike (−16°) and contact (−18.75°) angles and at the as-built limit (−20°), with the disc-to-boom clearance over the back-tilt travel (E4 sweep, 0.25° steps). The flown tilt minima are in Figure 8.2.*

![Strike exposure of the as-built reference](placement-study/figures/strike-exposure.svg)

*Figure 8.2: the lowest tilt angle reached in each flown run of `ref-asbuilt` (servo travel to −20°) and of the reference (−15°) in the same groups, with the runs beyond the strike angle, the contacts and the time beyond the strike angle per group; the reference, like every primary design, is at 0.*

**(c) `swap-pusher` with a 0° tilt limit against its primary −10°** (transition test, seeds 0, 5 and 9, common random numbers; mean paired differences, clip-0 − primary):

| wind | passes, primary / clip-0 | back-transition altitude loss | back-transition time | back-transition energy | worst touchdown speed |
|---|---|---:|---:|---:|---:|
| calm | 3/3 / 3/3 | −0.27 m (0.46 → 0.18 m) | +0.68 s (7.09 → 7.77 s) | −0.11 Wh | −0.01 m/s |
| 6.5 m/s tail wind | 3/3 / 3/3 | −0.07 m | +0.43 s | −0.33 Wh | −0.13 m/s |

Without back-tilt on the rear pair, the calm altitude loss falls by 0.27 m. That is the whole excess over the reference (section 4.4), at 0.7 s more back-transition time. **So `swap-pusher`'s only decided flight penalty comes from using back-tilt on its rear pushers.** A 0° limit would remove it, and it would also take the pusher discs further from the rear gear legs.

**(d) The angular margin to contact, and why a tilt stop is required.** Section 5.2 shows the flown hinge moments against the holding stiffness. With the pre-registered 20 N·m/rad, the margin of 2.75–4.75° to contact closes at 0.96–1.66 N·m, which 1–81 % of the flown runs per pod servo exceed (the median flown peak is 0.95–1.04 N·m). A software clip alone is therefore not enough on the real aircraft. Every design needs a **mechanical stop at the flown servo minimum**, and a bench measurement of the servo holding stiffness.

---

## 9. Testing each variant in the browser simulator

Everything in this section was checked in the running app (`node scripts/serve.js` and Chromium through Playwright, 2026-12-24) on the study branch `placement-study`. The screenshots below were taken in that session. After the merge into `main` (4fc7756), the placement list, the panel, the URL-hash examples of section 9.6 and the design-JSON round trip were checked again on 2026-12-26 and behaved as described.

### 9.1 Start the app

```sh
node scripts/serve.js 8080        # or: npm start; then open http://localhost:8080/
```

The single-file build (`node scripts/bundle.js` → `dist/sky3-evtol-sim.html`) is built from the same sources, so it has the same placement selector. It was rebuilt after both swirl fixes and checked in the browser with the parameter "Rotor slipstream swirl on surfaces (sensitivity)" switched on: the transition test at 17 m/s completed and landed at 16× speed with the Reference placement (1.36 g, at most 19.5° attitude) and with `short-pods` and its folding 18x11 props (1.45 g, at most 19.7°), with no page errors ([placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md) §11 and §13.7). The end-to-end smoke test against that final bundle (`node scripts/ui-smoke.js --bundle`) passes all 75 checks: every one of the 11 study designs builds and trims in hover and cruise, and the hash, gallery, design-JSON and trade-study paths work. The click paths below were checked in the served app before the fixes; the fixes change no placement, parameter or UI element. On first load the app opens the main design, **2+2 tilt-rotor (MAIN) ★**, with the URL hash `#preset=tilt-2p2`.

### 9.2 Load a motor placement

1. In the top bar, the **Design** dropdown shows **2+2 tilt-rotor (MAIN) ★**. If another configuration is loaded, pick that entry again.
2. While the tilt-2p2 is loaded, a second dropdown, **Motor placement**, appears to the right of the Design dropdown, and a **Motor placement** panel appears in the left sidebar (Vehicle tab) under the design summary. Both offer the same list:
   - **Preset (trade-study settings)**: the plain tilt-2p2 preset of the configuration comparison. It is *not* the study reference: it lumps each boom into one drag body (the study uses 0.05 m segments, section 1.3 setting 1). Its tilt range, −15°…100°, is the same as the reference's.
   - Group **Placement study (ref + 10 variants)**: *Reference (study baseline)*, *Wingtip front tilt pods [P]*, *Wide booms [P]*, *Long front arm [P]*, *Close-coupled front pods [M]*, *Under-slung rear lift rotors [P]*, *Canted rear lift rotors [P]*, *Low booms, strike-free tilt [P+M]*, *Swapped pairs: front fixed lift, rear pusher tilt [P+M]*, *Rotor bars + central tail boom [M]*, *Collective tilt cross-shaft [M]*.
   - Group **Sensitivity variants**: the nine designs of section 2.14 (*Reference as built (tilt.min −20°)*, *Outer-wing tilt pods*, *Wide booms, 1.10 m centre section*, the two decompositions, the three cant angles and *Swapped pairs, alternative stations*).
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
- The **grid button** next to the Design dropdown opens the gallery; its **tilt-2p2 motor placements** section has 11 cards with top views, and clicking a card loads that placement (checked: *Low booms, strike-free tilt*). **Cards** in the panel opens the same section.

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

1. In the Parameters panel, **Export** downloads `sky3-tilt-2p2-<placement>-design.json`, a document `{ preset, placement, params }` with the complete parameter set, edits included. Checked with `swap-pusher` after changing **Fin height** 0.28 → 0.30 m: an 8,934-byte file (8,911 characters) with `preset: "tilt-2p2"`, `placement: "swap-pusher"`.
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

PLAN §4.1 names seeds [0, 5, 9] for all flown groups. The frozen campaign flies G7, G9 and G12 on [0, 5], the seed sets that give the run counts of PLAN §4.2 (G9 104, G12 96, G7 40), and G6 on seed 0. The report states the seeds as flown (PLAN D4 item 12). The exploratory composites of section 3.2 flew fresh seeds [1, 6, 11], with the reference flown again on the same seeds.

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

Totals listed before flight: **5,846 runs (5,409 flown, 437 trims)**, with 465 flown runs per variant and 470 for `ref` outside S (plan ≈ 494). G3, G4 and G13 are dropped, because the pack and airframe are identical by F1.

**Final records** ([placement-study/campaign/summary.md](placement-study/campaign/summary.md), "Records"; [placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md) §5–§6):

- **5,849 unique runs: 5,412 flown and 437 trims, with 0 errors.** The 3 runs beyond the listing are the reference's second-stage G6 verification flights (survey, maximum-range and hover-only plans).
- **Flown runs per design:**
  - outside S: 473 for `ref` and 465 per variant;
  - with S: `ref` 477, `wingtip-tilt` 469, `swap-pusher` 489, every other variant 468;
  - `ref-asbuilt`: 233.
- **Where the records come from (PLAN D5 item 1 and D6 item 1):**
  - **5,806** swirl-off records (5,380 flown, 426 trims) were flown under the original code-version tag and carried over, unchanged, to the final tag. They were carried directly from the original tag, not through the intermediate one. Each keeps its provenance (`carriedFromTag`, `carriedFromKey`, and `carriedBy` = "PLAN D5 item 1, D6 item 1") and the wall time of the run that produced it.
  - **43** swirl-on records (32 flown, 11 trims) were flown again under the final tag. They are identical in every metric to the first re-fly after the D5 fix.
  - **0** other runs were newly flown.
  - The 11 swirl-on trims correct D5 item 1's "12 trims" (PLAN D6 item 2). The twelfth group-S trim is the swirl-off `outer-wing-tilt` baseline of the swirl pair, which the fixes cannot reach, so it was carried.
- **Re-aggregation:** 5,849 runs, 43 executed, 5,806 from the cache, 0 errors, in 7 min 17 s.
- **Common random numbers:** 5,160 variant / reference pairs checked, 0 mismatches.
- **Status of all records:** pass 1,842; invalid-model-domain 2,805; mission-fail 661; operational-limit-violation 104; trim 437.
  - The rotor model's vortex-ring flag is common in the transition, wind and fault cells. Under D-G1 such runs are scored on their mission criterion, and every decision is taken again with them counted as failures. That second reading is where "not established" comes from.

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
  - Swirl on the wing helps the tip-mounted tractors of `wingtip-tilt` most. It enters only as a sensitivity, and with it the `wingtip-tilt` cruise penalty shrinks from +2.9 % to +0.9 % (section 4.12). The swirl model prescribes the blade circulation and has a lifting-line cross-check (D1 item 4), but it is not validated against measurements. For a rotor in edgewise flow, the E10 definition uses about half the mass flow of the usual momentum model, so its swirl there can be up to about twice a consistent value (swirl-fix.md §15). The cruise check of WT-1 has the tilt props facing the flow, where the two agree.
  - Rotor–rotor wake interaction in transition is not modelled. The rear rotors ingest the front wakes in the reference and most variants but not in `wingtip-tilt`, so the omission qualitatively favours `wingtip-tilt` and `wide-booms` in transition.
  - `swap-pusher`'s pushers ingest the wing wake, the boom, the stopped front lift rotor and nacelle; this is carried only as the 0–6 % efficiency-loss input and the 6 % flown sensitivity.
- **Stopped-rotor slipstream omission.** A stopped rotor's blade drag uses the free stream, not the slipstream it sits in. For the reference and every in-line tractor design this understates cruise drag by about 0.4 % (wake factor about 0.55 at 6.4 rotor radii), so `wingtip-tilt` and `swap-pusher`, which do not have it, are slightly disadvantaged.
- **Stand-ins for unmodelled hardware.** `low-boom`'s saddles and taller posts (mass and drag) and the harness deltas are fixed estimates, with their uncertainty in the placement-scope inputs.
- **Whirl-flutter screen.** It is an order-of-magnitude, comparative screen (simplified Reed / Houbolt form) using structural stiffness only. With the tilt servo and hinge compliance in series (pre-registered 20 N·m/rad), every design falls to 10.1–12.1 m/s, because the servo dominates the stiffness. That value would flag all 11 designs equally, so it is reported once as a shared risk: **the team needs a bench measurement of the tilt-servo holding stiffness.**
- **Quick-trim against flown.** Hover power and T/W have no flown value; their Δ is the trim value with the paired interval. Screening numbers are never study results.
- **Rigid body.** No aeroelastic tip twist or pod-mount flexibility in flight (relevant to `wingtip-tilt`, `low-boom`, `collective-shaft`); these appear only in the static structural checks and the whirl screen.
- **Landing gear** at the faired budget of 0.0025 m² for every design (section 1.5).
- **Controller.** This project's INDI / WLS controller with surfaces-first cruise allocation, not PX4 or ArduPilot; one set of gains for all designs (F5); no fault detection or fault-tolerant control.
- **Few seeds.** 2–3 seeds per cell; a single run can move a tie, so rates near the Wilson boundary are fragile. G14 has 3 runs per fault case per design (12 tilt-jam runs over four phases, 6 tilt-slow runs over two) and G12 16 per failure phase, so a 3/6 against 6/6 (two jam phases pooled) or a 0–3/64 against 15/64 difference stays a tie or "not established".
- **Tilt-servo loads come from a few violent runs.** The servo 99.9th percentiles are set by the two largest runs of each servo, and 25 of those 42 runs crashed. The registered basis keeps them, and a basis without crashed runs is not adopted (PLAN D6 item 4). The servo sizing therefore follows flights that go wrong, not normal flight. The values without crashed runs are lower for most servos and are shown for information in section 5.2.
- **No per-phase load log.** The runs keep run-level peaks only. The `swap-pusher` load mechanism and the G12 recovery mechanism are inferred from peaks and end-of-run extremes, not traced.
- **Model domain.** Seven G8 and G10 continuous rows are "not established" for every variant, because the reference itself has vortex-ring-flagged runs there. Back-transition and turbulence altitude loss cannot be decided by this model.
- **Untested or dropped pieces.** The `wingtip-tilt-fin` sensitivity was not built, so WT-5's cost part is untested (D2 item 10.4); G11's joint registry draws were dropped (defined only on the three-design plan, D2 item 10.3).
- **Builder static clearance check** ignores gear legs; the E4 sweep, which includes them, is the binding check (D2 item 12). `swap-pusher`'s rear gear-leg station is a 0.2 mm build-tolerance item.
- **Parameters.** The best-estimate parameter set of the updated-physics comparison, with its preliminary evidence ([PARAMETER_SET.md](PARAMETER_SET.md)); no hardware validation.

### 10.6 Review changes and deviations D1–D6 (summary)

The full text is in [placement-study/PLAN.md](placement-study/PLAN.md) ("Review changes" and "Deviations"). The review and D1–D3 were made **before any study flight**. D4 was made while the campaign flew, before any final result was read. D5 and D6 were made after the final results were read and are **post-hoc**. None of them changes a pre-registered decision rule or a primary verdict.

**Adversarial review (2026-12-23), 23 changes.** The main ones: F7 rewritten (every design flies its strike-free range; `ref-asbuilt` becomes a link sensitivity) after flown checks showed the reference driving its front props into the booms; stand-ins booked for unmodelled hardware (#7 saddles and posts, #10 shaft mass, #1 harness) and a uniform structural re-sizing rule (new F11); the swirl sensitivity made symmetric (reference and every tractor design together); `short-pods` relabelled from P+M to M; rubric hypotheses added for every M and P+M variant; a 1 % practical tie floor and an "inconclusive" rule added, the envelope rule aligned with the campaign code, and the boom download coefficient shared across designs; the CPU budget re-based on measured run times; the whirl screen and rubric anchors fixed as formulas.

**D1, E7 freeze (2026-12-24).** Extensions E1–E3, E5, E6, E8 and E10 landed with the placement registry. R-CG, R-TAIL and the F7 clip were re-run and frozen. `swap-pusher` first clipped at 0° because the sweep now includes gear legs (resolved in D2). The cant rule kept 10°, with the note that no cant meets the yaw condition once the tilt range is clipped. The swirl implementation choices and their lifting-line cross-check were recorded. `collective-shaft` was modelled with the real E5 shaft (hover download booked; the `allocate:false` approximation dropped). The gear drag was recorded as a faired-leg budget. The `wing.centerSpan` schema range was widened to 1.2 m, and the frozen designs were re-screened.

**D2, integration freeze (2026-12-24).** The structural hooks frozen (wing factor, harness, tube walls; `wingtip-tilt` 1.115 against the pre-registered 1.15). `swap-pusher` rear gear legs moved 5 mm forward to keep its −10° limit (lead decision); the 0° clip becomes a sensitivity. `collective-shaft`'s shaft re-sized to Ø16 × 3.0 mm (lead decision). R-CG re-frozen, with `swap-pusher` on the F2 fallback (1.11 mm aft). F6 check (no speed scaling). Pre-study flown check: all 11 completed the transition test; strike and contact counts 0. The structures engineer's 12 method interpretations. Campaign implementation notes (G8 87 runs per design, cut 3 adapted to 3 G9 headings, G11 joint draws dropped, `wingtip-tilt-fin` not run, uncertainty cost 2.5 core-s per design-draw). A servo-jam logging fix with no dynamics change.

**D3, lead decisions before the flights (2026-12-24).** No change to the uncertainty scope for `short-pods`' prop (section 10.4). Run order: calibration first, then the full campaign with the uncertainty run beside it; the code committed on branch `placement-study` before the first study flight. **Calibration: no cuts** (section 10.7).

**D4, rule clarifications and tooling during the flights (2026-12-24).** These were recorded when about 4,700 of 5,652 runs were done, before `summary.json` existed. Partial data were used only to test tools, and no flown result was read to make them. Items 1–8 settle ambiguities that an independent re-implementation of the rules (`scripts/placement-verdicts.js`) found between the plan's text and the frozen generator, so both tools agree.

1. *A G8 aggregation bug:* 66 envelope cells filed under another group. It was fixed in the aggregation only and re-aggregated from the cache; no run was re-flown.
2. *"Inconclusive" against "tie":* inconclusive takes precedence, except when both the flown and the nominal Δ are inside the 1 % floor. Two rows use that exemption (section 4.1).
3. *An interval that excludes zero on the other side of Δ* is inconclusive.
4. *G14 agreement rule:* the two-row agreement (rate and rate-weighted exposure) applies to "better" only, as written.
5. *Envelopes with a missing grid cell* read "n/a (incomplete)". None occurred.
6. *Requirements* are the static (trim) SKY3 statuses at the design point.
7. *Energy means* include every completed flown run, with the counts of failed and flagged runs shown.
8. *A stated hypothesis size* is checked on the measured Δ as well as on the class.
9. *Gear drag:* the 0.0025 m² gear drag is a faired-leg budget, bounded by the gear sensitivity (section 1.5).
10. *Structures interpretations and tooling:* among them the comparative whirl criterion and the hinge-servo basis, shown against the rated and the hinge-referred torque.
11. *Flown-loads basis (post-hoc):* the basis without group S is reported for information. The literal basis, all flown runs, decides.
12. *Factual notes:* the seeds as flown (section 10.1), and 11 unique 0°-clip runs rather than 12.
13. *Figures:* tooling only.

**D5, decisions after the final results were read (2026-12-25, post-hoc).**

1. **The E10 swirl defect: fix it, and re-fly only the swirl-on cells.** Section 4.12 covers the defect, the code-path proof and the 60-cell equality sample. The swirl-off records were carried over; any mismatch in the sample would have stopped the carry-over and re-flown the whole campaign.
2. **The hinge-servo basis stands as registered.** On the fixed data both bases give the same bigger-servo answer (9 of 11 and 7 of 11; section 5.2). The proposal to leave group S out is withdrawn, and the pre-fix values are reported once as superseded.
3. **SW-5 is two-sided.** It is reported as findings and counted inconclusive. The reason D5 gave was replaced by D6 item 3.
4. **The §4.6 composites** were flown on fresh seeds [1, 6, 11] and are reported as exploratory and never scored (section 3.2). Process note: they ran on 3 worker processes where 2 had been asked for, with no effect on results.
5. **Two structures proposals were not adopted.**
   - A flown bound on the cross-shaft wind-up treats a common-mode moment as differential, so the analytic check stays and the shaft's torsional stiffness and backlash are to be measured.
   - Re-sizing from flown peaks is not in the plan. Fast touchdowns get a hard-landing inspection rule instead (section 5.3).
6. **The performance analysis scripts** were moved into the repository (`scripts/placement-performance/`) with repository-relative paths, and their outputs were regenerated on the fixed data.

**D6, decisions after an adversarial review of the E10 fix (2026-12-25, post-hoc).** None changes a decision rule, a D4 item, a primary verdict or the hypothesis tally.

1. **A fold-blend bound on the swirl is adopted** (section 4.12). The swirl of a folding prop below its fold speed now follows the unfolded rotor, with a regression test. The swirl-off records were carried again, directly from the tag they were flown under, and the 43 swirl-on cells were flown again. They are identical to the D5 re-fly, so no result changed.
2. **Count correction:** the swirl-on cells are 32 flown runs and 11 trims (43 records). D5 item 1's "12 trims" was one too many.
3. **Why SW-5 is inconclusive.** A two-sided hypothesis is confirmed by any decided class when every deciding row is decided, and inconclusive when one is not established. SW-5's G8 6.5 m/s back-transition altitude-loss row is not established, so SW-5 is inconclusive, while SP-4 and LA-4 are confirmed. D5's reason ("a direction cannot confirm or refute it") is withdrawn, because it would wrongly apply to SP-4 and LA-4 too. The tally stays 42 confirmed, 11 refuted, 3 inconclusive (section 7).
4. **Structures reporting.**
   - The reporting change in `manufacturability.json` (`basesAgree`, `basisRule` and `fittedRatedNm` in place of `decidingClass`) is accepted; no verdict reads it.
   - A hinge basis that leaves out crashed runs is not adopted. That 25 of the 42 runs setting the servo percentiles crashed is reported as a limitation (sections 5.2 and 10.5).

### 10.7 CPU budget and calibration (PLAN §4.7; D3 item 3)

- **Plan budget:** 3 core-h per design, 33 core-h for the 11, with a calibration step before any variant flies and a fixed cut order (G11 sensor items, G7 corners, G9 headings, G2 flown runs, G14 slow-servo cases) if the projection exceeds it.
- **Calibration** (`docs/placement-study/campaign/calibration.json`): the reference's G8 group, 93 runs at 10.3 s per run, 0.0900 core-s per simulated second (10.5 × real time; 1.04 × the static estimator), load average 2.9 on 4 cores.
- **Projection:** 16.9 core-h of runs + 5.1 core-h for the uncertainty run + 0.1 for structures = **22.1 core-h** against 33. **No cut was needed**; the campaign runs with `--cuts none`.
- **As run:**
  - The campaign listed **5,846 runs (5,409 flown)**. A first start flew 101 runs and was stopped. The restart queued the remaining **5,652**; the 93 calibration runs and those 101 came from the result cache. Both starts carry the same code-version tag, `placement-1-9808d15b1863-10d0fb22`.
  - The uncertainty run took 3 h 44 min on one worker beside it.
  - After each of the two swirl fixes, the 43 swirl-on cells were flown again; the final records are those flown under the final tag (sections 4.12 and 10.1).
- **Final CPU time:**
  - The per-run wall times in `results.jsonl` sum to **20.4 core-h**. That is 20.0 core-h for the 5,806 carried records, each keeping the wall time of the run that produced it, plus 0.36 core-h (1,296 s) for the 43 swirl-on cells flown under the final tag.
  - The uncertainty run adds 3.7 core-h (512 draws × 11 designs × 2.38 core-s).
  - Total: **about 24.1 core-h against the 33 core-h budget**, compared with the 22.1 core-h projection. No cut was ever applied.
  - The final re-aggregation from the cache took 437 s (7 min 17 s).
  - Not included above: the 60-cell equality sample, the first re-fly of the 43 swirl-on cells after the D5 fix (1,113 s, superseded by the final re-fly), and the exploratory composites. The composites took about 1.5 h on 3 workers, plus about 20 min of wall time for their own uncertainty run (results/composite/README.md).

### 10.8 Reproduction

**Code version.**

- The study flights ran on the code frozen on branch `placement-study` at `fd4365a` (code-version tag `placement-1-9808d15b1863-10d0fb22`, Node v22.23.5). The later merge `d95fe8a` (main's updated-physics comparison) changed only report, figure and probe scripts, none of the run code, so the cache tag did not change.
- The two E10 swirl fixes (PLAN D5 item 1 and D6 item 1) changed `src/physics/rotor.js` and `src/physics/model.js`, and with them the code-closure part of the tag. The final tag is **`placement-1-0ae9802759b9-10d0fb22`**; the executor hash `10d0fb22` is unchanged (the tag chain is in section 4.12).
- Every final record carries the final tag. 5,806 were carried over with provenance by `scripts/placement-carry-over.js` directly from the tag they were flown under, and 43 were flown under the final tag.
- `npm test` passes 734 of 734 tests on the final code, including the swirl-transition, swirl-fold, carry-over and placement-performance tests.

```sh
# designs and geometry (fast)
node scripts/placement-deltas.js all                         # every design's parameter differences vs tilt-2p2@ref (builds nothing)
node scripts/placement-deltas.js all --vs-preset             # ... vs the raw tilt-2p2 preset (shows the study-wide settings)
node --test tests/placements.test.js tests/builder-placement.test.js tests/structures.test.js tests/ui-placement.test.js

# campaign, in the §4.7 order (resumable; cache .campaign-cache/placement)
node scripts/placement-campaign.js --list --cuts none --workers 3   # expansion, run counts and cost projection; runs nothing
node scripts/placement-campaign.js --calibrate --workers 3   # reference G8 only -> campaign/calibration.json
node scripts/placement-campaign.js --cuts none --workers 3   # full campaign -> results.jsonl, summary.json/md, tables.md, figures/
node scripts/placement-campaign.js --uncertainty-run --workers 1   # paired LHS, 512 draws, seed 26 -> uncertainty.json/md
node scripts/placement-campaign.js --registry                # placement section of docs/PARAMETER_REGISTRY.md
node scripts/campaign-report.js --placement                  # figures/ and tables.md again from campaign/summary.json
node scripts/placement-campaign.js --quick --no-write        # smoke test (prints, writes nothing)

# after a code-tag change that cannot reach swirl-off runs (PLAN D5 item 1, D6 item 1): carry, then fly the rest
node scripts/placement-carry-over.js --from-tag placement-1-9808d15b1863-10d0fb22 --dry-run   # counts only

# verdicts, flown loads, structures and rubric (E11, preliminary), figures
node scripts/placement-verdicts.js --results docs/placement-study/campaign/results.jsonl \
  --uncertainty docs/placement-study/campaign/uncertainty.json \
  --summary docs/placement-study/campaign/summary.json --out docs/placement-study/results --label "final campaign"
node scripts/placement-flown-loads.js                        # results/flown-loads.md/json
node scripts/structures.js --campaign docs/placement-study/campaign/results.jsonl   # structures.*, manufacturability.*
node scripts/placement-gear-sensitivity.js --verdicts docs/placement-study/results/verdicts.json   # about 9 min
node scripts/placement-figures.js --verdicts docs/placement-study/results/verdicts.json

# performance analysis, hypotheses and the exploratory composites
node scripts/placement-performance/generate.mjs              # results/performance.*, results/hypotheses.*, figures/performance-*.svg
node scripts/placement-performance/composite-analyse.mjs --check   # the composite summary follows from its records

# browser
node scripts/serve.js 8080                                   # then open http://localhost:8080/#preset=tilt-2p2&placement=ref
node scripts/ui-smoke.js                                     # end-to-end browser smoke test incl. the placement selector
node scripts/bundle.js                                       # single-file build dist/sky3-evtol-sim.html

# this report
node scripts/md-to-pdf.js docs/MOTOR_PLACEMENT_STUDY.md
```

The order of these steps, what each one reads and writes, how the run cache and its code tag work, and when a carry-over is allowed are explained in [placement-study/README.md](placement-study/README.md).

How each command was checked on the final code and data (2026-12-25). Commands that would overwrite committed outputs were run with `--no-write` or `--out` to a temporary folder, or not re-run where noted:

| command | check |
|---|---|
| `placement-deltas.js all` | run; prints the deltas of section 2 |
| `placement-campaign.js --list --cuts none` | run: 5,846 runs listed (5,409 flown), 0 left to run under the final tag, projection 22.1 core-h |
| `placement-campaign.js --cuts none` | run after the D6 fix: 5,849 runs, 43 flown, 5,806 from the cache, 0 errors, 7 min 17 s (swirl-fix.md §13.6) |
| `placement-campaign.js --calibrate`, `--uncertainty-run` | run once before and during the campaign (`calibration.json`, `uncertainty.json`); not repeated |
| `placement-campaign.js --registry`, `--quick --no-write`; `campaign-report.js --placement` | not re-run in the final check |
| `placement-carry-over.js --dry-run` | run: 5,806 records already carried to the final tag, 43 swirl-on records left to fly, 0 invalid |
| `placement-verdicts.js` | run into a temporary folder: identical to the committed `verdicts.json` and `verdicts.md` apart from the generation time; 720 of 720 rows agree with the campaign summary |
| `placement-flown-loads.js`, `structures.js --campaign …` | run with `--no-write`: both complete on the final records (structures in 33 s) |
| `placement-gear-sensitivity.js`, `placement-figures.js` | not re-run: none of their inputs changed in the D6 step, and the figures were found byte-identical (swirl-fix.md §13.7) |
| `placement-performance/generate.mjs` | checked by `tests/placement-performance.test.js`, which regenerates the outputs and requires the committed files to match |
| `composite-analyse.mjs --check` | run: the committed composite summary is reproduced (every field but the generation time) |
| `npm test` (includes the four test files above) | 734 of 734 pass |
| `bundle.js`, `ui-smoke.js --bundle` | bundle rebuilt after the D6 fix; the smoke test against it passes all 75 checks (section 9.1) |
| `serve.js` | run on a free port for the click-path checks of section 9 (2026-12-24, before the swirl fixes, which change no UI element) |
| `md-to-pdf.js` | run on this report (output to a temporary folder) |

**Source documents:** [placement-study/PLAN.md](placement-study/PLAN.md) (pre-registration, Appendix A screening, Deviations D1–D6), `src/vehicle/placements.js` (frozen designs), [placement-study/campaign/summary.md](placement-study/campaign/summary.md) with `results.jsonl`, `tables.md` and `figures/`, [placement-study/campaign/uncertainty.md](placement-study/campaign/uncertainty.md), `docs/placement-study/campaign/calibration.json`, [placement-study/results/verdicts.md](placement-study/results/verdicts.md), [placement-study/results/performance.md](placement-study/results/performance.md), [placement-study/results/hypotheses.md](placement-study/results/hypotheses.md), [placement-study/results/flown-loads.md](placement-study/results/flown-loads.md), [placement-study/results/gear-sensitivity.md](placement-study/results/gear-sensitivity.md), [placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md), [placement-study/results/composite/README.md](placement-study/results/composite/README.md), [placement-study/structures.md](placement-study/structures.md) and [placement-study/manufacturability.md](placement-study/manufacturability.md). Earlier reports: [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) and [DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md).
