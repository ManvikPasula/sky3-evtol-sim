# Sky 3-1 eVTOL simulator: project guide

> **Status: current** (written 2026-12-26 for code `4fc7756` on `main`). This is the first document to read if you are new to the project, whether you are a team member or a coding agent. It explains what the project is, what has been done and found, where everything lives and how to work on it. It summarises the other documents and links to them; where a number here and a report differ, the report is right. Coding agents should also read [CLAUDE.md](../CLAUDE.md) (operating rules).

**How to read it.** Sections 1–4 take about 20 minutes and give you the context. Sections 5–8 are reference: look things up when you need them. Section 11 is a glossary; every abbreviation in this guide is defined there.

## Contents

1. [What this project is and why](#1-what-this-project-is-and-why)
2. [The aircraft and its requirements](#2-the-aircraft-and-its-requirements)
3. [History: what was built, studied, found and fixed](#3-history-what-was-built-studied-found-and-fixed)
4. [Which design? Where the answer stands](#4-which-design-where-the-answer-stands)
5. [Architecture](#5-architecture)
6. [Document map](#6-document-map)
7. [How to do common tasks](#7-how-to-do-common-tasks)
8. [Study discipline: how results are kept valid](#8-study-discipline-how-results-are-kept-valid)
9. [Known limitations and model caveats](#9-known-limitations-and-model-caveats)
10. [Open questions and suggested next steps](#10-open-questions-and-suggested-next-steps)
11. [Glossary](#11-glossary)

---

## 1. What this project is and why

**The aircraft.** Stanford Student Robotics is designing **Sky 3-1**, a fixed-wing eVTOL (electric vertical take-off and landing) prototype. It takes off and lands vertically like a multicopter, transitions to wing-borne cruise like an airplane, and must be able to transition back to a stable hover. It is a testbed for the larger Sky 3 endurance drone, so the governing goal is endurance: the team wants the **most power-efficient design** that still hovers and transitions stably.

**The simulator.** This repository is a browser-based 6-DOF (six degrees of freedom: three translations, three rotations) physics and flight-control simulator for that aircraft. It:
- flies take-off, hover, the front transition (hover to airplane), cruise, the back transition (airplane to hover) and landing, with a simulated autopilot, sensors, wind and turbulence;
- has **seven design presets** (section 2.2) that share one set of physics, missions and environment, so they can be compared fairly;
- lets you edit every design parameter (mass, dimensions, rotors, battery, controller) in the browser and see the result in a 3-D view with live charts;
- runs the same code headless from the command line for test matrices, trade studies and large simulation campaigns.

It is plain JavaScript (ES modules) with no npm dependencies. The app runs straight from the source files; a script can also pack it into one offline HTML file.

**What the owner asked for** (the full requests are summarised in the timeline, section 3). These are standing preferences; keep them when you extend the work:
- **The main design is the 2+2 tilt-rotor (`tilt-2p2`)**: two front rotors that tilt from hover to cruise, and two rear lift rotors that stop in cruise, on twin booms with an H-tail. Other presets exist for comparison (an Osprey-style wingtip tilt-rotor was requested by name).
- **Pick the most efficient option, but leave the final decision to the team.** Reports present evidence, trade-offs and decision guides. They never declare an overall winner.
- **In cruise the aircraft flies on its control surfaces** (ailerons, elevator, rudder where it has one), as a normal airplane does. Differential rotor thrust is used only on an axis where it is the better or the only effector. The control surfaces move in the 3-D view.
- **Customisable in the browser**, including the ten motor-placement variants of `tilt-2p2`.
- **Research first, then rigorous testing** of the physics and control before trusting results.

**What it is not.**
- **Nothing here has been validated against bench, wind-tunnel or flight data from team hardware.** Use it to compare designs and to decide what to measure next.
- The simulated autopilot is this project's own design (INDI inner loop with WLS allocation), modelled on PX4 and ArduPilot practice. It is **not** PX4 or ArduPilot firmware, so gains and behaviour will not carry over one to one.

---

## 2. The aircraft and its requirements

### 2.1 The design point

Every preset carries a **1.5 kg payload** on a battery of 24 Molicel P45B Li-ion cells (6S4P: six in series, four in parallel; the Osprey preset uses 8S3P). The design cruise speed is **17 m/s** (tailsitter 18 m/s). The reference mission is a 30 m climb, both transitions, 45 min of cruise and a landing. Comparisons are at 15 °C and sea level unless stated.

For the main design, `tilt-2p2` (trim values, not flown): take-off mass 8.14 kg, hover 1117 W, cruise 222.5 W, reference-mission energy 188.0 Wh, endurance 65.8 min, static thrust-to-weight 1.83, static margin 15.3 % of the mean aerodynamic chord. These come from the best-estimate parameter set ([PARAMETER_SET.md](PARAMETER_SET.md)) and are re-checked by `node scripts/physics-metrics.js main`.

### 2.2 The seven presets

| Preset id | Concept | Motors / what tilts |
|---|---|---|
| `tilt-2p2` (**main**) | 2 front tilt rotors + 2 rear lift rotors that stop in cruise | 4 / 2 front nacelles |
| `quadplane` | 4 fixed lift rotors + a separate pusher | 5 / nothing |
| `tailsitter-quad` | flying wing that hovers nose-up | 4 / the whole airframe |
| `tilt-quad` | all four rotors tilt | 4 / 4 |
| `tilt-tri` | 2 tilt rotors + a rear rotor that tilts for yaw | 3 / 3 servos |
| `osprey` | two wingtip tilt nacelles | 2 / 2 |
| `tiltwing-tandem` | two tilting wings | 4 / 2 wings |

The presets are hand-sized starting points, not optimised designs. Their numbers are in the [README](../README.md#the-seven-presets) and [TRADE_STUDY.md](TRADE_STUDY.md). The **motor-placement study** adds 11 designs built from `tilt-2p2` (the reference `ref` and 10 variants) plus 9 sensitivity designs; each is the id `tilt-2p2@<placement>` (section 4.3).

### 2.3 The requirements (SKY3-001 to SKY3-020)

The team's requirements document is *Sky 3-1 Requirements Document*, **Rev 1**. It is not stored in this repository; ask the team for the current revision. The owner noted that **some details are still being decided**. The table summarises each requirement and says how the simulator checks it. The grading code is `checkRequirements` in `src/analysis/requirements.js`; the browser's Analysis tab and the trade study both use it.

| ID | What it asks (short) | How the simulator checks it | Notes |
|---|---|---|---|
| SKY3-001 | ≥ 45 min of sustained fixed-wing flight, gusts up to 6.5 m/s | endurance at the design cruise speed after the VTOL segments and a 20 % reserve, to the cutoff voltage | graded in calm air, not in 6.5 m/s gusts; the document calls 45 min and 6.5 m/s estimates |
| SKY3-002 | vertical take-off and landing, transitions both ways without manual input | the flown transition-test mission (validation matrix, trade study, campaigns) | |
| SKY3-003 | servos (ailerons, elevator, rudder, transition mechanisms) sized for the loads | not graded (`n/a`). Servo hinge moments and torque limits are modelled, and an overload is an operating-limit violation. The placement study compared flown tilt-servo loads with the fitted servo | the fitted 3.43 N·m tilt servo has a negative margin under flown loads (section 4.3) |
| SKY3-004 | ±2.5 g flight loads, factor of safety 1.5, in up to 6.5 m/s wind | flown peak load factor within ±2.5 g (a mission criterion) and a 10 m/s gust-load estimate. The placement study's preliminary structures apply the factor of safety 1.5 | a load-factor check, not a structural proof |
| SKY3-005 | avionics bay for PX4 / ArduPilot plus a companion computer | not evaluable | the simulated controller is custom, not PX4 / ArduPilot |
| SKY3-006 | stable power, redundant regulators, safety cutoffs | not evaluable (battery limits are modelled as operating limits) | |
| SKY3-007 | mass and balance envelope; CG stable in every phase | static margin 5–25 % of the mean aerodynamic chord, and the CG inside the hover thrust polygon | mass budgets are estimates |
| SKY3-008 | −10 to +40 °C and gusts up to 10 m/s without loss of stability | static T/W at both temperature corners, cold endurance (cold-soaked and pre-warmed pack), a steady 10 m/s wind hover trim | |
| SKY3-009 | T/W ≥ 1.8 in VTOL; hold hover in 10 m/s gusts | split by the simulator into **009a** (static T/W ≥ 1.8 at take-off; also graded at the landing state, the touchdown of the reference mission with about 32 % charge left) and **009b** (hover-gust hold: target < 2 m, fail > 4 m or a crash) | the a/b split is the simulator's, not the document's |
| SKY3-010 | battery management (balancing, temperature and current sensing) | not evaluable | |
| SKY3-011 | external arming / kill interlock | not evaluable | |
| SKY3-012 | prop clearance to structure and ground | builder geometry check in the hover and cruise poses, plus a sweep over the whole tilt range (strike-free range) | see the prop-strike finding, section 3.2 |
| SKY3-013 | ready for take-off 7.5 min after touchdown | not evaluable | the document calls 7.5 min an estimate |
| SKY3-014 | fits a sedan trunk (opening 995 × 515 mm, floor 1,065 × 945 mm) | builder transport check (`TRUNK` in `src/vehicle/builder.js`) | |
| SKY3-015 | one operator assembles the aircraft in ≤ 7.5 min | not graded. The placement study's manufacturability rubric estimates 11.5 min for the reference | a design target in the document |
| SKY3-016 | autonomous and manual control | passes by construction (the simulator has both) | |
| SKY3-017 | interchangeable payload up to 1.5 kg | every design carries 1.5 kg; all numbers are at that take-off mass | provisional in the document |
| SKY3-018 | sensor-suite swap in < 5 min | not evaluable | |
| SKY3-019 | payload footprint ≥ 300 × 200 mm | builder payload-bay check | provisional in the document |
| SKY3-020 | payload clear of the ground at full gear deflection; touchdown up to 1.5 m/s with ≤ 0.1 % chance of payload damage | flown touchdown sink rate and total speed ≤ 1.5 m/s, thrust-axis tilt ≤ 15° | gear deflection and damage probability are not evaluated |
| Weather | clear weather, up to 6.5 m/s wind | the "operations wind" of the validation matrix and the campaigns | |

Eight requirements cannot be evaluated in a flight-physics simulator: SKY3-003 (as a grade), 005, 006, 010, 011, 013, 015 and 018.

**Still being decided, or not yet consistent:**
- The document marks several numbers as estimates or provisional: 45 min and 6.5 m/s (SKY3-001), 7.5 min turnaround (013), 7.5 min assembly (015, a design target), 1.5 kg payload (017) and 300 × 200 mm (019). Its "Preferences" section is empty, and its reference documents (R.01–R.04) are only links in the document.
- Two wind numbers appear: 6.5 m/s (SKY3-001, 004, operating conditions) and 10 m/s (SKY3-008, 009). The simulator uses 6.5 m/s as the mean operations wind and a 10 m/s peak (6.5 m/s mean wind plus a 3.5 m/s gust) for the hover-gust test.
- The reports ask the team to decide several design inputs that the requirements do not fix: the landing-gear drag budget (faired legs of about 0.0025 m²), a cold-weather pre-warming or reserve rule, the tilt-servo size and a mechanical tilt stop, whether a rotor failure must be survivable, and how much hover real missions contain.
- The thresholds are written in code in more than one place: `REQ` in `src/analysis/tradestudy.js`, literals in `checkRequirements`, `TRUNK` in `src/vehicle/builder.js` and the mission criteria `LIMITS` in `scripts/validate.js`. Change all of them together.

---

## 3. History: what was built, studied, found and fixed

### 3.1 Timeline

Dates are the commit dates (UTC). Each row names the commits and the document to read.

| Date | Commits | What happened | Read |
|---|---|---|---|
| 2026-12-21 | `34cb411` | Project start: the owner asked for a browser simulator of the eVTOL, research into the physics and controls, at least five presets with the 2+2 tilt-rotor as the main design, and rigorous testing. Scaffold (core math, atmosphere, wind, integrator, filters), the first specification and six research notes | [research/](research/01-rotor-motor-battery.md), [SPEC.md](SPEC.md) |
| 2026-12-21 | `e87f411`, `2b4aa48`, `7e4f543` | Integration layer (plant model, controller, simulator, analysis), physics, control-law and UI modules with tests; integration fixes | [PHYSICS.md](PHYSICS.md), [CONTROL.md](CONTROL.md) |
| 2026-12-21 | `ff73692` | Wave 2: robust flight control, realistic sensors, analysis rewrite, preset fairness, parameter schema, UI wiring | |
| 2026-12-22 | `0466d1a` | Wave 3: physics fidelity, control robustness, the mission-energy trade study, the single-file bundle | [TRADE_STUDY.md](TRADE_STUDY.md) |
| 2026-12-22 | `0b56c49`, `dd254aa`, `29c8687`, `abd93c6` | Wave 4: quad-chute, navigation-error model, turbulence-aware back transition, partial-conversion cruise option; gust-hold scoring; docs fact-checked; hosted build fixes | [CONTROL.md](CONTROL.md) §7.4, §9.3 |
| 2026-12-22 | `0e6c1bb`, `a48e4a7` | The owner asked for wide-coverage simulations comparing the three main designs. **First comparison** (campaign-2: 1,613 runs in 13 scenario groups) and its report | [DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md) (historical), [campaign/](campaign/README.md) |
| 2026-12-22 | `f834703` | **External physics audit** received (29 findings, F01–F29), with a before/after metrics script. The owner asked for the fixes and a re-run comparison | [PHYSICS_AUDIT.md](PHYSICS_AUDIT.md) |
| 2026-12-22 | (request) | The owner asked for a second study: about ten motor placements of the 2+2 tilt-rotor, chosen to fly better or to be easier to build, with structures and manufacturability, all of them selectable in the browser | [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) §1.1 |
| 2026-12-23 | `19ed725` | **Audit fixes**: coupled pack–bus–ESC solve, battery limits, trim equilibrium, moving geometry, dynamic stall, faults, result-status gating, and **cruise flown on the control surfaces** with animated surfaces in the 3-D view (the owner's request of that day). Also the PDF exporter, the drag budget, the parameter registry, the uncertainty study, and the motor-placement study's pre-registration (PLAN.md, committed before any placement design existed) | [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md), [placement-study/PLAN.md](placement-study/PLAN.md) |
| 2026-12-24 | `d51dd7e` | Audit gaps G1–G22 worked through (some stay open or only partly done: [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md) §0.2 and §0.5) and the five lead decisions (D-G1, D-G1b, D-G2, D-G7, D-G17), among them the **best-estimate parameter set** (D-G2), strike-free tilt limits on the presets, speed-ups; validation matrix, seed sweep, trade study, uncertainty study and verification pages regenerated | [PARAMETER_SET.md](PARAMETER_SET.md), [VALIDATION.md](VALIDATION.md) |
| 2026-12-24 | `812be87`, `fd4365a` | Motor-placement study build: 11-design registry, simulator extensions E1–E12, structures module, the browser's Motor placement selector; CPU calibration (no cuts needed, deviation D3) | [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) §10 |
| 2026-12-24 | `c907801` | **Updated three-design comparison** on the audited physics (campaign-3: 2,924 records in 17 groups), report and PDF | [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md), [campaign-updated/](campaign-updated/README.md) |
| 2026-12-24 | `d95fe8a`, `a1b1036` | `main` merged into the placement branch; report tooling, structures and manufacturability analysis, rule clarifications (D4) | |
| 2026-12-25 | `a942938` | Final placement campaign data (5,849 records), decision tools, flown-load structures, performance analysis | [placement-study/README.md](placement-study/README.md) |
| 2026-12-25 | `e5b951d`, `47b612e`, `4aa48d0` | **E10 swirl defect found and fixed** (deviations D5, D6); swirl-off records carried over, swirl-on cells re-flown, outputs regenerated | [placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md) |
| 2026-12-25 | `efc9c02`, `4fc7756` | Motor-placement report and PDF; the study merged into `main` | [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) |
| 2026-12-26 | after `4fc7756` | Documentation review: status note on every document, this guide, [CLAUDE.md](../CLAUDE.md), [AGENTS.md](../AGENTS.md) | this guide |
| 2026-12-26 | `dd84fb1` | Autonomy-simulator additions, all opt-in switches (default off, so presets and stored results do not move): raw sensor suite, mission maps, external controllers, PX4 SITL bridge, CAD parts pipeline, thermal network, flown loads and fatigue | [AUTONOMY_SIM.md](AUTONOMY_SIM.md) |
| 2026-12-29 | after `b9ce798` | Adversarial test of the autonomy features; bugs fixed in PX4 parameters and lockstep, sensor faults and seeds, map validation and CLI wind flags, CAD part import and export, thermal steady state and pack coupling, flown-load gear forces and fatigue. Still opt-in; with the features off, flights are bit-identical. The code tag changes, so campaign caches are invalidated (rule 4) | [AUTONOMY_SIM.md](AUTONOMY_SIM.md) §8 |
| 2026-12-30 | after `7906983` | Browser Build view (CG calculator, CAD upload of drone-com JSON, STL and OBJ, optimizer, configuration suggestions from flight results) and Autonomy view (in-browser controller code, sensors, faults, maps, PX4 command and run replay); STL/OBJ mass properties (`src/vehicle/mesh.js`) and the suggestion engine (`src/analysis/suggest.js`); opt-in PX4 tiltrotor transition patch (`px4/patches/`); bundler fix for multi-name `export const` lists; embedded worker comment-stripped | [SPEC.md](SPEC.md) §7.7–§7.8, [CAD_AND_SUGGESTIONS.md](CAD_AND_SUGGESTIONS.md), [PX4_TILTROTOR.md](PX4_TILTROTOR.md) |

### 3.2 What was found and fixed

These are the findings that changed results. Each one is described fully in the document named.

- **The physics audit** ([PHYSICS_AUDIT.md](PHYSICS_AUDIT.md), response [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md); current status of each finding in [§0.6](PHYSICS_AUDIT_RESPONSE.md#06-current-status-per-finding-2026-12-25-code-4fc7756)). The main fixes:
  - **Electrics:** the pack, bus and motor controllers (ESCs) are solved together at every step (F01). The battery's current limit, voltage floor and charge acceptance are enforced (F02). The battery state is the conserved charge, which removed a cold-pack artefact that had cost several minutes of endurance at −10 °C (F19).
  - **Trim:** a trim counts only if the rotors and the bus are in equilibrium inside the battery limits (F03).
  - **Geometry and aerodynamics:** tilting parts now turn their drag bodies with them (F05), add the tilt-induced local flow (F06) and move the CG and inertia (F07); dynamic stall, flap-dependent stall and downwash lag are modelled (F15); tilt-servo hinge loads and torque limits are modelled (F22).
  - **Scoring:** every run gets a result status (F29, section 5.6). An operational-limit violation is not a pass, and runs whose only problem is the rotor-model domain are counted both ways (lead decision D-G1).
  - **Effect:** together with the best-estimate parameter set (its corrected MN501-S winding resistance is what causes the T/W misses), the quadplane and tailsitter now miss T/W ≥ 1.8 (SKY3-009a), and the tilt-wing fails most of the closed-loop matrix. These are results, not regressions to tune away.
- **The best-estimate parameter set** (D-G2, [PARAMETER_SET.md](PARAMETER_SET.md)): Oswald efficiency 0.87 (0.91 tailsitter; the tandem tilt-wing keeps 0.80) from a lifting-line check, corrected motor winding resistances, fully turbulent body friction, and a battery-position CG re-balance. It moves absolute numbers more than any code change did.
- **Cruise on control surfaces** (`control.fwDiffThrust: 'auto'`, [CONTROL.md](CONTROL.md) §5.1). Surfaces fly the aircraft in airplane mode; on `tilt-2p2` the surfaces make 99–100 % of the roll, pitch and yaw moment in calm cruise ([verification/cruise-control.md](verification/cruise-control.md)).
- **The prop-strike finding.** A clearance sweep over the whole tilt range showed that the `tilt-2p2` front props hit their own booms when tilted back beyond about −18.75°, inside the old −20° servo limit, and the controller used that range in every back transition. The presets now fly a strike-free servo range (−15° to 100° for `tilt-2p2`). [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) §8.
- **The E10 swirl defect.** The optional slipstream-swirl model (`aero.slipstreamSwirl`, off by default) scaled the swirl with the axial inflow only, so it blew up for an edgewise lift rotor (up to 5,595 m/s at the rotor) and the swirl-on runs tumbled. It was fixed in `4aa48d0` and bounded for folding props. Swirl-off results were unchanged, which was proved before any record was reused. [swirl-fix.md](placement-study/results/swirl-fix.md).
- **The tilt servo is too small.** Flown peak hinge moments on the reference (2.55 N·m) exceed what the fitted 3.43 N·m servo can hold with its factor of safety (margin −0.19 against the hinge torque). About 4.3 N·m rated is needed ([flown-loads.md](placement-study/results/flown-loads.md) §1, [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) §5.2).

---

## 4. Which design? Where the answer stands

**The decision is the team's.** Every report gives evidence, scorecards and a decision guide, and none names an overall winner. The paragraphs below restate the reports' own conclusions; they add no new ones.

### 4.1 The three main designs (tilt-2p2, quadplane, tailsitter-quad)

Source: [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) (campaign-3, 2,924 records, 156 pre-registered decision rows) and the paired uncertainty study ([uncertainty/](uncertainty/README.md)).

What the studies show:
- **Energy order:** tilt-2p2 < quadplane < tailsitter at the design point (reference mission 188.0 / 190.2 / 196.7 Wh in trim; 187.6 / 190.2 / 195.6 Wh flown). But **no energy, endurance or cruise-power difference is established**: every paired 90 % interval in the uncertainty study includes zero. P(rank 1) on energy is 50 / 36 / 15 %.
- **Landing gear decides the tailsitter comparison.** The energy lead of tilt-2p2 and the quadplane over the tailsitter holds only with faired gear legs (about 0.0025 m² drag area). With the drawn legs unfaired (about 0.0121 m² drag area), tilt-2p2 needs about 11 % more energy than the tailsitter (219.2 against 196.7 Wh).
- **Requirements:** tilt-2p2 is the only one of the three without a hard requirement failure. Its SKY3-009a grade is a warning (T/W 1.83 at take-off, 1.75 at the landing state). The quadplane (T/W 1.76) and the tailsitter (T/W 1.77, and one 4.08 m gust-hold run) fail.
- **What is resolved by the uncertainty study:** only the tailsitter's lower hover power (−137 W against tilt-2p2), its lower take-off mass (0.83–0.84 kg less) and its higher stall speed.
- **Robustness:** tilt-2p2 and the quadplane pass all their 6.5 m/s wind transitions on the mission criteria; the tailsitter passes 9 of 30. Most wind comparisons between tilt-2p2 and the quadplane are "not established (model domain)", because their landings in wind sit at the edge of the rotor model's vortex-ring region.
- **Faults:** no design survives every rotor failure. tilt-2p2 survives some tilt-rotor failures, the quadplane survives pusher failures, the tailsitter survives none.

What the studies do **not** show: anything about the real aircraft (no hardware data), a ranking in wind at 5–8 m/s (blocked by the vortex-ring model domain), or what a better controller would achieve (the controller is this project's own). The scoreboard counts rows without weights, so read the findings, not the totals. The report's [decision guide](DESIGN_COMPARISON_UPDATED_PHYSICS.md#24-decision-guide-the-choice-stays-with-the-team) maps team priorities to designs.

### 4.2 The seven presets

Source: [TRADE_STUDY.md](TRADE_STUDY.md). tilt-2p2 ranks first under all four weight profiles (balanced, power efficiency, robustness, simplicity), but its 1.4 % energy lead over the quadplane is far inside the input uncertainty. The Osprey, tilt-wing and tilt-tri use 20–34 % more mission energy than tilt-2p2. As configured, every preset except tilt-2p2 has a hard requirement failure: the quadplane, tailsitter, tilt-quad and tilt-tri on SKY3-009 (T/W, and one tailsitter gust-hold run), the Osprey and the tilt-wing on SKY3-008 (cold endurance), and the tilt-tri also on SKY3-008. The report's decision guide lists the questions the team should answer first (for example: is a 1.4 % energy gap worth two tilt mechanisms?).

### 4.3 The motor placement of tilt-2p2

Source: [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) (5,849 records; each variant compared pairwise with the reference `ref`).

- **No placement is better than the reference on both performance and manufacturing.**
- Two placements cut hover power clearly: `short-pods` (−5.3 %, all of it from the larger 18×11 front props it forces) and `swap-pusher` (−4.1 %, from less mass and less boom download). Both also lose most of the reference's survivable motor failures, but that verdict is "not established (model domain)".
- None is decided better on mission energy, cruise energy, endurance, wind envelopes or fault tolerance.
- No placement scores decidedly better on manufacturability; `wingtip-tilt`, `wide-booms` and `collective-shaft` score decidedly worse. `wingtip-tilt` (the owner's own example) and `collective-shaft` fail SKY3-009a and are "disqualifying unless fixed".
- **Common to every design, the reference included:** a mechanical tilt stop at the flown servo limit, a bench test of the tilt-servo holding stiffness, a larger tilt servo for 9 of the 11 designs (about 4.3 N·m rated for the reference; about 6.5 N·m rated per pod covers every design, 9.4 N·m for the shared servo of `collective-shaft`), and quicker field assembly (the reference needs about 11.5 min against the 7.5 min of SKY3-015).

The structures and manufacturability numbers are preliminary screening, not clearance to fly.

### 4.4 What would change the answer

The reports agree on the measurements that matter most (section 10.1): a thrust stand for the real motors, props and pack; forward-flight prop efficiency; weighed parts; pack tests; airframe and gear drag; and tilt-mechanism tests. Most energy differences between the top designs are smaller than the uncertainty in these inputs.

---

## 5. Architecture

### 5.1 Module map

| Path | What it holds | Key files |
|---|---|---|
| `src/core/` | shared maths and environment (runs in Node and the browser) | `math.js` (vectors, quaternions, rotations), `rng.js` (seeded generator), `atmosphere.js` (ISA with a temperature offset), `wind.js` (mean wind, Dryden turbulence, 1−cos gusts), `integrator.js` (RK4), `filters.js` |
| `src/physics/` | the plant: the simulated "true aircraft" | `model.js` (6-DOF assembly, `createPhysics`), `aero.js` (wing strips, drag bodies), `rotor.js` (BEMT rotor tables, optional swirl), `motor.js`, `propulsion.js`, `battery.js`, `ground.js`, `thermal.js` (opt-in thermal network) |
| `src/control/` | the flight controller | `controller.js` (`FlightController`: mode manager, INDI, transitions, protections), `vtol.js` (`DEFAULT_CONTROL`, `DEFAULT_TRANSITION`, tilt schedules), `mc.js` (hover loops), `fw.js` (TECS, L1), `attitude.js`, `effectiveness.js`, `allocator.js` (`wlsAlloc`) |
| `src/vehicle/` | design parameters → vehicle model | `presets.js` (the 7 presets, `getPreset`), `placements.js` (the placement registry), `builder.js` (`buildVehicle`, geometry checks), `massprops.js`, `schema.js` (parameter-editor schema), `parts.js` (CAD parts pipeline) |
| `src/sim/` | running a flight | `simulator.js` (`Simulator`, `runMission`, sensor model, result status, `scoreRun`), `mission.js` (mission types), `faults.js` (rotor and servo faults), `missionMap.js` (mission maps) |
| `src/sensors/`, `src/px4/` | opt-in raw sensors and PX4 SITL ([AUTONOMY_SIM.md](AUTONOMY_SIM.md)) | `suite.js`, `imu.js`, `baro.js`, `mag.js`, `gnss.js`, `airdata.js`; `bridge.js`, `airframe.js`, `client.js`, `mavlink.js`; the PX4 tiltrotor patch is in `px4/patches/` |
| `src/analysis/` | analyses built on the plant | `trim.js`, `performance.js` (power curve, endurance, reference mission), `tradestudy.js`, `requirements.js`, `authority.js`, `liftingline.js`, `uncertainty.js` (parameter registry), `campaign.js` (scenario groups, decision rules, aggregation), `structures.js` (preliminary structures, placement study), `flownLoads.js` (opt-in flown loads and fatigue) |
| `src/ui/`, `index.html` | the browser app | `main.js` (entry, hash, keys, exports), `panels.js` (sidebar, parameter editor, gallery), `placementUi.js`, `analysisView.js` (Analysis tab, Web Worker), `scene.js`, `aircraftMesh.js`, `hud.js` (three.js view), `plots.js`, `format.js`, `coords.js`, `mock.js` (fallback back-end) |
| `scripts/` | command-line tools (section 7) | `validate.js`, `trade-study.js`, `campaign.js`, `placement-campaign.js`, `run-mission.js`, `bundle.js`, … |
| `scripts/placement-performance/` | placement-study performance analysis (`.mjs`) | `generate.mjs`, `composite-*.mjs`, `lib.mjs` |
| `tests/` | 76 test files, 826 tests (`node:test`) | one file per topic, e.g. `vehicle.test.js`, `integration.test.js` |
| `docs/` | all documentation and committed results | section 6 |
| `vendor/`, `dist/`, `dev/` | vendored three.js r160; the committed single-file build; a 3-D scene test bench (`dev/scene-demo.html`) | |

The full code map with every export is in [SPEC.md](SPEC.md#code-map-and-data-flow); per-area code maps are in [PHYSICS.md](PHYSICS.md#code-map-and-data-flow) and [CONTROL.md](CONTROL.md#17-code-map).

### 5.2 Data flow

```
preset params           getPreset('tilt-2p2') or getPreset('tilt-2p2@low-boom')   src/vehicle/presets.js, placements.js
   │  plain JSON, SI units
   ▼
VehicleModel            buildVehicle(params)                                       src/vehicle/builder.js, massprops.js
   ▼
Physics (the plant)     createPhysics(model): step, evaluate, trim helpers          src/physics/model.js
   ▼
Simulator               new Simulator(model, opts) or runMission(model, opts)       src/sim/simulator.js
   ├─ plant (optionally a perturbed copy; faults from src/sim/faults.js)
   ├─ SensorModel (noise, delay, navigation-estimate errors)
   ├─ FlightController (src/control/*): sees only sensor outputs and its own nominal model
   └─ MissionSequencer (src/sim/mission.js)
   ▼
log (50 Hz) + summary() → result status
   ▼
analysis                trim, performance, trade study, requirements, campaigns     src/analysis/*
   ▼
UI / scripts            the browser app (src/ui) and the CLIs (scripts/) drive all of the above
```

The controller loop inside each control tick is: mission sequencer → mode manager → outer loops (hover or airplane) → attitude law → INDI increment → WLS allocation → actuators → plant → sensors → back to the controller ([CONTROL.md](CONTROL.md) §1).

### 5.3 Numerics

- RK4 integration with a **2 ms** physics step (500 Hz). The controller runs at **250 Hz** and the log at **50 Hz** (`SIM_DEFAULTS` in `src/sim/simulator.js`).
- Energies converge to within 0.15 % at the 2 ms step ([verification/convergence.md](verification/convergence.md)).
- Runs are deterministic: turbulence and sensor noise come from seeded generators, so the same seeds give bit-identical results. Turbulence is the same function of time for any step size.

### 5.4 Frames and units

Full table: [SPEC.md §0](SPEC.md#0-conventions).
- **SI units everywhere in code** (m, kg, s, N, rad, W, V, A). Angles are stored in radians; the UI converts to degrees and other display units (`src/ui/format.js`).
- **World frame NED** (x north, y east, z down; the ground is z = 0, altitude h = −z). **Body frame FRD** (x forward, y right wing, z down).
- **Body origin** O is the CG with every servo at zero. The simulation state is the **instantaneous** CG, which moves when nacelles tilt.
- **Design ("datum") frame:** preset positions are measured from the wing-root quarter-chord point on the centreline, with body axes. The builder converts them.
- Quaternions are `[w, x, y, z]`, body to world. Euler angles are ZYX (roll, pitch, yaw).
- `transition.tiltRate` is a **fraction of the tilt travel per second**, not rad/s.
- Wind directions are the direction the wind comes **from** (0° = north = head wind on the default northbound track).

### 5.5 Result-status vocabulary

**Run status.** Every closed-loop run gets one status. The first that applies wins, in this order (`RESULT_STATUSES` in `src/sim/simulator.js`):

| Status (short tag) | Meaning |
|---|---|
| `numerical-failure` (NUMERIC) | the numbers broke (for example a quaternion norm drift); not a valid prediction |
| `solver-nonconvergence` (SOLVER) | an internal solver did not converge; not a valid prediction |
| `invalid-model-domain` (DOMAIN) | the run left the rotor model's validated domain (time-averaged vortex-ring exposure, off-table, tip Mach above 0.70) |
| `mission-fail` (FAIL) | a mission criterion failed (crash, hard landing, altitude loss, ±2.5 g, gust hold, …) |
| `operational-limit-violation` (LIMIT) | a limit was broken: battery current, voltage or temperature, a servo overload, a prop strike |
| `pass` (PASS) | none of the above |

- A run whose only problem is DOMAIN ("DOMAIN-only") is counted **both ways**. A decision that changes between the two counts reads **"not established (model domain)"** (lead decision D-G1).
- `Simulator.summary().resultStatus` says `ok` where the full status would say `pass`, because the mission criteria are applied only in `scripts/validate.js` (`evaluateRun`, `LIMITS`).
- A FAIL tag can hide a limit violation: `validate.js` then shows "+ LIMIT"; other code must read `reasons` or use `scoreRun`.

**Other vocabularies.**
- **Trim status:** `feasible`, `infeasible` (a bound or an electrical limit is active) or `not-converged` (`src/analysis/trim.js`).
- **Requirement grade:** `pass`, `warn`, `fail` or `n/a` (`checkRequirements`).
- **Campaign decisions** (three-design comparison): **decisive** (the pre-registered rule separates the designs and the decision holds both ways under D-G1), **tie**, **not established (model domain)**.
- **Placement verdicts** (each variant against `ref`): **tie** (|Δ| < 1 % or the 90 % interval includes zero), **small better / small worse** (1–3 %), **better / worse** (more than 3 %), **inconclusive** (flown and uncertainty results disagree), **not established (model domain)**, **pending** (no uncertainty result yet; none remain).
- **Document status** (top of each file): **current**, **historical** (kept as the record; numbers superseded), **generated** (written by a script; do not edit by hand).

### 5.6 Provenance and freshness

Every generated result file records the git commit and a SHA-256 hash of the code that made it.
- `node scripts/validate.js --check` compares the stored hash of the validation matrices with the code on disk (exit 0 fresh, 3 stale). **On `4fc7756` it exits 3.** This is a known, harmless case: the placement study changed eight hashed files with extensions that are off for the presets, and spot checks reproduce the stored values exactly ([VALIDATION.md](VALIDATION.md#freshness-at-4fc7756)).
- The campaigns cache each run under a key that includes a **code tag** (section 8.4). A physics or control change changes the tag, so the next campaign run flies everything again.

### 5.7 The browser app in one paragraph

`index.html` loads `src/ui/main.js`, which imports the real modules (and falls back to `src/ui/mock.js` with a red banner and a "Physics: MOCK" chip if they fail). The top bar picks the design (and, for `tilt-2p2`, the motor placement); the left sidebar has the Vehicle (parameter editor), Environment and Mission tabs; the centre is the three.js view with a HUD and, under it, a dock of live charts; the right sidebar holds the readouts, the mission-result card, the phase / energy table and the event log. The Analysis tab runs the power curve, transition corridor, trade study and requirement checks in a Web Worker. State lives in the URL hash (`#preset=…&placement=…&view=analysis`) and in `localStorage` keys starting with `sky3:`. How to use it: [README](../README.md#using-the-simulator); details: [SPEC.md §7](SPEC.md#7-ui-srcui-indexhtml).

---

## 6. Document map

Status words: **current** (describes the code and results as they are), **historical** (kept as the record; superseded), **generated** (rewritten by a script).

**Start here**

| Document | Status | What it is for |
|---|---|---|
| [README.md](../README.md) | current | public front page: quick start, using the app, presets, command-line tools |
| [PROJECT_GUIDE.md](PROJECT_GUIDE.md) | current | this guide |
| [CLAUDE.md](../CLAUDE.md), [AGENTS.md](../AGENTS.md) | current | operating rules for coding agents |

**Reports (the design decision)**

| Document | Status | What it is for |
|---|---|---|
| [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) ([PDF](DESIGN_COMPARISON_UPDATED_PHYSICS.pdf)) | current | the three-design comparison on the audited physics (campaign-3) |
| [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) ([PDF](MOTOR_PLACEMENT_STUDY.pdf)) | current (final) | ten motor placements of tilt-2p2: performance, structures, manufacturability |
| [TRADE_STUDY.md](TRADE_STUDY.md) | current | the seven-preset trade study: method, results, compliance matrix, decision guide |
| [DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md) | historical, superseded | the first three-design comparison (campaign-2, pre-audit physics) |

**References for the model**

| Document | Status | What it is for |
|---|---|---|
| [SPEC.md](SPEC.md) | current | conventions, module interfaces, vehicle data model, presets, placements, parameter schema, UI; §3.5 how to add a preset, placement or parameter |
| [PHYSICS.md](PHYSICS.md) | current | the plant: every model, its equations, sources, tests and limits (§14) |
| [CONTROL.md](CONTROL.md) | current | the flight controller, sensors, missions, run classification, tuning |
| [VALIDATION.md](VALIDATION.md) | current | test suite, closed-loop mission matrix, every remaining failure, how to reproduce |
| [AUTONOMY_SIM.md](AUTONOMY_SIM.md) | current | autonomy simulator: raw sensors, mission maps, in-process controllers, PX4 SITL, CAD parts from the drone-com CG calculator, thermal network, flown loads (all opt-in) |
| [CAD_AND_SUGGESTIONS.md](CAD_AND_SUGGESTIONS.md) | current | STL/OBJ mass properties, the configuration-suggestion rules and the CG placement optimizer |
| [PX4_TILTROTOR.md](PX4_TILTROTOR.md) | current | the opt-in PX4 tiltrotor front-transition patch (`px4/patches/`): design and before/after SITL results |
| [PARAMETER_SET.md](PARAMETER_SET.md) | decision record (values current) | the best-estimate parameter set, decision D-G2, and its review |
| [PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md) | current, generated | every uncertain input with range, source and correlation scope |
| [DRAG_BUDGET.md](DRAG_BUDGET.md) | current, generated | item-by-item cruise drag and power budget of the three main designs |
| [PHYSICS_AUDIT.md](PHYSICS_AUDIT.md) | historical | the external audit as received (findings F01–F29) |
| [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md) | historical, with current status in §0.6 | what was done about each finding |

**Study data folders**

| Folder | Status | What it holds |
|---|---|---|
| [campaign-updated/](campaign-updated/README.md) | current | campaign-3: README (method on today's code), [CHANGES.md](campaign-updated/CHANGES.md) (why each old verdict changed; as-run record), [probe.md](campaign-updated/probe.md) (tailsitter tuning probe, not scored), generated `summary.md`, `tables.md`, `figures/`, `results.jsonl` |
| [campaign/](campaign/README.md) | historical | campaign-2 results and probe-1 (reproducible only on `0e6c1bb`). Its README's method and decision rules still apply to campaign-3 |
| [placement-study/](placement-study/README.md) | current (final record) | README = file map and regeneration order; [PLAN.md](placement-study/PLAN.md) = pre-registration with deviations D1–D6; `campaign/`, `results/`, `structures.*`, `manufacturability.*`, `figures/` |
| [uncertainty/](uncertainty/README.md) | current | paired uncertainty study of the three main designs; `results.md` / `.json` generated |
| [trade-study/](trade-study/results.md) | current, generated | trade-study output (`results.md`, `results.json`) |
| [validation/](validation/mission-matrix.md) | current, generated | seed-0 mission matrix and the four-seed sweep ([robustness-seeds.md](validation/robustness-seeds.md)); STALE by hash but reproducing (section 5.6) |
| [verification/](verification/convergence.md) | current | [convergence](verification/convergence.md), [control authority](verification/control-authority.md), [cruise control](verification/cruise-control.md), [lifting line](verification/lifting-line.md) |
| [research/](research/01-rotor-motor-battery.md) | historical | the six research notes of 2026-12-21 (rotor/motor/battery, aero/atmosphere/wind, control/transition, configuration survey, sizing with `05-sizing-calc.py`, verification plan) |

Two placement-study outputs, `results/performance.md` and `results/hypotheses.md`, have no status note on purpose: `tests/placement-performance.test.js` compares them byte for byte with a fresh regeneration.

---

## 7. How to do common tasks

Run everything from the repository root with **Node 22**. Times were measured on the project's 4-core machine; expect up to twice as long when other jobs share it.

### 7.1 Run the app

| Goal | Command | Notes |
|---|---|---|
| Develop | `npm start`, then open <http://localhost:8080> | `node scripts/serve.js 9000` or `PORT=9000 npm start` for another port (`PORT` wins if both are given) |
| Use offline | open `dist/sky3-evtol-sim.html` | one self-contained file; rebuild it after any change (section 7.6) |
| Debug in the browser console | `window.sky3` | for example `sky3.trimCheck(17)`, `sky3.designText()` |
| Screenshots or scripted use | `SMOKE_OUT=<scratch-folder> node scripts/ui-smoke.js` | saves screenshots of the app; in your own Playwright script, wait until `window.sky3 && window.sky3.sim && !document.querySelector('#boot')` is true (as `ui-smoke.js` does), and check that no "Physics: MOCK" chip is shown |

### 7.2 Run the tests

- `npm test`: 826 tests in 76 files. About **4 min** on an idle 4-core machine, 6–7 min when the machine is shared. The slowest single test (a tilt-2p2 delivery mission) takes about 30–40 s on an idle machine and up to 3 min when the machine is shared.
- One file: `node --test tests/vehicle.test.js`.
- The golden test in `tests/integration.test.js` re-flies one matrix cell and must reproduce `docs/validation/mission-matrix.json` exactly. A physics or control change that moves results fails it until the matrix is regenerated.

### 7.3 Fly one mission from the command line

```sh
node scripts/run-mission.js tilt-2p2 transition-test                      # about 11 s; prints the phase table
node scripts/run-mission.js tilt-2p2@low-boom circuit --wind 6.5 --winddir 180   # a placement variant in tail wind, about 18 s
```

Options: `--wind` (m/s), `--winddir` (from-direction in degrees, default 90), `--gust` (m/s), `--temp` (°C), `--cruise` (m/s), `--cruiseTime` (s, default 30), `--maxTime` (s, default 300), `--sensors realistic|ideal|degraded`, `--csv out.csv`, `--trace`; the first argument may be `all`. Caveats ([CONTROL.md](CONTROL.md) §12): the `--cruiseTime 30` default replaces each mission's own cruise length (so `endurance-sample` flies 30 s unless you pass `--cruiseTime 600`), and the `--maxTime 300` default cuts off the longer plan missions (raise it for `delivery` or `inspection`). It prints no result status (use `validate.js` for that) and has no `--help`.

Reading its last line: `finished=true crashed=false` means the mission ran to the end without a crash; it is **not** a full pass, because the mission criteria are applied only by `validate.js`. `total … Wh` is the battery energy used. `nz a..b (airborne c..d)` is the body load factor in g: the first range includes gear contact (for example the touchdown spike), the airborne range does not. The ±2.5 g mission criterion uses the airborne values, so `nz 0.13..2.54 (airborne 0.74..1.39)` is within it.

Mission types: `transition-test`, `hover-gust`, `circuit`, `endurance-sample`, `delivery`, `inspection`, `go-around`, `survey`, `hover-endurance` (plus `manual`). An unknown name silently flies `transition-test`. [CONTROL.md](CONTROL.md) §14.1 explains each.

### 7.4 Validate (closed-loop mission matrix)

| Job | Command | Time |
|---|---|---|
| Freshness check (runs nothing) | `node scripts/validate.js --check` | under 1 s; exits 3 on `4fc7756` (section 5.6) |
| One cell, nothing written | `node scripts/validate.js tilt-2p2 --cases calm --no-write --workers 1` | about 12 s |
| Seed-0 matrix (7 presets × 15 cases) | `node scripts/validate.js all --workers 2` | 610 s recorded |
| Four-seed sweep | `node scripts/validate.js all --seeds 0,5,9,13 --workers 2` | 1754 s recorded |

`validate.js` overwrites `docs/validation/` unless you pass `--no-write` or `--out DIR`. It has **no `--help`**: an unknown flag is ignored and the full matrix runs. It exits non-zero when any run fails, which the current matrix does. Cases, criteria and statuses: [VALIDATION.md](VALIDATION.md) §2.

### 7.5 Run the studies

| Study | Command | Time, workers, cache |
|---|---|---|
| Trade study, quick (trim only) | `node scripts/trade-study.js --quick --no-write --workers 2` | about 16 s |
| Trade study, full | `node scripts/trade-study.js --workers 2` | 674 s recorded. Run the seed sweep first: the study reads `robustness-seeds.json` and drops `transitionRobustness` when it is stale (or pass `--allow-stale-validation`) |
| Three-design campaign: plan only | `node scripts/campaign.js --list` | instant; prints 2,923 first-stage runs plus 2 stage-2 plan flights, and the CPU estimate. The committed `results.jsonl` holds 2,924 records (2,921 first-stage runs and 3 plan records) |
| Three-design campaign: full | `node scripts/campaign.js --workers 3` | about 2 h 23 min on 3 workers (recorded). Default 2 workers, `--out docs/campaign-updated`, cache `.campaign-cache/`. On today's code the tag differs from the committed results, so every run is flown again |
| Campaign report from committed results | `node scripts/campaign-report.js --in docs/campaign-updated` | under 1 s; rebuilds `tables.md` and the generated figures byte-identically |
| Placement campaign: plan only | `node scripts/placement-campaign.js --list --cuts none --workers 3` | about 1 s |
| Placement campaign and outputs | see [placement-study/README.md](placement-study/README.md#regenerate-in-order) | about 20 core-hours without a cache (about 7 h on 3 workers); the uncertainty run is 3 h 44 min on 1 worker |
| Uncertainty study (three designs) | `node scripts/uncertainty-study.js --draws 512 --workers 2` | about 16 min (985 s recorded); the default is 256 draws, the committed results use 512. Smoke test: `--quick --draws 4 --no-write` (about 19 s) |
| Key trim metrics | `node scripts/physics-metrics.js main` (or `all`, or ids such as `tilt-2p2@ref`) | about 7 s (`all` about 11 s) |

Autonomy tools (all write only where `--out`/`--csv` say, never into `docs/`): `node scripts/px4-sitl.js airframe|run|plan` (PX4 SITL), `node scripts/parts.js export|report|params` (CAD parts), `node scripts/thermal-study.js` (temperatures) and `node scripts/flown-loads.js` (flown loads, about 30 s for the Stanford map). `px4-sitl.js` with no command prints its header; none of the four has a `--help` flag (an unknown flag is ignored and the script runs, which writes nothing unless `--out`, `--csv` or `--px4` is given). Flags and outputs: [AUTONOMY_SIM.md](AUTONOMY_SIM.md) and the README command table.

`--help` is safe on `trade-study.js`, `campaign.js`, `campaign-probe.js`, `uncertainty-study.js`, `authority.js`, `drag-budget.js`, `placement-campaign.js`, `placement-carry-over.js`, `placement-verdicts.js` and `placement-figures.js`. It is **not** safe on the others (section 7.7).

### 7.6 Regenerate each study's outputs

Every generated file names the script that writes it. Never edit a generated file by hand; change the script or the inputs and regenerate.

| Output | Command | Time |
|---|---|---|
| `docs/validation/*` | `validate.js` (section 7.4) | 10–30 min |
| `docs/trade-study/*` | `trade-study.js --workers 2` after the seed sweep | about 11 min |
| `docs/uncertainty/results.*` | `uncertainty-study.js --draws 512 --workers 2` (also rewrites `PARAMETER_REGISTRY.md`, see below) | about 16 min |
| `docs/PARAMETER_REGISTRY.md` | `node scripts/uncertainty-study.js --registry-only`, **then** `node scripts/placement-campaign.js --registry` | seconds; the first command drops the placement section, the second puts it back |
| `docs/DRAG_BUDGET.md`, `docs/verification/lifting-line.md` | `node scripts/drag-budget.js` | about 16 s; rewrites both files completely |
| `docs/verification/convergence.*` | `node scripts/convergence.js --workers 2` | 12–17 min; quick check without writing: `--sections step --designs tilt-2p2 --cases calm --dts 2 --workers 1 --no-write` (about 13 s) |
| `docs/verification/control-authority.*` | `node scripts/authority.js` | under a minute (2–8 s per design; one design measured at 10 s including start-up) |
| `docs/verification/cruise-control.*` | `node scripts/fw-control-check.js all --workers 2 --compare on --out docs/verification` | several minutes; one preset, cruise only, nothing written: `node scripts/fw-control-check.js tilt-2p2 --scenarios cruise --workers 1 --quiet` (about 7 s) |
| `docs/campaign-updated/*` | `campaign.js`, then `campaign-report.js`, then `campaign-probe.js --workers 3 --out docs/campaign-updated` | hours ([campaign-updated/README.md](campaign-updated/README.md)) |
| `docs/placement-study/*` | the ordered list in [placement-study/README.md](placement-study/README.md#regenerate-in-order) | hours without the cache |
| report PDFs | section 7.8 | about 1 s per short document |

The hand-written status notes at the top of generated Markdown files are lost when the file is regenerated. Add them back.

### 7.7 Scripts whose `--help` is not safe

These have no `--help`. An unknown flag is ignored and the script runs:
- `validate.js` (full matrix; overwrites `docs/validation/`), `convergence.js` (full study; overwrites its outputs), `fw-control-check.js` (flies all 7 presets), `run-mission.js`, `physics-metrics.js`, `campaign-report.js` (regenerates in place), `placement-deltas.js` (prints all deltas; harmless).
- `placement-flown-loads.js` and `structures.js` run and **overwrite committed placement outputs**. `placement-performance/generate.mjs` regenerates its outputs. `placement-gear-sensitivity.js` rejects `--help` with an error.
- `bundle.js` rebuilds `dist/sky3-evtol-sim.html`. `serve.js` takes `--help` as the port number: it stops with a bad-port error, or starts the server if `PORT` is set. `ui-smoke.js` runs the whole smoke test.

Read the usage comment at the top of each script instead.

### 7.8 Build the single file and export a PDF

- **Bundle:** `npm run bundle` (same as `node scripts/bundle.js`) writes `dist/sky3-evtol-sim.html` in under 1 s. Options: `--out FILE`, `--strip`, `--keep-worker-comments` (the embedded worker program is comment-stripped by default), `--artifact` (a build for sandboxed hosts that shows export text to copy instead of downloading). The file is 3,914 KiB (about 3.82 MiB) of a 4 MiB limit. No test checks that the committed copy matches the sources, so **rebuild it after any change to `src/`, `index.html` or `vendor/`**.
- **Browser smoke test:** `node scripts/ui-smoke.js` (90 checks; starts its own server), `--bundle` (97 checks against the single file) or `--views-only` (the Build and Autonomy views and the layout checks only). Needs Playwright and Chromium. Its frame-gap check is timing-sensitive, so run it on an otherwise idle machine.
- **PDF:** `node scripts/md-to-pdf.js docs/MOTOR_PLACEMENT_STUDY.md docs/MOTOR_PLACEMENT_STUDY.pdf`. Needs Playwright and Chromium (`--html out.html` writes the HTML if they are missing). Relative links become links to the project's GitHub repository; pass `--repo-url URL` for a fork. Other options: `--paper Letter|A4`, `--meta "line under the title"`.
- **If a script says Playwright is not installed:** Playwright must be resolvable by `require()`. If it is installed globally, prefix the command with `NODE_PATH=$(npm root -g)`, for example `NODE_PATH=$(npm root -g) node scripts/md-to-pdf.js docs/X.md docs/X.pdf`. Otherwise install it outside the repository; never add it to `package.json`. The same applies to `ui-smoke.js`.

### 7.9 Add something

| To add | Where | Read |
|---|---|---|
| a preset | `src/vehicle/presets.js`, `schema.js`, `src/ui/panels.js`; tests and scripts that count 7 presets; regenerate matrices and the trade study | [SPEC.md §3.5](SPEC.md#35-how-to-add-a-preset-a-placement-variant-or-a-parameter) |
| a placement variant | `src/vehicle/placements.js` (entry, id list, frozen rule results); tests that list ids and count 11 | [SPEC.md §3.5](SPEC.md#35-how-to-add-a-preset-a-placement-variant-or-a-parameter), [placement-study/README.md](placement-study/README.md) |
| a new value for an existing preset (motor KV, battery size, a weighed mass) | the preset's entry in `src/vehicle/presets.js`; the shared `MOTORS`, `PROPS` and `P45B` tables change every preset that uses them; re-balance `battery.x`; expect the placement and golden tests to fail (section 8.8) | [SPEC.md §3.5](SPEC.md#35-how-to-add-a-preset-a-placement-variant-or-a-parameter), "Changing a value of an existing preset" |
| a parameter | builder default (read with `??`), preset values, a `schema.js` entry; re-freeze placements if a tilt-2p2 value moved; registry entry if it is uncertain | [SPEC.md §3.5](SPEC.md#35-how-to-add-a-preset-a-placement-variant-or-a-parameter) |
| a requirement check | `checkRequirements` in `src/analysis/requirements.js` (one row per id, `n/a` with a note when an input is missing); thresholds in `REQ` and the hard-fail rules in `hardFailures` (`src/analysis/tradestudy.js`); tests in `tests/analysis.test.js`. The Analysis tab and the trade study pick it up | [TRADE_STUDY.md](TRADE_STUDY.md#compliance-matrix) |
| a mission criterion or run status | `LIMITS` and `evaluateRun` in `scripts/validate.js`; `resultChecks` and `RESULT_LIMITS` in `src/sim/simulator.js`. This changes every result hash and campaign tag | [VALIDATION.md](VALIDATION.md) §2.3–§2.4 |
| a test | `tests/<topic>.test.js` with `node:test` and `node:assert/strict`; fixed seeds; prefer analytic or trim checks over long flights | [VALIDATION.md](VALIDATION.md) §1 |

---

## 8. Study discipline: how results are kept valid

The studies here are meant to inform a real design decision, so they follow rules that keep them honest. Keep these rules when you run or extend a study.

### 8.1 Pre-registration

Before any study flight, the study's selection, fairness rules, hypotheses and **decision rules** are written down and committed. The placement study's [PLAN.md](placement-study/PLAN.md) was committed in `19ed725` (2026-12-23), before the placement registry existed. The campaign method and decision rules are in [campaign/README.md](campaign/README.md). The pre-registered text is never rewritten.

### 8.2 Decision rules

Each comparison row is decided by a fixed rule, not by judgement after seeing the data:
- **Three-design campaign:** energy, power, endurance and range differ when they are more than 3 % apart; pass rates when their 95 % Wilson intervals do not overlap; continuous robustness metrics at more than 25 % with disjoint seed spreads; envelopes at 2 grid steps (or 1 step with disjoint intervals).
- **Placement study:** each variant against `ref` on the same seeds; the verdict words of section 5.5; energy verdicts also need the paired 90 % uncertainty interval to exclude zero.
- **Model domain:** every decision is checked with DOMAIN-only runs counted as passes and as failures (D-G1). If it changes, it reads "not established (model domain)".

### 8.3 Deviations are labelled

Anything decided after the first study flight goes into a dated **Deviations** section (PLAN.md D1–D6), marked *pre-flight*, *during the flights* or *post-hoc*. Analyses that were not pre-registered are labelled as such: "reported, not scored", "exploratory", "never scored" (for example the two composite placements). There are five lead decisions on the audit: D-G1, D-G1b, D-G2, D-G7 and D-G17. Each is named after the audit gap (G1–G22) it settles. They are listed in [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md) §0.1; the gaps themselves are in §7.2.

### 8.4 No aggregate winner

Rows are not weighted against each other, and no report sums them into one score. The scorecards show each design's rows; the team weighs them. The browser's trade study does let you weight criteria, but that is a tool for the team, not a study verdict.

### 8.5 Same seeds, paired uncertainty

Designs are flown on **common random numbers** (the same turbulence and sensor seeds), so differences are not seed noise. The uncertainty studies draw shared inputs once per draw for all designs (paired Latin hypercube), so the interval is for the *difference* between designs.

### 8.6 Cache tags and carry-over

- Each campaign run is stored in `.campaign-cache/` (git-ignored) under a key = hash(code tag, run spec).
- **Three-design campaign tag:** `campaign-3-<12 hex>`, a hash of every `.js` file in `src/core`, `src/physics`, `src/vehicle`, `src/control`, `src/sim` and `src/analysis` (except `src/analysis/campaign.js`) plus `scripts/validate.js`. The committed results carry `campaign-3-ff53b23bee4c`; today's code gives `campaign-3-eada2d70ce1d`.
- **Placement tag:** `placement-1-<code hash>-<executor hash>`, from the import closure of `src/analysis/campaign.js` and `scripts/validate.js`. Today's code and the committed summary both read `placement-1-0ae9802759b9-10d0fb22`.
- A physics, control, vehicle or analysis change therefore invalidates the cache and forces a full re-fly. That is intended.
- **Carry-over** (`scripts/placement-carry-over.js`) copies records to a new tag without flying them. It is allowed only with a code-path proof that the change cannot reach those runs **and** a bit-identity sample. For the swirl fix that was 60 cells and 13,295 values with 0 differences. It is not a shortcut after an ordinary physics change.

### 8.7 Records are not rewritten

As-run records (research notes, the external audit, PLAN.md, finished reports' results, generated outputs) are kept as written. Corrections go in a short dated note at the top, or in a new document. Results are regenerated with the named script, never edited.

**Never edit these by hand** (regenerate them with the script in section 7.6, or as stated):
- `docs/validation/*`, `docs/trade-study/*`, `docs/uncertainty/results.*`, `docs/verification/*` (convergence, control authority, cruise control, lifting line). `convergence.md` is the one exception that keeps hand-written text outside its generated markers.
- `docs/PARAMETER_REGISTRY.md` and `docs/DRAG_BUDGET.md` (apart from the status note at the top, which is lost on regeneration).
- In `docs/campaign-updated/` and `docs/campaign/`: `results.jsonl`, `summary.*`, `tables.md`, `figures/`, `probe.json` and the generated block of `probe.md` (its pre-registration text above the block is a hand-written record). The READMEs and `CHANGES.md` are hand-written.
- In `docs/placement-study/`: every file except the hand-written records listed in its [README](placement-study/README.md#kinds-of-file) (PLAN.md, `results/swirl-fix.*`, the composite README, `composites.json`, `registry.patch` and the `figures/ui-*.png` screenshots).
- `dist/sky3-evtol-sim.html`: rebuild it with `npm run bundle`.
- `vendor/`: the vendored three.js r160. Replace it only as a whole, with its licence.

JSON, JSONL and SVG outputs carry no header naming their generator; the [placement-study README](placement-study/README.md#file-map) and section 7.6 name it.

### 8.8 When the main design changes after a finished study

The finished studies were flown on today's `tilt-2p2`. Two tests tie the current code to the committed placement-study outputs: `tests/placements.test.js` re-runs the CG, tail and strike-free rules and compares them with the frozen numbers in `src/vehicle/placements.js`, and `tests/placement-performance.test.js` re-trims every placement design and compares the result byte for byte with `results/performance.*` and `results/hypotheses.*`. The golden test in `tests/integration.test.js` does the same for one `tilt-2p2` cell of the validation matrix. So any change to a `tilt-2p2` value (for example a new motor or battery after weighing real parts) makes `npm test` fail.

There are only these ways forward; which one is a **team (lead) decision**:
1. **Re-run the study.** Regenerate the placement study in the order of its [README](placement-study/README.md#regenerate-in-order) (about 20 core-hours without a cache, about 7 h on 3 workers), re-freeze the placement rules and log a dated deviation in PLAN.md. The report's numbers then need a new edition.
2. **Keep the study as the record of the old design.** Change the lock tests in a deliberate, documented code change: for example, let the placement designs build from a frozen copy of the `tilt-2p2` parameters of `4fc7756` (where the study was made) instead of the live preset, or limit the lock tests to that copy. Then add a status note to the report saying that its numbers are for the earlier `tilt-2p2`.

There is no other path today: the committed outputs cannot simply be edited to match, and the placement campaign cannot re-aggregate from the committed `results.jsonl` without its cache (section 10.3). The validation matrix, by contrast, is regenerated as part of any physics or preset change (section 7.4).

---

## 9. Known limitations and model caveats

The full lists are in [PHYSICS.md §14](PHYSICS.md#14-fidelity-and-limitations), [CONTROL.md §13](CONTROL.md#13-tests-results-and-limits), [VALIDATION.md](VALIDATION.md) §6 and each report's limitations section. The ones that matter most for the design decision:

- **No hardware validation.** Prop maps come from blade-element theory with assumed geometry (checked against published static data to ±15 %); motor constants, drag build-up and masses are estimates; the parameter evidence behind D-G2 is preliminary.
- **Rotors:** no rotor–rotor or rotor–wing interference beyond a registry range; the vortex-ring state is a mean curve (time in it is gated as DOMAIN instead); no dynamic inflow; swirl only as the optional E10 sensitivity, which can be off by up to about 2× in edgewise flow.
- **Wing:** strip theory; roll damping and aileron power read about 19 % high at aspect ratio 8. The dynamic-stall and flap-stall constants are uncalibrated, and they decide part of the tailsitter's result.
- **Trim:** isolated speeds in the transition-onset corridor have several equilibria; trim returns the cheapest one it finds.
- **Structure:** rigid airframe; no flexibility, fatigue, backlash or servo compliance. The placement study's structures are preliminary sizing, not clearance to fly.
- **Controller:** custom INDI design, not PX4 / ArduPilot; no sideslip loop and no hover wind estimate; the fixed-wing entry can reach about 2.4 g; the tilt-wing back transition stalls in most cases. Protections were tuned against the matrix failures, and four seeds is a small sample.
- **Faults:** injected into the plant only; there is no fault detection or fault-tolerant allocation.
- **Environment and ground:** uniform wind over the airframe, no wing ground effect, flat rigid ground with point contacts. Landing descent rate is fixed at 1 m/s; a different landing profile might move tilt-2p2 and the quadplane out of the vortex-ring band.
- **Battery:** no RC relaxation, ageing or cell imbalance, and no pulse rating for the P45B (the enforced limit is the 45 A per cell continuous rating; tilt-2p2 hover draws 39.2 A per cell).

---

## 10. Open questions and suggested next steps

### 10.1 Hardware measurements the reports ask for

In the reports' priority order ([DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) §2.4, [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) §3.2, [TRADE_STUDY.md](TRADE_STUDY.md#decision-guide)):
1. **Thrust stand:** static thrust, current and rpm of the real motors, ESCs and props on the real pack, and a 4-wire winding-resistance measurement. The winding resistance alone moved three T/W verdicts.
2. **Forward-flight prop data** (wind tunnel, vehicle-mounted rig or flight logs).
3. **Weighed parts** as they are built: the T/W ≥ 1.8 margin is small or negative for every design.
4. **Pack tests:** internal resistance against temperature and charge, a pulse rating, a cool-down curve in the bay.
5. **Airframe and gear drag:** glide or steady-cruise power tests with a calibrated airspeed sensor; faired gear legs that meet the 0.0025 m² budget.
6. **Tilt mechanism:** a mechanical tilt stop at the flown servo limit, the tilt-servo holding stiffness and backlash on the bench, a larger tilt servo, a front-boom clamp proof test.
7. **Before choosing a placement variant:** a bench test of the 18×11 prop (`short-pods`), a pusher-wake loss test and the other checks listed for `swap-pusher`.

### 10.2 Simulation work that would help

- A **landing-profile study** (descent rate and approach attitude in wind) or a validated vortex-ring model, so that wind comparisons can be ranked at all.
- **Regenerate the validation matrices** (`validate.js` matrix and seed sweep) so that `--check` reads FRESH again; then the trade study can be re-run without `--allow-stale-validation`.
- Fault detection and fault-tolerant control, if rotor-failure tolerance becomes a requirement.
- The tailsitter's back transition in wind and a heading strategy against climb-aways, if the tailsitter stays in consideration.
- Team decisions on the open requirement items of section 2.3.

### 10.3 Known tooling issues (not fixed)

The documentation review of 2026-12-26 changed no code. It found these issues; each is a candidate for a small code change:
- Scripts without a safe `--help` (section 7.7); `placement-campaign.js --help` also prints its first `import` line.
- `drag-budget.js` rewrites its two documents completely, and `uncertainty-study.js` (full run or `--registry-only`) rewrites `PARAMETER_REGISTRY.md` without the placement section.
- No test checks that `dist/sky3-evtol-sim.html` matches the sources.
- Requirement thresholds live in several places (section 2.3).
- The `campaign.js` header says any criteria change invalidates the cache, but `src/analysis/campaign.js` (which holds the criteria) is excluded from the tag.
- `authority.js` writes its own provenance, so `checkStale` always calls `control-authority.json` stale.
- `run-mission.js` defaults to a 300 s time limit and a 30 s cruise, which override the missions' own values; `fw-control-check.js --sensors` accepts only `ideal`.
- The telemetry CSV file name does not include the motor placement.
- `placement-campaign.js --quick` writes to `docs/placement-study/campaign/quick/`, which is not git-ignored.
- The placement campaign cannot re-aggregate from the committed `results.jsonl`; it reads only the (git-ignored) cache.
- There is no committed placement freeze script (SPEC §3.5 has a one-liner).
- Stale code comments: the tailsitter transition header in `src/control/vtol.js`, the swirl comment in `src/physics/rotor.js` (mixes the rotor and fin speeds), the `tiltRate` comment in `src/vehicle/presets.js`, the normalisation comment in `src/ui/analysisView.js`, the `docs/campaign/` mention in `scripts/uncertainty-study.js`, the `--out docs/campaign` claim in `scripts/campaign-probe.js`, dated process instructions in the `placement-verdicts.js` help text.
- `setBatteryCurrentHint` in `src/physics/model.js` does nothing, but `src/analysis/authority.js` (the authority screen) still calls it.

---

## 11. Glossary

| Term | Meaning |
|---|---|
| 6-DOF | six degrees of freedom: three translations and three rotations of a rigid body |
| BEMT | blade-element momentum theory: rotor thrust and torque from 2-D blade sections combined with momentum theory; the simulator precomputes rotor tables with it |
| CdA | drag area: drag coefficient × reference area (m²); drag = ½ ρ V² CdA |
| CG | centre of gravity |
| CRN | common random numbers: every design is flown with the same seeds, so a difference is not seed noise |
| D-G1, D-G1b, D-G2, D-G7, D-G17 | the five lead decisions of the audit response, each named after the audit gap it settles (D-G1 scoring both ways, D-G1b the time-averaged vortex-ring gate, D-G2 the best-estimate parameter set, D-G7 wind-estimate resets, D-G17 the flap-aware stall reference); [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md) §0.1 |
| D1–D6 | the dated deviations of the placement study's PLAN.md |
| DOMAIN-only | a run whose only problem is the rotor-model validity gate |
| Download | the downward push of a rotor's wash on the structure below it, which the rotor must lift too |
| Dryden | a standard turbulence model (MIL-F-8785C) |
| E1–E12 | the simulator extensions the placement study added (for example E1 segmented boom drag, E10 swirl, E11 structures); all off or neutral for the presets |
| ESC | electronic speed controller of a motor |
| F01–F29 | the findings of the external physics audit |
| FRD / NED | body frame (forward, right, down) / world frame (north, east, down) |
| G1–G17 (campaign) | the scenario groups of the three-design campaign (payload, mass, pack, size, speed, missions, temperature, wind transitions, hover hold, turbulence, mismatch, motor failure, …). Not the same as the audit gaps below |
| G1–G22 (audit gaps) | open items found after the physics audit ([PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md) §7.2; status in §0.2 and §0.5). The lead decisions (D-G1, D-G2, …) are named after them. Not the same as the campaign scenario groups |
| Hover thrust polygon | the region in which the CG must lie so that every rotor can share the hover load with positive thrust |
| INDI | incremental nonlinear dynamic inversion: the inner loop asks only for the change in force and moment from what the aircraft is doing now |
| L1 | the airplane-mode path-following guidance law |
| LHS | Latin hypercube sampling: a way to spread random draws evenly over every input range |
| MAC | mean aerodynamic chord of the wing; static margin and CG are quoted in % MAC |
| MC / FW | multicopter (hover) mode / fixed-wing (airplane) mode |
| MoS | margin of safety of a structural part: allowable load ÷ (1.5 × applied load) − 1, with the factor of safety 1.5. Negative means the part needs to be stronger |
| Moment-balanced T/W | the T/W at which the first rotor saturates when the rotors share the hover load so that the pitch and roll moments balance; lower than the plain static T/W |
| MTOW | maximum take-off mass (kg) |
| OCV | open-circuit voltage of the battery |
| Oswald *e* | span-efficiency factor in the induced-drag formula; in the best-estimate set 0.87 for the main wings, 0.91 for the tailsitter and 0.80 for the tandem tilt-wing |
| P / M / P+M | why a placement variant was chosen: performance, manufacturability, or both |
| Plant | the simulated aircraft that the controller flies |
| Quad-chute | an automatic abort from a transition or airplane mode back to hover mode |
| Rubric | the placement study's fixed manufacturability score (reference = 50 of 100) |
| SoC | state of charge of the battery |
| Static margin | distance from the CG to the neutral point, in % MAC; positive means stable in pitch |
| Strike-free range | the tilt range in which a tilting prop keeps at least 10 mm from every structure |
| Swirl (E10) | the rotating part of a rotor's wake; an optional model term, off by default |
| T/W | thrust-to-weight ratio; SKY3-009a asks for static T/W ≥ 1.8 |
| TECS | total energy control system: the airplane-mode speed and height loop |
| Trim | a steady flight condition in which every force and moment balances |
| VRS | vortex-ring state: a rotor descending into its own wake loses thrust unpredictably; the model gates time spent in it as DOMAIN |
| Whirl flutter | a vibration instability of a prop on a flexible mount; screened in the placement study's structures |
| Wilson interval | a confidence interval for a pass rate that behaves well for small samples and rates near 0 or 1 |
| WLS | weighted least squares allocation: turns the wanted force and moment into rotor thrusts and servo angles, trading off axes by weight when the actuators run out |
