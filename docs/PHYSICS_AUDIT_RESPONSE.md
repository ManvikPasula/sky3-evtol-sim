# Response to the physics audit (F01–F29)

**Status:** historical review record (2026-12-23), with dated updates. The **current status of every finding** is in [§0.6](#06-current-status-per-finding-2026-12-25-code-4fc7756), checked on 2026-12-25 against code `4fc7756`. §1–§8 are the review of the 2026-12-23 tree and are kept as written; where they are now out of date, a short *Update* note points to §0 or §0.6. The current model is described in [PHYSICS.md](PHYSICS.md). Section numbers of PHYSICS.md quoted in §1–§8 refer to its layout at review time.

**Audit:** [PHYSICS_AUDIT.md](PHYSICS_AUDIT.md), reviewed revision `abd93c6`.
**Code assessed:** `f834703` plus the uncommitted remediation tree as of 2026-12-23 11:40 UTC. **Nothing is committed yet.** Every claim below was checked against that tree, not copied from the engineers' reports. Where a report and the code disagree, this document gives what the code does now.
**Tests on that tree:** full `npm test` gave 554 tests, 553 pass. The one failure is the expected golden spot check: `tests/integration.test.js`, tilt-2p2 'gust' against `docs/validation/mission-matrix.json`, which has to be regenerated. One test was added after that run (§7, C1), so the suite now has 555.
**Purpose:** for each finding, this document gives the verdict, what was done, before→after evidence for the three main designs, and the disposition. It closes with the audit's exit gates and decision matrix, and a prioritised list of what is still missing before the simulator should drive the tilt-2p2 / quadplane / tailsitter-quad decision.
**Update (2026-12-23, after the lead decisions):** the reviewed tree was committed as `19ed725` (12:00 UTC). The lead decisions and most of the §7.2 gaps were then implemented on top of it (uncommitted at the time of this update). §1–§8 are kept as the review of the 11:40 tree. [§0](#0-status-after-the-lead-decisions-update) gives what has changed since, and short *Update* notes in the body point to it. [§0.5](#05-status-at-the-updated-comparison-2026-12-24) gives the status when the updated design comparison was committed.

How to read it:
- Values are listed **tilt-2p2 / quadplane / tailsitter-quad** unless stated.
- "Before" is `f834703`. Baselines are measured with `node scripts/physics-metrics.js all --fly`.
- "After" is the current tree. Per-finding numbers come from toggling one change at a time; the engineers' A/B method is named where it matters.
- **Verdicts:**
  - *confirmed*: the audit is right about the code that was reviewed.
  - *partly*: some of the claim holds and some does not.
  - *refuted*: the claim does not hold for the code.
  - *already addressed*: fixed before this work began.
- **Dispositions:**
  - *fixed*: implemented and regression-tested.
  - *quantified and documented*: the effect is measured, nothing was changed.
  - *needs hardware data*: names the measurement and points to the audit's [experiment table](PHYSICS_AUDIT.md#6-experimental-validation-campaign) as "§6 #n".
  - *deferred*: not done, with the reason.

---

## 0. Status after the lead decisions (update)

This section was added after the review, in the documentation pass that merged the engineers' paragraphs into [PHYSICS.md](PHYSICS.md), [CONTROL.md](CONTROL.md), [SPEC.md](SPEC.md) and the [README](../README.md). It was checked against the working tree of 2026-12-23, about 17:15 UTC (`19ed725` plus uncommitted changes). Numbers quoted from regenerated artefacts are as of this time and may change when those artefacts are regenerated again.

### 0.1 Lead decisions

| Decision | What it says | Where |
|---|---|---|
| **D-G1** (G1) | Flown runs are scored on `missionPass`, the pre-registered mission criteria. An operational-limit violation is not a pass. A run whose only problem is the model domain (DOMAIN only) is scored on its mission criteria. A decision row stands only if it holds with those runs counted both as pass and as fail; otherwise it reads "not established (model domain)". | `src/sim/simulator.js` `scoreRun`, `domainRobustVerdict`, `statusCounts`; PHYSICS.md §12 |
| **D-G1b** (G1) | The VRS gate uses the descent ratio time-averaged over the wake build-up time. `VRS_WAKE_REVS` = 20 rotor revolutions is gated and 50 revolutions is reported; the averaging window is at most `VRS_AVG_MAX_S` = 2 s, and the sources are cited in the code. Instantaneous VRS-band exposure and the core band (−1.5, −0.45) are diagnostics only. The landing descent rate stays 1 m/s for every design. | `simulator.js` (VRS constants and per-rotor sliding windows); PHYSICS.md §12 |
| **D-G2** (G2) | One best-estimate parameter set for every design. Oswald e is 0.87 on every main wing except the tiltwing (which keeps 0.80) and 0.91 on the tailsitter. MN501-S winding resistance follows the per-variant listing (KV300 63 mΩ, KV360 45 mΩ). The battery CG is re-balanced, with no re-sizing. `ops.extraHover` is a sensitivity only. The registry is re-centred on this set. | [PARAMETER_SET.md](PARAMETER_SET.md); `src/vehicle/presets.js`, `builder.js`; `src/analysis/uncertainty.js`; [PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md) (regenerated) |
| **D-G7** (G7) | The F24 crosswind cost is accepted as a result. Wind-estimate resets are handled PX4-style: the sensor packet carries `windResetCounter` / `windResetDelta`, and the controller shifts its airframe-force estimate by the reset step. The estimator mode is a sensitivity row. | `simulator.js` `SensorModel`; `src/control/controller.js`; CONTROL.md §2 |
| **D-G17** (G17) | The controller's stall reference (`_wingAlpha`) uses the plant's flap-dependent stall angle (`aero.flapStallAlpha`) every tick. No gains were changed. The tiltwing-tandem still fails 13 of its 15 seed-0 validation cases, and back-transition stall is among the failures in every one of them. This is reported as a result. | `controller.js`; CONTROL.md §9.2, §10 |

### 0.2 Gaps of §7.2: status now

| Gap | Status | Evidence |
|---|---|---|
| G1, G2, G7, G17 | **decided and implemented** | §0.1 |
| G3 | **partly** | `docs/validation/mission-matrix.*` regenerated with provenance (seed 0, `19ed725` plus uncommitted changes). `robustness-seeds.*` is still the pre-audit file of 2026-12-22. |
| G4 | **done** | `CAMPAIGN_VERSION` is 'campaign-3'. The back-transition-only classification now requires no limit violation and no invalid domain (`campaign.js` ≈ line 583). |
| G5 / G16 | **open; one speed-up found result-changing** | Lead rule: only result-preserving speed-ups. The trim solver's light Jacobian path is not result-preserving for the authority screen (§0.4). |
| G6 | **done** | The sensor model draws 8 + n_rotors standard normals every tick in a fixed order and uses each only where it applies (`simulator.js` ≈ line 311). |
| G8 | **fields available** | The metrics now exist (G9). The updated comparison report, `DESIGN_COMPARISON_UPDATED_PHYSICS.md`, will be written by the regeneration campaign. |
| G9 | **done** | `tradestudy.js` reports `enduranceLimitsOk`, `reserveHoverMin`, `reserveWh`, `twLanding`, `twBalancedLanding` and the landing SoC and pack temperature. `requirements.js` grades SKY3-009a at take-off and at the landing state: take-off < 1.8 fails; landing < 1.8 warns; moment-balanced landing < 1.3 fails. `physics-metrics.js` KEYS include them. |
| G10 | **done (first run)** | [docs/uncertainty/results.md](uncertainty/results.md): 512 draws, seed 26, 81 input dimensions, on the best-estimate set. Every energy and endurance pair is inconclusive. Quadplane − tilt-2p2 mission energy is +2.2 Wh nominal, 90 % interval [−17.5, +24.5] Wh, P(>0) 60 %. Conclusive pairs: tailsitter hover power below tilt-2p2, tailsitter MTOW below both, and tilt-2p2 and quadplane stall speed below the tailsitter. The `--seed 27` check is not recorded there. |
| G11 | **open** | `docs/verification/convergence.*`, `control-authority.*`, `lifting-line.md` and `docs/DRAG_BUDGET.md` are still from 00:05–00:33. Before the authority report is regenerated, the bug in §0.4 must be fixed. |
| G12 | **done** | `scripts/trade-study.js --spot-checks` re-flies the 45-min reference missions. `FLOWN_SPOT_CHECKS` is kept only as a dated record of the old physics. |
| G13 | **done** | Simulator options `initialSoc` and `packTempC`. |
| G14 | **done** | Trim restarts with a fresh local Jacobian and a longer trust-region ladder, then a projected steepest-descent step. Tolerances are unchanged. Near stall every start is trimmed and the lowest-power feasible solution is returned (`fwTrim`); `trimBranches` lists the distinct solutions. |
| G15 | **done** | CT, CQ and λ_i are interpolated in μ² in the first μ cell (`rotor.js` ≈ line 792). The hover-mode time-domain check has to be re-read from the regenerated authority report. |
| G18, G19, G20, G22 | **open** | Unchanged. CONTROL.md §13 lists the controller gaps; PHYSICS.md §14 lists the hardware data. |
| G21 | **partly** | PHYSICS.md, CONTROL.md, SPEC.md and the README are merged. `docs/VALIDATION.md` belongs to the validation regeneration. There is still no CI. |

Other changes since the review, documented in CONTROL.md §5.1–§5.2 and §11.2–§11.3:
- **Cruise policy `control.fwDiffThrust`.** Surfaces are used first in airplane mode; differential thrust engages only on a structural need or on a residual the surfaces cannot meet.
- **3-D surface animation**, with a ×3 exaggeration switch.
- **Strike-free tilt ranges.** The tilt limits are the prop-strike angle with a 10 mm margin (tilt-2p2 −15°, tilt-tri −12°, tilt-quad front −14° / rear −9°).

### 0.3 Numbers at the best-estimate parameter set

Command: `node scripts/physics-metrics.js all`, trim and budget (not flown), at 15 °C unless stated. Values are tilt-2p2 / quadplane / tailsitter-quad. The middle column is the review's "After" at the old builder values (§1.1, §2 F20).

| Metric | Review tree, old builder values | Best estimate now (D-G2) |
|---|---|---|
| MTOW (kg) | — | 8.143 / 8.160 / 7.318 |
| Hover power, trim (W) | 1091.8 / 1039.7 / 958.1 | 1117 / 1060 / 980 |
| Cruise power, trim (W) | 218.1 / 224.2 / 233.8 | 222.5 / 226.9 / 236.7 |
| Reference-mission energy (Wh) | 184.3 / 187.9 / 194.2 | 188.0 / 190.2 / 196.7 |
| Stall speed, trim (m/s) | 11.38 / 11.81 / 13.06 | 11.38 / 11.56 / 13.13 |
| Static T/W | 1.901 / 1.815 / 1.841 | 1.829 / 1.756 / 1.770 |
| Moment-balanced static T/W | — | 1.705 / 1.737 / 1.696 |
| T/W at −10 °C | 1.506 / 1.525 / 1.569 | 1.479 / 1.486 / 1.521 |
| Landing-state T/W | 1.813 / 1.726 / 1.749 | 1.745 / 1.672 / 1.683 |
| Moment-balanced landing-state T/W | 1.672 / 1.708 / 1.664 | 1.626 / 1.654 / 1.612 |
| Reserve at touchdown (hover min) | 3.2–3.8 | 3.14 / 3.34 / 3.66 |
| Endurance 15 °C (min) | 67.52 / 66.49 / 64.83 | 65.8 / 65.4 / 63.7 |
| Endurance −10 °C cold-soaked (min) | 59.65 / 58.91 / 57.46 | 57.9 / 57.7 / 56.2 |
| Parasite CdA_eq, cruise (cm²) | 149.5 / 171.6 / 138.2 | 165.1 / 186.7 / 154.8 |

- **Calm-air energy order** is unchanged (2p2 < quad < ts). The quadplane uses 1.2 % more energy than tilt-2p2 and the tailsitter 4.6 % more. The uncertainty study calls every energy pair inconclusive (§0.2, G10).
- **SKY3-009a:**
  - tilt-2p2: warn (landing-state T/W 1.745 < 1.8);
  - quadplane: fail (take-off 1.756 < 1.8);
  - tailsitter-quad: fail (take-off 1.770 < 1.8).
  
  These are results of the best-estimate set, not regressions. Per PARAMETER_SET.md §11.2, the D-G2 set lowers static T/W by 0.059–0.072 against the old builder values, and the tailsitter crosses 1.8 on the winding-resistance correction alone.
- **Seed-0 validation matrix** (`docs/validation/mission-matrix.md`, regenerated 2026-12-23 16:58):
  - 64/105 runs pass strictly;
  - 84/105 pass with DOMAIN-only runs counted as passes;
  - 87/105 meet the mission criteria.
  
  For the three main designs:
  - tilt-2p2 and quadplane: calm PASS. wind0, wind90 and gust are DOMAIN only (rotor-vrs on the time-averaged gate; mission criteria pass). The cold case is LIMIT (battery voltage floor).
  - tailsitter-quad: calm and gust PASS. wind0 FAIL (back-transition balloon 5.87 m and stall). wind90 FAIL (front transition aborted at 29.1 s on the rate check).

### 0.4 New finding: the authority screen is changed by the trim speed-up

`src/analysis/authority.js` `authorityContext` wraps the plant as `{ ...real, evaluate(...) }`, so that `evaluate` adds the d'Alembert force of an accelerating corridor point. The spread copies the unwrapped `wrench`. `src/analysis/trim.js` (line 232) builds its light Jacobian columns with `physics.wrench` when it exists. Every force column of an accelerating trim therefore carries a bias of F_w/h, and Newton fails on points that do trim.

Measured on this tree (`node scripts/authority.js --designs main`):

| | Trim-feasible, current tree | Trim-feasible, with the fix (scratch copy) |
|---|---|---|
| tilt-2p2 | 14 of 25 | 24 of 25 |
| quadplane | 19 of 24 | 23 of 24 |
| tailsitter-quad | 16 of 25 | 25 of 25 |

The fix is to wrap `wrench` in the same way. It adds the body-frame d'Alembert force to `Fbody` when the external force is non-zero. With it, the screen is bit-identical to a run without the light path, apart from provenance and timing.

The authority numbers in §2 F16, §6.1 and §7.2 G8 are from 11:50, before the light path existed. They will be replaced when `docs/verification/control-authority.*` is regenerated after the fix.

### 0.5 Status at the updated comparison (2026-12-24)

The lead-decision tree was committed as `d51dd7e` (2026-12-24, 01:21 UTC). This table was checked on the tree committed with the updated comparison, which changes nothing under `src/` or in `scripts/validate.js` relative to `d51dd7e`. It supersedes the matching rows of §0.2 and of the §6 exit gates.

| Item | Status | Evidence |
|---|---|---|
| G3 | **done** | `docs/validation/robustness-seeds.*` regenerated (seeds 0 / 5 / 9 / 13, 420 runs): 248/420 strict PASS, 334/420 with the DOMAIN-only runs counted as passes, 344/420 on the mission criteria ([VALIDATION.md](VALIDATION.md)). |
| G5 / G16 | **done** | Result-preserving speed-ups are in `d51dd7e`. The §0.4 regression is fixed: `authorityContext` wraps `wrench` with the same d'Alembert force. |
| G8 | **done** | Campaign-3 was flown on the audited physics and the best-estimate set: 2,924 runs in 17 groups ([campaign-updated/](campaign-updated/README.md)). The comparison is [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) ([PDF](DESIGN_COMPARISON_UPDATED_PHYSICS.pdf)). |
| G11 | **done** | `docs/verification/convergence.*`, `control-authority.*`, `lifting-line.md`, `cruise-control.*` and `docs/DRAG_BUDGET.md` were regenerated on 2026-12-23, after the §0.4 fix. Re-running `scripts/authority.js` and `scripts/drag-budget.js` on the committed code reproduces them: the authority JSON is identical apart from timing, and the drag budget's bus powers and closures are identical. [verification/control-authority.md](verification/control-authority.md) supersedes the authority numbers in §2 F16, §6.1 and §7.2 G8. |
| Gate A: regression suite on a pinned commit | **met** | Full suite on this tree (591 tests): 591 pass, 0 fail. That includes the golden spot check against `docs/validation/mission-matrix.json`. |
| Gate A: recompute the baseline trade study | **met** | [trade-study/results.md](trade-study/results.md) (2026-12-24) and campaign-3. |
| Freshness of generated results | **checked** | The committed code gives the same import-closure code hash as stored in the mission matrix, the robustness matrix, the trade study and campaign-3 (`campaign-3-ff53b23bee4c`). The cruise-control check and the uncertainty study carry an older hash. For the cruise-control check, the only differing files are `src/physics/motor.js` and `src/sim/faults.js`, and they changed only in comments and an error message. The uncertainty study also differs in `scripts/validate.js` and `scripts/uncertainty-study.js`. Re-evaluating its nominal point and 4 of its 512 draws with the committed code reproduced all 210 stored values exactly. |

### 0.6 Current status per finding (2026-12-25, code 4fc7756)

This table supersedes the status columns of §1 and the matching rows of §0.2, §0.5 and §6.1. It was checked against the code at commit `4fc7756` (the merge of the motor-placement study and the swirl fix). On that code the full test suite passes (734 tests, 0 failures). "Placement study" means the tilt-2p2 motor-placement study ([MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md)); its plant additions are listed below the table.

| ID | Topic | Status now | Evidence and what is still open |
|---|---|---|---|
| F01 | Coupled pack/bus/ESC solve | **fixed** | `propulsion.solveBus`; PHYSICS.md §5.1. `setBatteryCurrentHint` is a no-op; `src/analysis/authority.js` still calls it (now ≈ lines 1070 and 1341), harmless. ESC regeneration policy needs bench data. |
| F02 | Battery limits | **fixed** | `battery.limitsAt`; PHYSICS.md §5.3. The cell pulse rating and charge acceptance still need the real datasheet (audit §6 #5). |
| F03 | Trim equilibrium | **fixed** | Includes multistart and branch tracking (G14, `trimBranches`); PHYSICS.md §11.1. |
| F04 | Whole-system convergence | **fixed**; contact open | [verification/convergence.md](verification/convergence.md), regenerated 2026-12-23: at 2 ms, mission energy is within 0.147 % of 0.5 ms (largest case: quadplane landing hop; target 0.25 %). Sensor draws fixed (G6). On `4fc7756` all 12 design × case runs at 2 ms were flown again and every stored metric came back bit-identical (438 numbers). Still open: peak gear load converges only at first order; tailsitter friction limit at 4 ms. |
| F05 | Nacelle drag pose | **fixed** | `aero.bodyPose`; PHYSICS.md §6.5. |
| F06 | Hinge-induced flow | **fixed** | PHYSICS.md §2. |
| F07 | Moving CG, inertia, momentum | **fixed** | PHYSICS.md §2. |
| F08 | Wake selectors | **fixed** | `rotor.resolveWashSelector`; PHYSICS.md §3.3. |
| F09 | Real prop maps, Reynolds | **needs hardware data** | Registry ranges only (audit §6 #2, #3). |
| F10 | BEMT diagnostics, table resolution | **fixed** | Validity flags gated (PHYSICS.md §3.5). μ² interpolation in the first μ cell (G15): tilt-2p2 hover time-domain check errors are now 0.2–9.8 % (were 30–100 %) in [verification/control-authority.md](verification/control-authority.md). Rotor-table diagnostics: [verification/convergence.md](verification/convergence.md) conclusion 6. |
| F11 | Parked, folding, windmilling rotors | **needs hardware data** | Registry ranges; stopped-blade exposure reported, not gated (audit §6 #3, #4). |
| F12 | Rotor–rotor and rotor–wing interaction | **deferred / needs hardware data** | Rotors still do not see each other's wakes or the wing's upwash. The placement study added two partial terms: segmented tube download in the rotor wash (E1, PHYSICS.md §6.5) and an optional slipstream swirl on the surfaces behind a rotor (E10, PHYSICS.md §3.6, off by default). The swirl term had a defect that was found and fixed on 2026-12-25 (commit `4aa48d0`): it normalised by the axial inflow only, so the swirl behind an edgewise lift rotor spinning up in the back transition diverged and the flown swirl-on runs tumbled. It now uses the whole free-stream speed, and a review added a bound for folding props below their fold speed ([placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md); PHYSICS.md §3.6). The swirl-off results were shown to be unchanged. Pusher wake ingestion is a registry range only (`placement.pusherWake`). |
| F13 | Dynamic inflow, VRS | **partly** | Time-averaged VRS gate (D-G1b, PHYSICS.md §12). No dynamic inflow. |
| F14 | Wing lift and induced drag | **fixed (calibration adopted)** | Oswald e 0.87 / 0.91 adopted with D-G2 (PHYSICS.md §6.1, §11.3). Roll damping and aileron power from the strip model are about 19 % high at aspect ratio 8 ([verification/lifting-line.md](verification/lifting-line.md)). Polars need data (audit §6 #6). |
| F15 | Unsteady stall, flap stall, downwash lag | **fixed (uncalibrated)** | PHYSICS.md §6.2–§6.4. Controller stall reference flap-aware (D-G17). Constants are generic. |
| F16 | Trim vs control authority | **fixed (screening)** | §0.4 wrapper bug fixed (`authorityContext` wraps `wrench`). Regenerated 2026-12-23: insufficient / limited points 3 / 4 (tilt-2p2), 3 / 13 (quadplane), 10 / 7 (tailsitter-quad) ([verification/control-authority.md](verification/control-authority.md)). Re-running `node scripts/authority.js --no-write` on `4fc7756` reproduces the stored JSON exactly (timing and provenance aside). Back transition not screened. |
| F17 | Installed drag budget | **fixed (tool)** | [DRAG_BUDGET.md](DRAG_BUDGET.md) regenerated 2026-12-23; re-running `node scripts/drag-budget.js` on `4fc7756` reproduces every number. Component drag still needs data (audit §6 #4, #6). |
| F18 | Motor/ESC fidelity | **partly** | Exact energy balance (F01). Winding temperature, Rm(T) and ESC maps need data (audit §6 #2). |
| F19 | Battery SoC semantics, thermal | **fixed (semantics)** | Initial SoC and pack temperature are simulator options (G13). RC transients, OCV(T) and hA need data (audit §6 #5). |
| F20 | Endurance, reserve, mission equivalence | **fixed**; items 1 and 5 open | Items 2–4 done (G13, G9, G12). Open: the budget misses transients (item 1); the reference mission is time-based (item 5). |
| F21 | Mass, CG, inertia inputs | **needs hardware data** | Builder rules of thumb (PHYSICS.md §13); weigh real parts (audit §6 #1). |
| F22 | Loaded tilt servos | **fixed** | PHYSICS.md §7. The placement study added a shared (collective) tilt servo with a cross-shaft (E5) and compared flown hinge moments with the servo rating ([placement-study/results/flown-loads.md](placement-study/results/flown-loads.md)): on the reference design the flown 99.9th-percentile peak hinge moment is 2.55 N·m (right servo), so with a factor of safety of 1.5 the default servo has a negative margin of safety: −0.19 against its 3.09 N·m hinge torque, −0.10 against its 3.43 N·m rated torque (preliminary, simulator loads; PHYSICS.md §7). Backlash, compliance and thermal derating are not modelled (audit §6 #7). |
| F23 | Atmosphere, turbulence, ground effect, contact | **partly** | Matched turbulence realisations (F04). Spatial gusts, installed ground effect and contact substepping are not done. |
| F24 | Privileged truth in the estimator | **fixed** | Wind estimate and land detector from sensors only; crosswind cost accepted (D-G7). No SIL/HIL. |
| F25 | Robustness sampling and statistics | **partly** | Common seeds, Wilson intervals, paired LHS, status rows. No boundary-seeking search. |
| F26 | Design-specific uncertainty | **fixed** | Registry 42 entries, 81 dimensions; final 512-draw run done (G10, [uncertainty/results.md](uncertainty/results.md)): every energy and endurance pair is inconclusive. The placement study ran its own paired study (7 more registry entries, 65 dimensions, 512 draws, seed 26; PHYSICS.md §11.5). |
| F27 | Structure, aeroelasticity | **deferred** | Not modelled in the plant. The placement study added preliminary sizing (`src/analysis/structures.js`, E11, [placement-study/structures.md](placement-study/structures.md)). It is labelled "preliminary sizing, not structural substantiation" and does not close this finding. |
| F28 | Fault injection | **partly** | Motor faults and servo jam / slow / float; the placement study added an off-trim jam `offset` (E6) and jams of a shared tilt servo. Not done: ESC stuck-on, battery disconnect, sensor faults, fault detection. |
| F29 | Diagnostics, provenance, gates | **core fixed**; no CI | Integrity checks and result status (PHYSICS.md §12). There is still no CI (no `.github/` directory). `node scripts/validate.js --check` exits 3 on `4fc7756`: the placement-study code changed files in the code hash of `docs/validation/*.json`. Those changes are inert for the seven original presets (every new switch is off by default), and the golden spot check in `tests/integration.test.js` still passes. |

**Plant changes made by the placement study** (all default to the old behaviour; PHYSICS.md §13.2): segmented tube drag (E1), pod beams (E2), `booms.xFront` (E3), the design-level strike-free tilt range (E4), the shared tilt servo and cross-shaft (E5), the servo-jam offset (E6), the tail-boom switch (E8), the optional slipstream swirl (E10, fixed on 2026-12-25) and structure mass hooks from the preliminary sizing (E11, F9/F11 hooks).

---

## 1. Summary

| ID | Topic | Verdict (current code) | Disposition | Main evidence / file |
|---|---|---|---|---|
| F01 | Coupled pack/bus/ESC solve | confirmed | **fixed** | phantom power 630 W → 0 at saturation; `propulsion.solveBus`, `tests/electrical-coupling.test.js` |
| F02 | Discharge/charge/voltage limits | confirmed | **fixed**; cell ratings need data (§6 #5) | full-pack regen 89 A → 0 A; `battery.limitsAt`, `tests/battery-limits.test.js` |
| F03 | Trim rotor/electrical equilibrium | partly | **fixed**; multistart open | infeasible cold trims no longer "feasible"; `tests/trim-equilibrium.test.js` |
| F04 | Whole-system convergence | confirmed | **fixed** (turbulence); sensor RNG and contact open | Δenergy 2 ms vs 0.5 ms: up to 5.1 % → ≤ 0.09 %; `docs/verification/convergence.md` (stale) |
| F05 | Nacelle drag pose | confirmed | **fixed** | tilt-tri cruise +2.8 %; main designs ≤ 2.3 W |
| F06 | Hinge-induced flow velocity | confirmed (small) | **fixed** | ≤ 0.18 m/s at the hubs; flown effect within noise |
| F07 | Moving CG / inertia / momentum | confirmed | **fixed** (full multibody) | tilt-2p2 static margin 14.39 → 15.30 %; Osprey 13.52 → 18.86 % |
| F08 | Wake-selector plumbing | confirmed (latent) | **fixed** | 0 effect on presets (all use 'all') |
| F09 | Actual prop maps, Reynolds | confirmed (limitation) | **needs hardware data** (§6 #2, #3) | registry ranges only |
| F10 | BEMT diagnostics, table resolution | confirmed (silent fallback) | **fixed**; validity flags gated | 0 of 25,935 nodes miss tolerance; cruise +0.12–0.27 % from grid refinement |
| F11 | Parked / folding / windmilling rotors | confirmed (limitation) | **needs hardware data** (§6 #3, #4) | registry ranges; stopped-blade exposure reported separately |
| F12 | Rotor–rotor / rotor–wing interaction | confirmed (limitation) | **deferred / needs hardware data** (§6 #4) | only `hover.installation` registry range |
| F13 | Dynamic inflow, oblique loading, VRS | confirmed (limitation) | **partly**: validity flags and exposure gate; no dynamic inflow | VRS exposure 1.3–3.4 weight-s in wind landings |
| F14 | Wing lift / induced drag / polars | confirmed | **quantified and documented**; calibration *not applied* | independent lifting line: e 0.87 / 0.87 / 0.91 vs assumed 0.80 / 0.80 / 0.78 |
| F15 | Unsteady stall, flap stall, downwash lag | confirmed | **fixed** (uncalibrated constants) | tailsitter G8 6.5 m/s cell 2/15 → 6/15; tiltwing regresses 4/4 → 0/4 |
| F16 | Trim ≠ stabilisability | confirmed | **fixed** (screening tool) | trim-feasible points with insufficient authority: 3 / 3 / 9 |
| F17 | Installed drag budget | confirmed | **fixed** (budget); data needed (§6 #4, #6) | budget closes to P_bus; tilt-rotor pose bug fixed in this review (§7) |
| F18 | Motor/ESC fidelity | confirmed (limitation) | **partly** (exact energy balance, F01); thermal and Rm(T) need data (§6 #2) | — |
| F19 | Battery SoC semantics, transient, thermal | confirmed | **fixed** (charge semantics); RC / OCV(T) / hA need data (§6 #5) | −10 °C isothermal endurance +6.1 / +5.9 / +3.3 min |
| F20 | Endurance, reserve, mission equivalence | confirmed | **fixed** (budget engine, reserve, landing state); some items open | landing T/W 1.81 / 1.73 / 1.75 (new) |
| F21 | Mass / CG / inertia inputs | confirmed (limitation) | **needs hardware data** (§6 #1) | F07 pose dependence; registry ranges |
| F22 | Loaded tilt servos | confirmed | **fixed**; mechanism tests needed (§6 #7) | tilt-2p2 peak sustained hinge moment 0.93 N·m, 3.3× margin on the default servo |
| F23 | Atmosphere, turbulence, ground effect, contact | partly | **partly** (matched turbulence realisations, contact convergence quantified); rest deferred | gear peak load converges only at first order |
| F24 | Privileged truth in estimator | confirmed | **fixed** (wind estimate, land detection); SIL/HIL deferred (§6 #8) | tilt-2p2 crosswind energy +10.8 % |
| F25 | Robustness sampling / statistics | partly (pre-existing campaign has Wilson intervals and common seeds) | **partly**; larger joint sweeps deferred | — |
| F26 | Design-specific uncertainty | confirmed | **fixed** (registry + paired LHS tool); final run pending | preliminary: every energy ranking inconclusive |
| F27 | Structure / aeroelasticity | confirmed (limitation) | **deferred** (separate safety process) | not modelled |
| F28 | Fault injection | partly (motor faults existed at `f834703`, after the audit revision) | **partly**: servo faults added | tailsitter: 2 losses in 32 servo-fault runs |
| F29 | Diagnostics, provenance, gates | confirmed | **fixed** (core); CI deferred | NaN runs no longer "pass"; stale results detected |

*Update (§0):* since this table was written: the F03 multistart (G14), the F04 sensor RNG (G6) and the F10 μ-kink (G15) are fixed. The F14 calibration is adopted (D-G2). The F20 open items 2–4 are done (G13, G9, G12), and the F26 final run exists (G10). The F13/F29 VRS gate (D-G1b), F15 tiltwing (D-G17) and F24 crosswind (D-G7) questions are decided. See §0.2. The F04 row's "≤ 0.09 %" and "(stale)" are superseded: the regenerated report gives ≤ 0.147 % (§0.6). The current status of every row is in §0.6.

### 1.1 Before→after, all fixes combined (three main designs)

Command: `node scripts/physics-metrics.js all --fly --compare <baseline-all.json>`, run on this tree at 11:43 UTC. The flight is a calm transition-test with mission sensors and seed 0.

| Metric | Before (f834703) | After | Main contributors |
|---|---|---|---|
| Hover power, trim (W) | 1094.2 / 1039.7 / 958.0 | 1091.8 / 1039.7 / 958.1 | F05 (tilt-2p2 −2.3 W) |
| Cruise power, trim (W) | 217.7 / 224.0 / 233.1 | 218.1 / 224.2 / 233.8 | F10 table refinement (+0.12–0.28 %) |
| Reference-mission energy (Wh) | 184.0 / 187.7 / 193.6 | 184.3 / 187.9 / 194.2 | F10 |
| Stall speed, trim (m/s) | 11.31 / 11.63 / 12.94 | 11.38 / 11.81 / 13.06 | F15 flap-dependent stall |
| Static T/W | 1.895 / 1.809 / 1.835 | 1.901 / 1.815 / 1.841 | F01/F20 bus solve |
| T/W at −10 °C | 1.516 / 1.497 / 1.540 | 1.506 / 1.525 / 1.569 | F02 voltage floor (tilt-2p2 is now pack-limited) |
| Endurance 15 °C (min) | 67.14 / 66.10 / 64.58 | 67.52 / 66.49 / 64.83 | F19 charge semantics |
| Endurance −10 °C cold-soaked (min) | 58.34 / 57.64 / 56.36 | 59.65 / 58.91 / 57.46 | F19 |
| Static margin (% MAC) | 14.39 / 13.95 / 7.18 | 15.30 / 13.95 / 7.18 | F07 cruise-pose CG (tilt-2p2 only) |
| Flown energy (Wh) | 22.151 / 21.428 / 19.635 | 22.006 / 21.385 / 19.547 | F15, F24, F05/F07 (each < 0.5 %) |
| Flown cruise steady power (W) | 218.4 / 224.3 / 237.2 | 219.3 / 224.5 / 238.2 | F10 |
| Physics wall time per simulated second, same machine | 0.069 / 0.054 / 0.056 | 0.096 / 0.073 / 0.073 | **+40 / +35 / +29 %** (over the 25 % budget; §7, G16) |

The timing row compares a `git show f834703` copy with the current tree, interleaved on the same machine, minimum of two runs each. The `wallPerSimS` in `baseline-all.json` was measured on a different machine and is not comparable.

The calm-air, trim-based ranking does not change (energy 2p2 < quad < ts, with gaps of 1.9 % and 5.4 %). The physics fixes did not move the ranking. What does move it is the parameter set the comparison runs at (§7, G2) and how flight results are scored (§7, G1).

*Update (§0):* these are the old builder values. At the best-estimate set (D-G2) the order is the same (188.0 / 190.2 / 196.7 Wh): the quadplane uses 1.2 % more than tilt-2p2 and the tailsitter 4.6 % more. The full table is in §0.3.

### 1.2 Mission status on the current tree

Validation subset: `node scripts/validate.js tilt-2p2,quadplane,tailsitter-quad --cases calm,wind90,gust --seed 0 --no-write`.

| | calm | wind90 | gust |
|---|---|---|---|
| tilt-2p2 | PASS | DOMAIN (rotor-vrs 3.39 weight-s) | DOMAIN (rotor-vrs 1.33) |
| quadplane | PASS | DOMAIN (rotor-vrs 3.18) | DOMAIN (rotor-vrs 1.39) |
| tailsitter-quad | PASS | FAIL (back-balloon 4.74 m) | PASS |

The mission criteria alone pass 8 of 9 runs. 96 % of the tilt-2p2 wind90 VRS exposure (3.26 of 3.39 weight-s) is in the `land` phase, with a minimum descent ratio of −0.52. This is a gate-policy issue that has to be decided before the campaign is re-run (§7, G1).

*Update (§0):* decided by D-G1 / D-G1b. With the gate on the time-averaged descent ratio, the regenerated seed-0 matrix (16:58) still gives tilt-2p2 and quadplane wind90 and gust as DOMAIN only (rotor-vrs 3.13 / 1.18 and 3.36 / 1.42 weight-s), with the mission criteria met. Under D-G1 they are scored on those criteria, both ways. Tailsitter-quad wind90 is still FAIL, but now because the front transition aborted at 29.1 s on the rate check.

---

## 2. Milestone A: physics and numerical correctness (P0)

### F01: Coupled motor/ESC/battery power balance [P0, D]: confirmed → fixed
- **Verdict:** confirmed. At `f834703`, the hidden `lastIbatt` state set the bus voltage.
  - The ESC applied 19.07 V while the solved pack voltage was 15.77 V (tilt-2p2, near saturation).
  - Ω̇ changed sign depending on that hint (+265 vs −384 rad/s²).
  - The quadplane at saturation had 4682 W of loads against V·I = 4052 W.
- **Done:**
  - `src/physics/motor.js`: `escPrepare` holds the voltage-independent part; `escAtBus` / `escBusPower` hold the voltage-dependent part. The motor balance is exact, V_t·I = QΩ + I²R + K_t·I₀·Ω, and ESC loss is on the bus side.
  - `src/physics/propulsion.js` `solveBus`: root of V − E + R·(ΣP_esc(V) + P_hotel)/V on [V_lo, E], with a quadratic fast path and a bracketed Brent fallback. With no admissible root, all motoring commands are shed by one common factor k, with explicit states limited / regen-limited / brownout.
  - `src/physics/model.js` evaluation order: rotor aero → ESC prepare → bus solve → motor operating points at the final voltage.
  - `lastIbatt` is now information only and `setBatteryCurrentHint` is a no-op. `src/analysis/authority.js` still calls it at lines 1059 and 1330 (≈ 1070 and 1341 on `4fc7756`); this is harmless dead code.
- **Evidence:**
  - Results no longer depend on evaluation order or history.
  - The flown power-balance residual is about 2e-12 relative.
  - An independent energy audit of the calm transition test closes to 7.5e-6 relative.
  - Nominal effect is small (flown Wh +0.02 %, hover unchanged). Saturated and cold cases change a lot: at −10 °C and 3 % SoC the bus previously collapsed to OCV/2 with 1.8–2.0 kW of phantom power; it now sheds load at the 15 V floor.
- **Tests:** `tests/electrical-coupling.test.js` covers the closed-form root, saturation and shedding, energy balance in every mode, no hidden state, cold-pack limiting and full-pack braking.
- **Disposition:** fixed. The ESC regeneration policy and efficiency map still need bench data (§6 #2).

### F02: Battery discharge, cutoff and regeneration limits [P0, D/L]: confirmed → fixed
- **Verdict:** confirmed. A full pack at 25 °C accepted 89 A of braking charge (4.9 C) and stored charge above SoC 1. The current rating was reported but never enforced, and the voltage floor was E/2.
- **Done:** `src/physics/battery.js` `limitsAt(q, T)` is now shared by the plant, trim, static T/W and the budgets.
  - Enforced discharge limit: P·(maxCellPulseA ?? maxCellA)·f_dis(T)·f_exh.
  - Charge acceptance: 1 C at 10–45 °C, 0.5 C at 0–10 °C and 45–60 °C, 0 outside 0–60 °C and 0 when full. Regeneration above this is dissipated, not stored.
  - Voltages: Vcut = 3.0 V/cell (operating cutoff), Vmin = 2.5 V/cell (floor).
  - Protection states have hysteresis, and the brownout is latched.
  - `summary.battery` reports peaks, time in each state and energy identities.
  - `scripts/validate.js` and the simulator's `resultChecks` turn limit exposure into the status `operational-limit-violation`. Thresholds were registered before results were seen.
- **Evidence:**
  - Full-pack braking: 0 A accepted, 406.7 J dissipated.
  - At 50 % SoC and 25 °C: charge capped at 18 A.
  - Cold-case flights now report LIMIT: −10 °C runs spend 22–32 ms at the 2.5 V/cell floor.
- **Tests:** `tests/battery-limits.test.js`, `tests/result-status.test.js` (each gate in isolation).
- **Disposition:** fixed in software.
  - **Needs hardware data (§6 #5):** the Molicel datasheet could not be fetched, and the limits come from vendor summaries. No pulse rating was found, so the enforced limit equals the continuous rating. Charge acceptance is set more conservatively than the vendor figures. The pack BMS/ESC protection policy, its timing and whether the ESC regenerates at all still need confirming.

### F03: Trim did not establish rotor/electrical equilibrium [P0, D/R]: partly → fixed
- **Verdict:** partly.
  - Refuted part: trims reported as feasible already had zero frozen-input rotor drift.
  - Confirmed part: trim used `lastIbatt = 0`, so duty was computed against the OCV (0.562 vs a true 0.605 for tilt-2p2 hover). Trims the pack could not serve were reported feasible: −10 °C / 8 % SoC hover trimmed at 14.6–16.5 V while the plant gave 9.94 V, and 40 °C / 5 % SoC trimmed below the 18 V cutoff.
- **Done:** `src/analysis/trim.js` takes its voltage from the plant `evaluate()` (same `solveBus`).
  - `equilibriumChecks` requires running rotors |Ω̇|/Ω ≤ 1e-3 s⁻¹ and treats stopped rotors as unilateral.
  - The bus status must be ok, I ≤ IdisCont, V ≥ Vcut, and the power residual ≤ 1e-6.
  - Each trim returns `status` (feasible / infeasible / not-converged), `statusReason`, residuals and violations.
- **Tests:** `tests/trim-equilibrium.test.js` checks frozen-input drift < 0.1 % over 1 s for hover and cruise, at SoC 0.6 and 0.15, for all three designs, and checks the infeasible cold/hot cases.
- **Evidence:** the two cases above now come back infeasible with the violated constraints named. The independent review measured cruise frozen-input drift of 1.5e-7 / 1.6e-3 / 6.5e-6 m/s over 1 s.
- **Disposition:** fixed. **Open:** the audit also asked for multistart, continuation and branch-jump detection, and that is not done. *Update (§0):* done (G14): restarts, a projected steepest-descent step, a lowest-power branch rule near stall, and `trimBranches`.
  - On this tree, quadplane P(V) at 10–11 m/s switches between branches under ±0.01 K perturbations of ambient temperature: P(10) is 424 or 308 W, and P(11) is 405, 262 or 241 W.
  - The effect on mission energy is ±0.04 %, so it is not decision-relevant for energy. It does make the transition-branch power curve and the corridor plots unreliable (§7, G14).

### F04: Full-system numerical convergence [P0, V]: confirmed → fixed (with open items)
- **Verdict:** confirmed. The Dryden filter drew new random numbers every physics step, so each dt flew a different turbulence realisation. Mission energy at 2 ms vs 0.5 ms differed by +1.4 to +5.1 % (turbulent transition) and by up to −9.9 % (hover gust).
- **Done:**
  - `src/core/wind.js`: a fixed 1 ms turbulence knot clock with an exact discrete Dryden update and interpolation; gusts and turbulence are sampled at the step midpoint.
  - `src/sim/simulator.js`: `dt` / `ctrlHz` option parsing.
  - `scripts/convergence.js` runs matched missions at dt 4 / 2 / 1 / 0.5 ms with the controller at 250 Hz, and covers resolution variants, seed scatter and reproducibility.
  - `reset()` now rebuilds the controller (F29), so reused and fresh simulators are bit-identical.
- **Evidence:**
  - At 2 ms, mission energy is within 0.09 % of the 0.5 ms result for every design and case (target ≤ 0.25 %). Gated extrema converge.
  - BEMT grid ×2 changes energy by ≤ 0.11 %, quadrature ×2 by ≤ 0.03 %, and strips ×2 by ≤ 0.06 % except a tilt-2p2 landing trajectory branch.
  - Seed scatter of energy is 0.8–6.8 % (σ), 10–100× the numerical error. Paired design differences keep their sign across 5 seeds.
  - Inline vs worker execution is bit-identical.
- **Tests:** `tests/convergence.test.js` (wind realisation independent of the caller's dt, PSD, matched simulator turbulence, option parsing, reset reproducibility); `tests/core.test.js` (gust peak at the step midpoint).
- **Disposition:** fixed, with three open items.
  1. **Sensor noise draws are still state-dependent.** `SensorModel.measure` draws RPM noise only for spinning rotors (simulator.js ≈ line 317) and AoA-vane noise only when V > 5 m/s (≈ line 370). Sensor noise therefore still depends on dt and on trajectory (§7, G6). *Update (§0):* fixed (G6): fixed draw order, 8 + n_rotors normals per tick.
  2. Peak gear load converges only at first order, because of the Kelvin–Voigt force jump at contact onset. It is 5–7 % at any dt in the tilt-2p2 gust landing, and it is not gated.
  3. Tailsitter hard level drops exceed the explicit-friction stability limit at 4 ms (6.9 °/s spurious yaw). Mission touchdowns are inside the limit.
  - `docs/verification/convergence.md` was generated at 00:33, before the final geometry, stall and rotor changes. It must be regenerated before the gate counts as closed. *Update (§0.5, §0.6):* regenerated on 2026-12-23. The largest 2 ms vs 0.5 ms energy difference is now 0.147 % (quadplane landing hop), inside the 0.25 % target.

### F29: Diagnostics, provenance and automated gates [P1, V/R]: confirmed → core fixed
- **Verdict:** confirmed.
  - A NaN injected into `usedJ` ended in a **pass** with NaN energy.
  - A NaN in `usedAh` or an infinite servo position was reported as a "ground impact".
  - A NaN pack temperature was silently reset.
  - A run continued after `reset()` differed from a fresh one by 5.5 cm and 8.6 J.
- **Done:** `src/sim/simulator.js`:
  - Every physics step checks every state component (including `aeroState`, added in the review) for finiteness and invariants: quaternion norm, ω_rotor ≥ 0, servo travel, no charge above full, physical temperature.
  - Every control tick checks forces, moments and bus quantities.
  - A failure stops the run at the last finite state with `numerical failure: …`.
  - `resultStatus` has a precedence order: numerical-failure > solver-nonconvergence > invalid-model-domain > mission-fail > operational-limit-violation > pass.
  - Physics-step extrema and rotor-validity exposure are recomputed from the plant inputs: 0 mismatches, worst relative error 4e-14.
  - `scripts/validate.js` provides provenance (git SHA plus dirty files, a code hash over the import closure, node, dt, controller rate, seeds, command) and `--check` (exits 3 when results are stale).
  - The trade study refuses to score a stale validation sweep. The campaign records status and `missionPass`.
- **Evidence:**
  - All 14 injections stop at the injection step with status numerical-failure.
  - `validate.js --check` currently exits 3, because the committed `docs/validation` files predate provenance.
  - Trajectories are bit-identical with and without the diagnostics. Cost is +3–4 %.
- **Tests:** `tests/result-status.test.js`, `tests/convergence.test.js` (reset).
- **Disposition:** core fixed. **Deferred:** CI and commit-time physics gates (no CI exists), and a UI distinction between plant and mock outputs. **Policy decision pending:** the VRS domain gate (§7, G1). *Update (§0):* decided, D-G1 / D-G1b.

---

## 3. Milestone B: architecture-comparison credibility (P1)

### F05: Nacelle orientation and position in the drag model [P1, D]: confirmed → fixed
- **Verdict:** confirmed. Nacelle drag bodies kept their cruise-orientation drag areas and a fixed position at every tilt. Only an analysis-side correction existed.
- **Done:**
  - `src/physics/aero.js` `bodyPose` / `bodyDragForces`: an attached body turns with its tilt assembly, the drag law is evaluated in local axes and the full force is rotated back.
  - `src/vehicle/builder.js` defines the drag areas in the hover pose and computes the cruise-pose parasite area.
  - `src/analysis/performance.js` retires the analysis-only correction, so drag is no longer counted twice.
- **Evidence:**
  - tilt-2p2 hover −2.3 W, cruise −0.2 W. Quadplane and tailsitter are unchanged (no tilting parts).
  - tilt-tri cruise 260.1 → 268.6 W (+3.2 %): the stopped vertical rear nacelle is now broadside to the flow.
  - Osprey conversion saving at 17 m/s: 72.6 W, against 70.1 W with the old correction.
- **Tests:** `tests/moving-geometry.test.js` (0°, 45°, 90° and reverse; covariance; non-positive work; moment arm; analysis ↔ time-domain consistency).
- **Disposition:** fixed. **Correction made in this review:** `src/analysis/uncertainty.js` `cruiseDragBudget` still booked tilt nacelles in body axes at the unmoved position (§7, C1). Measured crossflow drag is still needed (§6 #4).

### F06: Missing tilt-induced local flow velocity [P1, D]: confirmed → fixed
- **Verdict:** confirmed but small. At the servo rate limit the missing velocity was 0.08 m/s (tilt-2p2 hubs), 0.18 m/s (Osprey) and 0.12–0.14 m/s (tiltwing).
- **Done:** δ̇ k × (r − p) is added for rotor hubs (`model.js`), tilting strips (`aero.js`) and attached bodies, using the step's constant servo rate at every RK4 stage. At zero rate the old result is reproduced exactly.
- **Evidence:** trim metrics are unchanged (zero rate). tilt-2p2 flown energy 22.067 vs 22.071 Wh, within noise.
- **Tests:** `tests/moving-geometry.test.js` (finite-difference pose derivative, rigid-rotation equivalence, odd in the rate).
- **Disposition:** fixed.

### F07: Moving CG, inertia and assembly angular momentum [P1/P2, L]: confirmed → fixed
- **Verdict:** confirmed. Over the full tilt range (CG shift / inertia change; audit tolerance 5 mm / 10 %):

  | Preset | CG shift | Inertia change | Within tolerance? |
  |---|---|---|---|
  | tilt-2p2 | 3.95 mm | 2.4 % | yes |
  | tilt-tri | 5.5 mm | 1.8 % | CG just over |
  | Osprey | 24.9 mm | 6.1 % | CG well over |
  | tiltwing-tandem | 40.9 mm | 9.8 % | CG well over |

- **Done:** a full multibody formulation, not just I(δ).
  - The integrated state is the instantaneous CG.
  - I(δ)ω̇ = M_cg − ω×(Iω + h_rel + h_rot) − İω − ḣ_rel.
  - Servo-rate changes are momentum-conserving impulses.
  - Gear geometry follows the pose.
  - `derived.staticMargin` is evaluated at the cruise-pose CG.
  - Files: `src/vehicle/massprops.js` `poseMassProperties` and `src/vehicle/builder.js` (assemblies), plus the kinematics region of `src/physics/model.js`.
  - The review added the matching INDI compensation (−ḣ_rel) to the controller-internal model (`controller.js`); without it, Osprey hover went into an 8 Hz limit cycle.
- **Evidence:** static margin 14.39 → 15.30 % (tilt-2p2), 13.52 → 18.86 % (Osprey), 15.57 → 16.80 % (tilt-tri). Quadplane and tailsitter are unaffected.
- **Tests:** `tests/moving-geometry.test.js`:
  - force-free slewing: the CG is ballistic to 1e-9, and the norm of the vector ΔH ≤ 1e-9 (this is the vector check the audit's §5 asks for);
  - kinetic energy change equals servo work to 1e-16;
  - finite-difference ċ, c̈, İ and ḣ_rel;
  - the INDI compensation (5.45° → 0.003° aileron ripple).
- **Disposition:** fixed. Measured masses, pivots and inertias are still needed (§6 #1).

### F08: Wake-selector plumbing [P1, D/R]: confirmed (latent) → fixed
- **Verdict:** confirmed. The selectors were passed but ignored. Every preset uses 'all', so the effect on the presets is exactly 0.
- **Done:** `src/physics/rotor.js` `resolveWashSelector` implements one contract: 'all' | 'none' | id/name/'own' | {only} | {exclude}. A typo throws. The selector is honoured in the plant and in the controller wrenches.
- **Self-wash policy:** nacelles see their own rotor's slipstream; a rotor's inflow never contains any wake. Excluding own wash would change hover by −3.2 / −3.6 / −2.3 W, which does not change the ranking.
- **Tests:** `tests/wake-selection.test.js`.
- **Disposition:** fixed.

### F09: Actual rotor maps and Reynolds dependence [P1, L/V]: confirmed (limitation) → needs hardware data
- No change to the rotor aerodynamics.
- The uncertainty registry carries `prop.bemtHover` (±6 %), `prop.bemtCruise` (±8 %) and `prop.typeHover` / `typeCruise`.
- **Measure:**
  - static and axial-flow thrust, torque and RPM for the selected props, in CT/CP form against J and Re (§6 #2, #3);
  - for the 2p2-vs-quadplane decision, the cruise-prop efficiency of the tilt-2p2 front prop versus the quadplane pusher at 17 m/s.

### F10: BEMT solver, table resolution, off-table regimes [P1, V/R]: confirmed → fixed
- **Verdict:** confirmed. An annulus that did not bracket fell back silently.
- **Done:** `src/physics/rotor.js`:
  - per-annulus residual, bracketing, fallback and evaluation counts, with a table `diagnostics` object;
  - the λc grid halved in 0.10–0.60 (72 → 95 nodes);
  - `rotorAero` validity fields (`validFlags` OFF_TABLE | VRS | NEG_THRUST | SOLVER | FOLDED, `tipMach`, `stallFrac`, `revFrac`);
  - the simulator integrates exposure in weight-seconds and `validate.js` gates it.
- **Evidence:**
  - Sweep of 13 tables, 25,935 nodes, 414,960 annuli: 0 miss the 1e-11 tolerance, 0 are unbracketed, and multi-start solves agree to 4e-11.
  - The dominant error was table interpolation, which biased cruise toward less power. Cruise power +0.19 / +0.12 / +0.27 %; the tailsitter's Wh/km advantage over the quadplane goes from −1.67 % to −1.53 %.
  - The review fixed `omegaForThrust` (it returned a speed 0.12 rad/s low at zero inflow); hover drift with frozen inputs went from 0.3 °/s to 1e-6 °/s.
- **Tests:** `tests/rotor-diagnostics.test.js`, `tests/rotor.test.js` (`omegaForThrust`).
- **Disposition:** fixed. **Open:** tables interpolate linearly in μ starting from μ = 0, which puts a kink at hover. CT is even in μ, so dCT/dμ should be 0 there. Because of this kink, the hover linearisation of the authority screen fails its time-domain check (relative error 0.30–1.0 for tilt-2p2 hover, 0.60 for the tailsitter) (§7, G15). *Update (§0):* fixed (G15): μ² interpolation in the first μ cell. The hover-mode check is to be re-read from the regenerated authority report.

### F11: Parked, folding and windmilling rotors [P1, L/V]: confirmed (limitation) → needs hardware data
- No model change.
- Registry entries: `rotor.stoppedModel` (shared 0.62–1.61), `rotor.stoppedIndexing` (per design, median ×1.31) and `rotor.foldedCdA`.
- The validity gate excludes parked-blade exposure (tableWeight 0, tip speed < 10 % of the hub airspeed) and reports it separately as `offTableStoppedBladeWs`. Before that exclusion, quadplane calm runs were flagged DOMAIN purely because of their four parked rotors.
- **Measure:** stopped-prop drag against azimuth and incidence, with hub and nacelle installed, at 15–20 m/s (§6 #4). This is the item most likely to decide 2p2 vs quadplane: their trimmed gap of 6.1 W equals 14.7 cm² of drag area, and the quadplane parks four rotors where tilt-2p2 parks two.

### F12: Rotor–rotor and rotor–wing interaction [P1, L]: confirmed (limitation) → deferred / needs hardware data
- No model change. There is only a ±2–6 % `hover.installation` registry range.
- **Measure:** installed hover (individual and total thrust, download, power) over spacing and tilt (§6 #4).
- **Why deferred:** a coupled wake solver is not justified until installed data show the current download model is wrong by more than the registry range.
- *Update (§0.6):* the placement study added segmented tube download (E1) and an optional slipstream swirl (E10, off by default, defect fixed per [swirl-fix.md](placement-study/results/swirl-fix.md)). Rotor–rotor interaction is still not modelled.

### F14: Wing lift, induced drag and polars [P1, L/V]: confirmed → quantified and documented (calibration not applied)
- **Verdict:** confirmed. `src/analysis/liftingline.js` is an independent finite-wing check: a Weissinger extended lifting line, plus a Glauert-series cross-check, with Kroo fuselage and viscous corrections.
  - The strip model's lift slope is 4.1–4.4 % high, which is worth < 0.5 W.
  - α_L0 agrees within 0.15°.
  - The assumed Oswald factor over-charges lift-dependent drag by 5.2 / 5.1 / 9.2 % of the wing's induced + profile drag power, which is above the audit's 3 % threshold.
  - Calibrated e = 0.87 (main wing) and 0.91 (tailsitter), against the assumed 0.80 / 0.78.
- **Effect if applied** (re-trimmed): cruise −4.3 / −5.1 / −7.4 W, mission energy −3.2 / −3.9 / −5.5 Wh. The tailsitter's cruise deficit to tilt-2p2 shrinks by 3.2 W; quad−2p2 moves by −0.9 W.
- **Not applied:** the values live in `src/vehicle/presets.js`. If adopted, both must change together (§7, G2). *Update (§0):* adopted with D-G2: e = 0.87 on every main wing except the tiltwing (0.80) and 0.91 on the tailsitter, with the registry re-centred ([PARAMETER_SET.md](PARAMETER_SET.md)).
- **Tests:** `tests/liftingline.test.js` (elliptic e = 1, Jones/Helmbold slopes, grid convergence, washout, deflection sign, the presets' α_L0).
- **Needs hardware data (§6 #6):** Reynolds-dependent polars for SD7062 / MH45 at the actual finish; glide or powered cruise drag polar.

### F17: Installed drag budget [P1, L/V]: confirmed → fixed (tool)
- **Verdict:** confirmed (no budget existed).
- **Done:** `scripts/drag-budget.js` and `src/analysis/uncertainty.js` `cruiseDragBudget` give, for each item:
  - CdA, equivalent CdA in the trimmed flow, drag power and bus-equivalent power;
  - the re-trimmed cost of removing the item;
  - the registry 5–95 % range and its source.
  - The budget closes to P_bus.
- **Evidence on this tree** (after the fix in §7, C1):
  - Parasite CdA_eq is 149.5 / 171.6 / 138.2 cm². *Update (§0):* 165.1 / 186.7 / 154.8 cm² at the best-estimate set (`node scripts/drag-budget.js --no-write`). The budget still closes to P_bus within 2.4e-4 W.
  - The quad−2p2 gap of 6.1 W is equivalent to 14.7 cm². Single uncertain items (stopped-rotor indexing, interference factor, gear) each span more than that.
- **Tests:** `tests/uncertainty.test.js` (quadplane closure and removal; tilt-rotor closure, added in this review).
- **Disposition:** the tool is fixed. `docs/DRAG_BUDGET.md` (generated 00:05, before F05) is stale and its tilt-2p2 nacelle rows are wrong. It must be regenerated (§7, G11). *Update (§0.5, §0.6):* regenerated on 2026-12-23; it reproduces on `4fc7756`.
- **Needs hardware data (§6 #4, #6):** component and installed drag, especially the pod, gear, booms and stopped props.

### F18: Motor/ESC fidelity [P1, L/V]: confirmed (limitation) → partly
- **Done (with F01):**
  - the exact energy balance V_t·I = QΩ + I²R + K_t·I₀·Ω;
  - the ESC terminal voltage limited by the bus;
  - ESC loss on the bus side;
  - current limiting applied through the regulated current.
- **Not done:** winding temperature and Rm(T), ESC efficiency against load, continuous/pulse phase-current limits, inductance (justifiably omitted).
- **Registry:** `motor.Rm` (median ×1.13), `motor.I0`, `esc.eff`.
- **Needs hardware data (§6 #2):** motor/ESC maps over voltage, RPM, torque and temperature, and a hover thermal soak.

### F19: Battery SoC, transient voltage, thermal [P1, L/V]: confirmed → fixed (semantics) / needs hardware data
- **Verdict:** confirmed. The OCV was read from the temperature-derated deliverable SoC, so warming the pack changed the "SoC" with no charge entering.
- **Done:** `src/physics/battery.js`:
  - the conserved state is the charge drawn, q;
  - socEc = 1 − q/C_nom sets the OCV;
  - socDel = 1 − q/C_del(T) sets the end-of-discharge resistance rise and exhaustion.
- **Evidence** (iso tree, endurance in min): 15 °C 67.14 → 67.63 / 66.10 → 66.57 / 64.58 → 65.04; −10 °C isothermal 45.88 → 51.95 / 47.73 → 53.58 / 49.84 → 53.13. The −10 °C soaked values are in §1.1.
- **Tests:** `tests/battery-limits.test.js` (warming leaves q, socEc and the OCV unchanged).
- **Not done:** RC polarisation, OCV(T), entropic heat, ageing and imbalance.
- **Needs hardware data (§6 #5):** OCV/SoC with rests, pulse resistance against T and SoC, heating and cooling in the actual enclosure (the hA value is assumed; registry range ×0.54–1.87).

### F20: Endurance, reserve, mission equivalence [P1, L/V/R]: confirmed → fixed (with open items)
- **Verdict:** confirmed.
- **Done:** `src/analysis/performance.js`:
  - an RK4 (q, T) budget engine that checks every stage for exhaustion, power feasibility, loaded cutoff and current limit, with events located by bisection;
  - `status` (complete / infeasible / partial), `limitsOk` and `violations`;
  - a defined charge reserve (20 % of usable charge, also given as 3.2–3.8 hover-minutes);
  - the landing state with T/W at that state, and `missionProfileBudget`;
  - `staticThrustToWeight` solves the plant bus root with k-shedding.
- **Evidence on this tree:**
  - Static T/W is in §1.1.
  - **Landing-state T/W (new) is 1.813 / 1.726 / 1.749 at 15 °C** (moment-balanced 1.672 / 1.708 / 1.664). The quadplane and tailsitter fall below the 1.8 requirement at touchdown. *Update (§0):* at the best-estimate set: 1.745 / 1.672 / 1.683 (moment-balanced 1.626 / 1.654 / 1.612). All three are below 1.8 at touchdown.
  - The flown 45-min tilt-2p2 mission agrees with the budget to −0.24 % in energy.
- **Tests:** `tests/battery-limits.test.js` (budget = `solveBus`, event-located cutoff, reserve semantics, partial status).
- **Open:**
  1. The reduced-order budget misses transients. Flown peak current is 122–159 A against 53–55 A in the budget, and minimum voltage is optimistic by 2–5 V, so a budget can say 'complete' while the flown mission hits limiting.
  2. The simulator cannot start a flight at low SoC or at a chosen pack temperature (`Simulator.reset` calls `initialState` with neither), so low-SoC and cold landings are never flown (§7, G13).
  3. `src/analysis/tradestudy.js` and `requirements.js` do not surface `landing.tw`, `reserve` or `limitsOk` (§7, G9).
  4. `FLOWN_SPOT_CHECKS` in `scripts/trade-study.js` are still dated stored constants from the old physics (§7, G12).
  5. The reference mission is time-based (SKY3-001: 45 min at each design's own cruise speed; the tailsitter flies 18 m/s). Equal-distance comparisons exist only as Wh/km and the composed G6 plans.

### F21: Mass, CG, inertia inputs [P1, L/V]: confirmed (limitation) → needs hardware data
- **Done:** pose-dependent mass properties (F07) and registry ranges for structure, avionics, wiring, miscellaneous mass, battery overhead and CG (±9 mm).
- **Measure (§6 #1):** BOM masses and positions, CG over payload and tilt, pendulum inertias.
- Several registry medians sit above the builder values (structure ×1.10, tilt hardware ×1.25, battery overhead 0.14 vs 0.10); see §7, G2.

### F26: Design-specific uncertainty and rank robustness [P1, V]: confirmed → fixed (tool); final run pending
- **Verdict:** confirmed.
- **Done:**
  - `src/analysis/uncertainty.js`: a registry of 42 entries (82 dimensions over the 3 designs), each with a distribution, scope (shared / design / component), provenance and justification.
  - Latin-hypercube sampling with common random numbers.
  - Infeasible draws count as +∞ energy and 0 endurance.
  - Paired 90 % intervals, P(rank 1), P(requirement met), and Spearman / SRRC attribution.
  - The rule "inconclusive when the 90 % interval contains 0".
  - Files: `scripts/uncertainty-study.js`, `docs/PARAMETER_REGISTRY.md`.
- **Evidence:** a *preliminary, stale* 96-draw run (generated 2026-12-22 23:57, before F05/F07/F15/F24 landed) finds every energy and endurance pair inconclusive. For example, quad − 2p2 mission energy is +11.6 Wh, 90 % interval [−12.5, +38.2], P(>0) 78 %. Conclusive: the tailsitter's lower hover power and MTOW, and the stall-speed advantage of 2p2 and quad over the tailsitter.
- **Tests:** `tests/uncertainty.test.js` (LHS stratification, worker = serial, Wilson intervals, the infeasible-draw convention, quantile convergence, closure).
- **Disposition:** the tool is fixed.
  - **Final 512-draw run pending:** about 19 CPU-min at the old physics cost, more now. *Update (§0):* done on the best-estimate set (G10): [docs/uncertainty/results.md](uncertainty/results.md), 512 draws, 81 input dimensions. Every energy and endurance pair is inconclusive.
  - **Critical inconsistency found in this review (§7, G2):** the registry medians are not the builder nominal values, and they differ by design. *Update (§0):* resolved by D-G2: the registry is re-centred on one best-estimate set.

---

## 4. Milestone C: transition and control fidelity (P1/P2)

### F13: Dynamic inflow, oblique loading, VRS [P1/P2, L]: confirmed (limitation) → partly
- **Done (with F10):** rotor validity flags and exposure in weight-seconds for:
  - VRS: descent ratio in (−2, −0.25) with μ < 1.5 λ_h, which is where the empirical curve replaces momentum theory;
  - off-table, negative thrust, and tip Mach > 0.70.
  - These are gated at 1.0 weight-s.
- **Not done:** dynamic inflow, cyclic or non-uniform inflow, flapping.
- **Evidence:** tilt-2p2 and quadplane wind and gust landings spend 1.3–3.4 weight-s in the VRS band. The tailsitter (higher disk loading) and calm runs stay below the gate.
- **Disposition:** partly. **Needs hardware data (§6 #2, #9):** thrust-step response and descent-rate tests. The gate policy is a decision (§7, G1). *Update (§0):* decided, D-G1b (time-averaged descent ratio over 20 rotor revolutions).

### F15: Unsteady stall, flap effects, downwash lag [P1/P2, L]: confirmed → fixed (uncalibrated)
- **Verdict:** confirmed (the stall model was quasi-steady).
- **Done:** in `src/physics/aero.js` and `model.js`, all on by default through `params.aero`:
  - Goman–Khrabrov separation states on every strip, with T1 = 3 and T2 = 1 convective times, integrated as RK4 states;
  - a flap-dependent stall window (ΔCLmax ≈ 0.66 of the flap ΔCL; α_stall −2.8 to −4°);
  - tail downwash lag τ = l_t/V.
  - Steady flow recovers the static polar to 1e-7.
- **Evidence** (calm, plus the G8 6.5 m/s cell of 5 directions × 3 seeds):
  - tilt-2p2: G8 13/15 → 13/15.
  - quadplane: G8 15/15 → 15/15.
  - tailsitter: G8 2/15 → 6/15, validate 1/4 → 2/4, calm back-transition altitude loss 2.33 → 0.99 m.
  - Trim cruise power changes < 0.01 %; stall speed +0.5 / +1.6 / +1.0 %.
  - **tiltwing-tandem regresses from 4/4 to 0/4**, entirely from flapStall. The controller's stall reference (`_wingAlpha`) does not know the flap shift. *Update (§0):* made flap-aware (D-G17) with no gain change. The tiltwing still fails 13 of 15 seed-0 cases, each with back-transition stall, and this is reported as a result.
  - The tilt-tri manual roll-reversal test showed an aileron-induced wing drop; it passes after the FW-policy fix.
- **Tests:** `tests/unsteady-aero.test.js`. The authority linearisation now carries the downwash-lag state (the review fixed `authority.test.js` #113 and #114).
- **Disposition:** fixed. **Needs hardware data (§6 #6, #9):** flap-deflected polars and pitch-rate or ramp tests. The constants are generic, and a transient-stall result is not a safe-flight boundary.

### F16: Static trim vs stability and control authority [P1, V/L]: confirmed → fixed (screening)
- **Verdict:** confirmed. Trim feasibility said nothing about remaining authority.
- **Done:** `src/analysis/authority.js` and `scripts/authority.js`:
  - attainable roll, pitch and yaw moment margins for each sign, from a nonlinear bounded least-squares solve on the full plant with the trim force held;
  - real rotor, pack and governor limits; tilt within the controller band;
  - requirement = the DEFAULT_CONTROL attitude-loop floor plus the SKY3-008/009 gust moment;
  - collective margin;
  - linear and rate-limited cross-checks;
  - approximate open-loop modes, checked against the nonlinear plant in the time domain.
- **Evidence** (current tree, `node scripts/authority.js --designs main --no-write`, 11:50 UTC):

  | | tilt-2p2 | quadplane | tailsitter-quad |
  |---|---|---|---|
  | Points | 25 | 24 | 25 |
  | Trim-feasible | 24 | 24 | 25 |
  | Insufficient | 3 | 3 | 9 |
  | Limited | 4 | 14 | 7 |
  | Worst point | pitch 0.63 at end of conversion (14.5 m/s) | hover yaw 0.61 nominal, 0.49 cold | 0.54 at pitch-over 7 m/s |
  | Hover collective | 0.89 g | 0.87 g | 0.86 g |
  | Hover collective at +15 % mass | 0.64 g (below 0.8 g) | 0.63 g | 0.61 g |

  - Cruise modes: spiral +0.117 / +0.118 / +0.117 1/s (unstable); tailsitter speed–pitch divergence +1.26 1/s.
  - Cruise time-domain checks pass (≤ 0.013 relative), except the tailsitter u-perturbation at 0.13. **Hover modes are unverified:** their time-domain errors are 0.3–1.0 (F10 μ-kink, §7, G15).
  - `docs/verification/control-authority.md` (00:09) predates the review's D1/D2 fixes and gives slightly different counts (2/6 and 8/7). Regenerate. *Update (§0):* before regenerating, fix the authority wrapper (§0.4). On the current tree the trim light path cuts the trim-feasible points to 14 / 19 / 16.
- **Tests:** `tests/authority.test.js`.
- **Disposition:** fixed as a screening tool. **Open:** back transition is not screened; reachable conversion branches and continuation are not traced; margins are instantaneous. **Needs SIL/HIL and flight data (§6 #8, #9).**

### F22: Loaded tilt servos [P1/P2, L]: confirmed → fixed
- **Verdict:** confirmed. Servo motion did not depend on load.
- **Done:**
  - `model.js` `hingeTorques`: Newton–Euler hinge torque at every RK4 stage (inertia, gyroscopic, weight, rotor reaction, aerodynamic moment about the pivot).
  - A torque–speed–voltage servo line (`builder.js` `TILT_SERVO_DEFAULT`: 3.43 N·m stall, 7.5 rad/s, 7.4 V); the rate is limited by available torque and an overload back-drives the servo.
  - Outputs: `evaluate().servoLoads`, `state.servoStats`, `summary.servoLoads`, and the `servo-overload` gate.
- **Evidence** (tilt-2p2, 14 validation cases):
  - peak sustained hinge moment 0.93 N·m (1.08 including a step-size-dependent inertial peak), a 3.3× margin on the default servo;
  - a 0.72 N·m hinge stall torque saturates 3 s in the gust case;
  - recommendation: ≥ 1.5 N·m at the hinge, ≥ 90 °/s under load.
- **Tests:** `tests/servo-load.test.js`; momentum and energy cross-checks in `tests/moving-geometry.test.js`.
- **Disposition:** fixed. Backlash, deadband, compliance and thermal derating are not modelled, and servo power comes from the BEC, not the propulsion bus. **Needs mechanism tests (§6 #7).** *Update (§0.6):* the placement study added a shared (collective) tilt servo (E5). Its flown loads (many more cases, per-run peaks) give the default servo a negative margin at a factor of safety of 1.5, unlike the 3.3× above; see the F22 row of §0.6.

### F23: Atmosphere, turbulence, wind, ground effect, contact [P1/P2, L/V]: partly
- **Done:**
  - turbulence realisations are now identical at any dt (F04) and statistically unchanged (σu 1.19, σw 0.65);
  - contact convergence is quantified (first order; tailsitter friction stability limit);
  - wind reference height and direction are stated per case in `scripts/validate.js`.
- **Not done:** spatially varying gusts, an installed ground-effect comparison, event localisation or substepping for contact, a peak gear load gate.
- **Disposition:** deferred / needs hardware data (§6 #9). Contact convergence matters only if gear loads become a decision metric.

### F24: Estimator, sensors and controller implementation [P1/P2, L/V]: confirmed → fixed (privileged truth removed)
- **Verdict:** confirmed. The controller used filtered true wind and true gear contact.
- **Done:**
  - `src/sim/simulator.js` `SensorModel._windStep` estimates wind from ground velocity and pitot airspeed (zero-sideslip fusion above 0.9 V_s, held and flagged `windValid=false` in hover).
  - `src/control/controller.js` adds a PX4-style 3-stage land detector from nav velocity, gyro and RPM-derived thrust, plus a ground-contact stage (upright attitude, 0.25 W thrust).
  - The true contact is logged only. Legacy A/B switches are kept.
- **Evidence:** before → after, 20 runs per design (5 cases × 4 seeds):

  | | tilt-2p2 | quadplane | tailsitter-quad |
  |---|---|---|---|
  | Pass count | 20 → 20 | 20 → 20 | 11 → 11 |
  | wind90 energy (Wh) | 20.88 → 23.13 (+10.8 %) | 19.83 → 20.97 (+5.7 %) | 19.00 → 18.93 |
  | Land-detection delay, median | 0.05 → 0.94 s | 0.05 → 0.93 s | 0.12 → 0.99 s |

  - The crosswind front transition starts with no wind knowledge, so the aircraft flies without crab: sideslip 40–75°, about 2 kW.
  - In crosswind the tilt-2p2-vs-quadplane energy gap roughly doubles (1.05 → 2.16 Wh).
- **Tests:** `tests/sensors-estimation.test.js`; `tests/control-navigation.test.js` and `tests/integration.test.js` (justified expected-value changes).
- **Disposition:** fixed. **Open:** no hover wind estimate (EKF2 drag fusion is off by default); no GNSS dropout, magnetometer, vibration or timing jitter; no SIL/HIL (§6 #8). Whether the crosswind cost is accepted as a result is a decision (§7, G7). *Update (§0):* accepted as a result (D-G7), with PX4-style wind-estimate resets; the estimator mode is a sensitivity row.

### F25: Robustness sampling and statistics [P1, V]: partly (already partly addressed)
- **Already addressed before this work:** the 1,613-run campaign uses common seeds across designs, pre-registered rules and 95 % Wilson intervals (`docs/campaign/README.md`).
- **Added:**
  - F26 paired LHS for trim metrics;
  - F29 per-run status;
  - F04 seed-scatter evidence: 5 seeds give energy σ 0.8–6.8 %.
- **Not done:** flown joint-perturbation sweeps with more than 3 seeds, boundary-seeking search, and independent controller tuning/test partitions.
- **Disposition:** partly addressed; deferred.

---

## 5. Milestone D: safety substantiation

### F27: Structure, flexibility, vibration, aeroelasticity [P2, L; safety gate]: confirmed (limitation) → deferred
- Not modelled.
- New inputs a structural process can use: F22 hinge loads, physics-step load factor (F29), and peak gear load (not converged at first order, F04).
- The simulator's 2.5 g check is a flight-load proxy, not a strength assessment.
- **Disposition:** deferred to a separate structural and safety process (§6 #7). It must not be inferred from simulation. *Update (§0.6):* the placement study added preliminary sizing (`src/analysis/structures.js`), which is not substantiation.

### F28: Fault injection and contingency [P1/P2, L; safety gate]: partly (already partly addressed) → servo faults added
- **Already addressed at `f834703`, after the audit revision:** motor/ESC 'fail' and 50 % blade 'degrade' faults (campaign group G12).
- **Added:** `src/sim/faults.js` `servo-jam`, `servo-slow` and `servo-float` (surfaces only), applied to the plant copy only; the controller is not told (verified: `controller.js` has no fault access).
- **Evidence:** 184 runs, one seed: tilt-2p2 safe 88/88; quadplane 64/64; tailsitter safe 30/32, with 2 losses from elevon jams in w90.
- **Tests:** `tests/sim-faults.test.js`.
- **Not done:**
  - ESC stuck-on;
  - battery disconnect injection (a brownout exists as a physics state);
  - sensor failures (GNSS, magnetometer, pitot);
  - communications delay;
  - fault detection and fault-tolerant control (no design has any);
  - multi-seed rates.
- **Disposition:** partly. Hazard analysis and SIL/HIL are needed (§6 #8). *Update (§0.6):* off-trim jam `offset` added (placement study E6).

---

## 6. Exit gates and decision matrix

### 6.1 Milestone exit gates (audit §8)

| Milestone | Exit gate (audit) | Status | What is missing |
|---|---|---|---|
| **A** (F01–F04, F29 core) | No phantom power | **Met** in code and tests (residual ≈ 2e-12 flown; energy audit 7.5e-6) | — |
| | Documented physical limits | **Implemented**, docs not merged (*update:* merged into PHYSICS.md §5) | Merge the PHYSICS.md paragraphs; cell pulse/charge ratings from the real datasheet |
| | Valid trim and consistent steady flight | **Met** for feasible trims (frozen-input drift tests) | Branch jumps below stall (F03 open) |
| | Numerical error below agreed budget | **Met** (≤ 0.09 % at 2 ms vs 0.25 % target) | Regenerate `convergence.md` on the final code (*update:* regenerated 2026-12-23, ≤ 0.147 %; §0.6) |
| | Regression suite executed on pinned commit | **Not met** | Nothing committed; suite run on the working tree (553/554, golden expected). *Update:* the reviewed tree is `19ed725`. The lead-decision changes are not yet committed, and a suite run pinned to the final commit still has to be recorded. |
| | Recompute baseline trade study | **Not met** | Regenerate validation → trade study → campaign |
| | **Overall A** | **Implementation complete; gate open** on commit and regeneration (mechanical) | |
| **B** (F05–F12, F14, F17–F21, F26) | Independently validate dominant power terms and battery margins | **Not met** | Only model-vs-model checks (lifting line, BEMT diagnostics); no hardware data |
| | Pairwise uncertainty or explicit "inconclusive" | **Tool met; result pending** (*update:* result done, all energy pairs inconclusive) | 512-draw run on final code after the parameter-set decision (§7, G2, G10) |
| | Same useful mission and requirements | **Partly** | Reference mission is time-based; Wh/km and G6 plans exist |
| | **Overall B** | **Not met**: software items done (F05–F08, F10, F17 tool, F19/F20 semantics, F26 tool); F09, F11, F12, F14 calibration, F18, F19 characterisation and F21 need hardware | |
| **C** (F13, F15, F16, F22–F25, F29 ext.) | Quantified transition-domain accuracy | **Not met** | No transition data; F15 constants generic |
| | Demonstrated actuator/control margins | **Screened, not demonstrated** | Screen finds deficits (quadplane hover yaw 0.61; tailsitter pitch-over 0.54; tilt-2p2 end of conversion 0.63) |
| | Validation against independent data | **Not met** | §6 #8, #9 |
| | **Overall C** | **Not met** | |
| **D** (F27, F28, flight test) | Accepted by responsible engineers / safety authority | **Not met** | F27 not started; F28 partial |

### 6.2 Decision matrix (audit §2): rows that change

None of the "not established" rows becomes established. Hardware data are the only way to close them.

| Decision | Audit (Dec 22) | Now | Change and reason |
|---|---|---|---|
| Directional effect of mass or disk area | Yes | Yes | unchanged |
| Preliminary wing sizing, gross control-authority screening | Yes, provisionally | **Yes, provisionally, now tool-supported** | Quantitative authority screen (F16) and an independent lifting-line check (F14); still uncalibrated |
| Comparing large differences in conceptual designs | Screening, with sensitivity analysis | **Screening, with propagated paired uncertainty** | F26 tool; valid once the final run is done on a consistent parameter set (§7, G2) |
| Selecting exact motor, propeller and ESC | Not without hardware | Not without hardware | unchanged (F09, F18) |
| Final battery capacity and voltage | Provisional; validate landing power and reserve | **Provisional; landing state and reserve now computed** | Landing-state T/W 1.81 / 1.73 / 1.75 at 15 °C (quadplane and tailsitter < 1.8); limits enforced. Cell data still unverified (§6 #5) |
| Guaranteeing 45-minute endurance | Not established | **Not established, and weaker** | Nominal 64.8–67.5 min, but at the registry-median parameters 49.2–52.6 min, and the preliminary 90 % lower bounds are ≈ 40–44 min |
| Ranking 2+2 vs quadplane by energy | Not established | Not established | Preliminary paired interval [−12.5, +38.2] Wh; the nominal gap (3.6 Wh, 1.9 %) is inside every model-form sensitivity found |
| Safe transition speed or maximum wind | Not established | Not established | Authority deficits at the end of conversion and pitch-over; F15 uncalibrated; VRS exposure in wind landings |
| Structural integrity and fault tolerance | Not established | Not established | Servo-fault injection exists; no structure, no fault-tolerant control |

*Update (§0):* the verdicts in the "Now" column do not change. The evidence in three rows has moved:
- **Final battery capacity and voltage.** At the best-estimate set, landing-state T/W is 1.745 / 1.672 / 1.683 (moment-balanced 1.626 / 1.654 / 1.612), so all three are below 1.8. SKY3-009a is warn / fail / fail.
- **Guaranteeing 45-minute endurance.** With the registry centred on the best estimate (D-G2), the nominal values are 65.8 / 65.4 / 63.7 min. The 512-draw 90 % intervals at 15 °C start at 55.6 / 54.4 / 54.2 min, and the cold-soaked ones at 46.4 / 46.3 / 47.7 min. This is still conditional on the model structure and on unmeasured inputs, so it is still not established. The "weaker" qualifier came from the one-sided registry and no longer applies.
- **Ranking 2+2 vs quadplane by energy.** Nominal gap +2.2 Wh (1.2 %); final paired 90 % interval [−17.5, +24.5] Wh; inconclusive.

The design-review gates of audit §9 are all still **not closed**. The concept shortlist (tilt-2p2 and quadplane) remains reasonable. Without measured stopped-rotor and installed drag, the tailsitter cannot be dismissed on energy (§7, G2).

---

## 7. Completeness critique: gaps against the audit and the design-decision goal

### 7.1 Corrections made in this review
- **C1. Tilt-rotor drag budget (F05 × F17).** `src/analysis/uncertainty.js` `cruiseDragBudget` still applied body-axis drag at the unmoved position, but tilt-nacelle CdA has been in hover-pose local axes since F05.
  - On this tree the tilt-2p2 budget did not close: 12.0 W error, nacelles booked at 32.5 cm² each instead of 12.5 cm², parasite total 189.5 instead of 149.5 cm².
  - **Fix:** the budget now uses `aero.bodyPose` at the trim servo positions and the plant's wake selector, and evaluates the drag law in local axes, matching `bodyDragForces`.
  - It now closes to 0.000 W for all three designs. Quadplane and tailsitter numbers are unchanged.
  - **Test:** a tilt-2p2 closure test in `tests/uncertainty.test.js`, which fails on the old code (closure 12.0 W). The uncertainty suite passes 16/16. The study's sampled metrics do not use this function, so `docs/uncertainty/` is unaffected; `docs/DRAG_BUDGET.md` must be regenerated.

### 7.2 Gaps, prioritised

*Update (§0):* the status of every gap below is in §0.2.

**Before re-running the three-design comparison (blocking: these change the answer, not just its precision).**

- **G1. How flown runs are scored (F29 × F13).**
  - Campaign pass rates now use the gated status (`passCounts` → `m.pass`), and so does the trade study's robustness score.
  - On this tree, tilt-2p2 and quadplane wind90 and gust runs are DOMAIN because of turbulence-driven descent-ratio excursions into the VRS band during the 1 m/s landing, even though their mission criteria pass. The tailsitter is never flagged, because of its disk loading.
  - The G8–G11 robustness rows would therefore be decided by gate policy. The campaign README pre-registered "`evaluateRun` with its LIMITS, unchanged".
  - **Recommendation:** score `missionPass` (the pre-registered criteria), and report status counts and VRS exposure as separate, pre-registered rows. Consider gating on the descent ratio averaged over a wake-transport time instead of the instantaneous value: real VRS needs the wake to build up.
  - Decide this before any flight is run.
- **G2. One best-estimate parameter set (F26 × F14 × F17 × F21).**
  - The registry medians differ from the builder nominal, one-sidedly and by design: pod CdA ×1.60, nacelles ×1.25, gear ×1.40, stopped-rotor indexing ×1.31, booms ×1.15, interference ×1.15, finish ×1.10, Rm ×1.13, structure ×1.10, tilt hardware ×1.25, battery overhead 0.14 vs 0.10, extra hover 30 s. Oswald e goes the other way: 0.866 vs 0.80.
  - Evaluated on this tree with every registry entry at its median:

    | | Nominal (builder) | All registry medians |
    |---|---|---|
    | Mission energy (Wh) | 184.3 / 187.9 / 194.2 | **228.2 / 239.8 / 230.2** |
    | Energy order | 2p2 < quad < ts | **2p2 ≈ ts < quad** (ts +0.9 %, quad +5.1 %) |
    | Endurance (min) | 67.5 / 66.5 / 64.8 | **51.5 / 49.2 / 52.6** (tailsitter best) |
    | Cruise power, drag medians only (W) | 218.1 / 224.2 / 233.8 | 248.3 / 265.6 / 259.7 |

  - This shift is 5–10× larger than every physics fix combined, and it reorders the designs.
  - **Recommendation:** review each one-sided entry. Then either move the builder value to the best estimate (and adopt the F14 e calibration in the same step), or re-centre the range on the builder value. Run the comparison at that single point, report the nominal-vs-median sensitivity, and keep `ops.extraHover` out of the design point.
- **G3. Regenerate validation first.** `docs/validation/mission-matrix.json` and `robustness-seeds.json` must be regenerated with provenance. This makes the golden test meaningful again and lets `validate.js --check` pass. The trade study refuses a stale sweep and skips transition robustness until then.
- **G4. Campaign bookkeeping.** `flownMetrics` changed (status, exposure fields), but `src/analysis/campaign.js` is excluded from the code-version hash. Bump `CAMPAIGN_VERSION` (still 'campaign-2'), even though the physics changes already invalidate the cache. Also re-check `BACK_CHECKS`-only classifications (`campaign.js` ≈ line 508), now that `failures` can contain DOMAIN/LIMIT names.
- **G5. Runtime budget.** Physics cost is +29–40 % on the same machine, so the full campaign is about 4.4–4.8 CPU-h (75–90 min with 4 free workers) instead of 3.4 CPU-h.
- **G6. Sensor RNG (F04 remainder).** Draw every normal every tick and use it only where it applies (`simulator.js` ≈ lines 317 and 370). This is a cheap fix. Do it before the re-run, because fixing it later invalidates the cache again.
- **G7. Accept or reject the F24 crosswind cost explicitly.** It is a real consequence of removing privileged wind (front transition without wind knowledge). It changes G8 energy rows at 6.5 m/s. If the team intends to fly with a hover wind estimate or an into-wind transition policy, decide that before the run, not after.

**With the re-run (report content; does not block the flights).**

- **G8. Surface the new decision metrics in the comparison as pre-registered reported rows:**
  - landing-state T/W (1.813 / 1.726 / 1.749; moment-balanced 1.672 / 1.708 / 1.664);
  - endurance `status` / `limitsOk` / reserve in hover-minutes;
  - battery limit exposure;
  - authority fractions (quadplane hover yaw 0.61; tailsitter pitch-over 0.54; tilt-2p2 end-of-conversion pitch 0.63; +15 % mass collective 0.61–0.64 g);
  - tailsitter speed–pitch divergence (+1.26 1/s);
  - tilt-servo hinge loads;
  - servo-fault outcomes.
  - None of these appear in `docs/DESIGN_COMPARISON_REPORT.md` today.
- **G9. Pipe the F20 fields into `src/analysis/tradestudy.js` and `requirements.js`** (`landing.tw`, `reserve`, `limitsOk`, trim `status`), and grade SKY3-009a at the landing state as well as at take-off. Add them to `scripts/physics-metrics.js` KEYS.
- **G10. Final uncertainty study** (`node scripts/uncertainty-study.js --draws 512 --workers 3`, plus a `--seed 27` check) on the final code and the G2 parameter set. Use its paired intervals as the energy verdict.
- **G11. Regenerate stale verification artefacts:**
  - `docs/verification/convergence.md` (`node scripts/convergence.js --workers 2`, ≈ 17 min);
  - `docs/verification/control-authority.*` (`node scripts/authority.js`; the committed counts are pre-review);
  - `docs/DRAG_BUDGET.md` and `docs/verification/lifting-line.md` (`node scripts/drag-budget.js`, after C1);
  - `docs/PARAMETER_REGISTRY.md`.
  - All predate the final geometry, stall and rotor code.
- **G12. Re-fly the three 45-min reference missions** and replace the stored `FLOWN_SPOT_CHECKS` constants (or have the script fly them). The campaign's "trim energy within 0.6 % of flown" claim is from the old physics.

**After the re-run or longer term (fidelity and robustness).**

- **G13. Initial SoC and pack temperature as Simulator options.** The plant already supports `battTempC` and `usedAh`; `reset()` does not pass them. Then fly low-SoC and cold-soaked landings, which are the audit's F02/F19/F20 acceptance cases and the binding battery case at touchdown. This should precede any battery-sizing decision.
- **G14. Trim multistart and branch tracking (F03)** below V_stall. P(V) jumps by ±40 % under 0.01 K perturbations.
- **G15. Rotor tables: an even extension in μ at hover** (interpolate in μ² in the first cell). It fixes the unverified hover linear modes and a small edgewise-thrust error (≈ 0.11 N per m/s on the tilt-2p2 lift rotor).
- **G16. Physics cost over budget (+29–40 %).** No single hotspot (strip separation states, flap properties, solveBus, hinge torques, validity tick). Profile before adding more states.
- **G17. Tiltwing-tandem:** make the controller's stall reference flap-aware, or accept the F15 result. Not a main design, but a known regression of an unrelated preset.
- **G18. Controller gaps exposed by the fixes:** no sideslip loop (tilt-tri motor-out flies at β 13.6°, +14.8 % power); no hover wind estimate; FW-entry pull-up 2.37 g against the 2.5 g limit in crosswind.
- **G19. Fault coverage (F28):** ESC stuck-on, battery disconnect, sensor faults, detection latency, and multi-seed servo-fault rates.
- **G20. Contact (F04/F23):** event localisation or substepping and a friction regularisation inside the RK4 limit, if gear loads or tip-overs become decision metrics.
- **G21. Process (F29 extended):** CI with the fast physics gates; merge the PHYSICS.md / CONTROL.md / VALIDATION.md paragraphs from the engineers' reports; UI display of run status and validity.
- **G22. Hardware program (audit §6).** This is the only path to closing Milestones B and C. In order of value for this decision:
  1. installed and stopped-rotor drag (§6 #4);
  2. BOM and mass properties (§6 #1);
  3. axial prop maps for the tilt-2p2 front prop vs the quadplane pusher (§6 #3);
  4. pack tests including a low-SoC landing pulse (§6 #5).

  Items 1–3 decide 2p2 vs quadplane; item 4 decides battery sizing.

### 7.3 Claims in the engineers' reports that differ from the current tree

All reports were otherwise consistent with the code.

- **Landing T/W.** The electrical report gives 1.874 / 1.775 / 1.794, measured on an isolated tree. On the combined tree `enduranceEstimate` gives 1.813 / 1.726 / 1.749; §6 uses the current values. Reconcile when G9 surfaces the field.
- **Authority counts.** The authority report gives 2/6 (tilt-2p2) and 8/7 (tailsitter) insufficient/limited points; after the review's D1/D2 fixes they are 3/4 and 9/7.
- **Status counts.** The status report's "9 DOMAIN" predates the review's parked-rotor exclusion (D3); quadplane calm is now PASS.
- **Electrical report open issue 3** (P(V) "infeasible at 11 m/s") no longer fails. The branch fragility behind it remains (G14).

---

## 8. Reproduction

```sh
npm test                                                     # 555 tests; only the golden spot check fails until G3
node scripts/physics-metrics.js main --fly --compare <baseline-main.json>
node scripts/validate.js tilt-2p2,quadplane,tailsitter-quad --cases calm,wind90,gust --seed 0 --no-write
node scripts/validate.js --check                             # exits 3 until docs/validation is regenerated
node scripts/authority.js --designs main --no-write
node scripts/drag-budget.js --no-write
node scripts/convergence.js --workers 2                      # ≈ 17 min
node scripts/uncertainty-study.js --draws 512 --workers 3    # after G2
```

*Update (§0):* the test count has grown since the review, so read it from `npm test`. `node scripts/validate.js --check` still exits 3 (run at the §0 update): `mission-matrix.json` is fresh, but `robustness-seeds.json` has no provenance and is stale. `physics-metrics.js all` (no `--fly`) gives the §0.3 numbers.

*Update (§0.6, 2026-12-25, `4fc7756`):* `npm test` runs 734 tests, all pass (about 6 min). `node scripts/validate.js --check` exits 3, because the placement-study changes to `src/` changed the code hash; see the F29 row of §0.6. `node scripts/physics-metrics.js main` reproduces the §0.3 best-estimate column. `node scripts/drag-budget.js`, `node scripts/authority.js --no-write` and `node scripts/convergence.js --sections step --dts 2 --no-write` reproduce the stored drag budget, lifting-line check, authority screen and 2 ms convergence runs. Note that `convergence.js` has no `--help` and writes its outputs unless `--no-write` is given.
