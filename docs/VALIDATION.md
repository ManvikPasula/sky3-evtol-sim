# Sky 3-1 simulator: verification and validation

> **Status: current** (as of 2026-12-25, code `4fc7756`). Covers the test suite, the closed-loop mission matrix and seed sweep of the **seven presets** (`scripts/validate.js`), what fails and why, and the model limits behind every verdict. The matrix results were generated on 2026-12-24 on the audited physics. They still reproduce on the current code, but the automatic freshness check reports them as stale for a known, harmless reason: see [Freshness at `4fc7756`](#freshness-at-4fc7756). The motor-placement variants are not part of this matrix; their flown evidence is in [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md).

What has been checked, how, what passed, what failed, and what none of it proves.

**Read this first.** There is no flight-test, wind-tunnel or bench data for Sky 3-1 in this repository. Everything here is *verification* (the code solves its equations correctly) and *closed-loop robustness inside the model* (the controller flies the simulated aircraft). Agreement with a real aircraft is not demonstrated.

This edition is regenerated on the corrected physics: the audit fixes of `PHYSICS_AUDIT.md` (F01–F29), the follow-up gap fixes (`PHYSICS_AUDIT_RESPONSE.md` §7.2, G1–G22) and its five lead decisions (§0.1: D-G1, D-G1b, D-G2, D-G7, D-G17) and the best-estimate parameter set of `PARAMETER_SET.md`. The previous edition (committed matrix of 2026-12-22: 97/105 and 391/420, mission criteria only) is superseded. Section 4 lists every result that changed and why.

| Result set | File | Headline |
|---|---|---|
| Unit / property / integration tests | `tests/*.test.js` | 734/734 pass (66 files) on `4fc7756`, re-run 2026-12-26; 591/591 (53 files) when the matrix was generated (section 1) |
| Mission matrix, seed 0 | [`validation/mission-matrix.md`](validation/mission-matrix.md) / `.json` | **64/105 PASS**; 84/105 with the 20 DOMAIN-only runs counted as passes; mission criteria 87/105 |
| Seed sweep (0, 5, 9, 13) | [`validation/robustness-seeds.md`](validation/robustness-seeds.md) / `.json` | **248/420 PASS**; 334/420 with the 86 DOMAIN-only runs counted as passes; mission criteria 344/420 |
| Trade study (scores, ranks, requirement grades) | [`trade-study/results.md`](trade-study/results.md) / `.json` | see that file and [`TRADE_STUDY.md`](TRADE_STUDY.md) |

**How to read a pass count since the audit fixes** (lead decision D-G1, section 2.4): a run is a **pass** only if its mission criteria pass *and* no operational limit was broken. A run whose only problem is the rotor-model validity gate (**DOMAIN-only**) is scored on its mission criteria, so every pass count is given both ways: strict (DOMAIN-only = fail) and, in brackets, with the DOMAIN-only runs counted as passes. A verdict that differs between the two readings is "not established (model domain)". The status counts (pass / mission-fail / operational-limit / invalid-model-domain / solver / numerical) are reported next to every pass count.

### Provenance of the regenerated results

| | Mission matrix | Seed sweep |
|---|---|---|
| Generated (UTC) | 2026-12-24 00:35 | 2026-12-24 01:05 |
| Command | `node scripts/validate.js all --workers 2` | `node scripts/validate.js all --seeds 0,5,9,13 --workers 2` |
| Wall time (2 worker threads; 4-core machine shared with a 2-worker trade-study run part of the time) | 610 s | 1754 s |
| Git | `19ed725` + uncommitted changes in 11 of the 27 closure files | same |
| Code hash (sha256 of the static import closure of `scripts/validate.js`, 27 files) | `c8c0c18b45ad3be6…` | same |
| Node / platform | v22.23.5 / linux-x64 | same |
| Numerics | RK4, physics dt 2 ms, controller 250 Hz, sensor profile `realistic` | same |
| Seeds | wind seeds per case (`calm`/`cold`/`hot`/mismatch none, `wind0/90/180` 11/12/13, `gust` 3, `gust0` 4), sensor seed 1; the seed offset K is added to both | K = 0, 5, 9, 13 |

- The uncommitted closure files at generation time were `scripts/validate.js`, `src/control/controller.js`, `src/core/integrator.js`, `src/physics/aero.js`, `src/physics/model.js`, `src/physics/motor.js`, `src/physics/rotor.js`, `src/sim/faults.js`, `src/sim/simulator.js`, `src/vehicle/builder.js` and `src/vehicle/presets.js`. The git commit therefore does not identify the code; the code hash does. Every JSON carries the full provenance block (per-file hashes included). If the lead commits this tree unchanged, the per-file hashes stay the same and `--check` stays FRESH.
- `validate.js` hashes the closure before the first run and after the last and writes `codeChangedDuringRun: true` (and a warning) if they differ. Neither file carries the flag.
- `node scripts/validate.js --check` compares the recorded hash with the code on disk. It printed `FRESH` for both files after generation. Run it before quoting these numbers: any later edit to a file the matrix imports makes them stale.
- **Reproducibility check.** The matrix was first generated at 2026-12-23 16:58 (code hash `64acc5b1…`). Between the two runs only comments changed, in `src/physics/motor.js` and `src/sim/faults.js` (the only two per-file hashes that differ). The 00:35 matrix reproduces every value of the 16:58 matrix exactly: 0 differences over all 105 records, wall-clock fields excluded.
- The golden test (`tests/integration.test.js`, tilt-2p2 `gust` must reproduce `mission-matrix.json` exactly) passes against the new matrix (section 1).

### Freshness at `4fc7756`

`node scripts/validate.js --check` now prints `STALE` for both result files (exit code 3). This is expected and does not mean the numbers are wrong:

- **Why it says stale.** The check compares a hash of every file that `validate.js` imports. The motor-placement study (commits `812be87` to `4aa48d0`) changed 8 of those files: `src/physics/aero.js`, `model.js`, `rotor.js`, `src/sim/faults.js`, `simulator.js`, `src/vehicle/builder.js`, `presets.js`, and the new `placements.js`.
- **Why the numbers still stand.** Every one of those changes is an extension that is off or neutral for the seven presets: segmented boom drag (E1), wing pod beams (E2), a boom front extension (E3), a tilt-range clearance sweep (E4), a shared tilt servo with a cross-shaft (E5), an optional offset for a jammed servo plus a log of where it stopped (E6), the placement registry (E7) and the optional slipstream-swirl term (E10: `aero.slipstreamSwirl`, default off). The list is in [placement-study/PLAN.md](placement-study/PLAN.md) §2.4. `tests/builder-placement.test.js` checks that every preset builds exactly as it did without them.
- **Evidence.**
  - The placement study re-flew `validate.js` on the 7 presets (calm, `wind90`, `gust`; seed 0) and got results bit-identical to `mission-matrix.json` (7,006 values; PLAN deviation D2 item 11).
  - The two later E10 swirl fixes (`4aa48d0`) change only code that runs with swirl on.
  - A spot check on `4fc7756` during the 2026-12-25 documentation review (tilt-2p2 and tailsitter-quad, `calm` and `gust`, 4 runs, written to a scratch folder) matched the committed matrix in all 1,234 compared values (wall-clock fields excluded).
- **What to do.** Regenerate both files (section 7) the next time physics or control code changes, or before quoting a `FRESH` status. Until then `scripts/trade-study.js` treats the sweep as stale and drops the `transitionRobustness` criterion unless you pass `--allow-stale-validation` ([TRADE_STUDY.md](TRADE_STUDY.md#reproducing)).

## 1. Test suite

`npm test` runs `node --test` over every `tests/*.test.js` file. **Now (code `4fc7756`): 66 files, 734 tests, all passing.** The motor-placement study's final run gave 734/734 ([placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md) §13.7), and the 2026-12-26 documentation review re-ran the whole suite on `4fc7756`: 734/734 pass, 0 fail, 419 s wall (`node --test --test-concurrency=2 "tests/**/*.test.js"` on a 4-core machine shared with other jobs). The placement study added the last 13 files of the table (143 tests) and changed no older test file, so the per-file counts of the first 53 files still hold.

**When the matrix was generated:** 53 files, 591 tests. Full run: 591/591 pass, 2026-12-23 17:39 UTC, 420 s wall on the shared machine. It ran on the code of the matrix except for the comment-only edits in `motor.js`, `faults.js` and `src/vehicle/schema.js`. After both result files were regenerated, `tests/integration.test.js` (16 tests, including the golden seed-0 check against the new `mission-matrix.json`), `tests/result-status.test.js` (8) and `tests/scoring-vrs.test.js` (4) were run again on the final code: 28/28 pass (83 s).

| File (`tests/`) | Tests | What it verifies |
|---|---:|---|
| `math.test.js` | 6 | Euler/quaternion round trip, rotation vs DCM, tilt sign convention, linear solvers |
| `core.test.js` | 7 | Seeded RNG, ISA envelope, RK4 is 4th order, filter gain at cutoff, Dryden sigmas and autocorrelation vs theory, 1-cosine gust |
| `convergence.test.js` | 6 | F04: step-independent turbulence (fixed-clock realisation), controller-rate option, fresh / reset / worker reproducibility |
| `aero.test.js` | 27 | Analytic limits: lift slope, flat plate at 90 deg, roll/pitch damping and weathercock vs strip theory, flap and downwash geometry, Munk moment, lift does no work, continuity over all angles of attack |
| `unsteady-aero.test.js` | 17 | F15: separation lag reduces to the static model in steady flow, hysteresis and rate dependence, flap-dependent stall window, tail downwash lag |
| `liftingline.test.js` | 16 | F14: independent finite-wing check (Weissinger vs Glauert series, elliptic wing, Jones edge correction, sweep trend) |
| `rotor.test.js` | 22 | **BEMT vs momentum theory** (hover induced velocity within 3 %, figure of merit <= 1 in the ideal limit, Glauert limits), static thrust vs published APC/T-Motor values (+-15 %), density scaling, vortex-ring curve, edgewise trends, ground effect, stopped/folded rotor, table interpolation error |
| `rotor-diagnostics.test.js` | 6 | F10: BEMT solver diagnostics, table build checks, per-evaluation validity flags |
| `wake-selection.test.js` | 6 | F08: which rotor wakes a surface or body sees, identical in plant and controller, no self-wash |
| `motor.test.js` | 8 | Kt/Kv identity, power balance, analytic peak efficiency, motor + prop static points (+-15 %), ESC governor, braking and regeneration |
| `propulsion.test.js` | 5 | **Energy conservation** governor -> motor -> rotor to < 0.5 %, full-throttle equilibrium, folding under ESC braking |
| `electrical-coupling.test.js` | 7 | F01: simultaneous pack / bus / ESC / motor solve, power balance within 0.1 %, saturation, cold / low charge, no order dependence |
| `battery.test.js` | 7 | OCV tables, label vs integrated energy, cold derating, sag, worked cold example, thermal model |
| `battery-limits.test.js` | 12 | F02 / F19: current and voltage limits, cutoff vs absolute floor, protection states, brownout latch, conserved-charge semantics |
| `physics-model.test.js` | 8 | **Conservation laws**: angular momentum with rotors spinning and servos tilting, gyrostat precession; moment assembly including hub moments, ground effect, pack temperature, regeneration, Munk moment shift of the neutral point, static margin from simulation vs builder |
| `moving-geometry.test.js` | 14 | F05–F07: drag bodies turn with their tilt assembly, hinge-induced flow, moving CG / inertia and relative angular momentum |
| `servo-load.test.js` | 7 | F22: tilt-servo hinge moments, torque–speed–voltage line, back-drive under overload, end stops, jam fault |
| `ground.test.js` | 13 | Contact spring/damper analytics: static deflection, log decrement, friction stopping distance, energy, spin-down |
| `vehicle.test.js` | 35 | Mass properties vs closed forms, parallel-axis theorem, all 7 presets build consistently, parameter schema ranges |
| `tilt-clearance.test.js` | 3 | Tilt range inside the prop-strike-free range (10 mm disc margin) for every preset; prop-strike logged as an operational limit |
| `allocator.test.js` | 15 | WLS vs closed form, brute force and projected gradient on random problems, saturation priority, warm start, speed |
| `attitude.test.js` | 15 | Thrust-and-yaw attitude mapping, analytic 2nd-order step response, large-angle convergence |
| `mc.test.js` | 10 | Multicopter loops: limits, anti-windup, integrator rejection, step responses |
| `fw.test.js` | 13 | TECS steps and limits, underspeed protection, L1 line and loiter tracking, coordinated turn |
| `fw-surfaces.test.js` | 10 | Wing-borne control policy: surfaces first, differential thrust only where it is the better or only effector |
| `control-cruise.test.js` | 4 | Pitot flow-angle response, **flown steady cruise power vs trim within 0.5 %**, energy-corrected steady power, partial-conversion cruise option |
| `control-navigation.test.js` | 4 | Navigation-error magnitudes, reproducibility, `ideal` = truth |
| `control-quadchute.test.js` | 8 | Attitude/rate abort logic: persistence, recovering errors, manual roll reversals do not trigger it, Osprey departure is caught |
| `control-turbulence.test.js` | 2 | Turbulence estimate from wing lift response vs Dryden sigma_w |
| `control-estimator-stall.test.js` | 3 | D-G7 wind-estimate reset handling (PX4 convention); D-G17 flap-aware stall reference in the controller |
| `sensors-estimation.test.js` | 9 | F24: the wind estimate and the landing detector use measured signals only |
| `sim-start-state.test.js` | 3 | G6 fixed sensor-noise draw order; G13 initial charge and pack temperature, cold low-charge landing reported as LIMIT |
| `result-status.test.js` | 8 | F29 / F02 / F10 / F22: result status, limit gating, rotor-validity exposure, provenance and stale-result check |
| `scoring-vrs.test.js` | 4 | D-G1 scoring helpers, D-G1b time-averaged vortex-ring gate |
| `integration.test.js` | 16 | Full 6-DOF missions with realistic sensors: touchdown, hover power within 10 % of trim, crash criteria, model-mismatch plumbing, **golden seed-0 spot check against `mission-matrix.json`** |
| `sim-missions.test.js` | 17 | Campaign mission plans flown to completion by tilt-2p2, quadplane and tailsitter-quad |
| `sim-faults.test.js` | 16 | Plant-side rotor faults, `degraded` sensor profile, MIL-HDBK-1797 turbulence levels, ISA offset |
| `analysis.test.js` | 41 | **Trim vs theory** (equilibrium; momentum theory bounds hover power), power curve shape, energy balance, endurance closed forms, thermal analytic decay, scoring invariants, sensitivity and Monte-Carlo plumbing |
| `trim-equilibrium.test.js` | 7 | F03: trim holds rotor torque balance and the same bus solve as the plant; "no solution" vs "infeasible" |
| `trim-robustness.test.js` | 8 | G14 trim robustness near stall (+-0.2 K ambient sweeps); G15 rotor-table parity at hover |
| `authority.test.js` | 19 | F16 control-authority and open-loop stability screening |
| `g9-budget-fields.test.js` | 2 | G9 / F20 endurance-budget fields reach the trade study and SKY3-009a grading |
| `uncertainty.test.js` | 16 | F26 decision-level uncertainty study: distributions, Latin hypercube, paired draws, zero-perturbation identity |
| `campaign.test.js` | 24 | Campaign runner: variant builders, statistics / tie rules, composed energy, end-to-end quick run |
| `campaign-report.test.js` | 2 | Campaign report generation |
| `ui-aircraftMesh.test.js` | 14 | Mesh geometry, hinge rotations, prop visuals |
| `ui-analysis.test.js` | 13 | Analysis tab data handling |
| `ui-bundle.test.js` | 3 | Single-file bundle is self-contained and parses |
| `ui-coords.test.js` | 14 | NED to three.js axis mapping |
| `ui-format.test.js` | 17 | Unit formatting, CSV round trip, mock simulator |
| `ui-panels.test.js` | 4 | Environment/mission form mapping |
| `ui-plots.test.js` | 11 | Chart ticks, ring buffer, downsampling |
| `ui-scene.test.js` | 7 | Scene helpers |
| *Added by the motor-placement study* | | |
| `placements.test.js` | 11 | Placement registry (`src/vehicle/placements.js`): all 11 designs build and pass clearance, transport, packaging and the strike-free tilt check; parameter deltas are the plan's; `tilt-2p2@<id>` ids round-trip through `getPreset` |
| `builder-placement.test.js` | 14 | Builder and physics extensions E1–E6, E10: each one is off or neutral by default, so the 7 presets build bit-identically |
| `swirl-transition.test.js` | 2 | E10 slipstream swirl stays bounded when an edgewise lift rotor crosses the rotor-table edge (regression test for the swirl defect fixed in `4aa48d0`) |
| `swirl-fold.test.js` | 1 | E10 swirl of a folding prop below its fold speed is bounded (the second swirl fix) |
| `structures.test.js` | 15 | Preliminary structures (`src/analysis/structures.js`): beam and torsion models against closed forms, load-case formulas, manufacturability rubric |
| `placement-campaign.test.js` | 20 | Placement campaign design set, common random numbers, decision rules, uncertainty scope `placement`; the three-design campaign is untouched |
| `placement-verdicts.test.js` | 44 | `scripts/placement-verdicts.js`, the independent implementation of the placement decision rules, on hand-made inputs |
| `placement-carry-over.test.js` | 4 | Carry-over of swirl-off cache records to the fixed code's tag; a swirl-on record is never carried |
| `placement-flown-loads.test.js` | 6 | Flown loads against the structural load cases (synthetic fixtures) |
| `placement-figures.test.js` | 11 | Placement figure tooling on synthetic data |
| `placement-performance.test.js` | 2 | The placement performance generators reproduce the committed outputs from committed data |
| `ui-placement.test.js` | 9 | Placement selector, URL hash, design-JSON round trip, trade-study design sets |
| `ui-placement-mesh.test.js` | 4 | 3-D meshes of the placement designs |

Per-file counts of the first 53 files are from the 17:39 run (test titles matched to files); the 13 placement-study files are counted from their `test(...)` calls, and the total matches the 734 of the final run. The browser UI is additionally smoke-tested with `node scripts/ui-smoke.js` (add `--bundle` for the single-file build). This is not part of `npm test`.

### Trim vs flown

The trade study uses trimmed (steady-state) powers; the matrix flies them closed-loop.

| Preset | Hover W: trim / flown | Cruise W: trim / flown |
|---|---|---|
| tilt-2p2 | 1117 / 1118 | 222 / 214 |
| osprey | 1370 / 1373 | 296 / 279 |
| quadplane | 1060 / 1063 | 227 / 219 |
| tilt-tri | 1165 / 1164 | 271 / 259 |
| tailsitter-quad | 980 / 989 | 237 / 228 |
| tiltwing-tandem | 1121 / 1124 | 304 / 294 |
| tilt-quad | 1259 / 1260 | 246 / 236 |

Trim values: `node scripts/physics-metrics.js all` on the code of the matrix (quick trade-study evaluation at the best-estimate parameter set). Flown values: calm case of `mission-matrix.md`.

- Hover agrees within 0.9 % (tailsitter-quad +0.9 %, all others within +-0.3 %).
- Flown cruise reads 3.3–5.8 % below trim because the seed-0 sensor set draws a pitot scale of 1.026 (reads 2.6 % high), so the aircraft flies slower than its 17 or 18 m/s setpoint. Every preset gets the same draw (it comes first from the navigation-error stream, which the G6 change of the per-tick sensor draw order did not touch). The same aircraft flown without the scale error (`physics-metrics.js --fly`) gives 223.1 W for tilt-2p2 (trim 222.5), 227.0 W for the quadplane (226.9) and 240.1 W for tailsitter-quad (236.7, +1.4 %). The trade study flies its energy missions without this scale error.
- These agreements show that the controller flies the trimmed operating point (internal consistency). They say nothing about how close the trimmed power is to a real aircraft.

## 2. Closed-loop mission matrix

`scripts/validate.js`: 7 presets x 15 cases, full 6-DOF at 500 Hz, controller at 250 Hz, sensor profile `realistic`.

- In airplane mode every preset flies on its control surfaces (ailerons, elevator, rudder or their mixed forms). Differential thrust is added only on an axis where the surfaces are too weak or saturated, for example yaw on the rudderless tailsitter and tilt-wing (`control.fwDiffThrust: 'auto'`, the default; measured in [verification/cruise-control.md](verification/cruise-control.md)).
- `validate.js` also flies a motor-placement variant if you give its id, for example `node scripts/validate.js tilt-2p2@wingtip-tilt --cases calm --no-write`. The committed matrix covers only the seven presets.

### 2.1 Missions

- **transition-test**: take-off to 30 m, hover 4 s, front transition, cruise (30 s; 60 s in calm and mismatch cases), back transition, hover 4 s, land at 1 m/s.
- **hover-gust**: take-off to 20 m, 40 s position hold, land.

### 2.2 Cases

| Case | Mission | Temp | Wind / perturbation |
|---|---|---|---|
| `calm` | transition | 15 C | none |
| `wind0` / `wind90` / `wind180` | transition | 15 C | 6.5 m/s mean from 0 / 90 / 180 deg (head / cross / tail on the northbound track) + Dryden turbulence with W20 = 6.5 m/s |
| `cold` / `hot` | transition | -10 / +40 C | none |
| `gust` | hover-gust | 15 C | 6.5 m/s from 90 deg + Dryden + one 3.5 m/s, 3 s, 1-cosine gust at t = 25 s |
| `gust0` | hover-gust | 15 C | the same from 0 deg |
| `mismatch-mass` | transition | 15 C, calm | plant mass +15 % |
| `mismatch-thrust` | " | " | plant rotor thrust -8 % |
| `mismatch-cg-fwd` / `-aft` | " | " | plant CG 3 cm forward / aft |
| `mismatch-inertia-hi` / `-lo` | " | " | plant inertia +20 / -20 % |
| `mismatch-bias` | " | " | gyro bias 0.5 deg/s and accelerometer bias 0.1 m/s2 on each axis; navigation attitude bias 1 deg of tilt about north and about east, 2 deg heading (on top of the `realistic` random errors) |

In mismatch cases only the simulated aircraft is changed. The controller keeps the nominal model.

The 6.5 m/s is defined at 6 m height and grows as (h/6)^(1/7): the mean is about 7.7 m/s at the 20 m gust hover and 8.2 m/s at 30 m. The `cold` case starts with the pack cold-soaked at -10 C and full.

Since F04 the turbulence is one fixed-clock function of time per seed (1 ms knots, independent of the physics step). The same seed therefore gives a **different turbulence history** than in the previous edition: every seed-0 wind and gust cell is a new sample of the same statistics (section 4).

### 2.3 Mission criteria (`LIMITS` in `validate.js`; unchanged)

| Check | Limit | Applies to |
|---|---|---|
| Mission finished, no crash (any ground contact outside the landing is a crash) | - | all |
| Every landing contact incl. bounces: sink rate and total speed | <= 1.5 m/s | all |
| Thrust-axis tilt at each landing contact | <= 15 deg | all |
| Airborne load factor (worse of the control-rate and the 2 ms physics-step value) | within +-2.5 g | all |
| Altitude loss, front and back transition | < 3 m | transition |
| Altitude gain (balloon), front and back transition | < 3 m | transition |
| No transition abort | - | transition |
| Back-transition stall load: max over V >= 1.1 Vs of (stalled wing fraction x share of weight on the wing) | <= 0.25 | transition |
| Steady-cruise minimum airspeed (0.5 s filtered) | >= 1.15 Vs | transition |
| Maximum horizontal hold error (true position, so it includes navigation drift) | < 4 m (2 m target, reported only) | gust, gust0 |
| Last 2 s of steady hover and cruise: bus power std dev / RPM ripple / servo ripple | < 5 % / < 3 % / < 1 deg | calm, mismatch |

The mission matrix and the trade study use different gust numbers. The matrix pass check uses the true error of one seed-0 run. The trade study **scores** the controller's own error (section 5) and **grades** SKY3-009b on the worst true run.

A fully stalled wing while the rotors carry the weight (tailsitter or tilt-wing pitch-up) passes the stall check by design. The raw stalled fraction is still in the tables. The stalled fraction is now the *dynamic* separation of the F15 model (separation lag, flap-dependent stall), so a short excursion past the static stall angle is not counted as stalled while the flow is still attached.

### 2.4 Result status and limit gating (audit F29 / F02, lead decisions D-G1 / D-G1b)

Before the audit fixes the matrix verdict was the mission criteria alone. A run that produced NaN energy, held the battery at its voltage floor or used the rotor model outside its domain could still pass (F29, F02). Every run is now also gated on the simulator's own checks (`src/sim/simulator.js` `resultChecks`, thresholds `RESULT_LIMITS`, fixed on 2026-12-23 before any gated result was inspected) and gets one status, the first that applies:

| Status (tag) | Meaning | Gates (each a separate reason) |
|---|---|---|
| numerical-failure (NUMERIC) | no solution of the model: the run stops at the last finite state | any non-finite state / force / moment / rotor load / bus value; quaternion norm off by > 1e-6; rotor speed < 0; servo outside its travel; charge above full; pack temperature outside -100..300 C |
| solver-nonconvergence (SOLVER) | an inner solve did not converge | bus power-balance residual > 1e-6 of the load; any thrust-weighted time on a BEMT table node that missed its tolerance |
| invalid-model-domain (DOMAIN) | the rotor model was used outside its validated domain for > 1.0 weight-second (E = integral of the flagged rotors' thrust / weight dt) | off the BEMT table (parked rotors on their designated stopped-blade model excluded); vortex-ring band (below); negative-thrust (windmill) branch; tip Mach > 0.70 |
| mission-fail (FAIL) | a mission criterion of 2.3 failed | |
| operational-limit-violation (LIMIT) | the hardware could not have done it | cell current above its continuous rating > 10 s contiguous; any time with a loaded cell at the 2.5 V/cell floor; > 1.0 s contiguous below the 3.0 V/cell cutoff; pack outside -40..60 C; any BMS brownout; a tilt servo back-driven by an over-stall hinge moment > 0.1 s (F22); any time with a tilt servo beyond its prop-strike angle (disc within 10 mm of the airframe) |
| pass (PASS) | none of the above | |

- The rationale of every threshold is in `scripts/validate.js` `LIMITS`. Example for the 1.0 weight-second domain gate: a 20 % thrust error carried by the full weight for 1 s is about 1 m of height error, a third of the 3 m transition gates.
- **Scoring (D-G1).** A run with an operational-limit violation or a load-factor failure is never a pass. A run flagged *only* invalid-model-domain (mission criteria pass, no limit broken: "DOMAIN-only") is scored on its mission criteria, and every pass count is reported with the DOMAIN-only runs counted both as fails (strict) and as passes. The tables tag the first status that applies; "+ LIMIT" marks a FAIL or DOMAIN run that also broke an operational limit, so the tag never hides a limit violation. Helpers: `scoreRun`, `domainRobustVerdict`, `statusCounts` (exported by `src/sim/simulator.js` and re-exported by `validate.js`).
- **Vortex-ring gate (D-G1b).** Real vortex-ring state needs the wake to build up; a turbulence-driven instantaneous excursion of the descent ratio is not VRS. The band is -2 < V_c/v_h < -0.25 with mu < 1.5 lambda_h, as before, but V_c, V_ip and v_h are now summed over the last 20 rotor revolutions (capped at 2 s) per rotor before the ratios are formed: the ring build-up and break-away period of 20–50 revolutions measured by Stack, Caradonna & Savas (JAHS 50(3), 2005), with Johnson (NASA/TP-2005-213477) and Ahlin & Brown. The instantaneous exposure, a 50-revolution window, the minimum descent ratio and the exposure inside the Johnson core boundary (-1.5, -0.45; from secondary reproductions, not verified against the primary source) are reported, not gated. The landing descent rate (1 m/s) is unchanged and the same for every design.
- On the seed-0 matrix the averaging changes no status: every DOMAIN run is above 1.0 weight-second with the 20- and the 50-revolution window and with the instantaneous ratio, and no other run is above it with any of them (closest: tilt-tri `gust0`, instantaneous 0.995, averaged 0.75). Over the seed sweep the averaged and the instantaneous gate disagree in 1 of 420 runs (section 2.7).

### 2.5 Seed-0 results

Counts out of 8 environment / 7 mismatch / 15 runs: strict PASS, in brackets with the DOMAIN-only runs counted as passes, in square brackets the mission criteria alone.

| Preset | Environment (8) | Mismatch (7) | Total /15 | Statuses | Hover W | Cruise W | Gust error m, side / head |
|---|---|---|---|---|---:|---:|---|
| tailsitter-quad | 6 (6) [6] | 7 (7) [7] | **13 (13) [13]** | PASS 13, FAIL 2 | 989 | 228 | 0.69 / 1.08 |
| tilt-tri | 4 (8) [8] | 7 (7) [7] | **11 (15) [15]** | PASS 11, DOMAIN 4 | 1164 | 259 | 0.53 / 0.57 |
| tilt-2p2 | 3 (7) [8] | 7 (7) [7] | **10 (14) [15]** | PASS 10, DOMAIN 4, LIMIT 1 | 1118 | 214 | 0.93 / 0.56 |
| quadplane | 3 (7) [8] | 7 (7) [7] | **10 (14) [15]** | PASS 10, DOMAIN 4, LIMIT 1 | 1063 | 219 | 0.61 / 0.58 |
| tilt-quad | 3 (7) [8] | 7 (7) [7] | **10 (14) [15]** | PASS 10, DOMAIN 4, LIMIT 1 | 1260 | 236 | 0.57 / 0.57 |
| osprey | 3 (7) [7] | 5 (5) [5] | **8 (12) [12]** | PASS 8, DOMAIN 4, FAIL 3 | 1373 | 279 | 2.53 / 0.71 |
| tiltwing-tandem | 2 (2) [2] | 0 (0) [0] | **2 (2) [2]** | PASS 2, FAIL 13 (1 of them + LIMIT) | 1124 | 294 | 0.57 / 0.62 |
| **All** | **24 (44) [47] / 56** | **40 (40) [40] / 49** | **64 (84) [87] / 105** | PASS 64, DOMAIN 20, FAIL 18, LIMIT 3 | | | |

- The DOMAIN runs are `wind0`, `wind90`, `wind180` and `gust` for tilt-2p2, quadplane, tilt-tri and tilt-quad, and `wind0`, `wind90`, `gust` and `gust0` for the Osprey (its `wind180` is a FAIL). The tailsitter and the tilt-wing are never flagged (averaged VRS exposure at most 0.20 and 0.03 weight-seconds).
- The LIMIT runs are the three `cold` cases of tilt-2p2, quadplane and tilt-quad (section 3). The tilt-wing `cold` run breaks the same limit on top of its mission failure.
- Ranking by seed-0 pass count is not established for most pairs: tailsitter-quad 13 lies inside the 10–14 range of tilt-2p2 and quadplane (D-G1 both ways). One seed per cell is a spot check; the seed sweep (2.7) is the larger sample.

### 2.6 Limit and vortex-ring exposure (pre-registered rows)

Worst value over the 15 seed-0 runs of each preset (the case in brackets). VRS = time-averaged gated exposure, weight-seconds (gate 1.0); "instant." = the instantaneous diagnostic; core = exposure inside the Johnson core boundary (time-averaged ratios); off-table = gated part (stopped-blade part excluded).

| Preset | VRS (gated) | VRS instant. | VRS core | Min descent ratio | Off-table | Prop strike s | Servo overload s | Peak cell A (cont. 45) | Peak \|f\| g (limit 2.5) | Limit violations |
|---|---|---|---|---|---|---|---|---|---|---|
| tilt-2p2 | 4.25 (wind0) | 4.07 | 0.48 | -2.37 | 0.12 | 0 | 0 | 42.9 (gust) | 1.91 (wind90) | cold: voltage floor 0.050 s |
| quadplane | 3.86 (wind0) | 4.02 | 0.65 | -3.10 | 0.23 | — | — | 40.2 | 1.67 | cold: voltage floor 0.008 s |
| tailsitter-quad | 0.20 | 0.26 | 0 | -0.86 | 0.01 | — | — | 37.4 | 2.27 (wind180) | none |
| tilt-tri | 5.45 (wind0) | 5.22 | 0.94 | -2.74 | 0.08 | 0 | 0 | 35.7 | **2.44** (wind90) | none |
| tilt-quad | 3.11 (wind0) | 3.27 | 0.36 | -2.69 | 0.07 | 0 | 0 | 45.0 (gust0) | 2.07 | cold: voltage floor 0.018 s |
| osprey | 6.69 (wind90) | 6.78 | **2.59** | -3.35 | 0.04 | 0 | 0 | 38.2 | 2.39 (wind180) | none |
| tiltwing-tandem | 0.03 | 0.15 | 0 | -0.83 | 0.04 | 0 | 0.07 (wind90) | 45.0 (mm-mass) | 2.09 | cold: voltage floor 0.010 s |

- **Where the VRS exposure is.** In the 20 DOMAIN runs 60–100 % of the per-phase domain exposure (median about 90 %; all flags, so a lower bound for the vortex-ring part) is in the `land` phase: the 1 m/s commanded descent plus about 0.7 m/s rms vertical turbulence. In `wind180` 10–19 % is in the back transition. Only the Osprey reaches the Johnson core in a material amount (2.2–2.6 weight-seconds in `wind0`/`wind90`). In calm air the tilting designs collect 0.8–0.98 weight-seconds of averaged vortex-ring exposure, almost all of it in the back transition (tilt-2p2 0.82, tilt-tri 0.83, tilt-quad 0.92; tilt-quad `mismatch-mass` 0.98): they pass, but within 2–20 % of the gate, so a small change of the back-transition schedule could flip those cells to DOMAIN.
- **Load factor.** tilt-tri `wind90` reaches 2.44 g against the 2.5 g limit (control rate 2.36 g): the pull-up at fixed-wing entry when the first airspeed fusion corrects the wind estimate (F24; with the former truth-lag wind estimate the same run peaks at 1.47 g, section 4).
- Prop strike: 0 s in every run (tilt limits now inside the strike-free range, section 4). Servo overload: 0.07 s at most (tilt-wing `wind90`), under the 0.1 s gate. Peak cell current reaches the 45 A continuous rating briefly (tilt-quad, tilt-wing); the gate is 10 s contiguous and is not approached.

### 2.7 Seed sweep

Seed offset K shifts every Dryden seed and the sensor-noise / navigation-error seed; K = 0 is the matrix. 420 runs (7 presets x 15 cases x 4 seeds). The 105 seed-0 runs of the sweep reproduce the matrix exactly (0 differences).

| Preset | Old pass /60 | New: strict (DOMAIN-only as pass) [mission criteria] /60 | Statuses | Limit or load violations |
|---|---:|---|---|---|
| tailsitter-quad | 49 | **49 (49) [49]** | PASS 49, FAIL 11 | 0 |
| tilt-tri | 60 | **42 (58) [58]** | PASS 42, DOMAIN 18 | 2 (load factor 2.51 / 2.63 g, `wind90` s9 / s13) |
| tilt-2p2 | 60 | **39 (57) [60]** | PASS 39, DOMAIN 18, LIMIT 3 | 3 (`cold` voltage floor) |
| quadplane | 60 | **39 (57) [60]** | PASS 39, DOMAIN 18, LIMIT 3 | 3 (`cold` voltage floor) |
| tilt-quad | 60 | **38 (56) [60]** | PASS 38, DOMAIN 18, LIMIT 4 | 4 (`cold` voltage floor) |
| osprey | 49 | **32 (48) [48]** | PASS 32, DOMAIN 17, FAIL 11 | 0 |
| tiltwing-tandem | 53 | **9 (9) [9]** | PASS 9, FAIL 51 | 6 (4 `cold` voltage floor, 2 `wind90` servo overload) |
| **All** | **391/420** | **248 (334) [344] / 420** | PASS 248, DOMAIN 89, FAIL 73, LIMIT 10 | 18 |

Three DOMAIN runs are not DOMAIN-only and count as failures both ways: Osprey `wind180` s5 (mission failure) and tilt-tri `wind90` s9 and s13 (load factor above 2.5 g). Hence 248 + 86 = 334.

Passed seeds out of 4 per case, new / old. New is the strict count; "(n)" = with the DOMAIN-only runs counted as passes, "[n]" = mission criteria alone, each shown only where it differs. Bold = not every seed passes strictly.

| Preset | calm | wind0 | wind90 | wind180 | cold | hot | gust | gust0 | mm-mass | mm-thrust | mm-cg-fwd | mm-cg-aft | mm-inertia-hi | mm-inertia-lo | mm-bias |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tailsitter-quad | 4 / 4 | **1** / 1 | **0** / 0 | 4 / 2 | 4 / 4 | 4 / 4 | 4 / 4 | **3** / 4 | **3** / 4 | 4 / 4 | 4 / 3 | **2** / 4 | 4 / 4 | 4 / 4 | 4 / 3 |
| tilt-tri | 4 / 4 | **0 (4)** / 4 | **0 (2)** / 4 | **0 (4)** / 4 | 4 / 4 | 4 / 4 | **1 (4)** / 4 | **1 (4)** / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 |
| tilt-2p2 | 4 / 4 | **0 (4)** / 4 | **0 (4)** / 4 | **0 (4)** / 4 | **1 [4]** / 4 | 4 / 4 | **1 (4)** / 4 | **1 (4)** / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 |
| quadplane | 4 / 4 | **0 (4)** / 4 | **0 (4)** / 4 | **0 (4)** / 4 | **1 [4]** / 4 | 4 / 4 | **1 (4)** / 4 | **1 (4)** / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 |
| tilt-quad | 4 / 4 | **0 (4)** / 4 | **0 (4)** / 4 | **0 (4)** / 4 | **0 [4]** / 4 | 4 / 4 | **0 (4)** / 4 | **2 (4)** / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 | 4 / 4 |
| osprey | 4 / 4 | **0 (4)** / 4 | **0 (4)** / 4 | **0** / 1 | 4 / 4 | 4 / 4 | **0 (4)** / 4 | **0 (4)** / 4 | 4 / 4 | 4 / 4 | **0** / 0 | **0** / 0 | 4 / 4 | 4 / 4 | 4 / 4 |
| tiltwing-tandem | **0** / 4 | **1** / 1 | **0** / 3 | **0** / 2 | **0** / 4 | **0** / 4 | 4 / 4 | 4 / 4 | **0** / 3 | **0** / 4 | **0** / 4 | **0** / 4 | **0** / 4 | **0** / 4 | **0** / 4 |

**The three designs of the comparison (D-G1, both readings).**

| | tilt-2p2 | quadplane | tailsitter-quad |
|---|---|---|---|
| Strict pass /60 | 39 | 39 | 49 |
| With DOMAIN-only runs as passes | 57 | 57 | 49 |
| Mission criteria /60 | 60 | 60 | 49 |
| Status counts | PASS 39, DOMAIN 18, LIMIT 3 | PASS 39, DOMAIN 18, LIMIT 3 | PASS 49, FAIL 11 |
| Limit violations | 3 (`cold`, voltage floor 10–50 ms) | 3 (`cold`, 8–12 ms) | 0 |
| Max VRS exposure, weight-s (gate 1.0) / Johnson core | 4.78 / 0.63 | 5.34 / 0.73 | 0.75 / 0.09 |
| Worst back-transition stall load (gate 0.25) | 0.03 | 0.04 | 0.85 |
| Worst transition altitude loss / balloon, m (gate 3) | 0.66 / 0.65 | 0.46 / 0.71 | 2.91 / 5.87 |
| Worst gust hold error, m (gate 4) | 0.93 | 0.80 | 4.08 |
| Peak load factor, g (limit 2.5) | 2.28 | 1.67 | 2.27 |

- tilt-2p2 vs quadplane: equal in both readings (39 / 57), so "no difference" is established.
- tailsitter-quad vs tilt-2p2 or quadplane: 49 > 39 strict, 49 < 57 with the DOMAIN-only runs as passes. The pass-count ranking is **not established (model domain)**. What is established: the tailsitter's 11 failures are mission failures (back-transition stall load, balloon or altitude loss in wind, fixed-wing aborts, one gust hold 0.08 m over the limit, three calm-air stall loads of 0.25–0.30) inside the model's domain; the other two designs have no mission failure in 120 runs, and their 36 DOMAIN-only runs are flagged mostly in the landing descent in turbulence, where the rotor model is outside its validated domain.

**Vortex-ring gate over the sweep.** The time-averaged gate and the instantaneous diagnostic disagree in 1 of 420 runs: tilt-quad `gust0` s5 (averaged 0.98, instantaneous 1.33 weight-seconds) is a PASS that the instantaneous ratio would have flagged. The 50-revolution window would change 3 statuses (tilt-tri `gust0` s5 and tilt-quad `gust` s9 would pass; tilt-quad `mismatch-mass` s5, averaged 0.996 against the 1.0 gate, would be flagged). Closest non-flagged runs: tilt-quad `mismatch-mass` s5 0.996, tilt-quad `mismatch-mass` s0, `gust0` s5 and `hot` s9 0.98. Prop strike: 0 s in every run. Servo overload: tilt-wing `wind90` s9 1.25 s and s13 0.26 s (gate 0.1 s), everything else 0.

Worst values per preset x case over the seeds (altitude loss, balloon, touchdown, gust error, speed margin, stall load, VRS exposure): `robustness-seeds.md`. In that file "-1.00" in the altitude-loss and balloon columns of the gust rows means "not applicable".

## 3. Every remaining failure

Every run of the seed sweep that is not a pass and not DOMAIN-only: 73 FAIL, 10 LIMIT and 3 DOMAIN runs with a mission or load failure (86 of 420). Seed-0 entries are the failures of the mission matrix. s = seed offset; values are the failed metric against the limit of section 2.3 / 2.4. The 86 DOMAIN-only runs are listed in section 2.7.

| Preset, case | Failing seeds (value) | Count |
|---|---|---:|
| osprey `wind180` | s0: front-transition abort on body rate at 33.8 s, ground impact 24.0 m/s. s5: abort at 33.6 s (rate), no crash, touchdown 1.61 m/s and 18.3 deg (+ VRS 1.58). s9: abort at 32.7 s, impact 16.6 m/s. s13: abort at 24.8 s (pitch error), impact 20.5 m/s | 4 |
| osprey `mismatch-cg-fwd` | all four seeds: front-transition abort on pitch error at 27.4–28.9 s | 4 |
| osprey `mismatch-cg-aft` | touchdown tilt 17.2 / 16.2 / 16.6 deg (s0 / s5 / s9; limit 15); hover bus-power std 6 / 9 / 13 % (s5 / s9 / s13; limit 5 %) | 4 |
| tailsitter `wind0` | s0: balloon 5.87 m, stall load 0.80. s9: stall 0.83. s13: stall 0.31 | 3 |
| tailsitter `wind90` | s0: fixed-wing abort on body rate at 29.1 s. s5: stall 0.85. s9: stall 0.64. s13: fixed-wing abort at 27.6 s | 4 |
| tailsitter `gust0` | s5: hold error 4.08 m (4) | 1 |
| tailsitter `mismatch-mass` | s9: stall 0.27 | 1 |
| tailsitter `mismatch-cg-aft` | s9: stall 0.30. s13: stall 0.253 | 2 |
| tilt-tri `wind90` | s9: load factor 2.51 g. s13: 2.63 g (limit 2.5; both also DOMAIN) | 2 |
| tilt-2p2 `cold` | s0 / s5 / s13: cell at the 2.5 V floor for 0.050 / 0.010 / 0.030 s (LIMIT; mission criteria pass) | 3 |
| quadplane `cold` | s0 / s5 / s13: 0.008 / 0.008 / 0.012 s (LIMIT) | 3 |
| tilt-quad `cold` | s0 / s5 / s9 / s13: 0.018 / 0.029 / 0.097 / 0.008 s (LIMIT) | 4 |
| tiltwing-tandem, all 13 transition cases | 51 of 52 runs fail (only `wind0` s5 passes): back-transition stall load 0.28–0.82 in all 50 that reach the back transition; also balloon 3.06–5.22 m (20 runs), back altitude loss 3.09–5.97 m (20), front altitude loss 5.68 / 3.08 m (`wind90` s0 / s13), fixed-wing abort on pitch error (`wind90` s9). Limits on top: `cold` voltage floor at every seed (up to 0.048 s), `wind90` servo overload 1.25 s (s9) and 0.26 s (s13) | 51 |

### 3.1 Root causes

The causes below are engineering diagnoses from the run data and the A/B runs of section 4, not proofs.

| Failure group | Cause | What would change it |
|---|---|---|
| Vortex-ring exposure (DOMAIN) of the lift-rotor designs in wind and gust | The 1 m/s landing descent in turbulence puts lightly loaded lift rotors into the vortex-ring band for long enough to build a ring (20-revolution average). The flag says the momentum/BEMT loads are not valid there; it is not a predicted crash. The Osprey reaches the Johnson core in `wind0`/`wind90`. | A validated VRS rotor model or flight data. The landing descent rate is fixed and identical for every design (D-G1b), so it is not a design variable here. |
| `cold` LIMIT (tilt-2p2, quadplane, tilt-quad; tilt-wing on top of its FAIL) | A full pack cold-soaked at -10 C sags to the 2.5 V/cell floor for 8–50 ms at the take-off power peak (about 2.4 kW). Physics, not a numerical artefact: the cold internal resistance (F19) and the coupled bus solve (F01) are on, and the limiter holds the floor. | Pre-warming the pack (the SKY3-008 cold endurance case assumes a pre-warmed pack), a gentler take-off climb, or more cells in parallel. |
| Tilt-wing back transition (every transition case) | The F15 flap-dependent stall window lowers the stall angle with the flaps down; the back-transition schedule decelerates through 1.1–1.2 Vs with the flaps deployed and the wing stalls (stall load 0.3–0.8). With the flap-dependent stall switched off 12 of the 13 failing seed-0 runs pass their mission criteria. The constants of that window are generic literature values (section 6). | A back-transition schedule with stall margin at the flapped stall angle, a different flap schedule, or a calibration of ΔCLmax with flap data. The verdict is model-limited until then. |
| Osprey `wind180` (departure) | The front transition pitches away in reverse flow when accelerating downwind. The quad-chute detects it, but there is no pitch authority left to recover (nacelles at the aft limit, elevator saturated). Weak hover pitch authority is structural: with both rotors on one lateral line, the hover pitch moment comes from tilting the nacelles (plus the elevator once there is airspeed); there is no cyclic. | An into-wind transition heading (the mission option `transitionHeading: 'into-wind'` exists but the matrix flies `'track'`), cyclic or a tail fan. None of these was evaluated here. |
| Osprey `cg-fwd` / `cg-aft` | A 3 cm forward CG shift exceeds the pitch authority in the front transition (abort on every seed); the aft CG lands with 16–19 deg thrust-axis tilt. | Tighter CG limits or more pitch authority |
| Tailsitter, wind cases | It must decelerate close to stall before pitching up. A gust or about 1 deg of angle-of-attack error either stalls the wing, balloons or makes it sink; the failing check changes with every switch (section 4.1). In calm air with model mismatch it reaches stall loads of 0.25–0.30 in 3 of 28 runs. The turbulence margin of the back transition is not applied to tailsitters (rotor lift depends on wing attitude). | A different back-transition strategy; more wing |

These are reported as properties of the design plus this controller. A better controller might recover some; the criteria were not loosened. The previous edition's sensor A/B (navigation and pitot scale errors off) was made on the old code and is not repeated here.

## 4. Changes since the audit fixes

Old = the committed matrix and seed sweep of the previous edition (generated 2026-12-22 on the pre-audit code, no provenance block, verdict = mission criteria). New = this edition. The comparison script is `compare.mjs` in the regeneration scratch; the A/B runs fly the current code with one model-form switch (section 7). A cause is named only where an A/B run or a direct measurement isolates it; otherwise the entry says what was ruled out.

**Three things change every comparison at once.**

1. **New gates, not new flights.** The old verdict was the mission criteria alone. The model-domain and operational-limit gates (F29 / F02 / F10 / F22, D-G1 / D-G1b) are new, so a run that was a PASS can become DOMAIN or LIMIT with an identical flight.
2. **New turbulence histories (F04).** The turbulence is now one fixed-clock function of time per seed (1 ms knots, five draws per knot in a fixed order) instead of one draw per physics step. The statistics are the same; the history is not. Every seed-0 cell with turbulence (`wind0/90/180`, `gust`, `gust0`) is a new sample, so a pass/fail change there can be sampling alone. The seed sweep (four samples per cell) is the comparison that can separate sampling from physics.
3. **Corrected physics and parameters** (F01–F28, G-fixes, cruise-surface policy, tilt-range rule, D-G2 parameter set), which change the calm and mismatch cells deterministically.

### 4.1 Seed-0 matrix: status changes (37 of 105; mission verdict changed in 14)

| Runs | Old → new | Cause | Evidence |
|---|---|---|---|
| tilt-2p2, quadplane, tilt-tri, tilt-quad: `wind0`, `wind90`, `wind180`, `gust`; Osprey: `wind0`, `wind90`, `gust`, `gust0` (20) | PASS → DOMAIN; mission criteria still pass | **New vortex-ring validity gate** (F10 / F29, time-averaged per D-G1b). The old code had no such gate. Averaged exposure 1.09–6.69 weight-seconds against the 1.0 gate. | 60–100 % of the exposure is in the `land` phase (1 m/s descent in about 0.7 m/s rms vertical turbulence). The instantaneous and the 50-revolution gates give the same statuses. |
| tilt-2p2, quadplane, tilt-quad `cold` (3) | PASS → LIMIT; mission criteria still pass | **New operational limit** (F02: any time with a loaded cell at the 2.5 V absolute floor) on the coupled cold pack (F01 / F19). | tilt-2p2: at t = 2.14–2.16 s of the take-off climb (2.39 kW, pack -9.9 C, full charge) the loaded cell reaches 2.5 V for 0.050 s; the limiter sheds 0.003 Wh. Quadplane 0.008 s, tilt-quad 0.018 s. The Osprey, tilt-tri and tailsitter `cold` runs stay above the floor. |
| tiltwing-tandem: `calm`, `wind90`, `wind180`, `cold`, `hot` and 6 mismatch cases (11) | PASS → FAIL (`cold` FAIL + LIMIT) | **F15 flap-dependent stall window.** With the flaps down in the back transition the wing stalls earlier: back-transition stall load 0.32–0.76 (old 0.04–0.08), plus balloons of 3.1–5.0 m in four cases. | A/B with `aero.flapStall: false` on the current code: all 13 tilt-wing transition runs pass their mission criteria except `mismatch-mass` (back altitude loss 4.06 m); `cold` is then LIMIT only. D-G17 (the controller uses the same flap-dependent stall angle) is in both arms; on its own it reduced the calm balloon (section 4.3). |
| tiltwing-tandem `wind0`, `mismatch-mass` (2) | FAIL → FAIL | Same mechanism; `mismatch-mass` improved (altitude loss 6.85 → 3.78 m, stall load 0.74 → 0.28). | `wind0` passes with `flapStall: false`; `mismatch-mass` still fails (4.06 m). |
| osprey `wind180` (1) | PASS → FAIL (front-transition abort on body rate at 33.8 s, ground impact 24 m/s) | **Not attributable to one fix.** This cell failed 3 of 4 seeds before (s5 and s9 crashed, s13 aborted); seed 0 now draws a new turbulence history (F04) and joins them. Structural cause unchanged: weak hover pitch authority when accelerating downwind (section 3). | Ruled out: F15 aero (all three F15 effects off: same abort and crash at 22.8 m/s), the cruise-surface policy (`fwDiffThrust: 'on'`: same), D-G7 (reset handling off: same). With the former truth-lag wind estimate the transition still aborts (35.8 s, pitch error) but does not crash. |
| tailsitter-quad `mismatch-bias` (1) | FAIL → PASS (back-transition altitude loss 3.07 → 2.54 m) | **F15 separation lag.** Calm case, no turbulence. The old run missed the 3 m gate by 0.07 m. | With the F15 effects off the current code fails it again (3.27 m). |
| tailsitter-quad `wind180` (1) | FAIL → PASS | F15 separation lag, on a new turbulence history (F04). | F15 off: fails (back-transition stall load 0.67). |
| tailsitter-quad `wind0`, `wind90` (2) | FAIL → FAIL, failing checks changed | Still fails. `wind0`: stall load 0.87 → balloon 5.87 m + stall load 0.80. `wind90`: altitude loss 3.57 m → fixed-wing abort on body rate at 29.1 s (no back transition flown). The seed-0 failure mode is sensitive to every switch. | `wind90`: reset handling off → balloon 4.92 m only; truth-lag estimate → altitude loss 4.94 m + stall 0.88; F15 off → loss 4.89 m + balloon 4.34 m + stall 0.92. Fails in every arm. |
| osprey `mismatch-cg-fwd`, `mismatch-cg-aft` (2) | FAIL → FAIL | Unchanged mechanism (front-transition abort on pitch error at 28.9 s; touchdown tilt 19.4 → 17.2 deg). | |

### 4.2 Seed-0 matrix: key metrics that changed without a status change

| Metric | Old → new | Cause | Evidence |
|---|---|---|---|
| First-hover power in the wind cases (2 s window) | up to +-47 %: tilt-2p2 `wind0` 844 → 1255 W, `wind180` 1438 → 1157 W; tilt-quad `wind0` 1018 → 1426 W | **New turbulence history (F04).** | Probe of tilt-2p2 `wind0` (first hover only): window-mean vertical wind 0.12 → 1.07 m/s (downdraft), wing AoA -0.7 → -6.8 deg, wing lift +10.4 % → -8.4 % of the weight. One 2 s window of one turbulence history is not a design metric; the calm hover power is (+-1 % of trim). |
| Touchdown tilt in `gust0` | 0.4–1.4 → 4.3–4.5 deg (tilt-2p2, quadplane, tilt-tri, tilt-quad); Osprey 0.6 → 8.0 deg | New turbulence history (F04): all four designs meet the same gust at touchdown. In `wind0` the tilts went down, in `wind180` some went up. | Landing detector on true contact: 3.8 deg; truth-lag wind estimate: 4.3 deg (tilt-2p2). Largest touchdown tilt of a passing or DOMAIN run: 8.9 deg (Osprey `mismatch-mass`); limit 15 deg, exceeded only by the Osprey `mismatch-cg-aft` failure (17.2 deg). |
| `wind90` front-transition energy and peak load factor | tilt-2p2 1.82 → 3.01 Wh, quadplane 1.71 → 2.81, tilt-tri 1.90 → 2.68, tilt-quad 2.33 → 3.77, Osprey 1.61 → 3.79; tilt-tri peak 1.55 → 2.36 g (2.44 g at the physics step) | **F24 measured wind estimate.** The front transition starts with the wind estimate held from hover; the first airspeed fusion corrects it in the transition and the guidance responds. Accepted as a real cost of flying without privileged wind knowledge (D-G7); the estimator mode is a pre-registered sensitivity row of the campaign. | Truth-lag A/B, same cells: 1.56 / 1.57 / 1.49 / 1.87 / 1.51 Wh and 1.43–1.47 g. For these five designs the D-G7 reset handling changes the front-transition energy by < 1 % (gap-fix report). |
| Calm hover power | tilt-2p2 1095 → 1118 W (+2.1 %), quadplane 1044 → 1063 (+1.8 %), tailsitter 963 → 989 (+2.7 %); the others -0.6 … +0.0 % | **D-G2 parameter set**: MN501-S winding resistance (63 / 45 mOhm, the motor of tilt-2p2, quadplane and tailsitter) | `PARAMETER_SET.md`: hover +13.2 / +10.3 / +10.4 W from the resistance alone; flown hover = trim within 0.9 %. |
| Calm cruise power, tilt-tri | 249 → 259 W (trim 260 → 271 W) | **F05 drag bodies turn with their tilt assembly**: the stopped rear lift nacelle stands vertical in cruise, cross-flow area 0.00319 m² instead of the streamlined 0.00134 m². D-G2 adds +2.7 W. | Trim at the old parameter set on the corrected code 268.7 W; at the new set 271.4 W. Other presets' calm cruise moved by < 3 %. |
| Back-transition energy, calm, tilt-quad | 1.09 → 0.77 Wh (tilt-2p2 0.64 → 0.65, tilt-tri 0.71 → 0.66) | **Tilt-range rule** (servo limits inside the prop-strike-free range: tilt-quad front -14 deg, rear -9 deg instead of -20). With the old limits every transition test checked (calm, `wind0`, `wind180`) of tilt-2p2, tilt-tri and tilt-quad would now be LIMIT (2.0–7.8 s beyond the strike angle). | Gap-fix A/B, same code, old vs new limits: tilt-quad 1.08 → 0.77 Wh, back transition +0.1 s; tilt-2p2 and tilt-tri energy unchanged or lower, up to 0.9 s longer. Prop-strike time 0 s in every run. |
| Back-transition energy and altitude loss, tailsitter (calm and mismatch) | energy 0.82 → 1.02 Wh, altitude loss 2.10 → 0.50 m (calm) | Not isolated by an A/B run. Candidates: the F15 separation lag and the D-G2 Oswald factor of the tailsitter wing (0.78 → 0.91). | F15 off on `mismatch-bias`: loss 3.27 m (current 2.54 m). |

### 4.3 Seed sweep: what changed and why

Old 391/420 (mission criteria only) → new 248/420 strict, 334 with the DOMAIN-only runs as passes, 344 on the mission criteria alone. The 143 lost strict passes split into:

| Part | Runs | Cause |
|---|---:|---|
| DOMAIN-only (mission criteria pass, rotor model outside its domain) | 86 | New vortex-ring gate (section 4.1). 18 each for tilt-2p2, quadplane and tilt-quad (all 12 `wind0/90/180` runs plus 6 of the 8 `gust`/`gust0` runs), 16 for tilt-tri (its `wind90` s9 / s13 also break the load limit) and 16 for the Osprey (`wind0`, `wind90`, `gust`, `gust0` at every seed). None for the tailsitter or the tilt-wing. |
| LIMIT only (mission criteria pass) | 10 | New voltage-floor limit in `cold`: tilt-2p2 and quadplane 3 of 4 seeds (s9 stays above the floor), tilt-quad 4 of 4. |
| Additional mission failures | 47 (29 → 76) | Tilt-wing +44, tilt-tri +2, Osprey +1; tailsitter 11 → 11 in different cells (below). |

Per preset:

| Preset | Old → new mission-criteria failures | What changed | Cause |
|---|---|---|---|
| tiltwing-tandem | 7 → 51 | Every transition case fails at almost every seed (stall load 0.28–0.82). | F15 flap-dependent stall window (section 4.1: 12 of 13 seed-0 runs pass with it switched off; `wind90` s9 then passes its mission criteria too but is LIMIT on servo overload 0.18 s). The servo-overload limit itself is new (F22). |
| tilt-tri | 0 → 2 | `wind90` s9 / s13 exceed the 2.5 g limit (2.51 / 2.63 g). | F24 measured wind estimate: the pull-up at fixed-wing entry. With the truth-lag estimate the same seeds peak at 1.56 / 1.44 g and pass their mission criteria. |
| osprey | 11 → 12 | `wind180` fails at all four seeds (was 3). `mismatch-cg-fwd` / `-aft` 0/4 as before. | `wind180`: section 4.1 (seed 0 joins the three seeds that already failed). |
| tailsitter-quad | 11 → 11 | Better: `wind180` 2 → 4/4, `mismatch-cg-fwd` 3 → 4, `mismatch-bias` 3 → 4. Worse: `gust0` 4 → 3 (s5 hold error 4.08 m), `mismatch-mass` 4 → 3 (s9 stall 0.27), `mismatch-cg-aft` 4 → 2 (s9 0.30, s13 0.253). `wind0` 1/4 and `wind90` 0/4 unchanged. | F15 moves individual cells both ways at the stall-load gate: with the F15 effects off, `mismatch-bias` s0 and `wind180` s0 fail again, and `mismatch-cg-aft` s9 passes (0.23). The `gust0` s5 failure is not the wind estimator (truth-lag: 4.03 m). The tailsitter's back transition sits close to the 0.25 stall-load gate even in calm air. |
| tilt-2p2, quadplane, tilt-quad | 0 → 0 | No mission failure at any seed; all losses are DOMAIN-only and `cold` LIMIT. | Sections 4.1, 2.6 |

**Effect on the design comparison.** The previous edition ranked tilt-2p2 = quadplane (60/60) above tailsitter-quad (49/60) on transition robustness. On the corrected physics tilt-2p2 = quadplane still holds in both readings. Their lead over the tailsitter is now not established (model domain): it holds only if the landing-descent vortex-ring exposure is accepted as a model limitation rather than counted as a failure. The tailsitter's 11 mission failures are unchanged in number.

## 5. Sensor and navigation realism

| Modelled (`realistic`, `src/sim/simulator.js`) | Value |
|---|---|
| Gyro / accelerometer noise density | 0.003 deg/s/sqrt(Hz) / 100 ug/sqrt(Hz) |
| Vibration (scales with mean rotor speed squared, capped at 2.5x) | 0.3 deg/s, 0.4 m/s2 RMS at the reference speed (55 % of no-load speed at nominal pack voltage, roughly hover) |
| ESC RPM telemetry noise | 0.3 % |
| Pitot | 0.3 m/s noise, 2 % scale error (1 sigma, per seed), flow-angle roll-off, zero in reverse flow |
| Transport delay | 1 controller sample (4 ms) |
| Wind estimate (F24) | **from measured signals**: airspeed + synthetic-sideslip fusion in wing-borne flight (above 0.9 Vs and inside the pitot's +-15 deg cone), smoothed with tau = 5 s, held when the air data cannot observe it. Reset deltas are published and the controller shifts its air-velocity filter states by them (D-G7, PX4 convention) |
| Landing detector (F24) | PX4-style three-stage detector on measured signals (no true gear-contact flag) |
| Navigation tilt / heading error (1 sigma) | 0.3 deg / 1.5 deg, Gauss-Markov |
| Position error horizontal / vertical | 0.7 m / 0.4 m |
| Velocity error | 0.07 m/s |
| Noise stream (G6) | a fixed block of 8 + n_rotors standard normals per sensor tick, whatever the state, so the noise sequence does not depend on which rotors run |

`ideal` turns all of this off (truth, no delay). Select with `--sensors ideal`. The former wind estimate (true wind through a 5 s lag, privileged information) and the true-contact landing detector remain only as A/B switches (`sensors.windEstimator: 'truth-lag'`, `control.landDetector: 'truth-contact'`); section 4 uses them to attribute changes.

**Two gust-hold errors.** Much of the reported head-on hold error is navigation drift common to all designs, so it compresses differences between them. The simulator therefore reports two errors (`summary.gustHold`):

| Field | Meaning | Used for |
|---|---|---|
| `maxM` | True horizontal position error | `validate.js` gust check; SKY3-009b grade and > 4 m hard fail (worst run) |
| `ctrlMaxM` | Error on the controller's navigation estimate | Trade-study score `gustHoldErrM` (worse of side / head-on, each a 4-seed mean) |

The controller error is not what an observer would see: a real aircraft would also drift with its GNSS/EKF solution. Trade-study values: `trade-study/results.md`.

**Not modelled:**

- No full estimator: the navigation errors are added to truth by Gauss–Markov models. The wind estimate and the landing detector use measured signals (F24), but there are no GNSS dropouts, multipath jumps, magnetometer disturbances or EKF resets other than the wind-estimate reset.
- No AoA vane by default (`sensors.aoaVane` is an option; the matrix flies without it).
- Sensor failures are not in the matrix (plant-side rotor faults and a `degraded` sensor profile exist for the campaign, `tests/sim-faults.test.js`).
- Vibration is broadband noise; no rotor tones or structural modes.
- No radio link, manual-pilot latency or companion-computer timing.

## 6. Physics limits

Results are only as good as these approximations. The audit dispositions are in `PHYSICS_AUDIT_RESPONSE.md` §1; this list is what still limits the matrix.

- **Aerodynamics.** Strip theory with flat-plate post-stall. Since F15 the strips carry Goman–Khrabrov separation-lag states, a flap-dependent stall window and a tail downwash lag. The constants (T1 = 3, T2 = 1 convective times; ΔCLmax ≈ 0.66 of the flap ΔCL) are generic literature values, not calibrated on these airfoils or flaps, and the tilt-wing and tailsitter verdicts depend on them (sections 3 and 4). A transient-stall result is not a safe-flight boundary.
- **Rotors.** Precomputed blade-element/momentum tables: Glauert momentum per annulus with Prandtl tip loss, uniform inflow around the azimuth, quasi-steady (no dynamic inflow, flapping, dynamic stall, compressibility or blade flexibility), assumed blade geometry and section data. The F10 validity flags make the use outside the table, in the vortex-ring band, on the windmill branch and above tip Mach 0.70 visible and gate it (section 2.4); they do not make the model valid there. Converted rotors at high incidence remain the least certain.
- **Interference.** Rotor wash reaches the surfaces, but there is no rotor–rotor or wing-on-rotor interference (F12, deferred). Slipstream swirl exists only as an optional term (`aero.slipstreamSwirl`, default off), added by the placement study as a sensitivity; the matrix flies without it. Its first implementation was wrong for edgewise rotors and was fixed in `4aa48d0` ([MOTOR_PLACEMENT_STUDY.md §4.12](MOTOR_PLACEMENT_STUDY.md#412-the-e10-swirl-defect-found-by-the-study-fixed-in-the-simulator)).
- **Stopped lift rotors** are averaged over the parking azimuth (F11; parking orientation cannot be studied) and their drag is a registry range, not data.
- **Geometry.** Moving tilt assemblies now move the CG, the inertia and the drag bodies, and their relative angular momentum is carried (F05–F07). The airframe is rigid: no bending, flutter, whirl flutter or blade loads (F27). The placement study added a preliminary structural screening (`src/analysis/structures.js`, [placement-study/structures.md](placement-study/structures.md)); it runs after the flights and does not feed back into the flight model.
- **Actuators.** Tilt servos follow a torque–speed–voltage line with Newton–Euler hinge moments (F22); backlash, deadband, compliance and thermal derating are not modelled. Control surfaces have no hinge-moment model.
- **Electrics.** The pack, bus, ESC and motor are one simultaneous solve with exact energy balance (F01) and explicit limits (F02). The matrix flies without a motor or ESC thermal model and the winding resistance does not change with temperature (F18); an opt-in thermal network exists (`thermal` option, [AUTONOMY_SIM.md](AUTONOMY_SIM.md) §6) but no stored result uses it. The battery has one lumped thermal state; RC transients and OCV(T) need bench data (F19).
- **Ground contact** converges only at first order in the gear peak load (F23); touchdown speeds and tilts are robust, gear loads are not a decision metric.
- **Estimator.** See section 5: errors added to truth, wind and landing detection from measured signals, no EKF, GNSS dropout, magnetometer disturbance or SIL/HIL in the matrix. An opt-in raw sensor suite and a PX4 SITL bridge exist for autonomy work ([AUTONOMY_SIM.md](AUTONOMY_SIM.md) §1, §4); they are not part of any stored result and are not hardware validation.
- **Inputs.** Section data, drag areas, motor constants and masses come from listings, a lifting-line check and engineering judgement (`PARAMETER_SET.md`, `PARAMETER_REGISTRY.md`). The rotor and motor models are checked against published static data only to the +-15 % tolerance of `rotor.test.js` and `motor.test.js`.

**What this means for the configuration decision.** At the best-estimate parameter set the trimmed mission energy is 188.0 Wh (tilt-2p2), 190.2 Wh (quadplane) and 196.7 Wh (tailsitter-quad) (`PARAMETER_SET.md`; quick, trim-only estimate). The full trade study, which flies the take-off, transitions and landing, gives 187.6 / 190.2 / 195.6 Wh ([TRADE_STUDY.md](TRADE_STUDY.md)). The current three-design comparison is [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md). The 1.2 % gap between the two lowest is far below what anything in this document can resolve, and the tailsitter's 4.7 % deficit depends on the faired-gear drag assumption of the other two. The matrix adds two things a trim study cannot: the closed-loop transition and landing verdicts, and their model-domain exposure. Over the seed sweep tilt-2p2 and quadplane are equal in both readings (39 strict, 57 with the DOMAIN-only runs as passes, no mission failure in 60 runs each); their ranking against tailsitter-quad (49 in both readings, 11 mission failures) is not established (model domain) (section 2.7). The tilt-wing verdict depends on an uncalibrated stall constant (sections 3.1, 4.1). An error that affects one design only (its prop data, the drag of stopped lift rotors, the calibration of the stall-lag constants) is not bounded by any test here.

## 7. How to reproduce

Node 22, no dependencies. Run from the repository root.

| Numbers | Command | Wall time |
|---|---|---|
| Test count and results | `npm test` | 734 tests in 66 files: 163 s on an idle 4-core machine and 419 s with 2 test files at a time on a shared one (both 2026-12-26); the 53-file suite of the matrix took 420 s |
| One test file | `node --test tests/integration.test.js` | seconds to minutes |
| Mission matrix | `node scripts/validate.js all --workers 2` | recorded run: 610 s (2 workers, shared machine) |
| Seed sweep | `node scripts/validate.js all --seeds 0,5,9,13 --workers 2` | recorded run: 1754 s (2 workers, shared machine) |
| Freshness of the recorded results | `node scripts/validate.js --check` | seconds; exits 0 = fresh, 3 = stale (prints `STALE` at `4fc7756`, see [Freshness](#freshness-at-4fc7756)) |
| One cell | `node scripts/validate.js osprey --cases wind180 --seed 5 --no-write` | 8-20 s |
| One cell of a placement variant | `node scripts/validate.js tilt-2p2@wingtip-tilt --cases calm --no-write` | about 16 s |
| Write to another folder (keeps `docs/` untouched) | add `--out <folder>` | |
| Ideal sensors | add `--sensors ideal` (and `--no-write`) | |
| Trade study | `node scripts/trade-study.js --workers 4` | |
| Quick trade study (trim only) | `node scripts/trade-study.js --quick --no-write` | |
| Trim and flown metrics per preset | `node scripts/physics-metrics.js all [--fly]` | |
| One mission with printout | `node scripts/run-mission.js tilt-2p2 transition-test --wind 6.5 --winddir 180` | seconds |

- `validate.js` exits non-zero when any run fails, so the current matrix exits with an error. That is expected.
- `validate.js` has no `--help`. An unknown flag is ignored, so `node scripts/validate.js --help` starts the full 105-run matrix and overwrites `docs/validation/` when it finishes. Read the usage comment at the top of the script instead. An unknown case name in `--cases` is dropped without a warning. Without `--workers` it uses one worker per core (at most 8).
- **Code map.** `scripts/validate.js` holds the cases (`CASES`), the mission criteria and gate thresholds with their reasons (`LIMITS`), one run (`runCase`), the verdict (`evaluateRun`) and the provenance helpers (`codeHash`, `provenance`, `checkStale`). The run statuses and D-G1 scoring live in `src/sim/simulator.js` (`resultChecks`, `RESULT_LIMITS`, `resultStatus`, `scoreRun`, `statusCounts`). The trade study, the campaigns and the uncertainty study import `validate.js` as a library, so an edit to it changes the code hash of every result file and the campaign cache tag.
- Without `--no-write` (or `--out`) the scripts overwrite the files in `docs/`. Run the seed sweep before the trade study: the study reads `robustness-seeds.json` for its `transitionRobustness` criterion.
- Runs are seeded and reproducible: the matrix was generated twice on code that differs only in comments and the two agree exactly (provenance above).
- The A/B runs of sections 3 and 4 fly one matrix cell with the same case definition, mission options, seeds and `evaluateRun` verdict as `runCase` in `scripts/validate.js`, with one model-form switch: `params.aero` `{ flapStall: false }` or `{ dynamicStall: false, flapStall: false, downwashLag: false }` (F15 off), `sensors.windEstimator: 'truth-lag'` (former wind estimate), `control.windResetHandling: false` (D-G7 off), `control.landDetector: 'truth-contact'`, `control.fwDiffThrust: 'on'`.

## 8. Related verification pages

| Page | What it checks | Regenerate with |
|---|---|---|
| [verification/convergence.md](verification/convergence.md) | Time-step convergence, rotor-solver diagnostics, reproducibility (audit F04, F10, F29) | `node scripts/convergence.js` |
| [verification/control-authority.md](verification/control-authority.md) | Attainable control moments against requirements, open-loop stability (F16) | `node scripts/authority.js` |
| [verification/cruise-control.md](verification/cruise-control.md) | Cruise on control surfaces, differential thrust only where needed | `node scripts/fw-control-check.js all --workers 2 --compare on --out docs/verification` |
| [verification/lifting-line.md](verification/lifting-line.md) | Independent finite-wing check of the strip model (F14) | `node scripts/drag-budget.js` |
| [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md) | What was done about each audit finding F01–F29 | (hand-written) |
| [TRADE_STUDY.md](TRADE_STUDY.md), [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md), [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) | The design studies that use these verdicts | see each document |

These pages were generated on 2026-12-23 and committed in `d51dd7e`, before the placement study. Their own provenance headers say which code produced them.
