# Sky 3-1 simulator: verification and validation

What has been checked, how, what passed, what failed, and what none of it proves.

**Read this first.** There is no flight-test, wind-tunnel or bench data for Sky 3-1 in this repository. Everything here is *verification* (the code solves its equations correctly) and *closed-loop robustness inside the model* (the controller flies the simulated aircraft). Agreement with a real aircraft is not demonstrated.

| Result set | File | Headline |
|---|---|---|
| Unit / property / integration tests | `tests/*.test.js` | 347/347 pass |
| Mission matrix, seed 0 | [`validation/mission-matrix.md`](validation/mission-matrix.md) / `.json` | 97/105 runs pass |
| Seed sweep (0, 5, 9, 13) | [`validation/robustness-seeds.md`](validation/robustness-seeds.md) / `.json` | 391/420 runs pass |
| Trade study (scores, ranks, requirement grades) | [`trade-study/results.md`](trade-study/results.md) / `.json` | see that file and [`TRADE_STUDY.md`](TRADE_STUDY.md) |

## 1. Test suite

`npm test` runs `node --test` over 28 files (347 tests; about 51 s wall on an otherwise idle 4-core machine).

| File (`tests/`) | Tests | What it verifies |
|---|---:|---|
| `math.test.js` | 6 | Euler/quaternion round trip, rotation vs DCM, tilt sign convention, linear solvers |
| `core.test.js` | 7 | Seeded RNG, ISA envelope, RK4 is 4th order, filter gain at cutoff, Dryden sigmas and autocorrelation vs theory, 1-cosine gust |
| `aero.test.js` | 27 | Analytic limits: lift slope, flat plate at 90 deg, roll/pitch damping and weathercock vs strip theory, flap and downwash geometry, Munk moment, lift does no work, continuity over all angles of attack |
| `rotor.test.js` | 21 | **BEMT vs momentum theory** (hover induced velocity within 3 %, figure of merit <= 1 in the ideal limit, Glauert limits), static thrust vs published APC/T-Motor values (+-15 %), density scaling, vortex-ring curve, edgewise trends, ground effect, stopped/folded rotor, table interpolation error |
| `motor.test.js` | 8 | Kt/Kv identity, power balance, analytic peak efficiency, motor + prop static points (+-15 %), ESC governor, braking and regeneration |
| `propulsion.test.js` | 5 | **Energy conservation** governor -> motor -> rotor to < 0.5 %, full-throttle equilibrium, folding under ESC braking |
| `battery.test.js` | 7 | OCV tables, label vs integrated energy, cold derating, sag, worked cold example, thermal model |
| `physics-model.test.js` | 8 | **Conservation laws**: angular momentum with rotors spinning and servos tilting, gyrostat precession; moment assembly including hub moments, ground effect, pack temperature, regeneration, Munk moment shift of the neutral point, static margin from simulation vs builder |
| `ground.test.js` | 13 | Contact spring/damper analytics: static deflection, log decrement, friction stopping distance, energy, spin-down |
| `vehicle.test.js` | 35 | Mass properties vs closed forms, parallel-axis theorem, all 7 presets build consistently, parameter schema ranges |
| `allocator.test.js` | 15 | WLS vs closed form, brute force and projected gradient on random problems, saturation priority, warm start, speed |
| `attitude.test.js` | 15 | Thrust-and-yaw attitude mapping, analytic 2nd-order step response, large-angle convergence |
| `mc.test.js` | 10 | Multicopter loops: limits, anti-windup, integrator rejection, step responses |
| `fw.test.js` | 13 | TECS steps and limits, underspeed protection, L1 line and loiter tracking, coordinated turn |
| `integration.test.js` | 15 | Full 6-DOF missions with realistic sensors: touchdown, hover power within 10 % of trim, no limit cycles, crash criteria, model-mismatch plumbing |
| `control-cruise.test.js` | 4 | Pitot flow-angle response, **flown steady cruise power vs trim within 0.5 %**, energy-corrected steady power, partial-conversion cruise option |
| `control-navigation.test.js` | 4 | Navigation-error magnitudes, reproducibility, `ideal` = truth |
| `control-quadchute.test.js` | 8 | Attitude/rate abort logic: persistence, recovering errors, manual roll reversals do not trigger it, Osprey departure is caught |
| `control-turbulence.test.js` | 2 | Turbulence estimate from wing lift response vs Dryden sigma_w |
| `analysis.test.js` | 41 | **Trim vs theory** (equilibrium; momentum theory bounds hover power), power curve shape, energy balance, endurance closed forms, thermal analytic decay, scoring invariants, sensitivity and Monte-Carlo plumbing |
| `ui-aircraftMesh.test.js` | 14 | Mesh geometry, hinge rotations, prop visuals |
| `ui-analysis.test.js` | 13 | Analysis tab data handling |
| `ui-bundle.test.js` | 3 | Single-file bundle is self-contained and parses |
| `ui-coords.test.js` | 14 | NED to three.js axis mapping |
| `ui-format.test.js` | 17 | Unit formatting, CSV round trip, mock simulator |
| `ui-panels.test.js` | 4 | Environment/mission form mapping |
| `ui-plots.test.js` | 11 | Chart ticks, ring buffer, downsampling |
| `ui-scene.test.js` | 7 | Scene helpers |

The browser UI is additionally smoke-tested with `node scripts/ui-smoke.js` (add `--bundle` for the single-file build). This is not part of `npm test`.

### Trim vs flown

The trade study uses trimmed (steady-state) powers; the matrix flies them closed-loop.

| Preset | Hover W: trim / flown | Cruise W: trim / flown |
|---|---|---|
| tilt-2p2 | 1094 / 1095 | 218 / 210 |
| osprey | 1373 / 1373 | 292 / 276 |
| quadplane | 1040 / 1044 | 224 / 217 |
| tilt-tri | 1169 / 1169 | 260 / 249 |
| tailsitter-quad | 958 / 963 | 233 / 225 |
| tiltwing-tandem | 1126 / 1131 | 299 / 289 |
| tilt-quad | 1264 / 1265 | 243 / 234 |

Trim values: `trade-study/results.md`. Flown values: calm case of `mission-matrix.md`.

- Flown cruise reads 3.2-5.3 % below trim because the seed-0 sensor set draws a pitot scale of 1.026 (reads 2.6 % high), so the aircraft flies slower than the 17 or 18 m/s setpoint. Every preset gets the same draw. Check: the same calm run with the scale error switched off (`airspeedScaleSigma: 0`) gives 217.5 W for tilt-2p2 and 223.7 W for quadplane, within 0.2 % of trim. The trade study flies its energy missions without this scale error.
- The trade study also records full 45-minute flown checks (`FLOWN_SPOT_CHECKS` in `scripts/trade-study.js`, a dated record that the script does not re-run): tilt-2p2, quadplane and osprey are within +-0.13 % of the study's mission energy.
- The Osprey partial-conversion check *is* re-flown by the script (mean power over a 45-minute cruise): airplane mode 292.0 W flown vs 291.8 W trim; conversion 209.5 vs 208.0 W.
- These agreements show that the controller flies the trimmed operating point (internal consistency). They say nothing about how close the trimmed power is to a real aircraft.

## 2. Closed-loop mission matrix

`scripts/validate.js`: 7 presets x 15 cases, full 6-DOF at 500 Hz, controller at 250 Hz, sensor profile `realistic`.

### 2.1 Missions

- **transition-test**: take-off to 30 m, hover 4 s, front transition, cruise (30 s; 60 s in calm and mismatch cases), back transition, hover 4 s, land.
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

The 6.5 m/s is defined at 6 m height and grows as (h/6)^(1/7): the mean is about 7.7 m/s at the 20 m gust hover and 8.2 m/s at 30 m.

### 2.3 Pass criteria (`LIMITS` in `validate.js`)

| Check | Limit | Applies to |
|---|---|---|
| Mission finished, no crash (any ground contact outside the landing is a crash) | - | all |
| Every landing contact incl. bounces: sink rate and total speed | <= 1.5 m/s | all |
| Thrust-axis tilt at each landing contact | <= 15 deg | all |
| Airborne load factor | within +-2.5 g | all |
| Altitude loss, front and back transition | < 3 m | transition |
| Altitude gain (balloon), front and back transition | < 3 m | transition |
| No transition abort | - | transition |
| Back-transition stall load: max over V >= 1.1 Vs of (stalled wing fraction x share of weight on the wing) | <= 0.25 | transition |
| Steady-cruise minimum airspeed (0.5 s filtered) | >= 1.15 Vs | transition |
| Maximum horizontal hold error (true position, so it includes navigation drift) | < 4 m (2 m target, reported only) | gust, gust0 |
| Last 2 s of steady hover and cruise: bus power std dev / RPM ripple / servo ripple | < 5 % / < 3 % / < 1 deg | calm, mismatch |

The mission matrix and the trade study use different gust numbers. The matrix pass check uses the true error of one seed-0 run. The trade study **scores** the controller's own error (section 4) and **grades** SKY3-009b on the worst true run.

A fully stalled wing while the rotors carry the weight (tailsitter or tilt-wing pitch-up) passes the stall check by design. The raw stalled fraction is still in the tables.

### 2.4 Seed-0 results

| Preset | Environment (8) | Mismatch (7) | Total /15 | Hover W | Cruise W | Gust error m, side / head |
|---|---:|---:|---:|---:|---:|---|
| tilt-2p2 | 8 | 7 | 15 | 1095 | 210 | 0.59 / 0.65 |
| quadplane | 8 | 7 | 15 | 1044 | 217 | 0.53 / 0.62 |
| tilt-tri | 8 | 7 | 15 | 1169 | 249 | 0.56 / 0.63 |
| tilt-quad | 8 | 7 | 15 | 1265 | 234 | 0.55 / 0.61 |
| osprey | 8 | 5 | 13 | 1373 | 276 | 3.02 / 0.78 |
| tiltwing-tandem | 7 | 6 | 13 | 1131 | 289 | 0.61 / 0.67 |
| tailsitter-quad | 5 | 6 | 11 | 963 | 225 | 0.62 / 0.67 |
| **All** | **52/56** | **45/49** | **97/105** | | | |

### 2.5 Seed sweep

Seed offset K shifts every Dryden seed and the sensor-noise / navigation-error seed. Passed runs out of 4; cases not listed passed 4/4 for every preset.

| Preset | wind0 | wind90 | wind180 | mm-mass | mm-cg-fwd | mm-cg-aft | mm-bias | Total /60 |
|---|---|---|---|---|---|---|---|---:|
| tilt-2p2 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 60 |
| quadplane | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 60 |
| tilt-tri | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 60 |
| tilt-quad | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 60 |
| tiltwing-tandem | **1** | **3** | **2** | **3** | 4 | 4 | 4 | 53 |
| osprey | 4 | 4 | **1** | 4 | **0** | **0** | 4 | 49 |
| tailsitter-quad | **1** | **0** | **2** | 4 | **3** | 4 | **3** | 49 |

Note: in `robustness-seeds.md`, "-1.00" in the altitude-loss and balloon columns of the gust rows means "not applicable".

## 3. Every remaining failure (29 of 420)

Values are the failed metric against the limit. s = seed offset. Seed-0 entries are the 8 failures of the mission matrix.

| Preset, case | Failing seeds (value) | Count |
|---|---|---:|
| osprey `wind180` | s5: abort at 28.7 s, then ground impact 16.8 m/s. s9: abort at 34.7 s, impact 23.7 m/s. s13: abort at 25.6 s, no crash (transition not completed) | 3 |
| osprey `mismatch-cg-fwd` | s0, s5, s9, s13: front-transition abort at 27-28 s on pitch error | 4 |
| osprey `mismatch-cg-aft` | s0, s5, s9, s13: touchdown tilt 19.4, 18.4, 18.3, 16.4 deg (15) | 4 |
| tailsitter `wind0` | s0: stall load 0.87. s5: 0.28. s13: 0.31 and altitude loss 3.17 m | 3 |
| tailsitter `wind90` | s0: altitude loss 3.57 m. s5: stall 0.86. s9: loss 3.13 m, balloon 3.31 m, stall 0.78. s13: stall 0.87 | 4 |
| tailsitter `wind180` | s0: loss 5.43 m, stall 0.90. s9: stall 0.45 | 2 |
| tailsitter `mismatch-cg-fwd` | s9: altitude loss 3.06 m | 1 |
| tailsitter `mismatch-bias` | s0: altitude loss 3.07 m | 1 |
| tiltwing `wind0` | s0: stall 0.90. s9: 0.27. s13: 0.68 | 3 |
| tiltwing `wind90` | s9: stall 0.41 | 1 |
| tiltwing `wind180` | s5: stall 0.27. s9: stall 0.32 | 2 |
| tiltwing `mismatch-mass` | s0: altitude loss 6.85 m, stall 0.74 | 1 |

### 3.1 Root causes

The causes below are engineering diagnoses from the run data and reviews, not proofs.

| Failure group | Cause | What would change it |
|---|---|---|
| Osprey `wind180` (departure) | The front transition pitches away in reverse flow when accelerating downwind. The quad-chute detects it (pitch or bank error > 30 deg for 0.25 s while not recovering, \|bank\| > 60 deg, or \|omega\| > 120 deg/s for 0.1 s while the attitude error grows; `DEFAULT_TRANSITION` in `src/control/vtol.js`), but in s5 and s9 there is no pitch authority left (nacelles at the aft limit, elevator saturated). Weak hover pitch authority is structural: with both rotors on one lateral line, the hover pitch moment comes from tilting the nacelles (plus the elevator once there is airspeed); there is no cyclic. | An into-wind transition heading (the mission option `transitionHeading: 'into-wind'` exists but the matrix flies `'track'`), cyclic or a tail fan. None of these was evaluated here. |
| Osprey `cg-fwd` | A 3 cm forward CG shift exceeds pitch authority during front transition; nose-down departure, caught by the quad-chute on every seed. | Tighter CG limit or more pitch authority |
| Osprey `cg-aft` | Lands with 16-19 deg thrust-axis tilt: the aft CG has to be trimmed with little pitch authority. | Same |
| Tailsitter, wind cases | It must decelerate close to stall before pitching up. A gust or about 1 deg of angle-of-attack error either stalls the wing or makes it sink. The turbulence margin is not applied to tailsitters (rotor lift depends on wing attitude). | Different back-transition strategy; more wing |
| Tilt-wing, wind cases | Drag-limited at the -6 deg pitch floor of the back transition, so it spends seconds at 1.1-1.2 Vs where an updraft stalls the wing. The turbulence margin is not applied to tilt-wings. | More deceleration drag (flaps/airbrake) or a new schedule |
| Tilt-wing `mass`, tailsitter `cg-fwd`/`bias`, some tilt-wing `wind180` | Attitude and air-data estimate errors feed the angle-of-attack estimate. See the A/B below. | Angle-of-attack vane; better estimator |

**A/B on five of these** (tiltwing `wind180` s5 and s9, tiltwing `mass` s0, tailsitter `cg-fwd` s9, tailsitter `bias` s0), run while writing this document:

| Sensor setting | Passing |
|---|---|
| `realistic` | 0/5 |
| navigation attitude/position/velocity errors off, pitot scale error kept | 2/5 (tiltwing `wind180` s9, tailsitter `cg-fwd` s9) |
| navigation errors **and** pitot scale error off | 5/5 |

The constant bias of the `bias` case stays on in all three. Tailsitter `wind0` s5 and `wind90` s13 still fail with navigation errors off, so those are not estimate-error failures.

These are reported as properties of the design plus this controller. A better controller might recover some; the criteria were not loosened.

## 4. Sensor and navigation realism

| Modelled (`realistic`, `src/sim/simulator.js`) | Value |
|---|---|
| Gyro / accelerometer noise density | 0.003 deg/s/sqrt(Hz) / 100 ug/sqrt(Hz) |
| Vibration (scales with mean rotor speed squared, capped at 2.5x) | 0.3 deg/s, 0.4 m/s2 RMS at the reference speed (55 % of no-load speed at nominal pack voltage, roughly hover) |
| ESC RPM telemetry noise | 0.3 % |
| Pitot | 0.3 m/s noise, 2 % scale error (1 sigma, per seed), flow-angle roll-off, zero in reverse flow |
| Transport delay | 1 controller sample (4 ms) |
| Wind estimate | true wind through a 5 s first-order lag |
| Navigation tilt / heading error (1 sigma) | 0.3 deg / 1.5 deg, Gauss-Markov |
| Position error horizontal / vertical | 0.7 m / 0.4 m |
| Velocity error | 0.07 m/s |

`ideal` turns all of this off (truth, no delay). Select with `--sensors ideal`.

**Effect on gust hold** (seed 0, horizontal max error in m, run while writing this document):

| | realistic | position errors off | ideal |
|---|---:|---:|---:|
| tilt-2p2 side / head | 0.59 / 0.65 | 0.42 / 0.24 | 0.48 / 0.18 |
| quadplane side / head | 0.53 / 0.62 | 0.66 / 0.22 | 0.59 / 0.17 |

Much of the reported head-on hold error is navigation drift common to all designs, so it compresses differences between them. For this reason the simulator reports two errors (`summary.gustHold`):

| Field | Meaning | Used for |
|---|---|---|
| `maxM` | True horizontal position error | `validate.js` gust check; SKY3-009b grade and > 4 m hard fail (worst run) |
| `ctrlMaxM` | Error on the controller's navigation estimate | Trade-study score `gustHoldErrM` (worse of side / head-on, each a 4-seed mean) |

Trade-study values (`trade-study/results.md`, seeds 0, 5, 9, 13; metres):

| Preset | Controller error side / head | True error side / head | Worst true run |
|---|---:|---:|---:|
| tilt-2p2 | 0.45 / 0.32 | 0.76 / 0.72 | 0.93 |
| osprey | 1.34 / 0.47 | 1.47 / 0.76 | 3.02 |
| quadplane | 0.42 / 0.32 | 0.72 / 0.72 | 0.87 |
| tilt-tri | 0.37 / 0.34 | 0.72 / 0.71 | 0.91 |
| tailsitter-quad | 0.50 / 1.45 | 0.83 / 1.50 | 2.25 |
| tiltwing-tandem | 0.37 / 0.60 | 0.78 / 0.78 | 0.91 |
| tilt-quad | 0.37 / 0.30 | 0.73 / 0.71 | 0.90 |

The controller error is not what an observer would see: a real aircraft would also drift with its GNSS/EKF solution.

**Not modelled:**

- No actual estimator: errors are added to truth. No GNSS dropouts, multipath jumps, magnetometer disturbances or EKF resets.
- The wind estimate is derived from true wind, not estimated from measurements.
- The landing detector uses the true gear contact.
- No sensor, motor, ESC or servo failures; no motor-out.
- Vibration is broadband noise; no rotor tones or structural modes.
- No radio link, manual-pilot latency or companion-computer timing.

## 5. Physics limits

Results are only as good as these approximations.

- Strip-theory aerodynamics with flat-plate post-stall. No unsteady aerodynamics or dynamic stall.
- Rotor wash reaches the surfaces, but there is no rotor-rotor or wing-on-rotor interference and no propwash swirl.
- Rotor loads come from precomputed blade-element/momentum tables: Glauert momentum per annulus with Prandtl tip loss, inflow uniform around the azimuth, quasi-steady (no dynamic inflow, dynamic stall, compressibility or blade flexibility), with assumed blade geometry and section data. Converted rotors at high incidence are the least certain (about 20 % of blade elements stalled or reversed in the Osprey conversion case).
- Stopped lift rotors are averaged over parking azimuth; parking orientation cannot be studied.
- Nacelle drag does not rotate with tilt.
- Rigid airframe: no bending, flutter, whirl flutter or blade loads.
- No structural or hinge-moment limits; servos are a lag plus rate limit, independent of load. No motor or ESC thermal model (motor resistance does not change with temperature); only the battery has a thermal state.
- Section data, drag areas, motor constants and masses are partly from memory or retailer listings (see `research/`). The rotor and motor models are checked against published static data only to the +-15 % tolerance of `rotor.test.js` and `motor.test.js`.

**What this means for the configuration decision.** The mission-energy gap between the two lowest-energy designs (tilt-2p2 183.7 Wh, quadplane 187.6 Wh: 2.1 %) is far below what anything in this document can resolve. The trade study's sensitivity cases perturb all designs together; an error that affects one design only (for example its prop data, the drag of stopped lift rotors, or the omitted tilted-nacelle drag) is not bounded by any test here. See `TRADE_STUDY.md` for how this enters the comparison.

## 6. How to reproduce

Node 22, no dependencies. Run from the repository root.

| Numbers | Command | Wall time |
|---|---|---|
| Test count and results | `npm test` | about 51 s (4 cores, idle) |
| Mission matrix | `node scripts/validate.js --workers 2` | recorded run: 223 s (worker count not recorded) |
| Seed sweep | `node scripts/validate.js --seeds 0,5,9,13 --workers 2` | recorded run: 762 s |
| One cell | `node scripts/validate.js osprey --cases wind180 --seed 5 --no-write` | 4-15 s |
| Ideal sensors | add `--sensors ideal` (and `--no-write`) | |
| Trade study | `node scripts/trade-study.js --workers 4` | recorded run: 412 s on 4 workers |
| Quick trade study (trim only) | `node scripts/trade-study.js --quick --no-write` | |
| One mission with printout | `node scripts/run-mission.js tilt-2p2 transition-test --wind 6.5 --winddir 180` | seconds |

- `validate.js` exits non-zero when any run fails, so the current matrix exits with an error. That is expected.
- Without `--no-write` the scripts overwrite the files in `docs/`. Run the seed sweep before the trade study: the study reads `robustness-seeds.json` for its `transitionRobustness` criterion.
- Runs are seeded; re-running single cells for this document reproduced the recorded values.
- The A/B tables in sections 3.1 and 4 call `runCase(preset, case, sensors, seed)` from `scripts/validate.js`, passing `sensors` as an object such as `{ profile: 'realistic', navPosSigmaH: 0, navPosSigmaV: 0 }`. The other keys used are `navAttSigmaDeg`, `navYawSigmaDeg`, `navVelSigma` and `airspeedScaleSigma`.
