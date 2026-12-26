# Sky 3-1 eVTOL Simulator: Physics Verification, Validation & Remediation Plan

> **Status (added 2026-12-25):** historical record. This is the external physics audit of revision `abd93c6` (2026-12-22), kept as received. Its findings F01–F29 are answered in [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md); the current status of every finding is in [§0.6 of the response](PHYSICS_AUDIT_RESPONSE.md#06-current-status-per-finding-2026-12-25-code-4fc7756). The current model is described in [PHYSICS.md](PHYSICS.md). File paths and line numbers below refer to the audited revision, and some scripts and tests it proposes (for example `scripts/verify-physics.js`) were never created under those names.

**Repository:** [ManvikPasula/sky3-evtol-sim](https://github.com/ManvikPasula/sky3-evtol-sim)  
**Reviewed revision:** `abd93c6e6f08da7086d72e67875999c08d1bb4fa` (main tree retrieved during the audit)  
**Review date:** December 22, 2026  
**Status:** Preliminary source-level engineering audit; not a flight-readiness or safety certification.  
**Suggested repository location:** `docs/PHYSICS_AUDIT.md`

## 1. Executive summary

The simulator is a useful conceptual-design and controller-development tool with a credible Newton–Euler rigid-body foundation, a relatively sophisticated blade-element momentum rotor model, an extensible aerodynamic plant, explicit electrical and thermal battery models, and extensive documented tests. It should be improved rather than replaced.

**Do not use the current simulator as the sole basis for a final aircraft configuration, motor/propeller selection, battery sizing, a guaranteed 45-minute endurance, a safe transition envelope, or flight safety.** The most important issue is the mismatch between the precision required to distinguish candidate designs and the demonstrated physical accuracy of the models.

Verification asks whether the equations are implemented and solved correctly. Validation asks whether the resulting model represents the physical aircraft to sufficient accuracy for a specified decision. Passing analytical or regression tests is evidence of verification, not necessarily of predictive accuracy against hardware. A model can accurately solve an inaccurate equation.

### Recommended immediate actions

1. Fix the coupled battery/motor power balance, operating limits, trim feasibility, and numerical convergence checks (P0).
2. Fix nacelle geometry/drag orientation, moving-component kinematics, and wake-selection plumbing; quantify moving mass properties (P1).
3. Characterize actual propellers, motors, ESCs, battery packs, mass properties and installed airframe drag; use measured data to calibrate the models (P1).
4. Quantify design-specific uncertainty and report uncertainty on **differences** between architectures rather than just nominal scores (P1).
5. Improve rotor interference, unsteady aero, actuator loads, structural checks and controller/estimator fidelity according to intended use (P2/P1 safety gates).

**Configuration decision:** Shortlist the 2+2 tilt-rotor and quadplane, but treat their energy performance as unresolved. Their predicted mission-energy gap is 3.9 Wh (2.1%); a relative cruise-power error of just 5.2 W reverses the ranking. The tailsitter is also close enough that its nominal disadvantage is not established. The Osprey and tilt-wing results are useful as indicators of potential control-authority and transition issues, not proof that those architectures are inherently inferior.

### Evidence and limitations

- Source equations and selected implementation paths were inspected through the GitHub connector, together with documentation and selected tests.
- The calculations in this report are independent analytical checks using retrieved parameters; reported simulation values and mission pass counts are from the repository, not independently reproduced runs.
- The original audit did not execute the full repository test suite or the 420 recorded missions. The repository could not be cloned in the execution environment; an exhaustive review of all controller, analysis, UI and builder code was not completed.
- No aircraft-specific flight or wind-tunnel data were identified in the reviewed documentation. Some rotor/motor reference data are generic, approximate or calibration data rather than independent validation of the exact hardware.
- The acceptance targets and priority assignments below are proposed engineering criteria, not formal certification requirements or measured error bounds. They must be ratified against Sky 3-1 requirements and the intended flight-test program.
- This document does not modify the simulator or claim that any listed fix has been implemented. Line links are pinned to the reviewed revision where possible; verify against subsequent changes.

## 2. Intended use and credibility assessment

| Subsystem | Source-level assessment | Primary limitation |
|---|---|---|
| Newton–Euler 6-DOF | Strong foundation; signs and structure appear sound | Moving mass properties |
| Quaternion/RK4 integration | Sound mathematical formulation | Whole-system convergence unestablished |
| Rotor gyroscopic dynamics | Sound for fixed body inertia and modeled spin axes | Moving assembly momentum |
| Hover rotor aero | Reasonable conceptual model | Actual blade geometry and interference |
| Axial forward-flight rotor aero | Provisional | Sparse actual-prop efficiency validation |
| Oblique rotor aero | Low confidence | Uniform annular inflow; transient effects |
| Wing aero | Conceptual-level | Assumed polars and induced drag |
| Transition aero | Low confidence | Dynamic stall, wake interaction, moving surfaces |
| Motor/ESC | Provisional | Governor, losses and temperature limits |
| Battery electrical | Needs correction | Bus coupling, charge/discharge limits |
| Cold endurance | Low confidence | Thermal parameters, capacity and voltage model |
| Control/navigation | Useful for simulated controller screening | Surrogate estimator, sensor and actuator assumptions |
| Structure | Not modeled | Strength, vibration, fatigue, flutter |
| Failure tolerance | Not established | Missing failure injection and real hardware behavior |

### Decision matrix

| Decision | Current recommended use |
|---|---|
| Directional effect of mass or disk area | Yes, subject to usual physical assumptions |
| Preliminary wing sizing and gross control-authority screening | Yes, provisionally |
| Comparing large differences in conceptual designs | Screening, with sensitivity analysis |
| Selecting exact motor, propeller and ESC | Not without actual hardware characterization |
| Final battery capacity and voltage | Provisional; validate landing-power and reserve margins |
| Guaranteeing 45-minute endurance | Not established |
| Ranking 2+2 versus quadplane by energy | Not established |
| Safe transition speed or maximum wind | Not established |
| Structural integrity and fault tolerance | Not established |

## 3. Configuration results and independent sanity checks

### 3.1 Energy ranking is unresolved

Repository-reported reference mission ([physics documentation](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/PHYSICS.md), [trade study results](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/trade-study/results.md)):

| Design | Mission energy | Relative to 2+2 | Trimmed cruise power |
|---|---:|---:|---:|
| 2+2 tilt-rotor | 183.7 Wh | — | 217.7 W at 17 m/s |
| Quadplane | 187.6 Wh | +2.1% | 224.0 W at 17 m/s |
| Tailsitter quad | 192.4 Wh | +4.7% | 233.1 W at 18 m/s |

Cruise contributes about 163 of 184 Wh (89%) for the 2+2. Over 45 minutes, a design-specific cruise-power error of `(187.6 − 183.7)/0.75 = 5.2 W` erases the nominal gap. The roughly ±15% rotor/motor benchmark tolerances are not a quantified mission-energy uncertainty, but they cannot resolve a 2.1% mission-level advantage.

If the nominal energies are independently perturbed by a hypothetical ±10% (illustration only), ranges are 165.3–202.1 Wh, 168.8–206.4 Wh and 173.2–211.6 Wh respectively. These are not confidence intervals; they show why a deterministic rank is fragile.

### 3.2 Drag sensitivity

At sea-level density `rho = 1.225 kg/m³`, `V = 17 m/s` and assumed combined incremental electrical-to-useful-propulsive efficiency `eta = 0.65`:

```text
q = 0.5 rho V² = 177.01 Pa
Delta P_electrical = 0.5 rho V³ Delta(CD A) / eta
Delta(CD A) to erase the 3.9 Wh gap = 0.00112 m² ≈ 11.2 cm²
```

An omitted equivalent drag area of 20 cm² would add about 9.26 W or 6.94 Wh over 45 minutes, under the constant-efficiency approximation. This is a plausible scale for errors in installed nacelles, exposed wiring, booms, gear, parked blades, cooling openings or interference. It is **equivalent drag area**, not necessarily the physical projected area of a component.

### 3.3 Hover lower bound (2+2)

Inputs from the preset and documentation: mass 8.14 kg; two 16-inch and two 20-inch rotors; sea-level density 1.225 kg/m³; g = 9.80665 m/s².

```text
W = mg = 79.826 N
A = 2 pi (0.4064/2)² + 2 pi (0.508/2)² = 0.66480 m²
Disk loading = W/A = 120.08 N/m²
Ideal hover induced power = W^(3/2)/sqrt(2 rho A) = 558.84 W
Reported electrical hover power = 1094 W
Ideal induced / electrical power ratio = 0.511
```

The ideal lower bound assumes isolated, nonoverlapping disks with optimal loading, no ground effect and no download. The predicted electrical power is physically plausible and exceeds the bound. The difference of approximately 535 W contains profile power, imperfect loading, download, motor/ESC losses and avionics; the lower-bound check does not validate those losses. The 51.1% ratio is not rotor aerodynamic figure of merit (which uses shaft power).

At fixed disk area and density, a 15% mass increase raises ideal induced hover power by `1.15^(3/2) − 1 = 23.3%`. The total electrical-power change need not follow this factor exactly.

### 3.4 Stall-speed check

For the reported mass 8.14 kg, wing area 0.699 m² and 1-g stall speed 12.3 m/s:

```text
CLmax = 2 W / (rho S Vs²) = 1.2324
Vs = sqrt(2 W / (rho S CLmax))
```

This is plausible for the nominal airfoil and finite-wing correction, but it is not measured aircraft-level CLmax. A 15% reduction in actual CLmax increases Vs to about 13.34 m/s. At 14.5 m/s the speed margin falls from 1.18 Vs to 1.09 Vs, before accounting for gusts, bank/load factor or rotor unloading. The formula assumes unpowered, unaccelerated flight; transition must account for rotor lift and unsteady effects.

### 3.5 Recorded steady powers and robustness

| Preset | Hover trim/flown (W) | Cruise trim/flown (W) | Recorded passes / 60 |
|---|---:|---:|---:|
| tilt-2p2 | 1094 / 1095 | 218 / 210 | 60 |
| quadplane | 1040 / 1044 | 224 / 217 | 60 |
| tilt-tri | 1169 / 1169 | 260 / 249 | 60 |
| tilt-quad | 1264 / 1265 | 243 / 234 | 60 |
| osprey | 1373 / 1373 | 292 / 276 | 49 |
| tiltwing-tandem | 1126 / 1131 | 299 / 289 | 53 |
| tailsitter-quad | 958 / 963 | 233 / 225 | 49 |
| **Total** | | | **391 / 420** |

The documentation attributes much of the flown/trim cruise-power difference to a seed-0 pitot scale bias of +2.6%, causing lower true airspeed. With that error disabled, recorded 2+2 and quadplane cruise powers agree with trim within 0.2%. These are internal consistency checks, not validation of real-world cruise power. Some full-mission checks in the trade-study script are dated recorded constants, not rerun by that script.

Recorded failure groups include Osprey tailwind departures and CG sensitivity, tilt-wing wind/mass transition failures, and tailsitter stall or altitude-loss cases. These indicate where to investigate control authority and aerodynamics.

## 4. Model audit and findings

Use the issue IDs in this report when creating GitHub issues and linking regression tests. Classification: **D** = source-confirmed implementation discrepancy; **L** = documented/observed model limitation; **V** = verification or validation gap; **R** = suspected edge-case risk requiring a reproducer before calling it a confirmed bug.

Priority: **P0** blocks reliance on correctness of key design metrics; **P1** materially affects design-decision credibility; **P2** raises fidelity for broader use. Safety-critical gaps at any priority must be closed or explicitly bounded before relying on related flight-safety conclusions.

### F01 — Coupled motor/ESC/battery power balance [P0, D]

**Code:** [`src/physics/model.js:85–181`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/physics/model.js#L85-L181), `src/physics/motor.js`, `src/analysis/trim.js`.

Correct battery equation:

```text
V = E − R I
P = V I
V = (E + sqrt(E² − 4 R P))/2     (high-voltage branch for fixed feasible load)
Pmax = E²/(4 R)
```

Actual implementation uses `lastIbatt` to estimate the bus voltage before evaluating ESCs, currents, torque and rotor acceleration. It then computes terminal voltage/current using requested power after motor calculations. When the discriminant is negative, the battery reports a capped power at `E/2` without recomputing the motor loads for that stage. This can create a temporary electrical/mechanical power mismatch, especially near saturation. The lag also introduces a hidden state outside RK4. For unsaturated, steady operation the approximation may be adequate; it is not a demonstrated error of a particular magnitude in the nominal missions.

**Fix:** Solve the electrical network and all motor operating points simultaneously at every force evaluation. Treat rotor speed, aero torque, SOC, temperature and command as fixed within that algebraic solve. Seek a physically feasible bus-voltage root, e.g. `V + R [Pmotors(V)+Pav]/V − E = 0`. Recompute currents, torques and angular accelerations using the final voltage. Model load shedding or actuator/current limiting if no admissible root exists. Do not simply clamp battery power independently of loads. Distinguish charging, discharging, current/voltage protection and an actual modeled bus collapse. A previous voltage can be a solver initial guess but must not change a converged answer.

**Suggested implementation:**

- Separate pure `evaluateMotorLoads(V, rotorState, commands, aeroLoads)` from battery-network solve and force assembly; avoid reevaluating the expensive rotor aero if it is independent of bus voltage at fixed rotor state.
- For the simple equivalent circuit, solve `V − E + R Ibus(V) = 0` with a safeguarded root finder and a defined admissible operating range. Account for multiple/no roots and discontinuous protection modes; use a stable branch or explicit bus capacitance if required.
- Return requested versus delivered power, individual motor electrical/shaft powers, pack current, battery chemical power, ohmic losses, solver residual, saturation/protection status.
- For the idealized motor, check `V_motor I_motor = Q_motor Ω + I_motor² Rm + friction losses`, with signs for regen and a consistent current-limited voltage/PWM model. Include ESC losses and hotel power on the correct side of the bus.
- Remove hidden current dependence from physical outputs; if a warm-start cache remains, clear it on reset and verify evaluation order does not change converged results.

**Acceptance tests:** Nominal hover/cruise, command step, full-throttle saturation, cold/low-SOC pack, insufficient available power, braking and full pack. Require a finite solution or explicit infeasibility, no phantom energy, motor/pack power balance within proposed 0.1% in smooth solved regimes (with an absolute tolerance near zero). Re-run mission energy and transition results.

#### Numerical battery example

For the 6S4P P45B pack, using the preset `cellR0 = 15 mΩ`, 3 mΩ wiring resistance, 50% SOC (3.67 V/cell) and 1094 W constant electrical load:

| Quantity | +25°C | −10°C |
|---|---:|---:|
| OCV | 22.02 V | 22.02 V |
| Pack R | 25.50 mΩ | 57.91 mΩ |
| Loaded voltage | 20.67 V | 18.62 V |
| Current | 52.93 A | 58.76 A |

At −10°C, the upper-branch load at the configured 18 V cutoff is `18(22.02−18)/0.05791 ≈ 1250 W`. The unconstrained mathematical maximum is about 2093 W at 11.01 V, an unacceptable operating voltage for this cutoff. These are model-based calculations, not measured battery performance; the assumed 1094 W is kept fixed to isolate electrical sensitivity.

### F02 — Battery discharge, cutoff and regeneration limits [P0, D/L]

**Code:** [`battery.js:206–231`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/physics/battery.js#L206-L231), `model.js:293–309`, `simulator.js:612–652`, `performance.js:449–562,810–889`.

The dynamic plant reports overcurrent and caps SOC to [0,1]; it does not enforce a physically exhausted charge state or the configured operating cutoff. The separate endurance calculation checks cutoff/reserve more carefully. Regen reduces used Ah without checking maximum charge acceptance, cell overvoltage or full-pack behavior. The pack's discharge-current rating is reported rather than enforced. A rating should not automatically imply an instantaneous cutoff: model measured allowable continuous/pulse limits and actual ESC/BMS protection separately.

**Fix:**

- Define distinct cell discharge and charge limits, dependent on temperature, SOC, duration and manufacturer constraints; verify current datasheets and pack construction. Do not reuse a discharge rating for charging.
- Implement charge-state boundaries, cell-level voltage bounds (or a conservative weakest-cell approximation), temperature limits, capacity fade and cell imbalance as appropriate.
- Model warning, derating, current limiting, ESC brownout and BMS disconnect as explicit states with hysteresis and realistic timing. Handle low-voltage flight behavior without pretending an abrupt shutdown is always the real hardware policy.
- At high SOC/cold temperature, divert braking energy to measured ESC dissipation or reduce braking if the pack cannot accept regen. Verify the intended ESC actually supports regeneration.
- Share feasibility logic across dynamic simulation, trim, static thrust-to-weight and endurance. A mission with violated limits must not be reported as an unqualified pass.
- Include peak and time-above-limit current, voltage, pack temperature, final SOC and reserve in mission and trade-study outputs.

**Tests:** depleted/full pack, maximum discharge/charge, cold pack, regen at full SOC, voltage sag under landing thrust, repeated pulse loads, power/current limit transitions and energy conservation. Confirm no continued unconstrained flight at zero usable charge and no energy stored beyond the specified charge state.

### F03 — Trim does not explicitly establish rotor/electrical equilibrium [P0, D/R]

**Code:** [`src/analysis/trim.js:168–200`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/analysis/trim.js#L168-L200), `trim.js:293–301,411–454`, `model.js:85–181`.

Trim solves three force and three moment residuals, clips target thrust by a loaded-voltage estimate and sets rotor speeds by thrust inversion. It does not explicitly include `Qmotor − Qaero = Jrotor Ωdot = 0` or electrical feasibility in the reported convergence gate. Its separate loaded-voltage limit update is not the same as a simultaneous electrical solution in the plant. The extent to which this affects existing trim points must be measured; many unsaturated governor operating points may already satisfy torque balance implicitly.

**Fix:** Require steady rotor dynamics, actuator feasibility, consistent bus voltage/power, battery constraints and appropriate stop/brake equilibrium. Use the same motor/network solver for trim and time-domain simulation. For stopped rotors, model unilateral constraints or real mechanical parking/braking torque rather than demanding unconstrained zero torque where the stop supplies a reaction. Expose normalized force, moment and rotor residuals, constraint violations, convergence status and solver provenance separately. Use multistart continuation and detect branch jumps; distinguish no solution found from proven infeasibility.

**Tests:** Verify force/moment residuals, rotor acceleration/torque balance, power balance, limits and steady time-domain drift for every feasible trim over SOC, temperature, tilt and airspeed grids. The existing force/moment tolerance is 0.3% of reference weight/moment scale; consider tighter targets for power-sensitive comparisons. Target rotor-speed drift below 0.1% over a one-second frozen-input test for running steady rotors, with explicit exceptions for stop constraints. Do not label static feasibility as stability; add linearized stability/control-authority analysis and nonlinear perturbation recovery (F16).

### F04 — Full-system numerical convergence [P0, V]

**Code:** `src/core/integrator.js`, `src/physics/model.js:210–281`, `src/sim/simulator.js:575–600`, `tests/core.test.js`, integration tests.

The isolated RK4 algorithm is fourth order, but the assembled system includes held atmosphere/wind, servo updates outside RK4, discrete controller samples, saturation, ground-contact discontinuities, quaternion normalization and the lagged electrical coupling. The complete simulator is not automatically fourth-order accurate.

**Fix and tests:** Run deterministic matched-input missions at physics steps 4, 2, 1 and 0.5 ms, holding controller rate at 250 Hz (controller every 1, 2, 4 and 8 steps). Include smooth free-flight and discontinuous contact cases. For stochastic tests, supply a common pre-generated/interpolated wind time series and maintain sensor update/noise assumptions. Identical RNG seeds alone do not ensure identical disturbances when the step changes. Compare mission energy, minimum bus voltage, peak current, rotor speed, rates, load factor, transition loss/gain and landing contact metrics; record convergence, not just pass/fail. Independently refine rotor-table and wing-strip resolution. Proposed design-ranking target: numerical mission-energy uncertainty well below 0.5%, preferably ≤0.25% for close candidates; set absolute tolerances for other outputs before running. Check stability of reported extrema at physics rather than only logging/controller rates. Use event localization or substepping for contact if needed. Check reproducibility on fresh/reset instances and across worker counts.

### F05 — Nacelle orientation and position in drag model [P1, D]

**Code:** [`builder.js:908–913`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/vehicle/builder.js#L908-L913), `aero.js:548–575`, [`performance.js:1240–1284`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/analysis/performance.js#L1240-L1284).

Nacelle drag bodies use fixed body-frame locations and axis-dependent CdA despite physical tilt. An analysis-only nacelle orientation correction exists. The repository's Osprey conversion-cruise study reports savings of 83.8 W before, versus 69.0 W after, its orientation correction (14.8 W difference). This is an illustrative consequence of the repository model, not measured hardware drag.

**Fix:** Associate drag bodies with their parent tilt assembly; transform center of drag and local axes using the same hinge/pivot convention as rotor/wing poses. Compute relative air velocity in local axes, evaluate the local drag law and rotate the force back into body axes; compute moment from transformed position. Rotate full force vectors/tensors, not merely interpolate diagonal CdA if off-axis coupling matters. Use one common implementation in dynamic plant, trim and analysis; retire or adapt the analysis-only correction to avoid double-counting. Include measured crossflow drag where available.

**Tests:** 0°, 45°, 90° and reverse angles; body-frame covariance; drag opposes local air-relative motion (nonpositive work in local flow); correct moment arm; continuity and consistency between analysis and time-domain evaluations. Re-run all configuration cruise comparisons and conversion studies.

### F06 — Missing tilt-induced local flow velocity [P1, D]

**Code:** [`model.js:102–114`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/physics/model.js#L102-L114), [`aero.js:453–465`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/physics/aero.js#L453-L465), `rotor.js:958–965`.

The rotor hub and strip poses are rotated, but local relative airspeed excludes the component's motion around its hinge. For a single moving hinge (all vectors in body coordinates):

```text
Vrel = Vcg_body + omega_body × r + delta_dot k × (r − pivot) − Vwind_body − Vwash
```

A point 0.15 m from a hinge at 90°/s has up to 0.236 m/s additional local velocity. This may be modest in cruise but matters in low-speed transition and damping. Include hinge-induced velocity only where there is a moving component; rotor inflow should use appropriate external wash if added under F12, not its own induced velocity a second time.

**Fix:** Supply servo rates at integration stages through the aerodynamic context and pose functions. Use transformed positions and actual hinge axes; apply to rotor hubs, wing strips and moving drag bodies. Support nested moving assemblies if present. Preserve zero-rate behavior and clarify whether rate is instantaneous or step-average when servos interpolate.

**Tests:** Stationary body with moving hinge, zero-rate limit, finite-difference pose derivative, reversing tilt rate, combined body rotation and tilt. Compare transition histories before/after.

### F07 — Moving CG, inertia and assembly angular momentum [P1/P2, L]

**Code:** `vehicle/massprops.js`, `vehicle/builder.js`, `physics/model.js:50–58,125–131,195–198`; documented in `docs/PHYSICS.md`.

The CG and inertia are frozen at the reference tilt angle. Existing spin gyroscopic terms are appropriate for the modeled rotor angular momentum, but they do not include the full mass motion and angular momentum of tilting nacelles or wing assemblies.

**Fix:** First compute CG shift, inertia change and moving assembly angular momentum over the full tilt range using actual component masses and pivots. If effects exceed agreed tolerances, implement pose-dependent mass properties and consistent multibody equations, including internal relative momentum, inertia derivatives and any acceleration coupling from the choice of reference point. Avoid merely swapping I(delta) into the fixed-inertia Euler equation: that would omit derivative and momentum terms. Keep a clear inertial versus body-frame CG convention. Include servo torque/reaction and actuator energy if modeling assembly dynamics.

**Tests:** Parallel-axis theorem at fixed tilt, mirrored assemblies, total linear/angular momentum conservation in a force-free system with moving components, finite-difference kinetic energy and correct fixed-geometry limit. Assess quantitative differences in CG/static margin and transition response.

### F08 — Wake selection and self-interaction plumbing [P1, D/R]

**Code:** `model.js:141,329,347`, `aero.js:409–410,467–470,559–560`, [`rotor.js:924–955`](https://github.com/ManvikPasula/sky3-evtol-sim/blob/abd93c6e6f08da7086d72e67875999c08d1bb4fa/src/physics/rotor.js#L924-L955).

The inspected `surfaceForces`/`bodyDragForces` paths pass a `washFrom` selector to `washAt`, but the physics callbacks only take a position, and `rotorWashVelocity` loops over all rotor states. The literal `'none'` is handled by the caller; other intended subsets, if used by schema or future geometry, are not honored by these callbacks. The impact on default presets is unquantified. Also check whether evaluating rotor-associated drag bodies near their own disks produces the intended local flow (not automatically a bug; nacelle immersion in wash may be physical).

**Fix:** Define a single documented selector contract (all, none, named/ID subset, explicit exclusions). Carry stable rotor IDs and pass the selector through every plant/controller callback. Decide whether each drag body or surface should see its parent rotor's wash. Include wake validity diagnostics and unit tests; avoid adding self-induced velocity to a rotor's freestream input when its BEMT already accounts for it.

**Tests:** Two distinguishable wakes, subset selection, none/all, own-rotor exclusion, mirrored geometry, controller versus plant evaluation.

### F09 — Actual rotor thrust/torque maps and Reynolds dependence [P1, L/V]

**Code:** `physics/rotor.js:147–193,266–284,376–398,542–561,703–732`; `tests/rotor.test.js:132–227`; presets in `vehicle/presets.js`.

Blade-element force decomposition and nondimensionalization appear sound:

```text
dT = 0.5 rho U² B c (Cl cos(phi) − Cd sin(phi)) dr
dQ = 0.5 rho U² B c (Cl sin(phi) + Cd cos(phi)) r dr
T = CT rho A (Omega R)²
Q = CQ rho A (Omega R)² R
T = 2 rho A vi sqrt(Vip² + (Vax + vi)²)   [normal Glauert working state]
```

The code includes annular momentum balance, Prandtl tip loss, table interpolation, a windmill/stopped model and empirical vortex-ring treatment. The actual blade chord, twist, polars and Reynolds variation are approximated. In particular, section drag is scaled once at a nominal operating point; Re is then held within each table. Current tests include generic static ranges and a specific APC 10×5E forward-flight point, not complete validation of the selected Sky 3 props.

**Fix:** Obtain exact propeller geometry and independent measured maps (thrust, torque/shaft power, RPM, density and inflow speed). Prefer measured `CT(J,Re)`, `CP(J,Re)` for production hardware, with `J=V/(nD)`, `CT=T/(rho n² D⁴)`, `CP=Pshaft/(rho n³ D⁵)`, `eta=J CT/CP` in propeller convention. Keep rotor versus propeller coefficient conventions explicit. Use a calibrated BEMT model for oblique conditions and interpolation/extrapolation where justified. Add Reynolds and, if applicable, compressibility dependence at blade-section level or as validated correction maps. Track the applicable range of every map. Do not infer cruise efficiency from static thrust alone.

**Tests:** Compare against held-out propeller data by RPM/advance ratio, including operating points near zero thrust, optimum efficiency, static hover and windmilling. Report errors in thrust and power separately, with absolute tolerances near zero and uncertainty of measurements. Proposed targets 5–10% static, 5% cruise power/efficiency after calibration; tighter relative precision may be necessary to resolve the leading design gap.

### F10 — BEMT solver, table resolution and off-table regimes [P1, V/R]

**Code:** `rotor.js:480–561,581–732,756–821`; `tests/rotor.test.js`.

The annular scalar root solver includes a fixed-point fallback when no bracket is found, returning an iterate without an explicit failure flag. This is a potential silent nonconvergence risk, not evidence that the normal preset tables are invalid. The stopped-blade blending is a practical approximation; continuity alone does not demonstrate physically accurate forces outside the validated BEMT domain. The VRS blend and negative-thrust momentum approximation have limited validity.

**Fix:** Record each annulus residual, bracket status, iterations and fallback convergence. Fail or flag table nodes that do not meet tolerance; investigate branch selection in descent/reverse flow. Expose off-table and stalled/reversed-blade exposure in mission metrics. Compare multiple radial/azimuthal resolutions and grid spacings; validate interpolation against direct solves and direct solves against data. Assess blade profile drag, reverse flow, stopped and windmill power/torque consistency. Add tip-Mach validity checks and compressibility corrections only where warranted.

**Tests:** Full grid residual sweep, table traversal in both directions, multiple initial guesses, near-zero RPM and zero thrust, edge boundaries, axial descent, high mu, continuity and energy sign. Check passive stopped-rotor drag and windmilling energy extraction; do not demand propulsive efficiency ≤1 in regimes where the conventional positive-power/positive-thrust definition is inapplicable.

### F11 — Parked, folding and windmilling rotors [P1, L/V]

**Code:** `physics/rotor.js:797–819`, `physics/motor.js:105–138`, `tests/propulsion.test.js`, `tests/rotor.test.js`.

Stopped lift-rotor drag is averaged over parking azimuth; folding depends on a smooth blend of axial flow direction and RPM. Actual parking orientation, blade hinge friction, deployment time, centrifugal effects, brake torque and autorotation can change drag and restart behavior. The 2+2/quadplane energy gap is small enough that this is an important architecture-specific uncertainty.

**Fix:** Measure parked prop drag versus azimuth and incidence, folding/unfolding loads, rotor restart and braking response at relevant cruise speeds. Model blade state (open, folding, folded, deploying) with hysteresis if the data warrant it. Model commanded parking only if the chosen ESC/position feedback implements it. Include the exposed hub/nacelle and actual stopped-blade orientation in drag measurements. Make the brake model match ESC firmware; do not assume regenerative energy recovery.

**Tests:** Drag and torque at representative airspeeds and directions, folding and deployment cycles, windmilling, braking from cruise speed, lift-rotor restart after long cruise. Check no uncommanded folding during needed lift, energy consistency and restart time under low battery voltage.

### F12 — Rotor–rotor and two-way rotor–wing interaction [P1, L]

**Code:** `physics/model.js:102–141`, `physics/rotor.js:924–955`, `physics/aero.js:402–539`.

The skewed wake model gives surfaces additional induced velocity and predicts download and blown controls, but other rotors do not see the wakes and wing/blockage does not feed back into rotor inflow. Wake velocity is superposed, without fully conserving the interacting wake's momentum or energy. Swirl and spatially varying induced inflow are not represented. These omissions can bias configurations differently and are especially consequential in hover and conversion.

**Fix:** Start with installed-system measurements (individual thrust and total aircraft vertical force, shaft/electrical power, control-surface effectiveness) over rotor spacing, height and tilt. Calibrate an interference/downwash correction with a documented range. If needed, solve coupled induced velocities from other rotors and represent wing blockage; add skewed wake, swirl or nonuniform inflow only when justified by data. Use a converged coupled solution and avoid double-counting self-inflow or induced drag. Consider vortex/free-wake methods or targeted CFD for difficult configurations rather than immediately replacing all BEMT.

**Tests:** Isolated-rotor limit, symmetric rotor pairs, overlap/spacing sweeps, installed rotor vs bare rotor, wing download, hover trim and wake effects on control moments. Compare both net force and power with measured data.

### F13 — Dynamic inflow, oblique rotor loading and vortex-ring state [P1/P2, L]

**Code:** `physics/rotor.js:401–492,542–561,841–871`; `docs/PHYSICS.md`.

Uniform azimuthal induced velocity within each annulus and instantaneous momentum equilibrium neglect dynamic inflow, flapping and wake distortion. The empirical vortex-ring model predicts mean behavior; it does not resolve unsteady thrust fluctuations or instability in descent. The largest hub moments and converted rotor operating points are particularly uncertain. The Osprey partial-conversion study documents significant stalled/reversed blade-element exposure.

**Fix:** First quantify the operating points visited by every candidate and identify regions beyond independent data. Fit transient induced-velocity states (e.g., a first-order inflow model or a validated finite-state model) against thrust-step and oblique-flow tests. Add cyclic/nonuniform inflow and blade flapping or elastic response if needed to predict hub moments and control authority. Add explicit VRS warning/validity regions and calibrated load variations; do not use a mean VRS curve to justify safe descent rates. Model rotor tip compressibility where relevant, and do not extrapolate section polars without validity flags.

**Tests:** RPM/thrust step response, oblique and axial inflow sweeps, hub moments versus measurements, combined pitch/tilt transients, descent flow validity flags and sensitivity to uncertain VRS loads. Verify the model reduces to steady BEMT in the steady normal-working-state limit.

### F14 — Wing lift, induced drag and Reynolds-dependent airfoil polars [P1, L/V]

**Code:** `physics/aero.js:137–315,402–539`, `vehicle/builder.js`, `docs/PHYSICS.md` section 6.

The sectional force direction and dynamic-pressure scaling are appropriate: `L=q S CL`, `D=q S CD`, `q=0.5 rho V²`. The attached branch uses an approximate finite-wing lift slope and `CD = CD0 + CL²/(pi e AR)` plus flap effects. The strips capture local relative flow and moments but do not constitute a coupled lifting-line solution. Spanwise velocity is discarded for strip loading, and static airfoil inputs and Oswald efficiency are assumed. The documentation estimates roll damping and aileron power about 19% high at AR 8 under its comparison assumptions. Agreement between two implementations using the same aerodynamic assumptions is not independent validation.

**Fix:** Obtain Reynolds-dependent polars for actual airfoil, chord, surface finish and flap geometry (SD7062, MH45, NACA 0009 where appropriate). Use wind-tunnel data or validated low-Re calculations with independent checks; include transition/roughness sensitivity. For attached flow, implement or cross-check a coupled lifting-line/VLM solution with geometry, twist and span loading. Ensure induced drag and finite-wing lift corrections are consistent and not counted twice. Calibrate profile/parasite drag separately from induced drag. Include representative sideslip and crossflow effects. Compare wing/tail static margin, trim and control derivatives to independent results.

**Tests:** Lift/drag curves at several Reynolds numbers, stall speed versus measured CLmax, elliptical-wing benchmarks, aspect-ratio and strip-resolution convergence, aileron/roll damping and tail stability, force orientation and passive drag. Separate errors in CL, CD and Cm. Evaluate all critical cruise/transition conditions, not only design speed.

### F15 — Unsteady stall, flap effects and downwash lag [P1/P2, L]

**Code:** `aero.js:157–315,416–423`, `physics/model.js:144–150`, `docs/PHYSICS.md` section 6.

The smooth static post-stall flat-plate blend enables ±180° angles of attack without divergent linear lift. It does not model stall hysteresis, dynamic lift/moment overshoot, recovery lag or spanwise separation. Flap deflection does not fully change stall angle; the downwash model is quasi-steady. This is most consequential for tailsitter and tilt-wing conversion.

**Fix:** Characterize static polars including flap deflection and high incidence. Measure or bound dynamic stall and separation behavior over representative reduced frequencies/pitch rates, then add a calibrated unsteady state model (e.g., separation lag or a more detailed dynamic-stall formulation if justified). Include flap-dependent CLmax, pitching moments, hinge loads and downwash lag; distinguish low-speed plate behavior from attached-flow derivatives. Keep states bounded through reverse flow and near-zero airspeed. Report when results enter an unvalidated stall regime.

**Tests:** Static limit, increasing/decreasing alpha cycles and hysteresis, rate dependence, flap-deflection sweeps, recovery, propwash-blown surfaces, reverse flow and transition histories. Require agreement with independent data before using transient stall predictions as a safe-flight boundary.

### F16 — Static trim versus dynamic stability and control authority [P1, V/L]

**Code:** `analysis/trim.js`, `analysis/performance.js` transition corridor, `control/allocator.js`, `control/controller.js`, `control/vtol.js`, `control/effectiveness.js`.

Force/moment equilibrium is necessary but not sufficient for stabilizability. A point on a minimum-power branch may have little pitch/yaw authority, limited remaining control reserve, an unstable open-loop mode or no reachable dynamic path from the neighboring trim point. Existing saturated-rotor/surface flags are not a full assessment of wrench feasibility.

**Fix:** Compute local linearizations about trim points (including actuator, motor and any inflow states), modal frequencies/damping and control effectiveness. Analyze attainable force/moment sets with actual actuator limits, rate limits, battery voltage and allocation priorities. Quantify control authority in both directions for each axis, including combined commands; examine conditioning and singularities. Trace reachable conversion branches using continuation and check nonlinear recovery for realistic disturbances, with separate trim-feasible, stable/stabilizable and maneuver-feasible labels. Assess Osprey CG sensitivity, tailsitter wind transitions and tilt-wing deceleration separately; improvements must be validated, not just tuned to the existing seed set.

**Tests:** Small perturbations around trims, actuator saturation and rate limiting, allocator residuals, gusts from multiple directions, simultaneous CG/mass/thrust/sensor errors, different controllers or schedules, low-SOC/cold control authority. Compare predicted modes with time-domain excitation and subsequently flight data. Avoid equating eigenvalues of an approximate plant with a guarantee of safety.

### F17 — Fuselage, booms, landing gear and installed drag [P1, L/V]

**Code:** `vehicle/builder.js:886–925`, `aero.js:548–577`, `analysis/performance.js:1160–1284`.

Component CdA values are rules of thumb based on skin friction, form factors and crossflow areas; bodies use a simple per-axis quadratic force law and a Munk couple. Fuselage potential lift and side force, junction/interference effects and some pose-dependent component effects are missing or approximate. The cruise ranking can flip with about 11 cm² equivalent drag area error.

**Fix:** Create an explicit component drag budget with units, reference areas, source, orientation, Re range and uncertainty. Measure or independently estimate clean and installed drag for all candidates, especially stopped rotors, tilted nacelles, gear, exposed electronics and wiring. Include sideslip loads and fuselage lift/moment as appropriate. Cross-check complete aircraft drag polar with glide and powered cruise tests; avoid double-counting lift-induced drag or wake interactions. Record sensitivity of mission energy to each uncertain contribution.

**Tests:** Passive drag direction/energy, pose transforms, expected speed scaling in valid regimes, component-removal/installation A/B tests, total drag polar and trimmed cruise-power comparison. The acceptance criterion for architecture ranking is uncertainty on the relative cruise-power difference, not just a 5% error on each isolated model.

### F18 — Motor/ESC operating-point, dynamics and thermal fidelity [P1, L/V]

**Code:** `physics/motor.js:65–155`, `physics/propulsion.js`, `vehicle/presets.js`, `tests/motor.test.js`, `tests/propulsion.test.js`.

The simple DC-equivalent motor relations are plausible: `Kt=60/(2 pi Kv)`, `I=(V−Kt Ω)/Rm`, `Qm=Kt(I−I0 sgn Ω)` (with regularization and limits). The governor approximates closed-loop RPM control and assumes ESC efficiency, braking behavior, winding resistance and current limits. Current clipping is physically meaningful only if the applied voltage/duty and power reflect the resulting actual controlled current. Motor and ESC temperature and winding inductance are omitted; some preset ratings and I0 are estimates.

**Fix:** Characterize selected motor/ESC/prop combinations over voltage, RPM, torque, duty and temperature. Verify whether Kv and resistance values are line/phase or equivalent DC quantities, and use consistent torque/current conventions. Distinguish phase and bus current, continuous and pulse limits. Fit losses (copper, speed-dependent iron/friction, switching and ESC conduction), loaded step response, braking/freewheel behavior and thermal network; use actual current-control firmware behavior. Update winding resistance with temperature and add derating. Add winding inductance only if required for intended transient fidelity; an averaged motor model may suffice for slow aircraft dynamics. Integrate with F01/F02.

**Tests:** No-load and stall (within safe manufacturer/test fixture limits), measured torque/current maps, motor/ESC efficiency and power balance, acceleration/deceleration, PWM saturation and low voltage, sustained hover thermal soak, cruise and transition peak loads. Validate real operating-point current, not only static thrust.

### F19 — Battery SOC, transient voltage and thermal modeling [P1, L/V]

**Code:** `physics/battery.js:49–79,105–132,140–243`; `analysis/performance.js:736–889`.

The current model uses an OCV curve, scalar resistance with temperature and SOC factors, a capacity-temperature factor and lumped heating/cooling. It is appropriate for first-pass estimates. However, temperature-adjusted available capacity is used directly in SOC; warming can change calculated SOC without charge entering the battery. This may approximate recovered usable capacity, but must not be confused with electrochemical SOC. OCV versus temperature, polarization/RC transients, entropic heating, aging and individual-cell differences are omitted. Cooling `hA` is assumed. The repository reports cold endurance threshold flips for Osprey and tandem tilt-wing under different cooling assumptions.

**Fix:** Measure actual pack OCV/SOC (with rest periods), pulse resistance and dynamic response across temperatures, SOC and currents. Track conserved charge separately from deliverable capacity; calibrate temperature-dependent OCV and resistance rather than assuming generic chemistry curves. Add a one- or two-RC Thevenin polarization model if pulse voltage error requires it. Fit lumped or multinode thermal parameters from heating/cooling experiments in the actual enclosure; include wiring/connector losses and thermal locations appropriately. Add entropic heat if relevant, aging/imbalance/weakest-cell bounds, and uncertainty in thermal and capacity parameters. Ensure the thermal endurance estimator and dynamic simulator share identical pack semantics and protection.

**Tests:** Constant-current discharge, pulse and rest recovery, temperature sweeps, cold-soaked and pre-warmed mission profiles, low-SOC landing loads, predicted vs measured temperature and voltage. Proposed targets: 2–3% voltage error plus a tight absolute cutoff-voltage error target; temperature within 3°C. Check thermal/charge conservation, and distinguish chemical energy, battery-terminal energy and available mission energy.

### F20 — Endurance calculation, reserve and mission equivalence [P1, L/V/R]

**Code:** `analysis/performance.js:425–562,646–734,810–889`, `analysis/requirements.js`, `scripts/trade-study.js`.

Endurance is estimated using steady trimmed powers and equivalent hover time for transitions; thermal calculations use a simplified segmented profile. Constant equivalent power does not preserve current peaks, voltage sag or I²R heating. The isothermal endurance integration checks finite current, uses a fixed-point landing budget and does not uniformly check loaded cutoff/current/thermal limits at each integration stage. The thermal estimator does check cutoff at its Heun stages but still assumes constant hover/cruise powers and a simplified transition load. Reported reserve is defined in usable charge relative to landing cutoff, not necessarily the same as a stated energy or mission-time reserve requirement. Some reported full-duration mission checks are stored constants rather than rerun.

**Fix:** Use the validated coupled plant/pack solver and a representative mission power time series, including takeoff, front/back transition, hover, turns and landing. Recompute propulsion capability at low SOC, not just energy availability. Apply consistent current, voltage and temperature feasibility at every phase; flag failed or missing integration/trim solutions instead of treating partial cruise as a valid complete budget. Validate fixed-point/bisection assumptions and convergence; use event handling for cutoff. Define reserve precisely (charge, energy, additional hover minutes, divert or contingency) against team requirements. Test cold and aged packs and uncertainty in cooling. Compare different architectures over the same useful mission/ground distance, payload and environmental conditions, not merely unequal cruise speeds for a fixed duration unless that is the specified mission.

**Tests:** Analytical constant-power cases, high-load transitions with same total Wh but different peak currents, infeasible takeoff/landing, boundary SOC, reserve accounting, full 45-minute closed-loop missions at relevant temperatures, and agreement between dynamic and reduced-order budgets with quantified approximation error. Re-run dated spot checks rather than hard-code them as new verification evidence.

### F21 — Mass, CG, inertia and geometry inputs [P1, L/V]

**Code:** `vehicle/builder.js`, `vehicle/massprops.js`, `vehicle/presets.js`, `vehicle/schema.js`, `tests/vehicle.test.js`.

Mass budgets, areal/linear structural densities and geometry are preliminary assumptions. Actual components, wiring, fasteners, adhesives, payload and structural reinforcement may materially change weight, CG and inertia. The 15% mass-mismatch simulations are useful but not a substitute for measured mass properties or combined uncertainty.

**Fix:** Replace rules of thumb with an actual bill of materials and measured component masses/locations; reconcile predicted versus assembled MTOW. Measure CG in multiple axes and over payload/tilt configurations; measure principal inertias with calibrated pendulum tests or validate CAD against physical measurements. Track inertia tensor and reference-frame conventions explicitly. Check geometry, units, axis signs, component positions and structural mass scaling; flag unrealistic parameter combinations. Add uncertainties and correlations to all inputs and re-evaluate margins whenever the build changes.

**Tests:** Closed-form inertia bodies, parallel-axis theorem, mirrored geometry, positive-definite physically realizable inertia, CG and mass conservation, actual assembly measurements. Proposed targets: mass within 1%, CG within 5 mm, inertia within 10%; tighten CG tolerance if control authority is especially sensitive.

### F22 — Loaded servos, actuators and conversion mechanism [P1/P2, L]

**Code:** `physics/model.js:225–236`, `vehicle/presets.js`, controller and actuator schema.

Servo motion is first-order plus rate and angle limits, independent of aerodynamic hinge moments or actuator supply voltage. The conversion mechanism can therefore move in the simulation even if a real servo lacks the torque or power to do so. Mechanical backlash, deadband, stiffness, stall, temperature and jam are not represented.

**Fix:** Calculate or measure hinge moment from aerodynamic loads, nacelle thrust geometry, gyroscopic reaction and assembly inertia. Characterize actual actuator torque–speed–voltage response, linkage leverage, friction and power draw. Enforce realistic angle/rate/torque/current constraints and include actuator/hotel power. Model command delay, backlash, jams and thermal derating where relevant. Check tilt under worst-case load and low bus voltage, not just unloaded bench speed.

**Tests:** Loaded rate and position tracking, end stops, torque saturation, asymmetric tilt, stuck actuator, power consumption and transition under load. Validate mechanism strength separately; commanded position is not proof of achieved position.

### F23 — Atmosphere, turbulence, wind and ground effect [P1/P2, L/V]

**Code:** `core/atmosphere.js`, `core/wind.js`, `physics/rotor.js:744–788`, `physics/ground.js`, `tests/core.test.js`, `tests/ground.test.js`.

ISA-style atmosphere, seeded Dryden turbulence, 1/7 wind shear and one-cosine gusts are useful standardized inputs. The documented wind reference is at 6 m; a 6.5 m/s reference produces about 8.2 m/s at 30 m. A uniform airframe-wide gust omits spatial differences and rotational gusts, and frozen-field assumptions at hover need careful interpretation. The Cheeseman–Bennett ground effect is a simple image-model correction with a minimum height/fade and oblique-flow factor. Real multi-rotor ground effect, recirculation and wing ground effect are not fully modeled. Point landing contacts use regularized friction and a spring/damper; crash metrics are sampled rather than a full impact analysis.

**Fix:** State wind reference height, direction convention, turbulence intensity and environment for every case. Validate atmospheric density and viscosity independently. Add spatially correlated turbulence/gust gradients across rotor/wing locations and more representative site wind cases if relevant; separate stochastic sensor/plant streams. Compare ground effect and installed hover near ground to test data. Characterize landing gear stiffness/damping/friction and collision geometry, including prop strike or airframe contact if needed. Detect all relevant contact events and peak loads at appropriate time resolution. Do not use this simplified landing model as a structural impact or safe-touchdown certification.

**Tests:** ISA reference cases, turbulence variance/autocorrelation/PSD at several heights and speeds, wind-direction and altitude conventions, matched realizations across timesteps, isolated and installed IGE/OGE comparisons, contact convergence and energy dissipation, multiple contacts/bounces, geometry strike checks.

### F24 — Actual navigation estimator, sensors and controller implementation [P1/P2, L/V]

**Code:** `sim/simulator.js:52–288,357–600`, `control/*`, `docs/CONTROL.md`, `docs/VALIDATION.md`.

The realistic sensor profile adds errors to ground truth rather than running an actual estimator. Wind estimate comes from filtered true wind, and landing detection uses true gear contact. It omits estimator convergence/divergence, GNSS multipath/dropouts, magnetometer/EMI issues, actual IMU vibration spectra, pitot installation/propwash effects, latency and timing jitter. A simulated controller using this surrogate may outperform actual hardware.

**Fix:** Create an interface for raw sensors with calibrated noise, bias, timing, scale, mounting and installation effects. Run the intended autopilot/estimator through software-in-the-loop (SIL), then hardware-in-the-loop (HIL); reproduce actual motor/servo commands, telemetry rates and delays. Derive wind/landing estimates from accessible measurements, not privileged truth, for validation cases. Inject GNSS loss, pitot error, magnetometer disturbances, IMU vibration/aliasing and estimator resets. Record true and estimated metrics separately. Verify controller tuning and mode-transition logic on unseen disturbances and hardware.

**Tests:** Sensor calibration and delay checks, truth-only baseline, real estimator state error and consistency, dropout recovery, delayed/biased sensors, saturation and abort logic, SIL/HIL comparisons. Use physical position error for operational acceptance, not just controller-estimated hold error.

### F25 — Robustness sampling, combined perturbations and statistical claims [P1, V]

**Code:** `scripts/validate.js`, `docs/validation/*`, `docs/VALIDATION.md`, `analysis/tradestudy.js`.

The recorded 420 cases include seven presets, fifteen scenarios and four seeds. Four zero-failure independent trials of one scenario would still have a one-sided exact 95% upper failure-probability bound `1−0.05^(1/4) = 52.7%`. For 30, 100, 300 and 1000 zero-failure trials, corresponding bounds are 9.50%, 2.95%, 0.99% and 0.30%. These apply only to identically distributed independent draws from the defined model/scenario. Do not pool heterogeneous cases or claim real-world failure probability from simulations of an unvalidated model.

**Fix:** Define intended operating envelope and joint uncertainty distributions; run larger independent seed sweeps with combined mass/CG/thrust/inertia/aero/battery/sensor perturbations. Use paired common disturbances across designs to estimate differences and separate random noise from systematic bias. Include worst-case/space-filling search near boundaries, unseen validation cases and independent controller tuning/test partitions. Predeclare success criteria and sample sizes. Report exact scenario, parameter distribution, failures, confidence bounds and model-form limitations; retain failed cases and time histories for root cause. For safety decisions, statistical simulation alone is not sufficient.

**Tests:** Reproducibility and independence of RNG streams, consistent scenario definitions, failure-classification tests, known binomial interval examples, simultaneous uncertainty and regression of all currently documented failures. Store seeds, configs and commit IDs.

### F26 — Design-specific uncertainty and score/rank robustness [P1, V]

**Code:** `analysis/tradestudy.js`, `analysis/requirements.js`, `scripts/trade-study.js`, `docs/TRADE_STUDY.md`.

Existing sensitivity cases perturb many quantities across all designs together and score-weight sampling examines subjective ranking robustness. Neither is a substitute for estimating uncertainty in design-specific physical predictions. Common perturbations can cancel in differences while actual installed propeller drag, efficiency and mass errors need not cancel.

**Fix:** Establish a parameter/provenance registry and correlations: shared systematics (density, common chemistry); design-specific (installation, interference, stopped prop drag); component-specific (motor losses, blade geometry); manufacturing (CG, mass, incidence); environment and operations (wind, temperature, latency, aging); model-form discrepancy (stall and wake models). Use ranges/distributions justified by data; distinguish epistemic and aleatory uncertainty, and use bounded scenarios if distributions are unjustified. Propagate through trim, missions and requirements, not merely reweight nominal score. Report distributions or bounds for energy, endurance, control margins and pairwise differences; rank probabilities, worst-case and lower-tail performance, and probability of requirement satisfaction conditional on the model. Include common-mode correlations in pairwise comparisons and sensitivity attribution. If differences are below uncertainty, return tied/inconclusive instead of a winner.

**Tests:** Toy examples with correlated/independent errors and rank reversals, reproducible sampled draws, convergence of estimated quantiles, uncertainty propagation through nonlinear cutoff and infeasibility, and validation of confidence/credible interval interpretation. For a positive 2+2 energy advantage, require the interval on `E_quadplane − E_2+2` to exclude zero with agreed confidence and meaningful margin; account for differing mission utility.

### F27 — Structural strength, flexibility, vibration and aeroelasticity [P2, L; safety gate]

**Code:** No structural plant; `docs/PHYSICS.md` lists flexibility, fatigue and vibration exclusions.

Rigid-body simulation cannot establish boom/wing bending, mount stress, tilt-hinge loads, fatigue, flutter, whirl flutter, servo linkage strength or rotor structural margins. Vibration currently appears mainly as sensor noise. Large rotor hub moments and rotating assemblies make these independent design concerns.

**Fix:** Build an independent load-case and structural substantiation process with measured geometry/materials and conservative load factors. Use aero/propulsion loads with uncertainty as input to beam/FEA analyses where appropriate; include motor mounts, joints, booms, tilt mechanisms, fatigue and aeroelastic modes. Measure modal frequencies, damping and vibration under representative propulsion conditions; compare to control bandwidth and rotor harmonics. Add flexible modes to the simulator only when they materially affect flight dynamics, while maintaining a separate strength/safety analysis. Consult qualified team advisors and follow the institution's flight-test and safety procedures.

**Tests:** Static deflection, modal/ground vibration testing, load cases, strain where appropriate, fatigue and flutter analyses, hardware proof/inspection protocols approved by responsible engineers. Do not infer structural safety from simulated rigid-body g-load alone.

### F28 — Fault injection and contingency behavior [P1/P2, L; safety gate]

**Code:** `sim/simulator.js`, `control/controller.js`, `control/allocator.js`, `physics/model.js`; documented failure-model omissions.

No motor-out, ESC failure, jammed actuator or sensor-loss model was identified in the audit. An architecture's nominal mission pass does not establish redundancy. Failure behavior also depends on battery/servo power distribution, estimator response and attainable residual wrench.

**Fix:** Define credible fault modes, timing, detection latency and combinations from hardware design and hazard analysis. Add motor loss/degradation, ESC stuck/off, servo jam/rate loss, asymmetrical tilt, battery sag/disconnect, sensor failure and communications delay. Evaluate residual control authority and realistic abort/landing policy; distinguish recoverable, controlled termination and unrecoverable conditions. Ensure the controller cannot access true fault state unless the actual detection system could know it. Evaluate faults at critical phases, speeds, SOC and CG. Do not conduct hazardous physical failure trials until a responsible flight-test review authorizes a safe method.

**Tests:** Fault onset at hover, transition and cruise, commanded vs achieved actuator motion, detection and abort timing, missed/false detection, remaining power and control margins. Use SIL/HIL and progressively validated test procedures.

### F29 — Simulation diagnostics, validation provenance and automated gates [P1, V/R]

**Code:** `sim/simulator.js:612–652,848–933`, `scripts/validate.js`, `scripts/trade-study.js`, tests and generated docs.

The current mission pass criteria include ground contact, touchdown speed/tilt, altitude loss, stall load and load factor, but the inspected validation criteria do not gate all electrical/thermal/structural constraints. The numerical-divergence check explicitly samples only selected state components. Reported results can be stale after model changes, and some spot checks are stored constants.

**Fix:** Define machine-readable result status (verified calculation, invalid model domain, solver nonconvergence, operational limit violation, mission failure, pass). Check finiteness and invariants of all states and forces; track conservation and solver residuals. Include envelope excursions, electrical and actuator limits, safety flags, peak loads and uncertainty. Log physics-step extrema independently of downsampled UI/log outputs. Save commit SHA, input/config hash, runtime/version, dt, RNG seeds, data/calibration versions and test command in every generated report. Add CI tests and fast physics gates on commits; run larger mission and uncertainty suites on a scheduled/release basis. Reject stale comparison artifacts; preserve raw data and failed cases. Keep UI/mock outputs visually distinguished from true plant outputs and ensure all units and design identifiers match.

**Tests:** Inject NaN/infeasible conditions and verify explicit failure rather than a plausible plot; check stale results detection; verify deterministic reruns, traceability and data/metric consistency; gate required results before a design review. Audit reset reproducibility, including the battery current hint in F01.

## 5. Rigid-body dynamics: what to retain

The inspected plant uses NED world axes, FRD body axes at CG, SI units and a body-to-world quaternion. The Newton–Euler equations are appropriate for the stated fixed-mass/fixed-inertia assumptions:

```text
m dv_world/dt = R(q) F_body + m g e_z
I domega/dt = M_body − omega × (I omega + H_rot)
H_rot = sum(s_i J_i Omega_i a_i)
dq/dt = 0.5 q ⊗ [0, omega]
J_i dOmega_i/dt = Qmotor_i − Qaero_i
```

The existing moment assembly includes rotor thrust and moment arms, hub moments, spin reaction torque `−s (Qaero + J dOmega/dt) a`, and tilt reaction `−s J Omega da/dt`. These expressions are consistent with the modeled spin angular momentum and fixed body inertia. No fundamental sign error was identified in the inspected main rigid-body equations. Preserve these terms during remediation; extending to moving mass properties requires the additional terms in F07.

Retain and strengthen existing angular momentum, energy conservation, gyrostat precession, quaternion rotation, ground-contact and analytical tests. In particular, verify **vector** world angular momentum conservation, not merely its magnitude, in force-free cases; verify energy balance only in physically appropriate conservative cases (actuator work/dissipation otherwise matters). Audit sign conventions at interfaces whenever adding states or reference frames.

## 6. Experimental validation campaign

The most valuable experiments reduce errors in the dominant energy terms, not simply make the simulation more elaborate. Use calibrated instruments, repeat measurements, document uncertainty and conditions, and reserve independent data for validation rather than fitting all available data. Physical testing, especially powered propeller tests, battery testing and flight, must follow responsible engineering supervision and approved facilities/procedures.

| Order | Experiment | Measurements | Proposed acceptance target / intended use | Issues |
|---:|---|---|---|---|
| 1 | Actual BOM and mass properties | Mass, CG, inertias, geometry | Mass 1%, CG 5 mm, inertia 10%; actual payload/tilt states | F07,F21 |
| 2 | Propulsion bench characterization | T, Q, RPM, V, I, input/shaft power, thermal response | Static thrust/power 5–10%, match transient response | F01,F09,F18 |
| 3 | Axial-flow propeller characterization | CT, CP, efficiency vs J/Re, cruise speed | Cruise power/efficiency 5% initially; tighter pairwise uncertainty for close rankings | F09,F10,F11 |
| 4 | Installed propulsion and drag | Total force, individual thrust, download, stopped-rotor drag, power | 5–10% installed hover; resolve relative cruise-power error | F05,F08,F11,F12,F17 |
| 5 | Battery pack and thermal tests | Voltage, current, charge, temperature, rest recovery, pulses, cutoff | Voltage 2–3%, temperature 3°C; validate landing-power and reserve | F01,F02,F19,F20 |
| 6 | Wing/airframe aero characterization | CL, CD, Cm, stall, flap effects, stability/control derivatives | Cruise drag/power 5% initially; stall uncertainty explicitly bounded | F14,F15,F17 |
| 7 | Mechanism and structural testing | Hinge load/rate, actuator current, static deflection and modes | Meet measured actuator and separate structural design limits | F07,F22,F27 |
| 8 | SIL/HIL and bench sensor tests | Delays, estimator response, controller/actuator behavior | Match actual interfaces and predeclared safety gates | F16,F24,F28 |
| 9 | Approved incremental flight validation | Hover power, trim, cruise drag/power, rates, transition altitude and timing | Hover power 5–10%; cruise power 5%; transient tolerances set from intended envelope | F12–F16,F23,F24 |
| 10 | Full representative mission validation | Total Wh, minimum voltage, reserves, temperature, performance | Mission energy 5% initially; demonstrated requirement margin with uncertainty | F20,F25,F26,F29 |

### Suggested data format and traceability

For every measurement store hardware serial/configuration, calibration date, environmental conditions, timestamp, sample rate, units, coordinate convention, raw channels, processing scripts, uncertainty, test operator and data validity flags. Keep raw data immutable; version derived fits and holdout datasets. For propulsion, log both shaft and electrical power if possible to separate aero and electrical errors. For cruise comparisons, measure true airspeed and account for wind, battery state and trajectory/altitude changes rather than treating every instantaneous electrical power as level-flight power.

A simple model-validation residual table should include condition, measured mean, measurement uncertainty, prediction, signed error, absolute error, percent error where meaningful, and calibrated model/data version. Report systematic bias, spread and worst case across relevant conditions. Never invent confidence intervals from benchmark tolerances alone.

## 7. Reproduction and verification workflow

From the repository root (commands based on the reviewed documentation; not executed as part of this audit):

```bash
# Record source identity and environment.
git rev-parse HEAD
node --version

# Unit/integration tests.
npm test

# Run a representative single cell without modifying recorded docs.
node scripts/validate.js osprey --cases wind180 --seed 5 --no-write

# Reproduce the mission matrix and seed sweep (may take several minutes).
# Omit --no-write only when intentionally regenerating repository reports.
node scripts/validate.js --workers 2 --no-write
node scripts/validate.js --seeds 0,5,9,13 --workers 2 --no-write

# Quick trim-focused trade study.
node scripts/trade-study.js --quick --no-write

# Full trade study. It reads the stored robustness-seeds results for some scores;
# regenerate those at the same commit before publishing a new final study.
node scripts/trade-study.js --workers 4 --no-write

# Single mission with printout.
node scripts/run-mission.js tilt-2p2 transition-test --wind 6.5 --winddir 180
```

The reviewed docs note that `validate.js` exits nonzero if any mission fails; this is expected for the recorded baseline. A nonzero exit is not by itself evidence of a numerical bug. Conversely a green unit-test suite does not establish flight safety. Run the documented Node version (Node 22) or verify compatibility with the actual environment. The `--no-write` runs will not update stored artifacts; deliberately regenerate the matching seed results before a published full trade study.

### Proposed new verification harness

Add a deterministic script and test suite (suggested names, not existing files):

- `scripts/verify-physics.js`: analytic checks, electrical network residuals, steady trim rotor residuals, full-state finiteness, power accounting, model-domain warnings, mass-property and frame checks.
- `scripts/convergence.js`: configurable physics step/controller rate, common wind inputs, table resolution and wing-strip count; emit numerical differences and plots or CSV.
- `scripts/validate-hardware.js`: compare against versioned independent test data and write residual/uncertainty reports.
- `scripts/uncertainty-study.js`: paired architecture draws, shared/independent parameter variation, physical feasibility and rank/requirement uncertainty.
- `tests/electrical-coupling.test.js`, `tests/trim-equilibrium.test.js`, `tests/moving-geometry.test.js`, `tests/wake-selection.test.js`, `tests/model-validity.test.js`: regression tests covering confirmed discrepancies and failure cases.

Prefer targeted small reproducible unit tests for every corrected defect, then integration and mission tests. Include failing-before/passing-after evidence and check unrelated presets for regressions. Do not change pass thresholds just to make previously failing cases green.

## 8. Ordered implementation backlog

Suggested work packages below preserve dependencies and identify measurable completion gates. A checked box should mean implemented, reviewed, regression-tested and documented, not merely coded. Use issue IDs to create individual GitHub tickets; none are marked complete here.

### Milestone A — Physics and numerical correctness (P0)

- [ ] **F01** Coupled bus/motor/ESC solve with physical saturation and conservation diagnostics.
- [ ] **F02** Discharge/charge/voltage/temperature constraints and protection, shared across mission and analysis.
- [ ] **F03** Explicit rotor/electrical equilibrium and feasibility in trim; consistent solver limits.
- [ ] **F04** Complete-system timestep and resolution convergence, deterministic reset and matched inputs.
- [ ] **F29 (core subset)** Failure flags, complete state checks, metrics and provenance; prevent invalid runs from appearing as passes.

**Exit gate:** No phantom power; documented physical limits; valid trim and consistent steady flight; numerical error below agreed budget; regression suite executed on pinned commit. Recompute baseline trade study.

### Milestone B — Architecture comparison credibility (P1)

- [ ] **F05** Nacelle local axes, moving drag centers and shared orientation logic.
- [ ] **F06** Hinge-relative flow velocities.
- [ ] **F07** Quantify pose-dependent mass properties; implement consistent dynamics if significant.
- [ ] **F08** Honor wake selectors and document self-wash policy.
- [ ] **F09** Actual-prop thrust/torque/efficiency maps and Reynolds dependence.
- [ ] **F10** BEMT node convergence, off-table validity and resolution diagnostics.
- [ ] **F11** Parked/folding/windmilling rotor characterization.
- [ ] **F12** Measure and calibrate installed rotor/wing and rotor/rotor interference.
- [ ] **F14** Independent finite-wing and airfoil polar checks.
- [ ] **F17** Installed parasite/side-force drag budget and independent cruise tests.
- [ ] **F18** Actual motor/ESC loss, transient and thermal limits.
- [ ] **F19** Battery electrical and thermal characterization.
- [ ] **F20** Consistent complete mission energy, reserve and cutoff feasibility.
- [ ] **F21** Measured mass, CG and inertia; realistic BOM.
- [ ] **F26** Configuration-specific uncertainty propagation and pairwise ranking.

**Exit gate:** Independently validate dominant power terms and battery margins; establish pairwise uncertainty or explicitly report inconclusive energy ranking. Compare architectures at the same useful mission and requirements.

### Milestone C — Transition and control fidelity (P1/P2)

- [ ] **F13** Dynamic rotor inflow/oblique/VRS model and validity bounds.
- [ ] **F15** Unsteady stall, flap polars and downwash lag.
- [ ] **F16** Stability, controllability and dynamic transition corridor.
- [ ] **F22** Loaded conversion actuator dynamics and limits.
- [ ] **F23** Spatial wind/gusts, ground effect and contact validity.
- [ ] **F24** Actual estimator/autopilot SIL/HIL and sensor realism.
- [ ] **F25** Larger seed sweeps, joint perturbations and statistical reporting.
- [ ] **F29 (extended)** Automated physics and hardware-validation gates and reproducible mission artifacts.

**Exit gate:** Quantified transition-domain accuracy, demonstrated actuator/control margins and validation against independent data; no extrapolation of simulated results into a claimed safe envelope without further review.

### Milestone D — Safety substantiation (separate, not optional for safety conclusions)

- [ ] **F27** Structural load, strength, fatigue, modal and aeroelastic substantiation.
- [ ] **F28** Fault injection, residual authority and contingency validation.
- [ ] Complete approved incremental physical flight-test campaign and independent design/safety review.

**Exit gate:** Defined and accepted by the responsible team engineers and safety authorities. This report and the simulator do not confer flight authorization.

## 9. Design-review decision gates

| Gate | Required evidence before decision | Current disposition |
|---|---|---|
| Concept shortlist | Physical plausibility, nominal trim, gross control constraints | Provisional 2+2 and quadplane shortlist reasonable |
| Architecture selection | Comparable mission, actual BOM, installed propulsion/drag, quantified energy/control uncertainty | Not closed |
| Motor/prop/ESC selection | Actual operating maps, continuous/pulse and thermal margins, low-voltage operation | Not closed |
| Battery and endurance | Validated pack model, end-of-mission hover/landing power, reserve and cold/aged margins | Not closed |
| Transition envelope | Validated unsteady/installed aero, real actuator and controller margins, SIL/HIL and incremental flight evidence | Not closed |
| Flight readiness | Independent structural, electrical, operational and failure safety reviews | Outside current simulator credibility |

### Recommendation to the team

Continue developing the simulator. Use it now to reject clearly infeasible concepts, compare directional effects, and identify informative hardware tests. Do not treat a 2.1% nominal energy gap as a reliable optimization result. Prioritize measured cruise drag and actual propeller efficiency, mass/CG, installed hover performance and cold-pack behavior ahead of increasing computational complexity for its own sake. The quadplane's lack of conversion actuators is a meaningful architectural simplification; the 2+2 may offer aerodynamic integration benefits. Quantify both rather than assume either is the final winner.

## 10. References and primary evidence

### Repository source and documentation

- [Reviewed revision](https://github.com/ManvikPasula/sky3-evtol-sim/tree/abd93c6e6f08da7086d72e67875999c08d1bb4fa)
- [PHYSICS.md](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/PHYSICS.md)
- [VALIDATION.md](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/VALIDATION.md)
- [CONTROL.md](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/CONTROL.md)
- [SPEC.md](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/SPEC.md)
- [TRADE_STUDY.md](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/TRADE_STUDY.md)
- [Trade study results](https://github.com/ManvikPasula/sky3-evtol-sim/blob/main/docs/trade-study/results.md)
- [Mission matrix and robustness results](https://github.com/ManvikPasula/sky3-evtol-sim/tree/main/docs/validation)
- [Physics source](https://github.com/ManvikPasula/sky3-evtol-sim/tree/main/src/physics), [analysis source](https://github.com/ManvikPasula/sky3-evtol-sim/tree/main/src/analysis), [tests](https://github.com/ManvikPasula/sky3-evtol-sim/tree/main/tests)
- [Repository research notes](https://github.com/ManvikPasula/sky3-evtol-sim/tree/main/docs/research) (check original provenance and validate exact hardware rather than relying on memory or retailer summaries).

### External resources for follow-up validation

The following are recommended sources and frameworks; this report does not claim a new independent data comparison against them has been completed.

- [UIUC Propeller Database](https://m-selig.ae.illinois.edu/props/propDB.html): measured propeller thrust and power coefficients over advance ratio/RPM; useful for independent BEMT benchmarks and exact propellers where available.
- [UIUC Airfoil Data Site](https://m-selig.ae.illinois.edu/ads.html): low-speed airfoil data and geometry; check Reynolds number, surface condition and actual data provenance.
- [Molicel](https://www.molicel.com/): obtain the current official INR-21700-P45B datasheet and manufacturer operating limits, including discharge versus charging conditions and temperature restrictions. The repository assumes a 4.5 Ah cell, 45 A discharge rating and 15 mΩ cell resistance; verify these against the applicable datasheet and actual packs. A discharge rating is not a charge-acceptance rating.
- [NASA-STD-7009, Standard for Models and Simulations](https://standards.nasa.gov/standard/nasa/nasa-std-7009): framework for intended use, model credibility, verification, validation and uncertainty; not a claim that the Sky 3 simulator is compliant.
- J. Gordon Leishman, *Principles of Helicopter Aerodynamics*: rotor momentum theory, blade-element analysis, dynamic inflow and vortex-ring-state limitations.
- Randal W. Beard and Timothy W. McLain, *Small Unmanned Aircraft: Theory and Practice*: small-UAV flight dynamics, aerodynamic approximations and control.
- USAF Stability and Control DATCOM: conceptual aerodynamic derivatives and empirical correlations; confirm applicability to low-Re, blown and high-incidence configurations.

---

**Final conclusion:** The physics foundation is sufficiently promising to warrant continued use for conceptual engineering, but verified code is not the same as validated predictive accuracy. Fix the identified discrepancies, measure the hardware, run independent verification and validation, and quantify the relative uncertainty before letting the simulator determine the final design.
