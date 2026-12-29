# Flight control

> **Status: current** (as of 2026-12-25, code `4fc7756`). Covers the simulated autopilot (`src/control/`), the sensor and navigation-error model (`src/sim/simulator.js`), the missions it flies and how a run is classified (`src/sim/mission.js`, `scripts/validate.js`), the parameters you can change, and how the same controller flies the motor-placement variants. The results quoted in §13 were generated before the placement study (mission matrix 2026-12-24, airplane-mode check and authority screen 2026-12-23). They still reproduce on `4fc7756`, although the freshness checks report them as stale for a known, harmless reason (§13).

How the simulated autopilot works: `src/control`, the sensor model in `src/sim/simulator.js`, and the parameters you can change. The plant it flies is described in [PHYSICS.md](PHYSICS.md). Where [SPEC.md](SPEC.md) and the code differ, this document follows the code.

**New here?** Read §1 (architecture), §5.1 (how airplane mode uses the control surfaces), §7 (transitions), §14 (missions and how a run is scored) and §13 (what the results show and what they do not). §16 lists every physics-audit change that touched the controller and where it is described. Words used throughout:
- **INDI** (incremental nonlinear dynamic inversion): the inner loop asks only for the *change* in force and moment from what the aircraft is doing now (§3).
- **WLS** (weighted least squares) **allocation**: turns the wanted force and moment into rotor thrusts and servo angles, trading off axes by weight when the actuators run out (§5).
- **TECS** (total energy control system) and **L1**: the airplane-mode speed/height loop and the path-following law (§6.2).
- **MC / FW**: multicopter (hover) mode and fixed-wing (airplane) mode. A **front transition** goes from MC to FW; a **back transition** goes from FW to MC.
- **Quad-chute**: an automatic abort from a transition or airplane mode back to multicopter mode (§9.3).
- **Plant**: the simulated aircraft (physics). The controller has its own *nominal* copy of the vehicle model, which can differ from the plant (mismatch cases, faults).

The controller is a research-style design modelled on PX4 / ArduPilot practice. It is **not** PX4 or ArduPilot: gains and behaviour will not carry over one-to-one, and several pieces (INDI, WLS allocation, the tailsitter and tilt-wing logic, the protections below) would be custom flight software (relevant to SKY3-005).

## Contents

1. [Architecture](#1-architecture)
2. [Sensors and navigation errors](#2-sensors-and-navigation-errors)
3. [INDI inner loop](#3-indi-inner-loop)
4. [Control effectiveness](#4-control-effectiveness)
5. [WLS allocation](#5-wls-allocation)
6. [Modes and outer loops](#6-modes-and-outer-loops)
7. [Transitions](#7-transitions)
8. [Wind handling](#8-wind-handling)
9. [Protections](#9-protections)
10. [Configuration specifics](#10-configuration-specifics)
11. [Parameters](#11-parameters)
12. [Tuning](#12-tuning)
13. [Tests, results and limits](#13-tests-results-and-limits)
14. [Missions, start state, faults and run outcome](#14-missions-start-state-faults-and-run-outcome)
15. [Motor-placement variants and the swirl model](#15-motor-placement-variants-and-the-swirl-model)
16. [Physics-audit changes in the controller](#16-physics-audit-changes-in-the-controller)
17. [Code map](#17-code-map)

## 1. Architecture

```mermaid
flowchart TD
  M[Mission sequencer / UI sticks<br/>sim/mission.js] --> MM[Mode manager<br/>controller.js]
  MM -->|MC, transitions| PV[Position and velocity loops<br/>mc.js]
  MM -->|FW| FW[TECS and L1<br/>fw.js]
  PV --> ATT[Attitude setpoint and rate setpoint<br/>attitude.js]
  FW --> ATT
  ATT --> INDI[INDI increments dF, dM]
  INDI --> WLS[WLS allocation<br/>allocator.js, effectiveness.js]
  WLS --> ACT[Rotor speed and servo commands]
  ACT --> PLANT[6-DOF plant]
  PLANT --> S[Sensor and navigation error model]
  S --> MM
  S --> INDI
```

| Loop | Rate | Note |
|---|---|---|
| Physics | 500 Hz | RK4 |
| Controller (all layers) | 250 Hz | every second physics step |
| Log | 50 Hz | |

The controller sees only the sensor and navigation outputs of section 2. Since the physics audit (F24) it has no privileged information:
- the wind estimate is formed from measured signals (pitot, nav velocity and heading), as an EKF2-class estimator does;
- landing and lift-off are detected from nav velocity, gyro and RPM-derived thrust, as the PX4 land detector does (§6.1).

The true wind and the true gear contact are logged only.

The controller keeps its own **nominal** vehicle model. In mismatch runs the plant differs from it, and plant-side faults (rotor and servo, PHYSICS.md §10, §14 below) are never reported to it. Its rotor-thrust estimate has no ground effect, and its effectiveness model never includes the optional slipstream swirl (§15).

## 2. Sensors and navigation errors

This section is the built-in controller's navigation model (errors added to truth). The opt-in raw sensor suite (`sensorSuite`), external controllers (`control: 'external'`) and PX4 SITL replace the built-in controller's inputs or the controller itself; they are described in [AUTONOMY_SIM.md](AUTONOMY_SIM.md). The built-in controller does not read the raw suite or a map's GNSS outages.

Profiles:
- `realistic` (default);
- `ideal`: truth, no noise, no delay;
- `degraded` (campaign profile C): IMU noise and vibration ×2, tilt error 0.6°, heading 4°, horizontal position 2.5 m, height 1.5 m, pitot scale 5 %.

Select a profile with `--sensors` (scripts), `opts.sensors` (`runMission`) or the `SKY3_SENSORS` environment variable. The profiles are defined in `SENSOR_PROFILES` in `src/sim/simulator.js`.

| Signal | Realistic error model (1σ) |
|---|---|
| Gyro | 0.003 °/s/√Hz noise + 0.3 °/s vibration at hover rotor speed |
| Accelerometer | 100 µg/√Hz noise + 0.4 m/s² vibration |
| Vibration scaling | with mean rotor speed squared, capped |
| ESC RPM telemetry | 0.3 % |
| Pitot (body x only) | 0.3 m/s noise, 2 % scale error drawn once per seed, reads 0 in reverse flow, flat to about ±15° |
| Wind estimate | from pitot and nav velocity in wing-borne flight (below); held, and flagged invalid until the first fusion |
| Attitude (tilt) | 0.3°, correlation time 60 s |
| Heading | 1.5°, 100 s |
| Horizontal position | 0.7 m per axis, 60 s (zero at arming) |
| Height | 0.4 m, 30 s (zero at arming) |
| Velocity | 0.07 m/s, 5 s |
| Transport delay | 1 controller sample (4 ms) |

- Navigation errors are seeded Gauss–Markov processes smoothed by a low-pass, on their own random stream.
- **Fixed draw order (audit G6):** every sensor tick draws the same block of 8 + n_rotors standard normals in the same order (gyro ×3, accel ×3, RPM ×n, airspeed, AoA vane), whether or not a rotor is stopped or the vane is gated. The same seed therefore gives the same noise sequence even after two flights diverge.
- There is no estimator (EKF) in the loop: the errors stand in for one. Sensor dropouts and sensor faults are not modelled.
- Air-relative velocity used by the controller is `R(q̂)ᵀ(v̂ - ŵ)`: it does **not** see instantaneous turbulence, especially vertical gusts.
- An angle-of-attack vane is available (`aoaVane: true`) but off by default.

### Wind estimate (audit F24)

`SensorModel._windStep` estimates the horizontal wind as an EKF2-class estimator with airspeed and synthetic-sideslip fusion does in steady state.

- **Fusion condition:** the pitot reads at least 0.9 `V_s` (`windFuseMinFrac`), and the inferred flow angle at the probe is within ±15° (`windFuseAlphaMaxDeg`).
- **Wind sample:** the air velocity is taken to lie in the body x–z plane (zero sideslip), with magnitude equal to the pitot reading and no vertical wind. The flow angle comes from the nav vertical velocity. The wind sample is the nav velocity minus the pitot airspeed along that direction.
- **Smoothing:** the first sample initialises the estimate. After that, an expanding average settles to `τ = 5 s` (`windEstTau`).
- **Hold:** in hover, slow transition and reverse flow the estimate is held. It is zero and flagged invalid (`windValid = false`) until the first fusion.
- **Errors carried into the estimate:** pitot scale error, heading error, real sideslip and turbulence along the probe, as on hardware.
- **While the estimate is invalid** (`windInvalidPitot`), the controller uses the pitot reading for its forward airspeed, for the front-transition tail-wind correction and in the tailsitter transition solver.

**Estimate resets (decision D-G7).** The first fusion re-estimates the wind; the air does not change. The estimator therefore publishes the reset PX4-style, as a counter and a delta (`windResetCounter`, `windResetDelta` in the sensor packet).
- The controller shifts its air-velocity filters by `-R(q̂)ᵀ Δŵ` and logs a `wind-estimate-reset` event, so no filtered transient from the old estimate to the new one reaches the guidance.
- Setpoints computed from `ŵ` (crab heading, along-track speed target) stay rate-limited; no gains changed.
- `control.windResetHandling = false` restores the old behaviour, for A/B comparisons only.

Without privileged wind knowledge, the front transition costs more in a crosswind. D-G7 accepts this as a result; the estimator mode is a sensitivity row of the campaign.

Tests: `tests/sensors-estimation.test.js`, `tests/control-navigation.test.js`, `tests/integration.test.js`, `tests/control-cruise.test.js` (pitot response), `tests/control-estimator-stall.test.js` (reset handling).

## 3. INDI inner loop

Incremental nonlinear dynamic inversion (Smeur et al.) asks only for the **change** from the current actuator state, so unmodelled aerodynamics, CG offset and wind load are absorbed by the measurement.

```
ω_sp  = attitude law (quaternion error, yaw de-weighted)
α_des = K_rate (ω_sp - ω)
ΔM    = I (α_des - ω̇_f) + M_acc,f + M_asm,f
ΔF    = m f_des - F_ext,f - F_act(u_f)
```

- `ω̇_f` is the difference of the filtered gyro.
- `u_f` is filtered rotor thrust (estimated from RPM through the rotor model at measured air data; there are no load cells) and filtered servo position.
- `F_ext = m f_sf,f - Σ T_f a` is the estimated external (aero and gear) force.
- **Spin-up compensation ("G2").** Changing rotor speed produces a reaction torque `J dΩ/dt` that dominates fast yaw response. The code computes `M_acc = Σ -s J dΩ_f/dt a` from filtered RPM and adds it to `ΔM`, so only the quasi-steady effectiveness is inverted. This is a measurement-side correction, not the extra `G2` columns of the original paper.
- **Moving-assembly compensation.** A tilting nacelle or wing carries its own angular momentum `h_rel` (PHYSICS.md §2). Its rate of change reacts on the airframe while the servo moves. The controller computes `M_asm = -ḣ_rel,f` from the filtered servo positions and rates, using its nominal assembly data and a backward difference, and adds it to `ΔM` alongside `M_acc`.

### Filters

All INDI feedback signals use the same second-order Butterworth so they stay synchronised.

| Signal | Cutoff | Parameter |
|---|---|---|
| Gyro, accelerometer, rotor thrust, servo, rotor speed | 10 Hz | `indiCutoffHz` |
| External-force estimate (accelerometer and thrust pair) | 3 Hz | `indiForceCutoffHz` |
| Air data | first order, 0.1 s | `airTau` |
| Along-track acceleration for TECS | first order, 0.4 s | `tecsVdotTau` |
| Wind feed-forward | first order, 0.3 s | `windFFTau` |

### Attitude and rate law (`attitude.js`)

- Reduced-attitude (thrust axis first) quaternion control; yaw weight 0.4 in multicopter modes, 1 in fixed-wing.
- `ω_sp = K_att ⊙ 2 q_e,xyz`, limited by `rateMaxDeg`, plus a yaw-rate feed-forward about the world vertical.
- Default `fwAttBW` has zero yaw gain: in fixed-wing flight heading follows from the coordinated turn, `ψ̇ = g tanφ cosθ / V`.

On the ground (spin-up, lift-off, landed) INDI is off and a collective thrust with zero moments is allocated directly, so nothing winds up against the ground reaction.

## 4. Control effectiveness

`effectiveness.js` builds a 6 × m matrix every tick: rows `[Fx, Fy, Fz, L, M, N]` in body axes.

- **Rotor column** (per newton): `[a ; r × a - s k_Q a]`. For INDI increments `k_Q = ∂Q/∂T` at the current operating point (finite difference through the rotor model), bounded to 0.3–3 × the static ratio `C_Q0 R / C_T0`. The absolute allocation on the ground uses the secant `Q/T` instead.
- **Servo column** (control surfaces and allocatable tilts): central difference (±0.02 rad) of the same aero and rotor model the plant uses, at the current state. It therefore includes airspeed, slipstream and hub height.
- For pure control surfaces the force along the airflow (deflection drag) is removed, to stop the allocator using them as air brakes.

## 5. WLS allocation

Härkegård's active-set method:

```
minimise  ||W_u (u - u_d)||² + γ ||W_v (B u - v)||²     with  u_min ≤ u ≤ u_max ,  γ = 1e4
```

Rows are normalised by `W = mg` (forces) and `W·L_ref` (moments, `L_ref = max(0.3, b/4)`); columns by each rotor's nominal maximum thrust or servo range. At most 60 iterations.

**Virtual-control weights `W_v` `[Fx, Fy, Fz, L, M, N]`**

| Situation | `W_v` |
|---|---|
| Multicopter | `[0, 0, 10, 100, 100, 5]` |
| Tailsitter multicopter / transition | `[10, 0, 0, …]` / `[10, 0, 1, …]`, roll and yaw weights blended with pitch attitude |
| Front and back transition | `[6, 0, 10, 100, 100, 5]` |
| Fixed-wing | `[3, 0, 0, 100, 100, 20]` |
| Ground (absolute allocation) | `[10, 1, 10, 100, 100, 10]` |

Priority when saturated is therefore roll/pitch, then thrust, then yaw (in hover).

**Actuator weights and bounds**

| Actuator | `W_u` | Preference `u_d` | Bounds (increments) |
|---|---|---|---|
| Rotor | 1 | no change | `[-T_f, T_max - T_f]` |
| Control surface | 0.5 | neutral | position limits, and `rate × 0.15 s` |
| Allocatable tilt | 2 | schedule angle | as above, plus ±`tiltAuthDeg` (35°) about the schedule |

- `T_max` is full-throttle thrust at the current inflow and sagged bus voltage.
- Lift rotors being retired and the pusher are scaled by an availability factor.
- A thrust command becomes a speed command through the rotor model; an available rotor is held at least at 1 % of the smallest rotor's nominal maximum thrust, to avoid a stop/start limit cycle.

Tests: `tests/allocator.test.js` (matches brute-force and projected-gradient references, KKT optimality, priorities, rank deficiency, speed).

### 5.1 Airplane mode: surfaces first (`control.fwDiffThrust`)

In airplane mode the allocator flies on the control surfaces. The rotors provide symmetric thrust under TECS: the two rotors of a mirror pair always move together, and a centre-line rotor is its own group. Differential thrust is a second-priority effector (`_allocateFw`). The normalised INDI problem of §5 is solved in two stages.

**Stage 1:** control surfaces plus the symmetric collective of every running rotor group. The collective carries the TECS thrust and the surfaces carry the moments. While lift rotors are still ramping out after fixed-wing entry, every available rotor stays an individual stage-1 column.

**Stage 2:** only the moment that stage 1 leaves unmet goes to the differential thrust of the running pairs (and to the individual columns of non-running rotors). It does so only on axes where stage 2 is engaged, in two cases.
- **Structural engagement:** the surfaces' attainable moment `A` on the axis is below the requirement `R = I_aa · α_floor`.
  - `A` comes from the model's own surface forces at the current dynamic pressure, with the other two moment axes held (`effectiveness.surfaceAuthority`), and is refreshed every 0.1 s.
  - `α_floor` is the common airplane-mode loop floor (`FW_POLICY.floor`): a 5° attitude error at `fwRateBW·fwAttBW` for roll and pitch (3.14 rad/s² with the defaults), and a 10°/s yaw-rate error at `fwRateBW_z` for yaw (0.87 rad/s²).
  - The weight is 1 at `A ≤ 1.0 R` and 0 at `A ≥ 1.5 R`, the authority screen's "insufficient" and "limited" bands. It is scaled by how far the stage-2 effectors exceed the surfaces on that axis, `(A2 - A)/R`.
  - Rudderless yaw (tailsitter, tilt-wing) follows from this test, not from the preset id.
- **Residual engagement:** stage 1 leaves more than 5 % of `R` unmet, for example surfaces saturated or rate-limited after a motor failure, at low dynamic pressure or in large gusts. The weight rises linearly to 1 at 15 % and decays with a 0.5 s memory.

Stage 2 is one solve. The stage-1 surface solution may move as anchored correction columns, and the forces and non-engaged axes are held at their stage-1 values. Moments that stage 2 makes on other axes, such as the reaction-torque roll of a yaw differential, are absorbed by the surfaces, and the weighted residual is never larger than with surfaces alone.

An existing differential is released toward symmetric thrust with `τ = 0.5 s`. The hand-over from airplane mode to the back transition fades in over 1 s.

| `control.fwDiffThrust` | Behaviour |
|---|---|
| `'auto'` (default in every preset) | as above |
| `'off'` | surfaces only (PX4 `VT_FW_DIFTHR_EN = 0`) |
| `'yaw'` | differential thrust on yaw only, always engaged as second priority |
| `'on'` | legacy single weighted allocation over rotors and surfaces |
| `{roll, pitch, yaw}` | per axis `'auto'`, `'off'` or `'always'` |

Cruise trim (`analysis/trim.js`), the authority screen's cruise margins and the cruise motor-out check use the same policy. Motor-out trim lets bank and sideslip vary (±10°, ±15°).

Tests: `tests/fw-surfaces.test.js`, `tests/control-cruise.test.js`. `scripts/fw-control-check.js` reports surface versus differential-thrust moment shares per axis.

### 5.2 What the 3-D view shows

- Every control surface (ailerons, elevator, rudder, ruddervators, elevons, flaperons) is a hinged joint in the 3-D mesh. It is driven by the true servo state × the surface gain, with the same index and sign the physics uses.
- The "Surf ×3" toggle (`surfx`) exaggerates only the drawn deflection, for visibility; the view labels it.
- The HUD always shows true degrees. Its "Control surfaces" block lists each surface's deflection and the airplane-mode policy state: stage-2 engagement per axis and differential thrust.
- **Manual airplane mode** (PX4 FW altitude-mode semantics): throttle and pitch stick command climb rate (3 m/s at full stick), roll stick commands bank, and yaw stick commands a yaw rate of 10°/s on top of turn coordination.

## 6. Modes and outer loops

```mermaid
stateDiagram-v2
  ground --> spinup: takeoff
  spinup --> takeoff: 1 s
  takeoff --> hover: at altitude
  hover --> front: request + stability gate
  front --> fw: criteria met
  fw --> back: request or abort
  front --> back: abort
  back --> hover: slow and tilted back, or timeout
  hover --> land: land
  land --> landed: touchdown
  front --> hover: attitude quad-chute
  fw --> hover: attitude quad-chute
  back --> hover: attitude quad-chute
```

### 6.1 Multicopter (`mc.js`)

- Position: P with a square-root braking law (`a_brake` = half the acceleration limit).
- Velocity: PI to acceleration, with vertical priority, tilt limit and anti-windup.
- The desired specific force `a_sp - g`, plus wind feed-forward, sets the thrust direction and hence the attitude setpoint.
- **Take-off:** collective thrust ramps at 0.8 W/s to 1.25 W (W = nominal weight), then at 0.4 W/s up to the larger of 1.25 W and 95 % of available thrust, until lift-off is detected; then it climbs. Lift-off is detected from measured signals: nav height above the arming origin more than 0.3 m, or more than 5 cm while climbing faster than 0.3 m/s.
- **Landing:** `landDescent` 1.0 m/s for every design, and `landFinalDescent` 0.6 m/s below 4 m. The position setpoint is dragged to within 2 m of the vehicle, and the final descent waits (at most 10 s) while ground speed exceeds 0.8 m/s.
- **Land detector (audit F24),** after the PX4 multicopter land detector. It uses only nav velocity, gyro and the thrust estimated from ESC RPM; parameters are in `control.landDetect`.
  - **Ground contact:** descent commanded, `|v̂z| < 0.25 m/s` and `|v̂h| < 1.5 m/s` for 0.35 s.
  - **Maybe landed:** additionally, total rotor thrust below 0.475 W and `|ω| < 20 °/s` for 0.25 s.
  - **Landed:** maybe-landed held for a further 0.3 s.
  - Any vertical or horizontal movement resets the stages (bounce, slide).
- **Ground-contact stage** (as in PX4's position controller): an upright attitude setpoint, a 0.25 W thrust command (the rotors unload onto the gear down to the idle floor) and the velocity integrator reset. A false contact in the air ends itself, because the vehicle sinks and the contact stage resets. The true gear contact is only logged (`truthGearTouching`, `summary.landDetection`).
- **Manual:** sticks command velocity in the heading frame and yaw rate (60 °/s).

### 6.2 Fixed-wing (`fw.js`)

**TECS** (total energy, after PX4):

- thrust controls total energy rate `g ḣ + V V̇` (PI plus a drag integrator);
- pitch controls the balance `g ḣ - V V̇` (PI);
- defaults: height and speed time constants 5 s, climb 3 m/s, sink 2 m/s, P = I = 0.5;
- thrust is limited to what the running rotors can deliver at the current airspeed;
- airspeed rate is the filtered accelerometer, bias-corrected by a complementary filter on the pitot (`tecsSpdOmega` 0.5 rad/s).

**Lateral:** L1 guidance (period 15 s, damping 0.75) for lines, loiters and courses; `φ = atan(a/g)` limited to `rollMaxDeg` (30°).

## 7. Transitions

### 7.1 Front-transition stability gate

A request waits in hover until all of the following hold for 0.5 s: attitude error < 5°, body rate < 15 °/s, horizontal speed < 1.5 m/s, vertical speed < 0.5 m/s. After 10 s it starts anyway (`front-gate-timeout` event).

### 7.2 Front transition

The aircraft follows a straight track at hold altitude. The airspeed target is `vTrans + 4 m/s`, ramped at `accelFront`.

| Type | Sequence | Fixed-wing when |
|---|---|---|
| Tilt-rotor | **P1:** tilt to `tiltP1`, then follow the schedule `χ(V)` at up to `tiltRate`. **P2:** tilt to cruise over `p2Dur`, lift rotors ramp out over `liftRampDown` | tilt complete (P2 starts at `V ≥ vTrans` and `t ≥ minTime`) |
| Quadplane | pusher accelerates, lift rotors hold altitude | `V ≥ vTrans`, `t ≥ minTime` |
| Tilt-wing | as tilt-rotor, leading the schedule by 3 m/s while there is rotor margin and no sink | tilt complete |
| Tailsitter | pitch solved from a wing-lift model each step (section 10) | on the wing-borne solution, `V ≥ vTrans`, `t ≥ minTime`, pitch within 8° of solution |

`χ` is the fraction of hover-to-cruise tilt. Fuselage pitch moves to `pitchFront` at 6 °/s.

**Abort** (to back transition): `frontTimeout`, altitude loss above `altLossAbort` (15 m), or altitude below the lower of `minAltitude` and the entry altitude minus 1 m.

### 7.3 Back transition

- Lift rotors return in about 0.3 s; the pusher's availability ramps to zero over 0.5 s.
- Tilt-rotors tilt back over `btTiltDur`. The tilt-wing instead follows the airspeed schedule down at up to `btTiltRate` if set, otherwise `tiltRate`; its `btTiltDur` does not apply here.
- Velocity setpoint ramps down at `decelBack`, never more than 3 m/s below actual speed.
- Non-tailsitters: an integrator pitches up (to `pitchBackMax`, 17°) when more deceleration is needed, subject to the balloon guard and angle-of-attack ceiling.
- **Hover when:** tilt `χ ≤ 0.02` and ground speed `< vHover` (tailsitter: near nose-up and slow), or after `backTimeout`.

### 7.4 Partial-conversion cruise (opt-in)

`control.cruiseTiltDeg > 0` holds the tilts that many degrees short of airplane mode (tilt-rotor and tilt-wing only), so the rotors carry part of the weight. It is **off in every preset** (default 0) and is not scored. It is in the parameter editor as an advanced option for the tilt designs (`control.cruiseTiltDeg`, 0–75°). After fixed-wing entry the tilt slews to the target at `cruiseTiltRateDeg` (10 °/s). The trade study's flown check uses it for the osprey at `cruiseTiltDeg` 55° (tilt servo at 35°; the rotors carry about 20 % of the weight): mean cruise power 296 → 226 W (trim 296 → 225 W) and flown reference-mission energy 247.7 → 195.2 Wh ([trade-study/results.md](trade-study/results.md), "Conversion-cruise variant"). Because the plant moves each nacelle's drag body with its tilt (audit F05), the trims already include the tilted-nacelle drag; the "nacelle drag rotated" columns there equal the plain ones.

## 8. Wind handling

| Feature | Behaviour |
|---|---|
| Wind feed-forward (hover) | The estimated external force, perpendicular to the current thrust axis, is subtracted from the desired specific force, so steady drag is cancelled directly. Off in ground contact. |
| Lean limit | `tiltMaxDeg` 30° (osprey 20°); `tiltMaxWindDeg` 50° on the tailsitter. On the tilt-wing the wing tilt adds up to 45° forward / 10° aft of thrust lean along the heading, with the fuselage still within `tiltMaxDeg` (section 10). |
| Weathervane | After a back transition, a quad-chute or for landing: yaw into the wind (inferred from measured drag) at up to 20 °/s. The tailsitter turns its wing edge-on instead. |
| Crab (front transition) | Non-tailsitters point the nose along the air-relative velocity of the track (slewed at 20 °/s). Bank is used only for track corrections, limited to ±20°. |
| Fixed-wing | L1 steers ground track, so crab arises naturally |
| Into-wind transition | Optional mission setting `transitionHeading: 'into-wind'` (default `'track'`) |

## 9. Protections

### 9.1 Synthetic angle of attack

```
α_est = max( α_nav ,  α_CL + LP_3s(α_nav - α_CL) )
```

`α_CL` is the wing angle of attack that reproduces the measured normal force. It senses vertical gusts that the navigation estimate misses; the low-pass removes its offset. It relies on the controller's nominal wing model.

### 9.2 Back-transition and fixed-wing

| Protection | What it does |
|---|---|
| Angle-of-attack ceiling | while `V ≥ V_s`, limits pitch so the wing stays below `α_stall - 3°` (minus the turbulence margin). `α_stall` is the plant's flap-dependent stall angle at the measured flap, flaperon and aileron positions of the current tick (`aero.flapStallAlpha`, minus incidence, minimum over the lift-carrying strips; decision D-G17, no gain changes). A trailing-edge-down flap therefore lowers the ceiling, by about 2.7° for a plain flap with `E = 0.25` at 20°. The clean value is kept as `alphaLimClean`. |
| Turbulence margin | `min(2 σ_w / V, 5°)`, with `σ_w` estimated during cruise. Quadplane and tilt-rotors only. |
| Balloon guard | lowers the pitch ceiling (down to -6°) when wing lift plus idle rotors exceed what the altitude loop wants |
| Commit to rotors | the wing protections release after 0.3 s below `V_s`, or after sinking 1 m below hold altitude |
| TECS underspeed | airspeed floor `1.25 V_s + 1.5 σ_V`; blend to full thrust and speed-on-pitch from `1.2 V_s + σ_V`, complete at `1.05 V_s`. `V_s` scales with density and bank |
| Fixed-wing altitude quad-chute | more than 12 m below the setpoint, or sinking below `minAltitude`: back transition (`fw-abort`) |

### 9.3 Attitude / rate quad-chute

Active in front, fixed-wing and back. Triggers:

- pitch or bank **error** > 30° for 0.25 s, while not recovering;
- bank angle above `max(60°, rollMaxDeg + 30°)` for 0.25 s;
- body rate > 120 °/s for 0.1 s while the total attitude error is growing.

Action: multicopter mode at once, hover setpoint at the braking point, weathervane on. A commanded step that the aircraft is clearing does not count. Disable with `transition.qcAttitude: false`. These catch the departure itself; the altitude abort only reacts to its consequence.

The event names show the trigger: `front-transition-abort`, `fw-abort` or `back-transition-abort`, with reason `pitch-error`, `roll-error`, `roll` or `rate`. Two other aborts use the same event names: `front-transition-abort` with reason `timeout` or `altitude` (§7.2), and `fw-abort` with reason `altitude-error` or `min-altitude` (§9.2). A back transition that runs past `backTimeout` simply hands over to hover, with no abort event. The mission matrix counts any abort event as a failed `transitions` check (§14.4).

A quad-chute is not a guaranteed save. In the osprey tail-wind case (`wind180`) it fires during the front transition on all four seeds of the seed sweep, and in three of them (seeds 0, 9 and 13) the aircraft still hits the ground ([validation/robustness-seeds.md](validation/robustness-seeds.md)).

Tests: `tests/control-quadchute.test.js`, `tests/control-turbulence.test.js`.

## 10. Configuration specifics

**Tailsitter**

- Each step it solves for pitch `θ` and thrust `T` such that `T x̂_b(θ) + wing lift + wing drag = m(a_des - g)`, using the wing polar including post-stall. It takes the lowest feasible thrust and rate-limits `θ`.
- Back transition: angle of attack is capped above `1.05 V_s` so it slows on the wing before pitching up; the cap releases after 1 m of sink.
- Heading is the "belly" direction, and the roll/yaw weights swap with pitch attitude.

**Tilt-wing**

- In hover, the slow part of the forward thrust lean is carried by the wing tilt (-10° to +45°, `wingTiltTau` 1 s), so the fuselage stays near level in a head wind. The wing is not an allocator column.
- Back transition: the tilt follows `χ(V)`; tilt toward hover is held where the unpowered wing would stall, until committed to rotors. The stall reference is flap-aware (§9.2, D-G17). Before D-G17 the reference used the clean `α_stall`, so the α protections could hold flapped strips past their stall in the back transition.
- Front transition: the schedule lead is withdrawn when rotors saturate or the aircraft sinks.
- The tiltwing-tandem still fails most of the matrix with the audit fixes (§13). This is a result, not something to tune away.

**Tilt-rotor**

- If the allocated tilt is pinned at the hover-side edge of its band, the P1 schedule is held (`tiltTrimHold`); this is for forward-CG osprey-type pitch trim.

## 11. Parameters

Defaults are in `control/vtol.js` (`DEFAULT_CONTROL`, `DEFAULT_TRANSITION`). Each preset (`vehicle/presets.js`) overrides them, and the preset value is what flies.

### 11.1 Control

| Parameter (`control.*`) | `DEFAULT_CONTROL` | tilt-2p2 | Meaning |
|---|---|---|---|
| `mcRateBW` (rad/s) | 12, 12, 6 | same | hover rate bandwidth x, y, z |
| `mcAttBW` (1/s) | 5, 5, 2.5 | same | hover attitude gain |
| `fwRateBW` / `fwAttBW` | 9, 9, 5 / 4, 4, 0 | same | fixed-wing |
| `rateMaxDeg` | 200, 200, 90 | same | rate limits |
| `posKp` [h, v] | 0.9, 1.2 | same | |
| `velKp` / `velKi` [h, v] | 1.8, 3.0 / 0.4, 0.8 | same | |
| `velMaxH` / `velUp` / `velDown` (m/s) | 6 / 2.5 / 1.5 | same | |
| `accMaxH` / `accMaxV` (m/s²) | 3.5 / 4 | same | |
| `tiltMaxDeg` | 30 | same | hover lean limit |
| `indiCutoffHz` / `indiForceCutoffHz` | 10 / 3 | same | |
| `tiltAuthDeg` | 35 | same | tilt band about schedule |
| `cruiseSpeed` (m/s) | 18 | 17 | |
| `rollMaxDeg`, `pitchMinDeg`, `pitchMaxDeg` | 30, -15, 20 | same | |
| `yawWeight` | 0.4 | same | |

Per-preset differences:

| Preset | `mcRateBW` | `mcAttBW` | Other |
|---|---|---|---|
| osprey | 9, 6, 3.5 | 3.5, 2.5, 1.5 | `rateMaxDeg` 150, 90, 60; `tiltMaxDeg` 20 |
| quadplane | 12, 12, 4 | 5, 5, 2 | |
| tilt-tri | 12, 12, 7 | 5, 5, 3 | |
| tailsitter-quad | 10, 12, 8 | 4, 5, 3 | `fwRateBW` 9, 9, 4; `cruiseSpeed` 18; `tiltMaxWindDeg` 50 |
| tiltwing-tandem | 10, 9, 5 | 4, 3.5, 2 | |
| tilt-quad | 12, 12, 7 | 5, 5, 3 | |

### 11.2 Transition (preset values)

| Preset | `vTrans` m/s | `tiltP1` | `tiltRate` 1/s | `p2Dur` s | `accelFront` m/s² | `decelBack` m/s² | `btTiltDur` s |
|---|---:|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | 14.5 | 0.45 | 0.30 | 1.0 | 2.0 | 2.0 | 1.8 |
| osprey | 15 | 0.40 | 0.20 | 1.5 | 1.5 | 1.5 | 2.5 |
| quadplane | 14.5 | n/a | n/a | n/a | 2.5 | 2.0 | n/a |
| tilt-tri | 14.5 | 0.45 | 0.30 | 1.0 | 2.0 | 2.0 | 1.8 |
| tailsitter-quad | 16.5 | n/a | n/a | n/a | 3.0 | 2.0 | n/a |
| tiltwing-tandem | 15.5 | 0.10 | 0.17 | 1.5 | 1.5 | 1.5 | 3.0 |
| tilt-quad | 15 | 0.45 | 0.30 | 1.0 | 2.0 | 2.0 | 1.8 |

`tiltRate` is a fraction of tilt travel per second, not rad/s. Other preset values: `minTime` 3 s, `frontTimeout` and `backTimeout` 20 s, `vHover` 4 m/s, `pitchBackMax` 17°, `decelI` 0.15, `altLossAbort` 15 m, `minAltitude` 8 m, tailsitter pitch rates 40 °/s (front) and 30 °/s (back), `pitchFront` 0° (quadplane 2°), `liftRampDown` 1.5 s (tailsitter-quad and tilt-quad 1.0 s).

The presets build their transition block with the `transition()` helper in `src/vehicle/presets.js`, whose base values differ from `DEFAULT_TRANSITION` in `src/control/vtol.js` (for example `minTime` 3 s against 2 s, `frontTimeout` 20 s against 25 s, `pitchFront` 0° against 2°). A vehicle built without a preset transition block gets the `vtol.js` defaults.

`tiltSchedule` is a list of `[airspeed, χ]` points. If absent it is built from `vBlend`, `vTrans` and `tiltP1`; only the tilt-wing preset gives its own. `vBlend` therefore has no effect on the quadplane, the tailsitter or the tilt-wing. The tilt-wing's `btTiltDur` (3.0 s) only sets how fast χ returns to hover in multicopter mode; see section 7.3.

The tilt servos' travel is limited to each rotor's strike-free range (PHYSICS.md §7): tilt-2p2 -15°, tilt-tri -12°, tilt-quad -14° front / -9° rear on the hover side (the osprey's nacelles also stop at -15°). The tilt-tri also has a rear yaw-tilt servo (roll hinge, ±25°). These tilts are allocator columns (`allocate: true`). The tilt-wing's wing tilt is not: it runs from -5° to 100° (90° in hover, 0° in cruise) and follows the schedule and the hover lean logic of §10.

### 11.3 Policy and A/B switches (audit fixes)

| Parameter | Default | Meaning |
|---|---|---|
| `control.fwDiffThrust` | `'auto'` | airplane-mode effector policy (§5.1) |
| `control.windResetHandling` | `true` | shift the air-velocity filters on a wind-estimate reset (D-G7); `false` = old behaviour |
| `control.landDetect` | `{vzMax 0.25, vhMax 1.5, rotMaxDeg 20, thrLow 0.3, thrMin 0.25, tContact 0.35, tMaybe 0.25, tLanded 0.3, liftoffVz 0.3}` | land detector (§6.1) |
| `control.landDetector` | measured | `'truth-contact'` = the former true gear-contact flag (A/B only) |
| `control.groundContactCut` | `true` | ground-contact stage (§6.1); `false` keeps descent-rate control through contact (A/B only) |
| `control.windInvalidPitot` | `true` | use the pitot while the wind estimate is invalid; `false` = naive `ŵ = 0` (A/B only) |
| sensors `windEstimator` | `'airspeed'` | measured-signal wind estimate; `'truth-lag'` = the former 5 s lag of the true wind (A/B only) |
| sensors `windEstTau`, `windFuseMinFrac`, `windFuseAlphaMaxDeg` | 5 s, 0.9, 15° | wind-estimate smoothing and fusion gates (§2) |

The A/B switches exist to measure what an audit change cost or gained. They are not tuning knobs, and the campaign does not use them except as declared sensitivity rows.

## 12. Tuning

### Tools

```bash
node scripts/run-mission.js tilt-2p2 transition-test --wind 6.5 --winddir 180 --trace   # wind from 180°
node scripts/run-mission.js tilt-2p2 hover-gust --wind 6.5
node scripts/run-mission.js tilt-2p2@wingtip-tilt transition-test                      # a motor-placement variant (§15)
node scripts/validate.js tilt-2p2 --no-write --workers 2
node scripts/validate.js tilt-2p2 --seeds 0,5,9,13 --cases wind0,wind90,wind180 --no-write --workers 2
node scripts/fw-control-check.js tilt-2p2 --scenarios cruise,motorout                  # airplane-mode effector shares
node scripts/authority.js --designs tilt-2p2 --no-write                               # control-authority screen
npm test
```

Notes on `scripts/run-mission.js` (it has no `--help`; the options are in its header comment):
- Arguments: `[presetId|all] [missionType]` (defaults `tilt-2p2`, `transition-test`). Options: `--wind` (m/s), `--winddir` (direction the wind comes **from**, degrees; default **90**, a crosswind on the default northbound track), `--temp` (°C), `--cruise` (m/s), `--cruiseTime` (s, default 30), `--maxTime` (s, default 300), `--sensors` (`realistic`, `ideal` or `degraded`), `--gust` (m/s), `--csv <file>`, `--trace`.
- It always passes `--maxTime` (300 s by default) to `runMission`, which overrides `runMission`'s own limit (400 s, or a plan-based estimate for the long plan missions of §14). A `delivery` or `inspection` run is therefore cut off unless you raise `--maxTime`; check `finished=` in the output.
- It always passes `--cruiseTime` (30 s by default) as well, so `endurance-sample` flies 30 s of cruise, not its 600 s default, unless you set `--cruiseTime`.
- It prints energy, touchdown and phase data but not the run's result status (§14). Use `scripts/validate.js` for a classified run.
- Placement ids (`tilt-2p2@<id>`) work; the header line prints the base preset's name.

Notes on the two check scripts:
- `scripts/fw-control-check.js [ids|main|all]` takes `--policy`, `--scenarios`, `--seed`, `--workers`, `--sensors realistic|ideal`, `--compare POLICY`, `--json FILE`, `--out DIR` and `--quiet`. It has **no `--help`**: unknown flags are ignored, and with no design id the script flies all seven presets (several minutes). `--out docs/verification` rewrites the generated part of [verification/cruise-control.md](verification/cruise-control.md). Placement ids work (a 2026-12-26 check of `tilt-2p2@collective-shaft` cruise ran normally).
- `scripts/authority.js` takes `--designs all|main|id,id`, `--dv`, `--no-td`, `--no-rate`, `--out DIR`, `--no-write`, `--json FILE`, and `--help` prints its header. Without `--no-write` it rewrites [verification/control-authority.md](verification/control-authority.md) and its JSON.

Most parameters are also editable in the browser UI. For scripted overrides, `runCase(preset, case, sensors, seed, { control, transition })` in `scripts/validate.js` applies them on top of a preset.

### Order of work

1. Fix the vehicle first: hover thrust-to-weight, CG position and actuator rates limit what any gain can do.
2. Hover rate loop, then attitude (the presets use `mcAttBW` = 0.38–0.5 × `mcRateBW`, mostly about 0.4), then velocity and position. If rotor or servo ripple appears, lower `mcRateBW` or `indiCutoffHz`.
3. Cruise: speed and bank limits, then TECS / L1 (`control.tecs`, `control.lateral` objects).
4. Front transition: stall speed sets `vTrans` (about 1.2–1.3 × `V_s`); then `tiltRate` and `accelFront`.
5. Back transition: `transition.decelBack` and `transition.btTiltDur` (tilt-wing: `btTiltRate` / `tiltRate`); check altitude loss, balloon and stall load.
6. Re-run all cases **and several seeds**. A single seed can pass by luck.

| Symptom | Look at |
|---|---|
| Hover oscillation, servo or RPM ripple | `mcRateBW`, `indiCutoffHz`, sensor profile `ideal` to isolate noise |
| Drift or lean saturation in wind | `tiltMaxDeg`, `accMaxH`, weathervane |
| Front-transition abort | `vTrans`, `tiltRate`, rotor saturation in the trace |
| Altitude loss or stall in back transition | `transition.decelBack`, `btTiltDur` (tilt-wing: `btTiltRate`), `turbAlphaK` (quadplane and tilt-rotors only) |
| Balloon in back transition | `control.balloonTau`, `transition.pitchBackMax` |

Do not tune quad-chute thresholds or pass criteria to make a failing case pass.

## 13. Tests, results and limits

**Tests** (`tests/*.test.js`; `npm test` runs them all, 734 tests in 66 files on `4fc7756`, see [VALIDATION.md §1](VALIDATION.md#1-test-suite)):

| Area | Files |
|---|---|
| Controller building blocks | `attitude`, `mc`, `fw`, `allocator` (WLS against brute-force references), `fw-surfaces` (airplane-mode surfaces-first policy, §5.1) |
| Closed loop | `integration` (full missions; includes the golden check that tilt-2p2 `gust` reproduces `validation/mission-matrix.json` exactly), `control-cruise`, `control-navigation`, `control-quadchute`, `control-turbulence`, `control-estimator-stall` |
| Sensors and wind estimate | `sensors-estimation` |
| Run outcome | `result-status`, `scoring-vrs` (§14) |
| Simulator features | `sim-missions` (plan missions flown to completion), `sim-start-state` (G6 noise order, G13 start charge and pack temperature), `sim-faults` (rotor faults, `degraded` sensors) |
| Authority screen | `authority` (audit F16) |
| Placement variants and swirl | `builder-placement` (every preset builds exactly as before the placement code), `swirl-transition`, `swirl-fold` (§15) |

The closed-loop matrix (`validation/mission-matrix.md`, `validation/robustness-seeds.md`) defines the pass criteria. The criteria, the statuses and every gate are in [VALIDATION.md §2.3–§2.4](VALIDATION.md#23-mission-criteria-limits-in-validatejs-unchanged); §14 below summarises them.

**Result status (since the audit, PHYSICS.md §12).** Every run now gets one status: NUMERIC, SOLVER, DOMAIN, FAIL, LIMIT or PASS.
- A run that meets every mission criterion but breaks an operational limit is LIMIT, not a pass. Operational limits are battery current, voltage and temperature, brownout, tilt-servo overload and prop strike; the structural load-factor check counts the same way.
- DOMAIN-only runs are counted both ways (D-G1).
- The vortex-ring gate uses the descent ratio averaged over 20 rotor revolutions (D-G1b).

**Freshness.** The matrix files carry their provenance; `node scripts/validate.js --check` reports when they are stale. On `4fc7756` it prints `STALE` (exit code 3) for both files. This is expected: the motor-placement study changed files that `validate.js` imports, but every change is off or neutral for the seven presets. The study re-flew the presets (calm, `wind90`, `gust`, seed 0) bit-identical to `mission-matrix.json` (7,006 values), and a 2026-12-25 spot check matched 1,234 values. Details: [VALIDATION.md, "Freshness at `4fc7756`"](VALIDATION.md#freshness-at-4fc7756). Regenerate both files the next time control or physics code changes.

The two verification pages are in the same position: their recorded code hash no longer matches, but a re-run on `4fc7756` (2026-12-26, written to a scratch folder) reproduced them. The full authority screen (`scripts/authority.js --designs all --no-write --json …`) matched `control-authority.json` in all 16,306 numeric values. The airplane-mode check (cruise and motor-out windows of all seven presets) matched `cruise-control.json` in all 1,047 compared values; its turn, climb, crosswind and `'on'`-policy rows were not re-run.

**Seed-0 matrix with the audit fixes** ([validation/mission-matrix.md](validation/mission-matrix.md), generated 2026-12-24):
- 64 of 105 runs PASS (strict) and 84 of 105 with the 20 DOMAIN-only runs counted as passes. 87 of 105 meet the mission criteria, and 4 broke an operational limit or the load-factor limit. Status counts: PASS 64, LIMIT 3, FAIL 18, DOMAIN 20.
- **tilt-2p2, quadplane, tilt-tri, tilt-quad:** the three wind cases and the 90° gust case are DOMAIN, from time-averaged vortex-ring exposure; the mission criteria pass. The -10 °C case is LIMIT (`batt-voltage-floor`) for tilt-2p2, quadplane and tilt-quad. (The tilt-wing's -10 °C run breaks the same limit; its FAIL tag hides it, which is the fourth limit violation.)
- **tailsitter-quad:** FAIL in head wind (back-transition balloon and stall) and crosswind (an airplane-mode quad-chute, `fw-abort` reason `rate`, so the back-transition checks have no value).
- **osprey:** DOMAIN-only in the head-wind, crosswind and both gust cases. FAIL downwind (a front-transition quad-chute followed by a crash), with forward CG (a front-transition quad-chute on pitch error, so there is no cruise or back transition to score) and with aft CG (touchdown at 17.2° tilt against the 15° limit).
- **tiltwing-tandem:** FAIL in every case except the two gust cases, all with back-transition stall.

**Seed sweep, seeds 0, 5, 9 and 13** ([validation/robustness-seeds.md](validation/robustness-seeds.md), generated 2026-12-24): 248 of 420 runs PASS (strict) and 334 of 420 with the 86 DOMAIN-only runs counted as passes. 344 of 420 meet the mission criteria, and 18 broke an operational limit or the load-factor limit. Status counts: PASS 248, LIMIT 10, FAIL 73, DOMAIN 89. The pattern per design is broadly the same as at seed 0:
- the osprey fails the tail-wind and both CG cases on all four seeds;
- the -10 °C LIMIT hits 3 of 4 seeds for tilt-2p2 and quadplane and all 4 for tilt-quad;
- the tailsitter also fails some seeds of `gust0`, `mismatch-mass` and `mismatch-cg-aft`, and passes the head wind on one seed;
- the tilt-wing passes only the two gust cases on every seed (and the head wind on one).

The files are authoritative; `scripts/validate.js` regenerates them ([VALIDATION.md](VALIDATION.md) §7). [VALIDATION.md](VALIDATION.md) §3 explains every remaining failure. [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) gives the scored comparison of the three main designs, and [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md) the flown results of the placement variants.

**Airplane-mode control check** ([verification/cruise-control.md](verification/cruise-control.md), `scripts/fw-control-check.js`): with the default `'auto'` policy, the five designs with a rudder make 91–100 % of their roll, pitch and yaw moments with the surfaces in cruise, turns, climbs and a turbulent crosswind, and never engage stage 2. The rudderless tailsitter and tilt-wing give yaw to differential thrust. After a cruise motor failure, tilt-2p2, tilt-tri and tilt-quad stay wing-borne on the rudder; the osprey, tailsitter and tilt-wing abort to hover and then hit the ground, because their cruise rotors are also lift rotors. The quadplane is not tested for motor-out there (its single centre-line pusher has no pair to unbalance).

**Control-authority screen** ([verification/control-authority.md](verification/control-authority.md), `scripts/authority.js`, audit F16): attainable roll, pitch and yaw moment at trim points from hover to cruise, as a fraction of a stated requirement (a stabilisation floor plus a gust). A fraction below 1 is "insufficient". It is static: it says where the actuators run short, not whether the closed loop survives. Main points: for most designs the worst point is in the transition corridor; tilt-2p2 is short in pitch at the end of the conversion (fraction 0.63) and in hover yaw only in the cold, low-charge case (0.98); the quadplane is short in hover yaw (0.61; its 0.10 roll entry at 14.5 m/s is a margin-solver failure, see the notes at the end of that page); the osprey is short in pitch at most transition points. The motor-placement study used the same screen (`designAuthority` in `src/analysis/authority.js`) for the hover authority of each variant.

**Before the audit fixes** (superseded, for reference only): 97 of 105 seed-0 runs and 391 of 420 four-seed runs passed. At that time there was no status gating, the wind estimate was a lagged copy of the true wind, and the battery current limit was not enforced.

Limits of this evidence:

- Passing is in simulation, against this plant model and these error models. There is no hardware-in-the-loop or flight data.
- Four turbulence seeds are a small sample.
- Turbulence is uniform over the airframe.
- Rotor and servo faults can be injected (PHYSICS.md §10, §14 below), but the matrix has no failure cases; the campaigns fly them separately.
- There is **no fault detection and no re-allocation**: the controller is never told about a fault and keeps its nominal model. What happens after a fault is what INDI, the WLS allocator and the quad-chute do with the sensor data.
- Several protections were developed against the failures this matrix found, so the matrix is not an independent test of them.
- The seven presets have hand-set gains (§11.1). The placement variants all fly the tilt-2p2 gains unchanged (no per-variant tuning, §15). A variant that fails might pass with tuning; the studies do not test that.
- **Missing controller functions:**
  - there is no sideslip or lateral-acceleration loop: after a motor failure, sideslip drifts to wherever the transient leaves it;
  - there is no wind estimate in hover;
  - the fixed-wing entry can pull up hard (up to about 2.4 g has been seen);
  - stage-2 differential thrust cannot raise the collective.
- The osprey forward-CG case departs in the front transition on all four seeds, both before and after the audit (the quad-chute aborts it). The aft-CG case touches down at 16–17° tilt on three of the four seeds, against a 15° limit (16–19° before the audit).

## 14. Missions, start state, faults and run outcome

### 14.1 Mission types (`src/sim/mission.js`)

`buildMission(type, missionOpts)` turns a mission type into a list of items; `MISSION_TYPES` lists the types with a one-line description each. An unknown type name silently builds `transition-test`, so check the spelling.

| Type | What it flies | Used by |
|---|---|---|
| `transition-test` (default) | take-off to 30 m, hover 4 s, front transition, cruise (default 40 s), back transition, hover 4 s, land | the mission matrix (cruise 30 s, 60 s in the calm and mismatch cases), most tests, browser app |
| `hover-gust` | take-off to 20 m, position hold (default 60 s; the matrix uses 40 s), land | the matrix `gust` and `gust0` cases, browser app |
| `circuit` | take-off, hover 3 s, transition, cruise out, loiter (default 80 m radius, 60 s), cruise back, back transition, land at the pad | browser app |
| `endurance-sample` | take-off, transition, long cruise (default 600 s), back transition, land | browser app (with time acceleration) |
| `delivery` | per leg: take-off, hover 3 s, transition, cruise to the stop, back transition, reposition, land there (default 3 legs × 3 km) | campaigns, browser app |
| `inspection` | take-off, then for each station: transition, cruise, back transition, hover on station (default 3 stations 2 km apart, 120 s each); cruise home, land | campaigns, browser app |
| `go-around` | take-off, transition, cruise (the approach), back transition, hover 2 s, then a rejected landing: re-transition, cruise 30 s, back transition, land | campaigns, browser app |
| `survey` | take-off, transition, loiter circle (default radius 120 m, 300 s), back transition, land | campaigns, browser app |
| `hover-endurance` | take-off, long position hold over the pad (default 300 s), land on the pad | campaigns, browser app |
| `manual` | no items (the `Simulator` handles this name; `buildMission` does not): nothing is flown automatically; the sticks or `Simulator.command()` fly the aircraft | `scripts/fw-control-check.js`; the browser app's Manual flight uses its own manual mode on top of `transition-test` |

The five types from `delivery` to `hover-endurance` are the **plan** types (`PLAN_MISSION_TYPES`), added for the design-comparison campaign. For them `runMission` sets its time limit to 1.5 × the plan's estimated time + 300 s (at least 400 s); for the others the limit is 400 s. A caller can override it with `opts.maxTime` (see the `run-mission.js` caveat in §12).

Item types: `takeoff`, `hover` (optional hold point), `front-transition` (`transitionHeading` `'track'` or `'into-wind'`), `cruise` (by duration or distance, or a leg `from` → `to` that ends where the back transition must start, `stopLead: 'auto'`), `loiter`, `back-transition`, `goto`, `land` (optional `landAt` for the touchdown-position metric) and `wait`. The header of `mission.js` defines every field. The sequencer only tracks progress; the controller's mode manager executes each item and reports when it is done.

### 14.2 Start state

- Every run starts **on the ground**, resting on its landing gear, motors stopped (the tailsitter stands nose-up). The heading is `missionOpts.heading` (default 0, north).
- `initialSoc` (0–1, default 1 = full) and `packTempC` (default: the ambient temperature) set the battery's starting charge and temperature (audit G13). The matrix `cold` case starts with a full pack soaked at -10 °C.
- Navigation position and height errors start at zero at arming; the take-off point is the origin of the mission frame (NED metres: x north, y east, z down).

### 14.3 Faults (`src/sim/faults.js`)

`runMission(model, { faults: [...] })` injects plant-only faults, each triggered at a time (`at: { t }`) or a set time into a flight phase (`at: { phase, after }`, phases `takeoff`, `hover`, `front`, `cruise`, `back`, `land`).
- Rotor faults: `'fail'` (motor or ESC stops driving; the rotor spins down or windmills) and `'degrade'` (the rotor makes only a fraction `thrustFrac` of its thrust and torque).
- Servo faults (audit F28, F22): `'servo-jam'`, `'servo-slow'` and `'servo-float'`.
- The controller is not told (§13, limits). It sees the fault only through RPM telemetry, servo position feedback, the IMU and the air data.

### 14.4 How a run is classified

`Simulator` gates every run on its own checks (`resultChecks`, thresholds `RESULT_LIMITS` in `src/sim/simulator.js`); `scripts/validate.js` adds the mission criteria (`LIMITS`). The run gets the first status that applies, in this order (`RESULT_STATUSES`):

| Tag | Status | Meaning in one line |
|---|---|---|
| NUMERIC | numerical-failure | the model produced a non-finite or impossible state; the run stops; not a valid prediction |
| SOLVER | solver-nonconvergence | an inner solve (bus power balance, rotor table) missed its tolerance under load; not a valid prediction |
| DOMAIN | invalid-model-domain | the rotor model was used outside its validated range (off the table, vortex ring averaged over 20 revolutions, windmill branch, tip Mach above 0.70) for more than 1 weight-second; a stopped, parked rotor on its own stopped-blade model does not count |
| FAIL | mission-fail | a mission criterion failed: not finished or crashed; touchdown sink rate or speed above 1.5 m/s, or tilt above 15°; load factor outside ±2.5 g; transition altitude loss or balloon of 3 m or more; any abort event; back-transition wing stall load above 0.25; cruise speed margin below 1.15 `V_s`; gust-hold error of 4 m or more; steady-state power, RPM or servo ripple (calm and mismatch cases) |
| LIMIT | operational-limit-violation | the hardware could not have done it (battery current, voltage or temperature, brownout, tilt-servo overload, prop strike) |
| PASS | pass | none of the above |

A **weight-second** is the thrust of the flagged rotors, as a fraction of the aircraft weight, integrated over time: 1 weight-second is the whole weight carried by an out-of-range rotor model for 1 s. Only the first status is the tag, so a FAIL or DOMAIN tag can hide a limit violation; `validate.js` then adds "+ LIMIT" to the tag, and every failed check is kept in the run's `reasons`.

Where each part lives:
- **Simulator level.** Every `runMission` summary carries `summary.resultStatus` from `resultChecks` and `resultStatus`. It applies only the crash/finished check and the NUMERIC, SOLVER, DOMAIN and LIMIT gates, and it says `ok` (not `pass`) when they all hold, because the mission criteria are not applied there.
- **Mission criteria.** `scripts/validate.js` `runCase(preset, case, sensors, seed)` flies one matrix case and grades it; `evaluateRun(summary, caseInfo, { gates })` grades any summary with the same criteria. `caseInfo` is a case name or `{ mission, steady, transitionChecks }`; `transitionChecks: true` applies the transition checks to the plan missions, using their worst front and back transition. `gates: 'mission'` gives the pre-audit verdict (mission criteria only), for A/B comparisons.
- **Scoring** (`scoreRun`, decision D-G1): a LIMIT or a load-factor failure is never a pass; a DOMAIN-only run (mission criteria pass, no limit broken) is reported both as a fail and as a pass (`domainRobustVerdict`); NUMERIC and SOLVER runs are "invalid" (no usable prediction), counted as fails in pass counts and reported separately.

`validate.js` prints the tags (and `ERROR` for a run that threw an exception). The full definitions are in [PHYSICS.md §12](PHYSICS.md#12-run-status-limits-and-scoring) and [VALIDATION.md §2.3–§2.4](VALIDATION.md#23-mission-criteria-limits-in-validatejs-unchanged); this section only summarises them. The pass criteria are also listed, with their reasons, in the header comment of `scripts/validate.js`.

## 15. Motor-placement variants and the swirl model

The motor-placement study ([MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md), plan [placement-study/PLAN.md](placement-study/PLAN.md)) flies ten rearrangements of the tilt-2p2 rotors and a reference. They are presets named `tilt-2p2@<id>`, built by `getPreset` from `src/vehicle/placements.js`:
- **Primary designs** (`PLACEMENT_IDS`): `ref`, `wingtip-tilt`, `wide-booms`, `long-front-arm`, `short-pods`, `underslung-lift`, `canted-lift`, `low-boom`, `swap-pusher`, `tailboom-bars`, `collective-shaft`.
- **Sensitivity designs** (`PLACEMENT_SENSITIVITY_IDS`), for example `ref-asbuilt` (the unclipped -20° front tilt limit) and `outer-wing-tilt`.

How the controller handles them:
- **Same controller, same gains** (PLAN §3.2 rule F5, "no per-variant tuning"). Gains, allocation weights, limits, quad-chute thresholds and mission logic are identical. As for every preset, the controller's internal model is the variant's own built model. The gains are bandwidths, and INDI multiplies the wanted angular acceleration by each variant's own inertia, so the loop shape carries over.
- **Control surfaces:** every variant keeps the tilt-2p2 ailerons, elevator and rudder, and flies airplane mode surfaces-first (§5.1). `swap-pusher` and `tailboom-bars` have one central fin on a tail boom instead of twin fins.
- **Tilt range:** every variant flies only the strike-free part of its tilt-servo travel (rule F7; for example -15° for `ref`, -14° for `short-pods`, -10° for `swap-pusher`, and a wider -28° for `low-boom`, whose booms sit lower). This is a servo-limit setting, so the allocator simply sees a narrower or wider tilt band.
- **`collective-shaft`:** one servo drives both front pods through a cross-shaft (`tilt.shared` in the builder), so the allocator gets one tilt column and has no differential tilt. Canted rotors (rear 15°, front 6°) replace the hover yaw that differential tilt gave.
- **Hover authority** of each variant (yaw, roll, collective) is reported in MOTOR_PLACEMENT_STUDY.md §2 and §7, from the same screen as [verification/control-authority.md](verification/control-authority.md).

**Slipstream swirl (extension E10).** `aero.slipstreamSwirl` (default off; a model-form sensitivity only) adds the rotating part of a propeller slipstream to the surfaces behind it. It exists **only in the plant**: in `src/physics/model.js` only the plant's rotor states carry the torque that the swirl needs, and the controller's states never do. The controller's effectiveness matrix (§4) and its surface-authority estimate (§5.1) therefore never include swirl, even when it is switched on. The study found a defect in the first version: the swirl was divided by the axial inflow through the disc, which goes to nearly zero for an edgewise lift rotor in the back transition. The swirl diverged, and only 8 of the 32 flown swirl-on runs passed. The fix scales by the free-stream speed `U = V + 2 v_i` (`v_i` = induced velocity), as the plan defined. A second fix, for a folding prop below its fold speed, weights the swirl by how far the blades are unfolded, so folded blades add none. Both run only with swirl on, so no primary result changed. Story and numbers: [MOTOR_PLACEMENT_STUDY.md §4.12](MOTOR_PLACEMENT_STUDY.md#412-the-e10-swirl-defect-found-by-the-study-fixed-in-the-simulator); regression tests `tests/swirl-transition.test.js` and `tests/swirl-fold.test.js`.

To fly a variant: `node scripts/run-mission.js tilt-2p2@wingtip-tilt transition-test`, or pick it in the browser app's placement selector (MOTOR_PLACEMENT_STUDY.md §9).

## 16. Physics-audit changes in the controller

The physics audit ([PHYSICS_AUDIT.md](PHYSICS_AUDIT.md)) and its follow-up ([PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md)) changed these controller and simulator behaviours. Each one is described where it lives:

| Item | Change | Where |
|---|---|---|
| F24 | wind estimate from measured signals instead of a lagged true wind | §2 |
| F24 | land and lift-off detection from measured signals (PX4-style land detector) | §6.1 |
| D-G7 | wind-estimate reset published as a counter and delta; the controller shifts its air-velocity filters | §2 |
| G6 | sensor noise drawn in a fixed order every tick | §2 |
| F07 | moving-assembly compensation `M_asm` in INDI | §3 |
| D-G17 | flap-aware angle-of-attack ceiling and tilt-wing stall reference | §9.2, §10 |
| F16 | control-authority and stability screen (analysis, not a controller change) | [verification/control-authority.md](verification/control-authority.md), PHYSICS.md §11.4 |
| F29, F02, D-G1, D-G1b | result status, limit gating and scoring | §13, §14.4 |
| F28, F22 | plant-only servo faults; tilt-servo overload as an operational limit | §14.3 |
| G13 | start charge and pack temperature | §14.2 |
| A/B switches | the old behaviours stay available for comparison only | §11.3 |

Later changes that are not audit items: the airplane-mode surfaces-first policy and the 3-D surface animation (§5.1, §5.2, [verification/cruise-control.md](verification/cruise-control.md)); the optional partial-conversion cruise (§7.4); the strike-free tilt ranges of the presets (SKY3-012, PHYSICS.md §7, §11.2 here) and of the placement variants (rule F7, §15); the placement variants and the swirl model (§15).

## 17. Code map

| File | What it holds |
|---|---|
| `src/control/controller.js` | `FlightController`: mode manager, INDI, transition logic, protections, land detector, airplane-mode allocation (`_allocateFw`) |
| `src/control/allocator.js` | `wlsAlloc` (active-set WLS) and a pseudo-inverse reference |
| `src/control/effectiveness.js` | effectiveness matrix (§4), surface authority and the shared airplane-mode policy constants (`FW_POLICY`, `parseFwDiffThrust`) |
| `src/control/attitude.js` | attitude and rate law, thrust vector to attitude setpoint |
| `src/control/mc.js` | multicopter position and velocity loops, manual stick mapping |
| `src/control/fw.js` | TECS, L1 guidance, coordinated turn |
| `src/control/vtol.js` | `DEFAULT_CONTROL`, `DEFAULT_TRANSITION`, tilt schedules |
| `src/sim/simulator.js` | `Simulator`, `runMission`, sensor model (`SensorModel`, `SENSOR_PROFILES`), model mismatch (`perturbPlantModel`), result checks and statuses (`resultChecks`, `RESULT_LIMITS`, `RESULT_STATUSES`, `scoreRun`, `domainRobustVerdict`) |
| `src/sim/mission.js` | mission types, `buildMission`, `MissionSequencer` |
| `src/sim/faults.js` | plant-side rotor and servo faults |
| `src/vehicle/presets.js`, `placements.js` | the seven presets and the placement variants (`getPreset`) |
| `src/analysis/trim.js`, `authority.js` | cruise trim and the authority screen (both use the same airplane-mode policy) |
| `scripts/run-mission.js` | one headless mission (§12) |
| `scripts/validate.js` | mission matrix and seed sweep (`CASES`, `LIMITS`, `runCase`, `evaluateRun`); `--check` for freshness (`checkStale`, `provenance`) |
| `scripts/fw-control-check.js` | airplane-mode surface versus differential-thrust shares |
| `scripts/authority.js` | control-authority screen |
