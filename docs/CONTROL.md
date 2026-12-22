# Flight control

How the simulated autopilot works: `src/control`, the sensor model in `src/sim/simulator.js`, and the parameters you can change. The plant it flies is described in [PHYSICS.md](PHYSICS.md). Where [SPEC.md](SPEC.md) and the code differ, this document follows the code.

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

The controller sees only the sensor and navigation outputs of section 2. Two of them are idealised stand-ins rather than modelled sensors: the wind estimate (a 5 s lag of the true wind in the realistic profile) and the landing detector (the true gear-contact flag). The controller keeps its own **nominal** vehicle model; in mismatch runs the plant differs from it. Its rotor-thrust estimate has no ground effect.

## 2. Sensors and navigation errors

Profile `realistic` (default) or `ideal` (truth, no noise, no delay). Select with `--sensors`, `opts.sensors` or `SKY3_SENSORS`.

| Signal | Realistic error model (1σ) |
|---|---|
| Gyro | 0.003 °/s/√Hz noise + 0.3 °/s vibration at hover rotor speed |
| Accelerometer | 100 µg/√Hz noise + 0.4 m/s² vibration |
| Vibration scaling | with mean rotor speed squared, capped |
| ESC RPM telemetry | 0.3 % |
| Pitot (body x only) | 0.3 m/s noise, 2 % scale error drawn once per seed, reads 0 in reverse flow, flat to about ±15° |
| Wind estimate | first-order lag (5 s) of the true wind |
| Attitude (tilt) | 0.3°, correlation time 60 s |
| Heading | 1.5°, 100 s |
| Horizontal position | 0.7 m per axis, 60 s (zero at arming) |
| Height | 0.4 m, 30 s (zero at arming) |
| Velocity | 0.07 m/s, 5 s |
| Transport delay | 1 controller sample (4 ms) |

- Navigation errors are seeded Gauss–Markov processes smoothed by a low-pass, on their own random stream.
- There is no estimator (EKF) in the loop: the errors stand in for one. Sensor dropouts and faults are not modelled.
- Air-relative velocity used by the controller is `R(q̂)ᵀ(v̂ - ŵ)`: it does **not** see instantaneous turbulence, especially vertical gusts.
- An angle-of-attack vane is available (`aoaVane: true`) but off by default.

Tests: `tests/control-navigation.test.js`, `tests/integration.test.js`, `tests/control-cruise.test.js` (pitot response).

## 3. INDI inner loop

Incremental nonlinear dynamic inversion (Smeur et al.) asks only for the **change** from the current actuator state, so unmodelled aerodynamics, CG offset and wind load are absorbed by the measurement.

```
ω_sp  = attitude law (quaternion error, yaw de-weighted)
α_des = K_rate (ω_sp - ω)
ΔM    = I (α_des - ω̇_f) + M_acc,f
ΔF    = m f_des - F_ext,f - F_act(u_f)
```

- `ω̇_f` is the difference of the filtered gyro.
- `u_f` is filtered rotor thrust (estimated from RPM through the rotor model at measured air data; there are no load cells) and filtered servo position.
- `F_ext = m f_sf,f - Σ T_f a` is the estimated external (aero and gear) force.
- **Spin-up compensation ("G2").** Changing rotor speed produces a reaction torque `J dΩ/dt` that dominates fast yaw response. The code computes `M_acc = Σ -s J dΩ_f/dt a` from filtered RPM and adds it to `ΔM`, so only the quasi-steady effectiveness is inverted. This is a measurement-side correction, not the extra `G2` columns of the original paper.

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
- **Take-off:** collective thrust ramps at 0.8 W/s to 1.25 W (W = nominal weight), then at 0.4 W/s up to the larger of 1.25 W and 95 % of available thrust, until lift-off is detected; then it climbs.
- **Landing:** `landDescent` 1.0 m/s, `landFinalDescent` 0.6 m/s below 4 m. The position setpoint is dragged to within 2 m of the vehicle, and the final descent waits (at most 10 s) while ground speed exceeds 0.8 m/s.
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

`control.cruiseTiltDeg > 0` holds the tilts that many degrees short of airplane mode (tilt-rotor and tilt-wing only), so the rotors carry part of the weight. It is **off in every preset** (default 0) and is not scored. It is in the parameter editor as an advanced option for the tilt designs (`control.cruiseTiltDeg`, 0–75°). After fixed-wing entry the tilt slews to the target at `cruiseTiltRateDeg` (10 °/s). The trade study flies it for the osprey at 56°: mean cruise power 292 → 209 W and reference-mission energy 244.6 → 182.7 Wh (`trade-study/results.md`, which also gives nacelle-drag-corrected figures).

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
| Angle-of-attack ceiling | while `V ≥ V_s`, limits pitch so the wing stays below `α_stall - 3°` (minus the turbulence margin) |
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

A quad-chute is not a guaranteed save: in the osprey downwind cases (seeds 5 and 9) it fires and the aircraft still hits the ground.

Tests: `tests/control-quadchute.test.js`, `tests/control-turbulence.test.js`.

## 10. Configuration specifics

**Tailsitter**

- Each step it solves for pitch `θ` and thrust `T` such that `T x̂_b(θ) + wing lift + wing drag = m(a_des - g)`, using the wing polar including post-stall. It takes the lowest feasible thrust and rate-limits `θ`.
- Back transition: angle of attack is capped above `1.05 V_s` so it slows on the wing before pitching up; the cap releases after 1 m of sink.
- Heading is the "belly" direction, and the roll/yaw weights swap with pitch attitude.

**Tilt-wing**

- In hover, the slow part of the forward thrust lean is carried by the wing tilt (-10° to +45°, `wingTiltTau` 1 s), so the fuselage stays near level in a head wind. The wing is not an allocator column.
- Back transition: the tilt follows `χ(V)`; tilt toward hover is held where the unpowered wing would stall, until committed to rotors.
- Front transition: the schedule lead is withdrawn when rotors saturate or the aircraft sinks.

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

`tiltRate` is a fraction of tilt travel per second, not rad/s. Other preset values: `minTime` 3 s, `frontTimeout` and `backTimeout` 20 s, `vHover` 4 m/s, `pitchBackMax` 17°, `decelI` 0.15, `altLossAbort` 15 m, `minAltitude` 8 m, tailsitter pitch rates 40 °/s (front) and 30 °/s (back), `pitchFront` 0° (quadplane 2°).

`tiltSchedule` is a list of `[airspeed, χ]` points. If absent it is built from `vBlend`, `vTrans` and `tiltP1`; only the tilt-wing preset gives its own. `vBlend` therefore has no effect on the quadplane, the tailsitter or the tilt-wing. The tilt-wing's `btTiltDur` (3.0 s) only sets how fast χ returns to hover in multicopter mode; see section 7.3.

## 12. Tuning

### Tools

```bash
node scripts/run-mission.js tilt-2p2 transition-test --wind 6.5 --winddir 180 --trace   # wind from 180°
node scripts/run-mission.js tilt-2p2 hover-gust --wind 6.5
node scripts/validate.js tilt-2p2 --no-write --workers 2
node scripts/validate.js tilt-2p2 --seeds 0,5,9,13 --cases wind0,wind90,wind180 --no-write --workers 2
npm test
```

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

Unit and closed-loop tests: `tests/attitude`, `mc`, `fw`, `allocator`, `integration` and `control-*` (`.test.js`).

The closed-loop matrix (`validation/mission-matrix.md`, `validation/robustness-seeds.md`) defines the pass criteria. Current results:

| Preset | Seed 0 (of 15) | Seeds 0/5/9/13 (of 60) | Failing cases |
|---|---:|---:|---|
| tilt-2p2 | 15 | 60 | |
| quadplane | 15 | 60 | |
| tilt-tri | 15 | 60 | |
| tilt-quad | 15 | 60 | |
| tiltwing-tandem | 13 | 53 | back-transition stall in wind; mass +15 % |
| osprey | 13 | 49 | downwind front transition; CG ±3 cm |
| tailsitter-quad | 11 | 49 | back transition in wind; CG forward and bias, one seed each |
| **Total** | **97 / 105** | **391 / 420** | |

Limits of this evidence:

- Passing is in simulation, against this plant model and these error models. No hardware-in-the-loop or flight data.
- Four turbulence seeds are a small sample.
- Turbulence is uniform over the airframe, and there are no failure cases.
- Several protections were developed against the failures this matrix found, so the matrix is not an independent test of them.
- The osprey forward-CG case departs in the front transition on all four seeds (the quad-chute aborts it); the aft-CG case touches down at 16–19° tilt against a 15° limit.
