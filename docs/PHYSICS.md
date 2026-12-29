# Plant physics

**Status:** current as of 2026-12-25 (code `4fc7756`). This is the reference for the plant model. The numbers quoted from generated results were re-checked on that code (§1, §11.3, §11.4, §13).

This document describes the simulator's "true aircraft" (the *plant*: the physics the flight controller tries to control). It covers every model in `src/core` and `src/physics`, its key equations and parameters, where the numbers come from, and how it is tested. It also covers the analysis tools that use the plant directly: trim, budgets, cross-checks, authority screen, uncertainty study and result status. The flight controller and sensors are in [CONTROL.md](CONTROL.md) and the interfaces are in [SPEC.md](SPEC.md). Where SPEC and the code differ, this document follows the code.

Run all tests with `npm test` (Node 22, no install step: the project has no npm dependencies). Each source file's header holds the longer derivations.

**Read this first.**
- Nothing here has been validated against flight data or wind-tunnel data for this aircraft.
- The checks are analytic (conservation laws, momentum theory, textbook formulas). For props and motors they also use published manufacturer and UIUC values, as recorded in [research note 01](research/01-rotor-motor-battery.md).
- The external physics audit ([PHYSICS_AUDIT.md](PHYSICS_AUDIT.md), findings F01–F29) and the response to it ([PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md)) changed many models below. The current status of every finding is in [§0.6 of the response](PHYSICS_AUDIT_RESPONSE.md#06-current-status-per-finding-2026-12-25-code-4fc7756). Section numbers in the body of the audit response refer to this document's sections as they were before the audit.
- The motor-placement study ([MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md)) added builder switches for ten tilt-2p2 placement variants (§13.2) and one optional model-form term, the slipstream swirl (§3.6). Its swirl term had an implementation defect that was found and fixed ([swirl-fix.md](placement-study/results/swirl-fix.md)). The swirl is off by default, so the base model is unchanged.

### Code map and data flow

| Step | Where | What it does |
|---|---|---|
| Parameters | `src/vehicle/presets.js` `getPreset(id)` | A plain object per design: geometry, masses, props, motors, battery, control settings. `getPreset('tilt-2p2@<placement>')` applies a placement variant from `src/vehicle/placements.js` (§13.2). |
| Build | `src/vehicle/builder.js` `buildVehicle(params)` | Turns parameters into the physics model: rotors, servos, lifting surfaces cut into strips, drag bodies, gear contacts, tilting assemblies, mass properties, and the `derived` design checks (static margin, stall speed, T/W, prop clearance, transport). |
| Plant | `src/physics/model.js` `createPhysics(model)` | Returns `initialState`, `step(state, cmd, env, dt)` (one RK4 step), `evaluate(state, cmd, env)` (all forces with detail records), `wrench` (the same forces without the records, used for Jacobians), `massProperties`, `restingZ` (height of the CG when resting on the gear), `aeroEquilibrium` (static start values of the aerodynamic states), `actuatorWrench`, `surfacesWrench`. `setBatteryCurrentHint` is a leftover no-op (audit F01). |
| Sub-models | `src/physics/rotor.js`, `motor.js`, `propulsion.js`, `battery.js`, `aero.js`, `ground.js`; `src/core/atmosphere.js`, `wind.js`, `integrator.js`, `math.js`, `rng.js` | Rotor tables and wakes, motor and ESC, the bus solve, pack, lifting surfaces and drag bodies, gear, air and wind, RK4, vector and quaternion maths, seeded random numbers. |
| Driver | `src/sim/simulator.js` `Simulator`, `runMission` | Runs sensors, controller and plant together; logs; checks integrity; gives each run a result status (§12). Faults: `src/sim/faults.js` (§10). |
| Analyses | `src/analysis/trim.js`, `performance.js`, `authority.js`, `uncertainty.js`, `liftingline.js` | Call `evaluate` / `wrench` on the same plant (§11). |

**One force evaluation** (`model.js`, inside every RK4 stage) runs in this order:
1. servo pose → CG offset and inertia of the moving assemblies (§2);
2. pack state: open-circuit voltage from the charge drawn, resistance from temperature and charge, operating limits (§5);
3. rotor aerodynamics from the rotor tables, with ground effect (§3);
4. the coupled pack / bus / ESC solve, then motor currents, torques and rotor accelerations at the solved bus voltage (§4, §5.1);
5. lifting-surface strips in the rotor wakes and the wing downwash, with the dynamic-stall states (§6);
6. drag bodies, then gear contact (§6.5, §8);
7. sum of forces and moments about the CG, and the state derivatives.

**Conventions to know before editing:**
- The controller never reads the plant state. It sees only sensor packets (CONTROL.md §2) and keeps its own simpler model (quasi-steady aero, no ground effect).
- Every new model switch must default to the old behaviour, so stored results stay reproducible. The placement-study switches (§13.2) and the swirl (§3.6) follow this rule.
- Generated result files record a code hash (§12, "Provenance"). If you change anything under `src/`, regenerate the affected results or say in the docs that they are from older code.

**Regenerating the plant-level results** (run from the repository root):

| Output | Command | Time (4-core machine) |
|---|---|---|
| all tests | `npm test` (734 tests on `4fc7756`) | about 3–3.5 min idle, 6–7 min on a shared machine |
| [DRAG_BUDGET.md](DRAG_BUDGET.md) and [verification/lifting-line.md](verification/lifting-line.md) | `node scripts/drag-budget.js` (`--presets a,b`, `--no-write`, `--json FILE`) | about 20 s |
| [verification/convergence.md](verification/convergence.md) and `.json` | `node scripts/convergence.js --workers 2` (`--sections step,res,seeds,contact,rotor,repro`, `--designs`, `--cases`, `--dts`, `--no-write`, `--json FILE`) | about 12–17 min |
| [verification/control-authority.md](verification/control-authority.md) and `.json` | `node scripts/authority.js` (`--designs main`, `--no-write`, `--help`) | about 1 min |
| the trim and budget numbers of §13.1 (printed only) | `node scripts/physics-metrics.js main` (or `all`, or a comma list of ids, which may name a placement such as `tilt-2p2@ref`; `--fly`, `--json FILE`, `--compare FILE`) | about 10 s for `main` |

`scripts/convergence.js` and `scripts/physics-metrics.js` have no `--help`: an unknown flag is ignored, so `convergence.js` then starts a full run and overwrites its outputs at the end. Add `--no-write` for a trial run.

## Contents

1. [Frames, state and integration](#1-frames-state-and-integration)
2. [Rigid body, moving assemblies and gyroscopics](#2-rigid-body-moving-assemblies-and-gyroscopics)
3. [Rotors](#3-rotors)
4. [Motor and ESC](#4-motor-and-esc)
5. [Battery and electrical network](#5-battery-and-electrical-network)
6. [Lifting surfaces and bodies](#6-lifting-surfaces-and-bodies)
7. [Tilt servos and prop clearance](#7-tilt-servos-and-prop-clearance)
8. [Ground contact](#8-ground-contact)
9. [Atmosphere, wind and turbulence](#9-atmosphere-wind-and-turbulence)
10. [Faults](#10-faults)
11. [Analyses on the plant](#11-analyses-on-the-plant)
12. [Run status, limits and scoring](#12-run-status-limits-and-scoring)
13. [Where the vehicle numbers come from](#13-where-the-vehicle-numbers-come-from)
14. [Fidelity and limitations](#14-fidelity-and-limitations)

## 1. Frames, state and integration

| Item | Convention |
|---|---|
| Units | SI (rad, rad/s) |
| World | NED, flat ground at `z = 0`, altitude `h = -z` |
| Body | FRD. The state is the instantaneous vehicle CG. Geometry is relative to the airframe origin O, which is the CG of the `δ = 0` pose (§2). |
| Datum (preset data) | FRD axes, origin at the front wing root quarter-chord, `p_body = p_datum - cg_datum` |
| Quaternion | `[w,x,y,z]`, body to world |
| Gravity | `G0 = 9.80665 m/s²` |
| Rotor | thrust axis `a` (body unit vector), spin `s = ±1`, angular velocity `s·Ω·a` |
| Servo | angle `δ` about a hinge. All tilts and control surfaces are servos. |

- **State integrated by RK4:**
  - position, velocity, quaternion, body rates and one speed per rotor;
  - charge drawn `usedAh` (the conserved battery state, §5), terminal energy `usedJ` and pack temperature;
  - energy accumulators: chemical energy, ohmic loss, regeneration produced, accepted and dissipated, and unserved (shed) energy;
  - aerodynamic states (§6.3–6.4): two separation states per lifting strip and one lagged downwash angle per aft surface.
- **Discrete states**, held constant inside a step: the latched brownout flag, the servo positions, rates and loads (`servo`, `servoRate`, `servoLoad`), and the battery protection statistics.
- **Step:** physics `dt` defaults to 2 ms (500 Hz). The controller runs at `ctrlHz`, default 250 Hz; the decimation is derived from `ctrlHz`, and a non-integer decimation throws. The log runs at 50 Hz. RK4 lives in `core/integrator.js`; the plant uses the allocation-free `rk4StepInto` with a reusable workspace. The quaternion is re-normalised after each step.
- **Servos** advance once per physics step, outside RK4: first-order lag `τ`, then the rate limit, then the end stops. A tilt servo's rate is further limited by its torque–speed line (§7). Inside the RK4 step the angle moves linearly from the old value to the new one, so geometry, aero forces and the tilt gyroscopic term agree at every stage. Control surfaces use `τ = 0.03 s` and 400 °/s. Tilt-servo rates are per preset, for example 90 °/s on tilt-2p2, 60 °/s on osprey and 45 °/s on the tilt-wing.

**Numerical verification** (`scripts/convergence.js`, output in [verification/convergence.md](verification/convergence.md)):
- At 2 ms, mission energy is within 0.15 % of the 0.5 ms solution for all 12 design × case pairs; the target is 0.25 % (audit F04). The largest differences are in the landing hop: 0.147 % for the quadplane and 0.104 % for tilt-2p2. Turbulent transitions are within 0.026 %.
- Gated extrema converge too. Peak gear load converges only at first order, because the Kelvin–Voigt contact force jumps at contact onset.
- Wind and sensor noise do not depend on the step (§9, and CONTROL.md §2), so a change of `dt` changes only the integration.
- The study was run on the audited code of 2026-12-23. On `4fc7756`, all 12 design × case runs at 2 ms were flown again (`--sections step --dts 2 --no-write`): every stored metric came back bit-identical (438 numbers, no difference). The placement-study code therefore did not change these results.

Code: `physics/model.js`, `core/math.js`, `core/integrator.js`. Tests: `tests/math.test.js` (rotations), `tests/core.test.js` (RK4 is 4th order), `tests/convergence.test.js`.

## 2. Rigid body, moving assemblies and gyroscopics

For fixed-geometry designs the equations are:

```
m dv/dt        = R(q) F_b + m g e_z
I dω/dt        = M_b - ω × (I ω + h_rot) - Σ s_i J_i Ω_i (da_i/dt)
h_rot          = Σ s_i J_i Ω_i a_i
dq/dt          = ½ q ⊗ [0, ω]
J_i dΩ_i/dt    = Q_motor,i - Q_aero,i
```

**Moving assemblies (audit F07).** Each component turned by a tilt servo belongs to a rigid assembly. Examples are a tilt-rotor's motor and prop, or a tilting wing with its panels, joints, flap servos, motors, mounts and ESCs. Each assembly has mass `m_j`, centre of mass `c_j0`, inertia `I_j0`, pivot `p_j` and hinge `k_j`, all given in the `δ = 0` pose.

At servo angle `δ_j` the assembly is rotated by `R_j = Rodrigues(k_j, δ_j)` about `p_j`:

```
c_j = p_j + R_j (c_j0 - p_j)        I_j = R_j I_j0 R_jᵀ
c   = Σ m_j (c_j - c_j0) / m        (CG offset from O)
v_O = v_cg - ω × c - ċ              (airframe point kinematics)
I(δ) ω̇ = M_cg - ω × (I ω + h_rel + h_rot) - İ ω - ḣ_rel - Σ s J Ω ȧ       M_cg = M_O - c × F_b
h_rel  = Σ_j [I_j δ̇_j k_j + m_j c_j × ċ_j] - m c × ċ
```

- When the servo rate changes at a step boundary, total angular momentum is conserved: `ω⁺ = ω⁻ - I⁻¹ (h_rel(δ̇⁺) - h_rel(δ̇⁻))`.
- With no external loads, `|H_cg,world|` and `v_cg - g t` are conserved with moving assemblies.
- Without assemblies, `c = 0` and every extra term vanishes exactly.
- The static margin is reported at the cruise-pose CG.

`M_b` contains:
- rotor thrust and in-plane H-force with their moment arms;
- rotor hub moments (the advancing side lifts more);
- rotor reaction torque on the airframe, `-s (Q_aero + J dΩ/dt) a`;
- the tilt gyroscopic reaction, with `da/dt = (dδ/dt) k × a` for hinge axis `k`;
- lifting-surface strips, drag bodies, the fuselage Munk moment and landing-gear contact.

`J` (prop plus motor bell) is a per-prop preset value, from 4.1e-4 to 3.5e-3 kg·m². The inertia tensor and the CG come from the component mass breakdown (`vehicle/massprops.js`, `poseMassProperties`).

The accelerometer "specific force" is `F_b / m`, i.e. all non-gravity forces.

Tests:
- `tests/physics-model.test.js`: `|H_world|` conserved with rotors spinning up and down and servos tilting; gyrostat precession with energy conserved; `M_body` assembled from hub forces, hub moments and reaction torques.
- `tests/moving-geometry.test.js`: momentum conservation with moving assemblies, the impulse at rate changes, and CG motion.

## 3. Rotors

Code: `physics/rotor.js` (aerodynamics), `physics/propulsion.js` (operating points and the bus solve). Source: research 01.

### 3.1 Blade-element / momentum tables

Each distinct rotor geometry gets a table, built once and cached. The table is indexed by axial inflow `λc = V_ax/(ΩR)` and advance ratio `μ = V_ip/(ΩR)`:

```
T = CT ρA(ΩR)²    Q = CQ ρA(ΩR)² R    H = CH ρA(ΩR)²    M_hub = CM ρA(ΩR)² R    A = πR²
```

- **Grid:**
  - `λc` has 95 nodes from -0.30 to 3.0: steps of 0.02 to -0.21, 0.01 to 0.40, 0.0125 to 0.60, then 0.65, 0.70, 0.80, 0.90, 1.0, 1.15, 1.3, 1.5, 1.75, 2.0, 2.5 and 3.0. The refined cruise band keeps cruise `CT` and `CQ/CT^1.5` within 0.13 % of direct BEMT (audit F10).
  - `μ` has 21 nodes from 0 to 0.90.
- **Lookup:** bilinear, except in the first `μ` cell. There `CT`, `CQ` and `λi` are interpolated in `μ²`, so thrust and torque are even in `μ` at hover, as the physical function is (audit G15; before, a kink gave `dT/d|V| ≈ 0.11 N` per m/s at hover). `CH` and `CM` stay linear, because they are odd in `μ`.
- **Integration:** annular blade elements, 16 Gauss points on `r/R` in [0.15, 1], azimuth average, Prandtl tip loss, each annulus solved for its own induced velocity. Table builds report solver diagnostics (residual, bracketing, fallback, evaluation counts).
- **Section:** pitch `θ(r) = atan(P / 2πr)`. Attached `Cl = Clα(α - α0)` and `Cd = cd0 + cd2(Cl - 0.3)²`, blended over ±180° into a flat plate with `cd90 = 1.6` (sigmoid sharpness 15 /rad, peak `Cl = 1.35`).
- **Defaults:** `Clα = 6.2 /rad`, `α0 = -4°`. `cd0` is 0.0213 (carbon) or 0.0257 (APC-E) at Re 1e5, scaled by `Re^-0.3` for blade size. `cd2` is 0.05 (carbon) or 0.07 (APC-E).
- **Inflow:** Glauert in climb and forward flight. In axial descent an empirical vortex-ring curve (Leishman) is used, faded out by `μ/λh = 1.5`.
- **Wake induced velocity** `vi` uses the disk-equivalent inflow, so hover `vi = sqrt(T / 2ρA)`.

Run-time outputs: thrust along the axis, H-force opposing the in-plane velocity, shaft torque, hub moment, induced velocity, wake direction, `lamH` (the hover inflow ratio at the current thrust), and the validity fields of §3.5.

### 3.2 Stopped, windmilling and folding props

- Outside the table, or as `Ω → 0`, loads blend smoothly into a stopped-blade strip model that uses the same section polar.
- **Folding props** blend into the drag of two folded blades, `F = -½ρ|V| V · CdA_f`, with no torque.
  - Blend weight: `smoothstep(0, 0.5, V_ax/|V|) · (1 - smoothstep(0, 40 rad/s, Ω))`. A full fold needs forward axial flow within 60° of the axis and a nearly stopped rotor; there is no fold in edgewise or reverse flow.
  - `CdA_f` comes from the blade planform and turbulent flat-plate skin friction. Computed from the module: 3.5–3.7e-4 m² for the 18″ folding props, 2.9e-4 m² for the 16″ (the tilt-2p2 front props) and 6.6e-4 m² for the 26″.
  - The blend weight is returned as `foldFrac`. The optional swirl term uses it (§3.6).
- Nacelle and hub drag is a separate drag body (§6.5).
- Known limitation (rotor.js header): in the μ blend band (0.7–0.9) a slowly turning edgewise rotor's loads fall toward the stopped-blade value, because the stopped-blade model ignores rotation. This happens only in brief spin-up and stop transients (|ΔT| < 2 N).

### 3.3 Oblique flow and wake

The wake is a skewed stream tube swept from the disk along the convection direction `-V_hub - vi·a`:
- induced velocity `vi (1 + d/sqrt(R² + d²))` at wake distance `d`;
- the radius contracts by mass conservation, including the axial freestream;
- soft radial edge, faded out between `5R` and `8R`.

**Which component sees which wake (audit F08).** Strips and drag bodies inside a wake see this extra velocity. That produces hover download, blown elevons and tilt-wing slipstream.
- Each component has a `washFrom` selector: `'all'` (default), `'none'`, a list of rotor ids, names or `'own'`, `{only: [...]}` or `{exclude: [...]}`.
- Nacelles see their own rotor's slipstream.
- No rotor's inflow contains a wake: rotors do **not** see each other's wakes.
- Drag bodies are point bodies. A long tube (boom, rotor bar, pod beam, cross-shaft) is one body at its midpoint unless the builder splits it into segments (`structure.boomDragSegment`, §6.5). Then only the segments inside a wake see it, which matters for hover download.
- The wake is axial only by default: it carries no swirl. The optional swirl term is in §3.6.

Rotor hubs on a moving tilt assembly also see the hinge velocity `δ̇ k × (r - p)` in their air-relative velocity (audit F06).

### 3.4 Ground effect

Cheeseman–Bennett image model, applied to upward-thrusting rotors:

```
ρ_g = (R / 4z)² · vi² / (vi² + V_ip²)
```

- `ρ_g` is the fractional reduction of disk inflow.
- `z` is the distance from the hub to the ground along the axis, clamped to at least `0.5R`. The effect fades out from `3R` to `4R`.
- It is applied at constant RPM by re-entering the table at the reduced inflow.
- The controller's rotor model does not include it.

### 3.5 Model domain of the rotor tables (audit F10, F29)

Each `rotorAero` evaluation returns validity fields: `tableWeight`, `offTable`, `vrs`, `vrsRatio`, `negThrust`, `solverFlag`, `stallFrac`, `revFrac`, `foldFrac`, `tipMach`, and the bit set `validFlags`:

| Flag | Bit | Meaning |
|---|---:|---|
| `VALID_OFF_TABLE` | 1 | outside the table (extrapolated, or on the stopped-blade model) |
| `VALID_VRS` | 2 | descent ratio `V_c/v_h` in `VRS_BAND = (-2, -0.25)` with `μ < 1.5 λh` |
| `VALID_NEG_THRUST` | 4 | windmill branch (negative thrust) |
| `VALID_SOLVER` | 8 | the BEMT solver flagged the point |
| `VALID_FOLDED` | 16 | folding blend active |

The simulator integrates these into weight-seconds, `∫ Σ_flagged |T_i| / (m g) dt`. The model-domain gates and the time-averaged vortex-ring gate are in §12.

### 3.6 Slipstream swirl (optional, placement study E10)

A real propeller wake also rotates, because the air takes up the reaction to the rotor torque. This rotation is called *swirl*. A wing behind a tractor prop sees it as a change of local angle of attack: up on one side of the wake, down on the other. Swirl that turns against a wingtip vortex can lower induced drag; that was one hypothesis of the wingtip-pod placement.

- **Switch:** `params.aero.slipstreamSwirl` (default `false`). The builder writes it into `model.aero` only when it is `true`, so a model built without it is unchanged. The UI parameter editor shows it as "Rotor slipstream swirl on surfaces (sensitivity)" (`src/vehicle/schema.js`). Use it only as a model-form sensitivity, switched on for all compared designs together.
- **Who sees it:** lifting-surface strips only. Drag bodies, rotors and the controller never see it. Each strip averages the swirl over its own span (midpoint rule, spacing ≤ 0.05 R), because the swirl changes sign across the wake and a single centre sample would leave a false net up- or downwash. It exists only downstream of the disc and only while the rotor produces induced flow (`vi > 0`).
- **Shape:** the tangential velocity is `v_θ(r) = N_b Γ_b(r) / (2π r)`, with blade circulation `Γ_b ∝ (x − 0.2)(1 − x)` for `x = r/R_w` between 0.2 and 1 (zero inboard of 0.2). `R_w` is the contracted wake radius of §3.3, with the same radial and axial fades.
- **Size:** the far-wake angular-momentum flux equals the rotor torque `Q`. The mass-flux speed is `U = V + 2 v_i`, with `V` the whole free-stream speed at the hub (not only its axial part). This gives the coefficient computed by `swirlCoef` in `rotor.js`:

```
v_θ · r = s · Q · (Vn + 2 v_i) / (2π ρ (V + 2 v_i) (Vn + v_i) R² I) · (x − 0.2)(1 − x)
I = ∫_0.2^1 (x − 0.2)(1 − x) x dx = 0.0512 (SWIRL_I)        Vn = max(0, V_ax)        s = rotor spin sign
```

- **Plumbing:** with the switch on, `model.js` adds the torque `Q`, density, spin, hub speed `V` and fold weight to each plant rotor state. `aero.js` passes each strip's half-span vector to the wash callback. `rotorWashInto` / `rotorWashPackedInto` add the swirl in a separate pass, so the axial-wash arithmetic is untouched.
- **Defect found and fixed (2026-12-25, commit `4aa48d0`):** the first version used the *axial* speed, `U = Vn + 2 v_i`. A lift rotor spinning up edgewise in the back transition has `Vn = 0` and `v_i → 0` at the table edge while its torque stays finite. The swirl then diverged (in the reproduced run, 5.6 km/s at the rotor and 1.5 km/s at the fin behind it), and the flown swirl-on runs tumbled. The fix uses the whole speed `V`; it is identical to the old formula in axial, non-descending flow. A review then bounded one more corner: a folding prop below its fold speed in almost no inflow. For a folding prop `swirlCoef` now uses the unfolded induced velocity `v_i / (1 − foldFrac)`. The worst swirl-to-`U` ratio over a 300,800-state sweep is then 0.937. Both fixes run only with the switch on, and the swirl-off study records were shown to be bit-identical. The full record is [placement-study/results/swirl-fix.md](placement-study/results/swirl-fix.md).
- **Known limitation:** in edgewise flow the momentum area used is about half the disc area, so the swirl of an edgewise rotor can be up to about 2× a flux-consistent value (swirl-fix.md §15). Axial tractor props in cruise are not affected.
- **Effect in the study:** switching it on lowers trimmed cruise power of tilt-2p2 by about 1.8 %. It shrinks the wingtip-pod cruise penalty from +2.9 % to +0.9 % at 17 m/s. It changed no primary verdict.

Tests: `tests/rotor.test.js` covers grid and build time, hover momentum theory, vortex-ring curve points, APC-E / T-Motor static data ±15 %, density scaling, the edgewise thrust rise, a dense continuity sweep, windmilling, ground effect, wake geometry, folding continuity, interpolation error, the even-in-μ hover cell and the `omegaForThrust` inversion. Also `tests/rotor-diagnostics.test.js`, `tests/wake-selection.test.js`, `tests/propulsion.test.js` and `tests/physics-model.test.js`. Swirl: `tests/builder-placement.test.js` (E10 off leaves model and forces unchanged; on, it reaches surface strips only, downstream only, signed by the spin), `tests/swirl-transition.test.js` (bounded, continuous swirl over a lift-rotor speed sweep in the back-transition state; whole-vehicle swirl on vs off) and `tests/swirl-fold.test.js` (folding props below the fold speed stay at or below 2 U).

## 4. Motor and ESC

Code: `physics/motor.js`, `physics/propulsion.js`. Source: research 01 §4.

```
Kt = 60 / (2π Kv)
I  = (V_t - Ω Kt) / Rm          clamped to [-I_brake, Imax]
Qm = Kt (I - I0 · sgn Ω)
V_t·I = Qm·Ω + I²·Rm + Kt·I0·Ω  (exact energy balance: electrical = shaft + copper + no-load)
```

**ESC governor** (closed-loop RPM command):

```
I_req = Q_load/Kt + I0 + J (Ω_cmd - Ω) / (Kt τ)
V_t   = Ω Kt + I_req Rm          clamped to [0, V_bus]
```

While unsaturated, the speed response is first order with `τ = J Rm / Kt²`, clamped to 20–120 ms. Across the presets `τ` is 35–67 ms.

**Bus-coupled form (audit F01).** At a fixed rotor state everything except the duty saturation is independent of the bus voltage. The ESC is therefore split in two:
- `escPrepare` computes the voltage-independent part: back-EMF, governor current and mode.
- `escAtBus(prep, V_bus, k)` computes the operating point at the solved bus voltage, with the motoring current commands scaled by the common shed factor `k` (§5.1).

On regulated paths `I = k·I_req` while `e + k·I_req·Rm` lies inside the voltage range. Otherwise the terminal voltage is clamped and `I = (V_clamp - e)/Rm`.

- **ESC loss** sits on the bus side: `P_bus = V_t·I/η` when drawing and `V_t·I·η` when regenerating, with `η_ESC = 0.95`.
- **Braking and regeneration:** deceleration and a commanded stop use active current braking toward zero. While `V > 0` the energy returns to the bus. Regeneration the pack cannot accept is dissipated (§5.3). At `V = 0` the energy is dissipated in the windings.
- Optional per rotor: `escBrake` = `'hold'`, `'short'` or `false` (free-wheel).

| Motor (`vehicle/presets.js`) | Kv rpm/V | Rm Ω | I0 A | Imax A | mass kg |
|---|---:|---:|---:|---:|---:|
| MN501-S KV300 | 300 | 0.063 | 1.0 | 40 | 0.170 |
| MN501-S KV360 | 360 | 0.045 | 1.2 | 45 | 0.170 |
| MN505-S KV320 | 320 | 0.038 | 1.8 | 55 | 0.225 |
| U8 II KV190 | 190 | 0.048 | 1.0 | 55 | 0.277 |
| AT3520 KV550 | 550 | 0.031 | 1.5 | 60 | 0.221 |

Values are from research 05 §4 and 01 §4.2, with the winding resistances re-checked for the best-estimate parameter set (D-G2, [PARAMETER_SET.md](PARAMETER_SET.md) §11):
- Each winding takes its own listed value where two windings of the same stator agree with `R ∝ Kv⁻²` within 10 %.
- The 45 mΩ listed on the MN501-S KV300 page duplicates the KV360 page and is not used.
- `I0` is mostly an estimate, and the U8 II current rating is assumed.
- A 4-wire `Rm` measurement on the bench would settle these values.

Tests:
- `tests/motor.test.js`: no-load speed, stall current, efficiency below 1, motor+prop static points ±15 %, governor time constant, saturation, braking, regeneration sign.
- `tests/propulsion.test.js`: power balance through governor, motor and rotor to < 0.5 %; folding props stop under braking up to 26 m/s.
- `tests/electrical-coupling.test.js`: exact motor energy balance, bus solve, load shedding.

## 5. Battery and electrical network

Code: `physics/battery.js`, `physics/propulsion.js` (`solveBus`), `physics/model.js`. Source: research 01 §5.

### 5.1 Coupled pack, bus and ESC solve (audit F01)

At every force evaluation the rotor aerodynamics are computed first; at a fixed rotor state they do not depend on the bus voltage. Then pack, bus and ESCs are solved together. The bus voltage `V` is the root of

```
V - E(q) + R(q, T) · (Σ P_ESC,i(V) + P_hotel) / V = 0        on [V_min, E]
```

The solver uses a quadratic fast path with a Brent fallback; the power-balance residual is reported. The motor currents, torques and rotor accelerations then follow from that final voltage. Nothing is carried between evaluations: the old one-step-lagged battery-current estimate is gone, so evaluation order and resets cannot change a result.

The solve can end in one of four states:

| Bus state | Meaning |
|---|---|
| `ok` | no protection action |
| `limited` | the demand has no admissible root, or would exceed a pack limit. All motoring current commands are scaled by one common factor `k`. |
| `regen-limited` | charging beyond the charge-acceptance limit. The excess regeneration is dissipated. |
| `brownout` | BMS disconnect: the charge is exhausted, or not even the avionics load can be served above the absolute floor. Latched once per physics step, with hysteresis. |

### 5.2 Charge state (audit F19)

The conserved state is the charge drawn, `q` (`usedAh`). Regeneration lowers it. Two derived fractions are kept apart:

```
socEc  = 1 - q / C_nom          electrochemical SoC: sets the OCV
socDel = 1 - q / C_del(T)       deliverable fraction: sets the end-of-discharge resistance rise and exhaustion
C_del(T) = capacityFactor(T) · C_nom
```

Warming a pack therefore restores deliverable capacity but changes neither `q` nor the OCV.

```
V_term = S · OCV(socEc) - I · R_pack                R_pack = (S/P) R_cell + 3 mΩ
R_cell = R25 · exp[B (1/T - 1/298.15)] · f_SoC(socDel)     B = 2000 K
C_th dT/dt = I² (S/P) R_cell - hA (T - T_amb)
```

- **OCV:** 15-point tables for 21700 Li-ion and LiPo.
- **`f_SoC`:** rises to 2.5 at empty and is 1.1 at full.
- **Capacity vs temperature:** 0.90 at -10 °C, 0.95 at 0 °C, 1.00 at 25 °C, 1.01 at 40 °C.

**Initial state (audit G13).** The Simulator options `initialSoc` (a fraction of `C_nom`, i.e. `socEc`) and `packTempC` set the charge drawn and the pack temperature at reset. Without `packTempC` the pack starts at ambient. The run summary records `initialSocEc`, `initialPackTempC` and `initialUsedAh`.

### 5.3 Operating limits (audit F02)

The plant, trim, static T/W and the endurance budgets all take their limits from one function, `battery.limitsAt(q, T)`:

| Limit | Value | Use |
|---|---|---|
| Continuous discharge `IdisCont` | `P · maxCellA · f_dis(T)` | reported (time above it), not a cutoff |
| Enforced discharge `IdisMax` | `P · (maxCellPulseA ?? maxCellA) · f_dis(T) · f_exh(socDel)` | enforced: the bus sheds motor load to stay below it |
| Charge acceptance `IchgMax` | `C_nom · c_chg(T) · f_full` | 1C on 10–45 °C, 0.5C on 0–10 °C and 45–60 °C, 0 below 0 °C and above 60 °C, 0 when full. Excess regeneration is dissipated. |
| Operating cutoff `Vcut` | 3.0 V/cell (Li-ion preset) | warning; the time below it is reported, and budgets must land above it |
| Absolute floor `Vmin` | 2.5 V/cell Li-ion, 3.0 V/cell LiPo | the ESC low-voltage limiting holds the loaded voltage at or above it |
| Charge ceiling `Vmax` | 4.20 V/cell | |

- `f_dis = 1` on [-40, 60] °C, falls to 0 at the 80 °C cell cutoff, and is 0 below -40 °C.
- `f_exh` closes discharge once the deliverable charge is used up.
- No pulse rating was found for the P45B, so the enforced limit equals the continuous rating (180 A for 6S4P). This is conservative.

### 5.4 tilt-2p2 pack

The pack is 6S4P Molicel P45B (`cellR0` 15 mΩ, 4.5 Ah, 45 A continuous). Computed from the module:

| Quantity | Value |
|---|---|
| Label energy | 388.8 Wh |
| Usable to 3.0 V/cell at 1C, pack held at 25 °C / -10 °C | 377.5 / 316.0 Wh |
| `R_pack` at 50 % SoC, 25 °C | 25.5 mΩ |
| Resistance factor at -10 °C | 2.44 |
| Heat capacity / cooling `hA` | 1.78 kJ/K / 0.93 W/K (`τ_th` ≈ 32 min) |
| Discharge limit | 180 A continuous, enforced |
| Cell current at full-throttle static thrust (the SKY3-009a T/W point: 50 % charge, 15 °C, best-estimate set §13.1) | tilt-2p2 39.2 A, quadplane 33.3 A, tailsitter 31.1 A (of 45 A continuous) |

The cooling coefficient (`h = 15 W/m²K`) is an assumption. The trade study regenerated with the audit fixes shows that the −10 °C pre-warmed endurance verdict of osprey (42.8 min) and tiltwing-tandem (44.6 min) against SKY3-008 (45 min) depends on it: the tilt-wing passes with an enclosed bay (hA × 0.5), the Osprey only with an insulated pack (hA × 0.25); see [TRADE_STUDY.md, pack cooling assumption](TRADE_STUDY.md#pack-cooling-assumption-ha).

Tests:
- `tests/battery.test.js`: OCV tables, label energy, cold derate and resistance, sag, worked example, thermal.
- `tests/battery-limits.test.js`: limits, charge semantics, shedding, regeneration dissipation, brownout.
- `tests/physics-model.test.js`: temperature as a state; regeneration charges the pack.
- `tests/sim-start-state.test.js`: `initialSoc` and `packTempC`.

## 6. Lifting surfaces and bodies

Code: `physics/aero.js`; geometry is built by `vehicle/builder.js`. Source: research 02.

### 6.1 Strip theory, ±180° angle of attack

Each surface is split into spanwise strips (30–56 strips per preset in total). Per strip:

```
V = v_O + ω × r + δ̇ k × (r - p) - wind - rotor_wash(r)
u = V·x̂ ,  w = V·ẑ ,  α = atan2(w, u) ,  q = ½ρ(u² + w²) η
F = q S (CL l̂ + CD d̂) ,   M = r × F + q S c Cm ŷ
```

The spanwise velocity component is discarded. The `ω × r` term gives roll and pitch damping without extra derivatives. The hinge term `δ̇ k × (r - p)` applies only to strips on a tilting assembly (audit F06). Because every strip gets the whole-wing lift slope and there is no spanwise load solution, the tips carry as much lift per area as the root. Roll damping and aileron power are therefore about 19 % high at aspect ratio 8; integrated lift and pitching moment are not affected at a fixed lift coefficient (estimate in the `aero.js` header; span loading compared in [verification/lifting-line.md](verification/lifting-line.md)).

Coefficients use the Beard–McLain sigmoid (`M = 40 /rad`) to blend two branches:

| Branch | Lift | Drag | Moment |
|---|---|---|---|
| Attached | `cl0 + CLα(α + τδ)` | `cd0 + ΔCD_flap + CL²/(π e AR)` | `cm0 - k_m τδ` |
| Separated / reversed | `CN cos α` | `CN sin α` + friction | `-CN (x_cp - 0.25)` |

```
CN   = cd90 sin α / (0.56 + 0.44 |sin α|)      cd90 = 2.0 - 0.82(1 - e^(-17/AR))
x_cp = 0.325 + 0.35 |α|/π
```

- **3-D lift slope:** Helmbold/DATCOM.
- **Oswald `e`:** 0.87 on the main wings of tilt-2p2, quadplane, tilt-tri, tilt-quad and osprey, and 0.91 on the tailsitter flying wing. Both values are calibrated against the finite-wing cross-check (§11.3) and adopted in the best-estimate parameter set (D-G2). The tiltwing-tandem wings keep 0.80. Tails use the builder's fixed values (0.75–0.80). `aero.js` also exports a Raymer fit (`oswaldEfficiency`); the builder does not use it.
- **Stall angle:** chosen so the blended curve peaks at `clmaxFactor × 2-D clmax × cos(sweep)`. `clmaxFactor` is 0.92 on the SD7062 wings and 0.90 on the tailsitter wing and on the tails.
- **Airfoils** (2-D data at Re ≈ 3e5): SD7062 (`cl0 0.42, clmax 1.35`; main and tandem wings), MH45 (tailsitter flying wing), NACA 0009 (tails and fins).

### 6.2 Flaps and flap-dependent stall

Every control surface (aileron, elevator, rudder, ruddervator, elevon, flaperon) is a flap on the strips it covers, moved by a surface servo (`τ = 0.03 s`, 400 °/s, §1). The plant has no special cruise logic: which surfaces move, and when differential thrust helps, is decided by the controller's allocation (CONTROL.md §5.1, "surfaces first" in airplane mode). The 3-D view animates the achieved servo angles (CONTROL.md §5.2).

`τ = (0.7 + 0.3E) τ_thin(E)` for flap chord fraction `E`. Large deflections saturate smoothly (DATCOM `K'` fit), flap drag starts near 10° (Raymer), and a stalled flap still shifts and shortens the flat plate. The last point reduces hover download with drooped flaperons.

**Flap-dependent stall (audit F15).** The attached-flow window moves with flap deflection by `-k_s·τ·δ_K`:

```
k_s(E) = (1 - θ_f/π) / τ_th · (g0 + (1 - g0) E)        g0 = FLAP_STALL_G0 = 0.5
```

- `k_s` runs from 0.25 for a vanishing flap to 1 for an all-moving surface: 0.32, 0.34 and 0.39 at `E` = 0.2, 0.25 and 0.35.
- `CLmax` therefore gains about two thirds of the flap's lift increment, and `α_stall` falls 2.8–4° at large deflection.
- `aero.flapStallAlpha(surface, δ_eff, τ)` returns this stall edge. The controller's α protections use the same function (CONTROL.md §9, decision D-G17).

### 6.3 Dynamic stall (audit F15)

Each lifting strip carries a Goman–Khrabrov separation-state pair, integrated with RK4 as part of the state vector:

```
ẏ = (x0(α, δ) - y) / τ2        ẋ = (y - x) / τ1        τi = Ti · c / V
T1 = 3, T2 = 1 convective times
```

- `T1` and `T2` lie within the Leishman–Beddoes and HGM indicial constants and Jumper's ramp-delay data.
- `x0 = 1 - σ` is the static attached-flow weight of the Beard–McLain blend. The force blend uses `x`, bounded to the stall window widened by `dsMaxDelay` = 15°.
- Below about 1 m/s (`vLow`) the state returns to static; `τ` is at least 2 ms.
- In steady flow the static polar is recovered exactly.
- Not modelled: circulation lag, added mass, vortex lift and static low-Re hysteresis.

### 6.4 Downwash and its lag

Aft surfaces see the free stream rotated by `ε = f(V) (1 - σ_wing)(ε0 + (dε/dα) α_wing)`.

- **Gradient:** the DATCOM near-field formula, capped at the elliptic far-field value `2 CLα/(π AR)`. The resulting `dε/dα` is 0.247 (tilt-wing rear wing) to 0.310 (tilt-2p2 tail), below the cap in every preset (for example, the cap is 0.33 for the main 2.5 m wing). The tailsitter flying wing has no aft surface with downwash.
- **Hover fade:** the downwash angle is undefined at zero airspeed, while the induced velocity `V·ε` vanishes there. `f(V)` is therefore a compact C¹ ramp: `x = V²/(2 m/s)²`, `f = x²(3 - 2x)`, which goes as `V⁴` at hover. The textbook formula holds unchanged at and above 2 m/s.
- **Lag (audit F15):** aft surfaces see the downwash through a first-order lag, `ε̇ = (ε_qs - ε)/τ_d` with `τ_d = l_t / V`. This gives the classical `M_α̇` damping.

The switches are `params.aero.{dynamicStall, downwashLag, flapStall}`, all on by default, plus `dsT1`, `dsT2` and `dsMaxDelay`. The controller models, trim and the linearisation tools stay quasi-steady.

### 6.5 Drag bodies, moving nacelles and Munk moment

Fuselage, booms, nacelles, gear and miscellaneous items are point drag areas:

```
F_i = -½ρ |V| CdA_i V_i        (per local body axis i)
```

- **Moving nacelles (audit F05):** drag bodies attached to a tilt assembly move and turn with it. The drag law is evaluated in their local axes, the force is rotated back, and the hinge velocity enters their air velocity.
- **Segmented tubes (placement study E1):** `structure.boomDragSegment = s` (m) splits every boom, pod beam, tail boom and cross-shaft drag body into `⌈L/s⌉` equal segments, each at its own midpoint with `CdA/n`. The total drag in uniform flow is unchanged, but only the segments inside a rotor wake see the wake, so hover download on the tubes follows the wake geometry. The default `s = 0` keeps one body per tube, as for the seven presets. All eleven placement-study designs use `s = 0.05 m` (`STUDY_BOOM_DRAG_SEGMENT`). For tilt-2p2 this raises trim hover power by about 2.9 % and lowers cruise power by about 0.15 % against the unsegmented preset ([placement-study/results/performance.md](placement-study/results/performance.md) §1.6). Faired pylon struts always stay one body.
- **Munk moment:** the fuselage also carries the free (Munk) moment, which is destabilising:

```
M_pitch = +½ρ K_pitch Vx Vz          M_yaw = -½ρ K_yaw Vx Vy
```

The pitch coefficient is the same Gilruth term used in the builder's neutral-point estimate. The yaw coefficient is Raymer eq. 16.48.

Drag build-up follows research 06 §4 with 1.10 interference. Body skin friction is fully turbulent (`BODY_CF_LAMINAR_A = 0`, D-G2).

Tests:
- `tests/aero.test.js`: formula limits, continuity over ±180°, rectangular-wing lift and induced drag within 2 %, roll and pitch damping signs and magnitudes, weathercock stability, flap increments, downwash, rotor-wash download, tilt-wing pose, lift does no work.
- `tests/unsteady-aero.test.js`: static recovery, hysteresis loops, flap-dependent stall, downwash lag.
- `tests/physics-model.test.js`: the Munk moment shifts the neutral point as predicted; the simulated static margin agrees with the builder within 2.5 % MAC.
- `tests/vehicle.test.js`.

## 7. Tilt servos and prop clearance

**Hinge loads (audit F22).** The torque each tilt servo must apply is the Newton–Euler balance of its assembly about the pivot. It includes:
- inertia and gyroscopic terms;
- weight and acceleration of the assembly CM;
- rotor spin and reaction torque;
- the aerodynamic moment about the pivot (rotor thrust and H-force arms, hub moment, tilting strips, attached drag bodies).

**Servo model** (`builder.js` `TILT_SERVO_DEFAULT`, a generic 80 g high-torque HV digital servo):
- 3.43 N·m stall torque, 7.5 rad/s no-load speed and 5 A stall current, all at 7.4 V;
- linkage ratio 1 and efficiency 0.9, i.e. 3.09 N·m stall torque at the hinge;
- a linear torque–speed line, `τ_avail = τ_s (V/V_nom)(1 - ω/ω_nl)`, scaled by linkage ratio and efficiency.

Each step's rate is limited so that the available torque covers the previous step's static load plus `I_k·δ̈`. A load above stall back-drives the servo along the same line. `evaluate().servoLoads` reports the hinge torque, saturation, current and power per servo, and the run summary reports peaks and overload time. Servo power comes from a regulated BEC (battery eliminator circuit), not from the propulsion bus.

**Is the default servo big enough?** The audit review found a 3.3× margin: the peak *sustained* hinge moment of tilt-2p2 was 0.93 N·m over 14 validation cases. The later placement campaign flew far more cases (gusts, faults, wind) and used the per-run *peak* hinge moment. Its 99.9th percentile on the reference design (`ref`, §13.2) is 2.55 N·m on the right tilt servo and 2.07 N·m on the left. With a factor of safety of 1.5, the default servo then has a negative margin of safety: −0.19 against its 3.09 N·m hinge torque, −0.10 against its 3.43 N·m rated torque. A servo of about 3.8–4.3 N·m rated torque would be needed (the lower value ignores the linkage loss). This is preliminary sizing from simulator loads ([placement-study/results/flown-loads.md](placement-study/results/flown-loads.md) §1), not a hardware result.

**Shared (collective) tilt servo (placement study E5).** `rotors.<group>.tilt.shared = true` makes one servo drive both hinges of a mirrored pair through a cross-shaft on the common pitch-hinge line. Both rotors and their assemblies are on that servo, so its hinge load is the sum of both pods' loads and there is no differential tilt. Unless the parameters give the servo's own torque, the builder doubles the default stall torque and current (speed line kept). The cross-shaft adds mass (`CROSS_SHAFT_DEFAULT`: tube, bearings, cranks, field coupling, optional fairing, servo up-size) and drag bodies, and takes part in the clearance sweep. A setting the builder cannot honour (not a mirrored pair, or a roll hinge) is ignored and listed in `derived.buildNotes`. The `collective-shaft` placement variant uses it (§13.2).

**Strike-free tilt ranges (SKY3-012).** Every tilting rotor's servo limits lie inside its strike-free range: the range in which the rotor disc keeps at least 10 mm (`TILT_STRIKE_MARGIN`) from booms, wing, tail, fuselage, gear and the other rotors' pods at every angle. Pod beams and tilt cross-shafts (placement study E2, E5) count as fixed boom-type parts. The range is computed by `tiltClearanceSweep` in 0.5° steps and reported as `model.derived.propClearance.tilt` (per servo and rotor, plus the range common to all tilt servos, `strikeFreeRange`) and `model.derived.propClearance.tiltOk`. The placement variants clip their tilt limits to this range (§13.2).

| Preset | Tilt servo min | Strike angle | Contact angle |
|---|---:|---:|---:|
| tilt-2p2 | -15° | -16° | -19° |
| tilt-tri | -12° | -13° | -15.5° |
| tilt-quad front / rear | -14° / -9° | -14.5° / -9.5° | -17° / -12° |
| osprey, tiltwing-tandem | -15°, -5° (unchanged) | | |

Time beyond the strike angle in flight is an operational-limit violation (`prop-strike`, §12).

Tests: `tests/servo-load.test.js`, `tests/tilt-clearance.test.js`, `tests/builder-placement.test.js` (E2 pod beams, E4 `strikeFreeRange`, E5 shared servo and cross-shaft).

## 8. Ground contact

Code: `physics/ground.js`. Point contacts, spring and damper, flat ground:

```
pen = z_world(point) > 0
N   = max(0, k·pen + c·d(pen)/dt)
F_t = -μ N v_t / max(|v_t|, 0.05 m/s)
```

- Stiffness is set from each contact's static load for 15 mm deflection, with damping ratio 0.6 and `μ = 0.5`.
- The regularised friction lets a parked aircraft creep very slowly.
- Very wide gear at high `μ` needs a larger regularisation speed (see the stability note in the header).
- The contact force jumps at contact onset, so peak gear loads converge only at first order in `dt` (§1).

Tests: `tests/ground.test.js` (force law, static deflection, heave damping, energy, friction stopping distance, tilted touchdown, stability criterion).

## 9. Atmosphere, wind and turbulence

### 9.1 ISA with temperature offset (`core/atmosphere.js`)

Troposphere with a lapse rate of 6.5 K/km, offset so the field temperature equals the chosen value (-10 to +40 °C). Pressure follows the standard barometric law, `ρ = p/RT`, and viscosity follows Sutherland. Density is updated with altitude each step.

### 9.2 Mean wind, Dryden turbulence, gusts (`core/wind.js`, research 02 §8)

- **Mean wind:** `U(h) = U_ref (h/6)^(1/7)`, with the direction given as "from". `U_ref` is the speed at 6 m, so a "6.5 m/s" case has a mean wind of 8.2 m/s at the 30 m transition altitude and 7.7 m/s at the 20 m hover-gust altitude.
- **Turbulence:** Dryden low-altitude model (MIL-F-8785C). `W20` defaults to the mean wind speed (`'auto'`); the named levels are 15, 30 and 45 kt.

```
L_w = h          L_u = h / (0.177 + 0.000823 h)^1.2      (h in ft, clamped 10..1000)
σ_w = 0.1 W20    σ_u = σ_w / (0.177 + 0.000823 h)^0.4
```

At 30 m with `W20 = 6.5 m/s`: `L_u = 152 m`, `L_w = 30 m`, `σ_u = σ_v = 1.12 m/s`, `σ_w = 0.65 m/s`.

- **Discretisation:** the shaping filters are discretised exactly in normalised time, so changing airspeed does not change the variance. The speed used is the vehicle's speed relative to the mean wind (frozen field, at least 1 m/s).
- **Fixed knot clock (audit F04):** the filters advance on a fixed 1 ms clock (`TURB_KNOT_DT`), with five N(0,1) draws per knot in a fixed order and linear interpolation between knots. Turbulence and gusts are sampled at the step midpoint `t + dt/2`. The wind a vehicle sees is therefore the same function of time for any physics step.
- **Gusts:** `v = (A/2)(1 - cos 2πτ/T)`, horizontal or vertical.
- All random streams are seeded (`core/rng.js`), so runs repeat exactly.

Tests: `tests/core.test.js` (ISA, Dryden variance and autocorrelation at two speeds and under varying airspeed, gust shape, RNG), `tests/convergence.test.js` (step-independent wind).

## 10. Faults

Code: `sim/faults.js`. Faults are injected into the plant only. The controller keeps its nominal model, is not told, and sees a fault only through its sensors. No fault detection is added: what happens is what the existing INDI, allocation and quad-chute logic does with it.

- **Rotor faults:** `{rotor, kind: 'fail' | 'degrade', thrustFrac, at}`.
  - `fail` opens the ESC bridge. The rotor then spins down, windmills or folds on its own aerodynamics.
  - `degrade` scales the table's `CT`, `CQ`, `CH` and `CM` (and the stopped-blade coefficients) by `k`.
- **Servo faults (audit F28):** `{servo, kind, at}`.
  - `servo-jam` freezes the servo at its onset position. An optional `offset` (rad, placement study E6) jams it at the onset position plus the offset, clamped to the servo travel: a servo that goes off-trim by a few degrees before it seizes. A jammed shared (collective) tilt servo (§7) freezes both hinges it drives.
  - `servo-slow` scales the slew-rate limit by `rateFrac`.
  - `servo-float` applies to control surfaces only. The surface trails at its zero-hinge-moment angle, `δ = -0.5·ᾱ_local/gain` (floating ratio 0.5), and holds below 15 Pa of strip dynamic pressure. Flutter is not modelled.
- **Trigger:** a time, or a phase plus a delay (optionally the n-th occurrence of the phase).

Tests: `tests/sim-faults.test.js`, `tests/builder-placement.test.js` (E6 jam offset).

## 11. Analyses on the plant

### 11.1 Trim (`analysis/trim.js`, audit F03, G14)

The trim residual is the complete plant force and moment (`physics.evaluate`; the finite-difference Jacobian columns use `physics.wrench`, the same forces without the detail records).

- **Solver:** damped Gauss–Newton with bounds, a trust region and the allocator's active-set WLS step.
- **Converged:** `|ΣF| < 1e-3·W` and `|ΣM| < 1e-3·W·L_ref`, with `L_ref = max(0.3, b/4)`.
- **Feasible** requires all of the following:
  - converged within 3e-3 of `W` and `W·L_ref`;
  - every running rotor below 98 % of its full-throttle thrust, at the local inflow and the loaded bus voltage;
  - every surface inside 98 % of its travel;
  - in fixed-wing mode, the wing not stalled;
  - rotor and electrical equilibrium: every running rotor has `|Ω̇|/Ω ≤ 1e-3 s⁻¹`. A stopped rotor is unilateral; it fails only if windmilling would spin it up to more than 1 % of its full-throttle speed within 1 s. The bus status must be `ok`, `I ≤ IdisCont`, `V ≥ Vcut`, and the power balance must close to 1e-6.
- **Status:** `feasible`, `infeasible` (the binding constraint is named) or `not-converged` (a solver failure, not evidence of infeasibility).
- **Before giving up (G14):** the solver restarts with a quarter-step Jacobian and a longer trust-region ladder, then tries a projected steepest-descent step. Near-stall and VTOL trims use multistart and keep the lowest-power feasible branch; `trimBranches()` reports the distinct solutions found.

### 11.2 Endurance budgets and reserve (`analysis/performance.js`, audit F20)

**Budgets.** The budgets integrate charge and pack temperature with RK4 at constant bus power, using the plant's own pack model and `limitsAt`.
- At every stage they check exhaustion, deliverable power, the loaded-voltage cutoff `Vcut` and the enforced current limit.
- Events are located by bisection.
- Status is `complete`, `infeasible` (the segment and the limit are named) or `partial`. `limitsOk` flags operation above the continuous rating or above 60 °C.

**Reserve.** The reserve is a charge reserve. At touchdown, the charge still deliverable before the landing-hover current reaches `Vcut`, `Q_res = q_cut(P_hover/V_cut, T_td) - q_td`, must be at least `reserveFrac` (0.2, SKY3-001) × the mission's usable charge. It is also reported in hover minutes and Wh.

**Landing state.** The budgets report the landing state (charge, SoC, temperature, voltage) and the static T/W at that state, plain and moment-balanced. SKY3-009a fails below a take-off T/W of 1.8 or a moment-balanced landing T/W of 1.3, and warns below a landing T/W of 1.8.

`missionProfileBudget` books a flown or planned profile against the same engine.

Tests: `tests/trim-equilibrium.test.js`, `tests/trim-robustness.test.js`, `tests/g9-budget-fields.test.js`, `tests/analysis.test.js`.

### 11.3 Finite-wing cross-check and drag budget (audit F14, F17)

**Finite-wing cross-check.** `analysis/liftingline.js` is an independent finite-wing solver: Weissinger's extended lifting line, verified against the elliptic, Jones/Helmbold and Glauert benchmarks. It adds Kroo's fuselage factor `s = 1 - 2(d/b)²` and a viscous drag-due-to-lift bracket `K_v·c_d0·C_L²` with `K_v = 0.2–0.6`.
- At the cruise `C_L`, the strip model's lift slope is about 4 % high and its zero-lift angle agrees within 0.15°.
- Its earlier Oswald factors (0.80 / 0.78) overcharged lift-dependent drag by 5–9 % of wing drag power.
- The calibrated `e` is 0.873 (tilt-2p2), 0.872 (quadplane) and 0.914 (tailsitter). It was adopted as 0.87 / 0.91 (§6.1).
- Details: [verification/lifting-line.md](verification/lifting-line.md).

**Drag budget.** [DRAG_BUDGET.md](DRAG_BUDGET.md) (`scripts/drag-budget.js`) books the trimmed cruise power item by item. Each body, stopped rotor and surface gets:
- its equivalent drag area, drag power and bus-equivalent power, allocated through the rotor and motor/ESC loss chain;
- the re-trimmed cost of removing it;
- its range from the parameter registry.

The budget closes to `P_bus`. On the current code (17 / 17 / 18 m/s, 15 °C):

| | tilt-2p2 | quadplane | tailsitter |
|---|---:|---:|---:|
| Cruise `P_bus` | 222.5 W | 226.9 W | 236.7 W |
| Chain efficiency (propulsive power / `P_bus`) | 0.585 | 0.600 | 0.564 |
| Parasite `CdA_eq` | 165.1 cm² | 186.7 cm² | 154.8 cm² |
| Total `CdA_eq` | 375.5 cm² | 393.7 cm² | 327.3 cm² |
| Bus W per cm², average / marginal | 0.513 / 0.421 | 0.500 / 0.508 | 0.632 / 0.475 |
| Closure | ≤ 2.4e-4 W | | |

Tests: `tests/liftingline.test.js`, `tests/uncertainty.test.js` (budget closure).

### 11.4 Control-authority screen (audit F16)

`analysis/authority.js` (`scripts/authority.js`, output in [verification/control-authority.md](verification/control-authority.md), generated on 2026-12-23; a re-run on `4fc7756` reproduces it exactly) asks what a converged trim does not answer: is there enough control authority left?

**Points screened:**
- hover: nominal, +15 % mass, and -10 °C at SOC 0.2;
- the transition corridor every 1 m/s along the schedule (quasi-steady accelerating trims with a d'Alembert force);
- airplane mode at 0.9 / 1.0 / 1.2 `V_c`.

**What is computed** at each point:
- The attainable extra roll, pitch and yaw moment for each sign, and the collective margin.
- They come from a bounded nonlinear least-squares solve on the full plant that holds the other moments and the allocator-regulated force rows (±0.05 W).
- The solve respects the rotor limits at the loaded bus voltage, the pack power limit, governor sustainability, surface limits and the controller's tilt band.

**Requirement:**
- The margin required on each axis is the common `DEFAULT_CONTROL` attitude-loop floor at a 5° error, plus the quasi-steady SKY3-008/009 gust moment.
- A fraction below 1 is insufficient and below 1.5 is limited.
- Hover collective must be at least 0.8 g.

The screen also gives approximate open-loop modes from a finite-difference linearisation about the hover and cruise trims, checked against the nonlinear plant in the time domain. It screens authority and clearly unstable modes; it is not a stability proof, and it inherits every plant approximation.

Tests: `tests/authority.test.js`.

### 11.5 Parameter registry and uncertainty study (audit F26)

[PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md) lists every uncertain input with its provenance, distribution and correlation scope: 42 entries and 81 sampled dimensions (20 shared, 34 per design, 27 per component). Scope can be shared, per design or per component, so designs using the same hardware vary together. `ops.extraHover` is a sensitivity only, not sampled (D-G2).

`scripts/uncertainty-study.js` propagates the inputs by seeded Latin-hypercube sampling with common random numbers across the designs. It reports:
- paired differences with 90 % intervals;
- P(rank 1) and P(requirement met);
- rank-based attribution.

A comparison whose 90 % interval contains zero is reported as **inconclusive** and must not be presented as a ranking. Method and caveats are in [uncertainty/README.md](uncertainty/README.md); results in [uncertainty/results.md](uncertainty/results.md).

**Placement-study scope.** The motor-placement study (§13.2) adds `PLACEMENT_REGISTRY` (7 more entries in `analysis/uncertainty.js`, listed in the placement section of [PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md)), for example the boom download in the rotor wake (`drag.boomDownload`) and pusher wake ingestion (`placement.pusherWake`). Its plan has 65 sampled dimensions (21 shared, 13 per component, 12 per design, 19 per placement) over the 11 placement designs. It is run by `node scripts/placement-campaign.js --uncertainty-run`; results are in [placement-study/results/](placement-study/results/).

## 12. Run status, limits and scoring

Code: `sim/simulator.js` (`resultChecks`, `resultStatus`, `scoreRun`, `domainRobustVerdict`, `statusCounts`, `RESULT_LIMITS`), `scripts/validate.js` (`evaluateRun`, `LIMITS`). Audit F29; decisions D-G1 and D-G1b.

**Integrity checks.**
- Every physics step checks that every state component is finite, that the quaternion norm is within 1e-6 of 1, that rotor speeds are non-negative, that servos are inside their travel and that the pack temperature is physical.
- Every control tick checks forces, moments, rotor loads and bus V, I and P.
- The first violation stops the run at the last finite state with status `numerical-failure`. A NaN can therefore no longer end as a plausible crash, or as a NaN energy inside a pass.

**Exposure reported in the summary:**
- load factor from the step-mean specific force, body rates and rotor speeds;
- battery limit exposure: longest contiguous time above the continuous rating, time at the 2.5 V/cell floor, longest time below the 3.0 V cutoff, pack temperature range, brownouts;
- tilt-servo hinge loads and overload time;
- time beyond the strike-free tilt range;
- the bus-solver residual;
- rotor-model validity exposure in weight-seconds (§3.5).

**Status.** Each run gets one status, with every reason listed:

```
numerical-failure > solver-nonconvergence > invalid-model-domain > mission-fail > operational-limit-violation > pass
```

The first three mean the simulated result is not a valid prediction. The thresholds were fixed before any result was inspected:

| Gate | Category | Threshold |
|---|---|---|
| quaternion norm, servo travel, pack temperature physical | numerical | 1e-6; inside travel; -100…300 °C |
| bus power-balance residual / load | solver | 1e-6 |
| rotor-solver flags on loaded rotors | solver | 0 weight-s |
| rotor off-table (lifting rotors only) | model domain | 1.0 weight-s |
| vortex ring, time-averaged (below) | model domain | 1.0 weight-s |
| windmill branch (negative thrust) | model domain | 1.0 weight-s |
| tip Mach > 0.70 | model domain | 1.0 weight-s |
| over-current episode (above `IdisCont`) | operational limit | 10 s |
| time at the 2.5 V/cell floor | operational limit | 0 s |
| cutoff episode (below 3.0 V/cell) | operational limit | 1.0 s |
| pack temperature | operational limit | -40…60 °C |
| brownouts | operational limit | 0 |
| tilt-servo overload | operational limit | 0.1 s |
| prop strike (beyond the strike-free tilt range) | operational limit | 0 s |

Parked or stopped rotors on their stopped-blade model are drag, not an extrapolated lifting rotor. Their off-table exposure (`offTableStoppedBladeWs`) is reported but not gated.

**Vortex-ring gate (D-G1b).** A vortex ring is an accumulation of wake vorticity that builds up over many revolutions before it breaks away. The gate therefore uses the descent ratio averaged over a cited wake build-up time, not the instantaneous flag:
- **Averaging window:** the last `VRS_WAKE_REVS` = 20 rotor revolutions (at most 2 s). Stack, Caradonna & Savaş, JAHS 50(3), 2005, doi:10.4050/1.3092864, observed 20–50 revolutions; Johnson, NASA/TP-2005-213477; Ahlin & Brown.
- **Descent ratio:** `ΣV_c / Σv_h` over that window, gated inside the same band as the instantaneous flag.
- **Diagnostics, not gated:** a 50-revolution window, the instantaneous exposure, the minimum descent ratio and the Johnson-type core `(-1.5, -0.45)`. The core values are taken from secondary sources. All are in `summary.rotorValidity.vrsAveraged`.
- **Landing descent** stays 1 m/s for every design.

**Scoring (D-G1).** Campaigns and the trade study score on `missionPass` with these rules:
- **Limit violations:** an operational-limit violation (battery current, voltage, charge or temperature limits, brownout, servo overload, prop strike) or the structural load-factor check is **not** a pass.
- **DOMAIN-only runs** (model domain the only failed gate) are scored on the mission criteria.
- **Robustness of decision rows:** every decision row must hold with DOMAIN-only runs counted both as pass and as fail (`domainRobustVerdict`); otherwise it reads "not established (model domain)".
- **Pre-registered rows:** status counts, limit exposure and VRS exposure.

**Provenance.** Every generated result records git commit, code hash, `dt`, controller rate, seeds and command line. `node scripts/validate.js --check` exits 3 when a stored result is stale relative to the current code. On `4fc7756` it does exit 3 for `docs/validation/mission-matrix.json` and `robustness-seeds.json`: the placement-study changes touched files inside their code hash (`aero.js`, `model.js`, `rotor.js`, `faults.js`, `simulator.js`, `builder.js`, `placements.js`, `presets.js`). Every new switch is off by default, and the golden spot check in `tests/integration.test.js` still matches the stored matrix, so the stored validation results still describe the seven presets. Regenerate them ([VALIDATION.md](VALIDATION.md)) to clear the flag.

Tests: `tests/result-status.test.js`, `tests/scoring-vrs.test.js`.

## 13. Where the vehicle numbers come from

`vehicle/builder.js` turns preset parameters into the physics model. Areal and linear structural densities, component masses and drag areas are rules of thumb (research 05 and 06), not measurements of Sky 3-1 hardware. Weigh real parts and re-enter them before trusting mass, CG or endurance.

| Preset | MTOW kg | Wing area m² | Span m | 1-g stall speed at sea level, m/s | Static margin (cruise pose) | Rotors |
|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | 8.14 | 0.699 | 2.5 | 12.3 | 15.3 % | 4 |
| osprey | 8.08 | 0.704 | 2.4 | 12.2 | 18.9 % | 2 |
| quadplane | 8.16 | 0.699 | 2.5 | 12.3 | 14.0 % | 5 |
| tilt-tri | 8.07 | 0.699 | 2.5 | 12.2 | 16.8 % | 3 |
| tailsitter-quad | 7.32 | 0.687 | 2.1 | 13.8 | 7.2 % | 4 |
| tiltwing-tandem | 8.47 | 0.758 | 1.9 | 12.0 | 19.3 % | 4 |
| tilt-quad | 8.63 | 0.699 | 2.5 | 12.6 | 14.9 % | 4 |

The 1-g stall speed is the builder's clean estimate, `sqrt(2W/(ρ0 S CLmax))`, with the 2-D airfoil `clmax` as the wing `CLmax`. The trim stall speed (`performance.js` `vStall`) is a different quantity: the lowest airspeed with a feasible wing-borne trim of the full plant, with surfaces, tail and body forces included. It is 11.4 / 11.6 / 13.1 m/s for tilt-2p2, quadplane and tailsitter. Use the trim value for operating speeds and the builder value only as a reference.

Any preset id can carry a motor-placement variant of tilt-2p2 after an `@`, for example `getPreset('tilt-2p2@wingtip-tilt')` (§13.2).

### 13.1 Best-estimate parameter set (D-G2)

[PARAMETER_SET.md](PARAMETER_SET.md) records the single best-estimate parameter set used for the updated design comparison:
- Oswald `e` 0.87 on the main wing and 0.91 on the tailsitter wing;
- battery-position CG re-balance, with no re-sizing;
- motor winding resistances per §4;
- fully turbulent body skin friction;
- `ops.extraHover` as a sensitivity only.

Computed (trim and budget, not flown) at 15 °C:

| | tilt-2p2 | quadplane | tailsitter-quad |
|---|---:|---:|---:|
| MTOW | 8.143 kg | 8.160 kg | 7.318 kg |
| Hover / cruise bus power | 1117 / 222.5 W | 1060 / 226.9 W | 980 / 236.7 W |
| Reference-mission energy | 188.0 Wh | 190.2 Wh | 196.7 Wh |
| Endurance (budget) | 65.8 min | 65.4 min | 63.7 min |
| Static T/W, plain / moment-balanced / cold | 1.829 / 1.705 / 1.479 | 1.756 / 1.737 / 1.486 | 1.770 / 1.696 / 1.521 |
| Landing T/W, plain / moment-balanced | 1.745 / 1.626 | 1.672 / 1.654 | 1.683 / 1.612 |
| Reserve at touchdown (hover minutes) | 3.14 | 3.34 | 3.66 |
| SKY3-009a | warn (landing T/W < 1.8) | fail (take-off 1.756) | fail (take-off 1.770) |

The tailsitter verdict assumes faired gear (about 0.0025 m²). The break-even gear drag area is 0.0053 m² against tilt-2p2 and 0.0042 m² against the quadplane. Flown results with these parameters are in [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md), which is written by the campaign. [DESIGN_COMPARISON_REPORT.md](DESIGN_COMPARISON_REPORT.md) is the pre-audit record.

### 13.2 Motor-placement variants of tilt-2p2

`vehicle/placements.js` defines the designs of the motor-placement study ([MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md); pre-registered plan in [placement-study/PLAN.md](placement-study/PLAN.md)). Each one is the current tilt-2p2 preset with a few parameter changes. Load one with `getPreset('tilt-2p2@<id>')`, or pick it in the browser.

| Id | Change from the reference |
|---|---|
| `ref` | none (the reference, with the study-wide settings below) |
| `wingtip-tilt` | front tilt pods at the wingtips on pod beams |
| `wide-booms` | booms at y 0.55 m instead of 0.41 m |
| `long-front-arm` | front tilt pivots at x 0.80 m instead of 0.70 m |
| `short-pods` | front tilt pivots at x 0.59 m, with 18x11 folding front props |
| `underslung-lift` | rear motors hang inverted under the booms |
| `canted-lift` | rear lift rotors canted to help yaw |
| `low-boom` | booms 50 mm lower, so the whole tilt range is strike-free |
| `swap-pusher` | tilting pair at the rear as pushers, fixed lift pair at the front, conventional tail on a central tail boom |
| `tailboom-bars` | short rotor bars plus one central tail boom and a conventional tail |
| `collective-shaft` | one servo tilts both front pods through a cross-shaft (§7), with canted rotors for hover yaw |

`PLACEMENT_SENSITIVITY_IDS` adds sensitivity cases (for example `ref-asbuilt`, `outer-wing-tilt`, `wide-booms-cs110`, `short-pods-16x10`, `prop-18x11-x070`, `canted-lift-5/8/12`, `swap-pusher-b`).

**What the builder needed for them.** Every switch defaults to the old behaviour, so the seven original presets are unchanged:
- `structure.boomDragSegment` (E1): tubes as short drag segments, so each piece sees its own rotor wash (§6.5). The study uses 0.05 m on all 11 designs (`STUDY_BOOM_DRAG_SEGMENT`).
- `rotors.<group>.mount` (`'wingtip'`, `'wing'`), `podBeam` (E2), `pusher`, `cant`; `booms.xFront` (E3); `tailBoom.enabled` (E8).
- `rotors.<group>.tilt.shared` and `crossShaft` (E5, §7); `servo-jam` `offset` (E6, §10).
- `aero.slipstreamSwirl` (E10, §3.6), off by default and a sensitivity only.
- Structure hooks from the preliminary sizing in `analysis/structures.js` (E11): `structure.wingFactor`, `mass.harnessDelta` / `harnessX`, `mass.tubeDelta` / `tubeX`. This is preliminary sizing, not structural substantiation (audit F27); see [placement-study/structures.md](placement-study/structures.md) and [placement-study/manufacturability.md](placement-study/manufacturability.md).

**Not the same numbers as the three-design comparison.** The placement `ref` design is tilt-2p2 with segmented tubes, so its trim hover power is about 2.9 % higher and its reference-mission energy about 0.2 % higher than the plain `tilt-2p2` preset of §13.1. Compare placement variants with `ref`, not with the three-design results.

**Frozen rule results.** Each variant stores plain numbers from three rules, so no solver runs at load time: the battery (and if needed payload) position that restores the reference CG (R-CG), the tail size that restores the reference tail volumes (R-TAIL), and the tilt-servo limits clipped to the strike-free range (F7, §7). `tests/placements.test.js` re-runs the rules and fails if the stored numbers are stale. The builder switches are tested in `tests/builder-placement.test.js` (each one off builds the model bit-identically) and the sizing in `tests/structures.test.js`.

Results and verdicts: [placement-study/results/](placement-study/results/) (the swirl defect and its fix: [swirl-fix.md](placement-study/results/swirl-fix.md)).

## 14. Fidelity and limitations

**Opt-in models outside the stored results.** A lumped thermal network for windings, stators, ESCs, battery and bay (`src/physics/thermal.js`) and a flown-loads monitor (`src/analysis/flownLoads.js`) can be switched on per run (`thermal`, `loads`); with `couplePack` (default) the thermal pack temperature feeds back into the battery model. Both are off in every preset and study, and their coefficients are uncalibrated estimates. See [AUTONOMY_SIM.md](AUTONOMY_SIM.md) §6–§7.

**Modelled since the audit.** These were listed as missing before:
- dynamic stall and downwash lag;
- flap-dependent stall;
- moving CG and inertia with tilt, including the nacelles' own angular momentum;
- tilting nacelle drag;
- tilt-servo hinge loads and torque limits;
- the coupled bus solve with enforced battery limits;
- motor and servo fault injection;
- step-independent turbulence;
- result gating;
- placement-study additions: segmented tube drag, pod beams, shared tilt servos, the optional slipstream swirl (§3.6, §13.2).

**Still not modelled:**

| Area | Not modelled | Likely effect |
|---|---|---|
| Structure | flexibility, boom bending, vibration loads, fatigue (vibration exists only as sensor noise); servo backlash and compliance. `analysis/structures.js` gives preliminary sizing only (placement study E11), not substantiation (audit F27) | resonance and fatigue risks are invisible, especially for large hub moments (osprey) |
| Wing aero | spanwise flow and lifting-line load distribution in the flight model (the lifting line is a cross-check only; roll damping and aileron power are about 19 % high at AR 8); circulation lag, added mass, vortex lift | transition and roll response are somewhat optimistic |
| Flaps | do not use a flap to model an all-moving surface | |
| Fuselage and nacelles | fuselage potential lift and side force (only per-axis cross-flow drag and the Munk couple) | |
| Rotors | rotor–rotor and wing-to-rotor interference (a pusher does not ingest the wing or boom wake; registry `placement.pusherWake`), blade flapping, compressibility (gated at tip Mach 0.70 instead), dynamic inflow, Reynolds variation within a table; wake swirl only as the optional E10 sensitivity (§3.6) | multi-rotor losses are optimistic |
| Vortex ring state | only a mean empirical curve; no thrust fluctuation (time spent in it is gated, §12) | fast vertical descent looks safer than it is; the gate keeps such runs out of the pass count |
| Stopped rotors | parking azimuth averaged (no "aligned" drag benefit) | |
| Electrical | winding inductance, motor and ESC temperature, battery RC transients, ageing, cell imbalance; no pulse rating for the P45B (the enforced limit equals the continuous rating) | high-current sag timing and overheating are not captured |
| Environment | uniform wind over the whole airframe (no rotational gusts), no terrain or building wake, no wing ground effect, no rain or icing | gust response is optimistic for large spans |
| Faults | no sensor-loss injection; no flutter of a floating surface; `servo-float` only on control surfaces | |
| Ground | Kelvin–Voigt contacts with regularised friction | peak gear load is a first-order estimate |

**Hardware data that would settle the largest uncertainties** (audit experiment table; priorities in [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md)):
- **Thrust stand:** the chosen props on the chosen motors and ESCs, static and in axial flow. This calibrates the rotor tables (section data are calibrated defaults, checked to ±15 % against published static data), `Rm`, `I0` and the governor time constant.
- **Wind tunnel or a towed rig:** installed drag of fuselage, nacelles, gear and stopped or folded props, wing polar and flap effectiveness, and the downwash at the tail.
- **Pack tests:** capacity, DCR versus temperature and charge, a pulse rating, and the thermal `hA`.
- **Bill of materials and weighing:** component masses, CG and inertia.
- **Structural tests:** boom and wing stiffness, tilt-mechanism backlash and torque, and servo stall torque under load.

Changing only prop pitch moves reference-mission energy noticeably (see "Prop-pitch matching" in `trade-study/results.md`). Bench-test the chosen props before fixing the power budget.

### What these limits mean for the configuration comparison

With the best-estimate parameter set (§13.1), the three lowest-energy designs remain close: 188.0, 190.2 and 196.7 Wh for tilt-2p2, quadplane and tailsitter. That is +1.2 % and +4.7 % relative to tilt-2p2. Cruise dominates the mission energy.
- **tilt-2p2 vs quadplane:** the gap is 2.2 Wh. That is smaller than the single-design drag shifts considered and declined in the parameter review ([PARAMETER_SET.md](PARAMETER_SET.md)), so a modest design-specific drag error would close it.
- **Tailsitter:** its position depends on the gear condition (faired gear assumed, §13.1).

Several errors affect one design more than another, which an all-designs-at-once sensitivity cannot test:
- **Stopped-rotor drag:** the parking azimuth is averaged, so a rotor that stops aligned with the flow gets no drag credit. In cruise the quadplane carries four stopped, non-folding lift rotors, tilt-2p2 two, and the tailsitter two folded props.
- **Interference:** rotors do not see each other's wakes or the wing's upwash (rotor wakes on the wing are modelled, §3.3). The designs differ in rotor count and placement, so this error is design-specific.
- **Rotor data:** checked against published static data only to ±15 %.
- **Prop selection:** a pitch change alone moved the pre-audit mission energy by about 3–6 % (`trade-study/results.md`, prop-pitch matching).

The uncertainty study (§11.5) propagates these inputs with correlated sampling. A paired difference whose 90 % interval contains zero is inconclusive and is not a ranking; see [uncertainty/results.md](uncertainty/results.md) and the updated comparison report ([DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md)). For the tilt-2p2 placement variants the same rule applies; see [MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md). Flown missions confirm the method against this model, not the model itself. Bench data for the chosen props, and flight data, would settle the order. Until then, choosing between these designs is a team decision that should weigh this uncertainty; the model's ranking alone does not settle it.
