# Plant physics

What the simulator's "true aircraft" is made of: every model in `src/core` and `src/physics`, its key equations and parameters, where they come from, and how it is tested. The flight controller and sensors are in [CONTROL.md](CONTROL.md). Interfaces are in [SPEC.md](SPEC.md); where SPEC and code differ, this document follows the code.

Run all tests with `npm test`. The source headers of each file hold longer derivations.

**Read this first:** nothing here has been validated against flight data or a wind tunnel of this aircraft. The checks are analytic (conservation laws, momentum theory, textbook formulas) and, for props and motors, published manufacturer / UIUC values as recorded in `docs/research/01-rotor-motor-battery.md`.

## Contents

1. [Frames, state and integration](#1-frames-state-and-integration)
2. [Rigid body and gyroscopics](#2-rigid-body-and-gyroscopics)
3. [Rotors](#3-rotors)
4. [Motor and ESC](#4-motor-and-esc)
5. [Battery](#5-battery)
6. [Lifting surfaces and bodies](#6-lifting-surfaces-and-bodies)
7. [Ground contact](#7-ground-contact)
8. [Atmosphere, wind and turbulence](#8-atmosphere-wind-and-turbulence)
9. [Where the vehicle numbers come from](#9-where-the-vehicle-numbers-come-from)
10. [Fidelity and limitations](#10-fidelity-and-limitations)

## 1. Frames, state and integration

| Item | Convention |
|---|---|
| Units | SI (rad, rad/s) |
| World | NED, flat ground at `z = 0`, altitude `h = -z` |
| Body | FRD, origin at the centre of gravity (CG) |
| Datum (preset data) | FRD axes, origin at the front wing root quarter-chord; `p_body = p_datum - cg_datum` |
| Quaternion | `[w,x,y,z]`, body to world |
| Gravity | `G0 = 9.80665 m/s²` |
| Rotor | thrust axis `a` (body unit vector), spin `s = ±1`; angular velocity `s·Ω·a` |
| Servo | angle `δ` about a hinge; all tilts and control surfaces are servos |

- **State** (integrated by RK4): position, velocity, quaternion, body rates, one speed per rotor, used charge (Ah), used energy (J), battery pack temperature.
- **Step:** physics `dt = 2 ms` (500 Hz), controller every second step (250 Hz), log at 50 Hz. RK4 is in `core/integrator.js`; the quaternion is re-normalised after each step.
- **Servos** advance once per physics step, outside RK4: first-order lag `τ`, then rate limit, then end stops. Inside the RK4 step the angle moves linearly from old to new value, so geometry, aero forces and the tilt gyroscopic term agree at every stage. Control surfaces: `τ = 0.03 s`, 400 °/s. Tilt servos are per preset (for example 90 °/s on tilt-2p2, 60 °/s on osprey, 45 °/s on the tilt-wing).

Code: `physics/model.js`, `core/math.js`. Tests: `tests/math.test.js` (rotations), `tests/core.test.js` (RK4 is 4th order).

## 2. Rigid body and gyroscopics

```
m dv/dt        = R(q) F_b + m g e_z
I dω/dt        = M_b - ω × (I ω + h_rot) - Σ s_i J_i Ω_i (da_i/dt)
h_rot          = Σ s_i J_i Ω_i a_i
dq/dt          = ½ q ⊗ [0, ω]
J_i dΩ_i/dt    = Q_motor,i - Q_aero,i
```

`M_b` contains:

- rotor thrust and in-plane H-force with their moment arms;
- rotor hub moments (advancing side lifts more);
- rotor reaction torque on the airframe, `-s (Q_aero + J dΩ/dt) a`;
- tilt gyroscopic reaction, `da/dt = (dδ/dt) k × a` for hinge axis `k`;
- lifting-surface strips, drag bodies, the fuselage Munk moment and landing-gear contact.

`J` (prop plus motor bell) is a preset value per prop, from 4.1e-4 to 3.5e-3 kg·m². The inertia tensor `I` and CG come from the component mass breakdown (`vehicle/massprops.js`) with tilting parts frozen at `δ = 0`.

The accelerometer "specific force" is `F_b / m` (all non-gravity forces).

Tests (`tests/physics-model.test.js`): `|H_world|` conserved with rotors spinning up and down and servos tilting; gyrostat precession with energy conserved; assembly of `M_body` from hub forces, hub moments and reaction torques.

## 3. Rotors

Code: `physics/rotor.js` (aerodynamics), `physics/propulsion.js` (operating points). Source: research 01.

### 3.1 Blade-element / momentum tables

Each distinct rotor geometry gets a table built once and cached. It is indexed by axial inflow `λc = V_ax/(ΩR)` and advance ratio `μ = V_ip/(ΩR)`:

```
T = CT ρA(ΩR)²    Q = CQ ρA(ΩR)² R    H = CH ρA(ΩR)²    M_hub = CM ρA(ΩR)² R    A = πR²
```

- **Grid:** `λc` from -0.30 to 3.0 (non-uniform), `μ` from 0 to 0.90. Bilinear lookup.
- **Integration:** annular blade elements, 16 Gauss points on `r/R` in [0.15, 1], azimuth average, Prandtl tip loss, each annulus solved for its own induced velocity.
- **Section:** pitch `θ(r) = atan(P / 2πr)`. Attached `Cl = Clα(α - α0)`, `Cd = cd0 + cd2(Cl - 0.3)²`, blended over ±180° into a flat plate with `cd90 = 1.6` (sigmoid sharpness 15 /rad, peak `Cl = 1.35`).
- **Defaults:** `Clα = 6.2 /rad`, `α0 = -4°`; `cd0` 0.0213 (carbon) or 0.0257 (APC-E) at Re 1e5, scaled by `Re^-0.3` for blade size; `cd2` 0.05 / 0.07.
- **Inflow:** Glauert in climb and forward flight. In axial descent an empirical vortex-ring curve (Leishman) is used, faded out by `μ/λh = 1.5`.
- **Wake induced velocity** `vi` uses the disk-equivalent inflow, so hover `vi = sqrt(T / 2ρA)`.

Run-time outputs: thrust along the axis, H-force opposing the in-plane velocity, shaft torque, hub moment, induced velocity and wake direction.

### 3.2 Stopped, windmilling and folding props

- Outside the table, or as `Ω → 0`, loads blend smoothly into a stopped-blade strip model using the same section polar.
- **Folding props** blend into the drag of two folded blades, `F = -½ρ|V| V · CdA_f`, with no torque. The blend weight is `smoothstep(0, 0.5, V_ax/|V|) · (1 - smoothstep(0, 40 rad/s, Ω))`: full fold needs forward axial flow within 60° of the axis and a nearly stopped rotor, and there is no fold in edgewise or reverse flow. `CdA_f` comes from blade planform and turbulent flat-plate skin friction. Computed from the module: 3.5–3.7e-4 m² for the 18″ folding props, 2.9e-4 m² for the 16″ and 6.6e-4 m² for the 26″.
- Nacelle and hub drag is a separate drag body (section 6).

### 3.3 Oblique flow and wake

The wake is a skewed stream tube swept from the disk along the convection direction `-V_hub - vi·a`:

- induced velocity `vi (1 + d/sqrt(R² + d²))` at wake distance `d`;
- radius contracts by mass conservation, including axial freestream;
- soft radial edge, faded between `5R` and `8R`.

Strips and drag bodies inside a wake see this extra velocity. This produces hover download, blown elevons and tilt-wing slipstream. Rotors do **not** see each other's wakes.

### 3.4 Ground effect

Cheeseman–Bennett image model, applied to upward-thrusting rotors:

```
ρ_g = (R / 4z)² · vi² / (vi² + V_ip²)
```

`ρ_g` is the fractional reduction of disk inflow. `z` is the hub distance to ground along the axis, clamped to at least `0.5R`; the effect fades out from `3R` to `4R`. It is applied at constant RPM by re-entering the table at the reduced inflow. The controller's rotor model does not include it.

Tests: `tests/rotor.test.js` (grid and build time, hover momentum theory, vortex-ring curve points, APC-E / T-Motor static data ±15 %, density scaling, edgewise thrust rise, dense continuity sweep, windmilling, ground effect, wake geometry, folding continuity, interpolation error, `omegaForThrust` inversion), `tests/propulsion.test.js`, `tests/physics-model.test.js`.

## 4. Motor and ESC

Code: `physics/motor.js`. Source: research 01 §4.

```
Kt = 60 / (2π Kv)
I  = (V - Ω Kt) / Rm            clamped to [-I_brake, Imax]
Qm = Kt (I - I0 · sgn Ω)
```

**ESC governor** (closed-loop RPM command):

```
I_req = Q_load/Kt + I0 + J (Ω_cmd - Ω) / (Kt τ)
V     = Ω Kt + I_req Rm          clamped to [0, V_bus]
```

While unsaturated this gives first-order speed response with `τ = J Rm / Kt²` clamped to 20–120 ms (25–67 ms across the presets).

- **Braking and regeneration:** deceleration and commanded stop use active current braking toward zero. While `V > 0` the energy returns to the pack; at `V = 0` it is dissipated in the windings.
- **Bus power:** `V·I/η` when drawing, `V·I·η` when regenerating, `η_ESC = 0.95`.
- Optional per rotor: `escBrake` = `'hold'`, `'short'` or `false` (free-wheel).

| Motor (`vehicle/presets.js`) | Kv rpm/V | Rm Ω | I0 A | Imax A | mass kg |
|---|---:|---:|---:|---:|---:|
| MN501-S KV300 | 300 | 0.045 | 1.0 | 40 | 0.170 |
| MN501-S KV360 | 360 | 0.031 | 1.2 | 45 | 0.170 |
| MN505-S KV320 | 320 | 0.038 | 1.8 | 55 | 0.225 |
| U8 II KV190 | 190 | 0.048 | 1.0 | 55 | 0.277 |
| AT3520 KV550 | 550 | 0.031 | 1.5 | 60 | 0.221 |

Values are from research 05 §4 / 01 §4.2. `I0` is mostly an estimate, and the U8 II current rating is assumed.

Tests: `tests/motor.test.js` (no-load speed, stall current, efficiency below 1, motor+prop static points ±15 %, governor time constant, saturation, braking, regeneration sign), `tests/propulsion.test.js` (power balance through governor, motor and rotor to <0.5 %; folding props stop under braking up to 26 m/s).

## 5. Battery

Code: `physics/battery.js`. Source: research 01 §5.

```
V_term = S · OCV(SoC) - I · R_pack                 R_pack = (S/P) R_cell + 3 mΩ
R_cell = R25 · exp[B (1/T - 1/298.15)] · f_SoC     B = 2000 K
SoC    = 1 - usedAh / capacity(T)
C_th dT/dt = I² (S/P) R_cell - hA (T - T_amb)
```

- **OCV:** 15-point tables for 21700 Li-ion and LiPo.
- **`f_SoC`:** rises to 2.5 at empty, 1.1 at full.
- **Capacity vs temperature:** 0.90 at -10 °C, 0.95 at 0 °C, 1.00 at 25 °C, 1.01 at 40 °C.
- **Bus voltage** is solved consistently with total electrical power including avionics: `V = ½ (OCV + sqrt(OCV² - 4 P R_pack))`. Beyond the maximum-power point, `V = OCV/2`.

tilt-2p2 pack (6S4P Molicel P45B), computed from the module:

| Quantity | Value |
|---|---|
| Label energy | 388.8 Wh |
| Usable to 3.0 V/cell at 1C, pack held at 25 °C / -10 °C | 377.5 / 316.0 Wh |
| `R_pack` at 50 % SoC, 25 °C | 25.5 mΩ |
| Resistance factor at -10 °C | 2.44 |
| Heat capacity / cooling `hA` | 1.78 kJ/K / 0.93 W/K |
| Continuous current rating | 180 A (reported when exceeded, not enforced) |

The cooling coefficient (`h = 15 W/m²K`) is an assumption. The trade study shows that two designs' -10 °C pre-warmed endurance verdict (SKY3-008, 45 min) depends on it: osprey 42.9 / 45.2 / 46.9 min and tiltwing-tandem 44.98 / 47.1 / 48.7 min at `hA` ×1 / ×0.5 / ×0.25 (`trade-study/results.md`).

Tests: `tests/battery.test.js` (OCV tables, label energy, cold derate and resistance, sag, worked example, thermal), `tests/physics-model.test.js` (temperature as a state, regeneration charges the pack).

## 6. Lifting surfaces and bodies

Code: `physics/aero.js`, geometry built by `vehicle/builder.js`. Source: research 02.

### 6.1 Strip theory, ±180° angle of attack

Each surface is split into spanwise strips (30–56 strips per preset in total). Per strip:

```
V = v_cg + ω × r - wind - rotor_wash(r)
u = V·x̂ ,  w = V·ẑ ,  α = atan2(w, u) ,  q = ½ρ(u² + w²) η
F = q S (CL l̂ + CD d̂) ,   M = r × F + q S c Cm ŷ
```

The spanwise velocity component is discarded. `ω × r` gives roll and pitch damping without extra derivatives.

Coefficients use the Beard–McLain sigmoid (`M = 40 /rad`) to blend two branches:

| Branch | Lift | Drag | Moment |
|---|---|---|---|
| Attached | `cl0 + CLα(α + τδ)` | `cd0 + ΔCD_flap + CL²/(π e AR)` | `cm0 - k_m τδ` |
| Separated / reversed | `CN cos α` | `CN sin α` + friction | `-CN (x_cp - 0.25)` |

```
CN   = cd90 sin α / (0.56 + 0.44 |sin α|)      cd90 = 2.0 - 0.82(1 - e^(-17/AR))
x_cp = 0.325 + 0.35 |α|/π
```

- **3-D lift slope:** Helmbold/DATCOM. **Oswald `e`:** the preset value (wings 0.80, tailsitter wing 0.78) or the builder's fixed tail values (0.75–0.80). `aero.js` also exports a Raymer fit (`oswaldEfficiency`), but the builder does not use it. **Stall angle:** chosen so the blended curve peaks at `clmaxFactor × 2-D clmax × cos(sweep)` (`clmaxFactor` 0.92 on the SD7062 wings, 0.90 on the tailsitter wing and on tails).
- **Airfoils** (2-D data at Re ≈ 3e5): SD7062 (`cl0 0.42, clmax 1.35`; main and tandem wings), MH45 (tailsitter flying wing), NACA 0009 (tails and fins).

### 6.2 Flaps

`τ = (0.7 + 0.3E) τ_thin(E)` for flap chord fraction `E`. Large deflections saturate smoothly (DATCOM `K'` fit), flap drag starts near 10° (Raymer), and a stalled flap still shifts and shortens the flat plate (this reduces hover download with drooped flaperons).

### 6.3 Downwash

Aft surfaces see the free stream rotated by `ε = (1 - σ_wing)(ε0 + (dε/dα) α_wing)`. The gradient is the DATCOM near-field formula, capped at the elliptic far-field value `2 CLα/(π AR)`. The resulting `dε/dα` is 0.247 (tilt-wing rear wing) to 0.310 (tilt-2p2 tail), below the cap in every preset (for example, 0.33 for the main 2.5 m wing). The tailsitter flying wing has no aft surface with downwash. No time lag.

### 6.4 Drag bodies and Munk moment

Fuselage, booms, nacelles, gear and miscellaneous items are point drag areas:

```
F_i = -½ρ |V| CdA_i V_i        (per body axis i)
```

The fuselage also carries the free (Munk) moment, which is destabilising:

```
M_pitch = +½ρ K_pitch Vx Vz          M_yaw = -½ρ K_yaw Vx Vy
```

The pitch coefficient is the same Gilruth term used in the builder's neutral-point estimate. The yaw coefficient is Raymer eq. 16.48. Drag build-up is from research 06 §4 with 1.10 interference.

Tests: `tests/aero.test.js` (formula limits, continuity over ±180°, rectangular-wing lift and induced drag within 2 %, roll and pitch damping signs and magnitudes, weathercock stability, flap increments, downwash, rotor wash download, tilt-wing pose, lift does no work), `tests/physics-model.test.js` (Munk moment shifts the neutral point as predicted; simulated static margin agrees with the builder within 2.5 % MAC), `tests/vehicle.test.js`.

## 7. Ground contact

Code: `physics/ground.js`. Point contacts, spring and damper, flat ground:

```
pen = z_world(point) > 0
N   = max(0, k·pen + c·d(pen)/dt)
F_t = -μ N v_t / max(|v_t|, 0.05 m/s)
```

Stiffness is set from each contact's static load for 15 mm deflection, damping ratio 0.6, `μ = 0.5`. The regularised friction means a parked aircraft can creep very slowly, and very wide gear at high `μ` needs a larger regularisation speed (see the header stability note).

Tests: `tests/ground.test.js` (force law, static deflection, heave damping, energy, friction stopping distance, tilted touchdown, stability criterion).

## 8. Atmosphere, wind and turbulence

### 8.1 ISA with temperature offset (`core/atmosphere.js`)

Troposphere with lapse 6.5 K/km and an offset so the field temperature equals the chosen value (-10 to +40 °C). Pressure follows the standard barometric law; `ρ = p/RT`; Sutherland viscosity. Density is updated with altitude each step.

### 8.2 Mean wind, Dryden turbulence, gusts (`core/wind.js`, research 02 §8)

- **Mean wind:** `U(h) = U_ref (h/6)^(1/7)`, direction given as "from". `U_ref` is the speed at 6 m. A "6.5 m/s" case in the validation matrix therefore has a mean wind of 8.2 m/s at the 30 m transition altitude and 7.7 m/s at the 20 m hover-gust altitude.
- **Turbulence:** Dryden low-altitude model (MIL-F-8785C). `W20` defaults to the mean wind speed (`'auto'`); named levels are 15, 30 and 45 kt.

```
L_w = h          L_u = h / (0.177 + 0.000823 h)^1.2      (h in ft, clamped 10..1000)
σ_w = 0.1 W20    σ_u = σ_w / (0.177 + 0.000823 h)^0.4
```

At 30 m with `W20 = 6.5 m/s`: `L_u = 152 m`, `L_w = 30 m`, `σ_u = σ_v = 1.12 m/s`, `σ_w = 0.65 m/s`.

The shaping filters are discretised exactly in normalised time, so changing airspeed does not change the variance. The speed used is the vehicle's speed relative to the mean wind (frozen field, at least 1 m/s).

- **Gusts:** `v = (A/2)(1 - cos 2πτ/T)`, horizontal or vertical.
- All random streams are seeded (`core/rng.js`), so runs repeat exactly.

Tests: `tests/core.test.js` (ISA, Dryden variance and autocorrelation at two speeds and under varying airspeed, gust shape, RNG).

## 9. Where the vehicle numbers come from

`vehicle/builder.js` turns preset parameters into the physics model. Areal and linear structural densities, component masses and drag areas are rules of thumb (research 05 and 06), not measurements of Sky 3-1 hardware. Weigh real parts and re-enter them before trusting mass, CG or endurance.

| Preset | MTOW kg | Wing area m² | Span m | 1-g stall speed at sea level, m/s | Rotors |
|---|---:|---:|---:|---:|---:|
| tilt-2p2 | 8.14 | 0.699 | 2.5 | 12.3 | 4 |
| osprey | 8.08 | 0.704 | 2.4 | 12.2 | 2 |
| quadplane | 8.16 | 0.699 | 2.5 | 12.3 | 5 |
| tilt-tri | 8.07 | 0.699 | 2.5 | 12.2 | 3 |
| tailsitter-quad | 7.32 | 0.687 | 2.1 | 13.8 | 4 |
| tiltwing-tandem | 8.47 | 0.758 | 1.9 | 12.0 | 4 |
| tilt-quad | 8.63 | 0.699 | 2.5 | 12.6 | 4 |

## 10. Fidelity and limitations

| Area | Not modelled | Likely effect |
|---|---|---|
| Structure | flexibility, boom bending, servo hinge loads, vibration loads, fatigue (vibration exists only as sensor noise) | resonance and fatigue risks are invisible, especially for large hub moments (osprey) |
| Mass properties | CG/inertia change as nacelles or wings tilt; nacelle's own angular momentum | small errors during tilt |
| Wing aero | spanwise flow, lifting-line load distribution (roll damping and aileron power about 19 % high at AR 8), dynamic stall, downwash lag | transition and stall behaviour is smoother than reality |
| Flaps | stall angle does not move with deflection; do not use a flap to model an all-moving surface | |
| Fuselage and nacelles | fuselage potential lift and side force (only per-axis cross-flow drag and the Munk couple are modelled); tilting nacelle drag (nacelle drag areas stay fixed as they tilt) | cruise power of tilted configurations is optimistic; see the conversion-cruise audit in `trade-study/results.md` |
| Rotors | rotor-rotor and wing-to-rotor interference, blade flapping, compressibility, dynamic inflow, Reynolds variation within a table, swirl in the wake | multi-rotor losses are optimistic |
| Vortex ring state | only a mean empirical curve; no thrust fluctuation | fast vertical descent looks safer than it is |
| Stopped rotors | parking azimuth averaged (no "aligned" drag benefit) | |
| Electrical | winding inductance, motor/ESC temperature, battery RC transients, ageing, cell imbalance; the battery's continuous current rating is reported but not enforced (the ESC phase-current limit `Imax` is enforced) | high-current sag timing and overheating are not captured |
| Environment | uniform wind over the whole airframe (no rotational gusts), no terrain or building wake, no wing ground effect, no rain or icing | gust response is optimistic for large spans |
| Failures | no motor-out, servo jam or sensor-loss injection | redundancy claims cannot be tested here |

Rotor section data are calibrated defaults, not measured blades. Changing only prop pitch moves reference-mission energy noticeably (see "Prop-pitch matching" in `trade-study/results.md`), so bench-test the chosen props before fixing the power budget.

### What these limits mean for the configuration comparison

The three lowest-energy designs are close (`trade-study/results.json`):

| Design | Reference-mission energy | vs tilt-2p2 | Trimmed cruise power (design speed) |
|---|---:|---:|---:|
| tilt-2p2 | 183.7 Wh | | 217.7 W (17 m/s) |
| quadplane | 187.6 Wh | +2.1 % | 224.0 W (17 m/s) |
| tailsitter-quad | 192.4 Wh | +4.7 % | 233.1 W (18 m/s) |

Cruise is about 89 % of the mission energy (163 of 184 Wh for tilt-2p2), so a cruise-power error of about 2.5 % (5 W, i.e. 3.9 Wh over 45 min) on one design would close the tilt-2p2–quadplane gap.

The sensitivity study in `trade-study/results.md` applies each perturbation (C_D0, battery specific energy, cruise propulsive efficiency, figure of merit, hotel power) to all designs at once, so it does not test errors that affect one design more than another. Several effects in the table above do exactly that:

- **Stopped-rotor drag:** the parking azimuth is averaged, so a rotor that stops aligned with the flow gets no drag credit. In cruise the quadplane carries four stopped, non-folding lift rotors, tilt-2p2 two, and the tailsitter two folded props.
- **Interference:** rotors do not see each other's wakes or the wing's upwash (rotor wakes on the wing are modelled, §3.3). The designs differ in rotor count and placement, so this error is design-specific.
- **Rotor data:** checked against published static data only to ±15 %.
- **Prop selection:** changing only the pitch already moves mission energy by about 3–6 %: tilt-2p2 184 → 173 Wh, quadplane 188 → 183 Wh, tailsitter 192 → 182 Wh (`trade-study/results.md`, prop-pitch matching).

The flown 45-min missions reproduce the trim-based energies within 0.13 %. That confirms the method against this model, not the model itself. The model is not precise enough to settle the order of these three designs at a 2–5 % gap. Bench data for the chosen props, and flight data, would settle it. Until then, choosing between them is a decision for the team, which should weigh this uncertainty; the model's ranking alone does not settle it.
