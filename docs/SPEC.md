# Sky 3-1 eVTOL Simulator — Engineering Specification

> **Status: current** (as of 2026-12-25, code `4fc7756`). This is the reference for the frame and sign conventions (§0), the module interfaces (§1, §2, §4–§6, short form), the vehicle data model, presets, placement variants and parameter schema (§3), and the browser UI (§7). §3.5 explains how to add a preset, a placement variant or a parameter.
>
> **History.** This file began as the "v1" contract written before the code existed (2026-12-21). Its "Correction (current code)" notes have been folded into the text, and it was checked against the code on 2026-12-25. If this file and the code disagree now, treat it as a documentation bug and fix this file.
>
> **Where the physics and control details live.** This file gives interfaces and short summaries. Equations, sources and reasons are in [PHYSICS.md](PHYSICS.md) (plant), [CONTROL.md](CONTROL.md) (flight controller) and [VALIDATION.md](VALIDATION.md) (tests, mission matrix, result status). Where an equation here and one of those documents differ, those documents and the code win.
>
> **Section numbers are cited in code comments** (for example `SPEC §2.1`, `SPEC §3.3`). Keep the numbering. Add new material as new subsections at the end of a section (as §3.4, §3.5 and §7.1–§7.6 were added).

## Ground rules for code

- **Language and build.** Plain ES modules (`.js`, `"type": "module"`). The app runs from the source files with no build step. `node scripts/bundle.js` can also pack everything into one offline HTML file (§7.5).
- **Dependencies.** No npm dependencies. three.js r160 is vendored in `vendor/` (`three.module.min.js`, `OrbitControls.js`, licence in `THREE_LICENSE`). Playwright is optional and used only by `scripts/ui-smoke.js` and `scripts/md-to-pdf.js`.
- **Shared modules run everywhere.** Every module in `src/core`, `src/physics`, `src/vehicle`, `src/control`, `src/sim` and `src/analysis` must run unchanged in Node and in the browser: no DOM, no `fs`, no `node:` imports. The one exception is `resolveSensorConfig` in `src/sim/simulator.js`, which reads the environment variable `SKY3_SENSORS` behind a `typeof process` guard. Only `src/ui/` and `scripts/` may use the DOM or Node APIs.
- **Node version.** Developed and tested on Node 22. `package.json` says `>=18`, but `npm test` passes a quoted glob (`"tests/**/*.test.js"`) that `node --test` expands by itself only from Node 21 on. Use Node 22.
- **Tests.** `node:test` with `node:assert/strict`. Files are `tests/<topic>.test.js` (66 files, named by topic, not one per module). `npm test` runs them all. One file: `node --test tests/vehicle.test.js`.
- **Shared math.** Vectors, quaternions and rotations are in `src/core/math.js`. Import from it; do not re-implement them.
- **Header comments.** Every module starts with a header comment: what it does, its sources, and where it deviates from this file. When something is not specified here, choose the simplest physically correct option and write it down in the header.

### Code map and data flow

```
preset params (src/vehicle/presets.js; placement variants src/vehicle/placements.js)
   │  getPreset(id) → plain JSON params, SI units
   ▼
buildVehicle(params)  (src/vehicle/builder.js + massprops.js)  →  VehicleModel (§3.1)
   ▼
createPhysics(model)  (src/physics/model.js: aero, rotor, motor, propulsion, battery, ground)  →  Physics (§2.6)
   ▼
Simulator(model, opts)  (src/sim/simulator.js)
   ├─ plant Physics (optionally a perturbed copy, faults from src/sim/faults.js)
   ├─ SensorModel (noise, delay, navigation-estimate errors)
   ├─ FlightController (src/control/controller.js with vtol.js, mc.js, fw.js, attitude.js, effectiveness.js, allocator.js)
   └─ MissionSequencer (src/sim/mission.js)
   ▼
log (TelemetryFrame at logHz) + summary() → resultChecks / resultStatus (§5)
   ▼
analysis (src/analysis: trim, performance, tradestudy, requirements, authority, liftingline, uncertainty, structures, campaign)
UI (src/ui: index.html → main.js) drives all of the above in the browser (§7)
```

Command-line tools in `scripts/` (missions, validation, trade study, campaigns, studies, bundle, server, smoke test) wrap the same modules. The README lists them.

---------------------------------------------------------------------------------------------
## 0. Conventions

| Item | Convention |
|---|---|
| Units | SI everywhere in code (m, kg, s, N, rad, W, V, A). The UI converts to degrees, km/h and so on for display (`src/ui/format.js`). Parameter values in presets are SI too; angles are stored in radians. |
| World frame | **NED**: x North, y East, z Down. The ground plane is z = 0; altitude h = −z. |
| Body frame | **FRD**: x forward (nose), y right wing, z down. |
| Body origin | Geometric positions (rotor hubs, strips, drag bodies, contacts, parts) are relative to the **airframe origin O**, which is the CG of the `δ = 0` pose (all servos at zero). The simulation state `(pos, vel)` is the **instantaneous** CG. Tilting assemblies move the CG away from O (audit finding F07, PHYSICS.md §2). For a design without tilting masses, O is the CG. |
| Quaternion | `[w,x,y,z]`, maps body → world (`qRotate(q, v_b) = v_w`). |
| Euler | ZYX aerospace order (roll φ, pitch θ, yaw ψ). |
| Angular rate | ω = [p,q,r] in the body frame. |
| Design frame ("datum") | Same axes as the body frame (FRD), but the origin is at the **wing-root quarter-chord point on the centreline**. All positions in preset params are datum-frame. The builder converts them: `p_body = p_datum − cg_datum`, where `cg_datum` is the δ = 0 CG (`model.cgDatum`). |
| Rotor thrust axis `a` | Unit vector (body frame) along which the rotor's thrust acts on the vehicle. Lift rotor in the hover pose: `a = [0,0,−1]`. Pusher or puller: `a = [1,0,0]`. A canted rotor (cant angle c) has `a = [0, s·sign(x)·sin c, −cos c]`. |
| Rotor spin `s` | ±1. The rotor's angular-velocity vector is `s·Ω·a`. The aerodynamic reaction torque on the airframe is `−s·Q·a` (Q ≥ 0 when the rotor absorbs power). |
| Servo angle δ | Every hinged part (control surface, tilt nacelle, tilting wing) is a **servo** with angle δ (rad). Geometry is defined in its δ = 0 pose and turned by δ about the servo's hinge axis `k` (unit vector, body frame) through its `pivot` (right-hand rule; `rotateAboutPivot` in `math.js`). |
| Tilt-rotor hinge | `k = [0,−1,0]`. δ = 0 → axis up `[0,0,−1]`; δ = +90° → axis forward `[1,0,0]`. A negative δ tilts the rotor backwards (the tilt-2p2 front pods allow down to −15°). |
| Roll hinge (tilt-tri rear yaw tilt) | `k = [1,0,0]` (`rotors.<group>.tilt.hinge = 'roll'`). Tilting the rear rotor sideways makes a yaw moment. |
| Tilt-wing hinge | `k = [0,+1,0]`. The geometry is defined in the cruise pose (δ = 0); δ = +90° turns the leading edge up (rotor axis `[1,0,0]` → `[0,0,−1]`). |
| Tailsitter | Rotors point along body +x. In hover the whole aircraft is pitched about 90° nose up; there is no tilt servo. |
| Control surface sign | Positive deflection moves the trailing edge toward the surface's **+zAxis**, which increases that surface's lift coefficient. Horizontal surfaces: trailing edge down. A vertical fin built with zAxis = +y: positive = trailing edge right (pushes the tail left, so the nose goes right). The allocator uses numerically computed effectiveness, so only self-consistency matters. Elevon and ruddervator mixing is done by the allocator, not by geometry. The HUD shows surface angles in true degrees with this sign. |
| Gravity | `G0 = 9.80665` m/s² (`math.js`). |
| Time steps | `SIM_DEFAULTS = { integrator: 'RK4', dt: 0.002, ctrlHz: 250, logHz: 50 }` (`src/sim/simulator.js`): physics 500 Hz with fourth-order Runge–Kutta (RK4), controller 250 Hz (every 2nd physics step), mission and mode logic at the controller rate, telemetry at 50 Hz. `dt`, `ctrlHz` (or `ctrlEvery`) and `logHz` are Simulator options; the controller decimation is derived from `ctrlHz`, and a non-integer one throws. |

---------------------------------------------------------------------------------------------
## 1. Core (`src/core/`)

### 1.1 `math.js`
Vectors (`vAdd`, `vScale`, `vCross`, …), quaternions (`qRotate`, `qFromEuler`, `qToEuler`, …), `clamp`, `smoothstep`, `rodrigues`, `rotateAboutPivot` and `G0`. Read it before writing code.

### 1.2 `rng.js`
```js
export function createRng(seed = 1) -> { next(): number in [0,1), normal(): standard normal, seed }
```
Deterministic (mulberry32 with Box–Muller). Everything stochastic in the simulator takes an rng.

### 1.3 `atmosphere.js`
```js
export function isa(altitudeM = 0, tempOffsetC = 0) -> { T /*K*/, p /*Pa*/, rho /*kg/m³*/, a /*m/s*/, mu /*Pa·s*/ }
export function atmosphereFromSurfaceTemp(surfaceTempC = 15, fieldElevationM = 0, heightAGL = 0) -> same
export function sutherlandViscosity(T) -> mu
```
ISA troposphere (lapse rate 0.0065 K/m) with a temperature offset, so that the field temperature equals `surfaceTempC` (the requirements ask for −10 to +40 °C). Pressure from the standard barometric formula at the field elevation, density from the ideal gas law (R = 287.053 J/(kg·K)), Sutherland viscosity. PHYSICS.md §9.1.

### 1.4 `wind.js`
```js
export function createWindModel({ meanSpeed, meanDirDeg /*direction the wind comes FROM*/,
  turbulence /*'none'|'light'|'moderate'|'severe'|'auto' or a sigma number*/, gusts /*array*/, seed, altitudeRef })
  -> { options, set(opts), reset(), sample(t, posNED, airspeed = 1, dt = 0, velNED = null) -> windNED[3], meanAt(h) }
export const TURBULENCE_LEVELS, TURBULENCE_W20, TURB_KNOT_DT /* 0.001 s */
```
- `windNED` is the air velocity relative to the ground.
- Mean wind at a 6 m reference height with a power-law profile `(h/6)^(1/7)` (h clamped to ≥ 0.5 m).
- **Dryden** low-altitude turbulence (MIL-F-8785C / MIL-HDBK-1797): length scales and intensities depend on height and on W20, the wind speed at 20 ft (6.1 m). `'auto'` sets W20 to the mean wind speed. The longitudinal axis follows the mean-wind direction.
- The frozen-turbulence speed is `max(|velNED − U_mean|, 1 m/s)` when `velNED` is given, otherwise `airspeed` (floor 1 m/s), so hover still gets turbulence.
- The Dryden filters advance on a fixed 1 ms knot clock (`TURB_KNOT_DT`; five normals per knot in a fixed order, linear interpolation between knots). The simulator samples wind at the step midpoint. So the wind is the same function of time for any `dt` (audit F04).
- **Discrete gusts**: `{ tStart, duration, amplitude /*m/s*/, dirDeg, vertical /*bool*/ }`, 1-cosine shape `v = A/2·(1 − cos(2π τ/duration))`.
- `sample` is deterministic for a given seed and call sequence. PHYSICS.md §9.2.

### 1.5 `integrator.js`
```js
export function rk4Step(deriv /*(t, x: Float64Array) => Float64Array*/, t, x, dt) -> Float64Array
export function eulerStep(deriv, t, x, dt) -> Float64Array
export function rk4Workspace(n) -> ws;  export function rk4StepInto(deriv, t, x, dt, ws) -> Float64Array
```
The plant uses the allocation-free `rk4StepInto`; it gives the same result as `rk4Step`.

### 1.6 `filters.js`
```js
export class LowPass1   { constructor(tau, initial); update(x, dt); reset(x); get value }
export class LowPass2   { constructor(cutoffHz, sampleHz, initial = 0); update(x); reset(x); setCutoff(hz); get value }  // 2nd-order Butterworth (bilinear)
export class LowPass2Vec{ constructor(n, cutoffHz, sampleHz, initial = null); update(arr) -> Float64Array; reset(arr) }
export class RateLimiter{ constructor(ratePerSec, initial = 0); update(target, dt) }
```

---------------------------------------------------------------------------------------------
## 2. Physics (`src/physics/`)

### 2.1 Lifting surfaces and drag bodies — `aero.js`

A **Surface** (made by the builder) is a lifting panel split into spanwise **strips**. Strip theory: each strip gets its own local airflow, angle of attack and force.

```js
Surface = {
  name, group /* 'wing'|'htail'|'vtail'|'canard'|'rearwing'|'fin' */,
  xAxis /* chordwise, pointing FORWARD */, zAxis /* normal; lift at α = 0 acts toward −zAxis */, yAxis /* = zAxis × xAxis */,
  strips: [{ pos /* body-frame quarter-chord point at δ = 0 */, area, chord, span }],
  AR, e /* Oswald efficiency */, CLalpha /* 3-D lift slope, 1/rad */,
  airfoil: { cl0, clmax, alphaStall /*rad*/, cd0, cm0, cd90 /* flat-plate normal-force coefficient */ },
  eta /* dynamic-pressure ratio, 1 for the wing */, incidence /* rad, nose up positive */,
  flaps: [{ servo /*index*/, strips /*indices*/, tau /*flap effectiveness*/, gain /* ±1 */, chordRatio, label }],
  flapStall /* flap-dependent stall data (F15) */,
  tiltServo /* −1 or servo index (tilt-wing) */, pivot, hinge,
  downwash: null | { fromGroup: 'wing', dEpsDAlpha, eps0 },
  washFrom: 'all' | 'none' | [rotor ids, names or 'own'] | { only: [...] } | { exclude: [...] }   // compiled by rotor.resolveWashSelector (F08)
}
DragBody = { name, pos, CdA: [x,y,z] /* m², local axes */, munk?: { pitch, yaw } /* m³, fuselage Munk moment */,
             washFrom?, rotor? /* parent rotor, for 'own' */, tiltServo?, pivot?, hinge? /* moves with a tilt assembly */, segment? }
```

```js
export function surfaceForces(surface, ctx, details, out) -> { F:[3], M:[3], alphaMean, sigmaMean, eps, epsQS }
export function bodyDragForces(bodies, ctx) -> { F, M }
export function liftingSurfaceCoeffs(alpha, deltaEff, surface, tauStrip, out, xDyn, wDyn = 1, maxDelay) -> { CL, CD, Cm, sigma, ... }
export function flapStallAlpha(surface, deltaEff, tauStrip) -> stall edge (rad)   // used by the controller's α protection (D-G17)
export function stripPose(surface, i, servoPos), bodyPose(body, servoPos, out)
export function lowSpeedCLalpha(AR, clAlpha2D = 2π, sweepRad = 0)   // Helmbold / DATCOM
export const BLEND_M = 40, DYN_STALL_DEFAULTS = { T1: 3, T2: 1, maxDelay: 15°, vLow: 1 m/s, tauMin: 2 ms }
ctx = { vBody, omega, windBody, rho, servoPos, washAt /* (pBody, halfSpan?) => rotor-induced air velocity */, alphaWing, sigmaWing,
        servoRate?, hingeM?, ds? /* aerodynamic-state access */, noAlphaMean? }
```

Per strip, in short (PHYSICS.md §6):
1. Air-relative velocity of the strip (position turned by its tilt servo, if any): `V = vBody + ω×r − windBody − washAt(r)`, plus the hinge velocity `δ̇ k × (r − p)` for tilting strips (F06).
2. In-plane components give α over the full ±180° range and the dynamic pressure `q = ½ ρ V² η`. Downwash from the wing is a vertical flow deflection, faded to 0 below 2 m/s and lagged by `τ_d = l_t/V` when `model.aero.downwashLag` is on.
3. Coefficients: an attached-flow model (lift slope, induced drag `CL²/(π e AR)`, flap lift and the thin-airfoil flap moment `flapMomentFactor`) is blended into a flat-plate model with the Beard & McLain sigmoid (`BLEND_M`). The stall edge depends on the flap angle (`flapStall`). A first-order dynamic-stall state delays separation (`model.aero.dynamicStall`).
4. Force `F = q·area·(CL l̂ + CD d̂)` in the strip plane; moment `r×F + q·area·chord·Cm·ŷ`.

Drag bodies: `F_i = −½ ρ |V| CdA_i V_i` in the body's local axes, plus the optional Munk moment. A body on a tilt assembly moves and turns with it (F05).

Moments from `surfaceForces` and `bodyDragForces` are about the airframe origin O; `model.js` moves them to the instantaneous CG.

### 2.2 Rotors — `rotor.js`

```js
Rotor = {
  name, group, label, D, R, pitch /* m, geometric pitch */, blades, spin /* ±1 */,
  hub /* body frame, δ = 0 */, axis /* unit thrust axis, δ = 0 */, tiltServo /* −1 | index */, pivot, hinge,
  role /* 'lift' | 'cruise' | 'tilt' */, fwMode /* 'off' | 'thrust' */, pusher, fold /* folding blades */, foldedCdA?,
  motor: { name, Kv /*rpm/V*/, Rm /*Ω*/, I0 /*A*/, Imax /*A*/, mass, ImaxBrake? }, escEff /* 0.95 */, escBrake?, escBrakeImax?, escTau?,
  J /* rotor + bell inertia, kg·m² */, blade: { chordRatio75, taper, cla, alpha0, cd0, cd2, clmax, ... }, propMass,
  table /* RotorTable; undefined from the builder, attached by createPhysics (buildRotorTable, cached by geometry) */
}
export function buildRotorTable(rotorGeom, opts) -> { lam, mu, CT, CQ, CH, CM, LI, CT0, CQ0, FM0, stopped, key }
export function rotorAero(rotor, Omega, vRelHub /* hub velocity relative to the air, body */, axis, rho, groundDist, out)
  -> { T, Q, Hvec, F, Mhub, vi, lamC, lamH, mu, Vax, kGE, Pmech, wakeDir,
       tableWeight, offTable, vrs, vrsRatio, negThrust, solverFlag, stallFrac, revFrac, foldFrac, tipMach, validFlags }
export function omegaForThrust(rotor, T, vRelHub, axis, rho, OmegaMax) -> Omega
export function rotorAxisAndHub(rotor, servoPos) -> { axis, hub }
export function resolveWashSelector(sel, rotors, owner), rotorWashVelocity(rotorStates, pBody, sel),
       packRotorWash(...), rotorWashInto(...), rotorWashPackedInto(...)       // packed form is a bit-identical fast path
export const VALID_OFF_TABLE = 1, VALID_VRS = 2, VALID_NEG_THRUST = 4, VALID_SOLVER = 8, VALID_FOLDED = 16, VRS_BAND = [−2, −0.25], SWIRL_I = 0.0512
```
- **Tables.** Blade-element / momentum theory on annuli (not uniform inflow), with Prandtl tip loss. The grid spans the axial inflow ratio λc = Vax/(ΩR) from −0.30 to 3.0 (95 nodes, refined in the cruise band) and the advance ratio μ from 0 to 0.9 (21 nodes). `CT`, `CQ` and the induced inflow are interpolated in μ² in the first μ cell. Tables are cached by geometry key. PHYSICS.md §3.1.
- **Sign of inflow.** `Vax = vRelHub·a` is positive when air enters the disc from the front (climb for a lift rotor, forward flight for a pusher). The in-plane force H opposes the in-plane velocity. A rigid-rotor hub moment `Mhub` is added (the advancing side lifts more).
- **Stopped, windmilling and folding props** blend continuously into a blade-drag model; folding props blend to `foldedCdA` when stopped in forward flow (§3.2 of PHYSICS.md).
- **Ground effect** through the optional `groundDist`.
- **Model domain.** Each call reports validity fields (off-table weight, vortex-ring state band, negative thrust, solver flag, folded fraction). The simulator integrates them into `summary.rotorValidity` and the result status (F10, F29, §5).
- **Wake.** A skewed cylinder with mass-conservation contraction, faded between 5R and 8R downstream. No rotor's inflow contains another rotor's wake. Surfaces and bodies choose which wakes they see with `washFrom`.
- **Slipstream swirl (optional).** With `model.aero.slipstreamSwirl` on, lifting-surface strips also see the rotating part of the wake (placement study extension E10). It is off by default, used only as a model-form sensitivity, and its 2026-12-25 fix (free-stream speed V instead of the axial speed; folding-prop bound) is described in [PHYSICS.md](PHYSICS.md) §3.6 and in §3.4 of this file.

### 2.3 Motor and ESC — `motor.js`, `propulsion.js`
```js
export const kvToKt = (Kv) => 60 / (2π·Kv)                     // N·m/A (= V·s/rad)
export function motorCurrent(motor, Vapplied, Omega, Ibrake = brakeCurrentLimit(motor)) -> I   // (V − Ω·Kt)/Rm, clamped to [−Ibrake, Imax]
export function motorTorque(motor, I, Omega) -> Qm              // Kt·(I − I0·sign Ω), I0 only when spinning
export function escPrepare(rotor, OmegaCmd, Omega, Qload, out) -> prep          // voltage-independent part
export function escAtBus(prep, Vbus, k = 1, powered = true, out) -> operating point at the bus voltage (k = load-shed factor)
export function escBusPower(prep, V, k, powered), escGovernor(rotor, OmegaCmd, Omega, Vbus, Qload), omegaDot(rotor, Qm, Qaero)
export function solveBus(preps, n, net, out)   // propulsion.js: pack, bus and all ESCs solved together
                                               // status 'ok' | 'limited' | 'regen-limited' | 'brownout'
```
The ESC brakes actively and can regenerate, so bus power can be negative. The motor energy balance `V_t·I = Q_m·Ω + I²R_m + K_t·I0·Ω` holds exactly; the ESC loss is on the bus side (audit F01). `escGovernor` and `motorCurrent` are the older single-voltage form, still used by some analyses. PHYSICS.md §4, §5.1.

### 2.4 Battery — `battery.js`
```js
export function createBattery(spec, tempC = 25) -> helper   // no state inside; the plant integrates the state
spec = { chemistry: 'liion'|'lipo', S, P, cellAh, cellR0 /*Ω at 25 °C*/, cellMass, cutoffPerCell, maxCellA,
         maxCellPulseA?, minCellV?, maxCellV? /* chemistry defaults 2.5 / 4.20 V for Li-ion */, cellCp?, packHA?, wiringR?, ... }
```
- **State.** The conserved state is the charge drawn, `usedAh`, plus the pack temperature. `socEc(usedAh) = 1 − usedAh/C_nom` sets the open-circuit voltage (`ocvQ`); `socDel(usedAh, T) = 1 − usedAh/C_del(T)` sets the resistance rise and exhaustion (`packRQ`, `terminalVoltageQ`, `stateAt`) (audit F19).
- **Limits.** `limitsAt(usedAh, T, out)` returns `{ IdisCont, IdisMax (enforced), IchgMax, Vcut, Vmin, Vmax, socDel, exhausted, full }`. Plant, trim, static thrust-to-weight and energy budgets share it (audit F02).
- **Temperature.** Resistance follows an Arrhenius law with B = 2000 K (×2.44 at −10 °C); capacity derates in the cold. The lumped thermal model is `packThermal` / `packTempRate`.
- **Other helpers:** `chargeAtCutoff`, `usableWhQ`, `tempRateQ`, and the one-SoC helpers `soc`, `packOCV`, `packR`, `terminalVoltage` (exact at 25 °C). PHYSICS.md §5.

### 2.5 Ground contact — `ground.js`
```js
export function contactForces(contacts, posNED, q, vNED, omega, details) -> { F /*body*/, M /*body*/, normalTotal, touching, maxPenetrationRate, ... }
export function contactParamsFor(mass, n, deflection = 0.015, zeta = 0.6, g = G0) -> { k, c }
contact = { name, pos /*body*/, k /*N/m*/, c /*N·s/m*/, mu, staticLoad }
```
Penalty spring-damper on penetration (normal force `max(0, k·pen + c·ṗen)` along world −z), regularised Coulomb friction (`FRICTION_V_REG = 0.05 m/s`). PHYSICS.md §8.

### 2.6 Dynamics assembly — `model.js`
```js
export function createPhysics(model) -> Physics
Physics.initialState({ pos, vel, q, omega, rotorW, servo, battTempC }) -> SimState
Physics.step(state, cmd, env, dt) -> SimState            // RK4 over rigid body, rotor speeds, battery, aero states
Physics.evaluate(state, cmd, env) -> Eval                // forces and everything for telemetry and sensors
Physics.wrench(state, cmd, env) -> { Fbody, Mbody }      // same numbers as evaluate without details; returns scratch buffers
Physics.aeroEquilibrium(state, cmd, env), massProperties(servo, rate), restingZ(q, servo), servoLoadAt(...),
        actuatorWrench(...), surfacesWrench(...) /* controller-side model */, aeroStates /* state layout */, nR, nS
SimState = { t, pos, vel, q, omega, rotorW: Float64Array, servo: Float64Array, servoRate, usedAh, usedJ, battTempC,
             usedChemJ, ohmicJ, regenEscJ, regenAcceptedJ, regenDissipatedJ, shedJ, aeroState /* null = static equilibrium */,
             battStats, servoStats }
cmd = { rotorOmegaCmd: Float64Array, servoCmd: Float64Array }
env = { rho, tempC, windNED, g: G0, battery /* createBattery helper */, ... }
Eval = { Fbody, Mbody, specificForce, omegaDot, vDotNED, airVelBody, airspeed, alpha, beta,
         rotors: [{ T, Q, Omega, I, Pbus, Pelec, Pshaft, Pcopper, Pnoload, Pesc, duty, axis, hub, vi, ... }], rotorOmegaDot,
         surfaces, gear, Pbus, Ibatt, Vbatt, soc, socEc, usedAh, battOCV, battR, battProtection, battTempC,
         elec: { status, limit, Vbus, Ibatt, k, Preq, Pdelivered, Pshed, Pterm, Pchem, Pohm, Pdump, residualW, residualRel, limits },
         cgOffset, inertiaCG, servoLoads, servoStats, wingLift, rotorLiftVert, wingSeparation, stallLoad, aeroModel, aeroStateDot }
```
- **Rigid body.** `m v̇ = R(q)·F_b + m g`. With moving assemblies (F07): `I(δ) ω̇ = M_cg − ω×(Iω + h_rel + h_rot) − İω − ḣ_rel − Σ s J Ω ȧ`, plus a momentum-conserving impulse when a servo rate changes. `h_rot = Σ s_i J_i Ω_i a_i` is the rotor angular momentum (gyroscopic terms); the motor reaction torque `−s_i Q_motor,i a_i` is in `M_b`. PHYSICS.md §2.
- **Servos.** Positions update once per physics step outside RK4: first-order lag (τ), rate limit and clamp. A tilt servo's rate is also limited by its torque–speed line (`servo.actuator`, F22). PHYSICS.md §7.
- **Rotor tables.** `createPhysics` builds and attaches a rotor table to every rotor that has none (`buildRotorTable`, cached).
- **Model switches.** `model.aero = { dynamicStall, downwashLag, flapStall, dsT1, dsT2, dsMaxDelay }` (builder `AERO_DEFAULTS`, all on), plus `slipstreamSwirl: true` only when `params.aero.slipstreamSwirl` is true.

---------------------------------------------------------------------------------------------
## 3. Vehicle (`src/vehicle/`)

Files: `presets.js` (the 7 presets and shared part tables), `placements.js` (the tilt-2p2 placement variants, §3.4), `schema.js` (the editable-parameter schema), `builder.js` (`buildVehicle`, clearance and transport checks) and `massprops.js` (component inertia, pose-dependent mass properties).

### 3.1 `VehicleModel` (output of `buildVehicle(params)`)

```js
VehicleModel = {
  id, name, config /* preset config id */, vtolType /* 'tiltrotor'|'standard'|'tailsitter'|'tiltwing' */,
  params /* deep copy of the input params */,
  mass, cgDatum /*[3], δ = 0 CG in the datum frame*/, inertia /*3×3 about O, body*/, inertiaInv,
  ref: { S, b, c /*MAC*/, AR },
  surfaces: [Surface], bodies: [DragBody], rotors: [Rotor], servos: [Servo], contacts: [Contact],
  assemblies: [{ servo, name, mass, cm, inertia, pivot, hinge, Ihinge, components }],   // what each tilt servo turns (F07)
  battery: { chemistry, S, P, cellAh, cellR0, cellMass, cutoffPerCell, maxCellA, name, mass, overheadFrac, packDims, ... },
  avionicsPowerW,
  components: [{ name, group, mass, pos /*body*/, dims, shape }],      // mass breakdown
  geometry: { parts: [Part] },                                         // for the 3-D renderer (§3.3)
  transition: { ... }, control: { ... },                               // params merged over vtol.js defaults (§4.5)
  derived: { ... },                                                    // see below
  aero: { dynamicStall, downwashLag, flapStall, dsT1, dsT2, dsMaxDelay, slipstreamSwirl? }
}
Servo = { name, kind: 'surface'|'tilt', min, max, rate /*rad/s*/, tau /*s*/, init, allocate /*controller may use it for moments*/,
          rotors, surfaces /* what a tilt servo carries */, label, hoverAngle, cruiseAngle /* tilt only */,
          actuator /* tilt only: TILT_SERVO_DEFAULT merged with params…tilt.servo */, assembly, shared? /* one servo for both pods */ }
```
- **Servo order** is stable: wing surfaces, rear-wing surfaces, tail surfaces, wing tilts, rotor tilts. Surfaces reference servos by index. Example (tilt-2p2): `aileron-L, aileron-R, elevator, rudder, tilt-tilt-R, tilt-tilt-L`.
- **Tilt servo actuator** (`TILT_SERVO_DEFAULT`): 3.43 N·m stall torque, 7.5 rad/s no-load speed, 7.4 V, 5 A stall current, 0.15 A idle, efficiency 0.9 (F22).
- **Tilt limits.** Tilt-servo limits must lie inside the strike-free range from `tiltClearanceSweep(model, { stepDeg = 0.5, marginM, extendDeg = 0 })` with `TILT_STRIKE_MARGIN = 0.010` m. The range is reported in `derived.propClearance.tilt`, the verdict in `derived.propClearance.tiltOk`; SKY3-012 checks it.
- **`transition.tiltRate`** is a fraction of the hover-to-cruise tilt travel per second, not rad/s.
- **Two thrust-to-weight numbers.** `derived.TW`, `TWsag`, `TWbalanced` and `TWbalancedSag` are the builder's quick estimate (figure of merit 0.65, 3.6 V per cell under sag); for tilt-2p2 `TWsag` ≈ 2.02. The trade study and requirement SKY3-009a use `performance.staticThrustToWeight` (blade-element tables with the battery current and voltage limits), which gives about 1.83 for tilt-2p2. `src/analysis/requirements.js` falls back to `derived.TWsag` only when that number is missing.

`derived` keys (all SI): `mtow, emptyMass, massBreakdown, massBudgetTotal, massVsBudget, wingArea, wingAreaProjected, span, mac, macLE, wingLoading, wingLoadingKg, neutralPointX, staticMargin` (cruise-pose CG), `staticMarginRefPose, staticMarginEst, cgPercentMAC, cgPercentMACCruise, cgShiftCruiseMm, cgWithinWing, cgX, fuselageKf, tailVolume {VH, VV}, batteryWh, batteryMass, packVoltageNominal, CLmax, vStall` (clean 1-g estimate from the 2-D `clmax`; the trimmed stall speed is `performance.powerCurve().vStall`), `CdA0, CD0, TW, TWbalanced, TWsag, TWbalancedSag, fullThrottleBusCurrent, hoverShares, staticThrust, twBusVoltage, diskLoading, diskLoadingByGroup, diskArea, payloadBay, packaging {ok, issues}, actuators {motors, surfaceServos, tiltServos}, propClearance {ok, minStructure, minGround, minRotor, worst, tilt, tiltOk, note}, transport {ok, pieces, parts, layers, stackHeight, largest, summary, failures, opening, floor}, buildNotes?`.

### 3.2 Params, presets and the builder — `presets.js`, `schema.js`, `builder.js`, `massprops.js`

**Presets.** `PRESETS` is an array of 7 param objects; `PRESET_IDS` lists their ids; `getPreset(id)` returns a deep copy and also accepts `'tilt-2p2@<placement>'` (§3.4); `presetCards()` gives a light list for pickers. Shared part tables: `AIRFOILS` (SD7062, MH45, NACA0009), `MOTORS` (T-Motor MN501-S KV300 / KV360, MN505-S KV320, U8 II KV190, AT3520 KV550), `PROPS`, the Molicel P45B cell pack, and the `STRUCTURE`, `MASS`, `SERVO`, `control()` and `transition()` defaults. Only `AIRFOILS`, `MOTORS` and `PROPS` are exported; the rest are internal to `presets.js`. For a placement id, `getPreset` also sets `p.placement = '<placement id>'`.

| id | `vtolType` | Layout | Tail |
|---|---|---|---|
| `tilt-2p2` | tiltrotor | **Main design (`recommended`).** Two front tilt rotors on the boom fronts (16×10 folding props), two rear fixed lift rotors that stop in cruise, twin booms | H-tail |
| `osprey` | tiltrotor | Wingtip twin tilt-rotor: pitch by collective nacelle tilt, yaw by differential tilt, roll by differential thrust | conventional |
| `quadplane` | standard | Four fixed lift rotors on twin booms (canted 4°) plus one pusher | inverted V |
| `tilt-tri` | tiltrotor | Two front tilt rotors plus one rear lift rotor on a roll hinge (yaw tilt ±25°) | V-tail |
| `tailsitter-quad` | tailsitter | Four rotors on a swept flying wing (MH45) with pylon fins; the whole aircraft pitches 90° | pylon fins |
| `tiltwing-tandem` | tiltwing | Front and rear wings tilt, two rotors on each | rear tip fins |
| `tilt-quad` | tiltrotor | Four tilt rotors; the rear pair are pushers; tail on a central tail boom | conventional |

Current masses, static margins and the reasons for each value: [PHYSICS.md §13](PHYSICS.md) and [PARAMETER_SET.md](PARAMETER_SET.md) §3. Design history: [research/04](research/04-configuration-survey.md) and [research/05](research/05-sizing-presets.md).

**Param tree.** Each preset is plain JSON, SI units, positions in the datum frame:
```
{ id, name, config, vtolType, summary, pros:[], cons:[], examples:[], recommended?, massBudget: {...},
  mass, structure, servo, wing, rearWing? (tiltwing), tail { type, ... }, fuselage, booms, tailBoom, payload, avionics, gear,
  rotors: { <groupKey>: { label, role, layout, mount, axis, x, y?, z, spinRight, fwMode, escEff, prop {...}, motor {...},
                         tilt? { ..., servo? /* actuator override */ }, cant?, pusher?, podBeam?, crossShaft?, ... } },
  battery, transition, control, aero? }
```
- Rotor group keys are `tilt, tiltFront, tiltRear, front, rear, lift, liftFront, liftRear, upper, lower, cruise` (`ROTOR_KEYS` in `schema.js`).
- Tail types: `H, conventional, V, invV, pylonFins, rearTipFins, fin, none`. Rotor mounts: `boom, wing, wingtip, rearwing, fuselage, tailBoom, pylon`.
- The builder throws if `params.wing`, `params.fuselage` or `params.battery` is missing. Missing optional keys take builder defaults (`??`), so old design files keep building.
- Placement switches (all neutral in the plain presets): `rotors.*.mount`, `rotors.*.pusher`, `rotors.*.podBeam`, `rotors.*.tilt.shared`, `rotors.*.crossShaft`, `rotors.*.cant`, `tailBoom.enabled`, `booms.xFront`, `structure.boomDragSegment`, `structure.wingFactor`, `mass.harnessDelta / harnessX`, `mass.tubeDelta / tubeX`.
- Model switches: `aero.dynamicStall`, `aero.downwashLag`, `aero.flapStall`, `aero.slipstreamSwirl` (default false).
- Controller choices: `control.fwDiffThrust` (`'auto'` default, `'off'`, `'yaw'`, `'on'`, or `{ roll, pitch, yaw }` with each axis `'auto'`, `'off'` or `'always'`; parsed by `parseFwDiffThrust` in `src/control/effectiveness.js`: in airplane mode the control surfaces come first, differential thrust only where they lack authority; CONTROL.md §5.1) and `control.cruiseTiltDeg` (partial-conversion cruise, opt-in; CONTROL.md §7.4).

**Schema.** `PARAM_SCHEMA` (array) and `SCHEMA_GROUPS` (13 groups: Mission & Mass, Wing, Tail, Fuselage, Layout/Booms, Rotors lift / tilt / cruise, Motor, Battery, Transition, Controller, Structure). Each entry:
```js
{ key /* dot path, e.g. 'wing.span' or 'rotors.tilt.prop.D' */, label, unit, min, max, step, group,
  type: 'number'|'select'|'bool', options?, configs?: [config ids], help?, rotorGroup? }   // config id = params.config = the preset id
```
Values are SI and angles are radians; the UI shows degrees through `format.unitConversion`. `schemaFor(params)` keeps the entries that apply to a design (by `configs`, and only where the design holds a value of the entry's type: a finite number, a boolean, or a string for a string select) and prefixes rotor labels with the group label. A placement design keeps `config: 'tilt-2p2'`, so it gets the tilt-2p2 entries. `getByPath` / `setByPath` read and write dot paths. The UI renders the parameter editor from the schema and rebuilds the model on every change.

**Builder.** `buildVehicle(params) -> VehicleModel` is deterministic and fast. Once warm it takes about 2 ms (quadplane) to 15–19 ms (tilt-2p2, the slowest) per call on the development machine (measured 2026-12-25); the first call in a process takes about 60–100 ms. The v1 target was 20 ms. Rotor tables are built later, by `createPhysics`. It computes:
- component masses (structure from areal and linear densities unless overridden), the CG, and the inertia (parallel-axis theorem over simple shapes, `massprops.js`); moving assemblies per tilt servo;
- surfaces and strips (≥ 6 strips per wing half, ≥ 2 per tail panel), rotors, servos, contacts (gear sized for about 1.5 cm static deflection, damping ratio ζ ≈ 0.6), drag bodies (component build-up, segmented when `structure.boomDragSegment` > 0), and geometry parts;
- derived metrics, packaging checks, the prop clearance and strike-free tilt range, and the **transport check** (SKY3-014: every part ≤ 995 × 515 mm through the trunk opening and packed on the 1065 × 945 mm floor, `TRUNK`; the wing splits into `wing.panels` pieces).

Other builder exports: `estimateStaticThrust`, `staticThrustToWeight`, `tiltClearanceSweep`, `transportCheck`, `TRUNK`, `AERO_DEFAULTS`, `TILT_SERVO_DEFAULT`, `CROSS_SHAFT_DEFAULT`, `TILT_STRIKE_MARGIN`.

**CAD parts (`params.parts`, opt-in).** A drone-com document (or a bare parts array) merged by `buildVehicle` through `applyParts` in `src/vehicle/parts.js`: parts replace the generated mass groups named in `replaceGroups` and can join a tilt servo's moving assembly or set sensor mounts. Absent in every preset. Format and checks: [AUTONOMY_SIM.md](AUTONOMY_SIM.md) §5.

### 3.3 Geometry parts (for the renderer; body frame, metres)
```js
Part = { id, parent /* part id or null */, type, servo /* −1 or index: turns with that servo about pivot/hinge */, pivot, hinge, color, ...typeFields }
types:
 'fuselage' { center, length, width, height, noseFraction }
 'panel'    { rootLE, tipLE, rootChord, tipChord, thickness /*t/c*/, normal, surface /*index*/, incidence, camber }   // wings, tails, fins
 'flap'     { hingeRoot, hingeTip, rootChord, tipChord, normal, servo, gain, surface }                            // control surfaces
 'boom'     { start, end, radius, role?, rotor?, chord?, shaftDiameter?, tiltServoDriven? }   // booms, pod beams, cross-shaft
 'nacelle'  { center, axis, length, radius, rotor }                                            // motor pod; tilts with its servo
 'prop'     { rotor /*index*/, hub, axis, radius, blades }                                     // spun by the renderer at rotorW
 'gear'     { points, attach, radius }
 'box'      { center, size:[3], label }                                                        // payload, battery, avionics (x-ray view)
```
`src/ui/aircraftMesh.js` turns these parts into three.js meshes. `dev/scene-demo.html` renders a hand-made model from the same part types (§7.6).

### 3.4 Placement variants of tilt-2p2 — `placements.js`

The motor-placement study ([MOTOR_PLACEMENT_STUDY.md](MOTOR_PLACEMENT_STUDY.md), plan [placement-study/PLAN.md](placement-study/PLAN.md)) compares ten ways to place the four tilt-2p2 rotors against a reference. Each variant is a parameter set, not new code paths: `getPreset('tilt-2p2@<id>')` returns the current tilt-2p2 preset with the variant applied.

How a design is made (`PLACEMENTS[id].apply(p, ctx)`):
1. **Study-wide settings** on all 11 designs: segmented boom drag `structure.boomDragSegment = 0.05` m (extension E1, `STUDY_BOOM_DRAG_SEGMENT`), explicit neutral values of the placement switches (so the parameter editor shows them), and swirl off.
2. **The variant's parameter deltas** (`deltas(p, ctx)`), including the structures hooks (`structure.wingFactor`, `mass.harnessDelta`, `mass.tubeDelta`) frozen from `docs/placement-study/structures.json`.
3. **Frozen rule results:** the CG rule R-CG (battery x, if needed payload x, so the cruise-pose CG sits at `PLACEMENT_REF.cgX` = 30.05 % MAC within `RCG_TOL` = 0.5 mm) and the tail-volume rule R-TAIL (tail area, span and fin area, so the tail volumes match `PLACEMENT_REF.VH` / `VV`). R-TAIL runs only for the designs with a new tail (`tailRule: true`: `swap-pusher`, `tailboom-bars`, `swap-pusher-b`). For `swap-pusher` no packaging-feasible battery and bay position reaches the target, so the closest feasible CG is kept (`rcgFallback: true`, cruise-pose CG about 1.1 mm aft of the target, 30.44 % MAC).
4. **The strike-free clip** of the tilt-servo limits (F7, whole degrees, from `tiltClearanceSweep`).

The rule results are plain numbers in the `FROZEN` table; no solver runs at load time. `solvePlacementRules(id, env)` re-runs the rules, and `tests/placements.test.js` fails when a frozen number is stale.

Where the physics and control side of the variants is described: [PHYSICS.md](PHYSICS.md) §13.2 (the builder switches each variant needs, such as pod beams, the cross-shaft and the tail boom) and [CONTROL.md](CONTROL.md) §15 (shared-servo and pusher control, and the swirl model).

| id | Criterion | Change against the reference |
|---|---|---|
| `ref` | — | The current tilt-2p2 with the study-wide settings |
| `wingtip-tilt` | P | Front tilt pods on the wingtips (y 1.25 m) on pod beams |
| `wide-booms` | P | Booms at y 0.55 m instead of 0.41 m |
| `long-front-arm` | P | Front tilt pivots at x 0.80 m instead of 0.70 m |
| `short-pods` | M | Front tilt pivots at x 0.59 m with 18×11 folding props |
| `underslung-lift` | P | Rear lift motors hang inverted under the booms |
| `canted-lift` | P | Rear lift rotors canted in the torque-aiding sense |
| `low-boom` | P+M | Booms 50 mm lower on wing saddles; strike-free tilt −28° to 95° |
| `swap-pusher` | P+M | Tilting pair at the rear as pushers, fixed lift pair at the front; conventional tail on a tail boom |
| `tailboom-bars` | M | Booms end at the rear rotors; conventional tail on one central tail boom |
| `collective-shaft` | M | One servo tilts both front pods through a faired cross-shaft; cants recover hover yaw |

Criterion: P = performance, M = manufacturability. Sensitivity designs (`PLACEMENT_SENSITIVITY_IDS`, mostly trim-only): `ref-asbuilt` (unclipped tilt range, `tiltOk` false on purpose), `outer-wing-tilt`, `wide-booms-cs110`, `short-pods-16x10`, `prop-18x11-x070`, `canted-lift-5`, `canted-lift-8`, `canted-lift-12`, `swap-pusher-b`.

Exports: `PLACEMENTS`, `PLACEMENT_IDS`, `PLACEMENT_SENSITIVITY_IDS`, `PLACEMENT_BASE` (`'tilt-2p2'`), `PLACEMENT_REF`, `RCG_TOL`, `RCG_FALLBACK_BAY`, `STUDY_BOOM_DRAG_SEGMENT`, `HARNESS_KG_PER_M`, `CANT_LIFT_DEG`, `SWAP_PUSHER_GEAR_X_REAR`, `splitPresetId`, `applyPlacement`, `getPlacementPreset`, `placementCards`, `rTail`, `rCg`, `solvePlacementRules`. `placements.js` does not import `presets.js` (the bundler forbids import cycles); `presets.js` hands it `getPreset` and `PROPS` through `bindPlacementBase` at load.

**Comparing variants.** Compare a variant with `tilt-2p2@ref`, not with the plain `tilt-2p2` preset: the study-wide boom-drag segmentation alone changes the numbers. The placement uncertainty entries are in the "Placement study scope" section of [PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md).

**Slipstream swirl (E10).** `aero.slipstreamSwirl` adds the rotating part of the rotor wake to the lifting surfaces behind the rotors. It is a model-form sensitivity: off in every primary run, and if used, switched on for all compared designs together. The first version diverged for an edgewise lift rotor (it used the axial inflow speed); it was fixed on 2026-12-25 (commit `4aa48d0`) to use the free-stream speed, with a further bound for folding props. Only swirl-on results changed. PHYSICS.md §3.6; MOTOR_PLACEMENT_STUDY.md §4.12.

### 3.5 How to add a preset, a placement variant or a parameter

**A new preset (a new configuration).**
1. Pick one of the four `vtolType` values (`tiltrotor`, `standard`, `tailsitter`, `tiltwing`). The controller, trim, authority screen, simulator and fault code branch on `vtolType`, never on the preset id, so a new layout of an existing type needs no control code. A new `vtolType` needs work in `src/control/controller.js` (and `vtol.js`), `src/analysis/trim.js`, `src/analysis/authority.js`, `src/sim/simulator.js` and `src/sim/faults.js`.
2. `src/vehicle/presets.js`: add a param object to `PRESETS` with a unique `id`, `config`, `vtolType`, the card texts (`summary`, `pros`, `cons`, `examples`), `massBudget` and the design params. Reuse `AIRFOILS`, `MOTORS`, `PROPS` and the defaults. If it needs a new tail type, mount or rotor layout, extend `src/vehicle/builder.js`. The card texts contain hand-written numbers (for example a cruise power); check them against the trade study after the preset is tuned.
3. `src/vehicle/schema.js`: add the preset id to the `configs` lists of the entries that should apply (these lists name preset ids explicitly), and add entries for any new parameter (see below). A new rotor group key also goes into `ROTOR_KEYS` (internal to `schema.js`).
4. UI: add an actuator hint to `ACTUATOR_HINT` in `src/ui/panels.js`. A mock entry in `src/ui/mock.js` is needed only if the app should show it when the real modules fail to load.
5. Tests and scripts that count presets: `tests/vehicle.test.js` ('presets: seven presets with unique ids' asserts `PRESETS.length === 7`) and `scripts/ui-smoke.js` (expects 7 presets and 7 trade-study rows); the bundle's search description in `scripts/bundle.js` says "seven". Most other tests and scripts loop over `PRESET_IDS`, so the new preset is flown and checked automatically (build, schema ranges, trim, missions, faults).
6. Regenerate the stored results that list every preset: `node scripts/validate.js` (the golden test in `tests/integration.test.js` compares `docs/validation/mission-matrix.json`), `node scripts/trade-study.js`, `node scripts/drag-budget.js`. Then update the README, PHYSICS.md §13 and CONTROL.md §10. `node scripts/validate.js --check` tells you whether the stored validation results are stale (exit code 3). Note: on 2026-12-25 it already reports `mission-matrix.json` and `robustness-seeds.json` as stale by code hash (generated at `19ed725`; eight source files changed since, including the swirl fix), while the golden spot test still passes. So a STALE line alone does not mean your preset broke anything; the golden test and the per-preset tests do.

**A new placement variant of tilt-2p2.**
1. `src/vehicle/placements.js`: add an entry with `id, name, criterion, summary, why, kind` (`'primary'` or `'sensitivity'` with `of`), `trimOnly`, `tailRule`, `hooks`, `frozen` and a `deltas(p, ctx)` function. Add the id to `PLACEMENT_IDS` (primary, plan order) or `PLACEMENT_SENSITIVITY_IDS`.
2. Freeze its rule results: run `solvePlacementRules` once and copy its `frozen` object into the `FROZEN` table. There is no committed freeze script; this one-liner does it (replace `<id>`; for `low-boom` it prints `{"batteryX":-0.1996,"tiltMin":-28,"tiltMax":95}`):
   ```
   node --input-type=module -e "import { buildVehicle, tiltClearanceSweep } from './src/vehicle/builder.js'; import { getPreset, PROPS } from './src/vehicle/presets.js'; import { solvePlacementRules } from './src/vehicle/placements.js'; console.log(JSON.stringify(solvePlacementRules('<id>', { buildVehicle, getPreset, props: PROPS, tiltClearanceSweep }).frozen))"
   ```
   `node scripts/placement-deltas.js <id>` then prints the resulting parameter deltas against `ref`. To try an idea before writing code, load `tilt-2p2@ref` in the app, edit the parameters and use Export design (§7.3).
3. Tests: `tests/placements.test.js` (registry order and shape, the delta list per design, every design builds and passes clearance, transport, packaging and the strike-free check, R-CG within tolerance, frozen numbers not stale, schema ranges), `tests/builder-placement.test.js` (geometry features), `tests/ui-placement.test.js` and `tests/ui-placement-mesh.test.js` (UI and meshes). Some of them hold explicit lists that a new id must be added to: the 'registry' test in `tests/placements.test.js` lists the primary and the sensitivity ids in order and checks the criterion counts (5 P, 3 M, 2 P+M among the variants), its `DELTAS` map lists each design's expected parameter changes ('deltas match the plan'), and `tests/ui-placement.test.js` has a `STUDY` id list and several counts of 11. `scripts/ui-smoke.js` expects 11 placement cards and 11 placement trade-study rows. The campaign's design list (`PLACEMENT_DESIGNS` in `src/analysis/campaign.js`) follows `PLACEMENT_IDS` by itself.
4. If the study should fly it, see `scripts/placement-campaign.js` and MOTOR_PLACEMENT_STUDY.md §10 (method and reproduction). The finished study's records are as-run and are not rewritten.

**A new parameter.**
1. Give it a default in `src/vehicle/builder.js` (read with `??`), so presets and saved design files without it still build. Add the value to the presets that need it in `src/vehicle/presets.js`.
2. To make it editable, add a schema entry in `src/vehicle/schema.js` (SI unit, radians for angles, a `min`/`max` that contains every preset's value, `configs` if it applies only to some presets). The editor shows an entry only when the design holds an explicit value of the right type at that path; a value that exists only as a builder default stays hidden. This is why the placement designs write the neutral values of their switches explicitly (§3.4 step 1). Guarded by `tests/vehicle.test.js` (schema shape, unique keys, every preset value inside its range, rebuild at `min` and `max`) and by the schema test in `tests/placements.test.js`.
3. Any change to a tilt-2p2 value, or to builder mass or geometry rules, can make the frozen placement numbers stale. The test 'frozen R-CG / R-TAIL / F7 numbers are not stale' in `tests/placements.test.js` then fails with "frozen numbers are stale — re-freeze and log the change in PLAN.md Deviations": re-run the freeze one-liner above for each design it names, update `FROZEN`, and record why the numbers moved.
4. If the parameter is uncertain and should enter the uncertainty study, add an entry to `REGISTRY` (or `PLACEMENT_REGISTRY`) in `src/analysis/uncertainty.js` (guarded by `tests/uncertainty.test.js`), then regenerate the registry document with two commands **in this order**: `node scripts/uncertainty-study.js --registry-only` (rewrites the whole file and drops the placement section), then `node scripts/placement-campaign.js --registry` (puts the placement section back between its markers).
5. Changing a value of the best-estimate set is a decision: record it as PARAMETER_SET.md did (D-G2).

**Changing a value of an existing preset** (for example the motor KV, the battery size, or a mass after weighing real parts).
1. **Find the field.** Each preset is one entry of `PRESETS` in `src/vehicle/presets.js`. Some of its values come from **shared tables** in the same file: `MOTORS` (motor constants: `Kv`, winding resistance `Rm`, no-load current `I0`, `Imax`, mass), `PROPS`, and the cell `P45B` (cell capacity `cellAh`, resistance `cellR0`, cell mass, cutoff voltage, current limit). The battery of a preset is `battery: { ...P45B, S, P, x, z }`: `S` cells in series, `P` in parallel, `x`/`z` its position. `tilt-2p2` uses `'MN501-S KV360'` for both rotor groups; the quadplane's lift rotors use it too.
   - Editing a shared table changes **every** preset that uses it. To change one preset only, override the field in its entry (for example `motor: { ...motor('MN501-S KV360'), Kv: 380, Rm: … }`) or add a new key to `MOTORS`. A KV change usually also changes `Rm` (about ∝ Kv⁻² for the same stator; see the `MOTORS` header comment).
2. **Try it first in the app.** Load the preset, change the value in the Vehicle tab (groups Motor and Battery) and look at the derived metrics and the Analysis tab. Edits are not stored; export the design to keep them.
3. **Keep the balance.** A different mass moves the CG. Re-balance `battery.x` to keep the static margin, as decision D-G2 did ([PARAMETER_SET.md](PARAMETER_SET.md); the lines marked "re-balanced" in `presets.js`). Update `massBudget` (the builder compares the built mass with it, `derived.massVsBudget`) and the card texts (`summary`, `pros`, `cons` hold hand-written numbers).
4. **Expect tests to fail on purpose.** A trial change of `tilt-2p2` from 6S4P to 6S5P (2026-12-26) failed 7 tests: four in `tests/placements.test.js` (the build and clearance checks of every design, R-CG, 'frozen numbers are not stale', the study-wide settings), the reproduction test of `tests/placement-performance.test.js` (it re-trims every placement design against the committed study outputs), the golden test in `tests/integration.test.js` (it re-flies `tilt-2p2` `gust` against `docs/validation/mission-matrix.json`) and 'setByPath + rebuild' in `tests/vehicle.test.js` (it sets `battery.P = 5` as "more battery", which is then no change). What to do about the finished placement study is a team decision: [PROJECT_GUIDE.md §8.8](PROJECT_GUIDE.md#88-when-the-main-design-changes-after-a-finished-study). If the study is kept current, re-freeze `FROZEN` (one-liner above) and log a PLAN.md deviation.
5. **Regenerate and update.** In order: the validation matrix and seed sweep (`validate.js`), the trade study, then the other studies that include the preset (drag budget, uncertainty study, verification pages, campaigns as needed). Update the numbers quoted in the README preset table, PROJECT_GUIDE §2.1 and the reports' status notes, then run `npm run bundle`.
6. Record why the value changed (a measured part, a new datasheet), as PARAMETER_SET.md did.

---------------------------------------------------------------------------------------------
## 4. Control (`src/control/`)

Architecture (PX4-like cascade; inner loop = **INDI**, incremental nonlinear dynamic inversion, with WLS, weighted-least-squares, control allocation). Full description: [CONTROL.md](CONTROL.md).

```
mission / manual ─► VTOL mode manager (controller.js + vtol.js) ─► outer loops (mc.js | fw.js) ─► attitude (attitude.js)
     ─► INDI rate / force increments ─► effectiveness (effectiveness.js) ─► WLS allocator (allocator.js) ─► rotor Ω cmds + servo cmds
```

### 4.1 `allocator.js`, `effectiveness.js`
```js
export function wlsAlloc({ B /* k×m */, v /* k desired increments */, Wv, Wu, ud, umin, umax, gamma = 1e4, u0, maxIter = 100 })
  -> { u, iterations, saturated: boolean[], residual }
export function pinvAlloc(...), incrementBounds(...)
// effectiveness.js
export function computeEffectiveness(model, physics, plan, state, env, servo, T, kQ, rotorStates, servoCols, eps = 0.02) -> B (6×m)
export const FW_POLICY; export function parseFwDiffThrust(x), surfaceAuthority(...)
```
Härkegård (2002) active-set WLS: minimise `‖Wu(u−ud)‖² + γ‖Wv(Bu−v)‖²` subject to `umin ≤ u ≤ umax`. Rows of B are `[Fx, Fy, Fz, L, M, N]` (body). Rotor columns are per newton of thrust, `[a; r×a − s·(Q/T)·a]`; servo columns are central finite differences (±0.02 rad) of the force model at the current state. CONTROL.md §4, §5.

### 4.2 `attitude.js`
```js
export class AttitudeController {
  constructor({ kAtt = [5, 5, 2.5], kRate = [12, 12, 6], rateMax, yawWeight = 0.4, ... })
  setGains(...); setThrustAxis(axis)
  rateSetpoint(q, qSp, yawRateFF = 0) -> omegaSp            // reduced attitude first, yaw de-prioritised (PX4 style)
  angularAccelSetpoint(omega, omegaSp, omegaSpDot = null) -> alphaDes
  update(q, qSp, omega, yawRateFF, omegaSpDot)
}
export function attitudeFromThrustAndYaw(thrustDirNED, yaw, thrustAxisBody = [0,0,−1]) -> q
export function attitudeErrorAngles(q, qSp, thrustAxisBody), eulerToQuat, quatToEuler
```

### 4.3 `mc.js` — multicopter outer loops
```js
export class McPositionController { constructor({ kPos, kVel, kVelI, kVelD, ... }); reset(intInit); update(dt, state, sp) -> { accSpNED, velSpNED, ... } }
export class ManualMcMapper { constructor({ velMaxH = 6, velUp = 2.5, velDown = 1.5, ... }); update(dt, sticks, state) }
export function sqrtController(e, k, a), constrainXY(...), stickShape(x, deadzone = 0.08, expo = 0.4)
```

### 4.4 `fw.js` — fixed-wing outer loops
```js
export class Tecs { constructor(opts); reset(trim); update(dt, state, sp) -> { thrust /*N*/, pitchSp /*rad*/, ... } }
export class LateralGuidance { constructor({ period = 15, damping = 0.75, rollMax = 30°, Vmin = 3 }); update(state, target) -> { rollSp, courseSp, ... } }
export class FwAttitudeSetpoint { constructor({ rollMax = 30°, pitchMin = −15°, pitchMax = 20°, Vmin = 5 }); compute({ rollSp, pitchSp, yaw, V, theta }) }
export function coordinatedTurnYawRate(phi, theta, V, opts), fwAttitudeSetpoint(args, limits)
```
TECS (total energy control, Lambregts): the energy-rate error sets thrust, the energy-balance error sets pitch. Lateral guidance follows lines, circles or a course, with a coordinated roll `φ = atan(V·χ̇/g)` and a 30° roll limit. CONTROL.md §6.2.

### 4.5 `vtol.js` + `controller.js`
```js
export class FlightController {
  constructor(model, physics, opts /* { rateHz, ... } */)
  reset(state); command(name, arg)
  update(dt, sensors, request) -> { rotorOmegaCmd: Float64Array, servoCmd: Float64Array, status }
}
sensors = { t, pos, vel, q, omega, omegaDot, specificForce, airVelBody, airspeed, rotorW, servo, rho, Vbatt,
            windNED /* the estimate */, windValid, windFusing, windResetCounter, windResetDelta, truthGearTouching /* logged only */ }
status = { mode, phase, chi /* transition progress 0..1 */, tiltDeg: [...], satFrac, alloc, setpoints, ... }
export const DEFAULT_CONTROL, DEFAULT_TRANSITION   // vtol.js
```
- **INDI.** Filtered angular acceleration (10 Hz, `control.indiCutoffHz`) and specific force (3 Hz, `control.indiForceCutoffHz`) are compared with the desired values. Increments `ΔM = I(α_des − ω̇_f)` (plus `M_asm = −ḣ_rel,f` for moving assemblies) and `ΔF = m(f_des − f_f)` are allocated with WLS around the filtered actuator state. CONTROL.md §3.
- **Mode weights.** The allocation weights per mode are listed in CONTROL.md §5.
- **Airplane mode** follows `control.fwDiffThrust` (§3.2): surfaces first, differential thrust only where needed (CONTROL.md §5.1).
- **Protections.** α protection uses `aero.flapStallAlpha` at the measured flap positions (D-G17); an attitude / rate quad-chute; a turbulence-aware back-transition margin; landing detected from measured signals (`control.landDetect`; `control.landDetector = 'truth-contact'` only for A/B tests). CONTROL.md §9.

Transition params (`model.transition`; preset values over `DEFAULT_TRANSITION`; meaning and values in CONTROL.md §11.2):
```js
transition = { vBlend, vTrans, tiltP1 /*fraction of hover→cruise*/, tiltRate /*fraction per s*/, p2Dur, tiltSchedule /*[[V, frac], ...] or null*/,
  accelFront /*m/s²*/, pitchFront /*rad*/, minTime, frontTimeout, decelBack /*m/s²*/, decelI, pitchBackMax, vHover /*m/s*/, backTimeout,
  btTiltDur, liftRampDown /*s*/, tailsitterPitchRate, tailsitterFwPitch, tailsitterBackRate, altLossAbort, minAltitude }
```
`DEFAULT_TRANSITION` also holds the quad-chute (`qc*`) and turbulence-margin (`turb*`) settings.

---------------------------------------------------------------------------------------------
## 5. Simulation (`src/sim/`)

```js
export class Simulator {
  constructor(model, { env: { tempC, elevation, wind: {...} }, missionType = 'transition-test', missionOpts, seed = 1,
                       dt = 0.002, ctrlHz = 250 /* or ctrlEvery */, logHz = 50, sensors /* 'realistic' | 'ideal' | 'degraded' | object */,
                       plant /* plant-only perturbation */, faults, initialSoc, packTempC })
  reset(opts); start(); step(dtSim); stepOnce(); snapshot() -> TelemetryFrame; summary()
  setEnvironment(env); setSensors(opt); setMission(type, missionOpts); setManual(sticks); command(name, arg)
  backTransitionLead(Vg) /* m before a stop point at which the back transition starts (PX4 VT_B_DEC_MSS rule) */
  log /* TelemetryFrame[] at logHz */, events
}
export function runMission(model, opts) -> { sim, log, summary }
export const MISSION_TYPES   // mission.js: transition-test, hover-gust, circuit, endurance-sample, delivery, inspection, go-around, survey, hover-endurance
TelemetryFrame = { t, mode, phase, sub, pos, vel, q, euler /*deg*/, omega /*deg/s*/, airspeed, groundspeed, alt, vz,
  alpha, alphaWing, beta /*deg*/, nz, rotors: [{ rpm, thrust, power, current, duty }], servos /*deg*/, tiltDeg,
  Pbus, Pavionics, Vbatt, Ibatt, soc, socEc, usedWh, battTempC, battIcell, battCurrentRatio, battOverCurrent, battPowerLimited,
  battProtection, wingLift, rotorLift, wind: [3], saturation, transition, rho }
```
- Telemetry frames carry angles in **degrees** (ready for the UI and CSV export); the simulation state stays in radians.
- `DEFAULT_ENV = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'auto', gusts: [] } }`.
- **Sensors** (`SensorModel`, profiles `realistic` (default), `ideal`, `degraded`; or the `SKY3_SENSORS` environment variable): noise, delay, pitot errors and navigation-estimate errors. `plant` perturbs only the simulated aircraft; the controller keeps the nominal model. VALIDATION.md §5.
- **Faults** (`src/sim/faults.js`): rotor `{ rotor, kind: 'fail' | 'degrade', thrustFrac, at }` and servo `{ servo, kind: 'servo-jam' | 'servo-slow' | 'servo-float', rateFrac?, at }`. PHYSICS.md §10.
- **Summary** (`Simulator.summary()`): phases with energy, distance, peak and steady power; `totalWh`, `front`, `back`, `touchdownWorst`, `gustHold`; run checks `integrity`, `extrema`, `limitExposure` (`battery`, `servo`, `propStrike`), `rotorValidity`; `servoLoads`, `landDetection`, `faults`; `battery.initialSocEc`, `initialPackTempC`, `initialUsedAh`; and `resultStatus` = `{ status, reasons, missionCriteria: 'not applied (scripts/validate.js evaluateRun)' }`. This is the simulator-level status only: where the full status would be `'pass'` it says **`'ok'`**, because the mission criteria are not applied here. The other values are the failure statuses below.
- **Result status.** `RESULT_STATUSES = ['numerical-failure', 'solver-nonconvergence', 'invalid-model-domain', 'mission-fail', 'operational-limit-violation', 'pass']`, in precedence order (the README shortens them to NUMERIC, SOLVER, DOMAIN, FAIL, LIMIT, PASS). Helpers: `resultChecks(summary)`, `resultStatus(checks)`, `scoreRun(verdict)`, `domainRobustVerdict(runs, decide)`, `statusCounts(runs)`, `RESULT_LIMITS`, `VRS_WAKE_REVS` (20), `VRS_WAKE_REVS_LONG` (50), `VRS_AVG_MAX_S`, `VRS_CORE`. They implement the status precedence and the D-G1 / D-G1b scoring of PHYSICS.md §12 and VALIDATION.md §2.4.
- **Validation.** `scripts/validate.js` adds the mission criteria (`evaluateRun`); `--check` exits with code 3 when the stored results are stale.

---------------------------------------------------------------------------------------------
## 6. Analysis (`src/analysis/`)
```js
// performance.js
export function powerCurve(model, env = {}, opts = {}) -> { points: [{ V, Pbus, mode, tiltDeg, alphaDeg, thetaDeg, feasible, ... }],
                                                            vBestEndurance, vBestRange, pHover, pAtVbe, vStall, ... }
export function enduranceEstimate(model, env, opts), enduranceBudget(bat, opts), missionProfileBudget(bat, segments, opts), enduranceThermal(model, env, opts)
export function transitionCorridor(model, env = {}, opts = {}) -> { v, tiltDeg, feasible, power, ... }
// trim.js
export function makeTrimContext(model, env), trimAt(ctx, opts), trimHover(ctx, opts), fwTrim(ctx, V, opts), bestTrimAt(ctx, V, opts),
       fwMotorOutTrim(ctx, V, rotorOut, opts), trimBranches(trims), evaluateTrim(ctx, tr)
// tradestudy.js
export const DEFAULT_WEIGHTS = { endurance: 0.30, hoverPower: 0.10, transitionEnergy: 0.10, gustHold: 0.15, complexity: 0.15, mass: 0.10, transport: 0.10 }
export const CRITERIA, WEIGHT_PROFILES
export function evaluatePreset(params, env = {}, opts = {}) -> { id, name, metrics: { ... } }   // opts.quick: static path, no missions
export function evaluateAll(list, env, opts), evaluateAllAsync(list, env, opts), scoreDesigns(results, weights = DEFAULT_WEIGHTS, opts)
// requirements.js
export function checkRequirements(model, metrics = {}, mission = null) -> [{ id: 'SKY3-001', title, status: 'pass'|'fail'|'warn'|'n/a', value, target, note }]
```
- **Trim** returns `status: 'feasible' | 'infeasible' | 'not-converged'` with `statusReason`, normalised residuals and the violated constraints. Feasible means force, moment, rotor (`|Ω̇|/Ω ≤ 1e-3 s⁻¹`) and electrical equilibrium (bus `'ok'`, `I ≤ IdisCont`, `V ≥ Vcut`, power residual ≤ 1e-6). The cruise trim follows `control.fwDiffThrust`. PHYSICS.md §11.1.
- **Budgets** integrate charge and temperature with RK4 and locate events by bisection. They return `status: 'complete' | 'infeasible' | 'partial'`, `limitsOk`, a charge reserve (`reserveFrac`, default 0.2) and the landing state with its static T/W. PHYSICS.md §11.2.
- **Trade study.** `gustHoldErrM` (scored) is the controller's hold error on its navigation estimate (`summary.gustHold.ctrlMaxM`); SKY3-009b grades the worst true-position run. More criteria and the weight profiles are in `tradestudy.js`. Results: [TRADE_STUDY.md](TRADE_STUDY.md).
- **Requirements.** `checkRequirements` grades SKY3-001 to SKY3-020 (009 split into 009a T/W and 009b gust hold); rows the simulator cannot judge are `n/a`. SKY3-009a fails for take-off T/W < 1.8 or moment-balanced landing T/W < 1.3 and warns for landing T/W < 1.8. SKY3-012 includes the strike-free tilt range (≥ 10 mm margin). SKY3-001 turns a pass into a warn when the budget's `limitsOk` is false.
- **Other modules:** `authority.js` (control-authority screen: `designAuthority`, `analysePoint`, `maxWrench`, `linearize`, `openLoopModes`, `timeDomainCheck`, `cruiseMotorOut`, `AUTHORITY_REQUIREMENTS`; PHYSICS.md §11.4), `liftingline.js` (finite-wing cross-check: `weissinger`, `prandtlLiftingLine`, `compareWing`, `KROO_KV`), `uncertainty.js` (`REGISTRY`, `PLACEMENT_REGISTRY`, `makePlan`, `latinHypercube`, `evaluateDraw`, `summarize`, `cruiseDragBudget`, `wingCalibration`, `placementRegistryMarkdown`; [PARAMETER_REGISTRY.md](PARAMETER_REGISTRY.md)), `structures.js` (preliminary structural sizing of the placement designs) and `campaign.js` (design-comparison and placement campaign definitions and aggregation).

---------------------------------------------------------------------------------------------
## 7. UI (`src/ui/`, `index.html`)

A static web app: `index.html` loads `src/ui/main.js` as a module. Serve the folder (`npm start` → `node scripts/serve.js`, port 8080; another port with `PORT=…` or `node scripts/serve.js 9000`) and open `http://localhost:8080/`. Opening `index.html` from disk does not work (browsers block module imports from `file://`); use the single-file bundle for that (§7.5).

### 7.1 Layout
- **Top bar:** tabs "Simulator", "Analysis & Trade Study" ("Analysis" below 1800 px), "Build" (§7.7) and "Autonomy" (§7.8); the Build and Autonomy views are loaded on first use (literal dynamic imports of `buildView.js` and `autonomyView.js`); preset selector and the gallery button; the **Motor placement** selector (shown only for tilt-2p2) with a "modified" chip; status chips; CSV and JSON export; help.
- **Toolbar** (above the 3-D view): Run Mission, Pause, Step (0.1 s), Reset, Speed (0.25× to 16×), Auto / Manual (mission or stick flying), Camera, and the Show toggles (HUD, Forces, Trail, X-ray, Wind, Surf ×3).
- **Left panel** with three tabs. *Vehicle*: preset brief, placement panel, derived-metrics panel (`createDerivedPanel`) and the schema-driven parameter editor (search, Reset, Import / Export design). *Environment*: temperature, elevation, wind, turbulence, gusts. *Mission*: a radio list of the mission types (all of `MISSION_TYPES` plus "Manual flight") and the mission options (take-off altitude, cruise airspeed with a default of 18 m/s, cruise and hover durations, heading; an option is shown only for the missions that use it). The app always uses the default `realistic` sensor profile; the profile can be changed only from the command line or in code (§5).
- **3-D view** (`scene.js`, `aircraftMesh.js`, `hud.js`): the app offers the cameras chase, orbit and side (`CAMERAS` in `main.js`; keys 1–3). `scene.js` also has `top` and `free` (`CAMERA_MODES`), which the scene test bench uses (§7.6). Toggles: HUD, force vectors, trail (coloured by phase), x-ray, wind, and "Surf ×3" (control-surface deflections drawn three times larger; the HUD still shows true angles). Also prop discs, ground grid, windsock and on-screen sticks.
- **Bottom dock:** live strip charts (tabs Flight, Transition, Propulsion & power, All), readouts, result line, phase / energy table and event log.
- **Analysis tab** (`analysisView.js`): power curve, transition corridor, trade study (Quick = static, Full = flies missions with 1 or 4 gust seeds; weight sliders and profiles; design-set selector: the 7 configurations, the 11 tilt-2p2 placements, or both), and the requirements checklist. It runs in a module Web Worker (the same file is the worker entry) and falls back to the main thread in chunks.
- **Dropping files anywhere on the page** (`dropFiles` in `main.js`) routes them by extension and content: STL / OBJ, CSV, drone-com JSON, a parts array and sky3-parts JSON open the Build view's import dialogs; a design or run-export JSON loads as a design (`importDesign`); a `.js` controller, a mission map JSON and a PX4 `run.json` open in the Autonomy view.
- **Keys:** Space run / pause; W / S pitch; A / D roll; Q / E yaw; R / F climb / descend (R on the ground = take-off); T transition toggle; L land; 1 / 2 / 3 cameras; H help.

### 7.2 Placement selector and gallery
For tilt-2p2 the **Motor placement** selector lists "Placement study (ref + 10 variants)" and "Sensitivity variants". The placement panel explains the selected variant (criterion badge, summary, why it was chosen) and has "Reset to placement" and "Compare placements" (opens the analysis tab with the placement set). The gallery shows the 7 preset cards and, for tilt-2p2, 11 placement cards with top-view sketches. Editing any parameter marks the design "modified" (`diffCount`). DOM-free helpers are in `src/ui/placementUi.js` (`makePlacementApi`, `resolveDesign`, `parseDesignImport`, `compareEntry`, `topViewSvg`, …). An unknown placement id falls back to `ref` with a notice.

### 7.3 State, URL and files
- **URL hash:** `#preset=<id>&placement=<id>&view=analysis|build|autonomy`, for example `#preset=tilt-2p2&placement=low-boom`. A placement alone implies tilt-2p2. The hash follows the selection, so a copied link opens the same design and view.
- **Browser storage (`localStorage`, keys prefixed `sky3:`):** `preset`, `placement`, `env`, `mission`, `speed`, `toggles`, `camera`, `ltab` (left tab), `leftCollapsed`, `dockH` (dock height), `dockTab`, `openGroups` (open editor groups), and for the analysis tab `designSet`, `weights2`, `profile2`, `gustSeeds` and `tradeCache`; for the Build view `buildConfigs` (saved drone-com documents) and `buildTab`; for the Autonomy view `autonomyCode` (the editor text) and `autonomyTemplate`. **Parameter edits are not stored**; export the design to keep them.
- **Design file** (Vehicle tab → Export / Import): `{ preset, placement, params }`, named `sky3-<preset>[-<placement>]-design.json`. Import also accepts the top-bar run export and a bare params object. Import merges top-level keys over the base preset, so an imported key replaces the whole object under it (for example all of `wing`).
- **Run exports:** CSV telemetry at 50 Hz (`sky3-<preset>-<mission>-telemetry.csv`) and JSON (`sky3-<preset>[-<placement>]-run.json`: params, environment, mission, summary, log).
- **Console:** the app object is `window.sky3` (`trimCheck(V)`, `designText()`, `importDesign(obj)`, `analysis`).

### 7.4 Boot and the mock back-end
`main.js` imports the real modules (presets, schema, builder, simulator, mission, scene, HUD, placements) dynamically. If one fails to load, the app falls back to `src/ui/mock.js` (mock presets, model, simulator and analysis) and labels it **MOCK**, so the shell stays usable while a module is broken. Check the status chips before trusting numbers.

### 7.5 Single-file bundle
`node scripts/bundle.js [--out dist/sky3-evtol-sim.html] [--strip] [--keep-worker-comments] [--artifact]` packs the app, three.js and all modules into one HTML file that runs offline from `file://`. `--strip` removes comments from the whole bundle; the embedded worker program is always comment-stripped (`scripts/lib/jsStrip.js`, a tokenizer that leaves strings, template literals and regex literals alone) unless `--keep-worker-comments` is given (the file is then about 4,500 KiB and the build fails the size limit; `--strip` gives about 3,141 KiB); `--artifact` builds the variant for a sandboxed hosted page (export buttons show a copy panel instead of downloading). The bundler needs a strict import / export style, no import cycles and literal dynamic imports; it embeds the analysis worker as text and enforces a 4 MiB size limit (the bundle was 3.75 MiB on 2026-12-25, with 45 app modules and 33 worker modules; 4,059 KiB before the worker was stripped; 3,914 KiB on 2026-12-30 with the Build and Autonomy views, 68 app modules and 47 worker modules, so the margin is still small). `export const a = …, b = …;` lists export every name (before 2026-12-30 only the first was exported, which left the WMM table bounds and the rotor validity flags undefined in the bundle). `tests/ui-bundle.test.js` builds a bundle to a temporary file and checks it; it does **not** check that the committed `dist/sky3-evtol-sim.html` is up to date. The committed bundle is a build output: rebuild it with `node scripts/bundle.js` after changing anything under `src/`, `index.html` or `vendor/` (on 2026-12-25 a rebuild was byte-identical to the committed file).

### 7.6 UI tests and the scene test bench
- Unit tests: `tests/ui-*.test.js` (coordinates, formatting, plots, panels, scene, meshes, analysis view, placement helpers, bundle and comment stripper, Build-view model `ui-build`, autonomy runner `ui-autonomy`).
- End-to-end: `node scripts/ui-smoke.js` (needs Playwright with Chromium; it starts `scripts/serve.js` itself) and `node scripts/ui-smoke.js --bundle` (checks the bundle from `file://`, with no network, inside a sandboxed iframe and with workers blocked). It covers every preset, every placement design (build and trim), hash, gallery and design-file round trips, the analysis sets and a 400 px phone layout, and the Build and Autonomy views: numeric edit, a real mouse drag and Ctrl+Z, an STL import (and a 200k-triangle STL for UI responsiveness, a timing-sensitive check), Apply to simulator, the optimizer, Apply & fly, suggestions after a flight, a suggestion's Preview / Apply / undo, an autonomy run of the pass-through template, the PX4 command and a user-code error line, plus no horizontal scroll and a one-row top bar at 1024–1366 px. `--views-only` skips the preset / placement sweep and runs only the views and layout checks. Screenshots go to `$SMOKE_OUT`.
- `dev/scene-demo.html` is a stand-alone visual test bench for `scene.js`, `aircraftMesh.js` and `hud.js`: a scripted (not simulated) flight of a hand-made tilt-2p2-like model. URL options: `t`, `pause`, `cam`, `speed`, `forces`, `xray`, `wash`, `trail`, `grid`, `frames`, `model=mock&preset=<id>`.

### 7.7 Build view (centre of mass, CAD parts, suggestions)
`src/ui/buildView.js` (DOM, three.js, vendored `OrbitControls` and `TransformControls`) on top of the DOM-free `src/ui/buildModel.js` (tested in `tests/ui-build.test.js`). It edits a **drone-com document** (the centre-of-mass calculator's format: mm, g, x forward, y left, z up, origin = the simulator datum, parts with mass, position, rotation, size, shape, colour, on / off, thrust and optimizer limits) and turns it into `params.parts` (`src/vehicle/parts.js`, SPEC §3, [docs/AUTONOMY_SIM.md](AUTONOMY_SIM.md) §5).
- **Document:** opened from the simulator's current model (`docFromModel`: every mass item becomes a part, rotors carry thrust). The generated `wiring + misc` item follows the CG of the other masses and is locked (it cannot be moved or dragged). Parts list with filter, on / off, mesh and "follows CG" tags; part editor (name, group, role, mass, position, rotation, size, shape, colour, thrust, limits, inertia); undo / redo (300 steps) and keys W (move) / E (rotate) / F (fit) / D (mirror copy across y = 0) / Del / Esc / Ctrl+Z / Ctrl+Shift+Z / Ctrl+Y. Parts move with the transform gizmo or by dragging them (horizontal plane, Shift vertical; snap 1 / 5 / 10 mm, 15°).
- **Readouts:** total mass, CG, thrust centre, CG–thrust-centre offset; for the vehicle rebuilt from the document (debounced) the simulator's `massReport` (static margin, CG in % MAC, T/W, rotor table, inertia in body FRD); the document's inertia tensor and principal moments (`inertiaTensor`, `eigSym`); a per-group breakdown. The 3-D view marks the CG, the drone-com target, the simulator CG target (`suggestionTargets`) and the neutral point.
- **Optimizer:** `optimizePlacement` on the movable parts (per-axis limits and costs from the document; "Typical movable parts" picks battery, payload and avionics ±60 mm in x); target = the simulator target, the drone-com target or a custom point; the result can be previewed (ghosts) and applied to the document. It does no collision checks.
- **Apply to simulator:** `docToParams` writes `params.parts` with the document kept as `params.parts.droneCom` (ignored by the builder). Mode *changed groups* (default) replaces only the generated groups whose parts changed (`changedGroups`, matched by group, name and occurrence) and adds parts of new groups; mode *whole design* sends `replaceGroups: ['*']` (generated masses are then frozen: the wiring item no longer scales). "Apply & fly" applies, switches to the simulator and runs the mission. A banner offers to reload when the simulator's design changed elsewhere.
- **CAD import** (Import… or drop on the page; `src/vehicle/mesh.js`): STL (binary or ASCII) and OBJ are parsed, mass properties computed per object (busy overlay; 200–350 ms for 500k triangles) and decimated for display; a dialog sets units (guessed from the extent), up axis, placement (centroid at the current CG, or CAD coordinates with an offset), mass or density, role, and a mode: add to the design (optionally replacing one generated group) or **replace everything in the simulator** (`switchOffNonMesh` in `buildModel.js` switches off every part that did not come from a mesh, keeping earlier mesh imports so several files build up the design, and the apply mode becomes whole design, `replaceGroups ['*']`; switched-off parts can be turned back on). `changedGroups` never lists `wiringMisc` (the allowance follows the other masses), and `applyParts` accepts `wiringMisc` although the builder adds it after the parts. drone-com JSON, a bare parts array, sky3-parts JSON and CSV go through a parts dialog (add or replace, origin, CSV units). A full design JSON loads as a design. Mesh display geometry is not stored across reloads (the part keeps its mass properties and bounding box).
- **Suggestions:** `suggestChanges(model, { trim, summary, log })` with a hover trim and, when there is one, the last flight. Each card shows severity, area, the change, the evidence (`<details>`), and whether the expected effect was **rebuilt and checked** (`expected.verified`) or is a **first-order estimate**. Changes to design parameters have *Preview* (ghost CG and margin) and *Apply* (`applyChange`, undoable); thermal changes, `EKF2_IMU_POS` / `EKF2_GPS_POS` and component swaps are notes ("Copy PX4 values" for the PX4 ones). The panel says that suggestions are checks against limits, never a best design.
- **Files:** saved configurations (browser storage), export as drone-com JSON, CSV or sky3-parts JSON, reload from the simulator, start from the generated design, remove CAD parts.

### 7.8 Autonomy view (autonomy-code testing)
`src/ui/autonomyView.js` on top of the DOM-free `src/ui/autonomy.js` (tested in `tests/ui-autonomy.test.js`). It runs a user-written controller against the simulator's external-control interface ([docs/AUTONOMY_SIM.md](AUTONOMY_SIM.md) §3) in the page, in time slices of the animation frame, so the page stays responsive.
- **Editor:** a text area with line numbers, templates (pass-through / logging; a raw-sensor hover hold for tilt-rotors written from IMU, baro, magnetometer and GNSS; a wrapper around the built-in mission and flight controller), open / save `.js`, Ctrl+Enter to run. The code defines `externalController(sensors, sim, dt, ctx)` and optionally `init(sim, ctx)`; `ctx` has `model`, `dt`, `state` (kept between ticks), `omegaForThrust(i, T)`, `hoverThrust()`, `builtin()` (the simulator's own controller's command for this tick), `truth()`, `plot(name, value)` and `log(…)`. Loops are guarded against hanging the page; errors (compile, syntax, runtime) are shown with the user's line number and a "Go to line" button.
- **Options:** sensor profile (realistic, degraded, ideal) and seed, duration, wind and turbulence, a mission map (built-in or uploaded, validated with `loadMissionMap`), sensor faults (JSON, AUTONOMY_SIM §1), the thermal and flown-loads monitors and the rangefinder, plot channels.
- **Output:** a chase 3-D view, a 2-D map (fence, obstacles, waypoints, track), sensor-vs-truth plots and user plots, a console (`console.log` and `ctx.log`), and a summary (outcome, map clearances and geofence breaches, thermal and loads results).
- **PX4 SITL:** the command line for `scripts/px4-sitl.js` for the current design, map and parts (copy button; download `parts.json` and the map), and replay of a `run.json` it wrote (time slider in the 3-D view, field plots, PX4 statistics). The browser cannot launch PX4 itself.
- The user code runs with the page's privileges (`new Function`); a strict content-security policy that blocks it is reported as such. The built-in-controller helper reaches the simulator's private `_missionTick`, `ctrl` and `lastSensors` (no simulator change); a controller that returns `builtin()` unchanged flies bit-identically to the internal controller (`tests/ui-autonomy.test.js`).

