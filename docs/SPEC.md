# Sky 3-1 eVTOL Simulator — Engineering Specification (v1)

This document is the **contract** between modules. Every module author must follow the
conventions, data structures and function signatures below exactly. When something is not
specified, choose the simplest physically-correct option and document it in a header comment.

Plain ES modules (`.js`, `"type": "module"`), **no build step, no npm dependencies**.
Every module under `src/` except `src/ui/` must run unchanged in Node ≥ 18 *and* the browser
(no DOM, no `fs`, no `process` in `src/core|physics|vehicle|control|sim|analysis`).
Tests use `node:test` + `node:assert/strict`, live in `tests/<module>.test.js`, and run with
`npm test`. Shared math is in `src/core/math.js` (already written — import from it; do not
re-implement vectors/quaternions).

---------------------------------------------------------------------------------------------
## 0. Conventions

| Item | Convention |
|---|---|
| Units | SI everywhere in code (m, kg, s, N, rad, W, V, A). UI converts to deg, km/h, etc. |
| World frame | **NED**: x North, y East, z Down. Ground plane is z = 0; altitude h = −z. |
| Body frame | **FRD**: x forward (nose), y right wing, z down. **Origin = vehicle CG.** |
| Quaternion | `[w,x,y,z]`, maps body → world (`qRotate(q, v_b) = v_w`). |
| Euler | ZYX aerospace (roll φ, pitch θ, yaw ψ). |
| Angular rate | ω = [p,q,r] in body frame. |
| Design frame ("datum") | Same axes as body (FRD) but origin at the **wing root quarter-chord point on the centreline**. All positions in preset params are datum-frame. The builder converts to body frame by subtracting the CG position: `p_body = p_datum − cg_datum`. |
| Rotor thrust axis `a` | Unit vector (body frame) along which the rotor's thrust force acts on the vehicle. Lift rotor in hover pose: `a = [0,0,−1]`; pusher/puller: `a = [1,0,0]`. |
| Rotor spin `s` | ±1. The rotor's angular-velocity vector is `s·Ω·a`. Aerodynamic reaction torque on the airframe is `−s·Q·a` (Q ≥ 0 when absorbing power). |
| Servo/tilt angle δ | Every hinged thing (control surface, tilt nacelle, tilt wing) is a **servo** with angle δ (rad). Geometry is defined in its δ = 0 pose and rotated by δ about the servo's hinge axis `k` (unit, body) through its `pivot` (right-hand rule, `rotateAboutPivot` in math.js). |
| Tilt-rotor hinge | `k = [0,−1,0]`, δ=0 → axis up `[0,0,−1]`, δ=+90° → axis forward `[1,0,0]`. |
| Tilt-wing hinge | `k = [0,+1,0]`, geometry defined in cruise pose (δ=0), δ=+90° rotates leading edge up (rotor axis `[1,0,0]` → `[0,0,−1]`). |
| Control surface sign | Positive deflection = trailing edge moves toward the surface's **+zAxis** (i.e. it increases that surface's CL). Horizontal surfaces: TE down. A vertical fin built with zAxis = +y: positive = TE right (pushes tail left ⇒ nose right). The allocator uses numerically computed effectiveness, so only self-consistency matters. Elevon/ruddervator mixing is done by the allocator, not by geometry. |
| Gravity | `G0 = 9.80665` m/s² (math.js). |
| Time steps | Physics `dt = 0.002 s` (500 Hz, RK4). Controller 250 Hz (every 2nd physics step). Mission/mode logic at controller rate. Telemetry logged at 50 Hz. |

> Correction (current code, physics audit):
> - **Body origin:** the state `(pos, vel)` is the *instantaneous* vehicle CG. Geometric positions (hubs, strips, bodies, contacts) are relative to the airframe origin O, which is the CG of the `δ = 0` pose; tilting assemblies move the CG away from O (F07, PHYSICS.md §2). For fixed-geometry designs, O is the CG.
> - **Rates:** `dt` and the controller rate are Simulator options (`dt`, `ctrlHz`; the decimation is derived from `ctrlHz`, and a non-integer one throws).

---------------------------------------------------------------------------------------------
## 1. Core (`src/core/`)

### 1.1 `math.js` — exists. Read it before writing code.

### 1.2 `rng.js`
```js
export function createRng(seed = 1) -> { next(): number in [0,1), normal(): standard normal, seed }
```
Deterministic (e.g. mulberry32 + Box–Muller). Everything stochastic in the sim takes an rng.

### 1.3 `atmosphere.js`
```js
export function isa(altitudeM = 0, tempOffsetC = 0) -> { T /*K*/, p /*Pa*/, rho /*kg/m3*/, a /*m/s*/, mu /*Pa·s*/ }
export function atmosphereFromSurfaceTemp(surfaceTempC, fieldElevationM = 0, heightAGL = 0) -> same
```
ISA troposphere (lapse 0.0065 K/m) with a temperature offset so that the field temperature equals
`surfaceTempC` (−10…+40 °C requirement), pressure from the standard barometric formula at
the field elevation, density from the ideal gas law (R = 287.053). Sutherland viscosity.

### 1.4 `wind.js`

> Correction (current code): `sample(t, posNED, airspeed, dt, velNED)`; when `velNED` is given the Dryden speed is max(|velNED − U_mean|, 1 m/s). `turbulence: 'auto'` means W20 = mean wind speed. The Dryden filters advance on a fixed 1 ms knot clock (`TURB_KNOT_DT`; five normals per knot in a fixed order, linear interpolation between knots), and the simulator samples wind at the step midpoint, so the wind is the same function of time for any `dt` (audit F04).
```js
export function createWindModel({ meanSpeed, meanDirDeg /*direction wind comes FROM, met. convention*/,
  turbulence /*'none'|'light'|'moderate'|'severe' or sigma number*/, gusts /*array, see below*/,
  seed, altitudeRef }) -> WindModel
WindModel.reset()
WindModel.sample(t, posNED, airspeed /*m/s, >=1*/, dt) -> windNED [3]   // air velocity w.r.t. ground
```
* Mean wind at 6 m reference height with log/power-law profile `(h/6)^(1/7)` (clamp h ≥ 0.5 m).
* **Dryden** low-altitude turbulence (MIL-F-8785C / MIL-HDBK-1797): length scales and intensities
  as functions of height and W20; shaping filters driven by white noise from rng, discretised
  exactly (or with bilinear transform) at the sample dt; frozen-turbulence assumption uses
  `airspeed` (floor 1 m/s so hover still gets turbulence via mean wind). Output in NED using the
  mean-wind direction for the longitudinal axis.
* **Discrete gusts**: each gust `{ tStart, duration, amplitude /*m/s*/, dirDeg, vertical /*bool*/ }`
  uses the 1-cosine shape `v = A/2 (1 − cos(2π τ/duration))`.
* `sample` must be deterministic for a given seed and call sequence.

### 1.5 `integrator.js`
```js
export function rk4Step(deriv /*(t, x: Float64Array) => Float64Array*/, t, x, dt) -> Float64Array
export function eulerStep(deriv, t, x, dt) -> Float64Array
```
> Correction (current code): the plant uses the allocation-free `rk4StepInto(deriv, t, x, dt, ws)` with a workspace from `rk4Workspace(n)`. It gives the same result as `rk4Step`.

### 1.6 `filters.js`
```js
export class LowPass2 { constructor(cutoffHz, sampleHz, initial = 0); update(x); reset(x); get value }
// 2nd-order Butterworth (bilinear), works on numbers; LowPass2Vec for arrays of fixed length.
export class LowPass2Vec { constructor(n, cutoffHz, sampleHz); update(arr) -> Float64Array; reset(arr) }
export class RateLimiter { constructor(ratePerSec, initial); update(target, dt) }
```

---------------------------------------------------------------------------------------------
## 2. Physics (`src/physics/`)

### 2.1 Lifting surfaces — `aero.js`

> Correction (current code): the flap moment factor comes from thin-airfoil theory for the flap chord (`flapMomentFactor`), not the fixed 0.6; downwash is applied as a vertical flow deflection; a `DragBody` may carry a fuselage Munk moment (`munk: { pitch, yaw }`).
>
> Correction (current code, physics audit):
> - **`washFrom`** accepts `'all' | 'none' | [rotor ids, names or 'own'] | { only: [...] } | { exclude: [...] }`, compiled by `rotor.resolveWashSelector` (F08).
> - **Moving bodies:** a `DragBody` attached to a tilt servo carries `tiltServo`, `pivot` and `hinge`. It moves and turns with its assembly, the drag law is applied in its local axes (`aero.bodyPose`), and the hinge velocity `δ̇ k × (r − p)` enters its air velocity, as for tilting strips (F05, F06).
> - **Moments:** M from `surfaceForces` and `bodyDragForces` is about the airframe origin O; `model.js` moves it to the CG.
> - **`liftingSurfaceCoeffs` signature:** `liftingSurfaceCoeffs(alpha, deltaEff, surface, tauStrip, out, xDyn, wDyn, maxDelay)`, where `xDyn` is the dynamic-stall separation state.
> - **New context fields:** `ctx.ds` (aerodynamic-state access), `servoRate`, `hingeM` and `noAlphaMean`.
> - **Flap-dependent stall:** `flapStallAlpha(surface, deltaEff, tau)` returns the flap-dependent stall edge (F15; the controller uses it, D-G17).
> - **Defaults:** `DYN_STALL_DEFAULTS = { T1: 3, T2: 1, maxDelay: 15°, vLow: 1 m/s, tauMin: 2 ms }`.
> - **Downwash:** faded to 0 below 2 m/s with a C¹ ramp in V², and lagged by `τ_d = l_t/V` when `model.aero.downwashLag`.

A **Surface** (produced by the builder) is a lifting panel split into spanwise **strips**.

```js
Surface = {
  name, group /* 'wing'|'htail'|'vtail'|'canard'|'rearwing'|'fin' */,
  // panel local axes at servo δ = 0 (body frame unit vectors):
  xAxis /* chordwise, pointing FORWARD (toward leading edge) */,
  zAxis /* normal; lift at α=0 acts toward −zAxis ("up" for a horizontal wing) */,
  yAxis /* = cross(zAxis, xAxis) (spanwise) */,
  strips: [{ pos /* body-frame quarter-chord point of the strip at δ=0 */, area, chord, span }],
  AR /* effective aspect ratio of the whole lifting surface (both sides) */,
  e /* Oswald efficiency */, CLalpha /* 3-D lift slope, per rad (builder computes) */,
  airfoil: { cl0, clmax, alphaStall /*rad, positive*/, cd0, cm0, cd90 /* flat-plate normal-force coef */ },
  eta /* dynamic-pressure ratio (tail efficiency), 1 for wing */,
  incidence /* rad, rotation about yAxis of the chord line relative to xAxis, nose up positive */,
  flaps: [{ servo /*index into model.servos*/, strips /*array of strip indices*/, tau /*flap effectiveness*/, gain /* +1 or −1 multiplier on servo angle */ }],
  tiltServo /* −1 or servo index (tilt-wing) */, pivot, hinge /* if tiltServo ≥ 0 */,
  downwash: null | { fromGroup: 'wing', dEpsDAlpha, eps0 },   // applied to this surface's α
  washFrom: 'all' | [rotor indices] | 'none'                 // rotors whose slipstream may hit it
}
```

```js
export function surfaceForces(surface, ctx, out /*optional details array*/) -> { F:[3], M:[3] }   // body frame, M about CG
export function bodyDragForces(bodies, ctx) -> { F, M }
export function liftingSurfaceCoeffs(alpha, deltaEff, surface) -> { CL, CD, Cm, sigma }
export function lowSpeedCLalpha(AR, clAlpha2D = 2*Math.PI, sweepRad = 0) -> CLalpha  // Helmholtz/DATCOM
ctx = {
  vBody /* CG velocity w.r.t. ground, body frame */, omega, windBody /* air velocity w.r.t ground, body */,
  rho, servoPos /* Float64Array */, washAt /* (pBody) => air velocity induced by rotors at that point, body frame */,
  alphaWing /* reference wing angle of attack for downwash (rad) */, sigmaWing /* wing stall blend 0..1 */
}
```

**Per strip** (position `r` = strip point rotated by tilt servo if any; axes likewise rotated, then
the incidence rotation about yAxis):
1. Air-relative velocity of the strip: `V = vBody + ω×r − windBody − washAt(r)`.
2. In-plane components `u = V·x̂p`, `w = V·ẑp`; `α = atan2(w,u)` (full ±π); `V2 = u²+w²`;
   `q = ½ ρ V2 η`. (Spanwise component ignored.) If `downwash`, `α −= (1−σ_w)(eps0 + dEpsDAlpha·alphaWing)`.
3. Flap: `δe = Σ gain·servoPos[servo]` for flaps covering this strip.
4. Coefficients — Beard & McLain blending over the full range:
   `σ(α) = (1 + e^{−M(α−α0)} + e^{M(α+α0)}) / ((1 + e^{−M(α−α0)})(1 + e^{M(α+α0)}))`,
   `M = 40`, `α0 = alphaStall` (clamp exponents to avoid overflow).
   Attached: `CLa = cl0 + CLalpha·α + CLalpha·tau·δe`; `CDa = cd0 + CLa²/(π e AR)`;
   `Cma = cm0 − 0.6·tau·δe` (flap nose-down moment; refine from research).
   Flat plate: `CN = cd90·sin α`, `CLf = CN cos α + 0.5·CLalpha·tau·δe·cos²α·0` (flap ≈ ineffective
   when stalled — keep a small residual `0.25·tau·δe` normal-force increment), `CDf = cd0 + CN sin α`,
   `Cmf = −CN·(xcp(α) − 0.25)` with `xcp(α) = 0.5 − 0.25 cos α`.
   Blend: `C = (1−σ) C_attached + σ C_flat`.
5. Directions in the strip x–z plane: `d̂ = −(u x̂p + w ẑp)/√V2`, `l̂ = (w x̂p − u ẑp)/√V2`.
   `F = q·area·(CL l̂ + CD d̂)`; `M = r×F + q·area·chord·Cm·ŷp`.
6. Return accumulated F, M (and optional per-strip details: α, CL, q, F for visualisation).

`bodyDragForces`: each `DragBody = { name, pos, CdA:[x,y,z] /*m², body axes*/ }`;
`V = vBody + ω×pos − windBody − washAt(pos)`, `F_i = −½ ρ |V| CdA_i V_i`; `M = pos × F`.

### 2.2 Rotors — `rotor.js`

> Correction (current code): the table spans λc −0.30 to 3.0 and μ 0 to 0.9 and adds hub roll moment. Folding props (`fold`) blend to `foldedCdA` drag when stopped in forward axial flow. `rotorAero` takes an optional `groundDist` (ground effect). The wake is a skewed cylinder with mass-conservation contraction, faded between 5R and 8R.
>
> Correction (current code, physics audit):
> - **Signature:** `rotorAero(rotor, Omega, vRelHub, axis, rho, groundDist, out)`. The optional `out` record makes the call allocation-free.
> - **Grid:** `defaultLamGrid()` has 95 nodes, refined to 0.01 and 0.0125 in the cruise band; `defaultMuGrid()` has 21 nodes. `CT`, `CQ` and `λi` are interpolated in μ² in the first μ cell (G15).
> - **Extra outputs:** `lamH`, plus the validity fields `tableWeight, offTable, vrs, vrsRatio, negThrust, solverFlag, stallFrac, revFrac, foldFrac, tipMach` and `validFlags`, with bits `VALID_OFF_TABLE = 1, VALID_VRS = 2, VALID_NEG_THRUST = 4, VALID_SOLVER = 8, VALID_FOLDED = 16` and `VRS_BAND = [−2, −0.25]` (F10).
> - **Wash:** `rotorWashVelocity(rotorStates, pBody, sel)` takes a compiled selector. `packRotorWash` and `rotorWashPackedInto` are a bit-identical packed fast path. No rotor's inflow contains another rotor's wake.

```js
Rotor = {
  name, D, R, pitch /* m, geometric pitch length */, blades, spin /* ±1 */,
  hub /* body-frame hub at δ=0 */, axis /* unit thrust axis at δ=0 */,
  tiltServo /* −1 | servo index */, pivot, hinge,
  role /* 'lift' | 'cruise' | 'tilt' */, fwMode /* 'off' | 'thrust' */,
  motor: { Kv /*rpm/V*/, Rm /*ohm*/, I0 /*A*/, Imax /*A*/ }, escEff /*0.95*/,
  J /* rotor+bell inertia kg m² */, blade: { chordRatio75 /* c/R at 75% */, taper, cla, alpha0, cd0, cd2, clmax },
  table /* RotorTable, created by buildRotorTable */
}
export function buildRotorTable(rotorGeom, opts) -> RotorTable
RotorTable = { lam: Float64Array /*axial inflow ratio grid λc = Vax/(ΩR)*/, mu: Float64Array /*advance ratio grid*/,
               CT, CQ, CH: Float64Array (row-major [iLam*nMu + iMu]), CT0, CQ0, FM0, key }
export function rotorAero(rotor, Omega, vRelHub /* hub velocity relative to AIR, body frame */, axis, rho)
  -> { T, Q, Hvec /*[3] in-plane force, body frame*/, F /*[3] total force body*/, vi /*induced vel m/s*/,
       lamC, mu, Pmech /* Q*Omega */, wakeDir /*[3] unit*/ }
export function omegaForThrust(rotor, T, vRelHub, axis, rho, OmegaMax) -> Omega
export function rotorWashVelocity(rotorStates /* [{hub, axis, R, vi, wakeDir}] */, pBody) -> [3] // body frame air velocity
export function rotorAxisAndHub(rotor, servoPos) -> { axis, hub }
```
* Non-dimensionalisation: `T = CT ρ A (ΩR)²`, `Q = CQ ρ A (ΩR)² R`, `H = CH ρ A (ΩR)²`, `A = πR²`.
  Inflow: `Vax = vRelHub·a` (**positive when air enters the disk from the front**, i.e. the
  rotor moves along +a: climb for a lift rotor, forward flight for a pusher), `Vip = vRelHub − Vax·a`,
  `λc = Vax/(ΩR)`, `μ = |Vip|/(ΩR)`. The H-force opposes `Vip`.
* Table: blade-element integration (≥ 10 radial stations 0.15R…R with Prandtl tip loss, ≥ 12
  azimuth stations) with uniform inflow solved by Glauert's formula
  `λ = λc + λi, λi = CT / (2√(μ² + λ²))` (damped fixed-point / Newton). Section pitch from geometric
  pitch: `θ(r) = atan(pitch / (2π r))`. Use the empirical vortex-ring correction (Leishman/Johnson)
  when `λc < 0` and μ small. Grid covers at least `λc ∈ [−0.25, 0.6]`, `μ ∈ [0, 0.6]`.
  Cache tables by geometry key (identical rotors share one table).
* **Zero / low rotation and out-of-grid inflow** must be continuous and bounded: blend toward a
  stopped/windmilling-blade drag model `F = −½ ρ CdA_blades |V| V` when `ΩR` is small compared with
  `|V|` (e.g. weight by `smoothstep` on `ΩR/(|V|+1e-3)`), so a stopped lift prop in cruise gives a small
  drag and no NaN.
* `wakeDir = normalize(−vRelHub − vi·a)` (wake convects with the air). `rotorWashVelocity` sums,
  over rotors, the induced air velocity at point p: with `d = (p−hub)·wakeDir`, radial distance
  `ρ⊥ = |(p−hub) − d·wakeDir|`; for `0 < d < 8R` and `ρ⊥ < Rw(d)` the induced air velocity is
  `−a · vi·(1 + d/√(R²+d²))` (actuator-disk wake), with contracted radius `Rw = R·√(vi/vw)`,
  smoothly faded over the last 20 % of radius and beyond 5R axially.
* `omegaForThrust`: invert T(Ω) at the given inflow (secant/Newton, ≤ 8 iterations, clamp
  `[0, OmegaMax]`). Used by the controller to turn thrust commands into RPM commands.

### 2.3 Motor + ESC — `motor.js`

> Correction (current code): current is clamped to [−I_brake, Imax] (not −0.3·Imax); the ESC actively brakes and regenerates, so bus power can be negative.
>
> Correction (current code, audit F01): the plant uses the bus-coupled split `escPrepare(rotor, OmegaCmd, Omega, Qload, out)`, which gives the voltage-independent part, and `escAtBus(prep, Vbus, k, powered, out)`, which gives the operating point at the solved bus voltage with the motoring current commands scaled by the shed factor `k`. `propulsion.solveBus(preps, n, net, out)` solves pack, bus and ESCs simultaneously; its status is `'ok' | 'limited' | 'regen-limited' | 'brownout'`. The motor energy balance `V_t·I = Q_m·Ω + I²R_m + K_t·I0·Ω` holds exactly, and the ESC loss is on the bus side. `escGovernor` and `motorCurrent` remain as the single-voltage form.
```js
export const kvToKt = (Kv) => 60 / (2*Math.PI*Kv);          // N·m/A  (= V·s/rad)
export function motorCurrent(motor, Vapplied, Omega) -> I   // (V − Ω·Kt)/Rm, clamp [−0.3·Imax, Imax]
export function motorTorque(motor, I, Omega) -> Qm          // Kt·(I − I0·sign(Ω))  (I0 only when spinning)
export function escGovernor(rotor, OmegaCmd, Omega, Vbus, Qload) -> { duty /*0..1*/, Vapplied }
  // feed-forward duty = (OmegaCmd·Kt + (Qload/Kt + I0)·Rm)/Vbus  + Kp·(OmegaCmd − Omega)/(Vbus/Kt), clamp [0,1]
  // OmegaCmd ≤ 0 ⇒ duty 0 (motor coasts / is braked by the ESC: apply small active-braking current)
export function motorElectricalPower(I, Vapplied, escEff) -> P_bus   // Vapplied·I/escEff for I>0, ≈0 (no regen) otherwise
export function omegaDot(rotor, Qm, Qaero) -> (Qm − Qaero)/J
```

### 2.4 Battery — `battery.js`

> Correction (current code): resistance is Arrhenius with B = 2000 K (×2.44 at −10 °C), and the pack temperature is a state with a lumped thermal model (`packThermal`, `packTempRate`).
>
> Correction (current code, audit F02 / F19):
> - **Charge state:** the conserved state is the charge drawn `usedAh`. `socEc(usedAh) = 1 − usedAh/C_nom` sets the OCV (`ocvQ`); `socDel(usedAh, T) = 1 − usedAh/C_del(T)` sets the resistance rise and exhaustion (`packRQ`, `terminalVoltageQ`, `stateAt`).
> - **Limits:** `limitsAt(usedAh, T, out)` returns `{ IdisCont, IdisMax (enforced), IchgMax, Vcut, Vmin, Vmax, socDel, exhausted, full }`, shared by plant, trim, static T/W and budgets.
> - **Spec fields:** `maxCellPulseA` (optional) and `minCellV` / `maxCellV` (chemistry defaults 2.5 / 4.20 V Li-ion).
> - **Other API:** `chargeAtCutoff`, `usableWhQ` and `tempRateQ`. The one-SoC helpers (`soc`, `packOCV`, `packR`, `terminalVoltage`) keep their old form, exact at 25 °C.
```js
export function createBattery(spec, tempC) -> BatteryState-less helper:
  { packOCV(soc), packR(), capacityAh, nominalWh, usableWh, terminalVoltage(soc, I), soc(usedAh), cutoffV, maxCurrent, mass }
spec = { chemistry: 'liion'|'lipo', S, P, cellAh, cellR0 /*ohm @25C*/, cellMass, cutoffPerCell, maxCellA }
```
* OCV(SoC) per chemistry as a ≥ 11-point table (from research §1), interpolated.
* Internal resistance rises in the cold (`R(T) = R25·exp(k·(25−T)/…)`, ≈2× at −10 °C) and capacity
  derates in the cold (≈85–90 % at −10 °C).
* `terminalVoltage = S·(OCV(soc) − I_cell·R_cell)`, `I_cell = I/P`. Never below 0.

### 2.5 Ground contact — `ground.js`
```js
export function contactForces(contacts, posNED, q, vNED, omega) -> { F /*body*/, M /*body*/, normalTotal, touching, maxPenetrationRate }
contact = { name, pos /*body*/, k /*N/m*/, c /*N·s/m*/, mu /*friction*/ }
```
Penalty spring-damper on penetration `pen = z_world(point) > 0`, normal force `max(0, k·pen + c·ṗen)`
along world −z, regularised Coulomb friction `−μN·v_t/ max(|v_t|, 0.05)` (world horizontal), converted
to body frame; moments about CG.

### 2.6 Dynamics assembly — `model.js` (integration wave)
```js
export function createPhysics(model) -> Physics
Physics.initialState({ pos, q, vel, omega }) -> SimState
Physics.step(state, cmd, env, dt) -> SimState                // RK4 over rigid body + rotor speeds + battery
Physics.evaluate(state, cmd, env) -> Eval                   // forces & everything for telemetry/sensors
SimState = { t, pos, vel, q, omega, rotorW: Float64Array, servo: Float64Array, usedAh, usedJ }
cmd = { rotorOmegaCmd: Float64Array, servoCmd: Float64Array }
env = { rho, tempC, windNED, g: G0, battery /*from createBattery*/ }
Eval = { Fbody, Mbody, specificForce /*body, non-gravitational accel (accelerometer)*/, omegaDot, vDotNED,
         airVelBody, airspeed, alpha, beta, rotors: [{ T, Q, Omega, I, Pbus, duty, axis, hub, vi }],
         surfaces: [{ name, F, M, strips }], gear: {...}, Pbus, Ibatt, Vbatt, soc, wingLift, rotorLiftVert }
```
Rigid body: `m v̇ = R(q)·F_b + m g`; `I ω̇ = M_b − ω×(Iω + h_rot)`, with rotor angular momentum
`h_rot = Σ s_i J_i Ω_i a_i` (gyroscopic) and motor reaction torque `−s_i Q_motor,i a_i` included in `M_b`.
Servo positions update once per physics step outside RK4: first-order lag (τ) + rate limit + clamp.

> Correction (current code, physics audit; PHYSICS.md §1–§7):
> - **`SimState` fields:**
>   - integrated: `battTempC`, the energy accumulators `usedChemJ, ohmicJ, regenEscJ, regenAcceptedJ, regenDissipatedJ, shedJ`, and `aeroState` (Float64Array of dynamic-stall and downwash-lag states; null = not initialised, i.e. static equilibrium);
>   - discrete: `servoRate`, `servoLoad`, `servoAcc`, `servoHinge`, `servoStats`, `battStats` (protection state, latched brownout).
> - **`initialState`** takes `{ pos, vel, q, omega, rotorW, servo, battTempC }`.
> - **Moving assemblies (F07):** with them, `I(δ) ω̇ = M_cg − ω×(Iω + h_rel + h_rot) − İω − ḣ_rel − Σ s J Ω ȧ`, plus a momentum-conserving impulse at servo-rate changes.
> - **Tilt-servo rate (F22):** a tilt servo's rate is also limited by its torque–speed line (`servo.actuator`).
> - **Extra `Physics` methods:**
>   - `wrench(state, cmd, env)` returns `{ Fbody, Mbody }`, bit-identical to `evaluate` without the detail records. The returned arrays are scratch buffers; copy them before the next call.
>   - `aeroEquilibrium(state, cmd, env)` returns the static aerodynamic states.
>   - `massProperties(servo, rate)` returns the CG offset, `I(δ)` and `h_rel`.
>   - `restingZ(q, servo)`, `actuatorWrench(...)` and `surfacesWrench(...)` are the controller-side model.
>   - `aeroStates` is the state layout.
> - **Extra `Eval` fields:**
>   - electrical: `elec { status, limit, Vbus, Ibatt, k, Preq, Pdelivered, Pshed, Pterm, Pchem, Pohm, Pdump, residualW, residualRel, limits }`, `usedAh`, `socEc`, `battOCV`, `battR`, `battProtection`, `battTempC`;
>   - rotors: `rotorOmegaDot`;
>   - mass and servos: `cgOffset`, `inertiaCG`, `servoLoads`, `servoStats`;
>   - aerodynamics: `wingSeparation`, `stallLoad`, `aeroModel`, `aeroStateDot`.
>   - The per-rotor records add `Pelec`, `Pshaft`, `Pcopper`, `Pnoload` and `Pesc`.
> - **Switches:** `model.aero = { dynamicStall, downwashLag, flapStall, dsT1, dsT2, dsMaxDelay }` (builder `AERO_DEFAULTS`, all on).

---------------------------------------------------------------------------------------------
## 3. Vehicle (`src/vehicle/`)

### 3.1 `VehicleModel` (output of `buildVehicle(params)`)

> Correction (current code): `transition.tiltRate` is a fraction of hover-to-cruise travel per second, not rad/s (also applies to §4.5).
```js
VehicleModel = {
  id, name, config /* see presets */, vtolType /* 'tiltrotor'|'standard'|'tailsitter'|'tiltwing' */,
  params /* deep copy of input params */,
  mass, cgDatum /*[3]*/, inertia /*3x3 about CG, body*/, inertiaInv,
  ref: { S, b, c /*MAC*/, AR },
  surfaces: [Surface], bodies: [DragBody], rotors: [Rotor], servos: [Servo], contacts: [Contact],
  battery: spec, avionicsPowerW,
  components: [{ name, group, mass, pos /*body*/, dims, shape }],     // mass breakdown
  geometry: { parts: [Part] },                                          // for 3-D rendering (§3.3)
  transition: {...}, control: {...},                                    // copied/derived from params (§4)
  derived: { wingLoading, diskLoading, staticMarginEst, transport: {...}, ... }
}
Servo = { name, kind: 'surface'|'tilt', min, max, rate /*rad/s*/, tau /*s*/, init, allocate /*bool: controller may use it for moments*/ ,
          hoverAngle, cruiseAngle /* tilt servos only */ }
```
Servo indices are stable: surfaces reference servos by index; tilt servos list `rotors` and
`surfaces` they carry.

> Correction (current code, physics audit):
> - **`VehicleModel` additions:**
>   - `assemblies: [{ servo, mass, cm, inertia, pivot, hinge, ... }]`: the rigid sub-assemblies each tilt servo turns (F07);
>   - `aero` (the switches of §2.6).
> - **`Servo` additions:** tilt servos carry `actuator` (`TILT_SERVO_DEFAULT`: 3.43 N·m stall, 7.5 rad/s, 7.4 V, 5 A, efficiency 0.9, merged with `params.….tilt.servo`; F22).
> - **Tilt limits:** tilt-servo limits lie inside the strike-free range from `tiltClearanceSweep(model, { stepDeg, marginM, extendDeg })`, with `TILT_STRIKE_MARGIN = 0.010 m`. The range is reported in `derived.propClearance.tilt` and `derived.tiltOk`, and checked by SKY3-012.
> - **Stall speed:** `derived.vStall` is the clean 1-g estimate from the 2-D airfoil `clmax`. The trim stall speed is `performance.powerCurve().vStall`.

### 3.2 Params & presets — `presets.js`, `schema.js`, `builder.js`, `massprops.js`
* `PRESETS`: array of 7 param objects (ids below). `getPreset(id)` returns a deep copy.
  1. `tilt-2p2` — **MAIN**: 4 motors, two front tilting (on booms ahead of the wing), two rear fixed lift (stop in cruise), twin booms + tail.
  2. `osprey` — wingtip twin tilt-rotor (pitch via collective nacelle tilt, yaw via differential tilt, roll via differential thrust).
  3. `quadplane` — 4 fixed lift rotors on twin booms + 1 pusher.
  4. `tilt-tri` — 2 front tilting + 1 rear lift rotor with yaw-tilt servo.
  5. `tailsitter-quad` — 4 motors on a flying wing with fins; whole aircraft pitches 90°.
  6. `tiltwing-tandem` — front and rear wings tilt, 2 rotors on each.
  7. `tilt-quad` — 4 tilting rotors (all used in hover; in cruise all four provide thrust or rear two stop—preset choice).
* Each preset: `{ id, name, config, vtolType, summary, pros:[], cons:[], examples:[], recommended?: bool, …design params }`.
* `PARAM_SCHEMA`: array of `{ key /*dot path*/, group, label, unit, min, max, step, type:'number'|'select'|'bool', options?, configs?: [ids], help }`
  describing every user-editable number (mass items, wing, tail, fuselage, booms/rotor layout,
  prop D/pitch, motor Kv/Rm/I0/Imax, battery S/P/cell, transition params, controller bandwidths).
  UI renders the form from this schema and calls `buildVehicle` on change.
* `buildVehicle(params) -> VehicleModel` — must be deterministic and fast (< 20 ms excluding rotor tables).
  Computes component masses (structure from areal/linear densities unless overridden), CG, inertia
  (parallel-axis theorem over components with simple shapes), surfaces+strips (≥ 6 strips per wing
  half, ≥ 2 per tail panel), rotors, servos, contacts (gear sized for ~1.5 cm static deflection,
  ζ≈0.6), drag bodies, geometry parts, derived metrics, and **transport check** (SKY3-014: every
  part ≤ 995 × 515 mm cross-section through the opening and packs on the 1065 × 945 floor; wing
  splits into `wing.panels` pieces).

### 3.3 Geometry parts (for the renderer; body frame, metres)
```js
Part = { id, parent /* part id or null */, type, servo /* −1 or index: rotates with that servo about pivot/hinge */, pivot, hinge, color, ...typeFields }
types:
 'fuselage' { center, length, width, height, noseFraction }
 'panel'    { rootLE, tipLE /*[3] leading-edge points*/, rootChord, tipChord, thickness /*t/c*/, normal /*zAxis*/, surface /*index*/ }   // wings, tails, fins
 'flap'     { hingeRoot, hingeTip /*hinge line points*/, rootChord, tipChord, normal, servo }   // control surfaces (rotate about hinge line)
 'boom'     { start, end, radius }
 'nacelle'  { center, axis, length, radius }      // motor pod; tilts with servo
 'prop'     { rotor /*index*/, hub, axis, radius, blades }   // spun by renderer at rotorW
 'gear'     { points: [[3]...], attach: [[3]...] }
 'box'      { center, size:[3], label }           // payload bay, battery, avionics (x-ray view)
```

---------------------------------------------------------------------------------------------
## 4. Control (`src/control/`)

Architecture (PX4-like cascade, inner loop = **INDI** with WLS control allocation):

```
mission / manual ─► VTOL mode manager (vtol.js) ─► outer loops (mc.js | fw.js) ─► attitude (attitude.js)
     ─► INDI rate/force increments ─► WLS allocator (allocator.js) ─► rotor Ω cmds + servo cmds
```

### 4.1 `allocator.js`
```js
export function wlsAlloc({ B /* k×m rows=virtual controls, cols=actuators */, v /* k desired increments */,
   Wv /* k weights */, Wu /* m weights */, ud /* m preferred increments */, umin, umax /* m increment bounds */,
   gamma = 1e4, u0 /* warm start */, maxIter = 100 }) -> { u, iterations, saturated: boolean[], residual }
```
Härkegård (2002) active-set WLS: minimise `‖Wu(u−ud)‖² + γ‖Wv(Bu−v)‖²` s.t. `umin ≤ u ≤ umax`.
Must match a brute-force/projected-gradient QP reference in tests to 1e-6 on random problems, handle
rank-deficient B (columns of zeros) and infeasible v (saturation), and be fast (k ≤ 6, m ≤ 14).
```js
export function computeEffectiveness(model, physicsHelpers, ctx) -> { B /*6×m*/, columns: [{kind:'rotor'|'servo', index}] }
```
Rows `[Fx, Fy, Fz, L, M, N]` (body). Rotor columns are per newton of thrust:
`[a; r×a − s·(Q/T)·a]` with `Q/T` from the rotor table at the current operating point. Servo columns
(surfaces and allocatable tilt servos) by central finite differences of the aero/rotor force model at
the current state (±0.02 rad). Columns for actuators disabled in the current mode are zero.

### 4.2 `attitude.js`
```js
export class AttitudeController {
  constructor({ kAtt:[3] /*rad/s per rad*/, kRate:[3] /*1/s*/, rateMax:[3], yawWeight })
  rateSetpoint(q, qSp, yawRateFF = 0) -> omegaSp  // quaternion error with yaw de-prioritisation (PX4 style: reduced-attitude first)
  angularAccelSetpoint(omega, omegaSp, omegaSpDot = [0,0,0]) -> alphaDes // kRate·(ωsp−ω) + ff
}
export function attitudeFromThrustAndYaw(thrustDirNED /*unit, direction the thrust FORCE should point*/, yaw, thrustAxisBody=[0,0,-1]) -> q
```
### 4.3 `mc.js` — multicopter outer loops
```js
export class McPositionController {
  constructor({ kPos:[h,v], kVel:[h,v], kVelI:[h,v], velMax:{h,up,down}, accMax:{h,v}, tiltMax })
  update(dt, { pos, vel }, { posSp?, velSp?, velFF?, accFF? }) -> { accSpNED, velSpNED }
}
```
### 4.4 `fw.js` — fixed-wing outer loops

> Correction (current code): the default guidance period is 15 s with damping 0.75.
```js
export class Tecs { constructor(opts); reset(trim); update(dt, { h, hDot, V, Vdot }, { hSp, Vsp }) -> { thrust /*N*/, pitchSp /*rad*/ } }
export class LateralGuidance { constructor(opts); update({ posNED, velNED, V }, { lineStart, lineEnd } | { center, radius, dir } | { course }) -> { rollSp, courseSp } }
```
Standard TECS (Lambregts): specific total-energy-rate error → thrust (PI, output N with trim
estimate m·g·(γ + V̇/g) + drag integrator), energy-balance-rate error → pitch (PI). Lateral:
L1/NPFG-style line following → course → coordinated roll `φ = atan(V·χ̇/g)`, roll limit 30°.

### 4.5 `vtol.js` + `controller.js` (integration wave)

> Correction (current code): the INDI filters are 10 Hz (moments) and 3 Hz (force channels), not 25 Hz. Transition weights are [6,0,10,100,100,5] (tailsitter and FW-like phases differ). The controller also has an attitude/rate quad-chute and a turbulence-aware back-transition margin (`DEFAULT_TRANSITION` in `vtol.js`).
```js
export class FlightController {
  constructor(model, physicsHelpers, opts)
  reset(state)
  update(dt, sensors, request) -> { rotorOmegaCmd: Float64Array, servoCmd: Float64Array, status }
}
sensors = { t, pos, vel, q, omega, omegaDot, specificForce, airVelBody, airspeed, rotorW, servo, rho }
request = { mode: 'auto'|'manual', missionItem | manualSticks, ... }
status = { mode, phase, transition: 0..1, tiltDeg:[...], saturation, alloc: {...}, setpoints: {...} }
```
INDI: filtered (2nd-order 25 Hz) angular acceleration and specific force are compared with the
desired values; increments `ΔM = I(α_des − ω̇_f)`, `ΔF = m(f_des − f_f)` (force rows used per mode),
allocated with WLS around the filtered actuator state; FW thrust row may be absolute (TECS thrust minus
current actuator Fx). Mode weights (Wv) per mode: MC `[Fx:0|tailsitter 10, Fy:0, Fz:10|tailsitter 0, L:100, M:100, N:5]`,
transition `[3,0,10,100,100,5]`, FW `[3,0,0,100,100,20]`.

> Correction (current code, physics audit; CONTROL.md):
> - **Sensor packet additions:** `windNED` (the estimate), `windValid`, `windFusing`, `windResetCounter`, `windResetDelta` (D-G7 reset convention) and `Vbatt`. `truthGearTouching` is logged only; the controller ignores it unless `control.landDetector = 'truth-contact'` (A/B).
> - **Landing:** detected from measured signals (`control.landDetect`).
> - **INDI:** adds `M_asm = −ḣ_rel,f` for moving assemblies.
> - **Airplane-mode allocation** follows `control.fwDiffThrust` (`'auto' | 'off' | 'yaw' | 'on' | { roll, pitch, yaw }`; shared primitives `FW_POLICY`, `parseFwDiffThrust` and `surfaceAuthority` in `effectiveness.js`).
> - **α protections** use `aero.flapStallAlpha` at the measured flap positions (D-G17).

Transition params (per preset):
```js
transition = { vTrans, vBlend, tiltP1 /*0..1 fraction of hover→cruise*/, tiltRate /*rad/s*/, tiltSchedule /*[[V, frac],...]*/,
  accelFront /*m/s²*/, pitchFront /*rad*/, frontTimeout, decelBack /*m/s²*/, vHover /*m/s → declare MC*/, backTimeout,
  pitchBackMax, liftRampDown /*s*/, tailsitterPitchRate /*rad/s*/, minAltitude }
```

---------------------------------------------------------------------------------------------
## 5. Simulation (`src/sim/`) (integration wave)

> Correction (current code): the constructor option is `missionType` (plus `missionOpts`, `sensors`, `plant`). `SensorModel` adds noise, delay, pitot errors and navigation-estimate errors (profiles `realistic` default, `ideal`); `plant` perturbs the simulated aircraft only. See `docs/VALIDATION.md` §5. The summary object also differs from the sketch below: it has `totalWh`, `front`, `back`, `touchdownWorst`, `gustHold` and steady-power fields, and no `totals`, `landedVz` or `maxTiltErr` (see `Simulator.summary()`). `runMission` returns `{ sim, log, summary }`.
```js
export class Simulator {
  constructor(model, { env: { tempC, elevation, wind: {...} }, mission, seed, realtime })
  reset(); step(dtWall) /* fixed substeps */; snapshot() -> TelemetryFrame; log /* Telemetry */; events
  setManual(sticks); command(name)
}
export function runMission(model, opts) -> { log, summary: { phases:[{name, t0, t1, energyWh, distance, peakPowerW, altLoss}], totals, crashed, landedVz, maxTiltErr, ... } }
TelemetryFrame = { t, mode, phase, pos, vel, q, euler, omega, airspeed, groundspeed, alt, vz, alpha, beta, nz,
  rotors:[{rpm, thrust, power, current, duty}], servos:[rad], tiltDeg:[], Pbus, Pavionics, Vbatt, Ibatt, soc, usedWh,
  wingLift, rotorLift, wind:[3], saturation, transition }
```

> Correction (current code, physics audit):
> - **Simulator options:** `dt`, `ctrlHz` (or `ctrlEvery`), `logHz`, `initialSoc` (fraction of `C_nom`), `packTempC` (also accepted by `reset(opts)`), `faults` (rotor `{ rotor, kind: 'fail' | 'degrade', thrustFrac, at }` and servo `{ servo, kind: 'servo-jam' | 'servo-slow' | 'servo-float', rateFrac?, at }`, `src/sim/faults.js`), and the sensor profile `'degraded'`.
> - **Summary additions:**
>   - run checks: `integrity`, `extrema` (physics-step load factor, rates, rpm, peak currents), `limitExposure` (`battery`, `servo`, `propStrike`), `rotorValidity` (weight-seconds per flag, `offTableStoppedBladeWs`, `vrsAveraged`);
>   - servos, landing and faults: `servoLoads`, `landDetection`, `faults`;
>   - battery: `battery.initialSocEc`, `initialPackTempC`, `initialUsedAh`;
>   - status: `resultStatus` (simulator-level checks only).
> - **Exports:** `RESULT_STATUSES`, `RESULT_LIMITS`, `SIM_DEFAULTS`, `VRS_WAKE_REVS` (20), `VRS_WAKE_REVS_LONG` (50), `VRS_AVG_MAX_S`, `VRS_CORE`, `resultChecks(summary)`, `resultStatus(checks)`, `scoreRun(verdict)`, `domainRobustVerdict(runs, decide)` and `statusCounts(runs)`. These implement the status precedence and the D-G1 / D-G1b scoring of PHYSICS.md §12.
> - **Validation:** `scripts/validate.js` `evaluateRun` adds the mission criteria; `--check` exits 3 when stored results are stale.

---------------------------------------------------------------------------------------------
## 6. Analysis (`src/analysis/`) (integration wave)
```js
// performance.js
export function powerCurve(model, env, { vMax, step = 1 }) ->
  { points: [{ V, Pbus /*W electrical incl. avionics*/, mode: 'hover'|'transition'|'fw', tiltDeg, alphaDeg, thetaDeg, feasible }],
    vBestEndurance, vBestRange, pHover, pAtVbe, vStall }
export function enduranceEstimate(model, env, { cruiseV, hoverTimeS = 90, transitionEnergyWh = 0, reserveFrac = 0.2 }) ->
  { cruiseMinutes, totalMinutes, rangeKm, usableWh, budget: { hoverWh, transitionWh, cruiseWh, reserveWh } }
export function transitionCorridor(model, env, { vGrid, tiltGrid }) -> { v: [], tiltDeg: [], feasible: [[bool]], power: [[W]] }
// tradestudy.js
export const DEFAULT_WEIGHTS = { endurance: 0.30, hoverPower: 0.10, transitionEnergy: 0.10, gustHold: 0.15, complexity: 0.15, mass: 0.10, transport: 0.10 }
export function evaluatePreset(params, env, opts) -> { id, name, metrics: { mtow, emptyMass, hoverPowerW, cruisePowerW, vBestEndurance,
      enduranceMin, transitionEnergyWh, peakPowerW, gustHoldErrM, actuatorCount, motorCount, servoCount, transportOk, tw, ... } }
export function evaluateAll(presetParamsList, env, opts) -> [result]
export function scoreDesigns(results, weights) -> [{ id, score /*0..100*/, rank, breakdown: { [criterion]: 0..1 } }]
// requirements.js
export function checkRequirements(model, metrics, missionSummary) -> [{ id: 'SKY3-001', title, status: 'pass'|'fail'|'warn'|'n/a', value, target, note }]
```
> Correction (current code): `gustHoldErrM` (scored) is the controller's hold error on its navigation estimate (`summary.gustHold.ctrlMaxM`); SKY3-009b grades the worst true-position run (`gustHoldMaxM`, from `gustHold.maxM`). `scoreDesigns` also has weight profiles (`WEIGHT_PROFILES`) and more criteria than listed here. See `src/analysis/tradestudy.js`.

`trim.js` (hover trim, level-flight trim at V, tilt-rotor transition trim at (V, tilt)),
`performance.js` (power-required curve 0→Vmax incl. transition corridor, best endurance/range speed,
endurance & range estimate, T/W, disk loading, stall speed), `tradestudy.js` (score every preset;
user-adjustable weights), `requirements.js` (SKY3 compliance checks that the sim can evaluate:
001 endurance, 002 autonomous transition both ways, 004 load factor, 007 CG/static margin, 008 temp
& gust, 009 T/W ≥ 1.8 + hover gust hold, 012 prop clearance, 014 transport, 017 payload, 019 footprint, 020 touchdown ≤ 1.5 m/s).

> Correction (current code, physics audit; PHYSICS.md §11):
> - **Trim** (`trimAt`, `fwTrim`, `bestTrimAt`): returns `status: 'feasible' | 'infeasible' | 'not-converged'` with `statusReason`, normalised residuals and the violated constraints. Feasibility includes rotor (`|Ω̇|/Ω ≤ 1e-3 s⁻¹`) and electrical equilibrium (bus `'ok'`, `I ≤ IdisCont`, `V ≥ Vcut`, power residual ≤ 1e-6). Other entry points: `trimBranches(trims)` lists the distinct solutions, `fwMotorOutTrim(ctx, V, rotorsOut)` lets bank and sideslip vary, and `evaluateTrim` re-evaluates a converged point with full details. The cruise trim follows `control.fwDiffThrust`.
> - **Budgets** (`enduranceEstimate`, `enduranceBudget`, `enduranceThermal`, `missionProfileBudget`): integrate charge and temperature with RK4 and bisection-located events. They return `status: 'complete' | 'infeasible' | 'partial'`, `limitsOk`, a charge reserve (`reserveFrac`, default 0.2, also in hover minutes and Wh) and the landing state with its static T/W.
> - **Requirements:** SKY3-009a fails for take-off T/W < 1.8 or moment-balanced landing T/W < 1.3, and warns for landing T/W < 1.8. SKY3-012 includes the strike-free tilt range (≥ 10 mm). SKY3-001 turns a pass into a warn when the budget's `limitsOk` is false.
> - **New modules:**
>   - `authority.js`: `designAuthority`, `analysePoint`, `maxWrench`, `linearize`, `openLoopModes`, `timeDomainCheck`, `cruiseMotorOut`, `AUTHORITY_REQUIREMENTS`; control-authority screen.
>   - `liftingline.js`: `weissinger`, `prandtlLiftingLine`, `compareWing`, `KROO_KV`; finite-wing cross-check.
>   - `uncertainty.js`: `REGISTRY`, `makePlan`, `latinHypercube`, `evaluateDraw`, `summarize`, `cruiseDragBudget`, `wingCalibration`; parameter registry, uncertainty study and drag budget.

---------------------------------------------------------------------------------------------
## 7. UI (`src/ui/`, `index.html`)
Three.js (vendored at `vendor/three.module.min.js`, `vendor/OrbitControls.js` imports it relatively).
Panels: preset picker + cards (pros/cons), schema-driven parameter editor, 3-D view (chase/orbit/side
cameras, force vectors, prop discs, trail coloured by phase, ground grid, wind sock), HUD, live strip
charts, phase/energy table, analysis tab (power curve, corridor, trade study with weight sliders,
requirements checklist), CSV/JSON export, manual flight keys.
