# Sky 3-1 eVTOL transition simulator

A browser-based 6-DOF physics and flight-control simulator for the Stanford Student Robotics **Sky 3-1** fixed-wing eVTOL. It flies take-off, hover, front transition, wing-borne cruise, back transition and landing for seven VTOL configurations with the same physics and environment, and compares them in a trade study focused on power efficiency. It is plain ES modules with no npm dependencies and no build step for development.

**Nothing here has been validated against bench or flight data from team hardware.** Use it to compare designs and to decide what to measure next.

**Design comparison:**
- [docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md) ([PDF](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.pdf)) is the current comparison of tilt-2p2, quadplane and tailsitter-quad, with the physics-audit fixes and the best-estimate parameter set. It is written from the campaign-3 data in [docs/campaign-updated/](docs/campaign-updated/README.md) (2,924 runs in 17 scenario groups).
- [docs/DESIGN_COMPARISON_REPORT.md](docs/DESIGN_COMPARISON_REPORT.md) is the pre-audit comparison (1,613 runs in 13 scenario groups), kept as the historical record. Its numbers are superseded.

## What changed (physics audit)

An external audit ([docs/PHYSICS_AUDIT.md](docs/PHYSICS_AUDIT.md), findings F01–F29) reviewed the plant, the analyses and how results were scored. [docs/PHYSICS_AUDIT_RESPONSE.md](docs/PHYSICS_AUDIT_RESPONSE.md) maps every finding to what changed, with before and after numbers. In short:

- **Electrics:**
  - Pack, bus and ESCs are solved together at every evaluation (F01).
  - The battery's discharge current, voltage floor and charge acceptance are enforced, and regeneration it cannot accept is dissipated (F02).
  - The battery state is the conserved charge, so temperature changes no longer change the charge or the OCV (F19).
- **Trim and budgets:**
  - A trim counts only if rotors and the bus are in equilibrium inside the battery limits; status is feasible, infeasible or not-converged (F03).
  - Endurance budgets stop at the cutoff voltage or the current limit and report a charge reserve and the landing-state T/W (F20).
- **Geometry and aerodynamics:**
  - The CG and inertia move with tilting nacelles and wings, nacelle drag turns with them, and hinge velocity enters the airflow (F05–F07).
  - Wake selection is per component (F08).
  - Tilt-servo hinge loads and torque limits are modelled (F22).
  - Dynamic stall, flap-dependent stall and downwash lag are modelled (F15).
- **Numerics:** turbulence and sensor noise are the same function of time for any step size, and convergence is verified (F04, F10, G6). The rotor-table validity is reported.
- **Faults and estimation:**
  - Servo jam, slow and float faults can be injected (F28).
  - The controller's wind estimate and landing detection use measured signals only (F24). Wind-estimate resets are handled PX4-style (D-G7).
  - The tilt-wing's stall protection uses the flap-dependent stall model (D-G17).
- **Cruise control:** the control surfaces fly the aircraft in airplane mode; differential thrust is used only where it is the better or the only effector (`control.fwDiffThrust`). The 3-D view animates every control surface.
- **Cross-checks:** a lifting-line check of the strip wing (F14), a closed cruise drag budget (F17), a control-authority screen (F16), and a parameter registry with a paired uncertainty study (F26).
- **Result status:** every run is NUMERIC, SOLVER, DOMAIN, FAIL, LIMIT or PASS, with provenance (F29).
  - An operational-limit violation is not a pass.
  - DOMAIN-only runs are counted both ways (D-G1).
  - The vortex-ring gate uses the descent ratio averaged over 20 rotor revolutions (D-G1b).
- **One best-estimate parameter set** for the comparison (D-G2, [docs/PARAMETER_SET.md](docs/PARAMETER_SET.md)): Oswald `e` 0.87 / 0.91, corrected motor resistances, fully turbulent body friction, battery-position CG re-balance, and no re-sizing.
- **Tilt limits:** tilt servos stay inside each rotor's strike-free range, which lowers the hover-side limits of tilt-2p2, tilt-tri and tilt-quad.

Several designs look worse with these changes. The quadplane and tailsitter now miss the take-off T/W ≥ 1.8 of SKY3-009a, and the tilt-wing fails most of the closed-loop matrix. These are results, not regressions to tune away.

## Quick start

| Goal | How |
|---|---|
| Just use it | Open `dist/sky3-evtol-sim.html` in a browser. It is one self-contained file and works offline. |
| Develop | `npm start`, then open <http://localhost:8080> (`node scripts/serve.js 9000` or `PORT=9000 npm start` for another port). |
| Test | `npm test` (Node built-in test runner). Use Node 22, the version it was developed and tested on; `package.json` declares `>=18`, but older versions were not tested. |
| Rebuild the single file | `npm run bundle` after changing anything in `src/`, `index.html` or `vendor/`. |

## Using the simulator

1. Pick a **design** in the top bar (the grid button shows preset cards with pros and cons).
2. Edit the design in the **Vehicle** tab. Derived metrics update live. The parameter editor can reset to the preset, import and export JSON.
3. Set temperature, wind, turbulence and a discrete gust in the **Environment** tab.
4. Choose a mission in the **Mission** tab, then press **Run Mission** (or Space). Speed goes from 0.25x to 16x.
5. Watch the 3-D view (chase, orbit, side), strip charts, phase/energy table and event log. Every control surface moves in the 3-D view with its true servo deflection. The "Surf ×3" toggle draws the deflections three times larger, and the HUD's "Control surfaces" block always shows true degrees.

Missions: `transition-test` (take-off, hover, both transitions, short cruise, land), `hover-gust` (position hold in wind), `circuit` (out, loiter, return, land at the pad), `endurance-sample` (long cruise; use time acceleration) and manual flight.

The Mission tab's cruise speed defaults to 18 m/s for every design. The trade study flies each design at its design speed (17 m/s; tailsitter 18 m/s), so set 17 m/s to compare with the numbers below.

### Manual flight keys

Any flight key switches to Manual mode. The flight controller still stabilises the aircraft. In hover the sticks command velocity. On the wing they follow PX4 altitude-mode semantics: climb rate (3 m/s at full stick), bank, and yaw rate (10 °/s); TECS holds the cruise speed.

| Key | Action |
|---|---|
| `Space` | run / pause |
| `W` `S` | pitch: forward / back (hover velocity; fixed-wing climb rate, added to `R` `F`) |
| `A` `D` | roll: left / right (hover velocity, fixed-wing bank) |
| `Q` `E` | yaw left / right (fixed-wing: yaw rate on top of turn coordination) |
| `R` `F` | climb / descend (`R` on the ground takes off) |
| `T` | transition toggle (hover / fixed-wing) |
| `L` | land (hands control back to the autopilot) |
| `1` `2` `3` | chase / orbit / side camera |
| `H` / `Esc` | help / close help |

### Analysis tab and trade study

- Power required against airspeed, and the transition corridor (airspeed by tilt).
- **Trade study**: *Quick study* uses trim only; *Full study* also flies the transition and hover-gust missions (1 or 4 turbulence seeds). Pick a weight profile or drag the sliders.
- SKY3 requirements checklist for the current design.
- The browser study has no wind-transition pass fraction (it comes from the offline validation sweep), so its robustness ranking can differ from `docs/trade-study/results.md`.

### Export

- **CSV** (top bar): 50 Hz telemetry log.
- **JSON** (top bar): design parameters, environment, mission, derived model data, summary and events.

## Autonomy simulator (sensors, PX4, maps, CAD, thermal, loads)

The plant doubles as a simulator for autonomy code ([docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md)). Everything is opt-in:

- **Raw sensors:** `sensorSuite: 'realistic'` gives IMU, baro, WMM magnetometer, GNSS with latency, airspeed and rangefinder, with mounting, drift, noise and faults.
- **Mission maps:** `missionMap: json` adds geodetic home, terrain, obstacles, geofence, wind and GNSS outages; see `maps/stanford-oval.json`.
- **In-process autonomy code:** `control: 'external'` with `externalController(sensors, sim, dt)`.
- **PX4 SITL** in lockstep over MAVLink HIL, with a generated airframe and mission upload:

  ```bash
  node scripts/px4-sitl.js run tilt-2p2 --map maps/stanford-oval.json --launch --px4 ~/PX4-Autopilot --auto
  ```

- **CAD parts** from Fusion 360 through the [drone-com](https://github.com/MightyMark3/drone-com) CG calculator: `params.parts`, `scripts/parts.js`.
- **Thermal network** for motors, ESCs, battery and bay, driven by losses and airflow: `thermal: true`, `scripts/thermal-study.js`.
- **Flown structural loads** with margins against the E11 sizing and rainflow fatigue: `loads: true`, `scripts/flown-loads.js`.

## Motor-placement study

[docs/MOTOR_PLACEMENT_STUDY.md](docs/MOTOR_PLACEMENT_STUDY.md) ([PDF](docs/MOTOR_PLACEMENT_STUDY.pdf)) compares ten ways to place the four motors of the `tilt-2p2` against the reference layout, with performance and preliminary structures and manufacturability results for each. It names no overall winner: each placement has a scorecard and the team decides. The pre-registration, with its recorded deviations, is [docs/placement-study/PLAN.md](docs/placement-study/PLAN.md); the data are in [docs/placement-study/](docs/placement-study/).

To try the placements in the app, load `tilt-2p2` and use the **Motor placement** selector in the top bar (it is hidden for the other presets):

- It lists the reference, the ten study placements and, separately, the sensitivity variants. The gallery (grid button) shows top-view cards of the eleven study designs.
- Choosing an entry loads its full parameter set as a starting point. Every parameter stays editable, edited designs are marked, and "Reset to placement" restores the loaded one.
- The URL hash carries the choice (`#preset=tilt-2p2&placement=low-boom`), and design JSON export and import keep it.
- The Analysis tab can compare the placement designs in place of the seven presets.

## The seven presets

All carry 1.5 kg payload on a pack of 24 Molicel P45B cells (6S4P; the Osprey is 8S3P).

| Preset id | Concept | Motors / tilting | MTOW kg | Hover W | Cruise W | Mission Wh | Endurance min (15 °C / −10 °C cold-soaked) | Static T/W take-off / landing |
|---|---|---|---:|---:|---:|---:|---:|---:|
| `tilt-2p2` (main) | 2 front tilt + 2 rear lift rotors | 4 / 2 front | 8.14 | 1117 | 222 | **188** | 65.8 / 57.9 | 1.83 / 1.75 |
| `quadplane` | 4 lift rotors + pusher | 5 / none | 8.16 | 1060 | 227 | 190 | 65.4 / 57.7 | **1.76** / 1.67 |
| `tailsitter-quad` | flying-wing tailsitter | 4 / whole airframe | 7.32 | 980 | 237 (at 18 m/s) | 197 | 63.7 / 56.2 | **1.77** / 1.68 |
| `tilt-quad` | all four rotors tilt | 4 / 4 | 8.63 | 1259 | 246 | 208 | 57.3 / 50.8 | **1.66** / 1.58 |
| `tilt-tri` | 2 tilt rotors + yaw-tilting rear rotor | 3 / 3 servos | 8.07 | 1165 | 271 | 226 | 53.0 / 46.9 | **1.73** / 1.65 |
| `osprey` | two wingtip tilt nacelles | 2 / 2 | 8.08 | 1370 | 296 | 248 | 46.4 / 40.8 | 1.88 / 1.83 |
| `tiltwing-tandem` | two tilting wings | 4 / 2 wings | 8.47 | 1121 | 305 | 252 | 47.2 / 42.9 | 1.86 / 1.78 |

How these numbers are defined:
- **Source:** computed with the audit fixes and the best-estimate parameter set (`node scripts/physics-metrics.js all`, trim and budget, not flown).
- **Power:** hover and cruise W are trimmed bus power at 15 °C including avionics, at 17 m/s unless noted.
- **Mission Wh** is the reference mission: 30 m climb, both transitions, 45 min cruise, landing.
- **Static T/W:** take-off at mid-charge; landing at the 20 % charge reserve.
- **SKY3-009a:** bold marks a take-off T/W below 1.8 (fail). A landing value below 1.8 is a warn.

The full compliance matrix is in `docs/trade-study/results.md`, regenerated with the campaign.

The closed-loop matrix reports cruise power a few percent lower, mainly because its reference sensor seed has a pitot that reads high, so every design flies slightly slow. The trade study removes that scale error.

## Where the comparison stands

Computed with the audit fixes and the best-estimate parameter set (trim and budget at 15 °C; [docs/PARAMETER_SET.md](docs/PARAMETER_SET.md)):

| Design | Mission Wh | vs tilt-2p2 | Endurance min | Static T/W take-off / moment-balanced landing | SKY3-009a |
|---|---:|---:|---:|---:|---|
| tilt-2p2 | 188.0 | — | 65.8 | 1.83 / 1.63 | warn (landing T/W 1.75 < 1.8) |
| quadplane | 190.2 | +1.2 % | 65.4 | 1.76 / 1.65 | fail (take-off 1.76) |
| tailsitter-quad | 196.7 | +4.7 % | 63.7 | 1.77 / 1.61 | fail (take-off 1.77) |

- **Energy:**
  - The tilt-2p2–quadplane gap is 2.2 Wh, smaller than the single-design drag shifts the parameter review considered and declined. The order of these two is therefore not established by the trim numbers alone.
  - The tailsitter's position assumes faired gear (about 0.0025 m²). Its break-even gear drag area is 0.0053 m² against tilt-2p2 and 0.0042 m² against the quadplane.
- **T/W:** no design holds T/W ≥ 1.8 at −10 °C (1.48 / 1.49 / 1.52).
- **Pre-audit verdicts superseded:** before the audit, the margin was 3.9 Wh and the battery current limit was not enforced. The closed-loop pass counts also changed with status gating; see [docs/CONTROL.md](docs/CONTROL.md) §13.

**Flown results, scoring and the decision guide** with the updated physics are in [docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md). They follow these scoring rules:
- every run is scored on `missionPass`;
- an operational-limit violation is not a pass;
- a decision row that changes when DOMAIN-only runs are counted as pass or as fail reads "not established (model domain)".

The paired uncertainty study ([docs/uncertainty/](docs/uncertainty/README.md)) reports a comparison whose 90 % interval contains zero as inconclusive. The choice between designs remains a decision for the team; the model's ranking alone does not settle it.

**Verify on hardware first** (these decide whether the numbers above hold):

1. **Thrust stand:** static thrust, current and RPM for the actual motor, ESC and props on the actual pack, and a 4-wire winding-resistance measurement. The hover draws 39.2 A per cell on tilt-2p2 (33.3 A quadplane, 31.1 A tailsitter) against a 45 A continuous rating. The model now enforces that rating; no pulse rating is known for the P45B.
2. **Prop data in forward flight:** the modelled cruise power is 222.5 W for tilt-2p2 and 226.9 W for the quadplane. The quadplane has more equivalent drag area (393.7 vs 375.5 cm²) but a more efficient propulsion chain (0.600 vs 0.585). A static stand cannot measure forward-flight prop efficiency; use a tunnel, a vehicle-mounted rig or flight logs. See [docs/DRAG_BUDGET.md](docs/DRAG_BUDGET.md).
3. **Mass:** weigh parts as they are built. The T/W ≥ 1.8 margin is small or negative for every design.
4. **Pack:** internal resistance versus temperature and charge, a pulse rating, and a cool-down curve of the pack in its bay.
5. **Airframe drag:** glide or steady-cruise power tests with a calibrated airspeed sensor, including gear and stopped or folded props.
6. **Structure and tilt mechanisms:** boom and wing stiffness, tilt-servo torque and backlash under load. The model checks hinge loads against an assumed servo.
7. **Transitions in wind:** the pass fractions reflect this simulator's controller, not PX4 or ArduPilot.

Full method, compliance matrix and sensitivities: [docs/TRADE_STUDY.md](docs/TRADE_STUDY.md) (regenerated with the campaign).

## Command-line tools

| Command | Purpose | Flags |
|---|---|---|
| `node scripts/validate.js [presetId\|all]` | closed-loop robustness matrix with result status (seed-0 run: about 530 s on 2 workers) | `--cases all\|env\|mismatch\|calm,wind0,...` `--seed K` or `--seeds 0,5,9,13` `--sensors realistic\|ideal\|degraded` `--workers N` `--out DIR` `--no-write` `--check` |
| `node scripts/trade-study.js` | full trade study (674 s on 2 workers) | `--quick` `--presets all\|id1,id2` `--gust-seeds 0,5,9,13` `--temp C` `--samples N` `--conversion-cruise-s S` `--workers N` `--out DIR` `--no-write` `--help` |
| `node scripts/run-mission.js [presetId\|all] [missionType]` | one headless mission with phase table | `--wind 6.5` `--winddir 90` `--gust 3.5` `--temp 15` `--cruise 18` `--cruiseTime 30` `--maxTime 300` `--sensors realistic\|ideal` `--map maps/x.json` `--parts parts.json` `--csv out.csv` `--trace` |
| `node scripts/px4-sitl.js airframe\|run\|plan [presetId]` | PX4 SITL: generated airframe, lockstep MAVLink HIL bridge, map mission upload ([docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md)) | `--px4 DIR` `--map F` `--launch` `--auto` `--speed 1\|0` `--sensors P` `--parts F` `--thermal` `--loads` `--out F` |
| `node scripts/parts.js export\|report\|params [presetId] [parts.json]` | CAD parts pipeline and the drone-com CG calculator | `--out F` `--replace g1,g2\|*` `--origin x,y,z` `--json` |
| `node scripts/thermal-study.js [presetId] [missionType]` | motor, ESC, battery and bay temperatures against limits | `--temp C` `--sweep 15,25,35` `--hover S` `--map F` `--parts F` `--esc bay\|slipstream` `--inlet CM2` `--soak C` `--trace S` `--csv F` `--json` |
| `node scripts/flown-loads.js [presetId] [missionType]` | flown root bending / torsion / shear, margins against the E11 sizing, rainflow fatigue | `--map F` `--parts F` `--wind V` `--winddir D` `--turb T` `--gust V` `--seed K` `--csv F` `--json` |
| `node scripts/bundle.js` | build `dist/sky3-evtol-sim.html` | `--out FILE` `--strip` |
| `node scripts/ui-smoke.js` | browser smoke test (needs Playwright + Chromium) | `--bundle`; set `SMOKE_OUT=DIR` for screenshots |
| `node scripts/serve.js [port]` | static dev server | `PORT` environment variable |
| `node scripts/campaign.js` | design-comparison campaign (tilt-2p2, quadplane, tailsitter-quad) | `--groups G1,...` `--designs ...` `--seeds 0,5,9` `--workers N` `--quick` `--out DIR` `--no-write` `--force` `--list` |
| `node scripts/physics-metrics.js [ids\|main\|all]` | key trim and budget metrics for before/after comparisons | `--fly` `--json out.json` `--compare base.json` |
| `node scripts/drag-budget.js` | cruise drag and power budget and lifting-line check (writes `docs/DRAG_BUDGET.md`) | `--presets a,b,c` `--no-write` `--json FILE` |
| `node scripts/authority.js` | control-authority and open-loop mode screen (writes `docs/verification/control-authority.*`) | `--designs all\|main\|ids` `--no-td` `--out DIR` `--no-write` `--json FILE` |
| `node scripts/convergence.js` | step, resolution, seed and contact convergence (writes `docs/verification/convergence.*`) | `--sections ...` `--designs ...` `--dts 4,2,1,0.5` `--workers N` `--no-write` |
| `node scripts/uncertainty-study.js` | paired Latin-hypercube uncertainty study (writes `docs/uncertainty/`) | `--draws N` `--workers K` `--seed S` `--level 0.9` `--no-write` |
| `node scripts/fw-control-check.js [ids\|main\|all]` | airplane-mode surface vs differential-thrust moment shares, flown | `--policy auto\|off\|on\|yaw` `--scenarios cruise,turn,climb,xwind,motorout` `--json out.json` |
| `node scripts/md-to-pdf.js <in.md> [out.pdf]` | export a Markdown report to PDF (needs Playwright + Chromium) | `--html out.html` `--paper Letter\|A4` |

Validation cases: `calm`, `wind0`, `wind90`, `wind180`, `cold`, `hot`, `gust`, `gust0`, `mismatch-mass`, `mismatch-thrust`, `mismatch-cg-fwd`, `mismatch-cg-aft`, `mismatch-inertia-hi`, `mismatch-inertia-lo`, `mismatch-bias`.

Notes:

- **`validate.js` and `trade-study.js` overwrite the committed reports in `docs/` by default.** Use `--no-write` or `--out` for partial or experimental runs (a single preset, `--quick`, a case subset).
- `validate.js` exits non-zero when any run fails, which the current matrix does.
- `node scripts/validate.js --check` runs nothing: it exits 3 when the stored matrices were generated by different code (provenance: git commit and code hash).
- The trade study reads the wind-transition pass fraction from `docs/validation/robustness-seeds.json`. Re-run `--seeds 0,5,9,13` first after controller changes.

## Repository layout

| Path | Contents |
|---|---|
| `src/core/` | math, atmosphere, wind (Dryden), filters, RNG, integrator |
| `src/physics/` | aero strips (with dynamic stall and downwash lag), rotor BEMT tables, motor/ESC, battery (limits, thermal), coupled bus solve, ground contact, 6-DOF assembly with moving assemblies, propulsion / battery thermal network (`thermal.js`) |
| `src/control/` | control allocator, attitude, multicopter and fixed-wing loops, transition state machine |
| `src/vehicle/` | the 7 presets, builder, mass properties, parameter schema, CAD parts pipeline (`parts.js`) |
| `src/sim/` | simulator (sensor, wind-estimate and navigation error models, result status, external control), missions, mission maps, rotor and servo faults |
| `src/sensors/` | raw sensor suite: IMU, barometer, magnetometer (WMM), GNSS, airspeed, rangefinder; noise processes and geodesy |
| `src/px4/` | MAVLink v2 codec, PX4 airframe generator, lockstep SITL bridge, MAVLink client (mission / fence upload) |
| `src/analysis/` | trim, performance and budgets, trade study, requirements checks, campaign, control-authority screen, lifting line, parameter registry and uncertainty study, structures, flown loads (`flownLoads.js`) |
| `maps/`, `examples/parts/` | example mission map (Stanford, terrain, obstacles, geofence) and an example CAD parts file |
| `src/ui/`, `index.html` | browser app |
| `scripts/`, `tests/` | CLI tools, unit and integration tests |
| `docs/` | specification, physics audit and response, research notes, validation, verification, uncertainty, campaign and trade-study reports |
| `vendor/`, `dist/`, `dev/` | vendored three.js, single-file build, development demo page |

## Validation summary

Every closed-loop run now carries a result status:
- NUMERIC or SOLVER: not a valid prediction.
- DOMAIN: outside the rotor model's validated domain, for example time-averaged vortex-ring exposure.
- FAIL: a mission criterion failed.
- LIMIT: an operational limit was broken, such as battery current, voltage or temperature, a servo overload or a prop strike.
- PASS.

Pass counts are reported with DOMAIN-only runs counted both as fail and as pass. At the time of writing, the regenerated seed-0 matrix (2026-12-23) records:

| Set | Strict PASS | DOMAIN-only counted as pass | Mission criteria met |
|---|---|---|---|
| Seed 0: environment and model-mismatch cases | 64/105 | 84/105 | 87/105 |

- **tilt-2p2, quadplane, tilt-tri, tilt-quad:** the three wind cases and the 90° gust case are DOMAIN (time-averaged vortex-ring exposure, mission criteria met). The −10 °C case is LIMIT at the cell-voltage floor for tilt-2p2, quadplane and tilt-quad.
- **tailsitter-quad:** fails the back transition in head wind and crosswind.
- **osprey:** fails downwind and in the CG cases.
- **tiltwing-tandem:** fails all cases except the two gust cases, with back-transition stall.

The four-seed robustness matrix (seeds 0 / 5 / 9 / 13, 420 runs) gives 248/420 strict passes, 334/420 with the DOMAIN-only runs counted as passes and 344/420 on the mission criteria alone. The pre-audit totals (97/105 and 391/420) were produced without status gating, with a wind estimate copied from the true wind and with no battery current limit; they are superseded. See [mission-matrix.md](docs/validation/mission-matrix.md) and [robustness-seeds.md](docs/validation/robustness-seeds.md). Pass criteria, statuses and provenance are stated at the top of each.

## Known limitations

**Propulsion**

- **Rotor and motor data:** there is no measured data for the exact props. Rotor tables use blade-element theory with assumed chord distributions and generic section data, checked against published static data to ±15 %. Motor winding resistances are listed values, cross-checked for consistency ([docs/PARAMETER_SET.md](docs/PARAMETER_SET.md)).
- **Oblique flow:** post-stall section behaviour in strongly oblique flow is uncertain, which matters for partial conversion.
- **Rotor–rotor interaction:** rotors do not see each other's wakes, and the wing does not change the rotor inflow.
- **Vortex ring and compressibility:** the vortex-ring state is a mean empirical curve without thrust fluctuation. Time spent in it, off-table and above tip Mach 0.70 is gated as DOMAIN instead.

**Aerodynamics and structure**

- **Wing aerodynamics:** strip theory with separation-lag dynamic stall, flap-dependent stall and downwash lag. There is no spanwise lift solution in flight: roll damping and aileron power read about 19 % high at aspect ratio 8, and the lifting line is a cross-check only. Circulation lag, added mass and vortex lift are not modelled.
- **Structure:** a rigid airframe and rigid tilt assemblies. There is no flexibility, vibration modes, fatigue, backlash or servo compliance (SKY3-003). Tilt-servo hinge loads are computed against an assumed servo.

**Sensors, control, environment**

- **Navigation and sensors:** the navigation filter is modelled as smooth random errors on the true state, not as an EKF. There are no GNSS dropouts, magnetometer spikes or sensor failures.
- **Wind estimate:** formed from pitot and nav velocity in wing-borne flight only; there is no wind estimate in hover.
- **Faults:** motor faults (a failed motor or ESC, or partial blade loss) and servo faults (jam, slow, floating surface) can be injected through `opts.faults` (`src/sim/faults.js`). The controller is not told about them: there is no fault detection or fault-tolerant allocation. Flutter of a floating surface is not modelled.
- **Controller:**
  - It is this project's own INDI-based design, not PX4 or ArduPilot firmware.
  - It has no sideslip or lateral-acceleration loop.
  - The fixed-wing entry can pull up hard (about 2.4 g seen).
  - The tilt-wing back transition still stalls in most cases.
- **Environment:** turbulence results use few seeds. The wind field is uniform over the airframe (no rotational gusts), and there is no wing ground effect.
- **Ground and battery:** flat rigid ground with point contacts; peak gear load converges only at first order. The battery model has no RC relaxation, ageing or cell imbalance, and no pulse current rating is known (the enforced limit equals the 45 A per cell continuous rating).

**Design inputs**

- **Mass and sizing:** mass budgets are estimates. Presets are hand-sized, not individually optimised, and the best-estimate parameter set re-balances the CG with the battery position without re-sizing.
- **Hardware data that would settle the largest uncertainties:**
  - a thrust stand (props, motors, ESCs, winding resistance);
  - forward-flight prop data;
  - wind-tunnel or flight drag data (gear, stopped props, nacelles);
  - pack tests (resistance, pulse rating, thermal);
  - weighed parts;
  - structural and tilt-mechanism tests.

## Documentation

- [docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md) ([PDF](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.pdf)): current three-design comparison with the physics-audit fixes and the best-estimate parameter set, written from the campaign-3 data
- [docs/MOTOR_PLACEMENT_STUDY.md](docs/MOTOR_PLACEMENT_STUDY.md) ([PDF](docs/MOTOR_PLACEMENT_STUDY.pdf)): motor-placement study of the tilt-2p2 (performance, structures, manufacturability)
- [docs/DESIGN_COMPARISON_REPORT.md](docs/DESIGN_COMPARISON_REPORT.md): pre-audit three-design comparison (tilt-2p2, quadplane, tailsitter-quad), kept as the historical record
- [docs/PHYSICS_AUDIT.md](docs/PHYSICS_AUDIT.md) and [docs/PHYSICS_AUDIT_RESPONSE.md](docs/PHYSICS_AUDIT_RESPONSE.md): the external physics audit and the finding-by-finding response
- [docs/PARAMETER_SET.md](docs/PARAMETER_SET.md): best-estimate parameter set (decision D-G2) and its review
- [docs/PARAMETER_REGISTRY.md](docs/PARAMETER_REGISTRY.md): every uncertain input with provenance, distribution and correlation scope
- [docs/DRAG_BUDGET.md](docs/DRAG_BUDGET.md): item-by-item cruise drag and power budget
- [docs/verification/](docs/verification/): convergence, lifting-line and control-authority checks
- [docs/uncertainty/](docs/uncertainty/README.md): paired uncertainty study, method and results
- [docs/campaign-updated/](docs/campaign-updated/README.md): campaign-3 on the audited physics: what changed from campaign-2 and why, run record, results (`results.jsonl`, `summary.md`, `tables.md`, `figures/`), every campaign-2 decision row against campaign-3 with its cause ([`CHANGES.md`](docs/campaign-updated/CHANGES.md)) and the re-run probe (`probe.md`)
- [docs/campaign/](docs/campaign/README.md): campaign method and pre-registered decision rules (still in force for campaign-3), the pre-audit campaign-2 results (`summary.md`, `tables.md`, `figures/`) and the unscored tailsitter tuning probe (`probe.md`)
- [docs/TRADE_STUDY.md](docs/TRADE_STUDY.md): method, results and decision guide
- [docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md): using the plant as an autonomy simulator: sensor suite, PX4 SITL, mission maps, in-process external control, CAD parts and the CG calculator, thermal, flown loads
- [docs/SPEC.md](docs/SPEC.md): conventions and module interfaces
- [docs/PHYSICS.md](docs/PHYSICS.md): physics models, analyses on the plant, result status and scoring, fidelity limits
- [docs/CONTROL.md](docs/CONTROL.md): flight controller, wind estimate, land detector, airplane-mode surface policy and transition logic
- [docs/VALIDATION.md](docs/VALIDATION.md): test suite, closed-loop mission matrix, pass criteria and every remaining failure
- [docs/trade-study/results.md](docs/trade-study/results.md): generated trade-study output
- [docs/validation/](docs/validation/): closed-loop matrices
- Research notes: [rotor, motor, battery](docs/research/01-rotor-motor-battery.md), [aero, atmosphere, wind](docs/research/02-aero-atmosphere-wind.md), [control and transition](docs/research/03-vtol-control-transition.md), [configuration survey](docs/research/04-configuration-survey.md), [sizing](docs/research/05-sizing-presets.md), [verification and stability](docs/research/06-verification-stability.md)

## License

MIT (as declared in `package.json`). Vendored three.js has its own notice in `vendor/THREE_LICENSE`.
