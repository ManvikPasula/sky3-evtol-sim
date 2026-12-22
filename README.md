# Sky 3-1 eVTOL transition simulator

A browser-based 6-DOF physics and flight-control simulator for the Stanford Student Robotics **Sky 3-1** fixed-wing eVTOL. It flies take-off, hover, front transition, wing-borne cruise, back transition and landing for seven VTOL configurations with the same physics and environment, and compares them in a trade study focused on power efficiency. It is plain ES modules with no npm dependencies and no build step for development.

**Nothing here has been validated against bench or flight data from team hardware.** Use it to compare designs and to decide what to measure next.

**Design comparison:** [docs/DESIGN_COMPARISON_REPORT.md](docs/DESIGN_COMPARISON_REPORT.md) compares tilt-2p2, quadplane and tailsitter-quad over 1,613 simulated runs in 13 scenario groups.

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
5. Watch the 3-D view (chase, orbit, side), strip charts, phase/energy table and event log.

Missions: `transition-test` (take-off, hover, both transitions, short cruise, land), `hover-gust` (position hold in wind), `circuit` (out, loiter, return, land at the pad), `endurance-sample` (long cruise; use time acceleration) and manual flight.

The Mission tab's cruise speed defaults to 18 m/s for every design. The trade study flies each design at its design speed (17 m/s; tailsitter 18 m/s), so set 17 m/s to compare with the numbers below.

### Manual flight keys

Any flight key switches to Manual mode. The flight controller still stabilises the aircraft: sticks command velocity in hover, and speed, bank and climb rate on the wing.

| Key | Action |
|---|---|
| `Space` | run / pause |
| `W` `S` | pitch: forward / back (hover velocity, fixed-wing speed) |
| `A` `D` | roll: left / right (hover velocity, fixed-wing bank) |
| `Q` `E` | yaw left / right |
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

## The seven presets

All carry 1.5 kg payload on a pack of 24 Molicel P45B cells (6S4P; the Osprey is 8S3P).

| Preset id | Concept | Motors / tilting | MTOW kg | Hover W | Cruise W | Mission Wh | Endurance min (15 °C / −10 °C cold-soaked) | Compliance (fail / warn) |
|---|---|---|---:|---:|---:|---:|---:|---|
| `tilt-2p2` (main) | 2 front tilt + 2 rear lift rotors | 4 / 2 front | 8.14 | 1094 | 218 | **184** | 67.2 / 58.4 | none / 008 |
| `quadplane` | 4 lift rotors + pusher | 5 / none | 8.16 | 1040 | 224 | 188 | 66.1 / 57.7 | none / 008 |
| `tailsitter-quad` | flying-wing tailsitter | 4 / whole airframe | 7.32 | 958 | 233 (at 18 m/s) | 192 | 64.8 / 56.5 | none / 008, 009b |
| `tilt-quad` | all four rotors tilt | 4 / 4 | 8.63 | 1264 | 243 | 207 | 57.4 / 49.4 | **009a** / 008 |
| `tilt-tri` | 2 tilt rotors + yaw-tilting rear rotor | 3 / 3 servos | 8.07 | 1169 | 260 | 217 | 55.0 / 48.0 | **008, 009a** / none |
| `osprey` | two wingtip tilt nacelles | 2 / 2 | 8.08 | 1373 | 292 | 244 | 46.8 / 40.1 | **008** / 001, 009b |
| `tiltwing-tandem` | two tilting wings | 4 / 2 wings | 8.47 | 1126 | 299 | 248 | 47.8 / 42.9 | **008** / 001 |

Hover and cruise W are trimmed bus power at 15 °C including avionics, at 17 m/s unless noted. Mission Wh is the reference mission (30 m climb, both transitions, 45 min cruise, landing). Numbers come from `docs/trade-study/results.*`.

The closed-loop matrix reports cruise power a few percent lower (tilt-2p2: 210 W), mainly because its reference sensor seed has a pitot that reads about 2.6 % high, so every design flies slightly slow. The trade study removes that scale error.

## Headline results

| Design (no hard failure) | Mission Wh | vs best | Wind transitions passed | All validation runs | Static T/W |
|---|---:|---:|---:|---:|---:|
| tilt-2p2 | 183.7 | — | 12/12 | 60/60 | 1.89 |
| quadplane | 187.6 | +2.1 % | 12/12 | 60/60 | 1.81 |
| tailsitter-quad | 192.4 | +4.7 % | 3/12 | 49/60 | 1.84 |

- **Rank 1 depends on the weighting.**
  - Efficiency: tilt-2p2 (82.4).
  - Balanced: quadplane (74.1), a near tie with tailsitter (73.7).
  - Robustness: quadplane (60.7).
  - Simplicity: tailsitter (100).
- No design holds T/W ≥ 1.8 at −10 °C (values 1.34 to 1.54), so every passing design still has a SKY3-008 warning.
- Four designs have a hard requirement failure as configured: Osprey, tilt-tri, tilt-wing and tilt-quad.

## Recommendation: for the team to decide

**Most power-efficient on the reference mission: `tilt-2p2`, 183.7 Wh.**

How robust that is:

- It stays first in 11 of 11 one-at-a-time changes to drag, battery, propulsive efficiency, figure of merit, hotel power and operating point. In the drag, battery, efficiency and hover changes the quadplane stays 1.9 to 2.3 % behind.
- Flown 45-minute missions agree with the study's energies within 0.13 % (tilt-2p2, quadplane, Osprey). This checks the arithmetic, not the model.
- **The margin is small.** 3.9 Wh is less than what prop choice alone moves: re-pitching only the thrust props (T/W ≥ 1.8 kept) changes tilt-2p2 by −11 Wh, tailsitter by −10 Wh and quadplane by −5 Wh.
- **The margin is within plausible model error for one design.** The sensitivity cases above move every design together. An error on one design alone would close the 3.9 Wh gap if it were about 4 % in tilt-2p2's or the quadplane's zero-lift drag C_D0, or 0.014 (2.5 %) in tilt-2p2's cruise electrical-to-thrust efficiency. No preset's prop or airframe drag has measured data in this model.
- The one case that breaks the order is the Osprey cruising partially converted: 182.7 Wh flown. With the tilted-nacelle drag the physics omits, the trim estimate is 193 Wh, which no longer beats tilt-2p2. It needs custom flight software and is not scored (see [TRADE_STUDY](docs/TRADE_STUDY.md#partial-conversion-cruise-variant-unscored)).

**Runner-up, within modelling uncertainty: `quadplane`** (+2.1 %). It catches up with tilt-2p2 after about 4.3 minutes of extra hover per mission. The tailsitter (+4.7 %) catches up after about 3.8 minutes.

**Fewest mechanisms among the designs that pass all 60 validation runs: `quadplane`** (no tilt servos; complexity index 6.0 against tilt-2p2's 8.0). Its static T/W of 1.81 is only 0.5 % above SKY3-009's 1.8. tilt-2p2 also passes 60/60.

| Choice | You gain | You give up |
|---|---|---|
| tilt-2p2 | lowest mission energy; T/W 1.89 (about 5 % mass headroom); front tilt for vectored thrust | 2 tilt mechanisms; boom stiffness with tilt pods to verify |
| quadplane | no tilt mechanisms; standard VTOL layout | +2.1 % energy; T/W 1.81, almost no mass headroom (about 0.5 %); lower 10 m/s side-wind hover thrust margin (0.10 vs 0.14) |
| tailsitter | fewest actuators, lightest, lowest hover power | +4.7 % energy; passes 3/12 wind transitions; largest gust-hold error (1.45 m controller, 2.25 m true worst run); 10 m/s wind hover only when weathervaned |

**Verify on hardware first** (these decide whether the numbers above hold):

1. **Thrust stand:** static thrust, current and RPM for the actual motor, ESC and props on the actual pack. tilt-2p2 draws a modelled 40.5 A per cell at full throttle against a 45 A rating; the model does not enforce the current limit.
2. **Prop data in forward flight:** cruise efficiency of the 16×10 (tilt-2p2) against the 14×8.5E pusher (quadplane). The modelled cruise-power gap is 6.2 W (218 against 224 W). About 3 W of it is propulsion-chain efficiency (prop × motor × ESC: 0.564 against 0.555) and about 3 W is airframe drag (thrust power 105.8 against 107.6 W). A static stand cannot measure forward-flight prop efficiency; use a tunnel, a vehicle-mounted rig or flight logs.
3. **Mass:** weigh parts as they are built. The T/W ≥ 1.8 margin is small for every design.
4. **Pack in the cold:** internal resistance at −10 °C and a cool-down curve of the pack in its bay.
5. **Airframe drag:** glide or steady-cruise power tests, with a calibrated airspeed sensor.
6. **Transitions in wind:** the pass fractions reflect this simulator's controller, not PX4 or ArduPilot.

Full method, compliance matrix and sensitivities: [docs/TRADE_STUDY.md](docs/TRADE_STUDY.md).

## Command-line tools

| Command | Purpose | Flags |
|---|---|---|
| `node scripts/validate.js [presetId\|all]` | closed-loop robustness matrix (seed-0 run: 223 s wall) | `--cases all\|env\|mismatch\|calm,wind0,...` `--seed K` or `--seeds 0,5,9,13` `--sensors realistic\|ideal` `--workers N` `--out DIR` `--no-write` |
| `node scripts/trade-study.js` | full trade study (412 s on 4 workers) | `--quick` `--presets all\|id1,id2` `--gust-seeds 0,5,9,13` `--temp C` `--samples N` `--conversion-cruise-s S` `--workers N` `--out DIR` `--no-write` `--help` |
| `node scripts/run-mission.js [presetId\|all] [missionType]` | one headless mission with phase table | `--wind 6.5` `--winddir 90` `--gust 3.5` `--temp 15` `--cruise 18` `--cruiseTime 30` `--maxTime 300` `--sensors realistic\|ideal` `--csv out.csv` `--trace` |
| `node scripts/bundle.js` | build `dist/sky3-evtol-sim.html` | `--out FILE` `--strip` |
| `node scripts/ui-smoke.js` | browser smoke test (needs Playwright + Chromium) | `--bundle`; set `SMOKE_OUT=DIR` for screenshots |
| `node scripts/serve.js [port]` | static dev server | `PORT` environment variable |

Validation cases: `calm`, `wind0`, `wind90`, `wind180`, `cold`, `hot`, `gust`, `gust0`, `mismatch-mass`, `mismatch-thrust`, `mismatch-cg-fwd`, `mismatch-cg-aft`, `mismatch-inertia-hi`, `mismatch-inertia-lo`, `mismatch-bias`.

Notes:

- **`validate.js` and `trade-study.js` overwrite the committed reports in `docs/` by default.** Use `--no-write` or `--out` for partial or experimental runs (a single preset, `--quick`, a case subset).
- `validate.js` exits non-zero when any run fails, which the current matrix does.
- The trade study reads the wind-transition pass fraction from `docs/validation/robustness-seeds.json`. Re-run `--seeds 0,5,9,13` first after controller changes.

## Repository layout

| Path | Contents |
|---|---|
| `src/core/` | math, atmosphere, wind (Dryden), filters, RNG, integrator |
| `src/physics/` | aero strips, rotor BEMT tables, motor/ESC, battery (with thermal), ground contact, 6-DOF assembly |
| `src/control/` | control allocator, attitude, multicopter and fixed-wing loops, transition state machine |
| `src/vehicle/` | the 7 presets, builder, mass properties, parameter schema |
| `src/sim/` | simulator (with sensor and navigation error models), missions |
| `src/analysis/` | trim, performance, trade study, requirements checks |
| `src/ui/`, `index.html` | browser app |
| `scripts/`, `tests/` | CLI tools, unit and integration tests |
| `docs/` | specification, research notes, validation and trade-study reports |
| `vendor/`, `dist/`, `dev/` | vendored three.js, single-file build, development demo page |

## Validation summary

| Set | Runs passed |
|---|---|
| Seed 0: environment cases | 52/56 |
| Seed 0: model-mismatch cases | 45/49 |
| Seeds 0, 5, 9, 13: all cases | 391/420 |

Over the four seeds, tilt-2p2, quadplane, tilt-tri and tilt-quad pass 60/60; tilt-wing 53/60; Osprey and tailsitter 49/60. Failures are mostly wing stall or altitude loss in the back transition (tailsitter, tilt-wing), and Osprey front-transition aborts and landing tilt. Two Osprey tailwind seeds end in a crash after the abort.

See [mission-matrix.md](docs/validation/mission-matrix.md) and [robustness-seeds.md](docs/validation/robustness-seeds.md). Pass criteria are stated at the top of each.

## Known limitations

**Propulsion**

- No measured data for the exact props. Rotor tables use blade-element theory with assumed chord distributions and generic section data; some motor constants are from memory in the research notes.
- Post-stall section behaviour in strongly oblique flow is uncertain (matters for partial conversion).

**Aerodynamics and structure**

- Quasi-steady strip aerodynamics: no dynamic stall, no spanwise lift solution (roll damping and aileron power read about 19 % high at aspect ratio 8).
- Rotor wakes act on the wing and tail strips (slipstream, hover download). Rotors do not see each other's wakes, and the wing does not change the rotor inflow.
- Nacelle drag does not rotate with tilt, which flatters a tilted nacelle.
- Rigid airframe with fixed CG and inertia. No flexibility, vibration modes, fatigue or servo hinge loads (SKY3-003).

**Sensors, control, environment**

- The navigation filter is modelled as smooth random errors on the true state, not as an EKF: no GNSS dropouts, magnetometer spikes or sensor failures. The wind estimate is a lagged copy of the true wind.
- Motor faults (one motor/ESC failed, or partial blade-area loss on one rotor) can be injected through `opts.faults` (`src/sim/faults.js`) and are flown in the design-comparison campaign (group G12). The controller is not told about them: there is no fault detection or fault-tolerant allocation. Servo failures (a stuck tilt servo, a failed control surface) are not modelled.
- The controller is this project's own (INDI-based), not PX4 or ArduPilot firmware.
- Turbulence results use four seeds, a small sample. The wind field is uniform over the airframe (no rotational gusts), and there is no wing ground effect.
- Flat rigid ground with point contacts. Battery model has no relaxation, ageing or cell imbalance, and the cell current limit is not enforced.

**Design inputs**

- Mass budgets are estimates, and presets are hand-sized, not individually optimised.

## Documentation

- [docs/DESIGN_COMPARISON_REPORT.md](docs/DESIGN_COMPARISON_REPORT.md): three-design comparison campaign (tilt-2p2, quadplane, tailsitter-quad), results and decision guide
- [docs/campaign/](docs/campaign/README.md): campaign method and pre-registered decision rules, generated results (`summary.md`, `tables.md`, `figures/`) and the unscored tailsitter tuning probe (`probe.md`)
- [docs/TRADE_STUDY.md](docs/TRADE_STUDY.md): method, results and decision guide
- [docs/SPEC.md](docs/SPEC.md): conventions and module interfaces
- [docs/PHYSICS.md](docs/PHYSICS.md): physics models and their fidelity limits
- [docs/CONTROL.md](docs/CONTROL.md): flight controller and transition logic
- [docs/VALIDATION.md](docs/VALIDATION.md): test suite, closed-loop mission matrix, pass criteria and every remaining failure
- [docs/trade-study/results.md](docs/trade-study/results.md): generated trade-study output
- [docs/validation/](docs/validation/): closed-loop matrices
- Research notes: [rotor, motor, battery](docs/research/01-rotor-motor-battery.md), [aero, atmosphere, wind](docs/research/02-aero-atmosphere-wind.md), [control and transition](docs/research/03-vtol-control-transition.md), [configuration survey](docs/research/04-configuration-survey.md), [sizing](docs/research/05-sizing-presets.md), [verification and stability](docs/research/06-verification-stability.md)

## License

MIT (as declared in `package.json`). Vendored three.js has its own notice in `vendor/THREE_LICENSE`.
