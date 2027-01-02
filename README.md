# Sky 3-1 eVTOL transition simulator

A browser-based 6-DOF physics and flight-control simulator for the Stanford Student Robotics **Sky 3-1** fixed-wing eVTOL. It flies take-off, hover, the front transition, wing-borne cruise, the back transition and landing for seven VTOL configurations with the same physics and environment, and compares them with a focus on power efficiency. The main design is the 2+2 tilt-rotor `tilt-2p2`; ten alternative motor placements of it can be flown too. It is plain ES modules with no npm dependencies and no build step for development.

**Nothing here has been validated against bench or flight data from team hardware.** Use it to compare designs and to decide what to measure next. The choice of design is left to the team.

**New to the project?** Read [docs/PROJECT_GUIDE.md](docs/PROJECT_GUIDE.md) first: what the project is, the requirements, the history, the architecture, a map of every document and a glossary. Coding agents: also read [CLAUDE.md](CLAUDE.md).

## Quick start

| Goal | How |
|---|---|
| Just use it | Open `dist/sky3-evtol-sim.html` in a browser. It is one self-contained file and works offline. Or access https://raw.githack.com/ManvikPasula/sky3-evtol-sim/main/dist/sky3-evtol-sim.html . |
| Develop | `npm start`, then open <http://localhost:8080>. Another port: `node scripts/serve.js 9000` or `PORT=9000 npm start`. |
| Test | `npm test`: 829 tests in 76 files, about 4 min on an idle 4-core machine (6–7 min when it is shared). Use Node 22: `package.json` says `>=18`, but the test script's glob pattern needs Node 21 or later, and only Node 22 was tested. |
| Rebuild the single file | `npm run bundle` after any change to `src/`, `index.html` or `vendor/`. No test checks that the committed `dist/` file is up to date. |

If the real simulator modules fail to load in the browser, the app falls back to a mock back-end: it shows a red banner and a "Physics: MOCK" chip, and hides the placement selector.

## Using the simulator

1. **Pick a design** in the top bar. The grid button (▦) next to it opens a gallery of preset cards with pros and cons, plus top-view cards of the motor placements. With `tilt-2p2` loaded, a **Motor placement** selector appears next to it (see [below](#motor-placements-of-tilt-2p2)).
2. **Edit the design** in the left sidebar's **Vehicle** tab. Derived metrics update live. The parameter editor has a filter box, groups (mission and mass, wing, tail, fuselage, booms, rotors, transition, motor, battery, controller, structure), a ↺ per field, and Enter to commit. An edited design shows "modified · N". The panel buttons reset to the preset (or "Reset to placement"), import and export the design.
3. **Set the environment** in the **Environment** tab: field temperature (−10 to 40 °C), field elevation (shows density and density altitude), mean wind at 6 m above ground and its direction (where it comes from), turbulence (none, light, moderate, severe or auto) and a discrete 1−cos gust.
4. **Choose a mission** in the **Mission** tab (ten choices below), with take-off altitude, cruise airspeed (default 18 m/s), cruise duration, hover duration and heading. Changing the mission or the environment resets the simulation.
5. **Fly it:** ▶ Run Mission (or Space), ❚❚ Pause, Step (0.1 s of simulated time), ↺ Reset, speed 0.25× to 16×, and Auto or Manual mode.
6. **Watch** the 3-D view (cameras Chase, Orbit, Side, keys 1 2 3; the mouse wheel zooms, and in Orbit you drag to turn the view). Toggles: HUD, Forces, Trail, X-ray, Wind (windsock) and Surf ×3. Every control surface moves with its true servo deflection; "Surf ×3" draws the deflections three times larger, and the HUD's "Control surfaces" block always shows true degrees. The dock under the view has live charts (tabs Flight, Transition, Propulsion & power, All; time window 30 s to 5 min; drag its top edge to resize). The right sidebar shows live readouts, the mission-result card, the phase and energy table and the event log.
7. **Check the mass model and add CAD parts** in the **Build** tab: centre of mass, inertia, static margin, a CG optimizer, STL / OBJ / drone-com imports and suggested changes, then *Apply & fly* (see [below](#build-view-centre-of-mass-cad-files-suggestions)).
8. **Test your own autonomy code** in the **Autonomy** tab: write a controller against the raw sensors, run it with faults, wind and a mission map, and get the PX4 SITL command for the same design (see [below](#autonomy-view-test-controller-code)).

**Drop files anywhere on the page:** STL, OBJ, CSV and parts JSON open the Build tab's import dialog, a design JSON loads the design, and a `.js` controller, mission map or PX4 `run.json` opens in the Autonomy tab.

**Missions:** `transition-test` (take-off, hover, both transitions, short cruise, land), `hover-gust` (position hold in wind and gusts), `circuit` (out, loiter, return, land at the pad), `endurance-sample` (long cruise; use time acceleration), `delivery` (multi-stop), `inspection` (stations), `go-around`, `survey` (loiter), `hover-endurance`, and **Manual flight**. [docs/CONTROL.md](docs/CONTROL.md) §14.1 describes what each one flies.

The Mission tab's cruise speed defaults to 18 m/s for every design. The trade study flies each design at its design speed (17 m/s; tailsitter 18 m/s), so set 17 m/s to compare with the numbers below. The app always uses the realistic sensor profile.

**The app remembers your settings.** The last design and placement, environment, mission, speed, camera, toggles, open tabs and dock size, and the Analysis tab's weights, design set and last trade-study result are stored in the browser (`localStorage` keys starting with `sky3:`). Without a URL hash the app opens the last design, and leftover wind or mission settings come back too. Clear the site data to start fresh. Parameter edits are **not** stored: export the design to keep them.

**Links (URL hash):** `#preset=<id>` opens any preset, `&placement=<id>` a motor placement, `&view=analysis`, `&view=build` or `&view=autonomy` a tab. `#placement=<id>` alone implies `tilt-2p2`, and `#preset=tilt-2p2@<id>` is rewritten to the short form. An unknown placement loads `ref` with a notice. Changing the hash in an open page switches the design. Edits are not in the hash; share a design file instead.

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

- **Power required against airspeed** (stall, best-endurance and best-range speeds; flown samples overlaid) and the **transition corridor** (airspeed by tilt, about 600 trims). ↻ Recompute re-runs them for the current design.
- **Trade study:** a design-set selector (the 7 configurations, the 11 tilt-2p2 placements, or both, 18); *Quick study (static)* uses trim only, *▶ Full study (fly missions)* also flies the transition and hover-gust missions with 1 or 4 turbulence seeds. Pick a weight profile (Balanced, Power efficiency, Robustness, Simplicity) or drag the sliders; click a row for its per-criterion breakdown.
- **SKY3 requirements compliance** for the current design (pass, warn, fail, n/a).
- The analysis runs in a Web Worker. Its score and "Best" use the app's adjustable weights, not the studies' pre-registered rules. The browser study has no wind-transition pass fraction (that comes from the offline validation sweep), so its robustness ranking can differ from [docs/trade-study/results.md](docs/trade-study/results.md).

### Build view: centre of mass, CAD files, suggestions

The Build tab is the centre-of-mass calculator (the drone-com format: millimetres, grams, x forward, y left, z up, origin at the simulator datum) wired to the simulator.

- **Start:** it opens the current design's mass items as parts (battery, payload, avionics, wing, tail, fuselage, booms, motors, ESCs, …). Click a part in the list or the 3-D view; edit mass, position, rotation, size and shape in the editor, or drag the part (horizontal plane; hold Shift for vertical). W / E switch the gizmo between move and rotate, F fits the view, D makes a mirror copy across the centre line, Del deletes, Ctrl+Z / Ctrl+Shift+Z undo and redo. The `wiring + misc` allowance follows the CG of the other parts and cannot be moved.
- **Mass & CG** tab: total mass, CG, thrust centre, inertia tensor and principal moments, a per-group breakdown, and for the vehicle rebuilt from your edits the simulator's static margin, CG in % MAC, T/W and hover thrust per rotor. The live overlay in the 3-D view shows the same numbers; the markers are the CG (yellow), the simulator's CG target (cyan), the drone-com target (green) and the neutral point (magenta).
- **Optimize** tab: pick the parts that may move (or *Typical movable parts*: battery, payload, avionics ±60 mm), the axes and limits, and a target (the simulator's CG target, the document's target or your own point). *Solve* finds the least-cost moves; *Toggle preview* shows them as ghosts; *Apply to document* keeps them. It does not check for collisions.
- **Import** (button or drop): **STL / OBJ** from any CAD tool. A dialog sets units (guessed), up axis, where the part goes (at the current CG, or at its CAD coordinates plus an offset), its mass or density, and its role (battery, payload, imu, gnss, …); mass properties come from the mesh itself. **Mode → replace everything in the simulator** makes the mesh (and any further meshes you import) the whole mass model: every generated part is switched off and Apply uses *whole design (\*)*. Switch parts back on in the list if the mesh lacks them (for example the battery or motors). The aerodynamic geometry still comes from the design parameters. **drone-com JSON** (also what its Fusion 360 script exports), a parts array, sky3-parts JSON and CSV add parts or replace the document. A full design JSON loads as a design.
- **Apply to simulator** sends the document to the simulator as `params.parts`. *Changed groups* (default) replaces only the generated groups you changed and adds new parts; *whole design (\*)* replaces every generated mass (the wiring allowance then stops scaling). *Apply & fly ▶* also switches to the Simulator tab and flies the mission. The chip next to the buttons says whether the simulator has your edits.
- **Suggestions** tab: *Analyse* checks the design with a hover trim and the last flight (if you flew one) and lists findings by severity, each with its evidence, the proposed change, and whether the effect was **rebuilt and checked** or is a **first-order estimate**. *Preview* shows the effect; *Apply* makes the change (Ctrl+Z undoes it). PX4 parameters (EKF2 sensor offsets), thermal changes and component swaps are notes to act on yourself. Suggestions are checks against limits, not a best design: the design choice stays with the team.
- **Files** tab: save named configurations in the browser, export drone-com JSON (opens in drone-com), CSV or sky3-parts JSON (what `scripts/parts.js` and `--parts` read), reload from the simulator or remove all CAD parts.

### Autonomy view: test controller code

- **Write a controller** in the editor or load a template (*Pass-through / logging*, *Raw-sensor hover hold* for tilt-rotors, *Built-in controller wrapper*). Define `externalController(sensors, sim, dt, ctx)`, called every control tick (250 Hz) with the raw sensor packets (`imu`, `baro`, `mag`, `gnss`, `airspeed`, `range`), returning `{ rotorOmegaCmd, servoCmd }` in `model.rotors` / `model.servos` order; an optional `init(sim, ctx)` runs once. `ctx.plot(name, value)` adds a plot channel, `console.log` goes to the console pane, `ctx.builtin()` gives the built-in controller's command, `ctx.hoverThrust()` and `ctx.omegaForThrust(i, T)` help with the rotor maths. Open and save `.js` files; Ctrl+Enter runs.
- **Run options:** sensor profile (realistic, degraded, ideal) and seed, duration, wind and turbulence, a mission map (the built-in Stanford demo or your own map JSON), sensor faults as JSON (for example `[{"sensor":"gnss","type":"off","t0":10,"t1":20}]`), and the thermal, flown-loads and rangefinder monitors.
- **Watch it:** a chase 3-D view, a 2-D map with fence, obstacles and track, sensor-vs-truth plots, and a summary at the end (outcome, map clearances, geofence breaches, thermal and loads results). Errors show the line in your code; a hanging loop is stopped.
- **PX4 SITL:** the PX4 section gives the `scripts/px4-sitl.js` command for the same design, map and CAD parts (with downloads of `parts.json` and the map), and *Load run.json…* replays a PX4 flight in the 3-D view with plots. PX4 itself runs from the command line ([docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md) §4).
- Your code runs in the page with the page's permissions; only run code you trust.

### Export and import

- **Design file** (Vehicle tab, Export): `sky3-<preset>[-<placement>]-design.json` with `{preset, placement, params}`. Import restores the preset, the placement, the edits and the "modified" marker. Import also accepts a run JSON or a bare params object.
- **Run JSON** (top bar ⤓ JSON): `sky3-<preset>[-<placement>]-run.json` with the design parameters, environment, mission, derived model data, summary and events.
- **Telemetry CSV** (top bar ⤓ CSV): `sky3-<preset>-<mission>-telemetry.csv`, 50 Hz log with a header comment. The file name does not include the placement.
- **Console:** `window.sky3` is the app object, for example `sky3.trimCheck(17)` or `sky3.designText()`.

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
- **Source:** trim and budget values (not flown) on the audited physics with the best-estimate parameter set ([docs/PARAMETER_SET.md](docs/PARAMETER_SET.md)), from `node scripts/physics-metrics.js all` (re-checked on code `4fc7756`). The trade study's own values differ by up to 0.2 min of endurance.
- **Power:** hover and cruise W are trimmed bus power at 15 °C including avionics, at 17 m/s unless noted.
- **Mission Wh** is the reference mission: 30 m climb, both transitions, 45 min cruise, landing.
- **Static T/W:** take-off at mid-charge; landing at the touchdown state of the reference mission (about 32 % charge left).
- **SKY3-009a:** bold marks a take-off T/W below 1.8 (fail). A landing value below 1.8 is a warning.

The full compliance matrix is in [docs/trade-study/results.md](docs/trade-study/results.md), explained in [docs/TRADE_STUDY.md](docs/TRADE_STUDY.md). The closed-loop matrix reports cruise power a few percent lower, mainly because its reference sensor seed has a pitot that reads high, so every design flies slightly slow; the trade study removes that scale error.

## Autonomy simulator (sensors, PX4, maps, CAD, thermal, loads)

The plant doubles as a simulator for autonomy code ([docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md)). Everything is opt-in:

- **Raw sensors:** `sensorSuite: 'realistic'` gives IMU, baro, WMM magnetometer, GNSS with latency, airspeed and rangefinder, with mounting, drift, noise and faults.
- **Mission maps:** `missionMap: json` adds geodetic home, terrain, obstacles, geofence, wind and GNSS outages; see `maps/stanford-oval.json`.
- **In-process autonomy code:** `control: 'external'` with `externalController(sensors, sim, dt)`.
- **PX4 SITL** in lockstep over MAVLink HIL, with a generated airframe and mission upload:

  ```bash
  node scripts/px4-sitl.js run tilt-2p2 --map maps/stanford-oval.json --launch --px4 <PX4-Autopilot> --auto
  ```

  An optional PX4 patch (`px4/patches/`, [px4/README.md](px4/README.md)) gives PX4's tiltrotor an airspeed-scheduled front transition modelled on the sim's controller; it removes the dive and 5 g pull-out after PX4's stock transition on the tilt-2p2 ([docs/PX4_TILTROTOR.md](docs/PX4_TILTROTOR.md)).

- **CAD parts** from Fusion 360 through the drone-com CG calculator (a separate repository): `params.parts`, `scripts/parts.js`.
- **Thermal network** for motors, ESCs, battery and bay, driven by losses and airflow: `thermal: true`, `scripts/thermal-study.js`.
- **Flown structural loads** with margins against the E11 sizing and rainflow fatigue: `loads: true`, `scripts/flown-loads.js`.

## Motor placements of tilt-2p2

[docs/MOTOR_PLACEMENT_STUDY.md](docs/MOTOR_PLACEMENT_STUDY.md) ([PDF](docs/MOTOR_PLACEMENT_STUDY.pdf)) compares ten ways to place the four motors of `tilt-2p2` against a reference layout `ref`, with performance, preliminary structures and manufacturability for each. Each placement was chosen to fly better (P), to be easier to build (M), or both. The pre-registration is [docs/placement-study/PLAN.md](docs/placement-study/PLAN.md); the file map, regeneration order and run cache are explained in [docs/placement-study/README.md](docs/placement-study/README.md).

To fly them in the app, load `tilt-2p2` and use the **Motor placement** selector in the top bar (hidden for the other presets):
- **"Preset (trade-study settings)"** is the plain `tilt-2p2` preset. It is **not** the study reference `ref`, which adds segmented boom drag; compare placements with `ref`.
- Then the group "Placement study (ref + 10 variants)" and the group "Sensitivity variants" (9 designs).
- Choosing an entry loads its full parameter set as a starting point. Every parameter stays editable; an edited design is marked, and "Reset to placement" restores the loaded one.
- The Vehicle tab's **Motor placement** panel shows the design's top view, mass, motor and servo counts and static margin, why it was chosen and what changes, with "Compare placements", "Cards" and a list of all 11 designs.
- The URL hash carries the choice (`#preset=tilt-2p2&placement=low-boom`), and design files keep it. The Analysis tab can compare the placement designs in place of, or together with, the seven presets.

## Where the design decision stands

The studies inform the choice; they do not make it. In short (details and the decision guides in the reports):

- **Three main designs** ([docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md), [PDF](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.pdf); campaign-3, 2,924 runs in 17 scenario groups):
  - Reference-mission energy is 188.0 / 190.2 / 196.7 Wh for tilt-2p2 / quadplane / tailsitter-quad in trim (187.6 / 190.2 / 195.6 Wh flown). **No energy, endurance or cruise-power difference survives the paired uncertainty study** ([docs/uncertainty/](docs/uncertainty/README.md)); only the tailsitter's lower hover power (against tilt-2p2), its lower mass and its higher stall speed do.
  - The energy lead over the tailsitter holds only if the landing gear is faired (about 0.0025 m² drag area).
  - tilt-2p2 is the only one of the three without a hard requirement failure. Its SKY3-009a grade is a warning: static T/W 1.83 at take-off but 1.75 at the landing state. (Its moment-balanced T/W, the T/W at which the first rotor saturates, is 1.71 at take-off and 1.63 at landing.) The quadplane (T/W 1.76) and the tailsitter (T/W 1.77, and one gust-hold run that drifted 4.08 m against the 4 m limit) fail. No design reaches T/W 1.8 at −10 °C (1.48 / 1.49 / 1.52).
  - In 6.5 m/s wind, tilt-2p2 and the quadplane complete every transition on the mission criteria; the tailsitter completes 9 of 30. Most wind comparisons of tilt-2p2 and the quadplane are "not established (model domain)", because their landings sit at the edge of the rotor model's vortex-ring region.
- **Seven presets** ([docs/TRADE_STUDY.md](docs/TRADE_STUDY.md)): tilt-2p2 ranks first under all four weight profiles because it is the only preset without a hard requirement failure. That says nothing about its scores: its 1.4 % energy lead over the quadplane is far inside the input uncertainty.
- **Motor placements** ([docs/MOTOR_PLACEMENT_STUDY.md](docs/MOTOR_PLACEMENT_STUDY.md)): no placement beats the reference on both performance and manufacturing. `short-pods` (−5.3 %, from its larger props) and `swap-pusher` (−4.1 %) cut hover power; none is decided better on mission energy, endurance, wind envelopes or fault tolerance. Every design, the reference included, needs a mechanical tilt stop, and 9 of the 11 need a larger tilt servo.

The earlier, pre-audit comparison ([docs/DESIGN_COMPARISON_REPORT.md](docs/DESIGN_COMPARISON_REPORT.md)) is kept as the historical record; its numbers are superseded.

**Verify on hardware first** (these decide whether the numbers above hold):
1. **Thrust stand:** static thrust, current and rpm of the real motor, ESC and props on the real pack, and a 4-wire winding-resistance measurement. Hover draws 39.2 A per cell on tilt-2p2 against a 45 A continuous rating; no pulse rating is known for the P45B.
2. **Forward-flight prop data** (tunnel, vehicle-mounted rig or flight logs): a static stand cannot measure it. See [docs/DRAG_BUDGET.md](docs/DRAG_BUDGET.md).
3. **Mass:** weigh parts as they are built. The T/W ≥ 1.8 margin is small or negative for every design.
4. **Pack:** internal resistance against temperature and charge, a pulse rating, a cool-down curve in its bay.
5. **Airframe and gear drag:** glide or steady-cruise power tests with a calibrated airspeed sensor.
6. **Tilt mechanism and structure:** tilt-servo torque, holding stiffness and backlash under load; boom and wing stiffness.
7. **Transitions in wind:** the pass fractions reflect this simulator's controller, not PX4 or ArduPilot.

**Validation in one line.** Every closed-loop run gets a result status (NUMERIC, SOLVER, DOMAIN, FAIL, LIMIT or PASS; see [docs/VALIDATION.md](docs/VALIDATION.md) §2.3–§2.4 and [docs/CONTROL.md](docs/CONTROL.md) §14.4). The seed-0 matrix of the seven presets has 64/105 strict passes (84/105 with DOMAIN-only runs counted as passes; mission criteria met in 87/105), and the four-seed sweep 248/420 (334/420; 344/420). `node scripts/validate.js --check` reports these files as stale on code `4fc7756`, for a known and harmless reason; spot checks reproduce them exactly ([docs/VALIDATION.md](docs/VALIDATION.md#freshness-at-4fc7756)).

## Command-line tools

Run from the repository root. Times are from a 4-core machine. **Most of these scripts overwrite committed results in `docs/` by default**: use `--no-write` or `--out DIR` for experiments.

**Flying and checking**

| Command | Purpose | Options |
|---|---|---|
| `node scripts/run-mission.js [presetId\|all] [missionType]` | one headless mission with a phase table (about 11 s); accepts `tilt-2p2@<placement>`. How to read its output: [PROJECT_GUIDE §7.3](docs/PROJECT_GUIDE.md#73-fly-one-mission-from-the-command-line) | `--wind 6.5` `--winddir 90` (from) `--gust 3.5` `--temp 15` `--cruise 18` `--cruiseTime 30` `--maxTime 300` `--sensors realistic\|ideal\|degraded` `--map maps/x.json` (mission map) `--parts parts.json` (CAD parts) `--csv out.csv` `--trace`. The `--cruiseTime 30` and `--maxTime 300` defaults override the mission's own (so `endurance-sample` flies 30 s and plan missions can be cut off). With `--map` the map supplies the mission and environment: the mission name, `--cruise` and `--cruiseTime` are ignored, only the environment flags you give override the map, and `--maxTime` defaults to 1200. Prints no result status |
| `node scripts/validate.js [presetId\|all]` | closed-loop matrix with result status: seed-0 matrix 610 s, four-seed sweep 1754 s on 2 workers; one cell about 12 s | `--cases all\|env\|mismatch\|calm,wind0,...` `--seed K` or `--seeds 0,5,9,13` `--sensors realistic\|ideal\|degraded` `--workers N` `--out DIR` `--no-write` `--check` |
| `node scripts/fw-control-check.js [ids\|main\|all]` | airplane-mode moment shares of surfaces against differential thrust, flown; writes `docs/verification/cruise-control.*` only with `--out` | `--policy auto\|off\|on\|yaw` `--scenarios cruise,turn,climb,xwind,motorout` `--compare POLICY` `--seed K` `--workers N` `--sensors ideal` `--json FILE` `--quiet` `--out DIR` |
| `node scripts/physics-metrics.js [ids\|main\|all]` | key trim and budget metrics for before/after comparisons (`main` = the three compared designs, about 7 s); accepts `tilt-2p2@<placement>` | `--fly` `--json out.json` `--compare base.json` |

Validation cases: `calm`, `wind0`, `wind90`, `wind180`, `cold`, `hot`, `gust`, `gust0`, `mismatch-mass`, `mismatch-thrust`, `mismatch-cg-fwd`, `mismatch-cg-aft`, `mismatch-inertia-hi`, `mismatch-inertia-lo`, `mismatch-bias`.

**Studies and campaigns**

| Command | Purpose | Options |
|---|---|---|
| `node scripts/trade-study.js` | seven-preset trade study (674 s on 2 workers; `--quick` about 16 s) | `--quick` `--presets all\|id1,id2` `--gust-seeds 0,5,9,13` `--temp C` `--samples N` `--conversion-cruise-s S` `--spot-checks id1,id2\|none` `--allow-stale-validation` `--workers N` `--out DIR` `--no-write` `--help` |
| `node scripts/campaign.js` | three-design campaign (2,923 first-stage runs plus up to 2 stage-2 plan flights; the committed results hold 2,924 records; about 2 h 23 min on 3 workers); default `--out docs/campaign-updated`, 2 workers, cache `.campaign-cache/` | `--groups G1,...` `--designs ...` `--seeds 0,5,9` `--workers N` `--quick` `--out DIR` `--no-write` `--force` `--cache DIR` `--max-stages N` `--uncertainty FILE` `--list` `--help` |
| `node scripts/campaign-report.js` | campaign figures and `tables.md` from the committed results (under 1 s) | `--in DIR` `--out DIR` `--uncertainty FILE` `--placement` |
| `node scripts/campaign-probe.js` | the unscored tailsitter tuning probe | `--workers N` `--stages ...` `--out DIR` `--no-write` `--list` `--help` |
| `node scripts/uncertainty-study.js` | paired Latin-hypercube uncertainty study of the three designs (512 draws about 16 min on 2 workers); writes `docs/uncertainty/` **and rewrites `docs/PARAMETER_REGISTRY.md` without its placement section** (then run `placement-campaign.js --registry`) | `--draws N` (default 256) `--workers K` `--quick` `--seed S` `--presets a,b,c` `--only ids` `--exclude ids` `--level 0.9` `--out DIR` `--no-write` `--registry-only` `--note TEXT` `--help` |
| `node scripts/placement-campaign.js` | motor-placement campaign, uncertainty run and registry section | `--list` `--calibrate` `--cuts none` `--uncertainty-run` `--registry` `--help` and more; see below |
| placement-study scripts | `placement-carry-over.js`, `placement-verdicts.js`, `placement-flown-loads.js`, `placement-gear-sensitivity.js`, `placement-figures.js`, `placement-deltas.js`, `structures.js`, `placement-performance/*.mjs` | order, inputs and outputs in [docs/placement-study/README.md](docs/placement-study/README.md#regenerate-in-order) |

**Autonomy simulator** (opt-in; see [docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md); none of these write to `docs/`)

| Command | Purpose | Options |
|---|---|---|
| `node scripts/px4-sitl.js airframe\|run\|plan [presetId]` | PX4 SITL: generated airframe, lockstep MAVLink HIL bridge, map mission upload ([docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md)) | `--px4 DIR` `--map F` `--launch` `--auto` `--speed 1\|0` `--duration S` `--port N` (4560 with `--launch`) `--sensors P` `--rangefinder` `--seed K` `--id N` `--parts F` `--thermal` `--loads` `--out F`. Exit 0 ok, 1 error, 2 crashed, 3 never flew, 4 PX4 stalled |
| `node scripts/parts.js export\|report\|params [presetId] [parts.json]` | CAD parts pipeline and the drone-com CG calculator | `--out F` `--replace g1,g2\|*` `--origin x,y,z` `--json` |
| `node scripts/thermal-study.js [presetId] [missionType]` | motor, ESC, battery and bay temperatures against limits | `--temp C` `--sweep 15,25,35` `--hover S` `--map F` `--parts F` `--esc bay\|slipstream` `--inlet CM2` `--soak C` `--trace S` `--csv F` `--json` |
| `node scripts/flown-loads.js [presetId] [missionType]` | flown root bending / torsion / shear, margins against the E11 sizing, rainflow fatigue | `--map F` `--parts F` `--wind V` `--winddir D` `--turb T` `--gust V` `--temp C` `--seed K` `--csv F` `--json` |

**Verification pages**

| Command | Purpose | Options |
|---|---|---|
| `node scripts/drag-budget.js` | cruise drag and power budget and lifting-line check (about 16 s); rewrites `docs/DRAG_BUDGET.md` **and** `docs/verification/lifting-line.md` completely | `--presets a,b,c` `--no-write` `--json FILE` `--help` |
| `node scripts/authority.js` | control-authority and open-loop mode screen (2–8 s per design, under a minute for all seven); writes `docs/verification/control-authority.*` | `--designs all\|main\|ids` `--dv 1` `--no-td` `--no-rate` `--out DIR` `--no-write` `--json FILE` `--help` |
| `node scripts/convergence.js` | step, resolution, seed, contact, rotor-solver and reproducibility checks (12–17 min on 2 workers); writes `docs/verification/convergence.*` | `--sections step,res,seeds,contact,rotor,repro` `--designs ...` `--cases calm,turb,gust,land` `--dts 4,2,1,0.5` `--variants ...` `--workers N` `--no-align` `--out DIR` `--no-write` `--json FILE` |

**Build, serve, export**

| Command | Purpose | Options |
|---|---|---|
| `node scripts/bundle.js` (`npm run bundle`) | build `dist/sky3-evtol-sim.html` (under 1 s; 3,918 KiB, about 3.83 MiB, of its 4 MiB limit; the embedded worker is always comment-stripped) | `--out FILE` `--strip` `--keep-worker-comments` `--artifact` (for sandboxed hosts: shows export text to copy instead of downloading) |
| `node scripts/serve.js [port]` (`npm start`) | static dev server, default port 8080 | `PORT` environment variable (wins over the argument) |
| `node scripts/ui-smoke.js` | browser smoke test against the real modules (90 checks, including the Build and Autonomy views; needs Playwright + Chromium); run on an idle machine, its frame-gap check is timing-sensitive | `--bundle` (97 checks against the single file); `--views-only` (only the Build / Autonomy views and the layout checks); `SMOKE_OUT=DIR` for screenshots. Playwright must be resolvable by `require()`: see the note below |
| `node scripts/md-to-pdf.js <in.md> [out.pdf]` | export a Markdown report to PDF (needs Playwright + Chromium) | `--html out.html` `--paper Letter\|A4` `--meta "line under the title"` `--repo-url URL` (relative links point at the project's GitHub repository; set this for a fork) |

**Notes**
- **`--help` is not safe on every script.** These have none and run when given an unknown flag: `validate.js` (full matrix, overwrites `docs/validation/`), `convergence.js` (full study, overwrites its outputs), `fw-control-check.js` (flies all presets), `run-mission.js`, `physics-metrics.js`, `campaign-report.js`, `placement-flown-loads.js` and `structures.js` (both overwrite committed placement outputs), `placement-performance/generate.mjs`, `placement-deltas.js` (prints every delta; harmless), `bundle.js` (rebuilds `dist/`), `serve.js` (takes `--help` as the port: it stops with an error, or starts the server if `PORT` is set) and `ui-smoke.js` (runs the smoke test). `placement-gear-sensitivity.js` rejects `--help`. Read the comment at the top of the script instead.
- **"Playwright is not installed"** from `md-to-pdf.js` or `ui-smoke.js`: Playwright must be resolvable by `require()`. If it is installed globally, prefix the command with `NODE_PATH=$(npm root -g)`; otherwise install it outside the repository (the project has no npm dependencies).
- `validate.js` exits non-zero when any run fails, which the current matrix does.
- `node scripts/validate.js --check` runs nothing: it exits 3 when the stored matrices were generated by different code (provenance: git commit and code hash). On `4fc7756` it exits 3 for a known reason ([docs/VALIDATION.md](docs/VALIDATION.md#freshness-at-4fc7756)).
- The trade study reads the wind-transition pass fraction from `docs/validation/robustness-seeds.json`. Re-run `validate.js --seeds 0,5,9,13` first after controller or physics changes; while that file reads as stale (as on `4fc7756`), a trade-study run drops the `transitionRobustness` criterion unless you pass `--allow-stale-validation`.
- A campaign re-run on today's code flies every run again, because the code tag has changed since the committed results ([docs/campaign-updated/README.md](docs/campaign-updated/README.md#reproducing-on-todays-code)).

## Repository layout

| Path | Contents |
|---|---|
| `src/core/` | math, atmosphere, wind (Dryden turbulence, gusts), filters, seeded RNG, RK4 integrator |
| `src/physics/` | aero strips (dynamic stall, downwash lag), rotor BEMT tables (optional slipstream swirl), motor and ESC, battery (limits, thermal), coupled bus solve, ground contact, 6-DOF assembly with moving assemblies, opt-in thermal network for motors, ESCs, battery and bay (`thermal.js`) |
| `src/control/` | flight controller: mode manager and transition logic, INDI inner loop, control effectiveness and WLS allocation, attitude, multicopter loops, fixed-wing TECS and L1, quad-chute, land detector ([code map](docs/CONTROL.md#17-code-map)) |
| `src/vehicle/` | the 7 presets, the motor-placement registry (`placements.js`), builder, mass properties, parameter schema, CAD parts pipeline (`parts.js`) |
| `src/sim/` | simulator (sensor, wind-estimate and navigation-error models, result status), missions, mission maps (`missionMap.js`), rotor and servo faults |
| `src/sensors/` | opt-in raw sensor suite: IMU, barometer, magnetometer (WMM), GNSS, airspeed, rangefinder; noise processes and geodesy |
| `src/px4/` | MAVLink v2 codec, PX4 airframe generator, lockstep SITL bridge, MAVLink client (mission and fence upload) |
| `src/analysis/` | trim, performance and budgets, trade study, requirement checks, campaign, control-authority screen, lifting line, parameter registry and uncertainty study, preliminary structures (`structures.js`), flown loads and fatigue (`flownLoads.js`) |
| `src/ui/`, `index.html` | browser app: `main.js` (entry), `panels.js` (sidebar, parameter editor, gallery), `placementUi.js`, `analysisView.js` (Analysis tab, Web Worker), `scene.js` / `aircraftMesh.js` / `hud.js` (three.js view), `plots.js`, `format.js`, `coords.js`, `mock.js` (fallback) |
| `scripts/` | command-line tools; `scripts/placement-performance/` holds the placement study's performance generators |
| `tests/` | 76 test files (unit, property, integration and UI tests) |
| `maps/`, `examples/parts/` | example mission map (Stanford, terrain, obstacles, geofence) and an example CAD parts file |
| `docs/` | reports, references, research notes, the placement study (`docs/placement-study/`), campaign, trade-study, uncertainty, validation and verification results |
| `vendor/` | vendored three.js r160 and its licence |
| `dist/` | committed single-file build |
| `dev/` | `scene-demo.html`, a 3-D view test bench (URL parameters `t`, `pause`, `cam`, `speed`, `forces`, `xray`, `wash`, `trail`, `grid`, `frames`, `model=mock&preset=<id>`) |

## Documentation

**Start here**
- [docs/PROJECT_GUIDE.md](docs/PROJECT_GUIDE.md): the onboarding guide: project, requirements, history, architecture, document map, how-to, glossary
- [CLAUDE.md](CLAUDE.md) and [AGENTS.md](AGENTS.md): operating rules for coding agents

**Reports**
- [docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md) ([PDF](docs/DESIGN_COMPARISON_UPDATED_PHYSICS.pdf)): current comparison of tilt-2p2, quadplane and tailsitter-quad on the audited physics
- [docs/MOTOR_PLACEMENT_STUDY.md](docs/MOTOR_PLACEMENT_STUDY.md) ([PDF](docs/MOTOR_PLACEMENT_STUDY.pdf)): the ten motor placements of tilt-2p2 (performance, structures, manufacturability)
- [docs/TRADE_STUDY.md](docs/TRADE_STUDY.md): seven-preset trade study: method, results, compliance matrix, decision guide
- [docs/DESIGN_COMPARISON_REPORT.md](docs/DESIGN_COMPARISON_REPORT.md): the first, pre-audit comparison (historical)

**Model references**
- [docs/SPEC.md](docs/SPEC.md): conventions, module interfaces, vehicle data model, presets, placements, parameter schema, UI; how to add a preset, placement or parameter (§3.5)
- [docs/PHYSICS.md](docs/PHYSICS.md): physics models, analyses on the plant, result status and scoring, fidelity limits
- [docs/CONTROL.md](docs/CONTROL.md): flight controller, sensors, missions, run classification, airplane-mode surface policy, transitions
- [docs/VALIDATION.md](docs/VALIDATION.md): test suite, closed-loop mission matrix, pass criteria, every remaining failure, how to reproduce
- [docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md): autonomy simulator: raw sensors, mission maps, PX4 SITL, CAD parts, thermal network, flown loads
- [docs/PARAMETER_SET.md](docs/PARAMETER_SET.md): best-estimate parameter set (decision D-G2) and its review
- [docs/PARAMETER_REGISTRY.md](docs/PARAMETER_REGISTRY.md): every uncertain input with provenance, distribution and correlation scope
- [docs/DRAG_BUDGET.md](docs/DRAG_BUDGET.md): item-by-item cruise drag and power budget
- [docs/PHYSICS_AUDIT.md](docs/PHYSICS_AUDIT.md) and [docs/PHYSICS_AUDIT_RESPONSE.md](docs/PHYSICS_AUDIT_RESPONSE.md): the external physics audit (historical) and the finding-by-finding response, with the current status of each finding

**Data and verification**
- [docs/campaign-updated/](docs/campaign-updated/README.md): campaign-3 (current): method on today's code, results, [CHANGES.md](docs/campaign-updated/CHANGES.md) (why every earlier verdict changed) and the tailsitter probe
- [docs/campaign/](docs/campaign/README.md): campaign-2 (historical); its method and pre-registered decision rules still apply to campaign-3
- [docs/placement-study/](docs/placement-study/README.md): the placement study's file map, regeneration order, cache and carry-over; [PLAN.md](docs/placement-study/PLAN.md) is the pre-registration
- [docs/uncertainty/](docs/uncertainty/README.md): paired uncertainty study, method and results
- [docs/trade-study/results.md](docs/trade-study/results.md): generated trade-study output
- [docs/validation/](docs/validation/mission-matrix.md): closed-loop matrices (seed 0 and the four-seed sweep)
- [docs/verification/](docs/verification/convergence.md): convergence, control authority, cruise control (surfaces against differential thrust) and lifting-line checks

**Research notes (historical, 2026-12-21):** [rotor, motor, battery](docs/research/01-rotor-motor-battery.md), [aero, atmosphere, wind](docs/research/02-aero-atmosphere-wind.md), [control and transition](docs/research/03-vtol-control-transition.md), [configuration survey](docs/research/04-configuration-survey.md), [sizing](docs/research/05-sizing-presets.md), [verification and stability](docs/research/06-verification-stability.md)

The project's history (what was built, found and fixed, and when) is in [docs/PROJECT_GUIDE.md §3](docs/PROJECT_GUIDE.md#3-history-what-was-built-studied-found-and-fixed).

## Known limitations

The full lists are in [docs/PHYSICS.md §14](docs/PHYSICS.md#14-fidelity-and-limitations), [docs/CONTROL.md §13](docs/CONTROL.md#13-tests-results-and-limits) and [docs/VALIDATION.md](docs/VALIDATION.md). In short:

- **Propulsion:** no measured data for the exact props: rotor tables use blade-element theory with assumed geometry, checked against published static data to ±15 %. Rotors do not see each other's wakes; the vortex-ring state is a mean curve, and time spent in it, off-table or above tip Mach 0.70 is gated as DOMAIN instead. Slipstream swirl is an optional sensitivity (off by default).
- **Wing:** strip theory with dynamic stall, flap-dependent stall and downwash lag, but no spanwise lift solution in flight (the lifting line is a cross-check only): roll damping and aileron power read about 19 % high at aspect ratio 8. Rotors do not ingest the wing or boom wake.
- **Structure:** rigid airframe and tilt assemblies; no flexibility, vibration, backlash or servo compliance; fatigue only as an opt-in rainflow estimate from flown loads (`loads: true`). The placement study's structures are preliminary sizing, not clearance to fly. Under the flown loads (2.55 N·m peak hinge moment) the reference's 3.43 N·m tilt servo has a margin of −0.19 at a factor of safety of 1.5, counted against its torque at the hinge, 3.09 N·m (margin = allowable ÷ (1.5 × load) − 1); about 4.3 N·m rated is needed ([flown-loads.md](docs/placement-study/results/flown-loads.md)).
- **Controller and sensors:** this project's own INDI-based design, not PX4 or ArduPilot firmware; no sideslip loop and no hover wind estimate; the fixed-wing entry can pull about 2.4 g; the tilt-wing back transition stalls in most cases. Navigation errors are smooth random errors on the true state, not a modelled EKF, with no GNSS dropouts or sensor failures (the opt-in raw sensor suite of [docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md) adds GNSS outages and sensor faults, and can drive PX4 SITL instead of this controller). Motor and servo faults can be injected (`src/sim/faults.js`) but are not detected or handled.
- **Environment, ground, battery:** few turbulence seeds; uniform wind over the airframe; no wing ground effect; flat rigid ground; landing descent fixed at 1 m/s; no battery RC relaxation, ageing or pulse rating.
- **Placement-study additions** (switches, off for the seven presets): segmented boom and tube drag (E1), pod beams and mounts (E2), a shared tilt servo with a cross-shaft (E5), a servo-jam offset (E6) and the optional slipstream swirl (E10). The swirl model had a defect for edgewise lift rotors, fixed before the final runs; in edgewise flow it can still be off by up to about 2× ([swirl-fix.md](docs/placement-study/results/swirl-fix.md)).
- **Design inputs:** mass budgets are estimates, presets are hand-sized rather than optimised, and the best-estimate parameters still need bench or flight measurements.

## License

MIT (as declared in `package.json`). Vendored three.js has its own notice in `vendor/THREE_LICENSE`.
