# Autonomy simulator: sensors, PX4 SITL, mission maps, CAD parts, thermal and flown loads

> **Status: current** (as of 2026-12-26, code `dd84fb1`). Covers the opt-in autonomy features: raw sensors (`src/sensors/`), mission maps (`src/sim/missionMap.js`), external controllers and PX4 SITL (`src/px4/`), CAD parts (`src/vehicle/parts.js`), the thermal network (`src/physics/thermal.js`) and flown loads (`src/analysis/flownLoads.js`). All are off by default, so no preset or stored result moves.

The 6-DOF plant can be used as a simulator for autonomy code. Every feature in this guide is opt-in, and with none of them enabled the simulator behaves exactly as before.

| Feature | What it gives you | Entry points |
|---|---|---|
| Sensor suite | IMU, barometer, magnetometer (WMM field), GNSS, airspeed and rangefinder, each with its own rate, latency, mounting position, calibration errors, drift, noise and scripted faults | `sensorSuite` option, `src/sensors/` |
| PX4 SITL | lockstep MAVLink HIL bridge: PX4 flies the sky3 plant. Generated airframe file, mission and geofence upload | `scripts/px4-sitl.js`, `src/px4/` |
| Mission maps | geodetic home, terrain, obstacles, geofence, wind, GNSS outages and a mission. Flown by the built-in controller or by PX4 | `missionMap` option, `maps/`, `src/sim/missionMap.js` |
| External control | in-process autonomy code gets the raw sensor packet every control tick and returns actuator commands | `control: 'external'`, `externalController` |
| CAD parts / CG calculator | Fusion 360 → drone-com (a separate repository) → sim (mass, CG, inertia, tilt assemblies, sensor mounts) and back | `params.parts`, `scripts/parts.js`, `src/vehicle/parts.js` |
| Thermal | winding, stator, ESC, battery core and surface, and bay air temperatures, driven by the plant's losses and the local airflow | `thermal` option, `scripts/thermal-study.js`, `src/physics/thermal.js` |
| Flown loads | boom and wing root bending, torsion and shear, gear load factor and gyroscopic moments from the flown time history. Margins against the structures sizing, rainflow fatigue | `loads` option, `scripts/flown-loads.js`, `src/analysis/flownLoads.js` |

Frames follow the rest of the code: world NED, body FRD, quaternion `[w, x, y, z]` body→world.

## 1. Sensor suite

```js
import { Simulator } from './src/sim/simulator.js';
const sim = new Simulator(model, { sensorSuite: { profile: 'realistic', seed: 3 } });
// after each control tick: sim.lastSuite = { t, imu, baro, mag, gnss, airspeed, range }, null for sensors that did not update
```

Profiles:

- `ideal`: no errors and no latency; rates are kept.
- `realistic`: typical hobby and prosumer autopilot hardware. This is the default.
- `degraded`: errors scaled up, 8 satellites.

The sensors:

| Sensor | Rate | Model |
|---|---|---|
| IMU (accel + gyro) | 250 Hz | Noise density 100 µg/√Hz and 0.003 °/s/√Hz. Turn-on bias, Gauss–Markov bias instability, random walk, scale and misalignment. Motor vibration scales with rotor speed squared. Lever arm about the true (pose-dependent) CG. Range and quantisation limits |
| Barometer | 50 Hz | ISA pressure at the true altitude. Noise 1.2 Pa, drift 8 Pa (τ 300 s), static-port error ∝ q, rotor-wash error, quantisation |
| Magnetometer | 100 Hz | World Magnetic Model field at the map's home (generated from PX4's WMM tables). Hard and soft iron. Motor and battery currents add a 1/d³ field from their actual positions |
| GNSS | 10 Hz, 110 ms latency | Correlated horizontal and vertical position error with white noise, velocity noise, antenna lever arm. Outages, jamming, cold start. Reports satellites, eph and epv |
| Airspeed | with the IMU | Δp = ½ρV²·scale + offset + noise |
| Rangefinder | 20 Hz, 0.1–30 m | Ray-marched against the map terrain. Enable with `rangefinder: true` |

Sensor positions default to the avionics component: the IMU in the bay, the magnetometer 12 cm and the GNSS antenna 15 cm above it, and the rangefinder below it. A CAD part with role `imu`, `mag`, `gnss` or `rangefinder` overrides that sensor's position (section 5).

Faults use `{ sensor, kind, t0, t1, field?, value? }` with these kinds: `off`, `stuck`, `bias`, `drift`, `scale`, `noise`, `jamming`. For example:

```js
sensorSuite: {
  profile: 'realistic',
  faults: [{ sensor: 'gnss', kind: 'off', t0: 120, t1: 150 }, { sensor: 'imu', field: 'gyro', kind: 'bias', value: [0, 0.02, 0], t0: 60 }],
}
```

Every sensor has its own seeded RNG stream, so runs are reproducible and changing one sensor's configuration does not change the noise of the others. Tests: `tests/sensors-suite.test.js`.

## 2. Mission maps

A map is one JSON file (`maps/stanford-oval.json` is the example). It contains:

- `home`: `{ lat, lon, alt }`, the local NED origin.
- `environment`: `{ tempC, wind: { speed, dirDeg, turbulence } }`.
- `terrain`: `flat`, `hills` (Gaussian bumps) or `grid` (bilinear heights), relative to the home ground.
- `obstacles`: cylinders `{ n, e, radius, height }` and boxes `{ n, e, size, yawDeg }`.
- `fence`: `{ polygon: [[n, e], …], maxAltM, action }`.
- `gnssOutages`: `[{ t0, t1 }]`.
- `cruiseSpeed` and `takeoffAlt`.
- `items`: `takeoff`, `waypoint`, `loiter`, `land` and `rtl`, in local metres.

The map supplies the mission, the environment and the sensor home. While flying, the simulator checks terrain clearance, obstacle collisions and geofence breaches. Collisions and terrain impacts end the run as crashes; fence breaches are reported as `geofence-breach` events. The summary's `map` block holds the minimum terrain and obstacle clearances, breach counts and the maximum height above ground.

```bash
node scripts/run-mission.js tilt-2p2 --map maps/stanford-oval.json
```

```bash
node scripts/px4-sitl.js plan --map maps/stanford-oval.json --out stanford.plan
```

The first command flies the map with the built-in controller. The second writes the map as a QGroundControl plan: mission, fence and home.

For the built-in controller, fixed-wing climbs are split into sub-legs of 8 m or less, and landings approach at takeoff altitude before the back-transition. For PX4 the map exports to MAVLink mission items (`VTOL_TAKEOFF`, `WAYPOINT`, `LOITER_TIME`, `VTOL_LAND`, `RTL`), a fence and the `GF_*` parameters. Tests: `tests/mission-map.test.js`.

## 3. In-process autonomy code

```js
const sim = new Simulator(model, {
  control: 'external', missionMap: map, sensorSuite: 'realistic',
  externalController(sensors, sim, dt) {              // every control tick (250 Hz)
    // sensors = { t, imu, baro, mag, gnss, airspeed, range }   (your estimator + controller here)
    return { rotorOmegaCmd: [/* rad/s per rotor */], servoCmd: [/* deg per servo */] };   // or { cmd, mode }
  },
});
sim.start();
while (!sim.finished && !sim.crashed && sim.state.t < 600) sim.step(0.5);
console.log(sim.summary());
```

Rotor and servo order are `model.rotors` and `model.servos`. Under external control, everything except the built-in controller still runs: faults, wind, the run monitor, phase tracking, the log, crash and map checks, thermal and loads. The flight mode used for bookkeeping is the one you declare (`{ cmd, mode }` or `sim.setExternalMode`), or else it is inferred from the flight state. For code that runs outside the process, such as PX4, use `sim.beginControlTick()` and `sim.endControlTick(cmd)`. The bridge in section 4 does this.

## 4. PX4 SITL

Tested with PX4 v1.18 (`px4_sitl_default`, no Gazebo needed).

1. Build PX4 SITL once: `git clone --recursive https://github.com/PX4/PX4-Autopilot && cd PX4-Autopilot && make px4_sitl_default`. This follows PX4's own setup; its Python requirements are listed in `Tools/setup/requirements.txt`.
2. Generate the airframe. This writes `22100_sky3_<preset>` into `build/px4_sitl_default/etc/init.d-posix/airframes/`:
   ```bash
   node scripts/px4-sitl.js airframe tilt-2p2 --px4 <PX4-Autopilot> --map maps/stanford-oval.json
   ```
   The file holds the control-allocation geometry from the model: rotor positions and axes, moment coefficients and tilt servos. It also has the surface torques from a cruise evaluation, the hover throttle, transition and fixed-wing airspeeds, and the EKF2 IMU and GNSS offsets.
3. Fly. `--launch` starts PX4 against the bridge. `--auto` uploads the map's mission and fence over MAVLink, arms the vehicle and starts the mission:
   ```bash
   node scripts/px4-sitl.js run tilt-2p2 --map maps/stanford-oval.json --launch --px4 <PX4-Autopilot> --auto --speed 0 --out run.json
   ```
   Add `--thermal` and/or `--loads` to run those monitors while PX4 flies. `--parts file.json` flies a CAD-modified vehicle.
   Without `--auto`, connect QGroundControl on UDP 14550, or MAVSDK, MAVROS or the ROS 2 uXRCE-DDS bridge on PX4's onboard link (UDP 14540), and fly with your own autonomy stack.

The bridge (`src/px4/bridge.js`) is a TCP server on port 4560 that PX4's `simulator_mavlink` connects to. It runs in lockstep: every HIL_SENSOR advances PX4's clock, and the plant waits for the matching HIL_ACTUATOR_CONTROLS. It sends HIL_SENSOR (from the sensor suite, in PX4 units), HIL_GPS, DISTANCE_SENSOR and HIL_STATE_QUATERNION ground truth. `--speed 1` runs in real time; `--speed 0` runs as fast as both sides allow.

Verified run (tilt-2p2, Stanford map): take-off, front transition, waypoints 0–6, loiter, back-transition and landing, ending with "Mission finished, landed". That was 359 s of flight in 68 s of wall time (5.3× real time), with no actuator timeouts, no fence breaches and 81 m minimum obstacle clearance.

Known limits of the PX4 integration:

- **Front-transition pull-out on the tilt-2p2.** The flown-loads monitor caught this on its first PX4 run. PX4's front transition flies phase 1 nose-down (about −12° of pitch against a level setpoint), so the wing has negative angle of attack when PX4 switches to fixed-wing. After the switch the vehicle dives (−47°) and the fixed-wing controller pulls out at about 4.9 g, just above the 4.63 g design load factor (wing-root flown MoS −0.01).
  - Raising `VT_ARSP_TRANS` to 1.3 × V_stall reduced this from 5.0 g and −64°. This is now in the generated airframe.
  - Lengthening phase 2 (`VT_TRANS_P2_DUR` 3 s) made it worse and crashed. During phase 2 PX4 keeps multicopter pitch control running, so only the lift rotors behind the CG carry the collective.
  - A proper fix is transition tuning of the tilt schedule and pitch gains, which is the work this setup is for.
- **Tailsitters** use PX4's tailsitter frame mapping, which is experimental here.
- **tilt-tri:** its yaw-tilt servo (hover = cruise angle) does not map well onto PX4's tilt allocation.

Tests: `tests/px4-bridge.test.js`. These cover the MAVLink encoder and parser against reference bytes, the airframe generator, actuator mapping and a lockstep exchange with a fake PX4.

## 5. CAD parts and the CG calculator

```
Fusion 360 ──ExportDroneCOM.py──▶ drone-com JSON ◀──▶ drone-com app (drag parts, optimise the CG)
                                      │  ▲
                      scripts/parts.js │  │ scripts/parts.js export
                                      ▼  │
                       params.parts ──▶ buildVehicle ──▶ mass, CG, inertia, tilt assemblies, sensor mounts, thermal parts
```

```bash
node scripts/parts.js export tilt-2p2 --out tilt-2p2.drone-com.json
node scripts/parts.js report tilt-2p2 examples/parts/tilt-2p2-autonomy-kit.drone-com.json
node scripts/parts.js params tilt-2p2 my-parts.json --out my-vehicle.json
node scripts/run-mission.js tilt-2p2 --parts my-parts.json --map maps/stanford-oval.json
```

- `export` writes the vehicle's mass items to open in drone-com.
- `report` shows what a parts file changes: mass, CG (mm and % MAC), inertia, static margin, T/W, hover thrust per rotor, tilt assemblies and sensor mounts.
- `params` writes a full vehicle file with the parts embedded.
- `run-mission.js --parts` flies it.

Units and frames: drone-com uses millimetres and grams, with x forward, y left and z up. The sim uses metres and kilograms, body FRD, about the datum (front wing-root quarter chord). The document's `sky3.origin` is the datum's position in drone-com coordinates.

Inertia comes from the part's CAD tensor (`inertia`, g·mm², about its own centroid) when present, else from its shape, size and rotation. A round trip of a built vehicle (sim → drone-com → sim with `replaceGroups: ['*']`) reproduces its mass, CG, inertia and tilt assemblies to within 1e-5 (see `tests/parts.test.js`).

Optional per-part fields, all kept by drone-com when it saves:

| Field | Use in the sim |
|---|---|
| `role` | `battery`, `motor`, `esc`, `imu`, `gnss`, `mag`, `rangefinder`, `payload`, `avionics`, `structure`, …; guessed from the name when missing. Sensor roles set the sensor mount; `battery`, `motor` and `esc` feed the thermal model |
| `group` | sim mass group (default from the role) |
| `tiltServo` | name of the sim tilt servo the part moves with (it joins that servo's moving assembly) |
| `rotor` | name of the sim rotor a motor or ESC belongs to (thermal) |
| `area` | exposed surface, mm² (thermal) |
| `material`, `mesh` | kept for reference |

Document-level `sky3.replaceGroups` names the generated mass groups the file replaces: for example `["battery", "payload", "avionics"]`, or `["*"]` when the CAD model is complete, which also drops the wiring and miscellaneous allowance. In the 3-D view each CAD part is drawn as its bounding box, and a CAD battery replaces the generated pack.

The Fusion script (`fusion/ExportDroneCOM/ExportDroneCOM.py` in drone-com) now also exports each part's central inertia tensor. It rebuilds the tensor from Fusion's principal moments and axes, which sidesteps Fusion's undocumented sign convention for products of inertia, and cross-checks it against the XYZ moments. It also exports surface area and material. This part of the script was tested against a mock of the Fusion API, not inside Fusion.

## 6. Thermal

```bash
node scripts/thermal-study.js tilt-2p2 --sweep 25,35,45 --hover 300
```

```bash
node scripts/thermal-study.js tilt-2p2 --map maps/stanford-oval.json --trace 30 --csv temps.csv
```

```js
runMission(model, { thermal: true })
```

The JS option takes `true` or overrides of `THERMAL_DEFAULTS`. The result is in `summary.thermal` and in `log[i].thermal`.

The network nodes:

- Per rotor: winding, stator and ESC.
- Battery: core and surface.
- Fuselage bay air.

The heat comes from the plant's own loss terms: copper loss with its temperature coefficient, no-load (iron and bearing) loss, the ESC bridge loss, the pack's I²R and avionics power.

Cooling is forced convection, using Hilpert's correlation for cylinders and flat-plate correlations, combined with natural convection. The local airflow at each node is:

- **Motors:** free stream, the rotor's induced velocity, and bell self-ventilation proportional to ΩD.
- **ESCs:** in the slipstream, or in the bay.
- **Battery:** bay air with ram plus rotor-wash ventilation through an inlet, plus conduction through the fuselage shell.

Motors and ESCs also radiate. The pack core temperature replaces the plant's lumped pack temperature (`couplePack`), so pack resistance and capacity follow the cooling. Events `thermal-warning` and `thermal-limit` fire once per node; the defaults are:

| Node | Warn / limit |
|---|---|
| Winding | 120 / 150 °C |
| Stator and magnets | 80 / 100 °C |
| ESC | 90 / 105 °C |
| Battery | 55 / 60 °C |
| Bay | 60 / 70 °C |

Example results:

| Case | Peak temperatures |
|---|---|
| tilt-2p2, 4 min hover at 35 °C | windings ≈ 71 °C, ESCs ≈ 85 °C (slipstream), pack core ≈ 44 °C, bay ≈ 51 °C |
| Same hover with ESCs inside the bay (`--esc bay`) | ESCs pass 105 °C after about 3 min |
| Delivery mission at 25 °C | below 56 °C everywhere |

The model has about 3 % runtime overhead. Its coefficients are engineering estimates. Before trusting absolute temperatures, calibrate the winding–stator conductance `motor.gws`, `motor.areaFactor`, `motor.kRot` and the ESC area against a bench run of your own motor and ESC: the steady winding rise at a known current and airflow. CAD parts supply masses and areas. Tests: `tests/thermal.test.js`, including adiabatic energy balance, convection magnitudes, airflow trends, CAD overrides and simulator coupling.

## 7. Flown loads and stress

```bash
node scripts/flown-loads.js tilt-2p2 delivery
```

```bash
node scripts/flown-loads.js tilt-2p2 --map maps/stanford-oval.json --wind 8 --gust 5 --csv moments.csv
```

```js
import './src/analysis/flownLoads.js';
runMission(model, { loads: true })
```

The import registers the option; the module stays out of the browser bundle. The result is in `summary.loads`.

At every control tick, the monitor takes a free body of each structural member from `src/analysis/structures.js` outboard of its root. Members are the boom, pod-beam and tail-boom pieces, plus the right main-wing half. The free body includes:

- the rotor aerodynamic force and hub moment at the current hub;
- the motor reaction torque and the rotor's gyroscopic reaction;
- the inertia and weight of every mass point at its specific force (f + α×r + ω×(ω×r)); rotor masses of tilting rotors turn with the rotor;
- the wing strip forces;
- the per-leg gear contact forces.

From these it reports bending, torsion and shear at the root.

Margins: because bending stress is linear in the moment, each section's allowable moment is M_LC·(1 + MoS_LC) from the E11 limit cases. The flown margin is M_allow / M_peak − 1. Fatigue is screened with ASTM E1049 rainflow counting, damage-equivalent loads at Wöhler exponents 10 (CFRP) and 4, and Basquin/Goodman Miner damage per flight. The summary also gives the airborne load factor against LC2, the landing factor against LC3 and the peak gyroscopic moment.

The free body matches thrust × arm − weight × arm in hover to within 1 %, and balances the gear legs and weights at rest (`tests/flown-loads.test.js`). It costs about 1 s of setup and about 10 % runtime.

This is preliminary: simulator loads against screening allowables, not structural substantiation (audit F27). It is for finding governing manoeuvres and comparing designs, missions and autopilot tunings. Section 4 shows an example of it doing exactly that.
