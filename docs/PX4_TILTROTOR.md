# PX4 tiltrotor front transition: airspeed-scheduled, after the sky3 controller

> **Status: current** (2026-12-30). Exploratory work, not pre-registered and not scored. Every number below is a PX4 SITL flight against this simulator's plant; nothing has flown on hardware. The patch is [px4/patches/0001-tiltrotor-sky3-transition.patch](../px4/patches/0001-tiltrotor-sky3-transition.patch) (how to apply it: [px4/README.md](../px4/README.md)).

PX4's tiltrotor front transition dives the tilt-2p2 into a 4.7–5.1 g pull-out ([AUTONOMY_SIM.md](AUTONOMY_SIM.md) §4, "Known limits"). This simulator's own controller flies the same transition level. This document describes a change to PX4's `vtol_att_control` tiltrotor class that carries the simulator's transition ideas over to PX4, and compares SITL flights before and after.

## 1. Why the stock transition dives

Read from the baseline runs: the sim log (`run.json`) and PX4's ULog (`vtol_vehicle_status`, `vehicle_attitude_setpoint`, `tiltrotor_extra_controls`, `actuator_outputs`).

1. **Phase 1 accelerates open loop.** The tilt ramps to `VT_TILT_TRANS` (0.6, i.e. 54°) over `VT_F_TRANS_DUR` (4 s) and then stays there. The collective comes from the multicopter altitude controller, so the forward force is whatever that collective gives at 54°. The vehicle goes from 8 to 17 m/s in about 1.5 s, peaking at 7.4–7.7 m/s².
2. **The multicopter loop loses pitch.** The pitch setpoint is level (`FW_PSP_OFF` = 0 through `FlightTaskTransition`), but pitch drifts to −10° to −13° by the start of phase 2. The tilted front rotors lose thrust to the axial inflow: their thrust levels off near 32 N per rotor while RPM keeps rising. The rear lift rotors, in edgewise flow, gain thrust. PX4's control allocation assumes thrust ∝ u². It also caps the modelled thrust-axis tilt at 45° during a front transition (`ActuatorEffectivenessTiltrotorVTOL::updateSetpoint`), so at 54° it overestimates the front rotors' vertical force and the pitch moment it can make from it.
3. **The wing pushes down, and the loop feeds itself.** At −10° pitch the wing is at negative angle of attack: −7 N of lift at 14 m/s, −17 N at the phase-2 start. The altitude loop raises collective (0.30 → 0.54 → 0.85). That adds forward thrust and acceleration, and the front motors saturate (PWM 2000).
4. **Phase 2 and the switch.** Phase 2 tilts the front rotors flat in 0.5 s while multicopter pitch control stays on. The rear rotors, behind the CG, now carry the collective, and the front rotors cannot answer. Pitch passes −30° at the switch to fixed-wing (wing angle of attack −7° to −10°). PX4 then stops the rear rotors, and the fixed-wing controller pulls out of a −45° to −63° dive.

The simulator's controller avoids each of these steps. Its airspeed target ramps at `accelFront` (2 m/s²), the tilt follows an airspeed schedule χ(V), the fuselage pitch setpoint is slewed to `pitchFront` (0° for the tilt-2p2, i.e. +2° wing incidence), and INDI with RPM-based thrust estimates holds it. On the same vehicle its front transition takes 7.5 s, with no altitude loss and 0° ± 1° of pitch.

## 2. Design: sim ideas mapped onto PX4

Everything is in `src/modules/vtol_att_control/tiltrotor.{cpp,h}` and `tiltrotor_params.yaml`. `vtol_type.*` is unchanged and so is the rest of PX4. The new behaviour is enabled by `VT_FT_SCHED_EN` (default 0, which flies the stock code path). It is used only while the calibrated airspeed is valid.

| Sim controller idea (where) | PX4 implementation (tiltrotor.cpp) | Why it maps |
|---|---|---|
| Tilt schedule χ(V) on measured airspeed (`controller.js` `_frontOut`, `vtol.js` `defaultTiltSchedule`; CONTROL.md §7.2) | `scheduledTiltTarget()`: tilt ≤ min(`VT_TILT_TRANS`, 0.5) up to `VT_ARSP_BLEND`, then linear to `VT_TILT_TRANS` at `VT_ARSP_TRANS`; rate `(VT_TILT_TRANS − VT_TILT_MC) / VT_F_TRANS_DUR` | PX4 already owns the collective tilt in phase 1 (`_tilt_control`). 0.5 is the tilt up to which the allocation models the thrust axis in a front transition, so below the blend speed the multicopter pitch loop works with a correct model |
| Airspeed ramp `accelFront` (2 m/s² on the tilt-2p2) | `VT_FT_ACC_MAX` (2.5 m/s²): above it, the tilt moves back towards `VT_TILT_MC` (forward acceleration from `vehicle_local_position` ax/ay along the heading) | PX4 has no airspeed loop in phase 1. The tilt is the one forward-force actuator the tiltrotor class controls |
| Tilt-trim hold (`tiltTrimHold`, CONTROL.md §10) and the tilt-wing sink hold | pitched down > 6° against the setpoint: tilt moves back; > 3°, or sinking > 1 m/s: schedule not advanced | Tilting back gives the front rotors lift ahead of the CG (nose-up) and less axial inflow |
| Fuselage pitch setpoint `pitchFront`, slewed from the hover attitude | `pitch_body = max(pitch_body, VT_FT_PITCH_MIN)` (2°) in phases 1 and 2 | The multicopter and fixed-wing attitude controllers both track `vehicle_attitude_setpoint` during the transition, so the elevator joins in. The wing has a positive angle of attack at the switch |
| Front-transition stability gate (attitude error, rate; CONTROL.md §7.1) and "P2 at `V ≥ vTrans`, `t ≥ minTime`" | `isFrontTransitionCompletedBase()` adds: schedule at `VT_TILT_TRANS`, pitch error < 5° and pitch rate < 10 °/s (filtered difference of the attitude) for 0.3 s | Phase 2 starts from tracked, steady pitch instead of during a pitch excursion. If the gate never passes, `VT_TRANS_TIMEOUT` and the quad-chute logic apply unchanged |

Not carried over, because it does not map onto PX4's architecture or needs changes outside the tiltrotor class:

- INDI with RPM-based thrust feedback and the WLS allocator, which uses the tilts as a pitch effector (control allocator, rate controllers).
- Lift rotors ramping out over `liftRampDown` into fixed-wing flight. PX4 stops the untiltable motors as soon as it enters `FORWARD_FLIGHT` (`ActuatorEffectivenessTiltrotorVTOL::setFlightPhase`).
- A gate before the tilt starts (CONTROL.md §7.1). PX4's mission starts the transition from whatever attitude the hover leg left. The pitch hold above already keeps the tilt at hover until the start-of-transition pitch transient has settled (seen in runs 3 and 4 below).
- Back-transition logic (deceleration integrator, α ceiling, balloon guard). The back transition is unchanged.

Constants that were not made parameters: 0.5 (modelled tilt), 3°/6° pitch error, 1 m/s sink, and the gate's 5°, 10 °/s and 0.3 s.

## 3. Method

- Vehicle and mission: `tilt-2p2` on `maps/stanford-oval.json`: take-off to 25 m, front transition, waypoints 0–6, loiter, back transition, landing. Realistic sensors, seed 1, 3 m/s wind from 290°, 18 °C. Each flight:
  `node scripts/px4-sitl.js run tilt-2p2 --map maps/stanford-oval.json --launch --px4 <PX4-Autopilot> --auto --speed 0 --loads --thermal --out <scratch-folder>/run.json`
- PX4 v1.18.0 (`935addf`), `px4_sitl_default`. Baseline: the unmodified build, with an airframe that has no `VT_FT_*` lines. Modified: the patched build, `VT_FT_SCHED_EN 1`, `VT_FT_PITCH_MIN 2`, `VT_FT_ACC_MAX` at its 2.5 default. Parameter off: the patched build with `VT_FT_SCHED_EN 0`.
- Flights are not bit-reproducible: with `--auto` the arm time depends on wall-clock MAVLink timing. That is why several runs were flown each way. They were flown one at a time on a shared 4-core machine.
- Metrics come from `run.json` (50 Hz log, flown-loads summary), using PX4's vtol state changes from the ULog for the transition start (state 1) and the switch to fixed-wing (state 4). The extraction scripts were scratch tools and are not committed. Definitions:
  - **Duration:** PX4 transition start to fixed-wing.
  - **P1 min pitch:** minimum pitch in phase 1 at airspeed > 8 m/s. This leaves out the hover-to-transition transient that the mission's hover leg leaves behind.
  - **P1 peak accel:** airspeed rate over 0.5 s.
  - **Phase 2 start:** taken as 0.5 s before the switch (stock and patched `VT_TRANS_P2_DUR` = 0.5 s).
  - **Window metrics** (min pitch, flight-path angle γ at speed > 5 m/s, n_z, altitude loss): from the transition start to 15 s after the switch.
  - **Flown MoS:** the run's governing wing-root margin from `--loads`.
  - **Back transition:** PX4 state 2 to state 3, plus 8 s.

## 4. Results

Front transition, per run (baseline: 3 runs; modified: 5 runs; parameter off: 1 run):

| Run | Duration (s) | P1 peak accel (m/s²) | P1 min pitch (°) | V at P2 (m/s) | Pitch at P2 / at FW switch (°) | Wing α at switch (°) | Min pitch (°) | Min γ (°) | n_z max / min (g) | Alt loss (m) | Governing flown MoS (where) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base 1 | 5.4 | 7.7 | −12.3 | 17.3 | −12.6 / −31.2 | −7.7 | −50.4 | −45.4 | 4.83 / −1.77 | 15.5 | −0.017 (front transition, wing root) |
| base 2 | 5.9 | 7.4 | −9.9 | 17.0 | −10.2 / −32.8 | −9.8 | −63.4 | −58.5 | 5.13 / −2.26 | 20.4 | −0.084 (front transition) |
| base 3 | 5.5 | 7.7 | −12.8 | 17.4 | −13.1 / −30.2 | −7.1 | −45.4 | −40.7 | 4.67 / −1.55 | 13.4 | +0.022 (front transition) |
| mod 1 | 10.2 | 2.7 | −0.1 | 18.2 | +1.7 / −3.2 | −0.9 | −3.9 | −3.7 | 1.34 / 0.47 | 0.0 | +1.365 (back transition) |
| mod 2 | 9.8 | 2.9 | −0.3 | 17.9 | +1.5 / −3.2 | −0.8 | −4.0 | −3.5 | 1.43 / 0.49 | 0.8 | +1.328 (back transition) |
| mod 3 | 9.6 | 2.9 | −0.9 | 18.1 | +1.9 / −3.3 | −0.9 | −10.1 ¹ | −3.2 | 1.26 / 0.47 | 0.0 | +1.335 (touchdown) |
| mod 4 | 9.5 | 2.9 | −1.2 | 18.1 | +1.7 / −3.2 | −0.9 | −9.9 ¹ | −3.4 | 1.27 / 0.46 | 0.0 | +1.345 (back transition) |
| mod 5 ² | 10.0 | 2.7 | −0.1 | 18.2 | +1.8 / −2.9 | −0.9 | −3.8 | −3.5 | 1.34 / 0.48 | 0.0 | +1.142 (touchdown) |
| off 1 ³ | 5.4 | 7.9 | −15.0 | 17.4 | −15.4 / −29.9 | −6.4 | −38.8 | −34.4 | 4.41 / −1.08 | 10.8 | +0.089 (front transition) |

¹ The pitch transient at the transition start (−10° at 0.3 s, inherited from the hover leg, with the tilt still at hover). The pitch hold kept the tilt at zero until it had settled.
² Final build, after a refactor that leaves the behaviour unchanged (one condition split in two lines; the phase-2 pitch floor also requires a valid airspeed).
³ Patched build with `VT_FT_SCHED_EN 0`: the stock behaviour, a dive and pull-out of the same kind as the baseline.

Summary (ranges over runs):

| Metric | Baseline (3 runs) | Modified (5 runs) |
|---|---|---|
| front-transition duration | 5.4–5.9 s | 9.5–10.2 s |
| phase-1 peak acceleration | 7.4–7.7 m/s² | 2.7–2.9 m/s² |
| phase-1 min pitch (V > 8 m/s) | −9.9° to −12.8° | −0.1° to −1.2° |
| pitch at the fixed-wing switch | −30° to −33° | −2.9° to −3.3° |
| min pitch around the transition | −45° to −63° | −3.8° to −4.0° (−10° start transient in 2 runs) |
| min flight-path angle | −41° to −59° | −3.2° to −3.7° |
| peak load factor | 4.67–5.13 g | 1.26–1.43 g |
| min load factor | −1.55 to −2.26 g | +0.46 to +0.49 g |
| altitude loss | 13–20 m | 0–0.8 m |
| governing wing-root flown MoS | −0.08 to +0.02 (front transition) | +1.14 to +1.37 (back transition or touchdown; the front transition no longer governs) |
| mission completed, landed, disarmed | 3/3 | 5/5 |

The rest of the mission is unchanged in kind for both:

| | Baseline (3) | Modified (5) | Off (1) |
|---|---|---|---|
| back transition (PX4 state 2 → 3) | 6.0 s each (`VT_B_TRANS_DUR` timeout) | 6.0 s each | 6.0 s |
| back-transition pitch max / min | +24.9…+25.0° / −16.7…−17.5° | +25.0…+26.2° / −15.7…−18.5° | +24.5° / −17.7° |
| back-transition n_z max / min | 1.98–2.06 / −0.36…−0.42 g | 2.00–2.03 / −0.32…−0.48 g | 1.95 / −0.45 g |
| back-transition altitude dip / gain | −4.5…−4.6 / +5.7 m | −4.3…−5.0 / +5.6…+5.8 m | −4.5 / +5.8 m |
| touchdown vertical speed | 0.67–0.77 m/s | 0.69–0.82 m/s | 0.57 m/s |
| energy for the mission | 44.4–44.7 Wh | 43.4–44.9 Wh | 43.6 Wh |

Every run exited 0, with no actuator timeouts, no fence breaches and no quad-chute; no PX4 log that was kept (all but baseline 1) has an error line. All waypoints were reached.

### Design iterations (single runs, earlier code)

- **v1:** airspeed schedule, pitch floor, a hold (no move-back) and a pitch-error gate. P1 min pitch −3.8°, n_z 1.60 / 0.23 g, altitude loss 0.6 m. The tilt hold alone did not stop the acceleration (peak 5.0 m/s²), so phase 2 started at 21.3 m/s. The gate passed while pitch was swinging through the 5° band, and phase 2 then pushed over to 0.23 g.
- **v2:** added the tilt move-back on acceleration and on large pitch error, and the pitch-rate condition of the gate. P1 min pitch −2.0°, 3.2 m/s², phase 2 at 18.0 m/s, n_z 1.34 / 0.48 g, no altitude loss. Making `VT_FT_ACC_MAX` a parameter gives the final version.

## 5. Limitations

- SITL against this simulator only. The plant's rotor model (thrust loss in axial inflow, edgewise gain) drives both the problem and the fix. A different airframe, or the real aircraft, may need other `VT_FT_ACC_MAX` and `VT_FT_PITCH_MIN` values or gate thresholds. Hardware validation is needed before relying on it.
- One vehicle (tilt-2p2), one map and mission, one wind case (3 m/s), one sensor seed: 5 runs against 3. Head-wind and tail-wind transitions, gusts, other tiltrotor presets (osprey, tilt-quad, tilt-tri) and airspeed-sensor faults were not flown.
- The transition takes about twice as long (9.5–10.2 s instead of 5.4–5.9 s) and twice the distance (67–74 m from the transition start to the fixed-wing switch, instead of 26–35 m). Mission planning near obstacles or the fence must allow for it.
- It needs a valid airspeed. Without one the stock time-based transition runs, with its dive.
- Phase 2 is unchanged and still 0.5 s with multicopter pitch control on. The small push-over at the switch (n_z ≈ 0.47 g, pitch about −3°) comes from there and from the rear rotors stopping.
- The back transition is unchanged. With the front-transition peak gone, the back transition governs the flown loads: idle rotors during the 1 s tilt-back, −16° pitch and −0.3…−0.5 g, then a 2.0 g pull-up, then up to +26° pitch at the hand-over to hover. Applying the same ideas there is the obvious next step.
- The pitch rate in the gate is a filtered difference of the attitude estimate, because the tiltrotor class has no angular-velocity subscription.
- A stock PX4 given the generated airframe logs two `Parameter VT_FT_... not found.` errors at boot and flies its default transition.

## 6. Files

- `px4/patches/0001-tiltrotor-sky3-transition.patch`: `git diff` of PX4 v1.18.0 (`tiltrotor.cpp`, `tiltrotor.h`, `tiltrotor_params.yaml`). The comment block in `tiltrotor.cpp` credits this simulator's controller and summarises the design.
- `px4/README.md`: what the patch does, its parameters, and how to apply it and rebuild.
- `src/px4/airframe.js`: tiltrotor airframes set `VT_FT_SCHED_EN 1` and `VT_FT_PITCH_MIN 2`.
- `tests/px4-bridge.test.js`: checks those lines for the tilt-2p2, their absence for the quadplane and the tailsitter, and the 16-character PX4 name limit.
