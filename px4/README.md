# PX4 patches

Patches to PX4-Autopilot used with this simulator's PX4 SITL bridge ([docs/AUTONOMY_SIM.md](../docs/AUTONOMY_SIM.md) §4). Design, results and limitations: [docs/PX4_TILTROTOR.md](../docs/PX4_TILTROTOR.md).

| Patch | PX4 version | Files | What it does |
|---|---|---|---|
| [patches/0001-tiltrotor-sky3-transition.patch](patches/0001-tiltrotor-sky3-transition.patch) | v1.18.0 (`935addf`, tag `v1.18.0`) | `src/modules/vtol_att_control/tiltrotor.cpp`, `tiltrotor.h`, `tiltrotor_params.yaml` | Airspeed-scheduled tiltrotor front transition, after the sky3 simulator's transition controller. Behind a new parameter that defaults to off |

Nothing else in PX4 is changed. With `VT_FT_SCHED_EN = 0` (the default) the patched PX4 flies the stock tiltrotor transition.

## What the patch does

With `VT_FT_SCHED_EN = 1` and a valid airspeed, phase 1 of the tiltrotor front transition:

- schedules the tilt on calibrated airspeed instead of time: at most 0.5 up to `VT_ARSP_BLEND`, then linear to `VT_TILT_TRANS` at `VT_ARSP_TRANS`;
- tilts back when the forward acceleration exceeds `VT_FT_ACC_MAX`, or when the vehicle is pitched down more than 6° against its setpoint; holds the tilt when pitched down more than 3° or sinking faster than 1 m/s;
- holds the pitch setpoint at or above `VT_FT_PITCH_MIN` (also in phase 2);
- starts phase 2 only after a stability gate: schedule complete, pitch error < 5° and pitch rate < 10 °/s for 0.3 s, on top of PX4's own airspeed and time conditions.

Phase 2, fixed-wing flight and the back transition are unchanged. Without a valid airspeed the stock time-based transition is flown.

## Parameters

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `VT_FT_SCHED_EN` | 0 (off) | boolean | enables the airspeed-scheduled front transition |
| `VT_FT_PITCH_MIN` | 2.0 | deg | lower limit of the pitch setpoint in the front transition |
| `VT_FT_ACC_MAX` | 2.5 | m/s² | forward acceleration above which phase 1 tilts back |

The generated sky3 airframe (`src/px4/airframe.js`) sets `VT_FT_SCHED_EN 1` and `VT_FT_PITCH_MIN 2` for tiltrotors only. A stock (unpatched) PX4 logs `Parameter VT_FT_... not found.` for these two lines at boot, ignores them and flies its default transition.

## Apply and rebuild

```bash
cd <PX4-Autopilot>                       # a v1.18.0 checkout, e.g. git checkout v1.18.0 && git submodule update --init --recursive
git apply --check <sky3-evtol-sim>/px4/patches/0001-tiltrotor-sky3-transition.patch
git apply <sky3-evtol-sim>/px4/patches/0001-tiltrotor-sky3-transition.patch
make px4_sitl_default                    # incremental after a full build: about a minute
```

Then fly as usual (the run regenerates the airframe with the new parameters):

```bash
cd <sky3-evtol-sim>
node scripts/px4-sitl.js run tilt-2p2 --map maps/stanford-oval.json --launch --px4 <PX4-Autopilot> --auto --speed 0 --loads --thermal --out <scratch-folder>/run.json
```

To undo: `git apply -R <sky3-evtol-sim>/px4/patches/0001-tiltrotor-sky3-transition.patch` and rebuild. To compare with the stock transition without un-patching, fly with `VT_FT_SCHED_EN 0`. `px4-sitl.js run` regenerates the airframe file on every run, so change the value in `src/px4/airframe.js` (the parameter-off run in [docs/PX4_TILTROTOR.md](../docs/PX4_TILTROTOR.md) was flown that way) or set it over MAVLink (for example from QGroundControl) before the transition.

The patch was made with `git diff` against `935addf`. It compiles without warnings in `px4_sitl_default` and follows PX4's astyle settings. It was tested only in SITL against this simulator; it has not flown on hardware.
