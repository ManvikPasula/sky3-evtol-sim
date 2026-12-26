# Cruise control policy: surfaces first, differential thrust only where it is the better or only effector

> **Status: current** (as of 2026-12-25, code `4fc7756`). Verification page for the airplane-mode effector policy on the **seven presets**, flown closed-loop. The tables were generated on 2026-12-23 on the audited physics (provenance below). The freshness check (`checkStale` in `scripts/validate.js`) now calls them stale, because the motor-placement study changed 9 of the files this script imports (`aero.js`, `model.js`, `motor.js`, `rotor.js`, `faults.js`, `simulator.js`, `builder.js`, `presets.js` and the new `placements.js`). Those changes are off or neutral for the presets. A re-run on `4fc7756` (2026-12-26, written to a scratch folder) of the cruise and motor-out windows of all seven presets matched all 1,047 compared values; the turn, climb, crosswind and `'on'` rows were not re-run. Regenerate the page (command below) after any control or physics change.
>
> How the policy works, in plain terms: [CONTROL.md §5.1](../CONTROL.md#51-airplane-mode-surfaces-first-controlfwdiffthrust). The motor-placement variants of tilt-2p2 are not in these tables: they all keep the tilt-2p2 surfaces and this policy ([MOTOR_PLACEMENT_STUDY.md §1.4](../MOTOR_PLACEMENT_STUDY.md#14-control-surfaces-on-every-variant)), and `node scripts/fw-control-check.js tilt-2p2@<id>` flies one. Words used below: **stage 1 / stage 2** = the surfaces-first solve and the differential-thrust back-up; **R** = the airplane-mode moment requirement (inertia × a minimum angular acceleration); **β** = sideslip angle.

This page measures, in closed-loop 6-DOF flight, how the airplane-mode (wing-borne) controller of every preset makes
its roll, pitch and yaw moments: from the control surfaces, or from differential thrust of a mirror pair of rotors.
Everything between the GENERATED markers is written by `scripts/fw-control-check.js --out docs/verification`; the text
outside them is hand-written and is kept by the script.

```
node scripts/fw-control-check.js all --workers 2 --compare on --out docs/verification   # ≈ 3–6 min on 2 workers
node scripts/fw-control-check.js main --scenarios cruise,turn                             # quick look, console only
```

## Policy under test (`control.fwDiffThrust`, default `'auto'` on every preset)

- **Stage 1.** Control surfaces plus a symmetric collective: a mirror pair (found from the geometry) always gets the
  same thrust change on both rotors, following the TECS thrust command; the surfaces make the moments.
- **Stage 2, structural.** An axis is given to differential thrust when the surfaces' attainable pure moment at the
  current dynamic pressure (from the model's own surface forces) is below 1.0–1.5 × the airplane-mode requirement
  R = I·α_floor (3.14 / 3.14 / 0.87 rad/s²). This is a physics test, never a preset id: it selects yaw on the
  rudderless tailsitter and tilt-wing.
- **Stage 2, residual.** Stage 2 also engages when stage 1 leaves more than 5 % (full at 15 %) of R unmet, e.g. a
  saturated rudder after a motor failure.
- Stage 2 is one solve that never leaves a larger weighted error than surfaces alone; differential thrust is released
  with τ = 0.5 s. `'off'` is PX4's `VT_FW_DIFTHR_EN = 0`; `'on'` is the former single weighted allocation that used
  differential thrust on every axis (flown here as the comparison).
- Cruise trim (`src/analysis/trim.js` `fwTrim`), the authority margins ([control-authority.md](control-authority.md), cruise rows)
  and the cruise motor-out trim use the same policy.

## Scenarios

Every preset, heading 0: take-off to 40 m, front transition, airplane mode at the preset cruise speed, realistic
sensors without the pitot scale error (the trade study's mission sensors), seed 0.

| Window | What is flown |
|---|---|
| cruise | calm steady cruise: 15 s settle after the airplane-mode entry, then a 20 s window |
| turn | 30° bank coordinated turn (manual roll stick = 30° bank): 6 s roll-in, 15 s window |
| climb | +10 m altitude step (TECS), 15 s window from the step |
| xwind | 6.5 m/s crosswind from 90° with Dryden turbulence, 30 s window after a 15 s settle |
| motorout | calm cruise, the right rotor of the first running cruise mirror pair fails 15 s after airplane-mode entry; 20 s window (or until the controller leaves airplane mode), then 25 s more. Only designs whose cruise thrust comes from a mirror pair |

The moment split is the PLANT's: surfaces = M(δ) − M(δ = 0) at the same state, wakes and wind; differential = the
moment of each mirror pair's deviation from its mean thrust and mean motor torque. See the header of
`scripts/fw-control-check.js`.

## Results

<!-- BEGIN GENERATED (scripts/fw-control-check.js) -->
Generated 2026-12-23 by `node scripts/fw-control-check.js all --workers 2 --compare on --out docs/verification` (247 s wall; sensors realistic, seed 0).

Provenance: git 19ed725a21bd + uncommitted changes in 14 of its files, code hash 3bb6be4fea79b225 (import closure of scripts/fw-control-check.js, 32 files), node v22.23.5; command `node scripts/fw-control-check.js all --workers 2 --compare on --out docs/verification`.

Policy flown: **preset default (control.fwDiffThrust, 'auto' on every preset)**; comparison: **'on'**. Surface share = Σ|M_surf| / (Σ|M_surf| + Σ|M_diff|) over the window, from the PLANT's actuator wrench (see the script header). |M_diff|/R = mean differential-thrust moment over the airplane-mode requirement R = I·α_floor. Stage 2 = mean engagement of the differential-thrust stage reported by the controller (0 = surfaces only, 1 = fully engaged). Pair |ΔT| = mean / max thrust difference within each running mirror pair (N).

### Effector split per scenario

| Preset | Window | Surface share R / P / Y (%) | \|M_diff\|/R R / P / Y | Stage 2 R / P / Y | Pair \|ΔT\| mean / max (N) | P (W) | V (m/s) | β rms (°) | Max \|δ\| (°) | End mode / events |
|---|---|---|---|---|---|---:|---:|---:|---|---|
| tilt-2p2 | cruise | 99 / 100 / 99 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 | 219.1 | 17.1 | 0.10 | 0.7 (elev; limit 25) | fw |
| tilt-2p2 | turn | 100 / 100 / 100 | 0.003 / 0.000 / 0.001 | 0.00 / 0.00 / 0.00 | 0.00 / 0.01 | 243.5 | 16.9 | 0.16 | 2.8 (elev; limit 25) | fw |
| tilt-2p2 | climb | 99 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 | 295.2 | 17.0 | 0.56 | 2.6 (elev; limit 25) | fw |
| tilt-2p2 | xwind | 100 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 | 219.4 | 17.2 | 1.07 | 4.6 (rudd; limit 25) | fw |
| tilt-2p2 | motorout | 91 / 100 / 24 | 0.164 / 0.000 / 2.451 | 0.00 / 0.00 / 0.00 | 10.30 / 11.56 | 276.1 | 17.0 | 8.69 | 8.5 (rudd; limit 25) | fw; after +25 s: fw |
| osprey | cruise | 94 / 100 / 91 | 0.001 / 0.000 / 0.004 | 0.00 / 0.00 / 0.00 | 0.01 / 0.04 | 294.7 | 17.1 | 0.12 | 2.4 (elev; limit 25) | fw |
| osprey | turn | 99 / 100 / 94 | 0.002 / 0.000 / 0.011 | 0.00 / 0.00 / 0.00 | 0.02 / 0.09 | 315.1 | 16.8 | 0.24 | 5.3 (elev; limit 25) | fw |
| osprey | climb | 95 / 100 / 97 | 0.001 / 0.000 / 0.004 | 0.00 / 0.00 / 0.00 | 0.01 / 0.04 | 360.8 | 17.1 | 0.87 | 5.4 (elev; limit 25) | fw |
| osprey | xwind | 98 / 100 / 96 | 0.001 / 0.000 / 0.007 | 0.00 / 0.00 / 0.00 | 0.01 / 0.08 | 317.4 | 17.1 | 1.49 | 8.2 (rudd; limit 25) | fw |
| osprey | motorout | 86 / 100 / 19 | 0.117 / 0.000 / 5.236 | 0.12 / 0.08 / 0.88 | 11.33 / 34.41 | 295.5 | 16.5 | 33.17 | 30.0 (flap-L; limit 30) | hover; fw-abort@55.0:rate, mode@55.0; after +25 s: hover crashed (ground impact at 17.0 m/s in mode hover) [crash@62.2:ground impact at 17.0 m/s in mode hover] |
| quadplane | cruise | 100 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | no pair | 220.4 | 17.1 | 0.11 | 1.8 (ruddvator-L; limit 25) | fw |
| quadplane | turn | 99 / 100 / 100 | 0.004 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | no pair | 252.1 | 16.9 | 0.23 | 1.4 (ruddvator-R; limit 25) | fw |
| quadplane | climb | 100 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | no pair | 319.9 | 17.0 | 0.76 | 3.2 (ruddvator-L; limit 25) | fw |
| quadplane | xwind | 100 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | no pair | 221.2 | 17.1 | 0.86 | 4.7 (ruddvator-L; limit 25) | fw |
| quadplane | note | motorout: no running mirror pair in cruise (single centre-line cruise rotor): not applicable | | | | | | | | |
| tilt-tri | cruise | 99 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 | 267.4 | 17.1 | 0.15 | 1.0 (ruddvator-L; limit 25) | fw |
| tilt-tri | turn | 100 / 100 / 100 | 0.001 / 0.000 / 0.001 | 0.00 / 0.00 / 0.00 | 0.00 / 0.02 | 291.4 | 16.8 | 0.19 | 4.6 (ruddvator-L; limit 25) | fw |
| tilt-tri | climb | 100 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.01 | 341.8 | 17.1 | 0.72 | 3.3 (ruddvator-L; limit 25) | fw |
| tilt-tri | xwind | 100 / 100 / 100 | 0.000 / 0.000 / 0.001 | 0.00 / 0.00 / 0.00 | 0.01 / 0.02 | 271.5 | 17.3 | 1.12 | 5.1 (ruddvator-L; limit 25) | fw |
| tilt-tri | motorout | 93 / 100 / 40 | 0.267 / 0.000 / 3.663 | 0.00 / 0.00 / 0.00 | 13.69 / 16.57 | 348.9 | 17.0 | 13.81 | 10.7 (ruddvator-L; limit 25) | fw; after +25 s: fw |
| tailsitter-quad | cruise | 68 / 100 / 9 | 0.005 / 0.000 / 0.017 | 0.00 / 0.00 / 1.00 | 0.03 / 0.12 | 230.4 | 18.1 | 0.06 | 3.5 (elev-R; limit 25) | fw |
| tailsitter-quad | turn | 98 / 100 / 50 | 0.006 / 0.000 / 0.041 | 0.00 / 0.00 / 1.00 | 0.06 / 0.19 | 272.6 | 18.3 | 0.10 | 4.7 (elev-R; limit 25) | fw |
| tailsitter-quad | climb | 79 / 100 / 5 | 0.005 / 0.000 / 0.036 | 0.00 / 0.00 / 1.00 | 0.05 / 0.15 | 299.0 | 18.2 | 0.19 | 9.5 (elev-R; limit 25) | fw |
| tailsitter-quad | xwind | 89 / 100 / 8 | 0.009 / 0.000 / 0.124 | 0.00 / 0.00 / 1.00 | 0.19 / 0.83 | 228.6 | 18.2 | 0.80 | 9.9 (elev-R; limit 25) | fw |
| tailsitter-quad | motorout | 83 / 100 / 8 | 0.086 / 0.000 / 1.785 | 0.25 / 0.27 / 1.00 | 2.73 / 5.33 | 84.5 | 17.7 | 43.41 | 25.0 (elev-R; limit 25) | hover; fw-abort@49.2:pitch-error, mode@49.2; after +25 s: hover crashed (ground impact at 14.0 m/s in mode hover) [crash@52.4:ground impact at 14.0 m/s in mode hover] |
| tiltwing-tandem | cruise | 53 / 100 / 3 | 0.009 / 0.000 / 0.013 | 0.00 / 0.00 / 1.00 | 0.04 / 0.19 | 301.6 | 17.1 | 0.14 | 1.3 (rear-flap-L; limit 30) | fw |
| tiltwing-tandem | turn | 97 / 100 / 9 | 0.009 / 0.000 / 0.073 | 0.00 / 0.00 / 1.00 | 0.24 / 0.41 | 340.9 | 16.8 | 0.19 | 3.0 (rear-flap-L; limit 30) | fw |
| tiltwing-tandem | climb | 52 / 100 / 3 | 0.008 / 0.000 / 0.017 | 0.00 / 0.00 / 1.00 | 0.05 / 0.21 | 376.1 | 17.1 | 0.67 | 2.2 (rear-flap-R; limit 30) | fw |
| tiltwing-tandem | xwind | 87 / 100 / 11 | 0.008 / 0.000 / 0.028 | 0.00 / 0.00 / 0.99 | 0.09 / 0.38 | 302.8 | 17.2 | 1.17 | 3.9 (flap-L; limit 30) | fw |
| tiltwing-tandem | motorout | 87 / 100 / 23 | 0.195 / 0.000 / 1.802 | 0.16 / 0.16 / 1.00 | 5.67 / 18.90 | 172.8 | 16.6 | 34.38 | 30.0 (rear-flap-L; limit 30) | hover; fw-abort@52.7:rate, mode@52.7; after +25 s: hover crashed (ground impact at 15.8 m/s in mode hover) [crash@55.8:ground impact at 15.8 m/s in mode hover] |
| tilt-quad | cruise | 99 / 100 / 99 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 | 240.9 | 17.1 | 0.11 | 1.1 (elev; limit 25) | fw |
| tilt-quad | turn | 100 / 100 / 100 | 0.001 / 0.000 / 0.001 | 0.00 / 0.00 / 0.00 | 0.00 / 0.01 | 271.4 | 16.9 | 0.14 | 3.3 (elev; limit 25) | fw |
| tilt-quad | climb | 100 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 | 320.8 | 17.1 | 0.63 | 3.2 (elev; limit 25) | fw |
| tilt-quad | xwind | 100 / 100 / 100 | 0.000 / 0.000 / 0.000 | 0.00 / 0.00 / 0.00 | 0.00 / 0.01 | 230.9 | 17.6 | 1.16 | 4.4 (rudd; limit 25) | fw |
| tilt-quad | motorout | 90 / 100 / 24 | 0.215 / 0.000 / 2.967 | 0.00 / 0.00 / 0.00 | 12.51 / 15.21 | 325.6 | 17.0 | 12.04 | 10.8 (rudd; limit 25) | fw; after +25 s: fw |

### Cruise trim vs flight (calm, 20 s window)

| Preset | V (m/s) | P trim / flown (W) | Δ | Surfaces trim / flown mean (°) | Trim differential thrust |
|---|---:|---:|---:|---|---|
| tilt-2p2 | 17.06 | 223.6 / 219.1 | -2.03 % | aile-L -0.00 / -0.02; aile-R -0.00 / -0.02; elev -0.48 / -0.48; rudd 0.00 / 0.05 | locked |
| osprey | 17.05 | 297.4 / 294.7 | -0.90 % | aile-L -0.03 / -0.12; aile-R -0.03 / -0.12; flap-L -0.04 / -0.16; flap-R -0.04 / -0.16; elev -2.19 / -2.18; rudd 0.00 / 0.14 | locked |
| quadplane | 17.06 | 228.0 / 220.4 | -3.32 % | aile-L 0.63 / 0.21; aile-R 0.31 / -0.09; ruddvator-L 1.51 / 1.58; ruddvator-R 1.45 / 1.36 | none |
| tilt-tri | 17.06 | 273.1 / 267.4 | -2.07 % | aile-L 0.00 / -0.04; aile-R 0.00 / -0.02; ruddvator-L -0.51 / -0.63; ruddvator-R -0.51 / -0.40 | locked |
| tailsitter-quad | 18.15 | 239.7 / 230.4 | -3.88 % | elev-L 3.33 / 3.02; elev-R 3.33 / 3.03 | free |
| tiltwing-tandem | 17.09 | 306.3 / 301.6 | -1.55 % | flap-L 0.67 / 0.57; flap-R 0.67 / 0.57; rear-flap-L -1.07 / -1.13; rear-flap-R -1.07 / -1.13 | free |
| tilt-quad | 17.13 | 248.5 / 240.9 | -3.08 % | aile-L -0.01 / -0.04; aile-R -0.01 / -0.04; elev -0.87 / -0.86; rudd 0.00 / 0.06 | locked |

Flown power is the window mean (it includes small climb / acceleration terms); trim is fwTrim at the window's mean airspeed and end-of-window state of charge, same policy.

### Policy comparison: preset default (control.fwDiffThrust, 'auto' on every preset) vs 'on'

| Preset | Window | Surface share yaw (%) | Pair \|ΔT\| mean (N) | P (W) | β rms (°) | End mode |
|---|---|---|---|---|---|---|
| tilt-2p2 | cruise | 99 / 38 | 0.00 / 0.06 | 219.1 / 219.1 (-0.01 %) | 0.10 / 0.08 | fw / fw |
| tilt-2p2 | turn | 100 / 13 | 0.00 / 0.92 | 243.5 / 244.0 (-0.19 %) | 0.16 / 0.38 | fw / fw |
| tilt-2p2 | climb | 100 / 11 | 0.00 / 0.32 | 295.2 / 295.4 (-0.06 %) | 0.56 / 0.42 | fw / fw |
| tilt-2p2 | xwind | 100 / 22 | 0.00 / 0.55 | 219.4 / 219.5 (-0.05 %) | 1.07 / 1.02 | fw / fw |
| tilt-2p2 | motorout | 24 / 16 | 10.30 / 11.06 | 276.1 / 296.6 (-6.91 %) | 8.69 / 11.17 | fw→fw / fw→fw |
| osprey | cruise | 91 / 5 | 0.01 / 0.05 | 294.7 / 294.8 (-0.01 %) | 0.12 / 0.08 | fw / fw |
| osprey | turn | 94 / 7 | 0.02 / 0.26 | 315.1 / 316.0 (-0.28 %) | 0.24 / 0.56 | fw / fw |
| osprey | climb | 97 / 2 | 0.01 / 0.18 | 360.8 / 360.9 (-0.01 %) | 0.87 / 0.52 | fw / fw |
| osprey | xwind | 96 / 19 | 0.01 / 0.26 | 317.4 / 316.6 (0.25 %) | 1.49 / 1.31 | fw / fw |
| osprey | motorout | 19 / 1 | 11.33 / 8.67 | 295.5 / 269.0 (9.83 %) | 33.17 / 28.06 | hover→hover / hover→hover |
| quadplane | cruise | 100 / 100 | — / — | 220.4 / 220.4 (-0.00 %) | 0.11 / 0.11 | fw / fw |
| quadplane | turn | 100 / 100 | — / — | 252.1 / 252.1 (-0.00 %) | 0.23 / 0.23 | fw / fw |
| quadplane | climb | 100 / 100 | — / — | 319.9 / 319.9 (-0.00 %) | 0.76 / 0.76 | fw / fw |
| quadplane | xwind | 100 / 100 | — / — | 221.2 / 221.2 (0.03 %) | 0.86 / 0.86 | fw / fw |
| tilt-tri | cruise | 100 / 28 | 0.00 / 0.12 | 267.4 / 267.4 (-0.01 %) | 0.15 / 0.09 | fw / fw |
| tilt-tri | turn | 100 / 29 | 0.00 / 1.37 | 291.4 / 292.4 (-0.36 %) | 0.19 / 0.44 | fw / fw |
| tilt-tri | climb | 100 / 13 | 0.00 / 0.63 | 341.8 / 341.8 (-0.02 %) | 0.72 / 0.41 | fw / fw |
| tilt-tri | xwind | 100 / 29 | 0.01 / 0.98 | 271.5 / 271.6 (-0.03 %) | 1.12 / 0.97 | fw / fw |
| tilt-tri | motorout | 40 / 2 | 13.69 / 11.84 | 348.9 / 302.3 (15.39 %) | 13.81 / 6.85 | fw→fw / fw→fw |
| tailsitter-quad | cruise | 9 / 9 | 0.03 / 0.03 | 230.4 / 230.4 (0.00 %) | 0.06 / 0.06 | fw / fw |
| tailsitter-quad | turn | 50 / 50 | 0.06 / 0.06 | 272.6 / 272.6 (-0.00 %) | 0.10 / 0.10 | fw / fw |
| tailsitter-quad | climb | 5 / 5 | 0.05 / 0.05 | 299.0 / 299.0 (0.00 %) | 0.19 / 0.19 | fw / fw |
| tailsitter-quad | xwind | 8 / 8 | 0.19 / 0.19 | 228.6 / 228.6 (0.00 %) | 0.80 / 0.80 | fw / fw |
| tailsitter-quad | motorout | 8 / 9 | 2.73 / 2.83 | 84.5 / 84.2 (0.38 %) | 43.41 / 43.52 | hover→hover / hover→hover |
| tiltwing-tandem | cruise | 3 / 3 | 0.04 / 0.04 | 301.6 / 301.6 (0.00 %) | 0.14 / 0.14 | fw / fw |
| tiltwing-tandem | turn | 9 / 9 | 0.24 / 0.24 | 340.9 / 340.9 (0.00 %) | 0.19 / 0.19 | fw / fw |
| tiltwing-tandem | climb | 3 / 3 | 0.05 / 0.05 | 376.1 / 376.1 (0.00 %) | 0.67 / 0.67 | fw / fw |
| tiltwing-tandem | xwind | 11 / 9 | 0.09 / 0.09 | 302.8 / 302.7 (0.02 %) | 1.17 / 1.17 | fw / fw |
| tiltwing-tandem | motorout | 23 / 3 | 5.67 / 5.51 | 172.8 / 183.7 (-5.95 %) | 34.38 / 32.03 | hover→hover / hover→hover |
| tilt-quad | cruise | 99 / 28 | 0.00 / 0.07 | 240.9 / 240.9 (-0.01 %) | 0.11 / 0.09 | fw / fw |
| tilt-quad | turn | 100 / 10 | 0.00 / 0.92 | 271.4 / 271.8 (-0.15 %) | 0.14 / 0.35 | fw / fw |
| tilt-quad | climb | 100 / 9 | 0.00 / 0.32 | 320.8 / 320.9 (-0.06 %) | 0.63 / 0.49 | fw / fw |
| tilt-quad | xwind | 100 / 21 | 0.00 / 0.49 | 230.9 / 231.0 (-0.03 %) | 1.16 / 1.11 | fw / fw |
| tilt-quad | motorout | 24 / 11 | 12.51 / 13.73 | 325.6 / 355.8 (-8.48 %) | 12.04 / 26.38 | fw→fw / back→hover |

Values: preset default (control.fwDiffThrust, 'auto' on every preset) / 'on'; Δ P is preset default (control.fwDiffThrust, 'auto' on every preset) relative to 'on'.

<!-- END GENERATED -->

## Reading

Run of 2026-12-23 on the corrected physics and the final best-estimate parameter set (provenance above). After the
run only comments and message strings changed in `src/physics/motor.js` and `src/sim/faults.js` (checked by diff), so
the tables stand; at that time `checkStale` reported the file as stale for that reason only. (At `4fc7756` it also
lists the motor-placement study's changes; see the status note at the top.)

1. **Normal wing-borne flight is flown on the surfaces.** On the five designs with a rudder (tilt-2p2, Osprey,
   quadplane, tilt-tri, tilt-quad) the surfaces make 91–100 % of the roll, pitch and yaw moments in cruise, the 30°
   turn, the 10 m climb step and the 6.5 m/s turbulent crosswind; the differential-thrust stage never engages
   (stage 2 = 0.00) and the mirror-pair thrust difference stays at or below 0.09 N mean. The few percent that are
   not surface moment (Osprey yaw 91–97 %) are motor-torque and thrust mismatches of ≤ 0.011 R, not commanded
   differential thrust. Pitch is 100 % surfaces on every design in every window.
2. **Differential thrust is used where it is the only yaw effector.** The rudderless tailsitter-quad and tilt-wing
   give yaw to the mirror pair by the structural test (stage 2 yaw = 0.99–1.00 in every window; yaw surface share
   3–50 %, the rest being elevon / flaperon drag moments). Their roll surface share of 52–98 % is a ratio of very
   small moments (|M_diff| ≤ 0.009 R in roll): the reaction torque of the yaw pair, not differential roll control.
3. **The policy costs nothing in normal flight.** Against the former allocation that used differential thrust on
   every axis ('on'), the 'auto' policy changes power by −0.36 to +0.25 % in the normal windows (it is slightly
   cheaper in turns) and keeps the sideslip below 1.5° rms. In the climb step it lets β grow a little (tilt-2p2
   0.56° vs 0.42° rms; Osprey 0.87° vs 0.52°; tilt-tri 0.72° vs 0.41°), in turns it halves it.
4. **Motor-out in cruise (one rotor of the running mirror pair).** tilt-2p2, tilt-tri and tilt-quad stay wing-borne
   with 'auto' and keep flying 25 s later: rudder at most 8.5 / 10.7 / 10.8° of 25°, β 8.7 / 13.8 / 12.0° rms,
   276 / 349 / 326 W. The 10–14 N pair thrust difference in these rows is the failed rotor itself; stage 2 stays
   at 0 because the rudder never saturates. With 'on' the tilt-2p2 also continues but at +7 % power, the tilt-quad
   leaves airplane mode (back transition to hover), and the tilt-tri is 15 % cheaper (302 W, β 6.9° rms): for the
   tilt-tri a residual-only stage 2 leaves differential yaw unused that would help, a tuning question that was not
   pursued (no per-design tuning). Osprey, tailsitter-quad and tilt-wing cannot hold wing-borne flight on one
   rotor of their only running pair (fw abort on rate / pitch error 2.2–2.8 s after the failure, β 33–43° rms in that time) and then hit the
   ground at 14–17 m/s in hover mode under either policy: they hover on the same rotors, so a cruise motor-out is
   also a loss of a lift rotor. This agrees with the authority screening's motor-out verdict ("convert": no
   feasible cruise trim, [control-authority.md](control-authority.md)); the closed-loop result adds that the conversion is not
   survivable either. The quadplane has a single centre-line cruise rotor and is not tested here (its motor-out
   case is a glide or a lift-rotor recovery, outside this script).
5. **Cruise trim vs flight.** The flown window power is 0.9–3.9 % below the fwTrim power at the same airspeed. The
   aircraft is still sinking slowly in that window (0.55–1.21 m over 20 s after the airplane-mode entry, TECS
   settling): m·g·ḣ is 2.2–4.3 W, which at the cruise chain efficiency (η ≈ 0.5–0.56) is 4–9 W of bus power,
   the size of the gap on every design except the Osprey (where it over-explains it). The steady-power metric of
   the transition-test mission (`scripts/physics-metrics.js`, which excludes such settling) matches the trim to
   +0.3 % (tilt-2p2), +0.04 % (quadplane) and +1.4 % (tailsitter-quad). The surface deflections agree with the trim
   to ≤ 0.4°.
