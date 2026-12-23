# Numerical verification: convergence, resolution and reproducibility

This page answers findings F04 (whole-system convergence), F10 (BEMT solver diagnostics) and the
reset/reproducibility part of F29 in `docs/PHYSICS_AUDIT.md`. Everything between the GENERATED markers is
written by `scripts/convergence.js`; the text outside them is hand-written and is kept by the script.

```
node scripts/convergence.js --workers 2                    # everything, ~17 min on 2 busy cores
node scripts/convergence.js --sections step,contact        # one or more of step,res,seeds,contact,rotor,repro
node scripts/convergence.js --sections res --variants table2,strips4
```

A partial run merges into `convergence.json` and keeps the other sections, each labelled with the run (date,
command, source hash) it came from. The source hash is SHA-256 over `src/` and the script; the run warns when
`src/` changed while worker pools were starting (mixed model versions). Regenerate the whole file after the
physics changes in flight have landed: the tables below were produced on intermediate trees.

## Method

- **Matched inputs.** Every run of a case uses the same wind realisation (Dryden turbulence on a fixed 1 ms
  knot clock, interpolated at the step midpoint, independent of the physics step since the F04(a) fix in
  `src/core/wind.js`), the same 1-cos gust (evaluated at the step midpoint), and a sensor random stream
  re-seeded at every controller tick from (seed, tick). Only the physics step changes; the flight controller
  runs at 250 Hz throughout (`ctrlHz`, decimation `dt·ctrlHz = 1/n`).
- **Cases** (3 main designs each): calm transition test; transition test in 6.5 m/s from 180° with Dryden
  turbulence; hover gust (40 s hold in 6.5 m/s + Dryden + 3.5 m/s 1-cos gust, the `validate.js` "gust"
  case); a contact-heavy 4 m hop in 6.5 m/s crosswind with 3 s on the gear after touchdown.
- **Steps** 4 / 2 / 1 / 0.5 ms, differences against 0.5 ms; the order column is the observed order
  `log2(|e4|/|e2|)` from the 4 / 2 / 1 ms errors (meaningless when the errors are at the noise floor).
- **Sampling.** Extrema are sampled at the start of every physics step, together with the command applied in
  that step, plus a left-limit sample before every controller tick; the battery extrema also come from
  `summary.battery`, which the plant tracks at RK4-stage resolution. (An earlier version sampled at the end of
  each step and showed a spurious first-order convergence of min bus voltage / peak current: e.g. tailsitter
  calm 21.445 / 21.378 / 21.310 V at 4 / 2 / 0.5 ms, against 21.290 V at every step with start sampling.)
- **Resolution** at dt = 2 ms: rotor table grid ×2, BEMT quadrature ×2, wing/tail strips ×2 (×3, ×4 on
  request), and a conditioning probe (`perturb`: ambient temperature +1 µK) whose rows are the noise floor of
  the closed loop: a metric that moves that much under a 10⁻⁹ perturbation is set by discrete controller
  events (mode switches, landing detection), not by truncation error.
- **Contact in isolation**: plant only, motors off, calm air, drops from 3 cm at 0.7 / 1.5 m/s sink, with
  10° bank, and with 1 m/s slide; reference 0.125 ms.
- **Rotor tables (F10)**: every table of every preset, with solver counts, table vs direct BEMT and two
  table resolutions; see also `tests/rotor-diagnostics.test.js`.

## Conclusions

1. **Mission energy at the default 2 ms step meets the 0.25 % target with large margin**: the largest
   difference from 0.5 ms over 12 design × case pairs is 0.086 % (quadplane, turbulent transition); calm
   ≤ 0.008 %. 4 ms would also pass (≤ 0.103 %). Before the F04(a) wind fix the same comparison gave +1.4 to
   +5.1 % (turbulent), −0.4 to −9.9 % (gust) and ±1.3 to 6.3 % (landing), because the turbulence realisation
   itself changed with dt.
2. **Extrema are stable at 2 ms** for everything that is gated: min bus voltage, peak current, rotor speed,
   body rates, load factor, transition altitude loss/gain, touchdown speed (≤ 0.025 m/s) and tilt (≤ 0.36°),
   hover and cruise power. Exceptions:
   - *Peak gear normal force* after touchdown varies by 5–7 % in the hover-gust landing of tilt-2p2 at all
     three steps (and −5.0 % for the tailsitter at 4 ms). It does not converge monotonically: the
     `perturb` probe moves it by 0.8 % alone, and it is set by the touchdown state, which differs by mm/s
     between runs. In isolation the contact model itself converges to −0.6 to −2.0 % at 2 ms (±4 % at 4 ms):
     the Kelvin–Voigt force jumps to c·ṗen inside a step, so the local error of the contact step is first
     order. Peak gear load is not gated by any requirement today; gate it only with event localisation
     (below) or with a 2 % tolerance at 1 ms.
   - *Quadplane min bus voltage in the hover gust* differs by −0.075 V at 4 ms (−0.032 V at 2 ms, inside the
     0.05 V tolerance).
   - *Tailsitter spurious body rates on hard contact*: a level drop should produce no rotation, but at
     1.5 m/s sink the tailsitter shows 6.9 °/s at 4 ms and 2.4 °/s at 2 ms (0.05 °/s at the reference). The
     regularised ground friction (stiffness μ·N/v_reg) is integrated explicitly; with the tailsitter's wide
     gear (m·r̄²/I ≈ 3.1) and N ≈ 5.3 mg at impact the RK4 stability limit
     dt·(μg/v_reg)·(N/mg)·max(1, m·r̄²/I) < 2.785 is exceeded at 2 ms. The other designs stay at the reference
     value. Mission touchdowns (N ≲ 1.5 mg) are inside the limit.
3. **Resolution.** Rotor-table ×2 and BEMT ×2 move mission energy by ≤ 0.11 % and ≤ 0.03 %. After the
   cruise-band refinement of the λc grid (F10, below) table ×2 moves the flown steady cruise power by +0.01 to
   +0.13 % (the `perturb` probe alone moves that metric by up to ±0.11 %). Strips ×2 moves energy by ≤ 0.06 %
   except tilt-2p2 hover gust (+2.2 %): all of it is in the landing phase, which
   starts with a yaw-to-wind manoeuvre (heading 39° → 93° at ~27 °/s with ±12–16° attitude swings); strips ×3
   and ×4 give −0.4 % and −0.2 % on the same phase, so it is a trajectory bifurcation, not under-resolution.
   Quadplane calm, strips ×2: peak current +3.3 % (140.6 → 145.9 A) at lift-off (h ≈ 0.2 m), a lift-rotor
   wash / wing-strip interaction in ground effect; the mission energy is unchanged (−0.009 %).
4. **Numerical error is far below the physical scatter.** Over 5 turbulence seeds the mission energy varies by
   0.8–6.8 % (σ), and every paired design difference keeps its sign over the seeds (e.g. turbulent transition
   tilt-2p2 − quadplane +0.87 ± 0.57 Wh). Design comparisons must quote this seed scatter, not the 0.01–0.1 %
   discretisation error.
5. **Closed loop is well conditioned**: +1 µK changes mission energy by < 0.0005 % in 8 of 12 cases and by
   ≤ 0.008 % in three more; the largest change is +0.093 % (quadplane turbulent transition), through a discrete
   controller event. Steady hover/cruise power and peak gear load have a noise floor of ~0.1 % and ~1 %.
6. **Rotor tables (F10).** 13 unique tables (25 935 nodes, 414 960 annuli): every annulus converged to the
   10⁻¹¹ residual tolerance, none needed the unbracketed fallback, 4.4 evaluations per annulus on average
   (≤ 26), and multi-start solves agree to 4·10⁻¹¹ (unique root). The table interpolation, not the solver, is
   the dominant error. In the cruise band (λc 0.05–0.45) the old λc spacing (0.02 / 0.025) biased CT by up to
   0.20 % and the power ratio CQ/CT^1.5 by up to 0.27 %, always towards less power; halving the spacing there
   (95 instead of 72 λc nodes, +32 % table build time, lookup cost unchanged) reduces both to ≤ 0.13 %. On the
   trimmed 3 designs this raises cruise power by +0.19 / +0.12 / +0.27 % (tilt-2p2 / quadplane /
   tailsitter-quad) and mission energy by +0.17 / +0.10 / +0.25 %; Richardson extrapolation from grids ×1/×2/×4
   puts the remaining bias at ~0.06 / 0.04 / 0.09 %. Elsewhere the table is less accurate: up to 1.4 % of CT0
   in deep descent (λc −0.175 to −0.25, the empirical vortex-ring curve; 0.06 % with grid ×2) and up to 4.5 %
   CT / 9.8 % CQ in the windmill state, which no mission reaches. `rotorAero` now returns per-evaluation
   validity flags (`validFlags`, `offTable`, `vrs`, `negThrust`, `solverFlag`, `tableWeight`, `stallFrac`,
   `revFrac`, `foldFrac`, `tipMach`) so that a run can count time spent in these regions.
7. **Reproducibility.** Two fresh simulator instances, and inline vs 1 vs 2 worker threads, give bit-identical
   results. A simulator reused after `reset()` does **not** (quadplane calm: Δ 0.0115 Wh, mission end
   103.0 s vs 103.5 s): `FlightController.reset()` leaves controller state behind, and the simulator keeps its
   vertical-speed filter (`_vf`). Rebuilding the controller in `Simulator.reset()` and clearing `_vf` makes it
   bit-identical (verified on a scratch copy); `tests/convergence.test.js` holds the check as a `todo` until
   that change lands in `src/sim/simulator.js`.

<!-- BEGIN GENERATED (scripts/convergence.js) -->
Generated 2026-12-23T00:24:56.236Z by `node scripts/convergence.js --sections repro --workers 2` — commit f834703bc4 + 19 uncommitted src/scripts file(s), source hash 4e900435a96d0b6e, Node v22.23.5, 19 s wall. Controller 250 Hz in every run; simulator seed 1; sensor stream re-seeded per controller tick (matched inputs).

### Physics time step (matched inputs, controller 250 Hz)

_From an earlier run: 2026-12-22T23:58:27.688Z, `node scripts/convergence.js --workers 2 --json <file>`, commit f834703bc4 + 19 uncommitted src/scripts file(s), source hash 06484dfe624120ce (src/ changed after the modules were loaded; the results are for 06484dfe624120ce)._

Mission-energy difference against the 0.5 ms solution (tolerance 0.25 %):

| case | design | E @ 0.5 ms (Wh) | 4 ms | 2 ms | 1 ms |
|---|---|---:|---:|---:|---:|
| calm | tilt-2p2 | 22.388 | −0.000 % | +0.007 % | +0.006 % |
| calm | quadplane | 21.689 | +0.000 % | +0.008 % | +0.008 % |
| calm | tailsitter-quad | 19.753 | −0.005 % | +0.005 % | −0.005 % |
| turb | tilt-2p2 | 24.670 | −0.081 % | −0.080 % | +0.017 % |
| turb | quadplane | 23.704 | −0.010 % | −0.086 % | −0.007 % |
| turb | tailsitter-quad | 20.469 | +0.015 % | +0.004 % | +0.004 % |
| gust | tilt-2p2 | 26.237 | +0.049 % | +0.042 % | +0.124 % |
| gust | quadplane | 23.714 | +0.014 % | +0.013 % | −0.016 % |
| gust | tailsitter-quad | 18.153 | +0.003 % | −0.003 % | +0.004 % |
| land | tilt-2p2 | 3.969 | −0.011 % | +0.014 % | +0.011 % |
| land | quadplane | 3.442 | +0.103 % | +0.011 % | −0.036 % |
| land | tailsitter-quad | 3.102 | +0.006 % | +0.001 % | −0.027 % |

Physics cost (stepOnce wall time per simulated second, this machine, shared):

| dt | tilt-2p2 | quadplane | tailsitter-quad |
|---|---:|---:|---:|
| 4 ms | 0.0693 s/s | 0.0620 s/s | 0.0579 s/s |
| 2 ms | 0.0810 s/s | 0.0555 s/s | 0.0650 s/s |
| 1 ms | 0.3266 s/s | 0.2265 s/s | 0.2026 s/s |
| 0.5 ms | 0.4561 s/s | 0.3478 s/s | 0.4501 s/s |

#### calm: calm transition-test (30 s cruise, mission sensors)

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 22.388 Wh | 0.25 % | −0.000 % | +0.007 % | +0.006 % | 3.1 |
| tilt-2p2 | min bus voltage (physics rate) | 20.580 V | 0.050 | −0.000 | −0.000 | −0.000 | 1.2 |
| tilt-2p2 | peak battery current (physics rate) | 131.33 A | 2.00 % | +0.001 % | +0.000 % | +0.000 % | 1.2 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 20.579 V | 0.050 | +0.001 | +0.001 | +0.001 | 1.7 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 131.35 A | 2.00 % | −0.016 % | −0.016 % | −0.016 % | 1.7 |
| tilt-2p2 | max rotor speed (physics rate) | 5284 rpm | 0.50 % | +0.008 % | +0.001 % | +0.005 % | 0.8 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 55.4 °/s | 5.0 | +0.0 | +0.0 | +0.1 | -3.5 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.381 g | 0.050 | +0.000 | +0.000 | +0.000 | 1.4 |
| tilt-2p2 | front transition altitude loss | 0.141 m | 0.100 | −0.000 | +0.000 | −0.000 | -0.1 |
| tilt-2p2 | front transition altitude gain | 0.003 m | 0.100 | +0.000 | +0.000 | +0.000 | 0.0 |
| tilt-2p2 | back transition altitude loss | 0.258 m | 0.100 | −0.001 | +0.001 | +0.000 | 1.6 |
| tilt-2p2 | back transition altitude gain | 0.129 m | 0.100 | −0.001 | +0.003 | +0.002 | 2.0 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.575 m/s | 0.050 | −0.017 | −0.007 | +0.000 | 0.4 |
| tilt-2p2 | touchdown tilt (first contact) | 0.75 ° | 0.50 | −0.03 | −0.01 | −0.03 | -0.1 |
| tilt-2p2 | peak gear normal force after touchdown | 127.9 N | 5.00 % | +0.960 % | +0.189 % | +1.668 % | -0.9 |
| tilt-2p2 | ground slide after touchdown | 0.003 m | 0.050 | −0.000 | −0.000 | −0.000 | 1.0 |
| tilt-2p2 | steady hover power | 1092.6 W | 0.50 % | −0.002 % | −0.000 % | −0.002 % | 0.0 |
| tilt-2p2 | steady cruise power | 222.9 W | 0.50 % | −0.025 % | −0.001 % | +0.003 % | 2.6 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.381 g | 0.050 | +0.000 | +0.000 | +0.000 | 1.8 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.565 m/s | 0.050 | −0.008 | +0.002 | +0.005 | 1.7 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 21.689 Wh | 0.25 % | +0.000 % | +0.008 % | +0.008 % | 5.3 |
| quadplane | min bus voltage (physics rate) | 20.236 V | 0.050 | +0.027 | +0.006 | +0.006 | 19.8 |
| quadplane | peak battery current (physics rate) | 141.38 A | 2.00 % | −0.550 % | −0.126 % | −0.126 % | 19.7 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 20.236 V | 0.050 | +0.006 | +0.006 | −0.000 | -6.1 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 141.38 A | 2.00 % | −0.124 % | −0.126 % | +0.000 % | -6.1 |
| quadplane | max rotor speed (physics rate) | 7892 rpm | 0.50 % | +0.004 % | −0.000 % | +0.004 % | -0.0 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 35.2 °/s | 5.0 | −0.0 | −0.0 | −0.0 | -2.9 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.381 g | 0.050 | +0.000 | −0.000 | −0.000 | 4.0 |
| quadplane | front transition altitude loss | 0.083 m | 0.100 | +0.000 | +0.000 | +0.000 | -0.0 |
| quadplane | front transition altitude gain | 0.002 m | 0.100 | −0.000 | +0.000 | −0.000 | -0.0 |
| quadplane | back transition altitude loss | 0.364 m | 0.100 | +0.001 | +0.002 | +0.001 | -1.1 |
| quadplane | back transition altitude gain | 0.091 m | 0.100 | +0.000 | +0.001 | +0.001 | 2.9 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.550 m/s | 0.050 | −0.003 | −0.007 | −0.003 | -0.1 |
| quadplane | touchdown tilt (first contact) | 0.12 ° | 0.50 | +0.01 | +0.01 | −0.00 | -0.9 |
| quadplane | peak gear normal force after touchdown | 131.7 N | 5.00 % | −0.087 % | −2.432 % | +0.135 % | -0.1 |
| quadplane | ground slide after touchdown | 0.002 m | 0.050 | +0.000 | −0.000 | −0.000 | 1.0 |
| quadplane | steady hover power | 1041.1 W | 0.50 % | −0.012 % | −0.000 % | −0.012 % | 0.0 |
| quadplane | steady cruise power | 226.9 W | 0.50 % | +0.014 % | +0.099 % | +0.003 % | -0.2 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.381 g | 0.050 | +0.000 | −0.000 | −0.000 | 3.7 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.544 m/s | 0.050 | +0.003 | −0.001 | −0.002 | 2.2 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 19.753 Wh | 0.25 % | −0.005 % | +0.005 % | −0.005 % | 0.0 |
| tailsitter-quad | min bus voltage (physics rate) | 21.290 V | 0.050 | −0.000 | +0.000 | −0.000 | 0.4 |
| tailsitter-quad | peak battery current (physics rate) | 110.65 A | 2.00 % | +0.001 % | −0.001 % | +0.001 % | 0.4 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 21.290 V | 0.050 | −0.000 | +0.000 | −0.000 | 0.4 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 110.65 A | 2.00 % | +0.001 % | −0.001 % | +0.001 % | 0.4 |
| tailsitter-quad | max rotor speed (physics rate) | 4842 rpm | 0.50 % | +0.076 % | −0.001 % | +0.080 % | -0.1 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 122.9 °/s | 6.1 | −0.0 | −0.0 | +0.0 | 0.9 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.618 g | 0.050 | −0.000 | −0.000 | −0.000 | 2.9 |
| tailsitter-quad | front transition altitude loss | 0.117 m | 0.100 | −0.000 | +0.000 | −0.000 | -0.1 |
| tailsitter-quad | front transition altitude gain | 0.342 m | 0.100 | +0.000 | −0.000 | +0.000 | 0.0 |
| tailsitter-quad | back transition altitude loss | 1.340 m | 0.100 | +0.000 | −0.000 | +0.000 | -0.1 |
| tailsitter-quad | back transition altitude gain | 0.743 m | 0.100 | +0.000 | +0.000 | +0.000 | 1.2 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.560 m/s | 0.050 | −0.003 | −0.007 | −0.001 | -0.6 |
| tailsitter-quad | touchdown tilt (first contact) | 0.92 ° | 0.50 | −0.00 | −0.00 | −0.00 | 0.0 |
| tailsitter-quad | peak gear normal force after touchdown | 103.7 N | 5.00 % | **−5.024 %** | −0.634 % | −0.747 % | 5.3 |
| tailsitter-quad | ground slide after touchdown | 0.002 m | 0.050 | +0.000 | −0.000 | −0.000 | 3.3 |
| tailsitter-quad | steady hover power | 965.1 W | 0.50 % | +0.007 % | −0.000 % | +0.007 % | -0.0 |
| tailsitter-quad | steady cruise power | 243.0 W | 0.50 % | −0.012 % | +0.000 % | −0.012 % | -0.0 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.618 g | 0.050 | −0.000 | −0.000 | −0.000 | 2.9 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.551 m/s | 0.050 | +0.006 | +0.002 | +0.009 | -0.6 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

#### turb: transition-test in 6.5 m/s from 180° + Dryden (W20 = 6.5 m/s, seed 13), mission sensors

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 24.670 Wh | 0.25 % | −0.081 % | −0.080 % | +0.017 % | -8.8 |
| tilt-2p2 | min bus voltage (physics rate) | 21.054 V | 0.050 | +0.013 | +0.004 | −0.000 | 1.1 |
| tilt-2p2 | peak battery current (physics rate) | 117.47 A | 2.00 % | −0.311 % | −0.101 % | +0.000 % | 1.1 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 21.054 V | 0.050 | +0.013 | +0.004 | −0.000 | 1.1 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 117.47 A | 2.00 % | −0.315 % | −0.101 % | +0.000 % | 1.1 |
| tilt-2p2 | max rotor speed (physics rate) | 6197 rpm | 0.50 % | +0.021 % | +0.038 % | +0.011 % | -0.7 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 62.9 °/s | 5.0 | +0.0 | −0.0 | +0.0 | 0.1 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.504 g | 0.050 | −0.014 | −0.000 | +0.000 | 5.5 |
| tilt-2p2 | front transition altitude loss | 0.154 m | 0.100 | −0.000 | −0.000 | −0.000 | 0.2 |
| tilt-2p2 | front transition altitude gain | 0.088 m | 0.100 | −0.000 | +0.000 | +0.001 | 0.3 |
| tilt-2p2 | back transition altitude loss | 0.326 m | 0.100 | +0.004 | +0.000 | +0.003 | 0.3 |
| tilt-2p2 | back transition altitude gain | 0.388 m | 0.100 | +0.014 | −0.002 | +0.013 | 0.0 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.631 m/s | 0.050 | −0.013 | −0.000 | −0.002 | 3.3 |
| tilt-2p2 | touchdown tilt (first contact) | 2.73 ° | 0.50 | +0.05 | +0.03 | +0.00 | -0.6 |
| tilt-2p2 | peak gear normal force after touchdown | 97.7 N | 5.00 % | −3.198 % | −0.248 % | +0.521 % | 1.9 |
| tilt-2p2 | ground slide after touchdown | 0.017 m | 0.050 | +0.001 | +0.000 | +0.000 | -3.2 |
| tilt-2p2 | steady hover power | 1199.6 W | 0.50 % | −0.010 % | +0.002 % | +0.006 % | 1.5 |
| tilt-2p2 | steady cruise power | 221.4 W | 0.50 % | −0.018 % | −0.010 % | −0.004 % | 0.3 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.499 g | 0.050 | −0.009 | −0.016 | −0.005 | -0.6 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.623 m/s | 0.050 | −0.005 | −0.003 | −0.009 | -1.8 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 23.704 Wh | 0.25 % | −0.010 % | −0.086 % | −0.007 % | -0.1 |
| quadplane | min bus voltage (physics rate) | 20.354 V | 0.050 | +0.021 | +0.007 | +0.003 | 1.7 |
| quadplane | peak battery current (physics rate) | 137.96 A | 2.00 % | −0.455 % | −0.159 % | −0.065 % | 1.7 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 20.354 V | 0.050 | +0.021 | +0.007 | +0.003 | 1.7 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 137.96 A | 2.00 % | −0.455 % | −0.159 % | −0.065 % | 1.7 |
| quadplane | max rotor speed (physics rate) | 8114 rpm | 0.50 % | +0.015 % | +0.002 % | +0.021 % | -0.5 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 33.6 °/s | 5.0 | −0.0 | −0.1 | −0.0 | -1.5 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.465 g | 0.050 | −0.017 | +0.006 | −0.004 | 1.2 |
| quadplane | front transition altitude loss | 0.127 m | 0.100 | +0.000 | +0.000 | +0.000 | -0.1 |
| quadplane | front transition altitude gain | 0.003 m | 0.100 | −0.000 | +0.000 | −0.000 | 0.3 |
| quadplane | back transition altitude loss | 0.282 m | 0.100 | +0.000 | −0.001 | −0.002 | -0.2 |
| quadplane | back transition altitude gain | 0.529 m | 0.100 | −0.000 | +0.003 | +0.005 | 0.5 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.568 m/s | 0.050 | −0.006 | +0.009 | −0.002 | 0.5 |
| quadplane | touchdown tilt (first contact) | 2.32 ° | 0.50 | −0.02 | +0.09 | +0.00 | 0.4 |
| quadplane | peak gear normal force after touchdown | 99.9 N | 5.00 % | −3.806 % | −3.826 % | −0.947 % | -7.2 |
| quadplane | ground slide after touchdown | 0.004 m | 0.050 | +0.000 | +0.001 | +0.000 | -0.5 |
| quadplane | steady hover power | 1217.2 W | 0.50 % | −0.018 % | +0.007 % | −0.012 % | 0.4 |
| quadplane | steady cruise power | 224.6 W | 0.50 % | +0.043 % | +0.070 % | +0.032 % | -0.5 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.450 g | 0.050 | −0.002 | +0.012 | +0.005 | 1.1 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.558 m/s | 0.050 | +0.005 | +0.012 | +0.006 | 0.2 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 20.469 Wh | 0.25 % | +0.015 % | +0.004 % | +0.004 % | 8.1 |
| tailsitter-quad | min bus voltage (physics rate) | 21.739 V | 0.050 | −0.014 | +0.002 | −0.001 | 2.5 |
| tailsitter-quad | peak battery current (physics rate) | 97.53 A | 2.00 % | +0.426 % | −0.070 % | +0.016 % | 2.5 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 21.739 V | 0.050 | −0.014 | +0.002 | −0.001 | 2.5 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 97.53 A | 2.00 % | +0.426 % | −0.070 % | +0.016 % | 2.5 |
| tailsitter-quad | max rotor speed (physics rate) | 4983 rpm | 0.50 % | +0.015 % | +0.004 % | +0.002 % | 2.4 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 191.2 °/s | 9.6 | +0.3 | −0.8 | −0.4 | 1.3 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.676 g | 0.050 | +0.005 | +0.001 | +0.000 | 2.3 |
| tailsitter-quad | front transition altitude loss | 0.265 m | 0.100 | +0.000 | +0.000 | +0.000 | 2.3 |
| tailsitter-quad | front transition altitude gain | 0.151 m | 0.100 | +0.000 | +0.000 | −0.000 | -0.0 |
| tailsitter-quad | back transition altitude loss | 2.700 m | 0.100 | +0.006 | −0.018 | −0.011 | 1.7 |
| tailsitter-quad | back transition altitude gain | 0.772 m | 0.100 | −0.022 | −0.004 | −0.009 | 1.8 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.614 m/s | 0.050 | −0.010 | −0.004 | −0.001 | 1.0 |
| tailsitter-quad | touchdown tilt (first contact) | 4.51 ° | 0.50 | −0.03 | +0.04 | +0.02 | 2.1 |
| tailsitter-quad | peak gear normal force after touchdown | 81.1 N | 5.00 % | −2.134 % | −2.710 % | −1.204 % | -1.4 |
| tailsitter-quad | ground slide after touchdown | 0.017 m | 0.050 | +0.001 | +0.001 | +0.000 | -3.5 |
| tailsitter-quad | steady hover power | 869.3 W | 0.50 % | +0.009 % | −0.002 % | −0.000 % | 2.4 |
| tailsitter-quad | steady cruise power | 225.3 W | 0.50 % | −0.030 % | +0.012 % | +0.013 % | 4.9 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.663 g | 0.050 | +0.018 | +0.005 | +0.002 | 2.2 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.610 m/s | 0.050 | −0.006 | −0.008 | +0.003 | -2.3 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

#### gust: hover-gust: 40 s hold in 6.5 m/s from 90° + Dryden + 3.5 m/s 1-cos gust (validate.js "gust"), realistic sensors

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 26.237 Wh | 0.25 % | +0.049 % | +0.042 % | +0.124 % | -3.5 |
| tilt-2p2 | min bus voltage (physics rate) | 20.646 V | 0.050 | +0.003 | −0.002 | −0.001 | 1.6 |
| tilt-2p2 | peak battery current (physics rate) | 129.48 A | 2.00 % | −0.068 % | +0.058 % | +0.017 % | 1.6 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 20.646 V | 0.050 | +0.003 | −0.002 | −0.001 | 1.6 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 129.48 A | 2.00 % | −0.068 % | +0.058 % | +0.017 % | 1.6 |
| tilt-2p2 | max rotor speed (physics rate) | 6614 rpm | 0.50 % | −0.023 % | −0.012 % | −0.005 % | 0.5 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 68.6 °/s | 5.0 | −0.2 | +1.1 | +0.7 | 1.7 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.315 g | 0.050 | +0.002 | −0.001 | −0.000 | 2.5 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.649 m/s | 0.050 | −0.025 | −0.014 | −0.010 | 1.7 |
| tilt-2p2 | touchdown tilt (first contact) | 0.84 ° | 0.50 | +0.36 | +0.20 | +0.30 | 0.7 |
| tilt-2p2 | peak gear normal force after touchdown | 141.4 N | 5.00 % | **−6.941 %** | **−5.013 %** | **−6.046 %** | 0.9 |
| tilt-2p2 | ground slide after touchdown | 0.002 m | 0.050 | +0.001 | +0.001 | +0.001 | 1.1 |
| tilt-2p2 | gust-hold max error | 0.631 m | 0.100 | −0.001 | −0.001 | −0.000 | 0.7 |
| tilt-2p2 | steady hover power | 1520.9 W | 0.50 % | +0.006 % | +0.001 % | −0.000 % | 1.7 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.314 g | 0.050 | +0.002 | −0.000 | +0.000 | 3.5 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.644 m/s | 0.050 | −0.019 | −0.019 | −0.015 | -3.0 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 23.714 Wh | 0.25 % | +0.014 % | +0.013 % | −0.016 % | -4.1 |
| quadplane | min bus voltage (physics rate) | 20.632 V | 0.050 | **−0.075** | −0.032 | +0.013 | -0.1 |
| quadplane | peak battery current (physics rate) | 129.51 A | 2.00 % | +1.797 % | +0.752 % | −0.314 % | -0.0 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 20.632 V | 0.050 | **−0.075** | −0.032 | +0.013 | -0.1 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 129.51 A | 2.00 % | +1.797 % | +0.752 % | −0.314 % | -0.0 |
| quadplane | max rotor speed (physics rate) | 7149 rpm | 0.50 % | −0.001 % | +0.000 % | +0.000 % | 5.4 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 81.3 °/s | 5.0 | −1.0 | −0.4 | −0.8 | 0.4 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.450 g | 0.050 | −0.006 | +0.007 | +0.006 | 4.9 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.637 m/s | 0.050 | −0.004 | −0.007 | −0.001 | -0.9 |
| quadplane | touchdown tilt (first contact) | 0.64 ° | 0.50 | +0.03 | −0.01 | +0.01 | 1.3 |
| quadplane | peak gear normal force after touchdown | 144.3 N | 5.00 % | −3.761 % | −1.590 % | −1.112 % | 2.2 |
| quadplane | ground slide after touchdown | 0.003 m | 0.050 | +0.000 | +0.000 | −0.000 | -2.1 |
| quadplane | gust-hold max error | 0.573 m | 0.100 | −0.001 | −0.001 | −0.000 | 0.3 |
| quadplane | steady hover power | 1402.0 W | 0.50 % | +0.016 % | +0.004 % | −0.004 % | 0.7 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.448 g | 0.050 | −0.004 | +0.009 | +0.008 | 4.4 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.637 m/s | 0.050 | −0.004 | −0.016 | −0.014 | 2.5 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 18.153 Wh | 0.25 % | +0.003 % | −0.003 % | +0.004 % | -0.2 |
| tailsitter-quad | min bus voltage (physics rate) | 21.894 V | 0.050 | −0.025 | −0.000 | −0.025 | 0.0 |
| tailsitter-quad | peak battery current (physics rate) | 87.50 A | 2.00 % | +0.895 % | +0.014 % | +0.877 % | 0.0 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 21.894 V | 0.050 | −0.025 | −0.000 | −0.025 | 0.0 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 87.50 A | 2.00 % | +0.895 % | +0.014 % | +0.877 % | 0.0 |
| tailsitter-quad | max rotor speed (physics rate) | 4809 rpm | 0.50 % | −0.036 % | −0.013 % | −0.003 % | 1.2 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 37.2 °/s | 5.0 | +0.4 | +0.1 | +0.1 | 2.7 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.363 g | 0.050 | +0.000 | −0.001 | −0.000 | 0.6 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.603 m/s | 0.050 | −0.004 | −0.008 | −0.004 | 0.0 |
| tailsitter-quad | touchdown tilt (first contact) | 6.17 ° | 0.50 | +0.00 | −0.00 | +0.00 | 0.2 |
| tailsitter-quad | peak gear normal force after touchdown | 77.1 N | 5.00 % | −1.245 % | −1.759 % | +0.187 % | -1.9 |
| tailsitter-quad | ground slide after touchdown | 0.049 m | 0.050 | −0.000 | −0.000 | −0.000 | 1.8 |
| tailsitter-quad | gust-hold max error | 0.710 m | 0.100 | −0.001 | −0.001 | −0.000 | 0.6 |
| tailsitter-quad | steady hover power | 922.7 W | 0.50 % | +0.002 % | +0.001 % | −0.001 % | -0.1 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.363 g | 0.050 | +0.000 | −0.001 | −0.000 | 1.3 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.598 m/s | 0.050 | +0.001 | −0.003 | −0.004 | 1.2 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

#### land: contact-heavy: 4 m hop (take-off, 3 s hover, landing) in 6.5 m/s crosswind + Dryden, then 3 s on the gear, realistic sensors

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 3.969 Wh | 0.25 % | −0.011 % | +0.014 % | +0.011 % | 3.1 |
| tilt-2p2 | min bus voltage (physics rate) | 21.467 V | 0.050 | −0.001 | −0.001 | −0.000 | -0.5 |
| tilt-2p2 | peak battery current (physics rate) | 105.38 A | 2.00 % | +0.015 % | +0.041 % | +0.004 % | -0.5 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 21.467 V | 0.050 | −0.001 | −0.001 | −0.000 | -0.5 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 105.38 A | 2.00 % | +0.015 % | +0.041 % | +0.004 % | -0.5 |
| tilt-2p2 | max rotor speed (physics rate) | 6257 rpm | 0.50 % | −0.017 % | −0.018 % | −0.006 % | -3.5 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 34.7 °/s | 5.0 | +0.0 | −0.0 | +0.0 | 1.6 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.341 g | 0.050 | −0.001 | +0.001 | +0.000 | 0.5 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.707 m/s | 0.050 | −0.016 | −0.001 | −0.007 | 1.3 |
| tilt-2p2 | touchdown tilt (first contact) | 1.73 ° | 0.50 | +0.02 | −0.01 | −0.03 | 0.7 |
| tilt-2p2 | peak gear normal force after touchdown | 137.9 N | 5.00 % | −4.089 % | −0.887 % | −1.649 % | 2.1 |
| tilt-2p2 | ground slide after touchdown | 0.013 m | 0.050 | −0.000 | −0.000 | −0.000 | 1.0 |
| tilt-2p2 | steady hover power | 1301.9 W | 0.50 % | +0.008 % | +0.009 % | +0.002 % | -2.6 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.341 g | 0.050 | −0.001 | +0.000 | +0.000 | 2.5 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.700 m/s | 0.050 | −0.009 | −0.004 | −0.009 | -0.0 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 3.442 Wh | 0.25 % | +0.103 % | +0.011 % | −0.036 % | 1.0 |
| quadplane | min bus voltage (physics rate) | 21.241 V | 0.050 | −0.019 | −0.011 | −0.004 | 0.2 |
| quadplane | peak battery current (physics rate) | 112.00 A | 2.00 % | +0.508 % | +0.297 % | +0.112 % | 0.2 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 21.241 V | 0.050 | −0.019 | −0.011 | −0.004 | 0.2 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 112.00 A | 2.00 % | +0.508 % | +0.297 % | +0.112 % | 0.2 |
| quadplane | max rotor speed (physics rate) | 6682 rpm | 0.50 % | +0.020 % | +0.003 % | +0.002 % | 4.8 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 34.8 °/s | 5.0 | −0.5 | −0.5 | +0.3 | -3.4 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.353 g | 0.050 | −0.001 | +0.000 | −0.001 | -0.3 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.674 m/s | 0.050 | +0.004 | −0.001 | −0.004 | 0.6 |
| quadplane | touchdown tilt (first contact) | 1.54 ° | 0.50 | −0.02 | −0.02 | +0.02 | -3.6 |
| quadplane | peak gear normal force after touchdown | 141.2 N | 5.00 % | +0.835 % | −0.526 % | −1.670 % | 0.2 |
| quadplane | ground slide after touchdown | 0.013 m | 0.050 | +0.000 | −0.000 | −0.000 | 1.8 |
| quadplane | steady hover power | 1006.7 W | 0.50 % | +0.022 % | +0.031 % | −0.004 % | -2.0 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.351 g | 0.050 | −0.004 | +0.002 | +0.001 | 2.4 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.662 m/s | 0.050 | +0.017 | +0.011 | +0.008 | 0.6 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 3.102 Wh | 0.25 % | +0.006 % | +0.001 % | −0.027 % | -2.5 |
| tailsitter-quad | min bus voltage (physics rate) | 20.848 V | 0.050 | +0.007 | +0.004 | +0.001 | 0.3 |
| tailsitter-quad | peak battery current (physics rate) | 123.47 A | 2.00 % | −0.176 % | −0.092 % | −0.021 % | 0.3 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 20.848 V | 0.050 | +0.007 | +0.004 | +0.001 | 0.3 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 123.47 A | 2.00 % | −0.176 % | −0.092 % | −0.021 % | 0.3 |
| tailsitter-quad | max rotor speed (physics rate) | 4514 rpm | 0.50 % | +0.009 % | +0.021 % | +0.004 % | -0.5 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 47.8 °/s | 5.0 | −0.1 | +0.1 | −0.1 | 0.3 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.404 g | 0.050 | −0.000 | +0.001 | +0.000 | 0.3 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.715 m/s | 0.050 | −0.003 | −0.001 | −0.004 | -0.5 |
| tailsitter-quad | touchdown tilt (first contact) | 8.66 ° | 0.50 | −0.00 | +0.00 | +0.01 | -0.6 |
| tailsitter-quad | peak gear normal force after touchdown | 83.7 N | 5.00 % | −3.177 % | −1.480 % | −0.409 % | 0.7 |
| tailsitter-quad | ground slide after touchdown | 0.075 m | 0.050 | +0.000 | +0.000 | +0.000 | 3.5 |
| tailsitter-quad | steady hover power | 888.8 W | 0.50 % | +0.001 % | +0.008 % | −0.001 % | -0.3 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.404 g | 0.050 | +0.000 | +0.001 | +0.000 | -0.3 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.712 m/s | 0.050 | −0.001 | +0.001 | −0.002 | -0.5 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

### Resolution refinement and conditioning probe at dt = 2 ms (difference variant − default)

_From an earlier run: 2026-12-22T23:58:27.688Z, `node scripts/convergence.js --workers 2 --json <file>`, commit f834703bc4 + 19 uncommitted src/scripts file(s), source hash 06484dfe624120ce (src/ changed after the modules were loaded; the results are for 06484dfe624120ce)._

Variants: `table2` = rotor table grid ×2 (λc and μ midpoints); `bemt2` = BEMT quadrature ×2 (32 radial × 24 half-azimuth stations); `strips2` = wing / rear wing / tail strips ×2; `strips4` = wing / rear wing / tail strips ×4 (optional, --variants); `perturb` = default dt and resolution, ambient temperature +1 µK (ρ −3.5·10⁻⁹ relative): conditioning probe. The `perturb` rows are the noise floor of the closed-loop mission: a metric that moves as much there as under a dt change is set by discrete controller events, not by truncation error.

| variant | case | design | mission energy (Wh) | min bus voltage (physics rate) (V) | peak battery current (physics rate) (A) | max rotor speed (physics rate) (rpm) | peak body rate max|p,q,r| (physics rate) (°/s) | peak airborne load |f|/g (physics rate) (g) | front transition altitude loss (m) | back transition altitude loss (m) | touchdown speed |v| (first contact, physics rate) (m/s) | peak gear normal force after touchdown (N) | gust-hold max error (m) | steady hover power (W) | steady cruise power (W) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| table2 | calm | tilt-2p2 | +0.012 % | −0.000 | +0.004 % | −0.044 % | +0.4 | −0.000 | +0.000 | +0.005 | −0.000 | −0.059 % | — | +0.022 % | +0.045 % |
| bemt2 | calm | tilt-2p2 | +0.018 % | −0.001 | +0.026 % | +0.010 % | +0.0 | +0.000 | +0.000 | −0.003 | +0.006 | −0.992 % | — | +0.016 % | +0.011 % |
| perturb | calm | tilt-2p2 | −0.001 % | +0.000 | −0.000 % | +0.000 % | −0.0 | −0.000 | +0.000 | −0.001 | +0.006 | −0.826 % | — | +0.000 % | +0.096 % |
| strips2 | calm | tilt-2p2 | −0.006 % | +0.001 | −0.014 % | −0.263 % | +0.2 | −0.000 | −0.002 | +0.001 | +0.000 | +0.391 % | — | +0.000 % | +0.000 % |
| table2 | turb | tilt-2p2 | +0.008 % | −0.000 | +0.002 % | +0.018 % | −0.0 | −0.000 | −0.000 | +0.000 | −0.007 | −2.221 % | — | +0.007 % | +0.060 % |
| bemt2 | turb | tilt-2p2 | +0.019 % | −0.001 | +0.016 % | +0.009 % | −0.0 | +0.000 | +0.000 | +0.000 | −0.001 | −0.237 % | — | +0.017 % | +0.010 % |
| perturb | turb | tilt-2p2 | +0.004 % | +0.000 | −0.000 % | +0.000 % | +0.1 | −0.000 | −0.000 | +0.000 | −0.006 | −2.529 % | — | +0.000 % | −0.011 % |
| strips2 | turb | tilt-2p2 | −0.037 % | +0.000 | −0.004 % | +0.007 % | +0.0 | +0.010 | −0.000 | +0.003 | −0.010 | −1.983 % | — | +0.001 % | +0.037 % |
| table2 | calm | quadplane | +0.009 % | −0.000 | +0.004 % | −0.015 % | +0.0 | −0.000 | +0.000 | −0.001 | +0.006 | +3.214 % | — | +0.017 % | +0.071 % |
| bemt2 | calm | quadplane | +0.014 % | −0.001 | +0.013 % | +0.004 % | +0.0 | −0.000 | +0.000 | +0.000 | −0.000 | +0.461 % | — | +0.016 % | −0.092 % |
| strips2 | calm | quadplane | −0.009 % | **−0.160** | **+3.318 %** | **+0.726 %** | −0.0 | +0.012 | +0.000 | +0.002 | +0.005 | +2.435 % | — | −0.023 % | −0.080 % |
| perturb | calm | quadplane | +0.008 % | +0.000 | −0.000 % | +0.000 % | +0.0 | −0.000 | +0.000 | −0.001 | +0.006 | +2.023 % | — | +0.000 % | −0.094 % |
| table2 | turb | quadplane | +0.113 % | −0.001 | +0.019 % | +0.014 % | +0.1 | +0.000 | −0.000 | +0.001 | −0.011 | +2.146 % | — | +0.009 % | +0.009 % |
| bemt2 | turb | quadplane | −0.024 % | −0.001 | +0.015 % | +0.004 % | −0.0 | +0.000 | −0.000 | −0.001 | +0.001 | +1.578 % | — | +0.018 % | −0.046 % |
| perturb | turb | quadplane | +0.093 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | +0.000 | −0.002 | −0.010 | +4.771 % | — | +0.000 % | −0.114 % |
| strips2 | turb | quadplane | +0.032 % | −0.000 | +0.002 % | −0.000 % | +0.1 | +0.000 | +0.000 | +0.003 | −0.002 | +4.210 % | — | +0.004 % | −0.079 % |
| table2 | calm | tailsitter-quad | +0.010 % | +0.001 | −0.017 % | +0.005 % | −0.0 | −0.000 | −0.000 | −0.002 | +0.000 | +0.338 % | — | +0.009 % | +0.134 % |
| bemt2 | calm | tailsitter-quad | +0.029 % | −0.001 | +0.026 % | +0.007 % | +0.2 | −0.000 | −0.000 | −0.004 | +0.006 | +0.270 % | — | +0.014 % | +0.005 % |
| strips2 | calm | tailsitter-quad | −0.025 % | +0.000 | −0.006 % | +0.009 % | −1.6 | +0.000 | −0.000 | +0.004 | +0.006 | −0.924 % | — | −0.004 % | +0.010 % |
| perturb | calm | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | −0.000 % | −0.0 | −0.000 | −0.000 | +0.000 | −0.000 | +0.000 % | — | +0.000 % | −0.000 % |
| bemt2 | turb | tailsitter-quad | +0.012 % | −0.001 | +0.026 % | +0.009 % | +0.0 | +0.000 | −0.000 | +0.002 | −0.000 | +0.128 % | — | +0.010 % | +0.005 % |
| table2 | turb | tailsitter-quad | +0.021 % | −0.000 | +0.003 % | +0.000 % | +0.0 | +0.000 | −0.000 | +0.003 | −0.005 | +1.095 % | — | +0.020 % | +0.078 % |
| perturb | turb | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | −0.000 | −0.000 | +0.000 | −0.000 | +0.000 % | — | +0.000 % | −0.000 % |
| strips2 | turb | tailsitter-quad | −0.012 % | −0.033 | +0.991 % | **+0.759 %** | +0.0 | +0.003 | +0.001 | +0.018 | −0.007 | −0.488 % | — | +0.201 % | −0.009 % |
| table2 | gust | tilt-2p2 | −0.020 % | −0.000 | +0.010 % | +0.003 % | −1.6 | −0.000 | — | — | +0.011 | +4.479 % | −0.000 | +0.021 % | — |
| bemt2 | gust | tilt-2p2 | −0.032 % | −0.001 | +0.017 % | +0.012 % | +0.2 | +0.000 | — | — | +0.002 | +3.224 % | +0.000 | +0.017 % | — |
| perturb | gust | tilt-2p2 | +0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | +0.000 | — | — | +0.000 | −0.000 % | −0.000 | +0.000 % | — |
| strips2 | gust | tilt-2p2 | **+2.218 %** | −0.001 | +0.020 % | +0.000 % | **+5.7** | −0.000 | — | — | −0.017 | **−13.500 %** | +0.000 | +0.001 % | — |
| table2 | gust | quadplane | +0.026 % | −0.001 | +0.024 % | −0.003 % | −0.1 | +0.000 | — | — | +0.006 | +0.046 % | −0.000 | +0.028 % | — |
| bemt2 | gust | quadplane | +0.013 % | −0.001 | +0.019 % | +0.010 % | −0.0 | +0.000 | — | — | +0.000 | +1.593 % | +0.000 | +0.016 % | — |
| perturb | gust | quadplane | +0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | +0.000 | — | — | −0.000 | +0.000 % | +0.000 | −0.000 % | — |
| strips2 | gust | quadplane | −0.051 % | −0.006 | +0.144 % | +0.000 % | −0.9 | +0.002 | — | — | −0.000 | +1.229 % | +0.001 | +0.003 % | — |
| table2 | gust | tailsitter-quad | −0.007 % | −0.000 | +0.009 % | −0.007 % | +0.0 | −0.000 | — | — | −0.000 | +1.002 % | +0.000 | −0.013 % | — |
| bemt2 | gust | tailsitter-quad | +0.015 % | −0.001 | +0.021 % | +0.011 % | −0.0 | −0.000 | — | — | −0.000 | −0.108 % | −0.000 | +0.015 % | — |
| perturb | gust | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | — | — | −0.000 | +0.000 % | −0.000 | +0.000 % | — |
| strips2 | gust | tailsitter-quad | +0.019 % | −0.001 | +0.029 % | +0.029 % | +0.0 | −0.000 | — | — | +0.007 | +0.915 % | +0.000 | +0.051 % | — |
| table2 | land | tilt-2p2 | −0.039 % | **+0.098** | **−2.724 %** | −0.121 % | −0.5 | +0.004 | — | — | −0.008 | −0.326 % | — | +0.047 % | — |
| bemt2 | land | tilt-2p2 | −0.015 % | −0.001 | +0.021 % | +0.010 % | +0.0 | +0.000 | — | — | +0.000 | −0.625 % | — | +0.019 % | — |
| strips2 | land | tilt-2p2 | +0.012 % | +0.007 | −0.200 % | +0.008 % | −0.2 | −0.000 | — | — | +0.001 | +0.902 % | — | +0.003 % | — |
| perturb | land | tilt-2p2 | +0.000 % | +0.000 | +0.000 % | +0.000 % | −0.0 | +0.000 | — | — | −0.000 | +0.000 % | — | +0.000 % | — |
| table2 | land | quadplane | +0.073 % | −0.018 | +0.477 % | −0.026 % | +0.3 | +0.001 | — | — | −0.006 | −0.039 % | — | +0.032 % | — |
| bemt2 | land | quadplane | +0.016 % | −0.001 | +0.031 % | +0.010 % | −0.0 | −0.000 | — | — | +0.000 | +0.000 % | — | +0.017 % | — |
| perturb | land | quadplane | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | — | — | −0.000 | +0.000 % | — | +0.000 % | — |
| strips2 | land | quadplane | +0.026 % | −0.007 | +0.179 % | −0.001 % | −0.2 | +0.000 | — | — | −0.000 | +0.165 % | — | +0.005 % | — |
| table2 | land | tailsitter-quad | +0.006 % | +0.001 | −0.031 % | −0.014 % | +0.0 | −0.000 | — | — | −0.000 | +0.120 % | — | +0.003 % | — |
| bemt2 | land | tailsitter-quad | +0.016 % | −0.003 | +0.079 % | +0.001 % | −0.0 | −0.000 | — | — | +0.000 | −0.043 % | — | +0.017 % | — |
| perturb | land | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | +0.000 | — | — | −0.000 | +0.000 % | — | +0.000 % | — |
| strips2 | land | tailsitter-quad | −0.001 % | −0.000 | +0.005 % | +0.000 % | −0.1 | +0.000 | — | — | −0.007 | −0.255 % | — | −0.005 % | — |

Bold: larger than the time-step tolerance of that metric.

### Turbulence realisations at dt = 2 ms (5 seeds per case; context for the numerical error)

_From an earlier run: 2026-12-22T23:58:27.688Z, `node scripts/convergence.js --workers 2 --json <file>`, commit f834703bc4 + 19 uncommitted src/scripts file(s), source hash 06484dfe624120ce (src/ changed after the modules were loaded; the results are for 06484dfe624120ce)._

Mean ± sample σ over the seeds (σ in % of the mean for relative metrics). The 2 ms numerical error of the same metric (time-step section) is far below these.

| case | design | finished | mission energy (Wh) | steady hover power (W) | steady cruise power (W) | peak battery current (physics rate) (A) | min bus voltage (physics rate) (V) | back transition altitude loss (m) | touchdown speed |v| (first contact, physics rate) (m/s) | gust-hold max error (m) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| turb (seeds 13–17) | tilt-2p2 | 5/5 | 24.855 ± 1.696 (6.8 %) | 1196.4 ± 110.4 (9.2 %) | 206.2 ± 43.6 (21.2 %) | 126.04 ± 6.53 (5.2 %) | 20.761 ± 0.223 | 0.492 ± 0.260 | 0.590 ± 0.079 | — |
| turb (seeds 13–17) | quadplane | 5/5 | 23.985 ± 1.408 (5.9 %) | 1197.0 ± 145.2 (12.1 %) | 206.6 ± 46.4 (22.5 %) | 137.51 ± 1.90 (1.4 %) | 20.369 ± 0.065 | 0.289 ± 0.078 | 0.576 ± 0.036 | — |
| turb (seeds 13–17) | tailsitter-quad | 5/5 | 20.201 ± 0.394 (2.0 %) | 884.3 ± 44.5 (5.0 %) | 216.5 ± 26.2 (12.1 %) | 111.35 ± 8.39 (7.5 %) | 21.266 ± 0.287 | 2.722 ± 1.436 | 0.594 ± 0.022 | — |
| gust (seeds 3–7) | tilt-2p2 | 5/5 | 25.103 ± 0.847 (3.4 %) | 1390.4 ± 97.1 (7.0 %) | — | 120.57 ± 9.29 (7.7 %) | 20.945 ± 0.312 | — | 0.627 ± 0.073 | 0.608 ± 0.055 |
| gust (seeds 3–7) | quadplane | 5/5 | 21.936 ± 1.240 (5.7 %) | 1194.4 ± 161.3 (13.5 %) | — | 110.74 ± 12.68 (11.5 %) | 21.270 ± 0.432 | — | 0.629 ± 0.106 | 0.562 ± 0.021 |
| gust (seeds 3–7) | tailsitter-quad | 5/5 | 18.196 ± 0.148 (0.8 %) | 906.4 ± 13.5 (1.5 %) | — | 106.39 ± 14.54 (13.7 %) | 21.396 ± 0.441 | — | 0.613 ± 0.013 | 0.654 ± 0.050 |
| land (seeds 31–35) | tilt-2p2 | 5/5 | 3.986 ± 0.108 (2.7 %) | 1312.9 ± 102.8 (7.8 %) | — | 114.57 ± 14.73 (12.9 %) | 21.153 ± 0.504 | — | 0.690 ± 0.038 | — |
| land (seeds 31–35) | quadplane | 5/5 | 3.489 ± 0.050 (1.4 %) | 1055.3 ± 65.8 (6.2 %) | — | 110.12 ± 4.93 (4.5 %) | 21.305 ± 0.169 | — | 0.687 ± 0.035 | — |
| land (seeds 31–35) | tailsitter-quad | 5/5 | 3.077 ± 0.039 (1.3 %) | 910.4 ± 18.7 (2.1 %) | — | 123.36 ± 1.79 (1.5 %) | 20.852 ± 0.061 | — | 0.685 ± 0.028 | — |

Paired design differences in mission energy (same seed for both designs):

| case | A − B | mean (Wh) | σ over seeds (Wh) | min … max (Wh) |
|---|---|---:|---:|---|
| turb | tilt-2p2 − quadplane | +0.869 | 0.566 | +0.241 … +1.598 |
| turb | tilt-2p2 − tailsitter-quad | +4.653 | 1.401 | +2.800 … +6.566 |
| turb | quadplane − tailsitter-quad | +3.784 | 1.102 | +2.434 … +5.390 |
| gust | tilt-2p2 − quadplane | +3.166 | 0.647 | +2.391 … +3.670 |
| gust | tilt-2p2 − tailsitter-quad | +6.907 | 0.795 | +5.887 … +8.095 |
| gust | quadplane − tailsitter-quad | +3.740 | 1.237 | +2.293 … +5.565 |
| land | tilt-2p2 − quadplane | +0.496 | 0.079 | +0.370 … +0.580 |
| land | tilt-2p2 − tailsitter-quad | +0.909 | 0.138 | +0.688 … +1.036 |
| land | quadplane − tailsitter-quad | +0.413 | 0.087 | +0.318 … +0.511 |

### Gear contact in isolation (plant only, motors off, calm air; reference dt = 0.125 ms)

_From an earlier run: 2026-12-22T23:58:27.688Z, `node scripts/convergence.js --workers 2 --json <file>`, commit f834703bc4 + 19 uncommitted src/scripts file(s), source hash 06484dfe624120ce (src/ changed after the modules were loaded; the results are for 06484dfe624120ce)._

Dropped from 3 cm above the resting height; differences against the 0.125 ms solution. The Kelvin–Voigt normal force jumps to c·ṗen at first contact, inside a step, so the local error of that step is first order and its sign depends on where the contact falls in the step (no monotone convergence). "spurious rate" = peak |ω| with no physical cause (level vertical drops).

| design | scenario | peak normal force @ 0.125 ms (N) | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | Δ @ 0.5 ms | rebound @ ref (m/s) | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | Δ @ 0.5 ms | peak |ω| @ ref (°/s) | @ 4 ms | @ 2 ms | @ 1 ms | @ 0.5 ms | slide @ ref (mm) | Δ @ 2 ms (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | sink 0.7 | 258.9 | +2.30 % | −0.73 % | +0.84 % | +0.07 % | 0.1629 | +3.38 % | −1.02 % | +1.22 % | +0.11 % | 0.15 | 0.14 | 0.14 | 0.15 | 0.15 | -0.01 | −0.00 |
| tilt-2p2 | sink 1.5 | 419.7 | +0.99 % | −2.02 % | −0.12 % | +0.13 % | 0.3143 | +1.79 % | −2.11 % | −0.16 % | +0.17 % | 0.26 | 0.26 | 0.25 | 0.26 | 0.26 | -0.01 | −0.00 |
| tilt-2p2 | sink 1.0, 10° tilt | 304.6 | −4.10 % | +0.18 % | −1.07 % | +0.01 % | 0.2191 | −2.26 % | +0.81 % | −0.78 % | +0.01 % | 155.40 | 154.59 | 154.01 | 155.23 | 155.11 | -0.10 | +0.00 |
| tilt-2p2 | sink 0.7, slide 1.0 | 258.6 | +2.16 % | −0.87 % | +0.70 % | −0.07 % | 0.1616 | +3.21 % | −1.20 % | +1.01 % | −0.09 % | 26.41 | 26.71 | 26.28 | 26.50 | 26.40 | 31.12 | −1.42 |
| quadplane | sink 0.7 | 259.2 | +2.42 % | −0.62 % | +0.95 % | +0.19 % | 0.1627 | +3.55 % | −0.86 % | +1.39 % | +0.28 % | 0.15 | 0.14 | 0.15 | 0.15 | 0.15 | -0.01 | +0.00 |
| quadplane | sink 1.5 | 420.5 | +1.00 % | −2.01 % | −0.11 % | +0.14 % | 0.3141 | +1.87 % | −2.04 % | −0.09 % | +0.24 % | 0.27 | 0.29 | 0.26 | 0.26 | 0.27 | -0.01 | +0.00 |
| quadplane | sink 1.0, 10° tilt | 316.1 | −2.93 % | −2.10 % | −0.30 % | −0.28 % | 0.2285 | −0.20 % | −1.83 % | +0.71 % | +0.08 % | 158.55 | 158.65 | 157.93 | 158.48 | 158.51 | -1.29 | +0.01 |
| quadplane | sink 0.7, slide 1.0 | 259.2 | +2.16 % | −0.87 % | +0.70 % | −0.07 % | 0.1607 | +3.23 % | −1.20 % | +1.01 % | −0.09 % | 35.26 | 35.64 | 35.10 | 35.38 | 35.25 | 29.45 | −1.43 |
| tailsitter-quad | sink 0.7 | 233.2 | +2.43 % | −0.61 % | +0.96 % | +0.19 % | 0.1639 | +3.54 % | −0.87 % | +1.39 % | +0.28 % | 0.03 | 3.42 | 0.03 | 0.03 | 0.03 | -0.00 | +0.00 |
| tailsitter-quad | sink 1.5 | 378.3 | +1.01 % | −2.00 % | −0.11 % | +0.15 % | 0.3165 | +1.86 % | −2.04 % | −0.09 % | +0.25 % | 0.05 | 6.86 | 2.35 | 0.05 | 0.05 | -0.00 | −0.06 |
| tailsitter-quad | sink 1.0, 10° tilt | 288.3 | −1.14 % | −0.60 % | −0.19 % | +0.06 % | 0.2319 | −1.20 % | −0.81 % | −0.22 % | +0.08 % | 152.06 | 149.85 | 150.59 | 151.61 | 151.83 | -0.06 | +0.03 |
| tailsitter-quad | sink 0.7, slide 1.0 | 233.3 | +2.36 % | −0.68 % | −0.13 % | −0.13 % | 0.1648 | +3.38 % | −0.88 % | −0.23 % | −0.18 % | 68.84 | 70.01 | 68.58 | 68.56 | 68.76 | 18.52 | −1.52 |

### Rotor tables (F10): solver diagnostics, table vs direct BEMT, uniqueness, resolution

_From an earlier run: 2026-12-22T23:58:27.688Z, `node scripts/convergence.js --workers 2 --json <file>`, commit f834703bc4 + 19 uncommitted src/scripts file(s), source hash 06484dfe624120ce (src/ changed after the modules were loaded; the results are for 06484dfe624120ce)._

| preset | rotor | D × P (m) | nodes | annuli | max residual | nodes missing tol | unbracketed annuli | fallback failed | mean / max evals per annulus | table − direct, operating region: max ΔCT/CT0, ΔCQ/CQ0 (grid ×2) | whole grid: max ΔCT/CT0, ΔCQ/CQ0 (grid ×2) | whole grid, relative to max(local, static): ΔCT, ΔCQ | BEMT ×2 stations: max ΔCT/CT0, ΔCQ/CQ0 | multi-start max diff |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---|---|---:|
| tilt-2p2 | tilt-R | 0.406 × 0.254 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 17 | 0.15 %, 0.32 % (0.03 %, 0.19 %) | 2.65 %, 5.22 % (0.87 %, 1.62 %) | 0.57 %, 0.96 % | 0.03 %, 0.17 % | 3.2e-11 |
| tilt-2p2 | tilt-L | 0.406 × 0.254 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 17 |  |  |  |  |  |
| tilt-2p2 | lift-R | 0.508 × 0.165 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 21 | 1.39 %, 0.57 % (0.06 %, 0.12 %) | 4.45 %, 7.64 % (1.49 %, 2.54 %) | 0.85 %, 1.24 % | 0.02 %, 0.17 % | 3.2e-11 |
| tilt-2p2 | lift-L | 0.508 × 0.165 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 21 |  |  |  |  |  |
| osprey | tilt-R | 0.660 × 0.305 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 19 | 0.49 %, 0.17 % (0.07 %, 0.23 %) | 3.62 %, 8.24 % (1.04 %, 1.77 %) | 0.79 %, 1.07 % | 0.05 %, 0.09 % | 3.0e-11 |
| osprey | tilt-L | 0.660 × 0.305 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 19 |  |  |  |  |  |
| tilt-tri | tilt-R | 0.508 × 0.254 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 | 0.27 %, 0.24 % (0.05 %, 0.23 %) | 3.39 %, 7.15 % (0.99 %, 1.90 %) | 0.78 %, 0.95 % | 0.04 %, 0.14 % | 3.4e-11 |
| tilt-tri | tilt-L | 0.508 × 0.254 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |
| tilt-tri | lift-C | 0.508 × 0.165 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 21 | 1.39 %, 0.57 % (0.06 %, 0.12 %) | 4.45 %, 7.64 % (1.49 %, 2.54 %) | 0.85 %, 1.24 % | 0.02 %, 0.17 % | 3.2e-11 |
| quadplane | liftFront-R | 0.457 × 0.155 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 | 0.58 %, 0.22 % (0.10 %, 0.14 %) | 4.38 %, 9.80 % (1.38 %, 2.19 %) | 0.71 %, 1.37 % | 0.05 %, 0.10 % | 3.6e-11 |
| quadplane | liftFront-L | 0.457 × 0.155 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |
| quadplane | liftRear-R | 0.457 × 0.155 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |
| quadplane | liftRear-L | 0.457 × 0.155 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |
| quadplane | cruise-C | 0.356 × 0.216 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 20 | 0.35 %, 1.12 % (0.06 %, 0.05 %) | 3.39 %, 6.49 % (1.17 %, 2.13 %) | 0.54 %, 1.03 % | 0.05 %, 0.16 % | 3.9e-11 |
| tailsitter-quad | upper-R | 0.457 × 0.203 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 | 0.35 %, 0.32 % (0.06 %, 0.21 %) | 3.79 %, 8.45 % (1.09 %, 1.83 %) | 0.78 %, 1.11 % | 0.04 %, 0.12 % | 3.0e-11 |
| tailsitter-quad | upper-L | 0.457 × 0.203 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |
| tailsitter-quad | lower-R | 0.457 × 0.279 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 26 | 0.27 %, 0.41 % (0.05 %, 0.05 %) | 3.17 %, 7.78 % (1.10 %, 2.48 %) | 0.54 %, 0.86 % | 0.12 %, 0.15 % | 4.2e-11 |
| tailsitter-quad | lower-L | 0.457 × 0.279 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 26 |  |  |  |  |  |
| tiltwing-tandem | front-R | 0.508 × 0.254 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 | 0.27 %, 0.24 % (0.05 %, 0.23 %) | 3.39 %, 7.15 % (0.99 %, 1.90 %) | 0.78 %, 0.95 % | 0.04 %, 0.14 % | 3.4e-11 |
| tiltwing-tandem | front-L | 0.508 × 0.254 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |
| tiltwing-tandem | rear-R | 0.457 × 0.203 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 | 0.89 %, 0.91 % (0.13 %, 0.14 %) | 3.57 %, 7.89 % (1.26 %, 2.61 %) | 0.74 %, 0.91 % | 0.13 %, 0.20 % | 2.8e-11 |
| tiltwing-tandem | rear-L | 0.457 × 0.203 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |
| tilt-quad | tiltFront-R | 0.457 × 0.279 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 26 | 0.11 %, 0.29 % (0.05 %, 0.17 %) | 2.67 %, 5.07 % (0.88 %, 1.65 %) | 0.61 %, 0.92 % | 0.03 %, 0.17 % | 3.0e-11 |
| tilt-quad | tiltFront-L | 0.457 × 0.279 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 26 |  |  |  |  |  |
| tilt-quad | tiltRear-R | 0.457 × 0.203 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 | 0.89 %, 0.91 % (0.13 %, 0.14 %) | 3.57 %, 7.89 % (1.26 %, 2.61 %) | 0.74 %, 0.91 % | 0.13 %, 0.20 % | 2.8e-11 |
| tilt-quad | tiltRear-L | 0.457 × 0.203 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 18 |  |  |  |  |  |

Unique tables: 13, 25935 nodes; nodes missing the 1e-11 annulus tolerance: 0; unbracketed annuli: 0. "table − direct" compares the bilinear lookup with a direct annular BEMT solve at random points inside the full-weight grid: half in the operating region (−0.25 ≤ λc ≤ 0.3, μ ≤ 0.3), half anywhere up to λc = 1.5 (windmill / turbine state of stopped or slowly turning rotors, where |CT|, |CQ| grow ∝ λc² and the grid is 0.1–0.25 wide); "grid ×2" the same with λc/μ midpoints added; "BEMT ×2 stations" a direct solve with 32 radial × 24 half-azimuth stations against the default 16 × 12; "multi-start" direct solves from uniform initial inflow 0, 0.2 and −0.1 without continuation.

### Reproducibility

- tilt-2p2 gust: fresh instance vs the same instance after reset(): **identical**
- quadplane calm: fresh instance vs the same instance after reset(): **DIFFERENT** (Δ energy 1.15e-2 Wh, final t 102.99999999994135 vs 103.49999999994019)
- worker count: inline vs 1 worker (two runs in sequence) **identical**; inline vs 2 workers **identical**

<!-- END GENERATED -->

## Open items (outside the files of this study)

- **`Simulator.reset()`** (`src/sim/simulator.js`): rebuild the controller
  (`this.ctrl = new FlightController(this.model, this.ctrlPhysics, { rateHz: this.ctrlHz })`) instead of
  `ctrl.reset()`, and set `this._vf = null`. Then turn the `todo` reset test in `tests/convergence.test.js`
  into a normal test.
- **Sensor random stream** (`SensorModel.measure`): the RPM noise is drawn only for turning rotors and the
  AoA-vane noise only when V > 5 m/s with positive body-x airspeed, so the number of draws (and every later
  sensor sample) depends on the state. Draw every normal unconditionally and use it only where it applies, so
  that the stream is a function of the tick count alone. The study works around it by
  re-seeding per tick.
- **Gear contact** (`src/physics/model.js` step / gear builder): localise contact onset inside the step (or
  sub-step while any wheel is in contact) to make peak gear load converge at second order; and keep the
  friction regularisation inside the explicit stability limit for the tailsitter's wide gear (v_reg ≳
  0.065 m/s, or an implicit friction update), which removes the spurious 2–7 °/s rates on hard landings.
- **Quadplane lift-off peak current** sensitivity to the wing strip count (+3.3 % with strips ×2):
  lift-rotor wash on the wing strips in ground effect.
- **Tilt-2p2 hover-gust landing**: the descent starts with a fast yaw-to-wind manoeuvre that makes the landing
  energy branch (±2 % between strip counts); a controller question, not a numerical one.
- **Trim solver robustness** (`src/analysis/trim.js`): the quadplane transition trim at 11 m/s (just below
  V_stall 11.6 m/s) stops at a non-converged point ("no descent", moment residual 1.8× tolerance) for about
  1 in 12–24 tiny perturbations of the model (ambient temperature ±0.16 K in 0.0137 K steps: 1/24 failures with
  the old λc grid, 2/24 with the refined one). The refined cruise-band grid happens to land the nominal case on
  a failing perturbation, so `tests/analysis.test.js` "P(V) 0…26 m/s" reports "quadplane: infeasible at
  11 m/s". With 6 instead of 2 backtracking steps in the line search the same point converges, at 238 W instead of
  359 W (10 m/s: 306 W instead of 424 W): the transition branch of P(V) is too high where the solver stops early.
  That change alone breaks the Osprey cold fixed-wing trim test, so it needs the trim owner's attention.
- **250 Hz frame values** of bus voltage and battery current are left limits at the controller tick; use
  `summary.battery` (RK4-stage extrema) for minimum voltage and peak current.
