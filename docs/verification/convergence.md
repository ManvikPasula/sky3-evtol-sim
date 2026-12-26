# Numerical verification: convergence, resolution and reproducibility

**Status:** current as of 2026-12-25 (code `4fc7756`). The tables were generated on 2026-12-23 on the audited
physics. On `4fc7756` all 12 design × case runs of the step study were flown again at 2 ms
(`--sections step --dts 2 --no-write`) and every stored metric came back bit-identical (438 numbers; the 4, 1
and 0.5 ms runs were not re-flown), so the placement-study code (off by default) did not change them. The tilt-2p2 motor-placement variants
([MOTOR_PLACEMENT_STUDY.md](../MOTOR_PLACEMENT_STUDY.md)) were not run through this study; they use the same
2 ms step. The plant model itself is described in [PHYSICS.md](../PHYSICS.md) (§1 for the time step).

This page answers findings F04 (whole-system convergence), F10 (BEMT solver diagnostics) and the
reset/reproducibility part of F29 in [PHYSICS_AUDIT.md](../PHYSICS_AUDIT.md); the response to each finding is in
[PHYSICS_AUDIT_RESPONSE.md](../PHYSICS_AUDIT_RESPONSE.md). Everything between the GENERATED markers is
written by `scripts/convergence.js`; the text outside them is hand-written and is kept by the script.

*Words used below.* The *step* `dt` is the physics integration step (default 2 ms). *Matched inputs* means
every run of a case sees exactly the same wind and sensor noise, so only `dt` changes. The *order* `p` says
how fast the error shrinks when `dt` is halved (`p = 1`: halves, `p = 4`: falls 16×). *Extrema* are peak or
minimum values, such as peak current or minimum bus voltage.

```
node scripts/convergence.js --workers 2                    # everything: 740 s on 2 workers, ~17 min on busy cores
node scripts/convergence.js --sections step --dts 2 --no-write   # quick re-check at 2 ms only, prints, writes nothing
node scripts/convergence.js --sections step,contact        # one or more of step,res,seeds,contact,rotor,repro
node scripts/convergence.js --sections res --variants table2,strips4
```

A partial run merges into `convergence.json` and keeps the other sections, each labelled with the run (date,
command, source hash) it came from. The source hash is SHA-256 over `src/` and the script; the run warns when
`src/` changed while worker pools were starting (mixed model versions).

**Tree of the tables below.** One complete run (all six sections, 740 s on 2 workers) on the corrected physics:
commit 19ed725 plus the uncommitted audit fixes, the D-G1/D-G1b/D-G7/D-G17 gap fixes, the final best-estimate
parameter set of [PARAMETER_SET.md](../PARAMETER_SET.md) (MN501-S 63 / 45 mΩ) and the result-preserving speed-ups (source hash
82db516f4d7fd8b4, unchanged from start to end of the run, every worker pool on the same hash). After the run
only comments, one error-message string and one UI help string changed in `src/physics/motor.js`,
`src/sim/faults.js` and `src/vehicle/schema.js` (checked by diff); the current source hash therefore differs,
but no number on this page depends on those edits, so the study was not re-run. *Update (2026-12-25):* the
motor-placement study then changed `src/` again (new builder switches, the optional slipstream swirl and its
fix, all off by default); the 2 ms re-check on `4fc7756` described in the status note reproduced every
stored 2 ms run exactly.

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

1. **Mission energy at the default 2 ms step meets the 0.25 % target with margin**: the largest difference from
   0.5 ms over the 12 design × case pairs is 0.147 % (quadplane, contact-heavy hop; it converges: −0.197 /
   −0.147 / −0.011 % at 4 / 2 / 1 ms), then 0.104 % (tilt-2p2 hop) and 0.060 % (quadplane hover gust); calm
   transition ≤ 0.008 %, turbulent transition ≤ 0.026 %. 4 ms would also pass (≤ 0.197 %). Before the F04(a)
   wind fix the same comparison gave +1.4 to +5.1 % (turbulent), −0.4 to −9.9 % (gust) and ±1.3 to 6.3 %
   (landing), because the turbulence realisation itself changed with dt.
2. **Extrema are stable at 2 ms** for min bus voltage, peak current, rotor speed, body rates, load factor,
   transition altitude loss/gain, touchdown speed (≤ 0.008 m/s) and tilt (≤ 0.17°), hover and cruise power,
   gust-hold error, with these exceptions (bold in the tables):
   - *Quadplane hover gust, min bus voltage and peak battery current*: −0.103 V and +2.4 % at 2 ms (tolerances
     0.05 V and 2 %), −0.338 V and +7.8 % at 1 ms (133.7 A at 0.5 ms, 144 A at 1 ms). The error grows from 2 to
     1 ms, so this is not truncation error converging: the current peak is a short transient whose height
     depends on where a controller event falls, and the 0.5 ms and 1 ms runs land on different sides of it
     (the `perturb` probe does not move it, so it is not ill-conditioning of the loop either). Mission energy
     of the same runs agrees to 0.06 %. Peak current is not itself gated (the operational limit is time above
     the continuous rating, `RESULT_LIMITS.battOverCurrentS`), but a margin on the peak value or on the
     minimum voltage of this case should allow ±0.35 V / ±8 %.
   - *Tailsitter calm transition, max rotor speed*: +2.9 % at 4 ms and at 1 ms, −0.01 % at 2 ms, −2.0 % with
     the rotor table ×2: a transient rpm peak whose size is set by event timing (not monotone in dt); mission
     energy and steady powers of the same runs agree to ≤ 0.03 %. Rotor speed is not gated.
   - *Peak gear normal force* after touchdown: within 5 % at 2 ms in every case (largest −2.3 %, tilt-2p2 hover
     gust); at 4 ms the same case is +12.4 % (touchdown tilt −0.61°). In isolation the contact model converges
     to −0.6 to −2.1 % at 2 ms (up to ±4.1 % at 4 ms): the Kelvin–Voigt force jumps to c·ṗen inside a step, so
     the local error of the contact step is first order. Peak gear load is not gated by any requirement; gate it
     only with event localisation (open items) or with a 2 % tolerance at 1 ms.
   - *Tailsitter spurious body rates on hard contact* (unchanged): a level drop should produce no rotation, but at
     1.5 m/s sink the tailsitter shows 6.9 °/s at 4 ms and 2.4 °/s at 2 ms (0.05 °/s at the reference). The
     regularised ground friction (stiffness μ·N/v_reg) is integrated explicitly; with the tailsitter's wide
     gear (m·r̄²/I ≈ 3.1) and N ≈ 5.3 mg at impact the RK4 stability limit
     dt·(μg/v_reg)·(N/mg)·max(1, m·r̄²/I) < 2.785 is exceeded at 2 ms. The other designs stay at the reference
     value. Mission touchdowns (N ≲ 1.5 mg) are inside the limit.
3. **Resolution.** Rotor table ×2 moves mission energy by ≤ 0.05 % except the tilt-2p2 hover gust (+0.18 %);
   BEMT quadrature ×2 by ≤ 0.03 % except the same case (+0.16 %); wing/tail strips ×2 by ≤ 0.075 % (tailsitter
   turbulent transition). The flown steady cruise power moves by ≤ +0.13 % with table ×2 (tailsitter calm). The
   +2.2 % strip-count bifurcation of the tilt-2p2 hover-gust landing reported on the earlier tree is gone
   (+0.07 % now). Two peak values react to the strip count: quadplane calm, strips ×2, peak current −2.4 % and
   min bus voltage +0.12 V at lift-off (lift-rotor wash on the wing strips in ground effect; it was +3.3 % on
   the earlier tree), and tailsitter turbulent transition, strips ×2, min bus voltage +0.056 V and max rotor
   speed +0.8 %; mission energy of both is unchanged within 0.08 %.
4. **Numerical error is far below the physical scatter.** Over 5 turbulence seeds the mission energy varies by
   0.8–6.5 % (σ), and every paired design difference keeps its sign over all 5 seeds: tilt-2p2 − quadplane
   +0.82 ± 0.58 Wh (turbulent transition, smallest seed +0.09 Wh), +3.35 ± 0.70 Wh (hover gust), +0.52 ± 0.09 Wh
   (hop); tilt-2p2 − tailsitter-quad +4.6 / +7.1 / +0.9 Wh; quadplane − tailsitter-quad +3.8 / +3.8 / +0.4 Wh.
   Design comparisons must quote this seed scatter, not the 0.01–0.15 % discretisation error.
5. **The closed loop is well conditioned**: +1 µK ambient temperature changes mission energy by ≤ 1.1·10⁻⁵ %
   (quadplane turbulent transition) and by ≤ 1.3·10⁻⁶ % in the other 11 cases; no other metric moves at print
   resolution. (On the earlier tree the same probe moved energy by up to 0.093 % through a discrete controller
   event.)
6. **Rotor tables (F10).** 13 unique tables (25 935 nodes, 414 960 annuli): every annulus converged to the
   10⁻¹¹ residual tolerance, none needed the unbracketed fallback, 4.4 evaluations per annulus on average
   (≤ 26), and multi-start solves agree to 4.2·10⁻¹¹ (unique root). The table interpolation, not the solver, is
   the dominant error: in the operating region the lookup differs from a direct solve by ≤ 1.39 % CT0 / 1.12 %
   CQ0 (0.06–0.13 % with grid ×2), over the whole grid by ≤ 4.5 % CT0 / 9.8 % CQ0 (windmill / turbine state,
   which no mission reaches). The cruise-band refinement of the λc grid (95 instead of 72 λc nodes, made for
   F10 on the earlier tree) removed a bias of up to 0.20 % in CT and 0.27 % in CQ/CT^1.5 towards less power;
   Richardson extrapolation from grids ×1/×2/×4 put the remaining cruise-power bias at ~0.06 / 0.04 / 0.09 %
   (tilt-2p2 / quadplane / tailsitter-quad). `rotorAero` returns per-evaluation validity flags (`validFlags`,
   `offTable`, `vrs`, `negThrust`, `solverFlag`, `tableWeight`, `stallFrac`, `revFrac`, `foldFrac`,
   `tipMach`) that the simulator counts as model-domain exposure.
7. **Reproducibility (F29, G6): fixed.** Two fresh simulator instances, a simulator reused after `reset()`
   (tilt-2p2 hover gust, quadplane calm), and inline vs 1 vs 2 worker threads all give bit-identical results.
   `Simulator.reset()` now rebuilds the flight controller and clears the vertical-speed filter (`_vf`), and
   `tests/convergence.test.js` holds the reset check as a regular regression test (it was a `todo` on the
   earlier tree, where the reused simulator differed by 0.0115 Wh). The sensor model draws a fixed block of
   8 + nR normals at every sensor tick whatever the state (G6), so the random stream is a function of the tick
   count alone; the per-tick re-seeding of this study is kept only as a belt-and-braces matched-input device.

<!-- BEGIN GENERATED (scripts/convergence.js) -->
Generated 2026-12-23T17:35:54.737Z by `node scripts/convergence.js --workers 2` — commit 19ed725a21 + 25 uncommitted src/scripts file(s), source hash 82db516f4d7fd8b4, Node v22.23.5, 740 s wall. Controller 250 Hz in every run; simulator seed 1; sensor stream re-seeded per controller tick (matched inputs).

### Physics time step (matched inputs, controller 250 Hz)

Mission-energy difference against the 0.5 ms solution (tolerance 0.25 %):

| case | design | E @ 0.5 ms (Wh) | 4 ms | 2 ms | 1 ms |
|---|---|---:|---:|---:|---:|
| calm | tilt-2p2 | 22.823 | +0.005 % | +0.007 % | +0.006 % |
| calm | quadplane | 22.041 | −0.016 % | +0.008 % | −0.021 % |
| calm | tailsitter-quad | 20.139 | +0.032 % | +0.005 % | +0.031 % |
| turb | tilt-2p2 | 25.094 | −0.023 % | +0.006 % | −0.007 % |
| turb | quadplane | 24.229 | −0.026 % | +0.003 % | −0.022 % |
| turb | tailsitter-quad | 20.883 | +0.002 % | +0.026 % | +0.025 % |
| gust | tilt-2p2 | 26.898 | +0.026 % | −0.005 % | +0.102 % |
| gust | quadplane | 24.265 | +0.004 % | −0.060 % | −0.003 % |
| gust | tailsitter-quad | 18.533 | +0.009 % | −0.001 % | +0.005 % |
| land | tilt-2p2 | 4.052 | +0.102 % | +0.104 % | −0.034 % |
| land | quadplane | 3.525 | −0.197 % | −0.147 % | −0.011 % |
| land | tailsitter-quad | 3.175 | +0.049 % | +0.008 % | −0.037 % |

Physics cost (stepOnce wall time per simulated second, this machine, shared):

| dt | tilt-2p2 | quadplane | tailsitter-quad |
|---|---:|---:|---:|
| 4 ms | 0.0658 s/s | 0.0583 s/s | 0.0555 s/s |
| 2 ms | 0.0801 s/s | 0.0619 s/s | 0.0635 s/s |
| 1 ms | 0.1389 s/s | 0.0997 s/s | 0.1031 s/s |
| 0.5 ms | 0.3773 s/s | 0.3429 s/s | 0.2711 s/s |

#### calm: calm transition-test (30 s cruise, mission sensors)

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 22.823 Wh | 0.25 % | +0.005 % | +0.007 % | +0.006 % | 0.4 |
| tilt-2p2 | min bus voltage (physics rate) | 20.425 V | 0.050 | +0.000 | +0.000 | +0.000 | 1.1 |
| tilt-2p2 | peak battery current (physics rate) | 135.86 A | 2.00 % | −0.000 % | −0.000 % | −0.000 % | 1.1 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 20.424 V | 0.050 | +0.001 | +0.001 | +0.001 | 1.1 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 135.89 A | 2.00 % | −0.025 % | −0.025 % | −0.025 % | 1.1 |
| tilt-2p2 | max rotor speed (physics rate) | 5336 rpm | 0.50 % | +0.071 % | +0.009 % | +0.074 % | -0.1 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 47.4 °/s | 5.0 | +0.0 | +0.0 | −0.0 | -1.1 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.370 g | 0.050 | +0.000 | +0.000 | +0.000 | -2.3 |
| tilt-2p2 | front transition altitude loss | 0.146 m | 0.100 | −0.002 | +0.000 | −0.002 | -0.2 |
| tilt-2p2 | front transition altitude gain | 0.003 m | 0.100 | +0.000 | −0.000 | +0.000 | -0.0 |
| tilt-2p2 | back transition altitude loss | 0.277 m | 0.100 | +0.000 | +0.000 | +0.000 | 4.2 |
| tilt-2p2 | back transition altitude gain | 0.115 m | 0.100 | −0.002 | −0.003 | +0.000 | -3.3 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.582 m/s | 0.050 | −0.002 | −0.008 | −0.000 | -0.5 |
| tilt-2p2 | touchdown tilt (first contact) | 0.57 ° | 0.50 | −0.00 | −0.01 | −0.00 | -0.2 |
| tilt-2p2 | peak gear normal force after touchdown | 132.9 N | 5.00 % | −2.842 % | −0.826 % | +0.289 % | 0.9 |
| tilt-2p2 | ground slide after touchdown | 0.002 m | 0.050 | −0.000 | −0.000 | −0.000 | -0.6 |
| tilt-2p2 | steady hover power | 1115.6 W | 0.50 % | −0.005 % | +0.000 % | −0.005 % | -0.1 |
| tilt-2p2 | steady cruise power | 227.2 W | 0.50 % | +0.029 % | +0.000 % | +0.030 % | -0.1 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.370 g | 0.050 | −0.000 | +0.000 | −0.000 | 2.1 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.562 m/s | 0.050 | +0.017 | −0.006 | +0.015 | 0.1 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 22.041 Wh | 0.25 % | −0.016 % | +0.008 % | −0.021 % | -0.3 |
| quadplane | min bus voltage (physics rate) | 20.004 V | 0.050 | +0.000 | −0.000 | +0.000 | 3.8 |
| quadplane | peak battery current (physics rate) | 148.18 A | 2.00 % | −0.000 % | +0.000 % | −0.000 % | 3.6 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 20.004 V | 0.050 | −0.000 | −0.000 | −0.000 | 2.9 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 148.18 A | 2.00 % | +0.000 % | +0.000 % | +0.000 % | 2.9 |
| quadplane | max rotor speed (physics rate) | 7928 rpm | 0.50 % | +0.001 % | −0.000 % | +0.001 % | -0.1 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 36.0 °/s | 5.0 | +0.0 | +0.0 | +0.0 | 0.2 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.383 g | 0.050 | +0.000 | +0.000 | +0.000 | 2.3 |
| quadplane | front transition altitude loss | 0.083 m | 0.100 | +0.000 | +0.000 | +0.000 | 0.0 |
| quadplane | front transition altitude gain | 0.003 m | 0.100 | −0.000 | +0.000 | −0.000 | -0.0 |
| quadplane | back transition altitude loss | 0.387 m | 0.100 | +0.001 | +0.000 | −0.000 | 3.8 |
| quadplane | back transition altitude gain | 0.069 m | 0.100 | +0.000 | +0.000 | −0.000 | 1.2 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.551 m/s | 0.050 | −0.044 | +0.001 | +0.001 | 6.9 |
| quadplane | touchdown tilt (first contact) | 0.04 ° | 0.50 | −0.00 | +0.00 | +0.00 | 2.2 |
| quadplane | peak gear normal force after touchdown | 134.5 N | 5.00 % | −2.190 % | −0.862 % | −0.306 % | 1.3 |
| quadplane | ground slide after touchdown | 0.001 m | 0.050 | −0.000 | −0.000 | −0.000 | 2.0 |
| quadplane | steady hover power | 1060.4 W | 0.50 % | −0.014 % | −0.000 % | −0.014 % | 0.0 |
| quadplane | steady cruise power | 229.7 W | 0.50 % | −0.011 % | −0.001 % | −0.011 % | -0.0 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.383 g | 0.050 | −0.000 | −0.000 | −0.000 | 1.3 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.521 m/s | 0.050 | −0.014 | +0.006 | −0.017 | -0.2 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 20.139 Wh | 0.25 % | +0.032 % | +0.005 % | +0.031 % | 0.1 |
| tailsitter-quad | min bus voltage (physics rate) | 21.199 V | 0.050 | +0.003 | +0.000 | +0.000 | 3.8 |
| tailsitter-quad | peak battery current (physics rate) | 113.29 A | 2.00 % | −0.066 % | −0.005 % | −0.000 % | 3.8 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 21.199 V | 0.050 | +0.003 | +0.000 | +0.000 | 3.8 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 113.29 A | 2.00 % | −0.066 % | −0.005 % | −0.000 % | 3.8 |
| tailsitter-quad | max rotor speed (physics rate) | 4752 rpm | 0.50 % | **+2.862 %** | −0.009 % | **+2.913 %** | -0.0 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 128.3 °/s | 6.4 | −0.3 | −0.0 | −0.3 | -0.0 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.693 g | 0.050 | −0.000 | −0.000 | −0.000 | 0.6 |
| tailsitter-quad | front transition altitude loss | 0.118 m | 0.100 | −0.003 | +0.000 | −0.003 | 0.0 |
| tailsitter-quad | front transition altitude gain | 0.338 m | 0.100 | +0.000 | +0.000 | +0.000 | 0.0 |
| tailsitter-quad | back transition altitude loss | 0.622 m | 0.100 | +0.000 | −0.000 | +0.000 | 0.0 |
| tailsitter-quad | back transition altitude gain | 0.785 m | 0.100 | +0.002 | −0.000 | +0.002 | 0.0 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.551 m/s | 0.050 | −0.013 | +0.000 | +0.001 | 4.3 |
| tailsitter-quad | touchdown tilt (first contact) | 0.82 ° | 0.50 | −0.02 | −0.01 | −0.01 | 1.5 |
| tailsitter-quad | peak gear normal force after touchdown | 103.3 N | 5.00 % | −0.512 % | +0.200 % | +0.393 % | 1.9 |
| tailsitter-quad | ground slide after touchdown | 0.002 m | 0.050 | −0.000 | −0.000 | −0.000 | -1.0 |
| tailsitter-quad | steady hover power | 985.0 W | 0.50 % | +0.004 % | −0.000 % | +0.004 % | -0.0 |
| tailsitter-quad | steady cruise power | 245.7 W | 0.50 % | +0.005 % | +0.000 % | +0.006 % | -0.0 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.693 g | 0.050 | −0.000 | −0.000 | −0.000 | 0.6 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.549 m/s | 0.050 | −0.011 | +0.002 | −0.010 | 0.1 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

#### turb: transition-test in 6.5 m/s from 180° + Dryden (W20 = 6.5 m/s, seed 13), mission sensors

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 25.094 Wh | 0.25 % | −0.023 % | +0.006 % | −0.007 % | 1.2 |
| tilt-2p2 | min bus voltage (physics rate) | 20.984 V | 0.050 | −0.039 | −0.003 | −0.002 | 4.4 |
| tilt-2p2 | peak battery current (physics rate) | 119.52 A | 2.00 % | +0.953 % | +0.079 % | +0.038 % | 4.4 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 20.984 V | 0.050 | −0.039 | −0.003 | −0.002 | 4.4 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 119.52 A | 2.00 % | +0.954 % | +0.079 % | +0.039 % | 4.4 |
| tilt-2p2 | max rotor speed (physics rate) | 6131 rpm | 0.50 % | +0.018 % | +0.039 % | +0.009 % | -0.5 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 59.4 °/s | 5.0 | −0.0 | +0.0 | +0.0 | -2.7 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.547 g | 0.050 | −0.016 | −0.001 | −0.000 | 4.3 |
| tilt-2p2 | front transition altitude loss | 0.157 m | 0.100 | −0.000 | −0.000 | −0.000 | 2.4 |
| tilt-2p2 | front transition altitude gain | 0.093 m | 0.100 | −0.001 | −0.000 | +0.000 | 0.7 |
| tilt-2p2 | back transition altitude loss | 0.309 m | 0.100 | +0.000 | −0.000 | +0.001 | -2.5 |
| tilt-2p2 | back transition altitude gain | 0.370 m | 0.100 | +0.001 | +0.001 | +0.000 | -1.5 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.618 m/s | 0.050 | −0.011 | +0.002 | +0.000 | 3.2 |
| tilt-2p2 | touchdown tilt (first contact) | 3.03 ° | 0.50 | −0.01 | −0.02 | −0.01 | 0.5 |
| tilt-2p2 | peak gear normal force after touchdown | 125.4 N | 5.00 % | −3.905 % | −1.553 % | −0.971 % | 2.0 |
| tilt-2p2 | ground slide after touchdown | 0.016 m | 0.050 | −0.000 | −0.000 | −0.000 | 2.2 |
| tilt-2p2 | steady hover power | 1235.7 W | 0.50 % | −0.017 % | +0.003 % | −0.001 % | 2.2 |
| tilt-2p2 | steady cruise power | 225.3 W | 0.50 % | −0.005 % | +0.003 % | +0.009 % | 0.7 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.542 g | 0.050 | −0.010 | −0.017 | −0.006 | -0.7 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.617 m/s | 0.050 | −0.010 | −0.003 | −0.004 | 2.3 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 24.229 Wh | 0.25 % | −0.026 % | +0.003 % | −0.022 % | 0.2 |
| quadplane | min bus voltage (physics rate) | 20.262 V | 0.050 | +0.018 | −0.008 | −0.002 | 2.0 |
| quadplane | peak battery current (physics rate) | 140.63 A | 2.00 % | −0.373 % | +0.173 % | +0.037 % | 2.0 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 20.262 V | 0.050 | −0.006 | −0.008 | −0.002 | -1.6 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 140.63 A | 2.00 % | +0.127 % | +0.173 % | +0.037 % | -1.6 |
| quadplane | max rotor speed (physics rate) | 8130 rpm | 0.50 % | +0.019 % | +0.001 % | +0.022 % | -0.2 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 34.8 °/s | 5.0 | −0.0 | +0.0 | −0.0 | 0.8 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.470 g | 0.050 | −0.009 | +0.007 | −0.004 | 0.5 |
| quadplane | front transition altitude loss | 0.121 m | 0.100 | +0.000 | +0.000 | +0.000 | 0.0 |
| quadplane | front transition altitude gain | 0.004 m | 0.100 | −0.000 | +0.000 | −0.000 | 0.4 |
| quadplane | back transition altitude loss | 0.290 m | 0.100 | +0.001 | +0.000 | −0.001 | 0.6 |
| quadplane | back transition altitude gain | 0.531 m | 0.100 | +0.001 | +0.000 | +0.003 | -1.2 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.542 m/s | 0.050 | −0.002 | +0.003 | −0.009 | -1.2 |
| quadplane | touchdown tilt (first contact) | 2.17 ° | 0.50 | −0.00 | −0.03 | +0.02 | -1.0 |
| quadplane | peak gear normal force after touchdown | 99.1 N | 5.00 % | −1.855 % | −0.417 % | −3.015 % | -0.9 |
| quadplane | ground slide after touchdown | 0.003 m | 0.050 | −0.000 | −0.000 | −0.000 | 0.6 |
| quadplane | steady hover power | 1246.0 W | 0.50 % | −0.019 % | +0.007 % | −0.011 % | 0.5 |
| quadplane | steady cruise power | 227.3 W | 0.50 % | +0.048 % | +0.001 % | +0.089 % | -0.9 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.459 g | 0.050 | +0.003 | +0.014 | +0.004 | 0.2 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.534 m/s | 0.050 | +0.005 | +0.005 | −0.010 | -3.9 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 20.883 Wh | 0.25 % | +0.002 % | +0.026 % | +0.025 % | 5.0 |
| tailsitter-quad | min bus voltage (physics rate) | 21.778 V | 0.050 | −0.004 | −0.001 | +0.000 | 1.3 |
| tailsitter-quad | peak battery current (physics rate) | 96.39 A | 2.00 % | +0.123 % | +0.031 % | −0.007 % | 1.3 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 21.778 V | 0.050 | −0.004 | −0.001 | +0.000 | 1.3 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 96.39 A | 2.00 % | +0.123 % | +0.031 % | −0.007 % | 1.3 |
| tailsitter-quad | max rotor speed (physics rate) | 4978 rpm | 0.50 % | +0.013 % | +0.002 % | +0.001 % | 4.8 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 199.1 °/s | 10.0 | +0.0 | −0.3 | −0.3 | 5.1 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.658 g | 0.050 | +0.003 | +0.003 | +0.002 | -0.9 |
| tailsitter-quad | front transition altitude loss | 0.306 m | 0.100 | +0.002 | −0.000 | +0.000 | 2.6 |
| tailsitter-quad | front transition altitude gain | 0.148 m | 0.100 | +0.000 | −0.000 | −0.000 | 2.3 |
| tailsitter-quad | back transition altitude loss | 1.879 m | 0.100 | +0.008 | +0.001 | −0.002 | 1.6 |
| tailsitter-quad | back transition altitude gain | 0.755 m | 0.100 | −0.019 | +0.006 | −0.002 | 1.7 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.632 m/s | 0.050 | −0.016 | −0.002 | +0.000 | 3.2 |
| tailsitter-quad | touchdown tilt (first contact) | 4.18 ° | 0.50 | −0.01 | +0.00 | +0.01 | 1.8 |
| tailsitter-quad | peak gear normal force after touchdown | 79.7 N | 5.00 % | +0.521 % | +0.451 % | +0.797 % | -2.3 |
| tailsitter-quad | ground slide after touchdown | 0.019 m | 0.050 | +0.000 | +0.000 | +0.000 | 2.3 |
| tailsitter-quad | steady hover power | 887.8 W | 0.50 % | +0.008 % | −0.003 % | −0.000 % | 2.2 |
| tailsitter-quad | steady cruise power | 227.9 W | 0.50 % | −0.024 % | −0.036 % | −0.036 % | 5.2 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.641 g | 0.050 | +0.021 | +0.006 | +0.003 | 1.9 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.614 m/s | 0.050 | +0.001 | +0.016 | +0.017 | 3.2 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

#### gust: hover-gust: 40 s hold in 6.5 m/s from 90° + Dryden + 3.5 m/s 1-cos gust (validate.js "gust"), realistic sensors

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 26.898 Wh | 0.25 % | +0.026 % | −0.005 % | +0.102 % | -1.8 |
| tilt-2p2 | min bus voltage (physics rate) | 19.303 V | 0.050 | +0.007 | +0.004 | +0.003 | 0.9 |
| tilt-2p2 | peak battery current (physics rate) | 171.36 A | 2.00 % | −0.127 % | −0.079 % | −0.049 % | 0.7 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 19.303 V | 0.050 | +0.007 | +0.004 | +0.003 | 0.9 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 171.36 A | 2.00 % | −0.127 % | −0.079 % | −0.049 % | 0.7 |
| tilt-2p2 | max rotor speed (physics rate) | 6598 rpm | 0.50 % | −0.006 % | −0.000 % | −0.002 % | 1.8 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 84.3 °/s | 5.0 | +1.7 | −1.1 | −0.7 | 2.8 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.484 g | 0.050 | +0.002 | −0.005 | −0.004 | 2.0 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.583 m/s | 0.050 | −0.011 | −0.001 | −0.004 | 1.8 |
| tilt-2p2 | touchdown tilt (first contact) | 1.66 ° | 0.50 | **−0.61** | +0.00 | −0.09 | 2.7 |
| tilt-2p2 | peak gear normal force after touchdown | 105.4 N | 5.00 % | **+12.411 %** | −2.322 % | +2.247 % | 1.7 |
| tilt-2p2 | ground slide after touchdown | 0.003 m | 0.050 | −0.001 | +0.000 | −0.000 | 0.8 |
| tilt-2p2 | gust-hold max error | 0.931 m | 0.100 | −0.018 | −0.003 | +0.002 | 1.6 |
| tilt-2p2 | steady hover power | 1559.8 W | 0.50 % | +0.006 % | +0.000 % | +0.001 % | 4.3 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.484 g | 0.050 | +0.002 | −0.005 | −0.004 | 2.0 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.575 m/s | 0.050 | −0.003 | +0.008 | −0.006 | -0.4 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 24.265 Wh | 0.25 % | +0.004 % | −0.060 % | −0.003 % | 0.2 |
| quadplane | min bus voltage (physics rate) | 20.501 V | 0.050 | **−0.060** | **−0.103** | **−0.338** | -2.5 |
| quadplane | peak battery current (physics rate) | 133.72 A | 2.00 % | +1.382 % | **+2.375 %** | **+7.824 %** | -2.5 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 20.500 V | 0.050 | **−0.059** | **−0.102** | **−0.338** | -2.5 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 133.74 A | 2.00 % | +1.364 % | **+2.356 %** | **+7.804 %** | -2.5 |
| quadplane | max rotor speed (physics rate) | 7104 rpm | 0.50 % | −0.006 % | −0.013 % | −0.006 % | -0.1 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 80.4 °/s | 5.0 | −0.3 | −0.8 | −0.4 | 0.5 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.593 g | 0.050 | +0.010 | −0.039 | −0.008 | 0.7 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.630 m/s | 0.050 | −0.019 | −0.005 | +0.001 | 1.4 |
| quadplane | touchdown tilt (first contact) | 0.85 ° | 0.50 | −0.11 | −0.17 | −0.04 | -1.1 |
| quadplane | peak gear normal force after touchdown | 141.3 N | 5.00 % | +0.394 % | −0.012 % | +0.015 % | 3.9 |
| quadplane | ground slide after touchdown | 0.006 m | 0.050 | −0.001 | −0.001 | −0.000 | -5.9 |
| quadplane | gust-hold max error | 0.594 m | 0.100 | +0.010 | −0.000 | +0.000 | 4.7 |
| quadplane | steady hover power | 1435.2 W | 0.50 % | +0.012 % | +0.004 % | +0.007 % | 1.5 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.576 g | 0.050 | +0.027 | −0.029 | −0.004 | 1.2 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.619 m/s | 0.050 | −0.008 | −0.005 | −0.005 | 4.6 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 18.533 Wh | 0.25 % | +0.009 % | −0.001 % | +0.005 % | 0.9 |
| tailsitter-quad | min bus voltage (physics rate) | 21.092 V | 0.050 | −0.004 | +0.008 | +0.002 | 1.1 |
| tailsitter-quad | peak battery current (physics rate) | 116.36 A | 2.00 % | +0.104 % | −0.192 % | −0.056 % | 1.1 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 21.092 V | 0.050 | −0.004 | +0.008 | +0.002 | 1.1 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 116.36 A | 2.00 % | +0.104 % | −0.192 % | −0.056 % | 1.1 |
| tailsitter-quad | max rotor speed (physics rate) | 4767 rpm | 0.50 % | −0.038 % | −0.023 % | −0.004 % | -0.4 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 37.6 °/s | 5.0 | +0.3 | −0.0 | −0.0 | 3.2 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.384 g | 0.050 | +0.000 | +0.001 | −0.000 | -1.6 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.607 m/s | 0.050 | −0.004 | −0.008 | −0.001 | -0.9 |
| tailsitter-quad | touchdown tilt (first contact) | 6.13 ° | 0.50 | +0.00 | −0.00 | +0.00 | 0.0 |
| tailsitter-quad | peak gear normal force after touchdown | 76.7 N | 5.00 % | −3.290 % | −1.214 % | −0.771 % | 2.2 |
| tailsitter-quad | ground slide after touchdown | 0.050 m | 0.050 | −0.000 | −0.000 | −0.000 | 3.3 |
| tailsitter-quad | gust-hold max error | 0.713 m | 0.100 | −0.001 | −0.001 | −0.000 | 0.6 |
| tailsitter-quad | steady hover power | 943.0 W | 0.50 % | +0.000 % | +0.001 % | −0.001 % | -4.4 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.383 g | 0.050 | +0.001 | −0.001 | −0.000 | 2.2 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.604 m/s | 0.050 | −0.002 | −0.005 | −0.003 | 1.0 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

#### land: contact-heavy: 4 m hop (take-off, 3 s hover, landing) in 6.5 m/s crosswind + Dryden, then 3 s on the gear, realistic sensors

| design | metric | value @ 0.5 ms | tol | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | order p |
|---|---|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | mission energy | 4.052 Wh | 0.25 % | +0.102 % | +0.104 % | −0.034 % | -6.4 |
| tilt-2p2 | min bus voltage (physics rate) | 21.449 V | 0.050 | −0.001 | −0.002 | −0.001 | -0.3 |
| tilt-2p2 | peak battery current (physics rate) | 105.89 A | 2.00 % | +0.033 % | +0.060 % | +0.026 % | -0.3 |
| tilt-2p2 | min loaded pack voltage (summary.battery, RK4 stages) | 21.449 V | 0.050 | −0.001 | −0.002 | −0.001 | -0.3 |
| tilt-2p2 | peak pack current (summary.battery, RK4 stages) | 105.89 A | 2.00 % | +0.033 % | +0.060 % | +0.026 % | -0.3 |
| tilt-2p2 | max rotor speed (physics rate) | 6290 rpm | 0.50 % | +0.003 % | −0.003 % | −0.001 % | 1.2 |
| tilt-2p2 | peak body rate max|p,q,r| (physics rate) | 43.0 °/s | 5.0 | +0.4 | −0.2 | −0.7 | 0.3 |
| tilt-2p2 | peak airborne load |f|/g (physics rate) | 1.319 g | 0.050 | +0.000 | +0.001 | +0.000 | -0.3 |
| tilt-2p2 | touchdown speed |v| (first contact, physics rate) | 0.753 m/s | 0.050 | −0.018 | −0.005 | −0.005 | 4.8 |
| tilt-2p2 | touchdown tilt (first contact) | 2.16 ° | 0.50 | +0.10 | +0.05 | −0.06 | -1.0 |
| tilt-2p2 | peak gear normal force after touchdown | 140.3 N | 5.00 % | +0.706 % | −1.889 % | +0.223 % | 0.3 |
| tilt-2p2 | ground slide after touchdown | 0.013 m | 0.050 | −0.000 | −0.000 | −0.000 | 3.6 |
| tilt-2p2 | steady hover power | 1335.7 W | 0.50 % | +0.006 % | +0.010 % | +0.002 % | -0.9 |
| tilt-2p2 | peak airborne load (summary, 250 Hz) (info) | 1.319 g | 0.050 | −0.001 | +0.001 | +0.000 | 1.9 |
| tilt-2p2 | touchdown speed (summary, 250 Hz) (info) | 0.750 m/s | 0.050 | −0.016 | −0.003 | −0.007 | 1.5 |
| tilt-2p2 | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| quadplane | mission energy | 3.525 Wh | 0.25 % | −0.197 % | −0.147 % | −0.011 % | -1.4 |
| quadplane | min bus voltage (physics rate) | 21.232 V | 0.050 | −0.015 | −0.010 | −0.004 | -0.3 |
| quadplane | peak battery current (physics rate) | 112.24 A | 2.00 % | +0.402 % | +0.267 % | +0.099 % | -0.3 |
| quadplane | min loaded pack voltage (summary.battery, RK4 stages) | 21.232 V | 0.050 | −0.015 | −0.010 | −0.004 | -0.3 |
| quadplane | peak pack current (summary.battery, RK4 stages) | 112.24 A | 2.00 % | +0.402 % | +0.267 % | +0.099 % | -0.3 |
| quadplane | max rotor speed (physics rate) | 6668 rpm | 0.50 % | +0.010 % | +0.002 % | +0.001 % | 3.0 |
| quadplane | peak body rate max|p,q,r| (physics rate) | 34.9 °/s | 5.0 | −1.3 | −1.5 | +0.4 | -3.3 |
| quadplane | peak airborne load |f|/g (physics rate) | 1.331 g | 0.050 | −0.001 | +0.000 | −0.001 | 0.3 |
| quadplane | touchdown speed |v| (first contact, physics rate) | 0.706 m/s | 0.050 | −0.009 | −0.000 | −0.006 | 0.7 |
| quadplane | touchdown tilt (first contact) | 1.71 ° | 0.50 | −0.03 | −0.03 | +0.00 | -3.0 |
| quadplane | peak gear normal force after touchdown | 144.0 N | 5.00 % | −2.316 % | −1.506 % | −1.157 % | 1.2 |
| quadplane | ground slide after touchdown | 0.016 m | 0.050 | −0.001 | −0.001 | +0.000 | -2.2 |
| quadplane | steady hover power | 1025.6 W | 0.50 % | +0.020 % | +0.025 % | −0.004 % | -2.6 |
| quadplane | peak airborne load (summary, 250 Hz) (info) | 1.329 g | 0.050 | −0.004 | +0.002 | +0.001 | 2.4 |
| quadplane | touchdown speed (summary, 250 Hz) (info) | 0.701 m/s | 0.050 | −0.004 | −0.006 | −0.011 | -1.3 |
| quadplane | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |
| tailsitter-quad | mission energy | 3.175 Wh | 0.25 % | +0.049 % | +0.008 % | −0.037 % | -0.2 |
| tailsitter-quad | min bus voltage (physics rate) | 21.534 V | 0.050 | −0.008 | −0.001 | −0.000 | 2.7 |
| tailsitter-quad | peak battery current (physics rate) | 103.42 A | 2.00 % | +0.237 % | +0.038 % | +0.008 % | 2.7 |
| tailsitter-quad | min loaded pack voltage (summary.battery, RK4 stages) | 21.534 V | 0.050 | −0.008 | −0.001 | −0.000 | 2.7 |
| tailsitter-quad | peak pack current (summary.battery, RK4 stages) | 103.42 A | 2.00 % | +0.237 % | +0.038 % | +0.008 % | 2.7 |
| tailsitter-quad | max rotor speed (physics rate) | 4497 rpm | 0.50 % | +0.021 % | +0.019 % | +0.004 % | -2.4 |
| tailsitter-quad | peak body rate max|p,q,r| (physics rate) | 48.1 °/s | 5.0 | +0.1 | −0.0 | −0.2 | -1.1 |
| tailsitter-quad | peak airborne load |f|/g (physics rate) | 1.394 g | 0.050 | +0.000 | −0.001 | −0.000 | 1.2 |
| tailsitter-quad | touchdown speed |v| (first contact, physics rate) | 0.709 m/s | 0.050 | −0.015 | +0.001 | +0.001 | 4.9 |
| tailsitter-quad | touchdown tilt (first contact) | 8.66 ° | 0.50 | −0.04 | +0.01 | +0.01 | 2.7 |
| tailsitter-quad | peak gear normal force after touchdown | 88.1 N | 5.00 % | +0.598 % | −0.042 % | −0.701 % | -0.0 |
| tailsitter-quad | ground slide after touchdown | 0.074 m | 0.050 | +0.000 | +0.000 | +0.000 | -2.4 |
| tailsitter-quad | steady hover power | 905.6 W | 0.50 % | +0.002 % | +0.008 % | −0.002 % | -0.7 |
| tailsitter-quad | peak airborne load (summary, 250 Hz) (info) | 1.394 g | 0.050 | +0.001 | −0.001 | −0.001 | 2.8 |
| tailsitter-quad | touchdown speed (summary, 250 Hz) (info) | 0.702 m/s | 0.050 | −0.007 | −0.002 | −0.002 | 3.7 |
| tailsitter-quad | status | 4 ms: finished; 2 ms: finished; 1 ms: finished; 0.5 ms: finished | |  |  |  | |

Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.

### Resolution refinement and conditioning probe at dt = 2 ms (difference variant − default)

Variants: `table2` = rotor table grid ×2 (λc and μ midpoints); `bemt2` = BEMT quadrature ×2 (32 radial × 24 half-azimuth stations); `strips2` = wing / rear wing / tail strips ×2; `strips4` = wing / rear wing / tail strips ×4 (optional, --variants); `perturb` = default dt and resolution, ambient temperature +1 µK (ρ −3.5·10⁻⁹ relative): conditioning probe. The `perturb` rows are the noise floor of the closed-loop mission: a metric that moves as much there as under a dt change is set by discrete controller events, not by truncation error.

| variant | case | design | mission energy (Wh) | min bus voltage (physics rate) (V) | peak battery current (physics rate) (A) | max rotor speed (physics rate) (rpm) | peak body rate max|p,q,r| (physics rate) (°/s) | peak airborne load |f|/g (physics rate) (g) | front transition altitude loss (m) | back transition altitude loss (m) | touchdown speed |v| (first contact, physics rate) (m/s) | peak gear normal force after touchdown (N) | gust-hold max error (m) | steady hover power (W) | steady cruise power (W) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| table2 | calm | tilt-2p2 | −0.017 % | +0.000 | −0.007 % | −0.048 % | +0.0 | −0.000 | −0.000 | +0.000 | +0.007 | −0.443 % | — | −0.002 % | +0.024 % |
| bemt2 | calm | tilt-2p2 | +0.014 % | −0.001 | +0.013 % | +0.010 % | −0.0 | +0.000 | +0.000 | −0.001 | +0.002 | +1.112 % | — | +0.016 % | +0.004 % |
| strips2 | calm | tilt-2p2 | −0.013 % | +0.000 | −0.000 % | −0.328 % | −0.1 | −0.000 | −0.005 | −0.001 | +0.002 | +0.784 % | — | +0.000 % | +0.030 % |
| perturb | calm | tilt-2p2 | +0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | −0.000 | +0.000 | −0.000 | −0.000 | +0.000 % | — | +0.000 % | −0.000 % |
| table2 | turb | tilt-2p2 | +0.006 % | −0.001 | +0.021 % | +0.027 % | −0.1 | +0.000 | −0.000 | +0.000 | +0.002 | +0.359 % | — | +0.008 % | +0.029 % |
| bemt2 | turb | tilt-2p2 | +0.015 % | −0.001 | +0.015 % | +0.009 % | +0.0 | −0.000 | +0.000 | +0.000 | −0.000 | +0.153 % | — | +0.017 % | +0.004 % |
| perturb | turb | tilt-2p2 | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | −0.000 | −0.000 | −0.000 | +0.000 % | — | +0.000 % | −0.000 % |
| strips2 | turb | tilt-2p2 | −0.012 % | +0.000 | −0.007 % | +0.017 % | −0.0 | +0.006 | −0.000 | +0.000 | +0.000 | −0.166 % | — | +0.001 % | +0.038 % |
| table2 | calm | quadplane | −0.018 % | +0.000 | −0.008 % | −0.041 % | −0.0 | −0.000 | +0.000 | +0.001 | −0.017 | +0.767 % | — | −0.002 % | +0.014 % |
| bemt2 | calm | quadplane | +0.012 % | −0.001 | +0.013 % | +0.004 % | +0.0 | −0.000 | +0.000 | −0.000 | −0.002 | −0.943 % | — | +0.015 % | +0.004 % |
| strips2 | calm | quadplane | +0.003 % | **+0.121** | **−2.376 %** | **+0.536 %** | +0.0 | −0.001 | +0.000 | −0.004 | −0.001 | −0.792 % | — | +0.003 % | +0.022 % |
| perturb | calm | quadplane | +0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | +0.000 | +0.000 | −0.000 | −0.000 | +0.000 % | — | +0.000 % | −0.000 % |
| table2 | turb | quadplane | +0.016 % | +0.000 | −0.009 % | −0.013 % | −0.0 | −0.000 | −0.000 | +0.001 | −0.005 | +1.332 % | — | +0.029 % | +0.018 % |
| bemt2 | turb | quadplane | +0.011 % | −0.001 | +0.013 % | +0.004 % | −0.0 | +0.000 | −0.000 | +0.000 | −0.008 | −0.844 % | — | +0.017 % | +0.004 % |
| perturb | turb | quadplane | −0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | −0.000 | +0.000 | +0.000 | +0.000 | −0.000 % | — | +0.000 % | −0.000 % |
| strips2 | turb | quadplane | −0.057 % | −0.000 | +0.000 % | −0.000 % | −0.0 | +0.000 | +0.000 | +0.003 | −0.002 | +0.633 % | — | +0.003 % | −0.067 % |
| table2 | calm | tailsitter-quad | −0.005 % | −0.002 | +0.045 % | **−1.971 %** | −0.0 | −0.001 | +0.001 | +0.001 | −0.006 | −0.183 % | — | −0.004 % | +0.128 % |
| bemt2 | calm | tailsitter-quad | +0.014 % | −0.001 | +0.014 % | +0.019 % | −0.0 | −0.000 | −0.000 | +0.001 | −0.000 | +0.300 % | — | +0.014 % | +0.005 % |
| perturb | calm | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | −0.000 % | +0.0 | −0.000 | −0.000 | +0.000 | +0.000 | −0.000 % | — | +0.000 % | −0.000 % |
| strips2 | calm | tailsitter-quad | −0.045 % | −0.005 | +0.140 % | −0.083 % | +1.0 | +0.000 | +0.001 | −0.001 | −0.005 | −1.009 % | — | −0.003 % | +0.002 % |
| table2 | turb | tailsitter-quad | +0.006 % | +0.000 | −0.008 % | −0.009 % | +0.0 | −0.000 | −0.000 | +0.002 | −0.007 | −0.672 % | — | +0.020 % | +0.081 % |
| bemt2 | turb | tailsitter-quad | +0.009 % | −0.001 | +0.031 % | +0.009 % | −0.6 | +0.000 | −0.000 | −0.006 | +0.002 | −0.268 % | — | +0.010 % | +0.005 % |
| perturb | turb | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | +0.000 | +0.000 | −0.000 | +0.000 % | — | +0.000 % | −0.000 % |
| strips2 | turb | tailsitter-quad | −0.075 % | **+0.056** | −1.697 % | **+0.786 %** | −3.6 | −0.002 | +0.001 | +0.002 | −0.006 | −2.894 % | — | +0.208 % | +0.050 % |
| table2 | gust | tilt-2p2 | +0.183 % | +0.001 | −0.014 % | −0.001 % | +0.0 | +0.000 | — | — | −0.000 | +3.316 % | +0.000 | +0.022 % | — |
| bemt2 | gust | tilt-2p2 | +0.158 % | −0.001 | +0.014 % | +0.011 % | −0.0 | −0.000 | — | — | −0.007 | +1.725 % | +0.000 | +0.017 % | — |
| perturb | gust | tilt-2p2 | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | — | — | +0.000 | −0.000 % | −0.000 | +0.000 % | — |
| strips2 | gust | tilt-2p2 | +0.071 % | +0.001 | −0.014 % | +0.002 % | +0.1 | −0.003 | — | — | −0.000 | +3.232 % | −0.000 | +0.001 % | — |
| table2 | gust | quadplane | +0.046 % | +0.001 | −0.031 % | −0.016 % | +0.1 | +0.006 | — | — | +0.002 | +0.534 % | +0.000 | +0.030 % | — |
| bemt2 | gust | quadplane | +0.023 % | −0.001 | +0.027 % | +0.011 % | +0.0 | +0.007 | — | — | −0.000 | +0.075 % | +0.000 | +0.016 % | — |
| strips2 | gust | quadplane | −0.002 % | +0.002 | −0.056 % | +0.003 % | −0.3 | −0.000 | — | — | +0.002 | −1.050 % | +0.000 | +0.003 % | — |
| perturb | gust | quadplane | −0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | −0.000 | — | — | +0.000 | −0.000 % | −0.000 | −0.000 % | — |
| table2 | gust | tailsitter-quad | −0.006 % | −0.003 | +0.065 % | −0.007 % | −0.0 | −0.000 | — | — | −0.000 | +0.158 % | +0.000 | −0.012 % | — |
| bemt2 | gust | tailsitter-quad | +0.015 % | +0.002 | −0.042 % | +0.011 % | −0.0 | −0.000 | — | — | −0.000 | −0.128 % | −0.000 | +0.014 % | — |
| perturb | gust | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | — | — | −0.000 | +0.000 % | −0.000 | +0.000 % | — |
| strips2 | gust | tailsitter-quad | +0.022 % | −0.000 | +0.003 % | +0.022 % | +0.1 | +0.000 | — | — | −0.000 | −0.471 % | +0.000 | +0.056 % | — |
| table2 | land | tilt-2p2 | +0.014 % | −0.002 | +0.054 % | +0.001 % | +0.7 | −0.000 | — | — | −0.000 | +1.073 % | — | +0.049 % | — |
| bemt2 | land | tilt-2p2 | +0.016 % | −0.001 | +0.020 % | +0.010 % | −0.0 | +0.000 | — | — | +0.000 | −0.019 % | — | +0.018 % | — |
| strips2 | land | tilt-2p2 | −0.011 % | +0.002 | −0.054 % | +0.001 % | +0.5 | −0.000 | — | — | +0.000 | +1.641 % | — | +0.003 % | — |
| perturb | land | tilt-2p2 | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | — | — | +0.000 | +0.000 % | — | +0.000 % | — |
| table2 | land | quadplane | −0.006 % | −0.003 | +0.077 % | −0.011 % | −0.6 | +0.000 | — | — | +0.000 | +0.354 % | — | +0.048 % | — |
| bemt2 | land | quadplane | +0.012 % | −0.001 | +0.031 % | +0.010 % | −0.5 | −0.000 | — | — | +0.000 | +0.590 % | — | +0.017 % | — |
| perturb | land | quadplane | +0.000 % | +0.000 | −0.000 % | +0.000 % | +0.0 | +0.000 | — | — | −0.000 | +0.000 % | — | +0.000 % | — |
| strips2 | land | quadplane | +0.048 % | −0.006 | +0.144 % | −0.001 % | −0.1 | +0.000 | — | — | −0.000 | +0.206 % | — | +0.003 % | — |
| table2 | land | tailsitter-quad | +0.005 % | −0.001 | +0.042 % | +0.004 % | +0.0 | −0.000 | — | — | −0.000 | +0.041 % | — | +0.004 % | — |
| bemt2 | land | tailsitter-quad | +0.017 % | +0.002 | −0.060 % | −0.001 % | −0.0 | −0.000 | — | — | +0.000 | −0.021 % | — | +0.016 % | — |
| perturb | land | tailsitter-quad | +0.000 % | +0.000 | −0.000 % | +0.000 % | −0.0 | −0.000 | — | — | −0.000 | +0.000 % | — | +0.000 % | — |
| strips2 | land | tailsitter-quad | +0.005 % | −0.000 | +0.010 % | −0.001 % | +0.1 | +0.000 | — | — | +0.000 | −0.411 % | — | −0.003 % | — |

Bold: larger than the time-step tolerance of that metric.

### Turbulence realisations at dt = 2 ms (5 seeds per case; context for the numerical error)

Mean ± sample σ over the seeds (σ in % of the mean for relative metrics). The 2 ms numerical error of the same metric (time-step section) is far below these.

| case | design | finished | mission energy (Wh) | steady hover power (W) | steady cruise power (W) | peak battery current (physics rate) (A) | min bus voltage (physics rate) (V) | back transition altitude loss (m) | touchdown speed |v| (first contact, physics rate) (m/s) | gust-hold max error (m) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| turb (seeds 13–17) | tilt-2p2 | 5/5 | 25.294 ± 1.648 (6.5 %) | 1231.8 ± 117.4 (9.5 %) | 210.0 ± 44.6 (21.2 %) | 130.54 ± 7.29 (5.6 %) | 20.607 ± 0.249 | 0.502 ± 0.288 | 0.620 ± 0.068 | — |
| turb (seeds 13–17) | quadplane | 5/5 | 24.473 ± 1.496 (6.1 %) | 1224.9 ± 151.8 (12.4 %) | 209.3 ± 46.4 (22.2 %) | 141.52 ± 4.55 (3.2 %) | 20.231 ± 0.156 | 0.291 ± 0.067 | 0.564 ± 0.058 | — |
| turb (seeds 13–17) | tailsitter-quad | 5/5 | 20.648 ± 0.367 (1.8 %) | 900.0 ± 47.2 (5.2 %) | 218.5 ± 27.9 (12.8 %) | 104.92 ± 6.00 (5.7 %) | 21.486 ± 0.205 | 1.686 ± 1.022 | 0.600 ± 0.030 | — |
| gust (seeds 3–7) | tilt-2p2 | 5/5 | 25.718 ± 0.885 (3.4 %) | 1421.5 ± 100.0 (7.0 %) | — | 130.65 ± 27.47 (21.0 %) | 20.620 ± 0.894 | — | 0.596 ± 0.026 | 0.888 ± 0.303 |
| gust (seeds 3–7) | quadplane | 5/5 | 22.364 ± 1.292 (5.8 %) | 1220.0 ± 167.5 (13.7 %) | — | 110.60 ± 15.08 (13.6 %) | 21.279 ± 0.509 | — | 0.569 ± 0.080 | 0.567 ± 0.025 |
| gust (seeds 3–7) | tailsitter-quad | 5/5 | 18.581 ± 0.150 (0.8 %) | 925.4 ± 14.1 (1.5 %) | — | 113.37 ± 9.76 (8.6 %) | 21.194 ± 0.334 | — | 0.614 ± 0.014 | 0.654 ± 0.049 |
| land (seeds 31–35) | tilt-2p2 | 5/5 | 4.075 ± 0.120 (2.9 %) | 1347.4 ± 106.9 (7.9 %) | — | 108.72 ± 12.08 (11.1 %) | 21.352 ± 0.413 | — | 0.712 ± 0.036 | — |
| land (seeds 31–35) | quadplane | 5/5 | 3.553 ± 0.048 (1.4 %) | 1076.6 ± 68.9 (6.4 %) | — | 111.33 ± 10.93 (9.8 %) | 21.263 ± 0.374 | — | 0.702 ± 0.035 | — |
| land (seeds 31–35) | tailsitter-quad | 5/5 | 3.142 ± 0.045 (1.4 %) | 928.1 ± 19.1 (2.1 %) | — | 114.08 ± 8.42 (7.4 %) | 21.169 ± 0.288 | — | 0.681 ± 0.029 | — |

Paired design differences in mission energy (same seed for both designs):

| case | A − B | mean (Wh) | σ over seeds (Wh) | min … max (Wh) |
|---|---|---:|---:|---|
| turb | tilt-2p2 − quadplane | +0.821 | 0.579 | +0.093 … +1.667 |
| turb | tilt-2p2 − tailsitter-quad | +4.646 | 1.433 | +2.862 … +6.594 |
| turb | quadplane − tailsitter-quad | +3.824 | 1.211 | +2.321 … +5.653 |
| gust | tilt-2p2 − quadplane | +3.353 | 0.696 | +2.541 … +3.918 |
| gust | tilt-2p2 − tailsitter-quad | +7.136 | 0.830 | +6.092 … +8.364 |
| gust | quadplane − tailsitter-quad | +3.783 | 1.284 | +2.293 … +5.717 |
| land | tilt-2p2 − quadplane | +0.522 | 0.086 | +0.382 … +0.607 |
| land | tilt-2p2 − tailsitter-quad | +0.933 | 0.155 | +0.687 … +1.076 |
| land | quadplane − tailsitter-quad | +0.411 | 0.091 | +0.304 … +0.506 |

### Gear contact in isolation (plant only, motors off, calm air; reference dt = 0.125 ms)

Dropped from 3 cm above the resting height; differences against the 0.125 ms solution. The Kelvin–Voigt normal force jumps to c·ṗen at first contact, inside a step, so the local error of that step is first order and its sign depends on where the contact falls in the step (no monotone convergence). "spurious rate" = peak |ω| with no physical cause (level vertical drops).

| design | scenario | peak normal force @ 0.125 ms (N) | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | Δ @ 0.5 ms | rebound @ ref (m/s) | Δ @ 4 ms | Δ @ 2 ms | Δ @ 1 ms | Δ @ 0.5 ms | peak |ω| @ ref (°/s) | @ 4 ms | @ 2 ms | @ 1 ms | @ 0.5 ms | slide @ ref (mm) | Δ @ 2 ms (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| tilt-2p2 | sink 0.7 | 258.9 | +2.30 % | −0.73 % | +0.84 % | +0.07 % | 0.1629 | +3.38 % | −1.02 % | +1.22 % | +0.11 % | 0.15 | 0.14 | 0.15 | 0.15 | 0.15 | -0.01 | −0.00 |
| tilt-2p2 | sink 1.5 | 419.7 | +0.99 % | −2.02 % | −0.12 % | +0.13 % | 0.3143 | +1.79 % | −2.11 % | −0.16 % | +0.17 % | 0.27 | 0.26 | 0.26 | 0.26 | 0.27 | -0.01 | −0.00 |
| tilt-2p2 | sink 1.0, 10° tilt | 304.6 | −4.10 % | +0.18 % | −1.07 % | +0.01 % | 0.2192 | −2.26 % | +0.81 % | −0.78 % | +0.01 % | 155.40 | 154.59 | 154.02 | 155.24 | 155.11 | -0.10 | +0.00 |
| tilt-2p2 | sink 0.7, slide 1.0 | 258.6 | +2.16 % | −0.87 % | +0.70 % | −0.07 % | 0.1616 | +3.21 % | −1.20 % | +1.01 % | −0.09 % | 26.40 | 26.70 | 26.28 | 26.50 | 26.39 | 31.12 | −1.42 |
| quadplane | sink 0.7 | 259.2 | +2.42 % | −0.62 % | +0.95 % | +0.19 % | 0.1627 | +3.55 % | −0.86 % | +1.39 % | +0.28 % | 0.15 | 0.14 | 0.15 | 0.15 | 0.15 | -0.01 | +0.00 |
| quadplane | sink 1.5 | 420.5 | +1.00 % | −2.01 % | −0.11 % | +0.14 % | 0.3141 | +1.87 % | −2.04 % | −0.09 % | +0.24 % | 0.27 | 0.29 | 0.26 | 0.26 | 0.27 | -0.01 | +0.00 |
| quadplane | sink 1.0, 10° tilt | 316.1 | −2.93 % | −2.10 % | −0.30 % | −0.28 % | 0.2285 | −0.20 % | −1.83 % | +0.71 % | +0.08 % | 158.55 | 158.65 | 157.93 | 158.48 | 158.51 | -1.28 | +0.01 |
| quadplane | sink 0.7, slide 1.0 | 259.2 | +2.16 % | −0.87 % | +0.70 % | −0.07 % | 0.1607 | +3.23 % | −1.20 % | +1.01 % | −0.09 % | 35.27 | 35.65 | 35.11 | 35.40 | 35.26 | 29.44 | −1.43 |
| tailsitter-quad | sink 0.7 | 233.2 | +2.43 % | −0.61 % | +0.96 % | +0.19 % | 0.1639 | +3.54 % | −0.87 % | +1.39 % | +0.28 % | 0.03 | 3.42 | 0.03 | 0.03 | 0.03 | -0.00 | +0.00 |
| tailsitter-quad | sink 1.5 | 378.3 | +1.01 % | −2.00 % | −0.11 % | +0.15 % | 0.3165 | +1.86 % | −2.04 % | −0.09 % | +0.25 % | 0.05 | 6.86 | 2.35 | 0.05 | 0.05 | -0.00 | −0.06 |
| tailsitter-quad | sink 1.0, 10° tilt | 288.3 | −1.14 % | −0.60 % | −0.19 % | +0.06 % | 0.2319 | −1.20 % | −0.81 % | −0.22 % | +0.08 % | 152.06 | 149.84 | 150.59 | 151.61 | 151.82 | -0.06 | +0.03 |
| tailsitter-quad | sink 0.7, slide 1.0 | 233.3 | +2.36 % | −0.68 % | −0.13 % | −0.13 % | 0.1648 | +3.38 % | −0.88 % | −0.23 % | −0.18 % | 68.84 | 70.01 | 68.58 | 68.56 | 68.76 | 18.52 | −1.52 |

### Rotor tables (F10): solver diagnostics, table vs direct BEMT, uniqueness, resolution

| preset | rotor | D × P (m) | nodes | annuli | max residual | nodes missing tol | unbracketed annuli | fallback failed | mean / max evals per annulus | table − direct, operating region: max ΔCT/CT0, ΔCQ/CQ0 (grid ×2) | whole grid: max ΔCT/CT0, ΔCQ/CQ0 (grid ×2) | whole grid, relative to max(local, static): ΔCT, ΔCQ | BEMT ×2 stations: max ΔCT/CT0, ΔCQ/CQ0 | multi-start max diff |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---|---|---:|
| osprey | tilt-R | 0.660 × 0.305 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 19 | 0.49 %, 0.17 % (0.07 %, 0.23 %) | 3.62 %, 8.24 % (1.04 %, 1.77 %) | 0.79 %, 1.07 % | 0.05 %, 0.09 % | 3.0e-11 |
| osprey | tilt-L | 0.660 × 0.305 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 19 |  |  |  |  |  |
| tilt-2p2 | tilt-R | 0.406 × 0.254 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 17 | 0.15 %, 0.32 % (0.03 %, 0.19 %) | 2.65 %, 5.22 % (0.87 %, 1.62 %) | 0.57 %, 0.96 % | 0.03 %, 0.17 % | 3.2e-11 |
| tilt-2p2 | tilt-L | 0.406 × 0.254 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 17 |  |  |  |  |  |
| tilt-2p2 | lift-R | 0.508 × 0.165 | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 21 | 1.39 %, 0.57 % (0.06 %, 0.12 %) | 4.45 %, 7.64 % (1.49 %, 2.54 %) | 0.85 %, 1.24 % | 0.02 %, 0.17 % | 3.2e-11 |
| tilt-2p2 | lift-L | 0.508 × 0.165 (same table as above) | 1995 | 31920 | 1.0e-11 | 0 | 0 | 0 | 4.4 / 21 |  |  |  |  |  |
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
- quadplane calm: fresh instance vs the same instance after reset(): **identical**
- worker count: inline vs 1 worker (two runs in sequence) **identical**; inline vs 2 workers **identical**

<!-- END GENERATED -->

## Open items (outside the files of this study)

- **Gear contact** (`src/physics/model.js` step / gear builder): localise contact onset inside the step (or
  sub-step while any wheel is in contact) to make peak gear load converge at second order; and keep the
  friction regularisation inside the explicit stability limit for the tailsitter's wide gear (v_reg ≳
  0.065 m/s, or an implicit friction update), which removes the spurious 2–7 °/s rates on hard landings.
- **Peak electrical transients** (quadplane hover gust: min bus voltage −0.10 V / peak current +2.4 % at 2 ms,
  −0.34 V / +7.8 % at 1 ms, not monotone): if a requirement ever gates a peak current or a minimum voltage of a
  single gusty run, gate it on a seed ensemble or with a ±0.35 V / ±8 % numerical allowance.
- **Quadplane lift-off peak current** sensitivity to the wing strip count (−2.4 % with strips ×2): lift-rotor
  wash on the wing strips in ground effect.
- **Trim multiplicity in the onset corridor** (`src/analysis/trim.js`, G14): the repaired continuation and the
  lowest-power branch rule bring the ±0.2 K ambient spread of P(V) to ≤ 0.9 % for the quadplane at every speed,
  but isolated onset-corridor speeds keep genuine multiple equilibria (3.8 % tilt-2p2 at 9 m/s, 4.3 % Osprey at
  10 m/s, 5.7 % tilt-quad at 11 m/s, from actuator redundancy); the lowest-power rule picks the cheapest family
  found, which is not guaranteed to be the global optimum.
- **250 Hz frame values** of bus voltage and battery current are left limits at the controller tick; use
  `summary.battery` (RK4-stage extrema) for minimum voltage and peak current.
