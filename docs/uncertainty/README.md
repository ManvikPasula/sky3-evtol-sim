# Decision-level uncertainty study (audit F26)

> **Status: current** for the three main designs (as of 2026-12-25, code `4fc7756`). Results generated 2026-12-23 (512 draws) on the audited physics and the best-estimate parameter set. **Conclusion:** none of the energy, endurance or cruise-power differences between tilt-2p2, quadplane and tailsitter-quad is resolved; only the tailsitter's lower hover power and mass and its higher stall speed are ([Results](#results)). The motor-placement study reuses this code with its own scope and its own results (see [Placement study](#placement-study-scope)); the three-design study and its numbers are unchanged by it.

**Question it answers.** Which design-ranking conclusions (tilt-2p2 vs quadplane vs tailsitter-quad) survive the
uncertainty in the simulator's inputs? It does not ask how uncertain each design is on its own. The audit's point is
that the 2+2 / quadplane mission-energy gap (≈ 2 %) is smaller than any single model's credible error. The decision
therefore has to be made on the uncertainty of the **difference**, with common-mode errors cancelling and
design-specific ones not.

| File | What it is |
|---|---|
| `src/analysis/uncertainty.js` | Registry, Latin-hypercube paired sampling, evaluation on the quick trim/performance path, statistics, cruise drag budget |
| `scripts/uncertainty-study.js` | Node CLI (worker threads). Writes `docs/uncertainty/results.{md,json}` and `docs/PARAMETER_REGISTRY.md` |
| `docs/PARAMETER_REGISTRY.md` | Every uncertain input: category, distribution, correlation across designs, justification, provenance (generated) |
| `docs/DRAG_BUDGET.md`, `docs/verification/lifting-line.md` | Independent cross-checks behind the drag and Oswald-factor entries (`scripts/drag-budget.js`) |
| `tests/uncertainty.test.js` | Distributions, LHS, toy correlated/independent studies with rank reversals, infeasible-draw accounting, interval interpretation against an analytic case, quantile convergence, zero-perturbation identity with `evaluatePreset`, drag-budget closure |

## Method

1. **Registry** (`REGISTRY`, 42 entries → 81 sampling dimensions for the three designs; `ops.extraHover` is kept in the
   table as a sensitivity and is not sampled, lead decision D-G2). Each entry has a category
   (shared systematic, design-specific installation, component, manufacturing, environment, model-form) and a
   **scope** that fixes its correlation across designs:
   - `shared`: one dimension for all designs. Within a draw every design takes the same quantile; this covers
     common parts, a common method, and model-form errors that act on all designs alike.
   - `design`: one independent dimension per design (installation, layout, as-built scatter).
   - `component`: one dimension per distinct part. Designs with the same prop / motor / airfoil / wing planform /
     fuselage share it.
2. **Paired Latin-hypercube draws.** One N × 81 matrix is built from `--seed`, and each row is one draw applied to
   every design. Results do not depend on the number of workers.
3. **Propagation** through the same quick path as `tradestudy.evaluatePreset({ quick: true })`. Steps: power curve
   (hover and design-speed cruise trims, stall speed), static and moment-balanced T/W at 15 / −10 / 40 °C, the
   transition-energy estimate, the isothermal endurance study, the −10 °C cold-soaked endurance (pack self-heating),
   and the reference-mission energy. A test pins the unperturbed evaluation to `evaluatePreset` to 1e-9. Perturbations
   go to a copy of the preset params, to the built model (body CdA, stopped/folded-rotor drag, prop torque coefficient
   on a copy of the cached BEMT table), or to the evaluator. No existing source file is modified.
4. **Infeasible draws are counted, never dropped.** Energy and power metrics become +∞ (worst rank) and endurance
   becomes 0. Reasons are tallied per design.
5. **Statistics** (`summarize`):
   - per-design percentiles;
   - **pairwise differences** (quadplane − tilt-2p2, tailsitter − tilt-2p2, tailsitter − quadplane) with central 90 %
     and 95 % intervals and P(difference > 0) with a Wilson interval;
   - P(rank 1) for mission energy, endurance (15 °C and cold-soaked), cruise and hover power;
   - P(requirement met), conditional on the model, for SKY3-001 (45 min at 15 °C; −10 °C cold-soaked as context),
     SKY3-009a (T/W ≥ 1.8 at 15 °C and at the worst temperature corner) and SKY3-008 (balanced T/W ≥ 1.3, worst corner);
   - **sensitivity attribution** of every pairwise difference: standardized rank-regression coefficients (SRRC²
     ≈ share of the rank variance; R² reported) and Spearman ρ on the LHS inputs that touch the pair.
6. **Decision rule (audit F26).** A pairwise difference is reported as a winner only when its central 90 % interval
   excludes zero. Otherwise the verdict is **inconclusive** (`--level` changes the interval; 95 % is always listed).

## How to run

```bash
node scripts/uncertainty-study.js --registry-only          # regenerate docs/PARAMETER_REGISTRY.md (≈ 2 s)
node scripts/uncertainty-study.js --quick --draws 12        # smoke test (power curve to 20 m/s), not for decisions
node scripts/uncertainty-study.js --draws 512 --workers 2   # the decision run (shared machine: 2 workers)
node scripts/uncertainty-study.js --draws 256 --seed 27 --workers 2 --out <scratch-folder>   # seed-convergence check
node scripts/drag-budget.js                                 # drag budget + lifting-line check (≈ 10 s)
```

Other options: `--only` / `--exclude` (registry ids), `--presets`, `--level`, `--note "text"` (banner in results.md),
`--no-write`. `--help` prints the usage block.

**Watch out: the registry file has a second, placement section.** `docs/PARAMETER_REGISTRY.md` ends with a section
between `placement-registry` markers that only `node scripts/placement-campaign.js --registry` writes. Both
`--registry-only` and a full run that writes to the default `--out` (all three designs, no `--only` / `--exclude`)
rewrite the whole file from `REGISTRY` and drop that section. After either one, run
`node scripts/placement-campaign.js --registry` to put it back, and check the diff.

**Cost and runtime.** Measured on the corrected physics (Dec 2026, best-estimate parameter set): 3.8 CPU-s per draw
for the three designs (512 draws, 2 workers, 985 s wall on a 4-core machine shared with two other 2-worker jobs). Each
design costs one power curve with the near-stall branch repair, five static-T/W solves, the endurance studies and the
cold-soak integration. The trims cost about twice what they did at commit f834703 (trim equilibrium, transition-branch
repair, endurance budgets).

| Draws | CPU time (measured rate) | Wall time, 2 workers on a shared machine |
|---:|---:|---:|
| 256 | ≈ 16 min | ≈ 8–10 min |
| 512 | ≈ 33 min | ≈ 16–17 min |

The run prints its own CPU-s per draw and an estimate for 1000 draws.

**How many draws.** The Monte-Carlo error of a probability p is about √(p(1−p)/N): ±2.2 % at N = 512 for p = 0.5,
and less near 0 or 1. Tail quantiles converge as N^−½ (tests: about 0.07 of a unit-σ metric at N = 512). Verdicts whose
interval bound sits within the Monte-Carlo error of zero should be confirmed with a second seed. Use 512 draws for the
decision and 256 draws with a different seed as the convergence check.

## Reading the results

- **Everything is conditional on the model structure.** The draws move the inputs within their justified ranges.
  They do not add physics that the steady quick path lacks: rotor–wing interference on the cruise span loading,
  fuselage lift, dynamic stall and closed-loop transition dynamics (the last two are in the flown simulator, and the
  flown campaign covers them).
- **One best-estimate point (lead decision D-G2, `docs/PARAMETER_SET.md`).** The first (preliminary, 96-draw) study
  ran on one-sided ranges that put the builder value at one end of the literature range, so its medians sat 20–26 %
  above the nominal values and the quadplane, with the most stopped-rotor, nacelle and gear drag, took the largest
  share of that shift. Each one-sided entry was then reviewed on its evidence: where a cited source or data backed the
  registry median the builder value moved to it (Oswald e from the lifting-line check, fully turbulent body skin
  friction, MN501-S winding resistance from the per-variant listing); where it was judgement without data the range was
  re-centred on the builder value with the same width. The nominal column is now that best estimate and the medians
  sit within 1 % of it (512-draw run: mission-energy medians +0.6 / +0.5 / +0.2 % above nominal for tilt-2p2 /
  quadplane / tailsitter-quad). The old builder nominal, the new best estimate and the all-registry-median sets are
  compared in `docs/PARAMETER_SET.md` as a parameter-set sensitivity.
- **Ranges are estimates, not measurements.** No Sky 3-1 hardware data exist yet. Each registry row names the test
  (audit §6) that would replace its range. Until then, treat a "decisive" verdict as "decisive given these
  assumptions" and an "inconclusive" one as a request for data on the top-attributed inputs of that pair.
- **The study is not a substitute for weight-robustness checks.** The trade study's Monte-Carlo over score weights
  checks the subjectivity of the scoring. This study checks the physics.

## Placement study scope

The motor-placement study ([MOTOR_PLACEMENT_STUDY.md §10.4](../MOTOR_PLACEMENT_STUDY.md#104-uncertainty-plan-45-d3-item-1)) uses the same code
with a separate scope, so nothing on this page changes:

- `src/analysis/uncertainty.js` adds `PLACEMENT_REGISTRY`: one shared model-form entry (`drag.boomDownload`, the
  download coefficient of the segmented booms and bars in the rotor wash) and six per-variant entries (nacelle / pod-beam
  drag, new structure mass, harness mass, stand-in drag of fairings, pusher-wake loss, cant error). These entries are
  used only by `makePlan(…, { scope: 'placement' })`; they are not in `REGISTRY`.
- In that scope the 11 designs (`tilt-2p2@<placement>`) take one value per draw for every shared and every tilt-2p2
  design entry, because they are the same airframe. Component entries are shared wherever the part is the same (the
  short-pods variant's 18×11 tilt prop draws its own values). Placement entries are drawn per variant.
- Command: `node scripts/placement-campaign.js --uncertainty-run` (512 draws, seed 26, 65 dimensions, about 3 h 44 min
  on one worker). Results: [placement-study/campaign/uncertainty.md](../placement-study/campaign/uncertainty.md).

## Open model-form gaps (no defensible range yet, not sampled)

- Prop-slipstream effects on the wing's span loading and profile drag in cruise (tractor tilt-rotors vs pusher).
- Dynamic stall and unsteady transition loads (F15). The flown simulator models them since the audit fixes, but this
  study uses the steady quick path; transition energy is covered only by the ±30 % `transition.energy` factor
  (U[0.7, 1.3] on the power-curve estimate).
- Fuselage potential lift and side force; wing–fuselage carry-over beyond Kroo's s factor.
- Controller and estimator behaviour (F24) and turbulence: these belong to the closed-loop campaign (`docs/campaign-updated/`; the
  historical campaign-2 is in `docs/campaign/`).

## Results

`results.md` / `results.json` in this folder. The file header says which tree, draw count and seed produced them, and a
banner marks runs made while code in the import closure was changing.

**Current results: final, on the corrected physics and the final best-estimate set.** Decision run: 512 draws, seed 26,
81 dimensions, 2 workers, 985 s wall (3.8 CPU-s per draw), started 2026-12-23 16:47 UTC on commit 19ed725 plus the
uncommitted audit fixes, the gap fixes and the final D-G2 parameter set (MN501-S 63 / 45 mΩ after the parameter review;
nominal mission energy 188.0 / 190.2 / 196.7 Wh = `scripts/physics-metrics.js`). Infeasible draws: 0 of 512 for every
design. Code changes in the import closure after the start, none of them on the evaluation path:
`scripts/validate.js` (provenance helpers, changed during the run; see the banner in `results.md`),
`scripts/uncertainty-study.js` (output-path guard for `docs/PARAMETER_REGISTRY.md` and header comments, after the run),
and comment / message-string edits in `src/physics/motor.js` and `src/sim/faults.js` (checked by diff). The study was
therefore not re-run. `docs/PARAMETER_REGISTRY.md` regenerated from the current code is byte-identical to the committed
one.

*Later code (note added 2026-12-25, code `4fc7756`).* The motor-placement study then added the placement scope to
`src/analysis/uncertainty.js` and default-off extensions to the simulator files. None of it acts on `REGISTRY` or on the
seven presets, so this study was not re-run. The unperturbed quick evaluation on `4fc7756` still gives 188 / 190 / 197 Wh
(`node scripts/trade-study.js --quick --no-write`). `docs/PARAMETER_REGISTRY.md` now also carries the placement section
(see the warning under "How to run").

**Seed replicate (convergence check).** `--draws 256 --seed 27 --workers 2` on the same tree (773 s wall; files kept
outside the repository, in the scratch folder of the run). All 27 pairwise verdicts (9 metrics × 3 pairs) are the
same as in the decision run, and every 90 % interval bound moves by less than its Monte-Carlo error:

| Pair, metric | seed 26, 512 draws: 90 % interval, P(> 0) | seed 27, 256 draws | Verdict (both) |
|---|---|---|---|
| quadplane − tilt-2p2, mission energy (Wh) | [−17.5, +24.5], 60 % | [−16.7, +22.8], 57 % | inconclusive |
| tailsitter-quad − tilt-2p2, mission energy (Wh) | [−11.2, +29.4], 76 % | [−9.5, +31.6], 78 % | inconclusive |
| tailsitter-quad − quadplane, mission energy (Wh) | [−17.2, +27.8], 67 % | [−16.5, +25.8], 66 % | inconclusive |
| quadplane − tilt-2p2, endurance 15 °C (min) | [−8.5, +7.9], 46 % | [−8.4, +7.9], 45 % | inconclusive |
| tailsitter-quad − tilt-2p2, endurance 15 °C (min) | [−10.2, +6.0], 36 % | [−10.2, +5.6], 37 % | inconclusive |
| tailsitter-quad − tilt-2p2, hover power (W) | [−240, −42], 1 % | [−238, −54], 0 % | tailsitter-quad better |
| tailsitter-quad − tilt-2p2, stall speed (m/s) | [+1.06, +2.50], 100 % | [+0.94, +2.47], 100 % | tilt-2p2 better |
| tailsitter-quad − quadplane, stall speed (m/s) | [+0.81, +2.31], 100 % | [+0.75, +2.31], 100 % | quadplane better |
| tailsitter-quad − tilt-2p2 / − quadplane, MTOW (kg) | [−1.12, −0.54] / [−1.13, −0.58], 0 % | [−1.11, −0.54] / [−1.13, −0.55], 0 % | tailsitter-quad better |

P(rank 1), seed 26 (512) / seed 27 (256): mission energy tilt-2p2 0.50 / 0.48, quadplane 0.36 / 0.39, tailsitter-quad
0.15 / 0.13; endurance 15 °C 0.41 / 0.39, 0.38 / 0.38, 0.22 / 0.22; cruise power 0.55 / 0.52, 0.33 / 0.37,
0.12 / 0.11; hover power 0.00 / 0.00, 0.09 / 0.09, 0.91 / 0.91. The differences are inside the Monte-Carlo error
(±2.2 % at 512 draws, ±3.1 % at 256 draws for p = 0.5).
