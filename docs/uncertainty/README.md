# Decision-level uncertainty study (audit F26)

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

1. **Registry** (`REGISTRY`, 42 entries → 82 sampling dimensions for the three designs). Each entry has a category
   (shared systematic, design-specific installation, component, manufacturing, environment, model-form) and a
   **scope** that fixes its correlation across designs:
   - `shared`: one dimension for all designs. Within a draw every design takes the same quantile; this covers
     common parts, a common method, and model-form errors that act on all designs alike.
   - `design`: one independent dimension per design (installation, layout, as-built scatter).
   - `component`: one dimension per distinct part. Designs with the same prop / motor / airfoil / wing planform /
     fuselage share it.
2. **Paired Latin-hypercube draws.** One N × 88 matrix is built from `--seed`, and each row is one draw applied to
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
node scripts/uncertainty-study.js --draws 512 --workers 3   # the decision run (after all physics fixes land)
node scripts/uncertainty-study.js --draws 256 --seed 27 --out /tmp/u27   # seed-convergence check
node scripts/drag-budget.js                                 # drag budget + lifting-line check (≈ 10 s)
```

Other options: `--only` / `--exclude` (registry ids), `--presets`, `--level`, `--note "text"` (banner in results.md),
`--no-write`.

**Cost and runtime estimate.** Measured on this tree: 2.2 CPU-s per draw for the three designs (96 draws, 2 workers,
108 s wall), on a 4-core machine at load average ≈ 5 with other jobs running. Each design costs one power curve,
five static-T/W solves, the endurance studies and the cold-soak integration. Expect somewhat less on a free machine.

| Draws | CPU time (measured rate) | Wall time, 3 workers on a free machine | Wall time, 2 workers on a loaded machine |
|---:|---:|---:|---:|
| 256 | ≈ 9 min | ≈ 3–4 min | ≈ 5 min |
| 512 | ≈ 19 min | ≈ 6–7 min | ≈ 10 min |

The run prints its own CPU-s per draw and an estimate for 1000 draws. If later physics fixes make the trims costlier,
the figures scale with them.

**How many draws.** The Monte-Carlo error of a probability p is about √(p(1−p)/N): ±2.2 % at N = 512 for p = 0.5,
and less near 0 or 1. Tail quantiles converge as N^−½ (tests: about 0.07 of a unit-σ metric at N = 512). Verdicts whose
interval bound sits within the Monte-Carlo error of zero should be confirmed with a second seed. Use 512 draws for the
decision and 256 draws with a different seed as the convergence check.

## Reading the results

- **Everything is conditional on the model structure.** The draws move the inputs within their justified ranges.
  They do not add physics the simulator lacks: rotor–wing interference on the cruise span loading, dynamic stall,
  fuselage lift, and closed-loop transition dynamics (the flown campaign covers that last item).
- **Medians are not the nominal values.** Several registry ranges are deliberately asymmetric because the research
  notes place the current model value at one end of the literature range. Examples: the pod CdA (model ≈ 0.0025 m²
  vs a guide of 0.005–0.009 m²), mass growth of a first build, battery-pack overhead (model 10 % vs guide 12–18 %), and
  the wing Oswald factor (lifting line ⇒ the model's e is pessimistic). Marginal distributions therefore sit away
  from the deterministic numbers. Most of that shift is shared, so it cancels in the paired differences, which are the
  decision quantities.
- **Ranges are estimates, not measurements.** No Sky 3-1 hardware data exist yet. Each registry row names the test
  (audit §6) that would replace its range. Until then, treat a "decisive" verdict as "decisive given these
  assumptions" and an "inconclusive" one as a request for data on the top-attributed inputs of that pair.
- **The study is not a substitute for weight-robustness checks.** The trade study's Monte-Carlo over score weights
  checks the subjectivity of the scoring. This study checks the physics.

## Open model-form gaps (no defensible range yet, not sampled)

- Prop-slipstream effects on the wing's span loading and profile drag in cruise (tractor tilt-rotors vs pusher).
- Dynamic stall and unsteady transition loads (F15). Transition energy is covered only by the ±20/40 % `transition.energy` factor.
- Fuselage potential lift and side force; wing–fuselage carry-over beyond Kroo's s factor.
- Controller and estimator behaviour (F24) and turbulence: these belong to the closed-loop campaign (`docs/campaign/`).

## Results

`results.md` / `results.json` in this folder. The file header says which tree, draw count and seed produced them, and a
banner marks preliminary runs made while physics fixes were still in flight.
