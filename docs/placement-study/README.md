# Motor-placement study: file map and how to regenerate it

**Status: final record (2026-12-25, code on `main` at 4fc7756).** This folder holds every input, record and generated output of the tilt-2p2 motor-placement study. Read the report first: [MOTOR_PLACEMENT_STUDY.md](../MOTOR_PLACEMENT_STUDY.md) ([PDF](../MOTOR_PLACEMENT_STUDY.pdf)). This page says what each file is, which script writes it, how to regenerate it, and what to watch out for.

## The study in one paragraph

The study keeps the four motors, props, battery, payload and controller of the main design, `tilt-2p2`, and moves the motors. There are 11 designs: the reference `ref` and 10 variants, each chosen to fly better (**P**), to be easier to build (**M**) or both (**P+M**). There are also 9 sensitivity designs. Each design is the id `tilt-2p2@<placement>`, built by `getPreset('tilt-2p2@<placement>')` from the registry in `src/vehicle/placements.js`. The campaign has 5,849 records: 5,412 flown missions and 437 trims (steady-state solutions, nothing flown). Every variant is compared with `ref` on its own, on the same random seeds, by rules fixed in advance in [PLAN.md](PLAN.md). There is no overall winner; the team decides. Structures and manufacturability are preliminary screening, not clearance to fly (audit finding F27).

Verdict words (PLAN §4.4): **tie** (|Δ| < 1 % or the 90 % uncertainty interval includes 0), **small better / small worse** (1–3 %), **better / worse** (more than 3 %), **inconclusive** (flown and uncertainty results disagree), **not established (model domain)** (the answer flips when runs that hit the rotor model's vortex-ring limit count as failures) and **pending** (no uncertainty result attached yet; none remain in the final data).

## Kinds of file

- **Records, written by hand:** [PLAN.md](PLAN.md) (the pre-registration, with Deviations D1–D6 at the end), [results/swirl-fix.md](results/swirl-fix.md) and `results/swirl-fix.json` (the E10 swirl defect and its fix), [results/composite/README.md](results/composite/README.md), `results/composite/composites.json` and `registry.patch`, and the two browser screenshots `figures/ui-*.png`. Do not rewrite them; add a dated note instead.
- **Generated outputs:** everything else. A script rewrites them, so change the script, not the file. A few generated Markdown files carry a short status note at the top that was added by hand; re-running the script drops it.
- **Locked by tests:** `tests/placement-performance.test.js` regenerates `results/performance.*`, `results/hypotheses.*` and `figures/performance-*.svg` and fails if they differ from the committed files. It also checks that `results/composite/summary.json` follows from its records. `tests/structures.test.js` reads `structures.json` and `manufacturability.json`.

## File map

| File | What it holds | Written by |
|---|---|---|
| [PLAN.md](PLAN.md) | pre-registration: selection, deltas, fairness rules F1–F11, hypotheses, decision rules, structures method, rubric, Appendix A screening, Review changes, Deviations D1–D6 | hand (record) |
| `campaign/calibration.json` | CPU calibration: 93 reference G8 runs, 0.0900 core-s per simulated second | `placement-campaign.js --calibrate` |
| `campaign/results.jsonl` | one line per run (5,849): spec, status, metrics, wall time, provenance | `placement-campaign.js` |
| `campaign/summary.json`, [campaign/summary.md](campaign/summary.md) | aggregation: pairwise verdicts per group, scorecard, record provenance, code tag (`version`) | `placement-campaign.js` |
| [campaign/tables.md](campaign/tables.md), `campaign/figures/placement-*.svg` | every table and the campaign figures | `placement-campaign.js` (or `campaign-report.js --placement`) |
| `campaign/uncertainty.json`, [campaign/uncertainty.md](campaign/uncertainty.md) | paired uncertainty study: 512 draws, seed 26, 65 dimensions | `placement-campaign.js --uncertainty-run` |
| `structures.json`, [structures.md](structures.md) | E11 preliminary structures: load cases LC1–LC6, margins, modes, whirl screen, tilt-servo hinge moments | `structures.js --campaign …` |
| `manufacturability.json`, [manufacturability.md](manufacturability.md) | the fixed manufacturability rubric (reference = 50 of 100) | `structures.js` (same run) |
| `results/verdicts.json`, [results/verdicts.md](results/verdicts.md) | independent re-derivation of every verdict from the PLAN text; 720 of 720 rows agree with the summary | `placement-verdicts.js` |
| `results/uncertainty-audit.json`, [results/uncertainty-audit.md](results/uncertainty-audit.md) | checks of the uncertainty study's pairing and sampling | `placement-verdicts.js --uncertainty-audit` |
| `results/flown-loads.json`, [results/flown-loads.md](results/flown-loads.md) | flown hinge moments, load factors, touchdowns and gusts against the E11 load cases | `placement-flown-loads.js` |
| `results/gear-sensitivity.json`, [results/gear-sensitivity.md](results/gear-sensitivity.md) | do any verdicts change with a larger landing-gear drag? (trims only) | `placement-gear-sensitivity.js` |
| `results/performance.json`, [results/performance.md](results/performance.md) | performance audit: data checks, mechanism of every result, composites | `placement-performance/generate.mjs` (test-locked) |
| `results/hypotheses.json`, [results/hypotheses.md](results/hypotheses.md) | every PLAN §3.4 hypothesis: 56 items, 42 confirmed, 11 refuted, 3 inconclusive | `placement-performance/generate.mjs` (test-locked) |
| `results/swirl-fix.json`, [results/swirl-fix.md](results/swirl-fix.md) | the E10 swirl defect, the two fixes, the code-path proof, the equality sample, the carry-over and the re-flown cells | hand (record) |
| `results/composite/` | two exploratory composite designs, flown but never scored; see its [README](results/composite/README.md) | `placement-performance/composite-*.mjs` |
| `figures/view-*.svg`, `views-*.svg`, `ref-asbuilt-strike.svg` | plan and side views of every design, from the built geometry | `placement-figures.js` |
| `figures/uncertainty-deltas*.svg`, `energy-deltas.svg`, `g5-…` to `g14-…`, `strike-exposure.svg`, `scorecard.svg` | uncertainty and flown-data figures | `placement-figures.js` |
| `figures/structures-*.svg`, `manufacturing-*.svg` | structures and rubric figures | `structures.js` (or `--figures-only`) |
| `figures/performance-*.svg` | hover and cruise mechanisms, composites | `placement-performance/generate.mjs` |
| `figures/ui-placement-*.png` | screenshots of the browser app (report section 9) | taken by hand with Playwright |

The placement section of [../PARAMETER_REGISTRY.md](../PARAMETER_REGISTRY.md) is written by `placement-campaign.js --registry`.

## The run cache and the code tag

- **Run key.** Each run is a spec: design, group, scenario, environment, mission, seed, sensors, faults and model form. Its key is a hash of the code tag and the spec (`runKey` in `src/analysis/campaign.js`).
- **Code tag.** `placementVersionTag()` in `scripts/placement-campaign.js` builds `placement-1-<code hash>-<executor hash>`.
  - The code hash covers every file that `src/analysis/campaign.js` and `scripts/validate.js` import (physics, control, vehicle including `placements.js`, sim and analysis modules). `campaign.js` itself is left out, so a change to the aggregation does not force a re-fly.
  - The executor hash (`placementExecutorHash()`) covers the source of the run functions inside `campaign.js`.
  - Files the runs never import, such as the UI, `src/analysis/structures.js` and the report scripts, leave the tag unchanged.
- **Cache.** Each finished run is stored as `.campaign-cache/placement/<key>.json`. The cache is in `.gitignore`, so a fresh clone has none. `campaign/results.jsonl` is the committed copy of every record.
- **What a code change does.** A change to any file in the code hash changes every key. The cache then misses, and the campaign flies again: about 20 core-hours, roughly 7 hours on 3 workers.
- **Is the committed data current?** Compare the tag of the code you have with the `version` field of `campaign/summary.json`:

  ```sh
  node -e "import('./scripts/placement-campaign.js').then((m) => console.log(m.placementVersionTag()))"
  ```

  On 4fc7756 both read `placement-1-0ae9802759b9-10d0fb22`.
- **Tag history.** `placement-1-9808d15b1863-10d0fb22` is the code the campaign was flown on. The D5 swirl fix moved it to `placement-1-242c3ad855c7-10d0fb22`, and the D6 fold-blend bound moved it to the final `placement-1-0ae9802759b9-10d0fb22`. The executor hash `10d0fb22` never changed.

## Carry-over: reusing records after a code change

`scripts/placement-carry-over.js` copies records from an old tag to the current one (or to `--to-tag`) without flying them:

- It takes only records whose key and file name belong to `--from-tag`.
- It never carries a run that switches the E10 swirl model on: those are flown again.
- It writes each record under the new key with its metrics unchanged and a provenance block `{ carriedFromTag, carriedFromKey, carriedBy }`. It never overwrites an existing record.
- `--dry-run` only counts.

After the carry-over, `placement-campaign.js --cuts none` reads the carried records from the cache and flies only what is missing (here the 43 swirl-on cells). `campaign/summary.md` then counts carried, re-flown and newly flown records.

The carry-over is valid only when the code change provably cannot reach the carried runs. For the swirl fix this was shown by a code-path proof and a 60-cell equality sample (13,295 metric values, 0 differences) before anything was carried ([results/swirl-fix.md](results/swirl-fix.md) §3–5 and §13; PLAN D5 item 1, D6 item 1). It is not a shortcut after an ordinary physics change.

## Regenerate, in order

Run from the repository root. Most scripts **overwrite the committed files by default**; for an experiment use `--no-write` or `--out DIR` where the script offers it. `--workers` defaults to 2. Times are from the 4-core machine the study ran on.

```sh
# 0. designs (fast, writes nothing)
node scripts/placement-deltas.js all                 # each design's parameter changes against ref
node scripts/placement-campaign.js --list --cuts none --workers 3   # run counts and CPU projection

# 1. calibration, then the paired uncertainty run (3 h 44 min on 1 worker; can run beside step 2)
node scripts/placement-campaign.js --calibrate --workers 3          # campaign/calibration.json
node scripts/placement-campaign.js --uncertainty-run --workers 1    # campaign/uncertainty.json, .md

# 2. the campaign (needs the cache; without one, every run is flown again)
node scripts/placement-campaign.js --cuts none --workers 3          # campaign/results.jsonl, summary.*, tables.md, figures/

# 3. structures and rubric (about 30 s); reads results.jsonl for the flown hinge moments
node scripts/structures.js --campaign docs/placement-study/campaign/results.jsonl

# 4. verdicts (seconds); the uncertainty audit only if uncertainty.json changed (about 3 min)
node scripts/placement-verdicts.js --results docs/placement-study/campaign/results.jsonl \
  --uncertainty docs/placement-study/campaign/uncertainty.json \
  --summary docs/placement-study/campaign/summary.json --out docs/placement-study/results --label "final campaign"
node scripts/placement-verdicts.js --uncertainty-audit --recheck 6

# 5. flown loads, gear sensitivity (about 9 min), figures
node scripts/placement-flown-loads.js
node scripts/placement-gear-sensitivity.js --verdicts docs/placement-study/results/verdicts.json
node scripts/placement-figures.js --verdicts docs/placement-study/results/verdicts.json

# 6. performance analysis and hypotheses (about 10 s), composite check
node scripts/placement-performance/generate.mjs
node scripts/placement-performance/composite-analyse.mjs --check

# 7. parameter registry section, report PDF
node scripts/placement-campaign.js --registry
node scripts/md-to-pdf.js docs/MOTOR_PLACEMENT_STUDY.md docs/MOTOR_PLACEMENT_STUDY.pdf
```

- **One loop in the order.** The campaign summary reads `structures.json` (margins and rubric score), and `structures.js` reads the campaign's `results.jsonl`. If both change, run step 2 again after step 3. With a full cache that only re-aggregates (about 7 minutes).
- **Without the cache,** steps 3 to 7 still work: they read only the committed files.
- **How each command was last checked** is in the report, section 10.8.

## Gotchas

- **`--help` is not safe on every script.** `placement-flown-loads.js` and `structures.js` have no `--help`: they run and overwrite their committed outputs. `placement-gear-sensitivity.js` rejects `--help`. `placement-performance/generate.mjs` has no `--help` either. Read the comment at the top of each script instead.
- **A physics change breaks the locked outputs.** `generate.mjs` re-trims every design with the current code, so a change that moves a trim fails `tests/placement-performance.test.js`. `tests/placements.test.js` re-runs the CG, tail and strike-free rules and fails when the frozen numbers in `placements.js` go stale. Decide whether the study must be re-run before you regenerate anything. If the main design changes (for example after weighing real parts), there are two options, and choosing between them is a team (lead) decision: re-run and regenerate the whole study, or keep it as the record of the earlier `tilt-2p2` and change the lock tests in a deliberate, documented code change. Editing the outputs to match is not an option. Details: [PROJECT_GUIDE.md §8.8](../PROJECT_GUIDE.md#88-when-the-main-design-changes-after-a-finished-study).
- **Quick runs.** `placement-campaign.js --quick` writes to `campaign/quick/`, which is not in `.gitignore`. Add `--no-write`, or delete the folder afterwards.
- **The composites need `git`.** The composite scripts apply `results/composite/registry.patch` to a temporary copy of `src/` with `git apply` and stop with a "composite tree" error if the patch no longer applies.
- **Swirl is off by default.** The E10 slipstream-swirl model (`aero.slipstreamSwirl`) is a sensitivity only. Every design flies without it unless a run switches it on.

## Where to read more

- Decisions and their reasons: [PLAN.md](PLAN.md), sections "Review changes" and "Deviations" (D1–D3 before the flights, D4 during them, D5–D6 after the results).
- Method, limitations, deviations summary and reproduction: report sections 10.1–10.8.
- Trying the designs in the browser app (the Motor placement selector): report section 9.
