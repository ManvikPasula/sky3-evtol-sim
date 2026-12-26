# Placement study: exploratory §4.6 composites

**Status: final record (2026-12-25, code on `main` at 4fc7756).** This folder holds the two exploratory composite designs of the motor-placement study: their definitions, flight records, uncertainty run and summary. The main report covers them in [MOTOR_PLACEMENT_STUDY.md](../../../MOTOR_PLACEMENT_STUDY.md) §3.2; the study's file map is [../../README.md](../../README.md).

> **Exploratory, never scored ([PLAN](../../PLAN.md) §4.6, D5 item 4).** The two composites are not pre-registered designs. They appear in no verdict file and no scorecard, and nothing in [results/verdicts.json](../verdicts.json), the campaign summary or the hypotheses depends on them. Their records, registry entries and scripts are kept here for traceability only. The performance report discusses them in [results/performance.md](../performance.md) §8.

The §4.6 composite rule was met, so the two compatible composites were built and flown:

| id | atoms | reading |
| --- | --- | --- |
| `cx-swap-under` | `swap-pusher` + `underslung-lift` (the lift pair hung under the boom at its swapped front station) | compatible under every reading |
| `cx-short-under` | `short-pods` + `underslung-lift` (rear lift pair hung under the boom) | literal reading of §4.6 only |

`swap-pusher` + `short-pods` is not compatible: both redefine the front rotor station.

## Files

| file | content |
| --- | --- |
| composites.json | the composite definitions as data: atoms, deltas, hooks (the atoms' E11 hooks summed), frozen rules (the parent atoms' solvePlacementRules results), flight plan, cache tags, record counts, uncertainty-run parameters |
| registry.patch | the registry entries. Applied to a temporary copy of src/, scripts/ and package.json, it reproduces the tree the composites were flown in. It adds two entries of kind "composite" and their FROZEN values to src/vehicle/placements.js, plus `PLACEMENT_COMPOSITE_IDS` and the composite ids in `DESIGN_SHORT` in src/analysis/campaign.js. The repository's registry never holds the composites: src/vehicle/placements.js is in the campaign's code closure. |
| results.jsonl | 1371 records: 9 P0 trims, 3 G5 trim-sweep cells and 1359 flights. These cover the reference and both composites on fresh seeds [1, 6, 11], in G5 (15 / 17 / 20 / 22 m/s), the G6 45-min reference plan once per seed, G8, G9, G12 and G14. |
| uncertainty.json | the composites' own paired uncertainty run: ref + both composites, 512 draws, seed 26, 50 dimensions. It is a separate Latin hypercube from the decision run, so its intervals pair the composites with this run's reference only. |
| summary.json | the aggregation used by results/performance.md §8. Its energy classes are orientation only, not verdicts. |

## Process note

The flights used 3 worker processes, where the lead had asked for 2. This has no effect on results (PLAN D5 item 4).

The first flight driver kept flown runs only, so it skipped the 3 G5 trim-sweep cells. They were computed afterwards as trims, with no flight, and nothing in the flights changed.

The composites fly swirl-off only (base model), so the E10 swirl fix (PLAN D5 item 1, [results/swirl-fix.md](../swirl-fix.md)) cannot reach them.

## How to reproduce (from the repository root)

```sh
# check that the committed summary follows from the committed records (seconds)
node scripts/placement-performance/composite-analyse.mjs --check

# list the composite run list (1371 runs) in a temporary tree with registry.patch applied
node scripts/placement-performance/composite-fly.mjs --list

# fly them again (about 1.5 h on 3 workers; resumable through the cache) and write the records
node scripts/placement-performance/composite-fly.mjs --cache CACHE_DIR --workers 2 --results NEW_DIR/results.jsonl
# aggregate them: NEW_DIR must also hold registry.patch and uncertainty.json (copy them from here)
node scripts/placement-performance/composite-analyse.mjs --composite NEW_DIR
```

The paired uncertainty run (uncertainty.json) was the repository's `scripts/placement-campaign.js --uncertainty-run` (512 draws, seed 26) over ref and both composites, run in the same temporary tree; no script here repeats it (about 20 min wall time).

Every script creates its temporary tree with `mkdtemp` under the system temporary directory and removes it on exit. The tree is the repository's src/, scripts/ and package.json with registry.patch applied by `git apply`, so `git` must be on the PATH. If the code under src/vehicle/placements.js or src/analysis/campaign.js changes so that the patch no longer applies, these scripts stop with a "composite tree" error; the patch then has to be rebased by hand. scripts/placement-performance/generate.mjs reads this directory (results.jsonl, summary.json) for performance.md §7 and §8 and for figures/performance-composite.svg.
