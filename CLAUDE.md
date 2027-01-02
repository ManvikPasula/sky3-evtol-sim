# CLAUDE.md: operating manual for coding agents

Read this first, then [docs/PROJECT_GUIDE.md](docs/PROJECT_GUIDE.md) (context, history, architecture, document map, glossary).

## The project in five lines

- A browser-based 6-DOF physics and flight-control simulator for **Sky 3-1**, a fixed-wing eVTOL of Stanford Student Robotics: vertical take-off, transitions both ways, wing-borne cruise, landing.
- Goal: help the team pick the **most power-efficient design that hovers and transitions stably**. The **final choice is the team's**: reports give evidence and decision guides, never an overall winner.
- Main design: **`tilt-2p2`** (2 front tilt rotors + 2 rear lift rotors that stop in cruise, twin booms, H-tail). Seven presets; 11 motor-placement designs `tilt-2p2@<id>` (`ref` + 10 variants) plus 9 sensitivity designs.
- In cruise the aircraft flies on its **control surfaces**; differential thrust only where it is the better or the only effector (`control.fwDiffThrust: 'auto'`).
- Plain ES modules, **no npm dependencies**, Node 22, `node:test`, three.js vendored. No hardware validation exists: every number is a simulator output.

## Layout

| Path | What |
|---|---|
| `src/core/` | math, RNG, atmosphere, wind/turbulence, RK4, filters |
| `src/physics/` | the plant: `model.js` (6-DOF assembly), `aero.js`, `rotor.js`, `motor.js`, `propulsion.js`, `battery.js`, `ground.js`, `thermal.js` (opt-in thermal network) |
| `src/control/` | `controller.js` (mode manager, INDI, transitions), `vtol.js` (defaults), `mc.js`, `fw.js`, `attitude.js`, `effectiveness.js`, `allocator.js` |
| `src/vehicle/` | `presets.js`, `placements.js`, `builder.js`, `massprops.js`, `schema.js`, `parts.js` (CAD parts), `mesh.js` (STL/OBJ mass properties) |
| `src/sim/` | `simulator.js` (sensors, result status), `mission.js`, `missionMap.js`, `faults.js` |
| `src/sensors/`, `src/px4/` | opt-in raw sensor suite (IMU, baro, WMM mag, GNSS, airspeed, rangefinder); MAVLink codec, PX4 airframe, lockstep SITL bridge ([docs/AUTONOMY_SIM.md](docs/AUTONOMY_SIM.md)) |
| `px4/` | opt-in PX4 v1.18 patch for the tiltrotor front transition ([docs/PX4_TILTROTOR.md](docs/PX4_TILTROTOR.md)); not part of any stored result |
| `src/analysis/` | `trim.js`, `performance.js`, `tradestudy.js`, `requirements.js`, `authority.js`, `liftingline.js`, `uncertainty.js`, `campaign.js`, `structures.js`, `flownLoads.js`, `suggest.js` (configuration suggestions, CG optimizer) |
| `src/ui/`, `index.html` | browser app (`main.js` entry; `mock.js` fallback); Build view `buildView.js`/`buildModel.js`, Autonomy view `autonomyView.js`/`autonomy.js` |
| `scripts/` | CLIs (validation, studies, campaigns, bundle, server, smoke test, PDF) |
| `tests/` | 76 files, 829 tests, one file per topic |
| `docs/` | documentation and **committed results** (see the document map in the guide) |
| `vendor/`, `dist/`, `dev/` | three.js r160; committed single-file build; `dev/scene-demo.html` test bench |

Data flow: `getPreset(id)` → `buildVehicle(params)` → `createPhysics(model)` → `new Simulator(model, opts)` / `runMission` → `summary()` → analysis / UI.

## Commands (4-core machine; up to 2× slower when shared)

| Task | Command | Time |
|---|---|---|
| Dev server | `npm start` → http://localhost:8080 (`node scripts/serve.js 9000` or `PORT=9000`) | instant |
| All tests | `npm test` | 829 tests, ~4 min idle, 6–7 min shared |
| One test file | `node --test tests/vehicle.test.js` | seconds to minutes |
| One mission | `node scripts/run-mission.js tilt-2p2 transition-test` | ~11 s |
| One validation cell | `node scripts/validate.js tilt-2p2 --cases calm --no-write --workers 1` | ~12 s |
| Validation freshness | `node scripts/validate.js --check` | <1 s; exits 3 (STALE) on `4fc7756`, known and harmless |
| Mission matrix / seed sweep | `node scripts/validate.js all --workers 2` / `... --seeds 0,5,9,13 --workers 2` | 610 s / 1754 s |
| Quick trade study | `node scripts/trade-study.js --quick --no-write --workers 2` | ~16 s |
| Trim metrics | `node scripts/physics-metrics.js main` (or `all`, or `tilt-2p2@ref`) | ~7 s |
| Campaign plans | `node scripts/campaign.js --list`; `node scripts/placement-campaign.js --list --cuts none --workers 3` | ~1 s |
| Bundle | `npm run bundle` (`--out`, `--strip`, `--keep-worker-comments`, `--artifact`) | <1 s |
| Browser smoke test | `node scripts/ui-smoke.js` (or `--bundle`, or `--views-only` for the Build / Autonomy views and layouts); needs Playwright + Chromium; `SMOKE_OUT=<scratch-folder>` saves screenshots | minutes |
| PDF | `node scripts/md-to-pdf.js docs/X.md docs/X.pdf`; needs Playwright + Chromium | ~1 s+ |

Playwright must be resolvable by `require()`. If it is installed globally and the PDF or smoke script says it is missing, prefix the command with `NODE_PATH=$(npm root -g)`; otherwise install it outside the repository (never into `package.json`).

Full tables (every study, its outputs, times, workers): PROJECT_GUIDE §7, [docs/VALIDATION.md](docs/VALIDATION.md) §7, [docs/PHYSICS.md](docs/PHYSICS.md) (regeneration table), [docs/placement-study/README.md](docs/placement-study/README.md).

## Conventions

- **ES modules only, no dependencies.** Do not add npm packages. Playwright is optional and used only by `scripts/ui-smoke.js` and `scripts/md-to-pdf.js`.
- **Shared modules run in Node and the browser**: nothing in `src/core|physics|vehicle|control|sim|analysis` may use the DOM, `fs` or `node:` imports. Only `src/ui/` and `scripts/` may.
- **Bundler constraints** (`scripts/bundle.js`): one `import`/`export` statement per line, each starting the line; no import cycles; no reassigned `export let`; dynamic `import()` only with a literal path. `placements.js` must not import `presets.js` (it is handed `getPreset` through `bindPlacementBase`).
- **Units and frames:** SI everywhere, angles in radians; world NED, body FRD; state at the instantaneous CG; preset positions in the datum frame (wing-root quarter-chord). `transition.tiltRate` is a fraction of tilt travel per second. Wind direction = where it comes FROM. See [docs/SPEC.md §0](docs/SPEC.md#0-conventions).
- **Determinism:** every random stream is seeded (`src/core/rng.js`); same seeds → bit-identical results. Never use `Math.random()` in simulation code.
- **Branch on `vtolType`** (`tiltrotor`, `standard`, `tailsitter`, `tiltwing`), never on a preset id.
- **New model features are switches, default off** (as E1–E12 were), so the presets and stored results do not move unless a study turns them on.
- **Header comments:** every module starts with what it does, its sources, and where it deviates from SPEC. SPEC section numbers are cited in code comments: keep SPEC's numbering.
- **Tests:** `tests/<topic>.test.js`, `import test from 'node:test'`, `import assert from 'node:assert/strict'`; fixed seeds; prefer analytic and trim checks to long flights. Add tests for every behaviour change.

## Rules that keep the studies valid

1. **Pre-registration.** Decision rules, hypotheses and fairness rules are fixed before a study flies (e.g. `docs/placement-study/PLAN.md`). Never rewrite pre-registered text. Anything decided later goes in a dated **Deviations** entry labelled pre-flight / during / post-hoc. Label non-pre-registered analyses "reported, not scored" or "exploratory".
2. **No aggregate winner.** Do not sum rows into one score or write "the best design is X". State results row by row and leave the decision to the team.
3. **Never hand-edit generated outputs.** Change the script or inputs and regenerate with the script named in the file's header (PROJECT_GUIDE §7.6). Hand-written status notes at the top of generated `.md` files are dropped on regeneration: add them back. `results/performance.md` and `results/hypotheses.md` of the placement study must stay byte-identical to their generator (a test checks it): no notes there.
4. **Physics, control, vehicle or analysis changes invalidate campaign caches** through the code tag (PROJECT_GUIDE §8.6). That is intended; budget the re-fly.
5. **Carry-over** of cached records to a new tag (`scripts/placement-carry-over.js`) only with a code-path proof that the change cannot reach those runs **and** a bit-identity sample (see `docs/placement-study/results/swirl-fix.md` §3–5, §13).
6. **Regenerate dependent results after a physics or control change**, in order: `validate.js` matrix → seed sweep → `trade-study.js` → other studies. The golden test (`tests/integration.test.js`) fails until the matrix is regenerated.
7. **Rebuild `dist/sky3-evtol-sim.html`** (`npm run bundle`) after any change to `src/`, `index.html` or `vendor/`. No test checks it. The hosted app is https://raw.githack.com/ManvikPasula/sky3-evtol-sim/main/dist/sky3-evtol-sim.html, which serves that file from `main` (not Vercel): it updates only when a rebuilt `dist/` reaches `main`, and raw.githack may cache it for a few minutes.
8. **As-run records stay as written** (research notes, `PHYSICS_AUDIT.md`, PLAN text, finished reports' results). Add a short dated note at the top instead.

## Keep the docs in sync

| You changed | Update |
|---|---|
| plant physics (`src/physics`, `src/core`) | `docs/PHYSICS.md` (and §14 limits), `docs/SPEC.md` §1–§2 if an interface changed |
| controller, sensors, missions, run classification | `docs/CONTROL.md`, `docs/VALIDATION.md` §2 |
| presets, builder, schema, placements | `docs/SPEC.md` §3, README preset table, `docs/PHYSICS.md` §13 |
| UI | `docs/SPEC.md` §7, README "Using the simulator", then rebuild `dist/` |
| a script's flags or outputs | its header comment, README command table, PROJECT_GUIDE §7 |
| regenerated results | the numbers quoted in the matching report and the README; the status line at the top of each regenerated file |
| a requirement threshold | `REQ` in `src/analysis/tradestudy.js`, `checkRequirements` in `src/analysis/requirements.js`, `TRUNK` in `src/vehicle/builder.js`, `LIMITS` in `scripts/validate.js`; PROJECT_GUIDE §2.3 |
| anything a new person needs to know | `docs/PROJECT_GUIDE.md` (timeline, document map) |

## Repository hygiene

- No secrets, credentials or tokens. No personal names or e-mail addresses, and no model identifiers, in repository files. Do not add GitHub owner handles; use relative links.
- No scratch paths (system temp folders, home folders) in committed files; write `<scratch-folder>` instead.
- `.campaign-cache/` is git-ignored and can hold tens of thousands of files; never commit it. `docs/placement-study/campaign/quick/` (written by `placement-campaign.js --quick`) is **not** ignored: delete it or use `--no-write`.
- Large committed files: `docs/placement-study/campaign/results.jsonl` (~40 MB), `docs/campaign-updated/results.jsonl` (~19 MB), `docs/placement-study/results/composite/results.jsonl` (~10 MB), the report PDFs. Do not open them whole; stream or `head` them.
- The team's requirements document is not in the repository and must not be copied into it.
- Commit or push only when asked.

## Gotchas learned in this project

- **`--help` is not safe everywhere.** No `--help` (an unknown flag is ignored and the script runs): `validate.js` (runs the full matrix, overwrites `docs/validation/`), `convergence.js` (full study, overwrites `docs/verification/convergence.*`), `fw-control-check.js` (flies all presets), `run-mission.js`, `physics-metrics.js`, `campaign-report.js`, `placement-flown-loads.js` and `structures.js` (both **overwrite committed placement outputs**), `placement-performance/generate.mjs`, `placement-deltas.js` (prints every delta; harmless), `bundle.js` (rebuilds `dist/`), `serve.js` (takes `--help` as the port: it crashes, or starts the server if `PORT` is set) and `ui-smoke.js` (runs the smoke test). `placement-gear-sensitivity.js` rejects `--help`. Read the header comment instead.
- **Many scripts overwrite `docs/` by default** (`validate.js`, `trade-study.js`, `authority.js`, `drag-budget.js`, `convergence.js`, `uncertainty-study.js`, the placement scripts). Use `--no-write` or `--out <scratch-folder>` for experiments.
- `drag-budget.js` rewrites `docs/DRAG_BUDGET.md` **and** `docs/verification/lifting-line.md` completely (no generated markers).
- `uncertainty-study.js` (full run or `--registry-only`) rewrites `docs/PARAMETER_REGISTRY.md` **without** the placement section: always follow with `node scripts/placement-campaign.js --registry`.
- `validate.js --check` exits 3 on `4fc7756` because default-off placement code entered the hash; spot checks reproduce the stored values ([docs/VALIDATION.md](docs/VALIDATION.md#freshness-at-4fc7756)). A trade-study re-run then drops `transitionRobustness` unless the seed sweep is regenerated first or `--allow-stale-validation` is passed.
- **`tilt-2p2` is not `tilt-2p2@ref`.** The study reference adds segmented boom drag; compare placement variants with `tilt-2p2@ref` only.
- `Simulator.summary().resultStatus` says `ok` where `RESULT_STATUSES` says `pass`; mission criteria are applied only by `evaluateRun` in `scripts/validate.js`. A FAIL can hide a LIMIT (read `reasons` or use `scoreRun`).
- The `control()` / `transition()` helpers in `src/vehicle/presets.js` have different base values from `DEFAULT_CONTROL` / `DEFAULT_TRANSITION` in `src/control/vtol.js`; the preset value is what flies.
- An unknown mission name silently builds `transition-test` (`src/sim/mission.js`). The exception is `custom` (handled in `simulator.js`): `missionOpts.items` is the item list itself, and a `missionMap` with no `missionType` flies its mission this way. `run-mission.js` defaults to `--maxTime 300` and `--cruiseTime 30`, which override the missions' own values (plan missions get cut off; `endurance-sample` flies 30 s).
- `fw-control-check.js --sensors` accepts only `ideal`; anything else silently becomes realistic.
- The parameter editor shows a value only if the design holds it explicitly with the right type (`schemaFor` in `src/vehicle/schema.js`); its `configs` lists name preset ids by hand.
- Hard-coded counts: 7 presets (`tests/vehicle.test.js`, `scripts/ui-smoke.js`, `scripts/bundle.js`), 11 placements (`tests/placements.test.js`, `tests/ui-placement.test.js`, `scripts/ui-smoke.js`).
- `tests/placements.test.js` fails when frozen CG / tail / strike-free numbers in `placements.js` go stale (any tilt-2p2 or builder change can do it): re-freeze with the one-liner in SPEC §3.5 and log a PLAN deviation. `tests/placement-performance.test.js` fails when a trim moves.
- The `campaign.js` cache tag excludes `src/analysis/campaign.js` itself, so a change to criteria or aggregation there does **not** invalidate the cache. The placement campaign re-aggregates only from the cache, not from the committed `results.jsonl`.
- `authority.js` writes its own provenance, so `checkStale` always calls `control-authority.json` stale.
- `md-to-pdf.js` rewrites relative links to the project's GitHub repository; pass `--repo-url` for a fork.
- `serve.js`: the `PORT` variable wins over the port argument. `ui-smoke.js` has a timing-sensitive frame-gap check: run it on an idle machine.
- `setBatteryCurrentHint` in `src/physics/model.js` is a no-op (still called by `src/analysis/authority.js`, the authority screen).
- **The finished placement study is locked to today's `tilt-2p2`.** `tests/placements.test.js` and `tests/placement-performance.test.js` compare the current preset with the committed study outputs, so any change to a `tilt-2p2` value fails them. Re-running the study or changing the lock tests is a team decision (PROJECT_GUIDE §8.8).
- The bundle is 3,918 KiB (about 3.83 MiB) of its 4 MiB limit (`scripts/bundle.js` fails above it); the embedded worker is comment-stripped by default (`--keep-worker-comments` turns that off, and the file then goes over the limit).

## Where to look first

| Task | Start with |
|---|---|
| physics bug or model change | `docs/PHYSICS.md` (code map at the top), the module header, `tests/<topic>.test.js` |
| controller behaviour, tuning, missions | `docs/CONTROL.md` §1, §11–§14, §17 |
| a failing validation case | `docs/VALIDATION.md` §2–§3, `scripts/validate.js` (`CASES`, `LIMITS`, `evaluateRun`) |
| a preset, parameter or placement | `docs/SPEC.md` §3 and §3.5 |
| a value of an existing preset (motor KV, battery size, a mass) | `docs/SPEC.md` §3.5, "Changing a value of an existing preset"; PROJECT_GUIDE §8.8 |
| a requirement grade | `src/analysis/requirements.js` header, PROJECT_GUIDE §2.3, `docs/TRADE_STUDY.md` |
| the design decision | `docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md` §2, `docs/MOTOR_PLACEMENT_STUDY.md` "At a glance", `docs/TRADE_STUDY.md` "Decision guide" |
| re-running a campaign or study | `docs/campaign-updated/README.md`, `docs/placement-study/README.md`, `docs/uncertainty/README.md` |
| autonomy code, PX4 SITL, sensors, maps, CAD parts, thermal, flown loads | `docs/AUTONOMY_SIM.md`; PX4 patch `docs/PX4_TILTROTOR.md`; mesh import and suggestions `docs/CAD_AND_SUGGESTIONS.md`; the Build and Autonomy views SPEC §7.7–§7.8 |
| the browser app | `docs/SPEC.md` §7, `src/ui/main.js` header, README "Using the simulator" |
| what changed when | PROJECT_GUIDE §3, `git log` |
