# AGENTS.md

Instructions for coding agents working in this repository. **Read [CLAUDE.md](CLAUDE.md) (the full operating manual) and [docs/PROJECT_GUIDE.md](docs/PROJECT_GUIDE.md) (context, history, architecture, glossary) before changing anything.**

## What this is

A browser-based 6-DOF physics and flight-control simulator for the Sky 3-1 fixed-wing eVTOL (Stanford Student Robotics). The main design is `tilt-2p2`; there are seven presets and eleven motor-placement designs (`tilt-2p2@<id>`). The simulator informs a design decision that belongs to the team: never write that one design is "the winner". Plain ES modules, no npm dependencies, Node 22.

## Essential commands

```sh
npm start                                   # dev server, http://localhost:8080
npm test                                    # 778 tests, about 3–3.5 min idle, 6–7 min shared
node --test tests/vehicle.test.js           # one test file
node scripts/run-mission.js tilt-2p2 transition-test           # one mission, about 11 s
node scripts/validate.js tilt-2p2 --cases calm --no-write --workers 1   # one validation cell, about 12 s
node scripts/validate.js --check            # freshness of stored results (exits 3 on 4fc7756: known, harmless)
npm run bundle                              # rebuild dist/sky3-evtol-sim.html after any src/, index.html or vendor/ change
```

## Rules

- **No new dependencies.** Shared modules (`src/core|physics|vehicle|control|sim|analysis`) must run in Node and the browser: no DOM, `fs` or `node:` imports there.
- **SI units, radians, NED world / FRD body frames**; seeded randomness only.
- **Do not hand-edit generated results** in `docs/`; regenerate them with the script named in each file's header. Many scripts overwrite `docs/` by default: use `--no-write` or `--out <scratch-folder>` for experiments.
- **`--help` is not safe on every script**: `validate.js`, `convergence.js`, `fw-control-check.js`, `structures.js`, `placement-flown-loads.js`, `bundle.js`, `ui-smoke.js` and others ignore it and run. Read the header comment first (list in CLAUDE.md).
- **Study records are not rewritten**: pre-registrations, deviations, the external audit, research notes and finished reports' results. Add a dated note instead.
- **A physics or control change** invalidates the campaign caches and the stored matrices: regenerate in order (validation matrix, seed sweep, trade study, other studies) and update the docs that quote the numbers.
- **Repository hygiene:** no secrets, personal names, e-mail addresses or model identifiers; no scratch paths; never commit `.campaign-cache/`. Commit or push only when asked.
