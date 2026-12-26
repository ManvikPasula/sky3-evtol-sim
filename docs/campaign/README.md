# Design-comparison campaign — method and reproduction

> **Status: historical record (campaign-2, 2026-12-22), superseded by [campaign-updated/](../campaign-updated/README.md) (campaign-3).** The results in this folder were flown on the pre-audit physics with the builder's nominal parameters and are not regenerated. They back the historical report [DESIGN_COMPARISON_REPORT.md](../DESIGN_COMPARISON_REPORT.md). The **method** below (groups G1–G13, common random numbers, sensors, decision rules, envelope rule, composed energy, cache) is still the base that campaign-3 builds on, so this file stays the method reference. The commands and defaults in "Reproduce" are those of commit `0e6c1bb`; on today's code the same scripts run campaign-3 and write to `docs/campaign-updated/`.

Compares the three Sky 3-1 candidates — **tilt-2p2 (main design)**, **quadplane** and **tailsitter-quad** — over a wide
grid of aircraft variants, mission plans and environments. Each design flies at its own design cruise speed
(tailsitter 18 m/s, the others 17 m/s) unless a group varies the speed. Off-design variants keep each design's own
motors, props and pack unless the variant is the pack. Nothing is tuned per design; the simulator, controller and pass
criteria are the ones used by `scripts/validate.js`.

Code: `src/analysis/campaign.js` (scenario registry, variant builders, executors, statistics, composed energy,
rendering — a pure module), `scripts/campaign.js` (CLI, worker pool, resumable cache), `tests/campaign.test.js`.
Outputs: `docs/campaign/results.jsonl`, `summary.json`, `summary.md`.

> **campaign-3 (re-run on the audited physics).** This directory is the campaign-2 record on the earlier physics and
> is not regenerated. The code is now `CAMPAIGN_VERSION = 'campaign-3'`, and its CLIs default to
> `--out docs/campaign-updated`. The changes are documented in
> [`docs/campaign-updated/README.md`](../campaign-updated/README.md):
> - D-G1 scoring: success requires no operational-limit violation; DOMAIN-only runs are checked both ways, and a row
>   whose decision changes reads "not established (model domain)";
> - the time-averaged VRS gate (D-G1b);
> - G8 with 6 seeds and G9 with 4 (appended, common random numbers);
> - G11 joint registry draws;
> - G12 scored with D-G1 under the `fwDiffThrust: 'auto'` policy;
> - new groups G14 (servo faults), G15 (model-form sensitivity, not scored), G16 (low-charge, cold-soaked landing) and
>   G17 (reported margins);
> - the G6 flown reference-mission check;
> - the uncertainty-study attachment on energy rows;
> - a fix of the instant-back-hand-over "back checks only" filter.
>
> The rules below are otherwise unchanged. Where the audit showed one of them unsound — success ignoring battery, servo
> and structural limits; G12's outcome-only safe landing; the back-check filter reading gate names — the campaign-3
> README says so. To reproduce this directory's own numbers, check out the commit that wrote them: the cache keys
> include the physics source hash.

## Reproduce

*Note added 2026-12-25: to reproduce this folder, check out commit `0e6c1bb` first. On later code the defaults below differ: `--out` defaults to `docs/campaign-updated` and the code tag is campaign-3, so every run is flown again. Do not point today's scripts at `--out docs/campaign`: they would overwrite this record with results from the current physics.*

```sh
node scripts/campaign.js --list                     # expansion: runs per group and estimated CPU time, runs nothing
node scripts/campaign.js --workers 4                # full campaign (resumable; writes docs/campaign/*)
node scripts/campaign.js --groups G8,G9 --workers 2 # selected groups
node scripts/campaign.js --quick --no-write         # smoke test: reduced grids, 1 seed, prints summary.md
```

Flags: `--groups G1,…` (default all), `--designs` (default all three), `--seeds 0,5,9` (overrides every group's seed
list), `--workers N` (default 2 — the machine is shared; 0 = run in the main thread), `--quick`, `--out DIR`
(default `docs/campaign`), `--no-write` (print `summary.md` to stdout, write no outputs), `--force` (ignore the cache),
`--cache DIR` (default `.campaign-cache/`, git-ignored), `--list`.

**Cache / resume.** Every run's result is written to `.campaign-cache/<key>.json` as soon as it finishes. The key hashes
the code version tag and everything that determines the result: design, variant, method, environment (canonicalised:
still air without turbulence or gusts is "calm"), mission and its options, seed, sensor profile, faults, plant
perturbation, maxTime and the steady-flight check flag — not the group or scenario label, so a run shared by two groups
is flown once. The code version tag is `CAMPAIGN_VERSION` plus a SHA-256 of every source file under
`src/{core,physics,vehicle,control,sim,analysis}` (except the campaign module itself) and `scripts/validate.js`: any
physics, control or criteria change invalidates the whole cache. Bump `CAMPAIGN_VERSION` when the campaign's executors
or metric extraction change. Failed runs (exceptions) are reported and not cached. An interrupted campaign (Ctrl-C)
resumes where it stopped.

**Stages.** G6's verification flights depend on the trim basis and the flown basis missions (the max-range and
hover-only plan durations follow from the battery), so the registry is re-expanded after each stage until no new run
appears (normally two stages).

**Runtime.** Measured: one 30-s-cruise transition mission ≈ 6–8 s wall on one core (≈ 15–17× real time), a quick
trim evaluation ≈ 0.2–1.5 s. The full campaign is ≈ 1,610 runs (≈ 1,450 flown, ≈ 60 sim-hours), ≈ 3.4 CPU-hours
(stage 1 ≈ 3.3 h incl. the G6 plan flights that do not depend on the basis; stage 2 ≈ 10 min: survey, max-range,
hover-only): **≈ 55–60 min with 4 workers**, ≈ 1 h 50 min with 2. The longest single run (60-min survey / ~80-min
max-range plan) takes ≈ 4–5 min. `--list` prints the current estimate; the `--quick` run (91 runs, 3 min 23 s on 2
workers) matched its estimate within 2 %.

## Rules fixed before any result was looked at

These were written into the code and this document before the first campaign run; they are not changed after seeing
results.

**Common random numbers.** Every design flies the same seeds: simulator seed `1 + s` (sensor noise, pitot scale error),
turbulence seed = per-direction base + `s`. The bases equal `scripts/validate.js` (transition missions: 11/12/13 for
wind from 0/90/180°, 20 + direction otherwise; hover: 4/3 for 0/90°, 30 + direction otherwise). Default seeds
`[0, 5, 9]`; groups that state two seeds use `[0, 5]`. `--quick` uses each group's first seed.

**Sensors.** Robustness flights use the `realistic` profile (EKF2-class navigation errors, 2 % 1σ pitot scale error per
seed). Energy flights (G5 flown, G6, G13 flown) use the trade study's `MISSION_SENSORS` (realistic, pitot scale error 0)
so that an airspeed calibration error does not masquerade as a design difference.

**Pass criteria.** `scripts/validate.js evaluateRun` with its `LIMITS`, unchanged: finished without crash, worst
touchdown vz and |v| ≤ 1.5 m/s, touchdown tilt ≤ 15°, |load| ≤ 2.5 g; transition missions add front/back altitude loss
and balloon < 3 m, back-transition stall load ≤ 0.25, cruise speed margin ≥ 1.15 V_s, no transition abort; plan
missions (delivery, inspection, go-around, survey) get the same transition checks on their worst front / back phase;
hover-gust adds the 4 m gust-hold limit; calm 60-s-cruise robustness runs (G11 calm) add the steady-flight limit-cycle
checks exactly as validate.js's calm / mismatch cases.

**Outcome classes** (every flown run; deciding in G12): *safe landing* — landed (mission complete or a quad-chute
landing) with worst touchdown vz and |v| ≤ 1.5 m/s and tilt ≤ 15°; *hard landing* — landed upright but faster;
*loss of aircraft* — crash, tip-over (> 15°) or not landed by maxTime.

**Decision rules.** Every summary row names one deciding metric, gives its value per design, the winner or tie, the
margin and the number of runs per design.

| metric class | winner only if | otherwise |
|---|---|---|
| pass / success rate (robustness) | its 95 % Wilson score interval does not overlap the runner-up's | tie between the best and every design whose interval overlaps the best's |
| energy, power, Wh/km, endurance, range, hover minutes, pack temperature rise | better than the runner-up by > 3 % (worse/better − 1) | tie with every design within 3 % of the best |
| continuous robustness (hold error, altitude loss, touchdown speed) | mean > 25 % better ((worse − better)/worse) **and** the per-run spreads [min, max] do not overlap | tie |
| envelope (max wind on a grid) | ≥ 2 grid steps higher, or 1 step higher with disjoint Wilson intervals of the pooled success at the runner-up's first failing wind | tie |

A design without a value (no trim, infeasible, run missing) is excluded from an energy decision and named in the row
notes; infeasibility is reported with numbers, never hidden. Capability margins (T/W, cell current, wind margin,
requirement status) are reported in the tables against their thresholds, not scored. The scoreboard counts rows won and
rows tied; rows are not weighted — read the group tables.

**Envelope definition** (G8, G9). The largest grid wind w such that at every wind ≤ w and every direction flown at that
wind at least 2/3 of the seeds succeed. G8 success = validate.js pass; G9 success = no crash, mission finished and the
controller hold error < 2 m (the "true" hold error, which adds the GNSS/EKF drift common to all designs, is reported
alongside).

## Groups

Unless stated, flown robustness runs use the transition-test mission (take-off, 4 s hover, front transition, 30 s
cruise at the design speed, back transition, 4 s hover, landing; maxTime 300 s) and the validate.js environments
"calm" and "6.5 m/s with Dryden 'auto' turbulence from 0/90/180°". Trim evaluations use the trade study's quick
`evaluatePreset` (power curve, endurance with sag and temperature after the estimated VTOL segments and a 20 % reserve,
graded static T/W with pack sag, full-throttle cell current, 10 m/s wind hover trim, reference-mission energy with
estimated transitions — within 0.6 % of the flown reference mission for all three designs) and `checkRequirements`.

| group | question | grid | deciding metric(s) |
|---|---|---|---|
| G1 payload | coping with 0–3 kg on the same hardware | trim 0…3.0 kg step 0.5; flown 0/1.5/2.5/3.0 kg × calm + 6.5 m/s 0/90/180° × seeds 0/5/9 | reference-mission energy; pass rate |
| G2 empty-mass growth | sensitivity to a heavier airframe | +0/5/10/15/20/30 % airframe mass (point mass at the nominal CG); flown 0/15/30 % × calm + 90° | reference-mission energy; pass rate |
| G3 battery | pack size, CG and stability | 6S3P…6S6P, battery position fixed (CG shift and static margin reported); smallest pack meeting 45 min + 20 % reserve at 15 °C and −10 °C soaked / pre-warmed; flown 3P/6P calm | endurance 15 °C; pass rate |
| G4 size | smaller / larger airframe on the same propulsion | scale k = 0.85/0.92/1/1.08/1.15; span-only −0.3…+0.3 m; SKY3-012 prop clearance, SKY3-014 transport, packaging; flown extremes × calm + 90° | reference-mission energy; pass rate |
| G5 cruise speed | cheapest per km, best-range / best-endurance speeds | trim 13…24 m/s; flown 15/17/20/22 m/s calm, 60 s cruise, energy-corrected steady power vs trim | Wh/km; V_be endurance; V_br range; pass rate |
| G6 mission plans | least energy per mission type, feasibility, crossovers | reference 45 min, short hop 2 × 5 km, delivery 3 × 4 km, inspection 3 × 120 s / 2 km, survey 60 min loiter at V_be, max range at V_br, hover-only, dash 30 min at 22 m/s, go-around | plan energy; range; hover minutes |
| G7 temperature × elevation | hot / cold / high | −10/0/15/25/40 °C × 0/1000/2000/3000 m trim (with pack temperature over a full-endurance mission); flown corners (−10/0), (40/0), (15/2000), (40/2000), (40/3000) × calm + 90° × seeds 0/5 | endurance; pass rate |
| G8 wind envelope | max wind for the transition mission, heading sensitivity | 0/3/5/6.5/8/10/12 m/s × from 0/45/90/135/180° × seeds 0/5/9, Dryden 'auto' | pass rate per wind; envelope; altitude loss and touchdown speed at 6.5 m/s; energy at 6.5 m/s |
| G9 hover gust hold | position hold in wind + gust | hover-gust (40 s hold) 0/4/6.5/8/10/12 m/s × gust 0/3.5/6 m/s × 0/90/180° × seeds 0/5 | controller hold error; max wind for < 2 m hold per gust amplitude |
| G10 turbulence | intensity at the operations wind | none/light/moderate/severe × 0/90° × seeds 0/5/9 at 6.5 m/s | pass rate; altitude loss |
| G11 mismatch & sensors | real aircraft ≠ model; worse sensors | plant mass +15 %, thrust −8 %, CG ±3 cm, inertia ±20 % (realistic sensors); sensors ideal/realistic/degraded (nominal plant); each calm (60 s cruise + steady checks) and 6.5 m/s 90° × seeds 0/5/9 | pass rate |
| G12 rotor failure | inherent tolerance of one motor failure / 50 % blade loss | every rotor × fail at hover +5 s, front +2 s, cruise +10 s, back +2 s; degrade 50 % at hover / cruise; calm + 90° × seeds 0/5 | safe-landing rate |
| G13 pack temperature | cold soak vs pre-warm; heat | −10/0 °C soaked vs pre-warmed (+20 °C); 5-min hover at 40 °C (trim and flown) | endurance; pack temperature rise |

### Refinements of the brief (decided before running)

- **Shared runs.** Identical runs across groups share one cache entry (e.g. G1's nominal-payload wind runs are G8's
  6.5 m/s 0/90/180° cells). A variant equal to the design's own payload / pack is the nominal aircraft.
- **Deterministic duplicates removed.** G8 at 0 m/s flies one direction (calm; seeds still vary the sensor noise);
  G9 at 0 m/s without a gust flies one direction; G11's ideal sensors in calm air fly one seed (no noise source at all).
  Counting identical runs three times would inflate n in the Wilson interval.
- **G12 per rotor.** Every rotor is failed in turn (tilt-2p2 4, quadplane 5, tailsitter 4) instead of one per role/side:
  front and rear lift rotors of the quadplane and upper and lower rotors of the tailsitter share role and side but not
  consequences. Rates weight every rotor equally, i.e. they estimate the probability of a safe landing given one random
  motor failure; a design with more rotors has more cases. The transition-test hover is extended to 10 s so the hover
  fault fires 5 s into it; fault runs stop 5 s after a landing. **No design has fault detection or fault-tolerant
  control** — this measures airframe + INDI/WLS allocation + quad-chute logic as they are.
- **G2 growth** is a point mass at the nominal CG (builder ballast at the fuselage reference height; the builder's
  wiring/misc fraction grows with it; iterated to hit the airframe-mass target exactly). It adds no inertia — slightly
  optimistic for control, equally for all designs.
- **G4 scale** scales wing, tail (areas k²), fuselage, booms, every rotor hub position and the gear; motors, props,
  tilt-pod pivot offset, tube diameters and the payload / battery / avionics boxes are not scaled (their positions are).
  Structural masses follow from the builder's areal / linear densities.
- **G7** trim endurance is the trade study's estimate with the pack isothermal at ambient (pessimistic in the cold;
  G13 has the self-heating thermal model); the pack-temperature column is the peak over a full-endurance mission
  (lumped thermal model). The corners are flown with the pack starting at ambient.
- **G13 flown cold soak** is not flown: the simulator starts the pack at ambient, so pre-warming exists only in the trim
  model (`coldEnduranceStudy`). The flown part is the 5-min hover at 40 °C.

### Corrections made by the run engineer (before / during the full run; none changes physics, control or a pass criterion)

Found while preparing and sanity-checking the full campaign; each applies identically to every design.

- **`CAMPAIGN_VERSION` campaign-2** (before the full run): flown runs also store diagnostics — landing geometry
  (stop-lead overshoot / fly-back `landings[]`), worst landing miss, quad-chute events with reasons, attitude tracking,
  energy per phase, the steady-window statistics behind validate.js's limit-cycle checks, and the event trail. The
  quick-run cache entries (campaign-1) are therefore not reused.
- **Energy means over completed flights only.** Mission-energy means of flown robustness runs (G8 energy row and tables,
  G7 corner table, G8 heading sensitivity) use runs that flew the whole plan (finished, no crash, no quad-chute /
  transition abort) and show how many did. A crashed or aborted run's energy is truncated and would flatter the design.
- **G12: a run whose fault never fired** (trigger phase too short, flight ended first) measures nothing about the fault;
  it is excluded and listed in the group notes (none in the full run).
- **Plan speeds the autopilot actually flies (G6) and flown airspeeds (G5).** The fixed-wing outer loop floors the
  airspeed setpoint at 1.25 × the builder's V_s (× √n in a turn, + 1.5 σ_V of turbulence / sensor noise;
  `controllerMinSpeed`): 15.4 m/s for tilt-2p2 and quadplane, 17.3 m/s for the tailsitter at 15 °C sea level. The
  builder's V_s (12.3 / 12.3 / 13.8 m/s) is above the trim power curve's V_s, so trim best-endurance / best-range
  speeds (constrained to ≥ 1.25 V_s of the trim curve) can lie below the floor, where the aircraft flies faster than
  planned. The G6 survey and max-range plans are therefore composed and flown at max(trim-optimal speed, controller
  floor) (survey: the floor in the 120 m turn); the G5 flown table reports the flown airspeed over the steady-power
  window (minimum of the 0.5 s-filtered airspeed over the last half of the cruise, ≤ 0.1 m/s below the window mean;
  the whole-phase mean distance / duration is biased by the speed change after the transition) and compares the flown
  power with trim at that airspeed: agreement within +0.2…+0.8 % for every design and speed. A commanded 15 m/s is
  ≈ 15.4–15.5 m/s for tilt-2p2 / quadplane and ≈ 17.3–17.4 m/s for the tailsitter, whose 15 and 17 m/s runs are the
  same flight. G5's trim rows keep the pre-registered constraint and show the floor alongside.
- **G6 plans resting on a basis flight that failed a validate.js check are flagged** (energy row display and plan-table
  notes). The segment energies of a completed flight are still what the design needs, but the flight was outside the
  pass criteria: the tailsitter's 22 m/s basis (A22) failed back-balloon, and all three of its G5 22 m/s runs failed the
  back-transition checks (balloon in two, back-stall in two; seed 0 failed back-stall only), so
  its dash-energy win is flagged (⚠).
- **CLI cache-only regeneration (`scripts/campaign.js`):** the stage loop stopped as soon as a stage had nothing to run,
  before re-expanding, so a regeneration from a full cache never looked up the stage-2 G6 runs (survey / max-range /
  hover-only verification flights) and wrote them as missing. It now re-expands until the expansion stops growing
  (`stagesDone`); a cache-only run reports all 1613 runs from cache.
- **Stop lead (decided before the delivery / inspection results were looked at):** the PX4 'auto' stopping lead
  (VT_B_DEC_MSS rule with each design's own decelBack) is kept for every design; its overshoot is flown back in hover and
  is part of the measured station-capture energy (basis B) — reported, not calibrated away.
- **Known simulator artefact, reported (G12 sensitivity table, not scored):** after a soft upright touchdown the
  controller's `landed` mode ramps an open-loop collective down over ≈ 1.25 s with the moment-free allocation computed
  on its NOMINAL rotor model. With a degraded (50 % blade) rotor that rotor makes less thrust than allocated and the
  aircraft tips over on its gear ("inverted near ground", ≈ 1.4 s after touchdown). Re-flown with an immediate cut to
  idle at land detection (PX4 / ArduPilot behaviour) the same flights stay upright (max tilt < 1°). The deciding rows
  keep the pre-registered outcome classes; the table shows the rate with these tip-overs counted as safe. Fixing it
  needs a controller change (fast cut or closed-loop attitude during the spin-down) and a regenerated validation matrix.
- **Scoring artefact, reported (G8 / G10 'instant back hand-over' tables, not scored):** in a head wind of about its
  cruise airspeed (G8 10–12 m/s at the 6 m reference, ≈ 12.6–15.1 m/s at 30 m) the quadplane's ground speed is already
  below vHover when the back transition is commanded; with nothing to tilt back (χ = 0) the controller hands over to the
  hover loop in the same step, so the run has no 'back' phase and validate.js scores back-alt-loss / back-balloon /
  back-stall / transitions on null metrics (FAIL). The hover phase that follows shows the hand-over transient (worst
  2.0 m loss / 2.7 m gain in G8, under the 3 m limits); every such run landed safely. The scored rates keep the
  validate.js rule; the tables show which failures depend on it. Only the quadplane triggers it (tilt-2p2 must tilt
  its rotors back first; the tailsitter has its own pitch-based hand-over).

### G6 composed mission energy

A plan's energy is composed item by item over the exact item list `src/sim/mission.js buildMission` produces for it:

- **Segment energies per design**, measured in flown calm missions with energy sensors, seed 0: basis A =
  transition-test at the design speed (take-off phase E_TO; mean hover power P_H; front transition booked to steady
  cruise E_FT = front phase + (first cruise phase − P_trim × its duration); back transition E_BT; landing + landed
  E_LD; the hover-gate wait beyond the commanded holds, booked per front transition); basis A22 = the same at 22 m/s
  for the dash; basis B = one delivery leg (station capture after a back transition onto a point: hover phases between
  the back transition and the landing).
- **Cruise / loiter power** from trim at the plan speed (`fwTrim`, 15 °C; loiter adds the coordinated-turn induced-drag
  increase (n² − 1)·k·W²/(qS)·V/η_p with the design's polar k). A front transition followed by a speed other than the
  basis speed adds ½m(V² − V_b²)/η_p. A cruise leg to a point ends at PX4's stop lead
  (V² − v_h²)/(2 a_dec) + v_h²/(2 a_h), as the mission sequencer does.
- **Cold (−10 °C)**: cruise powers trimmed at −10 °C, VTOL segments scaled by the trimmed hover-power ratio.
- **Feasibility** with the lumped-thermal battery model (sag, temperature, self-heating; the pack starts at ambient —
  "cold-soaked" at −10 °C): the plan's VTOL energy is flown as hover time at P_H, the wing-borne part at its power;
  feasible when the 20 % reserve stays intact; margin = available / required − 1. Max range = cruise at V_br until the
  reserve; hover-only = hover until the reserve.
- **Verification**: every plan is flown in full on tilt-2p2 and the reference plan on all three designs; the composed
  energy must agree within 1–2 % (rows flag > 2 %). The verification flights are the evidence that the composition is
  valid for the other designs and plans.
- **Crossovers** (linear in the added quantity, from the reference plan): extra hover minutes (slope P_H/60), extra
  transition pairs (E_FT + E_BT + P_H × gate wait), cruise distance after the VTOL segments (P_cruise/(3.6 V)).

## Limitations

- Trim-based groups use the trade study's estimated transition energies; the flown groups are the check on them.
- The composed energies assume segment energies independent of the plan (same take-off, transitions and landing in
  calm air at 15 °C, scaled for cold air); wind is not composed (G8 covers wind).
- Statistics are per scenario cell with 2–3 seeds: they resolve large differences only; ties are the honest outcome
  for small ones. Wilson intervals with n = 3 are wide; pooled rows (all directions, all rotors) have more power.
- The vehicle builder applies its wiring + misc mass fraction (6 %) to the payload and pack as well, so +1 kg payload
  is +1.064 kg MTOW (G1) and a bigger pack carries 6 % more wiring (G3) — identical for all designs.
- The quick mode (`--quick`) uses reduced grids and one seed: it proves the pipeline, not a result.
