# Design-comparison campaign on the audited physics (campaign-3) — method notes

> **Status: current** for the three-design comparison (as of 2026-12-25, code `4fc7756`). Flown 2026-12-24 on git `d51dd7e` plus the campaign-3 files, published in commit `c907801`; the report is [DESIGN_COMPARISON_UPDATED_PHYSICS.md](../DESIGN_COMPARISON_UPDATED_PHYSICS.md). **Question:** which of tilt-2p2, quadplane and tailsitter-quad works best in which scenario (payload, mass, pack, size, speed, mission plans, temperature and altitude, wind, gusts, turbulence, model error, motor and servo faults)? **Answer in short:** tilt-2p2 has the lowest nominal mission energy and is the only design without a hard requirement failure, but every energy difference between the three is inside the parameter uncertainty; the tailsitter has the lowest hover power and mass but fails most transitions in wind; 29 of the 156 scored rows are "not established" because tilt-2p2 and quadplane landings in wind reach the edge of the rotor model's vortex-ring domain. Later code changes (the motor-placement study) are switched off for these three presets, but they change the campaign's code-version tag: see [Reproducing on today's code](#reproducing-on-todays-code).

This directory holds the re-run of the design comparison — **tilt-2p2 (main design)**, **quadplane** and
**tailsitter-quad** — on the physics after the physics audit. The original campaign (campaign-2) stays in
`docs/campaign/`, unchanged, as the record of the earlier physics. Its method document,
[`docs/campaign/README.md`](../campaign/README.md), still applies: common random numbers, sensors, the decision-rule
table, the envelope definition, the groups G1–G13 and the G6 composed energy. **This file lists only what campaign-3
changes or adds, and why.**

Code: `src/analysis/campaign.js` (`CAMPAIGN_VERSION = 'campaign-3'`), `scripts/campaign.js`,
`scripts/campaign-report.js`, `scripts/campaign-probe.js`, `tests/campaign.test.js`.
Outputs here: `results.jsonl`, `summary.json`, `summary.md` (campaign), `tables.md` and `figures/` (report),
`probe.md` and `probe.json` (the unscored tailsitter probe, re-run), and [`CHANGES.md`](CHANGES.md): every
pre-registered decision row of campaign-2 against campaign-3, with each change attributed to the physics/control fixes,
the parameter set (D-G2), the scoring rule (D-G1) or the added seeds.

Authorship: the campaign engineer wrote the campaign-3 code and the method sections of this file (Reproduce, Scoring,
What changes, New groups, Uncertainty, Report, Probe, Limitations). The run engineer ran the campaign, the probe and the
attribution re-runs. The run engineer also wrote the sections "Run record", "Sanity audit of the results" and "Fixes made
during the run", plus `CHANGES.md` and §4 of `probe.md`.

## Reproduce

```sh
node scripts/campaign.js --list --workers 3 --out docs/campaign-updated   # expansion and runtime estimate, runs nothing
node scripts/campaign.js --workers 3 --out docs/campaign-updated          # full campaign (resumable)
node scripts/campaign-report.js --in docs/campaign-updated                # figures/ and tables.md
node scripts/campaign-probe.js --workers 3 --out docs/campaign-updated    # unscored probe (needs results.jsonl)
node scripts/campaign.js --quick --no-write --out docs/campaign-updated   # smoke test: reduced grids, prints summary.md
```

`--out` defaults to `docs/campaign-updated` for all three scripts (`campaign-report.js` uses `--in`). `--uncertainty FILE`
(default `docs/uncertainty/results.json`) names the parameter-uncertainty study to attach. The cache works as before:
`.campaign-cache/<key>.json`, with keys that include the physics/control/criteria source hash. The audited physics
therefore invalidates every campaign-2 entry, and nothing is reused from campaign-2.

**Runtime.** The full grid is 2,923 runs (87 simulated hours), plus 2 stage-2 G6 plan flights. The estimate is
7 h 09 min on one core, or **≈ 2 h 23 min on 3 workers** (longest-first schedule). The per-run cost model is calibrated
on the audited physics: 0.089 / 0.066 / 0.065 s of wall time per simulated second for tilt-2p2 / quadplane /
tailsitter. The two quick smokes (119 runs, 2 workers) ran at 0.92× and 1.35× of this calibration while other jobs held the
4-core load average at ≈ 5 and ≈ 6.5. At the heavier load the full run takes **≈ 3 h 13 min on 3 workers**. `--list`
prints both numbers. The two smokes gave bit-identical results (same metrics from a fresh cache).
**Actual:** 2 h 23 min 41 s on 3 workers, with 7.12 h of summed per-run wall time (see "Run record").

### Reproducing on today's code

*Added 2026-12-25 (code `4fc7756`).*

- **The cache does not travel.** `.campaign-cache/` is git-ignored, so a fresh clone has no cached runs.
- **The code-version tag has changed.** It hashes every file under `src/{core,physics,vehicle,control,sim,analysis}` (except `src/analysis/campaign.js`) plus `scripts/validate.js`. The motor-placement study edited some of them, so the tag is now `campaign-3-eada2d70ce1d` instead of `campaign-3-ff53b23bee4c`. A full re-run therefore flies all 2,924 runs again. `--list` on `4fc7756` estimates 2 h 23 min on 3 workers, or about 3 h 13 min on a busy machine (old cache entries are simply not matched, because the tag is part of every run key). The placement-study edits are off or neutral for the three presets, so the results should come out the same; that has been checked for the validation matrix ([VALIDATION.md](../VALIDATION.md#freshness-at-4fc7756)), not for the campaign.
- **Report only.** `node scripts/campaign-report.js --in docs/campaign-updated` needs no flights. Run on `4fc7756`, it rewrote `figures/` and `tables.md` byte-for-byte identical to the committed files.
- **The placement study reuses this runner.** `scripts/placement-campaign.js` drives the same worker pool and cache code with its own cache folder (`.campaign-cache/placement`), its own design list and its own output folder (`docs/placement-study/campaign/`). It does not touch this folder.
- `campaign-report.js` has no `--help`: any unknown argument is ignored and the report is regenerated.

## Run record (2026-12-24, UTC)

| item | value |
|---|---|
| code | git `d51dd7e` plus the uncommitted campaign-3 files; code-version tag **`campaign-3-ff53b23bee4c`** (`codeVersionTag()`; it covers `src/{core,physics,vehicle,control,sim,analysis}` and `scripts/validate.js`, not `src/analysis/campaign.js`). Re-checked after the run: the tree still gives the same tag, so the results are for the code as it stands. |
| command | `node scripts/campaign.js --workers 3 --out docs/campaign-updated` on a 4-core machine. The 4th core ran the probe warm-up (below). |
| part 1 | started 01:20:36. 1,828 of the 2,921 stage-1 runs were done after 1 h 32 min 12 s, when the session was interrupted (usage limit, then a container restart). Each finished run was already in `.campaign-cache/`. |
| part 2 | the same command, resumed from the cache: 1,096 runs flown and 1,828 from cache, then stage 2 (the 3 G6 plan flights, 3 min 50 s). Done at 08:23:27 after 51 min 29 s. |
| totals | **2,924 records, 0 errors.** Wall time 2 h 23 min 41 s on 3 workers (the nominal-load estimate was 2 h 23 min). Summed per-run wall time 25,623 s = 7.12 h on one core (estimate 7 h 09 min). |
| seeds | G8: 0 / 5 / 9 / 101 / 211 / 307. G9: 0 / 5 / 101 / 401. Every other flown group: 0 / 5 / 9 as in campaign-2. G11 joint draws: lhsSeed 3101, 12 draws. Probe: selection 0 / 5 / 9, fresh confirmation 17 / 23. |
| uncertainty study | `docs/uncertainty/results.json` (512 draws, 2026-12-23) attached. Its nominal metrics agree with this campaign's trim within 0.5 %, so it is not stale. |
| report | `node scripts/campaign-report.js --in docs/campaign-updated --out docs/campaign-updated`: 20 figures and `tables.md`. Re-run after the report fixes below. |
| probe | Pre-flight: while the campaign ran, a scratch warm-up script flew every probe stage that does not need `results.jsonl` into `.campaign-cache/probe/`. It used the probe's own job keys and executor on 1 thread and took 63.8 min. Then `node scripts/campaign-probe.js --workers 1 --out docs/campaign-updated` took 2.0 min. It was re-run after the probe text fix below: 0.0 min, all cached, numbers unchanged. Reproducibility: 5/5 campaign cells re-flown by the probe executor are bit-identical. |
| attribution runs (for `CHANGES.md`; scratch, not in the repository) | **D**: a copy of the tree with the old parameter values (presets, body friction coefficient), the old seeds and the old scoring rule, on the audited physics. 1,613 runs, the same grid as campaign-2. Tag `campaign-3-1c925f01aa24`, 0 errors. About 1 h 52 min over three starts, on 1–2 workers, sharing the CPU with the main campaign until its last start. **A / B / C**: re-scores of the campaign-3 records with no new flights. A = old rule, new seeds. B = old rule, old seeds. C = new rule, old seeds. Each took about 1 s from the cache. The method and the exact diff of each copy are in `CHANGES.md` §1. |

## Scoring (lead decision D-G1)

**Success** means the row criterion holds **and** the run has no operational-limit violation **and** no numerical or
solver failure. The row criterion is one of: the `scripts/validate.js` mission criteria; hold < 2 m (G9); safe landing
(G12, G14). Operational limits:
- battery over-current, voltage floor, cutoff, temperature, brownout;
- servo overload;
- tilt prop strike;
- structural load factor (the mission check `load`).

Status counts come from `validate.js evaluateRun` and `src/sim/simulator.js` `scoreRun` / `statusCounts`.

- **DOMAIN-only runs.** A run whose only problem is a rotor-model-domain flag is scored on its criterion. Every decision
  is then re-taken with those runs counted as **failures**; value rows (energy, altitude loss, hold error) leave them out
  instead. If the two decisions differ, the row reads **"not established (model domain)"**. Such a row is listed in the
  summary and in `tables.md` and is not counted on the scoreboard. Rate cells show both counts, e.g. `4/4 (3 if
  DOMAIN-only fail)`.
- **VRS gate (D-G1b).** The gate uses the descent ratio time-averaged over 20 rotor revolutions (more than 1.0
  weight-second of averaged vortex-ring exposure, `RESULT_LIMITS.rotorVrsWs`, makes a run DOMAIN). The 50-revolution window is a pre-registered sensitivity. The instantaneous flag, the
  minimum descent ratio and the Johnson-core exposure are diagnostics. G15 re-scores every G8 / G9 run with each window,
  with no new flights. The landing descent stays 1 m/s.
- **Pre-registered reported rows** sit next to every rate row (the "status, limit and VRS exposure" tables). Per design
  they give:
  - the result-status counts;
  - the operational-limit violations by name;
  - the rotor-model-domain flags by name;
  - the VRS exposure (runs over the gate at 20 rev, 50 rev and instantaneous; maximum averaged, instantaneous and core
    weight-seconds; minimum averaged descent ratio).

  Each group also reports its status counts, and the summary gives campaign-wide counts.
- **Unchanged.** The decision rules are the ones in `docs/campaign/README.md`: Wilson intervals for rates, the 3 % floor
  for energy, 25 % plus disjoint spreads for continuous metrics, and the envelope rule. No physics was weakened, no pass
  criterion loosened and nothing tuned per design.

**Where the audit showed an earlier rule unsound** (these are the reasons for the changes, not tuning):

1. **Success ignored operational limits.** campaign-2 scored the mission criteria alone. A run that browned out the
   pack, over-drew a cell or overloaded a servo, but landed within the touchdown limits, counted as a pass. D-G1 fixes
   this. Because records keep `missionPass`, the mission-only count is still reported.
2. **G12 safe landing was an outcome class only.** A landing with a battery protection event was "safe". It now uses
   D-G1. G12 has a table of D-G1 vs outcome-only rates, so the effect of the change is visible.
3. **The `BACK_CHECKS` filter** in the instant-back-hand-over tables read every failure name. With the audited
   `evaluateRun`, failures also carry operational-limit, model-domain, numerical and solver gate names. A run could
   then count as "failing only on the back checks" while it also had a limit violation, or be excluded because of a
   domain flag. Now a run counts only if:
   - every **mission-category** failure is a back-transition check;
   - it has no operational-limit violation;
   - it has no numerical or solver failure;
   - it has no abort.

   A model-domain flag is ignored here, as in the primary pass. The "→ pass if the hover excursion stood in" count uses
   the D-G1 pass.
4. **The trim-vs-flown energy claim** ("within 0.6 % of the flown reference mission") rested on stored spot checks.
   G6 now flies the 45-min reference plan for every design and tabulates trim estimate vs composed vs flown (audit
   item 6c / G12).
5. **The 3 % energy floor had no parameter uncertainty.** The floor stays the decision rule (audit F26). Every
   energy-class row now carries the uncertainty study's P(rank 1) and the paired 90 % interval to the row's best design;
   see below.

## What campaign-3 changes in G1–G13

- **G8 wind envelope.** Seeds 0/5/9 + **101/211/307** (6 seeds; 3 appended), giving 522 flown runs. The new seeds avoid
  13/17/23 (validate.js and the probe's fresh seeds). With the per-direction turbulence-seed bases, they also avoid
  sharing a turbulence seed with another direction's cell. Common random numbers are unchanged: every design flies the
  same cells with the same turbulence and simulator seeds. Seed-0/5/9 cells keep their campaign-2 definitions; only the
  physics changed.
- **G9 hover gust hold.** Seeds 0/5 + **101/401** (4 seeds), giving 624 runs. With 4 seeds, the envelope rule
  (≥ 2/3 success) needs 3/4.
- **G11 mismatch.** Adds **joint registry draws**. There are 12 Latin-hypercube draws (lhsSeed 3101) of every
  flight-acting entry of the parameter registry (`src/analysis/uncertainty.js` `makePlan`, without the eval-stage
  entries `battery.coldCapacity`, `ops.extraHover` and `transition.energy`). Each draw is flown calm (60 s cruise plus
  steady checks) and in a 6.5 m/s crosswind (30 s cruise). Draws are **paired**: draw *i* uses the same LHS row for
  every design, exactly as in the uncertainty study:
  - a shared entry takes the same quantile;
  - a component entry takes the same value wherever the component is used;
  - a design-scope installation entry is independent per design.

  The **controller keeps the nominal model**. Only the plant (physics instance, rotors, servos, battery, sensor IMU
  offset from the CG shift) is replaced (`installPlant`). Installing the nominal model this way is bit-identical to an
  unmodified run (tested). Rows report the joint-draw rates calm / crosswind / pooled, plus a paired outcome table per
  draw (mass Δ %, CG shift).
- **G12 rotor failure.**
  - Faults at hover / front / cruise / back for every rotor role, with each design's `control.fwDiffThrust: 'auto'`
    (differential thrust as the stage-2 yaw/roll effector in wing-borne flight, where the design has it).
  - Scored with D-G1.
  - New table: cruise motor failure, continue wing-borne vs convert to hover.
- **G6.** Adds the reference-mission check (item 4 above). Plan energies stay composed from the flown basis.
- **Energy rows (G1, G2, G4, G6, G7, G13).** Each has an uncertainty column (see below).
- **All rate rows.** D-G1 scoring and the exposure tables. Metric names now read e.g. `pass rate (D-G1: mission
  criteria, no operational-limit violation)` and `safe-landing rate (D-G1)`.

## New groups

| group | question | grid | rows |
|---|---|---|---|
| **G14 servo faults** | inherent tolerance of a jammed or slowed control-surface / tilt servo (no design has servo-fault detection) | every aileron, elevator / elevon / ruddervator, rudder and tilt servo × `servo-jam` (frozen at its position when the fault fires) and `servo-slow` (slew rate × 0.25) × injected front transition +2 s, cruise +10 s, back transition +2 s × calm + 6.5 m/s from 90° × seeds 0/5/9 (432 runs) | safe-landing rate (D-G1) per kind × phase and pooled; outcome per servo; consequences (attitude, altitude loss, quad-chutes, limit violations, crash reasons). Faults that never fired are excluded and listed. Rates weight every servo equally (tilt-2p2 has 6 servos, quadplane 4, tailsitter 2) |
| **G15 model-form sensitivity** (not scored) | would another defensible model form change a ranking? | one switch at a time: dynamic stall off, tail downwash lag off, flap-aware stall window off (`params.aero` on the vehicle as built, plant and controller model alike), wind estimator `truth-lag` instead of the measured estimator (90° crosswind cells only; D-G7). Cells: G8 calm + 6.5 m/s from 0/90/180° (seeds 0/5/9) and G9 6.5 m/s + 3.5 m/s gust from 0/90/180° (seeds 0/5). Baselines are the identical G8 / G9 runs (same cache keys) | per switch and design: successes baseline → switched, Δ energy / hold error, Δ altitude loss, and whether the cell-family decision changes; VRS gate window table (20 rev gated / 50 rev / instantaneous). `rows: []`, so nothing reaches the scoreboard |
| **G16 low-charge landing** | can each design fly its back transition and landing from 25 % charge, warm and cold-soaked, without a battery protection event? | transition-test started at SoC 0.25 (Simulator `initialSoc`) with the pack at 15 °C, and cold-soaked at −10 °C on a −10 °C day (`packTempC`) × calm + 6.5 m/s from 90° × seeds 0/5/9 | pass rate (D-G1: battery protection events are operational-limit violations) per case; battery table (minimum loaded cell voltage vs cutoff, voltage-floor and below-cutoff time, final SoC, pack temperature) |
| **G17 reported margins** (not scored) | the audit's pre-registered reported quantities (item 6d) | trim: quick `evaluatePreset` of the nominal design and `designAuthority` (src/analysis/authority.js); exposure rows over the flown runs of every other group | landing-state T/W (plain, moment-balanced, worst corner); endurance status, limitsOk and reserve in hover minutes; hover yaw authority; +15 % mass collective margin; end-of-conversion pitch authority (tilt-2p2 P2 end); worst transition-corridor axis; cruise speed–pitch divergence (time to double); battery-limit and VRS exposure; tilt-servo hinge load ÷ stall torque; servo-fault outcomes (G14). Rows have the decision `reported`, so they never count on the scoreboard |

## Uncertainty attachment (audit F26)

The summary attaches the parameter-uncertainty study (`docs/uncertainty/results.json`: `meta`, `nominal`, `summary.rank1`,
`summary.pairs`). It annotates every energy-class row with three things:
- P(rank 1) per design for the matching study metric (`missionEnergyWh`, `enduranceMin`, `enduranceColdMin`,
  `cruisePowerW` for Wh/km and range, `hoverPowerW` for hover minutes);
- the paired 90 % interval of the difference between the row's winner (else its best value) and each other design;
- the study's verdict.

A **win** counts as *robust to parameter uncertainty* only when every paired interval excludes zero in the winner's
favour. The scoreboard shows this as "unc.-robust". The decision itself stays the 3 % floor.

- The study evaluates the **nominal** designs at 15 °C, sea level. On any other row (variants, temperatures, plans,
  flown energies) the interval is a **proxy** and is labelled as such. Rows that match the study exactly: G1 nominal
  payload, G2 growth 0, G4 scale ×1 / span +0, G7 15 °C / 0 m endurance and −10 °C / 0 m isothermal endurance, G13
  −10 °C soaked endurance.
- **Staleness.** The study's nominal metrics are compared with the campaign's own nominal trim. A difference over 0.5 %
  on any design marks the study **STALE** (run on other code or parameters) in the summary, the tables and the figure.
  A `PRELIMINARY` note in the study meta is passed through.
- **Absent study.** If the file is absent, the rows say so (`study absent`). `campaign-report.js` attaches the study
  later from `--uncertainty`, or from `<in>/../uncertainty/results.json`, when `summary.json` has none.

## Report

`node scripts/campaign-report.js --in docs/campaign-updated` writes `figures/*.svg` and `tables.md`.

**New figures:**
- `servo-fault-outcomes` (G14);
- `model-form-sensitivity` (G15: baseline vs switched success share per switch and cell family);
- `uncertainty-rank` (P(rank 1) and paired intervals of the exact-match energy rows).

**New content in `tables.md`:**
- the scoring statement and the uncertainty-study status;
- scoreboard columns for not-established rows and robust energy wins;
- the list of not-established rows with both decisions;
- per group: the status line, the uncertainty column and the exposure tables.

A figure whose data is absent is skipped.

## Probe

`scripts/campaign-probe.js` reads `<out>/results.jsonl` and fills the generated block of `<out>/probe.md`, which here is
the pre-registration of `docs/campaign/probe.md` copied verbatim and marked as a re-run. Changes:
- probe-2 scores with the same D-G1 rule;
- the selection keeps the pre-registered seeds 0/5/9;
- the confirmation keeps the fresh seeds 17/23.

`--out docs/campaign` reproduces the original probe against the campaign-2 records. *(Note added 2026-12-25: only on the campaign-2 code, commit `0e6c1bb`. On later code it would fly the current physics and overwrite the historical `docs/campaign/probe.*`.)*

## Sanity audit of the results (run engineer)

The run engineer ran these checks on `results.jsonl` and `summary.json` after the run (scratch scripts, not in the
repository). Nothing below changed a result, a rule or a criterion.

**Integrity.**
- 2,924 records: 2,921 stage-1 records and the 3 G6 plan flights. 0 errors, 0 duplicate keys, and every group and grid
  cell is populated.
- Every pre-registered row has a decision: 127 decided, 29 not established (model domain) and 11 reported.
- The probe re-flew 5 campaign cells bit-identically.

**Status of the flown runs.**

| design | flown | pass | operational limit | mission fail | model domain (DOMAIN-only) | mission criteria met | D-G1 pass |
|---|---|---|---|---|---|---|---|
| tilt-2p2 | 997 | 405 | 8 | 69 | 515 (431) | 851 | 836 |
| quadplane | 941 | 390 | 6 | 119 | 426 (374) | 773 | 764 |
| tailsitter | 845 | 348 | 3 | 460 | 34 (14) | 365 | 362 |

The status shows the highest-precedence reason only. A run with a domain flag and a limit violation reads "model domain"
and still fails D-G1. Runs with a limit violation of any kind: 43 / 67 / 37.

**Rotor VRS gate on tilt-2p2 and quadplane (investigated; the main reliability caveat of this campaign).**
- Every model-domain status except one is `rotor-vrs`. The exception is a tailsitter `rotor-neg-thrust`.
- The flags concentrate on tilt-2p2 and quadplane landings in wind:
  - runs in wind: 236 of 262 (tilt-2p2), 212 of 238 (quadplane) and 1 of 190 (tailsitter);
  - calm runs: 38 of 239, 3 of 215 and 7 of 167.
- All 29 not-established rows come from this gate. Example: G8 6.5 m/s is 30/30 / 30/30 / 9/30 on the mission criteria,
  but 2/30 / 1/30 / 6/30 with DOMAIN-only runs counted as failures.
- **Diagnostic** (re-flights of the landing in a steady 6.5 m/s head wind, no turbulence, descent above 3 m):
  - In tilt-2p2 and quadplane the body is level (0.5° pitch). The wing carries part of the weight in the wind, so the lift
    rotors carry only 0.63–0.64 W. The rotor's hover inflow v_h falls with thrust. At the 1.0 m/s landing descent, the
    20-revolution descent ratio is −0.18 … −0.24, just above the −0.25 onset. The edgewise ratio μ/λh is 1.15–1.50,
    inside the gate's < 1.5. The land-phase descent of 1.1–1.27 m/s and turbulence push it across. Result: 2.0 and
    1.65 weight-seconds against the 1.0 gate.
  - The tailsitter descends nose-up (81° body pitch, leaning 9° into the wind). Its rotors carry 0.99 W, the descent
    ratio is +0.01 and the exposure is 0.
  - The disk loadings are similar: 120 / 122 / 109 N/m². The gap is therefore rotor unloading by the wing, not rotor
    sizing.
  - Exposure in Johnson's VRS core (descent ratio −1.5 … −0.45) above 1 weight-second occurs in only 28 / 20 / 4 runs.
- **Reading.**
  - The gate does what D-G1b specifies, and the flagged landings rely on the empirical VRS inflow curve, outside the
    momentum-theory domain. The campaign therefore reports these rows as not established instead of choosing a reading.
  - Most flagged points sit at μ/λh 1.15–1.5. Commonly cited VRS boundaries (for example Wolkovitch's) close at an
    edgewise speed near v_h, so the gate's 1.5 is on the conservative side.
  - Settling these rows needs a VRS-capable inflow model validated in that region, or a landing-profile study (descent
    rate and approach attitude in wind). It does not need a looser gate.
  - The gate was not changed (lead decision D-G1b).

**Operational limits** (counted over flown runs; one run can have several):
- tilt-2p2: tilt prop strike 6 (all G4 airframe scale ×0.85), battery voltage floor 8, battery cutoff 8, load 27.
- quadplane: load 58, mostly G8 / G9 at 10–12 m/s with 2.5–3.7 g, which are plausible gust loads. Voltage floor 8,
  cutoff 7.
- tailsitter: load 31, voltage floor 6, cutoff 6.

**G16 cold-soaked low charge: 0/6 for every design.** This is a physical result, not a defect, and it does not separate
the designs. At −10 °C and 25 % charge every design sits at the 2.50 V loaded-cell floor and spends 37–63 s below the
3.0 V cutoff. The pack warms only to −4 … −0.5 °C. The warm-pack crosswind cutoffs (tilt-2p2 2 runs, quadplane 1) last
2.6–6.3 s.

**Plausibility.**
- G6: composed plan energies agree with the flown plans within −0.6 … +1.2 %. Trim against the flown reference mission:
  −0.03 / −0.19 / +0.43 %.
- G7 T/W at 15 °C, 0 m: 1.83 / 1.76 / 1.77. Endurance: 65.8 / 65.4 / 63.7 min (figures match `summary.json`).
- Outliers, all traced to a fault, a climb-away or wind:
  - −6.9 W "cruise power" in a G14 tailsitter elevon jam: a descending mission failure;
  - a 498 m G9 control excursion: a tailsitter climb-away;
  - a 5.12 g G8 tailsitter back transition: a mission failure;
  - 40 landed-phase energies of about −1e-4 Wh: rounding;
  - a −1.8 % trim static margin for the tailsitter at 3 kg payload: a result (G1 trim table).
- Climb-aways: G8 27 and G9 42, all tailsitter, at a median altitude of 1.4–1.75 km. On the campaign-2 seeds: G8 22 → 14,
  G9 21 → 27 (`probe.md` §4).

**Figures.** All 20 SVGs were rendered and read against `summary.json` and the trade study. Three label errors were
fixed (next section). Remaining cosmetic issue: some label leader offsets.

## Fixes made during the run (run engineer)

These are separate from the campaign engineer's campaign-3 code. None of them changes a result, a decision or a cache
key: `scripts/campaign-report.js` and `scripts/campaign-probe.js` are outside the code-version hash, and `PROBE_VERSION`
is unchanged.
1. `scripts/campaign-report.js` `families()` / winner-matrix: rows "not established (model domain)" were not shown. The
   new `ne` count could not increment because of a dangling `else`, which is now fixed. Cells now show `n.e.`, and the
   family totals give 29, the same as the scoreboard. The subtitle explains W / T / n.e., and a note says rows are not
   equally important.
2. `scripts/campaign-report.js` robustness-mismatch figure: the G11 joint-draw rows were filed a second time under "Real
   aircraft differs from the controller's model". They now have their own heading, "Joint registry draws (12 paired
   Latin-hypercube plant draws)".
3. `scripts/campaign-report.js` wind-transition and robustness-mismatch subtitles said "standard pass criteria". The cells
   are D-G1 passes, so they now say so ("DOMAIN-only runs count as passes").
4. `scripts/campaign-probe.js` §3 headings were hard-coded for two G9 seeds ("2/2", "seeds 0 / 5", "n = 2"), while the
   computation already used the four campaign-3 seeds. They now derive from `G9_SEEDS` ("3/4", "n = 4"). No number
   changed.

## Limitations (in addition to `docs/campaign/README.md`)

- **Rotor VRS domain.** Twenty-nine decisions are not established because tilt-2p2 and quadplane landings in wind enter
  the VRS gate (see the sanity audit). Neither reading of those rows (DOMAIN-only runs as passes or as failures) is
  adopted. The rows stay open until the rotor model is validated there.

- **Joint draws.** Twelve joint draws per environment measure robustness to the registry's spread. A pass rate over 12
  draws has wide Wilson intervals, so it can show a fragile design but rarely separate two robust ones.
- **G14 weighting and fault model.** G14 weights servos equally, and a design with fewer servos has fewer (individually
  more critical) cases. The jam freezes the servo at its position when the fault fires. A hard-over is not modelled.
- **G15 scope.** G15 switches model forms one at a time on a reduced grid. Interactions are not covered.
- **Estimator.** The `truth-lag` estimator uses privileged information (the true wind). It bounds how much the measured
  estimator costs; it is not a realistic alternative.
