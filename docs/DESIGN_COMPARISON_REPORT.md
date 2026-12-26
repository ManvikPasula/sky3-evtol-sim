# Sky 3-1 design comparison: tilt-2p2, quadplane, tailsitter-quad

> **Historical record (2026-12-22), superseded.** This was the first wide-coverage comparison of the three main designs (campaign-2: 1,613 runs in 13 scenario groups, data in [campaign/](campaign/README.md)). It reflects the simulator before the external physics audit ([PHYSICS_AUDIT.md](PHYSICS_AUDIT.md), response in [PHYSICS_AUDIT_RESPONSE.md](PHYSICS_AUDIT_RESPONSE.md)) and the builder's nominal parameters. Its numbers and verdicts are superseded. The current comparison is [DESIGN_COMPARISON_UPDATED_PHYSICS.md](DESIGN_COMPARISON_UPDATED_PHYSICS.md) ([PDF](DESIGN_COMPARISON_UPDATED_PHYSICS.pdf)), and [campaign-updated/CHANGES.md](campaign-updated/CHANGES.md) explains every verdict that changed and why. The commands in section 5 reproduce this report only on its own commit (`0e6c1bb`): on today's code the same scripts fly campaign-3 and write to `docs/campaign-updated/`.

**Tilt-2p2 (main design: two front tilt rotors, two rear lift rotors).** The front rotors lift in hover and tilt forward for cruise, so there is no separate pusher and only the two rear rotors ride along stopped. It is efficient in cruise, has the highest summed T/W of the three (its front rotors saturate first, finding 4), a gradually vectored transition and a CG that tolerates payload changes. The costs are two tilt mechanisms (servo, pivot, wiring through a moving joint) to build stiff and maintain, front props that compromise between hover and cruise (the highest hover power of the three), and less mature autopilot support than a quadplane. Losing a rear rotor is fatal without fault-tolerant control. In the campaign it tied the quadplane as the most robust design and used 1–3 % less energy on cruise missions but 1–3 % more on short hops and hover-heavy plans (ties under the 3 % rule). Its weak spot was hover in 10 m/s crosswinds or tailwinds, where this controller has no weathervane mode.

**Quadplane (four fixed lift rotors plus a separate pusher).** Lift and cruise are separate systems with no tilting parts, so it is the easiest of the three to tune and repair and has the most mature PX4/ArduPilot support. The transition is gentle: the lift rotors hold the aircraft until the wing takes over, and they hold a gusty hover well. The price is four stopped rotors and their booms carried through every minute of cruise, the most drag and dead mass of the three: 2.6–4.8 % more energy per km than tilt-2p2 at 14–24 m/s, and the lowest summed T/W (1.81 against the 1.8 requirement), leaving little room for mass growth, although its evenly loaded rotors give the most thrust before any one saturates (finding 4). A pusher failure is harmless; a lift-rotor failure is not. In the campaign it held hover position best and tied tilt-2p2 for robustness (both ties under the rules), was never the cheapest in cruise, and tied for cheapest on short trips with landings.

**Tailsitter-quad (four-rotor flying wing that hovers nose-up).** With no booms, tail or tilt mechanisms (only its upper rotor pair stops and folds in cruise) it is the lightest, with the fewest actuators, the lowest hover power and the least drag at high speed. The costs are in control and handling: the aircraft pitches through 90° in each transition and slows the wing to near stall on the way back; the flying wing tolerates only a narrow CG range; the payload tilts with the airframe; in hover the wing stands broadside to the wind unless turned edge-on; and every rotor is needed. In the campaign it was cheapest for hover-heavy plans and fast cruise, but with this controller it passed only 3 of 15 transition missions in the 6.5 m/s operations wind (all landed safely) and climbed away in stronger winds. Retuning (an unscored probe) fixed a fifth to a third of its failures at 6.5 m/s and below; most others fail only a stall-at-speed check that needs flight data to calibrate.

---

## 1. Scope and caveat

**Scope.** 1,613 simulated runs (1,475 closed-loop flights and 138 trim evaluations, about 47 simulated flight hours) in 13 scenario groups, scored on 144 pre-registered decision rows, plus one unscored tailsitter tuning probe (section 3.7). Simulator and campaign code at commit `0e6c1bb`, code version tag `campaign-2-f0467c611aab` (a hash of every source file under `src/core`, `physics`, `vehicle`, `control`, `sim` and `analysis`, except the campaign module itself, and of `scripts/validate.js`). Report date 2026-12-22.

**Caveat.** Nothing here has been validated against bench or flight data from team hardware. Every number is a simulator output, flown by this project's own controller (not PX4 or ArduPilot), and small differences can reverse once real thrust, drag and mass are measured.

**How to read it.** Values are listed **tilt-2p2 / quadplane / tailsitter** unless stated. "Tie" means the pre-registered rule could not separate the designs. Source numbers are in [campaign/summary.md](campaign/summary.md) (generated from `summary.json`), [campaign/tables.md](campaign/tables.md) and, for the probe, [campaign/probe.md](campaign/probe.md). Section 5 explains the method.

---

## 2. Bottom line

![Winner matrix: wins and ties per scenario family](campaign/figures/winner-matrix.svg)

*How to read the matrix:* a "tie" can hide uniformly poor results. In the rotor-failure rows the tailsitter is "tied best" in 6 of 7 rows, yet it lost the aircraft in every full motor failure. The scoreboard (wins / ties out of 144 rows: 5 / 120, 0 / 112, 16 / 55) is unweighted. The tailsitter's 16 wins are all energy or thermal rows. Read the table below, not the count.

### Most significant findings

1. **Two designs fly robustly in this simulator; the third does not.**
   - Tilt-2p2 and quadplane passed 15/15 transition missions at the 6.5 m/s operations wind and share a 10 m/s wind envelope. The tailsitter passed 3/15 and its envelope is 3 m/s (G8).
   - Across the same 276 fault-free transition-mission cells flown by every design, the pass counts were 260 / 252 / 89. That total is descriptive, not a pre-registered row.
   - **Retuning does not close the gap** (unscored probe, section 3.7). The best of six pre-registered settings of existing parameters recovered 7 of the tailsitter's 20 failures at 6.5 m/s and below (35/48 against 48/48, still disjoint) and 3 of 16 on fresh seeds.
   - Half of those 20 runs fail only the stall-at-speed check in an otherwise safe flare, which only flight tests can judge.

   *Confidence: high that the tailsitter is worse with this controller* (disjoint intervals in every pooled row, for example model mismatch 36/36 / 36/36 / 18/36). *Medium that the real aircraft would be as far behind*: a tailsitter-specific transition and weathervane strategy remain untested.
2. **Tilt-2p2 against quadplane on energy is a tie.** Tilt-2p2's reference-mission energy is 1.2–2.8 % lower across payload 0–3 kg and 1.4–2.8 % lower across airframe size and span. It clears the 3 % rule only at +30 % empty mass (3.4 %), with a 6S6P pack (4.0 %), at 13 m/s cruise (6.3 %) and in endurance at its best-endurance speed (5.0 %), a speed below its autopilot floor (as is the quadplane's). On short trips with landings and hover-heavy plans the order reverses: tilt-2p2 needs 1.2–2.8 % more than the quadplane (short hop, delivery, inspection; also ties). *Confidence: low that the order survives hardware data.* Design-specific model uncertainty is about 2–5 %: a 4 % zero-lift drag error on one design closes the gap ([TRADE_STUDY](TRADE_STUDY.md)).
3. **The tailsitter's energy advantages come from its low mass (MTOW 7.32 against 8.14 / 8.16 kg) and cheap hover, and they are narrow.**
   - Hover-only endurance is 16.9 min against 14.6 (tilt-2p2) and 15.4 (quadplane), 9.8 % over the quadplane.
   - The inspection plan (3 × 120 s hover) needs 3.7 % less energy.
   - At 20–24 m/s it needs 3.2–5.9 % less energy per km.
   - It becomes cheaper than tilt-2p2 after 3.92 min of extra hover on the reference plan.

   It loses on time-based cruise plans: +4.7 % on the 45-min reference plan and +14.4 % on the 60-min survey, which it cannot fly as slowly as the others (autopilot airspeed floor 17.3 m/s against 15.4 m/s). *Confidence: medium. Lower hover power is a robust physical effect, but its 22 m/s flights failed the back-transition checks.*
4. **Thrust margin is the weak point every design shares.** Nominal T/W is 1.89 / 1.81 / 1.84 against the 1.8 requirement (SKY3-009a). All three fall below it at 2 kg payload, at every temperature of 0 °C or below (1.64–1.69 at 0 °C and 1.50–1.54 at −10 °C, sea level), and at 1000 m on a 15 °C day. The quadplane and tailsitter also fall below it at +5 % empty mass, tilt-2p2 at +10 %.
   - That graded value sums the full-throttle thrust of all hover rotors. The thrust available before the first rotor saturates at its moment-balanced hover share (the collective thrust the aircraft can command while still holding pitch and roll balance) is lower: 1.75 / 1.79 / 1.75 at the design point. On that reading none of the three reaches 1.8, and the order changes. The quadplane's evenly loaded lift rotors lead at every payload from 1 kg and at every mass-growth level (1.74 against 1.70 / 1.70 at +5 %). Tilt-2p2's front tilt rotors and the tailsitter's upper rotors are the first to saturate.
   - At −10 °C this moment-balanced value is 1.40 / 1.48 / 1.46 at sea level, above SKY3-008's 1.3 fail limit. At 2000 m it is 1.24 / 1.30 / 1.28, which fails SKY3-008 for tilt-2p2 and the tailsitter.

   *Confidence: high in the direction (same models for all); the magnitude needs a thrust stand.*
5. **Hover in wind: the quadplane holds position best (a tie with tilt-2p2 by rule); tilt-2p2 is limited by crosswind and tailwind.**
   - Wind envelopes for a hold within 2 m are 8 / 10 / 6.5 m/s without a discrete gust. Holds within 2 m succeeded in 80 / 93 / 57 of 104 runs; the tilt-2p2 and quadplane intervals overlap, so the first two tie (G9).
   - At 10 m/s, tilt-2p2 holds within 0.45 m head-on, but its mean hover power reaches 1968 W in a crosswind against 1015 W head-on. The hover hold has no weathervane mode.
   - At each design's best heading (an approximation from the same records, section 3.7) the envelopes would be about 12 / 12 / 8 m/s without a gust and 10 / 12 / 8 m/s with a gust. Tilt-2p2's crosswind penalty therefore looks mostly like the missing weathervane, and the tailsitter stays last.
   - The tailsitter climbed away during take-off or hover in 43 runs at 8–12 m/s, hovering broadside to the wind at its lean limit.
6. **No design survives a single motor failure reliably** without fault-tolerant control. Safe landings were 8/64, 16/80 and 0/64 (G12).
   - All 16 quadplane safe landings are pusher failures.
   - All 8 tilt-2p2 safe landings are front tilt-rotor failures.
   - A lift-rotor failure lost the aircraft on every design.

   A 50 % blade loss is survivable for all three once a simulator landed-mode artefact is removed (16/16, 20/20, 16/16).
7. **Cold weather needs the 6S4P pack on every design, and the cold ranking is model-dependent.** With the self-heating battery model, cold-soaked endurance at −10 °C is 58.3 / 57.7 / 56.4 min (tilt-2p2 and quadplane tie; the tailsitter is 3.5 % below tilt-2p2, G13). The tailsitter's −10 °C "wins" in G7 (4.2–19.5 %) come from an isothermal-pack assumption that is known to be pessimistic, and G13 reverses the order.
8. **Geometry and payload flexibility favour tilt-2p2 (rule checks, not scored).** Tilt-2p2 is the only design that passes prop clearance, sedan-trunk transport and internal packaging at every size from ×1 to ×1.15 and at every span. The quadplane's fuselage stops fitting the trunk at +8 % scale, and its prop clearance fails at −8 %. The tailsitter's static margin falls from 21.3 % (0 kg) to −1.8 % (3 kg, SKY3-007 fail) because its payload bay sits behind the CG.

### Best design by scenario

Confidence labels are this report's reading, not part of the pre-registered rules:
- **High:** the rule decides and the margin is larger than both the run-to-run spread and the ~2–5 % model uncertainty.
- **Medium:** the rule decides, but the margin is within reach of model uncertainty or rests on one flagged assumption.
- **Tie:** the rule cannot separate the designs.
- **High for this controller, medium for the real aircraft:** a tailsitter robustness row that the rule decides clearly, but where the unscored probe (section 3.7) traced the failures to a tunable parameter, a single stall-at-speed criterion or a missing heading strategy.

| Scenario family (group) | Best | Runner-up | Margin and confidence | Why |
|---|---|---|---|---|
| Payload 0–3 kg, mission energy (G1) | tilt-2p2 = quadplane | tailsitter | tilt-2p2 1.2–2.8 % below quadplane (tie); tailsitter 5.3–9.4 % above tilt-2p2 (medium) | same wing on both leaders; the tailsitter's trim drag rises as payload moves its CG aft |
| Payload, flown transitions (G1) | tilt-2p2 = quadplane (48/48 each) | tailsitter (15/48) | tailsitter outside the tie at every payload (disjoint Wilson intervals); high for this controller, medium for the real aircraft | tailsitter back-transition stall and altitude loss |
| Empty-mass growth (G2) | tilt-2p2 = quadplane to +20 %; tilt-2p2 alone at +30 % | quadplane | 2.0–3.4 % (medium at +30 %); tailsitter flown passes 3/6 → 0/6 | tilt-2p2 keeps T/W ≥ 1.8 to +5 % (1.84); the others drop below it at +5 % |
| Battery 6S3P–6S6P (G3) | all three tie at 3P; tilt-2p2 = quadplane at 4P–5P; tilt-2p2 at 6P | quadplane | 4.0 % at 6P (medium); otherwise tie | all three need 6S4P for 45 min with a 20 % reserve at −10 °C |
| Airframe scale and span (G4) | tilt-2p2 = quadplane (10/10 energy rows) | tailsitter | 1.4–2.8 % (tie); tailsitter 4.8–6.6 % above tilt-2p2 | geometry (not scored): tilt-2p2 passes every check at ×1–×1.15 |
| Cruise ≤ 13 m/s (G5) | tilt-2p2 | quadplane | 6.3 % (medium); below every design's autopilot floor | lowest power near its trim best-endurance speed |
| Cruise 14–19 m/s (G5) | tilt-2p2 = tailsitter | quadplane | 0.1–2.9 % between the two (tie); quadplane 3.2–5.2 % above the best. The tailsitter's 14–17 m/s values (and tilt-2p2's 14–15 m/s) lie below its autopilot airspeed floor, so its autopilot flies them at 17.3 m/s | quadplane's stopped rotors and booms |
| Cruise 20–24 m/s (G5) | tailsitter | tilt-2p2 | 3.2–5.9 % (medium); back transition from 22 m/s failed 3/3 | lowest parasite drag (no booms or tail; only two folded props) |
| Best-endurance / best-range speed (G5) | tilt-2p2 (81.3 min) / tailsitter = tilt-2p2 (71.7 / 69.9 km) | quadplane | 5.0 % (medium; every design's V_be lies below its autopilot floor) / tie | — |
| Time-based cruise plans: reference, go-around, survey (G6) | tilt-2p2 = quadplane | tailsitter | 2.1–2.8 % (tie); tailsitter 4.5–14.4 % above tilt-2p2 | tailsitter must cruise or loiter at ≥ 17.3 m/s; survey fails the −10 °C reserve (−1 %) |
| Short trips with landings: short hop, delivery (G6) | tailsitter = quadplane | tilt-2p2 | 2.3–2.4 % (tie); tilt-2p2 3.5–3.9 % above the tailsitter | 53–61 % of the energy is VTOL flight (take-off, transitions, hover, landing) |
| Hover-heavy plans: inspection, hover-only (G6) | tailsitter | quadplane | 3.7 % (medium) / 9.8 % (high) | lowest flown hover power: 974 W against 1106 / 1056 W |
| Dash 30 min at 22 m/s (G6) | tailsitter (flagged) | tilt-2p2 | 5.4 %; built on a basis flight that failed back-balloon (medium–low) | lowest parasite drag |
| Maximum range (G6) | tailsitter = tilt-2p2 (74.8 / 74.0 km) | quadplane (72.2 km) | 1.1 % (tie) | — |
| Temperature and elevation, endurance (G7) | at 0–40 °C: tilt-2p2 = quadplane at 8 corners, all three at 5, tilt-2p2 = tailsitter at 25 °C and 40 °C / 3000 m; tailsitter alone at −10 °C and at 0 °C / 3000 m | varies | −10 °C wins of 4.2–19.5 % rest on the isothermal pack model; G13 reverses them (low) | the isothermal pack penalises high hover current |
| Temperature and elevation, flown corners (G7) | tilt-2p2 = quadplane (20/20 each) | tailsitter (5/20) | n = 4 per corner: tailsitter excluded at 2 of 5 corners; medium | tailsitter back-transition failures |
| Wind transitions (G8) | tilt-2p2 = quadplane (envelope 10 m/s) | tailsitter (3 m/s) | tailsitter ≥ 2 grid steps lower: high for this controller, medium for the real aircraft (the best retuning reaches 5 m/s at most, section 3.7). At 12 m/s tilt-2p2 10/15 against 2/15 (disjoint); 7/15 if a quadplane scoring artefact is not counted (medium) | tailsitter back transition; quadplane quad-chutes at 12 m/s |
| Hover hold in wind and gusts (G9) | quadplane = tilt-2p2 | tailsitter | quadplane 1 grid step higher at 2 of 3 gust levels (tie); holds within 2 m 80 / 93 / 57 of 104. At the best heading (approximation, section 3.7) the tailsitter is still 2 grid steps below the quadplane: high for this controller, medium for the real aircraft | tilt-2p2: crosswind/tailwind without weathervane; tailsitter: wing broadside to the wind |
| Turbulence at 6.5 m/s (G10) | tilt-2p2 = quadplane | tailsitter | n = 6: pass rates tie except light and moderate, where the tailsitter is excluded; its transition altitude loss is outside the tie at every level | — |
| Model mismatch and sensors (G11) | tilt-2p2 = quadplane (36/36 each) | tailsitter (18/36) | tailsitter disjoint: high for this controller, medium for the real aircraft; degraded sensors 5/6 / 4/6 / 0/6 | tailsitter passes 17/18 mismatched plants in calm air but 1/18 in the 6.5 m/s crosswind |
| Single motor failure (G12) | none acceptable; pooled rule: tilt-2p2 = quadplane | tailsitter | 8/64 / 16/80 / 0/64 safe; the tailsitter's 0/64 is disjoint from both, the per-phase rows tie all three | no fault detection or fault-tolerant control in any design |
| 50 % blade loss (G12) | all survivable | — | scored safe (hover + cruise) 26/32 / 30/40 / 32/32; 100 % once a simulator artefact is removed | — |
| Cold soak (G13) | tilt-2p2 = quadplane | tailsitter | 1.2–1.5 % (tie); tailsitter 3.5–4.1 % below tilt-2p2 | — |
| Hot hover, pack temperature (G13) | tailsitter | quadplane | 17.9 % lower rise (decisive by rule) but operationally minor: peaks 45.2–46.7 °C against a 60 °C cell limit | lowest hover power |

### Team requirements at the design point

At 1.5 kg payload, 6S4P pack, 15 °C and sea level unless stated. These are not scored rows. They collect, per requirement, numbers that appear elsewhere in this report or in `results.jsonl`. The simulator's own requirement check (`src/analysis/requirements.js`, run on the campaign trims) passes all three designs on every requirement it can grade, with a warning on SKY3-008 for each. The flown rows below show where they differ.

| requirement | tilt-2p2 | quadplane | tailsitter | notes and source |
|---|---|---|---|---|
| SKY3-001: ≥ 45 min fixed-wing cruise (after VTOL segments, 20 % reserve) | 67.1 min | 66.1 min | 64.6 min | −10 °C cold-soaked: 58.3 / 57.6 / 56.4 min (G3) |
| SKY3-002: autonomous VTOL → FW → VTOL | calm 3/3; 6.5 m/s 15/15 | 3/3; 15/15 | 3/3; 3/15 | G8 transition mission |
| SKY3-004: 2.5 g limit load (×1.5 FoS) | peak 1.77 g | 1.67 g | 2.05 g | G8 at ≤ 6.5 m/s, unfiltered \|f\|/g. Exceeded at 10–12 m/s (3.5, 3.6) and at 6.5 m/s in severe turbulence on all three designs, plus once for the tailsitter in moderate turbulence (3.8). Structure not modelled |
| SKY3-005: PX4 / ArduPilot | not simulated | not simulated | not simulated | see the three paragraphs at the top |
| SKY3-007: static margin 5–25 % MAC | 14.4 % | 14.0 % | 7.2 % | tailsitter −1.8 % at 3 kg payload (G1) |
| SKY3-008: −10 to +40 °C | warn (T/W 1.52 at −10 °C) | warn (1.50) | warn (1.54) | all below 1.8 at 0 °C and colder; moment-balanced T/W fails at −10 °C / 2000 m for tilt-2p2 and tailsitter (finding 4) |
| SKY3-009a: T/W ≥ 1.8 | 1.89 (moment-balanced 1.75) | 1.81 (1.79) | 1.84 (1.75) | below 1.8 from 2 kg payload on all three (G1) |
| SKY3-009b: hold hover in 10 m/s gusts (within 2 m, G9) | 6.5 + 3.5 and 4 + 6 m/s held from every direction; steady 10 m/s head-on only | 6.5 + 3.5 and 4 + 6 m/s held from every direction; steady 10 m/s from every direction (worst 2.00 m, at the limit) | 4 + 6 m/s held; 6.5 + 3.5 not (worst 2.07 m); steady 10 m/s from no direction | mean wind + discrete gust; fixed heading, no weathervane (3.6, 3.7) |
| SKY3-012: prop clearance | pass | pass | pass | quadplane fails at scale ×0.85 and ×0.92 (G4) |
| SKY3-014: every part through the 995 × 515 mm trunk opening | pass | pass | pass | quadplane fails from ×1.08, tailsitter at ×1.15 and span +0.3 m (G4) |
| SKY3-017: 1.5 kg payload | carried | carried | carried | all performance numbers are at this MTOW (8.14 / 8.16 / 7.32 kg) |
| SKY3-019: payload footprint ≥ 300 × 200 mm | 320 × 200 mm | 320 × 200 mm | 300 × 200 mm | builder geometry; the bay no longer fits at scale ×0.92 or below (G4) |
| SKY3-020: touchdown ≤ 1.5 m/s | worst 0.83 m/s | 0.85 m/s | 0.72 m/s | G8 at ≤ 6.5 m/s, 48 runs each, no touchdown failure; tailsitter tip-overs at 10–12 m/s (3.5) |
| Normal operations in wind up to 6.5 m/s | 48/48 | 48/48 | 28/48 | G8 transition missions at 0–6.5 m/s, all directions |

### Decision guide (the trade-offs; the choice stays with the team)

| If your priority is… | Consider | What you accept |
|---|---|---|
| Lowest energy on long cruise missions flown for a set time (45-min reference, go-around, 60-min survey loiter) | tilt-2p2 or quadplane (tie; tilt-2p2 is 2–3 % lower) | tilt-2p2: two tilt mechanisms to build and maintain. Quadplane: T/W 1.81, almost no mass margin |
| Longest range (cruise to the reserve at the best-range speed) | tilt-2p2 or tailsitter (tie, 74.0 / 74.8 km; the quadplane reaches 72.2 km, 2.4–3.5 % less) | the tailsitter's robustness results (row below) |
| Robust transitions and hover in the 6.5 m/s operating wind and gusts to 10 m/s (SKY3-008/009; G9 held 6.5 + 3.5 m/s and 4 + 6 m/s) | tilt-2p2 or quadplane | the tailsitter has not shown this with the shared controller, nor with the best of six retunings (unscored, section 3.7) |
| Easiest tuning and repair; most mature PX4/ArduPilot path (SKY3-005) | quadplane | 2.1 % more energy on the reference mission (2.6–4.8 % more per km than tilt-2p2 at 14–24 m/s); a strict mass budget or larger lift motors and props to hold T/W ≥ 1.8 |
| Headroom for mass growth, payload or a larger airframe | tilt-2p2 (summed T/W, energy at +30 %, geometry at ×1–×1.15) | tilt mechanisms; hover power 5 % above the quadplane; its front rotors saturate first, so on thrust before the first rotor saturates the quadplane has slightly more headroom (1.79 against 1.75, finding 4) |
| Hover hold in strong crosswind or tailwind without weathervaning | quadplane | — (tilt-2p2 would need a weathervane hover mode, which was not flown; the best-heading approximation in section 3.7 puts it at 10–12 m/s with one) |
| Surviving a motor failure | none as built. The quadplane loses no aircraft on a pusher failure, and tilt-2p2 survives some front-rotor failures | fault-tolerant control would be needed for any lift-rotor failure on every design |
| Hover-heavy missions (more than about 4 min of hover beyond the reference profile), fast cruise at 20 m/s or more, the lightest and most compact airframe, the fewest actuators | tailsitter, **only if** a tailsitter-specific back transition and wind strategy is developed and shown to pass, and flight tests show its stall-through flare is acceptable | 3/15 transitions passed at 6.5 m/s today (5/15 with the best retuning of existing parameters, unscored); climb-aways at 8 m/s or more; narrow CG range; no motor-out tolerance |
| Payload flexibility (0–3 kg, CG shifts) | tilt-2p2 or quadplane (static margin stays 6.7–20 % and 11.2–18.9 %) | the tailsitter's static margin runs from 21.3 % to −1.8 % over the same range |

**What would change this picture** (measure or build these before committing):
1. A thrust stand on the real motors, props and pack. T/W margins are thin for all three.
2. Forward-flight prop efficiency and airframe drag. A few percent on one design moves every energy tie.
3. A weathervane hover mode and into-wind take-off and transition. These would change G8/G9 for all three and most for tilt-2p2 and the tailsitter (the best-heading approximation in section 3.7 keeps the order).
4. A tailsitter-specific back transition, and a flight-test answer to whether its stall-through flare is acceptable. Existing tuning parameters are not enough (section 3.7), and that one stall-at-speed check decides half of its low-wind transition failures.
5. Fault-tolerant allocation for a lift-rotor failure.

---

## 3. Results by scenario family

Each subsection gives the question, the figures, the key numbers, what they mean physically and the verdict under the pre-declared rules:
- energy needs more than 3 % to win;
- pass rates need non-overlapping 95 % Wilson intervals;
- continuous robustness metrics need more than 25 % and non-overlapping per-run spreads;
- envelopes need 2 grid steps, or 1 step with disjoint intervals.

### 3.1 Size and weight: payload, mass growth, battery, airframe scale (G1–G4)

**Questions.**
- How does each design cope with 0–3 kg on the same motors, props and pack?
- How sensitive is each to a heavier airframe?
- Which pack does each need?
- What happens with a smaller or larger airframe?

![Mission energy and T/W against payload](campaign/figures/payload-sweep.svg)
![T/W and endurance against empty-mass growth](campaign/figures/mass-growth.svg)
![Endurance against pack size](campaign/figures/battery-size.svg)
![Cruise power, endurance and geometry checks against airframe scale](campaign/figures/airframe-scale.svg)
![Flown passes of every off-design variant](campaign/figures/variant-pass-rates.svg)

**Payload (G1; trim plus 4 payloads × 4 environments × 3 seeds flown)**

| payload | reference-mission energy, Wh | T/W | tailsitter static margin | flown passes (of 12) |
|---|---|---|---|---|
| 0 kg | 164.4 / 166.4 / 175.2 | 2.36 / 2.25 / 2.35 | 21.3 % | 12 / 12 / 0 |
| 1.5 kg (design) | 184.0 / 187.7 / 193.6 | 1.89 / 1.81 / 1.84 | 7.2 % | 12 / 12 / 5 |
| 2 kg | 191.6 / 196.0 / 201.9 | 1.78 / 1.70 / 1.71 (all fail SKY3-009a) | 3.8 % | not flown |
| 2.5 kg | 199.8 / 204.9 / 211.3 | 1.68 / 1.60 / 1.60 | 0.8 % | 12 / 12 / 6 |
| 3 kg | 208.6 / 214.5 / 228.2 | 1.58 / 1.51 / 1.51 | −1.8 % (SKY3-007 fail) | 12 / 12 / 4 |

**What it means.**
- Energy rises 3.6–4.7 % per extra 0.5 kg on tilt-2p2 and the quadplane.
- Tilt-2p2's lead over the quadplane grows slowly with payload, from 1.2 % to 2.8 %. Cruise power rises 43 W against 49 W between 0 and 3 kg.
- The tailsitter's penalty jumps at 3 kg (+9.4 %, with stall speed 14.7 m/s against 12.9 m/s at 2.5 kg), because the payload bay sits behind its CG. Payload drives the static margin from strongly stable to unstable, and trimming that costs drag.
- Tilt-2p2's static margin rises with payload (6.7 % → 20.0 %) and the quadplane's falls (18.9 % → 11.2 %); both stay comfortably positive.
- All three lose T/W ≥ 1.8 at 2 kg, so 1.5 kg is the practical payload ceiling on the current propulsion.
- Note: the trim model finds no 10 m/s wind hover trim for the quadplane at 0 and 0.5 kg (SKY3-008/009b flagged). This was not flown at 10 m/s.
- The tailsitter fails flown transitions at every payload, including 0 kg (calm 0/3: back-transition altitude loss and stall).

**Verdict.** Energy ties tilt-2p2 and quadplane at all 7 payloads. Flown passes tie tilt-2p2 and quadplane (48/48 each); the tailsitter (15/48) is outside the tie at every payload.

**Empty-mass growth (G2; point mass at the nominal CG)**

| growth | energy, Wh | T/W | flown passes (calm + 6.5 m/s crosswind, of 6) |
|---|---|---|---|
| +0 % | 184.0 / 187.7 / 193.6 | 1.89 / 1.81 / 1.84 | 6 / 6 / 3 |
| +5 % | 187.2 / 191.4 / 196.7 | 1.84 / 1.76 / 1.79 | — |
| +10 % | 190.7 / 195.3 / 199.9 | 1.79 / 1.71 / 1.74 | — |
| +15 % | 194.1 / 199.3 / 203.2 | 1.74 / 1.66 / 1.70 | 6 / 6 / 1 |
| +30 % | 205.2 / 212.2 / 213.6 | 1.61 / 1.54 / 1.58 | 6 / 6 / 0 |

**What it means.** Each 1 % of empty-mass growth costs 0.39 % energy on tilt-2p2, 0.43 % on the quadplane and 0.34 % on the tailsitter (averaged to +30 %). The quadplane's higher sensitivity is why tilt-2p2's lead reaches 3.4 % at +30 %. The binding constraint is T/W, not energy. Only tilt-2p2 keeps T/W ≥ 1.8 at +5 %, so a realistic overweight build breaks SKY3-009a on the quadplane and tailsitter first. The thrust before the first rotor saturates (moment-balanced) ranks them the other way: 1.70 / 1.74 / 1.70 at +5 % and 1.49 / 1.52 / 1.50 at +30 %, so the quadplane keeps slightly more control headroom (finding 4). **Verdict.** Tie up to +20 %; tilt-2p2 wins at +30 % (205.2 against 212.2 Wh, 3.4 %, medium confidence).

**Battery pack (G3; same P45B cells, battery position fixed)**

| pack | endurance 15 °C, min | −10 °C cold-soaked, min | static margin, % MAC | T/W |
|---|---|---|---|---|
| 6S3P | 48.6 / 48.5 / 47.6 | 41.6 / 42.4 / 41.9 | 17.8 / 9.5 / 6.1 | 1.82 / 1.76 / 1.81 |
| 6S4P (design) | 67.1 / 66.1 / 64.6 | 58.3 / 57.6 / 56.4 | 14.4 / 14.0 / 7.2 | 1.89 / 1.81 / 1.84 |
| 6S5P | 84.5 / 82.2 / 80.3 | 73.2 / 71.5 / 69.7 | 11.4 / 17.9 / 8.1 | 1.87 / 1.81 / 1.82 |
| 6S6P | 100.8 / 96.9 / 94.7 | 87.2 / 84.2 / 82.1 | 8.8 / 21.5 / 8.9 | 1.81 / 1.79 / 1.78 |

**What it means.**
- 6S3P meets 45 min with a 20 % reserve at 15 °C on all three, but not at −10 °C. The smallest pack that also meets the cold case is 6S4P for every design.
- T/W peaks at the 4P pack. The 3P pack sags more at full current; larger packs sag less, but they add more mass than the extra voltage under load is worth.
- The fixed battery position moves the CG aft on tilt-2p2 and forward on the quadplane as the pack grows. Both stay stable.

**Verdict.** Ties except 6S6P, where tilt-2p2 wins (100.8 against 96.9 min, 4.0 %).

**Airframe scale and span (G4; same propulsion)**

| variant | energy, Wh | geometry failures (prop clearance SKY3-012, transport SKY3-014, packaging) | flown passes (of 6) |
|---|---|---|---|
| scale ×0.85 | 181.5 / 185.4 / 191.2 | all: packaging; quadplane: SKY3-012 | 6 / 6 / 0 |
| scale ×0.92 | 181.7 / 185.0 / 191.4 | all: packaging; quadplane: SKY3-012 | — |
| scale ×1.08 | 188.1 / 192.5 / 197.5 | quadplane: SKY3-014 (fuselage 1154 mm) | — |
| scale ×1.15 | 192.9 / 198.2 / 202.1 | quadplane and tailsitter: SKY3-014 | 6 / 6 / 4 |
| span −0.3 m | 190.8 / 196.2 / 203.2 | — (tailsitter static margin 1.6 %) | 6 / 6 / 0 |
| span +0.3 m | 180.1 / 182.7 / 189.6 | tailsitter: SKY3-014 (wing panel 1080 mm) | 6 / 6 / 1 |

**What it means.**
- With motors and props fixed, a smaller airframe saves structure but raises wing loading and stall speed. The two effects nearly cancel: energy changes by 1.5 % or less from ×0.85 to ×1.
- A larger airframe costs 4.4–5.6 % at ×1.15. At a fixed cruise speed (17 m/s; tailsitter 18 m/s), the added structure (+0.54 kg on tilt-2p2) and wetted area cost more than the induced-drag saving.
- Span alone: +0.3 m saves 2.1–2.7 % and −0.3 m costs 3.7–5.0 %.
- The stronger constraints are geometric. The nominal payload bay no longer fits at ×0.92 or below on any design. The quadplane's lift props crowd the fuselage at small scale and its fuselage stops fitting the trunk at +8 %.
- The tailsitter's static margin depends on span through its swept wing: 1.6 % at −0.3 m and 12.5 % at +0.3 m.

**Verdict.** Energy ties tilt-2p2 and quadplane in all 10 rows. Tilt-2p2 is the only design without a geometry failure at scale ≥ ×1 or at any span (not scored).

### 3.2 Cruise speed (G5)

**Question.** Which design is cheapest per km at each speed, and where are the best-range and best-endurance speeds?

![Cruise power and energy per km against airspeed](campaign/figures/cruise-speed.svg)

| speed | cruise energy, Wh/km (trim) | winner |
|---|---|---|
| 13 m/s | 3.69 / 3.93 / 4.05 | tilt-2p2 (6.3 %) |
| 15 m/s | 3.50 / 3.63 / 3.54 | tie (tilt-2p2, tailsitter) |
| 17 m/s | 3.56 / 3.66 / 3.53 | tie (tailsitter, tilt-2p2) |
| 20 m/s | 3.96 / 4.06 / 3.83 | tailsitter (3.2 %) |
| 22 m/s | 4.37 / 4.49 / 4.18 | tailsitter (4.6 %) |
| 24 m/s | 4.88 / 5.02 / 4.60 | tailsitter (5.9 %) |

| design | trim V_be, m/s | endurance at V_be, min | trim V_br, m/s | range at V_br, km | autopilot airspeed floor, m/s |
|---|---|---|---|---|---|
| tilt-2p2 | 14.1 | 81.3 | 15.5 | 70 | 15.4 |
| quadplane | 14.5 | 77.4 | 15.8 | 68 | 15.4 |
| tailsitter | 16.2 | 73.9 | 16.2 | 72 | 17.3 |

**What it means.**
- At low speed, induced drag dominates. Tilt-2p2 and the quadplane have the 2.5 m wing; the tailsitter's 2.1 m low-aspect-ratio flying wing has a higher stall speed. At high speed, parasite drag dominates, and the tailsitter carries no booms or tail and only two folded props. The quadplane, with four stopped rotors, is never cheapest.
- The flown 60-s cruise powers matched trim within +0.2 to +0.8 % for every design and speed, so the trim curves are trustworthy within this model.
- The best-endurance speeds of all three designs (14.1 / 14.5 / 16.2 m/s) lie below their autopilot airspeed floors (15.4 / 15.4 / 17.3 m/s, 1.25 × the builder's stall speed): that endurance is airframe capability the autopilot, as configured, does not use.
- The tailsitter's 15 and 17 m/s flights are both flown at about 17.3 m/s.
- Its 22 m/s flights failed 0/3 (back-transition balloon 2.86–3.15 m against the 3 m limit, and stall load). All three landed safely.

**Verdict.**
- 13 m/s: tilt-2p2.
- 14–19 m/s: tie, tilt-2p2 and the tailsitter.
- 20–24 m/s: tailsitter.
- Best endurance: tilt-2p2 (81.3 against 77.4 min, 5.0 %).
- Best range: tie.

### 3.3 Mission plans and crossovers (G6)

**Question.** Which design needs the least energy for each mission type, which plans are feasible with a 20 % reserve (15 °C, and −10 °C cold-soaked), and where does the order flip?

![Energy per mission plan](campaign/figures/mission-plans.svg)
![Maximum range and hover-only endurance](campaign/figures/range-and-hover.svg)
![Extra hover minutes where the cheapest design changes](campaign/figures/hover-crossover.svg)

| plan | energy, Wh (or range / time) | VTOL share | −10 °C reserve | winner (margin) |
|---|---|---|---|---|
| reference: 45 min cruise | 183.9 / 187.8 / 192.6 | 11 / 11 / 9 % | ✓ all | tie tilt-2p2, quadplane (2.1 %) |
| short hop: 2 × 5 km with a landing | 77.4 / 76.5 / 74.8 | 55 / 53 / 53 % | ✓ all | tie tailsitter, quadplane (2.3 %) |
| delivery: 3 × 4 km, landing at each stop | 105.4 / 103.8 / 101.4 | 61 / 59 / 59 % | ✓ all | tie tailsitter, quadplane (2.4 %) |
| inspection: 3 × 120 s hover, 2 km legs | 187.7 / 182.6 / 176.1 | 78 / 77 / 76 % | ✓ all | tailsitter (3.7 %) |
| survey: 60 min loiter, r 120 m | 216.2 / 222.3 / 247.4 | 8 / 8 / 6 % | tailsitter ✗ (−1 %) | tie tilt-2p2, quadplane (2.8 %) |
| dash: 30 min at 22 m/s | 193.8 / 197.9 / 183.9 ⚠ | 11 / 10 / 10 % | ✓ all | tailsitter (5.4 %), flagged |
| go-around: reference + one aborted landing | 187.9 / 191.9 / 196.3 | 12 / 12 / 10 % | ✓ all | tie tilt-2p2, quadplane (2.2 %) |
| maximum range at V_br (15 °C / −10 °C) | 74.0 / 72.2 / 74.8 km; 62.7 / 61.7 / 63.9 km | — | — | tie tailsitter, tilt-2p2 |
| hover-only to reserve (15 °C / −10 °C) | 14.6 / 15.4 / 16.9 min; 14.3 / 15.0 / 16.4 min | 100 % | — | tailsitter (9.8 % / 9.5 %) |

⚠ The tailsitter's dash rests on a 22 m/s basis flight that failed back-balloon.

Plan energies are composed from flown segment energies plus trimmed cruise power. Every plan was also flown in full on tilt-2p2, and the reference plan on all three. Composed and flown energy agree within 1.43 % in the worst case (delivery) and within 0.14 % on the reference plan.

**Crossovers** (from the reference plan, linear in the added quantity):

| added quantity | order flips at |
|---|---|
| extra hover minutes | 3.44 min (quadplane → tailsitter), 3.92 min (tilt-2p2 → tailsitter), 4.71 min (tilt-2p2 → quadplane) |
| extra transition pairs | 9.55 (quadplane → tailsitter), 20.5 (tilt-2p2 → tailsitter) |
| cruise distance from zero cruise | 7.53 km (quadplane cheaper below, tilt-2p2 above); 72.9 km (tailsitter cheaper below, tilt-2p2 above) |

**What it means.**
- **Time-based and distance-based missions rank differently.** The reference plan is 45 min of cruise at each design's own speed. The tailsitter's design speed is 18 m/s, against 17 m/s for the others, because of its higher stall speed and 17.3 m/s autopilot floor. It therefore covers 48.6 km in that time against 45.9 km. At equal distance, its energy per km at design speed (3.60 Wh/km) sits between tilt-2p2 (3.56) and the quadplane (3.66). Its cheaper take-off and landing (take-off 4.76 Wh against 5.83 / 5.62; hover 974 W against 1106 / 1056 W) then keep it cheapest up to 72.9 km. The differences stay under 4 % except in hover-heavy plans.
- **Hover-heavy plans favour low hover power.** The ranking flips after roughly 3.4–4.7 min of extra hover per mission. If real missions include long hover (inspection, loitering over a drop point), weigh the tailsitter's 9.8 % hover advantage against its flight-robustness results.
- **Slow loiter favours the larger wings.** The survey at the controller's 120 m turn floor (17.6 m/s for the tailsitter, 15.5 m/s for the others) costs the tailsitter 14.4 % more energy and its −10 °C reserve.

**Verdict.** No design wins every plan. Long cruise and loiter: tie tilt-2p2 and quadplane. Short trips: tie tailsitter and quadplane. Hover-heavy plans and the dash: tailsitter (the dash flagged). Range: tie.

### 3.4 Atmosphere: temperature × elevation (G7)

**Question.** How do hot, cold and high conditions change thrust margin, endurance and pack temperature, and does every design still fly?

![T/W by temperature and elevation](campaign/figures/atmosphere-thrust-to-weight.svg)
![Endurance by temperature and elevation](campaign/figures/atmosphere-endurance.svg)

| condition | T/W | cruise endurance, min (trim, pack isothermal) | flown passes, calm + 6.5 m/s crosswind (of 4) |
|---|---|---|---|
| −10 °C, 0 m | 1.52 / 1.50 / 1.54 | 45.9 / 47.8 / 49.8 | 4 / 4 / 2 |
| −10 °C, 3000 m | 1.27 / 1.23 / 1.26 | 31.8 / 35.5 / 42.5 | — |
| 0 °C, 0 m | 1.69 / 1.64 / 1.68 | 60.0 / 59.3 / 58.1 | — |
| 15 °C, 0 m | 1.89 / 1.81 / 1.84 | 67.1 / 66.1 / 64.6 | — |
| 15 °C, 2000 m | 1.64 / 1.55 / 1.57 | 67.5 / 66.2 / 65.7 | 4 / 4 / 0 |
| 40 °C, 0 m | 2.01 / 1.95 / 1.96 | 74.7 / 73.4 / 71.7 | 4 / 4 / 2 |
| 40 °C, 2000 m | 1.78 / 1.64 / 1.65 | 74.1 / 72.2 / 71.9 | 4 / 4 / 0 |
| 40 °C, 3000 m | 1.63 / 1.49 / 1.50 | 72.1 / 69.5 / 70.2 | 4 / 4 / 1 |

**What it means.**
- **T/W is the binding requirement.** Graded static T/W includes pack sag, and a cold pack sags more, so T/W falls below 1.8 at every corner of 0 °C or below on all designs, and from 1000 m up on a 15 °C day. Thin air at elevation cuts rotor thrust at a given speed. This is a shared requirement problem (SKY3-008/009a), not a design discriminator.
- **The −10 °C endurance ranking is an artefact of the battery assumption.** G7 holds the pack isothermal at ambient, which is known to be pessimistic in the cold. That assumption hits high-current designs hardest, so the tailsitter, with the lowest hover power, "wins" by 4.2–19.5 %. With the self-heating thermal model of G13, the order at −10 °C sea level is 58.3 / 57.7 / 56.4 min, a tie between tilt-2p2 and quadplane, with the tailsitter last. The two battery models give opposite orders, so treat the cold ranking as unresolved until the pack's cold resistance and cool-down are measured.
- The flown corners repeat the wind story: tilt-2p2 and quadplane 20/20 each; the tailsitter 5/20 (back-stall and back-altitude-loss failures).
- Peak pack temperature over a full-endurance mission at 40 °C is 42.7–43.5 °C, below the 60 °C cell discharge limit.

**Verdict.** Ties at 0–40 °C. The tailsitter's −10 °C and 0 °C / 3000 m wins are recorded by the rule but rest on the isothermal assumption (low confidence). Flown corners: tilt-2p2 and quadplane.

### 3.5 Wind: transition mission (G8)

**Question.** Up to which mean wind does each design complete take-off, both transitions and landing from every direction?

![Transition-mission passes by wind speed and direction](campaign/figures/wind-transition.svg)

| mean wind (6 m reference height) | passes (of 15; calm: 3) | quad-chutes | losses of aircraft (of which crashes) |
|---|---|---|---|
| 0 m/s | 3/3 / 3/3 / 3/3 | 0 / 0 / 0 | 0 / 0 / 0 |
| 3 m/s | 15 / 15 / 12 | 0 / 0 / 0 | 0 / 0 / 0 |
| 5 m/s | 15 / 15 / 10 | 0 / 0 / 0 | 0 / 0 / 0 |
| 6.5 m/s (operations wind) | 15 / 15 / 3 | 0 / 0 / 0 | 0 / 0 / 0 |
| 8 m/s | 14 / 15 / 2 | 0 / 0 / 0 | 0 / 0 / 4 (0) |
| 10 m/s | 14 / 12 / 0 | 0 / 1 / 0 | 0 / 0 / 10 (0) |
| 12 m/s | 10 / 2 / 0 | 0 / 6 / 1 | 2 (1) / 1 (0) / 15 (3) |
| **envelope** (≥ 2/3 from every direction) | **10 / 10 / 3 m/s** | | |

At 6.5 m/s the worst transition altitude loss per run averaged 0.32 / 0.20 / 2.12 m (limit 3 m, tailsitter maximum 5.43 m). The worst touchdown speed averaged 0.62 / 0.59 / 0.61 m/s (limit 1.5 m/s).

**What it means.**
- **Tailsitter.** At 3–6.5 m/s every failing run still landed safely. The failures were the pass criteria in the back transition: altitude loss, balloon, and a wing stall at speed when the aircraft pitches up near stall speed. At 8–12 m/s, 22 runs did not finish: during the take-off climb or hover the aircraft could not hold position and height against the wind, and it climbed 194 m to 3.3 km before the 300 s limit. Three runs at 12 m/s crashed on take-off, and four more (one at 10 m/s, three at 12 m/s) tipped over at touchdown (tilt > 15°). Section 3.7 traces the transition and climb-away failures and tests how much retuning recovers.
- **Quadplane at 10–12 m/s.** Some failures are a scoring artefact. In a head wind of about its cruise airspeed, its ground speed is already below the hover hand-over speed when the back transition starts, so there is no back phase, and validate.js fails the null metrics. Every such run landed safely, and its hover excursion stayed under 3 m. Counting these as passes gives 7/15 at 12 m/s; the envelope does not change.
- **Tilt-2p2 at 12 m/s.** Its one crash was a take-off in a tailwind (180°). The climb drew 2.3 kW on average, pitched up to 32° and settled back to the ground from 9 m. A second run (from 135°) was lost at touchdown: 3.95 m/s and 43.6° of tilt. The quadplane also lost one 12 m/s run at touchdown (from 45°, 25.3° of tilt).

**Verdict.** Envelope: tie tilt-2p2 and quadplane at 10 m/s; tailsitter at 3 m/s, 4 grid steps lower, so decisively worse. At 12 m/s tilt-2p2 wins (10/15 against 2/15, disjoint), with medium confidence: with the scoring artefact removed it would be 10/15 against 7/15, a tie.

### 3.6 Hover position hold in wind and gusts (G9)

**Question.** How well does each design hold a hover position in mean wind plus a 1-cosine gust, and up to which wind does it stay within 2 m?

![Hover hold error against wind](campaign/figures/hover-hold-wind.svg)

| measure | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| max wind for < 2 m hold, no gust / 3.5 m/s gust / 6 m/s gust | 8 / 8 / 6.5 m/s | 10 / 8 / 8 m/s | 6.5 / 4 / 4 m/s |
| holds < 2 m, all conditions | 80/104 | 93/104 | 57/104 |
| controller hold error at 6.5 m/s + 3.5 m/s gust, mean [range] | 0.33 [0.23–0.51] m | 0.34 [0.24–0.57] m | 1.00 [0.37–2.07] m |
| controller hold error at 10 m/s + 3.5 m/s gust | 6.61 [0.32–29.63] m | 1.34 [0.35–3.22] m | 62.99 [0.52–185.55] m (3 runs) |
| mean hover power at 10 m/s, head / cross / tail wind | 1015 / 1968 / 1851 W | 965 / 1594 / 1699 W | — (climb-aways) |
| loss-of-aircraft outcomes (all winds) | 3 (12 m/s tailwind take-off) | 0 | 28 (21 climb-aways, 3 take-off crashes at 12 m/s, 4 touchdown tilt > 15°) |

**What it means.**
- **Quadplane.** It holds best at high wind by tilting the whole airframe. Its symmetric lift rotors have authority in every direction.
- **Tilt-2p2.** It holds within 0.45 m head-on even at 10 m/s, but a crosswind or tailwind costs it 82–94 % more hover power than head-on, and position as well. The H-tail fins weathervane the aircraft, and the controller holds a fixed heading with differential tilt. PX4's weathervane mode would turn these cases into head-wind cases; this simulator's hover hold has none, so the result is pessimistic for tilt-2p2. Not flown, but the head-on records alone give a 12 / 10 / 10 m/s envelope (section 3.7).
- **Tailsitter.** The wing stands broadside to the wind. Head-on and tail-on (wing broadside) are its worst cases; edge-on (90°) it held within 4.5 m even at 10 m/s. Its hover power falls in wind (963 W calm, 870 W at 6.5 m/s) because the wing starts to carry weight. Above about 8 m/s, broadside to the wind, the lean saturates at its 50° cap and the wing's kite lift carries the aircraft up: it climbs away (21 runs at 10–12 m/s; mechanism and an edge-on approximation in section 3.7).
- For information (load is not scored in G9): the quadplane exceeded 2.5 g in 15 of its 36 runs at 10–12 m/s (peak 2.95 g, unfiltered control-rate measure), as did tilt-2p2 in 3 runs (2.66 g); the likely source is wing lift in the turbulent flow.

**Verdict.** Ties between quadplane and tilt-2p2 on every envelope (1 grid step at most) and on hold success (overlapping intervals). The tailsitter is outside the tie on all three envelopes (2 grid steps below the best) and on hold success (disjoint intervals); it is inside the tie on two of the three hold-error rows, where the per-run spreads overlap.

### 3.7 Tailsitter: tuning or configuration? (controller-sensitivity probe, NOT SCORED)

**Not scored.** Nothing in this subsection changes a pre-registered result, a scoreboard count or the tables in 3.5 and 3.6. The full write-up, with the pre-registration, is [campaign/probe.md](campaign/probe.md); the numbers are in `campaign/probe.json`.

**Question.** How much of the tailsitter's deficit in 3.5 and 3.6 comes from this controller's tuning and strategy, and how much from the configuration?

**Method.**
- After a telemetry diagnosis of the nominal tailsitter, six settings of existing per-preset tuning parameters and a selection rule were written down before any setting was flown:
  - a faster back-transition pitch-up;
  - an earlier sink-triggered release;
  - both of these together;
  - an immediate PX4-style flare;
  - a 65° hover lean cap instead of 50°;
  - a combination.
- Each setting flew the 63 G8 tailsitter cells (calm, and 3–8 m/s × 5 directions × seeds 0/5/9) and was scored with the G8 pass criteria.
- The selected setting and the unmodified aircraft then flew two fresh seeds, 17 and 23, which no earlier run had used.
- No code, physics or pass criterion was changed.

| setting | ≤ 6.5 m/s passes, campaign seeds [95 % Wilson] | at 6.5 m/s | at 8 m/s | ≤ 6.5 m/s, fresh seeds [95 % Wilson] | reference-plan energy |
|---|---|---|---|---|---|
| unmodified (the scored campaign runs) | 28/48 [44–71 %] | 3/15 | 2/15 | 16/32 [34–66 %] | 192.80 Wh |
| **selected: back-transition pitch-up 60°/s instead of 30°/s** | **35/48 [59–83 %]** | 5/15 | 1/15 | 19/32 [42–74 %] | 192.84 Wh (+0.02 %) |
| the other five settings | 7–29/48 (immediate flare 7/48, clearly worse) | 0–4/15 | 0–1/15 | not flown | — |
| tilt-2p2 and quadplane (G8, for comparison) | 48/48 [93–100 %] each | 15/15 each | 14/15, 15/15 | not flown | — |

The faster pitch-up helps consistently: cell by cell it turned 7 failures into passes at 6.5 m/s and below and none the other way (3 to 0 on the fresh seeds). Its interval still overlaps the unmodified one, so by the campaign's rate rule the gain is not established, and it stays disjoint from tilt-2p2 and quadplane.

**Where the low-wind deficit comes from.** At 6.5 m/s and below the tailsitter failed 20 of 48 runs on the campaign seeds; tilt-2p2 and quadplane failed none.

| of the 20 failures | what happened | class |
|---|---|---|
| 7 (35 %) | back-transition altitude loss only. All 7 pass with the faster pitch-up, which puts half the weight on the rotors about 0.9 s after the release instead of 1.4–3.0 s | **tuning** |
| 10 (50 %) | only the stall-at-speed check fails, with either setting, and every one landed safely. Kept 3° below its stall angle, as the controller requires, the reflexed flying wing cannot carry 1 g below about 1.2 × stall speed, and its rotors lift nothing until the body has pitched up, so the wing stalls while still carrying 0.7–1.0 of the weight. An immediate flare, which skips the slow wing-borne phase, fails the same check in 52 of its 59 finished runs | **configuration** (low maximum lift, thrust along the chord), plus how strictly the check judges a tailsitter flare |
| 3 (15 %) | still fail with the faster pitch-up, on balloon or altitude loss as well as stall (one of them failed only the stall check unmodified; the faster pitch-up added a balloon). The balloon comes from the entry pitch-up at the start of the back transition, which no tested parameter acts on | **controller strategy** |

- **Fresh seeds.** The faster pitch-up recovered 3 of 16 failures (19 %), and 10 of the 13 that remain fail only the stall-at-speed check.
- **Share.** Tuning explains roughly a fifth to a third of the low-wind deficit, and about half rests on that one criterion.
- **Without the stall check (not scored).** The check stands for a wing drop at speed, which the strip model does not reproduce reliably. Set aside, the passes at 6.5 m/s and below would be 39/48 [68–90 %] unmodified, still clearly below the other two, and 45/48 [83–98 %] with the faster pitch-up, which overlaps 48/48. Whether a stall-through flare is acceptable on the real wing is a flight-test question.

**Above 6.5 m/s and in hover, the limit is heading strategy acting on a real load.**
- Tuning does not help at 8 m/s (2/15 → 1/15).
- On the selection seeds the faster pitch-up would raise the G8 envelope from 3 to 5 m/s; on the fresh seeds both settings stay at 3 m/s. Either way that is at least 3 grid steps below the 10 m/s of tilt-2p2 and quadplane.
- **Climb-aways** (22 runs in G8, 21 in G9) come from holding the mission heading through take-off and hover. In a head or tail wind the wing is broadside, the lean is pinned at its 50° cap, and the wing's kite lift carries the aircraft up (0.54–0.57 of the weight, and climbs to 1.7–2.0 km, in the diagnostic runs). Edge-on, the wing lifts 0.04 of the weight and the take-off completes.
- A 65° lean cap removed the 8 m/s climb-aways (4 → 0) but left 7 of 15 at both 10 and 12 m/s (from 9), with no passes. Turning edge-on before take-off would need code and was not tested.

**Hover hold at the best heading.** This approximates a weathervane hover from the existing G9 records; no new flights. Envelope: the largest wind up to which the hover holds within 2 m at every wind (best heading: both seeds at that heading; campaign: the scored G9 envelope, which needs both seeds to hold from every direction).

| design (heading assumed) | campaign, fixed heading: gust 0 / 3.5 / 6 m/s | best heading: gust 0 / 3.5 / 6 m/s |
|---|---|---|
| tilt-2p2 (nose into the wind) | 8 / 8 / 6.5 | 12 / 10 / 10 |
| quadplane (nose into the wind) | 10 / 8 / 8 | 12 / 12 / 12 |
| tailsitter (edge-on: wind along the span) | 6.5 / 4 / 4 | 8 / 8 / 8 |

*Caveat:* this assumes each aircraft can turn to and hold that heading through take-off and hover, which this controller does not do. It also assumes the climb-out then behaves like the G9 run flown from that direction. Each cell has n = 2, 12 m/s is the top of the grid, and picking the best of the three directions after the fact gives the same values.

Even so, the tailsitter stays 2 grid steps below the quadplane at every gust level (1–2 below tilt-2p2). Most of tilt-2p2's crosswind penalty in 3.6 would plausibly disappear with a weathervane hover.

**What it means.**
- The scored ranking stands. Even with the best tested tuning and the best heading, the tailsitter stays clearly behind tilt-2p2 and quadplane on transitions (35/48 against 48/48) and on hover hold (8 against 10–12 m/s).
- Its deficit is mainly not a tuning artefact. How large it is at low wind depends on one criterion, stall at speed during the flare, that only flight tests can calibrate. In stronger wind and in hover it depends on a heading strategy that was not tested.
- Not re-flown with the new settings: payload (G1), temperature and elevation (G7), the G9 hover hold, turbulence (G10), mismatch and sensors (G11) and motor failure (G12). The faster pitch-up and the 65° lean cap were not flown together.

### 3.8 Turbulence intensity (G10)

**Question.** How does turbulence intensity at the 6.5 m/s operations wind affect transition-mission success?

![Passes by turbulence level](campaign/figures/turbulence-success.svg)

| Dryden intensity | passes (of 6) | worst transition altitude loss, mean [max] |
|---|---|---|
| none | 6 / 6 / 3 | 0.19 [0.45] / 0.08 [0.26] / 2.05 [3.42] m |
| light | 6 / 6 / 0 | 0.23 [0.37] / 0.29 [0.84] / 2.15 [4.29] m |
| moderate | 4 / 5 / 0 | 0.59 [0.96] / 0.45 [0.81] / 3.16 [6.58] m |
| severe | 0 / 1 / 0 | 0.91 [1.64] / 0.62 [0.98] / 4.42 [11.57] m |

**What it means.**
- Severe turbulence (W20 = 45 kt in MIL-HDBK-1797) defeats every design. The usual failures were load above 2.5 g, back-transition balloon and stall, and, for tilt-2p2, touchdown tilt above 15° (15.4° to 28.0° in three runs at moderate and severe turbulence, plus one severe-turbulence touchdown at 2.4 m/s that tipped over).
- One further tilt-2p2 severe-turbulence loss is the same post-touchdown spin-down artefact as in G12 (soft, upright touchdown at 0.36 m/s, then tipped over).
- The tailsitter has failures at every level, including 3 of 6 runs with no turbulence at all, which confirms that its problem is the back transition in wind, not turbulence.

**Verdict.** Tie tilt-2p2 and quadplane at every level (n = 6 is small). On pass rate the tailsitter is excluded at light and moderate turbulence; on transition altitude loss it is excluded at every level (more than 25 % worse with disjoint spreads).

### 3.9 Robustness to model error and sensors (G11)

**Question.** Does each design still fly when the real aircraft differs from the controller's model (mass +15 %, thrust −8 %, CG ±3 cm, inertia ±20 %) or with ideal, realistic or degraded sensors?

![Passes under plant mismatch and sensor quality](campaign/figures/robustness-mismatch.svg)

| case (calm + 6.5 m/s crosswind × 3 seeds) | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| all six plant perturbations pooled | 36/36 | 36/36 | 18/36 (17/18 calm, 1/18 in wind) |
| sensors ideal | 4/4 | 4/4 | 1/4 |
| sensors realistic | 6/6 | 6/6 | 3/6 |
| sensors degraded | 5/6 | 4/6 | 0/6 |

**What it means.**
- Tilt-2p2 and the quadplane absorb every tested model error.
- The tailsitter flies the mismatched plants in calm air but not in the crosswind, again the back transition.
- The degraded-sensor failures of tilt-2p2 and the quadplane are all the calm hover-power steadiness check. That limit-cycle detector is calibrated for realistic sensors: σ(P)/P is 0.020–0.026 with realistic sensors against a 0.05 limit, and 0.037–0.053 with degraded sensors. It flags noise, not a loss of control. In fairness, the tailsitter's three calm degraded-sensor runs also fail this same check (σ(P)/P 0.058–0.066; one also fails back-transition altitude loss), so part of its 0/6 is the same detector effect; its three crosswind runs fail the back transition as elsewhere.

**Verdict.** Tie tilt-2p2 and quadplane; the tailsitter is decisively worse on the pooled plant row (disjoint intervals).

### 3.10 Single motor failure and blade damage (G12)

**Question.** What happens when one motor fails, or one prop loses half its blade area, in each flight phase? No design has fault detection or fault-tolerant control. This measures the airframe plus the standard allocation and quad-chute logic.

![Rotor failure outcomes by rotor role and phase](campaign/figures/rotor-failure-outcomes.svg)

| failed rotor | safe / hard / loss over hover, front, cruise and back failures |
|---|---|
| tilt-2p2 front tilt rotor (2) | 8 / 0 / 24 |
| tilt-2p2 rear lift rotor (2) | 0 / 0 / 32 |
| quadplane lift rotor (4) | 0 / 4 / 60 |
| quadplane pusher (1) | 16 / 0 / 0 |
| tailsitter rotor (4) | 0 / 0 / 64 |
| **pooled motor failure** | **8/64 / 16/80 / 0/64 safe** |
| 50 % blade loss, hover / cruise (scored) | 13/16, 13/16 / 17/20, 13/20 / 16/16, 16/16 |
| 50 % blade loss, spin-down artefact counted safe | 16/16, 16/16 / 20/20, 20/20 / 16/16, 16/16 |

**What it means.**
- With four rotors carrying the hover and no fault-tolerant allocation, losing a lift rotor removes roll and pitch balance faster than the controller can recover. Lift-rotor failures were losses in 32 of 32 runs on tilt-2p2, 60 of 64 on the quadplane (the other 4 were hard landings) and 64 of 64 on the tailsitter.
- The quadplane's pusher is not needed to land, so its failure is harmless.
- Tilt-2p2 survived a quarter of front-rotor failures (8/32). A plausible reason is that the front pair carries the smaller share of the hover weight, because the CG sits closer to the rear row.
- The tailsitter has no rotor it can lose.
- Half-blade damage is survivable for every design. The scored losses are a simulator artefact: after a soft, upright touchdown, the open-loop "landed" spin-down uses the nominal rotor model and tips the aircraft over on its gear. Re-flown with an immediate cut to idle, the same flights stay upright (tilt < 1°).
- Counting rotors equally (as here) gives the quadplane more failure cases, one of which is benign.

**Verdict.** Per phase, tie by rule (overlapping intervals at n = 16–20 per phase). On the pooled motor-failure row, tilt-2p2 and the quadplane tie and the tailsitter's 0/64 is outside the tie (Wilson 0–5.7 % against 6.5–22.8 % for tilt-2p2), but 8/64 and 16/80 safe are not acceptable either. The honest reading is that none of the three is motor-out tolerant as built. Fault-tolerant control is the lever for all three, and it was not tested.

### 3.11 Battery temperature: cold soak and hot hover (G13)

**Question.** What does cold-soaking against pre-warming the pack cost, and how hot does the pack get in a 5-min hover at 40 °C?

The figures for this group are [battery-size.svg](campaign/figures/battery-size.svg) (cold-soaked endurance) and [atmosphere-endurance.svg](campaign/figures/atmosphere-endurance.svg) (the isothermal comparison).

| measure | tilt-2p2 | quadplane | tailsitter |
|---|---|---|---|
| −10 °C cold-soaked / pre-warmed / isothermal, min | 58.3 / 60.6 / 45.9 | 57.7 / 59.9 / 47.8 | 56.4 / 58.5 / 49.8 |
| 0 °C cold-soaked / pre-warmed, min | 63.2 / 64.3 | 62.3 / 63.3 | 60.7 / 61.8 |
| 40 °C 5-min hover: pack rise, trim / flown | +5.8 K / +6.7 K | +5.3 K / +6.1 K | +4.5 K / +5.2 K |
| flown peak pack temperature | 46.7 °C | 46.1 °C | 45.2 °C |

**What it means.**
- Pre-warming the pack by 20 °C buys about 2 min at −10 °C and 1 min at 0 °C for every design.
- At −10 °C the self-heating model gives 12.4 / 9.9 / 6.6 min more than the isothermal assumption. The gain is largest for the design with the highest hover current. That is why the isothermal G7 ranking reverses here and should not be trusted.
- The tailsitter's lower pack heating follows directly from its lower hover power. All peaks are 13 K or more below the 60 °C cell limit.

**Verdict.** Cold soak: tie tilt-2p2 and quadplane (1.2–1.5 %). Hot hover: the tailsitter wins by rule (17.9 % lower rise than the quadplane), with no operational consequence at these temperatures.

---

## 4. Coverage map

**What was run** (1,613 unique runs; identical runs shared between groups were flown once):

| dimension | grid | group(s) |
|---|---|---|
| payload | 0–3 kg in 0.5 kg steps (trim); 0 / 1.5 / 2.5 / 3 kg flown | G1 |
| empty mass | +0 / 5 / 10 / 15 / 20 / 30 % (trim); 0 / 15 / 30 % flown | G2 |
| battery | 6S3P–6S6P; 45-min sizing at 15 °C and −10 °C | G3 |
| airframe size | scale ×0.85–×1.15; span ±0.3 m; clearance, transport and packaging checks | G4 |
| cruise speed | 13–24 m/s (trim); 15 / 17 / 20 / 22 m/s flown | G5 |
| mission plans | reference, short hop, delivery, inspection, survey, dash, go-around, maximum range, hover-only; crossovers | G6 |
| temperature × elevation | −10 to 40 °C × 0–3000 m (trim); 5 corners flown | G7, G13 |
| mean wind × direction | 0–12 m/s × 5 directions × 3 seeds, Dryden 'auto' turbulence | G8 |
| hover wind + discrete gust | 0–12 m/s × gust 0 / 3.5 / 6 m/s × 3 directions × 2 seeds | G9 |
| turbulence intensity | none / light / moderate / severe at 6.5 m/s | G10 |
| model mismatch, sensor quality | mass, thrust, CG, inertia; ideal / realistic / degraded sensors | G11 |
| motor failure, blade damage | every rotor × 4 phases; 50 % blade loss in hover and cruise | G12 |
| pack thermal | cold soak against pre-warm; 40 °C hover | G13 |

**Plausible scenarios that were not run, and why**

| scenario | why not | which design it would most affect |
|---|---|---|
| Servo failure (stuck tilt servo, failed elevon or aileron) | the fault model covers motors only | tilt-2p2 (a tilt stuck forward prevents a VTOL landing); tailsitter (only 2 elevons) |
| Fault detection and fault-tolerant control after a motor failure | not implemented; G12 measures inherent tolerance only | all three; quadplane and tilt-2p2 have the most actuators to re-allocate |
| Weathervane hover, into-wind take-off and transition | missions fly a fixed track and heading; section 3.7 approximates a best-heading hover from the G9 records (not flown) | tilt-2p2 (crosswind hover) and tailsitter (wing broadside) |
| Tailsitter-specific back transition (for example a latched release, a smaller stall margin or a rotor-assisted high-α deceleration) | the shared controller is used for fairness; the probe (3.7) varied existing parameters only, and a new strategy would need code and its own validation | tailsitter |
| GNSS loss, magnetometer error, airspeed-sensor failure or icing | the navigation model is smooth random errors without dropouts; "degraded" sensors (G11) are the only proxy | all three; the tailsitter's back transition depends most on airspeed and angle of attack |
| Battery cell failure, ESC thermal cut-out, brown-out | the battery model has no cell imbalance, ageing or failure, and the cell current limit is not enforced | tilt-2p2 has the highest modelled full-throttle cell current (40.5 A of 45 A) |
| Icing, rain, snow | no precipitation or ice-accretion model for wings or props | all three |
| Night or low visibility | does not change the modelled physics or sensors (no vision sensors) | — |
| Bird strike, prop strike, collision | no impact or damage model; the 50 % blade loss (G12) is the only proxy | all three |
| Gusts during touchdown, ground handling, tip-over on the ground, sloped landing sites | flat rigid ground with point contacts, no ground effect | tailsitter (tall, lands on fin tips) |
| Wind shear, rotational gusts, building wakes | the wind field is uniform over the airframe with a power-law profile | all three |
| Structural loads, flutter, boom and tilt-pod vibration | rigid airframe | tilt-2p2 (tilt pods on booms) |
| Drag or prop error on one design only, manufacturing variance | sensitivities move all designs together; G11 covers mass, thrust, CG and inertia only | the energy ties (a 4 % drag error on one design flips tilt-2p2 against quadplane) |
| Above 3000 m, below −10 °C or above 40 °C | outside the requirements | — |
| Payload release or CG change in flight | not modelled | tailsitter (narrow CG range) |
| PX4 or ArduPilot firmware in the loop (SITL) | the controller is this project's own INDI/WLS controller | all three; most for the tailsitter and tilt-2p2 transitions |
| Combined faults, or a fault in winds above 6.5 m/s | not in the grid | all three |
| Mission energy, range and endurance in steady wind | every G6 plan and every cruise longer than 60 s was flown in still air; wind appears only in the short transition mission (G8) and the hover hold (G9). A trim-curve estimate (not flown, not scored) gives 5.72 / 5.88 / 5.62 Wh per ground-km into a 6.5 m/s headwind and 6.67 / 6.85 / 6.50 into 8.2 m/s (6.5 m/s at 6 m scaled to 30 m), each at its best speed above the autopilot floor, against 3.50 / 3.61 / 3.55 in still air | within the 3 % tie band; a headwind shifts the balance slightly toward the faster-cruising tailsitter |
| Airframe and propulsion resized together (larger motors and props to hold T/W ≥ 1.8 at 2–3 kg payload or at ×1.15 scale) | the task rule keeps each design's own motors and props for off-design variants, so G1, G2 and G4 show the current propulsion's limits, not each concept's best resized version | all three; most the quadplane (lowest summed T/W) |
| Cost, build time, maintenance hours, noise | not simulated; covered only qualitatively in the three paragraphs at the top | — |

---

## 5. Method, limitations and reproduction

**Method.**
- Each design flies its own design cruise speed: 17 m/s, and 18 m/s for the tailsitter.
- Off-design variants keep each design's own motors, props and pack, unless the pack itself is the variant.
- Nothing is tuned per design in the scored runs (the unscored probe in section 3.7 is the only exception, and it changes no scored result). The simulator, controller and pass criteria are those of `scripts/validate.js`:
  - finished without a crash;
  - touchdown ≤ 1.5 m/s and ≤ 15° tilt;
  - load within ±2.5 g;
  - transition altitude loss and balloon < 3 m;
  - back-transition stall load ≤ 0.25;
  - cruise speed margin ≥ 1.15 V_s;
  - no transition abort.
- Trim groups use the trade study's `evaluatePreset`. Its reference-mission energy matches the trade study within 0.64 % for all three designs.
- Flown groups use the full 6-DOF simulator:
  - blade-element rotor tables;
  - quasi-steady strip aerodynamics with rotor slipstream;
  - a lumped battery model with sag and temperature;
  - Dryden turbulence;
  - EKF2-class navigation errors (`realistic` sensors).
- Energy flights use the same sensors without pitot scale error, so that an airspeed calibration error does not look like a design difference.
- Every design flies the same seeds (common random numbers).

The full method and the decision rules, fixed before any result was looked at, are in [campaign/README.md](campaign/README.md). The trade study is in [TRADE_STUDY.md](TRADE_STUDY.md) and the pass criteria and validation matrix in [VALIDATION.md](VALIDATION.md).

**Statistics and tie rules.**
- Energy-type rows come from one deterministic evaluation per design, and "win" means a gap of more than 3 %. That is a threshold, not a significance test, and it sits below the estimated design-specific model uncertainty of about 2–5 %. Energy wins of 3–5 % are therefore labelled medium confidence.
- Pass rates use 95 % Wilson intervals. With 3 seeds per cell, even 3/3 against 0/3 overlaps, so single cells rarely decide. Pooled rows (all directions, all perturbations, all rotors) carry the statistical weight.
- Continuous metrics need more than 25 % and non-overlapping per-run spreads.
- Envelopes need 2 grid steps, or 1 step with disjoint intervals.
- The scoreboard counts rows without weighting them.

**Limitations that matter for this decision.**
- **No hardware data.** Prop performance comes from blade-element tables with assumed geometry. Masses are budgets, and drag is a build-up. The cell current limit is not enforced.
- **The controller is this simulator's, not PX4 or ArduPilot.** The tailsitter's back transition and every design's wind behaviour depend on it. A different controller could change the tailsitter's results most. Retuning existing parameters recovered only a fifth to a third of its low-wind transition failures (section 3.7); strategy changes were not tested.
- **No fault-tolerant control.** The G12 results describe the designs as built, not what they could achieve.
- **No weathervane hover and fixed mission headings.** This penalises crosswind and tailwind cases, most of all for tilt-2p2 in hover and the tailsitter in hover. Section 3.7 approximates the effect from the G9 records; it was not flown.
- **Mean wind is defined at a 6 m reference height**, so it is 1.258 times higher at the 30 m flight altitude.
- The G7 endurance uses an isothermal pack (pessimistic in the cold). G13's self-heating model is the better estimate.
- **The G5/G6 best-endurance speeds lie below the autopilot airspeed floor** for all three designs (trim V_be 14.1 / 14.5 / 16.2 m/s against floors 15.4 / 15.4 / 17.3 m/s). The plans are flown at the floor.
- **Known simulator artefacts, reported and not scored:**
  - the landed-mode spin-down tip-over after a soft touchdown (G12 damaged-rotor runs, and one undamaged tilt-2p2 run in severe turbulence in G10);
  - the quadplane's instant back hand-over in a head wind of about its cruise airspeed (G8);
  - the calm hover-power steadiness limit under degraded sensors (G11).
- The vehicle builder adds its 6 % wiring and miscellaneous fraction to payload and pack mass as well (+1 kg payload is +1.064 kg MTOW). This is the same for all designs.
- The load metric is the unfiltered |f|/g at the control rate.
- The presets are hand-sized, not optimised. This compares these three builds, not the best possible version of each concept.

**Reproduce.**

*Note added 2026-12-25: these commands are for commit `0e6c1bb` (`git checkout 0e6c1bb` first). On later code `scripts/campaign.js` runs campaign-3 and defaults to `--out docs/campaign-updated`; see [campaign/README.md](campaign/README.md).*

```sh
node scripts/campaign.js --list                 # runs per group and estimated CPU time; runs nothing
node scripts/campaign.js --workers 4            # full campaign: resumable, cache in .campaign-cache/ (git-ignored)
node scripts/campaign.js                        # with a complete cache: regenerates docs/campaign/* in seconds
node scripts/campaign-report.js                 # figures (docs/campaign/figures/*.svg) and docs/campaign/tables.md
node scripts/campaign-probe.js --workers 3      # unscored tailsitter tuning probe (section 3.7); cache in .campaign-cache/probe/
node scripts/campaign.js --quick --no-write     # smoke test: reduced grids, 1 seed, prints summary.md
```

The 1,613 runs took 3.5 CPU-hours in total (the sum of per-run wall times in `results.jsonl`). That is roughly an hour on 4 workers; the campaign README estimates 55–60 min with 4 workers and about 1 h 50 min with 2. The longest single run (the maximum-range plan) takes 4–5 min. Any change to physics, control or pass criteria changes the code version tag and invalidates the whole cache.
