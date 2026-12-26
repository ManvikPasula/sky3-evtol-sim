# E10 slipstream swirl: defect, fixes and re-flown swirl cells

**Status: final record (2026-12-25, code on `main` at 4fc7756), written by hand.** How the study found and fixed a defect in the optional E10 propeller-swirl model, and why the other 5,806 records could be reused. The fixed code is in `src/physics/rotor.js` (`swirlCoef`) and `src/physics/model.js`. Read the report [MOTOR_PLACEMENT_STUDY.md](../../MOTOR_PLACEMENT_STUDY.md) section 4.12 for the short version; the study's file map is [README.md](../README.md).

This note records PLAN D5 item 1 and D6 items 1–2, post-hoc lead decisions. It covers:

- the implementation defect that made every flown E10 swirl-on run non-physical;
- the fix;
- the proof that the fix cannot touch a swirl-off run;
- the equality sample that was checked before any record was carried over;
- the carry-over of the swirl-off records to the new code tag;
- the re-flown swirl-on cells and what they change in the study;
- the fold-blend bound that a review of the fix added (D6 item 1), with its own proof, second carry-over and re-fly (§13);
- the corrected count of re-flown trims (D6 item 2, §14) and a limitation of the E10 model form (§15).

Sections 1–12 describe the D5 fix under the intermediate code tag; §13 brings the record to the final tag.

The machine-readable companion is `results/swirl-fix.json`.

## Summary

- **Code tag.** The campaign was flown under `placement-1-9808d15b1863-10d0fb22`. The D5 fix moved it to the intermediate `placement-1-242c3ad855c7-10d0fb22`, and the D6 fold-blend bound to the final `placement-1-0ae9802759b9-10d0fb22`. Only the code-closure hash changed each time; the executor hash `10d0fb22` did not.
- **Defect.** `swirlCoef` in `src/physics/rotor.js` normalised the swirl by the axial inflow Vn + 2v_i. PLAN §3.1 E10 fixes the free-stream value U = V + 2v_i. For a lift rotor spinning up edgewise in the back transition, this made the swirl velocity diverge.
- **Fix.** The code now implements the definition as written. It is identical to the old expression for axial, non-descending inflow. Every changed executable line runs only when `aero.slipstreamSwirl` is on.
- **Equality sample.** 60 swirl-off cells were re-flown with the fixed code before any carry-over: 47 stratified cells plus the 13 cells of the diagnosis, 43 flown and 17 trims. All 60 are identical to `campaign/results.jsonl`: 13,295 metric leaves and 0 differences.
- **Carry-over.** 5,806 swirl-off records were carried to the new tag with provenance: 5,380 flown and 426 trims. The 43 swirl-on records (32 flown and 11 trims) were never carried; they were flown again.
- **Re-aggregation.** 5,849 runs: 43 executed, 5,806 from the cache, 0 errors.
- **Re-flown swirl-on cells.** All 32 flown cells now pass with a safe landing; before the fix, 8 of 32 passed.
  - The peak load factor is 1.72 g and the largest attitude is 19.9°.
  - Tilt-hinge peaks are 0.90–1.03 N·m per pod, and 2.17 N·m on the `collective-shaft` shared servo. These are the same as swirl off.
- **Fold-blend bound (D6 item 1, §13).** A review found that below its fold speed a folding tilt prop in almost no inflow could carry up to 3.43 × U of swirl (at most 0.37 m/s). `swirlCoef` now uses the unfolded v_i for a folding prop; the worst ratio over the review's 300,800 states is then 0.937. The swirl-off records were carried again, directly from the flown tag, and the 43 swirl-on records re-flown under the final tag are identical in every metric to the D5 re-fly.
- **Study results.**
  - No primary verdict changes.
  - Every non-swirl verdict row is identical to the version before the fix.
  - The D4 item 11 deciding hinge basis is physical again. It gives the same bigger-servo answer as the information basis for every servo: 9 of 11 designs against the hinge-referred torque and 7 of 11 against the rated torque.

## 1. The defect and its root cause

**Where.** `swirlCoef(s, Vn)` in `src/physics/rotor.js` is called with Vn = max(0, V·a) from `rotorWashInto` and `packRotorWash`. The old coefficient was

  coef = s·Q / (2π·ρ·(Vn + v_i)·R²·I),

which is the E10 momentum normalisation with U = **Vn** + 2v_i, the axial part of the inflow. PLAN §3.1 E10 fixes U = **V** + 2v_i, where V is the free-stream speed at the rotor.

**Mechanism.**

1. A lift rotor in edgewise flow during the back transition sees Vn = 0, so its mass-flux velocity is v_i alone.
2. As it spins up through Ω ≈ 68–70 rad/s, the advance ratio crosses the edge of the BEMT table (μ → 0.9). The table weight then goes to 0, so v_i → 0⁺.
3. The stopped-blade torque stays at about 0.9 mN·m, so the coefficient grows as 1/v_i.
4. It falls back to 0 only once v_i is exactly 0.

**Numbers from the reproduced reference run.** The run is G5, 17 m/s, seed 0; the record was reproduced exactly.

- At t = 91.452 s the right lift rotor had Ω = 68.24 rad/s, Q = 0.0009 N·m and v_i = 7.6 × 10⁻⁶ m/s.
- Over three 2 ms steps the coefficient went from −6.2 to −12.9, then −69, then −4,651 m³/s².
- The swirl velocity peaked at 5,595 m/s at the rotor and 1,535 m/s at the right fin, 0.48 m behind it.
- That gave a fin side force of −9.6 kN and a yaw moment of 9.7 kN·m: 121 g at the control rate and 19.3 g at the next physics step.
- Sideslip went from −2.4° to −6° in 20 ms and then to −50°. The back transition aborted on rate.

**Before the fix, across all 32 flown swirl-on cells:**

- 8 passed, 13 failed the mission and 11 left the model domain.
- The physics-step load factor reached 3,947 g, the attitude reached 108.6° and the tilt-hinge peak reached 3,679 N·m.
- The hinge peaks are a symptom: the pod inertia reacting to the load spike.

**Ruled out:** sign, units, frame, double counting, the r → 0 core (the core inside x ≤ 0.2 is cut) and RK4 stiffness (the spike comes from a single force evaluation).

**Classification.** This is an implementation defect, not a flaw in the E10 definition. With V the free-stream speed the coefficient is bounded, coef ≤ 2Q / (2π·ρ·V·R²·I) for any V > 0, so the definition needs no change.

## 2. The fix

- **`src/physics/model.js`, lines 423 and 427.** The plant rotor states also carry V = |v_hub|, the hub air speed including ω × r and the hinge rate. This happens only when the switch is on.
- **`src/physics/rotor.js`, `swirlCoef`.** Γ0 now comes from ρ·U·N_b·∫Γ_b r dr = Q over the contracted wake that the swirl is applied in. Here U = V + 2v_i and R_w∞² = R²(Vn + v_i)/(Vn + 2v_i). The result is

  coef = s·Q·(Vn + 2v_i) / (2π·ρ·(V + 2v_i)·(Vn + v_i)·R²·I).

- **Other properties of the new expression:**
  - For axial, non-descending inflow (V = Vn) it is identical to the old one.
  - The wake geometry is unchanged: contraction, fades, downstream only, strips only.
  - A rotor state without V gets no swirl.
- **Tests.**
  - The new `tests/swirl-transition.test.js` has two tests: a lift-rotor Ω sweep in the back-transition state that requires bounded, continuous swirl, and a whole-vehicle increment with swirl on versus off.
  - Both tests fail before the fix (5,549.6 m/s of swirl at Ω = 69.25 rad/s; an increment of 70.9 N and 56.5 N·m at Ω = 69.3 rad/s) and pass after it.
  - The E10 test in `tests/builder-placement.test.js` now checks three things: V is carried, a state without V gets no swirl, and the magnitude matches the definition.

## 3. Code-path proof: the fix cannot reach a swirl-off run

**Claim.** Every changed executable line runs only when `aero.slipstreamSwirl === true`. Every other changed hunk is a comment: the `rotor.js` header and JSDoc, and `model.js` lines 170–172.

Line numbers and code in this section are those of the D5 fix. D6 item 1 (§13.4) added the `fold` field on the same two `model.js` lines and ten lines inside `swirlCoef` after line 1174, so the later `rotor.js` lines moved by 10: 1175 → 1185, 1217 → 1227, 1221–1222 → 1231–1232, 1292 → 1302 and 1331–1334 → 1341–1344.

**The changed executable lines and their guards:**

1. `src/physics/model.js:423` (detailed evaluation)
   `if (swirlOn) { rotorStates[i].Q = a.Q; rotorStates[i].rho = rho; rotorStates[i].spin = r.spin; rotorStates[i].V = vNorm(vHub); }`
   The guard is the `if (swirlOn)` on the same line.
2. `src/physics/model.js:427` (reused records)
   `if (swirlOn) { rs.Q = a.Q; rs.rho = rho; rs.spin = r.spin; rs.V = vNorm(vHub); }`
   The guard is the `if (swirlOn)` on the same line.
3. `src/physics/rotor.js:1172, 1173 and 1175`, the body of `swirlCoef`: it reads V, checks that V is valid, and applies the new normalisation. `swirlCoef` has exactly two call sites, and both require `s.Q` to be defined:
   - `rotor.js:1221–1222` (`rotorWashInto`, inside `if (swirl) {` at 1217):
     `if (!s || (mask && !mask[i]) || s.Q === undefined || !(Math.abs(s.vi) > 1e-6)) continue;`
     `const Vn = s.Vax > 0 ? s.Vax : 0, c = swirlCoef(s, Vn);`
   - `rotor.js:1292` (`packRotorWash`):
     `P[o + 14] = s.Q !== undefined ? swirlCoef(s, P[o + 11]) : 0;`
     The packed swirl pass (`rotor.js:1331–1334`) skips every rotor with `P[o + 14] === 0`.

**Why `s.Q` is undefined in every swirl-off run:**

- The flag is `const swirlOn = !!(model.aero && model.aero.slipstreamSwirl === true);` at `src/physics/model.js:173`.
- A wash rotor state gets a `Q` field only at `model.js:423` and `model.js:427`, and both are inside `if (swirlOn)`.
- The reused records `rsRec` (`model.js:141`) are created without `Q`.
- The controller's estimated rotor states carry no `Q`.
- The only other wash caller, `uncertainty.js:998`, passes the plant states of swirl-off models and no swirl argument.
- The `Q` that the rotor aero writes (`rotor.js:1029`) is on the rotor-aero output, not on a wash rotor state.

**Where the flag comes from:**

- `src/vehicle/builder.js:148` sets `aero.slipstreamSwirl` only when the parameter is `=== true`.
- `src/vehicle/placements.js:75` sets it to `false` for every placement.
- In the campaign, only the group S E10 model form (`PLACEMENT_SWIRL`, `{ 'aero.slipstreamSwirl': true }` in `src/analysis/campaign.js`) turns it on.

**Conclusion.** With the switch off, no changed line executes. The swirl branches end in `continue` or in a zero coefficient before reaching any changed code. The equality sample in §4 confirms this empirically.

## 4. Swirl-off equality sample, checked before any carry-over

**Rule.** If any sampled cell differed, the carry-over would stop and the whole campaign would be re-flown.

**Method.**

- The cells were flown with the fixed code by at most 3 worker processes. Each was compared, leaf by leaf, with its line in `campaign/results.jsonl` (old tag).
- Equality means exact IEEE-754 doubles, identical strings, booleans and nulls, and the same array order.
- Only three fields were left out of the comparison:
  - the line's `key`: the cache key, which depends on the code tag;
  - the line's `wallS`: wall-clock time;
  - `metrics.authorityWallS`: wall-clock time of the P0 authority analysis, present in 2 sampled records.

**Sample.**

- 47 stratified cells, one per stratum, chosen by a fixed hash order (salt `D5-equality-sample-1`), plus the 13 cells already re-flown in the diagnosis. That makes 60 cells: 43 flown and 17 trims.
- Designs: all 11 primary designs, `ref-asbuilt` and six sensitivity designs (`canted-lift-5`, `short-pods-16x10`, `prop-18x11-x070`, `swap-pusher-b`, `wide-booms-cs110` and `outer-wing-tilt`).
- Groups: P0, G1, G2, G5, G6, G7, G8, G9, G10, G11, G12, G14 and S.
- Within the groups the sample includes:
  - G6 missions: reference, delivery and a basis leg;
  - G7 cold and hot;
  - G12 hover, front and degrade cases;
  - G14 tilt jam, slow tilt and a surface fault, including the shared tilt jam of `collective-shaft`;
  - trims from P0 and the G5 speed sweep.

**Result.**

- **60 of 60 cells are identical, with 0 differing.** That covers 13,295 metric leaves (15,567 line leaves).
- Uncertainty draws: the nominal draw and draws 0 and 1 for all 11 designs were re-evaluated. All 429 values are identical. `campaign/uncertainty.json` carries no code tag and its reducer checks none, so it is kept unchanged and is not part of the carry-over.

| group | design | scenario | method, seed | metric leaves | differing |
|---|---|---|---|---|---|
| P0 | `wide-booms` | trim nominal (reference-mission energy estimate) | trim, 0 | 66 | 0 |
| P0 | `canted-lift` | authority margins | trim, 0 | 73 | 0 |
| P0 | `tailboom-bars` | placement facts | trim, 0 | 69 | 0 |
| G5 | `long-front-arm` | trim speed sweep | trim, 0 | 90 | 0 |
| G5 | ref | trim speed sweep | trim, 0 | 90 | 0 |
| G1 | `swap-pusher` | trim payload 2 kg | trim, 0 | 66 | 0 |
| G1 | `short-pods` | flown payload 1 kg w90 | flown, 0 | 283 | 0 |
| G2 | `low-boom` | trim growth 0.05 | trim, 0 | 70 | 0 |
| G2 | `underslung-lift` | flown growth 0.3 calm | flown, 5 | 278 | 0 |
| G5 | `collective-shaft` | flown 20 m/s | flown, 0 | 260 | 0 |
| G5 | `swap-pusher` | flown 20 m/s | flown, 9 | 278 | 0 |
| G6 | `low-boom` | verify reference | flown, 0 | 278 | 0 |
| G6 | ref | verify delivery | flown, 0 | 477 | 0 |
| G6 | `canted-lift` | basis B: one delivery leg | flown, 0 | 278 | 0 |
| G6 | `wingtip-tilt` | trim basis | trim, 0 | 85 | 0 |
| G7 | `collective-shaft` | trim -10 °C 1000 m | trim, 0 | 69 | 0 |
| G7 | `wingtip-tilt` | flown -10 °C 0 m calm | flown, 0 | 283 | 0 |
| G7 | ref | flown 40 °C 2000 m w90 | flown, 0 | 296 | 0 |
| G8 | ref | wind 8 m/s from 45° | flown, 9 | 278 | 0 |
| G8 | `underslung-lift` | wind 12 m/s from 135° | flown, 0 | 284 | 0 |
| G8 | `wingtip-tilt` | wind 8 m/s from 135° | flown, 0 | 283 | 0 |
| G9 | `collective-shaft` | hover 0 m/s + gust 3.5 from 90° | flown, 0 | 202 | 0 |
| G9 | `low-boom` | hover 10 m/s + gust 6 from 90° | flown, 5 | 221 | 0 |
| G10 | `swap-pusher` | turbulence moderate from 90° | flown, 5 | 287 | 0 |
| G10 | `tailboom-bars` | turbulence light from 0° | flown, 9 | 283 | 0 |
| G11 | `wide-booms` | inertia+20% w90 | flown, 0 | 286 | 0 |
| G11 | `canted-lift` | sensors degraded calm | flown, 9 | 278 | 0 |
| G12 | `short-pods` | fail hover rotor 1 (tilt left) calm | flown, 5 | 276 | 0 |
| G12 | `wingtip-tilt` | fail front rotor 3 (lift left) calm | flown, 5 | 302 | 0 |
| G12 | `tailboom-bars` | degrade 50% hover rotor 2 (lift right) w90 | flown, 0 | 298 | 0 |
| G14 | `swap-pusher` | tilt-jam jam cruise +10 s tilt (servo 4 tilt-tilt-R) | flown, 9 | 303 | 0 |
| G14 | ref | tilt-slow slow ×0.25 back start tilt (servo 4 tilt-tilt-R) | flown, 5 | 301 | 0 |
| G14 | `long-front-arm` | surface slow ×0.25 cruise +10 s rudder (servo 3 rudder) | flown, 5 | 301 | 0 |
| G14 | `collective-shaft` | tilt-jam jam cruise +10 s tilt (servo 4 tilt-tilt) | flown, 5 | 274 | 0 |
| S | `ref-asbuilt` | wind 5 m/s from 45° | flown, 5 | 288 | 0 |
| S | `ref-asbuilt` | hover 12 m/s + gust 6 from 180° | flown, 5 | 214 | 0 |
| S | `ref-asbuilt` | degrade 50% hover rotor 1 (tilt left) w90 | flown, 5 | 303 | 0 |
| S | `ref-asbuilt` | verify reference | flown, 0 | 283 | 0 |
| S | `ref-asbuilt` | placement facts | trim, 0 | 69 | 0 |
| S | `swap-pusher` | back-tilt 0°: transition test calm | flown, 0 | 278 | 0 |
| S | `swap-pusher` | pusher wake 6 %: flown 17 m/s | flown, 5 | 278 | 0 |
| S | `swap-pusher` | pusher wake 3 %: trim (evaluateModel) | trim, 0 | 22 | 0 |
| S | `canted-lift-5` | trim nominal (reference-mission energy estimate) | trim, 0 | 66 | 0 |
| S | `short-pods-16x10` | authority margins | trim, 0 | 70 | 0 |
| S | `prop-18x11-x070` | placement facts | trim, 0 | 69 | 0 |
| S | `swap-pusher-b` | trim nominal (reference-mission energy estimate) | trim, 0 | 66 | 0 |
| S | `wide-booms-cs110` | trim nominal (reference-mission energy estimate) | trim, 0 | 66 | 0 |
| G6 | ref | verify reference (diagnosis cell) | flown, 0 | 278 | 0 |
| G5 | `wingtip-tilt` | flown 22 m/s (diagnosis cell) | flown, 5 | 278 | 0 |
| G1 | `tailboom-bars` | flown payload 1 kg w90 (diagnosis cell) | flown, 0 | 283 | 0 |
| G2 | `swap-pusher` | flown growth 0.3 w90 (diagnosis cell) | flown, 5 | 283 | 0 |
| G10 | `underslung-lift` | turbulence light from 90° (diagnosis cell) | flown, 9 | 283 | 0 |
| G5 | ref | flown 17 m/s (diagnosis cell) | flown, 0 | 278 | 0 |
| G7 | `short-pods` | flown 40 °C 3000 m calm (diagnosis cell) | flown, 0 | 283 | 0 |
| G11 | `low-boom` | mass+15% w90 (diagnosis cell) | flown, 0 | 286 | 0 |
| G8 | `long-front-arm` | wind 5 m/s from 180° (diagnosis cell) | flown, 5 | 283 | 0 |
| G14 | `collective-shaft` | surface jam +5° cruise +10 s rudder (servo 3 rudder) (diagnosis cell) | flown, 5 | 285 | 0 |
| G9 | `wide-booms` | hover 0 m/s + gust 3.5 from 90° (diagnosis cell) | flown, 5 | 220 | 0 |
| G12 | `canted-lift` | fail cruise rotor 0 (tilt right) w90 (diagnosis cell) | flown, 5 | 271 | 0 |
| S | `outer-wing-tilt` | swirl off: trim nominal (diagnosis cell) | trim, 0 | 66 | 0 |

## 5. Carry-over of the swirl-off records

The carry-over is done by `scripts/placement-carry-over.js` and tested in `tests/placement-carry-over.test.js`.

**Rules:**

- A record is carried only if it verifies under the old tag: the hash of the old tag and the record's key fields must equal both the stored key and the file name.
- A swirl-on spec is never carried. A spec counts as swirl-on if any key ending in `slipstreamSwirl` has a value other than `false` or null. The unit test checks this on the real group S expansion: 32 flown and 11 trim specs.
- An existing record under the new tag is never overwritten.
- Old-tag records are left in place.

**Run:**

| quantity | flown | trim | total |
|---|---|---|---|
| old-tag records found (all verified) | 5,412 | 437 | 5,849 |
| carried to the new tag | 5,380 | 426 | 5,806 |
| swirl-on, not carried (flown again) | 32 | 11 | 43 |
| invalid or other tag | 0 | 0 | 0 |

A second run reports all 5,806 as already carried.

**Provenance.**

- Each carried record keeps `provenance: { carriedFromTag, carriedFromKey, carriedBy: 'PLAN D5 item 1' }`, and so does its line in `campaign/results.jsonl`. After the second carry-over (§13.5) the lines name `carriedBy: 'PLAN D5 item 1, D6 item 1'`; the source tag is still the flown one.
- `campaign/summary.json` has a `recordProvenance` block, and `campaign/summary.md` has a records paragraph. Both count:
  - 5,806 carried (5,380 flown, 426 trims);
  - 43 re-flown swirl-on runs (32 flown, 11 trims);
  - 0 other runs newly flown.

**Count note.** D5 item 1 spoke of "12 trims". Only 11 of the group S swirl trims are swirl-on. The 12th is the `outer-wing-tilt` swirl-off baseline: a swirl-off spec, so it is carried. It was found bit-identical both in the diagnosis and in this sample. D6 item 2 corrects the count to 11 swirl-on trims (§14).

## 6. Re-aggregation

1. **Listing.** `node scripts/placement-campaign.js --list --cuts none` lists only the 43 group S swirl-on cells to run (32 flown, 11 trims). The listing shows the stage-1 expansion of 5,846 runs; the G6 stage-2 plan flights expand to 5,849 in the full run.
2. **Full run.** `node scripts/placement-campaign.js --cuts none --workers 3` gave 5,849 runs: 43 executed, 5,806 from the cache and 0 errors.
3. **Checks on the new `results.jsonl`:**
   - The line order is identical to the version before the fix.
   - Every carried line is identical to its earlier line apart from `key` and the added `provenance`. The wall time is the original one.
   - All 43 re-flown records equal the diagnosis re-fly exactly.

## 7. Re-flown swirl-on cells

**All 32 flown cells pass with a safe landing.** Before the fix, 8 of 32 passed.

- The peak load factor is 1.72 g (`collective-shaft`, 22 m/s). In every run the control-rate and physics-step load factors are equal.
- The largest attitude is 19.9°.
- Per design, the largest tilt-hinge peak with swirl on is within 0.003 N·m of the largest swirl-off peak.

The table compares each cell's cruise power with the same cell flown with swirl off: G5 at the same speed and seed 0, or the G6 reference plan.

| design | cell | outcome | load factor, control rate / physics step (g) | max attitude (°) | cruise power, swirl on / off (W) | own swirl effect on cruise power | tilt-hinge peak, swirl on / off (N·m) | before the fix: status, physics-step g, hinge peak N·m |
|---|---|---|---|---|---|---|---|---|
| ref | G5 15 m/s | safe landing | 1.40 / 1.40 | 19.3 | 191.98 / 195.86 | −1.98 % | 1.002 / 1.002 | mission-fail, 9.7, 5.8 |
| ref | G5 17 m/s | safe landing | 1.37 / 1.37 | 19.1 | 217.78 / 221.87 | −1.84 % | 1.000 / 1.002 | mission-fail, 19.3, 17.5 |
| ref | G5 22 m/s | safe landing | 1.58 / 1.58 | 19.0 | 353.13 / 359.25 | −1.70 % | 0.998 / 0.998 | invalid-model-domain, 99.6, 105.4 |
| ref | G6 reference plan | safe landing | 1.37 / 1.37 | 19.8 | 218.08 / 222.16 | −1.84 % | 0.901 / 0.975 | invalid-model-domain, 1554.1, 1160.1 |
| `wingtip-tilt` | G5 15 m/s | safe landing | 1.37 / 1.37 | 19.3 | 199.36 / 208.17 | −4.23 % | 0.998 / 1.004 | invalid-model-domain, 3947.4, 3678.8 |
| `wingtip-tilt` | G5 17 m/s | safe landing | 1.37 / 1.37 | 19.0 | 219.63 / 228.33 | −3.81 % | 1.005 / 1.000 | mission-fail, 6.8, 4.5 |
| `wingtip-tilt` | G5 22 m/s | safe landing | 1.47 / 1.47 | 19.0 | 356.20 / 366.30 | −2.76 % | 1.007 / 1.001 | invalid-model-domain, 298.8, 251.6 |
| `wingtip-tilt` | G6 reference plan | safe landing | 1.37 / 1.37 | 19.9 | 219.98 / 228.65 | −3.79 % | 0.993 / 0.905 | invalid-model-domain, 458.2, 300.2 |
| `wide-booms` | G5 15 m/s | safe landing | 1.41 / 1.41 | 19.3 | 192.53 / 196.86 | −2.20 % | 1.002 / 0.999 | pass, 1.4, 1.0 |
| `wide-booms` | G5 17 m/s | safe landing | 1.37 / 1.37 | 19.1 | 217.43 / 222.10 | −2.10 % | 0.998 / 1.002 | invalid-model-domain, 65.1, 59.4 |
| `wide-booms` | G5 22 m/s | safe landing | 1.54 / 1.54 | 19.0 | 351.96 / 358.54 | −1.84 % | 1.004 / 1.003 | mission-fail, 4.4, 5.2 |
| `long-front-arm` | G5 15 m/s | safe landing | 1.39 / 1.39 | 19.3 | 193.52 / 197.47 | −2.00 % | 1.001 / 1.002 | mission-fail, 3.8, 1.2 |
| `long-front-arm` | G5 17 m/s | safe landing | 1.37 / 1.37 | 19.1 | 218.40 / 222.50 | −1.84 % | 1.002 / 1.003 | invalid-model-domain, 572.9, 696.5 |
| `long-front-arm` | G5 22 m/s | safe landing | 1.56 / 1.56 | 19.1 | 353.62 / 359.77 | −1.71 % | 0.995 / 0.996 | mission-fail, 21.1, 19.6 |
| `short-pods` | G5 15 m/s | safe landing | 1.45 / 1.45 | 19.5 | 193.22 / 196.16 | −1.50 % | 0.968 / 1.018 | invalid-model-domain, 101.1, 28.5 |
| `short-pods` | G5 17 m/s | safe landing | 1.41 / 1.41 | 19.4 | 221.97 / 225.11 | −1.40 % | 1.028 / 1.027 | mission-fail, 7.5, 2.2 |
| `short-pods` | G5 22 m/s | safe landing | 1.62 / 1.62 | 19.3 | 366.65 / 371.21 | −1.23 % | 1.015 / 1.014 | mission-fail, 1.6, 1.0 |
| `underslung-lift` | G5 15 m/s | safe landing | 1.38 / 1.38 | 19.3 | 191.88 / 195.76 | −1.98 % | 1.002 / 1.001 | pass, 1.4, 1.0 |
| `underslung-lift` | G5 17 m/s | safe landing | 1.38 / 1.38 | 19.1 | 217.85 / 221.94 | −1.84 % | 1.004 / 1.003 | pass, 1.4, 1.0 |
| `underslung-lift` | G5 22 m/s | safe landing | 1.56 / 1.56 | 19.1 | 353.23 / 359.36 | −1.71 % | 1.013 / 1.014 | mission-fail, 4.2, 3.4 |
| `canted-lift` | G5 15 m/s | safe landing | 1.37 / 1.37 | 19.3 | 191.94 / 195.82 | −1.98 % | 1.003 / 1.003 | pass, 1.4, 1.0 |
| `canted-lift` | G5 17 m/s | safe landing | 1.37 / 1.37 | 19.1 | 217.78 / 221.86 | −1.84 % | 1.004 / 1.003 | mission-fail, 60.7, 45.7 |
| `canted-lift` | G5 22 m/s | safe landing | 1.60 / 1.60 | 19.1 | 353.14 / 359.26 | −1.70 % | 0.999 / 1.000 | invalid-model-domain, 92.4, 88.8 |
| `low-boom` | G5 15 m/s | safe landing | 1.37 / 1.37 | 19.2 | 196.52 / 200.57 | −2.02 % | 0.964 / 1.004 | pass, 1.4, 1.0 |
| `low-boom` | G5 17 m/s | safe landing | 1.37 / 1.37 | 19.0 | 221.39 / 225.64 | −1.88 % | 1.002 / 0.922 | mission-fail, 6.2, 2.0 |
| `low-boom` | G5 22 m/s | safe landing | 1.59 / 1.59 | 19.2 | 359.10 / 365.45 | −1.74 % | 0.999 / 0.999 | mission-fail, 61.6, 44.0 |
| `tailboom-bars` | G5 15 m/s | safe landing | 1.38 / 1.38 | 19.3 | 192.14 / 196.05 | −1.99 % | 1.001 / 1.002 | pass, 1.4, 1.0 |
| `tailboom-bars` | G5 17 m/s | safe landing | 1.38 / 1.38 | 19.1 | 218.00 / 222.10 | −1.85 % | 1.001 / 1.003 | pass, 1.4, 1.0 |
| `tailboom-bars` | G5 22 m/s | safe landing | 1.60 / 1.60 | 19.1 | 353.51 / 359.65 | −1.71 % | 1.006 / 1.003 | pass, 1.6, 1.0 |
| `collective-shaft` | G5 15 m/s | safe landing | 1.38 / 1.38 | 19.2 | 203.26 / 207.46 | −2.02 % | 1.945 / 1.945 | invalid-model-domain, 579.8, 490.6 |
| `collective-shaft` | G5 17 m/s | safe landing | 1.38 / 1.38 | 19.0 | 226.97 / 231.46 | −1.94 % | 2.168 / 2.168 | mission-fail, 21.1, 2.2 |
| `collective-shaft` | G5 22 m/s | safe landing | 1.72 / 1.72 | 19.0 | 370.03 / 376.79 | −1.79 % | 2.149 / 2.148 | invalid-model-domain, 43.4, 6.8 |

### Per design

| design | runs passed | peak load factor (g) | max attitude (°) | own swirl effect on flown cruise power, 15 / 17 / 22 m/s | G6 reference plan, own swirl effect on cruise power | tilt-hinge peak, swirl on / off (N·m) | passed before the fix |
|---|---|---|---|---|---|---|---|
| ref | 4/4 | 1.58 | 19.8 | −1.98 / −1.84 / −1.70 % | −1.84 % | 1.002 / 1.002 | 0/4 |
| `wingtip-tilt` | 4/4 | 1.47 | 19.9 | −4.23 / −3.81 / −2.76 % | −3.79 % | 1.007 / 1.004 | 0/4 |
| `wide-booms` | 3/3 | 1.54 | 19.3 | −2.20 / −2.10 / −1.84 % | — | 1.004 / 1.003 | 1/3 |
| `long-front-arm` | 3/3 | 1.56 | 19.3 | −2.00 / −1.84 / −1.71 % | — | 1.002 / 1.003 | 0/3 |
| `short-pods` | 3/3 | 1.62 | 19.5 | −1.50 / −1.40 / −1.23 % | — | 1.028 / 1.027 | 0/3 |
| `underslung-lift` | 3/3 | 1.56 | 19.3 | −1.98 / −1.84 / −1.71 % | — | 1.013 / 1.014 | 2/3 |
| `canted-lift` | 3/3 | 1.60 | 19.3 | −1.98 / −1.84 / −1.70 % | — | 1.004 / 1.003 | 1/3 |
| `low-boom` | 3/3 | 1.59 | 19.2 | −2.02 / −1.88 / −1.74 % | — | 1.002 / 1.004 | 1/3 |
| `tailboom-bars` | 3/3 | 1.60 | 19.3 | −1.99 / −1.85 / −1.71 % | — | 1.006 / 1.003 | 3/3 |
| `collective-shaft` | 3/3 | 1.72 | 19.2 | −2.02 / −1.94 / −1.79 % | — | 2.168 / 2.168 | 0/3 |

**G6 reference plan energy.**

- ref: 188.40 Wh with swirl off, 185.33 Wh with swirl on (−1.63 %).
- `wingtip-tilt`: 194.75 Wh off, 188.23 Wh on.

### Swirl trims: the code before and after the fix

The 11 swirl-on trims were re-evaluated with the fixed code. Their cruise power rises by +0.002 to +0.004 W, and by +0.045 W for `collective-shaft`; hover power is unchanged. In cruise trim the tilt rotors see near-axial inflow, so the old and new expressions differ only through V versus Vax.

- At the reported precision, only `collective-shaft` moves: its own swirl effect goes from −1.95 to −1.93 %, and its trim Δ to ref with swirl on goes from +4.18 to +4.20 %.
- The other trim values do not change at the reported precision: ref −1.83 %, `wingtip-tilt` −3.79 %, `outer-wing-tilt` −1.61 %, and the 2.06 pt trim shrink of `wingtip-tilt`.

| design | cruise power before the fix (W) | after (W) | change (W) | hover power |
|---|---|---|---|---|
| `outer-wing-tilt` | 224.4095 | 224.4123 | +0.0028 | unchanged |
| ref | 218.0897 | 218.0919 | +0.0022 | unchanged |
| `wingtip-tilt` | 219.9711 | 219.9749 | +0.0039 | unchanged |
| `wide-booms` | 217.7348 | 217.7373 | +0.0025 | unchanged |
| `long-front-arm` | 218.7203 | 218.7226 | +0.0023 | unchanged |
| `short-pods` | 222.2954 | 222.2971 | +0.0017 | unchanged |
| `underslung-lift` | 218.1742 | 218.1764 | +0.0022 | unchanged |
| `canted-lift` | 218.0944 | 218.0966 | +0.0022 | unchanged |
| `low-boom` | 221.7071 | 221.7096 | +0.0025 | unchanged |
| `tailboom-bars` | 218.3120 | 218.3141 | +0.0022 | unchanged |
| `collective-shaft` | 227.2038 | 227.2488 | +0.0450 | unchanged |

## 8. Corrected flown swirl sensitivity

The table shows cruise power Δ to ref, with swirl on in both designs, from trim and from the flown G5 cells. "Shrink" is the off Δ minus the on Δ, in percentage points. The source is `results/verdicts.json`, from the independent tool. It agrees with the E10 table of `campaign/summary.md`.

| design | own swirl effect on trim cruise power | trim Δ to ref, swirl off → on | trim shrink (pt) | flown 15 m/s, off → on (shrink) | flown 17 m/s | flown 22 m/s |
|---|---|---|---|---|---|---|
| `outer-wing-tilt` | −1.61 % | +2.67 → +2.90 % | −0.23 | trim only | trim only | trim only |
| ref | −1.83 % | 0.00 → 0.00 % | 0.00 | 0.00 → 0.00 % (0.00) | 0.00 → 0.00 % (0.00) | 0.00 → 0.00 % (0.00) |
| `wingtip-tilt` | −3.79 % | +2.92 → +0.86 % | +2.06 | +6.29 → +3.85 % (+2.44) | +2.91 → +0.85 % (+2.06) | +1.96 → +0.87 % (+1.09) |
| `wide-booms` | −2.09 % | +0.10 → −0.16 % | +0.26 | +0.51 → +0.29 % (+0.22) | +0.11 → −0.16 % (+0.27) | −0.20 → −0.33 % (+0.13) |
| `long-front-arm` | −1.82 % | +0.28 → +0.29 % | −0.01 | +0.82 → +0.80 % (+0.02) | +0.29 → +0.28 % (0.00) | +0.15 → +0.14 % (+0.01) |
| `short-pods` | −1.39 % | +1.48 → +1.93 % | −0.45 | +0.15 → +0.65 % (−0.50) | +1.46 → +1.92 % (−0.46) | +3.33 → +3.83 % (−0.50) |
| `underslung-lift` | −1.83 % | +0.04 → +0.04 % | 0.00 | −0.05 → −0.05 % (0.00) | +0.03 → +0.03 % (0.00) | +0.03 → +0.03 % (0.00) |
| `canted-lift` | −1.83 % | 0.00 → 0.00 % | 0.00 | −0.02 → −0.02 % (0.00) | 0.00 → 0.00 % (0.00) | 0.00 → 0.00 % (0.00) |
| `low-boom` | −1.87 % | +1.70 → +1.66 % | +0.04 | +2.40 → +2.37 % (+0.03) | +1.70 → +1.66 % (+0.04) | +1.73 → +1.69 % (+0.04) |
| `tailboom-bars` | −1.83 % | +0.10 → +0.10 % | 0.00 | +0.10 → +0.08 % (+0.01) | +0.11 → +0.10 % (0.00) | +0.11 → +0.11 % (0.00) |
| `collective-shaft` | −1.93 % | +4.31 → +4.20 % | +0.11 | +5.92 → +5.88 % (+0.04) | +4.32 → +4.22 % (+0.10) | +4.88 → +4.79 % (+0.10) |

**Before the fix**, the tool had flown swirl-on Δ values only at 15 m/s, and only for six designs: `wide-booms`, `long-front-arm`, `underslung-lift`, `canted-lift`, `low-boom` and `tailboom-bars`. It had none at 17 or 22 m/s, and none for `wingtip-tilt`, `short-pods` or `collective-shaft`.

**WT-1 aero claim.** The claim is that `wingtip-tilt`'s cruise-power Δ at 17 m/s shrinks by at least 1.5 pt with E10 on in both designs. It is conditional on the swirl model and is never a primary verdict.

- The trim shrink is 2.06 pt.
- The flown check now exists: 2.06 pt at 17 m/s, the same as the trim shrink.
- For information, the flown shrink is 2.44 pt at 15 m/s and 1.09 pt at 22 m/s.
- On the G6 reference plan, `wingtip-tilt`'s energy Δ to ref goes from +3.37 % (off) to +1.57 % (on), a shrink of 1.81 pt.

## 9. Effect on the D4 item 11 hinge basis

PLAN D4 item 11 sets two bases, both the 99.9th percentile of the per-run peak tilt-hinge moment, with FoS 1.5:

- the **deciding** basis is all flown runs, with group S kept;
- the **information** basis leaves group S out.

Each is checked against the hinge-referred torque (rated × 0.9) and against the bare rated torque.

| design | servo | deciding 99.9th pct before the fix (N·m) | bigger servo before (hinge-referred / rated) | deciding 99.9th pct after (N·m, runs) | bigger servo after | information 99.9th pct (N·m, runs) | bigger servo, information | rated torque needed, deciding (rated / hinge-referred check, N·m) |
|---|---|---|---|---|---|---|---|---|
| ref | tilt-R | 584.56 | yes / yes | 2.55 (477) | yes / yes | 2.55 (473) | yes / yes | 3.83 / 4.26 |
| ref | tilt-L | 658.08 | yes / yes | 2.07 (477) | yes / no | 2.07 (473) | yes / no | 3.11 / 3.45 |
| `wingtip-tilt` | tilt-R | 2087.75 | yes / yes | 3.66 (469) | yes / yes | 3.66 (465) | yes / yes | 5.49 / 6.10 |
| `wingtip-tilt` | tilt-L | 2076.00 | yes / yes | 3.89 (469) | yes / yes | 3.89 (465) | yes / yes | 5.83 / 6.48 |
| `wide-booms` | tilt-R | 33.89 | yes / yes | 2.46 (468) | yes / yes | 2.46 (465) | yes / yes | 3.68 / 4.09 |
| `wide-booms` | tilt-L | 30.31 | yes / yes | 2.67 (468) | yes / yes | 2.68 (465) | yes / yes | 4.01 / 4.45 |
| `long-front-arm` | tilt-R | 380.38 | yes / yes | 2.45 (468) | yes / yes | 2.45 (465) | yes / yes | 3.67 / 4.08 |
| `long-front-arm` | tilt-L | 300.28 | yes / yes | 1.91 (468) | no / no | 1.91 (465) | no / no | 2.86 / 3.18 |
| `short-pods` | tilt-R | 16.21 | yes / yes | 2.13 (468) | yes / no | 2.13 (465) | yes / no | 3.20 / 3.55 |
| `short-pods` | tilt-L | 16.37 | yes / yes | 2.53 (468) | yes / yes | 2.53 (465) | yes / yes | 3.80 / 4.22 |
| `underslung-lift` | tilt-R | 2.55 | yes / yes | 2.18 (468) | yes / no | 2.18 (465) | yes / no | 3.27 / 3.63 |
| `underslung-lift` | tilt-L | 2.74 | yes / yes | 1.95 (468) | no / no | 1.95 (465) | no / no | 2.93 / 3.25 |
| `canted-lift` | tilt-R | 68.66 | yes / yes | 1.95 (468) | no / no | 1.95 (465) | no / no | 2.93 / 3.25 |
| `canted-lift` | tilt-L | 67.96 | yes / yes | 1.76 (468) | no / no | 1.77 (465) | no / no | 2.65 / 2.94 |
| `low-boom` | tilt-R | 22.74 | yes / yes | 1.80 (468) | no / no | 1.80 (465) | no / no | 2.71 / 3.01 |
| `low-boom` | tilt-L | 24.48 | yes / yes | 2.04 (468) | no / no | 2.04 (465) | no / no | 3.06 / 3.40 |
| `swap-pusher` | tilt-R | 2.16 | yes / no | 2.16 (489) | yes / no | 2.16 (465) | yes / no | 3.24 / 3.60 |
| `swap-pusher` | tilt-L | 2.20 | yes / no | 2.20 (489) | yes / no | 2.20 (465) | yes / no | 3.31 / 3.67 |
| `tailboom-bars` | tilt-R | 2.93 | yes / yes | 2.93 (468) | yes / yes | 2.94 (465) | yes / yes | 4.40 / 4.89 |
| `tailboom-bars` | tilt-L | 2.01 | no / no | 2.01 (468) | no / no | 2.01 (465) | no / no | 3.01 / 3.34 |
| `collective-shaft` | tilt | 264.81 | yes / yes | 5.63 (468) | yes / yes | 5.64 (465) | yes / yes | 8.44 / 9.38 |

**Bigger-servo count:**

| basis | needs a bigger servo, hinge-referred torque | needs a bigger servo, rated torque |
|---|---|---|
| deciding, before the fix | 11 of 11 (none pass) | 10 of 11 (`swap-pusher` passes) |
| deciding, after the fix | 9 of 11 (`canted-lift`, `low-boom` pass) | 7 of 11 (`canted-lift`, `low-boom`, `swap-pusher`, `underslung-lift` pass) |
| information (without S), after the fix | 9 of 11 (same) | 7 of 11 (same) |

- Before the fix, the defective swirl-on runs raised the deciding percentile of 9 designs: 8 of them to 16–2,088 N·m, and `underslung-lift` to 2.55 and 2.74 N·m.
- After the fix, the deciding basis gives the same yes or no as the information basis for every servo. The percentiles differ by at most 0.01 N·m.
- In group S no servo peak exceeds the stall torque (`results/flown-loads.md` §5). No group S run raises any design's maximum hinge moment or load factor.
- The largest rated torque needed, from the hinge-referred check on the deciding basis, is 6.48 N·m per pod (`wingtip-tilt`, left; 6.49 N·m on the information basis). The `collective-shaft` shared servo needs 9.38 N·m.
- This is the evidence behind D5 item 2: the pre-registered basis decides as registered.

## 10. Verdict invariance

**Generator versus tool.** `node scripts/placement-verdicts.js` re-derives 720 rows independently. All 720 agree with `campaign/summary.json`: 0 disagree, 0 appear in only one of the two, and 0 differ numerically.

**By row id, against the version before the fix.** 1,173 rows were compared: 1,159 are identical and 14 changed.

- The 14 changed rows are all swirl rows plus metadata:
  - the 11 E10 swirl sensitivity rows: `outer-wing-tilt`, ref, `wingtip-tilt`, `wide-booms`, `long-front-arm`, `short-pods`, `underslung-lift`, `canted-lift`, `low-boom`, `tailboom-bars` and `collective-shaft`;
  - the swirl block's WT-1 fields: the flown shrink is now 2.44 / 2.06 / 1.09 pt instead of none, and the trim shrink moved from 2.0560 to 2.0553 pt;
  - two metadata rows: the generation time and the code tag.
- Every primary, secondary, extra, requirements, strike, scorecard and hypothesis row is identical, as is every other sensitivity: the as-built reference, pusher wake, back-tilt clip, the sensitivity trims and the `short-pods` decomposition.

**Gear sensitivity.** It is not re-run. It reads only primary verdict rows, `campaign/uncertainty.json` and swirl-off trims, and none of these changed.

## 11. Browser check and tests

**Browser.** The rebuilt single-file app `dist/sky3-evtol-sim.html` was checked with this setup:

- design 2+2 tilt-rotor, placement Reference;
- Mission tab: transition test at 17 m/s with a 20 s cruise;
- the parameter "Rotor slipstream swirl on surfaces (sensitivity)" switched on;
- run at 16×.

**Result.**

- The mission completes and the aircraft lands.
- All phases are reached: takeoff, hover, front transition, cruise, back transition and land.
- The load factor is 1.36 g, both at the control rate and at the physics step.
- The maximum attitude is 19.5° and the maximum body rate 46.8 °/s.
- There were no quad-chutes and no page errors.

Before the fix, the same setup aborted the back transition at 51.5 s (764 °/s), reached 178.5 g at the physics step and ended in a ground impact.

**Tests.** `npm test` gives 730 tests: 730 pass and 0 fail. This includes the 2 new swirl-transition tests and the 4 new carry-over tests. After D6 item 1 the suite has 734 tests, all passing (§13.7).

## 12. Which study outputs changed

**Changed with this fix:**

- `src/physics/model.js`, `src/physics/rotor.js`, `tests/builder-placement.test.js` and `tests/swirl-transition.test.js`: the fix and its tests.
- `scripts/placement-carry-over.js` and `tests/placement-carry-over.test.js`: the carry-over and its unit test.
- `src/analysis/campaign.js`: aggregation and provenance only. It adds `isSwirlOnSpec`, `placementRecordProvenance`, the records paragraph in summary.md and the `provenance` field on results lines. These changes are not part of the code tag.
- `scripts/placement-campaign.js`: a cached record's provenance is passed through to its results line.
- `campaign/results.jsonl`:
  - the 43 swirl-on records are new;
  - the 5,806 carried lines have the new key and a `provenance` field;
  - everything else is unchanged.
- `campaign/summary.json` and `campaign/summary.md`:
  - the E10 table: the flown swirl-on values are now physical, and `collective-shaft` trim moved from −1.95 to −1.93 %, with Δ on from +4.18 to +4.20 %;
  - the records provenance;
  - the code tag.
  - Every pair, scorecard row and primary verdict is unchanged.
- `campaign/tables.md`: the code tag only.
- `results/verdicts.json` and `results/verdicts.md`: the E10 table, the WT-1 line and the metadata (§10).
- `results/flown-loads.json` and `results/flown-loads.md`: the deciding hinge basis and its drivers, and the group S rows (§9).
- `dist/sky3-evtol-sim.html`: rebuilt.

**Unchanged.** Regenerated and byte-identical, or not dependent on the fix:

- the placement data and uncertainty figures (`figures/`, 11 files);
- the campaign-report figures (`campaign/figures/`);
- `campaign/uncertainty.json`;
- `results/gear-sensitivity.*`;
- every swirl-off record;
- every primary verdict.

**Outputs owned by other steps that quoted the pre-fix swirl data.** They were regenerated on the fixed data after this step (PLAN D5 items 2–6):

- `structures.md` and `structures.json`: the §0 servo line and the §8 deciding hinge table, via `node scripts/structures.js` with the campaign.
- `figures/structures-hinge.svg`, which is drawn from `structures.json`. `figures/structures-margins.svg` shows the governing MoS as built, the tilt-arm f1 and the whirl speed, none of which uses the flown hinge moments, so it is byte-identical.
- `manufacturability.md` and `manufacturability.json`: the tilt-servo line on the deciding basis.
- `results/performance.md` and `results/performance.json`: the swirl-run finding, the flown column of the swirl sensitivity, the caveat row and the P1 proposal, which D5 item 2 withdraws (`node scripts/placement-performance/generate.mjs`).
- `results/hypotheses.md` and `results/hypotheses.json`: the WT-1 swirl note, since a flown check now exists.

**Sentence in `results/flown-loads.md` §2.** The generator `scripts/placement-flown-loads.js` used to print the fixed text "With group S kept (information). Its E10 swirl-on runs carry non-physical loads (§5)", which no longer matched the data: §5 shows 0 group S servo peaks above stall, and no group S run raises any design's maximum. The generator now derives the sentence from the servo peaks above stall in the excluded group ("None of its runs has a servo peak above stall (§5)"); no number in `flown-loads.*` changed.

## 13. Fold-blend bound on the swirl (PLAN D6 item 1)

An adversarial review of the D5 fix found one more corner where the swirl was out of bound. D6 item 1 adopts the review's fix. Like D5, the decision is post-hoc and changes no rule, verdict or tally.

### 13.1 Finding

The review swept 300,800 rotor states:

- the three rotor types of the study: the 16×10 folding tilt prop (`ref`), the 18×11 folding tilt prop (`short-pods`) and the 20×6.5 lift prop;
- Ω 0.5–800 rad/s, V 0–36 m/s, inflow angle 0–180° and ground distance down to 0.3 R.

The measure is the peak swirl speed divided by the free-stream speed of the slipstream, U = V + 2v_i.

| rotor | worst ratio with the D5 fix | worst ratio with the D6 fix |
|---|---|---|
| 16×10 folding tilt prop | 3.19 | 0.937 |
| 18×11 folding tilt prop | 3.43 | 0.917 |
| 20×6.5 lift prop | 0.637 | 0.637 |

- With the D5 fix the swirl stays below U in every state but one corner: a folding tilt prop below its fold speed in almost no inflow (Ω 8–16 rad/s, V ≈ 0.01 m/s, 0–70° off the axis).
- The fold speed is `FOLD_OMEGA` = 40 rad/s. In that corner the ratio reached 3.43 (18×11 at Ω 8 rad/s, V 0.01 m/s, 60° off the axis: 0.111 m/s of swirl against U = 0.032 m/s). 713 states were above 1 U and 173 above 2 U. The largest swirl speed there was 0.37 m/s.
- Everywhere else the worst ratio is 0.937, in hover or ground idle (V = 0).
- In flight the corner is never reached. A monitor over all 32 flown swirl-on cells (2.41 million control-rate evaluations) found a worst ratio of 0.188 at a point and 0.178 averaged over a strip span, and a largest swirl speed of 4.18 m/s. The fold never engaged while the swirl was on.

### 13.2 Cause

A folding prop below its fold speed blends two rotors (`rotorCore` in `src/physics/rotor.js`). With fold engagement e and u = 1 − e, the unfolded torque Q and induced velocity v_i are both scaled by u; the folded blades add drag but no torque and no induced flow.

The swirl coefficient divides the torque by a mass-flux speed built from v_i. It therefore keeps the unfolded ratio Q/v_i, while U = V + 2v_i shrinks with u. Relative to its slipstream the swirl grows as 1/u.

### 13.3 Fix

For a folding prop (e > 0), `swirlCoef` uses the unfolded induced velocity v_i/u:

  coef = s·Q·(Vn + 2v_i/u) / (2π·ρ·(V + 2v_i/u)·(Vn + v_i/u)·R²·I).

- This is the swirl of the unfolded rotor (Q/u, v_i/u) times its weight u, plus a folded rotor that carries no swirl.
- With e = 0, which holds for every non-folding rotor and for a folding prop outside the fold, the expression is the D5 one, unchanged.
- u ≤ 0 (fully folded) gives no swirl.
- `src/physics/model.js` passes the fold engagement (`a.foldFrac`) to the rotor state inside the existing swirl guards.
- With the fix, the worst ratio over the whole grid is 0.937 and no state is above U.

**Test.** The new `tests/swirl-fold.test.js` takes the folding props of `ref` (16×10) and `short-pods` (18×11) below the fold speed in weak axial inflow: Ω 4–32 rad/s, V 0.01–0.05 m/s, 0°, 30° and 60° off the axis. It requires the peak swirl, probed in the wake, to stay at or below 2 U.

- It fails without the fix: 16×10 at Ω 8 rad/s, V 0.01 m/s, 0°, fold engagement 0.896 gives 0.0765 m/s of swirl against 2 U = 0.0712 m/s.
- It passes with the fix, together with `tests/swirl-transition.test.js`, `tests/builder-placement.test.js` and `tests/placements.test.js` (28 of 28).

### 13.4 Code-path proof: the fix cannot reach a swirl-off run

**Claim.** Every executable line that D6 item 1 adds runs only when `aero.slipstreamSwirl === true`.

**The added executable code and its guards:**

1. `src/physics/model.js:423` (detailed evaluation) adds `rotorStates[i].fold = a.foldFrac;` inside
   `if (swirlOn) { rotorStates[i].Q = a.Q; rotorStates[i].rho = rho; rotorStates[i].spin = r.spin; rotorStates[i].V = vNorm(vHub); rotorStates[i].fold = a.foldFrac; }`
2. `src/physics/model.js:427` (reused records) adds `rs.fold = a.foldFrac;` inside
   `if (swirlOn) { rs.Q = a.Q; rs.rho = rho; rs.spin = r.spin; rs.V = vNorm(vHub); rs.fold = a.foldFrac; }`
3. `src/physics/rotor.js:1175–1183`, inside `swirlCoef`:
   `const e = s.fold;` `if (e > 0) {` `const u = 1 - e;` `if (!(u > 0)) return 0;` `const viU = vi / u;` `return (sp * Q * (Vn + 2 * viU)) / (2 * Math.PI * rho * (V + 2 * viU) * (Vn + viU) * s.R * s.R * SWIRL_I);`
   Lines 1177–1179 are a comment.

**Why none of it runs with the switch off:**

- The guard of items 1 and 2 is `const swirlOn = !!(model.aero && model.aero.slipstreamSwirl === true);` (`model.js:173`).
- The `fold` field of a wash rotor state is written only at `model.js:423` and `427`. Its only reader is `swirlCoef` (`rotor.js:1175`). The reused records `rsRec` (`model.js:141`) are created without `fold` and without `Q`.
- `swirlCoef` has the same two call sites as before, and both need `s.Q` to be set, which happens only under the same guard:
  - `rotor.js:1231–1232` (`rotorWashInto`, inside `if (swirl) {` at 1227):
    `if (!s || (mask && !mask[i]) || s.Q === undefined || !(Math.abs(s.vi) > 1e-6)) continue;`
    `const Vn = s.Vax > 0 ? s.Vax : 0, c = swirlCoef(s, Vn);`
  - `rotor.js:1302` (`packRotorWash`): `P[o + 14] = s.Q !== undefined ? swirlCoef(s, P[o + 11]) : 0;`
    The packed swirl pass (`rotor.js:1341–1344`) skips every rotor with `P[o + 14] === 0`.

**Swirl on, fold not engaged.** The fold engagement starts at 0 (`rotor.js:901`, `vFold = 0`) and is set only inside the fold blend. With e = 0, `e > 0` is false and `swirlCoef` returns the D5 expression at `rotor.js:1185`. So a swirl-on run in which the fold never engages is unchanged too, which is what the re-fly in §13.6 shows.

The flag sources are as in §3: `builder.js` sets the flag only on `=== true`, `placements.js` sets it to `false`, and only the group S E10 model form turns it on in the campaign.

### 13.5 Second carry-over

The fix changes the code-closure hash, so the code tag changes a second time.

| tag | role |
|---|---|
| `placement-1-9808d15b1863-10d0fb22` | the campaign as flown |
| `placement-1-242c3ad855c7-10d0fb22` | intermediate: the D5 fix (§1–§12); superseded |
| `placement-1-0ae9802759b9-10d0fb22` | final: the D5 fix plus the D6 fold-blend bound |

The executor hash `10d0fb22` did not change.

As D6 item 1 requires, the swirl-off records were carried **directly from the originally flown tag**, not from the intermediate one:

`node scripts/placement-carry-over.js --from-tag placement-1-9808d15b1863-10d0fb22 --to-tag placement-1-0ae9802759b9-10d0fb22`

A dry run first gave the same counts. The rules are those of §5.

| quantity | flown | trim | total |
|---|---|---|---|
| records of the flown tag (all verified) | 5,412 | 437 | 5,849 |
| carried to the final tag | 5,380 | 426 | 5,806 |
| swirl-on, not carried (flown again) | 32 | 11 | 43 |
| invalid | 0 | 0 | 0 |

- The cache held 11,698 record files: 5,849 of the flown tag and 5,849 of the intermediate tag, which the tool counts as another tag and leaves alone.
- Nothing was already present under the final tag. A second run reports all 5,806 as already carried.
- The records of the flown and the intermediate tag stay in the cache, which now holds 17,547 record files (17,504 right after the carry-over, plus the 43 re-flown records).
- Each carried record has `provenance: { carriedFromTag: 'placement-1-9808d15b1863-10d0fb22', carriedFromKey, carriedBy: 'PLAN D5 item 1, D6 item 1' }`, and so does its line in `campaign/results.jsonl`.

### 13.6 Re-fly and comparison

1. **Listing.** `node scripts/placement-campaign.js --list --cuts none` lists 43 runs to fly out of 5,846 at stage 1: 32 flown runs and 11 trims, all of them group S swirl-on cells. Every other group lists 0.
2. **Full run.** `node scripts/placement-campaign.js --cuts none --workers 3` gave 5,849 runs: 43 executed, 5,806 from the cache, 0 errors, in 7 min 17 s.
3. **Comparison with the D5 `results.jsonl`, line by line:**
   - Both files have 5,849 lines, in the same order.
   - Every line is identical apart from `key`, `provenance` and `wallS`.
   - In the 5,806 carried lines only `provenance.carriedBy` changed, from `PLAN D5 item 1` to `PLAN D5 item 1, D6 item 1`. `carriedFromTag`, `carriedFromKey` and the wall time are unchanged.
   - **The 43 swirl-on records are identical to the D5 re-fly in every metric leaf** (9,832 leaves, exact doubles); only their key and wall time differ. This matches the review, which had re-flown them bit-identical with the fix.
   - So no output row changes.
4. **Record provenance** in `campaign/summary.json` and `summary.md`: 5,806 carried (5,380 flown, 426 trims) from `placement-1-9808d15b1863-10d0fb22`, 43 swirl-on runs re-flown under the final tag (32 flown, 11 trims), 0 other runs, 0 missing, 0 swirl-on runs carried.

### 13.7 Outputs regenerated for the final tag

| output | what changed |
|---|---|
| `campaign/summary.json`, `summary.md`, `tables.md` | the code tag, the record-provenance rule and the generation stamp; every pair, scorecard row and verdict is unchanged, and the campaign figures are byte-identical |
| `results/verdicts.json`, `verdicts.md` | by row id, 1,173 rows: 1,171 identical, 2 changed (generation time and code tag). Generator against tool: 720 of 720 agree, 0 disagree, 0 in only one of the two, 0 numeric differences |
| `results/flown-loads.md` | byte-identical |
| `results/flown-loads.json` | the generation stamp and the cache keys of the 21 runs it names as drivers, which follow the tag |
| `structures.md/json`, `manufacturability.md/json` | the generation stamp and the provenance line only; the five structures and manufacturing figures are byte-identical |
| placement data and uncertainty figures (`figures/`, 11 files) | byte-identical |
| `results/gear-sensitivity.*` | not re-run: none of its inputs changed |
| `results/performance.*`, `results/hypotheses.*` | the code tag and the text of D6 items 1–3 |
| `dist/sky3-evtol-sim.html` | rebuilt |

**Browser.** The rebuilt single-file app was checked as in §11 (transition test at 17 m/s, 20 s cruise, swirl option on, 16×):

| placement | tilt props | outcome | load factor, control rate / physics step (g) | max attitude (°) | max body rate (°/s) | quad-chutes | page errors |
|---|---|---|---|---|---|---|---|
| Reference | 16×10 folding | mission complete, landed | 1.36 / 1.36 | 19.5 | 46.8 | 0 | 0 |
| `short-pods` | 18×11 folding | mission complete, landed | 1.45 / 1.45 | 19.7 | 49.1 | 0 | 0 |

The Reference run is identical to the D5 browser check.

**Tests.** `npm test`: 734 tests, 734 pass, 0 fail. This includes the new `tests/swirl-fold.test.js` and the carry-over test, which now expects `carriedBy: 'PLAN D5 item 1, D6 item 1'`.

## 14. Count correction (PLAN D6 item 2)

D5 item 1 spoke of "32 flown, 12 trims". The swirl-on cells are **32 flown runs and 11 trims, 43 records**. The twelfth group S trim is the `outer-wing-tilt` swirl-off baseline: a swirl-off spec, so it is carried, and it was bit-identical in the diagnosis and in the equality sample (§4). D6 item 2 corrects the count; no data change.

## 15. Limitation: the E10 mass flux in edgewise flow

This is a model-form remark of the review, not a defect.

- E10 sets the swirl so that the angular-momentum flux of the far wake equals the rotor torque. The mass flux in that balance is ρ·U·π·R_w∞², with U = V + 2v_i and the far-wake radius R_w∞² = R²·(Vn + v_i)/(Vn + 2v_i).
- In edgewise flow (Vn = 0) the area is π·R²/2, so the mass flux is ρ·π·(V + 2v_i)·R²/2. That is about half the Glauert mass flux through the disc, ρ·π·R²·V.
- The swirl of an edgewise rotor can therefore be up to about 2× a flux-consistent value. The model follows E10 as written.
- It does not touch the WT-1 cruise check: there the tilt props are axial (Vn = V), and the two fluxes agree.
