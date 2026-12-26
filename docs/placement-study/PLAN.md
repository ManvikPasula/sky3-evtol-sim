# Motor-placement study for the 2+2 tilt-rotor: pre-registration

> **Study complete (note added 2026-12-25; the pre-registration text below is unchanged).** The results are in the report [MOTOR_PLACEMENT_STUDY.md](../MOTOR_PLACEMENT_STUDY.md) ([PDF](../MOTOR_PLACEMENT_STUDY.pdf)). Everything decided after this plan was written is recorded at the end of this file: the [Deviations D1–D6](#deviations) (D1–D3 before any study flight, D4 during the flights, D5 and D6 after the results were read) and the [Review changes](#review-changes-adversarial-review-2026-12-23-before-any-study-flight). The study code and data are on `main` since commit 4fc7756; [README.md](README.md) maps every study file.

**Status:** PRE-REGISTRATION. Written 2026-12-23, before any placement variant is flown in this study. The selection, parameter deltas, fairness rules, hypotheses, decision rules, structural method and manufacturability rubric weights below are fixed. Anything decided after the first study flight goes in a dated "Deviations" section at the end of this file, with the reason. The study does not overwrite the original text.

**Pre-flight revision (2026-12-23, still before any study flight).** A consistency review against the three lens proposals, the current fault model (`src/sim/faults.js`) and the current schema made these changes, so they are not Deviations:

- corrected proposer attributions and two rejection reasons (§2.3);
- added two rejected-candidate checks with numbers: a fuselage-mounted front pair, and `wide-booms` with a 1.10 m centre section (§2.3, Appendix A);
- E6 and E8 restated against what the code already has (§2.4);
- the CG-rule fallback stated (F2) and the single-rudder tail of #8 and #9 stated (F4);
- static motor-out, transition-corridor and CG-range checks added to P0 (§4.2);
- G14 rewritten to use the existing servo faults (§4.2).

Spot checks of Appendix A on the screening copy reproduced its values exactly (ref, #2, #6, #7, #8, #9, #10).

**Adversarial review (2026-12-23, still before any study flight).** An independent review changed the plan in place; every change is listed in "Review changes" at the end of this file. The main ones:

- **F7 rewritten.** In flown checks the reference drives its front tilt servos to the −20° limit for 2–5 s in every back transition and at touchdown. That is past the prop–boom contact angle (−18.75°), so the strike is real and not just a sweep artefact. Every design now flies a strike-free servo range (§3.2 F7), and the unmodified reference becomes a link sensitivity.
- **Stand-ins booked.** Unmodelled hardware that biased energy in favour of a variant now has mass and drag stand-ins: the #7 saddles and posts, the #10 shaft mass, the #1 extra harness, and a uniform spar/tube re-sizing rule (§3.2 F9, F11).
- **Swirl sensitivity made symmetric.** The swirl model (E10) now applies to the reference and every tractor design, not only #1 (F10, §4.5).
- **#4 relabelled M.** Its hover saving comes from the prop change.
- **Rubric hypotheses added.** Every M or P+M variant now has one.
- **Statistics tightened.** The decision tiers get a 1 % practical floor, the envelope rule is aligned with `campaign.js`, and the E1 coefficient is shared across designs.
- **CPU budget re-based** on measured run times.
- **Whirl screen and rubric anchors fixed** as formulas.

**Screening numbers in this file are indicative.** They come from quick trims (`evaluatePreset` quick, trim and authority analysis, builder checks) on a copied tree, taken while the physics-audit fixes (F01–F29) were still landing in the main tree. Some numbers also use scratch builder extensions (E1–E3) that do not exist in the repository yet. The study regenerates every number after the fixes and extensions land. No screening number is a study result.

---

## 1. Purpose, request and reference design

### 1.1 The user's request (verbatim)

> "After finishing the fixes and the second version of the original design comparison, please run another design comparison. This should focus on the 2p2 plane design where you evaluate different versions of the motor placement on the plane. For example, one where the front motors are on the wingtips or other rearrangements of how the motors are placed. Please choose around 10 different motor placement configurations. Choose a placement configuration if you believe the design will improve flight and aerodynamic performance OR it will make manufacturing more robust and easier. A placement config doesn't have to fulfil both to be chosen, just one is fine. In the design comparison review, include analysis on the manufacturability and structural robustness of each configuration design alongside performance results"

> "make sure that these variants are included in the simulator browser as well so that we can test each of the 10 ourselves, make it so if the 2p2 tiltrotor design is selected it allows for further customization of a preset design to use"

Two further user constraints apply to every variant:

- In wing-borne cruise the aircraft flies on its aerodynamic surfaces like a normal aeroplane (ailerons, elevator, rudder are the primary effectors; differential thrust only as a secondary stage).
- The preset's surface set is kept, so every variant keeps the tilt-2p2 ailerons, elevator and rudder.

### 1.2 Purpose

The study compares about 10 placements of the four motors on the tilt-2p2 against the unmodified tilt-2p2. It reports two things for each placement:

1. Flight and aerodynamic performance: energy, hover, cruise, wind, robustness and failures.
2. Structural robustness and manufacturability, using a preliminary method (audit F27) and a manufacturability rubric fixed in advance.

The study gives no single winner. It produces a scorecard and the trade-offs, and the decision stays with the team.

### 1.3 Reference design (`tilt-2p2`, `src/vehicle/presets.js`)

| Item | Reference value |
|---|---|
| Wing | span 2.50 m, chord 0.31 m root / 0.22 m tip, centre panel 0.80 m (3 panels), dihedral 2°, incidence 2°; ailerons 0.44–0.92 of the semi-span, 25 % chord, ±20° |
| Fuselage | nose at x 0.55, length 1.0 m |
| Booms | 2 × Ø25 mm at y ±0.41 m, z 0.02 m, running from the front pivot to the H-tail |
| Tail | twin-boom H-tail at x −1.00 m, area 0.105 m², span = 2·booms.y, fin area 0.064 m², fin height 0.20 m, η 0.95; elevator + rudder |
| Front pair ("tilt") | boom mount, x 0.70 m, z −0.06 m, 16x10 folding prop on MN501-S KV360, tractor; tilt hinge in pitch, pivot offset 0.05 m, range −20°…100°, cruise 90°, 90°/s, allocated in hover; spinRight +1 |
| Rear pair ("lift") | boom mount, x −0.54 m, z −0.06 m, 20x6.5 lift prop on MN501-S KV360, stopped in cruise; spinRight −1 |
| Pack / payload / avionics | 6S4P P45B at x −0.185 m; payload 1.5 kg at x 0.06 m; avionics at x 0.36 m |
| Gear | front legs x 0.30 m, rear legs x −0.40 m, z 0.25 m |
| Screening, current builder | MTOW 8.143 kg; cruise-pose CG 30.0 % MAC; SM 15.3 %; hover 1092 W; cruise 218.1 W at 17 m/s (3.56 Wh/km); reference mission 184.3 Wh; endurance 67.5 min (15 °C) / 59.7 min (−10 °C cold-soaked); T/W 1.901, moment-balanced 1.754, worst corner 1.389 (SKY3-008 warn); stall 11.38 m/s (trim); transport 10 pieces, 2 layers, 270 mm stack |

**New finding from screening.** The tilt-range clearance sweep (planned as extension E4) shows that the reference front prop strikes its own boom when tilted back. Clearance falls below 10 mm at −16° and reaches −5 mm (an overlap) at the −20° servo limit. The builder misses this because `propClearance` checks only the hover and cruise poses.

**Flown check (review).** The reference was flown on the current tree:

- **Back transition.** The transition-test mission at 0 and 6.5 m/s (head and tail wind) puts both front tilt servos at −20.0° in every back transition, with the props turning at 400–4000 rpm. −18.75° is the angle where the disc first touches the boom (clearance ≤ 0). Time spent beyond it: 4.7 s in calm air, 2.0 s in a 6.5 m/s tail wind, and at least 0.1 s in a 6.5 m/s head wind (minimum −19.9°).
- **Touchdown.** The servos also go to −20° for about 0.6 s at touchdown.

On the real aircraft this is a prop strike in every back transition. §3.2 F7 therefore makes every design fly its strike-free range. With the clipped range (−15°) the reference still completes the same flights, with the same back-transition time and energy within 1 %.

---

## 2. Selection

### 2.1 How the selection was made

Three design lenses each proposed candidates, 21 in total:

- aero-first
- manufacturing-first
- control/safety-first

Each candidate was built on a copied tree, checked for prop clearance, packaging and transport, and screened (Appendix A). A placement was selected when it met three conditions:

1. **Rule.** It is expected to improve flight or aerodynamic performance, or to make manufacturing more robust or easier. One of the two is enough.
2. **Coverage.** Together, the selected placements cover the design space:
   - front and rear stations
   - wingtip, wing and boom mounts
   - which pair tilts
   - tractor and pusher
   - vertical offset
   - cant
   - lateral spacing
   - boom and tail-boom layout
   - the number of tilt actuators
3. **Representability.** The simulator can represent it faithfully, or the extension it needs is small and listed in §2.4.

Near-duplicates were merged into one variant, and the rest are kept as trim-only sensitivities. Every selected variant keeps the 2+2 motor architecture: 4 motors, the same 4 motor types and the same 4 prop types. Only `swap-pusher` changes which pair tilts, and that change is the purpose of the variant.

### 2.2 Selection table

Criterion: **P** = flight / aerodynamic performance, **M** = manufacturing robustness / ease, **P+M** = both. Screening deltas are against the reference, with segmented boom drag (E1) applied to both. The full hypotheses are in §3.4.

| # | id | Name | What changes | Crit. | Why chosen | Key pre-registered hypotheses (metric, direction, size) | Proposed by |
|---|---|---|---|---|---|---|---|
| 0 | `ref` | tilt-2p2 reference | nothing | — | baseline for every pairwise comparison | — | — |
| 1 | `wingtip-tilt` | Wingtip front tilt pods | front tilt pods move from the boom fronts to the wingtips (y 1.25 m) on nacelle beams; rear lift rotors stay on short booms | P | the user's own example. Tractor rotors at the tip, turning against the tip vortex, are the classic aero argument (swirl recovery, lower induced drag). Checked: `spinRight +1` is inboard-up in cruise (ω along +x, clockwise seen from behind), which is the beneficial sense. D/b = 0.16, only the inboard half of the disc lies ahead of the wing, and the disc sits about 1.7 D ahead of the leading edge. The effect is **not in the base model** (E10 sensitivity only). Hover yaw arm ×3 | WT-1 cruise W +2 % (+2.6 % with the harness stand-in) in the base model. With swirl on in *both* #1 and the reference, the Δ shrinks by about 2 pt to ≈ tie. WT-2 hover W +7 % (worse); WT-3 hover yaw authority ×2.5 → G9 hold ≥ ref; WT-5 cruise motor-out survival ≤ ref; WT-7 whirl-flutter flag | aero, ctrl, mfg |
| 2 | `wide-booms` | Wide booms | booms (and both rotor pairs, fins and H-tail ends) move from y 0.41 to y 0.55 m | P | larger roll/yaw arms for the weakest hover axis (yaw). The rear discs also move further from the fuselage (inner disc edge to fuselage side 46 → 186 mm), a blockage benefit the model does not represent and that is not scored. The SM rise comes from the wider tail (F3 confound) and is not counted as a benefit | WB-1 hover yaw authority +34 %, roll +11 %; WB-2 SM +3.4 pt; WB-3 energy tie (\|Δ\| < 1 %) | aero, ctrl |
| 3 | `long-front-arm` | Long front arm | front pivots move from x 0.70 to 0.80 m | P | moves the hover thrust centroid forward to the CG → better moment-balanced thrust margin (SKY3-008) | LA-1 balanced T/W +7.8 %, worst corner +0.11; LA-2 energy tie; LA-3 pitch authority −7 % | aero |
| 4 | `short-pods` | Close-coupled front pods | front pivots move from x 0.70 to 0.59 m, with 18x11 folding front props (forced, §3.2 F1) | M | shorter and stiffer front cantilevers, less wiring and boom tube. The 18x11 front prop is a *forced enabler* (§3.2 F1), not a placement choice: its hover saving is a prop effect and is reported separately from the placement effect (decomposition rows `short-pods-16x10` and `prop-18x11-x070`). The design's P verdicts are shown, but the scorecard credits the placement only with the x-shift part | SP-1 hover W −5 % (better, prop-attributed); SP-2 cruise small worse, mission tie; SP-3 T/W +7 %; SP-6 front boom f1 +33 % | mfg |
| 5 | `underslung-lift` | Under-slung rear lift rotors | rear motors are hung inverted under the boom (hub z −0.06 → +0.10 m; prop below the boom) | P | the boom sits in the inflow instead of the wake → less hover download | UL-1 hover download −0.8 pt → hover W −1 % (on the 1 % floor: tie or small better); UL-2 energy tie; UL-3 ground clearance 310 → 150 mm | aero |
| 6 | `canted-lift` | Canted rear lift rotors | rear lift rotors canted 10° in the torque-aiding sense (angle chosen by the rule in §3.3) | P | adds yaw authority from thrust vectoring at ~1 % hover cost; the weakest hover axis is yaw (fraction 1.16) | CL-1 yaw authority +11 %, rate-limited yaw accel +41 %; CL-2 hover W +1.1 %; CL-3 G12 hover motor-out survival ≥ ref | ctrl; aero (5° / 8° screened); mfg uses cants in #10 |
| 7 | `low-boom` | Low booms, strike-free tilt | booms 50 mm lower (z 0.02 → 0.07 m) on saddles; tilt range −28°…95° | P+M | the reference's strike can also be removed in software by clipping the servo range to −15° (the F7 primary reference). #7 tests whether keeping a large *strike-free* back-tilt range (−28°) through geometry is worth lower booms. P: more back-tilt for deceleration and gust rejection. M: a ≥ 10 mm geometric strike margin over the whole range, so a servo overshoot or mis-rigging cannot reach the boom, which the clipped reference cannot guarantee. Cost: saddles, taller tilt posts, +1 transport layer | LB-1 13° more strike-free back-tilt than the clipped reference; LB-2 energy small worse (+1.7 % with the saddle and post stand-ins); LB-3 cruise-pose clearance 18 mm; LB-5 back-transition time tie or small better | ctrl |
| 8 | `swap-pusher` | Swapped pairs: front fixed lift, rear pusher tilt | the tilting pair moves to the rear as pushers (x −0.62 m) and the fixed lift pair to the front (x 0.42 m); conventional tail on a central tail boom | P+M | **changes which pair tilts.** Puts the cruise props behind the wing, protects the tilt mechanisms in a nose-over, and puts the front lift motors on short stiff stubs. In the model the cruise saving comes from removing the tractor slipstream from the booms, hubs and wing, plus a wing/tail lift-share change (decomposition in Appendix A). The real pusher wake-ingestion loss is not modelled and is carried as an uncertainty input | SW-1 cruise W −1.4 %, mission −1.5 % (small better; the pusher-wake input may erase it); SW-2 hover W −2 %; SW-3 yaw authority +23 %; SW-5 G8 envelope two-sided; SW-7 rubric better | mfg, ctrl |
| 9 | `tailboom-bars` | Rotor bars + central tail boom | booms end at the rear rotors; a conventional tail on one central tail boom replaces the twin-boom H-tail | M | the tail becomes a single removable module; the rotor bars are identical straight tubes; this also isolates the tail-boom effect inside #8 | TB-1 energy tie; TB-3 rubric better; TB-4 rear-stub resonance flag | mfg |
| 10 | `collective-shaft` | Collective tilt cross-shaft | one servo drives both front pods through a cross-shaft (no differential tilt); cants (rear 15°, front 6°) recover hover yaw | M | removes one tilt actuator and its calibration; tilt is mechanically symmetric, so an asymmetric tilt failure cannot happen. *Contestable*: the shaft adds 4 bearings, two cranks, a field coupling (the front boom halves are separate transport pieces), a fairing and four cant wedges. CS-6 therefore tests the M claim itself | CS-1 tilt actuators 2 → 1; CS-2 hover W +5 %, mission +3.2 % (worse, with the mass stand-in; the shaft's hover download adds 0.5–2.7 % hover); CS-3 roll authority −21 %; CS-4 tilt-jam survival ≥ ref; CS-6 rubric better (selection claim) | mfg |

Together the 10 variants cover:

- **Front station:** #3 forward, #4 aft.
- **Rear station:** #8 moves the rear rotors.
- **Mount type:** wingtip (#1), wing (#1 sensitivity), boom (all others). The fuselage mount was screened and rejected (§2.3).
- **Tilt-pair choice:** #8.
- **Tractor / pusher:** #8, and #5 inverted.
- **Vertical offset:** #5, #7.
- **Cant:** #6, #10.
- **Lateral spacing:** #1, #2.
- **Boom count / layout:**
  - #1: front boom halves replaced by wingtip pod beams;
  - #8 and #9: rotor bars plus a central tail boom (3 tubes instead of 2 booms);
  - #4: shorter front boom halves.
- **Actuator count:** #10.
- **Criteria:** five performance-led variants (#1, #2, #3, #5, #6), three manufacturing-led (#4, #9, #10) and two that serve both (#7, #8). #4 was relabelled from P+M to M in review, because its performance gain comes from the forced prop change.

**Buildable now (stock builder, Appendix A "lumped" columns):**

- **#2–#9** build as they are. Every parameter they use exists.
  - #7 also needs the review's saddle and tilt-post stand-ins: `mass.extra`, `gear.CdA` and `structure.tiltExtra` (§3.1).
- **#1** builds only with mass stand-ins (`structure.tiltExtra`, gear mass, and the review's harness-mass stand-in `mass.extra`). Without E2/E3 the wingtip mount gives no nacelle drag body, no clearance sample and no mesh.
- **#10** is approximated by `tilt.allocate:false` plus a gear-CdA stand-in and the review's mass stand-in (`structure.tiltExtra += 0.052` per tilt unit).
  - It needs E5 to become one servo with the shaft's own mass and drag, including the hover download of the shaft fairing.
  - `allocate:false` also removes *collective* tilt from the hover allocation. The E5 shared servo keeps it, so the approximation is pessimistic on hover position control.
- **E1** (segmented boom drag) is needed by all 11 designs for a fair download comparison. Without it, #1 reads a 4.3 % download artefact and the #5 benefit is invisible.

### 2.3 Rejected or merged candidates

| Candidate (lens) | Decision | Reason |
|---|---|---|
| `outer-wing-tilt`: pods at y 1.05 m, disc inside the tip (aero) | merged into #1 as a trim-only sensitivity | near-duplicate of #1 (hover +5.2 %, cruise +1.9 %, the same structural issues). Kept to separate the tip-position effect from the wing-mount effect |
| `wingtip-tilt` at x 0.65 with a 0.058 kg nacelle stand-in (ctrl) | merged into #1 | same placement. #1 keeps x 0.70: moving the pivot aft lowers hover collective margin (ctrl lens: 0.76 g at x 0.55, 0.80 g at x 0.60), and x 0.80 fails the transport check |
| `wingtip-front`: wingtip pods at x 0.59 with 18x11 props, rear-only half-booms, front gear on the fuselage nose (mfg) | merged into #1 | the 18x11 is not forced at the tip: with 16x10 at x 0.70 the worst-corner balanced T/W stays 1.337 > 1.3, so F1 keeps 16x10. Its manufacturing points (no front boom halves, pre-wired outer-panel modules, joints 9 → 7) enter the #1 rubric. #1 also books gear stubs (E3) |
| Mid-span pods at y ≈ 0.80 m (aero Weissinger sweep; ctrl note on the `pylon` mount) | merged into #1 | the `pylon` mount's strut starts at hub height and cuts the tilt disc (−10 to −13 mm). A wing mount at mid-span is bracketed by #1 and its outer-wing sensitivity |
| Fuselage-mounted front tilt pair: nose cross-beam, `mount 'fuselage'`, y ±0.25 m (screened here to cover the mount type) | rejected | hover yaw authority fraction **0.58** (insufficient, < 1). The 10 m/s side-wind hover trim is infeasible. Transport **fails** (the fuselage piece with the rotors is 1170 × 906 mm). Disc-to-disc gap 94 mm, disc-to-fuselage clearance 31 mm. The apparent hover −3.5 % and cruise −1.6 % come from the deleted front boom halves with no cross-beam booked (Appendix A) |
| `swap-front-lift`: swap with stations 0.50 / −0.66 m (ctrl) | merged into #8 | 0.50 / −0.66 lowers balanced T/W (1.679), makes the 10 m/s side-wind hover trim infeasible and leaves 0.84 g collective, so the mfg lens's 0.42 / −0.62 stations were chosen |
| Front/rear swap with large tilting pusher props, 18x11 to 20x13 (aero) | rejected | hover collective authority drops to 0.54–0.64 g (< 0.8 g floor). Its best cruise (204.9 W with 18x13) is a prop-pitch effect, not a placement effect |
| `boom-aero` composite: wide + long arm + under-slung (aero); `ctrl-combo`: wide + low booms (ctrl); wingtip + under-slung (aero note) | rejected as composites | their atoms are #2, #3, #5 and #7 (and #1 + #5), each tested alone so effects can be attributed. A composite may be built afterwards under the post-hoc rule in §4.6 |
| `wide-booms` with a 1.10 m centre section, so the boom sits at the panel joint as in the reference (ctrl) | kept as a transport / structures sensitivity of #2 (`wide-booms-cs110`, trim + E11 only) | it puts the 1.10 m centre section in the trunk: 4 layers, 506 mm stack against the 515 mm limit (9 mm margin), versus 3 layers / 440 mm with the reference cuts. `wing.centerSpan` 1.10 is also above the schema maximum (1.0 m). Cost of #2's choice: the outer-panel root joint carries the boom loads (WB-5), which this sensitivity quantifies in E11 |
| `tip-quad`: all four rotors at the wingtips on tip booms (aero) | rejected (bounding case) | +0.39 kg (wing factor 1.40), hover +6 %, cruise +2.1 %, collective 0.78 g (< 0.8), cruise motor-out rudder ratio 0.76 (insufficient). Its only claimed benefit (tip swirl) is outside the model |
| `common-modules`: one 18x11 blade on all four rotors, symmetric stations 0.49 / −0.52 m (mfg) | rejected | its benefit (prop and spares commonality) comes from a propeller-selection change on both pairs: hover +6.9 %, endurance −3.6 min. The station change is forced by the prop, and its placement effect (a shorter front cantilever) is covered by #4. Recommended for a separate prop-commonality study |
| `coax-lift`: coaxial rear lift pairs (ctrl) | rejected (out of scope) | 6 motors breaks the 2+2 architecture. The lens's flown hover motor-out result (22/24 safe vs 2/16) is the strongest safety signal in the screening, but the simulator has no coaxial-interference model (κ_int ≈ 1.28), so it is passed to the team as a separate redundancy study |
| `yaw-vane-lift`: rear lift rotors on ±15° roll hinges (ctrl) | rejected | +2 actuators and +0.26 kg aft. About +9 % cruise power as booked (full tilt-pod drag). Empty-payload SM 5.6 %. For yaw it is dominated by #2, #6 and #1 at lower cost |
| Lift-rotor cant 5° / 8° (aero) | merged into #6 as trim-only sensitivities | the cant angle is chosen by the rule in §3.3 |
| Leading-edge / compact pods at x 0.36 (aero) | rejected | balancing the moment forces 18–20" front props (cruise up to +53 W or balanced T/W 1.40–1.53). It duplicates #4 with worse strike exposure |
| Thrust line through the CG (aero) | rejected | −0.2 W, below any detectable difference |
| Inboard-down rotation (aero) | rejected | a spin-direction choice, not a placement. +4.9 W swirl penalty (Weissinger estimate) |
| Narrow booms (y < 0.41 m) | rejected | discs overlap the fuselage, and yaw/roll arms shrink |

### 2.4 Simulator extensions needed (consolidated)

Each extension is listed with the parameter it adds and the variants that need it.

| Ext. | Where | Parameter / function added | Needed by |
|---|---|---|---|
| **E1** | `vehicle/builder.js` drag bodies | `structure.boomDragSegment` (m, default 0 = today's lumped body at the boom midpoint; 0.05 in this study). Splits each boom, pod beam and tail-boom drag body into segments so that only the parts in a rotor wash see it. Today's lumped midpoint lands the whole rear half-boom under the rear disc in #1 (download 4.3 % instead of 2.2 %). Default-off, so the existing presets and the updated campaign are unchanged. | all 11 designs (fairness); essential for #1, #5, #8, #9 |
| **E2** | builder geometry, mass, drag, clearance, transport; UI mesh | `rotors.<group>.podBeam = { diameter, dz }` for `wingtip` / `wing` mounts: a tube from pivot + 0.02 m to the local c/4, its axis `dz` below the pivot (0.03 m reproduces the reference boom-to-hub geometry). Mass by the boom rules, a drag body (E1), clearance and strike sweep, attached to its wing panel for transport | #1 (and its sensitivity) |
| **E3** | builder booms | `booms.xFront`: forces the boom's forward end (gear stubs when the front rotors leave the booms) | #1 |
| **E4** | builder `propClearance` + requirement SKY3-012 + campaign logging | tilt-range clearance sweep over [tilt.min, tilt.max] in 0.5° steps against booms, pod beams, shafts and surfaces. Reports:<br>• `strikeBackDeg` / `strikeFwdDeg`: first angle with clearance < 10 mm;<br>• `contactBackDeg` / `contactFwdDeg`: first angle with clearance ≤ 0;<br>• the owner part;<br>• `strikeFreeRange`: the largest whole-degree range inside the servo limits with clearance ≥ 10 mm. F7 clips each design's servo limits to this range.<br>Flown runs log the extreme *achieved* tilt angles while the rotor turns, so that **strike-exposure events** (tilt beyond `strikeBackDeg`) and **contacts** (beyond `contactBackDeg`) can be counted. In primary runs both must be 0 by construction; the log verifies the clip | all (F7 clip, metric); essential for #7 |
| **E5** | builder + `sim` servo model | `rotors.<group>.tilt.shared = true`: one servo object drives both hinges and stays allocated as one *collective* tilt column; servo count −1. Plus `crossShaft = { diameter, bearings, fairingChord, fairingThickness, fairingCdA }`.<br>• **Mass:** by the tube rules, + 4 bearings, 2 cranks and the field coupling, − one servo, + a servo up-size for the doubled hinge moment.<br>• **Drag body:** segmented by E1, running pivot to pivot, so the inner part of each front disc washes onto it in hover. x-CdA = `fairingCdA` (cruise); z-CdA = 1.2 × `fairingChord` × length (the fairing broadside to the hover wash; for a bare shaft, 1.1 × diameter × length).<br>• **E11:** checks the shaft's torsional wind-up: differential pod tilt under the LC6 hinge moment must be ≤ 0.5°.<br>• **Routing:** the shaft runs at the pivots (x 0.70), 0.15 m ahead of the fuselage nose, so it is crash-exposed; it is booked in rubric criterion 9 | #10 (today approximated by `tilt.allocate:false` + gear-CdA and tiltExtra mass stand-ins) |
| **E6** | `sim/faults.js` | **Already in the code** (audit F28): plant-only `servo-jam`, `servo-slow` (rateFrac) and `servo-float`, for surfaces and tilt servos (float only for surfaces). Only two small additions are needed: (a) optional `offset` (rad, default 0) on `servo-jam`, added to the onset position and clamped to travel, to emulate an off-trim jam; (b) with E5, a fault on the shared tilt servo freezes both hinges, which needs no fault code once both rotors map to one servo index | G14 for all; essential for #8, #10 |
| **E7** | new `src/vehicle/placements.js` + `getPreset` | placement registry: `PLACEMENTS[id] = { name, criterion, summary, apply(p) }`, `getPlacementPreset(id)`, preset ids `tilt-2p2@<id>` understood by `getPreset`, `campaign.js` DESIGNS, `uncertainty.js` pairing and `tradestudy.js`. R-CG / R-TAIL results are frozen into the registry as numbers (no solver at load time) | all (UI, campaign, uncertainty) |
| **E8** | `vehicle/schema.js` | The existing ranges already cover every delta: `rotors.*.z` −0.6…0.6, `tilt.min` to −45°, `tilt.pivotOffset` −0.2…0.25, `cant` 0…15°, `booms.y` 0.3…0.9. Missing entries for config tilt-2p2: (i) a `tail.type` select (H / conventional); (ii) `tail.span` (today only for osprey, tilt-tri and tilt-quad); (iii) a `tailBoom` on/off toggle; (iv) a `rotors.*.pusher` bool; (v) a `rotors.*.mount` select (boom / wing / wingtip, with `y` shown when not boom); (vi) a `rotors.*.tilt.allocate` bool. New entries: `podBeam`, `booms.xFront`, `tilt.shared`, `crossShaft`, `structure.boomDragSegment`. Optional: `cant` −15…15° so the opposite cant sense can be explored | all (UI editing) |
| **E9** | `ui/` | "Motor placement" sub-selector, URL hash, JSON round trip, gallery / compare (§6). Mesh: wingtip nacelles + pod beams, inverted under-slung motors, canted motors, rear pusher tilt pods, central tail boom + conventional tail on tilt-2p2, cross-shaft fairing | all |
| **E10** | `physics` rotor-wash on surfaces (sensitivity only) | Optional swirl term in the slipstream velocity seen by downstream surface strips: `aero.slipstreamSwirl` (default off). The definition is fixed now:<br>• v_θ(r) = N_b·Γ_b(r)/(2πr), signed by `spinRight`;<br>• Γ_b(r) ∝ (r/R − 0.2)(1 − r/R) on 0.2R…R, scaled so that ρ·U·N_b·∫Γ_b r dr equals the rotor's own torque (U = V + 2v_i);<br>• r is measured in the contracted wake, with the same fade as the axial wash.<br>The result is cross-checked against a Weissinger estimate (`src/analysis/liftingline.js`, as in the aero lens's `swirl.mjs`: tip inboard-up −2.6 % of cruise power, boom y 0.41 −0.5…−0.7 %). Both numbers are quoted together with the literature (Veldhuis 2005; Sinnige et al. 2019, *J. Aircraft* 56(1)) | sensitivity for **the reference and every tractor design** (all except #8), so the Δ is taken with swirl on in both designs |
| **E11** | new `src/analysis/structures.js` | preliminary structural sizing and checks (§5):<br>• load cases, beam / torsion models, margins and deflections;<br>• modes vs 1P/2P and the control bandwidth;<br>• the whirl-flutter screen, with the formula fixed in §5.3;<br>• tilt-hinge moments;<br>• spar and joint re-sizing → `structure.wingFactor` for **every** design (§5.4, F11), with tube walls stepped up where MoS < 0;<br>• harness length (fixed routing rule, §5.6) → harness mass delta (F9);<br>• BOM / part graph → rubric proxies | all |
| **E12** | `analysis/campaign.js`, `analysis/uncertainty.js`, `docs/PARAMETER_REGISTRY.md` | placement campaign design list (11 designs); G14 servo-fault group; strike-exposure and contact metrics; uncertainty scope `placement` (variant-specific installation inputs only, §4.5; common model-form inputs such as the E1 download coefficient stay shared); common random numbers across the 11 designs; the F7 clip applied from the E4 `strikeFreeRange` | all |

---

## 3. Variant definitions and fairness rules

### 3.1 Exact parameter deltas

Every variant is `apply(getPreset('tilt-2p2'))` followed by the frozen R-CG / R-TAIL results (§3.2) and the F7 strike-free clip of the tilt-servo limits. The clip is the reference and the seven variants with the boom-front pod geometry (incl. #1's pod beam) −20° → −15°, `short-pods` → −14°, and no change for `low-boom` (−28°…95°) and `swap-pusher` (−10°). The deltas use the preset's units (m, rad; angles written in degrees here). Each "R-CG result" was found by the rule on the copied tree. The rule is re-run once after the physics fixes land, and the result is then frozen in E7.

| id | Parameter deltas | R-CG / R-TAIL result (screening) |
|---|---|---|
| `wingtip-tilt` | `rotors.tilt.mount = 'wingtip'` (y = span/2 = 1.25), `x 0.70` (unchanged), `z −0.094` (same hub height above the tip chord as the reference above the boom), `spinRight +1` (unchanged: inboard-up in cruise, against the tip vortex), `podBeam {diameter 0.025, dz 0.03}` (E2), `booms.xFront 0.32` (E3: rear booms extended to carry the front gear legs), `structure.wingFactor 1.15` (pre-registered; replaced by the E11 spar-sizing value before flying, §5.4). Stand-ins until E2/E3 land: `structure.tiltExtra += 0.105·0.72 + 0.05`, `mass.gear += 2·0.105·0.22`. **Harness stand-in (review, F9):** `mass.extra += 0.088` at `mass.extraX 0.10` (+1.46 m of rotor harness × 0.06 kg/m), replaced by the E11 harness delta | battery.x −0.185 → −0.199 (−0.205 with the harness stand-in) |
| *`outer-wing-tilt`* (trim-only sensitivity of #1) | as #1 but `mount 'wing'`, `y 1.05`, `z −0.087`, `wingFactor 1.12` | battery.x → −0.200 |
| `wide-booms` | `booms.y 0.41 → 0.55`. The H-tail span follows (builder: 2·booms.y = 1.10 m) at unchanged area 0.105 m² (chord 95 mm). The reference wing panel cuts are kept (`centerSpan 0.80`, boom 150 mm outboard of the joint). Reason: a 1.10 m centre section leaves only 9 mm of trunk stack margin and is outside the schema range (§2.3) | battery.x → −0.189 |
| *`wide-booms-cs110`* (transport / structures sensitivity of #2) | as #2 plus `wing.centerSpan 0.80 → 1.10` (boom at the panel joint) | battery.x → −0.188 |
| `long-front-arm` | `rotors.tilt.x 0.70 → 0.80` | battery.x → −0.239 |
| `short-pods` | `rotors.tilt.x 0.70 → 0.59`; `rotors.tilt.prop = PROPS['18x11 folding']` | battery.x → −0.151, payload.x 0.06 → 0.085 (battery alone fails packaging) |
| *decomposition* (trim-only) | `short-pods-16x10` (x 0.59 only) and `prop-18x11-x070` (prop only) | as computed by R-CG |
| `underslung-lift` | `rotors.lift.z −0.06 → +0.10` (hub 80 mm below the boom axis); `rotors.lift.pusher = true` (prop below the inverted motor; in the builder this flag only places the motor nacelle on the other side of the prop, with no physics effect); `spinRight −1` unchanged (same rotation seen from above, so the yaw sense is kept; the inverted motors take the opposite-hand 20x6.5 blades) | battery.x unchanged |
| `canted-lift` | `rotors.lift.cant = 10°` (torque-aiding sense, the builder's convention) | unchanged |
| `low-boom` | `booms.z 0.02 → 0.07`; `rotors.tilt.tilt.min −20° → −28°`; `rotors.tilt.tilt.max 100° → 95°` (the 10 mm forward strike is at 95.5°, contact at 103.25°). Review revisions:<br>• `rotors.lift.z −0.06 → −0.01`, so the rear motors keep the reference's 80 mm post above their (lowered) boom instead of standing on 130 mm posts. Ground clearance becomes 260 mm.<br>• **Stand-ins (F9):** two wing-to-boom saddles, `mass.extra += 0.05` at `mass.extraX 0.0`; their faired frontal drag, `gear.CdA = [0.0031, 0.002, 0.001]` (+0.0006 m² incl. junctions); 50 mm taller tilt posts, `structure.tiltExtra += 0.015` per side | battery.x → −0.197 (with stand-ins) |
| `swap-pusher` | tilt group: `label 'Rear tilt rotors (pusher)'`, `pusher true`, `x −0.62`, `z 0.08`, `spinRight −1`, `tilt.pivotOffset −0.05`, `tilt.min −10°` (pusher strike limit; max 100°, cruise 90°, rate and tau unchanged). Lift group: `label 'Front lift rotors'`, `x 0.42`, `z −0.06`, `spinRight +1` (spin pattern by position unchanged). `tail = {type 'conventional', x −1.00, z −0.01, eta 0.90, finHeight 0.28, …}` on `tailBoom {diameter 0.025, z 0.01}` | battery.x −0.185 → +0.207, payload.x 0.06 → −0.025 (battery passes ahead of the bay); R-TAIL: tail.area 0.1108, span 0.842, finArea 0.0629 |
| `tailboom-bars` | `tail = {type 'conventional', x −1.00, z −0.01, eta 0.90, finHeight 0.28}` on `tailBoom {0.025, 0.01}`; the booms end at the rear rotors (builder behaviour for a conventional tail with a tail boom) | battery.x → −0.197; R-TAIL: area 0.1108, span 0.842, finArea 0.0629 |
| `collective-shaft` | E5: `rotors.tilt.tilt.shared = true`, `crossShaft {diameter 0.012, bearings 4, fairingCdA 0.0012}`; `rotors.lift.cant 15°`, `rotors.tilt.cant 6°`. Approximation today: `rotors.tilt.tilt.allocate = false`, `gear.CdA 0.0025 → 0.0037` (fairing stand-in). **Mass stand-in (review, F9):** `structure.tiltExtra += 0.052` per tilt unit, i.e. +0.104 kg net:<br>• shaft Ø12 × 10 × 0.86 m: 0.046 kg;<br>• 4 bearings: 0.024 kg;<br>• 2 cranks: 0.030 kg;<br>• fairing: 0.040 kg;<br>• field coupling: 0.015 kg;<br>• − one 0.081 kg servo;<br>• + 0.030 kg servo up-size.<br>The shaft's hover download is not in the approximation (bounded at +0.5 % (bare shaft) to +2.7 % (60 mm fairing broadside) of hover power); E5 books it | battery.x → −0.225 with the mass stand-in (re-run after E5) |

### 3.2 Fairness rules (fixed)

- **F1, same hardware.**
  - Every variant flies the same 1.5 kg payload, the 6S4P P45B pack and four MN501-S KV360 motors.
  - Props: 16x10 folding on the tilting pair, 20x6.5 lift on the fixed pair.
  - Exceptions:
    - `short-pods` uses 18x11 folding front props. This is *forced*: with 16x10 at x 0.59 the worst-corner moment-balanced T/W is 1.270, below the SKY3-008 limit of 1.3. The prop's own effect is not credited to the placement. Every performance verdict of #4 is shown next to the trim-only decomposition (`prop-18x11-x070` vs ref = prop effect; `short-pods` vs `prop-18x11-x070` = placement effect). This is the same reasoning that rejected `common-modules` (§2.3).
    - `swap-pusher`: the props move with their motors, and the tilting 16x10 become pusher-handed blades. No new prop types are introduced.
- **F2, R-CG.** The cruise-pose CG is restored to the reference station (30.0 % MAC) by moving the battery along x.
  - If packaging then fails, the payload bay moves the least distance, in 5 mm steps, and the battery may pass to the other side of it.
  - The avionics stay fixed.
  - If no bay position restores the CG within the fuselage packaging limits, the closest feasible CG is kept and the resulting static margin is reported. No selected variant needed this in screening.
  - Static margin and the hover CG offset from the thrust centroid are *outcomes*, not targets.
- **F3, R-TAIL.**
  - Twin-boom H-tails keep the reference tail (area, fin area, x and η). The span is 2·booms.y, as the builder sets it, so `wide-booms` raises the tail aspect ratio; this is stated as a confound for its SM.
  - A conventional tail on a tail boom (`swap-pusher`, `tailboom-bars`) keeps the arm (x −1.00) and uses η 0.90 for the fuselage wake (research note 02). Area and fin area are scaled so that η·VH and VV equal the reference (η·VH = 0.505, VV = 0.0372), and the aspect ratio is kept (span scaled by √area-ratio).
  - Elevator and rudder chord fractions and limits are unchanged.
- **F4, surfaces.** Ailerons, elevator and rudder are on every variant, unchanged apart from F3. In cruise the aircraft flies on them under the same surfaces-first allocation as the reference, which is the cruise-control rework landing before this study.
  - In `swap-pusher` and `tailboom-bars` the booms no longer reach the tail, so the twin fins become one central fin. The two rudders shared one servo and become one rudder on the same single servo, so the servo count is unchanged. The geometry forces this. Fin area is set by F3 (VV kept), and the rudder chord fraction and limit are unchanged.
  - The aileron span (0.44–0.92 of the semi-span) is unchanged in #1, so the wingtip pods sit outboard of the ailerons.
- **F5, no per-variant tuning.** Controller gains, allocation weights, limits, quad-chute thresholds and mission logic are identical. As with every preset, the controller's internal model is the variant's own built model, and nothing else changes.
  - The gains are bandwidths (`mcRateBW`, `mcAttBW`, …). The INDI inner loop multiplies the desired angular acceleration by the variant's own inertia (`controller.js`, `dM = I·(α_des − ω̇_f)`). Equal gains therefore mean equal nominal closed-loop bandwidths: #1's ×2.7 roll inertia shows up as actuator saturation, not as a detuned loop.
- **F6, transition parameters.** These are identical (tilt rate 90°/s, τ 0.05 s, cruise 90°, transition speed schedule), with three exceptions and two rules:
  - `low-boom` uses −28°…95°; changing the tilt range is the purpose of the variant.
  - `swap-pusher` uses −10° (strike limit) and a mirrored pivot offset.
  - `collective-shaft` has no independent hover tilt control; that is the purpose of the variant.
  - The F7 clip of the servo limits applies to every design.
  - The schedule is in absolute airspeeds (`vBlend` 11, `vTrans` 14.5 m/s). The controller-relevant builder stall speeds of all variants are within 2 % of the reference (12.23–12.49 m/s against 12.26 m/s). If a post-fix variant's builder V_s differs by more than 3 %, its `vBlend` and `vTrans` are scaled by V_s/V_s,ref. This is a frozen rule, not tuning, and is logged in Deviations.
- **F7, strike-free servo range (rewritten in review).**
  - **Geometry.** The reference and the 7 variants that keep its front boom/pod geometry reach the 10 mm clearance at −16° and touch the boom at −18.75°, inside their −20° servo limit. `short-pods` reaches them at −14.5° / −17.0°.
  - **Flight.** The controller *uses* this range: the reference saturates at −20° in every back transition (§1.3).
  - **Scoring options rejected.** Scoring a strike as a failure would fail almost every transition of 9 of the 11 designs (the reference, those 7 and `short-pods`). Ignoring it would credit those 9 with a manoeuvre the hardware cannot fly, biasing the comparison against #7. For #1 the clip is taken from the E4 sweep once E2 lands; screening assumes −15°, since the E2 pod beam reproduces the reference boom-to-hub geometry.
  - **Rule.** In the primary runs, **every design flies its strike-free servo range** (E4 `strikeFreeRange`: the largest whole-degree range with ≥ 10 mm clearance, inside the design's own servo limits). This gives −15° for the reference and those 7 variants, −14° for `short-pods`, and no change for `low-boom` (−28°…95°) and `swap-pusher` (−10°). It is a servo-limit setting, applied by one rule to all designs; no placement changes.
  - **Logging.** E4 logs strike-exposure events and contacts in every run. Both must be 0 in the primary runs.
  - **Link sensitivity.** `ref-asbuilt` (the unmodified reference, tilt.min −20°) flies G8, G9, G12-hover and the G6 reference plan. It links the study to the updated campaign and shows how much the as-built reference relied on the strike range.
  - **Screening.** With −15° the reference still completed calm, 6.5 m/s head-wind and 6.5 m/s tail-wind transition tests, with back-transition time and energy within 1 % of the as-built values (Appendix A).
- **F8, gear.** The footprint is unchanged (x 0.30 / −0.40 m, z 0.25 m). In #1 (and its sensitivity) the front legs sit on 0.22 m boom stubs, and their mass is booked.
- **F9, mass rules.** The builder's own rules apply: wing areal mass × wingFactor, boom tube 0.105 kg/m + clamps, tilt-unit masses. The wing factor of every design comes from the E11 spar and joint re-sizing, frozen before any flight (§5.4, F11).
  - **Items the builder does not model are booked by fixed stand-ins** (§3.1) until an extension books them:
    - #7: saddles and taller tilt posts (mass and drag);
    - #10: the shaft assembly mass;
    - #1: the extra harness.
  - **Negligible items (< 0.1 % of MTOW):** #6 / #10 cant wedges (2–4 × 5 g) and #5's inverted mounts (the same parts, flipped). These are not booked.
  - **Harness mass.** The builder's wiring + misc fraction scales with total mass only, not with harness length. The E11 harness-length difference to the reference (fixed routing rule, §5.6 criterion 5) is therefore booked at 0.06 kg per harness metre (DC pair 2 × 12 AWG + signal) as `mass.extra` at the harness centroid. This applies to every design; screening shows it matters only for #1 (+1.46 m → +0.088 kg).
- **F10, model fidelity is identical.**
  - E1 segmented drag is on for all 11 designs. The reference is also reported with lumped drag, to link the study to the updated campaign.
  - No design gets swirl, rotor–rotor interaction or wake-ingestion physics in the primary runs. These enter only as sensitivities (E10, §4.5).
  - **Swirl sensitivity.** E10 is switched on for the reference *and* every tractor design together, never for one design alone. A swirl credit given to #1 without the reference's own swirl term (−0.5…−0.7 % at y 0.41, Weissinger) would bias the Δ by that amount.
  - **Known model omissions and their direction.** The report carries these as limitations.
    - (a) Stopped-rotor blade drag uses the free stream, not the slipstream it sits in. In the reference and every tractor design with the rear rotor in line (y 0.41) this understates cruise drag by about 0.4 % (wake factor about 0.55 at 6.4 R). #1 and #8 are therefore slightly disadvantaged.
    - (b) Rotor–rotor wake interaction in transition is not modelled. The rear rotors ingest the front wakes in the reference and most variants, but not in #1, where the front pair is at the tips. Qualitatively this favours #1 and #2 in transition.
    - (c) Pusher wake ingestion in #8 (wing wake, boom, stopped front lift rotor and nacelle directly upstream at the same y) is carried as the 0–6 % efficiency-loss input.
    - (d) The rigid-body model has no aeroelastic tip twist or pod-mount flexibility (#1, #7, #10). These appear only in the E11 static checks and the whirl screen.
- **F11, uniform structural sizing (review).** The same E11 sizing rule is applied to every design, not only to #1:
  - spar caps and panel joints sized for FoS 1.5 under the governing load case;
  - tube walls stepped up in 0.5 mm steps where MoS < 0.
  
  The mass deltas against the reference sized by the same rule are booked before flight: `structure.wingFactor` for the wing; `mass.extra` at the member centroid for tubes. This matters for #2 in particular: its booms sit 150 mm outboard of the panel joint, so the outer-panel root and the joint carry the rotor loads.

### 3.3 Choosing the cant angle for `canted-lift`

**Rule (fixed before screening was compared):** take the smallest cant in {5°, 8°, 10°, 12°} that meets all three conditions:

- (a) hover yaw authority fraction ≥ 1.25;
- (b) rate-limited yaw acceleration at least 30 % above the reference;
- (c) the 10 m/s side-wind hover trim is feasible with both the lumped and the segmented drag model.

Screening result:

| Cant | Yaw fraction | Rate-limited yaw accel. | Side-wind trim, lumped / segmented |
|---|---:|---:|---|
| 5° | 1.15 | 2.72 rad/s² | feasible / feasible |
| 8° | 1.24 | 2.99 rad/s² | feasible / **infeasible** |
| 10° | 1.29 | 3.17 rad/s² (+41 %) | feasible / feasible |
| 12° | 1.34 | 3.34 rad/s² | feasible / feasible |

**10° is selected.** 5° fails (a) and (b). 8° fails (a) with 1.24 < 1.25, so its segmented side-wind result does not decide the choice. That result is non-monotone in cant (5°, 10° and 12° are feasible) and is probably a trim-convergence artefact; it is re-checked on the post-fix tree. The rule is re-applied once on the post-fix tree (§7.2 step 3) and the result frozen; a change of angle goes in Deviations. The 5°, 8° and 12° values are reported as trim-only sensitivities.

### 3.4 Pre-registered hypotheses

Format: metric, direction and expected size, with the screening value in brackets. "Verdict expected" uses the decision rules in §4.4. The hypotheses are judged on the flown campaign and the paired uncertainty run. The quick-trim numbers below only motivate them.

**#1 `wingtip-tilt`**
- WT-1: Cruise power at 17 m/s in the base model is **worse by about 2.6 %** with the harness stand-in (223.5 vs 217.9 W; +2.0 % without it). Reference-mission energy is +3.1 % (+2.4 % without the harness), which sits on the small/worse boundary, so the expected verdict is "small worse or worse". **The aero claim (review wording):** with E10 on in *both* #1 and the reference, the cruise-power Δ to the reference shrinks by ≥ 1.5 pt, to about a tie. The Weissinger estimate is −2.6 % for the tip against −0.5…−0.7 % for the reference boom position, so about 2 pt. This is conditional on the swirl model and is never a primary verdict. A swirl credit measured against #1's own base-model value alone would not count.
- WT-2: Hover power is **worse by > 3 %** (+7.4 % with the harness stand-in, +5.7 % without; +0.41 kg of mass, nacelle beams and harness).
- WT-3: Hover yaw authority is ×2.5 (1.16 → 2.96) and rate-limited yaw accel +40 %. The G9 hover-hold limiting wind is **≥ the reference** (better or tie).
- WT-4: Roll inertia is ×2.7 (0.87 → 2.37 kg·m²). The G8 wind envelope is a **tie or worse**; no improvement is predicted.
- WT-5: G12 cruise front-motor-out survival is **≤ the reference**. Full rudder gives only 0.79 of the one-motor-out yaw demand, versus 2.49 for the reference. A trim-only sensitivity `wingtip-tilt-fin` (fin area scaled until the ratio reaches 1.0, cruise power and SM reported) shows what fixing this costs. F3 keeps the reference fin in the primary design.
- WT-6: Hover collective authority is 0.79 g (0.77 g with the harness stand-in), below the 0.8 g floor, so the design is **flagged "limited"**.
- WT-7: Structures. The wing-root hover bending moment is about ×2 (lens estimate 21 → 43 N·m), with tip twist of about 1.8° at hover maximum thrust. The whirl-flutter estimate by the fixed §5.3 formula (lens value about 42 m/s, structure only) is below the 1.5·V_D screen, so the design is **flagged**.
- WT-8: The manufacturability score is **worse** than the reference by ≥ 5 points: about 1.5 m more power wiring, nacelles on the transport-critical wing panels, and a 4-layer, 426 mm stack. The mfg lens's points (no front boom halves, joints 9 → 7) count on the other side.

**#2 `wide-booms`**
- WB-1: Hover yaw authority **+34 %** (1.16 → 1.56) and roll +11 %.
- WB-2: Static margin **+3.4 pt** (15.3 → 18.7 %). This is attributed to the higher-aspect-ratio tail (F3 confound).
- WB-3: Energy, hover and cruise are a **tie** (\|Δ\| < 1 %).
- WB-4: G9 hold ≥ the reference. G12 cruise motor-out is a tie, with the rudder ratio falling from 2.49 to 1.87 but staying above 1.
- WB-5: The wing root-joint moment rises because the boom sits 150 mm outboard of the joint. The transport stack becomes 3 layers, 440 mm (H-tail 1.10 m); this still passes.

**#3 `long-front-arm`**
- LA-1: Moment-balanced T/W **+7.8 %** (1.754 → 1.890). The worst corner improves by **+0.11** (1.389 → 1.497), which clears the SKY3-008 warning margin further.
- LA-2: Energy is a **tie**.
- LA-3: Hover pitch authority **−7 %** (Iyy +15 %).
- LA-4: The G7 hot/high moment-balanced T/W margin improves. G12 hover motor-out is two-sided.
- LA-5: Front cantilever bending at the clamp **+16 %**; first bending frequency **−20 %** (lens: about 18.9 → 15 Hz).

**#4 `short-pods`**
- SP-1: Hover power **better by > 3 %** (−5.0 %). Per the decomposition this is **attributed to the 18x11 prop**: the prop alone gives −5.2 % and the x-shift alone +1.0 %. The placement is credited only with the x-shift part ("tie or small worse"); the scorecard shows both lines.
- SP-2: Cruise power +1.4 % (**small worse**) and reference-mission energy +0.7 % (**tie**).
- SP-3: T/W **+7 %** (2.04), balanced worst corner +0.17 (1.55). Cell current is 45 A (SKY3-009a warn).
- SP-4: The 10 m/s side-wind hover trim is infeasible in screening, so G9 side-wind hold is **flagged** (two-sided).
- SP-5: The 10 mm strike angle moves from −16° to −14.5° (contact −17.0°). Under F7 the design flies −14°, 1° less back-tilt than the clipped reference. Back-transition time and altitude loss are expected to be a **tie**.
- SP-6: Front cantilever −18 % (0.512 m). First bending frequency **+33 %** (lens 18.9 → 25.2 Hz) and bending reserve factor 2.7 → 3.5. Both orderings are expected to survive the §4.4 structures sensitivity ("better").
- SP-7 (selection claim, M): the rubric is **tie or better**. There is less boom tube and wiring and a stiffer front cantilever, but the larger 18x11 folding prop and the moved payload bay count against it. The M claim is confirmed if SP-6 is "better" and SP-7 is not "worse". If either fails, the claim is refuted.

**#5 `underslung-lift`**
- UL-1: Hover download 2.19 → 1.43 % of thrust; hover power **−1.0 %**, seen only with E1. This sits exactly on the 1 % tie floor (§4.4), so the expected verdict is "**tie or small better**". The P claim is confirmed only on "small better". Download depends on the E1 coefficient, which is shared (§4.5), so the paired interval is narrow.
- UL-2: Mission energy is a **tie**.
- UL-3: Ground clearance 310 → 150 mm, still above 50 mm. The crash / rough-field prop-strike rubric item is **worse**.

**#6 `canted-lift` (10°)**
- CL-1: Hover yaw authority **+11 %** (1.16 → 1.29) and rate-limited yaw accel **+41 %** (2.25 → 3.17 rad/s²).
- CL-2: Hover power **+1.1 %** ("small worse" if the interval excludes zero); mission energy +0.1 % (tie).
- CL-3: G12 hover motor-out survival is **≥ the reference**. The control lens's screening flights gave 4/16 vs 2/16, which is indicative only.
- CL-4: Two mirrored wedge parts; ground clearance 266 mm.

**#7 `low-boom`**
- LB-1 (geometry): a **strike-free range of −28°…95°** (10 mm clearance at −30° and 95.5°; contact at −32.75° and 103.25°). That is **13° more strike-free back-tilt** than the clipped reference (−15°) and 18.75° of geometric margin beyond its own servo limit, against 3.75° for the as-built reference. Strike and contact counts are 0 for every primary design by construction (F7), so the flown counts carry no hypothesis.
- LB-2: Energy is **small worse**: hover, cruise and mission energy each about +1.7 % with the saddle and tilt-post stand-ins (+0.4 % hover without them).
- LB-3: Cruise-pose prop-to-boom clearance is 18 mm (above the 15 mm minimum, tight).
- LB-4: The tilt posts are 50 mm taller. This raises hinge bending and lowers the pod-mount frequency, so the design is **flagged for the whirl screen** (§5.3, post stiffness in series) and for 1P proximity. The rear motors keep the reference's 80 mm posts. Transport is 3 layers, 330 mm. Ground clearance is 260 mm (reference 310 mm).
- LB-5 (the P claim): back-transition time and altitude loss are **tie or small better** against the clipped reference. Screening gave 6.7 s against 7.3 s calm, which is a tie under the 25 % continuous rule. The G8 envelope is expected to be a **tie**. The P claim is confirmed only if LB-5 or the G8 envelope calls a difference.
- LB-6 (the M claim): rubric criterion 9 is **better** (+0.8: strike-free back-tilt term +1.3, 50 mm less ground clearance −0.5). The rubric total is a **tie**, because the saddles, extra transport layer and taller posts count against it. The M claim rests on LB-1 together with criterion 9.

**#8 `swap-pusher`**
- SW-1: Cruise power **−1.4 %**, mission energy **−1.5 %**, endurance +2 %. The expected verdict is "small better". In the model the saving is the removal of the tractor slipstream from the booms, hubs and wing, plus a lift-share shift to the tail (Appendix A decomposition). The pusher wash on the tail is only 0.013 N. It is not a pusher propulsive-efficiency effect. The pusher-wake efficiency loss (0–6 %, §4.5; a 1.4 % loss is enough to erase the saving) and the unmodelled stopped-front-rotor drag in the free stream make "tie" equally likely. The claim is confirmed only if the uncertainty interval, *including* the wake-loss input, excludes zero.
- SW-2: Hover power **−2.1 %** (download 1.17 %).
- SW-3: Hover yaw authority **+23 %** (1.43), pitch +20 %.
- SW-4: Static margin **+3.7 pt** (19.0 %).
- SW-5: The G8 wind envelope and back-transition altitude loss are **two-sided**; no direction is predicted. The tilt pair aft changes the conversion pitching moment.
- SW-6: Ground clearance 170 mm. The front lift stub's first mode (lens about 57 Hz) is within 15 % of the hover 1P (about 67 Hz), so it is **flagged** for resonance. The tilt mechanisms sit behind the wing (less crash exposure). Transport 11 pieces, 344 mm stack.
- SW-7 (the M claim): the rubric is **better by ≥ 5 points**, from short stiff front stubs, tilt mechanisms behind the wing and one tail module. Against it count +1 transport piece and, on criterion 9, the −10° strike-free limit (−0.5) and the 170 mm ground clearance (−1.4).

**#9 `tailboom-bars`**
- TB-1: Energy is a **tie** (hover −0.5 %, download 2.19 → 1.60 %).
- TB-2: Static margin is a **tie** (15.4 %).
- TB-3: The manufacturability score is **better** by ≥5 points: one tail module, identical straight rotor bars, and a tail that can be swapped without touching the rotor booms.
- TB-4: The rear rotor stub's first mode (lens about 68 Hz) falls in the 1P band, so it is **flagged** for resonance.
- TB-5: Hover yaw authority +10 % (1.28).

**#10 `collective-shaft`**
- CS-1: Tilt actuators **2 → 1** and tilt calibrations 2 → 1.
- CS-2: With the review's mass stand-in: hover power **+5.0 %**, cruise +2.9 %, mission energy **+3.2 %** ("worse"), from the cants, the shaft fairing and +0.10 kg. E5 adds the shaft's hover download (+0.5…+2.7 % hover), so the expected verdict on hover is "worse" (> 3 %).
- CS-3: Hover roll authority **−21 %** (4.42 → 3.49), yaw −4 %.
- CS-4: Under G14 tilt-servo jams, transition-phase survival **per jam** is **≥ the reference**, because the failure is symmetric. The single shared servo is a common-mode loss of all tilt, so the comparison is also reported **rate-weighted**: expected tilt-loss events ∝ N_tilt_servos × (1 − survival), with N = 1 for #10 and 2 for the others, and the same per-servo jam rate. Its shaft, coupling and four bearings are added as series failure modes, listed but not rated.
- CS-6 (selection claim, M): the rubric is **better by ≥ 5 points** than the reference. It is credited with −1 actuator and −1 calibration. It is charged with the parts and steps the shaft adds (4 bearings, 2 cranks, a field coupling with a rigging step, a fairing, 4 cant wedges) and criterion 9's crash-exposed shaft. Screening of the rubric terms suggests a tie is likely. A tie or worse refutes #10's reason for selection, and the report says so plainly.
- CS-5: G9 hold is a **tie or worse**.

---

## 4. Evaluation plan

### 4.1 Designs and seeds

There are 11 designs: `ref` plus the 10 variants, as `tilt-2p2@<id>` (E7). All flown groups use **common random numbers**: the campaign seeds [0, 5, 9]. The same seed gives the same turbulence, gust and navigation-error realisations for every design, because these have their own seeded streams. Sensor noise draws from a shared stream, and the number of draws depends on the flight state, so its realisations are only approximately common. Pairing therefore removes most, but not all, seed noise. All designs are flown on the same tree, after the physics-audit fixes and the cruise-control rework have landed and the updated design-comparison campaign has finished.

### 4.2 Scenario groups (reusing `src/analysis/campaign.js`)

| Group | Content | Runs per design (approx.) | Kept / changed |
|---|---|---:|---|
| P0 | Design-point trim and quick metrics: `evaluatePreset` full, E4 sweep, E11 structures, rubric proxies, plus the trim-only sensitivities and decompositions. Also these analytic checks, all through existing `analysis/authority.js` and `trim.js` calls:<br>• `designAuthority`: hover at nominal, −10 °C and +15 % mass; the transition corridor including the P2 end (front rotors saturated); FW 0.9–1.2 V_c;<br>• static one-motor-out hover trim for every rotor (trimmable or not, remaining fractions and collective);<br>• cruise full-rudder / one-motor-out yaw ratio;<br>• CG range: SM with empty payload and with the payload ±8 cm (SKY3-007/017);<br>• power at 6 / 8 / 10 m/s;<br>• aileron roll power at 12 / 14 m/s;<br>• rate-limited yaw acceleration | analytic | new |
| G1 | Payload | 9 flown + analytic | analytic points in full; flown runs: reference mission at 1.0 / 1.5 / 2.0 kg × 3 seeds |
| G2 | Empty-mass growth | 17 | kept (matters for #1, whose structural mass is the most uncertain) |
| G5 | Cruise-speed sweep (Wh/km, best-range and best-endurance speeds) | 13 | kept |
| G6 | Mission plans: reference, delivery, survey, hover-heavy, max range, at 15 °C and −10 °C, with composed-vs-flown verification | 10 | kept |
| G7 | Hot / cold / high: T/W, moment-balanced T/W, endurance, pack temperature | 40 | kept |
| G8 | Wind envelope, transition mission, every direction | 81 | kept |
| G9 | Hover position hold, mean wind + discrete gust | 104 | kept |
| G10 | Turbulence intensity | 24 | kept |
| G11 | Model mismatch and sensor quality | 49 | kept |
| G12 | Single motor failure (fail and half-blade degrade) in hover, transition and cruise | 96 | kept |
| G14 | **Servo faults (new group; the existing `servo-jam` / `servo-slow` / `servo-float` faults plus the E6 `offset`):**<br>• surfaces: aileron-L, elevator and rudder × {jam with offset +5° (E6), `servo-slow` rateFrac 0.25, `servo-float`}, injected 10 s into cruise, then the mission continues: 27 runs;<br>• tilt servo-R (for #10 the shared servo, so both pods): `servo-jam` at {hover after 2 s, front after 0.5 s (≈ 45° at 90°/s), cruise after 10 s, back after 0.5 s} × 3 seeds: 12 runs;<br>• `servo-slow` rateFrac 0.25 (22.5°/s) at the start of the forward and back transitions × 3 seeds: 6 runs.<br>`servo-float` is not used on tilt servos, because the fault model rejects it there | 45 | new |
| G3, G4, G13 | Pack size, airframe scaling, battery temperature | — | **dropped**: pack and airframe are identical across variants by F1, and the scaled-airframe group is meaningless for a placement change |
| Sensitivities | `ref-asbuilt`, the unclipped reference (G8 + G9 + G12-hover + G6 reference plan; §3.2 F7); E10 swirl on for the **reference and every tractor design** plus the outer-wing case (trim + G5 at 3 speeds; G6 reference plan for ref and #1); pusher-wake loss for #8 (trim + G5 + G6 reference); `wingtip-tilt-fin` (trim only, WT-5); `wide-booms-cs110` (P0 trim + E11 + transport only, no flights) | ≈ 290 runs total | new |

**Strike exposure** comes from every flown run (E4 logging) at no extra cost. It counts the runs, and the time, with any tilt servo past the design's 10 mm strike angle, and separately past its contact angle. In the primary runs both counts must be **0**, because F7 clips each design to its strike-free range. A non-zero count is a clip bug: the affected runs are re-flown after the fix and the event is logged in Deviations. For `ref-asbuilt` the counts are reported as results.

### 4.3 Metrics

**Primary metrics** (pre-registered; these carry the performance verdicts):

1. Reference-mission energy, G6 at 15 °C.
2. Endurance at 15 °C (SKY3-001).
3. Cruise Wh/km at the design speed, G5.
4. Hover power, steady.
5. G8 wind-envelope limit.
6. G9 hover-hold limiting wind (2 m, SKY3-009b).
7. G12 safe rate, separately for hover and for cruise.
8. G14 safe rate.

**Secondary metrics:**

- the G6 mission feasibility table
- G7 margins
- G10 success rate and altitude keeping
- G11 robustness counts
- touchdown speed (SKY3-020)
- back-transition altitude loss
- strike-exposure and contact counts (0 by construction in primary runs; reported for `ref-asbuilt`)
- servo hinge moments (sim `servoLoads`)
- requirement statuses (SKY3-001…020)
- the P0 analytic checks: static motor-out trimmability, P2-end pitch fraction, cruise rudder / motor-out ratio, CG range, transition power, aileron roll power

**Reading G12.** Rotor faults are plant-only: the controller is not told, and there is no fault detection or re-allocation. G12 therefore measures inherent tolerance. The control lens's screening flights were loss-dominated for every 4-rotor design (0–4 of 16 safe in hover), with overlapping intervals. G12 verdicts are read together with the static motor-out trimmability from P0, which shows what fault-tolerant control could recover. No placement is called better on flown motor-out unless the Wilson rule calls it.

**Reading G14.** The tilt-servo jam cases inject one fault per run, so they compare survival *per jam*. #10 has one tilt servo and the others have two, so the scorecard also gives the rate-weighted tilt-loss exposure, N_tilt_servos × (1 − survival). Both rows use the same per-servo fault rate and the Wilson intervals of the survival. A "better" on G14 for #10 needs both rows to agree.

### 4.4 Decision rules (each variant against `ref`, paired)

These rules extend `RULES` in `campaign.js`.

- **Energy, power, endurance, range.** Definitions:
  - **Δ** is the flown common-random-number mean difference (variant − ref over the paired seeds), in % of the reference. For a metric with no flown value (hover power, T/W), Δ is the trim value.
  - The **interval** is the 90 % interval of the paired difference from the placement uncertainty study (§4.5).

  Tiers:
  - **"Tie"** when \|Δ\| < 1 % (a practical floor: the trim-level model cannot resolve smaller placement effects, and a narrow paired interval must not turn a 0.3 % difference into a verdict) *or* the interval includes zero.
  - **"Small"** (direction stated) when 1 % ≤ \|Δ\| ≤ 3 % and the interval excludes zero.
  - **"Better" / "worse"** when \|Δ\| > 3 % (`RULES.energyTieFrac`) and the interval excludes zero.
  - **"Inconclusive"** when the flown Δ and the uncertainty study's nominal Δ disagree in sign, or differ by more than 1 percentage point. The two numbers are then reported side by side.

  For scale, the paired cross-architecture intervals of the uncertainty study were about ±25 Wh on mission energy. Placement pairs share far more inputs, so the intervals are expected to be much narrower; that is why the 1 % floor is needed.
- **Pass rates** (G8 cells, G10, G11, G12, G14): a difference is called only when the 95 % Wilson intervals (`RULES.wilsonZ` 1.96) of the pooled group counts are disjoint.
- **Continuous** quantities (hold error, altitude loss, touchdown speed): a difference needs > 25 % *and* disjoint seed spreads (`RULES.continuousTieFrac`).
- **Envelopes** (G8; G9 against the 2 m limit): success means ≥ 2/3 of seeds in *every* direction at every wind up to the limit (`RULES.envelopePass`). A difference is called by the campaign's own `decideEnvelope`: ≥ 2 grid steps, or 1 step with disjoint 95 % Wilson intervals of the pooled pass counts at the first wind the lower design fails. A single grid step without that is a tie. The earlier wording ("one wind step or more") was looser than the campaign rule and was replaced in review.
- **Requirements:** any SKY3 status that moves to `fail` is flagged **"disqualifying unless fixed"** and carried into the scorecard. Fixing it is outside this study.
- **Hypotheses:** each H-item in §3.4 is marked **confirmed**, **refuted** or **inconclusive** against its stated metric, direction and size. A "size" is met when the measured value falls on the stated side and the stated decision rule calls it.
- **Structures** (§5): a "better/worse" claim needs the ordering of the governing margin of safety (or frequency, or whirl speed) to hold under every one-at-a-time perturbation: ±20 % on each material class's properties, ±50 % on the servo / hinge stiffness and ±50 % on the D-box GJ. A flag (resonance, whirl, control coupling) is reported when the nominal value triggers it, and marked "robust" only if it triggers at both ends.
- **Manufacturability** (§5.6): a difference needs ≥ 5 rubric points out of 100 *and* must survive the one-at-a-time ±50 % weight perturbation.
- **No aggregate winner.** The report gives a scorecard per variant: the count of better / small / tie / worse across the primary metrics, the flags, the structural margins and the rubric score, with the trade-offs in words. The team decides.

### 4.5 Uncertainty (paired Latin hypercube, `src/analysis/uncertainty.js`)

The run uses 512 draws and seed 26. Inputs are handled in three ways:

- **Shared and component inputs** (atmosphere, battery, motor, prop and controller-model inputs) take the same draw value for all 11 designs, because the hardware is identical.
- **Design-scope inputs** of the tilt-2p2 also take one value per draw for all 11 designs, because they are the same airframe.
- **New scope `placement`** (E12): variant-specific installation inputs drawn *independently* per variant, with ranges to be justified in `docs/PARAMETER_REGISTRY.md`. Initial ranges are fixed here:
  - nacelle / pod-beam drag factor: 0.5–2.0 (#1)
  - structural-mass factor of new or changed structure: 0.8–1.3 (wing of #1, pod beams, tail boom of #8 and #9, cross-shaft assembly of #10, saddles and taller posts of #7)
  - stand-in drag factor: 0.5–2.0 (#7 saddle `gear.CdA` increment; #10 shaft fairing x- and z-CdA)
  - harness-mass factor on the F9 harness delta: 0.7–1.3 (all designs with a non-zero delta)
  - pusher-wake cruise propeller-efficiency loss: 0–6 % (#8)
  - cant installation error: ±1° (#6, #10)

  **Shared, not placement scope (review).** The E1 boom download coefficient (±30 %) is a model-form input: the same physics acts on every boom, bar and pod beam. It is drawn **once per draw for all 11 designs**. Drawing it independently per variant, as first written, would have widened every download-driven interval (#5, #8, #9, #1) with noise that does not exist between the designs, and #5's −1 % could never have been resolved. The E1 coefficient's effect on each Δ is still reported, as the correlation of Δ with the shared draw.

  **Swirl** is not in the primary uncertainty run. It is a separate model-form sensitivity (E10 off / on), applied to the reference and every tractor design together (F10).

The output is the 90 % interval of each variant − ref difference for every primary energy / power / endurance metric, for T/W, balanced T/W, stall speed and MTOW. Infeasible draws are counted, never dropped.

### 4.6 Composite rule (post-hoc, exploratory)

A composite variant may be built *after* the study only under two conditions:

- at least two geometrically compatible atoms each show "better" or "small better" on a primary metric;
- neither atom shows "worse" on any primary metric.

The composite is flown on fresh seeds [1, 6, 11] and labelled **exploratory, not pre-registered**.

### 4.7 CPU budget

| Item | Estimate |
|---|---|
| Flown runs per design | ≈ 494 (G1 subset 9, G2 17, G5 13, G6 10, G7 40, G8 81, G9 104, G10 24, G11 49, G12 96, G14 45, + G6 verification). The campaign estimator's tilt-2p2 figure is 532 runs in 1:10:18 single-core (about 7.9 s per run). It assumes 16× real time. |
| Measured rate (review) | The estimator is optimistic. The previous campaign's own `results.jsonl` gives about 11–17× real time, and a tilt-2p2 total of about 4960 s for 532 runs (1.18× the estimator). On the current tree, with the physics fixes partly landed, a transition test (105 s simulated) took 11.4 s and a hover-gust run (96 s) took 10.8 s: **about 9× real time**. At that rate a run averages about 12.4 s. |
| Per design | ≈ 494 × 12.4 s ≈ **1.7 core-h**; 2.2 core-h with a 30 % margin (heavier variants converge more slowly) |
| 11 designs | ≈ 24 core-h with the margin |
| Paired uncertainty (512 draws × 11 designs; about 0.73 core-s per draw-design, measured in the `uncertainty-study.js` run: 2.2 s per draw for 3 designs) | ≈ 1.3 core-h with margin |
| Sensitivities (≈ 290 runs: ref-asbuilt, symmetric swirl, pusher wake; plus cant, fin and decomposition trims) | ≈ 1.2 core-h |
| Structures, rubric, trims | < 0.1 core-h |
| **Total** | **≈ 27 core-h** (about **2.45 core-h per variant** including the reference's share), about 9 h wall on 3 workers. This is inside the 2–3 core-h per variant budget, but with little headroom. The first draft's 17.5 core-h assumed the estimator's 16× real time. |

**Calibration step (before the campaign).** On the post-fix tree, fly the reference's G8 group first (81 runs) and measure core-s per simulated second. Scale the budget from that measurement. If the projected total exceeds 3 core-h per variant (33 core-h), apply the cuts below in order, before any variant is flown, and record them in Deviations. The cuts are then applied to every design alike.

**If the measured rate exceeds the budget**, cuts are made in this order, stopping as soon as the run fits:

1. G11 is reduced to the model-mismatch items (sensor-quality items dropped).
2. G7 is reduced to the hot-high and cold corners.
3. G9 headings go from 8 to 4 (0/90/180/270°).
4. G2 becomes analytic only.
5. The G14 slow-servo cases are dropped.

**Never dropped:** the common-random-number seeds, the reference, G5, G6, G8, G12, the G14 jam cases and the paired uncertainty run.

---

## 5. Structural and manufacturability method (preliminary, audit F27)

This is a preliminary sizing and screening method, done in `src/analysis/structures.js` (E11). It does not substantiate structural safety; audit F27 requires measured geometry and materials, load-case approval, testing and qualified review. Every output is labelled **PRELIMINARY (F27)**.

### 5.1 Load cases (limit loads; ultimate = 1.5 × limit)

| LC | Case | Definition |
|---|---|---|
| LC1 | Hover, maximum thrust | Every rotor at its maximum static thrust (15 °C, full SOC, from the sim's propulsion model) with reaction torque. Also the moment-balanced maximum (the allocator's balanced maximum). Gives boom / pod / bar bending at the clamp, wing-joint moment, and wing / boom torsion |
| LC2 | Symmetric manoeuvre / gust | n = max(2.5, n_gust). n_gust is from the Pratt formula: U_de 7.5 m/s at V_C 17 m/s and 5 m/s at V_D = 1.25 · V_max,level (from G5). Each variant uses its own W/S and lift slope. Wing lift comes from the sim's strip loads at trim, scaled to n, with inertia relief from wing-mounted masses (pods in #1) |
| LC3 | Touchdown 1.5 m/s (SKY3-020 limit) | Impact factor n_L = 1 + v²/(2·g·s_eff) with s_eff = 0.029 m (gear + skid compliance), giving **n_L = 4.95**. It acts as an inertial load on every cantilevered mass (motor + prop + ESC + tilt unit, tail), with rotors at idle (no thrust relief). Also a one-leg-first case: 1.25 × n_L on one side with 5° of roll |
| LC4 | Motor-out | Hover: one motor at zero, the others at the allocator's worst-case trimmed values (authority analysis). Cruise: one tilt rotor out with full rudder. Gives boom and wing torsion and the pod-mount moment |
| LC5 | Transport / handling | 3 g vertical on each transport piece, supported at its handling points. 100 N vertical + 50 N lateral at each motor mount (hand loads) |
| LC6 | Tilt hinge | The 99.9th-percentile servo hinge moment over all flown runs (sim `servoLoads`), compared with the analytic sum of thrust offset × pivot offset, gyroscopic I_p·Ω·q (90°/s tilt rate + 2 rad/s body rate) and the pod's aerodynamic moment in cruise. Checked against the servo rated torque with FoS 1.5 (SKY3-003) |

### 5.2 Structural models

- **Booms, bars, stubs, pod beams and the tail boom:** Euler–Bernoulli cantilevers clamped at the spar or fuselage clamp, with the tip mass (rotor assembly) and the distributed tube mass. Thin-wall torsion: J = π(D⁴ − d⁴)/32.
- **Wing spar:** a cantilever from the centreline with spanwise lift (strip loads), point masses and the rotor loads (#1, #2). Moments are checked at the panel joints (the transport cuts). Wing torsion uses a D-box with the Bredt–Batho formula (0.5 mm skin; enclosed area from the airfoil).
- **Tilt hinges and posts:** pin bending, bearing stress and post bending. In #7 the hub sits 130 mm above the boom axis, against 80 mm in the reference (posts 50 mm taller).
- **Spar, joint and tube re-sizing (all designs, F11):** the spar caps and panel joints are sized so that the governing load case meets FoS 1.5 at the reference allowables. The same rule is applied to the reference, so the reference keeps wingFactor 1.00 by definition. A variant's factor is 1 + Δm_spar / m_wing,ref. Tube walls are stepped up in 0.5 mm steps where MoS < 0, and their mass is booked (F11).

**Materials (fixed; ±20 % property sensitivity):**

| Material | Properties |
|---|---|
| Pultruded CFRP tube | E 80 GPa, G 4 GPa, σ_allow 250 MPa (ultimate, compression-governed), τ_allow 30 MPa, ρ 1550 kg/m³. Reference booms Ø25 × 23 mm (EI ≈ 435 N·m²) |
| Roll-wrapped CFRP tube (torsion-critical option) | E 55 GPa, G 15 GPa, σ 300 MPa, τ 90 MPa |
| UD carbon spar caps | E 110 GPa, σ_c 600 MPa; ±45° glass shear web, τ 60 MPa |
| Al 6061-T6 fittings | E 69 GPa, σ_y 240 MPa, σ_u 290 MPa. Printed parts are not allowed on primary load paths |

**Factors:** ultimate FoS 1.5; fitting factor 1.15 on every joint; bearing factor 1.25 on pins.

### 5.3 Checks and flags

- **Margins of safety** for every member and load case; MoS < 0 is a **fail**.
- **Deflection:**
  - boom / pod tip deflection under LC1 ≤ 1 % of length and ≤ 25 % of the prop-to-structure clearance;
  - wing tip twist under LC1 ≤ 2°;
  - prop-disc angular misalignment ≤ 1.5°.
- **Modes:**
  - First bending and torsion of each rotor-carrying member and of the wing (Rayleigh method, with tip masses), compared with:
    - 1P across the rpm range from hover to maximum at 15 °C;
    - 2P (2-blade props);
    - the controller's rate-loop bandwidth f_ctrl, computed from the shared gains, the same for every design.
  - **Resonance flag:** a mode within ±15 % of 1P or 2P anywhere in the range.
  - **Control-coupling flag:** f1 < 2·f_ctrl is a warning; f1 < 1.2·f_ctrl is critical.
- **Whirl flutter (tilt pods in cruise), formula fixed in review.** This is an order-of-magnitude, comparative screen (the manufacturing lens's simplified Reed / Houbolt form), not a whirl-flutter analysis:
  - q_wf = g_s · K / (C · A · R), with structural damping g_s = 0.03, aerodynamic coefficient C = 0.25, A = πR² the disc area and R the rotor radius;
  - V_wf = √(2 q_wf / ρ), with ρ = 1.225 kg/m³;
  - K is the pod's pitch mount stiffness: the *structural* members in series from the hub to the airframe. That means the boom or pod-beam cantilever (EI/L at the clamp), the tilt post, the wing torsion (GJ/L of the D-box over the half-span) for wing-mounted pods, and the cross-shaft torsion for #10.
  - **Flag** when V_wf < 1.5·V_D, or when V_wf < 0.75 · V_wf,ref (a comparative drop).
  - **Common caveat, reported for every design:** with the servo and hinge compliance in series (pre-registered 20 N·m/rad), every design falls to about 12 m/s, because the servo dominates K. That would flag all 11 designs equally and discriminate nothing. The servo-in-series value is therefore reported once as a shared risk, with ±50 % sensitivity, and the team is told it needs a bench measurement of the tilt-servo holding stiffness. It is not used to rank designs.
- **Indicative manufacturing-lens numbers** (to be recomputed by E11):

| Design | Front member f1 | Resonance / whirl result | Other |
|---|---|---|---|
| reference | 18.9 Hz | 1P 67 Hz; V_wf 72 m/s | reserve factor 2.7 |
| `short-pods` | 25.2 Hz | — | — |
| `wingtip-tilt` | — | V_wf 42 m/s (flag) | wing-root hover moment 43.5 N·m, joint moment 21 N·m, tip twist 1.8° |
| `swap-pusher` | front stub 57 Hz | near 1P (flag) | — |
| `tailboom-bars` | rear stub 68 Hz | in the 1P band (flag) | — |

### 5.4 Pre-registered wing factors

`structure.wingFactor` for `wingtip-tilt` is 1.15 for screening (1.12 for the outer-wing sensitivity). Before #1 is flown, E11 re-sizes the spar under the governing load case, which is expected to be LC1 hover or LC3 landing with the tip masses. The resulting factor replaces 1.15 and is frozen. It is recorded in the Deviations section only if it differs by more than 0.03.

**Every other design (F11, review)** gets its factor from the same re-sizing before it is flown. The screening value is 1.00, since the change is expected to be small. #2 (boom 150 mm outboard of the panel joint) and #8 / #9 (different rotor stations on the spar) are the most likely to move. Any factor ≠ 1.00 ± 0.01 is frozen in E7 and listed in the report.

### 5.5 Structural robustness summary per variant

The summary reports:

- the minimum MoS and its governing load case and member;
- the number of fails, resonance flags, control-coupling flags and whirl flags;
- the maximum deflection ratio;
- the boom / spar mass delta;
- the tilt-hinge moment against servo rating;
- the landing-load exposure of cantilevered masses (Σ m·L).

`wide-booms` is reported with both wing-cut options: the reference cuts, where the boom loads cross the outer-panel root joint, and `wide-booms-cs110`, where the boom sits at the joint. The joint moment, spar mass and transport stack are shown side by side, so the team can choose the cut.

### 5.6 Manufacturability rubric (criteria and weights FIXED now)

**Scoring.** Each criterion is scored 0–10, with the **reference = 5**, using the linear anchors below (clamped to 0–10). The score is Σ weight × score / 10, out of 100, so the reference scores 50. The proxies are measured from the builder geometry and from an E11 part graph and BOM generated by fixed rules (every boom, bar, stub, pod beam, tail boom, clamp, fitting, hinge, bearing, servo, wedge, connector and wire run).

| # | Criterion | Weight | Measurable proxy | Anchor (change per unit vs reference) |
|---|---|---:|---|---|
| 1 | Unique part count | 10 | unique structural / mechanical part numbers; a mirrored pair counts 1.5 | −0.5 per extra unique part |
| 2 | Identical / mirrored modules | 6 | share of parts in identical or mirrored sets | +1 per +10 % share |
| 3 | Joints and fasteners | 8 | structural joints (tube clamps, bolted fittings, bonded inserts) | −0.25 per extra joint |
| 4 | Tilt mechanisms | 10 | tilt actuators, hinge axes, bearings, linkages | −1.5 per extra actuator, −0.5 per extra bearing or linkage (and + for fewer) |
| 5 | Wiring length | 6 | Σ power runs PDB → ESC → motor + servo / signal runs (m), routed by a fixed rule: Manhattan path from the PDB (at the battery station) along the fuselage to the spar, along the spar to the mount station, then along the boom / pod beam / bar / tail boom to the hub; servo runs follow the same path from the FC (avionics station). The same rule gives the F9 harness-mass delta | −2 per extra metre |
| 6 | Precision interfaces | 8 | interfaces with tolerance ≤ 0.5° or ≤ 0.5 mm (tilt-hinge axes, shaft bearings, cant wedges, wing joints carrying rotor loads, pod-beam-to-spar joints) | −1 per extra |
| 7 | Field assembly time vs SKY3-015 (7.5 min) | 10 | fixed step list × standard times: plug 10 s, pin / quick-release 20 s, connector pair 15 s, bolted clamp 45 s, functional check 30 s. The step list is generated from the transport pieces by fixed rules, the same joint types for every design: each wing-panel joint = 2 pins + its connector pairs; each tube field joint = 1 bolted clamp; each electrical run crossing a transport cut = 1 connector pair; each actuator = 1 functional check; #10 adds the shaft-coupling engagement and a tilt-symmetry rigging check (functional check) | +1 per 30 s faster; over 7.5 min scores 0 |
| 8 | Transport vs SKY3-014 | 8 | `transportCheck`: pieces, layers, stack height, longest-piece margin | −0.5 per extra piece, −1 per extra layer; fail scores 0 |
| 9 | Crash / prop-strike exposure | 12 | (a) prop discs beyond the nose or the wingtip in any pose; (b) minimum ground clearance of any prop disc in any pose; (c) the E4 strike-free back-tilt range (after the F7 clip every design is strike-free *inside* its flown range, so the measure is the size of that range); (d) Σ m·L of cantilevered masses under LC3; (e) crash-exposed mechanisms ahead of the nose (the #10 shaft) | −1 per disc beyond nose or tip; −0.5 per 50 mm less ground clearance than the reference (+0.5 per 50 mm more, linear); ±0.1 per degree of strike-free back-tilt more / less than the reference's 15°; −1 per +20 % Σ m·L; −1 per crash-exposed mechanism. Linear anchors, so there is no threshold step (the old 150 mm threshold sat exactly at #5's value) |
| 10 | Field repairability | 10 | parts removed to replace a broken prop, motor, boom / bar / pod or tail; number of distinct spare types | −0.5 per extra part removed (mean over the 4 cases), −1 per extra spare type |
| 11 | Cost | 12 | BOM delta from the fixed price list: CF tube Ø25 €18/m, Ø12 €8/m; tilt servo €60; bearing €4; machined fitting €15; printed bracket €3; cant wedge €2; connector pair €3; wire €2/m; cross-shaft assembly €40 | −1 per +€25 |

The weights total 100. **Robustness check:** each weight is perturbed ±50 % one at a time and the scores renormalised. An ordering is reported as robust only if it survives all 22 perturbations.

---

## 6. Browser UI plan

The UI changes are E7, E8 and E9.

- **Sub-selector.** When the tilt-2p2 preset is selected, the design panel shows a **"Motor placement"** select with Reference plus the 10 variants, each with a one-line description and its criterion tag (P / M / P+M). Selecting a variant loads its full parameter set, including the frozen R-CG / R-TAIL values, into the existing parameter panels. **Everything stays editable**: the selection is a starting point, not a locked design. A "modified" marker appears after any edit, and a "reset to placement" button restores the variant.
- **URL hash.** The hash is `#preset=tilt-2p2&placement=<id>`. Loading such a URL restores the variant. Unknown ids fall back to the reference with a notice.
- **Design JSON.** Export writes `{ preset: 'tilt-2p2', placement: '<id>', params: {…} }`. Import restores the preset, the placement and any edits; this must be byte-stable on a round trip.
- **Gallery and compare.** The gallery shows a "tilt-2p2 placements" section with 11 cards and top-view thumbnails generated from the builder geometry. The analysis / compare views accept `tilt-2p2@<id>`, so a variant can be compared with the reference or with another variant (quick metrics, authority, structures summary and rubric once E11 lands).
- **3-D mesh (E9).** Wingtip nacelles and pod beams, inverted under-slung motors, canted motors, rear pusher tilt pods, a central tail boom with a conventional tail on tilt-2p2, and the cross-shaft fairing. Control surfaces move with the servo commands, as the cruise-control requirement demands.
- **Robustness and tests:**
  - the mock fallback still works;
  - `scripts/ui-smoke.js` loads every placement, builds it and trims hover and cruise;
  - the bundle smoke test passes;
  - Playwright screenshots cover the sub-selector, each variant in the 3-D view, and a cruise roll / pitch manoeuvre showing surface motion;
  - `dist/` is rebuilt, and the lead updates the browser artifact.

---

## 7. Deliverables and work order

### 7.1 Deliverables

- **`docs/MOTOR_PLACEMENT_STUDY.md`** and its PDF (`node scripts/md-to-pdf.js`). Contents:
  - the request;
  - the selection and the reasons;
  - the method;
  - per-variant performance results against the reference, with verdicts and intervals;
  - structural robustness;
  - manufacturability scores;
  - the hypothesis check table;
  - the scorecard and trade-offs;
  - limitations: preliminary F27 status; no swirl, wake-ingestion or rotor–rotor physics; the stopped-rotor slipstream omission; the stand-ins for unmodelled hardware; the whirl screen's servo-stiffness caveat; quick-trim vs flown;
  - the F7 finding (the as-built reference commands its front props into the booms in every back transition), with the `ref-asbuilt` link runs;
  - Deviations from this PLAN.
- **`docs/placement-study/`:**
  - this PLAN;
  - `results/*.json` (campaign, uncertainty, structures, rubric, screening);
  - `figures/`: top and side views of every variant, energy / power bars with 90 % intervals, G5 power curves, G8 envelope rose plots, G9 hold charts, G12 / G14 survival tables, structural margin and mode charts (modes vs 1P/2P), the rubric table, and the strike-exposure chart for `ref-asbuilt` (the primary designs are 0 by construction).
- **Code:**
  - `src/vehicle/placements.js` (E7);
  - the builder / schema / faults extensions (E1–E6, E8, E10);
  - `src/analysis/structures.js` (E11);
  - campaign and uncertainty support (E12);
  - UI (E9);
  - tests: builder unit tests for E1–E5, a placement registry test (every variant builds, passes clearance and packaging, has its CG at 30.0 % MAC and keeps the aileron / elevator / rudder servos), structures unit tests against hand calculations, and a fault test for E6.

### 7.2 Work order

Building and flying start only after the updated design-comparison campaign has finished.

1. **Builder extensions:** E1 (segmented drag, default off), E4 (tilt-range sweep + logging), then E2 and E3 (pod beam, boom xFront), then E5 (shared tilt + cross-shaft). Unit tests for each; existing preset outputs must be unchanged with the defaults.
2. **E6** (`servo-jam` offset; the shared-servo jam comes with E5) and the E8 schema entries.
3. **E7** placement registry. Re-run R-CG / R-TAIL on the post-fix tree, apply the F7 clip from the E4 `strikeFreeRange` and the §3.1 stand-ins, freeze the numbers and re-screen. Log any change to a frozen delta in Deviations.
4. **E11** structures: the wing-factor and tube-wall freeze for every design (§5.4, F11), the harness-mass deltas (F9) and the whirl screen (§5.3). Generate the rubric proxies (§5.6 fixed rules).
5. **E12** campaign and uncertainty support (G14, `placement` scope with the shared E1 coefficient, strike exposure and contacts, the F7 clip). Dry-run with `--list` to confirm the run count against §4.7.
6. **Calibrate, then fly.** First fly the reference's G8 group and re-base the CPU budget (§4.7 calibration step; any cut goes in Deviations before a variant flies). Then fly the 11 designs × groups, the sensitivities and the paired uncertainty run.
7. **E9** UI. This can proceed in parallel with steps 4–6 once E7 exists.
8. **Report:** analysis, figures, `MOTOR_PLACEMENT_STUDY.md` + PDF, and the Deviations section.

---

## Appendix A. Screening results (indicative, pre-flight)

**How these were produced.** Copied tree, quick trims, R-CG / R-TAIL applied, hover at 15 °C. The main columns use segmented boom drag (scratch E1). The last two columns are the current builder (lumped drag). Stand-ins: #1 uses scratch E2/E3; `collective-shaft` uses the `allocate:false` approximation. Δ is against `ref` within the same drag model. The three *italic* rows marked "(review)" add the review's stand-ins (§3.1). They are the rows that represent the variants as now defined; the plain rows above them are kept for traceability. They were screened in the review on a fresh copy of the tree, with the same harness and the scratch extensions (`review/work/screen2.mjs` + `variants3.mjs`).

**Column notes.**

- Authority columns (r/p/y and collective) are hover authority fractions; below 1 is insufficient and below 1.5 is limited. The collective floor is 0.8 g.
- "Rudder/m-o" is full-rudder yaw moment ÷ one-motor-out yaw demand in cruise at 17 m/s.
- "Strike" is the first prop-to-structure strike over the tilt range (E4 sweep, 10 mm threshold).

| id | MTOW kg | SM % | Vs m/s | Hover W | Δ % | Cruise W | Δ % | Mission Wh | Δ % | Endur. min | T/W | Bal. T/W | Bal. worst | Download % | Side-wind trim | Auth r/p/y | Coll. g | Yaw α rad/s² | Rudder/m-o | Clear. st/gr mm | Strike | Transport | Hover W lumped | Cruise W lumped |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|---:|---:|---:|---|---|---|---:|---:|
| ref | 8.143 | 15.3 | 11.38 | 1123 | 0.0 | 217.9 | 0.0 | 184.7 | 0.0 | 67.1 | 1.901 | 1.754 | 1.389 | 2.19 | 0.12 | 4.42/4.37/1.16 | 0.86 | 2.25 | 2.49 | 56/310 | −16.0° (servo −20°) | 10 pcs, 2 layers, 270 mm | 1092 | 218.1 |
| wingtip-tilt | 8.460 | 15.2 | 11.94 | 1187 | +5.7 | 222.3 | +2.0 | 189.1 | +2.4 | 64.7 | 1.830 | 1.688 | 1.337 | 2.22 | 0.24 | 4.11/4.43/2.96 | **0.79** | 3.21 | **0.79** | 56/310 | −16.0° (pod beam) | 10 pcs, 4 layers, 426 mm | 1219* | 219.3 |
| outer-wing-tilt (sens.) | 8.432 | 15.2 | 11.56 | 1181 | +5.2 | 222.0 | +1.9 | 188.8 | +2.2 | 64.9 | 1.836 | 1.693 | 1.341 | 2.22 | 0.17 | 4.34/4.42/2.68 | **0.79** | 3.16 | **0.94** | 56/310 | −16.0° (pod beam) | 10 pcs, 4 layers, 417 mm | 1213* | 219.0 |
| wide-booms | 8.137 | 18.7 | 11.56 | 1122 | −0.1 | 217.6 | −0.1 | 184.4 | −0.2 | 67.2 | 1.902 | 1.755 | 1.390 | 2.19 | 0.11 | 4.91/4.35/1.56 | 0.86 | 2.46 | 1.87 | 59/310 | −16.0° | 10 pcs, 3 layers, 440 mm | 1091 | 217.8 |
| wide-booms-cs110 (sens.) | 8.155 | 17.7 | 11.56 | 1126 | +0.2 | 218.5 | +0.3 | 185.1 | +0.2 | 66.9 | 1.898 | 1.751 | 1.387 | 2.19 | 0.10 | 4.84/4.36/1.56 | 0.86 | 2.44 | 1.86 | 50/310 | −16.0° | 10 pcs, 4 layers, 506 mm (limit 515) | 1095 | 218.7 |
| long-front-arm | 8.165 | 15.1 | 11.50 | 1120 | −0.3 | 218.1 | +0.1 | 184.7 | 0.0 | 67.1 | 1.896 | 1.890 | 1.497 | 2.20 | 0.11 | 4.17/4.05/1.10 | 0.89 | 1.94 | 2.48 | 56/310 | −16.0° | 10 pcs, 2 layers, 270 mm | 1088 | 218.3 |
| short-pods | 8.129 | 15.1 | 11.44 | 1067 | −5.0 | 221.0 | +1.4 | 186.0 | +0.7 | 67.0 | 2.042 | 2.037 | 1.554 | 2.04 | **infeasible** | 4.51/4.79/1.22 | 1.03 | 2.55 | 2.53 | 56/310 | −14.5° | 10 pcs, 2 layers, 270 mm | 1040 | 221.1 |
| short-pods-16x10 (decomp.) | 8.118 | 15.5 | 11.31 | 1134 | +1.0 | 217.7 | −0.1 | 184.7 | 0.0 | 67.0 | 1.907 | 1.603 | **1.270** | 2.18 | 0.06 | 4.62/4.66/1.23 | **0.77** | 2.61 | 2.49 | 56/310 | −16.0° | 10 pcs, 2 layers | 1102 | 217.9 |
| prop-18x11-x070 (decomp.) | 8.154 | 14.8 | 11.56 | 1065 | −5.2 | 221.3 | +1.6 | 186.2 | +0.8 | 67.0 | 2.036 | 1.887 | 1.439 | 2.07 | 0.07 | 4.41/4.50/1.15 | 0.97 | 2.23 | 2.49 | 56/310 | −14.5° | 10 pcs, 2 layers | 1037 | 221.5 |
| underslung-lift | 8.143 | 15.7 | 11.44 | 1112 | −1.0 | 218.0 | 0.0 | 184.6 | −0.1 | 67.2 | 1.901 | 1.754 | 1.389 | 1.43 | 0.13 | 4.59/4.38/1.18 | 0.87 | 2.25 | 2.49 | 68/150 | −16.0° | 10 pcs, 2 layers, 270 mm | 1092 | 218.2 |
| canted-lift (10°) | 8.143 | 15.3 | 11.38 | 1135 | +1.1 | 217.9 | 0.0 | 184.9 | +0.1 | 66.9 | 1.901 | 1.754 | 1.389 | 2.16 | 0.10 | 4.95/4.43/1.29 | 0.86 | 3.17 | 2.49 | 53/266 | −16.0° | 10 pcs, 2 layers, 270 mm | 1104 | 218.1 |
| low-boom | 8.143 | 15.5 | 11.38 | 1128 | +0.4 | 217.9 | 0.0 | 184.8 | +0.1 | 67.0 | 1.901 | 1.754 | 1.389 | 2.47 | 0.12 | 4.48/4.37/1.31 | 0.85 | 2.25 | 2.49 | 18/310 | none in −28…95° (min 11 mm) | 10 pcs, 3 layers, 330 mm | 1092 | 218.2 |
| swap-pusher | 8.114 | 19.0 | 12.06 | 1099 | −2.1 | 214.8 | −1.4 | 181.9 | −1.5 | 68.5 | 1.908 | 1.791 | 1.418 | 1.17 | 0.07 | 4.53/5.24/1.43 | 0.90 | 2.20 | 2.45 | 48/170 | none in −10…100° (min 11 mm) | 11 pcs, 2 layers, 344 mm | 1084 | 214.8 |
| swap-pusher-b (rejected stations) | 8.141 | 19.2 | 11.81 | 1112 | −1.0 | 215.4 | −1.1 | 182.5 | −1.2 | 68.1 | 1.901 | 1.679 | 1.330 | 1.14 | **infeasible** | 4.71/4.99/1.43 | 0.83 | 2.21 | 2.44 | 57/160 | none in −10…100° | 11 pcs, 2 layers | 1098 | 215.4 |
| tailboom-bars | 8.159 | 15.4 | 11.44 | 1118 | −0.5 | 217.7 | −0.1 | 184.4 | −0.1 | 67.2 | 1.897 | 1.750 | 1.386 | 1.60 | 0.13 | 4.52/4.46/1.28 | 0.86 | 2.29 | 2.40 | 56/310 | −16.0° | 11 pcs, 2 layers, 344 mm | 1095 | 217.7 |
| collective-shaft (approx.) | 8.143 | 15.3 | 11.44 | 1157 | +3.0 | 222.9 | +2.3 | 189.1 | +2.4 | 65.0 | 1.901 | 1.744 | 1.382 | 2.11 | 0.20 | 3.49/4.44/1.11 | 0.84 | 2.66 | 2.38 | 51/244 | −16.0° | 10 pcs, 2 layers, 270 mm | 1125 | 223.2 |
| *wingtip-tilt + harness stand-in (review)* | 8.554 | 15.3 | 12.00 | 1206 | +7.4 | 223.5 | +2.6 | 190.4 | +3.1 | 64.0 | 1.810 | 1.669 | 1.322 | 2.22 | 0.24 | 4.12/4.47/2.98 | **0.77** | 3.23 | **0.79** | 56/310 | −16.0° (pod beam) | 10 pcs, 4 layers, 426 mm | — | — |
| *low-boom + saddle / post stand-ins, rear z −0.01 (review)* | 8.228 | 15.7 | 11.38 | 1142 | +1.7 | 221.5 | +1.7 | 187.8 | +1.7 | 65.6 | 1.881 | 1.736 | 1.375 | 2.28 | 0.11 | 4.50/4.37/1.30 | 0.84 | 2.23 | 2.43 | 18/260 | none in −28…95° (min 11 mm) | 10 pcs, 3 layers, 330 mm | — | — |
| *collective-shaft + mass stand-in (review)* | 8.254 | 15.3 | 11.38 | 1179 | +5.0 | 224.3 | +2.9 | 190.6 | +3.2 | 64.2 | 1.875 | 1.721 | 1.363 | 2.11 | 0.19 | 3.48/4.30/1.10 | 0.81 | 2.51 | 2.35 | 51/244 | −16.0° | 10 pcs, 2 layers, 270 mm | — | — |
| tip-quad (rejected) | 8.531 | 14.9 | 12.00 | 1191 | +6.0 | 222.5 | +2.1 | 189.4 | +2.5 | 64.5 | 1.815 | 1.674 | 1.326 | 1.60 | 0.32 | 4.41/4.62/2.88 | **0.78** | 2.41 | **0.76** | 67/354 | −16.0° | 11 pcs, 2 layers, 344 mm | 1167 | 222.6 |
| fuselage-front (rejected) | 8.004 | 15.2 | 11.31 | 1084 | −3.5 | 214.4 | −1.6 | 181.3 | −1.8 | 68.9 | 1.934 | 1.785 | 1.414 | 1.51 | **infeasible** | 4.03/4.30/**0.58** | 0.91 | 1.64 | 4.18 | 31/310 | none in −20…100° | **fails** (fuselage piece with rotors 1170 × 906 mm) | 1126* | 214.4 |

\* In the lumped-drag builder the rear half-boom's single drag body lands under the rear disc, inflating hover power (#1, its sensitivity and `fuselage-front`). This artefact is what E1 removes.

**Notes:**

- **All designs build and pass prop clearance and packaging,** both in the stock builder (lumped drag, stand-ins for #1 and #10) and with the scratch extensions. Prop clearance is ≥ 15 mm to structure and ≥ 50 mm to the ground in the hover and cruise poses. Transport passes for every selected design and sensitivity (SKY3-014). Only the rejected `fuselage-front` check fails transport.
- **Added in the pre-flight revision:** the `fuselage-front` and `wide-booms-cs110` rows. Both were screened on the same copied tree with the same harness (`screen.mjs` plus `variants2.mjs`).
- **Requirement statuses** are pass or n/a except as follows:
  - SKY3-008 is "warn" for every design, as for the reference, and "fail" for the `short-pods-16x10` decomposition.
  - SKY3-009a is "warn" for the 18x11 designs (45 A cell current against 40.6 A).
- **Inertia** (Ixx / Iyy / Izz, kg·m²):

| Design | Inertia |
|---|---|
| ref | 0.87 / 1.16 / 1.97 |
| wingtip | 2.37 / 1.20 / 3.50 |
| wide-booms | 1.16 / 1.16 / 2.26 |
| long-front-arm | 0.87 / 1.33 / 2.15 |
| short-pods | 0.87 / 1.03 / 1.84 |
| swap-pusher | 0.83 / 1.00 / 1.78 |
| tailboom-bars | 0.84 / 1.15 / 1.94 |

- **Wing and boom mass:**
  - wingtip: wing 1.065 kg against 0.934 kg (wingFactor 1.15); booms and pod beams 0.650 kg against 0.482 kg.
  - swap-pusher: booms 0.452 kg, tail 0.139 kg.
  - tailboom-bars: booms 0.494 kg.
- **Earlier lens screening flights** (control lens, transition test plus motor-out batch; not study data):

| Design | Hover motor-out safe | Cruise motor-out safe |
|---|---:|---:|
| baseline | 2/16 | 3/8 |
| wingtip | 2/16 | 0/8 |
| wide-booms | 1/16 | 1/8 |
| canted-lift | 4/16 | 1/8 |
| low-boom | 2/16 | 3/8 |
| swap (front-lift version) | 0/16 | 1/8 |

  These motivate WT-5, CL-3 and the G12 emphasis, and are superseded by the study.

- **Strike and contact angles (review, E4-style sweep in 0.25° steps):**

| Design | 10 mm strike (back) | Contact, clearance ≤ 0 (back) | F7 flown range |
|---|---:|---:|---|
| ref and the 7 boom-front variants (incl. #1 pod beam) | −16.0° | −18.75° | −15°…100° |
| short-pods | −14.5° | −17.0° | −14°…100° |
| low-boom | −30.0° (forward 95.5°) | −32.75° (forward 103.25°) | −28°…95° |
| swap-pusher | −10.5° | −13.25° | −10°…100° |

- **Flown tilt check (review, current tree, transition-test mission).** The reference (servo −20°) puts both front tilt servos at −20.0° in every back transition and for about 0.6 s at touchdown:

| Wind | Time beyond contact (−18.75°) | Minimum tilt |
|---|---:|---:|
| calm | 4.7 s | −20.0° |
| 6.5 m/s tail wind | 2.0 s | −20.0° |
| 6.5 m/s head wind | ≥ 0.1 s | −19.9° |

  Props turn at 400–4000 rpm during this time. With the servo limit clipped to −15°:
  - the reference completes the same three flights;
  - back-transition time is 7.3 s against 7.2 s calm;
  - energy is within 1 %.

  `low-boom` at −28° completes them with a 6.7 s calm back transition. All runs finished.
- **Where the #8 cruise saving comes from (review, wind-axis decomposition at 17 m/s, `swap-pusher` against `tailboom-bars`, which has the same tail):**

| Item | swap-pusher | tailboom-bars |
|---|---:|---:|
| Wing drag | 3.568 N | 3.663 N |
| Wing lift | 78.3 N | 79.8 N |
| Body drag | 2.235 N | 2.311 N |
| H-tail drag | 0.164 N | 0.120 N |
| Rotor bus power | 184.9 W | 187.7 W |

  Of the H-tail drag, only 0.013 N comes from the pusher wash. The saving is the tractor slipstream no longer scrubbing booms, hubs and wing, plus a lift shift to the tail. It is not a propulsive-efficiency effect, so the unmodelled pusher wake-ingestion loss (0–6 %) can erase it.
- **Stopped rear rotor in the front slipstream (review estimate):** about +0.4 % of cruise power is missing for every in-line tractor design, from a wake factor of about 0.55 at 6.4 R. #1 and #8 do not have it, so the omission slightly disadvantages them (F10 a).
- **Swirl (aero lens Weissinger estimate, review cross-check):** cruise thrust is about 3.27 N per prop (T_c ≈ 0.056) and the swirl angle is about 2–3°. The effect on cruise power against a clean wing:

| Rotor position and sense | Cruise power |
|---|---:|
| Tip, inboard-up | −2.6 % |
| Tip, inboard-down | +2.3 % |
| Boom (y 0.41), inboard-up | −0.5…−0.7 % |

  The symmetric E10 sensitivity therefore narrows #1's Δ by about 2 pt, not 2.6 pt.

---

## Deviations

*Any change after the first study flight is recorded here with date and reason. Entries marked "pre-flight" were made before any study flight.*

### D1. E7 freeze: core extensions and placement registry (2026-12-24, pre-flight)

The study extensions E1, E2, E3, E5, E6, E8 and E10 landed, together with `src/vehicle/placements.js` (E7). R-CG, R-TAIL and the F7 clip were then re-run once on this tree and frozen as numbers. `tests/placements.test.js` re-runs the solvers and fails if a frozen number goes stale. Changes against §3.1, §3.3 and Appendix A:

1. **R-CG / R-TAIL (rules unchanged).**
   - CG target: `PLACEMENT_REF.cgX` = −0.01427 m, which is 30.05 % MAC (the ref design's cruise-pose CG station). Every design lands within 0.022 mm of it.
   - Frozen battery.x, with the §3.1 screening value in brackets:

     | design | battery.x (screening) |
     |---|---|
     | ref | −0.1859 |
     | wingtip-tilt | −0.2055 (−0.205) |
     | outer-wing-tilt | −0.206 (−0.200; it now carries the harness hook like #1, see item 6) |
     | wide-booms | −0.1894 (−0.189) |
     | wide-booms-cs110 | −0.1886 (−0.188) |
     | long-front-arm | −0.2402 (−0.239) |
     | short-pods | −0.1513, payload.x 0.085 (−0.151, 0.085) |
     | short-pods-16x10 | −0.1478, payload.x 0.085 |
     | prop-18x11-x070 | −0.19 |
     | underslung-lift, canted-lift (all cants) | unchanged |
     | low-boom | −0.1978 (−0.197) |
     | swap-pusher | +0.2056, payload.x −0.025 (+0.207, −0.025) |
     | swap-pusher-b | +0.2004, payload.x −0.03 |
     | tailboom-bars | −0.1979 (−0.197) |
     | collective-shaft | −0.2258 (−0.225; real E5 masses replace the stand-in) |

   - R-TAIL is unchanged for all three conventional-tail designs: area 0.1108 m², span 0.842 m, fin area 0.0629 m².
2. **F7 clip.** It is as planned (−15° for the boom-front pod geometry, −14° for the 18x11 designs, −28°…95° for `low-boom`), with one exception. **`swap-pusher` is clipped at 0°, not −10°.**
   - The E4 sweep includes the gear legs. The rear gear leg (x −0.40 m, footprint unchanged under F8) is 10.8 mm from the pusher disc edge in the hover pose. The margin drops below 10 mm from −1° on, and contact is at −13.5°.
   - The screening sweep had no gear-leg capsules ("none in −10…100°").
   - Consequence: as defined, `swap-pusher` cannot back-tilt, so it has no thrust-vector braking in the back transition. **Lead decision needed before its flights:** accept the 0° clip, or move its rear gear legs (an F8 change).
   - *Resolved in D2 item 2: rear legs moved 5 mm forward, −10° kept; the 0° clip is flown as a sensitivity.*
   - `swap-pusher-b` keeps −10° (strike-free down to −13.5°, minimum 21.5 mm).
   - Pre-existing builder limitation: the static prop-clearance check (`derived.propClearance`, ≥ 15 mm) does not include gear legs. It would fail `swap-pusher` (10.8 mm) if it did. It was left unchanged so the 7 presets build exactly as before.
3. **§3.3 cant rule re-run.**
   - Under the rule's defining condition (the as-built −20° tilt range), the angle stays at **10°**: yaw fraction 1.293, rate-limited yaw acceleration 3.166 rad/s² against the needed 2.917 (1.3 × ref 2.244), side-wind trim feasible with both drag models.
   - The other cants under the same condition: 5° fails (a) and (b) (1.153, 2.713); 8° fails (a) (1.241); 12° passes (1.339).
   - The 8° segmented side-wind trim is now feasible, so the non-monotone artefact is gone.
   - With the F7 clip (−15°), hover yaw is limited by the back-tilt range and **no cant meets (a)**: ref 1.122; 5° 0.977, 8° 1.072, 10° 1.129, 12° 1.18. (b) and (c) are unchanged.
   - Kept at 10° (`CANT_LIFT_DEG`). Recorded so that the yaw-authority hypothesis of #6 is read with the clipped ref as its baseline.
4. **E10 swirl, implementation choices within the fixed definition.**
   - Swirl acts only downstream of the disk (d > 0), only on lifting-surface strips (never on drag bodies or rotors), and only in the plant: controller-side rotor states carry no torque, so the controller model has no swirl. It is a model-form sensitivity switch.
   - It is span-averaged over each strip (midpoint rule, spacing ≤ 0.05 R, at most 64 points). Strips of 50–150 mm are as wide as the wake radius, and point sampling at strip centres gave a spurious net upwash (ref −6.0 %).
   - Cross-check: cruise power at 17 m/s, swirl on against off, with the same swirl field fed to a Weissinger lifting line:

     | design | sim | lifting line |
     |---|---:|---:|
     | ref | −1.83 % | −0.61 % |
     | wingtip-tilt | −3.75 % | −2.51 % |
     | outer-wing-tilt | −1.61 % | −1.89 % |

   - Δ(#1 − ref) is 1.92 points in the sim and 1.90 in the lifting line; the plan expected about 2.
   - The strip model overstates the absolute benefit by about 1.2 points, because it lacks the induced penalty of the perturbation loading. Differences between designs agree.
   - The swirl twist at the wing is about ±3°.
5. **#10 collective-shaft (E5 real model).**
   - Cross-shaft: `fairingChord 0.06`, `fairingThickness 0.015` (the plan's 60 mm fairing), `fairingCdA 0.0012`.
   - Mass items: tube, bearings, cranks, coupling and fairing, minus one servo, plus the 0.030 kg up-size: +0.104 kg net (equal to the stand-in).
   - The shaft drag body carries the hover download (broadside 1.2·chord·L). Screened hover +7.4 % vs ref, at the top of the plan's +5.0 % + ≤ 2.7 % bound.
   - Transport: the shaft halves ride on the front boom pieces, giving 3 layers / 342 mm (stand-in: 2 layers / 270 mm).
   - The 6° tilt-group cant persists in cruise as ±6° toe (cruise axes [0.995, ±0.105, 0]).
   - `tilt.allocate` is left at its default. With one servo, differential tilt is impossible by construction, so the plan's `allocate:false` approximation (which also removed collective tilt) is no longer used.
   - The stand-ins `structure.tiltExtra +0.052` and `gear.CdA 0.0037` are not used.
6. **#1 / outer-wing-tilt harness (F9 hook).** Booked as `mass.harnessDelta +0.088 kg` at `mass.harnessX 0.10` (wiring group), not as `mass.extra`. outer-wing-tilt gets the same 0.088 kg, an assumption until E11. #1's other stand-ins (`tiltExtra`, `mass.gear`) are replaced by the real E2 pod beams (boom mass rule) and E3 boom extension.
7. **Geometry semantics.**
   - `booms.xFront` only extends the booms (front end = max(computed, xFront)).
   - Pod beam: from 20 mm ahead of the pivot to the local quarter chord, with its axis `dz` below the pivot. For a rear (pusher) pod it runs from the quarter chord to 20 mm behind the pivot.
   - `tailboom-bars` / `swap-pusher`: the conventional tail sits on `tailBoom {enabled true, 0.025, 0.01}`; the other designs carry `tailBoom.enabled false` (neutral).
8. **Gear drag.** `gear.CdA 0.0025` is a faired-leg budget (unfaired ≈ 0.0121) and is kept for every design, as an assumption. Drag booked beyond it: #7's saddles (+0.0006, stand-in), #10's fairing (in the E5 shaft body), and #1's front legs on the extended rear booms (same legs, no extra CdA).
9. **Schema (E8).** The `wing.centerSpan` range is widened from 0–1.0 to 0–1.2 m so that `wide-booms-cs110` (1.10 m) is editable in the UI (§2.3 noted it was outside the range).
10. **Re-screen of the frozen designs.** Same quick evaluation as Appendix A (`evaluatePreset`, quick trims, 15 °C), E1 segmented drag for all designs. For the ref, the lumped builder gives hover 1117 W / cruise 222.5 W, so segmentation adds +2.9 % hover.

| id | MTOW kg | SM % | Vs m/s | Hover W | Δ % | Cruise W | Δ % | Mission Wh | T/W | Bal. T/W | Bal. worst |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ref | 8.143 | 15.3 | 11.31 | 1150 | 0.0 | 222.2 | 0.0 | 188.3 | 1.829 | 1.705 | 1.380 |
| wingtip-tilt | 8.548 | 15.3 | 12.00 | 1234 | +7.3 | 228.6 | +2.9 | 194.7 | 1.742 | 1.624 | 1.314 |
| wide-booms | 8.137 | 18.7 | 11.31 | 1149 | −0.1 | 221.8 | −0.2 | 188.1 | 1.830 | 1.706 | 1.381 |
| long-front-arm | 8.165 | 15.1 | 11.50 | 1147 | −0.3 | 222.3 | 0.0 | 188.4 | 1.824 | 1.815 | 1.468 |
| short-pods | 8.129 | 15.1 | 11.38 | 1096 | −4.7 | 225.9 | +1.7 | 190.2 | 1.983 | 1.917 | 1.472 |
| underslung-lift | 8.143 | 15.7 | 11.38 | 1138 | −1.0 | 222.2 | 0.0 | 188.2 | 1.829 | 1.705 | 1.380 |
| canted-lift (10°) | 8.143 | 15.3 | 11.31 | 1163 | +1.1 | 222.2 | 0.0 | 188.6 | 1.829 | 1.705 | 1.380 |
| low-boom | 8.228 | 15.7 | 11.38 | 1169 | +1.7 | 225.8 | +1.6 | 191.4 | 1.810 | 1.688 | 1.365 |
| swap-pusher | 8.114 | 19.0 | 11.75 | 1125 | −2.2 | 219.5 | −1.2 | 185.8 | 1.835 | 1.739 | 1.407 |
| tailboom-bars | 8.159 | 15.3 | 11.38 | 1144 | −0.5 | 222.6 | +0.2 | 188.5 | 1.825 | 1.702 | 1.377 |
| collective-shaft | 8.253 | 15.3 | 11.31 | 1235 | +7.4 | 228.4 | +2.8 | 194.6 | 1.804 | 1.673 | 1.354 |

The orderings and signs match Appendix A. Larger moves than screening:

- collective-shaft hover +7.4 % (was +5.0 %): the shaft download is now booked.
- wingtip-tilt cruise +2.9 % (was +2.6 %).
- swap-pusher stall speed 11.75 m/s (was 12.06).
- T/W is about 0.07 lower for every design: the post-fix tree's ref is 1.829, against 1.901 in screening.

### D2. Integration freeze: E11 hooks, swap-pusher rear-leg move, collective-shaft shaft re-size (2026-12-24, pre-flight)

Integration review on this tree, before any study flight. Each built design's parameter differences against `ref` are printed by `node scripts/placement-deltas.js` (all ids; `--vs-preset` for the raw preset). `tests/placements.test.js` re-solves R-CG / R-TAIL / F7 and checks every frozen number and every delta. Changes against §3.1, §3.2, §5.4, Appendix A and D1:

1. **E11 hooks frozen (F9 harness, F11 wing and tubes).** The values come from `docs/placement-study/structures.md` §2. They are frozen at the hook → R-CG → harness fixed point (3 passes): the harness power runs start at the battery, so they move when R-CG moves the battery.

   | design | wingFactor | harness Δ kg @ x m (power / servo run Δ m) | tube-wall Δ kg (F11) |
   |---|---:|---|---:|
   | wingtip-tilt | **1.115** (§5.4: 1.15) | +0.125 @ −0.01 (+1.74 / +1.68) | (+0.002, below 0.1 % MTOW) |
   | wide-booms | 1.000 (raw 1.004) | +0.044 @ −0.08 (+0.57 / +0.85) | 0 |
   | long-front-arm | 1.000 (raw 1.004) | +0.029 @ 0.31 (+0.44 / +0.20) | +0.011 |
   | short-pods | 1.000 (raw 0.997) | −0.025 @ 0.39 (−0.38 / −0.22) | −0.012 |
   | underslung-lift, canted-lift (all cants), ref-asbuilt, prop-18x11-x070 | 1.000 | 0 | 0 |
   | low-boom | 1.000 | +0.012 @ 0.27 (+0.15 / +0.20) | 0 |
   | swap-pusher | 1.000 (raw 0.998) | −0.042 @ 0.44 (−0.34 / −1.81) | −0.070 |
   | tailboom-bars | 1.000 (raw 1.001) | −0.015 @ −0.57 (+0.07 / −1.61) | 0 |
   | collective-shaft | 1.000 | −0.003 @ 0.90 (+0.33 / −1.94) | 0 (the shaft re-size, item 3) |
   | outer-wing-tilt | **1.084** (§5.4: 1.12) | +0.096 @ −0.01 | (+0.002) |
   | wide-booms-cs110 | **1.013** | +0.044 @ −0.08 | 0 |
   | short-pods-16x10 | 1.000 (raw 0.996) | −0.025 @ 0.39 | −0.012 |
   | swap-pusher-b | 1.000 | −0.027 @ 0.70 | −0.070 |

   - **wingtip-tilt's 1.115 differs from the pre-registered 1.15 by 0.035 (> 0.03),** so it is recorded here, as §5.4 requires. outer-wing-tilt's 1.084 replaces 1.12, and wide-booms-cs110's 1.013 is ≠ 1.00 ± 0.01, so it is frozen (§5.4). Every other factor is within 1.00 ± 0.01 and stays 1.00.
   - The #1 harness (+0.125 kg) replaces the screening stand-in (+0.088 kg @ 0.10, D1 item 6). outer-wing-tilt gets its own E11 value (+0.096 kg), which replaces the "same as #1" assumption.
   - **Tube-wall deltas (F11): new hook `mass.tubeDelta` / `mass.tubeX`** (builder default 0, so presets are unchanged). The delta is spread over the existing boom-tube items, so the boom group carries it; a negative delta can never make a mass negative.
     - It is booked **mass-only, at the R-CG station** (`PLACEMENT_REF.cgX`). F11's wording asks for the member centroid. Reason: Δ = E_design − E_ref, where E_ref is the wall step the reference's *own* front booms need under LC5b (1.0 → 1.5 mm, structures.md §0). The reference is flown as built, so placing the difference's first moment on the variant would invent a moment on structure that does not change (for swap-pusher, a −0.070 kg "credit" at the reference's front-boom station x 0.40).
     - After R-CG, both a sized reference and the sized variant sit at the same CG, so only the mass difference is physical. Booked only where |Δ| ≥ 0.1 % MTOW (F9's negligible-item rule): #3 +0.011, #4 −0.012, #8 −0.070 kg (and short-pods-16x10, swap-pusher-b).
     - This resolves structures.md D-E11-10.
   - **Fixed point:** 19 of 20 designs reproduce their own hooks exactly (structures.md "current hook" columns). swap-pusher-b's harness sits on the 1 g rounding boundary: raw ≈ −0.0265 kg gives −0.027 → battery 0.2062 → −0.026 → 0.2058 → −0.027. It is kept at −0.027 with its own R-CG battery; the CG effect of 1 g is < 0.1 mm.
   - The uncertainty registry's `placement.harnessMass` now covers the 8 designs with a harness hook (65 plan dimensions, previously 58). `docs/PARAMETER_REGISTRY.md` was regenerated (`node scripts/placement-campaign.js --registry`). The tube delta is not scaled by `placement.structureMass`: it is the difference of two re-sizings of existing tube stock by the same rule, so its method error is common to the variant and the reference.

2. **swap-pusher: rear gear legs moved, −10° restored (F8 change, lead decision, 2026-12-24).**
   - **Decision.** D1 item 2 asked the lead to choose. The lead decided: keep the pre-registered `tilt.min` −10° (F6 / F7), and move the rear gear legs by the minimum shift that restores ≥ 10 mm disc clearance over −10…100°. Leg mass and drag budget stay the same. The static tip-over angles must be no worse than the reference's.
   - **Change:** `gear.xRear` −0.400 → **−0.395 m** (`SWAP_PUSHER_GEAR_X_REAR`). The legs move 5 mm forward; the lateral station, height, leg mass and gear CdA are unchanged.
   - **Clearance (E4 sweep including gear-leg capsules):** 10.2 mm at −10°, so the strike-free range is −10…100° (whole degrees). −0.396 m gives 9.2 mm. A lateral move would need about 50 mm. The margin over the threshold is 0.2 mm and each millimetre aft costs about 1 mm of clearance, so the leg station is a build-tolerance item: it must not end up more than ≈ 0.2 mm aft of −0.395 m.
   - **Static tip-over** (hover-pose CG, gear contact points, h = gear z − CG z): the reference is 55.6° fwd / 60.5° back / 62.1° lateral. swap-pusher with the moved legs is 56.4° / 61.5° / 63.1°, so no angle is worse than the reference's.
   - **Consequence:** the primary swap-pusher runs fly −10°…100°. swap-pusher-b is unchanged: legs at −0.40, −10°, minimum 21.5 mm.
   - **0° clip:** flown only as a one-off sensitivity (`PLACEMENT_CLIP0`): transition test, calm and 6.5 m/s tail wind, CRN seeds, paired against the primary −10° (12 runs). It shows what back-tilt braking is worth for this geometry.
   - R-CG was re-run for swap-pusher (item 4).

3. **collective-shaft: cross-shaft re-sized (E11 / F11, lead decision).**
   - The E5 shaft (Ø12 × 1 mm, D1 item 5) winds up 2.5° differentially under the LC6 hinge moments of the two counter-rotating pods, against the 0.5° limit (E5 check). The E11 catalogue rule picks the smallest OD first (12 / 16 / 20 / 25 mm, wall in 0.5 mm steps). Its first passing shaft is **Ø16 × 3.0 mm roll-wrapped** (0.49°).
   - Builder: `crossShaft.diameter` 0.016, `wall` 0.003. Tube mass by the builder's tube rule: +0.116 kg against Ø12 × 1.
   - The 60 mm fairing grows from 15 to **20 mm** thick to enclose the shaft. Its cruise `fairingCdA` keeps the pre-registered thickness coefficient (0.0012 m² at 15 mm → **0.0016 m²**). The hover broadside (1.2·chord·L) is unchanged.
   - MTOW 8.373 kg (D1: 8.253).
   - The smallest-OD rule keeps the fairing thin. A Ø20 × 1.5 mm shaft would be about 0.05 kg lighter but needs a ≈ 24 mm fairing. The difference is inside the `placement.structureMass` 0.8–1.3 range of the shaft assembly.

4. **R-CG re-frozen after items 1–3** (same rule; with the §3.1 screening value and the D1 value in brackets):

   | design | battery.x |
   |---|---|
   | wingtip-tilt | −0.2012 (−0.205; D1 −0.2055) |
   | outer-wing-tilt | −0.2017 (−0.200; D1 −0.206) |
   | wide-booms | −0.1879 (−0.189; D1 −0.1894) |
   | wide-booms-cs110 | −0.1870 (−0.188; D1 −0.1886) |
   | long-front-arm | −0.2450 (−0.239; D1 −0.2402) |
   | short-pods | −0.1462, payload.x 0.085 (−0.151; D1 −0.1513) |
   | short-pods-16x10 | −0.1467, payload.x 0.09 (D1 −0.1478, 0.085) |
   | low-boom | −0.1996 (−0.197; D1 −0.1978) |
   | **swap-pusher** | **+0.2105, payload.x −0.025, F2 fallback** (+0.207; D1 +0.2056) |
   | swap-pusher-b | +0.2062, payload.x −0.025 (D1 +0.2004, −0.03) |
   | tailboom-bars | −0.2022 (−0.197; D1 −0.1979) |
   | collective-shaft | −0.2692 (−0.225; D1 −0.2258) |
   | ref, underslung-lift, canted-lift (all cants), ref-asbuilt | unchanged (−0.1859) |
   | prop-18x11-x070 | −0.19 (unchanged) |

   - **swap-pusher needs the F2 fallback.** With the E11 harness (−0.042 kg at x 0.44) and the tube credit, no packaging-feasible battery / bay position restores the CG. The battery sits against the fixed avionics box at +0.2105 m, and moving the payload bay (5 mm steps within ±0.15 m) does not help.
   - The closest feasible CG is kept, as F2 prescribes: **1.11 mm aft of the reference station (30.44 % MAC against 30.05 %)**. The static margin is reported as an outcome: 18.6 %.
   - The harness alone already makes it infeasible. Screening (+0.207) did not need the fallback.
   - The registry marks it `rcgFallback: true`. The solver implements F2's fallback explicitly: the nearest packaging-feasible battery station, re-verified with the builder.
   - Every other design is within 0.025 mm of the station, and all designs pass packaging and transport.
   - R-TAIL is unchanged: area 0.1108 m², span 0.842 m, fin area 0.0629 m².

5. **F6 check:** builder stall speeds are 12.15–12.56 m/s against 12.26 m/s for the ref (−0.9 % swap-pusher, +2.4 % wingtip-tilt). All are within 3 %, so no `vBlend` / `vTrans` scaling.

6. **F7 clips (unchanged rule):**
   - −15°…100° for the ref and the boom-front designs (incl. #1 and #10);
   - −14° for short-pods and prop-18x11-x070;
   - −28°…95° for low-boom;
   - **−10°…100° for swap-pusher** (item 2) and swap-pusher-b.

   ref-asbuilt keeps −20° (link sensitivity).

7. **Re-screen of the frozen designs.** Same quick evaluation as D1 (`evaluatePreset` quick trims, 15 °C, E1 segmented drag; scratch `screen.mjs`). Columns:
   - Strike-free range: E4 sweep including gear legs; the flown servo range in brackets.
   - Minimum disc clearance: the minimum over that sweep.
   - Tip-over: static, hover-pose CG.

   | id | MTOW kg | SM % | CG % MAC | Vs m/s (trim / builder) | Hover W | Δ % | Cruise W | Δ % | Mission Wh | Δ % | Endur. min | T/W | Bal. T/W | Bal. worst | Landing T/W | Strike-free range (F7 flown) | Min. disc clearance mm | Transport | Tip-over fwd / back / lat ° |
   |---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---|---|
   | ref | 8.143 | 15.3 | 30.05 | 11.31 / 12.26 | 1150 | 0.0 | 222.2 | 0.0 | 188.3 | 0.0 | 65.3 | 1.829 | 1.705 | 1.380 | 1.746 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | wingtip-tilt | 8.553 | 15.3 | 30.04 | 11.94 / 12.56 | 1235 | +7.4 | 228.6 | +2.9 | 194.8 | +3.4 | 62.1 | 1.741 | 1.623 | 1.313 | 1.665 | −15…100° (−15…100°) | 13.2 | 10 pcs, 4 layers, 426 mm | 55.0 / 59.9 / 61.6 |
   | wide-booms | 8.181 | 18.7 | 30.05 | 11.44 / 12.28 | 1158 | +0.7 | 222.4 | +0.1 | 188.6 | +0.2 | 65.2 | 1.820 | 1.697 | 1.373 | 1.738 | −15…100° (−15…100°) | 13.2 | 10 pcs, 3 layers, 440 mm | 55.6 / 60.5 / 68.5 |
   | long-front-arm | 8.206 | 15.1 | 30.05 | 11.50 / 12.30 | 1155 | +0.5 | 222.8 | +0.3 | 188.9 | +0.3 | 65.1 | 1.815 | 1.806 | 1.461 | 1.733 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | short-pods | 8.091 | 15.1 | 30.05 | 11.31 / 12.22 | 1089 | −5.3 | 225.4 | +1.5 | 189.7 | +0.7 | 65.3 | 1.992 | 1.925 | 1.479 | 1.904 | −14…100° (−14…100°) | 10.7 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | underslung-lift | 8.143 | 15.7 | 30.05 | 11.38 / 12.26 | 1138 | −1.0 | 222.2 | 0.0 | 188.2 | −0.1 | 65.5 | 1.829 | 1.705 | 1.380 | 1.746 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 56.8 / 61.6 / 63.2 |
   | canted-lift (10°) | 8.143 | 15.3 | 30.05 | 11.31 / 12.26 | 1163 | +1.1 | 222.2 | 0.0 | 188.6 | +0.1 | 65.1 | 1.829 | 1.705 | 1.380 | 1.747 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | low-boom | 8.240 | 15.7 | 30.05 | 11.44 / 12.33 | 1171 | +1.9 | 225.9 | +1.7 | 191.6 | +1.7 | 63.9 | 1.807 | 1.685 | 1.363 | 1.726 | −28…95° (−28…95°) | 10.6 | 10 pcs, 3 layers, 330 mm | 56.6 / 61.4 / 63.0 |
   | swap-pusher | 7.998 | 18.6 | 30.44 | 11.69 / 12.15 | 1102 | −4.1 | 218.1 | −1.8 | 184.3 | −2.1 | 67.4 | 1.862 | 1.760 | 1.424 | 1.777 | −10…100° (−10…100°) | 10.2 | 11 pcs, 2 layers, 344 mm | 56.4 / 61.5 / 63.1 |
   | tailboom-bars | 8.144 | 15.3 | 30.05 | 11.31 / 12.26 | 1141 | −0.8 | 222.4 | +0.1 | 188.4 | 0.0 | 65.4 | 1.828 | 1.705 | 1.379 | 1.746 | −15…100° (−15…100°) | 13.2 | 11 pcs, 2 layers, 344 mm | 55.5 / 60.4 / 62.1 |
   | collective-shaft | 8.373 | 15.4 | 30.05 | 11.44 / 12.43 | 1261 | +9.7 | 231.7 | +4.3 | 197.6 | +4.9 | 60.9 | 1.778 | 1.649 | 1.334 | 1.702 | −15…100° (−15…100°) | 13.1 | 10 pcs, 3 layers, 342 mm | 55.4 / 60.3 / 62.0 |
   | ref-asbuilt | 8.143 | 15.3 | 30.05 | 11.31 / 12.26 | 1150 | 0.0 | 222.2 | 0.0 | 188.3 | 0.0 | 65.3 | 1.829 | 1.705 | 1.380 | 1.746 | −15…100° (−20…100°) | −1.4 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | outer-wing-tilt | 8.495 | 15.3 | 30.05 | 11.81 / 12.52 | 1223 | +6.3 | 228.1 | +2.7 | 194.1 | +3.1 | 62.5 | 1.753 | 1.634 | 1.322 | 1.676 | −15…100° (−15…100°) | 13.2 | 10 pcs, 4 layers, 417 mm | 55.1 / 60.0 / 61.7 |
   | wide-booms-cs110 | 8.212 | 17.8 | 29.96 | 11.25 / 12.19 | 1164 | +1.2 | 223.4 | +0.6 | 189.5 | +0.6 | 64.8 | 1.813 | 1.691 | 1.368 | 1.732 | −15…100° (−15…100°) | 13.2 | 10 pcs, 4 layers, 506 mm | 55.6 / 60.5 / 68.5 |
   | short-pods-16x10 | 8.081 | 15.5 | 30.05 | 11.25 / 12.21 | 1152 | +0.2 | 221.5 | −0.3 | 187.9 | −0.2 | 65.5 | 1.843 | 1.566 | 1.267 | 1.760 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | prop-18x11-x070 | 8.154 | 14.8 | 30.05 | 11.38 / 12.26 | 1094 | −4.8 | 226.2 | +1.8 | 190.4 | +1.1 | 65.1 | 1.977 | 1.775 | 1.363 | 1.890 | −14…100° (−14…100°) | 10.7 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | canted-lift-5 | 8.143 | 15.3 | 30.05 | 11.31 / 12.26 | 1153 | +0.3 | 222.2 | 0.0 | 188.4 | 0.0 | 65.3 | 1.829 | 1.705 | 1.380 | 1.746 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | canted-lift-8 | 8.143 | 15.3 | 30.05 | 11.31 / 12.26 | 1158 | +0.7 | 222.2 | 0.0 | 188.5 | +0.1 | 65.2 | 1.829 | 1.705 | 1.380 | 1.747 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | canted-lift-12 | 8.143 | 15.3 | 30.05 | 11.31 / 12.26 | 1169 | +1.7 | 222.2 | 0.0 | 188.7 | +0.2 | 65.0 | 1.829 | 1.705 | 1.380 | 1.747 | −15…100° (−15…100°) | 13.2 | 10 pcs, 2 layers, 270 mm | 55.6 / 60.5 / 62.1 |
   | swap-pusher-b | 8.040 | 19.1 | 30.05 | 11.75 / 12.18 | 1118 | −2.8 | 218.9 | −1.5 | 185.2 | −1.7 | 66.9 | 1.852 | 1.652 | 1.337 | 1.768 | −10…100° (−10…100°) | 21.5 | 11 pcs, 2 layers, 344 mm | 56.4 / 61.9 / 63.2 |

   **Changes against Appendix A** (the review rows where they exist) and D1 item 10:

   - **swap-pusher:**
     - MTOW 7.998 kg (A 8.114). This comes from the tube credit −0.070 kg and the harness −0.042 kg.
     - Hover −4.1 % (A −2.1 %, D1 −2.2 %), cruise −1.8 % (A −1.4 %), mission −2.1 % (A −1.5 %).
     - V_s 11.69 m/s (A 12.06).
     - CG 30.44 % MAC (F2 fallback), SM 18.6 % (A 19.0).
     - Part of its advantage is now an E11 *mass* credit, not aerodynamics. The decomposition against tailboom-bars (same tail, no credit) separates the two.
   - **collective-shaft:**
     - MTOW 8.373 kg (A review 8.254).
     - Hover +9.7 % (A review +5.0 %, D1 +7.4 %), cruise +4.3 % (A +2.9 %), mission +4.9 % (A +3.2 %).
     - The causes are the shaft re-size (item 3) and the hover download already booked in D1.
     - It is now outside the plan's "+5.0 % + ≤ 2.7 %" hover bound (§2.2 #10). The excess is structural mass that the pre-registered E5 wind-up check requires.
   - **wide-booms and long-front-arm hover Δ change sign:**
     - wide-booms +0.7 % (A −0.1 %), long-front-arm +0.5 % (A −0.3 %).
     - Their E11 harness (+0.044 / +0.029 kg) and the #3 tube step (+0.011 kg) are now booked.
     - Cruise and mission are within +0.3 %, so ties are expected.
   - **wingtip-tilt:** MTOW 8.553 kg, hover +7.4 %, cruise +2.9 %. This matches the A review row (8.554, +7.4 %, +2.6 %). The E11 wing factor 1.115 (lower) and the E11 harness +0.125 kg (higher) nearly cancel.
   - **short-pods:** hover −5.3 % (A −5.0 %), MTOW 8.091 kg (A 8.129). This comes from the tube and harness credits.
   - **low-boom:** MTOW 8.240 kg, hover +1.9 %. This matches the A review row (8.228, +1.7 %).
   - **tailboom-bars:** hover −0.8 % (A −0.5 %), from its E11 harness credit (−0.015 kg; shorter servo runs to the central tail).
   - **Absolute values:**
     - T/W is about 0.07 lower for every design than in screening (post-fix tree, as in D1).
     - Ref hover is 1150 W (A 1123 W, segmented, pre-fix copy).
   - **Static tip-over angles:** F8 keeps the footprint, so a design whose CG sits higher gets slightly smaller angles than the reference:
     - wingtip-tilt −0.6°;
     - collective-shaft −0.2°;
     - tailboom-bars −0.1°.

     This is an outcome, reported and not corrected. swap-pusher, low-boom and underslung-lift are ≥ ref.
   - **All designs** have hover and cruise trims feasible, endurance complete, packaging ok, transport ok and E4 strike-free inside the flown range. ref-asbuilt is the exception by design: −1.4 mm at −20°.

8. **Flown check on the frozen designs (pre-study, not study data).** Each primary design flew the validation transition test with realistic sensors, seed 0, single process (scratch `fly.mjs` → `validate.js runCase`), in calm air and in a 6.5 m/s crosswind (`wind90`).
   - **Calm:** all 11 PASS.
   - **wind90:** all 11 complete the mission without a crash or abort, with status DOMAIN. The only failing check is `rotor-vrs`, a model-domain flag. The reference preset and osprey, quadplane, tilt-tri and tilt-quad show the same wind90 DOMAIN status in the validation matrix.
   - **Strike and contact exposure (E4 logging) are 0 in every run.** The minimum flown tilt equals each design's clip (−15 / −14 / −28 / −10°), so the clip is used and respected.
   - **swap-pusher:**
     - It uses its −10° back-tilt and completes the calm back transition in 6.8 s (ref 7.3 s).
     - Its back-transition altitude loss is 0.62 m (ref 0.24 m; limit 3 m). This is the largest of the 11 and consistent with less braking authority. To watch in G5 and G6.
   - **collective-shaft:** 26.2 Wh calm (ref 24.1 Wh), the highest, consistent with item 7.
   - These flights ran on the final frozen registry (an earlier pass, one fixed-point iteration before, gave the same statuses).

9. **Structures engineer's interpretations (structures.md §13, D-E11-1…12),** accepted as method choices within §5:
   - D-E11-1: the wing re-size includes the shear web and the D-box skin.
   - D-E11-2: wingFactor uses the design's own areal mass.
   - D-E11-3: rubric criterion 7 uses a linear anchor because the reference exceeds 7.5 min.
   - D-E11-4: criterion 9(b) uses the hover-pose ground clearance.
   - D-E11-5: servo and signal runs use 0.012 kg/m, not 0.06.
   - D-E11-6: the LC6 gyroscopic term is reported both as the plan's sum and as its resolved hinge component.
   - D-E11-7: LC4 uses maximum static thrust.
   - D-E11-8: LC5b wing loads are reacted at the centreline.
   - D-E11-9: shaft catalogue rule (item 3).
   - D-E11-10: tube hook (item 1).
   - D-E11-11: mode checks cover the rotor-carrying members and the wing only.
   - D-E11-12: the LC6 sim side uses one calm transition per design until the campaign's 99.9th percentile exists. The structures report was regenerated on the frozen registry with re-flown hinge flights (`node scripts/structures.js --flights`).

10. **Campaign implementation (`scripts/placement-campaign.js`, `src/analysis/campaign.js`) against §4:**
    1. G8 has 87 runs per design (plan 81). There are 465–470 flown runs per primary design (plan ≈ 494).
    2. Cut 3 is adapted to the campaign's 3 G9 headings; 0° and 90° are kept.
    3. G11's joint registry draws are dropped: they are defined only on the 3-design plan.
    4. wingtip-tilt-fin (WT-5) is not run, because it has no registry entry. WT-5 is therefore untested.
    5. The clip-0 sensitivity is now a real comparison, since the primary flies −10° (item 2).
    6. The uncertainty cost is measured at 1.6–2.6 core-s per design-draw (plan 0.73). The estimate now uses 2.5 s: ≈ 5.1 core-h, inside the §4.7 budget.
    7. **short-pods' tilt propeller (18×11) draws its propeller-model uncertainty independently of the reference's 16×10.** That follows the §4.5 per-component scope, and it widens short-pods' paired intervals by 3–6 points on the cruise Δ. The short-pods-16x10 sensitivity isolates the geometry. **Not changed here:** a shared "propeller family" key would be a change to §4.5. It needs a lead decision before the uncertainty runs.
    8. The result-cache tag hashes the code that campaign.js and validate.js import, plus the run functions. UI and structures edits do not invalidate it.
    9. The reports show the E11 as-built governing MoS (negative for the ref and most variants) and the rubric total (ref = 50 by construction).

11. **Simulator logging fix (no dynamics change).** Servo-jam faults now log the jam position: `jamPosDeg` / `offsetDeg` in the run summary and `jamDeg` in the event. G14's per-jam analysis needs it.
    - `validate.js` on the 7 presets (calm, wind90, gust; seed 0) is bit-identical to the main tree's `mission-matrix.json` (7006 values).
    - `physics-metrics.js all --fly` is identical (245 values).

12. **Known limitation kept:**
    - The static prop-clearance check (`derived.propClearance`, ≥ 15 mm in the hover and cruise poses) does not include gear legs.
    - The E4 tilt sweep (≥ 10 mm), which does include them, is the binding check, and every design passes it inside its flown range.
    - swap-pusher's hover-pose disc-to-leg clearance is 10.8 mm. It would fail the 15 mm static threshold if legs were included.
    - Left unchanged so that the 7 presets build exactly as before.

---

### D3. Lead decisions before the study flights (2026-12-24, pre-flight)

1. **short-pods propeller uncertainty (D2 item 10.7): no change to §4.5.** The registry already splits the propeller inputs into two parts:
   - the BEMT model-form inputs (`prop.bemtHover`, `prop.bemtCruise`), scope `shared`, which take one draw value for all 11 designs, the 18×11 included;
   - the blade-shape inputs (`prop.typeHover`, `prop.typeCruise`), scope `component`, with one draw per prop type.

   The second part is the error of the generic blade geometry for one specific product. It differs between two different propellers. So the 3–6 point wider short-pods cruise interval is real uncertainty about the 18×11 choice, not noise between the designs. A shared "propeller family" key would understate it.

   The report separates the geometry effect from the prop effect with the `short-pods-16x10` sensitivity (same prop as the reference, so only the shared draws act).
2. **Run order.**
   1. The calibration step (§4.7) runs first. Any cut it requires is recorded here before any variant flies.
   2. The full campaign follows.
   3. The paired uncertainty run (scope `placement`, 512 draws, seed 26) runs next to it on spare cores.

   The code is committed on branch `placement-study` before the first study flight. That commit is the frozen pre-flight state.
3. **Calibration result (§4.7): no cuts.** The reference's G8 group flew 93 runs at 10.3 s per run, 0.0900 core-s per simulated second. That is 1.04× the static estimator, with load average 2.9.
   - Projection: 16.9 core-h of runs, plus 5.1 core-h for the uncertainty run, plus 0.1 for structures, gives **22.1 core-h**. The budget is 33 core-h.
   - The full campaign runs with `--cuts none`: 5,846 runs, of which 5,409 are flown (`docs/placement-study/campaign/calibration.json`).

### D4. Lead decisions on rule clarifications and tooling, before any final verdict was read (2026-12-24, during the study flights)

Recorded while the campaign was still flying (about 4,700 of 5,652 runs done, no `summary.json` yet). Partial cache data were used only to test the tooling, and no flown result was read to make these decisions. Items 1–8 settle ambiguities that the independent re-implementation of §4.4 (`scripts/placement-verdicts.js`) and its adversarial review found between this plan's text and the frozen generator (`src/analysis/campaign.js`). Each item applies to both tools, so `summary.json` and `results/verdicts.json` agree.

1. **G8 aggregation bug (tooling, aggregation only; no run re-flown).**
   - The fault: `aggregatePlacement` handed `placementPrimary` the de-duplicated run list, in which a run key shared by two groups is filed under its first group only. The same applied to the ref-asbuilt G8/G9/G12/G6/G5 link rows in `placementSensitivities`.
   - The effect: the G8 envelope lost its calm cells (filed under G2) and its 6.5 m/s 90° cells (filed under G1), 66 cells in all, so the envelope read null.
   - The fix: group-filtered selections now use a per-group list (`expandPlacementByGroup`). Strike counts stay on the unique list.
   - Results are re-aggregated from the run cache. The executors and the cache tag are unchanged.
2. **"Inconclusive" vs "tie" precedence.** §4.4 does not say which applies when both trigger. Decision: "inconclusive" takes precedence, **except** when both |Δ| and |nominal Δ| are below the 1 % floor. That case is a tie: the frozen generator's `bothTiny` rule, and both readings say no difference can be resolved. The rows where this exemption applies are listed in `results/verdicts.md`, so the literal reading can be checked too.
3. **An interval that excludes zero on the opposite side of the flown Δ is "inconclusive"** (the generator's rule; §4.4 is silent). With the final `uncertainty.json` this cannot change a verdict once the 1-point test has run.
4. **G14 two-row agreement (§4.3) applies to a "better" only, as written.** The generator also downgraded a "worse" to "tie" when the tilt-servo counts differ. It no longer does, because downgrading a penalty is not conservative. The exposure row is always shown next to the rate row.
5. **Envelopes with a missing grid wind or direction are "n/a (incomplete)"** in both tools, not read off a truncated grid. A complete campaign is not expected to have any.
6. **Requirements (§4.4)** are the static/trim SKY3 statuses of each design (`P0` `reqFail` vs the reference's). Requirement checks made during flown runs are reported for information only.
7. **Energy means include every completed flown run** (including invalid, limit-violation and model-domain runs), as in the three-design campaign. The counts of each kind are reported next to every energy row.
8. **Hypothesis size (§4.4 "a size is met when…").** A stated bound such as WB-3's "|Δ| < 1 %" is checked on the measured Δ as well as on the rule's class. A tie whose |Δ| is ≥ 1 % only because its interval includes zero does not meet such a size.
9. **Skid-gear drag.** The 0.0025 m² gear CdA that every design uses is a *faired-leg* budget: the drawn legs are about 0.0121 m² unfaired, four bare 10 mm legs about 0.005 m². Placement deltas are paired against the same budget, so most of it cancels. `results/gear-sensitivity.md` (steady-state trim at 0.0025 and 0.005 m², no flights) is the bounding check on the cruise, mission and endurance verdicts. Hover power does not depend on gear drag in this model.
10. **Structures interpretation and tooling** (E11; details and tests in `structures.md` §deviations).
    - **D-E11-13:** the §5.3 comparative whirl criterion V_wf < 0.75 V_wf,ref is implemented next to the absolute one.
    - **D-E11-14:** information-only rpm-band rows (transition/cruise trims, spin-down crossings). These are not flags.
    - **D-E11-15:** flag robustness is tracked for the deflection, twist and wind-up flags. The cross-shaft LC1 rotor download uses the R/2 lever arm.
    - **D-E11-16:** the hinge-servo basis is the flown 99.9th-percentile moment, against the rated and the hinge-referred (rated × η) torque, both shown. The analytic plan sum is a comparison only.
    - **D-E11-17:** the wing shear web uses the non-concurrent shear/torque envelope (conservative).
    - **D-E11-18:** structural orderings use the strict sign test of §4.4. A |Δ| < 2 % is marked for information only; it is not a tie.
    - **Rubric criterion 9(c)** uses the builder's strike-free back-tilt range as §5.6 defines it. This changes only ref-asbuilt.
11. **Flown-loads basis (marked post-hoc).** §5.1 LC6 says "all flown runs". The flown-loads tool also gives the basis without group S (the sensitivity/model-form runs, swirl-on among them). That variant was prompted by a partial-data quality check, so it is marked post-hoc. Both bases are reported, and the literal one (all flown runs) decides.
12. **Factual notes on the frozen campaign.**
    - Seeds as flown: G7, G9 and G12 on [0, 5], G6 on seed 0 (its plans compose basis flights; each variant flies a verification of the reference plan). Other flown groups use [0, 5, 9]. §4.1's "every flown group [0, 5, 9]" was not what the frozen pre-flight code listed. The report states the seeds as flown.
    - The S-group 0° clip sensitivity has 11 unique runs, not D2's "12".
    - `summarizePlacement` drops non-finite draws rather than counting them on the worse side. This has no effect, because all 512 draws are finite for every design. The code is unchanged because it is in the run closure.
    - When G5 is not flown at V_d, Wh/km falls back to the G5 trim sweep and then the P0 cruise power. This is not exercised.
13. **Figures** (tooling). Wing saddles and tilt posts are drawn by the UI mesh rule; they are not builder parts. The strike clearance curve is the minimum over [δ, 0] and stops at contact. `uncertainty-deltas-secondary.svg` (cold endurance, T/W, balanced T/W, MTOW) was added.

### D5. Lead decisions after the final results were read (2026-12-25, post-hoc)

Every item below was decided **after** the final verdicts, the performance analysis and the flown-load structures results were read, so each one is post-hoc. None changes a pre-registered decision rule, a D4 item or a primary verdict.

1. **E10 swirl defect: fix it; re-fly only the swirl-on cells.**
   - *Finding.* All 32 flown E10 swirl-on runs (group S) were non-physical: only 8 passed, peaks reached 3,947 g at the physics step, attitude reached 109°, and hinge moments reached 3,679 N·m. The same cells with swirl off all pass.
   - *Cause: an implementation defect, not the E10 definition.* `swirlCoef` in `src/physics/rotor.js` normalised by the axial inflow V·a + v_i instead of the free-stream U = V + 2v_i that §3.1 E10 fixes. When a lift rotor in edgewise flow spins up during the back transition, V·a = 0 and v_i → 0, so the swirl velocity diverged (5,595 m/s at the rotor and 1,535 m/s at the fin in the reproduced reference run). The definition as written is bounded.
   - *Fix.* The definition as written, with a regression test (`tests/swirl-transition.test.js`). For axial, non-descending inflow it is identical to the old expression. The browser had the same divergence when the option was switched on; the fixed bundle flies the transition test normally.
   - *Re-fly policy.* The fix changes the code-closure cache tag, so every cached key changes. Re-flying all 5,849 runs (about 6 h) would reproduce the swirl-off records exactly. Instead:
     - every changed line runs only with `aero.slipstreamSwirl` on (a code-path proof, reviewed independently);
     - swirl-off cells re-flown with the fixed code are bit-identical to the campaign records (13 cells before this decision; a further stratified sample is checked when the fix is applied);
     - so the swirl-off records are carried over to the new tag with explicit provenance, and only the swirl-on cells (32 flown, 12 trims) are flown again.
   - Any mismatch in the sample stops the carry-over and the whole campaign is re-flown.
2. **D4 item 11 hinge basis: the pre-registered basis stands; proposal P1 is withdrawn.** With the fixed swirl runs, the deciding basis (all flown runs, group S kept) and the information basis (without S) give the same bigger-servo answer for every tilt servo. The results are 9 of 11 designs against the hinge-referred torque and 7 of 11 against the rated torque, with percentiles within 0.01 N·m. Leaving out group S is no longer needed, so the literal §5.1 LC6 basis decides as registered. The pre-fix numbers (16–2,088 N·m, "11 of 11") are reported once as a superseded artefact of the defect.
3. **Two-sided hypothesis SW-5.** SW-5 predicts no direction, so a direction cannot confirm or refute it. It is reported as "two-sided: findings reported" and counted as **inconclusive** in the tallies, which matches the independent tool. The decided calm back-transition row (swap-pusher altitude loss 0.586 vs 0.319 m, worse) is reported as a finding.
4. **§4.6 composite.**
   - The rule's conditions were met. The two compatible composites (swap-pusher + underslung-lift, and short-pods + underslung-lift) were flown on fresh seeds [1, 6, 11], with the reference re-flown on the same seeds.
   - They are reported as **exploratory** and never scored. They appear in no verdict file and no scorecard. Their records, their registry entries and the analysis script are kept in the repository for traceability.
   - Process note: the composite flights used 3 worker processes, where the lead had asked for 2. This has no effect on results.
5. **Structures proposals P2 and P3: not adopted.**
   - P2: the flown one-pod bound on cross-shaft wind-up treats a common-mode moment as differential, so it is not a valid check. The analytic E5 check stays. The action is to measure the shaft's GJ and backlash, or to log the differential moment.
   - P3: re-sizing from flown peaks is not in §5. Touchdowns faster than 1.5 m/s get a hard-landing inspection rule instead. The one flown load factor above LC2 (swap-pusher, 6.58 g, a G10 run with model-domain status) is reported against the wing-root allowable.
6. **Analysis scripts in the repository.** The performance analysis (`results/performance.*`, `results/hypotheses.*`, `figures/performance-*.svg`) was first generated by scratch scripts. They are moved into the repository with repository-relative paths so that the outputs can be regenerated, and they are regenerated after item 1.

### D6. Lead decisions after the adversarial review of the E10 fix (2026-12-25, post-hoc)

Every item below was decided after the D5 fix, its carry-over and the regenerated outputs were reviewed, so each one is post-hoc. None changes a pre-registered decision rule, a D4 item, a primary verdict or a hypothesis tally.

1. **Fold-blend bound on the E10 swirl: adopt the review's fix.**
   - *Finding.* The review swept 300,800 rotor states (3 rotor types, Ω 0.5–800 rad/s, V 0–36 m/s, inflow angle 0–180°, ground distance down to 0.3 R). With the D5 fix, the swirl stays below the free-stream U = V + 2v_i in every state but one corner: a folding tilt prop (16×10, 18×11) below its fold speed in almost no inflow (Ω 8–16 rad/s, V ≈ 0.01 m/s). There the swirl reached 3.43 × U, at most 0.37 m/s.
   - *Cause.* The fold blend scales the unfolded torque Q and induced velocity v_i by the same factor u = 1 − e. The swirl coefficient therefore keeps the unfolded ratio Q/v_i while U shrinks with u, so the swirl grows as 1/u relative to its slipstream.
   - *Fix.* For a folding prop, `swirlCoef` uses the unfolded v_i/u. The result is a blend of the unfolded rotor (weight u) and a folded rotor that carries no swirl. The fold fraction is passed to the swirl state inside the existing `aero.slipstreamSwirl` guards. The regression test is `tests/swirl-fold.test.js`. With the fix, the worst ratio over the whole grid is 0.937.
   - *Effect on the study.* None expected. The fold never engaged in a flown swirl-on cell, and the review re-flew all 43 swirl-on records with the fix bit-identical.
   - *Re-fly policy* (as D5 item 1).
     - The fix changes the code-closure cache tag.
     - Every changed executable line runs only with swirl on, so the swirl-off records are carried over again. They are carried directly from the originally flown tag `placement-1-9808d15b1863-10d0fb22`, with provenance.
     - The 43 swirl-on records are flown again under the new tag. If any of them differs from the D5 re-fly, the new records are used and every changed row is reported.
     - The intermediate D5 tag `placement-1-242c3ad855c7-10d0fb22` is recorded in `results/swirl-fix.md`.
2. **Count correction to D5 item 1.** The swirl-on cells are 32 flown runs and **11** trims (43 records). The twelfth group-S trim is the swirl-off `outer-wing-tilt` baseline, which was carried over. D5 item 1's "12 trims" is wrong by one; no data change.
3. **The reason SW-5 is inconclusive (clarifies D5 item 3).**
   - The counting rule, as the verdict tool implements it under §3.4 and D4 item 8: a two-sided item is confirmed by any decided class when every deciding row is decided. It is inconclusive when a deciding row is not established.
   - SW-5's row "G8 6.5 m/s back-transition altitude loss" is not established (model domain), so SW-5 is inconclusive. SP-4 and LA-4, whose rows are all decided, are confirmed.
   - D5 item 3's reason ("a direction cannot confirm or refute it") is withdrawn because it would wrongly apply to SP-4 and LA-4 as well. The tally stays 42 confirmed, 11 refuted, 3 inconclusive, and SW-5 is still reported as "two-sided: findings reported".
4. **Structures reporting.**
   - (a) The `manufacturability.json` schema change (`flown.decidingClass` replaced by `basesAgree`, `basisRule` and `fittedRatedNm`) is accepted. It is reporting only, and no verdict reads it.
   - (b) A hinge basis that leaves out crashed runs is **not adopted**. It would depart from the D4 item 11 basis and hide the loads of flights that go wrong. That 25 of the 42 runs setting the servo 99.9th percentiles crashed is reported as a limitation, and the no-crash numbers are shown as information only.

## Review changes (adversarial review, 2026-12-23, before any study flight)

A pre-review copy was kept as a scratch file outside the repository. All checks were run on a copied tree (`review/snap`, `review/snapx`); nothing in the repository was changed except this file.

1. **Header:** review summary paragraph added.
2. **§1.3:** flown tilt check added. The reference drives its front tilt servos to −20° in every back transition (4.7 s past contact in calm air) and at touchdown. The strike is operational, not only geometric.
3. **§2.2 #1:** rotation sense checked (inboard-up is correct). Geometry added: D/b 0.16, disc about 1.7 D ahead of the LE. Stated that the effect is not in the base model. Hypotheses updated to include the harness stand-in and a *symmetric* swirl sensitivity.
4. **§2.2 #2:** the claim that the rear discs "leave the fuselage wake region" was removed (not modelled, and no such wake exists in hover). The disc-to-fuselage gap is now stated as unmodelled and unscored. The SM rise is not counted as a benefit.
5. **§2.2 #4:** relabelled from P+M to **M**. Its hover gain comes from the forced 18x11 prop. P verdicts are prop-attributed via the decomposition (F1).
6. **§2.2 #7:** rationale rewritten. A software clip removes the strike for free, so #7 is now justified by the size of its strike-free range and its geometric margin. Its costs (saddles, posts, transport layer) are booked.
7. **§2.2 #8:** mechanism corrected. In the model the saving is tractor-slipstream scrubbing plus a lift-share shift, not pusher efficiency. SW-7 rubric hypothesis added.
8. **§2.2 #10:** marked contestable. Hypotheses updated with the mass stand-in and the shaft download bound. CS-6 rubric hypothesis added as the test of its selection reason.
9. **§2.2 criteria line and "Buildable now":** counts updated (5 P / 3 M / 2 both). Stand-ins listed. The `allocate:false` approximation noted as pessimistic (it also removes collective tilt).
10. **§2.4:**
    - E4 adds contact angles, `strikeFreeRange` and contact counts.
    - E5 specified in full: collective column, crossShaft fields, mass list, E1 drag body with z-CdA, wind-up check, routing.
    - E10 definition fixed (circulation shape, torque scaling, contraction, cross-check, literature) and applied to the reference and all tractor designs.
    - E11 extended to every design (sizing, harness, whirl formula).
    - E12: the E1 coefficient stays shared, and the F7 clip is added.
11. **§3.1:**
    - F7 clip stated for every design.
    - #1 harness stand-in added (+0.088 kg).
    - #7: rear motors at z −0.01, plus saddle mass, drag and tilt-post stand-ins.
    - #10 mass stand-in itemised (+0.104 kg net) and shaft download bounded.
    - Battery positions updated.
12. **§3.2:**
    - F1: #4 prop attribution.
    - F5: gains are inertia-normalised bandwidths.
    - F6: rule for scaling the transition speeds if V_s moves > 3 %.
    - **F7 rewritten:** every design flies its E4 strike-free range; `ref-asbuilt` becomes a link sensitivity.
    - F9: stand-ins, negligible items, harness-length mass.
    - F10: symmetric swirl, plus a list of model omissions with their bias direction.
    - **New F11:** uniform spar, joint and tube re-sizing.
13. **§3.4:** hypotheses re-based on the stand-in screens and the new tiers:
    - WT-1 symmetric-swirl wording, WT-2 +7.4 %, WT-5 fin sensitivity, WT-6 0.77 g;
    - SP-1 prop-attributed, SP-2 small worse, SP-5 −14° clip, new SP-7;
    - UL-1 on the 1 % floor; CL-2 small worse;
    - LB-1…LB-6 rewritten;
    - SW-1 mechanism and wake-loss condition, new SW-7;
    - CS-2 +5.0 % / +3.2 %, CS-4 rate-weighted, new CS-6.
14. **§4.1:** common random numbers are exact for wind and navigation but only approximate for sensor noise (shared stream).
15. **§4.2:**
    - `ref-clip` replaced by `ref-asbuilt`;
    - swirl sensitivity made symmetric;
    - `wingtip-tilt-fin` added;
    - sensitivity run count ≈ 290;
    - primary strike and contact counts must be 0.
16. **§4.3:** strike metric redefined. "Reading G14" added (per-jam vs rate-weighted).
17. **§4.4:**
    - energy tiers now have a 1 % tie floor, an explicit Δ definition (flown CRN mean) and an "inconclusive" rule for flown/analytic disagreement;
    - strike exposure removed from the pass-rate list;
    - envelope rule aligned with `campaign.js` `decideEnvelope`;
    - structures ordering must survive the material (±20 %), servo / hinge stiffness (±50 %) and D-box GJ (±50 %) perturbations.
18. **§4.5:**
    - E1 download coefficient moved from per-variant to a shared draw;
    - swirl moved out of the primary uncertainty run;
    - stand-in drag and harness-mass factors added;
    - the #5 inverted-mount item removed (not booked).
19. **§4.7:** CPU budget re-based on measured speed (≈ 9× real time on the current tree, not 16×): ≈ 27 core-h, ≈ 2.45 core-h per variant, ≈ 9 h wall on 3 workers. A calibration step was added before any variant flies.
20. **§5.2–5.4:**
    - #7 post geometry corrected (hub 130 mm vs 80 mm);
    - re-sizing applied to all designs;
    - **whirl screen fixed as a formula**, with K structural-only and the servo-in-series value reported as a common caveat (it drives every design to about 12 m/s);
    - comparative flag added (V_wf < 0.75 V_wf,ref);
    - §5.4 now covers all designs.
21. **§5.6:**
    - criterion 5 routing rule fixed;
    - criterion 7 step-generation rules fixed;
    - criterion 9 anchors made linear and F7-consistent (disc beyond nose / tip, ground clearance per 50 mm, strike-free back-tilt per degree, Σ m·L, crash-exposed mechanisms). This removes the 150 mm threshold that sat exactly at #5's clearance.
22. **§7:** limitations, deliverables and work order updated (stand-ins, F7 finding, calibration step).
23. **Appendix A:**
    - review rows added for #1 + harness, #7 + stand-ins and #10 + mass;
    - tables added for strike and contact angles, the flown tilt check, the #8 cruise decomposition, the stopped-rotor estimate and the swirl cross-check.

**Spot re-runs that reproduced the plan exactly:** ref, low-boom, collective-shaft, swap-pusher and tailboom-bars (Appendix A); `--list` 532 runs / 1:10:18 for tilt-2p2.

