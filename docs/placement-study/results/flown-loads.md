# Placement study: flown loads against the E11 structural limit cases

> **PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27).** Simulator loads, not hardware loads.

Source: docs/placement-study/campaign/results.jsonl. structures.json e11-3. Coverage: 5123 flown runs with metrics in the load basis (5123 with servo loads) of 5849 records, 11 designs; by group G1 99, G10 264, G11 539, G12 1056, G14 495, G2 165, G5 132, G6 52, G7 220, G8 957, G9 1144. Group S (289 runs: sensitivities incl. model-form changes) is kept in the deciding hinge basis of §1 and in the "group kept" columns, and left out of the other statistics (§5 lists it).

## 1. Tilt-servo verdict: flown 99.9th-percentile hinge moment (LC6, SKY3-003, FoS 1.5)

PLAN D4 items 10–11: the basis is the flown 99.9th percentile of the per-run peak hinge moment M, checked against the hinge-referred torque (rated × the linkage efficiency 0.9 of the sim servo model) and against the bare rated torque, both shown. **Deciding basis: all flown runs** (§5.1 "over all flown runs", group S kept). **Information basis (post-hoc): without group S.** MoS = torque / (1.5 M) − 1. "Rated needed" is the catalogue rated torque at which MoS = 0: 1.5 M ÷ 0.9 against the hinge-referred torque, 1.5 M against the rated torque. A shared servo (`collective-shaft`) logs the sum over both pods.

| design | servo | rated / hinge-referred N·m | deciding: runs, 99.9th N·m | deciding MoS (hinge-ref. / rated) | deciding rated needed N·m (hinge-ref. / rated) | information: runs, 99.9th N·m | information MoS (hinge-ref. / rated) | information rated needed N·m (hinge-ref. / rated) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | tilt-tilt-R | 3.43 / 3.09 | 477, 2.55 | −0.19 / −0.10 | 4.26 / 3.83 | 473, 2.55 | −0.19 / −0.10 | 4.26 / 3.83 |
| ref | tilt-tilt-L | 3.43 / 3.09 | 477, 2.07 | −0.01 / +0.10 | 3.45 / 3.11 | 473, 2.07 | −0.01 / +0.10 | 3.46 / 3.11 |
| `wingtip-tilt` | tilt-tilt-R | 3.43 / 3.09 | 469, 3.66 | −0.44 / −0.37 | 6.10 / 5.49 | 465, 3.66 | −0.44 / −0.38 | 6.10 / 5.49 |
| `wingtip-tilt` | tilt-tilt-L | 3.43 / 3.09 | 469, 3.89 | −0.47 / −0.41 | 6.48 / 5.83 | 465, 3.89 | −0.47 / −0.41 | 6.49 / 5.84 |
| `wide-booms` | tilt-tilt-R | 3.43 / 3.09 | 468, 2.46 | −0.16 / −0.07 | 4.09 / 3.68 | 465, 2.46 | −0.16 / −0.07 | 4.09 / 3.68 |
| `wide-booms` | tilt-tilt-L | 3.43 / 3.09 | 468, 2.67 | −0.23 / −0.14 | 4.45 / 4.01 | 465, 2.68 | −0.23 / −0.15 | 4.46 / 4.01 |
| `long-front-arm` | tilt-tilt-R | 3.43 / 3.09 | 468, 2.45 | −0.16 / −0.07 | 4.08 / 3.67 | 465, 2.45 | −0.16 / −0.07 | 4.08 / 3.67 |
| `long-front-arm` | tilt-tilt-L | 3.43 / 3.09 | 468, 1.91 | +0.08 / +0.20 | 3.18 / 2.86 | 465, 1.91 | +0.08 / +0.20 | 3.18 / 2.86 |
| `short-pods` | tilt-tilt-R | 3.43 / 3.09 | 468, 2.13 | −0.04 / +0.07 | 3.55 / 3.20 | 465, 2.13 | −0.04 / +0.07 | 3.56 / 3.20 |
| `short-pods` | tilt-tilt-L | 3.43 / 3.09 | 468, 2.53 | −0.19 / −0.10 | 4.22 / 3.80 | 465, 2.53 | −0.19 / −0.10 | 4.22 / 3.80 |
| `underslung-lift` | tilt-tilt-R | 3.43 / 3.09 | 468, 2.18 | −0.06 / +0.05 | 3.63 / 3.27 | 465, 2.18 | −0.06 / +0.05 | 3.63 / 3.27 |
| `underslung-lift` | tilt-tilt-L | 3.43 / 3.09 | 468, 1.95 | +0.06 / +0.17 | 3.25 / 2.93 | 465, 1.95 | +0.06 / +0.17 | 3.25 / 2.93 |
| `canted-lift` | tilt-tilt-R | 3.43 / 3.09 | 468, 1.95 | +0.05 / +0.17 | 3.25 / 2.93 | 465, 1.95 | +0.05 / +0.17 | 3.25 / 2.93 |
| `canted-lift` | tilt-tilt-L | 3.43 / 3.09 | 468, 1.76 | +0.17 / +0.30 | 2.94 / 2.65 | 465, 1.77 | +0.17 / +0.30 | 2.94 / 2.65 |
| `low-boom` | tilt-tilt-R | 3.43 / 3.09 | 468, 1.80 | +0.14 / +0.27 | 3.01 / 2.71 | 465, 1.80 | +0.14 / +0.27 | 3.01 / 2.71 |
| `low-boom` | tilt-tilt-L | 3.43 / 3.09 | 468, 2.04 | +0.01 / +0.12 | 3.40 / 3.06 | 465, 2.04 | +0.01 / +0.12 | 3.40 / 3.06 |
| `swap-pusher` | tilt-tilt-R | 3.43 / 3.09 | 489, 2.16 | −0.05 / +0.06 | 3.60 / 3.24 | 465, 2.16 | −0.05 / +0.06 | 3.60 / 3.24 |
| `swap-pusher` | tilt-tilt-L | 3.43 / 3.09 | 489, 2.20 | −0.07 / +0.04 | 3.67 / 3.31 | 465, 2.20 | −0.07 / +0.04 | 3.67 / 3.31 |
| `tailboom-bars` | tilt-tilt-R | 3.43 / 3.09 | 468, 2.93 | −0.30 / −0.22 | 4.89 / 4.40 | 465, 2.94 | −0.30 / −0.22 | 4.90 / 4.41 |
| `tailboom-bars` | tilt-tilt-L | 3.43 / 3.09 | 468, 2.01 | +0.03 / +0.14 | 3.34 / 3.01 | 465, 2.01 | +0.03 / +0.14 | 3.34 / 3.01 |
| `collective-shaft` | tilt-tilt (shared) | 6.86 / 6.17 | 468, 5.63 | −0.27 / −0.19 | 9.38 / 8.44 | 465, 5.64 | −0.27 / −0.19 | 9.40 / 8.46 |

| design | bigger tilt servo needed: deciding, vs hinge-referred | deciding, vs rated | information, vs hinge-referred | information, vs rated | servo margin (min MoS) deciding: hinge-ref. / rated | information: hinge-ref. / rated |
| --- | --- | --- | --- | --- | --- | --- |
| ref | **yes** | **yes** | **yes** | **yes** | −0.19 / −0.10 | −0.19 / −0.10 |
| `wingtip-tilt` | **yes** | **yes** | **yes** | **yes** | −0.47 / −0.41 | −0.47 / −0.41 |
| `wide-booms` | **yes** | **yes** | **yes** | **yes** | −0.23 / −0.14 | −0.23 / −0.15 |
| `long-front-arm` | **yes** | **yes** | **yes** | **yes** | −0.16 / −0.07 | −0.16 / −0.07 |
| `short-pods` | **yes** | **yes** | **yes** | **yes** | −0.19 / −0.10 | −0.19 / −0.10 |
| `underslung-lift` | **yes** | no | **yes** | no | −0.06 / +0.05 | −0.06 / +0.05 |
| `canted-lift` | no | no | no | no | +0.05 / +0.17 | +0.05 / +0.17 |
| `low-boom` | no | no | no | no | +0.01 / +0.12 | +0.01 / +0.12 |
| `swap-pusher` | **yes** | no | **yes** | no | −0.07 / +0.04 | −0.07 / +0.04 |
| `tailboom-bars` | **yes** | **yes** | **yes** | **yes** | −0.30 / −0.22 | −0.30 / −0.22 |
| `collective-shaft` | **yes** | **yes** | **yes** | **yes** | −0.27 / −0.19 | −0.27 / −0.19 |

**Verdict (deciding basis, SKY3-003).** Against the hinge-referred torque a bigger tilt servo is needed for ref, `wingtip-tilt`, `wide-booms`, `long-front-arm`, `short-pods`, `underslung-lift`, `swap-pusher`, `tailboom-bars`, `collective-shaft` (passes: `canted-lift`, `low-boom`); against the bare rated torque for ref, `wingtip-tilt`, `wide-booms`, `long-front-arm`, `short-pods`, `tailboom-bars`, `collective-shaft` (passes: `underslung-lift`, `canted-lift`, `low-boom`, `swap-pusher`).

**Information basis (without group S, post-hoc).** Against the hinge-referred torque: ref, `wingtip-tilt`, `wide-booms`, `long-front-arm`, `short-pods`, `underslung-lift`, `swap-pusher`, `tailboom-bars`, `collective-shaft` (passes: `canted-lift`, `low-boom`); against the rated torque: ref, `wingtip-tilt`, `wide-booms`, `long-front-arm`, `short-pods`, `tailboom-bars`, `collective-shaft` (passes: `underslung-lift`, `canted-lift`, `low-boom`, `swap-pusher`).

### 1.1 The runs that set the 99.9th percentile

With 468–489 runs per servo the 99.9th percentile interpolates between the two largest per-run peaks, so those two runs set it. "Static" is the peak static (holding) torque of the same run; "step n" is the largest |f|/g in one physics step (not filtered).

| design | servo | basis | peak (static) N·m | group | scenario | status | environment | faulted / crashed | step n |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | tilt-tilt-R | deciding | 2.58 (2.58) | G12 | fail back rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| ref | tilt-tilt-R | deciding | 2.52 (2.52) | G12 | fail cruise rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| ref | tilt-tilt-R | information | 2.58 (2.58) | G12 | fail back rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| ref | tilt-tilt-R | information | 2.52 (2.52) | G12 | fail cruise rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| ref | tilt-tilt-L | deciding | 2.29 (2.29) | G9 | hover 12 m/s + gust 6 from 180° | invalid-model-domain | 12 m/s from 180°, gust 6 m/s | no / yes | 1.9 |
| ref | tilt-tilt-L | deciding | 1.84 (1.61) | G9 | hover 12 m/s + gust 3.5 from 180° | invalid-model-domain | 12 m/s from 180°, gust 3.5 m/s | no / yes | 1.9 |
| ref | tilt-tilt-L | information | 2.29 (2.29) | G9 | hover 12 m/s + gust 6 from 180° | invalid-model-domain | 12 m/s from 180°, gust 6 m/s | no / yes | 1.9 |
| ref | tilt-tilt-L | information | 1.84 (1.61) | G9 | hover 12 m/s + gust 3.5 from 180° | invalid-model-domain | 12 m/s from 180°, gust 3.5 m/s | no / yes | 1.9 |
| `wingtip-tilt` | tilt-tilt-R | deciding | 3.84 (3.84) | G14 | tilt-jam jam cruise +10 s tilt (servo 4 tilt-tilt-R) | mission-fail | 6.5 m/s from 90° | yes / yes | 2.2 |
| `wingtip-tilt` | tilt-tilt-R | deciding | 3.45 (3.45) | G12 | fail cruise rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.8 |
| `wingtip-tilt` | tilt-tilt-R | information | 3.84 (3.84) | G14 | tilt-jam jam cruise +10 s tilt (servo 4 tilt-tilt-R) | mission-fail | 6.5 m/s from 90° | yes / yes | 2.2 |
| `wingtip-tilt` | tilt-tilt-R | information | 3.45 (3.45) | G12 | fail cruise rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.8 |
| `wingtip-tilt` | tilt-tilt-L | deciding | 4.45 (4.45) | G12 | fail cruise rotor 1 (tilt left) calm | mission-fail | calm | yes / yes | 2.0 |
| `wingtip-tilt` | tilt-tilt-L | deciding | 3.26 (3.26) | G12 | fail cruise rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| `wingtip-tilt` | tilt-tilt-L | information | 4.45 (4.45) | G12 | fail cruise rotor 1 (tilt left) calm | mission-fail | calm | yes / yes | 2.0 |
| `wingtip-tilt` | tilt-tilt-L | information | 3.26 (3.26) | G12 | fail cruise rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| `wide-booms` | tilt-tilt-R | deciding | 2.57 (2.57) | G12 | fail hover rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.6 |
| `wide-booms` | tilt-tilt-R | deciding | 2.33 (1.48) | G12 | fail hover rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.9 |
| `wide-booms` | tilt-tilt-R | information | 2.57 (2.57) | G12 | fail hover rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.6 |
| `wide-booms` | tilt-tilt-R | information | 2.33 (1.48) | G12 | fail hover rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.9 |
| `wide-booms` | tilt-tilt-L | deciding | 3.34 (3.36) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.9 |
| `wide-booms` | tilt-tilt-L | deciding | 1.91 (1.06) | G8 | wind 8 m/s from 90° | mission-fail | 8 m/s from 90° | no / no | 2.2 |
| `wide-booms` | tilt-tilt-L | information | 3.34 (3.36) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.9 |
| `wide-booms` | tilt-tilt-L | information | 1.91 (1.06) | G8 | wind 8 m/s from 90° | mission-fail | 8 m/s from 90° | no / no | 2.2 |
| `long-front-arm` | tilt-tilt-R | deciding | 2.59 (2.10) | G9 | hover 12 m/s + gust 6 from 180° | invalid-model-domain | 12 m/s from 180°, gust 6 m/s | no / no | 1.9 |
| `long-front-arm` | tilt-tilt-R | deciding | 2.29 (2.29) | G9 | hover 10 m/s + gust 3.5 from 180° | invalid-model-domain | 10 m/s from 180°, gust 3.5 m/s | no / yes | 1.9 |
| `long-front-arm` | tilt-tilt-R | information | 2.59 (2.10) | G9 | hover 12 m/s + gust 6 from 180° | invalid-model-domain | 12 m/s from 180°, gust 6 m/s | no / no | 1.9 |
| `long-front-arm` | tilt-tilt-R | information | 2.29 (2.29) | G9 | hover 10 m/s + gust 3.5 from 180° | invalid-model-domain | 10 m/s from 180°, gust 3.5 m/s | no / yes | 1.9 |
| `long-front-arm` | tilt-tilt-L | deciding | 1.93 (1.02) | G10 | turbulence moderate from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. moderate | no / no | 2.8 |
| `long-front-arm` | tilt-tilt-L | deciding | 1.88 (1.07) | G9 | hover 12 m/s + gust 6 from 90° | mission-fail | 12 m/s from 90°, gust 6 m/s | no / no | 2.0 |
| `long-front-arm` | tilt-tilt-L | information | 1.93 (1.02) | G10 | turbulence moderate from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. moderate | no / no | 2.8 |
| `long-front-arm` | tilt-tilt-L | information | 1.88 (1.07) | G9 | hover 12 m/s + gust 6 from 90° | mission-fail | 12 m/s from 90°, gust 6 m/s | no / no | 2.0 |
| `short-pods` | tilt-tilt-R | deciding | 2.17 (1.32) | G8 | wind 12 m/s from 45° | mission-fail | 12 m/s from 45° | no / no | 2.1 |
| `short-pods` | tilt-tilt-R | deciding | 2.09 (1.28) | G8 | wind 12 m/s from 45° | pass | 12 m/s from 45° | no / no | 2.5 |
| `short-pods` | tilt-tilt-R | information | 2.17 (1.32) | G8 | wind 12 m/s from 45° | mission-fail | 12 m/s from 45° | no / no | 2.1 |
| `short-pods` | tilt-tilt-R | information | 2.09 (1.28) | G8 | wind 12 m/s from 45° | pass | 12 m/s from 45° | no / no | 2.5 |
| `short-pods` | tilt-tilt-L | deciding | 2.62 (2.62) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.9 |
| `short-pods` | tilt-tilt-L | deciding | 2.42 (1.63) | G8 | wind 12 m/s from 45° | mission-fail | 12 m/s from 45° | no / no | 2.1 |
| `short-pods` | tilt-tilt-L | information | 2.62 (2.62) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.9 |
| `short-pods` | tilt-tilt-L | information | 2.42 (1.63) | G8 | wind 12 m/s from 45° | mission-fail | 12 m/s from 45° | no / no | 2.1 |
| `underslung-lift` | tilt-tilt-R | deciding | 2.20 (1.60) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.8 |
| `underslung-lift` | tilt-tilt-R | deciding | 2.16 (2.16) | G12 | fail back rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.2 |
| `underslung-lift` | tilt-tilt-R | information | 2.20 (1.60) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.8 |
| `underslung-lift` | tilt-tilt-R | information | 2.16 (2.16) | G12 | fail back rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.2 |
| `underslung-lift` | tilt-tilt-L | deciding | 1.95 (1.18) | G10 | turbulence severe from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. severe | no / no | 3.0 |
| `underslung-lift` | tilt-tilt-L | deciding | 1.95 (1.95) | G8 | wind 12 m/s from 180° | invalid-model-domain | 12 m/s from 180° | no / yes | 2.1 |
| `underslung-lift` | tilt-tilt-L | information | 1.95 (1.18) | G10 | turbulence severe from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. severe | no / no | 3.0 |
| `underslung-lift` | tilt-tilt-L | information | 1.95 (1.95) | G8 | wind 12 m/s from 180° | invalid-model-domain | 12 m/s from 180° | no / yes | 2.1 |
| `canted-lift` | tilt-tilt-R | deciding | 1.97 (1.97) | G12 | fail back rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| `canted-lift` | tilt-tilt-R | deciding | 1.93 (1.12) | G10 | turbulence severe from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. severe | no / no | 3.1 |
| `canted-lift` | tilt-tilt-R | information | 1.97 (1.97) | G12 | fail back rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.3 |
| `canted-lift` | tilt-tilt-R | information | 1.93 (1.12) | G10 | turbulence severe from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. severe | no / no | 3.1 |
| `canted-lift` | tilt-tilt-L | deciding | 1.78 (1.13) | G8 | wind 12 m/s from 45° | mission-fail | 12 m/s from 45° | no / no | 2.5 |
| `canted-lift` | tilt-tilt-L | deciding | 1.75 (1.01) | G8 | wind 12 m/s from 90° | mission-fail | 12 m/s from 90° | no / no | 2.9 |
| `canted-lift` | tilt-tilt-L | information | 1.78 (1.13) | G8 | wind 12 m/s from 45° | mission-fail | 12 m/s from 45° | no / no | 2.5 |
| `canted-lift` | tilt-tilt-L | information | 1.75 (1.01) | G8 | wind 12 m/s from 90° | mission-fail | 12 m/s from 90° | no / no | 2.9 |
| `low-boom` | tilt-tilt-R | deciding | 1.81 (1.70) | G8 | wind 12 m/s from 180° | invalid-model-domain | 12 m/s from 180° | no / no | 2.4 |
| `low-boom` | tilt-tilt-R | deciding | 1.80 (1.80) | G12 | fail hover rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.7 |
| `low-boom` | tilt-tilt-R | information | 1.81 (1.70) | G8 | wind 12 m/s from 180° | invalid-model-domain | 12 m/s from 180° | no / no | 2.4 |
| `low-boom` | tilt-tilt-R | information | 1.80 (1.80) | G12 | fail hover rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.7 |
| `low-boom` | tilt-tilt-L | deciding | 2.17 (1.43) | G10 | turbulence severe from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. severe | no / no | 3.0 |
| `low-boom` | tilt-tilt-L | deciding | 1.89 (0.97) | G9 | hover 10 m/s + gust 6 from 90° | mission-fail | 10 m/s from 90°, gust 6 m/s | no / no | 1.7 |
| `low-boom` | tilt-tilt-L | information | 2.17 (1.43) | G10 | turbulence severe from 90° | invalid-model-domain | 6.5 m/s from 90°, turb. severe | no / no | 3.0 |
| `low-boom` | tilt-tilt-L | information | 1.89 (0.97) | G9 | hover 10 m/s + gust 6 from 90° | mission-fail | 10 m/s from 90°, gust 6 m/s | no / no | 1.7 |
| `swap-pusher` | tilt-tilt-R | deciding | 2.23 (1.98) | G8 | wind 10 m/s from 135° | mission-fail | 10 m/s from 135° | no / no | 3.5 |
| `swap-pusher` | tilt-tilt-R | deciding | 2.08 (1.78) | G12 | fail front rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.2 |
| `swap-pusher` | tilt-tilt-R | information | 2.23 (1.98) | G8 | wind 10 m/s from 135° | mission-fail | 10 m/s from 135° | no / no | 3.5 |
| `swap-pusher` | tilt-tilt-R | information | 2.08 (1.78) | G12 | fail front rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.2 |
| `swap-pusher` | tilt-tilt-L | deciding | 2.22 (2.22) | G12 | fail front rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.8 |
| `swap-pusher` | tilt-tilt-L | deciding | 2.19 (2.19) | G12 | fail hover rotor 3 (lift left) calm | mission-fail | calm | yes / yes | 2.1 |
| `swap-pusher` | tilt-tilt-L | information | 2.22 (2.22) | G12 | fail front rotor 1 (tilt left) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 1.8 |
| `swap-pusher` | tilt-tilt-L | information | 2.19 (2.19) | G12 | fail hover rotor 3 (lift left) calm | mission-fail | calm | yes / yes | 2.1 |
| `tailboom-bars` | tilt-tilt-R | deciding | 3.42 (3.42) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.0 |
| `tailboom-bars` | tilt-tilt-R | deciding | 2.38 (2.38) | G12 | fail hover rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.1 |
| `tailboom-bars` | tilt-tilt-R | information | 3.42 (3.42) | G12 | fail front rotor 0 (tilt right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.0 |
| `tailboom-bars` | tilt-tilt-R | information | 2.38 (2.38) | G12 | fail hover rotor 2 (lift right) w90 | mission-fail | 6.5 m/s from 90° | yes / yes | 2.1 |
| `tailboom-bars` | tilt-tilt-L | deciding | 2.03 (1.53) | G9 | hover 12 m/s + gust 6 from 180° | invalid-model-domain | 12 m/s from 180°, gust 6 m/s | no / no | 1.9 |
| `tailboom-bars` | tilt-tilt-L | deciding | 1.98 (1.11) | G9 | hover 10 m/s + gust 6 from 90° | mission-fail | 10 m/s from 90°, gust 6 m/s | no / no | 1.8 |
| `tailboom-bars` | tilt-tilt-L | information | 2.03 (1.53) | G9 | hover 12 m/s + gust 6 from 180° | invalid-model-domain | 12 m/s from 180°, gust 6 m/s | no / no | 1.9 |
| `tailboom-bars` | tilt-tilt-L | information | 1.98 (1.11) | G9 | hover 10 m/s + gust 6 from 90° | mission-fail | 10 m/s from 90°, gust 6 m/s | no / no | 1.8 |
| `collective-shaft` | tilt-tilt | deciding | 7.10 (7.10) | G14 | tilt-jam jam back +0.5 s tilt (servo 4 tilt-tilt) | mission-fail | 6.5 m/s from 90° | yes / yes | 1.8 |
| `collective-shaft` | tilt-tilt | deciding | 3.94 (3.94) | G12 | fail back rotor 2 (lift right) calm | mission-fail | calm | yes / yes | 1.4 |
| `collective-shaft` | tilt-tilt | information | 7.10 (7.10) | G14 | tilt-jam jam back +0.5 s tilt (servo 4 tilt-tilt) | mission-fail | 6.5 m/s from 90° | yes / yes | 1.8 |
| `collective-shaft` | tilt-tilt | information | 3.94 (3.94) | G12 | fail back rotor 2 (lift right) calm | mission-fail | calm | yes / yes | 1.4 |

Both runs that set the deciding 99.9th percentile are group-S runs for 0 of 21 servos and one of the two for 0 (scenarios: —). The two bases agree within 0.5 % for 21 servos (ref, `wingtip-tilt`, `wide-booms`, `long-front-arm`, `short-pods`, `underslung-lift`, `canted-lift`, `low-boom`, `swap-pusher`, `tailboom-bars`, `collective-shaft`). 

### 1.2 Distribution (information basis) and the E11 comparison

| design | servo | runs | median / 99th / 99.9th / max N·m | 99.9th without crashed runs | E11 analytic resolved / plan sum N·m | 99.9th ÷ analytic | pre-campaign sim N·m (runs) | runs saturated / overloaded |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | tilt-tilt-R | 473 | 1.00 / 1.70 / 2.55 / 2.58 | 1.79 | 1.53 / 2.21 | 1.67 | 0.97 (1) | 0 / 0 |
| ref | tilt-tilt-L | 473 | 0.97 / 1.76 / 2.07 / 2.29 | 1.81 | 1.53 / 2.21 | 1.36 | 0.91 (1) | 0 / 0 |
| `wingtip-tilt` | tilt-tilt-R | 465 | 0.95 / 2.90 / 3.66 / 3.84 | 2.03 | 1.52 / 2.19 | 2.41 | 0.95 (1) | 6 / 4 |
| `wingtip-tilt` | tilt-tilt-L | 465 | 0.96 / 2.55 / 3.89 / 4.45 | 1.74 | 1.52 / 2.19 | 2.57 | 0.91 (1) | 5 / 3 |
| `wide-booms` | tilt-tilt-R | 465 | 0.96 / 1.65 / 2.46 / 2.57 | 1.88 | 1.53 / 2.21 | 1.61 | 0.95 (1) | 0 / 0 |
| `wide-booms` | tilt-tilt-L | 465 | 0.97 / 1.81 / 2.68 / 3.34 | 1.90 | 1.53 / 2.21 | 1.75 | 0.93 (1) | 1 / 1 |
| `long-front-arm` | tilt-tilt-R | 465 | 0.99 / 1.64 / 2.45 / 2.59 | 2.21 | 1.53 / 2.20 | 1.60 | 0.97 (1) | 1 / 0 |
| `long-front-arm` | tilt-tilt-L | 465 | 0.98 / 1.82 / 1.91 / 1.93 | 1.91 | 1.53 / 2.20 | 1.25 | 0.96 (1) | 0 / 0 |
| `short-pods` | tilt-tilt-R | 465 | 1.04 / 1.99 / 2.13 / 2.17 | 2.14 | 1.63 / 2.33 | 1.31 | 1.01 (1) | 0 / 0 |
| `short-pods` | tilt-tilt-L | 465 | 1.02 / 2.12 / 2.53 / 2.62 | 2.34 | 1.63 / 2.33 | 1.56 | 1.03 (1) | 0 / 0 |
| `underslung-lift` | tilt-tilt-R | 465 | 0.99 / 1.73 / 2.18 / 2.20 | 1.83 | 1.53 / 2.21 | 1.42 | 0.97 (1) | 0 / 0 |
| `underslung-lift` | tilt-tilt-L | 465 | 0.98 / 1.77 / 1.95 / 1.95 | 1.92 | 1.53 / 2.21 | 1.27 | 0.91 (1) | 0 / 0 |
| `canted-lift` | tilt-tilt-R | 465 | 0.99 / 1.64 / 1.95 / 1.97 | 1.81 | 1.53 / 2.21 | 1.28 | 0.97 (1) | 0 / 0 |
| `canted-lift` | tilt-tilt-L | 465 | 0.97 / 1.73 / 1.77 / 1.78 | 1.77 | 1.53 / 2.21 | 1.15 | 0.98 (1) | 0 / 0 |
| `low-boom` | tilt-tilt-R | 465 | 0.99 / 1.70 / 1.80 / 1.81 | 1.78 | 1.53 / 2.20 | 1.18 | 0.93 (1) | 0 / 0 |
| `low-boom` | tilt-tilt-L | 465 | 0.98 / 1.80 / 2.04 / 2.17 | 2.06 | 1.53 / 2.20 | 1.34 | 0.91 (1) | 0 / 0 |
| `swap-pusher` | tilt-tilt-R | 465 | 1.00 / 1.85 / 2.16 / 2.23 | 2.06 | 1.54 / 2.21 | 1.41 | 0.75 (1) | 0 / 0 |
| `swap-pusher` | tilt-tilt-L | 465 | 0.97 / 1.94 / 2.20 / 2.22 | 1.98 | 1.54 / 2.21 | 1.43 | 0.98 (1) | 0 / 0 |
| `tailboom-bars` | tilt-tilt-R | 465 | 0.97 / 1.79 / 2.94 / 3.42 | 1.98 | 1.53 / 2.21 | 1.92 | 0.96 (1) | 1 / 1 |
| `tailboom-bars` | tilt-tilt-L | 465 | 0.96 / 1.86 / 2.01 / 2.03 | 2.01 | 1.53 / 2.21 | 1.31 | 0.91 (1) | 0 / 0 |
| `collective-shaft` | tilt-tilt | 465 | 1.99 / 2.81 / 5.64 / 7.10 | 2.77 | 1.31 / 4.38 | 4.31 | 1.97 (1) | 1 / 1 |

E11 re-run on these hinge moments: `node scripts/structures.js --campaign docs/placement-study/campaign/results.jsonl` (structures.json e11-3 onward): the deciding basis feeds the LC6 sim MoS (`simMoS`, `simMoSRated`), the information basis is carried beside it (`simMoSInfo`, `simMoSInfoRated`). The analytic plan sum is a comparison only (D4 item 10).

## 2. Airborne load factor and touchdown against LC1–LC3

Flown runs without group S, crashed runs left out (their ground impact is not an airborne or touchdown load). The flown |f|/g is a whole-flight maximum: the phase where it occurred and the load path (rotor thrust as in LC1, wing lift as in LC2) are not logged.

| design | runs (crashed) | max |f|/g, n_z: 99th / 99.9th / max (no crash) | LC1 n (T/W) | LC2 n / ultimate | max ÷ LC2 | runs > LC2 / > LC2 ult. / > 2.5 g | worst run (group, scenario, status) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| ref | 473 (54) | 3.17 / 3.40 / 3.41 | 2.07 | 4.63 / 6.94 | 0.74 | 0 / 0 / 19 | G10, turbulence severe from 90°, invalid-model-domain |
| `wingtip-tilt` | 465 (53) | 2.96 / 3.39 / 3.43 | 1.97 | 4.48 / 6.73 | 0.77 | 0 / 0 / 16 | G10, turbulence severe from 0°, invalid-model-domain |
| `wide-booms` | 465 (55) | 3.36 / 3.89 / 4.09 | 2.06 | 4.62 / 6.93 | 0.89 | 0 / 0 / 21 | G14, surface float cruise +10 s elevator (servo 2 elevator), invalid-model-domain, 1 quad-chute |
| `long-front-arm` | 465 (47) | 3.31 / 3.91 / 3.97 | 2.06 | 4.61 / 6.91 | 0.86 | 0 / 0 / 29 | G10, turbulence severe from 0°, invalid-model-domain |
| `short-pods` | 465 (64) | 3.25 / 3.99 / 4.05 | 2.14 | 4.93 / 7.39 | 0.82 | 0 / 0 / 13 | G10, turbulence severe from 0°, invalid-model-domain |
| `underslung-lift` | 465 (55) | 3.18 / 3.55 / 3.58 | 2.07 | 4.63 / 6.94 | 0.77 | 0 / 0 / 18 | G10, turbulence severe from 0°, invalid-model-domain |
| `canted-lift` | 465 (65) | 3.10 / 3.84 / 3.92 | 2.07 | 4.63 / 6.94 | 0.85 | 0 / 0 / 18 | G10, turbulence moderate from 90°, invalid-model-domain, 1 quad-chute |
| `low-boom` | 465 (52) | 3.02 / 3.57 / 3.62 | 2.05 | 4.58 / 6.87 | 0.79 | 0 / 0 / 17 | G10, turbulence severe from 0°, invalid-model-domain, 1 quad-chute |
| `swap-pusher` | 465 (59) | 3.50 / 5.67 / 6.58 | 2.11 | 4.69 / 7.03 | 1.40 | 1 / 0 / 54 | G10, turbulence severe from 90°, invalid-model-domain, 1 quad-chute |
| `tailboom-bars` | 465 (51) | 3.09 / 3.94 / 3.95 | 2.07 | 4.63 / 6.94 | 0.85 | 0 / 0 / 23 | G10, turbulence severe from 0°, invalid-model-domain |
| `collective-shaft` | 465 (72) | 3.26 / 3.85 / 3.93 | 2.02 | 4.51 / 6.77 | 0.87 | 0 / 0 / 22 | G10, turbulence moderate from 90°, invalid-model-domain, 1 quad-chute |

**As-built LC2 capacity (information).** Every LC2 load is proportional to n, so the weakest member under LC2 (structures.json as built) reaches MoS 0 at n_LC2 (1 + MoS) and its allowable at 1.5 n_LC2 (1 + MoS); "MoS at the flown max" is (1 + MoS) n_LC2 / n_flown − 1 with FoS 1.5 kept.

| design | weakest LC2 member (as built) | MoS at LC2 | n at MoS 0 / at the allowable | flown max n | runs above MoS 0 / above the allowable | MoS at the flown max |
| --- | --- | --- | --- | --- | --- | --- |
| ref | wing root (spar-cap bending) | +0.00 | 4.63 / 6.94 | 3.41 | 0 / 0 | +0.36 |
| `wingtip-tilt` | wing root (spar-cap bending) | +0.27 | 5.71 / 8.56 | 3.43 | 0 / 0 | +0.66 |
| `wide-booms` | wing root (spar-cap bending) | +0.10 | 5.08 / 7.61 | 4.09 | 0 / 0 | +0.24 |
| `long-front-arm` | wing root (spar-cap bending) | −0.10 | 4.13 / 6.20 | 3.97 | 0 / 0 | +0.04 |
| `short-pods` | wing root (spar-cap bending) | −0.06 | 4.64 / 6.96 | 4.05 | 0 / 0 | +0.15 |
| `underslung-lift` | wing root (spar-cap bending) | −0.00 | 4.62 / 6.94 | 3.58 | 0 / 0 | +0.29 |
| `canted-lift` | wing root (spar-cap bending) | −0.00 | 4.63 / 6.94 | 3.92 | 0 / 0 | +0.18 |
| `low-boom` | wing root (spar-cap bending) | −0.00 | 4.57 / 6.85 | 3.62 | 0 / 0 | +0.26 |
| `swap-pusher` | wing root (spar-cap bending) | −0.07 | 4.38 / 6.57 | 6.58 | 1 / 1 | −0.33 |
| `tailboom-bars` | wing root (spar-cap bending) | −0.07 | 4.31 / 6.46 | 3.95 | 0 / 0 | +0.09 |
| `collective-shaft` | wing root (spar-cap bending) | −0.00 | 4.51 / 6.77 | 3.93 | 0 / 0 | +0.15 |

**With group S kept (information).** None of its runs has a servo peak above stall (§5):

| design | max no-crash n, group S kept | runs > LC2 | worst run (group, scenario, status) |
| --- | --- | --- | --- |
| ref | 3.41 | 0 | G10, turbulence severe from 90°, invalid-model-domain |
| `wingtip-tilt` | 3.43 | 0 | G10, turbulence severe from 0°, invalid-model-domain |
| `wide-booms` | 4.09 | 0 | G14, surface float cruise +10 s elevator (servo 2 elevator), invalid-model-domain |
| `long-front-arm` | 3.97 | 0 | G10, turbulence severe from 0°, invalid-model-domain |
| `short-pods` | 4.05 | 0 | G10, turbulence severe from 0°, invalid-model-domain |
| `underslung-lift` | 3.58 | 0 | G10, turbulence severe from 0°, invalid-model-domain |
| `canted-lift` | 3.92 | 0 | G10, turbulence moderate from 90°, invalid-model-domain |
| `low-boom` | 3.62 | 0 | G10, turbulence severe from 0°, invalid-model-domain |
| `swap-pusher` | 6.58 | 1 | G10, turbulence severe from 90°, invalid-model-domain |
| `tailboom-bars` | 3.95 | 0 | G10, turbulence severe from 0°, invalid-model-domain |
| `collective-shaft` | 3.93 | 0 | G10, turbulence moderate from 90°, invalid-model-domain |

**Touchdown.** n = 1 + v²/(2 g s_eff) with the E11 s_eff (LC3 formula); LC3 is pinned to the 1.5 m/s design sink rate (SKY3-020). "v_ult" is the sink rate whose n equals the ultimate 1.5 n_L. The as-built LC3 / LC3b capacity scales the same way as LC2 (all LC3 loads ∝ n_L).

| design | worst sink m/s: 99.9th / max | n at the max sink | n_L (1.5 m/s) | runs > 1.5 m/s (fault-free / faulted; by group) | v_ult m/s; runs above | weakest LC3 member (as built), MoS | sink at MoS 0 / at the allowable m/s; runs above | MoS at the flown 99.9th / max sink |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | 2.36 / 2.47 | 11.7 | 4.96 | 3 (2 / 1; G10 1, G12 1, G9 1) | 1.91; 3 | wing root (spar-cap bending) LC3b, +0.28 | 1.74 / 2.20; 3 / 2 | −0.41 / −0.46 |
| `wingtip-tilt` | 1.38 / 1.38 | 4.4 | 4.96 | 0 (0 / 0; —) | 1.91; 0 | boom-R (front) LC3b, +0.87 | 2.17 / 2.71; 0 / 0 | +1.13 / +1.12 |
| `wide-booms` | 2.66 / 3.28 | 19.9 | 4.96 | 3 (3 / 0; G10 2, G9 1) | 1.91; 1 | wing root (spar-cap bending) LC3b, −0.13 | 1.37 / 1.77; 3 / 1 | −0.68 / −0.78 |
| `long-front-arm` | 3.72 / 3.94 | 28.3 | 4.96 | 3 (3 / 0; G10 2, G9 1) | 1.91; 3 | wing root (spar-cap bending) LC3b, +0.14 | 1.63 / 2.06; 3 / 2 | −0.78 / −0.80 |
| `short-pods` | 3.20 / 3.41 | 21.5 | 4.96 | 9 (1 / 8; G10 1, G12 8) | 1.91; 7 | wing root (spar-cap bending) LC3b, +0.28 | 1.75 / 2.20; 8 / 5 | −0.66 / −0.70 |
| `underslung-lift` | 3.96 / 4.24 | 32.7 | 4.96 | 3 (1 / 2; G10 1, G12 2) | 1.91; 2 | wing root (spar-cap bending) LC3b, +0.28 | 1.74 / 2.20; 2 / 2 | −0.78 / −0.81 |
| `canted-lift` | 2.18 / 2.69 | 13.7 | 4.96 | 1 (0 / 1; G12 1) | 1.91; 1 | wing root (spar-cap bending) LC3b, +0.28 | 1.74 / 2.20; 1 / 1 | −0.33 / −0.54 |
| `low-boom` | 2.27 / 2.70 | 13.9 | 4.96 | 2 (2 / 0; G10 1, G9 1) | 1.91; 1 | wing root (spar-cap bending) LC3b, +0.26 | 1.73 / 2.18; 1 / 1 | −0.38 / −0.55 |
| `swap-pusher` | 2.61 / 2.65 | 13.4 | 4.96 | 5 (2 / 3; G12 3, G8 1, G9 1) | 1.91; 3 | wing root (spar-cap bending) LC3b, +0.20 | 1.67 / 2.12; 3 / 3 | −0.54 / −0.56 |
| `tailboom-bars` | 1.60 / 1.61 | 5.6 | 4.96 | 2 (2 / 0; G10 2) | 1.91; 0 | wing root (spar-cap bending) LC3b, +0.19 | 1.67 / 2.11; 0 / 0 | +0.07 / +0.06 |
| `collective-shaft` | 2.34 / 2.86 | 15.4 | 4.96 | 2 (1 / 1; G10 1, G12 1) | 1.91; 1 | wing root (spar-cap bending) LC3b, +0.25 | 1.72 / 2.17; 1 / 1 | −0.42 / −0.60 |

## 3. Gust groups

| design | G8: runs, max n (÷ LC2 gust n at V_C) | G9: runs, max n (÷ LC2 gust n at V_C) | G10: runs, max n (÷ LC2 gust n at V_C) |
| --- | --- | --- | --- |
| ref | 85, 3.18 (1.04) | 100, 2.60 (0.85) | 24, 3.41 (1.12) |
| `wingtip-tilt` | 85, 2.70 (0.91) | 104, 2.80 (0.94) | 23, 3.43 (1.15) |
| `wide-booms` | 86, 3.47 (1.14) | 99, 2.44 (0.80) | 24, 3.60 (1.18) |
| `long-front-arm` | 84, 2.68 (0.88) | 102, 2.84 (0.93) | 24, 3.97 (1.31) |
| `short-pods` | 83, 3.32 (1.08) | 98, 2.46 (0.80) | 24, 4.05 (1.32) |
| `underslung-lift` | 85, 2.96 (0.97) | 100, 2.49 (0.82) | 24, 3.58 (1.17) |
| `canted-lift` | 86, 3.57 (1.17) | 101, 2.51 (0.82) | 24, 3.92 (1.28) |
| `low-boom` | 86, 3.50 (1.15) | 99, 2.51 (0.83) | 24, 3.62 (1.19) |
| `swap-pusher` | 87, 3.86 (1.26) | 104, 3.43 (1.11) | 24, 6.58 (2.14) |
| `tailboom-bars` | 85, 2.80 (0.92) | 101, 2.65 (0.87) | 24, 3.95 (1.30) |
| `collective-shaft` | 87, 3.30 (1.10) | 101, 2.74 (0.91) | 23, 3.93 (1.31) |

The gust factor at V_C (U_de 7.5 m/s) is one input of LC2; LC2 itself is the larger V_D value (§2).

## 4. Tilt angles against disc contact, cruise speeds, rotor speeds

| design | tilt servo | min / max flown ° | contact ° (E11 sweep) | margin ° | runs beyond contact | closing moment N·m at K / K/2 (§0.2 (1)) | runs with peak hinge moment above it (K / K/2) of | G5 max cruise flown m/s (trim V_max; V_D) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ref | tilt-tilt-R | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 71 / 420 of 473 | 22.0 (36.1; 45.1) |
| ref | tilt-tilt-L | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 37 / 430 of 473 | 22.0 (36.1; 45.1) |
| `wingtip-tilt` | tilt-tilt-R | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 54 / 392 of 465 | 22.0 (35.9; 44.9) |
| `wingtip-tilt` | tilt-tilt-L | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 51 / 409 of 465 | 22.0 (35.9; 44.9) |
| `wide-booms` | tilt-tilt-R | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 39 / 411 of 465 | 22.0 (36.1; 45.2) |
| `wide-booms` | tilt-tilt-L | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 34 / 418 of 465 | 22.0 (36.1; 45.2) |
| `long-front-arm` | tilt-tilt-R | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 58 / 415 of 465 | 22.0 (36.1; 45.1) |
| `long-front-arm` | tilt-tilt-L | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 41 / 438 of 465 | 22.0 (36.1; 45.1) |
| `short-pods` | tilt-tilt-R | -14.0 / 100.0 | -16.75 | 2.75 | 0 | 0.96 / 0.48 | 378 / 461 of 465 | 22.0 (38.9; 48.6) |
| `short-pods` | tilt-tilt-L | -14.0 / 100.0 | -16.75 | 2.75 | 0 | 0.96 / 0.48 | 353 / 463 of 465 | 22.0 (38.9; 48.6) |
| `underslung-lift` | tilt-tilt-R | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 70 / 422 of 465 | 22.0 (36.1; 45.1) |
| `underslung-lift` | tilt-tilt-L | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 39 / 431 of 465 | 22.0 (36.1; 45.1) |
| `canted-lift` | tilt-tilt-R | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 47 / 399 of 465 | 22.0 (36.1; 45.1) |
| `canted-lift` | tilt-tilt-L | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 36 / 424 of 465 | 22.0 (36.1; 45.1) |
| `low-boom` | tilt-tilt-R | -28.0 / 95.0 | -32.75 | 4.75 | 0 | 1.66 / 0.83 | 6 / 395 of 465 | 22.0 (35.9; 44.9) |
| `low-boom` | tilt-tilt-L | -28.0 / 95.0 | -32.75 | 4.75 | 0 | 1.66 / 0.83 | 18 / 368 of 465 | 22.0 (35.9; 44.9) |
| `swap-pusher` | tilt-tilt-R | -10.0 / 100.0 | -13.25 | 3.25 | 0 | 1.13 / 0.57 | 109 / 430 of 465 | 22.0 (36.2; 45.3) |
| `swap-pusher` | tilt-tilt-L | -10.0 / 100.0 | -13.25 | 3.25 | 0 | 1.13 / 0.57 | 93 / 421 of 465 | 22.0 (36.2; 45.3) |
| `tailboom-bars` | tilt-tilt-R | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 57 / 410 of 465 | 22.0 (36.1; 45.1) |
| `tailboom-bars` | tilt-tilt-L | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 37 / 425 of 465 | 22.0 (36.1; 45.1) |
| `collective-shaft` | tilt-tilt | -15.0 / 100.0 | -18.75 | 3.75 | 0 | 1.31 / 0.65 | 411 / 465 of 465 | 22.0 (35.7; 44.6) |

The flown tilt extremes cannot show a strike: the sim assembly is rigid (no servo compliance or backlash) and the servo step clamps the angle to its travel even when a load beyond stall back-drives it (src/physics/model.js), so "runs beyond contact" is 0 by construction and the flown minimum equals the commanded clip. The closing-moment columns are the check that remains: how many runs reached a peak hinge moment that, through the pre-registered holding stiffness K (or K/2) alone, would close the angular margin to disc contact (structures.md §0.2 (1)). The tilt angle at the moment of the peak is not logged, so this is a bound, not a strike count. For the shared servo of `collective-shaft` the logged moment is the sum over both pods, so its row overstates the per-pod moment.

**Rotor speeds per phase:** not logged by the campaign metrics (the steady hover / cruise windows carry the rpm ripple only). The member modes therefore stay compared with the trim rpm bands of structures.json (structures.md §6: hover to maximum, transition, cruise); the flown transition durations below give the dwell in the transition rpm range, and the flown steady-hover power against the trim hover power checks the hover rpm indirectly (P ∝ Ω³ at T = W).

| design | front / back transition s (median; max) | max roll / pitch ° (attitude, not rate) | hover power flown (median, runs) / trim W | est. Ω_flown ÷ Ω_trim | member modes flagged (pre-registered band) / near transition-cruise rpm |
| --- | --- | --- | --- | --- | --- |
| ref | 7.6 / 7.3; 20.0 / 20.0 | 114.4 / 57.7 | 1150 (21) / 1150 | 1.000 | none / 0 |
| `wingtip-tilt` | 7.6 / 7.2; 20.0 / 20.0 | 180.0 / 85.6 | 1234 (16) / 1235 | 1.000 | none / 1 |
| `wide-booms` | 7.6 / 7.3; 20.0 / 19.4 | 179.9 / 89.7 | 1158 (16) / 1158 | 1.000 | none / 1 |
| `long-front-arm` | 7.6 / 7.2; 20.0 / 20.0 | 77.9 / 50.7 | 1156 (16) / 1155 | 1.000 | none / 0 |
| `short-pods` | 7.5 / 7.2; 20.0 / 20.0 | 173.2 / 89.6 | 1090 (16) / 1089 | 1.000 | none / 1 |
| `underslung-lift` | 7.5 / 7.3; 20.0 / 20.0 | 83.6 / 61.6 | 1138 (16) / 1138 | 1.000 | none / 0 |
| `canted-lift` | 7.5 / 7.2; 17.3 / 20.0 | 102.4 / 60.8 | 1163 (16) / 1163 | 1.000 | none / 0 |
| `low-boom` | 7.5 / 6.7; 20.0 / 20.0 | 85.3 / 86.9 | 1172 (16) / 1171 | 1.000 | none / 0 |
| `swap-pusher` | 7.5 / 6.8; 16.7 / 20.0 | 179.9 / 89.6 | 1103 (16) / 1102 | 1.000 | none / 3 |
| `tailboom-bars` | 7.5 / 7.2; 20.0 / 20.0 | 179.5 / 81.4 | 1141 (16) / 1141 | 1.000 | boom-R (rear) bending 66.2 Hz / 1 |
| `collective-shaft` | 6.5 / 7.1; 20.0 / 20.0 | 120.4 / 75.8 | 1262 (16) / 1261 | 1.000 | none / 0 |

Body rates are not logged either, so the 2 rad/s body-rate assumption behind the gyroscopic hinge moment and the cross-shaft wind-up (structures.md §8, §9) is not checked by the campaign.

## 5. Group S: data-quality check

| design | runs | servo peaks above stall | by scenario |
| --- | --- | --- | --- |
| `ref-asbuilt` | 233 | 0 | — |
| ref | 4 | 0 | — |
| `wingtip-tilt` | 4 | 0 | — |
| `wide-booms` | 3 | 0 | — |
| `long-front-arm` | 3 | 0 | — |
| `short-pods` | 3 | 0 | — |
| `underslung-lift` | 3 | 0 | — |
| `canted-lift` | 3 | 0 | — |
| `low-boom` | 3 | 0 | — |
| `tailboom-bars` | 3 | 0 | — |
| `collective-shaft` | 3 | 0 | — |
| `swap-pusher` | 24 | 0 | — |

A hinge peak above the stall torque in a calm, fault-free sensitivity run points to the model form of that run (e.g. the E10 swirl path), not to the design. These runs are kept in the deciding §5.1 "all flown runs" basis and left out of the post-hoc information basis (PLAN D4 item 11; §1 gives both).

## 6. Where flight exceeded a limit-load assumption

- **LC2 (n = max(2.5, Pratt at V_C and V_D)).** Flown no-crash maximum above LC2: `swap-pusher` 6.58 g = 1.40 × LC2 (1 run; G10, turbulence severe from 90°, invalid-model-domain); above the LC2 ultimate (1.5 n_LC2, i.e. a member sized to MoS 0 at LC2, F11): none. Above the as-built LC2 capacity at MoS 0: `swap-pusher`; above the as-built allowable: `swap-pusher` (`swap-pusher` wing root (spar-cap bending), as-built MoS −0.07: allowable 6.57 g). Every other design's maximum is 0.74–0.89 × LC2.
- **Gust factor at V_C (an LC2 input).** Flown gust-group maxima above it: G8: 7 of 11; G9: 1 of 11; G10: 11 of 11. LC2 uses the larger V_D gust factor, which covers them except where the LC2 line above says otherwise.
- **LC3 (touchdown at 1.5 m/s).** 33 no-crash runs touched down faster than 1.5 m/s (17 fault-free, 16 with a fault) on 10 designs; the fastest at 4.24 m/s. Above v_ult (n = 1.5 n_L): ref, `wide-booms`, `long-front-arm`, `short-pods`, `underslung-lift`, `canted-lift`, `low-boom`, `swap-pusher`, `collective-shaft`. Above the as-built LC3 / LC3b allowable: ref, `wide-booms`, `long-front-arm`, `short-pods`, `underslung-lift`, `canted-lift`, `low-boom`, `swap-pusher`, `collective-shaft`. The touchdown n is the LC3 static equivalent with the E11 s_eff (the gear-contact load itself is not logged: the flown |f|/g leaves gear contact out).
- **V_D (LC2: 1.25 V_max,level "from G5").** The G5 trim power curve still has a feasible fixed-wing trim at its top grid speed (vMaxFw 26 m/s; the G5 rows run to 24 m/s), so G5 does not bound V_max,level and E11 keeps the trim V_max; the flown G5 cruise speeds reach 22.0 m/s against the trim V_max level 35.7–38.9 m/s behind V_D. No flown speed exceeds the V_D assumption.
- **Tilt range.** Runs beyond the E11 disc-contact angle: 0.
- **Rotor speeds.** Not logged per phase; the flown steady hover (calm, fault-free, nominal mass) implies Ω_flown ÷ Ω_trim = 1.000 for every design, so the hover end of the trim rpm bands behind the §5.3 mode check holds; the rpm above hover (the static maximum at the LC1 conditions, the transition and cruise rpm) stays a trim value (structures.md §6).
- **LC6 (tilt hinge).** §1: the flown 99.9th percentile against the servo, both bases.
