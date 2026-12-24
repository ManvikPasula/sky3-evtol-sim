# Placement uncertainty study — audit

Audited file: `docs/placement-study/campaign/uncertainty.json` (512 draws × 65 dims, seed 26). Generated 2026-12-24T23:05:55.043Z by `node scripts/placement-verdicts.js --uncertainty-audit`. PLAN §4.5, D3 item 1.

## Findings

- **low**: one LHS dimension maps to different values on different designs — the same quantile of a per-design distribution (comonotone pairing, still paired): wing.e [shared] (11 values over 11 designs, relative spread 1.4e-4 at u = 0.877)

## 1. Latin-hypercube stratification

Regenerated with `latinHypercube(512, 65, 26)`: every dimension has exactly one draw per stratum (no empty or duplicate strata, all u in (0, 1)). Largest |Spearman| between two columns 0.1663 (dims 31 / 53; random-pairing noise ≈ 0.0442 per pair, the maximum over 2080 pairs is expected near 4×).

## 2. Pairing scopes

Dimensions by scope: 21 shared, 13 component, 12 design, 19 placement (stored: 21 shared, 13 component, 12 design, 19 placement). Each dimension was probed by moving its u alone and recording which designs' drawn values change.

- shared / design dims not acting on all 11 designs: none
- E1 download coefficient: shared, acts on 11 designs
- placement dims acting on the reference: none; placement dims shared by several designs: none
- short-pods propeller dims (D3 item 1): prop.bemtHover [shared] shared: all; prop.bemtCruise [shared] shared: all; prop.typeHover [20×6.5 carbon (lift)] component: all; prop.typeHover [18×11 carbon folding (cruise-biased)] component: short-pods; prop.typeCruise [20×6.5 carbon (lift)] component: all; prop.typeCruise [18×11 carbon folding (cruise-biased)] component: short-pods
- component dims: drag.fuselageShape [fuselage 1×0.22×0.18]: all 11; drag.gear [default skids]: all 11; aero.airfoilCd0 [SD7062 (14 %)]: all 11; aero.airfoilCd0 [NACA 0009]: all 11; wing.clmax [SD7062 (14 %) b2.5 c0.31/0.22 Λ0.000 tw0.000]: all 11; prop.typeHover [16×10 carbon folding (cruise-biased tilt)]: ref, wingtip-tilt, wide-booms, long-front-arm, underslung-lift, canted-lift, low-boom, swap-pusher, tailboom-bars, collective-shaft; prop.typeHover [20×6.5 carbon (lift)]: all 11; prop.typeHover [18×11 carbon folding (cruise-biased)]: short-pods; prop.typeCruise [16×10 carbon folding (cruise-biased tilt)]: ref, wingtip-tilt, wide-booms, long-front-arm, underslung-lift, canted-lift, low-boom, swap-pusher, tailboom-bars, collective-shaft; prop.typeCruise [20×6.5 carbon (lift)]: all 11; prop.typeCruise [18×11 carbon folding (cruise-biased)]: short-pods; motor.Rm [T-Motor MN501-S KV360]: all 11; motor.I0 [T-Motor MN501-S KV360]: all 11
- every dimension used by several designs draws the same value for all of them: NO; dimensions acting on no design: none

| dim | entry | scope | key | acts on |
|---|---|---|---|---|
| 0 | drag.buildup | shared | shared | all 11 |
| 1 | drag.podExcrescence | shared | shared | all 11 |
| 2 | drag.fuselageShape | component | fuselage 1×0.22×0.18 | all 11 |
| 3 | drag.booms | shared | shared | all 11 |
| 4 | drag.nacelles | shared | shared | all 11 |
| 5 | drag.interferenceQ | design | tilt-2p2 | all 11 |
| 6 | drag.gear | component | default skids | all 11 |
| 7 | drag.misc | shared | shared | all 11 |
| 8 | drag.miscDesign | design | tilt-2p2 | all 11 |
| 9 | rotor.stoppedModel | shared | shared | all 11 |
| 10 | rotor.stoppedIndexing | design | tilt-2p2 | all 11 |
| 11 | aero.finish | shared | shared | all 11 |
| 12 | aero.airfoilCd0 | component | SD7062 (14 %) | all 11 |
| 13 | aero.airfoilCd0 | component | NACA 0009 | all 11 |
| 14 | wing.e | shared | shared | all 11 |
| 15 | wing.eInstall | design | tilt-2p2 | all 11 |
| 16 | wing.clmax | component | SD7062 (14 %) b2.5 c0.31/0.22 Λ0.000 tw0.000 | all 11 |
| 17 | prop.bemtHover | shared | shared | all 11 |
| 18 | prop.bemtCruise | shared | shared | all 11 |
| 19 | prop.typeHover | component | 16×10 carbon folding (cruise-biased tilt) | ref, wingtip-tilt, wide-booms, long-front-arm, underslung-lift, canted-lift, low-boom, swap-pusher, tailboom-bars, collective-shaft |
| 20 | prop.typeHover | component | 20×6.5 carbon (lift) | all 11 |
| 21 | prop.typeHover | component | 18×11 carbon folding (cruise-biased) | short-pods |
| 22 | prop.typeCruise | component | 16×10 carbon folding (cruise-biased tilt) | ref, wingtip-tilt, wide-booms, long-front-arm, underslung-lift, canted-lift, low-boom, swap-pusher, tailboom-bars, collective-shaft |
| 23 | prop.typeCruise | component | 20×6.5 carbon (lift) | all 11 |
| 24 | prop.typeCruise | component | 18×11 carbon folding (cruise-biased) | short-pods |
| 25 | hover.installation | design | tilt-2p2 | all 11 |
| 26 | motor.Rm | component | T-Motor MN501-S KV360 | all 11 |
| 27 | motor.I0 | component | T-Motor MN501-S KV360 | all 11 |
| 28 | esc.eff | shared | shared | all 11 |
| 29 | avionics.power | shared | shared | all 11 |
| 30 | mass.structureShared | shared | shared | all 11 |
| 31 | mass.structureDesign | design | tilt-2p2 | all 11 |
| 32 | mass.tiltHardware | design | tilt-2p2 | all 11 |
| 33 | mass.avionics | shared | shared | all 11 |
| 34 | mass.wiringFrac | design | tilt-2p2 | all 11 |
| 35 | mass.miscFrac | shared | shared | all 11 |
| 36 | mass.batteryOverhead | shared | shared | all 11 |
| 37 | cg.x | design | tilt-2p2 | all 11 |
| 38 | battery.cellAh | shared | shared | all 11 |
| 39 | battery.cellR0 | shared | shared | all 11 |
| 40 | battery.arrheniusB | shared | shared | all 11 |
| 41 | battery.coldCapacity | shared | shared | all 11 |
| 42 | battery.wiringR | design | tilt-2p2 | all 11 |
| 43 | battery.packHA | design | tilt-2p2 | all 11 |
| 44 | transition.energy | design | tilt-2p2 | all 11 |
| 45 | drag.boomDownload | shared | shared | all 11 |
| 46 | placement.nacelleDrag | placement | wingtip-tilt | wingtip-tilt |
| 47 | placement.harnessMass | placement | wingtip-tilt | wingtip-tilt |
| 48 | placement.harnessMass | placement | wide-booms | wide-booms |
| 49 | placement.harnessMass | placement | long-front-arm | long-front-arm |
| 50 | placement.harnessMass | placement | short-pods | short-pods |
| 51 | placement.harnessMass | placement | low-boom | low-boom |
| 52 | placement.harnessMass | placement | swap-pusher | swap-pusher |
| 53 | placement.harnessMass | placement | tailboom-bars | tailboom-bars |
| 54 | placement.harnessMass | placement | collective-shaft | collective-shaft |
| 55 | placement.structureMass | placement | wingtip-tilt | wingtip-tilt |
| 56 | placement.structureMass | placement | low-boom | low-boom |
| 57 | placement.structureMass | placement | swap-pusher | swap-pusher |
| 58 | placement.structureMass | placement | tailboom-bars | tailboom-bars |
| 59 | placement.structureMass | placement | collective-shaft | collective-shaft |
| 60 | placement.standInDrag | placement | low-boom | low-boom |
| 61 | placement.standInDrag | placement | collective-shaft | collective-shaft |
| 62 | placement.pusherWake | placement | swap-pusher | swap-pusher |
| 63 | placement.cantError | placement | canted-lift | canted-lift |
| 64 | placement.cantError | placement | collective-shaft | collective-shaft |

Pairing strength (Pearson correlation of the reference and the variant across draws):

| variant | mission energy | hover power | cruise power |
|---|---|---|---|
| wingtip-tilt | 0.9455 | 0.9856 | 0.9456 |
| wide-booms | 1 | 0.9998 | 1 |
| long-front-arm | 0.9999 | 0.9994 | 1 |
| short-pods | 0.8764 | 0.9599 | 0.8694 |
| underslung-lift | 1 | 0.9991 | 1 |
| canted-lift | 1 | 0.9998 | 1 |
| low-boom | 0.9963 | 0.9994 | 0.9961 |
| swap-pusher | 0.9861 | 0.9951 | 0.9857 |
| tailboom-bars | 0.9999 | 0.9985 | 1 |
| collective-shaft | 0.9843 | 0.9747 | 0.9865 |

Placement dims against the reference's own metrics: max |ρ| 0.1324 (95 % noise band ±0.0867).

Re-evaluation of 6 draws (42, 128, 213, 298, 384, 469) × 11 designs through `evaluateDraw` with the regenerated LHS rows: largest relative difference to the stored results 4.49e-7; feasibility identical.

## 3. Interval computation and convergence

Re-derived from the raw draws (type-7 quantiles, infeasible draws counted on the worse side): largest difference to the stored 90 % intervals 0 pt; infeasible draw-designs 0.

| variant | metric | nominal Δ % | median % | 90 % (type 7) | 90 % (nearest rank) | 95 % | n = 128 | n = 256 | n = 384 | bootstrap SE lo / hi | nominal in 90 % | share opposite sign |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| wingtip-tilt | missionEnergyWh | 3.407 | 5.0012 | [0.7435,9.5148] | [0.7283,9.5223] | [0.5012,10.1722] | [1.5423,9.5058] | [0.8299,9.5281] | [0.8558,9.4854] | 0.1359 / 0.151 | yes | 0.0156 |
| wingtip-tilt | enduranceMin | -4.9417 | -6.8081 | [-11.6241,-2.0197] | [-11.6278,-1.9977] | [-12.2276,-1.509] | [-11.5176,-2.8538] | [-11.4451,-2.1349] | [-11.4302,-2.1249] | 0.1524 / 0.1721 | yes | 0.0039 |
| wingtip-tilt | cruisePowerW | 2.9188 | 4.5763 | [0.0536,9.5131] | [0.0449,9.523] | [-0.2313,10.192] | [0.7911,9.3716] | [0.246,9.425] | [0.2527,9.38] | 0.1656 / 0.1831 | yes | 0.0469 |
| wingtip-tilt | hoverPowerW | 7.392 | 8.1037 | [5.9812,10.1686] | [5.9686,10.1712] | [5.5417,10.6063] | [6.0524,10.4697] | [5.9134,10.0727] | [5.9721,10.0949] | 0.0942 / 0.1094 | yes | 0 |
| wingtip-tilt | tw | -4.791 | -4.952 | [-6.0754,-3.9352] | [-6.0812,-3.9349] | [-6.2155,-3.8394] | [-6.0794,-3.9288] | [-6.0739,-3.9021] | [-6.0821,-3.9059] | 0.0521 / 0.0383 | yes | 0 |
| wingtip-tilt | twBalanced | -4.818 | -5.1115 | [-6.7188,-3.6226] | [-6.7397,-3.6202] | [-6.8837,-3.5123] | [-6.6386,-3.6345] | [-6.6501,-3.6188] | [-6.6843,-3.6201] | 0.0848 / 0.0446 | yes | 0 |
| wingtip-tilt | twBalancedWorst | -4.8179 | -5.1115 | [-6.7188,-3.6225] | [-6.7397,-3.6202] | [-6.8837,-3.5123] | [-6.6386,-3.6345] | [-6.6501,-3.6188] | [-6.6843,-3.6201] | 0.0848 / 0.0446 | yes | 0 |
| wide-booms | missionEnergyWh | 0.1568 | 0.1515 | [0.0425,0.2651] | [0.0423,0.2657] | [0.0164,0.2847] | [0.0437,0.2741] | [0.0427,0.2648] | [0.0429,0.2636] | 0.0061 / 0.0041 | yes | 0.0156 |
| wide-booms | enduranceMin | -0.2938 | -0.2825 | [-0.4553,-0.1368] | [-0.4564,-0.1358] | [-0.4804,-0.1086] | [-0.4773,-0.1394] | [-0.4506,-0.1396] | [-0.4434,-0.1394] | 0.0084 / 0.0078 | yes | 0.0039 |
| wide-booms | cruisePowerW | 0.1016 | 0.0941 | [-0.0168,0.2011] | [-0.0183,0.2013] | [-0.0384,0.2166] | [-0.0145,0.2114] | [-0.0151,0.2007] | [-0.0156,0.2] | 0.0057 / 0.0038 | yes | 0.0879 |
| wide-booms | hoverPowerW | 0.6885 | 0.6877 | [0.4775,0.8992] | [0.477,0.8994] | [0.4594,0.9176] | [0.4715,0.8839] | [0.4804,0.8987] | [0.4792,0.8976] | 0.0038 / 0.0045 | yes | 0 |
| wide-booms | tw | -0.4711 | -0.4754 | [-0.6204,-0.326] | [-0.6206,-0.3258] | [-0.6317,-0.3129] | [-0.61,-0.3204] | [-0.6206,-0.3285] | [-0.6202,-0.3277] | 0.0044 / 0.0034 | yes | 0 |
| wide-booms | twBalanced | -0.4754 | -0.4739 | [-0.5992,-0.3469] | [-0.5992,-0.3464] | [-0.6114,-0.3369] | [-0.5977,-0.3431] | [-0.6016,-0.3492] | [-0.5987,-0.3483] | 0.0041 / 0.0027 | yes | 0 |
| wide-booms | twBalancedWorst | -0.4754 | -0.4739 | [-0.5992,-0.3469] | [-0.5992,-0.3464] | [-0.6115,-0.3369] | [-0.5978,-0.3431] | [-0.6016,-0.3493] | [-0.5988,-0.3483] | 0.0041 / 0.0027 | yes | 0 |
| long-front-arm | missionEnergyWh | 0.3083 | 0.3042 | [0.1779,0.4346] | [0.1777,0.4351] | [0.1614,0.4628] | [0.1721,0.4548] | [0.1759,0.4477] | [0.1774,0.4367] | 0.0046 / 0.0074 | yes | 0 |
| long-front-arm | enduranceMin | -0.4257 | -0.42 | [-0.6273,-0.237] | [-0.6283,-0.236] | [-0.6673,-0.2139] | [-0.6255,-0.2372] | [-0.6431,-0.2268] | [-0.6311,-0.2303] | 0.0132 / 0.0085 | yes | 0 |
| long-front-arm | cruisePowerW | 0.2826 | 0.2831 | [0.1595,0.4071] | [0.1583,0.4075] | [0.143,0.4243] | [0.1484,0.4086] | [0.1498,0.4085] | [0.1575,0.4074] | 0.0066 / 0.006 | yes | 0 |
| long-front-arm | hoverPowerW | 0.4666 | 0.4638 | [0.0526,0.8787] | [0.0488,0.8788] | [-0.004,0.9665] | [0.0372,0.8376] | [0.0473,0.8799] | [0.072,0.864] | 0.0245 / 0.0277 | yes | 0.0332 |
| long-front-arm | tw | -0.7683 | -0.7684 | [-0.8656,-0.6725] | [-0.8658,-0.6723] | [-0.8701,-0.6629] | [-0.8617,-0.6747] | [-0.8659,-0.6726] | [-0.8661,-0.6717] | 0.0021 / 0.0029 | yes | 0 |
| long-front-arm | twBalanced | 5.8776 | 5.3709 | [-0.5211,7.3324] | [-0.5294,7.338] | [-1.8575,7.4459] | [-1.708,7.3513] | [-0.997,7.3684] | [-0.5271,7.358] | 0.3928 / 0.0375 | yes | 0.0664 |
| long-front-arm | twBalancedWorst | 5.8776 | 5.3709 | [-0.5211,7.3324] | [-0.5293,7.338] | [-1.8574,7.446] | [-1.708,7.3514] | [-0.9969,7.3685] | [-0.5271,7.358] | 0.3928 / 0.0375 | yes | 0.0664 |
| short-pods | missionEnergyWh | 0.731 | 0.7281 | [-5.2582,6.3882] | [-5.3001,6.4216] | [-6.1662,7.7237] | [-5.3841,7.9516] | [-5.6452,7.7285] | [-5.3982,6.9698] | 0.2712 / 0.379 | yes | 0.4297 |
| short-pods | enduranceMin | 0.0064 | 0.1583 | [-6.2399,7.3655] | [-6.2512,7.4159] | [-7.5824,8.6842] | [-7.8282,7.4937] | [-7.5909,7.6702] | [-6.56,7.5957] | 0.3491 / 0.3566 | yes | 0.4902 |
| short-pods | cruisePowerW | 1.4753 | 1.5103 | [-5.3365,7.9831] | [-5.3561,8.0043] | [-6.3406,9.4651] | [-5.6013,9.6899] | [-5.7203,9.4681] | [-5.3944,8.5086] | 0.2729 / 0.4408 | yes | 0.3613 |
| short-pods | hoverPowerW | -5.2662 | -5.2538 | [-8.2135,-2.3301] | [-8.2199,-2.3274] | [-8.9555,-1.7715] | [-7.8999,-2.4051] | [-7.9819,-2.2818] | [-8.2182,-2.3375] | 0.1716 / 0.1668 | yes | 0.002 |
| short-pods | tw | 8.9239 | 8.2896 | [5.888,10.279] | [5.887,10.2848] | [5.3063,10.7065] | [5.647,10.1962] | [5.8884,10.2769] | [5.8912,10.273] | 0.1372 / 0.126 | yes | 0 |
| short-pods | twBalanced | 12.9104 | 12.393 | [6.2399,18.7841] | [6.2275,18.808] | [4.6302,19.7384] | [4.8454,17.3913] | [6.2009,18.1991] | [6.2309,18.7271] | 0.4471 / 0.2973 | yes | 0.002 |
| short-pods | twBalancedWorst | 7.1845 | 9.0032 | [3.001,15.196] | [2.9957,15.2621] | [1.7744,16.2544] | [1.4447,14.4537] | [2.2223,14.849] | [2.8753,15.0394] | 0.2848 / 0.3115 | yes | 0.0059 |
| underslung-lift | missionEnergyWh | -0.0687 | -0.0625 | [-0.1305,-0.0147] | [-0.1317,-0.0145] | [-0.1417,-0.0055] | [-0.1376,-0.0156] | [-0.1326,-0.014] | [-0.1267,-0.0129] | 0.0043 / 0.0024 | yes | 0.0117 |
| underslung-lift | enduranceMin | 0.2464 | 0.2338 | [0.1215,0.426] | [0.1213,0.4278] | [0.1007,0.4691] | [0.1298,0.4397] | [0.1271,0.4355] | [0.1218,0.4273] | 0.006 / 0.0119 | yes | 0 |
| underslung-lift | cruisePowerW | 0.0397 | 0.0396 | [0.0244,0.0644] | [0.0244,0.0647] | [0.023,0.0701] | [0.0232,0.0657] | [0.0243,0.0645] | [0.0247,0.0656] | 0.0006 / 0.0019 | yes | 0 |
| underslung-lift | hoverPowerW | -1.0158 | -0.9885 | [-1.5615,-0.6134] | [-1.5657,-0.6093] | [-1.633,-0.547] | [-1.5993,-0.6279] | [-1.5937,-0.6218] | [-1.5645,-0.6168] | 0.0321 / 0.0144 | yes | 0 |
| underslung-lift | tw | 0 | 0 | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | 0 / 0 | yes | — |
| underslung-lift | twBalanced | 0 | 0 | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | 0 / 0 | yes | — |
| underslung-lift | twBalancedWorst | 0 | 0 | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | 0 / 0 | yes | — |
| canted-lift | missionEnergyWh | 0.1251 | 0.1259 | [0.0966,0.16] | [0.0964,0.1606] | [0.0915,0.1653] | [0.0985,0.1593] | [0.098,0.159] | [0.0968,0.1592] | 0.001 / 0.0016 | yes | 0 |
| canted-lift | enduranceMin | -0.3274 | -0.3253 | [-0.4468,-0.2491] | [-0.4474,-0.2486] | [-0.4773,-0.2375] | [-0.4334,-0.2534] | [-0.4367,-0.2514] | [-0.4436,-0.2516] | 0.008 / 0.0035 | yes | 0 |
| canted-lift | cruisePowerW | 0.0022 | 0.0022 | [0.0011,0.0033] | [0.0011,0.0033] | [0.001,0.0035] | [0.0012,0.0032] | [0.0011,0.0033] | [0.0011,0.0033] | 0 / 0 | yes | 0 |
| canted-lift | hoverPowerW | 1.133 | 1.133 | [0.9159,1.3717] | [0.9159,1.3719] | [0.8971,1.3918] | [0.9314,1.3473] | [0.9283,1.3591] | [0.9167,1.3692] | 0.0076 / 0.0081 | yes | 0 |
| canted-lift | tw | 0 | 0 | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | [0,0] | 0 / 0 | yes | — |
| canted-lift | twBalanced | -0.0001 | 0 | [-0.0001,0.0001] | [-0.0001,0.0001] | [-0.0002,0.0001] | [-0.0002,0.0001] | [-0.0002,0.0001] | [-0.0001,0.0001] | 0 / 0 | yes | 0.3027 |
| canted-lift | twBalancedWorst | 0 | 0 | [-0.0001,0.0001] | [-0.0001,0.0001] | [-0.0002,0.0002] | [-0.0002,0.0001] | [-0.0001,0.0001] | [-0.0001,0.0001] | 0 / 0 | yes | — |
| low-boom | missionEnergyWh | 1.7246 | 1.8703 | [1.1243,3.2872] | [1.1175,3.3042] | [1.0277,3.5181] | [1.1085,3.0796] | [1.1311,3.0965] | [1.1172,3.1229] | 0.0281 / 0.0721 | yes | 0 |
| low-boom | enduranceMin | -2.2364 | -2.4186 | [-3.9298,-1.5674] | [-3.9359,-1.5661] | [-4.1503,-1.4623] | [-3.8612,-1.5414] | [-3.6804,-1.5682] | [-3.7767,-1.5577] | 0.0688 / 0.035 | yes | 0 |
| low-boom | cruisePowerW | 1.6978 | 1.8418 | [1.0257,3.4361] | [1.0235,3.4472] | [0.9305,3.7053] | [1.0038,3.2161] | [1.0215,3.2311] | [1.0238,3.2911] | 0.0295 / 0.0776 | yes | 0 |
| low-boom | hoverPowerW | 1.8744 | 1.9404 | [1.5795,2.3326] | [1.5793,2.3329] | [1.5404,2.3729] | [1.5467,2.3708] | [1.5609,2.3411] | [1.564,2.3454] | 0.0117 / 0.0126 | yes | 0 |
| low-boom | tw | -1.1785 | -1.2288 | [-1.4715,-0.9946] | [-1.4717,-0.9933] | [-1.5016,-0.9745] | [-1.4847,-0.987] | [-1.4777,-0.9856] | [-1.4791,-0.9915] | 0.0076 / 0.007 | yes | 0 |
| low-boom | twBalanced | -1.185 | -1.2605 | [-1.6228,-0.9192] | [-1.6244,-0.9188] | [-1.6712,-0.8777] | [-1.6448,-0.9071] | [-1.6383,-0.8849] | [-1.6364,-0.9014] | 0.0128 / 0.0107 | yes | 0 |
| low-boom | twBalancedWorst | -1.185 | -1.2605 | [-1.6228,-0.9192] | [-1.6244,-0.9188] | [-1.6712,-0.8777] | [-1.6448,-0.9072] | [-1.6383,-0.8849] | [-1.6363,-0.9014] | 0.0128 / 0.0107 | yes | 0 |
| swap-pusher | missionEnergyWh | -2.1435 | -0.0838 | [-1.9068,1.9534] | [-1.9075,1.9585] | [-2.0676,2.1653] | [-1.8707,2.0333] | [-1.9065,2.016] | [-1.9073,1.9342] | 0.0479 / 0.0639 | NO | 0.4746 |
| swap-pusher | enduranceMin | 3.1577 | 0.6997 | [-1.5645,2.9993] | [-1.5647,3.0091] | [-1.8123,3.2389] | [-1.6111,2.9043] | [-1.5698,3.0886] | [-1.5583,3.0065] | 0.0846 / 0.0816 | NO | 0.3594 |
| swap-pusher | cruisePowerW | -1.8331 | 0.4689 | [-1.5486,2.7177] | [-1.5675,2.738] | [-1.7627,2.8998] | [-1.4611,2.8269] | [-1.5676,2.7699] | [-1.5624,2.6968] | 0.0624 / 0.0624 | NO | 0.6152 |
| swap-pusher | hoverPowerW | -4.1157 | -4.004 | [-5.0706,-2.9346] | [-5.0719,-2.9312] | [-5.3217,-2.7268] | [-5.0971,-3.0147] | [-5.0767,-3.0319] | [-5.0954,-2.9293] | 0.054 / 0.0485 | yes | 0 |
| swap-pusher | tw | 1.8143 | 1.7293 | [1.3187,2.1311] | [1.3164,2.1326] | [1.282,2.1829] | [1.3504,2.1321] | [1.3235,2.13] | [1.3212,2.1352] | 0.0148 / 0.0157 | yes | 0 |
| swap-pusher | twBalanced | 3.2294 | 2.9211 | [-2.107,8.4079] | [-2.1402,8.4358] | [-3.0371,9.198] | [-2.3731,8.8317] | [-1.6671,8.6959] | [-2.0309,8.4282] | 0.2691 / 0.2629 | yes | 0.1816 |
| swap-pusher | twBalancedWorst | 3.2293 | 2.9211 | [-2.107,8.4078] | [-2.1402,8.4357] | [-3.0371,9.198] | [-2.3731,8.8317] | [-1.6671,8.696] | [-2.0308,8.4281] | 0.2691 / 0.2629 | yes | 0.1816 |
| tailboom-bars | missionEnergyWh | 0.0059 | 0.0353 | [-0.1117,0.1992] | [-0.1121,0.2006] | [-0.1233,0.2214] | [-0.1156,0.206] | [-0.1149,0.1871] | [-0.1152,0.1866] | 0.005 / 0.0095 | yes | 0.3809 |
| tailboom-bars | enduranceMin | 0.115 | 0.0626 | [-0.1885,0.3161] | [-0.1937,0.3163] | [-0.2363,0.3548] | [-0.1917,0.3472] | [-0.1837,0.3417] | [-0.178,0.3336] | 0.0147 / 0.0125 | yes | 0.3672 |
| tailboom-bars | cruisePowerW | 0.1048 | 0.1202 | [0.0112,0.2634] | [0.0106,0.2644] | [-0.0042,0.2908] | [0.0039,0.2541] | [0.0039,0.25] | [0.0048,0.2529] | 0.0044 / 0.0088 | yes | 0.0332 |
| tailboom-bars | hoverPowerW | -0.7568 | -0.671 | [-1.2862,-0.0853] | [-1.2864,-0.0838] | [-1.372,-0.0153] | [-1.2995,-0.0691] | [-1.3403,-0.0739] | [-1.3244,-0.0842] | 0.0321 / 0.0186 | yes | 0.0195 |
| tailboom-bars | tw | -0.0128 | -0.0866 | [-0.4361,0.2641] | [-0.4362,0.265] | [-0.4806,0.2918] | [-0.4311,0.2709] | [-0.4209,0.2715] | [-0.4293,0.2691] | 0.0125 / 0.0085 | yes | 0.3691 |
| tailboom-bars | twBalanced | -0.0139 | 0.017 | [-0.1752,0.193] | [-0.1786,0.1932] | [-0.2092,0.2082] | [-0.1789,0.2073] | [-0.1831,0.1979] | [-0.1848,0.1954] | 0.0107 / 0.0059 | yes | 0.5508 |
| tailboom-bars | twBalancedWorst | -0.0138 | 0.017 | [-0.1752,0.193] | [-0.1786,0.1932] | [-0.2092,0.2082] | [-0.1789,0.2073] | [-0.1831,0.1979] | [-0.1848,0.1954] | 0.0107 / 0.0059 | yes | 0.5508 |
| collective-shaft | missionEnergyWh | 4.8992 | 5.7323 | [3.5806,8.0823] | [3.5727,8.089] | [3.3793,8.5621] | [3.5939,8.1959] | [3.5666,8.0944] | [3.5748,8.0765] | 0.0582 / 0.0722 | yes | 0 |
| collective-shaft | enduranceMin | -6.8636 | -7.9413 | [-11.1727,-5.1368] | [-11.1752,-5.1125] | [-11.8641,-4.9053] | [-11.8467,-5.0346] | [-11.2175,-4.9906] | [-11.1683,-5.1098] | 0.2489 / 0.0898 | yes | 0 |
| collective-shaft | cruisePowerW | 4.311 | 5.1714 | [2.9635,7.6038] | [2.9499,7.6121] | [2.8125,7.7778] | [2.9986,7.6861] | [2.919,7.616] | [2.9424,7.6124] | 0.0549 / 0.0872 | yes | 0 |
| collective-shaft | hoverPowerW | 9.6971 | 10.545 | [8.0735,14.0811] | [8.0545,14.0938] | [7.7749,14.423] | [7.9936,14.2488] | [8.0192,14.1554] | [8.0067,14.0903] | 0.1439 / 0.2268 | yes | 0 |
| collective-shaft | tw | -2.7488 | -2.9049 | [-3.7902,-2.0443] | [-3.7969,-2.0439] | [-3.9274,-1.9239] | [-3.852,-2.0698] | [-3.8014,-2.0595] | [-3.77,-2.044] | 0.0351 / 0.0349 | yes | 0 |
| collective-shaft | twBalanced | -3.2953 | -3.6988 | [-5.8151,-1.6451] | [-5.8176,-1.6295] | [-6.1657,-1.3805] | [-5.9203,-1.7106] | [-5.8786,-1.5992] | [-5.8107,-1.6338] | 0.0946 / 0.1304 | yes | 0 |
| collective-shaft | twBalancedWorst | -3.2953 | -3.6988 | [-5.8151,-1.6451] | [-5.8176,-1.6295] | [-6.1657,-1.3805] | [-5.9203,-1.7106] | [-5.8786,-1.5992] | [-5.8107,-1.6337] | 0.0946 / 0.1304 | yes | 0 |

## 4. Largest drivers per variant (Spearman ρ of the paired Δ with each input dimension)

| variant | metric | top drivers (entry [key] ρ) |
|---|---|---|
| wingtip-tilt | missionEnergyWh | placement.nacelleDrag [wingtip-tilt] 0.9628; placement.structureMass [wingtip-tilt] 0.1908; drag.booms [shared] 0.1295; placement.structureMass [swap-pusher] -0.1132; hover.installation [tilt-2p2] 0.1024 |
| wingtip-tilt | cruisePowerW | placement.nacelleDrag [wingtip-tilt] 0.9696; placement.structureMass [wingtip-tilt] 0.1564; drag.booms [shared] 0.1326; placement.structureMass [swap-pusher] -0.1142; battery.arrheniusB [shared] 0.1 |
| wingtip-tilt | hoverPowerW | placement.structureMass [wingtip-tilt] 0.7678; placement.nacelleDrag [wingtip-tilt] 0.4931; placement.harnessMass [wingtip-tilt] 0.2304; mass.structureShared [shared] 0.2237; mass.structureDesign [tilt-2p2] 0.1788 |
| wingtip-tilt | enduranceMin | placement.nacelleDrag [wingtip-tilt] -0.9427; placement.structureMass [wingtip-tilt] -0.2355; drag.booms [shared] -0.1316; hover.installation [tilt-2p2] -0.1298; battery.arrheniusB [shared] -0.118 |
| wingtip-tilt | twBalanced | placement.structureMass [wingtip-tilt] -0.9162; mass.structureShared [shared] -0.2716; placement.harnessMass [wingtip-tilt] -0.204; mass.structureDesign [tilt-2p2] -0.2022; drag.miscDesign [tilt-2p2] -0.1316 |
| wide-booms | missionEnergyWh | placement.harnessMass [wide-booms] 0.7353; cg.x [tilt-2p2] -0.3796; mass.structureShared [shared] 0.322; mass.tiltHardware [tilt-2p2] -0.2841; mass.avionics [shared] -0.175 |
| wide-booms | cruisePowerW | placement.harnessMass [wide-booms] 0.59; cg.x [tilt-2p2] -0.4831; mass.structureShared [shared] 0.3663; mass.tiltHardware [tilt-2p2] -0.3646; mass.avionics [shared] -0.2008 |
| wide-booms | hoverPowerW | placement.harnessMass [wide-booms] 0.9824; mass.structureDesign [tilt-2p2] -0.1558; esc.eff [shared] -0.124; mass.miscFrac [shared] -0.0916; placement.structureMass [swap-pusher] 0.0826 |
| wide-booms | enduranceMin | placement.harnessMass [wide-booms] -0.8097; mass.structureShared [shared] -0.3102; cg.x [tilt-2p2] 0.2843; mass.tiltHardware [tilt-2p2] 0.2107; mass.avionics [shared] 0.1432 |
| wide-booms | twBalanced | placement.harnessMass [wide-booms] -0.9889; esc.eff [shared] 0.1235; mass.miscFrac [shared] 0.1038; placement.structureMass [swap-pusher] -0.1013; mass.structureDesign [tilt-2p2] 0.0943 |
| long-front-arm | missionEnergyWh | drag.nacelles [shared] -0.5791; placement.harnessMass [long-front-arm] 0.567; mass.structureShared [shared] 0.2893; mass.structureDesign [tilt-2p2] 0.2117; prop.typeHover [16×10 carbon folding (cruise-biased tilt)] -0.2109 |
| long-front-arm | cruisePowerW | drag.nacelles [shared] -0.6674; placement.harnessMass [long-front-arm] 0.5035; mass.structureShared [shared] 0.2533; mass.tiltHardware [tilt-2p2] 0.2427; drag.buildup [shared] -0.2116 |
| long-front-arm | hoverPowerW | prop.typeHover [16×10 carbon folding (cruise-biased tilt)] -0.5877; prop.typeHover [20×6.5 carbon (lift)] 0.5614; placement.harnessMass [long-front-arm] 0.393; cg.x [tilt-2p2] -0.2233; mass.structureDesign [tilt-2p2] 0.2106 |
| long-front-arm | enduranceMin | placement.harnessMass [long-front-arm] -0.5542; drag.nacelles [shared] 0.4424; prop.typeHover [20×6.5 carbon (lift)] -0.3564; prop.typeHover [16×10 carbon folding (cruise-biased tilt)] 0.3392; mass.structureShared [shared] -0.3203 |
| long-front-arm | twBalanced | cg.x [tilt-2p2] 0.565; mass.tiltHardware [tilt-2p2] 0.4213; mass.avionics [shared] 0.2638; mass.structureShared [shared] -0.2416; prop.typeHover [16×10 carbon folding (cruise-biased tilt)] 0.1743 |
| short-pods | missionEnergyWh | prop.typeCruise [18×11 carbon folding (cruise-biased)] 0.6916; prop.typeCruise [16×10 carbon folding (cruise-biased tilt)] -0.6511; drag.buildup [shared] -0.1602; drag.fuselageShape [fuselage 1×0.22×0.18] -0.1223; drag.misc [shared] -0.1205 |
| short-pods | cruisePowerW | prop.typeCruise [18×11 carbon folding (cruise-biased)] 0.6904; prop.typeCruise [16×10 carbon folding (cruise-biased tilt)] -0.6543; drag.buildup [shared] -0.162; drag.fuselageShape [fuselage 1×0.22×0.18] -0.1274; drag.misc [shared] -0.1225 |
| short-pods | hoverPowerW | prop.typeHover [18×11 carbon folding (cruise-biased)] 0.7378; prop.typeHover [16×10 carbon folding (cruise-biased tilt)] -0.6581; placement.harnessMass [collective-shaft] 0.0729; aero.finish [shared] -0.0728; mass.wiringFrac [tilt-2p2] 0.0714 |
| short-pods | enduranceMin | prop.typeCruise [18×11 carbon folding (cruise-biased)] -0.6799; prop.typeCruise [16×10 carbon folding (cruise-biased tilt)] 0.651; drag.buildup [shared] 0.1627; prop.typeHover [18×11 carbon folding (cruise-biased)] -0.1281; drag.misc [shared] 0.1239 |
| short-pods | twBalanced | cg.x [tilt-2p2] 0.457; mass.tiltHardware [tilt-2p2] 0.3849; prop.typeHover [16×10 carbon folding (cruise-biased tilt)] 0.2525; mass.avionics [shared] 0.2157; prop.typeHover [18×11 carbon folding (cruise-biased)] -0.2083 |
| underslung-lift | missionEnergyWh | drag.boomDownload [shared] -0.561; drag.booms [shared] -0.5379; drag.interferenceQ [tilt-2p2] -0.2328; drag.buildup [shared] -0.223; mass.tiltHardware [tilt-2p2] 0.2057 |
| underslung-lift | cruisePowerW | cg.x [tilt-2p2] 0.4766; drag.nacelles [shared] 0.4343; mass.tiltHardware [tilt-2p2] 0.4211; rotor.stoppedIndexing [tilt-2p2] 0.413; rotor.stoppedModel [shared] 0.2956 |
| underslung-lift | hoverPowerW | drag.boomDownload [shared] -0.6106; drag.booms [shared] -0.5896; drag.buildup [shared] -0.3495; drag.interferenceQ [tilt-2p2] -0.3266; mass.tiltHardware [tilt-2p2] 0.1018 |
| underslung-lift | enduranceMin | drag.boomDownload [shared] 0.5711; drag.booms [shared] 0.5328; drag.buildup [shared] 0.322; drag.interferenceQ [tilt-2p2] 0.2822; mass.structureShared [shared] 0.2045 |
| underslung-lift | twBalanced | constant Δ (no spread) |
| canted-lift | missionEnergyWh | placement.cantError [canted-lift] 0.7612; prop.typeHover [20×6.5 carbon (lift)] 0.2887; prop.bemtHover [shared] 0.25; prop.bemtCruise [shared] -0.197; mass.structureShared [shared] 0.194 |
| canted-lift | cruisePowerW | mass.tiltHardware [tilt-2p2] -0.6273; cg.x [tilt-2p2] -0.5789; placement.cantError [canted-lift] 0.3953; mass.avionics [shared] -0.2355; mass.wiringFrac [tilt-2p2] -0.1765 |
| canted-lift | hoverPowerW | placement.cantError [canted-lift] 0.943; prop.typeHover [20×6.5 carbon (lift)] 0.2321; cg.x [tilt-2p2] -0.1524; mass.tiltHardware [tilt-2p2] -0.132; placement.structureMass [low-boom] -0.1308 |
| canted-lift | enduranceMin | placement.cantError [canted-lift] -0.6982; battery.cellR0 [shared] -0.3994; mass.structureShared [shared] -0.293; prop.typeHover [20×6.5 carbon (lift)] -0.2777; prop.bemtHover [shared] -0.2768 |
| canted-lift | twBalanced | mass.batteryOverhead [shared] 0.0803; drag.podExcrescence [shared] -0.0779; placement.harnessMass [wingtip-tilt] -0.0775; placement.harnessMass [swap-pusher] -0.0774; prop.typeCruise [16×10 carbon folding (cruise-biased tilt)] -0.0765 |
| low-boom | missionEnergyWh | placement.standInDrag [low-boom] 0.6944; drag.gear [default skids] 0.6682; placement.structureMass [low-boom] 0.2452; placement.structureMass [collective-shaft] -0.1264; motor.Rm [T-Motor MN501-S KV360] 0.1231 |
| low-boom | cruisePowerW | placement.standInDrag [low-boom] 0.6966; drag.gear [default skids] 0.6759; placement.structureMass [low-boom] 0.2046; placement.structureMass [collective-shaft] -0.1292; motor.Rm [T-Motor MN501-S KV360] 0.1244 |
| low-boom | hoverPowerW | placement.structureMass [low-boom] 0.9521; mass.structureShared [shared] -0.1787; placement.cantError [canted-lift] -0.124; placement.standInDrag [low-boom] 0.1144; drag.buildup [shared] 0.1045 |
| low-boom | enduranceMin | placement.standInDrag [low-boom] -0.6842; drag.gear [default skids] -0.6523; placement.structureMass [low-boom] -0.2882; motor.Rm [T-Motor MN501-S KV360] -0.1303; placement.structureMass [collective-shaft] 0.1148 |
| low-boom | twBalanced | placement.structureMass [low-boom] -0.9704; mass.structureShared [shared] 0.1312; placement.cantError [canted-lift] 0.1197; placement.standInDrag [low-boom] -0.1139; placement.harnessMass [low-boom] -0.1063 |
| swap-pusher | missionEnergyWh | placement.pusherWake [swap-pusher] 0.9772; prop.bemtHover [shared] -0.1571; drag.booms [shared] -0.1142; placement.harnessMass [collective-shaft] 0.1022; mass.tiltHardware [tilt-2p2] -0.0931 |
| swap-pusher | cruisePowerW | placement.pusherWake [swap-pusher] 0.9831; prop.bemtHover [shared] -0.1374; placement.harnessMass [collective-shaft] 0.1039; drag.booms [shared] -0.0973; mass.miscFrac [shared] 0.0968 |
| swap-pusher | hoverPowerW | placement.structureMass [swap-pusher] 0.6017; cg.x [tilt-2p2] -0.4244; drag.boomDownload [shared] -0.3733; drag.booms [shared] -0.3281; drag.interferenceQ [tilt-2p2] -0.2602 |
| swap-pusher | enduranceMin | placement.pusherWake [swap-pusher] -0.9605; prop.bemtHover [shared] 0.1803; drag.booms [shared] 0.1385; placement.structureMass [swap-pusher] -0.1176; mass.structureShared [shared] 0.0973 |
| swap-pusher | twBalanced | cg.x [tilt-2p2] 0.8273; mass.structureShared [shared] -0.3677; mass.avionics [shared] 0.297; placement.structureMass [swap-pusher] -0.2499; mass.structureDesign [tilt-2p2] -0.176 |
| tailboom-bars | missionEnergyWh | placement.structureMass [tailboom-bars] 0.9339; drag.boomDownload [shared] -0.1912; placement.harnessMass [tailboom-bars] -0.1596; drag.booms [shared] 0.1367; mass.structureShared [shared] 0.1046 |
| tailboom-bars | cruisePowerW | placement.structureMass [tailboom-bars] 0.8138; drag.booms [shared] 0.3993; drag.interferenceQ [tilt-2p2] 0.1865; mass.structureShared [shared] 0.165; placement.harnessMass [tailboom-bars] -0.1401 |
| tailboom-bars | hoverPowerW | placement.structureMass [tailboom-bars] 0.7976; drag.boomDownload [shared] -0.3749; drag.booms [shared] -0.3352; drag.buildup [shared] -0.2922; drag.interferenceQ [tilt-2p2] -0.1711 |
| tailboom-bars | enduranceMin | placement.structureMass [tailboom-bars] -0.931; drag.boomDownload [shared] 0.2726; placement.harnessMass [tailboom-bars] 0.1612; drag.buildup [shared] 0.1466; prop.bemtHover [shared] 0.1008 |
| tailboom-bars | twBalanced | placement.structureMass [tailboom-bars] 0.745; mass.structureShared [shared] -0.5673; mass.structureDesign [tilt-2p2] -0.2678; mass.batteryOverhead [shared] 0.2217; placement.cantError [collective-shaft] 0.1236 |
| collective-shaft | missionEnergyWh | placement.standInDrag [collective-shaft] 0.9275; placement.structureMass [collective-shaft] 0.2491; drag.buildup [shared] 0.219; mass.tiltHardware [tilt-2p2] -0.1149; prop.typeHover [20×6.5 carbon (lift)] -0.1137 |
| collective-shaft | cruisePowerW | placement.standInDrag [collective-shaft] 0.9426; drag.buildup [shared] 0.2238; placement.structureMass [collective-shaft] 0.1971; prop.typeHover [20×6.5 carbon (lift)] -0.1203; avionics.power [shared] -0.1066 |
| collective-shaft | hoverPowerW | placement.standInDrag [collective-shaft] 0.6474; placement.structureMass [collective-shaft] 0.548; drag.boomDownload [shared] 0.3119; mass.tiltHardware [tilt-2p2] -0.2175; drag.buildup [shared] 0.2124 |
| collective-shaft | enduranceMin | placement.standInDrag [collective-shaft] -0.8751; placement.structureMass [collective-shaft] -0.2936; battery.cellR0 [shared] -0.2267; drag.buildup [shared] -0.2246; prop.bemtHover [shared] -0.165 |
| collective-shaft | twBalanced | placement.structureMass [collective-shaft] -0.8748; mass.tiltHardware [tilt-2p2] 0.3495; mass.miscFrac [shared] 0.107; hover.installation [tilt-2p2] -0.0965; prop.typeHover [18×11 carbon folding (cruise-biased)] -0.0918 |

## 5. Notes and plausibility

- nominal Δ outside its own 90 % interval: swap-pusher missionEnergyWh (nominal -2.1435, 90 % [-1.9068,1.9534]); swap-pusher enduranceMin (nominal 3.1577, 90 % [-1.5645,2.9993]); swap-pusher cruisePowerW (nominal -1.8331, 90 % [-1.5486,2.7177]) — the 'inconclusive' test compares the flown Δ with this nominal Δ, so a skewed input distribution (median ≠ nominal) matters there.
- decision-relevant 90 % endpoint (the one nearer zero) crossing zero or moving by > 0.25 pt between 256 and 512 draws: long-front-arm twBalanced ([-0.997,7.3684] → [-0.5211,7.3324]); long-front-arm twBalancedWorst ([-0.9969,7.3685] → [-0.5211,7.3324]); short-pods missionEnergyWh ([-5.6452,7.7285] → [-5.2582,6.3882]); short-pods enduranceMin ([-7.5909,7.6702] → [-6.2399,7.3655]); short-pods cruisePowerW ([-5.7203,9.4681] → [-5.3365,7.9831]); short-pods twBalancedWorst ([2.2223,14.849] → [3.001,15.196]); swap-pusher twBalanced ([-1.6671,8.6959] → [-2.107,8.4079]); swap-pusher twBalancedWorst ([-1.6671,8.696] → [-2.107,8.4078])
- interval end within 2 bootstrap SE of zero for a quantity with |nominal Δ| ≥ 1 % (whether "the interval excludes zero" is marginal there): wingtip-tilt cruisePowerW ([0.0536,9.5131], SE 0.1656 / 0.1831); long-front-arm twBalanced ([-0.5211,7.3324], SE 0.3928 / 0.0375); long-front-arm twBalancedWorst ([-0.5211,7.3324], SE 0.3928 / 0.0375)
- paired Δ dominated by a component draw the reference does not share (D3 item 1: the variant's own component has its own draw): short-pods missionEnergyWh (prop.typeCruise [18×11 carbon folding (cruise-biased)] ρ 0.6916); short-pods cruisePowerW (prop.typeCruise [18×11 carbon folding (cruise-biased)] ρ 0.6904); short-pods hoverPowerW (prop.typeHover [18×11 carbon folding (cruise-biased)] ρ 0.7378); short-pods enduranceMin (prop.typeCruise [18×11 carbon folding (cruise-biased)] ρ -0.6799)
- top-5 "drivers" that act on neither the variant nor the reference (spurious: random LHS column correlation, no correlation control in latinHypercube; largest |ρ| 0.131): 17 entries, e.g. wingtip-tilt missionEnergyWh: placement.structureMass [swap-pusher] -0.1132; wingtip-tilt cruisePowerW: placement.structureMass [swap-pusher] -0.1142; wide-booms hoverPowerW: placement.structureMass [swap-pusher] 0.0826; wide-booms twBalanced: placement.structureMass [swap-pusher] -0.1013. Drivers with |ρ| below ≈ 0.17 are not interpretable.
- The nominal Δ is the unperturbed model (evaluateDraw with u = null → applyValues(null)), i.e. every placement input at its model value — pusher-wake loss 0 of U(0, 6 %), nacelle / stand-in drag ×1.0 of U(×0.5, ×2.0), structure mass ×1.0 of U(×0.8, ×1.3) — not at its median. For one-sided inputs the nominal therefore sits in a tail of the paired distribution (swap-pusher: at the no-loss end; wingtip-tilt, collective-shaft, low-boom: below the median). The flown campaign uses the same model values, so the inconclusive test (flown vs nominal) compares like with like; the interval carries the input ranges.
- summarizePlacement (src/analysis/uncertainty.js) drops non-finite draw values before taking quantiles, which differs from "infeasible draws are counted, never dropped" (§4.5); it has no effect here because no draw of any design is infeasible or missing (n = 512 everywhere; this audit re-derives every interval with infeasible draws counted on the worse side and gets identical numbers).
- more than 5 % of the draws on the other side of zero from a nominal |Δ| > 1 %: wide-booms vStall (11.1 %); long-front-arm twBalanced (6.6 %); long-front-arm twBalancedWorst (6.6 %); short-pods cruisePowerW (36.1 %); swap-pusher missionEnergyWh (47.5 %); swap-pusher enduranceMin (35.9 %); swap-pusher cruisePowerW (61.5 %); swap-pusher twBalanced (18.2 %); swap-pusher twBalancedWorst (18.2 %); swap-pusher enduranceColdMin (29.9 %); collective-shaft vStall (13.7 %)
- identically zero Δ (the placement cannot move the quantity in this model): underslung-lift tw, underslung-lift twBalanced, underslung-lift twBalancedWorst, underslung-lift mtow, canted-lift tw, canted-lift mtow

## 6. What the final intervals already fix under §4.4

The energy rule calls "tie" whenever the paired 90 % interval includes zero, so for these rows no flown Δ can give a non-tie class other than "inconclusive" (energy-class primaries and the T/W rows the hypotheses use; T/W, hover power and endurance take the trim Δ).

| variant | metric | nominal Δ % | 90 % interval | classes reachable |
|---|---|---|---|---|
| wingtip-tilt | missionEnergyWh | 3.407 | [0.7435,9.5148] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wingtip-tilt | enduranceMin | -4.9417 | [-11.6241,-2.0197] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wingtip-tilt | cruisePowerW | 2.9188 | [0.0536,9.5131] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wingtip-tilt | hoverPowerW | 7.392 | [5.9812,10.1686] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wingtip-tilt | tw | -4.791 | [-6.0754,-3.9352] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wingtip-tilt | twBalanced | -4.818 | [-6.7188,-3.6226] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wingtip-tilt | twBalancedWorst | -4.8179 | [-6.7188,-3.6225] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wide-booms | missionEnergyWh | 0.1568 | [0.0425,0.2651] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wide-booms | enduranceMin | -0.2938 | [-0.4553,-0.1368] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wide-booms | cruisePowerW | 0.1016 | [-0.0168,0.2011] | tie or inconclusive only (the interval includes 0) |
| wide-booms | hoverPowerW | 0.6885 | [0.4775,0.8992] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wide-booms | tw | -0.4711 | [-0.6204,-0.326] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wide-booms | twBalanced | -0.4754 | [-0.5992,-0.3469] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| wide-booms | twBalancedWorst | -0.4754 | [-0.5992,-0.3469] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| long-front-arm | missionEnergyWh | 0.3083 | [0.1779,0.4346] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| long-front-arm | enduranceMin | -0.4257 | [-0.6273,-0.237] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| long-front-arm | cruisePowerW | 0.2826 | [0.1595,0.4071] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| long-front-arm | hoverPowerW | 0.4666 | [0.0526,0.8787] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| long-front-arm | tw | -0.7683 | [-0.8656,-0.6725] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| long-front-arm | twBalanced | 5.8776 | [-0.5211,7.3324] | tie or inconclusive only (the interval includes 0) |
| long-front-arm | twBalancedWorst | 5.8776 | [-0.5211,7.3324] | tie or inconclusive only (the interval includes 0) |
| short-pods | missionEnergyWh | 0.731 | [-5.2582,6.3882] | tie or inconclusive only (the interval includes 0) |
| short-pods | enduranceMin | 0.0064 | [-6.2399,7.3655] | tie or inconclusive only (the interval includes 0) |
| short-pods | cruisePowerW | 1.4753 | [-5.3365,7.9831] | tie or inconclusive only (the interval includes 0) |
| short-pods | hoverPowerW | -5.2662 | [-8.2135,-2.3301] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| short-pods | tw | 8.9239 | [5.888,10.279] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| short-pods | twBalanced | 12.9104 | [6.2399,18.7841] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| short-pods | twBalancedWorst | 7.1845 | [3.001,15.196] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| underslung-lift | missionEnergyWh | -0.0687 | [-0.1305,-0.0147] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| underslung-lift | enduranceMin | 0.2464 | [0.1215,0.426] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| underslung-lift | cruisePowerW | 0.0397 | [0.0244,0.0644] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| underslung-lift | hoverPowerW | -1.0158 | [-1.5615,-0.6134] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| underslung-lift | tw | 0 | [0,0] | tie or inconclusive only (the interval includes 0) |
| underslung-lift | twBalanced | 0 | [0,0] | tie or inconclusive only (the interval includes 0) |
| underslung-lift | twBalancedWorst | 0 | [0,0] | tie or inconclusive only (the interval includes 0) |
| canted-lift | missionEnergyWh | 0.1251 | [0.0966,0.16] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| canted-lift | enduranceMin | -0.3274 | [-0.4468,-0.2491] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| canted-lift | cruisePowerW | 0.0022 | [0.0011,0.0033] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| canted-lift | hoverPowerW | 1.133 | [0.9159,1.3717] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| canted-lift | tw | 0 | [0,0] | tie or inconclusive only (the interval includes 0) |
| canted-lift | twBalanced | -0.0001 | [-0.0001,0.0001] | tie or inconclusive only (the interval includes 0) |
| canted-lift | twBalancedWorst | 0 | [-0.0001,0.0001] | tie or inconclusive only (the interval includes 0) |
| low-boom | missionEnergyWh | 1.7246 | [1.1243,3.2872] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| low-boom | enduranceMin | -2.2364 | [-3.9298,-1.5674] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| low-boom | cruisePowerW | 1.6978 | [1.0257,3.4361] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| low-boom | hoverPowerW | 1.8744 | [1.5795,2.3326] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| low-boom | tw | -1.1785 | [-1.4715,-0.9946] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| low-boom | twBalanced | -1.185 | [-1.6228,-0.9192] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| low-boom | twBalancedWorst | -1.185 | [-1.6228,-0.9192] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| swap-pusher | missionEnergyWh | -2.1435 | [-1.9068,1.9534] | tie or inconclusive only (the interval includes 0) |
| swap-pusher | enduranceMin | 3.1577 | [-1.5645,2.9993] | tie or inconclusive only (the interval includes 0) |
| swap-pusher | cruisePowerW | -1.8331 | [-1.5486,2.7177] | tie or inconclusive only (the interval includes 0) |
| swap-pusher | hoverPowerW | -4.1157 | [-5.0706,-2.9346] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| swap-pusher | tw | 1.8143 | [1.3187,2.1311] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| swap-pusher | twBalanced | 3.2294 | [-2.107,8.4079] | tie or inconclusive only (the interval includes 0) |
| swap-pusher | twBalancedWorst | 3.2293 | [-2.107,8.4078] | tie or inconclusive only (the interval includes 0) |
| tailboom-bars | missionEnergyWh | 0.0059 | [-0.1117,0.1992] | tie or inconclusive only (the interval includes 0) |
| tailboom-bars | enduranceMin | 0.115 | [-0.1885,0.3161] | tie or inconclusive only (the interval includes 0) |
| tailboom-bars | cruisePowerW | 0.1048 | [0.0112,0.2634] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| tailboom-bars | hoverPowerW | -0.7568 | [-1.2862,-0.0853] | tie (\|Δ\| < 1 %), small better (1–3 %), better (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| tailboom-bars | tw | -0.0128 | [-0.4361,0.2641] | tie or inconclusive only (the interval includes 0) |
| tailboom-bars | twBalanced | -0.0139 | [-0.1752,0.193] | tie or inconclusive only (the interval includes 0) |
| tailboom-bars | twBalancedWorst | -0.0138 | [-0.1752,0.193] | tie or inconclusive only (the interval includes 0) |
| collective-shaft | missionEnergyWh | 4.8992 | [3.5806,8.0823] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| collective-shaft | enduranceMin | -6.8636 | [-11.1727,-5.1368] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| collective-shaft | cruisePowerW | 4.311 | [2.9635,7.6038] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| collective-shaft | hoverPowerW | 9.6971 | [8.0735,14.0811] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| collective-shaft | tw | -2.7488 | [-3.7902,-2.0443] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| collective-shaft | twBalanced | -3.2953 | [-5.8151,-1.6451] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |
| collective-shaft | twBalancedWorst | -3.2953 | [-5.8151,-1.6451] | tie (\|Δ\| < 1 %), small worse (1–3 %), worse (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged |

