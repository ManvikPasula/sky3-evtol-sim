# Placement uncertainty (paired LHS, scope placement)

512 draws, seed 26, 65 dimensions (21 shared, 13 component, 12 design, 19 placement); 2.38 core-s per design-draw.

| variant | metric | nominal Δ % | 90 % interval % | 95 % interval % | ρ(Δ, E1 download) | n |
|---|---|---:|---|---|---:|---:|
| wingtip-tilt | missionEnergyWh | 3.41 | [0.74, 9.51] | [0.50, 10.17] | 0.05 | 512 |
| wingtip-tilt | cruisePowerW | 2.92 | [0.05, 9.51] | [-0.23, 10.19] | 0.05 | 512 |
| wingtip-tilt | hoverPowerW | 7.39 | [5.98, 10.17] | [5.54, 10.61] | 0.06 | 512 |
| wingtip-tilt | enduranceMin | -4.94 | [-11.62, -2.02] | [-12.23, -1.51] | -0.06 | 512 |
| wingtip-tilt | tw | -4.79 | [-6.08, -3.94] | [-6.22, -3.84] | 0.02 | 512 |
| wingtip-tilt | twBalanced | -4.82 | [-6.72, -3.62] | [-6.88, -3.51] | 0.01 | 512 |
| wide-booms | missionEnergyWh | 0.16 | [0.04, 0.27] | [0.02, 0.28] | 0.02 | 512 |
| wide-booms | cruisePowerW | 0.10 | [-0.02, 0.20] | [-0.04, 0.22] | 0.02 | 512 |
| wide-booms | hoverPowerW | 0.69 | [0.48, 0.90] | [0.46, 0.92] | 0.03 | 512 |
| wide-booms | enduranceMin | -0.29 | [-0.46, -0.14] | [-0.48, -0.11] | -0.04 | 512 |
| wide-booms | tw | -0.47 | [-0.62, -0.33] | [-0.63, -0.31] | -0.02 | 512 |
| wide-booms | twBalanced | -0.48 | [-0.60, -0.35] | [-0.61, -0.34] | -0.03 | 512 |
| long-front-arm | missionEnergyWh | 0.31 | [0.18, 0.43] | [0.16, 0.46] | -0.03 | 512 |
| long-front-arm | cruisePowerW | 0.28 | [0.16, 0.41] | [0.14, 0.42] | -0.07 | 512 |
| long-front-arm | hoverPowerW | 0.47 | [0.05, 0.88] | [-0.00, 0.97] | 0.07 | 512 |
| long-front-arm | enduranceMin | -0.43 | [-0.63, -0.24] | [-0.67, -0.21] | -0.01 | 512 |
| long-front-arm | tw | -0.77 | [-0.87, -0.67] | [-0.87, -0.66] | -0.04 | 512 |
| long-front-arm | twBalanced | 5.88 | [-0.52, 7.33] | [-1.86, 7.45] | -0.05 | 512 |
| short-pods | missionEnergyWh | 0.73 | [-5.26, 6.39] | [-6.17, 7.72] | -0.05 | 512 |
| short-pods | cruisePowerW | 1.48 | [-5.34, 7.98] | [-6.34, 9.47] | -0.04 | 512 |
| short-pods | hoverPowerW | -5.27 | [-8.21, -2.33] | [-8.96, -1.77] | 0.01 | 512 |
| short-pods | enduranceMin | 0.01 | [-6.24, 7.37] | [-7.58, 8.68] | 0.05 | 512 |
| short-pods | tw | 8.92 | [5.89, 10.28] | [5.31, 10.71] | -0.06 | 512 |
| short-pods | twBalanced | 12.91 | [6.24, 18.78] | [4.63, 19.74] | -0.10 | 512 |
| underslung-lift | missionEnergyWh | -0.07 | [-0.13, -0.01] | [-0.14, -0.01] | -0.56 | 512 |
| underslung-lift | cruisePowerW | 0.04 | [0.02, 0.06] | [0.02, 0.07] | 0.05 | 512 |
| underslung-lift | hoverPowerW | -1.02 | [-1.56, -0.61] | [-1.63, -0.55] | -0.61 | 512 |
| underslung-lift | enduranceMin | 0.25 | [0.12, 0.43] | [0.10, 0.47] | 0.57 | 512 |
| underslung-lift | tw | 0.00 | [0.00, 0.00] | [0.00, 0.00] | — | 512 |
| underslung-lift | twBalanced | 0.00 | [0.00, 0.00] | [0.00, 0.00] | — | 512 |
| canted-lift | missionEnergyWh | 0.13 | [0.10, 0.16] | [0.09, 0.17] | 0.06 | 512 |
| canted-lift | cruisePowerW | 0.00 | [0.00, 0.00] | [0.00, 0.00] | 0.02 | 512 |
| canted-lift | hoverPowerW | 1.13 | [0.92, 1.37] | [0.90, 1.39] | 0.05 | 512 |
| canted-lift | enduranceMin | -0.33 | [-0.45, -0.25] | [-0.48, -0.24] | -0.09 | 512 |
| canted-lift | tw | 0.00 | [0.00, 0.00] | [0.00, 0.00] | — | 512 |
| canted-lift | twBalanced | -0.00 | [-0.00, 0.00] | [-0.00, 0.00] | -0.02 | 512 |
| low-boom | missionEnergyWh | 1.72 | [1.12, 3.29] | [1.03, 3.52] | 0.01 | 512 |
| low-boom | cruisePowerW | 1.70 | [1.03, 3.44] | [0.93, 3.71] | 0.00 | 512 |
| low-boom | hoverPowerW | 1.87 | [1.58, 2.33] | [1.54, 2.37] | 0.08 | 512 |
| low-boom | enduranceMin | -2.24 | [-3.93, -1.57] | [-4.15, -1.46] | -0.02 | 512 |
| low-boom | tw | -1.18 | [-1.47, -0.99] | [-1.50, -0.97] | 0.02 | 512 |
| low-boom | twBalanced | -1.18 | [-1.62, -0.92] | [-1.67, -0.88] | 0.00 | 512 |
| swap-pusher | missionEnergyWh | -2.14 | [-1.91, 1.95] | [-2.07, 2.17] | -0.03 | 512 |
| swap-pusher | cruisePowerW | -1.83 | [-1.55, 2.72] | [-1.76, 2.90] | -0.01 | 512 |
| swap-pusher | hoverPowerW | -4.12 | [-5.07, -2.93] | [-5.32, -2.73] | -0.37 | 512 |
| swap-pusher | enduranceMin | 3.16 | [-1.56, 3.00] | [-1.81, 3.24] | 0.06 | 512 |
| swap-pusher | tw | 1.81 | [1.32, 2.13] | [1.28, 2.18] | 0.03 | 512 |
| swap-pusher | twBalanced | 3.23 | [-2.11, 8.41] | [-3.04, 9.20] | -0.00 | 512 |
| tailboom-bars | missionEnergyWh | 0.01 | [-0.11, 0.20] | [-0.12, 0.22] | -0.19 | 512 |
| tailboom-bars | cruisePowerW | 0.10 | [0.01, 0.26] | [-0.00, 0.29] | -0.04 | 512 |
| tailboom-bars | hoverPowerW | -0.76 | [-1.29, -0.09] | [-1.37, -0.02] | -0.37 | 512 |
| tailboom-bars | enduranceMin | 0.12 | [-0.19, 0.32] | [-0.24, 0.35] | 0.27 | 512 |
| tailboom-bars | tw | -0.01 | [-0.44, 0.26] | [-0.48, 0.29] | 0.04 | 512 |
| tailboom-bars | twBalanced | -0.01 | [-0.18, 0.19] | [-0.21, 0.21] | -0.07 | 512 |
| collective-shaft | missionEnergyWh | 4.90 | [3.58, 8.08] | [3.38, 8.56] | -0.03 | 512 |
| collective-shaft | cruisePowerW | 4.31 | [2.96, 7.60] | [2.81, 7.78] | -0.08 | 512 |
| collective-shaft | hoverPowerW | 9.70 | [8.07, 14.08] | [7.77, 14.42] | 0.31 | 512 |
| collective-shaft | enduranceMin | -6.86 | [-11.17, -5.14] | [-11.86, -4.91] | -0.04 | 512 |
| collective-shaft | tw | -2.75 | [-3.79, -2.04] | [-3.93, -1.92] | -0.04 | 512 |
| collective-shaft | twBalanced | -3.30 | [-5.82, -1.65] | [-6.17, -1.38] | -0.04 | 512 |
