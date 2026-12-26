# 01: Rotor, motor, ESC and battery models, with validation data

> **Status (added 2026-12-25):** historical research record of 2026-12-21, written before the simulator code. It is kept as written, apart from the "Correction (current code)" notes added on 2026-12-22. The current model and its parameter values are in [PHYSICS.md](../PHYSICS.md): §3 rotors, §4 motor and ESC, §5 battery. Where this note and PHYSICS.md differ, PHYSICS.md and the code are right. Changed later and not shown below: the physics-audit fixes ([PHYSICS_AUDIT_RESPONSE.md](../PHYSICS_AUDIT_RESPONSE.md)), such as the coupled pack / bus / ESC solve (F01), the enforced battery limits and charge semantics (F02, F19) and the loaded tilt servos (F22); the best-estimate parameter set ([PARAMETER_SET.md](../PARAMETER_SET.md)), for example the MN501-S winding resistances; and the optional rotor slipstream swirl of the motor-placement study ([PHYSICS.md](../PHYSICS.md) §3.6).

Scope: propulsion and energy models for the Sky 3-1 browser 6-DOF sim (7 presets). This file gives equations, default parameters and validation targets the code can test against.

**Provenance tags used throughout:**
- **[S]** found in a source located during this research (cited inline).
- **[M]** from domain knowledge or memory of a standard reference, *not re-verified online*. The UIUC, APC and T-Motor data sites could not be fetched from this container (DNS blocked), so many reference numbers are [M].
- **[B]** computed during this research with stand-alone BEMT/motor scripts (`bemt_check.py`, `run3.py`, `motor.py`; temporary research scripts, not kept in this repository), using the equations below. `tests/rotor.test.js` and `tests/motor.test.js` re-check the simulator's models against the same equations and published static data.

Treat [M] numbers as ±10–20 % targets until someone checks them against the primary data.

---

## 0. Recommended defaults (quick table)

> Correction (current code): this note records the research-stage defaults. `src/physics/rotor.js` uses Clα 6.2/rad, cd0 0.0257 (carbon 0.0213), cd2 0.07 (carbon 0.05), Cl,max 1.35, flat-plate coefficient 1.6, stall blend M = 15, and the Prandtl local-angle tip loss everywhere. The battery model uses an Arrhenius B of 2000 K, not 2200 K (×2.44 at −10 °C).

| Item | Default | Range / note |
|---|---|---|
| Air density | ρ = p/(287.05·T); 1.341 kg/m³ at −10 °C, 1.225 at 15 °C, 1.127 at 40 °C (sea level) | Thrust at fixed RPM scales with ρ, so ±9 % over the SKY3-008 envelope |
| Section lift slope Clα | 6.0 /rad | 5.5–6.28 [B, calibrated] |
| Zero-lift angle α0 | −4° | −3 to −6° (cambered thin prop sections) [B] |
| Cd0(Re) | 0.032·(Re/1e5)^−0.3, clamped to [0.008, 0.06] | Calibrated to the APC 10x5E points [B] |
| Drag polar | Cd = Cd0 + 0.02·(Cl − 0.3)² | [M] |
| Stall / post-stall | Sigmoid blend (M = 40, α_stall = 13°) to flat plate Cl = (Cd,max/2)·sin2α, Cd = Cd,max·sin²α + Cd0, with Cd,max = 1.6 | Beard & McLain, *Small Unmanned Aircraft* (2012) blend [M] |
| Tip loss | Prandtl F for annular (axial) tables; effective radius B = 1 − √(2C_T,rotor)/N_b for oblique flow | Leishman, *PHA* 2nd ed. [M] |
| Motor+prop time constant | τ ≈ 30–40 ms (18–20″), 60–100 ms (22–28″) | [B] |
| ESC efficiency | 0.95–0.97 at mid–high load, falling to ~0.90 at low load | Loss model in §4 [M] |
| PX4 THR_MDL_FAC | 0.3–0.5; derive it by fitting the sim's own static T(u) | [S] PX4 docs |
| Li-ion cell DCR (25 °C, 10 s) | 12 mΩ (P45B/P50B class), 16 mΩ (50S) | ×2.7 at −10 °C (B = 2200 K) |
| Pack overhead (21700) | +12–18 % of cell mass | [M] |
| Avionics + payload compute | 15 W (RPi 5) to 30 W (Jetson Orin Nano) average | §6 |

---

## 1. Conventions and coefficient definitions

**Propeller (n, D) convention** (UIUC, APC), with n in rev/s:

- C_T = T/(ρ n² D⁴)
- C_Q = Q/(ρ n² D⁵)
- C_P = P/(ρ n³ D⁵) = 2π C_Q
- J = V/(nD)
- η = J·C_T/C_P

**Rotor (Ω, R) convention** (helicopter texts), with A = πR²:

- C_T,r = T/(ρ A Ω²R²)
- C_P,r = P/(ρ A Ω³R³)
- λ = (V_⊥ + v_i)/(ΩR)
- μ = V_∥/(ΩR)

**Conversions** (checked algebraically; the factors match Heliciel's [S] note on [static propeller figure of merit](https://www.heliciel.com/en/helice/helice-propulsion/Performance%20helice%20propulsion%20a%20vitesse%20nulle.htm)):

- C_T,prop = (π³/4)·C_T,r
- C_P,prop = (π⁴/4)·C_P,r
- λ_c = V/(ΩR) = J/π

**Figure of merit (hover):**

- Rotor convention: FM = C_T,r^1.5 / (√2·C_P,r)
- Prop convention: FM = C_T^1.5 / (√(π/2)·C_P)

**In-plane forces:**

- H-force (in-plane force along the in-plane freestream, "rotor drag"): C_H = H/(ρ n² D⁴). The side force is negligible ([Gill & D'Andrea, *Drones* 3(4):77, 2019](https://www.mdpi.com/2504-446X/3/4/77) [S]).
- Hub moments from asymmetric loading: C_Mx (roll) and C_My (pitch) = M/(ρ n² D⁵).

**Frames and angles.** The incidence angle α_p is the angle between the relative wind and the rotor thrust axis (the reverse of the inflow direction):

| α_p | Condition |
|---|---|
| 0° | Pure axial inflow: cruise propeller, or climb for a lift rotor |
| 90° | Edgewise: tilt-rotor at 90° tilt moving horizontally, or a quadplane lift rotor in cruise |
| 180° | Axial descent through the disk (VRS, windmill brake) |

Then:

- V_⊥ = V cos α_p (positive = flow entering from the thrust side)
- V_∥ = V sin α_p

---

## 2. Rotor aerodynamic model

### 2.1 Blade element

**Kinematics.** At radius r (x = r/R) and azimuth ψ (ψ = 0 downstream; the advancing blade is at ψ = 90°):

- u_T = x + μ sin ψ
- u_P = λ_c + λ_i
- U² = (u_T² + u_P²)(ΩR)²
- φ = atan2(u_P, u_T)
- α = θ(x) − φ
- Geometric pitch from nominal pitch P: θ(x) = atan(P / (2π x R)). For an APC E-series prop this matches the blade angle at 0.75R [M].

**Forces per blade element**, with q = ½ρU²c dr:

- dT = q (Cl cos φ − Cd sin φ)
- dF_inplane = q (Cl sin φ + Cd cos φ)
- dQ = dF_inplane · r
- dH = dF_inplane · sin ψ (positive downstream)
- dM_roll = dT · r sin ψ

Multiply by N_b/N_ψ and sum over ψ. Recommended grid: **N_r = 30–40, N_ψ = 24–36**. Use cosine spacing in r (clustered toward the tip), starting at x_hub = 0.12–0.15.

**Section aerodynamics, valid over ±180°.**

- Attached flow: Cl = Clα(α − α0).
- Blend with sigmoid σ(α), where M = 40 and α_s is measured from α0 (Beard & McLain [M]):
  σ = [1 + e^(−M(α−α_s)) + e^(M(α+α_s))] / [(1 + e^(−M(α−α_s)))(1 + e^(M(α+α_s)))]
- Then Cl = (1−σ)Cl_lin + σ·0.8 sin2α, and Cd = (1−σ)Cd_lin + σ(1.6 sin²α + Cd0).
- Reynolds number Re = ρUc/μ_air, with μ_air = 1.81e−5 Pa·s at 15 °C. For a 15–24″ prop at hover RPM, Re at 0.75R is 1–3 × 10⁵. Low-Re performance changes ~5 % per factor of 2 in Re, which is the reason for the Cd0(Re) term.

**Typical blade geometry** (c/R vs x). These are representative shapes, since the vendor geometry files were not reachable:

| x = r/R | 0.15 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 | 0.95 | 1.0 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| APC Thin Electric (E) [M] | 0.138 | 0.155 | 0.190 | 0.202 | 0.195 | 0.174 | 0.145 | 0.112 | 0.066 | 0.042 | 0.020 |
| Carbon multirotor (T-Motor style) [M/B] | 0.120 | 0.150 | 0.170 | 0.165 | 0.155 | 0.140 | 0.125 | 0.110 | 0.090 | 0.075 | 0.050 |

The second row was tuned so that C_T0 ≈ 0.068 for a 15×5 carbon prop, which matches T-Motor-class data recalled at ~0.065–0.075 [M]. Solidity is σ = N_b ∫c dr/(πR²) ≈ 0.10 (APC E) and 0.085 (carbon), both for N_b = 2.

### 2.2 Inflow for axial flow (tables at α_p = 0 and 180°)

**Annular BEMT** (per annulus):

- 4πρ r F (V_⊥ + v) v dr = N_b·½ρU²c (Cl cos φ − Cd sin φ) dr, solved by bisection on v.
- Prandtl–Glauert tip loss: F = (2/π)·arccos[exp(−(N_b/2)(1−x)/(x sin φ))]. This is the Glauert local-angle form; it is the most common variant ([Branlard, tip-loss review](https://www.researchgate.net/publication/315858872_Tip-Losses_with_Focus_on_Prandlt's_Tip_Loss_Factor) [S], [MDPI Appl. Sci. 9(22):4919](https://www.mdpi.com/2076-3417/9/22/4919) [S]).

**Branch selection:**

1. Bracket v ∈ [0, 60] m/s if the blade-element thrust at v = 0 is positive.
2. Otherwise bracket v ∈ [−0.45V, 0]. This is the windmill branch, where momentum is valid for axial induction a < 0.5.
3. If both brackets are allowed, the bisection finds spurious roots. This was observed in our test script.

### 2.3 Inflow for oblique / edgewise flow

**Uniform inflow (Glauert),** in rotor coefficients:

λ_i = C_T,r / (2√(μ² + (λ_c + λ_i)²))

- Solve by damped fixed-point iteration (relaxation 0.3–0.5) or Newton (Leishman *PHA* §2.13–2.14 [M]).
- Inside each iteration, C_T,r comes from the blade-element integration over ψ and r.
- Apply tip loss by integrating lift only to B·R, where B = 1 − √(2C_T,r)/N_b. Our uniform-inflow static C_T is 6 % higher than the annular/Prandtl value without this correction [B].
- For hub pitch moments, optionally add the Drees linear inflow:
  - λ_i(x, ψ) = λ_0(1 + k_x x cos ψ + k_y x sin ψ)
  - k_x = (4/3)(1 − cos χ − 1.8μ²)/sin χ, k_y = −2μ
  - wake skew χ = atan(μ/λ) [M]
- Uniform momentum with wake skew gives better small-prop oblique-flow estimates than pure blade-element theory ([Theys et al., *J. Aircraft* 2017, doi:10.2514/1.C033618](https://doi.org/10.2514/1.c033618) [S]).

**Closed-form check** (constant chord, linear twist, uniform λ; Leishman [M]):

- C_T,r = (σa/2)[θ₀/3·(1 + 1.5μ²) + θ_tw/4·(1 + μ²) − λ/2]
- C_P0,r = (σCd0/8)(1 + 4.65μ²)
- C_H0,r ≈ σCd0·μ/4 (profile part)

These explain the key physics: **at fixed RPM, thrust rises in edgewise flow**, through the (1 + 1.5μ²) term and through the drop in λ_i as mass flow increases.

**BEMT check, 18×6.1 carbon at 4500 rpm [B].** Columns are α_p in degrees.

| V (m/s) | T(0°) N | T(45°) | T(90°) | P(90°) W | H(90°) N | M_roll(90°) N·m |
|---|---|---|---|---|---|---|
| 0 | 21.8 | — | — | 233 | 0 | 0 |
| 5 | 16.9 | 19.0 | 23.1 | 231 | 0.28 | 0.32 |
| 10 | 10.5 | 15.5 | 25.7 | 222 | 0.49 | 0.65 |
| 15 | 2.6 | 10.9 | 28.1 | 209 | 0.67 | 0.99 |
| 20 | −6.4 (windmill) | 5.5 | 29.9 | 199 | 0.86 | 1.32 |

What the check shows:

- Edgewise thrust grows by +6 %, +18 %, +29 % and +37 % at 5, 10, 15 and 20 m/s, while power stays within −15 %. This qualitatively matches the measured trend of rising thrust and normal force with incidence up to about 60° ([Leng et al., ENAC/ISAE](https://enac.hal.science/hal-01979061/file/Leng_28399.pdf) [S]; [NASA TM-20210014010](https://ntrs.nasa.gov/api/citations/20210014010/downloads/NASA-TM-20210014010.pdf) [S]).
- The roll moment acts as a thrust-centre offset of ≈ 0.1R at 10 m/s. **Do not neglect it for tilt-rotors in transition.** Counter-rotating pairs cancel it.

### 2.4 Descent / vortex ring state (VRS)

> Correction (current code): the Leishman curve is implemented. The VRS thrust-fluctuation noise suggested below is not.

Momentum theory is invalid for −2 ≤ V_c/v_h ≤ 0 at low μ. Here v_h = √(T/(2ρA)) and V_c is the climb velocity (negative in descent).

**Leishman empirical curve** (*PHA* 2nd ed., eq. 2.135 region [M]; the coefficients match the values used in the project brief):

v_i/v_h = κ + k₁x + k₂x² + k₃x³ + k₄x⁴, with x = V_c/v_h

| κ | k₁ | k₂ | k₃ | k₄ |
|---|---|---|---|---|
| 1.15 | −1.125 | −1.372 | −1.718 | −0.655 |

Self-check values: v_i/v_h = 1.15 at x = 0; 1.97 at x = −1; 1.18 at x = −2. The last is close to the windmill-branch value of 1.0 there.

**Outside the empirical range:**

| Region | Induced velocity |
|---|---|
| x ≥ 0 (climb) | v_i/v_h = −x/2 + √(x²/4 + 1) |
| x ≤ −2 (windmill brake) | v_i/v_h = −x/2 − √(x²/4 − 1) |

**Blending with edgewise flow.** This blend is an engineering choice, not sourced:

- v_i = (1 − w)·v_Glauert + w·v_emp(x)
- w = max(0, 1 − (μ_h/1.0)²), where μ_h = V_∥/v_h. VRS effects vanish once V_∥ is about v_h.
- Johnson's NASA VRS model ([Johnson, AHS 2004](https://rotorcraft.arc.nasa.gov/Publications/files/Johnson_AHS-SF2004.pdf) [S]) is the reference if fidelity matters.
- Add thrust fluctuation in VRS as band-limited noise: ±15–20 % of T at ~0.5–2 Hz when −1.5 < x < −0.3 [M].

**Sky 3-1 numbers:** at 10 kg on 4 × 18″ rotors, v_h = √(24.5/(2·1.225·0.164)) = 7.8 m/s, so **VRS onset (x ≈ −0.3) is ≈ 2.3 m/s vertical descent**. A 1.5 m/s touchdown (SKY3-020) is at x = −0.19, outside VRS. Cap the sim's descent rate at about 2 m/s when V_∥ < 3 m/s.

### 2.5 Windmilling and stopped propellers

> Correction (current code): the broadside figure below (≈ 1–2.7 N per 18″ rotor at 20 m/s) is 6–16× the value the simulator uses. Its upper end is Raymer's stopped-prop formula 0.8σA·q, which is for flow *through* the disk (axial), not edgewise flow. Two separate cases:
>
> - **Stopped lift rotor, edgewise flow** (2+2 rear pair, quadplane lift rotors; non-folding): a blade-strip model (section drag at α = θ(x), drag ∝ |sin ψ_b|³) averaged over a random parking azimuth gives ≈ 0.17 N (CdA ≈ 6.9·10⁻⁴ m²) for the 18×6.1 and ≈ 0.20 N (8.0·10⁻⁴ m²) for the 20×6.5 at 20 m/s. The same model gives ≈ 0.40 N / 0.46 N broadside and ≈ 0 aligned (radial flow ignored). Motor hubs are separate drag bodies. Parking angle is not a simulator input, so "aligned vs broadside" cannot be studied; the spread matters most for the quadplane (four stopped lift rotors) and the 2+2 (two).
> - **Folding prop, stopped, axial flow:** folded-blade drag area `foldedCdA` from blade geometry (`foldedBladeCdA`): 16×10 2.9·10⁻⁴, 18×8 3.7·10⁻⁴, 18×11 3.5·10⁻⁴, 20×10 4.3·10⁻⁴, 26×12 6.6·10⁻⁴ m².

**Windmilling / zero thrust (APC E props):**

- C_T = 0 at J ≈ 1.15–1.35 × (P/D) [M].
- Our BEMT gives J₀ = 0.69 for a 15×8E (P/D = 0.53) and 0.59 for an 18×8E (P/D = 0.44) [B].
- Torque goes to zero at J slightly higher. Beyond that the prop is a turbine, with negative C_P. Allow it in the tables; the ESC then regenerates or freewheels (§4).

**Stopped prop in axial flow** (Raymer, *Aircraft Design* [M]):

- Stopped: D/q ≈ 0.8 σ A_disk
- Windmilling: D/q ≈ 0.1 σ A_disk

**Stopped lift rotor in edgewise flow.** This applies to the rear motors of the main 2+2 preset and the quadplane in cruise. Compute it with the same blade-element code at Ω = 0 and blade azimuth ψ_b:

- chordwise velocity V sin ψ_b
- section α = θ(x), since there is no axial flow

Example, 18″ prop at 20 m/s (q = 245 Pa):

| Blade orientation | Drag per rotor |
|---|---|
| Broadside (ψ_b = 90°) | ≈ 1–2.7 N (Raymer estimate: 0.8σA·q = 2.7 N) |
| Aligned fore–aft (ψ_b = 0°) | ≈ 0.1 N + hub |

Two broadside props therefore add **≈ 25–60 % of a 10 kg airframe's ~8 N cruise drag**. The sim should model blade parking angle. Default: aligned, which requires an ESC with position hold or a mechanical detent; broadside is the worst case. A broadside parked rotor also makes lift and pitching moment, because its high-twist root sections act as small wings.

### 2.6 Table precomputation (for real-time JavaScript)

> Correction (current code): tables are gridded in axial inflow ratio λc (−0.30 to 3.0) and advance ratio μ (0 to 0.9), not in incidence and J, with 16 radial stations. A stopped-blade strip model takes over outside the grid and near Ω = 0.

**Grid.** Precompute per prop at a reference RPM (hover RPM):

- α_p ∈ [0°, 180°] in 5° steps (37 values)
- advance ratio J_tot = V/(nD) ∈ [0, 1.5] in steps of 0.025 (61 values); use λ-scaled J near VRS

**Stored per grid point:** C_T, C_P, C_H, C_Mx, C_My.

**At runtime:**

- bilinear lookup
- dimensionalise with the current n and ρ
- sign-flip C_Mx for counter-rotating props
- rotate H and M into the body frame using the in-plane velocity direction

Optionally add 2–3 RPM layers (Re effect, ±5 %). For J → ∞ (prop stopped), switch to the Ω = 0 model of §2.5.

---

## 3. Propeller validation data

### 3.1 Reference points with tolerances

| # | Prop | Condition | Target | Tol. | Provenance |
|---|---|---|---|---|---|
| P1 | APC 10×5E | J = 0.346 | C_T = 0.0543, C_P = 0.0323, η = 0.58 | ±8 % C_T, ±12 % C_P | UIUC data as quoted by a [secondary page](https://www.firgelliauto.com/blogs/calculators/propeller-efficiency-calculator) [S, secondary]; η = J·C_T/C_P checks out exactly |
| P2 | APC 10×5E | static, 4000–6000 rpm | C_T0 ≈ 0.10, C_P0 ≈ 0.040–0.045, FM ≈ 0.6 | ±10 % / ±15 % | UIUC Vol 1 static plots ([UIUC PDB](https://m-selig.ae.illinois.edu/props/propDB.html); [Brandt & Selig, AIAA 2011-1255](https://m-selig.ae.illinois.edu/pubs/BrandtSelig-2011-AIAA-2011-1255-LRN-Propellers.pdf)) [M values] |
| P3 | APC E, P/D 0.44–0.55 (13×6.5E, 14×7E, 15×8E, 16×8E, 18×8E, 20×10E) | static | C_T0 0.09–0.11, C_P0 0.035–0.050, FM 0.58–0.68 | band | Vol 4 large APC-E tests, 17 props of 12–21″ ([Dantsker et al., AIAA 2022-4020](https://m-selig.ae.illinois.edu/pubs/DantskerCaccamoDetersSelig-2022-AIAA-Paper-2022-4020-APCEPropTestsVol4.pdf) [S scope; M values]) |
| P4 | APC E, P/D 0.55–0.8 (17×10E, 21×13E) | static | C_T0 0.10–0.13, C_P0 0.045–0.07 | band | [M]; higher pitch gives higher static C_T and C_P [S, citing work] |
| P5 | APC E | η_max | 0.62–0.72 at J ≈ 0.85–0.9 P/D (P/D ≈ 0.5); 0.72–0.82 for P/D 0.65–0.8 | ±0.05 | [M] |
| P6 | APC E | J where C_T = 0 | 1.15–1.35 × P/D | ±10 % | [M] |
| P7 | T-Motor carbon 15×5 to 24×7.2 | static | C_T0 0.06–0.075, C_P0 0.019–0.028, FM 0.62–0.75 | band | [M]; T-Motor 18×6.1 static C_T/C_P measured in AIAA 2015-1596 (numbers not retrieved) |
| P8 | any | edgewise, fixed RPM, μ ≈ 0.05/0.10/0.15 | ΔT/T₀ ≈ +5 %/+15–20 %/+25–35 %; ΔP/P₀ within ±15 % | trend | [B] plus trend [S: Leng et al.; NASA TM-20210014010; [TUM 0–180° study](https://d-nb.info/1230020977/34)] |
| P9 | any | hover | FM = C_T^1.5/(√(π/2)C_P) between 0.55 and 0.75 | hard bounds | physics |

### 3.2 Our BEMT with the default airfoil [B]

The airfoil defaults (Clα = 6.0, α0 = −4°, Cd0(1e5) = 0.032) were fitted to P1 and P2 by grid search. The fit reproduces P1 at C_T = 0.0549 (+1 %) and C_P = 0.0351 (+9 %), and static C_T0 = 0.094 (−6 %), C_P0 = 0.0366, FM = 0.63.

**Static predictions:**

| Prop | rpm | T (N) | P_shaft (W) | C_T0 | C_P0 | FM |
|---|---|---|---|---|---|---|
| APC 13×6.5E | 6000 | 13.7 | 169 | 0.094 | 0.035 | 0.66 |
| APC 14×7E | 6000 | 18.4 | 242 | 0.094 | 0.035 | 0.66 |
| APC 15×8E | 5000 | 17.6 | 213 | 0.098 | 0.037 | 0.66 |
| APC 16×8E | 5000 | 21.8 | 272 | 0.094 | 0.035 | 0.67 |
| APC 17×10E | 4500 | 24.4 | 316 | 0.102 | 0.041 | 0.64 |
| APC 18×8E | 4500 | 26.1 | 312 | 0.087 | 0.030 | 0.67 |
| APC 20×10E | 4000 | 34.1 | 420 | 0.094 | 0.034 | 0.67 |
| CF 15×5 | 6000 | 17.5 | 218 | 0.068 | 0.022 | 0.64 |
| CF 18×6.1 | 5000 | 25.4 | 314 | 0.068 | 0.022 | 0.65 |
| CF 22×6.6 | 4000 | 33.0 | 383 | 0.062 | 0.019 | 0.64 |
| CF 24×7.2 | 3600 | 37.9 | 429 | 0.062 | 0.019 | 0.64 |

**C_T(J), C_P(J), η(J) curves** (use as regression baselines):

| J | 15×8E C_T | C_P | η | 18×8E C_T | C_P | η | CF 18×6.1 C_T | C_P | η |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 0.098 | 0.037 | – | 0.087 | 0.030 | – | 0.068 | 0.022 | – |
| 0.1 | 0.091 | 0.038 | 0.24 | 0.078 | 0.030 | 0.26 | 0.059 | 0.022 | 0.27 |
| 0.2 | 0.082 | 0.038 | 0.43 | 0.066 | 0.030 | 0.45 | 0.046 | 0.021 | 0.45 |
| 0.3 | 0.069 | 0.037 | 0.56 | 0.052 | 0.027 | 0.58 | 0.032 | 0.018 | 0.53 |
| 0.4 | 0.053 | 0.033 | 0.65 | 0.035 | 0.022 | 0.63 | 0.015 | 0.013 | 0.47 |
| 0.5 | 0.035 | 0.026 | 0.67 | 0.017 | 0.015 | 0.55 | −0.004 | 0.005 | – |
| 0.6 | 0.016 | 0.017 | 0.56 | −0.003 | 0.005 | – | | | |

**Implications:**

- Low-pitch carbon multirotor props unload at J ≈ 0.45 (≈ 17 m/s at 5000 rpm for 18″). As cruise propellers on a tilt-rotor they would need very high RPM or a higher-pitch prop.
- This is a key trade the sim should expose: prop pitch versus hover FM versus cruise η. Example: 18×8E at 20 m/s, 5500 rpm gives J = 0.48 and η ≈ 0.6.

---

## 4. BLDC motor and ESC

### 4.1 Motor equations

Standard three-constant model (Drela QPROP [M]):

- Kv_rad = Kv·2π/60 [rad/s/V]
- K_t = K_e = 1/Kv_rad = 9.549/Kv_rpm [N·m/A]
- Inputs: V_m = d·V_bus (d = ESC duty)
- I = (V_m − ω/Kv_rad)/R_m
- Q_m = K_t(I − I₀)
- P_elec = V_m I; P_shaft = Q_m ω; η_m = P_shaft/P_elec

**Mechanical dynamics:**

J_rot ω̇ = Q_m − Q_aero(ω, V, α_p) − b ω

- Electrical time constant L/R ≈ 0.1–0.5 ms. Neglect it at dt = 1–4 ms; if more fidelity is needed, use quasi-static current or sub-step.
- Linearised mechanical time constant: τ = J_rot / (K_t²/R_m + 2Q/ω).

**Temperature dependence:**

- Copper resistance: R_m(T) = R_m,20[1 + 0.00393(T − 20)].
- NdFeB: K_t falls ≈ 0.1 %/K (Kv rises) [M].
- I₀ grows with speed: I₀(ω) ≈ I₀,ref (ω/ω_ref)^0.5–1. Use I₀ at about 10 V as the reference [M].

### 4.2 Candidate motors (6–14 kg VTOL class)

| Motor | Kv | R_m (mΩ) | I₀ (A) | Mass (g) | Limits | Typical prop / cells | Source |
|---|---|---|---|---|---|---|---|
| T-Motor MN501-S | 240 | **85** | ~0.6 [M] | **170** | 1200 W / 180 s; ~25 A peak | P20×6, 6S; max thrust 4.1 kg at 6S with 20–22″ (5.2 kg claimed max) | [T-Motor store](https://store.tmotor.com/product/mn501-s-kv240-motor-navigator-type.html), [HeliEngadin](https://www.heliengadin.com/products/tmotor-mn501-s-ip45-multirotor-fixed-wing-uav-motor-kv240-kv300-kv360), [Electric Wingman](https://www.electricwingman.com/t-motor-mn501-s) [S] |
| T-Motor MN505-S / V505 | 260 | **58** | 1.84 (MN505-S) / 1.5 (V505) | ~225–255 [M] | Flame 60 A 12S ESC | 12S, 16–18″ [M] | [RCDrone listing](https://rcdrone.top/products/t-motor-new-professional-navig), [V505 datasheet](https://cdn.robotshop.com/media/T/Tmo/RB-Tmo-268/pdf/ligpower_v505_kv260_12s_vtol_brushless_drone_motor_datasheet.pdf) [S, retailer] |
| T-Motor MN601-S | 170 | **115** | ~0.5 [M] | **~250** | **30 A, 1500 W / 180 s** | 12S, 22″; 6.6 kg max thrust | [RobotShop](https://www.robotshop.com/products/tmotor-uav-brushless-motor-mn601-s-kv170-2x), [T-Motor store](https://store.tmotor.com/product/mn601-s-kv170-motor-navigator-type.html) [S] |
| T-Motor U7 V2.0 | 280 | **71** | 0.5 | **317** | 35 A / 180 s | 24 V (6S), CF18×6–20×6, 2 kg/arm for best efficiency | [DrUAV listing of test report U00003](https://druav.com/products/t-motor-brushless-powerful-mot) [S] |
| T-Motor AT4120 LS (pusher) | 250 | **76** | 1.0 @10 V | **304** | 45 A, 2100 W / 180 s | 12S, FS15×8 folding | [Gimbaluav](https://www.gimbaluav.com/product/t-motor-at4120-long-shaft-motor-for-vtol-fixed-wing-airplane/), [T-Motor](https://store.tmotor.com/product/at4120-long-shaft-fixed-wing-motor.html) [S] |
| T-Motor U8 Lite | 150 | n/a (listed value unreliable) | – | **239** | ~1300 W; 7.3 kg max | 12S, 28–29″ | [T-Motor](https://store.tmotor.com/product/u8-lite-u-efficiency-kv150.html) [S] |

### 4.3 Motor validation [B vs S]

Computed with the motor model plus the §3 C_T0/C_P0 (static):

| Combo | Duty | rpm | Thrust (kgf) | I (A) | P_el (W) | g/W (motor) | Check |
|---|---|---|---|---|---|---|---|
| MN501-S 240, CF20×6, 24 V | 0.5 | 2720 | 1.11 | 7.8 | 93 | 11.9 | |
| | 0.7 | 3740 | 2.10 | 14.2 | 238 | 8.9 | |
| | 1.0 | 5210 | **4.08** | 26.9 | 645 | 6.3 | matches the [S] ~4.1 kg max at 6S/20–22″ (±10 %) and ~25 A peak (±15 %) |
| MN601-S 170, CF22×6.6, 48 V | 0.75 | 5480 | **6.6** | 32.8 | 1180 | 5.6 | matches the [S] 6.6 kg and 30 A / 1500 W ratings, so 100 % duty must be current-limited |
| U7 280, CF18×6.1, 24 V | 0.70 | 4420 | **2.0** | 14.2 | 239 | 8.4 | close to T-Motor's 2 kg/arm best-efficiency point |

**Test requirement:** the sim reproduces the "max thrust" and "rated power at max thrust" rows within ±15 %. Motor efficiency at hover should land in 0.85–0.90.

### 4.4 Rotor inertia and time constant

- Propeller: I_p ≈ k m_p R², with k ≈ 0.15–0.25 for tapered blades. A uniform rod would be 1/3, too high [M].
- Example props:
  - 18″ carbon, ~30 g [M]: I_p ≈ 3 × 10⁻⁴ kg·m²
  - 20″ carbon, ~45 g: ≈ 6 × 10⁻⁴
  - 28″ ultralight, 98 g [S, T-Motor U8 Lite page]: ≈ 2.4 × 10⁻³
- Outrunner bell (50–60 mm stator class): 0.5–1.5 × 10⁻⁴ kg·m² [M].
- **MN501 + 20″ example:** J = 7 × 10⁻⁴, K_t = 0.0398, R_m = 0.085, Q/ω at hover = 0.4/400, giving **τ = 34 ms** [B].
- Add 2–5 ms of ESC/PWM transport delay. Large props are known to destabilise RPM-commanded control loops, and a pure delay is the usual addition to the first-order model ([MDPI Appl. Sci. 10:8229](https://www.mdpi.com/2076-3417/10/22/8229) [S]).
- Deceleration:
  - With active braking (FOC, or BLHeli/AM32 "damped light"), deceleration is symmetric.
  - Without it, τ_down = J/(2Q/ω) ≈ 0.3 s. Expose a flag.

### 4.5 ESC model

> Correction (current code): only the RPM-command mode exists (`escGovernor`), with a constant ESC efficiency (`escEff`, 0.95 in the presets) instead of the loss model. There is no duty/THR_MDL_FAC mode. Active braking with regeneration is modelled.

**Loss model** [M]:

P_loss = P_fix + R_esc·I_ph² + k_sw·V_bus·I_ph

- P_fix ≈ 0.5–1 W
- R_esc ≈ 5–10 mΩ effective (two MOSFET R_ds,on in series plus PCB)
- k_sw ≈ 0.005–0.01
- Result: η_esc ≈ 0.96–0.97 at 20–40 A and 0.88–0.92 at <3 A.
- Bus current: I_bus = (d·V_bus·I_ph + P_loss)/V_bus.
- Raising PWM frequency from 48 to 96 kHz costs ~1–3 % efficiency, and FOC/sine drive gains ~2–8 % at part throttle ([UAVMODEL ESC guide](https://blog.uavmodel.com/fpv-motor-timing-demag-compensation-and-pwm-frequency-tuning-guide/) [S, vendor-grade]).

**Command modes to implement:**

1. **Duty/voltage command (default, PX4-like).** Thrust is mapped to the command u ∈ [0, 1] through PX4's model, rel_thrust = f·u² + (1 − f)·u, where f = THR_MDL_FAC. Typical f is 0.3–0.5 ([PX4 MC PID tuning guide](https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter) [S]). Inverse: u = [−(1−f) + √((1−f)² + 4f·T_rel)]/(2f). Add battery-voltage compensation by scaling u by V_nom/V_bus (PX4 MC_BAT_SCALE_EN; ArduPilot MOT_THST_EXPO ≈ 0.65 default, MOT_BAT_VOLT_MAX/MIN [M]).
2. **RPM command (closed loop).** PI speed loop with 10–20 Hz bandwidth, as in governor mode and some FOC ESCs. RPM is observable through bidirectional DShot eRPM telemetry (~1 kHz). The allocator can then use T = C_T ρ n²D⁴ directly.

**Deriving f for each preset:** sweep static thrust vs u with the sim's own motor and prop, normalise, and least-squares fit f. Mismatch between the controller's f and the true curve should show up as low-throttle or high-throttle oscillation, as the PX4 docs describe.

---

## 5. Battery model

### 5.1 Cell data

| Cell | Format | Capacity / energy | Mass | Wh/kg (cell) | Max continuous | Impedance | Source |
|---|---|---|---|---|---|---|---|
| Molicel P45B | 21700 | 4.5 Ah typ (4.3 min), 16.2 Wh, 3.6 V nom, 4.2 V max | ~67–70 g | **242** | **45 A** (80 °C cutoff) | ≤8 mΩ AC 1 kHz; <15 mΩ DCR 10 s; ~7 mΩ DC (third party) | [Molicel](https://www.molicel.com/inr-21700-p45b/), [datasheet](https://www.molicel.com/wp-content/uploads/INR21700P45B_1.2_Product-Data-Sheet-of-INR-21700-P45B-80109.pdf), [Cell Saviors](https://cellsaviors.com/cell-database/molicel-p45b) [S] |
| Molicel P50B | 21700 | 5.0 Ah (4.85 min), 18.0 Wh | ≤70 g | **265** (Molicel); 257 using 70 g | **60 A** (80 °C cutoff) | ~6.5 mΩ DC (third party) | [Molicel](https://www.molicel.com/inr-21700-p50b/), [datasheet](https://www.molicel.com/wp-content/uploads/Product-Data-Sheet-of-INR-21700-P50B-80122.pdf) [S] |
| Samsung 50S | 21700 | 5.0 Ah (4.8 min), ~18 Wh | ≤72 g | ~250 | 25 A (no cutoff); 45 A (80 °C cutoff) | ≤14 mΩ AC; ~11 mΩ bench | [Samsung spec via DNK](https://www.dnkpower.com/wp-content/uploads/2022/07/SAMSUNG-INR21700-50S-Cell-Specification.pdf), [About:Energy](https://www.aboutenergy.io/voltt-battery-library/samsung-50s) [S] |
| Amprius SA102 | pouch (not 21700) | 4.3 Ah, 15 Wh, 3.4 V nom | ~33 g | **~450** | **power-limited, ~442 W/kg (≈1C)** | – | [About:Energy](https://www.aboutenergy.io/voltt-battery-library/amprius-sa102) [S] |
| Amprius SiCore 21700 | 21700 | 6.3 Ah | – | **315** | 3C | – | [UST](https://www.unmannedsystemstechnology.com/2025/05/new-high-capacity-battery-cell-from-amprius-targets-levs-emerging-applications/) [S] |
| UAV LiPo (e.g., 6S 16–22 Ah, 15–25C) | pouch | – | – | 150–220 (cell) | 15–25C | 1.5–3 mΩ per cell | [vendor summaries](https://www.geblipo.com/lipo-vs-li-ion-battery-for-drones/) [S, weak], [M] |

**Pack level** (overhead: 21700 packs +12–18 % of cell mass for nickel strip, holders, BMS/balance leads, wrap and XT90; LiPo +5–8 %) [M]:

| Pack type | Energy density |
|---|---|
| P50B | ≈ 225–235 Wh/kg |
| P45B | ≈ 205–215 Wh/kg |
| 50S | ≈ 215 Wh/kg |
| LiPo | ≈ 170–195 Wh/kg |
| SA102 | ≈ 380 Wh/kg, but cannot supply hover peaks alone |

**Recommendation:** use P45B or P50B Li-ion as the endurance default and LiPo as the high-power alternative. A hybrid (silicon-anode main pack plus a LiPo hover buffer) is an option preset.

### 5.2 OCV vs SoC

Values at 25 °C, rested, C/20 average of charge and discharge.

| SoC | 1.00 | 0.95 | 0.90 | 0.80 | 0.70 | 0.60 | 0.50 | 0.40 | 0.30 | 0.20 | 0.15 | 0.10 | 0.05 | 0.02 | 0.00 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Li-ion NMC/NCA 21700 (P45B/P50B/50S class) [M] | 4.18 | 4.10 | 4.04 | 3.94 | 3.85 | 3.76 | 3.67 | 3.61 | 3.56 | 3.48 | 3.43 | 3.36 | 3.24 | 3.08 | 2.70 |
| LiPo LCO (4.20 V) [M] | 4.20 | 4.15 | 4.11 | 4.02 | 3.95 | 3.87 | 3.84 | 3.80 | 3.77 | 3.73 | 3.70 | 3.65 | 3.55 | 3.40 | 3.00 |

Sources and notes:

- The Li-ion row follows the shape of the published LG M50 (NMC811/Si-graphite 21700) OCV data (Chen et al., *J. Electrochem. Soc.* 167:080534, 2020) [M].
- NMC rests at ≈ 3.7–3.8 V near 50 % and slopes steadily ([Hua Power](https://www.ihuapower.com/knowledge-base/open-circuit-voltage-ocv) [S, secondary]).
- The LiPo row is the common RC resting-voltage chart.
- Silicon-anode cells (Amprius): shift the Li-ion curve down ~0.1–0.2 V in the mid-range (3.4 V nominal).

### 5.3 Equivalent circuit and temperature

> Correction (current code): `src/physics/battery.js` has no RC branch (resistance is the 10 s DCR) and no entropic term. B = 2000 K by default. The thermal model is one lumped node for the whole pack with h ≈ 15 W/(m²·K) on the cell-block surface.

**Thevenin 1-RC per cell:**

V = OCV(SoC, T) − I·R₀(T, SoC) − V₁, with V̇₁ = I/C₁ − V₁/(R₁C₁)

Defaults for the P45B/P50B class [M, consistent with the [S] AC ≤8 mΩ and DCR10s <15 mΩ]:

- R₀ = 8 mΩ
- R₁ = 5 mΩ
- τ₁ = R₁C₁ = 25 s
- Total 10 s DCR ≈ 12 mΩ
- For the 50S: R₀ = 11, R₁ = 6 mΩ
- For LiPo 20 Ah class: R₀ = 2.0, R₁ = 1.0 mΩ
- SoC factor: multiply R by 1.5 below 15 % SoC and by 1.1 above 90 %.

**Pack:**

- R_pack = (N_s/N_p)·R_cell + R_wiring
- R_wiring ≈ 3–5 mΩ (connectors plus 10 AWG leads)

**Temperature (Arrhenius):**

R(T) = R₂₅·exp[B(1/T − 1/298.15)]

| B (K) | Factor at 0 °C | −10 °C | 40 °C |
|---|---|---|---|
| 2200 (default) | ×1.96 | ×2.67 | ×0.70 |

- Impedance activation energies of 20–31 kJ/mol are reported ([OSTI 1962091](https://www.osti.gov/servlets/purl/1962091) [S]), i.e., B = 2400–3700 K, mainly from charge transfer. Total DCR is less sensitive because ohmic terms barely change with temperature ([S, same search]). Allowed range for B: 1500–3000 K.

**Capacity vs temperature** (intrinsic, *excluding* IR sag) [M]:

| Temperature | 40 °C | 25 °C | 10 °C | 0 °C | −10 °C | −20 °C |
|---|---|---|---|---|---|---|
| Capacity factor | 1.01 | 1.00 | 0.98 | 0.96 | 0.93 | 0.85 |

**Do not double count.** Datasheet low-temperature capacity curves (≈ 85 % at −10 °C) already include the voltage-cutoff effect of higher resistance. The sim models sag explicitly, so use the milder intrinsic table above. Discharge is allowed from −40 to 60 °C, with severe loss below −30 °C (Molicel P45B spec [S]).

**Thermal model (lumped per cell):**

m c_p dT/dt = I²(R₀ + R₁) + I·T·dU/dT − hA(T − T_amb)

- m = 0.069 kg, c_p ≈ 1050 J/(kg·K) [M]
- hA ≈ 0.01–0.03 W/K per cell inside an insulated pack
- The entropic term is optional

Example at −10 °C hover: 17 A/cell with R = 32 mΩ gives 9.2 W/cell, or **+8 K/min**. Self-heating matters for the SKY3-008 cold case.

**Rate effects:**

- With an equivalent-circuit model, do *not* also apply Peukert.
- For a lumped energy-only mode, use C_eff = C·(I_ref/I)^(k−1), with k = 1.02–1.05 for Li-ion and 1.01–1.03 for LiPo [M].

**Cutoffs and usable energy:**

| Chemistry | Land / failsafe | Hard floor | Usable energy |
|---|---|---|---|
| Li-ion | 3.0–3.1 V/cell loaded (≈ 3.3 V rested, ~12–15 % SoC) | 2.5 V (spec minimum) | ≈ 85–90 % of rated |
| LiPo | 3.5 V loaded / 3.7 V rested | 3.3 V | ≈ 80 % of rated |

### 5.4 Worked example: the cold-end-of-mission check

- Pack: 6S4P P45B (or the equivalent 12S2P). Hover 1.5 kW gives 62.5 W/cell, ≈ 17–18 A/cell (≈ 4C).
- At 20 % SoC and −10 °C: V_cell = 3.48 − 17.5 × 0.032 = **2.92 V**. This is below the 3.0 V failsafe, so the landing hover would trip it.
- At 25 °C: 3.27 V.
- Mitigations the sim should let users explore: more parallel cells, a P50B, pack insulation or heating, a higher landing reserve, or a shorter final hover.

This is a key SKY3-001/008/009 interaction and should be a built-in scenario.

---

## 6. Avionics and servo power budget

| Item | Nominal | Peak / notes | Source |
|---|---|---|---|
| Pixhawk 6X / Cube Orange+ | 2.5 W (~0.5 A @ 5 V) | +~1 W IMU heater when cold [M] | A 2015 Pixhawk with GPS and radio drew 280–480 mA ([DIYDrones](https://diydrones.com/profiles/blogs/pixhawk-and-apm-power-consumption) [S]); 6X ports limited to 1.5 A per group ([Holybro](https://holybro.com/products/pixhawk-6x) [S]) |
| GNSS (Here4 / F9P) | 0.75 W (130–150 mA) | ≤1 W | [CubePilot forum](https://discuss.cubepilot.org/t/here-4-gnss-power-consumption/14945) [S] |
| Telemetry RFD900x | 0.3 W RX (60 mA) | 5 W TX peak (~1 A @ +30 dBm); about 1.5 W average | [RFD900x datasheet](https://files.rfdesign.com.au/Files/documents/RFD900x%20DataSheet.pdf) [S] |
| RC receiver, airspeed, power module, compass | 0.5–1 W | | [M] |
| Raspberry Pi 5 | 3–5 W idle, 8–12 W load | | [S, secondary comparisons] |
| Jetson Orin Nano (8 GB) | 7 / 15 W modes; 25 W / MAXN_SUPER on Super | 5–6 W idle | [Jetson nvpmodel table](https://physicalfleet.io/jetson-tools/power-modes) [S, secondary] |
| Camera / payload sensor | 2–5 W | | [M] |
| Servos (6–8: ailerons, elevator/ruddervators, rudder, 2 tilt) | ~0.6 W each holding (~0.1 A @ 6 V), 3–6 W total | 10–15 W per tilt servo for 2–5 s during transition; stall 2.4–3 A each | [HeliFreak spec quotes](https://www.helifreak.com/showthread.php?t=740549) [S, weak], [M] |
| BEC efficiency | 0.85–0.92 | | [M] |

**Totals (battery side, after BEC):** ≈ 15–18 W with an RPi 5, ≈ 25–35 W with a Jetson. That is 5–12 % of a ~300 W cruise power, so model it as a constant load plus transition spikes.

---

## 7. Unit tests to implement

1. **Momentum limit.** With Cd = 0, uniform blades, no tip loss: FM → 1.0 ± 0.01, and λ_i = √(C_T,r/2) at hover.
2. **Coefficient conversion.** C_T,prop/C_T,r = π³/4 = 7.752; C_P ratio = π⁴/4 = 24.35; J = π λ_c.
3. **Glauert limits.** For μ ≫ λ, λ_i → C_T/(2μ). With μ = 0 and λ_c = 0, it returns the hover value.
4. **Static validation.** Bands P2/P3/P7 and point P1 (§3.1) pass.
5. **Edgewise trend P8.** Thrust is monotonic in μ at α_p = 90° and fixed RPM, the H-force is positive downstream, and roll-moment sign flips with rotation direction.
6. **VRS curve.** Reproduce the 1.15 / 1.97 / 1.18 points. Induced velocity is continuous within 20 % at x = 0 and x = −2.
7. **Motor static check.** MN501-S + 20×6 at 24 V and 100 % duty gives 4.1 kgf ±15 %. MN601-S + 22×6.6 at 48 V gives 6.6 kgf at ≤1.5 kW.
8. **Energy conservation.** ∫V_bus I_bus dt = ∫P_shaft dt + losses (motor I²R + I₀V + ESC + battery I²R) to within 0.5 %.
9. **Battery.** OCV interpolation is monotonic. R(−10 °C)/R(25 °C) = 2.67 for B = 2200 K. A 1C discharge to 3.0 V loaded delivers 92–97 % of rated Ah at 25 °C. This depends on the low-SoC resistance multiplier; tune it to the vendor's 1C curve when available.
10. **Density.** At −10 °C and 40 °C, static thrust at fixed RPM changes by +9.5 % and −8.0 %.

---

## Sources

The main sources are linked inline. Further references:

- **Fetched or search-verified:**
  - [UIUC Propeller Data Site](https://m-selig.ae.illinois.edu/props/propDB.html)
  - [UIUC Vol 1](https://m-selig.ae.illinois.edu/props/volume-1/propDB-volume-1.html) (online data supersede the thesis tables)
  - [UIUC Vol 4](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html)
  - [APC performance data (PER3 files)](https://www.apcprop.com/technical-information/performance-data/)
  - [Johnson VRS model](https://rotorcraft.arc.nasa.gov/Publications/files/Johnson_AHS-SF2004.pdf)
  - [PX4 parameter reference](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference)
- **From memory, not re-verified:**
  - Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge 2006: Glauert inflow, tip loss, VRS curve, forward-flight C_T
  - Johnson, *Rotorcraft Aeromechanics*, 2013
  - Raymer, *Aircraft Design: A Conceptual Approach*: stopped and windmilling prop drag
  - Beard & McLain, *Small Unmanned Aircraft*, 2012: post-stall blend
  - Drela, QPROP motor model
  - Chen et al. 2020: LG M50 OCV
- **Not reachable:** UIUC, APC and T-Motor pages could not be fetched (host DNS blocked in this container), so the [M] UIUC/APC/T-Motor numbers above should be checked against the primary data before tolerances are tightened.
