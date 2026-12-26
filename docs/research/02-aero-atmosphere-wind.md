# 02 — Full-envelope aerodynamics, slipstream, atmosphere, wind & gusts

> **Status (added 2026-12-25):** historical research record of 2026-12-21, written before the simulator code. It is kept as written, apart from the "Correction (current code)" notes added on 2026-12-22. The current model is in [PHYSICS.md](../PHYSICS.md): §6 lifting surfaces and drag bodies, §3.3 rotor wake, §9 atmosphere and wind. Where this note and PHYSICS.md differ, PHYSICS.md and the code are right. Changed later and not shown below: the physics-audit fixes ([PHYSICS_AUDIT_RESPONSE.md](../PHYSICS_AUDIT_RESPONSE.md)), such as dynamic stall, flap-dependent stall and downwash lag (F15), drag of tilting nacelles (F05), step-independent turbulence (F04) and Oswald factors calibrated against a lifting line (F14: 0.87 main wings, 0.91 tailsitter); fully turbulent body skin friction ([PARAMETER_SET.md](../PARAMETER_SET.md), D-G2); and two motor-placement-study terms, segmented tube drag in the rotor wash (E1, PHYSICS.md §6.5) and the optional slipstream swirl (E10, PHYSICS.md §3.6). §6.1 below says swirl "can be neglected at first order"; that is still the default.

Scope: the aerodynamic, atmosphere and disturbance models for the Sky 3-1 browser 6-DOF sim (strip theory, ±180° AoA, hover → transition → cruise → back-transition). Every number has a tag:
**[S]** = confirmed in a search result (source given). **[M]** = from memory of standard texts (Beard & McLain 2012, Raymer, Nelson, Hoerner, DATCOM, MIL-F-8785C, Leishman). **[C]** = computed here from the given equations (script check, ISA/Dryden values to 3 significant figures).
WebFetch could not reach any host from this container, so primary PDFs were not opened. Only search snippets, memory and computation were used.

---

## 1. Lifting-surface model valid over α ∈ (−180°, 180°]

### 1.1 Strip geometry and local flow (applies to every surface: wing, tails, V-tail panels, tilt-wings, elevons)
- Split each panel into N strips: 10–20 per wing semispan, 4–6 per tail panel. Each strip stores its quarter-chord point r_i (body FRD), chord c_i, span ds_i, and unit vectors x̂_s (chord, LE→TE reversed, so +forward), ŝ (span), n̂ = x̂_s × ŝ (lift normal). Tilt-wing and tailsitter panels rotate these vectors with the tilt angle.
- Local air velocity at the strip: **V_loc = V_body + ω × r_i − R_bn·W_n(r_i, t) + v_ss,i** (v_ss = propeller slipstream velocity, §6, along −thrust axis when the strip is inside the slipstream tube).
- Remove the spanwise component (simple sweep theory): V_n = V_loc − (V_loc·ŝ)ŝ. Then **α = atan2(V_n·n̂_down, V_n·x̂_s)** over the full (−π, π]. q = ½ρ|V_n|².
- Lift acts ⟂ V_n in the (x̂_s, n̂) plane and drag acts ∥ V_n. Add a pitching moment about c/4 along ŝ. The ω×r term gives roll and pitch damping (C_lp, C_mq) and the tail-arm effect without hand-tuned derivatives.
- Precompute each surface's C_L(α), C_D(α), C_m(α) table at 0.5° steps over −180…180° at init (or when parameters change), then interpolate linearly. The same table format can import XFOIL/AirfoilPrep polars later.

### 1.2 Attached-flow (pre-stall) 3-D coefficients
- **Lift slope (Helmholtz/DATCOM)** [M]: C_Lα = 2πA / [2 + √(A²β²/κ² · (1 + tan²Λ_c/2 / β²) + 4)], where κ = c_lα/(2π) ≈ 0.90–0.95 at Re 2–5×10⁵, and β = √(1−M²) ≈ 1. Beard & McLain use the κ=1, Λ=0 special case C_Lα = πA/(1+√(1+(A/2)²)) [M].
- **Oswald e (Raymer, straight wing)** [S: Princeton MAE331 lecture; Böhnke/DLR; Raymer]: e = 1.78(1 − 0.045 A^0.68) − 0.64. Do not use it below A≈4, where it gives e > 0.93 (e = 1.01 at A = 2). Alternative (Kroo) [M]: 1/e = 1/(0.99·s) + 0.38·C_Dp·πA, with s = 1 − 2(d_fus/b)².
- Induced drag: C_Di = C_L²/(πeA). In strip theory you can either use the 3-D slope for each strip, or use 2-D data with a uniform induced angle α_i = C_L,wing/(πeA) from one fixed-point iteration. Multiply α_i by (1−σ) so it disappears in separated flow.

| A | C_Lα (κ=0.95) /rad [C] | e Raymer [C] | dε/dα = 2C_Lα/(πA) [C] | CD90 (StC fit) [C] | CD_max Viterna [C] |
|---|---|---|---|---|---|
| 2 | 2.56 | (1.01, invalid) | 0.82 | 1.18 | 1.15 |
| 4 | 3.77 | 0.93 | 0.60 | 1.19 | 1.18 |
| 6 | 4.37 | 0.87 | 0.46 | 1.23 | 1.22 |
| 8 | 4.72 | 0.81 | 0.38 | 1.28 | 1.25 |
| 10 | 4.94 | 0.76 | 0.32 | 1.33 | 1.29 |
| 12 | 5.10 | 0.71 | 0.27 | 1.38 | 1.33 |

### 1.3 Beard & McLain sigmoid blending (exact form)
Beard & McLain, *Small Unmanned Aircraft* (2012), eqs. 4.9–4.10 [M; structure confirmed S: BYU thesis, last_letter docs, arXiv 2606.01397]:

C_L(α) = [1 − σ(α)]·(C_L0 + C_Lα α) + σ(α)·[2 sign(α) sin²α cos α]

σ(α) = [1 + e^{−M(α−α0)} + e^{M(α+α0)}] / {[1 + e^{−M(α−α0)}]·[1 + e^{M(α+α0)}]}

C_D(α) = C_Dp + (C_L0 + C_Lα α)²/(πeA)   (B&M original, valid pre-stall only)

**A safer form** (algebraically identical) [C]: 1 − σ = Λ(M(α0 − α)) · Λ(M(α + α0)), where Λ(x) = 1/(1+e^{−x}). This form cannot overflow. It also allows asymmetric stall: **1 − σ = Λ(M(α0⁺ − α))·Λ(M(α − α0⁻))**, with α0⁻ < 0 (cambered sections stall earlier at negative α, e.g. α0⁺ = +14°, α0⁻ = −10°).

Published parameters: Aerosonde (2.9 m, 13.5 kg) uses **M = 50, α0 = 0.4712 rad (27°)** [S: arXiv 2606.01397 citing B&M App. E; mavsim parameter files]. A BYU thesis fits α0 = 15° for a real airframe [S]. 27° is far beyond the true stall of a Re 3×10⁵ wing, so do not copy it.
- 10–90 % blend width = 2 ln 9 / M [C]: M = 25 → 10.1°, 30 → 8.4°, 40 → 6.3°, 50 → 5.0°, 60 → 4.2°.
- **Recommended:** α0⁺ = 3-D stall angle (2-D α_stall + ~1°). M = 50–60 for thin sections with abrupt leading-edge stall (MH32, E387). M = 30–40 for thick sections with trailing-edge stall (SD7062, NACA 4412). Default **α0⁺ = 14°, α0⁻ = −10°, M = 40**.

**Defect to fix:** B&M's post-stall term 2 sin²α cos α comes from Newtonian C_N = 2 sin²α. It is low by a factor of 2–3 at α = 15–30° and high at α = 90° (gives 2.0, the 2-D value, where a finite wing is ~1.3). The B&M drag also grows without bound. Use §1.4 for the post-stall branch inside the same σ blend.

### 1.4 Post-stall / flat-plate branch
- **CD90 as a function of aspect ratio** (Hoerner-based fits) [S: Lindenburg/StC via kimerius ECN-RX-01-004 copy]: **CD90 = 2.0 − 0.82(1 − e^{−17/A})** (StC). The Montgomerie variant is 1.98 − 0.81(1 − e^{−20/A}). Both give 1.98–2.0 as A→∞ and ≈1.2 for a square plate [S: ficientdesign Hoerner table: AR 1 → 1.28, 2-D strip → 1.98]. For low-AR tailsitter wings (A 3–5) use 1.2. For A 8–12 use 1.28–1.38.
- **Normal force** (Hoerner/Lindenburg) [M]: C_N = CD90 · sin α / (0.56 + 0.44|sin α|). This is better than the pure CD90·sin α between 20° and 60°. Tangential (chordwise) force C_T ≈ ½·C_D0·cos α [M].
  Comparison at A = 8 (CD90 = 1.28) [C]:

  | α | B&M 2sin²α | CD90·sin α | Lindenburg |
  |---|---|---|---|
  | 20° | 0.23 | 0.44 | 0.62 |
  | 30° | 0.50 | 0.64 | 0.82 |
  | 45° | 1.00 | 0.90 | 1.04 |
  | 90° | 2.00 | 1.28 | 1.28 |
- Wind-axis forces from the plate: C_L,fp = C_N cos α − C_T sin α, and C_D,fp = C_N sin α + C_T cos α. Use C_D,fp ≥ C_D0.
- **Viterna–Corrigan** (alternative, for use with 2-D polar tables) [S: MDPI, UNINA PhD; equations M]: for α_s < α ≤ 90°:
  C_L = A1 sin2α + A2 cos²α / sin α, C_D = B1 sin²α + B2 cos α,
  B1 = C_Dmax = 1.11 + 0.018A (A ≤ 50; 2.01 above), A1 = B1/2,
  A2 = (C_Ls − C_Dmax sin α_s cos α_s)·sin α_s/cos²α_s, B2 = (C_Ds − C_Dmax sin²α_s)/cos α_s.
  For 90° < α < 180°, reflect: C_L(α) = −0.7·C_L(180°−α) and C_D(α) = C_D(180°−α) (the Tangler/AirfoilPrep 0.7 factor) [M]. Tangler & Ostowari give C_Dmax = 1.0 + 0.065A [S: NREL/NLR HAWT report]. One AeroDyn comparison found Viterna up to 40 % off in C_l at 30° [S: GitHub AeroElast issue]. Treat it as engineering-grade only.

### 1.5 Centre-of-pressure migration and C_m
- Attached flow: C_m,c/4 = C_m0 (the 2-D section value). Static stability then comes from the strip positions.
- Separated flow (AirfoilPrep/Hansen) [M]: **C_m,c/4 = −C_N·(x_cp/c − 0.25)**, with x_cp/c = 0.5 − 0.175(1 − 2ψ/π)·sign(cos α), where ψ = |α| if |α| ≤ 90°, else π − |α|. This gives x_cp ≈ 0.36c at 20°, 0.50c at 90° and 0.675c at 180°. It agrees with the flat-plate data of Fage & Johansen (stall near 9° in 2-D, CP 0.35–0.40c at 20–30°) [S: MDPI Energies 8:2438 on Fage & Johansen].
- Blend: C_m = (1−σ)C_m0 + σ·C_m,fp.

### 1.6 Reversed flow (|α| → 180°: tailwind in hover, tailsitter descent, back-transition)
The sharp trailing edge becomes the leading edge. Model a small attached region around ±180° with a second sigmoid σ_r centred at |α| = 180° − α_r, where α_r = 6–8°:
- C_L,rev = k_rev·C_Lα·δ with δ = α − π·sign(α) and k_rev ≈ 0.7–0.8. Camber can be ignored (error < 0.1 in C_L).
- C_D,rev,min ≈ 0.025–0.05, about 2–3× the forward C_d0 [M].
- x_cp → 0.75c (the reversed quarter chord), so C_m,c/4 = −0.5·C_N,rev.
- Assembly: C = (1−σ)·C_att + σ·[(1−σ_r)·C_fp + σ_r·C_rev].

### 1.7 Optional dynamic-stall lag (hysteresis during fast transitions)
Goman–Khrabrov-type [M]: τ1·σ̇_d + σ_d = σ(α − τ2·α̇), with τ1 ≈ 10–20·c/V and τ2 ≈ 3–5·c/V. For c = 0.3 m and V = 15 m/s, τ1 ≈ 0.2–0.4 s. Leave it off for the quasi-steady baseline. Turn it on when tilt rates exceed ~30°/s.

---

## 2. Airfoils for 2–3 m span UAVs (Re 2–5×10⁵)

> Correction (current code): the SD7062 used by the presets has c_lα = 5.7/rad and c_lmax = 1.35 (`src/vehicle/presets.js`), not the 5.8 / 1.45 suggested below.

Re = ρVc/μ ≈ 4.1×10⁵ for c = 0.30 m at 20 m/s (ISA SL) [C]. Values are approximate, for Re ≈ 3×10⁵. The E387 row is partly sourced. The rest are [M], from the UIUC LSAT volumes (Selig et al., https://m-selig.ae.illinois.edu/uiuc_lsat/Low-Speed-Airfoil-Data-V3.pdf) and XFOIL experience.

| Airfoil (t/c) | c_l0 | α_L0 | c_lα /rad | c_lmax (α) | c_d,min | c_m,c/4 | Use |
|---|---|---|---|---|---|---|---|
| **E387** (9.1 %) | 0.40 | −3.8° | 5.7 | **1.29** [S] (12°) | 0.009–0.010 | −0.08 to −0.10 | efficient main wing |
| **SD7062** (14 %) | 0.42 | −4.0° | 5.8 | 1.4–1.6 (14–16°; 1.66 clean at higher Re [S]) | 0.010–0.012 | −0.09 | **recommended main wing**: deep spar, gentle stall |
| Clark Y (11.7 %) | 0.38 | −3.5° | 5.7 | 1.2–1.3 (13°) | 0.011–0.012 | −0.08 | robust, flat bottom |
| NACA 4412 (12 %) | 0.42 | −4.0° | 5.8 | 1.3–1.4 (14°) | 0.011–0.013 | −0.09 to −0.10 | robust |
| MH32 (8.7 %) | 0.28 | −2.5° | 5.9 | 1.1–1.2 (11°) | 0.007–0.008 (bucket ends at c_l≈0.25 [S]) | −0.05 | fast cruise, thin |
| NACA 0009/0012 | 0 | 0 | 5.7 | 0.9 / 1.05 (11°) | 0.009 / 0.011 | 0 | tails, fins |
| MH45 / S5010 (reflexed) | 0.1–0.2 | −1 to −2° | 5.6 | 0.95–1.1 | 0.008–0.010 | ≈0 to +0.01 | tailsitter flying wing |

Sim default for the main configuration: SD7062-like section, c_l0 = 0.42, c_lα = 5.8/rad, c_lmax = 1.45, c_d0 = 0.011, c_m0 = −0.09. Trade-off: hot/high conditions (§7) lower Re by ~28 %, so add 10–20 % to c_d0 and take 0.05–0.1 off c_lmax.

---

## 3. Control surfaces

**Effectiveness τ = dα_0/dδ.** Thin-airfoil theory [M; values C]: τ_th = 1 − (θ_f − sin θ_f)/π, where θ_f = arccos(2E − 1) and E = c_f/c.

| E = c_f/c | 0.10 | 0.15 | 0.20 | 0.25 | 0.30 | 0.35 | 0.40 | 0.50 |
|---|---|---|---|---|---|---|---|---|
| τ_th [C] | 0.40 | 0.48 | 0.55 | 0.61 | 0.66 | 0.71 | 0.75 | 0.82 |
| τ empirical (Nelson) | 0.30 | 0.36 | **0.41** [S] | ~0.48 [S: Cornell "≈50 % for 25 % chord"] | 0.52 | 0.56 | 0.62 | 0.70 |

- Use **τ = 0.8·τ_th** at small δ. Large-deflection factor K′(δ) [M, DATCOM plain flap]: 1.0 for |δ| ≤ 10°, 0.8 at 20°, 0.62 at 30°, 0.5 at 40°. **Effective maximum ≈ 25°**: past that, ΔC_L hardly grows while drag does.
- Strip implementation: α_eff = α + τ·K′(δ)·δ in the attached branch. In the separated branch use α + 0.5·τ·δ inside the plate formulas, which keeps C_N continuous.
- Deflection drag (Raymer, plain flap) [M]: ΔC_D0 = 0.0144·(c_f/c)·(S_flapped/S_ref)·(δ_deg − 10), for δ > 10°.
- **Hinge moment for servo sizing:** H = q·S_f·c_f·(C_h0 + C_hα·α + C_hδ·δ). Plain unbalanced flap, E ≈ 0.25 [M, DATCOM/Roskam typical, ±50 %]: **C_hα ≈ −0.30/rad, C_hδ ≈ −0.60/rad**.
  Worked example [C]: aileron 0.60 m × 0.07 m (S_f = 0.042 m²), V = 30 m/s (q = 551 Pa ISA; 604 Pa at −10 °C), δ = 25°, α = 12°. C_h = 0.30·0.21 + 0.60·0.44 = 0.33, so H = 0.53 N·m (5.4 kgf·cm). With FoS 1.5 and −10 °C air, choose a servo of at least 9 kgf·cm. Tailsitter elevons in hover use q_slipstream (§6), which is similar to the cruise value.
- Typical small-UAV sizing [M]:

  | Surface | Chord share | Span share | Throw |
  |---|---|---|---|
  | Aileron | 20–30 % of chord | outer 40–60 % of semispan | ±20–25° |
  | Elevator | 30–45 % of tail chord | full span | ±25° |
  | Rudder | 30–50 % of fin chord | — | ±25–30° |
  | Elevon | 20–25 % of chord | — | ±25° total, shared between pitch and roll |
- **Mixing** (TE-down positive; δ_a positive = positive roll moment):
  - Elevons: δ_L = δ_e + δ_a, δ_R = δ_e − δ_a.
  - Upright V-tail: δ_L = δ_e − δ_r, δ_R = δ_e + δ_r. Inverted V flips the rudder sign.
  - The sim already uses a WLS allocator over an effectiveness matrix, so derive the signs from the strip model numerically (finite-difference each surface) instead of hard-coding them. Saturation priority: attitude-critical axis first. In tailsitter hover keep about 30 % of δ_max for roll.

---

## 4. Downwash, tail efficiency, tail sizing

- Downwash: **ε = ε0 + (dε/dα)·α_w**, with dε/dα = 2C_Lα,w/(πA) and ε0 = 2C_L0,w/(πA) (elliptic far field) [M]. The DATCOM correction [M] is dε/dα = 4.44[K_A K_λ K_H √cos Λ_c/4]^1.19, with K_A = 1/A − 1/(1+A^1.7), K_λ = (10−3λ)/7 and K_H = (1−|h_H/b|)/(2l_H/b)^(1/3). For A = 10, λ = 0.6, l_H/b = 0.35, h_H/b = 0.05 it gives 0.29, against 0.32 elliptic [C].
- Downwash lag: evaluate ε at the tail using α_w(t − l_t/V), or add C_mα̇ = −2η_t·a_t·V_H·(l_t/c̄)·dε/dα.
- Downwash vanishes as the wing stalls: multiply ε by (1−σ_wing). For α_w > 90° it reverses (upwash on the tail); simply set ε = 0 outside |α_w| < α0.
- Tail dynamic-pressure ratio: **η_t = 0.90** for a conventional low tail (range 0.85–0.95) and 1.0 for a T-tail, V-tail out of the wake, or twin-boom high tail [M]. In a slipstream: η_t = 1 + (S_t,ss/S_t)·((V_ss/V)² − 1).
- **Tail volume coefficients** (V_h = S_h·l_h/(S·c̄), V_v = S_v·l_v/(S·b)): RC/small UAV V_h = 0.4–0.6 and V_v = 0.03–0.05 (below 0.025 the aircraft wanders in yaw) [S: uavmodel blog]. Sailplane V_h = 0.50, V_v = 0.02 [S: gitlab tail-sizing notes]. A UAV MDO study used 0.49 / 0.017 [S: ICAS 2018]. Defaults: **V_h = 0.45, V_v = 0.035**.
- **V-tail equivalence**: S_h,eq = S_V·cos²Γ and S_v,eq = S_V·sin²Γ [S: aeromodel V-tail note quoting NACA TR-823 (Purser & Campbell 1945); Drela convention per da3Dalus issue]. NACA 823 found side-force effectiveness slightly below sin² (a "0.7·sin" factor up to ~40°) [S]. Choose Γ = atan√(S_v,req/S_h,req). Example: V_h 0.45, V_v 0.03, b = 2.9 m, c̄ = 0.3 m, so S_v/S_h = 0.64 and Γ ≈ 39° [C]. In strip theory, model the V-tail as two inclined panels and the equivalence falls out by itself. The inverted V gives proverse roll from rudder but reduces ground and prop clearance (SKY3-012).

---

## 5. Parasite drag build-up for small VTOL UAVs

Component build-up (Raymer) [M]: **C_D0 = Σ C_f·FF·Q·S_wet / S_ref + ΣCdA_misc / S_ref**
- C_f,lam = 1.328/√Re. C_f,turb = 0.455/(log10 Re)^2.58. Mixed (transition at Re 5×10⁵): C_f = 0.455/(log10 Re)^2.58 − 1700/Re.
- Wing FF = 1 + (0.6/(x/c)_m)(t/c) + 100(t/c)⁴. Drop Raymer's Mach factor at M < 0.1.
- Body FF = 1 + 60/f³ + f/400 with f = l/d: f = 5 → 1.49, f = 8 → 1.14, f = 30 (boom) → 1.08 [C].
- S_wet,wing ≈ S_exposed·(1.977 + 0.52 t/c). Interference Q = 1.0 (filleted) to 1.3 (booms or nacelles on the wing).

CdA guide (engineering estimates [M/C] unless tagged), S_ref ≈ 0.8 m²:

| Item | CdA (m²) | ΔC_D0 on 0.8 m² |
|---|---|---|
| Wing profile (S 0.8, c_d ≈ 0.009–0.011) | 0.0075–0.009 | 0.009–0.011 |
| H+V tail (0.15–0.2 m²) | 0.0015–0.002 | 0.002 |
| Fuselage pod, payload bay 300×200 (frontal ≈ 0.035 m², C_D,front 0.15–0.25) | 0.005–0.009 | 0.006–0.011 |
| Carbon boom Ø22 × 0.9 m (axial) | 0.0003–0.0005 each | 0.0005 each |
| Exposed outrunner nacelle Ø55 (bluff, C_D,front 0.5–0.8) | 0.0012–0.002 each | 0.002 each |
| Stopped 2-blade 15–18" prop, **blades aligned** with flow | 0.0005–0.001 each | ~0.001 each |
| Stopped prop, **blades across** flow (sections at their pitch angle, partly stalled) | 0.003–0.006 each | 0.004–0.007 each |
| Fixed skid / strut gear (cylinders, C_D ≈ 1.1) | 0.002–0.005 | 0.003–0.006 |
| Antennas, pitot, linkages, tilt servos | 0.001–0.002 | 0.002 |

Measured anchors: stationary lift props turned perpendicular rather than parallel raised total drag **by up to 30 %**, and stopped-prop position changed L/D **by up to 36 %**, with negligible effect on lift (Re 4.3×10⁵) [S: Westcott et al., *Aerosp. Sci. Technol.* 141 (2023) 108552]. Mathur & Atkins (arXiv 2301.12316) measured a QuadPlane: lowest drag in plane mode, and higher drag in hybrid mode than quad mode because of rotor–wing interference [S]; numeric C_D0 not retrieved. A Monash quadplane build-up predicted 9.7 N at 25 m/s and was validated by incremental wind-tunnel build-up [S: Wang & Chan 2019]. A 26-propeller tunnel study found small, low-pitch inactive props give the least drag [S: IOP MSE 705 012007].

**Recommended C_D0 defaults (on wing area) [M/C]:**

| Configuration | C_D0 |
|---|---|
| Clean fixed wing | 0.025–0.030 |
| **2+2 tilt-rotor (main)** (2 stopped rear props aligned, 4 nacelles, gear) | 0.033–0.038 |
| Tri tilt-rotor | 0.032–0.036 |
| Quad tilt-rotor (all props run in cruise, no stopped props) | 0.030–0.035 |
| Osprey-style wingtip twin | 0.030–0.034 |
| **Quadplane** (4 stopped lift props + 2 long booms) | 0.040–0.050 (0.055 if props are not aligned) |
| Quad tailsitter flying wing | 0.022–0.028 |
| Tandem tilt-wing | 0.030–0.036 |

**Requirement for the main design:** the rear props must be indexed to stop aligned with the flow.

---

## 6. Propeller slipstream, wing download, tilt-wing and tailsitter effects

> Correction (current code): the wake (`rotorWashVelocity` in `src/physics/rotor.js`) is a skewed cylinder with mass-conservation contraction, faded between 5R and 8R. There is no finite-slipstream factor k_ss and no separate download coefficient k_dl; download comes from the wash acting on the wing strips and drag bodies.

### 6.1 Momentum-theory slipstream
- Induced velocity at the disk (axial component V_ax of the inflow): **v_i = −V_ax/2 + √((V_ax/2)² + T/(2ρA))**. Far wake: V_ax + 2v_i = √(V_ax² + 2T/(ρA)) [S: momentum-theory derivation, consistent with DLR tilt-wing report].
- **Axial development** (vortex-cylinder model, uniform loading) [M: Leishman/McCormick]: Δv(x) = v_i·(1 + x/√(R² + x²)). Contraction from continuity: **r(x) = R·√((V_ax + v_i)/(V_ax + Δv(x)))**. Far-wake contraction in hover is R/√2 [S: NASA TM X-62138, matches momentum theory].
  Hover values [C]:

  | x/R | 0.25 | 0.5 | 1 | 2 |
  |---|---|---|---|---|
  | Δv/v_i | 1.24 | 1.45 | 1.71 | 1.89 |
  | r/R | 0.90 | 0.83 | 0.77 | 0.73 |
- **Strip coupling:** a strip is immersed if its distance from the prop axis is < r(x), where x is the distance downstream along the slipstream direction. Use a cosine taper over the outer 15 % of r so forces stay continuous. Add **v_ss = −k_ss·Δv(x)·t̂_thrust** to V_loc. Here k_ss is the finite-slipstream-height correction (Veldhuis 2005; Patterson 2016) [M]: k_ss ≈ 0.4 for D/c ≈ 1, 0.7 for D/c ≈ 2, →1 for D/c > 4; default 0.7. Swirl can be neglected at first order. Apply decay/mixing beyond x > 4R (multiply by e^{−(x−4R)/(4R)}).
- Wing in slipstream: blown dynamic pressure q_ss = ½ρ|V + v_ss|². A tail in the slipstream gets η_t > 1 (§4).

### 6.2 Hover download
- Measured: about **10 % of rotor thrust** on current tiltrotors (~6000 lb for the V-22), and **10–15 %** in full-scale tests [S: Potsdam, NASA Ames AHS papers; NLR reports]. Download falls as flap deflection rises [S: NLR]. Active flow control on XV-15 flaps cut download by up to 14 % [S: U. Arizona]. CFD flaperon setting 67° vs 72.5° changed download by up to 4 % [S: Potsdam].
- Model [derived, C]: D = ½ρ·v_w²·S_imm·C_D,dl and T = 2ρA·v_i², so **D/T = (C_D,dl/4)·(v_w/v_i)²·(S_imm/A) ≈ k_dl·S_imm/A** with k_dl ≈ 0.6–1.0 (C_D,dl ≈ 1.2–1.5 with fountain effects; v_w/v_i ≈ 1.3–1.5 at z = 0.3–0.5R). Default k_dl = 0.75. The Polimi tiltrotor work uses a 2-D flat-plate C_D ≈ 2 [S]. Flaperons at 60–70° cut the effective S_imm by about the flap chord fraction.
- Estimates for the presets [C, from the formula]:

  | Configuration | Hover download (fraction of thrust) |
  |---|---|
  | **Osprey-style on a small UAV** (R = 0.30 m, c = 0.30 m, S_imm/A ≈ 0.25–0.3) | **15–20 %** (10–14 % with drooped flaperons, or less with rotors overhanging the tip) |
  | **2+2 main** (front rotors on booms ≥ 0.5D ahead of LE; rear rotors aft of TE) | 1–4 % (booms, plus tail if a rear rotor sits over it) |
  | Quadplane | 2–6 % |
  | Tri-tilt | 2–4 % |
  | Quad tilt (Wingcopter-like) | 2–4 % |
  | Tilt-wing | 0–2 % |
  | Tailsitter | ≈0 % (wing parallel to the slipstream) |

  Download adds directly to the required hover thrust, and to power at the ^1.5 power: 15 % download costs ≈ 23 % more hover power.

### 6.3 Tilt-wing slipstream
Local wing AoA in the slipstream [S, concept: DLR May & Milz; Aerospace 11:283]: α_eff = atan2(V∞ sin α_w, V∞ cos α_w + k_ss·Δv). The slipstream lowers α_eff and raises the apparent stall angle. The effect fades at low thrust (decelerating or descending transitions), where the wing goes post-stall [S: Springer 2026 tilt-wing OCP].
- No-stall condition: Δv ≥ V∞ sin α_w / tan α_stall − V∞ cos α_w. Example [C]: V∞ = 8 m/s, α_w = 60°, α_stall = 14° needs Δv ≥ 24 m/s, i.e. about 2v_i of a small UAV at 200–300 N/m² disk loading. So it is marginal: outboard sections outside the slipstream stall.
- Schedule: tilt to keep α_eff < α0 − 3°.

### 6.4 Tailsitter elevons in prop wash
Elevon force = q_ss·S_e,imm·C_Lα,2D·τ·δ + q∞·S_e,free·(…) [S, concept: Lustosa/Moschetta φ-theory, JGCD 2019 DOI 10.2514/1.G003374; arXiv 2207.13218 "elevons in rotor wash remain effective in static hover"].
- Example [C]: v_i ≈ 12 m/s (T = 120 N, 4 × 13" props). At the elevon (x ≈ 1.5R), Δv ≈ 1.83·v_i ≈ 22 m/s, so q_ss ≈ 296 Pa: hover authority ≈ cruise authority × immersed fraction.
- **Wind exposure in hover:** in a 10 m/s crosswind, a tailsitter wing (S = 0.6 m², CD90 1.2) takes 44 N of side force, about 35 % of a 13 kg weight. It must lean ≈ 19° into wind (18.6 N at 6.5 m/s) [C]. Tiltrotors present the wing edge-on to a crosswind. In a headwind they gain wing lift; in a tailwind they see reversed flow (§1.6).

---

## 7. ISA atmosphere

Equations [M; ISA standard]:
- T = T0 − 0.0065h, with T0 = 288.15 K.
- p = 101325·(1 − 2.25577×10⁻⁵h)^5.25588.
- ρ = p/(R·T), R = 287.05 J/kg/K.
- a = √(1.4RT).
- Sutherland viscosity: μ = 1.458×10⁻⁶·T^1.5/(T + 110.4).
- **Off-standard day:** keep p from the pressure altitude and use the actual T.
- Humidity (optional): ρ = p_d/(R_d T) + p_v/(R_v T), R_v = 461.5. At 40 °C, 50 % RH, density is −1.4 % [C].

| Site | T (°C) | p (Pa) | ρ (kg/m³) | σ = ρ/ρ0 | μ (Pa·s) | Hover P / P_ISA = √(ρ0/ρ) |
|---|---|---|---|---|---|---|
| SL | −10 | 101325 | 1.341 | 1.095 | 1.67e-5 | 0.956 |
| SL | 15 (ISA) | 101325 | 1.225 | 1.000 | 1.79e-5 | 1.000 |
| SL | 40 | 101325 | 1.127 | 0.920 | 1.91e-5 | 1.042 |
| 1500 m | −10 | 84556 | 1.119 | 0.914 | 1.67e-5 | 1.046 |
| 1500 m | 5.25 (ISA) | 84556 | 1.058 | 0.864 | 1.74e-5 | 1.076 |
| 1500 m | 40 | 84556 | **0.941** | 0.768 | 1.91e-5 | **1.141** |

All values [C]. Hover effects:
- Ideal hover power P = T^1.5/√(2ρA), divided by the figure of merit for real power, so P ∝ ρ^−½.
- With a fixed-pitch prop, rpm ∝ ρ^−½ at constant thrust, and torque (current) stays about the same.
- Maximum thrust at full throttle drops between ρ^⅓ (power-limited) and ρ¹ (rpm-limited). **T/W = 1.8 at ISA SL therefore becomes about 1.4–1.6 at 1500 m / +40 °C.** The SKY3-009 margin should be checked at the hot/high corner through the motor model.
- Reynolds number at 1500 m / +40 °C is 28 % below ISA SL [C].

---

## 8. Wind, turbulence and gusts

### 8.1 Mean wind and shear

> Correction (current code): `src/core/wind.js` uses a power law, U(h) = U6·(h/6)^(1/7) with h clamped to ≥ 0.5 m, not the log profile.
Log profile [M; MIL-F-8785C form]: U(h) = W20·ln(h/z0)/ln(6.1 m/z0). MIL-F-8785C uses z0 = 0.046 m (0.15 ft) for terminal phases and 0.6 m (2 ft) otherwise. Use z0 = 0.03 m for open grass.
- With W20 = 6.5 m/s and z0 = 0.03 m [C]: U = 3.4 m/s at 0.5 m, 4.3 m/s at 1 m, 6.3 m/s at 5 m, 8.5 m/s at 30 m.
- Clamp h ≥ 0.3 m.

### 8.2 Dryden turbulence, low altitude (10 ft < h < 1000 ft)

> Correction (current code): the filter speed is the vehicle speed relative to the mean wind, max(|v − U_mean|, 1 m/s), not the max(|V_air|, W20, 1) "hover fix" at the end of this section.
Sources: MIL-F-8785C; MIL-HDBK-1797 [S: MathWorks Dryden pages, Wikipedia, radlab-sketch implementation; exact TF forms M].
- **Intensities:** σ_w = 0.1·W20, and σ_u = σ_v = σ_w/(0.177 + 0.000823h)^0.4, with h in ft.
- Reference W20 levels: light = 15 kt (7.7 m/s), moderate = 30 kt (15.4 m/s), severe = 45 kt (23.1 m/s) [S: MathWorks].
- **Scale lengths** (8785C form): L_u = L_v = h/(0.177 + 0.000823h)^1.2 and L_w = h (h in ft). MIL-HDBK-1797 writes L_v = L_u/2 and L_w = h/2 but puts 2L in the transfer functions, so the result is identical [S: MathWorks "same transfer function after evaluating the scale lengths"].
- **Axes:** u is along the mean wind, v is horizontal cross-wind, w is vertical. Rotate into NED.
- Values [C] (σ in m/s, L in m, 8785C convention L_v = L_u, L_w = h):

| h (m) | L_u = L_v | L_w | σ_u/σ_w | σ_u at W20 = 4 | σ_u at W20 = 6.5 | σ_u at W20 = 10 |
|---|---|---|---|---|---|---|
| 5 | 37 | 5 | 1.94 | 0.78 | 1.26 | 1.94 |
| 10 | 67 | 10 | 1.89 | 0.76 | 1.23 | 1.89 |
| 30 | 152 | 30 | 1.72 | 0.69 | 1.12 | 1.72 |
| 60 | 220 | 60 | 1.54 | 0.62 | 1.00 | 1.54 |
| 120 | 275 | 120 | 1.32 | 0.53 | 0.86 | 1.32 |

σ_w = 0.40, 0.65 and 1.00 m/s for W20 = 4, 6.5 and 10 m/s. Clamp h ≥ 3 m (10 ft) for the formulas.

**Transfer functions** (8785C form, unit-variance normalisation) [M]:
- H_u(s) = σ_u·√(2L_u/(πV)) · 1/(1 + (L_u/V)s)
- H_v(s) = σ_v·√(L_v/(πV)) · (1 + √3(L_v/V)s)/(1 + (L_v/V)s)²
- H_w(s) = σ_w·√(L_w/(πV)) · (1 + √3(L_w/V)s)/(1 + (L_w/V)s)²
- Rotational terms:
  - H_p(s) = σ_w·√(0.8/V)·(π/(4b))^{1/6} / [L_w^{1/3}·(1 + (4b/(πV))s)]
  - H_q(s) = ±(s/V)/(1 + (4b/(πV))s)·H_w(s)
  - H_r(s) = ∓(s/V)/(1 + (3b/(πV))s)·H_v(s)

These |H|² reproduce the one-sided PSD (σ² = ∫₀^∞Φ dω) when they are driven by white noise of two-sided intensity π. Check: ∫₀^∞(1+3x²)/(1+x²)² dx = π [C]. With strip theory you can skip p, q and r: apply the gust at each strip with a linear spanwise w-gradient, and time-delay it to the tail by l_t/V.

**Discrete implementation** (dt = sim step, recompute coefficients when V or h changes by more than 5 %):
- u (exact AR(1)): a = e^{−V·dt/L_u}, u_{k+1} = a·u_k + σ_u·√(1−a²)·n_k, with n_k ~ N(0,1). The variance is exact for any dt.
- v, w (second order): use T = L/V, ω0 = 1/T and the state x = [x1, x2]:
  - ẋ1 = x2
  - ẋ2 = −ω0²·x1 − 2ω0·x2 + η
  - y = σ·√(L/(πV))·ω0²·(x1 + √3·T·x2)
- Exact transition: Φ = e^{−ω0·dt}·[[1 + ω0·dt, dt], [−ω0²·dt, 1 − ω0·dt]]. Drive it with B·√(π·dt)·n_k (Euler–Maruyama, fine for dt < T/20), or compute the exact Q_d with Van Loan once per update.
- MathWorks' discrete block uses first-order difference equations for all three components [S]. That is acceptable but under-represents the v/w spectral shape.
- **Unit test:** the sample σ over 10⁵ steps should be within ±5 % of target, and the autocorrelation of u at lag L/V should be e^{−1} ± 0.05.

**Hover (V → 0) fix:** frozen-turbulence mapping fails at zero airspeed [S: KTH thesis]. Dryden is also poor at low speed with large L [S: J. Aircraft, helicopter von Kármán study]. Because σ ∝ W20 at low altitude, a hovering vehicle in wind W has an airspeed of about W anyway. Use V_D = max(|V_air|, W20, 1 m/s) in the filters.

### 8.3 Discrete gusts
- **8785C / MathWorks "1-cosine" ramp** [S: MathWorks Discrete Wind Gust Model; 8785C description]:
  - v = 0 for x < 0
  - v = (v_m/2)(1 − cos(πx/d_m)) for 0 ≤ x ≤ d_m
  - v = v_m for x > d_m
  - x is the air distance travelled, ∫V dt. In hover, use the time form t_r = d_m/V_D.
  - Defaults d_m = [120, 120, 80] m and v_m = [3.5, 3.5, 3.0] m/s [M: MathWorks block defaults].
- **Full pulse:** v = (v_m/2)(1 − cos(2πx/d)) over 0 ≤ x ≤ d. CS-23/25 sweep the gust gradient H = d/2 over 9–107 m [S: DLR report].
- **Tune d_m to the modes:** d_m ≈ V·T_mode/2, e.g. short period T ≈ 1–1.5 s at 20 m/s gives d_m ≈ 10–15 m. For hover use rise times of 0.25, 0.5, 1, 2 and 4 s, which cover attitude (1–3 Hz) and position (0.2–0.5 Hz) loops.

### 8.4 Mapping the Sky 3 requirements onto the models
Peak gust ≈ U_mean + g·σ_u with peak factor g ≈ 3 [M]. With W20 = 6.5 m/s at 10–30 m, σ_u ≈ 1.1–1.2 m/s, so peaks reach ≈ 10 m/s. That matches the pairing of a 6.5 m/s weather limit (Weather, SKY3-001) with 10 m/s gusts (SKY3-008/009). Proposed test matrix:

| Case | Mean wind | Dryden | Discrete gust | Requirement |
|---|---|---|---|---|
| N1 cruise nominal | 4 m/s | W20 = 4 m/s (σ_w 0.4, 3σ peaks ≈ 6.5 m/s) | 1-cos +2.5 m/s (to 6.5 m/s), u/v/w, d_m 10–120 m | SKY3-001 |
| S1 hover / transition stress | 6.5 m/s | W20 = 6.5 m/s | 1-cos ΔV = 3.5 m/s (peak 10), head/cross/tail; vertical 1-cos 3.5–5 m/s; rise 0.5–4 s | SKY3-008, SKY3-009 |
| S2 deterministic worst case | 0 | off | 10 m/s 1-cos per axis from calm, d_m tuned | SKY3-008 |
| L1 landing | log profile, W20 = 6.5 m/s, z0 0.03 m | W20 = 6.5 m/s, h clamped to 3 m | — | SKY3-020 (1.5 m/s touchdown) |

**Gust load check for SKY3-004** (Pratt formula) [M; numbers C]:
- Δn = K_g·ρ·V·C_Lα·U/(2W/S), with K_g = 0.88μ_g/(5.3 + μ_g) and μ_g = 2(W/S)/(ρ·c̄·C_Lα·g).
- Example: m = 13 kg, S = 0.8 m², c̄ = 0.3 m, C_Lα = 4.9/rad, which gives W/S = 159 N/m², μ_g = 18 and K_g = 0.68.

| Gust U | V = 20 m/s | V = 25 m/s |
|---|---|---|
| 6.5 m/s | Δn = 1.67 | — |
| 10 m/s | Δn = 2.56 | Δn = 3.20 (n = 4.2) |

- Stall caps the load at n_stall = C_Lmax·q·S/W: 2.0 at 20 m/s and 3.1 at 25 m/s (C_Lmax 1.3).
- V_s = 14.1 m/s, so V_A = V_s·√2.5 ≈ 22 m/s. Above about 22 m/s, a 10 m/s vertical gust can exceed the 2.5 g limit load (ultimate 3.75 g). Cruise should stay ≤ 22 m/s in gusty air, or the structure should be sized to about 3.2 g limit.

---

## 9. Validation checks the sim should pass (unit tests)

1. **Attached slope:** C_L(α) is continuous and differentiable to within 1e-6 over −180…180°. Its slope at α = 0 equals the DATCOM C_Lα within 2 %.
2. **Stall:** C_Lmax,3D sits at α0 ± 2°. C_L at 90° is |C_L| < 0.05 and C_D(90°) = CD90(A) ± 2 %. C_D(180°) is in 0.025–0.05.
3. **Odd/even symmetry:** a symmetric airfoil gives C_L(−α) = −C_L(α) and C_D(−α) = C_D(α).
4. **Aerosonde reproduction** with B&M inputs: S = 0.55 m², b = 2.9 m, c = 0.19 m, m ≈ 13.5 kg, C_Lα ≈ 5.6/rad, C_mα ≈ −2.7/rad, C_mq ≈ −38 [M: B&M App. E; the mavsim public repo uses modified coefficients, S]. Trim α and elevator at 25 m/s should match the published trim within ~10 %.
5. **Hover:** v_i matches √(T/(2ρA)). The wake velocity at 2R matches 1.89·v_i. Download/thrust for the Osprey preset falls in 10–20 %.
6. **Dryden:** variance and autocorrelation as in §8.2. Spectra match the Φ formulas within ±1 dB up to ω = 5V/L.
7. **ISA:** ρ(0 m, 15 °C) = 1.2250 and ρ(1500 m, ISA) = 1.0581 [C].

---

## References (search-confirmed unless noted)
- Beard & McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton UP 2012; mavsim repo https://github.com/byu-magicc/mavsim_public; parameters cited in https://arxiv.org/pdf/2606.01397; BYU thesis https://scholarsarchive.byu.edu/cgi/viewcontent.cgi?article=9961&context=etd
- Lindenburg, "Stall coefficients", ECN-RX-01-004 (https://publicaties.ecn.nl/PdfFetch.aspx?nr=ECN-RX--01-004; copy https://www.kimerius.com/app/download/5784129860/Aerodynamic+airfoil+coefficients+at+large+angeles+of+attrak.pdf)
- Viterna & Corrigan 1981/NASA TM-82944; Tangler & Ostowari (https://docs.nlr.gov/docs/legosti/old/2732.pdf); MDPI Energies 7:7773; AeroElast issue https://github.com/efirvida/AeroElast/issues/5
- Flat plates: MDPI Energies 8:2438 (https://www.mdpi.com/1996-1073/8/4/2438); https://ficientdesign.com/drag-coefficient-flat-plate-normal/
- Oswald: Stengel MAE331 L5 https://stengel.mycpanel.princeton.edu/MAE331Lecture5.pdf; Böhnke et al. https://elib.dlr.de/74495/1/boehnke11_an_integreated_approach_for_determination.pdf
- UIUC LSAT https://m-selig.ae.illinois.edu/uiuc_lsat/Low-Speed-Airfoil-Data-V3.pdf; E387/SD7062 table https://iopscience.iop.org/article/10.1088/1742-6596/1452/1/012018/pdf; MH32 https://coxengines.ca/cox/www.mh-aerotools.de/airfoils/mh32exp.htm
- Control surfaces: Sadraey Ch. 12 http://aero.us.es/adesign/Slides/Extra/Stability/Design_Control_Surface/Chapter%2012.%20Desig%20of%20Control%20Surfaces%20(Aileron).pdf; Cornell MAE5070 https://courses.cit.cornell.edu/mae5070/AeroBackground.pdf
- Tails: https://webpage-a360a5.gitlab.io/pdf/10-TailSizing.pdf; https://blog.uavmodel.com/diy-uav-airframe-design-wing-loading-aspect-ratio-and-stability-calculations/; ICAS2018_0416; NACA TR-823 https://ntrs.nasa.gov/citations/19930091901; https://www.fmsg-alling.de/wp-content/uploads/2013/09/V-Leitwerke.pdf
- Drag: Westcott et al. AST 141 (2023) 108552 https://eprints.soton.ac.uk/481309/; Mathur & Atkins https://arxiv.org/abs/2301.12316; Wang & Chan https://www.researchgate.net/publication/332401319; IOP MSE 705 012007
- Download: Potsdam https://rotorcraft.arc.nasa.gov/Publications/files/Potsdam_AHSF02.pdf; NLR https://dspace-erf.nlr.nl/server/api/core/bitstreams/bce3ca1f-18f8-4a8c-ba7f-a3d9a724ee5f/content; Polimi https://re.public.polimi.it/retrieve/handle/11311/967980/396895/DROAG_OA_02-15.pdf; Young NASA/TM-2002-211392
- Tilt-wing: May & Milz (DLR) https://elib.dlr.de/218056/2/AIAA_Journal_GCD_Transition_Strategies__Reviews2_.pdf; https://doi.org/10.3390/aerospace11040283; https://link.springer.com/article/10.1007/s42401-026-00515-9
- Tailsitter: Lustosa et al. JGCD 2019 (10.2514/1.G003374); thesis https://depozit.isae.fr/theses/2017/2017_Ribeiro_Lustosa_Leandro_D.pdf; https://arxiv.org/html/2207.13218v1
- Turbulence: https://www.mathworks.com/help/aeroblks/drydenwindturbulencemodelcontinuous.html, …discrete.html, …discretewindgustmodel.html; https://en.wikipedia.org/wiki/Dryden_Wind_Turbulence_Model; https://github.com/radlab-sketch/drydenModelPython; NASA CR-1998-206937; KTH https://kth.diva-portal.org/smash/get/diva2:1438893/FULLTEXT01.pdf; DLR gust https://elib.dlr.de/202079/
