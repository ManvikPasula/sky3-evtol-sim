# 06 — Verification & validation, stability/handling criteria, benchmark data

> **Status: historical research note** (written 2026-12-21, before the simulator existed; not updated since). It lists what the simulator *should* be checked against. What was actually built and run is in [VALIDATION.md](../VALIDATION.md) (test suite, closed-loop mission matrix, failures and model limits) and [verification/](../verification/convergence.md) (convergence, control authority, cruise control, lifting line). Rough map of its §8 pipeline to today's repository: rigid-body and integrator checks → `tests/core.test.js`, `tests/math.test.js`, `tests/physics-model.test.js`; component checks → `tests/rotor.test.js`, `tests/motor.test.js`, `tests/battery.test.js`, `tests/aero.test.js`, `tests/allocator.test.js`; convergence → `tests/convergence.test.js` and [verification/convergence.md](../verification/convergence.md); closed loop → `scripts/validate.js`. There is no Aerosonde benchmark preset and no NASA check-case suite (see the correction in §8). The physics audit of 2026-12-22 ([PHYSICS_AUDIT.md](../PHYSICS_AUDIT.md)) later reviewed the model against similar criteria.

Scope: what the Sky 3-1 browser 6-DOF sim (NED world / FRD body, RK4, quaternion attitude) must reproduce before anyone trusts its transition or endurance numbers. Each item is tagged **[S]** (taken from a source I fetched or searched), **[C]** (I computed it for this report, scripts described in §9) or **[M]** (from memory of standard references, not re-checked here, so verify before quoting it outside the team).

Network note: ntrs.nasa.gov, nescacademy.nasa.gov, ardupilot.org and docs.deltaquad.com could not be reached from the build container. GitHub raw files (PX4, ArduPilot, BYU mavsim, NASA SimuPy-Flight) could be reached, and the parameter values below were read straight from those files.

---

## 1. Verification test cases with analytic answers

### 1.1 Unit tests the sim must pass (flat Earth, constant g = 9.80665 m/s²)

| # | Test | Setup | Analytic expectation | Pass tolerance (RK4, dt = 1–5 ms) |
|---|---|---|---|---|
| V1 | Free fall | m any, aero off, v0 = 0 | z(t) = ½gt², w(t) = gt. At t = 10 s: 490.33 m, 98.07 m/s | rel. err < 1e-9 (RK4 is exact for polynomials of degree ≤ 4) |
| V2 | Ballistic, no drag | v0 = 20 m/s at 45° | range = v0²/g = 40.79 m, apex = v0²/(4g) = 10.20 m, flight time = 2.884 s | < 1e-6 |
| V3 | Drag to terminal velocity **[C]** | m = 1 kg, S = 0.01 m², CD = 0.5, ρ = 1.225 | Vt = √(2mg/(ρSCD)) = 56.588 m/s; v = Vt·tanh(t/τ), z = Vt·τ·ln cosh(t/τ), τ = Vt/g = 5.7703 s. v(1) = 9.7096, v(2) = 18.8639, v(5) = 39.5883, v(10) = 53.1590 m/s; drop at 10 s = 349.589 m | < 1e-6 rel. |
| V4 | Torque-free energy and momentum | NASA brick (below), ω0 = (10, 20, 30) deg/s | T = ½ωᵀIω and the **inertial** H = R(q)·Iω stay constant | dT/T < 1e-8 over 30 s at dt = 0.1 s |
| V5 | RK4 order **[C]** | same brick, error vs. a DOP853 reference at t = 30 s | ‖Δω‖ = 5.64e-8, 3.52e-9, 2.20e-10, 1.38e-11 rad/s for dt = 0.1, 0.05, 0.025, 0.0125 s, i.e. ratio 16.0 each time the step halves (order 4) | slope 4.0 ± 0.2 on log-log |
| V6 | Intermediate axis (Dzhanibekov) **[C]** | I = diag(1, 2, 3) kg·m², ω0 = (1e-3, 2π, 1e-3) rad/s | ω_y changes sign periodically. Analytic period T = 4K(k)/λ = 10.790 s (k² = 0.99999995). Numerical zero crossings at 2.879, 13.669, 24.459 s, spacing 10.790 s | period error < 0.1 % |
| V7 | Stable major-axis spin **[C]** | same I, ω0 = (1e-3, 1e-3, 2π) | ω_x, ω_y stay bounded (max 1.414e-3 over 60 s) | no growth |
| V8 | Symmetric-top nutation **[C]** | I = (1, 1, 2), ω3 = 10 rad/s, small ω⊥ | in the body frame ω⊥ rotates at Ω = (I3 − I1)/I1·ω3 = 10.0 rad/s. In space the symmetry axis cones about H at ≈ H/I1 = 20 rad/s | < 0.1 % |
| V9 | Gyroscopic precession | rotor on a fixed stand with I_r·Ω = h, tilted at rate ω_t | reaction torque on the airframe = −ω_t × h. Example: h = 0.2 N·m·s, ω_t = 1 rad/s gives 0.2 N·m about the axis ⊥ to both | exact (algebraic) |
| V10 | Quaternion drift **[C]** | ω0 = (3, 2, 5) rad/s, 100 s, no renormalisation | after 100 s, \|q\|−1 = −1.25e-7 at dt = 0.01 s and −3.9e-11 at dt = 0.002 s. Renormalise every step anyway, and log \|q\|−1 as a health metric (alarm > 1e-6) | — |
| V11 | Energy with gravity, no aero | random v0, ω0, q0 | ½mV² + ½ωᵀIω + m·g·h is constant | < 1e-8 rel. |
| V12 | Frame invariance | repeat V4 with q0 = a random rotation | same body-rate history and same \|H\| | bitwise-close |
| V13 | Mirror symmetry | symmetric vehicle, mirrored lateral inputs | v, p, r, φ, ψ change sign; u, w, q, θ are unchanged | < 1e-10 |
| V14 | Trim and linearisation | Aerosonde (§2) | trim and eigenvalues match §2 | α ± 0.02°, δe ± 0.05°, δt ± 0.002, eigenvalues ± 1 % |

**NASA brick properties [S]** (SimuPy-Flight nesc_case02.py): m = 0.155404754 slug = 2.2680 kg, Ixx = 0.001894220, Iyy = 0.006211019, Izz = 0.007194665 slug·ft², which is **(2.56822e-3, 8.42101e-3, 9.75466e-3) kg·m²**, with no products of inertia. ω0 = (10, 20, 30) deg/s, run for 30 s.
**Reference values [C]**: T = 1.889301e-3 J and |H| = 5.910019e-3 kg·m²/s. The motion circulates about the z (maximum) axis with an ω period of 17.3845 s. ω(30 s) = (12.6184, −17.3975, 31.1196) deg/s and q(30 s) = (−0.881147, 0.470183, 0.011728, 0.048688) (scalar first, body→NED, starting from identity). The inertial H stays at (4.4824e-4, 2.93949e-3, 5.10753e-3).

### 1.2 NASA/TM-2015-218675 check cases (NESC, Jackson et al., 2015)

The case list and setups below are from the NASA SimuPy-Flight implementations [S]. Units are imperial in the originals.

| Case | Title | Verifies | Use for Sky3 (flat-Earth NED) |
|---|---|---|---|
| 1 | Dropped sphere, no drag (from 30,000 ft) | gravitation, translational EOM | **Yes** (as V1) |
| 2 | Tumbling brick, no damping or drag, ω0 = (10, 20, 30) °/s, 30 s | rotational EOM | **Yes** (V4, V5) |
| 3 | Tumbling brick with dynamic damping: Cp = Cq = Cr = −1, S = 0.22222 ft², b = 1/3 ft, c = 2/3 ft | inertial coupling plus the damping model | **Yes**, with constant ρ: ω decays monotonically and T falls |
| 4 | Sphere, CD = 0.1, S = 0.19635 ft² (Ø 0.5 ft), m = 1 slug, non-rotating spherical Earth, 1976 atmosphere | gravitation and integration | Yes, with constant ρ (V3). Terminal velocity for this sphere: 357.9 m/s at sea level, 585 m/s at 9144 m **[C]** |
| 5 | Same, rotating spherical Earth | Earth rotation | No (Coriolis 2ΩV ≈ 3.6e-3 m/s² at 25 m/s, i.e. 0.04 % g) |
| 6 | Same, WGS-84 ellipsoid | geodesy | No |
| 7 | Sphere in a steady wind of 20 ft/s from the west | wind handling | **Yes**: horizontal ground speed → wind speed, air-relative horizontal velocity → 0 |
| 8 | Sphere in a wind that varies linearly with altitude | 2-D wind shear | **Yes** (check the shear-gradient sign convention) |
| 9 | Sphere launched eastward along the equator, √2000 ft/s at 45° | translational EOM | Partly: flat-Earth ballistic |
| 10 | Same, launched northward along the prime meridian | Coriolis | No |
| 11 | Subsonic F-16, trimmed flight at 10,000 ft and 335.15 KTAS | trim, air data | Analogue: Aerosonde trim (V14) |
| 13.1–13.4 | F-16 with autopilot: +100 ft altitude step, −5 KEAS speed step, 15° heading step, 2000 ft lateral offset | table look-up, closed loop | Analogue: the same step tests on our autopilot (§5) |
| 15, 16 | F-16 circling the North Pole / the equator-dateline crossing | geodetic singularities | No |

Cases 12 and 14 and the exo-atmospheric and rocket cases are in Vol. II. They are not implemented in SimuPy-Flight and do not apply here. The report found that the seven NASA tools agreed closely once their models matched exactly; the spread mostly came from atmosphere and gravity model details. For our engine, aim for bitwise-deterministic replays plus the tolerances in §1.1.

---

## 2. Benchmark fixed-wing model: Aerosonde (Beard & McLain)

### 2.1 Parameters

"Modern" = byu-magicc/mavsim_public `mavsim_python/parameters/aerosonde_parameters.py`, read verbatim **[S]**. "Book 2012" = *Small Unmanned Aircraft*, Appendix E **[M]**. The repo README says to prefer the modified set.

| Param | Modern [S] | Book 2012 [M] | | Param | Modern [S] | Book 2012 [M] |
|---|---|---|---|---|---|---|
| m (kg) | 11.0 | 13.5 | | C_Yβ | −0.98 | −0.98 |
| Jx, Jy, Jz (kg·m²) | 0.8244, 1.135, 1.759 | same | | C_lβ | −0.13 | −0.12 |
| Jxz (kg·m²) | 0.1204 | same | | C_nβ | 0.073 | 0.25 |
| S, b, c (m², m, m) | 0.55, 2.8956, 0.18994 | same | | C_lp, C_np | −0.51, 0.069 | −0.26, 0.022 |
| S_prop (m²), ρ (kg/m³), e | 0.2027, 1.2682, 0.9 | same | | C_lr, C_nr | 0.25, −0.095 | 0.14, −0.35 |
| C_L0, C_Lα, C_Lq | 0.23, 5.61, 7.95 | 0.28, 3.45, 0 | | C_Yδa, C_lδa, C_nδa | 0.075, 0.17, −0.011 | 0, 0.08, 0.06 |
| C_D0, C_Dα, C_Dq | 0.0424, 0.132, 0 | 0.03, 0.30, 0 | | C_Yδr, C_lδr, C_nδr | 0.19, 0.0024, −0.069 | −0.17, 0.105, −0.032 |
| C_Dp | 0.043 | 0.0437 | | Propulsion | McLain model (below) | F = ½ρS_prop·C_prop[(k_m δt)² − Va²], k_m = 80, C_prop = 1 |
| C_m0, C_mα, C_mq | 0.0135, −2.74, −38.21 | −0.02338, −0.38, −3.6 | | C_Lδe, C_Dδe, C_mδe | 0.13, 0.0135, −0.99 | −0.36, 0, −0.5 |
| M, α0, ε | 50, 0.47, 0.16 | 50, 0.4712, 0.1592 | | | | |

**Modern propulsion [S]**: D = 20 in (0.508 m); KV = 145 rpm/V, so K_V = K_Q = 60/(2π·145) = 0.06586 V·s/rad; R = 0.042 Ω; i0 = 1.5 A; 12S, V_max = 44.4 V; V_in = V_max·δt. Polynomial fits in J: C_T = −0.1079J² − 0.06044J + 0.09357 and C_Q = −0.01664J² + 0.004970J + 0.005230.
Ω is the positive root of aΩ² + bΩ + c = 0, where a = ρD⁵C_Q0/(2π)², b = ρD⁴C_Q1·Va/(2π) + K_QK_V/R, and c = ρD³C_Q2·Va² − K_Q·V_in/R + K_Q·i0. Then J = 2πVa/(ΩD), T = ρ(Ω/2π)²D⁴C_T, and Q = ρ(Ω/2π)²D⁵C_Q. The prop torque enters the roll moment as −Q.

**Aerodynamic model** (B&M eqs. 4.9–4.11):
- C_L(α) = (1−σ)(C_L0 + C_Lα·α) + σ·2·sgn(α)·sin²α·cosα
- σ(α) = [1 + e^(−M(α−α0)) + e^(M(α+α0))] / [(1 + e^(−M(α−α0)))(1 + e^(M(α+α0)))]
- C_D(α) = C_Dp + (C_L0 + C_Lα·α)²/(π·e·AR), with AR = b²/S = 15.245
- Body axes: C_X = −C_D·cosα + C_L·sinα and C_Z = −C_D·sinα − C_L·cosα, with the same rotation applied to the q and δe derivatives
- Rate terms are non-dimensionalised as c·q/(2Va) and b·p/(2Va)

### 2.2 Reference trim and modes **[C]**

These come from my own implementation of the model above (Euler-angle 12-state EOM, fsolve to 1e-15 residual, central-difference Jacobian). Trim condition: straight and level, β = 0, φ free so it can absorb the prop torque.

| Quantity | Modern, Va = 25 m/s | Book 2012, Va = 25 m/s | Book 2012, Va = 35 m/s |
|---|---|---|---|
| α = θ | **2.848°** (0.04971 rad) | 4.717° | 0.200° |
| δe | **−0.1239 rad (−7.10°)** | −0.1093 rad | −0.0494 rad |
| δt | **0.7735** | 0.3335 | 0.4638 |
| δa, δr, φ | 0.00592 rad, −0.00094 rad, −0.031° | 0, 0, 0 | 0, 0, 0 |
| C_L, C_D, L/D | 0.5088, 0.0490, 10.4 | 0.564, 0.0511, 11.0 | 0.292, 0.0457, 6.4 |
| T, Q, Ω, I_motor | 10.33 N, 0.634 N·m, 514 rad/s, 11.1 A | 11.17 N | 19.5 N |
| P_elec, P_shaft, η_prop | 382 W, 326 W, 0.79 | — | — |
| Short period | **−4.895 ± 9.870j (ωn 11.02 rad/s, ζ 0.444)** | −1.40 ± 3.62j (ωn 3.88, ζ 0.36) | ωn 5.42, ζ 0.36 |
| Phugoid | **−0.143 ± 0.478j (ωn 0.499, ζ 0.286, T = 13.1 s)** | ωn 0.517, ζ 0.48 | ωn 0.38, ζ 0.96 |
| Roll subsidence | **λ = −22.44 (τ = 0.045 s)** | τ = 0.088 s | τ = 0.061 s |
| Dutch roll | **−1.140 ± 4.655j (ωn 4.79, ζ 0.238)** | ωn 9.78, ζ 0.40 | ωn 13.4, ζ 0.39 |
| Spiral | **+0.0892 (unstable, T2 = 7.8 s)** | −0.0107 (τ = 93 s) | −0.0286 |

Notes:
1. At Va = 35 m/s the modern set needs δt = 1.08, which is not achievable, so use 25 m/s as the reference point (the file's u0 is also 25 m/s).
2. The modern spiral mode is unstable, consistent with C_lβ·C_nr − C_nβ·C_lr = −0.0059 < 0.
3. The modern C_mα/C_Lα gives a static margin of 49 % MAC, which is very stiff, so do not take it as typical.
4. Switching to the linear drag form C_D = C_D0 + C_Dα·α changes C_D at trim by only 0.1 % (0.04896 vs 0.04901).

A_lon at 25 m/s, modern set, state [u, w, q, θ, p_d]:
```
[-0.2822  0.4946 -1.2123 -9.7979 0; -0.5611 -4.4978 24.3714 -0.4874 0;
  0.1986 -3.9930 -5.2947  0      0;  0       0       1       0      0;
 -0.0497  0.9988  0     -25       0]
```
A_lat, state [v, p, r, φ, ψ]:
```
[-0.7768 1.2420 -24.9691 9.7979 0; -3.8667 -22.6289 10.9050 0 0;
  0.7831 -0.1151 -1.2277 0 0; 0 1 0.0497 0 0; 0 0 1.0012 0 0]
```

**How to use this:** set the engine to a single rigid body with the coefficient table above (no rotor BEMT; use this propeller model), trim it, and compare. This isolates errors in the rigid-body, axis-transform, and aero-sign code from the VTOL-specific models.

**Zagi flying wing** (Book 2012 [M]; the repo warns the book's Zagi coefficients "have issues", so use them for qualitative checks only): m = 1.56 kg; Jx, Jy, Jz, Jxz = 0.1147, 0.0576, 0.1712, 0.0015 kg·m²; S = 0.2589 m², b = 1.4224 m, c = 0.3302 m; S_prop = 0.0314 m², k_motor = 20. Aero: C_L0 0.09167, C_Lα 3.5016, C_Lq 2.8932, C_Lδe 0.2724; C_D0 0.01631, C_Dα 0.2108, C_Dδe 0.3045, C_Dp 0.0254; C_m0 −0.02338, C_mα −0.5675, C_mq −1.399, C_mδe −0.3254; C_Yβ −0.07359; C_lβ −0.02854, C_lp −0.3209, C_lr 0.03066, C_lδa 0.1682; C_nβ −0.0004, C_np −0.01297, C_nr −0.00434, C_nδa −0.00328. This is a useful tailsitter-preset sanity reference: it is nearly neutral directionally (C_nβ ≈ 0).

---

## 3. Dynamic-mode targets for small (2–15 kg) fixed-wing UAVs

**Approximate formulas** (use them to sanity-check the eigenvalues the sim extracts):
- Short period: ωsp² ≈ Z_α·M_q − M_α and 2ζωsp ≈ −(Z_α + M_q), where M_α = q̄Sc·C_mα/Iyy, M_q = q̄Sc·C_mq·c/(2V·Iyy), and Z_α = −q̄S·C_Lα/(mV).
- Phugoid (Lanchester): ωph ≈ √2·g/V, T ≈ 0.453·V s, ζph ≈ 1/(√2·L/D).
- Roll subsidence: τR = −1/L_p, with L_p = q̄Sb²·C_lp/(2V·Ixx).
- Spiral is stable if C_lβ·C_nr − C_nβ·C_lr > 0.

**Typical small-UAV values** (Aerosonde rows above are [C]; ranges [M] are consistent with Foster & Bowman, AIAA 2005-1023, who found that small UAVs have uniformly higher modal frequencies and fall outside the manned military limits in their standard configurations [S]):

| Mode | Typical 2–15 kg UAV | Representative Sky3 estimate [C] (10 kg, S = 0.72 m², b = 2.4 m, 18 m/s, SM 10 %, V_H = 0.5) |
|---|---|---|
| Short period | ωn 5–15 rad/s, ζ 0.4–0.8 | ωn ≈ 6.8 rad/s, ζ ≈ 0.72 (C_mα = −0.49, C_mq = −14.7) |
| Phugoid | ωn 0.4–0.9 rad/s, ζ 0.03–0.3 | ωn 0.77 rad/s, T = 8.2 s, ζ ≈ 0.063 |
| Dutch roll | ωn 2–10 rad/s, ζ 0.1–0.4 | — (depends on V_V) |
| Roll subsidence | τ 0.04–0.25 s | τ ≈ 0.12 s (C_lp = −0.45, Ixx = 1.2 kg·m²) |
| Spiral | τ ±10 s to ±100 s, mildly unstable is common | design for T2 > 6–10 s |

**MIL-F-8785C Level 1 limits** [M; Dutch roll and short-period numbers confirmed by search snippets [S]]. Categories: A = precision or gust-sensitive phases, B = cruise, C = terminal phases. A small UAV counts as Class I.

| Item | Cat A | Cat B | Cat C |
|---|---|---|---|
| Short-period ζ | 0.35–1.30 | 0.30–2.0 | 0.35–1.30 |
| CAP = ωsp²/(n/α) (1/(g·s²)) | 0.28–3.6 | 0.085–3.6 | 0.16–3.6 |
| Phugoid ζ | ≥ 0.04 (all categories; Level 2 ≥ 0; Level 3 T2 ≥ 55 s) | | |
| Dutch roll ζ / ζωn / ωn (Class I) | 0.19 / 0.35 / 1.0 | 0.08 / 0.15 / 0.4 | 0.08 / 0.15 / 1.0 |
| Roll τR max (Class I) | 1.0 s | 1.4 s | 1.0 s |
| Spiral min. T2 | 12 s | 20 s | 12 s |

**UAV adaptation (recommended):** keep the damping ratios as they are. Froude-scale times and frequencies with N = b_ref/b_UAV, where b_ref ≈ 10 m for Class I: frequency floors scale by ×√N and time limits by ÷√N. For b = 2.4 m, √N ≈ 2, so the targets become: Dutch roll ωn ≥ 2 rad/s, τR ≤ 0.5 s, spiral T2 ≥ 6 s (Cat A), and short-period ωn roughly 3–15 rad/s with ζ 0.35–1.3. NASA/CR-2020-220564 ("Defining Handling Qualities of Unmanned Aerial Systems") also argues the manned criteria do not transfer directly. Treat the criteria as **bare-airframe robustness flags** in the UI (green, amber, red), not as pass/fail, because PX4 closes the loops.

---

## 4. Static stability and sizing criteria

**Neutral point (wing + tail)**:
- h_n = h_ac,w + η_t·V_H·(a_t/a_w)·(1 − dε/dα) + Δh_n,fus, with V_H = S_t·l_t/(S·c̄)
- Downwash: dε/dα ≈ 2a_w/(πAR) (a_w in 1/rad). The Helmbold lift slope is a = 2πAR/(2 + √(AR² + 4)).
- η_t = 0.9 (0.8–1.0). In hover or transition, the rotor slipstream raises η_t above 1 for a tail inside it.
- Fuselage term (Gilruth/Raymer): ΔC_mα,fus = K_f·W_f²·L_f/(S·c̄) per degree, with K_f ≈ 0.005–0.02 depending on where the wing root sits along the fuselage [M]. It usually moves h_n forward by 0.03–0.10 c̄.
- Example [C]: AR 8 (a_w = 4.906/rad), tail AR 4.5 (a_t = 4.083/rad), dε/dα = 0.390, V_H = 0.5 gives **h_n = 0.478 c̄** before the fuselage term.

**Static margin:** SM = h_n − h_cg; C_mα = −C_Lα·SM.

| Target | Value |
|---|---|
| Conventional-tail small UAV | SM 5–15 % MAC (10 % is a good default; Aerosonde book set: 11 %) |
| Flying wing / tailsitter | 3–10 %, with reflex for C_m0 > 0 |
| Tail volume V_H [M, Raymer Table 6.4] | sailplane 0.50, homebuilt 0.50, GA single 0.70, GA twin 0.80 → UAV **0.4–0.6** |
| Tail volume V_V [M, Raymer Table 6.4] | sailplane 0.02, homebuilt/GA 0.04 → UAV **0.03–0.05** |
| C_nβ | ≥ 0.05/rad minimum, 0.06–0.15/rad typical (Aerosonde: 0.073 modern / 0.25 book) |
| C_lβ | −0.05 to −0.15/rad. Dihedral contribution ≈ −(C_Lα·Γ/6)(1 + 2λ)/(1 + λ); Γ = 3° on a rectangular wing gives ≈ −0.064/rad |
| Dihedral [M, Raymer Table 4.2] | unswept low wing 5–7°, mid wing 2–4°, high wing 0–2° |
| Spiral / Dutch-roll balance | C_lβ·C_nr − C_nβ·C_lr > 0 (spiral); a very large \|C_lβ\| lowers Dutch-roll ζ |

**CG across modes** (SKY3-007):
1. **Hover:** the CG must lie at the thrust centroid. For the 2+2 layout with front rotors at x_f and rear rotors at x_r, the split is T_f/T_r = (x_cg − x_r)/(x_f − x_cg). Check that the most loaded motor's hover throttle still leaves at least 30 % control headroom at the CG limits; this is how T/W ≥ 1.8 (SKY3-009) becomes per-motor.
2. **Transition:** tilting the nacelles moves the nacelle mass by Δx and shifts the CG by m_nac·Δx/m. Also, rotor normal force N ∝ sinα_disk acting ahead of the CG is destabilising in pitch.
3. **Cruise:** CG = h_n − SM·c̄.
4. **Payload:** the 0–1.5 kg payload (SKY3-017) must sit at the CG so that SM varies by less than about 5 % MAC.

Design rule: place the rotors so that the hover centroid coincides with the cruise CG.

---

## 5. Hover-mode dynamics and closed-loop verification

> Correction (current code): the closed-loop runs no longer assume a perfect state estimate. The `realistic` sensor profile includes navigation errors (0.7 m horizontal position, 1 σ), so the true hold error (`summary.gustHold.maxM`) is not "control-only". The controller's hold error on its own estimate is `summary.gustHold.ctrlMaxM` (the figure the trade study scores); `--sensors ideal` gives a run with perfect sensing.

**Open-loop hover derivatives** (per rotor; sum over rotors and divide by m or I):
- **Heave damping** (BEMT plus momentum theory, uniform inflow, fixed pitch, constant Ω; derived here, matches Padfield's form): ∂T/∂w = −ρAΩR·2aσλ_i/(16λ_i + aσ). The pure-momentum limit is −T/v_h.
- Example [C], 10 kg aircraft on 4×16-inch rotors: T = 24.5 N, Ω = 538 rad/s, σ = 0.094, a = 5.7, λ_i = 0.081. This gives ∂T/∂w = −0.82 N/(m/s) per rotor, so Z_w = −0.33 s⁻¹ (τ_heave ≈ 3 s). The momentum bound is −1.1 s⁻¹. Expect τ_heave of 1–3 s; open-loop heave is effectively an integrator.
- **Surge:** X_u ≈ −0.05 to −0.3 s⁻¹ from rotor H-force / induced drag (a linear "rotor-drag" term k_d·Ω·v). Airframe drag is quadratic and contributes ≈ 0 when linearised about zero speed.
- **Pitch-surge coupling:** M_u > 0 from blade flapping and the wing/tail. Characteristic equation: s³ − (X_u + M_q)s² + X_u·M_q·s + g·M_u = 0, which gives a slow **unstable oscillatory pair** plus one stable real root. Verify that the sim shows this with controllers off.
- **Yaw:** N_r ≈ 0, and the yaw authority from differential rotor torque is small (k_Q/k_T ≈ D·C_P/(2π·C_T) ≈ 0.03 m for a 16-inch prop). Example [C]: ±40 % ΔT on 4 rotors gives N ≈ 1.1 N·m. That is less than the fin weathervane moment in a 10 m/s crosswind (q̄·S_v·C_D90·l_v ≈ 61 × 0.06 × 1.2 × 0.8 ≈ 3.5 N·m). Differential front-rotor tilt does much better: N = 2·T_f·sin δ·y_f ≈ 4.3 N·m at δ = 10°. **Verification check:** yaw authority must exceed the weathervane moment, otherwise PX4-style weathervane (nose into wind) must be on.

**Loop-bandwidth targets** (model-based gains, ≥ 3–5× separation between loops) [M]:

| Loop | Crossover / ωn | Metric targets |
|---|---|---|
| Rate (p, q) | 15–30 rad/s; limited by motor τ ≈ 50–100 ms for 15–18-inch props | GM ≥ 6 dB, PM ≥ 45° (MIL-F-9490D convention) |
| Attitude | 4–8 rad/s | 10° step: rise (10–90 %) 0.15–0.35 s, overshoot ≤ 10 %, 2 % settling < 1 s |
| Velocity | 1.5–3 rad/s | 2 m/s step: overshoot ≤ 15 %, no saturation |
| Position | 0.5–1 rad/s | 5 m step: settle < 6 s |
| Altitude | 0.8–1.5 rad/s | 2 m step: overshoot ≤ 10 % |

Note that PX4's Gazebo models use motor time constants of 0.0125 s (up) and 0.025 s (down) [S], which is far too fast for the Sky3 rotor size. Use 0.05–0.10 s.

**PX4 defaults for cross-reference [S]** (PX4-Autopilot main YAML):
- MC_ROLL_P = MC_PITCH_P = 4.0, MC_YAW_P = 2.8
- MC_ROLLRATE_P / I / D = 0.15 / 0.2 / 0.003 (same for pitch); MC_YAWRATE_P / I = 0.2 / 0.1
- MC_ROLLRATE_MAX = 220 °/s, MPC_THR_HOVER = 0.5
- FW_R_TC = FW_P_TC = 0.4 s; FW_RR_P = 0.05, FW_PR_P = 0.08, FW_*R_I = 0.1, FW_RR_FF = FW_PR_FF = 0.5
- From memory [M]: MPC_XY_P = 0.95, MPC_XY_VEL_P_ACC = 1.8, I = 0.4, D = 0.2; MPC_Z_P = 1.0, MPC_Z_VEL_P_ACC = 4.0, I = 2.0; MPC_TILTMAX_AIR = 45°

**Disturbance-rejection tests** (requirements SKY3-001/008/009):
- **Dryden** (MIL-F-8785C low altitude, h in ft): σ_w = 0.1·W20, σ_u = σ_v = σ_w/(0.177 + 0.000823h)^0.4, L_w = h, L_u = L_v = h/(0.177 + 0.000823h)^1.2. At h = 30 m [C]:
  - W20 = 6.5 m/s: σ_w = 0.65 m/s, σ_u,v = 1.12 m/s
  - W20 = 10 m/s: σ_w = 1.00 m/s, σ_u,v = 1.72 m/s
  - Scale lengths: L_w = 30 m, L_u,v = 152 m
- **Discrete gust:** "1 − cos" profile, v = (V_m/2)(1 − cos(πt/t_r)), with V_m = 6.5 and 10 m/s and t_r = 1–3 s.
- **Engineering targets with a perfect state estimate [M]:**
  - Hover in 6.5 m/s mean wind plus light Dryden turbulence: horizontal RMS < 0.3–0.5 m, vertical RMS < 0.2 m
  - 10 m/s 1−cos gust: peak horizontal excursion < 1.5–2 m, \|φ\|, \|θ\| < 25°, no motor saturated for more than 0.5 s, and heading held or weathervaned
  - Real PX4 with standalone GNSS (CEP ≈ 1–2.5 m) will drift more, which is why the UI should label sim errors as "control-only"
  - Cruise in a 6.5 m/s gust: altitude excursion < 5 m, airspeed error < 3 m/s, bank < 30°
- **Hover gust physics to include:** a 10 m/s horizontal gust on the wing in hover adds lift ≈ q̄·S·C_L0 ≈ 61 × 0.72 × 0.3 ≈ 13 N (13 % of W), plus a pitching moment. A vertical gust on a horizontal wing acts at α = ±90°: ΔF ≈ q̄_w·S·C_D90 with C_D90 ≈ 1.2 for AR 8.
- **Required steady tilt** to hold position in wind: tan φ = q̄·A_side·C_D/W. For example, 0.25 m² × 1.0 at 10 m/s gives 15 N, about a 9° tilt for 10 kg.

---

## 6. Open-source VTOL models to cross-check against

**PX4 Gazebo-Classic SDFs [S]**. Motor model: thrust = motorConstant·ω² (N), torque = momentConstant·thrust. LiftDrag plugin: C_L = cla·(α + a0) before stall, C_D = cda·|α|, with **no profile-drag term**. That makes the plugin useless for endurance numbers; it is fine only for qualitative transition behaviour.

| Model | m (kg) | Ixx, Iyy, Izz (kg·m²) | Lift rotors | Pusher / other | Wing LiftDrag |
|---|---|---|---|---|---|
| standard_vtol | 5 | 0.4777, 0.3417, 0.8110 | 4 at (±0.35, ±0.35) m, k = 2e-5, k_m = 0.06, ω_max = 1500 rad/s (45 N each, T/W 3.7), τ_up / τ_down = 0.0125 / 0.025 s | k = 8.54858e-6, ω_max = 3500, k_m = 0.01 | 2 × 0.50 m²; a0 0.05984, cla 4.7528, cda 0.6417, α_stall 0.3391, cla_stall −3.85, cda_stall −0.9234; elevator 0.01 m², a0 −0.2; rudder 0.02 m² |
| tiltrotor | 5 | 0.1976, 0.1459, 0.1477 | 4 at ±0.35 m, same constants; front 2 tilt ±1.5 rad | — | same as standard_vtol |
| tailsitter (duo) | 1.6 | 0.1133, 0.0302, 0.0835 | 2, k = 8.54858e-6, k_m = 0.06, ω_max = 1200 | — | 2 × 0.15 m², α_stall 0.639; rudder 0.05 m² |
| quadtailsitter | 1.6 | same | 4, k = 1.54858e-5, ω_max = 1200 | — | — |
| plane | 1.5 | 0.1976, 0.1459, 0.1477 | — | k = 8.54858e-6, ω_max = 3500 | 4 × 0.6 m² panels (sic) |

**PX4 VTOL transition defaults [S]** (vtol_att_control_params.yaml, tiltrotor_params.yaml):

| Parameter | Default |
|---|---|
| VT_ARSP_TRANS | 10 m/s |
| VT_ARSP_BLEND | 8 m/s |
| VT_F_TRANS_DUR | 5 s |
| VT_TRANS_MIN_TM | 2 s |
| VT_TRANS_TIMEOUT | 15 s |
| VT_F_TR_OL_TM | 6 s |
| VT_B_TRANS_DUR | 10 s (maximum) |
| VT_B_DEC_MSS | 2 m/s² |
| VT_B_DEC_I | 0.1 |
| VT_F_TRANS_THR | 1.0 |
| VT_QC_T_ALT_LOSS | 20 m |
| Tilt positions (MC / transition / FW) | VT_TILT_MC = 0, VT_TILT_TRANS = 0.4, VT_TILT_FW = 1.0 |
| VT_TRANS_P2_DUR | 0.5 s |
| VT_BT_TILT_DUR | 1.0 s |

**ArduPilot [S]** (quadplane.cpp, tiltrotor.cpp, tailsitter.cpp, SIM_Plane.h):
- Transition: Q_TRANSITION_MS = 5000 (counted after airspeed min), Q_BACKTRANS_MS = 3000, Q_TRANS_DECEL = 2.0 m/s², Q_TRAN_PIT_MAX = 3°, Q_ASSIST_ANGLE = 30°
- Tiltrotor: Q_TILT_RATE_UP = 40 °/s, Q_TILT_RATE_DN = 0 (0 means use RATE_UP), Q_TILT_MAX = 45° (maximum tilt while in VTOL)
- Tailsitter: Q_TAILSIT_ANGLE = 45°
- SITL plane: m = 2.0 kg, S = 0.45 m², b = 1.88 m, c = 0.24 m, C_L0 = 0.56, C_Lα = 6.9, C_Dp = 0.1, C_mα = −0.7, C_mq = −20, hover_throttle = 0.7
- JSBSim (Rascal110) and flightmare are alternatives, but flightmare is multirotor-only.

**Published transition data:**
- Small quadplane (PX4) [S, Islam et al., SSRN/IEEE JMASS 2026; dataset github.com/AdamDony/quadplane-px4-flight-data]: front transition complete at V_T = 11.9 m/s, back transition 1.86 s, hover/cruise electrical power ratio **3.36×**
- Tilt-tri-rotor [S, MDPI Electronics 15(24):5814]: airspeed 7 → 27 m/s with ≈ 3 m altitude variation during nacelle rotation
- Tilt-wing [S, Aerosp. Sci. Tech. 2025]: < 3.6 m maximum one-sided altitude deviation over forward plus back transitions
- PW-Chimera 25 kg quadplane [S, ICAS 2022-0576]: transition is the energy-dominant phase, and an optimised profile used about 70 % less energy than a zero-pitch reference
- PX4 docs [S]: quadplanes transition within 50–100 m
- ArduPilot users [S, anecdotal]: 10–15 m dips on a poorly tuned quadplane

**Sim acceptance bands for transition [M/S]:**

| Metric | Front transition | Back transition |
|---|---|---|
| Duration | 3–8 s | 2–10 s |
| Altitude change | < ±3–5 m | < ±3–5 m |
| Peak electrical power | ≈ 1.0–1.3 × hover power | — |
| Energy | ≈ 1–3 Wh for a 10 kg aircraft | — |

---

## 7. Battery and endurance validation

**Formulas:**
- Cruise endurance: t = E_usable·η_tot·(L/D)/(W·V), where η_tot = η_prop·η_motor·η_ESC ≈ 0.75 × 0.85 × 0.95 ≈ 0.55–0.65 at cruise.
- Specific-energy (Breguet) form: t = e_b·(m_b/m)·η_tot·(L/D)/(g·V) and R = e_b·(m_b/m)·η_tot·(L/D)/g.
- Best-endurance speed: V_mp = √(2W/(ρS))·(K/(3C_D0))^¼, where (L/D) = 0.866·(L/D)_max. Best-range speed: V_md = 3^¼·V_mp. If V_mp < 1.2·V_stall, loiter at 1.2–1.3·V_stall instead.
- Hover: P = W^1.5/(FM·√(2ρA)·η_me), with FM ≈ 0.6–0.75 and η_me ≈ 0.8.
- Total energy: E = P_hover·t_VTOL + P_trans·t_trans + P_cruise·t_cruise, plus a reserve of at least 20 %.
- Usable energy is about 85 % of nominal at 20 °C. At −10 °C, Li-ion loses roughly 10–20 % of capacity and internal resistance roughly doubles [M]. Peukert-style correction (Traub, J. Aircraft 48(2), 2011): t = R_t·(C/(I·R_t))^n, with n ≈ 1.0–1.05 for Li-ion/LiPo.
- Motor peak efficiency: η_max = (1 − √(i0·R/V))². Aerosonde: (1 − √(1.5 × 0.042/44.4))² = 0.926 [C].
- Air density [C]: −10 °C → 1.341 kg/m³; 15 °C → 1.225; 40 °C → 1.127. Hover power scales as ρ^−½, so it is +4 % at 40 °C.

**Representative Sky3 [C]** (10 kg, S = 0.72 m², AR 8, e = 0.8, C_D0 = 0.040 including booms and stopped rotors; illustrative only):
- V_stall = 13.1 m/s (C_Lmax 1.3), (L/D)_max = 11.2 at 15.8 m/s
- Battery power at η = 0.55: 255 W at 16 m/s, 297 W at 18 m/s
- Hover electrical power (FM 0.65, η_me 0.8): 4×15-inch 1.77 kW; 4×18-inch 1.47 kW; 2×26-inch (Osprey-style) 1.44 kW
- With 444 Wh (6S 20 Ah), 85 % usable and 2 min of hover: 71 min at 16 m/s, 61 min at 18 m/s. That gives margin over the 45 min of SKY3-001 before reserve and cold derating.

**Commercial reference points** [S for specs; derived figures C]. W·V/P is the "effective L/D × η" including VTOL phases and reserve; the sim's mission-average value for a comparable aircraft should land in the 4–8.5 band.

| Aircraft | MTOW | Battery | Endurance @ V | Wh/kg (MTOW) | Avg P (90 % usable) | W·V/P |
|---|---|---|---|---|---|---|
| Trinity F90+ (tri tilt-rotor) | 5.0 kg, span 2.394 m | 6S4P Li-ion 21.6 V × 12 Ah ≈ 259 Wh (the manual snippet also says "65 Wh" — check) | 90 min @ 17 m/s | 52 | 155 W (31 W/kg) | 5.4 |
| WingtraOne Gen II (tailsitter) | 4.5 kg, span 1.25 m | 2 packs, ≈ 99 Wh each [M] | 59 min @ 16 m/s | 44 | 181 W (40 W/kg) | 3.9 |
| DeltaQuad Evo (quadplane, dual battery) | 10 kg, span 2.69 m | 2 × 6S 22 Ah semi-solid ≈ 977 Wh | ~4.5 h (270 min) @ 16.5 m/s, single payload | 98 | 195 W (19.5 W/kg) | 8.3 |

---

## 8. Recommended V&V pipeline for the repo

> Correction (current code): there is no `tests/verification/` directory and no Aerosonde preset or NASA check case. The implemented tests and closed-loop matrix are described in `docs/VALIDATION.md`.

1. `tests/verification/*.test.js`: V1–V14 with the tolerances above. Run headless on Node so the browser and the tests share one code path.
2. **Aerosonde benchmark mode:** a hidden preset that swaps in the §2 model and asserts the trim and eigenvalues (±1 %).
3. **Component checks:**
   - BEMT hover: v_h = √(T/(2ρA)) and FM 0.6–0.75
   - Glauert: λ_i → T/(2ρA·V) at high advance ratio μ
   - Strip-theory wing: small-α slope = Helmbold ±5 %; C_N(90°) ≈ 1.1–1.3; post-stall C_L ≈ C_D90·sinα·cosα, C_D ≈ C_D90·sin²α
   - Motor: no-load ω = K_v(V − i0·R)
   - Battery: Coulomb count closes to < 0.1 %
   - Allocator: B·u = v when unsaturated, to 1e-9
4. **Convergence:** halving dt changes the transition trajectory by < 1 cm and < 0.1°.
5. **Closed loop:** step and gust metrics from §5, recorded per preset in a CI table.
6. **Endurance:** W·V/P lands in the 4–8.5 band, and the hover/cruise power ratio lands in 3–7 (3.36 measured on a small quadplane).

## 9. Reproducibility of [C] values

The [C] values come from three Python scripts (NumPy and SciPy) in the session scratchpad, which is temporary:
- `aerosonde_trim.py`: Aerosonde trim and linearisation
- `rigid_checks.py`: brick, Dzhanibekov, RK4 order, quaternion drift, drag
- `sky3_sanity.py`: Sky3 sizing, Dryden, product metrics

Port them to JS tests rather than relying on these files.

## Sources
- Jackson, E.B. et al., *Check-Cases for Verification of 6-DOF Flight Vehicle Simulations*, NASA/TM-2015-218675 Vol. I/II — https://ntrs.nasa.gov/api/citations/20150001263/downloads/20150001263.pdf and .../20150001264/...; data: https://nescacademy.nasa.gov/flightsim/2015
- NASA SimuPy-Flight NESC case scripts — https://github.com/nasa/simupy-flight/tree/master/nesc_test_cases
- Beard & McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton UP 2012 (App. E); mavsim_public parameters — https://github.com/byu-magicc/mavsim_public (mavsim_python/parameters/aerosonde_parameters.py)
- PX4 Gazebo-Classic models — https://github.com/PX4/PX4-SITL_gazebo-classic/tree/main/models (standard_vtol, tiltrotor, tailsitter, quadtailsitter, plane)
- PX4 params — https://github.com/PX4/PX4-Autopilot/tree/main/src/modules (vtol_att_control, mc_rate_control, mc_att_control, fw_rate_control, fw_att_control YAML)
- ArduPilot — https://github.com/ArduPilot/ardupilot (ArduPlane/quadplane.cpp, tiltrotor.cpp, tailsitter.cpp; libraries/SITL/SIM_Plane.h)
- Foster & Bowman, *Dynamic Stability and Handling Qualities of Small UAVs*, AIAA 2005-1023 — https://arc.aiaa.org/doi/abs/10.2514/6.2005-1023
- MIL-F-8785C (1980) — e.g. http://www2.coe.pku.edu.cn/tpic/2011971042474.pdf ; Stengel, Flying Qualities Criteria lecture — https://stengel.mycpanel.princeton.edu/MAE331Lecture21.pdf
- NASA/CR-2020-220564, *Defining Handling Qualities of Unmanned Aerial Systems* — https://ntrs.nasa.gov/api/citations/20200002019/downloads/20200002019.pdf
- Islam, Dony et al., quadplane transition flight test — https://papers.ssrn.com/sol3/papers.cfm?abstract_id=7070741 ; https://github.com/AdamDony/quadplane-px4-flight-data
- Tilt tri-rotor transition — https://www.mdpi.com/2079-9292/15/24/5814 ; tilt-wing — https://www.sciencedirect.com/science/article/abs/pii/S1270963825013288 ; PW-Chimera — https://www.icas.org/icas_archive/ICAS2022/data/papers/ICAS2022_0576_paper.pdf
- Trinity F90+ datasheet — https://quantum-systems.com/wp-content/uploads/2023/01/QS_TrinityF90_Overview_220912.pdf ; manual — https://www.manualslib.com/manual/2622431/Quantum-Trinity-F90Plus.html
- WingtraOne Gen II — https://wingtra.com/mapping-drone-wingtraone/technical-specifications/
- DeltaQuad Evo — https://docs.deltaquad.com/evo/vehicle-specifications ; https://www.deltaquad.com/products/evo ; https://www.fliight.com.au/platforms/deltaquad-evo
- Raymer, *Aircraft Design: A Conceptual Approach* (Tables 4.2, 6.4) [M]; Padfield, *Helicopter Flight Dynamics* (heave damping form) [M]; Traub, "Range and endurance estimates for battery-powered aircraft," J. Aircraft 48(2), 2011 [M]
