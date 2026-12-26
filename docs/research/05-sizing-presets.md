# 05 · First-pass sizing of Sky 3-1 and simulation presets

> **Status: historical research note** (written 2026-12-21 to 2026-12-22, before the presets were flown in the simulator; not updated since, apart from the "Correction (current code)" notes, which were last checked on 2026-12-25 against code `4fc7756`). It records the first hand-sizing pass (`05-sizing-calc.py`) from which the seven presets started. Current sources instead:
> - preset values: [src/vehicle/presets.js](../../src/vehicle/presets.js); why each value is what it is: [PARAMETER_SET.md](../PARAMETER_SET.md) (decision D-G2) and [PHYSICS.md](../PHYSICS.md) §13;
> - simulated mass, power, T/W and endurance: [trade-study/results.md](../trade-study/results.md) and [TRADE_STUDY.md](../TRADE_STUDY.md); the three-design comparison: [DESIGN_COMPARISON_UPDATED_PHYSICS.md](../DESIGN_COMPARISON_UPDATED_PHYSICS.md);
> - the param tree, the builder and how to add a preset: [SPEC.md](../SPEC.md) §3.2 and §3.5;
> - later work not covered here: the motor-placement variants of tilt-2p2 (`tilt-2p2@<id>`, [MOTOR_PLACEMENT_STUDY.md](../MOTOR_PLACEMENT_STUDY.md), [SPEC.md](../SPEC.md) §3.4) and the strike-free tilt limits.

Scope: a conceptual sizing pass against the Sky 3-1 requirements (Rev 1), and a full parameter set for each of the 7 simulator presets. Every number in this note is produced by `docs/research/05-sizing-calc.py` (pure Python; `python3 05-sizing-calc.py [--all] [--json out.json]`). Change an assumption there and the tables can be regenerated.

Source tags: **[S]** = taken from a manufacturer or datasheet listing found by web search (sources at the end). **[M]** = from engineering memory or a rule of thumb, so verify before buying hardware. WebFetch was blocked in this environment (arxiv.org and eprints.soton.ac.uk do not resolve), so sourced values come from search-result snippets.

---

## 0. Headline results (ISA sea level, 6S4P Molicel P45B = 24 cells, 389 Wh, 1.85 kg)

> Correction (current code): these are the hand-sizing results. Several presets have since changed (see the note in §5.2), so use `docs/trade-study/results.md` for current mass, power, T/W and endurance.

| Preset | MTOW kg | Hover P_el W | Cruise P_el @17 m/s (+30 W hotel) | T/W (ISA, mid-charge) | Cruise endurance @17 m/s / @V_be | Smaller pack (6S3P = 18 cells; Osprey 8S2P = 16 cells) |
|---|---|---|---|---|---|---|
| **1 MAIN 2+2 tilt-rotor (cruise-optimised)** | **8.20** | **1149** | **190 (220)** | **1.92** | **70 / 77 min** | 52 min |
| 1b 2+2 symmetric (variant) | 8.14 | 1105 | 209 (239) | 1.82 | 64 / 72 | 49 |
| 2 Osprey wingtip twin (8S3P) | 8.17 | 1319 | 193 (223) | 2.07* | 68 / 73 | 45 |
| 3 Quadplane 4+1 | 8.22 | 1091 | 199 (229) | 2.11* | 67 / 75 | 50 |
| 4 Tri tilt-rotor | 8.08 | 1181 | 220 (250) | 1.87 | 61 / 68 | 46 |
| 5 Quad tailsitter flying wing | 7.26 | 942 | 195 (225) | 2.04 | 70 / 70 | 54 |
| 6 Tandem tilt-wing | 8.34 | 1132 | 246 (276) | 2.02 | 55 / 58 | 42 |
| 7 Quad tilt-rotor (all tilt) | 8.67 | 1280 | 230 (260) | 1.79 | 58 / 62 | 44 |

\*Full-throttle per-cell current is over 45 A, so the FC thrust cap must be about 0.9 (PX4 `MPC_THR_MAX`), which brings T/W to about 1.9.

Endurance means wing-borne cruise time after the VTOL segments (60 s hover + both transitions + a 90 m climb) and after a 20 % mission reserve, with 88 % of nominal Wh treated as usable. **Every preset meets the 45 min requirement with 24 cells. With the smaller packs, the tilt-wing (42 min) and quad-tilt (44 min) fail and the Osprey sits exactly at 45 min.** The endurance spread between the top five presets (±5 %) is smaller than the model uncertainty in propeller efficiency (±0.05 in η_p gives ±7 % power). The choice between them should therefore rest on hover gust authority, transition robustness and complexity (§7), not on endurance.

---

## 1. Constraints → design drivers

| Requirement | Translation used in sizing |
|---|---|
| SKY3-001: ≥ 45 min FW, gusts 6.5 m/s | 45 min cruise at 17 m/s (≈ 1.4 V_s, ≥ 2.6× mean wind) plus 20 % reserve. Endurance is also reported at V_be. |
| SKY3-004: ±2.5 g × 1.5 | n_ult = 3.75. V_A = V_s√2.5 ≈ 19.4 m/s, so FW_AIRSPD_MAX ≈ 20 m/s keeps gust loads stall-limited (§2.4). |
| SKY3-009: T/W ≥ 1.8, hold hover in 10 m/s gusts | T/W is computed from a motor/prop/battery model at mid-charge OCV (3.6 V/cell) with pack sag included. Hot-day and cold-soak values are also reported. |
| SKY3-014: sedan trunk (opening 995 × 515 mm, floor 1065 × 945 mm) | Wing in 3 pieces: 0.80 m centre (booms attach at its ends) + 2 × 0.85 m outer panels → b = 2.50 m. Fuselage 1.00 m. Booms split at the wing (front pod ≤ 0.78 m, rear boom ≤ 1.03 m). Two flat layers fit inside 515 mm of height. |
| SKY3-017/019: 1.5 kg payload, ≥ 300 × 200 mm | Payload bay inside a 0.22 × 0.18 m fuselage section, centred near x = +0.05 m (under the wing). |
| SKY3-020: 1.5 m/s touchdown, payload clear | Gear contact plane at z = +0.25 m. Payload bottom is at z ≈ +0.13, giving 0.12 m clearance. Gear k/c sized for about 3 g peak (§6). |
| SKY3-008: −10…+40 °C | ρ_hot = 1.127 kg/m³. Cold pack: R × 2.5, capacity × 0.80 [M]. |

**Mission energy model**

E_nom ≥ (1 + 0.20) · [P_h·t_h + P_h·f_ft·t_ft + P_h·f_bt·t_bt + m·g·Δh/η_tot + P_hotel·t + P_cr·t_cr] / 0.88

Defaults: t_h = 60 s (25 s takeoff/climb to 30 m, 35 s descent/landing), front transition 12 s at f = 0.65, back transition 16 s at f = 0.70. That is about 79 s hover-equivalent, inside the 60–90 s brief. The quadplane uses f = 0.85 and 0.80 plus 250 W of pusher. The tailsitter uses 4 s at 1.1 and 6 s at 0.9. The tilt-wing uses 12 s at 0.6 and 18 s at 0.7. Δh = 90 m. P_hotel = 30 W: Pixhawk, GNSS and telemetry ≈ 4 W, Jetson Orin Nano ≈ 12 W average (7–15 W modes [S], 25 W "Super" [S]), servos ≈ 3 W, sensors 1 W, payload allowance 10 W. The hotel load is **13 % of cruise power**, so the Jetson power mode is a real endurance lever.

---

## 2. Aerodynamic sizing

### 2.1 Wing (presets 1, 3, 4, 7)
- b = 2.50 m. Centre section 0.80 m × 0.31 m constant chord. Outer panels 0.85 m tapering 0.31 → 0.22 m.
- S = 0.699 m², MAC = 0.283 m, AR = 8.93. W/S ≈ 115 N/m² (11.7 kg/m²). Re at 17 m/s ≈ 3.3·10⁵.
- Incidence +2° (fuselage ≈ +1.9° AoA at 17 m/s). Higher incidence makes the vehicle more sensitive to horizontal gusts in hover (at +3° the wing lifts 24 N, or 30 % of W, in a 10 m/s gust). Washout −1.5° at the tip. Dihedral 2° on the outer panels.
- Airfoil SD7062 (14 %).

| Airfoil (2-D, Re≈3·10⁵) | C_l0 | C_lα /rad | α_L0 | C_lmax | c_d,min | C_m0 | Used on |
|---|---|---|---|---|---|---|---|
| SD7062 [M; UIUC LSAT Vol. 3] | 0.42 | 5.7 | −4.2° | 1.35 | 0.0105 | −0.085 | presets 1–4, 6, 7 |
| MH45 reflexed, 9.8 % [M] | 0.10 | 5.9 | −1.0° | 1.05 | 0.0090 | ≈0 (−0.005…+0.01) | tailsitter |
| NACA 0009 [M] | 0 | 5.5 | 0 | 0.85 | 0.011 | 0 | tails, fins |

- 3-D lift slope: a = a₀/(1 + a₀/(πeAR)) = 4.55 /rad.
- Oswald factor e = 0.80. Raymer's estimate 1.78(1−0.045AR^0.68)−0.64 gives 0.78.
- Aircraft C_Lmax = 1.25. The flying wing uses 0.95 (reflex and trim). The tandem uses 1.05 because the front wing is loaded 1.23× the average.
- Post-stall (±180°): flat plate with C_N = C_D,90·sin α, where C_D,90 = 1.11 + 0.018·AR ≈ 1.27 (Viterna) [M]. Then C_L = C_N cos α and C_D = C_N sin α + c_d0.

**Tails.**
- 2+2 and quad-tilt: H-tail between the boom ends. S_h = 0.105 m² (0.80 × 0.131 m) and two fins of 0.032 m² (0.20 × 0.16 m). Tail c/4 at x = −1.00 m, l_t = 0.98 m. V_H = 0.52, V_V = 0.036. Tail incidence −0.5° gives trim C_Lt ≈ −0.08 at 17 m/s.
- Quadplane: inverted-V with the same projected areas (2 panels of 0.085 m² at 38° anhedral).
- Tri: upright V of 0.16 m² at x = −1.18.
- Static margin, 2+2: h_n ≈ 0.25 + V_H(a_t/a)(1−dε/dα)η − 0.05 ≈ 0.45 MAC. With CG at x = −0.02 m (32 % MAC), SM ≈ 13 %.

### 2.2 Drag build-up (C_D0 referenced to S; component C_D·A in m², ×1.10 for interference)

| Item | Model | 2+2 MAIN | Quadplane | Tailsitter |
|---|---|---|---|---|
| Wing profile | 1.05 · c_d,min | 0.0110 | 0.0110 | 0.0095 |
| Fuselage 1.0 × 0.22 × 0.18 | C_f(Re_L) · [1 + 60/f³ + f/400] · S_wet | 0.0023 m² | 0.0023 | 0.0022 |
| Tail surfaces | 0.012 · S_tail | 0.0020 | 0.0020 | 0.0007 (fins) |
| Booms Ø22 mm | C_f · 1.1 · πdL | 0.0008 | 0.0008 | – |
| Stopped lift rotor + motor (blades aligned) | 0.0020 m² each [M]. Westcott 2023: up to +30 % drag when misaligned [S] | 2 → 0.0040 | 4 → 0.0080 | – |
| Running nacelle / folded pod | 0.0006 / 0.0008 m² each [M] | 0.0012 | 0.0006 + 0.0008 pusher | 0.0012 + 0.0016 + 0.0016 pylons |
| Gear, antennas, payload, cooling | [M] | 0.0040 | 0.0040 | 0.0030 |
| **C_D0** | | **0.0336** | **0.0401** | **0.0267** |

The quadplane's 0.040 agrees with a quadplane wind-tunnel minimum C_D0 of 0.0397 that includes VTOL rotors and booms [S]. Other presets: Osprey 0.0283, tri 0.0297, tilt-wing 0.0265, quad-tilt 0.0297.

### 2.3 Speeds (2+2 MAIN, 8.20 kg)
- V_s = √(2W/(ρ S C_Lmax)) = 12.3 m/s.
- Minimum-power C_L = √(3πeAR·C_D0) = 1.50, which is above C_Lmax. **Best endurance is therefore stall-margin-limited**: V_be = 1.25 V_s ≈ 15.5 m/s at C_L 0.78, where P_el = 169 W and L/D = 12.9.
- Cruise at 17 m/s: C_L 0.65, L/D 12.4, D = 6.5 N, P_air = 110 W.
- η_tot = η_p(0.74) · η_m(0.82) · η_ESC(0.95) = 0.58, so P_el = 190 W.
- V_trans = 1.2 V_s ≈ 14.5 m/s, V_blend ≈ 11 m/s.
- FW_AIRSPD: STALL 12.3, MIN 14, TRIM 17, MAX 20 m/s.

### 2.4 Gust and structural loads
- Pratt gust formula: Δn = K_g ρ V a U / (2W/S), with μ = 2(W/S)/(ρ c̄ a g) = 13 and K_g = 0.88μ/(5.3+μ) = 0.63.
- At 17 m/s: Δn = 1.74 for a 6.5 m/s gust and 2.68 for a 10 m/s gust. Both exceed the +1.5 increment allowed by a 2.5 g limit.
- At 17 m/s, however, the wing stalls first: n_stall = (V/V_s)² = 1.93. Below V_A = 19.4 m/s, stall therefore caps the load at under 2.5 g. **The design rule is to cruise and penetrate gusts at or below V_A.** The simulation should show C_L clipping, not structural g, in 10 m/s gusts.
- Root bending moment at n_ult 3.75 (elliptic lift, with relief from boom and wing mass) ≈ 55 N·m.
  - A 20×18 mm roll-wrapped CF tube (Z = 2.70·10⁻⁷ m³, 93 g/m [S]) sees σ = 203 MPa.
  - A 22×20 mm tube sees 165 MPa. Roll-wrapped UD compressive strength is about 500 MPa or more [M], so a 22×20 main spar is recommended.
- Osprey in hover: tip thrust gives (1.8W/2) × 1.2 m × 1.5 ≈ 130 N·m at the root. That needs a 25×22 mm spar (σ ≈ 210 MPa) plus torsion and whirl-flutter stiffness, hence wing mass × 1.4.

---

## 3. Battery selection

| Option | Cells | Wh | Mass | Wh/kg (pack) | Max current | Notes |
|---|---|---|---|---|---|---|
| **6S4P Molicel P45B** (baseline) | 24 × 70 g, 4.5 Ah, 16.2 Wh, 45 A, DCR < 15 mΩ [S] | 389 | 1.85 kg (cells + 10 % overhead) | 210 | 180 A cont. (thermal 80 °C cut-off [S]) | Meets 45 min with ≥ 19 min margin for every preset except the tilt-wing |
| 6S3P P45B | 18 | 292 | 1.39 kg | 210 | 135 A | 45–54 min. No margin for cold or ageing, and over 50 A/cell at T/W 1.8 |
| 6S5P P45B | 30 | 486 | 2.31 kg | 210 | 225 A | +15 min, and lowers the per-cell burst current to about 37 A |
| 6S 16 Ah LiPo [M] | – | ≈355 | ≈1.9–2.0 kg | ≈180 | ≥ 15C | About 12 % less endurance. Better cold-weather and high-C behaviour |

**Recommendation: 6S4P P45B, or 8S3P with the same 24 cells for the Osprey.**
- Pack: R_pack ≈ 6 × 15/4 = 22.5 mΩ plus 4 mΩ harness. Voltage 25.2 / 21.6 / 18.0 V (full / nominal / 3.0 V cut-off).
- Hover current ≈ 55 A (14 A/cell, 3.1C).
- T/W = 1.8 is a power problem for the pack: (1.8)^1.5 × hover ≈ 2.6–3.0 kW, which is 37–49 A/cell and close to the P45B limit.
- **T/W is therefore set by the pack and KV, not by the motors.** It falls to about 1.35 with a cold-soaked pack at −10 °C (R × 2.5). Operational rule: pre-warm the pack to 15 °C or more.
- Sim battery defaults: OCV(SoC) for NCA/NMC 21700 [M] is 100 % 4.18, 90 % 4.05, 80 % 3.95, 70 % 3.86, 60 % 3.78, 50 % 3.70, 40 % 3.62, 30 % 3.55, 20 % 3.46, 10 % 3.33, 5 % 3.20, 0 % 2.80 V.
- R_cell(T) = R₂₅ · exp[k(1/T − 1/298)], with k chosen so that R(−10 °C) = 2.5 R₂₅ [M]. Usable capacity at −10 °C ≈ 80 % [M].

---

## 4. VTOL sizing

**Equations used** (n in rev/s, D in m):

- T = C_T ρ n² D⁴, P = C_P ρ n³ D⁵, FM = 0.798 C_T^1.5 / C_P
- P_ideal = T^1.5 / √(2ρA)
- Motor: K_t = 60/(2π K_v), I = Q/K_t + I₀, V = K_t ω + I R_m, P_el = V·I/η_ESC
- Full-throttle thrust: solve V_bus = K_t ω + (R_m + 0.01) I, with V_bus = S·3.6 − ΣI·R_pack iterated.
- Hover thrust split: minimum-norm solution of ΣT = W(1+download), Σ(x_i−x_cg)T_i = 0, Σy_iT_i = 0. The tailsitter uses z-arms because its thrust is along +x.

**Propellers** (C_T0/C_P0 static; J0 = zero-thrust advance ratio ≈ 1.08·P/D + 0.05 [M]; η_p,cruise is assumed and should be replaced by the BEMT tables):

| Prop | C_T0 | C_P0 | FM | J0 | η_p cruise | Mass g | J_rot (prop + bell) kg·m² |
|---|---|---|---|---|---|---|---|
| 16×10 folding (cruise-biased tilt) | 0.120 | 0.0572 | 0.58 | 0.73 | 0.74 | 40 | 6.0e-4 |
| 18×6.1 carbon (lift) | 0.105 | 0.0420 | 0.65 | 0.42 | – | 30 | 5.7e-4 |
| 18×8 folding (tilt) | 0.110 | 0.0470 | 0.62 | 0.53 | 0.68 (0.60 with 4 running) | 45 | 8.3e-4 |
| 20×6.5 carbon (lift) | 0.105 | 0.0420 | 0.65 | 0.40 | – | 40 | 9.1e-4 |
| 20×8 folding (tilt) | 0.108 | 0.0450 | 0.63 | 0.48 | 0.68 | 55 | 1.2e-3 |
| 26×12 folding (wingtip) | 0.115 | 0.0502 | 0.62 | 0.55 | 0.70 | 95 | 3.5e-3 |
| 14×8.5 E (pusher) | 0.090 | 0.0392 | 0.55 | 0.71 | 0.76 | 35 | 4.1e-4 |

**Motors**

| Motor | K_v | R_m | I₀ | Mass | Limits | Source |
|---|---|---|---|---|---|---|
| T-Motor MN501-S KV300 | 300 | 45 mΩ (resellers 63–85) | ≈1.0 A [M] | 170 g | 5.2 kg max thrust, 6–8S | [S] |
| MN501-S KV360 | 360 | 31 mΩ (scaled from KV300 [M]) | 1.2 A [M] | 170 g | | [S] (exists) |
| MN505-S KV320 | 320 | 38 mΩ | 1.8 A (listings 1.84 / 2.0 A) | 225 g | 55 A / 1300 W for 180 s, 6.7 kg | [S] |
| U8 II KV190 | 190 | 48 mΩ (ambiguous listing) | ≈1.0 A [M] | 277 g | 7.3 kg max thrust. Rated 6S; on 8S use a thrust cap | [S] |
| AT3520 KV550 | 550 | 31 mΩ | 1.5 A [M] | 221 g | 4.3 kg, 4–6S | [S] |

ESC: 60 A class, 55 g with leads, η 0.95. It must support braking or indexing so stopped props park aligned with the boom [M]. Motor and prop time constant τ ≈ J/(2Q/ω + K_t²/R_m) ≈ 25–50 ms. Use 0.04 s for 16–20″ props and 0.08 s for 26″.

**Download** (fraction of thrust): 0.03 when props clear the wing (2+2, quadplane, tri, quad-tilt; booms only), 0.12 for the Osprey (about 29 % of each disk lies over the wing, with flaperons drooped 60–70°), 0.02 for the tailsitter and tilt-wing (wing edge-on to the slipstream).

---

## 5. Preset tables

FRD axes with origin at the wing-root quarter chord. The tilt-wing uses the front-wing root c/4. Tilt angle δ = 0 means thrust along −z (hover) and δ = 90° means thrust along +x (cruise). Travel is −10…+100°. Spin +1 = CW seen from above in hover, following the PX4 quad-X pattern (FR CCW, RL CCW, FL CW, RR CW).

### 5.1 Mass breakdown (kg; computed, MTOW-converged)

| Item | 1 MAIN | 2 Osprey | 3 QP | 4 Tri | 5 TS | 6 TW | 7 QT |
|---|---|---|---|---|---|---|---|
| Payload | 1.500 | 1.500 | 1.500 | 1.500 | 1.500 | 1.500 | 1.500 |
| Battery (24 × P45B) | 1.848 | 1.848 | 1.848 | 1.848 | 1.848 | 1.848 | 1.848 |
| Avionics (table below) | 0.554 | 0.554 | 0.554 | 0.554 | 0.554 | 0.554 | 0.554 |
| Surface servos (KST X10 + linkage) | 0.144 | 0.216 | 0.144 | 0.144 | 0.072 | 0.144 | 0.144 |
| Tilt actuators and mechanisms | 0.302 | 0.402 | 0 | 0.392 | 0 | 0.600 | 0.604 |
| Motors + ESC + props (+ mounts) | 1.120 | 0.854 | 1.481 | 1.020 | 1.200 | 1.320 | 1.300 |
| Wing(s) | 0.995 | 1.393 | 0.995 | 0.995 | 0.945 | 1.177 | 0.995 |
| Tail / fins | 0.135 | 0.144 | 0.135 | 0.128 | 0.048 | 0.040 | 0.135 |
| Fuselage | 0.455 | 0.455 | 0.455 | 0.455 | 0.339 | 0.474 | 0.455 |
| Booms / pylons | 0.478 | 0.113 | 0.432 | 0.376 | 0.200 | 0 | 0.432 |
| Landing gear | 0.180 | 0.200 | 0.180 | 0.180 | 0.120 | 0.180 | 0.180 |
| Wiring 4 % + misc 2 % | 0.492 | 0.490 | 0.493 | 0.485 | 0.435 | 0.500 | 0.520 |
| **MTOW** | **8.20** | **8.17** | **8.22** | **8.08** | **7.26** | **8.34** | **8.67** |
| Battery x for CG (m) | −0.29 | −0.09 | −0.03 | −0.16 | −0.41 | −0.70 | −0.12 |
| I_xx / I_yy / I_zz (kg·m²) | 0.90/1.17/2.01 | 2.42/0.43/2.74 | 0.83/0.77/1.55 | 0.82/0.94/1.71 | 0.78/0.38/0.92 | 1.15/1.09/2.18 | 0.96/0.91/1.80 |

**Avionics template (0.554 kg):**
- Pixhawk 6X module 31.3 g + standard baseboard 72.5 g [S] (Cube Orange+ with carrier ≈ 75 g [M])
- Here4 GNSS 60 g [S] (M9N ≈ 32 g [M])
- RFD900x 14 g [S] + antennas 16 g (Herelink air unit 98 g [S] is the alternative)
- ELRS receiver 10 g [M]
- Jetson Orin Nano devkit 176 g [S] + 24 g mount
- Camera 30 g, airspeed sensor 15 g, rangefinder 15 g, 2 power modules 50 g, BECs 40 g [M]

**Structure rules [M]:**
- Foam-core glass/carbon wing including spar and joiners: 1.25 kg/m² + 0.06 kg per joint (molded hollow sandwich 0.8–1.1 kg/m²; EPO with CF spars 0.9–1.2 kg/m²).
- Tails 0.8 kg/m². Fuselage shell 0.75 kg/m² of wetted area + 0.08 kg.
- Booms: 22×20 CF at 0.105 kg/m (20×18 is 93 g/m [S]) + 0.05 kg per clamp.
- Tilt unit: Savox SB-2290SG (81 g, 55 kg·cm at 7.4 V, 0.11 s/60° [S]) + 70 g hardware.

### 5.2 Geometry, rotors and controls per preset

> Correction (current code, `src/vehicle/presets.js`): main differences from the descriptions below.
>
> | Preset | Current |
> |---|---|
> | 2+2 | rear 20×6.5 on MN501-S **KV360**; front tilt −15…+100° (clipped to the strike-free range; the as-built −20° is the `tilt-2p2@ref-asbuilt` sensitivity design) |
> | Osprey | nacelle rotor hub z ≈ −0.28 m in the built model, pivot offset 0.17 m; tilt −15…+105° |
> | Tri | front props **20×10**; V-tail at x = −1.24 m; rear yaw tilt ±25° |
> | Tailsitter | the **upper** pair (18×8) folds in cruise; the **lower** pair (18×11) keeps running |
> | Tilt-wing | front props **20×10**; rear 18×8 fold |
> | Quad tilt | front **18×11** (tractor), rear 18×8 (pusher) |

**1 · MAIN 2+2 tilt-rotor (cruise-optimised, recommended).**
- Wing as in §2.1. H-tail. Fuselage 1.00 × 0.22 × 0.18 m from x = +0.55 to −0.45.
- Booms at y = ±0.41, 1.80 m long (front pod section 0.78 m), Ø22 mm. Use Ø25 mm for the front section: with Ø22 its first bending mode is 12.9 Hz, with Ø25 it is 18.8 Hz, versus a 1P of 53–92 Hz.
- CG at x = −0.02 (32 % MAC).
- Front tilt rotors: (+0.70, ±0.40, −0.06), 16×10 folding, MN501-S KV360. Tilt −10…+100° plus ±15° differential for yaw. Hover share 0.21, T_h 17.4 N at 3950 rpm, 21 A. T_max 33.9 N.
- Rear lift rotors: (−0.54, ±0.42, −0.06), 20×6.5, MN501-S KV300, fixed. Stopped and indexed fore-aft in cruise. Share 0.29, T_h 24.1 N at 3180 rpm, 25 A. T_max 44.7 N.
- Prop clearances: rear disk to wing TE 53 mm, rear disk to fuselage 56 mm, front disk to LE more than 0.3 m.
- Surfaces:
  - Ailerons on the outer panels from y = 0.55 to 1.15 m, 25 % chord, ±20°.
  - Elevator 35 % chord, ±25°.
  - Rudders 35 % chord, ±25°.
  - Servo dynamics: τ 0.03 s, 400°/s.
  - Tilt servos: τ 0.05 s, slew limit 90°/s (2:1 geared SB-2290SG).
- Tilt torque demand: gyroscopic J_p·Ω·q = 6·10⁻⁴ × 414 × 3 = 0.75 N·m, plus prop normal force and offset about 0.6 N·m. Total 1.4 N·m, or 28 kg·cm with a ×2 safety factor, inside the servo rating.
- Aileron hinge moment at 25 m/s ≈ 2.4 kg·cm against 10.8 kg·cm for the KST X10.

**1b · Symmetric 2+2 variant** (one motor and prop type, simplest logistics).
- Front (+0.47, ±0.40, −0.06), 18×8 folding. Rear (−0.52, ±0.40, −0.06), 18×6.1. All MN501-S KV300.
- 8.14 kg, T/W 1.82 (hot day 1.73), 64 min. It loses 6 min because the large hover-sized front props run at very light cruise load: η_p 0.68, η_m 0.81, η_tot 0.52.

**2 · Osprey wingtip twin tilt-rotor.**
- b = 2.40 m in 3 × 0.80 m pieces. Chord 0.30 → 0.28 m, S 0.70, AR 8.2. Dihedral 0°. Flaperons drooped 60–70° in hover.
- Conventional tail on a 0.60 m tail boom: S_h 0.11, S_v 0.07, x = −1.05.
- Nacelles at (−0.02, ±1.20, −0.14), 26×12 folding, U8 II KV190, 8S3P.
  - Hover: share 0.5, T_h 44.9 N at 2455 rpm, 42 A, 660 W each.
  - T_max 83 N, so a thrust cap is required.
- Tilt: 0–95°. Yaw from differential tilt ±15° (27.9 N·m). Pitch from collective tilt × hub height h = 0.15 m: only 3.5 N·m at 15°, against 33–40 N·m for the quad layouts.
- A 10 m/s gust on the tail at 10° α makes about 4 N·m, which exceeds this authority. **This puts SKY3-009 at risk** unless cyclic pitch or a pitch fan is added.
- I_xx = 2.42 kg·m² because of the tip masses.
- Wing ×1.4 for tip-thrust bending, torsion and whirl flutter.
- PX4 has no native twin tilt-rotor. ArduPilot supports a bicopter tilt-rotor [M].

**3 · Quadplane 4+1.**
- Airframe as MAIN with an inverted-V tail.
- Lift rotors: (+0.47, ±0.40, −0.06) and (−0.52, ±0.40, −0.06), 18×6.1, MN501-S KV360. T_h ≈ 21 N at 3660 rpm, 24 A. T_max 42.8 N. Stopped and aligned in cruise.
- Pusher: (−0.48, 0, 0), 14×8.5, AT3520 KV550. Static thrust 31.6 N. 4960 rpm at cruise, η_m 0.87.
- Yaw authority comes only from rotor torque: 1.9 N·m, 1.2 rad/s². **Cant the lift motors 3–5°** (about 1 % hover power) for vectored yaw.
- Variant with KV300 lift motors: T/W 1.79, otherwise identical.

**4 · Tri tilt-rotor** (Trinity/Freeman class).
- Wing as MAIN. V-tail of 0.16 m² at x = −1.18. Front booms (0.65 m) at y = ±0.45. Tail boom 0.85 m. CG x = −0.01.
- Front tilt rotors: (+0.42, ±0.45, −0.06), 20×8 folding, MN505-S KV320, tilt −10…+100° and ±15° differential. Share 0.331, T_h 27.0 N at 3320 rpm, 32 A.
- Rear lift rotor: (−0.85, 0, −0.06), 20×6.5, MN505-S KV320, with lateral yaw tilt ±20° about body x. Share 0.339, T_h 27.6 N.
- Rear-rotor torque Q = 0.032 m × T_r = 0.89 N·m, which needs a 2.2° trim yaw-tilt.
- Rear motor stopped in cruise.
- Yaw authority 14 N·m (9.6 rad/s²).
- The MN505-S motors are sized by hover (T_max ≥ 47 N per front rotor) and run at η_m 0.71 at light cruise load, which explains the lower endurance. Matching KV and pitch to the cruise rpm is the main lever.

**5 · Quad tailsitter flying wing.**
- b = 2.10 m: 0.24 m centre body + 2 × 0.93 m panels.
- c_root 0.42, c_tip 0.21, c/4 sweep 18°, washout −3°, MH45. S 0.66, AR 6.7, MAC 0.327 m at y = 0.467.
- NP ≈ −0.17. CG −0.15 (SM ≈ 6 %).
- Centre body 0.76 × 0.24 × 0.16 m (x +0.20 → −0.56). Elevons on the outer 60 % of span, 25 % chord.
- Rotors on 4 pylon-fins at (+0.05, ±0.48, ±0.30), 18×8 folding, MN501-S KV300. Thrust along +x.
  - Hover: T_h 18.2 N at 3330 rpm, 19 A.
  - Lower pair folds in cruise.

  > Correction (current code): the **upper** pair folds in cruise; the **lower** pair (18×11) keeps running.
- Hover-frame authority: tilt 17 N·m (45 rad/s²) and 28 N·m (30 rad/s²). Hover yaw from torque plus elevons in the slipstream (v_s ≈ 13 m/s) gives 7 N·m.
- **Broadside wing in hover**: C_D·A ≈ 0.80 m². A 10 m/s gust gives 49 N (0.69 W), which needs 35° of lean.
- The payload rotates 90° between hover and cruise.

**6 · Tandem tilt-wing.**
- Front wing 1.70 × 0.20 m (S 0.34) with pivot at x = 0. Rear wing 1.90 × 0.22 m (S 0.42) with pivot at x = −0.80. Pivots at 30 % chord. Each wing is 2 halves.
- NP −0.356, CG −0.335. The front wing carries 55 % of lift, so it stalls first (benign). The aircraft C_Lmax therefore drops to 1.05.
- Induced-drag factor k = 0.80 · S/(πe b_r²), with gap/span about 0.05 and σ ≈ 0.4.
- Rotors on the wing leading edges:
  - Front: 20×8 folding, MN505-S, at (+0.17, ±0.50, 0) in cruise and (0, ±0.50, −0.17) in hover. Share 0.291.
  - Rear: 18×8 folding, MN505-S, at (−0.63, ±0.72, −0.06) in cruise and (−0.80, ±0.72, −0.23) in hover. Share 0.209. Rear pair folds in cruise.
- Actuators: 2 × SB-2290SG per wing plus pivots, 0.60 kg total. Torque demand per wing ≈ 2 N·m aero + 0.8 N·m gyro.
- Broadside C_D·A in hover with the wings vertical: 0.91 m² (56 N in 10 m/s). Weathervane into the wind and fly a partial tilt.

**7 · Quad tilt-rotor, all tilt** (Wingcopter class).
- Airframe as 1b. All four rotors are 18×8 folding on MN505-S KV320 and all tilt (4 × 0.151 kg).
- Rear pair stopped and folded once tilted forward.
- T_h ≈ 22 N at 3680 rpm. T_max 38.5 N, T/W 1.79. Use KV380 or a 5P pack for margin.
- Yaw from 4-rotor differential tilt: 9.1 N·m.

### 5.3 Landing gear (sim contact model)

| Preset | Contact points (x, y, z) m |
|---|---|
| 1, 1b, 3, 7 | (+0.30, ±0.41, +0.25), (−0.40, ±0.41, +0.25) under the booms. Props 0.31 m above ground |
| 2 Osprey | (+0.30, ±0.30, +0.25), (−0.35, ±0.30, +0.25), plus nacelle tip skids at (−0.02, ±1.20, +0.12) |
| 4 Tri | (+0.20, ±0.45, +0.25), (−0.55, ±0.25, +0.25) |
| 5 Tailsitter | Fin tips (−0.42, ±0.48, ±0.30). It sits nose-up, with a 0.96 × 0.60 m base. Tip-over check in 10 m/s: 13 N·m upsetting against 23 N·m restoring |
| 6 Tilt-wing | (+0.10, ±0.25, +0.25), (−0.70, ±0.30, +0.25) |

Defaults:
- k = 1500 N/m per contact (f_n ≈ 4.3 Hz for 8.2 kg). c = 70 N·s/m (ζ ≈ 0.63). μ = 0.5.
- A 1.5 m/s touchdown gives about 3.0 g peak and about 4 cm stroke. **The payload mounting must be rated for at least 4 g.**

---

## 6. Transition schedules (PX4-style; V_s per preset from §0)

> Correction (current code): the flown schedules are the `transition` blocks in `src/vehicle/presets.js` on top of `DEFAULT_TRANSITION` (`src/control/vtol.js`); they do not match this table line by line (e.g. minimum time 3 s, front timeout 20 s, tailsitter pitch-over limited to 40°/s).

| Parameter | 1 MAIN / 1b | 2 Osprey | 3 Quadplane | 4 Tri | 5 Tailsitter | 6 Tilt-wing | 7 Quad-tilt |
|---|---|---|---|---|---|---|---|
| V_blend / V_trans (m/s) | 11 / 14.5 | 11 / 15 | 11 / 14.5 | 11 / 14.5 | 12.5 / 16.5 | 11.5 / 15.5 | 11 / 15 |
| Phase 1 | Front tilt 0 → 40° (VT_TILT_TRANS 0.45) over VT_F_TRANS_DUR 4 s | Nacelles 0 → 36° over 5 s (heavy gyro) | Pusher ramp 0 → 100 % (VT_F_TRANS_THR 1.0) over about 3 s | As MAIN. Rear yaw-tilt active | Pitch-over to −75…−80° in 2.0 s | i_w(V): 90°@0, 80°@4, 65°@7, 45°@10, 25°@12.5, 12°@14, 0°@15.5 m/s; ≤ 15°/s | All 4 to 40° over 4 s |
| Phase 2 (V ≥ V_trans) | 40 → 90° in VT_TRANS_P2_DUR 1 s. Rear motors ramp to 0 and index | 36 → 90° in 1.5 s | Lift motors ramp down in about 1 s | Rear motor stops, yaw servo locked | Complete when airspeed ≥ V_trans and pitch ≤ −75° | Rear pair folds | Rear pair stops after 1 s |
| Back transition | VT_B_TRANS_DUR 6 s, ramp 3 s, VT_B_DEC_MSS 2.0. Tilt up to 100° allowed for braking | 8 s | 6–8 s (glide decelerate) | 6 s | Pitch-up to vertical in 3 s with a thrust ramp | i_w schedule reversed, leading by about 5° | 6 s |
| Est. front-transition time / distance | 6–9 s / 60–90 m (physical minimum 2.9 s at a_x 5 m/s²) | 6–9 s | 7–10 s (a_x 3.5 m/s²) | 6–9 s | 3–5 s | 8–12 s | 6–9 s |

Common settings:
- Minimum time 3 s, timeout 15 s.
- After transition: FW_AIRSPD_MIN = 1.15 V_s, TRIM 17, MAX 20 m/s.
- Hover station-keeping in wind: use rotor tilt (tilt-rotors) or the pusher (quadplane: VT_FWD_THRUST_EN, scale about 0.7) rather than pitching nose-down. Pitching down puts the wing at negative α and costs lift (−0.5 C_L ≈ −21 N in 10 m/s).

**Conversion corridor** (sim safety check):
- δ_max(V) = acos(clamp[(1 − 0.8(V/V_s)²)/(T/W)_max, 0, 1]). This keeps enough vertical thrust before the wing carries the weight.
- δ_min(V) = 0 for V < 6 m/s, rising linearly to 60° at V_trans. This limits edgewise-rotor H-force and flapping.

**10 m/s steady-wind hover** (C_D·A side / front):
- Wing-horizontal configurations: side wind needs 11–13° of lean (16–19 N), front wind 2–3°.
- Tailsitter (broadside) and tilt-wing (wings vertical): 49–56 N, 34–35° of lean, T/W_req 1.21. Both must weathervane.

---

## 7. Sanity-check targets and decision guidance

> Correction (current code): the targets and recommendation below predate the simulator and are not current. The simulated energy, endurance, T/W and requirement grades are in `docs/trade-study/results.md`, and several differ from the tables below (e.g. on code `4fc7756` the quadplane endurance is 65.4 min vs 65.9 min for the 2+2, about 0.8 % less rather than about 4 %). The Osprey, tailsitter and tilt-wing findings are now measured in closed loop (`docs/VALIDATION.md`). The configuration decision is left to the team (`docs/TRADE_STUDY.md`).

**Sim validation targets (±15 %):**
- MAIN at 8.2 kg: hover 1.15 kW / 57 A. Cruise 17 m/s: 190 W electrical, 4220 rpm front props, α_fuse ≈ +2°. P_el(V) curve flat between 15 and 18 m/s, rising about 35 % by 22 m/s.
- Quadplane: hover 1.09 kW. Cruise 199 W.
- Tailsitter: hover 0.94 kW.
- Osprey: hover 1.32 kW.
- If the BEMT/motor model disagrees, check prop η_p first: it is the largest uncertainty.

| Criterion | 1 MAIN | 2 Osprey | 3 QP | 4 Tri | 5 TS | 6 TW | 7 QT |
|---|---|---|---|---|---|---|---|
| Endurance (24 cells, 17 m/s) | 70 | 68 | 67 | 61 | 70 | 55 | 58 |
| Hover authority roll/pitch/yaw (rad/s²) | 31/35/2.8 | 36/**8**/11 | 32/42/**1.2** | 24/40/9.6 | 30/45/9.0 | 34/24/6.9 | 28/36/6.2 |
| 10 m/s gust in hover | good (tilt-assisted) | pitch-limited | good, yaw weak | good | **poor** (broadside) | poor in head wind | good |
| Transition robustness | high (vectored thrust, no stall) | high | highest (simple) but slow | high | fast, large attitude change | aerodynamically best, complex schedule | high |
| Extra actuators / single points of failure | 2 tilt | 2 heavy tilt, tip structure | none | 3 | none | 2 wing pivots (4 servos) | 4 tilt |
| Autopilot support | PX4 tiltrotor | ArduPilot only | PX4/AP mature | PX4/AP | PX4/AP tailsitter | custom | PX4/AP |
| Hot / cold T/W | 1.84 / 1.37 | 2.00 / 1.43 | 2.02 / 1.46 | 1.79 / 1.33 | 1.95 / 1.51 | 1.95 / 1.41 | 1.71 / 1.28 |

**Recommendation for the team to weigh:**
1. **MAIN 2+2 (cruise-optimised)** is the best-balanced design. It matches the top endurance, keeps strong pitch and roll authority, flies a robust vectored-thrust transition, and has PX4 support. Its key lever is **cruise-biased tilt props (P/D ≈ 0.6) on higher-KV motors with larger rear lift props**: this is worth +6 min over the symmetric 2+2. Risks: front boom stiffness, a weak hover yaw margin (2.8 rad/s², raise it with ±20° differential tilt), and prop-folding reliability.
2. **Quadplane** is the lowest-risk fallback: no tilt mechanism, mature PX4 support, and only about 4 % less endurance. Cant the motors for yaw.
3. The **tailsitter** is the lightest (7.26 kg) and as efficient as MAIN. It is the strongest option on paper but carries the biggest SKY3-009 and SKY3-020 risk (broadside gusts, a tall landing in wind, payload rotation).
4. The **tri** is a solid middle option (one fewer motor). It needs right-sized front motors.
5. The **Osprey** and **tilt-wing** are not recommended for Sky 3-1. The Osprey suffers from weak pitch authority, a tip-load structural penalty and no PX4 support. The tilt-wing is heavy, is the worst in cruise, and needs a custom controller.
6. The **all-tilt quad** buys yaw authority for +0.47 kg and −12 min.

Battery: 6S4P P45B (389 Wh) for everyone. At −10 °C (capacity ×0.8, R ×2.5) it still gives 54 min (MAIN), 52 (QP, Osprey), 55 (TS), 47 (tri), 45 (QT) and 43 (TW) with the reserve intact. Go to 6S5P only if T/W ≥ 1.8 must hold on hot days at end of discharge.

---

## Sources
- Molicel INR-21700-P45B datasheet and product page (4.5 Ah, 16.2 Wh, 45 A, 70 g, DCR < 15 mΩ): https://www.molicel.com/inr-21700-p45b/ ; https://www.molicel.com/wp-content/uploads/INR21700P45B_1.2_Product-Data-Sheet-of-INR-21700-P45B-80109.pdf ; Batemo measurement: https://www.batemo.com/products/batemo-cell-explorer/molicel-inr21700-p45b/
- T-Motor MN501-S KV300/KV360/KV240: https://store.tmotor.com/product/mn501-s-kv300-motor-navigator-type.html ; https://store.tmotor.com/product/mn501-s-kv360-motor-navigator-type.html ; reseller R values: https://www.ligpower.com/product/mn501-s-kv300-motor-navigator-type.html
- T-Motor MN505-S KV320: https://store.tmotor.com/product/mn505-s-kv320-motor-navigator-type.html ; https://druav.com/en-us/products/t-motor-newest-navigator-serie-1 ; bench notes: https://dev.to/united_uav/stop-comparing-uav-motors-at-equal-throttle-a-reproducible-mn505-s-bench-workflow-5cd4
- T-Motor MN601-S: https://store.tmotor.com/product/mn601-s-kv170-motor-navigator-type.html ; U8 II KV190/KV150: https://store.tmotor.com/product/u8-v2-u-efficiency-kv190.html ; https://www.heliengadin.com/products/tmotor-u8-lite-l-efficiency-multirotor-uav-motor-kv95-kv110-copia
- T-Motor AT3520 KV550: https://store.tmotor.com/product/at3520-long-shaft-fixed-wing-motor.html ; https://uav-en.tmotor.com/2019/Motors_0226/217.html
- Holybro Pixhawk 6X masses: https://holybro.com/products/pixhawk-6x-rev3 ; https://docs.holybro.com/autopilot/pixhawk-6x/technical-specification
- CubePilot Here4 (60 g): https://www.worldronemarket.com/cubepilot-here4-gnss/ ; Herelink air unit (98 g): https://docs.cubepilot.org/user-guides/herelink/herelink-overview
- RFD900x (14 g): https://files.rfdesign.com.au/Files/documents/RFD900x%20DataSheet.pdf
- Jetson Orin Nano devkit (176 g, 7–15 W): https://jetsonhacks.com/2023/03/22/nvidia-jetson-orin-nano-developer-kit-the-perfect-solution-for-makers-and-developers-a-review/ ; 25 W Super: https://www.macnica.co.jp/en/business/semiconductor/manufacturers/nvidia/products/141900/
- KST X10 servo: https://kstservos.com/products/x10-10-8kg-torque-servo-micro-digital-metal-gear-glider-servo-motor ; Savox SB-2290SG: https://savox-servo.com/en/product/SB-2290SG/ ; https://mwrcproducts.com/en/savoex-sb-2290sg-standard-size-digital-brushless-servo-aluminium-case-7-4v-50kg-0-11sek/
- CF tube 20×18 (93 g/m): https://enhancedcomposites.com.au/product/carbon-fibre-roll-wrap-tube-20mm/ ; https://www.hyperflight.co.uk/products.asp?code=CF-TWILL-20MM&name=20mm-od-18mm-id-wound-carbon-tube
- Stopped lift-prop drag (Westcott et al., Aerosp. Sci. Technol. 141, 108552, 2023): https://eprints.soton.ac.uk/481309/ ; quadplane wind-tunnel drag: https://arxiv.org/pdf/2301.12316 ; https://www.researchgate.net/publication/332401319_Estimation_of_Drag_for_a_QuadPlane_Hybrid_Unmanned_Aerial_Vehicle ; NLR boom drag: https://dspace-erf.nlr.nl/items/c53cecf9-5bff-466d-83c4-357902451521
- Reference aircraft: Trinity F90+ (2.39 m, 5 kg, 90 min, 17 m/s): https://progeasky.pl/wp-content/uploads/2020/01/191205_Pricelist_TrinityF90.pdf ; Wingcopter 178 (24 m/s cruise, 2 kg payload): https://wingcopter.com/wp-content/uploads/2021/02/Technical-Details-Wingcopter-178-Heavy-Lift-A-Delivery-Variant-1-1.pdf ; WingtraOne Gen II (1.25 m, 4.5 kg, 59 min, 16 m/s): https://wingtra.com/mapping-drone-wingtraone/technical-specifications/ ; Foxtech Great Shark 330 (VTOL motors stop ≥ 19 m/s, hover ≈ 5× cruise power): https://f.foxtech.com/manual/greatshark-manual-240113.pdf ; HEEWING T2 tri-VTOL: https://www.heewing.com/products/t2-cruza-vtol-pnp
- PX4 VTOL parameters (VT_ARSP_TRANS, VT_ARSP_BLEND, VT_F_TRANS_DUR, VT_TILT_*): https://docs.px4.io/main/en/advanced_config/parameter_reference
- UIUC low-speed airfoil data (SD7062 in Vol. 3): https://m-selig.ae.illinois.edu/uiuc_lsat/Low-Speed-Airfoil-Data-V3.pdf
