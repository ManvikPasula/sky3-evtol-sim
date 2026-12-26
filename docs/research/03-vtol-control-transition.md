# 03: VTOL control architecture, transition logic and control allocation

> **Status: historical research note** (written 2026-12-21, before the controller was built; the three short "Correction (current code)" notes inside were added on 2026-12-22). It records what PX4, ArduPilot and published research do for VTOL control, transition logic and control allocation, and the starting parameters it proposed. It is not a description of the code. What was built is in [CONTROL.md](../CONTROL.md), which follows the code: an INDI inner loop and WLS allocation (CONTROL.md §3–§5, as this note recommends in §3.3 and §4.3), PX4-style transition sequences and an attitude/rate quad-chute (§7, §9), and TECS with L1 guidance in airplane mode (§6.2). Main differences from this note: physics runs at 500 Hz and the whole controller at 250 Hz; every preset sets its own gains and transition parameters (CONTROL.md §11); the allocation weights are ordered [Fx, Fy, Fz, L, M, N]; and airplane mode flies on the control surfaces, with differential thrust only as a back-up (CONTROL.md §5.1). The controller is this project's own code, not PX4 or ArduPilot. The PX4 and ArduPilot parameter names and defaults below were read from their source on 2026-12-21 (PX4 `release/1.15`, ArduPilot `master`) and have not been re-checked since.

Scope: what PX4 and ArduPilot actually do, plus research best practice, written so the Sky 3-1 browser sim can copy it directly.

**Tags:** **[S]** = read from the firmware source or official docs (URL given). **[M]** = from memory or domain knowledge, not re-verified in this session. **[C]** = computed here (scratch script, Sky3-class numbers: m = 9.5 kg, S = 0.70 m², b = 2.5 m, C_Lmax = 1.25, so V_s ≈ 13.2 m/s; rotors at x = +0.47/−0.52 m, y = ±0.40 m, matching `05-sizing-calc.py`).

**Network note:** only `raw.githubusercontent.com` could be fetched from this container. docs.px4.io, mdpi.com, arxiv.org, imavs.org and ncbi were blocked, so the firmware facts below come from source files on PX4 `release/1.15`, ArduPilot `master` and Paparazzi `master`. Research results come from search snippets.

---

## 1. PX4 VTOL (v1.14 / v1.15; tiltrotor parameters unchanged in 1.16)

### 1.1 Architecture
- `VT_TYPE`: 0 = tailsitter, 1 = tiltrotor, 2 = standard (quadplane). Default 0. [S]
- The MC position, MC attitude, FW position (TECS + NPFG) and FW attitude controllers **all run all the time**. Each publishes a *virtual* attitude setpoint and torque/thrust setpoint.
- `vtol_att_control` picks or blends them. It outputs two torque/thrust setpoint pairs (index 0 = MC rotors/tilts, index 1 = surfaces) to `control_allocator`. [S: `vtol_type.cpp`, `tiltrotor.cpp`, `standard.cpp`]
- In transition, the **FW attitude controller** produces rate setpoints for standard VTOL and tiltrotor. For tailsitters the **MC attitude controller** runs. [S: controller_diagrams.md]
- During transition the flight task (`FlightTaskTransition`) does three things [S]:
  - sets the vertical velocity setpoint to a filtered 0, so altitude is roughly held;
  - sets the position setpoint to NaN and yaw free;
  - sets the horizontal acceleration setpoint to `−tan(FW_PSP_OFF)·g` along the heading. This makes the MC position controller hold the fuselage at the cruise pitch (nose slightly up) rather than pitching nose-down to accelerate. Forward acceleration comes from the pusher or the tilt.

### 1.2 VT_* parameters (PX4 1.15 defaults) [S]

| Param | Default | Range | Meaning |
|---|---|---|---|
| VT_ARSP_BLEND | 8.0 m/s | 0–30 | Airspeed at which MC→FW control blending starts (0 = no blending) |
| VT_ARSP_TRANS | 10.0 m/s | 0–30 | Airspeed that completes the front transition. Forced ≥ VT_ARSP_BLEND. Scaled by √(WEIGHT_GROSS/WEIGHT_BASE), clamped 0.5–2 |
| VT_F_TRANS_DUR | 5.0 s | 0.1–20 | Tiltrotor: time to ramp tilt VT_TILT_MC→VT_TILT_TRANS in P1. Tailsitter: pitch rate = (π/2)/VT_F_TRANS_DUR |
| VT_B_TRANS_DUR | 10.0 s | 0.1–20 | Maximum back-transition time. Tailsitter: pitch-up rate = (π/2)/VT_B_TRANS_DUR |
| VT_TRANS_MIN_TM | 2.0 s | 0–20 | Minimum front-transition time (blocks early switch on a noisy airspeed) |
| VT_F_TR_OL_TM | 6.0 s | 1–30 | Open-loop front-transition time when there is no airspeed sensor. Forced ≥ VT_TRANS_MIN_TM |
| VT_TRANS_TIMEOUT | 15.0 s | 0.1–30 | Front-transition timeout, which triggers quad-chute |
| VT_F_TRANS_THR | 1.0 | 0–1 | Pusher/tilt-rotor throttle target in front transition |
| VT_PSHER_SLEW | 0.33 /s | ≥0 | Pusher throttle slew rate (0 = jump). Standard VTOL |
| VT_B_TRANS_RAMP | 3.0 s | 0–20 | MC thrust ramp-in time in back transition (standard VTOL). Capped ≤ VT_B_TRANS_DUR |
| VT_B_DEC_MSS | 2.0 m/s² | 0.5–10 | Expected back-transition deceleration. Used for landing distance and as the decel setpoint |
| VT_B_DEC_I | 0.1 rad·s/m | 0–0.3 | Integral gain from decel error to pitch-up |
| VT_TILT_MC | 0.0 | 0–1 | Normalized tilt in hover |
| VT_TILT_TRANS | 0.4 | 0–1 | Normalized tilt at the end of P1. With the default servo map 0–90° this is 36° |
| VT_TILT_FW | 1.0 | 0–1 | Normalized tilt in FW (90°) |
| VT_TRANS_P2_DUR | 0.5 s | 0.1–5 | P2: tilt VT_TILT_TRANS→VT_TILT_FW |
| VT_BT_TILT_DUR | 1.0 s | 0.1–10 | Back transition: tilt VT_TILT_FW→VT_TILT_MC |
| VT_FWD_THRUST_EN | 0 | enum 0–6 | Use the pusher, or forward tilt, instead of nose-down pitch in hover (1 = on except landing, 4 = always, …) |
| VT_FWD_THRUST_SC | 0.7 | 0–2 | Gain for the forward-thrust feature |
| VT_PITCH_MIN | −5° | −10…45 | Minimum hover pitch. A lower demand is converted to forward thrust |
| VT_LND_PITCH_MIN | −5° | | Same, during landing |
| VT_ELEV_MC_LOCK | 1 | bool | Lock surfaces in MC mode |
| VT_SPOILER_MC_LD | 0 | −1…1 | Spoiler setting when landing in hover |
| VT_FW_DIFTHR_EN / _S_R/_S_P/_S_Y | 0 / 1 / 1 / 0.1 | bitmask | Differential thrust in FW |
| VT_FW_MIN_ALT | 0 m | | Quad-chute if below this altitude in FW |
| VT_QC_ALT_LOSS | 0 m | | Quad-chute on uncommanded descent in FW |
| VT_QC_T_ALT_LOSS | 20 m | 0–50 | Quad-chute if altitude lost during front transition (and for 5 s after) exceeds this |
| VT_FW_QC_P / _R | 0 (off) | deg | Quad-chute on pitch/roll limit |
| VT_FW_QC_HMAX | 0 | m | Quad-chute is only allowed below this height |

Related multicopter limits [S]:
- MPC_TILTMAX_AIR 45°, MPC_TILTMAX_LND 12°
- MPC_XY_VEL_MAX 12 m/s, MPC_Z_VEL_MAX_UP 3 m/s, MPC_Z_VEL_MAX_DN 1.5 m/s
- MPC_THR_MIN 0.12, MPC_THR_MAX 1.0
- MPC_XY_CRUISE 5 m/s [M], which is also the back-transition exit speed
- MPC_THR_XY_MARG 0.3 [M]

**Density scaling of transition times.** The minimum, open-loop and timeout times are multiplied by r^1.5, where r = ρ₀/ρ and ρ is clamped to 0.7–1.5 kg/m³. [S]

### 1.3 Tiltrotor state machine (exact logic, `tiltrotor.cpp` 1.15) [S]

```
MC_MODE --fw requested--> FRONT_P1
FRONT_P1:  tilt = max(tilt, TILT_MC + |TILT_TRANS-TILT_MC| * t/F_TRANS_DUR)   (only while tilt <= TILT_TRANS)
           mc_roll_w = mc_yaw_w = 1;  if airspeed >= ARSP_BLEND:
              mc_roll_w = 1 - (V-ARSP_BLEND)/(ARSP_TRANS-ARSP_BLEND)
           (no airspeed: fade on time between TRANS_MIN_TM and F_TR_OL_TM)
           thrust_transition = max(thrust, 0.25)             # FRONTTRANS_THR_MIN
           -> P2 when  [t > TRANS_MIN_TM && CAS >= ARSP_TRANS  (or t > F_TR_OL_TM w/o airspeed)]
                       && tilt >= TILT_TRANS
FRONT_P2:  tilt = clamp(TILT_TRANS + |TILT_FW-TILT_TRANS| * t2/TRANS_P2_DUR)
           mc_roll_w = mc_yaw_w = 0 ;  FW rate ctrl thrust initialised to thrust_transition
           -> FW_MODE when tilt >= TILT_FW
FW_MODE: rear (non-tilting) motors added to the stopped-motor mask; tilting motors = FW throttle
         throttle blended over 1.0 s after the switch (THROTTLE_BLENDING_DUR_S)
FW_MODE --mc requested--> BACK
BACK: t<0.5 s: MC throttle weight 1, FW throttle ramps to 0 (BACKTRANS_THROTTLE_DOWNRAMP 0.5 s)
      0.5 s .. 0.5+BT_TILT_DUR: tilt FW->MC linearly; MC roll/pitch/throttle weights = 0 (motors idle)
      after: roll/pitch weights 1, MC throttle weight ramps 0->1 over 0.5 s; yaw weight 1 throughout
      pitch_sp = backtransition decel integrator (sec. 1.5)
      -> MC_MODE when tilt <= TILT_MC+0.01 && (body-x groundspeed < MPC_XY_CRUISE || t > B_TRANS_DUR)
Any abort of P1/P2 -> MC_MODE immediately. Quad-chute -> MC_MODE.
```

- `_mc_pitch_weight` is never lowered in P1 or P2. Pitch stays on MC torque until FW mode.
- Output: MC torque × (w_roll, w_pitch, w_yaw) goes to the rotor allocator. FW torque goes to the surfaces (when not locked). `collective_tilt` and `collective_thrust` go to the allocator in `tiltrotor_extra_controls`. [S]
- **Rear-motor spin-down (1.15).** There is no explicit ramp. During transition the rear motors stay in the MC allocation. Because the allocation matrix is rebuilt with the tilted axes, the rear motors automatically take more of F_z as the fronts tilt. On entering FW they are put in `_stopped_motors_mask` and stop.
  - Older PX4 (≤1.12) ramped the rear motors linearly to idle over VT_TRANS_P2_DUR. [M]
  - **Sim recommendation:** ramp rear thrust weight 1→0 over P2 to avoid a 1-sample pitch kick.

### 1.4 Standard VTOL (quadplane) blending [S]
- One scalar `mc_weight` is used for all axes:
  - with airspeed: `mc_weight = 1 − (V − V_blend)/(V_trans − V_blend)` once V > V_blend and t > TRANS_MIN_TM;
  - without airspeed: `mc_weight = clamp(2·(1 − t/TRANS_MIN_TM))`.
- Torque out: τ_MC·w → rotors, τ_FW·(1−w) → surfaces. Vertical MC thrust is scaled by the throttle weight.
- Pusher: `pusher += VT_PSHER_SLEW·dt` up to VT_F_TRANS_THR, with dt clamped ≤ 0.05 s.
- Pitch setpoint in transition: `FW_PSP_OFF·(1 − mc_weight)`.
- Back transition: pusher is set to 0 (no reverse). MC weight ramps 0→1 over VT_B_TRANS_RAMP. Pitch comes from the decel integrator. Exit at body-x speed < MPC_XY_CRUISE, or t > VT_B_TRANS_DUR.

### 1.5 Back-transition pitch-up and hover forward thrust (`vtol_type.cpp`) [S]
- **Decel-to-pitch integrator:**
  ```
  dec_sp = 1.2·VT_B_DEC_MSS
  e = dec_sp + a_body_x
  I += VT_B_DEC_I·e·dt    (anti-windup at limits)
  θ_sp = clamp(I, 0, 0.3 rad)
  ```
  Pitch-up only, capped at 17.2°.
- **Forward thrust instead of nose-down pitch:** if the demanded pitch θ_sp < θ_min (VT_PITCH_MIN):
  ```
  F_fwd = clamp((sin θ_min − sin θ_sp)·VT_FWD_THRUST_SC, 0, 0.9)
  θ_sp  = max(θ_min, 0)
  ```
  This avoids the large wing download a nose-down hovering winged aircraft creates. It works in Altitude, Position and Auto only. For a tiltrotor, F_fwd is delivered by tilting the front rotors forward.
- **Quad-chute checks**, in order: min altitude, uncommanded descent, transition altitude loss (> VT_QC_T_ALT_LOSS), |pitch|, |roll|, transition timeout.

### 1.6 Tailsitter [S: `tailsitter.cpp/.h`]
- **Front:** rotate the attitude setpoint about the axis −x_body × (0,0,−1) at rate (π/2)/VT_F_TRANS_DUR. Stop rotating at 90° − FW_PSP_OFF.
  - Done when the MC-frame pitch ≤ −1.05 rad (−60°, i.e. nose 30° above the horizon) **and**, if airspeed is used, CAS ≥ VT_ARSP_TRANS.
- **Back:** start from the FW pitch, roll 0. Pitch up at (π/2)/VT_B_TRANS_DUR. Done at pitch ≥ −0.26 rad (−15°) or t > VT_B_TRANS_DUR.
- There are no weights; the controller switches. In FW mode the motors carry differential thrust (VT_FW_DIFTHR_*).

---

## 2. ArduPilot QuadPlane (Plane 4.x master) [S unless marked]

| Param | Default | Meaning |
|---|---|---|
| Q_TRANSITION_MS | 5000 ms (2000 for dual-motor tailsitters) | After airspeed ≥ AIRSPEED_MIN, the lift-motor throttle ramps linearly to 0 over this time (clamped 0.5–30 s) |
| Q_ASSIST_SPEED | 0 (must be set; −1 = assist only in transition) | VTOL motors assist below this airspeed |
| Q_ASSIST_ANGLE / _ALT / _DELAY | 30° / 0 / 0.5 s | Other assist triggers |
| Q_TRANS_DECEL | 2.0 m/s² (6 for dual-motor tailsitters) | Back-transition decel. Stopping distance = V²/(2·Q_TRANS_DECEL) [M for the formula] |
| Q_BACKTRANS_MS | 3000 ms | Pitch-limit ramp when entering VTOL position control |
| Q_TRANS_FAIL | 0 (off) | Max front-transition time, then TRANS_FAIL_ACT |
| Q_TRAN_PIT_MAX | 3° | Max pitch during transition |
| Q_FWD_THR_USE / _GAIN | 0 / 2.0 | Use forward motor/tilt instead of nose-down (PX4 equivalent: VT_FWD_THRUST) |
| Q_TILT_TYPE | 0 | 0 continuous, 1 binary, 2 vectored yaw, 3 bicopter |
| Q_TILT_RATE_UP / _DN | 40 °/s / 0 (=UP) | Tilt slew. The wiki calls ~15 °/s typical. After the transition completes, the remaining angle is covered at 90 °/s |
| Q_TILT_MAX | 45° | Tilt held while waiting for transition airspeed. Beyond it, FW control |
| Q_TILT_YAW_ANGLE | 0 | Extra tilt *past vertical* for vectored yaw (e.g. 110° servo travel gives 20) |
| Q_TILT_FIX_ANGLE / _GAIN | 0 / 0 | Use tilt for FW roll/pitch |
| Q_TAILSIT_ANGLE / _ANG_VT | 45° / 0 (=ANGLE) | Pitch at which control hands over (FW / VTOL) |
| Q_TAILSIT_RAT_FW / _RAT_VT | 50 / 50 °/s | Pitch-down / pitch-up rate in transition. Timeout = 1.5 × nominal |
| Q_TAILSIT_VHGAIN / VFGAIN / VHPOW | 0.5 / 0 / 2.5 | Thrust-vectoring gains |
| Q_TAILSIT_GSCMSK / GSCMIN / GSCMAX / DSKLD | 1 / 0.4 / 2 / 0 | Surface gain scaling (throttle, attitude, or disk theory) |
| Q_TAILSIT_MIN_VO | 0 | Minimum slipstream speed over surfaces, enforced by throttle |

**SLT transition (`SLT_Transition::update`)**
- AIRSPEED_WAIT: hold hover; wait for airspeed > AIRSPEED_MIN.
- TIMER: `throttle = last_throttle·(T−t)/T`, attitude throttle-mix = 0.5·scale.
- DONE: lift motors shut down.

**Tiltrotor**
- Tilt goes to Q_TILT_MAX while waiting for airspeed, then fully forward.
- In VTOL modes tilt can follow forward-acceleration demand: `tilt = min(atan(fwd_g_demand), Q_TILT_MAX)`.
- Thrust compensation: tilted motors are scaled by 1/cos(tilt) (capped at 0.98·90°). In `tilt_compensate_angle`, tilted-motor thrust blends toward its mean as tilt grows.

**Vectored yaw (tri-tilt)**
```
base   = zero_out + tilt·(level_out − zero_out)
zero_out = YAW_ANGLE/(90+YAW_ANGLE+FIX_ANGLE)
scale  = clamp((hover_thr/thr), 0.5, 2)·(yaw·cos(tilt) − roll·sin(tilt))
left   = base + scale·zero_out
right  = base − scale·zero_out
```
As tilt → forward, yaw authority from tilt fades and roll takes over that channel.

**Bicopter:** the yaw/pitch servo terms are scaled by cos(tilt·π/2).

**Tailsitter gain scaling, disk theory:**
```
U_e² = (thr/thr_hover)·DL·g/(½ρ) + U₀²
scale = clamp(U_e,hover²/U_e², GSCMIN, GSCMAX)
```
This is the slipstream-dynamic-pressure scaling the sim should use for any surface in prop wash.

---

## 3. Control allocation

### 3.1 PX4 effectiveness matrix (`ActuatorEffectivenessRotors/Tilts/TiltrotorVTOL`) [S]
- **Rows:** [L, M, N, F_x, F_y, F_z] (body FRD). **Columns:** actuators.
- **Rotor i** with thrust coefficient c_T (`CA_ROTORi_CT`, default 6.5 N [M]), moment ratio k_m (`CA_ROTORi_KM`, default 0.05 m, sign = spin direction [M]), position **r**ᵢ and axis **a**ᵢ:
  - torque rows: c_T(**r**ᵢ × **a**ᵢ) − c_T·k_m·**a**ᵢ
  - force rows: c_T·**a**ᵢ
- **Tilt:** **a**ᵢ = R(0, −δ, ψ_dir)·(0,0,−1) = (sin δ, 0, −cos δ) for ψ_dir = 0, with δ = lerp(MINA, MAXA, (c+1)/2). Defaults MINA = 0°, MAXA = 90° [M].
- **Tiltrotor specifics:**
  - With 3-D thrust disabled, F_x and F_y are zeroed and F_z = −c_T. The allocator sees only *collective* thrust plus torques; forward force is open-loop via the collective tilt.
  - The matrix is rebuilt when the tilt changes by more than 0.01. In the hover→FF phase the tilt used for allocation is capped at control 0 (45°) because F_z effectiveness → 0.
  - Yaw comes from differential tilt when `CA_SV_TLi_CT` ∈ {Yaw, Yaw+Pitch}; then rotor drag-torque yaw is disabled.
  - Tilt torque column = ±1 on yaw, sign from the rotated rotor y-position.
- **Normalization:**
  - roll/pitch columns scaled by sqrt(‖col‖²/(n_nonzero/2)); yaw by the column max; thrust by the mean |entry|;
  - entries below 1e-3 are zeroed;
  - mix = geninv(B) (Moore–Penrose).
- **Control surfaces:** effectiveness is constant (`CA_SV_CSi_TRQ_R/P/Y`). The *airspeed* dependence sits in the FW rate controller: PI output × (V_trim/V)², feed-forward × (V_trim/V) (sec. 5).

### 3.2 PX4 sequential desaturation (`ControlAllocationSequentialDesaturation.cpp`) [S]
```
u = u_trim + M·(c − c_trim)                      # pseudo-inverse mix, yaw excluded first
gain(vec) = k_min + k_max   over i with |vec_i| ≥ 0.2, k = (limit_i − u_i)/vec_i
desat(vec): u += g·vec ;  u += 0.5·gain(vec)·vec   # second half-step reduces overshoot
Airmode off (default): desat(thrust_z, increase_only=False, but only decrease allowed),
                       desat(roll), desat(pitch), then mixYaw()
mixYaw: u += M_yaw·c_yaw ; temporarily u_max += 0.15·(u_max−u_min); desat(yaw);
        restore u_max; desat(thrust_z, decrease only)
MC_AIRMODE=1 (RP): thrust may increase or decrease; =2 (RPY): yaw included in the airmode desat
```
Result: roll/pitch have priority over yaw; thrust is sacrificed (lowered) before attitude. Use this for a "PX4-faithful" mode.

### 3.3 Recommended sim allocator: effectiveness update + WLS (Härkegård 2002)

> Correction (current code): the WLS allocator is implemented, but the weights are ordered (Fx, Fy, Fz, L, M, N): multicopter [0, 0, 10, 100, 100, 5], transition [6, 0, 10, 100, 100, 5], FW [3, 0, 0, 100, 100, 20]. Tailsitter and back-transition variants differ; see `src/control/controller.js`.

**Effectiveness update every control step**, linearized about the current state x and actuator state u₀:

- **Rotor i, normalized thrust command u ∈ [0,1].** Use T = u·T_max(V_axial) from the BEM table:
  - force column: T_max·**a**ᵢ(δ)
  - torque column: T_max·(**r**ᵢ × **a**ᵢ − sᵢk_Q**a**ᵢ), with k_Q = Q/T ≈ 0.02–0.03 m for 15–18" props [C]
- **Tilt servo j:**
  - ∂**F**/∂δ = Tᵢ·(cos δ, 0, sin δ)
  - ∂**M**/∂δ = **r**ᵢ × ∂**F**/∂δ − sᵢk_QTᵢ·(cos δ, 0, sin δ)
  - These scale with the *current* thrust Tᵢ, so the allocation must be incremental: solve for Δu.
- **Surface k:**
  - ∂**M**/∂δ_k = q̄_eff·S·(b·C_lδ, c̄·C_mδ, b·C_nδ)
  - q̄_eff = ½ρV_a² + η_wash·½ρ·(2Tᵢ/(ρA_disk)) for the immersed span fraction η_wash. Far-wake momentum gives V_slip² = V² + 2T/(ρA).

**Worked example**, 2+2 MAIN in hover (T = W/4 = 23.3 N, rotor columns per N, tilt columns per rad) [C]:

| row | T1 FL | T2 FR | T3 RL | T4 RR | δ_L | δ_R |
|---|---|---|---|---|---|---|
| L | 0.40 | −0.40 | 0.40 | −0.40 | −0.63 | 0.63 |
| M | 0.47 | 0.47 | −0.52 | −0.52 | −1.40 | −1.40 |
| N | 0.027 | −0.027 | −0.027 | 0.027 | **9.32** | **−9.32** |
| F_x | 0 | 0 | 0 | 0 | 23.3 | 23.3 |
| F_z | −1 | −1 | −1 | −1 | 0 | 0 |

- Differential tilt gives **~350× more yaw moment per unit** than drag torque.
- At δ = 40°, the front-rotor thrust columns gain N = ±0.28 (roll→yaw coupling) and F_x = 0.64. The tilt columns gain F_z = +15.0 N/rad.

**WLS problem:**

  min_u ‖W_u(u − u_d)‖² + γ‖W_v(B·u − ν)‖²   s.t. u_min ≤ u ≤ u_max

**Active-set solver** (Härkegård 2002, IEEE CDC; QCAT `wls_alloc`; Paparazzi `math/wls/wls_alloc.c`) [S]:
```
function WLS(B, ν, umin, umax, Wv, Wu, ud, γ, u0, W0, imax=100):
  A = [ √γ·Wv·B ;  Wu ]            # (k+m)×m      (Paparazzi uses gamma_sq·Wv·B literally)
  b = [ √γ·Wv·ν ;  Wu·ud ]
  u = clamp(u0, umin, umax);  W = W0      # W_i ∈ {−1 at min, 0 free, +1 at max}; warm-start from last step
  d = b − A·u
  repeat imax times:
     F = {i : W_i = 0}
     p_F = argmin ‖A[:,F]·p − d‖        # QR (or Cholesky of A_FᵀA_F), p_i = 0 for i ∉ F
     if umin_F ≤ u_F + p_F ≤ umax_F:    # full step feasible
        u_F += p_F ;  d −= A[:,F]·p_F
        λ = W ∘ (Aᵀ·d)                  # Lagrange multipliers of active bounds
        if all λ_i ≥ −ε: return u        # optimal (KKT satisfied)
        free the bound with most negative λ  (Paparazzi frees all negative ones)
     else:
        α = min_{i∈F, violating} (bound_i − u_i)/p_i ,  bound = umax if p_i>0 else umin
        u_F += α·p_F ;  d −= α·A[:,F]·p_F
        W_j = sign(p_j) for the blocking index j
  return u        # still feasible if not converged
```

**Incremental (INDI) form:** solve for Δu with:
- Δu_min = max(u_min − u₀, −ρ_rate·dt)
- Δu_max = min(u_max − u₀, ρ_rate·dt)
- Δu_d = u_d − u₀

It typically converges in 1–5 iterations for m ≤ 10; use float64 in JS.

**Choosing weights:**
- **Priority (W_v):** Paparazzi `stabilization_indi.c` defaults are W_v = diag(1000, 1000, 1, 100) for (roll, pitch, yaw, thrust), W_u = 1, γ ("gamma_sq") = 10 000. The `wls_alloc` default is gamma_sq = 100 000; QCAT's default is γ = 1e6 [S].
- Smeur, Höppener, De Wagter (IMAV 2017) give the priority order roll = pitch > thrust > yaw [S].
- **Rule [M]:** pick γ so that γ·min(W_v)²·σ_min(B)² ≥ 10²–10⁴·max(W_u)². The secondary (effort) term then cannot degrade a feasible primary objective by more than ~1%. Ratios between priority levels of 10–1000 give near-lexicographic behaviour.
- **Hybrid-specific secondary objective (u_d, W_u):**
  - u_d(rear lift motors) = 0 with W_u growing with airspeed, so they spin down when the wing and surfaces can take over.
  - u_d(tilt) = scheduled tilt δ_sched(V) (sec. 6).
  - u_d(surfaces) = 0 with small W_u (surfaces are "free" in energy).
  - u_d(front-motor thrust) = trim.

  This yields energy-optimal, continuous blending without hard-coded weights, which is the Smeur/Paparazzi hybrid approach.
- For a PX4-faithful comparison mode, keep the PX4 weight-blend plus pseudo-inverse plus sequential desaturation.

---

## 4. Multicopter cascade, gain selection, INDI

### 4.1 PX4 MC cascade [S]
- **Position:** v_sp = K_p·(p_sp − p) + v_ff.
  - MPC_XY_P 0.95, MPC_Z_P 1.0 (1/s)
  - |v_xy| ≤ 12 m/s; v_z within [−3, +1.5] m/s
- **Velocity PID → acceleration:**
  - MPC_XY_VEL_P_ACC 1.8, I 0.4, D 0.2
  - MPC_Z_VEL_P_ACC 4.0, I 2.0, D 0
  - vertical integrator clamped to ±g; horizontal anti-windup by tracking (gain 2/K_v)
- **Acceleration → attitude and thrust:**
  - **z**_b = normalize(−a_x, −a_y, g); tilt limited to MPC_TILTMAX_AIR
  - T_z = a_z·(T_hover/g) − T_hover; collective = T_z/cos(tilt)
  - |T| ≥ 1e-3 so attitude stays defined
  - vertical thrust has priority; horizontal thrust ≤ √(T_max² − T_z²), with MPC_THR_XY_MARG reserve
- **Attitude (quaternion P):**
  - q_red = shortest rotation aligning **z**_b with **z**_sp (roll/pitch only)
  - mix in the yaw rotation scaled by MC_YAW_WEIGHT = 0.4
  - q_e = q⁻¹·q_d, e = 2·sign(q_e,w)·q_e,vec
  - ω_sp = K_att ∘ e + yaw-rate ff·(q⁻¹ẑ_world)
  - MC_ROLL_P = MC_PITCH_P = 6.5, MC_YAW_P = 2.8. The yaw gain is divided internally by the yaw weight, so the effective yaw gain stays 2.8
  - limits: MC_ROLL/PITCHRATE_MAX 220 °/s, MC_YAWRATE_MAX 200 °/s
- **Rate (K-PID, parallel):**
  - u = K·(P·e + I∫e + D·ė_meas), output = normalized torque
  - MC_ROLLRATE_P/I/D = 0.15/0.2/0.003, K = 1; pitch the same; yaw P/I = 0.2/0.1; integrator limit 0.3
- **Loop rates [M]:** rate at gyro rate (IMU_GYRO_RATEMAX 400 Hz default); attitude ~250 Hz; position ~50–100 Hz; FW attitude 250 Hz; TECS/NPFG ~50 Hz.

### 4.2 Model-based ("bandwidth") gain selection for the sim [C/M]
Plant per axis: angular acceleration = (τ_max/I)·u, with motor lag 1/(τ_m s + 1) and sample/ESC delay T_d.

| Loop | Design rule | Sky3 (5–15 kg) typical | Gain formula |
|---|---|---|---|
| Rate | ω_r ≈ tan(90° − PM − ω_rT_d)/τ_m; for PM 60° and no delay, ω_r = 0.577/τ_m | τ_m 0.03/0.05/0.08 s → ω_r 19/12/7 rad/s; use **8–15 rad/s** | P = ω_r·I/τ_max (normalized); I = P·ω_r/4…/8; D = P/(3ω_r) or 0 |
| Attitude | ω_a = ω_r/3…4 | **3–5 rad/s** (PX4 default 6.5 assumes a ~20+ rad/s rate loop) | K_att = ω_a [1/s] |
| Velocity | ω_v = ω_a/3…4 | **1–1.8 rad/s** | K_v = ω_v [1/s], K_vi = ω_v²/4…/2 |
| Position | ω_p = ω_v/2…3 | **0.5–0.9 rad/s** | K_p = ω_p |
| FW rate | 8–15 rad/s at V_trim, then airspeed-scaled | | |
| FW attitude | FW_R_TC = FW_P_TC = 0.4 s [M] → 2.5 rad/s | | |
| TECS | FW_T_ALT_TC = FW_T_TAS_TC = 5 s [S] → 0.2 rad/s | | |
| NPFG | period 10 s, damping 0.7 [S] → ω = 0.63 rad/s | | |

**Actuator models [M/C]:**
- 15–18" props on 6S–12S: first-order τ_m = 0.04–0.10 s for thrust; spin-down slower than spin-up unless the ESC brakes.
- Hobby/industrial surface servos: 0.08–0.15 s/60° (400–750 °/s no-load), bandwidth ~8–15 Hz. Model as 2nd order, ω_n ≈ 60 rad/s, ζ = 0.7, plus a rate limit.
- Tilt servos (geared, loaded): 60–120 °/s in practice. PX4 implies 90 °/s (VT_BT_TILT_DUR = 1 s); ArduPilot defaults to 40 °/s, wiki "typical" 15 °/s. Use **rate limit 60 °/s, ω_n 15–20 rad/s**.

### 4.3 INDI for hybrids (Smeur 2016 JGCD; Smeur, Höppener, De Wagter IMAV 2017; Smeur 2018 PhD thesis; Smeur, Bronz, de Croon JGCD 43(2) 2020) [S/M]

> Correction (current code): INDI + WLS is the only inner loop; there is no PID option. Feedback is filtered with 2nd-order Butterworth filters at 10 Hz (moment channels) and 3 Hz (force channels) (`indiCutoffHz`, `indiForceCutoffHz`).
- **Law:** Δu = WLS(G(x), ν − Ω̇_f), then u = u_f + Δu.
  - ν = K_ω(ω_ref − ω) (+ feed-forward); ω_ref = K_η·e_att.
  - Ω̇_f = filtered angular acceleration from differentiated gyro.
  - u_f = actuator state passed through the **same** filter (2nd-order Butterworth, cutoff ~5–25 Hz [M]).
  - Paparazzi: actuator model `1 − exp(−ω_act·dt)`; rate-feedback filters 20 Hz [S].
  - G = G₁ (control effectiveness) + G₂ (rotor-inertia yaw term ∝ Δω̇_rotor).
- **Why it fits hybrids:** it needs only G, not the aerodynamic moment model. Unmodeled wing moments in transition show up in Ω̇_f and are rejected.
  - Outer-loop INDI (acceleration control) with a lift model let the tailsitter transition **implicitly**, with no scheduled maneuver, and fly in the stall region (Smeur thesis).
  - Adaptive G (LMS, μ₁ ≈ 1e-5, μ₂ = 0.002, bounded within ×2 of the initial values) is optional [S].
- **Sim suggestion:** implement PX4-like PID as the default and INDI+WLS as an "advanced" option. INDI requires synchronized filtering and a correct actuator-state estimate.

---

## 5. Fixed-wing control

**TECS** (PX4 `TECS.cpp`) [S]
- Energy rates:
  - SPE rate = g·ḣ, SKE rate = V·V̇
  - STE rate = SPE + SKE (+ k·(n − 1) turn compensation)
  - SEB rate = w_spe·SPE − w_ske·SKE, with w_spe = clamp(2 − w, 0, 1), w_ske = clamp(w, 0, 1), w = FW_T_SPDWEIGHT = 1
- References:
  - ḣ_sp = K_h(h_sp − h) + 0.3·ḣ_ref (FW_T_HRATE_FF), with K_h = 1/FW_T_ALT_TC (5 s)
  - V̇_sp = (V_sp − V)/FW_T_TAS_TC (5 s), limited to ±0.5·STE_max/V
  - STE limits: [−g·sink_min, +g·climb_max]
- **Throttle:**
  ```
  δ_T = δ_trim + STE_sp·(δ_max − δ_trim)/STE_max   (or the below-trim slope)
        + K_d·e_STE/(STE_max − STE_min)
        + ∫K_i·e_STE
  ```
  FW_T_THR_DAMPING = 0.05, FW_T_THR_INTEG = 0.02; STE estimate filtered with τ = 0.4 s; roll-to-throttle ff 15.
- **Pitch:** θ_sp = (SEB_sp·k_ff + K_θ·e_SEB)/(V·g) + ∫(K_iθ·e_SEB/(V·g)).
  - FW_T_PTCH_DAMP = 0.1, FW_T_I_GAIN_PIT = 0.1
  - pitch slew ≤ FW_T_VERT_ACC (7 m/s²)/V per second
  - θ limits ±30°
- **Underspeed protection:** blends to full throttle and pure speed weighting (w → 2).
- Defaults: FW_T_SINK_MAX 5 m/s, FW_T_CLMB_R_SP 3 m/s, FW_T_SINK_R_SP 2 m/s.

**Lateral guidance**
- **L1 (simpler, adequate):** a_cmd = 2V²·sin η / L₁, with L₁ = (1/π)·ζ·T_L1·V. Use T_L1 = 20 s and ζ = 0.75 (PX4 legacy FW_L1_PERIOD/DAMPING [M]). φ_sp = atan(a_cmd/g), limited to FW_R_LIM 50°.
- **NPFG (current PX4):** period 10 s, damping 0.7, roll τ 0.5 s, roll slew 90 °/s [S]. It adds wind-aware bearing feasibility for strong wind (wind > airspeed).

**Coordinated turn and airspeed scaling** [S]
- Turn: r_sp = (g/V)·sin φ·cos θ (PX4: 2g(q₀q₁ + q₂q₃)/V); pitch-rate ff q_ff = (g/V)·sin φ·tan φ·cos θ.
- FW attitude: P on error → rate setpoint (gain 1/FW_*_TC). Rate loop: PI + FF.
- Airspeed scaling: δ = (V_trim/V)²·δ_PI + (V_trim/V)·δ_FF, with V clamped to [V_stall, V_max] (FW_ARSP_SCALE_EN).

---

## 6. Transition physics and strategies

### 6.1 Transition corridor
Level-flight trim at tilt δ (from vertical), fuselage pitch θ = α, rotor thrust T_f (tilting) and T_r (fixed):

- T_f·sin(δ + θ) + T_r·sin θ = D(α, V) + m·a_x
- T_f·cos(δ + θ) + T_r·cos θ + L(α, V) = W
- ΣM_y(T_f, T_r, δ, α, δ_e) = 0

**Boundaries:**
- **Low-speed:** wing stall. For each δ, the minimum V at which (W − T_vert,max) can be lifted with α ≤ α_stall.
- **High-speed:** power, or α → zero-lift/negative (download) when the rotors are still too vertical.
- **Tilt-wing extra:** tilt-actuator torque.

XV-15 analyses: the max-speed boundary is power-limited at all tilts, the min-speed boundary mostly stall (Aeronautical Journal, "Interaction effects on the conversion corridor of tiltrotor aircraft") [S]. Trim corridors are optimistic; dynamic corridors use (δ, V, α) (Drones 9(6):432, 2025) [S].

**Corridor centre-line schedule for the sim [C]:**
- δ_sched(V) = atan2(D + m·a_x, W − L(α_t, V)).
- It reaches 90° at V ≈ V_s·√(C_Lmax/C_L(α_t)).
- For Sky3 with α_t = 8°:

| V (m/s) | L/W | δ at a_x = 0 | δ at a_x = 2 m/s² | T/W at a_x = 2 |
|---|---|---|---|---|
| 0 | 0 | 0° | 12° | 1.02 |
| 8 | 0.30 | 3° | 19° | 0.74 |
| 10 | 0.47 | 5° | 26° | 0.59 |
| 12 | 0.68 | 13° | 41° | 0.43 |
| 13 | 0.79 | 23° | 54° | 0.36 |
| 14 | 0.92 | 51° | 75° | 0.31 |
| 15 | 1.06 | 90° | 90° | 0.32 |

**Implications:**
1. Most of the tilt happens in the last 2–3 m/s before wing-borne speed. A time-linear tilt ramp (PX4 P1) front-loads tilt and needs the rear motors to hold altitude.
2. α_t of 6–8° saves ~1.5 m/s of transition speed versus 4°.
3. PX4's 36° (VT_TILT_TRANS = 0.4) holds until V_trans, then 0.5 s to 90°. This matches the corridor if V_trans ≥ 1.1·V_s.

**Recommended Sky3 defaults [C]:**
- VT_ARSP_BLEND 11 m/s, VT_ARSP_TRANS 15 m/s (≈1.15 V_s)
- VT_TILT_TRANS 0.45, VT_F_TRANS_DUR 3 s, VT_TRANS_P2_DUR 0.8 s, VT_TRANS_MIN_TM 2 s

### 6.2 Front transition: typical numbers
- **Acceleration:** 2–3 m/s². 0→15 m/s takes 5–7.5 s and 37–56 m [C].
  - PX4 guide: a transition should complete within 50–100 m, and V_trans should be "comfortably above stall" [S].
  - A small PX4 quadplane flight test completed at 11.9 m/s airspeed (SSRN 7070741) [S].
- **Altitude:** hold within ±2–5 m [M]. PX4 quad-chutes at 20 m loss.
- **Peak power:** at the start (hover + acceleration). For tiltrotors, a second peak can occur in P1 if the tilt outruns airspeed: thrust is lost before lift is gained (MDPI Drones 7(9):580 notes over-fast tilt) [S].
- **Tailsitter:** pitch-down at 50 °/s (ArduPilot) or (π/2)/5 s (PX4 default); handover at 45° (ArduPilot) or 60° from vertical (PX4).

### 6.3 Back transition strategies

| Strategy | Mechanism | Typical decel | Notes |
|---|---|---|---|
| Glide + pitch-up (PX4/ArduPilot default) | cut cruise thrust, tilt up / spool MC, θ up to 17° (PX4 cap 0.3 rad) | 1.5–3 m/s² (VT_B_DEC_MSS 2, Q_TRANS_DECEL 2) | Natural drag decel at cruise is only g/(L/D) = 0.8 m/s² for Sky3 (L/D 12.5) [C]. Pitch-up is needed. Balloons if lift is not shed |
| Reverse tilt (tiltrotor) | tilt past vertical (δ < 0, −10…−20°) | 2–4 m/s² | Servo range must allow it. Research extends reverse tilt to 120° nacelle with dynamic constraints (CJA 2025) [S] |
| Airbrake / flare | high-α wing drag, spoilers | 3–5 m/s² | Stall and roll-off risk. Tilt-wing backward transition at constant altitude needs stall or flaps/high-drag devices (Oxford, arXiv 2302.04361) [S] |
| Reverse-thrust pusher | ESC reversal | 2–4 m/s² | Not in PX4 standard VTOL (pusher set to 0) |

- **Distance and time:** s = V²/(2a), t = V/a. From 17 m/s at 2 m/s²: 72 m, 8.5 s. From 20 m/s: 100 m, 10 s [C].
- **Exit:** body-x speed < MPC_XY_CRUISE (5 m/s), then MC position hold.

### 6.4 Configuration-specific transition notes
- **Tilt-wing (GL-10, Vahana)** [S]:
  - Wing α_w = i_w + θ − γ. The slipstream lowers the effective α:
    - α_eff = atan(V·sin α_w / (V·cos α_w + k·v_i)), with k ≈ 1–2 depending on distance behind the disc.
  - GL-10 corridor: lower limit = wing-borne stall speed, upper = tilt-actuator torque (designed with 50% margin; exceeded on 2 flights). In the cruise saddle, V > 21.3 m/s is safe (NASA TM-2017-219643).
  - Vahana scheduled wing tilt with airspeed in 5 m/s steps up to 50 m/s. At about 1/3 tilt the wing produces significant drag and stalls outboard of the slipstream (Aerospace America).
  - Minimum-energy transitions fly near stall, and avoiding stall costs little energy (Chauhan & Martins 2020). Constant-altitude forward transition was infeasible under AoA bounds, needing ~30 m of climb (Doff-Sotta et al.).
- **Tailsitter (Wingtra, Cyclone)** [S/M]:
  - Wingtra climbs vertically to a set transition height (reference 20 m) before pitching over.
  - Cyclone and the TU Delft tailsitters use INDI acceleration control, with transition emergent from it.
  - Back transitions balloon (climb 5–20 m [M]) unless thrust is cut as pitch passes ~45°.
  - A 2024 analysis found a bifurcation in tailsitter equilibrium pitch near 24 m/s (arXiv 2412.06197) [S].
- **Osprey / bicopter, no cyclic** [C]:
  - Thrust axis **a** = (sin δ, 0, −cos δ), hub at (x_h, ±y_h, z_h), z_h < 0 above the CG:
    - pitch moment M = T·(z_h·sin δ + x_h·cos δ)·2 per pair
    - ∂M/∂δ = 2T·(z_h·cos δ − x_h·sin δ), i.e. ≈ 2T·z_h at hover
  - With the hub h = 0.10–0.15 m above the CG and T = W/2, collective nacelle tilt of ±10° gives ±2T·h·0.17 = **±3.5 N·m for Sky3**. That is adequate but **coupled to F_x = 2T·δ** (pitching ⇒ translating, like cyclic). Put the CG slightly *below* the rotor plane, with x_h ≈ x_cg.
  - Yaw = differential tilt: N = y_h·(F_xL − F_xR) ≈ 2y_h·T·δ_y·cos δ₀.
  - Roll = differential thrust: L = y_h·cos δ₀·(T_L − T_R).
  - V-22 uses cyclic. Small bicopters (V-Coptr Falcon) use servo-geared nacelle tilt for pitch and yaw and differential thrust for roll [S, secondary source].
  - A bicopter pitch controller reached 0→15° with no steady-state error in 1.19 s (IEEE 9617535) [S].
  - Expect weak, slow pitch authority. Use the gust metric in section 7.
- **Tri-tilt yaw:**
  - Option A (ArduPilot Q_TILT_TYPE = 2; Freeman/Nimbus/Heewing): front motors tilt differentially. N = y_f·T_f·(sin δ_L − sin δ_R). Q_TILT_YAW_ANGLE = travel past vertical (~10–20°). The rear motor's reaction torque is trimmed by a differential-tilt bias.
  - Option B (classic tricopter): rear motor tilts sideways. N = −x_r·T_r·sin δ_r, plus a roll coupling from the reaction torque.
  - PX4: `CA_SV_TLi_CT` = Yaw.
- **Quad tilt (Wingcopter-style):** all four rotors tilt. There are no stopped rotors, so all 4 must be efficient in cruise. Differential front/rear tilt gives yaw and pitch trim; the allocator matrix includes all 4 tilt columns.

---

## 7. Hover gust and disturbance rejection

**Station-keeping tilt:** tan θ = D/(W ± ΔL), D = ½ρV_w²·C_DA.

For Sky3 [C]:

| Case | C_DA (m²) | D at 6.5 m/s | D at 10 m/s | tilt at 10 m/s |
|---|---|---|---|---|
| Nose into wind (wing edge-on + fuselage) | 0.035 | 0.9 N | 2.1 N | 1.3° |
| Side wind (fuselage + fins + booms) | 0.16 | 4.1 N | 9.8 N | 6.0° |

**The hard part is not tilt.** It is the **wing**:
- At 10 m/s headwind, α = 0 already gives L = 0.16 W.
- A ±2 m/s vertical gust changes α by 11° and lift by **±44% W** (0.28 W at 6.5 m/s).
- Thrust must cover W·(1 + 0.44) with control reserve, and also be able to drop to ~0.5 W. The requirement T/W ≥ 1.8 covers the first.
- **Weathervane** nose-into-wind. PX4 WV_ROLL_MIN 1°, WV_YRATE_MAX 90 °/s; yaw rate ∝ WV_GAIN·roll setpoint [M].
- Use **forward thrust/tilt instead of nose-down pitch** (VT_FWD_THRUST_EN; Q_FWD_THR_USE).

**Yaw is the critical axis for quadplanes** [C]:
- 10 m/s side wind on the fin (S_v = 0.064 m², l_v = 1.0 m, C_D 1.2): ~4.7 N·m (2.0 N·m at 6.5 m/s).
- Drag-torque yaw with ±30% differential thrust (k_Q = 0.027 m) is only **0.75 N·m**. Remedies: tilt the lift motors 3–5° [M], or weathervane.
- 2-rotor differential tilt gives 1.6 / 3.2 / 4.8 N·m at 5 / 10 / 15° (front pair, y = 0.40 m) [C]. This is a strong argument for tilt-rotor presets 1, 4 and 7.
- 2+2 pitch authority (±40% ΔT): 18.5 N·m; roll: 14.9 N·m [C].

**Disturbance models for verification:**
- Dryden per MIL-F-8785C, low altitude (h in ft): L_w = h; L_u = L_v = h/(0.177 + 0.000823h)^1.2; σ_w = 0.1·W₂₀; σ_u/σ_w = 1/(0.177 + 0.000823h)^0.4 [M]. For SKY3-001/008, set the mean wind to 6.5 m/s, σ ≈ 1–1.5 m/s, and add discrete gusts to a 10 m/s total.
- Discrete gust: v = (V_m/2)·(1 − cos(πx/d_m)). Sweep d_m so the rise time spans 0.3–3 s, to excite the attitude and velocity loops.

**Verification metrics for the sim to report:**
1. **Control-authority ratio** per axis: CAR = M_avail/M_req, with M_req = gust moment + I·ω̇ for the commanded step. Pass at ≥ 1.5 at 10 m/s (SKY3-009). Compute M_avail from the attainable moment set of B under current limits.
2. **Saturation:** time fraction with any actuator saturated < 5%, and no saturation > 0.5 s, in 10 m/s gust runs.
3. **Hover hold** in 6.5 m/s + turbulence: horizontal 2σ < 1.5 m, altitude 2σ < 0.5 m, attitude error < 5°, yaw error < 10° [M targets].
4. **Thrust headroom:** hover throttle ≤ 0.55–0.6 (needed for T/W ≥ 1.8 after battery sag); peak per-motor throttle < 0.9 in gust runs.
5. **Transition:**
   - duration, distance, altitude deviation (target ±3 m, fail at 20 m per PX4 QC)
   - minimum stall margin α_stall − α_max ≥ 2°
   - peak electrical power and energy (Wh) per transition
   - airspeed at FW switch ≥ 1.1·V_s
6. **Back transition:** decel achieved versus VT_B_DEC_MSS, balloon height, position error at exit.
7. **Linear margins** at the rate-loop break point: gain margin ≥ 6 dB, phase margin ≥ 45° (MC), checked against motor τ_m and delay.
8. **Touchdown:** vertical speed ≤ 1.5 m/s (SKY3-020) with a 1 m/s gust.

---

## 8. Compact default parameter set for the sim (MAIN 2+2, Sky3 class) [C/M]

> Correction (current code): these are research-stage suggestions. The code runs physics at 500 Hz and the whole controller at 250 Hz; the roll limit is 30°; the guidance period is 15 s; presets set tilt slew, transition speeds and bandwidths (`src/vehicle/presets.js`, `src/control/vtol.js`). Aborts use an attitude/rate quad-chute and a 15 m altitude-loss limit.

| Group | Values |
|---|---|
| Speeds | V_s 13 m/s; FW_AIRSPD_MIN 14, TRIM 17, MAX 25; VT_ARSP_BLEND 11; VT_ARSP_TRANS 15 |
| Tilt | MINA 0° (−10° for reverse-tilt option), MAXA 90°; VT_TILT_TRANS 0.45; F_TRANS_DUR 3 s; P2 0.8 s; BT_TILT_DUR 1.5 s; slew 60 °/s |
| Transition timing | TRANS_MIN_TM 2 s; F_TR_OL_TM 6 s; TIMEOUT 15 s; QC_T_ALT_LOSS 20 m |
| Back transition | VT_B_TRANS_DUR 10 s; B_DEC_MSS 2.0; B_DEC_I 0.1; pitch cap 0.3 rad; exit 5 m/s |
| MC gains | rate P = ω_r·I/τ_max with ω_r 12 rad/s; K_att 4; K_v 1.5 (I 0.4); K_p 0.8; tilt max 35° |
| FW gains | rate ω 10 rad/s @ V_trim; R/P τ 0.4 s; TECS τ 5 s; L1 period 20 s, ζ 0.75; roll limit 45° |
| Allocator | WLS: W_v = (1000, 1000, 1, 100, 100) for (L, M, N, F_z, F_x); γ = 1e4; W_u = 1 (rear motors 1 + 10·max(0, (V − V_blend)/(V_trans − V_blend))) |
| Actuators | τ_m 0.06 s; surface servo ω_n 60 rad/s, 500 °/s; tilt servo ω_n 18 rad/s, 60 °/s |
| Rates | physics 1000 Hz (RK4 at 500 Hz is OK); rate loop 250–400 Hz; attitude 250 Hz; position/TECS/guidance 50 Hz |

---

## Sources
- PX4 source (release/1.15, read in this session):
  - `src/modules/vtol_att_control/{vtol_att_control_params.c, standard_params.c, tiltrotor_params.c, tiltrotor.cpp, standard.cpp, tailsitter.cpp, tailsitter.h, vtol_type.cpp}`
  - `control_allocator/ActuatorEffectiveness/{ActuatorEffectivenessTiltrotorVTOL, ActuatorEffectivenessRotors, ActuatorEffectivenessTilts}.cpp`
  - `control_allocator/ControlAllocation/{ControlAllocationPseudoInverse, ControlAllocationSequentialDesaturation}.cpp`
  - `fw_rate_control/FixedwingRateControl.cpp`, `fw_pos_control/fw_path_navigation_params.c`, `lib/tecs/TECS.cpp`
  - `mc_att_control/{AttitudeControl/AttitudeControl.cpp, mc_att_control_params.c}`, `mc_rate_control/mc_rate_control_params.c`
  - `mc_pos_control/{PositionControl/PositionControl.cpp, multicopter_position_control_gain_params.c, multicopter_position_control_limits_params.c}`
  - `flight_mode_manager/tasks/Transition/FlightTaskTransition.cpp`
  - All at https://github.com/PX4/PX4-Autopilot/tree/release/1.15. `tiltrotor_params.c` was also checked on release/1.16.
- PX4 docs (GitHub source): `docs/en/flight_stack/controller_diagrams.md`, `docs/en/config_vtol/vtol_back_transition_tuning.md`. PX4 QuadPlane guide (50–100 m transition): https://docs.px4.io/main/en/config_vtol/vtol_quad_configuration
- ArduPilot source: `ArduPlane/{quadplane.cpp, tiltrotor.cpp, tailsitter.cpp}` at https://github.com/ArduPilot/ardupilot. Wiki source: `plane/source/docs/guide-tilt-rotor.rst` at https://github.com/ArduPilot/ardupilot_wiki
- Paparazzi: `sw/airborne/math/wls/wls_alloc.c`, `firmwares/rotorcraft/stabilization/stabilization_indi.c` at https://github.com/paparazzi/paparazzi
- Härkegård, O., "Efficient active set algorithms for solving constrained least squares problems in aircraft control allocation," IEEE CDC 2002. QCAT: http://research.harkegard.se/qcat/qcat/wls_alloc.html
- Smeur, Höppener, De Wagter, "Prioritized Control Allocation for Quadrotors Subject to Saturation," IMAV 2017: https://repository.tudelft.nl/file/File_15d75891-ef9a-4639-bf15-78300ea76577
- Smeur, Chu, de Croon, "Adaptive INDI for attitude control of MAVs," JGCD 2016. Smeur, "Incremental Control of Hybrid Micro Air Vehicles," PhD TU Delft 2018. Smeur, Bronz, de Croon, JGCD 43(2):274–287, 2020, doi:10.2514/1.G004520
- Conversion corridor: Aeronautical Journal, "Interaction effects on the conversion corridor of tiltrotor aircraft" (Cambridge Core). Drones 9(6):432 (2025). Drones 7(9):580 (2023). Chinese J. Aeronautics S1000936125005047 (2025).
- NASA GL-10: TM-2017-219643, https://ntrs.nasa.gov/api/citations/20170007194/downloads/20170007194.pdf
- Vahana / tilt-wing: Chauhan & Martins 2020, https://websites.umich.edu/~mdolaboratory/pdf/Chauhan2020b.pdf. Doff-Sotta et al., arXiv 2109.14118 and arXiv 2302.04361. Aerospace America, "For Vahana, a study in coping with complexity."
- Tailsitter: Wingtra knowledge base, https://knowledge.wingtra.com/en/flight-modes-and-in-flight-interactions. arXiv 2412.06197.
- Bicopter: IEEE 9617535. V-Coptr description at https://droneworld.home.blog/2020/01/24/zero-zero-v-coptr-falcon-new-bi-copter-technology/ (secondary source).
- Quadplane flight test: SSRN 7070741.
