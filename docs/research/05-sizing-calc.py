#!/usr/bin/env python3
"""
Sky 3-1 first-pass conceptual sizing + preset generator (companion to 05-sizing-presets.md).

Pure python (no numpy needed). Run:  python3 05-sizing-calc.py  [--json out.json]

Conventions: FRD body axes, origin at wing-root quarter-chord (x fwd, y right, z down), SI units.
All component numbers are tagged in 05-sizing-presets.md as [S] sourced or [M] memory/estimate.
"""
import math, json, sys

g = 9.80665
RHO_ISA = 1.225          # kg/m^3, 15 C sea level
RHO_HOT = 1.127          # 40 C sea level (SKY3-008 hot day)
NU = 1.46e-5             # m^2/s kinematic viscosity, 15 C

# ---------------------------------------------------------------- battery cell
CELL = dict(name="Molicel INR-21700-P45B", m=0.070, Ah=4.5, Vnom=3.6, Vmax=4.2, Vmin=2.5,
            Wh=16.2, Imax=45.0, R=0.015)          # R = DCR(10 s) upper bound [S]
PACK_OVH = 1.10      # nickel strip, wrap, leads, XT90, harness (+10 % on cell mass) [M]
USABLE = 0.88        # usable fraction of nominal Wh at 20 C, ~1C avg, to 3.0 V/cell loaded [M]
RESERVE = 0.20       # SKY mission reserve (20 % of mission energy)
HOTEL_W = 30.0       # FC+GPS+telemetry 4 W, Jetson Orin Nano ~12 W avg, servos 3 W, sensors 1 W, payload 10 W
ETA_ESC = 0.95

# ---------------------------------------------------------------- motors [S]=T-Motor listings, I0 mostly [M]
MOTORS = {
    "MN501-S KV300": dict(m=0.170, Kv=300, Rm=0.045, I0=1.0, Imax=40, Pmax=1000),
    "MN505-S KV320": dict(m=0.225, Kv=320, Rm=0.038, I0=1.6, Imax=55, Pmax=1300),
    "MN601-S KV320": dict(m=0.250, Kv=320, Rm=0.030, I0=1.8, Imax=60, Pmax=1600),
    "MN501-S KV360": dict(m=0.170, Kv=360, Rm=0.031, I0=1.2, Imax=45, Pmax=1100),
    "U8II KV190":    dict(m=0.277, Kv=190, Rm=0.048, I0=1.0, Imax=50, Pmax=1700),
    "U8II KV150":    dict(m=0.280, Kv=150, Rm=0.077, I0=0.8, Imax=45, Pmax=1500),
    "AT3520 KV550":  dict(m=0.221, Kv=550, Rm=0.031, I0=1.5, Imax=60, Pmax=1300),
}

# ---------------------------------------------------------------- propellers
# CT0/CP0: static coefficients, T = CT rho n^2 D^4, P = CP rho n^3 D^5 (n in rev/s).
# FM = 0.798 CT^1.5 / CP.  eta_c: assumed cruise propulsive efficiency at the cruise operating point.
def prop(name, D_in, P_in, FM, eta_c, m, CT0=0.105, blades=2, fold=False):
    D = D_in * 0.0254
    CP0 = 0.798 * CT0 ** 1.5 / FM
    J0 = 1.08 * (P_in / D_in) + 0.05      # zero-thrust advance ratio (rule of thumb) [M]
    return dict(name=name, D=D, D_in=D_in, P_in=P_in, CT0=CT0, CP0=CP0, FM=FM, eta_c=eta_c, m=m,
                J0=J0, blades=blades, fold=fold)

PROPS = {
    "18x6.1 lift":       prop("18x6.1 carbon (lift, stops aligned)", 18, 6.1, 0.65, 0.00, 0.030),
    "18x8 tilt":         prop("18x8 carbon folding (tilt)", 18, 8.0, 0.62, 0.68, 0.045, CT0=0.110, fold=True),
    "18x8 tilt x4":      prop("18x8 carbon folding (tilt, 4 running)", 18, 8.0, 0.62, 0.60, 0.045, CT0=0.110, fold=True),
    "20x8 tilt":         prop("20x8 carbon folding (tilt)", 20, 8.0, 0.63, 0.68, 0.055, CT0=0.108, fold=True),
    "20x6.5 lift":       prop("20x6.5 carbon (lift)", 20, 6.5, 0.65, 0.00, 0.040),
    "24x12 tilt":        prop("24x12 carbon folding (wingtip tilt)", 24, 12.0, 0.61, 0.70, 0.080, CT0=0.115, fold=True),
    "26x12 tilt":        prop("26x12 carbon folding (wingtip tilt)", 26, 12.0, 0.62, 0.70, 0.095, CT0=0.115, fold=True),
    "16x10 tilt":        prop("16x10 carbon folding (cruise-biased tilt)", 16, 10.0, 0.58, 0.74, 0.040, CT0=0.120, fold=True),
    "24x10 tilt":        prop("24x10 carbon folding (wingtip tilt)", 24, 10.0, 0.64, 0.70, 0.075, CT0=0.110, fold=True),
    "14x8.5 cruise":     prop("14x8.5 E pusher (cruise)", 14, 8.5, 0.55, 0.76, 0.035, CT0=0.090),
    "16x8 tiltwing":     prop("16x8 carbon folding (tilt-wing)", 16, 8.0, 0.60, 0.68, 0.035, CT0=0.110, fold=True),
}

# ---------------------------------------------------------------- component library (kg)
AVIONICS = {  # [S] unless noted
    "Pixhawk 6X + std baseboard": 0.104,
    "GNSS Here4": 0.060,
    "RFD900x + antennas": 0.030,
    "RC receiver (ELRS) [M]": 0.010,
    "Jetson Orin Nano devkit (module+carrier+heatsink)": 0.176,
    "Jetson mount/vibration plate [M]": 0.024,
    "Companion camera + cable [M]": 0.030,
    "Airspeed sensor + pitot [M]": 0.015,
    "Rangefinder (landing) [M]": 0.015,
    "2x power module [M]": 0.050,
    "BECs (servo 8 V, Jetson 5 V) [M]": 0.040,
}
M_AVIONICS = sum(AVIONICS.values())
M_PAYLOAD = 1.50
SERVO_KSTX10 = 0.028          # 10.8 kg.cm @8.4 V, 0.10 s/60 deg  [S]
SERVO_SB2290 = 0.081          # 55 kg.cm @7.4 V, 0.11 s/60 deg     [S]
TILT_HW = 0.070               # bearing block, shaft, horn, bracket per tilting rotor [M]
M_ESC = 0.055                 # 40-60 A 6S ESC incl. leads [M]
RHO_A_WING = 1.25             # kg/m^2 foam-core/glass-carbon wing incl. spar, servo bays [M]
M_JOINT = 0.06                # per wing joint (joiner tube + sockets + latch) [M]
RHO_A_TAIL = 0.80             # kg/m^2 tail surfaces [M]
RHO_A_FUSE = 0.75             # kg/m^2 of fuselage wetted area (shell + frames) [M]
M_FUSE_FIX = 0.08             # payload rails, hard points [M]
BOOM_KG_M = 0.105             # 22x20 roll-wrapped CF tube (20x18 = 93 g/m [S]) [M]
M_BOOM_CLAMP = 0.05           # per boom-wing joint
M_MOTOR_MOUNT = 0.03          # per fixed motor mount
WIRING_FRAC = 0.04            # of MTOW [M]
MISC_FRAC = 0.02              # fasteners, hatches, connectors [M]


# ---------------------------------------------------------------- aero helpers
def cf_mixed(Re):
    """Prandtl-Schlichting transitional flat plate, Re_tr = 5e5."""
    if Re < 1e5:
        return 1.328 / math.sqrt(Re)
    return 0.074 / Re ** 0.2 - 1700.0 / Re if Re > 5e5 else 1.328 / math.sqrt(Re) * 1.15


def fuse_cda(L, W, H, V):
    d = math.sqrt(W * H)
    f = L / d
    swet = math.pi * d * L * 0.80
    Re = V * L / NU
    ff = 1 + 60 / f ** 3 + f / 400
    return cf_mixed(Re) * ff * swet, swet


def boom_cda(L, d, V):
    swet = math.pi * d * L
    Re = V * L / NU
    return cf_mixed(Re) * 1.1 * swet


# ---------------------------------------------------------------- motor model
def motor_point(mot, n_rps, Q):
    """Return (I, V_motor, P_elec, eta) for shaft speed n (rev/s) and torque Q (N.m)."""
    Kt = 60.0 / (2 * math.pi * mot["Kv"])
    w = 2 * math.pi * n_rps
    I = Q / Kt + mot["I0"]
    V = w * Kt + I * mot["Rm"]
    P = V * I
    return I, V, P, (Q * w) / P if P > 0 else 0


def static_max_thrust(mot, pr, Vbus, rho, R_ext=0.01):
    """Full-throttle static thrust: solve V_bus = Ke w + (Rm+R_ext) I, I = Q/Kt + I0."""
    Kt = 60.0 / (2 * math.pi * mot["Kv"])
    D = pr["D"]
    CQ = pr["CP0"] / (2 * math.pi)
    lo, hi = 1.0, mot["Kv"] * Vbus / 60.0
    for _ in range(80):
        n = 0.5 * (lo + hi)
        Q = CQ * rho * n * n * D ** 5
        I = Q / Kt + mot["I0"]
        Vreq = 2 * math.pi * n * Kt + I * (mot["Rm"] + R_ext)
        if Vreq > Vbus:
            hi = n
        else:
            lo = n
    n = lo
    Q = CQ * rho * n * n * D ** 5
    I = Q / Kt + mot["I0"]
    T = pr["CT0"] * rho * n * n * D ** 4
    return T, I, n * 60, 2 * math.pi * n * Q


def hover_rotor(mot, pr, T, rho):
    D = pr["D"]
    n = math.sqrt(T / (pr["CT0"] * rho * D ** 4))
    P = pr["CP0"] * rho * n ** 3 * D ** 5
    Q = P / (2 * math.pi * n)
    I, V, Pe, eta = motor_point(mot, n, Q)
    return dict(n_rpm=n * 60, P_shaft=P, P_elec=Pe / ETA_ESC, I_motor=I, eta_m=eta, V_motor=V)


# ---------------------------------------------------------------- thrust allocation in hover
def solve3(A, b):
    # Gaussian elimination 3x3
    M = [row[:] + [bb] for row, bb in zip(A, b)]
    for i in range(3):
        p = max(range(i, 3), key=lambda r: abs(M[r][i]))
        M[i], M[p] = M[p], M[i]
        for r in range(3):
            if r != i:
                f = M[r][i] / M[i][i]
                for c in range(i, 4):
                    M[r][c] -= f * M[i][c]
    return [M[i][3] / M[i][i] for i in range(3)]


def hover_shares(rotors, x_cg, axis="z", z_cg=0.0):
    """Min-norm thrust distribution with sum T = 1 and zero pitch/roll moment about the CG.
    axis="z": thrust along -z (lift rotors): sum T*(x-xcg) = 0, sum T*y = 0.
    axis="x": thrust along +x (tailsitter in hover): sum T*(z-zcg) = 0, sum T*y = 0.
    (yaw from torque/tilt ignored at trim)."""
    n = len(rotors)
    rotors = [dict(r, pos=r.get("pos_hover", r["pos"])) for r in rotors]
    arm = [r["pos"][0] - x_cg for r in rotors] if axis == "z" else [r["pos"][2] - z_cg for r in rotors]
    rows = [[1.0] * n, arm, [r["pos"][1] for r in rotors]]
    b = [1.0, 0.0, 0.0]
    if n == 2:  # twin: require rotors at CG x
        return [0.5, 0.5]
    # T = A^T (A A^T)^-1 b
    AAt = [[sum(rows[i][k] * rows[j][k] for k in range(n)) for j in range(3)] for i in range(3)]
    # regularise degenerate rows (e.g., all x equal)
    for i in range(3):
        AAt[i][i] += 1e-12
    lam = solve3(AAt, b)
    return [sum(rows[i][k] * lam[i] for i in range(3)) for k in range(n)]


# ---------------------------------------------------------------- configuration evaluation
def evaluate(cfg, P_cells=4, S_cells=6, rho=RHO_ISA, verbose=False):
    mtow = 8.0
    for it in range(60):
        W = mtow * g
        m = {}
        m["payload"] = M_PAYLOAD
        cells = S_cells * P_cells
        m["battery"] = cells * CELL["m"] * PACK_OVH
        m["avionics"] = M_AVIONICS
        # servos
        m["servos (surfaces)"] = cfg["n_surface_servos"] * (SERVO_KSTX10 + 0.008)
        m["tilt mechanisms"] = cfg["n_tilt"] * (SERVO_SB2290 + TILT_HW) + cfg.get("extra_tilt_mass", 0.0)
        # propulsion
        mp = 0.0
        for r in cfg["rotors"]:
            mp += MOTORS[r["motor"]]["m"] + M_ESC + PROPS[r["prop"]]["m"]
            if not r.get("tilt", False):
                mp += M_MOTOR_MOUNT
        m["motors+ESC+props"] = mp
        # structure
        w = cfg["wing"]
        m["wing(s)"] = (RHO_A_WING * w["S"] + M_JOINT * w["joints"]) * w.get("struct_factor", 1.0)
        t = cfg.get("tail")
        m["tail"] = RHO_A_TAIL * (t["Sh"] + t["Sv"]) if t else 0.0
        f = cfg["fuse"]
        _, swet = fuse_cda(f["L"], f["W"], f["H"], 17.0)
        m["fuselage"] = RHO_A_FUSE * swet + M_FUSE_FIX
        m["booms"] = sum(BOOM_KG_M * L + M_BOOM_CLAMP for L in cfg.get("booms", []))
        m["landing gear"] = cfg["gear_mass"]
        if cfg.get("extra_struct_mass"):
            m["extra structure"] = cfg["extra_struct_mass"]
        m["wiring (4%)"] = WIRING_FRAC * mtow
        m["misc (2%)"] = MISC_FRAC * mtow
        new = sum(m.values())
        if abs(new - mtow) < 1e-5:
            break
        mtow = new
    W = mtow * g
    out = dict(name=cfg["name"], key=cfg["key"], mtow=mtow, mass=m, P_cells=P_cells, S_cells=S_cells)

    # ---- geometry & aero
    S, b = w["S"], w["b"]
    AR = b * b / S
    out["AR"] = AR
    out["WS"] = W / S
    CLmax = cfg["CLmax_ac"]
    Vs = math.sqrt(2 * W / (rho * S * CLmax))
    out["Vs"] = Vs
    out["VA"] = Vs * math.sqrt(2.5)

    def cd0_at(V):
        cda = {}
        cda["fuselage"], _ = fuse_cda(f["L"], f["W"], f["H"], V)
        cda["fuselage"] *= cfg.get("fuse_factor", 1.0)
        if t:
            cda["tail"] = cfg.get("cd_tail", 0.012) * (t["Sh"] + t["Sv"])
        bd = cfg.get("boom_d", 0.022)
        cda["booms"] = sum(boom_cda(L, bd, V) for L in cfg.get("booms", []))
        cda["stopped rotors"] = 0.0020 * sum(1 for r in cfg["rotors"] if not r.get("cruise", False) and not PROPS[r["prop"]]["fold"])
        cda["folded/idle tilt pods"] = 0.0008 * sum(1 for r in cfg["rotors"] if not r.get("cruise", False) and PROPS[r["prop"]]["fold"])
        cda["running nacelles"] = 0.0006 * sum(1 for r in cfg["rotors"] if r.get("cruise", False))
        cda["gear+protrusions+payload"] = cfg.get("cda_misc", 0.0040)
        cda.update(cfg.get("cda_extra", {}))
        tot = sum(cda.values()) * 1.10  # +10 % interference
        cd_wing = cfg["airfoil"]["cd0"] * 1.05
        return cd_wing + tot / S, cda, cd_wing

    e = cfg["e"]
    k = 1.0 / (math.pi * e * AR) * cfg.get("k_factor", 1.0)
    cruise_props = [r for r in cfg["rotors"] if r.get("cruise", False)]
    eta_p = PROPS[cruise_props[0]["prop"]]["eta_c"]

    def cruise_power(V):
        cd0, _, _ = cd0_at(V)
        q = 0.5 * rho * V * V
        CL = W / (q * S)
        CD = cd0 + k * CL * CL + cfg.get("trim_cd", 0.0)
        Dg = q * S * CD
        Pa = Dg * V
        # motor efficiency at cruise via motor model
        nprop = len(cruise_props)
        pr = PROPS[cruise_props[0]["prop"]]
        mot = MOTORS[cruise_props[0]["motor"]]
        Ps = Pa / eta_p / nprop
        J = 0.82 * pr["J0"]
        n = V / (J * pr["D"])
        Q = Ps / (2 * math.pi * n)
        I, Vm, Pe, eta_m = motor_point(mot, n, Q)
        Pel = nprop * Pe / ETA_ESC
        return dict(V=V, CL=CL, CD=CD, LD=CL / CD, D=Dg, P_air=Pa, P_elec=Pel, eta_m=eta_m, cd0=cd0,
                    n_rpm=n * 60, eta_tot=Pa / Pel)

    Vgrid = [Vs * 1.0 + 0.25 * i for i in range(0, 80)]
    pts = [cruise_power(V) for V in Vgrid if V >= 1.25 * Vs]   # keep 25 % stall margin (CL <= 0.64 CLmax)
    be = min(pts, key=lambda p: p["P_elec"])
    br = min(pts, key=lambda p: p["P_elec"] / p["V"])
    out["best_endurance"] = be
    out["best_range"] = br
    Vc = cfg.get("V_cruise", max(16.0, be["V"]))
    cr = cruise_power(Vc)
    out["cruise"] = cr
    cd0, cda, cd_wing = cd0_at(Vc)
    out["CD0"] = cd0
    out["CDA"] = cda
    out["cd_wing"] = cd_wing
    out["LDmax"] = max(p["LD"] for p in pts + [cruise_power(V) for V in Vgrid])

    # ---- hover
    lift_rotors = [r for r in cfg["rotors"] if not r.get("pusher")]
    sh = hover_shares(lift_rotors, cfg["x_cg"], cfg.get("hover_axis", "z"))
    it_sh = iter(sh)
    shares = [0.0 if r.get("pusher") else next(it_sh) for r in cfg["rotors"]]
    out["hover_shares"] = shares
    dl = cfg["download"]
    Ph = 0.0
    Ih = []
    rot_out = []
    R_pack = S_cells * CELL["R"] / P_cells * cfg.get("R_cell_factor", 1.0) + 0.004   # + harness
    Vbus = S_cells * 3.6
    for _ in range(60):   # damped bus-sag iteration at full throttle on all lift rotors (mid-charge OCV 3.6 V/cell)
        Itot = sum(static_max_thrust(MOTORS[r["motor"]], PROPS[r["prop"]], Vbus, rho)[1] for r in cfg["rotors"]
                   if not r.get("pusher"))
        Vbus = 0.7 * Vbus + 0.3 * (S_cells * 3.6 - Itot * R_pack)
    out["Vbus_full"] = Vbus
    for r, s in zip(cfg["rotors"], shares):
        pr, mot = PROPS[r["prop"]], MOTORS[r["motor"]]
        if r.get("pusher"):
            rot_out.append(dict(share=0.0, T_hover=0.0, n_rpm=0, P_shaft=0, P_elec=0, I_motor=0, eta_m=0, V_motor=0,
                                T_max=static_max_thrust(mot, pr, Vbus, rho)[0], I_max=0, rpm_max=0, P_shaft_max=0, TW_rotor=0))
            continue
        hr = hover_rotor(mot, pr, W * (1 + dl) * s, rho)
        Ph += hr["P_elec"]
        Tmax, Imx, rpmx, Psx = static_max_thrust(mot, pr, Vbus, rho)
        rot_out.append(dict(share=s, T_hover=W * (1 + dl) * s, **hr, T_max=Tmax, I_max=Imx, rpm_max=rpmx,
                            P_shaft_max=Psx, TW_rotor=Tmax / (W * s)))
    out["rotors"] = rot_out
    out["P_hover"] = Ph
    Atot = sum(math.pi * PROPS[r["prop"]]["D"] ** 2 / 4 for r in cfg["rotors"] if not r.get("pusher"))
    out["disk_area"] = Atot
    out["DL"] = W / Atot
    out["P_hover_ideal"] = W * (1 + dl) * math.sqrt(W * (1 + dl) / (2 * rho * Atot))
    # T/W limited by first rotor to saturate (allocation keeps moment balance)
    out["TW"] = min(ro["T_max"] / ro["share"] for ro in rot_out if ro["share"] > 0) / W
    # max-thrust electrical power ~ hover * (TW)^1.5 (momentum scaling), battery current
    Vbus_load = S_cells * 3.45
    out["I_hover"] = (Ph + HOTEL_W) / Vbus_load
    out["P_max"] = sum(ro["P_shaft_max"] for ro in rot_out) / 0.84
    out["I_max"] = out["P_max"] / Vbus
    out["I_cell_max"] = out["I_max"] / P_cells
    out["I_cell_hover"] = out["I_hover"] / P_cells

    # ---- mission energy
    tv = cfg["vtol_profile"]   # dict hover_s, ft_s, ft_frac, bt_s, bt_frac, extra_W_ft (pusher etc.)
    E_vtol = (Ph * tv["hover_s"] + Ph * tv["ft_frac"] * tv["ft_s"] + tv.get("extra_ft_W", 0) * tv["ft_s"]
              + Ph * tv["bt_frac"] * tv["bt_s"]) / 3600.0
    t_vtol = tv["hover_s"] + tv["ft_s"] + tv["bt_s"]
    E_climb = mtow * g * 90.0 / max(cr["eta_tot"], 0.3) / 3600.0      # 30 m -> 120 m in FW
    E_hotel_vtol = HOTEL_W * t_vtol / 3600.0
    E_nom = S_cells * P_cells * CELL["Wh"]
    E_avail = USABLE * E_nom / (1 + RESERVE)
    P_cr_tot = cr["P_elec"] + HOTEL_W
    t_cr = (E_avail - E_vtol - E_climb - E_hotel_vtol) / P_cr_tot * 60.0
    out.update(E_vtol=E_vtol, E_climb=E_climb, E_nom=E_nom, E_avail=E_avail, P_cruise_tot=P_cr_tot,
               endurance_min=t_cr,
               endurance_be_min=(E_avail - E_vtol - E_climb - E_hotel_vtol) / (be["P_elec"] + HOTEL_W) * 60)
    E_req45 = (E_vtol + E_climb + E_hotel_vtol + P_cr_tot * 0.75) * (1 + RESERVE) / USABLE
    out["E_req45_nom"] = E_req45

    # ---- gusts (Pratt) at cruise speed, wing lift-curve slope
    a2 = cfg["airfoil"]["cla"]
    a3 = a2 / (1 + a2 / (math.pi * e * AR))
    out["CLa_3D"] = a3
    mu = 2 * (W / S) / (rho * (S / b) * a3 * g)
    Kg = 0.88 * mu / (5.3 + mu)
    for U in (6.5, 10.0):
        out[f"dn_gust_{U}"] = Kg * rho * Vc * a3 * U / (2 * W / S)
    out["n_stall_at_Vc"] = (Vc / Vs) ** 2
    out["V_trans"] = round(1.2 * Vs * 2) / 2
    out["V_blend"] = round(0.75 * out["V_trans"] * 2) / 2
    return out


# ---------------------------------------------------------------- inertia estimate (lumped)
def inertia(cfg, res):
    """Lumped-mass inertia about the CG. Battery x is solved to put CG at x_cg."""
    m = res["mass"]
    items = []
    w = cfg["wing"]
    f = cfg["fuse"]
    # wing as uniform slab
    if "tandem" in w:
        td = w["tandem"]
        items.append(("wing", m["wing(s)"] / 2, (td["front_x"], 0, -0.02), (w["b"], 0.2, 0.03)))
        items.append(("wing", m["wing(s)"] / 2, (td["rear_x"], 0, -0.08), (w["b"], 0.2, 0.03)))
    else:
        items.append(("wing", m["wing(s)"], (cfg.get("wing_x", 0.0), 0, 0), (w["b"], w["S"] / w["b"], 0.03)))
    if cfg.get("tail"):
        items.append(("tail", m["tail"], cfg["tail"]["pos"], (cfg["tail"]["span"], 0.15, 0.10)))
    items.append(("fuselage", m["fuselage"], (f["x_c"], 0, 0.04), (f["W"], f["L"], f["H"])))
    for i, (L, pos) in enumerate(zip(cfg.get("booms", []), cfg.get("boom_pos", []))):
        items.append((f"boom{i}", BOOM_KG_M * L + M_BOOM_CLAMP, pos, (0.02, L, 0.02)))
    for r in cfg["rotors"]:
        mm = MOTORS[r["motor"]]["m"] + PROPS[r["prop"]]["m"] + M_ESC + (SERVO_SB2290 + TILT_HW if r.get("tilt") else M_MOTOR_MOUNT)
        items.append(("rotor", mm, r["pos"], (0, 0, 0)))
    items.append(("payload", m["payload"], cfg["payload_pos"], (0.20, 0.30, 0.12)))
    items.append(("avionics+wiring+misc+servos", m["avionics"] + m["wiring (4%)"] + m["misc (2%)"] + m["servos (surfaces)"],
                  cfg.get("avionics_pos", (0.20, 0, 0.0)), (0.1, 0.3, 0.1)))
    items.append(("gear", m["landing gear"], cfg.get("gear_pos", (0, 0, 0.15)), (0.6, 0.6, 0.1)))
    if cfg.get("extra_struct_mass"):
        items.append(("extra structure", cfg["extra_struct_mass"], cfg.get("extra_struct_pos", (0, 0, 0)), (0.9, 0.1, 0.6)))
    if cfg.get("extra_tilt_mass", 0):
        items.append(("tiltwing actuators", cfg["extra_tilt_mass"], (0, 0, 0), (0.3, 1.0, 0.05)))
    # battery x from moment balance
    mb = m["battery"]
    Mx = sum(it[1] * it[2][0] for it in items)
    mt = sum(it[1] for it in items) + mb
    xb = (cfg["x_cg"] * mt - Mx) / mb
    items.append(("battery", mb, (xb, 0, cfg.get("battery_z", 0.03)), (0.07 * 4, 0.21, 0.07)))
    xc = sum(it[1] * it[2][0] for it in items) / mt
    zc = sum(it[1] * it[2][2] for it in items) / mt
    Ixx = Iyy = Izz = Ixz = 0.0
    for name, mm, (x, y, z), (wy_or_b, lx, hz) in items:
        dx, dy, dz = x - xc, y, z - zc
        # box dims: a along y (span), lx along x, hz along z
        if name == "wing":
            a, lxx, hh = wy_or_b, lx, hz
        elif name in ("fuselage",):
            a, lxx, hh = wy_or_b, lx, hz
        elif name.startswith("boom"):
            a, lxx, hh = 0.02, lx, 0.02
        else:
            a, lxx, hh = wy_or_b, lx, hz
        Ixx += mm * (dy * dy + dz * dz) + mm * (a * a + hh * hh) / 12
        Iyy += mm * (dx * dx + dz * dz) + mm * (lxx * lxx + hh * hh) / 12
        Izz += mm * (dx * dx + dy * dy) + mm * (lxx * lxx + a * a) / 12
        Ixz += mm * dx * dz
    return dict(x_battery=xb, z_cg=zc, Ixx=Ixx, Iyy=Iyy, Izz=Izz, Ixz=Ixz)


def hover_wind(cfg, res, U=10.0, rho=RHO_ISA):
    """Steady-wind hover: required thrust ratio and body/thrust tilt for wind from front, side and the
    worst broadside-wing direction (tailsitter / tilt-wing)."""
    W = res["mtow"] * g
    q = 0.5 * rho * U * U
    out = {}
    for k in ("cda_front_hover", "cda_side_hover"):
        F = q * cfg.get(k, 0.08)
        out[k] = dict(F=F, tilt_deg=math.degrees(math.atan2(F, W)), T_over_W=math.hypot(W, F) / W)
    return out


# ======================================================================== PRESETS
SD7062 = dict(name="SD7062 (14 %)", Cl0=0.42, cla=5.7, Clmax=1.35, cd0=0.0105, Cm0=-0.085, aL0_deg=-4.2)
MH45 = dict(name="MH45 (9.8 %, reflexed)", Cl0=0.10, cla=5.9, Clmax=1.05, cd0=0.0090, Cm0=0.005, aL0_deg=-1.0)
NACA0009 = dict(name="NACA 0009 (tail)", Cl0=0.0, cla=5.5, Clmax=0.85, cd0=0.0110, Cm0=0.0, aL0_deg=0.0)

VT_TILT = dict(hover_s=60, ft_s=12, ft_frac=0.65, bt_s=16, bt_frac=0.70)
VT_QP = dict(hover_s=60, ft_s=12, ft_frac=0.85, bt_s=16, bt_frac=0.80, extra_ft_W=250)
VT_TS = dict(hover_s=60, ft_s=4, ft_frac=1.10, bt_s=6, bt_frac=0.9)
VT_TW = dict(hover_s=60, ft_s=12, ft_frac=0.60, bt_s=18, bt_frac=0.70)

WING_MAIN = dict(b=2.50, S=0.70, croot=0.31, ctip=0.25, joints=2, incidence_deg=2.0, dihedral_deg=2.0)
FUSE_MAIN = dict(L=1.00, W=0.22, H=0.18, x_c=0.05)

PRESETS = []

# 1 ---------------------------------------------------- MAIN 2+2 tilt-rotor
PRESETS.append(dict(
    key="tilt22", name="2+2 tilt-rotor (MAIN)",
    wing=WING_MAIN, airfoil=SD7062, e=0.80, CLmax_ac=1.25,
    tail=dict(type="H-tail on twin booms", Sh=0.105, Sv=0.064, span=0.80, pos=(-1.00, 0, -0.05)),
    fuse=FUSE_MAIN, booms=[1.58, 1.58], boom_pos=[(-0.27, -0.40, 0.0), (-0.27, 0.40, 0.0)],
    rotors=[dict(pos=(0.47, -0.40, -0.06), prop="18x8 tilt", motor="MN501-S KV300", tilt=True, cruise=True, spin=+1),
            dict(pos=(0.47, 0.40, -0.06), prop="18x8 tilt", motor="MN501-S KV300", tilt=True, cruise=True, spin=-1),
            dict(pos=(-0.52, -0.40, -0.06), prop="18x6.1 lift", motor="MN501-S KV300", spin=-1),
            dict(pos=(-0.52, 0.40, -0.06), prop="18x6.1 lift", motor="MN501-S KV300", spin=+1)],
    n_surface_servos=4, n_tilt=2, gear_mass=0.18, x_cg=-0.02, download=0.03,
    cda_front_hover=0.05, cda_side_hover=0.31,
    payload_pos=(0.05, 0, 0.10), vtol_profile=VT_TILT, V_cruise=17.0,
))
# 2 ---------------------------------------------------- Osprey wingtip twin tilt-rotor
PRESETS.append(dict(
    key="osprey", name="Wingtip twin tilt-rotor (Osprey)",
    wing=dict(b=2.40, S=0.70, croot=0.30, ctip=0.28, joints=2, incidence_deg=2.0, dihedral_deg=0.0, struct_factor=1.40),
    airfoil=SD7062, e=0.82, CLmax_ac=1.20,
    tail=dict(type="conventional T/H on fuselage boom", Sh=0.110, Sv=0.070, span=0.70, pos=(-1.05, 0, -0.10)),
    fuse=dict(L=1.00, W=0.22, H=0.18, x_c=0.0), booms=[0.60], boom_pos=[(-0.75, 0, -0.05)], boom_d=0.025,
    rotors=[dict(pos=(-0.02, -1.20, -0.14), prop="24x12 tilt", motor="U8II KV150", tilt=True, cruise=True, spin=+1),
            dict(pos=(-0.02, 1.20, -0.14), prop="24x12 tilt", motor="U8II KV150", tilt=True, cruise=True, spin=-1)],
    S=8, cda_front_hover=0.06, cda_side_hover=0.27,
    n_surface_servos=6, n_tilt=2, gear_mass=0.20, x_cg=-0.02, download=0.12,
    cda_extra={"wingtip nacelles": 0.0012}, extra_tilt_mass=0.10,
    payload_pos=(0.0, 0, 0.10), vtol_profile=VT_TILT, V_cruise=17.0,
))
# 3 ---------------------------------------------------- Quadplane 4+1
PRESETS.append(dict(
    key="quadplane", name="Quadplane / lift+cruise (4+1)",
    wing=WING_MAIN, airfoil=SD7062, e=0.80, CLmax_ac=1.25,
    tail=dict(type="inverted-V on twin booms", Sh=0.105, Sv=0.064, span=0.80, pos=(-1.00, 0, -0.05)),
    fuse=FUSE_MAIN, booms=[1.58, 1.58], boom_pos=[(-0.27, -0.40, 0.0), (-0.27, 0.40, 0.0)],
    rotors=[dict(pos=(0.47, -0.40, -0.06), prop="18x6.1 lift", motor="MN501-S KV300", spin=+1),
            dict(pos=(0.47, 0.40, -0.06), prop="18x6.1 lift", motor="MN501-S KV300", spin=-1),
            dict(pos=(-0.52, -0.40, -0.06), prop="18x6.1 lift", motor="MN501-S KV300", spin=-1),
            dict(pos=(-0.52, 0.40, -0.06), prop="18x6.1 lift", motor="MN501-S KV300", spin=+1),
            dict(pos=(-0.48, 0.0, 0.0), prop="14x8.5 cruise", motor="AT3520 KV550", cruise=True, pusher=True, spin=+1)],
    n_surface_servos=4, n_tilt=0, gear_mass=0.18, x_cg=-0.02, download=0.03,
    cda_extra={"pusher installation": 0.0008}, cda_front_hover=0.05, cda_side_hover=0.31,
    payload_pos=(0.05, 0, 0.10), vtol_profile=VT_QP, V_cruise=17.0,
))
# 4 ---------------------------------------------------- Tri tilt-rotor
PRESETS.append(dict(
    key="tri", name="Tri tilt-rotor (2 tilt + 1 rear yaw-tilt)",
    wing=WING_MAIN, airfoil=SD7062, e=0.80, CLmax_ac=1.25,
    tail=dict(type="V-tail on single tail boom", Sh=0.100, Sv=0.060, span=0.70, pos=(-1.18, 0, -0.08)),
    fuse=FUSE_MAIN, booms=[0.65, 0.65, 0.85], boom_pos=[(0.17, -0.45, 0), (0.17, 0.45, 0), (-0.875, 0, -0.04)],
    cda_front_hover=0.05, cda_side_hover=0.26,
    rotors=[dict(pos=(0.42, -0.45, -0.06), prop="20x8 tilt", motor="MN505-S KV320", tilt=True, cruise=True, spin=+1),
            dict(pos=(0.42, 0.45, -0.06), prop="20x8 tilt", motor="MN505-S KV320", tilt=True, cruise=True, spin=-1),
            dict(pos=(-0.85, 0.0, -0.06), prop="20x6.5 lift", motor="MN505-S KV320", spin=+1, yaw_tilt=True)],
    n_surface_servos=4, n_tilt=2, extra_tilt_mass=0.09, gear_mass=0.18, x_cg=-0.01, download=0.03,
    payload_pos=(0.05, 0, 0.10), vtol_profile=VT_TILT, V_cruise=17.0,
))
# 5 ---------------------------------------------------- Quad tailsitter flying wing
# MAC (taper 0.5) = 0.327 m at y = 0.467 m; MAC c/4 at x = -0.152 m (18 deg c/4 sweep); NP ~ -0.17; CG -0.15 (SM ~6 %)
PRESETS.append(dict(
    key="tailsitter", name="Quad tailsitter flying wing",
    wing=dict(b=2.10, S=0.66, croot=0.42, ctip=0.21, joints=2, incidence_deg=0.0, dihedral_deg=0.0, sweep_c4_deg=18.0,
              washout_deg=-3.0),
    airfoil=MH45, e=0.78, CLmax_ac=0.95, k_factor=1.0, trim_cd=0.0015,
    tail=dict(type="none (4 pylon fins = landing legs)", Sh=0.0, Sv=0.060, span=0.0, pos=(-0.30, 0, 0)),
    fuse=dict(L=0.70, W=0.24, H=0.16, x_c=-0.15), booms=[], boom_pos=[],
    rotors=[dict(pos=(0.05, -0.48, -0.30), prop="18x8 tilt", motor="MN501-S KV300", cruise=True, spin=+1),
            dict(pos=(0.05, 0.48, -0.30), prop="18x8 tilt", motor="MN501-S KV300", cruise=True, spin=-1),
            dict(pos=(0.05, -0.48, 0.30), prop="18x8 tilt", motor="MN501-S KV300", spin=-1),
            dict(pos=(0.05, 0.48, 0.30), prop="18x8 tilt", motor="MN501-S KV300", spin=+1)],
    n_surface_servos=2, n_tilt=0, gear_mass=0.12, x_cg=-0.15, download=0.02, hover_axis="x",
    extra_struct_mass=0.20, extra_struct_pos=(-0.05, 0, 0),
    avionics_pos=(-0.05, 0, 0.0), gear_pos=(-0.30, 0, 0.0),
    cda_misc=0.0030, cda_extra={"4 motor pylons/fins": 0.0016},
    cda_front_hover=0.80, cda_side_hover=0.08,
    payload_pos=(-0.15, 0, 0.0), vtol_profile=VT_TS, V_cruise=17.0,
))
# 6 ---------------------------------------------------- Tandem tilt-wing
# origin = FRONT wing root quarter chord; rear wing c/4 at x = -0.80. Front 1.70 m x 0.20 m, rear 1.90 m x 0.22 m.
# NP ~ -0.356 m (rear wing efficiency (1-de/da) ~0.65), CG -0.335 (SM ~10 % of mean chord)
PRESETS.append(dict(
    key="tiltwing", name="Tandem tilt-wing (Vahana-style)",
    wing=dict(b=1.90, S=0.76, croot=0.21, ctip=0.21, joints=2, incidence_deg=0.0, dihedral_deg=1.0,
              struct_factor=1.10, tandem=dict(front_x=0.0, rear_x=-0.80, front_S=0.34, rear_S=0.42,
                                               front_b=1.70, rear_b=1.90, front_c=0.20, rear_c=0.22, pivot_frac_c=0.30)),
    airfoil=SD7062, e=0.80, CLmax_ac=1.05, k_factor=0.80,
    tail=dict(type="none (rear wing = stabiliser) + ventral fin", Sh=0.0, Sv=0.050, span=0.0, pos=(-0.85, 0, 0.08)),
    fuse=dict(L=1.05, W=0.22, H=0.18, x_c=-0.325), booms=[], boom_pos=[],
    rotors=[dict(pos=(0.17, -0.50, 0.0), pos_hover=(0.0, -0.50, -0.17), prop="20x8 tilt", motor="MN505-S KV320", tilt=True, cruise=True, spin=+1),
            dict(pos=(0.17, 0.50, 0.0), pos_hover=(0.0, 0.50, -0.17), prop="20x8 tilt", motor="MN505-S KV320", tilt=True, cruise=True, spin=-1),
            dict(pos=(-0.63, -0.72, -0.06), pos_hover=(-0.80, -0.72, -0.23), prop="18x8 tilt", motor="MN505-S KV320", tilt=True, spin=-1),
            dict(pos=(-0.63, 0.72, -0.06), pos_hover=(-0.80, 0.72, -0.23), prop="18x8 tilt", motor="MN505-S KV320", tilt=True, spin=+1)],
    n_surface_servos=4, n_tilt=0, extra_tilt_mass=0.60, gear_mass=0.18, x_cg=-0.335, download=0.02,
    cda_extra={"wing pivots/fairings": 0.0010}, cd_tail=0.012,
    cda_front_hover=0.91, cda_side_hover=0.29,
    payload_pos=(-0.33, 0, 0.10), avionics_pos=(-0.10, 0, 0.0), vtol_profile=VT_TW, V_cruise=17.0,
))
# 7 ---------------------------------------------------- Quad tilt-rotor (all tilt)
PRESETS.append(dict(
    key="quadtilt", name="Quad tilt-rotor, all tilt (Wingcopter-style)",
    wing=WING_MAIN, airfoil=SD7062, e=0.80, CLmax_ac=1.25,
    tail=dict(type="H-tail on twin booms", Sh=0.105, Sv=0.064, span=0.80, pos=(-1.00, 0, -0.05)),
    fuse=FUSE_MAIN, booms=[1.58, 1.58], boom_pos=[(-0.27, -0.40, 0.0), (-0.27, 0.40, 0.0)],
    rotors=[dict(pos=(0.47, -0.40, -0.06), prop="18x8 tilt", motor="MN505-S KV320", tilt=True, cruise=True, spin=+1),
            dict(pos=(0.47, 0.40, -0.06), prop="18x8 tilt", motor="MN505-S KV320", tilt=True, cruise=True, spin=-1),
            dict(pos=(-0.52, -0.40, -0.06), prop="18x8 tilt", motor="MN505-S KV320", tilt=True, spin=-1),
            dict(pos=(-0.52, 0.40, -0.06), prop="18x8 tilt", motor="MN505-S KV320", tilt=True, spin=+1)],
    n_surface_servos=4, n_tilt=4, gear_mass=0.18, x_cg=-0.02, download=0.03,
    payload_pos=(0.05, 0, 0.10), vtol_profile=VT_TILT, V_cruise=17.0,
))


def fmt(r, inr):
    m = r["mass"]
    lines = [f"\n=== {r["name"]}  ({r["S_cells"]}S{r["P_cells"]}P)  MTOW {r['mtow']:.2f} kg"]
    lines.append("  mass: " + ", ".join(f"{k} {v:.3f}" for k, v in m.items()))
    lines.append(f"  AR {r['AR']:.2f}  W/S {r['WS']:.0f} N/m2  Vs {r['Vs']:.1f}  VA {r['VA']:.1f}  "
                 f"CD0 {r['CD0']:.4f} (wing {r['cd_wing']:.4f})  L/Dmax {r['LDmax']:.1f}  CLa3D {r['CLa_3D']:.2f}/rad")
    lines.append("  CDA m2: " + ", ".join(f"{k} {v:.4f}" for k, v in r["CDA"].items()))
    be, br, cr = r["best_endurance"], r["best_range"], r["cruise"]
    lines.append(f"  best-endur V {be['V']:.1f} P {be['P_elec']:.0f} W L/D {be['LD']:.1f} CL {be['CL']:.2f} | best-range V {br['V']:.1f} "
                 f"P {br['P_elec']:.0f} W | cruise V {cr['V']:.1f} CL {cr['CL']:.2f} L/D {cr['LD']:.1f} D {cr['D']:.2f} N "
                 f"Pair {cr['P_air']:.0f} W Pel {cr['P_elec']:.0f} W eta_m {cr['eta_m']:.2f} eta_tot {cr['eta_tot']:.2f} rpm {cr['n_rpm']:.0f}")
    lines.append(f"  hover: DL {r['DL']:.0f} N/m2 A {r['disk_area']:.3f} m2 Pideal {r['P_hover_ideal']:.0f} W Pelec {r['P_hover']:.0f} W  "
                 f"I_hover {r['I_hover']:.1f} A ({r['I_cell_hover']:.1f} A/cell)  T/W {r['TW']:.2f}  "
                 f"Pmax {r['P_max']:.0f} W  I_max {r['I_max']:.0f} A ({r['I_cell_max']:.1f} A/cell)")
    for ro in r["rotors"]:
        lines.append(f"     rotor share {ro['share']:.3f} Th {ro['T_hover']:.1f} N rpm {ro['n_rpm']:.0f} Psh {ro['P_shaft']:.0f} "
                     f"Pel {ro['P_elec']:.0f} I {ro['I_motor']:.1f} eta_m {ro['eta_m']:.2f} | Tmax {ro['T_max']:.1f} N @ {ro['rpm_max']:.0f} rpm "
                     f"I {ro['I_max']:.1f} A Psh {ro['P_shaft_max']:.0f} W rotorT/W {ro['TW_rotor']:.2f}")
    lines.append(f"  energy: E_nom {r['E_nom']:.0f} Wh avail(after usable&reserve) {r['E_avail']:.0f} Wh  E_vtol {r['E_vtol']:.1f} Wh "
                 f"E_climb {r['E_climb']:.1f} Wh  P_cr+hotel {r['P_cruise_tot']:.0f} W  -> cruise endurance {r['endurance_min']:.0f} min "
                 f"(at V_be {r['endurance_be_min']:.0f} min)  E_nom needed for 45 min {r['E_req45_nom']:.0f} Wh")
    lines.append(f"  gust dn(6.5) {r['dn_gust_6.5']:.2f} dn(10) {r['dn_gust_10.0']:.2f}  n_stall@Vc {r['n_stall_at_Vc']:.2f}  "
                 f"V_trans {r['V_trans']} V_blend {r['V_blend']}")
    lines.append(f"  inertia: x_batt {inr['x_battery']:.3f} z_cg {inr['z_cg']:.3f} Ixx {inr['Ixx']:.3f} Iyy {inr['Iyy']:.3f} "
                 f"Izz {inr['Izz']:.3f} Ixz {inr['Ixz']:.3f}")
    return "\n".join(lines)


def variants():
    """Decision variants for the MAIN design (not separate presets)."""
    base = [p for p in PRESETS if p["key"] == "tilt22"][0]
    v1 = json.loads(json.dumps(base)); v1["key"] = "tilt22_hd"; v1["name"] = "2+2 tilt-rotor, MN505-S on all 4 (hot-day T/W)"
    for r in v1["rotors"]:
        r["motor"] = "MN505-S KV320"
    v2 = json.loads(json.dumps(base)); v2["key"] = "tilt22_kv360"; v2["name"] = "2+2 tilt-rotor, MN501-S KV360 (T/W margin)"
    for r in v2["rotors"]:
        r["motor"] = "MN501-S KV360"
    v4 = json.loads(json.dumps(base)); v4["key"] = "tilt22_asym"; v4["name"] = "2+2 asymmetric: 16x10 tilt fwd at x=0.70, 20x6.5 rear"
    v4["rotors"][0]["prop"] = v4["rotors"][1]["prop"] = "16x10 tilt"
    v4["rotors"][0]["motor"] = v4["rotors"][1]["motor"] = "MN501-S KV360"
    v4["rotors"][0]["pos"] = [0.70, -0.40, -0.06]; v4["rotors"][1]["pos"] = [0.70, 0.40, -0.06]
    v4["rotors"][2]["prop"] = v4["rotors"][3]["prop"] = "20x6.5 lift"
    v4["rotors"][2]["pos"] = [-0.54, -0.42, -0.06]; v4["rotors"][3]["pos"] = [-0.54, 0.42, -0.06]
    v4["booms"] = [1.80, 1.80]
    qp = [p for p in PRESETS if p["key"] == "quadplane"][0]
    v3 = json.loads(json.dumps(qp)); v3["key"] = "quadplane_kv360"; v3["name"] = "Quadplane, MN501-S KV360 lift motors"
    for r in v3["rotors"][:4]:
        r["motor"] = "MN501-S KV360"
    op = [p for p in PRESETS if p["key"] == "osprey"][0]
    out = [v1, v2, v3, v4]
    for mot, pr in (("U8II KV190", "24x12 tilt"), ("U8II KV150", "26x12 tilt"), ("U8II KV190", "26x12 tilt")):
        v = json.loads(json.dumps(op)); v["key"] = f"osprey_{mot[-5:]}_{pr[:2]}"; v["name"] = f"Osprey {mot} {pr}"
        for r in v["rotors"]:
            r["motor"], r["prop"] = mot, pr
        out.append(v)
    return out


if __name__ == "__main__":
    print("Avionics total %.3f kg" % M_AVIONICS)
    allres = {}
    for cfg in PRESETS + variants():
        S = cfg.get("S", 6)
        Ps = {6: (3, 4, 5), 8: (2, 3, 4)}[S]
        for P in Ps:
            r = evaluate(cfg, P_cells=P, S_cells=S)
            inr = inertia(cfg, r)
            if S * P == 24 or "--all" in sys.argv:
                print(fmt(r, inr))
                hw = hover_wind(cfg, r)
                print("  10 m/s wind hover: " + ", ".join(f"{k}: F {v['F']:.0f} N tilt {v['tilt_deg']:.0f} deg T/W {v['T_over_W']:.2f}"
                                                   for k, v in hw.items()))
            allres.setdefault(cfg["key"], {})[S * P] = dict(cfg=f"{S}S{P}P", mtow=r["mtow"], endurance=r["endurance_min"],
                                                         P_hover=r["P_hover"], P_cruise=r["P_cruise_tot"], TW=r["TW"],
                                                         I_cell_max=r["I_cell_max"])
        P4 = 24 // S
        rh = evaluate(cfg, P_cells=P4, S_cells=S, rho=RHO_HOT)
        # cold day -10 C: capacity x0.80, cell resistance x2.5 (typical Li-ion at -10 C, [M])
        cold = dict(cfg); cold["R_cell_factor"] = 2.5
        rc = evaluate(cold, P_cells=P4, S_cells=S)
        global_usable = USABLE
        E_av_cold = 0.80 * USABLE * rc["E_nom"] / (1 + RESERVE)
        t_cold = (E_av_cold - rc["E_vtol"] - rc["E_climb"] - HOTEL_W * 88 / 3600) / rc["P_cruise_tot"] * 60
        allres[cfg["key"]]["hot"] = dict(TW=rh["TW"], P_hover=rh["P_hover"], endurance=rh["endurance_min"])
        allres[cfg["key"]]["cold"] = dict(TW=rc["TW"], endurance=t_cold)
    print("\nSUMMARY (18 / 24 / 30 cells):")
    for k, v in allres.items():
        cells = [c for c in v if isinstance(c, int)]
        print(f" {k:11s} " + " | ".join(f"{v[c]['cfg']} m {v[c]['mtow']:.2f} end {v[c]['endurance']:.0f} min Ph {v[c]['P_hover']:.0f} "
                                        f"Pc {v[c]['P_cruise']:.0f} TW {v[c]['TW']:.2f} Icell {v[c]['I_cell_max']:.0f}"
                                        for c in sorted(cells)) +
              f" | hot TW {v['hot']['TW']:.2f} end {v['hot']['endurance']:.0f} | cold(-10C) TW {v['cold']['TW']:.2f} end {v['cold']['endurance']:.0f}")
    if "--json" in sys.argv:
        json.dump(allres, open(sys.argv[sys.argv.index("--json") + 1], "w"), indent=1)
