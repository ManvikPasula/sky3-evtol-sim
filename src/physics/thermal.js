// thermal.js — lumped thermal network of the propulsion system and the battery bay, driven by the plant's own loss terms
// and by the local airflow (free stream, rotor slipstream, bell self-ventilation, bay ventilation). Opt-in through the
// simulator option `thermal` (src/sim/simulator.js), integrated at the control rate from the control-tick evaluation.
//
// NODES (temperatures in °C; heat capacities C in J/K; conductances G in W/K)
//   per rotor i:   winding  w_i   C = f_cu·m_motor·385          heat P_copper·(1 + α_cu(T_w − 25))   (α_cu = 0.00393 /K)
//                  stator   s_i   C = (1 − f_cu)·m_motor·c_s     heat P_noload (iron + bearing + windage, all here)
//                  ESC      e_i   C = m_esc·c_esc                heat P_esc (= P_bus − P_elec, the bridge loss)
//   battery:       core     bc    C = 0.85·C_pack (packThermal)  heat P_ohm = I²R of the pack (bus solve)
//                  surface  bs    C = 0.15·C_pack (wrap, holders, BMS)
//   bay air        bay            C = c_bay                       heat avionics power + exchange with the pack / bay ESCs
//   links:  w–s   G_ws = g_ws·m_motor (slot insulation; ≈ 2 W/K for a 170 g motor: datasheet winding-to-case ≈ 0.5 K/W)
//           w–air h_m·A_int           (air pumped through an outrunner bell over the end turns and stator teeth)
//           s–air h_m·A_ext + radiation εσA(T⁴ − T∞⁴)
//           e–air h_e·A_esc (+ radiation) for ESCs in the slipstream; e–bay for ESCs in the bay ('bay')
//           bc–bs G_cs = k_eff·A_pack/(t/2) (through-pack conduction, t = smallest pack dimension)
//           bs–bay h_bay·A_pack·(1 − f_insulated) (the rest of the pack sits on foam / a tray)
//           bay–ambient ṁ·c_p (ventilation, ṁ = ρ·A_inlet·v_bay) + A_wall/(1/h_in + 1/h_out) (shell films in series)
//
// AIRFLOW AND CONVECTION. Local velocity at the motor v_m = √(V² + (k_slip·v_i)² + (k_rot·Ω·D/2)²) (V airspeed, v_i the
// rotor's induced velocity from the plant, Ω the rotor speed, D the bell diameter); at an ESC in the slipstream
// v_e = √(V² + (k_slip·v_i)²); in the bay v_bay = k_ram·V + k_wash·mean(v_i). Forced convection over a cylinder in
// cross-flow (Hilpert: Nu = C·Re^m·Pr^⅓, motors and ESCs, length scale D) or a flat plate (laminar 0.664·Re^½·Pr^⅓ /
// turbulent 0.037·Re^0.8·Pr^⅓, pack surface and fuselage wall), combined with natural convection h_n = 1.32(ΔT/L)^¼ as
// h = (h_f³ + h_n³)^⅓. Air k, μ at the film temperature, Pr = 0.71, ρ from the plant environment.
//
// CAD. Parts from the CAD pipeline (src/vehicle/parts.js) override the defaults: role 'motor' with `rotor` (rotor name) →
// motor mass and exposed area; role 'esc' with `rotor` → ESC mass and area (and placement: in the bay when its `group` is
// avionics / fuselage, else in the slipstream); role 'battery' → pack area. Otherwise the motor size scales from its mass
// (D = 56 mm·(m/0.17 kg)^⅓, H = 0.55 D: the MN501 class).
//
// COUPLING. With `couplePack` (default true) the battery core temperature replaces the plant's lumped pack temperature
// (state.battTempC) every control tick, so the pack resistance and capacity follow the airflow-dependent cooling. The
// winding temperature does not feed back into the motor's R_m (the copper loss is corrected here only) — reported as
// `copperCorrectionW`.
//
// LIMITS (warn / limit, °C; events 'thermal-warning' / 'thermal-limit' once per node): winding 120 / 150 (class F/H
// enamel), stator / magnets 80 / 100 (N-grade magnets lose strength above ≈ 80 °C; SH grades 150 °C), ESC 90 / 105
// (MOSFET case, typical ESC derating), battery core 55 / 60 (Li-ion discharge limit; battery.js derates above 60 °C).
//
// These are engineering estimates. Calibrate g_ws, areaFactor, k_rot and the ESC area against a bench run of your own
// motor/ESC (steady winding rise at a known current and airflow) before trusting absolute temperatures.

import { packThermal } from './battery.js';

const SIGMA = 5.670374e-8;
const PR = 0.71;
export const THERMAL_DEFAULTS = {
  motor: { cuFrac: 0.3, cpCu: 385, cpStator: 600, gws: 12, areaFactor: 2, kSlip: 1.0, kRot: 0.1, emissivity: 0.85 },
  esc: { mass: 0.035, cp: 900, area: 0.006, placement: 'slipstream', kSlip: 1.0, emissivity: 0.85 },
  battery: { coreFrac: 0.85, kEff: 1.0, insulatedFrac: 0.3 },
  bay: { heatCap: 60, inletArea: 4e-4, kRam: 0.5, kWash: 0.05, cp: 1005 },
  limits: { winding: [120, 150], stator: [80, 100], esc: [90, 105], battCore: [55, 60], battSurf: [55, 60], bay: [60, 70] },
  couplePack: true,
  initialC: null,     // all nodes start at this temperature (°C; e.g. a sun-soaked vehicle), default ambient
};

function merge(a, b) {
  const o = { ...a };
  for (const [k, v] of Object.entries(b || {})) o[k] = v && typeof v === 'object' && !Array.isArray(v) && a[k] && typeof a[k] === 'object' && !Array.isArray(a[k]) ? merge(a[k], v) : v;
  return o;
}

/** Air thermal conductivity (W/m/K) and dynamic viscosity (Pa·s) at T (°C). */
export function airProps(Tc) {
  const T = Tc + 273.15;
  return { k: 0.0262 * (T / 300) ** 0.81, mu: 1.846e-5 * (T / 300) ** 0.7 };
}
/** Natural convection coefficient (W/m²/K), laminar, length scale L. */
export function hNatural(dT, L) { return 1.32 * (Math.abs(dT) / Math.max(L, 1e-3)) ** 0.25; }
/** Forced convection over a cylinder in cross-flow (Hilpert), W/m²/K. */
export function hCylinder(v, D, rho, Tfilm) {
  const { k, mu } = airProps(Tfilm);
  const Re = (rho * Math.abs(v) * D) / mu;
  if (Re < 0.4) return 0;
  const [C, m] = Re < 4 ? [0.989, 0.33] : Re < 40 ? [0.911, 0.385] : Re < 4000 ? [0.683, 0.466] : Re < 40000 ? [0.193, 0.618] : [0.027, 0.805];
  return (C * Re ** m * PR ** (1 / 3) * k) / D;
}
/**
 * Forced convection over a flat plate of length L, W/m²/K: laminar average below Re 5e5, mixed laminar–turbulent
 * average above (Incropera eq. 7.38, Nu = (0.037 Re^0.8 − 871) Pr^1/3: continuous at the transition Reynolds number).
 */
export function hPlate(v, L, rho, Tfilm) {
  const { k, mu } = airProps(Tfilm);
  const Re = (rho * Math.abs(v) * L) / mu;
  const Nu = Re < 5e5 ? 0.664 * Math.sqrt(Re) * PR ** (1 / 3) : (0.037 * Re ** 0.8 - 871) * PR ** (1 / 3);
  return (Nu * k) / L;
}
const combine = (hf, hn) => Math.cbrt(hf ** 3 + hn ** 3);
const radW = (eps, A, T, Tinf) => eps * SIGMA * A * ((T + 273.15) ** 4 - (Tinf + 273.15) ** 4);

/**
 * Thermal network for a built vehicle model.
 * @param {object} model buildVehicle output
 * @param {object} [cfg] overrides of THERMAL_DEFAULTS (nested), plus per-rotor `motors: [{ mass, area, D }]` /
 *   `escs: [{ mass, area, placement }]` and `battery.area`
 */
export class ThermalModel {
  constructor(model, cfg = {}) {
    this.cfg = merge(THERMAL_DEFAULTS, cfg);
    const c = this.cfg;
    const comps = model.components || [];
    const cadFor = (role, name) => comps.find((p) => p.cad && p.role === role && p.rotor === name);
    this.rotorNames = model.rotors.map((r) => r.name);
    this.motors = model.rotors.map((r, i) => {
      const cad = cadFor('motor', r.name);
      const o = (cfg.motors && cfg.motors[i]) || {};
      const m = o.mass ?? cad?.mass ?? r.motor?.mass ?? 0.15;
      const D = o.D ?? (cad?.dims ? Math.max(cad.dims[0], cad.dims[1], cad.dims[2]) : 0.056 * Math.cbrt(m / 0.17));
      const H = 0.55 * D;
      const Aext = o.area ?? cad?.area ?? Math.PI * D * H + (Math.PI * D * D) / 4;
      return { name: r.name, mass: m, D, Aext, Aint: c.motor.areaFactor * Aext, Cw: c.motor.cuFrac * m * c.motor.cpCu, Cs: (1 - c.motor.cuFrac) * m * c.motor.cpStator, Gws: c.motor.gws * m, Rotor: r.D || 0.3 };
    });
    this.escs = model.rotors.map((r, i) => {
      const cad = cadFor('esc', r.name);
      const o = (cfg.escs && cfg.escs[i]) || {};
      const m = o.mass ?? cad?.mass ?? c.esc.mass;
      const placement = o.placement ?? (cad ? (['avionics', 'fuselage'].includes(cad.group) ? 'bay' : 'slipstream') : c.esc.placement);
      return { mass: m, area: o.area ?? cad?.area ?? c.esc.area * Math.cbrt((m / c.esc.mass) ** 2), C: m * c.esc.cp, placement, L: Math.sqrt(o.area ?? cad?.area ?? c.esc.area) };
    });
    // battery
    const bt = model.battery || {};
    const th = packThermal(bt);
    const cadB = comps.filter((p) => p.cad && p.role === 'battery').reduce((a, p) => (!a || p.mass > a.mass ? p : a), null);
    const dims = cadB?.dims && cadB.dims.every((v) => v > 0) ? cadB.dims : bt.packDims || [0.14, 0.09, 0.075];
    const Apack = c.battery.area ?? cadB?.area ?? th.areaM2;
    const tMin = Math.min(...dims);
    this.batt = {
      Cc: c.battery.coreFrac * th.heatCapJK, Cs: (1 - c.battery.coreFrac) * th.heatCapJK, A: Apack, L: Math.max(...dims),
      Gcs: (c.battery.kEff * Apack) / (tMin / 2), Aexp: Apack * (1 - c.battery.insulatedFrac),
    };
    // fuselage wall (ventilated bay) from the builder parameters
    const f = model.params?.fuselage || {};
    const fl = f.length || 0.8, fw = f.width || 0.16, fh = f.height || 0.14;
    this.fus = { L: fl, Awall: 2 * (fl * fw + fl * fh) };
    this.avionicsW = model.avionicsPowerW || 0;
    this.n = model.rotors.length;
    // the cell block heats the pack; the wiring / connector part of the ohmic loss (battery.js wiringR) does not
    this.wiringR = model.battery?.wiringR ?? 0.003;
    // every node needs a positive, finite heat capacity (0 gave infinite sub-steps, a negative one cooled when heated)
    const caps = [...this.motors.flatMap((M) => [[`motor ${M.name} winding`, M.Cw], [`motor ${M.name} stator`, M.Cs]]),
      ...this.escs.map((E, i) => [`ESC ${this.rotorNames[i]}`, E.C]), ['battery core', this.batt.Cc], ['battery surface', this.batt.Cs], ['bay', c.bay.heatCap]];
    for (const [nm, C] of caps) if (!(Number.isFinite(C) && C > 0)) throw new Error(`ThermalModel: ${nm} heat capacity must be positive (got ${C}); check its mass / cp`);
    if (c.initialC != null && !Number.isFinite(Number(c.initialC))) throw new Error(`ThermalModel: initialC must be a number (got ${JSON.stringify(c.initialC)})`);
    this.reset(null);
  }

  /** Reset every node to `T0` (°C; default cfg.initialC, else the ambient passed to the first step). */
  reset(T0 = null) {
    const T = T0 ?? this.cfg.initialC;
    this.T = null;
    this._T0 = T == null ? null : Number(T);
    this.stats = null;
    this.events = [];
    this._flag = {};
    this.last = null;
  }

  _init(Tamb) {
    const T0 = Number.isFinite(this._T0) ? this._T0 : Tamb;
    this.T = { w: new Array(this.n).fill(T0), s: new Array(this.n).fill(T0), e: new Array(this.n).fill(T0), bc: T0, bs: T0, bay: T0 };
    const mk = () => ({ max: -Infinity, tMax: 0 });
    this.stats = { winding: this.T.w.map(mk), stator: this.T.s.map(mk), esc: this.T.e.map(mk), battCore: mk(), battSurf: mk(), bay: mk(), heatJ: { copper: 0, noload: 0, esc: 0, batt: 0, avionics: 0 }, timeOverLimitS: {} };
  }

  /**
   * Advance by dt (s) with the loads of the plant evaluation `ev` (model.evaluate) at ambient TambC and air density rho.
   * @param {object} [o] { battTempC: plant pack temperature (used to initialise the core when not coupled), t }
   * @returns snapshot (see snapshot())
   */
  step(dt, ev, TambC, rho, o = {}) {
    // the pack starts at the plant's pack temperature (e.g. the packTempC option), coupled or not, unless initialC is set
    if (!this.T) { this._init(TambC); if (!Number.isFinite(this._T0) && Number.isFinite(o.battTempC)) this.T.bc = this.T.bs = o.battTempC; }
    const c = this.cfg, T = this.T, n = this.n;
    const V = ev.airspeed || 0;
    const rot = ev.rotors || [];
    const vi = rot.map((r) => Math.abs(r?.vi || 0));
    const viMean = vi.length ? vi.reduce((a, b) => a + b, 0) / vi.length : 0;
    // heat inputs (W)
    const Pcu0 = rot.map((r) => Math.max(0, r?.Pcopper || 0));
    const Pnl = rot.map((r) => Math.max(0, r?.Pnoload || 0));
    const Pesc = rot.map((r) => Math.max(0, r?.Pesc || 0));
    const Ib = ev.elec?.Ibatt;
    const Pbatt = Math.max(0, (ev.elec?.Pohm ?? 0) - (Number.isFinite(Ib) ? Ib * Ib * this.wiringR : 0));
    // conductances at this operating point (frozen over the sub-steps)
    const vBay = c.bay.kRam * V + c.bay.kWash * viMean;
    const mdot = rho * c.bay.inletArea * vBay;
    const hOut = hPlate(V, this.fus.L, rho, TambC);
    const hBay = combine(hPlate(vBay, this.batt.L, rho, T.bay), hNatural(T.bs - T.bay, this.batt.L));
    // thin composite shell: inner film (bay air) in series with the outer film (free stream over the fuselage)
    const hIn = combine(hPlate(vBay, this.fus.L, rho, T.bay), hNatural(T.bay - TambC, 0.1));
    const hOutT = combine(hOut, hNatural(T.bay - TambC, this.fus.L));
    const Gwall = this.fus.Awall / (1 / Math.max(hIn, 0.5) + 1 / Math.max(hOutT, 0.5));
    const Gvent = mdot * c.bay.cp;
    const Gbs = hBay * this.batt.Aexp;
    const Gm = [], Ge = [], hm = [], he = [];
    for (let i = 0; i < n; i++) {
      const M = this.motors[i], r = rot[i] || {};
      const vm = Math.hypot(V, c.motor.kSlip * vi[i], c.motor.kRot * Math.abs(r.Omega || 0) * M.D / 2);
      hm[i] = combine(hCylinder(vm, M.D, rho, (T.s[i] + TambC) / 2), hNatural(T.s[i] - TambC, M.D));
      Gm[i] = { wa: hm[i] * M.Aint, sa: hm[i] * M.Aext };
      const E = this.escs[i];
      if (E.placement === 'bay') { he[i] = combine(hPlate(vBay, E.L, rho, T.bay), hNatural(T.e[i] - T.bay, E.L)); Ge[i] = he[i] * E.area; }
      else { const ve = Math.hypot(V, c.esc.kSlip * vi[i]); he[i] = combine(hPlate(ve, E.L, rho, TambC), hNatural(T.e[i] - TambC, E.L)); Ge[i] = he[i] * E.area; }
    }
    // explicit sub-steps within the stability bound
    let tauMin = Infinity;
    for (let i = 0; i < n; i++) {
      const M = this.motors[i];
      tauMin = Math.min(tauMin, M.Cw / (M.Gws + Gm[i].wa + 1e-9), M.Cs / (M.Gws + Gm[i].sa + 1e-9), this.escs[i].C / (Ge[i] + 1e-9));
    }
    tauMin = Math.min(tauMin, this.batt.Cs / (this.batt.Gcs + Gbs + 1e-9), this.batt.Cc / (this.batt.Gcs + 1e-9), c.bay.heatCap / (Gvent + Gwall + Gbs + 1e-9));
    const ns = Math.max(1, Math.ceil(dt / (0.5 * tauMin)));
    const h = dt / ns;
    let PcuSum = 0, PcuCorr = 0;
    for (let k = 0; k < ns; k++) {
      let Qbay = this.avionicsW + Gbs * (T.bs - T.bay);
      for (let i = 0; i < n; i++) {
        const M = this.motors[i];
        const Pcu = Pcu0[i] * (1 + 0.00393 * (T.w[i] - 25));
        if (k === 0) { PcuSum += Pcu; PcuCorr += Pcu - Pcu0[i]; }
        const qws = M.Gws * (T.w[i] - T.s[i]);
        const dW = (Pcu - qws - Gm[i].wa * (T.w[i] - TambC)) / M.Cw;
        const dS = (Pnl[i] + qws - Gm[i].sa * (T.s[i] - TambC) - radW(c.motor.emissivity, M.Aext, T.s[i], TambC)) / M.Cs;
        const E = this.escs[i];
        let qe;
        if (E.placement === 'bay') { qe = Ge[i] * (T.e[i] - T.bay); Qbay += qe; }
        else qe = Ge[i] * (T.e[i] - TambC) + radW(c.esc.emissivity, E.area, T.e[i], TambC);
        const dE = (Pesc[i] - qe) / E.C;
        T.w[i] += h * dW; T.s[i] += h * dS; T.e[i] += h * dE;
      }
      const qcs = this.batt.Gcs * (T.bc - T.bs);
      const dBc = (Pbatt - qcs) / this.batt.Cc;
      const dBs = (qcs - Gbs * (T.bs - T.bay)) / this.batt.Cs;
      const dBay = (Qbay - (Gvent + Gwall) * (T.bay - TambC)) / c.bay.heatCap;
      T.bc += h * dBc; T.bs += h * dBs; T.bay += h * dBay;
    }
    // stats, limits
    const st = this.stats, t = o.t ?? 0;
    st.heatJ.copper += PcuSum * dt; st.heatJ.noload += Pnl.reduce((a, b) => a + b, 0) * dt; st.heatJ.esc += Pesc.reduce((a, b) => a + b, 0) * dt;
    st.heatJ.batt += Pbatt * dt; st.heatJ.avionics += this.avionicsW * dt;
    const track = (key, idx, val, rec) => {
      if (val > rec.max) { rec.max = val; rec.tMax = t; }
      const [warn, lim] = c.limits[key];
      const id = idx == null ? key : `${key}[${idx}]`;
      if (val > lim) st.timeOverLimitS[id] = (st.timeOverLimitS[id] || 0) + dt;
      for (const [lvl, thr] of [['thermal-warning', warn], ['thermal-limit', lim]]) {
        const f = `${lvl}:${id}`;
        if (val > thr && !this._flag[f]) { this._flag[f] = true; this.events.push({ t, type: lvl, node: id, ...(idx != null ? { rotor: this.rotorNames[idx] } : {}), tempC: +val.toFixed(1), thresholdC: thr }); }
      }
    };
    for (let i = 0; i < n; i++) { track('winding', i, T.w[i], st.winding[i]); track('stator', i, T.s[i], st.stator[i]); track('esc', i, T.e[i], st.esc[i]); }
    track('battCore', null, T.bc, st.battCore); track('battSurf', null, T.bs, st.battSurf); track('bay', null, T.bay, st.bay);
    this.last = { hMotor: hm, hEsc: he, hBay, vBay, ventWK: Gvent, wallWK: Gwall, copperCorrectionW: PcuCorr, Pbatt, substeps: ns };
    return this.snapshot();
  }

  /** Current temperatures (°C) and the last step's convection state. */
  snapshot() {
    if (!this.T) return null;
    const T = this.T;
    return {
      winding: T.w.slice(), stator: T.s.slice(), esc: T.e.slice(), battCore: T.bc, battSurf: T.bs, bay: T.bay,
      hottestWinding: Math.max(...T.w), hottestEsc: Math.max(...T.e), ...(this.last ? { conv: this.last } : {}),
    };
  }

  /** Run summary: peak temperature per node (°C, time), heat totals (J), time over the limits (s), and the limits. */
  summary() {
    if (!this.stats) return null;
    const st = this.stats, r1 = (x) => +x.toFixed(1);
    const peak = (a) => a.map((s, i) => ({ rotor: this.rotorNames[i], maxC: r1(s.max), t: r1(s.tMax) }));
    return {
      winding: peak(st.winding), stator: peak(st.stator), esc: peak(st.esc),
      battCore: { maxC: r1(st.battCore.max), t: r1(st.battCore.tMax) }, battSurf: { maxC: r1(st.battSurf.max), t: r1(st.battSurf.tMax) }, bay: { maxC: r1(st.bay.max), t: r1(st.bay.tMax) },
      final: this.snapshot(), heatJ: Object.fromEntries(Object.entries(st.heatJ).map(([k, v]) => [k, Math.round(v)])), timeOverLimitS: st.timeOverLimitS,
      limits: this.cfg.limits, coupledPack: !!this.cfg.couplePack, events: this.events.slice(),
    };
  }

  /**
   * Steady-state temperatures at a constant operating point (same loads and airflow), by integrating to equilibrium.
   * Useful for ratings: e.g. steadyState({ rotors: [{ Pcopper, Pnoload, Pesc, vi, Omega }], airspeed, elec: { Pohm } }).
   */
  // The pack's time constant is hours, so the march uses growing steps (5 s → 600 s; the explicit sub-steps keep it
  // stable) and stops when every node, battery surface included, changes by less than `tol` K/s. `converged` says
  // whether it got there within tMax simulated seconds.
  steadyState(ev, TambC = 25, rho = 1.2, { tMax = 2e6, tol = 1e-6 } = {}) {
    const save = { T: this.T, stats: this.stats, events: this.events, flag: this._flag, last: this.last };
    this.T = null; this._flag = {}; this.events = [];
    let prev = null, t = 0, dt = 5, converged = false;
    while (t < tMax) {
      const s = this.step(dt, ev, TambC, rho, { t });
      const v = [...s.winding, ...s.stator, ...s.esc, s.battCore, s.battSurf, s.bay];
      if (!v.every(Number.isFinite)) break;
      if (prev && v.every((x, i) => Math.abs(x - prev[i]) < tol * dt)) { converged = true; break; }
      prev = v; t += dt; dt = Math.min(600, dt * 1.5);
    }
    const out = { ...this.snapshot(), converged, tSettleS: t };
    Object.assign(this, { T: save.T, stats: save.stats, events: save.events, _flag: save.flag, last: save.last });
    return out;
  }
}
