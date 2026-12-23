// battery.js — state-less battery pack helper (SPEC §2.4). The integrated state (used charge, Ah) lives
// in SimState.usedAh; this module maps it to SoC, open-circuit voltage and loaded terminal voltage.
//
// MODEL (per cell, research 01 §5):
//   OCV(SoC): 15-point tables at 25 °C (rested, C/20) for NMC/NCA 21700 Li-ion (Molicel P45B/P50B, Samsung
//             50S class; shape of the LG M50 data, Chen et al. J. Electrochem. Soc. 167:080534, 2020) and LCO
//             LiPo; piecewise-linear interpolation (monotonic by construction).
//   R_cell(T, SoC) = R25 · exp[B (1/T − 1/298.15)] · f_SoC(SoC)       (Arrhenius, B = 2000 K default
//             ⇒ ×2.44 at −10 °C, ×1.86 at 0 °C, ×0.72 at 40 °C; research allows B = 1500–3000 K, SPEC asks
//             "≈2× at −10 °C", research 01 quotes ×2.67 with B = 2200 K, research 05 ×2.5).
//             f_SoC = 1 + 1.5·(1 − smoothstep(0, 0.2, SoC)) + 0.1·smoothstep(0.9, 1, SoC) models the rise of
//             polarisation resistance at the ends (research 01: ×1.5 below 15 %, ×1.1 above 90 %; the low-end
//             factor reaches ×2.5 at 0 % so that a 1C discharge to 3.0 V delivers ≈ 96 % of rated Ah).
//             R25 = spec.cellR0 = the 10-s DC resistance (R0 + R1 of the 1-RC Thevenin model; no RC dynamics).
//   Capacity factor vs temperature (intrinsic, without the IR sag that is modelled explicitly):
//             −30: 0.60, −20: 0.80, −10: 0.90, 0: 0.95, 10: 0.975, 25: 1.00, 40: 1.01 (research 01 gives 0.93
//             at −10 °C intrinsic, datasheets ≈ 0.85 incl. sag; 0.90 meets SPEC's "≈85–90 %").
//   Pack:     S series × P parallel; I_cell = I/P;  R_pack = (S/P)·R_cell + R_wiring (default 3 mΩ);
//             V_term = S·OCV(SoC) − I·R_pack  (never below 0).
//   SoC(usedAh) = 1 − usedAh / capacityAh(T)   (clamped to [0, 1]); no Peukert term (sag is explicit).
//   nominalWh  = S·P·cellAh·V_nom (label energy: 3.6 V Li-ion, 3.7 V LiPo).
//   usableWh   = ∫ V_term dQ from SoC = 1 to the SoC where the loaded voltage at the reference current
//                (1C, i.e. P·cellAh amps) reaches the cutoff, at the battery temperature.
//   mass       = S·P·cellMass·(1 + overhead)  (overhead 10 % for 21700 packs — research 05 uses 1.848 kg for
//                24 P45B cells — and 6 % for LiPo).
// THERMAL (lumped pack, research 01 §5.3; model.js integrates the pack temperature as a state, state.battTempC):
//   C_th dT/dt = I²·R_cells(T, SoC) − hA·(T − T_amb)
//   R_cells = (S/P)·R_cell(T, SoC) (the I²R heat generated inside the cells; wiring/connector loss is mostly outside the
//             cell block and is not counted). Entropic (reversible) heat I·T·dU/dT neglected (|dU/dT| ≲ 0.1 mV/K:
//             < 5 % of the I²R term above 1C).
//   C_th = n·m_cell·c_p,cell + m_overhead·c_p,oh, c_p,cell = spec.cellCp ?? 1000 J/(kg K) (Li-ion/LiPo 900–1100,
//          research 01: 1050), overhead (nickel strip, holders, wrap, BMS, leads; 400–1400 J/(kg K)) at 600 J/(kg K).
//   hA = spec.packHA (W/K), else h·A_pack with h = spec.packH ?? 15 W/(m² K) (weak forced convection: a pack in the
//        fuselage with some cooling air; sealed/insulated ≈ 5, ducted ≈ 30–50) and A_pack the outer surface of the cell
//        block (spec.packDims [m] if given — the builder passes its box — else the S×P 21700 layout, 21.5 mm pitch,
//        75 mm high, or for LiPo a 1.6:1:0.6 slab of the cell volume at 2200 kg/m³).
//   Defaults for 6S4P P45B: C_th ≈ 1.78 kJ/K, hA ≈ 0.93 W/K, τ_th = C_th/hA ≈ 32 min. Self-heating examples
//   (start at ambient): 4C at −10 °C (18 A/cell, R_cell 37 mΩ) ⇒ ≈ +9.6 K/min (research 01: +8 K/min); hover at 25 °C
//   (≈ 12 A/cell) ⇒ +1.9 K/min; cruise (≈ 2.5 A/cell) ⇒ steady rise ≈ +2.4 K.
//   Capacity factor and resistance follow the PACK temperature (createBattery(...).socAt / terminalVoltageAt /
//   packRAt; the plain soc/terminalVoltage/packR use the construction temperature). Exports packThermal(spec) and
//   packTempRate(TpackC, Ipack, TambC, spec, soc) for standalone use (endurance estimates).
// CHARGE STATE (physics audit F19). The integrated, CONSERVED state is the charge drawn usedAh (∫I dt; regeneration
//   lowers it). Two derived fractions, never mixed up:
//     socEc(usedAh)      = 1 − usedAh / C_nom            electrochemical SoC (C_nom = P·cellAh, rated at 25 °C). The OCV is
//                          a function of socEc ONLY: warming or cooling the pack never changes socEc or the OCV.
//     socDel(usedAh, T)  = 1 − usedAh / C_del(T)         fraction of the DELIVERABLE charge left, C_del = capacityFactor(T)·C_nom.
//                          The intrinsic cold-capacity loss (slow diffusion) is a deliverable-capacity / cutoff effect: the
//                          end-of-discharge polarisation rise f_SoC acts on socDel, and socDel ≤ 0 is "exhausted" (no further
//                          discharge, battery limits below). A warming pack gets deliverable capacity back (socDel rises)
//                          while socEc, the OCV and the charge already drawn stay exactly as they were.
//   stateAt(usedAh, T) returns both plus OCV and R; terminalVoltageQ(usedAh, I, T) = S·OCV(socEc) − I·R(socDel, T).
//   The single-argument helpers soc / packOCV / packR / terminalVoltage / socAtCutoff keep their old one-SoC form (exact at
//   25 °C, where socEc = socDel); `soc(usedAh)` is the deliverable fraction at the construction temperature (display value).
// OPERATING LIMITS (audit F02) — limitsAt(usedAh, T), shared by the dynamic plant (model.js), trim, static T/W and the
//   endurance budgets (performance.js):
//     discharge, continuous rating  IdisCont = P·maxCellA·f_dis(T)       reported (warning, time above it), not a cutoff
//     discharge, enforced limit     IdisMax  = P·(maxCellPulseA ?? maxCellA)·f_dis(T)·f_exh(socDel)   BMS/ESC current
//                                   limit: the plant sheds motor load to stay below it (no pulse rating was found for the
//                                   P45B, so by default the enforced limit equals the continuous rating — conservative)
//       f_dis(T) = 1 on [−40, 60] °C, → 0 at the 80 °C cell cut-off (datasheet: 45 A continuous with an 80 °C cut-off),
//       0 below −40 °C;  f_exh = clamp(socDel / 0.005, 0, 1): no discharge once the deliverable charge is used up
//     charge acceptance             IchgMax  = P·cellAh·c_chg(T)·f_full — regeneration beyond it is DISSIPATED in the ESC /
//                                   motor windings, not stored. c_chg = 1C on [10, 45] °C, 0.5C on [0, 10] and [45, 60] °C, 0
//                                   below 0 °C and above 60 °C (conservative: the P45B data sheets quoted by vendors give 4.5 A
//                                   standard / 9–13.5 A maximum charge over 0–60 °C, ≤ 4.5 A below 10 °C; Molicel's own pages
//                                   could not be fetched for this audit). f_full = clamp(usedAh / (0.002·C_nom), 0, 1): a full
//                                   pack accepts nothing, so socEc never exceeds 1.
//     voltages                      Vcut = S·cutoffPerCell  OPERATING cutoff (preset, 3.0 V Li-ion): warning state, time below
//                                   it reported; the mission budgets must land above it (loaded voltage)
//                                   Vmin = S·minCellV  ABSOLUTE floor (2.5 V Li-ion = the usual Molicel discharge end voltage,
//                                   3.0 V LiPo): the ESCs' low-voltage limiting sheds load so the loaded voltage never goes below
//                                   it; Vmax = S·maxCellV (4.20 V) charge-voltage ceiling.
//     exhausted (socDel ≤ 0) and full (usedAh ≤ 0) flags.
// CURRENT RATING: maxCurrent = P·maxCellA (datasheet continuous rating, P45B 45 A with an 80 °C cutoff).
// Neglected: RC relaxation (R25 is the 10-s DCR), ageing, cell-to-cell imbalance and temperature gradients.

import { clamp, smoothstep, interp1 } from '../core/math.js';

const SOC_PTS = [0.0, 0.02, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 0.95, 1.00];

export const CHEMISTRY = {
  liion: {
    // NMC/NCA 21700 (P45B/P50B/50S class), research 01 §5.2
    ocv: [2.70, 3.08, 3.24, 3.36, 3.43, 3.48, 3.56, 3.61, 3.67, 3.76, 3.85, 3.94, 4.04, 4.10, 4.18],
    vNom: 3.6, cutoff: 3.0, cellR0: 0.012, cellAh: 4.5, cellMass: 0.070, maxCellA: 45, overhead: 0.10,
    minCellV: 2.5, maxCellV: 4.20,
  },
  lipo: {
    // LCO pouch (4.20 V), research 01 §5.2
    ocv: [3.00, 3.40, 3.55, 3.65, 3.70, 3.73, 3.77, 3.80, 3.84, 3.87, 3.95, 4.02, 4.11, 4.15, 4.20],
    vNom: 3.7, cutoff: 3.5, cellR0: 0.003, cellAh: 16, cellMassPerAh: 0.0206, maxC: 20, overhead: 0.06,
    minCellV: 3.0, maxCellV: 4.20,
  },
};

const CAP_T = { t: [-30, -20, -10, 0, 10, 25, 40, 60], f: [0.60, 0.80, 0.90, 0.95, 0.975, 1.0, 1.01, 1.0] };
const B_DEFAULT = 2000; // K
const T25 = 298.15;

/** Capacity factor vs temperature (°C). */
export function capacityFactor(tempC) {
  return interp1(CAP_T.t, CAP_T.f, tempC);
}
/** Resistance factor vs temperature (°C), Arrhenius with activation temperature B (K). */
export function resistanceFactor(tempC, B = B_DEFAULT) {
  const T = Math.max(tempC, -60) + 273.15;
  return Math.exp(B * (1 / T - 1 / T25));
}
/** SoC dependence of the internal resistance (≥ 1). */
export function socResistanceFactor(soc) {
  return 1 + 1.5 * (1 - smoothstep(0, 0.2, soc)) + 0.1 * smoothstep(0.9, 1.0, soc);
}

// Operating-limit temperature dependence (see header, OPERATING LIMITS): charge C-rate and discharge derating factor.
const CHG_T = { t: [-0.5, 0, 9.5, 10, 45, 45.5, 59.5, 60], c: [0, 0.5, 0.5, 1, 1, 0.5, 0.5, 0] };
const DIS_T = { t: [-40.5, -40, 60, 80], f: [0, 1, 1, 0] };
export const EXHAUST_BAND = 0.005;   // socDel band over which the enforced discharge limit ramps to 0
export const FULL_BAND = 0.002;      // usedAh / C_nom band over which the charge acceptance ramps to 0
/** Allowed charge current as a C-rate at cell temperature T (°C): 1C on 10–45 °C, 0.5C on 0–10 / 45–60 °C, else 0. */
export function chargeCRate(tempC) { return interp1(CHG_T.t, CHG_T.c, tempC); }
/** Discharge-current derating vs cell temperature (1 on −40…60 °C, linear to 0 at the 80 °C cut-off). */
export function dischargeDerate(tempC) { return interp1(DIS_T.t, DIS_T.f, tempC); }

// ------------------------------------------------------------------------------------------ thermal
const CP_CELL_DEFAULT = 1000;     // J/(kg K)
const CP_OVERHEAD = 600;          // J/(kg K)
const H_PACK_DEFAULT = 15;        // W/(m² K)
const CELL_PITCH_21700 = 0.0215, CELL_H_21700 = 0.075;

function resolveSpec(spec) {
  const chem = CHEMISTRY[spec.chemistry] ? spec.chemistry : 'liion';
  const C = CHEMISTRY[chem];
  const S = spec.S ?? 6, P = spec.P ?? 1;
  const cellAh = spec.cellAh ?? C.cellAh;
  return {
    chem, C, S, P, cellAh,
    cellR25: spec.cellR0 ?? C.cellR0,
    cellMass: spec.cellMass ?? C.cellMass ?? C.cellMassPerAh * cellAh,
    overhead: spec.overhead ?? spec.overheadFrac ?? C.overhead,
    B: spec.arrheniusB ?? B_DEFAULT,
  };
}

/**
 * Lumped thermal parameters of a pack: { heatCapJK (J/K), hAWK (W/K), areaM2 } (see header for the defaults).
 */
export function packThermal(spec) {
  const r = resolveSpec(spec);
  const n = Math.round(r.S) * Math.round(r.P);
  const mCells = n * r.cellMass;
  const heatCapJK = mCells * (spec.cellCp > 0 ? spec.cellCp : CP_CELL_DEFAULT) + mCells * r.overhead * CP_OVERHEAD;
  let dims = Array.isArray(spec.packDims) && spec.packDims.length === 3 && spec.packDims.every((v) => v > 0) ? spec.packDims : null;
  if (!dims) {
    if (r.chem === 'lipo') {
      const V = mCells / 2200;                       // m³ (LiPo pouch ≈ 2.2 kg/l)
      const k = Math.cbrt(V / (1.6 * 1 * 0.6));
      dims = [1.6 * k, k, 0.6 * k];
    } else dims = [Math.round(r.S) * CELL_PITCH_21700 + 0.01, Math.round(r.P) * CELL_PITCH_21700 + 0.01, CELL_H_21700];
  }
  const areaM2 = 2 * (dims[0] * dims[1] + dims[1] * dims[2] + dims[2] * dims[0]);
  const hAWK = spec.packHA > 0 ? spec.packHA : (spec.packH > 0 ? spec.packH : H_PACK_DEFAULT) * areaM2;
  return { heatCapJK, hAWK, areaM2 };
}

/**
 * Pack temperature rate dT/dt (K/s) of the lumped model C_th dT/dt = I²(S/P)R_cell(T, SoC) − hA(T − T_amb).
 * @param TpackC pack temperature (°C)   @param Ipack pack current (A, either sign)   @param TambC ambient (°C)
 * @param spec battery spec (SPEC §2.4 + optional cellCp, packHA, packH, packDims)   @param soc (default 0.5)
 */
export function packTempRate(TpackC, Ipack, TambC, spec, soc = 0.5) {
  const th = packThermal(spec);
  const r = resolveSpec(spec);
  const Rcells = (r.S / r.P) * r.cellR25 * resistanceFactor(TpackC, r.B) * socResistanceFactor(soc);
  return (Ipack * Ipack * Rcells - th.hAWK * (TpackC - TambC)) / th.heatCapJK;
}

/**
 * Create a battery helper.
 * spec = { chemistry: 'liion'|'lipo', S, P, cellAh, cellR0 (Ω @25°C), cellMass, cutoffPerCell, maxCellA,
 *          wiringR?, overhead? (alias overheadFrac), arrheniusB?, cellVnom? }
 */
export function createBattery(spec, tempC = 25) {
  const chem = CHEMISTRY[spec.chemistry] ? spec.chemistry : 'liion';
  const C = CHEMISTRY[chem];
  const S = spec.S ?? 6, P = spec.P ?? 1;
  const cellAh = spec.cellAh ?? C.cellAh;
  const cellR25 = spec.cellR0 ?? C.cellR0;
  const cellMass = spec.cellMass ?? C.cellMass ?? C.cellMassPerAh * cellAh; // LiPo ≈ 180 Wh/kg (cell)
  const cutoffPerCell = spec.cutoffPerCell ?? C.cutoff;
  const maxCellA = spec.maxCellA ?? C.maxCellA ?? C.maxC * cellAh;
  const wiringR = spec.wiringR ?? 0.003;
  const overhead = spec.overhead ?? spec.overheadFrac ?? C.overhead;
  const vNom = spec.cellVnom ?? C.vNom;
  const B = spec.arrheniusB ?? B_DEFAULT;
  const ocvTab = C.ocv;

  const fT = resistanceFactor(tempC, B);
  const capF = capacityFactor(tempC);
  const capacityAh = P * cellAh * capF;

  const cellOCV = (soc) => interp1(SOC_PTS, ocvTab, soc);
  const cellR = (soc = 0.5) => cellR25 * fT * socResistanceFactor(soc);
  const packOCV = (soc) => S * cellOCV(soc);
  const packR = (soc = 0.5) => (S / P) * cellR(soc) + wiringR;
  const terminalVoltage = (soc, I) => Math.max(0, packOCV(soc) - I * packR(soc));
  const socFromUsed = (usedAh) => clamp(1 - usedAh / capacityAh, 0, 1);

  /** SoC at which the loaded voltage at pack current I reaches the cutoff (bisection, monotone). */
  function socAtCutoff(I) {
    const Vc = S * cutoffPerCell;
    if (terminalVoltage(1, I) <= Vc) return 1;
    if (terminalVoltage(0, I) >= Vc) return 0;
    let lo = 0, hi = 1;
    for (let it = 0; it < 60; it++) {
      const mid = 0.5 * (lo + hi);
      if (terminalVoltage(mid, I) > Vc) hi = mid; else lo = mid;
    }
    return 0.5 * (lo + hi);
  }
  /** Energy delivered to the load (Wh) at constant pack current I from SoC 1 to cutoff (Simpson, 200 steps). */
  function usableWhAt(I) {
    const s0 = socAtCutoff(I);
    const n = 200, h = (1 - s0) / n;
    let sum = 0;
    for (let k = 0; k <= n; k++) {
      const s = s0 + k * h;
      const w = k === 0 || k === n ? 1 : k % 2 ? 4 : 2;
      sum += w * terminalVoltage(s, I);
    }
    return ((sum * h) / 3) * capacityAh;
  }
  /** Open-circuit energy content between SoC a and b (Wh). */
  function ocvEnergyWh(a = 0, b = 1) {
    const n = 400, h = (b - a) / n;
    let sum = 0;
    for (let k = 0; k <= n; k++) {
      const w = k === 0 || k === n ? 1 : k % 2 ? 4 : 2;
      sum += w * packOCV(a + k * h);
    }
    return ((sum * h) / 3) * capacityAh;
  }

  const Iref = P * cellAh; // 1C
  const usableWh = usableWhAt(Iref);
  const socCut = socAtCutoff(Iref);

  // pack-temperature-aware versions (thermal state integrated by model.js)
  const th = packThermal(spec);
  const capacityAhAt = (TC) => P * cellAh * capacityFactor(TC);
  const packRAt = (soc, TC) => (S / P) * cellR25 * resistanceFactor(TC, B) * socResistanceFactor(soc) + wiringR;
  const socAt = (usedAh, TC) => clamp(1 - usedAh / capacityAhAt(TC), 0, 1);
  const terminalVoltageAt = (soc, I, TC) => Math.max(0, packOCV(soc) - I * packRAt(soc, TC));
  const tempRate = (TC, I, TambC, soc = 0.5) =>
    (I * I * (S / P) * cellR25 * resistanceFactor(TC, B) * socResistanceFactor(soc) - th.hAWK * (TC - TambC)) / th.heatCapJK;

  // ---- conserved-charge API (header, CHARGE STATE) and operating limits (OPERATING LIMITS)
  const nominalAh = P * cellAh;
  const minCellV = spec.minCellV ?? C.minCellV ?? 2.5;
  const maxCellV = spec.maxCellV ?? C.maxCellV ?? 4.2;
  const maxCellPulseA = spec.maxCellPulseA > 0 ? spec.maxCellPulseA : maxCellA;
  const socEcOf = (usedAh) => 1 - usedAh / nominalAh;
  const socDelOf = (usedAh, TC = tempC) => 1 - usedAh / capacityAhAt(TC);
  /** Pack OCV at conserved charge drawn usedAh (from the electrochemical SoC; temperature independent). */
  const ocvQ = (usedAh) => packOCV(clamp(1 - usedAh / nominalAh, 0, 1));
  /** Pack resistance (cells + wiring) at usedAh and pack temperature TC (end-of-discharge rise on the deliverable SoC). */
  const packRQ = (usedAh, TC = tempC) =>
    (S / P) * cellR25 * resistanceFactor(TC, B) * socResistanceFactor(clamp(1 - usedAh / capacityAhAt(TC), 0, 1)) + wiringR;
  /** Cell-block resistance only (the I²R that heats the cells; wiring excluded). */
  const cellsRQ = (usedAh, TC = tempC) => packRQ(usedAh, TC) - wiringR;
  const terminalVoltageQ = (usedAh, I, TC = tempC) => ocvQ(usedAh) - I * packRQ(usedAh, TC);
  /** Pack temperature rate at usedAh (lumped model, cell I²R only). */
  const tempRateQ = (TC, I, TambC, usedAh) => (I * I * cellsRQ(usedAh, TC) - th.hAWK * (TC - TambC)) / th.heatCapJK;
  function stateAt(usedAh, TC = tempC) {
    const cap = capacityAhAt(TC);
    return { usedAh, socEc: 1 - usedAh / nominalAh, socDel: 1 - usedAh / cap, deliverableAh: cap, ocv: ocvQ(usedAh), R: packRQ(usedAh, TC), tempC: TC };
  }
  /**
   * Operating limits at conserved charge usedAh and pack temperature TC (header, OPERATING LIMITS). Writes into `out`
   * (allocation-free use from the plant). Currents are pack currents (A, ≥ 0), voltages pack terminal voltages (V).
   */
  function limitsAt(usedAh, TC = tempC, out = {}) {
    const sDel = 1 - usedAh / capacityAhAt(TC);
    const fDis = dischargeDerate(TC);
    const fEx = clamp(sDel / EXHAUST_BAND, 0, 1);
    const fFull = clamp(usedAh / (FULL_BAND * nominalAh), 0, 1);
    out.IdisCont = P * maxCellA * fDis;
    out.IdisMax = P * maxCellPulseA * fDis * fEx;
    out.IchgMax = nominalAh * chargeCRate(TC) * fFull;
    out.Vcut = S * cutoffPerCell;
    out.Vmin = S * minCellV;
    out.Vmax = S * maxCellV;
    out.exhausted = sDel <= 0;
    out.full = usedAh <= 0;
    out.socDel = sDel;
    return out;
  }
  /** Conserved charge drawn (Ah) at which the loaded voltage at constant pack current I reaches the operating cutoff, or the
   *  deliverable charge C_del(TC) if that comes first (exhausted). Bisection; 0 if already below at full charge. */
  function chargeAtCutoff(I, TC = tempC, Vc = S * cutoffPerCell) {
    const qMax = capacityAhAt(TC);
    const v = (q) => terminalVoltageQ(q, I, TC);
    if (v(0) <= Vc) return 0;
    if (v(qMax) >= Vc) return qMax;
    let lo = 0, hi = qMax;
    for (let it = 0; it < 60; it++) { const mid = 0.5 * (lo + hi); if (v(mid) > Vc) lo = mid; else hi = mid; }
    return 0.5 * (lo + hi);
  }
  /** Energy delivered at the terminals (Wh) at constant pack current I from full charge to chargeAtCutoff (Simpson). */
  function usableWhQ(I, TC = tempC) {
    const q1 = chargeAtCutoff(I, TC), n = 200, h = q1 / n;
    let sum = 0;
    for (let k = 0; k <= n; k++) sum += (k === 0 || k === n ? 1 : k % 2 ? 4 : 2) * terminalVoltageQ(k * h, I, TC);
    return (sum * h) / 3;
  }

  return {
    spec: { ...spec }, chemistry: chem, tempC, S, P,
    capacityAh,
    nominalWh: S * P * cellAh * vNom,
    usableWh,
    usableAh: capacityAh * (1 - socCut),
    cutoffV: S * cutoffPerCell,
    maxCurrent: P * maxCellA,
    mass: S * P * cellMass * (1 + overhead),
    resistanceFactorT: fT,
    capacityFactorT: capF,
    packOCV, packR, cellOCV, cellR, terminalVoltage,
    soc: socFromUsed,
    // thermal / pack-temperature-aware API
    heatCapJK: th.heatCapJK, hAWK: th.hAWK, maxCellA,
    capacityAhAt, packRAt, socAt, terminalVoltageAt, tempRate,
    // conserved-charge API and operating limits (F02 / F19)
    nominalAh, minCellV, maxCellV, maxCellPulseA, cutoffPerCell, wiringR,
    socEc: socEcOf, socDel: socDelOf, ocvQ, packRQ, cellsRQ, terminalVoltageQ, tempRateQ, stateAt, limitsAt,
    chargeAtCutoff, usableWhQ,
    cellCurrent: (I) => I / P,
    socAtCutoff, usableWhAt, ocvEnergyWh,
    /** Remaining energy to cutoff (Wh) from state of charge soc at the 1C reference current. */
    remainingWh(soc) {
      if (soc <= socCut) return 0;
      const n = 100, h = (soc - socCut) / n;
      let sum = 0;
      for (let k = 0; k <= n; k++) {
        const w = k === 0 || k === n ? 1 : k % 2 ? 4 : 2;
        sum += w * terminalVoltage(socCut + k * h, Iref);
      }
      return ((sum * h) / 3) * capacityAh;
    },
  };
}
