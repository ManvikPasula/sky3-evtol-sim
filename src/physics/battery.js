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
// CURRENT RATING: maxCurrent = P·maxCellA (datasheet continuous rating, P45B 45 A with an 80 °C cutoff). It is NOT
//   enforced; model.js reports the cell current and the exceedance (eval.battOverCurrent) so it can be observed.
// Neglected: RC relaxation (R25 is the 10-s DCR), ageing, cell-to-cell imbalance and temperature gradients.

import { clamp, smoothstep, interp1 } from '../core/math.js';

const SOC_PTS = [0.0, 0.02, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 0.95, 1.00];

export const CHEMISTRY = {
  liion: {
    // NMC/NCA 21700 (P45B/P50B/50S class), research 01 §5.2
    ocv: [2.70, 3.08, 3.24, 3.36, 3.43, 3.48, 3.56, 3.61, 3.67, 3.76, 3.85, 3.94, 4.04, 4.10, 4.18],
    vNom: 3.6, cutoff: 3.0, cellR0: 0.012, cellAh: 4.5, cellMass: 0.070, maxCellA: 45, overhead: 0.10,
  },
  lipo: {
    // LCO pouch (4.20 V), research 01 §5.2
    ocv: [3.00, 3.40, 3.55, 3.65, 3.70, 3.73, 3.77, 3.80, 3.84, 3.87, 3.95, 4.02, 4.11, 4.15, 4.20],
    vNom: 3.7, cutoff: 3.5, cellR0: 0.003, cellAh: 16, cellMassPerAh: 0.0206, maxC: 20, overhead: 0.06,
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
