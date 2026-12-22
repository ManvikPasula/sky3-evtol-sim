// Tests for src/physics/battery.js — OCV tables, temperature effects, sag, usable energy.
// References: research 01 §5 (Molicel P45B datasheet [S], OCV tables [M], worked example §5.4),
// SPEC §2.4, research 05 (6S4P P45B pack, 1.848 kg).
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  createBattery, CHEMISTRY, capacityFactor, resistanceFactor, socResistanceFactor, packThermal, packTempRate,
} from '../src/physics/battery.js';

// 6S4P Molicel P45B (research 01 §5.1: 4.5 Ah, 3.6 V nominal, 10-s DCR ≈ 12 mΩ, 45 A, ≈ 70 g)
const P45B_6S4P = { chemistry: 'liion', S: 6, P: 4, cellAh: 4.5, cellR0: 0.012, cellMass: 0.070, cutoffPerCell: 3.0, maxCellA: 45 };
// 6S1P 16 Ah LiPo (research 01 §5.3: R0 + R1 ≈ 3 mΩ for the 20 Ah class)
const LIPO_6S16 = { chemistry: 'lipo', S: 6, P: 1, cellAh: 16, cellR0: 0.003, cutoffPerCell: 3.5 };

test('OCV tables: ≥ 11 points, strictly monotonic, research 01 §5.2 values, pack = S × cell', () => {
  for (const [name, C] of Object.entries(CHEMISTRY)) {
    assert.ok(C.ocv.length >= 11, `${name}: ${C.ocv.length} points`);
    for (let i = 1; i < C.ocv.length; i++) assert.ok(C.ocv[i] > C.ocv[i - 1], `${name} table not increasing at ${i}`);
  }
  const b = createBattery(P45B_6S4P, 25);
  let prev = -Infinity;
  for (let s = 0; s <= 1 + 1e-12; s += 0.001) {
    const v = b.cellOCV(s);
    assert.ok(v > prev, `OCV not increasing at SoC ${s}`);
    prev = v;
    assert.ok(Math.abs(b.packOCV(s) - 6 * v) < 1e-12);
  }
  // research table points (Li-ion NMC/NCA 21700 row and LiPo LCO row)
  const li = { 1: 4.18, 0.9: 4.04, 0.5: 3.67, 0.2: 3.48, 0.1: 3.36, 0: 2.70 };
  for (const [s, v] of Object.entries(li)) assert.ok(Math.abs(b.cellOCV(+s) - v) < 1e-12);
  const lp = createBattery(LIPO_6S16, 25);
  const lpo = { 1: 4.2, 0.5: 3.84, 0.2: 3.73, 0: 3.0 };
  for (const [s, v] of Object.entries(lpo)) assert.ok(Math.abs(lp.cellOCV(+s) - v) < 1e-12);
  // clamped outside [0, 1]
  assert.equal(b.cellOCV(-0.1), 2.7);
  assert.equal(b.cellOCV(1.2), 4.18);
});

test('energy: ∫OCV dQ matches the label energy (Li-ion ±3 %, LiPo ±5 %); usable energy to cutoff', () => {
  const b = createBattery(P45B_6S4P, 25);
  assert.ok(Math.abs(b.capacityAh - 18) < 1e-12);
  assert.ok(Math.abs(b.nominalWh - 388.8) < 1e-9, '24 × 16.2 Wh');
  const eOcv = b.ocvEnergyWh(0, 1);
  // exact trapezoid integral of the piecewise-linear table (independent check of the Simpson integration)
  const C = CHEMISTRY.liion, x = [0, 0.02, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 0.95, 1.0];
  let mean = 0;
  for (let i = 1; i < x.length; i++) mean += 0.5 * (C.ocv[i] + C.ocv[i - 1]) * (x[i] - x[i - 1]);
  assert.ok(Math.abs(eOcv - 6 * mean * 18) < 0.05, `Simpson ${eOcv} vs exact ${6 * mean * 18}`);
  const errLi = eOcv / b.nominalWh - 1;
  assert.ok(Math.abs(errLi) <= 0.03, `Li-ion ∫OCV dQ ${eOcv.toFixed(1)} Wh vs ${b.nominalWh} (${(100 * errLi).toFixed(1)} %)`);
  // LiPo: the label's 3.7 V is conservative; the common RC resting chart averages ≈ 3.85 V (+4 %)
  const lp = createBattery(LIPO_6S16, 25);
  const errLp = lp.ocvEnergyWh() / lp.nominalWh - 1;
  assert.ok(errLp > 0 && errLp <= 0.05, `LiPo ${(100 * errLp).toFixed(1)} %`);
  // usable energy at 1C to the 3.0 V loaded cutoff: less than the OCV energy, ≥ 90 % of label at 25 °C
  assert.ok(b.usableWh < eOcv && b.usableWh > 0.9 * b.nominalWh && b.usableWh < 1.03 * b.nominalWh);
  // research 01 §5.3 check: 1C discharge to 3.0 V delivers 92–97 % of rated Ah at 25 °C
  const fracAh = b.usableAh / b.capacityAh;
  assert.ok(fracAh >= 0.92 && fracAh <= 0.97, `1C to cutoff delivers ${(100 * fracAh).toFixed(1)} % Ah`);
  // more current ⇒ less usable energy; usableWhAt(Iref) is the reported usableWh
  assert.ok(Math.abs(b.usableWhAt(18) - b.usableWh) < 1e-9);
  assert.ok(b.usableWhAt(72) < b.usableWhAt(36) && b.usableWhAt(36) < b.usableWhAt(18) && b.usableWhAt(18) < b.usableWhAt(1));
  // remainingWh: full = usable, 0 at/below the cutoff SoC, monotone
  assert.ok(Math.abs(b.remainingWh(1) - b.usableWh) < 0.01);
  assert.equal(b.remainingWh(0.01), 0);
  assert.ok(b.remainingWh(0.5) > 0.35 * b.usableWh && b.remainingWh(0.5) < 0.55 * b.usableWh);
  console.log(`  6S4P P45B @25 °C: ${b.capacityAh} Ah, label ${b.nominalWh.toFixed(1)} Wh, ∫OCV dQ ${eOcv.toFixed(1)} Wh ` +
    `(${(100 * errLi).toFixed(1)} %), usable(1C, 3.0 V) ${b.usableWh.toFixed(1)} Wh, ${(100 * fracAh).toFixed(1)} % Ah; ` +
    `LiPo ∫OCV ${(100 * errLp).toFixed(1)} % vs 3.7 V label`);
});

test('temperature: capacity derate ≈ 85–90 % and R ≈ 2–2.7× at −10 °C (SPEC §2.4, research 01 §5.3)', () => {
  assert.ok(capacityFactor(-10) >= 0.85 && capacityFactor(-10) <= 0.90);
  assert.equal(capacityFactor(25), 1);
  assert.ok(capacityFactor(40) >= 1 && capacityFactor(40) <= 1.02);
  // Arrhenius: default B = 2000 K, research table B = 2200 K ⇒ ×1.96 @0 °C, ×2.67 @−10 °C, ×0.70 @40 °C
  assert.ok(Math.abs(resistanceFactor(25) - 1) < 1e-12);
  assert.ok(resistanceFactor(-10) >= 2.0 && resistanceFactor(-10) <= 2.7);
  assert.ok(Math.abs(resistanceFactor(-10, 2200) - 2.67) < 0.01);
  assert.ok(Math.abs(resistanceFactor(0, 2200) - 1.96) < 0.01);
  assert.ok(Math.abs(resistanceFactor(40, 2200) - 0.70) < 0.01);
  for (let t = -40; t < 60; t += 1) {
    assert.ok(resistanceFactor(t) > resistanceFactor(t + 1), 'R decreases with temperature');
    assert.ok(capacityFactor(t) <= capacityFactor(Math.min(t + 1, 40)) + 1e-12 || t >= 40);
  }
  const w = createBattery(P45B_6S4P, 25), c = createBattery(P45B_6S4P, -10);
  assert.ok(Math.abs(c.capacityAh / w.capacityAh - capacityFactor(-10)) < 1e-12);
  assert.ok(c.packR() > 2 * w.packR() - 0.003 * 2, 'pack resistance (cells) at least doubles');
  assert.ok(c.usableWh < 0.88 * w.usableWh, `cold usable ${c.usableWh} vs ${w.usableWh}`);
  assert.ok(Math.abs(c.cellOCV(0.5) - w.cellOCV(0.5)) < 1e-12, 'OCV table is the 25 °C table (no entropic shift)');
  console.log(`  −10 °C: capacity ${c.capacityAh.toFixed(2)} Ah, R_pack ${(1000 * c.packR()).toFixed(1)} mΩ ` +
    `(25 °C: ${(1000 * w.packR()).toFixed(1)} mΩ), usable ${c.usableWh.toFixed(0)} Wh (25 °C: ${w.usableWh.toFixed(0)} Wh)`);
});

test('terminal voltage: linear sag V = S·OCV − I·R_pack, never below 0; SoC-dependent resistance', () => {
  const b = createBattery({ ...P45B_6S4P, wiringR: 0 }, 25);
  // SPEC §2.4 form without wiring resistance: V = S·(OCV − I_cell·R_cell), I_cell = I/P
  for (const soc of [0.1, 0.5, 0.9]) {
    for (const I of [0, 10, 60, 120]) {
      const Vspec = 6 * (b.cellOCV(soc) - (I / 4) * b.cellR(soc));
      assert.ok(Math.abs(b.terminalVoltage(soc, I) - Vspec) < 1e-12);
    }
  }
  assert.equal(b.terminalVoltage(0, 1e6), 0, 'clamped at 0 V');
  assert.ok(b.terminalVoltage(0.5, -20) > b.packOCV(0.5), 'charging current raises the terminal voltage');
  // default 3 mΩ wiring adds to the pack resistance
  const bw = createBattery(P45B_6S4P, 25);
  assert.ok(Math.abs(bw.packR(0.5) - (1.5 * 0.012 + 0.003)) < 1e-12);
  assert.ok(Math.abs(bw.terminalVoltage(0.5, 60) - (bw.packOCV(0.5) - 60 * 0.021)) < 1e-12);
  // SoC factor: 1 in the mid range, ×1.5 at 10 %, ×2.5 at 0 %, ×1.1 at 100 % (research 01 §5.3)
  assert.equal(socResistanceFactor(0.5), 1);
  assert.ok(Math.abs(socResistanceFactor(0.1) - 1.75) < 1e-12);
  assert.ok(Math.abs(socResistanceFactor(0) - 2.5) < 1e-12 && Math.abs(socResistanceFactor(1) - 1.1) < 1e-12);
  let prev = Infinity;
  for (let s = 0; s <= 0.5; s += 0.01) { assert.ok(socResistanceFactor(s) <= prev + 1e-12); prev = socResistanceFactor(s); }
});

test('worked example research 01 §5.4: 6S4P P45B, 20 % SoC, 17.5 A/cell hover', () => {
  const I = 17.5 * 4; // pack current
  const w = createBattery({ ...P45B_6S4P, wiringR: 0 }, 25);
  const vw = w.terminalVoltage(0.2, I) / 6;
  assert.ok(Math.abs(vw - 3.27) < 0.01, `25 °C: ${vw} V/cell (research 3.27)`);
  // research uses B = 2200 K (32 mΩ at −10 °C) ⇒ 2.92 V/cell; the default B = 2000 K gives ≈ 2.97 V/cell
  const c22 = createBattery({ ...P45B_6S4P, wiringR: 0, arrheniusB: 2200 }, -10);
  assert.ok(Math.abs(c22.terminalVoltage(0.2, I) / 6 - 2.92) < 0.01);
  const c = createBattery({ ...P45B_6S4P, wiringR: 0 }, -10);
  const vc = c.terminalVoltage(0.2, I) / 6;
  assert.ok(vc < 3.0 && Math.abs(vc - 2.92) < 0.06, `−10 °C: ${vc} V/cell — below the 3.0 V failsafe as in the research`);
  console.log(`  20 % SoC, 17.5 A/cell: ${vw.toFixed(3)} V/cell @25 °C, ${vc.toFixed(3)} V/cell @−10 °C (B 2000 K), ` +
    `${(c22.terminalVoltage(0.2, I) / 6).toFixed(3)} V/cell (B 2200 K; research 2.92)`);
});

test('state mapping, pack properties and preset compatibility', () => {
  const b = createBattery(P45B_6S4P, 25);
  assert.equal(b.soc(0), 1);
  assert.ok(Math.abs(b.soc(9) - 0.5) < 1e-12);
  assert.equal(b.soc(18), 0);
  assert.equal(b.soc(25), 0);
  assert.equal(b.soc(-1), 1);
  const c = createBattery(P45B_6S4P, -10);
  assert.ok(Math.abs(c.soc(8.1) - 0.5) < 1e-12, 'SoC relative to the temperature-derated capacity');
  assert.equal(b.cutoffV, 18);
  assert.equal(b.maxCurrent, 180);
  assert.ok(Math.abs(b.mass - 1.848) < 1e-9, '24 × 70 g × 1.10 = 1.848 kg (research 05 mass budget)');
  assert.equal(b.S, 6);
  assert.equal(b.P, 4);
  // vehicle presets spell the overhead 'overheadFrac'; defaults fill in missing fields; unknown chemistry ⇒ liion
  const p = createBattery({ chemistry: 'liion', S: 6, P: 4, cellAh: 4.5, cellR0: 0.015, cellMass: 0.07, overheadFrac: 0.2 }, 25);
  assert.ok(Math.abs(p.mass - 24 * 0.07 * 1.2) < 1e-12);
  assert.equal(createBattery({ chemistry: 'xyz', S: 6, P: 1 }).chemistry, 'liion');
  const lp = createBattery(LIPO_6S16, 25);
  assert.equal(lp.maxCurrent, 320, '20C default');
  assert.ok(Math.abs(lp.mass - 6 * 16 * 0.0206 * 1.06) < 1e-12, 'LiPo ≈ 180 Wh/kg cell, 6 % pack overhead');
  assert.equal(lp.cutoffV, 21);
  // every exported function is finite over its domain (no NaN into the simulator)
  for (const t of [-40, -10, 0, 25, 60]) {
    const bt = createBattery(P45B_6S4P, t);
    for (const s of [0, 0.03, 0.5, 1]) for (const I of [0, 50, 180]) assert.ok(Number.isFinite(bt.terminalVoltage(s, I)));
    assert.ok(Number.isFinite(bt.usableWh) && bt.usableWh > 0);
  }
});

test('thermal: lumped heat capacity/conductance, cold pack self-heats several K/min at 4C, sane steady-state rise', () => {
  const th = packThermal(P45B_6S4P);
  // C_th: 24 cells × 70 g × ~1000 J/(kg K) + overhead ⇒ 1.6–2.0 kJ/K; hA ≈ 15 W/m²K × 0.06 m² ≈ 0.9 W/K
  assert.ok(th.heatCapJK > 1600 && th.heatCapJK < 2000, `C_th ${th.heatCapJK}`);
  assert.ok(th.hAWK > 0.6 && th.hAWK < 1.3, `hA ${th.hAWK}`);
  assert.ok(th.areaM2 > 0.04 && th.areaM2 < 0.09);
  const tau = th.heatCapJK / th.hAWK / 60;
  assert.ok(tau > 15 && tau < 60, `τ_th ${tau} min`);
  // overrides
  assert.equal(packThermal({ ...P45B_6S4P, packHA: 2 }).hAWK, 2);
  assert.ok(Math.abs(packThermal({ ...P45B_6S4P, packH: 30 }).hAWK - 2 * th.hAWK) < 1e-12);
  assert.ok(packThermal({ ...P45B_6S4P, cellCp: 1100 }).heatCapJK > th.heatCapJK);
  // cold pack at 4C (72 A, 18 A/cell) starting at −10 °C ambient: +5…+15 K/min (research 01 §5.3: ≈ +8 K/min)
  const r4c = packTempRate(-10, 72, -10, P45B_6S4P) * 60;
  assert.ok(r4c > 5 && r4c < 15, `4C at −10 °C: ${r4c.toFixed(2)} K/min`);
  // the same current at 25 °C heats ≈ R(−10)/R(25) times slower (Arrhenius), and heating ∝ I²
  const r25 = packTempRate(25, 72, 25, P45B_6S4P) * 60;
  assert.ok(Math.abs(r4c / r25 - resistanceFactor(-10) / resistanceFactor(25)) < 1e-9);
  assert.ok(Math.abs(packTempRate(25, 36, 25, P45B_6S4P) / packTempRate(25, 72, 25, P45B_6S4P) - 0.25) < 1e-12);
  // sign of the current is irrelevant (charging heats too); at zero current the pack relaxes towards ambient
  assert.equal(packTempRate(0, -40, 0, P45B_6S4P), packTempRate(0, 40, 0, P45B_6S4P));
  assert.ok(Math.abs(packTempRate(35, 0, 25, P45B_6S4P) + (th.hAWK * 10) / th.heatCapJK) < 1e-12);
  // steady state at cruise current (≈ 10 A pack): ΔT_ss = I²R/hA, a few K; integrate and compare
  let T = 25;
  for (let t = 0; t < 6 * 3600; t += 1) T += packTempRate(T, 10, 25, P45B_6S4P);
  const Rc = (6 / 4) * 0.012 * socResistanceFactor(0.5);
  assert.ok(T - 25 > 1 && T - 25 < 5, `cruise steady rise ${(T - 25).toFixed(2)} K`);
  assert.ok(Math.abs((T - 25) - (100 * Rc * resistanceFactor(T)) / th.hAWK) < 0.05, 'ΔT_ss = I²R(T)/hA');
  // battery helper: the pack-temperature-dependent views agree with the construction-temperature ones at T = T0
  const b = createBattery(P45B_6S4P, -10);
  assert.ok(Math.abs(b.packRAt(0.5, -10) - b.packR(0.5)) < 1e-12);
  assert.ok(Math.abs(b.socAt(5, -10) - b.soc(5)) < 1e-12);
  assert.ok(b.packRAt(0.5, 10) < b.packR(0.5), 'self-heating lowers the resistance');
  assert.ok(b.capacityAhAt(10) > b.capacityAh, 'and recovers capacity');
  assert.ok(Math.abs(b.tempRate(-10, 72, -10, 0.5) - packTempRate(-10, 72, -10, P45B_6S4P, 0.5)) < 1e-12);
  assert.equal(b.maxCurrent, 4 * 45);
  assert.equal(b.cellCurrent(80), 20);
});
