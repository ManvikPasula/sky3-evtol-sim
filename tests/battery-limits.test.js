// Physics audit F02 / F19: explicit, shared battery operating limits and the conserved-charge semantics.
//   F02  discharge / charge current limits (temperature dependent), operating cutoff vs absolute cell floor, exhausted charge,
//        full pack, excess regeneration dissipated, protection states with hysteresis, brownout latch, summary metrics.
//   F19  the conserved state is the charge drawn (Ah); the OCV is a function of the electrochemical SoC only; temperature acts
//        on the DELIVERABLE capacity (and resistance), so warming the pack never changes the charge drawn or the OCV.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { createPhysics, updateBattStats, newBattStats } from '../src/physics/model.js';
import { createBattery, chargeCRate, dischargeDerate, capacityFactor } from '../src/physics/battery.js';
import { solveBus } from '../src/physics/propulsion.js';
import { escPrepare } from '../src/physics/motor.js';
import { Simulator } from '../src/sim/simulator.js';

const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (±${tol})`);
const P45B_6S4P = { chemistry: 'liion', S: 6, P: 4, cellAh: 4.5, cellR0: 0.015, cellMass: 0.07, cutoffPerCell: 3, maxCellA: 45 };

test('limitsAt: discharge / charge current vs temperature (P45B datasheet), exhausted charge and full pack', () => {
  const b = createBattery(P45B_6S4P, 25);
  const half = 0.5 * b.nominalAh;
  // charge acceptance: 1C at 10–45 °C, 0.5C at 0–10 °C and 45–60 °C, none below 0 °C or above 60 °C
  assert.equal(chargeCRate(25), 1); assert.equal(chargeCRate(10), 1); assert.equal(chargeCRate(45), 1);
  assert.equal(chargeCRate(5), 0.5); assert.equal(chargeCRate(50), 0.5);
  assert.equal(chargeCRate(-1), 0); assert.equal(chargeCRate(61), 0);
  // discharge: full 45 A/cell continuous from −40 to 60 °C, linear derate to 0 at the 80 °C cut-off
  assert.equal(dischargeDerate(-20), 1); assert.equal(dischargeDerate(60), 1); near(dischargeDerate(70), 0.5, 1e-12, 'derate 70 °C');
  assert.equal(dischargeDerate(80), 0); assert.equal(dischargeDerate(-41), 0);
  const L25 = b.limitsAt(half, 25);
  near(L25.IdisCont, 180, 1e-9, 'continuous 4P × 45 A'); near(L25.IdisMax, 180, 1e-9, 'enforced = continuous (no pulse rating)');
  near(L25.IchgMax, 18, 1e-9, '1C charge'); near(L25.Vcut, 18, 1e-12, '6 × 3.0 V cutoff');
  near(L25.Vmin, 15, 1e-12, '6 × 2.5 V floor'); near(L25.Vmax, 25.2, 1e-12, '6 × 4.2 V');
  assert.ok(!L25.exhausted && !L25.full);
  near(b.limitsAt(half, 5).IchgMax, 9, 1e-9, '0.5C charge at 5 °C');
  assert.equal(b.limitsAt(half, -5).IchgMax, 0, 'no charge below 0 °C');
  near(b.limitsAt(half, 70).IdisMax, 90, 1e-9, 'hot derate');
  // a pulse rating, when given, is the enforced limit; the continuous rating stays the warning threshold
  const bp = createBattery({ ...P45B_6S4P, maxCellPulseA: 60 }, 25);
  near(bp.limitsAt(half, 25).IdisMax, 240, 1e-9, 'pulse'); near(bp.limitsAt(half, 25).IdisCont, 180, 1e-9, 'continuous');
  // full pack: no charge acceptance (ramps to 0 over the last 0.2 % of the rated charge)
  const Lf = b.limitsAt(0, 25);
  assert.equal(Lf.IchgMax, 0); assert.ok(Lf.full);
  near(b.limitsAt(0.001 * b.nominalAh, 25).IchgMax, 9, 1e-9, 'half-way through the full band');
  // exhausted: no discharge once the deliverable charge C_del(T) is used up (ramps to 0 over the last 0.5 %)
  for (const T of [-10, 0, 25]) {
    const cap = b.capacityAhAt(T);
    const Le = b.limitsAt(cap, T);
    assert.equal(Le.IdisMax, 0, `exhausted at ${T} °C`); assert.ok(Le.exhausted);
    assert.ok(Le.IdisCont > 0, 'the rating itself is unchanged');
    near(b.limitsAt(cap * (1 - 0.0025 * cap / cap), T).IdisMax, 90, 1, `ramp at ${T} °C`);
  }
  // the cold pack is exhausted earlier (deliverable capacity 90 % at −10 °C) although the charge drawn is the same
  const q = 0.95 * b.nominalAh;
  assert.ok(b.limitsAt(q, -10).exhausted && !b.limitsAt(q, 25).exhausted);
});

test('F19: warming the pack restores deliverable capacity but never changes the charge drawn, socEc or the OCV', () => {
  const b = createBattery(P45B_6S4P, 25);
  for (const q of [0, 3, 9, 15]) {
    const cold = b.stateAt(q, -10), warm = b.stateAt(q, 25);
    assert.equal(cold.socEc, warm.socEc, 'socEc is temperature independent');
    assert.equal(cold.ocv, warm.ocv, 'OCV from socEc only');
    assert.ok(cold.R > warm.R, 'cold resistance is higher');
    near(cold.deliverableAh, capacityFactor(-10) * b.nominalAh, 1e-12, 'deliverable capacity');
    if (q > 0) assert.ok(cold.socDel < warm.socDel, 'less deliverable charge left when cold');
  }
  // plant: two states that differ only in pack temperature
  const model = buildVehicle(getPreset('tilt-2p2'));
  const ph = createPhysics(model);
  const env = { rho: 1.225, tempC: 25, windNED: [0, 0, 0], battery: b };
  const evAt = (T) => {
    const s = ph.initialState({ pos: [0, 0, -30], battTempC: T, rotorW: model.rotors.map(() => 400) });
    s.usedAh = 9;
    return { s, ev: ph.evaluate(s, { rotorOmegaCmd: s.rotorW, servoCmd: s.servo }, env) };
  };
  const c = evAt(-10), w = evAt(25);
  assert.equal(c.ev.socEc, w.ev.socEc); assert.equal(c.ev.battOCV, w.ev.battOCV);
  near(c.ev.socEc, 0.5, 1e-12, 'socEc = 1 − usedAh / C_nom');
  near(c.ev.soc, 1 - 9 / (0.9 * 18), 1e-9, 'deliverable fraction at −10 °C');
  assert.ok(c.ev.battR > w.ev.battR);
  // integrating a step: the charge drawn is ∫ I dt whatever the temperature (no jump when the pack warms)
  const s1 = ph.step({ ...c.s, battTempC: 25 }, { rotorOmegaCmd: c.s.rotorW, servoCmd: c.s.servo }, env, 0.002);
  assert.ok(s1.usedAh > 9 && s1.usedAh < 9 + 200 * 0.002 / 3600, `charge drawn in one step: ${s1.usedAh - 9} Ah`);
});

test('regeneration into a full or cold pack is dissipated, never stored; regen within the acceptance is stored', () => {
  const r = { motor: { Kv: 360, Rm: 0.031, I0: 1.2, Imax: 45 }, J: 2e-3, escEff: 0.95 };
  const Om = 20.5 / (60 / (2 * Math.PI * 360));
  // four ESCs braking hard (commanded to a quarter speed with an aiding load torque)
  const brk = [0, 1, 2, 3].map(() => escPrepare(r, 0.25 * Om, Om, 0.2, {}));
  const base = { E: 20.0, R: 0.03, Photel: 20, Vmin: 15, IdisMax: 180, Vmax: 25.2 };
  const ok = solveBus(brk, 4, { ...base, IchgMax: 1e4 });
  assert.equal(ok.status, 'ok'); assert.ok(ok.I < -18, `unlimited regen current ${ok.I}`);
  const lim = solveBus(brk, 4, { ...base, IchgMax: 18 });
  assert.equal(lim.status, 'regen-limited'); near(lim.I, -18, 1e-9, 'pack current at the 1C acceptance');
  assert.ok(lim.Pdump > 0, 'excess dissipated');
  // terminal power balance (Pload = ESC bus power incl. the avionics load, < 0 when regenerating): pack = loads + dissipated
  near(lim.Pterm, lim.V * lim.I, 1e-9, 'Pterm');
  near(lim.Pterm, lim.Pload + lim.Pdump, 1e-9 * Math.abs(lim.Pload), 'bus balance with dump');
  assert.ok(lim.Pload < -lim.Phot, 'net regeneration');
  const full = solveBus(brk, 4, { ...base, IchgMax: 0 });
  assert.equal(full.status, 'regen-limited'); assert.ok(Math.abs(full.I) < 1e-9, 'full pack: zero charge current');
  assert.equal(full.limit, 'charge-current');
  near(full.V, base.E, 1e-9, 'terminal at OCV with zero current');
  // charge-voltage limit: a pack near 4.2 V/cell cannot be pushed above Vmax
  const hv = solveBus(brk, 4, { ...base, E: 25.1, R: 0.03, IchgMax: 1e4 });
  assert.equal(hv.status, 'regen-limited'); assert.equal(hv.limit, 'charge-voltage'); near(hv.V, 25.2, 1e-9, 'clamped at Vmax');
});

/** One RK4-stage record as propulsion.solveBus returns it (only the fields updateBattStats reads). */
const stage = (o = {}) => ({ status: 'ok', limit: null, V: 21, I: 50, k: 1, residualW: 0, residualRel: 0, iterations: 1, Pdump: 0, Pshed: 0, IdisCont: 180, Vcut: 18, ...o });
const four = (o, kHit = -1, oHit = {}) => [0, 1, 2, 3].map((k) => stage(k === kHit ? { ...o, ...oHit } : o));

test('protection states: warnings with hysteresis, limiting / regen states, RK4-weighted times, brownout latch', () => {
  const b = createBattery(P45B_6S4P, 25);
  const env = { battery: b };
  const dt = 0.002, q = 0.5 * b.nominalAh;
  let st = newBattStats();
  const up = (stages, usedAh = q, T = 25, wasB = st.flags.brownout) => (st = updateBattStats(st, stages, dt, usedAh, T, wasB, env));
  // cutoff warning: set on any stage below Vcut, held until the end-of-step voltage is ≥ Vcut + 0.1 V/cell (18.6 V)
  up(four({ V: 18.5 }, 2, { V: 17.9 }));
  assert.equal(st.state, 'warning'); assert.equal(st.events.cutoffWarning, 1);
  near(st.timeBelowCutoffS, dt / 3, 1e-15, 'RK4 weight of stage 3');
  near(st.minLoadedV, 17.9, 0, 'min loaded voltage at stage resolution');
  up(four({ V: 18.4 })); assert.equal(st.state, 'warning', 'inside the hysteresis band');
  up(four({ V: 18.7 })); assert.equal(st.state, 'ok', 'cleared above the band');
  up(four({ V: 17.95 })); assert.equal(st.events.cutoffWarning, 2, 'a new entry is a new event');
  near(st.timeBelowCutoffS, dt / 3 + dt, 1e-15, 'whole step below');
  up(four({ V: 19 }));
  // current warning: above the continuous rating; cleared below 95 % of it (171 A)
  up(four({ I: 185 }, 0)); assert.equal(st.state, 'warning'); assert.equal(st.events.currentWarning, 1);
  near(st.timeAboveContS, dt, 1e-15, 'all four stages');
  near(st.peakDischargeA, 185, 0, 'peak');
  up(four({ I: 175 })); assert.equal(st.state, 'warning', 'hysteresis');
  up(four({ I: 170 })); assert.equal(st.state, 'ok');
  // limiting: an instantaneous state (the bus solve shed load), one event per entry, time by kind
  up(four({}, 1, { status: 'limited', limit: 'current', k: 0.8, Pshed: 120 }));
  assert.equal(st.state, 'current-limiting'); assert.equal(st.events.currentLimiting, 1);
  near(st.timeCurrentLimitS, dt / 3, 1e-15, 'stage 2 weight'); near(st.minShedK, 0.8, 0, 'min k'); near(st.maxPshedW, 120, 0, 'max shed');
  up(four({ status: 'limited', limit: 'voltage', k: 0.9 })); assert.equal(st.state, 'voltage-limiting');
  assert.equal(st.events.voltageLimiting, 0, 'still limiting: no new entry'); near(st.timeVoltageLimitS, dt, 1e-15, 'voltage time');
  up(four({})); assert.equal(st.state, 'ok');
  up(four({ status: 'regen-limited', limit: 'charge-current', I: -18, Pdump: 40 }));
  assert.equal(st.state, 'regen-limited'); assert.equal(st.events.regenLimiting, 1); near(st.peakChargeA, 18, 0, 'peak charge');
  near(st.maxPdumpW, 40, 0, 'dump');
  up(four({}));
  // brownout: latched on a stage-level brownout and held while the pack is exhausted, even if later stages look healthy
  const cap = b.capacityAhAt(-10);
  up(four({}, 3, { status: 'brownout', V: 0, I: 0 }), cap, -10);
  assert.equal(st.state, 'brownout'); assert.equal(st.events.brownout, 1);
  near(st.minLoadedV, 17.9, 0, 'a brownout stage is not a loaded-voltage sample');
  up(four({ status: 'brownout', V: 0, I: 0 }), cap, -10); assert.equal(st.events.brownout, 1, 'one event while latched');
  up(four({}), cap, -10); assert.equal(st.state, 'brownout', 'held while exhausted');
  // released only with the deliverable charge back above 2 × the exhaustion band and the OCV ≥ S·(V_min + 0.3 V)
  up(four({}), cap, 25); assert.equal(st.state, 'ok', 'warmed: deliverable capacity back, OCV healthy');
  near(st.timeBrownoutS, dt / 6 + dt, 1e-15, 'brownout time');
  assert.equal(st.steps, 17);
});

test('plant: an exhausted pack browns out (BMS disconnect latched: ESCs open, no current); warming releases it', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const ph = createPhysics(model);
  const b = createBattery(model.battery, -10);
  const env = { rho: 1.225, tempC: -10, windNED: [0, 0, 0], battery: b };
  let s = ph.initialState({ pos: [0, 0, -200], battTempC: -10, rotorW: model.rotors.map((r) => (r.role === 'lift' || r.role === undefined ? 500 : 0)) });
  s.usedAh = b.capacityAhAt(-10);                                    // deliverable charge used up at −10 °C
  const cmd = { rotorOmegaCmd: Float64Array.from(s.rotorW), servoCmd: s.servo };
  const ev0 = ph.evaluate(s, cmd, env);
  assert.equal(ev0.elec.status, 'brownout', `status ${ev0.elec.status}`);
  assert.equal(ev0.elec.Ibatt, 0); assert.ok(ev0.elec.exhausted); assert.equal(ev0.elec.limits.IdisMax, 0);
  s = ph.step(s, cmd, env, 0.002);
  assert.equal(s.battStats.state, 'brownout'); assert.equal(s.battStats.events.brownout, 1);
  const q0 = s.usedAh, w0 = s.rotorW.slice();
  for (let k = 0; k < 100; k++) s = ph.step(s, cmd, env, 0.002);
  assert.equal(s.usedAh, q0, 'no charge drawn while disconnected');
  assert.equal(s.battStats.state, 'brownout');
  const ev1 = ph.evaluate(s, cmd, env);
  assert.equal(ev1.elec.status, 'brownout'); assert.ok(ev1.rotors.every((r) => r.I === 0 && r.Pbus === 0), 'ESCs open');
  assert.ok(s.rotorW.some((w, i) => w < w0[i] - 1), 'rotors coast down under aerodynamic drag');
  // the pack warms (state manipulated): the deliverable capacity returns, the latch releases after one step
  s = ph.step({ ...s, battTempC: 25 }, cmd, env, 0.002);
  assert.equal(s.battStats.flags.brownout, false);
  assert.ok(s.usedAh === q0, 'the release step itself is still disconnected');
  const ev2 = ph.evaluate(s, cmd, env);
  assert.notEqual(ev2.elec.status, 'brownout'); assert.ok(ev2.elec.Ibatt > 0, 'reconnected');
});

test('simulator summary: battery metrics are present and consistent (energy identities, charge, limits)', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
  const sim = new Simulator(model, { env: CALM, sensors: 'ideal' });
  sim.command('start');
  sim.step(8);
  const sum = sim.summary();
  const B = sum.battery;
  assert.ok(B, 'summary.battery');
  for (const k of ['peakCurrentA', 'peakCellCurrentA', 'peakChargeCurrentA', 'timeAboveContinuousS', 'minLoadedCellV', 'chargeUsedAh',
    'finalSocEc', 'finalSocDeliverable', 'terminalWh', 'chemicalWh', 'ohmicLossWh', 'regenProducedWh', 'regenAcceptedWh',
    'regenDissipatedWh', 'shedWh', 'protectionEvents', 'protectionState', 'maxPowerBalanceResidualW', 'limitsOk']) {
    assert.ok(k in B && B[k] !== undefined, `battery.${k}`);
  }
  near(B.terminalWh, sum.totalWh, 1e-12, 'terminal energy = totalWh');
  near(B.chemicalWh, B.terminalWh + B.ohmicLossWh, 1e-6 * B.chemicalWh, 'chemical = terminal + ohmic');
  near(B.finalSocEc, 1 - B.chargeUsedAh / 18, 1e-12, 'socEc');
  assert.ok(B.finalSocDeliverable < B.finalSocEc, 'at 15 °C the deliverable fraction is below socEc');
  near(B.peakCellCurrentA, B.peakCurrentA / 4, 1e-12, 'per cell');
  assert.ok(B.peakCurrentA > 50 && B.peakCurrentA < 180, `take-off current ${B.peakCurrentA}`);
  assert.ok(B.minLoadedCellV > 3.3 && B.minLoadedCellV < 4.2, `min loaded ${B.minLoadedCellV}`);
  assert.ok(B.maxPowerBalanceResidualRel < 1e-6, `residual ${B.maxPowerBalanceResidualRel}`);
  assert.ok(B.regenAcceptedWh + B.regenDissipatedWh <= B.regenProducedWh + 1e-9, 'regen bookkeeping');
  assert.equal(B.limitsOk, true); assert.equal(B.protectionState, 'ok');
  // per-frame telemetry carries the protection state and the conserved SoC
  const fr = sim.snapshot();
  assert.ok(fr, 'snapshot');
});

// ------------------------------------------------------------------------------------------ endurance budgets (F20)
// The mission/endurance budgets (performance.js pack budget engine) share the plant's pack semantics and limits: OCV from
// the conserved charge, resistance / deliverable capacity / limits at the pack temperature, feasibility at EVERY
// integration stage with event-handled cutoff, explicit status, a defined (charge) reserve and the landing-state T/W.
import { enduranceBudget, enduranceEstimate, enduranceThermal, missionProfileBudget, staticThrustToWeight } from '../src/analysis/performance.js';
import { makeTrimContext, trimHover, fwTrim } from '../src/analysis/trim.js';

const PH = 1100, PC = 220;

test('F20 budget engine: constant-power pack current equals the plant bus solve (same pack semantics)', () => {
  for (const T of [25, -10]) {
    const b = createBattery(P45B_6S4P, T);
    const q = 6.3;   // charge drawn, Ah
    const r = missionProfileBudget(b, [{ P: PH, durationS: 1e-9 }], { tempC: T, q0: q, heating: false });
    const bus = solveBus([], 0, { E: b.ocvQ(q), R: b.packRQ(q, T), Photel: PH, ...b.limitsAt(q, T) });
    assert.equal(bus.status, 'ok');
    near(r.peaks.peakCurrentA, bus.I, 1e-6, `T ${T}: engine vs solveBus current`);
    near(r.peaks.minLoadedV, bus.V, 1e-6, `T ${T}: loaded voltage`);
  }
});

test('F20 budget engine: event-handled cutoff matches a fine-step reference; no stage below the cutoff', () => {
  const T = -10, b = createBattery(P45B_6S4P, T);
  const P = 1000, q0 = 6;
  const r = missionProfileBudget(b, [{ label: 'hover', P, durationS: 3600 }], { tempC: T, q0, heating: false });
  assert.equal(r.ok, false);
  assert.equal(r.segments[0].limit, 'cutoff');
  // reference: explicit Euler at 1 ms on the same equations, stop at the first point below the cutoff
  let q = q0, t = 0;
  const Vc = b.cutoffV;
  for (;;) {
    const E = b.ocvQ(q), R = b.packRQ(q, T), I = (E - Math.sqrt(E * E - 4 * R * P)) / (2 * R);
    if (E - I * R < Vc) break;
    q += (I * 1e-3) / 3600; t += 1e-3;
  }
  near(r.segments[0].flownS, t, 5e-3, 'cutoff time (s)');
  assert.ok(r.peaks.minLoadedV >= Vc - 1e-6 && r.peaks.minLoadedV < Vc + 0.02, `min loaded ${r.peaks.minLoadedV}`);
});

test('F20: a budget whose hover exceeds the enforced discharge limit is infeasible (not a complete budget)', () => {
  // 6S4P with a 10 A/cell rating: 40 A pack limit < the ≈ 52 A hover current
  const weak = createBattery({ ...P45B_6S4P, maxCellA: 10 }, 25);
  const e = enduranceBudget(weak, { cruiseV: 17, pHover: PH, pCruise: PC, transitionEnergyWh: 3 });
  assert.equal(e.feasible, false);
  assert.equal(e.status, 'infeasible');
  assert.equal(e.limit, 'current-limit');
  assert.match(e.reason, /take-off/);
  assert.equal(e.cruiseMinutes, 0);
  // missing transition energy: partial, never reported as a complete budget
  const p = enduranceBudget(createBattery(P45B_6S4P, 25), { cruiseV: 17, pHover: PH, pCruise: PC, transitionEnergyWh: NaN });
  assert.equal(p.status, 'partial');
  assert.equal(p.feasible, false);
  assert.ok(p.cruiseMinutes > 45, 'the partial budget still reports what it computed');
});

test('F20: reserve is a defined charge reserve; its hover minutes end at the cutoff; landing state and T/W reported', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  const ctx = makeTrimContext(model, { tempC: 15 });
  const ph = trimHover(ctx).Pbus, pc = fwTrim(ctx, 17).Pbus;
  const e = enduranceEstimate(model, {}, { ctx, cruiseV: 17, pHover: ph, pCruise: pc, transitionEnergyWh: 3 });
  assert.equal(e.status, 'complete');
  assert.ok(e.feasible && e.limitsOk && e.violations.length === 0);
  const R = e.reserve;
  // at the optimum the touchdown reserve equals exactly 20 % of the usable charge (charge definition)
  near(R.chargeAh, 0.2 * R.usableChargeAh, 1e-6, 'reserve charge');
  near(R.requiredAh, 0.2 * R.usableChargeAh, 1e-12, 'required');
  near(R.energyWh, (ph * R.hoverMinutes * 60) / 3600, 1e-9, 'reserve energy = P_h × reserve hover time');
  near(e.budget.reserveWh, R.energyWh, 1e-12, 'budget bar');
  assert.ok(R.energyFracOfUsable > 0.1 && R.energyFracOfUsable < 0.2, `energy share ${R.energyFracOfUsable} (charge share 0.2)`);
  // hovering for the reserve time from the touchdown state reaches the cutoff: 1 s less is fine, 2 s more is not
  const bat = ctx.battery, L = e.landing;
  const ok = missionProfileBudget(bat, [{ P: ph, durationS: R.hoverMinutes * 60 - 1 }], { tempC: 15, q0: L.usedAh, heating: false });
  const over = missionProfileBudget(bat, [{ P: ph, durationS: R.hoverMinutes * 60 + 2 }], { tempC: 15, q0: L.usedAh, heating: false });
  assert.ok(ok.ok && !over.ok && over.segments[0].limit === 'cutoff');
  // landing state: deliverable SoC = 1 − q/C_del, the hover current there, and the static T/W at that state
  near(L.socDeliverable, 1 - L.usedAh / bat.capacityAhAt(15), 1e-12, 'landing SoC');
  const tw = staticThrustToWeight(model, { tempC: 15 }, { ctx, usedAh: L.usedAh, packTempC: L.packTempC });
  near(L.tw, tw.tw, 1e-12, 'landing T/W');
  const tw50 = staticThrustToWeight(model, { tempC: 15 }, { ctx });
  assert.ok(L.tw < tw50.tw && L.tw > 1.5, `landing T/W ${L.tw} vs mid-charge ${tw50.tw}`);
  assert.ok(e.peaks.peakCurrentA >= L.hoverCurrentA - 1e-3 && e.peaks.minLoadedV <= L.hoverLoadedV + 1e-3, 'path extrema include the touchdown hover');
});

test('F20: hot pack with poor cooling is flagged (derating) and becomes infeasible when the derated limit binds', () => {
  const spec = { ...P45B_6S4P, packHA: 0.05 };   // nearly insulated pack
  const hot = enduranceThermal({ battery: spec }, { tempC: 56 }, { cruiseV: 17, pHover: PH, pCruise: 400, transitionEnergyWh: 3, landingTW: false });
  assert.ok(hot.packTempMaxC > 60, `pack max ${hot.packTempMaxC}`);
  assert.equal(hot.limitsOk, false);
  assert.ok(hot.violations.some((v) => v.name === 'pack-temperature-derating'));
  // hover-only profile in 58 °C air: the pack heats towards 80 °C, where the enforced discharge limit falls to 0; the
  // derated limit meets the hover current (≈ 56 A at ≈ 74 °C) and the budget stops there
  const r = missionProfileBudget(createBattery(spec, 58), [{ label: 'hover', P: PH, durationS: 7200 }], { tempC: 58 });
  assert.equal(r.ok, false);
  assert.equal(r.segments[0].limit, 'current-limit', r.reason);
  assert.ok(r.peaks.packTempMaxC > 70 && r.peaks.packTempMaxC < 80 && r.peaks.timeDeratedS > 0);
});

test('F20 / F02: static T/W enforces the pack discharge limit by load shedding (same rule as the plant)', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const weak = { ...model.battery, maxCellA: 25 };   // 100 A pack limit < the ≈ 137 A full-throttle current
  const m2 = { ...model, battery: weak };
  const r = staticThrustToWeight(m2, { tempC: 15 });
  const free = staticThrustToWeight(model, { tempC: 15 });
  assert.equal(r.limit, 'current');
  near(r.Ibus, 100, 1e-5, 'pack current held at the enforced limit');
  assert.ok(r.shedK > 0 && r.shedK < 1 && r.tw < free.tw && Math.abs(r.twUnlimited - free.tw) < 1e-9, `${r.tw} vs ${free.tw}`);
  // the limited point is still an electrical equilibrium: V = E − R·I at the limit
  const b = createBattery(weak, 15);
  near(r.Vbus, b.ocvQ(r.usedAh) - 100 * b.packRQ(r.usedAh, 15), 1e-6, 'bus voltage at the limit');
  assert.equal(free.limit, null);
});
