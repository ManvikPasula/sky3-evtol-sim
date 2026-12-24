// Sky 3-1 requirement compliance checks that the simulation can evaluate (SKY3-001 … -020).
//
// checkRequirements(model, metrics, missionSummary) → [{ id, title, status 'pass'|'warn'|'fail'|'n/a', value,
// target, note }], sorted by id. Cheap and synchronous (no trims, no missions): it grades the numbers it is
// given. metrics come from tradestudy.evaluatePreset (complete set) or the UI's live analysis (subset:
// enduranceMin, tw, twHot, twCold, gust/mission results); a missing input gives 'n/a' with a note saying
// what to run, never a guess. missionSummary is a flown transition-test summary (Simulator.summary()).
//
// NUMBERS (all SI; g = 9.80665 m/s²):
//   001 endurance ≥ 45 min of fixed-wing cruise at the design cruise speed, after the VTOL segments and a
//       20 % reserve, energy to the cutoff voltage at the landing-hover current (performance.enduranceEstimate,
//       field temperature, isothermal pack): nominal < 45 → fail. The reference-mission energy and battery
//       margin (performance.missionEnergy) are reported in the note. Temperature corners are graded under 008.
//       (A corner value below 45 min still turns 001 into 'warn', as before, so the 001 row flags it.)
//       Endurance-budget status (F20, G9): a budget that broke a pack limit (metrics.enduranceLimitsOk false) is at
//       least 'warn'; the touchdown reserve (hover minutes, Wh) is reported.
//   004 limit load 2.5 g (ultimate 3.75 g with FoS 1.5): flown peak n_z, and the 10 m/s gust (SKY3-008) load
//       at cruise speed (Pratt–Walker: Δn = K_g ρ U V a / (2 W/S), K_g = 0.88 μ/(5.3 + μ),
//       μ = 2 (W/S)/(ρ c̄ a g)), capped by the stall-limited n = (V/V_s)²; V_A = V_s √2.5.
//   007 static margin 5–25 % MAC, and the CG inside the hover thrust polygon (all balanced hover shares > 0).
//   008 −10 … +40 °C: static T/W with pack sag at both corners (SKY3-009 target 1.8; < 1.8 → warn,
//       moment-balanced value < 1.3 → fail: < 30 % control headroom in hover), cold battery derating
//       (capacity factor, resistance factor from battery.js), steady 10 m/s wind hover trim, and endurance in
//       the cold with pack self-heating (performance.coldEnduranceStudy). COLD POLICY: pre-warmed pack (+20 °C
//       at take-off in −10 °C air) < 45 min → fail (no procedure short of a bigger pack recovers it); cold-
//       soaked pack (−10 °C at take-off) < 45 min while pre-warmed ≥ 45 → warn, mitigation: keep packs in an
//       insulated / heated box until take-off. 40 °C: endurance < 45 → warn; peak pack temperature in the
//       mission > 60 °C (Li-ion discharge limit) → warn (mitigation: bay cooling air, shorter hover).
//   009a static T/W ≥ 1.8: full throttle, motor/prop torque equilibrium, mid-charge with pack sag, field
//       temperature (performance.staticThrustToWeight); fallback: the builder's estimate (flagged). Also graded at the
//       LANDING state of the endurance budget (metrics.twLanding: 20 % charge reserve, touchdown pack temperature; G9) in
//       the same row: landing-state T/W < 1.8 → warn (off-reference state, as the 001 / 008 corners), moment-balanced
//       landing-state T/W < 1.3 → fail (< 30 % control headroom, as 008).
//   009b hold hover in gusts: flown hover-gust max horizontal error, the worse of the side (90°) and head-on
//       (0°) gust when both were flown, graded on the WORST run when several turbulence seeds were flown
//       (gustHoldMaxM, TRUE position incl. GNSS drift; the scored gustHoldErrM is the controller's seed-mean hold error
//       on its navigation estimate — see tradestudy.gustMetrics; pass < 2 m, warn 2–4 m, fail > 4 m or
//       crash) and the steady 10 m/s wind trim (no trim in any orientation → fail).
//   014 transport, 012 prop clearance, 019 payload footprint ≥ 300 × 200 mm: from the builder's geometry.
//   017 payload 1.5 kg carried (all performance numbers are computed at that MTOW).
//   020 touchdown ≤ 1.5 m/s (flown).

import { G0 } from '../core/math.js';
import { createBattery } from '../physics/battery.js';

const fmt = (x, d = 1) => (Number.isFinite(x) ? x.toFixed(d) : '—');
/** Minutes against the 45 min requirement: one decimal, more while the rounded value would hide that x < 45 (44.98 → "44.98"). */
const fmtMin = (x, lim = 45) => { if (!Number.isFinite(x)) return '—'; let d = 1, t = x.toFixed(d); while (d < 4 && x < lim && parseFloat(t) >= lim) t = x.toFixed(++d); return t; };
const RHO0 = 1.225;

/** Gust and stall-limited load factors at airspeed V (sea-level ρ), see header. */
export function gustLoadFactor(model, V, U = 10) {
  const d = model.derived || {};
  const S = model.ref?.S, b = model.ref?.b, c = d.mac ?? (S && b ? S / b : null);
  const W = model.mass * G0;
  if (!(S > 0 && b > 0 && c > 0 && V > 0)) return null;
  const AR = (b * b) / S;
  const a = (2 * Math.PI * AR) / (2 + Math.sqrt(AR * AR + 4));   // 3-D lift-curve slope (Helmbold)
  const ws = W / S;
  const mu = (2 * ws) / (RHO0 * c * a * G0);
  const Kg = (0.88 * mu) / (5.3 + mu);
  const nGust = 1 + (Kg * RHO0 * U * V * a) / (2 * ws);
  const vs = d.vStall;
  const nStall = vs > 0 ? (V / vs) ** 2 : Infinity;
  return { nGust, nStall, n: Math.min(nGust, nStall), Kg, mu, a, vA: vs > 0 ? vs * Math.sqrt(2.5) : null };
}

export function checkRequirements(model, metrics = {}, mission = null) {
  const out = [];
  const add = (id, title, status, value, target, note = '') => out.push({ id, title, status, value, target, note });
  const d = model.derived || {};
  const m = metrics || {};
  const cruiseV = m.cruiseV ?? model.control?.cruiseSpeed ?? 17;

  // ---- SKY3-001 endurance
  {
    const t = '≥ 45 min sustained fixed-wing flight';
    const e = m.enduranceMin;
    if (Number.isFinite(e)) {
      const corners = [['−10 °C', m.enduranceColdMin], ['40 °C', m.enduranceHotMin]].filter(([, v]) => Number.isFinite(v));
      const bad = corners.filter(([, v]) => v < 45);
      let status = e < 45 ? 'fail' : bad.length ? 'warn' : 'pass';
      let val = `${fmtMin(e)} min` + (corners.length ? ` (${corners.map(([k, v]) => `${k} ${fmtMin(v)}`).join(', ')})` : '');
      // endurance-budget status and reserve (F20, G9; performance.js enduranceBudget): a budget that broke a pack limit on the
      // way (current above the continuous rating, cutoff, temperature) is at least a warn; the reserve left at touchdown is shown
      let budgetTxt = '';
      if (m.enduranceStatus != null) {
        if (m.enduranceLimitsOk === false && status === 'pass') status = 'warn';
        if (Number.isFinite(m.reserveHoverMin)) val += `; reserve ${fmt(m.reserveHoverMin, 1)} hover-min`;
        if (m.enduranceLimitsOk === false) val += ` (pack limits: ${(m.enduranceViolations || []).join(', ') || 'violated'})`;
        budgetTxt = ` Budget ${m.enduranceStatus}${m.enduranceLimitsOk === false ? ', pack limits violated' : m.enduranceLimitsOk ? ', within pack limits' : ''}${Number.isFinite(m.reserveWh) ? `; reserve ${fmt(m.reserveWh, 1)} Wh at touchdown` : ''}.`;
      }
      const mission = Number.isFinite(m.missionEnergyWh)
        ? ` Reference mission (climb 30 m, both transitions, 45 min cruise, landing): ${fmt(m.missionEnergyWh, 0)} Wh${m.missionEnergySource ? ` (${m.missionEnergySource})` : ''}${Number.isFinite(m.batteryMarginPct) ? `, battery margin ${m.batteryMarginPct >= 0 ? '+' : ''}${fmt(m.batteryMarginPct, 0)} % over the energy available above the reserve` : ''}.`
        : '';
      const coldTxt = Number.isFinite(m.enduranceColdWarmMin) ? ` −10 °C with a cold-soaked pack (self-heating included); pre-warmed (+20 °C) pack ${fmtMin(m.enduranceColdWarmMin)} min — see SKY3-008.` : ' Corner values below 45 min are graded under SKY3-008.';
      add('SKY3-001', t, status, val, '≥ 45 min',
        `Cruise at ${fmt(m.cruiseV ?? cruiseV, 1)} m/s${m.cruiseV == null ? ' (assumed design speed)' : ''} after hover and both transitions, 20 % reserve; energy to the cutoff voltage at the landing-hover current (sag and temperature included).`
        + budgetTxt + mission + (bad.length ? coldTxt : ''));
    } else add('SKY3-001', t, 'n/a', '—', '≥ 45 min', 'Run the analysis (power curve + endurance).');
  }

  // ---- SKY3-002 autonomous transition both ways
  {
    const t = 'Autonomous VTOL → FW → VTOL transition';
    if (mission) {
      const front = !!mission.front || mission.phases?.some((p) => p.name === 'cruise');
      const back = !!mission.back || mission.phases?.some((p, i, a) => p.name === 'hover' && a.slice(0, i).some((q) => q.name === 'cruise'));
      const ok = !mission.crashed && front && back && mission.finished;
      add('SKY3-002', t, ok ? 'pass' : 'fail', ok ? `completed (front ${fmt(mission.front?.duration, 1)} s, back ${fmt(mission.back?.duration, 1)} s)` : (mission.crashReason || 'incomplete'), 'both directions, no manual input');
    } else if (m.missionOk != null) {
      add('SKY3-002', t, m.missionOk ? 'pass' : 'fail', m.missionOk ? 'completed' : 'failed', 'both directions, no manual input', 'From the trade study\'s flown transition-test mission.');
    } else add('SKY3-002', t, 'n/a', '—', 'both directions, no manual input', 'Fly the transition-test mission.');
  }

  // ---- SKY3-004 flight loads
  {
    const t = 'Flight loads within ±2.5 g (×1.5 FoS → 3.75 g ultimate)';
    // flight loads: airborne n_z (no gear contact) and the total specific force |f|/g (thrust-axis load of a
    // nose-up tailsitter); the touchdown impulse is a landing-gear load and is reported separately
    const nzAir = mission ? (mission.maxNzAir ?? mission.maxNz) : m.maxNz;
    const nzMin = mission ? (mission.minNzAir ?? mission.minNz) : m.minNz;
    const loadG = mission ? mission.maxLoadG : m.maxLoadG;
    const nz = Math.max(nzAir ?? -Infinity, loadG ?? -Infinity, Number.isFinite(nzMin) ? -nzMin : -Infinity);
    const nGround = mission ? mission.maxNz : m.maxNzWithGround;
    const gl = gustLoadFactor(model, cruiseV, 10);
    const parts = [];
    let status = 'n/a';
    if (Number.isFinite(nz)) { parts.push(`flown ${fmt(nz, 2)} g`); status = nz <= 2.5 ? 'pass' : 'fail'; }
    if (Number.isFinite(nGround) && nGround > nz + 1e-6) parts.push(`touchdown (gear) ${fmt(nGround, 2)} g`);
    if (gl) {
      parts.push(`10 m/s gust at ${fmt(cruiseV, 0)} m/s: ${fmt(gl.n, 2)} g (${gl.nStall < gl.nGust ? 'stall-limited' : 'gust'})`);
      if (gl.n > 2.5 && status !== 'fail') status = 'warn';
      else if (status === 'n/a') status = 'pass';
    }
    add('SKY3-004', t, status, parts.join('; ') || '—', '≤ 2.5 g limit',
      gl ? `Pratt–Walker gust load (K_g ${fmt(gl.Kg, 2)}, a ${fmt(gl.a, 2)}/rad) capped by the stall-limited (V/V_s)² = ${fmt(gl.nStall, 2)}; manoeuvre speed V_A = V_s√2.5 = ${fmt(gl.vA, 1)} m/s (keep FW speed ≤ V_A for stall-limited gust loads). Structure must carry 3.75 g ultimate.` : 'Fly the transition-test mission for the flown load factor.');
  }

  // ---- SKY3-007 CG / static margin / hover balance
  {
    const sm = d.staticMargin ?? d.staticMarginEst;
    const shares = d.hoverShares;
    const negShare = Array.isArray(shares) && shares.some((s) => s < -1e-6);
    if (Number.isFinite(sm)) {
      const st = negShare || sm <= 0 ? 'fail' : sm >= 0.05 && sm <= 0.25 ? 'pass' : 'warn';
      add('SKY3-007', 'CG within stability limits (FW static margin, hover balance)', st, `SM ${fmt(sm * 100, 0)} % MAC`, '5–25 % MAC; CG inside hover thrust polygon',
        `${d.cgPercentMAC != null ? `CG at ${fmt(d.cgPercentMAC, 0)} % MAC. ` : ''}${negShare ? 'A rotor would need negative thrust to balance the hover: CG outside the thrust polygon.' : 'Hover balance: all rotors carry positive thrust.'}`);
    } else add('SKY3-007', 'CG within stability limits', 'n/a', '—', '5–25 % MAC', 'No static-margin estimate.');
  }

  // ---- SKY3-008 temperature & gust envelope
  {
    const t = 'Operation −10 … +40 °C, gusts to 10 m/s';
    const parts = [], notes = [];
    let status = 'n/a';
    const worse = (s) => { const r = { 'n/a': 0, pass: 1, warn: 2, fail: 3 }; if (r[s] > r[status]) status = s; };
    if (Number.isFinite(m.twCold) || Number.isFinite(m.twHot)) {
      parts.push(`T/W −10 °C ${fmt(m.twCold, 2)} / 40 °C ${fmt(m.twHot, 2)}`);
      const lo = Math.min(m.twCold ?? Infinity, m.twHot ?? Infinity);
      worse(lo >= 1.8 ? 'pass' : 'warn');
      // balanced (first rotor to saturate) value scales with the static T/W of the same rotor set; worst of the
      // field and both corners, as the trade study's hard-fail check (twBalancedWorst)
      if (Number.isFinite(m.twBalanced) && Number.isFinite(m.tw) && m.tw > 0) {
        const balLo = Number.isFinite(m.twBalancedWorst) ? m.twBalancedWorst : (m.twBalanced * Math.min(lo, m.tw)) / m.tw;
        if (balLo < 1.3) { worse('fail'); notes.push(`moment-balanced T/W at the worst corner ≈ ${fmt(balLo, 2)} < 1.3 (less than 30 % control headroom in hover)`); }
      }
    }
    if (model.battery) {
      const bc = createBattery(model.battery, -10);
      notes.push(`cold pack: capacity × ${fmt(bc.capacityFactorT, 2)}, resistance × ${fmt(bc.resistanceFactorT, 2)}`);
    }
    if (Number.isFinite(m.enduranceColdMin)) {
      const warm = m.enduranceColdWarmMin;
      parts.push(`endurance −10 °C ${fmtMin(m.enduranceColdMin)} min${Number.isFinite(warm) ? ` cold-soaked / ${fmtMin(warm)} min pre-warmed` : ''}`);
      if (Number.isFinite(warm)) {
        // cold policy (header): pre-warmed < 45 → fail; cold-soaked < 45 with pre-warmed ≥ 45 → warn + mitigation
        if (warm < 45) { worse('fail'); notes.push(`45 min not reached at −10 °C even with a pack pre-warmed to +20 °C (${fmtMin(warm)} min): needs a bigger pack or lower cruise power`); }
        else if (m.enduranceColdMin < 45) { worse('warn'); notes.push(`cold-soaked pack gives ${fmtMin(m.enduranceColdMin)} min < 45: keep packs in an insulated / heated box until take-off (≥ +20 °C gives ${fmtMin(warm)} min)`); }
        else worse('pass');
        if (Number.isFinite(m.packTempColdLandC)) notes.push(`self-heating: cold-soaked pack at ${fmt(m.packTempColdLandC, 1)} °C when the landing starts`);
      }
    }
    if (Number.isFinite(m.packTempHotMaxC)) {
      parts.push(`peak pack temperature at 40 °C ${fmt(m.packTempHotMaxC, 1)} °C`);
      if (m.packTempHotMaxC > 60) { worse('warn'); notes.push('pack exceeds the 60 °C Li-ion discharge limit in the 40 °C mission: bay cooling air or less hover time'); }
    }
    if (m.windOk != null) {
      parts.push(`10 m/s wind hover ${m.windOk ? (m.windAllDirOk ? 'all orientations' : 'weathervaned only') : 'NO TRIM'}`);
      worse(m.windOk ? 'pass' : 'fail');
    }
    if (m.gustOk === false) worse('fail');
    add('SKY3-008', t, status, parts.join('; ') || '—', 'T/W ≥ 1.8 and hover authority across the envelope', [...notes, ...(status === 'n/a' ? ['Run the analysis.'] : [])].join('; '));
  }

  // ---- SKY3-009a T/W
  {
    const t = 'VTOL thrust-to-weight ≥ 1.8';
    let tw = m.tw, src = 'motor/prop full-throttle equilibrium, mid-charge with pack sag, field temperature';
    if (!Number.isFinite(tw) && Number.isFinite(d.TWsag)) { tw = d.TWsag; src = 'builder estimate (FM 0.65 momentum model, with sag) — run the analysis for the BEMT value'; }
    if (Number.isFinite(tw)) {
      const extra = [];
      if (Number.isFinite(m.twBalanced)) extra.push(`moment-balanced ${fmt(m.twBalanced, 2)}`);
      if (Number.isFinite(m.fullThrottleCellA) && Number.isFinite(m.maxCellA)) extra.push(`full-throttle cell current ${fmt(m.fullThrottleCellA, 1)} A of ${fmt(m.maxCellA, 0)} A`);
      const over = Number.isFinite(m.fullThrottleCellA) && Number.isFinite(m.maxCellA) && m.fullThrottleCellA > m.maxCellA;
      let status = tw >= 1.8 ? (over ? 'warn' : 'pass') : 'fail';
      let value = `${fmt(tw, 2)}${extra.length ? ` (${extra.join(', ')})` : ''}`;
      let note = `Static, ${src}.${over ? ' Full throttle exceeds the cell current rating: a thrust cap is needed, which lowers the usable T/W.' : ''}`;
      // the same requirement at the LANDING state of the endurance budget (G9: charge drawn to the 20 % reserve, touchdown pack
      // temperature; performance.js enduranceEstimate landing.tw) — the thrust left for a go-around or a gusty landing. Graded in
      // the same row (one row per requirement id), with the convention of SKY3-001 / -008 for off-reference states: the take-off
      // (mid-charge) value below 1.8 fails; the landing-state value below 1.8 is a warn; a moment-balanced landing-state value
      // below 1.3 (< 30 % control headroom, as SKY3-008) fails
      const twL = m.twLanding;
      if (Number.isFinite(twL)) {
        const xl = [];
        if (Number.isFinite(m.twBalancedLanding)) xl.push(`moment-balanced ${fmt(m.twBalancedLanding, 2)}`);
        if (Number.isFinite(m.twLandingMin) && m.twLandingMin < twL - 1e-9) xl.push(`worst temperature case ${fmt(m.twLandingMin, 2)}`);
        if (Number.isFinite(m.landingSocEc)) xl.push(`SoC ${fmt(100 * m.landingSocEc, 0)} %`);
        value = `take-off ${value}; landing state ${fmt(twL, 2)}${xl.length ? ` (${xl.join(', ')})` : ''}`;
        const r = { pass: 1, warn: 2, fail: 3 };
        const worse = (s) => { if (r[s] > r[status]) status = s; };
        if (twL < 1.8) { worse('warn'); note += ` At the landing state (20 % charge reserve, touchdown pack temperature) T/W is ${fmt(twL, 2)} < 1.8.`; }
        if (Number.isFinite(m.twBalancedLanding) && m.twBalancedLanding < 1.3) { worse('fail'); note += ` Moment-balanced T/W at the landing state ${fmt(m.twBalancedLanding, 2)} < 1.3 (less than 30 % control headroom).`; }
      }
      add('SKY3-009a', t, status, value, '≥ 1.8', note);
    } else add('SKY3-009a', t, 'n/a', '—', '≥ 1.8', 'Run the analysis.');
  }

  // ---- SKY3-009b hover gust hold
  {
    const t = 'Hold hover in gusts (10 m/s)';
    // graded figure: the worst known run (several turbulence seeds: gustHoldMaxM ≥ the seed-mean gustHoldErrM)
    const gw = [m.gustHoldMaxM, m.gustHoldErrM].filter(Number.isFinite);
    const g = gw.length ? Math.max(...gw) : null;
    const multi = m.gustSeeds > 1 && Number.isFinite(m.gustHoldMaxM);
    const steady = m.windOk == null ? null : m.windOk ? (m.windAllDirOk ? 'steady 10 m/s trim in all orientations' : 'steady 10 m/s trim only when weathervaned') : 'no steady 10 m/s trim';
    if (Number.isFinite(g) || m.gustOk === false) {
      const st = m.gustOk === false ? 'fail' : g < 2 ? 'pass' : g <= 4 ? 'warn' : 'fail';
      const both = Number.isFinite(m.gustHoldSideM) && Number.isFinite(m.gustHoldHeadM);
      const dirs = !both ? '' : multi
        ? ` (worst of ${m.gustSeeds} seeds × 2 directions; seed mean side ${fmt(m.gustHoldSideM, 2)} m / head-on ${fmt(m.gustHoldHeadM, 2)} m, worst side ${fmt(m.gustHoldSideMaxM, 2)} m / head-on ${fmt(m.gustHoldHeadMaxM, 2)} m)`
        : ` (side ${fmt(m.gustHoldSideM, 2)} m, head-on ${fmt(m.gustHoldHeadM, 2)} m)`;
      const ctrl = Number.isFinite(m.gustHoldTrueErrM) && Number.isFinite(m.gustHoldErrM) ? `; controller hold error on its nav estimate ${fmt(m.gustHoldErrM, 2)} m (seed mean, worse direction; scored)` : '';
      add('SKY3-009b', t, m.windOk === false ? 'fail' : st, `${m.gustOk === false ? 'crashed' : `${fmt(g, 2)} m max drift${dirs}${ctrl}`}${steady ? `; ${steady}` : ''}`, '< 2 m (fail > 4 m)',
        `Flown: 40 s hover in 6.5 m/s mean wind + Dryden turbulence + 3.5 m/s discrete gust (≈ 10 m/s peak)${both ? ', from the side (90°) and head-on (0°); the worse direction is graded' : ''}${multi ? `, over ${m.gustSeeds} turbulence realisations (the worst run is graded)` : ''}.`);
    } else if (steady) {
      add('SKY3-009b', t, m.windOk ? 'n/a' : 'fail', steady, '< 2 m (fail > 4 m)',
        m.windOk ? `Steady wind trim is necessary, not sufficient: fly the hover-gust test.${m.windHeadMargin != null ? ` Thrust margin ${fmt(m.windHeadMargin * 100, 0)} % (head)${m.windSideMargin != null ? `, ${fmt(m.windSideMargin * 100, 0)} % (side)` : ''}.` : ''}` : 'Even a steady 10 m/s wind cannot be trimmed within the controller lean limit.');
    } else add('SKY3-009b', t, 'n/a', '—', '< 2 m', 'Fly the hover-gust test.');
  }

  // ---- SKY3-012 prop clearance
  if (d.propClearance) {
    const c = d.propClearance;
    // tilting rotors: the whole servo travel is swept (builder tiltClearanceSweep); a strike (disc clearance < 10 mm) inside the
    // servo limits fails the requirement, and the value names the swept minimum and the strike-free range
    const ts = c.tilt && c.tilt.servos && c.tilt.servos.length ? c.tilt.servos : null;
    const tiltVal = ts ? `; tilt range ${fmt(Math.min(...ts.map((x) => (x.minClearance ?? Infinity))) * 1000, 0)} mm min over travel` : '';
    add('SKY3-012', 'Prop clearance to structure & ground' + (ts ? ' (incl. tilt range)' : ''), c.ok ? 'pass' : 'fail', `${fmt(c.minStructure * 1000, 0)} mm structure / ${fmt(c.minGround * 1000, 0)} mm ground${tiltVal}`, ts ? '> 0 (tilt range ≥ 10 mm)' : '> 0', c.note || '');
  }

  // ---- SKY3-014 transport
  if (d.transport) add('SKY3-014', 'Fits sedan trunk (995×515 opening, 1065×945 floor)', d.transport.ok ? 'pass' : 'fail', d.transport.summary || (d.transport.ok ? `fits (${d.transport.pieces ?? '?'} pieces)` : 'does not fit'), 'all parts fit');

  // ---- SKY3-017 payload
  {
    const pl = m.payloadKg ?? model.params?.mass?.payload;
    if (Number.isFinite(pl)) add('SKY3-017', 'Payload up to 1.5 kg', pl >= 1.5 ? 'pass' : 'fail', `${fmt(pl, 2)} kg carried`, '1.5 kg', 'All performance figures are computed at the MTOW including this payload.');
    else add('SKY3-017', 'Payload up to 1.5 kg', 'n/a', '—', '1.5 kg');
  }

  // ---- SKY3-019 payload footprint
  if (d.payloadBay) add('SKY3-019', 'Payload footprint ≥ 300 × 200 mm', d.payloadBay.length >= 0.3 && d.payloadBay.width >= 0.2 ? 'pass' : 'fail', `${fmt(d.payloadBay.length * 1000, 0)} × ${fmt(d.payloadBay.width * 1000, 0)} mm`, '300 × 200 mm');

  // ---- SKY3-020 touchdown
  {
    const vz = mission?.touchdownVz ?? m.touchdownVz;
    if (Number.isFinite(vz)) add('SKY3-020', 'Touchdown ≤ 1.5 m/s', Math.abs(vz) <= 1.5 ? 'pass' : 'fail', `${fmt(Math.abs(vz), 2)} m/s`, '≤ 1.5 m/s', 'Flown transition-test landing.');
    else add('SKY3-020', 'Touchdown ≤ 1.5 m/s', 'n/a', '—', '≤ 1.5 m/s', `Fly a mission (commanded final descent ${fmt(model.control?.landFinalDescent, 1)} m/s).`);
  }

  for (const [id, t] of [['SKY3-003', 'Servo sizing for hinge loads'], ['SKY3-005', 'Avionics bay / PX4 + companion'], ['SKY3-006', 'Power distribution & protection'], ['SKY3-010', 'Battery management'], ['SKY3-011', 'Arming / kill interlock'], ['SKY3-013', '7.5 min turnaround'], ['SKY3-015', '7.5 min assembly'], ['SKY3-016', 'Autonomous + manual control'], ['SKY3-018', '5 min sensor swap']]) {
    add(id, t, id === 'SKY3-016' ? 'pass' : 'n/a', id === 'SKY3-016' ? 'auto + manual modes in sim' : '—', '', id === 'SKY3-016' ? 'The simulated autopilot supports both.' : 'Not evaluable in a flight-physics simulation.');
  }
  out.sort((a, b) => a.id.localeCompare(b.id));
  return out;
}
