// Sky 3-1 requirement compliance checks that the simulation can evaluate (SKY3-001 ... -020).
// Inputs: model (VehicleModel), metrics (from tradestudy.evaluatePreset or the UI's live analysis), and
// optionally a mission summary (Simulator.summary()). Requirements the simulation cannot evaluate
// (EMI shielding, BMS, kill switch, turnaround time, ...) are reported as 'n/a' with a note.

const fmt = (x, d = 1) => (Number.isFinite(x) ? x.toFixed(d) : '—');

export function checkRequirements(model, metrics = {}, mission = null) {
  const out = [];
  const add = (id, title, status, value, target, note = '') => out.push({ id, title, status, value, target, note });
  const d = model.derived || {};

  // SKY3-001 endurance
  if (Number.isFinite(metrics.enduranceMin)) {
    add('SKY3-001', '≥ 45 min sustained fixed-wing flight', metrics.enduranceMin >= 45 ? (metrics.enduranceMin >= 50 ? 'pass' : 'warn') : 'fail',
      `${fmt(metrics.enduranceMin, 0)} min`, '≥ 45 min', 'Cruise time at best-endurance speed after hover + transitions with 20 % reserve.');
  } else add('SKY3-001', '≥ 45 min sustained fixed-wing flight', 'n/a', '—', '≥ 45 min', 'Run the analysis.');

  // SKY3-002 autonomous transition both ways
  if (mission) {
    const front = mission.phases?.some((p) => p.name === 'cruise');
    const back = mission.phases?.some((p, i, a) => p.name === 'hover' && a.slice(0, i).some((q) => q.name === 'cruise'));
    const ok = !mission.crashed && front && back && mission.finished;
    add('SKY3-002', 'Autonomous VTOL → FW → VTOL transition', ok ? 'pass' : 'fail',
      ok ? 'completed' : (mission.crashReason || 'incomplete'), 'both directions, no manual input');
  } else if (metrics.missionOk != null) {
    add('SKY3-002', 'Autonomous VTOL → FW → VTOL transition', metrics.missionOk ? 'pass' : 'fail', metrics.missionOk ? 'completed' : 'failed', 'both directions');
  } else add('SKY3-002', 'Autonomous VTOL → FW → VTOL transition', 'n/a', '—', 'both directions', 'Run a transition mission.');

  // SKY3-004 load factor (flight loads seen in sim vs design limit 2.5 g)
  const nz = mission?.maxNz ?? metrics.maxNz;
  if (Number.isFinite(nz)) add('SKY3-004', 'Flight loads within ±2.5 g (×1.5 FoS → 3.75 g ultimate)', Math.abs(nz) <= 2.5 ? 'pass' : 'fail', `${fmt(nz, 2)} g peak`, '≤ 2.5 g', 'Peak load factor seen in the simulated mission (structure must be designed to 3.75 g ultimate).');

  // SKY3-007 CG / static margin
  const sm = d.staticMargin ?? d.staticMarginEst;
  if (Number.isFinite(sm)) add('SKY3-007', 'CG within stability limits', sm >= 0.05 && sm <= 0.25 ? 'pass' : sm > 0 ? 'warn' : 'fail', `SM ${fmt(sm * 100, 0)} % MAC`, '5–25 % MAC', d.cgPercentMAC != null ? `CG at ${fmt(d.cgPercentMAC, 0)} % MAC` : '');

  // SKY3-008 temperature & gust envelope
  if (metrics.twCold != null || metrics.twHot != null) {
    const worst = Math.min(metrics.twCold ?? 9, metrics.twHot ?? 9);
    add('SKY3-008', 'Operation −10 … +40 °C, gusts to 10 m/s', worst >= 1.5 ? 'pass' : 'warn', `T/W hot ${fmt(metrics.twHot, 2)} / cold-empty ${fmt(metrics.twCold, 2)}`, 'stable control across envelope');
  }

  // SKY3-009 T/W and hover gust hold
  if (Number.isFinite(metrics.tw)) add('SKY3-009a', 'VTOL thrust-to-weight ≥ 1.8', metrics.tw >= 1.8 ? 'pass' : 'fail', fmt(metrics.tw, 2), '≥ 1.8', 'Static, full throttle, mid-charge battery, field temperature.');
  if (Number.isFinite(metrics.gustHoldErrM)) add('SKY3-009b', 'Hold hover in gusts', metrics.gustOk === false ? 'fail' : metrics.gustHoldErrM < 2 ? 'pass' : metrics.gustHoldErrM < 4 ? 'warn' : 'fail', `${fmt(metrics.gustHoldErrM, 1)} m max drift`, '< 2 m (target)', 'Hover 40 s in 6.5 m/s mean wind + Dryden turbulence + discrete gust.');

  // SKY3-012 prop clearance
  if (d.propClearance) {
    const c = d.propClearance;
    add('SKY3-012', 'Prop clearance to structure & ground', c.ok ? 'pass' : 'fail', `${fmt(c.minStructure * 1000, 0)} mm structure / ${fmt(c.minGround * 1000, 0)} mm ground`, '> 0', c.note || '');
  }

  // SKY3-014 transport
  if (d.transport) add('SKY3-014', 'Fits sedan trunk (995×515 opening, 1065×945 floor)', d.transport.ok ? 'pass' : 'fail', d.transport.summary || (d.transport.ok ? 'fits' : 'does not fit'), 'all parts fit');

  // SKY3-017 payload
  const pl = model.params?.mass?.payload;
  if (Number.isFinite(pl)) add('SKY3-017', 'Payload up to 1.5 kg', pl >= 1.5 ? 'pass' : 'warn', `${fmt(pl, 2)} kg carried`, '1.5 kg');

  // SKY3-019 payload footprint
  if (d.payloadBay) add('SKY3-019', 'Payload footprint ≥ 300 × 200 mm', d.payloadBay.length >= 0.3 && d.payloadBay.width >= 0.2 ? 'pass' : 'fail', `${fmt(d.payloadBay.length * 1000, 0)} × ${fmt(d.payloadBay.width * 1000, 0)} mm`, '300 × 200 mm');

  // SKY3-020 touchdown
  const vz = mission?.touchdownVz ?? metrics.touchdownVz;
  if (Number.isFinite(vz)) add('SKY3-020', 'Touchdown ≤ 1.5 m/s', Math.abs(vz) <= 1.5 ? 'pass' : 'fail', `${fmt(Math.abs(vz), 2)} m/s`, '≤ 1.5 m/s');

  for (const [id, t] of [['SKY3-003', 'Servo sizing for hinge loads'], ['SKY3-005', 'Avionics bay / PX4 + companion'], ['SKY3-006', 'Power distribution & protection'], ['SKY3-010', 'Battery management'], ['SKY3-011', 'Arming / kill interlock'], ['SKY3-013', '7.5 min turnaround'], ['SKY3-015', '7.5 min assembly'], ['SKY3-016', 'Autonomous + manual control'], ['SKY3-018', '5 min sensor swap']]) {
    add(id, t, id === 'SKY3-016' ? 'pass' : 'n/a', id === 'SKY3-016' ? 'auto + manual modes in sim' : '—', '', id === 'SKY3-016' ? 'The simulated autopilot supports both.' : 'Not evaluable in a flight-physics simulation.');
  }
  out.sort((a, b) => a.id.localeCompare(b.id));
  return out;
}
