// Configuration suggestions (src/analysis/suggest.js): the shared mass report against scripts/parts.js, the CG /
// static-margin rule with its exact moves, the exact minimum-movement placement against brute force, and the
// summary-driven thermal / loads / flight / endurance rules on synthetic summaries (no missions are flown here).
import test from 'node:test';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import fs from 'node:fs';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';
import { importParts } from '../src/vehicle/parts.js';
import { massReport, suggestChanges, suggestionTargets, optimizePlacement, applyChange } from '../src/analysis/suggest.js';

const root = fileURLToPath(new URL('..', import.meta.url));
const kitFile = 'examples/parts/tilt-2p2-autonomy-kit.drone-com.json';
const kit = JSON.parse(fs.readFileSync(new URL(`../${kitFile}`, import.meta.url), 'utf8'));
const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);
const base = getPreset('tilt-2p2');
const nominal = buildVehicle(base);

test('massReport reproduces the scripts/parts.js report numbers on tilt-2p2', () => {
  const r = spawnSync(process.execPath, ['scripts/parts.js', 'report', 'tilt-2p2', kitFile, '--json'], { cwd: root, encoding: 'utf8' });
  assert.equal(r.status, 0, r.stderr);
  const cli = JSON.parse(r.stdout);
  const m1 = buildVehicle({ ...base, parts: importParts(kit) });
  for (const [blk, m] of [['before', nominal], ['after', m1]]) {
    const rep = massReport(m);
    const brief = { mass: rep.mass, cgDatum: rep.cgDatum, inertia: rep.inertia, staticMargin: rep.staticMargin, cgPercentMAC: rep.cgPercentMAC, TW: rep.TW, hoverShares: rep.hoverShares };
    assert.deepEqual(JSON.parse(JSON.stringify(brief)), cli[blk], blk);
  }
  const rep = massReport(nominal);
  // the report's own definitions
  assert.deepEqual(rep.cg, nominal.cgDatum);
  assert.equal(rep.neutralPoint, nominal.derived.neutralPointX);
  close(rep.staticMargin, (rep.cg[0] + rep.cgShiftCruiseMm[0] / 1000 - rep.neutralPoint) / rep.mac, 1e-12, 'SM definition');
  close(rep.cgMacPct, ((rep.macLE - rep.cg[0]) / rep.mac) * 100, 1e-9, '%MAC definition');
  close(rep.hoverShares.reduce((a, b) => a + b, 0), nominal.mass * 9.80665, 1e-3 * nominal.mass, 'hover shares carry the weight');
  rep.rotors.forEach((x, i) => close(x.hoverThrustFrac, rep.hoverShares[i] / rep.staticThrustPerRotor[i], 1e-12, 'utilisation'));
  assert.ok(rep.hoverThrottle.every((d) => d > 0.3 && d < 0.8), JSON.stringify(rep.hoverThrottle));
  assert.equal(rep.hoverThrottleSource, 'estimate');
  assert.ok(rep.thrustImbalance > 0.2 && rep.thrustImbalance < 0.3);   // 16.8 N on 43.6 N vs 23.1 N on 45.7 N
  assert.equal(rep.components.length, nominal.components.length);
  assert.ok(rep.components.find((c) => c.group === 'wiringMisc').follow);
  // components are back in the datum frame: their mass-weighted centroid is the CG
  const cx = rep.components.reduce((s, c) => s + c.mass * c.pos[0], 0) / rep.mass;
  close(cx, rep.cg[0], 1e-9, 'component centroid');
  assert.equal(massReport(nominal, { trim: { duty: [0.5, 0.5, 0.6, 0.6] } }).hoverThrottleSource, 'trim');
});

test('battery moved aft: CG suggestion has the right direction and size, and applying it restores the margin', () => {
  const p = JSON.parse(JSON.stringify(base));
  p.battery.x -= 0.13;
  const m = buildVehicle(p);
  const T = suggestionTargets(m);
  assert.ok(m.derived.staticMargin < T.staticMargin.min, `SM ${m.derived.staticMargin}`);
  const s = suggestChanges(m);
  const head = s.find((x) => x.id === 'cg-static-margin');
  assert.ok(head && head.severity === 'warn');
  const aim = T.staticMargin.min + T.staticMargin.aimBuffer;
  close(head.evidence.requiredCgShiftM, (aim - m.derived.staticMargin) * m.derived.mac, 1e-4, 'required CG shift');
  assert.ok(head.evidence.requiredCgShiftM > 0, 'forward');
  const mv = s.find((x) => x.id === 'cg-move-battery');
  assert.ok(mv, s.map((x) => x.id).join(', '));
  assert.equal(mv.change.kind, 'move');
  assert.equal(mv.change.param, 'battery.x');
  // magnitude: Δx_batt = Δx_cg · (M − m_wiring) / m_batt (the wiring allowance follows the CG), ±3 % (secant refinement)
  const rep = massReport(m);
  const mb = rep.components.find((c) => c.name === 'battery').mass, Meff = rep.mass - rep.components.find((c) => c.follow).mass;
  const lin = (head.evidence.requiredCgShiftM * Meff) / mb;
  assert.ok(mv.change.delta[0] > 0 && Math.abs(mv.change.delta[0] / lin - 1) < 0.03, `${mv.change.delta[0]} vs ${lin}`);
  close(mv.change.to - mv.change.from, mv.change.delta[0], 1e-4, 'from/to');
  // the move applied to the params restores the aim (rebuilt), and expected says so
  const m2 = buildVehicle(applyChange(m.params, mv.change));
  close(m2.derived.staticMargin, aim, 5e-4, 'rebuilt SM');
  assert.equal(mv.expected.verified, true);
  close(mv.expected.staticMargin, m2.derived.staticMargin, 1e-4, 'expected SM');
  assert.ok(m2.derived.packaging.ok);
  // other options: the combined minimum-movement move and nose ballast both land on the aim too
  const comb = s.find((x) => x.id === 'cg-move-combined');
  assert.ok(comb && comb.change.moves.length >= 2 && comb.change.moves.every((c) => c.delta[0] > 0));
  close(buildVehicle(applyChange(m.params, comb.change)).derived.staticMargin, aim, 2e-3, 'combined SM');
  const bal = s.find((x) => x.id === 'cg-ballast');
  assert.ok(bal && bal.change.to > 0 && bal.change.pos[0] > 0.4, 'nose ballast');
  close(bal.expected.staticMargin, aim, 5e-4, 'ballast SM');
  // the wording rule: options, no "best"
  assert.ok(s.every((x) => !/\bbest\b/i.test(`${x.title} ${x.detail}`)));
  // a forward CG (SM above the band) asks for an aft move
  const p3 = JSON.parse(JSON.stringify(base));
  p3.mass.extra = 0.6; p3.mass.extraX = 0.5;
  const s3 = suggestChanges(buildVehicle(p3), { verify: false });
  const h3 = s3.find((x) => x.id === 'cg-static-margin');
  assert.ok(h3 && h3.evidence.requiredCgShiftM < 0);
});

/** Brute force over a grid of two movable items (1-D): min Σ w d² s.t. the CG constraint (or least CG error). */
function brute(m, pos, w, lo, hi, M, c0, target, step) {
  let best = null;
  for (let d0 = lo[0]; d0 <= hi[0] + 1e-12; d0 += step) for (let d1 = lo[1]; d1 <= hi[1] + 1e-12; d1 += step) {
    const cg = c0 + (m[0] * d0 + m[1] * d1) / M;
    const err = Math.abs(cg - target), cost = w[0] * d0 * d0 + w[1] * d1 * d1;
    if (!best || err < best.err - 1e-9 || (Math.abs(err - best.err) <= 1e-9 && cost < best.cost)) best = { err, cost, d: [d0, d1], cg };
  }
  return best;
}

test('optimizePlacement: exact on a feasible case, least squares when infeasible, bounds respected (brute force)', () => {
  const comps = [
    { name: 'battery', mass: 1.8, pos: [-0.2, 0, 0.08] }, { name: 'payload', mass: 1.5, pos: [0.06, 0, 0.07] },
    { name: 'airframe', mass: 4.0, pos: [0.0, 0, 0.0] }, { name: 'wiring', mass: 0.5, pos: [9, 9, 9], follow: true },
  ];
  const M = 7.3, c0 = (1.8 * -0.2 + 1.5 * 0.06) / M;
  const movable = [{ name: 'battery', min: [-0.35, null, null], max: [-0.1, null, null] }, { name: 'payload', min: [0.0, null, null], max: [0.1, null, null] }];
  // feasible: equal weights → d ∝ m (Lagrange), checked analytically and by brute force
  const target = c0 + 0.02;
  const r = optimizePlacement(comps, { movable, targetCg: [target, null, null] });
  assert.equal(r.feasible, true);
  close(r.cg[0], target, 1e-12, 'cg hits target');
  close(r.residual[0], 0, 1e-12, 'residual');
  const lam = (0.02 * M) / (1.8 ** 2 + 1.5 ** 2);
  close(r.moves.find((x) => x.name === 'battery').delta[0], lam * 1.8, 1e-12, 'battery d');
  close(r.moves.find((x) => x.name === 'payload').delta[0], lam * 1.5, 1e-12, 'payload d');
  assert.deepEqual(r.positions.battery.slice(1), [0, 0.08]);
  const b = brute([1.8, 1.5], null, [1, 1], [-0.15, -0.06], [0.1, 0.04], M, c0, target, 0.0005);
  const cost = (lam * 1.8) ** 2 + (lam * 1.5) ** 2;
  assert.ok(cost <= b.cost + 1e-9 && b.err < 2e-4, `${cost} vs brute ${b.cost}`);
  // weighted, with the payload bound active: the battery takes the rest
  const rw = optimizePlacement(comps, { movable, targetCg: [c0 + 0.03, null, null], weights: { battery: 1, payload: 0.2 } });
  const dp = rw.moves.find((x) => x.name === 'payload').delta[0], db = rw.moves.find((x) => x.name === 'battery').delta[0];
  close(dp, 0.04, 1e-12, 'payload at its bound');
  close(1.8 * db + 1.5 * dp, 0.03 * M, 1e-12, 'constraint');
  const bw = brute([1.8, 1.5], null, [1, 0.2], [-0.15, -0.06], [0.1, 0.04], M, c0, c0 + 0.03, 0.0005);
  assert.ok(db * db + 0.2 * dp * dp <= bw.cost + 1e-9);
  // infeasible: both at their forward bounds; least-squares CG error, exactly the brute-force optimum
  const ri = optimizePlacement(comps, { movable, targetCg: [c0 + 0.2, null, null] });
  assert.equal(ri.feasible, false);
  assert.deepEqual(ri.positions.battery[0], -0.1);
  assert.deepEqual(ri.positions.payload[0], 0.1);
  const bi = brute([1.8, 1.5], null, [1, 1], [-0.15, -0.06], [0.1, 0.04], M, c0, c0 + 0.2, 0.0005);
  close(Math.abs(ri.residual[0]), bi.err, 1e-9, 'least-squares residual');
  for (const x of [r, rw, ri]) {
    assert.ok(x.positions.battery[0] >= -0.35 - 1e-12 && x.positions.battery[0] <= -0.1 + 1e-12);
    assert.ok(x.positions.payload[0] >= 0 - 1e-12 && x.positions.payload[0] <= 0.1 + 1e-12);
  }
  // fixedMass false: a ballast point mass removes the remaining residual
  const rb = optimizePlacement(comps, { movable, targetCg: [c0 + 0.2, null, null], fixedMass: false, ballastAt: [0.5, 0, 0] });
  const cgB = (M * rb.cg[0] + rb.ballast.mass * 0.5) / (M + rb.ballast.mass);
  close(cgB, c0 + 0.2, 1e-12, 'ballast closes the gap');
  // three items, 2-D target, a random-free deterministic brute-force check on y
  const r3 = optimizePlacement(comps, { movable: [{ name: 'battery', min: [-0.3, -0.05, 0.08], max: [-0.1, 0.05, 0.08] }, { name: 'payload', min: [0.06, -0.02, 0.07], max: [0.06, 0.02, 0.07] }], targetCg: [null, 0.01, null] });
  assert.equal(r3.feasible, true);
  close(r3.cg[1], 0.01, 1e-12, 'y target');
  assert.equal(r3.positions.battery[0], -0.2, 'free x axis: no x move');
  assert.throws(() => optimizePlacement(comps, { movable: [{ name: 'nope' }], targetCg: [0, null, null] }), /not a component/);
});

/** A compact summary of a finished, healthy flight (only the fields the rules read). */
function nominalSummary(extra = {}) {
  return {
    model: 'tilt-2p2', crashed: false, crashReason: null, finished: true, simTime: 200, missionTimeS: 200, totalWh: 40,
    phases: [{ name: 'takeoff', t0: 0, t1: 20 }, { name: 'hover', t0: 20, t1: 40 }, { name: 'front', t0: 40, t1: 50 }, { name: 'cruise', t0: 50, t1: 150 }, { name: 'back', t0: 150, t1: 165 }, { name: 'land', t0: 165, t1: 200 }],
    front: { duration: 10, altLoss: 0.8, altGain: 0.2, maxStallLoadAtVs: 0.02, maxAlphaDeg: 8 }, back: { duration: 15, altLoss: 0.3, altGain: 1.1, maxStallLoadAtVs: 0.05 },
    cruiseVminSteady: 16.4, cruiseSpeedMargin: 1.45, cruiseSteadyPowerW: 290, touchdownVz: 0.6, maxLoadG: 1.4, maxNzAir: 1.4, maxAttitudeDeg: 9,
    attitudeDev: { byPhase: { hover: { rollDeg: 3, pitchDeg: 4 }, front: { rollDeg: 2, pitchDeg: 9 } } },
    quadChutes: 0, quadChuteEvents: [], energyByPhaseWh: { takeoff: 5, hover: 6, front: 3, cruise: 20, back: 3, land: 3 },
    battery: { finalSocDeliverable: 0.82, peakCurrentA: 130, peakCellCurrentA: 32.5, terminalWh: 40 },
    limitExposure: { battery: { continuousCellA: 45, overCurrentEpisodeMaxS: 0, timeAboveContinuousS: 0, brownouts: 0, timeBelowCutoffS: 0 }, servo: { n: 2, overloadMaxS: 0 } },
    rotorValidity: { maxTipMach: 0.45 }, servoLoads: [], provenance: { env: { tempC: 25 } },
    ...extra,
  };
}

test('synthetic summaries: thermal and flown-loads problems produce the matching suggestions', () => {
  const lim = { winding: [120, 150], stator: [80, 100], esc: [90, 105], battCore: [55, 60], battSurf: [55, 60], bay: [60, 70] };
  const thermal = {
    winding: [{ rotor: 'tilt-R', maxC: 95, t: 30 }, { rotor: 'lift-R', maxC: 155, t: 35 }], stator: [{ rotor: 'tilt-R', maxC: 60, t: 30 }],
    esc: [{ rotor: 'tilt-R', maxC: 98, t: 32 }], battCore: { maxC: 52, t: 190 }, battSurf: { maxC: 45, t: 190 }, bay: { maxC: 30, t: 100 }, limits: lim, timeOverLimitS: { 'winding[1]': 4 },
  };
  const loads = {
    sections: [{ id: 'boom-R (front)', kind: 'boom', peakBendingNm: 60, t: 45, allowableNm: 50, mosFlown: -0.1667, fatigue: { DEL: 10, flightsToFailure: 400 } }, { id: 'wing root (right)', kind: 'wing', peakBendingNm: 30, t: 100, allowableNm: 80, mosFlown: 1.67 }],
    gear: { peakNormalN: 600, t: 199, landingFactor: 7.5, designLC3: 5, mos: -0.33 }, pass: false,
  };
  const s = suggestChanges(nominal, { summary: nominalSummary({ thermal, loads, provenance: { env: { tempC: 35 } } }), verify: false });
  const by = Object.fromEntries(s.map((x) => [x.id, x]));
  // thermal: lift-R winding over its limit (critical), ESC over warn (warn), battery within 10 K of warn (info)
  assert.equal(by['thermal-winding-lift-r'].severity, 'critical');
  assert.equal(by['thermal-winding-lift-r'].change.kind, 'swap');
  close(by['thermal-winding-lift-r'].evidence.conductanceFactor, (155 - 35) / (110 - 35), 1e-3, 'k');
  close(by['thermal-winding-lift-r'].change.to, nominal.params.rotors.lift.motor.Rm / ((155 - 35) / (110 - 35)), 1e-4, 'Rm');
  assert.equal(by['thermal-esc-tilt-r'].severity, 'warn');
  assert.equal(by['thermal-esc-tilt-r'].change.param, 'thermal.esc.area');   // generated ESCs sit in the slipstream
  assert.equal(by['thermal-battcore'].severity, 'info');
  assert.equal(by['thermal-battcore'].change.param, 'battery.P');
  assert.ok(!by['thermal-winding-tilt-r'] && !by['thermal-bay']);
  // a bay that overheats → inlet area; an ESC mounted in the bay (CAD, group avionics) → move to the slipstream
  const p2 = { ...base, parts: { items: [{ name: 'esc tilt-R (in bay)', role: 'esc', rotor: 'tilt-R', group: 'avionics', mass: 0.05, pos: [0.3, 0, 0.05] }] } };
  const s2 = suggestChanges(buildVehicle(p2), { summary: nominalSummary({ thermal: { ...thermal, bay: { maxC: 66, t: 120 } } }), verify: false });
  const b2 = Object.fromEntries(s2.map((x) => [x.id, x]));
  assert.equal(b2['thermal-bay'].change.param, 'thermal.bay.inletArea');
  assert.ok(b2['thermal-bay'].change.to > b2['thermal-bay'].change.from);
  assert.equal(b2['thermal-esc-tilt-r'].change.to, 'slipstream');
  // loads: negative margin → critical with the reinforcement factor and the phase at the peak; fatigue; gear
  const L = by['loads-boom-r-front'];
  assert.equal(L.severity, 'critical');
  assert.equal(L.evidence.phase, 'front');
  close(L.change.factor, 1.25 / (1 - 0.1667), 1e-3, 'reinforcement factor');
  assert.ok(/× 1\.50/.test(L.detail));
  assert.ok(!by['loads-wing-root-right']);
  assert.equal(by['loads-fatigue-boom-r-front'].severity, 'warn');
  assert.equal(by['loads-gear'].change.param, 'control.landFinalDescent');
});

test('synthetic summaries: flight, power and endurance rules map evidence to knobs', () => {
  const s = suggestChanges(nominal, {
    verify: true,
    summary: nominalSummary({
      front: { duration: 18, altLoss: 4.2, altGain: 0, maxStallLoadAtVs: 0.4, maxAlphaDeg: 14 },
      quadChutes: 1, quadChuteEvents: [{ t: 58, type: 'front-transition-abort', reason: 'timeout', quadChute: null }],
      cruiseSpeedMargin: 1.08, cruiseVminSteady: 13.0,
      battery: { finalSocDeliverable: 0.12, peakCurrentA: 200, peakCellCurrentA: 50, terminalWh: 300 }, totalWh: 300,
      energyByPhaseWh: { takeoff: 20, hover: 60, front: 10, cruise: 190, back: 10, land: 10 }, cruiseSteadyPowerW: 300,
      limitExposure: { battery: { continuousCellA: 45, overCurrentEpisodeMaxS: 3, timeAboveContinuousS: 6, brownouts: 0, timeBelowCutoffS: 0 }, servo: { n: 2, overloadMaxS: 0 } },
    }),
  });
  const by = Object.fromEntries(s.map((x) => [x.id, x]));
  assert.equal(by['transition-front-alt-loss'].change.param, 'transition.tiltRate');
  assert.ok(by['transition-front-alt-loss'].change.to < by['transition-front-alt-loss'].change.from);
  assert.equal(by['transition-front-stall'].change.param, 'transition.vTrans');
  assert.equal(by['flight-front-transition-abort-58'].change.param, 'transition.accelFront');
  const sm = by['transition-cruise-speed-margin'];
  assert.equal(sm.severity, 'warn');
  assert.ok(sm.change.to >= 1.25 * (13 / 1.08) - 1e-9);
  const oc = by['power-overcurrent'];
  assert.equal(oc.severity, 'warn');
  assert.equal(oc.change.to, Math.ceil((4 * 50) / 45));   // 5P
  const res = by['endurance-reserve'];
  assert.equal(res.severity, 'warn');
  close(res.evidence.shortWh, 0.08 * nominal.derived.batteryWh, 0.01, 'short of reserve');
  const shorter = by['endurance-shorter-cruise'];
  assert.ok(/min less cruise/.test(shorter.title));
  const par = by['endurance-parallel-strings'];
  assert.equal(par.change.param, 'battery.P');
  assert.ok(par.change.to > 4 && par.expected.verified && par.expected.mass > nominal.mass);
  // a crash is critical and names its mode
  const c = suggestChanges(nominal, { summary: nominalSummary({ crashed: true, finished: false, crashReason: 'ground impact at 6.2 m/s in mode back', events: [{ t: 160, type: 'crash' }] }), verify: false });
  assert.equal(c[0].id, 'flight-crash');
  assert.equal(c[0].severity, 'critical');
  assert.equal(c[0].area, 'transition');
  assert.ok(!c.some((x) => x.area === 'endurance'), 'no endurance item for a crashed run');
});

test('nominal presets: no critical suggestions; avionics items come from CAD sensor mounts when present', () => {
  const s = suggestChanges(nominal);
  assert.ok(!s.some((x) => x.severity === 'critical'), s.filter((x) => x.severity === 'critical').map((x) => x.id).join(', '));
  assert.ok(!s.some((x) => x.area === 'cg' && x.severity !== 'info'), 'SM inside the band');
  assert.ok(!suggestChanges(nominal, { summary: nominalSummary(), verify: false }).some((x) => x.severity === 'critical'));
  for (const x of s) {
    assert.ok(['info', 'warn', 'critical'].includes(x.severity));
    assert.ok(['cg', 'hover', 'transition', 'power', 'endurance', 'thermal', 'loads', 'avionics', 'structure'].includes(x.area));
    assert.ok(x.id && x.title && x.detail && x.evidence && x.change && ['move', 'param', 'mass', 'swap', 'note'].includes(x.change.kind));
  }
  // with the CAD autonomy kit the IMU / GNSS / mag mounts are the CAD parts; a CAD move applies to parts.items
  const m = buildVehicle({ ...base, parts: importParts(kit) });
  const k = suggestChanges(m, { verify: false });
  const imu = k.find((x) => x.id === 'avionics-imu-lever-arm');
  assert.equal(imu.evidence.source, 'CAD part');
  const rf = k.find((x) => x.id.startsWith('avionics-gnss-rf-'));
  assert.ok(rf && rf.change.kind === 'move' && /^parts\.items\[\d+\]\.pos$/.test(rf.change.param));
  const p2 = applyChange(m.params, rf.change);
  const i = +/\[(\d+)\]/.exec(rf.change.param)[1];
  close(p2.parts.items[i].pos[2], m.params.parts.items[i].pos[2] + rf.change.delta[2], 1e-12, 'CAD move applied');
  // a hover trim near saturation is flagged
  const t = suggestChanges(nominal, { trim: { V: 0, feasible: true, thrust: [40, 40, 20, 20], Tmax: [43, 43, 45, 45], duty: [0.95, 0.95, 0.6, 0.6] }, verify: false });
  assert.equal(t.find((x) => x.id === 'hover-trim-utilisation').severity, 'warn');
});
