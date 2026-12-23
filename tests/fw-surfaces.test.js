// Wing-borne control policy "surfaces first, differential thrust only where it is the better or only effector"
// (controller._allocateFw, control.fwDiffThrust; the cruise trim and authority analyses use the same policy).
import test from 'node:test';
import assert from 'node:assert/strict';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { schemaFor } from '../src/vehicle/schema.js';
import { Simulator } from '../src/sim/simulator.js';
import { rotorMirrorGroups, parseFwDiffThrust, FW_POLICY } from '../src/control/effectiveness.js';
import { parseFwDiffThrust as parseFromController } from '../src/control/controller.js';
import { makeTrimContext, fwTrim, fwMotorOutTrim } from '../src/analysis/trim.js';
import { authorityContext, analysePoint, cruiseMotorOut } from '../src/analysis/authority.js';
import { DEG, qFromEuler, qRotateInv, vCross, vSub, vDot, vScale, vNorm } from '../src/core/math.js';
import { createPhysics } from '../src/physics/model.js';
import { buildAircraftMesh } from '../src/ui/aircraftMesh.js';
import { threeToBody } from '../src/ui/coords.js';
import * as THREE from '../vendor/three.module.min.js';

const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };

/** Take off, transition (heading 0) and settle `settle` s in FW; returns the simulator. */
function toFw(id, { policy, faults, settle = 4 } = {}) {
  const model = buildVehicle(getPreset(id));
  if (policy) model.control.fwDiffThrust = policy;
  const sim = new Simulator(model, { env: CALM, sensors: 'ideal', seed: 1, missionType: 'transition-test', faults });
  sim.setMission('manual');
  sim.start();
  sim.command('takeoff', { alt: 30 });
  run(sim, 60, () => sim.ctrl.mode === 'hover');
  run(sim, 1);
  sim.ctrl.command('front', { heading: 0 });
  run(sim, 90, () => sim.ctrl.mode === 'fw');
  assert.equal(sim.ctrl.mode, 'fw', `${id}: FW reached`);
  run(sim, settle);
  return sim;
}
function run(sim, T, cond = null, each = null) {
  const t1 = sim.state.t + T;
  while (sim.state.t < t1 && !sim.crashed) {
    const ev0 = sim.lastEval;
    sim.stepOnce();
    if (each && sim.lastEval !== ev0) each(sim.lastEval);
    if (cond && cond()) return true;
  }
  return false;
}
/** Window statistics over T s of control ticks: thrust differential of a pair, servo means, policy engagement, power. */
function window(sim, T, pair) {
  const nS = sim.plantModel.servos.length;
  const o = { n: 0, dT: 0, dTabs: 0, Tm: 0, servo: new Array(nS).fill(0), servoMax: new Array(nS).fill(0), eng: [0, 0, 0], engMax: [0, 0, 0], diffCmdAbs: 0, P: 0, V: 0 };
  run(sim, T, null, (ev) => {
    o.n++;
    if (pair) { const d = ev.rotors[pair[0]].T - ev.rotors[pair[1]].T; o.dT += d; o.dTabs += Math.abs(d); o.Tm += 0.5 * (ev.rotors[pair[0]].T + ev.rotors[pair[1]].T); }
    const sv = sim.state.servo;
    for (let j = 0; j < nS; j++) { o.servo[j] += sv[j]; o.servoMax[j] = Math.max(o.servoMax[j], Math.abs(sv[j])); }
    const fp = sim.ctrl.status.fwPolicy;
    if (fp) for (let a = 0; a < 3; a++) { o.eng[a] += fp.engage[a]; o.engMax[a] = Math.max(o.engMax[a], fp.engage[a]); }
    if (fp && fp.diffN.length) o.diffCmdAbs += Math.abs(fp.diffN[0]);
    o.P += ev.Pbus; o.V += ev.airspeed;
  });
  const n = Math.max(1, o.n);
  return { dTmean: o.dT / n, dTabs: o.dTabs / n, Tmean: o.Tm / n, servoDeg: o.servo.map((x) => x / n / DEG), servoMaxDeg: o.servoMax.map((x) => x / DEG), eng: o.eng.map((x) => x / n), engMax: o.engMax, diffCmdAbs: o.diffCmdAbs / n, P: o.P / n, V: o.V / n };
}
const servoIdx = (model, re) => model.servos.findIndex((s) => re.test(s.name));

test('control.fwDiffThrust: parser, per-axis form, errors; schema entry shown for every preset (default auto)', () => {
  assert.deepEqual(parseFwDiffThrust(undefined), { mode: 'auto', axes: ['auto', 'auto', 'auto'] });
  assert.deepEqual(parseFwDiffThrust('off').axes, ['off', 'off', 'off']);
  assert.deepEqual(parseFwDiffThrust('yaw').axes, ['off', 'off', 'always']);
  assert.equal(parseFwDiffThrust('on').mode, 'on');
  assert.deepEqual(parseFwDiffThrust({ yaw: 'always', roll: 'off' }).axes, ['off', 'auto', 'always']);
  assert.throws(() => parseFwDiffThrust('sometimes'));
  assert.throws(() => parseFwDiffThrust({ yaw: 'maybe' }));
  assert.equal(parseFromController, parseFwDiffThrust, 'controller re-exports the shared parser');
  // the requirement floor is the authority screen's airplane-mode floor (3.14 / 3.14 / 0.87 rad/s²)
  assert.ok(Math.abs(FW_POLICY.floor[0] - 9 * 4 * 5 * DEG) < 1e-12 && Math.abs(FW_POLICY.floor[2] - 5 * 10 * DEG) < 1e-12);
  for (const p of PRESETS) {
    assert.equal(buildVehicle(p).control.fwDiffThrust, 'auto', p.id);
    const e = schemaFor(getPreset(p.id)).find((x) => x.key === 'control.fwDiffThrust');
    assert.ok(e && e.type === 'select' && e.options.includes('auto') && e.options.includes('off') && /surfaces/i.test(e.help), p.id);
  }
});

test('rotorMirrorGroups: mirror pairs from geometry (right rotor first), centre-line rotors single', () => {
  const g = (id) => rotorMirrorGroups(buildVehicle(getPreset(id)));
  assert.deepEqual(g('tilt-2p2').map((x) => x.idx), [[0, 1], [2, 3]]);
  assert.deepEqual(g('quadplane').map((x) => x.idx), [[0, 1], [2, 3], [4]]);
  assert.deepEqual(g('tilt-tri').map((x) => x.idx), [[0, 1], [2]]);
  for (const p of PRESETS) {
    const m = buildVehicle(p);
    for (const x of rotorMirrorGroups(m)) if (x.idx.length === 2) {
      const [a, b] = x.idx.map((i) => m.rotors[i]);
      assert.ok(a.hub[1] > 0 && Math.abs(a.hub[1] + b.hub[1]) < 1e-3 && a.fwMode === b.fwMode, `${p.id} ${x.idx}`);
    }
  }
});

test('cruise trim uses the policy: symmetric (locked) differential with surfaces on every axis; rudderless yaw frees it; deflections reported', () => {
  const tr = (id, o) => fwTrim(makeTrimContext(buildVehicle(getPreset(id))), 17, o);
  const a = tr('tilt-2p2');
  assert.ok(a.feasible);
  assert.equal(a.fwPolicy.diff, 'locked');
  assert.equal(a.fwPolicy.stage2, 'none');
  assert.ok(a.fwPolicy.authRatio.every((x) => x >= FW_POLICY.authHi), `surface authority ratios ${a.fwPolicy.authRatio}`);
  assert.ok(Math.abs(a.fwPolicy.pairs[0].diffN) < 1e-9, 'pair thrust identical');
  assert.ok(Number.isFinite(a.surfaceDeg.elevator) && Math.abs(a.surfaceDeg.elevator) < 5 && Math.abs(a.surfaceDeg.rudder) < 0.5);
  // the former formulation gives the same symmetric trim in calm straight flight
  const legacy = tr('tilt-2p2', { fwDiffThrust: 'on' });
  assert.equal(legacy.fwPolicy.diff, 'none');
  assert.ok(Math.abs(legacy.Pbus - a.Pbus) < 0.5, `${legacy.Pbus} vs ${a.Pbus}`);
  for (const id of ['tailsitter-quad', 'tiltwing-tandem']) {
    const t = tr(id);
    assert.ok(t.feasible, id);
    assert.equal(t.fwPolicy.diff, 'free', id);
    assert.equal(t.fwPolicy.stage2, 'structural', id);
    assert.ok(t.fwPolicy.authRatio[2] < FW_POLICY.authLo && t.fwPolicy.authRatio[0] > FW_POLICY.authHi, `${id}: ${t.fwPolicy.authRatio}`);
    assert.equal(t.fwPolicy.served[2], false, id);
  }
});

test('motor-out in cruise: trim with bank/sideslip on the surfaces (tilt-2p2 continues), Osprey has no cruise trim, quadplane n/a', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const mo = fwMotorOutTrim(makeTrimContext(m), 17, 0);
  assert.ok(mo.feasible, mo.statusReason);
  assert.deepEqual(mo.fwPolicy.rotorsOut, [0]);
  assert.ok(mo.thrust[0] === 0 || Math.abs(mo.thrust[0]) < 0.6, 'failed rotor stopped');
  assert.ok(Math.abs(mo.phi) > 1 * DEG || Math.abs(mo.psiB) > 1 * DEG, 'asymmetric trim uses bank / sideslip');
  const actx = authorityContext(m, { tempC: 15, soc: 0.6 });
  const r = cruiseMotorOut(actx, 17);
  assert.ok(r.applicable && (r.verdict === 'continue' || r.verdict === 'marginal'), r.verdict);
  assert.ok(r.yawSurfaceUse < 0.8);
  const os = cruiseMotorOut(authorityContext(buildVehicle(getPreset('osprey')), { tempC: 15, soc: 0.6 }), 17, { margins: false });
  assert.equal(os.verdict, 'convert');
  assert.equal(cruiseMotorOut(authorityContext(buildVehicle(getPreset('quadplane')), { tempC: 15, soc: 0.6 }), 17).applicable, false);
});

test('authority under the policy: surfaces-only margins; structural stage-2 axis is yaw for the tailsitter only', () => {
  const pol = (id) => {
    const m = buildVehicle(getPreset(id));
    const actx = authorityContext(m, { tempC: 15, soc: 0.6 });
    const tr = fwTrim(actx.ctx, 17);
    return analysePoint(actx, tr, { label: 'cruise', kind: 'cruise', mode: 'fw', V: 17, chi: 1, accel: 0 }, { linear: false, rate: false }).policy;
  };
  const a = pol('tilt-2p2');
  assert.deepEqual(a.stage2Axes, []);
  assert.deepEqual(a.served, [true, true, true]);
  assert.ok(a.surfaces.floorFraction.every((x) => x >= FW_POLICY.authHi), `${a.surfaces.floorFraction}`);
  const t = pol('tailsitter-quad');
  assert.deepEqual(t.stage2Axes, ['yaw']);
  assert.ok(t.surfaces.floorFraction[0] > 1.5, `elevon roll with yaw left to differential thrust: ${t.surfaces.floorFraction}`);
  assert.ok(t.policyFraction[2] >= 1, `tailsitter yaw on differential thrust: ${t.policyFraction}`);
});

test('flight, tilt-2p2: calm cruise and a 30° turn on ailerons/rudder — no differential thrust; trim agrees with the flown cruise', () => {
  // 16 s after FW entry the TECS energy exchange (deceleration / sink after the transition) has decayed to
  // |dV/dt| < 0.02 m/s², |hdot| < 0.07 m/s; earlier windows bias the flown power low by up to 7 %.
  const sim = toFw('tilt-2p2', { settle: 16 });
  const m = sim.plantModel;
  const cr = window(sim, 8, [0, 1]);
  assert.ok(cr.diffCmdAbs < 0.03, `commanded differential ${cr.diffCmdAbs} N`);
  assert.ok(cr.dTabs < 0.02 * cr.Tmean, `pair |ΔT| ${cr.dTabs} N of ${cr.Tmean} N`);
  assert.ok(cr.engMax.every((x) => x < 1e-6), `stage 2 never engaged: ${cr.engMax}`);
  // trim / flight consistency at the flown airspeed and state of charge
  const tr = fwTrim(makeTrimContext(buildVehicle(getPreset('tilt-2p2')), { soc: sim.lastEval.soc, heightAGL: -sim.state.pos[2] }), cr.V);
  for (const name of ['elevator', 'rudder', 'aileron-L', 'aileron-R']) {
    const j = servoIdx(m, new RegExp(`^${name}$`));
    assert.ok(Math.abs(cr.servoDeg[j] - tr.surfaceDeg[name]) < 0.5, `${name}: flown ${cr.servoDeg[j].toFixed(2)}° vs trim ${tr.surfaceDeg[name].toFixed(2)}°`);
  }
  assert.ok(Math.abs(cr.P / tr.Pbus - 1) < 0.06, `power flown ${cr.P.toFixed(1)} W vs trim ${tr.Pbus.toFixed(1)} W`);
  // coordinated turn: rudder and ailerons, the rotor pair stays symmetric
  sim.setManual({ roll: 1, pitch: 0, yaw: 0, throttle: 0 });
  run(sim, 5);
  const tu = window(sim, 6, [0, 1]);
  const rud = servoIdx(m, /^rudder$/);
  assert.ok(tu.servoMaxDeg[rud] > 1, `rudder used in the turn: ${tu.servoMaxDeg[rud]}°`);
  assert.ok(tu.dTabs < 0.03 * tu.Tmean, `turn pair |ΔT| ${tu.dTabs} N of ${tu.Tmean} N`);
  assert.ok(tu.diffCmdAbs < 0.05, `turn commanded differential ${tu.diffCmdAbs} N`);
});

test('flight: rudderless tailsitter yaws on differential thrust (structural stage 2); fwDiffThrust off / on switch', () => {
  const ts = toFw('tailsitter-quad', { settle: 4 });
  const w = window(ts, 3);
  assert.ok(w.eng[2] > 0.99 && w.eng[0] < 1e-6 && w.eng[1] < 1e-6, `engagement ${w.eng}`);
  assert.ok(ts.ctrl.status.fwPolicy.ratio[2] < FW_POLICY.authLo, 'elevons have no usable yaw authority');
  // 'off': surfaces only — stage 2 never engaged, commanded differential released to ≈ 0
  const off = toFw('tailsitter-quad', { policy: 'off', settle: 4 });
  const wo = window(off, 3);
  assert.ok(wo.engMax.every((x) => x === 0), `off: ${wo.engMax}`);
  assert.ok(wo.diffCmdAbs < 0.05, `off: commanded differential ${wo.diffCmdAbs} N`);
  // 'on': the former single allocation — no policy status; in a turn the tilt-2p2 pair shares the yaw moment
  const on = toFw('tilt-2p2', { policy: 'on', settle: 4 });
  assert.equal(on.ctrl.status.fwPolicy, null);
  on.setManual({ roll: 1, pitch: 0, yaw: 0, throttle: 0 });
  run(on, 5);
  const wt = window(on, 4, [0, 1]);
  assert.ok(wt.dTabs > 0.08 * wt.Tmean, `legacy turn pair |ΔT| ${wt.dTabs} N of ${wt.Tmean} N`);
});

test('flight: Osprey motor failure in cruise engages stage 2 (rudder saturated → differential / single-rotor yaw backup)', () => {
  const sim = toFw('osprey', { faults: [{ rotor: 0, kind: 'fail', at: { phase: 'cruise', after: 1 } }], settle: 2 });
  const w = window(sim, 3);
  assert.ok(w.engMax[2] > 0.9, `yaw stage-2 engagement after the failure: ${w.engMax}`);
});

test('stage 2 only helps: on identical inputs the policy never leaves a larger weighted residual than surfaces alone (tilt-tri roll-stick reversals, ≈ 30° sideslip)', () => {
  // the same manoeuvre as the quad-chute closed-loop test: full roll-stick reversals saturate ailerons and ruddervators.
  // Every control tick the allocation is also solved surfaces-only ('off') from the same filtered state; the 'auto'
  // result must not be worse in the allocator's own weighted residual (bar the partial-engagement trade-off), and stage 2
  // must have been needed. Regression: a sequential stage 2 traded 4–10 N·m of pitch for yaw here and the aircraft departed.
  const model = buildVehicle(getPreset('tilt-tri'));
  const sim = new Simulator(model, { env: CALM, missionType: 'transition-test', sensors: 'realistic', missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 200 }, seed: 1 });
  sim.start();
  while (sim.ctrl.mode !== 'fw' && sim.state.t < 120 && !sim.crashed) sim.step(0.1);
  sim.step(5);
  const c = sim.ctrl, orig = c._allocateFw.bind(c);
  const snap = () => ({ a: c.fwEres.slice(), b: c.fwDiffD && new Map(c.fwDiffD), d: c.fwEprev.slice(), e: c._fwAuthC, p: c.fwPol, st: c.fwPolStatus });
  const rest = (x) => { c.fwEres = x.a; c.fwDiffD = x.b; c.fwEprev = x.d; c._fwAuthC = x.e; c.fwPol = x.p; c.fwPolStatus = x.st; };
  const wres = (Bn, u, vn, Wv) => { let q = 0; for (let r = 0; r < 6; r++) { let x = -vn[r]; for (let k = 0; k < u.length; k++) x += Bn[r][k] * u[k]; q += (Wv[r] * x) ** 2; } return Math.sqrt(q); };
  let n = 0, n2 = 0, worse = 0, maxRatio = 0, sumA = 0, sumO = 0;
  c._allocateFw = (...args) => {
    const [, , , Bn, vn, Wv] = args;
    const S = snap(); c.fwPol = parseFwDiffThrust('off'); const ro = orig(...args); rest(S);
    const ra = orig(...args);
    const a = wres(Bn, ra.u, vn, Wv), o = wres(Bn, ro.u, vn, Wv);
    n++; sumA += a; sumO += o; if (c.fwPolStatus.stage2) n2++;
    if (o > 1e-4) { if (a > o * 1.001) worse++; maxRatio = Math.max(maxRatio, a / o); }
    return ra;
  };
  for (const r of [-1, 1, -1]) { sim.setManual({ roll: r, pitch: 0, yaw: 0, throttle: 0 }); sim.step(4); }
  assert.equal(c.mode, 'fw');
  assert.ok(n2 > 0.2 * n, `stage 2 engaged on ${n2} of ${n} ticks`);
  assert.ok(worse <= 0.005 * n && maxRatio < 1.01, `worse than surfaces alone on ${worse} of ${n} ticks, max ratio ${maxRatio}`);
  assert.ok(sumA <= sumO, `mean weighted residual ${sumA / n} (policy) vs ${sumO / n} (surfaces only)`);
});

test('3-D view: every control surface of every preset moves in the sense the physics uses (servo index, gain and sign)', () => {
  // For each surface servo: the rendered flap parts are deflected by ±0.1 rad (true geometry from the three.js world
  // matrices) and the lift change is approximated as −(TE displacement ⊥ airflow) × flap span at the flap centroid. Its
  // moment must have the sign of the physics' odd moment M(+δ) − M(−δ) on every axis carrying ≥ 25 % of it.
  const D = 0.1, V = 18;
  for (const p of PRESETS) {
    const m = buildVehicle(p);
    const tr = fwTrim(makeTrimContext(m), V);
    const st = { q: qFromEuler(0, tr.theta, 0), vel: [V, 0, 0], omega: [0, 0, 0], pos: [0, 0, -50] };
    const phys = createPhysics(m), env = { rho: 1.225, windNED: [0, 0, 0] }, all = m.surfaces.map((_, k) => k);
    const ac = buildAircraftMesh(m, { labels: false });
    const vB = qRotateInv(st.q, st.vel), vh = vScale(vB, 1 / vNorm(vB));
    const centroid = (mesh) => {
      ac.group.updateMatrixWorld(true);
      const pos = mesh.geometry.attributes.position, v = new THREE.Vector3(), c = [0, 0, 0];
      for (let i = 0; i < pos.count; i++) { v.fromBufferAttribute(pos, i).applyMatrix4(mesh.matrixWorld); const b = threeToBody([v.x, v.y, v.z]); c[0] += b[0]; c[1] += b[1]; c[2] += b[2]; }
      return c.map((x) => x / pos.count);
    };
    const rotorW = new Float64Array(m.rotors.length);
    for (let s = 0; s < m.servos.length; s++) {
      if (m.servos[s].kind === 'tilt') continue;
      const sp = Float64Array.from(tr.servo), sm = Float64Array.from(tr.servo); sp[s] += D; sm[s] -= D;
      const Mp = phys.surfacesWrench(st, env, sp, undefined, all).M, Mm = phys.surfacesWrench(st, env, sm, undefined, all).M;
      const dM = [0, 1, 2].map((a) => Mp[a] - Mm[a]);
      const Mmesh = [0, 0, 0];
      let nFlap = 0;
      for (const j of ac.joints.values()) {
        if (j.servo !== s || j.part.type !== 'flap') continue;
        const mesh = j.offset.children.find((c) => c.isMesh);
        if (!mesh) continue;
        nFlap++;
        ac.update({ t: 0, pos: [0, 0, 0], q: [1, 0, 0, 0], servo: sm, rotorW }); const c0 = centroid(mesh);
        ac.update({ t: 0, pos: [0, 0, 0], q: [1, 0, 0, 0], servo: sp, rotorW }); const c1 = centroid(mesh);
        const dc = vSub(c1, c0), dPerp = vSub(dc, vScale(vh, vDot(dc, vh)));
        const mm = vCross(vScale(vAdd3(c0, c1), 0.5), vScale(dPerp, -vNorm(vSub(j.part.hingeTip, j.part.hingeRoot))));
        for (let a = 0; a < 3; a++) Mmesh[a] += mm[a];
      }
      const name = `${p.id} ${m.servos[s].name}`;
      assert.ok(nFlap >= 1, `${name}: rendered by at least one flap part`);
      const mx = Math.max(...dM.map(Math.abs));
      for (let a = 0; a < 3; a++) if (Math.abs(dM[a]) >= 0.25 * mx) assert.equal(Math.sign(Mmesh[a]), Math.sign(dM[a]), `${name} axis ${a}: mesh ${Mmesh[a]} vs physics ${dM[a]}`);
    }
    // display-only exaggeration scales flap joints, never tilt joints
    const sv = Float64Array.from(tr.servo); for (let s = 0; s < sv.length; s++) if (m.servos[s].kind !== 'tilt') sv[s] = 0.05;
    ac.update({ t: 0, pos: [0, 0, 0], q: [1, 0, 0, 0], servo: sv, rotorW }, { surfaceGain: 3 });
    for (const j of ac.joints.values()) if (j.servo >= 0) assert.ok(Math.abs(j.angle - (j.part.type === 'flap' ? 3 : 1) * j.gain * sv[j.servo]) < 1e-12, `${p.id} ${j.id}`);
    ac.dispose();
  }
});
const vAdd3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
