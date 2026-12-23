// Physics audit F16 ("static trim is not stabilisability"): control-authority and open-loop stability screening
// (src/analysis/authority.js, scripts/authority.js). Linear-algebra kernels against closed forms, the attainable-moment
// solver against a hand-solved quad case and its own constraints (held rows, actuator boxes, rotor sustainability, pack
// limit), the requirement definitions, the linearisation against the nonlinear plant in the time domain, and a smoke run
// of the study + report.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { trimHover, fwTrim } from '../src/analysis/trim.js';
import { rotorAxisAndHub } from '../src/physics/rotor.js';
import { DEFAULT_CONTROL, DEFAULT_TRANSITION } from '../src/control/vtol.js';
import { DEG, qFromEuler } from '../src/core/math.js';
import {
  AUTHORITY_REQUIREMENTS, authorityContext, authorityMarkdown, busPowerLimit, designAuthority, eigenvalues, eigenvector,
  evalU, floorAlpha, gustMoments, heldForceRows, linearMargins, linearize, makePoint, massVariantParams, matInverse,
  maxWrench, openLoopModes, pitchSpeedBreakdown, singularValues, timeDomainCheck, transitionPoints, TD_CASES,
} from '../src/analysis/authority.js';

const MAIN = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
const NOMINAL = { tempC: 15, soc: 0.6 }, COLD = { tempC: -10, soc: 0.2 };
const models = {};
const model = (id) => models[id] || (models[id] = buildVehicle(getPreset(id)));

function hoverPoint(id, env = NOMINAL) {
  const actx = authorityContext(model(id), env);
  const h = trimHover(actx.ctx, { tiltRange: actx.tiltBand });
  assert.ok(h.converged, `${id} hover trim converged`);
  return makePoint(actx, h, { label: 'hover', kind: 'hover', mode: 'all', V: 0, chi: 0, accel: 0 });
}
function cruisePoint(id) {
  const m = model(id);
  const actx = authorityContext(m, NOMINAL);
  const V = m.control.cruiseSpeed;
  const tr = fwTrim(actx.ctx, V);
  assert.ok(tr.converged, `${id} cruise trim converged`);
  return makePoint(actx, tr, { label: 'cruise', kind: 'cruise', mode: 'fw', V, chi: 1, accel: 0 });
}

const matVec = (A, x) => A.map((row) => row.reduce((s, a, j) => s + a * x[j], 0));

// ------------------------------------------------------------------------------------------------ linear algebra
test('eigenvalues: companion matrix of (s²+3s+2)(s²+1.8s+9) gives −1, −2, −0.9 ± 2.862j; eigenvectors satisfy A v = λ v', () => {
  // s⁴ + 4.8 s³ + 16.4 s² + 30.6 s + 18
  const A = [[-4.8, -16.4, -30.6, -18], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]];
  const e = eigenvalues(A);
  assert.equal(e.length, 4);
  const want = [{ re: -2, im: 0 }, { re: -1, im: 0 }, { re: -0.9, im: Math.sqrt(9 - 0.81) }, { re: -0.9, im: -Math.sqrt(9 - 0.81) }];
  for (const w of want) assert.ok(e.some((x) => Math.hypot(x.re - w.re, x.im - w.im) < 1e-9), `missing ${w.re} ${w.im}: ${JSON.stringify(e)}`);
  for (const lam of e) {
    const v = eigenvector(A, lam);
    const Avr = matVec(A, v.re), Avi = matVec(A, v.im);
    let res = 0, nrm = 0;
    for (let k = 0; k < 4; k++) {
      res += (Avr[k] - (lam.re * v.re[k] - lam.im * v.im[k])) ** 2 + (Avi[k] - (lam.re * v.im[k] + lam.im * v.re[k])) ** 2;
      nrm += v.re[k] ** 2 + v.im[k] ** 2;
    }
    assert.ok(Math.abs(nrm - 1) < 1e-9, 'unit norm');
    assert.ok(Math.sqrt(res) < 1e-7, `‖Av − λv‖ = ${Math.sqrt(res)} for λ = ${lam.re} ${lam.im}`);
  }
});

test('eigenvalues: badly scaled 8×8 matrix keeps trace and determinant (balancing + Hessenberg + QR)', () => {
  // similarity D⁻¹ M D of a known block-triangular matrix with a 1e4 scale spread: eigenvalues unchanged
  const n = 8, D = [1, 1e2, 1e-2, 1e4, 1, 1e-3, 10, 1];
  const M = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (j >= i ? Math.sin(1 + i * 3 + j * 7) : 0)));
  M[3][2] = 2.5; M[2][3] = -1.5;   // one complex pair
  const A = M.map((row, i) => row.map((x, j) => (x * D[j]) / D[i]));
  const e = eigenvalues(A);
  const tr = A.reduce((s, row, i) => s + row[i], 0);
  assert.ok(Math.abs(e.reduce((s, x) => s + x.re, 0) - tr) < 1e-8 * Math.max(1, Math.abs(tr)));
  assert.ok(Math.abs(e.reduce((s, x) => s + x.im, 0)) < 1e-9, 'conjugate pairs');
  // diagonal entries outside the 2×2 block are eigenvalues
  for (const i of [0, 1, 4, 5, 6, 7]) assert.ok(e.some((x) => Math.abs(x.re - M[i][i]) < 1e-8 && Math.abs(x.im) < 1e-8), `λ = ${M[i][i]}`);
});

test('matInverse and singularValues against closed forms', () => {
  const A = [[4, 1, 0, 0.5], [1, 3, -1, 0], [0, -1, 2, 0.3], [0.5, 0, 0.3, 5]];
  const Ai = matInverse(A);
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) {
    const s = A[i].reduce((acc, x, k) => acc + x * Ai[k][j], 0);
    assert.ok(Math.abs(s - (i === j ? 1 : 0)) < 1e-12);
  }
  assert.equal(matInverse([[1, 2], [2, 4]]), null);
  const sv = singularValues([[1, 1, 0], [0, 1, 1]]);   // M Mᵀ = [[2, 1], [1, 2]] → 3, 1
  assert.ok(Math.abs(sv[0] - Math.sqrt(3)) < 1e-12 && Math.abs(sv[1] - 1) < 1e-12);
  const c = Math.cos(0.4), s = Math.sin(0.4);
  const sv2 = singularValues([[4 * c, -s], [4 * s, c]]);   // R(0.4)·diag(4, 1)
  assert.ok(Math.abs(sv2[0] - 4) < 1e-12 && Math.abs(sv2[1] - 1) < 1e-12);
});

// ------------------------------------------------------------------------------------------------ requirement definitions
test('requirement floors are the shared controller gains × 5° (5.24 / 5.24 / 1.31 rad/s² multicopter, 3.14 / 3.14 / 0.87 airplane)', () => {
  const R = AUTHORITY_REQUIREMENTS;
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(R.floorMc[k] - DEFAULT_CONTROL.mcRateBW[k] * DEFAULT_CONTROL.mcAttBW[k] * 5 * DEG) < 1e-12);
  assert.ok(Math.abs(R.floorFw[0] - DEFAULT_CONTROL.fwRateBW[0] * DEFAULT_CONTROL.fwAttBW[0] * 5 * DEG) < 1e-12);
  assert.ok(Math.abs(R.floorFw[2] - DEFAULT_CONTROL.fwRateBW[2] * 10 * DEG) < 1e-12);
  assert.deepEqual(R.floorMc.map((x) => Math.round(x * 100) / 100), [5.24, 5.24, 1.31]);
  assert.deepEqual(R.floorFw.map((x) => Math.round(x * 100) / 100), [3.14, 3.14, 0.87]);
  assert.equal(R.gustHoverH, 10);   // SKY3-009
  assert.equal(R.collectiveHoverG, 0.8);   // SKY3-009a, T/W ≥ 1.8
});

test('floorAlpha: a nose-up tailsitter puts the yaw floor on body x (sin² blend); airplane mode uses the fixed-wing floors', () => {
  const R = AUTHORITY_REQUIREMENTS;
  const P = (q, mode = 'all', vtolType = 'tailsitter') => ({ q, spec: { mode }, actx: { model: { vtolType } } });
  const up = floorAlpha(P(qFromEuler(0, 90 * DEG, 0)));
  assert.ok(Math.abs(up[0] - R.floorMc[2]) < 1e-9 && Math.abs(up[2] - R.floorMc[0]) < 1e-9 && up[1] === R.floorMc[1]);
  const lvl = floorAlpha(P(qFromEuler(0, 0, 0)));
  assert.deepEqual(lvl, R.floorMc.slice());
  const half = floorAlpha(P(qFromEuler(0, 45 * DEG, 0)));
  assert.ok(Math.abs(half[0] - 0.5 * (R.floorMc[0] + R.floorMc[2])) < 1e-9);
  assert.deepEqual(floorAlpha(P(qFromEuler(0, 0, 0), 'fw')), R.floorFw.slice());
  assert.deepEqual(floorAlpha(P(qFromEuler(0, 30 * DEG, 0), 'all', 'standard')), R.floorMc.slice());
});

test('heldForceRows follow the allocator force weights per phase', () => {
  const P = (kind, mode, vtolType) => ({ spec: { kind, mode }, actx: { model: { vtolType } } });
  const ax = (rows) => rows.map((r) => r.indexOf(1));
  assert.deepEqual(ax(heldForceRows(P('hover', 'all', 'standard'))), [2]);
  assert.deepEqual(ax(heldForceRows(P('corridor', 'all', 'tiltrotor'))), [0, 2]);
  assert.deepEqual(ax(heldForceRows(P('cruise', 'fw', 'tiltrotor'))), [0]);
  assert.deepEqual(ax(heldForceRows(P('hover', 'all', 'tailsitter'))), [0]);
  assert.deepEqual(ax(heldForceRows(P('corridor', 'all', 'tailsitter'))), [0]);
});

test('busPowerLimit: bus floor max(E/2, V_min, E − R·I_max) as in propulsion.solveBus', () => {
  const ev = (E, R, Vmin, IdisMax) => ({ battOCV: E, battR: R, elec: { limits: { Vmin, IdisMax } } });
  assert.ok(Math.abs(busPowerLimit(ev(25, 0.1, 15, 200)) - (15 * 10) / 0.1) < 1e-9);   // V_min binds
  assert.ok(Math.abs(busPowerLimit(ev(25, 0.1, 10, 40)) - (21 * 4) / 0.1) < 1e-9);     // current limit binds (E − R I = 21)
  assert.ok(Math.abs(busPowerLimit(ev(25, 0.1, 5, 1e4)) - (12.5 * 12.5) / 0.1) < 1e-9); // maximum-power point
  assert.equal(busPowerLimit(ev(25, 0, 15, 100)), 2500);   // stiff source
  assert.equal(busPowerLimit({ battOCV: 25, battR: 0.1 }), Infinity);
});

// ------------------------------------------------------------------------------------------------ schedule coverage
for (const id of MAIN) {
  test(`${id}: transition points cover 0 → conversion speed every ≤ 2 m/s, then airplane mode below cruise`, () => {
    const m = model(id);
    const tr = { ...DEFAULT_TRANSITION, ...(m.transition || {}) };
    const Vc = m.control.cruiseSpeed;
    for (const dv of [1, 2]) {
      const pts = transitionPoints(m, { dv });
      const front = pts.filter((p) => p.label.startsWith('front'));
      assert.equal(front[0].V, 0);
      assert.equal(front[front.length - 1].V, tr.vTrans);
      for (let k = 1; k < front.length; k++) assert.ok(front[k].V - front[k - 1].V <= dv + 1e-9 && front[k].V > front[k - 1].V);
      const fw = pts.filter((p) => p.kind === 'fw');
      for (const p of fw) assert.ok(p.V > tr.vTrans && p.V < Vc && p.mode === 'fw');
      if (fw.length) assert.ok(Vc - fw[fw.length - 1].V <= dv + 1e-9);
      const tilts = m.vtolType === 'tiltrotor' || m.vtolType === 'tiltwing';
      assert.equal(pts.some((p) => p.label.startsWith('P2 end') && p.chi === 1), tilts);
      if (tilts) for (let k = 1; k < front.length; k++) assert.ok(front[k].chi >= front[k - 1].chi - 1e-12, 'tilt schedule monotone');
    }
  });
}

// ------------------------------------------------------------------------------------------------ attainable-moment solver
test('quadplane hover roll margin matches the hand-solved lever-arm case (far pair at idle, near pair carries lift + 0.05 W)', () => {
  const P = hoverPoint('quadplane');
  const m = P.actx.model;
  const servo = P.u0.subarray(P.nR);
  const geo = m.rotors.map((r) => rotorAxisAndHub(r, servo));
  // per unit thrust: roll lever (hub × axis)_x, pitch lever (hub × axis)_y, lift −axis_z
  const lx = geo.map(({ axis, hub }) => hub[1] * axis[2] - hub[2] * axis[1]);
  const ly = geo.map(({ axis, hub }) => hub[2] * axis[0] - hub[0] * axis[2]);
  const lift = geo.map(({ axis }) => -axis[2]);
  const lifters = m.rotors.map((r, i) => i).filter((i) => P.allowed[i]);
  assert.equal(lifters.length, 4);
  for (const s of [1, -1]) {
    const res = maxWrench(P, { type: 'moment', axis: 0 }, s);
    assert.ok(res.converged, `roll ${s}: converged`);
    // hand solution: the pair whose thrust opposes the requested roll at idle; the other pair (front / rear split from
    // the pitch balance) carries the trim lift + the full 0.05 W force band; yaw is left to the solver (spin pairs cancel)
    const far = lifters.filter((i) => s * lx[i] < 0), near = lifters.filter((i) => s * lx[i] > 0);
    const Tidle = 0.01 * P.actx.Tnom[far[0]];
    const T = Array.from(P.u0.subarray(0, P.nR));
    const L0 = lifters.reduce((acc, i) => acc + lift[i] * P.u0[i], 0) + AUTHORITY_REQUIREMENTS.forceBandW * P.W;
    const My0 = lifters.reduce((acc, i) => acc + ly[i] * P.u0[i], 0);
    for (const i of far) T[i] = Tidle;
    const [a, b] = near;
    // lift[a] Ta + lift[b] Tb = L0 − Σ_far lift T_idle ; ly[a] Ta + ly[b] Tb = My0 − Σ_far ly T_idle
    const r1 = L0 - far.reduce((acc, i) => acc + lift[i] * Tidle, 0), r2 = My0 - far.reduce((acc, i) => acc + ly[i] * Tidle, 0);
    const det = lift[a] * ly[b] - lift[b] * ly[a];
    T[a] = (r1 * ly[b] - r2 * lift[b]) / det; T[b] = (lift[a] * r2 - ly[a] * r1) / det;
    for (const i of near) assert.ok(T[i] < P.base.Tmax[i], 'near pair below full throttle (the analytic case applies)');
    const hand = s * lifters.reduce((acc, i) => acc + lx[i] * (T[i] - P.u0[i]), 0);
    assert.ok(Math.abs(res.value - hand) / hand < 0.03, `roll ${s}: solver ${res.value.toFixed(2)} N·m vs hand ${hand.toFixed(2)} N·m`);
    for (const i of far) assert.ok(res.limiting.some((x) => x === `${m.rotors[i].name}@idle`), `${m.rotors[i].name} at idle: ${res.limiting}`);
    // the same solution, re-evaluated: held rows (pitch, yaw at trim; F_z within the band), actuator boxes, governors, pack
    const e = evalU(P, Float64Array.from(res.u));
    const WL = P.W * P.Lref;
    assert.ok(Math.abs(e.r[4] - P.base.r[4]) / WL < 3e-3 && Math.abs(e.r[5] - P.base.r[5]) / WL < 3e-3, 'pitch / yaw held');
    assert.ok(Math.abs(e.r[2] - P.base.r[2]) / P.W <= AUTHORITY_REQUIREMENTS.forceBandW + 3e-3, 'F_z within the band');
    assert.ok(Math.abs(s * (e.r[3] - P.base.r[3]) - res.value) < 1e-6 * WL, 'reported value = re-evaluated roll increment');
    for (const c of P.free) {
      if (c < P.nR) assert.ok(res.u[c] >= 0.01 * P.actx.Tnom[c] - 1e-9 && res.u[c] <= e.Tmax[c] + 1e-9, `thrust ${c} in [idle, T_max]`);
      else assert.ok(res.u[c] >= P.servoLo[c - P.nR] - 1e-12 && res.u[c] <= P.servoHi[c - P.nR] + 1e-12, `servo ${c} in range`);
    }
    assert.ok(e.sustain >= -0.01 && e.rn[6] <= 1.005, 'rotor speeds held by the ESCs, within the pack limit');
    // linear cross-check (controller effectiveness matrix, same box)
    const lm = linearMargins(P);
    const lin = s > 0 ? lm.moments[0].pos : lm.moments[0].neg;
    assert.ok(Math.abs(res.value - lin) / lin < 0.1, `linear ${lin.toFixed(2)} vs nonlinear ${res.value.toFixed(2)}`);
  }
});

test('pack limit: cold low-SOC tilt-2p2 hover collective is bus-limited (requested power ≤ P_lim, rotors sustainable), below nominal', () => {
  const Pn = hoverPoint('tilt-2p2', NOMINAL), Pc = hoverPoint('tilt-2p2', COLD);
  const cn = maxWrench(Pn, { type: 'collective' }, 1), cc = maxWrench(Pc, { type: 'collective' }, 1);
  assert.ok(cn.converged && cc.converged);
  assert.ok(Number.isFinite(Pc.Plim) && Pc.Plim < Pn.Plim, `cold pack delivers less: ${Pc.Plim.toFixed(0)} < ${Pn.Plim.toFixed(0)} W`);
  assert.ok(cc.limiting.includes('bus@limit'), `cold collective limited by the pack: ${cc.limiting}`);
  assert.ok(cc.value / Pc.W < 0.5 * (cn.value / Pn.W), `cold ${(cc.value / Pc.W).toFixed(3)} g vs nominal ${(cn.value / Pn.W).toFixed(3)} g`);
  assert.ok(cn.value / Pn.W > 0.6, 'nominal collective is not pack-limited to near zero');
  for (const [P, c] of [[Pn, cn], [Pc, cc]]) {
    const e = evalU(P, Float64Array.from(c.u));
    assert.ok(e.rn[6] <= 1.005, `requested power / P_lim = ${e.rn[6]}`);
    assert.ok(e.sustain >= -0.01, `governors hold the rotor speeds (${e.sustain})`);
    for (const k of [3, 4, 5]) assert.ok(Math.abs(e.r[k] - P.base.r[k]) / (P.W * P.Lref) < 3e-3, 'moments held');
    assert.ok(Math.abs(-(e.r[2] - P.base.r[2]) - c.value) < 1e-6 * P.W, 'value = re-evaluated upward force increment');
  }
});

test('margin solver: independent starts agree (tilt-2p2 hover collective within 1 %)', () => {
  const P = hoverPoint('tilt-2p2');
  const lm = linearMargins(P);
  const runs = [null, 0.5, 1].map((f) => {
    if (f == null) return maxWrench(P, { type: 'collective' }, 1);
    const u = Float64Array.from(P.u0);
    P.free.forEach((c, n) => { u[c] = P.u0[c] + f * lm.duCollective[n]; });
    return maxWrench(P, { type: 'collective' }, 1, { start: u });
  });
  for (const r of runs) assert.ok(r.converged);
  const v = runs.map((r) => r.value);
  assert.ok((Math.max(...v) - Math.min(...v)) / Math.max(...v) < 0.01, `starts disagree: ${v.map((x) => x.toFixed(2))}`);
  assert.equal(P.Vbus, hoverPoint('tilt-2p2').Vbus, 'solver restores the point (bus voltage) after the solve');
});

test('gust requirement: zero wind gives zero moment change; a laterally symmetric quad sees mirrored side gusts', () => {
  const P = hoverPoint('quadplane');
  const z = evalU(P, P.u0, { ...P.actx.ctx.env, windNED: [0, 0, 0] });
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(z.ev.Mbody[k] - P.base.ev.Mbody[k]) < 1e-12);
  const g = gustMoments(P);
  assert.equal(g.cases.length, 10);
  const c90 = g.cases.find((c) => c.dir === 'from 90°'), c270 = g.cases.find((c) => c.dir === 'from 270°');
  assert.ok(Math.abs(c90.dM[0] + c270.dM[0]) < 0.05 * Math.abs(c90.dM[0]) + 0.02, `roll ${c90.dM[0]} vs ${c270.dM[0]}`);
  assert.ok(Math.abs(g.need.pos[0] - g.need.neg[0]) < 0.05 * g.need.pos[0] + 0.02);
  for (let k = 0; k < 3; k++) assert.ok(g.need.pos[k] >= 0 && g.need.neg[k] >= 0);
  // cruise: ±x, ±y, ±z at 3.5 m/s
  assert.equal(gustMoments(cruisePoint('quadplane')).cases.length, 6);
});

// ------------------------------------------------------------------------------------------------ open-loop modes
for (const id of ['tilt-2p2', 'quadplane']) {
  test(`${id}: cruise linearisation — stable short period, phugoid and Dutch roll, decoupled blocks, agrees with the plant in time`, () => {
    const P = cruisePoint(id);
    const lin = linearize(P);
    const md = openLoopModes(P, lin, { regime: 'fw' });
    const find = (list, lab) => list.find((x) => x.label === lab);
    const sp = find(md.longitudinal, 'short period'), ph = find(md.longitudinal, 'phugoid'), dr = find(md.lateral, 'Dutch roll');
    const rs = find(md.lateral, 'roll subsidence');
    assert.ok(sp && sp.stable && sp.wn > 2 && sp.zeta > 0.3, `short period ${JSON.stringify(sp)}`);
    assert.ok(ph && ph.stable && ph.wn < 1.5 && ph.wn < sp.wn / 3, `phugoid ${JSON.stringify(ph)}`);
    assert.ok(dr && dr.stable, `Dutch roll ${JSON.stringify(dr)}`);
    assert.ok(rs && rs.stable && -rs.re > 5, 'roll subsidence fast and stable');
    assert.ok(md.headingColumnNorm < 1e-9, 'heading is neutral');
    assert.ok(md.coupling < 0.05, `longitudinal / lateral coupling ${md.coupling}`);
    assert.ok(md.derivatives.Mq < 0 && md.derivatives.Mw < 0 && md.derivatives.Lp < 0 && md.derivatives.Nv > 0, 'classical damping / stiffness signs');
    for (const [dx, T] of TD_CASES.fw.slice(0, 2)) {
      const r = timeDomainCheck(P, lin, dx, { T });
      assert.ok(r.relErrMax < 0.05, `${JSON.stringify(dx)}: linear vs nonlinear ${r.relErrMax}`);
    }
  });
}

test('quadplane hover: heave and heading perturbations agree with the nonlinear plant; heave subsidence identified', () => {
  const P = hoverPoint('quadplane');
  const lin = linearize(P);
  const md = openLoopModes(P, lin, { regime: 'hover' });
  const hv = md.longitudinal.find((x) => x.label === 'heave');
  assert.ok(hv && hv.stable && !hv.oscillatory, `heave ${JSON.stringify(md.longitudinal)}`);
  assert.ok(md.lateral.some((x) => x.label.startsWith('heading') && x.stable));
  for (const [dx, T] of TD_CASES.hover.slice(0, 2)) {
    const r = timeDomainCheck(P, lin, dx, { T });
    assert.ok(r.relErrMax < 0.1, `${JSON.stringify(dx)}: ${r.relErrMax}`);
  }
});

test('tailsitter-quad cruise: speed–pitch divergence from a NEGATIVE M_u (tuck), dominated by the running lower rotors', () => {
  const P = cruisePoint('tailsitter-quad');
  const lin = linearize(P);
  const md = openLoopModes(P, lin, { regime: 'fw' });
  const div = md.longitudinal.find((x) => x.label === 'speed–pitch divergence');
  assert.ok(div && div.re > 0, `divergent real root expected: ${JSON.stringify(md.longitudinal)}`);
  assert.ok(md.derivatives.Mu < 0, `M_u = ${md.derivatives.Mu} (nose-down with speed)`);
  const b = pitchSpeedBreakdown(P);
  assert.ok(Math.abs(b.total * P.actx.Iinv[1][1] - md.derivatives.Mu) < 0.05 * Math.abs(md.derivatives.Mu), 'breakdown total = M_u × I_yy');
  assert.ok(b.rotors < 0 && Math.abs(b.rotors) > 0.5 * Math.abs(b.total), `rotor share ${b.rotors} of ${b.total}`);
  assert.ok(b.running.length > 0);
  for (const r of b.running) assert.ok(r.hubZ > 0 && r.dTdu < 0, `${r.name}: below the CG, thrust falls with speed (${r.hubZ}, ${r.dTdu})`);
  const r = timeDomainCheck(P, lin, { q: 0.05 }, { T: 1 });
  assert.ok(r.relErrMax < 0.05);
});

// ------------------------------------------------------------------------------------------------ study + report
test('massVariantParams scales the MTOW exactly; reduced study and markdown report run end to end', () => {
  const m = model('quadplane');
  const mv = buildVehicle(massVariantParams(m.params ?? getPreset('quadplane'), 1.15, buildVehicle));
  assert.ok(Math.abs(mv.mass / m.mass - 1.15) < 1e-4);
  const d = designAuthority(m, { buildVehicle, dv: 7, rate: false, timeDomain: false, cruiseFactors: [1] });
  const labels = d.points.map((p) => p.label);
  assert.ok(labels.includes('hover nominal') && labels.some((l) => l.startsWith('hover +15')) && labels.some((l) => l.startsWith('hover -10')));
  assert.ok(labels.some((l) => l.startsWith('front 0')) && labels.some((l) => l.startsWith('cruise 1 Vc')));
  for (const p of d.points.filter((x) => !x.noTrim)) {
    assert.ok(p.solverConverged, `${p.label}: margin solver converged`);
    for (const k of [0, 1, 2]) assert.ok(p.alpha.pos[k] >= 0 && p.alpha.neg[k] >= 0, `${p.label}: margins non-negative`);
    assert.ok(['insufficient', 'limited', 'adequate'].includes(p.labels.authority));
    assert.equal(p.labels.requirementFeasible, p.fraction.minAll >= 1 && (p.kind !== 'hover' || p.collective.g >= 0.8));
  }
  assert.ok(d.modes.hover && d.modes['cruise 1'] && d.modes['cruise 1'].MuBreakdown);
  const md = authorityMarkdown([d], { command: 'test', wallS: 0, generated: 'test' });
  assert.ok(md.includes('quadplane') && md.includes('short period') && !/NaN|undefined/.test(md));
});
