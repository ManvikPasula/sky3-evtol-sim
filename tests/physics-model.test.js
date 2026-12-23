// Tests for src/physics/model.js — dynamics assembly invariants:
//   angular-momentum conservation of the free airframe + spinning, braking and TILTING rotors (gyroscopics),
//   gyrostat kinetic-energy conservation, moment bookkeeping (hub moments, reaction torques), rotor ground effect
//   in the assembled model, pack temperature state and current-rating exceedance.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { createPhysics } from '../src/physics/model.js';
import { rotorAxisAndHub } from '../src/physics/rotor.js';
import { createBattery } from '../src/physics/battery.js';
import { qRotate, vCross, m3MulV, qFromEuler, DEG } from '../src/core/math.js';

const models = new Map();
const M = (id) => { if (!models.has(id)) models.set(id, buildVehicle(getPreset(id))); return models.get(id); };

/**
 * Inertial-frame angular momentum about the CG: R(q)·(I(δ) ω + h_rel(δ, δ̇) + Σ s J Ω a(δ)) — pose-dependent inertia and
 * relative momentum of the moving (tilting) assemblies included (physics audit F07; = model.inertia ω for fixed geometry).
 */
function Hworld(ph, s) {
  const model = ph.model;
  const mp = ph.massProperties(s.servo, s.servoRate);
  const h = m3MulV(mp.inertia, s.omega);
  h[0] += mp.hRel[0]; h[1] += mp.hRel[1]; h[2] += mp.hRel[2];
  model.rotors.forEach((r, i) => {
    const { axis } = rotorAxisAndHub(r, s.servo);
    const k = r.spin * r.J * s.rotorW[i];
    h[0] += k * axis[0]; h[1] += k * axis[1]; h[2] += k * axis[2];
  });
  return qRotate(s.q, h);
}
const norm = (v) => Math.hypot(v[0], v[1], v[2]);
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
// vacuum, far above the ground: no aerodynamic or contact force or moment (uniform gravity exerts no moment)
const VACUUM = { rho: 0, tempC: 15, windNED: [0, 0, 0], battery: null };

test('free-floating airframe: |H_world| conserved with rotors spinning up/down/braking and servos tilting (gyroscopics)', () => {
  const rows = [];
  for (const id of ['tilt-quad', 'tilt-tri', 'tiltwing-tandem', 'osprey']) {
    const model = M(id);
    const ph = createPhysics(model);
    const nR = ph.nR;
    const tiltIdx = model.servos.map((s, j) => (s.kind === 'tilt' ? j : -1)).filter((j) => j >= 0);
    assert.ok(tiltIdx.length > 0, `${id} has tilt servos`);
    let s = ph.initialState({
      pos: [0, 0, -1000], omega: [0.4, -0.3, 0.6], q: qFromEuler(0.2, -0.1, 0.5),
      rotorW: model.rotors.map((_, i) => 250 + 40 * i),
    });
    const H0 = Hworld(ph, s);
    const dt = 0.002;
    let maxErr = 0, tiltImpulse = 0, hRotMax = 0;
    for (let k = 0; k < 2000; k++) {          // 4 s
      const t = k * dt;
      const rotorOmegaCmd = new Float64Array(nR);
      for (let i = 0; i < nR; i++) {
        // spin-up, step changes and a commanded stop (ESC braking) on alternating rotors
        rotorOmegaCmd[i] = t > 2.5 && i % 2 === 1 ? 0 : 300 + 150 * Math.sin(2 * Math.PI * (0.7 + 0.3 * i) * t + i);
      }
      const servoCmd = Float64Array.from(model.servos.map((sv) => sv.init ?? 0));
      for (const j of tiltIdx) {
        const sv = model.servos[j];
        servoCmd[j] = Math.sin(2 * Math.PI * 0.6 * t + j) > 0 ? sv.max : sv.min; // full-range slews at the rate limit
      }
      const prev = s;
      s = ph.step(s, { rotorOmegaCmd, servoCmd }, VACUUM, dt);
      // magnitude of the tilt gyroscopic impulse that the airframe had to supply: Σ|s J Ω ȧ| dt
      model.rotors.forEach((r, i) => {
        const j = r.tiltServo;
        if (j >= 0) tiltImpulse += r.J * s.rotorW[i] * Math.abs(s.servo[j] - prev.servo[j]);
        hRotMax = Math.max(hRotMax, r.J * s.rotorW[i]);
      });
      maxErr = Math.max(maxErr, norm(sub(Hworld(ph, s), H0)));
    }
    rows.push(`${id}: |H0| ${norm(H0).toFixed(4)} N·m·s, max |ΔH| ${maxErr.toExponential(2)}, tilt gyro impulse ${tiltImpulse.toFixed(3)} N·m·s`);
    assert.ok(tiltImpulse > 0.05, `${id}: tilting exercised (${tiltImpulse})`);
    // conserved to integration accuracy: ≪ the impulse that a missing/incorrect gyroscopic term would leave
    assert.ok(maxErr < 1e-5 * Math.max(1, norm(H0)), `${id}: max |ΔH_world| ${maxErr} (|H0| ${norm(H0)})`);
    assert.ok(maxErr < 1e-4 * tiltImpulse);
    assert.ok(hRotMax > 0.1, 'rotor angular momentum is significant');
  }
  console.log('  ' + rows.join('\n  '));
});

test('gyrostat: constant rotor speeds, no tilt ⇒ ½ωᵀIω and |H| conserved, body precesses (ω × h_rot coupling)', () => {
  const model = M('tilt-quad');
  const ph = createPhysics(model);
  const W = model.rotors.map((_, i) => 300 + 50 * i);
  let s = ph.initialState({ pos: [0, 0, -1000], omega: [0.5, 0.2, -0.4], rotorW: W });
  const ke = (st) => 0.5 * st.omega.reduce((a, w, k) => a + w * m3MulV(model.inertia, st.omega)[k], 0);
  const KE0 = ke(s), H0 = Hworld(ph, s), w0 = s.omega.slice();
  const cmd = { rotorOmegaCmd: Float64Array.from(W), servoCmd: Float64Array.from(model.servos.map((sv) => sv.init ?? 0)) };
  let maxKE = 0, maxH = 0;
  for (let k = 0; k < 2500; k++) {
    s = ph.step(s, cmd, VACUUM, 0.002);
    maxKE = Math.max(maxKE, Math.abs(ke(s) - KE0));
    maxH = Math.max(maxH, norm(sub(Hworld(ph, s), H0)));
  }
  // governor holds Ω exactly at the command with zero load (I = I0 ⇒ Q_m = 0)
  for (let i = 0; i < W.length; i++) assert.ok(Math.abs(s.rotorW[i] - W[i]) < 1e-9);
  assert.ok(maxKE < 1e-8 * KE0 + 1e-12, `ΔKE ${maxKE} of ${KE0}`);
  assert.ok(maxH < 1e-7, `ΔH ${maxH}`);
  assert.ok(norm(sub(s.omega, w0)) > 0.05, 'body rate changed direction (gyroscopic precession)');
});

test('moment assembly: M_body = Σ(hub × F + M_hub − s(Q + J Ω̇) a) + surfaces/bodies; hub moments are included', () => {
  // airframe-free copy of the tilt-tri (no surfaces, bodies, gear): only rotor terms remain
  const base = M('tilt-tri');
  const model = { ...base, surfaces: [], bodies: [], contacts: [] };
  const ph = createPhysics(model);
  const W = [420, 410, 430];
  const s = ph.initialState({ pos: [0, 0, -50], vel: [10, 0, 0], rotorW: W }); // 10 m/s edgewise, hover pose
  const env = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
  const ev = ph.evaluate(s, { rotorOmegaCmd: Float64Array.from([300, 450, 430]), servoCmd: s.servo }, env);
  const Msum = [0, 0, 0], Mhub = [0, 0, 0], Fsum = [0, 0, 0];
  model.rotors.forEach((r, i) => {
    const ro = ev.rotors[i];
    const dOm = (ro.Qm - ro.Q) / r.J;
    const c = vCross(ro.hub, ro.F);
    for (let k = 0; k < 3; k++) {
      Msum[k] += c[k] + ro.Mhub[k] - r.spin * (ro.Q + r.J * dOm) * ro.axis[k];
      Mhub[k] += ro.Mhub[k];
      Fsum[k] += ro.F[k];
    }
  });
  for (let k = 0; k < 3; k++) {
    assert.ok(Math.abs(ev.Mbody[k] - Msum[k]) < 1e-9, `M[${k}] ${ev.Mbody[k]} vs ${Msum[k]}`);
    assert.ok(Math.abs(ev.Fbody[k] - Fsum[k]) < 1e-9);
  }
  // the advancing-side hub moments are a real roll/pitch contribution at 10 m/s (≈ 0.8 N·m net for this design)
  console.log(`  tilt-tri 10 m/s edgewise: Σ M_hub = [${Mhub.map((x) => x.toFixed(3)).join(', ')}] N·m`);
  assert.ok(norm(Mhub) > 0.3, `|Σ M_hub| ${norm(Mhub)}`);
  // the governor step command (rotor 0 decelerating) shows up as reaction torque: J Ω̇ term
  const ro0 = ev.rotors[0];
  assert.ok(ro0.Qm < ro0.Q, 'rotor 0 braking towards its command');
});

test('ground effect in the assembled model: thrust gain at fixed Ω below ~4R, none for tilted-forward rotors', () => {
  const model = M('quadplane');
  const ph = createPhysics(model);
  const env = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
  const W = model.rotors.map((r) => (r.role === 'cruise' ? 0 : 450));
  const cmd = { rotorOmegaCmd: Float64Array.from(W), servoCmd: Float64Array.from(model.servos.map((sv) => sv.init ?? 0)) };
  const z0 = ph.restingZ();
  const R = model.rotors[0].R;
  const kAt = (hAboveRest) => {
    const s = ph.initialState({ pos: [0, 0, z0 - hAboveRest], rotorW: W });
    return ph.evaluate(s, cmd, env).rotors;
  };
  const far = kAt(20);
  const ground = kAt(0.0);
  for (let i = 0; i < 4; i++) {
    assert.equal(far[i].kGE, 1);
    assert.ok(ground[i].kGE > 1.005 && ground[i].kGE < 1.15, `kGE on the ground ${ground[i].kGE} (z/R = ${(ground[i].groundDist / R).toFixed(2)})`);
    assert.ok(ground[i].T > far[i].T * 1.004);
  }
  // monotone in height, and exactly out of ground effect beyond 4R along the axis
  let prev = Infinity;
  for (let h = 0; h <= 1.2; h += 0.05) {
    const k = kAt(h)[0].kGE;
    assert.ok(k <= prev + 1e-12, `kGE rises with height at ${h}`);
    prev = k;
  }
  const h4 = 4 * R * Math.abs(model.rotors[0].axis[2]) + 0.01 - (ground[0].groundDist * Math.abs(model.rotors[0].axis[2]));
  assert.equal(kAt(h4)[0].kGE, 1);
  // the pusher (horizontal axis) never sees ground effect
  assert.equal(ground[4].kGE, 1);
  assert.equal(ground[4].groundDist, Infinity);
});

test('pack temperature is a state: integrates the thermal model, exceedance of the current rating is reported', () => {
  const model = M('tilt-2p2');
  const ph = createPhysics(model);
  const tempC = -10;
  const battery = createBattery(model.battery, tempC);
  const env = { rho: 1.34, tempC, windNED: [0, 0, 0], battery };
  // hover-like load: all rotors at a high speed, vehicle held far from the ground (forces irrelevant here)
  const W = model.rotors.map(() => 520);
  const cmd = { rotorOmegaCmd: Float64Array.from(W), servoCmd: Float64Array.from(model.servos.map((sv) => sv.init ?? 0)) };
  let s = ph.initialState({ pos: [0, 0, -500], rotorW: W });
  const e0 = ph.evaluate(s, cmd, env);
  assert.equal(e0.battTempC, tempC, 'NaN initial pack temperature ⇒ ambient');
  assert.ok(e0.battTempRate > 0, 'I²R heating of a cold pack');
  // rate equals the battery model's packTempRate at the evaluated current
  assert.ok(Math.abs(e0.battTempRate - battery.tempRate(tempC, e0.Ibatt, tempC, e0.soc)) < 1e-12);
  // integrate 2 s: temperature rises by ≈ rate·t (slow state), and is carried in the state
  const dt = 0.002;
  for (let k = 0; k < 1000; k++) { s.vel = [0, 0, 0]; s.pos = [0, 0, -500]; s = ph.step(s, cmd, env, dt); }
  assert.ok(s.battTempC > tempC && Math.abs((s.battTempC - tempC) - 2 * e0.battTempRate) < 0.3 * 2 * e0.battTempRate,
    `ΔT ${s.battTempC - tempC} vs ${2 * e0.battTempRate}`);
  // a warmer pack (higher state temperature) has lower resistance ⇒ higher bus voltage at the same load
  const sw = { ...s, battTempC: 25 };
  assert.ok(ph.evaluate(sw, cmd, env).Vbatt > ph.evaluate(s, cmd, env).Vbatt);
  // current rating: the continuous rating is reported (battOverCurrent); the ENFORCED limit (battery.limitsAt IdisMax =
  // P·maxCellPulseA, default the continuous rating — physics audit F02) is held by load shedding in the bus solve
  const e1 = ph.evaluate(s, cmd, env);
  assert.equal(e1.battImax, battery.maxCurrent);
  assert.ok(Math.abs(e1.battIcell - e1.Ibatt / model.battery.P) < 1e-12);
  assert.equal(e1.battOverCurrent, Math.abs(e1.Ibatt) > battery.maxCurrent);
  assert.equal(e1.elec.status, 'ok');
  const small = createBattery({ ...model.battery, maxCellA: 2 }, tempC);
  const e2 = ph.evaluate(s, cmd, { ...env, battery: small });
  assert.equal(e2.elec.status, 'limited');
  assert.equal(e2.elec.limit, 'current');
  assert.ok(Math.abs(e2.Ibatt - 4 * 2) < 1e-6, `pack current held at the enforced limit 8 A: ${e2.Ibatt}`);
  assert.ok(e2.battPowerLimited && e2.elec.Pshed > 0 && e2.elec.k < 1, 'motor load shed');
  // a pulse/BMS limit above the continuous rating: the exceedance is flagged, the current not limited
  const pulse = createBattery({ ...model.battery, maxCellA: 2, maxCellPulseA: 1000 }, tempC);
  const e3 = ph.evaluate(s, cmd, { ...env, battery: pulse });
  assert.ok(e3.battOverCurrent && e3.battCurrentRatio > 1, 'over-current flagged');
  assert.ok(Math.abs(e3.Ibatt - e1.Ibatt) < 1e-9, 'flag only: the current is not limited');
});

test('regenerative braking charges the pack: usedAh decreases while rotors are braked in vacuum', () => {
  const model = M('tilt-2p2');
  const ph = createPhysics(model);
  const battery = createBattery(model.battery, 25);
  const env = { ...VACUUM, battery };
  const nR = ph.nR;
  let s = ph.initialState({ pos: [0, 0, -1000], rotorW: model.rotors.map(() => 600) });
  s.usedAh = 1;
  const stop = { rotorOmegaCmd: new Float64Array(nR), servoCmd: s.servo };
  const KE0 = model.rotors.reduce((a, r) => a + 0.5 * r.J * 600 * 600, 0);
  const J0 = s.usedJ;
  let minI = 0;
  for (let k = 0; k < 500; k++) {
    minI = Math.min(minI, ph.evaluate(s, stop, env).Ibatt);
    s = ph.step(s, stop, env, 0.002);
  }
  for (let i = 0; i < nR; i++) assert.ok(s.rotorW[i] < 1, 'stopped');
  const regenJ = -(s.usedJ - J0) - (model.avionicsPowerW || 0) * 1.0;
  assert.ok(minI < 0, 'battery current reversed while braking');
  // the energy returned to the pack (net of avionics) is positive and below the rotors' kinetic energy
  assert.ok(regenJ > 0.1 * KE0 && regenJ < KE0, `regenerated ${regenJ.toFixed(1)} J of ${KE0.toFixed(1)} J`);
  // charge acceptance (physics audit F02): at 25 °C the pack takes at most 1C = 18 A; the ESCs' surplus is dissipated,
  // and produced = accepted + dissipated + the avionics share it fed (≤ 30 J)
  assert.ok(minI >= -18 - 1e-6 && s.battStats.peakChargeA <= 18 + 1e-6, `peak charge ${s.battStats.peakChargeA} A`);
  assert.ok(s.regenDissipatedJ > 0 && s.battStats.events.regenLimiting >= 1);
  const fed = s.regenEscJ - s.regenAcceptedJ - s.regenDissipatedJ;
  assert.ok(fed >= -1e-6 && fed <= (model.avionicsPowerW || 0) * 1.0 + 1e-6, `avionics share ${fed}`);
  assert.ok(Math.abs(s.usedChemJ - (s.usedJ + s.ohmicJ)) < 1e-6 * Math.max(1, Math.abs(s.usedJ)), 'chemical = terminal + ohmic');
  // no charge accepted below 0 °C: everything regenerated is dissipated or feeds the avionics
  const cold = createBattery(model.battery, -5);
  let sc = ph.initialState({ pos: [0, 0, -1000], rotorW: model.rotors.map(() => 600), battTempC: -5 });
  sc.usedAh = 1;
  for (let k = 0; k < 500; k++) sc = ph.step(sc, stop, { ...VACUUM, tempC: -5, battery: cold }, 0.002);
  assert.ok(sc.regenAcceptedJ === 0 && sc.usedAh >= 1, 'cold pack accepts no charge');
});

test('fuselage Munk moment: builder parameter matches its NP estimate; the simulated NP shifts by exactly that term', () => {
  for (const id of ['tilt-2p2', 'osprey', 'tailsitter-quad', 'tiltwing-tandem']) {
    const model = M(id);
    const P = getPreset(id);
    const fus = model.bodies.find((b) => b.name === 'fuselage');
    assert.ok(fus && fus.munk && fus.munk.pitch > 0 && fus.munk.yaw > 0, `${id}: fuselage Munk parameters`);
    // builder: ∂M/∂α = q·K_f·W²·L per rad (Gilruth), same K_f that enters the neutral-point estimate
    const W = P.fuselage?.width, L = P.fuselage?.length;
    if (W > 0 && L > 0) {
      const k = (model.derived.fuselageKf * W * W * L) / DEG;
      assert.ok(Math.abs(fus.munk.pitch / k - 1) < 1e-9, `${id}: munk.pitch ${fus.munk.pitch} vs K_f W² L ${k}`);
    }
    // simulation: with rotors stopped at 17 m/s, removing the Munk term changes ∂M/∂α by exactly q·K_p
    const variants = [model, { ...model, bodies: model.bodies.map((b) => ({ ...b, munk: undefined })) }];
    const slopes = variants.map((mm) => {
      const ph = createPhysics(mm);
      const env = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
      const at = (a, b = 0) => {
        const s = ph.initialState({ pos: [0, 0, -50], vel: [17 * Math.cos(a) * Math.cos(b), 17 * Math.sin(b), 17 * Math.sin(a) * Math.cos(b)], q: [1, 0, 0, 0] });
        return ph.evaluate(s, { rotorOmegaCmd: new Float64Array(ph.nR), servoCmd: Float64Array.from(mm.servos.map((sv) => sv.cruiseAngle ?? sv.init ?? 0)) }, env).Mbody;
      };
      const h = 0.2 * DEG;
      return { m: (at(h)[1] - at(-h)[1]) / (2 * h), n: (at(0, h)[2] - at(0, -h)[2]) / (2 * h) };
    });
    const q = 0.5 * 1.225 * 17 * 17;
    assert.ok(Math.abs((slopes[0].m - slopes[1].m) / (q * fus.munk.pitch) - 1) < 1e-3, `${id}: ΔCmα`);
    assert.ok(Math.abs((slopes[0].n - slopes[1].n) / (-q * fus.munk.yaw) - 1) < 1e-3, `${id}: ΔCnβ`);
  }
});

test('static margin: simulated −dC_m/dC_L at the cruise trim agrees with the builder estimate (all presets, ≤ 2.5 % MAC)', async () => {
  // finite differences on physics.evaluate around src/analysis/trim.js fwTrim: α perturbed by turning the flight path
  // (attitude, controls and rotor speeds fixed); includes rotor normal forces, slipstream, downwash and Munk moment
  const { PRESETS } = await import('../src/vehicle/presets.js');
  const trim = await import('../src/analysis/trim.js');
  const rows = [];
  for (const { id } of PRESETS) {
    const model = M(id);
    const ctx = trim.makeTrimContext(model, {});
    const V = id === 'tailsitter-quad' ? 18 : 17;
    const r = trim.fwTrim(ctx, V);
    assert.ok(r.feasible, `${id}: cruise trim at ${V} m/s`);
    const ph = ctx.physics, env = ctx.env;
    const q = qFromEuler(r.phi, r.theta, r.psiB);
    const rotorW = r.rpm.map((x) => (x * 2 * Math.PI) / 60);
    const cmd = { rotorOmegaCmd: Float64Array.from(rotorW), servoCmd: Float64Array.from(r.servo) };
    const meas = (d) => {
      const st = ph.initialState({ pos: [0, 0, -30], vel: [V * Math.cos(d), 0, V * Math.sin(d)], q, rotorW, servo: r.servo });
      st.usedAh = ctx.usedAh;
      const ev = ph.evaluate(st, cmd, env);
      const a = ev.alpha, qd = 0.5 * env.rho * ev.airspeed ** 2;
      const L = ev.Fbody[0] * Math.sin(a) - ev.Fbody[2] * Math.cos(a);
      return { CL: L / (qd * model.ref.S), Cm: ev.Mbody[1] / (qd * model.ref.S * model.ref.c) };
    };
    const h = 0.5 * DEG, p = meas(h), m = meas(-h);
    const sm = -(p.Cm - m.Cm) / (p.CL - m.CL);
    const b = model.derived.staticMargin;
    rows.push(`${id.padEnd(16)} builder ${(100 * b).toFixed(1)} % MAC, simulated ${(100 * sm).toFixed(1)} % MAC (Δ ${(100 * (sm - b)).toFixed(1)})`);
    assert.ok(sm > 0.03, `${id}: statically stable in the simulation (${sm})`);
    assert.ok(Math.abs(sm - b) < 0.025, `${id}: simulated SM ${sm.toFixed(3)} vs builder ${b.toFixed(3)}`);
  }
  console.log('  ' + rows.join('\n  '));
});
