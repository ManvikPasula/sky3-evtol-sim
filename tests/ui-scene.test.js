// Tests for the DOM-free helpers of src/ui/scene.js (the WebGL part is verified with Playwright
// screenshots of dev/scene-demo.html, see the module report).
//
//   * windsockTarget: streams toward atan2(w_E, w_N) (wind vector = air velocity w.r.t. ground, i.e.
//     the direction the air moves); fully extended at 15 kt = 7.717 m/s (FAA AC 150/5345-27E), droop
//     80° when calm, monotonic in between; direction held when calm.
//   * viewHeading: equals the Euler yaw for a level aircraft at rest, follows the ground track when
//     moving fast (crab in crosswind), stays defined for a tail-sitter at θ = ±90° (uses z_b).
//   * TrailBuffer: FIFO order preserved across the half-discard at capacity, ground copy at y = 0.03,
//     dirty range coalesces all pushes between two uploads (regression: only the last point used to be
//     uploaded when several updates happened between frames).
//   * groundDiscMesh: area equals the inscribed regular polygon (n/2)·R²·sin(2π/n), every triangle
//     faces +Y (front-facing from above), longest edge ≤ hypot(ratio − 1, ratio·2π/n) × its distance.
import test from 'node:test';
import assert from 'node:assert/strict';
import { TrailBuffer, windsockTarget, viewHeading, WINDSOCK_FULL_MS, CAMERA_MODES, groundDiscMesh, airVelBodyFromNED } from '../src/ui/scene.js';
import { DEG, qFromEuler, qRotate, wrapPi } from '../src/core/math.js';

const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);

test('windsock: direction the air moves, 15 kt full extension, monotonic droop', () => {
  assert.ok(Math.abs(WINDSOCK_FULL_MS - 7.7167) < 1e-3);
  // wind FROM the west (270°) blows toward the east: w = [0, +5, 0]
  near(windsockTarget([0, 5, 0]).psi, Math.PI / 2, 1e-12, 'streams East');
  near(windsockTarget([-3, 0, 0]).psi, Math.PI, 1e-12, 'streams South');
  // meteorological 250° at 4 m/s → air moves toward 70°
  const from = 250 * DEG;
  near(wrapPi(windsockTarget([-4 * Math.cos(from), -4 * Math.sin(from), 0]).psi - 70 * DEG), 0, 1e-12, '250° → 70°');
  near(windsockTarget([0, 0, 0]).droop, 80 * DEG, 1e-12, 'limp when calm');
  near(windsockTarget([0, 0, 0], 1.234).psi, 1.234, 0, 'holds direction when calm');
  near(windsockTarget([WINDSOCK_FULL_MS, 0, 0]).droop, 0, 1e-12, 'horizontal at 15 kt');
  near(windsockTarget([20, 0, -3]).droop, 0, 1e-12, 'saturates, ignores vertical wind');
  let prev = Infinity;
  for (let V = 0; V <= 10; V += 0.25) {
    const d = windsockTarget([0, V, 0]).droop;
    assert.ok(d <= prev + 1e-15, 'droop non-increasing with speed');
    prev = d;
  }
});

test('windsock: non-finite wind (diverged sim) reads as calm and never yields NaN', () => {
  for (const w of [[NaN, 0, 0], [Infinity, 3, 0], [0, NaN, NaN], null]) {
    const r = windsockTarget(w, 0.7);
    assert.ok(Number.isFinite(r.psi) && Number.isFinite(r.droop) && Number.isFinite(r.speed), JSON.stringify(r));
  }
  near(windsockTarget([NaN, 5, 0]).psi, Math.PI / 2, 1e-12, 'finite component still used');
  assert.ok(Number.isFinite(windsockTarget([0, 0, 0], NaN).psi), 'NaN previous heading recovered');
});

// Regression: without a Physics.evaluate() result (how main.js calls scene.update) the wash streamtubes
// got airVelBody = null and were drawn as in hover at any airspeed. The scene now derives
// v_air,b = Rᵀ(q)(v − w), which must equal model.js' airVelBody = qRotateInv(q, v) − qRotateInv(q, w).
test('airVelBodyFromNED: CG velocity w.r.t. the air in body axes (= Physics airVelBody)', () => {
  // level, heading North at 18 m/s, 5 m/s headwind from the North (air moves South): 23 m/s on the nose
  const v = airVelBodyFromNED([1, 0, 0, 0], [18, 0, 0], [-5, 0, 0]);
  for (let i = 0; i < 3; i++) near(v[i], [23, 0, 0][i], 1e-12, `headwind [${i}]`);
  // heading East (ψ = 90°) flying East, calm: body x
  const vE = airVelBodyFromNED(qFromEuler(0, 0, 90 * DEG), [0, 12, 0], null);
  for (let i = 0; i < 3; i++) near(vE[i], [12, 0, 0][i], 1e-12, `east [${i}]`);
  // nose up 10°, level flight North at 20 m/s: α = +10° ⇒ w_b = V sin α > 0 (FRD z down), atan2(w,u) = α
  const vA = airVelBodyFromNED(qFromEuler(0, 10 * DEG, 0), [20, 0, 0], [0, 0, 0]);
  near(Math.atan2(vA[2], vA[0]), 10 * DEG, 1e-12, 'angle of attack');
  near(Math.hypot(...vA), 20, 1e-12, 'airspeed');
  // crosswind from the West (air moves East) while tracking North: relative wind from the left ⇒ v_b,y < 0
  const vB = airVelBodyFromNED([1, 0, 0, 0], [15, 0, 0], [0, 4, 0]);
  near(vB[1], -4, 1e-12, 'sideslip component');
  // random attitudes: rotation preserves |v − w|, and the inverse rotation recovers it
  for (let k = 0; k < 50; k++) {
    const q = qFromEuler(Math.sin(k) * 1.2, Math.cos(1.7 * k) * 0.8, k * 0.7);
    const vel = [Math.sin(k) * 20, Math.cos(k) * 7, Math.sin(2 * k)], wind = [3, -2, 0.5];
    const b = airVelBodyFromNED(q, vel, wind);
    const back = qRotate(q, b);
    for (let i = 0; i < 3; i++) near(back[i], vel[i] - wind[i], 1e-9, `round trip ${k}`);
  }
  // unusable input → null (caller then falls back to the hover assumption); missing wind → calm
  assert.equal(airVelBodyFromNED(null, [1, 0, 0]), null);
  assert.equal(airVelBodyFromNED([1, 0, 0, 0], [NaN, 0, 0]), null);
  const out = [9, 9, 9];
  assert.equal(airVelBodyFromNED([1, 0, 0, 0], [1, 2, 3], [NaN, 0, 0], out), out, 'writes into out');
  assert.deepEqual(out, [1, 2, 3]);
});

test('view heading: yaw at rest, ground track when fast, defined for a tail-sitter', () => {
  for (const psi of [-170, -90, -30, 0, 45, 135, 179]) {
    near(wrapPi(viewHeading(qFromEuler(0.1, -0.15, psi * DEG), [0, 0, 0]) - psi * DEG), 0, 1e-9, `yaw ${psi}`);
  }
  // crabbing 15° into a crosswind while tracking North at 18 m/s → camera follows the track (North)
  near(viewHeading(qFromEuler(0, 0.05, -15 * DEG), [18, 0, 0]), 0, 1e-12, 'track');
  // slow drift (1 m/s sideways) does not swing the camera off the body heading
  near(viewHeading(qFromEuler(0, 0, 40 * DEG), [0, 1, 0]), 40 * DEG, 1e-12, 'below 1.5 m/s: body heading');
  // tail-sitter hovering nose-up facing East: Euler yaw is singular, heading still East
  near(viewHeading(qFromEuler(0, 90 * DEG, 90 * DEG), [0, 0, 0]), 90 * DEG, 1e-6, 'θ = +90°');
  near(viewHeading(qFromEuler(0, 89.9 * DEG, -60 * DEG), [0, 0, 0]), -60 * DEG, 1e-6, 'θ ≈ +90°');
  near(viewHeading(qFromEuler(0, -90 * DEG, 30 * DEG), [0, 0, 0]), 30 * DEG, 1e-6, 'θ = −90°');
});

test('trail buffer: FIFO with half-discard, ground copy, coalesced dirty range', () => {
  const tb = new TrailBuffer(8, 0.03);
  for (let i = 0; i < 5; i++) tb.push(i, 10 + i, -i, 0.1, 0.2, 0.3);
  assert.equal(tb.n, 5);
  assert.deepEqual(tb.takeDirty(), [0, 5], 'all 5 pushes since last upload');
  assert.equal(tb.takeDirty(), null, 'cleared');
  for (let i = 5; i < 8; i++) tb.push(i, 10 + i, -i, 0.1, 0.2, 0.3);
  assert.deepEqual(tb.takeDirty(), [5, 8]);
  tb.push(8, 18, -8, 1, 0, 0); // overflow: keep newest half (4) then append
  assert.equal(tb.n, 5);
  assert.deepEqual(Array.from(tb.pos.subarray(0, 15)).filter((_, k) => k % 3 === 0), [4, 5, 6, 7, 8], 'order kept');
  assert.deepEqual(tb.takeDirty(), [0, 5], 'whole shifted range re-uploaded');
  assert.equal(tb.ground[1], Math.fround(0.03));
  assert.equal(tb.ground[0], 4);
  assert.equal(tb.ground[2], -4);
  assert.deepEqual(Array.from(tb.col.subarray(12, 15)), [1, 0, 0]);
  tb.reset();
  assert.equal(tb.n, 0);
  assert.equal(tb.takeDirty(), null);
  // large run: memory bounded, last point always the newest
  const big = new TrailBuffer(1000);
  for (let i = 0; i < 10000; i++) big.push(i, 0, 0, 0, 0, 0);
  assert.ok(big.n <= 1000 && big.n >= 500);
  assert.equal(big.pos[(big.n - 1) * 3], 9999);
  assert.equal(big.pos[(big.n - 2) * 3], 9998);
});

test('camera modes exported', () => {
  assert.deepEqual([...CAMERA_MODES].sort(), ['chase', 'free', 'orbit', 'side', 'top']);
});

test('ground disc mesh: exact polygon area, all triangles face up, size grows with distance', () => {
  const R = 12000, n = 48, ratio = 1.5;
  const { positions: P, indices: I, rings } = groundDiscMesh(R, 1.5, ratio, n);
  assert.ok(rings > 15 && rings < 30, `rings ${rings}`);
  assert.equal(I.length % 3, 0);
  let area = 0, worst = 0;
  for (let t = 0; t < I.length; t += 3) {
    const a = I[t] * 3, b = I[t + 1] * 3, c = I[t + 2] * 3;
    const ux = P[b] - P[a], uz = P[b + 2] - P[a + 2], vx = P[c] - P[a], vz = P[c + 2] - P[a + 2];
    // y-component of (b−a)×(c−a) = uz·vx − ux·vz; must be > 0 (normal +Y, CCW seen from above)
    const ny = uz * vx - ux * vz;
    assert.ok(ny > 0, `triangle ${t / 3} faces down`);
    area += ny / 2;
    // longest edge relative to the distance of the triangle's nearest vertex (skip the centre fan)
    const r = Math.min(Math.hypot(P[a], P[a + 2]), Math.hypot(P[b], P[b + 2]), Math.hypot(P[c], P[c + 2]));
    if (r > 1) {
      const e = Math.max(Math.hypot(ux, uz), Math.hypot(vx, vz), Math.hypot(P[c] - P[b], P[c + 2] - P[b + 2]));
      worst = Math.max(worst, e / r);
    }
    for (const k of [a, b, c]) assert.equal(P[k + 1], 0);
  }
  const exact = (n / 2) * R * R * Math.sin((2 * Math.PI) / n);
  near(area / exact, 1, 1e-6, 'area');
  // diagonal of a cell r→ratio·r spanning 2π/n: ≤ hypot(ratio − 1, ratio·2π/n) ≈ 0.53 for the defaults
  assert.ok(worst <= Math.hypot(ratio - 1, (ratio * 2 * Math.PI) / n) + 1e-6, `worst edge/r ${worst}`);
  assert.ok(I instanceof Uint16Array, '16-bit indices for the default size');
});
