// Audit F10 — BEMT solver diagnostics, table build checks and per-evaluation validity flags of rotorAero.
// The loads are not changed by any of this; these tests pin the diagnostics' meaning and the measured table accuracy
// (docs/verification/convergence.md, "Rotor tables").
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  buildRotorTable, bemtPoint, rotorAero, defaultBladeGeometry, BEMT_TOL, NR_DEFAULT, NPSI_HALF_DEFAULT,
  VALID_OFF_TABLE, VALID_VRS, VALID_NEG_THRUST, VALID_SOLVER, VALID_FOLDED, VRS_BAND,
} from '../src/physics/rotor.js';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';

const IN = 0.0254;
function prop(Din, Pin, extra = {}) {
  const D = Din * IN, pitch = Pin * IN;
  return {
    name: `${Din}x${Pin}`, D, R: D / 2, pitch, blades: 2, spin: 1, hub: [0, 0, 0], axis: [0, 0, -1],
    blade: defaultBladeGeometry(D, pitch, 2, 'apcE'), ...extra,
  };
}
const AX = [0, 0, -1];
const RHO = 1.225;
/** rotorAero at non-dimensional (λc, μ) for Ω = 500 rad/s; returns the result and CT, CQ in rotor convention. */
function atPoint(rotor, table, lamC, mu, Om = 500) {
  const R = rotor.R, OR = Om * R, q = RHO * Math.PI * R * R * OR * OR;
  const a = rotorAero({ ...rotor, table }, Om, [mu * OR, 0, -lamC * OR], AX, RHO);
  return { a, CT: a.T / q, CQ: a.Q / (q * R) };
}
const refine = (g) => { const o = []; for (let i = 0; i < g.length; i++) { o.push(g[i]); if (i < g.length - 1) o.push(0.5 * (g[i] + g[i + 1])); } return o; };

test('F10: every preset rotor table converges to BEMT_TOL at every node and annulus (build-time diagnostics)', () => {
  let tables = 0, nodes = 0;
  const seen = new Set();
  for (const p of PRESETS) {
    const model = buildVehicle(p);
    for (const r of model.rotors) {
      const tb = r.table || buildRotorTable(r);
      if (seen.has(tb.key)) continue;
      seen.add(tb.key);
      const d = tb.diagnostics;
      assert.ok(d, `${p.id}/${r.name}: table has diagnostics`);
      assert.equal(d.tol, BEMT_TOL);
      assert.equal(d.nodes, tb.nLam * tb.nMu);
      assert.equal(d.annuli, d.nodes * NR_DEFAULT);
      assert.equal(d.nodesMissTol, 0, `${p.id}/${r.name}: nodes missing tolerance ${JSON.stringify(d.worst)}`);
      assert.equal(d.nodesUnbracketed, 0, `${p.id}/${r.name}: unbracketed nodes`);
      assert.equal(d.annuliFallbackFailed, 0);
      assert.ok(d.maxResidual < BEMT_TOL, `${p.id}/${r.name}: max residual ${d.maxResidual}`);
      assert.ok(d.meanEvalPerAnnulus > 1 && d.meanEvalPerAnnulus < 10, `mean evaluations ${d.meanEvalPerAnnulus}`);
      assert.ok(d.maxEvalPerAnnulus < 60, `max evaluations ${d.maxEvalPerAnnulus}`);
      // per-node arrays: no flagged node, fractions in [0, 1]
      assert.equal(tb.FLAG.length, d.nodes);
      assert.ok(tb.FLAG.every((f) => f === 0));
      assert.ok(tb.RES.every((v) => v < BEMT_TOL));
      assert.ok(tb.STALL.every((v) => v >= 0 && v <= 1) && tb.REV.every((v) => v >= 0 && v <= 1));
      tables++; nodes += d.nodes;
    }
  }
  assert.ok(tables >= 5, `unique tables swept: ${tables}`);
  assert.ok(nodes > 5000);
});

test('F10: a non-bracketing annulus is reported (fallback + residual), not returned silently', () => {
  const r = prop(15, 8);
  // λc = 100 is far outside any flight condition: no sign change of the inflow residual in λi ∈ [−2, 2]
  const bad = bemtPoint(r, 100, 0);
  assert.equal(bad.diag.nUnbracketed, NR_DEFAULT);
  assert.ok(bad.diag.nFallbackFail > 0);
  assert.ok(bad.diag.nMiss > 0 && bad.diag.maxRes > BEMT_TOL, `residual reported: ${bad.diag.maxRes}`);
  assert.ok(bad.diag.maxEval > 300, 'fallback evaluations counted');
  // a physical point is clean
  const ok = bemtPoint(r, 0.05, 0.1);
  assert.equal(ok.diag.nMiss, 0);
  assert.equal(ok.diag.nUnbracketed, 0);
  assert.ok(ok.diag.maxRes < BEMT_TOL);
  // the same condition inside a table: build-time counts, worst list, per-node FLAG and rotorAero.solverFlag
  const tb = buildRotorTable(r, { cache: false, lam: [-0.1, 0, 0.1, 100, 101], mu: [0, 0.1, 0.3] });
  assert.ok(tb.diagnostics.nodesUnbracketed >= 3 && tb.diagnostics.nodesMissTol >= 3);
  assert.ok(tb.diagnostics.worst.length > 0 && tb.diagnostics.worst[0].lam >= 100);
  assert.equal(tb.FLAG[2 * tb.nMu], 0, 'λc = 0.1 node clean');
  assert.ok(tb.FLAG[3 * tb.nMu] & 2, 'λc = 100 node flagged unbracketed');
  const inCell = atPoint(r, tb, 50, 0.05).a;                    // bilinear cell [0.1, 100] touches flagged nodes
  assert.equal(inCell.solverFlag, true);
  assert.ok(inCell.validFlags & VALID_SOLVER);
  const clean = atPoint(r, tb, 0.05, 0.05).a;
  assert.equal(clean.solverFlag, false);
});

test('F10: rotorAero validity flags — hover, VRS band, off-table, reverse flow, windmill, folded, tip Mach', () => {
  const r = prop(15, 8);
  const tb = buildRotorTable(r);
  // hover: inside the grid, nothing flagged
  const h = atPoint(r, tb, 0, 0).a;
  assert.equal(h.tableWeight, 1);
  assert.equal(h.validFlags, 0);
  assert.equal(h.offTable || h.vrs || h.negThrust || h.solverFlag, false);
  assert.equal(h.revFrac, 0);
  assert.ok(Math.abs(h.tipMach - (500 * r.R) / 340.3) < 1e-12);
  assert.equal(h.vrsRatio, 0, 'λc = 0 → x = 0');
  // axial descent at about −0.8 v_h: inside the vortex-ring band
  const lh = Math.sqrt(tb.CT0 / 2);
  const d = atPoint(r, tb, -0.8 * lh, 0).a;
  assert.ok(d.vrsRatio > VRS_BAND[0] && d.vrsRatio < VRS_BAND[1], `x = ${d.vrsRatio}`);
  assert.equal(d.vrs, true);
  assert.ok(d.validFlags & VALID_VRS);
  // same descent rate with μ = 0.3 (≫ 1.5 λh): wake blown clear, not flagged; slow climb not flagged
  assert.equal(atPoint(r, tb, -0.8 * lh, 0.3).a.vrs, false);
  assert.equal(atPoint(r, tb, 0.5 * lh, 0).a.vrs, false);
  // stopped rotor: stopped-blade model only
  const s = rotorAero({ ...r, table: tb }, 0, [10, 0, -2], AX, RHO);
  assert.equal(s.tableWeight, 0);
  assert.equal(s.offTable, true);
  assert.ok(s.validFlags & VALID_OFF_TABLE);
  assert.equal(s.tipMach, 0);
  // advance ratio beyond the full-weight grid (μ > muHiFull): blended, flagged
  const e = atPoint(r, tb, 0, tb.muHiFull + 0.05).a;
  assert.ok(e.tableWeight < 1 && e.offTable);
  // reverse flow appears at μ above the blade-root station, grows with μ
  const r2 = atPoint(r, tb, 0.02, 0.2).a.revFrac, r4 = atPoint(r, tb, 0.02, 0.4).a.revFrac;
  assert.ok(r2 > 0 && r4 > r2 && r4 < 0.5, `revFrac ${r2} ${r4}`);
  // windmill branch beyond the zero-thrust inflow
  const w = atPoint(r, tb, tb.lamZero + 0.1, 0).a;
  assert.equal(w.negThrust, true);
  assert.ok(w.validFlags & VALID_NEG_THRUST);
  assert.ok(w.T <= 0);
  // deep stall at high climb ratio with low pitch is reported as a stalled fraction in [0, 1]
  for (const lc of [-0.2, 0, 0.2, 0.6]) {
    const f = atPoint(r, tb, lc, 0.1).a.stallFrac;
    assert.ok(f >= 0 && f <= 1);
  }
  // folding blades in forward flight at low Ω
  const fr = { ...r, fold: true, table: tb };
  const fo = rotorAero(fr, 0, [0, 0, -20], AX, RHO);
  assert.ok(fo.foldFrac > 0.99, `foldFrac ${fo.foldFrac}`);
  assert.ok(fo.validFlags & VALID_FOLDED);
  assert.equal(rotorAero({ ...r, table: tb }, 0, [0, 0, -20], AX, RHO).foldFrac, 0);
});

test('F10: table interpolation error in the operating envelope is bounded and halves with a refined grid', () => {
  // Operating envelope −0.1 ≤ λc ≤ 0.3, μ ≤ 0.3 (hover, climb, cruise, up to ~2.5 m/s descent for these rotors).
  // Measured on all preset rotors (docs/verification/convergence.md): ≤ 0.8 % of CT0 / 0.6 % of CQ0 on the default
  // grid, ≤ 0.35 % with grid midpoints added.
  for (const id of ['tailsitter-quad', 'tilt-2p2']) {
    const r = buildVehicle(getPreset(id)).rotors[0];
    const tb = buildRotorTable(r, { cache: false });
    const tb2 = buildRotorTable(r, { cache: false, lam: refine(tb.lam), mu: refine(tb.mu) });
    const R = r.R ?? r.D / 2, rr = { ...r, R, fold: false };
    let eT = 0, eQ = 0, eT2 = 0, eQ2 = 0;
    for (let lc = -0.1; lc <= 0.3001; lc += 0.037) {
      for (let mu = 0; mu <= 0.3001; mu += 0.043) {
        const d = bemtPoint(r, lc, mu);
        const a = atPoint(rr, tb, lc, mu), b = atPoint(rr, tb2, lc, mu);
        eT = Math.max(eT, Math.abs(a.CT - d.CT) / tb.CT0); eQ = Math.max(eQ, Math.abs(a.CQ - d.CQ) / tb.CQ0);
        eT2 = Math.max(eT2, Math.abs(b.CT - d.CT) / tb.CT0); eQ2 = Math.max(eQ2, Math.abs(b.CQ - d.CQ) / tb.CQ0);
      }
    }
    assert.ok(eT < 0.01 && eQ < 0.01, `${id}: default grid max error CT ${eT}, CQ ${eQ}`);
    assert.ok(eT2 < 0.5 * eT + 1e-4 && eQ2 < 0.6 * eQ + 1e-4, `${id}: refined grid CT ${eT2} vs ${eT}, CQ ${eQ2} vs ${eQ}`);
  }
});

test('F10: BEMT roots are unique (multi-start) and converged in the quadrature (×2 stations)', () => {
  const r = buildVehicle(getPreset('quadplane')).rotors[0];
  const tb = buildRotorTable(r);
  for (const [lc, mu] of [[0, 0], [0.1, 0.05], [-0.05, 0.2], [0.25, 0.3], [0.6, 0.4]]) {
    const ref = bemtPoint(r, lc, mu);
    for (const warm of [0, 0.2, -0.1]) {
      const alt = bemtPoint(r, lc, mu, { warm, steps: 1 });
      assert.ok(Math.abs(alt.CT - ref.CT) / tb.CT0 < 1e-8 && Math.abs(alt.CQ - ref.CQ) / tb.CQ0 < 1e-8, `root (${lc}, ${mu}) from ${warm}`);
    }
    const fine = bemtPoint(r, lc, mu, { nr: 2 * NR_DEFAULT, npsi: 2 * NPSI_HALF_DEFAULT });
    assert.ok(Math.abs(fine.CT - ref.CT) / tb.CT0 < 0.005, `CT quadrature (${lc}, ${mu}): ${fine.CT} vs ${ref.CT}`);
    assert.ok(Math.abs(fine.CQ - ref.CQ) / tb.CQ0 < 0.005, `CQ quadrature (${lc}, ${mu}): ${fine.CQ} vs ${ref.CQ}`);
  }
});

test('F10: cruise band — table lookup matches direct BEMT to 0.1 % in CT and 0.15 % in the power ratio CQ/CT^1.5', () => {
  // Reproducer of the resolution finding (docs/verification/convergence.md): with the former 0.02 / 0.025 λc spacing in
  // 0.10–0.60 the bilinear lookup was off by up to 0.19–0.25 % in CT and 0.18–0.27 % in CQ/CT^1.5 (power at a given
  // thrust) on the cruise rotors of the three main designs, i.e. cruise power 0.16–0.36 % low, design-dependent.
  const cases = [['tilt-2p2', 'tilt-R'], ['quadplane', 'cruise-C'], ['tailsitter-quad', 'upper-R'], ['tailsitter-quad', 'lower-R']];
  for (const [id, name] of cases) {
    const r = buildVehicle(getPreset(id)).rotors.find((x) => x.name === name);
    const tb = buildRotorTable(r);
    const rr = { ...r, R: r.R ?? r.D / 2, fold: false };
    let eT = 0, eP = 0, n = 0;
    for (let lc = 0.05; lc <= 0.45; lc += 0.0061) {
      for (const mu of [0, 0.01, 0.03]) {
        const d = bemtPoint(r, lc, mu);
        if (d.CT < 0.3 * tb.CT0) continue;   // propulsive part of the band (cruise thrust)
        const a = atPoint(rr, tb, lc, mu);
        eT = Math.max(eT, Math.abs(a.CT / d.CT - 1));
        eP = Math.max(eP, Math.abs(a.CQ / a.CT ** 1.5 / (d.CQ / d.CT ** 1.5) - 1));
        n++;
      }
    }
    assert.ok(n > 40, `${id}/${name}: ${n} points`);
    assert.ok(eT < 0.001, `${id}/${name}: max |ΔCT/CT| ${(100 * eT).toFixed(3)} %`);
    assert.ok(eP < 0.0015, `${id}/${name}: max |Δ(CQ/CT^1.5)| ${(100 * eP).toFixed(3)} %`);
  }
});
