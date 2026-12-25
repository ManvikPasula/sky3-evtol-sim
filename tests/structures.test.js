// E11 preliminary structures (src/analysis/structures.js, docs/placement-study/PLAN.md §5): the beam / torsion models
// against closed-form cases (cantilever tip and distributed load: deflection, slope, moment; stepped stiffness; torsion
// twist; Bredt–Batho cell vs the thin-wall tube; Euler–Bernoulli first mode with a tip mass vs Rayleigh / Dunkerley),
// the load-case formulas (n_L, Pratt, whirl screen), a reference-design smoke test (label, re-sizing to MoS ≥ 0,
// wingFactor = 1 for the reference) and the rubric (reference = 50, 22 weight perturbations).
// PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27).
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import fs from 'node:fs';
import { PLACEMENT_IDS } from '../src/vehicle/placements.js';
import {
  STRUCTURES_LABEL, RUBRIC, LOADS, ASSUMPTIONS,
  tubeSection, cantileverTip, cantileverUdl, torsionTwist, cantileverDeflection, cantileverResultants, cantileverStatic,
  rayleighBending, rayleighTorsion, ebTipMassFrequency, dunkerleyFrequency, dBoxSection, bredtShear, prattGust,
  landingFactor, whirlScreen, seriesK, flapEffectiveness,
  structuresInputs, analyzeStructures, harnessHook, buildBOM, rubricProxies, scoreRubric, rubricWeightSensitivity, quantile,
} from '../src/analysis/structures.js';

const rel = (a, b) => Math.abs(a - b) / Math.abs(b);
const close = (a, b, tol, msg) => assert.ok(rel(a, b) <= tol, `${msg}: ${a} vs ${b} (rel ${rel(a, b).toExponential(2)} > ${tol})`);

// pultruded Ø25 × 1 mm boom, 0.65 m
const sec = tubeSection(0.025, 0.001);
const E = 80e9, G = 4e9, L = 0.65, EI = E * sec.I, GJ = G * sec.J;

test('tube section: thin-wall closed form', () => {
  const r = 0.012, t = 0.001;
  close(sec.A, Math.PI * (0.0125 ** 2 - 0.0115 ** 2), 1e-12, 'A');
  close(sec.I, (Math.PI / 64) * (0.025 ** 4 - 0.023 ** 4), 1e-12, 'I');
  close(sec.J, 2 * sec.I, 1e-12, 'J');
  close(sec.I, Math.PI * r ** 3 * t, 0.01, 'thin-wall I ≈ π r³ t');
  const rod = tubeSection(0.01, 0.01);
  close(rod.I, (Math.PI * 0.01 ** 4) / 64, 1e-12, 'solid rod');
});

test('cantilever tip load: deflection, slope, moment vs closed form', () => {
  const P = 100;
  const cf = cantileverTip(P, L, EI);
  const d = cantileverDeflection([{ a: L, P }], L, EI);
  close(d.v, (P * L ** 3) / (3 * EI), 1e-12, 'tip deflection PL³/3EI');
  close(d.slope, (P * L * L) / (2 * EI), 1e-12, 'tip slope PL²/2EI');
  close(cf.deflection, d.v, 1e-12, 'closed-form helper');
  // deflection at mid-span under a tip load: P x²(3L − x)/6EI
  const x = L / 2;
  close(cantileverDeflection([{ a: L, P }], x, EI).v, (P * x * x * (3 * L - x)) / (6 * EI), 1e-12, 'mid-span');
  // load at a < L, deflection beyond it: P a²(3x − a)/6EI
  const a = 0.4;
  close(cantileverDeflection([{ a, P }], L, EI).v, (P * a * a * (3 * L - a)) / (6 * EI), 1e-12, 'load inboard of x');
  // tip couple: C L²/2EI
  close(cantileverDeflection([{ a: L, C: 10 }], L, EI).v, (10 * L * L) / (2 * EI), 1e-12, 'tip couple');
  const R = cantileverResultants([{ a: L, P, T: 5 }], 0);
  close(R.M, P * L, 1e-12, 'root moment PL');
  close(R.V, P, 1e-12, 'root shear');
  close(R.T, 5, 1e-12, 'root torque');
  close(cantileverResultants([{ a: L, P }], 0.25).M, P * (L - 0.25), 1e-12, 'moment at x');
  close(cf.rootMoment, P * L, 1e-12, 'helper root moment');
});

test('cantilever distributed load (lumped) and numerical integration vs closed form', () => {
  const w = 50, n = 400;
  const loads = Array.from({ length: n }, (_, i) => ({ a: ((i + 0.5) * L) / n, P: (w * L) / n }));
  const cf = cantileverUdl(w, L, EI);
  // superposition of the lumped loads (exact for each point load) → wL⁴/8EI as n → ∞
  close(cantileverDeflection(loads, L, EI).v, cf.deflection, 1e-4, 'UDL tip deflection wL⁴/8EI (superposition)');
  close(cantileverDeflection(loads, L, EI).slope, cf.slope, 1e-4, 'UDL tip slope wL³/6EI');
  close(cantileverResultants(loads, 0).M, cf.rootMoment, 1e-6, 'UDL root moment wL²/2');
  // numerical integration (variable-EI solver) with uniform EI
  const grid = Array.from({ length: 401 }, (_, i) => (i * L) / 400);
  const st = cantileverStatic(grid, () => EI, loads);
  close(st.v.at(-1), cf.deflection, 2e-4, 'UDL tip deflection (numerical)');
  close(st.M[0], cf.rootMoment, 1e-6, 'UDL root moment (numerical)');
  const tip = cantileverStatic(grid, () => EI, [{ a: L, P: 100 }]);
  close(tip.v.at(-1), (100 * L ** 3) / (3 * EI), 2e-5, 'tip load (numerical)');
  close(tip.slope.at(-1), (100 * L * L) / (2 * EI), 2e-5, 'tip slope (numerical)');
});

test('stepped stiffness cantilever: numerical integration vs the closed-form unit-load integral', () => {
  // 0..a with EI1, a..L with EI2, tip load P: v_tip = P/(3EI1)(L³ − (L−a)³) + P/(3EI2)(L−a)³
  const P = 80, a = 0.25, EI1 = 2 * EI, EI2 = EI;
  const grid = [...new Set([...Array.from({ length: 801 }, (_, i) => (i * L) / 800), a])].sort((x, y) => x - y);
  const st = cantileverStatic(grid, (x) => (x < a ? EI1 : x > a ? EI2 : 0.5 * (EI1 + EI2)), [{ a: L, P }]);
  const exact = (P / (3 * EI1)) * (L ** 3 - (L - a) ** 3) + (P / (3 * EI2)) * (L - a) ** 3;
  close(st.v.at(-1), exact, 2e-3, 'stepped cantilever tip deflection');
});

test('torsion: twist TL/GJ and the Bredt–Batho cell vs the thin-wall tube', () => {
  const T = 3;
  close(torsionTwist(T, L, GJ), (T * L) / GJ, 1e-12, 'twist');
  // a thin circular cell: Bredt J = 4A²t/s = 2π r³ t, τ = T/(2At) = T r/J
  const r = 0.0125, t = 0.0002, A = Math.PI * r * r, s = 2 * Math.PI * r;
  const Jb = (4 * A * A * t) / s;
  close(Jb, tubeSection(2 * r + t, t).J, 0.02, 'Bredt J vs the tube polar J');
  close(bredtShear(T, A, t), (T * r) / Jb, 1e-12, 'Bredt shear vs T r/J');
  // the D-box: J = 4A²/(arc/t_skin + h/t_web), area and depth from the t/c thickness distribution
  const d = dBoxSection(0.30, 0.14, 0.0005, 0.0005, 0.25);
  close(d.J, (4 * d.A * d.A) / (d.arc / 0.0005 + d.h / 0.0005), 1e-12, 'D-box Bredt J');
  assert.ok(d.h > 0.13 * 0.30 && d.h < 0.15 * 0.30, `D-box depth at 25 % c of a 14 % section: ${d.h}`);
  assert.ok(d.A > 0.5 * d.h * 0.25 * 0.30 && d.A < d.h * 0.25 * 0.30, 'D-box area between the triangle and the rectangle');
  // Rayleigh torsion with a single tip inertia is exact: ω = √(GJ/(L I))
  const I = 2e-4;
  close(rayleighTorsion({ L, GJ, inertias: [{ a: L, I }] }), Math.sqrt(GJ / (L * I)) / (2 * Math.PI), 1e-6, 'torsion mode, tip disc');
});

test('Euler–Bernoulli first mode with a tip mass: exact root vs Rayleigh (upper) and Dunkerley (lower)', () => {
  const mu = 1550 * sec.A;                          // tube mass per metre
  // no tip mass: β = 1.87510
  close(ebTipMassFrequency({ L, EI, mu, M: 0 }), (1.8751040687 ** 2 * Math.sqrt(EI / (mu * L ** 4))) / (2 * Math.PI), 1e-6, 'β₁ = 1.8751');
  // heavy tip mass: ω² → 3EI / ((M + 0.2357 μL) L³)
  const Mh = 10 * mu * L;
  close(ebTipMassFrequency({ L, EI, mu, M: Mh }), Math.sqrt((3 * EI) / ((Mh + 0.2357 * mu * L) * L ** 3)) / (2 * Math.PI), 0.005, 'heavy tip mass limit');
  for (const M of [0, 0.1, 0.4, 1.0]) {
    const exact = ebTipMassFrequency({ L, EI, mu, M });
    const dk = dunkerleyFrequency({ L, EI, mu, M });
    // Rayleigh with the static-deflection shape: beam lumped into 200 masses + the tip mass
    const n = 200;
    const masses = [...Array.from({ length: n }, (_, i) => ({ a: ((i + 0.5) * L) / n, m: (mu * L) / n })), ...(M > 0 ? [{ a: L, m: M }] : [])];
    const ray = rayleighBending({ L, EI, masses });
    assert.ok(dk <= exact * (1 + 1e-9), `Dunkerley ${dk} ≤ exact ${exact} (M ${M})`);
    assert.ok(ray >= exact * (1 - 2e-3), `Rayleigh ${ray} ≥ exact ${exact} (M ${M})`);
    assert.ok(ray <= exact * 1.02, `Rayleigh within 2 % of exact (M ${M}): ${ray} vs ${exact}`);
    assert.ok(dk >= exact * 0.9, `Dunkerley within 10 % (M ${M}): ${dk} vs ${exact}`);
  }
  // variable EI accepted as a function (uniform function = constant)
  const m1 = [{ a: L, m: 0.5 }];
  close(rayleighBending({ L, EI: () => EI, masses: m1 }), rayleighBending({ L, EI, masses: m1 }), 1e-12, 'EI function');
  // single tip mass, massless beam: Rayleigh is exact √(3EI/(M L³))
  close(rayleighBending({ L, EI, masses: m1 }), Math.sqrt((3 * EI) / (0.5 * L ** 3)) / (2 * Math.PI), 1e-4, 'massless beam + tip mass');
});

test('load-case formulas: touchdown factor, Pratt gust, whirl screen, springs in series, flap effectiveness', () => {
  close(landingFactor(), 4.955795653793688, 1e-9, 'n_L = 1 + v²/(2 g s), v 1.5 m/s, s 0.029 m');
  assert.equal(LOADS.vTouch, 1.5);
  const g = prattGust({ WS: 110, a: 5, cbar: 0.28, V: 45, Ude: 5 });
  close(g.mu, 13.0809076883466, 1e-9, 'Pratt μ');
  close(g.Kg, 0.6262584503943213, 1e-9, 'Pratt K_g');
  close(g.n, 4.923011031589428, 1e-9, 'Pratt n');
  const w = whirlScreen(1000, 0.2);
  const o = ASSUMPTIONS.whirl;
  close(w.q, (o.gs * 1000) / (o.C * Math.PI * 0.04 * 0.2), 1e-12, 'q_wf');
  close(whirlScreen(4000, 0.2).V, 2 * w.V, 1e-12, 'V_wf ∝ √K');
  close(seriesK(1000, 3000), 750, 1e-12, 'series springs');
  assert.equal(seriesK(1000, null, Infinity), 1000, 'non-finite entries ignored');
  close(flapEffectiveness(0.25), 0.6, 0.02, 'τ(0.25) ≈ 0.60');
  close(flapEffectiveness(0.5), 0.5 + 1 / Math.PI, 1e-12, 'τ(0.5)');
});

// ---------------------------------------------------------------------------------------------- design-level smoke tests
const mRef = buildVehicle(getPreset('tilt-2p2@ref'));
const refBefore = JSON.stringify({ mass: mRef.mass, cg: mRef.cgDatum, n: mRef.components.length });
const inRef = structuresInputs(mRef);
const rRef = analyzeStructures(mRef, inRef);

test('reference design: label, conditions, re-sizing to MoS ≥ 0, wingFactor = 1, the model is not mutated', () => {
  assert.equal(rRef.label, STRUCTURES_LABEL);
  assert.match(STRUCTURES_LABEL, /PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION \(audit F27\)/);
  assert.equal(JSON.stringify({ mass: mRef.mass, cg: mRef.cgDatum, n: mRef.components.length }), refBefore, 'model unchanged');
  const c = rRef.conditions;
  assert.ok(c.n2 >= 2.5 && c.n2 > 4 && c.n2 < 5.5, `LC2 n ${c.n2}`);
  close(c.VD, 1.25 * inRef.vMaxLevel, 1e-12, 'V_D = 1.25 V_max');
  assert.ok(c.n1 > 1.8 && c.n1 < 2.4, `LC1 n = T/W ${c.n1}`);
  close(c.nL, landingFactor(), 1e-12, 'n_L');
  // every member re-sized to a non-negative margin; the reference wing defines wingFactor = 1
  for (const q of rRef.pieces) assert.ok(q.mosSized >= -1e-9, `${q.id} sized MoS ${q.mosSized}`);
  assert.ok(rRef.summary.minMoSSized >= -1e-9, `min sized MoS ${rRef.summary.minMoSSized}`);
  assert.equal(rRef.summary.wingFactor, 1);
  assert.equal(rRef.tubes.dKg, 0);
  // the front booms fail the LC5b hand load as built (Ø25 × 1 mm with the 1.15 fitting factor) and are stepped up
  const fb = rRef.pieces.find((q) => q.id === 'boom-R (front)');
  assert.equal(fb.govBuilt, 'LC5b');
  assert.ok(fb.mosBuilt < 0 && fb.wallSized > fb.wallBuilt, 'front boom re-sized');
  // frequencies in a sane range and away from the tilt-rotor 1P / 2P band; whirl screen above 1.5 V_D
  assert.ok(rRef.summary.frontF1 > 15 && rRef.summary.frontF1 < 30, `front boom f1 ${rRef.summary.frontF1}`);
  assert.equal(rRef.summary.resonanceFlags, 0);
  assert.equal(rRef.summary.whirlFlags, 0);
  assert.ok(rRef.summary.VwfMin > 1.5 * c.VD);
  // servo-in-series caveat: far lower
  assert.ok(rRef.whirl.every((w) => w.VwfServo < 0.3 * w.Vwf));
  // hinge moments: analytic resolved < plan sum, both positive
  for (const h of rRef.hinge) assert.ok(h.analyticServoNm > 0 && h.analyticServoNm < h.analyticServoPlanNm);
  // harness hook of the reference against itself is zero
  const hh = harnessHook(rRef.harness, rRef.harness, mRef.mass);
  assert.equal(hh.harnessKg, 0);
});

test('a wingtip-tilt design needs a heavier wing (wingFactor > 1) and is whirl-flagged; fixed sizing reproduces itself', () => {
  const m = buildVehicle(getPreset('tilt-2p2@wingtip-tilt'));
  const r = analyzeStructures(m, structuresInputs(m), { ref: rRef });
  assert.ok(r.summary.wingFactor > 1.05, `wingFactor ${r.summary.wingFactor}`);
  assert.ok(r.summary.whirlFlags > 0);
  assert.ok(r.summary.minMoSSized >= -1e-9);
  // the perturbation path (fixed = nominal sizing, no perturbation) reproduces the nominal margins
  const again = analyzeStructures(m, structuresInputs(m), { ref: rRef, fixed: r });
  close(again.summary.minMoSBuilt, r.summary.minMoSBuilt, 1e-9, 'fixed sizing');
  // material perturbation moves margins in the right direction
  const weak = analyzeStructures(m, structuresInputs(m), { ref: rRef, fixed: r, perturb: { material: { wing: 0.8 } } });
  assert.ok(weak.summary.minMoSBuilt < r.summary.minMoSBuilt);
  const soft = analyzeStructures(m, structuresInputs(m), { ref: rRef, fixed: r, perturb: { dboxGJ: 0.5 } });
  assert.ok(soft.summary.tipTwistLC1Deg > 1.9 * r.summary.tipTwistLC1Deg);
});

test('whirl flag: absolute (V_wf < 1.5 V_D) and comparative (V_wf < 0.75 V_wf,ref, PLAN §5.3) criteria', () => {
  // the reference has no comparative flag against itself; an artificially high reference speed triggers it
  for (const w of rRef.whirl) { assert.equal(w.flagAbs, false); assert.equal(w.flagRel, false); assert.equal(w.flag, false); }
  const high = analyzeStructures(mRef, inRef, { ref: rRef, fixed: rRef, refVwf: 2 * rRef.summary.VwfMin });
  assert.ok(high.whirl.every((w) => w.flagRel && !w.flagAbs && w.flag), 'comparative drop flags without the absolute criterion');
  assert.equal(high.summary.whirlFlags, high.whirl.length);
  assert.equal(high.summary.whirlFlagsRel, high.whirl.length);
  assert.equal(high.summary.whirlFlagsAbs, 0);
  const off = analyzeStructures(mRef, inRef, { ref: rRef, fixed: rRef, refVwf: null });
  assert.equal(off.summary.whirlFlags, 0);
});

test('rpm bands: transition and cruise trim rpm beside the pre-registered hover-to-max band (information only)', () => {
  const rb = inRef.rpmBands;
  assert.ok(rb && rb.rotors.length === mRef.rotors.length);
  for (const [i, r] of mRef.rotors.entries()) {
    const b = rb.rotors[i];
    assert.ok(b.transition && b.transition[0] > 0 && b.transition[1] <= inRef.rpmMax[i] + 1, `${r.name} transition ${b.transition}`);
    if (r.tiltServo >= 0) {
      // the tilt rotors run in cruise: lower rpm than hover at the slow end, above the static maximum at V_max (unloaded prop)
      assert.equal(b.stoppedInCruise, false);
      assert.ok(b.cruise[0] < inRef.rpmHover[i] && b.cruise[1] > b.cruise[0], `${r.name} cruise ${b.cruise}`);
    } else {
      assert.equal(b.stoppedInCruise, true, `${r.name} stops in cruise`);
      assert.equal(b.cruise, null);
    }
  }
  // the extended bands never change the pre-registered resonance count
  assert.equal(rRef.summary.resonanceFlags, rRef.modes.filter((q) => q.resonance).length);
  assert.ok(rRef.modes.every((q) => !q.extended || !q.resonance || q.extended.every((h) => !q.resonance.some((x) => h.startsWith(x)))));
});

test('cross-shaft LC1: the slipstream download acts at R/2 from the simply supported ends (F·R/2 at mid-span)', () => {
  const m = buildVehicle(getPreset('tilt-2p2@collective-shaft'));
  const inp = structuresInputs(m);
  const r = analyzeStructures(m, inp, { ref: rRef });
  const sh = r.shaft;
  assert.ok(sh && sh.built.cases.length === 4);
  const tilt = m.rotors.map((q, i) => ({ q, i })).filter(({ q }) => q.tiltServo >= 0);
  const R = Math.min(...tilt.map(({ q }) => q.R));
  const qw = Math.max(...tilt.map(({ i }) => inp.thrustMaxN[i] / (Math.PI * R * R)));
  const chord = m.geometry.parts.find((p) => p.role === 'crossShaft')?.chord;
  close(sh.built.downloadN, 1.2 * chord * R * qw, 1e-9, 'download');
  close(sh.built.downloadArm, R / 2, 1e-9, 'arm');
  // LC1 minus the inertia part scaled from LC5a (same mass distribution, n1 vs 3 g) = F·R/2
  const c = Object.fromEntries(sh.built.cases.map((x) => [x.lc, x]));
  close(c.LC1.M - (c.LC5a.M * r.conditions.n1) / LOADS.transportG, sh.built.downloadN * R / 2, 1e-9, 'LC1 download moment');
  // the Ø16 × 3 roll-wrapped shaft passes strength; wind-up just inside the 0.5° limit (PLAN D2 item 3)
  assert.ok(sh.built.mos > 0);
  assert.ok(sh.built.windupDeg < ASSUMPTIONS.windupMaxDeg && sh.built.windupDeg > 0.45, `wind-up ${sh.built.windupDeg}`);
});

test('rubric: weights sum to 100, reference = 50, 22 weight perturbations', () => {
  assert.equal(RUBRIC.reduce((s, q) => s + q.weight, 0), 100);
  const bom = buildBOM(mRef, rRef);
  const px = rubricProxies(mRef, rRef, bom);
  assert.ok(px.uniqueParts > 10 && px.joints > 0 && px.costEur > 0);
  const scored = scoreRubric({ ref: px, copy: JSON.parse(JSON.stringify(px)) }, 'ref');
  close(scored.ref.total, 50, 1e-12, 'reference total');
  for (const q of RUBRIC) assert.equal(scored.ref.scores[q.key], 5);
  close(scored.copy.total, 50, 1e-12, 'identical proxies score as the reference');
  const ws = rubricWeightSensitivity(scored, 'ref');
  assert.equal(ws.perturbations.length, 22);
  assert.equal(ws.byDesign.copy.verdict, 'tie');
  // criterion 9(c) is the E4 strike-free back-tilt range: the unclipped ref-asbuilt flies to −20° but strikes at −16°
  assert.equal(px.crash.backTiltDeg, 15);
  const mA = buildVehicle(getPreset('tilt-2p2@ref-asbuilt'));
  assert.equal(rubricProxies(mA, rRef, buildBOM(mA, rRef)).crash.backTiltDeg, 15);
});

test('LC6 sim side on both D4 item 11 bases: hinge-referred and bare rated torque, servo counts (a shared servo once)', () => {
  const R = (n, v) => Array.from({ length: n }, () => ({ name: 'tilt-tilt-R', peakHingeNm: v, stallNm: 3.087 }));
  const Lr = (n, v) => Array.from({ length: n }, () => ({ name: 'tilt-tilt-L', peakHingeNm: -v, stallNm: 3.087 }));
  // deciding: the right servo carries one non-physical spike (a group-S-like run); the information basis has none
  const hingeSim = [...R(49, 1.0), { name: 'tilt-tilt-R', peakHingeNm: 100, stallNm: 3.087 }, ...Lr(50, 2.2)];
  const hingeSimInfo = [...R(49, 1.0), ...Lr(50, 2.2)];
  const r = analyzeStructures(mRef, inRef, { hingeSim, hingeSimInfo });
  const hr = r.hinge.find((h) => h.servoName === 'tilt-tilt-R'), hl = r.hinge.find((h) => h.servoName === 'tilt-tilt-L');
  const stall = 3.43 * 0.9, rated = 3.43;
  close(hr.stallNm, stall, 1e-9, 'hinge-referred torque = rated × η 0.9');
  close(hr.ratedNm, rated, 1e-9, 'bare rated torque');
  const qd = quantile([...Array(49).fill(1.0), 100], 0.999);
  close(hr.simPeakNm, qd, 1e-12, 'deciding 99.9th');
  assert.equal(hr.simRuns, 50); assert.equal(hr.simRunsInfo, 49);
  close(hr.simMoS, stall / (1.5 * qd) - 1, 1e-12, 'deciding MoS, hinge-referred');
  close(hr.simMoSRated, rated / (1.5 * qd) - 1, 1e-12, 'deciding MoS, rated');
  close(hr.simPeakInfoNm, 1.0, 1e-12, 'information 99.9th');
  close(hr.simMoSInfo, stall / 1.5 - 1, 1e-12, 'information MoS, hinge-referred');
  close(hr.simMoSInfoRated, rated / 1.5 - 1, 1e-12, 'information MoS, rated');
  // the left servo sits between the two torques: fails hinge-referred, passes rated, on both bases
  close(hl.simPeakNm, 2.2, 1e-12, 'left deciding'); close(hl.simPeakInfoNm, 2.2, 1e-12, 'left information');
  assert.ok(hl.simMoS < 0 && hl.simMoSRated > 0 && hl.simMoSInfo < 0 && hl.simMoSInfoRated > 0);
  const s = r.summary;
  assert.deepEqual(s.servoFails, { servos: 2, deciding: { hingeReferred: 2, rated: 1 }, info: { hingeReferred: 1, rated: 0 } });
  close(s.hingeMinMoS, hr.simMoS, 1e-12, 'governing hinge MoS = deciding basis');
  close(s.hingeMinMoSRated, hr.simMoSRated, 1e-12, 'min rated');
  close(s.hingeMinMoSInfo, hl.simMoSInfo, 1e-12, 'min information');
  close(s.hingeMinMoSInfoRated, hl.simMoSInfoRated, 1e-12, 'min information rated');
  // without flown data the sim fields stay empty and the governing hinge MoS falls back to the analytic one
  assert.equal(rRef.hinge[0].simPeakNm, null); assert.equal(rRef.hinge[0].simPeakInfoNm, null); assert.equal(rRef.hinge[0].simMoSInfo, null);
  assert.deepEqual(rRef.summary.servoFails.info, { hingeReferred: 0, rated: 0 });
  close(rRef.summary.hingeMinMoS, Math.min(...rRef.hinge.map((h) => h.analyticMoS)), 1e-12, 'analytic fallback');
  // the shared servo of collective-shaft is counted once and carries twice the rated torque
  const mc = buildVehicle(getPreset('tilt-2p2@collective-shaft'));
  const rc = analyzeStructures(mc, structuresInputs(mc), { ref: rRef, hingeSim: [{ name: 'tilt-tilt', peakHingeNm: 4.4, stallNm: 6.17 }] });
  assert.ok(rc.hinge.length >= 2 && rc.hinge.every((h) => h.shared));
  assert.equal(rc.summary.servoFails.servos, 1);
  close(rc.hinge[0].ratedNm, 2 * 3.43, 1e-9, 'shared rated');
  assert.equal(rc.summary.servoFails.deciding.hingeReferred, 1); assert.equal(rc.summary.servoFails.deciding.rated, 0);
});

// [fixed data] PLAN D5 items 1–2 on the shipped report (scripts/structures.js --campaign on the E10-fixed campaign):
// every servo margin and bigger-servo answer follows from its 99.9th percentile on both D4 item 11 bases, the two bases
// agree as structures.md states, no group S run sets a deciding value, and manufacturability.json repeats the verdicts.
test('shipped E10-fixed structures.json: both D4 item 11 bases agree and every servo verdict follows from its percentile', (t) => {
  const file = new URL('../docs/placement-study/structures.json', import.meta.url), mfile = new URL('../docs/placement-study/manufacturability.json', import.meta.url);
  if (!fs.existsSync(file) || !fs.existsSync(mfile)) { t.skip('no structures.json'); return; }
  const S = JSON.parse(fs.readFileSync(file, 'utf8')), M = JSON.parse(fs.readFileSync(mfile, 'utf8'));
  const fd = S.hingeBasis?.fixedData, A = S.hingeBasis?.agreement;
  if (!fd || !A) { t.skip('not a run on the E10-fixed campaign'); return; }
  assert.equal(fd.carriedByD5Item1 + fd.flownUnderFixedTag, fd.resultLines);
  assert.ok(fd.carriedByD5Item1 > 0 && fd.flownUnderFixedTag > 0);
  const tol = 2e-4, fos = S.method.factors.fos;   // the JSON keeps 6 significant digits
  let maxAbs = 0, servos = 0;
  const need = { hingeReferred: [], rated: [] };
  for (const id of PLACEMENT_IDS) {
    const sv = S.decision[id].servos;
    for (const q of sv) {
      servos++;
      close(q.stallNm, 0.9 * q.ratedNm, 1e-4, `${id} ${q.servo}: hinge-referred = rated × η 0.9`);
      for (const [pk, mos, mosR, b] of [[q.simPeakNm, q.simMoS, q.simMoSRated, 'deciding'], [q.simPeakInfoNm, q.simMoSInfo, q.simMoSInfoRated, 'info']]) {
        close(1 + mos, q.stallNm / (fos * pk), tol, `${id} ${q.servo} ${b} MoS hinge-referred`);
        close(1 + mosR, q.ratedNm / (fos * pk), tol, `${id} ${q.servo} ${b} MoS rated`);
        assert.equal(q.biggerServo[b].hingeReferred, mos < 0, `${id} ${q.servo} ${b} hinge-referred verdict`);
        assert.equal(q.biggerServo[b].rated, mosR < 0, `${id} ${q.servo} ${b} rated verdict`);
      }
      close(q.ratedNeededSim, (fos * q.simPeakNm * q.ratedNm) / q.stallNm, tol, `${id} ${q.servo} rated needed (hinge-referred check)`);
      close(q.ratedNeededSimRated, fos * q.simPeakNm, tol, `${id} ${q.servo} rated needed (bare rated check)`);
      assert.deepEqual(q.biggerServo.deciding, q.biggerServo.info, `${id} ${q.servo}: same answer on both bases`);
      maxAbs = Math.max(maxAbs, Math.abs(q.simPeakNm - q.simPeakInfoNm));
      // the group S runs stay below both runs that set the deciding percentile
      const h = S.flownLoads.designs[id].hinge.find((x) => x.servo === q.servo), gs = fd.groupSPeaks[id]?.[q.servo];
      assert.ok(h.deciding.drivers.length >= 2 && h.deciding.drivers.every((d) => d.group !== 'S'), `${id} ${q.servo}: no group S driver`);
      if (gs?.maxNm != null) assert.ok(gs.maxNm < Math.min(...h.deciding.drivers.map((d) => d.peakNm)), `${id} ${q.servo}: group S peak below the drivers`);
    }
    for (const k of ['hingeReferred', 'rated']) if (sv.some((q) => q.biggerServo.deciding[k])) need[k].push(id);
    close(M.flown.ratedNeededDecidingNm[id], Math.max(...sv.map((q) => q.ratedNeededSim)), 1e-5, `${id} manufacturability rated needed`);
  }
  assert.equal(A.servos, servos);
  assert.equal(A.sameAnswerEveryServo, true); assert.deepEqual(A.differentAnswer, []); assert.deepEqual(A.groupSInTopTwo, []);
  close(A.maxAbsDiffNm, maxAbs, 1e-3, 'stored max |deciding − without S|');
  assert.ok(maxAbs <= 0.01, `D5 item 2: percentiles within 0.01 N·m (${maxAbs})`);
  // D5 item 2: 9 of 11 against the hinge-referred torque, 7 of 11 against the rated torque, on both bases
  assert.equal(need.hingeReferred.length, 9); assert.equal(need.rated.length, 7);
  assert.deepEqual(PLACEMENT_IDS.filter((id) => !need.hingeReferred.includes(id)), ['canted-lift', 'low-boom']);
  assert.deepEqual(M.flown.biggerTiltServo.deciding, need); assert.deepEqual(M.flown.biggerTiltServo.info, need);
  assert.equal(M.flown.basesAgree, true); assert.equal(M.flown.decidingClass, undefined);
});
