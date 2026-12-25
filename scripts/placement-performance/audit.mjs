// scripts/placement-performance/audit.mjs — sanity audit of the placement campaign for results/performance.md §1
// (read-only; no run is flown): line / key / error counts, expected against flown specs, common-random-number pairing,
// status per design and group, prop-strike exposure (F7 clip check), physically implausible values (the E10 swirl-on
// runs separately), load flags, and the reference against the updated three-design campaign
// (docs/campaign-updated/results.jsonl). A few seconds.
//
//   node scripts/placement-performance/audit.mjs [--out FILE] [--root DIR]
//
// generate.mjs calls runAudit() itself, so no intermediate file is committed. The model code (campaign expansion and
// keys) is the root's own: --root DIR audits another checkout with its code.
import fs from 'node:fs';
import path from 'node:path';
import { argValue, studyPaths, readJSON, readJSONL, campaignResults, moduleUrl, isMain } from './lib.mjs';

/** The audit object of the campaign under root. */
export async function runAudit(root) {
  const C = await import(moduleUrl(root, 'src/analysis/campaign.js'));
  const { stableStringify, canonicalVariant, canonicalEnv } = C;
  const { loadRoles } = await import(moduleUrl(root, 'scripts/campaign.js'));
  const sh = (d) => String(d).replace('tilt-2p2@', '');
  const L = campaignResults(root);
  const A = {};
  // 1. lines, keys, errors
  const keys = new Map(); let dup = 0;
  for (const l of L) { if (keys.has(l.key)) dup++; keys.set(l.key, l); }
  A.lines = L.length; A.duplicateKeys = dup; A.errorLines = L.filter((l) => l.error).length;
  A.statusCounts = {}; for (const l of L) A.statusCounts[l.status ?? (l.method === 'trim' ? 'trim' : 'none')] = (A.statusCounts[l.status ?? (l.method === 'trim' ? 'trim' : 'none')] || 0) + 1;
  A.flownLines = L.filter((l) => l.method === 'flown').length; A.trimLines = L.filter((l) => l.method === 'trim').length;
  // 2. expected specs
  const S = readJSON(path.join(root, 'docs', 'placement-study', 'campaign', 'summary.json'));
  const { roles, servoRoles } = await loadRoles([...new Set([...C.PLACEMENT_DESIGNS, ...C.PLACEMENT_SENSITIVITY_DESIGNS])]);
  const ctx = C.makePlacementContext({ cuts: [], versionTag: S.version, roles, servoRoles });
  const uniq = C.expandPlacement(ctx), byG = C.expandPlacementByGroup(ctx);
  const exp = new Set(uniq.map((s) => s.key));
  A.expectedUnique = uniq.length; A.missing = uniq.filter((s) => !keys.has(s.key)).map((s) => `${s.group} ${sh(s.design)} ${s.scenario}`);
  A.extraLines = L.filter((l) => !exp.has(l.key)).map((l) => `${l.group} ${sh(l.design)} ${l.scenario}`);
  A.versionTag = S.version;
  // group x design counts (per-group lists)
  A.groupDesignCounts = {}; for (const s of byG) { const g = (A.groupDesignCounts[s.group] ||= {}); g[sh(s.design)] = (g[sh(s.design)] || 0) + 1; }
  // 3. CRN pairing
  const ref = C.PLACEMENT_REF_DESIGN; const groups = [...new Set(byG.map((s) => s.group))]; const designs = [...new Set(byG.map((s) => s.design))];
  const pairSetIssues = []; let specMismatch = 0, pairsChecked = 0; const seedSets = {};
  for (const g of groups.filter((x) => x !== 'S')) {
    const pk = (d) => new Map(byG.filter((s) => s.group === g && s.design === d).map((s) => [C.placementPairKey(s), s]));
    const R = pk(ref);
    for (const d of designs) {
      if (d === ref) continue; const Vm = pk(d); if (!Vm.size) continue;
      const onlyV = [...Vm.keys()].filter((k) => !R.has(k)), onlyR = [...R.keys()].filter((k) => !Vm.has(k));
      if (onlyV.length || onlyR.length) pairSetIssues.push({ group: g, design: sh(d), onlyVariant: onlyV.length, onlyRef: onlyR.length });
      const strip = (s) => JSON.stringify({ env: s.env, seed: s.seed, mission: s.mission, sensors: s.sensors, maxTime: s.maxTime, variant: s.variant, faults: (s.faults || []).map((f) => ({ ...f, servo: undefined, index: undefined, rotor: undefined })) });
      for (const [k, s] of Vm) { const r = R.get(k); if (!r) continue; pairsChecked++; if (strip(s) !== strip(r)) specMismatch++; }
    }
    seedSets[g] = [...new Set(byG.filter((s) => s.group === g && s.method === 'flown').map((s) => s.seed))].sort((a, b) => a - b);
  }
  A.crn = { pairsChecked, specMismatch, pairSetIssues, seedsAsFlown: seedSets };
  // 4. status per design x group (flown)
  const F = L.filter((l) => l.method === 'flown');
  const ST = ['pass', 'mission-fail', 'invalid-model-domain', 'operational-limit-violation', 'solver-nonconvergence', 'numerical-failure'];
  A.status = {};
  for (const l of F) { const d = (A.status[sh(l.design)] ||= {}); const g = (d[l.group] ||= Object.fromEntries(ST.map((s) => [s, 0]))); g[l.status] = (g[l.status] || 0) + 1; }
  A.limitViolationKinds = {}; for (const l of F) for (const v of l.limitViolations || []) { const k = typeof v === 'string' ? v : v.kind || v.id || JSON.stringify(v); const d = (A.limitViolationKinds[sh(l.design)] ||= {}); d[`${l.group}:${k}`] = (d[`${l.group}:${k}`] || 0) + 1; }
  A.domainKinds = {}; for (const l of F) for (const r of l.metrics.reasons || []) if (r.category === 'model-domain') A.domainKinds[r.name] = (A.domainKinds[r.name] || 0) + 1;
  // G7 battery floor details
  A.g7BattFloor = F.filter((l) => l.group === 'G7' && (l.limitViolations || []).some((v) => String(v).includes('batt'))).map((l) => ({ design: sh(l.design), scenario: l.scenario, seed: l.seed, env: l.envLabel }));
  // 5. strike exposure
  A.strike = {};
  for (const l of F) {
    const d = sh(l.design); const o = (A.strike[d] ||= { runs: 0, withLog: 0, exposureRuns: 0, contactRuns: 0, minTiltDeg: null, timeBeyondStrikeS: 0, byGroup: {} });
    o.runs++; const ps = l.metrics.limitExposure?.propStrike; if (!ps) continue; o.withLog++;
    for (const x of ps.servos || []) if (Number.isFinite(x.minDeg)) o.minTiltDeg = o.minTiltDeg == null ? x.minDeg : Math.min(o.minTiltDeg, x.minDeg);
    if ((ps.timeBeyondStrikeS || 0) > 0) { o.exposureRuns++; o.timeBeyondStrikeS += ps.timeBeyondStrikeS; const g = l.tags?.base ?? l.group; o.byGroup[g] = (o.byGroup[g] || 0) + 1; }
    if ((ps.timeBeyondContactS || 0) > 0) o.contactRuns++;
  }
  for (const o of Object.values(A.strike)) { o.timeBeyondStrikeS = +o.timeBeyondStrikeS.toFixed(1); if (o.minTiltDeg != null) o.minTiltDeg = +o.minTiltDeg.toFixed(2); }
  // 6. implausible values
  const imp = { nonFinite: 0, negativeOrHugeWh: 0, loadOver10gRuns: [], swirlOn: { runs: 0, over10g: 0, maxStepG: 0, maxCtrlG: 0, maxAttDeg: 0, outcomes: {} }, primaryAttOver90NotCrashed: [] };
  for (const l of F) {
    const m = l.metrics;
    for (const k of ['totalWh', 'simTime', 'maxLoadG', 'maxAttitudeDeg']) if (m[k] != null && !Number.isFinite(m[k])) imp.nonFinite++;
    if (m.totalWh != null && (m.totalWh < 0 || m.totalWh > 400)) imp.negativeOrHugeWh++;
    const swirl = l.modelForm && l.modelForm['aero.slipstreamSwirl'] === true;
    const gs = Math.max(m.maxLoadG ?? 0, m.maxLoadGStep ?? 0);
    if (swirl) { const s = imp.swirlOn; s.runs++; if (gs > 10) s.over10g++; s.maxStepG = Math.max(s.maxStepG, m.maxLoadGStep ?? 0); s.maxCtrlG = Math.max(s.maxCtrlG, m.maxLoadG ?? 0); s.maxAttDeg = Math.max(s.maxAttDeg, m.maxAttitudeDeg ?? 0); s.outcomes[`${l.outcome}/${l.status}`] = (s.outcomes[`${l.outcome}/${l.status}`] || 0) + 1; }
    else if (gs > 10) imp.loadOver10gRuns.push(`${l.group} ${sh(l.design)} ${l.scenario} s${l.seed}: ${gs.toFixed(1)} g ${l.outcome}`);
    if (l.group !== 'S' && m.maxAttitudeDeg > 90 && !m.crashed) imp.primaryAttOver90NotCrashed.push(`${l.group} ${sh(l.design)} ${l.scenario} s${l.seed}: ${m.maxAttitudeDeg.toFixed(0)}° ${l.outcome}`);
  }
  for (const k of ['maxStepG', 'maxCtrlG']) imp.swirlOn[k] = +imp.swirlOn[k].toFixed(2);
  imp.swirlOn.maxAttDeg = +imp.swirlOn.maxAttDeg.toFixed(1);
  imp.swirlOn.pass = imp.swirlOn.outcomes['safe landing/pass'] || 0;
  A.implausible = imp;
  // load (> 2.5 g) violations in primary groups
  A.loadViolations = {};
  for (const l of F) { if (l.group === 'S' || !(l.limitViolations || []).includes('load')) continue; const d = (A.loadViolations[sh(l.design)] ||= {}); d[l.group] = (d[l.group] || 0) + 1; }
  A.swapPusherLoad = F.filter((l) => sh(l.design) === 'swap-pusher' && ['G9', 'G14'].includes(l.group) && (l.limitViolations || []).includes('load')).map((l) => ({ group: l.group, scenario: l.scenario, seed: l.seed, env: l.envLabel, g: +(l.metrics.maxLoadG ?? NaN).toFixed(2), outcome: l.outcome }));
  // 7. ref vs three-design tilt-2p2
  const P = L.filter((l) => l.design === 'tilt-2p2@ref');
  const T = readJSONL(path.join(root, 'docs', 'campaign-updated', 'results.jsonl')).filter((l) => l.design === 'tilt-2p2');
  const kf = (s) => stableStringify({ variant: canonicalVariant(s.variant), method: s.method, trim: s.trim ?? null, env: s.env ? canonicalEnv(s.env) : null, mission: s.mission ?? null, seed: s.seed ?? 0, sensors: s.sensors ?? null, faults: s.faults?.length ? s.faults : null, plant: s.plant ?? null, steady: !!s.steady, modelForm: s.modelForm ?? undefined, initial: s.initial ?? undefined });
  const tm = new Map(); for (const t of T) tm.set(kf(t), t);
  const pairs = []; for (const p of P) { const t = tm.get(kf(p)); if (t) pairs.push([p, t]); }
  const cmp = (k, ps) => { const d = ps.map(([p, t]) => [p.metrics[k], t.metrics[k]]).filter(([a, b]) => Number.isFinite(a) && Number.isFinite(b) && b !== 0); if (!d.length) return null; const r = d.map(([a, b]) => 100 * (a - b) / b); return { n: d.length, pctMean: +(r.reduce((s, x) => s + x, 0) / r.length).toFixed(2), pctMin: +Math.min(...r).toFixed(2), pctMax: +Math.max(...r).toFixed(2) }; };
  const trims = pairs.filter(([p]) => p.method === 'trim'), fl = pairs.filter(([p]) => p.method === 'flown');
  A.refVsThreeDesign = { refLines: P.length, threeDesignLines: T.length, matched: pairs.length, matchedTrim: trims.length, matchedFlown: fl.length, trim: {}, flown: {} };
  for (const k of ['mtow', 'hoverW', 'cruiseW', 'tw', 'twBalanced', 'enduranceMin', 'missionEnergyWh', 'staticMarginPct', 'vStall']) A.refVsThreeDesign.trim[k] = cmp(k, trims);
  for (const k of ['totalWh', 'hoverW']) A.refVsThreeDesign.flown[k] = cmp(k, fl.filter(([p, t]) => p.outcome === 'safe landing' && t.outcome === 'safe landing'));
  A.refVsThreeDesign.statusAgree = fl.filter(([p, t]) => p.status === t.status).length;
  A.refVsThreeDesign.outcomeAgree = fl.filter(([p, t]) => p.outcome === t.outcome).length;
  A.refVsThreeDesign.passByGroup = {};
  for (const [p, t] of fl) { const g = (A.refVsThreeDesign.passByGroup[p.group] ||= { n: 0, refPass: 0, threePass: 0, refMission: 0, threeMission: 0 }); g.n++; if (p.status === 'pass') g.refPass++; if (t.status === 'pass') g.threePass++; if (p.missionPass) g.refMission++; if (t.missionPass) g.threeMission++; }
  let mt = Infinity, ex3 = 0; for (const [, t] of fl) { const ps2 = t.metrics.limitExposure?.propStrike; if (ps2) { for (const x of ps2.servos || []) mt = Math.min(mt, x.minDeg); if (ps2.timeBeyondStrikeS > 0) ex3++; } }
  A.refVsThreeDesign.threeDesignMinTiltDeg = Number.isFinite(mt) ? +mt.toFixed(2) : null; A.refVsThreeDesign.threeDesignExposureRuns = ex3;
  return A;
}

if (isMain(import.meta.url)) {
  const argv = process.argv.slice(2), P = studyPaths(argv);
  const A = await runAudit(P.root);
  const out = argValue(argv, '--out');
  if (out) fs.writeFileSync(out, JSON.stringify(A, null, 1));
  console.log(JSON.stringify({ lines: A.lines, dup: A.duplicateKeys, err: A.errorLines, expected: A.expectedUnique, missing: A.missing.length, extra: A.extraLines, crn: { ...A.crn, seedsAsFlown: undefined }, strike: A.strike, imp: { ...A.implausible, primaryAttOver90NotCrashed: A.implausible.primaryAttOver90NotCrashed.length }, refvs: A.refVsThreeDesign, load: A.loadViolations, domain: A.domainKinds }, null, 0).slice(0, 6000));
}
