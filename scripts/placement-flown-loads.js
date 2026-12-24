// FLOWN LOADS vs the E11 structural limit cases (placement study, PLAN.md §5.1 / §5.3 / D-E11-12).
// PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27): flown loads come from the simulator, not from hardware.
//
//   node scripts/placement-flown-loads.js [--results F [--final]] [--partial [--cache DIR]] [--structures F] [--out DIR] [--expected N] [--no-write]
//
// Compares, per design, what the campaign flew with what docs/placement-study/structures.json assumed:
//   - tilt-servo (and any other logged servo) peak hinge moments: per-run peaks → n, median, 99th, 99.9th percentile (the
//     §5.1 LC6 sim basis), max; against the servo stall torque with FoS 1.5 (SKY3-003) and the E11 analytic hinge moments;
//   - airborne peak load factor (metrics.maxLoadG = max of |f|/g, n_z and −n_z without gear contact) against LC1 (T/W)
//     and LC2 (n = max(2.5, Pratt));
//   - touchdown: the worst per-run sink rate → n = 1 + v²/(2 g s_eff) (the E11 LC3 formula) against n_L at 1.5 m/s;
//   - gust groups (G8 wind envelope, G9 hover gust hold, G10 turbulence): peak load factor against the LC2 gust factor;
//   - tilt-servo angle extremes (limitExposure.propStrike) against the disc-contact angle of the E11 open-risk sweep;
//   - G5 cruise speeds flown against the trim V_max level behind V_D;
//   - rotor speeds per phase: NOT logged by the campaign metrics (hoverSteady / cruiseSteady carry the rpm ripple only),
//     so the modes stay compared with the trim rpm bands of structures.json (structures.md §6) and this tool says so.
// Inputs: the final campaign results (default docs/placement-study/campaign/results.jsonl, one resultLine per line; a
// JSON array also works) or, with --partial, the run cache (.campaign-cache/placement/<key>.json: {key, fields, group,
// scenario, wallS, metrics}), read only. Writes docs/placement-study/results/flown-loads.md / .json only from the final
// results; a --partial run must name --out (or --no-write) and is labelled "partial: tooling test, no conclusions".

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { landingFactor, quantile, LOADS, FACTORS, STRUCTURES_LABEL } from '../src/analysis/structures.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const DEFAULT_RESULTS = 'docs/placement-study/campaign/results.jsonl';
const DEFAULT_CACHE = '.campaign-cache/placement';
const DEFAULT_STRUCTURES = 'docs/placement-study/structures.json';
const FINAL_OUT = 'docs/placement-study/results';
export const GUST_GROUPS = Object.freeze(['G8', 'G9', 'G10']);
// The load basis is the primary campaign groups. The sensitivity group S (ref-asbuilt cases, E10 swirl-on model form,
// pusher-wake loss, …) is reported separately: its model-form runs are not the designs as built (pre-flight tooling
// choice; the swirl-on runs were seen, in a data-quality check of the partial cache, to carry non-physical hinge peaks).
export const EXCLUDED_GROUPS = Object.freeze(['S']);

// ---------------------------------------------------------------------------------------------- input
/** Placement id of a design string ('tilt-2p2@wide-booms' → 'wide-booms', 'tilt-2p2' → 'ref'). */
export const placementOf = (d) => { const s = String(d ?? ''); return s.includes('@') ? s.split('@')[1] : s === 'tilt-2p2' ? 'ref' : s; };

/** One run record from a results line (resultLine) or a cache record ({key, fields, group, scenario, metrics}). */
export function normalizeRecord(o) {
  if (!o || typeof o !== 'object') return null;
  const f = o.fields || o;
  const design = f.design ?? o.design;
  if (design == null) return null;
  return {
    key: o.key ?? null, group: o.group ?? null, scenario: o.scenario ?? null, design, id: placementOf(design),
    method: f.method ?? o.method ?? null, mission: f.mission ?? null, env: f.env ?? null, faults: f.faults ?? null, seed: f.seed ?? null,
    metrics: o.metrics ?? null, source: o.fields ? 'cache' : 'results',
  };
}

/** Records from a results file (JSONL, or a JSON array / object with .results). */
export function readResults(file) {
  const txt = fs.readFileSync(file, 'utf8').trim();
  if (!txt) return [];
  let rows;
  try { const j = JSON.parse(txt); rows = Array.isArray(j) ? j : Array.isArray(j.results) ? j.results : [j]; }
  catch { rows = txt.split('\n').filter((l) => l.trim()).map((l) => JSON.parse(l)); }
  return rows.map(normalizeRecord).filter(Boolean);
}

/** Records from the run cache directory (read only; unreadable or partial files are skipped and counted). */
export function readCache(dir) {
  const out = [];
  let skipped = 0;
  for (const f of fs.readdirSync(dir)) {
    if (!f.endsWith('.json')) continue;
    try { const r = normalizeRecord(JSON.parse(fs.readFileSync(path.join(dir, f), 'utf8'))); if (r) out.push(r); else skipped++; } catch { skipped++; }
  }
  out.skipped = skipped;
  return out;
}

/**
 * Per-run tilt-servo hinge peaks per placement id for the E11 LC6 sim basis (scripts/structures.js --campaign):
 * flown runs with metrics.servoLoads, the excluded groups left out. Returns { samples: {id: [{name, peakHingeNm,
 * stallNm}]}, runs, excludedRuns }.
 */
export function campaignHingeSamples(records, ids, { excludeGroups = EXCLUDED_GROUPS } = {}) {
  const ex = new Set(excludeGroups), samples = {};
  let runs = 0, excludedRuns = 0;
  for (const r of records) {
    if (!r || r.method !== 'flown' || !Array.isArray(r.metrics?.servoLoads) || (ids && !ids.includes(r.id))) continue;
    if (ex.has(r.group)) { excludedRuns++; continue; }
    runs++;
    for (const s of r.metrics.servoLoads) (samples[r.id] ||= []).push({ name: s.name, peakHingeNm: s.peakHingeNm, stallNm: s.stallNm });
  }
  return { samples, runs, excludedRuns };
}

// ---------------------------------------------------------------------------------------------- statistics
const fin = (x) => (Number.isFinite(x) ? x : null);
export function stats(values) {
  const v = values.filter(Number.isFinite);
  if (!v.length) return { n: 0, median: null, q99: null, q999: null, max: null, mean: null };
  return { n: v.length, median: quantile(v, 0.5), q99: quantile(v, 0.99), q999: quantile(v, 0.999), max: Math.max(...v), mean: v.reduce((a, b) => a + b, 0) / v.length };
}

// ---------------------------------------------------------------------------------------------- analysis
/**
 * Flown loads against the E11 limit cases. records: normalizeRecord() output (any method; only flown runs with metrics
 * count). S: structures.json (or null). Returns plain JSON.
 */
export function analyzeFlownLoads(records, S, opts = {}) {
  const exclude = new Set(opts.excludeGroups ?? EXCLUDED_GROUPS);
  const flownAll = records.filter((r) => r.method === 'flown' && r.metrics);
  const flown = flownAll.filter((r) => !exclude.has(r.group));
  // the excluded groups: counts and how many servo peaks exceed the stall torque (data-quality check), nothing else
  const excluded = {};
  for (const r of flownAll.filter((q) => exclude.has(q.group))) {
    const e = (excluded[r.id] ||= { runs: 0, servoPeaksAboveStall: 0, byScenario: {} });
    e.runs++;
    const above = (r.metrics.servoLoads || []).filter((q) => Number.isFinite(q.peakHingeNm) && q.stallNm > 0 && Math.abs(q.peakHingeNm) > q.stallNm).length;
    e.servoPeaksAboveStall += above;
    if (above) { const k = String(r.scenario ?? '—').split(':')[0]; e.byScenario[k] = (e.byScenario[k] || 0) + above; }
  }
  const ids = [...new Set(flown.map((r) => r.id))];
  const order = S?.designs ? Object.keys(S.designs) : [];
  ids.sort((a, b) => ((order.indexOf(a) + 1 || 999) - (order.indexOf(b) + 1 || 999)) || a.localeCompare(b));
  const designs = {};
  for (const id of ids) {
    const runs = flown.filter((r) => r.id === id);
    const ok = runs.filter((r) => !r.metrics.crashed);
    const Sd = S?.designs?.[id] ?? null;
    const cond = Sd?.result?.conditions ?? null;
    const byGroup = {};
    for (const r of runs) { const g = (byGroup[r.group ?? '—'] ||= { runs: 0, crashed: 0, withServoLoads: 0 }); g.runs++; if (r.metrics.crashed) g.crashed++; if (Array.isArray(r.metrics.servoLoads) && r.metrics.servoLoads.length) g.withServoLoads++; }

    // hinge moments per servo
    const names = [...new Set(runs.flatMap((r) => (r.metrics.servoLoads || []).map((s) => s.name)))];
    // PLAN §5.1 LC6 wording is "over all flown runs": the same statistic with the excluded groups kept, side by side
    const runsInclExcluded = flownAll.filter((r) => r.id === id);
    const hinge = names.map((name) => {
      const rows = runs.map((r) => ({ r, s: (r.metrics.servoLoads || []).find((q) => q.name === name) })).filter((q) => q.s);
      const all = stats(rows.map((q) => Math.abs(q.s.peakHingeNm)));
      const inclExcluded = stats(runsInclExcluded.map((r) => (r.metrics.servoLoads || []).find((q) => q.name === name)).filter(Boolean).map((q) => Math.abs(q.peakHingeNm)));
      const noCrash = stats(rows.filter((q) => !q.r.metrics.crashed).map((q) => Math.abs(q.s.peakHingeNm)));
      const stall = fin(rows.map((q) => q.s.stallNm).find(Number.isFinite));
      const e11 = (Sd?.result?.hinge || []).find((h) => h.servoName === name) || null;
      const worstRun = rows.reduce((a, q) => (!a || Math.abs(q.s.peakHingeNm) > Math.abs(a.s.peakHingeNm) ? q : a), null);
      return {
        servo: name, stallNm: stall, all, noCrash,
        staticPeak: stats(rows.map((q) => Math.abs(q.s.peakStaticNm))),
        mosQ999: stall != null && all.q999 ? stall / (FACTORS.fos * all.q999) - 1 : null,
        mosQ999NoCrash: stall != null && noCrash.q999 ? stall / (FACTORS.fos * noCrash.q999) - 1 : null,
        inclExcluded, mosQ999InclExcluded: stall != null && inclExcluded.q999 ? stall / (FACTORS.fos * inclExcluded.q999) - 1 : null,
        timeSaturatedS: rows.reduce((a, q) => a + (q.s.timeSaturatedS || 0), 0), timeOverloadS: rows.reduce((a, q) => a + (q.s.timeOverloadS || 0), 0),
        runsSaturated: rows.filter((q) => q.s.timeSaturatedS > 0).length, runsOverload: rows.filter((q) => q.s.timeOverloadS > 0).length,
        worst: worstRun ? { key: worstRun.r.key, group: worstRun.r.group, scenario: worstRun.r.scenario, crashed: !!worstRun.r.metrics.crashed } : null,
        e11: e11 ? { analyticNm: e11.analyticServoNm, analyticPlanNm: e11.analyticServoPlanNm, preCampaignSimNm: e11.simPeakNm, preCampaignRuns: e11.simRuns } : null,
        q999OverAnalytic: e11 && all.q999 != null ? all.q999 / e11.analyticServoNm : null,
      };
    });

    // airborne load factor
    const lf = stats(runs.map((r) => r.metrics.maxLoadG));
    const lfOk = stats(ok.map((r) => r.metrics.maxLoadG));
    const lfStep = stats(runs.map((r) => r.metrics.maxLoadGStep));
    const loadFactor = {
      all: lf, noCrash: lfOk, physicsStep: lfStep, n1: cond?.n1 ?? null, n2: cond?.n2 ?? null, nGustC: cond?.nGustC ?? null,
      maxOverN2: cond?.n2 && lfOk.max != null ? lfOk.max / cond.n2 : null,
      runsAboveN2: cond?.n2 ? ok.filter((r) => r.metrics.maxLoadG > cond.n2).length : null,
      runsAbove25: ok.filter((r) => r.metrics.maxLoadG > 2.5).length,
    };

    // touchdown
    const vz = ok.map((r) => Math.abs(r.metrics.tdWorstVz)).filter(Number.isFinite);
    const sv = stats(vz);
    const touchdown = {
      sinkRate: sv, nAtMax: sv.max != null ? landingFactor(sv.max) : null, nAtQ999: sv.q999 != null ? landingFactor(sv.q999) : null, nL: cond?.nL ?? landingFactor(),
      vDesign: LOADS.vTouch, runsAboveVDesign: vz.filter((v) => v > LOADS.vTouch).length, crashedRuns: runs.length - ok.length,
      worstSpeed: stats(ok.map((r) => r.metrics.tdWorstSpeed)),
    };

    // gust groups
    const gusts = Object.fromEntries(GUST_GROUPS.map((g) => {
      const gr = ok.filter((r) => r.group === g);
      const s = stats(gr.map((r) => r.metrics.maxLoadG));
      return [g, { runs: gr.length, loadFactor: s, overNGustC: cond?.nGustC && s.max != null ? s.max / cond.nGustC : null, holdErrorMaxM: stats(gr.map((r) => r.metrics.gustTrueMaxM)).max }];
    }));

    // tilt angles vs contact
    const tilt = {};
    for (const r of runs) for (const s of r.metrics.limitExposure?.propStrike?.servos || []) {
      const t = (tilt[s.name] ||= { minDeg: Infinity, maxDeg: -Infinity, timeBeyondStrikeS: 0, timeBeyondContactS: 0, runsBeyondContact: 0, runs: 0 });
      t.runs++;
      if (Number.isFinite(s.minDeg)) t.minDeg = Math.min(t.minDeg, s.minDeg);
      if (Number.isFinite(s.maxDeg)) t.maxDeg = Math.max(t.maxDeg, s.maxDeg);
      t.timeBeyondStrikeS += s.timeBeyondStrikeS || 0; t.timeBeyondContactS += s.timeBeyondContactS || 0; if (s.timeBeyondContactS > 0) t.runsBeyondContact++;
    }
    const contact = S?.openRisks?.tiltStrike?.[id]?.contactBackDeg ?? null;
    for (const t of Object.values(tilt)) { if (!Number.isFinite(t.minDeg)) t.minDeg = null; if (!Number.isFinite(t.maxDeg)) t.maxDeg = null; t.contactBackDeg = contact; t.marginToContactDeg = contact != null && t.minDeg != null ? t.minDeg - contact : null; }

    // G5 cruise speeds
    const g5 = ok.filter((r) => r.group === 'G5' && r.metrics.finished);
    const speeds = g5.map((r) => r.mission?.opts?.cruiseSpeed).filter(Number.isFinite);
    const cruise = { g5Runs: g5.length, maxCruiseSpeedFlown: speeds.length ? Math.max(...speeds) : null, vMaxLevelTrim: cond?.vMaxLevel ?? null, VD: cond?.VD ?? null };

    // phases: dwell in the transitions (rotor speeds are not logged)
    const phases = { frontDurS: stats(ok.map((r) => r.metrics.frontDur)), backDurS: stats(ok.map((r) => r.metrics.backDur)), maxRollDeg: stats(runs.map((r) => r.metrics.attitude?.maxRollDeg)).max, maxPitchDeg: stats(runs.map((r) => r.metrics.attitude?.maxPitchDeg)).max };
    const rpmLogged = runs.some((r) => (r.metrics.phases || []).some((p) => Array.isArray(p.rpm) || Number.isFinite(p.rpmMean)));

    designs[id] = {
      runs: runs.length, crashed: runs.length - ok.length, byGroup, hinge, loadFactor, touchdown, gusts, tilt, cruise, phases,
      rotorSpeeds: { loggedPerPhase: rpmLogged, trimBands: Sd?.inputs?.rpmBands ?? null, note: rpmLogged ? 'per-phase rpm present in the metrics' : 'not logged by the campaign metrics (hoverSteady / cruiseSteady carry the rpm ripple only): modes are compared with the trim rpm bands (structures.md §6)' },
      modes: (Sd?.result?.modes || []).filter((q) => q.member !== 'wing').map((q) => ({ member: q.member, kind: q.kind, f: q.f, resonance: q.resonance, extended: q.extended ?? null })),
    };
  }
  const groups = {};
  for (const r of flown) groups[r.group ?? '—'] = (groups[r.group ?? '—'] || 0) + 1;
  return {
    label: STRUCTURES_LABEL, partial: !!opts.partial, source: opts.source ?? null, structuresVersion: S?.version ?? null,
    coverage: { records: records.length, flown: flown.length, flownAll: flownAll.length, withMetrics: flown.length, withServoLoads: flown.filter((r) => (r.metrics.servoLoads || []).length).length, designs: ids.length, groups, excludedGroups: [...exclude], excludedRuns: flownAll.length - flown.length, skipped: records.skipped ?? 0, expected: opts.expected ?? null },
    designs, excluded,
  };
}

// ---------------------------------------------------------------------------------------------- markdown
export function renderFlownLoadsMd(R) {
  const f = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : (+x).toFixed(d));
  const sgn = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`);
  const table = (h, rows) => [`| ${h.join(' | ')} |`, `| ${h.map(() => '---').join(' | ')} |`, ...rows.map((r) => `| ${r.join(' | ')} |`)].join('\n');
  const name = (id) => (id === 'ref' ? 'ref' : `\`${id}\``);
  const ids = Object.keys(R.designs);
  const L = [];
  L.push('# Placement study: flown loads against the E11 structural limit cases', '');
  L.push(`> **${R.label}.** Simulator loads, not hardware loads.${R.partial ? ' **PARTIAL DATA: tooling test only. No conclusions may be drawn from these numbers and none may be quoted.**' : ''}`, '');
  L.push(`Source: ${R.source ?? '—'}. structures.json ${R.structuresVersion ?? '—'}. Coverage: ${R.coverage.flown} flown runs with metrics in the load basis (${R.coverage.withServoLoads} with servo loads) of ${R.coverage.records} records${R.coverage.expected ? ` (campaign plan ${R.coverage.expected})` : ''}, ${R.coverage.designs} designs; by group ${Object.entries(R.coverage.groups).sort().map(([g, n]) => `${g} ${n}`).join(', ')}${R.coverage.skipped ? `; ${R.coverage.skipped} unreadable files skipped` : ''}. Excluded from the basis: group ${R.coverage.excludedGroups.join(', ')} (${R.coverage.excludedRuns} runs: sensitivities incl. model-form changes, reported in §5 only).`, '');
  L.push('## 1. Tilt-servo hinge moments (LC6 sim basis, SKY3-003 FoS 1.5)', '');
  L.push(table(['design', 'servo', 'runs', 'median / 99th / 99.9th / max N·m', '99.9th without crashed runs', 'available N·m (sim servo model)', 'MoS at the 99.9th', `99.9th / MoS with ${R.coverage.excludedGroups.join(', ') || 'no'} group kept (§5.1 "all flown runs")`, 'E11 analytic resolved / plan sum N·m', '99.9th ÷ analytic', 'pre-campaign sim N·m (runs)', 'runs saturated / overloaded'],
    ids.flatMap((id) => R.designs[id].hinge.map((h) => [name(id), h.servo, h.all.n, `${f(h.all.median)} / ${f(h.all.q99)} / ${f(h.all.q999)} / ${f(h.all.max)}`, f(h.noCrash.q999), f(h.stallNm), sgn(h.mosQ999), h.inclExcluded ? `${f(h.inclExcluded.q999)} / ${sgn(h.mosQ999InclExcluded)} (${h.inclExcluded.n})` : '—', h.e11 ? `${f(h.e11.analyticNm)} / ${f(h.e11.analyticPlanNm)}` : '—', f(h.q999OverAnalytic), h.e11 ? `${f(h.e11.preCampaignSimNm)} (${h.e11.preCampaignRuns})` : '—', `${h.runsSaturated} / ${h.runsOverload}`]))));
  L.push('', `Available = the rated torque referred to the hinge through the linkage of the sim servo model (3.43 → 3.09 N·m; structures.md §8, D-E11-16). The load basis leaves out group ${R.coverage.excludedGroups.join(', ') || '—'} (sensitivity model-form runs); PLAN §5.1 says "over all flown runs", so the column with the group kept is the plan's literal basis and the exclusion needs a dated deviation before it is used for SKY3-003.`, '');
  L.push('To re-run E11 on the campaign hinge moments: `node scripts/structures.js --campaign <results file>` (same 99.9th percentile, same exclusion).', '');
  L.push('## 2. Airborne load factor and touchdown', '');
  L.push(table(['design', 'runs (crashed)', 'max |f|/g, n_z: 99th / 99.9th / max (no crash)', 'LC1 n (T/W)', 'LC2 n', 'max ÷ LC2', 'runs > LC2 / > 2.5 g', 'worst sink m/s: 99.9th / max', 'n at the max sink', 'n_L (1.5 m/s)', 'runs > 1.5 m/s'],
    ids.map((id) => { const d = R.designs[id], l = d.loadFactor, t = d.touchdown; return [name(id), `${d.runs} (${d.crashed})`, `${f(l.noCrash.q99)} / ${f(l.noCrash.q999)} / ${f(l.noCrash.max)}`, f(l.n1), f(l.n2), f(l.maxOverN2), `${l.runsAboveN2 ?? '—'} / ${l.runsAbove25}`, `${f(t.sinkRate.q999)} / ${f(t.sinkRate.max)}`, f(t.nAtMax), f(t.nL), t.runsAboveVDesign]; })));
  L.push('');
  L.push('## 3. Gust groups', '');
  L.push(table(['design', ...GUST_GROUPS.map((g) => `${g}: runs, max n (÷ LC2 gust n at V_C)`)], ids.map((id) => [name(id), ...GUST_GROUPS.map((g) => { const q = R.designs[id].gusts[g]; return q.runs ? `${q.runs}, ${f(q.loadFactor.max)} (${f(q.overNGustC)})` : '—'; })])));
  L.push('');
  L.push('## 4. Tilt angles flown against disc contact, cruise speeds, rotor speeds', '');
  L.push(table(['design', 'tilt servo', 'min / max flown °', 'contact ° (E11 sweep)', 'margin °', 'runs beyond contact', 'G5 max cruise flown m/s (trim V_max; V_D)'],
    ids.flatMap((id) => { const d = R.designs[id]; const t = Object.entries(d.tilt); return (t.length ? t : [['—', null]]).map(([n, q]) => [name(id), n, q ? `${f(q.minDeg, 1)} / ${f(q.maxDeg, 1)}` : '—', q ? f(q.contactBackDeg, 2) : '—', q ? f(q.marginToContactDeg, 2) : '—', q ? q.runsBeyondContact : '—', `${f(d.cruise.maxCruiseSpeedFlown, 1)} (${f(d.cruise.vMaxLevelTrim, 1)}; ${f(d.cruise.VD, 1)})`]); })));
  L.push('');
  const logged = ids.some((id) => R.designs[id].rotorSpeeds.loggedPerPhase);
  L.push(`**Rotor speeds per phase:** ${logged ? 'present in the metrics.' : 'not logged by the campaign metrics (the steady hover / cruise windows carry the rpm ripple only). The member modes therefore stay compared with the trim rpm bands of structures.json (structures.md §6: hover to maximum, transition, cruise); the flown transition durations below give the dwell in the transition rpm range.'}`, '');
  L.push(table(['design', 'front / back transition s (median; max)', 'max roll / pitch ° (attitude, not rate)', 'member modes flagged (pre-registered band) / near transition-cruise rpm'],
    ids.map((id) => { const d = R.designs[id], p = d.phases; const fl = d.modes.filter((q) => q.resonance).map((q) => `${q.member} ${q.kind} ${f(q.f, 1)} Hz`).join('; ') || 'none'; const ex = d.modes.filter((q) => q.extended).length; return [name(id), `${f(p.frontDurS.median, 1)} / ${f(p.backDurS.median, 1)}; ${f(p.frontDurS.max, 1)} / ${f(p.backDurS.max, 1)}`, `${f(p.maxRollDeg, 1)} / ${f(p.maxPitchDeg, 1)}`, `${fl} / ${ex}`]; })));
  L.push('', 'Body rates are not logged either, so the 2 rad/s body-rate assumption behind the gyroscopic hinge moment and the cross-shaft wind-up (structures.md §8, §9) is not checked by the campaign.', '');
  const ex = Object.entries(R.excluded || {});
  if (ex.length) {
    L.push(`## 5. Excluded groups (${R.coverage.excludedGroups.join(', ')}): data-quality check only`, '');
    L.push(table(['design', 'runs', 'servo peaks above stall', 'by scenario'], ex.map(([id, e]) => [name(id), e.runs, e.servoPeaksAboveStall, Object.entries(e.byScenario).map(([k, n]) => `${k} ${n}`).join('; ') || '—'])));
    L.push('', 'A hinge peak above the stall torque in a calm, fault-free sensitivity run points to the model form of that run (e.g. the E10 swirl path), not to the design; these runs are left out of the LC6 basis (a pre-flight tooling choice to be recorded as a deviation; §1 also gives the 99.9th percentile with them kept).', '');
  }
  return L.join('\n');
}

// ---------------------------------------------------------------------------------------------- CLI
function main(argv) {
  const arg = (k) => { const i = argv.indexOf(k); return i >= 0 ? argv[i + 1] : null; };
  const has = (k) => argv.includes(k);
  const partial = has('--partial');
  const S = (() => { const p = path.resolve(ROOT, arg('--structures') ?? DEFAULT_STRUCTURES); try { return JSON.parse(fs.readFileSync(p, 'utf8')); } catch { return null; } })();
  let records, source;
  const resultsFile = path.resolve(ROOT, arg('--results') ?? DEFAULT_RESULTS);
  if (partial) {
    const dir = path.resolve(ROOT, arg('--cache') ?? DEFAULT_CACHE);
    records = readCache(dir); source = `run cache ${path.relative(ROOT, dir) || dir} (partial, read only)`;
  } else {
    if (!fs.existsSync(resultsFile)) { console.error(`no results file ${resultsFile} (use --partial for the run cache)`); process.exit(2); }
    records = readResults(resultsFile); source = path.relative(ROOT, resultsFile) || resultsFile;
  }
  // final = the campaign's own results file (or --final for a copy of it); anything else is labelled partial
  const isFinal = !partial && (resultsFile === path.resolve(ROOT, DEFAULT_RESULTS) || has('--final'));
  const R = analyzeFlownLoads(records, S, { partial: !isFinal, source, expected: arg('--expected') ? +arg('--expected') : null });
  const c = R.coverage;
  console.log(`flown-loads: ${c.flown} flown runs with metrics (${c.withServoLoads} with servo loads) of ${c.records} records, ${c.designs} designs; groups ${Object.entries(c.groups).sort().map(([g, n]) => `${g} ${n}`).join(', ')}${c.skipped ? `; skipped ${c.skipped}` : ''}`);
  if (has('--no-write')) return R;
  const outArg = arg('--out');
  if (!outArg && !isFinal) { console.error('a --partial or --results run writes only with --out DIR (the default output is reserved for the final campaign results)'); process.exit(2); }
  const outDir = path.resolve(ROOT, outArg ?? FINAL_OUT);
  if (R.partial && path.relative(path.resolve(ROOT, FINAL_OUT), outDir) === '') { console.error('refusing to write partial results into the final output directory'); process.exit(2); }
  fs.mkdirSync(outDir, { recursive: true });
  fs.writeFileSync(path.join(outDir, 'flown-loads.json'), JSON.stringify({ generated: new Date().toISOString(), command: `node scripts/placement-flown-loads.js ${argv.join(' ')}`.trim(), ...R }, (k, v) => (typeof v === 'number' ? (Number.isInteger(v) ? v : +v.toPrecision(6)) : v), 1));
  fs.writeFileSync(path.join(outDir, 'flown-loads.md'), renderFlownLoadsMd(R));
  console.log(`wrote ${path.join(outDir, 'flown-loads.md')} and .json`);
  return R;
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) main(process.argv.slice(2));
