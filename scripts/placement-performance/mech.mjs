// scripts/placement-performance/mech.mjs — mechanism numbers per design for results/performance.md §7: calm 15 °C hover
// trim (rotor thrusts, ideal power, electrical figure of merit, download on booms / body / surfaces), 17 m/s cruise trim
// (energy breakdown, drag budget per item, bus watts per drag watt), mass, inertia and static margin. Trims only, no
// flight. The study's own model (src/analysis/trim.js, performance.js, uncertainty.js) on the frozen registry, plus the two
// exploratory §4.6 composites, run in a temporary tree (lib.mjs compositeTree: the repository code + results/composite/
// registry.patch). One process, about half a minute.
//
//   node scripts/placement-performance/mech.mjs [--ids ref,swap-pusher,...] [--out FILE] [--table] [--root DIR]
//
// Without --out it prints a one-line summary per design (stderr); --table prints the full hover / cruise / budget /
// inertia tables. generate.mjs calls runMechanisms() itself, so no intermediate file is committed.
import fs from 'node:fs';
import { argValue, studyPaths, compositeTree, isMain } from './lib.mjs';

export const MECH_IDS = Object.freeze(['ref', 'wingtip-tilt', 'wide-booms', 'long-front-arm', 'short-pods', 'underslung-lift', 'canted-lift', 'low-boom', 'swap-pusher', 'tailboom-bars', 'collective-shaft',
  'ref-asbuilt', 'outer-wing-tilt', 'wide-booms-cs110', 'short-pods-16x10', 'prop-18x11-x070', 'canted-lift-5', 'canted-lift-8', 'canted-lift-12', 'swap-pusher-b', 'cx-swap-under', 'cx-short-under', 'ref+swirl', 'wingtip-tilt+swirl', 'outer-wing-tilt+swirl']);

/** Mechanism numbers of `ids` ('<placement>' or '<placement>+swirl') computed with the code of the tree at treeUrl(rel). */
export async function runMechanisms(treeUrl, ids = MECH_IDS, log = () => {}) {
  const { getPreset } = await import(treeUrl('src/vehicle/presets.js'));
  const { buildVehicle } = await import(treeUrl('src/vehicle/builder.js'));
  const TR = await import(treeUrl('src/analysis/trim.js'));
  const PF = await import(treeUrl('src/analysis/performance.js'));
  const UN = await import(treeUrl('src/analysis/uncertainty.js'));
  const out = {};
  const r1 = (x, d = 2) => (Number.isFinite(x) ? +x.toFixed(d) : null);
  for (const id0 of ids) {
    const swirl = id0.endsWith('+swirl'), id = id0.replace('+swirl', '');
    const p = getPreset(`tilt-2p2@${id}`);
    if (swirl) p.aero = { ...(p.aero || {}), slipstreamSwirl: true };
    const m = buildVehicle(p);
    const ctx = TR.makeTrimContext(m, {});
    const W = m.mass * 9.80665;
    const o = { id: id0, mass: r1(m.mass, 4), cgX: r1(m.cgDatum[0], 4), inertia: m.inertia.map((row) => row.map((x) => r1(x, 4))), sm: r1(100 * (m.derived.staticMargin ?? m.derived.staticMarginEst), 2) };
    // ---- hover
    const h = TR.trimHover(ctx);
    const { ev } = TR.evaluateTrim(ctx, h);
    const Fr = [0, 0, 0], Fs = [0, 0, 0];
    ev.rotors.forEach((r) => { for (let k = 0; k < 3; k++) Fr[k] += r.F[k]; });
    ev.surfaces.forEach((s) => { for (let k = 0; k < 3; k++) Fs[k] += s.F[k]; });
    const gF = ev.gear?.F || [0, 0, 0];
    const Fb = [0, 1, 2].map((k) => ev.Fbody[k] - Fr[k] - Fs[k] - gF[k]);
    const he = PF.hoverEfficiency(m, ctx, h);
    const rot = m.rotors.map((r, i) => ({ name: r.name, role: r.role, x: r1(r.hub[0], 3), y: r1(r.hub[1], 3), z: r1(r.hub[2], 3), D: r1(2 * r.R, 3), T: r1(ev.rotors[i].T, 2), axisZ: r1(ev.rotors[i].axis ? ev.rotors[i].axis[2] : NaN, 4), Fz: r1(ev.rotors[i].F[2], 2), Pbus: r1(ev.rotors[i].Pbus, 1), Pmech: r1(ev.rotors[i].Pmech, 1), rpm: r1(ev.rotors[i].Omega * 60 / (2 * Math.PI), 0) }));
    const sumT = rot.reduce((a, r) => a + r.T, 0);
    o.hover = {
      feasible: h.feasible, PbusW: r1(h.Pbus, 2), PmechW: r1(ev.rotors.reduce((a, r) => a + r.Pmech, 0), 2), idealW: r1(he.idealW, 2), FMel: r1(he.FM, 4), DL: r1(he.diskLoadingNm2, 2), diskArea: r1(he.diskAreaM2, 4),
      W: r1(W, 3), sumT: r1(sumT, 3), rotorFz: r1(-Fr[2], 3), thrustOverW: r1(sumT / W, 4), downloadSurfN: r1(Fs[2], 3), downloadBodyN: r1(Fb[2], 3), downloadPct: r1(100 * (Fs[2] + Fb[2]) / W, 3),
      theta: r1((h.theta ?? 0) * 180 / Math.PI, 3), rotors: rot,
      surfDownBy: Object.fromEntries(Object.entries(ev.surfaces.reduce((acc, s) => { acc[s.group] = (acc[s.group] || 0) + s.F[2]; return acc; }, {})).map(([k, v]) => [k, r1(v, 3)])),
    };
    // ---- cruise at the design speed
    const V = m.control?.cruiseSpeed ?? 17;
    const tr = TR.fwTrim(ctx, V);
    if (tr && tr.feasible) {
      const bd = PF.trimEnergyBreakdown(ctx, tr);
      o.cruise = {
        V, PbusW: r1(bd.PbusW, 2), avionicsW: bd.avionicsW, elecLossW: r1(bd.elecLossW, 2), PmechW: r1(bd.PmechW, 2), usefulW: r1(bd.rotorUsefulW, 2), rotorLossW: r1(bd.rotorLossW, 2), rotorInducedW: r1(bd.rotorInducedW, 2),
        rotorProfileOtherW: r1(bd.rotorProfileOtherW, 2), dragW: Object.fromEntries(Object.entries(bd.dragW).map(([k, v]) => [k, r1(v, 2)])), airframeDragW: r1(bd.airframeDragW, 2),
        wingIndLocalW: r1(bd.wingInducedLocalW, 2), wingIndTrefftzW: r1(bd.wingInducedTrefftzW, 2), wingLiftShare: r1(bd.wingLiftShare, 4), propEff: r1(bd.propulsiveEff, 4), theta: r1(tr.theta * 180 / Math.PI, 3),
        rotors: bd.rotors.map((r, i) => ({ name: m.rotors[i].name, T: r1(r.T, 2), PbusW: r1(r.PbusW, 1), PmechW: r1(r.PmechW, 1), usefulW: r1(r.usefulW, 1), propEff: r1(r.propEff, 3), J: r1(r.J, 3), rpm: r1(r.rpm, 0) })),
        surfaceDeg: tr.surfaceDeg ?? null,
      };
      try {
        const db = UN.cruiseDragBudget(p, {}, { V, removal: false });
        if (db && db.rows) { const agg = {}; for (const r of db.rows) { const k = r.group === 'body' ? (r.kind + ((r.name || '').startsWith('hub') ? ' (hub)' : '')) : r.group + ':' + (r.kind || r.name); const a = agg[k] || (agg[k] = { n: 0, CdAeqCm2: 0, dragPowerW: 0, busW: 0 }); a.n++; a.CdAeqCm2 += (r.CdAeq ?? 0) * 1e4; a.dragPowerW += r.dragPowerW ?? 0; a.busW += r.busW ?? 0; } o.cruise.budget = Object.fromEntries(Object.entries(agg).map(([k, a]) => [k, { n: a.n, CdAeqCm2: r1(a.CdAeqCm2, 2), dragPowerW: r1(a.dragPowerW, 2), busW: r1(a.busW, 2) }])); }
        if (db) o.cruise.busPerDragW = r1(db.busPerDragW, 4);
      } catch (e) { o.cruise.budgetError = String(e.message); }
    } else o.cruise = { feasible: false };
    out[id0] = o;
    log(`${id0}: hover ${o.hover.PbusW} W (download ${o.hover.downloadPct} %), cruise ${o.cruise.PbusW} W\n`);
  }
  return out;
}

/** The full mechanism tables (hover, cruise, drag budget, inertia) as text lines. */
export function mechanismTables(M) {
  const r = M.ref, L = [];
  const f = (x, d = 1) => (x == null ? '—' : (+x).toFixed(d));
  const pct = (a, b) => (100 * (a / b - 1));
  L.push('HOVER: id | mass | dm% | Pbus | dP% | Pmech | ideal | FMel | DL | sumT/W | download% | front T share | 1.5*dm/m');
  for (const [id, o] of Object.entries(M)) {
    const h = o.hover;
    const front = h.rotors.filter((x) => x.x > 0).reduce((a, x) => a + x.T, 0);
    L.push([id.padEnd(22), f(o.mass, 3), f(pct(o.mass, r.mass), 2), f(h.PbusW), f(pct(h.PbusW, r.hover.PbusW), 2), f(h.PmechW), f(h.idealW), f(h.FMel, 4), f(h.DL), f(h.thrustOverW, 4), f(h.downloadPct, 2), f(100 * front / h.sumT, 1), f(1.5 * pct(o.mass, r.mass), 2), 'rpmF', h.rotors.map((x) => x.rpm).join('/'), 'Pbus', h.rotors.map((x) => x.Pbus).join('/')].join(' | '));
  }
  L.push('', 'CRUISE: id | Pbus | dP% | elecLoss | Pmech | useful | rotLoss | rotInd | propEff | wing | htail | fin | body | airframe | wingIndLocal | wingLift | theta');
  for (const [id, o] of Object.entries(M)) {
    const c = o.cruise; if (!c.PbusW) { L.push(`${id} infeasible`); continue; }
    L.push([id.padEnd(22), f(c.PbusW), f(pct(c.PbusW, r.cruise.PbusW), 2), f(c.elecLossW), f(c.PmechW), f(c.usefulW), f(c.rotorLossW), f(c.rotorInducedW), f(c.propEff, 4), f(c.dragW.wing), f(c.dragW.htail ?? c.dragW.tail), f(c.dragW.fin), f(c.dragW.body), f(c.airframeDragW), f(c.wingIndLocalW), f(c.wingLiftShare, 4), f(c.theta, 2), JSON.stringify(c.dragW)].join(' | '));
  }
  L.push('', 'BUDGET (bus W by kind):');
  const kinds = new Set(); for (const o of Object.values(M)) for (const k of Object.keys(o.cruise.budget || {})) kinds.add(k);
  for (const [id, o] of Object.entries(M)) { const b = o.cruise.budget || {}; L.push(`${id.padEnd(22)} ${[...kinds].map((k) => `${k}=${b[k] ? f(b[k].busW, 2) + '(' + f(b[k].CdAeqCm2, 1) + ')' : '-'}`).join(' ')}`); }
  L.push('', 'INERTIA diag:'); for (const [id, o] of Object.entries(M)) L.push(`${id.padEnd(22)} ${o.inertia.map((row, i) => f(row[i], 3)).join(' ')} SM ${o.sm} cgX ${o.cgX}`);
  return L;
}

if (isMain(import.meta.url)) {
  const argv = process.argv.slice(2), P = studyPaths(argv);
  const ids = argValue(argv, '--ids') ? argValue(argv, '--ids').split(',') : MECH_IDS;
  const tree = compositeTree(P.root, P.composite);
  try {
    const M = await runMechanisms(tree.url, ids, (s) => process.stderr.write(s));
    const out = argValue(argv, '--out');
    if (out) fs.writeFileSync(out, JSON.stringify(M, null, 1));
    if (argv.includes('--table')) console.log(mechanismTables(M).join('\n'));
  } finally { tree.remove(); }
}
