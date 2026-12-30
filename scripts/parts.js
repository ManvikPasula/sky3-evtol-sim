// CAD parts pipeline CLI (src/vehicle/parts.js).
//
//   node scripts/parts.js export [preset] [--out vehicle.drone-com.json] [--origin x,y,z]
//       the built vehicle's mass items as a drone-com document (open it in the CG calculator, drag / optimise parts,
//       save, and import the result back)
//   node scripts/parts.js report [preset] <parts.json> [--replace battery,payload|*] [--origin x,y,z] [--json]
//       what importing the parts file does to the vehicle: mass, CG (datum, mm), inertia, moving assemblies, sensor
//       mounts, the parts added and the generated items removed, and a static-margin / hover-trim check (the numbers
//       come from massReport in src/analysis/suggest.js, which the browser app shares)
//   node scripts/parts.js params [preset] <parts.json> [--replace …] --out params.json
//       write a full vehicle params file with the parts embedded (load it in the browser app's design import)
//
// [preset] is any preset id, including placement designs (tilt-2p2@<placement>); default tilt-2p2. An unknown id is an
// error. With a single positional argument after report / params, a name ending in .json (or an existing file) is the
// parts file.
//
// Parts files: drone-com JSON (Fusion 360 → fusion/ExportDroneCOM in the drone-com repo, or saved from the drone-com
// app) or 'sky3-parts' JSON (already in sim units). Other tools take the same file: px4-sitl.js run --parts,
// run-mission.js --parts.
import fs from 'node:fs';
import { getPreset, PRESETS } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { exportDroneCom } from '../src/vehicle/parts.js';
import { massReport } from '../src/analysis/suggest.js';
import { loadPartsFile } from './lib/partsFile.js';

const args = process.argv.slice(2);
const VALUE_FLAGS = new Set(['--out', '--replace', '--origin']);
const flag = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (VALUE_FLAGS.has(`--${name}`) ? args[i + 1] : true) : def; };
const pos = args.filter((a, i) => !a.startsWith('--') && !(i > 0 && VALUE_FLAGS.has(args[i - 1])));
const cmd = pos[0];
const looksLikeFile = (a) => /\.json$/i.test(a) || (fs.existsSync(a) && fs.statSync(a).isFile());
let preset = 'tilt-2p2', file;
if (cmd === 'export') preset = pos[1] || preset;
else if (pos.length >= 3) { preset = pos[1]; file = pos[2]; }
else if (pos[1]) { if (looksLikeFile(pos[1])) file = pos[1]; else preset = pos[1]; }
try { getPreset(preset); } catch (e) { console.error(e.message); process.exit(2); }
const origin = flag('origin', null) ? flag('origin').split(',').map(Number) : undefined;
if (origin && (origin.length !== 3 || !origin.every(Number.isFinite))) { console.error(`--origin needs x,y,z in mm (got '${flag('origin')}')`); process.exit(2); }
const replace = flag('replace', null) ? flag('replace').split(',').map((s) => s.trim()).filter(Boolean) : undefined;

void PRESETS;
const mm = (v) => v.map((x) => (x * 1000).toFixed(1)).join(', ');

function usage() {
  console.log('usage: node scripts/parts.js export|report|params [preset] [parts.json] [--out f] [--replace g1,g2|*] [--origin x,y,z]');
  process.exit(2);
}

if (cmd === 'export') {
  const model = buildVehicle(getPreset(preset));
  const doc = exportDroneCom(model, { origin, name: model.name });
  const out = flag('out', `${preset}.drone-com.json`);
  fs.writeFileSync(out, JSON.stringify(doc, null, 2));
  console.log(`wrote ${out}: ${doc.components.length} parts, ${model.mass.toFixed(3)} kg, CG (drone-com mm) ${model.cgDatum.map((v, i) => (i ? -v : v) * 1000 + (origin ? origin[i] : 0)).map((v) => v.toFixed(1)).join(', ')}`);
} else if (cmd === 'report' || cmd === 'params') {
  if (!file) usage();
  const base = getPreset(preset);
  const parts = loadPartsFile(file, { origin, replaceGroups: replace });
  const m0 = buildVehicle(base);
  const m1 = buildVehicle({ ...base, parts });
  if (cmd === 'params') {
    const out = flag('out', null);
    if (!out) usage();
    fs.writeFileSync(out, JSON.stringify({ ...base, parts }, null, 2));
    console.log(`wrote ${out} (${preset} + ${parts.items.length} CAD parts, replace [${parts.replaceGroups.join(', ')}])`);
    process.exit(0);
  }
  const r0 = massReport(m0), r1 = massReport(m1);
  // the report's before / after block (field names and order kept for --json consumers)
  const brief = (r) => ({ mass: r.mass, cgDatum: r.cgDatum, inertia: r.inertia, staticMargin: r.staticMargin, cgPercentMAC: r.cgPercentMAC, TW: r.TW, hoverShares: r.hoverShares });
  const removed = m0.components.filter((c) => !m1.components.some((d) => d.name === c.name && !d.cad));
  const rep = {
    preset, file, replaceGroups: parts.replaceGroups,
    added: parts.items.map((it) => ({ name: it.name, role: it.role, group: it.group, massKg: it.mass, posDatumMm: it.pos.map((v) => v * 1000) })),
    removed: removed.map((c) => ({ name: c.name, group: c.group, massKg: c.mass })),
    before: brief(r0),
    after: brief(r1),
    assemblies: m1.assemblies.map((a) => ({ name: a.name, mass: a.mass, parts: a.components })),
    sensorMounts: r1.sensorMounts,
  };
  if (flag('json', false)) { console.log(JSON.stringify(rep, null, 2)); process.exit(0); }
  console.log(`${preset} + ${file}  (replace: ${parts.replaceGroups.length ? parts.replaceGroups.join(', ') : 'none'})`);
  console.log(`  added ${rep.added.length}: ${rep.added.map((a) => `${a.name} [${a.role}] ${(a.massKg * 1000).toFixed(0)} g`).join('; ')}`);
  if (rep.removed.length) console.log(`  removed ${rep.removed.length}: ${rep.removed.map((c) => `${c.name} ${(c.massKg * 1000).toFixed(0)} g`).join('; ')}`);
  console.log(`  mass   ${r0.mass.toFixed(3)} → ${r1.mass.toFixed(3)} kg (${((r1.mass - r0.mass) * 1000).toFixed(0)} g)`);
  console.log(`  CG     [${mm(r0.cg)}] → [${mm(r1.cg)}] mm (datum, FRD)`);
  const J = (I) => [I[0][0], I[1][1], I[2][2]].map((v) => v.toFixed(4)).join(', ');
  console.log(`  Jxx,yy,zz ${J(r0.inertia)} → ${J(r1.inertia)} kg·m²`);
  console.log(`  CG ${r0.cgMacPct.toFixed(1)} → ${r1.cgMacPct.toFixed(1)} % MAC, static margin ${(100 * r0.staticMargin).toFixed(1)} → ${(100 * r1.staticMargin).toFixed(1)} % MAC, T/W ${r0.TW.toFixed(2)} → ${r1.TW.toFixed(2)}`);
  if (Array.isArray(m1.derived.hoverShares)) console.log(`  hover thrust per rotor [${r0.hoverThrustPerRotor.map((v) => v.toFixed(3)).join(', ')}] → [${r1.hoverThrustPerRotor.map((v) => v.toFixed(3)).join(', ')}]`);
  if (!r1.cgWithinWing) console.log('  warning: CG outside the wing root chord band');
  if (rep.assemblies.length) console.log(`  tilt assemblies: ${rep.assemblies.map((a) => `${a.name} ${(a.mass * 1000).toFixed(0)} g`).join('; ')}`);
  const sm = Object.entries(rep.sensorMounts);
  if (sm.length) console.log(`  sensor mounts from CAD (body, about CG): ${sm.map(([k, v]) => `${k} [${mm(v)}] mm`).join('; ')}`);
  if (r1.packaging && !r1.packaging.ok) console.log(`  warning: packaging: ${r1.packaging.issues.join('; ')}`);
  // the CAD battery sets mass, CG, geometry and thermal properties only: the electrical pack (cells, capacity) stays the
  // preset's, so flag a mismatch the user may want to fix in the preset's battery parameters
  const genBatt = m0.components.filter((c) => c.group === 'battery').reduce((s, c) => s + c.mass, 0);
  const cadBatt = parts.items.filter((it) => it.role === 'battery').reduce((s, it) => s + it.mass, 0);
  const battReplaced = parts.replaceGroups.includes('*') || parts.replaceGroups.includes('battery');
  if (battReplaced && !cadBatt) console.log(`  warning: the battery group is replaced but the parts file has no battery (removed ${(genBatt * 1000).toFixed(0)} g); the electrical pack is unchanged`);
  else if (cadBatt && Math.abs(cadBatt - genBatt) > 0.05 * genBatt) console.log(`  note: CAD battery ${(cadBatt * 1000).toFixed(0)} g vs the preset's pack ${(genBatt * 1000).toFixed(0)} g; the simulated cells and capacity are still the preset's (battery.series / parallel / cell)`);
} else usage();
