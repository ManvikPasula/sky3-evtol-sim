// Parameter deltas of every placement design against the study reference (docs/placement-study/PLAN.md §3.1 review aid).
//   node scripts/placement-deltas.js [ids|all] [--vs-preset] [--json out.json]
// Default: the 11 primary designs vs tilt-2p2@ref (the study reference: the current tilt-2p2 preset + the study-wide
// settings). --vs-preset diffs against the raw tilt-2p2 preset instead (shows the study-wide settings too). Angles (cant,
// tilt.min / max, hover / cruise) are printed in degrees. The propeller object is summarised by its name. Builds nothing.
import fs from 'node:fs';
import { getPreset } from '../src/vehicle/presets.js';
import { PLACEMENTS, PLACEMENT_IDS, PLACEMENT_SENSITIVITY_IDS } from '../src/vehicle/placements.js';

const args = process.argv.slice(2);
const flag = (n) => { const i = args.indexOf(`--${n}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : null; };
const sel = args.find((a, i) => !a.startsWith('--') && !(i > 0 && args[i - 1] === '--json'));
const ids = !sel ? PLACEMENT_IDS.filter((id) => id !== 'ref') : sel === 'all' ? [...PLACEMENT_IDS, ...PLACEMENT_SENSITIVITY_IDS].filter((id) => id !== 'ref') : sel.split(',');
const DEG = Math.PI / 180;
const ANGLE = /(\.cant|\.tilt\.(min|max|hover|cruise))$/;
function leaves(o, pre = '', out = {}) {
  for (const [k, v] of Object.entries(o ?? {})) {
    const key = pre ? `${pre}.${k}` : k;
    if (key.endsWith('.prop') && v && typeof v === 'object') { out[`${key}.name`] = v.name ?? `${v.D}x${v.pitch}`; continue; }
    if (v && typeof v === 'object' && !Array.isArray(v)) leaves(v, key, out); else out[key] = v;
  }
  return out;
}
const show = (k, v) => (typeof v === 'number' ? (ANGLE.test(k) ? `${+(v / DEG).toFixed(4)}°` : `${+v.toPrecision(6)}`) : JSON.stringify(v));
const base = leaves(flag('vs-preset') ? getPreset('tilt-2p2') : getPreset('tilt-2p2@ref'));
const all = {};
for (const id of ids) {
  const e = PLACEMENTS[id];
  if (!e) { console.log(`${id}: unknown placement`); continue; }
  const got = leaves(getPreset(`tilt-2p2@${id}`));
  const rows = [];
  for (const k of [...new Set([...Object.keys(base), ...Object.keys(got)])].sort()) {
    if (k === 'placement') continue;
    if (JSON.stringify(base[k]) !== JSON.stringify(got[k])) rows.push([k, base[k], got[k]]);
  }
  all[id] = Object.fromEntries(rows.map(([k, a, b]) => [k, { ref: a ?? null, design: b ?? null }]));
  console.log(`\n${id} — ${e.name} [${e.criterion}${e.kind === 'sensitivity' ? `, sensitivity of ${e.of}` : ''}] (${rows.length} changed)`);
  for (const [k, a, b] of rows) console.log(`  ${k.padEnd(42)} ${(a === undefined ? '(absent)' : show(k, a)).padStart(16)}  →  ${b === undefined ? '(absent)' : show(k, b)}`);
}
if (flag('json')) fs.writeFileSync(flag('json'), JSON.stringify(all, null, 2));
