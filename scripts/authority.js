// Control-authority and open-loop stability screening (physics audit docs/PHYSICS_AUDIT.md F16, "static trim is not
// stabilisability"). Analysis only: nothing in src/ is changed by running it.
//
//   node scripts/authority.js [--designs all|main|id,id,...] [--dv 1] [--no-td] [--no-rate] [--out docs/verification]
//        [--no-write] [--json FILE]
//
// For every design (default: all presets; 'main' = tilt-2p2, quadplane, tailsitter-quad):
//   • hover trims: nominal (15 °C, SOC 0.6), +15 % MTOW, cold pack (−10 °C, SOC 0.2);
//   • the front-transition corridor along the design's own schedule every --dv m/s (default 1) from 0 to the
//     conversion speed, then airplane-mode points up to the cruise speed, and cruise at 0.9 / 1.0 / 1.2 Vc;
//   • at every trim: attainable roll / pitch / yaw moment margins (both signs) with real actuator and pack limits, as
//     angular acceleration and as a fraction of the stated requirement (stabilisation floor + gust), the collective
//     margin, a linear and a rate-limited (0.15 s) cross-check;
//   • open-loop linearisation about hover and cruise trims (modes, derivatives, ∂M/∂u sources) and a time-domain check
//     of the linear model against the nonlinear plant (--no-td skips it).
// Method, requirement derivation and approximations: header of src/analysis/authority.js.
//
// Output: docs/verification/control-authority.json (raw results + provenance) and the generated part of
// docs/verification/control-authority.md (between the GENERATED markers; hand-written text around them is kept).
// Cost: ≈ 2–8 s per design on one core (no workers: the machine is shared).
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import { execSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { designAuthority, authorityMarkdown, AUTHORITY_REQUIREMENTS } from '../src/analysis/authority.js';
import { codeHash } from './validate.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const MAIN = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];

function parseArgs(argv) {
  const a = { designs: 'all', dv: 1, td: true, rate: true, out: path.join(ROOT, 'docs', 'verification'), write: true, json: null };
  for (let i = 0; i < argv.length; i++) {
    const k = argv[i];
    const next = () => { if (i + 1 >= argv.length) throw new Error(`${k} needs a value`); return argv[++i]; };
    if (k === '--designs') a.designs = next();
    else if (k === '--dv') a.dv = Number(next());
    else if (k === '--no-td') a.td = false;
    else if (k === '--no-rate') a.rate = false;
    else if (k === '--out') a.out = path.resolve(next());
    else if (k === '--no-write') a.write = false;
    else if (k === '--json') a.json = path.resolve(next());
    else if (k === '-h' || k === '--help') { console.log(fs.readFileSync(fileURLToPath(import.meta.url), 'utf8').split('\nimport ')[0]); process.exit(0); }
    else throw new Error(`unknown argument ${k}`);
  }
  if (!(a.dv > 0)) throw new Error('--dv must be > 0');
  return a;
}

function designList(spec) {
  if (spec === 'all') return PRESETS.map((p) => p.id);
  if (spec === 'main') return MAIN.slice();
  return spec.split(',').map((x) => x.trim()).filter(Boolean);
}

function provenance(argv) {
  const sh = (c) => { try { return execSync(c, { cwd: ROOT, stdio: ['ignore', 'pipe', 'ignore'] }).toString().trim(); } catch { return null; } };
  const dirty = sh('git status --porcelain -- src scripts');
  return { commit: sh('git rev-parse HEAD'), dirtySrc: dirty ? dirty.split('\n').length : 0, codeHash: codeHash(['scripts/authority.js']).hash, node: process.version, date: new Date().toISOString(), cpus: os.cpus().length,
    command: `node scripts/authority.js ${argv.join(' ')}`.trim() };
}

function printSummary(d) {
  const pts = d.points;
  const ins = pts.filter((p) => !p.noTrim && p.trim.feasible && p.fraction.minAll < 1).length;
  const lim = pts.filter((p) => !p.noTrim && p.trim.feasible && p.fraction.minAll >= 1 && p.fraction.minAll < AUTHORITY_REQUIREMENTS.limited).length;
  const feas = pts.filter((p) => p.trim && p.trim.feasible).length;
  const hov = pts.find((p) => /^hover nominal/.test(p.label));
  const worst = pts.filter((p) => !p.noTrim).reduce((a, b) => (!a || b.fraction.minAll < a.fraction.minAll ? b : a), null);
  console.log(`${d.id.padEnd(16)} ${String(pts.length).padStart(3)} points, ${feas} trim-feasible: ${ins} insufficient, ${lim} limited; `
    + `hover fraction ${hov && !hov.noTrim ? hov.fraction.min.map((x) => x.toFixed(2)).join('/') : '—'}, collective ${hov && !hov.noTrim ? hov.collective.g.toFixed(2) : '—'} g; `
    + `worst ${worst ? `${worst.fraction.axis} ${worst.fraction.minAll.toFixed(2)} @ ${worst.label}` : '—'}; ${d.wallS.toFixed(1)} s`);
}

function writeMarkdown(file, body) {
  const B = '<!-- BEGIN GENERATED (scripts/authority.js) -->', E = '<!-- END GENERATED -->';
  const gen = `${B}\n${body}${E}\n`;
  let text = gen;
  if (fs.existsSync(file)) {
    const old = fs.readFileSync(file, 'utf8');
    const i = old.indexOf(B), j = old.indexOf(E);
    if (i >= 0 && j > i) text = old.slice(0, i) + gen + old.slice(j + E.length).replace(/^\n/, '');
  }
  fs.writeFileSync(file, text);
}

function main() {
  const argv = process.argv.slice(2);
  const args = parseArgs(argv);
  const ids = designList(args.designs);
  for (const id of ids) getPreset(id);   // fail early on an unknown id
  const t0 = Date.now();
  const results = [];
  for (const id of ids) {
    const model = buildVehicle(getPreset(id));
    const d = designAuthority(model, { buildVehicle, dv: args.dv, rate: args.rate, timeDomain: args.td });
    results.push(d);
    printSummary(d);
  }
  const wallS = (Date.now() - t0) / 1000;
  const prov = provenance(argv);
  const out = { provenance: prov, requirements: AUTHORITY_REQUIREMENTS, wallS, designs: results };
  const md = authorityMarkdown(results, {
    command: prov.command, wallS,
    generated: `${prov.date.slice(0, 10)} (commit ${prov.commit ? prov.commit.slice(0, 10) : '?'}${prov.dirtySrc ? ` + ${prov.dirtySrc} uncommitted src/scripts file(s)` : ''}, code hash ${prov.codeHash.slice(0, 16)} (import closure of scripts/authority.js), Node ${prov.node})`,
  });
  if (args.json) fs.writeFileSync(args.json, JSON.stringify(out));
  if (args.write) {
    fs.mkdirSync(args.out, { recursive: true });
    fs.writeFileSync(path.join(args.out, 'control-authority.json'), JSON.stringify(out));
    writeMarkdown(path.join(args.out, 'control-authority.md'), md);
    console.log(`wrote ${path.relative(ROOT, path.join(args.out, 'control-authority.md'))} and control-authority.json (${wallS.toFixed(0)} s)`);
  } else console.log(`(--no-write) ${wallS.toFixed(0)} s`);
}

main();
