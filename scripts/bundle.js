#!/usr/bin/env node
// Zero-dependency single-file bundler: index.html + src/**/*.js + vendor/*.js + CSS  ->  dist/sky3-evtol-sim.html
//
//   node scripts/bundle.js [--out dist/sky3-evtol-sim.html] [--strip] [--keep-worker-comments] [--artifact]
//
// Comments: the page's own program keeps its comments unless --strip is given. The embedded worker program (below)
// duplicates modules that are already in the page, so its comments, blank lines and indentation are always stripped
// (scripts/lib/jsStrip.js, a tokenizer that leaves strings, template literals and regex literals alone) unless
// --keep-worker-comments is given; that keeps the file under the 4 MiB limit.
//
// The output is ONE self-contained HTML file (no network requests, no external files) that runs when opened
// from file:// and inside a sandboxed iframe (sandbox="allow-scripts"): everything is inlined as classic scripts.
//
// HOW (a tiny CommonJS-style module registry; there is no parser dependency, so the transform is deliberately
// strict about the source style: import / export statements start a line, one statement each):
//   * static imports (default, named, renamed, namespace, side-effect) become `const {a, b: c} = __req(id)`
//     hoisted to the top of the module function (ES imports are hoisted too). Dependencies are executed in
//     import order; cycles and reassigned `export let` bindings are NOT supported and fail the build.
//   * exports become lazy getters on the module's exports object (`export {x as y}`, `export function`,
//     `export const`, `export default`, `export {a as b} from`, `export * from`).
//   * dynamic `import('literal')` becomes `__dyn(id)` (a promise of the namespace); a non-literal import()
//     fails the build (the bundler must know every module). The app's "try the real module, fall back to the
//     mock" loaders therefore always find the real module in the bundle.
//   * `import.meta.url` becomes the page URL.
//   * The analysis Web Worker: src/ui/analysisView.js is its own entry. A second registry (the module graph
//     of that file only) is emitted as TEXT in <script type="text/plain" id="sky3-worker-src">; at start-up
//     the page publishes it as globalThis.__SKY3_WORKER_SRC__ and analysisView.js starts the worker from a
//     Blob URL (classic worker). If Worker construction is blocked (CSP, sandbox) the view falls back to
//     running the same analysis on the main thread in yielded chunks with progress.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { stripComments } from './lib/jsStrip.js';
import { moreDeclarators } from './lib/jsStrip.js';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const args = process.argv.slice(2);
const argVal = (k, d) => { const i = args.indexOf(k); return i >= 0 && args[i + 1] ? args[i + 1] : d; };
const OUT = path.resolve(root, argVal('--out', 'dist/sky3-evtol-sim.html'));
const STRIP = args.includes('--strip');
const STRIP_WORKER = !args.includes('--keep-worker-comments');
// --artifact: hosted build for a sandboxed page (claude.ai artifact): downloads are blocked there, so the export
// buttons show the text to copy (panels.showExportPanel); short title and a search description for the host.
const ARTIFACT = args.includes('--artifact');
const SIZE_LIMIT = 4 * 1024 * 1024;

const rel = (f) => path.relative(root, f).split(path.sep).join('/');

// ------------------------------------------------------------------------------------------ transform
const IMPORT_FROM = /^import\s+([^'";]*?)\s*from\s*(['"])([^'"]+)\2[ \t]*;?[ \t]*$/gm;
const IMPORT_SIDE = /^import\s*(['"])([^'"]+)\1[ \t]*;?[ \t]*$/gm;
const EXPORT_LIST = /(^|[;)}\n])([ \t]*)export\s*\{([^}]*)\}(?:\s*from\s*(['"])([^'"]+)\4)?[ \t]*;?/g;
const EXPORT_STAR = /^export\s*\*\s*(?:as\s+([\w$]+)\s+)?from\s*(['"])([^'"]+)\2[ \t]*;?[ \t]*$/gm;
const EXPORT_DECL = /^export\s+((?:async\s+)?function\s*\*?\s*|class\s+|const\s+|let\s+|var\s+)([\w$]+)/gm;
const EXPORT_DEFAULT = /^export\s+default\s+(?:(async\s+function\s*\*?|function\s*\*?|class)\s+([\w$]+)|)/gm;
const DYN_IMPORT = /\bimport\s*\(\s*(['"])([^'"]+)\1\s*\)/g;
const ANY_IMPORT_CALL = /(^|[^\w$.])import\s*\(/gm;

function resolveSpec(fromFile, spec) {
  if (!/^\.{1,2}\//.test(spec)) throw new Error(`${rel(fromFile)}: bare import specifier '${spec}' is not supported (only relative paths)`);
  const f = path.resolve(path.dirname(fromFile), spec);
  if (!fs.existsSync(f)) throw new Error(`${rel(fromFile)}: cannot resolve '${spec}'`);
  return f;
}

/** Parse an import clause into [{ imported, local }] and an optional namespace local. */
function parseClause(clause) {
  const out = { def: null, ns: null, named: [] };
  let c = clause.trim();
  const brace = c.match(/\{([\s\S]*)\}/);
  if (brace) {
    for (const part of brace[1].split(',')) {
      const t = part.trim();
      if (!t) continue;
      const m = t.match(/^([\w$]+)(?:\s+as\s+([\w$]+))?$/);
      if (!m) throw new Error(`cannot parse import specifier '${t}'`);
      out.named.push({ imported: m[1], local: m[2] || m[1] });
    }
    c = c.replace(/\{[\s\S]*\}/, '').trim();
  }
  const star = c.match(/\*\s*as\s+([\w$]+)/);
  if (star) { out.ns = star[1]; c = c.replace(/\*\s*as\s+[\w$]+/, '').trim(); }
  c = c.replace(/,/g, '').trim();
  if (c) { if (!/^[\w$]+$/.test(c)) throw new Error(`cannot parse import clause '${clause}'`); out.def = c; }
  return out;
}

function transform(file, ids, resolveId, strip) {
  let code = fs.readFileSync(file, 'utf8');
  const id = rel(file);
  const deps = [];       // static dependency ids, in order
  const dyn = [];        // dynamic dependency ids
  const head = [];       // hoisted import lines
  const exportsMap = []; // [exportedName, expression]
  let defaultExpr = null;
  const addDep = (spec) => { const d = resolveId(resolveSpec(file, spec)); if (!deps.includes(d)) deps.push(d); return d; };

  if (/^export\s+(let|var)\s/m.test(code)) throw new Error(`${id}: 'export let/var' (re-assignable live binding) is not supported by the bundler`);

  // dynamic imports first (they are expressions and may sit inside any line)
  code = code.replace(DYN_IMPORT, (_m, _q, spec) => { const d = resolveId(resolveSpec(file, spec)); if (!dyn.includes(d)) dyn.push(d); return `__dyn(${JSON.stringify(d)})`; });
  for (const m of code.matchAll(ANY_IMPORT_CALL)) {
    const lineStart = code.lastIndexOf('\n', m.index) + 1;
    const line = code.slice(lineStart, code.indexOf('\n', m.index) < 0 ? undefined : code.indexOf('\n', m.index));
    if (/^\s*(\/\/|\*|\/\*)/.test(line)) continue;
    throw new Error(`${id}: dynamic import() with a non-literal argument is not supported: ${line.trim().slice(0, 100)}`);
  }

  code = code.replace(IMPORT_FROM, (_m, clause, _q, spec) => {
    const d = addDep(spec);
    const { def, ns, named } = parseClause(clause);
    const tmp = `__m${head.length}`;
    const parts = [];
    if (ns) head.push(`const ${ns} = __req(${JSON.stringify(d)});`);
    if (def || named.length) {
      if (def) parts.push(`default: ${def}`);
      for (const n of named) parts.push(n.imported === n.local ? n.local : `${n.imported}: ${n.local}`);
      head.push(`const { ${parts.join(', ')} } = ${ns ? ns : `__req(${JSON.stringify(d)})`};`);
    } else if (!ns) head.push(`__req(${JSON.stringify(d)});`);
    void tmp;
    return '';
  });
  code = code.replace(IMPORT_SIDE, (_m, _q, spec) => { head.push(`__req(${JSON.stringify(addDep(spec))});`); return ''; });
  if (/^import\s/m.test(code)) throw new Error(`${id}: unparsed static import: ${(code.match(/^import\s.*$/m) || [''])[0].slice(0, 100)}`);

  code = code.replace(EXPORT_STAR, (_m, ns, _q, spec) => {
    const d = addDep(spec);
    if (ns) { exportsMap.push([ns, `__req(${JSON.stringify(d)})`]); return ''; }
    head.push(`__star(__exports, __req(${JSON.stringify(d)}));`);
    return '';
  });
  code = code.replace(EXPORT_LIST, (_m, pre, ws, list, _q, spec) => {
    let src = null;
    if (spec) { const d = addDep(spec); src = `__req(${JSON.stringify(d)})`; }
    for (const part of list.split(',')) {
      const t = part.trim();
      if (!t) continue;
      const m = t.match(/^([\w$]+)(?:\s+as\s+([\w$]+))?$/);
      if (!m) throw new Error(`${id}: cannot parse export specifier '${t}'`);
      exportsMap.push([m[2] || m[1], src ? `${src}.${m[1]}` : m[1]]);
    }
    return `${pre}${ws}`;
  });
  code = code.replace(EXPORT_DEFAULT, (_m, kind, name) => {
    if (kind) { defaultExpr = name; return `${kind} ${name}`; }
    defaultExpr = '__default';
    return 'const __default =';
  });
  code = code.replace(EXPORT_DECL, (m, kind, name, off, str) => {
    exportsMap.push([name, name]);
    // `export const a = 1, b = 2;` declares every name in the list, not only the first
    if (/^const\s/.test(kind)) for (const n of moreDeclarators(str, off + m.length)) exportsMap.push([n, n]);
    return `${kind}${name}`;
  });
  if (/^export\s/m.test(code)) throw new Error(`${id}: unparsed export statement: ${(code.match(/^export\s.*$/m) || [''])[0].slice(0, 100)}`);
  if (defaultExpr) exportsMap.push(['default', defaultExpr]);

  code = code.replace(/\bimport\.meta\.url\b/g, '(globalThis.location ? globalThis.location.href : "")');
  if (/\bimport\.meta\b/.test(code)) throw new Error(`${id}: unsupported import.meta usage`);
  if (strip) code = stripComments(code);

  const exp = exportsMap.length ? `__exp(__exports, { ${exportsMap.map(([k, v]) => `${JSON.stringify(k)}: () => ${v}`).join(', ')} });\n` : '';
  return { id, deps, dyn, body: `${head.join('\n')}\n${exp}${code}` };
}

// ------------------------------------------------------------------------------------------ graph
function buildGraph(entryFile, strip = STRIP) {
  const mods = new Map();
  const resolveId = (f) => rel(f);
  const visit = (file) => {
    const id = rel(file);
    if (mods.has(id)) return;
    const m = transform(file, mods, resolveId, strip);
    mods.set(id, m);
    for (const d of [...m.deps, ...m.dyn]) visit(path.join(root, d));
  };
  visit(entryFile);
  // cycle detection over static edges
  const state = new Map();
  const stack = [];
  const dfs = (id) => {
    state.set(id, 1); stack.push(id);
    for (const d of mods.get(id).deps) {
      if (state.get(d) === 1) throw new Error(`static import cycle: ${[...stack.slice(stack.indexOf(d)), d].join(' -> ')}`);
      if (!state.has(d)) dfs(d);
    }
    state.set(id, 2); stack.pop();
  };
  for (const id of mods.keys()) if (!state.has(id)) dfs(id);
  return mods;
}

const RUNTIME = `'use strict';
var __defs = Object.create(null), __cache = Object.create(null);
function __req(id) {
  var m = __cache[id];
  if (m) return m.exports;
  var f = __defs[id];
  if (!f) throw new Error('bundle: unknown module ' + id);
  m = __cache[id] = { exports: Object.create(null) };
  f(m.exports, __req, __dyn, __exp, __star);
  return m.exports;
}
function __dyn(id) { return new Promise(function (resolve) { resolve(__req(id)); }); }
function __exp(o, map) { for (var k in map) Object.defineProperty(o, k, { enumerable: true, configurable: true, get: map[k] }); }
function __star(o, src) { Object.keys(src).forEach(function (k) { if (k !== 'default' && !(k in o)) Object.defineProperty(o, k, { enumerable: true, get: function () { return src[k]; } }); }); }
`;

function emit(mods, entryId) {
  let out = RUNTIME;
  for (const m of mods.values()) {
    out += `__defs[${JSON.stringify(m.id)}] = function (__exports, __req, __dyn, __exp, __star) { 'use strict';\n${m.body}\n};\n`;
  }
  out += `__req(${JSON.stringify(entryId)});\n`;
  return out;
}

const forScript = (s) => s.replace(/<\/(script)/gi, '<\\/$1').replace(/<!--/g, '<\\!--');

// ------------------------------------------------------------------------------------------ main
const mainGraph = buildGraph(path.join(root, 'src/ui/main.js'));
const workerGraph = buildGraph(path.join(root, 'src/ui/analysisView.js'), STRIP || STRIP_WORKER);
const mainJs = forScript(emit(mainGraph, 'src/ui/main.js'));
const workerJs = emit(workerGraph, 'src/ui/analysisView.js');
if (/<\/script/i.test(workerJs)) {
  // the worker text lives in a <script type="text/plain">: it must not contain a literal closing tag
}
const workerText = forScript(workerJs);

let html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
const css = fs.readFileSync(path.join(root, 'src/ui/styles.css'), 'utf8');
const linkRe = /<link rel="stylesheet" href="src\/ui\/styles\.css">/;
const scriptRe = /<script type="module" src="src\/ui\/main\.js"><\/script>/;
if (!linkRe.test(html) || !scriptRe.test(html)) throw new Error('index.html: stylesheet link or main.js script tag not found in the expected form');
html = html.replace(linkRe, () => `<style>\n${css.replace(/<\/style/gi, '<\\/style')}\n</style>`);
html = html.replace(scriptRe, () => [
  `<script type="text/plain" id="sky3-worker-src">${workerText}</script>`,
  `<script>\n(function () { try { var e = document.getElementById('sky3-worker-src'); globalThis.__SKY3_WORKER_SRC__ = e ? e.textContent : null; } catch (err) { globalThis.__SKY3_WORKER_SRC__ = null; } })();\n</script>`,
  `<script>\n${mainJs}\n</script>`,
].join('\n'));
html = html.replace('<head>', '<head>\n  <!-- generated by scripts/bundle.js from index.html + src/ + vendor/: do not edit -->');
if (ARTIFACT) {
  html = html.replace(/<title>[^<]*<\/title>/, () => [
    '<title>Sky 3-1 eVTOL simulator</title>',
    '  <meta name="claude:search" content="A browser flight simulator for small fixed-wing VTOL drones: pick one of seven aircraft designs, edit its mass and dimensions, and watch it take off, hover, transition to wing-borne flight and back, and land in a 3-D view with live telemetry charts. An analysis tab shows power curves, a requirements checklist and a weighted trade study of the designs. Similar to an eVTOL or quadplane design and flight-dynamics sandbox.">',
  ].join('\n'));
  html = html.replace('<script type="text/plain" id="sky3-worker-src">', () => '<script>globalThis.__SKY3_EXPORT_PANEL__ = true;</script>\n<script type="text/plain" id="sky3-worker-src">');
}

fs.mkdirSync(path.dirname(OUT), { recursive: true });
fs.writeFileSync(OUT, html);
const size = Buffer.byteLength(html);
console.log(`bundle: ${rel(OUT)}  ${(size / 1024).toFixed(0)} KiB  (main: ${mainGraph.size} modules, worker: ${workerGraph.size} modules${STRIP ? ', comments stripped' : STRIP_WORKER ? ', worker comments stripped' : ''})`);
if (size > SIZE_LIMIT) { console.error(`bundle exceeds ${SIZE_LIMIT / 1024 / 1024} MB`); process.exit(1); }
