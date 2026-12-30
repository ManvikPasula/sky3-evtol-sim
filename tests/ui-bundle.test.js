// scripts/bundle.js: the single-file build must parse, contain no unresolved imports, stay under 4 MB, and its
// embedded analysis-worker program must answer requests when run as a classic script (vm sandbox with a fake
// worker global scope; the real-browser checks are in scripts/ui-smoke.js --bundle).
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import vm from 'node:vm';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const out = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'sky3-bundle-')), 'b.html');
execFileSync(process.execPath, [path.join(root, 'scripts/bundle.js'), '--out', out], { stdio: 'pipe' });
const html = fs.readFileSync(out, 'utf8');
const scripts = [...html.matchAll(/<script([^>]*)>([\s\S]*?)<\/script>/g)].map((m) => ({ attrs: m[1], body: m[2] }));

test('bundle: one self-contained file under 4 MB, no external references', () => {
  assert.ok(Buffer.byteLength(html) < 4 * 1024 * 1024);
  assert.ok(!/<script[^>]*\ssrc=/i.test(html), 'no external script');
  assert.ok(!/<link[^>]*rel="stylesheet"/i.test(html), 'no external stylesheet');
  assert.ok(!/<link[^>]*rel="modulepreload"/i.test(html));
});

test('bundle: main program parses and has no ES module syntax left', () => {
  const main = scripts.filter((s) => !/text\/plain/.test(s.attrs)).map((s) => s.body).sort((a, b) => b.length - a.length)[0];
  assert.doesNotThrow(() => new vm.Script(main, { filename: 'bundle-main.js' }));
  assert.ok(!/^import\s/m.test(main) && !/^export\s/m.test(main), 'no import/export statements');
  assert.ok(!/\bimport\.meta\b/.test(main));
});

test('bundle: worker program answers ping / design requests like the module worker', async () => {
  const w = scripts.find((s) => /id="sky3-worker-src"/.test(s.attrs));
  assert.ok(w, 'worker source embedded');
  const msgs = [];
  class WorkerGlobalScope {}
  const self = new WorkerGlobalScope();
  self.postMessage = (m) => msgs.push(m);
  const ctx = vm.createContext({ self, WorkerGlobalScope, setTimeout, clearTimeout, console, performance, Date, URL, Blob: class {} });
  vm.runInContext(w.body.replace(/<\\\/script/gi, '</script'), ctx, { filename: 'bundle-worker.js' });
  assert.equal(typeof self.onmessage, 'function');
  await self.onmessage({ data: { id: 1, kind: 'ping' } });
  const done = msgs.find((m) => m.id === 1 && m.type === 'done');
  assert.ok(done && done.data.real === true, `ping → real back-end (${JSON.stringify(msgs[0])})`);
});

// ---- scripts/lib/jsStrip.js: the comment stripper used for the embedded worker program (default) and --strip
import { stripComments } from '../scripts/lib/jsStrip.js';
import { moreDeclarators } from '../scripts/lib/jsStrip.js';

test('jsStrip: comments go, strings, template literals and regex literals stay', () => {
  const src = [
    "const url = 'http://example.com/a'; // trailing comment",
    'const s = "/* not a comment */";',
    'const t = `a ${b /* inside ${} */ + "}"} // not a comment ${`nested // ${c}`}`;',
    'const re = /\\/\\/[^/]*\\/*/g, d = x / y / z;   /* block */',
    'if (/^\\s*$/.test(v)) return;',
    'const r2 = typeof /x/;',
    '/**',
    ' * multi-line',
    ' */',
    'function f() {',
    '    return a // comment',
    '      / 2;',
    '}',
  ].join('\n');
  const out = stripComments(src);
  assert.ok(out.includes("'http://example.com/a'"));
  assert.ok(out.includes('"/* not a comment */"'));
  assert.ok(out.includes('// not a comment ${`nested // ${c}`}`'), out);
  assert.ok(out.includes('/\\/\\/[^/]*\\/*/g'), 'regex literal kept');
  assert.ok(out.includes('/^\\s*$/.test(v)'));
  assert.ok(!/trailing comment|block \*\/|multi-line|inside \$\{\}|\/\/ comment/.test(out), out);
  // the program means the same
  const run = (code) => new Function('b', 'c', 'x', 'y', 'z', 'v', 'a', `${code.replace('return;', 'return "early";')}; return [url, s, t, re.source, d, r2, f()];`)(1, 2, 8, 2, 2, 'q', 10);
  assert.deepEqual(run(out), run(src));
  // line structure: one-line comments leave the line, a multi-line block comment leaves one line break
  assert.ok(out.split('\n').length < src.split('\n').length);
});

test('bundle: the embedded worker program is comment-stripped and still parses', () => {
  const w = scripts.find((s) => /text\/plain/.test(s.attrs));
  assert.ok(w && w.body.length > 1000);
  assert.ok(!/^\s*\/\/ /m.test(w.body), 'no line comments left in the worker text');
  assert.doesNotThrow(() => new vm.Script(w.body.replace(/<\\\/script/g, '</script'), { filename: 'bundle-worker.js' }));
});

test('bundle: every name of an `export const a = …, b = …;` list is exported', () => {
  const s = 'export const A = -90, B = 90, C = f(1, 2), D = [1,\n  2], E = "a,b=c", F = (x, y = 2) => x + y;\nconst X = 3, Y = 4;';
  assert.deepEqual(moreDeclarators(s, 'export const A'.length), ['B', 'C', 'D', 'E', 'F']);
  assert.deepEqual(moreDeclarators('export const f = (a, b = 1) => {\n  const c = 1, d = 2;\n  return a;\n};\nlet z, w = 1;', 'export const f'.length), []);
  // the sensor WMM table bounds and the rotor validity flags are such lists (they were undefined in the bundle before)
  for (const n of ['WMM_MAX_LAT', 'WMM_MAX_LON', 'VALID_VRS', 'VALID_FOLDED', 'GE_FADE1_R', 'ESC_SHORT', 'VRS_AVG_MAX_S']) {
    assert.ok(html.includes(`"${n}": () => ${n}`), `${n} exported in the bundle`);
  }
});
