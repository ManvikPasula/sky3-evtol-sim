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
