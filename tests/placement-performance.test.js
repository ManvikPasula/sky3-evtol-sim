// PLAN D5 item 6: smoke test of the placement performance generators (scripts/placement-performance/). They run on the
// committed data only and must reproduce the committed outputs: results/performance.md / .json, results/hypotheses.md /
// .json and figures/performance-*.svg (JSON files compared without "generated"); the exploratory composite summary must
// follow from its committed records. No flight is flown (about 10 s).
import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const STUDY = path.join(REPO, 'docs', 'placement-study');
const GEN = path.join(REPO, 'scripts', 'placement-performance');
const TEXT = ['results/performance.md', 'results/hypotheses.md', 'figures/performance-composite.svg', 'figures/performance-hover-mechanism.svg', 'figures/performance-cruise-mechanism.svg'];
const JSONS = ['results/performance.json', 'results/hypotheses.json'];
const trees = () => fs.readdirSync(os.tmpdir()).filter((n) => n.startsWith('sky3-composite-tree-'));
const node = (script, args) => execFileSync(process.execPath, [path.join(GEN, script), ...args], { cwd: REPO, encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'], timeout: 120000 });

test('generate.mjs reproduces the committed performance and hypothesis outputs from committed files', { timeout: 120000 }, () => {
  const out = fs.mkdtempSync(path.join(os.tmpdir(), 'sky3-perf-out-'));
  const before = new Set(trees());
  try {
    node('generate.mjs', ['--out', out]);
    for (const f of TEXT) assert.equal(fs.readFileSync(path.join(out, f), 'utf8'), fs.readFileSync(path.join(STUDY, f), 'utf8'), `${f} differs from the committed file: regenerate with node scripts/placement-performance/generate.mjs`);
    for (const f of JSONS) {
      const a = JSON.parse(fs.readFileSync(path.join(out, f), 'utf8')), b = JSON.parse(fs.readFileSync(path.join(STUDY, f), 'utf8'));
      delete a.generated; delete b.generated;
      assert.deepEqual(a, b, `${f} differs from the committed file (beyond "generated")`);
    }
    const H = JSON.parse(fs.readFileSync(path.join(out, 'results/hypotheses.json'), 'utf8'));
    const c = H.counts;
    assert.equal(c.confirmed + c.refuted + c.inconclusive, H.items.length, 'every hypothesis has exactly one outcome');
    assert.equal(H.items.length, 56);
    const sw5 = H.items.find((h) => h.id === 'SW-5');
    assert.equal(sw5.outcome, 'inconclusive', 'SW-5 is counted inconclusive (PLAN D5 item 3)');
    const P = JSON.parse(fs.readFileSync(path.join(out, 'results/performance.json'), 'utf8'));
    assert.match(P.proposals.find((p) => p.id === 'P1').status, /^withdrawn/, 'P1 is withdrawn (PLAN D5 item 2)');
    for (const f of [...TEXT, ...JSONS]) {
      const s = fs.readFileSync(path.join(out, f), 'utf8');
      assert.ok(!s.includes(os.tmpdir() + path.sep) && !/\/tmp\/|\/home\/|\/root\//.test(s), `${f} names a local or scratch path`);
    }
  } finally {
    fs.rmSync(out, { recursive: true, force: true });
  }
  assert.deepEqual(trees().filter((n) => !before.has(n)), [], 'the temporary composite tree is removed');
});

test('composite-analyse.mjs reproduces the committed exploratory composite summary', { timeout: 120000 }, () => {
  const s = node('composite-analyse.mjs', ['--check']);
  assert.match(s, /summary\.json reproduced/);
});
