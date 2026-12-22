import { test } from 'node:test';
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtempSync, writeFileSync, readFileSync, readdirSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const script = fileURLToPath(new URL('../scripts/campaign-report.js', import.meta.url));
const designs = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
const short = ['tilt-2p2', 'quadplane', 'tailsitter'];

/** Every tag is closed or self-closing, no non-finite numbers, explicit background. */
function assertValidSvg(svg, name) {
  assert.match(svg, /^<svg xmlns="http:\/\/www\.w3\.org\/2000\/svg" viewBox="0 0 \d+ \d+"/, name);
  assert.doesNotMatch(svg, /NaN|undefined|Infinity|\[object/, name);
  assert.match(svg, /<rect x="0" y="0" [^>]*fill="#ffffff"/, name);
  const stack = [];
  for (const [, close, tag, self] of svg.matchAll(/<(\/?)([a-zA-Z]+)(?:\s[^<>]*?)?(\/?)>/g)) {
    if (close) assert.equal(stack.pop(), tag, name);
    else if (!self) stack.push(tag);
  }
  assert.equal(stack.length, 0, name);
  assert.doesNotMatch(svg.replace(/<[^<>]*>/g, ''), /[<>]|&(?!amp;|lt;|gt;|quot;)/, name);
}

test('campaign-report: runs on a tiny synthetic summary and writes valid SVG and tables', () => {
  const dir = mkdtempSync(join(tmpdir(), 'campaign-report-'));
  try {
    const head = ['scenario', 'design', 'T/W', 'ref. mission Wh'];
    const rows = [0, 1.5].flatMap((kg) => short.map((d, i) => [`${kg} kg`, d, `${2 - kg / 10 - i / 100}`, `${170 + 10 * kg + i}`]));
    const summary = {
      version: 'synthetic', designs,
      scoreboard: Object.fromEntries(designs.map((d) => [d, { wins: 0, ties: 1, rows: 1 }])),
      groups: [{
        id: 'G1', title: 'Payload <&>',
        rows: [{ scenario: 'payload 0 kg', metric: 'reference-mission energy', unit: 'Wh', display: { 'tilt-2p2': 'a|b' }, values: {}, n: {}, decision: { result: 'tie', tie: ['tilt-2p2'] } }],
        tables: [{ title: 'G1 trim detail', head, rows }],
      }],
    };
    writeFileSync(join(dir, 'summary.json'), JSON.stringify(summary));
    execFileSync(process.execPath, [script, '--in', dir, '--out', dir]);
    const files = readdirSync(join(dir, 'figures')).sort();
    assert.deepEqual(files, ['payload-sweep.svg', 'winner-matrix.svg']);
    for (const f of files) assertValidSvg(readFileSync(join(dir, 'figures', f), 'utf8'), f);
    const md = readFileSync(join(dir, 'tables.md'), 'utf8');
    assert.match(md, /## Scenario winners by family/);
    assert.match(md, /a\\\|b/);
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
});

test('campaign-report: the committed figures are well-formed SVG', () => {
  const dir = fileURLToPath(new URL('../docs/campaign/figures/', import.meta.url));
  let files = [];
  try { files = readdirSync(dir).filter((f) => f.endsWith('.svg')); } catch { return; }
  for (const f of files) assertValidSvg(readFileSync(join(dir, f), 'utf8'), f);
});
