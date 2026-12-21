// End-to-end browser smoke test of the UI against the REAL simulator modules.
//   node scripts/ui-smoke.js            (needs Playwright + Chromium; require('playwright') is resolved
//                                        from the project, NODE_PATH or /opt/node-tools)
// Starts scripts/serve.js on a free port, drives the app, fails on any console error / page error,
// saves screenshots to $SMOKE_OUT (default /tmp/claude-0/s/457721941625/scratchpad/ui-*.png), kills the server.
import { spawn } from 'node:child_process';
import net from 'node:net';
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const OUT = process.env.SMOKE_OUT || '/tmp/claude-0/s/457721941625/scratchpad';
const require = createRequire(import.meta.url);

function loadPlaywright() {
  for (const p of ['playwright', '/opt/node-tools/node_modules/playwright', 'playwright-core']) {
    try { return require(p); } catch { /* next */ }
  }
  throw new Error('playwright not found');
}

function freePort() {
  return new Promise((resolve, reject) => {
    const s = net.createServer();
    s.listen(0, '127.0.0.1', () => { const { port } = s.address(); s.close(() => resolve(port)); });
    s.on('error', reject);
  });
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const failures = [];
const check = (ok, msg) => { console.log(`${ok ? 'PASS' : 'FAIL'}  ${msg}`); if (!ok) failures.push(msg); };

async function main() {
  fs.mkdirSync(OUT, { recursive: true });
  const port = await freePort();
  const server = spawn(process.execPath, [path.join(root, 'scripts/serve.js'), String(port)], { cwd: root, stdio: ['ignore', 'pipe', 'pipe'] });
  let browser = null;
  try {
    await new Promise((resolve, reject) => {
      const t = setTimeout(() => reject(new Error('server did not start')), 10000);
      server.stdout.on('data', (d) => { if (String(d).includes('http://')) { clearTimeout(t); resolve(); } });
      server.on('exit', (c) => reject(new Error(`server exited ${c}`)));
    });
    const { chromium } = loadPlaywright();
    browser = await chromium.launch();
    const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 }, deviceScaleFactor: 1 });
    const page = await ctx.newPage();
    const errors = [];
    page.on('console', (m) => { if (m.type() === 'error') errors.push(`console.error: ${m.text()}`); });
    page.on('pageerror', (e) => errors.push(`pageerror: ${e.message}`));
    page.on('requestfailed', (r) => errors.push(`requestfailed: ${r.url()}`));
    const shot = (name) => page.screenshot({ path: path.join(OUT, `ui-${name}.png`) });
    const url = `http://127.0.0.1:${port}/`;

    await page.goto(url);
    await page.waitForFunction(() => window.sky3 && window.sky3.sim && !document.querySelector('#boot'), null, { timeout: 30000 });
    await sleep(500);

    // ---- real back-end, no mock fallback
    const be = await page.evaluate(() => ({ sim: sky3.simKind, model: sky3.modelKind, scene: sky3.sceneKind, banner: !!document.querySelector('#mock-banner'), schema: sky3.schemaSource || 'real' }));
    check(be.sim === 'real' && be.model === 'real', `real simulator + builder in use (${JSON.stringify(be)})`);
    check(be.scene === '3d' && !be.banner, '3-D scene active, no mock warning banner');

    // ---- presets
    const opts = await page.$$eval('#preset-select option', (o) => o.map((x) => x.value));
    check(opts.length === 7, `preset list has 7 entries (${opts.join(', ')})`);
    const ov = await page.evaluate(() => { const t = document.querySelector('#toolbar'); return { sw: t.scrollWidth, cw: t.clientWidth, docW: document.documentElement.scrollWidth, winW: innerWidth }; });
    check(ov.sw <= ov.cw && ov.docW <= ov.winW, `toolbar / page do not overflow at 1280x800 (${JSON.stringify(ov)})`);
    await shot('01-initial');

    // ---- run transition-test at 16x until cruise
    await page.selectOption('#speed', '16');
    await page.click('#btn-run');
    const t0 = Date.now();
    let phase = null, simT = 0;
    while (Date.now() - t0 < 60000) {
      ({ phase, simT } = await page.evaluate(() => { const s = sky3.sim.snapshot(); return { phase: s.phase, simT: s.t }; }));
      if (phase === 'cruise') break;
      await sleep(250);
    }
    check(phase === 'cruise', `telemetry reached phase 'cruise' (sim t=${simT.toFixed(1)} s, wall ${((Date.now() - t0) / 1000).toFixed(1)} s)`);
    await sleep(2500);
    await shot('02-cruise');
    const st = await page.evaluate(() => {
      const s = sky3.sim.snapshot();
      return { airspeed: s.airspeed, alt: s.alt, crashed: sky3.sim.crashed, logN: sky3.sim.log.length, rt: document.querySelector('#sim-rt').textContent };
    });
    check(!st.crashed && st.airspeed > 8 && st.logN > 100, `flying: V=${st.airspeed?.toFixed(1)} m/s alt=${st.alt?.toFixed(1)} m, ${st.logN} frames, ${st.rt}`);
    // charts populated?
    const chartInk = await page.evaluate(() => {
      const c = [...document.querySelectorAll('#dock canvas')].filter((x) => x.offsetWidth > 0);
      let nonEmpty = 0;
      for (const cv of c) {
        const d = cv.getContext('2d').getImageData(0, 0, cv.width, cv.height).data;
        let n = 0;
        for (let i = 3; i < d.length; i += 4 * 7) if (d[i] > 0) n++;
        if (n > 200) nonEmpty++;
      }
      return { canvases: c.length, nonEmpty };
    });
    check(chartInk.canvases >= 3 && chartInk.nonEmpty >= 3, `strip charts visible and drawn (${JSON.stringify(chartInk)})`);
    const phasesRows = await page.$$eval('#phase-table tbody tr', (r) => r.length);
    check(phasesRows >= 3, `phase table has ${phasesRows} rows`);

    // ---- switch presets (all of them build + create a sim)
    for (const id of opts) {
      await page.selectOption('#preset-select', id);
      await sleep(150);
      const r = await page.evaluate(() => ({ id: sky3.presetId, simKind: sky3.simKind, nRotors: sky3.model.rotors.length, mass: sky3.model.mass, t: sky3.sim.state.t }));
      check(r.id === id && r.simKind === 'real' && r.nRotors > 0 && r.t === 0, `preset ${id}: mass ${r.mass.toFixed(2)} kg, ${r.nRotors} rotors`);
    }
    await page.selectOption('#preset-select', 'tilt-2p2');
    await sleep(300);

    // ---- regressions found in review: stale phase table after a reset, `.center` class collision, manual-flight ground interlock
    await page.click('#btn-reset');
    await sleep(700);
    const stale = await page.$$eval('#phase-table tbody tr', (r) => r.map((x) => x.textContent));
    check(stale.length === 1 && /No flight data/i.test(stale[0]), `phase table is cleared after reset (${JSON.stringify(stale).slice(0, 80)})`);
    const emptyCell = await page.$eval('#phase-table td.muted', (td) => getComputedStyle(td).display);
    check(emptyCell === 'table-cell', `empty phase-table cell keeps table layout (display: ${emptyCell})`);
    await page.click('[data-mode="manual"]');
    await page.keyboard.down('KeyR'); await sleep(250); await page.keyboard.up('KeyR');
    await page.keyboard.down('KeyW'); await sleep(2500); await page.keyboard.up('KeyW');
    const gi = await page.evaluate(() => ({ crashed: sky3.sim.crashed, reason: sky3.sim.crashReason, alt: -sky3.sim.state.pos[2] }));
    check(!gi.crashed, `pitch stick on the pad does not crash the aircraft (alt ${gi.alt.toFixed(2)} m${gi.reason ? ', ' + gi.reason : ''})`);
    await page.click('[data-mode="auto"]');
    await page.click('#btn-reset');
    await sleep(300);

    // ---- parameter edit -> derived mass changes
    const readMass = () => page.$$eval('#derived .metric', (m) => { const t = m.find((x) => /MTOW|Mass/i.test(x.querySelector('.metric-label')?.textContent || '')); return t ? t.querySelector('.metric-value').textContent : null; });
    const m0 = await readMass();
    const nSchema = await page.$$eval('#params input, #params select', (e) => e.length);
    check(nSchema > 40, `parameter editor generated from schema: ${nSchema} controls`);
    await page.fill('.param-search', 'wing span');
    const span = page.locator('#p-wing-span');
    await span.scrollIntoViewIfNeeded();
    const v0 = Number(await span.inputValue());
    await span.fill(String((v0 + 0.3).toFixed(2)));
    await span.dispatchEvent('change');
    await span.press('Enter').catch(() => {});
    await sleep(900);
    const m1 = await readMass();
    const spanNow = await page.evaluate(() => sky3.params.wing.span);
    check(m0 && m1 && m0 !== m1, `wing span ${v0} -> ${spanNow}: derived mass ${m0} -> ${m1}`);
    await shot('03-param-edit');

    // ---- reset-to-preset restores
    await page.fill('.param-search', '');
    await page.click('text=Reset to preset');
    await sleep(700);
    const m2 = await readMass();
    check(m2 === m0, `reset to preset restores mass (${m2})`);

    // ---- environment: wind wired to sim
    await page.click('[data-ltab="env"]');
    await sleep(100);
    await shot('04-env');
    await page.click('[data-ltab="vehicle"]');

    // ---- analysis tab
    await page.click('.vtab[data-view="analysis"]');
    const ta = Date.now();
    let rows = 0;
    // main-thread responsiveness probe while analysis runs
    await page.evaluate(() => { window.__maxGap = 0; let last = performance.now(); const tick = () => { const n = performance.now(); window.__maxGap = Math.max(window.__maxGap, n - last); last = n; requestAnimationFrame(tick); }; tick(); });
    while (Date.now() - ta < 120000) {
      rows = await page.$$eval('.trade-table tbody tr', (r) => r.length);
      const running = await page.evaluate(() => /Evaluating|Scoring/.test(document.querySelector('.an-card.wide .card-head')?.textContent || ''));
      if (rows >= 7 && !running) break;
      await sleep(500);
    }
    check(rows === 7, `trade table filled (${rows} rows, ${((Date.now() - ta) / 1000).toFixed(1)} s)`);
    const gap = await page.evaluate(() => window.__maxGap);
    check(gap < 400, `UI stayed responsive during analysis (max frame gap ${gap.toFixed(0)} ms)`);
    await sleep(1500);
    const chip = await page.textContent('.an-header .chip');
    check(/full physics/.test(chip), `analysis back-end: ${chip}`);
    const canv = await page.evaluate(() => [...document.querySelectorAll('#view-analysis canvas')].map((c) => {
      const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 3; i < d.length; i += 28) if (d[i] > 0) n++; return n;
    }));
    check(canv.length >= 2 && canv.every((n) => n > 300), `power curve + corridor charts drawn (${canv.join(', ')})`);
    await page.evaluate(() => window.scrollTo(0, 0));
    await shot('05-analysis');
    await page.evaluate(() => { const a = document.querySelector('#view-analysis'); a.scrollTop = 99999; document.scrollingElement.scrollTop = 99999; });
    await sleep(300);
    await shot('06-analysis-bottom');
    await page.click('.vtab[data-view="sim"]');
    await sleep(500);

    // ---- 1920x1080
    await page.setViewportSize({ width: 1920, height: 1080 });
    await sleep(800);
    await shot('07-1920');

    check(errors.length === 0, `no console errors / page errors${errors.length ? ': ' + errors.slice(0, 5).join(' | ') : ''}`);
  } catch (e) {
    console.error(e);
    failures.push(`exception: ${e.message}`);
  } finally {
    if (browser) await browser.close().catch(() => {});
    server.kill();
  }
  if (failures.length) { console.log(`\nSMOKE FAILED (${failures.length})`); process.exit(1); }
  console.log('\nSMOKE OK');
  process.exit(0);
}

main();
