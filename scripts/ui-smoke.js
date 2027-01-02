// End-to-end browser smoke test of the UI against the REAL simulator modules.
//   node scripts/ui-smoke.js            (needs Playwright + Chromium; require('playwright') is resolved
//                                        from the project, NODE_PATH or /opt/node-tools)
//   node scripts/ui-smoke.js --bundle   same checks against file:///.../dist/sky3-evtol-sim.html (run
//                                        `node scripts/bundle.js` first), plus: no network request at all, the same
//                                        bundle inside a sandboxed iframe, and with Web Workers blocked by a CSP
//                                        (the analysis then runs on the main thread in chunks).
// The motor-placement study (docs/placement-study/PLAN.md §6) is covered too: the tilt-2p2 'Motor placement' selector,
// every study design builds and trims (hover + cruise) in the app, hash / gallery / design-JSON round trips, the
// placement trade-study set and the 400 px phone layout with a placement loaded.
// The Build view (CG editor: numeric edit, a real drag, undo, STL import incl. a 200k-triangle responsiveness probe, apply,
// optimizer, a flight, suggestions) and the Autonomy view (pass-through template run, errors, PX4 command) are covered
// too; `--views-only` runs just those two plus the layout checks (quicker while working on them).
// Without --bundle it starts scripts/serve.js on a free port, drives the app, fails on any console error / page
// error, saves screenshots to $SMOKE_OUT (default <os tmpdir>/sky3-ui-smoke/ui3-*.png), kills the server.
import { spawn } from 'node:child_process';
import net from 'node:net';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath, pathToFileURL } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const BUNDLE = process.argv.includes('--bundle');
const VIEWS_ONLY = process.argv.includes('--views-only');
const OUT = process.env.SMOKE_OUT || path.join(os.tmpdir(), 'sky3-ui-smoke');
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

/** Bundle only: the same file in a sandboxed iframe, and with workers blocked by a CSP (main-thread fallback). */
async function bundleVariants(browser) {
  const bundleFile = path.join(root, 'dist/sky3-evtol-sim.html');
  const quick = async (frame, label, expectMode, errors) => {
    await frame.waitForFunction(() => window.sky3 && window.sky3.sim && !document.querySelector('#boot'), null, { timeout: 30000 });
    const be = await frame.evaluate(() => ({ sim: sky3.simKind, model: sky3.modelKind, scene: sky3.sceneKind }));
    check(be.sim === 'real' && be.model === 'real' && be.scene === '3d', `${label}: boots with the real back-end and the 3-D scene (${JSON.stringify(be)})`);
    await frame.click('.vtab[data-view="analysis"]');
    const t0 = Date.now();
    let rows = 0;
    while (Date.now() - t0 < 180000) {
      rows = await frame.$$eval('.trade-table tbody tr.trade-row', (r) => r.length).catch(() => 0);
      const running = await frame.evaluate(() => /Evaluating|Scoring/.test(document.querySelector('.an-card.wide .card-head')?.textContent || '')).catch(() => true);
      if (rows >= 7 && !running) break;
      await sleep(500);
    }
    const mode = await frame.evaluate(() => sky3.analysis.mode);
    const chip = await frame.textContent('.an-header .chip');
    check(rows === 7 && mode === expectMode && /full physics/.test(chip), `${label}: analysis finished (${rows} rows, mode ${mode}, ${chip}, ${((Date.now() - t0) / 1000).toFixed(1)} s)`);
    check(errors.length === 0, `${label}: no console / page errors${errors.length ? ': ' + errors.slice(0, 3).join(' | ') : ''}`);
  };
  // (a) sandboxed iframe without allow-same-origin: opaque origin, no storage
  {
    const wrap = path.join(OUT, 'ui3-bundle-iframe-host.html');
    fs.writeFileSync(wrap, `<!doctype html><body style="margin:0"><iframe id="f" sandbox="allow-scripts" src="${pathToFileURL(bundleFile).href}" style="width:1280px;height:800px;border:0"></iframe></body>`);
    const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 }, deviceScaleFactor: 1 });
    const page = await ctx.newPage();
    const errors = [];
    page.on('console', (m) => { if (m.type() === 'error') errors.push(`console.error: ${m.text()}`); });
    page.on('pageerror', (e) => errors.push(`pageerror: ${e.message}`));
    await page.goto(pathToFileURL(wrap).href);
    const handle = await page.waitForSelector('#f');
    const frame = await handle.contentFrame();
    await quick(frame, 'sandboxed iframe', 'worker', errors);
    await page.screenshot({ path: path.join(OUT, 'ui3-bundle-iframe.png') });
    await ctx.close();
  }
  // (b) Worker construction blocked by a Content-Security-Policy
  {
    const html = fs.readFileSync(bundleFile, 'utf8').replace('<head>', `<head><meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:; worker-src 'none'; child-src 'none'; connect-src 'none'">`);
    const f = path.join(OUT, 'ui3-bundle-csp.html');
    fs.writeFileSync(f, html);
    const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 }, deviceScaleFactor: 1 });
    const page = await ctx.newPage();
    const errors = [];
    page.on('console', (m) => { if (m.type() === 'error' && !/Content Security Policy|worker/i.test(m.text())) errors.push(`console.error: ${m.text()}`); });
    page.on('pageerror', (e) => errors.push(`pageerror: ${e.message}`));
    await page.goto(pathToFileURL(f).href);
    await page.evaluate(() => { window.__maxGap = 0; let last = performance.now(); const tick = () => { const n = performance.now(); window.__maxGap = Math.max(window.__maxGap, n - last); last = n; requestAnimationFrame(tick); }; tick(); });
    await quick(page, 'CSP without workers', 'inline', errors);
    const gap = await page.evaluate(() => window.__maxGap);
    console.log(`INFO  main-thread fallback: max frame gap ${gap.toFixed(0)} ms`);
    await page.screenshot({ path: path.join(OUT, 'ui3-bundle-csp.png') });
    await ctx.close();
  }
}

/** Binary STL text of a UV sphere (radius r mm at c) with about `tris` triangles, built in the page. */
const STL_IN_PAGE = `(tris, r, c) => {
  const nu = Math.max(4, Math.round(Math.sqrt(tris / 2))), nv = Math.max(3, Math.round(tris / 2 / nu));
  const P = (i, j) => { const th = Math.PI * j / nv, ph = 2 * Math.PI * (i % nu) / nu, st = j === 0 || j === nv ? 0 : Math.sin(th), ct = j === 0 ? 1 : j === nv ? -1 : Math.cos(th); return [c[0] + r * st * Math.cos(ph), c[1] + r * st * Math.sin(ph), c[2] + r * ct]; };
  const T = [];
  for (let j = 0; j < nv; j++) for (let i = 0; i < nu; i++) {
    const a = P(i, j), b = P(i + 1, j), d = P(i, j + 1), e = P(i + 1, j + 1);
    if (j > 0) T.push([a, d, b]);
    if (j < nv - 1) T.push([b, d, e]);
  }
  const buf = new ArrayBuffer(84 + 50 * T.length), dv = new DataView(buf);
  dv.setUint32(80, T.length, true);
  T.forEach((t, k) => { let o = 84 + 50 * k + 12; for (const p of t) for (const v of p) { dv.setFloat32(o, v, true); o += 4; } });
  return buf;
}`;

/** Build view (CG editor, CAD import, apply, optimizer, flight, suggestions) and Autonomy view (template run). */
async function buildAndAutonomy(page, shot) {
  await page.setViewportSize({ width: 1280, height: 800 });
  await page.click('.vtab[data-view="sim"]');
  await page.selectOption('#preset-select', 'tilt-2p2');
  await sleep(300);
  await page.click('.vtab[data-view="build"]');
  await page.waitForFunction(() => sky3.build && sky3.build.doc && sky3.build.report, null, { timeout: 20000 });
  await sleep(400);
  const b0 = await page.evaluate(() => ({ n: sky3.build.doc.components.length, live: sky3.build.liveText(), hash: location.hash, sm: sky3.build.report.staticMargin, mass: sky3.build.report.mass, model: sky3.model.mass }));
  check(b0.n > 20 && /kg/.test(b0.live) && /view=build/.test(b0.hash) && Math.abs(b0.mass - b0.model) < 1e-6, `Build view opens with the design's ${b0.n} parts, mass ${b0.mass.toFixed(3)} kg, SM ${(b0.sm * 100).toFixed(1)} % (${b0.hash})`);
  await shot('12a-build');
  // numeric edit of the battery position → CG readout changes
  await page.click('.bv-row:has-text("battery")');
  const xIn = page.locator('.bv-editor .bv-tri').first().locator('input').first();
  const x0 = Number(await xIn.inputValue());
  await xIn.fill(String(x0 - 40));
  await xIn.press('Enter');
  await sleep(500);
  const b1 = await page.evaluate(() => ({ live: sky3.build.liveText(), x: sky3.build.doc.components.find((p) => p.name === 'battery').pos[0], sm: sky3.build.report.staticMargin, dirty: sky3.build.dirty }));
  check(Math.abs(b1.x - (x0 - 40)) < 1e-6 && b1.live !== b0.live && b1.sm < b0.sm && b1.dirty, `numeric edit: battery x ${x0} → ${b1.x} mm, CG readout changed, SM ${(b0.sm * 100).toFixed(1)} → ${(b1.sm * 100).toFixed(1)} %`);
  // a real drag of an outer wing panel on the horizontal plane
  const DRAG = 'wing-R#0.40';
  const pt = await page.evaluate((n) => sky3.build.screenPoint(n), DRAG);
  const pay0 = await page.evaluate((n) => sky3.build.doc.components.find((p) => p.name === n).pos.slice(), DRAG);
  await page.mouse.move(pt.x, pt.y);
  await page.mouse.down();
  for (let k = 1; k <= 8; k++) { await page.mouse.move(pt.x + 6 * k, pt.y + 3 * k); await sleep(20); }
  await page.mouse.up();
  await sleep(400);
  const b2 = await page.evaluate((n) => ({ pos: sky3.build.doc.components.find((p) => p.name === n).pos.slice(), live: sky3.build.liveText() }), DRAG);
  check((b2.pos[0] !== pay0[0] || b2.pos[1] !== pay0[1]) && b2.pos[2] === pay0[2] && b2.live !== b1.live, `drag moves ${DRAG} on the horizontal plane ${JSON.stringify(pay0)} → ${JSON.stringify(b2.pos)}, CG readout follows`);
  await page.keyboard.press('Control+z');
  await sleep(300);
  const b3 = await page.evaluate((n) => sky3.build.doc.components.find((p) => p.name === n).pos.slice(), DRAG);
  check(JSON.stringify(b3) === JSON.stringify(pay0), `Ctrl+Z undoes the drag (${JSON.stringify(b3)})`);
  // small STL: dialog with a weighed mass, then the part is in the document with its mesh
  const nBefore = await page.evaluate(() => sky3.build.doc.components.length);
  await page.evaluate(`(() => { const buf = (${STL_IN_PAGE})(2000, 40, [150, 0, -40]); window.__imp = sky3.build.importFile(new File([buf], 'camera pod.stl')); })()`);
  await page.waitForSelector('.bv-dialog', { timeout: 15000 });
  await page.fill('.bv-dialog tbody input[type=number]', '200');
  await shot('12b-mesh-dialog');
  await page.click('.bv-dialog .btn.primary');
  await page.evaluate(() => window.__imp);
  await sleep(400);
  const b4 = await page.evaluate(() => { const p = sky3.build.doc.components.at(-1); return { n: sky3.build.doc.components.length, name: p.name, mass: p.mass, mesh: !!p.mesh, role: p.role, tris: p.mesh?.triCount, closed: p.mesh?.closed }; });
  check(b4.n === nBefore + 1 && b4.mass === 200 && b4.mesh && b4.closed && b4.role === 'payload', `STL import: '${b4.name}' ${b4.mass} g, ${b4.tris} triangles (closed ${b4.closed}), role ${b4.role}`);
  // 200k-triangle STL: the page keeps animating while it is processed (chunked steps), then cancel
  const gap = await page.evaluate(`(async () => {
    const buf = (${STL_IN_PAGE})(200000, 120, [0, 0, 0]);
    let max = 0, last = performance.now(), on = true;
    const tick = () => { const n = performance.now(); max = Math.max(max, n - last); last = n; if (on) requestAnimationFrame(tick); };
    requestAnimationFrame(tick);
    const t0 = performance.now();
    const p = sky3.build.importFile(new File([buf], 'big sphere.stl'));
    while (!document.querySelector('.bv-dialog') && performance.now() - t0 < 30000) await new Promise((r) => setTimeout(r, 30));
    on = false;
    const ms = performance.now() - t0;
    const tris = new DataView(buf).getUint32(80, true);
    document.querySelector('.bv-dialog .btn:not(.primary):not(.icon)').click();
    await p;
    return { max, ms, tris };
  })()`);
  check(gap.max < 600, `200k-triangle STL (${gap.tris} triangles) processed in ${gap.ms.toFixed(0)} ms, longest frame gap ${gap.max.toFixed(0)} ms (timing-sensitive)`);
  // apply to the simulator
  const m0 = await page.evaluate(() => sky3.model.mass);
  await page.click('.bv-bar .btn.primary');
  await sleep(600);
  const ap = await page.evaluate(() => ({ mass: sky3.model.mass, parts: sky3.params.parts ? sky3.params.parts.replaceGroups : null, items: sky3.params.parts?.items?.length, dirty: sky3.build.dirty, state: document.querySelector('.bv-state').textContent }));
  check(ap.parts && ap.parts.includes('battery') && Math.abs(ap.mass - m0 - 0.2) < 0.03 && !ap.dirty, `Apply: model mass ${m0.toFixed(3)} → ${ap.mass.toFixed(3)} kg, replaceGroups ${JSON.stringify(ap.parts)}, ${ap.items} items, ${ap.state}`);
  // optimizer: typical movable parts, solve, apply to the document
  await page.click('[data-btab="opt"]');
  await page.click('text=Typical movable parts');
  await page.click('.bv-pane .btn.primary:has-text("Solve")');
  await sleep(300);
  const op = await page.evaluate(() => ({ res: document.querySelector('.bv-pane .pill')?.textContent, rows: document.querySelectorAll('.bv-pane .panel:last-child tbody tr').length }));
  check(op.res === 'reached', `optimizer: ${op.res}, ${op.rows} part move(s) listed`);
  await shot('12c-optimizer');
  await page.click('.bv-pane .btn.primary:has-text("Apply to document")').catch(() => {});
  await sleep(300);
  // fly the applied design (Apply & fly), then suggestions with the flight
  await page.click('.bv-bar .btn:has-text("Apply & fly")');
  await sleep(300);
  await page.selectOption('#speed', '16');
  const tf = Date.now();
  while (Date.now() - tf < 150000) { if (await page.evaluate(() => !!sky3.summary)) break; await sleep(500); }
  const fl = await page.evaluate(() => ({ view: sky3.view, done: !!sky3.summary, crashed: sky3.sim.crashed, t: sky3.sim.state.t, parts: !!sky3.params.parts }));
  check(fl.view === 'sim' && fl.done && fl.parts, `Apply & fly: flew the CAD-parts design to the end (t ${fl.t.toFixed(0)} s${fl.crashed ? ', crashed' : ''}, ${((Date.now() - tf) / 1000).toFixed(0)} s wall)`);
  await page.click('.vtab[data-view="build"]');
  await page.click('[data-btab="sugg"]');
  const btnTxt = await page.textContent('.bv-pane .btn.primary');
  await page.click('.bv-pane .btn.primary');
  await page.waitForFunction(() => sky3.build.suggestions && sky3.build.suggestions.length > 0, null, { timeout: 20000 }).catch(() => {});
  const sg = await page.evaluate(() => ({ n: sky3.build.suggestions?.length || 0, cards: document.querySelectorAll('.bv-sg').length, apply: document.querySelectorAll('.bv-sg .btn.primary').length, note: document.querySelector('.bv-pane .panel p.muted')?.textContent || '' }));
  check(sg.n > 0 && sg.cards === sg.n && /flight/.test(btnTxt), `suggestions after the flight: ${sg.n} items (${sg.apply} with Apply) [${btnTxt}]`);
  await shot('12d-suggestions');
  // an aft CG (battery 150 mm aft, applied as a CAD document) gives a battery-move option; Apply fixes it, Ctrl+Z undoes it
  await page.click('[data-btab="files"]');
  await page.click('text=Remove CAD parts from the design');
  await sleep(500);
  check(await page.evaluate(() => !sky3.params.parts), 'Files tab: Remove CAD parts restores the generated mass model');
  await page.evaluate(() => { const p = sky3.build.doc.components.find((q) => q.name === 'battery'); sky3.build.movePart('battery', [-150, 0, 0]); return p.pos; });
  await page.click('.bv-bar .btn.primary');
  await sleep(500);
  const smAft = await page.evaluate(() => sky3.model.derived.staticMargin);
  await page.click('[data-btab="sugg"]');
  await page.click('.bv-pane .btn.primary');
  await page.waitForSelector('[data-sid="cg-move-battery"] .btn.primary', { timeout: 20000 }).catch(() => {});
  const hasMove = await page.$('[data-sid="cg-move-battery"] .btn.primary');
  if (hasMove) {
    await page.click('[data-sid="cg-move-battery"] .btn:has-text("Preview")');
    await sleep(200);
    await page.click('[data-sid="cg-move-battery"] .btn.primary');
    await sleep(800);
    const smFix = await page.evaluate(() => sky3.model.derived.staticMargin);
    await page.keyboard.press('Control+z');
    await sleep(800);
    const smUndo = await page.evaluate(() => sky3.model.derived.staticMargin);
    check(smAft < 0.05 && smFix >= 0.05 && Math.abs(smUndo - smAft) < 1e-9, `suggestion "move the battery": static margin ${(smAft * 100).toFixed(1)} → ${(smFix * 100).toFixed(1)} % MAC; Ctrl+Z back to ${(smUndo * 100).toFixed(1)} %`);
  } else check(false, `no cg-move-battery suggestion with an aft CG (SM ${(smAft * 100).toFixed(1)} %)`);
  // remove the CAD parts again for the rest of the test
  await page.click('[data-btab="files"]');
  await page.click('text=Remove CAD parts from the design');
  await sleep(500);
  check(await page.evaluate(() => !sky3.params.parts), 'design back to the generated mass model');
  // STL import with "replace everything": only the mesh masses fly (whole design), then back to the generated design
  await page.evaluate(`(() => { const buf = (${STL_IN_PAGE})(2000, 150, [-60, 0, 0]); window.__imp = sky3.build.importFile(new File([buf], 'whole airframe.stl')); })()`);
  await page.waitForSelector('.bv-dialog', { timeout: 15000 });
  await page.fill('.bv-dialog tbody input[type=number]', '7500');
  await page.selectOption('.bv-dialog select[title^="Add the mesh"]', 'replace');
  await page.click('.bv-dialog .btn.primary');
  await page.evaluate(() => window.__imp);
  await sleep(300);
  await page.click('text=Apply to simulator');
  await sleep(800);
  const rp = await page.evaluate(() => ({ mass: sky3.model.mass, rg: sky3.params.parts?.replaceGroups, on: sky3.build.doc.components.filter((p) => p.on).length, mode: sky3.build.applyMode }));
  check(Math.abs(rp.mass - 7.5) < 1e-6 && JSON.stringify(rp.rg) === '["*"]' && rp.on === 1 && rp.mode === 'all', `STL "replace everything": model mass ${rp.mass.toFixed(3)} kg, replaceGroups ${JSON.stringify(rp.rg)}, ${rp.on} part on, apply mode ${rp.mode}`);
  await page.click('[data-btab="files"]');
  await page.click('text=Remove CAD parts from the design');
  await sleep(500);
  await page.evaluate(() => { const s = document.querySelector('.bv-bar select[title^="What"]'); s.value = 'auto'; s.dispatchEvent(new Event('change')); });
  check(await page.evaluate(() => !sky3.params.parts && sky3.build.doc.components.every((p) => p.on)), 'design back to the generated mass model (all parts on)');

  // ---- Autonomy view: the pass-through template runs for a few seconds with no errors
  await page.click('.vtab[data-view="autonomy"]');
  await page.waitForFunction(() => sky3.autonomy, null, { timeout: 20000 });
  await page.evaluate(() => { sky3.autonomy.loadTemplate('pass'); sky3.autonomy.duration = 4; });
  await page.click('.av-bar .btn.primary');
  await page.waitForFunction(() => sky3.autonomy.run && sky3.autonomy.run.state !== 'running' && sky3.autonomy.run.state !== 'ready', null, { timeout: 60000 }).catch(() => {});
  const au = await page.evaluate(() => { const r = sky3.autonomy.run; return { state: r?.state, err: r?.error, t: r?.sim.state.t, lines: sky3.autonomy.lines.length, series: r ? [...r.series.keys()].length : 0, summary: !document.querySelector('.av-summary').hidden, cmd: document.querySelector('.av-cmd')?.textContent || '' }; });
  check(au.state === 'done' && !au.err && au.t >= 3.9 && au.lines >= 4 && au.series >= 3 && au.summary, `Autonomy: pass-through template ran ${au.t?.toFixed(1)} s, ${au.lines} console lines, ${au.series} plot series, summary shown${au.err ? ', error ' + au.err : ''}`);
  check(/^node scripts\/px4-sitl\.js run tilt-2p2 /.test(au.cmd), `PX4 command for the design: ${au.cmd}`);
  // an exception in user code stops the run with its line number
  await page.evaluate(() => { sky3.autonomy.code = 'function externalController(s, sim, dt, ctx) {\n  const a = null;\n  return a.b;\n}\n'; sky3.autonomy.duration = 2; });
  await page.click('.av-bar .btn.primary');
  await page.waitForFunction(() => sky3.autonomy.run && sky3.autonomy.run.state === 'error', null, { timeout: 20000 }).catch(() => {});
  const ae = await page.evaluate(() => ({ line: sky3.autonomy.run?.errorLine, box: document.querySelector('.av-error')?.textContent || '' }));
  check(ae.line === 3 && /Line 3/.test(ae.box), `user-code exception reported at line ${ae.line}: ${ae.box.slice(0, 80)}`);
  await page.evaluate(() => { sky3.autonomy.loadTemplate('pass'); });
  await shot('13-autonomy');
}

async function main() {
  fs.mkdirSync(OUT, { recursive: true });
  const bundleFile = path.join(root, 'dist/sky3-evtol-sim.html');
  let port = 0, server = null;
  if (!BUNDLE) {
    port = await freePort();
    server = spawn(process.execPath, [path.join(root, 'scripts/serve.js'), String(port)], { cwd: root, stdio: ['ignore', 'pipe', 'pipe'] });
  } else if (!fs.existsSync(bundleFile)) throw new Error('dist/sky3-evtol-sim.html missing: run node scripts/bundle.js first');
  let browser = null;
  try {
    if (server) await new Promise((resolve, reject) => {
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
    // the bundle must be fully self-contained: nothing but the file itself, data: and blob: URLs
    const netCalls = [];
    page.on('request', (r) => { const u = r.url(); if (BUNDLE && !/^(data:|blob:|about:)/.test(u) && u !== pageUrl) netCalls.push(u); });
    const shot = (name) => page.screenshot({ path: path.join(OUT, `ui3-${BUNDLE ? 'bundle-' : ''}${name}.png`) });
    const pageUrl = BUNDLE ? pathToFileURL(bundleFile).href : `http://127.0.0.1:${port}/`;
    const url = pageUrl;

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

    if (!VIEWS_ONLY) {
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
    check(await page.$eval('#placement-picker', (e) => e.hidden), 'motor-placement selector hidden for a preset other than tilt-2p2');
    await page.selectOption('#preset-select', 'tilt-2p2');
    await sleep(300);

    // ---- motor-placement study (tilt-2p2 only, docs/placement-study/PLAN.md §6): selector, every design builds, trims
    // and comes back from the hash; gallery cards; design JSON round trip; trade-study design set
    {
      const pk = await page.evaluate(() => ({ hidden: document.querySelector('#placement-picker').hidden, panel: document.querySelector('#placement-panel').hidden,
        opts: [...document.querySelectorAll('#placement-select option')].map((o) => o.value), study: sky3.placementApi?.primary || [] }));
      check(!pk.hidden && !pk.panel && pk.study.length === 11 && pk.study.every((id) => pk.opts.includes(id)) && pk.opts[0] === '',
        `motor-placement selector shown with tilt-2p2: ${pk.study.length} study designs + ${pk.opts.length - 1 - pk.study.length} sensitivity variants`);
      for (const id of pk.study) {
        await page.selectOption('#placement-select', id);
        await page.waitForFunction((pid) => sky3.placement === pid, id, { timeout: 5000 }).catch(() => {});
        const r = await page.evaluate(async () => ({ placement: sky3.placement, kind: sky3.modelKind, sim: sky3.simKind, rotors: sky3.model.rotors.length, mass: sky3.model.mass, hash: location.hash,
          why: document.querySelector('#placement-panel .pl-why')?.textContent || '', badge: document.querySelector('#placement-panel .pl-info .badge-crit')?.textContent || '',
          trim: await sky3.trimCheck() }));
        const tr = r.trim || {};
        check(r.placement === id && r.kind === 'real' && r.sim === 'real' && r.rotors >= 4 && r.hash === `#preset=tilt-2p2&placement=${id}` && r.why.length > 20 && r.badge
          && tr.hover?.feasible && tr.cruise?.feasible,
        `placement ${id} [${r.badge}]: ${r.mass.toFixed(3)} kg, ${r.rotors} rotors, hover ${tr.hover?.Pbus?.toFixed(0)} W, cruise ${tr.cruise?.Pbus?.toFixed(1)} W @ ${tr.cruise?.V} m/s${tr.error ? ' ' + tr.error : ''}`);
      }
      await shot('02b-placement');
      // the hash alone restores a placement (fresh navigation)
      await page.evaluate(() => { location.hash = '#preset=tilt-2p2&placement=low-boom'; });
      await page.waitForFunction(() => sky3.placement === 'low-boom', null, { timeout: 5000 }).catch(() => {});
      check(await page.evaluate(() => sky3.placement === 'low-boom' && document.querySelector('#placement-select').value === 'low-boom'), 'hash change loads the placement');
      // gallery: 11 placement cards with top views; a card loads its design
      await page.click('#btn-gallery');
      await sleep(300);
      const cards = await page.$$eval('.placement-card', (c) => c.map((x) => ({ id: x.dataset.placement, svg: !!x.querySelector('.pl-thumb svg'), badge: x.querySelector('.badge-crit')?.textContent, cur: x.classList.contains('current') })));
      check(cards.length === 11 && cards.every((c) => c.svg && c.badge) && cards.find((c) => c.cur)?.id === 'low-boom', `gallery shows ${cards.length} placement cards with top views (current: ${cards.find((c) => c.cur)?.id})`);
      await shot('02c-gallery-placements');
      await page.click('.placement-card[data-placement="swap-pusher"]');
      await page.waitForFunction(() => sky3.placement === 'swap-pusher', null, { timeout: 5000 }).catch(() => {});
      check(await page.evaluate(() => sky3.placement === 'swap-pusher' && document.querySelector('#gallery').hidden !== false), 'gallery card loads the placement');
      // design JSON: an edited placement design survives export → import on another preset byte-for-byte
      const rt = await page.evaluate(async () => {
        const p = JSON.parse(JSON.stringify(sky3.params));
        p.wing.span = +(p.wing.span + 0.1).toFixed(3);
        sky3.importDesign({ preset: 'tilt-2p2', placement: 'swap-pusher', params: p }); // edited design in place
        const text = sky3.designText();
        document.querySelector('#preset-select').value = 'osprey';
        document.querySelector('#preset-select').dispatchEvent(new Event('change'));
        const mid = sky3.presetId;
        sky3.importDesign(text);
        return { mid, same: sky3.designText() === text, placement: sky3.placement, span: sky3.params.wing.span, span0: sky3.presetParams.wing.span,
          mod: !document.querySelector('#placement-mod').hidden, reset: document.querySelector('.param-reset-all').textContent };
      });
      check(rt.mid === 'osprey' && rt.same && rt.placement === 'swap-pusher' && Math.abs(rt.span - rt.span0 - 0.1) < 1e-9 && rt.mod && /placement/.test(rt.reset),
        `design JSON round trip (edited swap-pusher via osprey): identical ${rt.same}, modified marker ${rt.mod}, '${rt.reset}'`);
      // back to the plain preset for the rest of the smoke test
      await page.selectOption('#placement-select', '');
      await sleep(300);
      const plain = await page.evaluate(() => ({ placement: sky3.placement, hash: location.hash, panel: document.querySelector('#placement-panel').hidden, reset: document.querySelector('.param-reset-all').textContent }));
      check(plain.placement === null && plain.hash === '#preset=tilt-2p2' && !plain.panel && /preset/.test(plain.reset), `plain tilt-2p2 preset again (${JSON.stringify(plain)})`);
    }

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
    // regression: the first Run click right after typing a value must start the mission (the input's blur commit used
    // to rebuild the model ~0.2 s later and silently stop the run)
    await span.fill(String((v0 + 0.2).toFixed(2)));
    await page.click('#btn-run');
    await sleep(800);
    const ra = await page.evaluate(() => ({ running: sky3.running, t: sky3.sim.state.t, span: sky3.params.wing.span }));
    check(ra.running && ra.t > 0, `Run right after an edit starts the mission (running ${ra.running}, t ${ra.t.toFixed(2)} s, span ${ra.span})`);
    await page.click('#btn-pause');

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
      rows = await page.$$eval('.trade-table tbody tr.trade-row', (r) => r.length);
      const running = await page.evaluate(() => /Evaluating|Scoring/.test(document.querySelector('.an-card.wide .card-head')?.textContent || ''));
      if (rows >= 7 && !running) break;
      await sleep(500);
    }
    check(rows === 7, `trade table filled (${rows} rows, ${((Date.now() - ta) / 1000).toFixed(1)} s)`);
    const gap = await page.evaluate(() => window.__maxGap);
    check(gap < 400, `UI stayed responsive during analysis (max frame gap ${gap.toFixed(0)} ms)`);
    const amode = await page.evaluate(() => sky3.analysis.mode);
    check(amode === 'worker', `analysis runs in a Web Worker (mode ${amode})`);
    await sleep(1500);
    const chip = await page.textContent('.an-header .chip');
    check(/full physics/.test(chip), `analysis back-end: ${chip}`);
    const canv = await page.evaluate(() => [...document.querySelectorAll('#view-analysis canvas')].map((c) => {
      const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 3; i < d.length; i += 28) if (d[i] > 0) n++; return n;
    }));
    check(canv.length >= 2 && canv.every((n) => n > 300), `power curve + corridor charts drawn (${canv.join(', ')})`);
    // design tab: endurance at the design cruise speed, V_be constrained, optional metrics
    const stats = await page.$$eval('.an-stats .stat', (e) => Object.fromEntries(e.map((x) => [x.querySelector('.stat-k').textContent, x.querySelector('.stat-v').textContent])));
    check(/m\/s/.test(stats['Design cruise'] || '') && /W/.test(stats['Cruise power'] || '') && /min/.test(stats['Cruise endurance'] || ''), `design stats at the design cruise speed: ${JSON.stringify(stats).slice(0, 220)}`);
    // trade table: sorted by rank, per-criterion breakdown opens on click, hard fails are flagged
    const ranks = await page.$$eval('.trade-table tbody tr.trade-row td.rank', (c) => c.map((x) => Number(x.textContent)));
    check(ranks.length === 7 && ranks.every((r, i) => i === 0 || r > ranks[i - 1]), `trade table sorted by rank (${ranks.join(',')})`);
    await page.click('.trade-table tbody tr.trade-row');
    await sleep(150);
    const det = await page.$$eval('.trade-table tr.detail .data-table.mini tbody tr', (r) => r.length);
    check(det >= 5, `row click opens the per-criterion breakdown (${det} criteria)`);
    const hf = await page.$$eval('.trade-table .badge-fail', (e) => e.length);
    console.log(`INFO  ${hf} design(s) flagged with hard fails`);
    const prof = await page.$('.profile-box select');
    if (prof) {
      const before = await page.$$eval('.w-row .w-val', (e) => e.map((x) => x.textContent).join('|'));
      const opts2 = await prof.$$eval('option', (o) => o.map((x) => x.value));
      const pick = opts2.find((v) => v === 'efficiency') || opts2.find((v) => v !== 'custom' && v !== 'balanced') || opts2.find((v) => v !== 'custom');
      await prof.selectOption(pick);
      await sleep(300);
      const after = await page.$$eval('.w-row .w-val', (e) => e.map((x) => x.textContent).join('|'));
      check(before !== after || opts2.length < 2, `weight profile '${pick}' changes the sliders (${after})`);
      // picking a profile re-renders the weight box, so the old <select> handle is detached: query it again
      const prof2 = await page.$('.profile-box select');
      check(await prof2.evaluate((s) => s === document.activeElement), 'profile selector keeps keyboard focus after the re-render');
      await prof2.selectOption('custom');
    } else console.log('INFO  no WEIGHT_PROFILES in tradestudy.js yet (profile selector not shown)');
    const reqRows = await page.$$eval('.req-table tbody tr', (r) => r.map((x) => [x.children[0].textContent, x.children[2].textContent]));
    check(reqRows.some(([id]) => id === 'SKY3-008') && reqRows.some(([id]) => id === 'SKY3-001'), `requirements table: ${reqRows.filter(([, st]) => st !== 'n/a').map(([id, st]) => `${id}:${st}`).join(' ')}`);
    await page.evaluate(() => { window.scrollTo(0, 0); document.querySelector('#view-analysis').scrollTop = 0; });
    await sleep(200);
    await shot('05-analysis');
    await page.evaluate(() => { const a = document.querySelector('#view-analysis'); a.scrollTop = 99999; document.scrollingElement.scrollTop = 99999; });
    await sleep(300);
    await shot('06-analysis-bottom');

    // ---- trade study over the tilt-2p2 placement designs (design-set selector), then back to the configurations
    {
      const sets = await page.$$eval('.set-select option', (o) => o.map((x) => x.value));
      check(['configs', 'placements', 'all'].every((s) => sets.includes(s)), `trade-study design sets: ${sets.join(', ')}`);
      await page.evaluate(() => { const a = document.querySelector('#view-analysis'); a.scrollTop = 0; document.scrollingElement.scrollTop = 0; });
      await page.selectOption('.set-select', 'placements');
      const tp = Date.now();
      let prow = 0;
      while (Date.now() - tp < 240000) {
        prow = await page.$$eval('.trade-table tbody tr.trade-row', (r) => r.length);
        const running = await page.evaluate(() => /Evaluating|Scoring/.test(document.querySelector('.an-card.wide .card-head')?.textContent || ''));
        if (prow >= 11 && !running) break;
        await sleep(500);
      }
      const pinfo = await page.evaluate(() => ({ badges: document.querySelectorAll('.trade-table tbody tr.trade-row .badge-crit').length, deltas: document.querySelectorAll('.trade-table tbody tr.trade-row .dv').length }));
      check(prow === 11 && pinfo.badges === 11 && pinfo.deltas > 10, `placement trade study: ${prow} rows, ${pinfo.badges} criterion badges, ${pinfo.deltas} Δ-vs-Reference values (${((Date.now() - tp) / 1000).toFixed(1)} s)`);
      await page.evaluate(() => document.querySelector('.trade-table')?.scrollIntoView({ block: 'start' }));
      await sleep(200);
      await shot('06b-analysis-placements');
      await page.selectOption('.set-select', 'configs');
      await sleep(800);
      const back = await page.$$eval('.trade-table tbody tr.trade-row', (r) => r.length);
      check(back === 7, `back to the configuration set: ${back} rows (cached)`);
    }

    } // !VIEWS_ONLY

    await buildAndAutonomy(page, shot);

    // ---- layout: no horizontal page scroll from 1024 px up (both views); stacked layout below
    await page.click('.vtab[data-view="analysis"]');
    for (const [w, h] of [[1024, 768], [1100, 800], [1280, 720], [1366, 768]]) {
      await page.setViewportSize({ width: w, height: h });
      await sleep(250);
      const o = await page.evaluate(() => ({ doc: document.documentElement.scrollWidth, body: document.body.scrollWidth, win: innerWidth,
        tb: document.querySelector('#toolbar').scrollWidth - document.querySelector('#toolbar').clientWidth, an: document.querySelector('#view-analysis').scrollWidth - document.querySelector('#view-analysis').clientWidth }));
      check(o.doc <= o.win && o.body <= o.win && o.tb <= 0 && o.an <= 0, `analysis view: no horizontal scroll at ${w}x${h} (${JSON.stringify(o)})`);
      if (w === 1024) await shot('08-analysis-1024');
    }
    await page.click('.vtab[data-view="sim"]');
    await sleep(500);
    for (const [w, h] of [[1024, 768], [1100, 800], [1240, 760], [1280, 720], [1366, 768], [1536, 864]]) {
      await page.setViewportSize({ width: w, height: h });
      await sleep(400);
      const o = await page.evaluate(() => ({ doc: document.documentElement.scrollWidth, body: document.body.scrollWidth, win: innerWidth, vp: document.querySelector('#viewport').clientHeight,
        tb: document.querySelector('#toolbar').scrollWidth - document.querySelector('#toolbar').clientWidth, top: document.querySelector('.topbar').scrollWidth - document.querySelector('.topbar').clientWidth,
        topH: Math.round(document.querySelector('.topbar').getBoundingClientRect().height), picker: !document.querySelector('#placement-picker').hidden }));
      // one-row top bar (48 px) with the tilt-2p2 motor-placement picker shown
      check(o.doc <= o.win && o.body <= o.win && o.tb <= 0 && o.top <= 0 && o.vp >= 150 && o.topH <= 56, `simulator view: no horizontal scroll at ${w}x${h}, 3-D viewport ${o.vp} px, one-row top bar (${JSON.stringify(o)})`);
      if (w === 1024) await shot('09-sim-1024');
    }
    // Build and Autonomy views: no horizontal scroll, one-row top bar, the 3-D / editor panes keep a usable size
    for (const view of ['build', 'autonomy']) {
      await page.click(`.vtab[data-view="${view}"]`);
      for (const [w, h] of [[1024, 768], [1280, 720], [1366, 768]]) {
        await page.setViewportSize({ width: w, height: h });
        await sleep(400);
        const o = await page.evaluate((v) => {
          const main = document.querySelector(`#view-${v}`);
          const pane = v === 'build' ? document.querySelector('.bv-canvas') : document.querySelector('.av-code');
          return { doc: document.documentElement.scrollWidth, body: document.body.scrollWidth, win: innerWidth, main: main.scrollWidth - main.clientWidth,
            top: document.querySelector('.topbar').scrollWidth - document.querySelector('.topbar').clientWidth, topH: Math.round(document.querySelector('.topbar').getBoundingClientRect().height),
            picker: !document.querySelector('#placement-picker').hidden, paneW: Math.round(pane.getBoundingClientRect().width), paneH: Math.round(pane.getBoundingClientRect().height) };
        }, view);
        check(o.doc <= o.win && o.body <= o.win && o.main <= 0 && o.top <= 0 && o.topH <= 56 && o.picker && o.paneW >= 300 && o.paneH >= 200,
          `${view} view: no horizontal scroll at ${w}x${h}, one-row top bar with the placement picker (${JSON.stringify(o)})`);
        if (w === 1024 || w === 1280) await shot(`12-${view}-${w}`);
      }
    }
    await page.click('.vtab[data-view="sim"]');
    await page.setViewportSize({ width: 820, height: 900 });
    await sleep(500);
    const st2 = await page.evaluate(() => ({ doc: document.documentElement.scrollWidth, win: innerWidth, vp: document.querySelector('#viewport').getBoundingClientRect().height, canScroll: document.scrollingElement.scrollHeight > innerHeight + 50 }));
    check(st2.doc <= st2.win && st2.vp >= 250 && st2.canScroll, `stacked layout at 820 px: no horizontal scroll, viewport ${st2.vp.toFixed(0)} px, page scrolls (${JSON.stringify(st2)})`);
    await shot('10-stacked-820');
    // phone width with a placement design loaded (placement picker + panel visible): no horizontal scroll in either view
    await page.selectOption('#placement-select', 'collective-shaft');
    await sleep(300);
    for (const view of ['sim', 'analysis']) {
      await page.setViewportSize({ width: 400, height: 860 });
      await page.click(`.vtab[data-view="${view}"]`);
      await sleep(500);
      const ph = await page.evaluate(() => {
        const over = [...document.querySelectorAll('body *')].filter((e) => { const r = e.getBoundingClientRect(); return r.width > 0 && r.right > innerWidth + 1 && getComputedStyle(e).position !== 'fixed' && !e.closest('[hidden]'); })
          .filter((e) => { for (let p = e.parentElement; p; p = p.parentElement) { const s = getComputedStyle(p); if (/(auto|scroll|hidden|clip)/.test(s.overflowX) && p.getBoundingClientRect().right <= innerWidth + 1) return false; } return true; });
        return { doc: document.documentElement.scrollWidth, body: document.body.scrollWidth, win: innerWidth, picker: !document.querySelector('#placement-picker').hidden,
          over: over.slice(0, 4).map((e) => `${e.tagName.toLowerCase()}${e.id ? '#' + e.id : ''}.${[...e.classList].join('.')}`) };
      });
      check(ph.doc <= ph.win && ph.body <= ph.win && ph.picker && ph.over.length === 0, `${view} view at 400 px with a placement loaded: no horizontal scroll (${JSON.stringify(ph)})`);
      await shot(`11-phone-400-${view}`);
    }
    await page.click('.vtab[data-view="sim"]');
    await page.selectOption('#placement-select', '');
    await page.setViewportSize({ width: 1280, height: 800 });
    await sleep(300);

    // ---- 1920x1080
    await page.setViewportSize({ width: 1920, height: 1080 });
    await sleep(800);
    await shot('07-1920');

    check(errors.length === 0, `no console errors / page errors${errors.length ? ': ' + errors.slice(0, 5).join(' | ') : ''}`);
    if (BUNDLE) {
      check(netCalls.length === 0, `bundle made no network requests${netCalls.length ? ': ' + netCalls.slice(0, 5).join(', ') : ''}`);
      await bundleVariants(browser);
    }
  } catch (e) {
    console.error(e);
    failures.push(`exception: ${e.message}`);
  } finally {
    if (browser) await browser.close().catch(() => {});
    if (server) server.kill();
  }
  if (failures.length) { console.log(`\nSMOKE FAILED (${failures.length})`); process.exit(1); }
  console.log('\nSMOKE OK');
  process.exit(0);
}

main();
