// scripts/placement-performance/figures.mjs — static SVG figures of results/performance.md: diverging stacked bars of
// the hover and cruise power decompositions (components in % of the reference's bus power; positive = costs power) and the
// exploratory composite figure (energy small multiples with the paired 90 % interval, G12 recoveries with Wilson intervals).
// Palette = the repository figure palette (scripts/placement-figures.js; categorical slots 1-7 of the validated default
// order), light surface only (static image). Pure functions; generate.mjs writes the files.
const INK = '#191919', INK2 = '#5c5c5c', GRID = '#e7e7e7', AXIS = '#b5b5b5', SURFACE = '#ffffff';
export const SLOTS = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2'];
const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
const r2 = (x) => Math.round(x * 100) / 100;
const text = (x, y, s, o = {}) => `<text x="${r2(x)}" y="${r2(y)}" font-size="${o.size ?? 12}" text-anchor="${o.anchor ?? 'start'}" fill="${o.fill ?? INK2}" font-weight="${o.weight ?? 400}"${o.italic ? ' font-style="italic"' : ''} dominant-baseline="${o.base ?? 'alphabetic'}">${esc(s)}</text>`;
const rect = (x, y, w, h, fill, o = {}) => `<rect x="${r2(x)}" y="${r2(y)}" width="${r2(Math.max(0, w))}" height="${r2(Math.max(0, h))}" fill="${fill}"${o.rx ? ` rx="${o.rx}"` : ''}${o.stroke ? ` stroke="${o.stroke}" stroke-width="${o.sw ?? 1}"` : ''}/>`;
const line = (x1, y1, x2, y2, stroke, w = 1, dash = null) => `<line x1="${r2(x1)}" y1="${r2(y1)}" x2="${r2(x2)}" y2="${r2(y2)}" stroke="${stroke}" stroke-width="${w}"${dash ? ` stroke-dasharray="${dash}"` : ''}/>`;
function niceTicks(lo, hi, n = 6) {
  const raw = (hi - lo) / n, mag = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map((k) => k * mag).find((s) => s >= raw);
  const out = []; for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(6));
  return out;
}
// rows: [{ label, sub, parts: {component: pct}, total, group }], comps: [{ key, label }]
export function divergingStack({ title, subtitle, rows, comps, note }) {
  const W = 980, left = 210, right = 120, rowH = 30, barH = 16;
  const nLeg = comps.reduce((a, c) => a + 26 + c.label.length * 6.3, 120), top = 96 + (nLeg > W - 32 ? 18 : 0);
  const groups = []; for (const r of rows) if (!groups.includes(r.group)) groups.push(r.group);
  const gapH = 22, H = top + rows.length * rowH + (groups.length - 1) * gapH + 86;
  let lo = 0, hi = 0;
  for (const r of rows) { let p = 0, n = 0; for (const c of comps) { const v = r.parts[c.key] || 0; if (v > 0) p += v; else n += v; } lo = Math.min(lo, n, r.total); hi = Math.max(hi, p, r.total); }
  lo = Math.floor(lo - 0.5); hi = Math.ceil(hi + 0.5);
  const x = (v) => left + ((v - lo) / (hi - lo)) * (W - left - right);
  let b = '';
  // legend (one row above the plot)
  let lx = 16, ly = 66;
  const items = comps.map((c, i) => ({ w: 26 + c.label.length * 6.3, draw: (x0, y0) => rect(x0, y0 - 10, 12, 12, SLOTS[i], { rx: 2 }) + text(x0 + 17, y0, c.label, { size: 11, fill: INK2 }) }));
  items.push({ w: 120, draw: (x0, y0) => `<path d="M${r2(x0 + 6)} ${r2(y0 - 9)}l5 5l-5 5l-5 -5z" fill="${INK}"/>` + text(x0 + 17, y0, 'total Δ (label)', { size: 11 }) });
  let legendRows = 1;
  for (const it of items) { if (lx + it.w > W - 16) { lx = 16; ly += 18; legendRows++; } b += it.draw(lx, ly); lx += it.w; }
  const plotTop = top - 8, plotBot = H - 70;
  for (const t of niceTicks(lo, hi)) { b += line(x(t), plotTop, x(t), plotBot, t === 0 ? AXIS : GRID, t === 0 ? 1.2 : 1); b += text(x(t), plotBot + 16, `${t > 0 ? '+' : t < 0 ? '−' : ''}${Math.abs(t)}`, { size: 11, anchor: 'middle' }); }
  b += text((left + W - right) / 2, plotBot + 34, '% of the reference bus power (positive = more power)', { size: 11, anchor: 'middle' });
  let y = top, g0 = rows[0]?.group;
  for (const r of rows) {
    if (r.group !== g0) { y += gapH; g0 = r.group; b += text(16, y - 8, r.group, { size: 11, fill: INK, weight: 600 }); }
    else if (r === rows[0] && r.group) b += text(16, y - 8, r.group, { size: 11, fill: INK, weight: 600 });
    const cy = y + rowH / 2;
    b += text(left - 10, cy + 4, r.label, { size: 12, anchor: 'end', fill: INK });
    let pos = 0, neg = 0;
    comps.forEach((c, i) => {
      const v = r.parts[c.key] || 0; if (Math.abs(v) < 1e-9) return;
      if (v > 0) { const x0 = x(pos), x1 = x(pos + v); b += rect(x0 + (pos > 0 ? 1 : 0), cy - barH / 2, x1 - x0 - (pos > 0 ? 1 : 0), barH, SLOTS[i]); pos += v; }
      else { const x1 = x(neg), x0 = x(neg + v); b += rect(x0, cy - barH / 2, x1 - x0 - (neg < 0 ? 1 : 0), barH, SLOTS[i]); neg += v; }
    });
    const tx = x(r.total);
    b += `<path d="M${r2(tx)} ${r2(cy - 7)}l6 7l-6 7l-6 -7z" fill="${INK}" stroke="${SURFACE}" stroke-width="1.5"/>`;
    const lab = `${r.total >= 0 ? '+' : '−'}${Math.abs(r.total).toFixed(2)} %`;
    b += text(Math.max(x(pos), tx) + 10, cy + 4, lab, { size: 11, fill: INK });
    y += rowH;
  }
  if (note) b += text(16, H - 14, note, { size: 10.5, italic: true });
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" font-family="system-ui, -apple-system, 'Segoe UI', sans-serif" role="img" aria-label="${esc(title)}">\n<title>${esc(title)}</title>\n${rect(0, 0, W, H, SURFACE)}\n${text(16, 24, title, { size: 16, fill: INK, weight: 600 })}\n${text(16, 42, subtitle, { size: 12 })}\n${b}\n</svg>\n`;
}

// Exploratory composites against their atoms: small multiples of Δ % with the paired 90 % interval (one panel per energy
// row, own x-axis each) and a bar panel of the G12 tilt-rotor-failure recoveries with 95 % Wilson intervals.
// rows: [{ label, kind: 'atom' | 'composite' | 'ref', d, lo, hi }]; bars: [{ label, kind, k, n, seeds }]
const KIND = { atom: SLOTS[0], composite: SLOTS[1], ref: INK2 };
const wilson = (k, n, z = 1.96) => { const p = k / n, d = 1 + (z * z) / n, c = (p + (z * z) / (2 * n)) / d, h = (z * Math.sqrt((p * (1 - p)) / n + (z * z) / (4 * n * n))) / d; return [Math.max(0, c - h), Math.min(1, c + h)]; };
const fmtS = (v, d = 2) => `${v >= 0 ? '+' : '−'}${Math.abs(v).toFixed(d)}`;
export function compositeFigure({ title, subtitle, panels, bars, barsTitle, note }) {
  const W = 980, left = 150, gap = 18, rowH = 26, top = 104;
  const nRows = panels[0].rows.length, pw = (W - left - 16 - gap * (panels.length - 1)) / panels.length;
  const panelH = nRows * rowH, axisY = top + panelH + 4;
  const barTop = axisY + 78, barRowH = 22, barLeft = left, barW = W - barLeft - 150;
  const notes = note ? [].concat(note) : [];
  const H = barTop + bars.length * barRowH + 48 + 14 * notes.length;
  let b = '';
  // legend
  let lx = 16; const ly = 66;
  for (const [k, lab] of [['atom', 'atom (campaign verdict, seeds 0 / 5 / 9)'], ['composite', 'composite (exploratory, seeds 1 / 6 / 11, never scored)'], ['ref', 'reference']]) {
    b += `<circle cx="${lx + 6}" cy="${ly - 4}" r="5" fill="${KIND[k]}"/>` + text(lx + 16, ly, lab, { size: 11 }); lx += 30 + lab.length * 6.1;
  }
  // row labels
  panels[0].rows.forEach((r, i) => { b += text(left - 10, top + i * rowH + rowH / 2 + 4, r.label, { size: 12, anchor: 'end', fill: INK }); });
  panels.forEach((p, j) => {
    const x0 = left + j * (pw + gap);
    let lo = Math.min(0, ...p.rows.flatMap((r) => [r.lo ?? r.d, r.d])), hi = Math.max(0, ...p.rows.flatMap((r) => [r.hi ?? r.d, r.d]));
    const pad = 0.08 * (hi - lo || 1); lo -= pad; hi += pad;
    const ticks = niceTicks(lo, hi, 4); lo = Math.min(lo, ticks[0]); hi = Math.max(hi, ticks[ticks.length - 1]);
    const x = (v) => x0 + 6 + ((v - lo) / (hi - lo)) * (pw - 12);
    b += text(x0 + 6, top - 22, p.title, { size: 12, fill: INK, weight: 600 }) + text(x0 + 6, top - 8, p.sub, { size: 10.5 });
    for (const t of ticks) { b += line(x(t), top, x(t), axisY, t === 0 ? AXIS : GRID, t === 0 ? 1.2 : 1); b += text(x(t), axisY + 14, `${t > 0 ? '+' : t < 0 ? '−' : ''}${Math.abs(t)}`, { size: 10.5, anchor: 'middle' }); }
    p.rows.forEach((r, i) => {
      const cy = top + i * rowH + rowH / 2, c = KIND[r.kind];
      if (Number.isFinite(r.lo) && Number.isFinite(r.hi)) b += line(x(r.lo), cy, x(r.hi), cy, c, 2) + line(x(r.lo), cy - 4, x(r.lo), cy + 4, c, 2) + line(x(r.hi), cy - 4, x(r.hi), cy + 4, c, 2);
      b += `<circle cx="${r2(x(r.d))}" cy="${r2(cy)}" r="4.5" fill="${c}" stroke="${SURFACE}" stroke-width="2"/>`;
      const lab = fmtS(r.d), right = x(Math.max(r.hi ?? r.d, r.d)) + 6, leftEnd = x(Math.min(r.lo ?? r.d, r.d)) - 6;
      b += right + 40 < x0 + pw ? text(right, cy + 4, lab, { size: 10.5, fill: INK }) : leftEnd - 40 > x0 ? text(leftEnd, cy + 4, lab, { size: 10.5, fill: INK, anchor: 'end' }) : text(x(r.d) + 7, cy - 6, lab, { size: 10.5, fill: INK });
    });
  });
  b += text((left + W - 16) / 2, axisY + 30, 'Δ % of the reference (dot = Δ; whiskers = paired 90 % interval; each panel has its own axis)', { size: 11, anchor: 'middle' });
  // bars
  b += text(16, barTop - 26, barsTitle, { size: 12, fill: INK, weight: 600 });
  const bx = (v) => barLeft + v * barW;
  for (const t of [0, 0.25, 0.5, 0.75, 1]) { b += line(bx(t), barTop - 6, bx(t), barTop + bars.length * barRowH, t === 0 ? AXIS : GRID, t === 0 ? 1.2 : 1); b += text(bx(t), barTop + bars.length * barRowH + 14, `${Math.round(100 * t)} %`, { size: 10.5, anchor: 'middle' }); }
  bars.forEach((r, i) => {
    const cy = barTop + i * barRowH + barRowH / 2, c = KIND[r.kind], p = r.k / r.n, [wl, wh] = wilson(r.k, r.n);
    b += text(barLeft - 10, cy + 4, r.label, { size: 12, anchor: 'end', fill: INK });
    if (p > 0) b += `<path d="M${r2(bx(0))} ${r2(cy - 6)}h${r2(Math.max(0, bx(p) - bx(0) - 4))}a4 4 0 0 1 4 4v4a4 4 0 0 1 -4 4h${r2(-Math.max(0, bx(p) - bx(0) - 4))}z" fill="${c}"/>`;
    b += line(bx(wl), cy, bx(wh), cy, INK, 1.2) + line(bx(wl), cy - 4, bx(wl), cy + 4, INK, 1.2) + line(bx(wh), cy - 4, bx(wh), cy + 4, INK, 1.2);
    b += text(bx(Math.max(p, wh)) + 8, cy + 4, `${r.k}/${r.n} (${Math.round(100 * p)} %)${r.seeds ? `, seeds ${r.seeds}` : ''}`, { size: 10.5, fill: INK });
  });
  notes.forEach((t, k) => { b += text(16, H - 14 - 14 * (notes.length - 1 - k), t, { size: 10.5, italic: true }); });
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" font-family="system-ui, -apple-system, 'Segoe UI', sans-serif" role="img" aria-label="${esc(title)}">\n<title>${esc(title)}</title>\n${rect(0, 0, W, H, SURFACE)}\n${text(16, 24, title, { size: 16, fill: INK, weight: 600 })}\n${text(16, 42, subtitle, { size: 12 })}\n${b}\n</svg>\n`;
}
