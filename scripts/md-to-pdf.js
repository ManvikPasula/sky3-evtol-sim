#!/usr/bin/env node
// Export a Markdown report (e.g. docs/DESIGN_COMPARISON_UPDATED_PHYSICS.md) to PDF.
//
//   node scripts/md-to-pdf.js <in.md> [out.pdf] [--html out.html] [--repo-url URL] [--paper Letter|A4]
//
// No npm dependencies: a small Markdown renderer for the subset the project's reports use
// (ATX headings, paragraphs, **bold**, *italic*, `code`, links, images, GitHub tables with
// alignment, nested ordered/unordered lists, fenced code, block quotes, horizontal rules),
// then Chromium (the pre-installed Playwright) prints the page. Images are embedded as data
// URIs (SVG figures stay vector in the PDF). Relative links to other repository files are
// rewritten to the GitHub blob URL so they still work from the PDF; #anchor links point at
// the GitHub-style heading slugs, which the PDF keeps as internal links.

import { readFileSync, writeFileSync, existsSync } from 'node:fs';
import { dirname, resolve, relative, extname } from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath, pathToFileURL } from 'node:url';

const REPO_ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const DEFAULT_REPO_URL = 'https://github.com/ManvikPasula/sky3-evtol-sim/blob/main';

// ---------------------------------------------------------------- inline markdown

const escHtml = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
const escAttr = (s) => escHtml(s).replace(/"/g, '&quot;');

/** GitHub heading slug: lower-case, drop punctuation except - and _, spaces -> '-'. */
export function slugify(text) {
  return text
    .replace(/<[^>]+>/g, '')
    .replace(/[*_`]/g, '')
    .replace(/\[([^\]]*)\]\([^)]*\)/g, '$1')
    .trim()
    .toLowerCase()
    .replace(/[^\p{L}\p{N}\s_-]/gu, '')
    .replace(/\s/g, '-');
}

function mimeOf(path) {
  const e = extname(path).toLowerCase();
  return { '.svg': 'image/svg+xml', '.png': 'image/png', '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.gif': 'image/gif', '.webp': 'image/webp' }[e] || 'application/octet-stream';
}

function makeInline(ctx) {
  const resolveHref = (href) => {
    if (/^(https?:|mailto:|#)/i.test(href)) return href;
    const [path, frag] = href.split('#');
    const abs = resolve(ctx.baseDir, path);
    const rel = relative(REPO_ROOT, abs).split('\\').join('/');
    if (rel.startsWith('..')) return href;
    return `${ctx.repoUrl}/${rel}${frag ? '#' + frag : ''}`;
  };
  const imageSrc = (src) => {
    if (/^(https?:|data:)/i.test(src)) return src;
    const abs = resolve(ctx.baseDir, src);
    if (!existsSync(abs)) {
      ctx.warnings.push(`missing image: ${src}`);
      return src;
    }
    return `data:${mimeOf(abs)};base64,${readFileSync(abs).toString('base64')}`;
  };

  return function inline(src) {
    // Protect code spans first so their contents are not parsed.
    const codes = [];
    let s = src.replace(/(`+)([\s\S]*?[^`])\1(?!`)/g, (_, _t, body) => {
      codes.push(`<code>${escHtml(body.trim() === '' ? body : body.replace(/^ (.*) $/, '$1'))}</code>`);
      return `\u0000C${codes.length - 1}\u0000`;
    });
    // Raw inline HTML we allow through: <br>, <sub>, <sup>, <kbd>.
    const raws = [];
    s = s.replace(/<\/?(br|sub|sup|kbd)\s*\/?>/gi, (m) => {
      raws.push(m);
      return `\u0000R${raws.length - 1}\u0000`;
    });
    s = escHtml(s);
    // Images, then links.
    s = s.replace(/!\[([^\]]*)\]\(([^)\s]+)(?:\s+&quot;([^&]*)&quot;)?\)/g, (_, alt, href) =>
      `<img src="${escAttr(imageSrc(href))}" alt="${escAttr(alt)}">`);
    s = s.replace(/\[([^\]]+)\]\(([^)\s]+)\)/g, (_, text, href) => `<a href="${escAttr(resolveHref(href))}">${text}</a>`);
    s = s.replace(/(^|[\s(])(https?:\/\/[^\s<)]+[^\s<).,;:])/g, (_, pre, url) => `${pre}<a href="${url}">${url}</a>`);
    // Emphasis (strong before em).
    s = s.replace(/\*\*(?=\S)([\s\S]*?\S)\*\*/g, '<strong>$1</strong>');
    s = s.replace(/(^|[^\w])__(?=\S)([\s\S]*?\S)__(?!\w)/g, '$1<strong>$2</strong>');
    s = s.replace(/(^|[^*\w])\*(?=[^\s*])([\s\S]*?[^\s*])\*(?!\*)/g, '$1<em>$2</em>');
    s = s.replace(/(^|[^\w])_(?=[^\s_])([\s\S]*?[^\s_])_(?!\w)/g, '$1<em>$2</em>');
    s = s.replace(/~~(?=\S)([\s\S]*?\S)~~/g, '<del>$1</del>');
    s = s.replace(/\u0000R(\d+)\u0000/g, (_, i) => raws[+i]);
    s = s.replace(/\u0000C(\d+)\u0000/g, (_, i) => codes[+i]);
    return s;
  };
}

// ---------------------------------------------------------------- blocks

const RE_FENCE = /^(\s*)(`{3,}|~{3,})\s*([\w+-]*)\s*$/;
const RE_HEAD = /^(#{1,6})\s+(.*?)\s*#*\s*$/;
const RE_HR = /^\s{0,3}([-*_])(\s*\1){2,}\s*$/;
const RE_LIST = /^(\s*)([-*+]|\d+[.)])\s+(.*)$/;
const RE_TABLE_SEP = /^\s*\|?\s*:?-{2,}:?\s*(\|\s*:?-{2,}:?\s*)*\|?\s*$/;

function splitRow(line) {
  let t = line.trim();
  if (t.startsWith('|')) t = t.slice(1);
  if (t.endsWith('|') && !t.endsWith('\\|')) t = t.slice(0, -1);
  const cells = [];
  let cur = '';
  let inCode = false;
  for (let i = 0; i < t.length; i++) {
    const c = t[i];
    if (c === '`') inCode = !inCode;
    if (c === '\\' && t[i + 1] === '|') { cur += '|'; i++; continue; }
    if (c === '|' && !inCode) { cells.push(cur.trim()); cur = ''; continue; }
    cur += c;
  }
  cells.push(cur.trim());
  return cells;
}

export function renderMarkdown(md, opts = {}) {
  const ctx = {
    baseDir: opts.baseDir || process.cwd(),
    repoUrl: (opts.repoUrl || DEFAULT_REPO_URL).replace(/\/$/, ''),
    warnings: [],
  };
  const inline = makeInline(ctx);
  const lines = md.replace(/\r\n?/g, '\n').split('\n');
  const slugCount = new Map();
  const toc = [];
  let title = null;

  function headingId(text) {
    const base = slugify(text);
    const n = slugCount.get(base) || 0;
    slugCount.set(base, n + 1);
    return n ? `${base}-${n}` : base;
  }

  function isBlockStart(line) {
    return RE_FENCE.test(line) || RE_HEAD.test(line) || RE_HR.test(line) || RE_LIST.test(line) || /^\s*>/.test(line) || /^\s*\|/.test(line);
  }

  function parseBlocks(ls) {
    const out = [];
    let i = 0;
    while (i < ls.length) {
      const line = ls[i];
      if (/^\s*$/.test(line)) { i++; continue; }

      let m = line.match(RE_FENCE);
      if (m) {
        const fence = m[2];
        const lang = m[3];
        const body = [];
        i++;
        while (i < ls.length && !ls[i].trim().startsWith(fence)) body.push(ls[i++]);
        i++;
        out.push(`<pre${lang ? ` class="lang-${escAttr(lang)}"` : ''}><code>${escHtml(body.join('\n'))}</code></pre>`);
        continue;
      }

      m = line.match(RE_HEAD);
      if (m) {
        const level = m[1].length;
        const text = m[2];
        const id = headingId(text);
        if (level === 1 && title === null) title = text.replace(/[*_`]/g, '');
        if (level <= 3) toc.push({ level, id, html: inline(text) });
        out.push(`<h${level} id="${escAttr(id)}">${inline(text)}</h${level}>`);
        i++;
        continue;
      }

      if (RE_HR.test(line)) { out.push('<hr>'); i++; continue; }

      if (/^\s*>/.test(line)) {
        const body = [];
        while (i < ls.length && /^\s*>/.test(ls[i])) body.push(ls[i++].replace(/^\s*>\s?/, ''));
        out.push(`<blockquote>${parseBlocks(body)}</blockquote>`);
        continue;
      }

      if (/^\s*\|/.test(line) && i + 1 < ls.length && RE_TABLE_SEP.test(ls[i + 1])) {
        const head = splitRow(line);
        const aligns = splitRow(ls[i + 1]).map((c) => (c.startsWith(':') && c.endsWith(':') ? 'center' : c.endsWith(':') ? 'right' : c.startsWith(':') ? 'left' : ''));
        i += 2;
        const rows = [];
        while (i < ls.length && /^\s*\|/.test(ls[i])) rows.push(splitRow(ls[i++]));
        const al = (k) => (aligns[k] ? ` style="text-align:${aligns[k]}"` : '');
        // A short cell without spaces (an id such as "WT-1", a design name such as `long-front-arm`) is kept on one
        // line instead of breaking at its hyphens.
        // Short code spans (design names) inside a cell do not break either; the cell can still wrap between them.
        const nw = (c) => (c && c.length <= 22 && !/\s/.test(c.replace(/`/g, '')) ? ' class="nw"' : '');
        const cell = (c) => inline(c).replace(/<code>([^<]{1,20})<\/code>/g, '<code class="nw">$1</code>');
        let h = '<table><thead><tr>' + head.map((c, k) => `<th${al(k)}>${inline(c)}</th>`).join('') + '</tr></thead><tbody>';
        for (const r of rows) {
          h += '<tr>' + head.map((_, k) => `<td${al(k)}${nw(r[k])}>${cell(r[k] ?? '')}</td>`).join('') + '</tr>';
        }
        out.push(h + '</tbody></table>');
        continue;
      }

      m = line.match(RE_LIST);
      if (m) {
        const baseIndent = m[1].length;
        const ordered = /\d/.test(m[2]);
        const start = ordered ? parseInt(m[2], 10) : 1;
        const items = [];
        while (i < ls.length) {
          const l = ls[i];
          const mm = l.match(RE_LIST);
          if (mm && mm[1].length === baseIndent && /\d/.test(mm[2]) === ordered) {
            items.push([mm[3]]);
            i++;
            continue;
          }
          if (/^\s*$/.test(l)) {
            // A blank line ends the list unless the next line continues it (indented or another item).
            const nxt = ls[i + 1];
            if (nxt !== undefined && (nxt.match(/^(\s*)/)[1].length > baseIndent || (RE_LIST.test(nxt) && nxt.match(RE_LIST)[1].length === baseIndent))) {
              items[items.length - 1].push('');
              i++;
              continue;
            }
            break;
          }
          const ind = l.match(/^(\s*)/)[1].length;
          if (ind > baseIndent) { items[items.length - 1].push(l.slice(Math.min(ind, baseIndent + 2))); i++; continue; }
          if (!isBlockStart(l)) { items[items.length - 1].push(l.trim()); i++; continue; } // lazy continuation
          break;
        }
        const tag = ordered ? 'ol' : 'ul';
        const startAttr = ordered && start !== 1 ? ` start="${start}"` : '';
        const lis = items.map((it) => {
          // First paragraph inline; any nested blocks (sub-lists, code) parsed as blocks.
          const firstPara = [];
          let k = 0;
          while (k < it.length && it[k].trim() !== '' && !(k > 0 && isBlockStart(it[k]))) firstPara.push(it[k++].trim());
          const rest = it.slice(k);
          const nested = rest.some((x) => x.trim());
          // An item whose text ends with ':' is a lead-in to its sub-list: keep the item on one page.
          const keep = nested && /:[*_]*\s*$/.test(firstPara.join(' ')) ? ' class="keep"' : '';
          return `<li${keep}>${inline(firstPara.join(' '))}${nested ? parseBlocks(rest) : ''}</li>`;
        });
        out.push(`<${tag}${startAttr}>${lis.join('')}</${tag}>`);
        continue;
      }

      // Paragraph (a paragraph made of a single image becomes a figure).
      const para = [];
      while (i < ls.length && !/^\s*$/.test(ls[i]) && !(para.length && isBlockStart(ls[i]))) para.push(ls[i++].trim());
      const text = para.join(' ');
      const imgs = text.match(/^(!\[[^\]]*\]\([^)]+\)\s*)+$/);
      if (imgs) {
        const list = text.match(/!\[[^\]]*\]\([^)]+\)/g);
        // A caption paragraph right after a single image ("*Figure N: ...*") becomes that figure's caption, so the
        // two stay on one page; the alt text is then used only as the image's alt attribute.
        let caption = null;
        if (list.length === 1) {
          let j = i;
          while (j < ls.length && /^\s*$/.test(ls[j])) j++;
          if (j < ls.length && /^\s*\*Figure\b/.test(ls[j])) {
            const cap = [];
            while (j < ls.length && !/^\s*$/.test(ls[j]) && !(cap.length && isBlockStart(ls[j]))) cap.push(ls[j++].trim());
            caption = cap.join(' ');
            i = j;
          }
        }
        for (const im of list) {
          const alt = im.match(/^!\[([^\]]*)\]/)[1];
          const fc = caption ? `<figcaption class="caption">${inline(caption)}</figcaption>` : alt ? `<figcaption>${inline(alt)}</figcaption>` : '';
          out.push(`<figure>${inline(im)}${fc}</figure>`);
        }
      } else {
        // A paragraph that is only bold text (a run-in heading) or that ends with ':' (a lead-in to a list or
        // table) is kept on the same page as the block after it.
        const keep = /^\*\*[^*]+\*\*$/.test(text) || /:\s*$/.test(text);
        out.push(`<p${keep ? ' class="keep-next"' : ''}>${inline(text).replace(/ {2,}$/, '')}</p>`);
      }
    }
    return out.join('\n');
  }

  const body = parseBlocks(lines);
  return { body, title, toc, warnings: ctx.warnings };
}

// ---------------------------------------------------------------- page

const CSS = `
@page { margin: 16mm 15mm 18mm 15mm; }
:root { --ink: #1b1b1b; --muted: #5a5a5a; --rule: #d4d4d4; --head: #f2f2f2; --accent: #1f4e8c; }
html { -webkit-print-color-adjust: exact; print-color-adjust: exact; }
body { font-family: -apple-system, 'Segoe UI', 'DejaVu Sans', 'Liberation Sans', Arial, sans-serif; color: var(--ink);
  font-size: 9.6pt; line-height: 1.42; margin: 0; background: #fff; }
h1 { font-size: 19pt; line-height: 1.2; margin: 0 0 10pt; color: #111; }
h2 { font-size: 14pt; margin: 18pt 0 6pt; padding-bottom: 3pt; border-bottom: 1px solid var(--rule); break-after: avoid; }
h3 { font-size: 11.5pt; margin: 13pt 0 4pt; break-after: avoid; }
h4, h5, h6 { font-size: 10pt; margin: 10pt 0 3pt; break-after: avoid; }
p { margin: 0 0 6.5pt; orphans: 3; widows: 3; }
p.keep-next { break-after: avoid; }
a { color: var(--accent); text-decoration: none; }
strong { font-weight: 650; }
code { font-family: 'DejaVu Sans Mono', 'Liberation Mono', Consolas, monospace; font-size: 0.88em; background: #f4f4f4; padding: 0 2px; border-radius: 2px; }
pre { background: #f6f6f6; border: 1px solid #e3e3e3; border-radius: 3px; padding: 6pt 8pt; font-size: 8pt; line-height: 1.35;
  white-space: pre-wrap; word-break: break-word; break-inside: avoid; }
pre code { background: none; padding: 0; font-size: inherit; }
ul, ol { margin: 0 0 6.5pt; padding-left: 16pt; }
li { margin: 0 0 2.5pt; }
li > ul, li > ol { margin: 2pt 0 0; }
blockquote { margin: 0 0 7pt; padding: 4pt 9pt; border-left: 3px solid var(--rule); color: #333; background: #fafafa; }
blockquote p:last-child { margin-bottom: 0; }
hr { border: 0; border-top: 1px solid var(--rule); margin: 12pt 0; }
table { border-collapse: collapse; width: 100%; margin: 4pt 0 9pt; font-size: 8.1pt; line-height: 1.3; break-inside: auto; }
thead { display: table-header-group; }
tr { break-inside: avoid; }
tbody tr:first-child { break-after: avoid; }
tbody tr:last-child { break-before: avoid; }
th, td { border: 1px solid var(--rule); padding: 2.6pt 4pt; vertical-align: top; text-align: left; }
th { background: var(--head); font-weight: 650; }
tbody tr:nth-child(even) td { background: #fbfbfb; }
td code, th code { font-size: 0.92em; }
figure { margin: 6pt 0 10pt; break-inside: avoid; text-align: center; }
figure img { max-width: 100%; max-height: 212mm; height: auto; }
figcaption { font-size: 8.2pt; color: var(--muted); margin-top: 3pt; }
figcaption.caption { font-size: 8.8pt; color: var(--ink); text-align: left; margin-top: 5pt; }
li.keep { break-inside: avoid; }
td.nw, td code.nw { white-space: nowrap; }
img { max-width: 100%; }
.doc-meta { color: var(--muted); font-size: 8.4pt; margin: -4pt 0 12pt; }
`;

export function buildHtml(md, opts = {}) {
  const r = renderMarkdown(md, opts);
  const title = opts.title || r.title || 'Report';
  const meta = opts.meta ? `<div class="doc-meta">${escHtml(opts.meta)}</div>` : '';
  // Put the meta line right after the first h1.
  const body = meta ? r.body.replace(/(<\/h1>)/, `$1\n${meta}`) : r.body;
  const html = `<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>${escHtml(title)}</title><style>${CSS}</style></head>
<body>
${body}
</body></html>`;
  return { html, title, warnings: r.warnings, toc: r.toc };
}

async function main() {
  const args = process.argv.slice(2);
  const flag = (name) => {
    const k = args.indexOf(name);
    if (k < 0) return null;
    const v = args[k + 1];
    args.splice(k, 2);
    return v;
  };
  const htmlOut = flag('--html');
  const repoUrl = flag('--repo-url') || DEFAULT_REPO_URL;
  const paper = flag('--paper') || 'Letter';
  const meta = flag('--meta');
  const [inPath, outArg] = args;
  if (!inPath) {
    console.error('usage: node scripts/md-to-pdf.js <in.md> [out.pdf] [--html out.html] [--repo-url URL] [--paper Letter|A4] [--meta "line under the title"]');
    process.exit(2);
  }
  const absIn = resolve(inPath);
  const outPath = resolve(outArg || absIn.replace(/\.md$/i, '') + '.pdf');
  const md = readFileSync(absIn, 'utf8');
  const { html, title, warnings } = buildHtml(md, { baseDir: dirname(absIn), repoUrl, meta });
  for (const w of warnings) console.warn('warning:', w);
  if (htmlOut) writeFileSync(htmlOut, html);

  const require = createRequire(import.meta.url);
  let chromium;
  try {
    ({ chromium } = require('playwright'));
  } catch {
    console.error('Playwright is not installed; write the HTML with --html and print it from a browser instead.');
    process.exit(1);
  }
  const browser = await chromium.launch();
  try {
    const page = await browser.newPage();
    await page.setContent(html, { waitUntil: 'load' });
    await page.emulateMedia({ media: 'print' });
    await page.pdf({
      path: outPath,
      format: paper,
      printBackground: true,
      displayHeaderFooter: true,
      headerTemplate: '<div></div>',
      footerTemplate: `<div style="width:100%;font-size:7pt;color:#777;padding:0 15mm;display:flex;justify-content:space-between;font-family:Arial,sans-serif">
        <span>${escHtml(title)}</span><span><span class="pageNumber"></span> / <span class="totalPages"></span></span></div>`,
      margin: { top: '16mm', bottom: '18mm', left: '15mm', right: '15mm' },
      outline: true,
      tagged: true,
    });
  } finally {
    await browser.close();
  }
  console.log(`wrote ${relative(process.cwd(), outPath) || outPath}`);
}

if (import.meta.url === pathToFileURL(process.argv[1] || '').href) {
  main().catch((e) => {
    console.error(e);
    process.exit(1);
  });
}
