// Comment and indentation stripper for the single-file bundle (scripts/bundle.js). Node and browser safe, no deps.
//
//   stripComments(code, { indent = true }) -> code without // and /* */ comments, blank lines, trailing blanks and (with
//                                             indent) leading indentation
//   moreDeclarators(code, from)           -> the 2nd, 3rd, … names of a `const a = …, b = …;` list (bundle exports)
//
// A small JavaScript tokenizer, so comment markers inside strings, template literals (including nested ${ … }
// expressions) and regular-expression literals are left alone. Regex vs division: a `/` starts a regex unless the
// previous significant token ends an expression (identifier, number, string, `)`, `]`, `}`) and is not a keyword that
// precedes an expression (return, typeof, case, …). `}` and `)` are treated as ending an expression, so a regex
// literal directly after a block's closing brace or an `if (…)` head would be misread as division; the app's sources
// do not use that form (tests/ui-bundle.test.js checks every bundled module compiles after stripping and that the
// stripped worker answers like the commented one).
// A block comment that spans lines becomes a line break (a line terminator inside a comment counts for automatic
// semicolon insertion), any other comment a space. Text inside strings and template literals is copied verbatim.

const KEYWORD_BEFORE_EXPR = new Set(['return', 'typeof', 'instanceof', 'in', 'of', 'new', 'delete', 'void', 'throw', 'case', 'do', 'else', 'yield', 'await']);
const isIdent = (c) => (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c === '_' || c === '$' || c > '\x7f';

/**
 * @param {string} code JavaScript source (module body or script)
 * @param {{indent?: boolean}} [opts] indent: also drop leading indentation (default true)
 */
export function stripComments(code, { indent = true } = {}) {
  const n = code.length;
  let out = '';
  let i = 0;
  let lastSig = '';      // last significant (non-space, non-comment) character emitted in code
  let lastWord = '';     // last identifier / keyword emitted in code
  const braces = [];     // template-literal nesting: 'tpl' entries mark the `${` that opened an expression, 'b' a plain {
  let lineStart = true;  // at the start of an output line (code state): skip indentation

  const emitCode = (s) => { out += s; };
  const newline = () => {
    // trailing blanks off, at most one blank line kept away (none: consecutive newlines collapse)
    let k = out.length;
    while (k > 0 && (out[k - 1] === ' ' || out[k - 1] === '\t')) k--;
    out = out.slice(0, k);
    if (out.length && out[out.length - 1] !== '\n') out += '\n';
    lineStart = true;
  };
  const regexAllowed = () => {
    if (!lastSig) return true;
    if (lastSig === ')' || lastSig === ']' || lastSig === '}' || lastSig === '"' || lastSig === "'" || lastSig === '`') return false;
    if (isIdent(lastSig)) return KEYWORD_BEFORE_EXPR.has(lastWord);
    return true;
  };

  // copy a quoted string starting at i (code[i] is the quote)
  const copyString = () => {
    const q = code[i];
    let j = i + 1;
    while (j < n && code[j] !== q) {
      if (code[j] === '\\') j++;
      else if (code[j] === '\n') break; // unterminated: let the engine report it
      j++;
    }
    emitCode(code.slice(i, j + 1));
    i = j + 1;
    lastSig = q; lastWord = '';
  };
  // copy template text from i (just after ` or a closing } of ${…}) up to and including the closing ` or the next ${
  const copyTemplateText = () => {
    let j = i;
    while (j < n) {
      const c = code[j];
      if (c === '\\') { j += 2; continue; }
      if (c === '`') { emitCode(code.slice(i, j + 1)); i = j + 1; lastSig = '`'; lastWord = ''; lineStart = false; return; }
      if (c === '$' && code[j + 1] === '{') { emitCode(code.slice(i, j + 2)); i = j + 2; braces.push('tpl'); lastSig = '{'; lastWord = ''; lineStart = false; return; }
      j++;
    }
    emitCode(code.slice(i)); i = n;
  };
  const copyRegex = () => {
    let j = i + 1, cls = false;
    while (j < n) {
      const c = code[j];
      if (c === '\\') { j += 2; continue; }
      if (c === '\n') break;
      if (cls) { if (c === ']') cls = false; } else if (c === '[') cls = true; else if (c === '/') break;
      j++;
    }
    j++;
    while (j < n && isIdent(code[j])) j++; // flags
    emitCode(code.slice(i, j));
    i = j;
    lastSig = ')'; lastWord = ''; // a regex literal ends an expression
  };

  while (i < n) {
    const c = code[i];
    if (c === '\n') { newline(); i++; continue; }
    if (c === '\r') { i++; continue; }
    if (c === ' ' || c === '\t') {
      if (!(lineStart && indent)) { if (out[out.length - 1] !== ' ' || !indent) emitCode(c); }
      i++;
      continue;
    }
    if (c === '/' && code[i + 1] === '/') {
      while (i < n && code[i] !== '\n') i++;
      continue;
    }
    if (c === '/' && code[i + 1] === '*') {
      const end = code.indexOf('*/', i + 2);
      const stop = end < 0 ? n : end + 2;
      const multi = code.slice(i, stop).includes('\n');
      i = stop;
      if (multi) newline(); else if (!lineStart && out[out.length - 1] !== ' ') emitCode(' ');
      continue;
    }
    lineStart = false;
    if (c === '"' || c === "'") { copyString(); continue; }
    if (c === '`') { emitCode('`'); i++; copyTemplateText(); continue; }
    if (c === '/') {
      if (regexAllowed()) { copyRegex(); continue; }
      emitCode(c); i++; lastSig = c; lastWord = ''; continue;
    }
    if (c === '{') { braces.push('b'); emitCode(c); i++; lastSig = c; lastWord = ''; continue; }
    if (c === '}') {
      const top = braces.pop();
      emitCode(c); i++;
      if (top === 'tpl') { copyTemplateText(); continue; }
      lastSig = c; lastWord = '';
      continue;
    }
    if (isIdent(c)) {
      let j = i + 1;
      while (j < n && isIdent(code[j])) j++;
      const w = code.slice(i, j);
      emitCode(w);
      i = j;
      lastSig = w[w.length - 1]; lastWord = w;
      continue;
    }
    emitCode(c); i++; lastSig = c; lastWord = '';
  }
  newline();
  return out;
}

/**
 * Further names of a `const a = …, b = …, c = …;` declaration list, scanning from just after the first name to the
 * statement's end (a `;` at bracket depth 0, or a line break at depth 0 that does not follow a `,` / `=`).
 * Strings, template literals and comments are skipped; destructuring declarators are not supported.
 */
export function moreDeclarators(code, from) {
  const names = [];
  let depth = 0, i = from, last = '';
  while (i < code.length) {
    const c = code[i];
    if (c === '"' || c === "'" || c === '`') {
      const q = c; i++;
      while (i < code.length && code[i] !== q) { if (code[i] === '\\') i++; i++; }
      i++; last = q; continue;
    }
    if (c === '/' && code[i + 1] === '/') { const e = code.indexOf('\n', i); i = e < 0 ? code.length : e; continue; }
    if (c === '/' && code[i + 1] === '*') { const e = code.indexOf('*/', i + 2); i = e < 0 ? code.length : e + 2; continue; }
    if (c === '(' || c === '[' || c === '{') depth++;
    else if (c === ')' || c === ']' || c === '}') { depth--; if (depth < 0) break; }
    else if (depth === 0 && c === ';') break;
    else if (depth === 0 && c === '\n' && last !== ',' && last !== '=') break;
    else if (depth === 0 && c === ',') {
      const m = /^\s*([\w$]+)\s*=(?!=)/.exec(code.slice(i + 1, i + 200));
      if (m) names.push(m[1]);
    }
    if (!/\s/.test(c)) last = c;
    i++;
  }
  return names;
}
