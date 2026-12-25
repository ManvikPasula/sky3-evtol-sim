// Motor-placement study in the browser UI (docs/placement-study/PLAN.md §6, extension E9): DOM-free helpers.
//
//   makePlacementApi(placementsModule, getPreset)  normalised view of src/vehicle/placements.js (null when unusable)
//   resolveDesign(req, { presetIds, api })          (preset, placement) request from the URL hash / storage / an import
//                                                   → { preset, placement, notice }; unknown placement ids fall back to
//                                                   the reference with a notice (PLAN §6)
//   designDocument / designJSON                    the design JSON written by Export: { preset, placement, params }
//   parseDesignImport(obj, { presetIds, configOf, api })  accepts that document, the top-bar export ({ presetId, params,
//                                                   … }) and a bare params object → { preset, placement, params, notice }
//   mergeImportedParams(base, params)              base preset keys first, imported values win (byte-stable round trip)
//   compareEntry(params, id, card)                 a placement design as a trade-study entry (id 'tilt-2p2@<id>')
//   topViewSvg(model, opts)                        top-view thumbnail (SVG string) from model.geometry.parts
//
// Nothing here touches the DOM, so tests/ui-placement.test.js runs it under Node.

export const PLACEMENT_BASE = 'tilt-2p2';

/** Criterion tags of the selection (PLAN §2.2) → badge class suffix and tooltip. */
export const CRITERION_INFO = Object.freeze({
  P: { cls: 'p', title: 'Chosen for flight / aerodynamic performance' },
  M: { cls: 'm', title: 'Chosen for easier / more robust manufacturing' },
  'P+M': { cls: 'pm', title: 'Chosen for both performance and manufacturing' },
  '—': { cls: 'ref', title: 'Baseline of every pairwise comparison' },
});
export const criterionInfo = (c) => CRITERION_INFO[c] || CRITERION_INFO['—'];

/**
 * Normalised placement API, or null when the registry or the preset loader cannot build a placement design
 * (mock back-end, older presets.js without 'tilt-2p2@<id>' ids).
 */
export function makePlacementApi(mod, getPreset) {
  if (!mod || !mod.PLACEMENTS || !Array.isArray(mod.PLACEMENT_IDS) || typeof getPreset !== 'function') return null;
  const base = mod.PLACEMENT_BASE || PLACEMENT_BASE;
  try {
    const p = getPreset(`${base}@ref`);
    if (!p || p.placement !== 'ref') return null;
  } catch { return null; }
  const primary = [...mod.PLACEMENT_IDS];
  const sensitivity = Array.isArray(mod.PLACEMENT_SENSITIVITY_IDS) ? [...mod.PLACEMENT_SENSITIVITY_IDS] : [];
  const cardOf = (id) => {
    const e = mod.PLACEMENTS[id];
    return e ? { id, name: e.name, criterion: e.criterion, summary: e.summary, why: e.why, kind: e.kind, of: e.of ?? null, trimOnly: !!e.trimOnly } : null;
  };
  return {
    base, primary, sensitivity,
    has: (id) => typeof id === 'string' && Object.prototype.hasOwnProperty.call(mod.PLACEMENTS, id),
    card: cardOf,
    cards: (withSensitivities = false) => (withSensitivities ? [...primary, ...sensitivity] : primary).map(cardOf),
    get: (id) => getPreset(`${base}@${id}`),
  };
}

/** 'tilt-2p2@wingtip-tilt' → { base, placement }; a plain id → placement null. */
export function splitDesignId(id) {
  const s = String(id ?? '');
  const k = s.indexOf('@');
  return k < 0 ? { base: s, placement: null } : { base: s.slice(0, k), placement: s.slice(k + 1) || null };
}

/** Design id used by the analysis / compare views: 'tilt-2p2@<placement>' or the plain preset id. */
export const designId = (preset, placement) => (placement ? `${preset}@${placement}` : preset);

/**
 * Resolve a requested design. req = { preset, placement } (preset may itself be 'tilt-2p2@<id>').
 * Returns { preset (null when unknown: the caller picks its default), placement (null = the plain preset), notice }.
 */
export function resolveDesign(req = {}, { presetIds = [], api = null } = {}) {
  let { base: preset, placement: fromId } = splitDesignId(req.preset);
  let placement = req.placement || fromId || null;
  let notice = null;
  if (!preset || !presetIds.includes(preset)) preset = null;
  if (placement) {
    if (!api) { notice = `Motor placements are not available with this back-end ('${placement}' ignored).`; placement = null; }
    else if (preset !== null && preset !== api.base) { notice = `Motor placement '${placement}' applies to ${api.base} only; ignored.`; placement = null; }
    else if (!api.has(placement)) { notice = `Unknown motor placement '${placement}': loaded the reference placement instead.`; placement = 'ref'; }
    if (placement && preset === null) preset = api.base;
  }
  return { preset, placement, notice };
}

/** The design document written by Export (PLAN §6): { preset, placement, params } (placement null for a plain preset). */
export function designDocument({ preset, placement = null, params }) {
  return { preset, placement: placement || null, params };
}
export const designJSON = (doc) => `${JSON.stringify(doc, null, 2)}\n`;

/**
 * Parse an imported JSON object. Accepted: the design document, the top-bar export ({ presetId, params, … }) and a
 * bare params object. The preset comes from the document, else from params.id / params.config; the placement from the
 * document, else params.placement. configOf(presetId) → that preset's config (for matching a renamed design).
 * Throws on an object that is not a design.
 */
export function parseDesignImport(obj, { presetIds = [], configOf = () => null, api = null } = {}) {
  if (!obj || typeof obj !== 'object' || Array.isArray(obj)) throw new Error('not a design / params object');
  const isDoc = obj.params && typeof obj.params === 'object' && !Array.isArray(obj.params);
  const params = isDoc ? obj.params : obj;
  let preset = isDoc ? (obj.preset ?? obj.presetId ?? null) : null;
  let placement = isDoc && Object.prototype.hasOwnProperty.call(obj, 'placement') ? obj.placement : params.placement ?? null;
  const fromParams = splitDesignId(params.id);
  if (!preset || !presetIds.includes(splitDesignId(preset).base)) {
    preset = presetIds.includes(fromParams.base) ? fromParams.base : presetIds.find((id) => params.config && configOf(id) === params.config) || null;
  }
  if (!preset) throw new Error('the parameters do not match any preset configuration');
  if (!placement && fromParams.placement) placement = fromParams.placement;
  const r = resolveDesign({ preset, placement }, { presetIds, api });
  return { preset: r.preset, placement: r.placement, params, notice: r.notice };
}

/**
 * Imported params on top of the preset / placement they were made from: the base's keys keep their order and every
 * imported top-level value replaces the base value (a complete exported params object therefore comes back
 * byte-identical; an older or partial file is completed from the base).
 */
export function mergeImportedParams(base, params) {
  const out = { ...JSON.parse(JSON.stringify(base || {})), ...JSON.parse(JSON.stringify(params || {})) };
  return out;
}

/**
 * A placement design as an entry of the trade study / compare list: id 'tilt-2p2@<id>' (unique rows), name = the
 * placement name, `recommended` kept only on the reference (the flag marks the team's main design). The builder and
 * the analysis read params.config, never params.id, so the physics is unchanged.
 */
export function compareEntry(params, id, card) {
  const p = JSON.parse(JSON.stringify(params));
  p.id = designId(PLACEMENT_BASE, id);
  p.name = card ? `${card.name}` : p.name;
  p.recommended = id === 'ref' ? !!p.recommended : false;
  return p;
}

/**
 * Number of leaf values that differ between two params objects (the "modified" marker): numbers within a relative
 * 1e-9 count as equal (the editor's unit round trip), arrays and objects are compared element-wise, a key present on
 * one side only counts once per leaf.
 */
export function diffCount(a, b) {
  const same = (x, y) => (typeof x === 'number' && typeof y === 'number'
    ? Math.abs(x - y) <= 1e-9 * Math.max(1, Math.abs(x), Math.abs(y)) : x === y);
  const leaves = (v) => (v !== null && typeof v === 'object' ? Object.values(v).reduce((n, x) => n + leaves(x), 0) || 1 : 1);
  const walk = (x, y) => {
    const ox = x !== null && typeof x === 'object', oy = y !== null && typeof y === 'object';
    if (!ox && !oy) return same(x, y) ? 0 : 1;
    if (!ox || !oy || Array.isArray(x) !== Array.isArray(y)) return Math.max(leaves(x), leaves(y));
    let n = 0;
    for (const k of new Set([...Object.keys(x), ...Object.keys(y)])) {
      if (!(k in x)) n += x[k] === undefined && y[k] === undefined ? 0 : leaves(y[k]);
      else if (!(k in y)) n += leaves(x[k]);
      else n += walk(x[k], y[k]);
    }
    return n;
  };
  return walk(a ?? {}, b ?? {});
}

// ------------------------------------------------------------------------------------------ top-view thumbnail
const num = (x, d) => (Number.isFinite(x) ? x : d);
const r1 = (x) => Math.round(x * 10) / 10;
const norm = (v) => { const n = Math.hypot(v[0], v[1], v[2]) || 1; return [v[0] / n, v[1] / n, v[2] / n]; };

/** Aft chord direction of a panel in the body frame: −x projected onto the panel plane. */
function aftDir(normal) {
  const n = norm(normal || [0, 0, 1]);
  // u = a − n (n·a) with a = [−1, 0, 0], n·a = −n_x
  const u = [-1 + n[0] * n[0], n[1] * n[0], n[2] * n[0]];
  const L = Math.hypot(u[0], u[1], u[2]);
  return L > 1e-6 ? [u[0] / L, u[1] / L, u[2] / L] : [-1, 0, 0];
}

const isLifting = (sf, rc, tc) => (sf && sf.group ? ['wing', 'canard', 'rearwing'].includes(sf.group) : Math.max(rc, tc) > 0.18);

export const THUMB_COLORS = Object.freeze({
  wing: '#cbd5e1', tail: '#94a3b8', flap: '#e3a857', fuselage: '#e2e8f0', boom: '#64748b', shaft: '#a78bfa',
  tilt: '#38bdf8', lift: '#f59e0b', cruise: '#34d399', gear: '#475569',
});

/**
 * Top view (x forward = up, y right = right) of a built model as an SVG string. Rotor discs are drawn in the δ = 0
 * (hover) pose, projected (a canted disc becomes an ellipse); tilting rotors blue, fixed lift rotors amber, others green;
 * a dashed disc outline marks a pusher. opts = { width, height, pad, title }.
 */
export function topViewSvg(model, { width = 240, height = 160, pad = 6, title = null } = {}) {
  const parts = model?.geometry?.parts || [];
  const rotors = model?.rotors || [];
  const surfaces = model?.surfaces || [];
  const pts = [];
  const add = (x, y) => { if (Number.isFinite(x) && Number.isFinite(y)) pts.push([x, y]); };
  const shapes = [];
  for (const p of parts) {
    if (p.type === 'panel' && p.rootLE && p.tipLE) {
      const u = aftDir(p.normal);
      const rc = num(p.rootChord, 0.1), tc = num(p.tipChord, rc);
      const quad = [p.rootLE, p.tipLE, [p.tipLE[0] + u[0] * tc, p.tipLE[1] + u[1] * tc], [p.rootLE[0] + u[0] * rc, p.rootLE[1] + u[1] * rc]];
      quad.forEach((q) => add(q[0], q[1]));
      const vertical = Math.abs(norm(p.normal || [0, 0, 1])[2]) < 0.5;
      shapes.push({ z: vertical ? 3 : 1, kind: 'poly', pts: quad, fill: vertical ? THUMB_COLORS.tail : (isLifting(surfaces[p.surface], rc, tc) ? THUMB_COLORS.wing : THUMB_COLORS.tail), stroke: vertical ? THUMB_COLORS.tail : null, sw: vertical ? 2 : 0 });
    } else if (p.type === 'flap' && p.hingeRoot && p.hingeTip) {
      const u = aftDir(p.normal);
      const rc = num(p.rootChord, 0.03), tc = num(p.tipChord, rc);
      const quad = [p.hingeRoot, p.hingeTip, [p.hingeTip[0] + u[0] * tc, p.hingeTip[1] + u[1] * tc], [p.hingeRoot[0] + u[0] * rc, p.hingeRoot[1] + u[1] * rc]];
      const vertical = Math.abs(norm(p.normal || [0, 0, 1])[2]) < 0.5;
      shapes.push({ z: vertical ? 3.5 : 1.5, kind: 'poly', pts: quad, fill: THUMB_COLORS.flap, stroke: vertical ? THUMB_COLORS.flap : null, sw: vertical ? 2 : 0 });
    } else if (p.type === 'fuselage' && p.length > 0) {
      const c = p.center || [0, 0, 0];
      add(c[0] + p.length / 2, c[1] + num(p.width, 0.15) / 2); add(c[0] - p.length / 2, c[1] - num(p.width, 0.15) / 2);
      shapes.push({ z: 2, kind: 'fus', c, L: p.length, W: num(p.width, 0.15) });
    } else if (p.type === 'boom' && p.start && p.end) {
      add(p.start[0], p.start[1]); add(p.end[0], p.end[1]);
      if (p.role === 'crossShaft' && p.chord > 0) {
        const c = p.chord, xs = 0.3 * c;
        const quad = [[p.start[0] + xs, p.start[1]], [p.end[0] + xs, p.end[1]], [p.end[0] + xs - c, p.end[1]], [p.start[0] + xs - c, p.start[1]]];
        shapes.push({ z: 2.5, kind: 'poly', pts: quad, fill: THUMB_COLORS.shaft, stroke: null, sw: 0 });
      } else shapes.push({ z: 2.6, kind: 'line', a: p.start, b: p.end, w: 2 * num(p.radius, 0.0125), color: p.role === 'crossShaft' ? THUMB_COLORS.shaft : THUMB_COLORS.boom });
    } else if (p.type === 'prop' && p.hub) {
      const r = rotors[p.rotor] || {};
      const R = num(p.radius, num(r.R, 0.2));
      const a = norm(p.axis || r.axis || [0, 0, -1]);
      const ah = Math.hypot(a[0], a[1]);
      add(p.hub[0] + R, p.hub[1] + R); add(p.hub[0] - R, p.hub[1] - R);
      const role = (r.tiltServo ?? p.servo ?? -1) >= 0 ? 'tilt' : (r.role === 'cruise' || Math.abs(a[2]) < 0.5 ? 'cruise' : 'lift');
      // projected disc: semi-axis R·|a_z| along the axis' horizontal component, R across it; screen direction of that
      // component = (a_y, −a_x) (screen x = body y, screen y = −body x), so the SVG rotation is atan2(−a_x, a_y)
      shapes.push({ z: 5, kind: 'disc', c: p.hub, rx: R * Math.abs(a[2]), ry: R, deg: ah > 1e-6 ? (Math.atan2(-a[0], a[1]) * 180) / Math.PI : 0, flat: ah > 1e-3, color: THUMB_COLORS[role], pusher: !!r.pusher });
    } else if (p.type === 'gear' && Array.isArray(p.points)) {
      for (const q of p.points) { add(q[0], q[1]); shapes.push({ z: 4, kind: 'dot', c: q, color: THUMB_COLORS.gear }); }
    }
  }
  if (!pts.length) return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${width} ${height}" width="${width}" height="${height}" role="img"></svg>`;
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const [x, y] of pts) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  // fit: screen-x ← body y (span), screen-y ← −body x (forward up)
  const s = Math.min((width - 2 * pad) / Math.max(y1 - y0, 1e-3), (height - 2 * pad) / Math.max(x1 - x0, 1e-3));
  const cxB = (x0 + x1) / 2, cyB = (y0 + y1) / 2;
  const X = (y) => r1(width / 2 + (y - cyB) * s), Y = (x) => r1(height / 2 - (x - cxB) * s);
  const out = [];
  shapes.sort((a, b) => a.z - b.z);
  for (const sh of shapes) {
    if (sh.kind === 'poly') {
      out.push(`<polygon points="${sh.pts.map((q) => `${X(q[1])},${Y(q[0])}`).join(' ')}" fill="${sh.fill}"${sh.stroke ? ` stroke="${sh.stroke}" stroke-width="${sh.sw}" stroke-linejoin="round"` : ''}/>`);
    } else if (sh.kind === 'fus') {
      const w = Math.max(sh.W * s, 2), l = Math.max(sh.L * s, 2);
      out.push(`<rect x="${r1(X(sh.c[1]) - w / 2)}" y="${r1(Y(sh.c[0]) - l / 2)}" width="${r1(w)}" height="${r1(l)}" rx="${r1(w / 2)}" fill="${THUMB_COLORS.fuselage}"/>`);
    } else if (sh.kind === 'line') {
      out.push(`<line x1="${X(sh.a[1])}" y1="${Y(sh.a[0])}" x2="${X(sh.b[1])}" y2="${Y(sh.b[0])}" stroke="${sh.color}" stroke-width="${r1(Math.max(1.5, sh.w * s))}" stroke-linecap="round"/>`);
    } else if (sh.kind === 'disc') {
      const cx = X(sh.c[1]), cy = Y(sh.c[0]);
      const attrs = `fill="${sh.color}" fill-opacity="0.22" stroke="${sh.color}" stroke-width="1.2"${sh.pusher ? ' stroke-dasharray="3 2"' : ''}`;
      if (sh.flat) {
        out.push(`<ellipse cx="${cx}" cy="${cy}" rx="${r1(Math.max(sh.rx * s, 1))}" ry="${r1(sh.ry * s)}" transform="rotate(${r1(sh.deg)} ${cx} ${cy})" ${attrs}/>`);
      } else out.push(`<circle cx="${cx}" cy="${cy}" r="${r1(sh.ry * s)}" ${attrs}/>`);
      out.push(`<circle cx="${cx}" cy="${cy}" r="1.6" fill="${sh.color}"/>`);
    } else if (sh.kind === 'dot') {
      out.push(`<circle cx="${X(sh.c[1])}" cy="${Y(sh.c[0])}" r="1.4" fill="${sh.color}"/>`);
    }
  }
  const t = title ? `<title>${String(title).replace(/[<&>"]/g, (c) => ({ '<': '&lt;', '&': '&amp;', '>': '&gt;', '"': '&quot;' })[c])}</title>` : '';
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${width} ${height}" width="${width}" height="${height}" role="img" class="topview">${t}${out.join('')}</svg>`;
}
