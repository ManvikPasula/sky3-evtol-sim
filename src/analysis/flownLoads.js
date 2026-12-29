// flownLoads.js — structural loads from the flown time history (opt-in simulator option `loads`), against the
// preliminary sizing of src/analysis/structures.js.
//
//   PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27): the loads come from the simulator, the allowables
//   from beam / thin-wall screening formulas. Use it to find the governing manoeuvres and to compare designs and missions.
//
// SECTIONS
//   boom / pod-beam / tail-boom roots (the pieces of structures.js: cantilevers clamped at the wing LE / TE or the
//   fuselage): free body of everything outboard of the root —
//     rotor aerodynamic force F (thrust + H-force) and hub moment at the current hub, the motor reaction torque
//     −s(Q + JΩ̇)·a, the gyroscopic reaction −ω × (s J Ω a) of the spinning rotor, and the inertia + weight of every mass
//     point (−m f_p, f_p = f_cg + α × r + ω × (ω × r): the specific force at the point; rotor masses of tilting rotors
//     turn with the rotor about its pivot).
//     M_root = Σ (r_k − r_root) × F_k + Σ M_k  → bending |M_⊥| (perpendicular to the member axis), torsion M·e, shear |F_⊥|.
//   main-wing root (y = 0, right half): every wing strip of the right wing (aero force at the strip), the right-side wing
//     items, the pieces with their rotors and masses, and the wing-mounted rotors (tilt-wing / nacelle rotors), as above → flapwise bending (about body x), chordwise (about z),
//     torsion (about y).
//   gear: per-contact forces (physics/ground.js contactForces) act on the piece a leg is attached to (or on the wing
//   half / fuselage); total normal force → landing load factor n = N / W.
//
// ALLOWABLES. Bending stress is linear in the moment, so each section's allowable bending moment (limit, FoS included)
// follows from structures.js: M_allow = M_LC (1 + MoS_LC) of its bending cases (T = 0), the smallest over the cases.
// Flown margin MoS_flown = M_allow / M_peak − 1 (≥ 0 passes). The wing root uses the root station's governing case.
//
// FATIGUE (screening). Rainflow counting (ASTM E1049 four-point) of each bending-moment history after a 1 %-of-M_allow
// hysteresis gate; damage-equivalent load DEL_m = (Σ n_i ΔM_i^m / N_eq)^(1/m) for N_eq = 1 Hz × flight time (m = 10,
// CFRP; DEL at m = 4 for metal fittings also reported), and Miner damage per flight with a Basquin line through the
// ultimate moment M_ult = FoS · M_allow at one cycle, mean stress by Goodman: M_a,eq = M_a / (1 − |M_m| / M_ult),
// N = (M_ult / M_a,eq)^m. Flights to failure = 1 / damage.

import { structuralLayout, analyzeStructures, structuresInputs, FACTORS } from './structures.js';
import { contactForces } from '../physics/ground.js';
import { qRotateInv, qRotate } from '../core/math.js';
import { registerLoadsMonitor } from '../sim/simulator.js';

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add3 = (a, b) => { a[0] += b[0]; a[1] += b[1]; a[2] += b[2]; };
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];

function rotateTo(a0, a) {
  // rotation matrix taking unit a0 to unit a (Rodrigues about a0 × a)
  const v = cross(a0, a), s = norm(v), c = dot(a0, a);
  if (s < 1e-9) return c > 0 ? null : [[-1, 0, 0], [0, -1, 0], [0, 0, 1]];
  const k = scale(v, 1 / s), K = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]];
  const K2 = K.map((r) => [0, 1, 2].map((j) => r[0] * K[0][j] + r[1] * K[1][j] + r[2] * K[2][j]));
  return [0, 1, 2].map((i) => [0, 1, 2].map((j) => (i === j ? 1 : 0) + s * K[i][j] + (1 - c) * K2[i][j]));
}
const mv = (R, v) => [dot(R[0], v), dot(R[1], v), dot(R[2], v)];

/** ASTM E1049 rainflow: cycles [{ range, mean, count }] (count 1 or 0.5) of a turning-point series. */
export function rainflow(series) {
  const tp = turningPoints(series, 0);
  const out = [], st = [];
  for (const x of tp) {
    st.push(x);
    while (st.length >= 3) {
      const X = Math.abs(st[st.length - 1] - st[st.length - 2]), Y = Math.abs(st[st.length - 2] - st[st.length - 3]);
      if (X < Y) break;
      if (st.length === 3) { out.push({ range: Y, mean: (st[0] + st[1]) / 2, count: 0.5 }); st.shift(); }
      else { out.push({ range: Y, mean: (st[st.length - 2] + st[st.length - 3]) / 2, count: 1 }); st.splice(st.length - 3, 2); }
    }
  }
  for (let i = 0; i + 1 < st.length; i++) out.push({ range: Math.abs(st[i + 1] - st[i]), mean: (st[i + 1] + st[i]) / 2, count: 0.5 });
  return out.filter((c) => c.range > 0);
}

/** Turning points (peaks / valleys) with a hysteresis gate (changes smaller than `gate` are ignored). */
export function turningPoints(series0, gate = 0) {
  const out = [];
  const series = series0.filter(Number.isFinite);   // a NaN sample (e.g. at a solver failure) must not void the series
  if (!series.length) return out;
  let last = series[0], dir = 0, ext = series[0];
  out.push(last);
  for (let i = 1; i < series.length; i++) {
    const x = series[i];
    if (dir === 0) { if (Math.abs(x - last) > gate) { dir = Math.sign(x - last); ext = x; } continue; }
    if ((dir > 0 && x > ext) || (dir < 0 && x < ext)) ext = x;
    else if (Math.abs(x - ext) > gate) { out.push(ext); last = ext; dir = -dir; ext = x; }
  }
  if (dir !== 0) out.push(ext);
  return out;
}

/** DEL (m) and Basquin/Goodman damage of a cycle list against the ultimate moment Mult. */
export function fatigueOf(cycles, durationS, Mult, m = 10) {
  const Neq = Math.max(1, durationS);
  let s = 0, s4 = 0, D = 0;
  for (const c of cycles) {
    s += c.count * c.range ** m; s4 += c.count * c.range ** 4;
    const Ma = c.range / 2, Mm = Math.abs(c.mean);
    const Meq = Mm < Mult ? Ma / (1 - Mm / Mult) : Infinity;
    D += Meq === Infinity ? Infinity : c.count * (Meq / Mult) ** m;
  }
  return { DEL: (s / Neq) ** (1 / m), DEL4: (s4 / Neq) ** (1 / 4), m, damage: D, flightsToFailure: D > 0 ? 1 / D : Infinity, cycles: cycles.reduce((a, c) => a + c.count, 0) };
}

/**
 * Time-history loads monitor.
 * @param {object} model buildVehicle output
 * @param {object} [o] { structures: analyzeStructures result (computed when absent, ≈ 1 s), m: Wöhler exponent (10),
 *   keepHistory: true (moment histories for rainflow), gateFrac: 0.01 }
 */
export class FlownLoads {
  constructor(model, o = {}) {
    this.model = model;
    this.o = { m: 10, keepHistory: true, gateFrac: 0.01, ...o };
    const L = structuralLayout(model);
    this.layout = L;
    const st = o.structures || analyzeStructures(model, structuresInputs(model));
    this.structures = st;
    const cg = model.cgDatum, B = (q) => [q[0] - cg[0], q[1] - cg[1], q[2] - cg[2]];
    this.W = model.mass * 9.80665;
    const byId = Object.fromEntries((st.pieces || []).map((q) => [q.id, q]));
    const rotorsRest = model.rotors.map((r) => ({ axis: r.axis.slice(), pivot: r.pivot ? r.pivot.slice() : null, tilt: r.tiltServo >= 0 }));
    this.rotorsRest = rotorsRest;
    const rotorPointOf = (pc, r) => pc.points.find((p) => p.kind !== 'tube' && p.name.includes(r.name));
    this.sections = L.pieces.map((pc) => {
      const res = byId[pc.id];
      const bend = (res?.lcBuilt || []).filter((c) => !c.T && c.M > 0 && Number.isFinite(c.mos));
      const Mallow = bend.length ? Math.min(...bend.map((c) => c.M * (1 + c.mos))) : null;
      const gov = bend.length ? bend.reduce((a, c) => (c.M * (1 + c.mos) < a.M * (1 + a.mos) ? c : a)) : null;
      const rotorIdx = pc.rotors.map((r) => r.i);
      const tiltPts = new Set(pc.rotors.filter((r) => r.tilting).map((r) => rotorPointOf(pc, r)).filter(Boolean));
      return {
        id: pc.id, kind: pc.role, root: B([pc.rootX, pc.y, pc.z]), e: [pc.dir, 0, 0], rotorIdx,
        points: pc.points.map((p) => ({ m: p.m, r: B([p.x, p.y, pc.z - (p.h || 0)]), rotor: tiltPts.has(p) ? pc.rotors.find((r) => rotorPointOf(pc, r) === p).i : -1 })),
        Mallow, govLC: gov ? `${gov.lc} ${gov.label}` : null, side: Math.sign(pc.y),
      };
    });
    // gear contacts → the piece (or wing half) they load
    this.contacts = model.contacts || [];
    const pieceOfContact = this.contacts.map((ct) => {
      const d = [ct.pos[0] + cg[0], ct.pos[1] + cg[1]];
      const k = L.pieces.findIndex((pc) => pc.gear.some((g) => Math.abs(g.x - d[0]) < 0.06 && Math.abs(g.y - d[1]) < 0.06));
      return k;
    });
    this.sections.forEach((sec, k) => { sec.contacts = pieceOfContact.map((pk, i) => (pk === k ? i : -1)).filter((i) => i >= 0); });
    const fusHalf = (model.params?.fuselage?.width ?? 0.2) / 2;
    this._wingContacts = this.contacts.map((ct, i) => (pieceOfContact[i] < 0 && ct.pos[1] + cg[1] > fusHalf ? i : -1)).filter((i) => i >= 0);
    this._ctDetails = [];
    // main-wing root (right half)
    const wg = L.wg;
    this.wingSurfaces = model.surfaces.map((s, i) => ({ i, s })).filter(({ s }) => s.group === 'wing' && /-R$|right/i.test(s.name)).map(({ i }) => i);
    const root = st.wing?.stations?.[0];
    const Mw = root && Math.abs(root.M) > 0 ? Math.abs(root.M) * (1 + (root.mosBuilt ?? 0)) : null;
    // wing-mounted rotors (no boom piece) on the right half of the main wing: nearer the main wing than a rear wing
    const pr = model.params || {};
    const xRear = pr.rearWing && Number.isFinite(pr.rearWing.x) ? pr.rearWing.x : null;
    const wingRotors = L.rotors.filter((r) => !r.piece && r.hub[1] > fusHalf && (xRear == null || Math.abs(r.hub[0] - wg.xSpar(r.hub[1])) < Math.abs(r.hub[0] - xRear))).map((r) => r.i);
    this.wing = this.wingSurfaces.length ? {
      root: B([wg.xSpar(0), 0, wg.zAt(0)]), Mallow: Mw, govLC: root?.lcM ?? null,
      items: L.wingItems.filter((q) => q.y > 0).map((q) => ({ m: q.m, r: B([q.x, q.y, q.z]) })),
      pieces: this.sections.filter((s) => s.side > 0), rotors: wingRotors,
    } : null;
    this.nLimit = st.conditions?.nL ?? null;
    this.reset();
  }

  reset() {
    const mk = () => ({ Mb: 0, tMb: 0, Mt: 0, F: 0, hist: [] });
    this.peak = { sections: this.sections.map(mk), wing: { Mflap: 0, tFlap: 0, Mchord: 0, Mt: 0, hist: [] }, gearN: 0, tGear: 0, nMax: -Infinity, nMin: Infinity, gyroMax: 0, gyroRotor: null };
    this.t0 = null; this.t1 = 0;
    this.last = null;
  }

  /** Loads at one instant: ev (model.evaluate), state (simulator state). Returns { sections: [{ Mb, Mt, F }], wing, gearN }. */
  loadsAt(ev, state) {
    const f = ev.specificForce, w = state.omega, al = ev.omegaDot || [0, 0, 0];
    const fAt = (r) => { const a = cross(al, r), c = cross(w, cross(w, r)); return [f[0] + a[0] + c[0], f[1] + a[1] + c[1], f[2] + a[2] + c[2]]; };
    // per rotor: force, application point and moment (body)
    const rot = ev.rotors.map((ro, i) => {
      const r = this.model.rotors[i];
      const ax = ro.axis || r.axis;
      const J = r.J || 0, s = r.spin || 1;
      const M = [0, 0, 0];
      if (ro.Mhub) add3(M, ro.Mhub);
      add3(M, scale(ax, -s * ((ro.Q || 0) + J * (ro.omegaDot || 0))));
      const h = scale(ax, s * J * (ro.Omega || 0));
      const gyro = cross(w, h);
      add3(M, scale(gyro, -1));
      const R = this.rotorsRest[i].tilt ? rotateTo(this.rotorsRest[i].axis, ax) : null;
      return { F: ro.F || [0, 0, 0], hub: ro.hub, M, gyro: norm(gyro), R, pivot: this.rotorsRest[i].pivot };
    });
    // per-contact ground forces (body) while touching
    let ctF = null;
    if (ev.gear && ev.gear.touching && this.contacts.length) {
      // at the airframe points as the plant does (model.js): body origin x_O = x_cg − R c, v_O = v_cg − R (ω × c); the
      // CG offset c of a moving assembly (tilt wing, tilting rotors) is non-zero, and the CG-based pose put the gear in
      // the air (ċ, the offset rate while a servo moves, is neglected)
      const c = ev.cgOffset || [0, 0, 0];
      if (c[0] || c[1] || c[2]) {
        const posO = sub(state.pos, qRotate(state.q, c));
        const vO = qRotate(state.q, sub(qRotateInv(state.q, state.vel), cross(w, c)));
        contactForces(this.contacts, posO, state.q, vO, state.omega, this._ctDetails);
      } else contactForces(this.contacts, state.pos, state.q, state.vel, state.omega, this._ctDetails);
      ctF = this._ctDetails.map((d) => (d.N > 0 ? qRotateInv(state.q, [d.Ft[0], d.Ft[1], -d.N]) : null));
    }
    const addContacts = (idx, root, F, M) => {
      if (!ctF) return;
      for (const i of idx) if (ctF[i]) { add3(F, ctF[i]); add3(M, cross(sub(this.contacts[i].pos, root), ctF[i])); }
    };
    const pieceFree = (sec) => {
      const F = [0, 0, 0], M = [0, 0, 0];
      addContacts(sec.contacts, sec.root, F, M);
      for (const p of sec.points) {
        let r = p.r;
        if (p.rotor >= 0 && rot[p.rotor].R && rot[p.rotor].pivot) r = add(rot[p.rotor].pivot, mv(rot[p.rotor].R, sub(p.r, rot[p.rotor].pivot)));
        const Fi = scale(fAt(r), -p.m);
        add3(F, Fi); add3(M, cross(sub(r, sec.root), Fi));
      }
      for (const i of sec.rotorIdx) {
        const q = rot[i];
        add3(F, q.F); add3(M, cross(sub(q.hub, sec.root), q.F)); add3(M, q.M);
      }
      return { F, M };
    };
    const secs = this.sections.map((sec) => {
      const { F, M } = pieceFree(sec);
      const Mt = dot(M, sec.e), Mb = norm(sub(M, scale(sec.e, Mt))), Fs = norm(sub(F, scale(sec.e, dot(F, sec.e))));
      // signed bending components about two fixed axes ⟂ the section axis (for fatigue: |M| folds sign reversals)
      const u = sectionAxes(sec);
      return { Mb, Mt, F: Fs, Mvec: M, Fvec: F, M1: dot(M, u[0]), M2: dot(M, u[1]) };
    });
    let wing = null;
    if (this.wing) {
      const W = this.wing, F = [0, 0, 0], M = [0, 0, 0];
      // strip forces and the strips' own pitching moments (Cm·q·S·c: most of the root torsion in cruise)
      for (const si of this.wingSurfaces) for (const sp of ev.surfaces[si].strips) { add3(F, sp.F); add3(M, cross(sub(sp.pos, W.root), sp.F)); if (sp.Mc) add3(M, sp.Mc); }
      for (const q of W.items) { const Fi = scale(fAt(q.r), -q.m); add3(F, Fi); add3(M, cross(sub(q.r, W.root), Fi)); }
      addContacts(this._wingContacts, W.root, F, M);
      for (const i of W.rotors) { const q = rot[i]; add3(F, q.F); add3(M, cross(sub(q.hub, W.root), q.F)); add3(M, q.M); }
      for (const sec of W.pieces) {
        const k = this.sections.indexOf(sec), ps = secs[k];
        add3(F, ps.Fvec); add3(M, ps.Mvec); add3(M, cross(sub(sec.root, W.root), ps.Fvec));
      }
      wing = { Mflap: M[0], Mchord: M[2], Mt: M[1], F: F[2] };
    }
    const gearN = ev.gear?.normalTotal || 0;
    return { sections: secs, wing, gearN, gyro: rot.map((q) => q.gyro), nz: ev.nz };
  }

  /** Record one sample (control rate). */
  step(ev, state) {
    const t = state.t;
    if (this.t0 == null) this.t0 = t;
    this.t1 = t;
    const L = this.loadsAt(ev, state);
    const P = this.peak;
    L.sections.forEach((s, i) => {
      const pk = P.sections[i];
      if (s.Mb > pk.Mb) { pk.Mb = s.Mb; pk.tMb = t; }
      pk.Mt = Math.max(pk.Mt, Math.abs(s.Mt)); pk.F = Math.max(pk.F, s.F);
      if (this.o.keepHistory) { pk.hist.push(s.Mb); (pk.h1 ||= []).push(s.M1); (pk.h2 ||= []).push(s.M2); }
    });
    if (L.wing) {
      const a = Math.abs(L.wing.Mflap);
      if (a > Math.abs(P.wing.Mflap)) { P.wing.Mflap = L.wing.Mflap; P.wing.tFlap = t; }
      P.wing.Mchord = Math.max(P.wing.Mchord, Math.abs(L.wing.Mchord)); P.wing.Mt = Math.max(P.wing.Mt, Math.abs(L.wing.Mt));
      if (this.o.keepHistory) P.wing.hist.push(L.wing.Mflap);
    }
    if (L.gearN > P.gearN) { P.gearN = L.gearN; P.tGear = t; }
    const airborne = !(ev.gear && ev.gear.touching);
    if (airborne && Number.isFinite(L.nz)) { P.nMax = Math.max(P.nMax, L.nz); P.nMin = Math.min(P.nMin, L.nz); }
    L.gyro.forEach((g, i) => { if (g > P.gyroMax) { P.gyroMax = g; P.gyroRotor = this.model.rotors[i].name; } });
    this.last = L;
    return L;
  }

  /** Peaks, flown margins, fatigue and the governing section. */
  summary() {
    const P = this.peak, dur = Math.max(1e-6, this.t1 - (this.t0 ?? 0)), fos = FACTORS.fos;
    const r3 = (x) => (x == null || !Number.isFinite(x) ? x : +x.toFixed(3));
    const one = (id, kind, Mpeak, tPeak, Mallow, govLC, hist, extra = {}) => {
      const mos = Mallow ? Mallow / Math.max(Mpeak, 1e-9) - 1 : null;
      let fat = null;
      // hist: one signed history, or several (bending components): the most damaging one is reported
      const hs = !hist ? [] : Array.isArray(hist[0]) ? hist : [hist];
      if (hs.length && hs[0].length > 2 && Mallow) {
        const gate = this.o.gateFrac * Mallow;
        const fm = hs.map((h) => fatigueOf(rainflow(turningPoints(h, gate)), dur, fos * Mallow, this.o.m)).reduce((a, b) => (b.damage > a.damage ? b : a));
        fat = { DEL: r3(fm.DEL), DEL4: r3(fm.DEL4), m: fm.m, cycles: fm.cycles, damagePerFlight: fm.damage, flightsToFailure: Number.isFinite(fm.flightsToFailure) ? Math.round(fm.flightsToFailure) : null };
      }
      return { id, kind, peakBendingNm: r3(Mpeak), t: r3(tPeak), allowableNm: r3(Mallow), mosFlown: r3(mos), governingDesignCase: govLC, fractionOfAllowable: Mallow ? r3(Mpeak / Mallow) : null, ...extra, fatigue: fat };
    };
    const sections = this.sections.map((s, i) => one(s.id, s.kind, P.sections[i].Mb, P.sections[i].tMb, s.Mallow, s.govLC, P.sections[i].h1 ? [P.sections[i].h1, P.sections[i].h2] : null, { peakTorsionNm: r3(P.sections[i].Mt), peakShearN: r3(P.sections[i].F) }));
    if (this.wing) sections.push(one('wing root (right)', 'wing', Math.abs(P.wing.Mflap), P.wing.tFlap, this.wing.Mallow, this.wing.govLC, P.wing.hist, { peakChordwiseNm: r3(P.wing.Mchord), peakTorsionNm: r3(P.wing.Mt) }));
    const withM = sections.filter((s) => s.mosFlown != null);
    const governing = withM.length ? withM.reduce((a, s) => (s.mosFlown < a.mosFlown ? s : a)) : null;
    const nLand = P.gearN / this.W;
    return {
      label: 'PRELIMINARY: simulator loads vs screening allowables (structures.js), not structural substantiation',
      durationS: r3(dur), sections,
      governing: governing ? { id: governing.id, mosFlown: governing.mosFlown, t: governing.t } : null,
      pass: withM.every((s) => s.mosFlown >= 0),
      loadFactor: { airborneMax: r3(P.nMax), airborneMin: r3(P.nMin), designLC2: r3(this.structures.conditions?.n2) },
      gear: { peakNormalN: r3(P.gearN), t: r3(P.tGear), landingFactor: r3(nLand), designLC3: r3(this.nLimit), mos: this.nLimit ? r3(this.nLimit / Math.max(nLand, 1e-9) - 1) : null },
      gyroscopic: { peakNm: r3(P.gyroMax), rotor: P.gyroRotor },
    };
  }
}

function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }

/** Two fixed unit axes ⟂ the section axis e (cached on the section). */
function sectionAxes(sec) {
  if (sec._u) return sec._u;
  const e = sec.e, ref = Math.abs(e[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const c1 = cross(e, ref), n1 = norm(c1), u1 = scale(c1, 1 / n1), u2 = cross(e, u1);
  sec._u = [u1, u2];
  return sec._u;
}

// importing this module enables the simulator option `loads`
registerLoadsMonitor((model, o) => new FlownLoads(model, o));
