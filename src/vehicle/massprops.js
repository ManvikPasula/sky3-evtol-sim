// Mass properties of an assembly of simple-shaped components (SPEC §3.2).
//
//   computeMassProperties(components) -> { mass, cg:[3], inertia:3x3 }
//
// component = { name?, mass /*kg*/, pos /*[3] centroid*/, shape?, ...shapeFields }
//   'point'    (default)       no self-inertia
//   'box'      { dims:[lx,ly,lz], axes? }               solid cuboid
//   'cylinder' { radius, length, axis, innerRadius? }   solid (or thick-walled tube when innerRadius > 0)
//   'panel'    { span, chord, thickness, axes }         thin plate = cuboid with edges along axes.y (span),
//                                                       axes.x (chord) and axes.z (thickness)
//   axes = { x:[3], y:[3], z:[3] } orthonormal unit vectors (body frame) of the component's local frame;
//          omitted ⇒ body axes. `axis` of a cylinder is 'x'|'y'|'z' or a unit vector.
//
// GOVERNING EQUATIONS (rigid-body mechanics, e.g. Meriam & Kraige, Dynamics, App. B):
//   m      = Σ m_i
//   r_cg   = Σ m_i r_i / m
//   J_cg   = Σ [ R_i J_i R_iᵀ + m_i ( |d_i|² E − d_i d_iᵀ ) ],   d_i = r_i − r_cg      (parallel-axis theorem)
//   where J_i is the component's central inertia in its own principal frame and R_i = [x̂ ŷ ẑ] (columns)
//   rotates it into the assembly frame. J is the inertia TENSOR: J_xx = Σ m(y²+z²), J_xy = −Σ m x y, …
//   (off-diagonal entries are the NEGATIVE products of inertia), i.e. exactly the matrix used in Euler's
//   equation I ω̇ = M − ω × I ω.
//   Central inertias:
//     cuboid lx×ly×lz:     J = m/12 · diag(ly²+lz², lx²+lz², lx²+ly²)
//     cylinder r, L:       J_axial = m r²/2,  J_transverse = m (3 r² + L²)/12
//     thick tube r_o, r_i: J_axial = m (r_o²+r_i²)/2,  J_transverse = m (3 (r_o²+r_i²) + L²)/12
//     cylinder about arbitrary unit axis â:  J = J_t (E − â âᵀ) + J_a â âᵀ
// The result is expressed in whatever frame the component positions/axes are given in (the builder uses
// the FRD datum frame and then shifts positions by −r_cg, which leaves J unchanged).
// Pure functions, no allocation-sensitive inner loops (called once per vehicle build).

const AXES = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

function unit(v) {
  const n = Math.hypot(v[0], v[1], v[2]);
  if (!(n > 1e-12)) throw new Error('massprops: zero-length axis');
  return [v[0] / n, v[1] / n, v[2] / n];
}

function resolveAxis(a) {
  if (typeof a === 'string') {
    const v = AXES[a.toLowerCase()];
    if (!v) throw new Error(`massprops: unknown axis '${a}'`);
    return v;
  }
  return unit(a || [1, 0, 0]);
}

/** R·diag(d)·Rᵀ with R = columns [ex, ey, ez]. */
function rotateDiag(d, ex, ey, ez) {
  const J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  const cols = [ex, ey, ez];
  for (let k = 0; k < 3; k++) {
    const c = cols[k], dk = d[k];
    if (!dk) continue;
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) J[i][j] += dk * c[i] * c[j];
  }
  return J;
}

function frameOf(axes) {
  if (!axes) return [AXES.x, AXES.y, AXES.z];
  const ex = unit(axes.x || [1, 0, 0]);
  const ey = unit(axes.y || [0, 1, 0]);
  const ez = unit(axes.z || [ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0]]);
  return [ex, ey, ez];
}

/**
 * Central inertia tensor (about the component's own centroid, assembly axes) of one component.
 * @returns 3x3 array of rows
 */
export function componentInertia(c) {
  const m = c.mass || 0;
  const shape = c.shape || 'point';
  if (!(m > 0) || shape === 'point') return [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  if (shape === 'inertia') {
    // explicit central inertia tensor (assembly axes, kg·m²), e.g. from CAD (src/vehicle/parts.js)
    const I = c.inertia;
    if (!Array.isArray(I) || I.length !== 3 || !I.every((r) => Array.isArray(r) && r.length === 3 && r.every(Number.isFinite))) throw new Error(`massprops: component ${c.name || '?'}: inertia must be a finite 3×3 array`);
    return [0, 1, 2].map((i) => [0, 1, 2].map((j) => 0.5 * (I[i][j] + I[j][i])));
  }
  if (shape === 'box') {
    const [lx, ly, lz] = c.dims || [0, 0, 0];
    const d = [(m * (ly * ly + lz * lz)) / 12, (m * (lx * lx + lz * lz)) / 12, (m * (lx * lx + ly * ly)) / 12];
    const [ex, ey, ez] = frameOf(c.axes);
    return rotateDiag(d, ex, ey, ez);
  }
  if (shape === 'panel') {
    // chord along local x, span along local y, thickness along local z
    const lx = c.chord || 0, ly = c.span || 0, lz = c.thickness || 0;
    const d = [(m * (ly * ly + lz * lz)) / 12, (m * (lx * lx + lz * lz)) / 12, (m * (lx * lx + ly * ly)) / 12];
    const [ex, ey, ez] = frameOf(c.axes);
    return rotateDiag(d, ex, ey, ez);
  }
  if (shape === 'cylinder') {
    const ro = c.radius || 0, ri = c.innerRadius > 0 ? Math.min(c.innerRadius, ro) : 0, L = c.length || 0;
    const r2 = ro * ro + ri * ri;
    const Ja = (m * r2) / 2;
    const Jt = (m * (3 * r2 + L * L)) / 12;
    const a = resolveAxis(c.axis);
    const J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++) J[i][j] = Jt * ((i === j ? 1 : 0) - a[i] * a[j]) + Ja * a[i] * a[j];
    return J;
  }
  throw new Error(`massprops: unknown shape '${shape}' (component ${c.name || '?'})`);
}

/**
 * Total mass, centre of gravity and inertia tensor about the CG.
 * @param {Array} components
 * @returns {{ mass:number, cg:number[], inertia:number[][], breakdown:Object }}
 *   breakdown: mass per `group` (components without group are listed under 'other').
 */
export function computeMassProperties(components) {
  let m = 0, sx = 0, sy = 0, sz = 0;
  const breakdown = {};
  for (const c of components) {
    const mi = c.mass || 0;
    if (mi < 0 || !Number.isFinite(mi)) throw new Error(`massprops: invalid mass for ${c.name || '?'}`);
    if (mi === 0) continue;
    m += mi;
    sx += mi * c.pos[0]; sy += mi * c.pos[1]; sz += mi * c.pos[2];
    const g = c.group || 'other';
    breakdown[g] = (breakdown[g] || 0) + mi;
  }
  if (!(m > 0)) return { mass: 0, cg: [0, 0, 0], inertia: [[0, 0, 0], [0, 0, 0], [0, 0, 0]], breakdown };
  const cg = [sx / m, sy / m, sz / m];
  const J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const c of components) {
    const mi = c.mass || 0;
    if (!(mi > 0)) continue;
    const Jc = componentInertia(c);
    const dx = c.pos[0] - cg[0], dy = c.pos[1] - cg[1], dz = c.pos[2] - cg[2];
    const d2 = dx * dx + dy * dy + dz * dz;
    const d = [dx, dy, dz];
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++) J[i][j] += Jc[i][j] + mi * ((i === j ? d2 : 0) - d[i] * d[j]);
  }
  // enforce exact symmetry (round-off)
  for (let i = 0; i < 3; i++)
    for (let j = i + 1; j < 3; j++) { const a = 0.5 * (J[i][j] + J[j][i]); J[i][j] = a; J[j][i] = a; }
  return { mass: m, cg, inertia: J, breakdown };
}

/** Principal moments (eigenvalues, ascending) of a symmetric 3x3 matrix (Jacobi rotations). */
export function principalMoments(J) {
  const a = J.map((r) => r.slice());
  for (let sweep = 0; sweep < 50; sweep++) {
    let off = 0;
    for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++) off += a[i][j] * a[i][j];
    if (off < 1e-30) break;
    for (let p = 0; p < 3; p++)
      for (let q = p + 1; q < 3; q++) {
        if (Math.abs(a[p][q]) < 1e-300) continue;
        const th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
        const c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < 3; k++) {
          const akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq;
        }
        for (let k = 0; k < 3; k++) {
          const apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk;
        }
      }
  }
  return [a[0][0], a[1][1], a[2][2]].sort((x, y) => x - y);
}

// ------------------------------------------------------------------------------------------ pose-dependent properties
// POSE-DEPENDENT MASS PROPERTIES (physics audit F07). model.assemblies (builder.js) lists the rigid sub-assemblies that a
// tilt servo turns relative to the airframe: { servo, mass, cm (body frame, δ = 0 pose), inertia (central, δ = 0 pose, body
// axes), pivot, hinge, Ihinge (moment of inertia about the hinge line through the pivot) }. model.mass / model.inertia are
// the δ = 0 values about the body origin O (= the CG of the δ = 0 pose). At servo positions δ (R_j = Rodrigues(k_j, δ_j)):
//   c_j(δ) = p_j + R_j (c_j0 − p_j),   I_j(δ) = R_j I_j0 R_jᵀ
//   CG offset from O        c = Σ_j m_j (c_j(δ) − c_j0) / m
//   inertia about O         I_O(δ) = I_ref + Σ_j [ I_j(δ) − I_j0 + m_j ( (|c_j|² − |c_j0|²) E − c_j c_jᵀ + c_j0 c_j0ᵀ ) ]
//   inertia about the CG    I_cg(δ) = I_O(δ) − m (|c|² E − c cᵀ)
// The same equations are evaluated (allocation-free) at every force evaluation by physics/model.js; this is the reference
// implementation used by the analysis code and the tests.

/** Rodrigues rotation matrix (rows) for a rotation by d (rad) about the unit axis k. */
export function hingeRotation(k, d) {
  const c = Math.cos(d), s = Math.sin(d), t = 1 - c, [kx, ky, kz] = k;
  return [
    [c + t * kx * kx, t * kx * ky - s * kz, t * kx * kz + s * ky],
    [t * kx * ky + s * kz, c + t * ky * ky, t * ky * kz - s * kx],
    [t * kx * kz - s * ky, t * ky * kz + s * kx, c + t * kz * kz],
  ];
}

const mv = (A, v) => [0, 1, 2].map((i) => A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2]);
const mmT = (R, J) => {   // R J Rᵀ
  const RJ = [0, 1, 2].map((i) => [0, 1, 2].map((j) => R[i][0] * J[0][j] + R[i][1] * J[1][j] + R[i][2] * J[2][j]));
  return [0, 1, 2].map((i) => [0, 1, 2].map((j) => RJ[i][0] * R[j][0] + RJ[i][1] * R[j][1] + RJ[i][2] * R[j][2]));
};
const pointInertia = (m, r) => {
  const r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
  return [0, 1, 2].map((i) => [0, 1, 2].map((j) => m * ((i === j ? r2 : 0) - r[i] * r[j])));
};

/**
 * Mass properties of `model` at servo positions `servoPos` (see header). Returns { mass, cg (offset of the CG from the
 * body origin, body frame), inertiaO (about the origin), inertia (about the CG), assemblies: [{ servo, delta, cm, inertia }] }.
 * A model without assemblies (or every assembly at δ = 0) returns cg = 0 and the reference inertia.
 */
export function poseMassProperties(model, servoPos) {
  const m = model.mass;
  const IO = model.inertia.map((r) => r.slice());
  const c = [0, 0, 0];
  const out = [];
  for (const a of model.assemblies || []) {
    const d = servoPos ? servoPos[a.servo] || 0 : 0;
    const R = hingeRotation(a.hinge, d);
    const rel = [a.cm[0] - a.pivot[0], a.cm[1] - a.pivot[1], a.cm[2] - a.pivot[2]];
    const Rr = mv(R, rel);
    const cj = [a.pivot[0] + Rr[0], a.pivot[1] + Rr[1], a.pivot[2] + Rr[2]];
    const Ij = mmT(R, a.inertia);
    const P1 = pointInertia(a.mass, cj), P0 = pointInertia(a.mass, a.cm);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) IO[i][j] += Ij[i][j] - a.inertia[i][j] + P1[i][j] - P0[i][j];
    for (let i = 0; i < 3; i++) c[i] += (a.mass * (cj[i] - a.cm[i])) / m;
    out.push({ servo: a.servo, delta: d, cm: cj, inertia: Ij });
  }
  const Pc = pointInertia(m, c);
  const Icg = IO.map((r, i) => r.map((v, j) => v - Pc[i][j]));
  return { mass: m, cg: c, inertiaO: IO, inertia: Icg, assemblies: out };
}
