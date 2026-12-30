# CAD mesh import and configuration suggestions

> **Status: current** (as of 2026-12-30). Covers `src/vehicle/mesh.js` (STL / OBJ → mass properties → drone-com parts) and `src/analysis/suggest.js` (mass report, configuration hints from the model and from flight results). Both are shared modules (Node and browser), opt-in, and change no preset or stored result. Tests: `tests/mesh.test.js`, `tests/suggest.test.js`.

Related: [AUTONOMY_SIM.md §5](AUTONOMY_SIM.md#5-cad-parts-and-the-cg-calculator) (the drone-com parts pipeline these modules feed), §6 (thermal), §7 (flown loads).

## 1. CAD meshes into the sim

```
STL / OBJ file ──parseMesh──▶ objects (triangles) ──meshToParts──▶ drone-com parts ──meshDocument──▶ importParts ──▶ params.parts ──▶ buildVehicle
```

```js
import { parseMesh, meshToParts, meshDocument } from './src/vehicle/mesh.js';
import { importParts } from './src/vehicle/parts.js';

const mesh = parseMesh(arrayBuffer, 'battery.stl');                    // or a string (ASCII STL / OBJ)
const { parts, unitsGuessed, warnings } = meshToParts(mesh.objects, { units: 'mm', masses: { 'Battery pack': 1790 } });
const params = { ...getPreset('tilt-2p2'), parts: importParts(meshDocument(parts, { replaceGroups: ['battery'] })) };
```

### 1.1 Formats

| Format | Read as |
|---|---|
| Binary STL | 80-byte header, facet count, 50 bytes per facet. Recognised by its exact length, even when the header starts with `solid`. One object, named after the header text when it is printable, else the file name. |
| ASCII STL | Every `solid … endsolid` block is one object, named after the `solid` line. Loops with more than three vertices are fan-triangulated. |
| OBJ | `o` and `g` start an object; groups with the same name are merged. Faces in the `v`, `v/vt`, `v//vn` and `v/vt/vn` forms, negative (relative) indices, polygons fan-triangulated. Texture coordinates, normals and materials are ignored. |

`positions` hold 9 floats per triangle in the file's own units and axes.

### 1.2 Mass properties (`meshMassProps`)

- **Solid:** divergence theorem over the closed surface (Eberly, *Polyhedral Mass Properties (Revisited)*, 2002; Mirtich 1996). The integrals of 1, x, y, z, x², y², z², xy, yz, zx over the enclosed volume are exact polynomial expressions of the vertices: no quadrature error. Vertices are shifted to the bounding-box centre first, so a part far from the CAD origin keeps its precision.
- **Winding:** an inside-out mesh gives every integral with the opposite sign; all signs flip together when the volume is negative, so either winding gives the same result (`signedVolume` keeps the raw sign).
- **Inertia:** central inertia tensor at unit density (J_xx = ∫(y² + z²) dV, J_xy = −∫xy dV), in mesh units⁵. This is the convention of `massprops.js` and of drone-com's `inertia` field.
- **Closed check:** vertices are welded on their exact float32 bit patterns. The mesh is `closed` when every edge is used an even number of times and its directed uses cancel (watertight and consistently wound). `edges` reports boundary, non-manifold, mis-oriented and degenerate counts.
- **Thin-shell fallback:** an open or inconsistently wound mesh, or one whose volume is below 1e-9 of its bounding-box diagonal cubed (a single surface), uses mass ∝ area. Triangle second moments are ∫ r rᵀ dA = A/12 (Σ v_k v_kᵀ + s sᵀ), s = v0 + v1 + v2. The inertia is then per unit areal density (units⁴), `model: 'shell'`, and a warning says why.

### 1.3 Parts (`meshToParts`)

Output is in the drone-com frame: mm, g, x forward, y left, z up, inertia in g·mm² about the part's own centroid.

| Option | Default | Effect |
|---|---|---|
| `units` | guessed | `mm`, `cm`, `m`, `in`. The guess uses the largest bounding-box extent of all objects together: ≥ 10 → mm, 3–10 → cm, < 3 → m (a part or airframe is taken to be 10 mm to 5 m long; inches are never guessed). The guess is returned as `unitsGuessed` and in `warnings`. |
| `upAxis` | `'z'` | `'y'` converts a Y-up export by +90° about x: (x, y, z) → (x, −z, y). |
| `masses` | — | `{ objectName: grams }`: weighed masses win. |
| `density` | 1250 kg/m³ | Solid PLA is about 1240. Printed parts with infill weigh less: weigh them and pass `masses`. |
| `shellThickness` | 2 mm | Open meshes: mass = density × area × thickness, with a warning. |
| `role` | from the name | `guessRole` of `parts.js` (battery, motor, esc, gnss, imu, mag, payload, …). |
| `offset` | [0, 0, 0] mm | Added to every position after unit and axis conversion. |
| `file` | — | Stored in `mesh.file`. |

Each part: `name`, `mass` (g), `pos` (centroid, mm), `size` (bounding-box extent, mm), `inertia` (unit-density tensor scaled to the part mass, g·mm²), `role`, `area` (mm²), `shape: 'box'`, `mesh: { file, triCount, closed, model, volume, bbox }`. The result also carries `units`, `unitsGuessed`, `upAxis`, `warnings`, `totalMass` and `cg` (mm). `meshDocument(parts, { name, origin, replaceGroups })` wraps the parts in a drone-com document for `importParts` / `partsFromJson`; `origin` is the sim datum's position in the mesh coordinates (mm), as in §5 of the autonomy guide.

`decimateForDisplay(positions, maxTris)` reduces a big mesh for drawing (vertex clustering on a uniform grid, coarsened until the count fits; a stride sample as a last resort). It is not used for mass properties.

### 1.4 Speed

A 500 000-triangle binary STL (25 MB): parse ≈ 15 ms, mass properties with the closed check ≈ 200–350 ms in Node 22 on the project's 4-core machine (`tests/mesh.test.js` prints the time). `decimateForDisplay` to 50 000 triangles: ≈ 300–400 ms.

### 1.5 Limits

- Overlapping or self-intersecting shells are integrated as given (an overlap counts twice).
- Welding on exact bits does not join vertices that differ in the last float bit. Such meshes report as open and use the shell model, with a warning. CAD exports normally share exact vertices.
- One density per call; a multi-material part needs `masses`.
- The 3-D view and the packaging check draw each part as its bounding box centred on the centroid (`parts.js`).

## 2. Mass report and configuration suggestions

```js
import { massReport, suggestChanges, suggestionTargets, optimizePlacement, applyChange } from './src/analysis/suggest.js';

const rep = massReport(model);                                   // what `node scripts/parts.js report` prints
const hints = suggestChanges(model, { summary, trim, log });      // summary: Simulator.summary(); all optional
const params2 = applyChange(model.params, hints[0].change);       // try one option
```

### 2.1 `massReport(model, { trim })`

Returns `mass` (kg), `cg` and `cgDatum` (datum frame, m; δ = 0 pose), `cgMacPct` and `cgPercentMAC`, `cgMacPctCruise`, `neutralPoint` (datum x, m), `mac`, `macLE`, `staticMargin` (cruise-pose CG, as the builder), `staticMarginRefPose`, `cgWithinWing`, `hoverThrustPerRotor` and `hoverShares` (N, the builder's moment-balanced shares), `staticThrustPerRotor` (N), `hoverThrustFrac`, `hoverThrottle` and `hoverThrottleSource`, `thrustImbalance`, `TW`, `TWbalanced`, `TWsag`, `inertia`, `rotors[]`, `components[]`, `packaging` and `sensorMounts`.

- `components[]` are in the datum frame. The generated wiring and misc allowance carries `follow: true`, because the builder places it at the CG of the other masses.
- `hoverThrottle` is the trim's duty when a hover trim is passed (`'trim'`). Otherwise it is an estimate (`'estimate'`) from the static operating line: Ω ∝ √T, I = I0 + (I_full − I0)·T/T_full, duty = (K_t Ω + I R_m)/V_bus.
- `thrustImbalance` = (max − min)/mean of the hover rotors' T_hover/T_static.

`scripts/parts.js report` now takes its numbers from `massReport`; its text and `--json` output are unchanged.

### 2.2 `suggestChanges(model, opts)` and the suggestion shape

Each suggestion has this shape:

```
{ id, severity: 'info' | 'warn' | 'critical',
  area: 'cg' | 'hover' | 'transition' | 'power' | 'endurance' | 'thermal' | 'loads' | 'avionics' | 'structure',
  title, detail, evidence: { …numbers… },
  change: { kind: 'move' | 'param' | 'mass' | 'swap' | 'note', component?, delta?: [dx, dy, dz] (m, body FRD),
            param?: 'dotted.path', from?, to?, moves?: [ …one change per item… ], params?: { 'dotted.path': value } },
  expected?: { verified, …rebuilt or estimated numbers… } }
```

- Results are sorted critical → warn → info, in rule order within a severity.
- Options: `summary` (`Simulator.summary()`, with `summary.thermal` and `summary.loads` when those monitors ran), `trim` (a `trimHover` result), `log` (log frames, for actuator saturation), `targets` (overrides merged into `suggestionTargets(model)`), and `verify` (default true).
- **Wording:** each item is a hint with its evidence and one concrete option. Several options for one problem are listed as separate items, and none is called the best: the decision is the team's (CLAUDE.md).
- **Verification:** with `verify`, each move, mass or design-parameter option is applied to a copy of `model.params` and the vehicle is rebuilt (about 10 ms each). `expected` then holds the rebuilt static margin, %MAC, T/W and packaging check, with `verified: true`. Single-item CG moves and ballast get one secant step on the rebuilt static margin, so they land on the aim. Thermal, loads and flight knobs cannot be verified without flying again: their `expected` is first order (`verified: false`).
- **Parameters:** `param` paths that start with `thermal.` are Simulator thermal options, not design parameters. `EKF2_*` are PX4 parameters. `applyChange` skips both.

### 2.3 Exact minimum-movement placement (`optimizePlacement`)

The problem is min Σ w_i |d_i|² subject to Σ m_i d_i = M (c_target − c) and box bounds lo_i ≤ d_i ≤ hi_i.

- It separates by axis. The KKT conditions give d_i = clamp(λ m_i / w_i, lo_i, hi_i) with one multiplier per axis. Σ m_i d_i(λ) is piecewise linear and non-decreasing, so λ comes exactly from the sorted breakpoints: an active-set solution without iteration.
- **Infeasible target:** every item sits at its bound on that side. This is the unique least-squares CG solution (`feasible: false`, `residual` ≠ 0).
- **Free axis:** a `null` target axis is left free.
- **Followers:** components with `follow: true` are dropped, because the CG of the rest is the CG.
- **Ballast:** with `fixedMass: false` and `ballastAt`, an infeasible result also gives the point mass at `ballastAt` that removes the remaining x residual.
- The tests check it against brute force: feasible, weighted with an active bound, and infeasible.

### 2.4 Rules and thresholds

Defaults come from `suggestionTargets(model)`; each threshold's source is in brackets.

| Area | Trigger | Options offered |
|---|---|---|
| cg | Static margin outside 5–25 % MAC [SKY3-007, `requirements.js`]: warn, critical when SM ≤ 0. Aim: band edge ± 3 % MAC. CG outside the wing root chord band: warn. | Required shift Δx_cg = (aim − SM)·c̄. Move each movable item alone (battery / payload / avionics, CAD parts with those roles) if it fits its free interval inside the fuselage, clear of the other packaging boxes. The minimum-movement combination (`optimizePlacement`). Nose or tail ballast (`mass.extra` / `mass.extraX`). The wiring allowance follows the CG, so Δx_item = Δx_cg (M − m_wiring)/m_item. |
| hover | Moment-balanced T/W < 1.3 → critical [SKY3-008]. T/W < 1.8 → warn [SKY3-009a]. Utilisation spread > 0.15 → info. Hover trim infeasible → critical; utilisation > 0.85 → warn. | CG at the capacity-weighted thrust centre Σ T_max,i r_i / Σ T_max,i (equal utilisation), with its static-margin consequence: a note when it leaves the band. KV of the most loaded group (T ∝ (KV·V)²), aiming at ≤ 67 % utilisation. One more series cell. |
| transition | Crash → critical. Quad-chute / abort → warn. Front-transition altitude loss or back-transition balloon > 3 m. Stalled-lift load at V ≥ 1.1 V_s > 0.25. Steady-cruise speed margin < 1.15 V_s, critical < 1.0 [`scripts/validate.js` LIMITS]. Attitude deviation > 30° warn, > 45° critical. Touchdown > 1.5 m/s [SKY3-020]. Load factor > 2.5 g [SKY3-004]. Gust hold > 4 m [SKY3-009b]. Saturation > 0.98 for > 5 % of a phase (log). | `transition.accelFront` (timeout), `transition.tiltRate` (altitude loss, attitude), `transition.decelBack` / `pitchBackMax` (back transition), `transition.vTrans` (stall), `control.cruiseSpeed` = 1.25 V_s, `control.landFinalDescent`, `control.rollMaxDeg`, `control.velKp`. |
| power | Over-current episode > 10 s → critical; any time above the continuous rating → warn. Brownout or below cutoff → critical. Tip Mach > 0.7 → warn. Tilt-servo overload → warn. | P' = ⌈P · I_cell,peak / I_cont⌉. Lower KV or a slower prop. Servo stall torque ≥ peak hinge moment / 0.6. |
| endurance | Finished run with < 20 % deliverable charge left → warn, < 5 % critical [SKY3-001 reserve]. > 50 % left after a run of ≥ 10 min → info. | Shorten the cruise by ΔWh / (cruise W / 60) min. Add parallel strings: energy scaled by (m'/m)^1.5 for rotor-borne phases and m'/m for cruise. Fewer strings: never below what the flown peak pack current needs at the cell's continuous rating. |
| thermal | Node peak ≥ limit → critical, ≥ warn level → warn, within 10 K of it → info [`thermal.js` limits]. | k = (T_peak − T_amb)/(T_target − T_amb), T_target = warn − 10 K. ESC in the bay → slipstream; ESC in the slipstream → k × cooling area. Winding / stator → motor with R_m / k. Battery → ⌈k P⌉ strings. Bay → k × inlet area. |
| loads | Flown MoS < 0 → critical, < 0.25 → warn. Fatigue flights to failure < 1000 → warn. Gear MoS < 0 → warn. | Bending capacity × 1.25/(1 + MoS) (thin-wall tube: wall × that, or diameter × its square root). Or the manoeuvre at the peak time, with its phase. Gear: a slower final descent. |
| avionics | IMU lever arm > 2 cm → info, > 0.25 m → warn. Magnetometer heading error from the hover motor and pack currents (`sensors/mag.js` dipole coefficients, root sum of squares of the sources, 0.2 G horizontal field) ≥ 1.5° info, ≥ 3° warn, ≥ 10° critical. GNSS lever arm → info. GNSS within 0.15 m of a companion computer / radio / camera → warn. Antenna below the fuselage top → warn. | `EKF2_IMU_POS_*` / `EKF2_GPS_POS_*`. Move the IMU nearer the CG. Raise the magnetometer until ≤ 1° (mast ≤ 0.3 m), or route the pack leads away when they dominate. Raise the GNSS antenna. Mounts come from CAD sensor parts; without them the default mounting of `sensors/suite.js` is assumed and the IMU and magnetometer severities are lowered one level. |
| structure | Builder packaging check failed → warn. | — (lists the issues) |

### 2.5 Limits

- These are hints. Thresholds are the project's requirement and validation gates where they exist; elsewhere they are engineering defaults, marked as such in `suggestionTargets`.
- Flight, thermal and loads knobs are first-order mappings from the evidence to the parameter that most plausibly moves it. Fly again to confirm.
- The CG rule moves along x only and keeps y and z. The free interval treats the other boxes as fixed. A combined move is checked by the rebuilt packaging check (`expected.packagingOk`), not by the optimizer.
- The hover rule uses the builder's static-thrust convention: FM 0.65, 50 % SoC, no sag.
- The magnetometer estimate uses the sim's interference model (rotor hubs and the pack), not the real wiring routing.
