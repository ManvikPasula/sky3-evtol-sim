// 3-D meshes of the motor-placement study designs (docs/placement-study/PLAN.md §6, E9), headless (three.js scene
// graph only): every design builds a finite mesh; boom saddles and tilt posts appear only where a boom / pod hangs
// clear of its support (low-boom) and never on the 7 presets; the collective cross-shaft is a streamwise fairing of
// the builder's chord and thickness; a pusher (inverted / rear) motor has its bell on the upstream side.
//
// Run: node --test tests/ui-placement-mesh.test.js

import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from '../vendor/three.module.min.js';
import { buildAircraftMesh, fairingGeometry } from '../src/ui/aircraftMesh.js';
import { getPreset, PRESETS } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { PLACEMENT_IDS, PLACEMENT_SENSITIVITY_IDS } from '../src/vehicle/placements.js';

const models = new Map();
const modelOf = (id) => { if (!models.has(id)) models.set(id, buildVehicle(getPreset(id))); return models.get(id); };
const meshes = new Map();
const meshOf = (id) => { if (!meshes.has(id)) meshes.set(id, buildAircraftMesh(modelOf(id))); return meshes.get(id); };
const DESIGNS = [...PLACEMENT_IDS, ...PLACEMENT_SENSITIVITY_IDS].map((id) => `tilt-2p2@${id}`);
const PRESET_IDS = PRESETS.map((p) => p.id);

test('every placement design builds a finite 3-D mesh with one prop per rotor', () => {
  for (const id of DESIGNS) {
    const m = modelOf(id), ac = meshOf(id);
    let n = 0, bad = 0;
    ac.group.updateMatrixWorld(true);
    ac.group.traverse((o) => {
      if (!o.isMesh) return;
      n++;
      const pos = o.geometry.attributes.position;
      for (let i = 0; i < pos.array.length; i++) if (!Number.isFinite(pos.array[i])) { bad++; break; }
    });
    assert.ok(n > 40, `${id}: ${n} meshes`);
    assert.equal(bad, 0, `${id}: finite vertex positions`);
    assert.equal(ac.props.length, m.rotors.length, `${id}: props`);
    const box = new THREE.Box3().setFromObject(ac.group);
    assert.ok([box.min.x, box.max.x, box.min.y, box.max.y, box.min.z, box.max.z].every(Number.isFinite), `${id}: finite bounds`);
  }
});

test('saddles and tilt posts only on the low-boom design (never on a preset or another placement)', () => {
  for (const id of [...PRESET_IDS, ...DESIGNS]) {
    const ac = meshOf(id);
    const low = id === 'tilt-2p2@low-boom';
    if (low) {
      assert.ok(ac.saddles.length >= 2, `${id}: ${ac.saddles.length} saddles`);
      assert.equal(new Set(ac.saddles.map((s) => s.boom)).size, 2, 'one saddle set per boom');
      assert.ok(ac.saddles.every((s) => s.gap > 0.02 && s.gap < 0.2), `saddle gaps ${ac.saddles.map((s) => s.gap.toFixed(3))}`);
      assert.equal(ac.posts.length, 2, `${id}: tilt posts`);
      assert.ok(ac.posts.every((p) => p.gap > 0.02 && p.gap < 0.2), `post gaps ${ac.posts.map((p) => p.gap.toFixed(3))}`);
    } else {
      assert.equal(ac.saddles.length, 0, `${id}: no saddles`);
      assert.equal(ac.posts.length, 0, `${id}: no tilt posts`);
    }
  }
});

test('collective cross-shaft: streamwise fairing with the builder chord and thickness, spanning the shaft', () => {
  const m = modelOf('tilt-2p2@collective-shaft');
  const shafts = m.geometry.parts.filter((p) => p.type === 'boom' && p.role === 'crossShaft');
  assert.ok(shafts.length >= 1, 'builder emits the shaft part');
  for (const p of shafts) {
    assert.ok(p.chord > 0, `${p.id}: faired (chord ${p.chord})`);
    const g = fairingGeometry(p);
    g.computeBoundingBox();
    const bb = g.boundingBox;
    // three.js frame: x = forward (body x), y = up (−body z), z = −body y (coords.js bodyToThree); check extents
    const ex = [bb.max.x - bb.min.x, bb.max.y - bb.min.y, bb.max.z - bb.min.z].sort((a, b) => a - b);
    const span = Math.hypot(p.end[0] - p.start[0], p.end[1] - p.start[1], p.end[2] - p.start[2]);
    const thick = 2 * (p.radius ?? 0);
    assert.ok(Math.abs(ex[2] - span) < 0.01 * span + 1e-3, `${p.id}: span ${ex[2].toFixed(3)} vs ${span.toFixed(3)}`);
    assert.ok(Math.abs(ex[1] - p.chord) < 0.05 * p.chord + 1e-3, `${p.id}: chord ${ex[1].toFixed(4)} vs ${p.chord}`);
    assert.ok(ex[0] <= thick * 1.05 + 1e-3 && ex[0] >= 0.5 * thick, `${p.id}: thickness ${ex[0].toFixed(4)} vs ${thick}`);
  }
  // no other design has a cross-shaft
  for (const id of DESIGNS.filter((d) => d !== 'tilt-2p2@collective-shaft')) {
    assert.ok(!modelOf(id).geometry.parts.some((p) => p.role === 'crossShaft'), `${id}: no cross-shaft`);
  }
});

test('pusher motors (rear tilt pods, inverted under-slung lift motors): motor bell on the upstream side of the disc', () => {
  let pushers = 0;
  for (const id of ['tilt-2p2@ref', 'tilt-2p2@swap-pusher', 'tilt-2p2@underslung-lift']) {
    const m = modelOf(id), ac = meshOf(id);
    for (const p of m.geometry.parts.filter((q) => q.type === 'prop')) {
      const pusher = !!(p.pusher ?? m.rotors[p.rotor]?.pusher);
      const bells = [];
      ac.group.traverse((o) => { if (o.isMesh && o.userData.partId === p.id && o.geometry.type === 'CylinderGeometry') bells.push(o); });
      assert.ok(bells.length >= 1, `${id} ${p.id}: motor bell`);
      // prop frame: +y = the thrust axis â; a tractor's bell sits downstream (−y), a pusher's upstream (+y)
      assert.equal(Math.sign(bells[0].position.y), pusher ? 1 : -1, `${id} ${p.id}: pusher ${pusher}, bell y ${bells[0].position.y}`);
      if (pusher) pushers++;
    }
  }
  assert.ok(pushers >= 2, `pusher props found: ${pushers}`);
  assert.ok(!modelOf('tilt-2p2@ref').rotors.some((r) => r.pusher), 'the reference has no pusher');
});
