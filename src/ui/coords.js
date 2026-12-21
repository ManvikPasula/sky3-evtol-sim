// Frame conversion between the simulator (NED world / FRD body, docs/SPEC.md §0) and three.js.
//
// three.js is Y-up and right-handed. We map
//     three (X, Y, Z) = (East, Up, South) = ( y_ned, −z_ned, −x_ned )
// i.e.  v3 = M · v_ned   with   M = [[0, 1, 0],
//                                     [0, 0,−1],
//                                     [−1,0, 0]],   det M = +1  (a proper rotation, so handedness,
// cross products and rotation senses are preserved; M⁻¹ = Mᵀ).
//
// The SAME linear map is applied to FRD body vectors ("three-body" coordinates): body forward
// (+x_b) → three −Z (three.js' conventional "forward"), right wing (+y_b) → +X, down (+z_b) → −Y.
// A vertex p_b of the aircraft is therefore stored as M·p_b inside the aircraft's Object3D.
//
// Attitude: the sim quaternion q (body→NED, Hamilton [w,x,y,z]) represents the DCM R. In three
// coordinates the world position of a body point is
//     M · (R · p_b) = (M R Mᵀ) · (M p_b),
// so the Object3D quaternion must represent R3 = M R Mᵀ. Conjugating a rotation by a proper
// rotation M keeps its angle and rotates its axis by M, hence
//     q3 = [ w,  M·(x, y, z) ] = [ w,  y, −z, −x ].
// (Equivalently q3 = m ⊗ q ⊗ m* with m the unit quaternion of M.)
//
// All functions are pure and dependency-free (no THREE import) so they run under node:test.
// Vectors are plain arrays; quaternions use the project convention [w, x, y, z]. Helpers that take
// an Object3D/Vector3/Quaternion only rely on duck-typed .set() methods.

/** Rotation matrix NED → three (rows), exported for tests / advanced use. */
export const M_NED_TO_THREE = Object.freeze([
  Object.freeze([0, 1, 0]),
  Object.freeze([0, 0, -1]),
  Object.freeze([-1, 0, 0]),
]);

/** NED world vector/point → three.js world coordinates. `out` (array) optional. */
export function nedToThree(v, out = [0, 0, 0]) {
  const x = v[0], y = v[1], z = v[2];
  out[0] = y;
  out[1] = -z;
  out[2] = -x;
  return out;
}

/** three.js world coordinates → NED. */
export function threeToNed(v, out = [0, 0, 0]) {
  const X = v[0], Y = v[1], Z = v[2];
  out[0] = -Z;
  out[1] = X;
  out[2] = -Y;
  return out;
}

/** FRD body vector/point → three-body coordinates (same linear map as nedToThree). */
export function bodyToThree(v, out = [0, 0, 0]) {
  return nedToThree(v, out);
}

/** three-body coordinates → FRD body. */
export function threeToBody(v, out = [0, 0, 0]) {
  return threeToNed(v, out);
}

/**
 * Sim attitude quaternion (body→NED, [w,x,y,z]) → equivalent three.js rotation, returned in the
 * same [w,x,y,z] order but expressed in three axes. Use `setThreeQuaternion` to write it into a
 * THREE.Quaternion (whose .set() takes x,y,z,w).
 */
export function quatNedToThree(q, out = [1, 0, 0, 0]) {
  const w = q[0], x = q[1], y = q[2], z = q[3];
  out[0] = w;
  out[1] = y;
  out[2] = -z;
  out[3] = -x;
  return out;
}

/** Inverse of quatNedToThree. */
export function quatThreeToNed(q3, out = [1, 0, 0, 0]) {
  const w = q3[0], X = q3[1], Y = q3[2], Z = q3[3];
  out[0] = w;
  out[1] = -Z;
  out[2] = X;
  out[3] = -Y;
  return out;
}

/** Write a NED vector into a THREE.Vector3-like target (has .set(x,y,z)). */
export function setThreeVector(target, vNed) {
  return target.set(vNed[1], -vNed[2], -vNed[0]);
}

/** Write a FRD body vector into a THREE.Vector3-like target (three-body coordinates). */
export function setThreeBodyVector(target, vBody) {
  return target.set(vBody[1], -vBody[2], -vBody[0]);
}

/** Write a sim quaternion (body→NED) into a THREE.Quaternion-like target (.set(x,y,z,w)). */
export function setThreeQuaternion(target, q) {
  return target.set(q[2], -q[3], -q[1], q[0]);
}

/** Set an Object3D's position (NED metres) and attitude (body→NED quaternion) in one call. */
export function applyPoseNed(object3d, posNed, q) {
  setThreeVector(object3d.position, posNed);
  setThreeQuaternion(object3d.quaternion, q);
  return object3d;
}

/**
 * Heading (rad, 0 = North, +π/2 = East) of a horizontal NED direction, or of the horizontal
 * projection of a three-world direction (X East, Z South).
 */
export function headingFromThree(dir3) {
  return Math.atan2(dir3[0], -dir3[2]);
}

/** Unit horizontal three-world direction for a NED heading (rad). */
export function threeDirFromHeading(psi, out = [0, 0, 0]) {
  out[0] = Math.sin(psi);
  out[1] = 0;
  out[2] = -Math.cos(psi);
  return out;
}
