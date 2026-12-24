// Fixed-step ODE integrators over Float64Array state vectors.

function axpy(x, k, h) {
  const n = x.length, out = new Float64Array(n);
  for (let i = 0; i < n; i++) out[i] = x[i] + k[i] * h;
  return out;
}

/** Classic 4th-order Runge–Kutta step. deriv(t, x) must return a Float64Array of the same length. */
export function rk4Step(deriv, t, x, dt) {
  const k1 = deriv(t, x);
  const k2 = deriv(t + dt / 2, axpy(x, k1, dt / 2));
  const k3 = deriv(t + dt / 2, axpy(x, k2, dt / 2));
  const k4 = deriv(t + dt, axpy(x, k3, dt));
  const n = x.length, out = new Float64Array(n);
  for (let i = 0; i < n; i++) out[i] = x[i] + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
  return out;
}

/**
 * Workspace for rk4StepInto (state length n): the four stage derivatives, the stage state and the result, reused across
 * steps (typed arrays of this size live outside the JS heap: allocating ~10 per step dominated the step overhead).
 */
export function rk4Workspace(n) {
  return { n, k1: new Float64Array(n), k2: new Float64Array(n), k3: new Float64Array(n), k4: new Float64Array(n), xt: new Float64Array(n), out: new Float64Array(n) };
}

/**
 * rk4Step with preallocated buffers: deriv(t, x, out) writes the derivative into `out` (and returns it); the result is
 * ws.out (overwritten by the next call — copy what must persist). Operation for operation the arithmetic of rk4Step, so
 * the results are bit-identical. `x` must not alias a workspace buffer.
 */
export function rk4StepInto(deriv, t, x, dt, ws) {
  const n = x.length, k1 = ws.k1, k2 = ws.k2, k3 = ws.k3, k4 = ws.k4, xt = ws.xt, out = ws.out;
  deriv(t, x, k1);
  const h = dt / 2;
  for (let i = 0; i < n; i++) xt[i] = x[i] + k1[i] * h;
  deriv(t + dt / 2, xt, k2);
  for (let i = 0; i < n; i++) xt[i] = x[i] + k2[i] * h;
  deriv(t + dt / 2, xt, k3);
  for (let i = 0; i < n; i++) xt[i] = x[i] + k3[i] * dt;
  deriv(t + dt, xt, k4);
  for (let i = 0; i < n; i++) out[i] = x[i] + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
  return out;
}

export function eulerStep(deriv, t, x, dt) {
  return axpy(x, deriv(t, x), dt);
}
