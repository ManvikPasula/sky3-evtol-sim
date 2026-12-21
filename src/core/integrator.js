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

export function eulerStep(deriv, t, x, dt) {
  return axpy(x, deriv(t, x), dt);
}
