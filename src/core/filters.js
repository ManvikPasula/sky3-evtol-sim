// Discrete filters used by the flight controller.

/** Second-order Butterworth low-pass filter (bilinear transform with pre-warping). */
export class LowPass2 {
  constructor(cutoffHz, sampleHz, initial = 0) {
    this.setCutoff(cutoffHz, sampleHz);
    this.reset(initial);
  }
  setCutoff(cutoffHz, sampleHz) {
    const fc = Math.min(cutoffHz, 0.45 * sampleHz);
    const K = Math.tan((Math.PI * fc) / sampleHz);
    const Q = Math.SQRT1_2;
    const norm = 1 / (1 + K / Q + K * K);
    this.b0 = K * K * norm;
    this.b1 = 2 * this.b0;
    this.b2 = this.b0;
    this.a1 = 2 * (K * K - 1) * norm;
    this.a2 = (1 - K / Q + K * K) * norm;
  }
  reset(x = 0) {
    // initialise delay line so that a constant input x is the steady state
    this.x1 = this.x2 = x;
    this.y1 = this.y2 = x;
  }
  update(x) {
    const y = this.b0 * x + this.b1 * this.x1 + this.b2 * this.x2 - this.a1 * this.y1 - this.a2 * this.y2;
    this.x2 = this.x1; this.x1 = x;
    this.y2 = this.y1; this.y1 = y;
    return y;
  }
  get value() { return this.y1; }
}

/** Vector version: n independent LowPass2 channels. */
export class LowPass2Vec {
  constructor(n, cutoffHz, sampleHz, initial = null) {
    this.f = Array.from({ length: n }, (_, i) => new LowPass2(cutoffHz, sampleHz, initial ? initial[i] : 0));
    this.out = new Float64Array(n);
  }
  reset(arr) { this.f.forEach((f, i) => f.reset(arr ? arr[i] : 0)); for (let i = 0; i < this.out.length; i++) this.out[i] = arr ? arr[i] : 0; }
  update(arr) {
    for (let i = 0; i < this.f.length; i++) this.out[i] = this.f[i].update(arr[i]);
    return this.out;
  }
  get value() { return this.out; }
}

/** First-order low-pass y' = (x - y)/tau. */
export class LowPass1 {
  constructor(tau, initial = 0) { this.tau = tau; this.y = initial; }
  reset(x = 0) { this.y = x; }
  update(x, dt) { const a = dt / (this.tau + dt); this.y += a * (x - this.y); return this.y; }
  get value() { return this.y; }
}

export class RateLimiter {
  constructor(ratePerSec, initial = 0) { this.rate = ratePerSec; this.y = initial; }
  reset(x = 0) { this.y = x; }
  update(target, dt) {
    const d = target - this.y, m = this.rate * dt;
    this.y = Math.abs(d) <= m ? target : this.y + Math.sign(d) * m;
    return this.y;
  }
  get value() { return this.y; }
}
