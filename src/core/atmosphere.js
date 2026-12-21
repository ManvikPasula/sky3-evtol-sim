// International Standard Atmosphere (troposphere) with a temperature offset.
// Used to evaluate the SKY3-008 temperature envelope (-10 C .. +40 C) — density drives
// hover power (P ~ T^1.5 / sqrt(rho)) and wing lift.

const R_AIR = 287.053;     // J/(kg K)
const GAMMA = 1.4;
const T0 = 288.15;         // K
const P0 = 101325;         // Pa
const LAPSE = 0.0065;      // K/m
const G = 9.80665;

/** Sutherland's law for dynamic viscosity of air. */
export function sutherlandViscosity(T) {
  const mu0 = 1.716e-5, T_ref = 273.15, S = 110.4;
  return mu0 * Math.pow(T / T_ref, 1.5) * (T_ref + S) / (T + S);
}

/**
 * ISA at geometric altitude (m, < 11 km) with a temperature offset dT (K) applied to the
 * standard temperature profile. Pressure follows the standard (un-offset) barometric law, as is
 * conventional for "ISA+dT" days.
 */
export function isa(altitudeM = 0, tempOffsetC = 0) {
  const h = Math.min(Math.max(altitudeM, -500), 11000);
  const Tstd = T0 - LAPSE * h;
  const p = P0 * Math.pow(Tstd / T0, G / (R_AIR * LAPSE));
  const T = Tstd + tempOffsetC;
  const rho = p / (R_AIR * T);
  return { T, p, rho, a: Math.sqrt(GAMMA * R_AIR * T), mu: sutherlandViscosity(T) };
}

/**
 * Atmosphere for a given field temperature (deg C) at a given field elevation, evaluated
 * `heightAGL` metres above the field.
 */
export function atmosphereFromSurfaceTemp(surfaceTempC = 15, fieldElevationM = 0, heightAGL = 0) {
  const TstdField = T0 - LAPSE * fieldElevationM;
  const dT = surfaceTempC + 273.15 - TstdField;
  return isa(fieldElevationM + heightAGL, dT);
}
