// Environment overrides from command-line flags (--temp, --wind, --winddir, --turb, --gust), shared by run-mission.js
// and flown-loads.js. Only the flags actually given are set, so with a mission map (--map) the map's environment
// (temperature, wind speed and direction, turbulence) is kept for everything the command line does not override; the
// Simulator merges the result over the map's environment field by field.

/**
 * @param {(name:string, def:any)=>any} flag  the script's flag reader (returns def when the flag is absent)
 * @param {{mapWind?:object, defaults?:{tempC?:number, windDirDeg?:number}, gustAt?:number, gustDefault?:number}} [o]
 *   mapWind: the map's environment.wind ({ speed, dirDeg, … }) or null; defaults: values used without a map
 * @returns {object|undefined} a partial Simulator env, or undefined when nothing is overridden
 */
export function envFromFlags(flag, o = {}) {
  const has = (k) => flag(k, null) != null;
  const num = (k) => { const v = Number(flag(k, null)); if (!Number.isFinite(v)) throw new Error(`--${k} needs a number (got '${flag(k, null)}')`); return v; };
  const env = {}, wind = {};
  const mapW = o.mapWind || null;
  if (has('temp')) env.tempC = num('temp');
  else if (!mapW && o.defaults && Number.isFinite(o.defaults.tempC)) env.tempC = o.defaults.tempC;
  const speed = has('wind') ? num('wind') : mapW ? (mapW.speed ?? 0) : 0;
  const dir = has('winddir') ? num('winddir') : mapW ? (mapW.dirDeg ?? 90) : (o.defaults?.windDirDeg ?? 90);
  if (has('wind')) { wind.meanSpeed = speed; if (!has('turb')) wind.turbulence = speed > 0 ? 'auto' : 'none'; }
  if (has('winddir') || (has('wind') && !mapW)) wind.meanDirDeg = dir;
  if (has('turb')) wind.turbulence = flag('turb', 'auto');
  const amp = has('gust') ? num('gust') : (o.gustDefault || 0);
  if (amp > 0) wind.gusts = [{ tStart: o.gustAt ?? 25, duration: 3, amplitude: amp, dirDeg: dir }];
  if (Object.keys(wind).length) env.wind = wind;
  return Object.keys(env).length ? env : undefined;
}
