// Mission definitions and sequencer.
//
// A mission is a list of items executed in order by the VTOL mode manager:
//   { type: 'takeoff', alt }                      vertical climb in multicopter mode to `alt` (m AGL)
//   { type: 'hover', duration, pos? }             hold position (current or given NED xy) and heading
//   { type: 'front-transition', heading, transitionHeading? }   accelerate and transition to wing-borne flight.
//                                                 transitionHeading 'track' (default) accelerates along `heading`;
//                                                 'into-wind' accelerates into the measured wind (falls back to the
//                                                 track in < 2 m/s of wind) and the next cruise item turns onto the
//                                                 track in FW. Also settable for the whole mission through
//                                                 missionOpts.transitionHeading (Simulator). The front transition
//                                                 starts once the hover passes the controller's stability gate.
//   { type: 'cruise', speed, duration?, distance?, heading?, alt? }   fixed-wing straight & level
//   { type: 'cruise', speed, to: [x, y], from?: [x, y], stopLead?: 'auto' | m, alt? }   fixed-wing leg along the line
//                                                 from → to (from defaults to the position at the start of the item),
//                                                 ended where the back transition must begin to stop at `to`: remaining
//                                                 along-track distance ≤ stopLead. 'auto' (default) = PX4's VT_B_DEC_MSS
//                                                 rule with the vehicle's own transition parameters,
//                                                 (V_g² − v_hover²)/(2·decelBack) + v_hover²/(2·accMaxH), V_g = navigation
//                                                 ground speed along the line (head/tail wind included)
//   { type: 'loiter', speed, radius, duration }   fixed-wing circle around the current point
//   { type: 'back-transition' }                   decelerate and transition back to hover
//   { type: 'goto', pos, timeout? }               multicopter reposition to NED xy at current alt; done within 1.5 m at
//                                                 < 0.6 m/s or after `timeout` s (default 60; 'auto' = 60 + 1.5 × distance /
//                                                 velMaxH at the start of the item)
//   { type: 'land', descentRate?, landAt? }       vertical landing. landAt [x, y] = intended landing point (only used for the
//                                                 touchdown-position metric; default: the preceding goto's target, else the
//                                                 navigation position where the land item starts)
//   { type: 'wait', duration }                    stay on the ground (motors stopped after a landing) for `duration` s
// The 'hover' item's optional pos [x, y] is passed to the controller as the hold point.
// The sequencer only tracks progress; the FlightController's mode manager executes items and
// reports completion through `itemDone()`.
//
// Mission plans are defined in the home frame: NED metres from the take-off point (the navigation origin at arming).

export const MISSION_TYPES = {
  'transition-test': 'Takeoff → hover → front transition → cruise → back transition → land',
  'hover-gust': 'Takeoff → 60 s position hold in wind/gusts (SKY3-009 gust-hold check) → land',
  'circuit': 'Takeoff → transition → cruise out → loiter → cruise back → back transition → land at pad',
  'endurance-sample': 'Takeoff → transition → long cruise at best-endurance speed (use time acceleration)',
  'delivery': 'Multi-stop delivery: per leg takeoff → hover → transition → cruise leg → back transition → land at the stop (default 3 × 3 km)',
  'inspection': 'Inspection: cruise to each station → back transition → hover on station (default 3 × 2 km, 120 s) → cruise home → land',
  'go-around': 'Approach → back transition → hover → abort: re-transition → cruise → back transition → land',
  'survey': 'Takeoff → transition → loiter circle (default r 120 m, 300 s) → back transition → land',
  'hover-endurance': 'Takeoff → long position hold over the pad (default 300 s) → land on the pad',
};

/** Mission types added for the design-comparison campaign (runMission estimates their maxTime from the plan). */
export const PLAN_MISSION_TYPES = ['delivery', 'inspection', 'go-around', 'survey', 'hover-endurance'];

export function buildMission(type = 'transition-test', o = {}) {
  const alt = o.takeoffAlt ?? 30;
  const V = o.cruiseSpeed ?? 18;
  const cruiseTime = o.cruiseTime ?? 40;
  const heading = o.heading ?? 0;
  const along = (d) => [d * Math.cos(heading), d * Math.sin(heading)];
  switch (type) {
    case 'delivery': {
      // per leg: takeoff → hover 3 s → front transition → cruise along the route line to the stop → back transition
      // (started at the vehicle's own stopping distance) → goto the stop → land there; ground time between legs
      const legs = Math.max(1, Math.round(o.legs ?? 3)), D = o.legDistance ?? 3000, tg = o.groundTime ?? 0;
      const items = [];
      for (let k = 1; k <= legs; k++) {
        const from = along((k - 1) * D), to = along(k * D);
        items.push(
          { type: 'takeoff', alt, leg: k },
          { type: 'hover', duration: 3, leg: k },
          { type: 'front-transition', heading, transitionHeading: o.transitionHeading, leg: k },
          { type: 'cruise', speed: V, from, to, stopLead: o.stopLead ?? 'auto', leg: k },
          { type: 'back-transition', leg: k },
          { type: 'goto', pos: to, timeout: 'auto', leg: k },
          { type: 'land', landAt: to, leg: k },
        );
        if (k < legs && tg > 0) items.push({ type: 'wait', duration: tg, leg: k });
      }
      return items;
    }
    case 'inspection': {
      // stations along the heading every legDistance; hover stationHover on each; cruise home; land on the pad
      const n = Math.max(1, Math.round(o.stations ?? 3)), D = o.legDistance ?? 2000, th = o.stationHover ?? 120;
      const items = [{ type: 'takeoff', alt }];
      let from = [0, 0];
      for (let k = 1; k <= n; k++) {
        const st = along(k * D);
        items.push(
          { type: 'front-transition', heading, transitionHeading: o.transitionHeading, station: k },
          { type: 'cruise', speed: V, from, to: st, stopLead: o.stopLead ?? 'auto', station: k },
          { type: 'back-transition', station: k },
          { type: 'goto', pos: st, timeout: 'auto', station: k },
          { type: 'hover', duration: th, pos: st, station: k },
        );
        from = st;
      }
      items.push(
        { type: 'front-transition', heading: heading + Math.PI, transitionHeading: o.transitionHeading, home: true },
        { type: 'cruise', speed: V, from, to: [0, 0], stopLead: o.stopLead ?? 'auto', home: true },
        { type: 'back-transition', home: true },
        { type: 'goto', pos: [0, 0], timeout: 'auto', home: true },
        { type: 'land', landAt: [0, 0] },
      );
      return items;
    }
    case 'go-around':
      // approach (cruise, back transition, short hover), then a rejected landing: re-transition, cruise on, land there
      return [
        { type: 'takeoff', alt },
        { type: 'front-transition', heading, transitionHeading: o.transitionHeading },
        { type: 'cruise', speed: V, duration: cruiseTime, heading },
        { type: 'back-transition' },
        { type: 'hover', duration: 2 },
        { type: 'front-transition', heading, transitionHeading: o.transitionHeading, goAround: true },
        { type: 'cruise', speed: V, duration: o.goAroundTime ?? 30, heading, goAround: true },
        { type: 'back-transition', goAround: true },
        { type: 'hover', duration: 3 },
        { type: 'land' },
      ];
    case 'survey':
      return [
        { type: 'takeoff', alt },
        { type: 'front-transition', heading, transitionHeading: o.transitionHeading },
        { type: 'loiter', speed: V, radius: o.loiterRadius ?? 120, duration: o.loiterTime ?? 300 },
        { type: 'back-transition' },
        { type: 'land' },
      ];
    case 'hover-endurance':
      return [
        { type: 'takeoff', alt },
        { type: 'hover', duration: o.hoverTime ?? 300, pos: [0, 0] },
        { type: 'land', landAt: [0, 0] },
      ];
    case 'hover-gust':
      return [
        { type: 'takeoff', alt: o.takeoffAlt ?? 20 },
        { type: 'hover', duration: o.hoverTime ?? 60, gustTest: true },
        { type: 'land' },
      ];
    case 'circuit':
      return [
        { type: 'takeoff', alt },
        { type: 'hover', duration: 3 },
        { type: 'front-transition', heading, transitionHeading: o.transitionHeading },
        { type: 'cruise', speed: V, duration: cruiseTime / 2, heading },
        { type: 'loiter', speed: V, radius: o.loiterRadius ?? 80, duration: o.loiterTime ?? 60 },
        { type: 'cruise', speed: V, heading: heading + Math.PI, returnHome: true },
        { type: 'back-transition' },
        { type: 'goto', pos: [0, 0] },
        { type: 'land' },
      ];
    case 'endurance-sample':
      return [
        { type: 'takeoff', alt },
        { type: 'front-transition', heading, transitionHeading: o.transitionHeading },
        { type: 'cruise', speed: V, duration: o.cruiseTime ?? 600, heading },
        { type: 'back-transition' },
        { type: 'land' },
      ];
    case 'transition-test':
    default:
      return [
        { type: 'takeoff', alt },
        { type: 'hover', duration: o.hoverTime ?? 4 },
        { type: 'front-transition', heading, transitionHeading: o.transitionHeading },
        { type: 'cruise', speed: V, duration: cruiseTime, heading },
        { type: 'back-transition' },
        { type: 'hover', duration: 4 },
        { type: 'land' },
      ];
  }
}

/**
 * Rough flight-time estimate of a mission plan (s): cruise distances at the cruise speed, cruise / loiter / hover / wait
 * durations, plus fixed allowances per take-off (30 s incl. climb at 2 m/s), transition (20 s), goto (30 s) and landing
 * (alt / 1 m/s + 15 s). Used for runMission's default maxTime of the plan mission types (1.5 × estimate + 300 s).
 */
export function estimateMissionTime(items, o = {}) {
  const V = o.cruiseSpeed ?? 18, alt = o.takeoffAlt ?? 30;
  let t = 0;
  for (const it of items) {
    switch (it.type) {
      case 'takeoff': t += 15 + (it.alt ?? alt) / 2; break;
      case 'hover': case 'loiter': case 'wait': t += it.duration ?? 0; break;
      case 'front-transition': case 'back-transition': t += 20; break;
      case 'cruise': {
        if (it.to) { const f = it.from || [0, 0]; t += Math.hypot(it.to[0] - f[0], it.to[1] - f[1]) / (it.speed || V); } else if (it.distance != null) t += it.distance / (it.speed || V);
        else t += it.duration ?? 60;
        break;
      }
      case 'goto': t += 30; break;
      case 'land': t += alt / 1 + 15; break;
      default: break;
    }
  }
  return t;
}

export class MissionSequencer {
  constructor(items = []) { this.load(items); }
  load(items) {
    this.items = items.map((it) => ({ ...it }));
    this.index = 0;
    this.itemStart = 0;
    this.done = this.items.length === 0;
  }
  get current() { return this.done ? null : this.items[this.index]; }
  start(t) { this.itemStart = t; }
  elapsed(t) { return t - this.itemStart; }
  itemDone(t) {
    this.index++;
    this.itemStart = t;
    if (this.index >= this.items.length) this.done = true;
    return this.current;
  }
}
