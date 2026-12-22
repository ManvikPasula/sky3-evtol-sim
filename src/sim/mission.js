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
//   { type: 'loiter', speed, radius, duration }   fixed-wing circle around the current point
//   { type: 'back-transition' }                   decelerate and transition back to hover
//   { type: 'goto', pos }                         multicopter reposition to NED xy at current alt
//   { type: 'land', descentRate? }                vertical landing
// The sequencer only tracks progress; the FlightController's mode manager executes items and
// reports completion through `itemDone()`.

export const MISSION_TYPES = {
  'transition-test': 'Takeoff → hover → front transition → cruise → back transition → land',
  'hover-gust': 'Takeoff → 60 s position hold in wind/gusts (SKY3-009 gust-hold check) → land',
  'circuit': 'Takeoff → transition → cruise out → loiter → cruise back → back transition → land at pad',
  'endurance-sample': 'Takeoff → transition → long cruise at best-endurance speed (use time acceleration)',
};

export function buildMission(type = 'transition-test', o = {}) {
  const alt = o.takeoffAlt ?? 30;
  const V = o.cruiseSpeed ?? 18;
  const cruiseTime = o.cruiseTime ?? 40;
  const heading = o.heading ?? 0;
  switch (type) {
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
