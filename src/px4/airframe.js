// PX4 airframe generation from a built sky3 vehicle model, and the actuator mapping the SITL bridge uses.
//
// PX4's control allocation needs the geometry the simulator flies: rotor positions about the CG, thrust axes, the yaw
// moment ratio KM = Q/T, which rotors tilt on which servo, control-surface torque directions, the tilt-angle range, the
// hover throttle and the transition / fixed-wing speeds. All of it is derived here from the same model and physics the
// plant uses (rotor torque and thrust at the hover speed from rotorAero, surface moments from a cruise-condition
// evaluation), so PX4 is tuned for the vehicle it controls. The result is an init.d-posix airframe file (shell
// "param set-default" lines) plus a mapping record the bridge uses to turn HIL_ACTUATOR_CONTROLS into sim commands:
//
//   motor channel   u ∈ [0, 1]   → rotor speed setpoint ω = u · ω_max (RPM-governing ESC; THR_MDL_FAC 1 ⇒ PX4 models
//                                  thrust ∝ u², matching T ∝ ω²)
//   tilt channel    u ∈ [−1, 1]  → PX4 tilt θ = MINA + (u + 1)/2 · (MAXA − MINA); sim servo δ = δ_hover + s·θ
//                                  (s = +1 when the cruise angle is above the hover angle, −1 otherwise)
//   surface channel u ∈ [−1, 1]  → δ = u · δ_max (u ≥ 0) or −u · δ_min (u < 0)
//
// Frames: PX4 body = sim body (FRD) except tailsitters, whose PX4 body is the multicopter frame (x_mc = z_fw,
// y_mc = y_fw, z_mc = −x_fw: the autopilot is mounted in hover orientation); `toPx4(v)` maps a sim body vector.

import { createPhysics } from '../physics/model.js';
import { createBattery } from '../physics/battery.js';
import { kvToKt } from '../physics/motor.js';
import { rotorAxisAndHub } from '../physics/rotor.js';
import { qFromEuler } from '../core/math.js';

const DEG = Math.PI / 180, G0 = 9.80665;

/** Body-frame vector transform sim → PX4 for a vehicle type. */
export function px4FrameTransform(model) {
  if (model.vtolType === 'tailsitter') return { name: 'tailsitter-mc', toPx4: (v) => [v[2], v[1], -v[0]], fromPx4: (v) => [-v[2], v[1], v[0]] };
  return { name: 'identity', toPx4: (v) => [v[0], v[1], v[2]], fromPx4: (v) => [v[0], v[1], v[2]] };
}

const SURFACE_TYPE = [
  [/^ruddervator-L|^vtail-L/, 7], [/^ruddervator-R|^vtail-R/, 8],
  [/^aileron-L|^ail.*-L$/, 1], [/^aileron-R|^ail.*-R$/, 2], [/elevator/, 3], [/rudder/, 4],
  [/^elevon-L/, 5], [/^elevon-R/, 6],
  [/^flap-L/, 9], [/^flap-R/, 10],
];
const surfaceType = (name) => { for (const [re, t] of SURFACE_TYPE) if (re.test(name)) return t; return 12; };

const r4 = (x) => Math.round(x * 1e4) / 1e4;

/**
 * Derive the PX4 configuration of a model.
 * @param {object} model built vehicle
 * @param {{name?:string, omegaMaxFrac?:number, tempC?:number, cruiseSpeed?:number}} [opts]
 */
export function px4Config(model, opts = {}) {
  const fr = px4FrameTransform(model);
  const physics = createPhysics(model);
  const battery = model.battery ? createBattery(model.battery, opts.tempC ?? 15) : null;
  const env = { rho: 1.225, tempC: opts.tempC ?? 15, windNED: [0, 0, 0], battery, g: G0 };
  const nR = model.rotors.length;
  const Vfull = model.battery ? model.battery.S * 4.2 : 25.2;
  const omegaMaxFrac = opts.omegaMaxFrac ?? 0.85;
  const omegaMax = model.rotors.map((r) => omegaMaxFrac * Vfull / kvToKt(r.motor.Kv));

  // servo classification and channel order: motors, control surfaces, tilts
  const surfaces = [], tilts = [];
  model.servos.forEach((s, j) => (s.kind === 'tilt' ? tilts : surfaces).push(j));
  const hoverPose = model.servos.map((s) => (s.kind === 'tilt' ? s.hoverAngle ?? s.init ?? 0 : s.init ?? 0));
  const cruisePose = model.servos.map((s) => (s.kind === 'tilt' ? s.cruiseAngle ?? s.init ?? 0 : s.init ?? 0));

  // tilt geometry: PX4 range 0 (MC) … MAXA (towards FW), mapped onto the sim servo's hover → cruise direction
  const tiltInfo = tilts.map((j) => {
    const s = model.servos[j];
    const h = s.hoverAngle ?? 0, c = s.cruiseAngle ?? h;
    const sgn = c >= h ? 1 : -1;
    // PX4 drives the collective tilt 0 (MC) … 1 (FW) onto servo −1 … +1, i.e. MINA … MAXA: MINA is the hover angle
    // tilt direction: where the thrust-axis tip moves when tilting towards cruise (sgn · hinge × axis), 0° = front, 90° = right
    const r = model.rotors.find((x) => x.tiltServo === j);
    let tdDeg = 0;
    if (r) {
      const a = rotorAxisAndHub(r, hoverPose).axis, k = r.hinge || [0, -1, 0];
      const d = fr.toPx4([sgn * (k[1] * a[2] - k[2] * a[1]), sgn * (k[2] * a[0] - k[0] * a[2]), sgn * (k[0] * a[1] - k[1] * a[0])]);
      tdDeg = Math.round(((Math.atan2(d[1], d[0]) / DEG) + 360) % 360);
    }
    return { servo: j, name: s.name, hover: h, cruise: c, sgn, tdDeg, minaDeg: 0, maxaDeg: Math.min(90, Math.round(Math.abs(c - h) / DEG)) };
  });

  // rotors at the hover pose (PX4's tilt-0 geometry), in PX4 body axes
  const rotors = model.rotors.map((r, i) => {
    const { axis, hub } = rotorAxisAndHub(r, hoverPose);
    const tIdx = r.tiltServo != null && r.tiltServo >= 0 ? tilts.indexOf(r.tiltServo) : -1;
    return { i, name: r.name, pos: fr.toPx4(hub), axis: fr.toPx4(axis), spin: r.spin, tilt: tIdx >= 0 ? tIdx + 1 : 0 };
  });

  // KM and hover speed from the plant: one rotor at a time, static, sea level
  const q0 = model.vtolType === 'tailsitter' ? qFromEuler(0, 90 * DEG, 0) : [1, 0, 0, 0];
  const evalAt = (rotorW, servo, vel = [0, 0, 0], q = q0) => {
    const st = physics.initialState({ pos: [0, 0, -50], vel, q, rotorW, servo });
    return physics.evaluate(st, { rotorOmegaCmd: Float64Array.from(rotorW), servoCmd: Float64Array.from(servo) }, env);
  };
  // hover: common throttle fraction u with Σ vertical thrust = m g (static, all rotors at u·ω_max)
  const thrustUp = (u) => {
    const ev = evalAt(omegaMax.map((w) => u * w), hoverPose);
    let up = 0;
    for (const ro of ev.rotors) up += ro.T * -(fr.toPx4(ro.axis)[2]);
    return up;
  };
  let lo = 0.05, hi = 1;
  for (let k = 0; k < 40; k++) { const m = 0.5 * (lo + hi); if (thrustUp(m) > model.mass * G0) hi = m; else lo = m; }
  const thrHover = 0.5 * (lo + hi);
  const km = model.rotors.map((r, i) => {
    const w = new Array(nR).fill(0); w[i] = thrHover * omegaMax[i];
    const ro = evalAt(w, hoverPose).rotors[i];
    // sim reaction torque on the airframe = −spin·Q·axis; PX4: moment = −ct·km·axis ⇒ km = spin·Q/T
    return ro.T > 0 ? r.spin * ro.Q / ro.T : 0;
  });

  // control-surface torques at cruise (tilts at cruise, rotors off, level flight at the cruise speed)
  const V = opts.cruiseSpeed ?? (model.control && model.control.cruiseSpeed) ?? 17;
  const vel = model.vtolType === 'tailsitter' ? [V, 0, 0] : [V, 0, 0];
  const qCruise = [1, 0, 0, 0];
  const zeroW = new Array(nR).fill(0);
  const M0 = evalAt(zeroW, cruisePose, vel, qCruise).Mbody;
  const dM = surfaces.map((j) => {
    const s = model.servos[j];
    const pose = cruisePose.slice(); pose[j] = s.max;
    const M = evalAt(zeroW, pose, vel, qCruise).Mbody;
    return fr.toPx4([M[0] - M0[0], M[1] - M0[1], M[2] - M0[2]]);
  });
  const axMax = [0, 1, 2].map((k) => Math.max(1e-9, ...dM.map((m) => Math.abs(m[k]))));
  // per axis normalised to the strongest surface on that axis; a component physically < 20 % of the surface's own main
  // moment (adverse yaw of an aileron, elevon drag yaw) is dropped so the allocator does not lean on it
  const csTorque = dM.map((m) => {
    const main = Math.max(...m.map(Math.abs));
    return m.map((x, k) => { const v = x / axMax[k]; return Math.abs(x) < 0.2 * main || Math.abs(v) < 0.05 ? 0 : r4(v); });
  });

  const airframe = model.vtolType === 'tailsitter' ? 4 : tilts.length ? 3 : 2;
  const mavType = airframe === 4 ? 20 : airframe === 3 ? 21 : 22;
  const tr = model.transition || {};
  const vStall = (model.derived && model.derived.vStall) || 12;
  const channels = [
    ...model.rotors.map((r, i) => ({ kind: 'motor', index: i, func: 101 + i, name: r.name })),
    ...surfaces.map((j, k) => ({ kind: 'surface', servo: j, func: 201 + k, name: model.servos[j].name })),
    ...tiltInfo.map((t, k) => ({ kind: 'tilt', servo: t.servo, func: 201 + surfaces.length + k, name: t.name, tilt: k })),
  ];
  if (channels.length > 16) throw new Error(`px4Config: ${channels.length} actuators exceed the 16 HIL_ACTUATOR_CONTROLS channels`);
  if (surfaces.length + tilts.length > 8) throw new Error('px4Config: more than 8 servos (PX4 SITL maps Servo 1–8)');

  return {
    name: opts.name || `sky3_${model.id || 'vehicle'}`.replace(/[^A-Za-z0-9_]/g, '_'),
    frame: fr.name, airframe, mavType, mass: model.mass,
    rotors: rotors.map((r, i) => ({ ...r, km: r4(km[i]), omegaMax: omegaMax[i] })),
    surfaces: surfaces.map((j, k) => ({ servo: j, name: model.servos[j].name, type: surfaceType(model.servos[j].name), torque: csTorque[k], min: model.servos[j].min, max: model.servos[j].max })),
    tilts: tiltInfo, channels, thrHover: r4(thrHover),
    speeds: {
      stall: r4(vStall), min: r4(Math.max(vStall * 1.15, (tr.vTrans || 14) * 0.85)), trim: r4(V), max: r4(Math.max(V * 1.45, V + 6)),
      // switch to fixed-wing with ≥ 30 % stall margin (but below trim): at 1.18 × V_stall the tilt-2p2 pitched down 60° and
      // pulled 5 g right after the switch in SITL (found by the flown-loads monitor, src/analysis/flownLoads.js)
      trans: r4(Math.min(Math.max(tr.vTrans || 14.5, 1.3 * vStall), 0.97 * V)), blend: r4(tr.vBlend || 11),
    },
  };
}

/**
 * Airframe file text (init.d-posix). `sensors` (SensorSuite.describe()) adds the IMU / GNSS positions for EKF2.
 */
export function px4AirframeFile(cfg, { id = 22100, sensors = null, extra = {} } = {}) {
  const L = [];
  const p = (k, v) => L.push(`param set-default ${k} ${typeof v === 'number' ? (Number.isInteger(v) ? v : r4(v)) : v}`);
  L.push('#!/bin/sh', '#', `# @name sky3 ${cfg.name} (generated by sky3-evtol-sim scripts/px4-sitl.js)`, '#',
    `# @type ${cfg.airframe === 4 ? 'VTOL Tailsitter' : cfg.airframe === 3 ? 'VTOL Tiltrotor' : 'Standard VTOL'}`, '#',
    `# Generated from the simulator model: mass ${cfg.mass.toFixed(3)} kg, hover throttle ${cfg.thrHover}.`,
    '# Do not edit by hand: regenerate after changing the vehicle.', '#', '',
    '. ${R}etc/init.d/rc.vtol_defaults', '');
  p('MAV_TYPE', cfg.mavType);
  p('CA_AIRFRAME', cfg.airframe);
  p('CA_ROTOR_COUNT', cfg.rotors.length);
  for (const r of cfg.rotors) {
    p(`CA_ROTOR${r.i}_PX`, r.pos[0]); p(`CA_ROTOR${r.i}_PY`, r.pos[1]); p(`CA_ROTOR${r.i}_PZ`, r.pos[2]);
    p(`CA_ROTOR${r.i}_AX`, r.axis[0]); p(`CA_ROTOR${r.i}_AY`, r.axis[1]); p(`CA_ROTOR${r.i}_AZ`, r.axis[2]);
    p(`CA_ROTOR${r.i}_KM`, r.km);
    if (cfg.airframe === 3) p(`CA_ROTOR${r.i}_TILT`, r.tilt);
  }
  p('CA_SV_CS_COUNT', cfg.surfaces.length);
  cfg.surfaces.forEach((s, k) => {
    p(`CA_SV_CS${k}_TYPE`, s.type);
    p(`CA_SV_CS${k}_TRQ_R`, s.torque[0]); p(`CA_SV_CS${k}_TRQ_P`, s.torque[1]); p(`CA_SV_CS${k}_TRQ_Y`, s.torque[2]);
  });
  if (cfg.airframe === 3) {
    p('CA_SV_TL_COUNT', cfg.tilts.length);
    cfg.tilts.forEach((t, k) => {
      p(`CA_SV_TL${k}_MINA`, t.minaDeg); p(`CA_SV_TL${k}_MAXA`, t.maxaDeg); p(`CA_SV_TL${k}_TD`, t.tdDeg); p(`CA_SV_TL${k}_CT`, 1);
    });
  }
  cfg.channels.forEach((c, k) => p(`PWM_MAIN_FUNC${k + 1}`, c.func));
  L.push('');
  p('THR_MDL_FAC', 1);
  p('MPC_THR_HOVER', Math.min(0.8, Math.max(0.1, cfg.thrHover)));
  p('VT_TYPE', cfg.airframe === 4 ? 0 : cfg.airframe === 3 ? 1 : 2);
  p('VT_ARSP_TRANS', cfg.speeds.trans);
  p('VT_ARSP_BLEND', cfg.speeds.blend);
  p('VT_B_TRANS_DUR', 6);
  p('VT_F_TRANS_DUR', 4);
  // transition: PX4 times the front transition out when the airspeed is still below VT_ARSP_BLEND after VT_F_TR_OL_TM;
  // phase-1 tilt VT_TILT_TRANS (fraction of the 0…MAXA range) sets the forward thrust available to accelerate
  // VT_TRANS_P2_DUR stays at PX4's 0.5 s: during phase 2 PX4 still runs MC altitude / pitch control while the front rotors
  // tilt flat, so on a 2+2 layout only the lift rotors behind the CG carry the collective and a long phase 2 (3 s tried)
  // builds a nose-down moment into a dive (quad-chute, crash in SITL)
  if (cfg.airframe === 3) p('VT_TILT_TRANS', 0.6);
  // tiltrotors: airspeed-scheduled front transition (tilt on airspeed, acceleration limit, pitch floor, stability gate
  // before phase 2; VT_FT_ACC_MAX stays at its 2.5 m/s² default). The VT_FT_* parameters exist only in PX4 with
  // px4/patches/0001-tiltrotor-sky3-transition.patch (docs/PX4_TILTROTOR.md); a stock PX4 logs "Parameter ... not
  // found." for them and flies its default transition
  if (cfg.airframe === 3) { p('VT_FT_SCHED_EN', 1); p('VT_FT_PITCH_MIN', 2); }
  p('VT_F_TR_OL_TM', 12);
  p('VT_TRANS_TIMEOUT', 25);
  p('FW_AIRSPD_STALL', cfg.speeds.stall);
  p('FW_AIRSPD_MIN', cfg.speeds.min);
  p('FW_AIRSPD_TRIM', cfg.speeds.trim);
  p('FW_AIRSPD_MAX', cfg.speeds.max);
  p('ASPD_PRIMARY', 1);
  p('SENS_EN_ARSPDSIM', 0);
  // FW bank limit with margin to the failure detector's roll threshold (default 60°: an overshoot in a waypoint turn
  // with the default FW rate gains otherwise reports 'Attitude failure (roll)')
  p('FW_R_LIM', 40);
  p('FD_FAIL_R', 70);
  p('MIS_TAKEOFF_ALT', 15);
  p('NAV_ACC_RAD', 10);
  if (sensors && sensors.offsets) {
    const o = sensors.offsets, fr = cfg.frame === 'tailsitter-mc' ? (v) => [v[2], v[1], -v[0]] : (v) => v;
    const imu = fr(o.imu), gps = fr(o.gnss);
    p('EKF2_IMU_POS_X', imu[0]); p('EKF2_IMU_POS_Y', imu[1]); p('EKF2_IMU_POS_Z', imu[2]);
    // PX4 ≥ 1.15 reads the GNSS antenna offset from the sensor driver (SENS_GPS0_OFF*), not from EKF2_GPS_POS_*
    p('SENS_GPS0_OFFX', gps[0]); p('SENS_GPS0_OFFY', gps[1]); p('SENS_GPS0_OFFZ', gps[2]);
  }
  for (const [k, v] of Object.entries(extra)) p(k, v);
  L.push('');
  return { id, fileName: `${id}_${cfg.name}`, text: L.join('\n') };
}

/**
 * HIL_ACTUATOR_CONTROLS.controls (PX4 outputs) → sim actuator command { rotorOmegaCmd, servoCmd }.
 * Servos without a channel keep `prevServo` (or their initial position).
 */
export function actuatorsToCommand(cfg, model, controls, armed, prevServo) {
  const nR = model.rotors.length, nS = model.servos.length;
  const w = new Float64Array(nR);
  // disarmed: PX4 sends zeros on every channel; real servos hold their power-on pose (tilts at hover, surfaces neutral)
  if (!armed) return { rotorOmegaCmd: w, servoCmd: Float64Array.from(model.servos.map((s) => (s.kind === 'tilt' ? s.hoverAngle ?? s.init ?? 0 : s.init ?? 0))) };
  const sv = prevServo ? Float64Array.from(prevServo) : Float64Array.from(model.servos.map((s) => (s.kind === 'tilt' ? s.hoverAngle ?? s.init ?? 0 : s.init ?? 0)));
  cfg.channels.forEach((c, k) => {
    const u = Number(controls[k]) || 0;
    if (c.kind === 'motor') w[c.index] = armed ? Math.max(0, Math.min(1, u)) * cfg.rotors[c.index].omegaMax : 0;
    else if (c.kind === 'surface') {
      const s = model.servos[c.servo], uc = Math.max(-1, Math.min(1, u));
      sv[c.servo] = uc >= 0 ? uc * s.max : -uc * s.min;
    } else if (c.kind === 'tilt') {
      const t = cfg.tilts[c.tilt], uc = Math.max(-1, Math.min(1, u));
      const th = (t.minaDeg + ((uc + 1) / 2) * (t.maxaDeg - t.minaDeg)) * DEG;
      const s = model.servos[c.servo];
      sv[c.servo] = Math.max(s.min, Math.min(s.max, t.hover + t.sgn * th));
    }
  });
  if (sv.length !== nS) throw new Error('actuatorsToCommand: servo count mismatch');
  return { rotorOmegaCmd: w, servoCmd: sv };
}
