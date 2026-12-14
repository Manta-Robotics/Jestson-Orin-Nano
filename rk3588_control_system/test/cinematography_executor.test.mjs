import test from 'node:test';
import assert from 'node:assert/strict';
import { CinematographyExecutor, composeCinemaGimbalRate } from '../backend/cinematography_executor.js';

const config = { bearing_sign: 1, bearing_scale: 1, bearing_offset_deg: 0, commissioning_speed_mps: 0.8,
  traditional_heading_gain: 1, range_deadband_m: 0.05, steering_slew_deg_s: 90 };
function telemetry(at, { range = 5, yaw = 0, azimuth = 0, rate = 0 } = {}) {
  return { armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
    uwb: { measurementStatus: 'trusted', online: true, fresh: true, distanceM: range,
      azimuthDeg: azimuth, measurementUpdatedAt: at, sensors: [{ receiverId: 1, tagId: 7, valid: true }] },
    attitude: { yaw, yawRateDegS: rate, updatedAt: at } };
}
function decision(fields = {}) {
  return { intentId: 0, event: 'reselect', mode: 'relative_hold', radialMps: 0, tangentialMps: 0,
    yawDps: 1.5, pitchDps: 0.75, ...fields };
}
function step(controller, at, sample, t = telemetry(at), gimbalYawDeg = 0) {
  return controller.step({ connected: true, now: at, decisionAt: at - 15,
    telemetry: t, decision: sample, gimbalYawDeg });
}

test('relative hold follows UWB translation, uses IMU to preserve its compass offset and relatches only on reselection', () => {
  const c = new CinematographyExecutor(config);
  const d = decision();
  const first = step(c, 10000, d);
  assert.equal(first.safe, true); assert.equal(first.throttlePercent, 0);
  const held = step(c, 10100, { ...d, event: 'continue' }, telemetry(10100, { range: 5.5 }));
  assert.deepEqual(held.referenceOffsetNE, first.referenceOffsetNE);
  assert.ok(held.throttlePercent > 0); assert.equal(held.steeringDegrees, 0);
  // Boat turned right 90 degrees; the same tag remains north in the compass frame.
  const rotated = step(c, 10200, d, telemetry(10200, { range: 5.5, yaw: 90, azimuth: -90 }));
  assert.equal(rotated.throttlePercent, 0); assert.equal(rotated.steeringDegrees, 0);
  assert.equal(rotated.headingErrorDeg, -90); assert.equal(rotated.drive.gate, 'turn_without_move');
  const relatched = step(c, 10300, { ...d, intentId: 1 }, telemetry(10300, { range: 5.5 }));
  assert.equal(relatched.referenceOffsetNE.north, -5.5);
  assert.equal(relatched.throttlePercent, 0);
});

test('signed tangential moves mirror in north/east and use a forward-only arc', () => {
  function run(radial, tangential) {
    const c = new CinematographyExecutor(config);
    const d = decision({ mode: 'move', radialMps: radial, tangentialMps: tangential });
    step(c, 10000, d);
    for (let i = 1; i <= 5; i++) step(c, 10000 + i * 100, d);
    return step(c, 10600, { ...d, event: 'continue' });
  }
  const ccw = run(0, 0.8), clockwise = run(0, -0.8);
  assert.ok(ccw.referenceOffsetNE.east > 0 && ccw.steeringDegrees > 0);
  assert.ok(clockwise.referenceOffsetNE.east < 0 && clockwise.steeringDegrees < 0);
  const astern = run(0.8, 0);
  assert.equal(astern.drive.gate, 'ambiguous_turn');
  assert.equal(astern.throttlePercent, 0); assert.equal(astern.steeringDegrees, 0);
  for (const out of [ccw, clockwise]) {
    assert.equal(out.drive.arcActive, true);
    assert.ok(out.forwardSpeedMps > 0 && out.forwardSpeedMps <= 0.3);
    assert.ok(out.throttlePercent / 100 > Math.abs(out.steeringDegrees / 45));
  }
  assert.ok(run(-0.8, 0).throttlePercent > 0);
});

test('onboard world hold stops the boat in place instead of latching a relative station', () => {
  const c = new CinematographyExecutor(config);
  const d = decision({ mode: 'world_hold' });
  const first = step(c, 10000, d);
  assert.equal(first.originalMode, 'world_hold'); assert.equal(first.executedMode, 'stop');
  assert.equal(first.safe, true); assert.equal(first.throttlePercent, 0);
  assert.equal(first.steeringDegrees, 0); assert.equal(first.referenceOffsetNE, null);
  // Continued and reselected world holds also stay stopped even as the swimmer moves.
  const followed = step(c, 10100, { ...d, event: 'continue' }, telemetry(10100, { range: 5.4 }));
  assert.equal(followed.executedMode, 'stop'); assert.equal(followed.throttlePercent, 0);
  assert.equal(followed.steeringDegrees, 0); assert.equal(followed.referenceOffsetNE, null);
  const renewed = step(c, 10200, { ...d, intentId: 1 }, telemetry(10200, { range: 5.4 }));
  assert.equal(renewed.executedMode, 'stop'); assert.equal(renewed.throttlePercent, 0);
});

test('gimbal headroom alone keeps both propellers neutral and releases hysteretically', () => {
  const c = new CinematographyExecutor(config), d = decision();
  step(c, 10000, d);
  const side = step(c, 10100, d, telemetry(10100), 125);
  assert.equal(side.reason, 'gimbal_headroom'); assert.equal(side.steeringDegrees, 0);
  assert.equal(side.throttlePercent, 0);
  assert.equal(step(c, 10200, d, telemetry(10200), 113).reason, 'gimbal_headroom');
  assert.equal(step(c, 10300, d, telemetry(10300), 109).reason, 'relative_hold');
});

test('legacy measurement clocks, integrity and calibrated bearing agree with board follow semantics', () => {
  const c = new CinematographyExecutor({ ...config, bearing_sign: -1, bearing_scale: 0.8, bearing_offset_deg: -5 });
  const t = telemetry(10000, { azimuth: 10 }); t.uwb.updatedAt = 10000; delete t.uwb.measurementUpdatedAt;
  const first = step(c, 10000, decision(), t);
  assert.equal(first.bearingDeg, -13);
  const reissued = telemetry(10100, { yaw: 10 }); reissued.uwb.measurementUpdatedAt = 10000;
  assert.deepEqual(step(c, 10100, decision(), reissued).actualOffsetNE, first.actualOffsetNE);
  const missing = { ...t, uwb: { ...t.uwb, measurementUpdatedAt: null, updatedAt: 10100 } };
  assert.equal(step(c, 10100, decision(), missing).reason, 'uwb_stale');
  t.uwb.updatedAt = 9950;
  assert.equal(step(c, 10100, decision(), t).reason, 'uwb_clock_reversed');
});

test('live supervision vetoes raw near range, invalid range, stale measurements or policy, identity change and FCU loss', () => {
  for (const [reason, change] of [
    ['uwb_stale', t => { t.uwb.measurementUpdatedAt -= 1000; }],
    ['uwb_stale', t => { t.uwb.distanceM = null; }],
    ['uwb_untrusted', t => { t.uwb.sensors[0].occlusionDiagnostics = { state: 'recovering' }; }],
    ['holding_distance', t => { Object.assign(t.uwb.sensors[0], { rawDistanceM: 2.9, rawDistanceUpdatedAt: 10200 }); }],
    ['holding_distance', t => { t.uwb.distanceM = 3.1; }],
    ['imu_stale', t => { t.attitude.updatedAt -= 1000; }],
    ['target_identity_changed', t => { t.uwb.sensors[0].tagId = 8; }],
    ['armed_required', t => { t.armed = false; }],
    ['manual_required', t => { t.flightMode = 'AUTO'; }],
    ['pilot_steering_not_ready', t => { t.pilotSteering.ready = false; }]
  ]) {
    const c = new CinematographyExecutor(config);
    const d = decision({ mode: 'move', radialMps: -0.8 });
    step(c, 10000, d); assert.ok(step(c, 10100, d).throttlePercent > 0);
    const t = telemetry(10200);
    change(t);
    const output = step(c, 10200, d, t);
    assert.equal(output.reason, reason); assert.equal(output.safe, reason === 'holding_distance');
    if (reason === 'holding_distance') assert.equal(output.executedMode, 'stop');
    assert.equal(output.throttlePercent, 0); assert.equal(output.steeringDegrees, 0);
  }
  const c = new CinematographyExecutor(config);
  assert.equal(c.step({ now: 12000, decisionAt: 10000, decision: decision(), connected: true,
    telemetry: telemetry(12000) }).reason, 'decision_unavailable');
  assert.equal(step(c, 10000, decision({ yawDps: NaN })).reason, 'decision_unavailable');
});

test('recovery takes precedence before crossing far limit and never changes the policy decision', () => {
  const c = new CinematographyExecutor(config);
  const d = Object.freeze(decision({ mode: 'relative_hold' }));
  step(c, 10000, d, telemetry(10000, { range: 8.5 }));
  const result = step(c, 10100, d, telemetry(10100, { range: 8.91 }));
  assert.equal(result.reason, 'recovering_range'); assert.ok(result.throttlePercent > 0);
  assert.equal(result.gimbalPitchResidualDegS, d.pitchDps);
});

test('image-servo plus policy honors absolute and rate paths, bounded axes, feedback age and dry-run', () => {
  const feedback = { updatedAt: 10000, checksumValid: true, yawDeg: 20, pitchDeg: 5 };
  const execution = { safe: true, gimbalYawResidualDegS: 1.5, gimbalPitchResidualDegS: 1 };
  const limits = { yawMinDeg: -135, yawMaxDeg: 135, pitchMinDeg: 0, pitchMaxDeg: 90 };
  const compose = (base, f = feedback, e = execution) => composeCinemaGimbalRate({ now: 10000, base,
    feedback: f, execution: e, axis: { max_rate_dps: 30 }, beacon: { yaw_gain: 2, pitch_gain: 3 }, limits });
  const image = compose({ x: 4, y: 2, gated: false, stale: false });
  assert.equal(image.x, 5.5); assert.equal(image.y, 1);
  const centered = compose({ x: 0, y: 0, gated: true, stale: false });
  assert.equal(centered.x, 1.5); assert.equal(centered.y, -1);
  const beacon = compose({ absoluteAngle: true, commandYawDeg: 25, commandPitchDeg: 10 });
  assert.equal(beacon.x, 11.5); assert.equal(beacon.y, 14);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, yawDeg: 135, pitchDeg: 0 }).x, 0);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, yawDeg: 135, pitchDeg: 0 }).y, 0);
  assert.equal(compose({ x: 3, y: 0, dryRun: true }).x, 0);
  assert.equal(compose({ x: 3, y: 0, stale: true }).y, 0);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, updatedAt: 9800, checksumValid: false }).x, 0);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, updatedAt: 9500 }).reason, 'gimbal_feedback_stale');
});

const profile = { ...config, max_speed_mps: 2, commissioning_speed_mps: 2,
  relative_throttle_limit_percent: 90, relative_throttle_accel_percent_s: 30,
  relative_throttle_decel_percent_s: 45, relative_steering_limit_deg: 18,
  bearing_stop_deg: 55, steering_slew_deg_s: 9, max_yaw_rate_deg_s: 14,
  range_gain: 1.2, target_speed_alpha: 0.35, uwb_timeout_ms: 450,
  traditional_heading_gain: 0.85, traditional_yaw_rate_damping: 0.6 };
const moving = fields => decision({ mode: 'move', radialMps: -0.8, ...fields });

test('the rear PD uses measured yaw rate and the PI responds to measured motion, once per sample', () => {
  const c = new CinematographyExecutor(profile);
  const d = moving();
  step(c, 10000, d, telemetry(10000, { azimuth: 10 }));
  const first = step(c, 10100, d, telemetry(10100, { azimuth: 10, rate: 5 }));
  assert.ok(Math.abs(first.headingErrorDeg - 10) < 1e-6);
  assert.ok(Math.abs(first.yawRateDegS - 5.5) < 1e-6);
  assert.ok(first.referenceVelocityNE.north > 0 && first.referenceVelocityNE.east > 0);
  const next = telemetry(10200, { range: 4.95, azimuth: 10 });
  const second = step(c, 10200, d, next);
  assert.ok(Math.abs(second.drive.progressMps - 0.175) < 1e-6);
  assert.ok(second.drive.speedErrorMps < second.forwardSpeedMps);
  const duplicate = step(c, 10250, d, next);
  assert.deepEqual(duplicate.measuredVelocityNE, second.measuredVelocityNE);
  assert.equal(duplicate.rangeRateMps, second.rangeRateMps);
  const gap = step(c, 10800, d, telemetry(10800, { range: 5.1, azimuth: 10 }));
  assert.deepEqual(gap.measuredVelocityNE, { north: 0, east: 0 });
});

test('board profile uses bounded same-direction arcs on both sides only with motion and stopping room', () => {
  for (const sign of [-1, 1]) {
    const c = new CinematographyExecutor(profile);
    const d = moving({ radialMps: 0, tangentialMps: sign * 0.8 });
    let out;
    let last = [0, 0];
    for (let i = 0; i < 16; i++) {
      out = step(c, 10000 + i * 100, d);
      const diff = out.steeringDegrees * 100 / 45;
      const motors = [out.throttlePercent + diff, out.throttlePercent - diff];
      assert.ok(motors.every((m, j) => m >= 0 && m <= 90 && m - last[j] <= 3.00001));
      assert.ok(out.throttlePercent <= 13.50001);
      if (i === 1) assert.ok(sign * diff > 0 && out.throttlePercent > 0);
      last = motors;
    }
    assert.equal(out.drive.arcActive, true);
    assert.ok(sign * out.steeringDegrees > 0 && out.throttlePercent > 0);
    const noMove = step(c, 11600, moving({ radialMps: 0 }), telemetry(11600), 125);
    assert.equal(noMove.throttlePercent, 0); assert.equal(noMove.steeringDegrees, 0);
    assert.equal(noMove.drive.arcActive, false);
    const near = new CinematographyExecutor(profile);
    step(near, 12000, d, telemetry(12000, { range: 3.35 }));
    const gated = step(near, 12100, d, telemetry(12100, { range: 3.35 }));
    assert.equal(gated.drive.gate, 'braking_margin');
    assert.equal(gated.throttlePercent, 0); assert.equal(gated.steeringDegrees, 0);
  }
});

test('a slower envelope overrides slew immediately, stop and disarm discard past thrust and station', () => {
  const c = new CinematographyExecutor(profile);
  const d = moving();
  let out;
  for (let at = 10000; at <= 11500; at += 100) out = step(c, at, d);
  assert.ok(out.throttlePercent > 20);
  const turned = step(c, 11600, d, telemetry(11600, { yaw: 80, azimuth: -80 }));
  assert.equal(turned.drive.arcActive, true);
  assert.ok(turned.throttlePercent > 0 && turned.throttlePercent <= 13.5);
  const stop = step(c, 11700, decision({ mode: 'world_hold', intentId: 1 }));
  assert.equal(stop.throttlePercent, 0); assert.equal(stop.steeringDegrees, 0);
  assert.equal(c.reference, null); assert.equal(c.drive.cruise, 0);
  const resume = moving({ intentId: 2 });
  const first = step(c, 11800, resume, telemetry(11800, { range: 6 }));
  assert.deepEqual(first.referenceOffsetNE, first.actualOffsetNE);
  assert.equal(first.throttlePercent, 0);
  assert.ok(step(c, 11900, resume, telemetry(11900, { range: 6 })).throttlePercent > 0);
  const fault = step(c, 12000, resume, { ...telemetry(12000), armed: false });
  assert.equal(fault.safe, false); assert.equal(c.reference, null);
  assert.equal(c.drive.cruise, 0); assert.deepEqual(c.drive.propulsion.limiter.motors, { left: 0, right: 0 });
});

test('stereo uses the identical station interface and stale stereo never requests an arc', () => {
  const c = new CinematographyExecutor(profile), d = moving({ radialMps: 0, tangentialMps: 1 });
  const frame = at => ({ ...telemetry(at), positionSource: 'stereo' });
  step(c, 10000, d, frame(10000));
  const out = step(c, 10100, d, frame(10100));
  assert.ok(out.drive.arcActive && out.throttlePercent > 0);
  const stale = step(c, 11000, d, frame(10100));
  assert.equal(stale.reason, 'stereo_unavailable');
  assert.equal(stale.throttlePercent, 0); assert.equal(stale.steeringDegrees, 0);
});

test('fresh raw or fused near distances override a permissive position without replacing the trajectory', () => {
  const d = moving({ radialMps: 0, tangentialMps: 1 });
  for (const sensor of ['raw', 'fused', 'receiver']) {
    const c = new CinematographyExecutor(profile);
    step(c, 10000, d);
    assert.ok(step(c, 10100, d).throttlePercent > 0);
    const t = telemetry(10200);
    if (sensor === 'fused') Object.assign(t.uwb, { fusedSafetyDistanceM: 3.01, fusedSafetyUpdatedAt: 10200 });
    else Object.assign(sensor === 'raw' ? t.uwb : t.uwb.sensors[0], { rawDistanceM: 3.01, rawDistanceUpdatedAt: 10200 });
    const out = step(c, 10200, d, t);
    assert.equal(out.reason, 'holding_distance'); assert.equal(out.distanceM, 5);
    assert.equal(out.throttlePercent, 0); assert.equal(out.steeringDegrees, 0);
    assert.equal(c.drive.cruise, 0);
    assert.equal(step(c, 10300, d, telemetry(10300, { range: 3.2 })).reason, 'holding_distance');
    assert.equal(step(c, 10400, d).throttlePercent, 0);
  }
});

test('zero motion clears a prior moving station and repeated timestamps cannot hide closure', () => {
  const c = new CinematographyExecutor(profile);
  const d = moving();
  step(c, 10000, d);
  const duplicate = telemetry(10100, { range: 4.9 });
  duplicate.uwb.measurementUpdatedAt = 10000;
  step(c, 10100, d, duplicate);
  const fresh = step(c, 10200, d, telemetry(10200, { range: 4.9 }));
  assert.ok(fresh.rangeRateMps < -0.1);
  for (let i = 3; i < 12; i++) step(c, 10000 + i * 100, d);
  const stop = step(c, 11200, moving({ radialMps: 0 }));
  assert.equal(stop.executedMode, 'stop'); assert.equal(stop.referenceOffsetNE, null);
  assert.equal(stop.throttlePercent, 0); assert.equal(stop.steeringDegrees, 0);
  assert.equal(c.drive.cruise, 0);
});

const assisted = { ...profile, arc_follow: { enabled: true, max_speed_mps: 0.3 },
  relative_min_effective_throttle_percent: 35 };

test('rear start floor ramps both motors, then drops immediately once raw bow progress approaches target', () => {
  for (const sign of [-1, 1]) {
    const c = new CinematographyExecutor(assisted), d = moving();
    let out;
    let last = [0, 0];
    for (let i = 0; i <= 25; i++) {
      const at = 10000 + i * 100;
      out = step(c, at, d, telemetry(at, { azimuth: sign * 90 }));
      const diff = out.steeringDegrees * 100 / 45;
      const motors = [out.throttlePercent + diff, out.throttlePercent - diff];
      assert.ok(motors.every((m, j) => m >= 0 && m <= 90 && m - last[j] <= 3.00001));
      if (i > 0) assert.ok(sign * diff > 0);
      last = motors;
    }
    assert.equal(out.drive.startFloorPercent, 35);
    assert.equal(out.forwardSpeedMps, 0.3); assert.equal(out.throttlePercent, 35);
    assert.equal(c.drive.cruise, 0);
    // A 2.6 cm displacement along the bow in 100 ms is already >80% of 0.3 m/s.
    const azimuth = sign * (90 + Math.atan2(0.026, 5) * 180 / Math.PI);
    const fast = step(c, 12600, d, telemetry(12600, { azimuth, range: Math.hypot(0.026, 5) }));
    assert.ok(fast.drive.progressMps < 0.24);
    assert.equal(fast.drive.startFloorPercent, 0);
    assert.ok(fast.throttlePercent <= 13.5);
    const near = step(c, 12700, d, telemetry(12700, { range: 3.05, azimuth }));
    assert.equal(near.throttlePercent, 0); assert.equal(near.steeringDegrees, 0);
  }
});

test('start floor needs adequate braking distance, a fresh pair of measurements and explicit turn intent', () => {
  const c = new CinematographyExecutor(assisted), d = moving();
  for (let i = 0; i < 25; i++) {
    const at = 10000 + i * 100;
    const x = step(c, at, d, telemetry(at, { azimuth: 90, range: 4 }));
    if (i) assert.equal(x.drive.startFloorPercent, 0);
    assert.ok(x.throttlePercent <= 13.5);
  }
  c.reset();
  const frame = telemetry(13000, { azimuth: 90 });
  step(c, 13000, d, frame);
  assert.equal(step(c, 13100, d, frame).drive.startFloorPercent, 0);
  const second = telemetry(13200, { azimuth: 90 });
  assert.equal(step(c, 13200, d, second).drive.startFloorPercent, 35);
  assert.equal(step(c, 13500, d, second).drive.startFloorPercent, 0);
  const gimbal = step(c, 13600, decision({ intentId: 1 }), telemetry(13600, { azimuth: 90 }), 130);
  assert.equal(gimbal.throttlePercent, 0); assert.equal(gimbal.steeringDegrees, 0);
});
