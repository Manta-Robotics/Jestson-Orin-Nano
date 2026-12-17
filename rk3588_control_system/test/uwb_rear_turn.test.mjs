import test from 'node:test';
import assert from 'node:assert/strict';
import { UwbFollowController } from '../backend/uwb_follow.js';
import { RearReversal, rearDemand } from '../backend/uwb_rear_follow.js';

function makeController(enabled = true, speed = 2) {
  return new UwbFollowController({
    jetson_uwb_only: true, rear_stabilization_enabled: enabled,
    execution_mode: 'relative_imu', relative_nmpc: { enabled: false },
    arc_follow: { enabled: true }, following_distance_m: 0.5, safety_distance_m: 0.3,
    bearing_sign: -1, bearing_offset_deg: 0, bearing_scale: 1,
    steering_slew_deg_s: 9, relative_steering_limit_deg: 18,
    commissioning_mode: true, commissioning_speed_mps: speed, max_speed_mps: 2,
    relative_throttle_limit_percent: 90, relative_throttle_accel_percent_s: 30
  });
}

function frame(now, bearing, yawRateDegS, distanceM = 3) {
  return { now, connected: true, telemetry: {
    armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 3 },
    attitude: { yaw: 0, yawRateDegS, updatedAt: now },
    uwb: { controlSource: 'raw', distanceM, azimuthDeg: -bearing, online: true,
      measurementStatus: 'trusted', measurementUpdatedAt: now, fresh: true,
      activeReceiverIds: [1], sensors: [{ receiverId: 1, tagId: 7, valid: true,
        rawDistanceM: distanceM, rawDistanceUpdatedAt: now }] }
  } };
}

test('rear controller anticipates a bow crossing without braking a co-rotating line of sight', () => {
  const c = makeController().config;
  for (const side of [-1, 1]) {
    const sample = { range: 3, rate: 0, fastRate: 0, trend: 0, bearing: side * 30, sightRate: 0, dt: 0.1 };
    const input = { distance: 3, cruise: 32, throttle: 32, steering: side * 9,
      yawRate: side * 34, brakingLimit: 1, dt: 0.1 };
    const crossing = rearDemand(c, sample, input);
    assert.ok(side * crossing.steer < 0);
    assert.ok(crossing.requested <= 23);
    const parallel = rearDemand(c, { ...sample, sightRate: input.yawRate }, input);
    assert.ok(side * parallel.steer > 0);
    const brake = rearDemand(c, { ...sample, rate: -1.2, fastRate: -1.2, trend: -1.2 },
      { ...input, distance: 0.8, brakingLimit: 0.1 });
    assert.equal(brake.requested, 0);
  }
});

test('small errors stay in the pilot deadband unless the bow is still rotating quickly', () => {
  const c = makeController().config;
  const sample = { range: 2, rate: 0, fastRate: 0, trend: 0, sightRate: 0, dt: 0.1 };
  const input = { distance: 2, cruise: 32, throttle: 32, steering: 0, yawRate: 0, brakingLimit: 0.5, dt: 0.1 };
  for (const side of [-1, 1]) {
    assert.ok(Math.abs(rearDemand(c, { ...sample, bearing: side * 2 }, input).steer) < 3.4);
    assert.ok(side * rearDemand(c, { ...sample, bearing: side * 6 }, input).steer > 3.4);
    const crossing = rearDemand(c, { ...sample, bearing: 0 }, { ...input, yawRate: side * 18 });
    assert.ok(side * crossing.steer < -3.4);
  }
});

test('fast rear turns unwind early and leave motor acceleration for the inside propeller', () => {
  const c = makeController().config;
  for (const side of [-1, 1]) {
    // The sight line is still rotating with the bow. A relative-rate
    // predictor alone would keep demanding large differential here.
    const sample = { range: 3.1, rate: 0, fastRate: 0, trend: 0, dt: 0.1,
      bearing: side * 18, sightRate: side * 21, sightTrend: side * 21 };
    const input = { distance: 3.1, throttle: 30, cruise: 30, steering: side * 9,
      yawRate: side * 21, brakingLimit: 1, dt: 0.1 };
    const result = rearDemand(c, sample, input);
    assert.ok(side * result.steer > 0 && side * result.steer < 5);
    const differential = c.steeringSlewDegS * input.dt / 0.45;
    assert.ok(result.requested > input.throttle);
    assert.ok(result.requested - input.throttle + differential <= c.throttleAccelPercentS * input.dt + 1e-9);
    const crossing = rearDemand(c, { ...sample, bearing: 0, sightRate: 0 }, input);
    assert.ok(side * crossing.steer < -3.4);
    const braking = rearDemand(c, { ...sample, rate: -1, fastRate: -1, trend: -1 },
      { ...input, distance: 1.1, brakingLimit: 0.1 });
    assert.equal(braking.requested, 0);
  }
});

test('rear follower coasts as the lead slows after a turn despite a lagging distance trend', () => {
  const c = makeController().config;
  const sample = { range: 1.22, rate: -0.4, fastRate: -0.51, trend: 0.1, bearing: 3, sightRate: 0, dt: 0.1 };
  const input = { distance: 1.15, cruise: 35, throttle: 42, steering: 3, yawRate: 5, brakingLimit: 0.3, dt: 0.1 };
  const stopping = rearDemand(c, sample, input);
  assert.equal(stopping.coast, true);
  assert.equal(stopping.requested, 0);
  assert.equal(rearDemand(c, { ...sample, rate: -0.1 }, input).coast, false);
  assert.equal(rearDemand(c, { ...sample, fastRate: 0 }, input).coast, false);
  assert.equal(rearDemand(c, sample, { ...input, distance: 2.5 }).coast, false);
});

test('after a turn, sustained closure limits acceleration without clipping matched cruise', () => {
  const c = makeController().config;
  const sample = { range: 1.3, rate: -0.15, fastRate: -0.15, trend: -0.15, bearing: 4, sightRate: 0, dt: 0.1 };
  const input = { distance: 1.3, cruise: 42, throttle: 42, steering: 0, yawRate: 0, brakingLimit: 0.5, dt: 0.1 };
  const approach = rearDemand(c, sample, input);
  assert.equal(approach.coast, false);
  assert.ok(approach.requested > 0 && approach.requested < input.throttle);
  const level = rearDemand(c, { ...sample, rate: 0, fastRate: 0, trend: 0 }, input);
  assert.ok(level.requested >= input.throttle);
});

test('wide rear turns shed common thrust and unwind faster when rotating toward the target', () => {
  function drive(side, enabled, rate, speed, bearing = 50) {
    const ctl = makeController(enabled, speed);
    let result;
    for (let t = 1000; t <= 4000; t += 100) {
      result = ctl.update(frame(t, side * bearing, rate * side));
      assert.equal(result.planner, 'bearing_turn');
      assert.ok(Math.abs(result.steeringDegrees) <= 0.45 * result.throttlePercent + 1e-8);
    }
    return result;
  }
  for (const side of [-1, 1]) {
    const original = drive(side, false, 0);
    const turning = drive(side, true, 0);
    const toward = drive(side, true, 44);
    const away = drive(side, true, -44);
    assert.ok(turning.throttlePercent < original.throttlePercent);
    assert.equal(turning.steeringDegrees, away.steeringDegrees);
    assert.ok(side * toward.steeringDegrees < side * turning.steeringDegrees);
    // At 120° the bow is still far from the target. Yaw feedback alone
    // must reduce differential when already spinning quickly toward it.
    const fast = drive(side, true, 44, 2, 120);
    const slowTurn = drive(side, true, 12, 2, 120);
    assert.ok(side * fast.steeringDegrees < side * slowTurn.steeringDegrees);
    assert.equal(drive(side, true, -44, 2, 120).steeringDegrees, slowTurn.steeringDegrees);
    assert.equal(drive(side, false, 44).steeringDegrees, original.steeringDegrees);
    // A lower commissioning limit can already constrain the average thrust.
    const slow = drive(side, true, 0, 0.35);
    assert.ok(slow.throttlePercent <= drive(side, false, 0, 0.35).throttlePercent);
    assert.ok(drive(side, true, 44, 0.35).throttlePercent <= slow.throttlePercent);
  }
});

test('a sustained rear turn uses its own update clock, then resets on an actual gap', () => {
  const ctl = makeController();
  ctl.update(frame(1000, 15, 0));
  const arc = ctl.relativeImuControl.arcControl;
  for (let t = 1100; t <= 5100; t += 100) {
    const result = ctl.update(frame(t, 80, 12));
    assert.equal(result.planner, 'bearing_turn');
    assert.equal(ctl.relativeImuControl.arcControl, arc);
  }
  const restart = ctl.update(frame(5100 + ctl.config.navigationTimeoutMs + 1, -80, 0));
  assert.notEqual(ctl.relativeImuControl.arcControl, arc);
  assert.ok(restart.steeringDegrees < 0 && Math.abs(restart.steeringDegrees) <= 0.901);
});

test('wide to ordinary rear control keeps valid target motion through 45 degrees', () => {
  for (const side of [-1, 1]) {
    const ctl = makeController();
    for (let i = 0; i < 6; i++) {
      const result = ctl.update(frame(1000 + 100 * i, side * (60 - 2 * i), 0));
      assert.equal(result.planner, 'bearing_turn');
    }
    const observer = ctl.relativeImuControl.arcControl.turnObserver;
    assert.ok(side * observer.sightRate < -5);
    const originalRate = observer.sightRate;
    const repeat = frame(1550, side * 50, 0);
    repeat.telemetry.uwb.measurementUpdatedAt = 1500;
    ctl.update(repeat);
    assert.equal(observer.sightRate, originalRate);
    ctl.update(frame(1600, side * 44, 0));
    assert.equal(ctl.relativeImuControl.rear, observer);
    assert.ok(side * observer.sightTrend < 0);
    assert.ok(side * observer.sightRate < -5);
  }
});

test('a new tag, changed receiver, reordered measurement or stale turn cannot pass along its sight rate', () => {
  for (const change of ['tag', 'receiver', 'stream', 'reordered', 'gap']) {
    const ctl = makeController();
    ctl.update(frame(1000, 75, 0));
    ctl.update(frame(1100, 55, 0));
    const arc = ctl.relativeImuControl.arcControl;
    const old = arc.turnObserver;
    const input = frame(1200, 42, 0);
    const uwb = input.telemetry.uwb;
    if (change === 'tag') uwb.sensors[0].tagId++;
    if (change === 'receiver') uwb.activeReceiverIds = [2];
    if (change === 'stream') uwb.streamId = 'another-stream';
    if (change === 'reordered') uwb.measurementUpdatedAt = 1050;
    if (change === 'gap') uwb.measurementUpdatedAt = 1100 + ctl.config.uwbTimeoutMs + 1;
    assert.equal(arc.observerFor(uwb), null, change);
    if (change === 'gap') continue;
    const output = ctl.update(input);
    assert.notEqual(ctl.relativeImuControl.rear, old);
    if (output.safe) {
      // Some backends reject a changed tag before dispatch. The direct
      // controller instead starts from zero on the new observation.
      if (change !== 'reordered') assert.ok(Math.abs(output.steeringDegrees) <= 0.901);
      assert.equal(ctl.relativeImuControl.rear.sightRate, 0);
    } else {
      assert.equal(output.reason, 'target_identity_changed');
      assert.equal(output.throttlePercent, 0);
      assert.equal(output.steeringDegrees, 0);
      assert.equal(ctl.relativeImuControl.rear.at, null);
    }
  }
});

test('a slowing sight line cannot reapply heavy differential near the bow', () => {
  const c = makeController().config;
  for (const side of [-1, 1]) {
    const sample = { range: 2.3, rate: 0, trend: 0, fastRate: 0, bearing: side * 12,
      sightRate: side * 4, sightTrend: side * 11, dt: 0.1 };
    const input = { throttle: 36, cruise: 36, distance: 2.3, steering: side * 4,
      yawRate: side * 9, brakingLimit: 0.5, dt: 0.1 };
    const braking = rearDemand(c, sample, input);
    const tracking = rearDemand(c, { ...sample, sightTrend: sample.sightRate }, input);
    assert.ok(side * braking.steer < 3.4);
    assert.ok(side * tracking.steer > side * braking.steer);
    const counter = rearDemand(c, { ...sample, bearing: 0, range: 1.2, sightRate: 0 },
      { ...input, yawRate: side * 24, distance: 1.2 });
    assert.ok(side * counter.steer < -6.5);
  }
});

test('straightening the bow cannot restore pursuit thrust inside the coasting reserve', () => {
  const c = makeController().config;
  const sample = { range: 1.15, rate: -0.16, fastRate: -0.19, trend: -0.04, bearing: 0,
    sightRate: 0, sightTrend: 0, dt: 0.1 };
  const input = { distance: 1.15, throttle: 38, cruise: 37, steering: 0,
    yawRate: 0, brakingLimit: 0.35, dt: 0.1 };
  const coasting = rearDemand(c, sample, input);
  assert.ok(coasting.requested > 0 && coasting.requested <= 25);
  const opening = rearDemand(c, { ...sample, rate: 0.3, fastRate: 0.3, trend: 0.3 }, input);
  assert.ok(opening.requested > coasting.requested);
  const level = rearDemand(c, { ...sample, range: 0.5, rate: 0, fastRate: 0, trend: 0 },
    { ...input, distance: 0.5, cruise: 30, throttle: 30, brakingLimit: 0 });
  assert.equal(level.requested, 30);
});

// Inertial turn completion and the measured UWB bearing are independent.
function reciprocalFixture(side = 1, start = 172) {
  const c = makeController().config;
  const memory = new RearReversal();
  let stamp = 10000;
  const step = (angle, bearing, rate = 0, extra = {}) => {
    const { ms = 100, range = 3, ...changes } = extra;
    stamp += ms;
    const u = { ...frame(stamp, bearing, rate).telemetry.uwb, ...changes };
    const yaw = ((start + side * angle + 540) % 360) - 180;
    return memory.update(c, u, yaw, side * rate, side * bearing, range);
  };
  const enter = () => {
    for (let i = 0; i < 45; i++) assert.equal(step(0, 0), null);
    for (let i = 2; i <= 100; i += 2) assert.equal(step(i, Math.min(75, i), 20), null);
    for (let i = 102; i < 140; i += 2) step(i, 180 - i, 20);
    return step(140, 40, 20);
  };
  return { c, step, enter };
}

test('a reciprocal turn unwraps through north and damps both steering directions', () => {
  for (const side of [-1, 1]) {
    const { c, step, enter } = reciprocalFixture(side, side * 172);
    assert.deepEqual(enter(), { side, remaining: 40 });
    for (let i = 142; i < 180; i += 2) step(i, 184 - i, 20);
    const reversal = step(180, 7, 6);
    assert.equal(Math.abs(reversal.remaining), 0);
    assert.equal(step(181, 5, 0).remaining, -1);
    const sample = { reversal, range: 3, rate: 0, fastRate: 0, trend: 0,
      bearing: side * 7, sightRate: 0, sightTrend: 0, dt: 0.1 };
    const input = { distance: 3, throttle: 30, cruise: 30, steering: side * 4,
      yawRate: side * 6, brakingLimit: 1, dt: 0.1 };
    const braking = rearDemand(c, sample, input);
    assert.ok(side * braking.steer < -3.4);
    const returning = rearDemand(c, sample, { ...input, yawRate: -side * 6 });
    assert.ok(side * returning.steer > 3.4);
    const stopped = rearDemand(c, { ...sample, range: 0.65, rate: -1, fastRate: -1, trend: -1 },
      { ...input, distance: 0.65, brakingLimit: 0 });
    assert.equal(stopped.requested, 0);
  }
});

test('a reciprocal reference cannot be learned from duplicate fixes or from a partial turn', () => {
  const { step } = reciprocalFixture();
  for (let i = 0; i < 80; i++) step(0, 0, 0, { ms: 0 });
  assert.equal(step(140, 30, 15), null);
  const straight = reciprocalFixture();
  for (let i = 0; i < 50; i++) straight.step(0, 0);
  assert.equal(straight.step(120, 10, 5), null);
  assert.equal(straight.step(120, 15, 5), null);
});

test('the reciprocal reference expires on stream, receiver, tag or timing changes', () => {
  for (const extra of [{ streamId: 'other' }, { activeReceiverIds: [9] },
    { sensors: [{ receiverId: 1, tagId: 8 }] }, { ms: -5 }, { ms: 60000 }]) {
    const { enter, step } = reciprocalFixture();
    assert.ok(enter());
    assert.equal(step(144, 35, 18, extra), null);
  }
});

test('parallel closure preserves the exit course and a new turn releases it', () => {
  const { enter, step } = reciprocalFixture();
  enter();
  for (let i = 142; i < 180; i += 2) step(i, 182 - i, 20);
  for (let i = 0; i <= 35; i++) {
    const range = 4 - 0.08 * i;
    const bearing = Math.asin(0.3 / range) * 180 / Math.PI;
    assert.ok(step(180, bearing, 0, { range }));
  }
  let reading;
  for (let i = 0; i < 15; i++) reading = step(180, 32, 0, { range: 3 });
  assert.equal(reading, null);
});
