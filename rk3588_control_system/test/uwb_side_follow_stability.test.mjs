import assert from 'node:assert/strict';
import test from 'node:test';
import { UwbSideFollowController } from '../backend/uwb_side_follow_jetson.js';

const RAD = Math.PI / 180;

function vessel(coverage = 180) {
  return new UwbSideFollowController({
    bearing_sign: 1,
    bearing_scale: 1,
    bearing_offset_deg: 0,
    side_receiver_fov_half_deg: coverage,
    uwb_timeout_ms: 450,
    relative_steering_limit_deg: 18,
    safety_distance_m: 0.3,
  });
}

function packet(at, x, y) {
  return {
    armed: true,
    flightMode: 'MANUAL',
    pilotSteering: { ready: true, type: 0 },
    attitude: { yaw: 0, yawRateDegS: 0, updatedAt: at },
    uwb: {
      online: true,
      fresh: true,
      distanceM: Math.hypot(x, y),
      azimuthDeg: Math.atan2(y, x) / RAD,
      measurementUpdatedAt: at,
      measurementStatus: 'trusted',
      activeReceiverIds: [1],
      sensors: [{ receiverId: 1, tagId: 42, valid: true }],
    },
  };
}

test('360-degree coverage admits either aft quarter and keeps output forward-only', () => {
  for (const [mode, side] of [['left', 1], ['right', -1]]) {
    const controller = vessel();
    controller.setMode(mode);
    let result;
    for (let i = 0; i < 25; i++) {
      const now = 10000 + i * 100;
      result = controller.update({ now, connected: true, telemetry: packet(now, -2.5 + .035 * i, side * 2) });
    }
    assert.equal(result.reason, 'side_tracking');
    assert.ok(Math.abs(result.bearingDeg) > 90);
    assert.equal(result.operatingBearingDeg, side * 90);
    assert.ok(result.throttlePercent >= 0);
    assert.ok(Math.abs(result.steeringDegrees) <= 4);
  }
});

test('the controller retains a configured half-plane limit and centers outputs out of coverage', () => {
  const controller = vessel(90);
  const now = 10000;
  const result = controller.update({ now, connected: true, telemetry: packet(now, -1, 2) });
  assert.equal(result.reason, 'side_target_outside_coverage');
  assert.equal(result.throttlePercent, 0);
  assert.equal(result.steeringDegrees, 0);
});

test('loss of side measurements still requests neutral while awaiting a fresh observation', () => {
  const controller = vessel();
  let result;
  for (let i = 0; i < 24; i++) {
    const now = 10000 + 100 * i;
    result = controller.update({ now, connected: true, telemetry: packet(now, 2 + .035 * i, 2) });
  }
  assert.equal(result.reason, 'side_tracking');
  const telemetry = packet(13000, 3, 2);
  telemetry.uwb.fresh = false;
  result = controller.update({ now: 13000, connected: true, telemetry });
  assert.equal(result.reason, 'uwb_waiting_position');
  assert.equal(result.throttlePercent, 0);
  assert.equal(result.steeringDegrees, 0);
});
