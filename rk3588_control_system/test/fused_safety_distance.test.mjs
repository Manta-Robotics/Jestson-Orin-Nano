import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateUwbStereo } from '../backend/uwb_stereo_fusion.js';
import { selectRelativeControlTelemetry } from '../backend/relative_position_control.js';
import { UwbFollowController } from '../backend/uwb_follow.js';

const now = 1800000000000;
const measured = (source, distance, at = now) => ({ schema_version: 1, source, sensor_id: source,
  target_type: 'swim_cap', model_id: source === 'stereo' ? 'pink_cap_v1' : null,
  captured_at_ms: at, frame_id: `${source}/f1`, status: 'detected', model_confidence: 1,
  image: source === 'stereo' ? { width: 640, height: 480, bbox_xyxy_px: [300, 200, 330, 230] } : null,
  position: { valid: true, frame: 'body_frd', forward_m: distance, right_m: 0,
    down_m: 0, calibration_id: source + '-measured' } });
const boat = () => ({ armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
  attitude: { yaw: 0, yawRateDegS: 0, updatedAt: now },
  uwb: { online: true, fresh: true, distanceM: 4.5, azimuthDeg: 0, measurementUpdatedAt: now } });
const config = { execution_mode: 'relative_imu', safety_distance_m: 3, following_distance_m: 3.1 };

test('a near contributor stops propulsion even when the weighted fused point is farther than the limit', () => {
  for (const [u, s] of [[2.9, 4.5], [4.5, 2.9]]) {
    const fusion = evaluateUwbStereo({ uwb: measured('uwb', u), stereo: measured('stereo', s),
      now, enabled: true, config: { visionWeight: 0.5 } });
    assert.equal(fusion.status, 'fused');
    assert.equal(fusion.observation.safety_range.distance_m, 2.9);
    assert.ok(fusion.result.distanceM > config.safety_distance_m);
    const telemetry = selectRelativeControlTelemetry({ telemetry: boat(), source: 'uwb+vision',
      target: 'swim_cap', fusion, now });
    const result = new UwbFollowController(config).update({ now, telemetry, connected: true });
    assert.equal(result.safe, false);
    assert.equal(result.reason, 'holding_distance');
    assert.equal(result.throttlePercent, 0);
    assert.equal(result.steeringDegrees, 0);
  }
});

test('the conservative near-distance gate includes the exact safety boundary', () => {
  const telemetry = boat();
  Object.assign(telemetry.uwb, { fusedSafetyDistanceM: 3, fusedSafetyUpdatedAt: now });
  const result = new UwbFollowController(config).preflight({ now, telemetry, connected: true });
  assert.equal(result.reason, 'holding_distance');
});

test('legacy UWB and expired fusion safety samples do not acquire a new permanent hold', () => {
  for (const fields of [{}, { fusedSafetyDistanceM: 2, fusedSafetyUpdatedAt: now - 60000 }]) {
    const telemetry = boat(); Object.assign(telemetry.uwb, fields);
    const result = new UwbFollowController(config).preflight({ now, telemetry, connected: true });
    assert.equal(result.safe, true);
  }
});
