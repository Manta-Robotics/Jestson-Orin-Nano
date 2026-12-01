import test from 'node:test';
import assert from 'node:assert/strict';
import { PerceptionService } from '../backend/perception_service.js';
import { selectRelativeControlTelemetry } from '../backend/relative_position_control.js';
import { UwbFollowController } from '../backend/uwb_follow.js';

const now = 1800000000000;
const boat = () => ({ armed: true, flightMode: 'ACRO', attitude: { yaw: 0, yawRateDegS: 0, updatedAt: now },
  gps: { fixType: 3 }, ekf: { healthy: true, updatedAt: now }, position: { updatedAt: now },
  velocity: { vx: 0, vy: 0 }, acroControl: { ready: true, updatedAt: now } });
const run = (telemetry, config) => new UwbFollowController({ execution_mode: 'acro', ...config })
  .update({ now, telemetry, connected: true });

test('stereo ACRO FOV and speed ignore the UWB receiver installation calibration', () => {
  const perception = new PerceptionService();
  assert.equal(perception.ingest({ schema_version: 1, sensor_id: 'stereo', source: 'stereo', target_type: 'swimmer',
    model_id: 'swimmer', stream_epoch: 'boot', sequence: 1, captured_at_ms: now, frame_id: 'boot/f1',
    status: 'detected', model_confidence: 0.9, image: { width: 640, height: 480, bbox_xyxy_px: [300, 200, 330, 230] },
    position: { valid: true, frame: 'body_frd', forward_m: 6, right_m: 0, down_m: 0, calibration_id: 'measured' } }, now).ok, true);
  for (const config of [{}, { bearing_offset_deg: 40 }, { bearing_sign: -1, bearing_scale: 0.7, bearing_offset_deg: -40 }]) {
    const controller = new UwbFollowController({ execution_mode: 'acro', ...config });
    const telemetry = selectRelativeControlTelemetry({ telemetry: boat(), source: 'stereo', target: 'swimmer',
      perception, now, calibration: controller.config });
    const result = controller.update({ now, telemetry, connected: true });
    assert.equal(result.safe, true);
    assert.equal(result.bearingDeg, 0);
    assert.equal(result.fovProjectedBearingDeg, 0);
    assert.equal(result.fovSpeedScale, 1);
    assert.ok(result.throttlePercent > 0);
  }
});

test('a fused body-FRD head uses its canonical bearing for ACRO FOV', () => {
  const telemetry = { ...boat(), positionSource: 'uwb+vision', uwb: {
    online: true, fresh: true, measurementUpdatedAt: now, distanceM: 6, azimuthDeg: 20,
    coordinateFrame: 'body_frd', followBearingDeg: 0 } };
  const result = run(telemetry, { bearing_offset_deg: 40, bearing_sign: -1 });
  assert.equal(result.safe, true);
  assert.equal(result.bearingDeg, 0);
  assert.equal(result.fovProjectedBearingDeg, 0);
  assert.equal(result.fovSpeedScale, 1);
});

test('legacy UWB receiver-space telemetry retains its original calibrated FOV limit', () => {
  const telemetry = { ...boat(), uwb: { online: true, fresh: true, measurementUpdatedAt: now,
    distanceM: 6, azimuthDeg: 0 } };
  const result = run(telemetry, { bearing_offset_deg: 40 });
  assert.equal(result.safe, true);
  assert.equal(result.bearingDeg, 40);
  assert.equal(result.fovProjectedBearingDeg, 40);
  assert.equal(result.fovSpeedScale, 0);
  assert.equal(result.throttlePercent, 0);
});
