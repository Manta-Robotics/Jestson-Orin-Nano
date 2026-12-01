import test from 'node:test';
import assert from 'node:assert/strict';
import { stereoPacket, validateCalibration } from '../scripts/stereo_observation_producer.mjs';
import { PerceptionService } from '../backend/perception_service.js';

const calibration = { calibration_id: 'test-extrinsics', rotation_body_from_camera: [[0, 0, 1], [1, 0, 0], [0, 1, 0]], translation_body_m: [.2, -.1, .05] };
const producer = { sensorId: 'test-stereo', modelId: 'pink_cap_v1', targetType: 'swim_cap', streamEpoch: 'run-1', sequence: 0 };
const sample = { captured_at_ms: 10000, frame_id: 'left/f1', status: 'detected', image: { width: 1280, height: 720, bbox_xyxy_px: [100, 200, 130, 225] }, model_confidence: .8, depth_valid: true, xyz_camera_m: [1, .2, 5] };

test('camera optical RDF rotates and translates once into vessel FRD, preserving acquisition provenance', () => {
  const packet = stereoPacket(sample, calibration, producer);
  assert.deepEqual(packet.position, { valid: true, frame: 'body_frd', forward_m: 5.2, right_m: .9, down_m: .25, calibration_id: 'test-extrinsics' });
  assert.equal(packet.captured_at_ms, sample.captured_at_ms);
  assert.equal(packet.frame_id, 'left/f1');
  assert.equal(new PerceptionService().ingest(packet, 10020).ok, true);
});

test('no depth retains only measured 2D, no_target clears both heads and never reuses prior coordinates', () => {
  const flat = stereoPacket({ ...sample, depth_valid: false }, calibration, producer);
  assert.equal(flat.position, null);
  assert.deepEqual(flat.image.bbox_xyxy_px, sample.image.bbox_xyxy_px);
  const missing = stereoPacket({ ...sample, status: 'no_target' }, calibration, producer);
  assert.equal(missing.position, null);
  assert.equal(missing.image.bbox_xyxy_px, null);
  assert.equal(missing.model_confidence, null);
  assert.equal(new PerceptionService().ingest(missing, 10020).ok, true);
});

test('missing, reflected or scaled extrinsics and invalid depth cannot become control coordinates', () => {
  assert.throws(() => validateCalibration({}));
  assert.throws(() => validateCalibration({ ...calibration, rotation_body_from_camera: [[1, 0, 0], [0, 1, 0], [0, 0, -1]] }));
  assert.throws(() => validateCalibration({ ...calibration, rotation_body_from_camera: [[2, 0, 0], [0, 1, 0], [0, 0, 1]] }));
  assert.throws(() => stereoPacket({ ...sample, xyz_camera_m: [0, 0, NaN] }, calibration, producer));
  assert.throws(() => stereoPacket({ ...sample, xyz_camera_m: [0, 0, -1] }, calibration, producer));
  assert.equal(new PerceptionService().ingest(stereoPacket(sample, calibration, producer), 11000).code, 'PERCEPTION_STALE');
});
