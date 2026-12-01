import test from 'node:test';
import assert from 'node:assert/strict';
import { stereoPacket, validateCalibration, StereoTaskAdapter } from '../scripts/stereo_observation_producer.mjs';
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

test('live task adapter forwards one desired model and only its acknowledged current measurements', async () => {
  const tasks = [], posts = [];
  const adapter = new StereoTaskAdapter({ calibration, sensorId: 'stereo-front', streamEpoch: 'worker-1',
    clock: () => 10020, writeTask: task => tasks.push(task), post: async (path, data) => posts.push({ path, data }) });
  const task = { request_id: 'request-1', generation: 1, target_type: 'swim_cap', requested_at_ms: 9990 };
  adapter.acceptTask(task); adapter.acceptTask(task);
  assert.equal(tasks.length, 1);
  const header = { request_id: task.request_id, generation: 1, target_type: 'swim_cap', model_id: 'pink_cap_v1' };
  assert.equal((await adapter.consume({ ...sample, ...header, type: 'observation' })).accepted, false);
  await adapter.consume({ ...header, type: 'ack', state: 'loading' });
  await adapter.consume({ ...header, type: 'ack', state: 'ready' });
  const output = await adapter.consume({ ...sample, ...header, type: 'observation' });
  assert.equal(output.accepted, true);
  assert.equal(output.packet.task_request_id, 'request-1');
  assert.equal(output.packet.task_generation, 1);
  assert.equal(output.packet.captured_at_ms, sample.captured_at_ms);
  assert.equal(posts.at(-1).path, '/api/perception/observations');
  adapter.acceptTask({ ...task, request_id: 'request-2', generation: 2, target_type: 'vessel' });
  assert.equal((await adapter.consume({ ...sample, ...header, type: 'observation' })).reason, 'retired_task');
  assert.equal((await adapter.consume({ ...header, type: 'ack', state: 'ready' })).reason, 'retired_task');
  assert.equal(posts.length, 3);
});

test('a delayed ready response cannot mark a replacement task loaded', async () => {
  let resolve;
  const adapter = new StereoTaskAdapter({ calibration, sensorId: 'stereo-front',
    writeTask() {}, post: () => new Promise(done => { resolve = done; }) });
  adapter.acceptTask({ request_id: 'old', generation: 1, target_type: 'swimmer', requested_at_ms: 10000 });
  const pending = adapter.consume({ request_id: 'old', generation: 1, target_type: 'swimmer', model_id: 'swimmer', type: 'ack', state: 'ready' });
  adapter.acceptTask({ request_id: 'new', generation: 2, target_type: 'vessel', requested_at_ms: 10001 });
  resolve();
  assert.equal((await pending).accepted, false);
  assert.equal(adapter.loaded, null);
});
