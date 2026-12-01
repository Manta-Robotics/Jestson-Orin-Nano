import assert from 'node:assert/strict';
import test from 'node:test';
import { PerceptionService, installPerceptionApi } from '../backend/perception_service.js';

const now = 1_800_000_000_000;
const packet = (overrides = {}) => ({ schema_version: 1, sensor_id: 'stereo-main', source: 'stereo',
  target_type: 'swim_cap', model_id: 'pink_cap_v1', stream_epoch: 'boot-a', sequence: 10,
  captured_at_ms: now - 10, frame_id: 'frame-10', status: 'detected',
  image: { width: 1280, height: 720, bbox_xyxy_px: [600, 200, 650, 250] },
  model_confidence: 0.8, selection_score: 3.4,
  position: { valid: true, frame: 'body_frd', forward_m: 5, right_m: 1, down_m: 0.2, calibration_id: 'stereo-extrinsic-v1' },
  ...overrides });

test('sensor head retains measured image and calibrated metric position without treating ranking as confidence', () => {
  const service = new PerceptionService();
  assert.equal(service.ingest(packet(), now).ok, true);
  const output = service.latest('stereo', 'swim_cap', now);
  assert.equal(output.position.forward_m, 5);
  assert.equal(output.model_confidence, 0.8);
  assert.equal(output.selection_score, 3.4);
  output.position.forward_m = 99;
  assert.equal(service.latest('stereo', 'swim_cap', now).position.forward_m, 5);
  assert.equal(service.latest('stereo', 'swimmer', now), null);
});

test('a fresh no_target frame immediately invalidates the previous position', () => {
  const service = new PerceptionService();
  service.ingest(packet(), now);
  const missing = packet({ sequence: 11, captured_at_ms: now, status: 'no_target',
    image: { width: 1280, height: 720, bbox_xyxy_px: null }, model_confidence: null, position: null });
  assert.equal(service.ingest(missing, now).ok, true);
  assert.equal(service.latest('stereo', 'swim_cap', now).status, 'no_target');
  assert.equal(service.latest('stereo', 'swim_cap', now).position, null);
  assert.equal(service.capabilities(now).stereo.swim_cap.position_available, false);
});

test('2D-only mono and invalid stereo depth cannot become control position', () => {
  const service = new PerceptionService();
  assert.equal(service.ingest(packet({ source: 'mono' }), now).code, 'PERCEPTION_MONO_RANGE');
  assert.equal(service.ingest(packet({ source: 'mono', position: null }), now).ok, true);
  assert.equal(service.latest('mono', 'swim_cap', now).position, null);
  assert.equal(service.ingest(packet({ position: null }), now).ok, true);
  assert.equal(service.latest('stereo', 'swim_cap', now).depth_valid, false);
});

test('stale, future, repeated and reordered observations never refresh control data', () => {
  const service = new PerceptionService();
  assert.equal(service.ingest(packet({ captured_at_ms: now - 501 }), now).code, 'PERCEPTION_STALE');
  assert.equal(service.ingest(packet({ captured_at_ms: now + 51 }), now).code, 'PERCEPTION_FUTURE');
  service.ingest(packet(), now);
  assert.equal(service.ingest(packet(), now).code, 'PERCEPTION_ORDER');
  assert.equal(service.ingest(packet({ sequence: 9, captured_at_ms: now }), now).code, 'PERCEPTION_ORDER');
  assert.equal(service.latest('stereo', 'swim_cap', now + 501), null);
});

test('a producer restart can reset sequence but an old epoch can never take control again', () => {
  const service = new PerceptionService();
  service.ingest(packet(), now);
  assert.equal(service.ingest(packet({ stream_epoch: 'boot-b', sequence: 0, captured_at_ms: now }), now).ok, true);
  assert.equal(service.ingest(packet({ stream_epoch: 'boot-a', sequence: 11, captured_at_ms: now + 1 }), now + 1).code, 'PERCEPTION_ORDER');
  assert.equal(service.ingest(packet({ stream_epoch: 'boot-c', sequence: 0, captured_at_ms: now - 1 }), now + 1).code, 'PERCEPTION_ORDER');
});

test('calibration, frame, finite coordinates and image bounds are checked before caching', () => {
  const service = new PerceptionService();
  for (const position of [
    { ...packet().position, calibration_id: '' }, { ...packet().position, frame: 'camera_optical' },
    { ...packet().position, forward_m: NaN }, { ...packet().position, right_m: 101 }
  ]) assert.equal(service.ingest(packet({ position }), now).ok, false);
  assert.equal(service.ingest(packet({ image: { width: 1280, height: 720, bbox_xyxy_px: [1200, 0, 1300, 10] } }), now).code, 'PERCEPTION_BOX');
  assert.equal(service.latest('stereo', 'swim_cap', now), null);
});

test('a second sensor cannot replace a currently fresh channel', () => {
  const service = new PerceptionService();
  service.ingest(packet(), now);
  assert.equal(service.ingest(packet({ sensor_id: 'stereo-other', captured_at_ms: now }), now).code, 'PERCEPTION_SENSOR_CONFLICT');
  assert.equal(service.ingest(packet({ sensor_id: 'stereo-other', captured_at_ms: now + 600 }), now + 600).ok, true);
});

test('worker invalidation preserves replay history and broker frame correlation IDs', () => {
  const service = new PerceptionService();
  assert.equal(service.ingest(packet({ frame_id: 'boot-a/f123' }), now).ok, true);
  assert.equal(service.latest('stereo', 'swim_cap', now).frame_id, 'boot-a/f123');
  assert.equal(service.invalidate('stereo', 'swim_cap', 'different-sensor'), false);
  assert.equal(service.invalidate('stereo', 'swim_cap', 'stereo-main'), true);
  assert.equal(service.latest('stereo', 'swim_cap', now), null);
  assert.equal(service.ingest(packet(), now).code, 'PERCEPTION_ORDER');
  assert.equal(service.ingest(packet({ frame_id: 'boot-a/../f123' }), now).code, 'PERCEPTION_IDENTITY');
});

test('camera diagnostics stay separate from calibrated control position', () => {
  const service = new PerceptionService();
  assert.equal(service.ingest(packet({ position: null, diagnostics: {
    frame: 'camera_optical_rdf', xyz_camera_m: [1, 0.2, 5], depth_m: 5
  } }), now).ok, true);
  assert.equal(service.latest('stereo', 'swim_cap', now).position, null);
  assert.equal(service.ingest(packet({ depth_m: NaN }), now).code, 'PERCEPTION_DIAGNOSTIC_SCHEMA');
});

test('HTTP ingress is board-local by default and does not trust forwarding headers', () => {
  const routes = new Map();
  const app = { get(path, handler) { routes.set('GET ' + path, handler); }, post(path, handler) { routes.set('POST ' + path, handler); } };
  const service = new PerceptionService();
  installPerceptionApi(app, service);
  const response = () => ({ statusCode: 200, status(code) { this.statusCode = code; return this; }, json(body) { this.body = body; return this; } });
  const handler = routes.get('POST /api/perception/observations');
  const remote = response();
  handler({ socket: { remoteAddress: '192.0.2.10' }, headers: { 'x-forwarded-for': '127.0.0.1' }, body: packet() }, remote);
  assert.equal(remote.statusCode, 403);
  const local = response();
  handler({ socket: { remoteAddress: '::1' }, body: packet({ captured_at_ms: Date.now() }) }, local);
  assert.equal(local.statusCode, 200);
  assert.equal(local.body.success, true);
});
