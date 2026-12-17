import assert from 'node:assert/strict';
import test from 'node:test';
import { PerceptionService, installPerceptionApi } from '../backend/perception_service.js';

const frame = {
  sensor_id: 'stereo-front', stream_epoch: 'test-boot', sequence: 7,
  captured_at_ms: 1000, xyz_camera_m: [-1, 0, 1],
};

test('camera depth reports range and signed bearing and expires independently of tracking', () => {
  const service = new PerceptionService({ taskGuard: () => assert.fail('depth must not enter autonomous targets') });
  const result = service.ingestDepthProbe(frame, 1060);
  assert.equal(result.ok, true);
  assert.equal(result.sample.frame, 'camera_optical_rdf');
  assert.equal(result.sample.distance_m, Math.SQRT2);
  assert.equal(result.sample.bearing_deg, -45);
  assert.equal(result.sample.age_ms, 60);
  assert.equal(service.latestDepthProbe(1501), null);
  assert.equal(service.state(1060).observations.length, 0);
});

test('invalid depth clears the readout and older, stale or invalid input cannot restore it', () => {
  const service = new PerceptionService();
  assert.equal(service.ingestDepthProbe(frame, 1050).ok, true);
  const noDepth = { ...frame, sequence: 8, captured_at_ms: 1100, xyz_camera_m: null };
  assert.equal(service.ingestDepthProbe(noDepth, 1150).sample.distance_m, null);
  assert.equal(service.ingestDepthProbe(frame, 1150).statusCode, 409);
  assert.equal(service.ingestDepthProbe(noDepth, 1601).statusCode, 422);
  assert.equal(service.ingestDepthProbe({ ...noDepth, xyz_camera_m: [1, 2, 0] }, 1150).statusCode, 400);
  assert.equal(service.latestDepthProbe(1160).bearing_deg, null);
});

test('depth route rejects non-loopback publishers, and state exposes a current reading', () => {
  const routes = new Map();
  const app = { get: (url, fn) => routes.set(`get ${url}`, fn), post: (url, fn) => routes.set(`post ${url}`, fn) };
  const service = new PerceptionService();
  installPerceptionApi(app, service);
  const sample = { ...frame, captured_at_ms: Date.now() };
  function response() {
    return { statusCode: 200, status(code) { this.statusCode = code; return this; }, set() { return this; }, json(data) { this.body = data; return this; } };
  }
  const post = routes.get('post /api/perception/depth');
  const denied = post({ socket: { remoteAddress: '192.168.55.99' }, body: sample }, response());
  assert.equal(denied.statusCode, 403);
  const accepted = post({ socket: { remoteAddress: '127.0.0.1' }, body: sample }, response());
  assert.equal(accepted.body.success, true);
  const state = routes.get('get /api/perception/state')({}, response());
  assert.equal(state.body.data.depth_probe.bearing_deg, -45);
});
