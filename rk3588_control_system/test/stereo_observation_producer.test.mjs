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

function ackFixture(send) {
  let now = 10000;
  const task = { request_id: 'first', generation: 1, target_type: 'swim_cap', model_id: 'pink_cap_v1', requested_at_ms: now };
  const calls = [], writes = [];
  const adapter = new StereoTaskAdapter({ calibration, sensorId: 'stereo-front', clock: () => now,
    writeTask: t => writes.push(t), post: async (path, data) => {
      if (path.endsWith('/ack')) { calls.push(data.state); await send(data); }
    } });
  adapter.acceptTask(task);
  const ack = state => adapter.consume({ ...task, type: 'ack', state });
  const frame = () => adapter.consume({ ...task, ...sample, captured_at_ms: now, type: 'observation' });
  return { adapter, task, ack, frame, calls, writes, advance: ms => { now += ms; } };
}

test('lost loading and ready ACKs recover in order without reloading or forwarding early frames', async () => {
  const failed = new Set();
  const f = ackFixture(({ state }) => {
    if (!failed.has(state)) { failed.add(state); throw new Error('timeout'); }
  });
  assert.equal((await f.ack('ready')).accepted, false);
  await assert.rejects(f.ack('loading'), /timeout/);
  assert.equal((await f.ack('ready')).reason, 'ack_pending');
  assert.equal((await f.frame()).accepted, false);
  f.advance(249);
  await f.adapter.flushAcks();
  assert.deepEqual(f.calls, ['loading']);
  f.advance(1);
  await assert.rejects(f.adapter.flushAcks(), /timeout/);
  assert.equal((await f.frame()).accepted, false);
  f.advance(250);
  await f.adapter.flushAcks();
  assert.equal((await f.frame()).accepted, true);
  assert.equal((await f.ack('loading')).accepted, false);
  assert.equal((await f.ack('ready')).accepted, false);
  assert.equal(f.adapter.loaded.state, 'ready');
  assert.deepEqual(f.calls, ['loading', 'loading', 'ready', 'ready']);
  assert.equal(f.writes.length, 1);
});

test('switching generation retires queued retries and a delayed recovery cannot mark the new model ready', async () => {
  let done;
  const f = ackFixture(() => {
    if (f.calls.length === 1) throw new Error('timeout');
    return new Promise(resolve => { done = resolve; });
  });
  await assert.rejects(f.ack('loading'), /timeout/);
  await f.ack('ready');
  f.advance(250);
  const pending = f.adapter.flushAcks();
  await f.adapter.flushAcks();
  f.adapter.acceptTask({ ...f.task, request_id: 'next', generation: 2, target_type: 'vessel', model_id: 'vessel' });
  done();
  await pending;
  f.advance(5000);
  await f.adapter.flushAcks();
  assert.equal(f.adapter.loaded, null);
  assert.equal((await f.ack('ready')).reason, 'retired_task');
  assert.deepEqual(f.calls, ['loading', 'loading']);
});

test('permanent ACK rejection is not retried, and an error closes the frame gate immediately', async () => {
  const f = ackFixture(({ state }) => {
    if (state === 'error') throw Object.assign(new Error('retired'), { status: 409 });
  });
  await f.ack('loading');
  await f.ack('ready');
  await assert.rejects(f.ack('error'), /retired/);
  f.advance(10000);
  await f.adapter.flushAcks();
  assert.equal((await f.frame()).accepted, false);
  assert.equal((await f.ack('ready')).accepted, false);
  assert.deepEqual(f.calls, ['loading', 'ready', 'error']);
});

test('track IDs survive stereo transport only for current detections', () => {
  const packet = stereoPacket({...sample, track_id:'1.42'}, calibration, producer);
  const service = new PerceptionService();
  assert.equal(service.ingest(packet, 10020).observation.track_id, '1.42');
  assert.equal(new PerceptionService().ingest({...packet, track_id:'bad id'}, 10020).ok, false);
  const miss = stereoPacket({...sample, status:'no_target', track_id:'1.42'}, calibration, producer);
  assert.equal(miss.track_id, undefined);
});
