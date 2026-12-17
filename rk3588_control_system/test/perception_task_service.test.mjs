import assert from 'node:assert/strict';
import test from 'node:test';
import { PerceptionService } from '../backend/perception_service.js';
import { PerceptionTaskService, installPerceptionTaskApi } from '../backend/perception_task_service.js';
import { installUwbVisionApi } from '../backend/uwb_vision_service.js';

function fixture() {
  let now = 1800000000000, tasks;
  const perception = new PerceptionService({ taskGuard: packet => tasks.guardObservation(packet) });
  tasks = new PerceptionTaskService({ perception, clock: () => now, resolveModel: () => ({ modelId: 'selected-model' }) });
  const ack = (state, fields = {}) => tasks.ack({ ...tasks.getTask(), state, sensor_id: 'stereo-front',
    stream_epoch: 'worker-1', model_id: 'selected-model', ...fields }, now);
  const packet = (fields = {}) => ({ schema_version: 1, source: 'stereo', sensor_id: 'stereo-front',
    target_type: tasks.target, model_id: 'selected-model', stream_epoch: 'worker-1', sequence: 1,
    task_request_id: tasks.requestId, task_generation: tasks.generation, captured_at_ms: now,
    frame_id: 'stream/f1', status: 'detected', model_confidence: 0.9,
    image: { width: 640, height: 480, bbox_xyxy_px: [300, 200, 340, 240] },
    position: { valid: true, frame: 'body_frd', forward_m: 5, right_m: 0.2, down_m: 0, calibration_id: 'measured' }, ...fields });
  return { tasks, perception, ack, packet, now: () => now, advance: amount => { now += amount; } };
}

test('selection, acknowledged model and fresh observation are separate readiness stages for all stereo targets', () => {
  for (const target of ['swimmer', 'swim_cap', 'vessel', 'face']) {
    const f = fixture();
    f.tasks.setDemand('follow', target);
    assert.equal(f.tasks.state().state, 'requested');
    assert.equal(f.tasks.state().loaded_target, null);
    assert.equal(f.ack('ready').code, 'PERCEPTION_TASK_LOADING_REQUIRED');
    assert.equal(f.ack('loading').ok, true);
    assert.equal(f.perception.ingest(f.packet(), f.now()).code, 'PERCEPTION_TASK_NOT_LOADED');
    assert.equal(f.ack('ready').ok, true);
    assert.equal(f.tasks.state().state, 'awaiting_data');
    assert.equal(f.tasks.state().ready, false);
    assert.equal(f.perception.ingest(f.packet(), f.now()).ok, true);
    assert.equal(f.tasks.state().ready, true);
    assert.equal(f.tasks.state().position_ready, true);
    f.advance(501);
    assert.equal(f.tasks.state().ready, false);
    assert.equal(f.tasks.state().loaded_target, target);
  }
});

test('switches invalidate old packets and acknowledgements immediately, including a later switch back', () => {
  const f = fixture(); f.tasks.setDemand('cinema', 'swimmer'); f.ack('loading'); f.ack('ready');
  const old = f.packet(), oldTask = f.tasks.getTask(); f.perception.ingest(old, f.now());
  f.advance(1); f.tasks.setDemand('cinema', 'swim_cap');
  assert.equal(f.perception.latest('stereo', 'swimmer', f.now()), null);
  assert.equal(f.perception.ingest({ ...old, sequence: 2, captured_at_ms: f.now() }, f.now()).code, 'PERCEPTION_TASK_STALE');
  assert.equal(f.ack('ready', oldTask).code, 'PERCEPTION_TASK_STALE');
  f.tasks.setDemand('cinema', 'swimmer'); f.ack('loading'); f.ack('ready');
  assert.equal(f.perception.ingest(old, f.now()).code, 'PERCEPTION_TASK_STALE');
  assert.equal(f.perception.ingest(f.packet({ captured_at_ms: f.now() - 1 }), f.now()).code, 'PERCEPTION_TASK_OLD_FRAME');
});

test('one shared target is idempotent and a conflicting owner cannot mutate the current request', () => {
  const f = fixture(); f.tasks.setDemand('follow', 'swim_cap'); const task = f.tasks.getTask();
  f.tasks.setDemand('follow', 'swim_cap');
  f.tasks.setDemand('cinema', 'swim_cap');
  assert.equal(f.tasks.generation, task.generation);
  assert.throws(() => f.tasks.setDemand('cinema', 'vessel'), { code: 'PERCEPTION_TASK_CONFLICT' });
  assert.equal(f.tasks.requestId, task.request_id); assert.equal(f.tasks.target, 'swim_cap');
  f.tasks.release('cinema'); assert.equal(f.tasks.target, 'swim_cap');
  f.tasks.release('follow'); assert.equal(f.tasks.target, null);
  assert.ok(f.tasks.generation > task.generation);
});

test('worker epoch/model mismatches and a retired worker cannot restore readiness', () => {
  const f = fixture(); f.tasks.setDemand('cinema', 'vessel'); f.ack('loading'); f.ack('ready');
  assert.equal(f.tasks.getTask().model_id, 'selected-model');
  assert.equal(f.ack('ready', { model_id: 'wrong-model' }).code, 'PERCEPTION_TASK_MODEL');
  assert.equal(f.perception.ingest(f.packet({ model_id: 'wrong' }), f.now()).code, 'PERCEPTION_TASK_PRODUCER');
  assert.equal(f.perception.ingest(f.packet({ stream_epoch: 'old' }), f.now()).code, 'PERCEPTION_TASK_PRODUCER');
  f.perception.ingest(f.packet(), f.now());
  assert.equal(f.ack('loading', { stream_epoch: 'worker-2' }).ok, true);
  assert.equal(f.tasks.state().ready, false);
  assert.equal(f.ack('ready').code, 'PERCEPTION_TASK_WORKER_RETIRED');
  assert.equal(f.ack('loading').code, 'PERCEPTION_TASK_WORKER_RETIRED');
});

test('no_target proves a live loaded worker without making position ready; release rejects further data', () => {
  const f = fixture(); f.tasks.setDemand('cinema', 'vessel'); f.ack('loading'); f.ack('ready');
  f.perception.ingest(f.packet({ status: 'no_target', model_confidence: null, position: null,
    image: { width: 640, height: 480, bbox_xyxy_px: null } }), f.now());
  assert.equal(f.tasks.state().ready, true); assert.equal(f.tasks.state().position_ready, false);
  const packet = f.packet(); f.tasks.release('cinema');
  assert.equal(f.perception.ingest(packet, f.now()).code, 'PERCEPTION_TASK_STALE');
});

test('task polling and acknowledgement routes are loopback-only without forwarded-header trust', () => {
  const f = fixture(), routes = new Map();
  installPerceptionTaskApi({ get: (p, fn) => routes.set('GET ' + p, fn), post: (p, fn) => routes.set('POST ' + p, fn) }, f.tasks);
  const res = () => ({ code: 200, status(code) { this.code = code; return this; }, json(body) { this.body = body; return this; } });
  for (const method of ['GET /api/perception/task', 'POST /api/perception/task/ack']) {
    const denied = res(); routes.get(method)({ socket: { remoteAddress: '192.0.2.2' }, headers: { 'x-forwarded-for': '127.0.0.1' } }, denied);
    assert.equal(denied.code, 403);
  }
  const allowed = res(); routes.get('GET /api/perception/task')({ socket: { remoteAddress: '::1' } }, allowed);
  assert.equal(allowed.body.data.target_type, null);
});

test('follow UI separates a selected vessel task from actual model readiness and explicit errors', () => {
  const f = fixture(), routes = new Map();
  const app = { get: (p, fn) => routes.set('GET ' + p, fn), post: (p, fn) => routes.set('POST ' + p, fn) };
  const service = installUwbVisionApi(app, { filename: new URL('./absent-stereo-task-config.json', import.meta.url),
    getInputs: () => ({}), clock: f.now, getStereo: (target, now) => f.perception.latest('stereo', target, now),
    getTaskState: () => f.tasks.state(),
    getTargetCapabilities: () => ({ vessel: { available: true, configured: null } }),
    onFollowSourceChange: (source, target) => f.tasks.setDemand('follow', source === 'uwb' ? null : target) });
  const res = { status(code) { this.code = code; return this; }, json(body) { this.body = body; return this; } };
  routes.get('POST /api/uwb-vision/follow-source')({ body: { source: 'stereo', vision_target: 'vessel' } }, res);
  assert.equal(res.body.success, true);
  assert.equal(res.body.perception_task.desired_target, 'vessel');
  assert.equal(res.body.perception_task.ready, false);
  assert.equal(res.body.can_start, false);
  assert.equal(res.body.start_blocker, '等待双目模型加载');
  f.ack('loading'); f.ack('ready');
  assert.equal(service.read().start_blocker, '等待首帧双目观测');
  const empty = { status: 'no_target', image: { width: 640, height: 480, bbox_xyxy_px: null },
    position: null, model_confidence: null };
  for (const [index, [fields, blocker]] of [
    [empty, '未检测到目标'], [{ ...empty, selection_reason: 'ambiguous' }, '检测到多个候选，等待单一目标'],
    [{ position: null }, '已识别目标，等待有效深度'], [{}, null],
  ].entries()) {
    f.advance(1);
    assert.equal(f.perception.ingest(f.packet({ ...fields, sequence: index + 1 }), f.now()).ok, true);
    assert.equal(service.read().can_start, blocker === null);
    assert.equal(service.read().start_blocker, blocker);
  }
  assert.equal(service.read().state.vision.confidence, 0.9);
  f.advance(501);
  assert.equal(service.read().can_start, false);
  assert.equal(service.read().start_blocker, '双目观测已过期');
  f.ack('loading', { model_id: null }); f.ack('error', { model_id: null, reason: 'model_not_configured' });
  assert.equal(service.read().can_start, false);
  assert.equal(service.read().start_blocker, 'model_not_configured');
});
