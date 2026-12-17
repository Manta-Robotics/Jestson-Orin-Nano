import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import { UwbFollowController } from '../backend/uwb_follow.js';
import { UwbSideFollowController } from '../backend/uwb_side_follow_jetson.js';
import { holdForMissingUwb } from '../backend/uwb_loss_policy.js';
import { selectRelativeControlTelemetry, uwbRelativeObservation } from '../backend/relative_position_control.js';
import { evaluateUwbStereo } from '../backend/uwb_stereo_fusion.js';
import { installUwbVisionApi } from '../backend/uwb_vision_service.js';

const now = 1800000000000;
const config = { jetson_uwb_only: true, execution_mode: 'relative_imu', uwb_timeout_ms: 450,
  bearing_sign: -1, bearing_scale: 0.8, bearing_offset_deg: 4, safety_distance_m: 0.3,
  following_distance_m: 1, side_receiver_fov_half_deg: 110, side_follow: { distance_m: 2 } };
const frame = (at, extra = {}) => ({
  source: 'stereo', sensor_id: 'front', model_id: 'vessel', target_type: 'vessel',
  captured_at_ms: at, frame_id: 'frame-' + at, status: 'detected', model_confidence: .8,
  position: { valid: true, frame: 'body_frd', forward_m: 4, right_m: .25, down_m: 0, calibration_id: 'front' },
  ...extra
});
const radio = (at, tagId = 42) => ({ online: true, fresh: true, measurementUpdatedAt: at,
  measurementStatus: 'trusted', distanceM: 4, azimuthDeg: 5, streamId: 'a',
  sensors: [{ receiverId: 1, tagId, valid: true }] });
const missing = { online: false, fresh: false, measurementStatus: 'rejected', streamId: 'lost',
  sensors: [{ valid: false, rawDistanceM: 0.1, rawDistanceUpdatedAt: now - 1000 }] };
const mode = 'uwb+vision';
const evaluate = (stereo, uwb = null) => evaluateUwbStereo({
  enabled: true, target: 'vessel', now, maxAgeMs: 450, uwb, stereo });

test('only timely, unambiguous stereo for the selected target can replace UWB', () => {
  const valid = frame(now - 450, { model_confidence: .35 });
  const live = evaluate(valid);
  assert.equal(live.status, 'stereo_only');
  assert.equal(live.observation, valid);
  assert.equal(live.result.measurementUpdatedAt, now - 450);
  for (const invalid of [null, frame(now - 451), frame(now + 1), frame(now, { model_confidence: .349 }),
    frame(now, { status: 'no_target' }), frame(now, { selection_reason: 'ambiguous' }),
    frame(now, { position: null }), frame(now, { source: 'mono' }), frame(now, { target_type: 'swimmer' }),
    frame(now, { position: { ...valid.position, forward_m: NaN } })]) {
    const state = evaluate(invalid);
    assert.equal(state.status, 'waiting'); assert.equal(state.result, null); assert.equal(state.observation, null);
  }
  const u = uwbRelativeObservation(radio(now - 300), { now, target: 'vessel' });
  assert.equal(evaluate(frame(now - 451), u).result.source, 'uwb');
  assert.equal(evaluate(frame(now), { ...u, captured_at_ms: now - 451 }).result.source, 'stereo');
  assert.equal(evaluateUwbStereo({ now, stereo: valid }).status, 'disabled');
});

const server = fs.readFileSync(new URL('../backend/server.js', import.meta.url), 'utf8');
function serverFunction(name) {
  const start = server.indexOf('function ' + name + '(');
  assert.ok(start >= 0);
  return server.slice(start, server.indexOf('\n}', start) + 2);
}

// Exercise the production tick and controllers with in-memory inputs and a
// captured drive sink. No sockets, devices, arming sequence or live API.
function session(side = false) {
  let at = now, stereo, tick;
  const controller = side ? new UwbSideFollowController(config) : new UwbFollowController(config);
  const t = { armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 3 },
    attitude: { yaw: 0, yawRateDegS: 0, updatedAt: at } };
  const routes = new Map();
  const service = installUwbVisionApi({ get() {}, post: (url, fn) => routes.set(url, fn) }, {
    filename: new URL('unused-fusion-test.json', import.meta.url), clock: () => at,
    getInputs: (time, target) => ({ target, maxAgeMs: 450, stereo,
      uwb: uwbRelativeObservation(t.uwb, { now: time, target, calibration: controller.config, maxAgeMs: 450 }) })
  });
  routes.get('/api/uwb-vision/follow-source')({ body: { source: mode, vision_target: 'vessel' } }, { json() {} });
  const drives = [];
  const context = {
    Date: { now: () => at }, JETSON_UWB_ONLY: true, UWB_HOLD_ON_POSITION_LOSS: false,
    uwbVisionService: service, uwbFollowController: controller, uwbFollowControlMode: 'relative_manual',
    uwbFollowTransitionId: 1, uwbFollowTransitionBusy: false, uwbFollowState: { active: true },
    uwbHoldingEnteredAt: 0, uwbResumeStartedAt: 0,
    systemState: { isConnected: true, telemetry: t }, sharedUwbControlTelemetry: () => tick,
    holdForMissingUwb, maintainUwbHoldingMode: () => true, addLog() {}, finishUwbTestLog() {}, recordUwbTestSample() {},
    uwbAutoResume: { ramp: result => result, stopped() {} }, intermittentUwbFollow: { reset() {} },
    lastUwbPointApproach: { reset() {}, update: ({ result }) => result }, uwbGpsDriftHold: { track() {}, reset() {} },
    sendUwbRelativeDrive: r => { const drive = { throttle: r.throttlePercent, steering: r.steeringDegrees };
      drives.push(drive); return drive; },
    sendUwbFollowStop: () => drives.push({ throttle: 0, steering: 0 }), disarmAndReturnManual() {},
    publishUwbFollowState: (result, active) => { context.uwbFollowState = { ...result, active }; }
  };
  vm.createContext(context);
  for (const name of ['attachFollowGuidance', 'updateUwbFollow']) vm.runInContext(serverFunction(name), context);
  return { drives, context, step(hasRadio, hasStereo, tag = 42) {
    at += 100; t.attitude.updatedAt = at;
    t.uwb = hasRadio ? radio(at, tag) : missing;
    stereo = hasStereo ? frame(at) : null;
    const fusion = service.guidance(at);
    tick = selectRelativeControlTelemetry({ telemetry: t, source: service.followSource,
      target: service.visionTarget, now: at, maxAgeMs: 450, fusion });
    assert.equal(service.followSource, mode);
    assert.equal(tick.positionSource, mode);
    assert.equal(service.read().state.status, fusion.status);
    context.updateUwbFollow();
    return context.uwbFollowState;
  } };
}

test('rear follow keeps moving on measured stereo, pauses on dual loss, resumes on either source', () => {
  const { step, drives } = session();
  assert.equal(step(true, true).guidanceSource, mode);
  for (let i = 0; i < 10; ++i) {
    const result = step(false, true);
    assert.equal(result.guidanceSource, 'stereo'); assert.equal(result.active, true);
    assert.equal(result.consumedObservation.source, 'stereo');
    assert.ok(drives.at(-1).throttle > 0);
  }
  for (let i = 0; i < 15; ++i) {
    const waiting = step(false, false);
    assert.equal(waiting.active, true); assert.equal(waiting.pausePropulsion, true);
    assert.equal(waiting.guidanceSource, 'unavailable');
    assert.deepEqual(drives.at(-1), { throttle: 0, steering: 0 });
  }
  assert.equal(step(false, true).guidanceSource, 'stereo'); assert.ok(drives.at(-1).throttle > 0);
  assert.equal(step(true, true).guidanceSource, mode);
  assert.equal(step(false, false).pausePropulsion, true);
  assert.equal(step(true, false).guidanceSource, 'uwb'); assert.ok(drives.at(-1).throttle > 0);
});

for (const side of [false, true]) test((side ? 'side' : 'rear') + ' retains radio tag across takeover and dual loss', () => {
  const { step, drives } = session(side);
  assert.equal(step(true, true).active, true);
  assert.equal(step(false, true).active, true);
  const gap = step(false, false);
  assert.equal(gap.pausePropulsion, true);
  assert.deepEqual(drives.at(-1), { throttle: 0, steering: 0 });
  assert.equal(step(false, true).active, true);
  const changed = step(true, true, 99);
  assert.equal(changed.active, false); assert.equal(changed.reason, 'target_identity_changed');
  assert.deepEqual(drives.at(-1), { throttle: 0, steering: 0 });
});

test('live stereo cannot override loss of the flight controller', () => {
  const { step, context, drives } = session();
  assert.equal(step(false, true).active, true);
  context.systemState.isConnected = false;
  const stopped = step(false, true);
  assert.equal(stopped.active, false); assert.equal(stopped.reason, 'pixhawk_offline');
  assert.deepEqual(drives.at(-1), { throttle: 0, steering: 0 });
});
