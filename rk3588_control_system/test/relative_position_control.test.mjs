import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { PerceptionService } from '../backend/perception_service.js';
import { PerceptionTaskService } from '../backend/perception_task_service.js';
import { selectRelativeControlTelemetry, uwbRelativeObservation } from '../backend/relative_position_control.js';
import { monoTargetObservation, measuredMonoTargetTime } from '../backend/mono_target_adapter.js';
import { evaluateUwbStereo } from '../backend/uwb_stereo_fusion.js';
import { UwbFollowController } from '../backend/uwb_follow.js';
import { CinematographyExecutor } from '../backend/cinematography_executor.js';
import { CinematographySession } from '../backend/cinematography_session.js';
import { installUwbVisionApi } from '../backend/uwb_vision_service.js';

const now = 1800000000000;
const config = { execution_mode: 'relative_imu', bearing_sign: -1, bearing_scale: 0.7, bearing_offset_deg: 23 };
const packet = (fields = {}) => ({ schema_version: 1, sensor_id: 'stereo', source: 'stereo', target_type: 'swim_cap',
  model_id: 'pink_cap_v1', stream_epoch: 'boot', sequence: 1, captured_at_ms: now, frame_id: 'boot/f1',
  status: 'detected', model_confidence: 0.9, image: { width: 1280, height: 720, bbox_xyxy_px: [300, 200, 340, 240] },
  position: { frame: 'body_frd', valid: true, forward_m: 6, right_m: 1, down_m: 0.2, calibration_id: 'extrinsic-v1' }, ...fields });
const boat = (at = now) => ({ armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
  attitude: { yaw: 0, yawRateDegS: 0, updatedAt: at },
  uwb: { online: false, fresh: false, distanceM: 0.1, rawDistanceM: 0.1, rawDistanceUpdatedAt: at,
    sensors: [{ valid: false, tagId: 99, rawDistanceM: 0.1, rawDistanceUpdatedAt: at }] } });
const selected = (perception, at = now, source = 'stereo') => selectRelativeControlTelemetry({ telemetry: boat(at),
  perception, now: at, source, target: 'swim_cap', calibration: new UwbFollowController(config).config });
const decision = { intentId: 0, event: 'reselect', mode: 'relative_hold', radialMps: 0, tangentialMps: 0, yawDps: 0, pitchDps: 0 };
const server = fs.readFileSync(new URL('../backend/server.js', import.meta.url), 'utf8');
function serverFunction(name, context) {
  const start = server.indexOf(`function ${name}(`);
  const tail = server.slice(start);
  const code = tail.slice(0, tail.indexOf('\n}') + 2);
  return vm.runInNewContext(`(${code.trim()})`, context);
}

test('stereo FRD drives both real controllers with UWB offline and ignores UWB angle calibration', () => {
  const p = new PerceptionService(); assert.equal(p.ingest(packet(), now).ok, true);
  const telemetry = selected(p), follow = new UwbFollowController(config), cinema = new CinematographyExecutor(config);
  assert.equal(telemetry.relativeObservation.source, 'stereo');
  assert.equal(telemetry.uwb.sensors.length, 0);
  const a = follow.update({ now, telemetry, connected: true });
  const b = cinema.step({ now, telemetry, connected: true, decision, decisionAt: now });
  assert.equal(a.safe, true); assert.equal(b.safe, true);
  const expected = Math.atan2(1, 6) * 180 / Math.PI;
  assert.ok(Math.abs(a.bearingDeg - expected) < 1e-9);
  assert.ok(Math.abs(b.bearingDeg - expected) < 1e-9);
  assert.ok(a.throttlePercent > 0);
  assert.ok(Math.abs(b.actualOffsetNE.north + 6) < 1e-9);
});

test('stale, invalid-depth and no-target stereo never substitute a live UWB beacon', () => {
  const p = new PerceptionService(); p.ingest(packet(), now);
  for (const at of [now + 501, now + 1000]) {
    const telemetry = selected(p, at);
    assert.equal(telemetry.guidanceSource, 'unavailable'); assert.equal(telemetry.uwb.distanceM, null);
    const output = new CinematographyExecutor(config).step({ now: at, telemetry, connected: true, decision, decisionAt: at });
    assert.equal(output.reason, 'stereo_unavailable'); assert.equal(output.throttlePercent, 0);
  }
  assert.equal(p.ingest(packet({ sequence: 2, captured_at_ms: now + 1, status: 'no_target',
    image: { width: 1280, height: 720, bbox_xyxy_px: null }, model_confidence: null, position: null }), now + 1).ok, true);
  assert.equal(selected(p, now + 1).guidanceSource, 'unavailable');
  assert.equal(p.ingest(packet({ sequence: 3, captured_at_ms: now + 2,
    position: { ...packet().position, valid: false } }), now + 2).ok, false);
  assert.equal(selected(p, now + 2).guidanceSource, 'unavailable');
});

test('UWB and fused UWB enter the same body-FRD head, preserving measured range and acquisition time', () => {
  const uwb = { online: true, fresh: true, distanceM: 6, azimuthDeg: 20, measurementUpdatedAt: now,
    measurementStatus: 'trusted', coordinateCalibration: { bearingSign: -1, bearingScale: 1, bearingOffsetDeg: 5 } };
  const a = uwbRelativeObservation(uwb, { now });
  assert.equal(a.source, 'uwb'); assert.ok(Math.abs(Math.atan2(a.position.right_m, a.position.forward_m) * 180 / Math.PI + 15) < 1e-9);
  const b = evaluateUwbStereo({ uwb: { ...a, target_type: 'swim_cap' }, stereo: packet({ position: {
    ...packet().position, forward_m: 6 * Math.cos(-15 * Math.PI / 180), right_m: 6 * Math.sin(-15 * Math.PI / 180) } }), enabled: true, now }).observation;
  assert.equal(b.source, 'uwb+vision'); assert.equal(b.captured_at_ms, now);
  assert.ok(Math.abs(Math.hypot(b.position.forward_m, b.position.right_m) - 6) < 1e-9);
});

test('pure UWB preserves its existing missing-signal prediction and raw measurement contract', () => {
  const original = boat();
  original.uwb = { ...original.uwb, online: true, fresh: false, distanceM: 6,
    azimuthDeg: 20, measurementUpdatedAt: now - 1001, measurementStatus: 'trusted' };
  const output = selectRelativeControlTelemetry({ telemetry: original, source: 'uwb', now });
  assert.equal(output.uwb, original.uwb);
  assert.equal(output.guidanceSource, undefined);
  assert.equal(output.relativeObservation.status, 'no_target');
  assert.equal(output.positionSource, 'uwb');
});

test('monocular head accepts only a measured box paired with its matching source frame', () => {
  const target = { frame_w: 1280, frame_h: 720, frame_id: 'mono/f4', obs_ns: '1000000000', coasting: false };
  const frame = { detector: 'swim_cap', state: 'detected', frame_id: target.frame_id, obs_ns: target.obs_ns,
    stream_epoch: 'mono', source_sequence: 4, time_kind: 'host_decode', selected_index: 0,
    targets: [{ id: null, x: 0.2, y: 0.3, w: 0.1, h: 0.1, confidence: 0.88 }] };
  const observation = monoTargetObservation(target, frame, { mode: 'swim_cap', now, monotonicMs: 1050 });
  assert.equal(observation.captured_at_ms, now - 50); assert.equal(observation.position, null);
  assert.equal(monoTargetObservation({ ...target, frame_id: 'other/f4' }, frame, { mode: 'swim_cap', now, monotonicMs: 1050 }), null);
  assert.equal(monoTargetObservation({ ...target, coasting: true }, frame, { mode: 'swim_cap', now, monotonicMs: 1050 }), null);
  assert.equal(observation.model_confidence, 0.88);
  assert.equal(measuredMonoTargetTime(target, frame, { now, monotonicMs: 1600, maxAgeMs: 650 }), now - 600);
  assert.equal(measuredMonoTargetTime(target, { ...frame, state: 'predicted' }, { now, monotonicMs: 1050 }), null);
});

test('delayed measured mono targets expire from acquisition time, not receipt time', () => {
  const context = { Date: { now: () => now }, trackerControlPixels: (dx, dy, vx, vy) => ({ dx, dy, vx, vy }),
    normalizeGimbalDelta: (x, y) => ({ x, y }), asFiniteNumber: (v, fallback) => Number.isFinite(Number(v)) ? Number(v) : fallback,
    GIMBAL_CALIB_WIDTH: 1280, GIMBAL_CALIB_HEIGHT: 720, GIMBAL_YAW_SIGN: 1, GIMBAL_PITCH_SIGN: 1,
    GIMBAL_TRACK_VELOCITY_DEADBAND_PX_S: 0, GIMBAL_TRACK_VELOCITY_ALPHA: 1, GIMBAL_TRACK_VELOCITY_DECAY: 1,
    GIMBAL_TRACK_TARGET_TIMEOUT_MS: 650, gimbalTrackFilteredVx: 0, gimbalTrackFilteredVy: 0,
    gimbalTrackTarget: null, gimbalTrackLastTargetAt: 0, gimbalLastRateX: 0, gimbalLastRateY: 0,
    computeGimbalTrackDesiredRate: () => ({ x: 1, y: 0 }), startGimbalLoop() {},
    gimbalState: { trackMode: 'swim_cap' } };
  serverFunction('sendGimbalTrackDelta', context)(20, 0, 0, 0, { captured_at_ms: now - 600 });
  assert.equal(context.gimbalTrackLastTargetAt, now - 600);
  const output = serverFunction('computeGimbalTrackDesiredRate', context)(now + 51);
  assert.equal(output.stale, true); assert.equal(output.x, 0); assert.equal(output.y, 0);
});

test('UWB plus stereo fuses FRD positions, keeps image provenance and never refreshes the older source time', () => {
  const u = { ...packet(), source: 'uwb', sensor_id: 'uwb', image: null, target_type: 'swim_cap',
    frame_id: 'uwb:1', captured_at_ms: now - 10, position: { ...packet().position, forward_m: 5, right_m: 0, down_m: 0 } };
  const s = packet({ captured_at_ms: now - 30, position: { ...packet().position, forward_m: 6, right_m: 0.2 } });
  const state = evaluateUwbStereo({ uwb: u, stereo: s, now, enabled: true, config: { calibrated: false } });
  assert.equal(state.status, 'fused'); assert.equal(state.observation.sensor_id, 'uwb-stereo-fusion');
  assert.equal(state.observation.frame_id, s.frame_id); assert.equal(state.observation.image_captured_at_ms, now - 30);
  assert.equal(state.observation.captured_at_ms, now - 30);
  assert.ok(Math.abs(state.result.xM - (5 + 0.65 * 0.9)) < 1e-9);
  assert.ok(Math.abs(state.result.yM + 0.2 * 0.65 * 0.9) < 1e-9);
  assert.equal(state.observation.safety_range.distance_m, 5);
  const control = selectRelativeControlTelemetry({ telemetry: boat(), source: 'uwb+vision', fusion: state, now });
  assert.equal(control.uwb.measurementUpdatedAt, now - 30);
  assert.equal(control.uwb.distanceM, state.result.distanceM);
  assert.equal(control.uwb.fusedSafetyDistanceM, 5);
});

test('fusion gates target, confidence, time, bearing and range, then uses live stereo on UWB loss', () => {
  const u = { ...packet(), source: 'uwb', position: { ...packet().position, forward_m: 5, right_m: 0 } };
  const cases = [
    [null, 'stereo_unavailable'],
    [packet({ target_type: 'swimmer' }), 'stereo_unavailable'],
    [packet({ model_confidence: 0.1 }), 'low_confidence'],
    [packet({ captured_at_ms: now - 400 }), 'unsynchronized'],
    [packet({ position: { ...packet().position, forward_m: 0, right_m: 5 } }), 'bearing_conflict'],
    [packet({ position: { ...packet().position, forward_m: 9, right_m: 0 } }), 'distance_conflict']
  ];
  for (const [stereo, reason] of cases) {
    const state = evaluateUwbStereo({ uwb: u, stereo, now, enabled: true });
    assert.equal(state.reason, reason); assert.equal(state.result.source, 'uwb');
    assert.equal(state.observation.safety_range, undefined);
  }
  const missingUwb = evaluateUwbStereo({ uwb: { ...u, status: 'no_target', position: null }, stereo: packet(), now, enabled: true });
  assert.equal(missingUwb.status, 'stereo_only'); assert.equal(missingUwb.result.source, 'stereo');
  assert.equal(missingUwb.visionContribution, 1);
  const control = selectRelativeControlTelemetry({ telemetry: boat(), source: 'uwb+vision', target: 'swim_cap', fusion: missingUwb, now });
  assert.equal(control.positionSource, 'uwb+vision'); assert.equal(control.guidanceSource, 'stereo');
  assert.equal(control.uwb.distanceM, Math.hypot(6, 1));
  assert.equal(control.uwb.followBearingDeg, Math.atan2(1, 6) * 180 / Math.PI);
  assert.equal(control.uwb.sensors.length, 0);
  assert.equal(control.uwb.fusedSafetyDistanceM, 0.1);
  assert.equal(new UwbFollowController(config).preflight({ now, telemetry: control, connected: true }).reason, 'holding_distance');
});

test('source HTTP transaction leaves independent gimbal workers untouched, neutralizes switches and rejects active owners', () => {
  const effects = [], state = { trackingActive: false, connected: true };
  const context = { cinema: { active: false }, gimbalState: state, followFusionOwnsTracker: false,
    coordinateStereoDemand() {},
    isBeaconCalibrationActive: () => false, forceNeutralRoverControl: () => effects.push('neutral'),
    startGimbalTracking: ({ mode }) => { effects.push('start:' + mode); context.followFusionOwnsTracker = true; state.trackingActive = true; return { ok: true }; },
    stopGimbalTracking: () => { effects.push('stop'); state.trackingActive = false; context.followFusionOwnsTracker = false; },
    uwbAutoResume: { cancel() {} }, experimentLive: { modes() {} }, uwbFollowController: { reset() {} },
    intermittentUwbFollow: { reset() {} }, lastUwbPointApproach: { reset() {} },
    uwbPathPlanner: { planner: { reset() {} } }, systemState: { telemetry: {} } };
  const start = server.indexOf('onFollowSourceChange: (source, target) => {') + 'onFollowSourceChange: '.length;
  const callback = vm.runInNewContext('(' + server.slice(start, server.indexOf(',\n  getInputs:', start)) + ')', context);
  const routes = new Map(), app = { post: (name, handler) => routes.set(name, handler), get() {} };
  let running = false;
  const service = installUwbVisionApi(app, { filename: new URL('./nonexistent-source-test.json', import.meta.url),
    getInputs: () => ({}), followInProgress: () => running, onFollowSourceChange: callback });
  const request = body => { const result = { statusCode: 200, status(code) { this.statusCode = code; return this; }, json(value) { this.body = value; return this; } };
    routes.get('/api/uwb-vision/follow-source')({ body }, result); return result; };
  state.trackingActive = true;
  assert.equal(request({ source: 'uwb+vision', vision_target: 'swim_cap' }).statusCode, 200);
  request({ source: 'uwb+vision', vision_target: 'swim_cap' });
  assert.deepEqual(effects, ['neutral']); assert.equal(state.trackingActive, true);
  running = true;
  assert.equal(request({ source: 'stereo' }).statusCode, 409);
  assert.equal(service.followSource, 'uwb+vision');
  running = false; request({ source: 'stereo' });
  assert.deepEqual(effects, ['neutral', 'neutral']); assert.equal(state.trackingActive, true);
  context.cinema.active = true;
  assert.equal(request({ source: 'uwb' }).statusCode, 409); assert.equal(service.followSource, 'stereo');
});

test('stereo follow reaches the existing manual motor output through server propulsion guards', () => {
  const p = new PerceptionService(); p.ingest(packet(), now);
  const controller = new UwbFollowController(config);
  const result = controller.update({ now, telemetry: selected(p), connected: true });
  const writes = [];
  const drive = serverFunction('sendUwbRelativeDrive', {
    intermittentUwbFollow: { governDrive: output => output }, normalizeRoverControl: v => ({ ...v, leftPwm: 1500 + v.throttle, rightPwm: 1500 + v.throttle }),
    ROVER_THROTTLE_MIN: -100, ROVER_THROTTLE_MAX: 100, ROVER_STEERING_MIN: -45, ROVER_STEERING_MAX: 45,
    traditionalManualPropulsion: { limiter: { config: { steeringShare: 0.5 } }, update: ({ result }) => ({ throttle: result.throttlePercent, steering: result.steeringDegrees, safe: true }) },
    systemState: { telemetry: boat(), isConnected: true }, clamp: (v, a, b) => Math.max(a, Math.min(b, v)),
    sendManualRoverOutput: (output, owner) => { writes.push({ ...output, owner }); return output; },
    uwbFollowController: controller, lastRoverCommandAt: 0 });
  const output = drive(result);
  assert.equal(output.safe, true); assert.equal(writes.length, 1);
  assert.equal(writes[0].owner, 'UWB_IMU_RELATIVE'); assert.ok(writes[0].throttle > 0);
});

test('actual follow tick stops stale stereo without invoking UWB prediction or automatic resume', () => {
  const effects = [], state = { active: true, reason: 'tracking', status: 'tracking' };
  const context = { uwbFollowState: state, uwbVisionService: { followSource: 'stereo' },
    sharedUwbControlTelemetry: () => selected(new PerceptionService()),
    uwbFollowController: { reset() {}, config: {} }, systemState: { isConnected: true }, uwbFollowControlMode: 'relative_manual',
    uwbFollowTransitionId: 1, uwbFollowTransitionBusy: false,
    intermittentUwbFollow: { reset() {}, update() { throw new Error('UWB prediction used'); } },
    lastUwbPointApproach: { reset() {}, update() { throw new Error('UWB last point used'); } },
    uwbAutoResume: { stopped: reason => effects.push(['resume-stopped', reason]) }, uwbGpsDriftHold: { reset() {} },
    sendUwbFollowStop: reason => effects.push(['neutral', reason]), disarmAndReturnManual: reason => effects.push(['disarm', reason]),
    publishUwbFollowState: (result, active) => Object.assign(state, result, { active }), finishUwbTestLog() {}, addLog() {} };
  context.attachFollowGuidance = serverFunction('attachFollowGuidance', context);
  serverFunction('updateUwbFollow', context)();
  assert.equal(state.active, false); assert.equal(state.reason, 'stereo_unavailable');
  assert.equal(state.consumedObservation, undefined);
  assert.deepEqual(effects, [['neutral', 'stereo_unavailable'], ['disarm', 'stereo_unavailable'], ['resume-stopped', 'stereo_unavailable']]);
});

test('follow status records the measured frame used for this output even if perception advances', () => {
  const p = new PerceptionService();
  p.ingest(packet(), now);
  const controller = new UwbFollowController(config);
  const writes = [];
  let published;
  const context = {
    uwbFollowState: { active: true }, uwbVisionService: { followSource: 'stereo' },
    Date: { now: () => now }, sharedUwbControlTelemetry: () => selected(p),
    uwbFollowController: controller, systemState: { isConnected: true }, uwbFollowControlMode: 'relative_manual',
    uwbAutoResume: { ramp: r => r }, uwbGpsDriftHold: { track() {} },
    uwbHoldingEnteredAt: 0, uwbResumeStartedAt: 0, addLog() {}, recordUwbTestSample() {},
    sendUwbRelativeDrive(r) {
      writes.push(r.consumedObservation.frame_id);
      p.ingest(packet({ sequence: 2, frame_id: 'boot/f2', captured_at_ms: now + 1 }), now + 1);
      return { throttle: 10, steering: 1, leftPwm: 1530, rightPwm: 1520 };
    },
    publishUwbFollowState(r) { published = r; }
  };
  context.attachFollowGuidance = serverFunction('attachFollowGuidance', context);
  serverFunction('updateUwbFollow', context)();
  assert.deepEqual(writes, ['boot/f1']);
  assert.equal(published.consumedObservation.frame_id, 'boot/f1');
  assert.equal(published.consumedObservation.captured_at_ms, now);
  assert.equal(published.consumedObservation.distanceM, Math.hypot(6, 1));
  assert.ok(Math.abs(published.consumedObservation.bearingRightDeg - Math.atan2(1, 6) * 180 / Math.PI) < 1e-9);
  assert.deepEqual([published.leftPwm, published.rightPwm], [1530, 1520]);
});

test('actual cinema output sends the selected stereo command to the same motor writer and faults neutral on loss', () => {
  let at = now;
  const p = new PerceptionService(); p.ingest(packet({ position: { ...packet().position, right_m: 0 } }), now);
  const writes = [], executor = new CinematographyExecutor(config);
  const send = (out, owner) => { writes.push({ ...out, owner }); return out; };
  const sendUwbRelativeDrive = serverFunction('sendUwbRelativeDrive', {
    Date: class extends Date {static now() {return at;}}, normalizeRoverControl: x => x,
    ROVER_THROTTLE_MIN: -100, ROVER_THROTTLE_MAX: 100, ROVER_STEERING_MIN: -45, ROVER_STEERING_MAX: 45,
    systemState: { get telemetry(){return selected(p,at);}, isConnected: true },
    clamp:(x,a,b) => Math.max(a,Math.min(b,x)), sendManualRoverOutput: send, lastRoverCommandAt: 0
  });
  const start = server.indexOf('  execute(decision, ageMs) {');
  const end = server.indexOf('\n  }\n});\nfunction cinemaBlocker', start) + 4;
  const execute = vm.runInNewContext('(' + server.slice(start, end).trim().replace(/^execute/, 'function') + ')', {
    Date: { now: () => at }, cinemaControlTelemetry: () => selected(p, at), cinemaExecutor: executor,
    systemState: { isConnected: true }, gimbalState: { feedback: { yawDeg: 0 } },
    cinemaScene: () => null, sendUwbRelativeDrive, sendManualRoverOutput: send, lastRoverCommandAt: 0 });
  execute(decision, 0);
  at += 100;
  p.ingest(packet({ sequence: 2, captured_at_ms: at, position: { ...packet().position, forward_m: 6.5, right_m: 0 } }), at);
  assert.equal(execute(decision, 0).safe, true);
  assert.ok(writes.at(-1).throttle > 0); assert.equal(writes.at(-1).owner, 'PPO');
  at += 501;
  const session = new CinematographySession({ clock: () => 1000, blocker: () => null, leaseMs: 350, reset() {}, event() {},
    neutral: () => writes.push({ throttle: 0, steering: 0, owner: 'PPO' }), execute });
  session.phase = 'running'; session.decision = decision; session.decisionTime = 1000;
  session.tick();
  assert.equal(session.phase, 'fault'); assert.equal(session.lastReason, 'stereo_unavailable');
  assert.deepEqual(writes.at(-1), { throttle: 0, steering: 0, owner: 'PPO' });
});

test('cinema declares separate boat/camera sources and no-target mono never reports UWB fallback', () => {
  const writes = [], session = new CinematographySession({ blocker: () => null, clock: () => 1000, leaseMs: 350,
    visionTargets: () => ({ swimmer: true, swim_cap: true }), neutral: reason => writes.push(reason),
    camera() {}, releaseCamera() {}, reset() {}, event() {}, openPolicy: () => ({ close() {} }) });
  session.start();
  assert.equal(session.state().position_source, 'stereo'); assert.equal(session.state().gimbal_tracking_source, 'mono');
  session.vision({ detector: 'swimmer', frame_id: 'mono/f1', state: 'no_target' });
  assert.equal(session.latest.state, 'searching');
  assert.equal(session.state().scene.source, 'stereo_relative');
  session.phase = 'running'; session.setVision(false);
  assert.equal(session.state().position_source, 'uwb'); assert.equal(session.state().gimbal_tracking_source, 'uwb');
  assert.ok(writes.includes('cinema_stop')); session.stop();
});

test('inactive requests hand over the stereo target without duplicating a matching load or stealing an active owner', () => {
  const p = new PerceptionService(), tasks = new PerceptionTaskService({ perception: p, clock: () => now });
  const context = { perceptionTasks: tasks, cinema: { active: false },
    uwbFollowState: { active: false }, uwbFollowTransitionBusy: false, uwbAutoResume: { pending: false }, isVisionActive: () => false };
  const request = serverFunction('coordinateStereoDemand', context);
  request('follow', 'swim_cap');
  const generation = tasks.getTask().generation;
  request('cinema', 'swim_cap');
  assert.equal(tasks.getTask().generation, generation);
  assert.deepEqual(tasks.getTask().owners, ['cinema']);
  request('follow', 'vessel');
  assert.equal(tasks.getTask().target_type, 'vessel'); assert.deepEqual(tasks.getTask().owners, ['follow']);
  context.uwbFollowState.active = true;
  const before = tasks.getTask();
  assert.throws(() => request('cinema', 'swimmer'), /停止其他船体跟随/);
  assert.deepEqual(tasks.getTask(), before);
  context.uwbFollowState.active = false; context.cinema.active = true;
  assert.throws(() => request('follow', 'swimmer'), /停止自主运镜/);
  assert.deepEqual(tasks.getTask(), before);
});

test('an existing same-target gimbal worker is reused and cinema cannot commandeer it', () => {
  const start = serverFunction('startGimbalTracking', {
    gimbalTrackModeAvailability: () => ({ ok: true, mode: 'vessel', model: { modelId: 'vessel-v1' } }),
    resolveGimbalVisualModel() {}, VISUAL_TARGETS: ['swimmer', 'swim_cap', 'vessel'], isBeaconCalibrationActive: () => false,
    gimbalState: { trackingActive: true, trackMode: 'vessel', trackRuntime: { model_id: 'vessel-v1' } },
    isGimbalTrackingActive: () => true });
  assert.equal(start({ mode: 'vessel' }).alreadyRunning, true);
  assert.equal(start({ mode: 'vessel', cinema: true }).code, 'GIMBAL_ALREADY_OWNED');
});

test('gimbal headroom alone cannot create a cinema pivot or reverse a motor', () => {
  const p = new PerceptionService(); p.ingest(packet(), now);
  const executor = new CinematographyExecutor(config);
  executor.step({ now, telemetry: selected(p), connected: true, decision, decisionAt: now, gimbalYawDeg: 150 });
  const result = executor.step({ now: now + 100, telemetry: selected(p, now + 100), connected: true,
    decision, decisionAt: now + 100, gimbalYawDeg: 150 });
  assert.equal(result.safe, true); assert.equal(result.throttlePercent, 0); assert.equal(result.steeringDegrees, 0);
  const normalize = serverFunction('normalizeRoverControl', {
    asFiniteNumber: (v, fallback) => Number.isFinite(Number(v)) ? Number(v) : fallback,
    clamp: (v, lo, hi) => Math.max(lo, Math.min(hi, v)), toPwm: v => Math.round(Math.max(1000, Math.min(2000, v))),
    PWM_CENTER: 1500, PWM_MAX: 2000, ROVER_THROTTLE_MIN: -100, ROVER_THROTTLE_MAX: 100,
    ROVER_STEERING_MIN: -45, ROVER_STEERING_MAX: 45, ROVER_MANUAL_THROTTLE_LIMIT: 100, ROVER_MANUAL_STEERING_LIMIT: 45 });
  const mixed = normalize({ throttle: result.throttlePercent, steering: result.steeringDegrees });
  assert.equal(mixed.leftPwm,1500); assert.equal(mixed.rightPwm,1500);
});

test('a signalled old model still blocks the next camera worker until actual exit', () => {
  const context = { gimbalTrackProcess: { exitCode: null, signalCode: null, killed: true },
    gimbalTrackModeAvailability: () => ({ ok: true, mode: 'swim_cap', model: { modelId: 'pink_cap_v1' } }),
    resolveGimbalVisualModel() {}, VISUAL_TARGETS: ['swimmer', 'swim_cap', 'vessel'],
    isBeaconCalibrationActive: () => false, isGimbalTrackingActive: () => false,
    gimbalState: { trackingActive: false } };
  context.gimbalWorkerPendingExit = serverFunction('gimbalWorkerPendingExit', context);
  assert.equal(context.gimbalWorkerPendingExit(), true);
  const start = serverFunction('startGimbalTracking', context);
  assert.equal(start({ mode: 'swim_cap', cinema: true }).code, 'GIMBAL_WORKER_RETIRING');
  context.gimbalTrackProcess.signalCode = 'SIGTERM';
  assert.equal(context.gimbalWorkerPendingExit(), false);
});

test('switching away from a warm face worker retires it without spawning another category', () => {
  const calls = [], context = { gimbalTrackProcess: { exitCode: null, signalCode: null, killed: false },
    gimbalTrackModeAvailability: () => ({ ok: true, mode: 'swim_cap', model: { modelId: 'pink_cap_v1' } }),
    resolveGimbalVisualModel() {}, VISUAL_TARGETS: ['swimmer', 'swim_cap', 'vessel'],
    isBeaconCalibrationActive: () => false, isGimbalTrackingActive: () => true,
    gimbalState: { trackingActive: false, trackMode: 'face' } };
  context.stopGimbalTracking = (reset, options) => { calls.push([reset, options.keepWarm]); context.gimbalTrackProcess.killed = true; };
  context.gimbalWorkerPendingExit = serverFunction('gimbalWorkerPendingExit', context);
  const start = serverFunction('startGimbalTracking', context);
  assert.equal(start({ mode: 'swim_cap', cinema: true }).code, 'GIMBAL_WORKER_RETIRING');
  assert.deepEqual(calls, [[true, false]]);
});

test('server launches one selected registry model with exact shape and an isolated swimmer engine runtime', () => {
  for (const mode of ['swimmer', 'swim_cap', 'vessel']) {
    const writes = [], model = { modelId: mode + '-v1', path: 'fixture/' + mode + '.engine',
      inputSize: mode === 'swimmer' ? [512, 512] : [192, 352],
      classNames: mode === 'swimmer' ? ['swimmer', 'head'] : [mode === 'swim_cap' ? 'pink_cap' : mode] };
    const context = { path, fs: { existsSync: () => true }, PROJECT_ROOT: 'fixture',
      gimbalTrackModeAvailability: () => ({ ok: true, mode, model }),
      resolveGimbalVisualModel() {}, VISUAL_TARGETS: ['swimmer', 'swim_cap', 'vessel'],
      isBeaconCalibrationActive: () => false, isGimbalTrackingActive: () => false,
      gimbalWorkerPendingExit: () => false, gimbalTrackRestartTimer: null,
      gimbalState: { trackingActive: false }, perceptionService: { invalidate() {} }, cleanupStaleGimbalTrackWorkers() {},
      GIMBAL_STREAM_PROXY_PORT: 5001, gimbalConfig: { swimmer: { imgsz: 320,
        source: 'legacy-camera', weights: 'legacy.pt', tracker: 'legacy.yaml' } },
      randomUUID: () => 'fixture-epoch', experimentTrackGeneration: 0, experimentLive: { visionWorker() {} },
      process: { env: { SWIMMER_PYTHON_EXEC: 'swimmer-python', VISUAL_PYTHON_EXEC: 'visual-python',
        SWIMMER_LD_LIBRARY_PATH: 'swimmer-libs', VISUAL_LD_LIBRARY_PATH: 'visual-libs',
        SWIMMER_YOLO_CONFIG_DIR: 'swimmer-settings', VISUAL_YOLO_CONFIG_DIR: 'visual-settings' } },
      PYTHON_EXEC: 'python', resetGimbalTrackMotionState() {}, updateGimbalTrackStatus() {},
      gimbalTrackLostMessage: () => 'searching', addLog() {},
      spawn(command, args, options) { writes.push({ command, args, options }); return { stdout: { on() {} }, stderr: { on() {} }, on() {} }; } };
    const result = serverFunction('startGimbalTracking', context)({ mode });
    assert.equal(result.ok, true); assert.equal(writes.length, 1);
    const args = writes[0].args, value = flag => args[args.indexOf(flag) + 1];
    assert.equal(value('--weights'), model.path); assert.equal(value('--model-id'), model.modelId);
    assert.equal(value('--imgsz-height'), String(model.inputSize[0]));
    assert.equal(value('--imgsz-width'), String(model.inputSize[1]));
    assert.equal(value('--source'), 'http://127.0.0.1:5001/stream.mjpg');
    const prefix = mode === 'swimmer' ? 'swimmer' : 'visual';
    assert.equal(writes[0].command, prefix + '-python');
    assert.equal(writes[0].options.env.LD_LIBRARY_PATH, prefix + '-libs');
    assert.equal(writes[0].options.env.YOLO_CONFIG_DIR, prefix + '-settings');
    if (mode === 'swimmer') {
      assert.equal(args[1], path.join('fixture', 'scripts', 'swimmer_engine_track.py'));
      for (const legacy of ['--tracker', '--expected-class', '--imgsz', '--q', '--r', '--max-coast'])
        assert.equal(args.includes(legacy), false);
    } else {
      assert.equal(value('--target'), mode); assert.equal(value('--class-name'), model.classNames[0]);
    }
    assert.ok(args.includes('--single-target-output'));
    assert.equal(context.gimbalState.trackRuntime.target_type, mode);
    assert.equal(context.gimbalState.trackRuntime.state, 'loading');
  }
});
