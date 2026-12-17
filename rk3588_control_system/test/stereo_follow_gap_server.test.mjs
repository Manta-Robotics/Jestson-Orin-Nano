import assert from 'node:assert/strict';
import fs from 'node:fs';
import test from 'node:test';
import vm from 'node:vm';
import { StereoFollowGap } from '../backend/stereo_follow_gap.js';

const server = fs.readFileSync(new URL('../backend/server.js', import.meta.url), 'utf8');
const start = server.indexOf('function updateUwbFollow() {');
const body = server.slice(start, server.indexOf('\nfunction mergeUwbTelemetry(', start)).trim();

const obs = time => ({
  frame_id: `observation/${time}`, captured_at_ms: time, source: 'stereo', target_type: 'vessel',
  status: 'detected', sensor_id: 'front', stream_epoch: 'boot', model_id: 'vessel', task_generation: 6,
  position: { valid: true, frame: 'body_frd', forward_m: 1.8, right_m: 0.1, down_m: 0 },
});
function setup() {
  let now, observation;
  const effects = [];
  const box = {
    Date: { now: () => now },
    stereoFollowGap: new StereoFollowGap(),
    uwbVisionService: {followSource: 'stereo', visionTarget: 'vessel'},
    uwbFollowState: {active: true, reason: 'tracking', status: 'tracking'},
    uwbFollowMode: 'rear', uwbFollowControlMode: 'relative_manual', uwbTrackingMethod: 'traditional',
    uwbFollowTransitionId: 5, uwbFollowTransitionBusy: false,
    uwbFollowController: { config: {navigationTimeoutMs: 750}, reset() {},
      update: () => ({safe: true, reason: 'tracking', relativeImuControl: true, controlMode: 'relative_manual'}) },
    systemState: {isConnected: true, telemetry: {
      armed: true, flightMode: 'MANUAL', pilotSteering: {ready: true, type: 3}, attitude: {yaw: 0}
    }},
    sharedUwbControlTelemetry: () => ({guidanceSource: observation ? 'stereo' : 'unavailable',
      relativeObservation: observation}),
    attachFollowGuidance: (result, telemetry) => { result.followSource = 'stereo';
      result.guidanceSource = telemetry.guidanceSource; },
    sendUwbFollowStop: reason => effects.push(['neutral', reason]),
    sendUwbRelativeDrive: () => { effects.push(['drive']); return { throttle: 1, steering: 0 }; },
    disarmAndReturnManual: reason => effects.push(['disarm', reason]),
    idleUwbFollowResult: (reason, status) => ({reason, status, throttlePercent: 0, steeringDegrees: 0}),
    publishUwbFollowState: (result, active) => { box.uwbFollowState = {...result, active}; },
    recordUwbTestSample() {}, resetUwbHoldTransition() {}, finishUwbTestLog() {}, addLog() {},
    lastUwbPointApproach: {reset() {}}, intermittentUwbFollow: {reset() {}},
    uwbAutoResume: {ramp: result => result, stopped() {}},
    uwbGpsDriftHold: {track() {}, reset() {}},
    uwbHoldingEnteredAt: 0, uwbResumeStartedAt: 0,
  };
  vm.createContext(box);
  vm.runInContext(body, box);
  return {effects, box, run(time, frame) {
    now = time;
    observation = frame;
    box.systemState.telemetry.attitude.updatedAt = now;
    vm.runInContext('updateUwbFollow()', box);
    return box.uwbFollowState;
  }};
}
test('actual server loop sends neutral during gap, does not reuse one measurement, and resumes with two', () => {
  const {run, effects} = setup();
  run(1000, obs(950));
  assert.equal(run(1100, null).stereoTrackingState, 'COASTING');
  assert.equal(run(1200, obs(1160)).stereoTrackingState, 'RECOVERING');
  assert.equal(run(1250, obs(1160)).stereoConfirmations, 1);
  assert.deepEqual(effects.map(effect => effect[0]), ['drive', 'neutral', 'neutral', 'neutral']);
  assert.equal(run(1300, obs(1260)).stereoTrackingState, 'TRACKING');
  assert.equal(effects.at(-1)[0], 'drive');
});
test('actual server loop sends stop and disarm at the gap deadline', () => {
  const {run, effects} = setup();
  run(1000, obs(950));
  run(1100, null);
  assert.equal(run(1500, obs(1470)).active, false);
  assert.deepEqual(effects.slice(-2).map(effect => effect[0]), ['neutral', 'disarm']);
});
test('actual server loop never waits when the hardware interlock fails', () => {
  const {run, effects, box} = setup();
  run(1000, obs(950));
  box.systemState.telemetry.armed = false;
  assert.equal(run(1100, null).active, false);
  assert.deepEqual(effects.slice(-2).map(effect => effect[0]), ['neutral', 'disarm']);
});

