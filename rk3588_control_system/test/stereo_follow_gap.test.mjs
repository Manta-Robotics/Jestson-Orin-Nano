import assert from 'node:assert/strict';
import test from 'node:test';
import { StereoFollowGap } from '../backend/stereo_follow_gap.js';

const frame = (captured_at_ms, fields = {}) => ({
  frame_id: `left/${captured_at_ms}`, captured_at_ms, source: 'stereo', target_type: 'vessel', status: 'detected',
  sensor_id: 'front', stream_epoch: 'boot', model_id: 'vessel', task_generation: 3,
  position: { frame: 'body_frd', valid: true, forward_m: 1.8, right_m: 0.1, down_m: 0 },
  ...fields
});
const controller = () => {
  const gap = new StereoFollowGap();
  return (now, observation, overrides = {}) => gap.step({
    sessionId: 12, now, observation, interlockReady: true, ...overrides
  });
};

test('missing position at the start cannot establish a grace window', () => {
  const step = controller();
  assert.equal(step(1000, null).state, 'LOST');
});

test('brief loss enters neutral hold and resumes only with two distinct fresh frames', () => {
  const step = controller();
  assert.equal(step(1000, frame(900)).state, 'TRACKING');
  assert.equal(step(1100, null).state, 'COASTING');
  const first = step(1200, frame(1150));
  assert.equal(first.state, 'RECOVERING');
  assert.equal(step(1250, frame(1150)).confirmations, 1);
  assert.equal(step(1300, frame(1260)).state, 'TRACKING');
});

test('a second loss breaks consecutiveness and cannot move the original deadline', () => {
  const step = controller();
  step(1000, frame(950));
  step(1100, null);
  step(1200, frame(1170));
  assert.equal(step(1300, null).state, 'COASTING');
  assert.equal(step(1400, frame(1360)).confirmations, 1);
  assert.equal(step(1500, frame(1450)).state, 'LOST');
});

test('out-of-order, replayed and impossible coordinates never confirm recovery', () => {
  const step = controller();
  step(1000, frame(950));
  step(1100, null);
  assert.equal(step(1200, frame(950)).state, 'COASTING');
  assert.equal(step(1250, frame(1240, { position: { ...frame(0).position, right_m: 2.2 } })).state, 'COASTING');
  assert.equal(step(1300, frame(1230, { stream_epoch: 'other' })).state, 'COASTING');
  assert.equal(step(1350, frame(1340)).state, 'RECOVERING');
  assert.equal(step(1400, frame(1330)).state, 'COASTING');
});

test('an unsafe interlock, a new follow session or a lost control loop cancels grace', () => {
  for (const [now, overrides] of [[1100, { interlockReady: false }], [1100, { sessionId: 13 }], [1500, {}]]) {
    const step = controller();
    step(1000, frame(950));
    assert.equal(step(now, null, overrides).state, 'LOST');
  }
});

test('a fresh observation with invalid depth or position time is not a confirmation', () => {
  const step = controller();
  step(1000, frame(950));
  step(1100, null);
  assert.equal(step(1150, frame(1140, { position: null })).state, 'COASTING');
  assert.equal(step(1200, frame(1201)).state, 'COASTING');
  assert.equal(step(1250, frame(750)).state, 'COASTING');
});

test('another vessel cannot take over a locked track during continuous detection or recovery', () => {
  const step = controller();
  step(1000, frame(950, {track_id:'45'}));
  assert.equal(step(1050, frame(1020, {track_id:'59'})).state, 'LOST');
  const gap = controller();
  gap(1000, frame(950, {track_id:'45'}));
  gap(1100, null);
  assert.equal(gap(1150, frame(1120, {track_id:'59'})).state, 'COASTING');
  assert.equal(gap(1200, frame(1160)).state, 'COASTING');
  assert.equal(gap(1250, frame(1220, {track_id:'45'})).state, 'RECOVERING');
  assert.equal(gap(1300, frame(1260, {track_id:'45'})).state, 'TRACKING');
});
