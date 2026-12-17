import assert from 'node:assert/strict';
import test from 'node:test';
import { stereoVesselStartMode, stereoVesselStartBlocker, stereoTargetStartBlocker } from '../frontend/js/stereo-follow-start.js';

const current = (fields = {}) => ({
  followSource: 'stereo', visionTarget: 'vessel', can_start: true,
  state: { observation: { source: 'stereo', target_type: 'vessel', status: 'detected', age_ms: 285,
    position: { valid: true, frame: 'body_frd', forward_m: 1.27, right_m: -0.10 } } }, ...fields
});

test('all target types reject stale, cross-target and invalid positions', () => {
  for (const visionTarget of ['swimmer','swim_cap','face','vessel']) {
    const state = {observation:{...current().state.observation, target_type: visionTarget}};
    const payload = current({visionTarget, state});
    assert.equal(stereoTargetStartBlocker(payload, 20), null);
    assert.match(stereoTargetStartBlocker(payload, 215), /过期/);
    state.observation.depth_valid = false;
    assert.match(stereoTargetStartBlocker(payload, 20), /有效双目距离/);
    state.observation.target_type = 'another';
    assert.match(stereoTargetStartBlocker(payload, 20), /已变化/);
  }
});

test('the idle button presentation depends on selected mode, independent of position flicker', () => {
  for (const snapshot of [current(), current({ can_start: false }), current({ state: {} })]) {
    assert.equal(stereoVesselStartMode(snapshot), true);
  }
  assert.equal(stereoVesselStartMode(current({ followSource: 'uwb' })), false);
  assert.equal(stereoVesselStartMode(current({ visionTarget: 'swimmer' })), false);
});

test('a fresh two-eye position and the server readiness flag are both required to start', () => {
  assert.equal(stereoVesselStartBlocker(current(), 20), null);
  assert.match(stereoVesselStartBlocker(current({ can_start: false, start_blocker: '等待有效深度' }), 20), /有效深度/);
  assert.match(stereoVesselStartBlocker(current(), 215), /已过期/);
  assert.match(stereoVesselStartBlocker(current({ state: { observation: { ...current().state.observation,
    position: null } } }), 20), /有效双目距离/);
});

test('the fresh check refuses a different source or target and invalid capture ages', () => {
  assert.match(stereoVesselStartBlocker(current({ visionTarget: 'face' }), 20), /已变化/);
  for (const age of [-1, NaN, Infinity]) {
    assert.match(stereoVesselStartBlocker(current({ state: { observation: { ...current().state.observation,
      age_ms: age } } }), 20), /已过期/);
  }
});
