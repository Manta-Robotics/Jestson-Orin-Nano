import assert from 'node:assert/strict';
import test from 'node:test';
import { canRequestCinematography, cinemaScenePlot, normalizeCinemaScene, normalizeCinematography } from '../frontend/js/cinematography-panel.js';

const now = 1_700_000_000_000;
const wireScene = {
  status: 'live', source: 'uwb_relative', frame: 'boat_origin_ne', sample_at_ms: now - 100, age_ms: 100,
  boat: { north_m: 0, east_m: 0, heading_deg: 30 }, swimmer: { north_m: 4, east_m: 2 },
  trail: [{ at_ms: now - 200, north_m: 3, east_m: 1 }, { at_ms: now - 100, north_m: 4, east_m: 2 }],
  gimbal: { valid: true, yaw_relative_deg: 15, pitch_deg: -8, sample_at_ms: now - 50, age_ms: 50 }
};

test('relative plot puts north above and east right of the boat, with gimbal bearing from hull heading', () => {
  const scene = normalizeCinemaScene(wireScene);
  const plot = cinemaScenePlot(scene, now);
  assert.ok(plot.swimmer.x > 180);
  assert.ok(plot.swimmer.y < 132);
  assert.equal(plot.trail.length, 2);
  assert.ok(plot.aim.x > 180 && plot.aim.y < 132);
  assert.ok(Math.abs(plot.distance_m - Math.hypot(4, 2)) < 1e-9);
});

test('stale or untrusted position and gimbal feedback never appear as a live aim', () => {
  assert.equal(cinemaScenePlot(normalizeCinemaScene({ ...wireScene, age_ms: 3000 }), now), null);
  assert.equal(cinemaScenePlot(normalizeCinemaScene(wireScene, now), now + 2600), null);
  assert.equal(cinemaScenePlot(normalizeCinemaScene({ ...wireScene, swimmer: { north_m: null, east_m: 2 } }), now), null);
  const plot = cinemaScenePlot(normalizeCinemaScene({ ...wireScene,
    gimbal: { ...wireScene.gimbal, valid: false } }), now);
  assert.equal(plot.aim, null);
});

test('vision capability keeps swim cap pending on old boards while simulation can select it', () => {
  const data = normalizeCinematography({ schema_version: 1, available: true, state: 'idle', modes: ['ppo'],
    can_set_p: true, can_start: true, p_enabled: false, vision_target: 'swimmer' });
  assert.equal(data.vision_targets.swimmer.available, true);
  assert.equal(data.vision_targets.swim_cap.available, false);
  assert.equal(canRequestCinematography(data, { mode: 'live', connected: true, canControl: false }, 'vision'), false);
  assert.equal(canRequestCinematography(data, { mode: 'mock', connected: true }, 'vision'), true);
});

test('boat position and independent gimbal tracking sources are server-owned', () => {
  const base = { schema_version: 1, available: true, p_enabled: true };
  const on = normalizeCinematography({ ...base, position_source: 'stereo', gimbal_tracking_source: 'mono', vision_target: 'swim_cap' });
  assert.equal(on.position_source, 'stereo');
  assert.equal(on.gimbal_tracking_source, 'mono');
  assert.equal(on.vision_target, 'swim_cap');
  const off = normalizeCinematography({ ...base, p_enabled: false, position_source: 'uwb', gimbal_tracking_source: 'uwb' });
  assert.equal(off.position_source, 'uwb');
  assert.equal(off.gimbal_tracking_source, 'uwb');
  const unknown = normalizeCinematography(base);
  assert.equal(unknown.position_source, null);
  assert.equal(unknown.gimbal_tracking_source, null);
  const invalid = normalizeCinematography({ ...base, position_source: 'gps', gimbal_tracking_source: 'stereo' });
  assert.equal(invalid.position_source, null);
  assert.equal(invalid.gimbal_tracking_source, null);
});
