import assert from 'node:assert/strict';
import test from 'node:test';
import { buildCinematographyScene } from '../backend/cinematography_scene.js';

const now = 1_700_000_000_000;
const input = {
  now, uwbMaxAgeMs: 1000, headingMaxAgeMs: 500,
  execution: { safe: true, measurementAt: now - 100, actualOffsetNE: { north: -4, east: 2 } },
  telemetry: { attitude: { yaw: 35, updatedAt: now - 100 } },
  gimbalFeedback: { checksumValid: true, attitudeValid: true, yawDeg: 17, pitchDeg: -8, updatedAt: now - 50 }
};

test('board scene uses measured swimmer position in a boat-centred north/east frame', () => {
  const scene = buildCinematographyScene(input);
  assert.equal(scene.status, 'live');
  assert.equal(scene.sample_at_ms, now - 100);
  assert.equal(scene.frame, 'boat_origin_ne');
  assert.deepEqual(scene.boat, { north_m: 0, east_m: 0, heading_deg: 35 });
  assert.deepEqual(scene.swimmer, { north_m: 4, east_m: -2 });
  assert.deepEqual(scene.gimbal, { valid: true, yaw_relative_deg: 17, pitch_deg: -8, sample_at_ms: now - 50 });
});

test('stale UWB cannot supply live coordinates; stale attitude and gimbal feedback cannot imply aim', () => {
  const stale = buildCinematographyScene({ ...input,
    execution: { ...input.execution, measurementAt: now - 1001 } });
  assert.equal(stale.status, 'unavailable');
  assert.equal(stale.swimmer.north_m, null);
  assert.equal(stale.gimbal.yaw_relative_deg, null);

  const partial = buildCinematographyScene({ ...input,
    telemetry: { attitude: { yaw: 35, updatedAt: now - 501 } },
    gimbalFeedback: { ...input.gimbalFeedback, updatedAt: now - 301 } });
  assert.equal(partial.status, 'live');
  assert.equal(partial.boat.heading_deg, null);
  assert.equal(partial.gimbal.valid, false);
  assert.equal(partial.gimbal.yaw_relative_deg, null);
});
