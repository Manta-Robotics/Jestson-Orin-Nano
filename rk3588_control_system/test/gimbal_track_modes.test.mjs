import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import {
  gimbalTrackLostMessage,
  gimbalTrackModeAvailability,
  gimbalTrackModeCapabilities,
  normalizeGimbalTrackMode
} from '../backend/gimbal_track_modes.js';

test('new visual targets have stable mode IDs and existing modes remain available', () => {
  assert.equal(normalizeGimbalTrackMode('swim_cap'), 'swim_cap');
  assert.equal(normalizeGimbalTrackMode('swimcap'), 'swim_cap');
  assert.equal(normalizeGimbalTrackMode('boat'), 'vessel');
  assert.equal(normalizeGimbalTrackMode('uwb'), 'beacon');
  assert.deepEqual(gimbalTrackModeCapabilities(), {
    face: true, swimmer: true, swim_cap: false, vessel: false, beacon: true
  });
  for (const mode of ['face', 'swimmer', 'beacon']) assert.equal(gimbalTrackModeAvailability(mode).ok, true);
});

test('unconfigured models and unknown modes fail explicitly without falling back to face', () => {
  for (const mode of ['swim_cap', 'vessel']) {
    const result = gimbalTrackModeAvailability(mode);
    assert.equal(result.ok, false);
    assert.equal(result.statusCode, 409);
    assert.equal(result.code, 'GIMBAL_MODEL_NOT_CONFIGURED');
    assert.equal(result.mode, mode);
    assert.match(result.error, /模型待接入/);
    assert.notEqual(gimbalTrackLostMessage(mode), gimbalTrackLostMessage('face'));
  }
  const unknown = gimbalTrackModeAvailability('unexpected');
  assert.equal(unknown.statusCode, 400);
  assert.equal(unknown.code, 'UNSUPPORTED_GIMBAL_TRACK_MODE');
  assert.equal(normalizeGimbalTrackMode('unexpected'), null);
});

test('HTTP start rejects unavailable modes before opening the gimbal port', () => {
  const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
  const server = fs.readFileSync(path.join(root, 'backend', 'server.js'), 'utf8');
  const route = server.slice(server.indexOf("app.post('/api/gimbal/track/start'"), server.indexOf("app.post('/api/gimbal/track/stop'"));
  assert.ok(route.indexOf('gimbalTrackModeAvailability(') >= 0);
  assert.ok(route.indexOf('gimbalTrackModeAvailability(') < route.indexOf("openGimbalPort('web')"));
  const startAt = server.indexOf('function startGimbalTracking(');
  const start = server.slice(startAt, startAt + 2700);
  assert.ok(start.indexOf('gimbalTrackModeAvailability(') >= 0);
  assert.ok(start.indexOf('gimbalTrackModeAvailability(') < start.indexOf('cleanupStaleGimbalTrackWorkers('));
  assert.match(route, /mode !== 'swimmer' \|\| uwbVisionService\.followSource/);
});
