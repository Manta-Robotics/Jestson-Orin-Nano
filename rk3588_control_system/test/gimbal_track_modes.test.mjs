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
  const models = { resolveModel: mode => ({ available: mode !== 'vessel', modelId: mode }) };
  assert.equal(normalizeGimbalTrackMode('swim_cap'), 'swim_cap');
  assert.equal(normalizeGimbalTrackMode('swimcap'), 'swim_cap');
  assert.equal(normalizeGimbalTrackMode('boat'), 'vessel');
  assert.equal(normalizeGimbalTrackMode('uwb'), 'beacon');
  assert.deepEqual(gimbalTrackModeCapabilities(models), {
    face: true, swimmer: true, swim_cap: true, vessel: false, beacon: true
  });
  for (const mode of ['face', 'swimmer', 'swim_cap', 'beacon']) assert.equal(gimbalTrackModeAvailability(mode, models).ok, true);
  assert.equal(gimbalTrackModeAvailability('vessel', { resolveModel: () => ({ available: true, modelId: 'vessel-v1' }) }).ok, true);
});

test('unconfigured models and unknown modes fail explicitly without falling back to face', () => {
  for (const mode of ['vessel']) {
    const result = gimbalTrackModeAvailability(mode, { resolveModel: () => ({ available: false, reason: '模型待配置或下载' }) });
    assert.equal(result.ok, false);
    assert.equal(result.statusCode, 409);
    assert.equal(result.code, 'GIMBAL_MODEL_NOT_CONFIGURED');
    assert.equal(result.mode, mode);
    assert.match(result.error, /模型待配置或下载/);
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
  const start = server.slice(startAt, server.indexOf('\n}', startAt) + 2);
  assert.ok(start.indexOf('gimbalTrackModeAvailability(') >= 0);
  assert.ok(start.indexOf('gimbalTrackModeAvailability(') < start.indexOf('cleanupStaleGimbalTrackWorkers('));
  assert.match(route, /FUSION_USES_STEREO/);
});
