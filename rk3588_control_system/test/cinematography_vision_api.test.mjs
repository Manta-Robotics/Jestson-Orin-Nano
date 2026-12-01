import assert from 'node:assert/strict';
import test from 'node:test';
import { installCinematographyApi } from '../backend/cinematography_api.js';

function response() {
  return { statusCode: 200, body: null,
    status(code) { this.statusCode = code; return this; },
    json(body) { this.body = body; return this; } };
}

test('vision API records all desired classes while provider owns readiness and safe transitions', async () => {
  const routes = new Map();
  const app = { get(path, handler) { routes.set('GET ' + path, handler); },
    post(path, handler) { routes.set('POST ' + path, handler); } };
  const calls = [];
  const provider = {
    state: () => ({ available: true, state: 'running', can_set_p: true, p_enabled: true,
      vision_target: 'swimmer', vision_targets: {
        swimmer: { available: true, reason: null },
        swim_cap: { available: false, reason: '泳帽跟踪模型待接入' }
      } }),
    setVision: async (...args) => calls.push(args)
  };
  installCinematographyApi(app, provider);
  const handler = routes.get('POST /api/cinematography/vision');
  const blocked = response();
  await handler({ body: { p_enabled: true, vision_target: 'swim_cap' } }, blocked);
  assert.equal(blocked.statusCode, 200);
  assert.deepEqual(calls, [[true, 'swim_cap']]);
  const disabledSelection = response();
  await handler({ body: { p_enabled: false, vision_target: 'swim_cap' } }, disabledSelection);
  assert.equal(disabledSelection.statusCode, 200);
  assert.deepEqual(calls, [[true, 'swim_cap'], [false, 'swim_cap']]);

  const accepted = response();
  await handler({ body: { p_enabled: true, vision_target: 'swimmer' } }, accepted);
  assert.equal(accepted.statusCode, 200);
  assert.deepEqual(calls, [[true, 'swim_cap'], [false, 'swim_cap'], [true, 'swimmer']]);
  const vessel = response();
  await handler({ body: { p_enabled: true, vision_target: 'vessel' } }, vessel);
  assert.equal(vessel.statusCode, 200);
  assert.deepEqual(calls.at(-1), [true, 'vessel']);
});
