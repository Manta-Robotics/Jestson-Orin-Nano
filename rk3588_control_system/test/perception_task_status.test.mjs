import assert from 'node:assert/strict';
import test from 'node:test';
import { stereoTaskStatus, gimbalModelStatus } from '../frontend/js/perception-task-status.js';

test('selection and old loaded model never become ready for the requested category', () => {
  assert.match(stereoTaskStatus(null, 'vessel').text, /已选船体.*等待/);
  const task = { target_type: 'vessel', state: 'loading', ready: false, position_ready: false,
    loaded: { target_type: 'swim_cap', model_id: 'pink_cap_v1', state: 'ready' } };
  assert.equal(stereoTaskStatus(task, 'vessel').phase, 'waiting');
  assert.match(stereoTaskStatus(task, 'vessel').text, /当前加载泳帽/);
  assert.doesNotMatch(stereoTaskStatus(task, 'vessel').text, /已加载船体/);
  assert.equal(stereoTaskStatus({ ...task, target_type: 'swimmer', ready: true, position_ready: true }, 'vessel').phase, 'waiting');
});

test('loaded model still needs matching current task and usable position', () => {
  const task = { target_type: 'swimmer', state: 'awaiting_data', ready: false, position_ready: false,
    loaded: { target_type: 'swimmer', model_id: 'swimmer_v1', state: 'ready' } };
  assert.deepEqual(stereoTaskStatus(task, 'swimmer'), { phase: 'waiting', text: '双目已加载泳者 · 等待有效位置' });
  assert.equal(stereoTaskStatus({ ...task, state: 'ready', ready: true, position_ready: true }, 'swimmer').phase, 'ready');
  assert.equal(stereoTaskStatus({ ...task, state: 'requested', ready: true, position_ready: true }, 'swimmer').phase, 'waiting');
  assert.equal(stereoTaskStatus({ ...task, state: 'error' }, 'swimmer').phase, 'error');
});

test('configured gimbal model and running model remain distinct from stereo readiness', () => {
  assert.deepEqual(gimbalModelStatus({ target_type: 'vessel', configured: false, state: 'unconfigured' }, 'vessel'), { phase: 'waiting', text: '船体模型待配置' });
  assert.equal(gimbalModelStatus({ target_type: 'swim_cap', configured: true, state: 'idle' }, 'swim_cap').phase, 'waiting');
  assert.equal(gimbalModelStatus({ target_type: 'swim_cap', loaded_target: 'swim_cap', configured: true, state: 'ready' }, 'swim_cap').phase, 'ready');
  assert.equal(gimbalModelStatus({ target_type: 'swim_cap', loaded_target: 'swimmer', configured: true, state: 'ready' }, 'swim_cap').phase, 'waiting');
  assert.equal(gimbalModelStatus({ target_type: 'swim_cap', configured: true, state: 'ready' }, 'swim_cap').phase, 'waiting');
  assert.match(gimbalModelStatus({ target_type: 'vessel' }, 'vessel').text, /等待云台模型状态/);
  assert.equal(gimbalModelStatus({ target_type: 'swim_cap', configured: true, state: 'ready' }, 'vessel').phase, 'waiting');
});
