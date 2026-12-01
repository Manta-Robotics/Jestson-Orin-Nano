import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { resolveVisualModel } from '../backend/visual_model_registry.js';
import { PerceptionService } from '../backend/perception_service.js';
import { PerceptionTaskService } from '../backend/perception_task_service.js';

const project = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const contract = JSON.parse(fs.readFileSync(path.join(project, 'config/visual-models.json'), 'utf8'));
const modelId = 'yolov8n_head_944_512_30e';

function fixture(t) {
  const testRoot = path.join(project, 'test');
  const root = fs.mkdtempSync(path.join(testRoot, '.swimmer-engine-'));
  t.after(() => {
    assert.ok(path.resolve(root).startsWith(testRoot + path.sep));
    fs.rmSync(root, { recursive: true, force: true });
  });
  for (const name of ['config', 'scripts', 'models/swimmer_head_v2', 'models/installed'])
    fs.mkdirSync(path.join(root, name), { recursive: true });
  fs.writeFileSync(path.join(root, 'config/visual-models.json'), JSON.stringify(contract));
  fs.writeFileSync(path.join(root, 'scripts/best.pt'), 'legacy weight fixture');
  fs.writeFileSync(path.join(root, 'models/swimmer_head_v2/source.pt'), 'build-only weight fixture');
  return root;
}

test('the new swimmer contract distinguishes two detector classes from the single selected target type', () => {
  const model = contract.models.swimmer;
  assert.equal(model.model_id, modelId);
  assert.deepEqual(model.class_names, ['swimmer', 'head']);
  assert.deepEqual(model.input_size, [512, 512]);
  assert.equal(model.engine_required, true);
  assert.equal(model.engine_precision, 'fp32');
  assert.equal(model.preprocessing, 'fixed_letterbox');
  assert.equal(model.fallback_path, null);
  assert.equal(model.source_sha256, '434dfb69cc059307ece4efde2093ea0b8000f4378d3184f976aafbea0ca8340c');
});

test('present legacy and build-only PT files cannot make a missing swimmer engine available', t => {
  const root = fixture(t);
  const model = resolveVisualModel('swimmer', { projectRoot: root, swimmerFallback: 'scripts/best.pt' });
  assert.equal(model.available, false);
  assert.equal(model.modelId, modelId);
  assert.equal(model.path, null);
});

test('stereo task requests the new swimmer version even before installation and rejects the old model acknowledgement', t => {
  const root = fixture(t);
  const tasks = new PerceptionTaskService({ perception: new PerceptionService(),
    resolveModel: target => resolveVisualModel(target, { projectRoot: root }) });
  tasks.request('cinema', 'swimmer');
  const task = tasks.getTask();
  assert.equal(task.target_type, 'swimmer');
  assert.equal(task.model_id, modelId);
  const ack = { request_id: task.request_id, generation: task.generation, target_type: task.target_type,
    sensor_id: 'stereo', stream_epoch: 'fixture-boot', state: 'loading' };
  assert.equal(tasks.ack({ ...ack, model_id: 'swimmer' }).code, 'PERCEPTION_TASK_MODEL');
  assert.equal(tasks.ack({ ...ack, model_id: modelId }).ok, true);
  assert.equal(tasks.state().ready, false);
  assert.equal(tasks.state().position_ready, false);
});
