import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { createHash } from 'node:crypto';
import { resolveVisualModel } from '../backend/visual_model_registry.js';
import { validateEngineSpec, downloadEngine } from '../scripts/install_visual_engine.mjs';

test('installed verified engine is selected without loading a model and absent vessel remains explicit', t => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'manta-model-registry-'));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  fs.mkdirSync(path.join(root, 'config')); fs.mkdirSync(path.join(root, 'models/installed'), { recursive: true });
  const config = { models: { swim_cap: { model_id: 'pink_cap_v1', class_names: ['pink_cap'], input_size: [416, 768], fallback_path: 'cap.pt' },
    vessel: { model_id: 'vessel', class_names: ['vessel'], input_size: [640, 640], fallback_path: null } } };
  fs.writeFileSync(path.join(root, 'config/visual-models.json'), JSON.stringify(config));
  fs.writeFileSync(path.join(root, 'cap.pt'), 'checkpoint');
  assert.equal(resolveVisualModel('swim_cap', { projectRoot: root }).format, 'pt');
  assert.equal(resolveVisualModel('vessel', { projectRoot: root }).available, false);
  fs.writeFileSync(path.join(root, 'models/installed/cap.engine'), 'engine');
  const entry = { ...config.models.swim_cap, path: 'models/installed/cap.engine', verified: true,
    bytes: 6, sha256: createHash('sha256').update('engine').digest('hex') };
  fs.writeFileSync(path.join(root, 'models/installed/registry.json'), JSON.stringify({ models: { swim_cap: entry } }));
  assert.equal(resolveVisualModel('swim_cap', { projectRoot: root }).format, 'engine');
  fs.writeFileSync(path.join(root, 'models/installed/cap.engine'), 'broken');
  assert.equal(resolveVisualModel('swim_cap', { projectRoot: root }).format, 'pt');
  fs.writeFileSync(path.join(root, 'models/installed/cap.engine'), 'engine');
  entry.input_size = [640, 640];
  fs.writeFileSync(path.join(root, 'models/installed/registry.json'), JSON.stringify({ models: { swim_cap: entry } }));
  assert.equal(resolveVisualModel('swim_cap', { projectRoot: root }).format, 'pt');
  entry.input_size = [416, 768]; entry.path = '../outside.engine';
  fs.writeFileSync(path.join(root, 'models/installed/registry.json'), JSON.stringify({ models: { swim_cap: entry } }));
  assert.equal(resolveVisualModel('swim_cap', { projectRoot: root }).format, 'pt');
});

test('engine download verifies content and never activates corrupt or incomplete artifacts', async t => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'manta-engine-download-'));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const bytes = Buffer.from('verified-engine-content');
  const spec = { target_type: 'vessel', model_id: 'vessel', url: 'https://example.invalid/vessel.engine', bytes: bytes.length,
    sha256: createHash('sha256').update(bytes).digest('hex'), input_size: [640, 640], class_names: ['vessel'],
    runtime: { architecture: 'aarch64', tensorrt: 'test-version', cuda: 'test-cuda', compute_capability: [8, 7] } };
  const destination = path.join(root, 'test.engine');
  await downloadEngine(spec, destination, async () => new Response(bytes));
  assert.deepEqual(fs.readFileSync(destination), bytes);
  fs.rmSync(destination);
  await assert.rejects(downloadEngine(spec, destination, async () => new Response(Buffer.from('wrong'))), /SHA-256|size/);
  assert.equal(fs.existsSync(destination), false);
  await assert.rejects(downloadEngine(spec, destination, async () => new Response(Buffer.alloc(100))), /exceeds/);
  assert.equal(fs.existsSync(destination), false);
  assert.throws(() => validateEngineSpec({ ...spec, url: 'http://example.invalid/vessel.engine' }), /HTTPS/);
  assert.throws(() => validateEngineSpec({ ...spec, sha256: null }), /SHA-256/);
});
