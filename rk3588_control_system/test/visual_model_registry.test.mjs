import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { createHash } from 'node:crypto';
import { resolveVisualModel, resolveStereoVisualModel, validVisualClasses } from '../backend/visual_model_registry.js';
import { validateEngineSpec, downloadEngine, verifyEngineFile } from '../scripts/install_visual_engine.mjs';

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
  const mixed = { ...spec, precision: 'fp16', build_precision: 'fp16', input_dtype: 'fp32', output_dtype: 'fp32' };
  assert.equal(validateEngineSpec(mixed).input_dtype, 'fp32');
  for (const changes of [{ precision: 'fp32' }, { output_dtype: undefined }, { input_dtype: 'int8' }])
    assert.throws(() => validateEngineSpec({ ...mixed, ...changes }), /binding types/);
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
  assert.equal(validateEngineSpec({ ...spec, url: null }, { requireUrl: false }).model_id, 'vessel');
  assert.throws(() => validateEngineSpec({ ...spec, url: null }));
  fs.writeFileSync(destination, bytes);
  verifyEngineFile(spec, destination);
  fs.writeFileSync(destination, Buffer.alloc(bytes.length));
  assert.throws(() => verifyEngineFile(spec, destination), /SHA-256/);
});

test('swimmer engine must match the new two-class source, precision, preprocessing and library contract', t => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'manta-swimmer-engine-'));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  fs.mkdirSync(path.join(root, 'config')); fs.mkdirSync(path.join(root, 'models/installed'), { recursive: true });
  const spec = { model_id: 'yolov8n_head_944_512_30e', class_names: ['swimmer', 'head'], input_size: [512, 512],
    source_sha256: 'a'.repeat(64), engine_required: true, engine_precision: 'fp32', preprocessing: 'fixed_letterbox' };
  fs.writeFileSync(path.join(root, 'config/visual-models.json'), JSON.stringify({ models: { swimmer: spec } }));
  fs.writeFileSync(path.join(root, 'models/installed/swimmer.engine'), 'engine');
  const engine = { ...spec, path: 'models/installed/swimmer.engine', verified: true, bytes: 6,
    sha256: createHash('sha256').update('engine').digest('hex'), precision: 'fp32', runtime: { ultralytics: '8.4.59' } };
  const write = entry => fs.writeFileSync(path.join(root, 'models/installed/registry.json'), JSON.stringify({ models: { swimmer: entry } }));
  write(engine);
  assert.equal(resolveVisualModel('swimmer', { projectRoot: root }).format, 'engine');
  for (const changes of [{ source_sha256: 'b'.repeat(64) }, { precision: 'fp16' }, { model_id: 'swimmer' },
    { input_dtype: 'fp16', output_dtype: 'fp32' }, { build_precision: 'fp16' },
    { class_names: ['head', 'swimmer'] }, { input_size: [640, 640] }, { runtime: { ultralytics: '8.3.52' } },
    { preprocessing: 'rect' }, { path: 'models/installed/swimmer.pt' }]) {
    write({ ...engine, ...changes });
    assert.equal(resolveVisualModel('swimmer', { projectRoot: root }).available, false, JSON.stringify(changes));
  }
  assert.equal(validVisualClasses('swimmer', ['swimmer', 'head']), true);
  assert.equal(validVisualClasses('swimmer', ['swimmer']), false);
  assert.equal(validVisualClasses('vessel', ['swimmer', 'head']), false);
});

test('stereo UltraFace keeps verified ONNX until installation and rejects a corrupt registered engine', t => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'manta-face-registry-'));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  fs.mkdirSync(path.join(root, 'scripts/models'), { recursive: true });
  fs.mkdirSync(path.join(root, 'models/installed'), { recursive: true });
  const source = path.join(root, 'scripts/models/version-slim-320.onnx');
  fs.copyFileSync(new URL('../scripts/models/version-slim-320.onnx', import.meta.url), source);
  const resolve = () => resolveStereoVisualModel('face', { projectRoot: root });
  assert.equal(resolve().format, 'onnx');
  const engine = { path: 'face.engine', model_id: 'ultraface_slim_320', class_names: ['face'], input_size: [240, 320],
    source_sha256: createHash('sha256').update(fs.readFileSync(source)).digest('hex'),
    precision: 'fp32', build_precision: 'fp32', input_dtype: 'fp32', output_dtype: 'fp32',
    sha256: createHash('sha256').update('engine').digest('hex'), bytes: 6, verified: true };
  const write = face => fs.writeFileSync(path.join(root, 'models/installed/registry.json'), JSON.stringify({ models: { face } }));
  fs.writeFileSync(path.join(root, engine.path), 'engine');
  write(engine);
  assert.equal(resolve().format, 'engine');
  assert.equal(resolve().inputDtype, 'fp32');
  for (const changes of [{ source_sha256: 'b'.repeat(64) }, { verified: false }, { output_dtype: 'fp16' },
    { model_id: 'wrong' }, { input_size: [320,240] }, { class_names: ['vessel'] }, { path: '../escape.engine' }]) {
    write({ ...engine, ...changes });
    assert.equal(resolve().available, false, JSON.stringify(changes));
  }
  write(engine);
  fs.writeFileSync(path.join(root, engine.path), 'broken');
  assert.equal(resolve().available, false);
  fs.writeFileSync(path.join(root, engine.path), 'engine');
  fs.writeFileSync(source, 'wrong');
  assert.equal(resolve().available, false);
});

test('delivered swimmer source checkpoint matches its build-only manifest', () => {
  const base = new URL('../models/swimmer_head_v2/', import.meta.url);
  const manifest = JSON.parse(fs.readFileSync(new URL('manifest.json', base)));
  const checkpoint = fs.readFileSync(new URL(manifest.source.path, base));
  assert.equal(checkpoint.length, 6203171);
  assert.equal(createHash('sha256').update(checkpoint).digest('hex'), '434dfb69cc059307ece4efde2093ea0b8000f4378d3184f976aafbea0ca8340c');
  assert.equal(manifest.source.sha256, createHash('sha256').update(checkpoint).digest('hex'));
  for (const name of ['LICENSE', 'THIRD_PARTY_NOTICES.md', 'bytetrack.yaml'])
    assert.ok(fs.statSync(new URL(name, base)).size > 0);
});
