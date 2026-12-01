import assert from 'node:assert/strict';
import test from 'node:test';
import { readFile } from 'node:fs/promises';
import { createHash } from 'node:crypto';

test('pink cap handoff assets match the byte manifest and preserve the delivered model', async () => {
  const base = new URL('../models/pink_cap_v1/', import.meta.url);
  const manifest = JSON.parse(await readFile(new URL('manifest.json', base), 'utf8'));
  assert.equal(manifest.model_id, 'pink_cap_v1');
  for (const asset of manifest.assets) {
    const data = await readFile(new URL(asset.path, base));
    assert.equal(data.length, asset.bytes, asset.path + ' size');
    assert.equal(createHash('sha256').update(data).digest('hex'), asset.sha256, asset.path + ' SHA-256');
  }
  const model = manifest.assets.find(asset => asset.path === 'pink_cap_yolov8n_v1.pt');
  assert.equal(model.bytes, 6238883);
  assert.equal(model.sha256, '3d23f17fefbc5900b1fd905bc5b4a8f099b0ee14faacafb78963b4e4151b270d');
  assert.equal(manifest.verification.jetson_runtime, false);
  assert.equal(manifest.verification.stereo_depth, false);
});
