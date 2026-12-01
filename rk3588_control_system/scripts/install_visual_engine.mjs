// Explicit maintenance command, never called by browser target switches.
import fs from 'node:fs';
import path from 'node:path';
import { createHash, randomUUID } from 'node:crypto';
import { spawnSync } from 'node:child_process';
import { fileURLToPath, pathToFileURL } from 'node:url';
const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

export function validateEngineSpec(spec) {
  const r = spec?.runtime;
  if (!spec || !['swimmer', 'swim_cap', 'vessel'].includes(spec.target_type)
      || !/^[A-Za-z0-9_.-]{1,128}$/.test(spec.model_id || '')
      || !/^[a-f0-9]{64}$/.test(spec.sha256 || '') || !Number.isSafeInteger(spec.bytes) || spec.bytes <= 0
      || !Array.isArray(spec.class_names) || spec.class_names.length !== 1
      || !spec.class_names.every(name => typeof name === 'string' && name.length > 0)
      || !Array.isArray(spec.input_size) || spec.input_size.length !== 2
      || !spec.input_size.every(size => Number.isInteger(size) && size > 0 && size % 32 === 0)
      || r?.architecture !== 'aarch64' || typeof r.tensorrt !== 'string' || !r.tensorrt
      || typeof r.cuda !== 'string' || !r.cuda || !Array.isArray(r.compute_capability)
      || r.compute_capability.length !== 2 || !r.compute_capability.every(Number.isInteger))
    throw new Error('Engine manifest requires model, class, input, bytes, SHA-256 and target runtime metadata');
  const url = new URL(spec.url);
  if (url.protocol !== 'https:' || url.username || url.password) throw new Error('Engine URL must use HTTPS without embedded credentials');
  return spec;
}

export async function downloadEngine(spec, filename, request = fetch) {
  validateEngineSpec(spec);
  const response = await request(spec.url, { signal: AbortSignal.timeout(300000), redirect: 'follow' });
  if (!response.ok || !response.body || (response.url && new URL(response.url).protocol !== 'https:'))
    throw new Error(`Engine download failed: HTTP ${response.status}`);
  const file = fs.openSync(filename, 'wx'), hash = createHash('sha256');
  let size = 0;
  try {
    for await (const bytes of response.body) {
      size += bytes.length;
      if (size > spec.bytes) throw new Error('Engine exceeds manifest size');
      hash.update(bytes); fs.writeFileSync(file, bytes);
    }
    if (size !== spec.bytes || hash.digest('hex') !== spec.sha256) throw new Error('Engine size or SHA-256 mismatch');
  } catch (error) {
    fs.closeSync(file); fs.rmSync(filename, { force: true }); throw error;
  }
  fs.closeSync(file);
}

export async function main(args = process.argv.slice(2)) {
  if (args.includes('--help')) {
    console.log('node scripts/install_visual_engine.mjs --manifest release.json --target swimmer|swim_cap|vessel --python /path/to/jetson/python');
    console.log('Checks HTTPS download, SHA-256, exact runtime, engine load and one inference before local activation.');
    return;
  }
  const options = {};
  for (let i = 0; i < args.length; i += 2) {
    if (!['--manifest', '--target', '--python'].includes(args[i]) || !args[i + 1]) throw new Error('Use --help for required arguments');
    options[args[i].slice(2)] = args[i + 1];
  }
  if (!options.manifest || !options.target || !options.python) throw new Error('Manifest, target and target-board Python are required');
  const manifest = JSON.parse(fs.readFileSync(options.manifest, 'utf8'));
  const spec = validateEngineSpec(manifest.engines?.find(entry => entry.target_type === options.target));
  const config = JSON.parse(fs.readFileSync(path.join(ROOT, 'config/visual-models.json'), 'utf8')).models[options.target];
  if (!config || config.model_id !== spec.model_id || JSON.stringify(config.class_names) !== JSON.stringify(spec.class_names)
      || JSON.stringify(config.input_size) !== JSON.stringify(spec.input_size)) throw new Error('Release does not match configured model contract');
  const directory = path.join(ROOT, 'models/installed');
  fs.mkdirSync(directory, { recursive: true });
  const lock = path.join(directory, '.install-lock'), handle = fs.openSync(lock, 'wx');
  const staging = path.join(directory, `${options.target}-${randomUUID()}.engine`), specFile = staging + '.json';
  try {
    await downloadEngine(spec, staging);
    fs.writeFileSync(specFile, JSON.stringify(spec));
    const checked = spawnSync(options.python, [path.join(ROOT, 'scripts/verify_visual_engine.py'), staging, '--spec', specFile],
      { cwd: ROOT, stdio: 'inherit', timeout: 180000, env: { ...process.env, YOLO_OFFLINE: 'true', YOLO_AUTOINSTALL: 'false' } });
    if (checked.error || checked.status !== 0) throw new Error('Engine validation failed; active registry was not changed');
    const destination = path.join(directory, `${options.target}-${spec.sha256}.engine`);
    if (fs.existsSync(destination)) {
      const existingHash = createHash('sha256').update(fs.readFileSync(destination)).digest('hex');
      if (existingHash !== spec.sha256) throw new Error('Installed filename has unexpected content');
      fs.rmSync(staging);
    } else fs.renameSync(staging, destination);
    const registryPath = path.join(directory, 'registry.json');
    const registry = fs.existsSync(registryPath) ? JSON.parse(fs.readFileSync(registryPath, 'utf8')) : { schema_version: 1, models: {} };
    registry.models[options.target] = { ...spec, path: path.relative(ROOT, destination).replaceAll('\\', '/'), verified: true };
    fs.writeFileSync(registryPath + '.tmp', JSON.stringify(registry, null, 2) + '\n');
    fs.renameSync(registryPath + '.tmp', registryPath);
    console.log(`Installed ${spec.target_type} engine; restart only the affected visual worker to use it.`);
  } finally {
    fs.rmSync(staging, { force: true }); fs.rmSync(specFile, { force: true });
    fs.closeSync(handle); fs.rmSync(lock, { force: true });
  }
}
if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href)
  main().catch(error => { console.error(error.message); process.exitCode = 1; });
