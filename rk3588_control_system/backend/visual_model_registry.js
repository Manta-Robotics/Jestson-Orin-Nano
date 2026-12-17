import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHash } from 'node:crypto';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
export const VISUAL_TARGETS = Object.freeze(['swimmer', 'swim_cap', 'vessel']);
export function validVisualClasses(target, names) {
  return Array.isArray(names) && names.every(name => typeof name === 'string' && name.length > 0)
    && (target === 'swimmer' ? JSON.stringify(names) === JSON.stringify(['swimmer', 'head']) : names.length === 1);
}
// The requested build mode can differ from both actual TensorRT bindings.
// A legacy registration may omit both binding types until its next verification.
export function validEnginePrecision(entry, config = {}, target = entry.target_type) {
  const { precision, build_precision: build, input_dtype: input, output_dtype: output } = entry;
  const valid = value => value === 'fp16' || value === 'fp32';
  return [precision, build, input, output].every(value => value === undefined || valid(value))
    && (precision === undefined || build === undefined || precision === build)
    && (input === undefined) === (output === undefined)
    && (!config.engine_precision || (build ?? precision) === config.engine_precision)
    && (!config.input_dtype || input === config.input_dtype)
    && (!config.output_dtype || output === config.output_dtype)
    && (target !== 'swimmer' || ((input === undefined || input === 'fp32') && (build ?? precision) === 'fp32'));
}
function engineTypes(entry) {
  return { buildPrecision: entry.build_precision ?? entry.precision ?? null,
    inputDtype: entry.input_dtype ?? null, outputDtype: entry.output_dtype ?? null };
}
const within = (root, name) => {
  if (typeof name !== 'string' || !name || path.isAbsolute(name)) return null;
  const result = path.resolve(root, name);
  return result.startsWith(path.resolve(root) + path.sep) ? result : null;
};
const read = filename => {
  try { return JSON.parse(fs.readFileSync(filename, 'utf8')); } catch { return null; }
};
const checkedAssets = new Map();
function installedAssetMatches(filename, entry) {
  if (!/^[a-f0-9]{64}$/.test(entry?.sha256 || '') || !Number.isSafeInteger(entry.bytes) || entry.bytes <= 0) return false;
  try {
    const stat = fs.statSync(filename, { bigint: true });
    if (!stat.isFile() || stat.size !== BigInt(entry.bytes)) return false;
    // Two same-length writes can share a filesystem timestamp tick. Only cache
    // settled files, and include inode identity for atomic replacements.
    const settled = BigInt(Date.now()) - stat.ctimeMs > 2000n;
    const key = `${filename}:${stat.dev}:${stat.ino}:${stat.size}:${stat.mtimeNs}:${stat.ctimeNs}:${entry.sha256}`;
    if (settled && checkedAssets.has(key)) return checkedAssets.get(key);
    const valid = createHash('sha256').update(fs.readFileSync(filename)).digest('hex') === entry.sha256;
    if (checkedAssets.size >= 32) checkedAssets.clear();
    if (settled) checkedAssets.set(key, valid);
    return valid;
  } catch { return false; }
}

// Installation changes the local registry only. Reading this does not download,
// load a CUDA model or start another camera worker.
export function resolveVisualModel(target, { projectRoot = ROOT,
  manifestPath = process.env.MANTA_VISUAL_MODEL_MANIFEST || path.join(projectRoot, 'config/visual-models.json'),
  swimmerFallback = 'scripts/best.pt' } = {}) {
  const blocked = (reason, modelId = target) => ({ available: false, path: null, modelId, reason });
  if (!VISUAL_TARGETS.includes(target)) return blocked('未知的视觉目标');
  const spec = read(manifestPath)?.models?.[target];
  if (!spec || !validVisualClasses(target, spec.class_names)
      || !Array.isArray(spec.input_size) || spec.input_size.length !== 2
      || !spec.input_size.every(size => Number.isInteger(size) && size > 0 && size % 32 === 0))
    return blocked('视觉模型配置无效');
  const installed = read(path.join(projectRoot, 'models/installed/registry.json'))?.models?.[target];
  const enginePath = within(projectRoot, installed?.path);
  if (installed && installed.model_id === spec.model_id && enginePath?.endsWith('.engine')
      && installed.verified === true && installedAssetMatches(enginePath, installed)
      && JSON.stringify(installed.class_names) === JSON.stringify(spec.class_names)
      && JSON.stringify(installed.input_size) === JSON.stringify(spec.input_size)
      && (!spec.source_sha256 || installed.source_sha256 === spec.source_sha256)
      && validEnginePrecision(installed, spec, target)
      && (!spec.preprocessing || installed.preprocessing === spec.preprocessing)
      && (target !== 'swimmer' || installed.runtime?.ultralytics === '8.4.59')) {
    return { available: true, path: enginePath, modelId: spec.model_id, format: 'engine',
      classNames: spec.class_names, inputSize: spec.input_size, ...engineTypes(installed), reason: null };
  }
  if (target === 'swimmer' || spec.engine_required === true)
    return blocked(target === 'swimmer' ? '游泳者 engine 尚未安装或与当前模型版本不匹配'
      : '所选目标 engine 尚未安装或与当前模型版本不匹配', spec.model_id);
  const fallback = target === 'swimmer' ? swimmerFallback : spec.fallback_path;
  const weights = within(projectRoot, fallback);
  if (!weights || !fs.existsSync(weights)) return blocked('模型待配置或下载', spec.model_id);
  return { available: true, path: weights, modelId: spec.model_id, format: path.extname(weights).slice(1),
    classNames: spec.class_names, inputSize: spec.input_size, reason: null };
}


export function resolveStereoVisualModel(target, { projectRoot = ROOT, ...options } = {}) {
  if (target !== 'face') return resolveVisualModel(target, { projectRoot, ...options });
  const modelId = 'ultraface_slim_320';
  const weights = path.join(projectRoot, 'scripts', 'models', 'version-slim-320.onnx');
  const source = { bytes: 1195330, sha256: 'e9adbd0f920ddcce9368434c4d34d72520dc0c19b526fd44b4ef49bde2c3b1a8' };
  const blocked = reason => ({ available: false, path: null, modelId, reason });
  if (!installedAssetMatches(weights, source)) return blocked('人脸 ONNX 缺失或校验失败');
  const registryFile = path.join(projectRoot, 'models/installed/registry.json');
  const registry = read(registryFile);
  if (fs.existsSync(registryFile) && !registry?.models) return blocked('模型注册表无效');
  if (registry?.models && Object.hasOwn(registry.models, 'face')) {
    const installed = registry.models.face;
    const engine = within(projectRoot, installed?.path);
    if (!engine?.endsWith('.engine') || installed.verified !== true || installed.model_id !== modelId
        || installed.source_sha256 !== source.sha256 || JSON.stringify(installed.class_names) !== '["face"]'
        || JSON.stringify(installed.input_size) !== '[240,320]' || !installedAssetMatches(engine, installed)
        || !validEnginePrecision(installed, { engine_precision: 'fp32', input_dtype: 'fp32', output_dtype: 'fp32' }))
      return blocked('人脸 engine 校验失败，无法启动');
    return { available: true, path: engine, modelId, format: 'engine',
      classNames: ['face'], inputSize: [240, 320], ...engineTypes(installed), reason: null };
  }
  return { available: true, path: weights, modelId, format: 'onnx',
    classNames: ['face'], inputSize: [240, 320], reason: null };
}
