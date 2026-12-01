import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHash } from 'node:crypto';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
export const VISUAL_TARGETS = Object.freeze(['swimmer', 'swim_cap', 'vessel']);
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
    const stat = fs.statSync(filename);
    if (!stat.isFile() || stat.size !== entry.bytes) return false;
    const key = `${filename}:${stat.size}:${stat.mtimeMs}:${stat.ctimeMs}:${entry.sha256}`;
    if (checkedAssets.has(key)) return checkedAssets.get(key);
    const valid = createHash('sha256').update(fs.readFileSync(filename)).digest('hex') === entry.sha256;
    if (checkedAssets.size >= 32) checkedAssets.clear();
    checkedAssets.set(key, valid);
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
  if (!spec || !Array.isArray(spec.class_names) || spec.class_names.length !== 1
      || !spec.class_names.every(name => typeof name === 'string' && name.length > 0)
      || !Array.isArray(spec.input_size) || spec.input_size.length !== 2
      || !spec.input_size.every(size => Number.isInteger(size) && size > 0 && size % 32 === 0))
    return blocked('视觉模型配置无效');
  const installed = read(path.join(projectRoot, 'models/installed/registry.json'))?.models?.[target];
  const enginePath = within(projectRoot, installed?.path);
  if (installed && installed.model_id === spec.model_id && enginePath?.endsWith('.engine')
      && installed.verified === true && installedAssetMatches(enginePath, installed)
      && JSON.stringify(installed.class_names) === JSON.stringify(spec.class_names)
      && JSON.stringify(installed.input_size) === JSON.stringify(spec.input_size)) {
    return { available: true, path: enginePath, modelId: spec.model_id, format: 'engine',
      classNames: spec.class_names, inputSize: spec.input_size, reason: null };
  }
  const fallback = target === 'swimmer' ? swimmerFallback : spec.fallback_path;
  const weights = within(projectRoot, fallback);
  if (!weights || !fs.existsSync(weights)) return blocked('模型待配置或下载', spec.model_id);
  return { available: true, path: weights, modelId: spec.model_id, format: path.extname(weights).slice(1),
    classNames: spec.class_names, inputSize: spec.input_size, reason: null };
}
