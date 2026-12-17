"""Build an engine and release metadata on the target Jetson; does not publish."""
import argparse
import hashlib
import json
import os
import platform
from pathlib import Path
import shutil
import uuid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', choices=['swimmer', 'swim_cap', 'vessel'], required=True)
    parser.add_argument('--weights', type=Path, required=True)
    parser.add_argument('--url', help='Optional intended HTTPS download URL; no upload is performed')
    args = parser.parse_args()
    if (args.url and not args.url.startswith('https://')) or not args.weights.is_file():
        parser.error('Existing PT weights and an optional HTTPS release URL are required')
    import torch
    import tensorrt as trt
    os.environ['YOLO_OFFLINE'] = 'true'
    os.environ['YOLO_AUTOINSTALL'] = 'false'
    cache = Path(__file__).resolve().parents[1] / 'models/installed/runtime/ultralytics'
    cache.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault('YOLO_CONFIG_DIR', str(cache))
    from ultralytics import YOLO
    from verify_visual_engine import verify
    if platform.machine() != 'aarch64' or not torch.cuda.is_available():
        raise RuntimeError('Build on the target Jetson CUDA environment')
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root / 'config/visual-models.json').read_text(encoding='utf-8'))['models'][args.target]
    source_hash = hashlib.sha256(args.weights.read_bytes()).hexdigest()
    if config.get('source_sha256') and source_hash != config['source_sha256']:
        raise RuntimeError('PT source does not match the delivered model SHA-256')
    import ultralytics
    if args.target == 'swimmer' and ultralytics.__version__ != '8.4.59':
        raise RuntimeError('Swimmer export requires Ultralytics 8.4.59')
    model = YOLO(str(args.weights), task='detect')
    names = list(model.names.values()) if isinstance(model.names, dict) else list(model.names)
    if names != config['class_names']:
        raise RuntimeError('Model classes differ from config/visual-models.json')
    destination = root / 'models/installed' / ('build-' + uuid.uuid4().hex)
    destination.mkdir(parents=True)
    staged = destination / (args.target + '.pt')
    shutil.copyfile(args.weights, staged)
    height, width = config['input_size']
    precision = config.get('engine_precision', 'fp16')
    if precision not in ('fp16', 'fp32'):
        parser.error('Unsupported engine build precision')
    engine = Path(YOLO(str(staged), task='detect').export(format='engine', imgsz=(height, width),
                  batch=1, dynamic=False, half=precision == 'fp16', simplify=False,
                  nms=False, device=0, workspace=2))
    spec = {'target_type': args.target, 'model_id': config['model_id'], 'url': args.url,
            'bytes': engine.stat().st_size, 'sha256': hashlib.sha256(engine.read_bytes()).hexdigest(),
            'class_names': config['class_names'], 'input_size': config['input_size'],
            'source_sha256': source_hash, 'precision': precision, 'build_precision': precision,
            'preprocessing': config.get('preprocessing', 'fixed_letterbox'),
            'runtime': {'architecture': platform.machine(), 'tensorrt': trt.__version__,
                        'cuda': torch.version.cuda, 'compute_capability': list(torch.cuda.get_device_capability(0)),
                        'ultralytics': ultralytics.__version__}}
    for key in ('input_dtype', 'output_dtype'):
        if key in config:
            spec[key] = config[key]
    spec.update(verify(engine, spec))
    release = destination / 'release.json'
    release.write_text(json.dumps({'schema_version': 1, 'engines': [spec]}, indent=2) + '\n', encoding='utf-8')
    print('Built and verified engine:', engine)
    print('Release metadata:', release)
    print('Validate and activate locally using: node scripts/install_visual_engine.mjs --local-engine', engine,
          '--manifest', release, '--target', args.target, '--python /path/to/jetson/python')
    print('Publish both files through your approved model distribution process. No files were uploaded.')


if __name__ == '__main__':
    main()
