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
    parser.add_argument('--url', required=True, help='Intended HTTPS download URL; no upload is performed')
    args = parser.parse_args()
    if not args.url.startswith('https://') or not args.weights.is_file():
        parser.error('Existing PT weights and intended HTTPS release URL are required')
    import torch
    import tensorrt as trt
    os.environ['YOLO_OFFLINE'] = 'true'
    os.environ['YOLO_AUTOINSTALL'] = 'false'
    from ultralytics import YOLO
    from verify_visual_engine import verify
    if platform.machine() != 'aarch64' or not torch.cuda.is_available():
        raise RuntimeError('Build on the target Jetson CUDA environment')
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root / 'config/visual-models.json').read_text(encoding='utf-8'))['models'][args.target]
    model = YOLO(str(args.weights), task='detect')
    names = list(model.names.values()) if isinstance(model.names, dict) else list(model.names)
    if names != config['class_names']:
        raise RuntimeError('Model classes differ from config/visual-models.json')
    destination = root / 'models/installed' / ('build-' + uuid.uuid4().hex)
    destination.mkdir(parents=True)
    staged = destination / (args.target + '.pt')
    shutil.copyfile(args.weights, staged)
    height, width = config['input_size']
    engine = Path(YOLO(str(staged), task='detect').export(format='engine', imgsz=(height, width),
                  batch=1, dynamic=False, half=True, nms=False, device=0, workspace=2))
    spec = {'target_type': args.target, 'model_id': config['model_id'], 'url': args.url,
            'bytes': engine.stat().st_size, 'sha256': hashlib.sha256(engine.read_bytes()).hexdigest(),
            'class_names': config['class_names'], 'input_size': config['input_size'],
            'runtime': {'architecture': platform.machine(), 'tensorrt': trt.__version__,
                        'cuda': torch.version.cuda, 'compute_capability': list(torch.cuda.get_device_capability(0))}}
    verify(engine, spec)
    release = destination / 'release.json'
    release.write_text(json.dumps({'schema_version': 1, 'engines': [spec]}, indent=2) + '\n', encoding='utf-8')
    print('Built and verified engine:', engine)
    print('Release metadata:', release)
    print('Publish both files through your approved model distribution process. No files were uploaded.')


if __name__ == '__main__':
    main()
