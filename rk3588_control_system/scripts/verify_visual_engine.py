"""Validate a downloaded Ultralytics TensorRT engine on its target Jetson."""
import argparse
import json
import platform
import os
from pathlib import Path


def verify_engine_backend(backend, size, precision=None):
    # 8.4.59 delegates TensorRT to .backend; older cap/vessel environments expose
    # bindings on AutoBackend itself. Read the actual binding, not requested imgsz.
    actual = getattr(backend, 'backend', backend)
    binding = getattr(actual, 'bindings', {}).get('images')
    if getattr(actual, 'dynamic', None) is not False or binding is None or tuple(binding.shape) != (1, 3, *size):
        raise RuntimeError('Expected a static engine with exactly the configured NCHW input shape')
    if precision in ('fp16', 'fp32') and bool(getattr(actual, 'fp16', None)) != (precision == 'fp16'):
        raise RuntimeError('Engine input precision does not match the configured contract')


def verify(engine, spec):
    cache = Path(__file__).resolve().parents[1] / 'models/installed/runtime/ultralytics'
    cache.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault('YOLO_CONFIG_DIR', str(cache))
    import numpy as np
    import tensorrt as trt
    import torch
    import ultralytics
    from ultralytics import YOLO
    runtime = spec['runtime']
    if runtime.get('ultralytics') and ultralytics.__version__ != runtime['ultralytics']:
        raise RuntimeError('Engine Ultralytics version does not match this environment')
    if platform.machine() != runtime['architecture']:
        raise RuntimeError('Engine CPU architecture does not match this board')
    if trt.__version__ != runtime['tensorrt'] or torch.version.cuda != runtime['cuda']:
        raise RuntimeError('Engine TensorRT/CUDA version does not match this board')
    if not torch.cuda.is_available() or list(torch.cuda.get_device_capability(0)) != runtime['compute_capability']:
        raise RuntimeError('Engine GPU compute capability does not match this board')
    height, width = spec['input_size']
    model = YOLO(str(engine), task='detect')
    model.predict(np.zeros((height, width, 3), dtype=np.uint8), imgsz=(height, width),
                  rect=False, device=0, verbose=False)
    verify_engine_backend(model.predictor.model, (height, width), spec.get('precision'))
    names = list(model.names.values()) if isinstance(model.names, dict) else list(model.names)
    if names != spec['class_names']:
        raise RuntimeError('Engine class metadata does not match the target model')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('engine', type=Path)
    parser.add_argument('--spec', required=True, type=Path)
    args = parser.parse_args()
    verify(args.engine, json.loads(args.spec.read_text(encoding='utf-8')))
    print('Engine loaded and inference verified on this board', flush=True)
