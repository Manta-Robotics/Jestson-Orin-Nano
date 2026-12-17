"""Validate a downloaded Ultralytics TensorRT engine on its target Jetson."""
import argparse
import json
import platform
import os
from pathlib import Path


def _dtype(binding):
    # Ultralytics stores trt.nptype(...) in Binding.dtype (NumPy type or dtype).
    dtype = getattr(binding, 'dtype', None)
    name = getattr(dtype, '__name__', None) or getattr(dtype, 'name', None)
    if name not in ('float16', 'float32'):
        raise RuntimeError(f'Unsupported TensorRT binding dtype: {name}')
    return {'float16': 'fp16', 'float32': 'fp32'}[name]


def verify_engine_backend(backend, size, precision=None, *, output_dtype=None, class_count=None):
    """The third argument is an input constraint, never the builder's half flag."""
    actual = getattr(backend, 'backend', backend)
    bindings = getattr(actual, 'bindings', {})
    images = bindings.get('images')
    if getattr(actual, 'dynamic', None) is not False or images is None or tuple(images.shape) != (1, 3, *size):
        raise RuntimeError('Expected a static engine with exactly the configured NCHW input shape')
    outputs = [item for name, item in bindings.items() if name != 'images']
    if len(outputs) != 1:
        raise RuntimeError('Expected one raw YOLO output')
    if class_count is not None:
        h, w = size
        cells = sum((h // stride) * (w // stride) for stride in (8, 16, 32))
        if tuple(outputs[0].shape) != (1, 4 + class_count, cells):
            raise RuntimeError('Engine output shape differs from the configured raw YOLO detection head')
    inp, out = _dtype(images), _dtype(outputs[0])
    if bool(getattr(actual, 'fp16', False)) != (inp == 'fp16'):
        raise RuntimeError('Inference backend input mode differs from engine binding dtype')
    if precision is not None and inp != precision:
        raise RuntimeError('Engine input precision does not match the configured contract')
    if output_dtype is not None and out != output_dtype:
        raise RuntimeError('Engine output precision does not match the configured contract')
    return {'input_dtype': inp, 'output_dtype': out}


def build_precision(engine, spec):
    """Legacy precision is the export preference. It does not specify tensor I/O."""
    declared = spec.get('build_precision', spec.get('precision'))
    if 'precision' in spec and spec['precision'] != declared:
        raise RuntimeError('Conflicting engine build precision declarations')
    with Path(engine).open('rb') as source:
        length = int.from_bytes(source.read(4), 'little')
        metadata = json.loads(source.read(length)) if 0 < length <= 1048576 else {}
    args = metadata.get('args') or {}
    if args.get('int8') or args.get('nms'):
        raise RuntimeError('Expected a floating-point engine without embedded NMS')
    if isinstance(args.get('half'), bool):
        actual = 'fp16' if args['half'] else 'fp32'
        if declared is not None and declared != actual:
            raise RuntimeError('Engine export preference differs from the manifest')
        declared = actual
    if declared not in ('fp16', 'fp32'):
        raise RuntimeError('Missing or unsupported engine build precision')
    return declared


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
    build = build_precision(engine, spec)
    swimmer = spec.get('target_type') == 'swimmer' or spec['class_names'] == ['swimmer', 'head']
    if swimmer and (build != 'fp32' or spec.get('input_dtype', 'fp32') != 'fp32'):
        raise RuntimeError('Swimmer requires an FP32 build and FP32 input')
    io = verify_engine_backend(model.predictor.model, (height, width),
                               'fp32' if swimmer else spec.get('input_dtype'),
                               output_dtype=spec.get('output_dtype'), class_count=len(spec['class_names']))
    names = list(model.names.values()) if isinstance(model.names, dict) else list(model.names)
    if names != spec['class_names']:
        raise RuntimeError('Engine class metadata does not match the target model')
    return {'precision': build, 'build_precision': build, **io}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('engine', type=Path)
    parser.add_argument('--spec', required=True, type=Path)
    parser.add_argument('--report', type=Path, help='Write verified build and binding types for installation')
    args = parser.parse_args()
    result = verify(args.engine, json.loads(args.spec.read_text(encoding='utf-8')))
    if args.report:
        with args.report.open('x', encoding='utf-8') as report:
            json.dump(result, report)
    print('Engine loaded and inference verified on this board', json.dumps(result), flush=True)
