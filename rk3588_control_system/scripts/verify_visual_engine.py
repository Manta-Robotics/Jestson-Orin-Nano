"""Validate a downloaded Ultralytics TensorRT engine on its target Jetson."""
import argparse
import json
import platform
from pathlib import Path


def verify(engine, spec):
    import numpy as np
    import tensorrt as trt
    import torch
    from ultralytics import YOLO
    runtime = spec['runtime']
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
