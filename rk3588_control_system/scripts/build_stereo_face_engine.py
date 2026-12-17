"""Build and compare the stereo UltraFace TensorRT engine against the OpenCV reference."""
from pathlib import Path
from hashlib import sha256
import argparse
import json
import time

import cv2
import numpy as np
import tensorrt as trt

from face_track import UltraFaceDetector
from stereo_face_engine import make_face_detector

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "scripts/models/version-slim-320.onnx"


def build(onnx):
    log = trt.Logger(trt.Logger.ERROR)
    builder = trt.Builder(log)
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    parser = trt.OnnxParser(network, log)
    if not parser.parse(onnx):
        raise ValueError([str(parser.get_error(i)) for i in range(parser.num_errors)])
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 256 << 20)
    config.clear_flag(trt.BuilderFlag.TF32)
    config.builder_optimization_level = 2
    result = builder.build_serialized_network(network, config)
    if result is None:
        raise RuntimeError("Face engine build failed")
    return bytes(result)


def compare(path):
    cv2.setNumThreads(2)
    reference = UltraFaceDetector(SOURCE, 320, 240, .65, .3)
    converted = make_face_detector(path)
    rng = np.random.default_rng(42)
    images = [np.full((240, 320, 3), x, np.uint8) for x in (0, 127, 255)]
    images += [rng.integers(0, 256, (360, 640, 3), dtype=np.uint8) for _ in range(3)]
    differences = {"scores": 0., "boxes": 0.}
    for image in images:
        blob = cv2.dnn.blobFromImage(image, 1./128, (320, 240), (127.,)*3, swapRB=True)
        outputs = []
        for det in (reference, converted):
            det.net.setInput(blob)
            outputs.append(dict(zip(det.output_names, det.net.forward(det.output_names))))
        for key in differences:
            a, b = outputs[0][key], outputs[1][key]
            if a.shape != b.shape or not np.isfinite(b).all():
                raise ValueError("Invalid face outputs")
            differences[key] = max(differences[key], float(np.abs(a-b).max()))
        if len(reference.detect(image)[0]) != len(converted.detect(image)[0]):
            raise ValueError("Face counts differ")
    if max(differences.values()) > .001:
        raise ValueError(f"Face output drift {differences}")
    timings = {}
    for name, det in (("onnx", reference), ("engine", converted)):
        samples = []
        for i in range(25):
            start = time.perf_counter()
            det.detect(images[i % len(images)])
            samples.append((time.perf_counter()-start)*1000)
        timings[name] = round(float(np.median(samples[5:])), 3)
    return {"max_abs_error": differences, "median_ms": timings, "synthetic_frames": len(images)}


if __name__ == "__main__":
    opts = argparse.ArgumentParser(description=__doc__)
    opts.add_argument("--output", type=Path, required=True)
    args = opts.parse_args()
    source = SOURCE.read_bytes()
    if sha256(source).hexdigest() != "e9adbd0f920ddcce9368434c4d34d72520dc0c19b526fd44b4ef49bde2c3b1a8":
        raise ValueError("Unexpected UltraFace checkpoint")
    if args.output.exists():
        raise FileExistsError(args.output)
    plan = build(source)
    with args.output.open("xb") as dest:
        dest.write(plan)
    report = compare(args.output)
    report.update(engine_sha256=sha256(plan).hexdigest(), source_sha256=sha256(source).hexdigest())
    print(json.dumps(report))
