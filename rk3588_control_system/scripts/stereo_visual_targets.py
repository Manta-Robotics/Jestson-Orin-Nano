"""One stereo task, one engine. Only measured boxes from the upright left eye."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from swimmer_engine_track import CLASSES, MODEL_ID, EngineDetector, measured_target
from verify_visual_engine import verify_engine_backend
from stereo_single_track import CAP_MIN_CONF, SingleTargetTrack

_CONTRACTS = {
    "swimmer": (MODEL_ID, CLASSES, (512, 512)),
    "swim_cap": ("pink_cap_v1", ["pink_cap"], (416, 768)),
}
_GAP_MS = 500


class StereoVisualTarget:
    """Per-task state. Calibration and mapping back to the rectified eye belong to the worker."""

    def __init__(self, task):
        self.target = task.get("target_type")
        if self.target not in _CONTRACTS:
            raise ValueError("Expected swimmer or swim_cap")
        model_id, self.classes, self.size = _CONTRACTS[self.target]
        self.spec = task.get("model") or {}
        self.path = Path(self.spec.get("path") or ".")
        if (self.spec.get("available") is not True or self.spec.get("format") != "engine"
                or task.get("model_id") != model_id or self.spec.get("modelId") != model_id
                or self.spec.get("classNames") != self.classes
                or self.spec.get("inputSize") != list(self.size)
                or self.path.suffix != ".engine" or not self.path.is_file()):
            raise ValueError(f"Invalid stereo {self.target} engine contract")
        self.ready = False
        self.last_ms = self.shape = None
        self.track_id = None
        self.ambiguous = False
        self._generation = 0
        self.cap_track = SingleTargetTrack(CAP_MIN_CONF) if self.target == "swim_cap" else None

    def _reset(self):
        self.track_id = None
        self.ambiguous = False
        self._generation += 1
        if self.cap_track is not None:
            self.cap_track.reset()
        self.index = 0
        if self.target == "swimmer":
            from swimmer_tracking.tracking import TrackingStage
            self.stage = TrackingStage()

    def warmup(self):
        if self.ready:
            return
        frame = np.zeros((*self.size, 3), dtype=np.uint8)
        expected_input = self.spec.get("inputDtype")
        if self.target == "swimmer":
            if expected_input not in (None, "fp32"):
                raise ValueError("Swimmer requires FP32 input")
            expected_input = "fp32"
            self.detector = EngineDetector(self.path, "0", self.size)
            self.detector.detect(frame)
            model = self.detector.model
        else:
            from ultralytics import YOLO
            self.detector = model = YOLO(str(self.path), task="detect")
            self._cap_rows(frame)
        names = model.names
        if isinstance(names, dict):
            names = [names.get(i) for i in range(len(names))]
        if list(names) != self.classes:
            raise RuntimeError("Unexpected stereo detection class order")
        verify_engine_backend(model.predictor.model, self.size, expected_input,
                              output_dtype=self.spec.get("outputDtype"), class_count=len(self.classes))
        # The warmup image must never enter tracking or consume a processed frame.
        self._reset()
        self.ready = True

    def _cap_rows(self, frame):
        result = self.detector.predict(frame, imgsz=self.size, rect=False, device="0",
                                       conf=CAP_MIN_CONF, iou=.55, max_det=20, verbose=False)[0]
        return result.boxes.data.cpu().tolist() if result.boxes is not None else []

    def _cap(self, image, stamp):
        hits = [(row[:4], row[4]) for row in self._cap_rows(image) if len(row) == 6 and row[5] == 0]
        hit = self.cap_track.update(hits, image, stamp)
        self.track_id = self.cap_track.track_id
        self.ambiguous = self.cap_track.ambiguous
        return hit

    def detect(self, image, captured_at_ms):
        """Return (raw xyxy, model confidence) or None. Never return a predicted ROI."""
        if not self.ready:
            raise RuntimeError("Warm up the stereo target before detection")
        if (not math.isfinite(captured_at_ms) or captured_at_ms <= 0
                or self.last_ms is not None and captured_at_ms <= self.last_ms):
            return None
        shape = image.shape[:2]
        if self.last_ms is not None and (shape != self.shape or captured_at_ms - self.last_ms > _GAP_MS):
            self._reset()
        self.last_ms, self.shape = captured_at_ms, shape
        if self.target == "swim_cap":
            return self._cap(image, captured_at_ms)
        rows = self.detector.detect(image)
        row = self.stage.update(rows, image, self.index)
        self.index += 1
        height, width = shape
        head = measured_target(row, width, height, {})
        ident = row.get("target_id")
        self.track_id = f"{self._generation}.{ident}" if head and ident is not None else None
        return (head["bbox_xyxy_px"], head["model_confidence"]) if head else None
