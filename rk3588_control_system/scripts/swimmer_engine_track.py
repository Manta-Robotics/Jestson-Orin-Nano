"""Engine-only swimmer/head detector with the delivered dual ByteTrack policy.

This adapter emits current-frame measurements to the shared gimbal interface.
Prediction remains diagnostic and never renews a measured control target.
"""
from __future__ import annotations
import argparse
import json
import math
import os
from pathlib import Path
import time

MODEL_ID = 'yolov8n_head_944_512_30e'
CLASSES = ['swimmer', 'head']


def measured_target(row, width, height, metadata):
    """Only an observed selected head can produce a control TARGET."""
    selected, aim = row.get('selected_head'), row.get('aim_xy')
    if row.get('state') != 'observed' or not selected or not aim or len(aim) != 2:
        return None
    box, confidence = selected.get('box'), selected.get('confidence')
    if not isinstance(box, (list, tuple)) or len(box) != 4:
        return None
    values = [*box, *aim, confidence]
    if any(not isinstance(value, (int, float)) or not math.isfinite(value) for value in values):
        return None
    x1, y1, x2, y2 = box
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height and 0 <= confidence <= 1
            and 0 <= aim[0] <= width and 0 <= aim[1] <= height):
        return None
    return {'x': aim[0], 'y': aim[1], 'w': x2-x1, 'h': y2-y1,
            'dx': aim[0]-width/2, 'dy': aim[1]-height/2, 'vx': 0, 'vy': 0,
            'frame_w': width, 'frame_h': height, 'conf': confidence, 'model_confidence': confidence,
            'bbox_xyxy_px': list(box), 'id': selected['id'], 'locked': True, 'coasting': False,
            'model_id': MODEL_ID, 'detector': 'swimmer', 'status': 'track', 'message': 'SWIMMER HEAD LOCKED',
            'frame_id': metadata.get('frame_id'), 'obs_ns': metadata.get('obs_ns')}


def frame_is_current(metadata, now_ns, max_age_ms=500):
    if not metadata or metadata.get('time_kind') != 'host_decode' or not metadata.get('frame_id') or not metadata.get('stream_epoch'):
        return False
    try:
        age_ns = now_ns - int(metadata['obs_ns'])
        return 0 <= age_ns <= max_age_ms * 1000000
    except (KeyError, TypeError, ValueError):
        return False


class EngineDetector:
    def __init__(self, weights, device, size):
        if Path(weights).suffix.lower() != '.engine' or not Path(weights).is_file():
            raise ValueError('Swimmer runtime requires an installed .engine; PT is build-only')
        os.environ['YOLO_OFFLINE'] = 'true'
        os.environ['YOLO_AUTOINSTALL'] = 'false'
        cache = Path(__file__).resolve().parents[1] / 'models/installed/runtime/swimmer-ultralytics'
        cache.mkdir(parents=True, exist_ok=True)
        os.environ.setdefault('YOLO_CONFIG_DIR', str(cache))
        import ultralytics
        if ultralytics.__version__ != '8.4.59':
            raise RuntimeError('Swimmer tracking requires ultralytics==8.4.59')
        from ultralytics import YOLO
        self.model = YOLO(str(weights), task='detect')
        self.device, self.size, self.checked = device, size, False

    def detect(self, frame):
        import numpy as np
        from verify_visual_engine import verify_engine_backend
        result = self.model.predict(frame, imgsz=self.size, rect=False, half=False, device=self.device,
                                    conf=.1, iou=.5, max_det=300, agnostic_nms=False, verbose=False)[0]
        if not self.checked:
            names = list(self.model.names.values()) if isinstance(self.model.names, dict) else list(self.model.names)
            if names != CLASSES:
                raise RuntimeError('Expected FP32 engine with class 0 swimmer and class 1 head')
            verify_engine_backend(self.model.predictor.model, self.size, 'fp32')
            self.checked = True
        boxes = result.boxes
        if boxes is None or not len(boxes):
            return np.empty((0, 6), dtype=np.float32)
        return np.column_stack((boxes.xyxy.cpu().numpy(), boxes.conf.cpu().numpy(), boxes.cls.cpu().numpy())).astype(np.float32)


def emit(kind, value):
    print(kind + ':' + json.dumps(value, separators=(',', ':'), allow_nan=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True)
    parser.add_argument('--weights', required=True)
    parser.add_argument('--device', default='0')
    parser.add_argument('--model-id', default=MODEL_ID)
    parser.add_argument('--imgsz-height', type=int, default=512)
    parser.add_argument('--imgsz-width', type=int, default=512)
    parser.add_argument('--loop-hz', type=float, default=10)
    parser.add_argument('--single-target-output', action='store_true')
    args = parser.parse_args()
    if args.model_id != MODEL_ID or (args.imgsz_height, args.imgsz_width) != (512, 512):
        parser.error('The current swimmer contract is yolov8n_head_944_512_30e, fixed 512x512')
    if not math.isfinite(args.loop_hz) or args.loop_hz <= 0:
        parser.error('loop-hz must be positive')
    from media_alignment import LatestMediaCapture, emit_frame_result, normalized_targets
    from swimmer_tracking.tracking import TrackingStage
    detector = EngineDetector(args.weights, args.device, (512, 512))
    capture, stage, stream_key, previous_ns = LatestMediaCapture(args.source), None, None, None
    frame_index, last_measured = 0, None
    try:
        while True:
            started = time.monotonic()
            ok, frame = capture.read()
            for skipped in capture.skipped:
                emit_frame_result(skipped, 'not_run', 'swimmer', last_measured_frame_id=last_measured)
            metadata = capture.metadata
            if not ok or not frame_is_current(metadata, time.monotonic_ns()):
                stage, stream_key, previous_ns = None, None, None
                emit('STATUS', {'status': 'stream_unavailable', 'locked': False, 'message': 'WAITING FRESH SHARED FRAME'})
                time.sleep(.1)
                continue
            height, width = frame.shape[:2]
            key = (metadata['stream_epoch'], width, height)
            current_ns = int(metadata['obs_ns'])
            if stage is None or key != stream_key or previous_ns is not None and (current_ns <= previous_ns or current_ns-previous_ns > 500000000):
                stage, stream_key, frame_index, last_measured = TrackingStage(), key, 0, None
            previous_ns = current_ns
            try:
                detections = detector.detect(frame)
                row = stage.update(detections, frame, frame_index)
                frame_index += 1
                target = measured_target(row, width, height, metadata)
                if target:
                    last_measured = metadata['frame_id']
                    targets = normalized_targets([target['bbox_xyxy_px']], [target['conf']], [target['id']], frame)
                    emit_frame_result(metadata, 'detected', 'swimmer', targets, selected_id=str(target['id']), last_measured_frame_id=last_measured)
                    emit('TARGET', target)
                else:
                    state = 'predicted' if row['state'] == 'predicted' else 'no_target'
                    emit_frame_result(metadata, state, 'swimmer', last_measured_frame_id=last_measured)
                    emit('STATUS', {'status': state, 'locked': False, 'message': 'NO CURRENT SWIMMER HEAD'})
            except Exception as error:
                emit_frame_result(metadata, 'error', 'swimmer', last_measured_frame_id=last_measured)
                emit('STATUS', {'status': 'model_error', 'locked': False, 'message': str(error)[:160]})
                raise
            time.sleep(max(0, 1/args.loop_hz - (time.monotonic()-started)))
    finally:
        capture.release()


if __name__ == '__main__':
    main()
