"""Independent monocular pink-cap worker; emits measured image targets only.

The stereo producer is a separate sensor adapter. This worker never estimates
distance from a box and never sends motor commands.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time


def overlap(a, b):
    left, top = max(a[0], b[0]), max(a[1], b[1])
    right, bottom = min(a[2], b[2]), min(a[3], b[3])
    intersection = max(0, right - left) * max(0, bottom - top)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - intersection
    return intersection / union if union > 0 else 0


def select_measured(candidates, previous=None):
    """Associate a current measured candidate; no coasting or predicted boxes."""
    valid = [item for item in candidates if len(item.get('bbox', [])) == 4
             and all(math.isfinite(v) for v in item['bbox'])
             and math.isfinite(item.get('confidence', float('nan')))
             and 0 <= item['confidence'] <= 1
             and item['bbox'][2] > item['bbox'][0] and item['bbox'][3] > item['bbox'][1]]
    if not valid:
        return None
    matched = [item for item in valid if previous and overlap(item['bbox'], previous) >= .1]
    return max(matched, key=lambda item: (overlap(item['bbox'], previous), item['confidence'])) if matched else max(valid, key=lambda item: item['confidence'])


def target_payload(candidate, width, height, metadata=None):
    x1, y1, x2, y2 = candidate['bbox']
    x, y = (x1 + x2) / 2, (y1 + y2) / 2
    return {'x': x, 'y': y, 'w': x2 - x1, 'h': y2 - y1,
            'frame_w': width, 'frame_h': height, 'dx': x - width / 2, 'dy': y - height / 2,
            'vx': 0, 'vy': 0, 'conf': candidate['confidence'], 'model_confidence': candidate['confidence'],
            'bbox_xyxy_px': candidate['bbox'], 'locked': True, 'coasting': False,
            'message': 'SWIM CAP LOCKED', 'detector': 'pink_cap', 'model_id': 'pink_cap_v1',
            'frame_id': (metadata or {}).get('frame_id'), 'obs_ns': (metadata or {}).get('obs_ns')}


def emit(kind, value):
    print(kind + ':' + json.dumps(value, separators=(',', ':'), allow_nan=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', default='http://127.0.0.1:8091/stream.mjpg')
    parser.add_argument('--weights', default=str(Path(__file__).resolve().parents[1] / 'models/pink_cap_v1/pink_cap_yolov8n_v1.pt'))
    parser.add_argument('--device', default='0')
    parser.add_argument('--conf', type=float, default=.25)
    parser.add_argument('--loop-hz', type=float, default=10)
    parser.add_argument('--single-target-output', action='store_true')
    args = parser.parse_args()
    if not Path(args.weights).is_file():
        parser.error('pink-cap checkpoint is missing')
    if not 0 < args.conf <= 1 or not math.isfinite(args.loop_hz) or args.loop_hz <= 0:
        parser.error('conf must be in (0,1] and loop-hz must be positive')
    from ultralytics import YOLO
    from media_alignment import LatestMediaCapture, emit_frame_result, normalized_targets
    model = YOLO(args.weights)
    names = list(model.names.values()) if isinstance(model.names, dict) else list(model.names)
    if names != ['pink_cap']:
        raise ValueError('Expected the delivered single-class pink_cap model')
    capture = LatestMediaCapture(args.source)
    previous = None
    previous_at = 0
    last_measured = None
    print(json.dumps({'event': 'ready', 'detector': 'swim_cap', 'model_id': 'pink_cap_v1', 'input_hw': [416, 768]}), flush=True)
    try:
        while True:
            started = time.monotonic()
            ok, frame = capture.read()
            for metadata in capture.skipped:
                emit_frame_result(metadata, 'not_run', 'swim_cap', last_measured_frame_id=last_measured)
            if not ok:
                previous = None
                emit('STATUS', {'status': 'stream_unavailable', 'locked': False, 'message': 'SWIM CAP CAMERA UNAVAILABLE'})
                time.sleep(.1)
                continue
            metadata = capture.metadata
            height, width = frame.shape[:2]
            try:
                result = model.predict(frame, imgsz=(416, 768), rect=False, conf=args.conf,
                                       iou=.55, max_det=20, device=args.device, verbose=False)[0]
                candidates = []
                if result.boxes is not None:
                    boxes = result.boxes.cpu()
                    for box, score, cls in zip(boxes.xyxy.tolist(), boxes.conf.tolist(), boxes.cls.tolist()):
                        if int(cls) == 0:
                            candidates.append({'bbox': box, 'confidence': float(score)})
                selected = select_measured(candidates, previous if started - previous_at < .75 else None)
                if selected:
                    previous, previous_at = selected['bbox'], started
                    targets = normalized_targets([selected['bbox']], [selected['confidence']], [None], frame)
                    last_measured = (metadata or {}).get('frame_id')
                    emit_frame_result(metadata, 'detected', 'swim_cap', targets,
                                      last_measured_frame_id=last_measured, selected_index=0)
                    emit('TARGET', target_payload(selected, width, height, metadata))
                else:
                    previous = None
                    emit_frame_result(metadata, 'no_target', 'swim_cap', last_measured_frame_id=last_measured)
                    emit('STATUS', {'status': 'no_target', 'locked': False, 'frame_w': width, 'frame_h': height,
                                    'message': 'CAN NOT FIND SWIM CAP'})
            except Exception as error:
                previous = None
                emit_frame_result(metadata, 'error', 'swim_cap', last_measured_frame_id=last_measured)
                emit('STATUS', {'status': 'model_error', 'locked': False, 'message': str(error)[:160]})
            time.sleep(max(0, 1 / args.loop_hz - (time.monotonic() - started)))
    finally:
        capture.release()


if __name__ == '__main__':
    main()
