"""Independent monocular visual worker; emits measured image targets only.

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


def target_payload(candidate, width, height, metadata=None, target='swim_cap', model_id='pink_cap_v1'):
    x1, y1, x2, y2 = candidate['bbox']
    x, y = (x1 + x2) / 2, (y1 + y2) / 2
    return {'x': x, 'y': y, 'w': x2 - x1, 'h': y2 - y1,
            'frame_w': width, 'frame_h': height, 'dx': x - width / 2, 'dy': y - height / 2,
            'vx': 0, 'vy': 0, 'conf': candidate['confidence'], 'model_confidence': candidate['confidence'],
            'bbox_xyxy_px': candidate['bbox'], 'locked': True, 'coasting': False,
            'message': target.upper() + ' LOCKED', 'detector': target, 'model_id': model_id,
            'frame_id': (metadata or {}).get('frame_id'), 'obs_ns': (metadata or {}).get('obs_ns')}


def emit(kind, value):
    print(kind + ':' + json.dumps(value, separators=(',', ':'), allow_nan=False), flush=True)


def main(default_target='vessel'):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', default='http://127.0.0.1:8091/stream.mjpg')
    parser.add_argument('--weights', default=str(Path(__file__).resolve().parents[1] / 'models/pink_cap_v1/pink_cap_yolov8n_v1.pt') if default_target == 'swim_cap' else None)
    parser.add_argument('--device', default='0')
    parser.add_argument('--conf', type=float, default=.25)
    parser.add_argument('--loop-hz', type=float, default=10)
    parser.add_argument('--single-target-output', action='store_true')
    parser.add_argument('--target', choices=['swimmer', 'swim_cap', 'vessel'], default=default_target)
    parser.add_argument('--model-id', default='pink_cap_v1' if default_target == 'swim_cap' else None)
    parser.add_argument('--class-name', action='append', dest='class_names')
    parser.add_argument('--imgsz-height', type=int, default=416)
    parser.add_argument('--imgsz-width', type=int, default=768)
    args = parser.parse_args()
    if not args.weights or not Path(args.weights).is_file():
        parser.error('visual model file is missing')
    if not 0 < args.conf <= 1 or not math.isfinite(args.loop_hz) or args.loop_hz <= 0:
        parser.error('conf must be in (0,1] and loop-hz must be positive')
    if not args.model_id or not all(size > 0 and size % 32 == 0 for size in [args.imgsz_height, args.imgsz_width]):
        parser.error('model-id and input dimensions divisible by 32 are required')
    expected_names = args.class_names or (['pink_cap'] if args.target == 'swim_cap' else [args.target])
    from ultralytics import YOLO
    from media_alignment import LatestMediaCapture, emit_frame_result, normalized_targets
    model = YOLO(args.weights, task='detect')
    names_checked = False
    capture = LatestMediaCapture(args.source)
    previous = None
    previous_at = 0
    last_measured = None
    try:
        while True:
            started = time.monotonic()
            ok, frame = capture.read()
            for metadata in capture.skipped:
                emit_frame_result(metadata, 'not_run', args.target, last_measured_frame_id=last_measured)
            if not ok:
                previous = None
                emit('STATUS', {'status': 'stream_unavailable', 'locked': False, 'message': 'CAMERA UNAVAILABLE'})
                time.sleep(.1)
                continue
            metadata = capture.metadata
            height, width = frame.shape[:2]
            try:
                result = model.predict(frame, imgsz=(args.imgsz_height, args.imgsz_width), rect=False, conf=args.conf,
                                       iou=.55, max_det=20, device=args.device, verbose=False)[0]
                if not names_checked:
                    names = list(model.names.values()) if isinstance(model.names, dict) else list(model.names)
                    if names != expected_names:
                        raise ValueError('Model class metadata differs from configured target classes')
                    names_checked = True
                    print(json.dumps({'event': 'ready', 'detector': args.target, 'model_id': args.model_id,
                                      'input_hw': [args.imgsz_height, args.imgsz_width]}), flush=True)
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
                    emit_frame_result(metadata, 'detected', args.target, targets,
                                      last_measured_frame_id=last_measured, selected_index=0)
                    emit('TARGET', target_payload(selected, width, height, metadata, args.target, args.model_id))
                else:
                    previous = None
                    emit_frame_result(metadata, 'no_target', args.target, last_measured_frame_id=last_measured)
                    emit('STATUS', {'status': 'no_target', 'locked': False, 'frame_w': width, 'frame_h': height,
                                    'message': 'CAN NOT FIND ' + args.target.upper()})
            except Exception as error:
                previous = None
                emit_frame_result(metadata, 'error', args.target, last_measured_frame_id=last_measured)
                emit('STATUS', {'status': 'model_error', 'locked': False, 'message': str(error)[:160]})
                if not names_checked:
                    raise
            time.sleep(max(0, 1 / args.loop_hz - (time.monotonic() - started)))
    finally:
        capture.release()


if __name__ == '__main__':
    main()
