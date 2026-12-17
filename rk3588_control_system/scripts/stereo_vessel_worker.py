#!/usr/bin/env python3
"""Measure the selected visual target in a single synchronized, calibrated stereo pair."""
import argparse
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue, SimpleQueue
import sys
from threading import Event, Thread
import time
from uuid import uuid4

import cv2
import numpy as np

from stereo_depth_probe import DEFAULT_DEVICE, EYE_SIZE, StereoProbe
from stereo_depth_probe import open_camera
from stereo_recording_source import StereoRecordingSource
from stereo_preview_continuity import PreviewContinuity
from stereo_worker_overlay import preview_marker
from stereo_vessel_crop import (TRACK_CROP_CONFIDENCE, WEAK_VESSEL_CONFIDENCE,
                               detect_vessel_frame, recent_vessel_anchor)


protocol_out = sys.stdout
VESSEL_MIN_CONFIDENCE = 0.60
# Leave headroom under the 96 KiB preview API limit.
PREVIEW_MAX_BYTES = 80 * 1024
PREVIEW_SIZES = (
    (1600, 450, 67),
    (1280, 360, 78),
    (960, 270, 64),
    (640, 180, 52),
    (480, 135, 40),
    (320, 90, 35),
)


def publish_preview(pair, destination, captured_at_ms, outline=None, confidence=None, target='vessel', epoch=None, annotation=None):
    # Keep the latest synchronized pair, stamped with the V4L2 capture time.
    captured_at_ns = round(captured_at_ms * 1_000_000)
    marker = preview_marker(outline, confidence, captured_at_ns, epoch, target, annotation)
    for width, height, quality in PREVIEW_SIZES:
        # Use linear sampling for the largest non-integer reduction to keep preview work bounded.
        interpolation = cv2.INTER_LINEAR if width >= 1600 else cv2.INTER_AREA
        thumbnail = cv2.resize(pair, (width, height), interpolation=interpolation)
        success, jpeg = cv2.imencode('.jpg', thumbnail, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if success and jpeg.nbytes + len(marker) <= PREVIEW_MAX_BYTES:
            temporary = destination.with_suffix('.tmp')
            data = jpeg.tobytes()
            temporary.write_bytes(data[:2] + marker + data[2:] if marker else data)
            os.utime(temporary, ns=(captured_at_ns, captured_at_ns))
            temporary.replace(destination)
            return


def replace_pending(queue, value):
    try:
        queue.get_nowait()
    except Empty:
        pass
    queue.put_nowait(value)


class PreviewPublisher:
    """Encode the latest frame independently of stereo depth computation."""
    def __init__(self, destination):
        self.destination = destination
        self.pending = Queue(maxsize=1)
        self.stop = Event()
        self.thread = Thread(target=self.write_frames, daemon=True)
        self.thread.start()

    def submit(self, pair, captured_at, outline, confidence, target, epoch, annotation=None):
        replace_pending(self.pending, (pair, captured_at, outline, confidence, target, epoch, annotation))

    def write_frames(self):
        previous_error = None
        while not self.stop.is_set():
            try:
                pair, captured_at, outline, confidence, target, epoch, annotation = self.pending.get(timeout=.15)
            except Empty:
                continue
            try:
                publish_preview(pair, self.destination, captured_at, outline, confidence, target, epoch, annotation)
                previous_error = None
            except (OSError, cv2.error) as error:
                if str(error) != previous_error:
                    previous_error = str(error)
                    print(f'Stereo preview write failed: {error}', file=sys.stderr, flush=True)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)


def raw_box_outline(box, maps):
    # Sample the four edges in the rectified frame, then look up the raw fisheye pixels.
    x1, y1, x2, y2 = box
    h, w = maps[0].shape
    x = np.linspace(x1, x2, 12)
    y = np.linspace(y1, y2, 12)
    cols = np.rint(np.r_[x, np.full_like(y, x2), x[::-1], np.full_like(y, x1)]).astype(int).clip(0, w - 1)
    rows = np.rint(np.r_[np.full_like(x, y1), y, np.full_like(x, y2), y[::-1]]).astype(int).clip(0, h - 1)
    return np.column_stack((maps[0][rows, cols], maps[1][rows, cols]))


def interior_region(box, height, width):
    x1, y1, x2, y2 = box
    inset_x, inset_y = (x2 - x1) * 0.12, (y2 - y1) * 0.12
    left, top = max(0, math.ceil(x1 + inset_x)), max(0, math.ceil(y1 + inset_y))
    right, bottom = min(width, math.floor(x2 - inset_x)), min(height, math.floor(y2 - inset_y))
    if right - left < 4 or bottom - top < 4 or (right - left) * (bottom - top) < 80:
        return None
    return np.mgrid[top:bottom, left:right]


def _target_candidate(row, width, height, min_conf):
    x1, y1, x2, y2, confidence, category = map(float, row)
    if not all(map(math.isfinite, (x1, y1, x2, y2, confidence, category))) or category != 0:
        return None
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height and min_conf <= confidence <= 1):
        return None
    return [x1, y1, x2, y2], confidence


def select_best_target(rows, width, height, min_conf=VESSEL_MIN_CONFIDENCE):
    best = None
    for row in rows:
        candidate = _target_candidate(row, width, height, min_conf)
        if candidate is not None and (best is None or candidate[1] > best[1]):
            best = candidate
    return best


def emit(data):
    print(json.dumps(data, separators=(',', ':'), allow_nan=False), file=protocol_out, flush=True)


def task_fields(task):
    return {key: task[key] for key in ('request_id', 'generation', 'target_type', 'model_id')}


def ack(task, state, reason=None):
    emit({'type': 'ack', **task_fields(task), 'state': state, 'reason': reason})


def load_vessel(task):
    model = task.get('model') or {}
    if (task.get('target_type') != 'vessel' or task.get('model_id') != 'vessel'
            or model.get('available') is not True or model.get('format') != 'engine'
            or Path(model.get('path') or '.').suffix != '.engine'
            or model.get('classNames') != ['vessel'] or model.get('inputSize') != [640, 640]
            or not Path(model.get('path') or '.').is_file()):
        return None
    from ultralytics import YOLO
    return YOLO(model['path'], task='detect')


def predict_vessel(model, image, min_conf=VESSEL_MIN_CONFIDENCE):
    return model.predict(image, imgsz=(640, 640), rect=False,
                         conf=min_conf, iou=.55,
                         device='0', max_det=3, verbose=False)[0]


def predict_vessel_detection(model, image, anchor, prefer_crop, tracker, stamp):
    strong = []
    def candidates(frame, threshold):
        result = predict_vessel(model, frame, min_conf=threshold)
        rows = result.boxes.data.cpu().tolist() if result.boxes is not None else []
        height, width = frame.shape[:2]
        return [candidate for row in rows
                if (candidate := _target_candidate(row, width, height, threshold)) is not None]

    def full(frame):
        rows = candidates(frame, WEAK_VESSEL_CONFIDENCE)
        strong.extend(hit for hit in rows if hit[1] >= VESSEL_MIN_CONFIDENCE)
        return rows

    # Keep all full-frame candidates for association. A crop must be confirmed
    # on this frame and is not a substitute for an ambiguous full-frame lock.
    hit, local = detect_vessel_frame(image, full,
        lambda frame: candidates(frame, TRACK_CROP_CONFIDENCE),
        VESSEL_MIN_CONFIDENCE, anchor=anchor, prefer_crop=prefer_crop)
    measured = tracker.update(strong or ([hit] if hit is not None else []), image, stamp)
    return measured, local

def load_face(task):
    from face_track import UltraFaceDetector

    model = task.get('model') or {}
    if (task.get('model_id') != 'ultraface_slim_320'
            or model.get('available') is not True or model.get('format') not in ('onnx', 'engine')
            or Path(model.get('path') or '.').suffix != '.' + model['format']
            or model.get('classNames') != ['face'] or model.get('inputSize') != [240, 320]
            or not Path(model.get('path') or '.').is_file()):
        return None
    if model['format'] == 'engine':
        from stereo_face_engine import make_face_detector
        return make_face_detector(model['path'])
    return UltraFaceDetector(Path(model['path']), 320, 240, 0.65, 0.3)


def load_target(task):
    """One worker owns the selected detector and all association state."""
    spec = task.get('model') or {}
    target = task.get('target_type')
    if not spec.get('available') or spec.get('modelId') != task.get('model_id'):
        return None, None
    if target == 'face':
        model = load_face(task)
        if model is None:
            return None, None
        from stereo_single_track import FACE_MIN_CONF, SingleTargetTrack
        model.warmup()
        return model, SingleTargetTrack(FACE_MIN_CONF)
    if target in ('swimmer', 'swim_cap'):
        if spec.get('format') != 'engine':
            return None, None
        from stereo_visual_targets import StereoVisualTarget
        model = StereoVisualTarget(task)
        model.warmup()
        return model, None
    if target == 'vessel':
        from stereo_vessel_tracker import VesselTracker
        from verify_visual_engine import verify_engine_backend
        model = load_vessel(task)
        if model is None:
            return None, None
        predict_vessel(model, np.zeros((640, 640, 3), dtype=np.uint8))
        if model.names != {0: 'vessel'}:
            raise RuntimeError('Expected a single vessel detection class')
        verify_engine_backend(model.predictor.model, (640, 640), spec.get('inputDtype'),
                              output_dtype=spec.get('outputDtype'), class_count=1)
        return model, VesselTracker()
    return None, None


def detect_target(target, model, tracker, image, stamp, sequence, measured_anchor):
    """Infer upright, then restore the exact rectified pixel frame used for disparity."""
    upright = cv2.rotate(image, cv2.ROTATE_180)
    local = ambiguous = False
    if target == 'face':
        boxes, scores, _ = model.detect(upright)
        hit = tracker.update(zip(boxes, scores, strict=True), upright, stamp)
        ambiguous = tracker.ambiguous
    elif target == 'vessel':
        anchor = recent_vessel_anchor(measured_anchor, stamp)
        if anchor is not None and tracker.predicted_box is not None:
            anchor = tracker.predicted_box, anchor[1]
        hit, local = predict_vessel_detection(model, upright, anchor, sequence % 4 != 0, tracker, stamp)
    else:
        hit = model.detect(upright, stamp)
        ambiguous = getattr(model, 'ambiguous', False) is True
    if hit is None:
        return None, None, local, ambiguous
    (x1, y1, x2, y2), score = hit
    h, w = image.shape[:2]
    if not (0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h and 0 <= score <= 1):
        return None, None, local, ambiguous
    return ([w - x2, h - y2, w - x1, h - y1], score), hit, local, ambiguous


def read_tasks(queue):
    for line in sys.stdin:
        try:
            task = json.loads(line)
            if task.get('type') == 'task':
                queue.put(task)
        except (ValueError, AttributeError) as error:
            print(f'Stereo task input rejected: {error}', file=sys.stderr, flush=True)
    queue.put(None)


def frame_time(camera):
    captured_at_mono = camera.get(cv2.CAP_PROP_POS_MSEC)
    age_ms = time.monotonic_ns() / 1_000_000 - captured_at_mono
    if not 0 <= age_ms <= 500:
        return None
    return time.time_ns() / 1_000_000 - age_ms, captured_at_mono


class LatestStereoFrame:
    def __init__(self, device, recording_source=None):
        self.device = device
        self.recording_source = recording_source
        self.frames = Queue(maxsize=1)
        self.stop = Event()
        self.thread = Thread(target=self.capture, daemon=True)
        self.thread.start()

    def publish(self, value):
        replace_pending(self.frames, value)

    def capture(self):
        camera = None
        try:
            camera = open_camera(self.device)
            last_fresh = time.monotonic()
            next_decode = 0
            while not self.stop.is_set():
                if not camera.grab():
                    raise RuntimeError('Stereo capture failed')
                timing = frame_time(camera)
                now = time.monotonic()
                if timing is None:
                    if now - last_fresh >= 2:
                        timestamp = camera.get(cv2.CAP_PROP_POS_MSEC)
                        age_ms = time.monotonic_ns() / 1_000_000 - timestamp
                        raise RuntimeError(f'Stereo camera timestamp is stale (age_ms={age_ms:.1f})')
                    continue
                last_fresh = now
                if now < next_decode:
                    continue
                next_decode = now + 0.05
                ok, pair = camera.retrieve()
                if not ok or pair.shape[:2] != (EYE_SIZE[1], EYE_SIZE[0] * 2):
                    raise RuntimeError('Expected a 2560×720 stereo frame')
                if self.recording_source is not None:
                    self.recording_source.publish(pair, round(timing[1]*1e6))
                self.publish((pair, *timing))
        except Exception as error:
            self.publish(error)
        finally:
            if camera is not None:
                camera.release()

    def read(self):
        try:
            value = self.frames.get(timeout=3)
        except Empty as error:
            raise RuntimeError('Stereo camera timed out') from error
        if isinstance(value, Exception):
            raise value
        return value

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)


def build_observation(task, frame_id, captured_at, frame, detection, xyz):
    height, width = frame.shape[:2]
    box, confidence = detection if detection is not None else (None, None)
    if box is None:
        xyz = None
    observation = {'type': 'observation', **task_fields(task), 'frame_id': frame_id, 'captured_at_ms': captured_at,
                   'status': 'detected' if box is not None else 'no_target', 'model_confidence': confidence,
                   'image': {'width': width, 'height': height, 'bbox_xyxy_px': box},
                   'depth_valid': xyz is not None, 'xyz_camera_m': xyz}
    return observation


def correct_vessel_depth(xyz, focal_baseline):
    if xyz is None:
        return None
    # Measured on this rig at 1.18 m and 1.85 m, at the 480 px matching width.
    disparity_offset_px = 26.04459
    denominator = 1 - disparity_offset_px * xyz[2] / focal_baseline
    if not denominator > 0:
        return None
    corrected = [value / denominator for value in xyz]
    if not 0.25 <= math.hypot(*corrected) <= 5.0:
        return None
    return corrected


def open_experiment_log(args):
    if not args.record_experiment:
        return None
    try:
        from experiment_logger.logger_config import load_logger_config
        from stereo_experiment_log import StereoExperimentLog
        return StereoExperimentLog(load_logger_config(), args.calibration)
    except (ImportError, OSError, KeyError, ValueError, TypeError) as error:
        print(f'Stereo experiment logging unavailable: {error}', file=sys.stderr, flush=True)
        return None


def close_capture(camera):
    if camera is not None:
        camera.close()
        if camera.thread.is_alive():
            raise RuntimeError('Previous stereo capture thread did not stop')


def run(args, recording_source=None):
    probe = StereoProbe(args.calibration)
    depth_probe = StereoProbe(args.calibration, work_size=(480, 270))
    tasks = SimpleQueue()
    Thread(target=read_tasks, args=(tasks,), daemon=True).start()
    camera = None
    preview_maps = cv2.convertMaps(*probe.left_maps, cv2.CV_32FC1)
    experiment_log = open_experiment_log(args)
    epoch, sequence, previous_time, next_frame_at = str(uuid4()), 0, 0, 0
    preview = PreviewPublisher(args.preview) if args.preview else None
    preview_track = PreviewContinuity(*probe.work_size)
    measured_vessel_anchor = None
    task, model, tracker, ready = {}, None, None, False
    try:
        while True:
            pending = task
            try:
                while True:
                    pending = tasks.get_nowait()
                    if pending is None:
                        return
            except Empty:
                pass
            if pending is not task:
                task, model, tracker, ready = pending, None, None, False
                # Release reference cycles from the previous predictor before allocating another.
                if 'torch' in sys.modules:
                    import gc
                    gc.collect()
                    sys.modules['torch'].cuda.empty_cache()
                preview_track.reset()
                measured_vessel_anchor = None
                if task.get('target_type') is not None:
                    ack(task, 'loading')
                    target = task['target_type']
                    pause = (task.get('model') or {}).get('format') == 'engine'
                    if pause and camera is not None and not (recording_source and recording_source.requested()):
                        close_capture(camera)
                        camera = None
                    try:
                        model, tracker = load_target(task)
                        if model is None:
                            ack(task, 'error', 'model_not_configured' if target in
                                ('vessel', 'face', 'swimmer', 'swim_cap') else 'target_not_supported')
                    except Exception as error:
                        model = tracker = None
                        print(f'Stereo {target} model load error: {error}', file=sys.stderr, flush=True)
                        ack(task, 'error', 'model_load_failed')
                    # Drain any selection made during warm-up before publishing a frame.
                    continue

            # 01 also serves full-size pairs to the local recorder and to the
            # manual coordinate viewer. Neither consumer requests control data.
            measuring = model is not None or (experiment_log and experiment_log.active)
            if not measuring and not (recording_source and recording_source.requested()):
                close_capture(camera)
                camera = None
                time.sleep(.10)
                continue
            if camera is None:
                camera = LatestStereoFrame(args.device, recording_source)
            pair, captured_at, capture_mono = camera.read()
            if not measuring:
                continue
            received = time.monotonic()
            if received < next_frame_at:
                continue
            next_frame_at = received + 0.09
            if captured_at <= previous_time:
                continue
            previous_time = captured_at
            sequence += 1
            frame_id = f'{epoch}/{sequence}'
            observation = None
            target_fresh = None
            center_xyz, center_fresh = None, False
            detection_status = 'waiting_for_result' if task.get('target_type') else 'idle'
            try:
                image = detection = None
                ambiguous = False
                locally_confirmed = False
                upright_detection = None
                target = task.get('target_type')
                if model is not None and captured_at >= task['requested_at_ms']:
                    try:
                        image = probe.rectify_left(pair)
                        detection, upright_detection, locally_confirmed, ambiguous = detect_target(
                            target, model, tracker, image, captured_at, sequence, measured_vessel_anchor)
                        if not ready:
                            ack(task, 'ready')
                            ready = True
                    except Exception as error:
                        print(f'Stereo {target} inference failed: {error}', file=sys.stderr, flush=True)
                        ack(task, 'error', 'model_inference_failed')
                        image = detection = model = None
                        detection_status = 'inference_failed'

                left_disparity, right_disparity = depth_probe.disparities(pair)
                center_xyz = depth_probe.measure_disparities(left_disparity, right_disparity)
                distance = None
                if detection is not None:
                    depth_width, depth_height = depth_probe.work_size
                    scale = (depth_width / image.shape[1], depth_height / image.shape[0])
                    box = [v * scale[i % 2] for i, v in enumerate(detection[0])]
                    region = interior_region(box, depth_height, depth_width)
                    if region is not None:
                        distance = depth_probe.measure_disparities(left_disparity, right_disparity, region)
                        if target == 'vessel':
                            distance = correct_vessel_depth(distance, depth_probe.focal * depth_probe.baseline)
                # Only display or publish the crop fallback when the same frame also has valid stereo depth.
                if locally_confirmed and distance is None:
                    detection = None

                track_id = getattr(tracker if tracker is not None else model, 'track_id', None)
                if preview:
                    outline = confidence = annotation = None
                    if image is not None and time.monotonic_ns() / 1_000_000 - capture_mono <= 500:
                        try:
                            # Display estimates must never enter detection, stereo ranging or control.
                            measured = dict(xyxy=detection[0], confidence=detection[1]) if detection is not None else None
                            annotation = preview_track.update(measured, capture_mono, track_id, ambiguous)
                            if annotation is not None:
                                confidence = annotation['confidence']
                                outline = raw_box_outline(annotation['xyxy'], preview_maps)
                        except (cv2.error, ValueError, ArithmeticError):
                            preview_track.reset()
                            outline = confidence = annotation = None
                    else:
                        preview_track.reset()
                    preview.submit(pair, captured_at, outline, confidence, target,
                                   (task.get('request_id'), task.get('generation')), annotation)

                center_fresh = time.monotonic_ns() / 1_000_000 - capture_mono <= 500
                if center_fresh:
                    emit({'type': 'depth_probe', 'captured_at_ms': captured_at, 'xyz_camera_m': center_xyz})
                if image is None:
                    continue
                observation = build_observation(task, frame_id, captured_at, image, detection, distance)
                target_fresh = time.monotonic_ns() / 1_000_000 - capture_mono <= 500
                if detection is not None and track_id is not None:
                    observation['track_id'] = str(track_id)
                if ambiguous:
                    observation['selection_reason'] = 'ambiguous'
                if target_fresh:
                    if target == 'vessel' and upright_detection is not None and distance is not None:
                        measured_vessel_anchor = (captured_at, upright_detection)
                    emit(observation)
                detection_status = observation['status'] if target_fresh else 'stale_result'
            finally:
                if experiment_log and experiment_log.active:
                    experiment_log.submit(pair, {
                        'stream_epoch': epoch,
                        'frame_seq': sequence,
                        'frame_id': frame_id,
                        'capture_mono_ns': str(round(capture_mono * 1_000_000)),
                        'captured_at_board_ms': captured_at,
                        'center_xyz_camera_m': center_xyz,
                        'center_fresh': center_fresh,
                        'detection_status': detection_status,
                        'task_request_id': task.get('request_id'),
                        'target_type': task.get('target_type'),
                        'model_id': task.get('model_id'),
                        'target_fresh': target_fresh,
                        'observation': observation,
                    })
    finally:
        close_capture(camera)
        if preview:
            preview.close()
        if experiment_log:
            experiment_log.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', required=True, help='Measured left/right optical calibration (.npz)')
    parser.add_argument('--device', default=DEFAULT_DEVICE)
    parser.add_argument('--preview', type=Path, help='Private latest stereo preview JPEG')
    parser.add_argument('--record-experiment', action='store_true', help='Save stereo pairs in active experiment journals')
    args = parser.parse_args()
    # Keep native CUDA/TensorRT diagnostics on stderr and the protocol on its own descriptor.
    protocol_out = os.fdopen(os.dup(sys.stdout.fileno()), 'w', buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    cv2.setNumThreads(2)
    try:
        port = int(os.environ.get('MANTA_STEREO_RECORDING_PORT', '8098'))
    except ValueError:
        port = 0
        print('Invalid MANTA_STEREO_RECORDING_PORT', file=sys.stderr, flush=True)
    if 0 < port < 65536:
        try:
            source = StereoRecordingSource(port)
        except OSError as error:
            print(f'Stereo recording source unavailable: {error}', file=sys.stderr, flush=True)
        else:
            with source:
                run(args, source)
            sys.exit(0)
    run(args)
