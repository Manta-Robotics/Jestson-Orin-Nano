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
from stereo_existence import ExistenceFilter, log_config
from stereo_worker_overlay import preview_marker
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


class VesselEyeSelector:
    """One detector eye per rig. Use capture time in ns, never a UI poll counter."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.other = False
        self.misses = self.until = 0

    def select(self, stamp):
        if self.misses < 2 or stamp < self.until:
            return False
        self.other = not self.other
        self.until = stamp + 500_000_000
        self.misses = 0
        return True

    def record(self, status):
        if status == 'detected':
            self.misses = 0
        elif status == 'no_target':
            self.misses = min(2, self.misses + 1)


def left_from_right_roi(detection, left, right, size, limit):
    """01 only. A rectified right pixel u corresponds to u - dR in the left eye."""
    if detection is None or left is None or right is None or left.shape != right.shape:
        return None
    box, score = detection
    width, height = size
    dh,dw = right.shape
    sx,sy = dw/width, dh/height
    region = interior_region([v*(sx if i%2==0 else sy) for i,v in enumerate(box)],dh,dw)
    if region is None:
        return None
    rows,cols = region
    d = -right[rows,cols]
    # SGBM marks unmatched right pixels with -num_disparities. Exclude them.
    good = np.isfinite(d) & (d>.5) & (d<limit-1) & (cols+d<dw-.5)
    if good.sum()<80:
        return None
    d = d[good]
    ref = left[rows[good], np.rint(cols[good]+d).astype(int)]
    consistent = np.isfinite(ref) & (ref>0) & (np.abs(ref-d)<=dw/640.)
    d = d[consistent]
    required = max(80, math.ceil(.65*len(d)))
    if len(d)<required:
        return None
    med = float(np.median(d))
    if np.count_nonzero(np.abs(d-med)<=max(1.,.08*med))<required:
        # A near oblique hull has a disparity gradient. Fit only within the
        # matched ROI. This gate associates the box, never supplies metric depth.
        if (dh,dw) != (270,480) or limit != 64 or not .60 <= score <= 1:
            return None
        u,v = cols[good][consistent], rows[good][consistent]
        span = float(np.ptp(cols))
        if span < 30:
            return None
        band = (u-cols.min())*8//cols.shape[1]
        center = (cols.min()+cols.max())*.5
        # Allow inclination along both axes. Limit the influence of occlusions
        # on the fit, but count every reciprocal point in the support test.
        A = np.column_stack((u-center, v-(rows.min()+rows.max())*.5, np.ones(len(d))))
        try:
            params, _, rank, _ = np.linalg.lstsq(A,d,rcond=None)
            if rank != 3:
                return None
            for _ in range(3):
                weights = np.sqrt(2. / np.maximum(2., np.abs(A@params-d)))
                params = np.linalg.lstsq(A*weights[:,None],d*weights,rcond=None)[0]
        except np.linalg.LinAlgError:
            return None
        du,dv,mid = map(float,params)
        if not (abs(du) <= .30 and abs(dv) <= .55 and 31 < mid < limit-1
                and abs(mid-med) <= .15*med):
            return None
        fit = A@params
        support = (fit > 0) & (np.abs(d-fit) <= .08*fit)
        # Reject a fitted midpoint between distinct depth layers.
        central = support & (np.abs(d-mid) <= 2.) & (np.abs(u-center) <= .22*span)
        if (np.count_nonzero(central) < 8 or np.count_nonzero(support) < required
                or np.ptp(u[support]) < .70*span
                or np.ptp(v[support]) < .35*np.ptp(rows)
                or np.count_nonzero(np.bincount(band[support]) >= 6) < 6
                or not np.any(support & (np.abs(u-center) <= .12*span))):
            return None
        med = mid
    x,y,r,b = box
    dx = med/sx
    if not 0<=x+dx<r+dx<=width:
        return None
    return ([x+dx,y,r+dx,b],score)


def predict_vessel_detection(model, image, tracker, stamp):
    # Keep all strong candidates for association. No second crop pass.
    result = predict_vessel(model, image)
    rows = result.boxes.data.cpu().tolist() if result.boxes is not None else []
    height,width = image.shape[:2]
    candidates = [hit for row in rows if
                  (hit := _target_candidate(row,width,height,VESSEL_MIN_CONFIDENCE)) is not None]
    return tracker.update(candidates,image,stamp), False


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
        hit, local = predict_vessel_detection(model, upright, tracker, stamp)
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
    # Vessel packets use the same integer capture milliseconds as cameras 02/03.
    # Keep the precise source stamp for tracking, recording and other targets.
    if task.get('target_type') == 'vessel':
        captured_at = math.floor(captured_at)
    observation = {'type': 'observation', **task_fields(task), 'frame_id': frame_id, 'captured_at_ms': captured_at,
                   'status': 'detected' if box is not None else 'no_target', 'model_confidence': confidence,
                   'image': {'width': width, 'height': height, 'bbox_xyxy_px': box},
                   'depth_valid': xyz is not None, 'xyz_camera_m': xyz}
    return observation


def vessel_patch_peak(a, b, x, y, rx, ry, shift):
    """One-way subpixel peak, with an explicit ambiguity and contrast check."""
    x, y = int(round(x)), int(round(y))
    x0, x1 = max(rx, x+shift-32), min(b.shape[1]-rx-1, x+shift+32)
    y0, y1 = max(ry, y-5), min(len(b)-ry-1, y+5)
    if (min(x-rx, y-ry, a.shape[1]-1-x-rx, len(a)-1-y-ry) < 0
            or x0+3 > x1 or y0+3 > y1):
        return None
    patch = a[y-ry:y+ry+1, x-rx:x+rx+1]
    if np.ptp(patch) < 12:
        return None
    scores = cv2.matchTemplate(b[y0-ry:y1+ry+1, x0-rx:x1+rx+1], patch, cv2.TM_CCOEFF_NORMED)
    _, peak, _, (i,j) = cv2.minMaxLoc(scores)
    if not (peak > .90 and 0 < i < x1-x0 and 0 < j < y1-y0):
        return None
    def offset(lo, hi):
        return .5*(float(hi)-float(lo))/max(1e-6, 2*peak-float(lo)-float(hi))
    u = x0+i+offset(scores[j,i-1],scores[j,i+1])
    v = y0+j+offset(scores[j-1,i],scores[j+1,i])
    scores[max(0,j-4):j+5,max(0,i-5):i+6] = -1
    return (u,v) if peak-float(scores.max()) > .05 else None


def refine_vessel_patch(probe, pair, region, raw, point, *, deadline_ns=None):
    """Refine only a valid, distant, small-ROI measurement in the same pair."""
    if (point is None or pair is None or pair.shape != (720,2560,3)
            or probe.work_size != (480,270) or probe.num_disparities != 64
            or math.hypot(*point) < 2.):
        return point
    y,x = region
    if (x.ndim != 2 or not 6 <= x.shape[0] < 12 or not 12 <= x.shape[1] <= 48
            or (deadline_ns is not None and time.monotonic_ns()+20_000_000 >= deadline_ns)):
        return point
    top, end = max(0, int(y.min())-30), min(270, int(y.max())+31)
    a,b = [cv2.remap(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), maps[0][top:end],
                     maps[1][top:end], cv2.INTER_LINEAR)
           for im,maps in zip(np.hsplit(pair,2), (probe.left_maps,probe.right_maps))]
    cx,cy = round(float(x.mean())), round(float(y.mean()))-top
    fb = probe.focal*probe.baseline
    original = fb/raw[2]
    # NCC measures rectified disparity. Convert to the original camera ray
    # before comparing with the calibrated depth of the SGBM estimate.
    factor = float((np.asarray(raw) @ probe.rotation.T)[2]/raw[2])
    checks = []
    for scale in (.8, 1., 1.15):
        rx,ry = round((x.shape[1]-1)*scale*.5),round((x.shape[0]-1)*scale*.5)
        hit = vessel_patch_peak(a,b,cx,cy,rx,ry,-32)
        if hit is None or abs(hit[1]-cy) >= .75:
            continue
        rev = vessel_patch_peak(b,a,*hit,rx,ry,32)
        if rev is None or math.hypot(rev[0]-cx,rev[1]-cy) >= .75:
            continue
        checks.append(.5*(cx-hit[0]+rev[0]-round(hit[0]))*factor)
    if len(checks) < 2 or np.ptp(checks) > .75:
        return point
    # The three windows overlap. Treat their median as a single observation.
    # Preserve SGBM when it already agrees to a quarter pixel, or when the
    # independent estimators disagree by more than one pixel. All left/right
    # checks stay at 0.75 px. Larger disagreements need three consistent scales.
    delta = float(np.median(checks))-original
    if (not .25 < abs(delta) <= 1. or
            (abs(delta) > .75 and (len(checks) != 3 or np.ptp(checks) > .25))):
        return point
    # A disparity error changes depth in proportion to Z squared. Above 3 m
    # reduce the correction accordingly and reject large metric changes.
    fused = original + delta*min(1., (3./point[2])**2)
    if (abs(fused-original) > .75 or not .5 < fused < 63
            or (deadline_ns is not None and time.monotonic_ns() >= deadline_ns)):
        return point
    refined = correct_vessel_depth([z*original/fused for z in raw], fb)
    return refined if refined is not None and math.dist(point, refined) <= .45 else point


def measure_vessel_region(probe, left, right, region, pair=None, *, deadline_ns=None):
    """Preserve the full-region result, including a rejected calibrated range."""
    if region is None:
        return None
    raw = probe.measure_disparities(left, right, region)
    fb = probe.focal * probe.baseline
    if raw is not None:
        point = correct_vessel_depth(raw, fb)
        return refine_vessel_patch(probe, pair, region, raw, point, deadline_ns=deadline_ns)
    if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
        return None
    point = vessel_grid_depth(probe, left, right, region, pair, deadline_ns=deadline_ns)
    return point if deadline_ns is None or time.monotonic_ns() < deadline_ns else None


def vessel_grid_depth(probe, left, right, region, pair, *, deadline_ns=None):
    """01 uses rectified coordinates. Require support across the visible hull in this pair."""
    y, x = region
    h, w = x.shape
    if h < 12 or w < 30 or left.shape != right.shape or left.shape != (270, 480):
        return None
    d = left[y, x]
    finite = np.isfinite(d)
    rx = np.rint(x - np.where(finite, d, 0.)).astype(int)
    back = right[y, np.clip(rx, 0, left.shape[1]-1)]
    lr = (finite & (rx >= 0) & (rx < left.shape[1]) & (d > .5)
          & (back < 0) & (back > -probe.num_disparities)
          & (np.abs(d + back) <= left.shape[1]/640.))
    count = int(lr.sum())
    # Do not reinterpret a clipped near surface as the background behind it.
    clipped = lr & (d >= probe.num_disparities - 1)
    if count < 80:
        return None
    if clipped.sum() >= .05*count:
        clean = lr & ~clipped
        if deadline_ns is not None and time.monotonic_ns()+50_000_000 >= deadline_ns:
            return None
        wide = retry_vessel_disparity(probe, pair, region, d, clean)
        if wide is not None:
            return wide
        if deadline_ns is not None and time.monotonic_ns()+50_000_000 >= deadline_ns:
            return None
        return shadow_vessel_depth(probe, pair, region, d, clean, deadline_ns=deadline_ns)

    # Eight by eight disjoint cells avoid counting overlapping patches as votes.
    # Sample the interior bands, like the 02 grid. The full ROI stays in the support denominator.
    trim = h//10
    cy = (y-y[0,0]-trim)*8//(h-2*trim)
    cx = (x-x[0,0])*8//w
    cells = cy*8 + cx
    valid = lr & ~clipped & (cy >= 0) & (cy < 8)
    votes = []
    for cell in np.unique(cells[valid]):
        values = d[valid & (cells == cell)]
        if len(values) < max(5, h*w//640):
            continue
        center = float(np.median(values))
        if np.count_nonzero(np.abs(values-center) <= 1.25) >= .7*len(values):
            votes.append((int(cell),center))
    if len(votes) < 8:
        return None
    # Seed with the median to avoid choosing a small, convenient minority surface.
    median_d = float(np.median([v for _,v in votes]))
    group = [cell for cell,v in votes if abs(v-median_d) <= 1.5]
    if (len(group) < max(8, math.ceil(.6*len(votes))) or len({c//8 for c in group}) < 3
            or min(c%8 for c in group) > 2 or max(c%8 for c in group) < 5
            or not any(c//8 in (3,4) and c%8 in (3,4) for c in group)):
        return None
    support = lr & ~clipped & np.isin(cx, [cell%8 for cell in group]) & (np.abs(d-median_d) <= 1.5)
    if support.sum() < max(80, math.ceil(.50*count)):
        return None
    raw = probe.measure_disparities(left, right, (y[support],x[support]))
    return correct_vessel_depth(raw, probe.focal * probe.baseline)


def shadow_vessel_depth(probe, pair, region, original, clean, *, deadline_ns=None):
    """Cross-check low-contrast edge matches in two independent SGBM passes."""
    y,x = region
    if (pair is None or pair.shape != (720,2560,3) or probe.num_disparities != 64
            or x.min() >= probe.num_disparities or clean.sum() < 80):
        return None
    # Recompute only the band around the exposure's ROI, keeping its actual
    # pixel indices for projection. No padding contributes to disparity.
    top,end = max(0,int(y.min())-24),min(270,int(y.max())+25)
    # This fallback applies only to the left edge. Include the entire right-to-left
    # search interval plus one support halo. The origin stays at column zero.
    stop = min(480, int(x.max()) + 1 + probe.num_disparities + 24)
    images = [cv2.remap(cv2.cvtColor(eye,cv2.COLOR_BGR2GRAY),
                        maps[0][top:end,:stop],maps[1][top:end,:stop],cv2.INTER_LINEAR)
              for eye,maps in zip(np.hsplit(pair,2),(probe.left_maps,probe.right_maps))]
    if np.median(images[0][y-top,x]) >= 64 or np.array_equal(*images):
        return None
    gamma = np.sqrt(np.arange(256)*255).astype(np.uint8)
    # Only a missing grayscale match may trigger a colour retry. Keep range,
    # consistency and expiry failures final, and use the exact same ROI.
    for colour in (False, True):
        if colour:
            if deadline_ns is not None and time.monotonic_ns()+50_000_000 >= deadline_ns:
                return None
            eyes = np.hsplit(pair,2)
            if np.array_equal(*eyes):
                return None
            images = [cv2.remap(eye, maps[0][top:end,:stop], maps[1][top:end,:stop], cv2.INTER_LINEAR)
                      for eye,maps in zip(eyes,(probe.left_maps,probe.right_maps))]
        checks = []
        for adjust in (lambda a: cv2.LUT(a,gamma), lambda a: cv2.convertScaleAbs(a,alpha=2.)):
            if deadline_ns is not None and time.monotonic_ns()+20_000_000 >= deadline_ns:
                return None
            a,b = map(adjust, images)
            left = np.full((270,480),-1.,np.float32)
            right = np.full_like(left,-probe.num_disparities)
            left[top:end,:stop] = probe.left_matcher.compute(a,b) / 16.
            right[top:end,:stop] = probe.right_matcher.compute(b,a) / 16.
            # All points, including saturated matches, enter the usual denominator.
            raw = probe.measure_disparities(left, right, region)
            if raw is None:
                break
            point = correct_vessel_depth(raw, probe.focal * probe.baseline)
            if point is None:
                return None
            disparity = probe.focal * probe.baseline / (np.asarray(raw) @ probe.rotation.T)[2]
            if not 31 < disparity < 63 or abs(disparity-np.median(original[clean])) > 5:
                return None
            checks.append(point)
        if len(checks) == 2:
            if math.dist(*checks) > .08*min(math.hypot(*p) for p in checks):
                return None
            return checks[0]
    return None


def retry_vessel_disparity(probe, pair, region, original, unclipped):
    """Resolve saturation using a wider search on the same rectified scanlines."""
    if pair is None or pair.shape != (720,2560,3) or probe.num_disparities != 64:
        return None
    # No padded pixels are allowed to contribute to a measurement.
    y,x = region
    top, end = max(0,int(y.min())-16), min(270,int(y.max())+17)
    width = 96
    if not hasattr(probe, '_vessel_wide'):
        from copy import copy
        wide = copy(probe)
        wide.num_disparities = width
        wide.left_matcher, wide.right_matcher = wide.matcher(0), wide.matcher(1-width)
        probe._vessel_wide = wide
    wide = probe._vessel_wide
    images = []
    for eye,maps in zip(np.hsplit(pair,2),(probe.left_maps,probe.right_maps)):
        gray = cv2.cvtColor(eye,cv2.COLOR_BGR2GRAY)
        rect = cv2.remap(gray,*maps,cv2.INTER_LINEAR)[top:end]
        images.append(cv2.copyMakeBorder(rect,0,0,width,width,cv2.BORDER_CONSTANT))
    a,b = images
    left = np.full((270,480),-1.,np.float32)
    right = np.full_like(left,-width)
    left[top:end] = wide.left_matcher.compute(a,b)[:,width:-width]/16.
    right[top:end] = wide.right_matcher.compute(b,a)[:,width:-width]/16.
    v = left[y,x]
    rc = np.rint(x-v).astype(int)
    valid = (v > .5) & (rc >= 6) & (rc < 474) & (x >= 6) & (x < 474)
    valid &= np.abs(v+right[y,np.clip(rc,0,479)]) <= .75
    if valid.sum() < 80:
        return None
    # Compare the same pixels in both searches. Saturated disparities carry
    # no metric information and must not determine the reference median.
    shared = valid & unclipped
    stable = shared & (np.abs(v-original) <= 1.5)
    if (stable.sum() < max(80, .8*shared.sum(), .30*valid.sum())
            or np.ptp(x[stable]) < .50*np.ptp(x) or np.ptp(y[stable]) < .35*np.ptp(y)):
        return None
    center = float(np.median(v[valid]))
    if not 31 < center < 63 or abs(center-float(np.median(original[stable]))) > 5:
        return None
    # Keep all valid points in the original range and dispersion tests.
    raw = wide.measure_disparities(left, right, (y[valid], x[valid]))
    return correct_vessel_depth(raw, probe.focal * probe.baseline)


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
    from manta_frame_log import FrameLog
    frame_log = FrameLog('worker')
    existence = ExistenceFilter()
    log_config(frame_log)
    probe = StereoProbe(args.calibration)
    depth_probe = StereoProbe(args.calibration, work_size=(480, 270))
    from manta_cuda import StereoPipeline
    pixels = None  # Acquire CUDA and the SGBM thread only on an explicit depth request.
    tasks = SimpleQueue()
    Thread(target=read_tasks, args=(tasks,), daemon=True).start()
    camera = None
    preview_maps = cv2.convertMaps(*probe.left_maps, cv2.CV_32FC1)
    experiment_log = open_experiment_log(args)
    epoch, sequence, previous_time, next_frame_at = str(uuid4()), 0, 0, 0
    preview = PreviewPublisher(args.preview) if args.preview else None
    preview_track = PreviewContinuity(*probe.work_size)
    eye_selector = VesselEyeSelector()
    task, model, tracker, ready = {}, None, None, False

    def journal_needs_pairs():
        session = experiment_log.session if experiment_log and experiment_log.active else None
        return session is not None and session.record_pairs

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
                existence.reset()
                eye_selector.reset()
                if task.get('target_type') is not None:
                    ack(task, 'loading')
                    target = task['target_type']
                    pause = (task.get('model') or {}).get('format') == 'engine'
                    if (pause and camera is not None and not journal_needs_pairs()
                            and not (recording_source and recording_source.requested())):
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

            # The journal records available evidence. A metadata-only session
            # never owns the camera, and raw pair recording never implies depth.
            manual_since = task.get('manual_points_since_ms') if not task.get('target_type') else None
            measuring = model is not None or manual_since is not None
            if not measuring and pixels is not None:
                pixels.close()
                pixels = None
            if not measuring and not journal_needs_pairs() and not (recording_source and recording_source.requested()):
                close_capture(camera)
                camera = None
                time.sleep(.10)
                continue
            if camera is None:
                camera = LatestStereoFrame(args.device, recording_source)
            pair, captured_at, capture_mono = camera.read()
            if not measuring and not (experiment_log and experiment_log.active):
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
            log_candidate = log_infer_ms = None
            bayes = None
            detection_status = 'waiting_for_result' if task.get('target_type') else 'idle'
            try:
                image = detection = None
                ambiguous = False
                locally_confirmed = False
                upright_detection = None
                target = task.get('target_type')
                # The finally block still journals raw pairs and timestamps,
                # without manufacturing a center measurement or observation.
                if not measuring or (manual_since is not None and captured_at < manual_since):
                    continue
                if pixels is None:
                    pixels = StereoPipeline(probe, depth_probe)
                infer = model is not None and captured_at >= task['requested_at_ms']
                vessel_pair = (infer and target == 'vessel' and pair.shape[:2] == (720,2560))
                if vessel_pair and eye_selector.select(round(captured_at*1_000_000)):
                    tracker.reset()
                    preview_track.reset()
                    existence.reset()
                    frame_log.put('eye_switch', camera=1, seq=sequence, capture_ms=captured_at,
                                  detection_eye='raw_R' if eye_selector.other else 'raw_L')
                reverse = vessel_pair and eye_selector.other
                image, pending_depth = pixels.start(pair, infer and not reverse)
                if infer:
                    try:
                        if reverse:
                            image = cv2.remap(pair[:,EYE_SIZE[0]:], *probe.right_maps, cv2.INTER_LINEAR)
                        log_start = time.monotonic_ns()
                        detection, upright_detection, locally_confirmed, ambiguous = detect_target(
                            target, model, tracker, image, captured_at, sequence, None)
                        if vessel_pair and 0 <= time.monotonic_ns()/1e6 - capture_mono <= 500:
                            eye_selector.record('detected' if detection is not None else 'no_target')
                        log_infer_ms = round((time.monotonic_ns() - log_start) / 1e6, 3)
                        log_candidate = detection
                        if not ready:
                            ack(task, 'ready')
                            ready = True
                    except Exception as error:
                        print(f'Stereo {target} inference failed: {error}', file=sys.stderr, flush=True)
                        ack(task, 'error', 'model_inference_failed')
                        image = detection = model = None
                        detection_status = 'inference_failed'

                left_disparity, right_disparity = pending_depth.result()
                center_xyz = depth_probe.measure_disparities(left_disparity, right_disparity)
                if reverse:
                    detection = left_from_right_roi(detection,left_disparity,right_disparity,probe.work_size,depth_probe.num_disparities)
                    log_candidate = detection
                distance = None
                if detection is not None:
                    depth_width, depth_height = depth_probe.work_size
                    scale = (depth_width / image.shape[1], depth_height / image.shape[0])
                    box = [v * scale[i % 2] for i, v in enumerate(detection[0])]
                    region = interior_region(box, depth_height, depth_width)
                    if region is not None:
                        if target == 'vessel':
                            distance = measure_vessel_region(depth_probe, left_disparity, right_disparity, region, pair,
                                                             deadline_ns=round((capture_mono+400)*1e6))
                        else:
                            distance = depth_probe.measure_disparities(left_disparity, right_disparity, region)
                # Reverse observations require depth from the same exposure.
                if (locally_confirmed or reverse) and distance is None:
                    detection = None

                track_id = getattr(tracker if tracker is not None else model, 'track_id', None)
                # Only the selected current-frame vessel may supply evidence.
                if target == 'vessel' and infer and image is not None:
                    if not 0 <= time.monotonic_ns()/1e6 - capture_mono < 450:
                        bayes = existence.skip('stale')
                    else:
                        bayes = existence.update(captured_at, track_id, detection is not None)
                    if not bayes['accepted']:
                        detection = distance = None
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
                target_age = time.monotonic_ns() / 1_000_000 - capture_mono
                target_fresh = 0 <= target_age < 450 if target == 'vessel' else target_age <= 500
                if detection is not None and track_id is not None:
                    observation['track_id'] = str(track_id)
                if ambiguous:
                    observation['selection_reason'] = 'ambiguous'
                if target_fresh:
                    emit(observation)
                detection_status = observation['status'] if target_fresh else 'stale_result'
            finally:
                if task.get('target_type') == 'vessel' and bayes is None:
                    bayes = existence.skip(detection_status)
                frame_log.primary(task, captured_at, capture_mono, frame_id, sequence,
                                  detection_status, observation, log_candidate, locally_confirmed, log_infer_ms, bayes)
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
                        'bayes': bayes,
                    })
    finally:
        if pixels is not None:
            pixels.close()
        close_capture(camera)
        if preview:
            preview.close()
        if experiment_log:
            experiment_log.close()
        frame_log.close()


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
