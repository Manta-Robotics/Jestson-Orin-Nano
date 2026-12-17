"""Single-vessel lock on current upright, rectified left-eye detections.

ByteTrack owns association and short-gap Kalman tracking. Only the selected
input detection is returned. A projected box is a crop hint, never a measurement.
"""
import math
from types import SimpleNamespace

import numpy as np

from stereo_vessel_crop import ANCHOR_MAX_AGE_MS, TRACK_CROP_CONFIDENCE, _iou

STRONG = .60
MAX_MISSES = 3
MAX_SIDE_RATIO = 1.35
MAX_AREA_RATIO = 1.55
MAX_SHAPE_RATIO = 1.40


def _compatible_box(previous, candidate, expected, frame_width, misses):
    """Reject scale spikes and large position innovations before Kalman association."""
    def geometry(box):
        l, t, r, b = box
        return (l+r)*.5, (t+b)*.5, r-l, b-t

    x, y, w, h = geometry(previous)
    nx, ny, nw, nh = geometry(candidate)
    sx, sy = nw / w, nh / h
    for value, limit in ((sx, MAX_SIDE_RATIO), (sy, MAX_SIDE_RATIO),
                         (sx*sy, MAX_AREA_RATIO), (sx/sy, MAX_SHAPE_RATIO)):
        if not 1 / limit <= value <= limit:
            return False
    # A short gap can cover more ground only in the already predicted direction.
    step = min(.05 * frame_width, max(.006 * frame_width, .45 * math.hypot(w, h)))
    px, py, _, _ = geometry(expected)
    return (math.hypot(nx-x, ny-y) <= step * (1 + min(2, misses)*.5)
            and math.hypot(nx-px, ny-py) <= step)


class VesselTracker:
    def __init__(self):
        import ultralytics
        if ultralytics.__version__ != '8.4.59':
            raise RuntimeError('Vessel ByteTrack requires ultralytics==8.4.59')
        import lap  # Require the installed solver before importing the tracker.
        from ultralytics.engine.results import Boxes
        from ultralytics.trackers.byte_tracker import BYTETracker
        from swimmer_tracking.tracking import _observed_tracker_type

        class IndexedTracker(_observed_tracker_type(BYTETracker)):
            @staticmethod
            def reset_id():
                # Ultralytics otherwise resets a counter shared by other trackers.
                pass

        self._boxes = Boxes
        self._byte = IndexedTracker(SimpleNamespace(
            track_high_thresh=STRONG, track_low_thresh=TRACK_CROP_CONFIDENCE - .01,
            new_track_thresh=STRONG, track_buffer=MAX_MISSES, match_thresh=.80,
            fuse_score=False))
        self.reset()

    def reset(self):
        self._byte.reset()
        self.track_id = self.predicted_box = None
        self._shape = self._stamp = None
        self._history = []
        self._misses = 0

    def _project(self, stamp):
        last, box = self._history[-1]
        if len(self._history) < 2:
            return box
        prior, old = self._history[0]
        h, w = self._shape
        projected = list(box)
        for axis, limit in enumerate((w, h)):
            size = box[axis+2] - box[axis]
            velocity = (box[axis] + box[axis+2] - old[axis] - old[axis+2]) / (2 * (last - prior))
            shift = min(.6 * size, max(-.6 * size, velocity * (stamp - last)))
            offset = min(limit - box[axis+2], max(-box[axis], shift))
            projected[axis] += offset
            projected[axis+2] += offset
        return projected

    def update(self, candidates, image, captured_at_ms):
        """Call once per processed frame, including frames without detections."""
        stamp = float(captured_at_ms)
        if not math.isfinite(stamp) or stamp < 0 or (self._stamp is not None and stamp <= self._stamp):
            return None
        shape = image.shape[:2]
        # Feed an empty frame on discontinuity. ByteTrack then requires two fresh
        # sightings of any new track instead of switching to the first high score.
        expired = self._history and stamp - self._history[-1][0] > ANCHOR_MAX_AGE_MS
        if self._stamp is not None and (shape != self._shape or expired
                                        or stamp - self._stamp > ANCHOR_MAX_AGE_MS):
            self.reset()
            candidates = []
        self._shape, self._stamp = shape, stamp
        h, w = shape
        valid = []
        for box, score in candidates:
            if len(box) != 4 or not TRACK_CROP_CONFIDENCE <= score <= 1:
                continue
            x1, y1, x2, y2 = map(float, box)
            if 0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h:
                valid.append(([x1, y1, x2, y2], float(score)))

        # Compare before ByteTrack mutates its Kalman state. Withhold ambiguous
        # crossings from the tracker rather than contaminating the locked ID.
        if self.track_id is not None:
            expected = self._project(stamp)
            previous = self._history[-1][1]
            valid = [(box, score) for box, score in valid
                     if _compatible_box(previous, box, expected, w, self._misses)]
            overlaps = sorted((_iou(box, expected), i) for i, (box, _) in enumerate(valid))
            if len(overlaps) > 1 and overlaps[-2][0] >= .15 and (
                    overlaps[-1][0] - overlaps[-2][0] < .12 or
                    _iou(valid[overlaps[-1][1]][0], valid[overlaps[-2][1]][0]) >= .50):
                valid = []
        # Boxes column 4 carries the original index through high/low association.
        indexed = np.asarray([(*box, i, score, 0) for i, (box, score) in enumerate(valid)],
                             dtype=np.float32).reshape(-1, 7)
        tracks = self._byte.update(self._boxes(indexed, shape), image)
        for row in tracks:
            idx, ident = int(row[-1]), int(row[4])
            if not 0 <= idx < len(valid):
                raise RuntimeError('Unexpected ByteTrack detection index')
            box, score = valid[idx]
            if self.track_id is None:
                if len(valid) != 1 or score < STRONG:
                    continue
            elif ident != self.track_id or _iou(box, expected) < .20:
                continue
            self.track_id, self._misses = ident, 0
            self._history = (self._history + [(stamp, box)])[-2:]
            self.predicted_box = None
            if len(self._history) == 2:
                step = min(150., stamp - self._history[0][0])
                self.predicted_box = self._project(stamp + step)
            return list(box), score

        self.predicted_box = None
        if self.track_id is not None:
            self._misses += 1
            if self._misses > MAX_MISSES:
                self.reset()
                self._shape, self._stamp = shape, stamp
                self._byte.update(self._boxes(np.empty((0, 7), np.float32), shape), image)
            elif len(self._history) == 2:
                last, _ = self._history[-1]
                horizon = min(last + ANCHOR_MAX_AGE_MS, stamp + min(150., last - self._history[0][0]))
                self.predicted_box = self._project(horizon)
        return None
