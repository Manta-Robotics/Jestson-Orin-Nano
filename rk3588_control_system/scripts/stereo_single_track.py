"""One selected target from real ByteTrack tracks on a stereo face or cap stream."""
import math
from types import SimpleNamespace

import numpy as np

MAX_AGE_MS = 350
MAX_MISSES = 3
FACE_MIN_CONF = .65
CAP_MIN_CONF = .25


def _geometry(hit, shape, threshold):
    try:
        box, score = hit
        x1, y1, x2, y2 = map(float, box)
        h, w = shape
        if 0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h and threshold <= score <= 1:
            return (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1
    except (TypeError, ValueError, OverflowError):
        pass
    return None


def _make_tracker(threshold):
    import ultralytics
    if ultralytics.__version__ != '8.4.59':
        raise RuntimeError('Stereo ByteTrack requires ultralytics==8.4.59')
    import lap  # Require the solver before Ultralytics can try installing it.
    from ultralytics.engine.results import Boxes
    from ultralytics.trackers.byte_tracker import BYTETracker
    from swimmer_tracking.tracking import _observed_tracker_type

    class LockedTracker(_observed_tracker_type(BYTETracker)):
        @staticmethod
        def reset_id():
            # A reset must not recycle IDs still in use by another tracker.
            pass

        def get_dists(self, tracks, detections):
            costs = super().get_dists(tracks, detections)
            # ByteTrack predicts in frames. Also check elapsed capture time for
            # the selected ID, especially after dropped frames or a short miss.
            for i, track in enumerate(tracks):
                if track.track_id != self.locked:
                    continue
                for j, det in enumerate(detections):
                    error = self.motion.get(det.idx)
                    if error is None:
                        costs[i, j] = 1.
                    elif error <= .35:
                        costs[i, j] = min(costs[i, j], .60 + .5 * error)
            return costs

    # Preserve the detector's minimum, including exact-threshold FP32 scores.
    cutoff = float(np.float32(threshold))
    return Boxes, LockedTracker(SimpleNamespace(
        track_high_thresh=cutoff, track_low_thresh=max(0., cutoff - .001), new_track_thresh=cutoff,
        track_buffer=MAX_MISSES, match_thresh=.80, fuse_score=False))


class SingleTargetTrack:
    """Track all candidates, publish at most one original measurement."""

    def __init__(self, min_conf=CAP_MIN_CONF):
        self.min_conf = min_conf
        self._boxes, self._byte = _make_tracker(min_conf)
        self.reset()

    def reset(self):
        self._byte.reset()
        self.track_id = None
        self.ambiguous = False
        self._stamp = self._shape = None
        self._history = []
        self._misses = 0

    def _motion_error(self, geometry, stamp):
        x, y, w, h = geometry
        last_at, (cx, cy, width, height) = self._history[-1]
        if not (.6 <= w / width <= 1 / .6 and .6 <= h / height <= 1 / .6):
            return math.inf
        if len(self._history) == 2:
            prev_at, (px, py, _, _) = self._history[0]
            steps = min(3., (stamp - last_at) / (last_at - prev_at))
            cx += max(-width, min(width, (cx - px) * steps))
            cy += max(-height, min(height, (cy - py) * steps))
        return math.hypot((x - cx) / max(width, 6.), (y - cy) / max(height, 6.))

    def update(self, candidates, image, captured_at_ms):
        """Feed one list per new frame, including [] on a miss; never emit Kalman boxes."""
        stamp = captured_at_ms
        if (not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or stamp < 0
                or self._stamp is not None and stamp <= self._stamp):
            return None
        shape = image.shape[:2]
        if self._stamp is not None and (shape != self._shape or stamp - self._stamp > MAX_AGE_MS
                or self._history and stamp - self._history[-1][0] > MAX_AGE_MS):
            self.reset()
        self._shape, self._stamp = shape, stamp
        valid = [(hit, g) for hit in candidates
                 if (g := _geometry(hit, shape, self.min_conf)) is not None]
        self.ambiguous = self.track_id is None and len(valid) > 1
        motion = {}
        if self.track_id is not None:
            for i, (_, geometry) in enumerate(valid):
                error = self._motion_error(geometry, stamp)
                if error <= .75:
                    motion[i] = error
            # Withhold a crossing before either filter can absorb the other
            # object's measurement. Distant tracks still get their detections.
            if len(motion) > 1:
                self.ambiguous = True
                valid = [item for i, item in enumerate(valid) if i not in motion]
                motion = {}
        elif len(valid) == 1:
            # A provisional ID from a previous ambiguous group can otherwise
            # reclaim the selected detection after an occlusion. Start clean.
            self._byte.reset()

        # Use ByteTrack's second association pass only for an active lock.
        # A lost track requires the first pass to reappear. Keep the original
        # detector cutoff for acquisition and reacquisition, including ties.
        args = self._byte.args
        if self.track_id is not None and not self._misses and not self.ambiguous:
            args.track_high_thresh = .80 if self.min_conf == FACE_MIN_CONF else .50
        else:
            args.track_high_thresh = args.new_track_thresh
        self._byte.locked = self.track_id
        self._byte.motion = motion
        indexed = np.asarray([(*box, i, score, 0) for i, ((box, score), _) in enumerate(valid)],
                             dtype=np.float32).reshape(-1, 7)
        tracks = self._byte.update(self._boxes(indexed, shape))
        for row in tracks:
            idx, ident = int(row[-1]), int(row[4])
            if not 0 <= idx < len(valid):
                raise RuntimeError('Unexpected ByteTrack detection index')
            if self.track_id is None:
                if len(valid) != 1:
                    continue
            elif ident != self.track_id or idx not in motion:
                continue
            hit, geometry = valid[idx]
            self.track_id, self._misses = ident, 0
            self._history = (self._history + [(stamp, geometry)])[-2:]
            return hit

        if self.track_id is not None:
            self._misses += 1
            ambiguous = self.ambiguous or bool(valid)
            if self._misses > MAX_MISSES:
                self.reset()
                self._stamp, self._shape = stamp, shape
            self.ambiguous = ambiguous
        return None
