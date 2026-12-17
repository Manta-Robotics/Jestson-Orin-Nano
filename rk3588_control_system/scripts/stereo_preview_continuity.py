"""Display-only continuation of a selected target. Never feeds a sensor or a tracker."""
import math
from numbers import Real

from stereo_preview_filter import PreviewFilter, center, iou

MAX_MISSES = 5
MAX_AGE_MS = 500


class PreviewContinuity:
    """One instance per camera and task. Only measurements advance the motion model."""

    def __init__(self, width=1280, height=720):
        self.width, self.height = width, height
        self.smooth = PreviewFilter(width, height)
        self.reset()

    def reset(self):
        self.smooth.reset()
        self.last_frame = self.last_observed = None
        self.track_id = self.box = self.raw = None
        self.velocity = (0., 0.)
        self.score = 0.
        self.misses = 0

    def _project(self, age):
        # Constant velocity for short gaps, with bounded displacement for noisy boxes.
        x1, y1, x2, y2 = self.box
        w, h = x2 - x1, y2 - y1
        vx, vy = self.velocity
        dx = max(-1.5*w, min(1.5*w, vx*age))
        dy = max(-1.5*h, min(1.5*h, vy*age))
        return [max(0., x1+dx), max(0., y1+dy),
                min(self.width, x2+dx), min(self.height, y2+dy)]

    def _valid(self, box):
        return (box is not None and len(box) == 4 and all(math.isfinite(v) for v in box)
                and 0 <= box[0] < box[2] <= self.width
                and 0 <= box[1] < box[3] <= self.height)

    def _miss(self, expected, age):
        if expected is None:
            return None
        self.misses += 1
        if self.misses > MAX_MISSES or age > MAX_AGE_MS or not self._valid(expected):
            stamp = self.last_frame
            self.reset()
            self.last_frame = stamp
            return None
        # A heuristic display score, not a detector probability.
        quality = self.score * (.83 ** self.misses) * math.exp(-age / MAX_AGE_MS)
        return dict(xyxy=expected, confidence=None, tracking_state='predicted',
                    tracking_score=quality, missed_frames=self.misses, prediction_age_ms=age)

    def update(self, hit, stamp_ms, track_id=None, ambiguous=False):
        if (not math.isfinite(stamp_ms) or stamp_ms < 0
                or self.last_frame is not None and stamp_ms <= self.last_frame):
            return None
        box = hit.get('xyxy') if hit else None
        confidence = hit.get('confidence') if hit else None
        measured = (not ambiguous and self._valid(box) and isinstance(confidence, Real) and not isinstance(confidence, bool)
                    and 0 <= confidence <= 1)
        age = 0 if self.last_observed is None else stamp_ms - self.last_observed
        if (age > MAX_AGE_MS or (measured and self.track_id is not None
                               and track_id is not None and track_id != self.track_id)):
            self.reset()
        self.last_frame = stamp_ms
        expected = self._project(age) if self.box is not None else None
        if not measured:
            return self._miss(expected, age)

        box = list(map(float, box))
        quality = float(confidence)
        weak = confidence < .50
        if expected is not None:
            if not self._valid(expected):
                return self._miss(expected, age)
            x, y, w, h = map(float, center(box))
            cx, cy, old_w, old_h = map(float, center(expected))
            error = math.hypot((x-cx)/max(old_w, 6.), (y-cy)/max(old_h, 6.))
            size_ratio = min(w/old_w, old_w/w, h/old_h, old_h/h)
            overlap = iou(expected, box)
            if size_ratio < .5 or error > 1.1 or (overlap < .04 and error > .75):
                return self._miss(expected, age)
            # Evaluate identity, displacement, overlap and size separately from the detector.
            quality = .50*confidence + .25*math.exp(-2*error*error) + .15*overlap + .10*size_ratio
            weak = weak or quality < .62 or error > .55
            prior_x, prior_y = center(self.raw)[:2]
            gain = .18 if weak else .65
            self.velocity = tuple((1-gain)*v + gain*(now-old)/max(25., age)
                                  for v, now, old in zip(self.velocity, (x,y), (float(prior_x),float(prior_y))))
        # Keep the existing adaptive smoothing for measured frames. Weaker
        # measurements influence the overlay less, without changing their actual box.
        shown = self.smooth.one(dict(xyxy=box, confidence=confidence), stamp_ms/1000.)['xyxy']
        if weak and expected is not None:
            weight = max(.25, min(.60, quality))
            shown = [a + weight*(b-a) for a,b in zip(expected, shown)]
        self.box, self.raw = list(shown), box
        self.last_observed, self.track_id = stamp_ms, track_id
        self.score, self.misses = min(1., quality), 0
        return dict(xyxy=list(shown), confidence=confidence, tracking_state='weak' if weak else 'observed',
                    tracking_score=self.score, missed_frames=0, prediction_age_ms=0)
