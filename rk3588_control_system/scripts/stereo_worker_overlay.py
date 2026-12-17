"""Private JPEG APP15 marker for the worker's raw left-eye preview only."""
from hashlib import blake2s
from numbers import Integral, Real
import re
import struct

import numpy as np

_MAGIC = b'MBOX2'
_PREFIX = b'\xff\xd8\xff\xef'
_TARGETS = ('vessel', 'swimmer', 'swim_cap', 'face')
_STATES = ('observed', 'weak', 'predicted')
# Capture ns, generation, target, state, upright xyxy, confidence (-1 if
# predicted), tracking score, consecutive misses and prediction age in ms.
_FIELDS = struct.Struct('>QQBB4fddBH')
_TAG_SIZE = 16
_END = 6 + len(_MAGIC) + _FIELDS.size + _TAG_SIZE


def _request_id(stamp, epoch):
    if type(stamp) is not int or not 0 < stamp < 2**64 or not isinstance(epoch, (tuple, list)) or len(epoch) != 2:
        return None
    request_id, generation = epoch
    if type(generation) is not int or not 0 <= generation < 2**64:
        return None
    if not isinstance(request_id, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}', request_id):
        return None
    return request_id.encode('ascii')


def _tag(request_id, body):
    # Fixed-size fingerprint for the active request and preview fields.
    return blake2s(request_id + body, digest_size=_TAG_SIZE).digest()


def _bounded(value, limit=1):
    return isinstance(value, Real) and not isinstance(value, bool) and 0 <= value <= limit


def _valid_tracking(state, score, tracking, missed, age):
    if not _bounded(tracking) or not _bounded(age, 500) or not isinstance(missed, Integral) or isinstance(missed, bool):
        return False
    if state == 'predicted':
        return score is None and 1 <= missed <= 5
    return state in ('observed', 'weak') and _bounded(score) and missed == 0 and age == 0


def preview_marker(outline, score, stamp, epoch, target, annotation=None):
    """Encode raw_box_outline's remapped pixel centers as upright half-open bounds."""
    request_id = _request_id(stamp, epoch)
    if request_id is None or target not in _TARGETS or outline is None:
        return b''
    if annotation is None:
        annotation = dict(tracking_state='observed', tracking_score=score, missed_frames=0, prediction_age_ms=0)
    if not isinstance(annotation, dict):
        return b''
    state = annotation.get('tracking_state')
    tracking = annotation.get('tracking_score')
    missed = annotation.get('missed_frames')
    age = annotation.get('prediction_age_ms')
    score = annotation.get('confidence', score)
    if not _valid_tracking(state, score, tracking, missed, age):
        return b''
    try:
        points = np.asarray(outline, dtype=float)
    except (ValueError, TypeError, OverflowError):
        return b''
    if points.ndim != 2 or points.shape[1] != 2 or not len(points) or not np.isfinite(points).all():
        return b''
    # Rotating the whole pair puts the raw left eye on the right; only the
    # browser applies the half-image offset.
    upright = (1279, 719) - points
    x1, y1 = np.maximum(0, upright.min(axis=0))
    x2, y2 = np.minimum((1280, 720), upright.max(axis=0) + 1)
    if x1 >= x2 or y1 >= y2:
        return b''
    body = _MAGIC + _FIELDS.pack(stamp, epoch[1], _TARGETS.index(target), _STATES.index(state),
                                 x1, y1, x2, y2, -1 if score is None else score, tracking, missed, round(age))
    return b'\xff\xef' + struct.pack('>H', _END - 4) + body + _tag(request_id, body)


def vessel_marker(outline, score, stamp, epoch):
    """Compatibility for callers passing only a measured vessel."""
    return preview_marker(outline, score, stamp, epoch, 'vessel')


def worker_overlay(jpeg, stamp, target, epoch):
    """Return data only for the matching frame, request, generation and target."""
    request_id = _request_id(stamp, epoch)
    if request_id is None or target not in _TARGETS or not isinstance(jpeg, (bytes, bytearray)):
        return {}
    if len(jpeg) < _END or not jpeg.startswith(_PREFIX) or int.from_bytes(jpeg[4:6], 'big') != _END - 4:
        return {}
    body = jpeg[6:_END - _TAG_SIZE]
    if not body.startswith(_MAGIC) or jpeg[_END - _TAG_SIZE:_END] != _tag(request_id, body):
        return {}
    captured, generation, kind, mode, l, t, r, b, score, tracking, missed, age = _FIELDS.unpack_from(body, len(_MAGIC))
    if captured != stamp or generation != epoch[1] or kind != _TARGETS.index(target) or mode >= len(_STATES):
        return {}
    state = _STATES[mode]
    score = None if score == -1 else score
    if not _valid_tracking(state, score, tracking, missed, age):
        return {}
    coords = [round(x, 1) for x in (l, t, r, b)]
    if not (0 <= l < r <= 1280 and 0 <= t < b <= 720 and coords[0] < coords[2] and coords[1] < coords[3]):
        return {}
    meta = dict(target=target, box=coords, tracking_state=state, tracking_score=tracking,
                missed_frames=missed, prediction_age_ms=age)
    if score is not None:
        meta['score'] = score
    return meta
