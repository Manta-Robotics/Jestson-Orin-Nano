"""Frozen geometry and identity policy extracted from the reviewed experiment.

Selection uses raw coordinates; the emitted aim uses the filtered measurement.
"""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment

def associate_heads(swimmers, heads):
    if not swimmers or not heads:
        return []
    cost = np.full((len(swimmers), len(heads)), 1000000.0)
    for (i, s) in enumerate(swimmers):
        a = np.asarray(s['box'])
        diag = max(1, np.linalg.norm(a[2:] - a[:2]))
        sc = (a[:2] + a[2:]) / 2
        for (j, h) in enumerate(heads):
            b = np.asarray(h['box'])
            hc = (b[:2] + b[2:]) / 2
            inter = np.maximum(0, np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])).prod()
            contain = inter / max(1, np.maximum(0, b[2:] - b[:2]).prod())
            if contain >= 0.5:
                cost[i, j] = 1 - contain + 0.25 * np.linalg.norm(sc - hc) / diag
    (ii, jj) = linear_sum_assignment(cost)
    return [(swimmers[i], heads[j]) for (i, j) in zip(ii, jj) if cost[i, j] < 100000.0]

class HeadIdentitySelector:
    """Initialize from a body/head pair, then require a current measured head track."""

    def __init__(self):
        self.target = None
        self.last_frame = -999
        self.last_box = None
        self.last_center = None
        self.velocity = np.zeros(2)

    def choose(self, fi, heads, pairs):
        byhead = {h['id']: (s, h) for (s, h) in pairs}
        chosen = next((h for h in heads if h['id'] == self.target), None)
        if chosen is not None and self.last_center is not None:
            b = np.asarray(chosen['box'])
            center = (b[:2] + b[2:]) / 2
            gap = max(1, fi - self.last_frame)
            diag = np.linalg.norm(np.asarray(self.last_box)[2:] - np.asarray(self.last_box)[:2])
            radius = max(24.0, 1.5 * diag + min(np.linalg.norm(self.velocity), diag) * gap)
            if np.linalg.norm(center - (self.last_center + self.velocity * gap)) > radius:
                chosen = None
        if chosen is None and (self.target is None or fi - self.last_frame > 30):
            candidate = max(pairs, key=lambda sh: sh[1]['confidence'], default=None)
            if candidate:
                chosen = candidate[1]
                self.target = chosen['id']
                self.last_center = None
                self.velocity = np.zeros(2)
        if chosen is None:
            return None
        b = np.asarray(chosen['box'])
        center = (b[:2] + b[2:]) / 2
        if self.last_center is not None:
            self.velocity = (center - self.last_center) / max(1, fi - self.last_frame)
        self.last_center = center
        self.last_frame = fi
        self.last_box = chosen['box']
        body = byhead.get(chosen['id'], (None, None))[0]
        return (body, chosen)

def center(box):
    b = np.asarray(box, dtype=float)
    return (b[:2] + b[2:]) / 2

def diagonal(box):
    b = np.asarray(box, dtype=float)
    return max(1.0, float(np.linalg.norm(b[2:] - b[:2])))

class RevisedSelector(HeadIdentitySelector):

    def __init__(self, reassociate=False):
        super().__init__()
        self.reassociate = reassociate
        self.pending_id = None
        self.pending_frame = -999

    def gate(self, fi, h, scale=False):
        if self.last_center is None:
            return True
        gap = max(1, fi - self.last_frame)
        diag = diagonal(self.last_box)
        radius = max(24.0, 1.5 * diag + min(np.linalg.norm(self.velocity), diag) * gap)
        displacement = np.linalg.norm(center(h['box']) - (self.last_center + self.velocity * gap))
        ratio = diagonal(h['box']) / diag
        return bool(displacement <= radius and (not scale or 0.35 <= ratio <= 3.0))

    def choose_revised(self, fi, high, low, pairs):
        if not self.reassociate:
            eligible = high + [h for h in low if h['id'] == self.target]
            return super().choose(fi, eligible, pairs)
        current = next((h for h in high + low if h['id'] == self.target), None)
        chosen = current if current is not None and self.gate(fi, current) else None
        if chosen is not None:
            self.pending_id = None
        elif self.target is None:
            candidate = max(pairs, key=lambda sh: sh[1]['confidence'], default=None)
            if candidate:
                chosen = candidate[1]
                self.target = chosen['id']
                self.last_center = None
                self.velocity = np.zeros(2)
        else:
            gap = fi - self.last_frame
            candidates = [h for (_, h) in pairs if (h['id'] != self.target or gap > 30) and (gap > 30 or self.gate(fi, h, scale=True))]
            if gap <= 30 and self.last_center is not None:

                def rank(h):
                    diag = diagonal(self.last_box)
                    distance = np.linalg.norm(center(h['box']) - (self.last_center + self.velocity * gap)) / diag
                    return distance + 0.25 * abs(math.log(diagonal(h['box']) / diag)) - 0.1 * h['confidence']
                candidate = min(candidates, key=rank, default=None)
            else:
                candidate = max(candidates, key=lambda h: h['confidence'], default=None)
            if candidate is None:
                self.pending_id = None
            elif self.pending_id == candidate['id'] and self.pending_frame == fi - 1:
                chosen = candidate
                self.target = chosen['id']
                self.last_center = None
                self.velocity = np.zeros(2)
                self.pending_id = None
            else:
                self.pending_id = candidate['id']
                self.pending_frame = fi
        if chosen is None:
            return None
        point = center(chosen['box'])
        if self.last_center is not None:
            self.velocity = (point - self.last_center) / max(1, fi - self.last_frame)
        self.last_center = point
        self.last_frame = fi
        self.last_box = chosen['box']
        byhead = {h['id']: (s, h) for (s, h) in pairs}
        return (byhead.get(chosen['id'], (None, None))[0], chosen)
