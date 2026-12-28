"""Close-range 02 manual preview, for the black vessel with two red studs."""
import json
import math
from pathlib import Path

import cv2
import numpy as np
import manta_preview_xy as mx

from .tracking import SCALE


def _profile():
    cfg = json.loads(Path(__file__).with_name('calibration.json').read_bytes())
    from manta_preview_calibration import manual_profiles
    rows = manual_profiles()
    spec = cfg.get('near_marker_pair') if rows is None else rows.get('02')
    if not spec or spec.get('sensor') != '02' or spec.get('origin') != '02_midpoint':
        return None
    if not (0.8 < spec.get('factor', 0) < 1.2 and 0.12 < spec.get('span_m', 0) < 0.25
            and -23 < spec.get('vertical_px', 0) < -10 and 0.8 < SCALE < 1.2):
        return None
    return spec


PROFILE = _profile()


def _stud(image, area):
    # Require one compact highlight in the search window. Use its colour
    # centroid for subpixel disparity even when the eyes differ in focus.
    x, y, r, b = map(round, area)
    if min(x, y, 1280-r, 720-b) < 12 or r <= x or b <= y:
        return
    blue, green, red = cv2.split(image[y:b, x:r].astype(np.int16))
    other = np.maximum(blue, green)
    mask = ((red > 60) & (red-other > 25) & (red*10 > other*15)).astype(np.uint8)
    _, _, stats, centers = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for (u, v, w, h, n), (cx, cy) in zip(stats[1:], centers[1:]):
        if (14 <= n <= 210 and 0.5 <= w/h <= 2 and n >= 0.45*w*h
                and min(u, v, r-x-u-w, b-y-v-h) > 0):
            candidates.append((x+round(cx), y+round(cy)))
    if len(candidates) != 1:
        return
    cx, cy = candidates[0]
    blue, green, red = cv2.split(image[cy-8:cy+9, cx-8:cx+9].astype(np.float32))
    weights = np.maximum(0, red-np.maximum(blue, green)-15)
    m = cv2.moments(weights)
    if m['m00'] < 400:
        return
    return cx-8 + m['m10']/m['m00'], cy-8 + m['m01']/m['m00']


def _point(left, right):
    # Upright eyes: horizontal disparity is right minus left.
    x, y = left
    bearing = mx.bearing(1, x, y)
    angle_step = mx.bearing(1, x+.25, y)-mx.bearing(1, x-.25, y)
    g = .5*mx.BASE[1]*math.cos(bearing)/angle_step
    q = mx.predict(1, dict(u=(x-640)/640, angle=bearing, g=g, d=right[0]-x), mx.coeff[1])
    if q and .50 < q['eye_m'] < 1.20:
        return np.array([q['x'], q['y']])


def match(eyes, box, from_right):
    """Only called after a fresh network hit. Never borrow a point across frames."""
    if not PROFILE:
        return
    x, y, r, b = box
    w, h = r-x, b-y
    if not (145 <= w <= 330 and 46 <= h <= 175 and abs((y+b)/2-220) <= 65
            and abs((x+r)/2-640) < 300 and min(x, y, 1280-r, 720-b) >= 12):
        return
    side = int(from_right)
    sign = -1 if side else 1
    dy = -PROFILE['vertical_px']
    pts, offsets = [], []
    for lo, hi in ((.03, .38), (.62, .97)):
        src = _stud(eyes[side], (x+lo*w, y, x+hi*w, y+.62*h))
        if src is None:
            return
        u, v = src
        a, c = sorted((u-18*sign, u+58*sign))
        dst = _stud(eyes[1-side], (a, v+sign*dy-13, c, v+sign*dy+13))
        if dst is None:
            return
        left, right = (dst, src) if side else (src, dst)
        if abs(right[1]-left[1]-dy) > 2.2:
            return
        patches = [cv2.cvtColor(cv2.getRectSubPix(im, (25,25), pt), cv2.COLOR_BGR2GRAY)
                   for im, pt in zip(eyes, (left, right))]
        if min(p.std() for p in patches) < 8:
            return
        if cv2.matchTemplate(*patches, cv2.TM_CCOEFF_NORMED)[0,0] < .78:
            return
        pos = _point(left, right)
        if pos is None:
            return
        pts.append(pos)
        offsets.append(np.subtract(dst, src))
    if abs(pts[0][1]-pts[1][1]) > .09 or np.linalg.norm(offsets[0]-offsets[1]) > .08*w:
        return
    span = np.linalg.norm(pts[0]-pts[1])*PROFILE['factor']
    if abs(span/PROFILE['span_m']-1) > .14:
        return
    du, dv = np.mean(offsets, axis=0)
    mate = [float(v) for v in (x+du, y+dv, r+du, b+dv)]
    if min(mate[0], mate[1], 1280-mate[2], 720-mate[3]) < 2:
        return
    # Position.update applies the ordinary global scale once downstream.
    mid = (pts[0]+pts[1])*.5*(PROFILE['factor']/SCALE)
    return mate, dict(x=float(mid[0]), y=float(mid[1]))

