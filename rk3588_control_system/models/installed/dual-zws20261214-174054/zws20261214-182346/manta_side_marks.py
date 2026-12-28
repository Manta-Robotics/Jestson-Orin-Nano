"""Close-range measurement of the marked vessel. Manual side views only."""
import json
import math
from pathlib import Path

import cv2
import numpy as np
import manta_preview_xy as mx


def _profiles():
    from manta_preview_calibration import manual_profiles
    rows = manual_profiles()
    if rows is None:
        rows = json.loads(Path(__file__).with_suffix('.json').read_bytes())
    return {k: rows[str(k+1).zfill(2)] for k in (0, 2)
            if str(k+1).zfill(2) in rows}


PROFILES = _profiles()


def _stud(im, area, dim=False):
    # Low-saturation red plastic. Reject competing blobs and clipped highlights.
    if dim:
        strong = _stud(im, area)
        if strong is not None:
            return strong
    x, y, r, b = map(round, area)
    if min(x, y, 1280-r, 720-b) < 12 or r-x < 18 or b-y < 18:
        return
    blue, green, red = cv2.split(im[y:b, x:r].astype(np.int16))
    other = np.maximum(blue, green)
    chroma = red-other
    if dim:
        mask = ((chroma > 8) & (red*10 > other*11)).astype(np.uint8)
    else:
        mask = ((red > 40) & (chroma > 16) & (red*10 > other*13)).astype(np.uint8)
    _, _, stats, centers = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for (u, v, w, h, n), (cx, cy) in zip(stats[1:], centers[1:]):
        if not (7 <= n <= 320 and .38 < w/h < 3.0 and n > .35*w*h
                and min(u, v, r-x-u-w, b-y-v-h) >= 1):
            continue
        i, j = round(cx), round(cy)
        if min(i, j, r-x-i, b-y-j) < 9:
            continue
        patch = chroma[j-8:j+9, i-8:i+9]
        m = cv2.moments(np.maximum(0, patch-(6 if dim else 12)).astype(np.float32))
        if m['m00'] >= (50 if dim else 245):
            candidates.append((x+i-8+m['m10']/m['m00'], y+j-8+m['m01']/m['m00']))
    if len(candidates) == 1:
        return candidates[0]


def refine(eyes, pts):
    # Match texture immediately surrounding each stud, independent of its colour.
    # Limit corrections to a few pixels. Never infer range from a missing stud.
    offsets = []
    for left, right in pts.transpose(1, 0, 2):
        a, b = (cv2.cvtColor(cv2.getRectSubPix(im, (size, size), tuple(pt)),
                            cv2.COLOR_BGR2GRAY)
                for im, pt, size in zip(eyes, (left, right), (25, 35)))
        scores = cv2.matchTemplate(b, a, cv2.TM_CCOEFF_NORMED)
        _, peak, _, (x, y) = cv2.minMaxLoc(scores)
        if not (1 <= x <= 9 and 1 <= y <= 9 and peak >= .80):
            return
        lo, hi = map(float, (scores[y, x-1], scores[y, x+1]))
        dx = x-5+.5*(hi-lo)/max(1e-6, 2*peak-lo-hi)
        offsets.append(right[0]-left[0]+dx)
    return float(np.mean(offsets))


def geometry(k, pts, eyes):
    # Use the midpoint of the two handle marks in each upright eye.
    (x, y), (u, v) = pts.mean(axis=1)
    angle = mx.bearing(k, x, y)
    deriv = mx.bearing(k, x+.25, y)-mx.bearing(k, x-.25, y)
    g = .5*mx.BASE[k]*math.cos(angle)/deriv
    t = (x-640)/640
    c0, c1, c2, _ = mx.coeff[k]
    disparity = refine(eyes, pts)
    if disparity is None or abs(disparity-(u-x)) > 3.5:
        return
    inverse = (disparity-c0-c1*t-c2*t*t)/g
    span = abs(mx.bearing(k, *pts[0, 1])-mx.bearing(k, *pts[0, 0]))
    return dict(inverse=float(inverse), angle=angle, dy=float(v-y),
                span=span, disparity=disparity)


def local_xy(k, g, spec):
    a = g['angle']
    if g['inverse'] <= 0 or min(abs(a-t) for t in spec['angles']) > .125:
        return
    gain = float(np.interp(a, spec['angles'], spec['gains']))
    eye_m = gain/g['inverse']
    return mx.BASE[k]/2 + math.sin(a)*eye_m, math.cos(a)*eye_m


def match(k, eyes, box, from_right):
    spec = PROFILES.get(k)
    if not spec or any(im.shape != (720, 1280, 3) for im in eyes):
        return
    x, y, r, b = box
    w, h = r-x, b-y
    if not (135 <= w <= 360 and 46 <= h <= 190 and abs((y+b)/2-360) < 95
            and abs((x+r)/2-640) < 320 and min(x, y, 1280-r, 720-b) >= 20):
        return
    j = int(from_right)
    sign = -1 if j else 1
    pairs = []
    for lo, hi in ((.015, .39), (.61, .985)):
        # The second stud can fall in shadow. Require a strongly coloured
        # first pair and stronger texture agreement for the dimmer second pair.
        dim = k == 2 and lo > .5
        src = _stud(eyes[j], (x+lo*w-5, y-5, x+hi*w+5, y+.61*h), dim)
        if src is None:
            return
        u, v = src
        a, c = sorted((u+sign*spec['min_px'], u+sign*spec['max_px']))
        cy = v + sign*spec['dy']
        dst = _stud(eyes[1-j], (a, cy-16, c, cy+16), dim)
        if dst is None:
            return
        left, right = (dst, src) if j else (src, dst)
        if abs(right[1]-left[1]-spec['dy']) > 3:
            return
        patches = [cv2.cvtColor(cv2.getRectSubPix(im, (25, 25), pt), cv2.COLOR_BGR2GRAY)
                   for im, pt in zip(eyes, (left, right))]
        if min(p.std() for p in patches) < 10:
            return
        if cv2.matchTemplate(*patches, cv2.TM_CCOEFF_NORMED)[0, 0] < (.86 if dim else .76):
            return
        pairs.append((left, right))
    pts = np.array(pairs).transpose(1, 0, 2)
    offsets = pts[1]-pts[0]
    if np.linalg.norm(offsets[0]-offsets[1]) > .085*w:
        return
    for (l, t), (p, q) in pts:
        if not (.47*w < p-l < .80*w and abs(q-t) < .26*(p-l)):
            return
    g = geometry(k, pts, eyes)
    if not g:
        return
    local = local_xy(k, g, spec)
    if not local:
        return
    radius = math.hypot(*local)
    if not spec['min_m'] < radius < spec['max_m']:
        return
    if abs(radius*g['span']/spec['span_m']-1) > .16:
        return
    dx, dy = sign*offsets.mean(axis=0)
    mate = tuple(map(float, (x+dx, y+dy, r+dx, b+dy)))
    if min(mate[0], mate[1], 1280-mate[2], 720-mate[3]) < 2:
        return
    # Apply the camera-specific correction BEFORE rotating/translating into 02.
    X, Y = mx.rotate(k, *local)
    return mate, dict(x=X, y=Y, m=math.hypot(X, Y), deg=math.degrees(math.atan2(X, Y)),
                      local_range_m=radius, disparity_px=g['disparity'])


def crop_hit(detector, eye, mode):
    from small_detector import detect_one
    width, offset, roll, mirror = mode
    left = (1280-width)//2 + offset
    if roll:
        matrix = cv2.getRotationMatrix2D((640, 360), roll, 1)
        eye = cv2.warpAffine(eye, matrix, (1280, 720))
    image = eye[:, left:left+width]
    if mirror:
        image = cv2.flip(image, 1)
    hit = detect_one(detector, image)
    if not hit or not .60 <= hit['confidence'] <= 1:
        return
    x, y, r, b = hit['xyxy']
    if min(x, y, width-r, 720-b) < 6:
        return
    if mirror:
        x, r = width-r, width-x
    box = [left+x, y, left+r, b]
    if roll:
        corners = np.float32([[[left+u, v] for u in (x, r) for v in (y, b)]])
        corners = cv2.transform(corners, cv2.invertAffineTransform(matrix))[0]
        box = list(map(float, [*corners.min(axis=0), *corners.max(axis=0)]))
    return dict(hit, xyxy=box, source='side_crop')

