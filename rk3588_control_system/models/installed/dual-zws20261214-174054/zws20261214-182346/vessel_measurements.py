"""Measured inputs for the vessel task. Do not export ByteTrack predictions or manual frames."""
import math
from manta_preview_xy import bias, bearing, locate_frame, origin_dir


def side_view(k, meta, box, item, rescue):
    if (not box or not item or not meta or meta.get('target') != 'vessel'
            or meta.get('tracking_state') != 'observed' or meta.get('state') != 'detected'
            or not .60 <= meta.get('instant_score', 0) <= 1):
        return None
    stamp, pair = item
    if stamp // 1000000 != meta['ts'] or pair.shape[:2] != (720, 2560):
        return None
    x, y, r, b = map(float, box)
    if not (2 <= x < r <= 1277 and 2 <= y < b <= 717 and r-x >= 22 and b-y >= 14):
        return None
    angle = bearing(k, (x+r)/2, (y+b)/2)
    if abs(angle) > math.radians(73):
        return None
    inward = math.degrees(angle)*(1-k)
    weight = max(0., min(1., (inward+5)/15, (73-inward)/10)) if k != 1 else 0.
    ray = origin_dir(k, angle+math.radians(bias[k]*weight))
    point = locate_frame(k, pair, dict(xyxy=box, confidence=meta['instant_score']), rescue, stamp)
    return dict(ts=meta['ts'], score=meta['instant_score'], ray=ray,
                xy=[point['x'], point['y']] if point else None, box=box)


def snapshot(task, info, measured, data, rescue, ranges, clock):
    if task[0] != 'vessel' or not task[1]:
        return None
    out = dict(request=task[1][0], generation=task[1][1], views=[None]*3)
    if 0 in ranges.views:
        p = ranges.views[0].probe
        # The primary detector publishes a rectified, inverted raw-left box.
        out['rect'] = dict(fx=float(p.focal/p.work_size[0]), cx=float(p.center[0]/p.work_size[0]),
                           cy=float(p.center[1]/p.work_size[0]), rotation=p.rotation.T.tolist())
    for k in (1, 2):
        if data[k] and 0 <= clock()-data[k][0] <= 300000000 and data[k][0] >= task[2]:
            out['views'][k] = side_view(k, info[k], measured[k], data[k], rescue)
    out['at'] = clock()//1000000
    return out
