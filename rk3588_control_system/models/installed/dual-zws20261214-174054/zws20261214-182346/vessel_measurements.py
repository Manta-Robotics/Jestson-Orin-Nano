"""Measured inputs for the vessel task. Do not export ByteTrack predictions or manual frames."""
import math
import uuid
import cv2

# 重启采集时即使 ByteTrack 序号从头开始，也不能沿用旧轨迹的身份。
STREAM = uuid.uuid4().hex
CALIBRATION = 'manta-vessel-3cam-20261217'
from manta_preview_xy import bias, bearing, locate_frame, origin_dir


def side_view(k, meta, box, item, rescue, diagnostic=None):
    diag = {} if diagnostic is None else diagnostic
    diag['reason'] = 'no_target'
    if meta and (meta.get('tracking_state') in ('predicted','candidate') or 'display_eye' in meta):
        diag['reason'] = 'preview_only'
        return None
    if meta and meta.get('state') in ('pending','expired','loading'):
        diag['reason'] = meta['state']
    if (not box or not item or not meta or meta.get('target') != 'vessel'
            or meta.get('tracking_state') != 'observed' or meta.get('state') != 'detected'
            or not .60 <= meta.get('instant_score', 0) <= 1):
        return None
    diag['reason'] = 'frame_mismatch'
    stamp, pair = item
    if stamp // 1000000 != meta['ts'] or pair.shape[:2] != (720, 2560):
        return None
    diag['reason'] = 'box_rejected'
    x, y, r, b = map(float, box)
    if not (2 <= x < r <= 1277 and 2 <= y < b <= 717 and r-x >= 22 and b-y >= 14):
        return None
    angle = bearing(k, (x+r)/2, (y+b)/2)
    if abs(angle) > math.radians(73):
        return None
    inward = math.degrees(angle)*(1-k)
    weight = max(0., min(1., (inward+5)/15, (73-inward)/10)) if k != 1 else 0.
    ray = origin_dir(k, angle+math.radians(bias[k]*weight))
    extra = {}
    near = meta.get('near02')
    if near is not None:
        if (k!=1 or meta.get('bayes',{}).get('accepted') is not True or
                meta.get('detection_eye')!='raw_L' or near.get('frame')!=str(stamp) or
                near.get('method')!='near02'):
            diag['reason']='frame_mismatch'
            return None
        # Withhold both the ray and XY from the UWB fusion consumer.
        point = ray = None
        extra['stereo02'] = near
        diag.update(reason='no_depth',method='near02',support=near['support'])
    else:
        confirmed = meta.get('bayes',{}).get('accepted') is True
        point = locate_frame(k, pair, dict(xyxy=box, confidence=meta['instant_score']), rescue, stamp, diag,
                             hull_fallback=(k==1 and confirmed), patch_fallback=confirmed)
    if point and diag.get('method')=='hull02':
        # Only PureStereoVessel consumes this extension. Never change the radio fusion input.
        extra['stereo02'] = dict(frame=str(stamp),method='hull02',support=diag['support'],eye_m=point['eye_m'],
                                 xy=[point['x'],point['y']])
        diag['reason'] = diag['initial_reason']
        point = None
    elif point and diag.get('method')=='patch_range':
        # Bind evidence to this exposure and identity. The radio path sees the original miss.
        extra['stereo_patch'] = dict(frame=str(stamp),camera=k+1,track=meta.get('camera_track'),
                                     method='patch_range',eye_m=point['eye_m'],xy=[point['x'],point['y']],
                                     wide=diag['wide'],support=diag['support'],votes=diag['votes'],rows=diag['rows'],span=diag['span'])
        diag['reason'] = diag['initial_reason']
        point = None
    # 维持原来的融合接口。纯双目额外校验物理通道、原始帧和真实轨迹。
    return dict(ts=meta['ts'], score=meta['instant_score'], ray=ray,
                camera=k+1, frame=str(stamp), track=meta.get('camera_track'), stream=STREAM,
                engine_sha=meta.get('engine_sha'), observed=True, calibration=CALIBRATION,
                optical=point.get('optical') if point else None,
                xy=[point['x'], point['y']] if point else None, box=box, **extra)


def snapshot(task, info, measured, data, rescue, ranges, clock):
    if task[0] != 'vessel' or not task[1]:
        return None
    out = dict(request=task[1][0], generation=task[1][1], views=[None]*3,
               diagnostics=[None, {'reason':'stale'}, {'reason':'stale'}])
    if 0 in ranges.views:
        p = ranges.views[0].probe
        # The primary detector publishes a rectified, inverted raw-left box.
        out['rect'] = dict(fx=float(p.focal/p.work_size[0]), cx=float(p.center[0]/p.work_size[0]),
                           cy=float(p.center[1]/p.work_size[0]), rotation=p.rotation.T.tolist())
    for k in (1, 2):
        if data[k] and 0 <= clock()-data[k][0] <= 350000000 and data[k][0] >= task[2]:
            try:
                out['views'][k] = side_view(k, info[k], measured[k], data[k], rescue, out['diagnostics'][k])
            except (cv2.error, ValueError, ArithmeticError, TypeError, KeyError, IndexError) as exc:
                out['diagnostics'][k] = dict(reason='measurement_error', error=type(exc).__name__)
    out['at'] = clock()//1000000
    return out
