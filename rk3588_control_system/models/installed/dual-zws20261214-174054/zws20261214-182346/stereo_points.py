"""Display coordinates only. Origin: midpoint of the 02 front plate, +X starboard, +Y bow."""
import math

# 2026-12-16 M4 plate fit: 20 cover screws, symmetric mounting assumed.
# These are photo estimates, not a measured optical-to-body calibration.
MOUNTS = ((-.184, -.184, -67.6), (0., 0., 0.), (.184, -.184, 67.6))


def main_position(ray, ground_m, pitch, baseline):
    """Use the same rectified center ray and horizontal range as MainVesselRange.
    The raw left sensor is physically on the right when the pair is inverted.
    Intersect the ray (offset by half the baseline) with the horizontal range circle.
    """
    forward = math.cos(pitch) + float(ray[1])*math.sin(pitch)
    lateral = -float(ray[0])
    if forward <= 0 or not 0.25 <= ground_m <= 5:
        return None
    h = baseline/2
    length2 = lateral*lateral + forward*forward
    radicand = length2*ground_m**2 - (h*forward)**2
    if radicand <= 0:
        return None
    z = (math.sqrt(radicand) - h*lateral) / length2
    return [h+z*lateral, z*forward]


def boat_position(index, right, forward):
    dx,dy,angle = MOUNTS[index]
    a=math.radians(angle)
    c,s=math.cos(a),math.sin(a)
    return round(dx+c*right+s*forward,3), round(dy-s*right+c*forward,3)


def observation(index, meta, now_ms):
    if not meta or not 0 <= now_ms-meta['ts'] < 1000:
        return None
    xy=meta.get('camera_xy')
    if (meta.get('target')!='vessel' or meta['state']!='detected'
            or meta.get('tracking_state')!='observed' or meta.get('range_test')!='target'
            or not .60<=meta.get('score',0)<=1 or not xy or len(xy)!=2
            or not all(map(math.isfinite,xy)) or xy[1]<=0 or math.hypot(*xy)>5.05):
        return None
    x,y=boat_position(index,*xy)
    return {'x':x,'y':y}


def packet(info,now_ms):
    assert len(info)==3
    return [{'ts':row['ts'],'xy':observation(k,row,now_ms)} if row else None
            for k,row in enumerate(info)]
