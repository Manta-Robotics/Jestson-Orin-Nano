"""Only for indoor manual range preview. Never synthesize a 3-D transform."""
import hashlib
import json
from functools import lru_cache
from pathlib import Path

from rig_geometry import CAL


@lru_cache(maxsize=1)
def manual_profiles():
    # None means legacy reference rig. An invalid or measured rig must not
    # silently mix local planar points with a measured 3-D coordinate frame.
    try:
        rig = json.loads((CAL/'stereo-rig.json').read_bytes())
        if rig.get('mode') != 'reference':
            return {}
        spec = rig.get('manual_range_calibration')
        if spec is None:
            return None
        planar = Path(__file__).with_name('manta_preview_xy.json').read_bytes()
        if (spec['schema'] != 1 or spec['usage'] != 'manual_preview_only'
                or spec['control_eligible'] is not False or spec['size_px'] != [1280, 720]
                or spec['origin'] != 'each_stereo_midpoint'
                or spec['planar_model_sha256'] != hashlib.sha256(planar).hexdigest()):
            return {}
        rows = spec['cameras']
        if set(rows) != {'01','02','03'}:
            return {}
        for key, row in rows.items():
            if row['origin'] != key+'_midpoint' or row['reference'] != 'vessel_center':
                return {}
            if key == '02':
                continue
            if not (len(row['angles']) == len(row['gains']) >= 1
                    and all(-1 < t < 1 for t in row['angles'])
                    and all(a < b for a,b in zip(row['angles'],row['angles'][1:]))
                    and all(.35 < g < 1.7 for g in row['gains'])
                    and .10 < row['span_m'] < .26 and -25 < row['dy'] < 25
                    and .40 < row['min_m'] < row['max_m'] < 1.50
                    and 0 <= row['min_px'] < row['max_px'] <= 180
                    and len(row['crops']) == 2):
                return {}
            for width, shift, roll, mirror in row['crops']:
                if not (type(width) is int and type(shift) is int and 480 <= width <= 1280
                        and width + 2*abs(shift) <= 1280 and abs(roll) <= 15
                        and type(mirror) is bool):
                    return {}
        return rows
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {}

