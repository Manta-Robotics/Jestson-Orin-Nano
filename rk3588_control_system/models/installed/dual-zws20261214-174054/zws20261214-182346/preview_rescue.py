"""Preview only. Never publish a control observation or reuse an older pair."""
import math
import time


class PreviewRescue:
    def __init__(self, main_path, side_path):
        self.matcher = None
        self.cache = [None, None, None]
        self.last_error = None
        try:
            from stereo_rescue import StereoRescue
            self.matcher = StereoRescue(main_path, side_path)
            print('MANTA stereo rescue ready (display only)', flush=True)
        except Exception as error:
            self._error(error)

    def _error(self, error):
        key = (type(error).__name__, str(error)[:180])
        if self.last_error != key:
            print('Stereo rescue unavailable', *key, flush=True)
            self.last_error = key

    def annotate(self, k, stamp, pair, meta, box, task):
        """Only the measured first-eye vessel box may seed a secondary match."""
        if (self.matcher is None or not box or not meta or
                not (task[0] == 'manual' or (task[0] == 'vessel' and k in (1, 2))) or
                stamp < task[2] or meta.get('ts') != stamp // 1_000_000 or
                meta.get('target') != 'vessel' or meta.get('state') != 'detected' or
                meta.get('tracking_state') != 'observed' or 'display_eye' in meta or
                meta.get('range_test') not in ('target', 'alignment') or
                meta.get('camera_xy') is not None or meta.get('range_m') is not None or
                meta.get('main_ground_m') is not None or
                not .60 <= (meta.get('score') or 0) <= 1 or
                not 0 <= time.time_ns() - stamp < 420_000_000 or
                pair.shape != (720, 2560, 3)):
            return
        try:
            key = (task, stamp, tuple(box))
            cached = self.cache[k]
            if cached is not None and cached[0] == key:
                match = cached[1]
            else:
                match = self.matcher.measure(k, pair, box)
                self.cache[k] = (key, match)
            if not match or not 0 <= time.time_ns() - stamp < 500_000_000:
                return
            value, xy = match['m'], match['camera_xy']
            if (not .25 <= value <= 5 or not xy or len(xy) != 2 or
                    not all(math.isfinite(x) for x in xy) or xy[1] <= 0 or
                    math.hypot(*xy) > 5.05):
                return
            meta.update(range_m=value, camera_xy=xy, range_test='target',
                        range_method='rescue_' + match['method'],
                        range_support=match['support'])
            if k == 1:
                meta['main_ground_m'] = value
        except Exception as error:
            self._error(error)
