"""Preview JPEG metadata only. No observation publisher, camera handle or control API."""
from concurrent.futures import ThreadPoolExecutor, wait
import json
import math
import time

import cv2
import numpy as np
from stereo_depth_probe import StereoProbe


class MainProbe(StereoProbe):
    """02 is a pinhole camera. Keep its validated projection and positive disparity."""
    def __init__(self, path):
        cfg = json.loads(path.read_bytes())
        if (cfg['model'] != 'pinhole' or cfg['translation_unit'] != 'm'
                or cfg['image_size_per_eye'] != [1280, 720]
                or cfg['capture']['physical_left_half'] != 1
                or 'VID_1BCF&PID_0B15' not in cfg['capture']['camera']):
            raise ValueError('wrong camera profile')
        self.work_size = (640, 360)
        m = {k: np.asarray(v, dtype=np.float64) for k, v in cfg['matrices'].items()}
        self.rotation = m['R1']
        self.baseline = -m['P2'][0, 3] / m['P2'][0, 0]
        if not (0 < self.baseline < .2 and math.isclose(self.baseline, cfg['baseline_m'])
                and np.allclose(m['P1'][:, :3], m['P2'][:, :3])):
            raise ValueError('invalid main stereo projection')
        proj = np.diag([.5, .5, 1.]) @ m['P1'][:, :3]
        self.focal, self.center = proj[0, 0], proj[:2, 2]
        self.left_maps, self.right_maps = (
            cv2.initUndistortRectifyMap(m['K'+i], m['D'+i], m['R'+i], proj,
                                        self.work_size, cv2.CV_16SC2) for i in ('1', '2'))
        self.num_disparities = math.ceil(self.focal*self.baseline/.25/16)*16
        if not 0 < self.num_disparities < self.work_size[0]//2:
            raise ValueError('invalid disparity search')
        self.left_matcher = self.matcher(0)
        self.right_matcher = self.matcher(1-self.num_disparities)
        self._gpu_pipeline = None
        self._gpu_disabled = False


def vertical_shift(left, right):
    """Check the shared side rectification using distinctive, mutual matches."""
    orb = cv2.ORB_create(nfeatures=420, fastThreshold=12)
    a, da = orb.detectAndCompute(left, None)
    b, db = orb.detectAndCompute(right, None)
    if da is None or db is None:
        return None
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db)
    offsets = []
    for m in matches:
        x, y = a[m.queryIdx].pt
        u, v = b[m.trainIdx].pt
        if m.distance <= 44 and 0 < x-u < 64 and abs(y-v) <= 12:
            offsets.append(y-v)
    if len(offsets) < 10:
        return None
    dy = float(np.median(offsets))
    if abs(dy) > 8 or np.mean(np.abs(np.asarray(offsets)-dy) <= 2) < .65:
        return None
    return round(dy)


class RangeView:
    def __init__(self, probe, index):
        self.probe, self.index = probe, index
        # Rectified sample -> unrotated sensor -> upright model coordinates.
        x, y = cv2.convertMaps(*probe.left_maps, cv2.CV_32FC1)
        self.x, self.y = 1279-x, 719-y
        self.center = np.nonzero((abs(self.x-639.5)<75) & (abs(self.y-359.5)<75))
        if index == 2:
            x, y = cv2.convertMaps(*probe.right_maps, cv2.CV_32FC1)
            self.rx, self.ry = 1279-x, 719-y

    def prepare(self, pair):
        p = self.probe
        # 01 and 03 share stereo optics. Keep the image alignment check
        # separate from mount pose and the 01-specific range correction.
        pipeline = p._gpu()
        rectified = pipeline.rectify_gray(pair) if pipeline is not None and pipeline.gpu is not None else None
        if rectified is not None:
            left, right = rectified
        else:
            left, right = (cv2.remap(cv2.cvtColor(eye, cv2.COLOR_BGR2GRAY), *maps, cv2.INTER_LINEAR)
                           for eye, maps in zip(np.hsplit(pair, 2), (p.left_maps, p.right_maps)))
        dy = vertical_shift(left, right) if self.index == 2 else 0
        if dy is None:
            return None
        if dy:
            right = cv2.warpAffine(right, np.float32([[1,0,0],[0,1,dy]]), p.work_size)
        return left, right, dy

    def match(self, prepared, box, other):
        if prepared is None:
            return None, None
        left, right, dy = prepared
        # Match only the current frame's region. Include the search interval
        # on both sides for the reverse check, then restore full coordinates.
        rows, cols = self.region(box, other)
        if len(rows) < 80:
            return None, dy
        p = self.probe
        margin = p.num_disparities+12
        yshift = dy if other else 0
        y1, y2 = max(0, int(rows.min())+yshift-12), int(rows.max())+yshift+13
        x1, x2 = max(0, int(cols.min())-margin), int(cols.max())+margin+1
        crop = np.s_[y1:y2,x1:x2]
        a, b = left[crop], right[crop]
        if a.shape[1] <= p.num_disparities+5 or a.shape[0] < 8:
            return None, dy
        forward = np.zeros(left.shape, np.float32)
        reverse = np.zeros(left.shape, np.float32)
        pipeline = p._gpu()
        if pipeline is not None and pipeline.matcher is not None:
            try:
                forward[crop], reverse[crop] = pipeline.matcher(a, b)
            except (OSError, ValueError, RuntimeError, AttributeError) as exc:
                p._gpu_disabled = True
                print(f'VPI range disparity failed, CPU SGBM fallback: {exc}', flush=True)
                forward[crop] = p.left_matcher.compute(a, b)/16.
                reverse[crop] = p.right_matcher.compute(b, a)/16.
        else:
            forward[crop] = p.left_matcher.compute(a, b)/16.
            reverse[crop] = p.right_matcher.compute(b, a)/16.
        return (forward, reverse), dy

    def measure(self, prepared, box, other):
        result = self.match(prepared, box, other)
        return self.read(result, box, other), result[1]

    def region(self, box, other):
        if box is None:
            return self.center
        a, b, c, d = box
        dx, dy = .12*(c-a), .12*(d-b)
        x,y = (self.rx,self.ry) if other else (self.x,self.y)
        return np.nonzero((x >= a+dx) & (x < c-dx) & (y >= b+dy) & (y < d-dy))

    def read(self, result, box, other=False):
        disparities, dy = result
        if disparities is None:
            return None
        region = self.region(box, other)
        if other:
            # A 03 supplemental hit is on the raw right sensor. Map that
            # footprint to the matching left pixels using reverse disparity.
            rows, cols = region
            rows = rows+dy
            h,w = disparities[1].shape
            ok = (rows >= 0) & (rows < h)
            rows,cols = rows[ok],cols[ok]
            reverse = disparities[1][rows, cols]
            cols = np.rint(cols-reverse).astype(int)
            ok = (cols >= 0) & (cols < w) & (reverse < 0) & (reverse > -self.probe.num_disparities)
            rows,cols,reverse = rows[ok],cols[ok],reverse[ok]
            ok = np.abs(disparities[0][rows,cols]+reverse) <= .75
            region = np.unravel_index(np.unique(rows[ok]*w+cols[ok]), (h,w))
        if len(region[0]) < 80:
            return None
        xyz = self.probe.measure_disparities(*disparities, region)
        if self.index == 0 and box is not None:
            # Only the existing 01 rig has the measured 480px vessel correction.
            from stereo_vessel_worker import correct_vessel_depth
            xyz = correct_vessel_depth(xyz, self.probe.focal * self.probe.baseline)
        if xyz is not None and .25 <= math.hypot(*xyz) <= 5:
            # Positive raw X points left after the sensor's 180-degree mounting.
            # Depth is relative to the original first sensor, not the rig center.
            return (round(math.hypot(*xyz), 2), [float(self.probe.baseline)*.5-xyz[0], xyz[2]])


class PreviewRanges:
    """At most one job per calibrated pair. Never join results across frames."""
    def __init__(self, directory):
        self.pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix='preview-depth')
        self.jobs, self.views, self.pending = {}, {}, {}
        def side():
            return StereoProbe(directory/'stereo-usb-1280x720.npz', (480,270))
        factories = [side, lambda: MainProbe(directory/'manta-main-1280x720.json'), side]
        for k, create in enumerate(factories):
            try:
                self.views[k] = RangeView(create(), k)
            except Exception as err:
                print('Preview calibration unavailable', k+1, err, flush=True)

    def start(self, data):
        for k, view in self.views.items():
            if k==1 or data[k] is None:  # 02 has its own sparse target matcher.
                continue
            stamp, pair = data[k]
            if pair.shape != (720,2560,3) or not 0 <= time.time_ns()-stamp < 400_000_000:
                continue
            old = self.jobs.get(k)
            if old and (old[0] == stamp or not old[1].done()):
                continue
            self.jobs[k] = stamp, self.pool.submit(view.prepare, pair)

    def annotate(self, k, stamp, meta, raw_box):
        # Do not publish a background or center reading as a vessel point.
        meta['range_test'] = 'uncalibrated'
        if k not in self.views:
            return
        if k in (0, 2):
            meta['range_profile'] = 'shared_side'
        if not 0 <= time.time_ns()-stamp < 500_000_000:
            meta['range_test'] = 'expired'
            return
        target = meta.get('tracking_state') == 'observed' and meta['state'] == 'detected'
        other = k == 2 and meta.get('display_eye') == 'left'
        if other and target:
            raw_box = meta.get('preview_box')
        if not target or raw_box is None or meta.get('target')!='vessel':
            meta['range_test'] = 'waiting'
            return
        meta['range_test'] = 'target'
        job = self.jobs.get(k)
        if not job or job[0] != stamp or not job[1].done():
            meta['range_test'] = 'waiting'
            return
        old = self.pending.get(k)
        if old and not old[0].done():
            meta['range_test'] = 'waiting'
            return
        if job[1].exception():
            meta['range_test'] = 'error'
            print('Preview rectification unavailable', k+1, job[1].exception(), flush=True)
            return
        future = self.pool.submit(self.views[k].measure, job[1].result(), raw_box if target else None, other)
        self.pending[k] = future, meta

    def annotate_main(self, pair, stamp, meta, observation, main_range):
        """Schedule the 02 target measurement on the shared depth pool.

        02 used to run ``MainVesselRange.annotate`` on the display thread while
        03 used a worker future.  Submitting 02 here gives both calibrated pairs
        the same frame-scoped worker scheduling and lets their OpenCV matching
        overlap.
        """
        meta['range_test'] = 'uncalibrated'
        if not 0 <= time.time_ns()-stamp < 500_000_000:
            meta['range_test'] = 'expired'
            return
        target = (meta.get('tracking_state') == 'observed'
                  and meta.get('state') == 'detected'
                  and meta.get('target') == 'vessel')
        if not target or not observation or not observation.get('measured_box'):
            meta['range_test'] = 'waiting'
            return
        old = self.pending.get(1)
        if old and not old[0].done():
            meta['range_test'] = 'waiting'
            return
        meta['range_test'] = 'target'
        future = self.pool.submit(main_range.annotate, pair, stamp, meta, observation)
        self.pending[1] = future, meta

    def finish(self, info):
        jobs = [(k, f, m) for k,(f,m) in self.pending.items() if m is info[k]]
        if not jobs:
            return
        wait([f for _,f,_ in jobs], timeout=.065)
        for k, f, meta in jobs:
            if not f.done():
                meta['range_test'] = 'waiting'
                continue
            if f.exception():
                meta['range_test'] = 'error'
                print('Preview range unavailable', k+1, f.exception(), flush=True)
                continue
            if k == 1:
                # MainVesselRange.annotate mutates the exact metadata object
                # after its worker has validated the frame and target.
                f.result()
                continue
            measurement, dy = f.result()
            if k == 2:
                if dy is None:
                    meta['range_test'] = 'alignment'
                    continue
                meta['vertical_shift_px'] = dy
            if measurement is not None:
                meta['range_m'],meta['camera_xy'] = measurement
