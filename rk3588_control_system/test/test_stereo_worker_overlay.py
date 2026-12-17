"""Synthetic frames only. No devices, live files, model, or background tasks."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import stereo_vessel_worker as worker
from stereo_worker_overlay import preview_marker, vessel_marker, worker_overlay

VIEWS = ROOT / 'models/installed/dual-zws20261214-174054/zws20261214-182346/stereo_views.py'
spec = importlib.util.spec_from_file_location('overlay_test_views', VIEWS)
views = importlib.util.module_from_spec(spec)
spec.loader.exec_module(views)
EPOCH = ('worker-request', 3)
STAMP = 17_000_000_000
TASK = ('vessel', EPOCH, STAMP - 10_000_000)
OUTLINE = np.array([[99., 159.], [399., 359.], [300., 200.]])


class DisplayOverlay(unittest.TestCase):
    def test_four_targets_and_three_states_round_trip(self):
        targets = ('vessel', 'swimmer', 'swim_cap', 'face')
        for target in targets:
            for state, confidence, missed, age in [('observed', .87231, 0, 0), ('weak', .22, 0, 0),
                                                   ('predicted', None, 1, 0), ('predicted', None, 5, 500)]:
                with self.subTest(target=target, state=state, missed=missed):
                    annotation = dict(xyxy=[99, 159, 399, 359], confidence=confidence, tracking_state=state,
                                      tracking_score=.67, missed_frames=missed, prediction_age_ms=age)
                    marker = preview_marker(OUTLINE, confidence, STAMP, EPOCH, target, annotation)
                    header = bytes.fromhex('ffd8') + marker
                    self.assertLessEqual(len(header), 256)
                    expected = dict(box=[880, 360, 1181, 561], target=target, tracking_state=state,
                                    tracking_score=.67, missed_frames=missed, prediction_age_ms=age)
                    if confidence is not None:
                        expected['score'] = confidence
                    self.assertEqual(worker_overlay(header, STAMP, target, EPOCH), expected)
                    for other in targets:
                        if target != other:
                            self.assertEqual(worker_overlay(header, STAMP, other, EPOCH), {})

    def test_invalid_measurements_and_predictions_are_omitted(self):
        predicted = dict(confidence=None, tracking_state='predicted', tracking_score=.55,
                         missed_frames=1, prediction_age_ms=70)
        observed = dict(confidence=.91, tracking_state='observed', tracking_score=1.,
                        missed_frames=0, prediction_age_ms=0)
        for annotation, changes in [
                (predicted, [{'missed_frames': n} for n in [0, -1, 6, True, 1.5]] +
                            [{'prediction_age_ms': n} for n in [-1, 500.01, np.nan, np.inf]] +
                            [{'confidence': .91}, {'tracking_state': 'weak'}]),
                (observed, [{'confidence': n} for n in [None, -1, 1.01, np.nan, 'high', True]] +
                           [{'tracking_score': n} for n in [-1, 1.01, np.inf, np.nan, None]] +
                           [{'missed_frames': 1}, {'prediction_age_ms': 1}, {'tracking_state': 'lost'}])]:
            for change in changes:
                with self.subTest(change=change):
                    item = {**annotation, **change}
                    self.assertEqual(preview_marker(OUTLINE, item['confidence'], STAMP, EPOCH, 'face', item), b'')
        for bad in [None, (), ('', 1), ('x'*129, 1), ('x', True), ('x', -1), ('x', 2**64)]:
            self.assertEqual(preview_marker(OUTLINE, .91, STAMP, bad, 'vessel'), b'')
        for stamp in [0, -1, 2**64, True]:
            self.assertEqual(preview_marker(OUTLINE, .91, stamp, EPOCH, 'vessel'), b'')
        self.assertEqual(preview_marker(OUTLINE, .91, STAMP, EPOCH, 'unknown'), b'')

    def test_truncation_or_corruption_cannot_reuse_a_marker(self):
        header = bytes.fromhex('ffd8') + vessel_marker(OUTLINE, .88, STAMP, EPOCH)
        for i in range(len(header)):
            damaged = bytearray(header)
            damaged[i] ^= 1
            self.assertEqual(worker_overlay(damaged, STAMP, 'vessel', EPOCH), {})
            self.assertEqual(worker_overlay(header[:i], STAMP, 'vessel', EPOCH), {})
        self.assertEqual(worker_overlay(header, STAMP, 'vessel', ('other', 3)), {})
        self.assertEqual(worker_overlay(header, STAMP, 'vessel', ('worker-request', 4)), {})
        self.assertEqual(worker_overlay(bytes(256) + header, STAMP, 'vessel', EPOCH), {})

    def test_worker_frame_is_unpainted_and_never_becomes_a_point_without_range(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'front.jpg'
            pair = np.zeros((720, 2560, 3), np.uint8)
            worker.publish_preview(pair, path, STAMP / 1e6, OUTLINE, .82, 'vessel', EPOCH)
            self.assertLessEqual(path.stat().st_size, 80 * 1024)
            with patch.object(views, 'FRONT', path), patch.object(views.time, 'time_ns', return_value=STAMP + 1):
                stamp, image, header = views.front()
            self.assertEqual(stamp, STAMP)
            self.assertEqual(int(image.max()), 0)
            meta = views.view_meta(0, 42, stamp, TASK, header, None)
            self.assertEqual(meta, {'frame': 42, 'ts': 17000, 'state': 'worker', 'target': 'vessel',
                                    'box': [880, 360, 1181, 561], 'score': .82,
                                    'tracking_state': 'observed', 'tracking_score': .82,
                                    'missed_frames': 0, 'prediction_age_ms': 0})
            # The public payload has three point slots and no JPEG, raw boxes or predicted positions.
            points = views.packet([meta,None,None],17000)
            self.assertEqual(points, [{'ts':17000, 'xy':None},None,None])
            self.assertNotIn('box',json.dumps(points))
            worker.publish_preview(pair, path, STAMP / 1e6 + 1, None, None, 'vessel', EPOCH)
            self.assertFalse(path.read_bytes().startswith(b'\xff\xd8\xff\xef'))

    def test_face_worker_uses_same_unpainted_frame_for_predictions(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'front.jpg'
            pair = np.zeros((720, 2560, 3), np.uint8)
            worker.publish_preview(pair, path, STAMP / 1e6, OUTLINE, .91, 'face', EPOCH)
            data = path.read_bytes()
            self.assertEqual(worker_overlay(data[:256], STAMP, 'face', EPOCH)['score'], .91)
            self.assertEqual(int(cv2.imdecode(np.frombuffer(data, np.uint8), 1).max()), 0)
            annotation = dict(xyxy=[99, 159, 399, 359], confidence=None, tracking_state='predicted',
                              tracking_score=.43, missed_frames=4, prediction_age_ms=395)
            worker.publish_preview(pair, path, STAMP / 1e6 + 1, OUTLINE, None, 'face', EPOCH, annotation)
            data = path.read_bytes()
            meta = views.view_meta(0, 43, STAMP + 1000000, ('face', EPOCH, STAMP), data[:256], None)
            self.assertEqual(meta['tracking_state'], 'predicted')
            self.assertEqual(meta['target'], 'face')
            self.assertNotIn('score', meta)
            self.assertEqual(int(cv2.imdecode(np.frombuffer(data, np.uint8), 1).max()), 0)

    def test_remap_and_longest_request_fit_header(self):
        yy, xx = np.indices((720, 1280), dtype=np.float32)
        outline = worker.raw_box_outline([99, 159, 399, 359], (xx, yy))
        epoch = ('a'*128, 0)
        marker = vessel_marker(outline, .91, STAMP, epoch)
        header = bytes.fromhex('ffd8') + marker
        self.assertLessEqual(len(header), 192)
        self.assertEqual(worker_overlay(header, STAMP, 'vessel', epoch)['box'], [880, 360, 1181, 561])

    def test_wrong_epoch_timestamp_and_invalid_bounds_never_reuse_a_box(self):
        header = b'\xff\xd8' + vessel_marker(OUTLINE, .7, STAMP, EPOCH)
        for task in [('face', EPOCH, 0), ('swim_cap', EPOCH, 0), ('swimmer', EPOCH, 0),
                     ('vessel', ('different', 3), 0), ('vessel', (EPOCH[0], 4), 0),
                     ('vessel', EPOCH, STAMP+1), ('unknown', None, 0)]:
            self.assertNotIn('box', views.view_meta(0, 2, STAMP, task, header, None))
        self.assertEqual(worker_overlay(header, STAMP+1, 'vessel', EPOCH), {})
        self.assertEqual(worker_overlay(header[:-1], STAMP, 'vessel', EPOCH), {})
        for points in [OUTLINE+2000, OUTLINE*np.nan, []]:
            self.assertEqual(vessel_marker(points, .6, STAMP, EPOCH), b'')

    def test_independent_view_results_and_deadlines(self):
        off = (None, ('idle', 4), 0)
        self.assertFalse(any(views.preview_enabled(k, off) for k in views.CHANNELS))
        self.assertEqual(views.wait_budget([(STAMP,None)]*3,off,STAMP),0.)
        manual = ('manual', ('idle', 4), 0)
        hit = (STAMP, 'detected', {'xyxy': [30, 40, 60, 100], 'confidence': .75}, manual)
        for index in (0, 1):
            self.assertEqual(views.view_meta(index, 2, STAMP, manual, b'', hit)['box'], [30, 40, 60, 100])
            self.assertNotIn('box', views.view_meta(index, 3, STAMP+1, manual, b'', hit))
            self.assertNotIn('box', views.view_meta(index, 2, STAMP, TASK, b'', hit))
        data = [(STAMP-480_000_000, None), (STAMP-100_000_000, None)]
        self.assertEqual(views.wait_budget(data, manual, STAMP), .20)
        with patch.object(views, 'results', [None, (data[1][0], 'no_target', None, manual)]):
            self.assertEqual(views.wait_budget(data, manual, STAMP), 0.)
        self.assertEqual(views.wait_budget(data, TASK, STAMP), 0.)
        self.assertEqual(views.wait_budget(data, ('vessel', EPOCH, 0), STAMP), .20)
        self.assertEqual(views.wait_budget(data, ('face', EPOCH, 0), STAMP), 0.)


if __name__ == '__main__':
    unittest.main()
