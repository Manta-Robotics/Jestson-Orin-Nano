"""Preview demand and teardown with synthetic tasks, no camera, weights or GPU."""
import contextlib
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

# Keep extension modules singletons outside the temporary module dictionary.
import cv2  # noqa: F401
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'models/installed/dual-zws20261214-174054/zws20261214-182346/stereo_views.py'
IDLE = (None, ('idle', 0), 0)
MANUAL = ('manual', ('preview', 1), 1)
AUTO = ('vessel', ('follow', 2), 2)
SWIM = ('swimmer', ('follow', 3), 3)
UNKNOWN = ('unknown', None, 0)


def load_views():
    # Neither camera calibration nor neural-network packages are test inputs.
    spec = importlib.util.spec_from_file_location('resource_test_views', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    paths = list(sys.path)
    try:
        with patch.dict(sys.modules, stereo_points=NS(packet=None),
                        vessel_measurements=NS(snapshot=None),
                        ultralytics=None, torch=None, tensorrt=None):
            spec.loader.exec_module(module)
    finally:
        sys.path[:] = paths
    return module


class Files:
    def __init__(self):
        self.reads = 0
        self.blob = b'synthetic'
        self.digest = hashlib.sha256(self.blob).hexdigest()

    def __truediv__(self, name):
        self.reads += 1
        if name == 'vessel.engine':
            return NS(read_bytes=lambda: self.blob)
        if name == 'engine_check.json':
            return NS(read_text=lambda: json.dumps(dict(engine_sha256=self.digest)))
        raise AssertionError(name)


class DualContexts(unittest.TestCase):
    def setUp(self):
        self.v = v = load_views()
        v.MODEL, v.CALIBRATED_DIR = Files(), Files()
        v.CALIBRATED_DIR.blob = b'calibrated'
        v.PRIMARY_SHA = v.MODEL.digest
        v.CALIBRATED_SHA = hashlib.sha256(v.CALIBRATED_DIR.blob).hexdigest()
        self.new = Mock()
        self.ctx = patch.dict(sys.modules, fast_preview=NS(PreviewDetector=self.new))
        self.ctx.start()
        self.addCleanup(self.ctx.stop)

    def test_vessel_models_validate_and_close_both_contexts(self):
        v = self.v
        primary, calibrated, child_primary, child_cal = (Mock() for _ in range(4))
        self.new.side_effect = [primary, calibrated, child_primary, child_cal]
        root = v.VesselModels(v.MODEL/'vessel.engine')
        root.validate()
        child = v.VesselModels(None, root)
        self.assertIs(child.primary, child_primary)
        self.assertIs(child.calibrated, child_cal)
        self.assertEqual([r.args for r in self.new.call_args_list[2:]], [(None, primary), (None, calibrated)])
        child.close()
        for obj in (child_primary, child_cal):
            obj.close.assert_called_once()
        for obj in (primary, calibrated):
            obj.validate.assert_called_once()
            obj.close.assert_not_called()
        root.close()
        for obj in (primary, calibrated):
            obj.close.assert_called_once()

    def test_wrong_reference_never_opens_an_engine(self):
        v = self.v
        v.CALIBRATED_DIR.blob = b'bad-reference'
        with self.assertRaisesRegex(RuntimeError, 'Wrong vessel engine'):
            v.VesselModels(v.MODEL/'vessel.engine')
        self.new.assert_not_called()

    def test_partial_setup_releases_first_context(self):
        v = self.v
        primary = Mock()
        self.new.side_effect = [primary, RuntimeError('second unavailable')]
        with self.assertRaisesRegex(RuntimeError, 'second unavailable'):
            v.VesselModels(v.MODEL/'vessel.engine')
        primary.close.assert_called_once()


class PreviewResources(unittest.TestCase):
    def setUp(self):
        self.v = v = load_views()
        v.MODEL = Files()
        v.frame_log = Mock()
        self.feed = NS(closed=False, reset=Mock(), submit=Mock())
        self.auto = v.AutoFrames()
        self.auto.take = Mock(return_value=None)
        self.detector = v.VesselModels = Mock()
        self.tracker = Mock()
        self.lab = Mock()
        self.lane = Mock(side_effect=lambda eye, side: NS(detect=eye, last=[-1]*3, history={}))
        self.modules = dict(three_stereo=NS(ThreeStereo=self.lane),
                            fast_preview=NS(PreviewDetector=self.detector),
                            stereo_lab=NS(LabPreview=self.lab),
                            stereo_vessel_tracker=NS(VesselTracker=self.tracker),
                            ultralytics=None, torch=None, tensorrt=None)
        self.error = io.StringIO()

    def drive(self, *tasks, streams='1'):
        # One scheduler tick per task, virtual clock only, no background worker.
        states = []
        v = self.v
        v.current_task = tasks[0]
        def advance(_):
            states.append(v.model_state)
            if len(states) == len(tasks):
                self.feed.closed = True
            else:
                v.current_task = tasks[len(states)]
        v.time = NS(monotonic=lambda: len(states)*10, sleep=advance, time_ns=lambda: 1_000_000_000)
        with patch.dict(sys.modules, self.modules), patch.dict(os.environ, MANTA_VESSEL_GPU_STREAMS=streams), \
                contextlib.redirect_stderr(self.error):
            v.detect(self.auto, self.feed)
        self.assertEqual(len(states), len(tasks), self.error.getvalue())
        return states

    def test_no_imports_or_engine_io_on_idle_recording_or_other_target(self):
        for name in self.modules:
            self.modules[name] = None
        v = self.v
        for k in (1, 2):
            self.assertTrue(v.capture_needed(k, NS(requested=lambda: True)))
            self.assertFalse(v.capture_needed(k, None))
        self.assertEqual(self.drive(UNKNOWN, IDLE, SWIM, ('face', ('a', 4), 4)), ['paused']*4)
        self.assertEqual(v.MODEL.reads, 0)
        self.assertEqual(self.error.getvalue(), '')
        self.auto.take.assert_not_called()
        self.feed.submit.assert_not_called()

    def test_manual_auto_transition_keeps_engine_and_drops_old_hits(self):
        v = self.v
        v.results[:] = [('old',)]*3
        self.assertEqual(self.drive(IDLE, MANUAL, MANUAL, AUTO, SWIM),
                         ['paused','ready','ready','ready','paused'])
        self.assertEqual(v.MODEL.reads, 2)
        self.assertEqual(self.tracker.call_count, 3)
        self.assertEqual(self.lane.call_count, 3)
        self.assertEqual([c.args[0] for c in self.auto.take.call_args_list], [1, 2])
        self.assertEqual(v.results, [None]*3)
        self.assertEqual(v.queue, [None]*3)
        self.lab.return_value.reset.assert_called_once_with(MANUAL)
        self.lab.return_value.workers.shutdown.assert_called_once_with(wait=True)
        self.detector.return_value.validate.assert_called_once()
        self.detector.return_value.close.assert_called_once()

    def test_automatic_never_imports_lab_releases_on_timeout_and_target_switch(self):
        self.modules['stereo_lab'] = None
        self.assertEqual(self.drive(AUTO, IDLE, IDLE, IDLE, AUTO, SWIM, AUTO),
                         ['ready','paused','paused','paused','ready','paused','ready'])
        self.assertEqual(self.detector.call_count, 3)
        self.assertEqual(self.detector.return_value.close.call_count, 3)
        self.assertEqual(self.v.MODEL.reads, 6)

    def test_hash_failure_stays_visible_no_reload_loop(self):
        self.v.MODEL.digest = 'wrong'
        self.assertEqual(self.drive(AUTO, AUTO, UNKNOWN, AUTO), ['error','error','paused','error'])
        self.assertEqual(self.v.MODEL.reads, 2)
        self.assertIn('vessel engine mismatch', self.error.getvalue())
        self.v.frame_log.put.assert_called_once()
        self.assertEqual(self.v.frame_log.put.call_args.args[0], 'preview_init_error')
        self.tracker.assert_not_called()
        self.detector.assert_not_called()

    def test_validation_failure_closes_once_then_new_request_can_load(self):
        self.detector.return_value.validate.side_effect = [RuntimeError('validation'), None]
        self.assertEqual(self.drive(AUTO, AUTO, MANUAL), ['error','error','ready'])
        self.assertEqual(self.detector.return_value.close.call_count, 2)
        self.auto.take.assert_not_called()
        self.assertIn('validation', self.error.getvalue())

    def test_cancellation_during_tracker_load_never_opens_engine(self):
        def changed():
            self.v.current_task = SWIM
            return Mock()
        self.tracker.side_effect = changed
        self.assertEqual(self.drive(AUTO), ['paused'])
        self.detector.assert_not_called()
        self.auto.take.assert_not_called()

    def test_cancellation_during_validation_never_dispatches(self):
        self.detector.return_value.validate.side_effect = lambda: setattr(self.v, 'current_task', IDLE)
        self.assertEqual(self.drive(AUTO), ['paused'])
        self.auto.take.assert_not_called()
        self.feed.submit.assert_not_called()
        self.detector.return_value.close.assert_called_once()

    def test_expired_frames_stay_off_control_path_after_cold_load(self):
        # Synthetic 500 ms old frames on all three channels should never reach
        # a detector. Auto mode publishes misses only on 02 and 03.
        stale = (500_000_000, np.zeros((1, 1, 3), np.uint8), 1)
        self.v.queue[:] = [stale]*3
        self.auto.take.return_value = stale
        self.assertEqual(self.drive(MANUAL, AUTO), ['ready', 'ready'])
        self.assertEqual([c.args[1] for c in self.v.frame_log.infer.call_args_list], [0, 1, 2, 1, 2])
        self.assertEqual([(c.args[1], c.args[3]['state'], c.args[4])
                          for c in self.feed.submit.call_args_list],
                         [(1, 'expired', None), (2, 'expired', None)])
        self.lab.return_value.process.assert_not_called()
        self.tracker.return_value.update.assert_not_called()

    def test_manual_resource_failure_does_not_disable_next_automatic_task(self):
        self.lab.side_effect = FileNotFoundError('synthetic manual asset')
        self.assertEqual(self.drive(MANUAL, MANUAL, AUTO), ['error', 'error', 'ready'])
        self.assertEqual(self.lab.call_count, 1)
        self.assertEqual(self.detector.return_value.close.call_count, 2)
        self.assertIn('synthetic manual asset', self.error.getvalue())

    def test_secondary_fallback_serial(self):
        second = self.v.SecondStream = Mock()
        second.side_effect = RuntimeError('synthetic second failure')
        self.assertEqual(self.drive(AUTO, streams='2'), ['ready'])
        self.assertEqual([c.args[0] for c in self.auto.take.call_args_list], [1, 2])
        self.assertIn('using serial inference', self.error.getvalue())

    def test_shared_secondary_drained_before_engine(self):
        order = []
        second = self.v.SecondStream = Mock()
        second.return_value.close.side_effect = lambda: order.append('secondary')
        self.detector.return_value.close.side_effect = lambda: order.append('main')
        self.assertEqual(self.drive(AUTO, SWIM, streams='2'), ['ready','paused'])
        second.return_value.start.assert_called_once()
        self.assertEqual(order, ['secondary', 'main'])
        self.assertEqual([c.args[0] for c in self.auto.take.call_args_list], [1])


if __name__ == '__main__':
    unittest.main()
