"""No camera or model access. Exercise the Jetson demand policy with synthetic inputs."""
from pathlib import Path
import sys
import unittest
from queue import SimpleQueue
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'models/installed/dual-zws20261214-174054/zws20261214-182346'))
import stereo_views as views
import stereo_vessel_worker as worker


class DemandTests(unittest.TestCase):
    def test_modes(self):
        base = dict(request_id='r', generation=4, target_type=None, requested_at_ms=100)
        for data, expected in [({}, []), ({'manual_points_since_ms': 101}, [0, 1, 2]),
                               ({'target_type': 'vessel'}, [1, 2]),
                               ({'target_type': 'face', 'manual_points_since_ms': 101}, []),
                               ({'target_type': 'swimmer'}, []), ({'target_type': 'swim_cap'}, [])]:
            task = views.task_snapshot({**base, **data})
            self.assertEqual([k for k in views.CHANNELS if views.preview_enabled(k, task)], expected)
        with patch.object(views, 'current_task', ('unknown', None, 0)):
            for index in [1, 2]:
                self.assertFalse(views.capture_needed(index, None))
                self.assertTrue(views.capture_needed(index, SimpleNamespace(requested=lambda: True)))
                self.assertFalse(views.preview_enabled(index, views.current_task))

    def test_front_worker_sample_is_measured_and_tied_to_the_current_task(self):
        task = ('vessel', ('a', 2), 50000000)
        row = dict(source='stereo', target_type='vessel', status='detected', task_request_id='a',
                   task_generation=2, depth_valid=True, position={'valid': True}, captured_at_ms=64.1,
                   model_confidence=.82, diagnostics=dict(frame='camera_optical_rdf', xyz_camera_m=[.3, 0, 2]))
        self.assertEqual(views.worker_meta(row, task, .1)['camera_xy'], [-.25, 2])
        for invalid in [dict(depth_valid=False), dict(status='no_target'), dict(task_generation=1),
                        dict(captured_at_ms=49),dict(target_type='swimmer'),dict(task_request_id='x')]:
            self.assertIsNone(views.worker_meta({**row, **invalid}, task, .1))

    def test_capture_starts_only_when_requested_and_stops_without_computing_depth(self):
        tasks = SimpleQueue()
        tasks.put(dict(target_type=None))
        camera, source, clock = Mock(), Mock(), Mock()
        source.requested.side_effect = [False, True, False]
        camera.read.return_value = (None, 100, 100)
        camera.thread.is_alive.return_value = False
        def idle(_):
            if clock.sleep.call_count == 1:
                factory.assert_not_called()
            else:
                camera.close.assert_called_once()
                tasks.put(None)
        clock.sleep.side_effect = idle
        factory = Mock(return_value=camera)
        probe = Mock(work_size=(480,270),left_maps=(None,None))
        args = SimpleNamespace(preview=None, calibration=None, device='fake', record_experiment=False)
        with patch.multiple(worker, time=clock, SimpleQueue=lambda:tasks, Thread=Mock(),
                            StereoProbe=Mock(return_value=probe), LatestStereoFrame=factory,
                            load_target=Mock(),emit=Mock()), patch.object(worker.cv2, 'convertMaps'):
            worker.run(args, source)
            worker.load_target.assert_not_called()
            worker.emit.assert_not_called()
        factory.assert_called_once_with('fake',source)
        probe.disparities.assert_not_called()
        camera.read.assert_called_once()


if __name__ == '__main__':
    unittest.main()
