"""Drive the real worker loop on synthetic frames. No cameras, engines or HTTP."""
from pathlib import Path
from queue import SimpleQueue
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import stereo_vessel_worker as worker


class PreviewBoundary(unittest.TestCase):
    def test_predictions_never_create_observations_or_depth_for_any_target(self):
        for kind in ("swim_cap", "face", "swimmer", "vessel"):
            with self.subTest(kind=kind):
                self.run_sequence(kind)

    def run_sequence(self, kind):
        tasks = SimpleQueue()
        tasks.put(dict(request_id="t", generation=1, target_type=kind, model_id=kind,
                       requested_at_ms=1, model={"format": "engine"}))
        eye = np.zeros((360,640,3), np.uint8)
        cols, rows = np.meshgrid(np.arange(640,dtype=np.float32), np.arange(360,dtype=np.float32))
        probe = Mock(work_size=(640,360), left_maps=(cols,rows), focal=200., baseline=.1)
        probe.rectify_left.return_value = eye
        probe.disparities.return_value = (None,None)
        probe.measure_disparities.return_value = [0.,0.,2.]
        clock = Mock()
        camera = Mock()
        camera.thread.is_alive.return_value = False
        stamps = iter(range(1000,1900,100))
        def frame():
            stamp = next(stamps)
            clock.monotonic.return_value = stamp/1000
            clock.monotonic_ns.return_value = stamp*1000000
            if stamp == 1800:
                tasks.put(None)
            return eye,stamp,stamp
        camera.read.side_effect = frame
        hit = ([110,80,190,130], .93)
        observed = (hit,hit,False,False)
        miss = (None,None,False,False)
        detector = Mock(side_effect=[observed,observed] + [miss]*6 + [observed])
        display = Mock()
        messages = []
        args = SimpleNamespace(preview=True, calibration=None, device=None, record_experiment=False)
        with patch.multiple(worker, time=clock, SimpleQueue=lambda:tasks, Thread=Mock(),
                            StereoProbe=Mock(return_value=probe), LatestStereoFrame=Mock(return_value=camera),
                            load_target=Mock(return_value=(object(),SimpleNamespace(track_id=1))),
                            detect_target=detector, PreviewPublisher=Mock(return_value=display),
                            emit=messages.append):
            worker.run(args)
        annotations = [call.args[-1] for call in display.submit.call_args_list]
        # For vessels a first hit, including after a long gap, cannot publish a fix.
        initial = "lost" if kind == "vessel" else "observed"
        self.assertEqual([a["tracking_state"] if a else "lost" for a in annotations],
                         [initial,"observed"] + ["predicted"]*5 + ["lost",initial])
        stream = [m for m in messages if m["type"]=="observation"]
        self.assertEqual(len(stream),9)
        withheld = [stream[0],stream[-1]] if kind == "vessel" else []
        for packet in stream[2:8] + withheld:
            self.assertEqual(packet["status"],"no_target")
            self.assertIsNone(packet["image"]["bbox_xyxy_px"])
            self.assertIsNone(packet["model_confidence"])
            self.assertIsNone(packet["xyz_camera_m"])
            self.assertNotIn("track_id",packet)
            self.assertFalse(packet["depth_valid"])
        accepted = [stream[1]] if kind == "vessel" else [*stream[:2],stream[-1]]
        for packet in accepted:
            self.assertEqual(packet['image']['bbox_xyxy_px'],hit[0])
            self.assertEqual(packet['model_confidence'],hit[1])
        # Nine independent center probes and three measured target depth requests.
        self.assertEqual(probe.measure_disparities.call_count,12)
