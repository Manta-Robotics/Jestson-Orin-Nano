"""Detector stubs feed measured rows into both real stereo ByteTrack entry points."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from test_stereo_visual_targets import make_target, mock_model
from test_stereo_worker_targets import task
from stereo_single_track import SingleTargetTrack
import stereo_vessel_worker as worker


def candidate(x, confidence=.82):
    return [x, 70, x + 50, 110], confidence


class StereoEntryChecks:
    def setUp(self):
        self.image = np.zeros((360, 640, 3), np.uint8)
        if self.kind == "face":
            detector = Mock()
            with patch.object(worker, "load_face", return_value=detector):
                self.model, self.tracker = worker.load_target(task("face"))
            detector.warmup.assert_called_once_with()
            self.selection = self.tracker
        else:
            self.model = make_target()
            with patch("ultralytics.YOLO", return_value=mock_model()):
                self.model.warmup()
            self.tracker = None
            self.selection = self.model.cap_track
        self.assertIsInstance(self.selection, SingleTargetTrack)
        self.sequence = 0

    def sample(self, stamp, *hits):
        if self.kind == "face":
            self.model.detect.return_value = ([box for box, _ in hits], [s for _, s in hits], [None] * len(hits))
        else:
            rows = [[*box, score, 0] for box, score in hits]
            self.model._cap_rows = Mock(return_value=rows)
        self.sequence += 1
        rectified, hit, local, ambiguous = worker.detect_target(
            self.kind, self.model, self.tracker, self.image, stamp, self.sequence, None)
        from ultralytics.trackers.byte_tracker import BYTETracker
        self.assertIsInstance(self.selection._byte, BYTETracker)
        self.assertEqual(ambiguous, self.selection.ambiguous)
        self.assertFalse(local)
        if hit is None:
            self.assertIsNone(rectified)
        else:
            self.assertFalse(ambiguous)
            self.assertIsNotNone(self.selection.track_id)
            self.assertIn(hit, hits, "A prediction or smoothed box replaced a current measurement")
            (left, top, right, bottom), score = hit
            self.assertEqual(rectified, ([640-right, 360-bottom, 640-left, 360-top], score))
            if self.kind == "swim_cap":
                self.assertEqual(self.model.track_id, self.selection.track_id)
        return hit

    def test_first_lock_needs_an_unambiguous_detection(self):
        self.assertIsNone(self.sample(1000, candidate(60), candidate(330, .99)))
        self.assertTrue(self.selection.ambiguous)
        self.assertIsNone(self.selection.track_id)
        single = candidate(62)
        found = self.sample(1100, single)
        if found is None:  # A new ByteTrack track can require a confirmation frame.
            found = self.sample(1200, single)
        self.assertEqual(found, single)

    def test_model_threshold_is_inclusive(self):
        self.assertIsNone(self.sample(1000, candidate(70, self.threshold - .01)))
        self.assertIsNone(self.selection.track_id)
        at_threshold = candidate(70, self.threshold)
        found = self.sample(1100, at_threshold)
        if found is None:
            found = self.sample(1200, at_threshold)
        self.assertEqual(found, at_threshold)

    def test_far_higher_score_and_row_reordering_do_not_switch_the_lock(self):
        self.assertEqual(self.sample(1000, candidate(50)), candidate(50))
        locked = self.selection.track_id
        other = candidate(350, .99)
        self.assertEqual(self.sample(1100, other, candidate(54, .74)), candidate(54, .74))
        self.assertEqual(self.selection.track_id, locked)
        self.assertEqual(self.sample(1200, candidate(59, .71), other), candidate(59, .71))
        self.assertEqual(self.selection.track_id, locked)
        self.assertIsNone(self.sample(1300, other))
        self.assertEqual(self.selection.track_id, locked)

    def test_occlusion_and_ambiguous_crossing_do_not_publish_predictions(self):
        self.assertEqual(self.sample(1000, candidate(50)), candidate(50))
        locked = self.selection.track_id
        self.assertEqual(self.sample(1100, candidate(54)), candidate(54))
        self.assertIsNone(self.sample(1200))
        self.assertFalse(self.selection.ambiguous)
        measured = candidate(61.5, .78)
        self.assertEqual(self.sample(1300, measured), measured)
        self.assertEqual(self.selection.track_id, locked)
        self.assertIsNone(self.sample(1400, candidate(65), candidate(66, .98)))
        self.assertTrue(self.selection.ambiguous)
        self.assertEqual(self.sample(1500, candidate(70)), candidate(70))
        self.assertEqual(self.selection.track_id, locked)

    def test_second_pass_preserves_raw_index_and_replay_does_not_advance(self):
        self.assertIsNotNone(self.sample(1000, candidate(50, .93)))
        locked = self.selection.track_id
        weak = candidate(52, self.threshold)
        distractor = candidate(310, .99)
        self.assertEqual(self.sample(1080, distractor, weak), weak)
        byte = self.selection._byte
        self.assertGreater(byte.args.track_high_thresh, weak[1])
        self.assertEqual(locked, self.selection.track_id)
        number = byte.frame_id
        self.assertIsNone(self.sample(1080, distractor))
        self.assertIsNone(self.sample(1020, distractor))
        self.assertEqual(byte.frame_id, number)
        self.assertEqual(self.sample(1160, weak, distractor), weak)
        self.assertEqual(byte.frame_id, number + 1)
        self.assertEqual(locked, self.selection.track_id)

    def test_expired_identity_is_never_reused(self):
        self.assertEqual(self.sample(1000, candidate(50)), candidate(50))
        old = self.selection.track_id
        self.assertIsNone(self.sample(1351))
        self.assertIsNone(self.selection.track_id)
        other = candidate(370)
        result = self.sample(1450, other)
        if result is None:
            result = self.sample(1550, other)
        self.assertEqual(result, other)
        self.assertNotEqual(self.selection.track_id, old)


class StereoFaceTests(StereoEntryChecks, unittest.TestCase):
    kind = "face"
    threshold = .65


class StereoCapTests(StereoEntryChecks, unittest.TestCase):
    kind = "swim_cap"
    threshold = .25


if __name__ == "__main__":
    unittest.main()
