"""Exercise association with synthetic detections only. No device or detector."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from stereo_vessel_tracker import VesselTracker


def boat(x, score=.80):
    return [x, 80, x+80, 128], score


class VesselTrackerTests(unittest.TestCase):
    def setUp(self):
        self.t = VesselTracker()
        self.img = np.zeros((360, 640, 3), np.uint8)

    def frame(self, ms, *detections):
        return self.t.update(detections, self.img, ms)

    def test_first_lock_requires_unique_strong_detection(self):
        self.assertIsNone(self.frame(1, boat(45, .56)))
        self.assertIsNone(self.frame(101, boat(40), boat(300, .99)))
        self.assertIsNone(self.frame(201, boat(45), boat(290, .92)))
        self.assertIsNone(self.t.track_id)
        self.assertEqual(self.frame(301, boat(50)), boat(50))

    def test_lock_preserves_id_and_raw_index_in_high_low_split(self):
        self.assertEqual(self.frame(0, boat(60)), boat(60))
        first = self.t.track_id
        self.assertEqual(self.frame(100, boat(300, .99), boat(65, .57)), boat(65, .57))
        self.assertEqual(self.frame(200, boat(70), boat(290, .99)), boat(70))
        self.assertEqual(self.t.track_id, first)
        self.assertIsNone(self.frame(300, boat(290, .99)))
        self.assertEqual(self.t.track_id, first)

    def test_ambiguous_crossing_is_not_a_measurement(self):
        self.frame(0, boat(60))
        self.frame(100, boat(65))
        first = self.t.track_id
        self.assertIsNone(self.frame(200, boat(68), boat(72, .98)))
        self.assertEqual(self.frame(300, boat(75)), boat(75))
        self.assertEqual(self.t.track_id, first)

    def test_short_occlusion_only_produces_a_crop_hint(self):
        self.frame(0, boat(40))
        self.frame(100, boat(48))
        first = self.t.track_id
        self.assertIsNone(self.frame(200))
        self.assertGreater(self.t.predicted_box[0], 48)
        self.assertIsNone(self.frame(300))
        self.assertEqual(self.frame(400, boat(72)), boat(72))
        self.assertEqual(self.t.track_id, first)

    def test_timeout_and_reconfirmation(self):
        self.frame(0, boat(40))
        self.frame(100, boat(48))
        old = self.t.track_id
        self.assertIsNone(self.frame(451, boat(300)))
        self.assertIsNone(self.t.predicted_box)
        self.assertIsNone(self.t.track_id)
        self.assertIsNone(self.frame(551, boat(300)))
        self.assertEqual(self.frame(651, boat(304)), boat(304))
        self.assertNotEqual(self.t.track_id, old)

    def test_high_rate_gap_is_frame_bounded(self):
        self.frame(0, boat(100))
        self.frame(40, boat(102))
        for stamp in [80, 120, 160, 200]:
            self.assertIsNone(self.frame(stamp))
        self.assertIsNone(self.t.track_id)
        self.assertIsNone(self.t.predicted_box)

    def test_stale_invalid_and_reset(self):
        self.frame(100, boat(40))
        first = self.t.track_id
        for stamp in [99, 100, float('nan'), float('inf')]:
            self.assertIsNone(self.frame(stamp, boat(240)))
        self.assertEqual(self.frame(200, boat(45)), boat(45))
        self.assertEqual(self.t.track_id, first)
        self.assertIsNone(self.frame(220, boat(-5), boat(570), boat(45, float('nan'))))
        self.assertIsNone(self.t.update([boat(45)], self.img[:250], 240))
        self.assertIsNone(self.t.track_id)
        self.t.reset()
        self.assertEqual(self.frame(1, boat(240)), boat(240))


if __name__ == '__main__':
    unittest.main()
