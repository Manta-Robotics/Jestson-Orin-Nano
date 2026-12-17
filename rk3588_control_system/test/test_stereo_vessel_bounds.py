"""Geometric outliers in real ByteTrack association, with synthetic detector rows only."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from stereo_vessel_tracker import VesselTracker


def boat(dx=0, dy=0, width=100, height=60, score=.83, scale=1):
    cx, cy = 280 + dx, 175 + dy
    return [v * scale for v in (cx-width/2, cy-height/2, cx+width/2, cy+height/2)], score


class VesselBoundsTests(unittest.TestCase):
    def lock(self, scale=1):
        self.image = np.zeros((360 * scale, 640 * scale, 3), np.uint8)
        self.tracker = VesselTracker()
        start = boat(scale=scale)
        for stamp in (1000, 1100):
            self.assertEqual(self.frame(stamp, start), start)
        self.locked = self.tracker.track_id
        self.assertIsNotNone(self.locked)

    def frame(self, stamp, *hits):
        return self.tracker.update(hits, self.image, stamp)

    def reject_and_recover(self, scale=1, **change):
        self.lock(scale)
        # Even these outliers overlap the old box by > 0.2 IoU. A confidence
        # spike or an existing ByteTrack ID cannot excuse a physically large jump.
        outlier = boat(**change, score=.99, scale=scale)
        self.assertIsNone(self.frame(1200, outlier))
        self.assertEqual(self.tracker.track_id, self.locked)
        recovered = boat(dx=3, score=.72, scale=scale)
        self.assertEqual(self.frame(1300, recovered), recovered)
        self.assertEqual(self.tracker.track_id, self.locked)
        after = boat(dx=6, scale=scale)
        self.assertEqual(self.frame(1400, after), after)
        self.assertEqual(self.tracker.track_id, self.locked)

    def test_enforce_each_dimension_even_when_center_does_not_move(self):
        for dimension, values in [("width", (50, 150)), ("height", (30, 90))]:
            for size in values:
                with self.subTest(dimension=dimension, size=size):
                    self.reject_and_recover(**{dimension: size})

    def test_simultaneous_growth_and_shrinkage(self):
        for factor in (1.8, .55):
            with self.subTest(factor=factor):
                self.reject_and_recover(width=100 * factor, height=60 * factor)

    def test_limit_vector_length_including_diagonal_motion(self):
        for scale in (1, 2):
            for dx, dy in [(40, 0), (26, 26), (-26, 26)]:
                with self.subTest(scale=scale, dx=dx, dy=dy):
                    self.reject_and_recover(scale=scale, dx=dx, dy=dy)

    def test_continuous_five_percent_growth_and_eight_pixel_steps_keep_identity(self):
        for scale in (1, 2):
            with self.subTest(scale=scale):
                self.lock(scale)
                for step in range(1, 9):
                    factor = 1.05 ** step
                    hit = boat(dx=8*step, width=100*factor, height=60*factor, scale=scale)
                    self.assertEqual(self.frame(1100 + 100*step, hit), hit)
                    self.assertEqual(self.tracker.track_id, self.locked)

    def test_high_scoring_outlier_cannot_hide_valid_box_in_either_row_order(self):
        self.lock()
        for stamp, x, reverse in [(1200, 4, False), (1300, 8, True)]:
            measured = boat(dx=x, score=.74)
            oversize = boat(dx=x, width=150, score=.99)
            hits = (measured, oversize) if reverse else (oversize, measured)
            self.assertEqual(self.frame(stamp, *hits), measured)
            self.assertEqual(self.tracker.track_id, self.locked)

    def test_one_missed_frame_allows_reacquisition_on_motion_path(self):
        self.lock()
        self.assertEqual(self.frame(1200, boat(dx=8)), boat(dx=8))
        self.assertIsNone(self.frame(1300))
        measured = boat(dx=24, width=105, height=63, score=.76)
        self.assertEqual(self.frame(1400, measured), measured)
        self.assertEqual(self.tracker.track_id, self.locked)


if __name__ == "__main__":
    unittest.main()
