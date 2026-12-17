import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from stereo_depth_probe import StereoProbe


class DepthSupportTests(unittest.TestCase):
    def setUp(self):
        self.probe = StereoProbe.__new__(StereoProbe)
        self.probe.focal = 340.0
        self.probe.baseline = 0.06
        self.probe.rotation = np.eye(3)
        self.probe.center = (320, 180)
        self.probe.num_disparities = 96

    def measure(self, foreground_rows, foreground_disparity):
        rows, cols = np.mgrid[170:190, 310:330]
        left = np.full((360, 640), -1, dtype=np.float32)
        right = np.full_like(left, -96)
        disparities = np.where(rows < 170 + foreground_rows, foreground_disparity, 40)
        left[rows, cols] = disparities
        right[rows, cols-disparities] = -disparities
        return self.probe.measure_disparities(left, right, (rows, cols))

    def test_close_hull_cannot_inherit_a_minority_background_distance(self):
        for disparity in (88, 95):
            with self.subTest(disparity=disparity):
                self.assertIsNone(self.measure(13, disparity))

    def test_majority_with_consistent_unsaturated_depth_is_accepted(self):
        for clipped_rows in (0, 7):
            with self.subTest(clipped_rows=clipped_rows):
                xyz = self.measure(clipped_rows, 95)
                self.assertAlmostEqual(xyz[2], 0.51)


if __name__ == "__main__":
    unittest.main()

