"""Only synthetic frames. No camera, HTTP server, or control requests."""
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VIEW = ROOT / "models/installed/dual-zws20261214-174054/zws20261214-182346"
sys.path[:0] = [str(VIEW), str(ROOT / "scripts")]
from capture_clock import capture_headers, read_part, wall_stamp
from vessel_measurements import snapshot


class VesselMeasurementTest(unittest.TestCase):
    def test_clock_and_multipart_preserve_original_capture(self):
        self.assertEqual(wall_stamp(10_000_000, 30_000_000, 60_000_000), 40_000_000)
        self.assertIsNone(wall_stamp(1, 300_000_000, 900_000_000))
        self.assertIsNone(wall_stamp(10, 9, 30))
        jpg = b"x" * 1200
        header = capture_headers(9000).encode() + b"Content-Length: 1200\r\n\r\n"
        self.assertEqual(read_part(io.BytesIO(header + jpg)), (9000, jpg))
        self.assertIsNone(read_part(io.BytesIO(header + jpg[:-1])))

    def test_preview_predictions_and_manual_frames_do_not_enter_follow(self):
        ts = 1_500_000_000
        task = ("vessel", ("request", 4), ts - 1)
        pair = np.zeros((720, 2560, 3), np.uint8)
        row = dict(ts=ts // 1_000_000, target="vessel", state="detected",
                   instant_score=.85, tracking_state="observed")
        data = [None, (ts, pair), (ts, pair)]
        measured = [None, [600, 200, 690, 250], [630, 360, 680, 380]]
        ranges = SimpleNamespace(views={})
        info = [None, dict(row), dict(row)]
        def read(epoch=task, age=100_000_000):
            return snapshot(epoch, info, measured, data, None, ranges, lambda: ts + age)

        with patch("vessel_measurements.locate_frame", return_value=None) as locate:
            self.assertIsNone(read(("manual", task[1], task[2])))
            self.assertEqual(read(age=310_000_000)["views"], [None] * 3)
            info[1]["tracking_state"] = "predicted"
            info[2]["ts"] -= 1
            self.assertEqual(read()["views"], [None] * 3)
            locate.assert_not_called()
            info[1] = dict(row)
            packet = read()
            self.assertEqual((packet["request"], packet["generation"]), ("request", 4))
            self.assertIsNone(packet["views"][1]["xy"])
            self.assertEqual(packet["views"][1]["ts"], 1500)
            self.assertEqual(len(packet["views"][1]["ray"]), 4)
            locate.return_value = {"x": -1.25, "y": 2.31}
            self.assertEqual(read()["views"][1]["xy"], [-1.25, 2.31])


if __name__ == "__main__":
    unittest.main()
