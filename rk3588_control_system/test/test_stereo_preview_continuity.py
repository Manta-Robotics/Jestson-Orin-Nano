"""Synthetic preview timelines. This test never opens a model, camera, or service."""
from copy import deepcopy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from stereo_preview_continuity import PreviewContinuity


def box(x=100, confidence=.94):
    return {"xyxy": [x, 110, x + 80, 160], "confidence": confidence}


class PreviewContinuityTests(unittest.TestCase):
    def setUp(self):
        self.preview = PreviewContinuity(640, 360)

    def check(self, result, state, missed=0, age=0):
        self.assertIsNotNone(result)
        self.assertEqual(result["tracking_state"], state)
        self.assertEqual(result["missed_frames"], missed)
        self.assertEqual(result["prediction_age_ms"], age)
        self.assertTrue(0 <= result["tracking_score"] <= 1)
        left, top, right, bottom = result["xyxy"]
        self.assertTrue(all(math.isfinite(v) for v in result["xyxy"]))
        self.assertTrue(0 <= left < right <= 640 and 0 <= top < bottom <= 360)
        if state == "predicted":
            self.assertIsNone(result["confidence"])
        return (left + right) / 2

    def prime(self):
        for i in range(5):
            result = self.preview.update(box(100 + i * 5), 1000 + i * 100, track_id=7)
        self.check(result, "observed")
        return result

    def test_no_initial_target_or_residual_after_reset(self):
        self.assertIsNone(self.preview.update(None, 500))
        self.assertIsNone(self.preview.update(None, 600, ambiguous=True))
        self.prime()
        self.check(self.preview.update(None, 1500, track_id=7), "predicted", 1, 100)
        self.preview.reset()
        self.assertIsNone(self.preview.update(None, 1600, track_id=7))
        new = self.preview.update(box(450), 1700, track_id=8)
        self.assertAlmostEqual(self.check(new, "observed"), 490, delta=1)

    def test_stationary_detection_preserves_input_and_real_confidence(self):
        hit = box()
        original = deepcopy(hit)
        for i in range(10):
            output = self.preview.update(hit, 1000 + 80 * i)
            self.assertAlmostEqual(self.check(output, "observed"), 140, delta=1)
            self.assertEqual(output["confidence"], original["confidence"])
            self.assertEqual(hit, original)

    def test_moving_track_continues_in_the_measured_direction(self):
        centers = []
        for i in range(8):
            output = self.preview.update(box(100 + 6 * i), 1000 + i * 80, track_id=7)
            centers.append(self.check(output, "observed"))
        self.assertGreater(centers[-1], centers[0] + 20)
        self.assertTrue(all(b >= a for a, b in zip(centers, centers[1:])))
        future = self.preview.update(None, 1640, track_id=7)
        self.assertGreater(self.check(future, "predicted", 1, 80), centers[-1])

    def test_same_id_gross_jump_does_not_replace_measurement_history(self):
        self.prime()
        jump = self.preview.update(box(510, .99), 1500, track_id=7)
        self.assertLess(self.check(jump, "predicted", 1, 100), 250)
        recovered = self.preview.update(box(131, .87), 1600, track_id=7)
        self.assertAlmostEqual(self.check(recovered, "observed"), 171, delta=20)
        self.assertEqual(recovered["confidence"], .87)

    def test_score_decays_and_sixth_missing_frame_is_lost_before_timeout(self):
        score = self.prime()["tracking_score"]
        for i in range(1, 6):
            result = self.preview.update(None, 1400 + i * 60, track_id=7)
            self.check(result, "predicted", i, 60 * i)
            self.assertLess(result["tracking_score"], score)
            score = result["tracking_score"]
        self.assertIsNone(self.preview.update(None, 1760, track_id=7))
        self.assertIsNone(self.preview.update(None, 1820, track_id=7))

    def test_age_expires_independently_of_miss_count(self):
        self.prime()
        self.check(self.preview.update(None, 1500, track_id=7), "predicted", 1, 100)
        self.check(self.preview.update(None, 1850, track_id=7), "predicted", 2, 450)
        self.assertIsNone(self.preview.update(None, 1901, track_id=7))

    def test_duplicate_capture_does_not_consume_miss_budget_or_renew_age(self):
        self.prime()
        self.check(self.preview.update(None, 1500, track_id=7), "predicted", 1, 100)
        for _ in range(6):
            self.preview.update(None, 1500, track_id=7)
        self.preview.update(box(125), 1500, track_id=7)
        self.check(self.preview.update(None, 1600, track_id=7), "predicted", 2, 200)

    def test_weak_measurement_keeps_its_detector_score(self):
        self.prime()
        result = self.preview.update(box(125, .25), 1500, track_id=7)
        self.check(result, "weak")
        self.assertEqual(result["confidence"], .25)


if __name__ == "__main__":
    unittest.main()
