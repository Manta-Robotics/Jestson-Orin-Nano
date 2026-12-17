import unittest

import numpy as np

from scripts import manta_stereo_follow as follow
from scripts.manta_stereo_follow_demo import detection_for_preview


class StereoFollowTest(unittest.TestCase):
    def setUp(self):
        self.config = follow.FollowConfig(detector_stride=3)
        self.tracker = follow.StereoFollower(follow.CameraModel(120, 120, 80, 60), self.config)
        rng = np.random.default_rng(42)
        self.texture = rng.integers(20, 235, (36, 46), dtype=np.uint8)

    def sample(self, offset=0, distance=1.3, confidence=0.9):
        x = 57 + offset
        image = np.zeros((120, 160), dtype=np.uint8)
        image[42:78, x:x + 46] = self.texture
        depth = np.zeros(image.shape, dtype=np.float32)
        depth[42:78, x:x + 46] = distance
        return image, depth, follow.Detection((x, 42, x + 46, 78), confidence)

    def step(self, t, *, offset=0, distance=1.3, mode="detected", confidence=0.9):
        image, depth, detection = self.sample(offset, distance, confidence)
        detections = {"skip": None, "missed": [], "detected": [detection]}[mode]
        return self.tracker.update(image, depth, detections, timestamp_s=t)

    def test_scheduled_skip_uses_current_frame_depth_with_optical_flow(self):
        first = self.step(1.)
        skipped = self.step(1.04, offset=3, mode="skip")
        self.assertEqual(first.state, follow.State.TRACKING)
        self.assertEqual(skipped.state, follow.State.TRACKING)
        self.assertEqual(skipped.position_source, "optical_flow")
        self.assertGreater(skipped.position.right_m, first.position.right_m)
        self.assertFalse(self.tracker.detector_due)
        self.step(1.08, offset=6, mode="skip")
        self.assertTrue(self.tracker.detector_due)

    def test_explicit_miss_recovers_only_after_three_fresh_depth_confirmations(self):
        self.step(1.)
        before = self.step(1.04)
        coast = self.step(1.08, offset=2, mode="missed")
        self.assertEqual(coast.state, follow.State.COASTING)
        self.assertEqual(coast.position_source, "optical_flow")
        self.assertGreater(coast.motion.speed_mps, 0)
        self.assertLessEqual(coast.motion.speed_mps, before.motion.speed_mps)
        self.assertEqual(self.step(1.12, offset=3).state, follow.State.RECOVERING)
        self.assertEqual(self.step(1.16, offset=4).state, follow.State.RECOVERING)
        restored = self.step(1.20, offset=5)
        self.assertEqual(restored.state, follow.State.TRACKING)
        self.assertEqual(restored.position_source, "detection")

    def test_weak_detections_do_not_acquire_or_extend_coasting_deadline(self):
        self.assertEqual(self.step(1., confidence=.42).state, follow.State.SEARCHING)
        self.step(1.04)
        self.step(1.08, confidence=.42)
        self.assertEqual(self.step(1.40, confidence=.42).state, follow.State.COASTING)
        stopped = self.step(1.45, mode="missed")
        self.assertEqual(stopped.state, follow.State.SEARCHING)
        self.assertEqual(stopped.motion, follow.Motion())
        self.assertTrue(stopped.request_disarm)
        self.assertIsNone(stopped.position)

    def test_recovery_without_depth_breaks_consecutive_confirmations(self):
        self.step(1.)
        self.step(1.04, mode="missed")
        self.assertEqual(self.step(1.08).confirmations, 1)
        gap = self.step(1.12, distance=0.)
        self.assertEqual(gap.state, follow.State.COASTING)
        self.assertEqual(gap.motion, follow.Motion())
        self.assertEqual(self.step(1.16).confirmations, 1)

    def test_recovery_candidate_cannot_jump_to_an_unrelated_target(self):
        self.step(1.)
        self.step(1.04, mode="missed")
        image, depth, old = self.sample()
        wrong = follow.Detection((112, 42, 155, 78), .99)
        depth[42:78, 112:155] = 1.4
        weak_old = follow.Detection(old.bbox_xyxy, .45)
        out = self.tracker.update(image, depth, [wrong, weak_old], timestamp_s=1.08)
        self.assertEqual(out.state, follow.State.COASTING)
        self.assertEqual(out.confirmations, 0)
        self.assertLess(out.bbox_xyxy[0], 90)

    def test_deadzone_rate_limits_and_hard_park(self):
        centered = self.step(1., distance=self.config.follow_distance_m)
        self.assertEqual(centered.motion, follow.Motion())
        self.tracker.reset()
        first = self.step(2., offset=12)
        second = self.step(2.04, offset=12)
        self.assertLessEqual(second.motion.speed_mps - first.motion.speed_mps,
                             self.config.acceleration_mps2 * .04 + 1e-9)
        self.assertLessEqual(abs(second.motion.steering_deg - first.motion.steering_deg),
                             self.config.steering_rate_deg_s * .04 + 1e-9)
        stopped = self.tracker.tick(timestamp_s=2.5)
        self.assertEqual(stopped.motion, follow.Motion())
        self.assertTrue(stopped.request_disarm)

    def test_distance_measurement_is_smoothed_and_coast_deceleration_is_limited(self):
        for i in range(10):
            before = self.step(1. + .08 * i, offset=18)
        changed = self.step(1.8, offset=18, distance=1.55)
        self.assertGreater(changed.position.forward_m, before.position.forward_m)
        self.assertLess(changed.position.forward_m, 1.55)
        coast = self.step(1.88, offset=18, distance=1.55, mode="missed")
        self.assertGreaterEqual(coast.motion.speed_mps,
                                changed.motion.speed_mps - self.config.acceleration_mps2 * .08 - 1e-9)
        self.assertLessEqual(coast.motion.speed_mps, changed.motion.speed_mps)

    def test_repeated_capture_timestamp_never_refreshes_hold(self):
        self.step(1.)
        image, depth, detection = self.sample()
        output = self.tracker.update(image, depth, [detection], timestamp_s=1.)
        self.assertEqual(output.motion, follow.Motion())
        self.assertTrue(output.request_disarm)

    def test_disparity_conversion_rejects_inconsistent_right_match(self):
        left = np.array([[0., 2., 2., 2., 2.]], dtype=np.float32)
        right = np.array([[-2., -5., -2., 0., 0.]], dtype=np.float32)
        depth = follow.depth_from_disparity(left, 100., .1, right_disparity_px=right)
        np.testing.assert_allclose(depth, [[0., 0., 5., 0., 5.]])

    def test_live_observation_pairs_only_with_its_capture_time(self):
        measured = {"status": "detected", "image": {"width": 640, "height": 360,
                     "bbox_xyxy_px": [10, 20, 50, 60]}, "model_confidence": .65}
        records = {123: measured, 126: {**measured, "status": "no_target"}}
        result = detection_for_preview(records, 123_000_000, (640, 360))
        self.assertEqual(result, [follow.Detection((10, 20, 50, 60), .65)])
        self.assertIsNone(detection_for_preview(records, 124_000_000, (640, 360)))
        self.assertIsNone(detection_for_preview(records, 123_000_000, (480, 270)))
        self.assertEqual(detection_for_preview(records, 126_000_000, (640, 360)), [])


if __name__ == "__main__":
    unittest.main()
