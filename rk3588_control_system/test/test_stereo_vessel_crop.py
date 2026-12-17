import unittest

import numpy as np

from scripts.stereo_vessel_crop import confirm_vessel_crop, detect_vessel_frame, recent_vessel_anchor


class StereoVesselCropTest(unittest.TestCase):
    def setUp(self):
        self.image = np.zeros((360, 640, 3), dtype=np.uint8)
        self.anchor = ([251, 212, 324, 269], .24)

    def test_local_box_is_returned_in_original_pixels(self):
        def infer(crop):
            self.assertEqual(crop.shape[:2], (188, 400))
            return [([132, 102, 197, 159], .786)]

        self.assertEqual(confirm_vessel_crop(self.image, [self.anchor], infer),
                         ([252, 214, 317, 271], .786))

    def test_does_not_run_without_whole_image_support(self):
        def infer(_crop):
            self.fail("weak whole-image support is required")

        self.assertIsNone(confirm_vessel_crop(self.image, [], infer))
        self.assertIsNone(confirm_vessel_crop(self.image, [([12, 80, 90, 136], .3)], infer))

    def test_unrelated_strong_crop_is_not_published(self):
        self.assertIsNone(confirm_vessel_crop(self.image, [self.anchor],
                          lambda _: [([211, 80, 278, 130], .96)]))

    def test_clipped_or_weak_crop_does_not_confirm(self):
        for refined in (([0, 30, 30, 70], .95), ([132, 102, 197, 159], .61)):
            with self.subTest(refined=refined):
                self.assertIsNone(confirm_vessel_crop(self.image, [self.anchor], lambda _: [refined]))

    def test_ambiguous_cropped_targets_are_rejected(self):
        anchors = [self.anchor, ([378, 171, 439, 227], .26)]
        boxes = [([132, 102, 197, 159], .786), ([259, 60, 318, 113], .86)]
        self.assertIsNone(confirm_vessel_crop(self.image, anchors, lambda _: boxes))

    def test_recent_anchor_can_confirm_current_cropped_frame_without_full_scan(self):
        def full(_):
            self.fail("A genuinely confirmed tracked crop needs only one inference")

        result = detect_vessel_frame(self.image, full, lambda _: [([124, 64, 189, 121], .80)],
                                     .60, anchor=self.anchor, prefer_crop=True)
        self.assertEqual(result, (([252, 214, 317, 271], .80), True))

    def test_full_scan_retained_for_refresh_and_when_the_current_crop_fails(self):
        strong = ([265, 211, 325, 268], .80)
        for prefer in (False, True):
            with self.subTest(prefer=prefer):
                result = detect_vessel_frame(self.image, lambda _: [strong], lambda _: [],
                                             .60, anchor=self.anchor, prefer_crop=prefer)
                self.assertEqual(result, (strong, False))

    def test_stale_anchor_cannot_replace_a_current_inference(self):
        self.assertEqual(recent_vessel_anchor((1000, self.anchor), 1300), self.anchor)
        for captured_ms in (1000, 999, 1351):
            self.assertIsNone(recent_vessel_anchor((1000, self.anchor), captured_ms))
        self.assertEqual(detect_vessel_frame(self.image, lambda _: [], lambda _: [], .60,
                                           anchor=self.anchor, prefer_crop=True), (None, False))

    def test_roi_moves_with_a_confirmed_boat_outside_the_default_center(self):
        anchor = ([525, 210, 586, 260], .85)
        boxes = lambda _: [([205, 65, 266, 115], .78)]
        self.assertEqual(detect_vessel_frame(self.image, lambda _: [], boxes, .60,
                                           anchor=anchor, prefer_crop=True),
                         (([525, 210, 586, 260], .78), True))

    def test_borderline_crop_needs_a_recent_track_and_current_whole_frame_match(self):
        local = lambda _: [([124, 64, 189, 121], .57)]
        result = detect_vessel_frame(self.image, lambda _: [self.anchor], local, .60,
                                     anchor=self.anchor, prefer_crop=True)
        self.assertEqual(result, (([252, 214, 317, 271], .57), True))
        self.assertEqual(detect_vessel_frame(self.image, lambda _: [], local, .60,
                                           anchor=self.anchor, prefer_crop=True), (None, False))
        self.assertEqual(detect_vessel_frame(self.image, lambda _: [self.anchor], local, .60), (None, False))


if __name__ == "__main__":
    unittest.main()
