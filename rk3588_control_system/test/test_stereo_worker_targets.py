"""Worker protocol tests with synthetic images and detections; never opens a camera or engine."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import stereo_vessel_worker as worker
from stereo_vessel_tracker import VesselTracker
from stereo_single_track import FACE_MIN_CONF, SingleTargetTrack
from swimmer_engine_track import MODEL_ID


def task(target):
    model_id, classes, size = {
        "vessel": ("vessel", ["vessel"], [640, 640]),
        "swimmer": (MODEL_ID, ["swimmer", "head"], [512, 512]),
        "swim_cap": ("pink_cap_v1", ["pink_cap"], [416, 768]),
        "face": ("ultraface_slim_320", ["face"], [240, 320]),
    }[target]
    return dict(target_type=target, model_id=model_id, generation=8, request_id="task-8",
                model=dict(available=True, format="engine", path="synthetic.engine",
                           modelId=model_id, classNames=classes, inputSize=size))


def result(*rows):
    # Keep the detector interface but let the worker select and associate raw rows.
    data = Mock()
    data.cpu.return_value.tolist.return_value = list(rows)
    return SimpleNamespace(boxes=SimpleNamespace(data=data))


class StereoWorkerTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((360, 640, 3), np.uint8)
        self.frame[300:340, 510:610] = [3, 7, 11]

    def test_all_tasks_restore_exact_rectified_roi_and_identity(self):
        # The only non-black region in the rectified eye becomes this box when upright.
        hit = ([30, 20, 130, 60], .86)
        for kind in ("vessel", "face", "swimmer", "swim_cap"):
            with self.subTest(kind=kind):
                model = Mock()
                tracker = None
                if kind == "face":
                    tracker = SingleTargetTrack(FACE_MIN_CONF)
                    model.detect.return_value = ([hit[0]], [hit[1]], [None])
                elif kind == "vessel":
                    model.predict.return_value = [result([*hit[0], hit[1], 0])]
                    tracker = VesselTracker()
                else:
                    model.detect.return_value = hit
                box, upright, local, ambiguous = worker.detect_target(
                    kind, model, tracker, self.frame, 1000, 4, None)
                frame_arg = (model.predict if kind == "vessel" else model.detect).call_args.args[0]
                self.assertTrue(np.all(frame_arg[20:60, 30:130] == [3, 7, 11]))
                self.assertEqual(upright, hit)
                self.assertFalse(local or ambiguous)
                self.assertEqual(box, ([510, 300, 610, 340], .86))
                payload = worker.build_observation(task(kind), "pair/8", 1000, self.frame, box, [.1, .2, 2])
                self.assertEqual(payload["image"], dict(width=640, height=360, bbox_xyxy_px=box[0]))
                self.assertEqual(payload["captured_at_ms"], 1000)
                self.assertEqual(payload["frame_id"], "pair/8")
                self.assertEqual(payload["request_id"], "task-8")
                self.assertEqual(payload["generation"], 8)
                self.assertEqual(payload["model_id"], task(kind)["model_id"])
                self.assertEqual(payload["model_confidence"], .86)
                self.assertTrue(payload["depth_valid"])

    def test_missing_detection_cannot_retain_previous_depth(self):
        model = Mock()
        model.detect.return_value = None
        for kind in ("swim_cap", "swimmer"):
            detection, original, _, _ = worker.detect_target(kind, model, None, self.frame, 1000, 1, None)
            self.assertIsNone(original)
            payload = worker.build_observation(task(kind), "pair/9", 1000, self.frame, detection, [0, 0, 2])
            self.assertEqual(payload["status"], "no_target")
            self.assertIsNone(payload["image"]["bbox_xyxy_px"])
            self.assertIsNone(payload["model_confidence"])
            self.assertIsNone(payload["xyz_camera_m"])
            self.assertFalse(payload["depth_valid"])
        no_depth = worker.build_observation(task("swim_cap"), "pair/10", 1010, self.frame,
                                            ([100, 40, 160, 120], .91), None)
        self.assertEqual(no_depth["status"], "detected")
        self.assertFalse(no_depth["depth_valid"])

    def test_multiple_faces_and_malformed_candidates_are_not_measurements(self):
        model = Mock()
        model.detect.return_value = ([[30, 20, 130, 60], [100, 120, 210, 250]], [.9, .99], [None, None])
        box, upright, _, ambiguous = worker.detect_target(
            "face", model, SingleTargetTrack(FACE_MIN_CONF), self.frame, 1000, 4, None)
        self.assertTrue(ambiguous)
        self.assertIsNone(box)
        self.assertIsNone(upright)
        for hit in [([10, 10, 30, 20], float("nan")), ([10, 10, 30, 20], 1.01),
                    ([10, 10, float("nan"), 20], .9), ([-1, 1, 20, 20], .8),
                    ([10, 20, 10, 40], .95), ([610, 20, 641, 40], .99)]:
            with self.subTest(hit=hit):
                model.detect.return_value = hit
                detected = worker.detect_target("swimmer", model, None, self.frame, 1100, 5, None)
                self.assertEqual(detected[:2], (None, None))

    def test_vessel_association_sees_all_candidates_and_no_prediction_becomes_a_hit(self):
        tracker = VesselTracker()
        model = Mock()
        other = [350, 20, 460, 60, .99, 0]
        first = [30, 20, 130, 60, .8, 0]
        second = [35, 20, 135, 60, .75, 0]
        model.predict.side_effect = [[result(first, other)], [result(first)], [result(other, second)], [result()]]
        def measure(stamp):
            return worker.detect_target("vessel", model, tracker, self.frame, stamp, 4, None)
        self.assertIsNone(measure(1000)[0])
        self.assertEqual(measure(1100)[1], (first[:4], .8))
        identity = tracker.track_id
        self.assertEqual(measure(1200)[1], (second[:4], .75))
        self.assertEqual(identity, tracker.track_id)
        self.assertEqual(measure(1300)[:2], (None, None))
        self.assertIsNotNone(tracker.predicted_box)
        # A projected ROI may request an additional crop, never a stale measurement.
        model.predict.side_effect = None
        model.predict.return_value = [result()]
        lost = worker.detect_target("vessel", model, tracker, self.frame, 1400, 5, (1200, (second[:4], .75)))
        self.assertEqual(lost[:2], (None, None))

    def test_refuse_inconsistent_task_and_artifact_without_starting_predictor(self):
        for kind in ("face", "vessel", "swim_cap", "swimmer"):
            spec = task(kind)
            spec["model"]["modelId"] = "wrong_version"
            self.assertEqual(worker.load_target(spec), (None, None))
            spec = task(kind)
            spec["model"]["available"] = False
            self.assertEqual(worker.load_target(spec), (None, None))
        with patch.object(Path, "is_file", return_value=True), \
                patch("stereo_face_engine.make_face_detector") as face, \
                patch("ultralytics.YOLO") as yolo, patch("face_track.UltraFaceDetector") as onnx:
            for kind, fmt, path in [("vessel", "engine", "wrong.pt"), ("face", "engine", "wrong.onnx"),
                                     ("face", "onnx", "wrong.engine")]:
                spec = task(kind)
                spec["model"].update(format=fmt, path=path)
                self.assertEqual(worker.load_target(spec), (None, None))
            for factory in face, yolo, onnx:
                factory.assert_not_called()

    def test_swimmer_and_cap_warm_up_the_selected_engine_only(self):
        with patch("stereo_visual_targets.StereoVisualTarget") as factory:
            for kind in ("swimmer", "swim_cap"):
                spec = task(kind)
                spec["model"]["format"] = "pt"
                self.assertEqual(worker.load_target(spec), (None, None))
                factory.assert_not_called()
                selected = task(kind)
                self.assertEqual(worker.load_target(selected), (factory.return_value, None))
                factory.assert_called_once_with(selected)
                factory.return_value.warmup.assert_called_once_with()
                factory.reset_mock()


if __name__ == "__main__":
    unittest.main()
