"""Synthetic post-NMS rows only. No engine is opened and no camera is used."""
from importlib.util import find_spec
from pathlib import Path
import sys
from types import SimpleNamespace as Struct
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from stereo_visual_targets import StereoVisualTarget
from swimmer_engine_track import MODEL_ID


def make_target(swimmer=False, **extra):
    target, name, classes, size = ("swimmer", MODEL_ID, ["swimmer", "head"], [512, 512]) if swimmer else (
        "swim_cap", "pink_cap_v1", ["pink_cap"], [416, 768])
    spec = dict(available=True, path="test.engine", format="engine", modelId=name, classNames=classes,
                inputSize=size, inputDtype="fp32", outputDtype="fp32")
    with patch.object(Path, "is_file", return_value=True):
        return StereoVisualTarget(dict(target_type=target, model_id=name, model={**spec, **extra}))


def mock_model(swimmer=False):
    h, w, c, cells = (512, 512, 6, 5376) if swimmer else (416, 768, 5, 6552)
    bindings = {"images": Struct(shape=(1, 3, h, w), dtype=np.float32),
                "output0": Struct(shape=(1, c, cells), dtype=np.float32)}
    backend = Struct(fp16=False, dynamic=False, bindings=bindings)
    return Struct(names={0: "swimmer", 1: "head"} if swimmer else {0: "pink_cap"},
                  predictor=Struct(model=backend), predict=Mock(return_value=[Struct(boxes=None)]))


class StereoVisualTargetTests(unittest.TestCase):
    image = np.zeros((360, 640, 3), dtype=np.uint8)

    def test_wrong_task_and_source_artifacts_rejected_before_loading(self):
        for override in [dict(path="cap.pt"), dict(format="pt"), dict(modelId="vessel"),
                         dict(classNames=["vessel"]), dict(inputSize=[768, 416])]:
            with self.subTest(override=override), self.assertRaises(ValueError):
                make_target(**override)

    def test_warmup_checks_engine_class_order_and_actual_bindings(self):
        for bad in ["class", "height", "output", "dtype"]:
            model = mock_model()
            bindings = model.predictor.model.bindings
            if bad == "class":
                model.names = {0: "vessel"}
            elif bad == "height":
                bindings["images"].shape = (1, 3, 384, 768)
            elif bad == "output":
                bindings["output0"].shape = (1, 6, 6552)
            else:
                bindings["output0"].dtype = np.float16
            with self.subTest(bad=bad), patch("ultralytics.YOLO", return_value=model):
                target = make_target()
                with self.assertRaises(RuntimeError):
                    target.warmup()
                self.assertFalse(target.ready)

    def test_cap_ambiguity_occlusion_and_gap(self):
        target = make_target(buildPrecision="fp16")
        with patch("ultralytics.YOLO", return_value=mock_model()):
            target.warmup()
        a = [20, 25, 40, 40, .7, 0]
        b = [220, 100, 240, 120, .98, 0]
        a1 = [22, 27, 42, 43, .6, 0]
        target._cap_rows = Mock(side_effect=[[a, b], [a], [b, a1], [a, a1], [], [b], [b]])
        self.assertIsNone(target.detect(self.image, 1000))
        self.assertEqual(target.detect(self.image, 1100), (a[:4], .7))
        self.assertEqual(target.detect(self.image, 1200), (a1[:4], .6))
        self.assertIsNone(target.detect(self.image, 1200))
        self.assertIsNone(target.detect(self.image, 1199))
        self.assertIsNone(target.detect(self.image, 1300))
        self.assertIsNone(target.detect(self.image, 1400))
        self.assertIsNone(target.detect(self.image, 1500))
        self.assertEqual(target.detect(self.image, 2100), (b[:4], .98))

    def test_cap_invalid_boxes_do_not_form_a_target(self):
        target = make_target()
        with patch("ultralytics.YOLO", return_value=mock_model()):
            target.warmup()
        target._cap_rows = Mock(return_value=[
            [2, 5, 12, 16, float("nan"), 0], [2, 5, 12, 16, .9, 1], [2, 5, 12, 16, .24, 0],
            [2, 5, 12, 361, .9, 0], [2, 5, 2, 16, .9, 0]])
        self.assertIsNone(target.detect(self.image, 1000))

    @unittest.skipUnless(find_spec("ultralytics") and find_spec("lap"), "Requires swimmer tracking dependencies")
    def test_dual_bytetrack_uses_raw_head_not_prediction_and_resets_after_gap(self):
        target = make_target(swimmer=True)
        detector = Struct(model=mock_model(True), detect=Mock())
        with patch("stereo_visual_targets.EngineDetector", return_value=detector):
            target.warmup()
        body = [100, 50, 200, 200, .9, 0]
        h0, h1 = [130, 52, 160, 82, .9, 1], [132, 54, 162, 84, .9, 1]
        detector.detect.side_effect = [[body, h0], [body, h1], [], [h1]]
        self.assertEqual(target.detect(self.image, 1000)[0], h0[:4])
        self.assertEqual(target.detect(self.image, 1100)[0], h1[:4])
        self.assertIsNone(target.detect(self.image, 1200))
        self.assertIsNone(target.detect(self.image, 1800))
        self.assertEqual(target.index, 1)


if __name__ == "__main__":
    unittest.main()
