import importlib.util
import json
import tempfile
from pathlib import Path
import unittest
from types import SimpleNamespace

verify_spec = importlib.util.spec_from_file_location('verify_visual_engine', Path(__file__).resolve().parents[1] / 'scripts/verify_visual_engine.py')
verifier = importlib.util.module_from_spec(verify_spec)
verify_spec.loader.exec_module(verifier)

spec = importlib.util.spec_from_file_location('swimmer_engine_track', Path(__file__).resolve().parents[1] / 'scripts/swimmer_engine_track.py')
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)


class EngineFrameContractTest(unittest.TestCase):
    def test_actual_engine_shape_and_precision_cannot_be_replaced_by_requested_imgsz(self):
        actual = SimpleNamespace(bindings={
            'images': SimpleNamespace(shape=(1, 3, 512, 512), dtype=SimpleNamespace(name='float32')),
            'output0': SimpleNamespace(shape=(1, 6, 5376), dtype=SimpleNamespace(name='float32')),
        }, dynamic=False, fp16=False)
        verifier.verify_engine_backend(SimpleNamespace(backend=actual), (512, 512), 'fp32')
        actual.bindings['images'].shape = (1, 3, 640, 640)
        with self.assertRaises(RuntimeError):
            verifier.verify_engine_backend(SimpleNamespace(backend=actual), (512, 512), 'fp32')
        actual.bindings['images'].shape = (1, 3, 512, 512)
        actual.dynamic = True
        with self.assertRaises(RuntimeError):
            verifier.verify_engine_backend(actual, (512, 512), 'fp32')
        actual.dynamic = False
        actual.fp16 = True
        with self.assertRaises(RuntimeError):
            verifier.verify_engine_backend(actual, (512, 512), 'fp32')

    def test_half_build_with_float_bindings_is_not_a_half_input(self):
        with tempfile.TemporaryDirectory() as directory:
            engine = Path(directory) / 'fixture.engine'
            data = json.dumps({'args': {'half': True}}).encode()
            engine.write_bytes(len(data).to_bytes(4, 'little') + data)
            self.assertEqual(verifier.build_precision(engine, {'precision': 'fp16'}), 'fp16')
            with self.assertRaises(RuntimeError):
                verifier.build_precision(engine, {'build_precision': 'fp32'})
        actual = SimpleNamespace(bindings={
            'images': SimpleNamespace(shape=(1, 3, 640, 640), dtype=SimpleNamespace(name='float32')),
            'output0': SimpleNamespace(shape=(1, 5, 8400), dtype=SimpleNamespace(name='float32')),
        }, dynamic=False, fp16=False)
        self.assertEqual(verifier.verify_engine_backend(actual, (640, 640), class_count=1),
                         {'input_dtype': 'fp32', 'output_dtype': 'fp32'})
        for kwargs in [{'precision': 'fp16'}, {'output_dtype': 'fp16'}, {'class_count': 2}]:
            with self.assertRaises(RuntimeError):
                verifier.verify_engine_backend(actual, (640, 640), **kwargs)
        actual.bindings['images'].dtype.name = 'float16'
        actual.fp16 = True
        self.assertEqual(verifier.verify_engine_backend(actual, (640, 640), 'fp16', output_dtype='fp32'),
                         {'input_dtype': 'fp16', 'output_dtype': 'fp32'})
        with self.assertRaises(RuntimeError):
            verifier.verify_engine_backend(actual, (640, 640), 'fp32')

    def test_prediction_and_old_identity_never_become_a_control_target(self):
        for state in ['predicted', 'lost']:
            row = {'state': state, 'selected_head': None, 'target_id': 77, 'aim_xy': [20, 30]}
            self.assertIsNone(worker.measured_target(row, 100, 80, {}))

    def test_measured_box_and_filtered_aim_retain_original_frame_and_actual_confidence(self):
        row = {'state': 'observed', 'selected_head': {'id': 9, 'box': [10, 20, 30, 40], 'confidence': .12}, 'aim_xy': [21, 31]}
        target = worker.measured_target(row, 100, 80, {'frame_id': 'epoch/f1', 'obs_ns': '1000000'})
        self.assertEqual(target['bbox_xyxy_px'], [10, 20, 30, 40])
        self.assertEqual((target['x'], target['dx'], target['dy']), (21, -29, -9))
        self.assertEqual(target['conf'], .12)
        self.assertEqual(target['model_id'], 'yolov8n_head_944_512_30e')
        self.assertEqual(target['frame_id'], 'epoch/f1')
        self.assertFalse(target['coasting'])
        self.assertNotIn('position', target)

    def test_invalid_output_and_stale_or_future_frames_are_rejected(self):
        row = {'state': 'observed', 'selected_head': {'id': 1, 'box': [0, 0, 10, 10], 'confidence': .8}, 'aim_xy': [float('nan'), 5]}
        self.assertIsNone(worker.measured_target(row, 100, 80, {}))
        meta = {'frame_id': 'epoch/f1', 'stream_epoch': 'epoch', 'time_kind': 'host_decode', 'obs_ns': '1000000000'}
        self.assertTrue(worker.frame_is_current(meta, 1100000000))
        self.assertFalse(worker.frame_is_current(meta, 1500000001))
        self.assertFalse(worker.frame_is_current(meta, 999999999))
        self.assertFalse(worker.frame_is_current({**meta, 'obs_ns': None}, 1100000000))


if __name__ == '__main__':
    unittest.main()
