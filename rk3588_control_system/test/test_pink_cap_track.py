import importlib.util
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

spec = importlib.util.spec_from_file_location('pink_cap_track', Path(__file__).resolve().parents[1] / 'scripts/pink_cap_track.py')
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)


class PinkCapWorkerTest(unittest.TestCase):
    def test_only_measured_candidates_are_emitted(self):
        old = [10, 20, 30, 40]
        self.assertIsNone(worker.select_measured([], old))
        self.assertIsNone(worker.select_measured([{'bbox': [0, 0, float('nan'), 10], 'confidence': .8}], old))
        matched = {'bbox': [11, 20, 31, 40], 'confidence': .6}
        other = {'bbox': [70, 80, 90, 100], 'confidence': .9}
        self.assertEqual(worker.select_measured([other, matched], old), matched)

    def test_image_output_has_provenance_and_never_a_metric_position(self):
        payload = worker.target_payload({'bbox': [10, 20, 30, 40], 'confidence': .8}, 100, 80,
                                        {'frame_id': 'epoch/f1', 'obs_ns': '100'})
        self.assertEqual((payload['x'], payload['y'], payload['dx'], payload['dy']), (20, 30, -30, -10))
        self.assertEqual(payload['frame_id'], 'epoch/f1')
        self.assertFalse(payload['coasting'])
        self.assertNotIn('depth_m', payload)
        self.assertNotIn('position', payload)


if __name__ == '__main__':
    unittest.main()
