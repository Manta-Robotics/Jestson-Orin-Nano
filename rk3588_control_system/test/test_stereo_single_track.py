"""Pure synthetic association checks. No model, camera, or hardware."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from stereo_single_track import SingleTargetTrack


def hit(x=40, w=20, score=.7):
    return [x, 80, x + w, 100], score


class SingleTargetTrackTests(unittest.TestCase):
    def setUp(self):
        self.t = SingleTargetTrack()
        self.im = SimpleNamespace(shape=(360, 640, 3))

    def frame(self, ms, candidate=None, ambiguous=False):
        candidates = [] if candidate is None else [candidate]
        if ambiguous:
            candidates.append(hit(candidate[0][0] + 2))
        return self.t.update(candidates, self.im, ms)

    def test_motion_allows_reacquisition_but_never_synthesizes_a_box(self):
        self.assertEqual(self.frame(0, hit(40)), hit(40))
        first = self.t.track_id
        self.assertGreater(first, 0)
        self.frame(100, hit(50))
        self.assertIsNone(self.frame(200))
        self.assertFalse(self.t.ambiguous)
        observed = hit(71, score=.25)
        self.assertIs(self.frame(300, observed), observed)
        self.assertEqual(first, self.t.track_id)

    def test_multiple_targets_or_size_and_position_jumps_cannot_steal_lock(self):
        self.assertIsNone(self.frame(0, hit(), ambiguous=True))
        self.assertIsNone(self.t.track_id)
        self.frame(50, hit())
        identity = self.t.track_id
        for stamp, candidate, multi in [(100, hit(41), True), (150, hit(300), False), (200, hit(25, 50), False)]:
            self.assertIsNone(self.frame(stamp, candidate, multi))
            self.assertTrue(self.t.ambiguous)
        self.assertEqual(self.frame(250, hit(42)), hit(42))
        self.assertFalse(self.t.ambiguous)
        self.assertEqual(identity, self.t.track_id)

    def test_capture_time_and_misses_expire_independently(self):
        self.frame(0, hit())
        first = self.t.track_id
        self.assertIsNone(self.frame(350))
        self.assertEqual(first, self.t.track_id)
        self.assertIsNone(self.frame(351))
        self.assertIsNone(self.t.track_id)
        self.frame(360, hit(220))
        second = self.t.track_id
        self.assertGreater(second, first)
        for stamp in [400, 435, 460]:
            self.assertIsNone(self.frame(stamp))
            self.assertEqual(second, self.t.track_id)
        self.assertIsNone(self.frame(500))
        self.assertIsNone(self.t.track_id)
        self.frame(550, hit(42))
        self.assertGreater(self.t.track_id, second)

    def test_replay_and_invalid_boxes_cannot_refresh_an_observation(self):
        self.frame(100, hit())
        first = self.t.track_id
        for stamp in [100, 80, float("nan")]:
            self.assertIsNone(self.frame(stamp, hit(200)))
        for stamp, bad in [(120, hit(-10)), (140, hit(45, score=float("nan"))), (150, [hit(), hit(50)])]:
            self.assertIsNone(self.frame(stamp, bad))
        self.assertEqual(self.frame(200, hit()), hit())
        self.assertEqual(first, self.t.track_id)
        self.im.shape = (180, 320, 3)
        self.frame(230, hit())
        self.assertGreater(self.t.track_id, first)


if __name__ == "__main__":
    unittest.main()
