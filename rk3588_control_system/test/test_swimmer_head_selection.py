"""Behavioral boundary tests; no datasets or weights are required."""
import unittest
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from swimmer_tracking.tracking import HeadOutput
from swimmer_tracking.selection import RevisedSelector


def head(ident=1, confidence=.8, x=0.):
    return dict(id=ident, confidence=confidence, box=[x,0.,x+20.,20.], filtered_box=[x,0.,x+20.,20.])


BODY = dict(id=8, box=[-50.,-50.,100.,100.], confidence=.8)


class PolicyTests(unittest.TestCase):
    def test_low_does_not_initialize_or_switch(self):
        s = RevisedSelector(True)
        self.assertIsNone(s.choose_revised(0, [], [head(confidence=.15)], []))
        h = head()
        self.assertEqual(s.choose_revised(1, [h], [], [(BODY,h)])[1]['id'], 1)
        low = head(confidence=.15)
        self.assertEqual(s.choose_revised(2, [], [low], [])[1]['id'], 1)
        self.assertIsNone(s.choose_revised(3, [], [head(2,.15)], []))

    def test_new_id_needs_two_adjacent_paired_high_measurements(self):
        s = RevisedSelector(True)
        a,b = head(),head(2,x=1.)
        s.choose_revised(0,[a],[],[(BODY,a)])
        self.assertIsNone(s.choose_revised(1,[b],[],[(BODY,b)]))
        self.assertIsNone(s.choose_revised(2,[],[],[]))
        self.assertIsNone(s.choose_revised(3,[b],[],[(BODY,b)]))
        self.assertEqual(s.choose_revised(4,[b],[],[(BODY,b)])[1]['id'], 2)
        self.assertIsNone(s.choose_revised(5,[head(3,x=1000.)],[],[]))

    def test_expired_same_id_far_recovery_still_needs_confirmation(self):
        s = RevisedSelector(True)
        a,b = head(),head(x=1000.)
        s.choose_revised(0,[a],[],[(BODY,a)])
        self.assertIsNone(s.choose_revised(31,[b],[],[(BODY,b)]))
        self.assertEqual(s.choose_revised(32,[b],[],[(BODY,b)])[1]['id'], 1)

    def test_expired_same_id_low_passing_gate_can_continue(self):
        s = RevisedSelector(True)
        a,b = head(),head(confidence=.15)
        s.choose_revised(0,[a],[],[(BODY,a)])
        self.assertEqual(s.choose_revised(31,[],[b],[])[1]['id'], 1)

    def test_prediction_is_limited_and_lost_retains_no_aim(self):
        o = HeadOutput()
        a,b = head(),head(x=2.)
        self.assertEqual(o.update(0,[BODY],[a],[])['state'],'observed')
        self.assertEqual(o.update(1,[],[b],[])['state'],'observed')
        for fi in (2,3,4):
            r=o.update(fi,[],[],[])
            self.assertEqual(r['state'],'predicted')
            self.assertIsNotNone(r['aim_xy'])
        r=o.update(5,[],[],[])
        self.assertEqual(r['state'],'lost')
        self.assertEqual(r['target_id'],1)
        self.assertIsNone(r['aim_xy'])

    def test_id_switch_resets_prediction_history(self):
        o=HeadOutput()
        a,b=head(),head(2,x=1.)
        o.update(0,[BODY],[a],[])
        o.update(1,[],[a],[])
        o.update(2,[BODY],[b],[])
        self.assertEqual(o.update(3,[BODY],[b],[])['state'],'observed')
        self.assertEqual(o.update(4,[],[],[])['state'],'lost')


if __name__=='__main__':
    unittest.main()
